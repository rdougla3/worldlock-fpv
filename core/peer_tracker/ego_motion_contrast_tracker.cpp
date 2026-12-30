#include "ego_motion_contrast_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "kannala_brandt.hpp"
#include "roi_projector_and_occlusion_gate.hpp"
#include "vulkan_roi_compute_dispatcher.hpp"

namespace ar_fpv {

RoiCentroidObservation EgoMotionContrastTracker::detect_cpu(
    const RoiFrameContext& ctx,
    std::span<const std::uint8_t> curr_frame_bytes,
    std::span<const std::uint8_t> prev_frame_bytes,
    VideoPixelFormat format) {
  RoiCentroidObservation obs{};
  const auto& roi = ctx.roi;
  if (!roi.in_front_and_in_fov || roi.occluded_by_static_mesh ||
      !ctx.has_prev_ego_pose || curr_frame_bytes.empty() || prev_frame_bytes.empty() ||
      roi.width < 8 || roi.height < 8 || roi.range_m > 25.0) {
    return obs;
  }

  const int rw = roi.width;
  const int rh = roi.height;
  const Sophus::SE3d T_wc_curr = FramePoseHeader::from_wire_pose(ctx.curr_ego_pose.T_world_cam);
  const Sophus::SE3d T_wc_prev = FramePoseHeader::from_wire_pose(ctx.prev_ego_pose.T_world_cam);
  const Eigen::Matrix3d R_prev_from_curr =
      T_wc_prev.so3().inverse().matrix() * T_wc_curr.so3().matrix();

  std::vector<float> curr_y(static_cast<std::size_t>(rw) * rh, 0.0f);
  std::vector<float> motion_diff(static_cast<std::size_t>(rw) * rh, 0.0f);

  for (int dy = 0; dy < rh; ++dy) {
    const float v = static_cast<float>(roi.y0 + dy) + 0.5f;
    for (int dx = 0; dx < rw; ++dx) {
      const float u = static_cast<float>(roi.x0 + dx) + 0.5f;
      const Bt709Ycbcr cpx = sample_frame_bilinear_bt709(
          curr_frame_bytes, ctx.intrinsics.width, ctx.intrinsics.height, format, u, v);
      curr_y[static_cast<std::size_t>(dy) * rw + dx] = cpx.y;

      const Eigen::Vector3d d_curr = unproject_pixel_to_unit_ray_rdf(ctx.intrinsics, u, v);
      const Eigen::Vector3d d_prev = R_prev_from_curr * d_curr;
      const auto puv = project_rdf_to_pixel(ctx.intrinsics, d_prev);
      if (puv.has_value() &&
          puv->x() >= 1.0 && puv->x() < static_cast<double>(ctx.intrinsics.width) - 1.0 &&
          puv->y() >= 1.0 && puv->y() < static_cast<double>(ctx.intrinsics.height) - 1.0) {
        // Take minimum residual across 3x3 sub-pixel neighborhood in prev frame so 1-px lens/ego-
        // translation edge shimmer on background horizon/branches is suppressed cleanly!
        float min_res = 10.0f;
        for (int oy = -1; oy <= 1; ++oy) {
          for (int ox = -1; ox <= 1; ++ox) {
            const Bt709Ycbcr ppx = sample_frame_bilinear_bt709(
                prev_frame_bytes,
                ctx.intrinsics.width,
                ctx.intrinsics.height,
                format,
                static_cast<float>(puv->x()) + 0.75f * static_cast<float>(ox),
                static_cast<float>(puv->y()) + 0.75f * static_cast<float>(oy));
            min_res = std::min(min_res, std::fabs(cpx.y - ppx.y));
          }
        }
        motion_diff[static_cast<std::size_t>(dy) * rw + dx] = std::max(0.0f, min_res - 0.055f);
      }
    }
  }

  // Fuse ego-warped motion innovation with center-surround local contrast (quad fuselage is a
  // compact object surrounded by distinct background at radius ring_r, unlike an infinite edge).
  const int ring_r = std::clamp(
      static_cast<int>(std::round(1.35 * roi.expected_quad_radius_px)), 3, 18);
  std::vector<float> saliency(static_cast<std::size_t>(rw) * rh, 0.0f);
  std::vector<float> blob_contrast(static_cast<std::size_t>(rw) * rh, 0.0f);
  float peak_val = 0.0f;
  int peak_x = 0;
  int peak_y = 0;

  for (int dy = 2; dy < rh - 2; ++dy) {
    for (int dx = 2; dx < rw - 2; ++dx) {
      const std::size_t idx = static_cast<std::size_t>(dy) * rw + dx;
      const float yc = curr_y[idx];

      // Symmetric 4-pair opposite-axis surround blobness filter: preserves compact dark/bright
      // airframes (even straddling a tree-to-sky boundary) while zeroing extended 1D step edges
      // (tree silhouettes, poles, horizon lines) that undergo translational parallax.
      static constexpr int kOppPairs[4][2][2] = {
          {{1, 0}, {-1, 0}},
          {{0, 1}, {0, -1}},
          {{1, 1}, {-1, -1}},
          {{-1, 1}, {1, -1}},
      };
      float blob_sum = 0.0f;
      for (const auto& pr : kOppPairs) {
        const int sx0 = std::clamp(dx + pr[0][0] * ring_r, 0, rw - 1);
        const int sy0 = std::clamp(dy + pr[0][1] * ring_r, 0, rh - 1);
        const int sx1 = std::clamp(dx + pr[1][0] * ring_r, 0, rw - 1);
        const int sy1 = std::clamp(dy + pr[1][1] * ring_r, 0, rh - 1);
        const float dp = curr_y[static_cast<std::size_t>(sy0) * rw + sx0] - yc;
        const float dm = curr_y[static_cast<std::size_t>(sy1) * rw + sx1] - yc;
        blob_sum += std::max(0.0f, std::min(dp, dm)) + std::max(0.0f, std::min(-dp, -dm));
      }
      const float contrast = std::max(0.0f, 0.25f * blob_sum - 0.035f);
      blob_contrast[idx] = contrast;

      const float mc = motion_diff[idx];
      if (mc <= 0.01f || contrast <= 0.0f) continue;
      // Multiplicative current-frame contrast gating eliminates the Frame k-1 "departure ghost"
      // (where mc > 0 but Frame k now shows uniform background with contrast ~ 0).
      const float s = mc * (3.2f * contrast);
      saliency[idx] = s;
      if (s > peak_val) {
        peak_val = s;
        peak_x = dx;
        peak_y = dy;
      }
    }
  }

  if (peak_val <= 0.025f) {
    return obs;
  }

  // Enclose full compact airframe around the motion-triggered leading edge and compute symmetric
  // blob-contrast CoM so low inter-frame displacement never biases toward the leading 1-px rim.
  const int cluster_r = std::clamp(
      static_cast<int>(std::ceil(2.20 * roi.expected_quad_radius_px)) + 4, 6, 48);
  float side_max = 0.012f;
  double w_sum = 0.0;
  double u_acc = 0.0;
  double v_acc = 0.0;
  int active_px = 0;

  for (int dy = 0; dy < rh; ++dy) {
    for (int dx = 0; dx < rw; ++dx) {
      const std::size_t idx = static_cast<std::size_t>(dy) * rw + dx;
      const float val = saliency[idx];
      const int dist = std::max(std::abs(dx - peak_x), std::abs(dy - peak_y));
      if (dist <= cluster_r) {
        const float cval = blob_contrast[idx];
        if (cval >= 0.06f) {
          if (val >= 0.25f * peak_val) ++active_px;
          const double w = static_cast<double>(cval * cval);
          w_sum += w;
          u_acc += w * (static_cast<double>(roi.x0 + dx) + 0.5);
          v_acc += w * (static_cast<double>(roi.y0 + dy) + 0.5);
        }
      } else if (val > side_max) {
        side_max = val;
      }
    }
  }

  const double max_area =
      std::max(40.0, 12.0 * roi.expected_quad_radius_px * roi.expected_quad_radius_px);
  if (w_sum <= 1e-6 || static_cast<double>(active_px) > max_area) {
    return obs;
  }

  const double psr = static_cast<double>(peak_val / std::max(side_max, 0.012f));
  if (psr < ctx.min_psr) {
    obs.peak_to_sidelobe_ratio = psr;
    return obs;
  }

  obs.valid = true;
  obs.u_px = u_acc / w_sum;
  obs.v_px = v_acc / w_sum;
  obs.peak_to_sidelobe_ratio = psr;
  obs.confidence = std::clamp(static_cast<double>(peak_val) * 3.0, 0.15, 0.95);
  obs.sigma_px = std::clamp(2.4 / std::sqrt(obs.confidence), 1.1, 4.5);
  return obs;
}

std::optional<RoiCentroidObservation> EgoMotionContrastTracker::detect_gpu(
    const RoiFrameContext& ctx,
    const GpuImageHandle& curr_gpu_image,
    const GpuImageHandle* prev_gpu_image) {
  if (gpu_dispatcher_ == nullptr || prev_gpu_image == nullptr) {
    return std::nullopt;
  }
  return gpu_dispatcher_->dispatch_ego_motion_contrast(ctx, curr_gpu_image, *prev_gpu_image);
}

}  // namespace ar_fpv
