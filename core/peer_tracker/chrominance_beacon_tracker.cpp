#include "chrominance_beacon_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "kannala_brandt.hpp"
#include "roi_projector_and_occlusion_gate.hpp"
#include "vulkan_roi_compute_dispatcher.hpp"

namespace ar_fpv {
namespace {

float score_chrominance_pixel(const Bt709Ycbcr& px, const BeaconColorPreset& p) noexcept {
  const float chroma_norm = std::hypot(px.cb, px.cr);
  // Reject saturated white sun glints / cloud highlights where R=G=B -> neutral chroma
  if (px.y >= p.glint_luma_ceil && chroma_norm < p.glint_min_chroma) {
    return 0.0f;
  }
  if (px.y < p.min_luma) {
    return 0.0f;
  }
  const float proj = px.cb * p.cb_dir + px.cr * p.cr_dir;
  const float ortho = std::fabs(-px.cb * p.cr_dir + px.cr * p.cb_dir);
  if (proj < p.min_chroma_proj || ortho > p.max_ortho_chroma) {
    return 0.0f;
  }
  const float excess = proj - p.min_chroma_proj;
  const float luma_weight = 0.35f + 0.65f * px.y;
  return excess * luma_weight;
}

}  // namespace

RoiCentroidObservation ChrominanceBeaconTracker::detect_cpu(
    const RoiFrameContext& ctx,
    std::span<const std::uint8_t> curr_frame_bytes,
    std::span<const std::uint8_t> prev_frame_bytes,
    VideoPixelFormat format) {
  RoiCentroidObservation obs{};
  const auto& roi = ctx.roi;
  if (!roi.in_front_and_in_fov || roi.occluded_by_static_mesh ||
      roi.width < 4 || roi.height < 4 || curr_frame_bytes.empty()) {
    return obs;
  }

  const int rw = roi.width;
  const int rh = roi.height;
  std::vector<float> response(static_cast<std::size_t>(rw) * rh, 0.0f);

  const bool use_strobe =
      (ctx.strobe_mode == ChrominanceStrobeMode::kFrameAlternatingStrobe) &&
      ctx.has_prev_ego_pose && !prev_frame_bytes.empty();

  Eigen::Matrix3d R_prev_from_curr = Eigen::Matrix3d::Identity();
  float strobe_sign = 1.0f;
  if (use_strobe) {
    const Sophus::SE3d T_wc_curr = FramePoseHeader::from_wire_pose(ctx.curr_ego_pose.T_world_cam);
    const Sophus::SE3d T_wc_prev = FramePoseHeader::from_wire_pose(ctx.prev_ego_pose.T_world_cam);
    R_prev_from_curr = T_wc_prev.so3().inverse().matrix() * T_wc_curr.so3().matrix();
    const bool curr_is_on =
        ((ctx.curr_ego_pose.frame_id % 2ULL) == static_cast<std::uint64_t>(ctx.expected_strobe_on_parity));
    strobe_sign = curr_is_on ? +1.0f : -1.0f;
  }

  float peak_val = 0.0f;
  int peak_x = 0;
  int peak_y = 0;

  for (int dy = 0; dy < rh; ++dy) {
    const float v = static_cast<float>(roi.y0 + dy) + 0.5f;
    for (int dx = 0; dx < rw; ++dx) {
      const float u = static_cast<float>(roi.x0 + dx) + 0.5f;
      const Bt709Ycbcr curr_px = sample_frame_bilinear_bt709(
          curr_frame_bytes, ctx.intrinsics.width, ctx.intrinsics.height, format, u, v);

      float s = 0.0f;
      if (!use_strobe) {
        s = score_chrominance_pixel(curr_px, ctx.beacon_preset);
      } else {
        // Ego-rotation-compensated frame-alternating 1PPS+FSYNC strobe subtraction on full-res Y
        const Eigen::Vector3d d_curr = unproject_pixel_to_unit_ray_rdf(ctx.intrinsics, u, v);
        const Eigen::Vector3d d_prev = R_prev_from_curr * d_curr;
        const auto prev_uv = project_rdf_to_pixel(ctx.intrinsics, d_prev);
        if (prev_uv.has_value() &&
            prev_uv->x() >= 0.5 && prev_uv->x() < static_cast<double>(ctx.intrinsics.width) - 0.5 &&
            prev_uv->y() >= 0.5 && prev_uv->y() < static_cast<double>(ctx.intrinsics.height) - 0.5) {
          const Bt709Ycbcr prev_px = sample_frame_bilinear_bt709(
              prev_frame_bytes,
              ctx.intrinsics.width,
              ctx.intrinsics.height,
              format,
              static_cast<float>(prev_uv->x()),
              static_cast<float>(prev_uv->y()));
          const float signed_luma_pulse = strobe_sign * (curr_px.y - prev_px.y);
          if (signed_luma_pulse > 0.16f) {
            const float chroma_on = (strobe_sign > 0.0f)
                                        ? score_chrominance_pixel(curr_px, ctx.beacon_preset)
                                        : score_chrominance_pixel(prev_px, ctx.beacon_preset);
            // Boost when halo carries target chrominance, while still tracking 1-px distant Y spikes
            s = (signed_luma_pulse - 0.16f) * (1.0f + 2.5f * chroma_on);
          }
        }
      }

      response[static_cast<std::size_t>(dy) * rw + dx] = s;
      if (s > peak_val) {
        peak_val = s;
        peak_x = dx;
        peak_y = dy;
      }
    }
  }

  if (peak_val <= 0.015f) {
    return obs;
  }

  // Compute sidelobe maximum outside the full 4-arm diagonal span (2.35 * expected_quad_radius_px
  // from any single peak arm cuff reaches the diagonally opposite arm cuff even at 2-3 m close range!).
  const int cluster_r = std::clamp(
      static_cast<int>(std::ceil(2.35 * roi.expected_quad_radius_px)) + 4, 5, 128);
  float side_max = 0.008f;
  double w_sum = 0.0;
  double u_acc = 0.0;
  double v_acc = 0.0;
  int active_pixels = 0;
  const float active_thresh = 0.12f * peak_val;
  const float cap_val = 0.55f * peak_val;

  for (int dy = 0; dy < rh; ++dy) {
    for (int dx = 0; dx < rw; ++dx) {
      const float val = response[static_cast<std::size_t>(dy) * rw + dx];
      if (val <= 0.0f) continue;
      const int dist_cheb = std::max(std::abs(dx - peak_x), std::abs(dy - peak_y));
      if (dist_cheb <= cluster_r) {
        if (val >= active_thresh) {
          ++active_pixels;
          const double w = static_cast<double>(std::min(val, cap_val));
          w_sum += w;
          u_acc += w * (static_cast<double>(roi.x0 + dx) + 0.5);
          v_acc += w * (static_cast<double>(roi.y0 + dy) + 0.5);
        }
      } else if (val > side_max) {
        side_max = val;
      }
    }
  }

  // Physical apparent blob-area sanity gate (reject huge near-camera glare sheets at long range)
  const double max_plausible_area =
      std::max(36.0, 14.0 * roi.expected_quad_radius_px * roi.expected_quad_radius_px);
  if (w_sum <= 1e-6 || static_cast<double>(active_pixels) > max_plausible_area) {
    return obs;
  }

  const double psr = static_cast<double>(peak_val / std::max(side_max, 0.008f));
  if (psr < ctx.min_psr) {
    obs.peak_to_sidelobe_ratio = psr;
    return obs;
  }

  obs.valid = true;
  obs.u_px = u_acc / w_sum;
  obs.v_px = v_acc / w_sum;
  obs.peak_to_sidelobe_ratio = psr;
  obs.confidence = std::clamp(static_cast<double>(peak_val) * 3.5, 0.15, 1.0);
  obs.sigma_px = std::clamp(1.8 / std::sqrt(obs.confidence), 0.75, 4.0);
  return obs;
}

std::optional<RoiCentroidObservation> ChrominanceBeaconTracker::detect_gpu(
    const RoiFrameContext& ctx,
    const GpuImageHandle& curr_gpu_image,
    const GpuImageHandle* prev_gpu_image) {
  if (gpu_dispatcher_ == nullptr) {
    return std::nullopt;
  }
  return gpu_dispatcher_->dispatch_chrominance_beacon(ctx, curr_gpu_image, prev_gpu_image);
}

}  // namespace ar_fpv
