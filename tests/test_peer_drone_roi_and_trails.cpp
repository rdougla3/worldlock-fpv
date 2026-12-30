#include "minimal_test.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include "ar_fpv/peer_drone_tracker.hpp"
#include "chrominance_beacon_tracker.hpp"
#include "ego_motion_contrast_tracker.hpp"
#include "kannala_brandt.hpp"
#include "micro_heatmap_cnn_tracker.hpp"
#include "null_roi_tracker.hpp"
#include "peer_bias_kalman_filter.hpp"
#include "peer_swarm_overlay_manager.hpp"
#include "peer_trail_geometry_builder.hpp"
#include "pose_ring_buffer.hpp"
#include "roi_projector_and_occlusion_gate.hpp"
#include "vulkan_multiview_pipeline.hpp"
#include "vulkan_roi_compute_dispatcher.hpp"

namespace {

ar_fpv::KannalaBrandtIntrinsics make_test_720p_intrinsics() {
  ar_fpv::KannalaBrandtIntrinsics intr{};
  intr.width = 1280;
  intr.height = 720;
  intr.fx = 611.15;
  intr.fy = 611.15;
  intr.cx = 640.0;
  intr.cy = 360.0;
  intr.k = {-0.018, 0.003, -0.0004, 0.0};
  intr.max_fov_deg = 140.0;
  return intr;
}

Sophus::SE3d make_east_looking_cam_pose(const Eigen::Vector3d& pos_enu, double roll_rad = 0.0) {
  // +Z_RDF = +X_ENU (East), +X_RDF = -Y_ENU (South), +Y_RDF = -Z_ENU (Down)
  Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
  R(1, 0) = -1.0;
  R(2, 1) = -1.0;
  R(0, 2) = +1.0;
  const Sophus::SO3d R_cam = Sophus::SO3d(R) * Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, roll_rad));
  return Sophus::SE3d(R_cam.unit_quaternion(), pos_enu);
}

// Procedural spherical-environment background renderer so arbitrary 3D camera rotations produce
// physically exact fisheye warps between Frame k-1 and Frame k.
Eigen::Vector3f eval_outdoor_panorama_rgb(const Eigen::Vector3d& dir_enu) {
  const Eigen::Vector3d d = dir_enu.normalized();
  if (d.z() > 0.03) {
    // Sky + soft cloud waves
    const float cloud = 0.08f * static_cast<float>(std::sin(7.0 * d.x() + 5.0 * d.y()) *
                                                   std::cos(9.0 * d.z()));
    return Eigen::Vector3f(
               0.52f + cloud,
               0.70f + cloud,
               0.92f + 0.5f * cloud)
        .cwiseMax(0.0f)
        .cwiseMin(1.0f);
  }
  // Foliage / grass / horizon texture
  const float tex = 0.09f * static_cast<float>(std::sin(19.0 * d.x() + 13.0 * d.y()) *
                                               std::cos(23.0 * d.y() - 17.0 * d.z()));
  return Eigen::Vector3f(0.22f + tex, 0.36f + 1.2f * tex, 0.16f + 0.6f * tex)
      .cwiseMax(0.02f)
      .cwiseMin(0.95f);
}

std::vector<std::uint8_t> render_panorama_rgba8(
    const ar_fpv::KannalaBrandtIntrinsics& intr,
    const Sophus::SE3d& T_world_cam) {
  std::vector<std::uint8_t> img(static_cast<std::size_t>(intr.width) * intr.height * 4u, 255u);
  // Fill whole frame fast with coarsesky/ground and exact ray-warped region across central band
  for (std::uint32_t y = 0; y < intr.height; ++y) {
    for (std::uint32_t x = 0; x < intr.width; ++x) {
      Eigen::Vector3f rgb(0.30f, 0.42f, 0.25f);
      if (x >= 360 && x < 920 && y >= 140 && y < 580) {
        const Eigen::Vector3d d_rdf =
            ar_fpv::unproject_pixel_to_unit_ray_rdf(intr, x + 0.5, y + 0.5);
        const Eigen::Vector3d d_enu = T_world_cam.so3() * d_rdf;
        rgb = eval_outdoor_panorama_rgb(d_enu);
      } else if (y < intr.height / 2u) {
        rgb = Eigen::Vector3f(0.54f, 0.72f, 0.92f);
      }
      const std::size_t idx = (static_cast<std::size_t>(y) * intr.width + x) * 4u;
      img[idx + 0] = static_cast<std::uint8_t>(std::clamp(rgb.x() * 255.0f, 0.0f, 255.0f));
      img[idx + 1] = static_cast<std::uint8_t>(std::clamp(rgb.y() * 255.0f, 0.0f, 255.0f));
      img[idx + 2] = static_cast<std::uint8_t>(std::clamp(rgb.z() * 255.0f, 0.0f, 255.0f));
      img[idx + 3] = 255u;
    }
  }
  return img;
}

void draw_unlit_x_quad_rgba8(
    std::vector<std::uint8_t>& img,
    std::uint32_t w,
    std::uint32_t h,
    double cx,
    double cy,
    double arm_r_px) {
  const int x0 = std::max(0, static_cast<int>(std::floor(cx - 2.0 * arm_r_px)));
  const int x1 = std::min(static_cast<int>(w) - 1, static_cast<int>(std::ceil(cx + 2.0 * arm_r_px)));
  const int y0 = std::max(0, static_cast<int>(std::floor(cy - 2.0 * arm_r_px)));
  const int y1 = std::min(static_cast<int>(h) - 1, static_cast<int>(std::ceil(cy + 2.0 * arm_r_px)));

  const double angles[4] = {0.68, 2.46, 3.82, 5.60};
  const double pitch_tilt = 0.62;
  const double prop_r = 0.52 * arm_r_px;
  const double arm_hw = std::max(0.7, 0.09 * arm_r_px);

  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      const double dx = (x + 0.5) - cx;
      const double dy = (y + 0.5) - cy;
      const std::size_t idx = (static_cast<std::size_t>(y) * w + static_cast<std::size_t>(x)) * 4u;
      Eigen::Vector3d col(
          img[idx + 0] / 255.0, img[idx + 1] / 255.0, img[idx + 2] / 255.0);
      const Eigen::Vector3d body_col(0.05, 0.05, 0.06);

      for (double ang : angles) {
        const double vx = arm_r_px * std::cos(ang);
        const double vy = arm_r_px * std::sin(ang) * pitch_tilt;
        const double v2 = std::max(1e-4, vx * vx + vy * vy);
        const double t = std::clamp((dx * vx + dy * vy) / v2, 0.0, 1.0);
        const double d_arm = std::hypot(dx - t * vx, dy - t * vy);
        const double a_arm = std::clamp(arm_hw + 0.6 - d_arm, 0.0, 1.0) * 0.92;
        col = (1.0 - a_arm) * col + a_arm * body_col;

        const double pdx = dx - vx;
        const double pdy = (dy - vy) / pitch_tilt;
        const double pd = std::hypot(pdx, pdy);
        const double a_prop = std::clamp(1.0 - pd / std::max(prop_r, 0.8), 0.0, 1.0) * 0.18;
        col = (1.0 - a_prop) * col + a_prop * Eigen::Vector3d(0.20, 0.20, 0.22);

        const double a_bell = std::clamp(0.14 * arm_r_px + 0.6 - std::hypot(dx - vx, dy - vy), 0.0, 1.0);
        col = (1.0 - a_bell) * col + a_bell * body_col;
      }

      const double ell = std::hypot(dx / (0.42 * arm_r_px), dy / (0.26 * arm_r_px));
      const double a_fuse = std::clamp((1.15 - ell) * 2.2, 0.0, 1.0);
      col = (1.0 - a_fuse) * col + a_fuse * body_col;

      img[idx + 0] = static_cast<std::uint8_t>(std::clamp(col.x() * 255.0, 0.0, 255.0));
      img[idx + 1] = static_cast<std::uint8_t>(std::clamp(col.y() * 255.0, 0.0, 255.0));
      img[idx + 2] = static_cast<std::uint8_t>(std::clamp(col.z() * 255.0, 0.0, 255.0));
    }
  }
}

void draw_symmetric_led_cuffs_rgba8(
    std::vector<std::uint8_t>& img,
    std::uint32_t w,
    std::uint32_t h,
    double cx,
    double cy,
    double cuff_r_px,
    const Eigen::Vector3f& led_rgb) {
  const double offsets[4][2] = {
      {-cuff_r_px, -0.5 * cuff_r_px},
      {+cuff_r_px, -0.5 * cuff_r_px},
      {-cuff_r_px, +0.5 * cuff_r_px},
      {+cuff_r_px, +0.5 * cuff_r_px},
  };
  for (const auto& off : offsets) {
    const double lx = cx + off[0];
    const double ly = cy + off[1];
    const int x0 = std::max(0, static_cast<int>(std::floor(lx - 4.0)));
    const int x1 = std::min(static_cast<int>(w) - 1, static_cast<int>(std::ceil(lx + 4.0)));
    const int y0 = std::max(0, static_cast<int>(std::floor(ly - 4.0)));
    const int y1 = std::min(static_cast<int>(h) - 1, static_cast<int>(std::ceil(ly + 4.0)));
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const double d2 = ((x + 0.5) - lx) * ((x + 0.5) - lx) + ((y + 0.5) - ly) * ((y + 0.5) - ly);
        const float w_glow = static_cast<float>(std::exp(-d2 / 1.8));
        if (w_glow < 0.02f) continue;
        const std::size_t idx = (static_cast<std::size_t>(y) * w + static_cast<std::size_t>(x)) * 4u;
        for (int c = 0; c < 3; ++c) {
          const float cur = img[idx + static_cast<std::size_t>(c)] / 255.0f;
          const float nxt = std::clamp(cur * (1.0f - w_glow) + led_rgb[c] * w_glow, 0.0f, 1.0f);
          img[idx + static_cast<std::size_t>(c)] = static_cast<std::uint8_t>(nxt * 255.0f);
        }
      }
    }
  }
}

std::vector<std::uint8_t> rgba8_to_nv12_bt709_narrow(
    const std::vector<std::uint8_t>& rgba,
    std::uint32_t w,
    std::uint32_t h) {
  const std::size_t y_sz = static_cast<std::size_t>(w) * h;
  const std::uint32_t cw = w / 2u;
  const std::uint32_t ch = h / 2u;
  std::vector<std::uint8_t> nv12(y_sz + static_cast<std::size_t>(cw) * ch * 2u, 128u);

  for (std::uint32_t y = 0; y < h; ++y) {
    for (std::uint32_t x = 0; x < w; ++x) {
      const std::size_t idx = (static_cast<std::size_t>(y) * w + x) * 4u;
      const float r = rgba[idx + 0] / 255.0f;
      const float g = rgba[idx + 1] / 255.0f;
      const float b = rgba[idx + 2] / 255.0f;
      const float yl = 0.2126f * r + 0.7152f * g + 0.0722f * b;
      nv12[static_cast<std::size_t>(y) * w + x] =
          static_cast<std::uint8_t>(std::clamp(std::round(16.0f + 219.0f * yl), 16.0f, 235.0f));
    }
  }
  for (std::uint32_t cy = 0; cy < ch; ++cy) {
    for (std::uint32_t cx = 0; cx < cw; ++cx) {
      float cb_acc = 0.0f;
      float cr_acc = 0.0f;
      for (std::uint32_t dy = 0; dy < 2u; ++dy) {
        for (std::uint32_t dx = 0; dx < 2u; ++dx) {
          const std::size_t idx =
              (static_cast<std::size_t>(2u * cy + dy) * w + (2u * cx + dx)) * 4u;
          const float r = rgba[idx + 0] / 255.0f;
          const float g = rgba[idx + 1] / 255.0f;
          const float b = rgba[idx + 2] / 255.0f;
          const float yl = 0.2126f * r + 0.7152f * g + 0.0722f * b;
          cb_acc += 0.5389f * (b - yl);
          cr_acc += 0.6350f * (r - yl);
        }
      }
      const std::size_t uv_idx = y_sz + (static_cast<std::size_t>(cy) * cw + cx) * 2u;
      nv12[uv_idx + 0] = static_cast<std::uint8_t>(
          std::clamp(std::round(128.0f + 224.0f * (0.25f * cb_acc)), 16.0f, 240.0f));
      nv12[uv_idx + 1] = static_cast<std::uint8_t>(
          std::clamp(std::round(128.0f + 224.0f * (0.25f * cr_acc)), 16.0f, 240.0f));
    }
  }
  return nv12;
}

}  // namespace

AR_FPV_TEST(PpsTimeSyncEliminatesHighSpeedVelocityDesync) {
  using namespace ar_fpv;
  const auto intr = make_test_720p_intrinsics();
  const Sophus::SE3d T_ego_cam = make_east_looking_cam_pose(Eigen::Vector3d(0.0, 0.0, 2.0));

  PoseRingBuffer peer_ring(1024, 25000);
  auto eval_peer_gt = [](std::uint64_t t_us) {
    const double t = static_cast<double>(t_us) * 1e-6;
    // 25 m/s forward + ~5G lateral weave (omega = 4 rad/s, amp = 3.125 m => a_peak = 50 m/s^2)
    const Eigen::Vector3d pos(5.0 + 22.0 * t, 3.125 * std::sin(4.0 * t), 2.2 + 0.5 * std::cos(3.0 * t));
    const Eigen::Vector3d vel(22.0, 12.5 * std::cos(4.0 * t), -1.5 * std::sin(3.0 * t));
    StampedPoseState s{};
    s.t_us = t_us;
    s.T_world_body = Sophus::SE3d(Eigen::Quaterniond::Identity(), pos);
    s.T_world_cam = s.T_world_body;
    s.v_world_enu = vel;
    s.pos_std_m = 0.02f;
    return s;
  };

  // Push 100 Hz 1PPS-stamped peer states up to t = 500 ms
  for (std::uint64_t t_us = 0; t_us <= 500000ULL; t_us += 10000ULL) {
    peer_ring.push_state(eval_peer_gt(t_us));
  }

  // Ego camera exposed at t_exp_mid = 476,000 us, while naive non-synced stream uses stale 452,000 us
  const std::uint64_t t_exp_us = 476000ULL;
  const StampedPoseState gt_at_exp = eval_peer_gt(t_exp_us);
  const StampedPoseState stale_unsynced = eval_peer_gt(t_exp_us - 24000ULL);
  const PoseQueryResult synced_qr = peer_ring.query_pose_at(t_exp_us);

  AR_EXPECT_TRUE(synced_qr.mode == PoseLookupMode::kExactCubicSpline);
  const double raw_unsynced_err_m =
      (stale_unsynced.T_world_body.translation() - gt_at_exp.T_world_body.translation()).norm();
  const double pps_synced_err_m =
      (synced_qr.state.T_world_body.translation() - gt_at_exp.T_world_body.translation()).norm();

  AR_EXPECT_TRUE(raw_unsynced_err_m > 0.50);  // > 50 cm detachment without 1PPS time lookup!
  AR_EXPECT_TRUE(pps_synced_err_m < 0.015);   // < 1.5 cm after 1PPS spline lookup!

  const auto px_gt = project_rdf_to_pixel(intr, T_ego_cam.inverse() * gt_at_exp.T_world_body.translation());
  const auto px_sync = project_rdf_to_pixel(intr, T_ego_cam.inverse() * synced_qr.state.T_world_body.translation());
  AR_EXPECT_TRUE(px_gt.has_value() && px_sync.has_value());
  AR_EXPECT_TRUE((*px_gt - *px_sync).norm() < 1.0);
}

AR_FPV_TEST(AllFourRoiTrackerPluginsCpuAndVulkanComputeParity) {
  using namespace ar_fpv;
  const auto intr = make_test_720p_intrinsics();
  const Sophus::SE3d T_ego0 = make_east_looking_cam_pose(Eigen::Vector3d(0.0, 0.0, 2.0), 0.0);
  // Frame k rotates by +400 deg/s * 8.333 ms = +3.333 deg roll!
  const double d_roll = (400.0 * std::numbers::pi / 180.0) * (1.0 / 120.0);
  const Sophus::SE3d T_ego1 = make_east_looking_cam_pose(Eigen::Vector3d(0.0, 0.0, 2.0), d_roll);

  VulkanRoiComputeDispatcher gpu_disp;
  AR_EXPECT_TRUE(gpu_disp.initialize_standalone());

  PeerGraphicsConfig cfg{};
  cfg.enabled = true;

  // Peer RTK prior at (8.0, 0.0, 2.0), while TRUE physical CoM has a +14 cm lateral/vertical shift!
  StampedPoseState peer_rtk{};
  peer_rtk.t_us = 108333ULL;
  peer_rtk.T_world_body = Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(8.0, 0.0, 2.0));
  peer_rtk.pos_std_m = 0.05f;

  const Eigen::Vector3d true_com_enu(8.0, -0.14, 2.11);
  const auto true_uv_opt = project_rdf_to_pixel(intr, T_ego1.inverse() * true_com_enu);
  AR_EXPECT_TRUE(true_uv_opt.has_value());
  const Eigen::Vector2d true_uv = *true_uv_opt;

  const RoiWindow roi = compute_peer_roi_window(intr, T_ego1, 0.02f, 0.002f, peer_rtk, cfg, nullptr);
  AR_EXPECT_TRUE(roi.in_front_and_in_fov && !roi.occluded_by_static_mesh);

  RoiFrameContext ctx{};
  ctx.intrinsics = intr;
  ctx.has_prev_ego_pose = true;
  ctx.prev_ego_pose.frame_id = 1;
  ctx.prev_ego_pose.T_world_cam = FramePoseHeader::to_wire_pose(T_ego0);
  ctx.curr_ego_pose.frame_id = 2;
  ctx.curr_ego_pose.T_world_cam = FramePoseHeader::to_wire_pose(T_ego1);
  ctx.roi = roi;

  // --- Plugin 0: NullRoiTracker ---
  {
    NullRoiTracker null_tr;
    const auto bg = render_panorama_rgba8(intr, T_ego1);
    const auto obs = null_tr.detect_cpu(ctx, bg, {}, VideoPixelFormat::kRgba8Unorm);
    AR_EXPECT_TRUE(!obs.valid);
  }

  // --- Plugin 1A: ChrominanceBeaconTracker (Continuous Magenta + Sun-Glint Rejection + NV12 & GPU) ---
  {
    ChrominanceBeaconTracker beacon_tr(&gpu_disp);
    auto frame = render_panorama_rgba8(intr, T_ego1);
    draw_unlit_x_quad_rgba8(frame, intr.width, intr.height, true_uv.x(), true_uv.y(), 12.5);
    draw_symmetric_led_cuffs_rgba8(
        frame, intr.width, intr.height, true_uv.x(), true_uv.y(), 8.5,
        Eigen::Vector3f(0.98f, 0.06f, 0.92f));
    // Inject saturated white sun glint distractor inside the exact same ROI (-22, -20 px away,
    // clear of the quad's own 4 arm cuffs centered near (+11, -8) from roi.u0/v0)
    draw_symmetric_led_cuffs_rgba8(
        frame, intr.width, intr.height, roi.u0_px - 22.0, roi.v0_px - 20.0, 2.0,
        Eigen::Vector3f(1.0f, 1.0f, 1.0f));

    const auto cpu_rgba = beacon_tr.detect_cpu(ctx, frame, {}, VideoPixelFormat::kRgba8Unorm);
    AR_EXPECT_TRUE(cpu_rgba.valid);
    AR_EXPECT_TRUE(std::hypot(cpu_rgba.u_px - true_uv.x(), cpu_rgba.v_px - true_uv.y()) < 0.75);

    const auto nv12 = rgba8_to_nv12_bt709_narrow(frame, intr.width, intr.height);
    const auto cpu_nv12 = beacon_tr.detect_cpu(ctx, nv12, {}, VideoPixelFormat::kNv12Bt709Narrow);
    AR_EXPECT_TRUE(cpu_nv12.valid);
    AR_EXPECT_TRUE(std::hypot(cpu_nv12.u_px - true_uv.x(), cpu_nv12.v_px - true_uv.y()) < 1.1);

    const auto gpu_h = gpu_disp.upload_rgba8_test_frame(0, intr.width, intr.height, frame);
    AR_EXPECT_TRUE(gpu_h.has_value());
    const auto gpu_obs = beacon_tr.detect_gpu(ctx, *gpu_h, nullptr);
    AR_EXPECT_TRUE(gpu_obs.has_value() && gpu_obs->valid);
    AR_EXPECT_TRUE(std::hypot(gpu_obs->u_px - cpu_rgba.u_px, gpu_obs->v_px - cpu_rgba.v_px) < 0.15);
    AR_EXPECT_TRUE(gpu_disp.last_gpu_compute_ms() < 2.0);
  }

  // --- Plugin 1B: ChrominanceBeaconTracker (Optional 1PPS+FSYNC Frame-Alternating Strobe @ 45 m!) ---
  {
    ChrominanceBeaconTracker strobe_tr(&gpu_disp);
    StampedPoseState far_peer = peer_rtk;
    far_peer.T_world_body.translation() = Eigen::Vector3d(45.0, 0.0, 2.0);
    PeerGraphicsConfig far_cfg = cfg;
    far_cfg.max_cv_range_m = 60.0;

    const auto prev_img = render_panorama_rgba8(intr, T_ego0);  // Frame 1 (Odd): Strobe OFF
    auto curr_img = render_panorama_rgba8(intr, T_ego1);        // Frame 2 (Even): Strobe ON!
    const auto far_uv = *project_rdf_to_pixel(intr, T_ego1.inverse() * Eigen::Vector3d(45.0, +0.28, 1.85));

    // Tiny 1.5-px high-peak luma+magenta pulse at 45 m during 400 deg/s ego roll
    draw_symmetric_led_cuffs_rgba8(
        curr_img, intr.width, intr.height, far_uv.x(), far_uv.y(), 0.7,
        Eigen::Vector3f(1.0f, 0.35f, 0.96f));

    RoiFrameContext sctx = ctx;
    sctx.roi = compute_peer_roi_window(intr, T_ego1, 0.02f, 0.002f, far_peer, far_cfg, nullptr);
    sctx.strobe_mode = ChrominanceStrobeMode::kFrameAlternatingStrobe;
    sctx.expected_strobe_on_parity = 0;  // frame_id = 2 (even) => ON

    const auto cpu_s = strobe_tr.detect_cpu(sctx, curr_img, prev_img, VideoPixelFormat::kRgba8Unorm);
    AR_EXPECT_TRUE(cpu_s.valid);
    AR_EXPECT_TRUE(std::hypot(cpu_s.u_px - far_uv.x(), cpu_s.v_px - far_uv.y()) < 1.0);

    const auto gh_prev = gpu_disp.upload_rgba8_test_frame(1, intr.width, intr.height, prev_img);
    const auto gh_curr = gpu_disp.upload_rgba8_test_frame(0, intr.width, intr.height, curr_img);
    const auto gpu_s = strobe_tr.detect_gpu(sctx, *gh_curr, &(*gh_prev));
    AR_EXPECT_TRUE(gpu_s.has_value() && gpu_s->valid);
    AR_EXPECT_TRUE(std::hypot(gpu_s->u_px - far_uv.x(), gpu_s->v_px - far_uv.y()) < 1.0);
  }

  // --- Plugin 2: EgoMotionContrastTracker (400 deg/s Ego Roll + Unlit Crossing Quad) ---
  {
    EgoMotionContrastTracker mot_tr(&gpu_disp);
    auto prev_img = render_panorama_rgba8(intr, T_ego0);
    auto curr_img = render_panorama_rgba8(intr, T_ego1);
    const auto prev_uv = *project_rdf_to_pixel(intr, T_ego0.inverse() * Eigen::Vector3d(8.0, +0.10, 2.05));
    draw_unlit_x_quad_rgba8(prev_img, intr.width, intr.height, prev_uv.x(), prev_uv.y(), 11.5);
    draw_unlit_x_quad_rgba8(curr_img, intr.width, intr.height, true_uv.x(), true_uv.y(), 11.5);

    const auto cpu_m = mot_tr.detect_cpu(ctx, curr_img, prev_img, VideoPixelFormat::kRgba8Unorm);
    AR_EXPECT_TRUE(cpu_m.valid);
    AR_EXPECT_TRUE(std::hypot(cpu_m.u_px - true_uv.x(), cpu_m.v_px - true_uv.y()) < 2.2);

    const auto gh_prev = gpu_disp.upload_rgba8_test_frame(1, intr.width, intr.height, prev_img);
    const auto gh_curr = gpu_disp.upload_rgba8_test_frame(0, intr.width, intr.height, curr_img);
    const auto gpu_m = mot_tr.detect_gpu(ctx, *gh_curr, &(*gh_prev));
    AR_EXPECT_TRUE(gpu_m.has_value() && gpu_m->valid);
    AR_EXPECT_TRUE(std::hypot(gpu_m->u_px - cpu_m.u_px, gpu_m->v_px - cpu_m.v_px) < 0.75);
  }

  // --- Plugin 3: MicroHeatmapCnnTracker (Passive Unlit Quad CoM + Clutter Rejection + GPU Parity) ---
  {
    MicroHeatmapCnnTracker cnn_tr(&gpu_disp);
    const auto clutter_only = render_panorama_rgba8(intr, T_ego1);
    const auto neg_obs = cnn_tr.detect_cpu(ctx, clutter_only, {}, VideoPixelFormat::kRgba8Unorm);
    AR_EXPECT_TRUE(!neg_obs.valid);  // Rejects pure sky/horizon/foliage clutter!

    auto pos_img = clutter_only;
    draw_unlit_x_quad_rgba8(pos_img, intr.width, intr.height, true_uv.x(), true_uv.y(), 13.0);
    const auto cpu_c = cnn_tr.detect_cpu(ctx, pos_img, {}, VideoPixelFormat::kRgba8Unorm);
    AR_EXPECT_TRUE(cpu_c.valid);
    AR_EXPECT_TRUE(std::hypot(cpu_c.u_px - true_uv.x(), cpu_c.v_px - true_uv.y()) < 2.4);

    const auto gh_curr = gpu_disp.upload_rgba8_test_frame(0, intr.width, intr.height, pos_img);
    const auto gpu_c = cnn_tr.detect_gpu(ctx, *gh_curr, nullptr);
    AR_EXPECT_TRUE(gpu_c.has_value() && gpu_c->valid);
    AR_EXPECT_TRUE(std::hypot(gpu_c->u_px - cpu_c.u_px, gpu_c->v_px - cpu_c.v_px) < 0.35);
    AR_EXPECT_TRUE(gpu_disp.last_gpu_compute_ms() < 2.5);
  }
}

AR_FPV_TEST(StaticMeshOcclusionPreGateAndBiasKalmanSmoothness) {
  using namespace ar_fpv;
  const auto intr = make_test_720p_intrinsics();
  const Sophus::SE3d T_ego = make_east_looking_cam_pose(Eigen::Vector3d(0.0, 0.0, 2.0));

  // Place a vertical tree trunk at x = 7.0 m, y in [-0.35, +0.35] m, z in [0, 6] m
  StaticTerrainMesh tree_mesh{};
  tree_mesh.vertices_enu_m = {
      {7.0f, -0.35f, 0.0f},
      {7.0f, +0.35f, 0.0f},
      {7.0f, +0.35f, 6.0f},
      {7.0f, -0.35f, 6.0f},
  };
  tree_mesh.indices = {0, 1, 2, 0, 2, 3};
  StaticMeshRayOccluder occluder;
  occluder.build(tree_mesh);

  PeerGraphicsConfig cfg{};
  cfg.enabled = true;
  PeerBiasKalmanFilter kf;

  // Constant +15 cm lateral (-Y) & +9 cm vertical (+Z) multipath RTK bias on Peer Drone B at x = 11 m
  const Eigen::Vector3d true_bias_enu(0.0, -0.15, +0.09);
  std::mt19937 rng(42);
  std::normal_distribution<double> px_noise(0.0, 1.1);

  std::vector<Eigen::Vector2d> head_screen_px;
  for (int f = 0; f < 90; ++f) {
    const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
    // Peer sweeps y from -1.4 m -> +1.4 m, passing directly behind the x=7m tree around f=38..52!
    const double y_rtk = -1.4 + 2.8 * (static_cast<double>(f) / 89.0);
    StampedPoseState peer_rtk{};
    peer_rtk.t_us = t_us;
    peer_rtk.T_world_body =
        Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(11.0, y_rtk, 2.0));
    peer_rtk.pos_std_m = 0.04f;

    kf.predict(t_us);
    const RoiWindow roi =
        compute_peer_roi_window(intr, T_ego, 0.015f, 0.002f, peer_rtk, cfg, &occluder);

    if (std::fabs(y_rtk) < 0.28) {
      // Behind tree trunk -> ROI pre-gate MUST flag static-mesh occlusion!
      AR_EXPECT_TRUE(roi.occluded_by_static_mesh);
    }

    if (!roi.occluded_by_static_mesh) {
      const Eigen::Vector3d p_true = peer_rtk.T_world_body.translation() + true_bias_enu;
      const auto uv_true = *project_rdf_to_pixel(intr, T_ego.inverse() * p_true);
      RoiCentroidObservation obs{};
      obs.valid = true;
      obs.u_px = uv_true.x() + px_noise(rng);
      obs.v_px = uv_true.y() + px_noise(rng);
      // Inject a massive +42 px bird/glint outlier on frame 25 -> must be rejected by Mahalanobis gate!
      if (f == 25) {
        obs.u_px += 42.0;
      }
      obs.sigma_px = 2.0;
      obs.confidence = 0.88;
      obs.peak_to_sidelobe_ratio = 4.5;
      const bool accepted = kf.update_from_roi_observation(intr, T_ego, peer_rtk, roi, obs, cfg);
      if (f == 25) {
        AR_EXPECT_TRUE(!accepted);
      }
    }

    const Eigen::Vector3d p_fused = peer_rtk.T_world_body.translation() + kf.bias_enu_m();
    head_screen_px.push_back(*project_rdf_to_pixel(intr, T_ego.inverse() * p_fused));
  }

  AR_EXPECT_TRUE(kf.rejected_outliers() >= 1u);
  // Learned tangent-plane bias (Y, Z) converges within < 2.5 cm of true (-0.15, +0.09) m!
  AR_EXPECT_NEAR(kf.bias_enu_m().y(), true_bias_enu.y(), 0.025);
  AR_EXPECT_NEAR(kf.bias_enu_m().z(), true_bias_enu.z(), 0.025);

  // Evaluate second-difference high-frequency (> 15 Hz) trail-head jitter -> must be <= 0.35 px RMS!
  double d2_sq_sum = 0.0;
  int d2_cnt = 0;
  for (std::size_t i = 1; i + 1u < head_screen_px.size(); ++i) {
    // Second difference normalized by sqrt(6) matches Phase 2 high-frequency shake definition
    const Eigen::Vector2d d2 =
        (head_screen_px[i + 1u] - 2.0 * head_screen_px[i] + head_screen_px[i - 1u]) / std::sqrt(6.0);
    d2_sq_sum += d2.squaredNorm();
    ++d2_cnt;
  }
  const double hf_jitter_rms_px = std::sqrt(d2_sq_sum / std::max(1, d2_cnt));
  AR_EXPECT_TRUE(hf_jitter_rms_px <= 0.35);
}

AR_FPV_TEST(PremultipliedTranslucentTrailAndGateVulkanComposite) {
  using namespace ar_fpv;
  const auto intr = make_test_720p_intrinsics();
  VulkanMultiviewPipeline pipe;
  AR_EXPECT_TRUE(pipe.initialize(intr));

  const Sophus::SE3d T_ego = make_east_looking_cam_pose(Eigen::Vector3d(0.0, 0.0, 2.0));
  // Dark neutral gray raw video background (RGB = 30, 30, 30)
  std::vector<std::uint8_t> raw_bg(static_cast<std::size_t>(intr.width) * intr.height * 4u, 30u);
  for (std::size_t i = 3; i < raw_bg.size(); i += 4u) raw_bg[i] = 255u;

  // 1. Static tree trunk at x = 6.0 m covering y in [-1.2, -0.35] m (left side of view)
  const std::vector<Eigen::Vector3f> tree_occ = {
      {6.0f, -1.20f, 0.0f}, {6.0f, -0.35f, 0.0f}, {6.0f, -0.35f, 4.0f},
      {6.0f, -1.20f, 0.0f}, {6.0f, -0.35f, 4.0f}, {6.0f, -1.20f, 4.0f},
  };

  // 2. Opaque bright green virtual gate post at x = 16.0 m covering y in [+0.20, +0.90] m (right side)
  const Eigen::Vector4f gate_green(0.05f, 0.95f, 0.15f, 1.0f);
  const std::vector<ColoredVertexEnu> opaque_gate = {
      {{16.0f, +0.20f, 1.5f}, gate_green},
      {{16.0f, +0.90f, 1.5f}, gate_green},
      {{16.0f, +0.90f, 2.5f}, gate_green},
      {{16.0f, +0.20f, 1.5f}, gate_green},
      {{16.0f, +0.90f, 2.5f}, gate_green},
      {{16.0f, +0.20f, 2.5f}, gate_green},
  };

  // 3. Peer drone flying West->East at x = 10.0 m (behind 6m tree on left, in front of 16m gate on right!)
  PoseRingBuffer peer_ring(256, 20000);
  for (int k = 0; k <= 40; ++k) {
    StampedPoseState s{};
    s.t_us = 1000000ULL + static_cast<std::uint64_t>(k) * 40000ULL;  // 0 .. 1.6 s
    const double y = -1.10 + 2.20 * (static_cast<double>(k) / 40.0);
    s.T_world_body = Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(10.0, y, 2.0));
    peer_ring.push_state(s);
  }

  PeerGraphicsConfig pcfg{};
  pcfg.enabled = true;
  pcfg.trail_duration_s = 1.6;
  pcfg.trail_head_width_m = 0.45f;
  pcfg.trail_tail_width_m = 0.30f;
  pcfg.trail_max_alpha = 0.65f;
  pcfg.distant_reticle_enabled = false;

  PeerTrailGeometryBuilder::PeerRenderSource src{};
  src.pose_buffer = &peer_ring;
  src.accent_rgb = Eigen::Vector3f(0.96f, 0.08f, 0.90f);  // Magenta trail
  std::vector<ColoredVertexEnu> trail_tris;
  PeerTrailGeometryBuilder::build_multi_peer_translucent_triangles(
      std::span(&src, 1), T_ego, 2600000ULL, pcfg, trail_tris);
  AR_EXPECT_TRUE(!trail_tris.empty());

  std::vector<std::uint8_t> out_rgba;
  VulkanRenderMetrics metrics{};
  AR_EXPECT_TRUE(pipe.render_and_readback_rgba8(
      T_ego, raw_bg, tree_occ, opaque_gate, 1.0f, out_rgba, &metrics, trail_tris));
  AR_EXPECT_TRUE(metrics.total_gpu_ms < 5.0);

  auto read_px = [&](const Eigen::Vector3d& p_enu) -> Eigen::Vector3i {
    const auto uv = *project_rdf_to_pixel(intr, T_ego.inverse() * p_enu);
    const int x = std::clamp(static_cast<int>(std::round(uv.x())), 0, static_cast<int>(intr.width) - 1);
    const int y = std::clamp(static_cast<int>(std::round(uv.y())), 0, static_cast<int>(intr.height) - 1);
    const std::size_t idx = (static_cast<std::size_t>(y) * intr.width + static_cast<std::size_t>(x)) * 4u;
    return Eigen::Vector3i(out_rgba[idx + 0], out_rgba[idx + 1], out_rgba[idx + 2]);
  };

  // A. Behind 6m tree trunk (y = -0.75 m): 10m trail MUST be depth-occluded -> stays dark gray ~30!
  const Eigen::Vector3i px_behind_tree = read_px(Eigen::Vector3d(10.0, -0.75, 2.0));
  AR_EXPECT_TRUE(px_behind_tree.x() < 42 && px_behind_tree.z() < 42);

  // B. Unoccluded bright head (y = +0.95 m) vs fading mid-trail (y = 0.0 m): verifies disappearing fade!
  const Eigen::Vector3i px_trail_head = read_px(Eigen::Vector3d(10.0, +0.95, 2.0));
  const Eigen::Vector3i px_open_mid = read_px(Eigen::Vector3d(10.0, 0.0, 2.0));
  AR_EXPECT_TRUE(px_trail_head.x() > 130 && px_trail_head.z() > 120 && px_trail_head.y() < 55);
  AR_EXPECT_TRUE(px_open_mid.x() > 50 && px_open_mid.x() < px_trail_head.x());

  // C. Translucent 10m Magenta trail crossing IN FRONT OF 16m Green gate (x=10, y=+0.50 -> projects
  //    onto x=16, y=+0.80 inside [+0.20, +0.90] gate!): BOTH Magenta (R,B) AND Green (G) blend!
  const Eigen::Vector3i px_trail_over_gate = read_px(Eigen::Vector3d(10.0, +0.50, 2.0));
  AR_EXPECT_TRUE(px_trail_over_gate.x() > 80);   // Magenta R contribution
  AR_EXPECT_TRUE(px_trail_over_gate.y() > 110);  // Background Green gate shining through!
  AR_EXPECT_TRUE(px_trail_over_gate.z() > 75);   // Magenta B contribution
}

AR_FPV_TEST(ModularOverlayEffectsIndependentTogglesAndAmmoGatedLock) {
  using namespace ar_fpv;
  const auto intr = make_test_720p_intrinsics();
  const Sophus::SE3d T_ego = make_east_looking_cam_pose(Eigen::Vector3d(0.0, 0.0, 2.0));

  PeerGraphicsConfig cfg{};
  cfg.enabled = true;
  cfg.trail_enabled = true;
  cfg.distant_reticle_enabled = true;
  cfg.reticle_fade_in_start_m = 14.0f;
  cfg.reticle_fade_in_full_m = 20.0f;
  cfg.tracker_mode = PeerTrackerMode::kNullRtkOnly;

  PeerSwarmOverlayManager mgr(cfg);
  mgr.set_ego_drone_id("drone_a");
  mgr.configure_peer_appearance("drone_b", "#f226d9", BeaconColorPreset::electric_magenta(), 0);

  // Feed 1.0 s of trajectory for drone_b ending at 22.0 m East (both trail & distant diamond range!)
  for (int k = 0; k <= 30; ++k) {
    StampedPoseState sp{};
    sp.t_us = 1000000ULL + static_cast<std::uint64_t>(k) * 33333ULL;
    sp.T_world_body = Sophus::SE3d(
        Eigen::Quaterniond::Identity(), Eigen::Vector3d(16.0 + 0.2 * k, 0.0, 2.0));
    sp.T_world_cam = sp.T_world_body;
    mgr.ingest_peer_pose_state("drone_b", sp);
  }

  SyncedFramePacket pkt{};
  pkt.has_valid_sei = true;
  pkt.intrinsics = intr;
  pkt.pose_header.flags = PoseHeaderFlags::kPoseValid | PoseHeaderFlags::kRtkFixed;
  pkt.pose_header.t_exp_mid_us = 2000000ULL;
  pkt.pose_header.T_world_cam = FramePoseHeader::to_wire_pose(T_ego);
  pkt.pose_header.T_world_body = pkt.pose_header.T_world_cam;

  // 1. Independent Racing Toggles: Both ON > Trail-Only > Diamond-Only > Both OFF (0 tris!)
  std::vector<ColoredVertexEnu> tris_both, tris_trail_only, tris_diamond_only, tris_none;
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_both);

  cfg.trail_enabled = true;
  cfg.distant_reticle_enabled = false;
  mgr.set_config(cfg);
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_trail_only);

  cfg.trail_enabled = false;
  cfg.distant_reticle_enabled = true;
  mgr.set_config(cfg);
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_diamond_only);

  cfg.trail_enabled = false;
  cfg.distant_reticle_enabled = false;
  mgr.set_config(cfg);
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_none);

  AR_EXPECT_TRUE(tris_diamond_only.size() == 24u);  // 4 diamond sides * 6 verts
  AR_EXPECT_TRUE(tris_trail_only.size() > 60u);
  AR_EXPECT_TRUE(tris_both.size() == tris_trail_only.size() + tris_diamond_only.size());
  AR_EXPECT_TRUE(tris_none.empty());

  // Verify Airplane Contrail profile on tris_trail_only:
  // - Default head width (0.045 m) < dissipating tail width (0.24 m), expanding along wake
  // - Soft transverse plume edges feather to alpha == 0.0 while centerline starts dense (~0.90)
  //   and dissipates smoothly toward 0.0
  AR_EXPECT_TRUE(cfg.trail_head_width_m < cfg.trail_tail_width_m);
  AR_EXPECT_NEAR(cfg.trail_tail_width_m, 0.42f, 1e-4f);
  // First 6-strip ring in tris_trail_only (far-to-near sorted => farthest/oldest ring vs closest/newest):
  // Let's compare transverse width & peak alpha near the live head (x ~ 22.0 m) vs older wake (x ~ 17.5 m)
  float head_span_m = 0.0f, head_max_a = 0.0f, head_edge_min_a = 1.0f;
  float wake_span_m = 0.0f, wake_max_a = 0.0f;
  for (const auto& v : tris_trail_only) {
    const float radial_diam =
        2.0f * std::hypot(v.pos_enu_m.y(), v.pos_enu_m.z() - 2.0f);
    if (std::fabs(v.pos_enu_m.x() - 21.95f) < 0.08f) {
      head_span_m = std::max(head_span_m, radial_diam);
      head_max_a = std::max(head_max_a, v.rgba.w());
      head_edge_min_a = std::min(head_edge_min_a, v.rgba.w());
    }
    if (std::fabs(v.pos_enu_m.x() - 17.50f) < 0.12f) {
      wake_span_m = std::max(wake_span_m, radial_diam);
      wake_max_a = std::max(wake_max_a, v.rgba.w());
    }
  }
  AR_EXPECT_TRUE(head_span_m > 0.03f && head_span_m < 0.11f);  // Tight near drone exhaust
  AR_EXPECT_TRUE(wake_span_m > head_span_m * 2.0f);            // Wider as contrail expands!
  AR_EXPECT_TRUE(head_max_a > 0.75f && wake_max_a < head_max_a * 0.45f);  // Dissipates as it widens!
  AR_EXPECT_NEAR(head_edge_min_a, 0.0f, 1e-5f);                // Outer plume edge feathers to 0 alpha!

  // Perception snapshots STILL update boresight angle & range even when all racing visuals are off!
  const auto snaps = mgr.last_resolved_targets();
  AR_EXPECT_TRUE(snaps.size() == 1u);
  AR_EXPECT_TRUE(snaps[0].pose_available && snaps[0].boresight_angle_rad < 0.02);

  // 2. Battle Mode Lock-Acquisition Effect with Higher-Level Ammo, Cooldown, Team & Occlusion Gates
  EgoGameplayOverlayState gp{};
  gp.ammo_remaining = 2;
  gp.cooldown_remaining_s = 0.0f;
  gp.ability_trigger_active = true;
  PeerGameplayTargetDirective dir{};
  dir.allow_trail = false;
  dir.allow_reticle = false;
  dir.targetable = true;
  dir.lock_state = PeerLockVisualState::kAcquiring;
  dir.lock_progress_01 = 0.15f;
  gp.peer_directives["drone_b"] = dir;
  mgr.set_gameplay_overlay_state(gp);

  std::vector<ColoredVertexEnu> tris_acq_early, tris_acq_late, tris_locked;
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_acq_early);
  AR_EXPECT_TRUE(tris_acq_early.size() == 48u);  // 4 corner L-brackets * 2 arms * 6 verts

  gp.peer_directives["drone_b"].lock_progress_01 = 0.92f;
  mgr.set_gameplay_overlay_state(gp);
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_acq_late);
  AR_EXPECT_TRUE(tris_acq_late.size() == 48u);

  // Verify inward convergence: max radial extent around fused CoM shrinks as lock_progress_01 -> 1.0
  const Eigen::Vector3f com_f(22.0f, 0.0f, 2.0f);
  float max_r_early = 0.0f, max_r_late = 0.0f;
  for (const auto& v : tris_acq_early) max_r_early = std::max(max_r_early, (v.pos_enu_m - com_f).norm());
  for (const auto& v : tris_acq_late) max_r_late = std::max(max_r_late, (v.pos_enu_m - com_f).norm());
  AR_EXPECT_TRUE(max_r_late < max_r_early * 0.80f);

  // Full lock confirmation adds inner diamond pip (48 + 24 = 72 verts) in high-opacity crimson
  gp.peer_directives["drone_b"].lock_state = PeerLockVisualState::kLocked;
  gp.peer_directives["drone_b"].lock_progress_01 = 1.0f;
  mgr.set_gameplay_overlay_state(gp);
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_locked);
  AR_EXPECT_TRUE(tris_locked.size() == 72u);
  AR_EXPECT_TRUE(tris_locked[0].rgba.x() > 0.95f && tris_locked[0].rgba.w() > 0.90f);

  // Ammo depleted (ammo_remaining = 0):
  // - With trigger released -> 0 vertices (completely suppressed!)
  // - With trigger held -> muted low-alpha gray depleted bracket (no crimson lock!)
  gp.ammo_remaining = 0;
  gp.ability_trigger_active = false;
  mgr.set_gameplay_overlay_state(gp);
  std::vector<ColoredVertexEnu> tris_no_ammo_idle, tris_no_ammo_trig;
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_no_ammo_idle);
  AR_EXPECT_TRUE(tris_no_ammo_idle.empty());

  gp.ability_trigger_active = true;
  mgr.set_gameplay_overlay_state(gp);
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_no_ammo_trig);
  AR_EXPECT_TRUE(tris_no_ammo_trig.size() == 48u);
  AR_EXPECT_TRUE(tris_no_ammo_trig[0].rgba.w() <= 0.35f && tris_no_ammo_trig[0].rgba.x() < 0.65f);

  // Friendly / untargetable override suppresses lock even when ammo is restored
  gp.ammo_remaining = 3;
  gp.peer_directives["drone_b"].targetable = false;
  mgr.set_gameplay_overlay_state(gp);
  std::vector<ColoredVertexEnu> tris_friendly;
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_friendly);
  AR_EXPECT_TRUE(tris_friendly.empty());

  // Physical .glb obstacle occlusion breaks/suppresses active lock brackets automatically
  gp.peer_directives["drone_b"].targetable = true;
  mgr.set_gameplay_overlay_state(gp);
  StaticTerrainMesh wall{};
  wall.vertices_enu_m = {{10.0f, -2.0f, 0.0f}, {10.0f, +2.0f, 0.0f}, {10.0f, +2.0f, 5.0f}, {10.0f, -2.0f, 5.0f}};
  wall.indices = {0, 1, 2, 0, 2, 3};
  mgr.set_static_occlusion_mesh(wall);
  std::vector<ColoredVertexEnu> tris_occluded;
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_occluded);
  AR_EXPECT_TRUE(tris_occluded.empty());
  AR_EXPECT_TRUE(mgr.last_resolved_targets()[0].occluded_by_static_mesh);

  // 3. Custom third-party / future game-mode IPeerOverlayEffect plugin registration
  class CustomTestShieldEffect final : public IPeerOverlayEffect {
   public:
    std::string_view effect_id() const noexcept override { return "custom_shield_pip"; }
    void emit_quads(
        const PeerOverlayFrameContext&,
        std::span<const ResolvedPeerTargetView> peers,
        std::vector<DepthSortedPeerQuad>& out_quads) override {
      for (const auto& p : peers) {
        if (!p.pose_available) continue;
        const Eigen::Vector3f c = p.fused_com_enu_m.cast<float>();
        out_quads.push_back(DepthSortedPeerQuad::make(
            p.range_m,
            c + Eigen::Vector3f(0, -0.1f, -0.1f),
            c + Eigen::Vector3f(0, +0.1f, -0.1f),
            c + Eigen::Vector3f(0, +0.1f, +0.1f),
            c + Eigen::Vector3f(0, -0.1f, +0.1f),
            Eigen::Vector4f(0.1f, 0.9f, 1.0f, 0.8f),
            Eigen::Vector4f(0.1f, 0.9f, 1.0f, 0.8f)));
      }
    }
  };
  mgr.clear_overlay_effects();
  mgr.add_overlay_effect(std::make_unique<CustomTestShieldEffect>());
  AR_EXPECT_TRUE(mgr.registered_effect_ids().size() == 1u);
  std::vector<ColoredVertexEnu> tris_custom;
  mgr.process_ego_frame_and_build_triangles(pkt, T_ego, 2000000ULL, tris_custom);
  AR_EXPECT_TRUE(tris_custom.size() == 6u);
}

int main() {
  return ar_fpv::testing::run_all();
}
