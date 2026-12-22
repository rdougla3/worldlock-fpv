#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include "ar_compositor_engine.hpp"
#include "capture_stamper.hpp"
#include "kannala_brandt.hpp"
#include "pose_ring_buffer.hpp"
#include "sei_codec.hpp"
#include "static_mesh_occlusion_provider.hpp"
#include "windowed_swapchain_presenter.hpp"

namespace {

// Analytic 400 deg/s multi-axis acro snap-roll/pitch trajectory in canonical ENU / RDF.
ar_fpv::StampedPoseState eval_ground_truth_acro_state(std::uint64_t t_us) {
  constexpr double kPi = std::numbers::pi;
  const double t = static_cast<double>(t_us) * 1e-6;
  const double peak_roll_rad_s = 400.0 * (kPi / 180.0);   // ~6.981 rad/s
  const double peak_pitch_rad_s = 180.0 * (kPi / 180.0);  // ~3.142 rad/s
  const double freq = 2.0 * kPi * 1.25;                   // 1.25 Hz aggressive reversal

  const double roll = (peak_roll_rad_s / freq) * std::sin(freq * t);
  const double pitch = (peak_pitch_rad_s / freq) * (1.0 - std::cos(freq * t));

  // Base orientation: camera +Z_RDF (Forward) points East (+X_ENU, toward virtual gates at X=25m),
  // +X_RDF (Right) points South (-Y_ENU), +Y_RDF (Down) points Down (-Z_ENU). det = +1.
  Eigen::Matrix3d R_enu_rdf_east = Eigen::Matrix3d::Zero();
  R_enu_rdf_east(1, 0) = -1.0;
  R_enu_rdf_east(2, 1) = -1.0;
  R_enu_rdf_east(0, 2) = +1.0;
  const Sophus::SO3d R_base_east(R_enu_rdf_east);

  // Build smooth orientation and compute exact body-local RDF angular velocity via central diff
  auto make_rot = [&](double ts) {
    const double r = (peak_roll_rad_s / freq) * std::sin(freq * ts);
    const double p = (peak_pitch_rad_s / freq) * (1.0 - std::cos(freq * ts));
    return R_base_east * Sophus::SO3d::exp(Eigen::Vector3d(p, 0.25 * p, r));
  };

  constexpr double kEps = 1e-5;
  const Sophus::SO3d R_now = make_rot(t);
  const Sophus::SO3d R_prev = make_rot(t - kEps);
  const Sophus::SO3d R_next = make_rot(t + kEps);
  const Eigen::Vector3d omega_rdf = (R_prev.inverse() * R_next).log() / (2.0 * kEps);

  const Eigen::Vector3d pos_enu(12.0 * t, 2.5 * std::sin(2.0 * t), 3.0 + 0.5 * std::cos(2.0 * t));
  const Eigen::Vector3d vel_enu(12.0, 5.0 * std::cos(2.0 * t), -1.0 * std::sin(2.0 * t));

  ar_fpv::StampedPoseState s{};
  s.t_us = t_us;
  s.T_world_cam = Sophus::SE3d(R_now.unit_quaternion(), pos_enu);
  s.T_world_body = s.T_world_cam;
  s.omega_cam_rdf = omega_rdf;
  s.v_world_enu = vel_enu;
  s.pos_std_m = 0.015f;
  s.att_std_rad = 0.002f;
  s.flags = ar_fpv::PoseHeaderFlags::kPoseValid |
            ar_fpv::PoseHeaderFlags::kRtkFixed |
            ar_fpv::PoseHeaderFlags::kPadLocked;
  (void)roll;
  (void)pitch;
  return s;
}

}  // namespace

int main() {
  const auto t_start = std::chrono::steady_clock::now();

  ar_fpv::KannalaBrandtIntrinsics intr{};
  intr.width = 1280;
  intr.height = 720;
  intr.fx = 611.15;
  intr.fy = 611.15;
  intr.cx = 640.0;
  intr.cy = 360.0;
  intr.k = {-0.018, 0.003, -0.0004, 0.0};
  intr.max_fov_deg = 140.0;

  ar_fpv::PoseRingBuffer pose_ring(1024, 15000);
  // Populate 500 Hz fused states across a 1.0 s window [0, 1.0 s]
  for (std::uint64_t t_us = 0; t_us <= 1050000; t_us += 2000) {
    pose_ring.push_state(eval_ground_truth_acro_state(t_us));
  }

  ar_fpv::CaptureStamper stamper(pose_ring, intr.intrinsics_id);
  ar_fpv::AuSeqKeyedSeiDemuxer demuxer(64);
  ar_fpv::PyramidMultiviewConfig pyr_cfg{};
  ar_fpv::StaticMeshOcclusionProvider occ_provider(1.0f);
  ar_fpv::WindowedSwapchainPresenter win_presenter;
  ar_fpv::ArCompositorEngine compositor(pyr_cfg);
  compositor.set_occlusion_provider(&occ_provider);
  compositor.set_display_presenter(&win_presenter);

  // World-locked 3D virtual gate posts in local ENU meters
  const std::vector<Eigen::Vector3d> gate_corners_enu = {
      {25.0, -1.25, 1.75},
      {25.0, +1.25, 1.75},
      {25.0, +1.25, 4.25},
      {25.0, -1.25, 4.25},
  };
  const std::array<std::uint8_t, 8> dummy_hevc_slice = {
      0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0xD0, 0x0F};

  double sum_sq_px_err = 0.0;
  std::size_t sample_count = 0;

  // Replay 120 frames @ 120 Hz (8333 us spacing, 2000 us daylight shutter -> +1000 us t_exp_mid)
  for (std::uint64_t frame_id = 0; frame_id < 120; ++frame_id) {
    const std::uint64_t t_trig_us = 10000 + frame_id * 8333;
    const std::uint64_t t_exp_dur_us = 2000;
    const std::uint64_t t_exp_mid_us = t_trig_us + 1000;

    const auto stamped_au =
        stamper.stamp_encoded_frame(frame_id, t_trig_us, t_exp_dur_us, dummy_hevc_slice);
    if (!stamped_au.has_value()) {
      std::fprintf(stderr, "[FAIL] Failed to stamp frame %llu\n",
                   static_cast<unsigned long long>(frame_id));
      return 1;
    }

    const std::uint64_t au_seq = demuxer.ingest_access_unit(stamped_au->annex_b_bytes);
    // Simulate a dropped undecodable P-frame every 37th frame to exercise au_seq map eviction
    if (frame_id == 37) {
      continue;
    }

    const auto decoded_sei = demuxer.take_pose_for_decoded_au(au_seq);
    ar_fpv::SyncedFramePacket pkt{};
    pkt.image.width = intr.width;
    pkt.image.height = intr.height;
    pkt.has_valid_sei = decoded_sei.has_value();
    if (decoded_sei.has_value()) {
      pkt.pose_header = *decoded_sei;
    }
    pkt.intrinsics = intr;

    const ar_fpv::ResolvedRenderPose resolved = compositor.process_frame(pkt);
    const ar_fpv::StampedPoseState gt = eval_ground_truth_acro_state(t_exp_mid_us);

    const Sophus::SE3d T_cam_world_est = resolved.T_world_cam.inverse();
    const Sophus::SE3d T_cam_world_gt = gt.T_world_cam.inverse();

    for (const Eigen::Vector3d& p_enu : gate_corners_enu) {
      const auto px_gt = ar_fpv::project_rdf_to_pixel(intr, T_cam_world_gt * p_enu);
      const auto px_est = ar_fpv::project_rdf_to_pixel(intr, T_cam_world_est * p_enu);
      if (px_gt.has_value() && px_est.has_value() &&
          px_gt->x() >= 0.0 && px_gt->x() < intr.width &&
          px_gt->y() >= 0.0 && px_gt->y() < intr.height) {
        // Verify 4-face 2x2 tilted-frustum pyramid covers this visible fisheye pixel cleanly
        const Eigen::Vector3d ray_rdf =
            ar_fpv::unproject_pixel_to_unit_ray_rdf(intr, px_est->x(), px_est->y());
        const auto pyr_uv = ar_fpv::project_ray_to_pyramid_uv(pyr_cfg, ray_rdf.cast<float>());
        if (!pyr_uv.inside_frustum) {
          std::fprintf(stderr, "[FAIL] Visible fisheye ray fell outside 4-face pyramid!\n");
          return 1;
        }
        const double err_px = (*px_est - *px_gt).norm();
        sum_sq_px_err += err_px * err_px;
        ++sample_count;
      }
    }
  }

  const double rms_px = (sample_count > 0) ? std::sqrt(sum_sq_px_err / sample_count) : 999.0;
  const auto elapsed_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t_start)
                              .count();

  std::printf(
      "[ar_fpv_replay_runner] 120 frames @ 400 deg/s | samples=%zu | RMS slip=%.5f px "
      "(budget < 1.0 px) | elapsed=%.2f ms (budget < 2000 ms)\n",
      sample_count, rms_px, elapsed_ms);

  return (rms_px < 1.0 && elapsed_ms < 2000.0) ? 0 : 1;
}
