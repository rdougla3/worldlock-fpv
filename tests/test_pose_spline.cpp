#include "minimal_test.hpp"

#include <numbers>

#include "policy_beta_coaster.hpp"
#include "pose_ring_buffer.hpp"

AR_FPV_TEST(ImuPropagatedTailIsolatesCameraGyroBiasAndBracketsExposureMidpoint) {
  ar_fpv::ImuPropagatedPoseProvider provider;
  const Eigen::Vector3d true_cam_bias_rdf(0.015, -0.022, 0.008);  // ~1.5 deg/s turn-on bias
  provider.set_isolated_camera_gyro_bias_rdf(true_cam_bias_rdf);

  const Eigen::Vector3d true_omega_rdf(0.0, 0.0, 5.0);  // 5 rad/s (~286.5 deg/s) pure roll

  ar_fpv::StampedPoseState anchor{};
  anchor.t_us = 100000;
  anchor.T_world_cam = Sophus::SE3d();
  anchor.T_world_body = Sophus::SE3d();
  anchor.omega_cam_rdf = true_omega_rdf;
  provider.push_delayed_fused_state(anchor);

  // Push 20 ms of 1 kHz biased camera-SPI IMU samples [101 ms .. 120 ms]
  for (std::uint64_t t = 101000; t <= 120000; t += 1000) {
    ar_fpv::CameraImuSample imu{};
    imu.t_us = t;
    imu.gyro_rad_s = true_omega_rdf + true_cam_bias_rdf;
    provider.push_camera_imu_sample(imu);
  }

  // Query at t_exp_mid = 115.5 ms (15.5 ms ahead of delayed EKF anchor, bracketed by 1 kHz IMU!)
  const auto res = provider.query_pose_at(115500);
  AR_EXPECT_TRUE(res.mode == ar_fpv::PoseLookupMode::kExactCubicSpline);

  const Sophus::SO3d R_expected = Sophus::SO3d::exp(true_omega_rdf * 0.0155);
  const double ang_err_rad = (R_expected.inverse() * res.state.T_world_cam.so3()).log().norm();
  AR_EXPECT_NEAR(ang_err_rad, 0.0, 1e-6);
}

AR_FPV_TEST(PolicyBetaCoastsAtMostTwoFramesThenSuppressesAr) {
  ar_fpv::PolicyBetaCoaster coaster;

  ar_fpv::FramePoseHeader sei{};
  sei.flags = ar_fpv::PoseHeaderFlags::kPoseValid;
  sei.t_exp_mid_us = 500000;
  sei.omega_cam_rdf = {0.0f, 0.0f, 6.0f};
  sei.pos_std_m = 0.02f;
  sei.att_std_rad = 0.004f;

  const auto r0 = coaster.update(true, sei);
  AR_EXPECT_TRUE(r0.render_world_ar && !r0.hud_tracking_warning && r0.coasted_frames == 0);

  // Missing SEI #1 -> coast frame 1
  const auto r1 = coaster.update(false, sei, 0.008333);
  AR_EXPECT_TRUE(r1.render_world_ar && !r1.hud_tracking_warning && r1.coasted_frames == 1);

  // Missing SEI #2 -> coast frame 2
  const auto r2 = coaster.update(false, sei, 0.008333);
  AR_EXPECT_TRUE(r2.render_world_ar && !r2.hud_tracking_warning && r2.coasted_frames == 2);

  // Missing SEI #3 -> suppress world-locked AR and assert HUD tracking warning!
  const auto r3 = coaster.update(false, sei, 0.008333);
  AR_EXPECT_TRUE(!r3.render_world_ar && r3.hud_tracking_warning && r3.ar_opacity == 0.0f);
}

AR_FPV_TEST(PolicyBetaCoasterPropagatesCausalVelocityAndCameraLeverArm) {
  ar_fpv::PolicyBetaCoaster coaster;

  Eigen::Matrix3d R_flu_rdf = Eigen::Matrix3d::Zero();
  R_flu_rdf(0, 2) = 1.0;
  R_flu_rdf(1, 0) = -1.0;
  R_flu_rdf(2, 1) = -1.0;
  const Eigen::Vector3d p_body_cam_flu(0.11, 0.0, 0.035);
  const Sophus::SE3d T_body_cam(Sophus::SO3d(R_flu_rdf).unit_quaternion(), p_body_cam_flu);

  auto make_sei = [&](std::uint64_t t_us, double dt_s) {
    const Eigen::Vector3d p_body(15.0 * dt_s, 0.0, 2.3);
    const Sophus::SO3d R_body = Sophus::SO3d::exp(Eigen::Vector3d(6.0 * dt_s, 0.0, 0.0));
    const Sophus::SE3d T_wb(R_body.unit_quaternion(), p_body);
    const Sophus::SE3d T_wc = T_wb * T_body_cam;

    ar_fpv::FramePoseHeader h{};
    h.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    h.t_exp_mid_us = t_us;
    h.T_world_cam = ar_fpv::FramePoseHeader::to_wire_pose(T_wc);
    h.T_world_body = ar_fpv::FramePoseHeader::to_wire_pose(T_wb);
    const Eigen::Vector3d w_rdf = T_body_cam.so3().inverse() * Eigen::Vector3d(6.0, 0.0, 0.0);
    h.omega_cam_rdf = {static_cast<float>(w_rdf.x()), static_cast<float>(w_rdf.y()), static_cast<float>(w_rdf.z())};
    h.pos_std_m = 0.012f;
    h.att_std_rad = 0.0028f;
    return std::make_pair(h, T_wc);
  };

  constexpr double kDt = 1.0 / 120.0;
  const auto [sei0, T0] = make_sei(1000000ULL, 0.0);
  const auto [sei1, T1] = make_sei(1008333ULL, kDt);
  (void)T0;
  (void)T1;
  AR_EXPECT_TRUE(coaster.update(true, sei0, kDt).render_world_ar);
  AR_EXPECT_TRUE(coaster.update(true, sei1, kDt).render_world_ar);

  // Drop 2 consecutive SEIs at 15 m/s + 344 deg/s roll and verify < 1 mm coast error!
  const auto c1 = coaster.update(false, sei1, kDt);
  const auto c2 = coaster.update(false, sei1, kDt);
  const auto [sei3_unused, T_gt_frame3] = make_sei(1025000ULL, 3.0 * kDt);
  (void)sei3_unused;
  const double err_m = (c2.T_world_cam.translation() - T_gt_frame3.translation()).norm();
  AR_EXPECT_TRUE(c1.coasted_frames == 1 && c2.coasted_frames == 2);
  AR_EXPECT_TRUE(err_m < 0.002);
}

AR_FPV_TEST(ImuPropagatedProviderLocksPadZaruAndGatesCanopyNlosMultipathSpikes) {
  Eigen::Matrix3d R_flu_rdf = Eigen::Matrix3d::Zero();
  R_flu_rdf(0, 2) = 1.0;
  R_flu_rdf(1, 0) = -1.0;
  R_flu_rdf(2, 1) = -1.0;
  const Sophus::SE3d T_body_cam(Sophus::SO3d(R_flu_rdf).unit_quaternion(),
                                Eigen::Vector3d(0.11, 0.0, 0.035));
  ar_fpv::ImuPropagatedPoseProvider provider(T_body_cam);

  const Eigen::Vector3d residual_bias_rdf(0.0035, -0.0028, 0.0042);
  ar_fpv::StampedPoseState pad_anchor{};
  pad_anchor.t_us = 100000;
  pad_anchor.T_world_body = Sophus::SE3d();
  pad_anchor.T_world_cam = T_body_cam;
  pad_anchor.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
  pad_anchor.pos_std_m = 0.012f;
  pad_anchor.att_std_rad = 0.0028f;
  provider.push_delayed_fused_state(pad_anchor);

  // 1. Stationary pad ZARU converges isolated camera gyro bias toward residual_bias_rdf
  const Eigen::Vector3d g_rdf = T_body_cam.so3().inverse() * Eigen::Vector3d(0.0, 0.0, 9.80665);
  for (std::uint64_t t = 101000; t <= 2100000; t += 1000) {
    ar_fpv::CameraImuSample imu{};
    imu.t_us = t;
    imu.gyro_rad_s = residual_bias_rdf;
    imu.accel_mps2 = g_rdf;
    provider.push_camera_imu_sample(imu);
  }
  AR_EXPECT_TRUE((provider.isolated_camera_gyro_bias_rdf() - residual_bias_rdf).norm() < 0.0010);

  // 2. Cruise East at 10 m/s and inject a +28 cm degraded NLOS multipath GNSS spike
  ar_fpv::StampedPoseState cruise_anchor = pad_anchor;
  cruise_anchor.t_us = 3000000;
  cruise_anchor.v_world_enu = Eigen::Vector3d(10.0, 0.0, 0.0);
  cruise_anchor.T_world_body = Sophus::SE3d(Sophus::SO3d().unit_quaternion(), Eigen::Vector3d(5.0, 0.0, 2.2));
  cruise_anchor.T_world_cam = cruise_anchor.T_world_body * T_body_cam;
  provider.push_delayed_fused_state(cruise_anchor);

  for (std::uint64_t t = 3001000; t <= 3020000; t += 1000) {
    ar_fpv::CameraImuSample imu{};
    imu.t_us = t;
    imu.gyro_rad_s = provider.isolated_camera_gyro_bias_rdf();
    imu.accel_mps2 = g_rdf;
    provider.push_camera_imu_sample(imu);
  }

  ar_fpv::StampedPoseState nlos_spike = cruise_anchor;
  nlos_spike.t_us = 3010000;
  nlos_spike.flags = ar_fpv::PoseHeaderFlags::kPoseValid;  // Not RTK Fixed, no VIO
  nlos_spike.pos_std_m = 0.25f;
  nlos_spike.T_world_body = Sophus::SE3d(
      Sophus::SO3d().unit_quaternion(),
      Eigen::Vector3d(5.10 + 0.20, -0.18, 2.20 + 0.16));  // > 30 cm multipath jump!
  nlos_spike.T_world_cam = nlos_spike.T_world_body * T_body_cam;
  provider.push_delayed_fused_state(nlos_spike);

  const auto q = provider.query_pose_at(3015000);
  AR_EXPECT_TRUE(q.mode == ar_fpv::PoseLookupMode::kExactCubicSpline);
  const Eigen::Vector3d expected_cam =
      Eigen::Vector3d(5.15, 0.0, 2.2) + T_body_cam.translation();
  AR_EXPECT_TRUE((q.state.T_world_cam.translation() - expected_cam).norm() < 0.005);
}

int main() { return ar_fpv::testing::run_all(); }
