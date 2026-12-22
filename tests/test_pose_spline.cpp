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

int main() { return ar_fpv::testing::run_all(); }
