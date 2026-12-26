#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/pose_provider.hpp"

namespace ar_fpv {

// Causal SE(3) Pose Ring Buffer (Source of Truth Section 4.2):
// - Evaluates exact cubic Hermite SE(3) / SO(3) cumulative Lie-group interpolation whenever
//   measured knots bracket t_exp_mid_us (t_latest >= t_exp_mid_us), accounting for camera
//   lever-arm tangential velocity v_cam = v_body + omega_world x (p_cam - p_body).
// - Falls back without blocking NVENC to short-horizon (<= max_extrapolation_us, default 15 ms)
//   constant-twist SE(3) extrapolation when upstream EKF2/VIO transport lags.
class PoseRingBuffer final : public IPoseProvider {
 public:
  explicit PoseRingBuffer(
      std::size_t capacity = 512,
      std::uint64_t max_extrapolation_us = 15000) noexcept
      : capacity_(capacity), max_extrapolation_us_(max_extrapolation_us) {}

  void push_state(const StampedPoseState& state);

  [[nodiscard]] PoseQueryResult query_pose_at(std::uint64_t t_exp_mid_us) const override;

  [[nodiscard]] std::size_t size() const noexcept;

 private:
  std::size_t capacity_ = 512;
  std::uint64_t max_extrapolation_us_ = 15000;
  mutable std::mutex mutex_;
  std::deque<StampedPoseState> buffer_;
};

// Milestone 3-5 Hardware 1 kHz Camera-SPI IMU Tail Decorator (Source of Truth Section 4.3):
// - Forward- and backward-integrates direct camera-housing ICM-42688-P samples around delayed
//   EKF2/OpenVINS anchors so the entire exposure lookup window [t_anchor - 30 ms, t_latest_imu]
//   is a single C^2-continuous 1 kHz IMU curve with zero 1 ms delayed-EKF knot cliffs.
// - Removes both centripetal omega x (omega x r) and filtered Euler tangential alpha x r camera
//   lever-arm accelerations during 1 kHz specific-force propagation.
// - Applies covariance-aware tilt/heading attitude isolation, stationary ZARU gyro-bias locking,
//   and Mahalanobis chi^2 NLOS multipath gating against degraded tree-canopy GNSS bounces.
class ImuPropagatedPoseProvider final : public IPoseProvider {
 public:
  explicit ImuPropagatedPoseProvider(
      const Sophus::SE3d& T_body_cam_flu_rdf = Sophus::SE3d(),
      std::size_t imu_ring_capacity = 16384) noexcept
      : T_body_cam_(T_body_cam_flu_rdf),
        T_cam_body_(T_body_cam_flu_rdf.inverse()),
        imu_capacity_(imu_ring_capacity) {}

  // Calibrates isolated camera-SPI IMU turn-on gyro bias during the stationary 3s Pad Ritual.
  void set_isolated_camera_gyro_bias_rdf(const Eigen::Vector3d& b_g_cam_rdf) noexcept;
  [[nodiscard]] Eigen::Vector3d isolated_camera_gyro_bias_rdf() const noexcept;

  // Updates the calibrated body-to-camera rigid mount extrinsic after the Pre-Arm Pad Ritual.
  void set_body_to_camera_extrinsic(const Sophus::SE3d& T_body_cam_flu_rdf) noexcept;

  // Ingests a 1 kHz camera-housing SPI IMU sample (expressed in cam RDF frame).
  void push_camera_imu_sample(const CameraImuSample& sample);

  // Ingests a delayed fused EKF2/OpenVINS state and smoothly re-anchors the 1 kHz IMU window.
  void push_delayed_fused_state(const StampedPoseState& fused_state);

  [[nodiscard]] PoseQueryResult query_pose_at(std::uint64_t t_exp_mid_us) const override;

 private:
  StampedPoseState step_imu_forward_locked(
      const StampedPoseState& prev_state,
      const Eigen::Vector3d& prev_omega_rdf,
      const CameraImuSample& imu,
      Eigen::Vector3d& io_filtered_alpha_flu) const;

  StampedPoseState step_imu_backward_locked(
      const StampedPoseState& next_state,
      const Eigen::Vector3d& next_omega_rdf,
      std::uint64_t target_prev_t_us,
      const CameraImuSample& prev_imu,
      const CameraImuSample& next_imu,
      const Eigen::Vector3d& alpha_flu_est) const;

  void rebuild_propagated_tail_locked();

  Sophus::SE3d T_body_cam_{};
  Sophus::SE3d T_cam_body_{};
  std::size_t imu_capacity_ = 16384;

  mutable std::mutex mutex_;
  Eigen::Vector3d b_g_cam_rdf_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d b_a_cam_rdf_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d live_filtered_alpha_flu_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d latest_unbiased_omega_rdf_ = Eigen::Vector3d::Zero();
  double latest_specific_force_g_ = 1.0;
  double recent_maneuver_accel_g_ = 0.0;
  double recent_high_rate_rad_s_ = 0.0;
  Eigen::Vector3d pad_origin_enu_ = Eigen::Vector3d::Zero();
  std::size_t stationary_imu_streak_ = 0;
  std::size_t post_impact_rest_streak_ = 0;
  bool has_left_pad_ = false;

  bool has_anchor_ = false;
  bool has_live_tip_ = false;
  std::uint64_t last_high_prec_fix_t_us_ = 0;
  std::uint64_t last_trusted_heading_t_us_ = 0;
  std::uint64_t last_high_g_impact_t_us_ = 0;
  Eigen::Vector3d impact_anchor_pos_enu_ = Eigen::Vector3d::Zero();
  bool last_impact_clipped_fc_ = false;
  StampedPoseState anchor_state_{};
  StampedPoseState live_tip_state_{};
  std::deque<CameraImuSample> imu_tail_;
  PoseRingBuffer propagated_ring_{16384, 25000};
};

}  // namespace ar_fpv
