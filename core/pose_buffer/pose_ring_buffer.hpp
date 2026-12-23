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
//   measured knots bracket t_exp_mid_us (t_latest >= t_exp_mid_us).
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

// Milestone 3 & Hardware 1 kHz Camera-SPI IMU Tail Decorator (Source of Truth Section 4.3):
// Forward-integrates direct camera-housing ICM-42688-P samples ahead of delayed EKF2/OpenVINS
// states into an internal PoseRingBuffer while keeping camera-IMU turn-on gyro bias strictly
// isolated from soft-mounted flight-controller IMU biases.
class ImuPropagatedPoseProvider final : public IPoseProvider {
 public:
  explicit ImuPropagatedPoseProvider(
      const Sophus::SE3d& T_body_cam_flu_rdf = Sophus::SE3d(),
      std::size_t imu_ring_capacity = 2048) noexcept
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

  // Ingests a delayed fused EKF2/OpenVINS state and immediately re-propagates the 1 kHz IMU tail.
  void push_delayed_fused_state(const StampedPoseState& fused_state);

  [[nodiscard]] PoseQueryResult query_pose_at(std::uint64_t t_exp_mid_us) const override;

 private:
  void rebuild_propagated_tail_locked();

  Sophus::SE3d T_body_cam_{};
  Sophus::SE3d T_cam_body_{};
  std::size_t imu_capacity_ = 400;

  mutable std::mutex mutex_;
  Eigen::Vector3d b_g_cam_rdf_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d b_a_cam_rdf_ = Eigen::Vector3d::Zero();
  bool has_anchor_ = false;
  StampedPoseState anchor_state_{};
  std::deque<CameraImuSample> imu_tail_;
  PoseRingBuffer propagated_ring_{4096, 15000};
};

}  // namespace ar_fpv
