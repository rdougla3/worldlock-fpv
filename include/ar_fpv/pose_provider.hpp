#pragma once

#include <cstdint>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/frame_pose_header.hpp"

namespace ar_fpv {

struct CameraImuSample {
  std::uint64_t t_us = 0;             // Air monotonic FSYNC steady clock (microseconds)
  Eigen::Vector3d gyro_rad_s = Eigen::Vector3d::Zero();   // Measured angular velocity in cam/IMU frame
  Eigen::Vector3d accel_mps2 = Eigen::Vector3d::Zero();   // Measured specific force in cam/IMU frame
};

struct StampedPoseState {
  std::uint64_t t_us = 0;
  Sophus::SE3d T_world_cam{};         // Canonical RDF -> ENU
  Sophus::SE3d T_world_body{};        // Canonical FLU -> ENU
  Eigen::Vector3d omega_cam_rdf = Eigen::Vector3d::Zero();  // rad/s in local cam (RDF)
  Eigen::Vector3d v_world_enu = Eigen::Vector3d::Zero();    // m/s in world (ENU)
  float pos_std_m = 0.0f;
  float att_std_rad = 0.0f;
  std::uint8_t flags = PoseHeaderFlags::kPoseValid;
};

enum class PoseLookupMode : std::uint8_t {
  kUnavailable = 0,
  kExactCubicSpline = 1,      // t_latest >= t_query + dt_knot (measured knots bracket t_query)
  kConstantTwistFallback = 2  // Non-blocking short-horizon (<= 15 ms) SE(3) exponential extrapolation
};

struct PoseQueryResult {
  PoseLookupMode mode = PoseLookupMode::kUnavailable;
  StampedPoseState state{};
  double extrapolation_horizon_ms = 0.0;
};

class IPoseProvider {
 public:
  virtual ~IPoseProvider() = default;

  // Non-blocking historical pose lookup at exact camera exposure midpoint t_exp_mid_us.
  [[nodiscard]] virtual PoseQueryResult query_pose_at(std::uint64_t t_exp_mid_us) const = 0;
};

}  // namespace ar_fpv
