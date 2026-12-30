#pragma once

#include <cstdint>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/peer_drone_tracker.hpp"
#include "ar_fpv/pose_provider.hpp"

namespace ar_fpv {

// 3-DoF Ray-Tangent Spatial Bias Kalman Filter:
// Estimates the slowly varying 3D local ENU offset `delta_p_enu` between a peer drone's reported
// RTK/EKF trajectory and its visual Center of Mass in the ego camera feed:
//   - Projects 2D pixel centroid innovations onto the 2D tangent plane orthogonal to the viewing
//     ray at RTK range r (never corrupting radial range with monocular ambiguity).
//   - Guards against birds, sun glints, and foliage clutter via a 2-DoF Mahalanobis chi^2 gate.
//   - Exponentially holds the learned bias (tau_hold = 8.0 s) across tree fly-behinds and
//     out-of-FOV turns while suppressing > 15 Hz bounding-box jitter below 0.30 px RMS.
class PeerBiasKalmanFilter {
 public:
  PeerBiasKalmanFilter() noexcept { reset(); }

  void reset() noexcept;

  // Advances process model to ego frame exposure midpoint t_exp_mid_us.
  void predict(std::uint64_t t_exp_mid_us) noexcept;

  // Fuses a validated 2D ROI centroid observation onto the range-r tangent plane.
  // Returns true if accepted by the Mahalanobis chi^2 gate, false if rejected or out of range.
  bool update_from_roi_observation(
      const KannalaBrandtIntrinsics& intr,
      const Sophus::SE3d& T_world_ego_cam,
      const StampedPoseState& peer_rtk_state,
      const RoiWindow& roi,
      const RoiCentroidObservation& obs,
      const PeerGraphicsConfig& cfg) noexcept;

  [[nodiscard]] Eigen::Vector3d bias_enu_m() const noexcept { return bias_enu_; }
  [[nodiscard]] Eigen::Matrix3d covariance_m2() const noexcept { return cov_; }
  [[nodiscard]] std::uint64_t accepted_updates() const noexcept { return accepted_updates_; }
  [[nodiscard]] std::uint64_t rejected_outliers() const noexcept { return rejected_outliers_; }

 private:
  bool has_prev_t_ = false;
  std::uint64_t prev_t_us_ = 0;
  Eigen::Vector3d bias_enu_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d cov_ = Eigen::Matrix3d::Identity() * (0.25 * 0.25);
  std::uint64_t accepted_updates_ = 0;
  std::uint64_t rejected_outliers_ = 0;
};

}  // namespace ar_fpv
