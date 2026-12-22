#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <sophus/se3.hpp>

namespace ar_fpv {

// Canonical Coordinate Frame Contract (see docs/ar_fpv_source_of_truth.md Section 3):
// - world (Arena Datum): ENU (+X East, +Y North, +Z Up; (0,0,0) at Launch Pad)
// - body  (Airframe):    FLU (+X Forward, +Y Left, +Z Up; ROS 2 REP-103)
// - cam   (Optical):     RDF (+X Right, +Y Down, +Z Forward; Kalibr/OpenCV & Vulkan Clip Space)

inline Eigen::Matrix3d rotation_enu_from_ned() noexcept {
  Eigen::Matrix3d R;
  // det(R) = +1 (proper SO(3) rotation)
  R << 0.0, 1.0, 0.0,
       1.0, 0.0, 0.0,
       0.0, 0.0, -1.0;
  return R;
}

inline Eigen::Matrix3d rotation_flu_from_frd() noexcept {
  // 180 deg rotation about +X: Y -> -Y, Z -> -Z (det = +1)
  return Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();
}

inline Eigen::Matrix3d rotation_rdf_from_isaac_usd_cam() noexcept {
  // Isaac Sim USD camera is (+X Right, +Y Up, -Z Forward).
  // Flipping Y and Z yields RDF (+X Right, +Y Down, +Z Forward), det = +1.
  return Eigen::Vector3d(1.0, -1.0, -1.0).asDiagonal();
}

inline Eigen::Vector3d ned_to_enu_vec(const Eigen::Vector3d& v_ned) noexcept {
  return Eigen::Vector3d(v_ned.y(), v_ned.x(), -v_ned.z());
}

inline Eigen::Vector3d enu_to_ned_vec(const Eigen::Vector3d& v_enu) noexcept {
  return Eigen::Vector3d(v_enu.y(), v_enu.x(), -v_enu.z());
}

inline Eigen::Vector3d frd_to_flu_vec(const Eigen::Vector3d& v_frd) noexcept {
  return Eigen::Vector3d(v_frd.x(), -v_frd.y(), -v_frd.z());
}

// Converts PX4 pose T_ned_frd (body FRD expressed in world NED) into canonical T_enu_flu.
inline Sophus::SE3d px4_ned_frd_to_enu_flu(const Sophus::SE3d& T_ned_frd) noexcept {
  const Eigen::Matrix3d R_enu_ned = rotation_enu_from_ned();
  const Eigen::Matrix3d R_frd_flu = rotation_flu_from_frd();  // symmetric: R^-1 == R
  const Eigen::Matrix3d R_enu_flu = R_enu_ned * T_ned_frd.rotationMatrix() * R_frd_flu;
  const Eigen::Vector3d t_enu = R_enu_ned * T_ned_frd.translation();
  return Sophus::SE3d(Eigen::Quaterniond(R_enu_flu).normalized(), t_enu);
}

// Converts Isaac Sim USD camera pose in ENU world (T_enu_usdcam) into canonical T_enu_rdf.
inline Sophus::SE3d isaac_enu_usdcam_to_enu_rdf(const Sophus::SE3d& T_enu_usdcam) noexcept {
  const Eigen::Matrix3d R_usd_rdf = rotation_rdf_from_isaac_usd_cam();  // symmetric
  const Eigen::Matrix3d R_enu_rdf = T_enu_usdcam.rotationMatrix() * R_usd_rdf;
  return Sophus::SE3d(Eigen::Quaterniond(R_enu_rdf).normalized(), T_enu_usdcam.translation());
}

}  // namespace ar_fpv
