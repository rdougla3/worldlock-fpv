#pragma once

#include <optional>

#include <Eigen/Core>
#include <sophus/se3.hpp>

namespace ar_fpv {

// Pre-Arm Pad Origin Ritual Solver (Source of Truth Section 3):
// Given two ground-surveyed RTK points on the vertical AprilTag calibration board rig in True
// Geographic ENU (baseline >= 1.5 m -> < 0.1 deg azimuth) and the camera-to-board PnP transform
// T_cam_board (board frame expressed in cam RDF), resolves exact camera pose T_enu_cam on the pad
// without relying on a short 5" airframe dual-antenna GNSS baseline.
class PadCalibrator {
 public:
  // Board local frame convention:
  //   +X_board: horizontal right along board face (from left survey pin p_left_enu to p_right_enu)
  //   +Y_board: vertical down toward Launch Pad ground plane (consistent with AprilTag / OpenCV)
  //   +Z_board: horizontal into board (away from camera looking at the front face)
  [[nodiscard]] static std::optional<Sophus::SE3d> compute_board_pose_in_enu(
      const Eigen::Vector3d& pin_left_enu_m,
      const Eigen::Vector3d& pin_right_enu_m,
      const Eigen::Vector3d& board_center_enu_m,
      double min_baseline_m = 1.0) noexcept;

  // Solves T_enu_cam = T_enu_board * (T_cam_board)^-1 during the 3-second pre-arm pad check.
  [[nodiscard]] static Sophus::SE3d resolve_pad_camera_pose_enu(
      const Sophus::SE3d& T_enu_board,
      const Sophus::SE3d& T_cam_rdf_board) noexcept;
};

}  // namespace ar_fpv
