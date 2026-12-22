#include "pad_calibrator.hpp"

#include <cmath>

namespace ar_fpv {

std::optional<Sophus::SE3d> PadCalibrator::compute_board_pose_in_enu(
    const Eigen::Vector3d& pin_left_enu_m,
    const Eigen::Vector3d& pin_right_enu_m,
    const Eigen::Vector3d& board_center_enu_m,
    double min_baseline_m) noexcept {
  Eigen::Vector3d horiz_right = pin_right_enu_m - pin_left_enu_m;
  horiz_right.z() = 0.0;  // Level vertical board projected onto local ENU horizontal plane
  const double baseline_m = horiz_right.norm();
  if (!std::isfinite(baseline_m) || baseline_m < min_baseline_m) {
    return std::nullopt;
  }

  const Eigen::Vector3d x_board_enu = horiz_right / baseline_m;
  const Eigen::Vector3d y_board_enu(0.0, 0.0, -1.0);  // Vertical down in ENU (+Z is Up)
  const Eigen::Vector3d z_board_enu = x_board_enu.cross(y_board_enu).normalized();

  Eigen::Matrix3d R_enu_board;
  R_enu_board.col(0) = x_board_enu;
  R_enu_board.col(1) = y_board_enu;
  R_enu_board.col(2) = z_board_enu;
  return Sophus::SE3d(Eigen::Quaterniond(R_enu_board).normalized(), board_center_enu_m);
}

Sophus::SE3d PadCalibrator::resolve_pad_camera_pose_enu(
    const Sophus::SE3d& T_enu_board,
    const Sophus::SE3d& T_cam_rdf_board) noexcept {
  return T_enu_board * T_cam_rdf_board.inverse();
}

}  // namespace ar_fpv
