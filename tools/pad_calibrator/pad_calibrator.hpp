#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/pose_provider.hpp"

namespace ar_fpv {

struct AprilTagTargetSpec {
  int id = 0;
  Eigen::Vector3d center_board_m = Eigen::Vector3d::Zero();
  double tag_size_m = 0.22;
};

struct AprilTagBoardLayout {
  Eigen::Vector3d pin_left_enu_m{1.60, +0.90, 0.00};
  Eigen::Vector3d pin_right_enu_m{1.60, -0.90, 0.00};
  Eigen::Vector3d board_center_enu_m{1.60, 0.00, 0.92};
  std::vector<AprilTagTargetSpec> tags;

  [[nodiscard]] static AprilTagBoardLayout default_2x2_tag36h11();
  [[nodiscard]] static std::optional<AprilTagBoardLayout> load_from_manifest_json(
      const std::string& manifest_json_path);
};

struct FisheyeBoardPnpResult {
  bool valid = false;
  int detected_tag_count = 0;
  double reprojection_rms_px = 0.0;
  Sophus::SE3d T_cam_rdf_board{};
  Sophus::SE3d T_enu_cam_rdf{};
};

// Complete calibration parameters locked during the 3-second Pre-Arm Pad Origin Ritual
// (strictly derived from visual AprilTag solvePnP + stationary 1 kHz camera-SPI IMU + raw pad EKF2,
// with zero access to hidden simulator ground truth).
struct PreArmPadCalibrationResult {
  bool valid = false;
  int frames_used = 0;
  int tags_detected = 0;
  double pnp_reprojection_rms_px = 0.0;

  // Solved camera & airframe poses on the Launch Pad in True Geographic ENU
  Sophus::SE3d T_enu_cam_pad{};
  Sophus::SE3d T_enu_body_pad{};

  // Calibrated rigid physical body-to-camera mount extrinsic (absorbs +1.8 deg pitch perturbation!)
  Sophus::SE3d T_body_flu_cam_rdf_calibrated{};
  double calibrated_cam_uptilt_deg = 0.0;

  // Rigid horizontal-yaw + 3D translation datum alignment from raw EKF ENU -> True Arena ENU:
  //   p_true_enu = R_z(ekf_to_true_yaw_rad) * p_ekf_body_enu + ekf_to_true_translation_enu_m
  //   R_true_enu_flu = R_z(ekf_to_true_yaw_rad) * R_ekf_enu_flu
  double ekf_to_true_yaw_rad = 0.0;
  Eigen::Matrix3d R_true_from_ekf_enu = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_true_from_ekf_enu_m = Eigen::Vector3d::Zero();

  // Isolated stationary camera-housing SPI IMU (ICM-42688-P) turn-on gyro bias in cam RDF
  Eigen::Vector3d isolated_cam_gyro_bias_rdf_rad_s = Eigen::Vector3d::Zero();
};

// Pre-Arm Pad Origin Ritual Solver (Source of Truth Section 3):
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

  // Detects tag36h11 markers in an 8-bit grayscale/NV12-luma fisheye frame and solves exact multi-tag
  // Kannala-Brandt (kb4) SE(3) PnP via Schweighofer-Pinz initialization + damped Gauss-Newton
  // (with optional 1 kHz stationary accelerometer gravity-up prior in cam RDF to eliminate planar
  // foreshortening pitch/roll scatter!).
  [[nodiscard]] static FisheyeBoardPnpResult detect_and_solve_fisheye_pnp(
      std::span<const std::uint8_t> gray_luma,
      std::uint32_t width,
      std::uint32_t height,
      std::uint32_t stride,
      const KannalaBrandtIntrinsics& intr,
      const AprilTagBoardLayout& board = AprilTagBoardLayout::default_2x2_tag36h11(),
      const Eigen::Vector3d* optional_gravity_up_cam_rdf = nullptr);

  // Estimates isolated stationary camera-SPI IMU turn-on gyro bias with outlier motion rejection.
  [[nodiscard]] static std::optional<Eigen::Vector3d> estimate_stationary_camera_gyro_bias_rdf(
      std::span<const CameraImuSample> stationary_imu_samples,
      double max_rate_deviation_rad_s = 0.05) noexcept;

  // Executes the full 3-second Pre-Arm Pad Origin Ritual:
  // Locks True-ENU camera/body datum (< 1 cm, < 0.15 deg yaw), physical camera mount pitch offset,
  // and isolated camera-SPI IMU turn-on gyro bias.
  [[nodiscard]] static PreArmPadCalibrationResult execute_pre_arm_pad_ritual(
      std::span<const std::uint8_t> pad_gray_luma,
      std::uint32_t width,
      std::uint32_t height,
      std::uint32_t stride,
      const KannalaBrandtIntrinsics& intr,
      const AprilTagBoardLayout& board,
      std::span<const CameraImuSample> stationary_cam_imu_samples,
      const Sophus::SE3d& raw_pad_ekf_T_ned_frd,
      const Eigen::Vector3d& p_body_cam_flu_m,
      const Eigen::Vector3d& p_body_gnss_flu_m,
      bool ekf_reports_antenna_position = true);

  [[nodiscard]] static PreArmPadCalibrationResult execute_pre_arm_pad_ritual_from_pnp(
      const FisheyeBoardPnpResult& pnp,
      int frames_used,
      std::span<const CameraImuSample> stationary_cam_imu_samples,
      const Sophus::SE3d& raw_pad_ekf_T_ned_frd,
      const Eigen::Vector3d& p_body_cam_flu_m,
      const Eigen::Vector3d& p_body_gnss_flu_m,
      bool ekf_reports_antenna_position = true,
      int min_required_tags = 1);

  // Applies the locked Pre-Arm Pad Calibration + GNSS lever-arm compensation to a live PX4 NED/FRD
  // fused state, outputting a canonical ENU/FLU/RDF StampedPoseState ready for ImuPropagatedPoseProvider.
  [[nodiscard]] static StampedPoseState align_live_px4_state_to_true_enu(
      std::uint64_t t_state_us,
      const Sophus::SE3d& raw_T_ned_frd,
      const Eigen::Vector3d& raw_v_ned_m_s,
      const Eigen::Vector3d& raw_omega_frd_rad_s,
      float pos_std_m,
      float att_std_rad,
      bool rtk_fixed,
      const PreArmPadCalibrationResult& pad_calib,
      const Eigen::Vector3d& p_body_gnss_flu_m,
      bool ekf_reports_antenna_position = true) noexcept;
};

}  // namespace ar_fpv
