#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/pose_provider.hpp"

namespace ar_fpv {

enum class SimulatedRtkMode : std::uint8_t {
  kRtkFixed = 0,         // ~1.2 cm 1-sigma single-antenna RTK Fixed
  kCanopyMultipath = 1,  // Tree-line multipath wander (~20-35 cm)
  kCanopyDropout = 2,    // Complete GNSS loss under dense canopy
};

struct NoCheatInjectorConfig {
  std::uint64_t rng_seed = 20261222ULL;

  // Nominal CAD mount vs. actual physical mount (+1.8 deg pitch perturbation per Task 3.3)
  Eigen::Vector3d p_body_cam_flu_m{0.11, 0.00, 0.035};
  double nominal_cam_uptilt_deg = 28.0;
  double mount_pitch_perturbation_deg = +1.8;  // Actual physical uptilt = 29.8 deg

  // +8.0 ms camera software/transport clock offset relative to monotonic IMU clock
  std::int64_t camera_clock_offset_us = +8000;

  // 1 kHz Camera-Housing SPI IMU (ICM-42688-P) isolated turn-on bias & white noise
  Eigen::Vector3d true_cam_gyro_bias_rdf_rad_s{+0.018, -0.014, +0.011};
  double gyro_noise_std_rad_s = 0.0028;
  double accel_noise_std_m_s2 = 0.0080;

  // Single-antenna RTK GNSS with 5.0 cm lever arm in body FLU (||(-0.04, 0, +0.03)|| = 0.05 m)
  Eigen::Vector3d p_body_gnss_flu_m{-0.04, 0.00, +0.03};
  double rtk_fixed_pos_std_m = 0.012;
  double canopy_multipath_std_m = 0.22;
  SimulatedRtkMode rtk_mode = SimulatedRtkMode::kRtkFixed;

  // Pre-ritual PX4 magnetometer / single-antenna pad yaw error & datum offset before Pad Ritual
  double initial_ekf_yaw_offset_deg = +3.4;
  Eigen::Vector3d initial_ekf_datum_offset_enu_m{+0.04, -0.03, +0.06};
  std::uint64_t ekf_fusion_delay_us = 10000;  // 10 ms upstream EKF2 fusion latency
};

// Hidden simulator ground-truth body kinematics at monotonic timestamp t_true_us (NEVER exposed to
// Air Unit or Ground Station; accessible only to NoCheatSensorInjector and post-run Grader).
struct HiddenGroundTruthBodyState {
  std::uint64_t t_true_us = 0;
  Sophus::SE3d T_enu_body_flu{};
  Eigen::Vector3d v_enu_m_s = Eigen::Vector3d::Zero();
  Eigen::Vector3d a_enu_m_s2 = Eigen::Vector3d::Zero();
  Eigen::Vector3d omega_body_flu_rad_s = Eigen::Vector3d::Zero();
};

struct PerturbedGnssSample {
  std::uint64_t t_meas_us = 0;
  Eigen::Vector3d p_antenna_enu_m = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_antenna_enu_m_s = Eigen::Vector3d::Zero();
  float pos_std_m = 0.012f;
  bool rtk_fixed = true;
};

//Delayed PX4 EKF2 output in native PX4 NED world / FRD body coordinates (requiring mandatory
// px4_ned_frd_to_enu_flu boundary conversion + lever-arm & Pad Ritual datum alignment on Air Unit).
struct PerturbedPx4Ekf2StateNedFrd {
  std::uint64_t t_state_us = 0;      // True physical timestamp of state
  std::uint64_t t_arrival_us = 0;    // Delayed arrival timestamp at Air Unit (>= t_state_us)
  Sophus::SE3d T_ned_frd{};          // Perturbed by uncalibrated pad datum/yaw + GNSS lever-arm if raw
  Eigen::Vector3d v_ned_m_s = Eigen::Vector3d::Zero();
  Eigen::Vector3d omega_frd_rad_s = Eigen::Vector3d::Zero();
  float pos_std_m = 0.015f;
  float att_std_rad = 0.003f;
  bool rtk_fixed = true;
};

struct VisualAngularRateSample {
  std::uint64_t t_cam_reported_us = 0;  // Includes perturbed +8 ms camera clock offset
  double omega_norm_rad_s = 0.0;
};

struct StampedVisualOrientationSample {
  std::uint64_t t_cam_reported_us = 0;
  Sophus::SO3d R_cam_rdf_target{};  // Undifferentiated 3D target/board pose in cam RDF
};

class NoCheatSensorInjector {
 public:
  explicit NoCheatSensorInjector(const NoCheatInjectorConfig& cfg = NoCheatInjectorConfig{});

  [[nodiscard]] const NoCheatInjectorConfig& config() const noexcept { return cfg_; }

  void set_rtk_mode(SimulatedRtkMode mode) noexcept { cfg_.rtk_mode = mode; }

  // Nominal CAD mount (what an uncalibrated Air Unit assumes before Pad Ritual)
  [[nodiscard]] Sophus::SE3d nominal_T_body_flu_cam_rdf() const noexcept;

  // Actual physical mount including +1.8 deg camera pitch perturbation
  [[nodiscard]] Sophus::SE3d true_physical_T_body_flu_cam_rdf() const noexcept;

  // Computes hidden exact ground-truth camera pose T_enu_cam_rdf(t_true_us)
  [[nodiscard]] Sophus::SE3d hidden_ground_truth_T_enu_cam_rdf(
      const HiddenGroundTruthBodyState& gt_body) const noexcept;

  // Perturbs true exposure midpoint timestamp by the simulated camera clock offset (+8 ms)
  [[nodiscard]] std::uint64_t reported_camera_timestamp_us(
      std::uint64_t true_t_exp_mid_us) const noexcept;

  // Synthesizes a 1 kHz camera-housing SPI IMU (ICM-42688-P) measurement in cam RDF
  [[nodiscard]] CameraImuSample sample_camera_spi_imu(
      const HiddenGroundTruthBodyState& gt_body);

  // Synthesizes a 10-20 Hz single-antenna RTK GNSS measurement (returns nullopt during dropout)
  [[nodiscard]] std::optional<PerturbedGnssSample> sample_single_antenna_rtk(
      const HiddenGroundTruthBodyState& gt_body);

  // Synthesizes a delayed PX4 EKF2 state in PX4 NED/FRD (includes uncalibrated pad yaw/datum
  // offset and optional uncompensated GNSS antenna lever-arm coupling before Air Unit correction)
  [[nodiscard]] PerturbedPx4Ekf2StateNedFrd sample_delayed_px4_ekf2_ned_frd(
      const HiddenGroundTruthBodyState& gt_body,
      bool raw_antenna_position = true);

  // Air-Unit Lever-Arm Compensator: removes p_body_gnss_flu_m offset from antenna-referenced ENU pose
  [[nodiscard]] static Eigen::Vector3d compensate_gnss_lever_arm_enu(
      const Eigen::Vector3d& p_antenna_Reported_enu_m,
      const Eigen::Matrix3d& R_enu_body_flu,
      const Eigen::Vector3d& p_body_gnss_flu_m) noexcept;

  // Air-Unit Online Camera-IMU Time-Offset Estimator (Kalibr-style angular-rate cross-correlation):
  // Recovers camera_clock_offset_us (t_cam_reported - t_imu_true) to |Delta t_sync| <= 0.2 ms.
  [[nodiscard]] static std::int64_t estimate_camera_imu_clock_offset_us(
      std::span<const CameraImuSample> imu_samples,
      std::span<const VisualAngularRateSample> cam_rate_samples,
      const Eigen::Vector3d& estimated_gyro_bias_rdf = Eigen::Vector3d::Zero(),
      std::int64_t search_min_us = -20000,
      std::int64_t search_max_us = +20000,
      std::int64_t search_step_us = 50);

  // Undifferentiated 3D SO(3) Preintegrated-Gyro vs. Visual-Pose Huber Clock-Offset Estimator:
  // Eliminates 1/dt (120x @ 120 Hz) finite-difference corner-noise amplification by aligning
  // Q_k(d) = R_imu(t_0, t_k - d) * R_cam_rdf_target(t_k) == const across arbitrary wait durations!
  [[nodiscard]] static std::optional<std::int64_t> estimate_preintegrated_so3_clock_offset_us(
      std::span<const CameraImuSample> imu_samples,
      std::span<const StampedVisualOrientationSample> cam_orient_samples,
      const Eigen::Vector3d& estimated_gyro_bias_rdf = Eigen::Vector3d::Zero(),
      std::int64_t search_min_us = -20000,
      std::int64_t search_max_us = +20000,
      std::int64_t search_step_us = 50);

 private:
  NoCheatInjectorConfig cfg_{};
  std::uint64_t prng_state_ = 0;
  Eigen::Vector3d multipath_bias_enu_m_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d canopy_drift_enu_m_ = Eigen::Vector3d::Zero();
  std::uint64_t last_ekf_t_us_ = 0;

  double next_gaussian(double stddev) noexcept;
};

}  // namespace ar_fpv
