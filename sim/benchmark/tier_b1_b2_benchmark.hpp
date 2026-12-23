#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "ar_fpv/camera_intrinsics.hpp"
#include "no_cheat_sensor_injector.hpp"

namespace ar_fpv {

struct PayloadTierSpec {
  std::string tier_id;
  std::string description;
  double mass_g = 0.0;
  double power_w = 0.0;
};

struct TierRegimeMetrics {
  std::string tier_id;            // "Tier_B1" or "Tier_B2"
  SimulatedRtkMode rtk_mode = SimulatedRtkMode::kRtkFixed;
  std::string regime_name;        // "open_sky_rtk_fixed", "canopy_multipath", "canopy_gnss_dropout"

  std::size_t evaluated_frames = 0;
  double duration_s = 0.0;
  double peak_omega_deg_s = 0.0;

  // 3D Local ENU Pose Accuracy (Budget: <= 3.0 cm position, <= 0.25 deg RMS attitude)
  double pos_rmse_cm = 0.0;
  double pos_max_cm = 0.0;
  double final_pos_drift_cm = 0.0;
  double att_rmse_deg = 0.0;

  // Dynamic Screen-Space Virtual Race-Gate Registration Slip @ 1280x720 & 1920x1080 (Budget: < 3.0 px RMS)
  double gate_slip_rms_720p_px = 0.0;
  double gate_slip_p95_720p_px = 0.0;
  double gate_slip_rms_1080p_px = 0.0;

  // Time after entering canopy degradation until > 3.0 cm or > 3.0 px budget violation (-1.0 = never violated)
  double time_to_exceed_3cm_s = -1.0;
  double time_to_exceed_3px_s = -1.0;
  std::size_t multipath_gnss_rejected = 0;

  bool passes_arena_budgets = false;
};

struct TierB1VsB2BenchmarkReport {
  PayloadTierSpec tier_b1{
      "Tier_B1",
      "OpenIPC/Radxa Zero 3W + OV9782/AR0234 GS Cam + ICM-42688-P Camera-SPI IMU + UM980 Single-RTK (EKF2, No VIO)",
      40.0,
      4.5};
  PayloadTierSpec tier_b2{
      "Tier_B2",
      "Radxa/RPi CM5 (RK3588S) + OV9782/AR0234 GS Cam + ICM-42688-P Camera-SPI IMU + OpenVINS VIO + UM980 Single-RTK",
      80.0,
      9.5};

  std::array<TierRegimeMetrics, 3> b1_results{};
  std::array<TierRegimeMetrics, 3> b2_results{};
  std::string recommended_phase2_tier;
};

// Milestone 4 (Task 4.3): Real 15-State Error-State EKF (Tier B1) vs Tightly-Coupled Kannala-Brandt
// Fisheye Visual-Inertial EKF + Mahalanobis GNSS Gating (Tier B2) Canopy-Dropout Benchmark.
class TierB1VsB2CanopyBenchmark {
 public:
  [[nodiscard]] static TierB1VsB2BenchmarkReport run_full_benchmark(
      std::uint64_t rng_seed = 20261223ULL);

  [[nodiscard]] static bool write_json_report(
      const TierB1VsB2BenchmarkReport& report,
      const std::string& json_path);
};

}  // namespace ar_fpv
