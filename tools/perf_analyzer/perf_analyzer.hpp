#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ar_fpv {

struct FramePerfDiagnostic {
  int frame_idx = 0;
  std::uint64_t gt_render_t_us = 0;
  std::uint64_t sei_t_exp_mid_us = 0;
  double omega_deg_s = 0.0;
  double accel_g = 1.0;
  bool is_crash_impulse = false;
  bool coasted_sei = false;
  bool self_occluded_by_airframe = false;
  double self_occlusion_ratio = 0.0;
  int pose_lookup_mode = 1;  // 1=ExactCubicSpline, 2=ConstantTwistFallback, 0=Unavailable

  // 3D Metric Camera Pose Errors (ENU cm & deg)
  double pos_err_3d_cm = 0.0;
  double pos_err_z_cm = 0.0;
  double att_err_deg = 0.0;

  // Screen-space virtual gate corner errors (px)
  double total_slip_rms_px = 0.0;
  double rotation_only_slip_px = 0.0;
  double translation_only_slip_px = 0.0;
  double high_freq_jitter_px = 0.0;
  double mid_band_swim_px = 0.0;
};

struct FlightWeaknessFinding {
  std::string severity;   // "CRITICAL", "HIGH", "MEDIUM", "LOW", "SITL_HARNESS_BUG"
  std::string subsystem;  // "SitlCameraRig", "PipelineTiming", "GateJitter", "MidBandSwim",
                          // "Position3D", "GroundLockZ", "NearFieldParallax", "LeverArmCoupling",
                          // "CoastRecoverySnap", "StationaryDrift", "CrashImpulse", "Occlusion",
                          // "BoundaryShimmer"
  double impact_px = 0.0;
  std::string summary;
  std::string remediation;
};

struct FlightPerfReport {
  bool valid = false;
  std::size_t analyzed_frames = 0;
  double flight_duration_s = 0.0;

  // 1A. Temporal Gate Stability Targets (Anti-Shake, Anti-Swim, Drift, Coast Snap & Shimmer)
  double hover_cruise_jitter_rms_px = 0.0;      // Target: <= 0.20 px RMS (ceiling <= 0.35 px)
  double overall_high_freq_jitter_rms_px = 0.0; // Target: <= 0.35 px RMS
  double mid_band_swim_rms_px = 0.0;            // 0.5-15 Hz band-pass residual (Target: <= 1.25 px)
  double mid_band_swim_p95_px = 0.0;            // Target: <= 2.00 px
  double hover_eval_span_s = 0.0;
  bool has_60s_drift_eval = false;
  double hover_centroid_drift_px = 0.0;         // Observed hover span drift (px)
  double hover_yaw_creep_deg = 0.0;             // Observed hover span yaw creep (deg)
  double stationary_60s_drift_px = 0.0;         // Target: <= 0.25 px over 60 s
  double stationary_60s_yaw_creep_deg = 0.0;    // Target: <= 0.04 deg over 60 s
  double exact_cubic_spline_pct = 0.0;          // Target: >= 99.0% (gate >= 98.0%)
  std::size_t twist_fallback_frames = 0;
  std::size_t coasted_sei_frames = 0;
  std::size_t coast_recovery_events = 0;
  double coast_to_recovery_peak_snap_px = 0.0;  // Target: < 2.50 px peak
  bool has_shimmer_eval = false;
  double boundary_shimmer_pct = 0.0;            // Target: < 0.50% boundary px

  // 1B. 3D Positional & Kinematic Accuracy Targets (Metric ENU & Close-Proximity Parallax)
  double pos_3d_rmse_cm = 0.0;                  // Target: <= 2.5 cm RMSE (budget <= 3.0 cm)
  double pos_3d_p95_cm = 0.0;                   // Target: <= 4.0 cm
  double pos_3d_max_cm = 0.0;
  double pos_z_rmse_cm = 0.0;                   // Vertical Z Ground-Lock (Target: <= 2.0 cm RMSE)
  double pos_z_p95_cm = 0.0;                    // Target: <= 3.5 cm
  double att_3d_rmse_deg = 0.0;                 // Target: <= 0.25 deg RMS
  std::size_t near_field_gate_frames = 0;       // Frames with visible gate in d in [1.5, 5.0] m
  double near_field_slip_rms_px = 0.0;          // Target: < 2.50 px RMS
  double near_field_slip_p95_px = 0.0;          // Target: < 4.00 px
  double low_rate_pos_rmse_cm = 0.0;            // |omega| < 100 deg/s
  double high_rate_pos_rmse_cm = 0.0;           // |omega| >= 250 deg/s (Target: <= 3.0 cm)
  double lever_arm_coupling_ratio = 1.0;        // Target: < 1.5x
  double along_ray_depth_rmse_cm = 0.0;         // Target: <= 3.0 cm RMS

  // 1C. Dynamic Registration Accuracy, Timing Attribution, Crash & Occlusion Fidelity
  double overall_slip_rms_px = 0.0;             // Target: < 3.00 px RMS
  double overall_slip_p95_px = 0.0;             // Target: < 4.00 px
  double overall_slip_max_px = 0.0;
  double low_rate_slip_rms_px = 0.0;            // |omega| < 100 deg/s
  double medium_rate_slip_rms_px = 0.0;         // 100 <= |omega| < 250 deg/s
  double high_rate_slip_rms_px = 0.0;           // |omega| >= 250 deg/s (non-crash, < 3.00 px)
  double peak_omega_deg_s = 0.0;

  double effective_pipeline_lag_ms = 0.0;       // Target: |Delta t_eff| <= 0.5 ms (gate <= 1.0 ms)
  double lag_compensated_slip_rms_px = 0.0;
  double timing_lag_attributed_px = 0.0;
  double rotation_only_rms_px = 0.0;
  double translation_only_rms_px = 0.0;         // Target: <= 0.75 px RMS

  std::size_t crash_impulse_frames = 0;
  double peak_accel_g = 1.0;
  double crash_slip_rms_px = 0.0;
  double crash_slip_peak_px = 0.0;              // Target: < 5.00 px peak
  double post_crash_recovery_ms = 0.0;          // Target: <= 25.0 ms

  static constexpr double kMaxStaticPropSweepFovPct = 15.0;
  std::size_t self_occluded_frames = 0;
  double min_self_occlusion_pct = 0.0;
  double max_self_occlusion_pct = 0.0;
  double self_occlusion_range_pct = 0.0;
  bool has_mask_occlusion_grade = false;
  double mean_tree_occlusion_iou = 1.0;         // Target: > 0.950
  double p05_tree_occlusion_iou = 1.0;          // Target: >= 0.900
  double min_tree_occlusion_iou = 1.0;

  // Stage Compute Timings (ms)
  double mean_nvenc_ms = 0.0;
  double mean_vk_decode_ms = 0.0;
  double mean_vulkan_gpu_ms = 0.0;
  double p99_pipeline_compute_ms = 0.0;

  bool passes_phase2_stability_gates = false;
  std::vector<FlightWeaknessFinding> findings;
  std::vector<FramePerfDiagnostic> per_frame;
};

// Phase 2 Rigorous Flight Blackbox & Counterfactual Error-Attribution Analyzer.
class FlightPerfAnalyzer {
 public:
  [[nodiscard]] static FlightPerfReport analyze_blackbox_dirs(
      const std::string& gt_blackbox_dir,
      const std::string& bridge_blackbox_dir,
      std::string* out_error = nullptr);

  static bool write_report_json(
      const FlightPerfReport& report,
      const std::string& out_json_path);

  static void print_scorecard(const FlightPerfReport& report);
};

}  // namespace ar_fpv
