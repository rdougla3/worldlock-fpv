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
  bool self_occluded_by_airframe = false;
  double self_occlusion_ratio = 0.0;
  int pose_lookup_mode = 1;  // 1=ExactCubicSpline, 2=ConstantTwistFallback, 0=Unavailable

  // Screen-space virtual gate corner errors (px)
  double total_slip_rms_px = 0.0;
  double rotation_only_slip_px = 0.0;
  double translation_only_slip_px = 0.0;
  double high_freq_jitter_px = 0.0;
};

struct FlightWeaknessFinding {
  std::string severity;   // "CRITICAL", "HIGH", "MEDIUM", "LOW"
  std::string subsystem;  // "SelfOcclusion", "PipelineTiming", "GateJitter", "CrashImpulse", "Occlusion"
  double impact_px = 0.0;
  std::string summary;
  std::string remediation;
};

struct FlightPerfReport {
  bool valid = false;
  std::size_t analyzed_frames = 0;
  double flight_duration_s = 0.0;

  // 1. Stability & High-Frequency Gate Shake (Target: < 0.35 px RMS high-freq jitter, 100% spline)
  double hover_cruise_jitter_rms_px = 0.0;
  double overall_high_freq_jitter_rms_px = 0.0;
  double exact_cubic_spline_pct = 0.0;
  std::size_t twist_fallback_frames = 0;
  std::size_t coasted_sei_frames = 0;

  // 2. Dynamic Registration Accuracy & Rate-Binned Slip
  double overall_slip_rms_px = 0.0;
  double overall_slip_p95_px = 0.0;
  double overall_slip_max_px = 0.0;
  double low_rate_slip_rms_px = 0.0;     // |omega| < 100 deg/s
  double medium_rate_slip_rms_px = 0.0;  // 100 <= |omega| < 250 deg/s
  double high_rate_slip_rms_px = 0.0;    // |omega| >= 250 deg/s (non-crash)
  double peak_omega_deg_s = 0.0;

  // 3. Cross-Correlated Effective Pipeline Lag & 4-Way Counterfactual Error Attribution
  double effective_pipeline_lag_ms = 0.0;  // Optimal tau* minimizing slip against T_gt(t + tau)
  double lag_compensated_slip_rms_px = 0.0;
  double timing_lag_attributed_px = 0.0;
  double rotation_only_rms_px = 0.0;
  double translation_only_rms_px = 0.0;

  // 4. Crash / Hard-Impact Resilience (|a| >= 3.5 G or ground contact impulse)
  std::size_t crash_impulse_frames = 0;
  double peak_accel_g = 1.0;
  double crash_slip_rms_px = 0.0;
  double crash_slip_peak_px = 0.0;
  double post_crash_recovery_ms = 0.0;

  // 5. Peripheral Propeller FOV Envelope & Static Tree Occlusion Fidelity
  //    Static peripheral rotor sweep <= kMaxStaticPropSweepFovPct (15.0%) with ~0% variation is
  //    normal on a fixed nose-mounted FPV camera; > 15% or dynamic frame-to-frame variation flags
  //    detached camera rig / fuselage intrusion!
  static constexpr double kMaxStaticPropSweepFovPct = 15.0;
  std::size_t self_occluded_frames = 0;  // Frames exceeding kMaxStaticPropSweepFovPct
  double min_self_occlusion_pct = 0.0;
  double max_self_occlusion_pct = 0.0;
  double self_occlusion_range_pct = 0.0;
  bool has_mask_occlusion_grade = false;
  double mean_tree_occlusion_iou = 1.0;
  double min_tree_occlusion_iou = 1.0;

  // 6. Stage Compute Timings (ms)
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
