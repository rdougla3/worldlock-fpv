#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace ar_fpv {

struct SitlFrameGrade {
  int frame_idx = 0;
  double omega_deg_s = 0.0;
  double gate_reproj_rms_px = 0.0;
  std::size_t visible_gt_pixels = 0;
  std::size_t occluded_by_trees_pixels = 0;
  double occlusion_iou = 1.0;
};

struct SitlGradeSummary {
  bool valid = false;
  std::size_t graded_frames = 0;
  std::size_t high_rate_acro_frames = 0;   // Frames with |omega| >= 250 deg/s (peak ~404 deg/s)
  std::size_t tree_occluded_frames = 0;    // Frames with substantial tree-occluded gate pixels
  double peak_omega_deg_s = 0.0;

  // Milestone 3 Hard Quantitative Gates (docs/ar_fpv_source_of_truth.md Sections 1 & 8):
  double overall_pixel_slip_rms_px = 0.0;
  double high_rate_acro_slip_rms_px = 0.0;  // Target: < 3.0 px RMS @ 400 deg/s
  double p95_pixel_slip_px = 0.0;
  double mean_tree_occlusion_iou = 0.0;     // Target: > 0.95 IoU
  double p05_tree_occlusion_iou = 0.0;      // Target: >= 0.90 IoU
  double min_tree_occlusion_iou = 0.0;

  bool passes_milestone3_gates = false;

  // Optional Multi-Drone Peer Trail-Head CoM Registration & Stability Metrics:
  bool has_peer_metrics = false;
  std::size_t peer_evaluated_frames = 0;
  double peer_raw_rtk_com_rms_px = 0.0;
  double peer_fused_com_rms_px = 0.0;           // Target: < 3.5 px RMS
  double peer_trail_head_hf_shake_rms_px = 0.0; // Target: <= 0.35 px RMS (> 15 Hz shake)
  bool passes_peer_tracking_gates = true;

  std::vector<SitlFrameGrade> per_frame;
};

class SitlAcroGrader {
 public:
  [[nodiscard]] static SitlGradeSummary evaluate_sitl_run(
      const std::string& hidden_gt_dir,
      const std::string& ar_output_dir,
      std::string* out_error = nullptr);
};

}  // namespace ar_fpv
