#include <cstdio>
#include <string>
#include <string_view>

#include "sitl_acro_grader.hpp"

int main(int argc, char** argv) {
  std::string gt_dir = "sim/grader/generated/hidden_gt";
  std::string ar_dir = "sim/grader/generated/ar_output";
  bool verbose = false;

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    if (arg == "--gt-dir" && i + 1 < argc) {
      gt_dir = argv[++i];
    } else if (arg == "--ar-dir" && i + 1 < argc) {
      ar_dir = argv[++i];
    } else if (arg == "--verbose") {
      verbose = true;
    }
  }

  std::string err;
  const auto res = ar_fpv::SitlAcroGrader::evaluate_sitl_run(gt_dir, ar_dir, &err);
  if (!res.valid) {
    std::fprintf(stderr, "[FAIL] Milestone 3 SITL Grader failed: %s\n", err.c_str());
    return 1;
  }

  std::printf(
      "=== AR FPV Milestone 3 No-Cheat Outdoor SITL Grader Report ===\n"
      "  Graded Corridor Frames            : %zu (high-rate >=250 deg/s: %zu | tree-occluded: %zu)\n"
      "  Peak Acro Angular Velocity        : %6.2f deg/s (target ~400 deg/s)\n"
      "  Overall Gate Registration Slip    : %6.3f px RMS | p95 = %6.3f px (budget < 3.000 px)\n"
      "  400 deg/s Acro Snap-Roll Slip     : %6.3f px RMS                  (budget < 3.000 px)\n"
      "  Tree-Corridor Occlusion Mask IoU  : mean = %.4f | min = %.4f   (budget > 0.9500)\n"
      "  Milestone 3 Acceptance Gate       : %s\n",
      res.graded_frames,
      res.high_rate_acro_frames,
      res.tree_occluded_frames,
      res.peak_omega_deg_s,
      res.overall_pixel_slip_rms_px,
      res.p95_pixel_slip_px,
      res.high_rate_acro_slip_rms_px,
      res.mean_tree_occlusion_iou,
      res.min_tree_occlusion_iou,
      res.passes_milestone3_gates ? "PASS" : "FAIL");

  if (res.has_peer_metrics) {
    std::printf(
        "  --- Multi-Drone Peer Trail-Head CoM Registration & Stability ---\n"
        "  Evaluated In-FOV Peer Frames      : %zu\n"
        "  Counterfactual Unfused Peer Slip  : %6.3f px RMS\n"
        "  Fused Peer Trail-Head CoM Slip    : %6.3f px RMS                  (budget < 3.500 px)\n"
        "  Peer Trail-Head >15 Hz Shake      : %6.3f px RMS                  (budget <= 0.450 px)\n"
        "  Multi-Drone Peer Tracking Gate    : %s\n",
        res.peer_evaluated_frames,
        res.peer_raw_rtk_com_rms_px,
        res.peer_fused_com_rms_px,
        res.peer_trail_head_hf_shake_rms_px,
        res.passes_peer_tracking_gates ? "PASS" : "FAIL");
  }

  if (verbose) {
    for (const auto& fg : res.per_frame) {
      if (fg.occluded_by_trees_pixels >= 250u && fg.visible_gt_pixels >= 250u) {
        std::printf(
            "  [frame %4d] omega=%5.1f deg/s | slip=%5.3f px | vis_gt=%6zu | occ_tree=%6zu | IoU=%.4f\n",
            fg.frame_idx, fg.omega_deg_s, fg.gate_reproj_rms_px,
            fg.visible_gt_pixels, fg.occluded_by_trees_pixels, fg.occlusion_iou);
      }
    }
  }

  return (res.passes_milestone3_gates && res.passes_peer_tracking_gates) ? 0 : 1;
}
