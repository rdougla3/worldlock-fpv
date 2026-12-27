#include <cstdio>
#include <string>

#include "mesh_accuracy_evaluator.hpp"

int main(int argc, char** argv) {
  std::string scanned_glb;
  std::string gt_glb;
  std::string out_json;
  bool compound_classes = true;
  bool enforce_gates = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--scanned-glb" && i + 1 < argc) {
      scanned_glb = argv[++i];
    } else if (arg == "--gt-glb" && i + 1 < argc) {
      gt_glb = argv[++i];
    } else if (arg == "--out-json" && i + 1 < argc) {
      out_json = argv[++i];
    } else if (arg == "--generic-gt") {
      compound_classes = false;
    } else if (arg == "--enforce-gates") {
      enforce_gates = true;
    }
  }

  if (scanned_glb.empty()) {
    std::fprintf(
        stderr,
        "Usage: ar_fpv_mesh_evaluator --scanned-glb <scanned.glb> "
        "[--gt-glb <gt.glb>] [--out-json <report.json>] [--enforce-gates]\n");
    return 1;
  }

  const auto rep = ar_fpv::mapping::MeshAccuracyEvaluator::evaluate_glb_against_gt_glb(
      scanned_glb, gt_glb, compound_classes);
  if (!rep.valid) {
    std::fprintf(stderr, "[mesh_evaluator] Error: %s\n", rep.error_message.c_str());
    return 1;
  }

  ar_fpv::mapping::MeshAccuracyEvaluator::print_scorecard(rep);
  if (!out_json.empty()) {
    ar_fpv::mapping::MeshAccuracyEvaluator::write_report_json(rep, out_json);
  }
  if (enforce_gates && !rep.passes_all_gates) {
    return 2;
  }
  return 0;
}
