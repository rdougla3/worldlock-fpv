#include "perf_analyzer.hpp"

#include <cstdio>
#include <string>
#include <string_view>

int main(int argc, char** argv) {
  std::string gt_dir = "sim/grader/generated/live_px4_acro/gt_blackbox";
  std::string ar_dir = "sim/grader/generated/live_px4_acro/bridge_log";
  std::string out_json;
  bool enforce_gates = false;

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    if (arg == "--gt-dir" && i + 1 < argc) {
      gt_dir = argv[++i];
    } else if (arg == "--ar-dir" && i + 1 < argc) {
      ar_dir = argv[++i];
    } else if (arg == "--out-json" && i + 1 < argc) {
      out_json = argv[++i];
    } else if (arg == "--enforce-gates") {
      enforce_gates = true;
    }
  }

  std::string err;
  const auto rep = ar_fpv::FlightPerfAnalyzer::analyze_blackbox_dirs(gt_dir, ar_dir, &err);
  if (!rep.valid) {
    std::fprintf(stderr, "[FAIL] ar_fpv_perf_analyzer error: %s\n", err.c_str());
    return 1;
  }

  ar_fpv::FlightPerfAnalyzer::print_scorecard(rep);
  if (!out_json.empty()) {
    ar_fpv::FlightPerfAnalyzer::write_report_json(rep, out_json);
  }

  if (enforce_gates && !rep.passes_phase2_stability_gates) {
    return 1;
  }
  return 0;
}
