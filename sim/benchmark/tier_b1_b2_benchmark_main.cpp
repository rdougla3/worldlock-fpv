#include "tier_b1_b2_benchmark.hpp"

#include <cstdio>
#include <string>
#include <string_view>

int main(int argc, char** argv) {
  std::string out_json = "sim/benchmark/generated/tier_b1_vs_b2_report.json";
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    if (arg == "--out-json" && i + 1 < argc) {
      out_json = argv[++i];
    }
  }

  const auto rep = ar_fpv::TierB1VsB2CanopyBenchmark::run_full_benchmark();
  if (!ar_fpv::TierB1VsB2CanopyBenchmark::write_json_report(rep, out_json)) {
    std::fprintf(stderr, "[WARN] Failed to write JSON report to %s\n", out_json.c_str());
  }

  std::printf(
      "=== AR FPV Milestone 4 (Task 4.3): Tier B1 vs. Tier B2 Tree-Canopy Benchmark (2.0s / 22m @ %.1f deg/s) ===\n"
      "  %-8s | %-20s | %9s | %9s | %8s | %10s | %10s | %10s | %-6s\n"
      "  ---------------------------------------------------------------------------------------------------------------\n",
      rep.b1_results[0].peak_omega_deg_s,
      "Payload", "Canopy RTK Regime", "Pos RMSE", "Max Pos", "Att RMSE",
      "720p Slip", "1080p Slip", "t(>3cm)", "Gate");

  for (std::size_t i = 0; i < 3; ++i) {
    for (const auto* m : {&rep.b1_results[i], &rep.b2_results[i]}) {
      char t_viol[24];
      if (m->time_to_exceed_3cm_s < 0.0) {
        std::snprintf(t_viol, sizeof(t_viol), "never");
      } else {
        std::snprintf(t_viol, sizeof(t_viol), "%.2f s", m->time_to_exceed_3cm_s);
      }
      std::printf(
          "  %-8s | %-20s | %6.2f cm | %6.2f cm | %5.3f dg | %7.2f px | %7.2f px | %10s | %-6s\n",
          m->tier_id.c_str(),
          m->regime_name.c_str(),
          m->pos_rmse_cm,
          m->pos_max_cm,
          m->att_rmse_deg,
          m->gate_slip_rms_720p_px,
          m->gate_slip_rms_1080p_px,
          t_viol,
          m->passes_arena_budgets ? "PASS" : "DRIFT");
    }
  }
  std::printf(
      "  ---------------------------------------------------------------------------------------------------------------\n"
      "  Phase 2 BOM Decision : %s\n"
      "  Report Written       : %s\n",
      rep.recommended_phase2_tier.c_str(),
      out_json.c_str());

  // Verify expected physical invariants:
  //   1. Both Tier B1 and Tier B2 PASS in open-sky RTK Fixed.
  //   2. Tier B1 exceeds 3.0 cm & 3.0 px under dense canopy GNSS dropout, while Tier B2 PASSES all 3 regimes!
  const bool ok =
      rep.b1_results[0].passes_arena_budgets &&
      !rep.b1_results[2].passes_arena_budgets &&
      rep.b2_results[0].passes_arena_budgets &&
      rep.b2_results[1].passes_arena_budgets &&
      rep.b2_results[2].passes_arena_budgets;
  return ok ? 0 : 1;
}
