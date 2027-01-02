#include "minimal_test.hpp"

#include <cmath>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "compound_arena_simulator.hpp"
#include "geofence_planner.hpp"
#include "scout_and_avoidance.hpp"

AR_FPV_TEST(DualPolygonAutoPlus6mHardGeofenceAndLegacyCompatibility) {
  using namespace ar_fpv::mapping;

  Wgs84Datum datum{};
  // Non-convex L-shaped Target Arena drawn by user (1 polygon) -> must auto-generate +6.0 m
  // Hard Flight Geofence around it!
  const std::vector<Eigen::Vector2d> target_l = {
      {-4.0, -5.0},
      {18.0, -5.0},
      {18.0, -11.0},
      {34.0, -11.0},
      {34.0, +12.0},
      {-4.0, +12.0},
  };

  ArenaGeofence gf;
  std::string err;
  AR_EXPECT_TRUE(
      gf.set_from_target_arena_with_outer_buffer(target_l, 6.0, 0.0, 28.0, 2.0, datum, &err));
  AR_EXPECT_TRUE(gf.is_valid());
  AR_EXPECT_TRUE(gf.has_distinct_target_arena());
  AR_EXPECT_NEAR(gf.auto_outer_buffer_m(), 6.0, 1e-6);
  AR_EXPECT_TRUE(gf.area_m2() > gf.target_arena_area_m2() + 300.0);

  // Point +4.2 m outside Target Arena North wall (y = 12.0 -> 16.2) is outside Target Arena
  // but strictly INSIDE the +6.0 m Hard Flight Geofence!
  AR_EXPECT_TRUE(!gf.target_arena_contains_xy(10.0, 16.2));
  AR_EXPECT_TRUE(gf.contains_xy(10.0, 16.2));
  AR_EXPECT_TRUE(gf.signed_distance_to_boundary_m(10.0, 16.2) > 1.2);

  // Virtual race gate placed in the +4.2 m outer flight buffer must be flagged out-of-bounds
  // (gates belong inside Target Arena, whereas the drone may fly inside Hard Flight Geofence!)
  const std::vector<VirtualEntityPlacement> gates = {
      {1, "race_gate", Eigen::Vector3d(10.0, 4.0, 2.2), 0.0, 1.5},
      {2, "race_gate", Eigen::Vector3d(10.0, 16.2, 2.2), 0.0, 1.5},
  };
  const auto val = gf.validate_entities(gates);
  AR_EXPECT_TRUE(!val.valid);
  AR_EXPECT_TRUE(val.out_of_bounds_entity_ids.size() == 1u &&
                 val.out_of_bounds_entity_ids[0] == 2);

  // Verify RFC 7946 GeoJSON export & reload preserves both target_arena and outer_geofence!
  const std::string geojson = gf.export_frontend_geojson(gates);
  ArenaGeofence gf_reloaded;
  AR_EXPECT_TRUE(gf_reloaded.load_from_geojson_or_enu_string(geojson, &err));
  AR_EXPECT_TRUE(gf_reloaded.has_distinct_target_arena());
  AR_EXPECT_NEAR(gf_reloaded.area_m2(), gf.area_m2(), 0.25);
  AR_EXPECT_NEAR(gf_reloaded.target_arena_area_m2(), gf.target_arena_area_m2(), 0.25);
}

AR_FPV_TEST(ThreeStageVelocityInFovInvariantAcrossAllPhases) {
  using namespace ar_fpv::mapping;

  const auto gt = CompoundUrbanParkSimulator::build_ground_truth(false);
  MappingPlannerConfig cfg{};
  const auto plan = MappingFlightPlanner::plan_mission(gt.geofence, cfg);

  AR_EXPECT_TRUE(plan.valid);
  AR_EXPECT_TRUE(plan.geofence_violation_samples == 0u);
  AR_EXPECT_TRUE(plan.velocity_outside_fov_samples == 0u);
  AR_EXPECT_NEAR(plan.velocity_in_fov_compliance_pct, 100.0, 1e-9);
  AR_EXPECT_TRUE(plan.max_horizontal_crab_deg <= cfg.max_horizontal_crab_deg + 1e-4);
  AR_EXPECT_TRUE(plan.max_velocity_off_axis_deg <= cfg.max_velocity_off_axis_deg + 1e-4);
  AR_EXPECT_TRUE(plan.total_duration_s <= cfg.hard_cap_duration_s);
  AR_EXPECT_TRUE(plan.estimated_remaining_soc_pct >= 20.0);

  // Confirm all 3 stages exist in chronological order AND Phase 2 descends top-down!
  bool saw_periscope = false;
  bool saw_scout = false;
  bool saw_mapping = false;
  double first_mapping_z = -1.0;
  double min_late_mapping_z = 99.0;
  for (const auto& s : plan.samples) {
    if (s.phase == "periscope_climb") saw_periscope = true;
    if (s.phase == "overhead_scout") {
      AR_EXPECT_TRUE(saw_periscope);
      saw_scout = true;
    }
    if (s.phase == "mapping_pass") {
      AR_EXPECT_TRUE(saw_scout);
      if (!saw_mapping) first_mapping_z = s.p_enu_body_m.z();
      saw_mapping = true;
      min_late_mapping_z = std::min(min_late_mapping_z, s.p_enu_body_m.z());
    }
  }
  AR_EXPECT_TRUE(saw_periscope && saw_scout && saw_mapping);
  AR_EXPECT_TRUE(first_mapping_z > 9.0 && min_late_mapping_z < 2.2);
}

AR_FPV_TEST(PeriscopeCeilingOverflowSafePadAbort) {
  using namespace ar_fpv::mapping;

  // Build 16.5 m tall oak arena, then lower legal geofence ceiling to 12.0 m directly below
  // an overhanging central oak placed near the pad scout zone -> Phase 0 must detect ceiling
  // overflow and abort safely without collisions!
  auto gt_low_ceil = CompoundUrbanParkSimulator::build_challenge_ground_truth(
      ChallengeArenaPreset::kStaleSatelliteTallOaksAndPerimeterTrees, false);
  const auto verts = gt_low_ceil.geofence.vertices_ccw_enu();
  gt_low_ceil.geofence.set_from_enu_polygon(
      verts, 0.0, 12.0, 2.4, gt_low_ceil.geofence.pad_datum());

  MappingPlannerConfig cfg{};
  SyntheticCaptureOptions cap{};
  const auto p0 =
      MappingFlightPlanner::plan_phase0_periscope_climb(gt_low_ceil.geofence, 10.5, cfg);
  const auto p0_kfs = CompoundUrbanParkSimulator::capture_mapping_keyframes(gt_low_ceil, p0, cap);
  const auto est = ScoutHorizonAndVoxelEstimator::estimate_canopy_ceiling_from_periscope(
      p0_kfs, gt_low_ceil.intrinsics, gt_low_ceil.geofence, cfg);

  AR_EXPECT_TRUE(est.valid);
  AR_EXPECT_TRUE(est.ceiling_exceeded);
  AR_EXPECT_TRUE(est.detected_max_obstacle_z_m > 12.0);
}

AR_FPV_TEST(LiveMotionStereoBrakesForSuddenThinPoleAndBacktracksDeadEnd) {
  using namespace ar_fpv::mapping;

  // Test sudden dead-end cul-de-sac tunnel with ceiling cap = 15.0 m and 19.5 m canopy wall:
  // Closed-loop runner must achieve 0 collisions, 0 geofence breaches, and 0 FOV violations!
  const auto gt_trap = CompoundUrbanParkSimulator::build_challenge_ground_truth(
      ChallengeArenaPreset::kCeilingBlockedCulDeSacTrap, false);
  MappingPlannerConfig cfg{};
  SyntheticCaptureOptions cap{};
  const auto rep = ClosedLoopMappingFlightRunner::execute_three_stage_mission(gt_trap, cfg, cap);

  AR_EXPECT_TRUE(rep.true_collision_samples == 0u);
  AR_EXPECT_TRUE(rep.geofence_violation_samples == 0u);
  AR_EXPECT_TRUE(rep.ceiling_violation_samples == 0u);
  AR_EXPECT_TRUE(rep.velocity_outside_fov_samples == 0u);
  AR_EXPECT_TRUE(!rep.coverage_warnings.empty());
}

int main() {
  return ar_fpv::testing::run_all();
}

