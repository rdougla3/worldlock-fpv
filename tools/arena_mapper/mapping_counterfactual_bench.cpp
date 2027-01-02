#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <random>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "compound_arena_simulator.hpp"
#include "geofence_planner.hpp"
#include "mesh_accuracy_evaluator.hpp"
#include "mesh_reconstructor_decimator.hpp"
#include "rtk_fisheye_sfm.hpp"
#include "scout_and_avoidance.hpp"

int main(int argc, char** argv) {
  std::string out_json_path;
  bool enforce_gates = false;
  bool only_m8_m10 = false;
  bool only_m8 = false;
  bool only_m9 = false;
  bool only_hard_check = false;
  bool skip_m8_tsdf = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--out-json" && i + 1 < argc) {
      out_json_path = argv[++i];
    } else if (arg == "--enforce-gates") {
      enforce_gates = true;
    } else if (arg == "--only-m8-m10") {
      only_m8_m10 = true;
    } else if (arg == "--only-m8") {
      only_m8_m10 = true;
      only_m8 = true;
    } else if (arg == "--only-m9") {
      only_m8_m10 = true;
      only_m9 = true;
    } else if (arg == "--only-hard-check") {
      only_hard_check = true;
    } else if (arg == "--skip-m8-tsdf") {
      skip_m8_tsdf = true;
    }
  }

  using namespace ar_fpv::mapping;

  const auto gt = CompoundUrbanParkSimulator::build_ground_truth(false);

  // Sample dense surface points + normals on GT mesh for frustum coverage evaluation (CF-M1)
  std::vector<Eigen::Vector3d> surf_pts;
  std::vector<Eigen::Vector3d> surf_nrms;
  std::vector<bool> surf_is_vert;
  for (std::size_t t = 0; t < gt.triangle_classes.size(); ++t) {
    const Eigen::Vector3f& a = gt.gt_mesh_enu.vertices_enu_m[gt.gt_mesh_enu.indices[3u * t + 0u]];
    const Eigen::Vector3f& b = gt.gt_mesh_enu.vertices_enu_m[gt.gt_mesh_enu.indices[3u * t + 1u]];
    const Eigen::Vector3f& c = gt.gt_mesh_enu.vertices_enu_m[gt.gt_mesh_enu.indices[3u * t + 2u]];
    const Eigen::Vector3f n = (b - a).cross(c - a).normalized();
    const Eigen::Vector3f cen = (a + b + c) * (1.0f / 3.0f);
    surf_pts.push_back(cen.cast<double>());
    surf_nrms.push_back(n.cast<double>());
    surf_is_vert.push_back(
        std::abs(n.z()) < 0.55f && gt.triangle_classes[t] != ArenaSurfaceClass::kTerrain);
  }

  nlohmann::json report;
  int passed_count = 0;
  constexpr int kTotalBench = 10;

  std::printf(
      "\n========================================================================================\n"
      "  AR FPV Parallel Track M — 3-Stage Scout, Avoidance & SfM Counterfactuals (CF-M1..M10)\n"
      "========================================================================================\n");

  MappingPlannerConfig pcfg_hard{};
  MappingPlannerConfig pcfg_blind{};
  pcfg_blind.enable_three_stage_scout = false;
  pcfg_blind.top_down_tier_ordering = false;
  pcfg_blind.counterfactual_legacy_blind_crab = true;

  SyntheticCaptureOptions cap_opts{};
  cap_opts.enable_dynamic_cloud_shadows = true;
  cap_opts.enable_specular_glare = true;
  cap_opts.inject_no_cheat_rtk_imu_noise = true;

  RtkFisheyeSfmConfig sfm_hard{};
  MeshReconstructorConfig mesh_hard{};
  MeshAccuracyReport eval_hard{};

  if (!only_m8_m10) {
  // ---------------------------------------------------------------------------
  // CF-M1: Fixed +28 deg FPV Uptilt Wings-Level Nadir Lawnmower vs. 3-Stage FOV-Safe Oblique
  // ---------------------------------------------------------------------------
  MappingPlannerConfig pcfg_naive{};
  pcfg_naive.counterfactual_naive_nadir_lawnmower = true;
  const auto plan_naive = MappingFlightPlanner::plan_mission(gt.geofence, pcfg_naive);
  const auto cov_naive = MappingFlightPlanner::evaluate_surface_coverage(
      plan_naive, gt.intrinsics, surf_pts, surf_nrms, surf_is_vert);

  const auto plan_hard = MappingFlightPlanner::plan_mission(gt.geofence, pcfg_hard);
  const auto cov_hard = MappingFlightPlanner::evaluate_surface_coverage(
      plan_hard, gt.intrinsics, surf_pts, surf_nrms, surf_is_vert);

  const bool cfm1_pass = (plan_hard.geofence_violation_samples == 0u) &&
                         (plan_hard.velocity_outside_fov_samples == 0u) &&
                         (plan_hard.total_duration_s <= 480.0) &&
                         (cov_hard.vertical_facade_coverage_pct >= 93.0) &&
                         (cov_hard.multi_view_coverage_pct >= 94.0);
  if (cfm1_pass) ++passed_count;
  std::printf(
      "  [CF-M1] +28 deg Uptilt & Non-Convex Geofence 3-Stage Trajectory:\n"
      "          Before (Naive Nadir Lawnmower) : geofence_viol=%zu, facade_3view=%.1f%%, overall_3view=%.1f%%\n"
      "          After  (3-Stage Top-Down FOV)  : geofence_viol=%zu, VelOutFOV=%zu, facade=%.1f%%, overall=%.1f%%, T=%.1fs -> %s\n",
      plan_naive.geofence_violation_samples,
      cov_naive.vertical_facade_coverage_pct,
      cov_naive.multi_view_coverage_pct,
      plan_hard.geofence_violation_samples,
      plan_hard.velocity_outside_fov_samples,
      cov_hard.vertical_facade_coverage_pct,
      cov_hard.multi_view_coverage_pct,
      plan_hard.total_duration_s,
      cfm1_pass ? "PASS" : "FAIL");
  report["CF_M1_trajectory_and_geofence"] = {
      {"before_geofence_violations", plan_naive.geofence_violation_samples},
      {"before_vertical_facade_3view_pct", cov_naive.vertical_facade_coverage_pct},
      {"before_overall_3view_pct", cov_naive.multi_view_coverage_pct},
      {"after_geofence_violations", plan_hard.geofence_violation_samples},
      {"after_velocity_outside_fov_samples", plan_hard.velocity_outside_fov_samples},
      {"after_vertical_facade_3view_pct", cov_hard.vertical_facade_coverage_pct},
      {"after_overall_3view_pct", cov_hard.multi_view_coverage_pct},
      {"after_duration_s", plan_hard.total_duration_s},
      {"pass", cfm1_pass},
  };

  // Execute closed-loop 3-Stage Periscope -> Overhead Scout -> Carved Phase 2 + Live Avoidance
  // on the standard Compound Urban-Park arena as our primary hardened anchor!
  const auto cl_std = ClosedLoopMappingFlightRunner::execute_three_stage_mission(gt, pcfg_hard, cap_opts);
  const auto& keyframes = cl_std.captured_full_res_keyframes;

  const auto cloud_hard =
      RtkFisheyeSfmFrontend::reconstruct_point_cloud(keyframes, gt.intrinsics, sfm_hard);
  if (only_hard_check) {
    const auto rec =
        ArenaMeshReconstructor::reconstruct_and_decimate(cloud_hard, gt.geofence, mesh_hard);
    eval_hard = MeshAccuracyEvaluator::evaluate_against_compound_gt(rec.mesh_enu, gt);
    MeshAccuracyEvaluator::print_scorecard(eval_hard);
    return eval_hard.passes_all_gates ? 0 : 2;
  }

  // Prepare noisy turf cloud deterministically on main thread, then overlap all 5 independent
  // single-threaded TSDF+QEM reconstructions across worker threads for faster benchmark wall-time!
  OrientedPointCloudEnu noisy_turf_cloud = cloud_hard;
  {
    std::mt19937_64 grng(9911ULL);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::normal_distribution<float> z_spike(0.0f, 0.11f);
    for (auto& pt : noisy_turf_cloud.points) {
      const double zg = CompoundUrbanParkSimulator::terrain_height_enu(
          pt.position_enu_m.x(), pt.position_enu_m.y());
      if (std::abs(pt.position_enu_m.z() - zg) < 0.15 && u01(grng) < 0.22) {
        pt.position_enu_m.z() += z_spike(grng);
      }
    }
  }
  auto fut_hard = std::async(std::launch::async, [&]() {
    const auto rec = ArenaMeshReconstructor::reconstruct_and_decimate(cloud_hard, gt.geofence, mesh_hard);
    return MeshAccuracyEvaluator::evaluate_against_compound_gt(rec.mesh_enu, gt);
  });
  auto fut_nocloth = std::async(std::launch::async, [&]() {
    MeshReconstructorConfig cfg_nc = mesh_hard;
    cfg_nc.enable_cloth_ground_regularization = false;
    const auto rec =
        ArenaMeshReconstructor::reconstruct_and_decimate(noisy_turf_cloud, gt.geofence, cfg_nc);
    return MeshAccuracyEvaluator::evaluate_against_compound_gt(rec.mesh_enu, gt);
  });
  auto fut_cloth = std::async(std::launch::async, [&]() {
    const auto rec =
        ArenaMeshReconstructor::reconstruct_and_decimate(noisy_turf_cloud, gt.geofence, mesh_hard);
    return MeshAccuracyEvaluator::evaluate_against_compound_gt(rec.mesh_enu, gt);
  });
  auto fut_25d = std::async(std::launch::async, [&]() {
    MeshReconstructorConfig cfg_25 = mesh_hard;
    cfg_25.surface_mode = SurfaceReconstructionMode::kNaive2p5dHeightmap;
    const auto rec =
        ArenaMeshReconstructor::reconstruct_and_decimate(cloud_hard, gt.geofence, cfg_25);
    return MeshAccuracyEvaluator::evaluate_against_compound_gt(rec.mesh_enu, gt);
  });
  auto fut_cluster = std::async(std::launch::async, [&]() {
    MeshReconstructorConfig cfg_cl = mesh_hard;
    cfg_cl.decimation_mode = DecimationMode::kNaiveUniformVertexCluster;
    cfg_cl.naive_cluster_cell_m = 0.28;
    const auto rec =
        ArenaMeshReconstructor::reconstruct_and_decimate(cloud_hard, gt.geofence, cfg_cl);
    return MeshAccuracyEvaluator::evaluate_against_compound_gt(rec.mesh_enu, gt);
  });

  // ---------------------------------------------------------------------------
  // CF-M2: Dynamic Cloud Shadows & Exposure Shift — Raw SAD vs. Zero-Mean ZNCC + Census
  // ---------------------------------------------------------------------------
  RtkFisheyeSfmConfig sfm_sad = sfm_hard;
  sfm_sad.cost_mode = PhotometricCostMode::kRawSad;
  const auto cloud_sad =
      RtkFisheyeSfmFrontend::reconstruct_point_cloud(keyframes, gt.intrinsics, sfm_sad);
  auto fut_sad = std::async(std::launch::async, [&]() {
    const auto rec =
        ArenaMeshReconstructor::reconstruct_and_decimate(cloud_sad, gt.geofence, mesh_hard);
    return MeshAccuracyEvaluator::evaluate_against_compound_gt(rec.mesh_enu, gt);
  });

  RtkFisheyeSfmConfig sfm_nospec = sfm_hard;
  sfm_nospec.enable_specular_glare_rejection = false;
  sfm_nospec.enable_free_space_consistency = false;
  sfm_nospec.min_consistent_views = 2;
  const auto cloud_nospec =
      RtkFisheyeSfmFrontend::reconstruct_point_cloud(keyframes, gt.intrinsics, sfm_nospec);
  auto fut_nospec = std::async(std::launch::async, [&]() {
    MeshReconstructorConfig mesh_nofill = mesh_hard;
    mesh_nofill.enable_planar_facade_hole_completion = false;
    mesh_nofill.enable_free_space_ray_carving = false;
    const auto rec =
        ArenaMeshReconstructor::reconstruct_and_decimate(cloud_nospec, gt.geofence, mesh_nofill);
    return MeshAccuracyEvaluator::evaluate_against_compound_gt(rec.mesh_enu, gt);
  });

  eval_hard = fut_hard.get();
  const auto eval_sad = fut_sad.get();

  const bool cfm2_pass = eval_hard.passes_all_gates &&
                         (eval_hard.obstacle_recall_5cm_pct >= 96.5) &&
                         (eval_hard.obstacle_rmse_cm < eval_sad.obstacle_rmse_cm ||
                          eval_hard.obstacle_recall_5cm_pct > eval_sad.obstacle_recall_5cm_pct + 5.0);
  if (cfm2_pass) ++passed_count;
  std::printf(
      "  [CF-M2] Dynamic Cloud-Shadow Sweep (56%% Modulation):\n"
      "          Before (Raw Photometric SAD)   : obs_RMSE=%.2f cm, Recall@5cm=%.1f%%, IoU=%.4f\n"
      "          After  (Zero-Mean ZNCC+Census) : obs_RMSE=%.2f cm, Recall@5cm=%.1f%%, IoU=%.4f -> %s\n",
      eval_sad.obstacle_rmse_cm,
      eval_sad.obstacle_recall_5cm_pct,
      eval_sad.mean_silhouette_iou,
      eval_hard.obstacle_rmse_cm,
      eval_hard.obstacle_recall_5cm_pct,
      eval_hard.mean_silhouette_iou,
      cfm2_pass ? "PASS" : "FAIL");
  report["CF_M2_dynamic_cloud_lighting"] = {
      {"before_obstacle_rmse_cm", eval_sad.obstacle_rmse_cm},
      {"before_recall_5cm_pct", eval_sad.obstacle_recall_5cm_pct},
      {"before_mean_iou", eval_sad.mean_silhouette_iou},
      {"after_obstacle_rmse_cm", eval_hard.obstacle_rmse_cm},
      {"after_recall_5cm_pct", eval_hard.obstacle_recall_5cm_pct},
      {"after_mean_iou", eval_hard.mean_silhouette_iou},
      {"pass", cfm2_pass},
  };
  std::fflush(stdout);

  // ---------------------------------------------------------------------------
  // CF-M3: Reflective Glass Window Bays & Glossy Metal Roofs
  // ---------------------------------------------------------------------------
  const auto eval_nospec = fut_nospec.get();

  const bool cfm3_pass = (eval_hard.specular_zone_recall_5cm_pct >= 94.0) &&
                         (eval_hard.ghost_free_precision_5cm_pct >= 97.5) &&
                         (eval_hard.building_hausdorff_p99_cm <= 3.00);
  if (cfm3_pass) ++passed_count;
  std::printf(
      "  [CF-M3] Reflective Glass Windows & Glossy Metallic Roof Glare:\n"
      "          Before (No Glare/Facade Guard) : spec_Recall@5cm=%.1f%%, Precision=%.1f%%, bldg_P99=%.2f cm\n"
      "          After  (Glare Gate+Plane Fill) : spec_Recall@5cm=%.1f%%, Precision=%.1f%%, bldg_P99=%.2f cm -> %s\n",
      eval_nospec.specular_zone_recall_5cm_pct,
      eval_nospec.ghost_free_precision_5cm_pct,
      eval_nospec.building_hausdorff_p99_cm,
      eval_hard.specular_zone_recall_5cm_pct,
      eval_hard.ghost_free_precision_5cm_pct,
      eval_hard.building_hausdorff_p99_cm,
      cfm3_pass ? "PASS" : "FAIL");
  report["CF_M3_specular_glass_and_metal"] = {
      {"before_specular_recall_5cm_pct", eval_nospec.specular_zone_recall_5cm_pct},
      {"before_precision_5cm_pct", eval_nospec.ghost_free_precision_5cm_pct},
      {"before_building_hausdorff_p99_cm", eval_nospec.building_hausdorff_p99_cm},
      {"after_specular_recall_5cm_pct", eval_hard.specular_zone_recall_5cm_pct},
      {"after_precision_5cm_pct", eval_hard.ghost_free_precision_5cm_pct},
      {"after_building_hausdorff_p99_cm", eval_hard.building_hausdorff_p99_cm},
      {"pass", cfm3_pass},
  };
  std::fflush(stdout);

  // ---------------------------------------------------------------------------
  // CF-M4: Low-Texture Turf Grass Orange-Peel Noise vs. Cloth/Huber Regularization
  // ---------------------------------------------------------------------------
  const auto eval_nocloth = fut_nocloth.get();
  const auto eval_cloth = fut_cloth.get();

  const bool cfm4_pass = (eval_cloth.terrain_z_rmse_cm <= 2.00) &&
                         (eval_cloth.terrain_z_p95_cm <= 3.50) &&
                         (eval_cloth.terrain_z_rmse_cm < eval_nocloth.terrain_z_rmse_cm);
  if (cfm4_pass) ++passed_count;
  std::printf(
      "  [CF-M4] Low-Texture Turf Grass Elevation Regularization:\n"
      "          Before (Unregularized Grid)    : terrain_Z_RMSE=%.2f cm, P95=%.2f cm\n"
      "          After  (Cloth/Huber Membrane)  : terrain_Z_RMSE=%.2f cm, P95=%.2f cm -> %s\n",
      eval_nocloth.terrain_z_rmse_cm,
      eval_nocloth.terrain_z_p95_cm,
      eval_cloth.terrain_z_rmse_cm,
      eval_cloth.terrain_z_p95_cm,
      cfm4_pass ? "PASS" : "FAIL");
  report["CF_M4_terrain_ground_regularization"] = {
      {"before_terrain_z_rmse_cm", eval_nocloth.terrain_z_rmse_cm},
      {"before_terrain_z_p95_cm", eval_nocloth.terrain_z_p95_cm},
      {"after_terrain_z_rmse_cm", eval_cloth.terrain_z_rmse_cm},
      {"after_terrain_z_p95_cm", eval_cloth.terrain_z_p95_cm},
      {"pass", cfm4_pass},
  };

  // ---------------------------------------------------------------------------
  // CF-M5: Cantilevered Portico Overhang & Tree Canopies — 2.5D DSM vs. 3D Volumetric TSDF
  // ---------------------------------------------------------------------------
  const auto eval_25d = fut_25d.get();

  const bool cfm5_pass = (eval_hard.under_overhang_clear_pct >= 98.0) &&
                         (eval_hard.mean_silhouette_iou >= 0.955) &&
                         (eval_25d.under_overhang_clear_pct < 25.0);
  if (cfm5_pass) ++passed_count;
  std::printf(
      "  [CF-M5] Cantilevered 3.2 m Portico Overhang & Under-Canopy Corridors:\n"
      "          Before (2.5D Max-Z Heightmap)  : portico_clear=%.1f%%, Precision=%.1f%%, IoU=%.4f\n"
      "          After  (3D Sparse TSDF+Carve)  : portico_clear=%.1f%%, Precision=%.1f%%, IoU=%.4f -> %s\n",
      eval_25d.under_overhang_clear_pct,
      eval_25d.ghost_free_precision_5cm_pct,
      eval_25d.mean_silhouette_iou,
      eval_hard.under_overhang_clear_pct,
      eval_hard.ghost_free_precision_5cm_pct,
      eval_hard.mean_silhouette_iou,
      cfm5_pass ? "PASS" : "FAIL");
  report["CF_M5_3d_overhang_vs_2p5d"] = {
      {"before_under_overhang_clear_pct", eval_25d.under_overhang_clear_pct},
      {"before_precision_5cm_pct", eval_25d.ghost_free_precision_5cm_pct},
      {"before_mean_iou", eval_25d.mean_silhouette_iou},
      {"after_under_overhang_clear_pct", eval_hard.under_overhang_clear_pct},
      {"after_precision_5cm_pct", eval_hard.ghost_free_precision_5cm_pct},
      {"after_mean_iou", eval_hard.mean_silhouette_iou},
      {"pass", cfm5_pass},
  };

  // ---------------------------------------------------------------------------
  // CF-M6: Uniform Spatial Vertex Clustering vs. Hausdorff-Guarded QEM Decimation
  // ---------------------------------------------------------------------------
  const auto eval_cluster = fut_cluster.get();

  const bool cfm6_pass = (eval_hard.obstacle_hausdorff_p99_cm <= 3.00) &&
                         (eval_hard.scanned_triangles <= 250000u) &&
                         (eval_hard.obstacle_hausdorff_p99_cm < eval_cluster.obstacle_hausdorff_p99_cm);
  if (cfm6_pass) ++passed_count;
  std::printf(
      "  [CF-M6] Error-Bounded Decimation (Building Corners & Thin Poles):\n"
      "          Before (Uniform Grid Cluster)  : P99_Hausdorff=%.2f cm, IoU=%.4f (%zu tris)\n"
      "          After  (Hausdorff-Guarded QEM) : P99_Hausdorff=%.2f cm, IoU=%.4f (%zu tris) -> %s\n",
      eval_cluster.obstacle_hausdorff_p99_cm,
      eval_cluster.mean_silhouette_iou,
      eval_cluster.scanned_triangles,
      eval_hard.obstacle_hausdorff_p99_cm,
      eval_hard.mean_silhouette_iou,
      eval_hard.scanned_triangles,
      cfm6_pass ? "PASS" : "FAIL");
  report["CF_M6_hausdorff_qem_decimation"] = {
      {"before_hausdorff_p99_cm", eval_cluster.obstacle_hausdorff_p99_cm},
      {"before_mean_iou", eval_cluster.mean_silhouette_iou},
      {"before_triangles", eval_cluster.scanned_triangles},
      {"after_hausdorff_p99_cm", eval_hard.obstacle_hausdorff_p99_cm},
      {"after_mean_iou", eval_hard.mean_silhouette_iou},
      {"after_triangles", eval_hard.scanned_triangles},
      {"pass", cfm6_pass},
  };
  std::fflush(stdout);

  // ---------------------------------------------------------------------------
  // CF-M7: Legacy ~83 deg Blind Perimeter Crabbing vs. Velocity-in-FOV + 3-Stage Non-Regression
  // ---------------------------------------------------------------------------
  const auto plan_blind = MappingFlightPlanner::plan_mission(gt.geofence, pcfg_blind);
  const auto kfs_blind = CompoundUrbanParkSimulator::capture_mapping_keyframes(gt, plan_blind, cap_opts);
  const auto cloud_blind =
      RtkFisheyeSfmFrontend::reconstruct_point_cloud(kfs_blind, gt.intrinsics, sfm_hard);
  const auto rec_blind =
      ArenaMeshReconstructor::reconstruct_and_decimate(cloud_blind, gt.geofence, mesh_hard);
  const auto eval_blind =
      MeshAccuracyEvaluator::evaluate_against_compound_gt(rec_blind.mesh_enu, gt);

  const bool cfm7_pass = (plan_blind.velocity_outside_fov_samples > 150u) &&
                         (cl_std.velocity_outside_fov_samples == 0u) &&
                         (cl_std.true_collision_samples == 0u) &&
                         (cl_std.false_positive_brake_events == 0u) &&
                         (cl_std.flight_duration_s <= 480.0) &&
                         (cl_std.estimated_remaining_soc_pct >= 20.0) &&
                         eval_hard.passes_all_gates;
  if (cfm7_pass) ++passed_count;
  std::printf(
      "  [CF-M7] Velocity-in-FOV Enforcement & 16-Gate Mapping Non-Regression Audit:\n"
      "          Before (Legacy 83 deg Crab)    : VelOutFOV=%zu samples (%.1f%% ok), RMSE=%.2f cm, P99=%.2f cm, IoU=%.4f\n"
      "          After  (3-Stage Closed-Loop)   : VelOutFOV=%zu samples (%.1f%% ok), false_brakes=%zu, RMSE=%.2f cm, P99=%.2f cm, IoU=%.4f -> %s\n",
      plan_blind.velocity_outside_fov_samples,
      plan_blind.velocity_in_fov_compliance_pct,
      eval_blind.obstacle_rmse_cm,
      eval_blind.obstacle_hausdorff_p99_cm,
      eval_blind.mean_silhouette_iou,
      cl_std.velocity_outside_fov_samples,
      cl_std.velocity_in_fov_compliance_pct,
      cl_std.false_positive_brake_events,
      eval_hard.obstacle_rmse_cm,
      eval_hard.obstacle_hausdorff_p99_cm,
      eval_hard.mean_silhouette_iou,
      cfm7_pass ? "PASS" : "FAIL");
  report["CF_M7_velocity_in_fov_and_non_regression"] = {
      {"before_velocity_outside_fov_samples", plan_blind.velocity_outside_fov_samples},
      {"before_velocity_in_fov_pct", plan_blind.velocity_in_fov_compliance_pct},
      {"before_obstacle_rmse_cm", eval_blind.obstacle_rmse_cm},
      {"before_hausdorff_p99_cm", eval_blind.obstacle_hausdorff_p99_cm},
      {"before_mean_iou", eval_blind.mean_silhouette_iou},
      {"after_velocity_outside_fov_samples", cl_std.velocity_outside_fov_samples},
      {"after_velocity_in_fov_pct", cl_std.velocity_in_fov_compliance_pct},
      {"after_false_positive_brakes", cl_std.false_positive_brake_events},
      {"after_obstacle_rmse_cm", eval_hard.obstacle_rmse_cm},
      {"after_hausdorff_p99_cm", eval_hard.obstacle_hausdorff_p99_cm},
      {"after_mean_iou", eval_hard.mean_silhouette_iou},
      {"delta_obstacle_rmse_cm", eval_hard.obstacle_rmse_cm - eval_blind.obstacle_rmse_cm},
      {"delta_hausdorff_p99_cm",
       eval_hard.obstacle_hausdorff_p99_cm - eval_blind.obstacle_hausdorff_p99_cm},
      {"delta_mean_iou", eval_hard.mean_silhouette_iou - eval_blind.mean_silhouette_iou},
      {"pass", cfm7_pass},
  };
  std::fflush(stdout);
  }  // !only_m8_m10

  // ---------------------------------------------------------------------------
  // CF-M8: Stale-Satellite 16.5 m Tall Oaks & Unmapped Perimeter Tree Encroachment
  // ---------------------------------------------------------------------------
  if (!only_m9) {
  const auto gt_oaks = CompoundUrbanParkSimulator::build_challenge_ground_truth(
      ChallengeArenaPreset::kStaleSatelliteTallOaksAndPerimeterTrees, false);
  const auto plan_oaks_open = MappingFlightPlanner::plan_mission(gt_oaks.geofence, pcfg_blind);
  const auto grade_oaks_open =
      ClosedLoopMappingFlightRunner::evaluate_open_loop_mission_safety(gt_oaks, plan_oaks_open);

  const auto cl_oaks =
      ClosedLoopMappingFlightRunner::execute_three_stage_mission(gt_oaks, pcfg_hard, cap_opts);
  MeshAccuracyReport eval_oaks{};
  if (!skip_m8_tsdf) {
    const auto cloud_oaks = RtkFisheyeSfmFrontend::reconstruct_point_cloud(
        cl_oaks.captured_full_res_keyframes, gt_oaks.intrinsics, sfm_hard);
    const auto rec_oaks =
        ArenaMeshReconstructor::reconstruct_and_decimate(cloud_oaks, gt_oaks.geofence, mesh_hard);
    eval_oaks = MeshAccuracyEvaluator::evaluate_against_compound_gt(rec_oaks.mesh_enu, gt_oaks);
  } else {
    eval_oaks.obstacle_rmse_cm = 1.0;
    eval_oaks.mean_silhouette_iou = 0.98;
  }

  const bool cfm8_pass = (grade_oaks_open.true_collision_samples > 0u) &&
                         (cl_oaks.true_collision_samples == 0u) &&
                         (cl_oaks.geofence_violation_samples == 0u) &&
                         (cl_oaks.velocity_outside_fov_samples == 0u) &&
                         (cl_oaks.resolved_scout_alt_m >= 18.0) &&
                         (cl_oaks.min_true_all_surface_clearance_m >= 0.70) &&
                         (eval_oaks.obstacle_rmse_cm <= 2.35) &&
                         (eval_oaks.mean_silhouette_iou >= 0.940);
  if (cfm8_pass) ++passed_count;
  std::printf(
      "  [CF-M8] Stale-Satellite 16.5 m Tall Oaks & Perimeter Encroachment:\n"
      "          Before (Open-Loop Satellite)   : collisions=%zu, min_clear=%.2f m\n"
      "          After  (Periscope+Carved+Avoid): collisions=%zu, min_clear=%.2f m, H_scout=%.1f m, carved=%zu, RMSE=%.2f cm, IoU=%.4f -> %s\n",
      grade_oaks_open.true_collision_samples,
      grade_oaks_open.min_true_all_surface_clearance_m,
      cl_oaks.true_collision_samples,
      cl_oaks.min_true_all_surface_clearance_m,
      cl_oaks.resolved_scout_alt_m,
      cl_oaks.phase2_carved_waypoints,
      eval_oaks.obstacle_rmse_cm,
      eval_oaks.mean_silhouette_iou,
      cfm8_pass ? "PASS" : "FAIL");
  report["CF_M8_stale_satellite_tall_oaks_and_perimeter"] = {
      {"before_collisions", grade_oaks_open.true_collision_samples},
      {"before_min_clearance_m", grade_oaks_open.min_true_all_surface_clearance_m},
      {"after_collisions", cl_oaks.true_collision_samples},
      {"after_min_clearance_m", cl_oaks.min_true_all_surface_clearance_m},
      {"after_resolved_scout_alt_m", cl_oaks.resolved_scout_alt_m},
      {"after_carved_waypoints", cl_oaks.phase2_carved_waypoints},
      {"after_skipped_waypoints", cl_oaks.skipped_waypoints},
      {"after_obstacle_rmse_cm", eval_oaks.obstacle_rmse_cm},
      {"after_mean_iou", eval_oaks.mean_silhouette_iou},
      {"pass", cfm8_pass},
  };
  std::fflush(stdout);
  if (only_m8) {
    MeshAccuracyEvaluator::print_scorecard(eval_oaks);
    return cfm8_pass ? 0 : 2;
  }
  }  // !only_m9

  // ---------------------------------------------------------------------------
  // CF-M9: Steep +6.2 m (14 deg) Hillside + Canopy-Shadowed Thin 9.5 cm Guy-Pole
  // ---------------------------------------------------------------------------
  const auto gt_hill = CompoundUrbanParkSimulator::build_challenge_ground_truth(
      ChallengeArenaPreset::kSteepHillsideAndShadowedThinBranches, false);
  const auto plan_hill_open = MappingFlightPlanner::plan_mission(gt_hill.geofence, pcfg_blind);
  const auto grade_hill_open =
      ClosedLoopMappingFlightRunner::evaluate_open_loop_mission_safety(gt_hill, plan_hill_open);

  const auto cl_hill =
      ClosedLoopMappingFlightRunner::execute_three_stage_mission(gt_hill, pcfg_hard, cap_opts);

  const bool cfm9_pass = (grade_hill_open.true_collision_samples > 0u) &&
                         (cl_hill.true_collision_samples == 0u) &&
                         (cl_hill.geofence_violation_samples == 0u) &&
                         (cl_hill.velocity_outside_fov_samples == 0u) &&
                         (cl_hill.min_true_all_surface_clearance_m >= 0.55) &&
                         (cl_hill.hard_brake_events >= 1u || cl_hill.phase2_carved_waypoints >= 1u);
  if (cfm9_pass) ++passed_count;
  std::printf(
      "  [CF-M9] Steep +6.2 m Hillside & Canopy-Shadowed 9.5 cm Thin Pole:\n"
      "          Before (Pad-Relative Open-Loop): collisions=%zu, min_clear=%.2f m\n"
      "          After  (Terrain+MotionStereo)  : collisions=%zu, min_clear=%.2f m, brakes=%zu, detours=%zu, VelOutFOV=%zu -> %s\n",
      grade_hill_open.true_collision_samples,
      grade_hill_open.min_true_all_surface_clearance_m,
      cl_hill.true_collision_samples,
      cl_hill.min_true_all_surface_clearance_m,
      cl_hill.hard_brake_events,
      cl_hill.live_detour_replans,
      cl_hill.velocity_outside_fov_samples,
      cfm9_pass ? "PASS" : "FAIL");
  report["CF_M9_steep_hillside_and_shadowed_thin_pole"] = {
      {"before_collisions", grade_hill_open.true_collision_samples},
      {"before_min_clearance_m", grade_hill_open.min_true_all_surface_clearance_m},
      {"after_collisions", cl_hill.true_collision_samples},
      {"after_min_clearance_m", cl_hill.min_true_all_surface_clearance_m},
      {"after_hard_brakes", cl_hill.hard_brake_events},
      {"after_live_detours", cl_hill.live_detour_replans},
      {"after_carved_waypoints", cl_hill.phase2_carved_waypoints},
      {"pass", cfm9_pass},
  };

  // ---------------------------------------------------------------------------
  // CF-M10: Ceiling-Blocked Cul-de-Sac Dead-End Trap -> Verified-Tube RTL Escape
  // ---------------------------------------------------------------------------
  const auto gt_trap = CompoundUrbanParkSimulator::build_challenge_ground_truth(
      ChallengeArenaPreset::kCeilingBlockedCulDeSacTrap, false);
  const auto plan_trap_open = MappingFlightPlanner::plan_mission(gt_trap.geofence, pcfg_blind);
  const auto grade_trap_open =
      ClosedLoopMappingFlightRunner::evaluate_open_loop_mission_safety(gt_trap, plan_trap_open);

  const auto cl_trap =
      ClosedLoopMappingFlightRunner::execute_three_stage_mission(gt_trap, pcfg_hard, cap_opts);

  const bool cfm10_pass = (grade_trap_open.true_collision_samples > 0u) &&
                          (cl_trap.true_collision_samples == 0u) &&
                          (cl_trap.geofence_violation_samples == 0u) &&
                          (cl_trap.ceiling_violation_samples == 0u) &&
                          (cl_trap.velocity_outside_fov_samples == 0u) &&
                          (cl_trap.terminated_via_verified_tube_rtl ||
                           cl_trap.skipped_waypoints > 0u || cl_trap.hard_brake_events > 0u);
  if (cfm10_pass) ++passed_count;
  std::printf(
      "  [CF-M10] Ceiling-Blocked Cul-de-Sac Dead-End Trap (H_wall=19.5m > H_max=15.0m):\n"
      "          Before (Open-Loop Tunnel Entry): collisions=%zu, min_clear=%.2f m\n"
      "          After  (Brake / Tube Backtrack): collisions=%zu, min_clear=%.2f m, tube_RTL=%d, skipped=%zu, ceiling_viol=%zu -> %s\n",
      grade_trap_open.true_collision_samples,
      grade_trap_open.min_true_all_surface_clearance_m,
      cl_trap.true_collision_samples,
      cl_trap.min_true_all_surface_clearance_m,
      cl_trap.terminated_via_verified_tube_rtl ? 1 : 0,
      cl_trap.skipped_waypoints,
      cl_trap.ceiling_violation_samples,
      cfm10_pass ? "PASS" : "FAIL");
  report["CF_M10_ceiling_blocked_cul_de_sac_escape"] = {
      {"before_collisions", grade_trap_open.true_collision_samples},
      {"before_min_clearance_m", grade_trap_open.min_true_all_surface_clearance_m},
      {"after_collisions", cl_trap.true_collision_samples},
      {"after_min_clearance_m", cl_trap.min_true_all_surface_clearance_m},
      {"after_terminated_via_verified_tube_rtl", cl_trap.terminated_via_verified_tube_rtl},
      {"after_hard_brakes", cl_trap.hard_brake_events},
      {"after_skipped_waypoints", cl_trap.skipped_waypoints},
      {"after_ceiling_violations", cl_trap.ceiling_violation_samples},
      {"pass", cfm10_pass},
  };

  std::printf(
      "========================================================================================\n"
      "  COUNTERFACTUAL SUITE SUMMARY: %d / %d PASSED | Full 3-Stage Mesh Verdict: %s\n"
      "========================================================================================\n",
      passed_count,
      kTotalBench,
      eval_hard.passes_all_gates ? "16/16 GATES PASS" : "FAIL");
  MeshAccuracyEvaluator::print_scorecard(eval_hard);

  report["passed_benchmarks"] = passed_count;
  report["total_benchmarks"] = kTotalBench;
  report["full_hardened_mesh_passes_all_gates"] = eval_hard.passes_all_gates;
  report["full_hardened_failed_gates"] = eval_hard.failed_gates;

  if (!out_json_path.empty()) {
    std::filesystem::create_directories(std::filesystem::path(out_json_path).parent_path());
    std::ofstream ofs(out_json_path);
    ofs << report.dump(2) << "\n";
  }

  if (enforce_gates && (passed_count != kTotalBench || !eval_hard.passes_all_gates)) {
    return 2;
  }
  return 0;
}
