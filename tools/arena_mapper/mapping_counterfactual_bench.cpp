#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "compound_arena_simulator.hpp"
#include "geofence_planner.hpp"
#include "mesh_accuracy_evaluator.hpp"
#include "mesh_reconstructor_decimator.hpp"
#include "rtk_fisheye_sfm.hpp"

int main(int argc, char** argv) {
  std::string out_json_path;
  bool enforce_gates = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--out-json" && i + 1 < argc) {
      out_json_path = argv[++i];
    } else if (arg == "--enforce-gates") {
      enforce_gates = true;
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
    surf_is_vert.push_back(std::abs(n.z()) < 0.55f && gt.triangle_classes[t] != ArenaSurfaceClass::kTerrain);
  }

  nlohmann::json report;
  int passed_count = 0;
  constexpr int kTotalBench = 6;

  std::printf(
      "\n========================================================================================\n"
      "  AR FPV Parallel Track M — Single-Camera RTK-SfM/MVS Counterfactual Suite (CF-M1..M6)\n"
      "========================================================================================\n");

  // ---------------------------------------------------------------------------
  // CF-M1: Fixed +28 deg FPV Uptilt Wings-Level Nadir Lawnmower vs. Geofenced Oblique Planner
  // ---------------------------------------------------------------------------
  MappingPlannerConfig pcfg_naive{};
  pcfg_naive.counterfactual_naive_nadir_lawnmower = true;
  const auto plan_naive = MappingFlightPlanner::plan_mission(gt.geofence, pcfg_naive);
  const auto cov_naive = MappingFlightPlanner::evaluate_surface_coverage(
      plan_naive, gt.intrinsics, surf_pts, surf_nrms, surf_is_vert);

  MappingPlannerConfig pcfg_hard{};
  const auto plan_hard = MappingFlightPlanner::plan_mission(gt.geofence, pcfg_hard);
  const auto cov_hard = MappingFlightPlanner::evaluate_surface_coverage(
      plan_hard, gt.intrinsics, surf_pts, surf_nrms, surf_is_vert);

  const bool cfm1_pass = (plan_hard.geofence_violation_samples == 0u) &&
                         (plan_hard.total_duration_s <= 480.0) &&
                         (cov_hard.vertical_facade_coverage_pct >= 93.0) &&
                         (cov_hard.multi_view_coverage_pct >= 94.0);
  if (cfm1_pass) ++passed_count;
  std::printf(
      "  [CF-M1] +28 deg Uptilt & Non-Convex Geofence Trajectory:\n"
      "          Before (Naive Nadir Lawnmower) : geofence_viol=%zu, facade_3view=%.1f%%, overall_3view=%.1f%%\n"
      "          After  (Oblique + Cross-Grid)  : geofence_viol=%zu, facade_3view=%.1f%%, overall_3view=%.1f%%, T=%.1fs -> %s\n",
      plan_naive.geofence_violation_samples,
      cov_naive.vertical_facade_coverage_pct,
      cov_naive.multi_view_coverage_pct,
      plan_hard.geofence_violation_samples,
      cov_hard.vertical_facade_coverage_pct,
      cov_hard.multi_view_coverage_pct,
      plan_hard.total_duration_s,
      cfm1_pass ? "PASS" : "FAIL");
  report["CF_M1_trajectory_and_geofence"] = {
      {"before_geofence_violations", plan_naive.geofence_violation_samples},
      {"before_vertical_facade_3view_pct", cov_naive.vertical_facade_coverage_pct},
      {"before_overall_3view_pct", cov_naive.multi_view_coverage_pct},
      {"after_geofence_violations", plan_hard.geofence_violation_samples},
      {"after_vertical_facade_3view_pct", cov_hard.vertical_facade_coverage_pct},
      {"after_overall_3view_pct", cov_hard.multi_view_coverage_pct},
      {"after_duration_s", plan_hard.total_duration_s},
      {"pass", cfm1_pass},
  };

  // Capture realistic no-cheat keyframes once along the hardened tame mission (with dynamic cloud
  // shadows + view-dependent specular glass/metal glare + RTK/IMU pose noise!)
  SyntheticCaptureOptions cap_opts{};
  cap_opts.enable_dynamic_cloud_shadows = true;
  cap_opts.enable_specular_glare = true;
  cap_opts.inject_no_cheat_rtk_imu_noise = true;
  const auto keyframes = CompoundUrbanParkSimulator::capture_mapping_keyframes(gt, plan_hard, cap_opts);

  // Hardened reference reconstruction (reused as the After anchor across CF-M2..CF-M6)
  RtkFisheyeSfmConfig sfm_hard{};
  const auto cloud_hard = RtkFisheyeSfmFrontend::reconstruct_point_cloud(keyframes, gt.intrinsics, sfm_hard);
  MeshReconstructorConfig mesh_hard{};
  const auto rec_hard = ArenaMeshReconstructor::reconstruct_and_decimate(cloud_hard, gt.geofence, mesh_hard);
  const auto eval_hard = MeshAccuracyEvaluator::evaluate_against_compound_gt(rec_hard.mesh_enu, gt);

  // ---------------------------------------------------------------------------
  // CF-M2: Dynamic Cloud Shadows & Exposure Shift — Raw SAD vs. Zero-Mean ZNCC + Census
  // ---------------------------------------------------------------------------
  RtkFisheyeSfmConfig sfm_sad = sfm_hard;
  sfm_sad.cost_mode = PhotometricCostMode::kRawSad;
  const auto cloud_sad = RtkFisheyeSfmFrontend::reconstruct_point_cloud(keyframes, gt.intrinsics, sfm_sad);
  const auto rec_sad = ArenaMeshReconstructor::reconstruct_and_decimate(cloud_sad, gt.geofence, mesh_hard);
  const auto eval_sad = MeshAccuracyEvaluator::evaluate_against_compound_gt(rec_sad.mesh_enu, gt);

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

  // ---------------------------------------------------------------------------
  // CF-M3: Reflective Glass Window Bays & Glossy Metal Roofs
  // ---------------------------------------------------------------------------
  RtkFisheyeSfmConfig sfm_nospec = sfm_hard;
  sfm_nospec.enable_specular_glare_rejection = false;
  sfm_nospec.enable_free_space_consistency = false;
  sfm_nospec.min_consistent_views = 2;
  const auto cloud_nospec =
      RtkFisheyeSfmFrontend::reconstruct_point_cloud(keyframes, gt.intrinsics, sfm_nospec);
  MeshReconstructorConfig mesh_nofill = mesh_hard;
  mesh_nofill.enable_planar_facade_hole_completion = false;
  mesh_nofill.enable_free_space_ray_carving = false;
  const auto rec_nospec =
      ArenaMeshReconstructor::reconstruct_and_decimate(cloud_nospec, gt.geofence, mesh_nofill);
  const auto eval_nospec = MeshAccuracyEvaluator::evaluate_against_compound_gt(rec_nospec.mesh_enu, gt);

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

  // ---------------------------------------------------------------------------
  // CF-M4: Low-Texture Turf Grass Orange-Peel Noise vs. Cloth/Huber Regularization
  // ---------------------------------------------------------------------------
  // Inject realistic low-texture stereo elevation chatter (+-11 cm grass spikes on 18% of ground points)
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
  MeshReconstructorConfig mesh_nocloth = mesh_hard;
  mesh_nocloth.enable_cloth_ground_regularization = false;
  const auto rec_nocloth =
      ArenaMeshReconstructor::reconstruct_and_decimate(noisy_turf_cloud, gt.geofence, mesh_nocloth);
  const auto eval_nocloth =
      MeshAccuracyEvaluator::evaluate_against_compound_gt(rec_nocloth.mesh_enu, gt);

  const auto rec_cloth =
      ArenaMeshReconstructor::reconstruct_and_decimate(noisy_turf_cloud, gt.geofence, mesh_hard);
  const auto eval_cloth =
      MeshAccuracyEvaluator::evaluate_against_compound_gt(rec_cloth.mesh_enu, gt);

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
  MeshReconstructorConfig mesh_25d = mesh_hard;
  mesh_25d.surface_mode = SurfaceReconstructionMode::kNaive2p5dHeightmap;
  const auto rec_25d = ArenaMeshReconstructor::reconstruct_and_decimate(cloud_hard, gt.geofence, mesh_25d);
  const auto eval_25d = MeshAccuracyEvaluator::evaluate_against_compound_gt(rec_25d.mesh_enu, gt);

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
  MeshReconstructorConfig mesh_cluster = mesh_hard;
  mesh_cluster.decimation_mode = DecimationMode::kNaiveUniformVertexCluster;
  mesh_cluster.naive_cluster_cell_m = 0.28;
  const auto rec_cluster =
      ArenaMeshReconstructor::reconstruct_and_decimate(cloud_hard, gt.geofence, mesh_cluster);
  const auto eval_cluster =
      MeshAccuracyEvaluator::evaluate_against_compound_gt(rec_cluster.mesh_enu, gt);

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

  std::printf(
      "========================================================================================\n"
      "  COUNTERFACTUAL SUITE SUMMARY: %d / %d PASSED | Full Mesh Verdict: %s\n"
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
