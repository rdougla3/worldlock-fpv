#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/occlusion_provider.hpp"
#include "compound_arena_simulator.hpp"

namespace ar_fpv::mapping {

struct MeshAccuracyGates {
  double max_obstacle_rmse_cm = 1.85;
  double max_obstacle_p95_cm = 2.60;
  double max_obstacle_hausdorff_p99_cm = 3.00;  // Normative Source of Truth <= 3.0 cm target!
  double max_building_hausdorff_p99_cm = 3.00;
  double max_tree_pole_hausdorff_p99_cm = 3.00;
  double max_terrain_z_rmse_cm = 2.00;
  double max_terrain_z_p95_cm = 3.50;

  double min_obstacle_recall_3cm_pct = 90.0;
  double min_obstacle_recall_5cm_pct = 96.5;
  double min_specular_zone_recall_5cm_pct = 94.0;
  double min_ghost_free_precision_5cm_pct = 97.5;

  double min_mean_silhouette_iou = 0.955;       // Above Phase 2 > 0.950 IoU gate
  double min_p05_silhouette_iou = 0.910;        // Above Phase 2 >= 0.900 P05 gate
  double min_under_overhang_clear_pct = 98.0;   // Verifies cantilevered portico isn't blocked!

  std::size_t min_triangles = 4000;
  std::size_t max_triangles = 250000;           // Source of Truth Section 6.3 ceiling
};

struct MeshAccuracyReport {
  bool valid = false;
  std::string error_message;

  std::size_t scanned_triangles = 0;
  std::size_t gt_triangles = 0;
  std::size_t pad_zone_violating_triangles = 0;

  // 1. Overall & Per-Feature Obstacle Surface Accuracy (z > z_gnd + 0.25 m)
  double obstacle_rmse_cm = 0.0;
  double obstacle_p95_cm = 0.0;
  double obstacle_hausdorff_p99_cm = 0.0;

  double building_overhang_rmse_cm = 0.0;
  double building_hausdorff_p99_cm = 0.0;

  double specular_zone_rmse_cm = 0.0;
  double specular_zone_recall_5cm_pct = 0.0;

  double tree_and_pole_rmse_cm = 0.0;
  double tree_pole_hausdorff_p99_cm = 0.0;

  // 2. Terrain Ground-Lock Elevation Accuracy (|z_scan - z_gt|)
  double terrain_z_rmse_cm = 0.0;
  double terrain_z_p95_cm = 0.0;

  // 3. Completeness (Recall) & Ghost-Free Surface Precision
  double obstacle_recall_3cm_pct = 0.0;
  double obstacle_recall_5cm_pct = 0.0;
  double ghost_free_precision_5cm_pct = 0.0;

  // 4. Multi-Pose FPV Fisheye Silhouette Occlusion IoU & Under-Overhang Clearance
  double mean_silhouette_iou = 0.0;
  double p05_silhouette_iou = 0.0;
  double min_silhouette_iou = 0.0;
  double under_overhang_clear_pct = 0.0;

  bool passes_all_gates = false;
  std::vector<std::string> failed_gates;
};

class MeshAccuracyEvaluator {
 public:
  [[nodiscard]] static MeshAccuracyReport evaluate_against_compound_gt(
      const StaticTerrainMesh& scanned_mesh_enu,
      const CompoundArenaGroundTruth& gt_arena,
      const MeshAccuracyGates& gates = MeshAccuracyGates{});

  [[nodiscard]] static MeshAccuracyReport evaluate_glb_against_gt_glb(
      const std::string& scanned_glb_path,
      const std::string& gt_glb_path,
      bool use_compound_urban_park_classes = true,
      const MeshAccuracyGates& gates = MeshAccuracyGates{});

  static bool write_report_json(
      const MeshAccuracyReport& rep,
      const std::string& out_json_path);

  static void print_scorecard(const MeshAccuracyReport& rep);
};

}  // namespace ar_fpv::mapping
