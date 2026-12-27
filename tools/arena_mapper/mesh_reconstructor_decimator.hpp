#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "ar_fpv/occlusion_provider.hpp"
#include "geofence_planner.hpp"
#include "rtk_fisheye_sfm.hpp"

namespace ar_fpv::mapping {

enum class SurfaceReconstructionMode {
  kHybridGroundPlus3dTsdf = 0,  // Cloth/Huber terrain + 3D Sparse TSDF + Ray Carving + Facade fill
  kNaive2p5dHeightmap = 1,      // Counterfactual CF-M5 baseline: 2.5D max-Z DSM (collapses overhangs)
};

enum class DecimationMode {
  kHausdorffGuardedQem = 0,     // Garland-Heckbert QEM + silhouette weight + explicit Hausdorff guard
  kNaiveUniformVertexCluster = 1,  // Counterfactual CF-M6 baseline: uniform spatial grid clustering
};

struct MeshReconstructorConfig {
  SurfaceReconstructionMode surface_mode = SurfaceReconstructionMode::kHybridGroundPlus3dTsdf;
  DecimationMode decimation_mode = DecimationMode::kHausdorffGuardedQem;

  // Ground separation & Huber/Cloth terrain regularization (`CF-M4` toggle)
  bool enable_cloth_ground_regularization = true;
  double terrain_grid_step_m = 0.42;
  double max_terrain_slope = 0.20;
  int terrain_relax_iterations = 10;

  // Above-ground 3D Sparse-Block Volumetric TSDF parameters
  double tsdf_voxel_size_m = 0.050;       // 5.0 cm watertight voxel grid (< 1.4 cm discretization!)
  double obstacle_min_height_agl_m = 0.22;
  bool enable_free_space_ray_carving = true;
  bool enable_planar_facade_hole_completion = true;  // Bridges zero-through-ray window dropouts

  // Error-bounded decimation & runtime budget (Source of Truth Section 6.3: 50k-250k max)
  std::size_t target_max_triangles = 215000;
  double max_obstacle_hausdorff_m = 0.0055; // <= 0.55 cm local collapse guard (<< 3.0 cm gate!)
  double max_terrain_hausdorff_m = 0.010;   // <= 1.0 cm terrain collapse guard
  double naive_cluster_cell_m = 0.28;       // Used only when DecimationMode::kNaiveUniformVertexCluster

  double pad_exclusion_radius_m = 1.0;
  bool append_surveyed_calibration_board = false;
};

struct ReconstructedArenaMeshResult {
  bool valid = false;
  std::string error_message;

  StaticTerrainMesh mesh_enu{};
  std::size_t pre_decimation_triangles = 0;
  std::size_t final_triangles = 0;
  std::size_t terrain_triangles = 0;
  std::size_t obstacle_triangles = 0;
  std::size_t planar_hole_voxels_filled = 0;
  std::size_t active_tsdf_voxels = 0;
};

class ArenaMeshReconstructor {
 public:
  [[nodiscard]] static ReconstructedArenaMeshResult reconstruct_and_decimate(
      const OrientedPointCloudEnu& cloud,
      const ArenaGeofence& geofence,
      const MeshReconstructorConfig& cfg = MeshReconstructorConfig{});

  // Exports a standards-compliant binary glTF 2.0 (.glb) storing
  // `asset.extras.coordinate_frame = "ENU_meters"` plus geofence & WGS-84 datum metadata for
  // direct loading by `ar_fpv::StaticMeshOcclusionProvider` and future web/satellite frontends.
  static bool export_enu_glb(
      const std::string& glb_path,
      const StaticTerrainMesh& mesh_enu,
      const ArenaGeofence* optional_geofence = nullptr,
      std::string* out_error = nullptr);
};

}  // namespace ar_fpv::mapping
