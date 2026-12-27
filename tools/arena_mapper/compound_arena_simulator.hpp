#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/occlusion_provider.hpp"
#include "geofence_planner.hpp"
#include "rtk_fisheye_sfm.hpp"

namespace ar_fpv::mapping {

enum class ArenaSurfaceClass : std::uint8_t {
  kTerrain = 0,
  kBuildingConcrete = 1,
  kBuildingOverhang = 2,
  kSpecularGlassOrMetal = 3,
  kTreeTrunkOrCanopy = 4,
  kThinUtilityPole = 5,
};

struct CompoundArenaGroundTruth {
  ArenaGeofence geofence{};
  std::string frontend_geojson;
  KannalaBrandtIntrinsics intrinsics{};
  std::vector<VirtualEntityPlacement> virtual_gates;

  StaticTerrainMesh gt_mesh_enu{};
  std::vector<ArenaSurfaceClass> triangle_classes;
};

struct SyntheticCaptureOptions {
  bool enable_dynamic_cloud_shadows = true;   // Sweeping 48% cloud shadow bands + sun drift
  bool enable_specular_glare = true;          // View-dependent sun glare on glass & metal roofs
  bool inject_no_cheat_rtk_imu_noise = true;  // 1.4 cm 3D RTK + 0.11 deg attitude noise on priors
  double rtk_pos_noise_std_m = 0.014;
  double imu_att_noise_std_deg = 0.11;
  std::uint64_t rng_seed = 20261226ULL;
  int num_threads = 0;
};

class CompoundUrbanParkSimulator {
 public:
  // Builds the authoritative multi-feature Compound Urban-Park ground-truth environment:
  // - Non-convex 6-vertex WGS-84 GeoJSON geofence around Launch Pad (0,0,0)
  // - South-East L-Shaped Industrial Hangar (5.4 m high) with reflective glass window bays,
  //   glossy metallic roof panels, low-texture concrete walls, and a 3.15 m cantilevered portico
  // - North Control Tower (6.6 m high) with observation glazing
  // - Concrete courtyard jersey barrier + 2 thin utility light poles (r = 0.19 m)
  // - 8 corridor & courtyard trees (trunks + foliage crowns) + rolling meadow terrain
  // - 5 virtual FPV race gates placed inside the geofence
  [[nodiscard]] static CompoundArenaGroundTruth build_ground_truth(bool mode_1080p = false);

  [[nodiscard]] static double terrain_height_enu(double x_enu_m, double y_enu_m) noexcept;

  // Renders no-cheat distorted Kannala-Brandt fisheye RGB keyframes + perturbed RTK/IMU pose
  // priors along a planned mapping trajectory using a fast BVH raycaster with procedural material
  // micro-textures, dynamic cloud-shadow sweeps, and Blinn-Phong glass/metal specular glare.
  [[nodiscard]] static std::vector<CapturedMappingKeyframe> capture_mapping_keyframes(
      const CompoundArenaGroundTruth& arena,
      const PlannedMappingMission& mission,
      const SyntheticCaptureOptions& opts = SyntheticCaptureOptions{});
};

}  // namespace ar_fpv::mapping
