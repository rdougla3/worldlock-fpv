#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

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

// Challenging terrain & unmapped-obstacle stress presets for active avoidance + SfM testing.
enum class ChallengeArenaPreset : std::uint8_t {
  kStandardCompoundUrbanPark = 0,
  // Two 16.5 m tall interior oaks + 3 unmapped perimeter trees encroaching on the 2.5 m inset ring
  kStaleSatelliteTallOaksAndPerimeterTrees = 1,
  // Steep +6.2 m (~14 deg) sloped hillside/ravine + canopy-shadowed thin 6-10 cm branches/poles
  kSteepHillsideAndShadowedThinBranches = 2,
  // Narrow corridor boxed in by 22 m overhanging canopy walls with legal ceiling max_alt = 16.0 m
  kCeilingBlockedCulDeSacTrap = 3,
};

struct CompoundArenaGroundTruth {
  ChallengeArenaPreset preset = ChallengeArenaPreset::kStandardCompoundUrbanPark;
  ArenaGeofence geofence{};
  std::string frontend_geojson;
  KannalaBrandtIntrinsics intrinsics{};
  std::vector<VirtualEntityPlacement> virtual_gates;

  StaticTerrainMesh gt_mesh_enu{};
  std::vector<ArenaSurfaceClass> triangle_classes;
};

struct SyntheticCaptureOptions {
  bool enable_dynamic_cloud_shadows = true;   // Sweeping 56% cloud shadow bands + sun drift
  bool enable_specular_glare = true;          // View-dependent sun glare on glass & metal roofs
  bool inject_no_cheat_rtk_imu_noise = true;  // 1.4 cm 3D RTK + 0.11 deg attitude noise on priors
  double rtk_pos_noise_std_m = 0.014;
  double imu_att_noise_std_deg = 0.11;
  std::uint64_t rng_seed = 20261226ULL;
  int num_threads = 0;
};

// Prebuilt BVH raycaster for fast closed-loop distorted kb4 RGB camera rendering (ZERO GT depth
// exposed to flight/mapping code) plus independent hidden safety-clearance grading for tests.
class SimulatedArenaRaySensor {
 public:
  explicit SimulatedArenaRaySensor(
      const CompoundArenaGroundTruth& arena,
      const SyntheticCaptureOptions& opts = SyntheticCaptureOptions{});
  ~SimulatedArenaRaySensor();

  SimulatedArenaRaySensor(const SimulatedArenaRaySensor&) = delete;
  SimulatedArenaRaySensor& operator=(const SimulatedArenaRaySensor&) = delete;

  [[nodiscard]] const KannalaBrandtIntrinsics& full_intrinsics() const noexcept;
  [[nodiscard]] const KannalaBrandtIntrinsics& half_nav_intrinsics() const noexcept;

  // Renders a single distorted Kannala-Brandt fisheye RGB frame at `t_s` from `T_world_cam_true`.
  // When `half_res_nav == true`, renders on the 2x2-binned navigation pyramid (e.g., 640x360) for
  // real-time 10-20 Hz onboard motion-stereo/TTC evaluation.
  [[nodiscard]] CapturedMappingKeyframe render_fisheye_frame(
      std::uint64_t frame_id,
      double t_s,
      const Sophus::SE3d& T_world_cam_true,
      const Sophus::SE3d& T_world_cam_noisy_prior,
      bool half_res_nav = false) const;

  // Hidden ground-truth test oracle ONLY: exact Euclidean distance (m) from `p_enu_m` to the
  // closest triangle surface in `arena.gt_mesh_enu` (separately reporting above-ground obstacles
  // and ground terrain). Never callable by `ScoutHorizonAndVoxelEstimator` or `AvoidanceController`.
  [[nodiscard]] double min_true_clearance_to_all_surfaces_m(
      const Eigen::Vector3d& p_enu_m,
      double search_radius_m = 10.0) const noexcept;

  [[nodiscard]] double min_true_clearance_to_obstacles_only_m(
      const Eigen::Vector3d& p_enu_m,
      double search_radius_m = 10.0) const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class CompoundUrbanParkSimulator {
 public:
  [[nodiscard]] static CompoundArenaGroundTruth build_ground_truth(bool mode_1080p = false);

  [[nodiscard]] static CompoundArenaGroundTruth build_challenge_ground_truth(
      ChallengeArenaPreset preset,
      bool mode_1080p = false);

  [[nodiscard]] static double terrain_height_enu(double x_enu_m, double y_enu_m) noexcept;

  [[nodiscard]] static double terrain_height_for_preset_enu(
      ChallengeArenaPreset preset,
      double x_enu_m,
      double y_enu_m) noexcept;

  // Renders no-cheat distorted Kannala-Brandt fisheye RGB keyframes + perturbed RTK/IMU pose
  // priors along a planned mapping trajectory.
  [[nodiscard]] static std::vector<CapturedMappingKeyframe> capture_mapping_keyframes(
      const CompoundArenaGroundTruth& arena,
      const PlannedMappingMission& mission,
      const SyntheticCaptureOptions& opts = SyntheticCaptureOptions{});
};

}  // namespace ar_fpv::mapping
