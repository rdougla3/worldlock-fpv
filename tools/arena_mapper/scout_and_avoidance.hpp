#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"
#include "compound_arena_simulator.hpp"
#include "geofence_planner.hpp"
#include "rtk_fisheye_sfm.hpp"

namespace ar_fpv::mapping {

enum class AvoidanceActionState : std::uint8_t {
  kNominalCruise = 0,
  kHardBrakeHold = 1,
  kLookBeforeMoveDetour = 2,
  kVerifiedTubeBacktrackOrRtl = 3,
};

// 3D Coarse Occupancy, Free-Space & Terrain Elevation Grid populated purely from single-camera
// RTK-posed fisheye keyframes (Phase 0 Periscope + Phase 1 Overhead Scout + live Phase 2 updates).
class CoarseVoxelMap3D {
 public:
  CoarseVoxelMap3D() = default;

  void initialize(
      const ArenaGeofence& geofence,
      double voxel_size_m = 0.35,
      double ground_cell_m = 1.40);

  // Integrates triangulated 3D surface points + camera-to-hit free-space rays.
  void integrate_point_cloud(
      const OrientedPointCloudEnu& cloud,
      std::uint16_t min_hits_for_occupied = 2);

  // Integrates incremental live motion-stereo obstacle hits during Phase 2 flight.
  void integrate_live_corridor_hits(
      const Eigen::Vector3d& cam_origin_enu,
      const std::vector<Eigen::Vector3d>& hit_points_enu,
      std::uint16_t hit_weight = 2);

  // Finalizes smooth 2.5D terrain height estimate z_gnd(x, y) from lower-envelope ground returns.
  void rebuild_terrain_elevation_estimate();

  [[nodiscard]] double estimate_ground_z(double x_enu_m, double y_enu_m) const noexcept;

  // Returns true if sphere of `radius_m` centered at `p_enu_m` does not intersect any confirmed
  // above-ground Occupied obstacle voxel (z_voxel > z_gnd + 0.45 m).
  [[nodiscard]] bool is_sphere_free_of_obstacles(
      const Eigen::Vector3d& p_enu_m,
      double radius_m) const noexcept;

  // Distance to closest confirmed above-ground Occupied voxel center (infinity if none within max_r).
  [[nodiscard]] double distance_to_nearest_occupied_m(
      const Eigen::Vector3d& p_enu_m,
      double max_search_r_m = 12.0) const noexcept;

  [[nodiscard]] double max_occupied_z_enu_m() const noexcept { return max_occupied_z_enu_m_; }
  [[nodiscard]] double max_occupied_agl_m() const noexcept { return max_occupied_agl_m_; }
  [[nodiscard]] std::size_t occupied_obstacle_voxel_count() const noexcept {
    return obstacle_voxel_centers_.size();
  }
  [[nodiscard]] std::size_t verified_free_voxel_count() const noexcept {
    return verified_free_voxels_;
  }

  [[nodiscard]] CarvingEnvironmentCallbacks make_carving_callbacks() const;

 private:
  void refresh_obstacle_cache();

  bool initialized_ = false;
  double voxel_m_ = 0.35;
  double gnd_cell_m_ = 1.40;
  std::uint16_t min_occ_hits_ = 2;
  Eigen::Vector3d origin_enu_ = Eigen::Vector3d::Zero();
  int nx_ = 0;
  int ny_ = 0;
  int nz_ = 0;
  int gnx_ = 0;
  int gny_ = 0;

  std::vector<std::uint16_t> hit_counts_;
  std::vector<std::uint16_t> free_counts_;
  std::vector<double> ground_z_grid_;
  std::vector<bool> ground_cell_observed_;

  // Spatial bucket index over confirmed above-ground obstacle voxel centers for < 1 us queries
  double bucket_m_ = 1.75;
  int bnx_ = 0;
  int bny_ = 0;
  std::vector<Eigen::Vector3d> obstacle_voxel_centers_;
  std::vector<std::vector<std::uint32_t>> xy_buckets_;
  double max_occupied_z_enu_m_ = 0.0;
  double max_occupied_agl_m_ = 0.0;
  std::size_t verified_free_voxels_ = 0;
};

struct PeriscopeCanopyEstimate {
  bool valid = false;
  bool ceiling_exceeded = false;
  double detected_max_obstacle_z_m = 0.0;
  double recommended_scout_alt_m = 12.0;
  std::size_t triangulated_obstacle_clusters = 0;
  std::string diagnostic_message;
};

class ScoutHorizonAndVoxelEstimator {
 public:
  // Phase 0: Vertical-helix RTK epipolar triangulation + 360-deg sky-horizon silhouette audit
  // using ONLY distorted kb4 RGB frames + noisy RTK/IMU priors.
  [[nodiscard]] static PeriscopeCanopyEstimate estimate_canopy_ceiling_from_periscope(
      const std::vector<CapturedMappingKeyframe>& periscope_keyframes,
      const KannalaBrandtIntrinsics& intr,
      const ArenaGeofence& geofence,
      const MappingPlannerConfig& cfg = MappingPlannerConfig{});

  // Phase 1: Fast strided single-camera RTK multi-view stereo populating `out_map` from Phase 0 +
  // Phase 1 overhead scout keyframes.
  static void populate_coarse_map_from_overhead_scout(
      const std::vector<CapturedMappingKeyframe>& scout_keyframes,
      const KannalaBrandtIntrinsics& intr,
      const ArenaGeofence& geofence,
      CoarseVoxelMap3D* out_map,
      bool high_sensitivity_periscope = false);
};

struct CorridorHazardDetection {
  bool hazard_in_braking_zone = false;
  bool hazard_in_lookahead_zone = false;
  bool ttc_looming_triggered = false;
  double min_corridor_obstacle_dist_m = 99.0;
  double estimated_ttc_s = 99.0;
  Eigen::Vector3d closest_hazard_enu_m = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector3d> confirmed_corridor_hits_enu;
  std::vector<Eigen::Vector3d> wide_cone_obstacle_hits_enu;
};

struct MotionStereoTtcConfig {
  std::size_t history_window_frames = 8;
  double corridor_tube_radius_m = 0.78;   // Swept airframe (2.23x 0.35 m radius) along upcoming path
  double max_detect_range_m = 11.5;
  double min_baseline_perp_m = 0.085;     // Minimum perpendicular ray-to-baseline lever arm
  double brake_reaction_time_s = 0.18;
  double brake_max_decel_mps2 = 6.5;
  double brake_static_margin_m = 2.15;
  double ttc_hard_brake_threshold_s = 1.18;
  double min_ground_clearance_agl_m = 0.78;
};

// Online frame-by-frame Single-Camera RTK Motion-Stereo + Gyro-Derotated Optical-Flow Looming
// detector operating strictly on distorted kb4 RGB navigation frames + noisy RTK/IMU priors.
class OnboardMotionStereoTtcDetector {
 public:
  explicit OnboardMotionStereoTtcDetector(
      const KannalaBrandtIntrinsics& nav_intr,
      const MotionStereoTtcConfig& cfg = MotionStereoTtcConfig{});

  void reset();
  void clear_trigger_streaks() noexcept {
    consecutive_ttc_hits_ = 0;
    consecutive_corridor_hits_ = 0;
  }

  // Ingests a new navigation frame and checks the upcoming 3D planned trajectory corridor.
  [[nodiscard]] CorridorHazardDetection step_frame(
      const CapturedMappingKeyframe& nav_frame,
      const Eigen::Vector3d& p_body_prior_enu,
      const Eigen::Vector3d& v_body_prior_mps,
      const std::vector<Eigen::Vector3d>& upcoming_path_enu,
      const CoarseVoxelMap3D& coarse_map);

  [[nodiscard]] double compute_braking_distance_m(double speed_mps) const noexcept;

 private:
  struct NavHistoryEntry {
    double t_s = 0.0;
    Sophus::SE3d T_world_cam{};
    std::vector<float> luma;
    std::vector<float> grad_mag;
    std::vector<std::uint32_t> census;
  };

  KannalaBrandtIntrinsics intr_{};
  MotionStereoTtcConfig cfg_{};
  std::vector<NavHistoryEntry> history_;
  int consecutive_ttc_hits_ = 0;
  int consecutive_corridor_hits_ = 0;
};

struct ClosedLoopFlightReport {
  bool mission_completed = false;
  bool aborted_on_pad_ceiling_overflow = false;
  bool terminated_via_verified_tube_rtl = false;

  double resolved_scout_alt_m = 0.0;
  double detected_canopy_top_z_m = 0.0;
  double flight_duration_s = 0.0;
  double total_distance_m = 0.0;
  double estimated_remaining_soc_pct = 100.0;

  // Hidden ground-truth physical safety grading metrics
  double min_true_all_surface_clearance_m = 99.0;
  double min_true_obstacle_clearance_m = 99.0;
  double min_geofence_clearance_m = 99.0;
  std::size_t true_collision_samples = 0;  // Samples with true clearance < collision_radius_m (0.35 m)
  std::size_t geofence_violation_samples = 0;
  std::size_t ceiling_violation_samples = 0;
  std::size_t velocity_outside_fov_samples = 0;
  double velocity_in_fov_compliance_pct = 100.0;

  // Avoidance activity counters
  std::size_t hard_brake_events = 0;
  std::size_t false_positive_brake_events = 0;  // Brakes when true obstacle clearance > 4.8 m!
  std::size_t live_detour_replans = 0;
  std::size_t phase2_carved_waypoints = 0;
  std::size_t skipped_waypoints = 0;

  std::vector<std::string> coverage_warnings;
  PlannedMappingMission executed_mission{};
  std::vector<CapturedMappingKeyframe> captured_full_res_keyframes;
};

class ClosedLoopMappingFlightRunner {
 public:
  // Executes the full 3-stage Periscope -> Overhead Scout -> Carved Top-Down Oblique + Live
  // Motion-Stereo/TTC Avoidance loop against `arena` using strictly no-cheat RGB + noisy RTK/IMU!
  [[nodiscard]] static ClosedLoopFlightReport execute_three_stage_mission(
      const CompoundArenaGroundTruth& arena,
      const MappingPlannerConfig& planner_cfg = MappingPlannerConfig{},
      const SyntheticCaptureOptions& capture_opts = SyntheticCaptureOptions{},
      const MotionStereoTtcConfig& avoidance_cfg = MotionStereoTtcConfig{});

  // Counterfactual baseline: flies a pre-planned open-loop mission WITHOUT Phase 0/1 scout carving
  // or Phase 2 active collision avoidance, grading physical collisions against `arena`.
  [[nodiscard]] static ClosedLoopFlightReport evaluate_open_loop_mission_safety(
      const CompoundArenaGroundTruth& arena,
      const PlannedMappingMission& open_loop_mission,
      bool capture_keyframes = false,
      const SyntheticCaptureOptions& capture_opts = SyntheticCaptureOptions{});
};

}  // namespace ar_fpv::mapping

