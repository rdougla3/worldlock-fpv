#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"

namespace ar_fpv::mapping {

// Surveyed portable RTK Base / Launch Pad datum anchoring local ENU (0, 0, 0) to WGS-84.
// Designed for bidirectional Google Maps / RFC 7946 GeoJSON frontend integration while preserving
// Source of Truth Section 5's < 10 km local float32 ENU precision guardrail.
struct Wgs84Datum {
  double lat_deg = 30.267153;        // Geodetic latitude (deg North)
  double lon_deg = -97.743061;       // Geodetic longitude (deg East)
  double alt_ellipsoid_m = 165.0;    // WGS-84 ellipsoidal height at Launch Pad (0,0,0) (m)
};

// Exact WGS-84 geodetic <-> ECEF <-> local tangent plane ENU conversions (< 0.01 mm round-trip).
[[nodiscard]] Eigen::Vector3d wgs84_to_ecef(
    double lat_deg,
    double lon_deg,
    double alt_ellipsoid_m) noexcept;

[[nodiscard]] Eigen::Vector3d wgs84_to_local_enu(
    const Wgs84Datum& pad_datum,
    double lat_deg,
    double lon_deg,
    double alt_ellipsoid_m) noexcept;

[[nodiscard]] Eigen::Vector3d local_enu_to_wgs84(
    const Wgs84Datum& pad_datum,
    const Eigen::Vector3d& p_enu_m) noexcept;  // Returns (lat_deg, lon_deg, alt_ellipsoid_m)

// Canonical camera rotation R_{FLU <- RDF} for fixed nose camera with +camera_uptilt_deg pitch.
[[nodiscard]] Eigen::Matrix3d compute_R_flu_cam_rdf(double camera_uptilt_deg) noexcept;

// Exact Kannala-Brandt Velocity-in-FOV audit for a moving airframe sample.
struct VelocityFovCheck {
  bool checked = false;       // False when speed < min_speed_mps (hover / in-place yaw)
  bool in_fov = true;         // True when off-axis angle, crab angle, and pixel border all pass
  double speed_mps = 0.0;
  double horizontal_crab_deg = 0.0;
  double off_axis_deg = 0.0;
  Eigen::Vector2d pixel_uv = Eigen::Vector2d::Zero();
  double min_border_dist_px = 0.0;
};

[[nodiscard]] VelocityFovCheck evaluate_velocity_in_fov(
    const Sophus::SE3d& T_world_cam,
    const Eigen::Matrix3d& R_enu_flu,
    const Eigen::Vector3d& v_enu_mps,
    const KannalaBrandtIntrinsics& intr,
    double min_speed_mps = 0.50,
    double max_horizontal_crab_deg = 45.0,
    double max_off_axis_deg = 48.0,
    double min_border_px = 60.0) noexcept;

struct VirtualEntityPlacement {
  int entity_id = 0;
  std::string kind = "race_gate";
  Eigen::Vector3d center_enu_m = Eigen::Vector3d::Zero();
  double yaw_enu_deg = 0.0;
  double bounding_radius_m = 1.75;
};

struct GeofenceValidationResult {
  bool valid = false;
  bool pad_inside = false;
  double signed_area_m2 = 0.0;
  double target_arena_area_m2 = 0.0;
  double perimeter_m = 0.0;
  double pad_clearance_m = 0.0;
  std::vector<int> out_of_bounds_entity_ids;
  std::string error_message;
};

// Convex & non-convex 2.5D dual-boundary polygonal geofence (local ENU meters + WGS-84 GeoJSON):
//   1. `vertices_ccw_enu()` (`Hard Flight Geofence` / `outer_geofence`): absolute legal & safety
//      keep-in wall. Neither planned trajectories nor reactive avoidance detours may cross it.
//   2. `target_arena_vertices_ccw_enu()` (`Target Arena`): inner polygon to be 3D-reconstructed for
//      AR racing. When only 1 `target_arena` polygon is drawn in the Groundstation, the `+6.0 m`
//      outward `Hard Flight Geofence` is auto-generated around it; legacy single-polygon GeoJSONs
//      default both polygons identically for 100% backward compatibility.
class ArenaGeofence {
 public:
  ArenaGeofence() = default;

  // Legacy/single-polygon initializer: sets Hard Flight Geofence (and defaults Target Arena to match).
  bool set_from_enu_polygon(
      const std::vector<Eigen::Vector2d>& vertices_enu_xy_m,
      double min_alt_enu_m = 0.0,
      double max_alt_enu_m = 25.0,
      double safety_inset_m = 2.5,
      const Wgs84Datum& pad_datum = Wgs84Datum{},
      std::string* out_error = nullptr);

  // Dual-polygon initializer: explicit inner `Target Arena` + explicit outer `Hard Flight Geofence`.
  bool set_from_dual_enu_polygons(
      const std::vector<Eigen::Vector2d>& target_arena_enu_xy_m,
      const std::vector<Eigen::Vector2d>& hard_flight_geofence_enu_xy_m,
      double min_alt_enu_m = 0.0,
      double max_alt_enu_m = 25.0,
      double safety_inset_m = 2.0,
      const Wgs84Datum& pad_datum = Wgs84Datum{},
      std::string* out_error = nullptr);

  // Single `Target Arena` polygon with automatic `+outer_buffer_m` (default +6.0 m) outward
  // expansion to form the `Hard Flight Geofence`.
  bool set_from_target_arena_with_outer_buffer(
      const std::vector<Eigen::Vector2d>& target_arena_enu_xy_m,
      double outer_buffer_m = 6.0,
      double min_alt_enu_m = 0.0,
      double max_alt_enu_m = 25.0,
      double safety_inset_m = 2.0,
      const Wgs84Datum& pad_datum = Wgs84Datum{},
      std::string* out_error = nullptr);

  // Parses RFC 7946 GeoJSON (FeatureCollection with `target_arena` and/or `outer_geofence`/`geofence`,
  // Feature, or Polygon) OR local ENU JSON (`vertices_enu_xy_m` / `target_arena_vertices_enu_xy_m`).
  bool load_from_geojson_or_enu_string(
      const std::string& json_text,
      std::string* out_error = nullptr);

  bool load_from_file(
      const std::string& path,
      std::string* out_error = nullptr);

  // Exports an RFC 7946 GeoJSON FeatureCollection containing the Hard Flight Geofence, Target Arena,
  // safety-inset flight boundary, Launch Pad (0,0,0) marker, and optional virtual gates.
  [[nodiscard]] std::string export_frontend_geojson(
      const std::vector<VirtualEntityPlacement>& entities = {}) const;

  [[nodiscard]] bool is_valid() const noexcept { return valid_; }
  [[nodiscard]] bool has_distinct_target_arena() const noexcept { return has_distinct_target_arena_; }
  [[nodiscard]] double auto_outer_buffer_m() const noexcept { return auto_outer_buffer_m_; }
  [[nodiscard]] const Wgs84Datum& pad_datum() const noexcept { return pad_datum_; }

  // Outer Hard Flight Geofence
  [[nodiscard]] const std::vector<Eigen::Vector2d>& vertices_ccw_enu() const noexcept {
    return vertices_ccw_enu_;
  }
  [[nodiscard]] const std::vector<Eigen::Vector2d>& inset_vertices_ccw_enu() const noexcept {
    return inset_vertices_ccw_enu_;
  }
  // Inner Target Arena
  [[nodiscard]] const std::vector<Eigen::Vector2d>& target_arena_vertices_ccw_enu() const noexcept {
    return target_arena_vertices_ccw_enu_;
  }

  [[nodiscard]] double min_alt_enu_m() const noexcept { return min_alt_enu_m_; }
  [[nodiscard]] double max_alt_enu_m() const noexcept { return max_alt_enu_m_; }
  [[nodiscard]] double safety_inset_m() const noexcept { return safety_inset_m_; }

  [[nodiscard]] Eigen::Vector2d aabb_min_xy() const noexcept { return aabb_min_; }
  [[nodiscard]] Eigen::Vector2d aabb_max_xy() const noexcept { return aabb_max_; }
  [[nodiscard]] Eigen::Vector2d target_aabb_min_xy() const noexcept { return target_aabb_min_; }
  [[nodiscard]] Eigen::Vector2d target_aabb_max_xy() const noexcept { return target_aabb_max_; }
  [[nodiscard]] double area_m2() const noexcept { return area_m2_; }
  [[nodiscard]] double target_arena_area_m2() const noexcept { return target_area_m2_; }

  // Exact point-in-polygon & signed Euclidean distance to outer Hard Flight Geofence boundary:
  //   > 0 : strictly inside Hard Flight Geofence
  //   = 0 : on boundary edge
  //   < 0 : outside Hard Flight Geofence
  [[nodiscard]] bool contains_xy(double x_enu_m, double y_enu_m) const noexcept;
  [[nodiscard]] double signed_distance_to_boundary_m(double x_enu_m, double y_enu_m) const noexcept;

  // Point-in-polygon & signed distance to inner Target Arena boundary
  [[nodiscard]] bool target_arena_contains_xy(double x_enu_m, double y_enu_m) const noexcept;
  [[nodiscard]] double signed_distance_to_target_arena_m(double x_enu_m, double y_enu_m) const noexcept;

  [[nodiscard]] bool contains_3d(
      const Eigen::Vector3d& p_enu_m,
      double required_margin_m = 0.0) const noexcept;

  // Verifies that an entire straight 2D segment [a, b] maintains >= min_clearance_m from the
  // outer Hard Flight Geofence boundary (crucial for concave/L-shaped non-convex polygons!).
  [[nodiscard]] bool segment_stays_inside(
      const Eigen::Vector2d& a_xy,
      const Eigen::Vector2d& b_xy,
      double min_clearance_m) const noexcept;

  [[nodiscard]] GeofenceValidationResult validate_entities(
      const std::vector<VirtualEntityPlacement>& entities) const;

 private:
  bool valid_ = false;
  bool has_distinct_target_arena_ = false;
  double auto_outer_buffer_m_ = 0.0;
  Wgs84Datum pad_datum_{};
  double min_alt_enu_m_ = 0.0;
  double max_alt_enu_m_ = 25.0;
  double safety_inset_m_ = 2.5;
  double area_m2_ = 0.0;
  double target_area_m2_ = 0.0;
  Eigen::Vector2d aabb_min_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d aabb_max_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d target_aabb_min_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d target_aabb_max_ = Eigen::Vector2d::Zero();
  std::vector<Eigen::Vector2d> vertices_ccw_enu_;
  std::vector<Eigen::Vector2d> inset_vertices_ccw_enu_;
  std::vector<Eigen::Vector2d> target_arena_vertices_ccw_enu_;
};

// Optional 3D obstacle & terrain query callbacks supplied by Phase 1 CoarseVoxelMap3D during
// Phase 2 top-down trajectory carving (empty in open-loop preview mode).
struct CarvingEnvironmentCallbacks {
  // Returns true if sphere of `radius_m` at `p_enu_m` is free of scouted obstacles.
  std::function<bool(const Eigen::Vector3d& p_enu_m, double radius_m)> is_sphere_free;
  // Returns local scouted ground elevation z_gnd(x, y) in ENU meters (0.0 if flat/unknown).
  std::function<double(double x_enu_m, double y_enu_m)> ground_height_enu;
  // Maximum scouted obstacle height above local ground (AGL, meters) discovered during Phase 0+1.
  double max_obstacle_agl_m = 0.0;
};

struct MappingPlannerConfig {
  // 6S LiPo tame flight endurance budget (default 6.58 min target, 8.0 min hard cap).
  double target_max_duration_s = 395.0;
  double hard_cap_duration_s = 480.0;
  double nominal_cruise_speed_mps = 6.4;
  double min_cruise_speed_mps = 3.8;
  double max_tame_speed_mps = 8.0;
  double turn_blend_radius_m = 3.0;

  // Fixed FPV camera geometry on body FLU (+28 deg upward pitch).
  double camera_uptilt_deg = 28.0;
  Eigen::Vector3d p_body_cam_flu_m = Eigen::Vector3d(0.11, 0.0, 0.035);
  KannalaBrandtIntrinsics fov_check_intrinsics{
      .intrinsics_id = 0,
      .width = 1280,
      .height = 720,
      .fx = 611.15,
      .fy = 611.15,
      .cx = 640.0,
      .cy = 360.0,
      .k = {-0.018, 0.003, -0.0004, 0.0},
      .max_fov_deg = 140.0,
  };

  // Velocity-in-FOV safety contract: whenever speed >= min_speed_for_fov_check_mps, the 3D velocity
  // vector must remain strictly inside the forward fisheye cone and >= min_velocity_pixel_border_px
  // inside all 4 image edges (replacing legacy ~83 deg blind lateral crabbing!).
  bool enforce_velocity_in_fov = true;
  double min_speed_for_fov_check_mps = 0.50;
  double max_horizontal_crab_deg = 45.0;
  double max_velocity_off_axis_deg = 48.0;
  double min_velocity_pixel_border_px = 60.0;

  // 3-Stage Single-Camera Scout architecture:
  //   Phase 0: Helical Periscope Climb over Launch Pad (0,0) -> locks H_scout = H_tallest + margin
  //   Phase 1: Overhead Coarse Scout at H_scout -> populates 3D CoarseVoxelMap3D & z_gnd(x,y)
  //   Phase 2: Top-Down Carved Multi-Tier Oblique + Cross-Grid scan (high -> mid -> low -> ceiling)
  bool enable_three_stage_scout = true;
  bool top_down_tier_ordering = true;
  bool trim_redundant_loops_for_hard_cap = false;
  double periscope_helix_radius_m = 1.65;
  double periscope_target_alt_m = 13.5;       // Overridden dynamically in closed-loop Phase 0
  double scout_altitude_override_m = -1.0;    // If > 0, locks Phase 1 scout altitude explicitly
  double scout_clearance_above_canopy_m = 3.8;
  double min_scout_alt_m = 11.5;
  double obstacle_carve_inflation_m = 1.18;

  // Multi-tier AGL layers (clamped automatically below geofence max_alt_enu_m - 1.5 m).
  double ultra_low_perimeter_alt_m = 1.85;
  double low_orbit_alt_m = 4.45;
  double mid_grid_alt_m = 9.45;
  double high_grid_alt_m = 11.15;
  double grid_line_spacing_m = 5.4;

  // Keyframe trigger thresholds for SfM/MVS
  double keyframe_translation_step_m = 1.32;
  double keyframe_rotation_step_deg = 9.8;
  double sample_dt_s = 0.05;  // 20 Hz trajectory table (interpolated to 120 Hz / 1 kHz in sim)

  // Counterfactual toggles:
  //   CF-M1: wings-level single-altitude nadir-style lawnmower ignoring +28 deg uptilt & notches.
  //   CF-M7: legacy bottom-up ~83 deg blind perimeter crabbing ignoring Velocity-in-FOV.
  bool counterfactual_naive_nadir_lawnmower = false;
  bool counterfactual_legacy_blind_crab = false;

  // 6S 1550 mAh pack model for endurance estimation
  double battery_capacity_mah = 1550.0;
  double hover_current_amps_6s = 6.4;
};

struct MappingTrajectorySample {
  double t_s = 0.0;
  Eigen::Vector3d p_enu_body_m = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_enu_body_mps = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R_enu_flu = Eigen::Matrix3d::Identity();
  Eigen::Vector3d omega_flu_rad_s = Eigen::Vector3d::Zero();
  double accel_norm_g = 1.0;
  Sophus::SE3d T_world_cam{};
  bool trigger_keyframe = false;
  bool velocity_in_fov = true;
  double velocity_off_axis_deg = 0.0;
  double horizontal_crab_deg = 0.0;
  std::string phase = "cruise";  // "pad_ritual" | "periscope_climb" | "overhead_scout" | "mapping_pass"
};

struct PlannedMappingMission {
  bool valid = false;
  std::string error_message;

  double total_duration_s = 0.0;
  double total_distance_m = 0.0;
  double chosen_cruise_speed_mps = 0.0;
  double resolved_scout_alt_m = 0.0;
  double min_geofence_clearance_m = 0.0;
  double peak_omega_deg_s = 0.0;
  double peak_accel_g = 1.0;
  double max_velocity_off_axis_deg = 0.0;
  double max_horizontal_crab_deg = 0.0;
  double velocity_in_fov_compliance_pct = 100.0;
  double estimated_consumed_mah = 0.0;
  double estimated_remaining_soc_pct = 100.0;
  std::size_t geofence_violation_samples = 0;
  std::size_t velocity_outside_fov_samples = 0;
  std::size_t carved_or_rerouted_waypoints = 0;
  std::size_t skipped_blocked_waypoints = 0;
  std::size_t keyframe_count = 0;

  std::vector<std::string> coverage_warnings;
  std::vector<Eigen::Vector3d> coarse_waypoints_enu_m;
  std::vector<MappingTrajectorySample> samples;
  std::vector<std::size_t> keyframe_sample_indices;
};

struct FrustumCoverageReport {
  std::size_t total_test_points = 0;
  std::size_t covered_ge_3_views = 0;
  double multi_view_coverage_pct = 0.0;
  double vertical_facade_coverage_pct = 0.0;
  double ground_coverage_pct = 0.0;
  double mean_observations_per_point = 0.0;
};

class MappingFlightPlanner {
 public:
  // Plans a complete preview or open-loop 3-stage mission (Phase 0 + Phase 1 + Top-Down Phase 2).
  [[nodiscard]] static PlannedMappingMission plan_mission(
      const ArenaGeofence& geofence,
      const MappingPlannerConfig& cfg = MappingPlannerConfig{},
      const CarvingEnvironmentCallbacks* optional_carve_env = nullptr);

  // Stage-specific trajectory generators used by ClosedLoopMappingFlightRunner & Isaac Sim RTX:
  //   Stage 0: Vertical helical Periscope Climb over Launch Pad (0,0) up to `max_climb_alt_m`.
  [[nodiscard]] static PlannedMappingMission plan_phase0_periscope_climb(
      const ArenaGeofence& geofence,
      double max_climb_alt_m,
      const MappingPlannerConfig& cfg = MappingPlannerConfig{});

  //   Stage 1: Overhead Coarse Scout loop + center cross-chord at locked `scout_alt_m`.
  [[nodiscard]] static PlannedMappingMission plan_phase1_overhead_scout(
      const ArenaGeofence& geofence,
      double scout_alt_m,
      double start_t_s = 0.0,
      const Eigen::Vector3d& start_pos_enu_m = Eigen::Vector3d(0.0, 0.0, 12.0),
      const MappingPlannerConfig& cfg = MappingPlannerConfig{});

  //   Stage 2: Top-Down Multi-Tier Oblique + Cross-Grid carved against Phase 1 CoarseVoxelMap3D!
  [[nodiscard]] static PlannedMappingMission plan_phase2_carved_oblique(
      const ArenaGeofence& geofence,
      double start_t_s,
      const Eigen::Vector3d& start_pos_enu_m,
      const CarvingEnvironmentCallbacks& carve_env,
      const MappingPlannerConfig& cfg = MappingPlannerConfig{});

  // 3D free-space A* detour router strictly inside Hard Flight Geofence & outside scouted/live
  // obstacle spheres (handles non-convex concave spectator notches cleanly!).
  [[nodiscard]] static bool route_safe_detour_3d(
      const ArenaGeofence& geofence,
      const Eigen::Vector3d& start_enu_m,
      const Eigen::Vector3d& goal_enu_m,
      double min_geofence_clear_m,
      double max_z_m,
      double obstacle_radius_m,
      const CarvingEnvironmentCallbacks& carve_env,
      std::vector<Eigen::Vector3d>* out_path_enu_m);

  // Evaluates how well a planned mission's keyframes observe a set of 3D arena surface points +
  // outward normals through the actual Kannala-Brandt fisheye frustum (verifying >= 3-view MVS
  // parallax coverage across vertical building walls, tree trunks, and ground!).
  [[nodiscard]] static FrustumCoverageReport evaluate_surface_coverage(
      const PlannedMappingMission& mission,
      const KannalaBrandtIntrinsics& intr,
      const std::vector<Eigen::Vector3d>& surface_points_enu,
      const std::vector<Eigen::Vector3d>& surface_normals_enu,
      const std::vector<bool>& is_vertical_obstacle,
      double max_slant_range_m = 34.0);
};

}  // namespace ar_fpv::mapping
