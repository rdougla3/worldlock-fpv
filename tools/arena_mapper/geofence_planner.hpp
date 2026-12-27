#pragma once

#include <cstddef>
#include <cstdint>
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
  double perimeter_m = 0.0;
  double pad_clearance_m = 0.0;
  std::vector<int> out_of_bounds_entity_ids;
  std::string error_message;
};

// Convex & non-convex 2.5D polygonal geofence boundary (local ENU meters + WGS-84 GeoJSON sync).
class ArenaGeofence {
 public:
  ArenaGeofence() = default;

  // Initializes from local ENU (East, North) polygon vertices; automatically enforces CCW winding
  // and strips duplicate closing ring vertices.
  bool set_from_enu_polygon(
      const std::vector<Eigen::Vector2d>& vertices_enu_xy_m,
      double min_alt_enu_m = 0.0,
      double max_alt_enu_m = 25.0,
      double safety_inset_m = 2.5,
      const Wgs84Datum& pad_datum = Wgs84Datum{},
      std::string* out_error = nullptr);

  // Parses RFC 7946 GeoJSON (FeatureCollection, Feature, or Polygon with [lon, lat] exterior ring)
  // OR local ENU JSON (`vertices_enu_xy_m`).
  bool load_from_geojson_or_enu_string(
      const std::string& json_text,
      std::string* out_error = nullptr);

  bool load_from_file(
      const std::string& path,
      std::string* out_error = nullptr);

  // Exports an RFC 7946 GeoJSON FeatureCollection containing the outer geofence, safety-inset
  // flight boundary, Launch Pad (0,0,0) marker, and optional virtual gates for satellite-map UIs.
  [[nodiscard]] std::string export_frontend_geojson(
      const std::vector<VirtualEntityPlacement>& entities = {}) const;

  [[nodiscard]] bool is_valid() const noexcept { return valid_; }
  [[nodiscard]] const Wgs84Datum& pad_datum() const noexcept { return pad_datum_; }
  [[nodiscard]] const std::vector<Eigen::Vector2d>& vertices_ccw_enu() const noexcept {
    return vertices_ccw_enu_;
  }
  [[nodiscard]] const std::vector<Eigen::Vector2d>& inset_vertices_ccw_enu() const noexcept {
    return inset_vertices_ccw_enu_;
  }
  [[nodiscard]] double min_alt_enu_m() const noexcept { return min_alt_enu_m_; }
  [[nodiscard]] double max_alt_enu_m() const noexcept { return max_alt_enu_m_; }
  [[nodiscard]] double safety_inset_m() const noexcept { return safety_inset_m_; }

  [[nodiscard]] Eigen::Vector2d aabb_min_xy() const noexcept { return aabb_min_; }
  [[nodiscard]] Eigen::Vector2d aabb_max_xy() const noexcept { return aabb_max_; }
  [[nodiscard]] double area_m2() const noexcept { return area_m2_; }

  // Exact point-in-polygon & signed Euclidean distance to outer geofence boundary:
  //   > 0 : strictly inside geofence
  //   = 0 : on boundary edge
  //   < 0 : outside geofence
  [[nodiscard]] bool contains_xy(double x_enu_m, double y_enu_m) const noexcept;
  [[nodiscard]] double signed_distance_to_boundary_m(double x_enu_m, double y_enu_m) const noexcept;

  [[nodiscard]] bool contains_3d(
      const Eigen::Vector3d& p_enu_m,
      double required_margin_m = 0.0) const noexcept;

  // Verifies that an entire straight 2D segment [a, b] maintains >= min_clearance_m from the
  // geofence boundary (crucial for concave/L-shaped non-convex polygons!).
  [[nodiscard]] bool segment_stays_inside(
      const Eigen::Vector2d& a_xy,
      const Eigen::Vector2d& b_xy,
      double min_clearance_m) const noexcept;

  [[nodiscard]] GeofenceValidationResult validate_entities(
      const std::vector<VirtualEntityPlacement>& entities) const;

 private:
  bool valid_ = false;
  Wgs84Datum pad_datum_{};
  double min_alt_enu_m_ = 0.0;
  double max_alt_enu_m_ = 25.0;
  double safety_inset_m_ = 2.5;
  double area_m2_ = 0.0;
  Eigen::Vector2d aabb_min_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d aabb_max_ = Eigen::Vector2d::Zero();
  std::vector<Eigen::Vector2d> vertices_ccw_enu_;
  std::vector<Eigen::Vector2d> inset_vertices_ccw_enu_;
};

struct MappingPlannerConfig {
  // 6S LiPo tame flight endurance budget (default 6.5 min target, 8.0 min hard cap).
  double target_max_duration_s = 390.0;
  double hard_cap_duration_s = 480.0;
  double nominal_cruise_speed_mps = 5.4;
  double min_cruise_speed_mps = 3.8;
  double max_tame_speed_mps = 7.2;
  double turn_blend_radius_m = 2.8;

  // Fixed FPV camera geometry on body FLU (+28 deg upward pitch).
  double camera_uptilt_deg = 28.0;
  Eigen::Vector3d p_body_cam_flu_m = Eigen::Vector3d(0.11, 0.0, 0.035);

  // Multi-tier AGL layers (clamped automatically below geofence max_alt_enu_m - 1.5 m).
  // Perimeter standoff orbits fly low (1.22 m, 2.02 m & 4.45 m) in clear boundary airspace so the
  // +28 deg uptilted camera sees under 3.2 m overhangs & vertical walls; interior cross-grids fly
  // safely above buildings/trees (7.65 m & 8.85 m) banked so the 140 deg fisheye sweeps canyons.
  double ultra_low_perimeter_alt_m = 1.85;
  double low_orbit_alt_m = 4.45;
  double mid_grid_alt_m = 9.45;
  double high_grid_alt_m = 11.15;
  double grid_line_spacing_m = 4.8;

  // Keyframe trigger thresholds for SfM/MVS
  double keyframe_translation_step_m = 1.28;
  double keyframe_rotation_step_deg = 9.5;
  double sample_dt_s = 0.05;  // 20 Hz trajectory table (interpolated to 120 Hz / 1 kHz in sim)

  // Counterfactual toggle (`CF-M1`): wings-level single-altitude nadir-style lawnmower
  // ignoring +28 deg FPV camera uptilt and non-convex concave corner routing.
  bool counterfactual_naive_nadir_lawnmower = false;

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
  std::string phase = "cruise";
};

struct PlannedMappingMission {
  bool valid = false;
  std::string error_message;

  double total_duration_s = 0.0;
  double total_distance_m = 0.0;
  double chosen_cruise_speed_mps = 0.0;
  double min_geofence_clearance_m = 0.0;
  double peak_omega_deg_s = 0.0;
  double peak_accel_g = 1.0;
  double estimated_consumed_mah = 0.0;
  double estimated_remaining_soc_pct = 100.0;
  std::size_t geofence_violation_samples = 0;
  std::size_t keyframe_count = 0;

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
  [[nodiscard]] static PlannedMappingMission plan_mission(
      const ArenaGeofence& geofence,
      const MappingPlannerConfig& cfg = MappingPlannerConfig{});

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
