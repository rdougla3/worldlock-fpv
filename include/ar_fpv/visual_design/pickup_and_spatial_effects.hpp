#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/visual_design/design_tokens.hpp"
#include "ar_fpv/visual_design/mesh_primitives.hpp"

namespace ar_fpv::visual_design {

// ============================================================================
// 1. Pickups & Interactable Objects (6 Category-Distinct Visual Signatures)
// ============================================================================
enum class PickupArchetype : std::uint8_t {
  kSpeedBoost = 0,       // Solar-Gold Triple Nested Sonic Chevrons inside Venturi Ring
  kShieldCell = 1,       // Cryo-Blue Fresnel Energy Sphere + Counter-Rotating Gimbal Rings
  kRepairIntegrity = 2,  // Bio-Emerald 3D Symmetric Med-Cross Prism + Rising Pulse Halos
  kOrdnanceCharge = 3,   // Vermilion 4-Fin Seeker Spire + Armed Tip Filaments
  kSonarRevealOrb = 4,   // Iris-Violet Gyro-Scanner + Continuous Radial Radar Ping Rings
  kObjectiveRelic = 5,   // Prismatic Ivory-Gold Crowned Bipyramid + Sky Light-Pillar
};

enum class PickupLifecycleState : std::uint8_t {
  kAvailable = 0,           // Active hovering pickup (+ automatic proximity magnetism surge < 4.5 m)
  kCollectedBurst = 1,      // Outward shockwave + rising dissolve sparks immediately after pickup
  kCooldownRespawning = 2,  // Smoked pad + 360-deg radial cooldown sweep + final-25% holo-materialize
};

struct PickupVisualNode {
  std::string instance_id;
  PickupArchetype archetype = PickupArchetype::kSpeedBoost;
  PickupLifecycleState state = PickupLifecycleState::kAvailable;
  Sophus::SE3d T_world_pickup_enu{};  // Base ground/hover anchor pose (+X forward for directional boosts)
  float radius_scale = 1.0f;
  bool grounded_pedestal = true;
  float ground_z_enu_m = 0.0f;

  // Event & Cooldown state
  std::uint64_t t_collected_exp_us = 0;  // Used when `state == kCollectedBurst`
  float cooldown_progress_01 = 0.0f;     // [0..1] radial refill when `state == kCooldownRespawning`
};

[[nodiscard]] std::string_view pickup_archetype_to_string(PickupArchetype a) noexcept;
[[nodiscard]] PickupArchetype pickup_archetype_from_string(std::string_view s) noexcept;

// ============================================================================
// 2. Environmental & Spatial AR UI (Boundaries, Waypoints, Pings & Notifications)
// ============================================================================
struct GeofenceBoundaryVisualSpec {
  std::vector<Eigen::Vector2d> vertices_enu_xy_m;  // Closed 2D polygon in local ENU meters
  float floor_z_enu_m = 0.0f;
  float curtain_height_m = 8.0f;
  float reveal_outer_distance_m = 16.0f;  // Completely invisible beyond 16 m (zero clutter!)
  float reveal_full_distance_m = 3.5f;    // High-urgency tactical lattice inside 3.5 m
};

enum class SpatialMarkerKind : std::uint8_t {
  kNavigationWaypoint = 0,  // Slender teal navigation beacon + distance flag
  kSharedPointOfInterest = 1,  // Pulsing teammate/marshal POI ping ring + vertical beam
  kObjectiveBeacon = 2,     // High-priority gold mission objective spire
  kWorldNotification = 3,   // Transient floating world-space event callout badge
};

struct SpatialEnvironmentMarker {
  SpatialMarkerKind kind = SpatialMarkerKind::kNavigationWaypoint;
  Eigen::Vector3d anchor_enu_m = Eigen::Vector3d::Zero();
  std::string label = "WAYPOINT";
  float pillar_height_m = 10.0f;
  std::uint64_t t_created_exp_us = 0;
  float lifetime_s = 0.0f;  // <= 0 = persistent, > 0 = fades out cleanly after lifetime_s
};

struct EnvironmentalPhaseWave {
  bool active = false;
  Eigen::Vector3d origin_enu_m = Eigen::Vector3d::Zero();
  std::uint64_t t_trigger_exp_us = 0;
  float duration_s = 2.4f;
  float max_radius_m = 55.0f;
  SemanticTokenId token = SemanticTokenId::kRacePersonalBest;
};

struct SpatialEnvironmentVisualState {
  std::vector<PickupVisualNode> pickups;
  std::vector<GeofenceBoundaryVisualSpec> geofences;
  std::vector<SpatialEnvironmentMarker> markers;
  EnvironmentalPhaseWave phase_wave{};
};

class PickupAndSpatialVisualSystem {
 public:
  static void emit_pickup_node(
      const Sophus::SE3d& T_world_ego_cam,
      std::uint64_t t_exp_mid_us,
      const PickupVisualNode& node,
      AmbientExposureProfile profile,
      WorldlockRenderBatch& out_batch);

  static void emit_geofence_boundary(
      const Sophus::SE3d& T_world_ego_cam,
      std::uint64_t t_exp_mid_us,
      const GeofenceBoundaryVisualSpec& fence,
      AmbientExposureProfile profile,
      WorldlockRenderBatch& out_batch);

  static void emit_spatial_marker(
      const Sophus::SE3d& T_world_ego_cam,
      std::uint64_t t_exp_mid_us,
      const SpatialEnvironmentMarker& marker,
      AmbientExposureProfile profile,
      WorldlockRenderBatch& out_batch);

  static void emit_all(
      const Sophus::SE3d& T_world_ego_cam,
      std::uint64_t t_exp_mid_us,
      const SpatialEnvironmentVisualState& state,
      AmbientExposureProfile profile,
      WorldlockRenderBatch& out_batch);
};

}  // namespace ar_fpv::visual_design
