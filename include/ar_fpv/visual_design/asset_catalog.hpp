#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>

#include "ar_fpv/visual_design/battle_visual_effects.hpp"
#include "ar_fpv/visual_design/design_tokens.hpp"
#include "ar_fpv/visual_design/pickup_and_spatial_effects.hpp"
#include "ar_fpv/visual_design/race_visual_effects.hpp"
#include "virtual_entity_geometry.hpp"

namespace ar_fpv::visual_design {

// ============================================================================
// 1. Asset Capability Flags & Parametric Schema Metadata
// ============================================================================
namespace AssetCapabilityFlags {
inline constexpr std::uint32_t kNone = 0u;
inline constexpr std::uint32_t kPortalTraverse = 1u << 0;    // Valid directional portal (Start/Checkpoint/Finish)
inline constexpr std::uint32_t kProximityTrigger = 1u << 1;  // Collectible pickup / proximity trigger
inline constexpr std::uint32_t kVolumeZone = 1u << 2;        // Hold / capture / staging cylinder or box
inline constexpr std::uint32_t kSpawnAnchor = 1u << 3;       // Oriented 6-DoF launch or respawn slot
inline constexpr std::uint32_t kVisualLandmark = 1u << 4;    // Spatial beacon, pylon, or prop
}  // namespace AssetCapabilityFlags

[[nodiscard]] std::vector<std::string> capability_flags_to_names(std::uint32_t flags);
[[nodiscard]] std::uint32_t capability_flags_from_names(const nlohmann::json& arr) noexcept;

struct AssetParamField {
  std::string key;           // e.g. "half_width_m", "half_height_m", "neon_hue_rgb", "radius_m"
  std::string label;         // Human-readable inspector label
  std::string kind;          // "float" | "bool" | "rgb"
  nlohmann::json default_val;
  double min_val = 0.0;
  double max_val = 100.0;
  double step = 0.05;
  std::string unit;          // "m", "s", ""

  [[nodiscard]] nlohmann::json to_json() const;
};

enum class ColliderShapeKind : std::uint8_t {
  kNone = 0,
  kOrientedPortalRect = 1,     // YZ-plane rectangular aperture [-hw..+hw] x [-hh..+hh]
  kOrientedPortalEllipse = 2,  // YZ-plane elliptical/circular aperture (y/hw)^2 + (z/hh)^2 <= 1
  kSphere = 3,                 // 3D sphere of radius `radius_m`
  kVerticalCylinder = 4,       // ENU cylinder of `radius_m` and `[0..height_m]`
};

struct EvaluatedColliderSpec {
  ColliderShapeKind kind = ColliderShapeKind::kNone;
  float half_width_m = 1.65f;
  float half_height_m = 1.55f;
  float radius_m = 1.25f;
  float height_m = 3.50f;
  float clearance_margin_m = 0.12f;

  [[nodiscard]] nlohmann::json to_json() const;
};

// ============================================================================
// 2. Canonical Shared Asset Blueprint & Compound Prefab Templates
// ============================================================================
struct AssetBlueprint {
  std::string def_id;
  std::string category;      // "gate" | "pickup" | "zone" | "anchor" | "enemy" | "prop"
  std::string display_name;
  std::string description;
  std::string shape_kind;    // Canonical generator key
  std::uint32_t capability_flags = AssetCapabilityFlags::kNone;

  nlohmann::json default_params_json = nlohmann::json::object();
  std::vector<AssetParamField> param_schema;
  EntityAnimationSpec default_animation{};
  nlohmann::json behaviors_schema_json = nlohmann::json::object();
  bool v1_enabled = true;

  [[nodiscard]] bool has_capability(std::uint32_t flag) const noexcept {
    return (capability_flags & flag) == flag;
  }
  [[nodiscard]] nlohmann::json to_entity_definition_dto_json() const;
};

struct PrefabChildNodeTemplate {
  std::string local_id;
  std::string parent_local_id;  // Empty if direct child of prefab root group
  std::string def_id;           // Empty if sub-group
  std::string label;
  std::array<double, 3> local_pos_enu_m{0.0, 0.0, 0.0};
  std::array<double, 4> local_quat_xyzw{0.0, 0.0, 0.0, 1.0};
  std::string placement_mode = "free_3d";
  nlohmann::json param_overrides = nlohmann::json::object();
};

struct PrefabTemplate {
  std::string prefab_id;
  std::string display_name;
  std::string category;
  std::string description;
  std::vector<PrefabChildNodeTemplate> nodes;

  [[nodiscard]] nlohmann::json to_json() const;
};

// ============================================================================
// 3. Canonical Binary Preview Mesh ("WLM1") Shared With GSS 3D Scenario Builder
// ============================================================================
struct AssetPreviewMesh {
  std::vector<ColoredVertexEnu> opaque_tris_local;
  std::vector<ColoredVertexEnu> translucent_tris_local;
  std::vector<Eigen::Vector3f> collider_lines_local;  // Pairs of endpoints (GL_LINES / THREE.LineSegments)
};

struct AssetInstanceVisualContext {
  Sophus::SE3d T_world_node_enu{};
  Eigen::Vector3f scale_xyz{1.0f, 1.0f, 1.0f};
  bool grounded = true;
  float ground_elevation_enu_m = 0.0f;
  nlohmann::json param_overrides = nlohmann::json::object();
  EntityAnimationSpec animation{};

  // Decoupled runtime visual state supplied by the active polymorphic Game Mode controller
  float hdr_power_gain = 1.0f;       // e.g. 3.90 (Active), 0.86 (Standby), 0.11 (Dormant)
  float active_focus_01 = 0.5f;
  bool reverse_portal_direction = false;
  bool is_countdown = false;
  float countdown_remaining_s = 0.0f;
  float go_shutter_open_01 = 1.0f;
  Eigen::Vector3f neon_hue_override_rgb{-1.0f, -1.0f, -1.0f};  // < 0 uses asset/course default
  PickupLifecycleState pickup_state = PickupLifecycleState::kAvailable;
  float cooldown_progress_01 = 0.0f;
  std::uint64_t t_event_exp_us = 0;
  float zone_capture_progress_01 = 0.65f;
  bool zone_contested = false;
};

class AssetCatalog {
 public:
  // Built-in single-source-of-truth asset blueprints shared by Core Compositor and GSS Scenario Builder.
  [[nodiscard]] static const std::vector<AssetBlueprint>& builtin_blueprints();
  [[nodiscard]] static std::optional<AssetBlueprint> find_blueprint(std::string_view def_id);

  // Built-in multi-node compound prefabs for 1-click Scenario Builder instantiation.
  [[nodiscard]] static const std::vector<PrefabTemplate>& builtin_prefabs();
  [[nodiscard]] static std::optional<PrefabTemplate> find_prefab(std::string_view prefab_id);

  // Merges blueprint `default_params_json` with node `param_overrides` and `scale_xyz`, returning
  // the exact canonical hitbox used by Race/Battle controllers and 3D Editor collider overlays.
  [[nodiscard]] static nlohmann::json resolve_effective_params(
      const AssetBlueprint& bp,
      const nlohmann::json& param_overrides);

  [[nodiscard]] static EvaluatedColliderSpec evaluate_collider(
      const AssetBlueprint& bp,
      const nlohmann::json& param_overrides = nlohmann::json::object(),
      const Eigen::Vector3f& scale_xyz = Eigen::Vector3f::Ones());

  // Emits live 120 Hz exposure-locked (`t_exp_mid_us`) world-space geometry into `out_batch`
  // for the hardware Vulkan compositor.
  static void emit_world_asset_instance(
      const Sophus::SE3d& T_world_ego_cam,
      std::uint64_t t_exp_mid_us,
      const AssetBlueprint& bp,
      const AssetInstanceVisualContext& ctx,
      AmbientExposureProfile exposure_profile,
      WorldlockRenderBatch& out_batch);

  // Generates a local-space (`T_world_node = Identity`) preview mesh + canonical collider wireframe
  // for the GSS Three.js 3D Scenario Builder using the exact same C++ procedural generators!
  [[nodiscard]] static AssetPreviewMesh generate_preview_mesh(
      const AssetBlueprint& bp,
      const nlohmann::json& param_overrides = nlohmann::json::object(),
      const Eigen::Vector3f& scale_xyz = Eigen::Vector3f::Ones(),
      float preview_hdr_power = 3.85f);

  // Encodes `AssetPreviewMesh` into compact little-endian "WLM1" binary wire bytes for HTTP/IPC.
  [[nodiscard]] static std::vector<std::uint8_t> encode_preview_mesh_wlm1(
      const AssetPreviewMesh& mesh);
};

}  // namespace ar_fpv::visual_design
