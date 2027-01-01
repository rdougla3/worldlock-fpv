#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>

#include "../db/groundstation_store.hpp"
#include "ar_fpv/visual_design/asset_catalog.hpp"

namespace ar_fpv::gsd {

// ============================================================================
// 1. Hierarchical Spatial Scene Graph (Parent-Child SE(3) + Compound Prefabs)
// ============================================================================
struct ResolvedSceneNode {
  ScenarioEntityRecord raw;
  bool is_group = false;
  bool had_parent_cycle_or_orphan = false;
  Sophus::SE3d T_parent_local{};
  Sophus::SE3d T_world_enu{};
  Eigen::Vector3f world_scale_xyz{1.0f, 1.0f, 1.0f};
  std::optional<visual_design::AssetBlueprint> blueprint;
  visual_design::EvaluatedColliderSpec collider{};
  EntityAnimationSpec resolved_animation{};
};

class ResolvedSceneGraph {
 public:
  [[nodiscard]] static ResolvedSceneGraph build(
      std::span<const ScenarioEntityRecord> entities,
      std::span<const EntityDefinitionRecord> store_defs = {});

  [[nodiscard]] const std::vector<ResolvedSceneNode>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const ResolvedSceneNode* find_node(std::string_view instance_id) const noexcept;

  // Instantiates a multi-node compound prefab (parent group + child asset nodes) at `root_pos_enu`.
  [[nodiscard]] static std::vector<ScenarioEntityRecord> instantiate_prefab_nodes(
      std::string_view prefab_id,
      const std::array<double, 3>& root_pos_enu_m,
      const std::array<double, 4>& root_quat_enu_xyzw = {0.0, 0.0, 0.0, 1.0});

 private:
  std::vector<ResolvedSceneNode> nodes_;
  std::unordered_map<std::string, std::size_t> index_by_id_;
};

// ============================================================================
// 2. Polymorphic Game-Mode Role Descriptors & Validation Reports
// ============================================================================
struct RoleSlotDescriptor {
  std::string slot_id;
  std::string label;
  bool required = false;
  bool allows_multiple = false;
  std::uint32_t required_capability_flags = visual_design::AssetCapabilityFlags::kNone;
  std::string description;

  [[nodiscard]] nlohmann::json to_json() const;
};

enum class ValidationSeverity : std::uint8_t {
  kInfo = 0,
  kWarning = 1,
  kError = 2,
};

struct ModeValidationIssue {
  ValidationSeverity severity = ValidationSeverity::kError;
  std::string slot_id;
  std::string node_id;
  std::string message;

  [[nodiscard]] nlohmann::json to_json() const;
};

struct ModeValidationReport {
  std::string mode_type;
  bool ready_to_launch = true;
  std::vector<ModeValidationIssue> issues;
  std::vector<std::array<double, 3>> preview_course_spline_enu;

  void add(ValidationSeverity sev, std::string slot, std::string node, std::string msg) {
    if (sev == ValidationSeverity::kError) ready_to_launch = false;
    issues.push_back({sev, std::move(slot), std::move(node), std::move(msg)});
  }
  [[nodiscard]] nlohmann::json to_json() const;
};

// ============================================================================
// 3. Directional Portal Passages, Orbit Hints & Course Violation Policies
// ============================================================================
enum class PortalDirection : std::uint8_t {
  kForward = 0,  // -X_gate -> +X_gate
  kReverse = 1,  // +X_gate -> -X_gate (180-deg yaw-flipped portal normal)
};

// Advisory return-loop hint for 3D racing-line splines, handoff chevrons, and editor visualization
// whenever two consecutive passages traverse the same gate. Any exterior return path is legal in play.
enum class OrbitReturnHint : std::uint8_t {
  kAutoSideOrTop = 0,
  kOverTopPowerloop = 1,
  kAroundLeftPost = 2,
  kAroundRightPost = 3,
  kUnderBottom = 4,
};

enum class CourseViolationPolicy : std::uint8_t {
  kCasualNoPenalty = 0,        // Advance past skipped gate(s) with +0s penalty (marks lap non-clean)
  kTimePenaltyContinue = 1,    // Add N * penalty_seconds_per_skipped_gate & continue forward safely
  kKillLapProceedToStart = 2,  // Invalidate current lap; reset target to start_passage for next lap
  kDisqualifyDnf = 3,          // End participant's run immediately as DNF
};

enum class RaceTopology : std::uint8_t {
  kClosedCircuit = 0,
  kPointToPoint = 1,
};

enum class StartTriggerKind : std::uint8_t {
  kCountdownGantryShutter = 0,  // Clock starts on countdown GO!
  kFlyingStartOnCross = 1,      // Clock starts when pilot crosses start_passage
};

[[nodiscard]] std::string_view portal_direction_to_string(PortalDirection d) noexcept;
[[nodiscard]] PortalDirection portal_direction_from_string(std::string_view s) noexcept;
[[nodiscard]] std::string_view orbit_hint_to_string(OrbitReturnHint h) noexcept;
[[nodiscard]] OrbitReturnHint orbit_hint_from_string(std::string_view s) noexcept;
[[nodiscard]] std::string_view violation_policy_to_string(CourseViolationPolicy p) noexcept;
[[nodiscard]] CourseViolationPolicy violation_policy_from_string(std::string_view s) noexcept;
[[nodiscard]] std::string_view race_topology_to_string(RaceTopology t) noexcept;
[[nodiscard]] RaceTopology race_topology_from_string(std::string_view s) noexcept;

struct PortalPassageSpec {
  std::string gate_node_id;
  PortalDirection direction = PortalDirection::kForward;
  OrbitReturnHint orbit_hint = OrbitReturnHint::kAutoSideOrTop;
  std::string passage_label;

  [[nodiscard]] bool same_directed_portal(const PortalPassageSpec& other) const noexcept {
    return !gate_node_id.empty() && gate_node_id == other.gate_node_id &&
           direction == other.direction;
  }
  [[nodiscard]] nlohmann::json to_json() const;
  [[nodiscard]] static PortalPassageSpec from_json(const nlohmann::json& j);
};

struct TrackPickupBinding {
  std::string node_id;
  float cooldown_s = 8.0f;

  [[nodiscard]] nlohmann::json to_json() const;
  [[nodiscard]] static TrackPickupBinding from_json(const nlohmann::json& j);
};

// ============================================================================
// 4. Polymorphic Game-Mode Definition Interface & Concrete Implementations
// ============================================================================
class IGameModeDefinition {
 public:
  virtual ~IGameModeDefinition() = default;

  [[nodiscard]] virtual std::string_view mode_type() const noexcept = 0;
  [[nodiscard]] virtual std::string_view display_name() const noexcept = 0;
  [[nodiscard]] virtual std::vector<RoleSlotDescriptor> role_slot_descriptors() const = 0;
  [[nodiscard]] virtual ModeValidationReport validate(const ResolvedSceneGraph& graph) const = 0;
  [[nodiscard]] virtual nlohmann::json to_json() const = 0;

  // Parses polymorphic `scenario.game_mode_json` or losslessly migrates legacy `race_v1` scenarios.
  [[nodiscard]] static std::unique_ptr<IGameModeDefinition> parse_or_migrate(
      const ScenarioRecord& scenario,
      const ResolvedSceneGraph& graph);

  [[nodiscard]] static nlohmann::json list_supported_game_modes_metadata_json();
};

class RaceGameModeDefinition : public IGameModeDefinition {
 public:
  RaceTopology topology = RaceTopology::kClosedCircuit;
  StartTriggerKind start_trigger = StartTriggerKind::kCountdownGantryShutter;
  CourseViolationPolicy violation_policy = CourseViolationPolicy::kTimePenaltyContinue;
  float penalty_seconds_per_skipped_gate = 5.0f;
  bool penalize_wrong_way_traversal = false;

  PortalPassageSpec start_passage{};
  std::vector<PortalPassageSpec> checkpoint_passages;
  PortalPassageSpec finish_passage{};
  // True when migrated from legacy v1 `entities = [G_0..G_{N-1}]` where G_{N-1} != G_0 wrapped to G_0,
  // or false in v2 where `finish_passage == start_passage` represents the shared Start/Finish line!
  bool legacy_implicit_loop_wrap = false;

  std::vector<std::string> staging_spawn_ids;
  std::vector<TrackPickupBinding> track_pickups;

  int lap_count = 3;
  float countdown_seconds = 3.0f;
  Eigen::Vector3f course_neon_hue_rgb{0.05f, 0.88f, 1.00f};
  std::string exposure_profile = "standard_outdoor";

  [[nodiscard]] std::string_view mode_type() const noexcept override { return "race"; }
  [[nodiscard]] std::string_view display_name() const noexcept override { return "Multi-Pilot Race"; }
  [[nodiscard]] std::vector<RoleSlotDescriptor> role_slot_descriptors() const override;
  [[nodiscard]] ModeValidationReport validate(const ResolvedSceneGraph& graph) const override;
  [[nodiscard]] nlohmann::json to_json() const override;

  // Ordered expanded passage list:
  //   - Standard: [start_passage, checkpoint_passages..., finish_passage] (size >= 2)
  //   - Legacy 1-gate implicit v1 fallback: [start_passage] if finish_passage.gate_node_id is empty
  [[nodiscard]] std::vector<PortalPassageSpec> expanded_passages() const;

  // Index to advance to upon crossing `finish_passage` when starting Lap 2+:
  //   - When `finish_passage` is the same directed portal as `start_passage` (e.g. [Gantry, G1, G2, Gantry]
  //     or 1-gate [Gantry, Gantry]), crossing `finish_passage` at the end of Lap 1 ALSO crosses the
  //     Start/Finish line into Lap 2, so Lap 2+ starts at index 1!
  //   - Otherwise (distinct finish & start portals), Lap 2+ wraps to index 0 (`start_passage`).
  [[nodiscard]] int lap_wrap_target_passage_index() const noexcept;

  // Generates a 3D Catmull-Rom course curve in ENU meters, automatically inserting exterior
  // Powerloop / Side-Orbit loop arcs whenever consecutive passages traverse the same gate!
  [[nodiscard]] std::vector<Eigen::Vector3d> build_course_spline_enu(
      const ResolvedSceneGraph& graph) const;

  [[nodiscard]] static std::unique_ptr<RaceGameModeDefinition> from_json(const nlohmann::json& j);
};

class TimeTrialGameModeDefinition final : public RaceGameModeDefinition {
 public:
  std::string reference_ghost_artifact_id;

  TimeTrialGameModeDefinition() {
    violation_policy = CourseViolationPolicy::kKillLapProceedToStart;
    lap_count = 3;
  }

  [[nodiscard]] std::string_view mode_type() const noexcept override { return "time_trial"; }
  [[nodiscard]] std::string_view display_name() const noexcept override {
    return "Time Trial & Ghost Attack";
  }
  [[nodiscard]] nlohmann::json to_json() const override;
  [[nodiscard]] static std::unique_ptr<TimeTrialGameModeDefinition> from_json(const nlohmann::json& j);
};

class BattleArenaGameModeDefinition final : public IGameModeDefinition {
 public:
  struct TeamSpawnGroup {
    std::string team_id;
    std::string name;
    std::string color_hex = "#14f1d9";
    std::vector<std::string> spawn_node_ids;
  };
  struct ObjectiveZoneBinding {
    std::string node_id;
    float points_per_second = 1.0f;
  };

  std::string format = "ffa";  // "ffa" | "team_skirmish"
  std::vector<TeamSpawnGroup> teams;
  std::vector<TrackPickupBinding> pickup_spawners;
  std::vector<ObjectiveZoneBinding> capture_zones;
  int score_limit = 10;
  float time_limit_s = 180.0f;
  int initial_ammo = 3;
  float lock_on_time_s = 1.1f;

  [[nodiscard]] std::string_view mode_type() const noexcept override { return "battle_arena"; }
  [[nodiscard]] std::string_view display_name() const noexcept override {
    return "Battle Arena & Territory";
  }
  [[nodiscard]] std::vector<RoleSlotDescriptor> role_slot_descriptors() const override;
  [[nodiscard]] ModeValidationReport validate(const ResolvedSceneGraph& graph) const override;
  [[nodiscard]] nlohmann::json to_json() const override;
  [[nodiscard]] static std::unique_ptr<BattleArenaGameModeDefinition> from_json(
      const nlohmann::json& j);
};

class FreeFlightGameModeDefinition final : public IGameModeDefinition {
 public:
  bool local_portal_shockwaves = true;
  bool local_pickup_practice = true;
  Eigen::Vector3f sandbox_neon_hue_rgb{0.05f, 0.88f, 1.00f};

  [[nodiscard]] std::string_view mode_type() const noexcept override { return "free_flight"; }
  [[nodiscard]] std::string_view display_name() const noexcept override {
    return "Free Flight Sandbox";
  }
  [[nodiscard]] std::vector<RoleSlotDescriptor> role_slot_descriptors() const override;
  [[nodiscard]] ModeValidationReport validate(const ResolvedSceneGraph& graph) const override;
  [[nodiscard]] nlohmann::json to_json() const override;
  [[nodiscard]] static std::unique_ptr<FreeFlightGameModeDefinition> from_json(
      const nlohmann::json& j);
};

}  // namespace ar_fpv::gsd
