#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/visual_design/design_tokens.hpp"
#include "ar_fpv/visual_design/mesh_primitives.hpp"
#include "virtual_entity_geometry.hpp"

namespace ar_fpv::visual_design {

// ============================================================================
// 1. Race Mode Gameplay Semantics (Strictly Decoupled from Visual Presentation)
// ============================================================================
enum class RaceLifecyclePhase : std::uint8_t {
  kStagingToStart = 0,  // Navigating toward start line / launch staging pad
  kCountdown = 1,       // Pre-race countdown sequence on Start Gantry (e.g. 5..4..3..2..1..GO)
  kRacing = 2,          // Active timed course traversal
  kFinished = 3,        // Checkered finish / cool-down lap
};

struct RaceGateNode {
  int sequence_index = 0;
  std::string label;
  Sophus::SE3d T_world_gate_enu{};
  float half_width_m = 1.65f;
  float half_height_m = 1.55f;
  bool is_start_finish = false;
  bool is_dive_ring = false;
  bool grounded = true;
  float ground_elevation_enu_m = 0.0f;
  EntityAnimationSpec animation{};
};

struct GateTraversalEvent {
  int gate_seq = -1;
  std::uint64_t t_cross_exp_us = 0;
  Eigen::Vector2f portal_offset_yz_m = Eigen::Vector2f::Zero();  // Crossing point in local gate YZ
  float crossing_speed_mps = 20.0f;
  float split_delta_s = 0.0f;       // Negative = faster than reference/PB
  bool has_split_delta = false;
  bool is_personal_best = false;
  bool completed_lap = false;
  int completed_lap_number = 0;
  float completed_lap_time_s = 0.0f;
};

struct RaceCourseGameplayState {
  RaceLifecyclePhase phase = RaceLifecyclePhase::kRacing;
  std::vector<RaceGateNode> gates;
  int active_gate_seq = 0;

  // Countdown & commencement timing (evaluated at `t_exp_mid_us`)
  float countdown_remaining_s = 0.0f;
  std::uint64_t race_go_exp_us = 0;

  // Recent gate clear event driving continuous power-down, portal shockwave & split feedback
  std::optional<GateTraversalEvent> last_traversal;

  // Relative standings & lap progress
  int current_lap = 1;
  int total_laps = 3;
  int ego_position = 1;
  int total_racers = 1;

  // Staging / marshaling beacon location when `phase == kStagingToStart`
  Eigen::Vector3d staging_zone_enu_m{0.0, 0.0, 0.0};
  std::string staging_label = "RACE STAGING";
};

// ============================================================================
// 2. Configurable Race Visual Presentation & Architectural Gate Variants
// ============================================================================
enum class GateVisualVariant : std::uint8_t {
  kAeroPylon = 0,          // Chamfered smoked-carbon aero posts + dual-rail ionized aperture + ground pads
  kPrecisionAperture = 1,  // Minimalist floating mitered corner brackets + thin inner laser membrane
  kDiveHalo = 2,           // Smooth 32-seg turbine ring + Vernier dial ticks + axial depth tunnel rings
  kStartFinishGantry = 3,  // Open-bottom grand arch + 5-cell F1 countdown light array & laser shutter
};

struct RaceVisualStyleConfig {
  AmbientExposureProfile exposure_profile = AmbientExposureProfile::kStandardOutdoor;
  GateVisualVariant standard_gate_variant = GateVisualVariant::kPrecisionAperture;
  bool auto_promote_start_and_rings = true;  // Uses kStartFinishGantry & kDiveHalo on tagged nodes

  // Single-hue electrical power-state model: differentiates Active (white-hot HDR + optical bloom +
  // full ground spill), Upcoming (regulated sub-bloom standby filament), and Dormant (powered-down
  // dark anodized hardware) via luminous intensity rather than jarring color swaps.
  bool intensity_driven_gate_states = true;
  Eigen::Vector3f gate_neon_hue_rgb{0.05f, 0.88f, 1.00f};
  bool show_ground_light_spill = true;

  bool show_exit_flow_chevrons = true;       // 3D curved handoff chevrons from Gate N -> Gate N+1
  bool show_racing_line_ribbon = false;      // Optional curvature/speed-coded 3D trajectory guide
  bool show_portal_edge_membrane = true;     // Soft-feathered 12 cm inner rim energy field
  bool show_wrong_way_warning = true;        // Signal-coral cross-bars if approaching active gate backward
  bool show_screen_space_guidance = true;    // Peripheral next-gate arc + compact split/lap micro-HUD
};

[[nodiscard]] std::string_view gate_visual_variant_to_string(GateVisualVariant v) noexcept;
[[nodiscard]] GateVisualVariant gate_visual_variant_from_string(std::string_view s) noexcept;

// ============================================================================
// 3. Race Visual Effect Composer
// ============================================================================
class RaceVisualEffectSystem {
 public:
  // Emits a single gate using the chosen `GateVisualVariant`, dark anodized U-channel housing,
  // inlaid HDR neon emitter channel, and additive ground light spill.
  static void emit_single_gate(
      const Sophus::SE3d& T_world_ego_cam,
      std::uint64_t t_exp_mid_us,
      const RaceGateNode& gate,
      GateVisualVariant variant,
      const DualPolarityMaterial& blended_mat,
      float active_focus_01,
      float corner_snap_expand_m,
      bool is_countdown,
      float countdown_remaining_s,
      float go_shutter_open_01,
      const RaceVisualStyleConfig& style,
      WorldlockRenderBatch& out_batch,
      float hdr_power_override = -1.0f);

  // Emits the complete world-space + screen-space Race Mode visual experience for `state` at `t_exp_mid_us`.
  static void emit_course_effects(
      const Sophus::SE3d& T_world_ego_cam,
      const KannalaBrandtIntrinsics& intrinsics,
      std::uint64_t t_exp_mid_us,
      const RaceCourseGameplayState& state,
      const RaceVisualStyleConfig& style,
      WorldlockRenderBatch& out_batch);
};

}  // namespace ar_fpv::visual_design
