#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>

namespace ar_fpv {

struct ColoredVertexEnu {
  Eigen::Vector3f pos_enu_m = Eigen::Vector3f::Zero();
  Eigen::Vector4f rgba{1.0f, 1.0f, 1.0f, 1.0f};
};

// Post-distortion 2D screen-space overlay vertex in normalized display UV [0, 1] x [0, 1]
// ((0,0) = top-left, (1,1) = bottom-right), composited after the Kannala-Brandt ray-LUT pass.
struct ScreenSpaceVertexUv {
  Eigen::Vector2f uv_norm = Eigen::Vector2f::Zero();
  Eigen::Vector4f rgba{1.0f, 1.0f, 1.0f, 1.0f};
};

// Exposure-locked perceptual slip-masking animation modes.
// Always evaluated deterministically at FramePoseHeader::t_exp_mid_us (never host render wall-clock).
enum class EntityAnimationMode : std::uint8_t {
  kStatic = 0,                 // Zero motion (legacy static gates & pixel-slip CI baseline)
  kFloatingBobAndBreathe = 1,  // Mid-air harmonic float + phase-offset aperture & corner breathing
  kGroundedBreathe = 2,        // Ground-safe upward-only float + base-pinned aperture breathing
  kSpinAndBob = 3,             // Continuous local-up spin + bob + pulse (v2 pickups / objectives)
};

enum class EntityHighlightState : std::uint8_t {
  kNeutral = 0,       // Authored emissive color
  kNextTarget = 1,    // Active race target gate (boosted high-contrast cyan/green + bright chevrons)
  kUpcoming = 2,      // Future checkpoint (dimmed secondary opacity so target stands out)
  kClearedPulse = 3,  // Brief confirmation flash immediately after portal traversal
};

struct EntityAnimationSpec {
  EntityAnimationMode mode = EntityAnimationMode::kStatic;
  double bob_amp_m = 0.045;           // Vertical float amplitude (m)
  double bob_freq_hz = 0.45;          // Vertical float frequency (Hz)
  double scale_amp_ratio = 0.025;     // Aperture expansion/contraction ratio (e.g. 0.025 = +-2.5%)
  double scale_freq_hz = 0.60;        // Aperture breathing frequency (Hz)
  double corner_pulse_m = 0.035;      // Articulated outer corner bracket radial travel (m)
  double emissive_pulse_ratio = 0.08; // Subtle luminance breathing (+-8%)
  double spin_deg_s = 40.0;           // Local-Z spin rate for kSpinAndBob (deg/s)
  double phase_offset_rad = 0.0;      // Per-entity phase offset (golden-angle staggered by default)

  [[nodiscard]] static EntityAnimationSpec static_none() noexcept;
  [[nodiscard]] static EntityAnimationSpec floating_default(int sequence_idx = 0) noexcept;
  [[nodiscard]] static EntityAnimationSpec grounded_default(int sequence_idx = 0) noexcept;
  [[nodiscard]] static EntityAnimationSpec spin_pickup_default(int sequence_idx = 0) noexcept;

  [[nodiscard]] nlohmann::json to_json() const;
  [[nodiscard]] static EntityAnimationSpec from_json(
      const nlohmann::json& j,
      int fallback_seq_idx = 0);
};

// Canonical 6-DoF scene entity in local ENU meters:
// Local entity frame convention:
//   +X_entity : Forward portal traversal normal (matches legacy YZ-plane gate when identity)
//   +Y_entity : Left across portal width [-half_width_m, +half_width_m]
//   +Z_entity : Up along portal height [-half_height_m, +half_height_m]
struct VirtualSceneEntity {
  std::string instance_id;
  int sequence_index = 0;
  std::string def_id = "gate.standard_2p5m";
  std::string category = "gate";      // "gate" | "pickup" | "enemy" | "hazard" | "prop"
  std::string shape_kind = "rect_gate";  // "rect_gate" | "dive_ring" | "start_arch" | "octahedron"
  Sophus::SE3d T_world_entity_enu{};
  float half_width_m = 1.65f;
  float half_height_m = 1.55f;
  float bar_thickness_m = 0.32f;
  float depth_thickness_m = 0.22f;
  Eigen::Vector4f emissive_rgba{0.08f, 0.96f, 0.88f, 1.0f};
  EntityAnimationSpec animation{};
  EntityHighlightState highlight = EntityHighlightState::kNeutral;
};

struct EvaluatedEntityAnimation {
  Sophus::SE3d T_world_visual_enu{};
  double world_z_offset_m = 0.0;
  double local_spin_rad = 0.0;
  float scale_y = 1.0f;
  float scale_z = 1.0f;
  float grounded_base_shift_z_m = 0.0f;  // Keeps bottom bar >= canonical base Z in kGroundedBreathe
  float corner_expand_m = 0.0f;
  float emissive_gain = 1.0f;
};

class VirtualEntityGeometryBuilder {
 public:
  [[nodiscard]] static std::string animation_mode_to_string(EntityAnimationMode mode);
  [[nodiscard]] static EntityAnimationMode animation_mode_from_string(const std::string& s) noexcept;

  // Stateless analytical evaluation at camera exposure midpoint t_exp_mid_us.
  [[nodiscard]] static EvaluatedEntityAnimation evaluate_animation(
      const VirtualSceneEntity& entity,
      std::uint64_t t_exp_mid_us) noexcept;

  // Appends 3D volumetric entity triangles + articulated breathing corner brackets & entry chevrons.
  static void append_entity_triangles(
      const VirtualSceneEntity& entity,
      std::uint64_t t_exp_mid_us,
      std::vector<ColoredVertexEnu>& out_tris);

  static void build_scene_triangles(
      const std::vector<VirtualSceneEntity>& entities,
      std::uint64_t t_exp_mid_us,
      std::vector<ColoredVertexEnu>& out_tris);

  // Loads entities from arena_manifest.json (supports both new `scenario_entities` SE(3)+animation
  // array and legacy `virtual_race_gates` array with static default).
  [[nodiscard]] static std::vector<VirtualSceneEntity> load_entities_from_manifest_json(
      const nlohmann::json& manifest_json);
};

}  // namespace ar_fpv
