#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <nlohmann/json.hpp>

#include "peer_trail_geometry_builder.hpp"
#include "virtual_entity_geometry.hpp"

namespace ar_fpv::visual_design {

// ============================================================================
// 1. Unified 4-Layer Render Batch for Worldlock Visual Effects
// ============================================================================
// Separates world-space structural geometry, depth-sorted premultiplied optical fields,
// intentional behind-wall occlusion-reveal geometry (`VK_COMPARE_OP_GREATER`), and
// post-distortion 2D screen-space peripheral/HUD symbology.
struct WorldlockRenderBatch {
  std::vector<ColoredVertexEnu> opaque_tris_enu;
  std::vector<DepthSortedPeerQuad> translucent_quads_enu;
  std::vector<DepthSortedPeerQuad> xray_quads_enu;
  std::vector<ScreenSpaceVertexUv> screen_hud_tris_uv;

  void clear() noexcept {
    opaque_tris_enu.clear();
    translucent_quads_enu.clear();
    xray_quads_enu.clear();
    screen_hud_tris_uv.clear();
  }

  void reserve_typical(std::size_t world_quads = 2048, std::size_t hud_verts = 1024) {
    opaque_tris_enu.reserve(world_quads * 2u);
    translucent_quads_enu.reserve(world_quads);
    xray_quads_enu.reserve(world_quads / 4u);
    screen_hud_tris_uv.reserve(hud_verts);
  }

  void finalize_sorted_layers(
      std::vector<ColoredVertexEnu>& out_translucent_tris_enu,
      std::vector<ColoredVertexEnu>& out_xray_tris_enu) {
    out_translucent_tris_enu.clear();
    out_xray_tris_enu.clear();
    finalize_depth_sorted_peer_quads(translucent_quads_enu, out_translucent_tris_enu);
    finalize_depth_sorted_peer_quads(xray_quads_enu, out_xray_tris_enu);
  }
};

// ============================================================================
// 2. Ambient Camera Exposure & Contrast Adaptation Profiles
// ============================================================================
enum class AmbientExposureProfile : std::uint8_t {
  kStandardOutdoor = 0,          // Balanced outdoor daylight / mixed sky & foliage
  kBrightDaylightGlare = 1,      // High-albedo overcast sky / concrete glare (stronger smoked backing)
  kTwilightHangar = 2,           // Low-light indoor hangar / dusk (gentler core, wider soft corona)
  kHighContrastCompetitive = 3,  // Crisp racing tournament preset (tighter corona, maximum edge contrast)
};

struct ExposureAdaptationScale {
  float chassis_alpha_scale = 1.0f;
  float core_alpha_scale = 1.0f;
  float corona_alpha_scale = 1.0f;
  float corona_width_scale = 1.0f;
  float core_whiteness_boost = 0.0f;
};

[[nodiscard]] ExposureAdaptationScale resolve_exposure_adaptation(
    AmbientExposureProfile profile) noexcept;
[[nodiscard]] std::string_view exposure_profile_to_string(AmbientExposureProfile profile) noexcept;
[[nodiscard]] AmbientExposureProfile exposure_profile_from_string(std::string_view name) noexcept;

// ============================================================================
// 3. Semantic Visual Tokens & Dual-Polarity Optical Materials
// ============================================================================
// Video-see-through AR cannot rely on additive glow alone (washes out against white sky)
// nor dark strokes alone (disappears against shadowed trees/asphalt).
// Every semantic token defines a Dual-Polarity Optical Material:
//   - `chassis_rgb`: Smoked obsidian dielectric structural backing that attenuates bright backgrounds
//   - `accent_rgb`:  Primary saturated chromatic identity hue
//   - `core_rgb`:    High-luminance ionized filament center (shifted toward hot white for contrast)
//   - `corona_rgb`:  Feathered outer atmospheric halo
enum class SemanticTokenId : std::uint8_t {
  // Race & Course Flow
  kRaceGateActive = 0,
  kRaceGateUpcoming = 1,
  kRaceGateDormant = 2,
  kRaceGateCleared = 3,
  kRacePersonalBest = 4,
  kWrongWayHazard = 5,

  // Peer & Team Identity
  kPeerFriendly = 6,
  kPeerRivalMagenta = 7,
  kPeerLeaderGold = 8,

  // Battle Mode Combat & Tactical States
  kBattleCandidate = 9,
  kBattleAcquiring = 10,
  kBattleLocked = 11,
  kBattleShield = 12,
  kBattleSonarXray = 13,
  kBattleDepleted = 14,

  // Pickups & Interactable Archetypes
  kPickupSpeedBoost = 15,
  kPickupShieldCell = 16,
  kPickupRepairIntegrity = 17,
  kPickupOrdnanceCharge = 18,
  kPickupSonarReveal = 19,
  kPickupObjectiveRelic = 20,

  // Environmental & Spatial UI
  kSpatialWaypoint = 21,
  kSpatialGeofenceBoundary = 22,
  kNeutralTelemetryHud = 23,
};

struct DualPolarityMaterial {
  Eigen::Vector3f core_rgb{0.92f, 1.00f, 0.99f};
  Eigen::Vector3f accent_rgb{0.08f, 0.95f, 0.88f};
  Eigen::Vector3f corona_rgb{0.05f, 0.78f, 0.85f};
  Eigen::Vector3f chassis_rgb{0.045f, 0.075f, 0.115f};

  float core_alpha = 0.95f;
  float accent_alpha = 0.88f;
  float corona_alpha = 0.42f;
  float chassis_alpha = 0.68f;

  // Constructs a harmonious dual-polarity material from any custom #RRGGBB pilot/team accent color.
  [[nodiscard]] static DualPolarityMaterial from_accent_rgb(
      const Eigen::Vector3f& rgb,
      float opacity_scale = 1.0f) noexcept;

  // Applies ambient camera exposure adaptation and an overall state opacity multiplier.
  [[nodiscard]] DualPolarityMaterial adapted(
      AmbientExposureProfile profile,
      float opacity_scale = 1.0f) const noexcept;

  [[nodiscard]] Eigen::Vector4f core_rgba(float alpha_mul = 1.0f) const noexcept {
    return {core_rgb.x(), core_rgb.y(), core_rgb.z(), std::clamp(core_alpha * alpha_mul, 0.0f, 1.0f)};
  }
  [[nodiscard]] Eigen::Vector4f accent_rgba(float alpha_mul = 1.0f) const noexcept {
    return {
        accent_rgb.x(), accent_rgb.y(), accent_rgb.z(),
        std::clamp(accent_alpha * alpha_mul, 0.0f, 1.0f)};
  }
  [[nodiscard]] Eigen::Vector4f corona_rgba(float alpha_mul = 1.0f) const noexcept {
    return {
        corona_rgb.x(), corona_rgb.y(), corona_rgb.z(),
        std::clamp(corona_alpha * alpha_mul, 0.0f, 1.0f)};
  }
  [[nodiscard]] Eigen::Vector4f chassis_rgba(float alpha_mul = 1.0f) const noexcept {
    return {
        chassis_rgb.x(), chassis_rgb.y(), chassis_rgb.z(),
        std::clamp(chassis_alpha * alpha_mul, 0.0f, 1.0f)};
  }
};

[[nodiscard]] DualPolarityMaterial lookup_semantic_material(
    SemanticTokenId token,
    AmbientExposureProfile profile = AmbientExposureProfile::kStandardOutdoor,
    float opacity_scale = 1.0f) noexcept;

[[nodiscard]] std::string_view semantic_token_name(SemanticTokenId token) noexcept;

// Blends smoothly between two DualPolarityMaterials along t in [0, 1] (for continuous state transitions).
[[nodiscard]] DualPolarityMaterial lerp_material(
    const DualPolarityMaterial& a,
    const DualPolarityMaterial& b,
    float t) noexcept;

// Computes ITU-R BT.709 relative luminance Y in [0, 1].
[[nodiscard]] inline float relative_luma_bt709(const Eigen::Vector3f& rgb) noexcept {
  return 0.2126f * rgb.x() + 0.7152f * rgb.y() + 0.0722f * rgb.z();
}

// ============================================================================
// 4. Deterministic Exposure-Locked Timing, Easing & Envelope Curves
// ============================================================================
// All curves are pure functions of normalized progress t or delta from `t_exp_mid_us`
// (never wall-clock render arrival time), preserving Worldlock's < 3 px exposure-lock contract.
namespace curves {

[[nodiscard]] inline float clamp01(float x) noexcept { return std::clamp(x, 0.0f, 1.0f); }

[[nodiscard]] inline float smoothstep(float e0, float e1, float x) noexcept {
  if (e1 <= e0 + 1e-6f) return (x >= e1) ? 1.0f : 0.0f;
  const float t = clamp01((x - e0) / (e1 - e0));
  return t * t * (3.0f - 2.0f * t);
}

// C^2-continuous zero-jerk quintic Perlin smootherstep: 6t^5 - 15t^4 + 10t^3
[[nodiscard]] inline float smootherstep(float e0, float e1, float x) noexcept {
  if (e1 <= e0 + 1e-6f) return (x >= e1) ? 1.0f : 0.0f;
  const float t = clamp01((x - e0) / (e1 - e0));
  return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
}

[[nodiscard]] inline float ease_out_cubic(float t) noexcept {
  const float u = 1.0f - clamp01(t);
  return 1.0f - u * u * u;
}

[[nodiscard]] inline float ease_in_out_cubic(float t) noexcept {
  const float u = clamp01(t);
  return (u < 0.5f) ? (4.0f * u * u * u) : (1.0f - std::pow(-2.0f * u + 2.0f, 3.0f) * 0.5f);
}

[[nodiscard]] inline float ease_out_expo(float t) noexcept {
  const float u = clamp01(t);
  return (u >= 0.999f) ? 1.0f : (1.0f - std::pow(2.0f, -10.0f * u));
}

// Crisp mechanical lock/snap curve with subtle 5% overshoot settling cleanly to 1.0
[[nodiscard]] inline float ease_out_snap(float t) noexcept {
  const float u = clamp01(t);
  constexpr float c1 = 1.15f;
  constexpr float c3 = c1 + 1.0f;
  const float m = u - 1.0f;
  return 1.0f + c3 * m * m * m + c1 * m * m;
}

// Quartic transverse vapor/glow bell profile g(s) = (1 - s^2)^2 for s in [-1, +1]
[[nodiscard]] inline float quartic_bell(float s) noexcept {
  const float u = std::clamp(s, -1.0f, 1.0f);
  const float q = 1.0f - u * u;
  return q * q;
}

// Fast attack + smooth exponential tail decay for event bursts (gate clears, hits, pickups).
// Peaks at 1.0 at `age_s == attack_s`, then decays with time constant `tau_decay_s`.
[[nodiscard]] inline float impulse_attack_decay(
    float age_s,
    float attack_s,
    float tau_decay_s) noexcept {
  if (age_s < 0.0f) return 0.0f;
  if (age_s < attack_s) {
    return ease_out_cubic(age_s / std::max(attack_s, 1e-4f));
  }
  return std::exp(-(age_s - attack_s) / std::max(tau_decay_s, 1e-4f));
}

// Near-camera safety fade: prevents close world-space effects from blinding the pilot's view
// when flying directly through a portal curtain, contrail wake, or beacon column.
[[nodiscard]] inline float near_camera_safety_fade(
    double dist_m,
    float clear_inner_m = 0.45f,
    float full_visible_m = 1.90f) noexcept {
  return smoothstep(clear_inner_m, full_visible_m, static_cast<float>(dist_m));
}

// Distance-adaptive world size maintaining readable angular subtense across [min_world_m, max_world_m].
[[nodiscard]] inline float angular_clamped_world_size(
    double range_m,
    float angular_size_rad,
    float min_world_m,
    float max_world_m) noexcept {
  const float raw = static_cast<float>(std::max(0.0, range_m)) * angular_size_rad;
  return std::clamp(raw, min_world_m, max_world_m);
}

// Continuous 3-band distance LOD weights (close / mid / far) summing to 1.0 with C^1 transitions.
struct DistanceLodWeights {
  float w_close = 0.0f;  // < ~8 m (minimalist close-proximity spatial cues)
  float w_mid = 0.0f;    // ~8..22 m (rich 3D spatial bracket & velocity telemetry)
  float w_far = 0.0f;    // > ~22 m (high-contrast constant-angular-size beacon)
};

[[nodiscard]] inline DistanceLodWeights eval_peer_distance_lod(
    double range_m,
    float close_to_mid_start_m = 5.5f,
    float close_to_mid_end_m = 9.5f,
    float mid_to_far_start_m = 18.0f,
    float mid_to_far_end_m = 26.0f) noexcept {
  const float r = static_cast<float>(range_m);
  const float not_close = smoothstep(close_to_mid_start_m, close_to_mid_end_m, r);
  const float is_far = smoothstep(mid_to_far_start_m, mid_to_far_end_m, r);
  DistanceLodWeights w{};
  w.w_close = 1.0f - not_close;
  w.w_far = not_close * is_far;
  w.w_mid = not_close * (1.0f - is_far);
  return w;
}

}  // namespace curves

}  // namespace ar_fpv::visual_design
