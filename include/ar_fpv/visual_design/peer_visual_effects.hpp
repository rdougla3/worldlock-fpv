#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/visual_design/design_tokens.hpp"
#include "ar_fpv/visual_design/mesh_primitives.hpp"
#include "peer_trail_geometry_builder.hpp"

namespace ar_fpv::visual_design {

// ============================================================================
// 1. Peer Visual Semantics (Decoupled from Visual Style & Variants)
// ============================================================================
enum class PeerRelation : std::uint8_t {
  kOpponent = 0,      // Rival racer / opposing combatant
  kFriendly = 1,      // Wingman / teammate (non-targetable, protective chevron symbology)
  kRaceLeader = 2,    // Current P1 pace leader (highlighted gold crown accent)
};

enum class PeerTrailVariant : std::uint8_t {
  kAeroContrail = 0,         // C^1 expanding turbulent condensation plume (natural aerospace default)
  kTwinWingtipVortex = 1,    // Dual roll-coupled wingtip condensation filaments merging downstream
  kAfterburnerPlasma = 2,    // High-energy Mach-diamond thruster wake (Boost / Battle Overdrive)
  kTelemetryGhostTape = 3,   // Precision flight-path ribbon with periodic cadence chevron ticks
};

enum class PeerInteractionEventKind : std::uint8_t {
  kNone = 0,
  kBoostSurge = 1,        // Golden sonic expansion ring at CoM
  kOvertakePass = 2,      // Crisp dual-chevron overtake flash
  kShieldActive = 3,      // Translucent Fresnel cryo-cyan protective bubble
  kHitImpact = 4,         // Directional shield/hull spark ripple
  kEmpDisrupted = 5,      // Violet-amber jittered status ring
};

struct PeerVisualMetadata {
  std::string callsign;
  PeerRelation relation = PeerRelation::kOpponent;
  int race_position = 0;  // 1..N when in Race Mode, 0 to omit rank prefix
  bool use_custom_accent = true;
  PeerTrailVariant trail_variant_override = PeerTrailVariant::kAeroContrail;
  bool has_trail_override = false;

  PeerInteractionEventKind active_event = PeerInteractionEventKind::kNone;
  std::uint64_t event_start_t_us = 0;
  Eigen::Vector3f event_direction_enu = Eigen::Vector3f::UnitX();
  bool incoming_threat_to_ego = false;  // Boosts off-screen urgency when peer is locking onto ego
};

struct PeerVisualStyleConfig {
  AmbientExposureProfile exposure_profile = AmbientExposureProfile::kStandardOutdoor;
  PeerTrailVariant default_trail_variant = PeerTrailVariant::kAeroContrail;

  // Distance LOD thresholds (m): Close (<8m) <-> Mid (8..22m) <-> Far (>22m)
  float close_clear_start_m = 4.6f;
  float close_to_mid_end_m = 9.5f;
  float mid_to_far_start_m = 18.5f;
  float mid_to_far_end_m = 26.5f;

  bool show_callsign_labels = true;
  bool show_range_readout = true;
  bool show_velocity_leader = true;
  bool show_offscreen_indicators = true;
  float offscreen_max_range_m = 65.0f;
};

[[nodiscard]] std::string_view peer_trail_variant_to_string(PeerTrailVariant v) noexcept;
[[nodiscard]] PeerTrailVariant peer_trail_variant_from_string(std::string_view s) noexcept;

// ============================================================================
// 2. Pluggable `IPeerOverlayEffect` Implementations (Drop-in for PeerSwarmOverlayManager)
// ============================================================================

// Multi-variant 3D peer wake/trail effect (`kAeroContrail`, `kTwinWingtipVortex`,
// `kAfterburnerPlasma`, `kTelemetryGhostTape`).
class PeerWakeTrailOverlayEffect final : public IPeerOverlayEffect {
 public:
  explicit PeerWakeTrailOverlayEffect(
      const PeerVisualStyleConfig& style = PeerVisualStyleConfig{}) noexcept
      : style_(style) {}

  [[nodiscard]] std::string_view effect_id() const noexcept override {
    return "worldlock_peer_wake_trail";
  }

  void set_style(const PeerVisualStyleConfig& style) noexcept { style_ = style; }
  [[nodiscard]] const PeerVisualStyleConfig& style() const noexcept { return style_; }

  void set_peer_metadata(
      const std::string& peer_id,
      const PeerVisualMetadata& meta) {
    metadata_[peer_id] = meta;
  }

  void emit_quads(
      const PeerOverlayFrameContext& ctx,
      std::span<const ResolvedPeerTargetView> peers,
      std::vector<DepthSortedPeerQuad>& out_quads) override;

 private:
  PeerVisualStyleConfig style_{};
  std::unordered_map<std::string, PeerVisualMetadata> metadata_;
};

// Distance-adaptive spatial peer indicator (`Far Beacon` -> `Mid Tactical Frame + Velocity Whisker`
// -> `Close Unobstructed Flank Pips`) + transient gameplay interaction pulses.
class AdaptivePeerSpatialIndicatorEffect final : public IPeerOverlayEffect {
 public:
  explicit AdaptivePeerSpatialIndicatorEffect(
      const PeerVisualStyleConfig& style = PeerVisualStyleConfig{}) noexcept
      : style_(style) {}

  [[nodiscard]] std::string_view effect_id() const noexcept override {
    return "worldlock_adaptive_peer_indicator";
  }

  void set_style(const PeerVisualStyleConfig& style) noexcept { style_ = style; }
  [[nodiscard]] const PeerVisualStyleConfig& style() const noexcept { return style_; }

  void set_peer_metadata(
      const std::string& peer_id,
      const PeerVisualMetadata& meta) {
    metadata_[peer_id] = meta;
  }

  void emit_quads(
      const PeerOverlayFrameContext& ctx,
      std::span<const ResolvedPeerTargetView> peers,
      std::vector<DepthSortedPeerQuad>& out_quads) override;

 private:
  PeerVisualStyleConfig style_{};
  std::unordered_map<std::string, PeerVisualMetadata> metadata_;
};

// Emits post-distortion 2D peripheral screen-space off-screen peer indicators for any peer outside
// the active fisheye viewport (differentiating friendly vs. opponent, closure distance, rear-hemisphere
// chase `>>` vs. flank `>`, and incoming threat lock warning).
void emit_offscreen_peer_indicators_uv(
    const Sophus::SE3d& T_world_ego_cam,
    const KannalaBrandtIntrinsics& intrinsics,
    std::uint64_t t_exp_mid_us,
    std::span<const ResolvedPeerTargetView> peers,
    const std::unordered_map<std::string, PeerVisualMetadata>& metadata,
    const PeerVisualStyleConfig& style,
    std::vector<ScreenSpaceVertexUv>& out_hud_tris_uv);

}  // namespace ar_fpv::visual_design
