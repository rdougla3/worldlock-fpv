#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/visual_design/design_tokens.hpp"
#include "ar_fpv/visual_design/mesh_primitives.hpp"
#include "peer_trail_geometry_builder.hpp"

namespace ar_fpv::visual_design {

// ============================================================================
// 1. Simulated / Supplied Battle Mode Visual State (Decoupled from Combat Engine)
// ============================================================================
struct BattleEliminationBurst {
  Eigen::Vector3d origin_enu_m = Eigen::Vector3d::Zero();
  Eigen::Vector3f accent_rgb{1.0f, 0.24f, 0.36f};
  std::uint64_t t_eliminated_exp_us = 0;
};

struct BattleRespawnBeacon {
  Eigen::Vector3d pad_enu_m = Eigen::Vector3d::Zero();
  std::string callsign = "PILOT";
  Eigen::Vector3f accent_rgb{0.22f, 0.84f, 1.0f};
  float respawn_progress_01 = 0.0f;  // 0.0 = beacon drop, 1.0 = airframe fully reformed
};

enum class CaptureZoneOwner : std::uint8_t {
  kNeutral = 0,
  kFriendly = 1,
  kHostile = 2,
  kContested = 3,
};

struct BattleCaptureZoneNode {
  std::string label = "ZONE A";
  Eigen::Vector3d base_center_enu_m = Eigen::Vector3d::Zero();
  float radius_m = 4.5f;
  float cylinder_height_m = 2.6f;
  CaptureZoneOwner owner = CaptureZoneOwner::kNeutral;
  float capture_progress_01 = 0.0f;  // [0, 1] radial perimeter fill
};

struct ActiveStatusEffectBadge {
  std::string label = "AERO BOOST";
  SemanticTokenId token = SemanticTokenId::kPickupSpeedBoost;
  float remaining_s = 3.5f;
  float total_duration_s = 5.0f;
};

struct DirectionalDamageIndicator {
  Eigen::Vector3d source_enu_m = Eigen::Vector3d::Zero();
  std::uint64_t t_hit_exp_us = 0;
  bool absorbed_by_shield = true;  // True = cryo-cyan shield ripple; False = crimson hull arc
  float severity_01 = 0.75f;
};

struct BattleVisualGameplayState {
  // Ego tactical resources & vitals
  float shield_01 = 1.0f;
  float hull_01 = 1.0f;
  int ordnance_charges = 3;
  int ordnance_max_charges = 4;
  float ordnance_cooldown_s = 0.0f;
  float projectile_speed_mps = 55.0f;  // Drives 3D velocity lead-pip offset on full lock

  // Map-Reveal / Sonar X-Ray Power-up state (`VK_COMPARE_OP_GREATER` behind `.glb` obstacles)
  bool sonar_reveal_active = false;
  std::uint64_t t_sonar_activated_exp_us = 0;
  float sonar_duration_s = 5.0f;
  Eigen::Vector3d sonar_pulse_origin_enu_m = Eigen::Vector3d::Zero();

  // World combat events & objectives
  std::vector<BattleEliminationBurst> eliminations;
  std::vector<BattleRespawnBeacon> respawns;
  std::vector<BattleCaptureZoneNode> capture_zones;

  // Ego status effects & incoming hit feedback
  std::vector<ActiveStatusEffectBadge> active_statuses;
  std::vector<DirectionalDamageIndicator> recent_hits;
};

struct BattleVisualStyleConfig {
  AmbientExposureProfile exposure_profile = AmbientExposureProfile::kStandardOutdoor;
  bool show_lead_prediction_pip = true;
  bool show_screen_vitals_hud = true;
  bool show_sonar_world_wave = true;
};

// ============================================================================
// 2. Pluggable Multi-Stage Tactical Lock-On Seeker (`IPeerOverlayEffect`)
// ============================================================================
class BattleTacticalSeekerOverlayEffect final : public IPeerOverlayEffect {
 public:
  explicit BattleTacticalSeekerOverlayEffect(
      const BattleVisualStyleConfig& style = BattleVisualStyleConfig{},
      float projectile_speed_mps = 55.0f) noexcept
      : style_(style), projectile_speed_mps_(projectile_speed_mps) {}

  [[nodiscard]] std::string_view effect_id() const noexcept override {
    return "worldlock_battle_tactical_seeker";
  }

  void set_style(const BattleVisualStyleConfig& style) noexcept { style_ = style; }
  void set_projectile_speed_mps(float v) noexcept { projectile_speed_mps_ = v; }

  void emit_quads(
      const PeerOverlayFrameContext& ctx,
      std::span<const ResolvedPeerTargetView> peers,
      std::vector<DepthSortedPeerQuad>& out_quads) override;

 private:
  BattleVisualStyleConfig style_{};
  float projectile_speed_mps_ = 55.0f;
};

// ============================================================================
// 3. Full Battle Mode World, X-Ray & Screen-Space Effect Composer
// ============================================================================
class BattleVisualEffectSystem {
 public:
  // Emits intentional occlusion-bypass opponent silhouettes (`out_batch.xray_quads_enu`, rendered
  // strictly behind `.glb` static obstacles via `VK_COMPARE_OP_GREATER`) + optional 3D world sonar wave.
  static void emit_sonar_xray_reveal(
      const Sophus::SE3d& T_world_ego_cam,
      std::uint64_t t_exp_mid_us,
      std::span<const ResolvedPeerTargetView> peers,
      const BattleVisualGameplayState& state,
      const BattleVisualStyleConfig& style,
      WorldlockRenderBatch& out_batch);

  // Emits virtual elimination bursts, respawn beacon columns, team capture zones, and ego screen HUD.
  static void emit_battle_environment_and_hud(
      const Sophus::SE3d& T_world_ego_cam,
      const KannalaBrandtIntrinsics& intrinsics,
      std::uint64_t t_exp_mid_us,
      const BattleVisualGameplayState& state,
      const BattleVisualStyleConfig& style,
      WorldlockRenderBatch& out_batch);
};

}  // namespace ar_fpv::visual_design
