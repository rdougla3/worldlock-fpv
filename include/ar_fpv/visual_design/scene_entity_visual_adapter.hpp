#pragma once

#include <cstdint>
#include <span>

#include <sophus/se3.hpp>

#include "ar_fpv/visual_design/battle_visual_effects.hpp"
#include "ar_fpv/visual_design/design_tokens.hpp"
#include "ar_fpv/visual_design/peer_visual_effects.hpp"
#include "ar_fpv/visual_design/pickup_and_spatial_effects.hpp"
#include "ar_fpv/visual_design/race_visual_effects.hpp"
#include "peer_swarm_overlay_manager.hpp"
#include "virtual_entity_geometry.hpp"

namespace ar_fpv::visual_design {

// Bridges existing `VirtualSceneEntity` manifests (`arena_manifest.json`, `ArCompositorEngine`,
// `CompositorSessionPool`, and Groundstation SQLite scenarios) and `PeerSwarmOverlayManager`
// directly into the Worldlock Visual Design System without breaking legacy interfaces.
class SceneEntityVisualAdapter {
 public:
  // Emits polished Aero-Optical representations for a span of `VirtualSceneEntity` items
  // (mapping `shape_kind`, `def_id`, `category`, `EntityHighlightState`, and `EntityAnimationSpec`).
  static void emit_styled_scene_entities(
      const Sophus::SE3d& T_world_ego_cam,
      std::uint64_t t_exp_mid_us,
      std::span<const VirtualSceneEntity> entities,
      const RaceVisualStyleConfig& gate_style,
      WorldlockRenderBatch& out_batch);

  // Replaces the legacy prototype overlay effects on `manager` with the polished Worldlock
  // `PeerWakeTrailOverlayEffect`, `AdaptivePeerSpatialIndicatorEffect`, and optional
  // `BattleTacticalSeekerOverlayEffect`.
  static void install_worldlock_peer_effects(
      PeerSwarmOverlayManager& manager,
      const PeerVisualStyleConfig& peer_style = PeerVisualStyleConfig{},
      bool include_battle_seeker = true,
      const BattleVisualStyleConfig& battle_style = BattleVisualStyleConfig{});
};

}  // namespace ar_fpv::visual_design
