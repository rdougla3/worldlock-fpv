#include "ar_fpv/visual_design/scene_entity_visual_adapter.hpp"

#include <memory>
#include <string_view>

namespace ar_fpv::visual_design {
namespace {

PickupArchetype resolve_pickup_archetype(const VirtualSceneEntity& e) noexcept {
  if (e.shape_kind == "pickup_shield" || e.def_id.find("shield") != std::string::npos) {
    return PickupArchetype::kShieldCell;
  }
  if (e.shape_kind == "pickup_repair" || e.def_id.find("repair") != std::string::npos ||
      e.def_id.find("health") != std::string::npos) {
    return PickupArchetype::kRepairIntegrity;
  }
  if (e.shape_kind == "pickup_ordnance" || e.def_id.find("ordnance") != std::string::npos ||
      e.def_id.find("ammo") != std::string::npos || e.category == "enemy") {
    return PickupArchetype::kOrdnanceCharge;
  }
  if (e.shape_kind == "pickup_sonar" || e.def_id.find("sonar") != std::string::npos ||
      e.def_id.find("reveal") != std::string::npos) {
    return PickupArchetype::kSonarRevealOrb;
  }
  if (e.shape_kind == "objective_relic" || e.def_id.find("relic") != std::string::npos ||
      e.def_id.find("objective") != std::string::npos) {
    return PickupArchetype::kObjectiveRelic;
  }
  return PickupArchetype::kSpeedBoost;
}

}  // namespace

void SceneEntityVisualAdapter::emit_styled_scene_entities(
    const Sophus::SE3d& T_world_ego_cam,
    std::uint64_t t_exp_mid_us,
    std::span<const VirtualSceneEntity> entities,
    const RaceVisualStyleConfig& gate_style,
    WorldlockRenderBatch& out_batch) {
  const auto prof = gate_style.exposure_profile;
  for (const auto& e : entities) {
    if (e.category == "pickup" || e.category == "enemy" || e.shape_kind == "octahedron" ||
        e.shape_kind.rfind("pickup_", 0) == 0 || e.shape_kind == "objective_relic") {
      PickupVisualNode pn{};
      pn.instance_id = e.instance_id;
      pn.archetype = resolve_pickup_archetype(e);
      pn.state = PickupLifecycleState::kAvailable;
      pn.T_world_pickup_enu = e.T_world_entity_enu;
      pn.radius_scale = std::clamp(e.half_width_m / 0.95f, 0.45f, 2.2f);
      pn.grounded_pedestal = (e.T_world_entity_enu.translation().z() < 3.5);
      pn.ground_z_enu_m = 0.0f;
      PickupAndSpatialVisualSystem::emit_pickup_node(
          T_world_ego_cam, t_exp_mid_us, pn, prof, out_batch);
      continue;
    }

    // Gate / Portal entity
    RaceGateNode gn{};
    gn.sequence_index = e.sequence_index;
    gn.label = e.instance_id;
    gn.T_world_gate_enu = e.T_world_entity_enu;
    gn.half_width_m = e.half_width_m;
    gn.half_height_m = e.half_height_m;
    gn.is_start_finish = (e.shape_kind == "start_arch" || e.shape_kind == "start_finish_gantry");
    gn.is_dive_ring = (e.shape_kind == "dive_ring" || e.shape_kind == "dive_halo");
    gn.grounded = (e.animation.mode == EntityAnimationMode::kGroundedBreathe) ||
                  (e.T_world_entity_enu.translation().z() - e.half_height_m < 0.45);
    gn.animation = e.animation;

    GateVisualVariant var = gate_style.standard_gate_variant;
    if (e.shape_kind == "precision_aperture") {
      var = GateVisualVariant::kPrecisionAperture;
    } else if (gn.is_dive_ring) {
      var = GateVisualVariant::kDiveHalo;
    } else if (gn.is_start_finish) {
      var = GateVisualVariant::kStartFinishGantry;
    }

    DualPolarityMaterial mat{};
    float focus_01 = 0.55f;
    switch (e.highlight) {
      case EntityHighlightState::kNextTarget:
        mat = lookup_semantic_material(SemanticTokenId::kRaceGateActive, prof);
        focus_01 = 1.0f;
        break;
      case EntityHighlightState::kClearedPulse:
        mat = lookup_semantic_material(SemanticTokenId::kRaceGateCleared, prof);
        focus_01 = 1.0f;
        break;
      case EntityHighlightState::kUpcoming:
        mat = lookup_semantic_material(SemanticTokenId::kRaceGateUpcoming, prof);
        focus_01 = 0.35f;
        break;
      case EntityHighlightState::kNeutral:
      default:
        mat = DualPolarityMaterial::from_accent_rgb(e.emissive_rgba.head<3>(), e.emissive_rgba.w())
                  .adapted(prof);
        focus_01 = 0.70f;
        break;
    }

    RaceVisualEffectSystem::emit_single_gate(
        T_world_ego_cam, t_exp_mid_us, gn, var, mat, focus_01, 0.0f,
        false, 0.0f, 1.0f, gate_style, out_batch);
  }
}

void SceneEntityVisualAdapter::install_worldlock_peer_effects(
    PeerSwarmOverlayManager& manager,
    const PeerVisualStyleConfig& peer_style,
    bool include_battle_seeker,
    const BattleVisualStyleConfig& battle_style) {
  manager.clear_overlay_effects();
  manager.add_overlay_effect(std::make_unique<PeerWakeTrailOverlayEffect>(peer_style));
  manager.add_overlay_effect(std::make_unique<AdaptivePeerSpatialIndicatorEffect>(peer_style));
  if (include_battle_seeker) {
    manager.add_overlay_effect(std::make_unique<BattleTacticalSeekerOverlayEffect>(battle_style));
  }
}

}  // namespace ar_fpv::visual_design
