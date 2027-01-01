#include "ar_fpv/visual_design/asset_catalog.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numbers>

namespace ar_fpv::visual_design {
namespace {

Eigen::Vector3f json_to_rgb(const nlohmann::json& j, const Eigen::Vector3f& fallback) noexcept {
  if (j.is_array() && j.size() >= 3u && j[0].is_number() && j[1].is_number() && j[2].is_number()) {
    return {
        std::clamp(j[0].get<float>(), 0.0f, 1.0f),
        std::clamp(j[1].get<float>(), 0.0f, 1.0f),
        std::clamp(j[2].get<float>(), 0.0f, 1.0f)};
  }
  return fallback;
}

void append_collider_wireframe_lines(
    const EvaluatedColliderSpec& col,
    std::vector<Eigen::Vector3f>& out_lines) {
  auto push_seg = [&](const Eigen::Vector3f& a, const Eigen::Vector3f& b) {
    out_lines.push_back(a);
    out_lines.push_back(b);
  };

  switch (col.kind) {
    case ColliderShapeKind::kOrientedPortalRect: {
      const float hw = col.half_width_m;
      const float hh = col.half_height_m;
      const Eigen::Vector3f bl(0.0f, -hw, -hh);
      const Eigen::Vector3f br(0.0f, +hw, -hh);
      const Eigen::Vector3f tr(0.0f, +hw, +hh);
      const Eigen::Vector3f tl(0.0f, -hw, +hh);
      push_seg(bl, br);
      push_seg(br, tr);
      push_seg(tr, tl);
      push_seg(tl, bl);
      // Forward traversal normal arrow (+X_portal)
      push_seg(Eigen::Vector3f(-0.45f, 0.0f, 0.0f), Eigen::Vector3f(+0.85f, 0.0f, 0.0f));
      push_seg(Eigen::Vector3f(+0.85f, 0.0f, 0.0f), Eigen::Vector3f(+0.58f, +0.20f, 0.0f));
      push_seg(Eigen::Vector3f(+0.85f, 0.0f, 0.0f), Eigen::Vector3f(+0.58f, -0.20f, 0.0f));
      break;
    }
    case ColliderShapeKind::kOrientedPortalEllipse: {
      constexpr int kSeg = 32;
      for (int i = 0; i < kSeg; ++i) {
        const float a0 = 2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i) / kSeg);
        const float a1 =
            2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i + 1) / kSeg);
        push_seg(
            Eigen::Vector3f(0.0f, col.half_width_m * std::cos(a0), col.half_height_m * std::sin(a0)),
            Eigen::Vector3f(0.0f, col.half_width_m * std::cos(a1), col.half_height_m * std::sin(a1)));
      }
      push_seg(Eigen::Vector3f(-0.45f, 0.0f, 0.0f), Eigen::Vector3f(+0.85f, 0.0f, 0.0f));
      push_seg(Eigen::Vector3f(+0.85f, 0.0f, 0.0f), Eigen::Vector3f(+0.58f, +0.20f, 0.0f));
      push_seg(Eigen::Vector3f(+0.85f, 0.0f, 0.0f), Eigen::Vector3f(+0.58f, -0.20f, 0.0f));
      break;
    }
    case ColliderShapeKind::kSphere: {
      constexpr int kSeg = 24;
      const float r = col.radius_m;
      for (int i = 0; i < kSeg; ++i) {
        const float a0 = 2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i) / kSeg);
        const float a1 =
            2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i + 1) / kSeg);
        push_seg(Eigen::Vector3f(r * std::cos(a0), r * std::sin(a0), 0.0f),
                 Eigen::Vector3f(r * std::cos(a1), r * std::sin(a1), 0.0f));
        push_seg(Eigen::Vector3f(r * std::cos(a0), 0.0f, r * std::sin(a0)),
                 Eigen::Vector3f(r * std::cos(a1), 0.0f, r * std::sin(a1)));
        push_seg(Eigen::Vector3f(0.0f, r * std::cos(a0), r * std::sin(a0)),
                 Eigen::Vector3f(0.0f, r * std::cos(a1), r * std::sin(a1)));
      }
      break;
    }
    case ColliderShapeKind::kVerticalCylinder: {
      constexpr int kSeg = 28;
      const float r = col.radius_m;
      const float h = col.height_m;
      for (int i = 0; i < kSeg; ++i) {
        const float a0 = 2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i) / kSeg);
        const float a1 =
            2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i + 1) / kSeg);
        const Eigen::Vector3f b0(r * std::cos(a0), r * std::sin(a0), 0.0f);
        const Eigen::Vector3f b1(r * std::cos(a1), r * std::sin(a1), 0.0f);
        push_seg(b0, b1);
        push_seg(b0 + Eigen::Vector3f(0.0f, 0.0f, h), b1 + Eigen::Vector3f(0.0f, 0.0f, h));
        if ((i % 7) == 0) {
          push_seg(b0, b0 + Eigen::Vector3f(0.0f, 0.0f, h));
        }
      }
      break;
    }
    case ColliderShapeKind::kNone:
    default:
      break;
  }
}

GateVisualVariant shape_to_gate_variant(std::string_view shape_kind) noexcept {
  if (shape_kind == "dive_ring" || shape_kind == "dive_halo") {
    return GateVisualVariant::kDiveHalo;
  }
  if (shape_kind == "start_arch" || shape_kind == "start_finish_gantry") {
    return GateVisualVariant::kStartFinishGantry;
  }
  if (shape_kind == "rect_gate" || shape_kind == "aero_pylon") {
    return GateVisualVariant::kAeroPylon;
  }
  return GateVisualVariant::kPrecisionAperture;
}

PickupArchetype shape_to_pickup_archetype(std::string_view shape_kind) noexcept {
  if (shape_kind == "pickup_shield") return PickupArchetype::kShieldCell;
  if (shape_kind == "pickup_repair") return PickupArchetype::kRepairIntegrity;
  if (shape_kind == "pickup_ordnance" || shape_kind == "octahedron") {
    return PickupArchetype::kOrdnanceCharge;
  }
  if (shape_kind == "pickup_sonar") return PickupArchetype::kSonarRevealOrb;
  if (shape_kind == "objective_relic") return PickupArchetype::kObjectiveRelic;
  return PickupArchetype::kSpeedBoost;
}

}  // namespace

std::vector<std::string> capability_flags_to_names(std::uint32_t flags) {
  std::vector<std::string> out;
  if (flags & AssetCapabilityFlags::kPortalTraverse) out.emplace_back("portal_traverse");
  if (flags & AssetCapabilityFlags::kProximityTrigger) out.emplace_back("proximity_trigger");
  if (flags & AssetCapabilityFlags::kVolumeZone) out.emplace_back("volume_zone");
  if (flags & AssetCapabilityFlags::kSpawnAnchor) out.emplace_back("spawn_anchor");
  if (flags & AssetCapabilityFlags::kVisualLandmark) out.emplace_back("visual_landmark");
  return out;
}

std::uint32_t capability_flags_from_names(const nlohmann::json& arr) noexcept {
  std::uint32_t f = AssetCapabilityFlags::kNone;
  if (!arr.is_array()) return f;
  for (const auto& item : arr) {
    if (!item.is_string()) continue;
    const auto s = item.get<std::string>();
    if (s == "portal_traverse") f |= AssetCapabilityFlags::kPortalTraverse;
    else if (s == "proximity_trigger") f |= AssetCapabilityFlags::kProximityTrigger;
    else if (s == "volume_zone") f |= AssetCapabilityFlags::kVolumeZone;
    else if (s == "spawn_anchor") f |= AssetCapabilityFlags::kSpawnAnchor;
    else if (s == "visual_landmark") f |= AssetCapabilityFlags::kVisualLandmark;
  }
  return f;
}

nlohmann::json AssetParamField::to_json() const {
  return {
      {"key", key},
      {"label", label},
      {"kind", kind},
      {"default_value", default_val},
      {"min", min_val},
      {"max", max_val},
      {"step", step},
      {"unit", unit},
  };
}

nlohmann::json EvaluatedColliderSpec::to_json() const {
  std::string type_str = "none";
  switch (kind) {
    case ColliderShapeKind::kOrientedPortalRect:
      type_str = "oriented_portal";
      break;
    case ColliderShapeKind::kOrientedPortalEllipse:
      type_str = "oriented_portal_ellipse";
      break;
    case ColliderShapeKind::kSphere:
      type_str = "sphere";
      break;
    case ColliderShapeKind::kVerticalCylinder:
      type_str = "vertical_cylinder";
      break;
    case ColliderShapeKind::kNone:
    default:
      break;
  }
  return {
      {"type", type_str},
      {"half_width_m", half_width_m},
      {"half_height_m", half_height_m},
      {"radius_m", radius_m},
      {"height_m", height_m},
      {"clearance_margin_m", clearance_margin_m},
  };
}

nlohmann::json AssetBlueprint::to_entity_definition_dto_json() const {
  const float hw = default_params_json.value("half_width_m", 1.65f);
  const float hh = default_params_json.value("half_height_m", 1.55f);
  const float bt = default_params_json.value("bar_thickness_m", 0.16f);
  const Eigen::Vector3f rgb =
      json_to_rgb(default_params_json.value("neon_hue_rgb", nlohmann::json::array()),
                  Eigen::Vector3f(0.05f, 0.88f, 1.00f));

  nlohmann::json schema_arr = nlohmann::json::array();
  for (const auto& f : param_schema) {
    schema_arr.push_back(f.to_json());
  }

  return {
      {"def_id", def_id},
      {"category", category},
      {"display_name", display_name},
      {"description", description},
      {"capabilities", capability_flags_to_names(capability_flags)},
      {"param_schema", std::move(schema_arr)},
      {"default_params", default_params_json},
      {"mesh_source",
       {
           {"shape_kind", shape_kind},
           {"half_width_m", hw},
           {"half_height_m", hh},
           {"bar_thickness_m", bt},
           {"rgba", {rgb.x(), rgb.y(), rgb.z(), 1.0f}},
       }},
      {"collider", AssetCatalog::evaluate_collider(*this).to_json()},
      {"default_animation", default_animation.to_json()},
      {"behaviors_schema", behaviors_schema_json},
      {"v1_enabled", v1_enabled},
  };
}

nlohmann::json PrefabTemplate::to_json() const {
  nlohmann::json arr = nlohmann::json::array();
  for (const auto& n : nodes) {
    arr.push_back({
        {"local_id", n.local_id},
        {"parent_local_id", n.parent_local_id},
        {"def_id", n.def_id},
        {"label", n.label},
        {"local_pos_enu_m", n.local_pos_enu_m},
        {"local_quat_xyzw", n.local_quat_xyzw},
        {"placement_mode", n.placement_mode},
        {"param_overrides", n.param_overrides},
    });
  }
  return {
      {"prefab_id", prefab_id},
      {"display_name", display_name},
      {"category", category},
      {"description", description},
      {"nodes", std::move(arr)},
  };
}

const std::vector<AssetBlueprint>& AssetCatalog::builtin_blueprints() {
  static const std::vector<AssetBlueprint> kCatalog = []() {
    const std::vector<AssetParamField> portal_rect_schema = {
        {"half_width_m", "Half Width", "float", 1.65, 0.75, 5.00, 0.05, "m"},
        {"half_height_m", "Half Height", "float", 1.55, 0.75, 4.50, 0.05, "m"},
        {"neon_hue_rgb", "Emitter Hue", "rgb", {0.05, 0.88, 1.00}, 0.0, 1.0, 0.01, ""},
    };
    const std::vector<AssetParamField> portal_ring_schema = {
        {"half_width_m", "Ring Radius Y", "float", 1.80, 0.80, 5.00, 0.05, "m"},
        {"half_height_m", "Ring Radius Z", "float", 1.80, 0.80, 5.00, 0.05, "m"},
        {"neon_hue_rgb", "Emitter Hue", "rgb", {0.05, 0.88, 1.00}, 0.0, 1.0, 0.01, ""},
    };
    const std::vector<AssetParamField> pickup_schema = {
        {"radius_m", "Trigger Radius", "float", 1.25, 0.50, 4.00, 0.05, "m"},
        {"cooldown_s", "Respawn Cooldown", "float", 10.0, 1.0, 60.0, 0.5, "s"},
    };
    const std::vector<AssetParamField> zone_schema = {
        {"radius_m", "Zone Radius", "float", 3.50, 1.00, 18.00, 0.25, "m"},
        {"height_m", "Zone Wall Height", "float", 4.00, 1.00, 15.00, 0.25, "m"},
        {"neon_hue_rgb", "Zone Hue", "rgb", {0.14, 0.84, 1.00}, 0.0, 1.0, 0.01, ""},
    };

    return std::vector<AssetBlueprint>{
        // ---- PORTALS (kPortalTraverse) ----
        {
            "gate.precision_aperture",
            "gate",
            "Precision Aperture Gate (Anodized Neon)",
            "Minimal-footprint 45-deg mitered dark anodized corner cowls with recessed HDR neon channels and ground spill.",
            "precision_aperture",
            AssetCapabilityFlags::kPortalTraverse,
            {{"half_width_m", 1.65}, {"half_height_m", 1.55}, {"bar_thickness_m", 0.14}, {"neon_hue_rgb", {0.05, 0.88, 1.00}}},
            portal_rect_schema,
            EntityAnimationSpec::grounded_default(0),
            {{"trigger", "on_portal_traverse"}, {"effect", "race_checkpoint"}},
            true,
        },
        {
            "gate.standard_2p5m",
            "gate",
            "Aero Pylon Tunnel Gate (3.3 x 3.1 m)",
            "Full-perimeter 38 cm deep matte-black anodized tunnel collar with recessed front and inner-bore HDR neon strips.",
            "rect_gate",
            AssetCapabilityFlags::kPortalTraverse,
            {{"half_width_m", 1.65}, {"half_height_m", 1.55}, {"bar_thickness_m", 0.27}, {"neon_hue_rgb", {0.05, 0.88, 1.00}}},
            portal_rect_schema,
            EntityAnimationSpec::grounded_default(0),
            {{"trigger", "on_portal_traverse"}, {"effect", "race_checkpoint"}},
            true,
        },
        {
            "gate.elevated_dive_ring",
            "gate",
            "3D Turbine Dive Halo (3.6 m Ring)",
            "32-segment watertight dark anodized circular turbine shroud with dual concentric HDR neon rings for 3D pitch/yaw cues.",
            "dive_ring",
            AssetCapabilityFlags::kPortalTraverse,
            {{"half_width_m", 1.80}, {"half_height_m", 1.80}, {"bar_thickness_m", 0.26}, {"neon_hue_rgb", {0.05, 0.88, 1.00}}},
            portal_ring_schema,
            EntityAnimationSpec::floating_default(0),
            {{"trigger", "on_portal_traverse"}, {"effect", "race_checkpoint"}},
            true,
        },
        {
            "gate.start_finish_arch",
            "gate",
            "Start / Finish Gantry Archway (3.8 x 3.2 m)",
            "Open-bottom grand anodized arch with overhead 5-pod HDR F1 countdown array and parting laser start shutter.",
            "start_arch",
            AssetCapabilityFlags::kPortalTraverse,
            {{"half_width_m", 1.90}, {"half_height_m", 1.60}, {"bar_thickness_m", 0.31}, {"neon_hue_rgb", {0.05, 0.88, 1.00}}},
            portal_rect_schema,
            EntityAnimationSpec::grounded_default(0),
            {{"trigger", "on_portal_traverse"}, {"effect", "start_finish_lap"}},
            true,
        },

        // ---- PICKUPS & INTERACTABLES (kProximityTrigger) ----
        {
            "pickup.boost_cell",
            "pickup",
            "Aero Speed Boost Venturi",
            "3D cruciform sonic arrowheads inside dual Venturi rings granting temporary thrust boost.",
            "pickup_boost",
            AssetCapabilityFlags::kProximityTrigger,
            {{"half_width_m", 0.85}, {"half_height_m", 1.05}, {"radius_m", 1.25}, {"cooldown_s", 8.0}, {"neon_hue_rgb", {1.00, 0.72, 0.11}}},
            pickup_schema,
            EntityAnimationSpec::spin_pickup_default(0),
            {{"trigger", "on_proximity_enter"}, {"effect", "grant_boost_fuel"}, {"cooldown_s", 8.0}},
            true,
        },
        {
            "pickup.shield_cell",
            "pickup",
            "Cryo Aegis Shield Cell",
            "Fresnel energy sphere inside counter-rotating gimbals restoring virtual shield capacity.",
            "pickup_shield",
            AssetCapabilityFlags::kProximityTrigger,
            {{"half_width_m", 0.85}, {"half_height_m", 0.95}, {"radius_m", 1.25}, {"cooldown_s", 12.0}, {"neon_hue_rgb", {0.13, 0.83, 0.94}}},
            pickup_schema,
            EntityAnimationSpec::spin_pickup_default(0),
            {{"trigger", "on_proximity_enter"}, {"effect", "grant_aegis_shield"}, {"cooldown_s", 12.0}},
            true,
        },
        {
            "pickup.repair_integrity",
            "pickup",
            "Hull Integrity Med-Prism",
            "Symmetric 3D chamfered emerald med-cross restoring virtual hull integrity.",
            "pickup_repair",
            AssetCapabilityFlags::kProximityTrigger,
            {{"half_width_m", 0.85}, {"half_height_m", 0.95}, {"radius_m", 1.25}, {"cooldown_s", 15.0}, {"neon_hue_rgb", {0.13, 0.92, 0.50}}},
            pickup_schema,
            EntityAnimationSpec::spin_pickup_default(0),
            {{"trigger", "on_proximity_enter"}, {"effect", "restore_hull_integrity"}, {"cooldown_s", 15.0}},
            true,
        },
        {
            "pickup.ordnance_charge",
            "pickup",
            "Seeker Ordnance Spire",
            "Spinning 4-fin tactical warhead spire replenishing virtual lock-on seeker ammo.",
            "pickup_ordnance",
            AssetCapabilityFlags::kProximityTrigger,
            {{"half_width_m", 0.85}, {"half_height_m", 1.05}, {"radius_m", 1.25}, {"cooldown_s", 10.0}, {"neon_hue_rgb", {1.00, 0.32, 0.18}}},
            pickup_schema,
            EntityAnimationSpec::spin_pickup_default(0),
            {{"trigger", "on_proximity_enter"}, {"effect", "grant_ordnance_charge"}, {"cooldown_s", 10.0}},
            true,
        },
        {
            "pickup.sonar_reveal",
            "pickup",
            "Sonar Map-Reveal Scanner Orb",
            "Ultraviolet scanner core with expanding radar ping rings enabling temporary behind-wall X-Ray silhouettes.",
            "pickup_sonar",
            AssetCapabilityFlags::kProximityTrigger,
            {{"half_width_m", 0.85}, {"half_height_m", 0.95}, {"radius_m", 1.25}, {"cooldown_s", 20.0}, {"neon_hue_rgb", {0.70, 0.40, 1.00}}},
            pickup_schema,
            EntityAnimationSpec::spin_pickup_default(0),
            {{"trigger", "on_proximity_enter"}, {"effect", "activate_sonar_xray"}, {"cooldown_s", 20.0}},
            true,
        },
        {
            "pickup.objective_relic",
            "pickup",
            "Objective Relic Monolith",
            "High-value crowned golden monolith with vertical sky beacon for team capture/retrieval modes.",
            "objective_relic",
            AssetCapabilityFlags::kProximityTrigger | AssetCapabilityFlags::kVisualLandmark,
            {{"half_width_m", 0.95}, {"half_height_m", 1.25}, {"radius_m", 1.50}, {"cooldown_s", 25.0}, {"neon_hue_rgb", {1.00, 0.90, 0.56}}},
            pickup_schema,
            EntityAnimationSpec::spin_pickup_default(0),
            {{"trigger", "on_proximity_enter"}, {"effect", "capture_objective_relic"}},
            true,
        },

        // ---- ZONES, SPAWNS & SPATIAL LANDMARKS ----
        {
            "zone.capture_ring",
            "zone",
            "Territory Capture Zone Cylinder",
            "24-segment tactical territory boundary with 360-deg capture progress arc and vertical light wall.",
            "capture_zone",
            AssetCapabilityFlags::kVolumeZone,
            {{"half_width_m", 3.50}, {"half_height_m", 2.00}, {"radius_m", 3.50}, {"height_m", 4.00}, {"neon_hue_rgb", {0.14, 0.84, 1.00}}},
            zone_schema,
            EntityAnimationSpec::static_none(),
            {{"trigger", "on_volume_hold"}, {"effect", "score_territory_control"}},
            true,
        },
        {
            "anchor.spawn_pad",
            "anchor",
            "Pilot Launch / Respawn Grid Slot",
            "Oriented 6-DoF staging pad and helical respawn anchor with forward heading chevron.",
            "spawn_pad",
            AssetCapabilityFlags::kSpawnAnchor,
            {{"half_width_m", 0.90}, {"half_height_m", 0.40}, {"radius_m", 0.95}, {"neon_hue_rgb", {0.14, 0.95, 0.52}}},
            {{"radius_m", "Pad Radius", "float", 0.95, 0.45, 2.50, 0.05, "m"},
             {"neon_hue_rgb", "Pad Hue", "rgb", {0.14, 0.95, 0.52}, 0.0, 1.0, 0.01, ""}},
            EntityAnimationSpec::static_none(),
            {{"role", "spawn_anchor"}},
            true,
        },
        {
            "prop.waypoint_beacon",
            "prop",
            "Spatial Waypoint Light Pillar",
            "World-anchored navigation ring and vertical atmospheric light column.",
            "waypoint_beacon",
            AssetCapabilityFlags::kVisualLandmark | AssetCapabilityFlags::kVolumeZone,
            {{"half_width_m", 1.35}, {"half_height_m", 4.00}, {"radius_m", 1.50}, {"height_m", 10.00}, {"neon_hue_rgb", {0.18, 0.84, 0.76}}},
            zone_schema,
            EntityAnimationSpec::static_none(),
            {{"role", "spatial_waypoint"}},
            true,
        },
        {
            "enemy.turret_sentinel",
            "enemy",
            "Autonomous Hazard Sentinel",
            "Floating tactical hazard emitter for PvE practice and evasion drills.",
            "octahedron",
            AssetCapabilityFlags::kProximityTrigger | AssetCapabilityFlags::kVisualLandmark,
            {{"half_width_m", 1.10}, {"half_height_m", 1.40}, {"radius_m", 1.60}, {"cooldown_s", 10.0}, {"neon_hue_rgb", {1.00, 0.18, 0.30}}},
            pickup_schema,
            EntityAnimationSpec::floating_default(0),
            {{"trigger", "on_line_of_sight"}, {"effect", "hazard_lock_on"}, {"range_m", 18.0}},
            false,
        },
    };
  }();
  return kCatalog;
}

std::optional<AssetBlueprint> AssetCatalog::find_blueprint(std::string_view def_id) {
  for (const auto& bp : builtin_blueprints()) {
    if (bp.def_id == def_id) return bp;
  }
  return std::nullopt;
}

const std::vector<PrefabTemplate>& AssetCatalog::builtin_prefabs() {
  static const std::vector<PrefabTemplate> kPrefabs = {
      {
          "prefab.race_start_complex",
          "Start Gantry + 4-Pilot Launch Grid",
          "race",
          "Start/Finish F1 Gantry Archway paired with 4 staggered pilot launch slots 3.0 m behind the line.",
          {
              {"gantry", "", "gate.start_finish_arch", "Start / Finish Gantry", {0.0, 0.0, 1.65}, {0, 0, 0, 1}, "ground_snap", {}},
              {"slot_1", "", "anchor.spawn_pad", "Launch Slot 1", {-3.0, -1.8, 0.05}, {0, 0, 0, 1}, "ground_snap", {}},
              {"slot_2", "", "anchor.spawn_pad", "Launch Slot 2", {-3.0, -0.6, 0.05}, {0, 0, 0, 1}, "ground_snap", {}},
              {"slot_3", "", "anchor.spawn_pad", "Launch Slot 3", {-3.0, +0.6, 0.05}, {0, 0, 0, 1}, "ground_snap", {}},
              {"slot_4", "", "anchor.spawn_pad", "Launch Slot 4", {-3.0, +1.8, 0.05}, {0, 0, 0, 1}, "ground_snap", {}},
          },
      },
      {
          "prefab.split_s_tower",
          "Split-S / Powerloop Vertical Gate Tower",
          "race",
          "Elevated 3.6 m Turbine Dive Halo stacked at +5.8 m above a grounded Precision Aperture exit gate.",
          {
              {"upper_ring", "", "gate.elevated_dive_ring", "Upper Split-S Halo", {0.0, 0.0, 6.20}, {0, 0, 0, 1}, "free_3d", {}},
              {"lower_gate", "", "gate.precision_aperture", "Lower Exit Aperture", {0.0, 0.0, 1.70}, {0, 0, 0, 1}, "ground_snap", {}},
          },
      },
      {
          "prefab.slalom_chicane_3",
          "3-Gate Precision Slalom Chicane",
          "race",
          "Three alternating Precision Aperture gates spaced 9 m apart for high-speed roll reversals.",
          {
              {"chicane_1", "", "gate.precision_aperture", "Chicane Entry", {-9.0, -2.2, 1.70}, {0, 0, 0.1305, 0.9914}, "ground_snap", {}},
              {"chicane_2", "", "gate.precision_aperture", "Chicane Apex", {0.0, +2.2, 1.70}, {0, 0, -0.1305, 0.9914}, "ground_snap", {}},
              {"chicane_3", "", "gate.precision_aperture", "Chicane Exit", {+9.0, -2.2, 1.70}, {0, 0, 0.0872, 0.9962}, "ground_snap", {}},
          },
      },
      {
          "prefab.koth_citadel",
          "King-of-the-Hill Capture Citadel",
          "battle",
          "Central Territory Capture Ring flanked by symmetric Shield Cell and Ordnance Spire spawners.",
          {
              {"center_zone", "", "zone.capture_ring", "Central Capture Zone", {0.0, 0.0, 0.05}, {0, 0, 0, 1}, "ground_snap", {}},
              {"shield_n", "", "pickup.shield_cell", "North Shield Spawner", {0.0, +5.8, 1.35}, {0, 0, 0, 1}, "ground_snap", {}},
              {"shield_s", "", "pickup.shield_cell", "South Shield Spawner", {0.0, -5.8, 1.35}, {0, 0, 0, 1}, "ground_snap", {}},
              {"ammo_e", "", "pickup.ordnance_charge", "East Ordnance Spawner", {+5.8, 0.0, 1.35}, {0, 0, 0, 1}, "ground_snap", {}},
              {"ammo_w", "", "pickup.ordnance_charge", "West Ordnance Spawner", {-5.8, 0.0, 1.35}, {0, 0, 0, 1}, "ground_snap", {}},
          },
      },
  };
  return kPrefabs;
}

std::optional<PrefabTemplate> AssetCatalog::find_prefab(std::string_view prefab_id) {
  for (const auto& pf : builtin_prefabs()) {
    if (pf.prefab_id == prefab_id) return pf;
  }
  return std::nullopt;
}

nlohmann::json AssetCatalog::resolve_effective_params(
    const AssetBlueprint& bp,
    const nlohmann::json& param_overrides) {
  nlohmann::json merged = bp.default_params_json.is_object() ? bp.default_params_json
                                                             : nlohmann::json::object();
  if (param_overrides.is_object()) {
    for (auto it = param_overrides.begin(); it != param_overrides.end(); ++it) {
      if (!it.value().is_null()) {
        merged[it.key()] = it.value();
      }
    }
  }
  return merged;
}

EvaluatedColliderSpec AssetCatalog::evaluate_collider(
    const AssetBlueprint& bp,
    const nlohmann::json& param_overrides,
    const Eigen::Vector3f& scale_xyz) {
  const nlohmann::json p = resolve_effective_params(bp, param_overrides);
  const float sx = std::max(0.1f, std::abs(scale_xyz.x()));
  const float sy = std::max(0.1f, std::abs(scale_xyz.y()));
  const float sz = std::max(0.1f, std::abs(scale_xyz.z()));
  const float s_rad = 0.5f * (sx + sy);

  EvaluatedColliderSpec c{};
  if (bp.has_capability(AssetCapabilityFlags::kPortalTraverse)) {
    c.kind = (bp.shape_kind == "dive_ring" || bp.shape_kind == "dive_halo")
                 ? ColliderShapeKind::kOrientedPortalEllipse
                 : ColliderShapeKind::kOrientedPortalRect;
    c.half_width_m = p.value("half_width_m", 1.65f) * sy;
    c.half_height_m = p.value("half_height_m", 1.55f) * sz;
    c.clearance_margin_m = p.value("clearance_margin_m", 0.12f);
  } else if (bp.shape_kind == "capture_zone" || bp.shape_kind == "waypoint_beacon") {
    c.kind = ColliderShapeKind::kVerticalCylinder;
    c.radius_m = p.value("radius_m", 3.50f) * s_rad;
    c.height_m = p.value("height_m", 4.00f) * sz;
  } else if (bp.has_capability(AssetCapabilityFlags::kProximityTrigger) ||
             bp.has_capability(AssetCapabilityFlags::kSpawnAnchor)) {
    c.kind = ColliderShapeKind::kSphere;
    c.radius_m = p.value("radius_m", 1.25f) * s_rad;
  }
  return c;
}

void AssetCatalog::emit_world_asset_instance(
    const Sophus::SE3d& T_world_ego_cam,
    std::uint64_t t_exp_mid_us,
    const AssetBlueprint& bp,
    const AssetInstanceVisualContext& ctx,
    AmbientExposureProfile exposure_profile,
    WorldlockRenderBatch& out_batch) {
  const nlohmann::json p = resolve_effective_params(bp, ctx.param_overrides);
  const EvaluatedColliderSpec col = evaluate_collider(bp, ctx.param_overrides, ctx.scale_xyz);
  Eigen::Vector3f hue = json_to_rgb(
      p.value("neon_hue_rgb", nlohmann::json::array()), Eigen::Vector3f(0.05f, 0.88f, 1.00f));
  if (ctx.neon_hue_override_rgb.x() >= 0.0f) {
    hue = ctx.neon_hue_override_rgb;
  }

  // 1. Portal / Gate assets
  if (bp.has_capability(AssetCapabilityFlags::kPortalTraverse)) {
    Sophus::SE3d T_portal = ctx.T_world_node_enu;
    if (ctx.reverse_portal_direction) {
      // Rotate portal normal 180 deg around local +Z so the recessed HDR emitter channel faces
      // the active reverse entry side without shifting the physical gate footprint!
      const Eigen::Quaterniond q_flip(Eigen::AngleAxisd(std::numbers::pi, Eigen::Vector3d::UnitZ()));
      T_portal = ctx.T_world_node_enu * Sophus::SE3d(q_flip, Eigen::Vector3d::Zero());
    }

    RaceGateNode gn{};
    gn.label = bp.display_name;
    gn.T_world_gate_enu = T_portal;
    gn.half_width_m = col.half_width_m;
    gn.half_height_m = col.half_height_m;
    gn.is_start_finish = (bp.shape_kind == "start_arch" || bp.shape_kind == "start_finish_gantry");
    gn.is_dive_ring = (bp.shape_kind == "dive_ring" || bp.shape_kind == "dive_halo");
    gn.grounded = ctx.grounded;
    gn.ground_elevation_enu_m = ctx.ground_elevation_enu_m;
    gn.animation = ctx.animation;

    RaceVisualStyleConfig rstyle{};
    rstyle.exposure_profile = exposure_profile;
    rstyle.intensity_driven_gate_states = true;
    rstyle.gate_neon_hue_rgb = hue;
    rstyle.standard_gate_variant = shape_to_gate_variant(bp.shape_kind);

    const DualPolarityMaterial mat =
        DualPolarityMaterial::from_accent_rgb(hue).adapted(exposure_profile);
    RaceVisualEffectSystem::emit_single_gate(
        T_world_ego_cam,
        t_exp_mid_us,
        gn,
        rstyle.standard_gate_variant,
        mat,
        ctx.active_focus_01,
        0.0f,
        ctx.is_countdown,
        ctx.countdown_remaining_s,
        ctx.go_shutter_open_01,
        rstyle,
        out_batch,
        ctx.hdr_power_gain);
    return;
  }

  // 2. Capture Zone Cylinder
  if (bp.shape_kind == "capture_zone") {
    BattleVisualGameplayState bs{};
    BattleCaptureZoneNode cz{};
    cz.base_center_enu_m = ctx.T_world_node_enu.translation();
    cz.radius_m = col.radius_m;
    cz.cylinder_height_m = col.height_m;
    cz.capture_progress_01 = ctx.zone_capture_progress_01;
    cz.owner = ctx.zone_contested ? CaptureZoneOwner::kContested : CaptureZoneOwner::kFriendly;
    bs.capture_zones.push_back(cz);

    BattleVisualStyleConfig bstyle{};
    bstyle.exposure_profile = exposure_profile;
    bstyle.show_screen_vitals_hud = false;
    KannalaBrandtIntrinsics dummy_intr{};
    BattleVisualEffectSystem::emit_battle_environment_and_hud(
        T_world_ego_cam, dummy_intr, t_exp_mid_us, bs, bstyle, out_batch);
    return;
  }

  // 3. Spawn / Launch Grid Anchor Pad
  if (bp.shape_kind == "spawn_pad") {
    const Eigen::Vector3d cam_pos = T_world_ego_cam.translation();
    const Eigen::Matrix3f R = ctx.T_world_node_enu.so3().matrix().cast<float>();
    const Eigen::Vector3f c = ctx.T_world_node_enu.translation().cast<float>();
    const Eigen::Vector3f ax_x = R * Eigen::Vector3f::UnitX();
    const Eigen::Vector3f ax_y = R * Eigen::Vector3f::UnitY();
    DualPolarityMaterial pm = DualPolarityMaterial::from_accent_rgb(hue).adapted(exposure_profile);
    pm.core_rgb = hue * std::max(0.4f, 0.55f * ctx.hdr_power_gain);

    emit_dual_polarity_arc_ring_3d(
        cam_pos, c + Eigen::Vector3f(0.0f, 0.0f, 0.04f), ax_x, ax_y,
        col.radius_m, col.radius_m, 0.020f, 0.055f,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 24, pm, out_batch.translucent_quads_enu, true);
    emit_swept_chevron_3d(
        cam_pos, c + 0.35f * ax_x + Eigen::Vector3f(0.0f, 0.0f, 0.06f), ax_x, ax_y,
        0.42f * col.radius_m, 0.36f * col.radius_m, 0.022f, pm, out_batch.translucent_quads_enu, true);
    emit_planar_ground_light_spill_enu(
        cam_pos, c + Eigen::Vector3f(0.0f, 0.0f, 0.02f), ax_y, ax_x,
        col.radius_m * 1.25f, col.radius_m * 1.25f, hue, 0.22f, out_batch.translucent_quads_enu, 20);
    return;
  }

  // 4. Spatial Waypoint Light Pillar
  if (bp.shape_kind == "waypoint_beacon") {
    SpatialEnvironmentVisualState ss{};
    SpatialEnvironmentMarker wp{};
    wp.kind = SpatialMarkerKind::kNavigationWaypoint;
    wp.anchor_enu_m = ctx.T_world_node_enu.translation();
    wp.pillar_height_m = col.height_m;
    ss.markers.push_back(wp);
    PickupAndSpatialVisualSystem::emit_all(
        T_world_ego_cam, t_exp_mid_us, ss, exposure_profile, out_batch);
    return;
  }

  // 5. Collectible Pickups & Hazard Sentinels
  PickupVisualNode pn{};
  pn.archetype = shape_to_pickup_archetype(bp.shape_kind);
  pn.state = ctx.pickup_state;
  pn.T_world_pickup_enu = ctx.T_world_node_enu;
  pn.radius_scale = std::clamp(col.radius_m / 1.25f, 0.45f, 2.5f);
  pn.cooldown_progress_01 = ctx.cooldown_progress_01;
  pn.t_collected_exp_us = ctx.t_event_exp_us;
  pn.grounded_pedestal = ctx.grounded;
  pn.ground_z_enu_m = ctx.ground_elevation_enu_m;
  PickupAndSpatialVisualSystem::emit_pickup_node(
      T_world_ego_cam, t_exp_mid_us, pn, exposure_profile, out_batch);
}

AssetPreviewMesh AssetCatalog::generate_preview_mesh(
    const AssetBlueprint& bp,
    const nlohmann::json& param_overrides,
    const Eigen::Vector3f& scale_xyz,
    float preview_hdr_power) {
  // Position a canonical oblique observer at (-6.5, -1.6, +1.2) looking toward local origin (0, 0, 0)
  // so any camera-oriented filaments have natural 3D ribbon orientation while solid cowls are exact 3D!
  Eigen::Matrix3d R_cam = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d cam_pos(-6.5, -1.6, 1.2);
  const Eigen::Vector3d z_fwd = (-cam_pos).normalized();
  const Eigen::Vector3d x_right = z_fwd.cross(Eigen::Vector3d::UnitZ()).normalized();
  const Eigen::Vector3d y_down = z_fwd.cross(x_right).normalized();
  R_cam.col(0) = x_right;
  R_cam.col(1) = y_down;
  R_cam.col(2) = z_fwd;
  const Sophus::SE3d T_preview_cam(Eigen::Quaterniond(R_cam), cam_pos);

  const EvaluatedColliderSpec col = evaluate_collider(bp, param_overrides, scale_xyz);
  const bool is_portal = bp.has_capability(AssetCapabilityFlags::kPortalTraverse);
  const bool is_ring = (bp.shape_kind == "dive_ring" || bp.shape_kind == "dive_halo");

  AssetInstanceVisualContext ctx{};
  ctx.T_world_node_enu = Sophus::SE3d{};
  ctx.scale_xyz = scale_xyz;
  ctx.grounded = is_portal ? !is_ring : false;
  ctx.ground_elevation_enu_m = is_portal ? -col.half_height_m : -1.10f;
  ctx.param_overrides = param_overrides;
  ctx.animation = EntityAnimationSpec::static_none();  // Static canonical anchor; editor animates group!
  ctx.hdr_power_gain = preview_hdr_power;
  ctx.active_focus_01 = (preview_hdr_power > 2.0f) ? 1.0f : ((preview_hdr_power > 0.4f) ? 0.35f : 0.0f);

  WorldlockRenderBatch batch;
  emit_world_asset_instance(
      T_preview_cam, 0ULL, bp, ctx, AmbientExposureProfile::kStandardOutdoor, batch);

  AssetPreviewMesh out{};
  out.opaque_tris_local = std::move(batch.opaque_tris_enu);
  std::vector<ColoredVertexEnu> dummy_xray;
  batch.finalize_sorted_layers(out.translucent_tris_local, dummy_xray);
  append_collider_wireframe_lines(col, out.collider_lines_local);
  return out;
}

std::vector<std::uint8_t> AssetCatalog::encode_preview_mesh_wlm1(const AssetPreviewMesh& mesh) {
  const auto n_opq = static_cast<std::uint32_t>(mesh.opaque_tris_local.size());
  const auto n_trn = static_cast<std::uint32_t>(mesh.translucent_tris_local.size());
  const auto n_col = static_cast<std::uint32_t>(mesh.collider_lines_local.size());

  const std::size_t header_bytes = 24u;
  const std::size_t payload_floats =
      static_cast<std::size_t>(n_opq) * 7u +
      static_cast<std::size_t>(n_trn) * 7u +
      static_cast<std::size_t>(n_col) * 3u;
  std::vector<std::uint8_t> buf(header_bytes + payload_floats * sizeof(float), 0u);

  buf[0] = 'W';
  buf[1] = 'L';
  buf[2] = 'M';
  buf[3] = '1';
  const std::uint32_t ver = 1u;
  const std::uint32_t rsv = 0u;
  std::memcpy(buf.data() + 4, &ver, 4);
  std::memcpy(buf.data() + 8, &n_opq, 4);
  std::memcpy(buf.data() + 12, &n_trn, 4);
  std::memcpy(buf.data() + 16, &n_col, 4);
  std::memcpy(buf.data() + 20, &rsv, 4);

  auto* fdst = reinterpret_cast<float*>(buf.data() + header_bytes);
  std::size_t fi = 0;
  auto write_cv = [&](const ColoredVertexEnu& cv) {
    fdst[fi++] = cv.pos_enu_m.x();
    fdst[fi++] = cv.pos_enu_m.y();
    fdst[fi++] = cv.pos_enu_m.z();
    fdst[fi++] = cv.rgba.x();
    fdst[fi++] = cv.rgba.y();
    fdst[fi++] = cv.rgba.z();
    fdst[fi++] = cv.rgba.w();
  };
  for (const auto& v : mesh.opaque_tris_local) write_cv(v);
  for (const auto& v : mesh.translucent_tris_local) write_cv(v);
  for (const auto& p : mesh.collider_lines_local) {
    fdst[fi++] = p.x();
    fdst[fi++] = p.y();
    fdst[fi++] = p.z();
  }
  return buf;
}

}  // namespace ar_fpv::visual_design
