#include "scenario_game_modes.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <unordered_set>

namespace ar_fpv::gsd {
namespace {

Sophus::SE3d pose_from_arrays(
    const std::array<double, 3>& pos,
    const std::array<double, 4>& quat_xyzw) noexcept {
  Eigen::Quaterniond q(quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]);
  if (q.squaredNorm() > 1e-12) {
    q.normalize();
  } else {
    q = Eigen::Quaterniond::Identity();
  }
  return Sophus::SE3d(q, Eigen::Vector3d(pos[0], pos[1], pos[2]));
}

Eigen::Vector3f parse_rgb_vec(const nlohmann::json& j, const Eigen::Vector3f& fallback) noexcept {
  if (j.is_array() && j.size() >= 3u && j[0].is_number() && j[1].is_number() && j[2].is_number()) {
    return {
        std::clamp(j[0].get<float>(), 0.0f, 1.0f),
        std::clamp(j[1].get<float>(), 0.0f, 1.0f),
        std::clamp(j[2].get<float>(), 0.0f, 1.0f)};
  }
  return fallback;
}

visual_design::AssetBlueprint synthesize_custom_blueprint(const EntityDefinitionRecord& d) {
  visual_design::AssetBlueprint bp{};
  bp.def_id = d.def_id;
  bp.category = d.category;
  bp.display_name = d.display_name;
  bp.description = d.description;
  bp.shape_kind = d.mesh_source_json.value("shape_kind", std::string("rect_gate"));
  bp.capability_flags = visual_design::capability_flags_from_names(d.capabilities_json);
  if (bp.capability_flags == visual_design::AssetCapabilityFlags::kNone) {
    if (d.category == "gate") {
      bp.capability_flags = visual_design::AssetCapabilityFlags::kPortalTraverse;
    } else if (d.category == "pickup" || d.category == "enemy") {
      bp.capability_flags = visual_design::AssetCapabilityFlags::kProximityTrigger;
    } else if (d.category == "zone") {
      bp.capability_flags = visual_design::AssetCapabilityFlags::kVolumeZone;
    } else if (d.category == "anchor") {
      bp.capability_flags = visual_design::AssetCapabilityFlags::kSpawnAnchor;
    } else {
      bp.capability_flags = visual_design::AssetCapabilityFlags::kVisualLandmark;
    }
  }
  bp.default_params_json = d.default_params_json.is_object() && !d.default_params_json.empty()
                               ? d.default_params_json
                               : nlohmann::json{
                                     {"half_width_m", d.mesh_source_json.value("half_width_m", 1.65)},
                                     {"half_height_m", d.mesh_source_json.value("half_height_m", 1.55)},
                                     {"bar_thickness_m", d.mesh_source_json.value("bar_thickness_m", 0.24)},
                                 };
  bp.default_animation = EntityAnimationSpec::from_json(d.default_animation_json, 0);
  bp.behaviors_schema_json = d.behaviors_schema_json;
  bp.v1_enabled = d.v1_enabled;
  return bp;
}

Sophus::SE3d oriented_portal_pose(const Sophus::SE3d& T_world_gate, PortalDirection dir) noexcept {
  if (dir == PortalDirection::kForward) return T_world_gate;
  const Eigen::Quaterniond q_flip(Eigen::AngleAxisd(std::numbers::pi, Eigen::Vector3d::UnitZ()));
  return T_world_gate * Sophus::SE3d(q_flip, Eigen::Vector3d::Zero());
}

}  // namespace

// ============================================================================
// 1. ResolvedSceneGraph
// ============================================================================
ResolvedSceneGraph ResolvedSceneGraph::build(
    std::span<const ScenarioEntityRecord> entities,
    std::span<const EntityDefinitionRecord> store_defs) {
  ResolvedSceneGraph g{};
  g.nodes_.reserve(entities.size());

  for (std::size_t i = 0; i < entities.size(); ++i) {
    const auto& e = entities[i];
    ResolvedSceneNode rn{};
    rn.raw = e;
    rn.is_group = (e.node_kind == "group");
    rn.T_parent_local = pose_from_arrays(e.pos_enu_m, e.quat_enu_xyzw);
    rn.T_world_enu = rn.T_parent_local;
    rn.world_scale_xyz = Eigen::Vector3f(
        static_cast<float>(e.scale_xyz[0]),
        static_cast<float>(e.scale_xyz[1]),
        static_cast<float>(e.scale_xyz[2]));

    if (!rn.is_group) {
      rn.blueprint = visual_design::AssetCatalog::find_blueprint(e.def_id);
      if (!rn.blueprint.has_value()) {
        for (const auto& sd : store_defs) {
          if (sd.def_id == e.def_id) {
            rn.blueprint = synthesize_custom_blueprint(sd);
            break;
          }
        }
      }
      if (!rn.blueprint.has_value()) {
        rn.blueprint = visual_design::AssetCatalog::find_blueprint("gate.precision_aperture");
      }
    }

    if (!e.instance_id.empty()) {
      g.index_by_id_[e.instance_id] = i;
    }
    g.nodes_.push_back(std::move(rn));
  }

  // Resolve arbitrary-depth parent -> child SE(3) transforms with cycle & orphan safety
  for (std::size_t i = 0; i < g.nodes_.size(); ++i) {
    auto& node = g.nodes_[i];
    Sophus::SE3d T_accum = node.T_parent_local;
    Eigen::Vector3f scale_accum = node.world_scale_xyz;

    std::string cur_parent = node.raw.parent_id;
    int depth = 0;
    while (!cur_parent.empty()) {
      if (++depth > 16 || cur_parent == node.raw.instance_id) {
        node.had_parent_cycle_or_orphan = true;
        break;
      }
      const auto pit = g.index_by_id_.find(cur_parent);
      if (pit == g.index_by_id_.end()) {
        node.had_parent_cycle_or_orphan = true;
        break;
      }
      const auto& pnode = g.nodes_[pit->second];
      const Eigen::Vector3f ps(
          static_cast<float>(pnode.raw.scale_xyz[0]),
          static_cast<float>(pnode.raw.scale_xyz[1]),
          static_cast<float>(pnode.raw.scale_xyz[2]));
      const Eigen::Vector3d scaled_trans =
          T_accum.translation().cwiseProduct(ps.cast<double>());
      T_accum = pnode.T_parent_local * Sophus::SE3d(T_accum.so3(), scaled_trans);
      scale_accum = scale_accum.cwiseProduct(ps);
      cur_parent = pnode.raw.parent_id;
    }

    node.T_world_enu = T_accum;
    node.world_scale_xyz = scale_accum;

    if (node.blueprint.has_value()) {
      node.collider = visual_design::AssetCatalog::evaluate_collider(
          *node.blueprint, node.raw.param_overrides_json, node.world_scale_xyz);
      nlohmann::json aj = node.blueprint->default_animation.to_json();
      if (node.raw.animation_override_json.is_object()) {
        for (auto it = node.raw.animation_override_json.begin();
             it != node.raw.animation_override_json.end();
             ++it) {
          aj[it.key()] = it.value();
        }
      }
      node.resolved_animation = EntityAnimationSpec::from_json(
          aj, node.raw.sequence_index.value_or(static_cast<int>(i)));
    }
  }

  return g;
}

const ResolvedSceneNode* ResolvedSceneGraph::find_node(std::string_view instance_id) const noexcept {
  const auto it = index_by_id_.find(std::string(instance_id));
  if (it == index_by_id_.end()) return nullptr;
  return &nodes_[it->second];
}

std::vector<ScenarioEntityRecord> ResolvedSceneGraph::instantiate_prefab_nodes(
    std::string_view prefab_id,
    const std::array<double, 3>& root_pos_enu_m,
    const std::array<double, 4>& root_quat_enu_xyzw) {
  const auto pf_opt = visual_design::AssetCatalog::find_prefab(prefab_id);
  if (!pf_opt.has_value()) return {};

  std::vector<ScenarioEntityRecord> out;
  out.reserve(pf_opt->nodes.size() + 1u);

  const std::string root_id = "grp_" + GroundstationStore::generate_uuid().substr(0, 8);
  ScenarioEntityRecord grp{};
  grp.instance_id = root_id;
  grp.node_kind = "group";
  grp.def_id = std::string(prefab_id);
  grp.label = pf_opt->display_name;
  grp.pos_enu_m = root_pos_enu_m;
  grp.quat_enu_xyzw = root_quat_enu_xyzw;
  grp.placement_mode = "free_3d";
  out.push_back(grp);

  std::unordered_map<std::string, std::string> id_map;
  for (const auto& cn : pf_opt->nodes) {
    id_map[cn.local_id] = "ent_" + GroundstationStore::generate_uuid().substr(0, 8);
  }
  for (const auto& cn : pf_opt->nodes) {
    ScenarioEntityRecord rec{};
    rec.instance_id = id_map[cn.local_id];
    rec.parent_id = cn.parent_local_id.empty() ? root_id : id_map[cn.parent_local_id];
    rec.node_kind = cn.def_id.empty() ? "group" : "asset";
    rec.def_id = cn.def_id;
    rec.label = cn.label;
    rec.pos_enu_m = cn.local_pos_enu_m;
    rec.quat_enu_xyzw = cn.local_quat_xyzw;
    rec.placement_mode = cn.placement_mode;
    rec.param_overrides_json = cn.param_overrides;
    out.push_back(std::move(rec));
  }
  return out;
}

// ============================================================================
// 2. Enum String Conversions & DTO Serialization
// ============================================================================
nlohmann::json RoleSlotDescriptor::to_json() const {
  return {
      {"slot_id", slot_id},
      {"label", label},
      {"required", required},
      {"allows_multiple", allows_multiple},
      {"required_capabilities",
       visual_design::capability_flags_to_names(required_capability_flags)},
      {"description", description},
  };
}

nlohmann::json ModeValidationIssue::to_json() const {
  std::string sev = "error";
  if (severity == ValidationSeverity::kWarning) sev = "warning";
  else if (severity == ValidationSeverity::kInfo) sev = "info";
  return {
      {"severity", sev},
      {"slot_id", slot_id},
      {"node_id", node_id},
      {"message", message},
  };
}

nlohmann::json ModeValidationReport::to_json() const {
  nlohmann::json iss = nlohmann::json::array();
  for (const auto& item : issues) iss.push_back(item.to_json());
  return {
      {"mode_type", mode_type},
      {"ready_to_launch", ready_to_launch},
      {"issues", std::move(iss)},
      {"preview_course_spline_enu", preview_course_spline_enu},
  };
}

std::string_view portal_direction_to_string(PortalDirection d) noexcept {
  return (d == PortalDirection::kReverse) ? "reverse" : "forward";
}

PortalDirection portal_direction_from_string(std::string_view s) noexcept {
  return (s == "reverse" || s == "-X" || s == "-x" || s == "backward")
             ? PortalDirection::kReverse
             : PortalDirection::kForward;
}

std::string_view orbit_hint_to_string(OrbitReturnHint h) noexcept {
  switch (h) {
    case OrbitReturnHint::kOverTopPowerloop:
      return "over_top_powerloop";
    case OrbitReturnHint::kAroundLeftPost:
      return "around_left_post";
    case OrbitReturnHint::kAroundRightPost:
      return "around_right_post";
    case OrbitReturnHint::kUnderBottom:
      return "under_bottom";
    case OrbitReturnHint::kAutoSideOrTop:
    default:
      return "auto";
  }
}

OrbitReturnHint orbit_hint_from_string(std::string_view s) noexcept {
  if (s == "over_top_powerloop" || s == "powerloop" || s == "top") {
    return OrbitReturnHint::kOverTopPowerloop;
  }
  if (s == "around_left_post" || s == "left") {
    return OrbitReturnHint::kAroundLeftPost;
  }
  if (s == "around_right_post" || s == "right") {
    return OrbitReturnHint::kAroundRightPost;
  }
  if (s == "under_bottom" || s == "bottom") {
    return OrbitReturnHint::kUnderBottom;
  }
  return OrbitReturnHint::kAutoSideOrTop;
}

std::string_view violation_policy_to_string(CourseViolationPolicy p) noexcept {
  switch (p) {
    case CourseViolationPolicy::kCasualNoPenalty:
      return "casual_no_penalty";
    case CourseViolationPolicy::kKillLapProceedToStart:
      return "kill_lap_proceed_to_start";
    case CourseViolationPolicy::kDisqualifyDnf:
      return "disqualify_dnf";
    case CourseViolationPolicy::kTimePenaltyContinue:
    default:
      return "time_penalty_continue";
  }
}

CourseViolationPolicy violation_policy_from_string(std::string_view s) noexcept {
  if (s == "casual_no_penalty" || s == "casual" || s == "none") {
    return CourseViolationPolicy::kCasualNoPenalty;
  }
  if (s == "kill_lap_proceed_to_start" || s == "kill_lap") {
    return CourseViolationPolicy::kKillLapProceedToStart;
  }
  if (s == "disqualify_dnf" || s == "dnf") {
    return CourseViolationPolicy::kDisqualifyDnf;
  }
  return CourseViolationPolicy::kTimePenaltyContinue;
}

std::string_view race_topology_to_string(RaceTopology t) noexcept {
  return (t == RaceTopology::kPointToPoint) ? "point_to_point" : "closed_circuit";
}

RaceTopology race_topology_from_string(std::string_view s) noexcept {
  return (s == "point_to_point" || s == "sprint")
             ? RaceTopology::kPointToPoint
             : RaceTopology::kClosedCircuit;
}

nlohmann::json PortalPassageSpec::to_json() const {
  return {
      {"gate_node_id", gate_node_id},
      {"direction", portal_direction_to_string(direction)},
      {"orbit_hint", orbit_hint_to_string(orbit_hint)},
      {"passage_label", passage_label},
  };
}

PortalPassageSpec PortalPassageSpec::from_json(const nlohmann::json& j) {
  PortalPassageSpec p{};
  if (j.is_string()) {
    p.gate_node_id = j.get<std::string>();
    return p;
  }
  if (!j.is_object()) return p;
  p.gate_node_id = j.value("gate_node_id", std::string{});
  p.direction = portal_direction_from_string(j.value("direction", std::string("forward")));
  p.orbit_hint = orbit_hint_from_string(j.value("orbit_hint", std::string("auto")));
  p.passage_label = j.value("passage_label", std::string{});
  return p;
}

nlohmann::json TrackPickupBinding::to_json() const {
  return {{"node_id", node_id}, {"cooldown_s", cooldown_s}};
}

TrackPickupBinding TrackPickupBinding::from_json(const nlohmann::json& j) {
  TrackPickupBinding b{};
  if (j.is_string()) {
    b.node_id = j.get<std::string>();
  } else if (j.is_object()) {
    b.node_id = j.value("node_id", std::string{});
    b.cooldown_s = j.value("cooldown_s", 8.0f);
  }
  return b;
}

// ============================================================================
// 3. RaceGameModeDefinition & TimeTrialGameModeDefinition
// ============================================================================
std::vector<RoleSlotDescriptor> RaceGameModeDefinition::role_slot_descriptors() const {
  using namespace visual_design::AssetCapabilityFlags;
  return {
      {"start_passage", "Start Line Portal", true, false, kPortalTraverse,
       "Required portal + direction crossed to begin the course."},
      {"checkpoint_passages", "Ordered Course Passages", false, true, kPortalTraverse,
       "0..N directional portal passages (a gate may appear multiple times or twice in a row for powerloops/orbits)."},
      {"finish_passage", "Finish Line Portal", true, false, kPortalTraverse,
       "Required finish portal + direction (commonly points to the same gate as Start in closed circuits)."},
      {"staging_spawns", "Launch Grid Spawn Slots", false, true, kSpawnAnchor,
       "Optional 6-DoF launch pad anchors."},
      {"track_pickups", "Track Boost / Power-Up Pads", false, true, kProximityTrigger,
       "Optional collectible boost/ability pads active during the race."},
  };
}

std::vector<PortalPassageSpec> RaceGameModeDefinition::expanded_passages() const {
  std::vector<PortalPassageSpec> seq;
  if (!start_passage.gate_node_id.empty()) {
    seq.push_back(start_passage);
  }
  for (const auto& cp : checkpoint_passages) {
    if (!cp.gate_node_id.empty()) seq.push_back(cp);
  }
  if (!finish_passage.gate_node_id.empty()) {
    // In legacy v1 single-gate implicit wrap, start_passage was the sole portal entry
    if (!(legacy_implicit_loop_wrap && checkpoint_passages.empty() &&
          finish_passage.same_directed_portal(start_passage))) {
      seq.push_back(finish_passage);
    }
  }
  return seq;
}

int RaceGameModeDefinition::lap_wrap_target_passage_index() const noexcept {
  if (legacy_implicit_loop_wrap) return 0;
  const auto seq = expanded_passages();
  if (seq.size() >= 2u && topology == RaceTopology::kClosedCircuit &&
      finish_passage.same_directed_portal(start_passage)) {
    return 1;  // Crossing shared Finish/Start gantry at end of Lap L enters Lap L+1 targeting index 1!
  }
  return 0;
}

ModeValidationReport RaceGameModeDefinition::validate(const ResolvedSceneGraph& graph) const {
  ModeValidationReport rep{};
  rep.mode_type = std::string(mode_type());

  auto check_portal = [&](const PortalPassageSpec& p, const std::string& slot_id, const std::string& label) {
    if (p.gate_node_id.empty()) {
      rep.add(ValidationSeverity::kError, slot_id, "", label + " is unassigned.");
      return false;
    }
    const auto* n = graph.find_node(p.gate_node_id);
    if (n == nullptr) {
      rep.add(ValidationSeverity::kError, slot_id, p.gate_node_id,
              label + " references missing scene node '" + p.gate_node_id + "'.");
      return false;
    }
    if (!n->blueprint.has_value() ||
        !n->blueprint->has_capability(visual_design::AssetCapabilityFlags::kPortalTraverse)) {
      rep.add(ValidationSeverity::kError, slot_id, p.gate_node_id,
              label + " ('" + n->raw.label + "') does not have portal_traverse capability.");
      return false;
    }
    return true;
  };

  const bool start_ok = check_portal(start_passage, "start_passage", "Start Portal");
  for (std::size_t i = 0; i < checkpoint_passages.size(); ++i) {
    check_portal(checkpoint_passages[i], "checkpoint_passages",
                 "Checkpoint Passage #" + std::to_string(i + 1));
  }
  const bool fin_ok = check_portal(finish_passage, "finish_passage", "Finish Portal");

  if (start_ok && fin_ok && checkpoint_passages.empty() &&
      start_passage.same_directed_portal(finish_passage) && !legacy_implicit_loop_wrap) {
    rep.add(ValidationSeverity::kInfo, "checkpoint_passages", start_passage.gate_node_id,
            "Single-gate shared Start/Finish loop: cross once to start, orbit around exterior, and cross again in the same direction to finish.");
  }

  // Informational banner for consecutive double-pass powerloops / orbits
  const auto seq = expanded_passages();
  for (std::size_t i = 0; i + 1u < seq.size(); ++i) {
    if (seq[i].gate_node_id == seq[i + 1u].gate_node_id) {
      const auto* gn = graph.find_node(seq[i].gate_node_id);
      const std::string glbl = gn != nullptr ? gn->raw.label : seq[i].gate_node_id;
      if (seq[i].direction == seq[i + 1u].direction) {
        rep.add(ValidationSeverity::kInfo, "checkpoint_passages", seq[i].gate_node_id,
                "Consecutive double-pass on '" + glbl + "' (Passages " + std::to_string(i + 1) +
                    " -> " + std::to_string(i + 2) + "): requires exterior orbit/powerloop re-entry.");
      } else {
        rep.add(ValidationSeverity::kInfo, "checkpoint_passages", seq[i].gate_node_id,
                "180-deg turnaround double-pass on '" + glbl + "' (Passages " +
                    std::to_string(i + 1) + " -> " + std::to_string(i + 2) + ").");
      }
    }
  }

  for (const auto& sid : staging_spawn_ids) {
    const auto* n = graph.find_node(sid);
    if (n == nullptr || !n->blueprint.has_value() ||
        !n->blueprint->has_capability(visual_design::AssetCapabilityFlags::kSpawnAnchor)) {
      rep.add(ValidationSeverity::kWarning, "staging_spawns", sid,
              "Staging spawn reference '" + sid + "' is missing or not a spawn_anchor.");
    }
  }
  for (const auto& pk : track_pickups) {
    const auto* n = graph.find_node(pk.node_id);
    if (n == nullptr || !n->blueprint.has_value() ||
        !n->blueprint->has_capability(visual_design::AssetCapabilityFlags::kProximityTrigger)) {
      rep.add(ValidationSeverity::kWarning, "track_pickups", pk.node_id,
              "Track pickup '" + pk.node_id + "' is missing or not a proximity_trigger.");
    }
  }

  if (rep.ready_to_launch) {
    for (const auto& pt : build_course_spline_enu(graph)) {
      rep.preview_course_spline_enu.push_back({pt.x(), pt.y(), pt.z()});
    }
  }
  return rep;
}

std::vector<Eigen::Vector3d> RaceGameModeDefinition::build_course_spline_enu(
    const ResolvedSceneGraph& graph) const {
  const auto passages = expanded_passages();
  if (passages.empty()) return {};

  // Deduplicate closing shared finish==start node for spline control points when P >= 3
  // (e.g. [Gantry, G1, G2, Gantry] forms a clean closed loop [Gantry, G1, G2]!).
  // When P == 2 and both are Gantry (1-gate loop!), keep both with an exterior orbit arc!
  const bool closed_loop = (topology == RaceTopology::kClosedCircuit);
  std::vector<PortalPassageSpec> spline_passages = passages;
  if (closed_loop && spline_passages.size() >= 3u &&
      spline_passages.back().same_directed_portal(spline_passages.front())) {
    spline_passages.pop_back();
  }

  auto append_exterior_orbit_arc = [&](const ResolvedSceneNode& gn,
                                       const Sophus::SE3d& T_portal,
                                       OrbitReturnHint hint,
                                       std::vector<Eigen::Vector3d>& ctrl) {
    const Eigen::Vector3d c = T_portal.translation();
    const Eigen::Matrix3d R = T_portal.so3().matrix();
    const Eigen::Vector3d fwd = R.col(0);
    const Eigen::Vector3d left = R.col(1);
    const Eigen::Vector3d up = R.col(2);

    OrbitReturnHint eff = hint;
    if (eff == OrbitReturnHint::kAutoSideOrTop) {
      eff = (c.z() > 3.2 || gn.raw.placement_mode == "free_3d")
                ? OrbitReturnHint::kOverTopPowerloop
                : OrbitReturnHint::kAroundLeftPost;
    }

    Eigen::Vector3d radial = left;
    double r_clear = static_cast<double>(gn.collider.half_width_m) + 2.4;
    if (eff == OrbitReturnHint::kOverTopPowerloop) {
      radial = up;
      r_clear = static_cast<double>(gn.collider.half_height_m) + 2.3;
    } else if (eff == OrbitReturnHint::kAroundRightPost) {
      radial = -left;
      r_clear = static_cast<double>(gn.collider.half_width_m) + 2.4;
    } else if (eff == OrbitReturnHint::kUnderBottom) {
      radial = -up;
      r_clear = static_cast<double>(gn.collider.half_height_m) + 2.2;
    }

    // 3 exterior orbit control points smoothly arcing outside the gate housing from +X exit back to -X entry!
    ctrl.push_back(c + 3.0 * fwd + 0.72 * r_clear * radial);
    ctrl.push_back(c + 1.15 * r_clear * radial);
    ctrl.push_back(c - 3.0 * fwd + 0.72 * r_clear * radial);
  };

  std::vector<Eigen::Vector3d> ctrl;
  for (std::size_t i = 0; i < spline_passages.size(); ++i) {
    const auto& p = spline_passages[i];
    const auto* gn = graph.find_node(p.gate_node_id);
    if (gn == nullptr) continue;

    const Sophus::SE3d T_p = oriented_portal_pose(gn->T_world_enu, p.direction);
    const Eigen::Vector3d c = T_p.translation();
    const Eigen::Vector3d fwd = T_p.so3() * Eigen::Vector3d::UnitX();

    ctrl.push_back(c - 2.6 * fwd);
    ctrl.push_back(c);
    ctrl.push_back(c + 2.6 * fwd);

    // Check if the NEXT passage (or closed-loop wrap on a 1-gate course!) targets the exact same gate!
    const bool has_next = (i + 1u < spline_passages.size()) || (closed_loop && spline_passages.size() == 1u);
    if (has_next) {
      const auto& nxt = (i + 1u < spline_passages.size()) ? spline_passages[i + 1u] : spline_passages[0];
      if (nxt.gate_node_id == p.gate_node_id) {
        if (nxt.direction == p.direction) {
          append_exterior_orbit_arc(*gn, T_p, nxt.orbit_hint, ctrl);
        } else {
          // 180-deg Immelmann / hairpin turnaround lobe on the +X exit side before re-entering -X_next!
          const Eigen::Vector3d up = T_p.so3() * Eigen::Vector3d::UnitZ();
          ctrl.push_back(c + 5.2 * fwd + 1.4 * up);
        }
      }
    }
  }

  if (ctrl.size() < 2u) return ctrl;

  const int nc = static_cast<int>(ctrl.size());
  constexpr int kSub = 5;
  std::vector<Eigen::Vector3d> pts;
  pts.reserve(static_cast<std::size_t>(nc * kSub) + 1u);

  const int seg_limit = closed_loop ? nc : (nc - 1);
  for (int i = 0; i < seg_limit; ++i) {
    const auto get_pt = [&](int k) -> const Eigen::Vector3d& {
      if (closed_loop) {
        return ctrl[static_cast<std::size_t>(((k % nc) + nc) % nc)];
      }
      return ctrl[static_cast<std::size_t>(std::clamp(k, 0, nc - 1))];
    };
    const Eigen::Vector3d& p0 = get_pt(i - 1);
    const Eigen::Vector3d& p1 = get_pt(i);
    const Eigen::Vector3d& p2 = get_pt(i + 1);
    const Eigen::Vector3d& p3 = get_pt(i + 2);
    for (int s = 0; s < kSub; ++s) {
      const double t = static_cast<double>(s) / static_cast<double>(kSub);
      const double t2 = t * t;
      const double t3 = t2 * t;
      pts.push_back(0.5 * ((2.0 * p1) +
                           (-p0 + p2) * t +
                           (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                           (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3));
    }
  }
  if (!closed_loop) {
    pts.push_back(ctrl.back());
  } else if (!pts.empty()) {
    pts.push_back(pts.front());
  }
  return pts;
}

nlohmann::json RaceGameModeDefinition::to_json() const {
  nlohmann::json cps = nlohmann::json::array();
  for (const auto& c : checkpoint_passages) cps.push_back(c.to_json());
  nlohmann::json pks = nlohmann::json::array();
  for (const auto& p : track_pickups) pks.push_back(p.to_json());

  return {
      {"mode_type", mode_type()},
      {"topology", race_topology_to_string(topology)},
      {"start_trigger",
       start_trigger == StartTriggerKind::kFlyingStartOnCross ? "flying_start" : "countdown_gantry"},
      {"violation_policy", violation_policy_to_string(violation_policy)},
      {"penalty_seconds_per_skipped_gate", penalty_seconds_per_skipped_gate},
      {"penalize_wrong_way_traversal", penalize_wrong_way_traversal},
      {"start_passage", start_passage.to_json()},
      {"checkpoint_passages", std::move(cps)},
      {"finish_passage", finish_passage.to_json()},
      {"legacy_implicit_loop_wrap", legacy_implicit_loop_wrap},
      {"staging_spawn_ids", staging_spawn_ids},
      {"track_pickups", std::move(pks)},
      {"lap_count", lap_count},
      {"countdown_seconds", countdown_seconds},
      {"course_neon_hue_rgb",
       {course_neon_hue_rgb.x(), course_neon_hue_rgb.y(), course_neon_hue_rgb.z()}},
      {"exposure_profile", exposure_profile},
  };
}

std::unique_ptr<RaceGameModeDefinition> RaceGameModeDefinition::from_json(const nlohmann::json& j) {
  auto m = std::make_unique<RaceGameModeDefinition>();
  if (!j.is_object()) return m;
  m->topology = race_topology_from_string(j.value("topology", std::string("closed_circuit")));
  m->start_trigger = (j.value("start_trigger", std::string("countdown_gantry")) == "flying_start")
                         ? StartTriggerKind::kFlyingStartOnCross
                         : StartTriggerKind::kCountdownGantryShutter;
  m->violation_policy =
      violation_policy_from_string(j.value("violation_policy", std::string("time_penalty_continue")));
  m->penalty_seconds_per_skipped_gate = j.value("penalty_seconds_per_skipped_gate", 5.0f);
  m->penalize_wrong_way_traversal = j.value("penalize_wrong_way_traversal", false);
  if (j.contains("start_passage")) {
    m->start_passage = PortalPassageSpec::from_json(j["start_passage"]);
  }
  if (j.contains("checkpoint_passages") && j["checkpoint_passages"].is_array()) {
    for (const auto& cj : j["checkpoint_passages"]) {
      m->checkpoint_passages.push_back(PortalPassageSpec::from_json(cj));
    }
  }
  if (j.contains("finish_passage")) {
    m->finish_passage = PortalPassageSpec::from_json(j["finish_passage"]);
  }
  m->legacy_implicit_loop_wrap = j.value("legacy_implicit_loop_wrap", false);
  if (j.contains("staging_spawn_ids") && j["staging_spawn_ids"].is_array()) {
    for (const auto& s : j["staging_spawn_ids"]) {
      if (s.is_string()) m->staging_spawn_ids.push_back(s.get<std::string>());
    }
  }
  if (j.contains("track_pickups") && j["track_pickups"].is_array()) {
    for (const auto& p : j["track_pickups"]) {
      m->track_pickups.push_back(TrackPickupBinding::from_json(p));
    }
  }
  m->lap_count = std::max(1, j.value("lap_count", 3));
  if (m->topology == RaceTopology::kPointToPoint) m->lap_count = 1;
  m->countdown_seconds = std::max(0.0f, j.value("countdown_seconds", 3.0f));
  if (j.contains("course_neon_hue_rgb")) {
    m->course_neon_hue_rgb = parse_rgb_vec(j["course_neon_hue_rgb"], m->course_neon_hue_rgb);
  }
  m->exposure_profile = j.value("exposure_profile", std::string("standard_outdoor"));
  return m;
}

nlohmann::json TimeTrialGameModeDefinition::to_json() const {
  nlohmann::json j = RaceGameModeDefinition::to_json();
  j["mode_type"] = "time_trial";
  j["reference_ghost_artifact_id"] = reference_ghost_artifact_id;
  return j;
}

std::unique_ptr<TimeTrialGameModeDefinition> TimeTrialGameModeDefinition::from_json(
    const nlohmann::json& j) {
  auto base = RaceGameModeDefinition::from_json(j);
  auto m = std::make_unique<TimeTrialGameModeDefinition>();
  static_cast<RaceGameModeDefinition&>(*m) = std::move(*base);
  if (j.is_object()) {
    if (!j.contains("violation_policy")) {
      m->violation_policy = CourseViolationPolicy::kKillLapProceedToStart;
    }
    m->reference_ghost_artifact_id = j.value("reference_ghost_artifact_id", std::string{});
  }
  return m;
}

// ============================================================================
// 4. BattleArenaGameModeDefinition & FreeFlightGameModeDefinition
// ============================================================================
std::vector<RoleSlotDescriptor> BattleArenaGameModeDefinition::role_slot_descriptors() const {
  using namespace visual_design::AssetCapabilityFlags;
  return {
      {"spawn_anchors", "Combat Spawn / Respawn Pads", false, true, kSpawnAnchor,
       "6-DoF launch & respawn slots (uses launch pad origin fallback if unassigned)."},
      {"pickup_spawners", "Timed Power-Up & Ordnance Spawners", false, true, kProximityTrigger,
       "Ordnance, Shield, Repair, Boost, and Sonar Map-Reveal spawners with radial cooldown clocks."},
      {"capture_zones", "Territory Capture Zones", false, true, kVolumeZone,
       "Cylindrical King-of-the-Hill / Domination scoring rings."},
  };
}

ModeValidationReport BattleArenaGameModeDefinition::validate(const ResolvedSceneGraph& graph) const {
  ModeValidationReport rep{};
  rep.mode_type = "battle_arena";

  std::size_t valid_spawns = 0;
  for (const auto& t : teams) {
    for (const auto& sid : t.spawn_node_ids) {
      const auto* n = graph.find_node(sid);
      if (n == nullptr || !n->blueprint.has_value() ||
          !n->blueprint->has_capability(visual_design::AssetCapabilityFlags::kSpawnAnchor)) {
        rep.add(ValidationSeverity::kError, "spawn_anchors", sid,
                "Team '" + t.name + "' spawn '" + sid + "' is missing or not a spawn_anchor.");
      } else {
        ++valid_spawns;
      }
    }
  }
  if (valid_spawns == 0u) {
    rep.add(ValidationSeverity::kWarning, "spawn_anchors", "",
            "No explicit spawn pads bound; participants will stage around the arena (0,0,0) launch pad.");
  }

  for (const auto& pk : pickup_spawners) {
    const auto* n = graph.find_node(pk.node_id);
    if (n == nullptr || !n->blueprint.has_value() ||
        !n->blueprint->has_capability(visual_design::AssetCapabilityFlags::kProximityTrigger)) {
      rep.add(ValidationSeverity::kError, "pickup_spawners", pk.node_id,
              "Pickup spawner '" + pk.node_id + "' is missing or not a proximity_trigger.");
    }
  }
  for (const auto& cz : capture_zones) {
    const auto* n = graph.find_node(cz.node_id);
    if (n == nullptr || !n->blueprint.has_value() ||
        !n->blueprint->has_capability(visual_design::AssetCapabilityFlags::kVolumeZone)) {
      rep.add(ValidationSeverity::kError, "capture_zones", cz.node_id,
              "Capture zone '" + cz.node_id + "' is missing or not a volume_zone.");
    }
  }
  if (pickup_spawners.empty() && capture_zones.empty()) {
    rep.add(ValidationSeverity::kInfo, "pickup_spawners", "",
            "Tip: Bind Ordnance/Shield/Sonar pickups or a Territory Capture Zone to enrich Battle Arena combat.");
  }
  return rep;
}

nlohmann::json BattleArenaGameModeDefinition::to_json() const {
  nlohmann::json t_arr = nlohmann::json::array();
  for (const auto& t : teams) {
    t_arr.push_back({
        {"team_id", t.team_id},
        {"name", t.name},
        {"color_hex", t.color_hex},
        {"spawn_node_ids", t.spawn_node_ids},
    });
  }
  nlohmann::json p_arr = nlohmann::json::array();
  for (const auto& p : pickup_spawners) p_arr.push_back(p.to_json());
  nlohmann::json z_arr = nlohmann::json::array();
  for (const auto& z : capture_zones) {
    z_arr.push_back({{"node_id", z.node_id}, {"points_per_second", z.points_per_second}});
  }
  return {
      {"mode_type", "battle_arena"},
      {"format", format},
      {"teams", std::move(t_arr)},
      {"pickup_spawners", std::move(p_arr)},
      {"capture_zones", std::move(z_arr)},
      {"score_limit", score_limit},
      {"time_limit_s", time_limit_s},
      {"initial_ammo", initial_ammo},
      {"lock_on_time_s", lock_on_time_s},
  };
}

std::unique_ptr<BattleArenaGameModeDefinition> BattleArenaGameModeDefinition::from_json(
    const nlohmann::json& j) {
  auto m = std::make_unique<BattleArenaGameModeDefinition>();
  if (!j.is_object()) return m;
  m->format = j.value("format", std::string("ffa"));
  if (j.contains("teams") && j["teams"].is_array()) {
    for (const auto& tj : j["teams"]) {
      TeamSpawnGroup tg{};
      tg.team_id = tj.value("team_id", std::string("team_a"));
      tg.name = tj.value("name", std::string("Squad Alpha"));
      tg.color_hex = tj.value("color_hex", std::string("#14f1d9"));
      if (tj.contains("spawn_node_ids") && tj["spawn_node_ids"].is_array()) {
        for (const auto& s : tj["spawn_node_ids"]) {
          if (s.is_string()) tg.spawn_node_ids.push_back(s.get<std::string>());
        }
      }
      m->teams.push_back(std::move(tg));
    }
  }
  if (j.contains("pickup_spawners") && j["pickup_spawners"].is_array()) {
    for (const auto& p : j["pickup_spawners"]) {
      m->pickup_spawners.push_back(TrackPickupBinding::from_json(p));
    }
  }
  if (j.contains("capture_zones") && j["capture_zones"].is_array()) {
    for (const auto& z : j["capture_zones"]) {
      if (z.is_object()) {
        m->capture_zones.push_back(
            {z.value("node_id", std::string{}), z.value("points_per_second", 1.0f)});
      }
    }
  }
  m->score_limit = std::max(1, j.value("score_limit", 10));
  m->time_limit_s = std::max(10.0f, j.value("time_limit_s", 180.0f));
  m->initial_ammo = std::max(0, j.value("initial_ammo", 3));
  m->lock_on_time_s = std::max(0.1f, j.value("lock_on_time_s", 1.1f));
  return m;
}

std::vector<RoleSlotDescriptor> FreeFlightGameModeDefinition::role_slot_descriptors() const {
  return {};
}

ModeValidationReport FreeFlightGameModeDefinition::validate(const ResolvedSceneGraph& graph) const {
  ModeValidationReport rep{};
  rep.mode_type = "free_flight";
  rep.ready_to_launch = true;
  rep.add(ValidationSeverity::kInfo, "sandbox", "",
          "Free Flight Sandbox ready (" + std::to_string(graph.nodes().size()) +
              " scene nodes active with unconstrained local traversal feedback).");
  return rep;
}

nlohmann::json FreeFlightGameModeDefinition::to_json() const {
  return {
      {"mode_type", "free_flight"},
      {"local_portal_shockwaves", local_portal_shockwaves},
      {"local_pickup_practice", local_pickup_practice},
      {"sandbox_neon_hue_rgb",
       {sandbox_neon_hue_rgb.x(), sandbox_neon_hue_rgb.y(), sandbox_neon_hue_rgb.z()}},
  };
}

std::unique_ptr<FreeFlightGameModeDefinition> FreeFlightGameModeDefinition::from_json(
    const nlohmann::json& j) {
  auto m = std::make_unique<FreeFlightGameModeDefinition>();
  if (!j.is_object()) return m;
  m->local_portal_shockwaves = j.value("local_portal_shockwaves", true);
  m->local_pickup_practice = j.value("local_pickup_practice", true);
  if (j.contains("sandbox_neon_hue_rgb")) {
    m->sandbox_neon_hue_rgb = parse_rgb_vec(j["sandbox_neon_hue_rgb"], m->sandbox_neon_hue_rgb);
  }
  return m;
}

// ============================================================================
// 5. Polymorphic Factory & Lossless v1 Scenario Migration
// ============================================================================
std::unique_ptr<IGameModeDefinition> IGameModeDefinition::parse_or_migrate(
    const ScenarioRecord& scenario,
    const ResolvedSceneGraph& graph) {
  if (scenario.game_mode_json.is_object() && !scenario.game_mode_json.empty() &&
      scenario.game_mode_json.contains("mode_type")) {
    const std::string mt = scenario.game_mode_json.value("mode_type", std::string("race"));
    if (mt == "time_trial") {
      return TimeTrialGameModeDefinition::from_json(scenario.game_mode_json);
    }
    if (mt == "battle_arena") {
      return BattleArenaGameModeDefinition::from_json(scenario.game_mode_json);
    }
    if (mt == "free_flight") {
      return FreeFlightGameModeDefinition::from_json(scenario.game_mode_json);
    }
    return RaceGameModeDefinition::from_json(scenario.game_mode_json);
  }

  // Direct mode_type selection when `game_mode_json` was omitted
  if (scenario.scenario_type == "free_flight") {
    return std::make_unique<FreeFlightGameModeDefinition>();
  }
  if (scenario.scenario_type == "battle_arena") {
    auto bm = std::make_unique<BattleArenaGameModeDefinition>();
    for (const auto& n : graph.nodes()) {
      if (!n.blueprint.has_value()) continue;
      if (n.blueprint->has_capability(visual_design::AssetCapabilityFlags::kProximityTrigger)) {
        bm->pickup_spawners.push_back({n.raw.instance_id, 10.0f});
      } else if (n.blueprint->has_capability(visual_design::AssetCapabilityFlags::kVolumeZone)) {
        bm->capture_zones.push_back({n.raw.instance_id, 1.0f});
      }
    }
    return bm;
  }

  // Lossless migration of legacy `race_v1` flat ordered gate scenarios:
  std::unique_ptr<RaceGameModeDefinition> rm =
      (scenario.scenario_type == "time_trial")
          ? std::unique_ptr<RaceGameModeDefinition>(std::make_unique<TimeTrialGameModeDefinition>())
          : std::make_unique<RaceGameModeDefinition>();

  rm->lap_count = std::max(1, scenario.rules_json.value("lap_count", 3));
  rm->countdown_seconds = std::max(0.0f, scenario.rules_json.value("countdown_seconds", 3.0f));
  if (scenario.rules_json.contains("violation_policy")) {
    rm->violation_policy = violation_policy_from_string(
        scenario.rules_json.value("violation_policy", std::string("time_penalty_continue")));
  }

  struct GateSeqPair {
    int seq;
    std::string id;
  };
  std::vector<GateSeqPair> ordered_gates;
  int fallback_seq = 0;
  for (const auto& n : graph.nodes()) {
    if (n.is_group || !n.blueprint.has_value()) continue;
    if (n.blueprint->has_capability(visual_design::AssetCapabilityFlags::kPortalTraverse)) {
      ordered_gates.push_back({n.raw.sequence_index.value_or(fallback_seq), n.raw.instance_id});
      ++fallback_seq;
    } else if (n.blueprint->has_capability(visual_design::AssetCapabilityFlags::kProximityTrigger)) {
      rm->track_pickups.push_back({n.raw.instance_id, 8.0f});
    } else if (n.blueprint->has_capability(visual_design::AssetCapabilityFlags::kSpawnAnchor)) {
      rm->staging_spawn_ids.push_back(n.raw.instance_id);
    }
  }
  std::sort(ordered_gates.begin(), ordered_gates.end(), [](const auto& a, const auto& b) {
    return a.seq < b.seq;
  });

  if (!ordered_gates.empty()) {
    if (scenario.scenario_type == "race_v1") {
      // Preserve exact legacy v1 lap-end semantics (`[G_0 .. G_{N-1}]` completes lap at G_{N-1} and wraps to G_0)
      rm->legacy_implicit_loop_wrap = true;
      rm->start_passage = {ordered_gates.front().id, PortalDirection::kForward, OrbitReturnHint::kAutoSideOrTop, "Start"};
      for (std::size_t i = 1; i + 1u < ordered_gates.size(); ++i) {
        rm->checkpoint_passages.push_back(
            {ordered_gates[i].id, PortalDirection::kForward, OrbitReturnHint::kAutoSideOrTop, ""});
      }
      rm->finish_passage = {ordered_gates.back().id, PortalDirection::kForward, OrbitReturnHint::kAutoSideOrTop, "Finish"};
    } else {
      // Standard v2 closed circuit: shared Start & Finish portal (`finish_passage == start_passage`)
      rm->legacy_implicit_loop_wrap = false;
      rm->start_passage = {ordered_gates.front().id, PortalDirection::kForward, OrbitReturnHint::kAutoSideOrTop, "Start"};
      for (std::size_t i = 1; i < ordered_gates.size(); ++i) {
        rm->checkpoint_passages.push_back(
            {ordered_gates[i].id, PortalDirection::kForward, OrbitReturnHint::kAutoSideOrTop, ""});
      }
      rm->finish_passage = rm->start_passage;
      rm->finish_passage.passage_label = "Finish";
    }
  }
  return rm;
}

nlohmann::json IGameModeDefinition::list_supported_game_modes_metadata_json() {
  const RaceGameModeDefinition race_def{};
  const TimeTrialGameModeDefinition tt_def{};
  const BattleArenaGameModeDefinition bat_def{};
  const FreeFlightGameModeDefinition ff_def{};

  auto pack = [](const IGameModeDefinition& d) {
    nlohmann::json slots = nlohmann::json::array();
    for (const auto& s : d.role_slot_descriptors()) slots.push_back(s.to_json());
    return nlohmann::json{
        {"mode_type", d.mode_type()},
        {"display_name", d.display_name()},
        {"role_slots", std::move(slots)},
        {"default_config", d.to_json()},
    };
  };

  return nlohmann::json::array({pack(race_def), pack(tt_def), pack(bat_def), pack(ff_def)});
}

}  // namespace ar_fpv::gsd
