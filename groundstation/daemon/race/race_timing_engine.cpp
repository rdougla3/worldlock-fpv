#include "race_timing_engine.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <numbers>

#include <Eigen/Geometry>

#include "sei_codec.hpp"

namespace ar_fpv::gsd {
namespace {

Sophus::SE3d apply_portal_direction(
    const Sophus::SE3d& T_world_gate,
    PortalDirection dir) noexcept {
  if (dir == PortalDirection::kForward) return T_world_gate;
  const Eigen::Quaterniond q_flip(Eigen::AngleAxisd(std::numbers::pi, Eigen::Vector3d::UnitZ()));
  return T_world_gate * Sophus::SE3d(q_flip, Eigen::Vector3d::Zero());
}

bool is_inside_portal_aperture(
    const CanonicalGatePortal& gp,
    double y_local_m,
    double z_local_m,
    double extra_margin_m) noexcept {
  const double hw = std::max(0.05, gp.half_width_m + extra_margin_m);
  const double hh = std::max(0.05, gp.half_height_m + extra_margin_m);
  if (gp.is_ellipse) {
    const double ny = y_local_m / hw;
    const double nz = z_local_m / hh;
    return (ny * ny + nz * nz) <= 1.0;
  }
  return (std::abs(y_local_m) <= hw) && (std::abs(z_local_m) <= hh);
}

visual_design::AmbientExposureProfile parse_exposure_profile(std::string_view s) noexcept {
  return visual_design::exposure_profile_from_string(s);
}

// Evaluates a closed C^1 Catmull-Rom 3D spline loop through all ordered waypoints.
void evaluate_closed_catmull_rom_loop(
    const std::vector<Eigen::Vector3d>& pts,
    double u_norm,  // in [0, N)
    Eigen::Vector3d& out_pos,
    Eigen::Vector3d& out_tan) noexcept {
  const int n = static_cast<int>(pts.size());
  if (n == 0) {
    out_pos = Eigen::Vector3d::Zero();
    out_tan = Eigen::Vector3d::UnitX();
    return;
  }
  if (n == 1) {
    out_pos = pts[0];
    out_tan = Eigen::Vector3d::UnitX();
    return;
  }
  double wrapped = std::fmod(u_norm, static_cast<double>(n));
  if (wrapped < 0.0) wrapped += static_cast<double>(n);
  const int i1 = static_cast<int>(std::floor(wrapped)) % n;
  const double t = wrapped - std::floor(wrapped);
  const int i0 = (i1 + n - 1) % n;
  const int i2 = (i1 + 1) % n;
  const int i3 = (i1 + 2) % n;

  const Eigen::Vector3d& p0 = pts[static_cast<std::size_t>(i0)];
  const Eigen::Vector3d& p1 = pts[static_cast<std::size_t>(i1)];
  const Eigen::Vector3d& p2 = pts[static_cast<std::size_t>(i2)];
  const Eigen::Vector3d& p3 = pts[static_cast<std::size_t>(i3)];

  const double t2 = t * t;
  const double t3 = t2 * t;
  out_pos = 0.5 * ((2.0 * p1) +
                   (-p0 + p2) * t +
                   (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                   (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
  out_tan = 0.5 * ((-p0 + p2) +
                   2.0 * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t +
                   3.0 * (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t2);
  if (out_tan.squaredNorm() > 1e-9) {
    out_tan.normalize();
  } else {
    out_tan = Eigen::Vector3d::UnitX();
  }
}

}  // namespace

RaceTimingEngine::RaceTimingEngine(GroundstationStore& store, FleetAndPilotManager& fleet)
    : store_(store), fleet_(fleet) {}

void RaceTimingEngine::set_event_broadcaster(EventBroadcastFn fn) {
  std::lock_guard<std::mutex> lk(mu_);
  broadcaster_ = std::move(fn);
}

bool RaceTimingEngine::has_active_session() const noexcept {
  std::lock_guard<std::mutex> lk(mu_);
  return active_;
}

bool RaceTimingEngine::start_race_session(
    const std::string& scenario_id,
    const std::vector<SessionParticipantRecord>& participant_assignments,
    const std::string& blackbox_root_dir,
    double countdown_seconds,
    EventSessionRecord* out_session,
    std::string* out_error) {
  if (participant_assignments.empty()) {
    if (out_error != nullptr) *out_error = "At least one drone/pilot assignment is required.";
    return false;
  }
  const auto scen_opt = store_.get_scenario(scenario_id);
  if (!scen_opt.has_value()) {
    if (out_error != nullptr) *out_error = "Scenario not found: " + scenario_id;
    return false;
  }
  const auto arena_opt = store_.get_arena(scen_opt->arena_id);
  if (!arena_opt.has_value()) {
    if (out_error != nullptr) *out_error = "Arena not found: " + scen_opt->arena_id;
    return false;
  }

  const auto defs = store_.list_entity_definitions();
  ResolvedSceneGraph scene_graph = ResolvedSceneGraph::build(scen_opt->entities, defs);
  const auto game_mode = IGameModeDefinition::parse_or_migrate(*scen_opt, scene_graph);
  const auto mode_report = game_mode->validate(scene_graph);
  if (!mode_report.ready_to_launch) {
    if (out_error != nullptr) {
      std::string reason = "Scenario failed game-mode readiness check.";
      for (const auto& iss : mode_report.issues) {
        if (iss.severity == ValidationSeverity::kError) {
          reason = iss.message;
          break;
        }
      }
      *out_error = reason;
    }
    return false;
  }

  const std::string mode_type_str(game_mode->mode_type());
  std::vector<CanonicalGatePortal> portals;
  std::vector<PortalPassageSpec> comp_ordered_passages;
  std::vector<ActivePickupSpawnerState> pickups;
  std::vector<ActiveCaptureZoneState> zones;
  std::vector<VirtualSceneEntity> anim_ents;
  std::vector<Eigen::Vector3d> loop_pts;

  RaceTopology topology = RaceTopology::kClosedCircuit;
  StartTriggerKind start_trigger = StartTriggerKind::kCountdownGantryShutter;
  CourseViolationPolicy violation_policy = CourseViolationPolicy::kTimePenaltyContinue;
  double penalty_s_per_gate = 5.0;
  bool penalize_wrong_way = false;
  int lap_wrap_seq = 0;
  int target_laps = std::max(1, scen_opt->rules_json.value("lap_count", 3));
  int battle_score_limit = 10;
  int initial_ammo = 3;
  Eigen::Vector3f course_neon_hue(0.05f, 0.88f, 1.00f);
  visual_design::AmbientExposureProfile exp_prof =
      visual_design::AmbientExposureProfile::kStandardOutdoor;

  // Populate legacy VirtualSceneEntity list from world-resolved SceneGraph nodes
  int fallback_seq = 0;
  for (const auto& node : scene_graph.nodes()) {
    if (node.is_group || !node.blueprint.has_value()) continue;
    if (node.blueprint->category != "gate") continue;
    VirtualSceneEntity ve{};
    ve.instance_id = node.raw.instance_id;
    ve.sequence_index = node.raw.sequence_index.value_or(fallback_seq++);
    ve.def_id = node.raw.def_id;
    ve.category = node.blueprint->category;
    ve.shape_kind = node.blueprint->shape_kind;
    ve.T_world_entity_enu = node.T_world_enu;
    ve.half_width_m = node.collider.half_width_m;
    ve.half_height_m = node.collider.half_height_m;
    ve.animation = node.resolved_animation;
    anim_ents.push_back(std::move(ve));
  }

  auto register_pickup_binding = [&](const TrackPickupBinding& b) {
    const auto* pn = scene_graph.find_node(b.node_id);
    if (pn == nullptr || pn->is_group || !pn->blueprint.has_value()) return;
    ActivePickupSpawnerState ps{};
    ps.node_id = pn->raw.instance_id;
    ps.def_id = pn->raw.def_id;
    ps.center_enu_m = pn->T_world_enu.translation();
    ps.radius_m = std::max(0.45, static_cast<double>(pn->collider.radius_m));
    ps.cooldown_s = std::max(0.5, static_cast<double>(b.cooldown_s));
    pickups.push_back(std::move(ps));
  };

  if (const auto* rm = dynamic_cast<const RaceGameModeDefinition*>(game_mode.get());
      rm != nullptr) {
    topology = rm->topology;
    start_trigger = rm->start_trigger;
    violation_policy = rm->violation_policy;
    penalty_s_per_gate = std::max(0.0, static_cast<double>(rm->penalty_seconds_per_skipped_gate));
    penalize_wrong_way = rm->penalize_wrong_way_traversal;
    lap_wrap_seq = rm->lap_wrap_target_passage_index();
    target_laps = std::max(1, rm->lap_count);
    course_neon_hue = rm->course_neon_hue_rgb;
    exp_prof = parse_exposure_profile(rm->exposure_profile);

    comp_ordered_passages = rm->expanded_passages();
    for (std::size_t i = 0; i < comp_ordered_passages.size(); ++i) {
      const auto& ps = comp_ordered_passages[i];
      const auto* gn = scene_graph.find_node(ps.gate_node_id);
      if (gn == nullptr) continue;

      const Sophus::SE3d T_portal = apply_portal_direction(gn->T_world_enu, ps.direction);
      CanonicalGatePortal gp{};
      gp.sequence_index = static_cast<int>(i);
      gp.instance_id = gn->raw.instance_id;
      gp.label = !ps.passage_label.empty()
                     ? ps.passage_label
                     : (gn->raw.label.empty() ? ("Gate " + std::to_string(i + 1)) : gn->raw.label);
      gp.direction = ps.direction;
      gp.orbit_hint = ps.orbit_hint;
      gp.is_ellipse =
          (gn->collider.kind == visual_design::ColliderShapeKind::kOrientedPortalEllipse);
      gp.T_world_gate_enu = T_portal;
      gp.T_gate_from_world = T_portal.inverse();
      gp.half_width_m = static_cast<double>(gn->collider.half_width_m);
      gp.half_height_m = static_cast<double>(gn->collider.half_height_m);
      gp.clearance_margin_m = static_cast<double>(gn->collider.clearance_margin_m);
      portals.push_back(std::move(gp));
    }

    if (portals.empty()) {
      if (out_error != nullptr) *out_error = "Race scenario requires at least a Start and Finish portal.";
      return false;
    }

    for (const auto& pk : rm->track_pickups) register_pickup_binding(pk);

    loop_pts = rm->build_course_spline_enu(scene_graph);
    if (loop_pts.size() >= 2u && (loop_pts.back() - loop_pts.front()).norm() < 1e-3) {
      loop_pts.pop_back();
    }
  } else if (const auto* bm = dynamic_cast<const BattleArenaGameModeDefinition*>(game_mode.get());
             bm != nullptr) {
    battle_score_limit = std::max(1, bm->score_limit);
    initial_ammo = std::max(0, bm->initial_ammo);
    target_laps = 1;
    for (const auto& pk : bm->pickup_spawners) register_pickup_binding(pk);
    for (const auto& cz : bm->capture_zones) {
      const auto* zn = scene_graph.find_node(cz.node_id);
      if (zn == nullptr || zn->is_group) continue;
      ActiveCaptureZoneState zs{};
      zs.node_id = zn->raw.instance_id;
      zs.base_enu_m = zn->T_world_enu.translation();
      zs.radius_m = std::max(1.0, static_cast<double>(zn->collider.radius_m));
      zs.height_m = std::max(1.0, static_cast<double>(zn->collider.height_m));
      zs.points_per_second = std::max(0.1, static_cast<double>(cz.points_per_second));
      zones.push_back(std::move(zs));
    }
    // Smooth SITL patrol orbit visiting zones/pickups
    for (int k = 0; k < 16; ++k) {
      const double a = (2.0 * std::numbers::pi * static_cast<double>(k)) / 16.0;
      loop_pts.emplace_back(14.0 * std::cos(a), 14.0 * std::sin(a), 3.2 + 0.8 * std::sin(2.0 * a));
    }
  } else {
    // Free Flight Sandbox: any placed portal or pickup is interactively active without lap rules!
    if (const auto* ffm = dynamic_cast<const FreeFlightGameModeDefinition*>(game_mode.get());
        ffm != nullptr) {
      course_neon_hue = ffm->sandbox_neon_hue_rgb;
    }
    int seq = 0;
    for (const auto& node : scene_graph.nodes()) {
      if (node.is_group || !node.blueprint.has_value()) continue;
      if (node.blueprint->has_capability(visual_design::AssetCapabilityFlags::kPortalTraverse)) {
        CanonicalGatePortal gp{};
        gp.sequence_index = seq++;
        gp.instance_id = node.raw.instance_id;
        gp.label = node.raw.label;
        gp.is_ellipse =
            (node.collider.kind == visual_design::ColliderShapeKind::kOrientedPortalEllipse);
        gp.T_world_gate_enu = node.T_world_enu;
        gp.T_gate_from_world = node.T_world_enu.inverse();
        gp.half_width_m = static_cast<double>(node.collider.half_width_m);
        gp.half_height_m = static_cast<double>(node.collider.half_height_m);
        gp.clearance_margin_m = static_cast<double>(node.collider.clearance_margin_m);
        portals.push_back(std::move(gp));
      } else if (node.blueprint->has_capability(
                     visual_design::AssetCapabilityFlags::kProximityTrigger)) {
        register_pickup_binding({node.raw.instance_id, 8.0f});
      }
    }
    for (int k = 0; k < 16; ++k) {
      const double a = (2.0 * std::numbers::pi * static_cast<double>(k)) / 16.0;
      loop_pts.emplace_back(12.0 * std::cos(a), 12.0 * std::sin(a), 2.8);
    }
  }

  if (has_active_session()) {
    stop_or_abort_session(true);
  }

  const auto settings = store_.get_station_settings();
  EventSessionRecord sess{};
  sess.scenario_id = scen_opt->scenario_id;
  sess.arena_id = arena_opt->arena_id;
  sess.backend_mode = settings.backend_mode;
  sess.state = (countdown_seconds > 0.05) ? "countdown" : "active";
  sess.participants = participant_assignments;
  for (auto& p : sess.participants) {
    p.status = (countdown_seconds > 0.05) ? "ready" : "racing";
    p.penalty_time_us = 0;
    p.violation_count = 0;
  }

  if (!store_.create_event_session(sess, out_error)) {
    return false;
  }

  std::vector<ParticipantBlackboxSpec> bb_specs;
  std::unordered_map<std::string, ParticipantLiveRaceState> racers;
  int idx = 0;
  for (const auto& p : sess.participants) {
    const auto d_opt = store_.get_drone(p.drone_id);
    const auto pil_opt = store_.get_pilot(p.pilot_id);
    ParticipantBlackboxSpec bbs{};
    bbs.participant_id = p.participant_id;
    bbs.drone_id = p.drone_id;
    bbs.drone_callsign = d_opt.has_value() ? d_opt->callsign : p.drone_id;
    bbs.pilot_id = p.pilot_id;
    bbs.pilot_callsign = pil_opt.has_value() ? pil_opt->callsign : "PILOT";
    bbs.radio_id = p.radio_id;
    bb_specs.push_back(bbs);

    ParticipantLiveRaceState rs{};
    rs.record = p;
    rs.drone_callsign = bbs.drone_callsign;
    rs.pilot_callsign = bbs.pilot_callsign;
    rs.ammo_remaining = initial_ammo;
    if (pil_opt.has_value()) {
      rs.pilot_color_hex = pil_opt->accent_color_hex;
      rs.sitl_cruise_speed_mps =
          17.5 + std::clamp((pil_opt->roll_rates.max_rate_deg_s - 450.0) * 0.035, 0.0, 6.0);
    } else {
      rs.sitl_cruise_speed_mps = 19.0 - idx * 1.1;
    }
    rs.sitl_lateral_bias_m = (idx % 2 == 0 ? 1.0 : -1.0) * (0.22 * ((idx + 1) / 2));
    rs.sitl_spline_s = -0.18 * static_cast<double>(idx);
    racers[p.drone_id] = std::move(rs);

    fleet_.set_drone_armed_and_mode(p.drone_id, true, true, "ACRO_RACE");
    ++idx;
  }

  std::string bb_dir;
  if (!blackbox_.start_session(
          blackbox_root_dir, sess, *arena_opt, *scen_opt, bb_specs, &bb_dir, out_error)) {
    return false;
  }
  sess.blackbox_dir = bb_dir;

  double loop_len = 0.0;
  for (std::size_t i = 0; i < loop_pts.size(); ++i) {
    loop_len += (loop_pts[(i + 1) % loop_pts.size()] - loop_pts[i]).norm();
  }

  EventBroadcastFn bcast;
  {
    std::lock_guard<std::mutex> lk(mu_);
    active_mode_type_ = mode_type_str;
    session_ = sess;
    arena_ = *arena_opt;
    scenario_ = *scen_opt;
    race_topology_ = topology;
    start_trigger_ = start_trigger;
    violation_policy_ = violation_policy;
    penalty_seconds_per_skipped_gate_ = penalty_s_per_gate;
    penalize_wrong_way_traversal_ = penalize_wrong_way;
    lap_wrap_target_seq_ = lap_wrap_seq;
    target_laps_ = target_laps;
    battle_score_limit_ = battle_score_limit;
    countdown_remaining_s_ = std::max(0.0, countdown_seconds);
    race_go_steady_us_ = 0;
    finished_count_ = 0;
    portals_ = std::move(portals);
    active_pickups_ = std::move(pickups);
    active_zones_ = std::move(zones);
    animated_entities_ = std::move(anim_ents);
    sitl_loop_waypoints_enu_ = std::move(loop_pts);
    sitl_loop_length_m_ = std::max(10.0, loop_len);
    racers_by_drone_ = std::move(racers);
    live_splits_.clear();
    live_laps_.clear();
    active_ = true;
    bcast = broadcaster_;
  }

  if (comp_pool_ != nullptr) {
    comp_pool_->clear_sessions();
    if (!arena_opt->scanned_glb_path.empty() &&
        std::filesystem::exists(arena_opt->scanned_glb_path)) {
      comp_pool_->load_arena_occlusion_glb(arena_opt->scanned_glb_path, nullptr);
    }
    const nlohmann::json pg_json =
        scen_opt->rules_json.contains("peer_graphics")
            ? scen_opt->rules_json["peer_graphics"]
            : nlohmann::json::object();
    const PeerGraphicsConfig peer_cfg =
        PeerGraphicsConfig::from_json(pg_json, sess.participants.size() >= 2u);
    int p_idx = 0;
    for (const auto& p : sess.participants) {
      const auto pil_opt = store_.get_pilot(p.pilot_id);
      const std::string hex = pil_opt.has_value() ? pil_opt->accent_color_hex
                                                  : ((p_idx % 2 == 0) ? "#f226d9" : "#14f1d9");
      const BeaconColorPreset preset =
          (p_idx % 2 == 0) ? BeaconColorPreset::electric_magenta()
                           : BeaconColorPreset::electric_cyan();
      comp_pool_->register_participant_appearance(p.drone_id, hex, preset, 0);
      ++p_idx;
    }
    for (const auto& p : sess.participants) {
      comp_pool_->configure_drone_session(p.drone_id, p.drm_connector, animated_entities_, peer_cfg);
    }
    comp_pool_->configure_worldlock_scene_graph(
        std::move(scene_graph), std::move(comp_ordered_passages), course_neon_hue, exp_prof);
  }

  if (out_session != nullptr) *out_session = sess;
  if (bcast) bcast("race_session_started", snapshot_live_race_state());
  return true;
}

void RaceTimingEngine::ingest_drone_pose_sample(
    const std::string& drone_id,
    std::uint64_t host_steady_us,
    const FramePoseHeader& pose_header,
    bool has_valid_sei,
    int coasted_frames,
    double vk_decode_ms,
    double vulkan_gpu_ms,
    std::span<const std::uint8_t> optional_annex_b_au) {
  std::vector<nlohmann::json> events_to_broadcast;
  EventBroadcastFn bcast;

  {
    std::lock_guard<std::mutex> lk(mu_);
    if (!active_) return;
    auto it = racers_by_drone_.find(drone_id);
    if (it == racers_by_drone_.end()) return;
    auto& rs = it->second;
    bcast = broadcaster_;

    if (!optional_annex_b_au.empty()) {
      blackbox_.append_video_sei_access_unit(rs.record.participant_id, optional_annex_b_au);
    }
    FrameTelemetryRecord ft{};
    ft.frame_idx = pose_header.frame_id;
    ft.host_rx_steady_us = host_steady_us;
    ft.pose_header = pose_header;
    ft.has_valid_sei = has_valid_sei;
    ft.coasted_frames = coasted_frames;
    ft.vk_decode_ms = vk_decode_ms;
    ft.vulkan_gpu_ms = vulkan_gpu_ms;
    blackbox_.append_frame_telemetry(rs.record.participant_id, ft);

    const Eigen::Vector3d curr_pos(
        pose_header.T_world_body.translation_enu_m[0],
        pose_header.T_world_body.translation_enu_m[1],
        pose_header.T_world_body.translation_enu_m[2]);

    if (comp_pool_ != nullptr && has_valid_sei) {
      StampedPoseState sp{};
      sp.t_us = (pose_header.t_exp_mid_us > 0) ? pose_header.t_exp_mid_us : host_steady_us;
      sp.T_world_cam = FramePoseHeader::from_wire_pose(pose_header.T_world_cam);
      sp.T_world_body = FramePoseHeader::from_wire_pose(pose_header.T_world_body);
      sp.omega_cam_rdf = Eigen::Vector3d(
          pose_header.omega_cam_rdf[0], pose_header.omega_cam_rdf[1], pose_header.omega_cam_rdf[2]);
      if (rs.has_prev_pose && sp.t_us > rs.prev_exp_mid_us) {
        const double v_dt = static_cast<double>(sp.t_us - rs.prev_exp_mid_us) * 1e-6;
        if (v_dt > 1e-5) {
          sp.v_world_enu = (curr_pos - rs.prev_pos_enu_m) / v_dt;
        }
      }
      sp.pos_std_m = pose_header.pos_std_m;
      sp.att_std_rad = pose_header.att_std_rad;
      sp.flags = pose_header.flags;
      comp_pool_->broadcast_drone_pose_state(drone_id, sp);
    }

    if (session_.state != "active") {
      rs.prev_pos_enu_m = curr_pos;
      rs.prev_steady_us = host_steady_us;
      rs.prev_exp_mid_us = pose_header.t_exp_mid_us;
      rs.has_prev_pose = true;
      return;
    }

    if (race_go_steady_us_ == 0) {
      race_go_steady_us_ = host_steady_us;
      store_.update_event_session_state(session_.session_id, "active", race_go_steady_us_, 0);
      for (auto& [did, r_item] : racers_by_drone_) {
        r_item.last_split_anchor_steady_us = race_go_steady_us_;
        r_item.current_lap_start_steady_us = race_go_steady_us_;
        r_item.record.status = "racing";
      }
    }

    if (!rs.has_prev_pose) {
      rs.prev_pos_enu_m = curr_pos;
      rs.prev_steady_us = host_steady_us;
      rs.prev_exp_mid_us = pose_header.t_exp_mid_us;
      rs.has_prev_pose = true;
      return;
    }

    const double dt_s =
        (host_steady_us > rs.prev_steady_us)
            ? static_cast<double>(host_steady_us - rs.prev_steady_us) * 1e-6
            : (1.0 / 120.0);
    const double speed_mps =
        (dt_s > 1e-6) ? ((curr_pos - rs.prev_pos_enu_m).norm() / dt_s) : 0.0;
    rs.current_speed_mps = speed_mps;
    rs.lap_speed_accum += speed_mps;
    ++rs.lap_speed_samples;
    const double wx = pose_header.omega_cam_rdf[0];
    const double wy = pose_header.omega_cam_rdf[1];
    const double wz = pose_header.omega_cam_rdf[2];
    rs.lap_peak_omega_deg_s = std::max(
        rs.lap_peak_omega_deg_s,
        std::sqrt(wx * wx + wy * wy + wz * wz) * (180.0 / std::numbers::pi));

    auto finalize_session_if_all_done = [&](std::uint64_t end_steady_us) {
      bool all_done = true;
      for (const auto& [did, item] : racers_by_drone_) {
        if (item.record.status == "racing" || item.record.status == "ready") {
          all_done = false;
          break;
        }
      }
      if (all_done) {
        session_.state = "completed";
        session_.ended_at_us = end_steady_us;
        store_.update_event_session_state(
            session_.session_id, "completed", race_go_steady_us_, session_.ended_at_us);
        auto arts = blackbox_.finalize_session();
        for (auto& a : arts) store_.insert_blackbox_artifact(a);
        active_ = false;
        events_to_broadcast.push_back({
            {"type", "race_completed"},
            {"session_id", session_.session_id},
        });
      }
    };

    // ---------------- Proximity Pickup Spawners (All Modes) ----------------
    if (rs.record.status == "racing") {
      for (auto& pk : active_pickups_) {
        if (host_steady_us < pk.available_at_steady_us) {
          if (comp_pool_ != nullptr) {
            const double total_cd_us = pk.cooldown_s * 1e6;
            const double rem_us = static_cast<double>(pk.available_at_steady_us - host_steady_us);
            const float prog = static_cast<float>(
                std::clamp(1.0 - (rem_us / std::max(1.0, total_cd_us)), 0.0, 1.0));
            comp_pool_->set_pickup_runtime_state(
                pk.node_id,
                visual_design::PickupLifecycleState::kCooldownRespawning,
                prog,
                pk.last_event_steady_us);
          }
          continue;
        }
        if (comp_pool_ != nullptr && pk.available_at_steady_us > 0) {
          comp_pool_->set_pickup_runtime_state(
              pk.node_id, visual_design::PickupLifecycleState::kAvailable, 1.0f, pk.available_at_steady_us);
        }
        if ((curr_pos - pk.center_enu_m).norm() <= pk.radius_m) {
          const auto cd_us = static_cast<std::uint64_t>(std::llround(pk.cooldown_s * 1e6));
          pk.last_event_steady_us = host_steady_us;
          pk.available_at_steady_us = host_steady_us + cd_us;
          if (pk.def_id == "pickup.ordnance_charge" || pk.def_id == "pickup.combat_ordnance") {
            rs.ammo_remaining += 2;
          }
          if (comp_pool_ != nullptr) {
            comp_pool_->set_pickup_runtime_state(
                pk.node_id,
                visual_design::PickupLifecycleState::kCooldownRespawning,
                0.0f,
                host_steady_us);
          }
          nlohmann::json pev = {
              {"type", "pickup_collected"},
              {"participant_id", rs.record.participant_id},
              {"drone_id", drone_id},
              {"node_id", pk.node_id},
              {"def_id", pk.def_id},
              {"cooldown_s", pk.cooldown_s},
              {"t_steady_us", host_steady_us},
          };
          blackbox_.append_race_event(rs.record.participant_id, pev);
          events_to_broadcast.push_back(std::move(pev));
        }
      }
    }

    // ---------------- Mode Execution ----------------
    if (rs.record.status == "racing" && active_mode_type_ == "free_flight") {
      for (const auto& gp : portals_) {
        const Eigen::Vector3d p0 = gp.T_gate_from_world * rs.prev_pos_enu_m;
        const Eigen::Vector3d p1 = gp.T_gate_from_world * curr_pos;
        const bool crossed = (p0.x() <= 0.0 && p1.x() > 0.0) || (p0.x() > 0.0 && p1.x() <= 0.0);
        if (!crossed) continue;
        const double denom = std::abs(p1.x() - p0.x());
        const double alpha = (denom > 1e-9) ? std::clamp(std::abs(p0.x()) / denom, 0.0, 1.0) : 0.0;
        const Eigen::Vector3d p_cross = p0 + alpha * (p1 - p0);
        const bool debounced =
            (rs.last_crossing_steady_us == 0) ||
            (host_steady_us >= rs.last_crossing_steady_us + 180000ULL);
        if (debounced &&
            is_inside_portal_aperture(gp, p_cross.y(), p_cross.z(), gp.clearance_margin_m)) {
          rs.last_crossing_steady_us = host_steady_us;
          nlohmann::json fev = {
              {"type", "free_flight_portal_pass"},
              {"participant_id", rs.record.participant_id},
              {"drone_id", drone_id},
              {"gate_node_id", gp.instance_id},
              {"direction", (p1.x() > p0.x()) ? "forward" : "reverse"},
              {"speed_mps", speed_mps},
              {"t_steady_us", host_steady_us},
          };
          blackbox_.append_race_event(rs.record.participant_id, fev);
          events_to_broadcast.push_back(std::move(fev));
          break;
        }
      }
    } else if (rs.record.status == "racing" && active_mode_type_ == "battle_arena") {
      for (const auto& zs : active_zones_) {
        const double d_xy = (curr_pos.head<2>() - zs.base_enu_m.head<2>()).norm();
        const bool in_z =
            (curr_pos.z() >= zs.base_enu_m.z() - 0.5) &&
            (curr_pos.z() <= zs.base_enu_m.z() + zs.height_m);
        if (d_xy <= zs.radius_m && in_z) {
          rs.battle_score += zs.points_per_second * dt_s;
          if (comp_pool_ != nullptr) {
            const float prog = static_cast<float>(
                std::clamp(rs.battle_score / std::max(1, battle_score_limit_), 0.0, 1.0));
            comp_pool_->set_zone_runtime_state(zs.node_id, prog, false);
          }
          if (rs.battle_score >= static_cast<double>(battle_score_limit_)) {
            rs.record.status = "finished";
            rs.record.finish_rank = ++finished_count_;
            rs.record.total_race_time_us = host_steady_us - race_go_steady_us_;
            store_.update_participant_progress(rs.record);
            fleet_.set_drone_armed_and_mode(drone_id, false, false, "STANDBY");
            nlohmann::json bev = {
                {"type", "battle_victory"},
                {"participant_id", rs.record.participant_id},
                {"drone_id", drone_id},
                {"battle_score", rs.battle_score},
                {"t_steady_us", host_steady_us},
            };
            blackbox_.append_race_event(rs.record.participant_id, bev);
            events_to_broadcast.push_back(std::move(bev));
            finalize_session_if_all_done(host_steady_us);
            break;
          }
        }
      }
    } else if (rs.record.status == "racing" && !portals_.empty()) {
      // ---------------- Polymorphic Race & Time Trial Execution ----------------
      rs.current_lap_elapsed_us =
          (host_steady_us >= rs.current_lap_start_steady_us)
              ? (host_steady_us - rs.current_lap_start_steady_us + rs.current_lap_penalty_us)
              : rs.current_lap_penalty_us;

      const int num_gates = static_cast<int>(portals_.size());
      const auto& target_gate = portals_[static_cast<std::size_t>(rs.next_gate_seq)];
      const Eigen::Vector3d p0 = target_gate.T_gate_from_world * rs.prev_pos_enu_m;
      const Eigen::Vector3d p1 = target_gate.T_gate_from_world * curr_pos;

      // Update spatial excursion re-arming latch when consecutive passages share a physical gate!
      if (!rs.next_passage_armed) {
        if (rs.rearm_same_dir) {
          if (!is_inside_portal_aperture(target_gate, p0.y(), p0.z(), 0.0) ||
              !is_inside_portal_aperture(target_gate, p1.y(), p1.z(), 0.0)) {
            rs.rearm_outside_aperture_seen = true;
          }
          if (rs.rearm_outside_aperture_seen && p0.x() <= 0.0) {
            rs.next_passage_armed = true;
          }
        } else {
          // Opposite-direction 180-deg turnaround: require >= 0.35 m exit clearance before re-entry
          if (p0.x() <= -0.35) {
            rs.next_passage_armed = true;
          }
        }
      }

      auto sync_next_passage_arm_state = [&](int cleared_seq, int next_seq) {
        if (rs.record.status != "racing" || portals_.empty()) return;
        const auto& cleared_gp = portals_[static_cast<std::size_t>(cleared_seq)];
        const auto& next_gp = portals_[static_cast<std::size_t>(next_seq)];
        if (next_gp.instance_id == cleared_gp.instance_id) {
          rs.next_passage_armed = false;
          rs.rearm_same_dir = (next_gp.direction == cleared_gp.direction);
          rs.rearm_outside_aperture_seen = false;
        } else {
          rs.next_passage_armed = true;
          rs.rearm_outside_aperture_seen = true;
        }
      };

      auto commit_passage_advance = [&](const CanonicalGatePortal& crossed_gate,
                                        std::uint64_t t_cross_steady,
                                        std::uint64_t t_cross_exp,
                                        const Eigen::Vector3d& p_cross) {
        rs.last_crossing_steady_us = t_cross_steady;
        if (crossed_gate.sequence_index == 0 &&
            ((start_trigger_ == StartTriggerKind::kFlyingStartOnCross && rs.current_lap == 1) ||
             rs.lap_restart_on_start_cross)) {
          rs.current_lap_start_steady_us = t_cross_steady;
          rs.lap_restart_on_start_cross = false;
        }

        const std::uint64_t split_us =
            (t_cross_steady >= rs.last_split_anchor_steady_us)
                ? (t_cross_steady - rs.last_split_anchor_steady_us)
                : 0ULL;
        rs.last_split_anchor_steady_us = t_cross_steady;
        rs.last_split_duration_us = split_us;

        RaceGateSplitRecord sp{};
        sp.session_id = session_.session_id;
        sp.participant_id = rs.record.participant_id;
        sp.pilot_id = rs.record.pilot_id;
        sp.drone_id = drone_id;
        sp.lap_number = rs.current_lap;
        sp.from_gate_seq = rs.last_cleared_gate_seq;
        sp.to_gate_seq = crossed_gate.sequence_index;
        sp.t_cross_steady_us = t_cross_steady;
        sp.t_exp_mid_us = t_cross_exp;
        sp.split_duration_us = split_us;
        sp.crossing_speed_mps = speed_mps;
        sp.portal_offset_y_m = p_cross.y();
        sp.portal_offset_z_m = p_cross.z();
        store_.insert_race_gate_split(sp);
        live_splits_.push_back(sp);

        nlohmann::json split_ev = {
            {"type", "gate_split"},
            {"split", to_json_dto(sp)},
            {"gate_node_id", crossed_gate.instance_id},
            {"direction", portal_direction_to_string(crossed_gate.direction)},
            {"drone_callsign", rs.drone_callsign},
            {"pilot_callsign", rs.pilot_callsign},
        };
        blackbox_.append_race_event(rs.record.participant_id, split_ev);
        events_to_broadcast.push_back(std::move(split_ev));

        rs.last_cleared_gate_seq = crossed_gate.sequence_index;
        if (crossed_gate.sequence_index + 1 >= num_gates) {
          const std::uint64_t raw_lap_us =
              (t_cross_steady >= rs.current_lap_start_steady_us)
                  ? (t_cross_steady - rs.current_lap_start_steady_us)
                  : split_us;
          const std::uint64_t lap_us = raw_lap_us + rs.current_lap_penalty_us;

          RaceLapRecord lap{};
          lap.session_id = session_.session_id;
          lap.participant_id = rs.record.participant_id;
          lap.pilot_id = rs.record.pilot_id;
          lap.drone_id = drone_id;
          lap.lap_number = rs.current_lap;
          lap.lap_duration_us = lap_us;
          lap.is_clean_lap = rs.current_lap_clean;
          lap.mean_speed_mps =
              rs.lap_speed_samples > 0
                  ? (rs.lap_speed_accum / static_cast<double>(rs.lap_speed_samples))
                  : speed_mps;
          lap.peak_omega_deg_s = rs.lap_peak_omega_deg_s;
          lap.peak_accel_g = rs.lap_peak_accel_g;
          store_.insert_race_lap(lap);
          live_laps_.push_back(lap);

          rs.record.laps_completed = rs.current_lap;
          if (rs.record.best_lap_time_us == 0 || lap_us < rs.record.best_lap_time_us) {
            rs.record.best_lap_time_us = lap_us;
          }
          rs.record.total_race_time_us =
              (t_cross_steady >= race_go_steady_us_ ? (t_cross_steady - race_go_steady_us_) : 0ULL) +
              rs.record.penalty_time_us;

          nlohmann::json lap_ev = {
              {"type", "lap_completed"},
              {"lap", to_json_dto(lap)},
              {"lap_penalty_ms", static_cast<double>(rs.current_lap_penalty_us) * 1e-3},
              {"drone_callsign", rs.drone_callsign},
              {"pilot_callsign", rs.pilot_callsign},
          };
          blackbox_.append_race_event(rs.record.participant_id, lap_ev);
          events_to_broadcast.push_back(std::move(lap_ev));

          rs.lap_speed_accum = 0.0;
          rs.lap_speed_samples = 0;
          rs.lap_peak_omega_deg_s = 0.0;
          rs.current_lap_penalty_us = 0;
          rs.current_lap_clean = true;
          rs.current_lap_start_steady_us = t_cross_steady;

          if (rs.record.laps_completed >= target_laps_) {
            rs.record.status = "finished";
            rs.record.finish_rank = ++finished_count_;
            fleet_.set_drone_armed_and_mode(drone_id, false, false, "STANDBY");
          } else {
            ++rs.current_lap;
            rs.next_gate_seq = std::clamp(lap_wrap_target_seq_, 0, num_gates - 1);
            sync_next_passage_arm_state(crossed_gate.sequence_index, rs.next_gate_seq);
          }
          store_.update_participant_progress(rs.record);
        } else {
          rs.next_gate_seq = crossed_gate.sequence_index + 1;
          sync_next_passage_arm_state(crossed_gate.sequence_index, rs.next_gate_seq);
          store_.update_participant_progress(rs.record);
        }

        if (comp_pool_ != nullptr) {
          comp_pool_->update_drone_target_gate(
              drone_id, rs.next_gate_seq, rs.last_cleared_gate_seq);
        }
        recompute_live_standings_locked(t_cross_steady);
        finalize_session_if_all_done(t_cross_steady);
      };

      // 1. Check wrong-way backward traversal (+X -> -X inside aperture)
      bool handled_step = false;
      if (p0.x() > 0.0 && p1.x() <= 0.0) {
        const double alpha_bw = p0.x() / std::max(1e-9, p0.x() - p1.x());
        const Eigen::Vector3d pc_bw = p0 + alpha_bw * (p1 - p0);
        if (is_inside_portal_aperture(target_gate, pc_bw.y(), pc_bw.z(), 0.0)) {
          nlohmann::json ev = {
              {"type", "wrong_way_gate"},
              {"participant_id", rs.record.participant_id},
              {"drone_id", drone_id},
              {"gate_seq", target_gate.sequence_index},
              {"t_steady_us", host_steady_us},
          };
          blackbox_.append_race_event(rs.record.participant_id, ev);
          events_to_broadcast.push_back(std::move(ev));

          if (penalize_wrong_way_traversal_) {
            ++rs.record.violation_count;
            rs.current_lap_clean = false;
            std::uint64_t pen_added_us = 0;
            if (violation_policy_ == CourseViolationPolicy::kTimePenaltyContinue) {
              pen_added_us = static_cast<std::uint64_t>(
                  std::llround(penalty_seconds_per_skipped_gate_ * 1e6));
              rs.record.penalty_time_us += pen_added_us;
              rs.current_lap_penalty_us += pen_added_us;
            } else if (violation_policy_ == CourseViolationPolicy::kKillLapProceedToStart) {
              rs.next_gate_seq = 0;
              rs.last_cleared_gate_seq = -1;
              rs.current_lap_penalty_us = 0;
              rs.current_lap_clean = true;
              rs.lap_restart_on_start_cross = true;
              sync_next_passage_arm_state(target_gate.sequence_index, 0);
            } else if (violation_policy_ == CourseViolationPolicy::kDisqualifyDnf) {
              rs.record.status = "dnf";
              fleet_.set_drone_armed_and_mode(drone_id, false, false, "STANDBY");
            }
            store_.update_participant_progress(rs.record);
            nlohmann::json vev = {
                {"type", "course_violation"},
                {"reason", "wrong_way_traversal"},
                {"policy", violation_policy_to_string(violation_policy_)},
                {"participant_id", rs.record.participant_id},
                {"drone_id", drone_id},
                {"expected_gate_seq", target_gate.sequence_index},
                {"crossed_gate_seq", target_gate.sequence_index},
                {"skipped_gates", 1},
                {"penalty_added_ms", static_cast<double>(pen_added_us) * 1e-3},
                {"t_steady_us", host_steady_us},
            };
            blackbox_.append_race_event(rs.record.participant_id, vev);
            events_to_broadcast.push_back(std::move(vev));
            finalize_session_if_all_done(host_steady_us);
            handled_step = true;
          }
        }
      }

      // 2. Check valid forward portal traversal (-X -> +X inside canonical fair aperture)
      if (!handled_step && rs.next_passage_armed && p0.x() <= 0.0 && p1.x() > 0.0) {
        const double denom = p1.x() - p0.x();
        const double alpha = (denom > 1e-9) ? std::clamp(-p0.x() / denom, 0.0, 1.0) : 0.0;
        const Eigen::Vector3d p_cross = p0 + alpha * (p1 - p0);
        const bool inside_aperture = is_inside_portal_aperture(
            target_gate, p_cross.y(), p_cross.z(), target_gate.clearance_margin_m);

        const std::uint64_t t_cross_steady =
            rs.prev_steady_us +
            static_cast<std::uint64_t>(std::llround(
                alpha * static_cast<double>(host_steady_us - rs.prev_steady_us)));
        const std::uint64_t t_cross_exp =
            rs.prev_exp_mid_us +
            static_cast<std::uint64_t>(std::llround(
                alpha * static_cast<double>(
                            pose_header.t_exp_mid_us >= rs.prev_exp_mid_us
                                ? (pose_header.t_exp_mid_us - rs.prev_exp_mid_us)
                                : 0ULL)));

        const bool debounced =
            (rs.last_crossing_steady_us == 0) ||
            (t_cross_steady >= rs.last_crossing_steady_us + 180000ULL);

        if (inside_aperture && debounced) {
          commit_passage_advance(target_gate, t_cross_steady, t_cross_exp, p_cross);
          handled_step = true;
        }
      }

      // 3. Out-of-order / skipped-passage detection & `CourseViolationPolicy` enforcement
      if (!handled_step && rs.record.status == "racing") {
        for (int seq = rs.next_gate_seq + 1; seq < num_gates; ++seq) {
          const auto& cand = portals_[static_cast<std::size_t>(seq)];
          // Never treat an un-orbited duplicate of the current target gate as a downstream skip!
          if (cand.instance_id == target_gate.instance_id &&
              cand.direction == target_gate.direction) {
            continue;
          }
          const Eigen::Vector3d q0 = cand.T_gate_from_world * rs.prev_pos_enu_m;
          const Eigen::Vector3d q1 = cand.T_gate_from_world * curr_pos;
          if (!(q0.x() <= 0.0 && q1.x() > 0.0)) continue;

          const double denom = q1.x() - q0.x();
          const double alpha = (denom > 1e-9) ? std::clamp(-q0.x() / denom, 0.0, 1.0) : 0.0;
          const Eigen::Vector3d q_cross = q0 + alpha * (q1 - q0);
          if (!is_inside_portal_aperture(
                  cand, q_cross.y(), q_cross.z(), cand.clearance_margin_m)) {
            continue;
          }

          const std::uint64_t t_cross_steady =
              rs.prev_steady_us +
              static_cast<std::uint64_t>(std::llround(
                  alpha * static_cast<double>(host_steady_us - rs.prev_steady_us)));
          const std::uint64_t t_cross_exp =
              rs.prev_exp_mid_us +
              static_cast<std::uint64_t>(std::llround(
                  alpha * static_cast<double>(
                              pose_header.t_exp_mid_us >= rs.prev_exp_mid_us
                                  ? (pose_header.t_exp_mid_us - rs.prev_exp_mid_us)
                                  : 0ULL)));
          const bool debounced =
              (rs.last_crossing_steady_us == 0) ||
              (t_cross_steady >= rs.last_crossing_steady_us + 180000ULL);
          if (!debounced) continue;

          const int expected_seq = rs.next_gate_seq;
          const int skipped_count = seq - expected_seq;
          rs.record.violation_count += skipped_count;
          rs.last_crossing_steady_us = t_cross_steady;

          std::uint64_t pen_added_us = 0;
          if (violation_policy_ == CourseViolationPolicy::kCasualNoPenalty) {
            rs.current_lap_clean = false;
          } else if (violation_policy_ == CourseViolationPolicy::kTimePenaltyContinue) {
            pen_added_us = static_cast<std::uint64_t>(std::llround(
                static_cast<double>(skipped_count) * penalty_seconds_per_skipped_gate_ * 1e6));
            rs.record.penalty_time_us += pen_added_us;
            rs.current_lap_penalty_us += pen_added_us;
            rs.current_lap_clean = false;
          }

          nlohmann::json vev = {
              {"type", "course_violation"},
              {"reason", "skipped_passage"},
              {"policy", violation_policy_to_string(violation_policy_)},
              {"participant_id", rs.record.participant_id},
              {"drone_id", drone_id},
              {"expected_gate_seq", expected_seq},
              {"crossed_gate_seq", seq},
              {"skipped_gates", skipped_count},
              {"penalty_added_ms", static_cast<double>(pen_added_us) * 1e-3},
              {"t_steady_us", t_cross_steady},
          };
          blackbox_.append_race_event(rs.record.participant_id, vev);
          events_to_broadcast.push_back(std::move(vev));

          if (violation_policy_ == CourseViolationPolicy::kCasualNoPenalty ||
              violation_policy_ == CourseViolationPolicy::kTimePenaltyContinue) {
            commit_passage_advance(cand, t_cross_steady, t_cross_exp, q_cross);
          } else if (violation_policy_ == CourseViolationPolicy::kKillLapProceedToStart) {
            rs.next_gate_seq = 0;
            rs.last_cleared_gate_seq = -1;
            rs.current_lap_penalty_us = 0;
            rs.current_lap_clean = true;
            rs.lap_restart_on_start_cross = true;
            sync_next_passage_arm_state(seq, 0);
            store_.update_participant_progress(rs.record);
            if (comp_pool_ != nullptr) {
              comp_pool_->update_drone_target_gate(drone_id, 0, -1);
            }
            recompute_live_standings_locked(t_cross_steady);
          } else if (violation_policy_ == CourseViolationPolicy::kDisqualifyDnf) {
            rs.record.status = "dnf";
            rs.current_lap_clean = false;
            fleet_.set_drone_armed_and_mode(drone_id, false, false, "STANDBY");
            store_.update_participant_progress(rs.record);
            recompute_live_standings_locked(t_cross_steady);
            finalize_session_if_all_done(t_cross_steady);
          }
          break;
        }
      }
    }

    rs.prev_pos_enu_m = curr_pos;
    rs.prev_steady_us = host_steady_us;
    rs.prev_exp_mid_us = pose_header.t_exp_mid_us;
    rs.has_prev_pose = true;
  }

  if (bcast) {
    for (const auto& ev : events_to_broadcast) {
      bcast("race_event", ev);
    }
  }
}

void RaceTimingEngine::recompute_live_standings_locked(std::uint64_t /*now_steady_us*/) {
  std::vector<ParticipantLiveRaceState*> order;
  order.reserve(racers_by_drone_.size());
  for (auto& [did, rs] : racers_by_drone_) order.push_back(&rs);

  std::sort(order.begin(), order.end(), [this](const auto* a, const auto* b) {
    const bool adnf = (a->record.status == "dnf");
    const bool bdnf = (b->record.status == "dnf");
    if (adnf != bdnf) return !adnf;

    const bool af = (a->record.status == "finished");
    const bool bf = (b->record.status == "finished");
    if (af && bf) {
      if (a->record.total_race_time_us != b->record.total_race_time_us) {
        return a->record.total_race_time_us < b->record.total_race_time_us;
      }
      return a->record.finish_rank < b->record.finish_rank;
    }
    if (af != bf) return af;

    if (active_mode_type_ == "battle_arena") {
      if (std::abs(a->battle_score - b->battle_score) > 1e-6) {
        return a->battle_score > b->battle_score;
      }
    }

    const int prog_a =
        a->record.laps_completed * static_cast<int>(portals_.size()) + a->next_gate_seq;
    const int prog_b =
        b->record.laps_completed * static_cast<int>(portals_.size()) + b->next_gate_seq;
    if (prog_a != prog_b) return prog_a > prog_b;
    return (a->last_split_anchor_steady_us + a->record.penalty_time_us) <
           (b->last_split_anchor_steady_us + b->record.penalty_time_us);
  });

  for (std::size_t i = 0; i < order.size(); ++i) {
    order[i]->record.finish_rank = static_cast<int>(i + 1);
  }
}

void RaceTimingEngine::step_sitl_racers_locked(double dt_s, std::uint64_t host_steady_us) {
  if (session_.backend_mode != "sitl" || sitl_loop_waypoints_enu_.empty()) return;

  const double n_pts = static_cast<double>(sitl_loop_waypoints_enu_.size());
  const double avg_seg_m = sitl_loop_length_m_ / std::max(1.0, n_pts);

  struct PendingSample {
    std::string drone_id;
    FramePoseHeader hdr;
    std::vector<std::uint8_t> h265_sei_au;
  };
  std::vector<PendingSample> samples;
  samples.reserve(racers_by_drone_.size());

  for (auto& [did, rs] : racers_by_drone_) {
    if (rs.record.status != "racing") continue;
    rs.sitl_spline_s += (rs.sitl_cruise_speed_mps * dt_s) / std::max(0.25, avg_seg_m);

    Eigen::Vector3d pos_enu, tan_enu;
    evaluate_closed_catmull_rom_loop(
        sitl_loop_waypoints_enu_, std::max(0.0, rs.sitl_spline_s), pos_enu, tan_enu);

    Eigen::Vector3d left_xy(-tan_enu.y(), tan_enu.x(), 0.0);
    if (left_xy.squaredNorm() < 1e-6) left_xy = Eigen::Vector3d::UnitY();
    left_xy.normalize();
    Eigen::Vector3d up_body = tan_enu.cross(left_xy).normalized();
    if (up_body.z() < 0.0) up_body = -up_body;
    left_xy = up_body.cross(tan_enu).normalized();

    const double portal_phase = std::fmod(std::max(0.0, rs.sitl_spline_s), 3.0);
    const double center_taper = std::abs(portal_phase - 1.0) < 0.6 ? 0.35 : 1.0;
    pos_enu += left_xy * (rs.sitl_lateral_bias_m * center_taper);

    Eigen::Matrix3d R_enu_flu;
    R_enu_flu.col(0) = tan_enu;
    R_enu_flu.col(1) = left_xy;
    R_enu_flu.col(2) = up_body;
    const Sophus::SE3d T_world_body(Eigen::Quaterniond(R_enu_flu).normalized(), pos_enu);

    const double uptilt = 28.0 * (std::numbers::pi / 180.0);
    const Eigen::AngleAxisd pitch_up(-uptilt, Eigen::Vector3d::UnitY());
    Eigen::Matrix3d R_flu_cam0;
    R_flu_cam0 << 0.0, 0.0, 1.0,
                 -1.0, 0.0, 0.0,
                  0.0,-1.0, 0.0;
    const Eigen::Matrix3d R_flu_rdf = (pitch_up * R_flu_cam0);
    const Sophus::SE3d T_body_cam(
        Eigen::Quaterniond(R_flu_rdf).normalized(), Eigen::Vector3d(0.11, 0.0, 0.035));
    const Sophus::SE3d T_world_cam = T_world_body * T_body_cam;

    const Eigen::Vector3d vel_enu = tan_enu * rs.sitl_cruise_speed_mps;
    const Eigen::Quaterniond q_flu = T_world_body.unit_quaternion();
    fleet_.update_drone_kinematics(
        did,
        {pos_enu.x(), pos_enu.y(), pos_enu.z()},
        {vel_enu.x(), vel_enu.y(), vel_enu.z()},
        {q_flu.x(), q_flu.y(), q_flu.z(), q_flu.w()},
        -0.0025);

    FramePoseHeader hdr{};
    hdr.flags = PoseHeaderFlags::kPoseValid | PoseHeaderFlags::kRtkFixed |
                PoseHeaderFlags::kPadLocked;
    hdr.frame_id = ++rs.sitl_frame_counter;
    hdr.t_exp_mid_us = host_steady_us;
    hdr.T_world_cam = FramePoseHeader::to_wire_pose(T_world_cam);
    hdr.T_world_body = FramePoseHeader::to_wire_pose(T_world_body);
    hdr.omega_cam_rdf = {0.0f, 0.05f, 0.0f};
    hdr.pos_std_m = 0.014f;
    hdr.att_std_rad = 0.0020f;

    std::vector<std::uint8_t> au;
    if ((hdr.frame_id % 4u) == 0u) {
      if (auto packed = pack_h265_prefix_sei_nalu(hdr); packed.has_value()) {
        au = std::move(*packed);
      }
    }
    samples.push_back({did, hdr, std::move(au)});
  }

  for (auto& s : samples) {
    pending_sitl_samples_.emplace_back(std::move(s.drone_id), s.hdr, std::move(s.h265_sei_au));
  }
}

void RaceTimingEngine::tick(double dt_s, std::uint64_t host_steady_us) {
  EventBroadcastFn bcast;
  bool countdown_just_finished = false;
  std::vector<std::tuple<std::string, FramePoseHeader, std::vector<std::uint8_t>>> sitl_batch;

  {
    std::lock_guard<std::mutex> lk(mu_);
    if (!active_) return;
    bcast = broadcaster_;

    if (session_.state == "countdown") {
      countdown_remaining_s_ = std::max(0.0, countdown_remaining_s_ - dt_s);
      if (countdown_remaining_s_ <= 0.0) {
        session_.state = "active";
        race_go_steady_us_ = host_steady_us;
        store_.update_event_session_state(session_.session_id, "active", race_go_steady_us_, 0);
        for (auto& [did, rs] : racers_by_drone_) {
          rs.record.status = "racing";
          rs.last_split_anchor_steady_us = race_go_steady_us_;
          rs.current_lap_start_steady_us = race_go_steady_us_;
          store_.update_participant_progress(rs.record);
        }
        countdown_just_finished = true;
      }
    } else if (session_.state == "active") {
      pending_sitl_samples_.clear();
      step_sitl_racers_locked(dt_s, host_steady_us);
      sitl_batch = std::move(pending_sitl_samples_);
    }
  }

  if (countdown_just_finished && bcast) {
    bcast("race_go", {{"session_id", session_.session_id}, {"t_go_us", host_steady_us}});
  }

  for (const auto& [did, hdr, au] : sitl_batch) {
    ingest_drone_pose_sample(did, host_steady_us, hdr, true, 0, 0.42, 0.38, au);
  }
}

bool RaceTimingEngine::stop_or_abort_session(bool aborted) {
  EventBroadcastFn bcast;
  std::string sid;
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (!active_) return false;
    sid = session_.session_id;
    const auto end_us = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    session_.state = aborted ? "aborted" : "completed";
    session_.ended_at_us = end_us;
    store_.update_event_session_state(sid, session_.state, race_go_steady_us_, end_us);
    for (auto& [did, rs] : racers_by_drone_) {
      if (aborted && rs.record.status == "racing") {
        rs.record.status = "dnf";
        store_.update_participant_progress(rs.record);
      }
      fleet_.set_drone_armed_and_mode(did, false, false, "STANDBY");
    }
    auto arts = blackbox_.finalize_session();
    for (auto& a : arts) store_.insert_blackbox_artifact(a);
    active_ = false;
    bcast = broadcaster_;
  }
  if (bcast) {
    bcast("race_stopped", {{"session_id", sid}, {"aborted", aborted}});
  }
  return true;
}

nlohmann::json RaceTimingEngine::snapshot_live_race_state() const {
  std::lock_guard<std::mutex> lk(mu_);
  nlohmann::json racers_j = nlohmann::json::array();
  std::vector<const ParticipantLiveRaceState*> sorted;
  for (const auto& [did, rs] : racers_by_drone_) sorted.push_back(&rs);
  std::sort(sorted.begin(), sorted.end(), [](const auto* a, const auto* b) {
    const int ra = a->record.finish_rank > 0 ? a->record.finish_rank : 999;
    const int rb = b->record.finish_rank > 0 ? b->record.finish_rank : 999;
    if (ra != rb) return ra < rb;
    return a->drone_callsign < b->drone_callsign;
  });

  for (const auto* rs : sorted) {
    racers_j.push_back({
        {"participant_id", rs->record.participant_id},
        {"drone_id", rs->record.drone_id},
        {"drone_callsign", rs->drone_callsign},
        {"pilot_id", rs->record.pilot_id},
        {"pilot_callsign", rs->pilot_callsign},
        {"pilot_color_hex", rs->pilot_color_hex},
        {"status", rs->record.status},
        {"rank", rs->record.finish_rank},
        {"current_lap", rs->current_lap},
        {"laps_completed", rs->record.laps_completed},
        {"target_laps", target_laps_},
        {"next_gate_seq", rs->next_gate_seq},
        {"next_passage_armed", rs->next_passage_armed},
        {"last_cleared_gate_seq", rs->last_cleared_gate_seq},
        {"last_split_ms", static_cast<double>(rs->last_split_duration_us) * 1e-3},
        {"current_lap_elapsed_ms", static_cast<double>(rs->current_lap_elapsed_us) * 1e-3},
        {"best_lap_ms", static_cast<double>(rs->record.best_lap_time_us) * 1e-3},
        {"total_race_time_ms", static_cast<double>(rs->record.total_race_time_us) * 1e-3},
        {"penalty_time_ms", static_cast<double>(rs->record.penalty_time_us) * 1e-3},
        {"violation_count", rs->record.violation_count},
        {"battle_score", rs->battle_score},
        {"ammo_remaining", rs->ammo_remaining},
        {"speed_mps", rs->current_speed_mps},
        {"pos_enu_m", {rs->prev_pos_enu_m.x(), rs->prev_pos_enu_m.y(), rs->prev_pos_enu_m.z()}},
    });
  }

  nlohmann::json splits_j = nlohmann::json::array();
  const std::size_t split_start =
      live_splits_.size() > 30 ? (live_splits_.size() - 30) : 0;
  for (std::size_t i = split_start; i < live_splits_.size(); ++i) {
    splits_j.push_back(to_json_dto(live_splits_[i]));
  }

  nlohmann::json laps_j = nlohmann::json::array();
  for (const auto& l : live_laps_) laps_j.push_back(to_json_dto(l));

  return {
      {"active", active_},
      {"mode_type", active_mode_type_},
      {"violation_policy", violation_policy_to_string(violation_policy_)},
      {"session_id", session_.session_id},
      {"scenario_id", session_.scenario_id},
      {"arena_id", session_.arena_id},
      {"state", active_ ? session_.state : (session_.state.empty() ? "idle" : session_.state)},
      {"countdown_remaining_s", countdown_remaining_s_},
      {"target_laps", target_laps_},
      {"total_gates", portals_.size()},
      {"blackbox_dir", session_.blackbox_dir},
      {"standings", std::move(racers_j)},
      {"recent_splits", std::move(splits_j)},
      {"laps", std::move(laps_j)},
  };
}

}  // namespace ar_fpv::gsd
