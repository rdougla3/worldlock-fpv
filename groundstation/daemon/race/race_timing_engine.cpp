#include "race_timing_engine.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <Eigen/Geometry>

#include "sei_codec.hpp"

namespace ar_fpv::gsd {
namespace {

// Evaluates a closed C^1 Catmull-Rom 3D spline loop through all ordered ground & elevated gates.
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

  // Build ordered canonical gate portals (fair un-contracted hitboxes) + animated visual entities
  const auto defs = store_.list_entity_definitions();
  std::vector<CanonicalGatePortal> portals;
  std::vector<VirtualSceneEntity> anim_ents;

  for (const auto& se : scen_opt->entities) {
    EntityDefinitionRecord def{};
    def.def_id = se.def_id;
    def.category = "gate";
    def.mesh_source_json = {{"shape_kind", "rect_gate"}, {"half_width_m", 1.65}, {"half_height_m", 1.55}};
    for (const auto& d : defs) {
      if (d.def_id == se.def_id) {
        def = d;
        break;
      }
    }
    if (def.category != "gate") continue;

    Eigen::Quaterniond q(
        se.quat_enu_xyzw[3], se.quat_enu_xyzw[0], se.quat_enu_xyzw[1], se.quat_enu_xyzw[2]);
    if (q.squaredNorm() > 1e-12) {
      q.normalize();
    } else {
      q = Eigen::Quaterniond::Identity();
    }
    const Eigen::Vector3d pos(se.pos_enu_m[0], se.pos_enu_m[1], se.pos_enu_m[2]);
    const Sophus::SE3d T_wg(q, pos);
    const double hw = def.mesh_source_json.value("half_width_m", 1.65) * se.scale_xyz[1];
    const double hh = def.mesh_source_json.value("half_height_m", 1.55) * se.scale_xyz[2];
    const int seq = se.sequence_index.value_or(static_cast<int>(portals.size()));

    CanonicalGatePortal gp{};
    gp.sequence_index = seq;
    gp.instance_id = se.instance_id;
    gp.label = se.label.empty() ? ("Gate " + std::to_string(seq + 1)) : se.label;
    gp.T_world_gate_enu = T_wg;
    gp.T_gate_from_world = T_wg.inverse();
    gp.half_width_m = hw;
    gp.half_height_m = hh;
    portals.push_back(gp);

    VirtualSceneEntity ve{};
    ve.instance_id = se.instance_id;
    ve.sequence_index = seq;
    ve.def_id = se.def_id;
    ve.category = def.category;
    ve.shape_kind = def.mesh_source_json.value("shape_kind", std::string("rect_gate"));
    ve.T_world_entity_enu = T_wg;
    ve.half_width_m = static_cast<float>(hw);
    ve.half_height_m = static_cast<float>(hh);
    nlohmann::json aj = def.default_animation_json;
    if (se.animation_override_json.is_object() && !se.animation_override_json.empty()) {
      for (auto it = se.animation_override_json.begin(); it != se.animation_override_json.end(); ++it) {
        aj[it.key()] = it.value();
      }
    }
    ve.animation = EntityAnimationSpec::from_json(aj, seq);
    anim_ents.push_back(std::move(ve));
  }

  std::sort(portals.begin(), portals.end(), [](const auto& a, const auto& b) {
    return a.sequence_index < b.sequence_index;
  });
  // Normalize sequence_index to 0..G-1
  for (std::size_t i = 0; i < portals.size(); ++i) {
    portals[i].sequence_index = static_cast<int>(i);
  }
  if (portals.empty()) {
    if (out_error != nullptr) *out_error = "Scenario must have at least one race gate.";
    return false;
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
    if (pil_opt.has_value()) {
      rs.pilot_color_hex = pil_opt->accent_color_hex;
      // Faster pilot rates give slightly brisker SITL racing pace
      rs.sitl_cruise_speed_mps =
          17.5 + std::clamp((pil_opt->roll_rates.max_rate_deg_s - 450.0) * 0.035, 0.0, 6.0);
    } else {
      rs.sitl_cruise_speed_mps = 19.0 - idx * 1.1;
    }
    rs.sitl_lateral_bias_m = (idx % 2 == 0 ? 1.0 : -1.0) * (0.22 * ((idx + 1) / 2));
    rs.sitl_spline_s = -0.18 * static_cast<double>(idx);  // Staggered launch grid on pad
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

  // Build smooth 3D SITL closed loop waypoints (entry guide + center + exit guide through each gate!)
  std::vector<Eigen::Vector3d> loop_pts;
  for (const auto& gp : portals) {
    const Eigen::Vector3d fwd = gp.T_world_gate_enu.so3() * Eigen::Vector3d::UnitX();
    const Eigen::Vector3d c = gp.T_world_gate_enu.translation();
    loop_pts.push_back(c - 3.0 * fwd);
    loop_pts.push_back(c);
    loop_pts.push_back(c + 3.0 * fwd);
  }
  double loop_len = 0.0;
  for (std::size_t i = 0; i < loop_pts.size(); ++i) {
    loop_len += (loop_pts[(i + 1) % loop_pts.size()] - loop_pts[i]).norm();
  }

  EventBroadcastFn bcast;
  {
    std::lock_guard<std::mutex> lk(mu_);
    session_ = sess;
    arena_ = *arena_opt;
    scenario_ = *scen_opt;
    target_laps_ = std::max(1, scen_opt->rules_json.value("lap_count", 3));
    countdown_remaining_s_ = std::max(0.0, countdown_seconds);
    race_go_steady_us_ = 0;
    finished_count_ = 0;
    portals_ = std::move(portals);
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

    if (rs.record.status == "racing" && !portals_.empty()) {
      rs.current_lap_elapsed_us =
          (host_steady_us >= rs.current_lap_start_steady_us)
              ? (host_steady_us - rs.current_lap_start_steady_us)
              : 0;
      const auto& target_gate = portals_[static_cast<std::size_t>(rs.next_gate_seq)];
      const Eigen::Vector3d p0 = target_gate.T_gate_from_world * rs.prev_pos_enu_m;
      const Eigen::Vector3d p1 = target_gate.T_gate_from_world * curr_pos;

      // 1. Check wrong-way backward traversal (+X -> -X inside aperture)
      if (p0.x() > 0.0 && p1.x() <= 0.0) {
        const double alpha_bw = p0.x() / std::max(1e-9, p0.x() - p1.x());
        const Eigen::Vector3d pc_bw = p0 + alpha_bw * (p1 - p0);
        if (std::abs(pc_bw.y()) <= target_gate.half_width_m &&
            std::abs(pc_bw.z()) <= target_gate.half_height_m) {
          nlohmann::json ev = {
              {"type", "wrong_way_gate"},
              {"participant_id", rs.record.participant_id},
              {"drone_id", drone_id},
              {"gate_seq", target_gate.sequence_index},
              {"t_steady_us", host_steady_us},
          };
          blackbox_.append_race_event(rs.record.participant_id, ev);
          events_to_broadcast.push_back(std::move(ev));
        }
      }

      // 2. Check valid forward portal traversal (-X -> +X inside canonical fair aperture)
      if (p0.x() <= 0.0 && p1.x() > 0.0) {
        const double denom = p1.x() - p0.x();
        const double alpha = (denom > 1e-9) ? std::clamp(-p0.x() / denom, 0.0, 1.0) : 0.0;
        const Eigen::Vector3d p_cross = p0 + alpha * (p1 - p0);
        const bool inside_y =
            std::abs(p_cross.y()) <= (target_gate.half_width_m + target_gate.clearance_margin_m);
        const bool inside_z =
            std::abs(p_cross.z()) <= (target_gate.half_height_m + target_gate.clearance_margin_m);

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

        // Debounce >= 180 ms between gate hits
        const bool debounced =
            (rs.last_crossing_steady_us == 0) ||
            (t_cross_steady >= rs.last_crossing_steady_us + 180000ULL);

        if (inside_y && inside_z && debounced) {
          rs.last_crossing_steady_us = t_cross_steady;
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
          sp.to_gate_seq = target_gate.sequence_index;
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
              {"drone_callsign", rs.drone_callsign},
              {"pilot_callsign", rs.pilot_callsign},
          };
          blackbox_.append_race_event(rs.record.participant_id, split_ev);
          events_to_broadcast.push_back(std::move(split_ev));

          rs.last_cleared_gate_seq = target_gate.sequence_index;
          const int num_gates = static_cast<int>(portals_.size());
          if (target_gate.sequence_index + 1 >= num_gates) {
            // Completed full lap!
            const std::uint64_t lap_us =
                (t_cross_steady >= rs.current_lap_start_steady_us)
                    ? (t_cross_steady - rs.current_lap_start_steady_us)
                    : split_us;
            RaceLapRecord lap{};
            lap.session_id = session_.session_id;
            lap.participant_id = rs.record.participant_id;
            lap.pilot_id = rs.record.pilot_id;
            lap.drone_id = drone_id;
            lap.lap_number = rs.current_lap;
            lap.lap_duration_us = lap_us;
            lap.is_clean_lap = true;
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
            rs.record.total_race_time_us = t_cross_steady - race_go_steady_us_;

            nlohmann::json lap_ev = {
                {"type", "lap_completed"},
                {"lap", to_json_dto(lap)},
                {"drone_callsign", rs.drone_callsign},
                {"pilot_callsign", rs.pilot_callsign},
            };
            blackbox_.append_race_event(rs.record.participant_id, lap_ev);
            events_to_broadcast.push_back(std::move(lap_ev));

            rs.lap_speed_accum = 0.0;
            rs.lap_speed_samples = 0;
            rs.lap_peak_omega_deg_s = 0.0;
            rs.current_lap_start_steady_us = t_cross_steady;

            if (rs.record.laps_completed >= target_laps_) {
              rs.record.status = "finished";
              rs.record.finish_rank = ++finished_count_;
              fleet_.set_drone_armed_and_mode(drone_id, false, false, "STANDBY");
            } else {
              ++rs.current_lap;
              rs.next_gate_seq = 0;
            }
            store_.update_participant_progress(rs.record);
          } else {
            rs.next_gate_seq = target_gate.sequence_index + 1;
          }
          if (comp_pool_ != nullptr) {
            comp_pool_->update_drone_target_gate(
                drone_id, rs.next_gate_seq, rs.last_cleared_gate_seq);
          }

          recompute_live_standings_locked(t_cross_steady);

          // Check if all racers have finished
          bool all_done = true;
          for (const auto& [did, item] : racers_by_drone_) {
            if (item.record.status == "racing" || item.record.status == "ready") {
              all_done = false;
              break;
            }
          }
          if (all_done) {
            session_.state = "completed";
            session_.ended_at_us = t_cross_steady;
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
    const bool af = (a->record.status == "finished");
    const bool bf = (b->record.status == "finished");
    if (af && bf) return a->record.finish_rank < b->record.finish_rank;
    if (af != bf) return af;
    const int prog_a =
        a->record.laps_completed * static_cast<int>(portals_.size()) + a->next_gate_seq;
    const int prog_b =
        b->record.laps_completed * static_cast<int>(portals_.size()) + b->next_gate_seq;
    if (prog_a != prog_b) return prog_a > prog_b;
    return a->last_split_anchor_steady_us < b->last_split_anchor_steady_us;
  });

  for (std::size_t i = 0; i < order.size(); ++i) {
    if (order[i]->record.status != "finished") {
      order[i]->record.finish_rank = static_cast<int>(i + 1);
    }
  }
}

void RaceTimingEngine::step_sitl_racers_locked(double dt_s, std::uint64_t host_steady_us) {
  if (session_.backend_mode != "sitl" || sitl_loop_waypoints_enu_.empty()) return;

  const double n_pts = static_cast<double>(sitl_loop_waypoints_enu_.size());
  const double avg_seg_m = sitl_loop_length_m_ / std::max(1.0, n_pts);

  // Collect samples to feed outside lock? Wait: we hold mu_, so collect packets and feed cleanly!
  struct PendingSample {
    std::string drone_id;
    FramePoseHeader hdr;
    std::vector<std::uint8_t> h265_sei_au;
  };
  std::vector<PendingSample> samples;
  samples.reserve(racers_by_drone_.size());

  for (auto& [did, rs] : racers_by_drone_) {
    if (rs.record.status != "racing") continue;
    rs.sitl_spline_s += (rs.sitl_cruise_speed_mps * dt_s) / std::max(0.5, avg_seg_m);

    Eigen::Vector3d pos_enu, tan_enu;
    evaluate_closed_catmull_rom_loop(
        sitl_loop_waypoints_enu_, std::max(0.0, rs.sitl_spline_s), pos_enu, tan_enu);

    // Build coordinated-turn FLU body frame aligned with 3D tangent (+X_body = velocity tangent)
    Eigen::Vector3d left_xy(-tan_enu.y(), tan_enu.x(), 0.0);
    if (left_xy.squaredNorm() < 1e-6) left_xy = Eigen::Vector3d::UnitY();
    left_xy.normalize();
    Eigen::Vector3d up_body = tan_enu.cross(left_xy).normalized();
    if (up_body.z() < 0.0) up_body = -up_body;
    left_xy = up_body.cross(tan_enu).normalized();

    // Subtle per-pilot lateral line offset tapering to near-center at gate portals
    const double portal_phase = std::fmod(std::max(0.0, rs.sitl_spline_s), 3.0);
    const double center_taper = std::abs(portal_phase - 1.0) < 0.6 ? 0.35 : 1.0;
    pos_enu += left_xy * (rs.sitl_lateral_bias_m * center_taper);

    Eigen::Matrix3d R_enu_flu;
    R_enu_flu.col(0) = tan_enu;
    R_enu_flu.col(1) = left_xy;
    R_enu_flu.col(2) = up_body;
    const Sophus::SE3d T_world_body(Eigen::Quaterniond(R_enu_flu).normalized(), pos_enu);

    // Derive camera RDF pose (+28 deg uptilt on nose)
    const double uptilt = 28.0 * (std::numbers::pi / 180.0);
    Eigen::Matrix3d R_flu_rdf;
    // RDF +X=Right (-Y_flu), +Y=Down (-Z_flu), +Z=Forward (+X_flu), pitched up by +28 deg
    const Eigen::AngleAxisd pitch_up(-uptilt, Eigen::Vector3d::UnitY());
    Eigen::Matrix3d R_flu_cam0;
    R_flu_cam0 << 0.0, 0.0, 1.0,
                 -1.0, 0.0, 0.0,
                  0.0,-1.0, 0.0;
    R_flu_rdf = (pitch_up * R_flu_cam0);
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

    // Pack real Annex-B PREFIX_SEI_NUT + minimal H.265 AUD/Slice marker every 4th tick so the
    // blackbox `.h265+SEI` file contains authentic CRC32-verified SEI NAL units!
    std::vector<std::uint8_t> au;
    if ((hdr.frame_id % 4u) == 0u) {
      if (auto packed = pack_h265_prefix_sei_nalu(hdr); packed.has_value()) {
        au = std::move(*packed);
      }
    }
    samples.push_back({did, hdr, std::move(au)});
  }

  // Unlock temporarily is not needed if we call an internal unlocked helper or release lock;
  // let's unlock inside tick() instead! (We'll return samples or process cleanly in tick()).
  for (auto& s : samples) {
    // Store onto temporary member queue drained by tick() outside mu_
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
        {"last_cleared_gate_seq", rs->last_cleared_gate_seq},
        {"last_split_ms", static_cast<double>(rs->last_split_duration_us) * 1e-3},
        {"current_lap_elapsed_ms", static_cast<double>(rs->current_lap_elapsed_us) * 1e-3},
        {"best_lap_ms", static_cast<double>(rs->record.best_lap_time_us) * 1e-3},
        {"total_race_time_ms", static_cast<double>(rs->record.total_race_time_us) * 1e-3},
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
