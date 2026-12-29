#include "fleet_and_pilot_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

namespace ar_fpv::gsd {
namespace {

std::string bytes_to_hex(std::span<const std::uint8_t> bytes) {
  std::string out;
  char buf[4];
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    std::snprintf(buf, sizeof(buf), "%02X", bytes[i]);
    if (i > 0) out.push_back(' ');
    out += buf;
  }
  return out;
}

std::uint64_t steady_now_us() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

}  // namespace

FleetAndPilotManager::FleetAndPilotManager(GroundstationStore& store) : store_(store) {}

void FleetAndPilotManager::set_event_broadcaster(EventBroadcastFn fn) {
  std::lock_guard<std::mutex> lk(mu_);
  broadcaster_ = std::move(fn);
}

void FleetAndPilotManager::seed_starter_fleet_if_empty() {
  auto pilots = store_.list_pilots(true);
  std::string p1_id;
  std::string p2_id;
  if (pilots.empty()) {
    PilotRecord p1{};
    p1.callsign = "APEX";
    p1.display_name = "Alex Rivera";
    p1.accent_color_hex = "#14f1d9";
    p1.roll_rates = {190.0, 560.0, 0.35, 0.015};
    p1.pitch_rates = {190.0, 560.0, 0.35, 0.015};
    p1.yaw_rates = {170.0, 440.0, 0.25, 0.015};
    store_.upsert_pilot(p1);
    p1_id = p1.pilot_id;

    PilotRecord p2{};
    p2.callsign = "NOVA";
    p2.display_name = "Maya Lin";
    p2.accent_color_hex = "#ff6b2b";
    p2.roll_rates = {170.0, 520.0, 0.38, 0.015};
    p2.pitch_rates = {170.0, 520.0, 0.38, 0.015};
    p2.yaw_rates = {155.0, 400.0, 0.28, 0.015};
    store_.upsert_pilot(p2);
    p2_id = p2.pilot_id;
  } else {
    p1_id = pilots[0].pilot_id;
    if (pilots.size() > 1) p2_id = pilots[1].pilot_id;
  }

  auto radios = store_.list_radios();
  std::string r1_id;
  std::string r2_id;
  if (radios.empty()) {
    RadioRecord r1{};
    r1.friendly_name = "Radiomaster Boxer #1 (ELRS 2.4G)";
    r1.elrs_uid_hex = "4A:91:0C:E2:77:1B";
    r1.elrs_model_id = 1;
    r1.default_pilot_id = p1_id;
    store_.upsert_radio(r1);
    r1_id = r1.radio_id;

    RadioRecord r2{};
    r2.friendly_name = "Radiomaster GX12 #2 (ELRS 2.4G)";
    r2.elrs_uid_hex = "8F:3D:55:A0:19:C4";
    r2.elrs_model_id = 2;
    r2.default_pilot_id = p2_id;
    store_.upsert_radio(r2);
    r2_id = r2.radio_id;
  } else {
    r1_id = radios[0].radio_id;
    if (radios.size() > 1) r2_id = radios[1].radio_id;
  }

  if (store_.list_drones().empty()) {
    DroneRecord d1{};
    d1.callsign = "QUAD-01";
    d1.hardware_serial = "AOS5-CM5-001";
    d1.som_profile = "opi_cm5_rk3588s";
    d1.wfb_link_id = 1;
    d1.mavlink_sysid = 1;
    d1.bound_radio_id = r1_id;
    d1.last_pilot_id = p1_id;
    store_.upsert_drone(d1);

    DroneRecord d2{};
    d2.callsign = "QUAD-02";
    d2.hardware_serial = "AOS5-CM5-002";
    d2.som_profile = "opi_cm5_rk3588s";
    d2.wfb_link_id = 2;
    d2.mavlink_sysid = 2;
    d2.bound_radio_id = r2_id;
    d2.last_pilot_id = p2_id;
    store_.upsert_drone(d2);

    DroneRecord d3{};
    d3.callsign = "QUAD-03";
    d3.hardware_serial = "AOS5-CM5-003";
    d3.som_profile = "opi_cm5_rk3588s";
    d3.wfb_link_id = 3;
    d3.mavlink_sysid = 3;
    store_.upsert_drone(d3);
  }
  sync_from_store();
}

void FleetAndPilotManager::sync_from_store() {
  const auto drones = store_.list_drones();
  std::unordered_map<std::string, RecommendedPilotMatch> matches;
  for (const auto& d : drones) {
    matches[d.drone_id] = store_.resolve_recommended_pilot(d.drone_id);
  }

  std::lock_guard<std::mutex> lk(mu_);
  int idx = 0;
  for (const auto& d : drones) {
    auto& st = live_drones_[d.drone_id];
    const bool is_new = st.drone_id.empty();
    st.drone_id = d.drone_id;
    st.callsign = d.callsign;
    st.bound_radio_id = d.bound_radio_id;
    const auto& m = matches[d.drone_id];
    st.recommended_pilot_id = m.pilot_id;
    st.recommended_match_reason = m.match_reason;
    if (is_new) {
      st.online = true;
      st.pos_enu_m = {0.0, static_cast<double>(idx) * 0.85 - 0.85, 0.08};
      st.elrs_bind_state = d.bound_radio_id.empty() ? "UNBOUND" : "LINK_ACTIVE";
      st.elrs_lq_pct = d.bound_radio_id.empty() ? 0 : 100;
      st.elrs_rssi_dbm = d.bound_radio_id.empty() ? -120 : (-54 - idx * 3);
    } else if (st.elrs_bind_state != "LISTENING_BIND") {
      st.elrs_bind_state = d.bound_radio_id.empty() ? "UNBOUND" : "LINK_ACTIVE";
      if (!d.bound_radio_id.empty() && st.elrs_lq_pct == 0) {
        st.elrs_lq_pct = 100;
        st.elrs_rssi_dbm = -56;
      }
    }
    ++idx;
  }
}

bool FleetAndPilotManager::trigger_elrs_bind_mode(
    const std::string& drone_id,
    const std::string& optional_radio_id,
    const std::string& optional_pilot_id,
    nlohmann::json* out_response,
    std::string* out_error) {
  const auto drone_opt = store_.get_drone(drone_id);
  if (!drone_opt.has_value()) {
    if (out_error != nullptr) *out_error = "Drone not found: " + drone_id;
    return false;
  }

  EventBroadcastFn bcast;
  OtaElrsBindPacket pkt{};
  {
    std::lock_guard<std::mutex> lk(mu_);
    auto& st = live_drones_[drone_id];
    if (st.drone_id.empty()) {
      st.drone_id = drone_id;
      st.callsign = drone_opt->callsign;
    }
    const auto pkt_opt = CrsfBindCodec::build_safe_ota_bind_packet(
        drone_opt->mavlink_sysid,
        drone_opt->wfb_link_id,
        st.armed,
        st.airborne,
        out_error);
    if (!pkt_opt.has_value()) {
      return false;
    }
    pkt = *pkt_opt;

    st.elrs_bind_state = "LISTENING_BIND";
    st.bind_Window_remaining_s = 30.0;
    st.pending_bind_radio_id = optional_radio_id;
    st.pending_bind_pilot_id = optional_pilot_id;
    st.elrs_lq_pct = 0;
    bcast = broadcaster_;
  }

  const nlohmann::json resp = {
      {"drone_id", drone_id},
      {"callsign", drone_opt->callsign},
      {"elrs_bind_state", "LISTENING_BIND"},
      {"timeout_s", 30.0},
      {"mavlink_sysid", pkt.mavlink_sysid},
      {"wfb_link_id", pkt.wfb_link_id},
      {"crsf_rx_bind_hex", bytes_to_hex(pkt.crsf_wire_bytes)},
      {"pending_radio_id", optional_radio_id},
      {"pending_pilot_id", optional_pilot_id},
  };
  if (out_response != nullptr) *out_response = resp;
  if (bcast) bcast("elrs_bind_started", resp);
  return true;
}

bool FleetAndPilotManager::complete_elrs_bind_handshake(
    const std::string& drone_id,
    const std::string& radio_id,
    const std::string& optional_pilot_id,
    std::string* out_error) {
  std::string resolved_radio_id = radio_id;
  if (resolved_radio_id.empty()) {
    // Auto-create a walk-up radio entry if the operator triggered bind for a walk-up pilot handset
    RadioRecord walkup{};
    walkup.friendly_name = "Walk-Up ELRS 2.4G Handset";
    walkup.default_pilot_id = optional_pilot_id;
    if (!store_.upsert_radio(walkup, out_error)) {
      return false;
    }
    resolved_radio_id = walkup.radio_id;
  }

  if (!store_.record_drone_elrs_binding(drone_id, resolved_radio_id, optional_pilot_id, out_error)) {
    return false;
  }
  const auto match = store_.resolve_recommended_pilot(drone_id);

  EventBroadcastFn bcast;
  {
    std::lock_guard<std::mutex> lk(mu_);
    auto& st = live_drones_[drone_id];
    st.elrs_bind_state = "LINK_ACTIVE";
    st.bind_Window_remaining_s = 0.0;
    st.bound_radio_id = resolved_radio_id;
    st.recommended_pilot_id = match.pilot_id;
    st.recommended_match_reason = match.match_reason;
    st.pending_bind_radio_id.clear();
    st.pending_bind_pilot_id.clear();
    st.elrs_lq_pct = 100;
    st.elrs_rssi_dbm = -53;
    bcast = broadcaster_;
  }

  if (bcast) {
    bcast("elrs_bind_completed", {
        {"drone_id", drone_id},
        {"radio_id", resolved_radio_id},
        {"recommended_pilot_id", match.pilot_id},
        {"match_reason", match.match_reason},
    });
  }
  return true;
}

void FleetAndPilotManager::inject_stick_preview(
    const std::string& drone_id,
    const std::array<double, 4>& sticks_rpyt) {
  std::lock_guard<std::mutex> lk(mu_);
  auto it = live_drones_.find(drone_id);
  if (it != live_drones_.end()) {
    it->second.sticks_rpyt = sticks_rpyt;
  }
}

void FleetAndPilotManager::set_drone_armed_and_mode(
    const std::string& drone_id,
    bool armed,
    bool airborne,
    const std::string& flight_mode) {
  std::lock_guard<std::mutex> lk(mu_);
  auto it = live_drones_.find(drone_id);
  if (it != live_drones_.end()) {
    it->second.armed = armed;
    it->second.airborne = airborne;
    it->second.flight_mode = flight_mode;
  }
}

void FleetAndPilotManager::update_drone_kinematics(
    const std::string& drone_id,
    const std::array<double, 3>& pos_enu_m,
    const std::array<double, 3>& vel_enu_mps,
    const std::array<double, 4>& quat_enu_xyzw,
    double battery_pct_delta) {
  std::lock_guard<std::mutex> lk(mu_);
  auto it = live_drones_.find(drone_id);
  if (it != live_drones_.end()) {
    it->second.pos_enu_m = pos_enu_m;
    it->second.vel_enu_mps = vel_enu_mps;
    it->second.quat_enu_xyzw = quat_enu_xyzw;
    it->second.battery_remaining_pct =
        std::clamp(it->second.battery_remaining_pct + battery_pct_delta, 5.0, 100.0);
    it->second.battery_voltage_v =
        21.0 + 4.2 * (it->second.battery_remaining_pct / 100.0);
  }
}

void FleetAndPilotManager::emergency_disarm_all() {
  EventBroadcastFn bcast;
  {
    std::lock_guard<std::mutex> lk(mu_);
    for (auto& [id, st] : live_drones_) {
      st.armed = false;
      st.airborne = false;
      st.flight_mode = "DISARMED_HOLD";
      st.vel_enu_mps = {0.0, 0.0, 0.0};
    }
    bcast = broadcaster_;
  }
  if (bcast) {
    bcast("emergency_disarm", {{"status", "ALL_DRONES_DISARMED"}});
  }
}

void FleetAndPilotManager::tick(double dt_s, const std::string& backend_mode) {
  std::vector<std::tuple<std::string, std::string, std::string>> sim_binds_to_complete;

  {
    std::lock_guard<std::mutex> lk(mu_);
    if (!hid_attempted_) {
      usb_hid_.open_device(nullptr);
      hid_attempted_ = true;
    }
    ElrsStickState hid_sticks{};
    const bool has_hid = usb_hid_.is_open();
    if (has_hid) {
      hid_sticks = usb_hid_.poll_latest(steady_now_us());
    }

    int idx = 0;
    for (auto& [id, st] : live_drones_) {
      if (has_hid && idx == 0) {
        st.sticks_rpyt = {
            hid_sticks.roll_norm,
            hid_sticks.pitch_norm,
            hid_sticks.yaw_norm,
            hid_sticks.throttle_norm};
      }
      if (st.elrs_bind_state == "LISTENING_BIND") {
        st.bind_Window_remaining_s = std::max(0.0, st.bind_Window_remaining_s - dt_s);
        // In SITL mode, simulate the pilot's handset completing the 2.4 GHz bind after 1.2 seconds
        if (backend_mode == "sitl" && st.bind_Window_remaining_s <= 28.8 &&
            (!st.pending_bind_radio_id.empty() || !st.pending_bind_pilot_id.empty())) {
          sim_binds_to_complete.emplace_back(
              st.drone_id, st.pending_bind_radio_id, st.pending_bind_pilot_id);
        } else if (st.bind_Window_remaining_s <= 0.0) {
          st.elrs_bind_state = st.bound_radio_id.empty() ? "UNBOUND" : "LINK_ACTIVE";
          st.elrs_lq_pct = st.bound_radio_id.empty() ? 0 : 100;
        }
      }
      ++idx;
    }
  }

  for (const auto& [did, rid, pid] : sim_binds_to_complete) {
    complete_elrs_bind_handshake(did, rid, pid, nullptr);
  }
}

std::vector<LiveDroneTelemetryState> FleetAndPilotManager::snapshot_live_fleet() const {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<LiveDroneTelemetryState> out;
  out.reserve(live_drones_.size());
  for (const auto& [id, st] : live_drones_) {
    out.push_back(st);
  }
  std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) {
    return a.callsign < b.callsign;
  });
  return out;
}

std::optional<LiveDroneTelemetryState> FleetAndPilotManager::get_live_drone(
    const std::string& drone_id) const {
  std::lock_guard<std::mutex> lk(mu_);
  auto it = live_drones_.find(drone_id);
  if (it == live_drones_.end()) return std::nullopt;
  return it->second;
}

nlohmann::json FleetAndPilotManager::live_drone_to_json(const LiveDroneTelemetryState& s) {
  return {
      {"drone_id", s.drone_id},
      {"callsign", s.callsign},
      {"online", s.online},
      {"armed", s.armed},
      {"airborne", s.airborne},
      {"flight_mode", s.flight_mode},
      {"elrs_bind_state", s.elrs_bind_state},
      {"bind_window_remaining_s", s.bind_Window_remaining_s},
      {"bound_radio_id", s.bound_radio_id},
      {"recommended_pilot_id", s.recommended_pilot_id},
      {"recommended_match_reason", s.recommended_match_reason},
      {"elrs_rssi_dbm", s.elrs_rssi_dbm},
      {"elrs_lq_pct", s.elrs_lq_pct},
      {"sticks_rpyt", s.sticks_rpyt},
      {"battery_voltage_v", s.battery_voltage_v},
      {"battery_remaining_pct", s.battery_remaining_pct},
      {"rtk_fixed", s.rtk_fixed},
      {"pad_origin_locked", s.pad_origin_locked},
      {"wfb_rssi_dbm", s.wfb_rssi_dbm},
      {"wfb_fec_recovered", s.wfb_fec_recovered},
      {"wfb_lost_packets", s.wfb_lost_packets},
      {"pos_enu_m", s.pos_enu_m},
      {"vel_enu_mps", s.vel_enu_mps},
      {"quat_enu_xyzw", s.quat_enu_xyzw},
  };
}

}  // namespace ar_fpv::gsd
