#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>

#include "../db/groundstation_store.hpp"
#include "crsf_bind_codec.hpp"
#include "elrs_hid_controller.hpp"

namespace ar_fpv::gsd {

struct LiveDroneTelemetryState {
  std::string drone_id;
  std::string callsign;
  bool online = true;
  bool armed = false;
  bool airborne = false;
  std::string flight_mode = "STANDBY";  // "STANDBY" | "PAD_LOCKED" | "SCANNING" | "ACRO_RACE" | "RTL"

  // ELRS Receiver Bind & Link State
  std::string elrs_bind_state = "BOUND_IDLE";  // "UNBOUND" | "LISTENING_BIND" | "BOUND_IDLE" | "LINK_ACTIVE"
  double bind_Window_remaining_s = 0.0;
  std::string pending_bind_radio_id;
  std::string pending_bind_pilot_id;
  std::string bound_radio_id;
  std::string recommended_pilot_id;
  std::string recommended_match_reason = "unassigned";
  int elrs_rssi_dbm = -58;
  int elrs_lq_pct = 100;
  std::array<double, 4> sticks_rpyt{0.0, 0.0, 0.0, 0.0};

  // Power, RTK, Pad Ritual & WFB-ng Video Link
  double battery_voltage_v = 25.0;  // 6S full ~25.2V
  double battery_remaining_pct = 98.0;
  bool rtk_fixed = true;
  bool pad_origin_locked = true;
  int wfb_rssi_dbm = -51;
  std::uint64_t wfb_fec_recovered = 0;
  std::uint64_t wfb_lost_packets = 0;

  // Live Local ENU Pose & Velocity
  std::array<double, 3> pos_enu_m{0.0, 0.0, 0.08};
  std::array<double, 3> vel_enu_mps{0.0, 0.0, 0.0};
  std::array<double, 4> quat_enu_xyzw{0.0, 0.0, 0.0, 1.0};
};

class FleetAndPilotManager {
 public:
  using EventBroadcastFn = std::function<void(const std::string& topic, const nlohmann::json& payload)>;

  explicit FleetAndPilotManager(GroundstationStore& store);

  void set_event_broadcaster(EventBroadcastFn fn);

  // Seeds realistic starter shared fleet drones, radios, and pilot profiles if database is empty.
  void seed_starter_fleet_if_empty();

  // Synchronizes live state table whenever drones/radios/pilots are added or edited in SQLite.
  void sync_from_store();

  // Put a shared drone's ExpressLRS receiver into OTA CRSF Bind Mode (with disarmed safety interlock).
  bool trigger_elrs_bind_mode(
      const std::string& drone_id,
      const std::string& optional_radio_id,
      const std::string& optional_pilot_id,
      nlohmann::json* out_response = nullptr,
      std::string* out_error = nullptr);

  // Completes an ELRS bind handshake (called on telemetry link-up from drone or simulated handset bind).
  bool complete_elrs_bind_handshake(
      const std::string& drone_id,
      const std::string& radio_id,
      const std::string& optional_pilot_id,
      std::string* out_error = nullptr);

  // Simulates or forwards a stick wiggle so pilots on the flight line can verify which drone moves.
  void inject_stick_preview(
      const std::string& drone_id,
      const std::array<double, 4>& sticks_rpyt);

  void set_drone_armed_and_mode(
      const std::string& drone_id,
      bool armed,
      bool airborne,
      const std::string& flight_mode);

  void update_drone_kinematics(
      const std::string& drone_id,
      const std::array<double, 3>& pos_enu_m,
      const std::array<double, 3>& vel_enu_mps,
      const std::array<double, 4>& quat_enu_xyzw,
      double battery_pct_delta = 0.0);

  void emergency_disarm_all();

  // Periodic tick (e.g. 20 Hz) advancing bind countdown timers, SITL auto-handshake, and USB HID polling.
  void tick(double dt_s, const std::string& backend_mode);

  [[nodiscard]] std::vector<LiveDroneTelemetryState> snapshot_live_fleet() const;
  [[nodiscard]] std::optional<LiveDroneTelemetryState> get_live_drone(const std::string& drone_id) const;
  [[nodiscard]] static nlohmann::json live_drone_to_json(const LiveDroneTelemetryState& s);

 private:
  GroundstationStore& store_;
  mutable std::mutex mu_;
  EventBroadcastFn broadcaster_;
  std::unordered_map<std::string, LiveDroneTelemetryState> live_drones_;
  ElrsHidController usb_hid_;
  bool hid_attempted_ = false;
};

}  // namespace ar_fpv::gsd
