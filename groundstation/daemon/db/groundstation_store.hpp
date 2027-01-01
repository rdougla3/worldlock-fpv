#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

struct sqlite3;

namespace ar_fpv::gsd {

struct AcroRatesDto {
  double center_sensitivity_deg_s = 180.0;
  double max_rate_deg_s = 540.0;
  double expo = 0.35;
  double stick_deadband = 0.015;
};

struct StationSettingsRecord {
  std::string backend_mode = "sitl";  // "sitl" | "hardware"
  nlohmann::json wfb_config = {
#if defined(__linux__)
      {"transport_mode", "usb_wfb_direct"},  // "usb_wfb_direct" | "mast_bridge_udp"
#else
      {"transport_mode", "mast_bridge_udp"},
#endif
      {"interfaces", nlohmann::json::array({"wlan_wfb0", "wlan_wfb1"})},
      {"channel_5ghz", 149},
      {"bandwidth_mhz", 20},
      {"fec_k", 8},
      {"fec_n", 12},
      {"tx_power_dbm", 25},
      {"mast_bind_host", "0.0.0.0"},
      {"mast_video_udp_port", 5600},
      {"mast_telemetry_udp_port", 5602},
      {"mast_control_endpoint", "192.168.144.1:5601"},
  };
  nlohmann::json rtk_base_config = {
#if defined(_WIN32)
      {"serial_port", "COM3"},
#elif defined(__APPLE__)
      {"serial_port", "/dev/cu.usbmodem101"},
#else
      {"serial_port", "/dev/ttyACM0"},
#endif
      {"baud_rate", 115200},
      {"mode", "survey_in"},  // "survey_in" | "fixed_base" | "ntrip_tcp" | "mast_rtcm3"
      {"survey_min_duration_s", 60},
      {"survey_acc_limit_m", 0.50},
      {"fixed_lat_deg", 30.267153},
      {"fixed_lon_deg", -97.743061},
      {"fixed_alt_ellipsoid_m", 165.0},
  };
  nlohmann::json drm_outputs = {
      {"dri_card_path", "/dev/dri/card1"},
      {"primary_goggle_connector", "HDMI-A-1"},
      {"preferred_refresh_hz", 120.0},
      {"enable_spectator_window", true},
  };
  nlohmann::json tile_providers = {
      {"active_provider", "esri_world_imagery"},
      {"offline_cache_enabled", true},
      {"custom_xyz_url", ""},
  };
  std::int64_t updated_at_ms = 0;
};

struct PilotRecord {
  std::string pilot_id;
  std::string callsign;
  std::string display_name;
  std::string accent_color_hex = "#14f1d9";
  std::string channel_map = "AETR";  // "AETR" | "TAER" | "RETA"
  AcroRatesDto roll_rates{180.0, 540.0, 0.35, 0.015};
  AcroRatesDto pitch_rates{180.0, 540.0, 0.35, 0.015};
  AcroRatesDto yaw_rates{160.0, 420.0, 0.25, 0.020};
  std::int64_t created_at_ms = 0;
  bool is_archived = false;
};

struct RadioRecord {
  std::string radio_id;
  std::string friendly_name;
  std::string elrs_uid_hex;         // Optional 6-byte Master UID hex (e.g. "A1:B2:C3:D4:E5:F6")
  int elrs_model_id = 0;            // Optional CRSF Model Match ID (0..63)
  std::string usb_hid_fingerprint;  // Optional Linux evdev name/path fingerprint
  std::string default_pilot_id;     // Remembered Pilot Profile for this radio
  std::int64_t last_seen_at_ms = 0;
};

struct DroneRecord {
  std::string drone_id;
  std::string callsign;
  std::string hardware_serial;
  std::string som_profile = "opi_cm5_rk3588s";
  int wfb_link_id = 1;
  int mavlink_sysid = 1;
  nlohmann::json intrinsics_json = {
      {"intrinsics_id", 0},
      {"width", 1280},
      {"height", 720},
      {"fx", 611.15},
      {"fy", 611.15},
      {"cx", 640.0},
      {"cy", 360.0},
      {"k", {-0.018, 0.003, -0.0004, 0.0}},
      {"max_fov_deg", 140.0},
  };
  std::array<double, 3> p_body_cam_flu_m{0.11, 0.0, 0.035};
  std::array<double, 3> p_body_gnss_flu_m{-0.04, 0.0, 0.030};
  std::string bound_radio_id;
  std::string last_pilot_id;
  nlohmann::json last_pad_calibration_json = nlohmann::json::object();
  double cumulative_flight_s = 0.0;
};

struct RecommendedPilotMatch {
  std::string drone_id;
  std::string pilot_id;
  std::string radio_id;
  std::string match_reason;  // "bound_radio" | "last_assigned_pilot" | "unassigned"
};

struct ArenaRecord {
  std::string arena_id;
  std::string name;
  double pad_lat_deg = 30.267153;
  double pad_lon_deg = -97.743061;
  double pad_alt_ellipsoid_m = 165.0;
  std::string geofence_geojson;
  double min_alt_enu_m = 0.0;
  double max_alt_enu_m = 25.0;
  double safety_inset_m = 2.5;
  nlohmann::json calib_board_layout_json = nlohmann::json::object();
  std::string scanned_glb_path;
  nlohmann::json mesh_quality_json = nlohmann::json::object();
  std::int64_t created_at_ms = 0;
  std::int64_t updated_at_ms = 0;
};

struct EntityDefinitionRecord {
  std::string def_id;
  std::string category;  // "gate" | "pickup" | "zone" | "anchor" | "enemy" | "prop"
  std::string display_name;
  std::string description;
  nlohmann::json capabilities_json = nlohmann::json::array();
  nlohmann::json param_schema_json = nlohmann::json::array();
  nlohmann::json default_params_json = nlohmann::json::object();
  nlohmann::json mesh_source_json;
  nlohmann::json collider_json;
  nlohmann::json default_animation_json;
  nlohmann::json behaviors_schema_json;
  bool v1_enabled = true;
};

struct ScenarioEntityRecord {
  std::string instance_id;
  std::string scenario_id;
  std::string parent_id;           // Empty "" = root node; non-empty = child in parent group/prefab
  std::string node_kind = "asset"; // "asset" | "group"
  std::string def_id = "gate.precision_aperture";
  std::string label;
  std::optional<int> sequence_index;
  std::array<double, 3> pos_enu_m{15.0, 0.0, 2.2};
  std::array<double, 4> quat_enu_xyzw{0.0, 0.0, 0.0, 1.0};
  std::array<double, 3> scale_xyz{1.0, 1.0, 1.0};
  std::string placement_mode = "ground_snap";  // "ground_snap" | "free_3d"
  nlohmann::json param_overrides_json = nlohmann::json::object();
  nlohmann::json animation_override_json = nlohmann::json::object();
  nlohmann::json behaviors_override_json = nlohmann::json::object();
};

struct ScenarioRecord {
  std::string scenario_id;
  std::string arena_id;
  std::string name;
  std::string scenario_type = "race_v1";
  nlohmann::json rules_json = {
      {"lap_count", 3},
      {"require_ordered_gates", true},
      {"countdown_seconds", 3},
      {"time_limit_s", 300},
  };
  nlohmann::json game_mode_json = nlohmann::json::object();
  std::vector<ScenarioEntityRecord> entities;
  std::int64_t created_at_ms = 0;
  std::int64_t updated_at_ms = 0;
};

struct SessionParticipantRecord {
  std::string participant_id;
  std::string session_id;
  std::string drone_id;
  std::string pilot_id;
  std::string radio_id;
  std::string drm_connector;
  std::string status = "ready";  // "ready" | "racing" | "finished" | "dnf"
  int laps_completed = 0;
  std::uint64_t total_race_time_us = 0;
  std::uint64_t best_lap_time_us = 0;
  std::uint64_t penalty_time_us = 0;
  int violation_count = 0;
  int finish_rank = 0;
};

struct EventSessionRecord {
  std::string session_id;
  std::string scenario_id;
  std::string arena_id;
  std::string backend_mode = "sitl";
  std::string state = "staging";  // "staging" | "countdown" | "active" | "completed" | "aborted"
  std::uint64_t started_at_us = 0;
  std::uint64_t ended_at_us = 0;
  std::string blackbox_dir;
  std::vector<SessionParticipantRecord> participants;
};

struct RaceGateSplitRecord {
  std::int64_t split_id = 0;
  std::string session_id;
  std::string participant_id;
  std::string pilot_id;
  std::string drone_id;
  int lap_number = 1;
  int from_gate_seq = -1;
  int to_gate_seq = 0;
  std::uint64_t t_cross_steady_us = 0;
  std::uint64_t t_exp_mid_us = 0;
  std::uint64_t split_duration_us = 0;
  double crossing_speed_mps = 0.0;
  double portal_offset_y_m = 0.0;
  double portal_offset_z_m = 0.0;
};

struct RaceLapRecord {
  std::int64_t lap_id = 0;
  std::string session_id;
  std::string participant_id;
  std::string pilot_id;
  std::string drone_id;
  int lap_number = 1;
  std::uint64_t lap_duration_us = 0;
  bool is_clean_lap = true;
  double mean_speed_mps = 0.0;
  double peak_omega_deg_s = 0.0;
  double peak_accel_g = 1.0;
};

struct BlackboxArtifactRecord {
  std::string artifact_id;
  std::string session_id;
  std::string participant_id;
  std::string drone_id;
  std::string pilot_id;
  std::string video_sei_h265_path;
  std::string telemetry_jsonl_path;
  std::string fc_rc_jsonl_path;
  std::string events_jsonl_path;
  std::string perf_report_json_path;
  std::uint64_t recorded_frames = 0;
  std::uint64_t coasted_frames = 0;
  std::uint64_t wfb_fec_recovered_pkts = 0;
  std::uint64_t wfb_lost_pkts = 0;
  std::uint64_t total_bytes = 0;
};

nlohmann::json to_json_dto(const StationSettingsRecord& r);
nlohmann::json to_json_dto(const PilotRecord& r);
nlohmann::json to_json_dto(const RadioRecord& r);
nlohmann::json to_json_dto(const DroneRecord& r);
nlohmann::json to_json_dto(const RecommendedPilotMatch& r);
nlohmann::json to_json_dto(const ArenaRecord& r);
nlohmann::json to_json_dto(const EntityDefinitionRecord& r);
nlohmann::json to_json_dto(const ScenarioEntityRecord& r);
nlohmann::json to_json_dto(const ScenarioRecord& r);
nlohmann::json to_json_dto(const SessionParticipantRecord& r);
nlohmann::json to_json_dto(const EventSessionRecord& r);
nlohmann::json to_json_dto(const RaceGateSplitRecord& r);
nlohmann::json to_json_dto(const RaceLapRecord& r);
nlohmann::json to_json_dto(const BlackboxArtifactRecord& r);

class GroundstationStore {
 public:
  GroundstationStore() = default;
  ~GroundstationStore();

  GroundstationStore(const GroundstationStore&) = delete;
  GroundstationStore& operator=(const GroundstationStore&) = delete;

  bool open(const std::string& sqlite_path, std::string* out_error = nullptr);
  void close() noexcept;
  [[nodiscard]] bool is_open() const noexcept { return db_ != nullptr; }

  [[nodiscard]] static std::string generate_uuid();
  [[nodiscard]] static std::int64_t now_epoch_ms() noexcept;

  // Station Settings
  [[nodiscard]] StationSettingsRecord get_station_settings();
  bool save_station_settings(const StationSettingsRecord& settings, std::string* out_error = nullptr);

  // Pilots
  [[nodiscard]] std::vector<PilotRecord> list_pilots(bool include_archived = false);
  [[nodiscard]] std::optional<PilotRecord> get_pilot(const std::string& pilot_id);
  bool upsert_pilot(PilotRecord& io_pilot, std::string* out_error = nullptr);
  bool archive_pilot(const std::string& pilot_id);

  // Radios
  [[nodiscard]] std::vector<RadioRecord> list_radios();
  [[nodiscard]] std::optional<RadioRecord> get_radio(const std::string& radio_id);
  bool upsert_radio(RadioRecord& io_radio, std::string* out_error = nullptr);

  // Shared Drones & Radio-to-Pilot Resolution
  [[nodiscard]] std::vector<DroneRecord> list_drones();
  [[nodiscard]] std::optional<DroneRecord> get_drone(const std::string& drone_id);
  bool upsert_drone(DroneRecord& io_drone, std::string* out_error = nullptr);
  bool record_drone_elrs_binding(
      const std::string& drone_id,
      const std::string& radio_id,
      const std::string& optional_pilot_id,
      std::string* out_error = nullptr);
  [[nodiscard]] RecommendedPilotMatch resolve_recommended_pilot(const std::string& drone_id);

  // Arenas
  [[nodiscard]] std::vector<ArenaRecord> list_arenas();
  [[nodiscard]] std::optional<ArenaRecord> get_arena(const std::string& arena_id);
  bool upsert_arena(ArenaRecord& io_arena, std::string* out_error = nullptr);

  // Entity Blueprints (v1 Gates + v2 Library) & Scenarios
  [[nodiscard]] std::vector<EntityDefinitionRecord> list_entity_definitions();
  [[nodiscard]] std::vector<ScenarioRecord> list_scenarios(const std::string& optional_arena_id = "");
  [[nodiscard]] std::optional<ScenarioRecord> get_scenario(const std::string& scenario_id);
  bool upsert_scenario(ScenarioRecord& io_scenario, std::string* out_error = nullptr);
  bool delete_scenario(const std::string& scenario_id, std::string* out_error = nullptr);
  bool export_arena_and_scenario_manifest(
      const std::string& scenario_id,
      const std::string& out_manifest_json_path,
      std::string* out_error = nullptr);

  // Event Sessions, Splits, Laps & Blackbox Index
  bool create_event_session(EventSessionRecord& io_session, std::string* out_error = nullptr);
  bool update_event_session_state(
      const std::string& session_id,
      const std::string& new_state,
      std::uint64_t started_at_us,
      std::uint64_t ended_at_us);
  bool update_participant_progress(const SessionParticipantRecord& participant);
  bool insert_race_gate_split(RaceGateSplitRecord& io_split);
  bool insert_race_lap(RaceLapRecord& io_lap);
  bool insert_blackbox_artifact(BlackboxArtifactRecord& io_artifact);

  [[nodiscard]] std::vector<EventSessionRecord> list_event_sessions(int limit = 50);
  [[nodiscard]] std::optional<EventSessionRecord> get_event_session(const std::string& session_id);
  [[nodiscard]] std::vector<RaceGateSplitRecord> list_session_splits(const std::string& session_id);
  [[nodiscard]] std::vector<RaceLapRecord> list_session_laps(const std::string& session_id);
  [[nodiscard]] std::vector<BlackboxArtifactRecord> list_blackbox_artifacts(
      const std::string& optional_session_id = "");

 private:
  bool initialize_schema_locked(std::string* out_error);
  bool seed_defaults_locked(std::string* out_error);

  mutable std::mutex mu_;
  sqlite3* db_ = nullptr;
};

}  // namespace ar_fpv::gsd
