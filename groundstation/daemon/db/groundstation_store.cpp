#include "groundstation_store.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <random>

#include <Eigen/Geometry>
#include <sqlite3.h>

#include "../scenario/scenario_game_modes.hpp"
#include "ar_fpv/visual_design/asset_catalog.hpp"
#include "virtual_entity_geometry.hpp"

namespace ar_fpv::gsd {
namespace {

nlohmann::json rates_to_json(const AcroRatesDto& r) {
  return {
      {"center_sensitivity_deg_s", r.center_sensitivity_deg_s},
      {"max_rate_deg_s", r.max_rate_deg_s},
      {"expo", r.expo},
      {"stick_deadband", r.stick_deadband},
  };
}

AcroRatesDto rates_from_json(const nlohmann::json& j, double def_center, double def_max, double def_expo) {
  AcroRatesDto r{def_center, def_max, def_expo, 0.015};
  if (!j.is_object()) return r;
  r.center_sensitivity_deg_s = j.value("center_sensitivity_deg_s", def_center);
  r.max_rate_deg_s = j.value("max_rate_deg_s", def_max);
  r.expo = j.value("expo", def_expo);
  r.stick_deadband = j.value("stick_deadband", 0.015);
  return r;
}

nlohmann::json parse_json_or_obj(const char* txt) {
  if (txt == nullptr || txt[0] == '\0') return nlohmann::json::object();
  try {
    return nlohmann::json::parse(txt);
  } catch (...) {
    return nlohmann::json::object();
  }
}

std::string col_text(sqlite3_stmt* st, int idx) {
  const unsigned char* p = sqlite3_column_text(st, idx);
  return (p != nullptr) ? reinterpret_cast<const char*>(p) : std::string{};
}

bool exec_sql(sqlite3* db, const char* sql, std::string* out_err) {
  char* errmsg = nullptr;
  const int rc = sqlite3_exec(db, sql, nullptr, nullptr, &errmsg);
  if (rc != SQLITE_OK) {
    if (out_err != nullptr) {
      *out_err = (errmsg != nullptr) ? errmsg : sqlite3_errstr(rc);
    }
    if (errmsg != nullptr) sqlite3_free(errmsg);
    return false;
  }
  return true;
}

}  // namespace

nlohmann::json to_json_dto(const StationSettingsRecord& r) {
  return {
      {"backend_mode", r.backend_mode},
      {"wfb_config", r.wfb_config},
      {"rtk_base_config", r.rtk_base_config},
      {"drm_outputs", r.drm_outputs},
      {"tile_providers", r.tile_providers},
      {"updated_at_ms", r.updated_at_ms},
  };
}

nlohmann::json to_json_dto(const PilotRecord& r) {
  return {
      {"pilot_id", r.pilot_id},
      {"callsign", r.callsign},
      {"display_name", r.display_name},
      {"accent_color_hex", r.accent_color_hex},
      {"channel_map", r.channel_map},
      {"roll_rates", rates_to_json(r.roll_rates)},
      {"pitch_rates", rates_to_json(r.pitch_rates)},
      {"yaw_rates", rates_to_json(r.yaw_rates)},
      {"created_at_ms", r.created_at_ms},
      {"is_archived", r.is_archived},
  };
}

nlohmann::json to_json_dto(const RadioRecord& r) {
  return {
      {"radio_id", r.radio_id},
      {"friendly_name", r.friendly_name},
      {"elrs_uid_hex", r.elrs_uid_hex},
      {"elrs_model_id", r.elrs_model_id},
      {"usb_hid_fingerprint", r.usb_hid_fingerprint},
      {"default_pilot_id", r.default_pilot_id},
      {"last_seen_at_ms", r.last_seen_at_ms},
  };
}

nlohmann::json to_json_dto(const DroneRecord& r) {
  return {
      {"drone_id", r.drone_id},
      {"callsign", r.callsign},
      {"hardware_serial", r.hardware_serial},
      {"som_profile", r.som_profile},
      {"wfb_link_id", r.wfb_link_id},
      {"mavlink_sysid", r.mavlink_sysid},
      {"intrinsics", r.intrinsics_json},
      {"p_body_cam_flu_m", r.p_body_cam_flu_m},
      {"p_body_gnss_flu_m", r.p_body_gnss_flu_m},
      {"bound_radio_id", r.bound_radio_id},
      {"last_pilot_id", r.last_pilot_id},
      {"last_pad_calibration", r.last_pad_calibration_json},
      {"cumulative_flight_s", r.cumulative_flight_s},
  };
}

nlohmann::json to_json_dto(const RecommendedPilotMatch& r) {
  return {
      {"drone_id", r.drone_id},
      {"pilot_id", r.pilot_id},
      {"radio_id", r.radio_id},
      {"match_reason", r.match_reason},
  };
}

nlohmann::json to_json_dto(const ArenaRecord& r) {
  return {
      {"arena_id", r.arena_id},
      {"name", r.name},
      {"pad_lat_deg", r.pad_lat_deg},
      {"pad_lon_deg", r.pad_lon_deg},
      {"pad_alt_ellipsoid_m", r.pad_alt_ellipsoid_m},
      {"geofence_geojson", r.geofence_geojson},
      {"min_alt_enu_m", r.min_alt_enu_m},
      {"max_alt_enu_m", r.max_alt_enu_m},
      {"safety_inset_m", r.safety_inset_m},
      {"calib_board_layout", r.calib_board_layout_json},
      {"scanned_glb_path", r.scanned_glb_path},
      {"mesh_quality", r.mesh_quality_json},
      {"created_at_ms", r.created_at_ms},
      {"updated_at_ms", r.updated_at_ms > 0 ? r.updated_at_ms : r.created_at_ms},
  };
}

nlohmann::json to_json_dto(const EntityDefinitionRecord& r) {
  return {
      {"def_id", r.def_id},
      {"category", r.category},
      {"display_name", r.display_name},
      {"description", r.description},
      {"capabilities", r.capabilities_json},
      {"param_schema", r.param_schema_json},
      {"default_params", r.default_params_json},
      {"mesh_source", r.mesh_source_json},
      {"collider", r.collider_json},
      {"default_animation", r.default_animation_json},
      {"behaviors_schema", r.behaviors_schema_json},
      {"v1_enabled", r.v1_enabled},
  };
}

nlohmann::json to_json_dto(const ScenarioEntityRecord& r) {
  nlohmann::json j = {
      {"instance_id", r.instance_id},
      {"scenario_id", r.scenario_id},
      {"parent_id", r.parent_id},
      {"node_kind", r.node_kind},
      {"def_id", r.def_id},
      {"label", r.label},
      {"pos_enu_m", r.pos_enu_m},
      {"quat_enu_xyzw", r.quat_enu_xyzw},
      {"scale_xyz", r.scale_xyz},
      {"placement_mode", r.placement_mode},
      {"param_overrides", r.param_overrides_json},
      {"animation_override", r.animation_override_json},
      {"behaviors_override", r.behaviors_override_json},
  };
  if (r.sequence_index.has_value()) {
    j["sequence_index"] = *r.sequence_index;
  } else {
    j["sequence_index"] = nullptr;
  }
  return j;
}

nlohmann::json to_json_dto(const ScenarioRecord& r) {
  nlohmann::json ents = nlohmann::json::array();
  for (const auto& e : r.entities) ents.push_back(to_json_dto(e));
  const auto graph = ResolvedSceneGraph::build(r.entities);
  const auto resolved_mode = IGameModeDefinition::parse_or_migrate(r, graph);
  return {
      {"scenario_id", r.scenario_id},
      {"arena_id", r.arena_id},
      {"name", r.name},
      {"scenario_type", r.scenario_type},
      {"rules", r.rules_json},
      {"game_mode", resolved_mode ? resolved_mode->to_json() : r.game_mode_json},
      {"entities", std::move(ents)},
      {"created_at_ms", r.created_at_ms},
      {"updated_at_ms", r.updated_at_ms},
  };
}

nlohmann::json to_json_dto(const SessionParticipantRecord& r) {
  return {
      {"participant_id", r.participant_id},
      {"session_id", r.session_id},
      {"drone_id", r.drone_id},
      {"pilot_id", r.pilot_id},
      {"radio_id", r.radio_id},
      {"drm_connector", r.drm_connector},
      {"status", r.status},
      {"laps_completed", r.laps_completed},
      {"total_race_time_us", r.total_race_time_us},
      {"best_lap_time_us", r.best_lap_time_us},
      {"penalty_time_us", r.penalty_time_us},
      {"violation_count", r.violation_count},
      {"finish_rank", r.finish_rank},
  };
}

nlohmann::json to_json_dto(const EventSessionRecord& r) {
  nlohmann::json parts = nlohmann::json::array();
  for (const auto& p : r.participants) parts.push_back(to_json_dto(p));
  return {
      {"session_id", r.session_id},
      {"scenario_id", r.scenario_id},
      {"arena_id", r.arena_id},
      {"backend_mode", r.backend_mode},
      {"state", r.state},
      {"started_at_us", r.started_at_us},
      {"ended_at_us", r.ended_at_us},
      {"blackbox_dir", r.blackbox_dir},
      {"participants", std::move(parts)},
  };
}

nlohmann::json to_json_dto(const RaceGateSplitRecord& r) {
  return {
      {"split_id", r.split_id},
      {"session_id", r.session_id},
      {"participant_id", r.participant_id},
      {"pilot_id", r.pilot_id},
      {"drone_id", r.drone_id},
      {"lap_number", r.lap_number},
      {"from_gate_seq", r.from_gate_seq},
      {"to_gate_seq", r.to_gate_seq},
      {"t_cross_steady_us", r.t_cross_steady_us},
      {"t_exp_mid_us", r.t_exp_mid_us},
      {"split_duration_us", r.split_duration_us},
      {"crossing_speed_mps", r.crossing_speed_mps},
      {"portal_offset_y_m", r.portal_offset_y_m},
      {"portal_offset_z_m", r.portal_offset_z_m},
  };
}

nlohmann::json to_json_dto(const RaceLapRecord& r) {
  return {
      {"lap_id", r.lap_id},
      {"session_id", r.session_id},
      {"participant_id", r.participant_id},
      {"pilot_id", r.pilot_id},
      {"drone_id", r.drone_id},
      {"lap_number", r.lap_number},
      {"lap_duration_us", r.lap_duration_us},
      {"is_clean_lap", r.is_clean_lap},
      {"mean_speed_mps", r.mean_speed_mps},
      {"peak_omega_deg_s", r.peak_omega_deg_s},
      {"peak_accel_g", r.peak_accel_g},
  };
}

nlohmann::json to_json_dto(const BlackboxArtifactRecord& r) {
  return {
      {"artifact_id", r.artifact_id},
      {"session_id", r.session_id},
      {"participant_id", r.participant_id},
      {"drone_id", r.drone_id},
      {"pilot_id", r.pilot_id},
      {"video_sei_h265_path", r.video_sei_h265_path},
      {"telemetry_jsonl_path", r.telemetry_jsonl_path},
      {"fc_rc_jsonl_path", r.fc_rc_jsonl_path},
      {"events_jsonl_path", r.events_jsonl_path},
      {"perf_report_json_path", r.perf_report_json_path},
      {"recorded_frames", r.recorded_frames},
      {"coasted_frames", r.coasted_frames},
      {"wfb_fec_recovered_pkts", r.wfb_fec_recovered_pkts},
      {"wfb_lost_pkts", r.wfb_lost_pkts},
      {"total_bytes", r.total_bytes},
  };
}

GroundstationStore::~GroundstationStore() { close(); }

std::string GroundstationStore::generate_uuid() {
  thread_local std::mt19937_64 rng{std::random_device{}()};
  std::uniform_int_distribution<std::uint64_t> dist;
  const std::uint64_t a = dist(rng);
  const std::uint64_t b = dist(rng);
  char buf[40];
  std::snprintf(
      buf, sizeof(buf), "%08x-%04x-4%03x-%04x-%012llx",
      static_cast<unsigned>(a >> 32),
      static_cast<unsigned>((a >> 16) & 0xFFFFu),
      static_cast<unsigned>(a & 0x0FFFu),
      static_cast<unsigned>(((b >> 48) & 0x3FFFu) | 0x8000u),
      static_cast<unsigned long long>(b & 0xFFFFFFFFFFFFULL));
  return std::string(buf);
}

std::int64_t GroundstationStore::now_epoch_ms() noexcept {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

bool GroundstationStore::open(const std::string& sqlite_path, std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ != nullptr) {
    sqlite3_close(db_);
    db_ = nullptr;
  }
  if (sqlite_path != ":memory:") {
    const auto parent = std::filesystem::path(sqlite_path).parent_path();
    if (!parent.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(parent, ec);
    }
  }
  const int rc = sqlite3_open_v2(
      sqlite_path.c_str(),
      &db_,
      SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_FULLMUTEX,
      nullptr);
  if (rc != SQLITE_OK) {
    if (out_error != nullptr) *out_error = sqlite3_errstr(rc);
    if (db_ != nullptr) {
      sqlite3_close(db_);
      db_ = nullptr;
    }
    return false;
  }
  sqlite3_busy_timeout(db_, 3000);
  if (!exec_sql(db_, "PRAGMA journal_mode=WAL; PRAGMA foreign_keys=ON;", out_error)) {
    return false;
  }
  if (!initialize_schema_locked(out_error)) {
    return false;
  }
  return seed_defaults_locked(out_error);
}

void GroundstationStore::close() noexcept {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ != nullptr) {
    sqlite3_close(db_);
    db_ = nullptr;
  }
}

bool GroundstationStore::initialize_schema_locked(std::string* out_error) {
  const char* schema_sql = R"SQL(
CREATE TABLE IF NOT EXISTS station_settings (
  singleton_id INTEGER PRIMARY KEY CHECK (singleton_id = 1),
  backend_mode TEXT NOT NULL,
  wfb_config_json TEXT NOT NULL,
  rtk_base_config_json TEXT NOT NULL,
  drm_outputs_json TEXT NOT NULL,
  tile_providers_json TEXT NOT NULL,
  updated_at_ms INTEGER NOT NULL
);

CREATE TABLE IF NOT EXISTS pilots (
  pilot_id TEXT PRIMARY KEY,
  callsign TEXT NOT NULL UNIQUE,
  display_name TEXT NOT NULL,
  accent_color_hex TEXT NOT NULL,
  channel_map TEXT NOT NULL,
  roll_rates_json TEXT NOT NULL,
  pitch_rates_json TEXT NOT NULL,
  yaw_rates_json TEXT NOT NULL,
  created_at_ms INTEGER NOT NULL,
  is_archived INTEGER NOT NULL DEFAULT 0
);

CREATE TABLE IF NOT EXISTS radios (
  radio_id TEXT PRIMARY KEY,
  friendly_name TEXT NOT NULL,
  elrs_uid_hex TEXT NOT NULL DEFAULT '',
  elrs_model_id INTEGER NOT NULL DEFAULT 0,
  usb_hid_fingerprint TEXT NOT NULL DEFAULT '',
  default_pilot_id TEXT NOT NULL DEFAULT '',
  last_seen_at_ms INTEGER NOT NULL DEFAULT 0
);

CREATE TABLE IF NOT EXISTS drones (
  drone_id TEXT PRIMARY KEY,
  callsign TEXT NOT NULL UNIQUE,
  hardware_serial TEXT NOT NULL DEFAULT '',
  som_profile TEXT NOT NULL,
  wfb_link_id INTEGER NOT NULL,
  mavlink_sysid INTEGER NOT NULL,
  intrinsics_json TEXT NOT NULL,
  p_body_cam_flu_json TEXT NOT NULL,
  p_body_gnss_flu_json TEXT NOT NULL,
  bound_radio_id TEXT NOT NULL DEFAULT '',
  last_pilot_id TEXT NOT NULL DEFAULT '',
  last_pad_calibration_json TEXT NOT NULL DEFAULT '{}',
  cumulative_flight_s REAL NOT NULL DEFAULT 0.0
);

CREATE TABLE IF NOT EXISTS arenas (
  arena_id TEXT PRIMARY KEY,
  name TEXT NOT NULL,
  pad_lat_deg REAL NOT NULL,
  pad_lon_deg REAL NOT NULL,
  pad_alt_ellipsoid_m REAL NOT NULL,
  geofence_geojson TEXT NOT NULL,
  min_alt_enu_m REAL NOT NULL,
  max_alt_enu_m REAL NOT NULL,
  safety_inset_m REAL NOT NULL,
  calib_board_layout_json TEXT NOT NULL,
  scanned_glb_path TEXT NOT NULL DEFAULT '',
  mesh_quality_json TEXT NOT NULL DEFAULT '{}',
  created_at_ms INTEGER NOT NULL,
  updated_at_ms INTEGER NOT NULL DEFAULT 0
);

CREATE TABLE IF NOT EXISTS entity_definitions (
  def_id TEXT PRIMARY KEY,
  category TEXT NOT NULL,
  display_name TEXT NOT NULL,
  description TEXT NOT NULL DEFAULT '',
  capabilities_json TEXT NOT NULL DEFAULT '[]',
  param_schema_json TEXT NOT NULL DEFAULT '[]',
  default_params_json TEXT NOT NULL DEFAULT '{}',
  mesh_source_json TEXT NOT NULL,
  collider_json TEXT NOT NULL,
  default_animation_json TEXT NOT NULL,
  behaviors_schema_json TEXT NOT NULL,
  v1_enabled INTEGER NOT NULL DEFAULT 1
);

CREATE TABLE IF NOT EXISTS scenarios (
  scenario_id TEXT PRIMARY KEY,
  arena_id TEXT NOT NULL,
  name TEXT NOT NULL,
  scenario_type TEXT NOT NULL,
  rules_json TEXT NOT NULL,
  game_mode_json TEXT NOT NULL DEFAULT '{}',
  created_at_ms INTEGER NOT NULL,
  updated_at_ms INTEGER NOT NULL
);

CREATE TABLE IF NOT EXISTS scenario_entities (
  instance_id TEXT NOT NULL,
  scenario_id TEXT NOT NULL,
  parent_id TEXT NOT NULL DEFAULT '',
  node_kind TEXT NOT NULL DEFAULT 'asset',
  def_id TEXT NOT NULL,
  label TEXT NOT NULL,
  sequence_index INTEGER,
  pos_x_enu_m REAL NOT NULL,
  pos_y_enu_m REAL NOT NULL,
  pos_z_enu_m REAL NOT NULL,
  quat_x REAL NOT NULL,
  quat_y REAL NOT NULL,
  quat_z REAL NOT NULL,
  quat_w REAL NOT NULL,
  scale_x REAL NOT NULL,
  scale_y REAL NOT NULL,
  scale_z REAL NOT NULL,
  placement_mode TEXT NOT NULL,
  param_overrides_json TEXT NOT NULL DEFAULT '{}',
  animation_override_json TEXT NOT NULL,
  behaviors_override_json TEXT NOT NULL,
  PRIMARY KEY(scenario_id, instance_id),
  FOREIGN KEY(scenario_id) REFERENCES scenarios(scenario_id) ON DELETE CASCADE
);

CREATE TABLE IF NOT EXISTS event_sessions (
  session_id TEXT PRIMARY KEY,
  scenario_id TEXT NOT NULL,
  arena_id TEXT NOT NULL,
  backend_mode TEXT NOT NULL,
  state TEXT NOT NULL,
  started_at_us INTEGER NOT NULL DEFAULT 0,
  ended_at_us INTEGER NOT NULL DEFAULT 0,
  blackbox_dir TEXT NOT NULL DEFAULT ''
);

CREATE TABLE IF NOT EXISTS session_participants (
  participant_id TEXT PRIMARY KEY,
  session_id TEXT NOT NULL,
  drone_id TEXT NOT NULL,
  pilot_id TEXT NOT NULL,
  radio_id TEXT NOT NULL DEFAULT '',
  drm_connector TEXT NOT NULL DEFAULT '',
  status TEXT NOT NULL,
  laps_completed INTEGER NOT NULL DEFAULT 0,
  total_race_time_us INTEGER NOT NULL DEFAULT 0,
  best_lap_time_us INTEGER NOT NULL DEFAULT 0,
  penalty_time_us INTEGER NOT NULL DEFAULT 0,
  violation_count INTEGER NOT NULL DEFAULT 0,
  finish_rank INTEGER NOT NULL DEFAULT 0,
  FOREIGN KEY(session_id) REFERENCES event_sessions(session_id) ON DELETE CASCADE
);

CREATE TABLE IF NOT EXISTS race_gate_splits (
  split_id INTEGER PRIMARY KEY AUTOINCREMENT,
  session_id TEXT NOT NULL,
  participant_id TEXT NOT NULL,
  pilot_id TEXT NOT NULL,
  drone_id TEXT NOT NULL,
  lap_number INTEGER NOT NULL,
  from_gate_seq INTEGER NOT NULL,
  to_gate_seq INTEGER NOT NULL,
  t_cross_steady_us INTEGER NOT NULL,
  t_exp_mid_us INTEGER NOT NULL,
  split_duration_us INTEGER NOT NULL,
  crossing_speed_mps REAL NOT NULL,
  portal_offset_y_m REAL NOT NULL,
  portal_offset_z_m REAL NOT NULL
);

CREATE INDEX IF NOT EXISTS idx_splits_session ON race_gate_splits(session_id, participant_id);
CREATE INDEX IF NOT EXISTS idx_splits_pilot ON race_gate_splits(pilot_id);

CREATE TABLE IF NOT EXISTS race_laps (
  lap_id INTEGER PRIMARY KEY AUTOINCREMENT,
  session_id TEXT NOT NULL,
  participant_id TEXT NOT NULL,
  pilot_id TEXT NOT NULL,
  drone_id TEXT NOT NULL,
  lap_number INTEGER NOT NULL,
  lap_duration_us INTEGER NOT NULL,
  is_clean_lap INTEGER NOT NULL,
  mean_speed_mps REAL NOT NULL,
  peak_omega_deg_s REAL NOT NULL,
  peak_accel_g REAL NOT NULL
);

CREATE INDEX IF NOT EXISTS idx_laps_session ON race_laps(session_id, lap_duration_us);
CREATE INDEX IF NOT EXISTS idx_laps_pilot ON race_laps(pilot_id, lap_duration_us);

CREATE TABLE IF NOT EXISTS blackbox_artifacts (
  artifact_id TEXT PRIMARY KEY,
  session_id TEXT NOT NULL,
  participant_id TEXT NOT NULL,
  drone_id TEXT NOT NULL,
  pilot_id TEXT NOT NULL,
  video_sei_h265_path TEXT NOT NULL,
  telemetry_jsonl_path TEXT NOT NULL,
  fc_rc_jsonl_path TEXT NOT NULL,
  events_jsonl_path TEXT NOT NULL,
  perf_report_json_path TEXT NOT NULL,
  recorded_frames INTEGER NOT NULL,
  coasted_frames INTEGER NOT NULL,
  wfb_fec_recovered_pkts INTEGER NOT NULL,
  wfb_lost_pkts INTEGER NOT NULL,
  total_bytes INTEGER NOT NULL
);
)SQL";
  if (!exec_sql(db_, schema_sql, out_error)) {
    return false;
  }
  // Idempotent v1 -> v2 schema migrations for pre-existing SQLite databases
  static constexpr const char* kAlterCols[] = {
      "ALTER TABLE entity_definitions ADD COLUMN description TEXT NOT NULL DEFAULT '';",
      "ALTER TABLE entity_definitions ADD COLUMN capabilities_json TEXT NOT NULL DEFAULT '[]';",
      "ALTER TABLE entity_definitions ADD COLUMN param_schema_json TEXT NOT NULL DEFAULT '[]';",
      "ALTER TABLE entity_definitions ADD COLUMN default_params_json TEXT NOT NULL DEFAULT '{}';",
      "ALTER TABLE scenarios ADD COLUMN game_mode_json TEXT NOT NULL DEFAULT '{}';",
      "ALTER TABLE scenario_entities ADD COLUMN parent_id TEXT NOT NULL DEFAULT '';",
      "ALTER TABLE scenario_entities ADD COLUMN node_kind TEXT NOT NULL DEFAULT 'asset';",
      "ALTER TABLE scenario_entities ADD COLUMN param_overrides_json TEXT NOT NULL DEFAULT '{}';",
      "ALTER TABLE session_participants ADD COLUMN penalty_time_us INTEGER NOT NULL DEFAULT 0;",
      "ALTER TABLE session_participants ADD COLUMN violation_count INTEGER NOT NULL DEFAULT 0;",
      "ALTER TABLE arenas ADD COLUMN updated_at_ms INTEGER NOT NULL DEFAULT 0;",
  };
  for (const char* alt : kAlterCols) {
    (void)exec_sql(db_, alt, nullptr);
  }
  return true;
}

bool GroundstationStore::seed_defaults_locked(std::string* out_error) {
  // 1. Ensure singleton station_settings exists
  {
    sqlite3_stmt* st = nullptr;
    sqlite3_prepare_v2(db_, "SELECT COUNT(*) FROM station_settings;", -1, &st, nullptr);
    int count = 0;
    if (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
      count = sqlite3_column_int(st, 0);
    }
    if (st != nullptr) sqlite3_finalize(st);
    if (count == 0) {
      StationSettingsRecord def{};
      def.updated_at_ms = now_epoch_ms();
      sqlite3_stmt* ins = nullptr;
      sqlite3_prepare_v2(
          db_,
          "INSERT INTO station_settings(singleton_id, backend_mode, wfb_config_json, "
          "rtk_base_config_json, drm_outputs_json, tile_providers_json, updated_at_ms) "
          "VALUES(1, ?1, ?2, ?3, ?4, ?5, ?6);",
          -1, &ins, nullptr);
      const std::string wfb = def.wfb_config.dump();
      const std::string rtk = def.rtk_base_config.dump();
      const std::string drm = def.drm_outputs.dump();
      const std::string tile = def.tile_providers.dump();
      sqlite3_bind_text(ins, 1, def.backend_mode.c_str(), -1, SQLITE_TRANSIENT);
      sqlite3_bind_text(ins, 2, wfb.c_str(), -1, SQLITE_TRANSIENT);
      sqlite3_bind_text(ins, 3, rtk.c_str(), -1, SQLITE_TRANSIENT);
      sqlite3_bind_text(ins, 4, drm.c_str(), -1, SQLITE_TRANSIENT);
      sqlite3_bind_text(ins, 5, tile.c_str(), -1, SQLITE_TRANSIENT);
      sqlite3_bind_int64(ins, 6, def.updated_at_ms);
      const int rc = sqlite3_step(ins);
      sqlite3_finalize(ins);
      if (rc != SQLITE_DONE) {
        if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
        return false;
      }
    }
  }

  // 2. Hydrate canonical AssetCatalog blueprints from shared C++ `ar_fpv_visual_design` library
  for (const auto& bp : visual_design::AssetCatalog::builtin_blueprints()) {
    const nlohmann::json dto = bp.to_entity_definition_dto_json();
    sqlite3_stmt* st = nullptr;
    sqlite3_prepare_v2(
        db_,
        "INSERT OR REPLACE INTO entity_definitions(def_id, category, display_name, description, "
        "capabilities_json, param_schema_json, default_params_json, mesh_source_json, "
        "collider_json, default_animation_json, behaviors_schema_json, v1_enabled) "
        "VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, ?12);",
        -1, &st, nullptr);
    const std::string caps = dto["capabilities"].dump();
    const std::string pschema = dto["param_schema"].dump();
    const std::string dparams = dto["default_params"].dump();
    const std::string ms = dto["mesh_source"].dump();
    const std::string cj = dto["collider"].dump();
    const std::string aj = dto["default_animation"].dump();
    const std::string bj = dto["behaviors_schema"].dump();
    sqlite3_bind_text(st, 1, bp.def_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(st, 2, bp.category.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(st, 3, bp.display_name.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(st, 4, bp.description.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(st, 5, caps.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(st, 6, pschema.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(st, 7, dparams.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(st, 8, ms.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(st, 9, cj.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(st, 10, aj.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(st, 11, bj.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_int(st, 12, bp.v1_enabled ? 1 : 0);
    const int rc = sqlite3_step(st);
    sqlite3_finalize(st);
    if (rc != SQLITE_DONE) {
      if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
      return false;
    }
  }
  return true;
}

StationSettingsRecord GroundstationStore::get_station_settings() {
  std::lock_guard<std::mutex> lk(mu_);
  StationSettingsRecord r{};
  if (db_ == nullptr) return r;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "SELECT backend_mode, wfb_config_json, rtk_base_config_json, drm_outputs_json, "
      "tile_providers_json, updated_at_ms FROM station_settings WHERE singleton_id = 1;",
      -1, &st, nullptr);
  if (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    r.backend_mode = col_text(st, 0);
    r.wfb_config = parse_json_or_obj(reinterpret_cast<const char*>(sqlite3_column_text(st, 1)));
    r.rtk_base_config = parse_json_or_obj(reinterpret_cast<const char*>(sqlite3_column_text(st, 2)));
    r.drm_outputs = parse_json_or_obj(reinterpret_cast<const char*>(sqlite3_column_text(st, 3)));
    r.tile_providers = parse_json_or_obj(reinterpret_cast<const char*>(sqlite3_column_text(st, 4)));
    r.updated_at_ms = sqlite3_column_int64(st, 5);
  }
  if (st != nullptr) sqlite3_finalize(st);
  return r;
}

bool GroundstationStore::save_station_settings(
    const StationSettingsRecord& settings,
    std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "UPDATE station_settings SET backend_mode=?1, wfb_config_json=?2, rtk_base_config_json=?3, "
      "drm_outputs_json=?4, tile_providers_json=?5, updated_at_ms=?6 WHERE singleton_id=1;",
      -1, &st, nullptr);
  const std::string wfb = settings.wfb_config.dump();
  const std::string rtk = settings.rtk_base_config.dump();
  const std::string drm = settings.drm_outputs.dump();
  const std::string tile = settings.tile_providers.dump();
  sqlite3_bind_text(st, 1, settings.backend_mode.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 2, wfb.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 3, rtk.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 4, drm.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 5, tile.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int64(st, 6, now_epoch_ms());
  const int rc = sqlite3_step(st);
  sqlite3_finalize(st);
  if (rc != SQLITE_DONE) {
    if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
    return false;
  }
  return true;
}

std::vector<PilotRecord> GroundstationStore::list_pilots(bool include_archived) {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<PilotRecord> out;
  if (db_ == nullptr) return out;
  const char* sql = include_archived
                        ? "SELECT pilot_id, callsign, display_name, accent_color_hex, channel_map, "
                          "roll_rates_json, pitch_rates_json, yaw_rates_json, created_at_ms, is_archived "
                          "FROM pilots ORDER BY created_at_ms ASC;"
                        : "SELECT pilot_id, callsign, display_name, accent_color_hex, channel_map, "
                          "roll_rates_json, pitch_rates_json, yaw_rates_json, created_at_ms, is_archived "
                          "FROM pilots WHERE is_archived = 0 ORDER BY created_at_ms ASC;";
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(db_, sql, -1, &st, nullptr);
  while (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    PilotRecord p{};
    p.pilot_id = col_text(st, 0);
    p.callsign = col_text(st, 1);
    p.display_name = col_text(st, 2);
    p.accent_color_hex = col_text(st, 3);
    p.channel_map = col_text(st, 4);
    p.roll_rates = rates_from_json(parse_json_or_obj(col_text(st, 5).c_str()), 180.0, 540.0, 0.35);
    p.pitch_rates = rates_from_json(parse_json_or_obj(col_text(st, 6).c_str()), 180.0, 540.0, 0.35);
    p.yaw_rates = rates_from_json(parse_json_or_obj(col_text(st, 7).c_str()), 160.0, 420.0, 0.25);
    p.created_at_ms = sqlite3_column_int64(st, 8);
    p.is_archived = sqlite3_column_int(st, 9) != 0;
    out.push_back(std::move(p));
  }
  if (st != nullptr) sqlite3_finalize(st);
  return out;
}

std::optional<PilotRecord> GroundstationStore::get_pilot(const std::string& pilot_id) {
  for (auto& p : list_pilots(true)) {
    if (p.pilot_id == pilot_id) return p;
  }
  return std::nullopt;
}

bool GroundstationStore::upsert_pilot(PilotRecord& io_pilot, std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  if (io_pilot.pilot_id.empty()) io_pilot.pilot_id = generate_uuid();
  if (io_pilot.created_at_ms == 0) io_pilot.created_at_ms = now_epoch_ms();
  if (io_pilot.display_name.empty()) io_pilot.display_name = io_pilot.callsign;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "INSERT INTO pilots(pilot_id, callsign, display_name, accent_color_hex, channel_map, "
      "roll_rates_json, pitch_rates_json, yaw_rates_json, created_at_ms, is_archived) "
      "VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10) "
      "ON CONFLICT(pilot_id) DO UPDATE SET "
      "callsign=excluded.callsign, display_name=excluded.display_name, "
      "accent_color_hex=excluded.accent_color_hex, channel_map=excluded.channel_map, "
      "roll_rates_json=excluded.roll_rates_json, pitch_rates_json=excluded.pitch_rates_json, "
      "yaw_rates_json=excluded.yaw_rates_json, is_archived=excluded.is_archived;",
      -1, &st, nullptr);
  const std::string rr = rates_to_json(io_pilot.roll_rates).dump();
  const std::string pr = rates_to_json(io_pilot.pitch_rates).dump();
  const std::string yr = rates_to_json(io_pilot.yaw_rates).dump();
  sqlite3_bind_text(st, 1, io_pilot.pilot_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 2, io_pilot.callsign.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 3, io_pilot.display_name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 4, io_pilot.accent_color_hex.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 5, io_pilot.channel_map.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 6, rr.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 7, pr.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 8, yr.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int64(st, 9, io_pilot.created_at_ms);
  sqlite3_bind_int(st, 10, io_pilot.is_archived ? 1 : 0);
  const int rc = sqlite3_step(st);
  sqlite3_finalize(st);
  if (rc != SQLITE_DONE) {
    if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
    return false;
  }
  return true;
}

bool GroundstationStore::archive_pilot(const std::string& pilot_id) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(db_, "UPDATE pilots SET is_archived = 1 WHERE pilot_id = ?1;", -1, &st, nullptr);
  sqlite3_bind_text(st, 1, pilot_id.c_str(), -1, SQLITE_TRANSIENT);
  const int rc = sqlite3_step(st);
  sqlite3_finalize(st);
  return rc == SQLITE_DONE;
}

std::vector<RadioRecord> GroundstationStore::list_radios() {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<RadioRecord> out;
  if (db_ == nullptr) return out;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "SELECT radio_id, friendly_name, elrs_uid_hex, elrs_model_id, usb_hid_fingerprint, "
      "default_pilot_id, last_seen_at_ms FROM radios ORDER BY friendly_name ASC;",
      -1, &st, nullptr);
  while (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    RadioRecord r{};
    r.radio_id = col_text(st, 0);
    r.friendly_name = col_text(st, 1);
    r.elrs_uid_hex = col_text(st, 2);
    r.elrs_model_id = sqlite3_column_int(st, 3);
    r.usb_hid_fingerprint = col_text(st, 4);
    r.default_pilot_id = col_text(st, 5);
    r.last_seen_at_ms = sqlite3_column_int64(st, 6);
    out.push_back(std::move(r));
  }
  if (st != nullptr) sqlite3_finalize(st);
  return out;
}

std::optional<RadioRecord> GroundstationStore::get_radio(const std::string& radio_id) {
  for (auto& r : list_radios()) {
    if (r.radio_id == radio_id) return r;
  }
  return std::nullopt;
}

bool GroundstationStore::upsert_radio(RadioRecord& io_radio, std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  if (io_radio.radio_id.empty()) io_radio.radio_id = generate_uuid();
  if (io_radio.last_seen_at_ms == 0) io_radio.last_seen_at_ms = now_epoch_ms();
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "INSERT INTO radios(radio_id, friendly_name, elrs_uid_hex, elrs_model_id, "
      "usb_hid_fingerprint, default_pilot_id, last_seen_at_ms) "
      "VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7) "
      "ON CONFLICT(radio_id) DO UPDATE SET "
      "friendly_name=excluded.friendly_name, elrs_uid_hex=excluded.elrs_uid_hex, "
      "elrs_model_id=excluded.elrs_model_id, usb_hid_fingerprint=excluded.usb_hid_fingerprint, "
      "default_pilot_id=excluded.default_pilot_id, last_seen_at_ms=excluded.last_seen_at_ms;",
      -1, &st, nullptr);
  sqlite3_bind_text(st, 1, io_radio.radio_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 2, io_radio.friendly_name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 3, io_radio.elrs_uid_hex.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int(st, 4, io_radio.elrs_model_id);
  sqlite3_bind_text(st, 5, io_radio.usb_hid_fingerprint.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 6, io_radio.default_pilot_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int64(st, 7, io_radio.last_seen_at_ms);
  const int rc = sqlite3_step(st);
  sqlite3_finalize(st);
  if (rc != SQLITE_DONE) {
    if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
    return false;
  }
  return true;
}

std::vector<DroneRecord> GroundstationStore::list_drones() {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<DroneRecord> out;
  if (db_ == nullptr) return out;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "SELECT drone_id, callsign, hardware_serial, som_profile, wfb_link_id, mavlink_sysid, "
      "intrinsics_json, p_body_cam_flu_json, p_body_gnss_flu_json, bound_radio_id, last_pilot_id, "
      "last_pad_calibration_json, cumulative_flight_s FROM drones ORDER BY wfb_link_id ASC;",
      -1, &st, nullptr);
  while (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    DroneRecord d{};
    d.drone_id = col_text(st, 0);
    d.callsign = col_text(st, 1);
    d.hardware_serial = col_text(st, 2);
    d.som_profile = col_text(st, 3);
    d.wfb_link_id = sqlite3_column_int(st, 4);
    d.mavlink_sysid = sqlite3_column_int(st, 5);
    d.intrinsics_json = parse_json_or_obj(col_text(st, 6).c_str());
    const auto cam_j = nlohmann::json::parse(col_text(st, 7), nullptr, false);
    if (cam_j.is_array() && cam_j.size() == 3u) {
      d.p_body_cam_flu_m = {cam_j[0].get<double>(), cam_j[1].get<double>(), cam_j[2].get<double>()};
    }
    const auto gnss_j = nlohmann::json::parse(col_text(st, 8), nullptr, false);
    if (gnss_j.is_array() && gnss_j.size() == 3u) {
      d.p_body_gnss_flu_m = {gnss_j[0].get<double>(), gnss_j[1].get<double>(), gnss_j[2].get<double>()};
    }
    d.bound_radio_id = col_text(st, 9);
    d.last_pilot_id = col_text(st, 10);
    d.last_pad_calibration_json = parse_json_or_obj(col_text(st, 11).c_str());
    d.cumulative_flight_s = sqlite3_column_double(st, 12);
    out.push_back(std::move(d));
  }
  if (st != nullptr) sqlite3_finalize(st);
  return out;
}

std::optional<DroneRecord> GroundstationStore::get_drone(const std::string& drone_id) {
  for (auto& d : list_drones()) {
    if (d.drone_id == drone_id) return d;
  }
  return std::nullopt;
}

bool GroundstationStore::upsert_drone(DroneRecord& io_drone, std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  if (io_drone.drone_id.empty()) io_drone.drone_id = generate_uuid();
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "INSERT INTO drones(drone_id, callsign, hardware_serial, som_profile, wfb_link_id, "
      "mavlink_sysid, intrinsics_json, p_body_cam_flu_json, p_body_gnss_flu_json, bound_radio_id, "
      "last_pilot_id, last_pad_calibration_json, cumulative_flight_s) "
      "VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, ?12, ?13) "
      "ON CONFLICT(drone_id) DO UPDATE SET "
      "callsign=excluded.callsign, hardware_serial=excluded.hardware_serial, "
      "som_profile=excluded.som_profile, wfb_link_id=excluded.wfb_link_id, "
      "mavlink_sysid=excluded.mavlink_sysid, intrinsics_json=excluded.intrinsics_json, "
      "p_body_cam_flu_json=excluded.p_body_cam_flu_json, "
      "p_body_gnss_flu_json=excluded.p_body_gnss_flu_json, "
      "bound_radio_id=excluded.bound_radio_id, last_pilot_id=excluded.last_pilot_id, "
      "last_pad_calibration_json=excluded.last_pad_calibration_json, "
      "cumulative_flight_s=excluded.cumulative_flight_s;",
      -1, &st, nullptr);
  const std::string intr = io_drone.intrinsics_json.dump();
  const std::string cam = nlohmann::json(io_drone.p_body_cam_flu_m).dump();
  const std::string gnss = nlohmann::json(io_drone.p_body_gnss_flu_m).dump();
  const std::string pad = io_drone.last_pad_calibration_json.dump();
  sqlite3_bind_text(st, 1, io_drone.drone_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 2, io_drone.callsign.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 3, io_drone.hardware_serial.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 4, io_drone.som_profile.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int(st, 5, io_drone.wfb_link_id);
  sqlite3_bind_int(st, 6, io_drone.mavlink_sysid);
  sqlite3_bind_text(st, 7, intr.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 8, cam.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 9, gnss.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 10, io_drone.bound_radio_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 11, io_drone.last_pilot_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 12, pad.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_double(st, 13, io_drone.cumulative_flight_s);
  const int rc = sqlite3_step(st);
  sqlite3_finalize(st);
  if (rc != SQLITE_DONE) {
    if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
    return false;
  }
  return true;
}

bool GroundstationStore::record_drone_elrs_binding(
    const std::string& drone_id,
    const std::string& radio_id,
    const std::string& optional_pilot_id,
    std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  if (!radio_id.empty() && !optional_pilot_id.empty()) {
    sqlite3_stmt* rst = nullptr;
    sqlite3_prepare_v2(
        db_,
        "UPDATE radios SET default_pilot_id = ?1, last_seen_at_ms = ?2 WHERE radio_id = ?3;",
        -1, &rst, nullptr);
    sqlite3_bind_text(rst, 1, optional_pilot_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_int64(rst, 2, now_epoch_ms());
    sqlite3_bind_text(rst, 3, radio_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_step(rst);
    sqlite3_finalize(rst);
  }
  sqlite3_stmt* dst = nullptr;
  sqlite3_prepare_v2(
      db_,
      "UPDATE drones SET bound_radio_id = ?1, "
      "last_pilot_id = CASE WHEN ?2 != '' THEN ?2 ELSE last_pilot_id END "
      "WHERE drone_id = ?3;",
      -1, &dst, nullptr);
  sqlite3_bind_text(dst, 1, radio_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(dst, 2, optional_pilot_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(dst, 3, drone_id.c_str(), -1, SQLITE_TRANSIENT);
  const int rc = sqlite3_step(dst);
  sqlite3_finalize(dst);
  if (rc != SQLITE_DONE) {
    if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
    return false;
  }
  return true;
}

RecommendedPilotMatch GroundstationStore::resolve_recommended_pilot(const std::string& drone_id) {
  RecommendedPilotMatch match{};
  match.drone_id = drone_id;
  match.match_reason = "unassigned";
  const auto drone_opt = get_drone(drone_id);
  if (!drone_opt.has_value()) return match;

  match.radio_id = drone_opt->bound_radio_id;
  if (!drone_opt->bound_radio_id.empty()) {
    const auto radio_opt = get_radio(drone_opt->bound_radio_id);
    if (radio_opt.has_value() && !radio_opt->default_pilot_id.empty()) {
      const auto pilot_opt = get_pilot(radio_opt->default_pilot_id);
      if (pilot_opt.has_value() && !pilot_opt->is_archived) {
        match.pilot_id = pilot_opt->pilot_id;
        match.match_reason = "bound_radio";
        return match;
      }
    }
  }
  if (!drone_opt->last_pilot_id.empty()) {
    const auto pilot_opt = get_pilot(drone_opt->last_pilot_id);
    if (pilot_opt.has_value() && !pilot_opt->is_archived) {
      match.pilot_id = pilot_opt->pilot_id;
      match.match_reason = "last_assigned_pilot";
      return match;
    }
  }
  return match;
}

std::vector<ArenaRecord> GroundstationStore::list_arenas() {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<ArenaRecord> out;
  if (db_ == nullptr) return out;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "SELECT arena_id, name, pad_lat_deg, pad_lon_deg, pad_alt_ellipsoid_m, geofence_geojson, "
      "min_alt_enu_m, max_alt_enu_m, safety_inset_m, calib_board_layout_json, scanned_glb_path, "
      "mesh_quality_json, created_at_ms, updated_at_ms FROM arenas "
      "ORDER BY CASE WHEN scanned_glb_path != '' THEN 0 ELSE 1 END ASC, "
      "COALESCE(NULLIF(updated_at_ms, 0), created_at_ms) DESC, created_at_ms DESC;",
      -1, &st, nullptr);
  while (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    ArenaRecord a{};
    a.arena_id = col_text(st, 0);
    a.name = col_text(st, 1);
    a.pad_lat_deg = sqlite3_column_double(st, 2);
    a.pad_lon_deg = sqlite3_column_double(st, 3);
    a.pad_alt_ellipsoid_m = sqlite3_column_double(st, 4);
    a.geofence_geojson = col_text(st, 5);
    a.min_alt_enu_m = sqlite3_column_double(st, 6);
    a.max_alt_enu_m = sqlite3_column_double(st, 7);
    a.safety_inset_m = sqlite3_column_double(st, 8);
    a.calib_board_layout_json = parse_json_or_obj(col_text(st, 9).c_str());
    a.scanned_glb_path = col_text(st, 10);
    a.mesh_quality_json = parse_json_or_obj(col_text(st, 11).c_str());
    a.created_at_ms = sqlite3_column_int64(st, 12);
    a.updated_at_ms = sqlite3_column_int64(st, 13);
    if (a.updated_at_ms == 0) a.updated_at_ms = a.created_at_ms;
    out.push_back(std::move(a));
  }
  if (st != nullptr) sqlite3_finalize(st);
  return out;
}

std::optional<ArenaRecord> GroundstationStore::get_arena(const std::string& arena_id) {
  for (auto& a : list_arenas()) {
    if (a.arena_id == arena_id) return a;
  }
  return std::nullopt;
}

bool GroundstationStore::upsert_arena(ArenaRecord& io_arena, std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  if (io_arena.arena_id.empty()) io_arena.arena_id = generate_uuid();
  const std::int64_t now = now_epoch_ms();
  if (io_arena.created_at_ms == 0) io_arena.created_at_ms = now;
  io_arena.updated_at_ms = now;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "INSERT INTO arenas(arena_id, name, pad_lat_deg, pad_lon_deg, pad_alt_ellipsoid_m, "
      "geofence_geojson, min_alt_enu_m, max_alt_enu_m, safety_inset_m, calib_board_layout_json, "
      "scanned_glb_path, mesh_quality_json, created_at_ms, updated_at_ms) "
      "VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, ?12, ?13, ?14) "
      "ON CONFLICT(arena_id) DO UPDATE SET "
      "name=excluded.name, pad_lat_deg=excluded.pad_lat_deg, pad_lon_deg=excluded.pad_lon_deg, "
      "pad_alt_ellipsoid_m=excluded.pad_alt_ellipsoid_m, geofence_geojson=excluded.geofence_geojson, "
      "min_alt_enu_m=excluded.min_alt_enu_m, max_alt_enu_m=excluded.max_alt_enu_m, "
      "safety_inset_m=excluded.safety_inset_m, calib_board_layout_json=excluded.calib_board_layout_json, "
      "scanned_glb_path=excluded.scanned_glb_path, mesh_quality_json=excluded.mesh_quality_json, "
      "updated_at_ms=excluded.updated_at_ms;",
      -1, &st, nullptr);
  const std::string cb = io_arena.calib_board_layout_json.dump();
  const std::string mq = io_arena.mesh_quality_json.dump();
  sqlite3_bind_text(st, 1, io_arena.arena_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 2, io_arena.name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_double(st, 3, io_arena.pad_lat_deg);
  sqlite3_bind_double(st, 4, io_arena.pad_lon_deg);
  sqlite3_bind_double(st, 5, io_arena.pad_alt_ellipsoid_m);
  sqlite3_bind_text(st, 6, io_arena.geofence_geojson.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_double(st, 7, io_arena.min_alt_enu_m);
  sqlite3_bind_double(st, 8, io_arena.max_alt_enu_m);
  sqlite3_bind_double(st, 9, io_arena.safety_inset_m);
  sqlite3_bind_text(st, 10, cb.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 11, io_arena.scanned_glb_path.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 12, mq.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int64(st, 13, io_arena.created_at_ms);
  sqlite3_bind_int64(st, 14, io_arena.updated_at_ms);
  const int rc = sqlite3_step(st);
  sqlite3_finalize(st);
  if (rc != SQLITE_DONE) {
    if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
    return false;
  }
  return true;
}

std::vector<EntityDefinitionRecord> GroundstationStore::list_entity_definitions() {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<EntityDefinitionRecord> out;
  if (db_ == nullptr) return out;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "SELECT def_id, category, display_name, description, capabilities_json, param_schema_json, "
      "default_params_json, mesh_source_json, collider_json, "
      "default_animation_json, behaviors_schema_json, v1_enabled "
      "FROM entity_definitions ORDER BY v1_enabled DESC, category ASC, def_id ASC;",
      -1, &st, nullptr);
  while (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    EntityDefinitionRecord e{};
    e.def_id = col_text(st, 0);
    e.category = col_text(st, 1);
    e.display_name = col_text(st, 2);
    e.description = col_text(st, 3);
    const auto parse_arr = [](const std::string& txt) {
      if (txt.empty()) return nlohmann::json::array();
      auto j = nlohmann::json::parse(txt, nullptr, false);
      return j.is_array() ? j : nlohmann::json::array();
    };
    e.capabilities_json = parse_arr(col_text(st, 4));
    e.param_schema_json = parse_arr(col_text(st, 5));
    e.default_params_json = parse_json_or_obj(col_text(st, 6).c_str());
    e.mesh_source_json = parse_json_or_obj(col_text(st, 7).c_str());
    e.collider_json = parse_json_or_obj(col_text(st, 8).c_str());
    e.default_animation_json = parse_json_or_obj(col_text(st, 9).c_str());
    e.behaviors_schema_json = parse_json_or_obj(col_text(st, 10).c_str());
    e.v1_enabled = sqlite3_column_int(st, 11) != 0;
    out.push_back(std::move(e));
  }
  if (st != nullptr) sqlite3_finalize(st);
  return out;
}

std::vector<ScenarioRecord> GroundstationStore::list_scenarios(const std::string& optional_arena_id) {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<ScenarioRecord> out;
  if (db_ == nullptr) return out;
  sqlite3_stmt* st = nullptr;
  if (optional_arena_id.empty()) {
    sqlite3_prepare_v2(
        db_,
        "SELECT scenario_id, arena_id, name, scenario_type, rules_json, game_mode_json, "
        "created_at_ms, updated_at_ms FROM scenarios ORDER BY updated_at_ms DESC;",
        -1, &st, nullptr);
  } else {
    sqlite3_prepare_v2(
        db_,
        "SELECT scenario_id, arena_id, name, scenario_type, rules_json, game_mode_json, "
        "created_at_ms, updated_at_ms FROM scenarios WHERE arena_id = ?1 ORDER BY updated_at_ms DESC;",
        -1, &st, nullptr);
    sqlite3_bind_text(st, 1, optional_arena_id.c_str(), -1, SQLITE_TRANSIENT);
  }
  while (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    ScenarioRecord s{};
    s.scenario_id = col_text(st, 0);
    s.arena_id = col_text(st, 1);
    s.name = col_text(st, 2);
    s.scenario_type = col_text(st, 3);
    s.rules_json = parse_json_or_obj(col_text(st, 4).c_str());
    s.game_mode_json = parse_json_or_obj(col_text(st, 5).c_str());
    s.created_at_ms = sqlite3_column_int64(st, 6);
    s.updated_at_ms = sqlite3_column_int64(st, 7);
    out.push_back(std::move(s));
  }
  if (st != nullptr) sqlite3_finalize(st);

  for (auto& s : out) {
    sqlite3_stmt* est = nullptr;
    sqlite3_prepare_v2(
        db_,
        "SELECT instance_id, parent_id, node_kind, def_id, label, sequence_index, "
        "pos_x_enu_m, pos_y_enu_m, pos_z_enu_m, "
        "quat_x, quat_y, quat_z, quat_w, scale_x, scale_y, scale_z, placement_mode, "
        "param_overrides_json, animation_override_json, behaviors_override_json FROM scenario_entities "
        "WHERE scenario_id = ?1 ORDER BY COALESCE(sequence_index, 999999) ASC, rowid ASC;",
        -1, &est, nullptr);
    sqlite3_bind_text(est, 1, s.scenario_id.c_str(), -1, SQLITE_TRANSIENT);
    while (est != nullptr && sqlite3_step(est) == SQLITE_ROW) {
      ScenarioEntityRecord e{};
      e.instance_id = col_text(est, 0);
      e.scenario_id = s.scenario_id;
      e.parent_id = col_text(est, 1);
      e.node_kind = col_text(est, 2);
      if (e.node_kind.empty()) e.node_kind = "asset";
      e.def_id = col_text(est, 3);
      e.label = col_text(est, 4);
      if (sqlite3_column_type(est, 5) != SQLITE_NULL) {
        e.sequence_index = sqlite3_column_int(est, 5);
      }
      e.pos_enu_m = {
          sqlite3_column_double(est, 6),
          sqlite3_column_double(est, 7),
          sqlite3_column_double(est, 8)};
      e.quat_enu_xyzw = {
          sqlite3_column_double(est, 9),
          sqlite3_column_double(est, 10),
          sqlite3_column_double(est, 11),
          sqlite3_column_double(est, 12)};
      e.scale_xyz = {
          sqlite3_column_double(est, 13),
          sqlite3_column_double(est, 14),
          sqlite3_column_double(est, 15)};
      e.placement_mode = col_text(est, 16);
      e.param_overrides_json = parse_json_or_obj(col_text(est, 17).c_str());
      e.animation_override_json = parse_json_or_obj(col_text(est, 18).c_str());
      e.behaviors_override_json = parse_json_or_obj(col_text(est, 19).c_str());
      s.entities.push_back(std::move(e));
    }
    if (est != nullptr) sqlite3_finalize(est);
  }
  return out;
}

std::optional<ScenarioRecord> GroundstationStore::get_scenario(const std::string& scenario_id) {
  for (auto& s : list_scenarios()) {
    if (s.scenario_id == scenario_id) return s;
  }
  return std::nullopt;
}

bool GroundstationStore::upsert_scenario(ScenarioRecord& io_scenario, std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  if (io_scenario.scenario_id.empty()) io_scenario.scenario_id = generate_uuid();
  const std::int64_t now = now_epoch_ms();
  if (io_scenario.created_at_ms == 0) io_scenario.created_at_ms = now;
  io_scenario.updated_at_ms = now;

  if (!exec_sql(db_, "BEGIN IMMEDIATE TRANSACTION;", out_error)) return false;

  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "INSERT INTO scenarios(scenario_id, arena_id, name, scenario_type, rules_json, game_mode_json, "
      "created_at_ms, updated_at_ms) VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8) "
      "ON CONFLICT(scenario_id) DO UPDATE SET arena_id=excluded.arena_id, name=excluded.name, "
      "scenario_type=excluded.scenario_type, rules_json=excluded.rules_json, "
      "game_mode_json=excluded.game_mode_json, updated_at_ms=excluded.updated_at_ms;",
      -1, &st, nullptr);
  const std::string rj = io_scenario.rules_json.dump();
  const std::string gmj = io_scenario.game_mode_json.dump();
  sqlite3_bind_text(st, 1, io_scenario.scenario_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 2, io_scenario.arena_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 3, io_scenario.name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 4, io_scenario.scenario_type.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 5, rj.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 6, gmj.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int64(st, 7, io_scenario.created_at_ms);
  sqlite3_bind_int64(st, 8, io_scenario.updated_at_ms);
  if (sqlite3_step(st) != SQLITE_DONE) {
    if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
    sqlite3_finalize(st);
    exec_sql(db_, "ROLLBACK;", nullptr);
    return false;
  }
  sqlite3_finalize(st);

  sqlite3_stmt* del = nullptr;
  sqlite3_prepare_v2(
      db_, "DELETE FROM scenario_entities WHERE scenario_id = ?1;", -1, &del, nullptr);
  sqlite3_bind_text(del, 1, io_scenario.scenario_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_step(del);
  sqlite3_finalize(del);

  for (auto& e : io_scenario.entities) {
    if (e.instance_id.empty()) e.instance_id = generate_uuid();
    if (e.node_kind.empty()) e.node_kind = "asset";
    e.scenario_id = io_scenario.scenario_id;
    sqlite3_stmt* est = nullptr;
    sqlite3_prepare_v2(
        db_,
        "INSERT INTO scenario_entities(instance_id, scenario_id, parent_id, node_kind, def_id, "
        "label, sequence_index, pos_x_enu_m, pos_y_enu_m, pos_z_enu_m, quat_x, quat_y, quat_z, quat_w, "
        "scale_x, scale_y, scale_z, placement_mode, param_overrides_json, "
        "animation_override_json, behaviors_override_json) "
        "VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, ?12, ?13, ?14, ?15, ?16, ?17, ?18, ?19, ?20, ?21);",
        -1, &est, nullptr);
    const std::string po = e.param_overrides_json.dump();
    const std::string ao = e.animation_override_json.dump();
    const std::string bo = e.behaviors_override_json.dump();
    sqlite3_bind_text(est, 1, e.instance_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(est, 2, e.scenario_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(est, 3, e.parent_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(est, 4, e.node_kind.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(est, 5, e.def_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(est, 6, e.label.c_str(), -1, SQLITE_TRANSIENT);
    if (e.sequence_index.has_value()) {
      sqlite3_bind_int(est, 7, *e.sequence_index);
    } else {
      sqlite3_bind_null(est, 7);
    }
    sqlite3_bind_double(est, 8, e.pos_enu_m[0]);
    sqlite3_bind_double(est, 9, e.pos_enu_m[1]);
    sqlite3_bind_double(est, 10, e.pos_enu_m[2]);
    sqlite3_bind_double(est, 11, e.quat_enu_xyzw[0]);
    sqlite3_bind_double(est, 12, e.quat_enu_xyzw[1]);
    sqlite3_bind_double(est, 13, e.quat_enu_xyzw[2]);
    sqlite3_bind_double(est, 14, e.quat_enu_xyzw[3]);
    sqlite3_bind_double(est, 15, e.scale_xyz[0]);
    sqlite3_bind_double(est, 16, e.scale_xyz[1]);
    sqlite3_bind_double(est, 17, e.scale_xyz[2]);
    sqlite3_bind_text(est, 18, e.placement_mode.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(est, 19, po.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(est, 20, ao.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(est, 21, bo.c_str(), -1, SQLITE_TRANSIENT);
    if (sqlite3_step(est) != SQLITE_DONE) {
      if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
      sqlite3_finalize(est);
      exec_sql(db_, "ROLLBACK;", nullptr);
      return false;
    }
    sqlite3_finalize(est);
  }

  return exec_sql(db_, "COMMIT;", out_error);
}

bool GroundstationStore::delete_scenario(const std::string& scenario_id, std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr || scenario_id.empty()) return false;
  if (!exec_sql(db_, "BEGIN IMMEDIATE TRANSACTION;", out_error)) return false;

  sqlite3_stmt* del_e = nullptr;
  sqlite3_prepare_v2(
      db_, "DELETE FROM scenario_entities WHERE scenario_id = ?1;", -1, &del_e, nullptr);
  sqlite3_bind_text(del_e, 1, scenario_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_step(del_e);
  sqlite3_finalize(del_e);

  sqlite3_stmt* del_s = nullptr;
  sqlite3_prepare_v2(db_, "DELETE FROM scenarios WHERE scenario_id = ?1;", -1, &del_s, nullptr);
  sqlite3_bind_text(del_s, 1, scenario_id.c_str(), -1, SQLITE_TRANSIENT);
  const int rc = sqlite3_step(del_s);
  const int changes = sqlite3_changes(db_);
  sqlite3_finalize(del_s);
  if (rc != SQLITE_DONE) {
    if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
    exec_sql(db_, "ROLLBACK;", nullptr);
    return false;
  }
  if (!exec_sql(db_, "COMMIT;", out_error)) return false;
  if (changes == 0) {
    if (out_error != nullptr) *out_error = "Scenario not found: " + scenario_id;
    return false;
  }
  return true;
}

bool GroundstationStore::export_arena_and_scenario_manifest(
    const std::string& scenario_id,
    const std::string& out_manifest_json_path,
    std::string* out_error) {
  const auto scen_opt = get_scenario(scenario_id);
  if (!scen_opt.has_value()) {
    if (out_error != nullptr) *out_error = "Scenario not found: " + scenario_id;
    return false;
  }
  const auto arena_opt = get_arena(scen_opt->arena_id);
  if (!arena_opt.has_value()) {
    if (out_error != nullptr) *out_error = "Arena not found: " + scen_opt->arena_id;
    return false;
  }
  const auto defs = list_entity_definitions();

  nlohmann::json man;
  man["coordinate_frame"] = "ENU_meters";
  man["arena_id"] = arena_opt->arena_id;
  man["arena_name"] = arena_opt->name;
  man["scenario_id"] = scen_opt->scenario_id;
  man["scenario_name"] = scen_opt->name;
  man["pad_datum_wgs84"] = {
      {"lat_deg", arena_opt->pad_lat_deg},
      {"lon_deg", arena_opt->pad_lon_deg},
      {"alt_ellipsoid_m", arena_opt->pad_alt_ellipsoid_m},
  };
  man["intrinsics"] = DroneRecord{}.intrinsics_json;
  man["occlusion_mesh_glb"] = arena_opt->scanned_glb_path;
  man["occlusion_mesh_stats"] = arena_opt->mesh_quality_json;

  const auto graph = ResolvedSceneGraph::build(scen_opt->entities, defs);
  const auto game_mode = IGameModeDefinition::parse_or_migrate(*scen_opt, graph);
  man["schema_version"] = 2;
  man["game_mode"] = game_mode ? game_mode->to_json() : scen_opt->game_mode_json;

  nlohmann::json scen_ents = nlohmann::json::array();
  nlohmann::json legacy_gates = nlohmann::json::array();
  int gate_idx = 0;

  for (const auto& rn : graph.nodes()) {
    if (rn.is_group || !rn.blueprint.has_value()) continue;
    const auto& bp = *rn.blueprint;
    const double hw = rn.collider.half_width_m;
    const double hh = rn.collider.half_height_m;
    const double bt = bp.default_params_json.value("bar_thickness_m", 0.24);
    const auto rgba = bp.to_entity_definition_dto_json()["mesh_source"]["rgba"];
    const Eigen::Vector3d wpos = rn.T_world_enu.translation();
    const Eigen::Quaterniond wq = rn.T_world_enu.unit_quaternion();
    const std::array<double, 3> world_pos_arr{wpos.x(), wpos.y(), wpos.z()};
    const std::array<double, 4> world_quat_arr{wq.x(), wq.y(), wq.z(), wq.w()};
    const nlohmann::json anim_j = rn.resolved_animation.to_json();

    const int seq = rn.raw.sequence_index.value_or(gate_idx);
    scen_ents.push_back({
        {"instance_id", rn.raw.instance_id},
        {"parent_id", rn.raw.parent_id},
        {"def_id", bp.def_id},
        {"category", bp.category},
        {"shape_kind", bp.shape_kind},
        {"sequence_index", seq},
        {"pos_enu_m", world_pos_arr},
        {"quat_enu_xyzw", world_quat_arr},
        {"half_width_m", hw},
        {"half_height_m", hh},
        {"bar_thickness_m", bt},
        {"rgba", rgba},
        {"placement_mode", rn.raw.placement_mode},
        {"param_overrides", rn.raw.param_overrides_json},
        {"animation", anim_j},
    });

    if (bp.has_capability(visual_design::AssetCapabilityFlags::kPortalTraverse)) {
      const Eigen::Vector3d fwd = wq * Eigen::Vector3d::UnitX();
      const double yaw_deg = std::atan2(fwd.y(), fwd.x()) * (180.0 / std::numbers::pi);
      legacy_gates.push_back({
          {"gate_id", seq},
          {"x_enu_m", wpos.x()},
          {"y_enu_m", wpos.y()},
          {"z_enu_m", wpos.z()},
          {"yaw_enu_deg", yaw_deg},
          {"quat_enu_xyzw", world_quat_arr},
          {"half_width_m", hw},
          {"half_height_m", hh},
          {"bar_thickness_m", bt},
          {"rgba", rgba},
          {"animation", anim_j},
      });
      ++gate_idx;
    }
  }

  man["scenario_entities"] = std::move(scen_ents);
  man["virtual_race_gates"] = std::move(legacy_gates);

  const auto parent = std::filesystem::path(out_manifest_json_path).parent_path();
  if (!parent.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(parent, ec);
  }
  std::ofstream ofs(out_manifest_json_path);
  if (!ofs.is_open()) {
    if (out_error != nullptr) *out_error = "Failed opening output manifest: " + out_manifest_json_path;
    return false;
  }
  ofs << man.dump(2) << "\n";
  return true;
}

bool GroundstationStore::create_event_session(
    EventSessionRecord& io_session,
    std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  if (io_session.session_id.empty()) io_session.session_id = generate_uuid();
  if (!exec_sql(db_, "BEGIN IMMEDIATE TRANSACTION;", out_error)) return false;

  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "INSERT INTO event_sessions(session_id, scenario_id, arena_id, backend_mode, state, "
      "started_at_us, ended_at_us, blackbox_dir) VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8);",
      -1, &st, nullptr);
  sqlite3_bind_text(st, 1, io_session.session_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 2, io_session.scenario_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 3, io_session.arena_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 4, io_session.backend_mode.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 5, io_session.state.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int64(st, 6, static_cast<sqlite3_int64>(io_session.started_at_us));
  sqlite3_bind_int64(st, 7, static_cast<sqlite3_int64>(io_session.ended_at_us));
  sqlite3_bind_text(st, 8, io_session.blackbox_dir.c_str(), -1, SQLITE_TRANSIENT);
  if (sqlite3_step(st) != SQLITE_DONE) {
    if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
    sqlite3_finalize(st);
    exec_sql(db_, "ROLLBACK;", nullptr);
    return false;
  }
  sqlite3_finalize(st);

  for (auto& p : io_session.participants) {
    if (p.participant_id.empty()) p.participant_id = generate_uuid();
    p.session_id = io_session.session_id;
    sqlite3_stmt* pst = nullptr;
    sqlite3_prepare_v2(
        db_,
        "INSERT INTO session_participants(participant_id, session_id, drone_id, pilot_id, "
        "radio_id, drm_connector, status, laps_completed, total_race_time_us, best_lap_time_us, "
        "penalty_time_us, violation_count, finish_rank) "
        "VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, ?12, ?13);",
        -1, &pst, nullptr);
    sqlite3_bind_text(pst, 1, p.participant_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(pst, 2, p.session_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(pst, 3, p.drone_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(pst, 4, p.pilot_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(pst, 5, p.radio_id.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(pst, 6, p.drm_connector.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(pst, 7, p.status.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_int(pst, 8, p.laps_completed);
    sqlite3_bind_int64(pst, 9, static_cast<sqlite3_int64>(p.total_race_time_us));
    sqlite3_bind_int64(pst, 10, static_cast<sqlite3_int64>(p.best_lap_time_us));
    sqlite3_bind_int64(pst, 11, static_cast<sqlite3_int64>(p.penalty_time_us));
    sqlite3_bind_int(pst, 12, p.violation_count);
    sqlite3_bind_int(pst, 13, p.finish_rank);
    if (sqlite3_step(pst) != SQLITE_DONE) {
      if (out_error != nullptr) *out_error = sqlite3_errmsg(db_);
      sqlite3_finalize(pst);
      exec_sql(db_, "ROLLBACK;", nullptr);
      return false;
    }
    sqlite3_finalize(pst);

    // Remember last_pilot_id on the shared drone so subsequent heats remember the pilot assignment
    if (!p.pilot_id.empty()) {
      sqlite3_stmt* ust = nullptr;
      sqlite3_prepare_v2(
          db_, "UPDATE drones SET last_pilot_id = ?1 WHERE drone_id = ?2;", -1, &ust, nullptr);
      sqlite3_bind_text(ust, 1, p.pilot_id.c_str(), -1, SQLITE_TRANSIENT);
      sqlite3_bind_text(ust, 2, p.drone_id.c_str(), -1, SQLITE_TRANSIENT);
      sqlite3_step(ust);
      sqlite3_finalize(ust);
    }
  }
  return exec_sql(db_, "COMMIT;", out_error);
}

bool GroundstationStore::update_event_session_state(
    const std::string& session_id,
    const std::string& new_state,
    std::uint64_t started_at_us,
    std::uint64_t ended_at_us) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "UPDATE event_sessions SET state=?1, started_at_us=?2, ended_at_us=?3 WHERE session_id=?4;",
      -1, &st, nullptr);
  sqlite3_bind_text(st, 1, new_state.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int64(st, 2, static_cast<sqlite3_int64>(started_at_us));
  sqlite3_bind_int64(st, 3, static_cast<sqlite3_int64>(ended_at_us));
  sqlite3_bind_text(st, 4, session_id.c_str(), -1, SQLITE_TRANSIENT);
  const int rc = sqlite3_step(st);
  sqlite3_finalize(st);
  return rc == SQLITE_DONE;
}

bool GroundstationStore::update_participant_progress(const SessionParticipantRecord& p) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "UPDATE session_participants SET status=?1, laps_completed=?2, total_race_time_us=?3, "
      "best_lap_time_us=?4, penalty_time_us=?5, violation_count=?6, finish_rank=?7 "
      "WHERE participant_id=?8;",
      -1, &st, nullptr);
  sqlite3_bind_text(st, 1, p.status.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int(st, 2, p.laps_completed);
  sqlite3_bind_int64(st, 3, static_cast<sqlite3_int64>(p.total_race_time_us));
  sqlite3_bind_int64(st, 4, static_cast<sqlite3_int64>(p.best_lap_time_us));
  sqlite3_bind_int64(st, 5, static_cast<sqlite3_int64>(p.penalty_time_us));
  sqlite3_bind_int(st, 6, p.violation_count);
  sqlite3_bind_int(st, 7, p.finish_rank);
  sqlite3_bind_text(st, 8, p.participant_id.c_str(), -1, SQLITE_TRANSIENT);
  const int rc = sqlite3_step(st);
  sqlite3_finalize(st);
  return rc == SQLITE_DONE;
}

bool GroundstationStore::insert_race_gate_split(RaceGateSplitRecord& io_split) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "INSERT INTO race_gate_splits(session_id, participant_id, pilot_id, drone_id, lap_number, "
      "from_gate_seq, to_gate_seq, t_cross_steady_us, t_exp_mid_us, split_duration_us, "
      "crossing_speed_mps, portal_offset_y_m, portal_offset_z_m) "
      "VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, ?12, ?13);",
      -1, &st, nullptr);
  sqlite3_bind_text(st, 1, io_split.session_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 2, io_split.participant_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 3, io_split.pilot_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 4, io_split.drone_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int(st, 5, io_split.lap_number);
  sqlite3_bind_int(st, 6, io_split.from_gate_seq);
  sqlite3_bind_int(st, 7, io_split.to_gate_seq);
  sqlite3_bind_int64(st, 8, static_cast<sqlite3_int64>(io_split.t_cross_steady_us));
  sqlite3_bind_int64(st, 9, static_cast<sqlite3_int64>(io_split.t_exp_mid_us));
  sqlite3_bind_int64(st, 10, static_cast<sqlite3_int64>(io_split.split_duration_us));
  sqlite3_bind_double(st, 11, io_split.crossing_speed_mps);
  sqlite3_bind_double(st, 12, io_split.portal_offset_y_m);
  sqlite3_bind_double(st, 13, io_split.portal_offset_z_m);
  const int rc = sqlite3_step(st);
  if (rc == SQLITE_DONE) io_split.split_id = sqlite3_last_insert_rowid(db_);
  sqlite3_finalize(st);
  return rc == SQLITE_DONE;
}

bool GroundstationStore::insert_race_lap(RaceLapRecord& io_lap) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "INSERT INTO race_laps(session_id, participant_id, pilot_id, drone_id, lap_number, "
      "lap_duration_us, is_clean_lap, mean_speed_mps, peak_omega_deg_s, peak_accel_g) "
      "VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10);",
      -1, &st, nullptr);
  sqlite3_bind_text(st, 1, io_lap.session_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 2, io_lap.participant_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 3, io_lap.pilot_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 4, io_lap.drone_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int(st, 5, io_lap.lap_number);
  sqlite3_bind_int64(st, 6, static_cast<sqlite3_int64>(io_lap.lap_duration_us));
  sqlite3_bind_int(st, 7, io_lap.is_clean_lap ? 1 : 0);
  sqlite3_bind_double(st, 8, io_lap.mean_speed_mps);
  sqlite3_bind_double(st, 9, io_lap.peak_omega_deg_s);
  sqlite3_bind_double(st, 10, io_lap.peak_accel_g);
  const int rc = sqlite3_step(st);
  if (rc == SQLITE_DONE) io_lap.lap_id = sqlite3_last_insert_rowid(db_);
  sqlite3_finalize(st);
  return rc == SQLITE_DONE;
}

bool GroundstationStore::insert_blackbox_artifact(BlackboxArtifactRecord& io_art) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return false;
  if (io_art.artifact_id.empty()) io_art.artifact_id = generate_uuid();
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "INSERT INTO blackbox_artifacts(artifact_id, session_id, participant_id, drone_id, pilot_id, "
      "video_sei_h265_path, telemetry_jsonl_path, fc_rc_jsonl_path, events_jsonl_path, "
      "perf_report_json_path, recorded_frames, coasted_frames, wfb_fec_recovered_pkts, "
      "wfb_lost_pkts, total_bytes) VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10, ?11, ?12, ?13, ?14, ?15);",
      -1, &st, nullptr);
  sqlite3_bind_text(st, 1, io_art.artifact_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 2, io_art.session_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 3, io_art.participant_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 4, io_art.drone_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 5, io_art.pilot_id.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 6, io_art.video_sei_h265_path.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 7, io_art.telemetry_jsonl_path.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 8, io_art.fc_rc_jsonl_path.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 9, io_art.events_jsonl_path.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(st, 10, io_art.perf_report_json_path.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int64(st, 11, static_cast<sqlite3_int64>(io_art.recorded_frames));
  sqlite3_bind_int64(st, 12, static_cast<sqlite3_int64>(io_art.coasted_frames));
  sqlite3_bind_int64(st, 13, static_cast<sqlite3_int64>(io_art.wfb_fec_recovered_pkts));
  sqlite3_bind_int64(st, 14, static_cast<sqlite3_int64>(io_art.wfb_lost_pkts));
  sqlite3_bind_int64(st, 15, static_cast<sqlite3_int64>(io_art.total_bytes));
  const int rc = sqlite3_step(st);
  sqlite3_finalize(st);
  return rc == SQLITE_DONE;
}

std::vector<EventSessionRecord> GroundstationStore::list_event_sessions(int limit) {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<EventSessionRecord> out;
  if (db_ == nullptr) return out;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "SELECT session_id, scenario_id, arena_id, backend_mode, state, started_at_us, ended_at_us, "
      "blackbox_dir FROM event_sessions ORDER BY rowid DESC LIMIT ?1;",
      -1, &st, nullptr);
  sqlite3_bind_int(st, 1, std::max(1, limit));
  while (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    EventSessionRecord s{};
    s.session_id = col_text(st, 0);
    s.scenario_id = col_text(st, 1);
    s.arena_id = col_text(st, 2);
    s.backend_mode = col_text(st, 3);
    s.state = col_text(st, 4);
    s.started_at_us = static_cast<std::uint64_t>(sqlite3_column_int64(st, 5));
    s.ended_at_us = static_cast<std::uint64_t>(sqlite3_column_int64(st, 6));
    s.blackbox_dir = col_text(st, 7);
    out.push_back(std::move(s));
  }
  if (st != nullptr) sqlite3_finalize(st);

  for (auto& s : out) {
    sqlite3_stmt* pst = nullptr;
    sqlite3_prepare_v2(
        db_,
        "SELECT participant_id, drone_id, pilot_id, radio_id, drm_connector, status, "
        "laps_completed, total_race_time_us, best_lap_time_us, penalty_time_us, violation_count, finish_rank "
        "FROM session_participants WHERE session_id = ?1 ORDER BY CASE WHEN finish_rank > 0 THEN finish_rank ELSE 999 END ASC;",
        -1, &pst, nullptr);
    sqlite3_bind_text(pst, 1, s.session_id.c_str(), -1, SQLITE_TRANSIENT);
    while (pst != nullptr && sqlite3_step(pst) == SQLITE_ROW) {
      SessionParticipantRecord p{};
      p.participant_id = col_text(pst, 0);
      p.session_id = s.session_id;
      p.drone_id = col_text(pst, 1);
      p.pilot_id = col_text(pst, 2);
      p.radio_id = col_text(pst, 3);
      p.drm_connector = col_text(pst, 4);
      p.status = col_text(pst, 5);
      p.laps_completed = sqlite3_column_int(pst, 6);
      p.total_race_time_us = static_cast<std::uint64_t>(sqlite3_column_int64(pst, 7));
      p.best_lap_time_us = static_cast<std::uint64_t>(sqlite3_column_int64(pst, 8));
      p.penalty_time_us = static_cast<std::uint64_t>(sqlite3_column_int64(pst, 9));
      p.violation_count = sqlite3_column_int(pst, 10);
      p.finish_rank = sqlite3_column_int(pst, 11);
      s.participants.push_back(std::move(p));
    }
    if (pst != nullptr) sqlite3_finalize(pst);
  }
  return out;
}

std::optional<EventSessionRecord> GroundstationStore::get_event_session(
    const std::string& session_id) {
  for (auto& s : list_event_sessions(200)) {
    if (s.session_id == session_id) return s;
  }
  return std::nullopt;
}

std::vector<RaceGateSplitRecord> GroundstationStore::list_session_splits(
    const std::string& session_id) {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<RaceGateSplitRecord> out;
  if (db_ == nullptr) return out;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "SELECT split_id, session_id, participant_id, pilot_id, drone_id, lap_number, from_gate_seq, "
      "to_gate_seq, t_cross_steady_us, t_exp_mid_us, split_duration_us, crossing_speed_mps, "
      "portal_offset_y_m, portal_offset_z_m FROM race_gate_splits WHERE session_id = ?1 "
      "ORDER BY t_cross_steady_us ASC;",
      -1, &st, nullptr);
  sqlite3_bind_text(st, 1, session_id.c_str(), -1, SQLITE_TRANSIENT);
  while (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    RaceGateSplitRecord r{};
    r.split_id = sqlite3_column_int64(st, 0);
    r.session_id = col_text(st, 1);
    r.participant_id = col_text(st, 2);
    r.pilot_id = col_text(st, 3);
    r.drone_id = col_text(st, 4);
    r.lap_number = sqlite3_column_int(st, 5);
    r.from_gate_seq = sqlite3_column_int(st, 6);
    r.to_gate_seq = sqlite3_column_int(st, 7);
    r.t_cross_steady_us = static_cast<std::uint64_t>(sqlite3_column_int64(st, 8));
    r.t_exp_mid_us = static_cast<std::uint64_t>(sqlite3_column_int64(st, 9));
    r.split_duration_us = static_cast<std::uint64_t>(sqlite3_column_int64(st, 10));
    r.crossing_speed_mps = sqlite3_column_double(st, 11);
    r.portal_offset_y_m = sqlite3_column_double(st, 12);
    r.portal_offset_z_m = sqlite3_column_double(st, 13);
    out.push_back(std::move(r));
  }
  if (st != nullptr) sqlite3_finalize(st);
  return out;
}

std::vector<RaceLapRecord> GroundstationStore::list_session_laps(const std::string& session_id) {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<RaceLapRecord> out;
  if (db_ == nullptr) return out;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "SELECT lap_id, session_id, participant_id, pilot_id, drone_id, lap_number, lap_duration_us, "
      "is_clean_lap, mean_speed_mps, peak_omega_deg_s, peak_accel_g FROM race_laps "
      "WHERE session_id = ?1 ORDER BY lap_number ASC, lap_duration_us ASC;",
      -1, &st, nullptr);
  sqlite3_bind_text(st, 1, session_id.c_str(), -1, SQLITE_TRANSIENT);
  while (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    RaceLapRecord r{};
    r.lap_id = sqlite3_column_int64(st, 0);
    r.session_id = col_text(st, 1);
    r.participant_id = col_text(st, 2);
    r.pilot_id = col_text(st, 3);
    r.drone_id = col_text(st, 4);
    r.lap_number = sqlite3_column_int(st, 5);
    r.lap_duration_us = static_cast<std::uint64_t>(sqlite3_column_int64(st, 6));
    r.is_clean_lap = sqlite3_column_int(st, 7) != 0;
    r.mean_speed_mps = sqlite3_column_double(st, 8);
    r.peak_omega_deg_s = sqlite3_column_double(st, 9);
    r.peak_accel_g = sqlite3_column_double(st, 10);
    out.push_back(std::move(r));
  }
  if (st != nullptr) sqlite3_finalize(st);
  return out;
}

std::vector<BlackboxArtifactRecord> GroundstationStore::list_blackbox_artifacts(
    const std::string& optional_session_id) {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<BlackboxArtifactRecord> out;
  if (db_ == nullptr) return out;
  sqlite3_stmt* st = nullptr;
  if (optional_session_id.empty()) {
    sqlite3_prepare_v2(
        db_,
        "SELECT artifact_id, session_id, participant_id, drone_id, pilot_id, video_sei_h265_path, "
        "telemetry_jsonl_path, fc_rc_jsonl_path, events_jsonl_path, perf_report_json_path, "
        "recorded_frames, coasted_frames, wfb_fec_recovered_pkts, wfb_lost_pkts, total_bytes "
        "FROM blackbox_artifacts ORDER BY rowid DESC;",
        -1, &st, nullptr);
  } else {
    sqlite3_prepare_v2(
        db_,
        "SELECT artifact_id, session_id, participant_id, drone_id, pilot_id, video_sei_h265_path, "
        "telemetry_jsonl_path, fc_rc_jsonl_path, events_jsonl_path, perf_report_json_path, "
        "recorded_frames, coasted_frames, wfb_fec_recovered_pkts, wfb_lost_pkts, total_bytes "
        "FROM blackbox_artifacts WHERE session_id = ?1 ORDER BY rowid ASC;",
        -1, &st, nullptr);
    sqlite3_bind_text(st, 1, optional_session_id.c_str(), -1, SQLITE_TRANSIENT);
  }
  while (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    BlackboxArtifactRecord r{};
    r.artifact_id = col_text(st, 0);
    r.session_id = col_text(st, 1);
    r.participant_id = col_text(st, 2);
    r.drone_id = col_text(st, 3);
    r.pilot_id = col_text(st, 4);
    r.video_sei_h265_path = col_text(st, 5);
    r.telemetry_jsonl_path = col_text(st, 6);
    r.fc_rc_jsonl_path = col_text(st, 7);
    r.events_jsonl_path = col_text(st, 8);
    r.perf_report_json_path = col_text(st, 9);
    r.recorded_frames = static_cast<std::uint64_t>(sqlite3_column_int64(st, 10));
    r.coasted_frames = static_cast<std::uint64_t>(sqlite3_column_int64(st, 11));
    r.wfb_fec_recovered_pkts = static_cast<std::uint64_t>(sqlite3_column_int64(st, 12));
    r.wfb_lost_pkts = static_cast<std::uint64_t>(sqlite3_column_int64(st, 13));
    r.total_bytes = static_cast<std::uint64_t>(sqlite3_column_int64(st, 14));
    out.push_back(std::move(r));
  }
  if (st != nullptr) sqlite3_finalize(st);
  return out;
}

}  // namespace ar_fpv::gsd
