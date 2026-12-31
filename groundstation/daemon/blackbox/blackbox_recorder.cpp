#include "blackbox_recorder.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <numbers>

namespace ar_fpv::gsd {
namespace {

std::string sanitize_slug(const std::string& raw) {
  std::string out;
  out.reserve(raw.size());
  for (char c : raw) {
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
        (c >= '0' && c <= '9') || c == '_' || c == '-') {
      out.push_back(c);
    } else if (c == ' ') {
      out.push_back('_');
    }
  }
  return out.empty() ? "unknown" : out;
}

std::string utc_timestamp_prefix() {
  const std::time_t now = std::time(nullptr);
  std::tm tm_utc{};
#if defined(_WIN32)
  gmtime_s(&tm_utc, &now);
#else
  gmtime_r(&now, &tm_utc);
#endif
  char buf[32];
  std::snprintf(
      buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
      tm_utc.tm_year + 1900, tm_utc.tm_mon + 1, tm_utc.tm_mday,
      tm_utc.tm_hour, tm_utc.tm_min, tm_utc.tm_sec);
  return std::string(buf);
}

std::uint64_t file_size_or_zero(const std::string& p) {
  std::error_code ec;
  const auto sz = std::filesystem::file_size(p, ec);
  return ec ? 0ULL : static_cast<std::uint64_t>(sz);
}

}  // namespace

BlackboxRecorder::~BlackboxRecorder() {
  if (is_recording()) {
    finalize_session();
  }
}

bool BlackboxRecorder::is_recording() const noexcept {
  std::lock_guard<std::mutex> lk(mu_);
  return active_;
}

std::string BlackboxRecorder::active_session_dir() const {
  std::lock_guard<std::mutex> lk(mu_);
  return session_dir_;
}

bool BlackboxRecorder::start_session(
    const std::string& blackbox_root_dir,
    const EventSessionRecord& session,
    const ArenaRecord& arena,
    const ScenarioRecord& scenario,
    const std::vector<ParticipantBlackboxSpec>& participants,
    std::string* out_session_dir,
    std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  streams_.clear();
  active_ = false;

  const std::string short_id =
      session.session_id.size() >= 8 ? session.session_id.substr(0, 8) : session.session_id;
  const std::filesystem::path sdir =
      std::filesystem::path(blackbox_root_dir) / (utc_timestamp_prefix() + "_" + sanitize_slug(short_id));

  std::error_code ec;
  std::filesystem::create_directories(sdir / "participants", ec);
  if (ec) {
    if (out_error != nullptr) *out_error = "Cannot create blackbox dir: " + ec.message();
    return false;
  }

  // Snapshot or symlink active .glb occlusion mesh for deterministic offline replay
  if (!arena.scanned_glb_path.empty() && std::filesystem::exists(arena.scanned_glb_path)) {
    const auto dst_glb = sdir / "arena_occlusion_snapshot.glb";
    std::filesystem::create_symlink(
        std::filesystem::absolute(arena.scanned_glb_path), dst_glb, ec);
    if (ec) {
      ec.clear();
      std::filesystem::copy_file(
          arena.scanned_glb_path, dst_glb, std::filesystem::copy_options::overwrite_existing, ec);
    }
  }

  nlohmann::json part_manifest = nlohmann::json::array();
  for (const auto& p : participants) {
    auto ps = std::make_unique<ParticipantStreams>();
    ps->spec = p;
    const std::filesystem::path pdir =
        sdir / "participants" /
        (sanitize_slug(p.drone_callsign) + "_" + sanitize_slug(p.pilot_callsign) + "_" +
         sanitize_slug(p.participant_id.substr(0, std::min<std::size_t>(6, p.participant_id.size()))));
    std::filesystem::create_directories(pdir, ec);

    ps->dir_path = pdir.string();
    ps->h265_path = (pdir / "raw_stream_sei.h265").string();
    ps->telemetry_path = (pdir / "telemetry_120hz.jsonl").string();
    ps->fc_rc_path = (pdir / "fc_rc_link.jsonl").string();
    ps->events_path = (pdir / "race_events.jsonl").string();
    ps->perf_report_path = (pdir / "perf_report.json").string();

    ps->h265_ofs.open(ps->h265_path, std::ios::binary | std::ios::trunc);
    ps->telemetry_ofs.open(ps->telemetry_path, std::ios::trunc);
    ps->fc_rc_ofs.open(ps->fc_rc_path, std::ios::trunc);
    ps->events_ofs.open(ps->events_path, std::ios::trunc);

    if (!ps->h265_ofs.is_open() || !ps->telemetry_ofs.is_open() ||
        !ps->fc_rc_ofs.is_open() || !ps->events_ofs.is_open()) {
      if (out_error != nullptr) *out_error = "Failed opening participant blackbox files in " + ps->dir_path;
      return false;
    }

    part_manifest.push_back({
        {"participant_id", p.participant_id},
        {"drone_id", p.drone_id},
        {"drone_callsign", p.drone_callsign},
        {"pilot_id", p.pilot_id},
        {"pilot_callsign", p.pilot_callsign},
        {"radio_id", p.radio_id},
        {"relative_dir", std::filesystem::relative(pdir, sdir).string()},
    });
    streams_[p.participant_id] = std::move(ps);
  }

  nlohmann::json sm = {
      {"schema_version", "1.0"},
      {"session", to_json_dto(session)},
      {"arena", to_json_dto(arena)},
      {"scenario", to_json_dto(scenario)},
      {"participants", std::move(part_manifest)},
  };
  {
    std::ofstream mofs(sdir / "session_manifest.json");
    mofs << sm.dump(2) << "\n";
  }

  session_id_ = session.session_id;
  session_dir_ = sdir.string();
  active_ = true;
  if (out_session_dir != nullptr) *out_session_dir = session_dir_;
  return true;
}

void BlackboxRecorder::append_video_sei_access_unit(
    const std::string& participant_id,
    std::span<const std::uint8_t> annex_b_au) {
  if (annex_b_au.empty()) return;
  std::lock_guard<std::mutex> lk(mu_);
  if (!active_) return;
  auto it = streams_.find(participant_id);
  if (it == streams_.end()) return;
  it->second->h265_ofs.write(
      reinterpret_cast<const char*>(annex_b_au.data()),
      static_cast<std::streamsize>(annex_b_au.size()));
}

void BlackboxRecorder::append_frame_telemetry(
    const std::string& participant_id,
    const FrameTelemetryRecord& rec) {
  std::lock_guard<std::mutex> lk(mu_);
  if (!active_) return;
  auto it = streams_.find(participant_id);
  if (it == streams_.end()) return;
  auto& ps = *it->second;

  ++ps.recorded_frames;
  if (rec.coasted_frames > 0 || !rec.has_valid_sei) ++ps.coasted_frames;
  ps.latest_fec_recovered = rec.wfb_fec_recovered_pkts;
  ps.latest_lost_pkts = rec.wfb_lost_pkts;
  ps.sum_gpu_ms += rec.vulkan_gpu_ms;
  ps.sum_decode_ms += rec.vk_decode_ms;
  const double wx = rec.pose_header.omega_cam_rdf[0];
  const double wy = rec.pose_header.omega_cam_rdf[1];
  const double wz = rec.pose_header.omega_cam_rdf[2];
  ps.peak_omega_rad_s = std::max(ps.peak_omega_rad_s, std::sqrt(wx * wx + wy * wy + wz * wz));
  ps.max_pos_std_m = std::max(ps.max_pos_std_m, rec.pose_header.pos_std_m);

  nlohmann::json row = {
      {"frame_idx", rec.frame_idx},
      {"host_rx_steady_us", rec.host_rx_steady_us},
      {"t_exp_mid_us", rec.pose_header.t_exp_mid_us},
      {"has_valid_sei", rec.has_valid_sei},
      {"flags", rec.pose_header.flags},
      {"coasted_frames", rec.coasted_frames},
      {"p_enu_cam_m", rec.pose_header.T_world_cam.translation_enu_m},
      {"q_enu_cam_xyzw", rec.pose_header.T_world_cam.quat_xyzw},
      {"p_enu_body_m", rec.pose_header.T_world_body.translation_enu_m},
      {"q_enu_body_xyzw", rec.pose_header.T_world_body.quat_xyzw},
      {"omega_cam_rdf", rec.pose_header.omega_cam_rdf},
      {"pos_std_m", rec.pose_header.pos_std_m},
      {"att_std_rad", rec.pose_header.att_std_rad},
      {"vk_decode_ms", rec.vk_decode_ms},
      {"vulkan_gpu_ms", rec.vulkan_gpu_ms},
      {"wfb_fec_recovered_pkts", rec.wfb_fec_recovered_pkts},
      {"wfb_lost_pkts", rec.wfb_lost_pkts},
  };
  ps.telemetry_ofs << row.dump() << "\n";
}

void BlackboxRecorder::append_fc_rc_status(
    const std::string& participant_id,
    const FcRcTelemetryRecord& rec) {
  std::lock_guard<std::mutex> lk(mu_);
  if (!active_) return;
  auto it = streams_.find(participant_id);
  if (it == streams_.end()) return;
  nlohmann::json row = {
      {"host_steady_us", rec.host_steady_us},
      {"battery_voltage_v", rec.battery_voltage_v},
      {"battery_current_a", rec.battery_current_a},
      {"battery_remaining_pct", rec.battery_remaining_pct},
      {"elrs_rssi_dbm", rec.elrs_rssi_dbm},
      {"elrs_link_quality_pct", rec.elrs_link_quality_pct},
      {"armed", rec.armed},
      {"flight_mode", rec.flight_mode},
      {"sticks_rpyt", rec.sticks_rpyt},
  };
  it->second->fc_rc_ofs << row.dump() << "\n";
}

void BlackboxRecorder::append_race_event(
    const std::string& participant_id,
    const nlohmann::json& event_json) {
  std::lock_guard<std::mutex> lk(mu_);
  if (!active_) return;
  auto it = streams_.find(participant_id);
  if (it == streams_.end()) return;
  it->second->events_ofs << event_json.dump() << "\n";
}

std::vector<BlackboxArtifactRecord> BlackboxRecorder::finalize_session() {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<BlackboxArtifactRecord> artifacts;
  if (!active_) return artifacts;

  for (auto& [pid, ps_ptr] : streams_) {
    auto& ps = *ps_ptr;
    ps.h265_ofs.flush();
    ps.h265_ofs.close();
    ps.telemetry_ofs.flush();
    ps.telemetry_ofs.close();
    ps.fc_rc_ofs.flush();
    ps.fc_rc_ofs.close();
    ps.events_ofs.flush();
    ps.events_ofs.close();

    const double inv_n = ps.recorded_frames > 0 ? (1.0 / static_cast<double>(ps.recorded_frames)) : 0.0;
    nlohmann::json perf = {
        {"session_id", session_id_},
        {"participant_id", ps.spec.participant_id},
        {"drone_id", ps.spec.drone_id},
        {"pilot_id", ps.spec.pilot_id},
        {"recorded_frames", ps.recorded_frames},
        {"coasted_sei_frames", ps.coasted_frames},
        {"sei_delivery_ratio",
         ps.recorded_frames > 0
             ? static_cast<double>(ps.recorded_frames - ps.coasted_frames) * inv_n
             : 1.0},
        {"mean_vk_decode_ms", ps.sum_decode_ms * inv_n},
        {"mean_vulkan_gpu_ms", ps.sum_gpu_ms * inv_n},
        {"peak_omega_deg_s", ps.peak_omega_rad_s * (180.0 / std::numbers::pi)},
        {"max_pos_std_m", ps.max_pos_std_m},
        {"wfb_fec_recovered_pkts", ps.latest_fec_recovered},
        {"wfb_lost_pkts", ps.latest_lost_pkts},
    };
    {
      std::ofstream pofs(ps.perf_report_path, std::ios::trunc);
      pofs << perf.dump(2) << "\n";
    }

    BlackboxArtifactRecord art{};
    art.artifact_id = GroundstationStore::generate_uuid();
    art.session_id = session_id_;
    art.participant_id = ps.spec.participant_id;
    art.drone_id = ps.spec.drone_id;
    art.pilot_id = ps.spec.pilot_id;
    art.video_sei_h265_path = ps.h265_path;
    art.telemetry_jsonl_path = ps.telemetry_path;
    art.fc_rc_jsonl_path = ps.fc_rc_path;
    art.events_jsonl_path = ps.events_path;
    art.perf_report_json_path = ps.perf_report_path;
    art.recorded_frames = ps.recorded_frames;
    art.coasted_frames = ps.coasted_frames;
    art.wfb_fec_recovered_pkts = ps.latest_fec_recovered;
    art.wfb_lost_pkts = ps.latest_lost_pkts;
    art.total_bytes =
        file_size_or_zero(ps.h265_path) +
        file_size_or_zero(ps.telemetry_path) +
        file_size_or_zero(ps.fc_rc_path) +
        file_size_or_zero(ps.events_path) +
        file_size_or_zero(ps.perf_report_path);
    artifacts.push_back(std::move(art));
  }

  streams_.clear();
  active_ = false;
  return artifacts;
}

}  // namespace ar_fpv::gsd
