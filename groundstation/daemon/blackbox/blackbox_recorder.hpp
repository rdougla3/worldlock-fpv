#pragma once

#include <cstdint>
#include <fstream>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>

#include "ar_fpv/frame_pose_header.hpp"
#include "../db/groundstation_store.hpp"

namespace ar_fpv::gsd {

struct FrameTelemetryRecord {
  std::uint64_t frame_idx = 0;
  std::uint64_t host_rx_steady_us = 0;
  FramePoseHeader pose_header{};
  bool has_valid_sei = true;
  int coasted_frames = 0;
  double vk_decode_ms = 0.0;
  double vulkan_gpu_ms = 0.0;
  std::uint64_t wfb_fec_recovered_pkts = 0;
  std::uint64_t wfb_lost_pkts = 0;
};

struct FcRcTelemetryRecord {
  std::uint64_t host_steady_us = 0;
  double battery_voltage_v = 24.6;
  double battery_current_a = 14.0;
  double battery_remaining_pct = 95.0;
  int elrs_rssi_dbm = -62;
  int elrs_link_quality_pct = 100;
  bool armed = false;
  std::string flight_mode = "ACRO";
  std::array<double, 4> sticks_rpyt{0.0, 0.0, 0.0, 0.0};
};

struct ParticipantBlackboxSpec {
  std::string participant_id;
  std::string drone_id;
  std::string drone_callsign;
  std::string pilot_id;
  std::string pilot_callsign;
  std::string radio_id;
};

class BlackboxRecorder {
 public:
  BlackboxRecorder() = default;
  ~BlackboxRecorder();

  BlackboxRecorder(const BlackboxRecorder&) = delete;
  BlackboxRecorder& operator=(const BlackboxRecorder&) = delete;

  bool start_session(
      const std::string& blackbox_root_dir,
      const EventSessionRecord& session,
      const ArenaRecord& arena,
      const ScenarioRecord& scenario,
      const std::vector<ParticipantBlackboxSpec>& participants,
      std::string* out_session_dir = nullptr,
      std::string* out_error = nullptr);

  [[nodiscard]] bool is_recording() const noexcept;
  [[nodiscard]] std::string active_session_dir() const;

  void append_video_sei_access_unit(
      const std::string& participant_id,
      std::span<const std::uint8_t> annex_b_au);

  void append_frame_telemetry(
      const std::string& participant_id,
      const FrameTelemetryRecord& rec);

  void append_fc_rc_status(
      const std::string& participant_id,
      const FcRcTelemetryRecord& rec);

  void append_race_event(
      const std::string& participant_id,
      const nlohmann::json& event_json);

  // Flushes all streams, writes per-participant perf_report.json diagnostic summaries, and returns
  // BlackboxArtifactRecord descriptors ready to persist into GroundstationStore.
  std::vector<BlackboxArtifactRecord> finalize_session();

 private:
  struct ParticipantStreams {
    ParticipantBlackboxSpec spec;
    std::string dir_path;
    std::string h265_path;
    std::string telemetry_path;
    std::string fc_rc_path;
    std::string events_path;
    std::string perf_report_path;

    std::ofstream h265_ofs;
    std::ofstream telemetry_ofs;
    std::ofstream fc_rc_ofs;
    std::ofstream events_ofs;

    std::uint64_t recorded_frames = 0;
    std::uint64_t coasted_frames = 0;
    std::uint64_t latest_fec_recovered = 0;
    std::uint64_t latest_lost_pkts = 0;
    double sum_gpu_ms = 0.0;
    double sum_decode_ms = 0.0;
    double peak_omega_rad_s = 0.0;
    float max_pos_std_m = 0.0f;
  };

  mutable std::mutex mu_;
  bool active_ = false;
  std::string session_id_;
  std::string session_dir_;
  std::unordered_map<std::string, std::unique_ptr<ParticipantStreams>> streams_;
};

}  // namespace ar_fpv::gsd
