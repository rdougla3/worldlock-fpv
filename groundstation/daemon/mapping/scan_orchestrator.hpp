#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

#include "../db/groundstation_store.hpp"
#include "../fleet/fleet_and_pilot_manager.hpp"
#include "geofence_planner.hpp"

namespace ar_fpv::gsd {

struct ScanJobStatus {
  bool running = false;
  std::string arena_id;
  std::string drone_id;
  std::string stage = "idle";  // "idle" | "preflight" | "uploading" | "periscope_climb" |
                               // "overhead_scout" | "scanning_airborne" | "sfm_mvs" |
                               // "tsdf_qem" | "completed" | "aborted" | "failed"
  double progress_pct = 0.0;
  std::size_t captured_keyframes = 0;
  std::size_t total_keyframes = 0;
  std::string message;
  std::string out_glb_path;
  std::vector<std::string> coverage_warnings;
  nlohmann::json mesh_stats = nlohmann::json::object();
};

class ScanOrchestrator {
 public:
  using EventBroadcastFn = std::function<void(const std::string& topic, const nlohmann::json& payload)>;

  ScanOrchestrator(
      GroundstationStore& store,
      FleetAndPilotManager& fleet,
      std::string arenas_storage_dir);
  ~ScanOrchestrator();

  ScanOrchestrator(const ScanOrchestrator&) = delete;
  ScanOrchestrator& operator=(const ScanOrchestrator&) = delete;

  void set_event_broadcaster(EventBroadcastFn fn);

  // Seeds a ready-to-inspect starter Arena + Scenario if the database has no arenas yet.
  void seed_starter_arena_if_empty(const std::string& repo_root_hint = "");

  // Fast (< 5 ms) synchronous geofence validation + 6-8 min 6S multi-tier oblique flight preview.
  [[nodiscard]] nlohmann::json preview_geofence_and_trajectory(
      const ArenaRecord& arena_spec,
      double target_duration_s = 360.0) const;

  // Validates entities against the arena's 2.5D polygonal geofence and altitude bounds.
  [[nodiscard]] nlohmann::json validate_scenario_entities(
      const ArenaRecord& arena_spec,
      const std::vector<ScenarioEntityRecord>& entities) const;

  // Triggers the asynchronous drone 3D scan & desktop SfM/MVS -> TSDF/QEM .glb mesh build.
  bool start_3d_reconstruction_sequence(
      const std::string& arena_id,
      const std::string& drone_id,
      bool high_density_quality,
      std::string* out_error = nullptr);

  bool abort_active_scan();

  // Waits for any running background scan worker to finish (useful for deterministic tests & shutdown).
  void wait_for_completion();

  [[nodiscard]] ScanJobStatus get_status() const;
  [[nodiscard]] static nlohmann::json status_to_json(const ScanJobStatus& s);

 private:
  bool build_arena_geofence(
      const ArenaRecord& arena_spec,
      ar_fpv::mapping::ArenaGeofence& out_geofence,
      std::string* out_err) const;

  void update_status(
      const std::string& stage,
      double pct,
      const std::string& msg,
      std::size_t kf_done = 0,
      std::size_t kf_total = 0);

  GroundstationStore& store_;
  FleetAndPilotManager& fleet_;
  std::string arenas_dir_;

  mutable std::mutex mu_;
  EventBroadcastFn broadcaster_;
  ScanJobStatus status_{};
  std::atomic<bool> abort_requested_{false};
  std::thread worker_;
};

}  // namespace ar_fpv::gsd
