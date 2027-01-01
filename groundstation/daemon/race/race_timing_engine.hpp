#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>

#include "../blackbox/blackbox_recorder.hpp"
#include "../compositor/compositor_session_pool.hpp"
#include "../db/groundstation_store.hpp"
#include "../fleet/fleet_and_pilot_manager.hpp"
#include "../scenario/scenario_game_modes.hpp"
#include "virtual_entity_geometry.hpp"

namespace ar_fpv::gsd {

// Canonical fair directional portal hitbox (decoupled from visual breathing/contraction animation!)
struct CanonicalGatePortal {
  int sequence_index = 0;
  std::string instance_id;
  std::string label;
  PortalDirection direction = PortalDirection::kForward;
  OrbitReturnHint orbit_hint = OrbitReturnHint::kAutoSideOrTop;
  bool is_ellipse = false;
  Sophus::SE3d T_world_gate_enu{};
  Sophus::SE3d T_gate_from_world{};
  double half_width_m = 1.65;
  double half_height_m = 1.55;
  double clearance_margin_m = 0.12;
};

struct ActivePickupSpawnerState {
  std::string node_id;
  std::string def_id;
  Eigen::Vector3d center_enu_m = Eigen::Vector3d::Zero();
  double radius_m = 1.35;
  double cooldown_s = 8.0;
  std::uint64_t available_at_steady_us = 0;
  std::uint64_t last_event_steady_us = 0;
};

struct ActiveCaptureZoneState {
  std::string node_id;
  Eigen::Vector3d base_enu_m = Eigen::Vector3d::Zero();
  double radius_m = 5.5;
  double height_m = 4.0;
  double points_per_second = 1.0;
};

struct ParticipantLiveRaceState {
  SessionParticipantRecord record;
  std::string drone_callsign;
  std::string pilot_callsign;
  std::string pilot_color_hex = "#14f1d9";

  int current_lap = 1;
  int next_gate_seq = 0;
  int last_cleared_gate_seq = -1;
  std::uint64_t last_split_anchor_steady_us = 0;
  std::uint64_t current_lap_start_steady_us = 0;
  std::uint64_t last_split_duration_us = 0;
  std::uint64_t current_lap_elapsed_us = 0;
  std::uint64_t current_lap_penalty_us = 0;
  bool current_lap_clean = true;
  bool lap_restart_on_start_cross = false;

  // Consecutive same-gate spatial excursion re-arming latch:
  // Prevents a single gate traversal or plane jitter near x=0 from clearing two splits in a row!
  bool next_passage_armed = true;
  bool rearm_same_dir = true;
  bool rearm_outside_aperture_seen = false;

  // Battle Arena score & ordnance state
  double battle_score = 0.0;
  int ammo_remaining = 3;

  double current_speed_mps = 0.0;
  double lap_speed_accum = 0.0;
  std::uint64_t lap_speed_samples = 0;
  double lap_peak_omega_deg_s = 0.0;
  double lap_peak_accel_g = 1.0;

  bool has_prev_pose = false;
  std::uint64_t prev_steady_us = 0;
  std::uint64_t prev_exp_mid_us = 0;
  Eigen::Vector3d prev_pos_enu_m = Eigen::Vector3d::Zero();
  std::uint64_t last_crossing_steady_us = 0;

  // SITL autonomous spline flight state
  double sitl_spline_s = 0.0;
  double sitl_cruise_speed_mps = 19.0;
  double sitl_lateral_bias_m = 0.0;
  std::uint64_t sitl_frame_counter = 0;
};

// Polymorphic Scenario Controller interface (`race`, `time_trial`, `battle_arena`, `free_flight`)
class IScenarioController {
 public:
  virtual ~IScenarioController() = default;
  [[nodiscard]] virtual std::string scenario_type() const = 0;
};

class RaceTimingEngine final : public IScenarioController {
 public:
  using EventBroadcastFn = std::function<void(const std::string& topic, const nlohmann::json& payload)>;

  RaceTimingEngine(GroundstationStore& store, FleetAndPilotManager& fleet);

  [[nodiscard]] std::string scenario_type() const override { return active_mode_type_; }

  void set_event_broadcaster(EventBroadcastFn fn);
  void set_compositor_pool(CompositorSessionPool* pool) noexcept { comp_pool_ = pool; }

  // Stages or immediately launches a polymorphic scenario session (`race`, `time_trial`,
  // `battle_arena`, `free_flight`) with matched Drone <-> Pilot assignments.
  bool start_race_session(
      const std::string& scenario_id,
      const std::vector<SessionParticipantRecord>& participant_assignments,
      const std::string& blackbox_root_dir,
      double countdown_seconds,
      EventSessionRecord* out_session = nullptr,
      std::string* out_error = nullptr);

  // Processes one high-rate (120 Hz SEI or MAVLink EKF) drone body pose sample and detects
  // sub-millisecond directional portal crossings, spatial excursion re-arming for double-pass
  // powerloops/orbits, `CourseViolationPolicy` penalties, and pickup/zone interactions.
  void ingest_drone_pose_sample(
      const std::string& drone_id,
      std::uint64_t host_steady_us,
      const FramePoseHeader& pose_header,
      bool has_valid_sei = true,
      int coasted_frames = 0,
      double vk_decode_ms = 0.0,
      double vulkan_gpu_ms = 0.0,
      std::span<const std::uint8_t> optional_annex_b_au = {});

  // Steps countdown transitions and optional SITL multi-drone 3D spline racers (at e.g. 120 Hz).
  void tick(double dt_s, std::uint64_t host_steady_us);

  // Stops or aborts the active race session, finalizes all Blackbox files, and persists artifacts.
  bool stop_or_abort_session(bool aborted = false);

  [[nodiscard]] bool has_active_session() const noexcept;
  [[nodiscard]] nlohmann::json snapshot_live_race_state() const;

 private:
  void recompute_live_standings_locked(std::uint64_t now_steady_us);
  void step_sitl_racers_locked(double dt_s, std::uint64_t host_steady_us);

  GroundstationStore& store_;
  FleetAndPilotManager& fleet_;
  CompositorSessionPool* comp_pool_ = nullptr;
  BlackboxRecorder blackbox_;
  mutable std::mutex mu_;
  EventBroadcastFn broadcaster_;

  bool active_ = false;
  std::string active_mode_type_ = "race";
  EventSessionRecord session_{};
  ArenaRecord arena_{};
  ScenarioRecord scenario_{};
  RaceTopology race_topology_ = RaceTopology::kClosedCircuit;
  StartTriggerKind start_trigger_ = StartTriggerKind::kCountdownGantryShutter;
  CourseViolationPolicy violation_policy_ = CourseViolationPolicy::kTimePenaltyContinue;
  double penalty_seconds_per_skipped_gate_ = 5.0;
  bool penalize_wrong_way_traversal_ = false;
  int lap_wrap_target_seq_ = 0;
  int target_laps_ = 3;
  int battle_score_limit_ = 10;
  double countdown_remaining_s_ = 0.0;
  std::uint64_t race_go_steady_us_ = 0;
  int finished_count_ = 0;

  std::vector<CanonicalGatePortal> portals_;
  std::vector<ActivePickupSpawnerState> active_pickups_;
  std::vector<ActiveCaptureZoneState> active_zones_;
  std::vector<VirtualSceneEntity> animated_entities_;
  std::vector<Eigen::Vector3d> sitl_loop_waypoints_enu_;
  double sitl_loop_length_m_ = 1.0;

  // Keyed by drone_id for O(1) 120 Hz pose ingestion
  std::unordered_map<std::string, ParticipantLiveRaceState> racers_by_drone_;
  std::vector<std::tuple<std::string, FramePoseHeader, std::vector<std::uint8_t>>> pending_sitl_samples_;
  std::vector<RaceGateSplitRecord> live_splits_;
  std::vector<RaceLapRecord> live_laps_;
};

}  // namespace ar_fpv::gsd
