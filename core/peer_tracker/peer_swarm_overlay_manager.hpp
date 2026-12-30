#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>

#include "ar_fpv/occlusion_provider.hpp"
#include "ar_fpv/peer_drone_tracker.hpp"
#include "ar_fpv/pose_provider.hpp"
#include "peer_bias_kalman_filter.hpp"
#include "peer_trail_geometry_builder.hpp"
#include "pose_ring_buffer.hpp"
#include "roi_projector_and_occlusion_gate.hpp"
#include "virtual_entity_geometry.hpp"

namespace ar_fpv {

class VulkanRoiComputeDispatcher;

// Factory creating any of the 4 decoupled IRoiCentroidTracker plugins.
[[nodiscard]] std::unique_ptr<IRoiCentroidTracker> create_roi_centroid_tracker(
    PeerTrackerMode mode,
    VulkanRoiComputeDispatcher* optional_gpu_dispatcher = nullptr);

struct PeerOverlayDiagnostics {
  std::string peer_id;
  Eigen::Vector3d learned_bias_enu_m = Eigen::Vector3d::Zero();
  std::uint64_t cv_accepted_updates = 0;
  std::uint64_t cv_rejected_outliers = 0;
  std::uint64_t static_mesh_occluded_skips = 0;
  bool last_roi_in_fov = false;
  bool last_occluded_by_static_mesh = false;
  bool last_obs_valid = false;
  double last_range_m = 0.0;
  double last_boresight_angle_rad = 0.0;
};

// Per-ego-session multi-drone peer tracking, bias-Kalman fusion, and modular 3D AR effect manager.
// Separates:
//   1. Perception & State Fusion (`PoseRingBuffer`, `.glb` ray-occlusion gate, `IRoiCentroidTracker`,
//      `PeerBiasKalmanFilter`)
//   2. Higher-Level Gameplay Gating (`EgoGameplayOverlayState` — ammo, cooldowns, RC triggers,
//      team/targetable filters, and authoritative lock-on progress)
//   3. Pluggable Visual Effects (`IPeerOverlayEffect` — `RibbonTrailOverlayEffect`,
//      `DistantDiamondReticleEffect`, `LockAcquisitionOverlayEffect`, or custom game-mode effects)
class PeerSwarmOverlayManager {
 public:
  explicit PeerSwarmOverlayManager(
      const PeerGraphicsConfig& cfg = PeerGraphicsConfig{},
      VulkanRoiComputeDispatcher* optional_gpu_dispatcher = nullptr);

  void set_config(const PeerGraphicsConfig& cfg);
  [[nodiscard]] PeerGraphicsConfig config() const;

  // Higher-level per-ego-pilot gameplay conditions (ammo, cooldowns, trigger state, per-peer lock/team).
  void set_gameplay_overlay_state(const EgoGameplayOverlayState& state);
  [[nodiscard]] EgoGameplayOverlayState gameplay_overlay_state() const;

  // Pluggable visual effect pipeline management (`IPeerOverlayEffect`).
  void reset_default_overlay_effects();
  void clear_overlay_effects();
  void add_overlay_effect(std::unique_ptr<IPeerOverlayEffect> effect);
  bool remove_overlay_effect(std::string_view effect_id);
  [[nodiscard]] std::vector<std::string> registered_effect_ids() const;

  void set_gpu_dispatcher(VulkanRoiComputeDispatcher* dispatcher);
  void set_static_occlusion_mesh(const StaticTerrainMesh& mesh);
  void set_static_occlusion_triangles(std::span<const Eigen::Vector3f> expanded_tris_enu);

  // Registers or updates a peer drone's visual accent color and beacon chrominance preset.
  void configure_peer_appearance(
      const std::string& peer_id,
      const std::string& accent_color_hex,
      const BeaconColorPreset& beacon_preset = BeaconColorPreset::electric_magenta(),
      std::uint32_t strobe_on_parity = 0);

  // Pushes a 1PPS-synchronized 6-DoF kinematic state for `peer_id` (ignored if peer_id == ego_id).
  void ingest_peer_pose_state(const std::string& peer_id, const StampedPoseState& state);

  void set_ego_drone_id(const std::string& ego_drone_id);

  // Evaluates all tracked peers != ego_drone_id at `resolved_t_exp_mid_us`, runs ROI CV refinement,
  // invokes all registered `IPeerOverlayEffect` plugins under `EgoGameplayOverlayState`, and outputs
  // far-to-near sorted translucent triangles in canonical ENU meters.
  void process_ego_frame_and_build_triangles(
      const SyncedFramePacket& packet,
      const Sophus::SE3d& resolved_T_world_ego_cam,
      std::uint64_t resolved_t_exp_mid_us,
      std::vector<ColoredVertexEnu>& out_translucent_tris,
      std::span<const std::uint8_t> optional_cpu_curr_bytes = {},
      VideoPixelFormat cpu_format = VideoPixelFormat::kRgba8Unorm);

  // Evaluates fused 3D CoM of `peer_id` at `t_exp_mid_us` (for SITL grading & diagnostics).
  [[nodiscard]] std::optional<Eigen::Vector3d> query_fused_peer_com_enu(
      const std::string& peer_id,
      std::uint64_t t_exp_mid_us) const;

  // Returns copy-safe perception snapshots (fused CoM, velocity, range, boresight angle, `.glb`
  // occlusion state) from the most recent frame so higher-level game engines (e.g. Battle Mode)
  // can evaluate aim-cone lock timers and ammo deduction.
  [[nodiscard]] std::vector<ResolvedPeerTargetSnapshot> last_resolved_targets() const;

  [[nodiscard]] std::vector<PeerOverlayDiagnostics> snapshot_diagnostics() const;
  [[nodiscard]] nlohmann::json snapshot_diagnostics_json() const;

 private:
  void install_default_effects_unlocked();

  struct PeerTrackEntry {
    std::string peer_id;
    Eigen::Vector3f accent_rgb{0.95f, 0.15f, 0.85f};
    BeaconColorPreset beacon_preset = BeaconColorPreset::electric_magenta();
    std::uint32_t strobe_on_parity = 0;
    PoseRingBuffer pose_ring{2048, 35000};
    PeerBiasKalmanFilter bias_kf{};
    std::uint64_t static_occluded_skips = 0;
    bool last_roi_in_fov = false;
    bool last_occluded = false;
    bool last_obs_valid = false;
    double last_range_m = 0.0;
    double last_boresight_angle_rad = 0.0;
  };

  mutable std::mutex mu_;
  std::string ego_drone_id_;
  PeerGraphicsConfig cfg_{};
  EgoGameplayOverlayState gameplay_state_{};
  VulkanRoiComputeDispatcher* gpu_dispatcher_ = nullptr;
  std::unique_ptr<IRoiCentroidTracker> tracker_;
  std::vector<std::unique_ptr<IPeerOverlayEffect>> effects_;
  StaticMeshRayOccluder ray_occluder_{};
  std::unordered_map<std::string, std::unique_ptr<PeerTrackEntry>> peers_;
  std::vector<ResolvedPeerTargetSnapshot> last_target_snapshots_;

  bool has_prev_ego_ = false;
  FramePoseHeader prev_ego_pose_{};
  GpuImageHandle prev_gpu_image_{};
  std::vector<std::uint8_t> prev_cpu_bytes_;
};

}  // namespace ar_fpv
