#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>

#include "ar_compositor_engine.hpp"
#include "ar_fpv/peer_drone_tracker.hpp"
#include "ar_fpv/pose_provider.hpp"
#include "peer_swarm_overlay_manager.hpp"
#include "static_mesh_occlusion_provider.hpp"

namespace ar_fpv::gsd {

struct CompositorInstanceDiagnostics {
  std::string drone_id;
  std::string drm_connector;
  bool active = false;
  std::size_t occlusion_triangles = 0;
  std::size_t animated_entity_triangles = 0;
  std::size_t peer_translucent_triangles = 0;
  int highlighted_target_gate_seq = 0;
  std::uint64_t frames_composited = 0;
  std::uint64_t last_t_exp_mid_us = 0;
};

// Modular per-drone AR Compositor Session Pool:
// - Maintains an independent `ArCompositorEngine` + `PolicyBetaCoaster` + per-pilot gate highlight
//   state + `PeerSwarmOverlayManager` (1PPS peer trajectory ring buffers, decoupled ROI CV plugin,
//   3-DoF Bias Kalman Filter, and 1-2 s disappearing 3D world-space ribbon trails) for each drone.
// - Shares the arena's `StaticMeshOcclusionProvider` `.glb` geometry across concurrent sessions.
class CompositorSessionPool {
 public:
  CompositorSessionPool() = default;

  bool load_arena_occlusion_glb(const std::string& glb_path, std::string* out_error = nullptr);

  void configure_drone_session(
      const std::string& drone_id,
      const std::string& drm_connector,
      const std::vector<VirtualSceneEntity>& scene_entities,
      const PeerGraphicsConfig& peer_cfg = PeerGraphicsConfig{});

  void set_peer_graphics_config(const PeerGraphicsConfig& peer_cfg);
  [[nodiscard]] PeerGraphicsConfig peer_graphics_config() const;

  // Sets or queries per-ego-pilot higher-level gameplay conditions (ammo, cooldowns, trigger,
  // per-peer lock/team directives) and resolved target line-of-sight snapshots.
  bool set_drone_gameplay_overlay_state(
      const std::string& drone_id,
      const EgoGameplayOverlayState& state);
  [[nodiscard]] std::optional<EgoGameplayOverlayState> get_drone_gameplay_overlay_state(
      const std::string& drone_id) const;
  [[nodiscard]] std::vector<ResolvedPeerTargetSnapshot> get_drone_resolved_peer_targets(
      const std::string& drone_id) const;
  bool add_drone_overlay_effect(
      const std::string& drone_id,
      std::unique_ptr<IPeerOverlayEffect> effect);

  void register_participant_appearance(
      const std::string& drone_id,
      const std::string& accent_color_hex,
      const BeaconColorPreset& beacon_preset = BeaconColorPreset::electric_magenta(),
      std::uint32_t strobe_on_parity = 0);

  // Broadcasts a 1PPS-synchronized 6-DoF state from `source_drone_id` into all OTHER active drone
  // sessions (`session_id != source_drone_id`).
  void broadcast_drone_pose_state(
      const std::string& source_drone_id,
      const StampedPoseState& state);

  void update_drone_target_gate(
      const std::string& drone_id,
      int next_target_gate_seq,
      int just_cleared_gate_seq = -1);

  // Evaluates Policy beta pose + exposure-locked (`t_exp_mid_us`) animated entity triangles and
  // far-to-near sorted translucent peer trail/reticle triangles for `drone_id`.
  ResolvedRenderPose process_drone_frame(
      const std::string& drone_id,
      const SyncedFramePacket& packet,
      std::vector<ColoredVertexEnu>* out_evaluated_tris = nullptr,
      std::vector<ColoredVertexEnu>* out_translucent_peer_tris = nullptr,
      std::span<const std::uint8_t> optional_cpu_frame_bytes = {},
      VideoPixelFormat cpu_format = VideoPixelFormat::kRgba8Unorm);

  void clear_sessions();

  [[nodiscard]] nlohmann::json snapshot_diagnostics_json() const;

 private:
  struct ParticipantAppearance {
    std::string accent_color_hex = "#f226d9";
    BeaconColorPreset beacon_preset = BeaconColorPreset::electric_magenta();
    std::uint32_t strobe_on_parity = 0;
  };

  struct DroneCompositorContext {
    std::string drone_id;
    std::string drm_connector;
    ArCompositorEngine engine{};
    PeerSwarmOverlayManager peer_overlay{};
    int target_gate_seq = 0;
    std::uint64_t frames_composited = 0;
    std::uint64_t last_t_exp_mid_us = 0;
    std::size_t last_tri_count = 0;
    std::size_t last_peer_tri_count = 0;
  };

  mutable std::mutex mu_;
  StaticMeshOcclusionProvider shared_occlusion_{1.0f};
  std::string loaded_glb_path_;
  PeerGraphicsConfig peer_cfg_{};
  std::unordered_map<std::string, ParticipantAppearance> appearances_;
  std::unordered_map<std::string, std::unique_ptr<DroneCompositorContext>> sessions_;
};

}  // namespace ar_fpv::gsd
