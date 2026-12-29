#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>

#include "ar_compositor_engine.hpp"
#include "static_mesh_occlusion_provider.hpp"

namespace ar_fpv::gsd {

struct CompositorInstanceDiagnostics {
  std::string drone_id;
  std::string drm_connector;
  bool active = false;
  std::size_t occlusion_triangles = 0;
  std::size_t animated_entity_triangles = 0;
  int highlighted_target_gate_seq = 0;
  std::uint64_t frames_composited = 0;
  std::uint64_t last_t_exp_mid_us = 0;
};

// Modular per-drone AR Compositor Session Pool:
// - Maintains an independent `ArCompositorEngine` + `PolicyBetaCoaster` + per-pilot gate highlight
//   state for each participating drone (so Drone 1 aiming for Gate 3 sees Gate 3 highlighted while
//   Drone 2 aiming for Gate 2 sees Gate 2 highlighted, both animated deterministically at their own
//   camera's `t_exp_mid_us`!).
// - Shares the arena's `StaticMeshOcclusionProvider` `.glb` geometry across concurrent sessions.
class CompositorSessionPool {
 public:
  CompositorSessionPool() = default;

  bool load_arena_occlusion_glb(const std::string& glb_path, std::string* out_error = nullptr);

  void configure_drone_session(
      const std::string& drone_id,
      const std::string& drm_connector,
      const std::vector<VirtualSceneEntity>& scene_entities);

  void update_drone_target_gate(
      const std::string& drone_id,
      int next_target_gate_seq,
      int just_cleared_gate_seq = -1);

  // Evaluates Policy beta pose + exposure-locked (`t_exp_mid_us`) animated entity triangles for a
  // single incoming frame packet on `drone_id`.
  ResolvedRenderPose process_drone_frame(
      const std::string& drone_id,
      const SyncedFramePacket& packet,
      std::vector<ColoredVertexEnu>* out_evaluated_tris = nullptr);

  void clear_sessions();

  [[nodiscard]] nlohmann::json snapshot_diagnostics_json() const;

 private:
  struct DroneCompositorContext {
    std::string drone_id;
    std::string drm_connector;
    ArCompositorEngine engine{};
    int target_gate_seq = 0;
    std::uint64_t frames_composited = 0;
    std::uint64_t last_t_exp_mid_us = 0;
    std::size_t last_tri_count = 0;
  };

  mutable std::mutex mu_;
  StaticMeshOcclusionProvider shared_occlusion_{1.0f};
  std::string loaded_glb_path_;
  std::unordered_map<std::string, std::unique_ptr<DroneCompositorContext>> sessions_;
};

}  // namespace ar_fpv::gsd
