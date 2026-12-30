#include "compositor_session_pool.hpp"

#include <filesystem>

namespace ar_fpv::gsd {

bool CompositorSessionPool::load_arena_occlusion_glb(
    const std::string& glb_path,
    std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (glb_path.empty() || !std::filesystem::exists(glb_path)) {
    if (out_error != nullptr) *out_error = "Occlusion .glb file does not exist: " + glb_path;
    return false;
  }
  if (glb_path == loaded_glb_path_ && shared_occlusion_.active_triangle_count() > 0) {
    return true;
  }
  if (!shared_occlusion_.load_from_glb_file(glb_path, out_error)) {
    return false;
  }
  loaded_glb_path_ = glb_path;
  for (auto& [did, ctx] : sessions_) {
    ctx->peer_overlay.set_static_occlusion_triangles(shared_occlusion_.expanded_triangles_enu());
  }
  return true;
}

void CompositorSessionPool::configure_drone_session(
    const std::string& drone_id,
    const std::string& drm_connector,
    const std::vector<VirtualSceneEntity>& scene_entities,
    const PeerGraphicsConfig& peer_cfg) {
  std::lock_guard<std::mutex> lk(mu_);
  peer_cfg_ = peer_cfg;
  auto ctx = std::make_unique<DroneCompositorContext>();
  ctx->drone_id = drone_id;
  ctx->drm_connector = drm_connector;
  ctx->engine.set_occlusion_provider(&shared_occlusion_);
  ctx->engine.set_scene_entities(scene_entities);
  ctx->engine.update_target_gate_highlight(0, -1);
  ctx->peer_overlay.set_ego_drone_id(drone_id);
  ctx->peer_overlay.set_config(peer_cfg);
  if (shared_occlusion_.active_triangle_count() > 0) {
    ctx->peer_overlay.set_static_occlusion_triangles(shared_occlusion_.expanded_triangles_enu());
  }
  for (const auto& [pid, app] : appearances_) {
    if (pid != drone_id) {
      ctx->peer_overlay.configure_peer_appearance(
          pid, app.accent_color_hex, app.beacon_preset, app.strobe_on_parity);
    }
  }
  sessions_[drone_id] = std::move(ctx);
}

void CompositorSessionPool::set_peer_graphics_config(const PeerGraphicsConfig& peer_cfg) {
  std::lock_guard<std::mutex> lk(mu_);
  peer_cfg_ = peer_cfg;
  for (auto& [did, ctx] : sessions_) {
    ctx->peer_overlay.set_config(peer_cfg);
  }
}

PeerGraphicsConfig CompositorSessionPool::peer_graphics_config() const {
  std::lock_guard<std::mutex> lk(mu_);
  return peer_cfg_;
}

bool CompositorSessionPool::set_drone_gameplay_overlay_state(
    const std::string& drone_id,
    const EgoGameplayOverlayState& state) {
  std::lock_guard<std::mutex> lk(mu_);
  const auto it = sessions_.find(drone_id);
  if (it == sessions_.end() || !it->second) return false;
  it->second->peer_overlay.set_gameplay_overlay_state(state);
  return true;
}

std::optional<EgoGameplayOverlayState> CompositorSessionPool::get_drone_gameplay_overlay_state(
    const std::string& drone_id) const {
  std::lock_guard<std::mutex> lk(mu_);
  const auto it = sessions_.find(drone_id);
  if (it == sessions_.end() || !it->second) return std::nullopt;
  return it->second->peer_overlay.gameplay_overlay_state();
}

std::vector<ResolvedPeerTargetSnapshot> CompositorSessionPool::get_drone_resolved_peer_targets(
    const std::string& drone_id) const {
  std::lock_guard<std::mutex> lk(mu_);
  const auto it = sessions_.find(drone_id);
  if (it == sessions_.end() || !it->second) return {};
  return it->second->peer_overlay.last_resolved_targets();
}

bool CompositorSessionPool::add_drone_overlay_effect(
    const std::string& drone_id,
    std::unique_ptr<IPeerOverlayEffect> effect) {
  std::lock_guard<std::mutex> lk(mu_);
  const auto it = sessions_.find(drone_id);
  if (it == sessions_.end() || !it->second || !effect) return false;
  it->second->peer_overlay.add_overlay_effect(std::move(effect));
  return true;
}

void CompositorSessionPool::register_participant_appearance(
    const std::string& drone_id,
    const std::string& accent_color_hex,
    const BeaconColorPreset& beacon_preset,
    std::uint32_t strobe_on_parity) {
  std::lock_guard<std::mutex> lk(mu_);
  appearances_[drone_id] = {accent_color_hex, beacon_preset, strobe_on_parity};
  for (auto& [sid, ctx] : sessions_) {
    if (sid != drone_id) {
      ctx->peer_overlay.configure_peer_appearance(
          drone_id, accent_color_hex, beacon_preset, strobe_on_parity);
    }
  }
}

void CompositorSessionPool::broadcast_drone_pose_state(
    const std::string& source_drone_id,
    const StampedPoseState& state) {
  std::lock_guard<std::mutex> lk(mu_);
  for (auto& [sid, ctx] : sessions_) {
    if (sid != source_drone_id) {
      ctx->peer_overlay.ingest_peer_pose_state(source_drone_id, state);
    }
  }
}

void CompositorSessionPool::update_drone_target_gate(
    const std::string& drone_id,
    int next_target_gate_seq,
    int just_cleared_gate_seq) {
  std::lock_guard<std::mutex> lk(mu_);
  auto it = sessions_.find(drone_id);
  if (it == sessions_.end()) return;
  it->second->target_gate_seq = next_target_gate_seq;
  it->second->engine.update_target_gate_highlight(next_target_gate_seq, just_cleared_gate_seq);
}

ResolvedRenderPose CompositorSessionPool::process_drone_frame(
    const std::string& drone_id,
    const SyncedFramePacket& packet,
    std::vector<ColoredVertexEnu>* out_evaluated_tris,
    std::vector<ColoredVertexEnu>* out_translucent_peer_tris,
    std::span<const std::uint8_t> optional_cpu_frame_bytes,
    VideoPixelFormat cpu_format) {
  std::lock_guard<std::mutex> lk(mu_);
  auto it = sessions_.find(drone_id);
  if (it == sessions_.end()) {
    return ResolvedRenderPose{};
  }
  auto& ctx = *it->second;
  const ResolvedRenderPose resolved = ctx.engine.process_frame(packet);
  ++ctx.frames_composited;
  ctx.last_t_exp_mid_us = resolved.resolved_t_exp_mid_us;

  std::vector<ColoredVertexEnu> local_tris;
  std::vector<ColoredVertexEnu>& dst =
      (out_evaluated_tris != nullptr) ? *out_evaluated_tris : local_tris;
  std::vector<ColoredVertexEnu> local_peer_tris;
  std::vector<ColoredVertexEnu>& peer_dst =
      (out_translucent_peer_tris != nullptr) ? *out_translucent_peer_tris : local_peer_tris;
  dst.clear();
  peer_dst.clear();

  if (resolved.render_world_ar) {
    ctx.engine.evaluate_scene_triangles(resolved.resolved_t_exp_mid_us, dst);
    ctx.peer_overlay.process_ego_frame_and_build_triangles(
        packet,
        resolved.T_world_cam,
        resolved.resolved_t_exp_mid_us,
        peer_dst,
        optional_cpu_frame_bytes,
        cpu_format);
    ctx.last_tri_count = dst.size() / 3u;
    ctx.last_peer_tri_count = peer_dst.size() / 3u;
  } else {
    ctx.last_tri_count = 0;
    ctx.last_peer_tri_count = 0;
  }
  return resolved;
}

void CompositorSessionPool::clear_sessions() {
  std::lock_guard<std::mutex> lk(mu_);
  sessions_.clear();
  appearances_.clear();
}

nlohmann::json CompositorSessionPool::snapshot_diagnostics_json() const {
  std::lock_guard<std::mutex> lk(mu_);
  nlohmann::json arr = nlohmann::json::array();
  for (const auto& [did, ctx] : sessions_) {
    arr.push_back({
        {"drone_id", ctx->drone_id},
        {"drm_connector", ctx->drm_connector},
        {"occlusion_triangles", shared_occlusion_.active_triangle_count()},
        {"animated_entity_triangles", ctx->last_tri_count},
        {"peer_translucent_triangles", ctx->last_peer_tri_count},
        {"highlighted_target_gate_seq", ctx->target_gate_seq},
        {"frames_composited", ctx->frames_composited},
        {"last_t_exp_mid_us", ctx->last_t_exp_mid_us},
        {"peer_overlay", ctx->peer_overlay.snapshot_diagnostics_json()},
    });
  }
  return {
      {"loaded_glb_path", loaded_glb_path_},
      {"shared_occlusion_triangles", shared_occlusion_.active_triangle_count()},
      {"peer_graphics_config", peer_cfg_.to_json()},
      {"sessions", std::move(arr)},
  };
}

}  // namespace ar_fpv::gsd
