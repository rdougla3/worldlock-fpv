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
  return true;
}

void CompositorSessionPool::configure_drone_session(
    const std::string& drone_id,
    const std::string& drm_connector,
    const std::vector<VirtualSceneEntity>& scene_entities) {
  std::lock_guard<std::mutex> lk(mu_);
  auto ctx = std::make_unique<DroneCompositorContext>();
  ctx->drone_id = drone_id;
  ctx->drm_connector = drm_connector;
  ctx->engine.set_occlusion_provider(&shared_occlusion_);
  ctx->engine.set_scene_entities(scene_entities);
  ctx->engine.update_target_gate_highlight(0, -1);
  sessions_[drone_id] = std::move(ctx);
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
    std::vector<ColoredVertexEnu>* out_evaluated_tris) {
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
  if (resolved.render_world_ar) {
    ctx.engine.evaluate_scene_triangles(resolved.resolved_t_exp_mid_us, dst);
    ctx.last_tri_count = dst.size();
  } else {
    dst.clear();
    ctx.last_tri_count = 0;
  }
  return resolved;
}

void CompositorSessionPool::clear_sessions() {
  std::lock_guard<std::mutex> lk(mu_);
  sessions_.clear();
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
        {"highlighted_target_gate_seq", ctx->target_gate_seq},
        {"frames_composited", ctx->frames_composited},
        {"last_t_exp_mid_us", ctx->last_t_exp_mid_us},
    });
  }
  return {
      {"loaded_glb_path", loaded_glb_path_},
      {"shared_occlusion_triangles", shared_occlusion_.active_triangle_count()},
      {"sessions", std::move(arr)},
  };
}

}  // namespace ar_fpv::gsd
