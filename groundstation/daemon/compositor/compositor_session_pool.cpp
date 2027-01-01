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

void CompositorSessionPool::configure_worldlock_scene_graph(
    ResolvedSceneGraph scene_graph,
    std::vector<PortalPassageSpec> ordered_passages,
    Eigen::Vector3f course_neon_hue_rgb,
    visual_design::AmbientExposureProfile exposure_profile) {
  std::lock_guard<std::mutex> lk(mu_);
  shared_scene_graph_ = std::move(scene_graph);
  ordered_passages_ = std::move(ordered_passages);
  course_neon_hue_rgb_ = course_neon_hue_rgb;
  exposure_profile_ = exposure_profile;
  has_worldlock_scene_graph_ = true;
}

void CompositorSessionPool::set_pickup_runtime_state(
    const std::string& node_id,
    visual_design::PickupLifecycleState state,
    float cooldown_progress_01,
    std::uint64_t t_event_exp_us) {
  std::lock_guard<std::mutex> lk(mu_);
  pickup_runtime_[node_id] = {state, cooldown_progress_01, t_event_exp_us};
}

void CompositorSessionPool::set_zone_runtime_state(
    const std::string& node_id,
    float capture_progress_01,
    bool contested) {
  std::lock_guard<std::mutex> lk(mu_);
  zone_runtime_[node_id] = {capture_progress_01, contested};
}

void CompositorSessionPool::update_drone_target_gate(
    const std::string& drone_id,
    int next_target_gate_seq,
    int just_cleared_gate_seq) {
  std::lock_guard<std::mutex> lk(mu_);
  auto it = sessions_.find(drone_id);
  if (it == sessions_.end()) return;
  it->second->target_gate_seq = next_target_gate_seq;
  it->second->last_cleared_gate_seq = just_cleared_gate_seq;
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

ResolvedRenderPose CompositorSessionPool::evaluate_drone_worldlock_batch(
    const std::string& drone_id,
    const SyncedFramePacket& packet,
    visual_design::WorldlockRenderBatch& out_batch,
    std::vector<ColoredVertexEnu>* out_peer_translucent_tris,
    bool is_countdown,
    float countdown_remaining_s,
    std::span<const std::uint8_t> optional_cpu_frame_bytes,
    VideoPixelFormat cpu_format) {
  std::lock_guard<std::mutex> lk(mu_);
  out_batch.clear();
  if (out_peer_translucent_tris != nullptr) out_peer_translucent_tris->clear();
  auto it = sessions_.find(drone_id);
  if (it == sessions_.end()) {
    return ResolvedRenderPose{};
  }
  auto& ctx = *it->second;
  const ResolvedRenderPose resolved = ctx.engine.process_frame(packet);
  ++ctx.frames_composited;
  ctx.last_t_exp_mid_us = resolved.resolved_t_exp_mid_us;
  if (!resolved.render_world_ar) {
    ctx.last_tri_count = 0;
    ctx.last_peer_tri_count = 0;
    return resolved;
  }

  if (has_worldlock_scene_graph_) {
    std::string active_gate_id;
    PortalDirection active_dir = PortalDirection::kForward;
    std::string standby_gate_id;
    PortalDirection standby_dir = PortalDirection::kForward;

    if (!ordered_passages_.empty()) {
      const int n_pass = static_cast<int>(ordered_passages_.size());
      const int a_idx = std::clamp(ctx.target_gate_seq, 0, n_pass - 1);
      active_gate_id = ordered_passages_[static_cast<std::size_t>(a_idx)].gate_node_id;
      active_dir = ordered_passages_[static_cast<std::size_t>(a_idx)].direction;
      if (a_idx + 1 < n_pass) {
        standby_gate_id = ordered_passages_[static_cast<std::size_t>(a_idx + 1)].gate_node_id;
        standby_dir = ordered_passages_[static_cast<std::size_t>(a_idx + 1)].direction;
      }
    }

    for (const auto& node : shared_scene_graph_.nodes()) {
      if (node.is_group || !node.blueprint.has_value()) continue;

      visual_design::AssetInstanceVisualContext vctx{};
      vctx.T_world_node_enu = node.T_world_enu;
      vctx.scale_xyz = node.world_scale_xyz;
      vctx.grounded = (node.raw.placement_mode == "ground_snap");
      vctx.ground_elevation_enu_m = 0.0f;
      vctx.param_overrides = node.raw.param_overrides_json;
      vctx.animation = node.resolved_animation;
      vctx.neon_hue_override_rgb = course_neon_hue_rgb_;

      if (node.blueprint->has_capability(visual_design::AssetCapabilityFlags::kPortalTraverse)) {
        if (ordered_passages_.empty()) {
          vctx.hdr_power_gain = 2.40f;
          vctx.active_focus_01 = 0.65f;
        } else if (node.raw.instance_id == active_gate_id) {
          vctx.hdr_power_gain = 3.90f;
          vctx.active_focus_01 = 1.00f;
          vctx.reverse_portal_direction = (active_dir == PortalDirection::kReverse);
          vctx.is_countdown = is_countdown;
          vctx.countdown_remaining_s = countdown_remaining_s;
        } else if (node.raw.instance_id == standby_gate_id) {
          vctx.hdr_power_gain = 0.86f;
          vctx.active_focus_01 = 0.42f;
          vctx.reverse_portal_direction = (standby_dir == PortalDirection::kReverse);
        } else {
          vctx.hdr_power_gain = 0.11f;
          vctx.active_focus_01 = 0.0f;
        }
      } else if (node.blueprint->has_capability(visual_design::AssetCapabilityFlags::kProximityTrigger)) {
        if (const auto pit = pickup_runtime_.find(node.raw.instance_id);
            pit != pickup_runtime_.end()) {
          vctx.pickup_state = pit->second.state;
          vctx.cooldown_progress_01 = pit->second.cooldown_progress_01;
          vctx.t_event_exp_us = pit->second.t_event_exp_us;
        }
      } else if (node.blueprint->has_capability(visual_design::AssetCapabilityFlags::kVolumeZone)) {
        if (const auto zit = zone_runtime_.find(node.raw.instance_id); zit != zone_runtime_.end()) {
          vctx.zone_capture_progress_01 = zit->second.capture_progress_01;
          vctx.zone_contested = zit->second.contested;
        }
      }

      visual_design::AssetCatalog::emit_world_asset_instance(
          resolved.T_world_cam,
          resolved.resolved_t_exp_mid_us,
          *node.blueprint,
          vctx,
          exposure_profile_,
          out_batch);
    }
  } else {
    ctx.engine.evaluate_scene_triangles(
        resolved.resolved_t_exp_mid_us, out_batch.opaque_tris_enu);
  }

  std::vector<ColoredVertexEnu> local_peer_tris;
  std::vector<ColoredVertexEnu>& peer_dst =
      (out_peer_translucent_tris != nullptr) ? *out_peer_translucent_tris : local_peer_tris;
  ctx.peer_overlay.process_ego_frame_and_build_triangles(
      packet,
      resolved.T_world_cam,
      resolved.resolved_t_exp_mid_us,
      peer_dst,
      optional_cpu_frame_bytes,
      cpu_format);

  ctx.last_tri_count = out_batch.opaque_tris_enu.size() / 3u;
  ctx.last_peer_tri_count = out_batch.translucent_quads_enu.size() * 2u + (peer_dst.size() / 3u);
  return resolved;
}

void CompositorSessionPool::clear_sessions() {
  std::lock_guard<std::mutex> lk(mu_);
  sessions_.clear();
  appearances_.clear();
  has_worldlock_scene_graph_ = false;
  ordered_passages_.clear();
  pickup_runtime_.clear();
  zone_runtime_.clear();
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
