#include "peer_swarm_overlay_manager.hpp"

#include <algorithm>
#include <cmath>

#include "chrominance_beacon_tracker.hpp"
#include "ego_motion_contrast_tracker.hpp"
#include "micro_heatmap_cnn_tracker.hpp"
#include "null_roi_tracker.hpp"
#include "vulkan_roi_compute_dispatcher.hpp"

namespace ar_fpv {

std::unique_ptr<IRoiCentroidTracker> create_roi_centroid_tracker(
    PeerTrackerMode mode,
    VulkanRoiComputeDispatcher* optional_gpu_dispatcher) {
  switch (mode) {
    case PeerTrackerMode::kNullRtkOnly:
      return std::make_unique<NullRoiTracker>();
    case PeerTrackerMode::kChrominanceBeacon:
      return std::make_unique<ChrominanceBeaconTracker>(optional_gpu_dispatcher);
    case PeerTrackerMode::kEgoMotionContrast:
      return std::make_unique<EgoMotionContrastTracker>(optional_gpu_dispatcher);
    case PeerTrackerMode::kMicroHeatmapCnn:
      return std::make_unique<MicroHeatmapCnnTracker>(optional_gpu_dispatcher);
  }
  return std::make_unique<NullRoiTracker>();
}

PeerSwarmOverlayManager::PeerSwarmOverlayManager(
    const PeerGraphicsConfig& cfg,
    VulkanRoiComputeDispatcher* optional_gpu_dispatcher)
    : cfg_(cfg),
      gpu_dispatcher_(optional_gpu_dispatcher),
      tracker_(create_roi_centroid_tracker(cfg.tracker_mode, optional_gpu_dispatcher)) {
  install_default_effects_unlocked();
}

void PeerSwarmOverlayManager::install_default_effects_unlocked() {
  effects_.clear();
  effects_.push_back(std::make_unique<RibbonTrailOverlayEffect>());
  effects_.push_back(std::make_unique<DistantDiamondReticleEffect>());
  effects_.push_back(std::make_unique<LockAcquisitionOverlayEffect>());
}

void PeerSwarmOverlayManager::set_config(const PeerGraphicsConfig& cfg) {
  std::lock_guard<std::mutex> lk(mu_);
  const bool mode_changed = (!tracker_ || tracker_->mode() != cfg.tracker_mode);
  cfg_ = cfg;
  if (mode_changed) {
    tracker_ = create_roi_centroid_tracker(cfg_.tracker_mode, gpu_dispatcher_);
  }
}

PeerGraphicsConfig PeerSwarmOverlayManager::config() const {
  std::lock_guard<std::mutex> lk(mu_);
  return cfg_;
}

void PeerSwarmOverlayManager::set_gameplay_overlay_state(const EgoGameplayOverlayState& state) {
  std::lock_guard<std::mutex> lk(mu_);
  gameplay_state_ = state;
}

EgoGameplayOverlayState PeerSwarmOverlayManager::gameplay_overlay_state() const {
  std::lock_guard<std::mutex> lk(mu_);
  return gameplay_state_;
}

void PeerSwarmOverlayManager::reset_default_overlay_effects() {
  std::lock_guard<std::mutex> lk(mu_);
  install_default_effects_unlocked();
}

void PeerSwarmOverlayManager::clear_overlay_effects() {
  std::lock_guard<std::mutex> lk(mu_);
  effects_.clear();
}

void PeerSwarmOverlayManager::add_overlay_effect(std::unique_ptr<IPeerOverlayEffect> effect) {
  if (!effect) return;
  std::lock_guard<std::mutex> lk(mu_);
  const std::string_view id = effect->effect_id();
  effects_.erase(
      std::remove_if(
          effects_.begin(),
          effects_.end(),
          [id](const std::unique_ptr<IPeerOverlayEffect>& e) {
            return e && e->effect_id() == id;
          }),
      effects_.end());
  effects_.push_back(std::move(effect));
}

bool PeerSwarmOverlayManager::remove_overlay_effect(std::string_view effect_id) {
  std::lock_guard<std::mutex> lk(mu_);
  const auto old_sz = effects_.size();
  effects_.erase(
      std::remove_if(
          effects_.begin(),
          effects_.end(),
          [effect_id](const std::unique_ptr<IPeerOverlayEffect>& e) {
            return e && e->effect_id() == effect_id;
          }),
      effects_.end());
  return effects_.size() != old_sz;
}

std::vector<std::string> PeerSwarmOverlayManager::registered_effect_ids() const {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<std::string> ids;
  ids.reserve(effects_.size());
  for (const auto& e : effects_) {
    if (e) ids.emplace_back(e->effect_id());
  }
  return ids;
}

void PeerSwarmOverlayManager::set_gpu_dispatcher(VulkanRoiComputeDispatcher* dispatcher) {
  std::lock_guard<std::mutex> lk(mu_);
  gpu_dispatcher_ = dispatcher;
  tracker_ = create_roi_centroid_tracker(cfg_.tracker_mode, gpu_dispatcher_);
}

void PeerSwarmOverlayManager::set_static_occlusion_mesh(const StaticTerrainMesh& mesh) {
  std::lock_guard<std::mutex> lk(mu_);
  ray_occluder_.build(mesh);
}

void PeerSwarmOverlayManager::set_static_occlusion_triangles(
    std::span<const Eigen::Vector3f> expanded_tris_enu) {
  std::lock_guard<std::mutex> lk(mu_);
  ray_occluder_.build_from_expanded_triangles(expanded_tris_enu);
}

void PeerSwarmOverlayManager::set_ego_drone_id(const std::string& ego_drone_id) {
  std::lock_guard<std::mutex> lk(mu_);
  ego_drone_id_ = ego_drone_id;
}

void PeerSwarmOverlayManager::configure_peer_appearance(
    const std::string& peer_id,
    const std::string& accent_color_hex,
    const BeaconColorPreset& beacon_preset,
    std::uint32_t strobe_on_parity) {
  std::lock_guard<std::mutex> lk(mu_);
  auto& entry = peers_[peer_id];
  if (!entry) {
    entry = std::make_unique<PeerTrackEntry>();
    entry->peer_id = peer_id;
  }
  entry->accent_rgb = PeerTrailGeometryBuilder::parse_hex_color_rgb(accent_color_hex);
  entry->beacon_preset = beacon_preset;
  entry->strobe_on_parity = strobe_on_parity;
}

void PeerSwarmOverlayManager::ingest_peer_pose_state(
    const std::string& peer_id,
    const StampedPoseState& state) {
  std::lock_guard<std::mutex> lk(mu_);
  if (!ego_drone_id_.empty() && peer_id == ego_drone_id_) {
    return;
  }
  auto& entry = peers_[peer_id];
  if (!entry) {
    entry = std::make_unique<PeerTrackEntry>();
    entry->peer_id = peer_id;
  }
  entry->pose_ring.push_state(state);
}

void PeerSwarmOverlayManager::process_ego_frame_and_build_triangles(
    const SyncedFramePacket& packet,
    const Sophus::SE3d& resolved_T_world_ego_cam,
    std::uint64_t resolved_t_exp_mid_us,
    std::vector<ColoredVertexEnu>& out_translucent_tris,
    std::span<const std::uint8_t> optional_cpu_curr_bytes,
    VideoPixelFormat cpu_format) {
  std::lock_guard<std::mutex> lk(mu_);
  last_target_snapshots_.clear();
  if (!cfg_.enabled || peers_.empty()) {
    return;
  }

  FramePoseHeader eff_hdr = packet.pose_header;
  eff_hdr.t_exp_mid_us = resolved_t_exp_mid_us;
  eff_hdr.T_world_cam = FramePoseHeader::to_wire_pose(resolved_T_world_ego_cam);

  const Eigen::Vector3d p_cam_enu = resolved_T_world_ego_cam.translation();
  const Eigen::Vector3d cam_fwd_enu = resolved_T_world_ego_cam.so3() * Eigen::Vector3d::UnitZ();

  std::vector<ResolvedPeerTargetView> target_views;
  target_views.reserve(peers_.size());

  for (auto& [pid, entry_ptr] : peers_) {
    if (!ego_drone_id_.empty() && pid == ego_drone_id_) continue;
    auto& entry = *entry_ptr;
    entry.bias_kf.predict(resolved_t_exp_mid_us);
    entry.last_obs_valid = false;

    ResolvedPeerTargetView view{};
    view.peer_id = pid;
    view.pose_buffer = &entry.pose_ring;
    view.accent_rgb = entry.accent_rgb;
    const auto dir_it = gameplay_state_.peer_directives.find(pid);
    if (dir_it != gameplay_state_.peer_directives.end()) {
      view.directive = &dir_it->second;
    }

    const PoseQueryResult qr = entry.pose_ring.query_pose_at(resolved_t_exp_mid_us);
    if (qr.mode != PoseLookupMode::kUnavailable) {
      const RoiWindow roi = compute_peer_roi_window(
          packet.intrinsics,
          resolved_T_world_ego_cam,
          eff_hdr.pos_std_m,
          eff_hdr.att_std_rad,
          qr.state,
          cfg_,
          ray_occluder_.empty() ? nullptr : &ray_occluder_);
      entry.last_roi_in_fov = roi.in_front_and_in_fov;
      entry.last_occluded = roi.occluded_by_static_mesh;
      entry.last_range_m = roi.range_m;

      if (roi.occluded_by_static_mesh) {
        ++entry.static_occluded_skips;
      } else if (roi.in_front_and_in_fov && roi.range_m <= cfg_.max_cv_range_m &&
                 tracker_ && tracker_->mode() != PeerTrackerMode::kNullRtkOnly) {
        RoiFrameContext rctx{};
        rctx.intrinsics = packet.intrinsics;
        rctx.curr_ego_pose = eff_hdr;
        rctx.has_prev_ego_pose = has_prev_ego_;
        rctx.prev_ego_pose = prev_ego_pose_;
        rctx.roi = roi;
        rctx.beacon_preset = entry.beacon_preset;
        rctx.strobe_mode = cfg_.strobe_mode;
        rctx.expected_strobe_on_parity = entry.strobe_on_parity;
        rctx.min_psr = cfg_.min_psr;

        RoiCentroidObservation obs{};
        bool ran_gpu = false;
        if (packet.image.vk_image_view != 0 || packet.image.vk_image != 0) {
          const GpuImageHandle* prev_ptr =
              (has_prev_ego_ && (prev_gpu_image_.vk_image_view != 0 || prev_gpu_image_.vk_image != 0))
                  ? &prev_gpu_image_
                  : nullptr;
          const auto gpu_obs = tracker_->detect_gpu(rctx, packet.image, prev_ptr);
          if (gpu_obs.has_value()) {
            obs = *gpu_obs;
            ran_gpu = true;
          }
        }
        if (!ran_gpu && !optional_cpu_curr_bytes.empty()) {
          obs = tracker_->detect_cpu(
              rctx,
              optional_cpu_curr_bytes,
              std::span<const std::uint8_t>(prev_cpu_bytes_),
              cpu_format);
        }
        if (obs.valid) {
          entry.last_obs_valid = entry.bias_kf.update_from_roi_observation(
              packet.intrinsics, resolved_T_world_ego_cam, qr.state, roi, obs, cfg_);
        }
      }

      view.pose_available = true;
      view.raw_rtk_pos_enu_m = qr.state.T_world_body.translation();
      view.bias_enu_m = entry.bias_kf.bias_enu_m();
      view.fused_com_enu_m = view.raw_rtk_pos_enu_m + view.bias_enu_m;
      view.velocity_enu_mps = qr.state.v_world_enu;
      const Eigen::Vector3d los_fused = view.fused_com_enu_m - p_cam_enu;
      view.range_m = los_fused.norm();
      if (view.range_m > 1e-6) {
        const double cos_b = std::clamp(cam_fwd_enu.dot(los_fused / view.range_m), -1.0, 1.0);
        view.boresight_angle_rad = std::acos(cos_b);
      }
      entry.last_boresight_angle_rad = view.boresight_angle_rad;
      view.in_front_and_in_fov = roi.in_front_and_in_fov;
      view.occluded_by_static_mesh = roi.occluded_by_static_mesh;
      view.cv_obs_valid = entry.last_obs_valid;
    } else {
      view.bias_enu_m = entry.bias_kf.bias_enu_m();
    }

    last_target_snapshots_.push_back({
        view.peer_id,
        view.pose_available,
        view.fused_com_enu_m,
        view.velocity_enu_mps,
        view.range_m,
        view.boresight_angle_rad,
        view.in_front_and_in_fov,
        view.occluded_by_static_mesh,
        view.cv_obs_valid,
    });
    target_views.push_back(std::move(view));
  }

  if (gameplay_state_.effects_enabled && !effects_.empty()) {
    PeerOverlayFrameContext fctx{};
    fctx.T_world_ego_cam = resolved_T_world_ego_cam;
    fctx.intrinsics = packet.intrinsics;
    fctx.t_exp_mid_us = resolved_t_exp_mid_us;
    fctx.config = &cfg_;
    fctx.gameplay = &gameplay_state_;

    std::vector<DepthSortedPeerQuad> quads;
    for (const auto& fx : effects_) {
      if (fx) {
        fx->emit_quads(fctx, target_views, quads);
      }
    }
    finalize_depth_sorted_peer_quads(quads, out_translucent_tris);
  }

  has_prev_ego_ = true;
  prev_ego_pose_ = eff_hdr;
  prev_gpu_image_ = packet.image;
  if (!optional_cpu_curr_bytes.empty()) {
    prev_cpu_bytes_.assign(optional_cpu_curr_bytes.begin(), optional_cpu_curr_bytes.end());
  }
}

std::optional<Eigen::Vector3d> PeerSwarmOverlayManager::query_fused_peer_com_enu(
    const std::string& peer_id,
    std::uint64_t t_exp_mid_us) const {
  std::lock_guard<std::mutex> lk(mu_);
  const auto it = peers_.find(peer_id);
  if (it == peers_.end() || !it->second) return std::nullopt;
  return PeerTrailGeometryBuilder::evaluate_fused_peer_com_enu(
      it->second->pose_ring, t_exp_mid_us, it->second->bias_kf.bias_enu_m());
}

std::vector<ResolvedPeerTargetSnapshot> PeerSwarmOverlayManager::last_resolved_targets() const {
  std::lock_guard<std::mutex> lk(mu_);
  return last_target_snapshots_;
}

std::vector<PeerOverlayDiagnostics> PeerSwarmOverlayManager::snapshot_diagnostics() const {
  std::lock_guard<std::mutex> lk(mu_);
  std::vector<PeerOverlayDiagnostics> out;
  out.reserve(peers_.size());
  for (const auto& [pid, e] : peers_) {
    if (!ego_drone_id_.empty() && pid == ego_drone_id_) continue;
    PeerOverlayDiagnostics d{};
    d.peer_id = pid;
    d.learned_bias_enu_m = e->bias_kf.bias_enu_m();
    d.cv_accepted_updates = e->bias_kf.accepted_updates();
    d.cv_rejected_outliers = e->bias_kf.rejected_outliers();
    d.static_mesh_occluded_skips = e->static_occluded_skips;
    d.last_roi_in_fov = e->last_roi_in_fov;
    d.last_occluded_by_static_mesh = e->last_occluded;
    d.last_obs_valid = e->last_obs_valid;
    d.last_range_m = e->last_range_m;
    d.last_boresight_angle_rad = e->last_boresight_angle_rad;
    out.push_back(std::move(d));
  }
  return out;
}

nlohmann::json PeerSwarmOverlayManager::snapshot_diagnostics_json() const {
  const auto diags = snapshot_diagnostics();
  const auto fx_ids = registered_effect_ids();
  const auto gp = gameplay_overlay_state();
  nlohmann::json arr = nlohmann::json::array();
  for (const auto& d : diags) {
    arr.push_back({
        {"peer_id", d.peer_id},
        {"learned_bias_enu_m",
         {d.learned_bias_enu_m.x(), d.learned_bias_enu_m.y(), d.learned_bias_enu_m.z()}},
        {"learned_bias_norm_cm", d.learned_bias_enu_m.norm() * 100.0},
        {"cv_accepted_updates", d.cv_accepted_updates},
        {"cv_rejected_outliers", d.cv_rejected_outliers},
        {"static_mesh_occluded_skips", d.static_mesh_occluded_skips},
        {"last_roi_in_fov", d.last_roi_in_fov},
        {"last_occluded_by_static_mesh", d.last_occluded_by_static_mesh},
        {"last_obs_valid", d.last_obs_valid},
        {"last_range_m", d.last_range_m},
        {"last_boresight_angle_deg", d.last_boresight_angle_rad * (180.0 / 3.14159265358979323846)},
    });
  }
  return {
      {"config", config().to_json()},
      {"registered_effects", fx_ids},
      {"gameplay_state", gp.to_json()},
      {"peers", std::move(arr)},
  };
}

}  // namespace ar_fpv
