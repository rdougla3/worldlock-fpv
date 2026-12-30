#pragma once

#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <unordered_map>

#include <Eigen/Core>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/frame_pose_header.hpp"
#include "ar_fpv/synced_frame_packet.hpp"

namespace ar_fpv {

// Pluggable ROI Center-of-Mass (CoM) computer-vision refinement backends.
enum class PeerTrackerMode : std::uint8_t {
  kNullRtkOnly = 0,         // Pure 1PPS-synced PoseRingBuffer(t_exp_mid_us) RTK+IMU trajectory
  kChrominanceBeacon = 1,   // Narrowband YCbCr active LED centroid (+ optional 1PPS+FSYNC strobe)
  kEgoMotionContrast = 2,   // Passive ego-rotation-warped frame residual + local contrast saliency
  kMicroHeatmapCnn = 3,     // 64x64 -> 16x16 fully-convolutional CoM keypoint net (Vulkan / Eigen)
};

// Active beacon operating regime for ChrominanceBeaconTracker.
enum class ChrominanceStrobeMode : std::uint8_t {
  kContinuous = 0,              // Build A: Continuous analog DC COB arm cuffs (zero PWM flicker)
  kFrameAlternatingStrobe = 1,  // Build B: 1PPS+FSYNC even/odd frame-modulated high-peak strobe
};

// Target narrowband chrominance signature in normalized ITU-R BT.709 (Y in [0,1], Cb/Cr in [-0.5,+0.5]).
// Electric Magenta (+Cb, +Cr) occupies the chrominance quadrant essentially empty in natural outdoor
// scenes (blue sky = +Cb/-Cr, green foliage = -Cb/-Cr, brown dirt/bark = -Cb/+Cr, white glints = 0,0).
struct BeaconColorPreset {
  std::string name = "electric_magenta";
  float cb_dir = +0.70710678f;       // Unit target direction in (Cb, Cr) plane
  float cr_dir = +0.70710678f;
  float min_chroma_proj = 0.14f;     // Minimum projection along (cb_dir, cr_dir)
  float max_ortho_chroma = 0.22f;    // Maximum orthogonal chroma deviation
  float min_luma = 0.22f;            // Minimum BT.709 luma Y
  float glint_luma_ceil = 0.96f;     // Reject saturated white sun glints when chroma_norm < glint_min_chroma
  float glint_min_chroma = 0.09f;

  [[nodiscard]] static BeaconColorPreset electric_magenta() noexcept {
    return BeaconColorPreset{};
  }

  [[nodiscard]] static BeaconColorPreset electric_cyan() noexcept {
    BeaconColorPreset p{};
    p.name = "electric_cyan";
    p.cb_dir = +0.58f;
    p.cr_dir = -0.8146f;
    p.min_chroma_proj = 0.15f;
    p.max_ortho_chroma = 0.20f;
    p.min_luma = 0.25f;
    return p;
  }

  [[nodiscard]] static BeaconColorPreset from_name(const std::string& preset_name) noexcept {
    if (preset_name == "electric_cyan" || preset_name == "cyan") {
      return electric_cyan();
    }
    return electric_magenta();
  }
};

// Scenario-level multi-drone peer AR graphics & tracking configuration
// (parsed from ScenarioRecord::rules_json["peer_graphics"] or arena_manifest.json["peer_graphics"]).
struct PeerGraphicsConfig {
  bool enabled = false;
  bool trail_enabled = true;
  double trail_duration_s = 1.60;
  double trail_knot_hz = 90.0;
  float trail_head_width_m = 0.055f;  // Tight, dense contrail core at the drone CoM (~3 cm FWHM)
  float trail_tail_width_m = 0.42f;   // Soft-feathered outer skirt (~0.23 m perceived FWHM max width)
  float trail_max_alpha = 0.90f;
  double head_elastic_blend_s = 0.22;

  bool distant_reticle_enabled = true;
  float reticle_fade_in_start_m = 14.0f;
  float reticle_fade_in_full_m = 20.0f;
  float reticle_angular_radius_rad = 0.018f;  // ~16 px radius @ 1080p, ~11 px @ 720p

  PeerTrackerMode tracker_mode = PeerTrackerMode::kChrominanceBeacon;
  ChrominanceStrobeMode strobe_mode = ChrominanceStrobeMode::kContinuous;
  double max_cv_range_m = 30.0;
  double cv_taper_start_m = 20.0;
  double residual_sync_std_s = 0.002;  // Residual timing uncertainty (s) after 1PPS alignment
  double quad_half_span_m = 0.18;      // Physical 5" quad half-span (m)
  double static_occlusion_margin_m = 0.35;
  double min_psr = 1.85;               // Minimum Peak-to-Sidelobe Ratio for clutter rejection

  [[nodiscard]] static std::string tracker_mode_to_string(PeerTrackerMode m) {
    switch (m) {
      case PeerTrackerMode::kNullRtkOnly:
        return "null_rtk";
      case PeerTrackerMode::kChrominanceBeacon:
        return "chrominance_beacon";
      case PeerTrackerMode::kEgoMotionContrast:
        return "ego_motion_contrast";
      case PeerTrackerMode::kMicroHeatmapCnn:
        return "micro_heatmap_cnn";
    }
    return "null_rtk";
  }

  [[nodiscard]] static PeerTrackerMode tracker_mode_from_string(const std::string& s) noexcept {
    if (s == "null_rtk" || s == "none" || s == "rtk_only") {
      return PeerTrackerMode::kNullRtkOnly;
    }
    if (s == "chrominance_strobe") {
      return PeerTrackerMode::kChrominanceBeacon;
    }
    if (s == "ego_motion_contrast" || s == "motion_contrast") {
      return PeerTrackerMode::kEgoMotionContrast;
    }
    if (s == "micro_heatmap_cnn" || s == "cnn") {
      return PeerTrackerMode::kMicroHeatmapCnn;
    }
    return PeerTrackerMode::kChrominanceBeacon;
  }

  [[nodiscard]] static std::string strobe_mode_to_string(ChrominanceStrobeMode m) {
    return (m == ChrominanceStrobeMode::kFrameAlternatingStrobe)
               ? "frame_alternating_strobe"
               : "continuous";
  }

  [[nodiscard]] static ChrominanceStrobeMode strobe_mode_from_string(const std::string& s) noexcept {
    if (s == "frame_alternating_strobe" || s == "strobe" || s == "chrominance_strobe") {
      return ChrominanceStrobeMode::kFrameAlternatingStrobe;
    }
    return ChrominanceStrobeMode::kContinuous;
  }

  [[nodiscard]] nlohmann::json to_json() const {
    return {
        {"enabled", enabled},
        {"trail_enabled", trail_enabled},
        {"trail_duration_s", trail_duration_s},
        {"trail_knot_hz", trail_knot_hz},
        {"trail_head_width_m", trail_head_width_m},
        {"trail_tail_width_m", trail_tail_width_m},
        {"trail_max_alpha", trail_max_alpha},
        {"head_elastic_blend_s", head_elastic_blend_s},
        {"distant_reticle_enabled", distant_reticle_enabled},
        {"reticle_fade_in_start_m", reticle_fade_in_start_m},
        {"reticle_fade_in_full_m", reticle_fade_in_full_m},
        {"tracker_mode", tracker_mode_to_string(tracker_mode)},
        {"chrominance_strobe_mode", strobe_mode_to_string(strobe_mode)},
        {"max_cv_range_m", max_cv_range_m},
        {"cv_taper_start_m", cv_taper_start_m},
    };
  }

  [[nodiscard]] static PeerGraphicsConfig from_json(
      const nlohmann::json& j,
      bool default_enabled = false) {
    PeerGraphicsConfig cfg{};
    cfg.enabled = default_enabled;
    if (!j.is_object()) {
      return cfg;
    }
    cfg.enabled = j.value("enabled", default_enabled);
    cfg.trail_enabled = j.value("trail_enabled", cfg.trail_enabled);
    cfg.trail_duration_s = j.value("trail_duration_s", cfg.trail_duration_s);
    cfg.trail_knot_hz = j.value("trail_knot_hz", cfg.trail_knot_hz);
    cfg.trail_head_width_m = j.value("trail_head_width_m", cfg.trail_head_width_m);
    cfg.trail_tail_width_m = j.value("trail_tail_width_m", cfg.trail_tail_width_m);
    cfg.trail_max_alpha = j.value("trail_max_alpha", cfg.trail_max_alpha);
    cfg.head_elastic_blend_s = j.value("head_elastic_blend_s", cfg.head_elastic_blend_s);
    cfg.distant_reticle_enabled = j.value("distant_reticle_enabled", cfg.distant_reticle_enabled);
    cfg.reticle_fade_in_start_m = j.value("reticle_fade_in_start_m", cfg.reticle_fade_in_start_m);
    cfg.reticle_fade_in_full_m = j.value("reticle_fade_in_full_m", cfg.reticle_fade_in_full_m);
    if (j.contains("tracker_mode") && j["tracker_mode"].is_string()) {
      const std::string tm = j["tracker_mode"].get<std::string>();
      cfg.tracker_mode = tracker_mode_from_string(tm);
      if (tm == "chrominance_strobe") {
        cfg.strobe_mode = ChrominanceStrobeMode::kFrameAlternatingStrobe;
      }
    }
    if (j.contains("chrominance_strobe_mode") && j["chrominance_strobe_mode"].is_string()) {
      cfg.strobe_mode = strobe_mode_from_string(j["chrominance_strobe_mode"].get<std::string>());
    }
    cfg.max_cv_range_m = j.value("max_cv_range_m", cfg.max_cv_range_m);
    cfg.cv_taper_start_m = j.value("cv_taper_start_m", cfg.cv_taper_start_m);
    return cfg;
  }

  // Applies a partial JSON patch (e.g. {"trail_enabled": false}) onto an existing config.
  void apply_json_patch(const nlohmann::json& patch) {
    if (!patch.is_object()) return;
    nlohmann::json merged = to_json();
    for (auto it = patch.begin(); it != patch.end(); ++it) {
      merged[it.key()] = it.value();
    }
    *this = from_json(merged, enabled);
  }
};

// Higher-level gameplay lock/targeting state driven by scenario rules (e.g. Battle Mode).
enum class PeerLockVisualState : std::uint8_t {
  kNone = 0,                // Inactive (standard racing / non-combat)
  kCandidate = 1,           // Targetable peer in range, awaiting trigger / aim-cone entry
  kAcquiring = 2,           // Converging lock-on animation (lock_progress_01 in [0, 1])
  kLocked = 3,              // Full weapon/ability lock acquired
  kOccludedHold = 4,        // Temporarily behind .glb obstacle during lock retention window
  kDepletedOrCooldown = 5,  // Ability triggered while ammo == 0 or on cooldown
};

// Per-target higher-level rule overrides for a specific ego pilot -> peer pair.
struct PeerGameplayTargetDirective {
  bool allow_trail = true;
  bool allow_reticle = true;
  bool targetable = true;  // False for friendly teammates, respawning, or shielded peers
  PeerLockVisualState lock_state = PeerLockVisualState::kNone;
  float lock_progress_01 = 0.0f;
  nlohmann::json custom_state = nlohmann::json::object();

  [[nodiscard]] static std::string lock_state_to_string(PeerLockVisualState s) {
    switch (s) {
      case PeerLockVisualState::kNone:
        return "none";
      case PeerLockVisualState::kCandidate:
        return "candidate";
      case PeerLockVisualState::kAcquiring:
        return "acquiring";
      case PeerLockVisualState::kLocked:
        return "locked";
      case PeerLockVisualState::kOccludedHold:
        return "occluded_hold";
      case PeerLockVisualState::kDepletedOrCooldown:
        return "depleted_or_cooldown";
    }
    return "none";
  }

  [[nodiscard]] static PeerLockVisualState lock_state_from_string(const std::string& s) noexcept {
    if (s == "candidate") return PeerLockVisualState::kCandidate;
    if (s == "acquiring") return PeerLockVisualState::kAcquiring;
    if (s == "locked") return PeerLockVisualState::kLocked;
    if (s == "occluded_hold") return PeerLockVisualState::kOccludedHold;
    if (s == "depleted_or_cooldown" || s == "no_ammo" || s == "cooldown") {
      return PeerLockVisualState::kDepletedOrCooldown;
    }
    return PeerLockVisualState::kNone;
  }

  [[nodiscard]] nlohmann::json to_json() const {
    return {
        {"allow_trail", allow_trail},
        {"allow_reticle", allow_reticle},
        {"targetable", targetable},
        {"lock_state", lock_state_to_string(lock_state)},
        {"lock_progress_01", lock_progress_01},
        {"custom_state", custom_state},
    };
  }

  [[nodiscard]] static PeerGameplayTargetDirective from_json(const nlohmann::json& j) {
    PeerGameplayTargetDirective d{};
    if (!j.is_object()) return d;
    d.allow_trail = j.value("allow_trail", d.allow_trail);
    d.allow_reticle = j.value("allow_reticle", d.allow_reticle);
    d.targetable = j.value("targetable", d.targetable);
    if (j.contains("lock_state") && j["lock_state"].is_string()) {
      d.lock_state = lock_state_from_string(j["lock_state"].get<std::string>());
    }
    d.lock_progress_01 = j.value("lock_progress_01", d.lock_progress_01);
    if (j.contains("custom_state") && j["custom_state"].is_object()) {
      d.custom_state = j["custom_state"];
    }
    return d;
  }
};

// Higher-level per-ego-pilot gameplay state gating peer AR overlay effects (ammo, cooldowns,
// energy/capacitor resources, RC trigger state, and per-peer targeting/team directives).
struct EgoGameplayOverlayState {
  bool effects_enabled = true;
  bool ability_trigger_active = false;
  int ammo_remaining = -1;            // -1 = unlimited; 0 = empty/depleted; > 0 = charges left
  float cooldown_remaining_s = 0.0f;  // > 0 while ability is cooling down
  float resource_energy_01 = 1.0f;    // [0, 1] normalized energy/capacitor pool
  std::string active_ability_id;
  std::unordered_map<std::string, PeerGameplayTargetDirective> peer_directives;

  // True when higher-level resource/ammo/cooldown gates permit active lock acquisition.
  [[nodiscard]] bool can_activate_lock_ability() const noexcept {
    return effects_enabled && (ammo_remaining != 0) && (cooldown_remaining_s <= 0.0f) &&
           (resource_energy_01 > 0.0f);
  }

  [[nodiscard]] nlohmann::json to_json() const {
    nlohmann::json peers_j = nlohmann::json::object();
    for (const auto& [pid, dir] : peer_directives) {
      peers_j[pid] = dir.to_json();
    }
    return {
        {"effects_enabled", effects_enabled},
        {"ability_trigger_active", ability_trigger_active},
        {"ammo_remaining", ammo_remaining},
        {"cooldown_remaining_s", cooldown_remaining_s},
        {"resource_energy_01", resource_energy_01},
        {"active_ability_id", active_ability_id},
        {"peer_directives", std::move(peers_j)},
    };
  }

  [[nodiscard]] static EgoGameplayOverlayState from_json(const nlohmann::json& j) {
    EgoGameplayOverlayState s{};
    if (!j.is_object()) return s;
    s.effects_enabled = j.value("effects_enabled", s.effects_enabled);
    s.ability_trigger_active = j.value("ability_trigger_active", s.ability_trigger_active);
    s.ammo_remaining = j.value("ammo_remaining", s.ammo_remaining);
    s.cooldown_remaining_s = j.value("cooldown_remaining_s", s.cooldown_remaining_s);
    s.resource_energy_01 = j.value("resource_energy_01", s.resource_energy_01);
    s.active_ability_id = j.value("active_ability_id", s.active_ability_id);
    if (j.contains("peer_directives") && j["peer_directives"].is_object()) {
      for (auto it = j["peer_directives"].begin(); it != j["peer_directives"].end(); ++it) {
        s.peer_directives[it.key()] = PeerGameplayTargetDirective::from_json(it.value());
      }
    }
    return s;
  }
};

// Uncertainty-sized pixel Region of Interest around a peer drone's projected 3D prior.
struct RoiWindow {
  bool in_front_and_in_fov = false;
  bool occluded_by_static_mesh = false;
  double u0_px = 0.0;                  // Expected center pixel X
  double v0_px = 0.0;                  // Expected center pixel Y
  int x0 = 0;                          // Clamped top-left ROI pixel X
  int y0 = 0;                          // Clamped top-left ROI pixel Y
  int width = 0;                       // Clamped ROI width in pixels
  int height = 0;                      // Clamped ROI height in pixels
  double range_m = 0.0;                // Euclidean camera-to-peer distance r (m)
  double static_mesh_depth_m = 500.0;  // Closest static .glb obstacle distance along peer ray (m)
  double expected_quad_radius_px = 0.0;
};

struct RoiFrameContext {
  KannalaBrandtIntrinsics intrinsics{};
  FramePoseHeader curr_ego_pose{};
  bool has_prev_ego_pose = false;
  FramePoseHeader prev_ego_pose{};
  RoiWindow roi{};
  BeaconColorPreset beacon_preset{};
  ChrominanceStrobeMode strobe_mode = ChrominanceStrobeMode::kContinuous;
  // When strobe_mode == kFrameAlternatingStrobe, specifies whether current frame_id is an ON pulse
  // (e.g., (curr_ego_pose.frame_id % 2) == expected_strobe_on_parity).
  std::uint32_t expected_strobe_on_parity = 0;
  double min_psr = 1.85;
};

struct RoiCentroidObservation {
  bool valid = false;
  double u_px = 0.0;
  double v_px = 0.0;
  double sigma_px = 2.5;
  double confidence = 0.0;             // [0, 1] normalized detector confidence
  double peak_to_sidelobe_ratio = 0.0; // Sharpness metric rejecting scattered tree/foliage clutter
};

// Transport- and hardware-decoupled ROI Center-of-Mass tracker plugin interface.
class IRoiCentroidTracker {
 public:
  virtual ~IRoiCentroidTracker() = default;

  [[nodiscard]] virtual PeerTrackerMode mode() const noexcept = 0;

  // Deterministic CPU reference execution over raw RGBA8 or 2-plane NV12 image buffers.
  [[nodiscard]] virtual RoiCentroidObservation detect_cpu(
      const RoiFrameContext& ctx,
      std::span<const std::uint8_t> curr_frame_bytes,
      std::span<const std::uint8_t> prev_frame_bytes,
      VideoPixelFormat format) = 0;

  // Optional zero-copy Vulkan Compute dispatch directly on the decoded NV12 / RGBA8 VkImage.
  // Returns std::nullopt if no GPU dispatcher is attached so callers fall back cleanly.
  [[nodiscard]] virtual std::optional<RoiCentroidObservation> detect_gpu(
      const RoiFrameContext& ctx,
      const GpuImageHandle& curr_gpu_image,
      const GpuImageHandle* prev_gpu_image = nullptr) {
    (void)ctx;
    (void)curr_gpu_image;
    (void)prev_gpu_image;
    return std::nullopt;
  }
};

}  // namespace ar_fpv
