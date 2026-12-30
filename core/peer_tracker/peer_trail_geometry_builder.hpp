#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/peer_drone_tracker.hpp"
#include "ar_fpv/pose_provider.hpp"
#include "virtual_entity_geometry.hpp"

namespace ar_fpv {

// Single 3D world-space translucent quad (2 triangles in canonical ENU meters) tagged with its
// Euclidean camera distance so multiple independent `IPeerOverlayEffect` plugins can emit into a
// shared buffer and undergo one global far-to-near premultiplied-alpha sort.
struct DepthSortedPeerQuad {
  double dist_cam_m = 0.0;
  ColoredVertexEnu v[6]{};

  [[nodiscard]] static DepthSortedPeerQuad make(
      double dist_m,
      const Eigen::Vector3f& a0,
      const Eigen::Vector3f& a1,
      const Eigen::Vector3f& b1,
      const Eigen::Vector3f& b0,
      const Eigen::Vector4f& col_a,
      const Eigen::Vector4f& col_b) noexcept;
};

// Sorts `quads` far-to-near (`dist_cam_m` descending) and appends their `6 * N` vertices into
// `out_translucent_tris` for `VulkanMultiviewPipeline`'s premultiplied translucent subpass.
void finalize_depth_sorted_peer_quads(
    std::vector<DepthSortedPeerQuad>& quads,
    std::vector<ColoredVertexEnu>& out_translucent_tris);

// Per-peer perception + gameplay view evaluated at `t_exp_mid_us` and passed to every registered
// `IPeerOverlayEffect` plugin.
struct ResolvedPeerTargetView {
  std::string peer_id;
  const IPoseProvider* pose_buffer = nullptr;
  bool pose_available = false;
  Eigen::Vector3d raw_rtk_pos_enu_m = Eigen::Vector3d::Zero();
  Eigen::Vector3d fused_com_enu_m = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity_enu_mps = Eigen::Vector3d::Zero();
  Eigen::Vector3d bias_enu_m = Eigen::Vector3d::Zero();
  Eigen::Vector3f accent_rgb{0.95f, 0.15f, 0.85f};
  double range_m = 0.0;
  double boresight_angle_rad = 0.0;  // Angle from ego camera optical axis (+Z_rdf) to fused CoM
  bool in_front_and_in_fov = false;
  bool occluded_by_static_mesh = false;
  bool cv_obs_valid = false;
  const PeerGameplayTargetDirective* directive = nullptr;
};

// Copy-safe value snapshot of a resolved peer target for higher-level game rule engines
// (e.g. Battle Mode lock timers, aim-cone checks, and ammo consumption logic).
struct ResolvedPeerTargetSnapshot {
  std::string peer_id;
  bool pose_available = false;
  Eigen::Vector3d fused_com_enu_m = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity_enu_mps = Eigen::Vector3d::Zero();
  double range_m = 0.0;
  double boresight_angle_rad = 0.0;
  bool in_front_and_in_fov = false;
  bool occluded_by_static_mesh = false;
  bool cv_obs_valid = false;
};

// Frame-wide ego camera + configuration + higher-level gameplay conditions passed to overlay effects.
struct PeerOverlayFrameContext {
  Sophus::SE3d T_world_ego_cam{};
  KannalaBrandtIntrinsics intrinsics{};
  std::uint64_t t_exp_mid_us = 0;
  const PeerGraphicsConfig* config = nullptr;
  const EgoGameplayOverlayState* gameplay = nullptr;
};

// Modular peer AR visual effect plugin interface.
// Perceptions, 1PPS trajectory lookup, `.glb` line-of-sight occlusion, ROI CV, and Bias-KF live in
// `PeerSwarmOverlayManager`; visual animations (racing ribbons, distant diamonds, Battle Mode
// ammo-gated lock-acquisition brackets, team markers, etc.) implement `IPeerOverlayEffect`.
class IPeerOverlayEffect {
 public:
  virtual ~IPeerOverlayEffect() = default;

  [[nodiscard]] virtual std::string_view effect_id() const noexcept = 0;

  virtual void emit_quads(
      const PeerOverlayFrameContext& ctx,
      std::span<const ResolvedPeerTargetView> peers,
      std::vector<DepthSortedPeerQuad>& out_quads) = 0;
};

// Built-in Effect 1: Disappearing 1-2 s 3D volumetric cross-billboard ribbon trail anchored to the
// peer drone's CV-calibrated Center of Mass via C^1 Hermite elastic head-blending.
// Toggled via `PeerGraphicsConfig::trail_enabled` and `PeerGameplayTargetDirective::allow_trail`.
class RibbonTrailOverlayEffect final : public IPeerOverlayEffect {
 public:
  [[nodiscard]] std::string_view effect_id() const noexcept override { return "ribbon_trail"; }

  void emit_quads(
      const PeerOverlayFrameContext& ctx,
      std::span<const ResolvedPeerTargetView> peers,
      std::vector<DepthSortedPeerQuad>& out_quads) override;
};

// Built-in Effect 2: Distant 3D world-locked diamond target indicator fading in beyond
// `reticle_fade_in_start_m`. Toggled via `PeerGraphicsConfig::distant_reticle_enabled` and
// `PeerGameplayTargetDirective::allow_reticle`.
class DistantDiamondReticleEffect final : public IPeerOverlayEffect {
 public:
  [[nodiscard]] std::string_view effect_id() const noexcept override {
    return "distant_diamond_reticle";
  }

  void emit_quads(
      const PeerOverlayFrameContext& ctx,
      std::span<const ResolvedPeerTargetView> peers,
      std::vector<DepthSortedPeerQuad>& out_quads) override;
};

// Built-in Effect 3: Battle-Mode-ready 3D camera-facing "Acquiring Lock" corner-bracket reticle.
// Inert (0 quads) during standard racing (`lock_state == kNone`). When activated by higher-level
// gameplay directives:
//   - Gates on `EgoGameplayOverlayState::can_activate_lock_ability()` (`ammo_remaining != 0`,
//     `cooldown_remaining_s <= 0`, `resource_energy_01 > 0`) and `directive->targetable`.
//   - Suppresses active seeker brackets when `peer.occluded_by_static_mesh` (unless `kOccludedHold`).
//   - Animates 4 rotating, inward-converging 3D L-brackets around `peer.fused_com_enu_m` as
//     `lock_progress_01` advances from 0.0 -> 1.0, snapping tight & pulsing crimson on `kLocked`.
class LockAcquisitionOverlayEffect final : public IPeerOverlayEffect {
 public:
  [[nodiscard]] std::string_view effect_id() const noexcept override {
    return "battle_lock_acquisition";
  }

  void emit_quads(
      const PeerOverlayFrameContext& ctx,
      std::span<const ResolvedPeerTargetView> peers,
      std::vector<DepthSortedPeerQuad>& out_quads) override;
};

// Stateless utility & convenience wrapper around the built-in racing trail + diamond effects.
class PeerTrailGeometryBuilder {
 public:
  [[nodiscard]] static Eigen::Vector3f parse_hex_color_rgb(
      const std::string& hex,
      const Eigen::Vector3f& fallback = Eigen::Vector3f(0.95f, 0.15f, 0.85f)) noexcept;

  [[nodiscard]] static std::optional<Eigen::Vector3d> evaluate_fused_peer_com_enu(
      const IPoseProvider& peer_pose_buffer,
      std::uint64_t t_exp_mid_us,
      const Eigen::Vector3d& bias_enu_m) noexcept;

  struct PeerRenderSource {
    const IPoseProvider* pose_buffer = nullptr;
    Eigen::Vector3d bias_enu_m = Eigen::Vector3d::Zero();
    Eigen::Vector3f accent_rgb{0.95f, 0.15f, 0.85f};
  };

  static void build_multi_peer_translucent_triangles(
      std::span<const PeerRenderSource> peers,
      const Sophus::SE3d& T_world_ego_cam,
      std::uint64_t t_exp_mid_us,
      const PeerGraphicsConfig& cfg,
      std::vector<ColoredVertexEnu>& out_translucent_tris);
};

}  // namespace ar_fpv
