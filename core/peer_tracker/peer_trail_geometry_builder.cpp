#include "peer_trail_geometry_builder.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <numbers>

namespace ar_fpv {
namespace {

float smoothstep_f(float edge0, float edge1, float x) noexcept {
  if (edge1 <= edge0 + 1e-5f) return (x >= edge1) ? 1.0f : 0.0f;
  const float t = std::clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
  return t * t * (3.0f - 2.0f * t);
}

double elastic_head_weight(double age_s, double blend_window_s) noexcept {
  if (age_s <= 0.0) return 1.0;
  // Hold 35% global datum bias along the body, while C^1-blending the remaining 65% transient
  // CoM correction across [0, blend_window_s] with zero derivative at both endpoints!
  if (blend_window_s <= 1e-4 || age_s >= blend_window_s) return 0.35;
  const double u = 1.0 - (age_s / blend_window_s);
  const double h = u * u * (3.0 - 2.0 * u);
  return 0.35 + 0.65 * h;
}

void compute_billboard_axes(
    const Eigen::Vector3d& v_head,
    double r_head,
    Eigen::Vector3f& out_right,
    Eigen::Vector3f& out_up) noexcept {
  const Eigen::Vector3d fwd = v_head / std::max(r_head, 1e-6);
  const Eigen::Vector3d world_up =
      (std::fabs(fwd.z()) < 0.92) ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitX();
  out_right = fwd.cross(world_up).normalized().cast<float>();
  out_up = out_right.cross(fwd.cast<float>()).normalized();
}

void push_camera_segment_2d(
    std::vector<DepthSortedPeerQuad>& dst,
    double dist_m,
    const Eigen::Vector3f& center,
    const Eigen::Vector3f& right,
    const Eigen::Vector3f& up,
    const Eigen::Vector2f& p0_xy,
    const Eigen::Vector2f& p1_xy,
    float half_thickness_m,
    const Eigen::Vector4f& rgba) {
  const Eigen::Vector2f dir = p1_xy - p0_xy;
  const float len = dir.norm();
  if (len <= 1e-5f) return;
  const Eigen::Vector2f n(-dir.y() / len, dir.x() / len);
  const Eigen::Vector2f a0_2 = p0_xy - half_thickness_m * n;
  const Eigen::Vector2f a1_2 = p0_xy + half_thickness_m * n;
  const Eigen::Vector2f b1_2 = p1_xy + half_thickness_m * n;
  const Eigen::Vector2f b0_2 = p1_xy - half_thickness_m * n;
  auto to3 = [&](const Eigen::Vector2f& uv) -> Eigen::Vector3f {
    return center + uv.x() * right + uv.y() * up;
  };
  dst.push_back(
      DepthSortedPeerQuad::make(dist_m, to3(a0_2), to3(a1_2), to3(b1_2), to3(b0_2), rgba, rgba));
}

}  // namespace

DepthSortedPeerQuad DepthSortedPeerQuad::make(
    double dist_m,
    const Eigen::Vector3f& a0,
    const Eigen::Vector3f& a1,
    const Eigen::Vector3f& b1,
    const Eigen::Vector3f& b0,
    const Eigen::Vector4f& col_a,
    const Eigen::Vector4f& col_b) noexcept {
  DepthSortedPeerQuad q{};
  q.dist_cam_m = dist_m;
  q.v[0] = {a0, col_a};
  q.v[1] = {a1, col_a};
  q.v[2] = {b1, col_b};
  q.v[3] = {a0, col_a};
  q.v[4] = {b1, col_b};
  q.v[5] = {b0, col_b};
  return q;
}

void finalize_depth_sorted_peer_quads(
    std::vector<DepthSortedPeerQuad>& quads,
    std::vector<ColoredVertexEnu>& out_translucent_tris) {
  if (quads.empty()) return;
  std::sort(quads.begin(), quads.end(), [](const DepthSortedPeerQuad& a, const DepthSortedPeerQuad& b) {
    return a.dist_cam_m > b.dist_cam_m;
  });
  out_translucent_tris.reserve(out_translucent_tris.size() + quads.size() * 6u);
  for (const auto& q : quads) {
    for (int i = 0; i < 6; ++i) {
      out_translucent_tris.push_back(q.v[i]);
    }
  }
}

void RibbonTrailOverlayEffect::emit_quads(
    const PeerOverlayFrameContext& ctx,
    std::span<const ResolvedPeerTargetView> peers,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  if (ctx.config == nullptr || !ctx.config->enabled || !ctx.config->trail_enabled) {
    return;
  }
  if (ctx.gameplay != nullptr && !ctx.gameplay->effects_enabled) {
    return;
  }

  const auto& cfg = *ctx.config;
  const Eigen::Vector3d p_cam_enu = ctx.T_world_ego_cam.translation();
  const double dur_s = std::clamp(cfg.trail_duration_s, 0.15, 5.0);
  const double knot_hz = std::clamp(cfg.trail_knot_hz, 10.0, 90.0);
  const int num_segs = std::clamp(static_cast<int>(std::ceil(dur_s * knot_hz)), 6, 180);
  const double dt_s = dur_s / static_cast<double>(num_segs);
  const std::uint64_t dt_us =
      static_cast<std::uint64_t>(std::max<long long>(1000LL, std::llround(dt_s * 1e6)));

  struct KnotSample {
    Eigen::Vector3d pos_enu;
    float life_s01 = 0.0f;
  };
  std::vector<KnotSample> knots;
  knots.reserve(static_cast<std::size_t>(num_segs) + 1u);

  for (const auto& peer : peers) {
    if (peer.pose_buffer == nullptr) continue;
    if (peer.directive != nullptr && !peer.directive->allow_trail) continue;

    knots.clear();
    for (int k = num_segs; k >= 0; --k) {
      const std::uint64_t age_us = static_cast<std::uint64_t>(k) * dt_us;
      if (age_us > ctx.t_exp_mid_us) continue;
      const std::uint64_t t_q = ctx.t_exp_mid_us - age_us;
      const PoseQueryResult qr = peer.pose_buffer->query_pose_at(t_q);
      if (qr.mode == PoseLookupMode::kUnavailable) continue;

      const double age_s = static_cast<double>(age_us) * 1e-6;
      const double w_bias = elastic_head_weight(age_s, cfg.head_elastic_blend_s);
      KnotSample ks{};
      ks.pos_enu = qr.state.T_world_body.translation() + w_bias * peer.bias_enu_m;
      ks.life_s01 = static_cast<float>(std::clamp(1.0 - (age_s / dur_s), 0.0, 1.0));
      knots.push_back(ks);
    }

    if (knots.size() < 2u) continue;

    for (std::size_t i = 0; i + 1u < knots.size(); ++i) {
      const auto& k0 = knots[i];
      const auto& k1 = knots[i + 1u];
      const Eigen::Vector3d seg = k1.pos_enu - k0.pos_enu;
      const double seg_len = seg.norm();
      if (seg_len < 1e-4) continue;
      const Eigen::Vector3d tang = seg / seg_len;

      const Eigen::Vector3d mid = 0.5 * (k0.pos_enu + k1.pos_enu);
      const Eigen::Vector3d v_ray = mid - p_cam_enu;
      const double dist_m = v_ray.norm();
      if (dist_m < 0.18) continue;

      Eigen::Vector3d side1 = tang.cross(v_ray);
      if (side1.squaredNorm() < 1e-8) {
        const Eigen::Vector3d fallback_up =
            (std::fabs(tang.z()) < 0.9) ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitY();
        side1 = tang.cross(fallback_up);
      }
      side1.normalize();
      const Eigen::Vector3d side2 = tang.cross(side1).normalized();

      const float hw0 = 0.5f * (cfg.trail_tail_width_m +
                                (cfg.trail_head_width_m - cfg.trail_tail_width_m) * std::sqrt(k0.life_s01));
      const float hw1 = 0.5f * (cfg.trail_tail_width_m +
                                (cfg.trail_head_width_m - cfg.trail_tail_width_m) * std::sqrt(k1.life_s01));
      const float a0 = cfg.trail_max_alpha * (k0.life_s01 * k0.life_s01);
      const float a1 = cfg.trail_max_alpha * (k1.life_s01 * k1.life_s01);
      if (a0 < 0.005f && a1 < 0.005f) continue;

      const Eigen::Vector3f p0 = k0.pos_enu.cast<float>();
      const Eigen::Vector3f p1 = k1.pos_enu.cast<float>();
      const Eigen::Vector3f n1 = side1.cast<float>();
      const Eigen::Vector3f n2 = side2.cast<float>();

      const Eigen::Vector3f rgb0 = peer.accent_rgb;
      const Eigen::Vector3f rgb1 =
          (0.82f * peer.accent_rgb + 0.18f * Eigen::Vector3f::Ones()).cwiseMin(1.0f);

      out_quads.push_back(DepthSortedPeerQuad::make(
          dist_m,
          p0 - hw0 * n1,
          p0 + hw0 * n1,
          p1 + hw1 * n1,
          p1 - hw1 * n1,
          Eigen::Vector4f(rgb0.x(), rgb0.y(), rgb0.z(), a0),
          Eigen::Vector4f(rgb1.x(), rgb1.y(), rgb1.z(), a1)));

      out_quads.push_back(DepthSortedPeerQuad::make(
          dist_m + 1e-3,
          p0 - (0.65f * hw0) * n2,
          p0 + (0.65f * hw0) * n2,
          p1 + (0.65f * hw1) * n2,
          p1 - (0.65f * hw1) * n2,
          Eigen::Vector4f(rgb0.x(), rgb0.y(), rgb0.z(), 0.42f * a0),
          Eigen::Vector4f(rgb1.x(), rgb1.y(), rgb1.z(), 0.42f * a1)));
    }
  }
}

void DistantDiamondReticleEffect::emit_quads(
    const PeerOverlayFrameContext& ctx,
    std::span<const ResolvedPeerTargetView> peers,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  if (ctx.config == nullptr || !ctx.config->enabled || !ctx.config->distant_reticle_enabled) {
    return;
  }
  if (ctx.gameplay != nullptr && !ctx.gameplay->effects_enabled) {
    return;
  }

  const auto& cfg = *ctx.config;
  const Eigen::Vector3d p_cam_enu = ctx.T_world_ego_cam.translation();

  for (const auto& peer : peers) {
    if (!peer.pose_available) continue;
    if (peer.directive != nullptr && !peer.directive->allow_reticle) continue;

    const Eigen::Vector3d v_head = peer.fused_com_enu_m - p_cam_enu;
    const double r_head = v_head.norm();
    const float ret_alpha =
        0.90f * smoothstep_f(cfg.reticle_fade_in_start_m, cfg.reticle_fade_in_full_m, static_cast<float>(r_head));
    if (ret_alpha <= 0.015f || r_head <= 0.5) continue;

    Eigen::Vector3f right, up;
    compute_billboard_axes(v_head, r_head, right, up);
    const Eigen::Vector3f c = peer.fused_com_enu_m.cast<float>();

    const float rad = static_cast<float>(r_head) * cfg.reticle_angular_radius_rad;
    const float inner = 0.72f * rad;
    const Eigen::Vector3f outer_pts[4] = {c + rad * up, c + rad * right, c - rad * up, c - rad * right};
    const Eigen::Vector3f inner_pts[4] = {
        c + inner * up, c + inner * right, c - inner * up, c - inner * right};
    const Eigen::Vector4f col(
        peer.accent_rgb.x(), peer.accent_rgb.y(), peer.accent_rgb.z(), ret_alpha);

    for (int s = 0; s < 4; ++s) {
      const int nxt = (s + 1) % 4;
      out_quads.push_back(DepthSortedPeerQuad::make(
          r_head - 1e-3,
          inner_pts[s],
          outer_pts[s],
          outer_pts[nxt],
          inner_pts[nxt],
          col,
          col));
    }
  }
}

void LockAcquisitionOverlayEffect::emit_quads(
    const PeerOverlayFrameContext& ctx,
    std::span<const ResolvedPeerTargetView> peers,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  if (ctx.config == nullptr || !ctx.config->enabled) return;
  if (ctx.gameplay != nullptr && !ctx.gameplay->effects_enabled) return;

  const bool resource_ready =
      (ctx.gameplay == nullptr) ? true : ctx.gameplay->can_activate_lock_ability();
  const Eigen::Vector3d p_cam_enu = ctx.T_world_ego_cam.translation();
  const double t_sec = static_cast<double>(ctx.t_exp_mid_us) * 1e-6;

  for (const auto& peer : peers) {
    if (!peer.pose_available || peer.directive == nullptr) continue;
    const auto& dir = *peer.directive;
    if (!dir.targetable || dir.lock_state == PeerLockVisualState::kNone) continue;

    // Higher-level ammo / cooldown / resource gating:
    // If out of ammo or on cooldown, active acquisition/lock states cannot engage.
    PeerLockVisualState eff_state = dir.lock_state;
    if (!resource_ready) {
      if (eff_state == PeerLockVisualState::kAcquiring ||
          eff_state == PeerLockVisualState::kLocked ||
          eff_state == PeerLockVisualState::kCandidate) {
        // Only show a muted depleted indicator if the pilot is actively pulling the trigger;
        // otherwise suppress seeker UI completely when ammo == 0!
        if (ctx.gameplay != nullptr && ctx.gameplay->ability_trigger_active &&
            eff_state != PeerLockVisualState::kCandidate) {
          eff_state = PeerLockVisualState::kDepletedOrCooldown;
        } else {
          continue;
        }
      }
    }

    // Physical .glb obstacle line-of-sight gate: hiding behind a tree suppresses active lock UI
    // unless the game rule engine explicitly commands a brief `kOccludedHold` grace state.
    if (peer.occluded_by_static_mesh && eff_state != PeerLockVisualState::kOccludedHold) {
      continue;
    }

    const Eigen::Vector3d v_head = peer.fused_com_enu_m - p_cam_enu;
    const double r_head = v_head.norm();
    if (r_head <= 0.45) continue;

    Eigen::Vector3f right, up;
    compute_billboard_axes(v_head, r_head, right, up);
    const Eigen::Vector3f center = peer.fused_com_enu_m.cast<float>();

    const float prog = std::clamp(dir.lock_progress_01, 0.0f, 1.0f);
    // Base angular scale keeps brackets crisp across 2 m..30 m while enclosing physical quad span
    const float min_world_r = static_cast<float>(ctx.config->quad_half_span_m) * 1.15f;
    const float base_r = std::max(min_world_r, static_cast<float>(r_head) * 0.026f);

    float box_r = base_r;
    float rot_rad = 0.0f;
    Eigen::Vector4f col(1.0f, 0.72f, 0.12f, 0.85f);

    switch (eff_state) {
      case PeerLockVisualState::kCandidate:
        box_r = base_r * 1.45f;
        col = Eigen::Vector4f(peer.accent_rgb.x(), peer.accent_rgb.y(), peer.accent_rgb.z(), 0.42f);
        break;
      case PeerLockVisualState::kAcquiring:
        // Brackets rotate and converge from 1.55x -> 1.00x radius as lock_progress_01 -> 1.0
        box_r = base_r * (1.55f - 0.55f * prog);
        rot_rad = (1.0f - prog) * static_cast<float>(0.78539816339);  // 45 deg -> 0 deg snap!
        col = Eigen::Vector4f(1.0f, 0.78f - 0.45f * prog, 0.10f, 0.65f + 0.28f * prog);
        break;
      case PeerLockVisualState::kLocked: {
        const float pulse = 0.5f + 0.5f * static_cast<float>(std::sin(t_sec * 18.0));
        box_r = base_r * (0.96f + 0.04f * pulse);
        rot_rad = 0.0f;
        col = Eigen::Vector4f(1.0f, 0.14f + 0.10f * pulse, 0.18f, 0.96f);
        break;
      }
      case PeerLockVisualState::kOccludedHold:
        box_r = base_r * (1.55f - 0.55f * prog);
        col = Eigen::Vector4f(1.0f, 0.55f, 0.15f, 0.35f);
        break;
      case PeerLockVisualState::kDepletedOrCooldown:
        box_r = base_r * 1.35f;
        col = Eigen::Vector4f(0.55f, 0.55f, 0.58f, 0.30f);
        break;
      case PeerLockVisualState::kNone:
        continue;
    }

    const float c_rot = std::cos(rot_rad);
    const float s_rot = std::sin(rot_rad);
    auto rot2 = [&](float x, float y) -> Eigen::Vector2f {
      return Eigen::Vector2f(c_rot * x - s_rot * y, s_rot * x + c_rot * y);
    };

    const float arm_len = 0.46f * box_r;
    const float half_thick = std::max(0.008f, 0.055f * base_r);
    const double d_sort = r_head - 2e-3;

    // Emit 4 L-shaped corner brackets (8 segments = 8 depth-sorted quads)
    static constexpr float kCorners[4][2] = {{+1.0f, +1.0f}, {-1.0f, +1.0f}, {-1.0f, -1.0f}, {+1.0f, -1.0f}};
    for (const auto& cs : kCorners) {
      const float cx = cs[0] * box_r;
      const float cy = cs[1] * box_r;
      const Eigen::Vector2f corner = rot2(cx, cy);
      const Eigen::Vector2f end_h = rot2(cx - cs[0] * arm_len, cy);
      const Eigen::Vector2f end_v = rot2(cx, cy - cs[1] * arm_len);
      push_camera_segment_2d(out_quads, d_sort, center, right, up, corner, end_h, half_thick, col);
      push_camera_segment_2d(out_quads, d_sort, center, right, up, corner, end_v, half_thick, col);
    }

    // Inner locked center diamond pip on full lock confirmation
    if (eff_state == PeerLockVisualState::kLocked) {
      const float pip_r = 0.24f * base_r;
      const Eigen::Vector2f d0(0.0f, +pip_r), d1(+pip_r, 0.0f), d2(0.0f, -pip_r), d3(-pip_r, 0.0f);
      push_camera_segment_2d(out_quads, d_sort - 1e-4, center, right, up, d0, d1, half_thick * 0.8f, col);
      push_camera_segment_2d(out_quads, d_sort - 1e-4, center, right, up, d1, d2, half_thick * 0.8f, col);
      push_camera_segment_2d(out_quads, d_sort - 1e-4, center, right, up, d2, d3, half_thick * 0.8f, col);
      push_camera_segment_2d(out_quads, d_sort - 1e-4, center, right, up, d3, d0, half_thick * 0.8f, col);
    }
  }
}

Eigen::Vector3f PeerTrailGeometryBuilder::parse_hex_color_rgb(
    const std::string& hex,
    const Eigen::Vector3f& fallback) noexcept {
  std::string s = hex;
  if (!s.empty() && s.front() == '#') s.erase(s.begin());
  if (s.size() != 6u) return fallback;
  char* endp = nullptr;
  const unsigned long val = std::strtoul(s.c_str(), &endp, 16);
  if (endp == nullptr || *endp != '\0') return fallback;
  const float r = static_cast<float>((val >> 16) & 0xFFu) / 255.0f;
  const float g = static_cast<float>((val >> 8) & 0xFFu) / 255.0f;
  const float b = static_cast<float>(val & 0xFFu) / 255.0f;
  return Eigen::Vector3f(r, g, b);
}

std::optional<Eigen::Vector3d> PeerTrailGeometryBuilder::evaluate_fused_peer_com_enu(
    const IPoseProvider& peer_pose_buffer,
    std::uint64_t t_exp_mid_us,
    const Eigen::Vector3d& bias_enu_m) noexcept {
  const PoseQueryResult qr = peer_pose_buffer.query_pose_at(t_exp_mid_us);
  if (qr.mode == PoseLookupMode::kUnavailable) {
    return std::nullopt;
  }
  return qr.state.T_world_body.translation() + bias_enu_m;
}

void PeerTrailGeometryBuilder::build_multi_peer_translucent_triangles(
    std::span<const PeerRenderSource> peers,
    const Sophus::SE3d& T_world_ego_cam,
    std::uint64_t t_exp_mid_us,
    const PeerGraphicsConfig& cfg,
    std::vector<ColoredVertexEnu>& out_translucent_tris) {
  if (!cfg.enabled || peers.empty()) {
    return;
  }

  std::vector<ResolvedPeerTargetView> views;
  views.reserve(peers.size());
  const Eigen::Vector3d p_cam = T_world_ego_cam.translation();
  const Eigen::Vector3d cam_fwd = T_world_ego_cam.so3() * Eigen::Vector3d::UnitZ();

  for (const auto& src : peers) {
    if (src.pose_buffer == nullptr) continue;
    ResolvedPeerTargetView v{};
    v.pose_buffer = src.pose_buffer;
    v.bias_enu_m = src.bias_enu_m;
    v.accent_rgb = src.accent_rgb;
    const PoseQueryResult qr = src.pose_buffer->query_pose_at(t_exp_mid_us);
    if (qr.mode != PoseLookupMode::kUnavailable) {
      v.pose_available = true;
      v.raw_rtk_pos_enu_m = qr.state.T_world_body.translation();
      v.fused_com_enu_m = v.raw_rtk_pos_enu_m + src.bias_enu_m;
      v.velocity_enu_mps = qr.state.v_world_enu;
      const Eigen::Vector3d los = v.fused_com_enu_m - p_cam;
      v.range_m = los.norm();
      if (v.range_m > 1e-6) {
        const double c = std::clamp(cam_fwd.dot(los / v.range_m), -1.0, 1.0);
        v.boresight_angle_rad = std::acos(c);
      }
    }
    views.push_back(std::move(v));
  }

  PeerOverlayFrameContext fctx{};
  fctx.T_world_ego_cam = T_world_ego_cam;
  fctx.t_exp_mid_us = t_exp_mid_us;
  fctx.config = &cfg;

  std::vector<DepthSortedPeerQuad> quads;
  RibbonTrailOverlayEffect trail_fx;
  DistantDiamondReticleEffect diamond_fx;
  trail_fx.emit_quads(fctx, views, quads);
  diamond_fx.emit_quads(fctx, views, quads);
  finalize_depth_sorted_peer_quads(quads, out_translucent_tris);
}

}  // namespace ar_fpv
