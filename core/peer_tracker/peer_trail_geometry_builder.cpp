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
  const double knot_hz = std::clamp(cfg.trail_knot_hz, 12.0, 120.0);
  const int num_anchors = std::clamp(static_cast<int>(std::ceil(dur_s * knot_hz)), 8, 200);
  const double dt_s = dur_s / static_cast<double>(num_anchors);
  const std::uint64_t dt_us =
      static_cast<std::uint64_t>(std::max<long long>(1000LL, std::llround(dt_s * 1e6)));
  // Subdivide coarse knot intervals via C^1 Catmull-Rom so curved paths always render as a
  // continuous spline (~90-120 Hz effective ring density) rather than faceted chords.
  const int subdiv = (knot_hz < 45.0) ? 3 : ((knot_hz < 75.0) ? 2 : 1);

  struct AnchorKnot {
    Eigen::Vector3d pos_enu;
    float age_norm = 0.0f;  // 0.0 at live drone CoM exhaust, 1.0 at oldest dissipating tail
  };

  // 7 transverse vertices (6 soft-feathered strips across [-hw, +hw]) per spline cross-section ring
  static constexpr int kRingVerts = 7;
  static constexpr float kTransverseS[kRingVerts] = {
      -1.00f, -0.64f, -0.28f, 0.00f, +0.28f, +0.64f, +1.00f};
  // Smooth quartic vapor bell profile g(s) = (1 - s^2)^2: dense core at s=0, C^1 zero-alpha feather at s=+-1
  static constexpr float kTransverseAlphaProfile[kRingVerts] = {
      0.0000f, 0.3486f, 0.8493f, 1.0000f, 0.8493f, 0.3486f, 0.0000f};

  struct SplineRing {
    Eigen::Vector3d center_enu;
    double dist_cam_m = 0.0;
    float center_alpha = 0.0f;
    Eigen::Vector3f pts[kRingVerts];
    Eigen::Vector4f cols[kRingVerts];
  };

  std::vector<AnchorKnot> anchors;
  anchors.reserve(static_cast<std::size_t>(num_anchors) + 1u);
  std::vector<AnchorKnot> fine_knots;
  fine_knots.reserve(static_cast<std::size_t>(num_anchors * subdiv) + 1u);
  std::vector<SplineRing> rings;
  rings.reserve(static_cast<std::size_t>(num_anchors * subdiv) + 1u);

  for (const auto& peer : peers) {
    if (peer.pose_buffer == nullptr) continue;
    if (peer.directive != nullptr && !peer.directive->allow_trail) continue;

    // 1. Sample time-aligned anchor knots from oldest tail -> live CoM head (t_exp_mid_us)
    anchors.clear();
    for (int k = num_anchors; k >= 0; --k) {
      const std::uint64_t age_us = static_cast<std::uint64_t>(k) * dt_us;
      if (age_us > ctx.t_exp_mid_us) continue;
      const std::uint64_t t_q = ctx.t_exp_mid_us - age_us;
      const PoseQueryResult qr = peer.pose_buffer->query_pose_at(t_q);
      if (qr.mode == PoseLookupMode::kUnavailable) continue;

      const double age_s = static_cast<double>(age_us) * 1e-6;
      const double w_bias = elastic_head_weight(age_s, cfg.head_elastic_blend_s);
      AnchorKnot ak{};
      ak.pos_enu = qr.state.T_world_body.translation() + w_bias * peer.bias_enu_m;
      ak.age_norm = static_cast<float>(std::clamp(age_s / dur_s, 0.0, 1.0));
      if (!anchors.empty() && (ak.pos_enu - anchors.back().pos_enu).squaredNorm() < 1e-8) {
        continue;
      }
      anchors.push_back(ak);
    }

    if (anchors.size() < 2u) continue;

    // 2. Evaluate continuous C^1 Catmull-Rom spline rings along the trajectory
    fine_knots.clear();
    const int na = static_cast<int>(anchors.size());
    if (subdiv <= 1 || na < 3) {
      fine_knots = anchors;
    } else {
      for (int i = 0; i < na - 1; ++i) {
        const Eigen::Vector3d& p0 = anchors[static_cast<std::size_t>(std::max(0, i - 1))].pos_enu;
        const Eigen::Vector3d& p1 = anchors[static_cast<std::size_t>(i)].pos_enu;
        const Eigen::Vector3d& p2 = anchors[static_cast<std::size_t>(i + 1)].pos_enu;
        const Eigen::Vector3d& p3 = anchors[static_cast<std::size_t>(std::min(na - 1, i + 2))].pos_enu;
        const float u1 = anchors[static_cast<std::size_t>(i)].age_norm;
        const float u2 = anchors[static_cast<std::size_t>(i + 1)].age_norm;
        for (int s = 0; s < subdiv; ++s) {
          const double t = static_cast<double>(s) / static_cast<double>(subdiv);
          const double t2 = t * t;
          const double t3 = t2 * t;
          AnchorKnot fk{};
          fk.pos_enu = 0.5 * ((2.0 * p1) +
                              (-p0 + p2) * t +
                              (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                              (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
          fk.age_norm = static_cast<float>((1.0 - t) * u1 + t * u2);
          fine_knots.push_back(fk);
        }
      }
      fine_knots.push_back(anchors.back());
    }

    const std::size_t nk = fine_knots.size();
    if (nk < 2u) continue;

    // 3. Build shared mitered camera-facing cross-sections with airplane contrail expansion & dissipation:
    //    - Tight, dense vortex core at the drone exhaust (u = 0: width = trail_head_width_m, alpha = trail_max_alpha)
    //    - Turbulent wake expansion w(u) = w_head + (w_tail - w_head) * u^0.58 toward max dissipated width
    //    - Smooth C^1 optical density dissipation alpha(u) = trail_max_alpha * (1 - u)^1.70 -> 0
    rings.clear();
    Eigen::Vector3d prev_side = Eigen::Vector3d::Zero();
    bool has_prev_side = false;

    const Eigen::Vector3f base_rgb = peer.accent_rgb;
    const Eigen::Vector3f hot_core_rgb =
        (1.08f * peer.accent_rgb + Eigen::Vector3f(0.06f, 0.025f, 0.06f)).cwiseMin(1.0f);

    for (std::size_t k = 0; k < nk; ++k) {
      const Eigen::Vector3d& pk = fine_knots[k].pos_enu;
      const Eigen::Vector3d v_ray = pk - p_cam_enu;
      const double dist_m = v_ray.norm();
      if (dist_m < 0.15) continue;

      const std::size_t k_prev = (k > 0u) ? (k - 1u) : 0u;
      const std::size_t k_next = (k + 1u < nk) ? (k + 1u) : (nk - 1u);
      Eigen::Vector3d tang = fine_knots[k_next].pos_enu - fine_knots[k_prev].pos_enu;
      const double tnorm = tang.norm();
      if (tnorm < 1e-6) continue;
      tang /= tnorm;

      Eigen::Vector3d side = tang.cross(v_ray);
      const double snorm = side.norm();
      const double sin_view = snorm / std::max(dist_m, 1e-4);
      if (snorm > 1e-5 && sin_view >= 0.16) {
        side /= snorm;
        if (has_prev_side && side.dot(prev_side) < 0.0) {
          side = -side;
        }
        // Smooth miter blend with previous transverse axis prevents sharp kinks in high-G turns
        if (has_prev_side) {
          Eigen::Vector3d blended = 0.35 * prev_side + 0.65 * side;
          if (blended.squaredNorm() > 1e-6) {
            side = blended.normalized();
          }
        }
      } else if (has_prev_side) {
        // Near-collinear view down the wake axis: parallel-transport prev_side orthogonal to tang
        // so tiny lateral camera jitter never whips a wide tail ring 180 deg across the sky.
        Eigen::Vector3d ortho = prev_side - prev_side.dot(tang) * tang;
        if (ortho.squaredNorm() > 1e-6) {
          side = ortho.normalized();
        } else {
          side = prev_side;
        }
      } else {
        const Eigen::Vector3d fallback_up =
            (std::fabs(tang.z()) < 0.9) ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitY();
        side = tang.cross(fallback_up).normalized();
      }
      prev_side = side;
      has_prev_side = true;

      const float u = std::clamp(fine_knots[k].age_norm, 0.0f, 1.0f);
      const float wake_expand = std::pow(u, 0.52f);
      const float full_width_m =
          std::max(0.008f, cfg.trail_head_width_m + (cfg.trail_tail_width_m - cfg.trail_head_width_m) * wake_expand);
      // Cap projected angular subtense & part vapor smoothly when ego flies through historical wake
      const float max_proj_hw = static_cast<float>(dist_m) * 0.22f;
      const float hw = std::min(0.5f * full_width_m, std::max(0.02f, max_proj_hw));
      const float near_cam_fade = smoothstep_f(0.45f, 1.90f, static_cast<float>(dist_m));
      const float density = std::pow(std::max(0.0f, 1.0f - u), 1.70f);
      const float a_center = cfg.trail_max_alpha * density * near_cam_fade;

      SplineRing ring{};
      ring.center_enu = pk;
      ring.dist_cam_m = dist_m;
      ring.center_alpha = a_center;

      const Eigen::Vector3f p_f = pk.cast<float>();
      const Eigen::Vector3f n_f = side.cast<float>();
      const float nozzle_heat = std::pow(std::max(0.0f, 1.0f - u), 2.5f);

      for (int j = 0; j < kRingVerts; ++j) {
        ring.pts[j] = p_f + (kTransverseS[j] * hw) * n_f;
        const float w_core = kTransverseAlphaProfile[j] * nozzle_heat;
        const Eigen::Vector3f rgb = (1.0f - w_core) * base_rgb + w_core * hot_core_rgb;
        const float a_v = a_center * kTransverseAlphaProfile[j];
        ring.cols[j] = Eigen::Vector4f(rgb.x(), rgb.y(), rgb.z(), a_v);
      }
      rings.push_back(ring);
    }

    // 4. Stitch shared vertices between consecutive spline rings (zero gaps, zero double-blend overlaps!)
    for (std::size_t r = 0; r + 1u < rings.size(); ++r) {
      const auto& r0 = rings[r];
      const auto& r1 = rings[r + 1u];
      if (r0.center_alpha < 0.003f && r1.center_alpha < 0.003f) continue;
      if ((r1.center_enu - r0.center_enu).squaredNorm() > 4.0) continue;
      const double seg_dist = 0.5 * (r0.dist_cam_m + r1.dist_cam_m);

      for (int j = 0; j + 1 < kRingVerts; ++j) {
        const Eigen::Vector4f& c00 = r0.cols[j];
        const Eigen::Vector4f& c01 = r0.cols[j + 1];
        const Eigen::Vector4f& c11 = r1.cols[j + 1];
        const Eigen::Vector4f& c10 = r1.cols[j];
        if (c00.w() < 0.002f && c01.w() < 0.002f && c11.w() < 0.002f && c10.w() < 0.002f) {
          continue;
        }
        DepthSortedPeerQuad q{};
        q.dist_cam_m = seg_dist;
        q.v[0] = {r0.pts[j], c00};
        q.v[1] = {r0.pts[j + 1], c01};
        q.v[2] = {r1.pts[j + 1], c11};
        q.v[3] = {r0.pts[j], c00};
        q.v[4] = {r1.pts[j + 1], c11};
        q.v[5] = {r1.pts[j], c10};
        out_quads.push_back(q);
      }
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
