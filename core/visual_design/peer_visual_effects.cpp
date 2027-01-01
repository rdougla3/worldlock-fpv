#include "ar_fpv/visual_design/peer_visual_effects.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>

#include "kannala_brandt.hpp"

namespace ar_fpv::visual_design {
namespace {

double elastic_bias_weight(double age_s, double window_s) noexcept {
  if (age_s <= 0.0) return 1.0;
  if (window_s <= 1e-4 || age_s >= window_s) return 0.35;
  const double u = 1.0 - (age_s / window_s);
  const double h = u * u * (3.0 - 2.0 * u);
  return 0.35 + 0.65 * h;
}

DualPolarityMaterial resolve_peer_material(
    const ResolvedPeerTargetView& peer,
    const PeerVisualMetadata* meta,
    AmbientExposureProfile profile) noexcept {
  if (meta != nullptr) {
    if (meta->relation == PeerRelation::kFriendly) {
      return lookup_semantic_material(SemanticTokenId::kPeerFriendly, profile);
    }
    if (meta->relation == PeerRelation::kRaceLeader) {
      return lookup_semantic_material(SemanticTokenId::kPeerLeaderGold, profile);
    }
    if (!meta->use_custom_accent) {
      return lookup_semantic_material(SemanticTokenId::kPeerRivalMagenta, profile);
    }
  }
  return DualPolarityMaterial::from_accent_rgb(peer.accent_rgb).adapted(profile);
}

struct SampledWakeKnot {
  Eigen::Vector3d pos_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d vel_enu = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q_body = Eigen::Quaterniond::Identity();
  float age_norm = 0.0f;
  float age_s = 0.0f;
};

std::vector<SampledWakeKnot> sample_catmull_rom_peer_wake(
    const ResolvedPeerTargetView& peer,
    std::uint64_t t_exp_mid_us,
    double dur_s,
    double knot_hz,
    double elastic_window_s) {
  std::vector<SampledWakeKnot> anchors;
  if (peer.pose_buffer == nullptr) return anchors;

  const int num_anchors = std::clamp(static_cast<int>(std::ceil(dur_s * knot_hz)), 10, 180);
  const double dt_s = dur_s / static_cast<double>(num_anchors);
  const std::uint64_t dt_us =
      static_cast<std::uint64_t>(std::max<long long>(1000LL, std::llround(dt_s * 1e6)));
  anchors.reserve(static_cast<std::size_t>(num_anchors) + 1u);

  for (int k = num_anchors; k >= 0; --k) {
    const std::uint64_t age_us = static_cast<std::uint64_t>(k) * dt_us;
    if (age_us > t_exp_mid_us) continue;
    const PoseQueryResult qr = peer.pose_buffer->query_pose_at(t_exp_mid_us - age_us);
    if (qr.mode == PoseLookupMode::kUnavailable) continue;

    const double age_s = static_cast<double>(age_us) * 1e-6;
    const double wb = elastic_bias_weight(age_s, elastic_window_s);
    SampledWakeKnot sk{};
    sk.pos_enu = qr.state.T_world_body.translation() + wb * peer.bias_enu_m;
    sk.vel_enu = qr.state.v_world_enu;
    sk.q_body = qr.state.T_world_body.unit_quaternion();
    sk.age_s = static_cast<float>(age_s);
    sk.age_norm = static_cast<float>(std::clamp(age_s / dur_s, 0.0, 1.0));
    if (!anchors.empty() && (sk.pos_enu - anchors.back().pos_enu).squaredNorm() < 1e-8) {
      continue;
    }
    anchors.push_back(sk);
  }
  if (anchors.size() < 3u || knot_hz >= 55.0) {
    return anchors;
  }

  const int subdiv = (knot_hz < 45.0) ? 3 : 2;
  std::vector<SampledWakeKnot> fine;
  fine.reserve(anchors.size() * static_cast<std::size_t>(subdiv));
  const int na = static_cast<int>(anchors.size());
  for (int i = 0; i < na - 1; ++i) {
    const auto& k0 = anchors[static_cast<std::size_t>(std::max(0, i - 1))];
    const auto& k1 = anchors[static_cast<std::size_t>(i)];
    const auto& k2 = anchors[static_cast<std::size_t>(i + 1)];
    const auto& k3 = anchors[static_cast<std::size_t>(std::min(na - 1, i + 2))];
    for (int s = 0; s < subdiv; ++s) {
      const double t = static_cast<double>(s) / static_cast<double>(subdiv);
      const double t2 = t * t;
      const double t3 = t2 * t;
      SampledWakeKnot fk{};
      fk.pos_enu = 0.5 * ((2.0 * k1.pos_enu) +
                          (-k0.pos_enu + k2.pos_enu) * t +
                          (2.0 * k0.pos_enu - 5.0 * k1.pos_enu + 4.0 * k2.pos_enu - k3.pos_enu) * t2 +
                          (-k0.pos_enu + 3.0 * k1.pos_enu - 3.0 * k2.pos_enu + k3.pos_enu) * t3);
      fk.vel_enu = (1.0 - t) * k1.vel_enu + t * k2.vel_enu;
      fk.q_body = k1.q_body.slerp(t, k2.q_body);
      fk.age_norm = static_cast<float>((1.0 - t) * k1.age_norm + t * k2.age_norm);
      fk.age_s = static_cast<float>((1.0 - t) * k1.age_s + t * k2.age_s);
      fine.push_back(fk);
    }
  }
  fine.push_back(anchors.back());
  return fine;
}

void stitch_vapor_ribbon_strip(
    const Eigen::Vector3d& cam_pos_enu,
    std::span<const Eigen::Vector3d> centerline_pts,
    std::span<const float> half_widths_m,
    std::span<const float> center_alphas,
    const Eigen::Vector3f& core_rgb,
    const Eigen::Vector3f& outer_rgb,
    float core_hotness_power,
    std::span<const float> age_norms,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  static constexpr int kVerts = 7;
  static constexpr float kS[kVerts] = {-1.00f, -0.64f, -0.28f, 0.00f, +0.28f, +0.64f, +1.00f};
  static constexpr float kBell[kVerts] = {0.000f, 0.349f, 0.849f, 1.000f, 0.849f, 0.349f, 0.000f};

  struct Ring {
    Eigen::Vector3d center;
    double dist_m = 0.0;
    float alpha = 0.0f;
    Eigen::Vector3f pts[kVerts];
    Eigen::Vector4f cols[kVerts];
  };

  const std::size_t n = centerline_pts.size();
  if (n < 2u) return;

  std::vector<Ring> rings;
  rings.reserve(n);
  Eigen::Vector3d prev_side = Eigen::Vector3d::Zero();
  bool has_prev_side = false;

  for (std::size_t k = 0; k < n; ++k) {
    const Eigen::Vector3d& pk = centerline_pts[k];
    const Eigen::Vector3d v_ray = pk - cam_pos_enu;
    const double dist_m = v_ray.norm();
    if (dist_m < 0.18) continue;

    const std::size_t k0 = (k > 0u) ? (k - 1u) : 0u;
    const std::size_t k1 = (k + 1u < n) ? (k + 1u) : (n - 1u);
    Eigen::Vector3d tang = centerline_pts[k1] - centerline_pts[k0];
    const double tnorm = tang.norm();
    if (tnorm < 1e-6) continue;
    tang /= tnorm;

    Eigen::Vector3d side = tang.cross(v_ray);
    const double snorm = side.norm();
    const double sin_view = snorm / std::max(dist_m, 1e-4);
    if (snorm > 1e-5 && sin_view >= 0.16) {
      side /= snorm;
      if (has_prev_side && side.dot(prev_side) < 0.0) side = -side;
      if (has_prev_side) {
        Eigen::Vector3d b = 0.35 * prev_side + 0.65 * side;
        if (b.squaredNorm() > 1e-6) side = b.normalized();
      }
    } else if (has_prev_side) {
      Eigen::Vector3d ortho = prev_side - prev_side.dot(tang) * tang;
      side = (ortho.squaredNorm() > 1e-6) ? Eigen::Vector3d(ortho.normalized()) : prev_side;
    } else {
      const Eigen::Vector3d up_fb =
          (std::abs(tang.z()) < 0.9) ? Eigen::Vector3d(0.0, 0.0, 1.0) : Eigen::Vector3d(0.0, 1.0, 0.0);
      side = tang.cross(up_fb).normalized();
    }
    prev_side = side;
    has_prev_side = true;

    const float near_fade = curves::near_camera_safety_fade(dist_m, 0.45f, 1.90f);
    const float hw = std::min(half_widths_m[k], std::max(0.02f, static_cast<float>(dist_m) * 0.22f));
    const float a_c = center_alphas[k] * near_fade;

    Ring ring{};
    ring.center = pk;
    ring.dist_m = dist_m;
    ring.alpha = a_c;
    const float heat = std::pow(std::max(0.0f, 1.0f - age_norms[k]), core_hotness_power);
    const Eigen::Vector3f pf = pk.cast<float>();
    const Eigen::Vector3f nf = side.cast<float>();
    for (int j = 0; j < kVerts; ++j) {
      ring.pts[j] = pf + (kS[j] * hw) * nf;
      const float wc = kBell[j] * (0.30f + 0.70f * heat);
      const Eigen::Vector3f rgb = (1.0f - wc) * outer_rgb + wc * core_rgb;
      ring.cols[j] = Eigen::Vector4f(rgb.x(), rgb.y(), rgb.z(), a_c * kBell[j]);
    }
    rings.push_back(ring);
  }

  for (std::size_t r = 0; r + 1u < rings.size(); ++r) {
    const auto& r0 = rings[r];
    const auto& r1 = rings[r + 1u];
    if (r0.alpha < 0.003f && r1.alpha < 0.003f) continue;
    if ((r1.center - r0.center).squaredNorm() > 4.0) continue;
    const double seg_dist = 0.5 * (r0.dist_m + r1.dist_m);
    for (int j = 0; j + 1 < kVerts; ++j) {
      if (r0.cols[j].w() < 0.002f && r0.cols[j + 1].w() < 0.002f &&
          r1.cols[j + 1].w() < 0.002f && r1.cols[j].w() < 0.002f) {
        continue;
      }
      DepthSortedPeerQuad q{};
      q.dist_cam_m = seg_dist;
      q.v[0] = {r0.pts[j], r0.cols[j]};
      q.v[1] = {r0.pts[j + 1], r0.cols[j + 1]};
      q.v[2] = {r1.pts[j + 1], r1.cols[j + 1]};
      q.v[3] = {r0.pts[j], r0.cols[j]};
      q.v[4] = {r1.pts[j + 1], r1.cols[j + 1]};
      q.v[5] = {r1.pts[j], r1.cols[j]};
      out_quads.push_back(q);
    }
  }
}

}  // namespace

std::string_view peer_trail_variant_to_string(PeerTrailVariant v) noexcept {
  switch (v) {
    case PeerTrailVariant::kTwinWingtipVortex:
      return "twin_wingtip_vortex";
    case PeerTrailVariant::kAfterburnerPlasma:
      return "afterburner_plasma";
    case PeerTrailVariant::kTelemetryGhostTape:
      return "telemetry_ghost_tape";
    case PeerTrailVariant::kAeroContrail:
    default:
      return "aero_contrail";
  }
}

PeerTrailVariant peer_trail_variant_from_string(std::string_view s) noexcept {
  if (s == "twin_wingtip_vortex" || s == "wingtip_vortex") {
    return PeerTrailVariant::kTwinWingtipVortex;
  }
  if (s == "afterburner_plasma" || s == "plasma") {
    return PeerTrailVariant::kAfterburnerPlasma;
  }
  if (s == "telemetry_ghost_tape" || s == "telemetry_tape") {
    return PeerTrailVariant::kTelemetryGhostTape;
  }
  return PeerTrailVariant::kAeroContrail;
}

void PeerWakeTrailOverlayEffect::emit_quads(
    const PeerOverlayFrameContext& ctx,
    std::span<const ResolvedPeerTargetView> peers,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  if (ctx.config == nullptr || !ctx.config->enabled || !ctx.config->trail_enabled) return;
  if (ctx.gameplay != nullptr && !ctx.gameplay->effects_enabled) return;

  const auto& cfg = *ctx.config;
  const Eigen::Vector3d cam_pos = ctx.T_world_ego_cam.translation();
  const double dur_s = std::clamp(cfg.trail_duration_s, 0.20, 5.0);
  const double eff_knot_hz = std::min(cfg.trail_knot_hz, 65.0);

  for (const auto& peer : peers) {
    if (peer.pose_buffer == nullptr) continue;
    if (peer.directive != nullptr && !peer.directive->allow_trail) continue;

    const auto meta_it = metadata_.find(peer.peer_id);
    const PeerVisualMetadata* meta = (meta_it != metadata_.end()) ? &meta_it->second : nullptr;
    const PeerTrailVariant variant =
        (meta != nullptr && meta->has_trail_override)
            ? meta->trail_variant_override
            : style_.default_trail_variant;
    const DualPolarityMaterial mat = resolve_peer_material(peer, meta, style_.exposure_profile);

    const auto knots = sample_catmull_rom_peer_wake(
        peer, ctx.t_exp_mid_us, dur_s, eff_knot_hz, cfg.head_elastic_blend_s);
    if (knots.size() < 2u) continue;

    const std::size_t nk = knots.size();
    std::vector<Eigen::Vector3d> pts(nk);
    std::vector<float> hws(nk);
    std::vector<float> alphas(nk);
    std::vector<float> ages(nk);

    if (variant == PeerTrailVariant::kAeroContrail) {
      for (std::size_t i = 0; i < nk; ++i) {
        const float u = knots[i].age_norm;
        pts[i] = knots[i].pos_enu;
        ages[i] = u;
        const float expand = std::pow(u, 0.52f);
        hws[i] = 0.5f * (cfg.trail_head_width_m +
                         (cfg.trail_tail_width_m - cfg.trail_head_width_m) * expand);
        alphas[i] = cfg.trail_max_alpha * std::pow(std::max(0.0f, 1.0f - u), 1.70f);
      }
      stitch_vapor_ribbon_strip(
          cam_pos, pts, hws, alphas, mat.core_rgb, mat.accent_rgb, 2.2f, ages, out_quads);
    } else if (variant == PeerTrailVariant::kTwinWingtipVortex) {
      // Dual counter-swirling wingtip vortices separated along body +Y_FLU (+left/-right motor tips)
      std::vector<Eigen::Vector3d> pts_l(nk), pts_r(nk);
      for (std::size_t i = 0; i < nk; ++i) {
        const float u = knots[i].age_norm;
        ages[i] = u;
        Eigen::Vector3d body_left = knots[i].q_body * Eigen::Vector3d::UnitY();
        if (body_left.squaredNorm() < 0.5) body_left = Eigen::Vector3d::UnitY();
        // Slight downstream vortex braid & expansion from +-0.16 m motor span -> +-0.26 m
        const double span = 0.16 + 0.10 * std::sqrt(static_cast<double>(u));
        pts_l[i] = knots[i].pos_enu + span * body_left;
        pts_r[i] = knots[i].pos_enu - span * body_left;
        hws[i] = 0.018f + 0.115f * std::pow(u, 0.65f);
        alphas[i] = cfg.trail_max_alpha * 0.88f * std::pow(std::max(0.0f, 1.0f - u), 1.55f);
      }
      stitch_vapor_ribbon_strip(
          cam_pos, pts_l, hws, alphas, mat.core_rgb, mat.accent_rgb, 1.8f, ages, out_quads);
      stitch_vapor_ribbon_strip(
          cam_pos, pts_r, hws, alphas, mat.core_rgb, mat.accent_rgb, 1.8f, ages, out_quads);
    } else if (variant == PeerTrailVariant::kAfterburnerPlasma) {
      // Tight high-energy plasma ribbon + bright pulsing Mach-diamond shock nodes near exhaust
      const DualPolarityMaterial boost_mat = lerp_material(
          mat, lookup_semantic_material(SemanticTokenId::kPickupSpeedBoost, style_.exposure_profile),
          0.38f);
      for (std::size_t i = 0; i < nk; ++i) {
        const float u = knots[i].age_norm;
        pts[i] = knots[i].pos_enu;
        ages[i] = u;
        const float mach_ripple =
            (u < 0.24f) ? (1.0f + 0.35f * std::sin(u * 95.0f)) : 1.0f;
        hws[i] = (0.036f + 0.135f * std::pow(u, 0.70f)) * mach_ripple;
        alphas[i] = std::min(0.98f, cfg.trail_max_alpha * 1.06f) *
                    std::pow(std::max(0.0f, 1.0f - u), 1.45f);
      }
      stitch_vapor_ribbon_strip(
          cam_pos, pts, hws, alphas, boost_mat.core_rgb, mat.accent_rgb, 1.1f, ages, out_quads);

      // Emit 4 glowing Mach shock rings right behind the drone exhaust (u in [0.02..0.16])
      for (std::size_t i = nk - 1; i > 0; --i) {
        if (knots[i].age_s > 0.26f) break;
        const int idx_from_head = static_cast<int>((nk - 1) - i);
        if (idx_from_head > 0 && (idx_from_head % 3) == 0 && idx_from_head <= 12) {
          Eigen::Vector3f tang = (knots[std::min(nk - 1, i + 1)].pos_enu -
                                  knots[i > 0 ? i - 1 : 0].pos_enu)
                                     .cast<float>();
          if (tang.squaredNorm() < 1e-6f) continue;
          tang.normalize();
          const Eigen::Vector3f up_ref =
              (std::abs(tang.z()) < 0.9f) ? Eigen::Vector3f::UnitZ() : Eigen::Vector3f::UnitX();
          const Eigen::Vector3f ax_u = tang.cross(up_ref).normalized();
          const Eigen::Vector3f ax_v = ax_u.cross(tang).normalized();
          const float decay = 1.0f - (knots[i].age_s / 0.28f);
          DualPolarityMaterial shock_m = boost_mat;
          shock_m.core_alpha *= 0.85f * decay;
          shock_m.corona_alpha *= 0.75f * decay;
          emit_dual_polarity_arc_ring_3d(
              cam_pos,
              knots[i].pos_enu.cast<float>(),
              ax_u,
              ax_v,
              0.085f + 0.06f * (1.0f - decay),
              0.085f + 0.06f * (1.0f - decay),
              0.010f,
              0.028f,
              0.0f,
              2.0f * static_cast<float>(std::numbers::pi),
              14,
              shock_m,
              out_quads,
              false);
        }
      }
    } else if (variant == PeerTrailVariant::kTelemetryGhostTape) {
      // Minimalist precision telemetry flight tape + periodic 0.16 s directional chevron ticks
      for (std::size_t i = 0; i < nk; ++i) {
        const float u = knots[i].age_norm;
        pts[i] = knots[i].pos_enu;
        ages[i] = u;
        hws[i] = 0.042f;
        alphas[i] = 0.42f * std::pow(std::max(0.0f, 1.0f - u), 1.25f);
      }
      stitch_vapor_ribbon_strip(
          cam_pos, pts, hws, alphas, mat.core_rgb, mat.accent_rgb, 3.0f, ages, out_quads);

      int last_tick_bucket = -1;
      for (std::size_t i = 1; i + 1 < nk; ++i) {
        const int bucket = static_cast<int>(std::floor(knots[i].age_s / 0.16f));
        if (bucket != last_tick_bucket) {
          last_tick_bucket = bucket;
          Eigen::Vector3f fwd = (knots[i + 1].pos_enu - knots[i - 1].pos_enu).cast<float>();
          if (fwd.squaredNorm() < 1e-5f) continue;
          fwd.normalize();
          Eigen::Vector3f wing = (knots[i].q_body * Eigen::Vector3d::UnitY()).cast<float>();
          if (wing.squaredNorm() < 0.25f) {
            wing = fwd.cross(Eigen::Vector3f::UnitZ()).normalized();
          }
          DualPolarityMaterial tick_mat = mat;
          const float fade = std::pow(std::max(0.0f, 1.0f - knots[i].age_norm), 1.2f);
          tick_mat.core_alpha *= 0.85f * fade;
          tick_mat.corona_alpha *= 0.70f * fade;
          tick_mat.chassis_alpha *= 0.65f * fade;
          emit_swept_chevron_3d(
              cam_pos, knots[i].pos_enu.cast<float>(), fwd, wing, 0.15f, 0.12f, 0.012f,
              tick_mat, out_quads, true);
        }
      }
    }
  }
}

void AdaptivePeerSpatialIndicatorEffect::emit_quads(
    const PeerOverlayFrameContext& ctx,
    std::span<const ResolvedPeerTargetView> peers,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  if (ctx.config == nullptr || !ctx.config->enabled || !ctx.config->distant_reticle_enabled) {
    return;
  }
  if (ctx.gameplay != nullptr && !ctx.gameplay->effects_enabled) return;

  const Eigen::Vector3d cam_pos = ctx.T_world_ego_cam.translation();
  const double t_sec = static_cast<double>(ctx.t_exp_mid_us) * 1e-6;

  for (const auto& peer : peers) {
    if (!peer.pose_available) continue;
    if (peer.directive != nullptr && !peer.directive->allow_reticle) continue;

    Eigen::Vector3f right, up;
    double range_m = 0.0;
    compute_camera_billboard_axes_enu(cam_pos, peer.fused_com_enu_m, right, up, &range_m);
    if (range_m < 0.6) continue;

    const auto meta_it = metadata_.find(peer.peer_id);
    const PeerVisualMetadata* meta = (meta_it != metadata_.end()) ? &meta_it->second : nullptr;
    const bool is_friendly = (meta != nullptr && meta->relation == PeerRelation::kFriendly);
    const DualPolarityMaterial base_mat =
        resolve_peer_material(peer, meta, style_.exposure_profile);

    // Continuous 3-band LOD weights:
    // - Inside `close_clear_start_m` (~4.6 m), reticle alpha fades smoothly to 0 so the physical
    //   quadrotor & props remain 100% unobstructed during wheel-to-wheel passes!
    const float close_visibility =
        curves::smoothstep(style_.close_clear_start_m, style_.close_to_mid_end_m, static_cast<float>(range_m));
    const curves::DistanceLodWeights lod = curves::eval_peer_distance_lod(
        range_m,
        style_.close_clear_start_m,
        style_.close_to_mid_end_m,
        style_.mid_to_far_start_m,
        style_.mid_to_far_end_m);

    const Eigen::Vector3f c = peer.fused_com_enu_m.cast<float>();
    const float stroke_core = std::max(0.007f, static_cast<float>(range_m) * 0.0014f);
    const float stroke_cor = stroke_core * 2.35f;

    if (close_visibility > 0.02f) {
      // Smoothly morph radius & gap:
      // - Far (>22 m): closed diamond beacon (`gap = 0`, constant ~0.017 rad angular radius)
      // - Mid (8..22 m): diamond vertices separate outward around the physical 0.22 m quad frame!
      const float far_r = static_cast<float>(range_m) * 0.0175f;
      const float mid_r = std::max(0.26f, static_cast<float>(range_m) * 0.0145f);
      const float radius = lod.w_far * far_r + (1.0f - lod.w_far) * mid_r;
      const float vertex_split = (1.0f - lod.w_far) * (0.42f * radius);

      DualPolarityMaterial ret_mat = base_mat;
      const float occ_dim = peer.occluded_by_static_mesh ? 0.0f : 1.0f;
      const float ret_opacity = close_visibility * occ_dim;

      if (ret_opacity > 0.02f) {
        ret_mat.core_alpha *= ret_opacity;
        ret_mat.corona_alpha *= ret_opacity;
        ret_mat.chassis_alpha *= ret_opacity;

        if (is_friendly) {
          // Friendly Wingman Signature: Protective overhead chevron canopy (`^`) + calm horizon wings
          const Eigen::Vector3f apex = c + (radius * 1.05f) * up;
          emit_swept_chevron_3d(
              cam_pos, apex, up, right, radius * 0.82f, radius * 0.45f, stroke_core,
              ret_mat, out_quads, true, -0.01f);
          // Subtle lateral wingman horizon ticks (open in mid-range, compact in far-range)
          const float tick_in = 0.68f * radius + 0.35f * vertex_split;
          const float tick_out = 1.05f * radius + 0.35f * vertex_split;
          emit_feathered_filament_3d(
              cam_pos, c - tick_out * right, c - tick_in * right, stroke_core * 0.85f,
              stroke_cor * 0.85f, ret_mat, out_quads, true, -0.01f);
          emit_feathered_filament_3d(
              cam_pos, c + tick_in * right, c + tick_out * right, stroke_core * 0.85f,
              stroke_cor * 0.85f, ret_mat, out_quads, true, -0.01f);
        } else {
          // Opponent / Rival Signature: 4-quadrant split-diamond framing corners
          // At far range (`vertex_split -> 0`), the 4 chevron corners meet cleanly into a sharp
          // high-contrast diamond beacon; as you close into mid range (`8..20 m`), the 4 corners
          // part smoothly around the physical drone silhouette!
          const float arm = std::max(0.32f * radius, radius - vertex_split);
          const std::array<Eigen::Vector2f, 4> dirs = {{
              {+1.0f, +1.0f}, {-1.0f, +1.0f}, {-1.0f, -1.0f}, {+1.0f, -1.0f}}};
          for (const auto& d : dirs) {
            // Diamond edge runs from (0, sy*r) to (sx*r, 0), shifted outward by `0.35 * vertex_split`
            const Eigen::Vector3f shift =
                (0.28f * vertex_split) * (d.x() * right + d.y() * up);
            const Eigen::Vector3f p_v = c + shift + (d.y() * radius) * up;
            const Eigen::Vector3f p_h = c + shift + (d.x() * radius) * right;
            const float keep_frac = std::clamp(arm / std::max(radius, 1e-4f), 0.34f, 1.0f);
            const Eigen::Vector3f p_mid_v = p_v + (0.5f * keep_frac) * (p_h - p_v);
            const Eigen::Vector3f p_mid_h = p_h + (0.5f * keep_frac) * (p_v - p_h);
            emit_feathered_filament_3d(
                cam_pos, p_v, p_mid_v, stroke_core, stroke_cor, ret_mat, out_quads, true, -0.01f);
            emit_feathered_filament_3d(
                cam_pos, p_mid_h, p_h, stroke_core, stroke_cor, ret_mat, out_quads, true, -0.01f);
          }
        }

        // Mid-Range 3D Velocity Vector Whisker (shows rival's banking/diving direction at 7..25 m!)
        if (style_.show_velocity_leader && lod.w_mid > 0.08f) {
          const double speed_mps = peer.velocity_enu_mps.norm();
          if (speed_mps > 1.5) {
            const float lead_len =
                std::clamp(static_cast<float>(speed_mps) * 0.065f, 0.25f, 1.35f);
            const Eigen::Vector3f v_dir = peer.velocity_enu_mps.normalized().cast<float>();
            const Eigen::Vector3f w0 = c + (radius * 0.85f) * v_dir;
            const Eigen::Vector3f w1 = w0 + lead_len * v_dir;
            DualPolarityMaterial vel_mat = ret_mat;
            vel_mat.core_alpha *= 0.72f * lod.w_mid;
            vel_mat.corona_alpha *= 0.55f * lod.w_mid;
            vel_mat.chassis_alpha *= 0.45f * lod.w_mid;
            emit_feathered_filament_3d(
                cam_pos, w0, w1, stroke_core * 0.75f, stroke_cor * 0.75f, vel_mat, out_quads,
                false, -0.008f);
          }
        }

        // Callsign + Rank + Distance Micro-Badge (fades in smoothly above 8.5 m so close dogfights stay clean)
        if ((style_.show_callsign_labels || style_.show_range_readout) && range_m >= 8.0) {
          const float label_fade =
              curves::smoothstep(8.0f, 12.5f, static_cast<float>(range_m)) * occ_dim;
          if (label_fade > 0.04f) {
            char buf[48]{};
            const std::string cs =
                (meta != nullptr && !meta->callsign.empty()) ? meta->callsign : peer.peer_id;
            if (meta != nullptr && meta->race_position > 0 && style_.show_range_readout) {
              std::snprintf(
                  buf, sizeof(buf), "P%d %s %.0fm", meta->race_position, cs.c_str(), range_m);
            } else if (style_.show_callsign_labels && style_.show_range_readout) {
              std::snprintf(buf, sizeof(buf), "%s %.0fm", cs.c_str(), range_m);
            } else if (style_.show_range_readout) {
              std::snprintf(buf, sizeof(buf), "%.0fm", range_m);
            } else {
              std::snprintf(buf, sizeof(buf), "%s", cs.c_str());
            }
            const float glyph_h =
                curves::angular_clamped_world_size(range_m, 0.0115f, 0.12f, 0.85f);
            const Eigen::Vector3f lbl_pos = c + (radius * 1.25f + 0.95f * glyph_h) * up;
            DualPolarityMaterial lbl_mat = ret_mat;
            lbl_mat.core_alpha = std::min(0.95f, base_mat.core_alpha * label_fade);
            lbl_mat.corona_alpha = base_mat.corona_alpha * 0.6f * label_fade;
            lbl_mat.chassis_alpha = base_mat.chassis_alpha * label_fade;
            emit_world_billboard_label_3d(
                cam_pos, lbl_pos, buf, glyph_h, lbl_mat, true, out_quads, -0.02f);
          }
        }
      }
    }

    // Close-Proximity Minimalist Wing-Flank Affiliation Ticks (2.8..7.5 m):
    // Keeps center CoM 100% open while gently marking team/rival color outside the prop tips!
    if (lod.w_close > 0.05f && range_m > 2.2 && !peer.occluded_by_static_mesh) {
      const float flank_a = lod.w_close * curves::smoothstep(2.2f, 3.6f, static_cast<float>(range_m));
      if (flank_a > 0.04f) {
        DualPolarityMaterial fl_mat = base_mat;
        fl_mat.core_alpha *= 0.72f * flank_a;
        fl_mat.corona_alpha *= 0.55f * flank_a;
        fl_mat.chassis_alpha *= 0.50f * flank_a;
        const float r_flank = 0.27f;  // Outside 5" quad 0.18 m half-span!
        emit_swept_chevron_3d(
            cam_pos, c - (r_flank + 0.07f) * right, -right, up, 0.075f, 0.055f, 0.006f,
            fl_mat, out_quads, true, -0.005f);
        emit_swept_chevron_3d(
            cam_pos, c + (r_flank + 0.07f) * right, right, up, 0.075f, 0.055f, 0.006f,
            fl_mat, out_quads, true, -0.005f);
      }
    }

    // Transient Peer Gameplay Interaction Feedback (Boost Surge, Shield Bubble, Hit Ripple, EMP)
    if (meta != nullptr && meta->active_event != PeerInteractionEventKind::kNone &&
        !peer.occluded_by_static_mesh) {
      const float age_s = (ctx.t_exp_mid_us >= meta->event_start_t_us)
                              ? static_cast<float>(ctx.t_exp_mid_us - meta->event_start_t_us) * 1e-6f
                              : 0.0f;
      if (meta->active_event == PeerInteractionEventKind::kBoostSurge && age_s < 0.90f) {
        const float p = curves::ease_out_cubic(age_s / 0.90f);
        const float fade = 1.0f - p;
        const DualPolarityMaterial bm =
            lookup_semantic_material(SemanticTokenId::kPickupSpeedBoost, style_.exposure_profile, fade);
        emit_dual_polarity_arc_ring_3d(
            cam_pos, c, right, up, 0.22f + 0.95f * p, 0.22f + 0.95f * p,
            0.014f, 0.042f, 0.0f, 2.0f * static_cast<float>(std::numbers::pi), 24, bm, out_quads, false);
      } else if (meta->active_event == PeerInteractionEventKind::kShieldActive) {
        const DualPolarityMaterial sm =
            lookup_semantic_material(SemanticTokenId::kBattleShield, style_.exposure_profile, 0.82f);
        emit_energy_shell_sphere_3d(
            cam_pos, c, 0.34f, static_cast<float>(t_sec * 1.4), Eigen::Vector3f::Zero(), 0.0f,
            sm, out_quads);
      } else if (meta->active_event == PeerInteractionEventKind::kHitImpact && age_s < 0.65f) {
        const float env = curves::impulse_attack_decay(age_s, 0.05f, 0.20f);
        const DualPolarityMaterial hm =
            lookup_semantic_material(SemanticTokenId::kBattleShield, style_.exposure_profile, env);
        emit_energy_shell_sphere_3d(
            cam_pos, c, 0.36f + 0.12f * age_s, static_cast<float>(t_sec * 2.0),
            meta->event_direction_enu, env, hm, out_quads);
      } else if (meta->active_event == PeerInteractionEventKind::kEmpDisrupted) {
        const float flicker = 0.65f + 0.35f * static_cast<float>(std::sin(t_sec * 26.0));
        const DualPolarityMaterial em =
            lookup_semantic_material(SemanticTokenId::kBattleSonarXray, style_.exposure_profile, flicker);
        emit_dual_polarity_arc_ring_3d(
            cam_pos, c, right, Eigen::Vector3f::UnitZ(), 0.34f, 0.22f, 0.010f, 0.030f,
            static_cast<float>(t_sec * 4.0), static_cast<float>(t_sec * 4.0 + 4.4), 16, em,
            out_quads, false);
      }
    }
  }
}

void emit_offscreen_peer_indicators_uv(
    const Sophus::SE3d& T_world_ego_cam,
    const KannalaBrandtIntrinsics& intrinsics,
    std::uint64_t t_exp_mid_us,
    std::span<const ResolvedPeerTargetView> peers,
    const std::unordered_map<std::string, PeerVisualMetadata>& metadata,
    const PeerVisualStyleConfig& style,
    std::vector<ScreenSpaceVertexUv>& out_hud_tris_uv) {
  if (!style.show_offscreen_indicators || intrinsics.width == 0 || intrinsics.height == 0) {
    return;
  }
  const float aspect =
      static_cast<float>(intrinsics.width) / static_cast<float>(intrinsics.height);
  const Sophus::SE3d T_cam_world = T_world_ego_cam.inverse();
  const double t_sec = static_cast<double>(t_exp_mid_us) * 1e-6;

  for (const auto& peer : peers) {
    if (!peer.pose_available) continue;
    if (peer.range_m > style.offscreen_max_range_m || peer.range_m < 0.4) continue;

    const Eigen::Vector3d p_rdf = T_cam_world * peer.fused_com_enu_m;
    // Check if already comfortably inside the central 90% of the fisheye viewport
    if (p_rdf.z() > 0.15) {
      const auto px = project_rdf_to_pixel(intrinsics, p_rdf);
      if (px.has_value() &&
          px->x() >= 0.05 * intrinsics.width && px->x() <= 0.95 * intrinsics.width &&
          px->y() >= 0.06 * intrinsics.height && px->y() <= 0.94 * intrinsics.height) {
        continue;
      }
    }

    // Bearing in camera RDF (+X right, +Y down, +Z forward)
    Eigen::Vector2f dir_screen(static_cast<float>(p_rdf.x()), static_cast<float>(p_rdf.y()));
    if (dir_screen.squaredNorm() < 1e-6f) {
      dir_screen = Eigen::Vector2f(1.0f, 0.0f);  // Directly behind on optical axis -> turn right
    }
    dir_screen.normalize();

    const auto meta_it = metadata.find(peer.peer_id);
    const PeerVisualMetadata* meta = (meta_it != metadata.end()) ? &meta_it->second : nullptr;
    const bool threat = (meta != nullptr && meta->incoming_threat_to_ego);

    DualPolarityMaterial mat = threat
                                   ? lookup_semantic_material(
                                         SemanticTokenId::kBattleLocked, style.exposure_profile)
                                   : resolve_peer_material(peer, meta, style.exposure_profile);

    // Urgency scales smoothly with proximity (stronger inside 20 m, subtle beyond 40 m)
    const float prox_01 =
        1.0f - curves::smoothstep(8.0f, style.offscreen_max_range_m, static_cast<float>(peer.range_m));
    const float pulse =
        threat ? (0.72f + 0.28f * static_cast<float>(std::sin(t_sec * 16.0))) : 1.0f;
    const float alpha_scale = (0.42f + 0.54f * prox_01) * pulse;
    mat.core_alpha *= alpha_scale;
    mat.corona_alpha *= alpha_scale;
    mat.chassis_alpha *= alpha_scale;

    // Place along a clean peripheral stadium/ellipse rail inset 6.5% from screen edges
    const float rx_u = 0.435f;
    const float ry_v = 0.425f;
    const Eigen::Vector2f apex_uv(0.5f + rx_u * dir_screen.x(), 0.5f + ry_v * dir_screen.y());

    const float size_scale = 0.85f + 0.40f * prox_01;
    ScreenSpaceHudBuilder::emit_chevron_uv(
        out_hud_tris_uv,
        apex_uv,
        dir_screen,
        aspect,
        0.017f * size_scale,
        0.015f * size_scale,
        0.0022f * size_scale,
        mat);

    // Rear-hemisphere chase cue (`p_rdf.z() < 0`): nested second chevron (`>>`) warns pilot of
    // an opponent behind them ("on your six") vs. a single chevron for front-flank peers!
    if (p_rdf.z() < 0.0) {
      const Eigen::Vector2f inner_apex(
          apex_uv.x() - (0.013f * size_scale / aspect) * dir_screen.x(),
          apex_uv.y() - (0.013f * size_scale) * dir_screen.y());
      ScreenSpaceHudBuilder::emit_chevron_uv(
          out_hud_tris_uv,
          inner_apex,
          dir_screen,
          aspect,
          0.013f * size_scale,
          0.012f * size_scale,
          0.0018f * size_scale,
          mat);
    }

    // Compact range micro-readout tucked just inside the chevron for nearby off-screen peers (< 28 m)
    if (peer.range_m <= 28.0) {
      char rbuf[16]{};
      std::snprintf(rbuf, sizeof(rbuf), "%.0fm", peer.range_m);
      const Eigen::Vector2f txt_uv(
          apex_uv.x() - (0.036f / aspect) * dir_screen.x(),
          apex_uv.y() - 0.036f * dir_screen.y());
      ScreenSpaceHudBuilder::emit_vector_text_uv(
          out_hud_tris_uv, txt_uv, rbuf, 0.016f, aspect, mat.core_rgba(0.90f), 0.5f, true);
    }
  }
}

}  // namespace ar_fpv::visual_design
