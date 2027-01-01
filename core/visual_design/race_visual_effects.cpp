#include "ar_fpv/visual_design/race_visual_effects.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>

#include "kannala_brandt.hpp"

namespace ar_fpv::visual_design {
namespace {

Sophus::SE3d evaluate_gate_visual_pose(
    const RaceGateNode& gate,
    std::uint64_t t_exp_mid_us,
    float& out_scale_y,
    float& out_scale_z,
    float& out_base_shift_z,
    float& out_anim_corner_m,
    float& out_emissive_gain) noexcept {
  VirtualSceneEntity tmp{};
  tmp.sequence_index = gate.sequence_index;
  tmp.T_world_entity_enu = gate.T_world_gate_enu;
  tmp.half_width_m = gate.half_width_m;
  tmp.half_height_m = gate.half_height_m;
  tmp.animation = gate.animation;
  const EvaluatedEntityAnimation ev =
      VirtualEntityGeometryBuilder::evaluate_animation(tmp, t_exp_mid_us);
  out_scale_y = ev.scale_y;
  out_scale_z = ev.scale_z;
  out_base_shift_z = ev.grounded_base_shift_z_m;
  out_anim_corner_m = ev.corner_expand_m;
  out_emissive_gain = ev.emissive_gain;
  return ev.T_world_visual_enu;
}

void emit_portal_edge_curtain(
    const Sophus::SE3d& T_vis,
    const Eigen::Vector3d& cam_pos_enu,
    float yl_in,
    float yr_in,
    float zb_in,
    float zt_in,
    float skirt_depth_m,
    const DualPolarityMaterial& mat,
    float intensity_01,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  if (intensity_01 <= 0.02f || skirt_depth_m <= 0.01f) return;
  const Eigen::Matrix3f R = T_vis.so3().matrix().cast<float>();
  const Eigen::Vector3f t = T_vis.translation().cast<float>();
  auto xf = [&](float y, float z) -> Eigen::Vector3f { return R * Eigen::Vector3f(0.0f, y, z) + t; };

  const float sk = std::min({skirt_depth_m, 0.35f * (yr_in - yl_in), 0.35f * (zt_in - zb_in)});
  // Pure additive subtle inner ionized rim sheen (`alpha < 0` -> zero background darkening!)
  const float add_w = 0.075f * intensity_01;
  const Eigen::Vector4f c_edge(mat.accent_rgb.x(), mat.accent_rgb.y(), mat.accent_rgb.z(), -add_w);
  const Eigen::Vector4f c_zero(mat.accent_rgb.x(), mat.accent_rgb.y(), mat.accent_rgb.z(), 0.0f);

  const Eigen::Vector3f o_bl = xf(yl_in, zb_in);
  const Eigen::Vector3f o_br = xf(yr_in, zb_in);
  const Eigen::Vector3f o_tr = xf(yr_in, zt_in);
  const Eigen::Vector3f o_tl = xf(yl_in, zt_in);

  const Eigen::Vector3f i_bl = xf(yl_in + sk, zb_in + sk);
  const Eigen::Vector3f i_br = xf(yr_in - sk, zb_in + sk);
  const Eigen::Vector3f i_tr = xf(yr_in - sk, zt_in - sk);
  const Eigen::Vector3f i_tl = xf(yl_in + sk, zt_in - sk);

  const Eigen::Vector3f cam_f = cam_pos_enu.cast<float>();
  auto push_curtain_quad = [&](const Eigen::Vector3f& e0,
                               const Eigen::Vector3f& e1,
                               const Eigen::Vector3f& in1,
                               const Eigen::Vector3f& in0) {
    const double d = static_cast<double>((0.25f * (e0 + e1 + in1 + in0) - cam_f).norm());
    if (d < 1.15) return;
    const float fade = curves::near_camera_safety_fade(d, 1.15f, 2.65f);
    if (fade <= 0.01f) return;
    const Eigen::Vector4f ce(c_edge.x(), c_edge.y(), c_edge.z(), c_edge.w() * fade);
    DepthSortedPeerQuad q{};
    q.dist_cam_m = d + 0.015;
    q.v[0] = {e0, ce};
    q.v[1] = {e1, ce};
    q.v[2] = {in1, c_zero};
    q.v[3] = {e0, ce};
    q.v[4] = {in1, c_zero};
    q.v[5] = {in0, c_zero};
    out_quads.push_back(q);
  };

  push_curtain_quad(o_bl, o_tl, i_tl, i_bl);  // Left inner membrane
  push_curtain_quad(o_tr, o_br, i_br, i_tr);  // Right inner membrane
  push_curtain_quad(o_tl, o_tr, i_tr, i_tl);  // Top inner membrane
  push_curtain_quad(o_br, o_bl, i_bl, i_br);  // Bottom inner membrane
}

void emit_ground_anchor_pads(
    const Sophus::SE3d& T_vis,
    const Eigen::Vector3d& cam_pos_enu,
    float yl,
    float yr,
    float zb,
    const DualPolarityMaterial& mat,
    float focus_01,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  const Eigen::Matrix3f R = T_vis.so3().matrix().cast<float>();
  const Eigen::Vector3f t = T_vis.translation().cast<float>();
  const Eigen::Vector3f ax_x = R * Eigen::Vector3f::UnitX();
  const Eigen::Vector3f ax_y = R * Eigen::Vector3f::UnitY();

  for (float y_foot : {yl, yr}) {
    const Eigen::Vector3f foot_enu = R * Eigen::Vector3f(0.0f, y_foot, zb + 0.02f) + t;
    DualPolarityMaterial pad_m = mat;
    pad_m.core_alpha *= (0.45f + 0.45f * focus_01);
    pad_m.corona_alpha *= (0.35f + 0.45f * focus_01);
    pad_m.chassis_alpha *= 0.65f;
    emit_dual_polarity_arc_ring_3d(
        cam_pos_enu, foot_enu, ax_x, ax_y, 0.34f, 0.34f, 0.012f, 0.036f,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 16, pad_m, out_quads, true);
  }
}

void emit_portal_traversal_shockwave(
    const Eigen::Vector3d& cam_pos_enu,
    const RaceGateNode& gate,
    const GateTraversalEvent& ev,
    float age_s,
    const RaceVisualStyleConfig& style,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  constexpr float kWaveDurS = 0.82f;
  if (age_s < 0.0f || age_s > kWaveDurS) return;

  const float u = age_s / kWaveDurS;
  const float expand = curves::ease_out_expo(u);
  const float fade = std::pow(1.0f - u, 1.45f);

  DualPolarityMaterial wave_mat = lookup_semantic_material(
      ev.is_personal_best ? SemanticTokenId::kRacePersonalBest : SemanticTokenId::kRaceGateCleared,
      style.exposure_profile,
      fade);
  if (style.intensity_driven_gate_states && !ev.is_personal_best) {
    wave_mat = DualPolarityMaterial::from_accent_rgb(style.gate_neon_hue_rgb, fade)
                   .adapted(style.exposure_profile, fade);
  }
  // Drive true HDR radiance into the leading shockwave ring so it blooms optically!
  const float hdr_wave = 1.0f + 2.4f * fade;
  wave_mat.core_rgb = style.intensity_driven_gate_states && !ev.is_personal_best
                          ? (style.gate_neon_hue_rgb * hdr_wave)
                          : (wave_mat.accent_rgb * hdr_wave);

  const Eigen::Matrix3f R = gate.T_world_gate_enu.so3().matrix().cast<float>();
  const Eigen::Vector3f t = gate.T_world_gate_enu.translation().cast<float>();
  const Eigen::Vector3f ax_x = R * Eigen::Vector3f::UnitX();
  const Eigen::Vector3f ax_y = R * Eigen::Vector3f::UnitY();
  const Eigen::Vector3f ax_z = R * Eigen::Vector3f::UnitZ();

  const float cy = std::clamp(ev.portal_offset_yz_m.x(), -gate.half_width_m * 0.75f, +gate.half_width_m * 0.75f);
  const float cz = std::clamp(ev.portal_offset_yz_m.y(), -gate.half_height_m * 0.75f, +gate.half_height_m * 0.75f);
  const Eigen::Vector3f cross_enu = R * Eigen::Vector3f(0.0f, cy, cz) + t;

  // Drift primary wave slightly downstream (+X_gate) with the drone's airflow so a pilot punching
  // forward at 20+ m/s sees the shockwave halo framing their peripheral forward view cleanly!
  const Eigen::Vector3f wave_center = cross_enu + (2.6f * u) * ax_x;
  const float max_r = 1.25f * std::max(gate.half_width_m, gate.half_height_m);
  const float r_wave = 0.45f + (max_r - 0.45f) * expand;

  // 1. Primary planar pure-additive shockwave annulus sweeping outward
  const Eigen::Vector3f hue = wave_mat.accent_rgb;
  emit_feathered_annulus_3d(
      cam_pos_enu,
      wave_center,
      ax_y,
      ax_z,
      std::max(0.15f, r_wave - 0.22f),
      r_wave + 0.12f,
      0.0f,
      2.0f * static_cast<float>(std::numbers::pi),
      32,
      Eigen::Vector4f(hue.x(), hue.y(), hue.z(), 0.0f),
      Eigen::Vector4f(hue.x() * hdr_wave, hue.y() * hdr_wave, hue.z() * hdr_wave, -0.52f * fade),
      Eigen::Vector4f(hue.x(), hue.y(), hue.z(), 0.0f),
      out_quads,
      -0.01f);

  // 2. Crisp leading-edge HDR filament ring + secondary axial wake halo
  emit_dual_polarity_arc_ring_3d(
      cam_pos_enu, wave_center, ax_y, ax_z, r_wave, r_wave, 0.016f, 0.048f,
      0.0f, 2.0f * static_cast<float>(std::numbers::pi), 32, wave_mat, out_quads, false, -0.015f);

  const Eigen::Vector3f wake_pos = cross_enu + (4.2f * u) * ax_x;
  DualPolarityMaterial wake_m = wave_mat;
  wake_m.core_alpha *= 0.62f;
  wake_m.corona_alpha *= 0.52f;
  emit_dual_polarity_arc_ring_3d(
      cam_pos_enu, wake_pos, ax_y, ax_z, 0.72f * r_wave, 0.72f * r_wave, 0.013f, 0.038f,
      0.0f, 2.0f * static_cast<float>(std::numbers::pi), 24, wake_m, out_quads, false, -0.01f);
}

void emit_exit_handoff_chevrons(
    const Eigen::Vector3d& cam_pos_enu,
    std::uint64_t t_exp_mid_us,
    const RaceGateNode& curr_gate,
    const RaceGateNode& next_gate,
    float handoff_surge_01,
    const RaceVisualStyleConfig& style,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  const Eigen::Vector3d p0 = curr_gate.T_world_gate_enu.translation();
  const Eigen::Vector3d p1 = next_gate.T_world_gate_enu.translation();
  const double chord = (p1 - p0).norm();
  if (chord < 2.2) return;

  const Eigen::Vector3d n0 = curr_gate.T_world_gate_enu.so3() * Eigen::Vector3d::UnitX();
  const Eigen::Vector3d n1 = next_gate.T_world_gate_enu.so3() * Eigen::Vector3d::UnitX();
  const double tang_scale = std::min(12.0, 0.45 * chord);
  const Eigen::Vector3d m0 = n0 * tang_scale;
  const Eigen::Vector3d m1 = n1 * tang_scale;

  auto eval_hermite = [&](double s, Eigen::Vector3d& out_p, Eigen::Vector3d& out_dir) {
    const double s2 = s * s;
    const double s3 = s2 * s;
    out_p = (2.0 * s3 - 3.0 * s2 + 1.0) * p0 +
            (s3 - 2.0 * s2 + s) * m0 +
            (-2.0 * s3 + 3.0 * s2) * p1 +
            (s3 - s2) * m1;
    Eigen::Vector3d dp = (6.0 * s2 - 6.0 * s) * p0 +
                         (3.0 * s2 - 4.0 * s + 1.0) * m0 +
                         (-6.0 * s2 + 6.0 * s) * m1;
    dp = (6.0 * s2 - 6.0 * s) * p0 +
         (3.0 * s2 - 4.0 * s + 1.0) * m0 +
         (-6.0 * s2 + 6.0 * s) * p1 +
         (3.0 * s2 - 2.0 * s) * m1;
    out_dir = (dp.squaredNorm() > 1e-8) ? Eigen::Vector3d(dp.normalized()) : n0;
  };

  const double t_sec = static_cast<double>(t_exp_mid_us) * 1e-6;
  const float wave_phase = static_cast<float>(std::fmod(t_sec * 1.65, 1.0));
  const DualPolarityMaterial cyan_m =
      style.intensity_driven_gate_states
          ? DualPolarityMaterial::from_accent_rgb(style.gate_neon_hue_rgb)
                .adapted(style.exposure_profile)
          : lookup_semantic_material(SemanticTokenId::kRaceGateActive, style.exposure_profile);
  const DualPolarityMaterial amb_m =
      style.intensity_driven_gate_states
          ? cyan_m
          : lookup_semantic_material(SemanticTokenId::kRaceGateUpcoming, style.exposure_profile);

  // Place 5 sleek floating chevrons spanning s in [0.10 .. 0.62] out of Active Gate N toward Gate N+1
  constexpr int kCount = 5;
  for (int i = 0; i < kCount; ++i) {
    const float frac = static_cast<float>(i) / static_cast<float>(kCount - 1);
    const double s = 0.10 + 0.52 * static_cast<double>(frac);
    Eigen::Vector3d pos, dir;
    eval_hermite(s, pos, dir);

    Eigen::Vector3d wing = dir.cross(Eigen::Vector3d::UnitZ());
    if (wing.squaredNorm() < 1e-4) wing = Eigen::Vector3d::UnitY();
    wing.normalize();

    // Animated traveling HDR energy pulse chasing along the exit path!
    float dist_phase = std::abs(frac - wave_phase);
    if (dist_phase > 0.5f) dist_phase = 1.0f - dist_phase;
    const float chase = std::exp(-dist_phase * dist_phase * 22.0f);
    const float alpha_env = (0.32f + 0.52f * chase + 0.25f * handoff_surge_01) * (1.0f - 0.35f * frac);

    DualPolarityMaterial cm = lerp_material(cyan_m, amb_m, frac);
    const float hdr_pulse = 0.85f + 1.35f * chase + 0.65f * handoff_surge_01;
    cm.core_rgb = cm.accent_rgb * hdr_pulse;
    cm.core_alpha = std::min(0.96f, cm.core_alpha * alpha_env);
    cm.corona_alpha *= alpha_env;
    cm.chassis_alpha = 0.84f * alpha_env;

    emit_swept_chevron_3d(
        cam_pos_enu,
        pos.cast<float>(),
        dir.cast<float>(),
        wing.cast<float>(),
        0.34f - 0.06f * frac,
        0.26f - 0.04f * frac,
        0.016f,
        cm,
        out_quads,
        true);
  }
}

void emit_speed_coded_racing_line(
    const Eigen::Vector3d& cam_pos_enu,
    std::span<const RaceGateNode> gates,
    AmbientExposureProfile profile,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  if (gates.size() < 2u) return;

  // Build closed control waypoints (approach, center, exit) through each ordered portal
  std::vector<Eigen::Vector3d> ctrl;
  ctrl.reserve(gates.size() * 3u);
  for (const auto& g : gates) {
    const Eigen::Vector3d c = g.T_world_gate_enu.translation();
    const Eigen::Vector3d fwd = g.T_world_gate_enu.so3() * Eigen::Vector3d::UnitX();
    ctrl.push_back(c - 2.6 * fwd);
    ctrl.push_back(c);
    ctrl.push_back(c + 2.6 * fwd);
  }

  const int nc = static_cast<int>(ctrl.size());
  constexpr int kSub = 5;
  std::vector<Eigen::Vector3d> pts;
  pts.reserve(static_cast<std::size_t>(nc * kSub) + 1u);

  for (int i = 0; i < nc; ++i) {
    const Eigen::Vector3d& p0 = ctrl[static_cast<std::size_t>((i + nc - 1) % nc)];
    const Eigen::Vector3d& p1 = ctrl[static_cast<std::size_t>(i)];
    const Eigen::Vector3d& p2 = ctrl[static_cast<std::size_t>((i + 1) % nc)];
    const Eigen::Vector3d& p3 = ctrl[static_cast<std::size_t>((i + 2) % nc)];
    for (int s = 0; s < kSub; ++s) {
      const double t = static_cast<double>(s) / static_cast<double>(kSub);
      const double t2 = t * t;
      const double t3 = t2 * t;
      pts.push_back(0.5 * ((2.0 * p1) +
                           (-p0 + p2) * t +
                           (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                           (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3));
    }
  }

  const DualPolarityMaterial accel_mat =
      lookup_semantic_material(SemanticTokenId::kRaceGateCleared, profile, 0.42f);
  const DualPolarityMaterial apex_mat =
      lookup_semantic_material(SemanticTokenId::kRaceGateActive, profile, 0.44f);
  const DualPolarityMaterial brake_mat =
      lookup_semantic_material(SemanticTokenId::kSpatialGeofenceBoundary, profile, 0.48f);

  const int np = static_cast<int>(pts.size());
  for (int i = 0; i < np; ++i) {
    const Eigen::Vector3d& prev = pts[static_cast<std::size_t>((i + np - 1) % np)];
    const Eigen::Vector3d& curr = pts[static_cast<std::size_t>(i)];
    const Eigen::Vector3d& next = pts[static_cast<std::size_t>((i + 1) % np)];

    const double dist_cam = (curr - cam_pos_enu).norm();
    if (dist_cam > 65.0 || dist_cam < 1.8) continue;

    Eigen::Vector3d d0 = curr - prev;
    Eigen::Vector3d d1 = next - curr;
    const double l0 = d0.norm();
    const double l1 = d1.norm();
    float curv_01 = 0.0f;
    if (l0 > 1e-4 && l1 > 1e-4) {
      const double turn_ang = std::acos(std::clamp((d0 / l0).dot(d1 / l1), -1.0, 1.0));
      const double kappa = turn_ang / std::max(0.25, 0.5 * (l0 + l1));  // rad/m
      curv_01 = curves::clamp01(static_cast<float>(kappa * 6.5));
    }

    // Low curvature -> Emerald acceleration straight; Medium -> Cyan apex; High -> Coral-Amber braking zone
    DualPolarityMaterial seg_m =
        (curv_01 < 0.5f)
            ? lerp_material(accel_mat, apex_mat, curv_01 * 2.0f)
            : lerp_material(apex_mat, brake_mat, (curv_01 - 0.5f) * 2.0f);
    const float range_fade = 1.0f - curves::smoothstep(38.0f, 65.0f, static_cast<float>(dist_cam));
    const float near_fade = curves::smoothstep(1.8f, 4.0f, static_cast<float>(dist_cam));
    seg_m.core_alpha *= range_fade * near_fade;
    seg_m.corona_alpha *= range_fade * near_fade;

    // Dashed aerodynamic racing-line segments (2 on, 1 off) prevent continuous ribbon clutter
    if ((i % 3) != 2) {
      emit_feathered_filament_3d(
          cam_pos_enu, curr.cast<float>(), next.cast<float>(), 0.020f, 0.056f, seg_m, out_quads,
          false, +0.04f);
    }
  }
}

void emit_race_screen_space_hud(
    const Sophus::SE3d& T_world_ego_cam,
    const KannalaBrandtIntrinsics& intrinsics,
    std::uint64_t t_exp_mid_us,
    const RaceCourseGameplayState& state,
    const RaceVisualStyleConfig& style,
    std::vector<ScreenSpaceVertexUv>& out_hud) {
  if (!style.show_screen_space_guidance || intrinsics.width == 0 || intrinsics.height == 0) return;
  const float aspect =
      static_cast<float>(intrinsics.width) / static_cast<float>(intrinsics.height);

  const DualPolarityMaterial hud_mat =
      lookup_semantic_material(SemanticTokenId::kNeutralTelemetryHud, style.exposure_profile);
  const DualPolarityMaterial active_mat =
      lookup_semantic_material(SemanticTokenId::kRaceGateActive, style.exposure_profile);

  // 1. Compact Top-Margin Race Telemetry Bar (kept strictly in upper 4.8% margin!)
  if (!state.gates.empty() && state.phase != RaceLifecyclePhase::kStagingToStart) {
    char top_txt[64]{};
    if (state.total_racers > 1) {
      std::snprintf(
          top_txt,
          sizeof(top_txt),
          "P%d/%d   LAP %d/%d   GATE %d/%zu",
          state.ego_position,
          state.total_racers,
          state.current_lap,
          state.total_laps,
          state.active_gate_seq + 1,
          state.gates.size());
    } else {
      std::snprintf(
          top_txt,
          sizeof(top_txt),
          "LAP %d/%d   GATE %d/%zu",
          state.current_lap,
          state.total_laps,
          state.active_gate_seq + 1,
          state.gates.size());
    }
    const float gh = 0.0175f;
    const float tw = ScreenSpaceHudBuilder::measure_vector_text_width_u(top_txt, gh, aspect);
    const Eigen::Vector2f pill_c(0.50f, 0.042f);
    ScreenSpaceHudBuilder::emit_chamfered_pill_uv(
        out_hud,
        pill_c,
        0.5f * tw + 0.022f,
        0.0185f,
        aspect,
        hud_mat.chassis_rgba(0.84f),
        active_mat.accent_rgba(0.55f),
        0.0016f);
    ScreenSpaceHudBuilder::emit_vector_text_uv(
        out_hud, pill_c, top_txt, gh, aspect, hud_mat.core_rgba(0.95f), 0.5f, true);
  }

  // 2. Peripheral Next-Gate Directional Guidance Arc (only fades in when target gate is > 26 deg off-boresight!)
  if (state.phase == RaceLifecyclePhase::kRacing && !state.gates.empty()) {
    const int idx = std::clamp(state.active_gate_seq, 0, static_cast<int>(state.gates.size()) - 1);
    const Eigen::Vector3d p_gate_enu = state.gates[static_cast<std::size_t>(idx)].T_world_gate_enu.translation();
    const Eigen::Vector3d p_rdf = T_world_ego_cam.inverse() * p_gate_enu;
    const double range_m = p_rdf.norm();
    if (range_m > 1.2) {
      const double cos_b = std::clamp(p_rdf.z() / range_m, -1.0, 1.0);
      const float boresight_deg =
          static_cast<float>(std::acos(cos_b) * (180.0 / std::numbers::pi));
      const float guide_alpha = curves::smoothstep(24.0f, 44.0f, boresight_deg);
      if (guide_alpha > 0.02f) {
        Eigen::Vector2f dir_xy(static_cast<float>(p_rdf.x()), static_cast<float>(p_rdf.y()));
        if (dir_xy.squaredNorm() < 1e-6f) dir_xy = Eigen::Vector2f(1.0f, 0.0f);
        dir_xy.normalize();
        const float clock_ang = std::atan2(dir_xy.x(), -dir_xy.y());

        DualPolarityMaterial gm = active_mat;
        gm.core_alpha *= 0.88f * guide_alpha;
        gm.corona_alpha *= 0.78f * guide_alpha;
        gm.chassis_alpha *= 0.75f * guide_alpha;

        // Subtle peripheral compass arc at r_v = 0.34 (well outside foveal flight cone)
        ScreenSpaceHudBuilder::emit_circular_arc_uv(
            out_hud,
            Eigen::Vector2f(0.5f, 0.5f),
            0.355f,
            aspect,
            clock_ang - 0.16f,
            clock_ang + 0.16f,
            12,
            0.0020f,
            gm.core_rgba(),
            gm.corona_rgba());
        const Eigen::Vector2f chev_uv(
            0.5f + (0.378f / aspect) * dir_xy.x(),
            0.5f + 0.378f * dir_xy.y());
        ScreenSpaceHudBuilder::emit_chevron_uv(
            out_hud, chev_uv, dir_xy, aspect, 0.016f, 0.014f, 0.0020f, gm);
      }
    }
  }

  // 3. Transient Split / Lap / Personal-Best Feedback Toast (0.0 .. 1.85 s after portal crossing)
  if (state.last_traversal.has_value()) {
    const auto& ev = *state.last_traversal;
    if (t_exp_mid_us >= ev.t_cross_exp_us) {
      const float age_s = static_cast<float>(t_exp_mid_us - ev.t_cross_exp_us) * 1e-6f;
      if (age_s <= 1.85f) {
        const float slide_in = curves::ease_out_cubic(std::min(1.0f, age_s / 0.16f));
        const float fade_out = 1.0f - curves::smoothstep(1.25f, 1.85f, age_s);
        const float env = slide_in * fade_out;

        SemanticTokenId tok = SemanticTokenId::kRaceGateCleared;
        if (ev.is_personal_best) {
          tok = SemanticTokenId::kRacePersonalBest;
        } else if (ev.has_split_delta && ev.split_delta_s > 0.02f) {
          tok = SemanticTokenId::kRaceGateUpcoming;  // Amber for +delta behind pace
        }
        const DualPolarityMaterial sm =
            lookup_semantic_material(tok, style.exposure_profile, env);

        char split_txt[64]{};
        if (ev.completed_lap) {
          std::snprintf(
              split_txt,
              sizeof(split_txt),
              "LAP %d  %.2fs%s",
              ev.completed_lap_number,
              ev.completed_lap_time_s,
              ev.is_personal_best ? "  PB!" : "");
        } else if (ev.has_split_delta) {
          std::snprintf(
              split_txt,
              sizeof(split_txt),
              "SPLIT %+.3fs%s",
              ev.split_delta_s,
              ev.is_personal_best ? "  PB" : "");
        } else {
          std::snprintf(split_txt, sizeof(split_txt), "GATE %d  %.1fm/s", ev.gate_seq + 1, ev.crossing_speed_mps);
        }

        const float gh = 0.0185f;
        const float tw = ScreenSpaceHudBuilder::measure_vector_text_width_u(split_txt, gh, aspect);
        const Eigen::Vector2f toast_uv(0.50f, 0.098f - 0.010f * (1.0f - slide_in));
        ScreenSpaceHudBuilder::emit_chamfered_pill_uv(
            out_hud,
            toast_uv,
            0.5f * tw + 0.020f,
            0.018f,
            aspect,
            sm.chassis_rgba(0.82f),
            sm.core_rgba(0.75f),
            0.0016f);
        ScreenSpaceHudBuilder::emit_vector_text_uv(
            out_hud, toast_uv, split_txt, gh, aspect, sm.core_rgba(0.98f), 0.5f, true);

        // Subtle peripheral emerald/gold edge shimmer during first 0.28 s of gate clear!
        if (age_s < 0.28f) {
          const float pulse = curves::impulse_attack_decay(age_s, 0.04f, 0.09f);
          ScreenSpaceHudBuilder::emit_peripheral_edge_pulse_uv(
              out_hud, aspect, 0.032f, sm.accent_rgba(0.24f * pulse), false);
        }
      }
    }
  }
}

}  // namespace

std::string_view gate_visual_variant_to_string(GateVisualVariant v) noexcept {
  switch (v) {
    case GateVisualVariant::kPrecisionAperture:
      return "precision_aperture";
    case GateVisualVariant::kDiveHalo:
      return "dive_halo";
    case GateVisualVariant::kStartFinishGantry:
      return "start_finish_gantry";
    case GateVisualVariant::kAeroPylon:
    default:
      return "aero_pylon";
  }
}

GateVisualVariant gate_visual_variant_from_string(std::string_view s) noexcept {
  if (s == "precision_aperture" || s == "aperture") {
    return GateVisualVariant::kPrecisionAperture;
  }
  if (s == "dive_halo" || s == "dive_ring" || s == "halo") {
    return GateVisualVariant::kDiveHalo;
  }
  if (s == "start_finish_gantry" || s == "start_arch" || s == "gantry") {
    return GateVisualVariant::kStartFinishGantry;
  }
  return GateVisualVariant::kAeroPylon;
}

void RaceVisualEffectSystem::emit_single_gate(
    const Sophus::SE3d& T_world_ego_cam,
    std::uint64_t t_exp_mid_us,
    const RaceGateNode& gate,
    GateVisualVariant variant,
    const DualPolarityMaterial& blended_mat,
    float active_focus_01,
    float corner_snap_expand_m,
    bool is_countdown,
    float countdown_remaining_s,
    float go_shutter_open_01,
    const RaceVisualStyleConfig& style,
    WorldlockRenderBatch& out_batch,
    float hdr_power_override) {
  float sy = 1.0f, sz = 1.0f, z_shift = 0.0f, anim_corner = 0.0f, em_gain = 1.0f;
  const Sophus::SE3d T_vis = evaluate_gate_visual_pose(
      gate, t_exp_mid_us, sy, sz, z_shift, anim_corner, em_gain);

  const Eigen::Vector3d cam_pos = T_world_ego_cam.translation();
  const Eigen::Vector3d cam_local = T_vis.inverse() * cam_pos;
  const bool wrong_way =
      style.show_wrong_way_warning && (active_focus_01 > 0.65f) && (cam_local.x() > 0.85);

  // Ambient exposure adaptation for dark anodized housing contrast & HDR emitter gain
  float housing_alpha = 0.91f;
  float hdr_env_scale = 1.00f;
  float spill_env_scale = 1.00f;
  switch (style.exposure_profile) {
    case AmbientExposureProfile::kBrightDaylightGlare:
      housing_alpha = 0.95f;
      hdr_env_scale = 1.12f;
      spill_env_scale = 0.92f;
      break;
    case AmbientExposureProfile::kTwilightHangar:
      housing_alpha = 0.88f;
      hdr_env_scale = 0.95f;
      spill_env_scale = 1.28f;
      break;
    case AmbientExposureProfile::kHighContrastCompetitive:
      housing_alpha = 0.94f;
      hdr_env_scale = 0.92f;
      spill_env_scale = 0.85f;
      break;
    case AmbientExposureProfile::kStandardOutdoor:
    default:
      break;
  }

  // Resolve electrical HDR power tier:
  //   Dormant ~ 0.11 (powered-down dark hardware, zero bloom)
  //   Upcoming ~ 0.86 (crisp regulated standby filament, sub-bloom)
  //   Active ~ 3.90 (blazing white-hot incandescent core + Dual-Kawase optical bloom + ground spill)
  float base_hdr_power = hdr_power_override;
  if (base_hdr_power < 0.0f) {
    if (active_focus_01 <= 0.35f) {
      const float u = std::clamp(active_focus_01 / 0.35f, 0.0f, 1.0f);
      base_hdr_power = 0.11f + (0.86f - 0.11f) * u;
    } else {
      const float u = std::clamp((active_focus_01 - 0.35f) / 0.65f, 0.0f, 1.0f);
      base_hdr_power = 0.86f + (3.90f - 0.86f) * u;
    }
  }
  const float hdr_power = base_hdr_power * em_gain * hdr_env_scale;

  Eigen::Vector3f neon_hue =
      style.intensity_driven_gate_states ? style.gate_neon_hue_rgb : blended_mat.accent_rgb;
  if (wrong_way) {
    neon_hue = Eigen::Vector3f(1.00f, 0.14f, 0.22f);
  }
  // Ensure dominant hue channel is normalized to 1.0 so `hdr_power` directly controls peak radiance
  const float hue_peak = std::max({neon_hue.x(), neon_hue.y(), neon_hue.z(), 1e-3f});
  neon_hue /= hue_peak;

  DualPolarityMaterial mat = DualPolarityMaterial::from_accent_rgb(neon_hue)
                                 .adapted(style.exposure_profile);
  mat.core_rgb = neon_hue * std::max(0.18f, hdr_power);
  mat.chassis_rgb = Eigen::Vector3f(0.022f, 0.027f, 0.036f);
  mat.chassis_alpha = housing_alpha;

  const float hw = gate.half_width_m * sy;
  const float hh = gate.half_height_m * sz;
  const float yl = -hw;
  const float yr = +hw;
  const float zb = -hh + z_shift;
  const float zt = +hh + z_shift;
  const double t_sec = static_cast<double>(t_exp_mid_us) * 1e-6;

  const Eigen::Matrix3f R = T_vis.so3().matrix().cast<float>();
  const Eigen::Vector3f t = T_vis.translation().cast<float>();
  auto xf = [&](float x, float y, float z) -> Eigen::Vector3f {
    return R * Eigen::Vector3f(x, y, z) + t;
  };

  auto& opaque = out_batch.opaque_tris_enu;
  auto& quads = out_batch.translucent_quads_enu;
  const Eigen::Vector3f ax_x = R * Eigen::Vector3f::UnitX();
  const Eigen::Vector3f ax_y = R * Eigen::Vector3f::UnitY();
  const Eigen::Vector3f ax_z = R * Eigen::Vector3f::UnitZ();

  // Pure-additive ground light spill directly beneath energized gates (anchors spatial depth & contact!)
  if (style.show_ground_light_spill && hdr_power > 0.22f) {
    const Eigen::Vector3f base_center_enu = xf(0.0f, 0.0f, zb);
    const float ground_z =
        gate.grounded ? (base_center_enu.z() + 0.022f) : (gate.ground_elevation_enu_m + 0.022f);
    const float h_ag =
        gate.grounded ? 0.0f : std::max(0.0f, base_center_enu.z() - gate.ground_elevation_enu_m);
    const float inv_sq = 1.0f / (1.0f + 0.34f * h_ag * h_ag);
    const float spread = 1.0f + 0.42f * h_ag;

    const float pwr_norm = std::clamp((hdr_power - 0.18f) / 3.70f, 0.0f, 1.45f);
    const float spill_peak = 0.38f * pwr_norm * inv_sq * spill_env_scale;

    Eigen::Vector3f horiz_y(ax_y.x(), ax_y.y(), 0.0f);
    if (horiz_y.squaredNorm() < 1e-5f) horiz_y = Eigen::Vector3f::UnitY();
    horiz_y.normalize();
    Eigen::Vector3f horiz_x(-horiz_y.y(), horiz_y.x(), 0.0f);

    const Eigen::Vector3f pool_c(base_center_enu.x(), base_center_enu.y(), ground_z);
    emit_planar_ground_light_spill_enu(
        cam_pos,
        pool_c,
        horiz_y,
        horiz_x,
        (hw * 1.32f) * spread,
        (1.35f) * spread,
        neon_hue,
        spill_peak,
        quads,
        28);

    // Concentrated bright contact pools directly under left/right grounded corner housings
    if (gate.grounded && spill_peak > 0.03f) {
      for (float y_post : {yl, yr}) {
        const Eigen::Vector3f post_xy = xf(0.0f, y_post, zb);
        emit_planar_ground_light_spill_enu(
            cam_pos,
            Eigen::Vector3f(post_xy.x(), post_xy.y(), ground_z + 0.003f),
            horiz_y,
            horiz_x,
            0.72f,
            0.68f,
            neon_hue,
            0.48f * spill_peak,
            quads,
            18);
      }
    }
  }

  if (variant == GateVisualVariant::kDiveHalo) {
    // 32-segment watertight matte-black anodized turbine cowl + 360-deg recessed HDR neon channel
    const Eigen::Vector3f center = xf(0.0f, 0.0f, 0.5f * (zb + zt));
    constexpr int kSegs = 32;
    for (int i = 0; i < kSegs; ++i) {
      const float a0 = 2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i) / kSegs);
      const float a1 = 2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i + 1) / kSegs);
      const Eigen::Vector3f p0(0.0f, hw * std::cos(a0), hh * std::sin(a0) + z_shift);
      const Eigen::Vector3f p1(0.0f, hw * std::cos(a1), hh * std::sin(a1) + z_shift);
      const Eigen::Vector3f in0(0.0f, -std::cos(a0), -std::sin(a0));
      const Eigen::Vector3f in1(0.0f, -std::cos(a1), -std::sin(a1));
      emit_mitered_neon_cowl_segment_enu(
          T_vis, cam_pos, p0, p1, in0, in1, Eigen::Vector3f::UnitX(),
          0.132f, 0.185f, neon_hue, hdr_power, hdr_power, housing_alpha, false, false, opaque);
    }

    // Subtle fore & aft depth-tunnel laser alignment rings + 4 rotating Vernier turbine ticks when energized
    if (active_focus_01 > 0.25f) {
      DualPolarityMaterial guide_m = mat;
      guide_m.core_rgb = neon_hue * (0.45f * hdr_power);
      guide_m.core_alpha = 0.52f * active_focus_01;
      guide_m.corona_alpha = 0.28f * active_focus_01;
      emit_dual_polarity_arc_ring_3d(
          cam_pos, center - 0.30f * ax_x, ax_y, ax_z, hw * 1.04f, hh * 1.04f, 0.009f, 0.024f,
          0.0f, 2.0f * static_cast<float>(std::numbers::pi), 28, guide_m, quads, false);

      const float spin = static_cast<float>(t_sec * 0.85);
      DualPolarityMaterial tick_m = mat;
      tick_m.core_rgb = neon_hue * (0.85f * hdr_power);
      for (int k = 0; k < 4; ++k) {
        const float ang = spin + static_cast<float>(k) * 0.5f * static_cast<float>(std::numbers::pi);
        const Eigen::Vector3f dir = std::cos(ang) * ax_y + std::sin(ang) * ax_z;
        emit_feathered_filament_3d(
            cam_pos,
            center + (hw - 0.22f) * dir,
            center + (hw - 0.03f) * dir,
            0.012f,
            0.030f,
            tick_m,
            quads,
            false,
            -0.008f);
      }
    }
    return;
  }

  if (variant == GateVisualVariant::kPrecisionAperture) {
    // Architectural Matte-Black Anodized 45-Deg Mitered Corner Cowls + Recessed HDR Neon Channels
    // + Thin Continuous Mid-Span Optical Laser Aperture Bridge
    const float ce = anim_corner + corner_snap_expand_m;
    const float arm_y = std::min(0.92f, 0.50f * hw);
    const float arm_z = std::min(0.88f, 0.50f * hh);
    const float cowl_w = 0.132f;
    const float cowl_hd = 0.190f;  // 38 cm deep directional anodized tunnel hood for crisp yaw/pitch cues!

    struct CornerSpec {
      float y_c;
      float z_c;
      float dir_y;  // Direction from corner inward along Y (+1 on left, -1 on right)
      float dir_z;  // Direction from corner inward along Z (-1 on top, +1 on bottom)
    };
    const float zb_c = gate.grounded ? zb : (zb - ce);
    const std::array<CornerSpec, 4> corners = {{
        {yl - ce, zt + ce, +1.0f, -1.0f},  // Top-Left
        {yr + ce, zt + ce, -1.0f, -1.0f},  // Top-Right
        {yl - ce, zb_c, +1.0f, +1.0f},     // Bottom-Left
        {yr + ce, zb_c, -1.0f, +1.0f},     // Bottom-Right
    }};

    const float pwr_corner = 1.10f * hdr_power;
    const float pwr_tip = 0.84f * hdr_power;

    for (const auto& c : corners) {
      const Eigen::Vector3f p_corner(0.0f, c.y_c, c.z_c);
      const Eigen::Vector3f p_y_tip(0.0f, c.y_c + c.dir_y * arm_y, c.z_c);
      const Eigen::Vector3f p_z_tip(0.0f, c.y_c, c.z_c + c.dir_z * arm_z);

      // Exact 45-deg miter vector at the 90-deg corner welds both U-channels & recessed neon troughs!
      const Eigen::Vector3f miter_corner(0.0f, c.dir_y, c.dir_z);
      const Eigen::Vector3f in_horiz(0.0f, 0.0f, c.dir_z);
      const Eigen::Vector3f in_vert(0.0f, c.dir_y, 0.0f);

      // Horizontal corner shroud arm
      emit_mitered_neon_cowl_segment_enu(
          T_vis, cam_pos, p_corner, p_y_tip, miter_corner, in_horiz, Eigen::Vector3f::UnitX(),
          cowl_w, cowl_hd, neon_hue, pwr_corner, pwr_tip, housing_alpha, false, true, opaque);

      // Vertical corner shroud arm
      emit_mitered_neon_cowl_segment_enu(
          T_vis, cam_pos, p_corner, p_z_tip, miter_corner, in_vert, Eigen::Vector3f::UnitX(),
          cowl_w, cowl_hd, neon_hue, pwr_corner, pwr_tip, housing_alpha, false, true, opaque);
    }

    // Thin precision optical laser filament bridging the open mid-spans between the 4 corner cowls
    DualPolarityMaterial bridge_m = mat;
    const float bridge_pwr = (hdr_power > 1.2f) ? (0.62f * hdr_power) : (0.42f * hdr_power);
    bridge_m.core_rgb = neon_hue * std::max(0.08f, bridge_pwr);
    bridge_m.core_alpha = std::clamp(0.32f + 0.64f * active_focus_01, 0.25f, 0.96f);
    bridge_m.corona_alpha = 0.28f * active_focus_01;
    bridge_m.chassis_alpha = 0.65f * housing_alpha;

    const float y_span_l = (yl - ce) + arm_y;
    const float y_span_r = (yr + ce) - arm_y;
    const float z_span_b = zb_c + arm_z;
    const float z_span_t = (zt + ce) - arm_z;
    if (y_span_r > y_span_l + 0.04f) {
      emit_feathered_filament_3d(
          cam_pos, xf(-0.04f, y_span_l, zt + ce), xf(-0.04f, y_span_r, zt + ce),
          0.011f, 0.032f, bridge_m, quads, true);
      emit_feathered_filament_3d(
          cam_pos, xf(-0.04f, y_span_l, zb_c), xf(-0.04f, y_span_r, zb_c),
          0.011f, 0.032f, bridge_m, quads, true);
    }
    if (z_span_t > z_span_b + 0.04f) {
      emit_feathered_filament_3d(
          cam_pos, xf(-0.04f, yl - ce, z_span_b), xf(-0.04f, yl - ce, z_span_t),
          0.011f, 0.032f, bridge_m, quads, true);
      emit_feathered_filament_3d(
          cam_pos, xf(-0.04f, yr + ce, z_span_b), xf(-0.04f, yr + ce, z_span_t),
          0.011f, 0.032f, bridge_m, quads, true);
    }

    if (wrong_way) {
      emit_feathered_filament_3d(
          cam_pos, xf(+cowl_hd + 0.03f, yl, zt - 0.48f), xf(+cowl_hd + 0.03f, yl + 0.48f, zt),
          0.018f, 0.048f, mat, quads, true, -0.01f);
      emit_feathered_filament_3d(
          cam_pos, xf(+cowl_hd + 0.03f, yr, zt - 0.48f), xf(+cowl_hd + 0.03f, yr - 0.48f, zt),
          0.018f, 0.048f, mat, quads, true, -0.01f);
    }

    if (style.show_portal_edge_membrane && active_focus_01 > 0.25f) {
      emit_portal_edge_curtain(T_vis, cam_pos, yl, yr, zb, zt, 0.12f, mat, active_focus_01 * 0.75f, quads);
    }
    return;
  }

  // Shared AeroPylon & StartFinishGantry Full-Perimeter 45-Deg Mitered Anodized Tunnel Collar:
  const float cowl_w = (variant == GateVisualVariant::kStartFinishGantry) ? 0.155f : 0.135f;
  const float cowl_hd = (variant == GateVisualVariant::kStartFinishGantry) ? 0.210f : 0.195f;
  const bool open_bottom = (variant == GateVisualVariant::kStartFinishGantry);

  const Eigen::Vector3f p_bl(0.0f, yl, zb);
  const Eigen::Vector3f p_tl(0.0f, yl, zt);
  const Eigen::Vector3f p_tr(0.0f, yr, zt);
  const Eigen::Vector3f p_br(0.0f, yr, zb);

  const Eigen::Vector3f m_tl(0.0f, +1.0f, -1.0f);
  const Eigen::Vector3f m_tr(0.0f, -1.0f, -1.0f);
  const Eigen::Vector3f m_bl = open_bottom ? Eigen::Vector3f(0.0f, +1.0f, 0.0f)
                                           : Eigen::Vector3f(0.0f, +1.0f, +1.0f);
  const Eigen::Vector3f m_br = open_bottom ? Eigen::Vector3f(0.0f, -1.0f, 0.0f)
                                           : Eigen::Vector3f(0.0f, -1.0f, +1.0f);

  // Left vertical cowl, Top header cowl, Right vertical cowl (+ Bottom sill on closed AeroPylon)
  emit_mitered_neon_cowl_segment_enu(
      T_vis, cam_pos, p_bl, p_tl, m_bl, m_tl, Eigen::Vector3f::UnitX(),
      cowl_w, cowl_hd, neon_hue, hdr_power * 0.96f, hdr_power * 1.05f, housing_alpha, open_bottom, false, opaque);
  emit_mitered_neon_cowl_segment_enu(
      T_vis, cam_pos, p_tl, p_tr, m_tl, m_tr, Eigen::Vector3f::UnitX(),
      cowl_w, cowl_hd, neon_hue, hdr_power * 1.05f, hdr_power * 1.05f, housing_alpha, false, false, opaque);
  emit_mitered_neon_cowl_segment_enu(
      T_vis, cam_pos, p_tr, p_br, m_tr, m_br, Eigen::Vector3f::UnitX(),
      cowl_w, cowl_hd, neon_hue, hdr_power * 1.05f, hdr_power * 0.96f, housing_alpha, false, open_bottom, opaque);
  if (!open_bottom) {
    emit_mitered_neon_cowl_segment_enu(
        T_vis, cam_pos, p_br, p_bl, m_br, m_bl, Eigen::Vector3f::UnitX(),
        cowl_w, cowl_hd, neon_hue, hdr_power * 0.96f, hdr_power * 0.96f, housing_alpha, false, false, opaque);
  }

  // Soft-feathered pure-additive inner aperture field on energized portals
  if (style.show_portal_edge_membrane && active_focus_01 > 0.25f) {
    emit_portal_edge_curtain(
        T_vis, cam_pos, yl, yr, zb, zt, 0.14f, mat, active_focus_01, quads);
  }

  // Ground anchor rings on terrain-mounted AeroPylon / Gantry gates
  if (gate.grounded) {
    emit_ground_anchor_pads(T_vis, cam_pos, yl - 0.5f * cowl_w, yr + 0.5f * cowl_w, zb, mat, active_focus_01, quads);
  }

  // Wrong-way hazard X-bars or active inward entry chevrons
  if (active_focus_01 > 0.35f) {
    if (wrong_way) {
      emit_feathered_filament_3d(
          cam_pos, xf(+cowl_hd + 0.04f, yl, zt - 0.48f),
          xf(+cowl_hd + 0.04f, yl + 0.48f, zt),
          0.020f, 0.055f, mat, quads, true, -0.01f);
      emit_feathered_filament_3d(
          cam_pos, xf(+cowl_hd + 0.04f, yr, zt - 0.48f),
          xf(+cowl_hd + 0.04f, yr - 0.48f, zt),
          0.020f, 0.055f, mat, quads, true, -0.01f);
    } else if (hdr_power > 1.5f) {
      const float pulse = 0.5f + 0.5f * static_cast<float>(std::sin(t_sec * 5.2));
      const float z_mid = 0.5f * (zb + zt);
      DualPolarityMaterial ch_m = mat;
      ch_m.core_rgb = neon_hue * (1.2f + 0.9f * pulse);
      ch_m.core_alpha = (0.65f + 0.35f * pulse) * active_focus_01;
      emit_swept_chevron_3d(
          cam_pos,
          xf(-cowl_hd - 0.02f, yl + 0.14f + 0.04f * pulse, z_mid),
          ax_y,
          ax_z,
          0.20f,
          0.15f,
          0.013f,
          ch_m,
          quads,
          false,
          -0.01f);
      emit_swept_chevron_3d(
          cam_pos,
          xf(-cowl_hd - 0.02f, yr - 0.14f - 0.04f * pulse, z_mid),
          -ax_y,
          ax_z,
          0.20f,
          0.15f,
          0.013f,
          ch_m,
          quads,
          false,
          -0.01f);
    }
  }

  // Start / Finish Gantry Anodized Light-Bar Crown & 5-Pod HDR F1 Countdown Array + Laser Shutter
  if (variant == GateVisualVariant::kStartFinishGantry) {
    const float crown_z = zt + 0.24f;
    // Matte-black anodized overhead light-bar shroud (minimal emitter gain = 0.08 so the 5 pods pop!)
    emit_mitered_neon_cowl_segment_enu(
        T_vis, cam_pos,
        Eigen::Vector3f(0.0f, yl - 0.22f, crown_z),
        Eigen::Vector3f(0.0f, yr + 0.22f, crown_z),
        Eigen::Vector3f(0.0f, 0.0f, -1.0f),
        Eigen::Vector3f(0.0f, 0.0f, -1.0f),
        Eigen::Vector3f::UnitX(),
        0.22f, 0.19f, neon_hue, 0.08f, 0.08f, housing_alpha, true, true, opaque);

    // 5-cell HDR F1 / Air-Race Gantry Light Pods recessed across the anodized crown
    DualPolarityMaterial red_pod =
        lookup_semantic_material(SemanticTokenId::kBattleLocked, style.exposure_profile);
    red_pod.core_rgb = Eigen::Vector3f(1.00f, 0.14f, 0.20f) * 3.80f;

    DualPolarityMaterial go_pod =
        lookup_semantic_material(SemanticTokenId::kRaceGateCleared, style.exposure_profile);
    go_pod.core_rgb = Eigen::Vector3f(0.12f, 1.00f, 0.46f) * 4.10f;

    DualPolarityMaterial off_pod =
        lookup_semantic_material(SemanticTokenId::kRaceGateDormant, style.exposure_profile, 0.45f);
    off_pod.core_rgb = Eigen::Vector3f(0.10f, 0.13f, 0.17f);

    const int lit_red_pods =
        is_countdown ? std::clamp(5 - static_cast<int>(std::floor(countdown_remaining_s)), 1, 5) : 0;

    for (int p = 0; p < 5; ++p) {
      const float py = (static_cast<float>(p) - 2.0f) * (0.32f * hw);
      const Eigen::Vector3f pod_pos = xf(-0.20f, py, crown_z + 0.11f);
      DualPolarityMaterial pm = off_pod;
      if (is_countdown) {
        if (p < lit_red_pods) pm = red_pod;
      } else if (go_shutter_open_01 < 0.98f) {
        pm = go_pod;
      } else {
        pm = ((p % 2) == 0) ? mat : off_pod;
      }
      emit_dual_polarity_arc_ring_3d(
          cam_pos,
          pod_pos,
          ax_y,
          ax_z,
          0.11f,
          0.11f,
          0.026f,
          0.058f,
          0.0f,
          2.0f * static_cast<float>(std::numbers::pi),
          16,
          pm,
          quads,
          true,
          -0.012f);
    }

    // Virtual HDR Laser Start Hold Bars: closed across aperture during countdown, parting smoothly on GO!
    const float shutter_closed = is_countdown ? 1.0f : std::max(0.0f, 1.0f - go_shutter_open_01);
    if (shutter_closed > 0.02f) {
      DualPolarityMaterial hold_m =
          is_countdown
              ? lookup_semantic_material(
                    SemanticTokenId::kBattleLocked, style.exposure_profile, 0.85f * shutter_closed)
              : lookup_semantic_material(
                    SemanticTokenId::kRaceGateCleared, style.exposure_profile, 0.90f * shutter_closed);
      hold_m.core_rgb = (is_countdown ? Eigen::Vector3f(1.00f, 0.22f, 0.16f)
                                      : Eigen::Vector3f(0.14f, 1.00f, 0.48f)) *
                        (2.8f * shutter_closed);
      const float span_half = 0.5f * (yr - yl) * shutter_closed;
      for (int b = 1; b <= 3; ++b) {
        const float bz = zb + (zt - zb) * (static_cast<float>(b) / 4.0f);
        emit_feathered_filament_3d(
            cam_pos, xf(0.0f, yl, bz), xf(0.0f, yl + span_half, bz),
            0.014f, 0.042f, hold_m, quads, false, -0.008f);
        emit_feathered_filament_3d(
            cam_pos, xf(0.0f, yr, bz), xf(0.0f, yr - span_half, bz),
            0.014f, 0.042f, hold_m, quads, false, -0.008f);
      }
    }
  }
}

void RaceVisualEffectSystem::emit_course_effects(
    const Sophus::SE3d& T_world_ego_cam,
    const KannalaBrandtIntrinsics& intrinsics,
    std::uint64_t t_exp_mid_us,
    const RaceCourseGameplayState& state,
    const RaceVisualStyleConfig& style,
    WorldlockRenderBatch& out_batch) {
  const Eigen::Vector3d cam_pos = T_world_ego_cam.translation();
  const auto prof = style.exposure_profile;

  // Staging / Navigation to Next Race Pad
  if (state.phase == RaceLifecyclePhase::kStagingToStart) {
    const DualPolarityMaterial stage_m =
        lookup_semantic_material(SemanticTokenId::kSpatialWaypoint, prof);
    const Eigen::Vector3f pad_f = state.staging_zone_enu_m.cast<float>();
    emit_vertical_light_pillar_enu(
        cam_pos, pad_f, 1.35f, 0.45f, 14.0f, stage_m, out_batch.translucent_quads_enu);
    emit_dual_polarity_arc_ring_3d(
        cam_pos, pad_f + Eigen::Vector3f(0.0f, 0.0f, 0.06f),
        Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
        1.55f, 1.55f, 0.024f, 0.070f,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 32, stage_m,
        out_batch.translucent_quads_enu, true);

    const double dist_pad = (state.staging_zone_enu_m - cam_pos).norm();
    char lbl[64]{};
    std::snprintf(lbl, sizeof(lbl), "%s  %.0fm", state.staging_label.c_str(), dist_pad);
    const float gh = curves::angular_clamped_world_size(dist_pad, 0.015f, 0.18f, 1.10f);
    emit_world_billboard_label_3d(
        cam_pos, pad_f + Eigen::Vector3f(0.0f, 0.0f, 2.6f), lbl, gh, stage_m, true,
        out_batch.translucent_quads_enu);
  }

  const int num_gates = static_cast<int>(state.gates.size());
  if (num_gates == 0) return;

  if (style.show_racing_line_ribbon) {
    emit_speed_coded_racing_line(cam_pos, state.gates, prof, out_batch.translucent_quads_enu);
  }

  const int active_idx = ((state.active_gate_seq % num_gates) + num_gates) % num_gates;
  const int upcoming_idx = (active_idx + 1) % num_gates;

  float since_clear_s = 999.0f;
  int cleared_idx = -1;
  if (state.last_traversal.has_value() && t_exp_mid_us >= state.last_traversal->t_cross_exp_us) {
    since_clear_s =
        static_cast<float>(t_exp_mid_us - state.last_traversal->t_cross_exp_us) * 1e-6f;
    cleared_idx = state.last_traversal->gate_seq;
  }

  const bool is_countdown = (state.phase == RaceLifecyclePhase::kCountdown);
  float go_shutter_open_01 = 1.0f;
  if (!is_countdown && state.race_go_exp_us > 0 && t_exp_mid_us >= state.race_go_exp_us) {
    const float since_go_s = static_cast<float>(t_exp_mid_us - state.race_go_exp_us) * 1e-6f;
    go_shutter_open_01 = curves::ease_out_cubic(std::clamp(since_go_s / 0.55f, 0.0f, 1.0f));
  }

  const DualPolarityMaterial mat_active =
      lookup_semantic_material(SemanticTokenId::kRaceGateActive, prof);
  const DualPolarityMaterial mat_upcoming =
      lookup_semantic_material(SemanticTokenId::kRaceGateUpcoming, prof);
  const DualPolarityMaterial mat_dormant =
      lookup_semantic_material(SemanticTokenId::kRaceGateDormant, prof);
  const DualPolarityMaterial mat_cleared = lookup_semantic_material(
      (state.last_traversal.has_value() && state.last_traversal->is_personal_best)
          ? SemanticTokenId::kRacePersonalBest
          : SemanticTokenId::kRaceGateCleared,
      prof);

  for (int i = 0; i < num_gates; ++i) {
    const auto& gate = state.gates[static_cast<std::size_t>(i)];
    GateVisualVariant variant = style.standard_gate_variant;
    if (style.auto_promote_start_and_rings) {
      if (gate.is_start_finish) {
        variant = GateVisualVariant::kStartFinishGantry;
      } else if (gate.is_dive_ring) {
        variant = GateVisualVariant::kDiveHalo;
      }
    }

    // Continuous electrical power & material state transition across gate clears:
    //   Dormant (~0.11x dark standby) -> Upcoming (~0.86x regulated pilot filament) ->
    //   Active (~3.90x white-hot HDR bloom) -> Capacitor Flash (~5.50x) -> Exponential Power-Down!
    DualPolarityMaterial gate_mat = mat_dormant;
    float focus_01 = 0.0f;
    float hdr_power = 0.11f;
    float corner_snap_m = 0.0f;

    constexpr float kPowerDormant = 0.11f;
    constexpr float kPowerUpcoming = 0.86f;
    constexpr float kPowerActive = 3.90f;
    constexpr float kPowerDischargePeak = 5.50f;

    if (i == active_idx) {
      // Smooth 0.30 s power surge from Upcoming standby (0.86x) -> Active HDR overdrive (3.90x)
      const float surge = curves::ease_out_cubic(std::clamp(since_clear_s / 0.30f, 0.0f, 1.0f));
      gate_mat = lerp_material(mat_upcoming, mat_active, surge);
      focus_01 = 0.38f + 0.62f * surge;
      hdr_power = kPowerUpcoming + (kPowerActive - kPowerUpcoming) * surge;
      corner_snap_m =
          0.12f * (1.0f - curves::ease_out_snap(std::clamp(since_clear_s / 0.34f, 0.0f, 1.0f)));
    } else if (i == cleared_idx && since_clear_s < 0.82f) {
      // 0..0.08 s: Capacitor discharge spike (3.90x -> 5.50x); 0.08..0.82 s: Exponential power-down -> 0.11x!
      if (since_clear_s < 0.08f) {
        const float u = curves::ease_out_cubic(since_clear_s / 0.08f);
        gate_mat = lerp_material(mat_active, mat_cleared, u);
        focus_01 = 1.0f;
        hdr_power = kPowerActive + (kPowerDischargePeak - kPowerActive) * u;
      } else {
        const float cool = curves::smootherstep(0.08f, 0.82f, since_clear_s);
        const float decay = std::exp(-(since_clear_s - 0.08f) / 0.18f);
        gate_mat = lerp_material(mat_cleared, mat_dormant, cool);
        focus_01 = 1.0f - cool;
        hdr_power = kPowerDormant + (kPowerDischargePeak - kPowerDormant) * decay * (1.0f - cool);
      }
    } else if (i == upcoming_idx && num_gates > 1) {
      // Smooth 0.38 s standby energization from Dormant (0.11x) -> Upcoming regulated pilot (0.86x)
      const float prom = curves::ease_out_cubic(std::clamp(since_clear_s / 0.38f, 0.0f, 1.0f));
      gate_mat = lerp_material(mat_dormant, mat_upcoming, prom);
      focus_01 = 0.35f * prom;
      hdr_power = kPowerDormant + (kPowerUpcoming - kPowerDormant) * prom;
    }

    emit_single_gate(
        T_world_ego_cam,
        t_exp_mid_us,
        gate,
        variant,
        gate_mat,
        focus_01,
        corner_snap_m,
        is_countdown && (i == active_idx || gate.is_start_finish),
        state.countdown_remaining_s,
        go_shutter_open_01,
        style,
        out_batch,
        hdr_power);

    if (i == cleared_idx && state.last_traversal.has_value() && since_clear_s <= 0.85f) {
      emit_portal_traversal_shockwave(
          cam_pos, gate, *state.last_traversal, since_clear_s, style,
          out_batch.translucent_quads_enu);
    }
  }

  // Curved 3D exit-flow chevrons guiding out of Active Gate N toward Upcoming Gate N+1
  if (style.show_exit_flow_chevrons && num_gates >= 2 &&
      state.phase == RaceLifecyclePhase::kRacing) {
    const float surge = std::max(0.0f, 1.0f - since_clear_s / 0.55f);
    emit_exit_handoff_chevrons(
        cam_pos,
        t_exp_mid_us,
        state.gates[static_cast<std::size_t>(active_idx)],
        state.gates[static_cast<std::size_t>(upcoming_idx)],
        surge,
        style,
        out_batch.translucent_quads_enu);
  }

  emit_race_screen_space_hud(
      T_world_ego_cam, intrinsics, t_exp_mid_us, state, style, out_batch.screen_hud_tris_uv);
}

}  // namespace ar_fpv::visual_design
