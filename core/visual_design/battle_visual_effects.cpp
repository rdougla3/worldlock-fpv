#include "ar_fpv/visual_design/battle_visual_effects.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>

namespace ar_fpv::visual_design {

void BattleTacticalSeekerOverlayEffect::emit_quads(
    const PeerOverlayFrameContext& ctx,
    std::span<const ResolvedPeerTargetView> peers,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  if (ctx.config == nullptr || !ctx.config->enabled) return;
  if (ctx.gameplay != nullptr && !ctx.gameplay->effects_enabled) return;

  const bool resource_ready =
      (ctx.gameplay == nullptr) ? true : ctx.gameplay->can_activate_lock_ability();
  const Eigen::Vector3d cam_pos = ctx.T_world_ego_cam.translation();
  const double t_sec = static_cast<double>(ctx.t_exp_mid_us) * 1e-6;
  const auto prof = style_.exposure_profile;

  for (const auto& peer : peers) {
    if (!peer.pose_available || peer.directive == nullptr) continue;
    const auto& dir = *peer.directive;
    if (!dir.targetable || dir.lock_state == PeerLockVisualState::kNone) continue;

    PeerLockVisualState eff_state = dir.lock_state;
    if (!resource_ready) {
      if (ctx.gameplay != nullptr && ctx.gameplay->ability_trigger_active &&
          eff_state != PeerLockVisualState::kCandidate) {
        eff_state = PeerLockVisualState::kDepletedOrCooldown;
      } else {
        continue;
      }
    }
    if (peer.occluded_by_static_mesh && eff_state != PeerLockVisualState::kOccludedHold) {
      continue;
    }

    Eigen::Vector3f right, up;
    double r_head = 0.0;
    compute_camera_billboard_axes_enu(cam_pos, peer.fused_com_enu_m, right, up, &r_head);
    if (r_head <= 0.55) continue;

    const Eigen::Vector3f center = peer.fused_com_enu_m.cast<float>();
    const float prog = curves::clamp01(dir.lock_progress_01);
    const float min_r = static_cast<float>(ctx.config->quad_half_span_m) * 1.25f;
    const float base_r = std::max(min_r, static_cast<float>(r_head) * 0.025f);
    const float stroke_core = std::max(0.007f, 0.036f * base_r);
    const float stroke_cor = stroke_core * 2.4f;

    if (eff_state == PeerLockVisualState::kCandidate) {
      const DualPolarityMaterial cm =
          lookup_semantic_material(SemanticTokenId::kBattleCandidate, prof, 0.72f);
      // 4 subtle 45-deg Vernier candidate ticks
      const float r_cand = base_r * 1.42f;
      for (int k = 0; k < 4; ++k) {
        const float ang =
            (0.25f + 0.5f * static_cast<float>(k)) * static_cast<float>(std::numbers::pi);
        const Eigen::Vector3f d = std::cos(ang) * right + std::sin(ang) * up;
        emit_feathered_filament_3d(
            cam_pos, center + (r_cand * 0.84f) * d, center + r_cand * d,
            stroke_core * 0.8f, stroke_cor * 0.8f, cm, out_quads, true, -0.012f);
      }
      continue;
    }

    if (eff_state == PeerLockVisualState::kDepletedOrCooldown) {
      const DualPolarityMaterial dm =
          lookup_semantic_material(SemanticTokenId::kBattleDepleted, prof, 0.78f);
      emit_dual_polarity_arc_ring_3d(
          cam_pos, center, right, up, base_r * 1.25f, base_r * 1.25f,
          stroke_core * 0.8f, stroke_cor * 0.8f, 0.3f, 2.5f, 12, dm, out_quads, true, -0.012f);
      emit_dual_polarity_arc_ring_3d(
          cam_pos, center, right, up, base_r * 1.25f, base_r * 1.25f,
          stroke_core * 0.8f, stroke_cor * 0.8f, 3.44f, 5.64f, 12, dm, out_quads, true, -0.012f);
      const float gh = curves::angular_clamped_world_size(r_head, 0.010f, 0.10f, 0.65f);
      emit_world_billboard_label_3d(
          cam_pos, center - (base_r * 1.55f + gh) * up, "RELOAD", gh, dm, true, out_quads, -0.02f);
      continue;
    }

    if (eff_state == PeerLockVisualState::kOccludedHold) {
      // Muted amber dashed memory ring indicating line-of-sight occluded hold window
      const DualPolarityMaterial hm =
          lookup_semantic_material(SemanticTokenId::kBattleAcquiring, prof, 0.50f);
      for (int s = 0; s < 8; ++s) {
        const float a0 = (2.0f * static_cast<float>(std::numbers::pi) * s) / 8.0f;
        const float a1 = a0 + 0.42f;
        emit_dual_polarity_arc_ring_3d(
            cam_pos, center, right, up, base_r * 1.18f, base_r * 1.18f,
            stroke_core * 0.85f, stroke_cor * 0.85f, a0, a1, 4, hm, out_quads, false, -0.012f);
      }
      continue;
    }

    // Active Acquisition (`kAcquiring`) & Full Lock (`kLocked`):
    const bool is_locked = (eff_state == PeerLockVisualState::kLocked);
    const float snap = is_locked ? 1.0f : curves::ease_out_snap(prog);
    const float pulse = is_locked ? (0.5f + 0.5f * static_cast<float>(std::sin(t_sec * 18.0))) : 0.0f;

    const DualPolarityMaterial acq_m =
        lookup_semantic_material(SemanticTokenId::kBattleAcquiring, prof);
    const DualPolarityMaterial lck_m =
        lookup_semantic_material(SemanticTokenId::kBattleLocked, prof);
    DualPolarityMaterial active_m = is_locked ? lck_m : lerp_material(acq_m, lck_m, prog * 0.55f);

    // 1. Outer 360-deg clockwise circular lock progress gauge + dim track groove
    const float gauge_r = base_r * (1.38f - 0.24f * snap);
    if (!is_locked) {
      DualPolarityMaterial track_m = active_m;
      track_m.core_alpha *= 0.22f;
      track_m.corona_alpha *= 0.16f;
      track_m.chassis_alpha *= 0.35f;
      emit_dual_polarity_arc_ring_3d(
          cam_pos, center, right, up, gauge_r, gauge_r,
          stroke_core * 0.65f, stroke_cor * 0.65f,
          0.0f, 2.0f * static_cast<float>(std::numbers::pi), 28, track_m, out_quads, false, -0.011f);
    }
    const float sweep_end =
        0.5f * static_cast<float>(std::numbers::pi) -
        (is_locked ? 2.0f : std::max(0.05f, prog * 2.0f)) * static_cast<float>(std::numbers::pi);
    emit_dual_polarity_arc_ring_3d(
        cam_pos, center, right, up, gauge_r, gauge_r,
        stroke_core, stroke_cor,
        0.5f * static_cast<float>(std::numbers::pi), sweep_end, 28, active_m, out_quads, true, -0.014f);

    // 2. Four Rotating & Inward-Converging Seeker Chevrons / L-Brackets
    const float rot_rad = is_locked ? 0.0f : ((1.0f - prog) * 0.785398f);
    const float bracket_r = base_r * (is_locked ? (0.94f + 0.05f * pulse) : (1.58f - 0.60f * snap));
    const float arm_len = 0.42f * bracket_r;
    const float cr = std::cos(rot_rad), sr = std::sin(rot_rad);
    auto to_world = [&](float x, float y) -> Eigen::Vector3f {
      const float rx = cr * x - sr * y;
      const float ry = sr * x + cr * y;
      return center + rx * right + ry * up;
    };

    static constexpr float kSigns[4][2] = {{+1, +1}, {-1, +1}, {-1, -1}, {+1, -1}};
    for (const auto& sg : kSigns) {
      const float cx = sg[0] * bracket_r;
      const float cy = sg[1] * bracket_r;
      const Eigen::Vector3f p_corner = to_world(cx, cy);
      const Eigen::Vector3f p_h = to_world(cx - sg[0] * arm_len, cy);
      const Eigen::Vector3f p_v = to_world(cx, cy - sg[1] * arm_len);
      emit_feathered_filament_3d(
          cam_pos, p_corner, p_h, stroke_core * 1.1f, stroke_cor * 1.1f, active_m, out_quads, true, -0.016f);
      emit_feathered_filament_3d(
          cam_pos, p_corner, p_v, stroke_core * 1.1f, stroke_cor * 1.1f, active_m, out_quads, true, -0.016f);
    }

    // 3. Full-Lock Center Diamond Pip + 3D Velocity Lead-Prediction Reticle!
    if (is_locked) {
      const float pip_r = 0.22f * base_r;
      emit_dual_polarity_arc_ring_3d(
          cam_pos, center, right, up, pip_r, pip_r,
          stroke_core * 0.9f, stroke_cor * 0.9f,
          0.0f, 2.0f * static_cast<float>(std::numbers::pi), 4, active_m, out_quads, false, -0.018f);

      if (style_.show_lead_prediction_pip && projectile_speed_mps_ > 5.0f) {
        const double speed_peer = peer.velocity_enu_mps.norm();
        if (speed_peer > 1.5) {
          const double tof_s = std::clamp(r_head / static_cast<double>(projectile_speed_mps_), 0.04, 0.85);
          const Eigen::Vector3f lead_pos =
              (peer.fused_com_enu_m + peer.velocity_enu_mps * tof_s).cast<float>();
          DualPolarityMaterial lead_m = active_m;
          lead_m.core_alpha *= 0.78f;
          lead_m.corona_alpha *= 0.65f;
          // Subtle dashed connector line + small lead circle pip
          const Eigen::Vector3f mid_l = 0.5f * (center + lead_pos);
          emit_feathered_filament_3d(
              cam_pos, center + 0.25f * (lead_pos - center), mid_l,
              stroke_core * 0.55f, stroke_cor * 0.55f, lead_m, out_quads, false, -0.015f);
          emit_feathered_filament_3d(
              cam_pos, center + 0.65f * (lead_pos - center), center + 0.88f * (lead_pos - center),
              stroke_core * 0.55f, stroke_cor * 0.55f, lead_m, out_quads, false, -0.015f);
          emit_dual_polarity_arc_ring_3d(
              cam_pos, lead_pos, right, up, 0.20f * base_r, 0.20f * base_r,
              stroke_core * 0.8f, stroke_cor * 0.8f,
              0.0f, 2.0f * static_cast<float>(std::numbers::pi), 14, lead_m, out_quads, true, -0.019f);
        }
      }
    }

    // 4. Compact Seeker Status Tag below reticle (`ACQ 64%` -> `LOCKED`)
    char status_txt[32]{};
    if (is_locked) {
      std::snprintf(status_txt, sizeof(status_txt), "LOCKED  %.0fm", r_head);
    } else {
      std::snprintf(status_txt, sizeof(status_txt), "ACQ %d%%", static_cast<int>(std::lround(prog * 100.0f)));
    }
    const float gh = curves::angular_clamped_world_size(r_head, 0.0105f, 0.10f, 0.68f);
    emit_world_billboard_label_3d(
        cam_pos, center - (gauge_r * 1.15f + 0.9f * gh) * up, status_txt, gh, active_m, true,
        out_quads, -0.022f);
  }
}

void BattleVisualEffectSystem::emit_sonar_xray_reveal(
    const Sophus::SE3d& T_world_ego_cam,
    std::uint64_t t_exp_mid_us,
    std::span<const ResolvedPeerTargetView> peers,
    const BattleVisualGameplayState& state,
    const BattleVisualStyleConfig& style,
    WorldlockRenderBatch& out_batch) {
  if (!state.sonar_reveal_active || t_exp_mid_us < state.t_sonar_activated_exp_us) return;
  const float age_s = static_cast<float>(t_exp_mid_us - state.t_sonar_activated_exp_us) * 1e-6f;
  const float dur_s = std::max(0.5f, state.sonar_duration_s);
  if (age_s > dur_s) return;

  const Eigen::Vector3d cam_pos = T_world_ego_cam.translation();
  const double t_sec = static_cast<double>(t_exp_mid_us) * 1e-6;
  const float fade_tail = 1.0f - curves::smoothstep(dur_s - 0.9f, dur_s, age_s);
  const DualPolarityMaterial xray_m = lookup_semantic_material(
      SemanticTokenId::kBattleSonarXray, style.exposure_profile, fade_tail);

  // 1. World-Space Expanding Sonar Scanner Wave Ring sweeping across the arena (`0 .. 1.6 s`)
  if (style.show_sonar_world_wave && age_s < 1.8f) {
    const float u_wave = age_s / 1.8f;
    const float r_wave = 1.2f + 44.0f * curves::ease_out_cubic(u_wave);
    const float w_fade = (1.0f - u_wave) * fade_tail;
    DualPolarityMaterial wm = xray_m;
    wm.core_alpha *= 0.85f * w_fade;
    wm.corona_alpha *= 0.75f * w_fade;
    const Eigen::Vector3f orig = state.sonar_pulse_origin_enu_m.cast<float>();
    emit_dual_polarity_arc_ring_3d(
        cam_pos, orig + Eigen::Vector3f(0.0f, 0.0f, 0.35f),
        Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
        r_wave, r_wave, 0.055f, 0.22f,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 48, wm,
        out_batch.translucent_quads_enu, false);
  }

  // 2. Behind-Wall Opponent Airframe X-Ray Silhouette + Pulsed Echo Rings (`out_batch.xray_quads_enu`)
  //    Rendered with `VK_COMPARE_OP_GREATER` so it ONLY appears where occluded by `.glb` obstacles!
  for (const auto& peer : peers) {
    if (!peer.pose_available) continue;
    if (peer.directive != nullptr && !peer.directive->targetable) continue;

    Eigen::Vector3f right, up;
    double range_m = 0.0;
    compute_camera_billboard_axes_enu(cam_pos, peer.fused_com_enu_m, right, up, &range_m);
    if (range_m < 0.8 || range_m > 75.0) continue;

    // Orient 3D X-frame quadrotor silhouette using peer's latest body attitude if available
    Eigen::Quaternionf q_body = Eigen::Quaternionf::Identity();
    if (peer.pose_buffer != nullptr) {
      const auto qr = peer.pose_buffer->query_pose_at(t_exp_mid_us);
      if (qr.mode != PoseLookupMode::kUnavailable) {
        q_body = qr.state.T_world_body.unit_quaternion().cast<float>();
      }
    }
    const Eigen::Matrix3f R_b = q_body.toRotationMatrix();
    const Eigen::Vector3f c = peer.fused_com_enu_m.cast<float>();

    // Scale airframe angular subtense & stroke thickness so behind-wall X-ray silhouettes read
    // unmistakably across 5..60 m without requiring screen clutter!
    const float arm_r = std::max(0.32f, static_cast<float>(range_m) * 0.025f);
    const float prop_r = 0.48f * arm_r;
    const float stroke_c = std::max(0.016f, static_cast<float>(range_m) * 0.0020f);
    const float stroke_o = stroke_c * 2.8f;

    const float scan_pulse = 0.72f + 0.28f * static_cast<float>(std::sin(t_sec * 10.0 - range_m * 0.4));
    DualPolarityMaterial sil_m = xray_m;
    sil_m.core_alpha = std::min(0.98f, sil_m.core_alpha * 1.08f * scan_pulse);
    sil_m.corona_alpha = std::min(0.88f, sil_m.corona_alpha * 1.35f * scan_pulse);

    // Tilt 3D X-frame slightly toward camera plane so all 4 rotor discs & X-arms stay clearly legible
    const Eigen::Vector3f bx = (0.45f * (R_b * Eigen::Vector3f::UnitX()) + 0.55f * right).normalized();
    const Eigen::Vector3f by = (0.45f * (R_b * Eigen::Vector3f::UnitY()) + 0.55f * up).normalized();

    static constexpr float kMotors[4][2] = {
        {+0.707f, +0.707f}, {+0.707f, -0.707f}, {-0.707f, +0.707f}, {-0.707f, -0.707f}};
    for (const auto& m : kMotors) {
      const Eigen::Vector3f tip = c + arm_r * (m[0] * bx + m[1] * by);
      emit_feathered_filament_3d(
          cam_pos, c, tip, stroke_c, stroke_o, sil_m, out_batch.xray_quads_enu, false);
      emit_dual_polarity_arc_ring_3d(
          cam_pos, tip, bx, by, prop_r, prop_r, stroke_c * 0.85f, stroke_o * 0.85f,
          0.0f, 2.0f * static_cast<float>(std::numbers::pi), 14, sil_m,
          out_batch.xray_quads_enu, false);
    }

    // Outer ultraviolet X-ray scan diamond + 2 staggered expanding sonar echo rings!
    emit_dual_polarity_arc_ring_3d(
        cam_pos, c, right, up, arm_r * 1.35f, arm_r * 1.35f, stroke_c * 0.9f, stroke_o * 0.9f,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 4, sil_m,
        out_batch.xray_quads_enu, false);

    for (int w = 0; w < 2; ++w) {
      const float ping_phase = static_cast<float>(std::fmod(t_sec * 1.15 + 0.5 * w, 1.0));
      DualPolarityMaterial ping_m = xray_m;
      ping_m.core_alpha *= (1.0f - ping_phase) * 0.90f;
      ping_m.corona_alpha *= (1.0f - ping_phase) * 0.85f;
      const float ping_r = arm_r * (1.05f + 1.85f * ping_phase);
      emit_dual_polarity_arc_ring_3d(
          cam_pos, c, right, up, ping_r, ping_r, stroke_c * 0.85f, stroke_o * 0.85f,
          0.0f, 2.0f * static_cast<float>(std::numbers::pi), 22, ping_m,
          out_batch.xray_quads_enu, false);
    }

    // Short 0.55 s behind-wall X-ray ghost trajectory spine so occluded flight vector is obvious!
    if (peer.pose_buffer != nullptr) {
      Eigen::Vector3f prev_p = c;
      for (int step = 1; step <= 6; ++step) {
        const std::uint64_t dt_u = static_cast<std::uint64_t>(step) * 90000ULL;
        if (dt_u > t_exp_mid_us) break;
        const auto hq = peer.pose_buffer->query_pose_at(t_exp_mid_us - dt_u);
        if (hq.mode == PoseLookupMode::kUnavailable) break;
        const Eigen::Vector3f cur_p = (hq.state.T_world_body.translation() + peer.bias_enu_m).cast<float>();
        DualPolarityMaterial tr_m = xray_m;
        const float wf = 1.0f - (static_cast<float>(step) / 7.0f);
        tr_m.core_alpha *= 0.72f * wf;
        tr_m.corona_alpha *= 0.65f * wf;
        emit_feathered_filament_3d(
            cam_pos, cur_p, prev_p, stroke_c * 0.8f * wf, stroke_o * 0.9f * wf, tr_m,
            out_batch.xray_quads_enu, false);
        prev_p = cur_p;
      }
    }
  }
}

void BattleVisualEffectSystem::emit_battle_environment_and_hud(
    const Sophus::SE3d& T_world_ego_cam,
    const KannalaBrandtIntrinsics& intrinsics,
    std::uint64_t t_exp_mid_us,
    const BattleVisualGameplayState& state,
    const BattleVisualStyleConfig& style,
    WorldlockRenderBatch& out_batch) {
  const Eigen::Vector3d cam_pos = T_world_ego_cam.translation();
  const double t_sec = static_cast<double>(t_exp_mid_us) * 1e-6;
  const auto prof = style.exposure_profile;
  auto& quads = out_batch.translucent_quads_enu;

  // 1. Virtual Elimination Shard & Shockwave Bursts (`0 .. 1.35 s`)
  for (const auto& elim : state.eliminations) {
    if (t_exp_mid_us < elim.t_eliminated_exp_us) continue;
    const float age_s = static_cast<float>(t_exp_mid_us - elim.t_eliminated_exp_us) * 1e-6f;
    if (age_s > 1.35f) continue;

    const float u = age_s / 1.35f;
    const float fade = std::pow(1.0f - u, 1.5f);
    const DualPolarityMaterial em =
        DualPolarityMaterial::from_accent_rgb(elim.accent_rgb, fade).adapted(prof, fade);

    Eigen::Vector3f right, up;
    compute_camera_billboard_axes_enu(cam_pos, elim.origin_enu_m, right, up);
    const Eigen::Vector3f orig = elim.origin_enu_m.cast<float>();

    // Expanding equatorial & camera-plane shockwave rings
    const float r_shock = 0.25f + 2.65f * curves::ease_out_expo(u);
    emit_dual_polarity_arc_ring_3d(
        cam_pos, orig, right, up, r_shock, r_shock, 0.020f, 0.064f,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 28, em, quads, false);
    emit_dual_polarity_arc_ring_3d(
        cam_pos, orig, Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
        r_shock * 1.15f, r_shock * 1.15f, 0.016f, 0.048f,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 24, em, quads, false);

    // 12 deterministic ballistic geometric debris streak filaments with subtle gravity arc
    for (int k = 0; k < 12; ++k) {
      const float az = static_cast<float>(k) * 2.39996f;  // Golden-angle spherical dispersion
      const float el = -0.35f + 0.85f * (static_cast<float>(k % 5) / 4.0f);
      const Eigen::Vector3f dir(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
      const float speed = 2.8f + 1.4f * static_cast<float>(k % 3);
      const float t_tail = std::max(0.0f, age_s - 0.09f);
      const Eigen::Vector3f grav(0.0f, 0.0f, -2.4f);
      const Eigen::Vector3f p_head = orig + (speed * age_s) * dir + (0.5f * age_s * age_s) * grav;
      const Eigen::Vector3f p_tail = orig + (speed * t_tail) * dir + (0.5f * t_tail * t_tail) * grav;
      emit_feathered_filament_3d(cam_pos, p_tail, p_head, 0.016f, 0.045f, em, quads, false);
    }
  }

  // 2. Virtual Respawn Beacons & Materializing Airframe Holo-Frames
  for (const auto& rsp : state.respawns) {
    const float p = curves::clamp01(rsp.respawn_progress_01);
    const DualPolarityMaterial rm =
        DualPolarityMaterial::from_accent_rgb(rsp.accent_rgb).adapted(prof);
    const Eigen::Vector3f base = rsp.pad_enu_m.cast<float>();

    emit_vertical_light_pillar_enu(cam_pos, base, 0.75f, 0.25f, 5.5f * (1.0f - 0.4f * p), rm, quads);
    // Ground respawn pad + rising helical scan ring
    emit_dual_polarity_arc_ring_3d(
        cam_pos, base + Eigen::Vector3f(0.0f, 0.0f, 0.05f),
        Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
        0.85f, 0.85f, 0.018f, 0.052f,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 24, rm, quads, true);
    const float scan_z = 0.15f + 1.45f * curves::ease_in_out_cubic(p);
    emit_dual_polarity_arc_ring_3d(
        cam_pos, base + Eigen::Vector3f(0.0f, 0.0f, scan_z),
        Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
        0.52f, 0.52f, 0.016f, 0.046f,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 20, rm, quads, false);

    char lbl[48]{};
    std::snprintf(lbl, sizeof(lbl), "RESPAWN %s  %d%%", rsp.callsign.c_str(), static_cast<int>(p * 100.0f));
    const double d = (rsp.pad_enu_m - cam_pos).norm();
    const float gh = curves::angular_clamped_world_size(d, 0.012f, 0.14f, 0.75f);
    emit_world_billboard_label_3d(
        cam_pos, base + Eigen::Vector3f(0.0f, 0.0f, 2.15f), lbl, gh, rm, true, quads);
  }

  // 3. Team Capture Zones / Territory Control Cylinders
  for (const auto& cz : state.capture_zones) {
    SemanticTokenId tok = SemanticTokenId::kNeutralTelemetryHud;
    if (cz.owner == CaptureZoneOwner::kFriendly) tok = SemanticTokenId::kPeerFriendly;
    if (cz.owner == CaptureZoneOwner::kHostile) tok = SemanticTokenId::kBattleLocked;
    if (cz.owner == CaptureZoneOwner::kContested) tok = SemanticTokenId::kBattleAcquiring;
    const DualPolarityMaterial zm = lookup_semantic_material(tok, prof);
    const DualPolarityMaterial dim_m =
        lookup_semantic_material(SemanticTokenId::kRaceGateDormant, prof, 0.55f);

    const Eigen::Vector3f base = cz.base_center_enu_m.cast<float>();
    const float r = std::max(1.2f, cz.radius_m);

    // 24-segment perimeter territory progress ring on the ground!
    const int filled_segs =
        std::clamp(static_cast<int>(std::lround(curves::clamp01(cz.capture_progress_01) * 24.0f)), 0, 24);
    for (int s = 0; s < 24; ++s) {
      const float a0 = (2.0f * static_cast<float>(std::numbers::pi) * s) / 24.0f + 0.03f;
      const float a1 = (2.0f * static_cast<float>(std::numbers::pi) * (s + 1)) / 24.0f - 0.03f;
      const DualPolarityMaterial& seg_m = (s < filled_segs) ? zm : dim_m;
      emit_dual_polarity_arc_ring_3d(
          cam_pos, base + Eigen::Vector3f(0.0f, 0.0f, 0.08f),
          Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
          r, r, 0.030f, 0.085f, a0, a1, 2, seg_m, quads, true);
    }

    // Low-obstruction translucent vertical territory boundary pillars at 8 cardinal posts + top rim
    for (int p = 0; p < 8; ++p) {
      const float ang = (2.0f * static_cast<float>(std::numbers::pi) * p) / 8.0f;
      const Eigen::Vector3f post_xy = r * Eigen::Vector3f(std::cos(ang), std::sin(ang), 0.0f);
      DualPolarityMaterial pm = zm;
      pm.core_alpha *= 0.55f;
      pm.corona_alpha *= 0.40f;
      emit_feathered_filament_3d(
          cam_pos, base + post_xy + Eigen::Vector3f(0, 0, 0.10f),
          base + post_xy + Eigen::Vector3f(0, 0, cz.cylinder_height_m),
          0.016f, 0.048f, pm, quads, false);
    }
    DualPolarityMaterial top_m = zm;
    top_m.core_alpha *= 0.38f;
    top_m.corona_alpha *= 0.28f;
    emit_dual_polarity_arc_ring_3d(
        cam_pos, base + Eigen::Vector3f(0.0f, 0.0f, cz.cylinder_height_m),
        Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
        r, r, 0.016f, 0.048f, 0.0f, 2.0f * static_cast<float>(std::numbers::pi), 32, top_m, quads, false);

    // Central floating territory objective diamond + status flag
    const float bob_z = 1.6f + 0.12f * static_cast<float>(std::sin(t_sec * 2.2));
    emit_vertical_light_pillar_enu(cam_pos, base, 0.55f, 0.22f, cz.cylinder_height_m * 1.6f, zm, quads);

    char ztxt[48]{};
    const char* tag = (cz.owner == CaptureZoneOwner::kContested) ? "CONTESTED" : "";
    if (tag[0] != '\0') {
      std::snprintf(ztxt, sizeof(ztxt), "%s  %s", cz.label.c_str(), tag);
    } else {
      std::snprintf(
          ztxt, sizeof(ztxt), "%s  %d%%", cz.label.c_str(),
          static_cast<int>(std::lround(cz.capture_progress_01 * 100.0f)));
    }
    const double d = (cz.base_center_enu_m - cam_pos).norm();
    const float gh = curves::angular_clamped_world_size(d, 0.0135f, 0.16f, 0.95f);
    emit_world_billboard_label_3d(
        cam_pos, base + Eigen::Vector3f(0.0f, 0.0f, bob_z + 0.8f), ztxt, gh, zm, true, quads);
  }

  // 4. Screen-Space Battle Peripheral Vitals, Directional Damage & Status Expiration Chips
  if (!style.show_screen_vitals_hud || intrinsics.width == 0 || intrinsics.height == 0) return;
  const float aspect =
      static_cast<float>(intrinsics.width) / static_cast<float>(intrinsics.height);
  auto& hud = out_batch.screen_hud_tris_uv;

  // 4a. Directional Incoming Hit / Shield Ripple Arcs
  for (const auto& hit : state.recent_hits) {
    if (t_exp_mid_us < hit.t_hit_exp_us) continue;
    const float age_s = static_cast<float>(t_exp_mid_us - hit.t_hit_exp_us) * 1e-6f;
    if (age_s > 0.85f) continue;

    const float env = curves::impulse_attack_decay(age_s, 0.04f, 0.24f) * hit.severity_01;
    const Eigen::Vector3d p_rdf = T_world_ego_cam.inverse() * hit.source_enu_m;
    Eigen::Vector2f dir_xy(static_cast<float>(p_rdf.x()), static_cast<float>(p_rdf.y()));
    if (dir_xy.squaredNorm() < 1e-6f) dir_xy = Eigen::Vector2f(0.0f, -1.0f);
    dir_xy.normalize();
    const float clock_ang = std::atan2(dir_xy.x(), -dir_xy.y());

    const DualPolarityMaterial hm = lookup_semantic_material(
        hit.absorbed_by_shield ? SemanticTokenId::kBattleShield : SemanticTokenId::kBattleLocked,
        prof,
        env);
    ScreenSpaceHudBuilder::emit_peripheral_edge_pulse_uv(
        hud, aspect, 0.085f, hm.accent_rgba(0.58f), true, clock_ang, 0.95f);
    ScreenSpaceHudBuilder::emit_circular_arc_uv(
        hud, Eigen::Vector2f(0.5f, 0.5f), 0.34f, aspect, clock_ang - 0.32f, clock_ang + 0.32f,
        16, 0.0032f, hm.core_rgba(), hm.corona_rgba());
  }

  // 4b. Bottom-Peripheral Shield / Hull Bar & Ordnance Pips (`v = 0.94`, zero center obstruction!)
  const DualPolarityMaterial sh_mat =
      lookup_semantic_material(SemanticTokenId::kBattleShield, prof);
  const DualPolarityMaterial hl_mat = lookup_semantic_material(
      (state.hull_01 < 0.35f) ? SemanticTokenId::kBattleLocked : SemanticTokenId::kPickupRepairIntegrity,
      prof);
  const DualPolarityMaterial ord_mat =
      lookup_semantic_material(SemanticTokenId::kPickupOrdnanceCharge, prof);
  const DualPolarityMaterial neutral =
      lookup_semantic_material(SemanticTokenId::kNeutralTelemetryHud, prof);

  // Left-bottom Shield & Hull Integrity Pill
  const Eigen::Vector2f vit_c(0.22f, 0.935f);
  ScreenSpaceHudBuilder::emit_chamfered_pill_uv(
      hud, vit_c, 0.135f, 0.028f, aspect, neutral.chassis_rgba(0.84f), sh_mat.accent_rgba(0.45f));
  ScreenSpaceHudBuilder::emit_vector_text_uv(
      hud, Eigen::Vector2f(0.105f, 0.925f), "SHLD", 0.0135f, aspect, sh_mat.core_rgba(0.92f), 0.0f);
  ScreenSpaceHudBuilder::emit_feathered_line_uv(
      hud, Eigen::Vector2f(0.155f, 0.925f),
      Eigen::Vector2f(0.155f + 0.175f * curves::clamp01(state.shield_01), 0.925f),
      aspect, 0.0028f, 0.0055f, sh_mat.core_rgba(), sh_mat.corona_rgba());

  ScreenSpaceHudBuilder::emit_vector_text_uv(
      hud, Eigen::Vector2f(0.105f, 0.946f), "HULL", 0.0135f, aspect, hl_mat.core_rgba(0.92f), 0.0f);
  ScreenSpaceHudBuilder::emit_feathered_line_uv(
      hud, Eigen::Vector2f(0.155f, 0.946f),
      Eigen::Vector2f(0.155f + 0.175f * curves::clamp01(state.hull_01), 0.946f),
      aspect, 0.0028f, 0.0055f, hl_mat.core_rgba(), hl_mat.corona_rgba());

  // Right-bottom Ordnance Charge Pips
  const Eigen::Vector2f ord_c(0.78f, 0.935f);
  ScreenSpaceHudBuilder::emit_chamfered_pill_uv(
      hud, ord_c, 0.125f, 0.028f, aspect, neutral.chassis_rgba(0.84f), ord_mat.accent_rgba(0.45f));
  ScreenSpaceHudBuilder::emit_vector_text_uv(
      hud, Eigen::Vector2f(0.675f, 0.935f), "ORD", 0.015f, aspect, neutral.core_rgba(0.90f), 0.0f);
  const int max_c = std::clamp(state.ordnance_max_charges, 1, 8);
  for (int i = 0; i < max_c; ++i) {
    const bool ready = (i < state.ordnance_charges) && (state.ordnance_cooldown_s <= 0.01f);
    const float u_x = 0.725f + static_cast<float>(i) * (0.150f / static_cast<float>(max_c));
    const Eigen::Vector2f cell_c(u_x + 0.012f, 0.935f);
    ScreenSpaceHudBuilder::emit_chamfered_pill_uv(
        hud,
        cell_c,
        0.012f,
        0.010f,
        aspect,
        ready ? ord_mat.accent_rgba(0.85f) : neutral.chassis_rgba(0.45f),
        ready ? ord_mat.core_rgba(0.95f) : neutral.accent_rgba(0.25f),
        0.0012f);
  }

  // 4c. Active Status Effect Chips + Final-1.5s Expiration Warning Pulse (top-right margin)
  for (std::size_t idx = 0; idx < state.active_statuses.size() && idx < 3u; ++idx) {
    const auto& st = state.active_statuses[idx];
    if (st.remaining_s <= 0.0f) continue;
    const bool expiring = (st.remaining_s < 1.5f);
    const float blink =
        expiring ? (0.48f + 0.52f * static_cast<float>(std::sin(t_sec * 22.0))) : 1.0f;
    const DualPolarityMaterial sm = lookup_semantic_material(st.token, prof, blink);

    char st_txt[48]{};
    std::snprintf(st_txt, sizeof(st_txt), "%s  %.1fs", st.label.c_str(), st.remaining_s);
    const float gh = 0.0145f;
    const float tw = ScreenSpaceHudBuilder::measure_vector_text_width_u(st_txt, gh, aspect);
    const float pill_hw = std::max(0.085f, 0.5f * tw + 0.016f);
    const Eigen::Vector2f chip_c(0.95f - pill_hw, 0.115f + static_cast<float>(idx) * 0.048f);

    ScreenSpaceHudBuilder::emit_chamfered_pill_uv(
        hud, chip_c, pill_hw, 0.018f, aspect, sm.chassis_rgba(0.84f), sm.accent_rgba(0.70f));
    ScreenSpaceHudBuilder::emit_vector_text_uv(
        hud, chip_c + Eigen::Vector2f(0.0f, -0.003f), st_txt, gh, aspect, sm.core_rgba(0.96f), 0.5f);

    // Progress depletion bar along bottom inside edge of chip
    const float frac = curves::clamp01(st.remaining_s / std::max(0.1f, st.total_duration_s));
    const float bar_l = chip_c.x() - pill_hw + 0.010f;
    const float bar_r = bar_l + (2.0f * pill_hw - 0.020f) * frac;
    ScreenSpaceHudBuilder::emit_feathered_line_uv(
        hud, Eigen::Vector2f(bar_l, chip_c.y() + 0.012f),
        Eigen::Vector2f(bar_r, chip_c.y() + 0.012f),
        aspect, 0.0016f, 0.0034f, sm.core_rgba(), sm.corona_rgba());
  }
}

}  // namespace ar_fpv::visual_design
