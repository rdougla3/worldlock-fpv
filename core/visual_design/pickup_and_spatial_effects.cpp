#include "ar_fpv/visual_design/pickup_and_spatial_effects.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>

namespace ar_fpv::visual_design {
namespace {

SemanticTokenId token_for_pickup(PickupArchetype a) noexcept {
  switch (a) {
    case PickupArchetype::kSpeedBoost:
      return SemanticTokenId::kPickupSpeedBoost;
    case PickupArchetype::kShieldCell:
      return SemanticTokenId::kPickupShieldCell;
    case PickupArchetype::kRepairIntegrity:
      return SemanticTokenId::kPickupRepairIntegrity;
    case PickupArchetype::kOrdnanceCharge:
      return SemanticTokenId::kPickupOrdnanceCharge;
    case PickupArchetype::kSonarRevealOrb:
      return SemanticTokenId::kPickupSonarReveal;
    case PickupArchetype::kObjectiveRelic:
    default:
      return SemanticTokenId::kPickupObjectiveRelic;
  }
}

void emit_wireframe_bipyramid(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& center_enu,
    const Eigen::Matrix3f& R_spin,
    float rx_m,
    float ry_m,
    float rz_m,
    float stroke_core_m,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  auto xf = [&](float x, float y, float z) -> Eigen::Vector3f {
    return center_enu + R_spin * Eigen::Vector3f(x, y, z);
  };
  const Eigen::Vector3f top = xf(0.0f, 0.0f, +rz_m);
  const Eigen::Vector3f bot = xf(0.0f, 0.0f, -rz_m);
  const std::array<Eigen::Vector3f, 4> eq = {
      xf(+rx_m, 0.0f, 0.0f), xf(0.0f, +ry_m, 0.0f), xf(-rx_m, 0.0f, 0.0f), xf(0.0f, -ry_m, 0.0f)};

  for (std::size_t i = 0; i < 4; ++i) {
    const std::size_t nxt = (i + 1u) % 4u;
    emit_feathered_filament_3d(
        cam_pos_enu, eq[i], eq[nxt], stroke_core_m, stroke_core_m * 2.5f, mat, out_quads, true);
    emit_feathered_filament_3d(
        cam_pos_enu, top, eq[i], stroke_core_m, stroke_core_m * 2.5f, mat, out_quads, true);
    emit_feathered_filament_3d(
        cam_pos_enu, bot, eq[i], stroke_core_m, stroke_core_m * 2.5f, mat, out_quads, true);
  }
}

void emit_pickup_archetype_core(
    const Eigen::Vector3d& cam_pos_enu,
    double t_sec,
    const Sophus::SE3d& T_anchor,
    const Eigen::Vector3f& hover_center_enu,
    PickupArchetype archetype,
    float scale,
    float spin_mult,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  const float s = std::max(0.25f, scale);
  const float spin = static_cast<float>(t_sec * 1.35 * spin_mult);
  const Eigen::Matrix3f R_anchor = T_anchor.so3().matrix().cast<float>();
  const Eigen::Matrix3f R_spin =
      Eigen::AngleAxisf(spin, Eigen::Vector3f::UnitZ()).toRotationMatrix();

  switch (archetype) {
    case PickupArchetype::kSpeedBoost: {
      // 3D Cruciform (4-Fin Arrowhead) Triple Nested Sonic Chevrons inside Dual Venturi Rings!
      // Tilted slightly upward (+14 deg) so the forward boost arrowhead silhouette reads clearly
      // from every approach azimuth and roll angle!
      const Eigen::Matrix3f R_tilt =
          (R_anchor * Eigen::AngleAxisf(-0.24f, Eigen::Vector3f::UnitY()).toRotationMatrix());
      const Eigen::Vector3f fwd = (R_tilt * Eigen::Vector3f::UnitX()).normalized();
      const Eigen::Vector3f wing = (R_tilt * Eigen::Vector3f::UnitY()).normalized();
      const Eigen::Vector3f up_l = (R_tilt * Eigen::Vector3f::UnitZ()).normalized();

      emit_dual_polarity_arc_ring_3d(
          cam_pos_enu, hover_center_enu - (0.18f * s) * fwd, wing, up_l, 0.70f * s, 0.70f * s,
          0.018f * s, 0.055f * s, 0.0f, 2.0f * static_cast<float>(std::numbers::pi), 28, mat,
          out_quads, true);
      DualPolarityMaterial aft_m = mat;
      aft_m.core_alpha *= 0.65f;
      emit_dual_polarity_arc_ring_3d(
          cam_pos_enu, hover_center_enu + (0.26f * s) * fwd, wing, up_l, 0.52f * s, 0.52f * s,
          0.014f * s, 0.042f * s, 0.0f, 2.0f * static_cast<float>(std::numbers::pi), 22, aft_m,
          out_quads, false);

      const float wave = static_cast<float>(std::fmod(t_sec * 2.4 * spin_mult, 1.0));
      for (int k = 0; k < 3; ++k) {
        const float axial = (-0.32f + 0.30f * static_cast<float>(k) + 0.14f * wave) * s;
        const float pulse = 0.68f + 0.32f * static_cast<float>(std::sin(t_sec * 7.0 - k * 1.2));
        DualPolarityMaterial cm = mat;
        cm.core_alpha *= pulse;
        const Eigen::Vector3f apex = hover_center_enu + axial * fwd;
        // Horizontal + Vertical cruciform swept chevrons -> unmistakable 3D sonic arrow pyramid!
        emit_swept_chevron_3d(
            cam_pos_enu, apex, fwd, wing, 0.44f * s, 0.30f * s, 0.019f * s, cm, out_quads, true);
        emit_swept_chevron_3d(
            cam_pos_enu, apex, fwd, up_l, 0.40f * s, 0.28f * s, 0.017f * s, cm, out_quads, false);
      }
      break;
    }

    case PickupArchetype::kShieldCell: {
      // Translucent Fresnel Cryo-Sphere + 2 Counter-Rotating Gyroscope Gimbal Rings!
      emit_energy_shell_sphere_3d(
          cam_pos_enu, hover_center_enu, 0.44f * s, spin, Eigen::Vector3f::Zero(), 0.0f, mat,
          out_quads);

      const Eigen::Matrix3f R_g1 =
          (Eigen::AngleAxisf(spin, Eigen::Vector3f::UnitZ()) *
           Eigen::AngleAxisf(0.65f, Eigen::Vector3f::UnitX()))
              .toRotationMatrix();
      const Eigen::Matrix3f R_g2 =
          (Eigen::AngleAxisf(-spin * 1.25f, Eigen::Vector3f::UnitZ()) *
           Eigen::AngleAxisf(-0.65f, Eigen::Vector3f::UnitY()))
              .toRotationMatrix();
      emit_dual_polarity_arc_ring_3d(
          cam_pos_enu, hover_center_enu, R_g1.col(0), R_g1.col(1), 0.62f * s, 0.62f * s,
          0.015f * s, 0.045f * s, 0.0f, 2.0f * static_cast<float>(std::numbers::pi), 24, mat,
          out_quads, true);
      emit_dual_polarity_arc_ring_3d(
          cam_pos_enu, hover_center_enu, R_g2.col(0), R_g2.col(1), 0.54f * s, 0.54f * s,
          0.013f * s, 0.038f * s, 0.0f, 2.0f * static_cast<float>(std::numbers::pi), 24, mat,
          out_quads, false);
      break;
    }

    case PickupArchetype::kRepairIntegrity: {
      // Volumetric 3D Symmetric Med-Cross Prism + Rising Harmonic Healing Rings!
      const Sophus::SE3d T_cross(
          Eigen::Quaterniond(R_spin.cast<double>()), hover_center_enu.cast<double>());
      const float arm = 0.46f * s;
      const float tk = 0.11f * s;
      emit_chamfered_aero_strut_enu(
          T_cross, cam_pos_enu, Eigen::Vector3f(0, 0, -arm), Eigen::Vector3f(0, 0, +arm),
          Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(), tk, tk, mat, true, out_quads);
      emit_chamfered_aero_strut_enu(
          T_cross, cam_pos_enu, Eigen::Vector3f(-arm, 0, 0), Eigen::Vector3f(+arm, 0, 0),
          Eigen::Vector3f::UnitZ(), Eigen::Vector3f::UnitY(), tk, tk, mat, true, out_quads);
      emit_chamfered_aero_strut_enu(
          T_cross, cam_pos_enu, Eigen::Vector3f(0, -arm, 0), Eigen::Vector3f(0, +arm, 0),
          Eigen::Vector3f::UnitZ(), Eigen::Vector3f::UnitX(), tk, tk, mat, true, out_quads);

      // Rising harmonic horizontal ring
      const float rise = static_cast<float>(std::fmod(t_sec * 0.95, 1.0));
      DualPolarityMaterial hm = mat;
      hm.core_alpha *= (1.0f - rise) * 0.85f;
      hm.corona_alpha *= (1.0f - rise) * 0.75f;
      emit_dual_polarity_arc_ring_3d(
          cam_pos_enu,
          hover_center_enu + Eigen::Vector3f(0.0f, 0.0f, (-0.45f + 0.95f * rise) * s),
          Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
          (0.42f + 0.25f * rise) * s, (0.42f + 0.25f * rise) * s,
          0.014f * s, 0.042f * s, 0.0f, 2.0f * static_cast<float>(std::numbers::pi), 20, hm,
          out_quads, false);
      break;
    }

    case PickupArchetype::kOrdnanceCharge: {
      // Briskly Spinning Sharp Warhead Spire + 4 Floating Swept Seeker Fins!
      const Eigen::Matrix3f R_fast =
          Eigen::AngleAxisf(spin * 1.6f, Eigen::Vector3f::UnitZ()).toRotationMatrix();
      emit_wireframe_bipyramid(
          cam_pos_enu, hover_center_enu, R_fast, 0.28f * s, 0.28f * s, 0.62f * s,
          0.018f * s, mat, out_quads);

      for (int f = 0; f < 4; ++f) {
        const float ang =
            -spin * 0.8f + static_cast<float>(f) * 0.5f * static_cast<float>(std::numbers::pi);
        const Eigen::Vector3f radial(std::cos(ang), std::sin(ang), 0.0f);
        emit_swept_chevron_3d(
            cam_pos_enu,
            hover_center_enu + (0.56f * s) * radial,
            -radial,
            Eigen::Vector3f::UnitZ(),
            0.26f * s,
            0.16f * s,
            0.015f * s,
            mat,
            out_quads,
            true);
      }
      break;
    }

    case PickupArchetype::kSonarRevealOrb: {
      // Ultraviolet Scanner Core + Continuous Outward-Expanding Radar Ping Waves!
      emit_wireframe_bipyramid(
          cam_pos_enu, hover_center_enu, R_spin, 0.24f * s, 0.24f * s, 0.24f * s,
          0.016f * s, mat, out_quads);

      Eigen::Vector3f right, up;
      compute_camera_billboard_axes_enu(cam_pos_enu, hover_center_enu.cast<double>(), right, up);
      for (int w = 0; w < 2; ++w) {
        const float ph = static_cast<float>(std::fmod(t_sec * 0.85 + 0.5 * w, 1.0));
        DualPolarityMaterial pm = mat;
        pm.core_alpha *= (1.0f - ph);
        pm.corona_alpha *= (1.0f - ph);
        const float pr = (0.24f + 0.65f * ph) * s;
        emit_dual_polarity_arc_ring_3d(
            cam_pos_enu, hover_center_enu, right, up, pr, pr,
            0.014f * s, 0.042f * s, 0.0f, 2.0f * static_cast<float>(std::numbers::pi), 22, pm,
            out_quads, false);
      }
      break;
    }

    case PickupArchetype::kObjectiveRelic:
    default: {
      // Prismatic Ivory-Gold Crowned Bipyramid Monolith + Vertical Atmospheric Sky Beam!
      emit_vertical_light_pillar_enu(
          cam_pos_enu, hover_center_enu - Eigen::Vector3f(0, 0, 0.9f * s),
          0.42f * s, 0.16f * s, 7.5f * s, mat, out_quads);
      emit_wireframe_bipyramid(
          cam_pos_enu, hover_center_enu, R_spin, 0.40f * s, 0.40f * s, 0.78f * s,
          0.022f * s, mat, out_quads);
      emit_dual_polarity_arc_ring_3d(
          cam_pos_enu, hover_center_enu,
          Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
          0.68f * s, 0.68f * s, 0.018f * s, 0.052f * s,
          0.0f, 2.0f * static_cast<float>(std::numbers::pi), 28, mat, out_quads, true);
      break;
    }
  }
}

}  // namespace

std::string_view pickup_archetype_to_string(PickupArchetype a) noexcept {
  switch (a) {
    case PickupArchetype::kSpeedBoost:
      return "speed_boost";
    case PickupArchetype::kShieldCell:
      return "shield_cell";
    case PickupArchetype::kRepairIntegrity:
      return "repair_integrity";
    case PickupArchetype::kOrdnanceCharge:
      return "ordnance_charge";
    case PickupArchetype::kSonarRevealOrb:
      return "sonar_reveal_orb";
    case PickupArchetype::kObjectiveRelic:
    default:
      return "objective_relic";
  }
}

PickupArchetype pickup_archetype_from_string(std::string_view s) noexcept {
  if (s == "shield_cell" || s == "shield") return PickupArchetype::kShieldCell;
  if (s == "repair_integrity" || s == "health" || s == "repair") {
    return PickupArchetype::kRepairIntegrity;
  }
  if (s == "ordnance_charge" || s == "ammo" || s == "ordnance") {
    return PickupArchetype::kOrdnanceCharge;
  }
  if (s == "sonar_reveal_orb" || s == "sonar" || s == "map_reveal") {
    return PickupArchetype::kSonarRevealOrb;
  }
  if (s == "objective_relic" || s == "objective" || s == "relic") {
    return PickupArchetype::kObjectiveRelic;
  }
  return PickupArchetype::kSpeedBoost;
}

void PickupAndSpatialVisualSystem::emit_pickup_node(
    const Sophus::SE3d& T_world_ego_cam,
    std::uint64_t t_exp_mid_us,
    const PickupVisualNode& node,
    AmbientExposureProfile profile,
    WorldlockRenderBatch& out_batch) {
  const Eigen::Vector3d cam_pos = T_world_ego_cam.translation();
  const double t_sec = static_cast<double>(t_exp_mid_us) * 1e-6;
  const SemanticTokenId tok = token_for_pickup(node.archetype);
  const DualPolarityMaterial base_mat = lookup_semantic_material(tok, profile);
  auto& quads = out_batch.translucent_quads_enu;

  const Eigen::Vector3f anchor_f = node.T_world_pickup_enu.translation().cast<float>();
  const Eigen::Vector3f pad_f(anchor_f.x(), anchor_f.y(), node.ground_z_enu_m + 0.04f);
  const float s = std::max(0.3f, node.radius_scale);
  const double dist_cam = (node.T_world_pickup_enu.translation() - cam_pos).norm();

  if (node.state == PickupLifecycleState::kAvailable) {
    // Proximity anticipation magnetism (< 4.8 m): accelerates spin & gently expands brightness!
    const float prox_surge =
        1.0f - curves::smoothstep(1.8f, 4.8f, static_cast<float>(dist_cam));
    const float bob_z =
        0.08f * s * static_cast<float>(std::sin(t_sec * 2.4 + anchor_f.x() * 0.37f));
    const Eigen::Vector3f hover_c = anchor_f + Eigen::Vector3f(0.0f, 0.0f, bob_z);

    if (node.grounded_pedestal) {
      DualPolarityMaterial pad_m = base_mat;
      pad_m.core_alpha *= 0.65f + 0.30f * prox_surge;
      emit_dual_polarity_arc_ring_3d(
          cam_pos, pad_f, Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
          0.72f * s, 0.72f * s, 0.015f * s, 0.045f * s,
          0.0f, 2.0f * static_cast<float>(std::numbers::pi), 24, pad_m, quads, true);
      emit_vertical_light_pillar_enu(
          cam_pos, pad_f, 0.28f * s, 0.16f * s, std::max(0.4f, hover_c.z() - pad_f.z()), pad_m, quads);
    }

    emit_pickup_archetype_core(
        cam_pos, t_sec, node.T_world_pickup_enu, hover_c, node.archetype,
        s * (1.0f + 0.08f * prox_surge), 1.0f + 1.4f * prox_surge, base_mat, quads);
    return;
  }

  if (node.state == PickupLifecycleState::kCollectedBurst) {
    if (t_exp_mid_us < node.t_collected_exp_us) return;
    const float age_s = static_cast<float>(t_exp_mid_us - node.t_collected_exp_us) * 1e-6f;
    if (age_s > 0.75f) return;

    const float u = age_s / 0.75f;
    const float fade = std::pow(1.0f - u, 1.45f);
    const DualPolarityMaterial bm = lookup_semantic_material(tok, profile, fade);

    Eigen::Vector3f right, up;
    compute_camera_billboard_axes_enu(cam_pos, anchor_f.cast<double>(), right, up);
    const float r_ring = (0.18f + 1.65f * curves::ease_out_expo(u)) * s;
    emit_dual_polarity_arc_ring_3d(
        cam_pos, anchor_f, right, up, r_ring, r_ring, 0.022f * s, 0.068f * s,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 28, bm, quads, false);

    // 8 rising radial energy sparks
    for (int k = 0; k < 8; ++k) {
      const float ang = (2.0f * static_cast<float>(std::numbers::pi) * k) / 8.0f;
      const Eigen::Vector3f dir(std::cos(ang), std::sin(ang), 0.75f);
      const Eigen::Vector3f p0 = anchor_f + (0.4f + 1.4f * u) * s * dir;
      const Eigen::Vector3f p1 = anchor_f + (0.7f + 1.9f * u) * s * dir;
      emit_feathered_filament_3d(cam_pos, p0, p1, 0.015f * s, 0.045f * s, bm, quads, false);
    }
    return;
  }

  // `kCooldownRespawning`: Dormant smoked pad + 360-deg radial clock refill + final-25% hologram materialize!
  const float prog = curves::clamp01(node.cooldown_progress_01);
  const DualPolarityMaterial dormant_m =
      lookup_semantic_material(SemanticTokenId::kRaceGateDormant, profile, 0.65f);
  emit_dual_polarity_arc_ring_3d(
      cam_pos, pad_f, Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
      0.72f * s, 0.72f * s, 0.012f * s, 0.032f * s,
      0.0f, 2.0f * static_cast<float>(std::numbers::pi), 24, dormant_m, quads, true);

  if (prog > 0.01f) {
    emit_dual_polarity_arc_ring_3d(
        cam_pos, pad_f + Eigen::Vector3f(0, 0, 0.01f),
        Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
        0.72f * s, 0.72f * s, 0.020f * s, 0.056f * s,
        0.0f, prog * 2.0f * static_cast<float>(std::numbers::pi), 24, base_mat, quads, false);
  }

  // Final 25% of cooldown: ghosted hologram rises from pad and solidifies into the active archetype!
  if (prog > 0.72f) {
    const float mat_u = curves::smootherstep(0.72f, 1.0f, prog);
    DualPolarityMaterial ghost_m = base_mat;
    ghost_m.core_alpha *= 0.65f * mat_u;
    ghost_m.corona_alpha *= 0.55f * mat_u;
    ghost_m.chassis_alpha *= 0.35f * mat_u;
    const Eigen::Vector3f rising_c =
        (1.0f - mat_u) * (pad_f + Eigen::Vector3f(0, 0, 0.35f * s)) + mat_u * anchor_f;
    emit_pickup_archetype_core(
        cam_pos, t_sec, node.T_world_pickup_enu, rising_c, node.archetype,
        s * (0.65f + 0.35f * mat_u), 0.7f, ghost_m, quads);
  }
}

void PickupAndSpatialVisualSystem::emit_geofence_boundary(
    const Sophus::SE3d& T_world_ego_cam,
    std::uint64_t t_exp_mid_us,
    const GeofenceBoundaryVisualSpec& fence,
    AmbientExposureProfile profile,
    WorldlockRenderBatch& out_batch) {
  const std::size_t n = fence.vertices_enu_xy_m.size();
  if (n < 3u) return;

  const Eigen::Vector3d cam_pos = T_world_ego_cam.translation();
  const Eigen::Vector2d cam_xy(cam_pos.x(), cam_pos.y());
  const double t_sec = static_cast<double>(t_exp_mid_us) * 1e-6;
  const DualPolarityMaterial base_m =
      lookup_semantic_material(SemanticTokenId::kSpatialGeofenceBoundary, profile);
  auto& quads = out_batch.translucent_quads_enu;

  // Subdivide each polygon wall edge into ~2.0 m panels and reveal ONLY panels near the drone!
  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d a = fence.vertices_enu_xy_m[i];
    const Eigen::Vector2d b = fence.vertices_enu_xy_m[(i + 1u) % n];
    const Eigen::Vector2d ab = b - a;
    const double edge_len = ab.norm();
    if (edge_len < 0.2) continue;

    const int panels = std::clamp(static_cast<int>(std::ceil(edge_len / 2.0)), 1, 64);
    for (int p = 0; p < panels; ++p) {
      const double u0 = static_cast<double>(p) / panels;
      const double u1 = static_cast<double>(p + 1) / panels;
      const Eigen::Vector2d p0_xy = a + u0 * ab;
      const Eigen::Vector2d p1_xy = a + u1 * ab;
      const Eigen::Vector2d mid_xy = 0.5 * (p0_xy + p1_xy);

      const float d_horiz = static_cast<float>((mid_xy - cam_xy).norm());
      if (d_horiz >= fence.reveal_outer_distance_m) continue;

      const float prox =
          1.0f - curves::smoothstep(fence.reveal_full_distance_m, fence.reveal_outer_distance_m, d_horiz);
      const float pulse =
          (prox > 0.65f) ? (0.78f + 0.22f * static_cast<float>(std::sin(t_sec * 12.0))) : 1.0f;
      const float vis = prox * pulse;
      if (vis <= 0.02f) continue;

      DualPolarityMaterial wm = base_m;
      wm.core_alpha *= vis;
      wm.corona_alpha *= vis;
      wm.chassis_alpha *= 0.65f * vis;

      const float z_lo = std::max(fence.floor_z_enu_m, static_cast<float>(cam_pos.z()) - 3.5f);
      const float z_hi =
          std::min(fence.floor_z_enu_m + fence.curtain_height_m, static_cast<float>(cam_pos.z()) + 3.5f);
      if (z_hi <= z_lo + 0.3f) continue;

      const Eigen::Vector3f b0(static_cast<float>(p0_xy.x()), static_cast<float>(p0_xy.y()), z_lo);
      const Eigen::Vector3f b1(static_cast<float>(p1_xy.x()), static_cast<float>(p1_xy.y()), z_lo);
      const Eigen::Vector3f t0(static_cast<float>(p0_xy.x()), static_cast<float>(p0_xy.y()), z_hi);
      const Eigen::Vector3f t1(static_cast<float>(p1_xy.x()), static_cast<float>(p1_xy.y()), z_hi);

      // Horizontal hazard rails + vertical tension post + diagonal caution slash
      emit_feathered_filament_3d(cam_pos, b0, b1, 0.015f, 0.046f, wm, quads, false);
      emit_feathered_filament_3d(cam_pos, t0, t1, 0.015f, 0.046f, wm, quads, false);
      emit_feathered_filament_3d(
          cam_pos, 0.5f * (b0 + t0), 0.5f * (b1 + t1), 0.018f, 0.054f, wm, quads, true);
      emit_feathered_filament_3d(cam_pos, b0, t0, 0.012f, 0.036f, wm, quads, false);
      if ((p % 2) == 0) {
        DualPolarityMaterial slash_m = wm;
        slash_m.core_alpha *= 0.65f;
        emit_feathered_filament_3d(cam_pos, b0, t1, 0.011f, 0.032f, slash_m, quads, false);
      }
    }
  }
}

void PickupAndSpatialVisualSystem::emit_spatial_marker(
    const Sophus::SE3d& T_world_ego_cam,
    std::uint64_t t_exp_mid_us,
    const SpatialEnvironmentMarker& marker,
    AmbientExposureProfile profile,
    WorldlockRenderBatch& out_batch) {
  float life_fade = 1.0f;
  float age_s = 0.0f;
  if (marker.lifetime_s > 0.0f && t_exp_mid_us >= marker.t_created_exp_us) {
    age_s = static_cast<float>(t_exp_mid_us - marker.t_created_exp_us) * 1e-6f;
    if (age_s > marker.lifetime_s) return;
    life_fade = curves::ease_out_cubic(std::min(1.0f, age_s / 0.18f)) *
                (1.0f - curves::smoothstep(marker.lifetime_s - 0.55f, marker.lifetime_s, age_s));
  }

  SemanticTokenId tok = SemanticTokenId::kSpatialWaypoint;
  if (marker.kind == SpatialMarkerKind::kSharedPointOfInterest) {
    tok = SemanticTokenId::kPeerFriendly;
  } else if (marker.kind == SpatialMarkerKind::kObjectiveBeacon) {
    tok = SemanticTokenId::kPickupObjectiveRelic;
  } else if (marker.kind == SpatialMarkerKind::kWorldNotification) {
    tok = SemanticTokenId::kRacePersonalBest;
  }

  const DualPolarityMaterial mat = lookup_semantic_material(tok, profile, life_fade);
  const Eigen::Vector3d cam_pos = T_world_ego_cam.translation();
  const double dist_m = (marker.anchor_enu_m - cam_pos).norm();
  const Eigen::Vector3f base = marker.anchor_enu_m.cast<float>();
  auto& quads = out_batch.translucent_quads_enu;

  if (marker.kind == SpatialMarkerKind::kWorldNotification) {
    // Floating upward world-space notification callout
    const Eigen::Vector3f pos = base + Eigen::Vector3f(0.0f, 0.0f, 0.55f * age_s);
    const float gh = curves::angular_clamped_world_size(dist_m, 0.015f, 0.16f, 1.05f);
    emit_world_billboard_label_3d(cam_pos, pos, marker.label, gh, mat, true, quads);
    return;
  }

  // Waypoint / Shared POI / Objective Beacon
  emit_vertical_light_pillar_enu(
      cam_pos, base, 0.48f, 0.16f, std::max(2.0f, marker.pillar_height_m), mat, quads);
  emit_dual_polarity_arc_ring_3d(
      cam_pos, base + Eigen::Vector3f(0, 0, 0.05f),
      Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
      0.95f, 0.95f, 0.018f, 0.052f,
      0.0f, 2.0f * static_cast<float>(std::numbers::pi), 24, mat, quads, true);

  if (marker.kind == SpatialMarkerKind::kSharedPointOfInterest) {
    const double t_sec = static_cast<double>(t_exp_mid_us) * 1e-6;
    const float ping = static_cast<float>(std::fmod(t_sec * 0.9, 1.0));
    DualPolarityMaterial pm = mat;
    pm.core_alpha *= (1.0f - ping);
    pm.corona_alpha *= (1.0f - ping);
    emit_dual_polarity_arc_ring_3d(
        cam_pos, base + Eigen::Vector3f(0, 0, 0.06f),
        Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
        0.95f + 2.2f * ping, 0.95f + 2.2f * ping, 0.016f, 0.048f,
        0.0f, 2.0f * static_cast<float>(std::numbers::pi), 28, pm, quads, false);
  }

  char lbl[64]{};
  std::snprintf(lbl, sizeof(lbl), "%s  %.0fm", marker.label.c_str(), dist_m);
  const float gh = curves::angular_clamped_world_size(dist_m, 0.013f, 0.15f, 0.95f);
  emit_world_billboard_label_3d(
      cam_pos, base + Eigen::Vector3f(0.0f, 0.0f, 2.35f), lbl, gh, mat, true, quads);
}

void PickupAndSpatialVisualSystem::emit_all(
    const Sophus::SE3d& T_world_ego_cam,
    std::uint64_t t_exp_mid_us,
    const SpatialEnvironmentVisualState& state,
    AmbientExposureProfile profile,
    WorldlockRenderBatch& out_batch) {
  for (const auto& p : state.pickups) {
    emit_pickup_node(T_world_ego_cam, t_exp_mid_us, p, profile, out_batch);
  }
  for (const auto& f : state.geofences) {
    emit_geofence_boundary(T_world_ego_cam, t_exp_mid_us, f, profile, out_batch);
  }
  for (const auto& m : state.markers) {
    emit_spatial_marker(T_world_ego_cam, t_exp_mid_us, m, profile, out_batch);
  }
  if (state.phase_wave.active && t_exp_mid_us >= state.phase_wave.t_trigger_exp_us) {
    const float age_s =
        static_cast<float>(t_exp_mid_us - state.phase_wave.t_trigger_exp_us) * 1e-6f;
    if (age_s <= state.phase_wave.duration_s) {
      const float u = age_s / std::max(0.1f, state.phase_wave.duration_s);
      const float r = state.phase_wave.max_radius_m * curves::ease_out_cubic(u);
      const DualPolarityMaterial wm =
          lookup_semantic_material(state.phase_wave.token, profile, 1.0f - u);
      emit_dual_polarity_arc_ring_3d(
          T_world_ego_cam.translation(),
          state.phase_wave.origin_enu_m.cast<float>() + Eigen::Vector3f(0, 0, 0.4f),
          Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(),
          r, r, 0.06f, 0.24f,
          0.0f, 2.0f * static_cast<float>(std::numbers::pi), 48, wm,
          out_batch.translucent_quads_enu, false);
    }
  }
}

}  // namespace ar_fpv::visual_design
