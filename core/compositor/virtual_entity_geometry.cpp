#include "virtual_entity_geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include <Eigen/Geometry>

namespace ar_fpv {
namespace {

constexpr double kGoldenAngleRad = 2.39996322972865332;

double wrap_two_pi(double rad) noexcept {
  const double two_pi = 2.0 * std::numbers::pi;
  double r = std::fmod(rad, two_pi);
  if (r < 0.0) r += two_pi;
  return r;
}

Eigen::Vector4f clamp_rgba(const Eigen::Vector4f& c) noexcept {
  return Eigen::Vector4f(
      std::clamp(c.x(), 0.0f, 1.0f),
      std::clamp(c.y(), 0.0f, 1.0f),
      std::clamp(c.z(), 0.0f, 1.0f),
      std::clamp(c.w(), 0.0f, 1.0f));
}

// Appends a 12-triangle axis-aligned 3D box [x0,x1] x [y0,y1] x [z0,z1] in local entity coordinates,
// transformed into world ENU via T_world_vis, with subtly brighter front (-X entry face) shading so
// pilots immediately perceive 3D depth and entry direction.
void append_transformed_box(
    const Sophus::SE3d& T_world_vis,
    float x0,
    float x1,
    float y0,
    float y1,
    float z0,
    float z1,
    const Eigen::Vector4f& front_rgba,
    const Eigen::Vector4f& side_rgba,
    const Eigen::Vector4f& back_rgba,
    std::vector<ColoredVertexEnu>& out_tris) {
  const Eigen::Matrix3f R = T_world_vis.so3().matrix().cast<float>();
  const Eigen::Vector3f t = T_world_vis.translation().cast<float>();

  auto xf = [&](float lx, float ly, float lz) noexcept -> Eigen::Vector3f {
    return R * Eigen::Vector3f(lx, ly, lz) + t;
  };

  auto add_quad = [&](const Eigen::Vector3f& a,
                      const Eigen::Vector3f& b,
                      const Eigen::Vector3f& c,
                      const Eigen::Vector3f& d,
                      const Eigen::Vector4f& col) {
    out_tris.push_back({a, col});
    out_tris.push_back({b, col});
    out_tris.push_back({c, col});
    out_tris.push_back({a, col});
    out_tris.push_back({c, col});
    out_tris.push_back({d, col});
  };

  const Eigen::Vector3f v000 = xf(x0, y0, z0);
  const Eigen::Vector3f v010 = xf(x0, y1, z0);
  const Eigen::Vector3f v011 = xf(x0, y1, z1);
  const Eigen::Vector3f v001 = xf(x0, y0, z1);

  const Eigen::Vector3f v100 = xf(x1, y0, z0);
  const Eigen::Vector3f v110 = xf(x1, y1, z0);
  const Eigen::Vector3f v111 = xf(x1, y1, z1);
  const Eigen::Vector3f v101 = xf(x1, y0, z1);

  // Entry face (-X, seen when approaching from x < 0 flying toward +X)
  add_quad(v000, v010, v011, v001, front_rgba);
  // Exit face (+X)
  add_quad(v110, v100, v101, v111, back_rgba);
  // Inner/outer Y & Z faces
  add_quad(v000, v100, v101, v001, side_rgba);
  add_quad(v110, v010, v011, v111, side_rgba);
  add_quad(v001, v011, v111, v101, side_rgba);
  add_quad(v100, v110, v010, v000, side_rgba);
}

}  // namespace

EntityAnimationSpec EntityAnimationSpec::static_none() noexcept {
  EntityAnimationSpec s{};
  s.mode = EntityAnimationMode::kStatic;
  s.bob_amp_m = 0.0;
  s.scale_amp_ratio = 0.0;
  s.corner_pulse_m = 0.0;
  s.emissive_pulse_ratio = 0.0;
  return s;
}

EntityAnimationSpec EntityAnimationSpec::floating_default(int sequence_idx) noexcept {
  EntityAnimationSpec s{};
  s.mode = EntityAnimationMode::kFloatingBobAndBreathe;
  s.bob_amp_m = 0.045;
  s.bob_freq_hz = 0.45;
  s.scale_amp_ratio = 0.025;
  s.scale_freq_hz = 0.60;
  s.corner_pulse_m = 0.035;
  s.emissive_pulse_ratio = 0.08;
  s.phase_offset_rad = wrap_two_pi(static_cast<double>(std::max(0, sequence_idx)) * kGoldenAngleRad);
  return s;
}

EntityAnimationSpec EntityAnimationSpec::grounded_default(int sequence_idx) noexcept {
  EntityAnimationSpec s{};
  s.mode = EntityAnimationMode::kGroundedBreathe;
  s.bob_amp_m = 0.035;
  s.bob_freq_hz = 0.42;
  s.scale_amp_ratio = 0.022;
  s.scale_freq_hz = 0.58;
  s.corner_pulse_m = 0.032;
  s.emissive_pulse_ratio = 0.08;
  s.phase_offset_rad = wrap_two_pi(static_cast<double>(std::max(0, sequence_idx)) * kGoldenAngleRad);
  return s;
}

EntityAnimationSpec EntityAnimationSpec::spin_pickup_default(int sequence_idx) noexcept {
  EntityAnimationSpec s{};
  s.mode = EntityAnimationMode::kSpinAndBob;
  s.bob_amp_m = 0.055;
  s.bob_freq_hz = 0.65;
  s.scale_amp_ratio = 0.045;
  s.scale_freq_hz = 0.90;
  s.corner_pulse_m = 0.020;
  s.emissive_pulse_ratio = 0.12;
  s.spin_deg_s = 48.0;
  s.phase_offset_rad = wrap_two_pi(static_cast<double>(std::max(0, sequence_idx)) * kGoldenAngleRad);
  return s;
}

nlohmann::json EntityAnimationSpec::to_json() const {
  return {
      {"mode", VirtualEntityGeometryBuilder::animation_mode_to_string(mode)},
      {"bob_amp_m", bob_amp_m},
      {"bob_freq_hz", bob_freq_hz},
      {"scale_amp_ratio", scale_amp_ratio},
      {"scale_freq_hz", scale_freq_hz},
      {"corner_pulse_m", corner_pulse_m},
      {"emissive_pulse_ratio", emissive_pulse_ratio},
      {"spin_deg_s", spin_deg_s},
      {"phase_offset_rad", phase_offset_rad},
  };
}

EntityAnimationSpec EntityAnimationSpec::from_json(const nlohmann::json& j, int fallback_seq_idx) {
  if (!j.is_object() || j.empty()) {
    return EntityAnimationSpec::static_none();
  }
  EntityAnimationSpec s{};
  s.mode = VirtualEntityGeometryBuilder::animation_mode_from_string(
      j.value("mode", std::string("none")));
  const double default_phase =
      wrap_two_pi(static_cast<double>(std::max(0, fallback_seq_idx)) * kGoldenAngleRad);
  s.bob_amp_m = j.value("bob_amp_m", (s.mode == EntityAnimationMode::kStatic) ? 0.0 : 0.045);
  s.bob_freq_hz = j.value("bob_freq_hz", 0.45);
  s.scale_amp_ratio =
      j.value("scale_amp_ratio", (s.mode == EntityAnimationMode::kStatic) ? 0.0 : 0.025);
  s.scale_freq_hz = j.value("scale_freq_hz", 0.60);
  s.corner_pulse_m =
      j.value("corner_pulse_m", (s.mode == EntityAnimationMode::kStatic) ? 0.0 : 0.035);
  s.emissive_pulse_ratio =
      j.value("emissive_pulse_ratio", (s.mode == EntityAnimationMode::kStatic) ? 0.0 : 0.08);
  s.spin_deg_s = j.value("spin_deg_s", 40.0);
  s.phase_offset_rad = j.value("phase_offset_rad", default_phase);
  return s;
}

std::string VirtualEntityGeometryBuilder::animation_mode_to_string(EntityAnimationMode mode) {
  switch (mode) {
    case EntityAnimationMode::kFloatingBobAndBreathe:
      return "floating_bob_and_breathe";
    case EntityAnimationMode::kGroundedBreathe:
      return "grounded_breathe";
    case EntityAnimationMode::kSpinAndBob:
      return "spin_and_bob";
    case EntityAnimationMode::kStatic:
    default:
      return "none";
  }
}

EntityAnimationMode VirtualEntityGeometryBuilder::animation_mode_from_string(
    const std::string& s) noexcept {
  if (s == "floating_bob_and_breathe" || s == "floating") {
    return EntityAnimationMode::kFloatingBobAndBreathe;
  }
  if (s == "grounded_breathe" || s == "grounded") {
    return EntityAnimationMode::kGroundedBreathe;
  }
  if (s == "spin_and_bob" || s == "spin") {
    return EntityAnimationMode::kSpinAndBob;
  }
  return EntityAnimationMode::kStatic;
}

EvaluatedEntityAnimation VirtualEntityGeometryBuilder::evaluate_animation(
    const VirtualSceneEntity& entity,
    std::uint64_t t_exp_mid_us) noexcept {
  EvaluatedEntityAnimation out{};
  out.T_world_visual_enu = entity.T_world_entity_enu;

  const EntityAnimationSpec& a = entity.animation;
  if (a.mode == EntityAnimationMode::kStatic) {
    return out;
  }

  const double t_s = static_cast<double>(t_exp_mid_us) * 1e-6;
  const double two_pi = 2.0 * std::numbers::pi;
  const double w_bob = two_pi * a.bob_freq_hz * t_s + a.phase_offset_rad;
  const double w_scl = two_pi * a.scale_freq_hz * t_s + a.phase_offset_rad + (std::numbers::pi / 3.0);
  const double s_wave = std::sin(w_scl);

  if (a.mode == EntityAnimationMode::kFloatingBobAndBreathe) {
    out.world_z_offset_m = a.bob_amp_m * std::sin(w_bob);
    const float sc = static_cast<float>(std::max(0.25, 1.0 + a.scale_amp_ratio * s_wave));
    out.scale_y = sc;
    out.scale_z = sc;
    out.corner_expand_m = static_cast<float>(0.5 * a.corner_pulse_m * (1.0 + s_wave));
    out.emissive_gain = static_cast<float>(std::max(0.2, 1.0 + a.emissive_pulse_ratio * s_wave));
  } else if (a.mode == EntityAnimationMode::kGroundedBreathe) {
    // Strictly non-negative vertical float + upward-only vertical scale expansion so the bottom
    // foot of a ground-snapped gate never penetrates below z_terrain into the .glb Z-buffer!
    out.world_z_offset_m = 0.5 * std::max(0.0, a.bob_amp_m) * (1.0 - std::cos(w_bob));
    const double non_neg_breath = 0.5 * (1.0 + s_wave);  // in [0, 1]
    out.scale_y = static_cast<float>(std::max(0.25, 1.0 + a.scale_amp_ratio * s_wave));
    out.scale_z = static_cast<float>(1.0 + std::max(0.0, a.scale_amp_ratio) * non_neg_breath);
    out.grounded_base_shift_z_m = (out.scale_z - 1.0f) * entity.half_height_m;
    out.corner_expand_m = static_cast<float>(std::max(0.0, a.corner_pulse_m) * non_neg_breath);
    out.emissive_gain = static_cast<float>(std::max(0.2, 1.0 + a.emissive_pulse_ratio * s_wave));
  } else if (a.mode == EntityAnimationMode::kSpinAndBob) {
    out.world_z_offset_m = a.bob_amp_m * std::sin(w_bob);
    out.local_spin_rad =
        wrap_two_pi((a.spin_deg_s * (std::numbers::pi / 180.0)) * t_s + a.phase_offset_rad);
    const float sc = static_cast<float>(std::max(0.25, 1.0 + a.scale_amp_ratio * s_wave));
    out.scale_y = sc;
    out.scale_z = sc;
    out.corner_expand_m = static_cast<float>(0.5 * a.corner_pulse_m * (1.0 + s_wave));
    out.emissive_gain = static_cast<float>(std::max(0.2, 1.0 + a.emissive_pulse_ratio * s_wave));
  }

  Eigen::Vector3d t_vis = entity.T_world_entity_enu.translation();
  t_vis.z() += out.world_z_offset_m;
  Sophus::SO3d R_vis = entity.T_world_entity_enu.so3();
  if (std::abs(out.local_spin_rad) > 1e-9) {
    R_vis = R_vis * Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, out.local_spin_rad));
  }
  out.T_world_visual_enu = Sophus::SE3d(R_vis.unit_quaternion(), t_vis);
  return out;
}

void VirtualEntityGeometryBuilder::append_entity_triangles(
    const VirtualSceneEntity& entity,
    std::uint64_t t_exp_mid_us,
    std::vector<ColoredVertexEnu>& out_tris) {
  const EvaluatedEntityAnimation ev = evaluate_animation(entity, t_exp_mid_us);

  Eigen::Vector4f base_col = entity.emissive_rgba;
  if (entity.highlight == EntityHighlightState::kNextTarget) {
    base_col = Eigen::Vector4f(0.10f, 1.00f, 0.88f, 1.0f);
  } else if (entity.highlight == EntityHighlightState::kClearedPulse) {
    base_col = Eigen::Vector4f(0.30f, 1.00f, 0.42f, 1.0f);
  } else if (entity.highlight == EntityHighlightState::kUpcoming) {
    base_col.x() *= 0.62f;
    base_col.y() *= 0.62f;
    base_col.z() *= 0.62f;
    base_col.w() *= 0.78f;
  }

  const Eigen::Vector4f front_col = clamp_rgba(Eigen::Vector4f(
      base_col.x() * ev.emissive_gain,
      base_col.y() * ev.emissive_gain,
      base_col.z() * ev.emissive_gain,
      base_col.w()));
  const Eigen::Vector4f side_col = clamp_rgba(Eigen::Vector4f(
      front_col.x() * 0.82f, front_col.y() * 0.82f, front_col.z() * 0.82f, front_col.w()));
  const Eigen::Vector4f back_col = clamp_rgba(Eigen::Vector4f(
      front_col.x() * 0.46f, front_col.y() * 0.46f, front_col.z() * 0.46f, front_col.w()));
  const Eigen::Vector4f accent_col = clamp_rgba(Eigen::Vector4f(
      std::min(1.0f, front_col.x() * 0.45f + 0.55f),
      std::min(1.0f, front_col.y() * 0.45f + 0.55f),
      std::min(1.0f, front_col.z() * 0.45f + 0.55f),
      front_col.w()));

  const float hw = entity.half_width_m * ev.scale_y;
  const float hh = entity.half_height_m * ev.scale_z;
  const float z_shift = ev.grounded_base_shift_z_m;
  const float bt = std::max(0.05f, entity.bar_thickness_m);
  const float hd = 0.5f * std::max(0.04f, entity.depth_thickness_m);

  if (entity.shape_kind == "dive_ring") {
    // 16-segment octagonal/circular 3D dive ring in local YZ plane
    constexpr int kSegs = 16;
    const float r_outer_y = hw;
    const float r_outer_z = hh;
    const float r_inner_y = std::max(0.15f, hw - bt);
    const float r_inner_z = std::max(0.15f, hh - bt);
    const Eigen::Matrix3f R = ev.T_world_visual_enu.so3().matrix().cast<float>();
    const Eigen::Vector3f t = ev.T_world_visual_enu.translation().cast<float>();
    auto xf = [&](float lx, float ly, float lz) noexcept -> Eigen::Vector3f {
      return R * Eigen::Vector3f(lx, ly, lz + z_shift) + t;
    };
    for (int i = 0; i < kSegs; ++i) {
      const float a0 = static_cast<float>(2.0 * std::numbers::pi * i / kSegs);
      const float a1 = static_cast<float>(2.0 * std::numbers::pi * (i + 1) / kSegs);
      const float c0 = std::cos(a0), s0 = std::sin(a0);
      const float c1 = std::cos(a1), s1 = std::sin(a1);
      const Eigen::Vector3f fo0 = xf(-hd, r_outer_y * c0, r_outer_z * s0);
      const Eigen::Vector3f fo1 = xf(-hd, r_outer_y * c1, r_outer_z * s1);
      const Eigen::Vector3f fi0 = xf(-hd, r_inner_y * c0, r_inner_z * s0);
      const Eigen::Vector3f fi1 = xf(-hd, r_inner_y * c1, r_inner_z * s1);

      const Eigen::Vector3f bo0 = xf(+hd, r_outer_y * c0, r_outer_z * s0);
      const Eigen::Vector3f bo1 = xf(+hd, r_outer_y * c1, r_outer_z * s1);
      const Eigen::Vector3f bi0 = xf(+hd, r_inner_y * c0, r_inner_z * s0);
      const Eigen::Vector3f bi1 = xf(+hd, r_inner_y * c1, r_inner_z * s1);

      auto quad = [&](const Eigen::Vector3f& p0,
                      const Eigen::Vector3f& p1,
                      const Eigen::Vector3f& p2,
                      const Eigen::Vector3f& p3,
                      const Eigen::Vector4f& col) {
        out_tris.push_back({p0, col});
        out_tris.push_back({p1, col});
        out_tris.push_back({p2, col});
        out_tris.push_back({p0, col});
        out_tris.push_back({p2, col});
        out_tris.push_back({p3, col});
      };
      quad(fi0, fo0, fo1, fi1, (i % 4 == 0) ? accent_col : front_col);
      quad(bo0, bi0, bi1, bo1, back_col);
      quad(fo0, bo0, bo1, fo1, side_col);
      quad(bi0, fi0, fi1, bi1, side_col);
    }
    return;
  }

  if (entity.shape_kind == "octahedron") {
    // Compact 8-face diamond crystal (v2 pickup / beacon preview)
    const Eigen::Matrix3f R = ev.T_world_visual_enu.so3().matrix().cast<float>();
    const Eigen::Vector3f t = ev.T_world_visual_enu.translation().cast<float>();
    auto xf = [&](float lx, float ly, float lz) noexcept -> Eigen::Vector3f {
      return R * Eigen::Vector3f(lx, ly, lz + z_shift) + t;
    };
    const float rx = std::max(0.25f, 0.6f * hw);
    const float ry = std::max(0.25f, 0.6f * hw);
    const float rz = std::max(0.35f, 0.8f * hh);
    const Eigen::Vector3f top = xf(0.0f, 0.0f, +rz);
    const Eigen::Vector3f bot = xf(0.0f, 0.0f, -rz);
    const std::array<Eigen::Vector3f, 4> eq = {
        xf(+rx, 0.0f, 0.0f), xf(0.0f, +ry, 0.0f), xf(-rx, 0.0f, 0.0f), xf(0.0f, -ry, 0.0f)};
    for (int i = 0; i < 4; ++i) {
      const Eigen::Vector3f& a = eq[static_cast<std::size_t>(i)];
      const Eigen::Vector3f& b = eq[static_cast<std::size_t>((i + 1) % 4)];
      out_tris.push_back({top, (i % 2 == 0) ? front_col : accent_col});
      out_tris.push_back({a, (i % 2 == 0) ? front_col : accent_col});
      out_tris.push_back({b, (i % 2 == 0) ? front_col : accent_col});
      out_tris.push_back({bot, side_col});
      out_tris.push_back({b, side_col});
      out_tris.push_back({a, side_col});
    }
    return;
  }

  // Standard hollow 3D race gate ("rect_gate") and Start/Finish Arch ("start_arch")
  const float yl = -hw;
  const float yr = +hw;
  const float zb = -hh + z_shift;
  const float zt = +hh + z_shift;

  // Left, Right, Top bars (and Bottom bar unless start_arch leaves ground open)
  append_transformed_box(
      ev.T_world_visual_enu, -hd, +hd, yl, yl + bt, zb, zt, front_col, side_col, back_col, out_tris);
  append_transformed_box(
      ev.T_world_visual_enu, -hd, +hd, yr - bt, yr, zb, zt, front_col, side_col, back_col, out_tris);
  append_transformed_box(
      ev.T_world_visual_enu, -hd, +hd, yl + bt, yr - bt, zt - bt, zt, front_col, side_col, back_col, out_tris);
  if (entity.shape_kind != "start_arch") {
    append_transformed_box(
        ev.T_world_visual_enu, -hd, +hd, yl + bt, yr - bt, zb, zb + bt, front_col, side_col, back_col, out_tris);
  } else {
    // Start/Finish arch top banner crown
    append_transformed_box(
        ev.T_world_visual_enu, -hd * 1.15f, +hd * 1.15f, yl - 0.15f, yr + 0.15f, zt, zt + 0.55f * bt,
        accent_col, front_col, back_col, out_tris);
  }

  // Articulated breathing outer corner brackets (subtly expand/contract on animated entities)
  if (ev.corner_expand_m > 1e-4f || entity.highlight == EntityHighlightState::kNextTarget) {
    const float ce = ev.corner_expand_m + 0.04f;
    const float arm = std::min(0.42f, 0.30f * std::min(hw, hh));
    const float tk = 0.36f * bt;
    const float x_f = -hd - 0.03f;
    const float x_b = -hd + 0.04f;
    // Top-left & Top-right brackets
    append_transformed_box(
        ev.T_world_visual_enu, x_f, x_b, yl - ce, yl - ce + arm, zt + ce - tk, zt + ce,
        accent_col, front_col, back_col, out_tris);
    append_transformed_box(
        ev.T_world_visual_enu, x_f, x_b, yr + ce - arm, yr + ce, zt + ce - tk, zt + ce,
        accent_col, front_col, back_col, out_tris);
    // Bottom-left & Bottom-right brackets (kept >= zb when grounded)
    const float zb_br = (entity.animation.mode == EntityAnimationMode::kGroundedBreathe) ? zb : (zb - ce);
    append_transformed_box(
        ev.T_world_visual_enu, x_f, x_b, yl - ce, yl - ce + arm, zb_br, zb_br + tk,
        accent_col, front_col, back_col, out_tris);
    append_transformed_box(
        ev.T_world_visual_enu, x_f, x_b, yr + ce - arm, yr + ce, zb_br, zb_br + tk,
        accent_col, front_col, back_col, out_tris);
  }
}

void VirtualEntityGeometryBuilder::build_scene_triangles(
    const std::vector<VirtualSceneEntity>& entities,
    std::uint64_t t_exp_mid_us,
    std::vector<ColoredVertexEnu>& out_tris) {
  out_tris.clear();
  out_tris.reserve(entities.size() * 192u);
  for (const auto& e : entities) {
    append_entity_triangles(e, t_exp_mid_us, out_tris);
  }
}

std::vector<VirtualSceneEntity> VirtualEntityGeometryBuilder::load_entities_from_manifest_json(
    const nlohmann::json& man) {
  std::vector<VirtualSceneEntity> out;
  if (man.contains("scenario_entities") && man.at("scenario_entities").is_array()) {
    int fallback_seq = 0;
    for (const auto& ej : man.at("scenario_entities")) {
      VirtualSceneEntity e{};
      e.instance_id = ej.value("instance_id", "ent_" + std::to_string(fallback_seq));
      e.sequence_index = ej.value("sequence_index", fallback_seq);
      e.def_id = ej.value("def_id", std::string("gate.standard_2p5m"));
      e.category = ej.value("category", std::string("gate"));
      e.shape_kind = ej.value("shape_kind", std::string("rect_gate"));

      Eigen::Vector3d pos(0.0, 0.0, 0.0);
      if (ej.contains("pos_enu_m") && ej.at("pos_enu_m").size() == 3u) {
        pos.x() = ej.at("pos_enu_m").at(0).get<double>();
        pos.y() = ej.at("pos_enu_m").at(1).get<double>();
        pos.z() = ej.at("pos_enu_m").at(2).get<double>();
      }
      Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
      if (ej.contains("quat_enu_xyzw") && ej.at("quat_enu_xyzw").size() == 4u) {
        q = Eigen::Quaterniond(
            ej.at("quat_enu_xyzw").at(3).get<double>(),
            ej.at("quat_enu_xyzw").at(0).get<double>(),
            ej.at("quat_enu_xyzw").at(1).get<double>(),
            ej.at("quat_enu_xyzw").at(2).get<double>());
        if (q.squaredNorm() > 1e-12) {
          q.normalize();
        } else {
          q = Eigen::Quaterniond::Identity();
        }
      }
      e.T_world_entity_enu = Sophus::SE3d(q, pos);
      e.half_width_m = ej.value("half_width_m", 1.65f);
      e.half_height_m = ej.value("half_height_m", 1.55f);
      e.bar_thickness_m = ej.value("bar_thickness_m", 0.32f);
      e.depth_thickness_m = ej.value("depth_thickness_m", 0.22f);
      if (ej.contains("rgba") && ej.at("rgba").size() == 4u) {
        e.emissive_rgba = Eigen::Vector4f(
            ej.at("rgba").at(0).get<float>(),
            ej.at("rgba").at(1).get<float>(),
            ej.at("rgba").at(2).get<float>(),
            ej.at("rgba").at(3).get<float>());
      }
      if (ej.contains("animation")) {
        e.animation = EntityAnimationSpec::from_json(ej.at("animation"), e.sequence_index);
      } else {
        e.animation = EntityAnimationSpec::static_none();
      }
      out.push_back(std::move(e));
      ++fallback_seq;
    }
    return out;
  }

  if (man.contains("virtual_race_gates") && man.at("virtual_race_gates").is_array()) {
    int seq = 0;
    for (const auto& gj : man.at("virtual_race_gates")) {
      VirtualSceneEntity e{};
      const int gid = gj.value("gate_id", seq);
      e.instance_id = "gate_" + std::to_string(gid);
      e.sequence_index = seq;
      const double x = gj.value("x_enu_m", 0.0);
      const double y = gj.value("y_enu_m", 0.0);
      const double z = gj.value("z_enu_m", 2.0);
      Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
      if (gj.contains("quat_enu_xyzw") && gj.at("quat_enu_xyzw").size() == 4u) {
        q = Eigen::Quaterniond(
            gj.at("quat_enu_xyzw").at(3).get<double>(),
            gj.at("quat_enu_xyzw").at(0).get<double>(),
            gj.at("quat_enu_xyzw").at(1).get<double>(),
            gj.at("quat_enu_xyzw").at(2).get<double>());
        if (q.squaredNorm() > 1e-12) q.normalize();
      } else if (gj.contains("yaw_enu_deg")) {
        const double yaw_rad = gj.at("yaw_enu_deg").get<double>() * (std::numbers::pi / 180.0);
        q = Eigen::Quaterniond(Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()));
      }
      e.T_world_entity_enu = Sophus::SE3d(q, Eigen::Vector3d(x, y, z));
      e.half_width_m = gj.value("half_width_m", 1.65f);
      e.half_height_m = gj.value("half_height_m", 1.55f);
      e.bar_thickness_m = gj.value("bar_thickness_m", 0.34f);
      if (gj.contains("rgba") && gj.at("rgba").size() == 4u) {
        e.emissive_rgba = Eigen::Vector4f(
            gj.at("rgba").at(0).get<float>(),
            gj.at("rgba").at(1).get<float>(),
            gj.at("rgba").at(2).get<float>(),
            gj.at("rgba").at(3).get<float>());
      }
      if (gj.contains("animation")) {
        e.animation = EntityAnimationSpec::from_json(gj.at("animation"), seq);
      } else {
        e.animation = EntityAnimationSpec::static_none();
      }
      out.push_back(std::move(e));
      ++seq;
    }
  }
  return out;
}

}  // namespace ar_fpv
