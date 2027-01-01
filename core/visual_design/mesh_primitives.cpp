#include "ar_fpv/visual_design/mesh_primitives.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <numbers>

namespace ar_fpv::visual_design {
namespace {

struct StrokeSeg {
  float x0, y0, x1, y1;
};

struct VectorGlyph {
  float advance = 0.72f;
  int count = 0;
  std::array<StrokeSeg, 8> segs{};
};

// Clean aerospace geometric stroke font in normalized [0..w] x [0..1] cell coordinates
// (y = 0 top, y = 1 baseline). Digits use fixed tabular advance (0.72) so live timers never jitter.
VectorGlyph lookup_vector_glyph(char raw_c) noexcept {
  const char c = static_cast<char>(std::toupper(static_cast<unsigned char>(raw_c)));
  auto G = [](float adv, std::initializer_list<StrokeSeg> list) noexcept {
    VectorGlyph g{};
    g.advance = adv;
    int i = 0;
    for (const auto& s : list) {
      if (i < 8) g.segs[static_cast<std::size_t>(i++)] = s;
    }
    g.count = i;
    return g;
  };

  switch (c) {
    case '0':
      return G(0.72f, {{0.14f, 0.06f, 0.58f, 0.06f}, {0.58f, 0.06f, 0.58f, 0.94f},
                       {0.58f, 0.94f, 0.14f, 0.94f}, {0.14f, 0.94f, 0.14f, 0.06f},
                       {0.18f, 0.82f, 0.54f, 0.18f}});
    case '1':
      return G(0.72f, {{0.22f, 0.22f, 0.38f, 0.06f}, {0.38f, 0.06f, 0.38f, 0.94f},
                       {0.18f, 0.94f, 0.58f, 0.94f}});
    case '2':
      return G(0.72f, {{0.12f, 0.20f, 0.24f, 0.06f}, {0.24f, 0.06f, 0.52f, 0.06f},
                       {0.52f, 0.06f, 0.60f, 0.22f}, {0.60f, 0.22f, 0.56f, 0.42f},
                       {0.56f, 0.42f, 0.12f, 0.94f}, {0.12f, 0.94f, 0.60f, 0.94f}});
    case '3':
      return G(0.72f, {{0.14f, 0.08f, 0.56f, 0.08f}, {0.56f, 0.08f, 0.58f, 0.46f},
                       {0.26f, 0.48f, 0.58f, 0.48f}, {0.58f, 0.48f, 0.58f, 0.92f},
                       {0.58f, 0.92f, 0.14f, 0.92f}});
    case '4':
      return G(0.72f, {{0.48f, 0.06f, 0.10f, 0.64f}, {0.10f, 0.64f, 0.62f, 0.64f},
                       {0.48f, 0.06f, 0.48f, 0.94f}});
    case '5':
      return G(0.72f, {{0.56f, 0.08f, 0.14f, 0.08f}, {0.14f, 0.08f, 0.14f, 0.46f},
                       {0.14f, 0.46f, 0.56f, 0.46f}, {0.56f, 0.46f, 0.58f, 0.88f},
                       {0.58f, 0.88f, 0.14f, 0.92f}});
    case '6':
      return G(0.72f, {{0.54f, 0.08f, 0.18f, 0.08f}, {0.18f, 0.08f, 0.12f, 0.50f},
                       {0.12f, 0.50f, 0.14f, 0.92f}, {0.14f, 0.92f, 0.56f, 0.92f},
                       {0.56f, 0.92f, 0.56f, 0.50f}, {0.56f, 0.50f, 0.12f, 0.50f}});
    case '7':
      return G(0.72f, {{0.12f, 0.08f, 0.60f, 0.08f}, {0.60f, 0.08f, 0.26f, 0.94f}});
    case '8':
      return G(0.72f, {{0.16f, 0.08f, 0.56f, 0.08f}, {0.56f, 0.08f, 0.56f, 0.92f},
                       {0.56f, 0.92f, 0.16f, 0.92f}, {0.16f, 0.92f, 0.16f, 0.08f},
                       {0.16f, 0.48f, 0.56f, 0.48f}});
    case '9':
      return G(0.72f, {{0.14f, 0.08f, 0.56f, 0.08f}, {0.56f, 0.08f, 0.56f, 0.92f},
                       {0.56f, 0.92f, 0.18f, 0.92f}, {0.14f, 0.08f, 0.14f, 0.50f},
                       {0.14f, 0.50f, 0.56f, 0.50f}});
    case 'A':
      return G(0.74f, {{0.08f, 0.94f, 0.37f, 0.06f}, {0.37f, 0.06f, 0.66f, 0.94f},
                       {0.18f, 0.62f, 0.56f, 0.62f}});
    case 'B':
      return G(0.72f, {{0.12f, 0.06f, 0.12f, 0.94f}, {0.12f, 0.06f, 0.52f, 0.06f},
                       {0.52f, 0.06f, 0.56f, 0.48f}, {0.12f, 0.48f, 0.56f, 0.48f},
                       {0.56f, 0.48f, 0.58f, 0.94f}, {0.58f, 0.94f, 0.12f, 0.94f}});
    case 'C':
      return G(0.70f, {{0.58f, 0.14f, 0.46f, 0.06f}, {0.46f, 0.06f, 0.16f, 0.06f},
                       {0.16f, 0.06f, 0.12f, 0.94f}, {0.12f, 0.94f, 0.48f, 0.94f},
                       {0.48f, 0.94f, 0.58f, 0.84f}});
    case 'D':
      return G(0.72f, {{0.12f, 0.06f, 0.12f, 0.94f}, {0.12f, 0.06f, 0.46f, 0.06f},
                       {0.46f, 0.06f, 0.60f, 0.28f}, {0.60f, 0.28f, 0.60f, 0.72f},
                       {0.60f, 0.72f, 0.46f, 0.94f}, {0.46f, 0.94f, 0.12f, 0.94f}});
    case 'E':
      return G(0.68f, {{0.56f, 0.06f, 0.12f, 0.06f}, {0.12f, 0.06f, 0.12f, 0.94f},
                       {0.12f, 0.48f, 0.48f, 0.48f}, {0.12f, 0.94f, 0.56f, 0.94f}});
    case 'F':
      return G(0.66f, {{0.56f, 0.06f, 0.12f, 0.06f}, {0.12f, 0.06f, 0.12f, 0.94f},
                       {0.12f, 0.48f, 0.48f, 0.48f}});
    case 'G':
      return G(0.74f, {{0.58f, 0.14f, 0.16f, 0.06f}, {0.16f, 0.06f, 0.12f, 0.94f},
                       {0.12f, 0.94f, 0.58f, 0.94f}, {0.58f, 0.94f, 0.58f, 0.52f},
                       {0.36f, 0.52f, 0.58f, 0.52f}});
    case 'H':
      return G(0.72f, {{0.12f, 0.06f, 0.12f, 0.94f}, {0.58f, 0.06f, 0.58f, 0.94f},
                       {0.12f, 0.48f, 0.58f, 0.48f}});
    case 'I':
      return G(0.42f, {{0.21f, 0.06f, 0.21f, 0.94f}, {0.08f, 0.06f, 0.34f, 0.06f},
                       {0.08f, 0.94f, 0.34f, 0.94f}});
    case 'J':
      return G(0.64f, {{0.50f, 0.06f, 0.50f, 0.84f}, {0.50f, 0.84f, 0.36f, 0.94f},
                       {0.36f, 0.94f, 0.14f, 0.86f}});
    case 'K':
      return G(0.72f, {{0.12f, 0.06f, 0.12f, 0.94f}, {0.58f, 0.06f, 0.14f, 0.52f},
                       {0.24f, 0.44f, 0.60f, 0.94f}});
    case 'L':
      return G(0.66f, {{0.12f, 0.06f, 0.12f, 0.94f}, {0.12f, 0.94f, 0.56f, 0.94f}});
    case 'M':
      return G(0.84f, {{0.10f, 0.94f, 0.10f, 0.06f}, {0.10f, 0.06f, 0.42f, 0.58f},
                       {0.42f, 0.58f, 0.74f, 0.06f}, {0.74f, 0.06f, 0.74f, 0.94f}});
    case 'N':
      return G(0.74f, {{0.12f, 0.94f, 0.12f, 0.06f}, {0.12f, 0.06f, 0.60f, 0.94f},
                       {0.60f, 0.94f, 0.60f, 0.06f}});
    case 'O':
      return G(0.74f, {{0.16f, 0.06f, 0.58f, 0.06f}, {0.58f, 0.06f, 0.58f, 0.94f},
                       {0.58f, 0.94f, 0.16f, 0.94f}, {0.16f, 0.94f, 0.16f, 0.06f}});
    case 'P':
      return G(0.70f, {{0.12f, 0.94f, 0.12f, 0.06f}, {0.12f, 0.06f, 0.54f, 0.06f},
                       {0.54f, 0.06f, 0.54f, 0.50f}, {0.54f, 0.50f, 0.12f, 0.50f}});
    case 'Q':
      return G(0.76f, {{0.14f, 0.06f, 0.58f, 0.06f}, {0.58f, 0.06f, 0.58f, 0.88f},
                       {0.58f, 0.88f, 0.14f, 0.88f}, {0.14f, 0.88f, 0.14f, 0.06f},
                       {0.42f, 0.68f, 0.66f, 0.98f}});
    case 'R':
      return G(0.72f, {{0.12f, 0.94f, 0.12f, 0.06f}, {0.12f, 0.06f, 0.54f, 0.06f},
                       {0.54f, 0.06f, 0.54f, 0.48f}, {0.54f, 0.48f, 0.12f, 0.48f},
                       {0.34f, 0.48f, 0.60f, 0.94f}});
    case 'S':
      return G(0.70f, {{0.56f, 0.10f, 0.14f, 0.08f}, {0.14f, 0.08f, 0.14f, 0.48f},
                       {0.14f, 0.48f, 0.56f, 0.50f}, {0.56f, 0.50f, 0.56f, 0.92f},
                       {0.56f, 0.92f, 0.12f, 0.90f}});
    case 'T':
      return G(0.68f, {{0.06f, 0.06f, 0.62f, 0.06f}, {0.34f, 0.06f, 0.34f, 0.94f}});
    case 'U':
      return G(0.72f, {{0.12f, 0.06f, 0.12f, 0.92f}, {0.12f, 0.92f, 0.58f, 0.92f},
                       {0.58f, 0.92f, 0.58f, 0.06f}});
    case 'V':
      return G(0.72f, {{0.08f, 0.06f, 0.36f, 0.94f}, {0.36f, 0.94f, 0.64f, 0.06f}});
    case 'W':
      return G(0.86f, {{0.06f, 0.06f, 0.24f, 0.94f}, {0.24f, 0.94f, 0.43f, 0.38f},
                       {0.43f, 0.38f, 0.62f, 0.94f}, {0.62f, 0.94f, 0.80f, 0.06f}});
    case 'X':
      return G(0.72f, {{0.10f, 0.06f, 0.62f, 0.94f}, {0.62f, 0.06f, 0.10f, 0.94f}});
    case 'Y':
      return G(0.70f, {{0.08f, 0.06f, 0.35f, 0.50f}, {0.62f, 0.06f, 0.35f, 0.50f},
                       {0.35f, 0.50f, 0.35f, 0.94f}});
    case 'Z':
      return G(0.70f, {{0.10f, 0.06f, 0.60f, 0.06f}, {0.60f, 0.06f, 0.10f, 0.94f},
                       {0.10f, 0.94f, 0.60f, 0.94f}});
    case '.':
      return G(0.32f, {{0.13f, 0.84f, 0.19f, 0.84f}, {0.16f, 0.80f, 0.16f, 0.94f}});
    case ':':
      return G(0.34f, {{0.17f, 0.26f, 0.17f, 0.36f}, {0.17f, 0.72f, 0.17f, 0.82f}});
    case '-':
      return G(0.56f, {{0.10f, 0.50f, 0.46f, 0.50f}});
    case '+':
      return G(0.64f, {{0.10f, 0.50f, 0.54f, 0.50f}, {0.32f, 0.26f, 0.32f, 0.74f}});
    case '/':
      return G(0.54f, {{0.08f, 0.94f, 0.46f, 0.06f}});
    case '%':
      return G(0.74f, {{0.12f, 0.92f, 0.62f, 0.08f}, {0.14f, 0.16f, 0.24f, 0.26f},
                       {0.50f, 0.74f, 0.60f, 0.84f}});
    case '<':
      return G(0.58f, {{0.48f, 0.16f, 0.12f, 0.50f}, {0.12f, 0.50f, 0.48f, 0.84f}});
    case '>':
      return G(0.58f, {{0.10f, 0.16f, 0.46f, 0.50f}, {0.46f, 0.50f, 0.10f, 0.84f}});
    case '[':
      return G(0.42f, {{0.32f, 0.04f, 0.12f, 0.04f}, {0.12f, 0.04f, 0.12f, 0.96f},
                       {0.12f, 0.96f, 0.32f, 0.96f}});
    case ']':
      return G(0.42f, {{0.10f, 0.04f, 0.30f, 0.04f}, {0.30f, 0.04f, 0.30f, 0.96f},
                       {0.30f, 0.96f, 0.10f, 0.96f}});
    case '!':
      return G(0.36f, {{0.18f, 0.06f, 0.18f, 0.66f}, {0.18f, 0.84f, 0.18f, 0.94f}});
    case '#':
      return G(0.72f, {{0.24f, 0.10f, 0.20f, 0.90f}, {0.50f, 0.10f, 0.46f, 0.90f},
                       {0.10f, 0.36f, 0.60f, 0.36f}, {0.08f, 0.64f, 0.58f, 0.64f}});
    case ' ':
    default:
      return G(0.40f, {});
  }
}

float char_scale_for_smallcaps(char c) noexcept {
  return (c >= 'a' && c <= 'z') ? 0.78f : 1.0f;
}

}  // namespace

void compute_camera_billboard_axes_enu(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3d& target_enu,
    Eigen::Vector3f& out_right_enu,
    Eigen::Vector3f& out_up_enu,
    double* out_range_m) noexcept {
  const Eigen::Vector3d v = target_enu - cam_pos_enu;
  const double r = v.norm();
  if (out_range_m != nullptr) *out_range_m = r;
  const Eigen::Vector3d fwd =
      (r > 1e-6) ? Eigen::Vector3d(v / r) : Eigen::Vector3d(1.0, 0.0, 0.0);
  const Eigen::Vector3d world_up =
      (std::abs(fwd.z()) < 0.94) ? Eigen::Vector3d(0.0, 0.0, 1.0) : Eigen::Vector3d(1.0, 0.0, 0.0);
  out_right_enu = fwd.cross(world_up).normalized().cast<float>();
  out_up_enu = out_right_enu.cross(fwd.cast<float>()).normalized();
}

void emit_chamfered_aero_strut_enu(
    const Sophus::SE3d& T_world_vis,
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& p0_local,
    const Eigen::Vector3f& p1_local,
    const Eigen::Vector3f& width_axis_local,
    const Eigen::Vector3f& depth_axis_local,
    float half_width_m,
    float half_depth_m,
    const DualPolarityMaterial& mat,
    bool emit_inlaid_core_filament,
    std::vector<DepthSortedPeerQuad>& out_translucent_quads,
    float sort_bias_m) {
  const Eigen::Matrix3f R = T_world_vis.so3().matrix().cast<float>();
  const Eigen::Vector3f t = T_world_vis.translation().cast<float>();
  const Eigen::Vector3f u = width_axis_local.normalized();
  const Eigen::Vector3f v = depth_axis_local.normalized();

  // 8-vertex chamfered octagonal aerospace profile in (u, v) plane
  constexpr float kC = 0.68f;  // 32% corner chamfer bevel
  const std::array<Eigen::Vector2f, 8> prof = {{
      {+half_width_m, +kC * half_depth_m},
      {+kC * half_width_m, +half_depth_m},
      {-kC * half_width_m, +half_depth_m},
      {-half_width_m, +kC * half_depth_m},
      {-half_width_m, -kC * half_depth_m},
      {-kC * half_width_m, -half_depth_m},
      {+kC * half_width_m, -half_depth_m},
      {+half_width_m, -kC * half_depth_m},
  }};

  std::array<Eigen::Vector3f, 8> ring0{};
  std::array<Eigen::Vector3f, 8> ring1{};
  for (std::size_t i = 0; i < 8; ++i) {
    const Eigen::Vector3f off = prof[i].x() * u + prof[i].y() * v;
    ring0[i] = R * (p0_local + off) + t;
    ring1[i] = R * (p1_local + off) + t;
  }

  const Eigen::Vector3f cam_f = cam_pos_enu.cast<float>();
  const Eigen::Vector3f entry_dir_enu = -(R * v).normalized();

  for (std::size_t i = 0; i < 8; ++i) {
    const std::size_t nxt = (i + 1u) % 8u;
    const Eigen::Vector3f& a0 = ring0[i];
    const Eigen::Vector3f& a1 = ring0[nxt];
    const Eigen::Vector3f& b1 = ring1[nxt];
    const Eigen::Vector3f& b0 = ring1[i];
    const Eigen::Vector3f mid = 0.25f * (a0 + a1 + b1 + b0);
    const double dist_m = static_cast<double>((mid - cam_f).norm());
    const float near_fade = curves::near_camera_safety_fade(dist_m, 0.30f, 1.15f);
    if (near_fade <= 0.01f) continue;

    Eigen::Vector3f n_face = (a1 - a0).cross(b0 - a0);
    if (n_face.squaredNorm() > 1e-10f) {
      n_face.normalize();
    } else {
      n_face = Eigen::Vector3f::UnitZ();
    }
    // Hemisphere sky lighting + approach-face directional catchlight + bevel highlight on odd facets
    const float sky = 0.5f + 0.5f * n_face.z();
    const float entry = std::max(0.0f, n_face.dot(entry_dir_enu));
    const bool is_bevel = (i % 2u == 1u);
    const float bevel_rim = is_bevel ? 0.22f : 0.04f;

    Eigen::Vector3f shade_rgb =
        mat.chassis_rgb * (0.85f + 0.45f * sky) +
        mat.accent_rgb * (bevel_rim + 0.20f * entry);
    shade_rgb = shade_rgb.cwiseMin(1.0f);
    const float alpha = std::clamp(mat.chassis_alpha * near_fade, 0.0f, 0.94f);
    const Eigen::Vector4f col(shade_rgb.x(), shade_rgb.y(), shade_rgb.z(), alpha);

    out_translucent_quads.push_back(
        DepthSortedPeerQuad::make(dist_m + sort_bias_m, a0, a1, b1, b0, col, col));
  }

  if (emit_inlaid_core_filament) {
    // Emit bright inlaid filament channel along the entry (-v) face of the aero strut
    const Eigen::Vector3f inset = -1.03f * half_depth_m * v;
    const Eigen::Vector3f f0 = R * (p0_local + inset) + t;
    const Eigen::Vector3f f1 = R * (p1_local + inset) + t;
    emit_feathered_filament_3d(
        cam_pos_enu,
        f0,
        f1,
        std::max(0.014f, 0.24f * half_width_m),
        std::max(0.040f, 0.72f * half_width_m),
        mat,
        out_translucent_quads,
        false,
        sort_bias_m - 0.004f);
  }
}

void emit_mitered_neon_cowl_segment_enu(
    const Sophus::SE3d& T_world_vis,
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& p0_local,
    const Eigen::Vector3f& p1_local,
    const Eigen::Vector3f& inward_miter0_local,
    const Eigen::Vector3f& inward_miter1_local,
    const Eigen::Vector3f& depth_axis_local,
    float cowl_width_m,
    float half_depth_m,
    const Eigen::Vector3f& neon_hue_rgb,
    float hdr_power0,
    float hdr_power1,
    float housing_alpha,
    bool cap_start,
    bool cap_end,
    std::vector<ColoredVertexEnu>& out_opaque_tris) {
  const Eigen::Matrix3f R = T_world_vis.so3().matrix().cast<float>();
  const Eigen::Vector3f t = T_world_vis.translation().cast<float>();
  const Eigen::Vector3f vd = depth_axis_local.normalized();

  const Eigen::Vector3f mid_enu = R * (0.5f * (p0_local + p1_local)) + t;
  const double dist_m = static_cast<double>((mid_enu - cam_pos_enu.cast<float>()).norm());
  if (dist_m < 0.28) return;

  const float W = std::max(0.025f, cowl_width_m);
  const float D = std::max(0.040f, half_depth_m);
  const float lip = 0.27f * W;
  const float rec = std::min(0.046f, 0.26f * D);
  const float bore_e = 0.25f * D;
  const float cham = 0.12f * W;

  // 14-point closed U-channel anodized cowl + recessed front & inner-bore HDR emitter profile:
  // s_in in [-W (outer exterior), 0.0 (inner portal bore)], s_depth in [-D (front lip), +D (rear)]
  constexpr std::size_t kN = 14;
  const std::array<Eigen::Vector2f, kN> prof = {{
      {-W, -D + cham},          // 0: Outer front bevel start
      {-W + cham, -D},          // 1: Outer front lip outer corner
      {-W + lip, -D},           // 2: Outer front lip inner edge
      {-W + lip, -D + rec},     // 3: Recessed emitter outer seam
      {-0.50f * W, -D + rec},   // 4: Recessed front HDR emitter blazing centerline
      {-lip, -D + rec},         // 5: Recessed emitter inner seam
      {-lip, -D},               // 6: Inner front lip outer edge
      {0.0f, -D},               // 7: Inner front bore lip
      {0.0f, -bore_e},          // 8: Fore inner bore collar -> emitter seam
      {0.0f, 0.0f},             // 9: Inner-bore HDR emitter centerline
      {0.0f, +bore_e},          // 10: Aft inner bore emitter -> collar seam
      {0.0f, +D},               // 11: Inner rear bore edge
      {-W + cham, +D},          // 12: Rear backplate outer bevel
      {-W, +D - cham},          // 13: Outer rear bevel end
  }};

  std::array<Eigen::Vector3f, kN> ring0{};
  std::array<Eigen::Vector3f, kN> ring1{};
  for (std::size_t i = 0; i < kN; ++i) {
    ring0[i] = R * (p0_local + prof[i].x() * inward_miter0_local + prof[i].y() * vd) + t;
    ring1[i] = R * (p1_local + prof[i].x() * inward_miter1_local + prof[i].y() * vd) + t;
  }

  const float h_alpha = std::clamp(housing_alpha, 0.55f, 0.98f);
  const float em_a = std::max(h_alpha, 0.96f);

  // Matte black / smoked charcoal 6061 anodized aluminum base tones (very low diffuse albedo so
  // absence of real-world sun shadows is imperceptible, while carving crisp contrast against sky!)
  const Eigen::Vector3f anod_outer(0.020f, 0.024f, 0.032f);
  const Eigen::Vector3f anod_lip(0.030f, 0.036f, 0.048f);
  const Eigen::Vector3f anod_bore(0.025f, 0.031f, 0.042f);

  // Local self-illumination bounce factor on inner U-channel step walls & bore collars (driven strictly
  // by the gate's own emitter power rather than external environmental light!)
  auto bounce_col = [&](const Eigen::Vector3f& base_metal, float pwr, float coupling) {
    const float glow = std::min(0.42f, std::max(0.0f, pwr) * coupling);
    return Eigen::Vector4f(
        base_metal.x() + neon_hue_rgb.x() * glow,
        base_metal.y() + neon_hue_rgb.y() * glow,
        base_metal.z() + neon_hue_rgb.z() * glow,
        h_alpha);
  };
  auto emit_col = [&](float pwr, float gain) {
    const float g = std::max(0.02f, pwr * gain);
    return Eigen::Vector4f(
        neon_hue_rgb.x() * g,
        neon_hue_rgb.y() * g,
        neon_hue_rgb.z() * g,
        em_a);
  };

  auto push_quad = [&](const Eigen::Vector3f& a0,
                       const Eigen::Vector3f& a1,
                       const Eigen::Vector3f& b1,
                       const Eigen::Vector3f& b0,
                       const Eigen::Vector4f& ca0,
                       const Eigen::Vector4f& ca1,
                       const Eigen::Vector4f& cb1,
                       const Eigen::Vector4f& cb0) {
    out_opaque_tris.push_back({a0, ca0});
    out_opaque_tris.push_back({a1, ca1});
    out_opaque_tris.push_back({b1, cb1});
    out_opaque_tris.push_back({a0, ca0});
    out_opaque_tris.push_back({b1, cb1});
    out_opaque_tris.push_back({b0, cb0});
  };

  for (std::size_t i = 0; i < kN; ++i) {
    const std::size_t nxt = (i + 1u) % kN;
    Eigen::Vector4f ca0, ca1, cb1, cb0;

    if (i == 3u) {
      // Recessed front emitter outer half: edge (0.80x) -> blazing centerline (1.05x)
      ca0 = emit_col(hdr_power0, 0.80f);
      ca1 = emit_col(hdr_power0, 1.06f);
      cb1 = emit_col(hdr_power1, 1.06f);
      cb0 = emit_col(hdr_power1, 0.80f);
    } else if (i == 4u) {
      // Recessed front emitter inner half: blazing centerline (1.05x) -> edge (0.80x)
      ca0 = emit_col(hdr_power0, 1.06f);
      ca1 = emit_col(hdr_power0, 0.80f);
      cb1 = emit_col(hdr_power1, 0.80f);
      cb0 = emit_col(hdr_power1, 1.06f);
    } else if (i == 2u || i == 5u) {
      // Inner U-channel recess step walls: catch intense local emitter graze bounce!
      ca0 = bounce_col(anod_lip, hdr_power0, 0.055f);
      ca1 = bounce_col(anod_lip, hdr_power0, 0.145f);
      cb1 = bounce_col(anod_lip, hdr_power1, 0.145f);
      cb0 = bounce_col(anod_lip, hdr_power1, 0.055f);
      if (i == 5u) {
        std::swap(ca0, ca1);
        std::swap(cb0, cb1);
      }
    } else if (i == 8u) {
      // Inner-bore axial HDR emitter fore half
      ca0 = emit_col(hdr_power0, 0.72f);
      ca1 = emit_col(hdr_power0, 0.94f);
      cb1 = emit_col(hdr_power1, 0.94f);
      cb0 = emit_col(hdr_power1, 0.72f);
    } else if (i == 9u) {
      // Inner-bore axial HDR emitter aft half
      ca0 = emit_col(hdr_power0, 0.94f);
      ca1 = emit_col(hdr_power0, 0.72f);
      cb1 = emit_col(hdr_power1, 0.72f);
      cb0 = emit_col(hdr_power1, 0.94f);
    } else if (i == 7u) {
      // Fore inner bore anodized collar: catches subtle sheen near the inner-bore emitter!
      ca0 = bounce_col(anod_bore, hdr_power0, 0.020f);
      ca1 = bounce_col(anod_bore, hdr_power0, 0.085f);
      cb1 = bounce_col(anod_bore, hdr_power1, 0.085f);
      cb0 = bounce_col(anod_bore, hdr_power1, 0.020f);
    } else if (i == 10u) {
      // Aft inner bore anodized collar: sheen near inner-bore emitter fading toward rear exit
      ca0 = bounce_col(anod_bore, hdr_power0, 0.085f);
      ca1 = bounce_col(anod_bore, hdr_power0, 0.015f);
      cb1 = bounce_col(anod_bore, hdr_power1, 0.015f);
      cb0 = bounce_col(anod_bore, hdr_power1, 0.085f);
    } else if (i == 1u || i == 6u) {
      // Front anodized hood baffle lips
      const Eigen::Vector4f c0 = bounce_col(anod_lip, hdr_power0, 0.025f);
      const Eigen::Vector4f c1 = bounce_col(anod_lip, hdr_power1, 0.025f);
      ca0 = ca1 = c0;
      cb0 = cb1 = c1;
    } else {
      // Matte dark anodized outer & rear structural shell
      const Eigen::Vector4f c0(anod_outer.x(), anod_outer.y(), anod_outer.z(), h_alpha);
      ca0 = ca1 = cb1 = cb0 = c0;
    }

    push_quad(ring0[i], ring0[nxt], ring1[nxt], ring1[i], ca0, ca1, cb1, cb0);
  }

  // Solid matte-anodized end-caps for cantilevered open bracket tips (e.g. PrecisionAperture)
  auto emit_end_cap = [&](const std::array<Eigen::Vector3f, kN>& r, float pwr) {
    const Eigen::Vector4f c_cap = bounce_col(anod_outer, pwr, 0.018f);
    // Main body behind recessed trough + two front baffle lip tabs
    push_quad(r[13], r[3], r[5], r[11], c_cap, c_cap, c_cap, c_cap);
    push_quad(r[0], r[2], r[3], r[13], c_cap, c_cap, c_cap, c_cap);
    push_quad(r[5], r[6], r[7], r[11], c_cap, c_cap, c_cap, c_cap);
  };
  if (cap_start) emit_end_cap(ring0, hdr_power0);
  if (cap_end) emit_end_cap(ring1, hdr_power1);
}

void emit_planar_ground_light_spill_enu(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& ground_center_enu,
    const Eigen::Vector3f& axis_span_y_enu,
    const Eigen::Vector3f& axis_depth_x_enu,
    float half_span_y_m,
    float half_depth_x_m,
    const Eigen::Vector3f& neon_hue_rgb,
    float peak_additive_gain,
    std::vector<DepthSortedPeerQuad>& out_translucent_quads,
    int segments) {
  if (peak_additive_gain <= 0.004f || half_span_y_m <= 0.05f || half_depth_x_m <= 0.05f) return;

  const Eigen::Vector3f cam_f = cam_pos_enu.cast<float>();
  const Eigen::Vector3f uy = axis_span_y_enu.normalized();
  const Eigen::Vector3f ux = axis_depth_x_enu.normalized();
  const int n = std::clamp(segments, 12, 64);

  // 3-ring smooth radial falloff using negative-alpha pure-additive photon emission (`out.a = 0`,
  // zero darkening on bright grass/concrete!): center -> 0.36R -> 0.70R -> 1.00R (0.0)
  constexpr std::array<float, 4> kR = {0.0f, 0.36f, 0.70f, 1.00f};
  const std::array<float, 4> kW = {
      peak_additive_gain,
      0.56f * peak_additive_gain,
      0.18f * peak_additive_gain,
      0.0f,
  };

  for (int i = 0; i < n; ++i) {
    const float a0 = 2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i) / static_cast<float>(n));
    const float a1 = 2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i + 1) / static_cast<float>(n));
    const float cy0 = std::cos(a0), sx0 = std::sin(a0);
    const float cy1 = std::cos(a1), sx1 = std::sin(a1);

    for (std::size_t r_idx = 0; r_idx < 3u; ++r_idx) {
      const float r_in = kR[r_idx];
      const float r_out = kR[r_idx + 1u];

      const Eigen::Vector3f p00 =
          ground_center_enu + (r_in * half_span_y_m * cy0) * uy + (r_in * half_depth_x_m * sx0) * ux;
      const Eigen::Vector3f p01 =
          ground_center_enu + (r_in * half_span_y_m * cy1) * uy + (r_in * half_depth_x_m * sx1) * ux;
      const Eigen::Vector3f p11 =
          ground_center_enu + (r_out * half_span_y_m * cy1) * uy + (r_out * half_depth_x_m * sx1) * ux;
      const Eigen::Vector3f p10 =
          ground_center_enu + (r_out * half_span_y_m * cy0) * uy + (r_out * half_depth_x_m * sx0) * ux;

      const Eigen::Vector3f mid = 0.25f * (p00 + p01 + p11 + p10);
      const double dist_m = static_cast<double>((mid - cam_f).norm());
      const float near_fade = curves::near_camera_safety_fade(dist_m, 0.35f, 1.25f);
      if (near_fade <= 0.01f) continue;

      const Eigen::Vector4f c_in(
          neon_hue_rgb.x(), neon_hue_rgb.y(), neon_hue_rgb.z(), -kW[r_idx] * near_fade);
      const Eigen::Vector4f c_out(
          neon_hue_rgb.x(), neon_hue_rgb.y(), neon_hue_rgb.z(), -kW[r_idx + 1u] * near_fade);

      DepthSortedPeerQuad q{};
      q.dist_cam_m = dist_m + 0.05;  // Sort slightly behind base pads sitting on the ground
      q.v[0] = {p00, c_in};
      q.v[1] = {p01, c_in};
      q.v[2] = {p11, c_out};
      q.v[3] = {p00, c_in};
      q.v[4] = {p11, c_out};
      q.v[5] = {p10, c_out};
      out_translucent_quads.push_back(q);
    }
  }
}

void emit_feathered_filament_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& p0_enu,
    const Eigen::Vector3f& p1_enu,
    float core_half_width_m,
    float corona_half_width_m,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads,
    bool include_smoked_backing,
    float sort_bias_m) {
  const Eigen::Vector3f seg = p1_enu - p0_enu;
  const float seg_len = seg.norm();
  if (seg_len <= 1e-5f) return;
  const Eigen::Vector3f tang = seg / seg_len;

  const Eigen::Vector3f cam_f = cam_pos_enu.cast<float>();
  const float d0 = (p0_enu - cam_f).norm();
  const float d1 = (p1_enu - cam_f).norm();
  if (std::min(d0, d1) < 0.42f) return;
  const Eigen::Vector3f mid = 0.5f * (p0_enu + p1_enu);
  const Eigen::Vector3f v_ray = mid - cam_f;
  const double dist_m = static_cast<double>(v_ray.norm());
  const float near_fade = curves::near_camera_safety_fade(static_cast<double>(std::min(d0, d1)), 0.45f, 1.55f);
  if (near_fade <= 0.01f) return;

  Eigen::Vector3f side = tang.cross(v_ray);
  if (side.squaredNorm() < 1e-7f) {
    const Eigen::Vector3f up_fb =
        (std::abs(tang.z()) < 0.92f) ? Eigen::Vector3f::UnitZ() : Eigen::Vector3f::UnitX();
    side = tang.cross(up_fb);
  }
  side.normalize();

  const float c_hw = std::max(0.003f, core_half_width_m);
  const float o_hw = std::max(c_hw * 1.35f, corona_half_width_m);

  // 1. Soft-feathered smoked dielectric backing (attenuates glaring white sky without hard edges)
  if (include_smoked_backing && mat.chassis_alpha > 0.02f) {
    const float b_hw = o_hw * 1.30f;
    const Eigen::Vector4f c_zero(mat.chassis_rgb.x(), mat.chassis_rgb.y(), mat.chassis_rgb.z(), 0.0f);
    const Eigen::Vector4f c_mid = mat.chassis_rgba(0.72f * near_fade);
    const Eigen::Vector3f p0_l = p0_enu - b_hw * side;
    const Eigen::Vector3f p0_c = p0_enu;
    const Eigen::Vector3f p0_r = p0_enu + b_hw * side;
    const Eigen::Vector3f p1_l = p1_enu - b_hw * side;
    const Eigen::Vector3f p1_c = p1_enu;
    const Eigen::Vector3f p1_r = p1_enu + b_hw * side;

    auto push_strip = [&](const Eigen::Vector3f& q00,
                          const Eigen::Vector3f& q01,
                          const Eigen::Vector3f& q11,
                          const Eigen::Vector3f& q10,
                          const Eigen::Vector4f& col_in,
                          const Eigen::Vector4f& col_out,
                          double d) {
      DepthSortedPeerQuad q{};
      q.dist_cam_m = d;
      q.v[0] = {q00, col_in};
      q.v[1] = {q01, col_out};
      q.v[2] = {q11, col_out};
      q.v[3] = {q00, col_in};
      q.v[4] = {q11, col_out};
      q.v[5] = {q10, col_in};
      out_quads.push_back(q);
    };
    const double d_back = dist_m + sort_bias_m + 1.5e-3;
    push_strip(p0_l, p0_c, p1_c, p1_l, c_zero, c_mid, d_back);
    push_strip(p0_c, p0_r, p1_r, p1_c, c_mid, c_zero, d_back);
  }

  // 2. 4-strip dual-polarity ionized filament:
  //    [-o_hw (alpha=0)] -> [-c_hw (accent/corona)] -> [0 (hot white core)] -> [+c_hw] -> [+o_hw (alpha=0)]
  const float offsets[5] = {-o_hw, -c_hw, 0.0f, +c_hw, +o_hw};
  const Eigen::Vector4f cols[5] = {
      Eigen::Vector4f(mat.corona_rgb.x(), mat.corona_rgb.y(), mat.corona_rgb.z(), 0.0f),
      mat.corona_rgba(near_fade),
      mat.core_rgba(near_fade),
      mat.corona_rgba(near_fade),
      Eigen::Vector4f(mat.corona_rgb.x(), mat.corona_rgb.y(), mat.corona_rgb.z(), 0.0f),
  };

  const double d_fg = dist_m + sort_bias_m;
  for (int j = 0; j < 4; ++j) {
    if (cols[j].w() < 0.003f && cols[j + 1].w() < 0.003f) continue;
    const Eigen::Vector3f a0 = p0_enu + offsets[j] * side;
    const Eigen::Vector3f a1 = p0_enu + offsets[j + 1] * side;
    const Eigen::Vector3f b1 = p1_enu + offsets[j + 1] * side;
    const Eigen::Vector3f b0 = p1_enu + offsets[j] * side;
    DepthSortedPeerQuad q{};
    q.dist_cam_m = d_fg;
    q.v[0] = {a0, cols[j]};
    q.v[1] = {a1, cols[j + 1]};
    q.v[2] = {b1, cols[j + 1]};
    q.v[3] = {a0, cols[j]};
    q.v[4] = {b1, cols[j + 1]};
    q.v[5] = {b0, cols[j]};
    out_quads.push_back(q);
  }
}

void emit_dual_polarity_arc_ring_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& center_enu,
    const Eigen::Vector3f& axis_u_enu,
    const Eigen::Vector3f& axis_v_enu,
    float radius_u_m,
    float radius_v_m,
    float core_half_width_m,
    float corona_half_width_m,
    float angle_start_rad,
    float angle_end_rad,
    int segments,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads,
    bool include_smoked_backing,
    float sort_bias_m) {
  const int n = std::clamp(segments, 4, 96);
  const float span = angle_end_rad - angle_start_rad;
  if (std::abs(span) <= 1e-4f) return;

  for (int i = 0; i < n; ++i) {
    const float a0 = angle_start_rad + span * (static_cast<float>(i) / static_cast<float>(n));
    const float a1 = angle_start_rad + span * (static_cast<float>(i + 1) / static_cast<float>(n));
    const Eigen::Vector3f p0 =
        center_enu + (radius_u_m * std::cos(a0)) * axis_u_enu + (radius_v_m * std::sin(a0)) * axis_v_enu;
    const Eigen::Vector3f p1 =
        center_enu + (radius_u_m * std::cos(a1)) * axis_u_enu + (radius_v_m * std::sin(a1)) * axis_v_enu;
    emit_feathered_filament_3d(
        cam_pos_enu, p0, p1, core_half_width_m, corona_half_width_m, mat, out_quads,
        include_smoked_backing, sort_bias_m);
  }
}

void emit_feathered_annulus_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& center_enu,
    const Eigen::Vector3f& axis_u_enu,
    const Eigen::Vector3f& axis_v_enu,
    float r_inner_m,
    float r_outer_m,
    float angle_start_rad,
    float angle_end_rad,
    int segments,
    const Eigen::Vector4f& inner_rgba,
    const Eigen::Vector4f& peak_rgba,
    const Eigen::Vector4f& outer_rgba,
    std::vector<DepthSortedPeerQuad>& out_quads,
    float sort_bias_m) {
  if (r_outer_m <= r_inner_m + 1e-4f) return;
  const int n = std::clamp(segments, 6, 96);
  const float span = angle_end_rad - angle_start_rad;
  if (std::abs(span) <= 1e-4f) return;

  const float r_mid = 0.42f * r_inner_m + 0.58f * r_outer_m;
  const Eigen::Vector3f cam_f = cam_pos_enu.cast<float>();

  for (int i = 0; i < n; ++i) {
    const float a0 = angle_start_rad + span * (static_cast<float>(i) / static_cast<float>(n));
    const float a1 = angle_start_rad + span * (static_cast<float>(i + 1) / static_cast<float>(n));
    const Eigen::Vector3f d0 = std::cos(a0) * axis_u_enu + std::sin(a0) * axis_v_enu;
    const Eigen::Vector3f d1 = std::cos(a1) * axis_u_enu + std::sin(a1) * axis_v_enu;

    const Eigen::Vector3f p_in0 = center_enu + r_inner_m * d0;
    const Eigen::Vector3f p_in1 = center_enu + r_inner_m * d1;
    const Eigen::Vector3f p_md0 = center_enu + r_mid * d0;
    const Eigen::Vector3f p_md1 = center_enu + r_mid * d1;
    const Eigen::Vector3f p_ot0 = center_enu + r_outer_m * d0;
    const Eigen::Vector3f p_ot1 = center_enu + r_outer_m * d1;

    const double dist_m = static_cast<double>((0.5f * (p_md0 + p_md1) - cam_f).norm());
    if (dist_m < 0.75) continue;
    const float fade = curves::near_camera_safety_fade(dist_m, 0.75f, 1.95f);
    if (fade <= 0.01f) continue;

    auto scale_a = [fade](const Eigen::Vector4f& c) {
      return Eigen::Vector4f(c.x(), c.y(), c.z(), c.w() * fade);
    };
    const Eigen::Vector4f ci = scale_a(inner_rgba);
    const Eigen::Vector4f cm = scale_a(peak_rgba);
    const Eigen::Vector4f co = scale_a(outer_rgba);

    // Inner ramp (r_inner -> r_mid)
    if (ci.w() > 0.002f || cm.w() > 0.002f) {
      DepthSortedPeerQuad q0{};
      q0.dist_cam_m = dist_m + sort_bias_m;
      q0.v[0] = {p_in0, ci};
      q0.v[1] = {p_md0, cm};
      q0.v[2] = {p_md1, cm};
      q0.v[3] = {p_in0, ci};
      q0.v[4] = {p_md1, cm};
      q0.v[5] = {p_in1, ci};
      out_quads.push_back(q0);
    }
    // Outer ramp (r_mid -> r_outer)
    if (cm.w() > 0.002f || co.w() > 0.002f) {
      DepthSortedPeerQuad q1{};
      q1.dist_cam_m = dist_m + sort_bias_m;
      q1.v[0] = {p_md0, cm};
      q1.v[1] = {p_ot0, co};
      q1.v[2] = {p_ot1, co};
      q1.v[3] = {p_md0, cm};
      q1.v[4] = {p_ot1, co};
      q1.v[5] = {p_md1, cm};
      out_quads.push_back(q1);
    }
  }
}

void emit_swept_chevron_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& apex_enu,
    const Eigen::Vector3f& forward_enu,
    const Eigen::Vector3f& wing_axis_enu,
    float wing_span_half_m,
    float sweep_back_m,
    float stroke_half_width_m,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads,
    bool include_smoked_backing,
    float sort_bias_m) {
  const Eigen::Vector3f fwd = forward_enu.normalized();
  const Eigen::Vector3f wing = wing_axis_enu.normalized();
  const Eigen::Vector3f left_tip = apex_enu - sweep_back_m * fwd - wing_span_half_m * wing;
  const Eigen::Vector3f right_tip = apex_enu - sweep_back_m * fwd + wing_span_half_m * wing;
  emit_feathered_filament_3d(
      cam_pos_enu, left_tip, apex_enu, stroke_half_width_m, stroke_half_width_m * 2.4f, mat,
      out_quads, include_smoked_backing, sort_bias_m);
  emit_feathered_filament_3d(
      cam_pos_enu, right_tip, apex_enu, stroke_half_width_m, stroke_half_width_m * 2.4f, mat,
      out_quads, include_smoked_backing, sort_bias_m);
}

void emit_vertical_light_pillar_enu(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& base_enu,
    float radius_base_m,
    float radius_top_m,
    float height_m,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  if (height_m <= 0.05f) return;
  Eigen::Vector3f to_cam(
      static_cast<float>(cam_pos_enu.x()) - base_enu.x(),
      static_cast<float>(cam_pos_enu.y()) - base_enu.y(),
      0.0f);
  const float horiz_d = to_cam.norm();
  if (horiz_d < 0.6f) return;  // Inside pillar core: fade cleanly to avoid camera blinding
  const Eigen::Vector3f right = to_cam.cross(Eigen::Vector3f::UnitZ()).normalized();
  const float near_fade = curves::smoothstep(0.6f, 2.5f, horiz_d);

  constexpr int kHeightSlices = 6;
  constexpr int kTransVerts = 5;
  constexpr float kS[kTransVerts] = {-1.0f, -0.42f, 0.0f, +0.42f, +1.0f};
  constexpr float kBell[kTransVerts] = {0.0f, 0.68f, 1.0f, 0.68f, 0.0f};

  const Eigen::Vector3f cam_f = cam_pos_enu.cast<float>();
  for (int iz = 0; iz < kHeightSlices; ++iz) {
    const float u0 = static_cast<float>(iz) / static_cast<float>(kHeightSlices);
    const float u1 = static_cast<float>(iz + 1) / static_cast<float>(kHeightSlices);
    const float z0 = u0 * height_m;
    const float z1 = u1 * height_m;
    const float r0 = radius_base_m + (radius_top_m - radius_base_m) * u0;
    const float r1 = radius_base_m + (radius_top_m - radius_base_m) * u1;
    const float alt_a0 = std::pow(1.0f - u0, 2.1f) * near_fade;
    const float alt_a1 = std::pow(1.0f - u1, 2.1f) * near_fade;

    const Eigen::Vector3f c0 = base_enu + Eigen::Vector3f(0.0f, 0.0f, z0);
    const Eigen::Vector3f c1 = base_enu + Eigen::Vector3f(0.0f, 0.0f, z1);
    const double seg_dist = static_cast<double>((0.5f * (c0 + c1) - cam_f).norm());

    for (int j = 0; j + 1 < kTransVerts; ++j) {
      auto eval_col = [&](int idx, float alt_a) {
        const float b = kBell[idx];
        const Eigen::Vector3f rgb = (idx == 2) ? mat.core_rgb : mat.corona_rgb;
        return Eigen::Vector4f(rgb.x(), rgb.y(), rgb.z(), mat.corona_alpha * b * alt_a);
      };
      const Eigen::Vector4f col00 = eval_col(j, alt_a0);
      const Eigen::Vector4f col01 = eval_col(j + 1, alt_a0);
      const Eigen::Vector4f col11 = eval_col(j + 1, alt_a1);
      const Eigen::Vector4f col10 = eval_col(j, alt_a1);
      if (col00.w() < 0.002f && col01.w() < 0.002f && col11.w() < 0.002f && col10.w() < 0.002f) {
        continue;
      }
      DepthSortedPeerQuad q{};
      q.dist_cam_m = seg_dist;
      q.v[0] = {c0 + (kS[j] * r0) * right, col00};
      q.v[1] = {c0 + (kS[j + 1] * r0) * right, col01};
      q.v[2] = {c1 + (kS[j + 1] * r1) * right, col11};
      q.v[3] = {c0 + (kS[j] * r0) * right, col00};
      q.v[4] = {c1 + (kS[j + 1] * r1) * right, col11};
      q.v[5] = {c1 + (kS[j] * r1) * right, col10};
      out_quads.push_back(q);
    }
  }
}

void emit_energy_shell_sphere_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& center_enu,
    float radius_m,
    float spin_rad,
    const Eigen::Vector3f& impact_dir_unit_enu,
    float impact_focus_01,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads) {
  constexpr int kLat = 8;
  constexpr int kLon = 14;
  const Eigen::Vector3f cam_f = cam_pos_enu.cast<float>();
  const bool has_impact = (impact_dir_unit_enu.squaredNorm() > 0.25f) && (impact_focus_01 > 0.01f);
  const Eigen::Vector3f imp_n =
      has_impact ? Eigen::Vector3f(impact_dir_unit_enu.normalized())
                 : Eigen::Vector3f(0.0f, 0.0f, 1.0f);

  auto sphere_pt = [&](int ilat, int ilon) -> Eigen::Vector3f {
    const float th =
        static_cast<float>(std::numbers::pi) * (static_cast<float>(ilat) / static_cast<float>(kLat));
    const float ph = spin_rad + 2.0f * static_cast<float>(std::numbers::pi) *
                                    (static_cast<float>(ilon) / static_cast<float>(kLon));
    const float st = std::sin(th);
    return Eigen::Vector3f(st * std::cos(ph), st * std::sin(ph), std::cos(th));
  };

  for (int i = 0; i < kLat; ++i) {
    for (int j = 0; j < kLon; ++j) {
      const Eigen::Vector3f n00 = sphere_pt(i, j);
      const Eigen::Vector3f n01 = sphere_pt(i, j + 1);
      const Eigen::Vector3f n11 = sphere_pt(i + 1, j + 1);
      const Eigen::Vector3f n10 = sphere_pt(i + 1, j);

      const Eigen::Vector3f n_mid = (n00 + n01 + n11 + n10).normalized();
      const Eigen::Vector3f p_mid = center_enu + radius_m * n_mid;
      const Eigen::Vector3f v_view = (cam_f - p_mid);
      const double dist_m = static_cast<double>(v_view.norm());
      if (dist_m < 0.35) continue;
      const Eigen::Vector3f view_dir = v_view / static_cast<float>(dist_m);

      // Fresnel rim glow (transparent through center, luminous along grazing silhouette!)
      const float ndotv = std::abs(n_mid.dot(view_dir));
      const float fresnel = std::pow(std::clamp(1.0f - ndotv, 0.0f, 1.0f), 1.85f);

      float hit_gain = 0.0f;
      if (has_impact) {
        const float align = std::max(0.0f, n_mid.dot(imp_n));
        hit_gain = impact_focus_01 * std::pow(align, 2.6f);
      }
      const float alpha = std::clamp(
          mat.corona_alpha * (0.16f + 0.78f * fresnel) + mat.core_alpha * 0.65f * hit_gain,
          0.0f,
          0.92f);
      if (alpha < 0.015f) continue;

      const Eigen::Vector3f rgb =
          ((1.0f - hit_gain) * mat.accent_rgb + hit_gain * mat.core_rgb).cwiseMin(1.0f);
      const Eigen::Vector4f col(rgb.x(), rgb.y(), rgb.z(), alpha);

      out_quads.push_back(DepthSortedPeerQuad::make(
          dist_m,
          center_enu + radius_m * n00,
          center_enu + radius_m * n01,
          center_enu + radius_m * n11,
          center_enu + radius_m * n10,
          col,
          col));
    }
  }
}

void emit_world_billboard_label_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& anchor_enu,
    std::string_view text,
    float glyph_height_m,
    const DualPolarityMaterial& mat,
    bool draw_pill_backing,
    std::vector<DepthSortedPeerQuad>& out_quads,
    float sort_bias_m) {
  if (text.empty() || glyph_height_m <= 1e-3f) return;

  Eigen::Vector3f right, up;
  double range_m = 0.0;
  compute_camera_billboard_axes_enu(cam_pos_enu, anchor_enu.cast<double>(), right, up, &range_m);
  const float near_fade = curves::near_camera_safety_fade(range_m, 0.8f, 2.4f);
  if (near_fade <= 0.01f || range_m <= 0.5) return;

  const Eigen::Vector3f view_fwd =
      (anchor_enu - cam_pos_enu.cast<float>()) / static_cast<float>(range_m);

  float total_w = 0.0f;
  for (std::size_t i = 0; i < text.size(); ++i) {
    const VectorGlyph g = lookup_vector_glyph(text[i]);
    const float sc = char_scale_for_smallcaps(text[i]);
    total_w += g.advance * glyph_height_m * sc;
    if (i + 1u < text.size()) total_w += 0.14f * glyph_height_m;
  }

  const double base_sort_dist = range_m + static_cast<double>(sort_bias_m);

  if (draw_pill_backing) {
    const float pad_x = 0.42f * glyph_height_m;
    const float pad_y = 0.34f * glyph_height_m;
    const float hw = 0.5f * total_w + pad_x;
    const float hh = 0.5f * glyph_height_m + pad_y;
    const Eigen::Vector3f back_c = anchor_enu + 0.02f * view_fwd;
    const Eigen::Vector4f bg = mat.chassis_rgba(0.86f * near_fade);
    // Guarantee pill backing always sorts strictly behind ALL outer letters across full label width!
    out_quads.push_back(DepthSortedPeerQuad::make(
        base_sort_dist + 0.35,
        back_c - hw * right - hh * up,
        back_c + hw * right - hh * up,
        back_c + hw * right + hh * up,
        back_c - hw * right + hh * up,
        bg,
        bg));

    // Crisp top & bottom hairline accent borders locked to the pill's sort layer
    const float b_hw = std::max(0.004f, 0.055f * glyph_height_m);
    const Eigen::Vector4f b_core = mat.accent_rgba(0.78f * near_fade);
    const Eigen::Vector4f b_zero(mat.accent_rgb.x(), mat.accent_rgb.y(), mat.accent_rgb.z(), 0.0f);
    for (float sgn : {+1.0f, -1.0f}) {
      const Eigen::Vector3f e0 = anchor_enu - hw * right + (sgn * hh) * up;
      const Eigen::Vector3f e1 = anchor_enu + hw * right + (sgn * hh) * up;
      out_quads.push_back(
          DepthSortedPeerQuad::make(base_sort_dist + 0.20, e0 - b_hw * up, e0, e1, e1 - b_hw * up, b_zero, b_core));
      out_quads.push_back(
          DepthSortedPeerQuad::make(base_sort_dist + 0.20, e0, e0 + b_hw * up, e1 + b_hw * up, e1, b_core, b_zero));
    }
  }

  // Emit crisp, lightweight 2-strip feathered glyph strokes shifted 1 cm forward of anchor plane
  // and sharing `base_sort_dist` so outer letters never sort behind the smoked pill!
  float cursor_x = -0.5f * total_w;
  const float stroke_core_hw = std::max(0.0045f, 0.082f * glyph_height_m);
  const float stroke_outer_hw = stroke_core_hw * 1.95f;
  const Eigen::Vector3f fg_anchor = anchor_enu - 0.01f * view_fwd;
  const Eigen::Vector4f c_fg = mat.core_rgba(near_fade);
  const Eigen::Vector4f c_zero(mat.corona_rgb.x(), mat.corona_rgb.y(), mat.corona_rgb.z(), 0.0f);

  for (std::size_t i = 0; i < text.size(); ++i) {
    const char ch = text[i];
    const VectorGlyph g = lookup_vector_glyph(ch);
    const float sc = char_scale_for_smallcaps(ch);
    const float gh = glyph_height_m * sc;
    const float y_base = -0.5f * glyph_height_m;
    for (int s = 0; s < g.count; ++s) {
      const auto& seg = g.segs[static_cast<std::size_t>(s)];
      const float x0 = cursor_x + seg.x0 * gh;
      const float y0 = y_base + (1.0f - seg.y0) * gh;
      const float x1 = cursor_x + seg.x1 * gh;
      const float y1 = y_base + (1.0f - seg.y1) * gh;
      const Eigen::Vector2f d2(x1 - x0, y1 - y0);
      const float len = d2.norm();
      if (len <= 1e-5f) continue;
      const Eigen::Vector2f n2(-d2.y() / len, d2.x() / len);
      const Eigen::Vector3f n3 = n2.x() * right + n2.y() * up;
      const Eigen::Vector3f p0 = fg_anchor + x0 * right + y0 * up;
      const Eigen::Vector3f p1 = fg_anchor + x1 * right + y1 * up;

      DepthSortedPeerQuad q0{};
      q0.dist_cam_m = base_sort_dist;
      q0.v[0] = {p0 - stroke_outer_hw * n3, c_zero};
      q0.v[1] = {p0, c_fg};
      q0.v[2] = {p1, c_fg};
      q0.v[3] = {p0 - stroke_outer_hw * n3, c_zero};
      q0.v[4] = {p1, c_fg};
      q0.v[5] = {p1 - stroke_outer_hw * n3, c_zero};
      out_quads.push_back(q0);

      DepthSortedPeerQuad q1{};
      q1.dist_cam_m = base_sort_dist;
      q1.v[0] = {p0, c_fg};
      q1.v[1] = {p0 + stroke_outer_hw * n3, c_zero};
      q1.v[2] = {p1 + stroke_outer_hw * n3, c_zero};
      q1.v[3] = {p0, c_fg};
      q1.v[4] = {p1 + stroke_outer_hw * n3, c_zero};
      q1.v[5] = {p1, c_fg};
      out_quads.push_back(q1);
    }
    cursor_x += g.advance * gh + 0.14f * glyph_height_m;
  }
}

// ============================================================================
// 2D Screen-Space HUD Primitives
// ============================================================================

void ScreenSpaceHudBuilder::push_quad_uv(
    std::vector<ScreenSpaceVertexUv>& dst,
    const Eigen::Vector2f& a0,
    const Eigen::Vector2f& a1,
    const Eigen::Vector2f& b1,
    const Eigen::Vector2f& b0,
    const Eigen::Vector4f& col_a0,
    const Eigen::Vector4f& col_a1,
    const Eigen::Vector4f& col_b1,
    const Eigen::Vector4f& col_b0) {
  dst.push_back({a0, col_a0});
  dst.push_back({a1, col_a1});
  dst.push_back({b1, col_b1});
  dst.push_back({a0, col_a0});
  dst.push_back({b1, col_b1});
  dst.push_back({b0, col_b0});
}

void ScreenSpaceHudBuilder::emit_feathered_line_uv(
    std::vector<ScreenSpaceVertexUv>& dst,
    const Eigen::Vector2f& p0_uv,
    const Eigen::Vector2f& p1_uv,
    float aspect_w_over_h,
    float core_half_thick_v,
    float feather_half_thick_v,
    const Eigen::Vector4f& core_rgba,
    const Eigen::Vector4f& corona_rgba) {
  const float asp = std::max(0.25f, aspect_w_over_h);
  // Work in isotropic vertical-height units (x_iso = u * aspect, y_iso = v)
  const Eigen::Vector2f q0(p0_uv.x() * asp, p0_uv.y());
  const Eigen::Vector2f q1(p1_uv.x() * asp, p1_uv.y());
  const Eigen::Vector2f d = q1 - q0;
  const float len = d.norm();
  if (len <= 1e-6f) return;
  const Eigen::Vector2f n_iso(-d.y() / len, d.x() / len);
  const Eigen::Vector2f n_uv(n_iso.x() / asp, n_iso.y());

  const float c_hw = std::max(0.0004f, core_half_thick_v);
  const float f_hw = std::max(c_hw * 1.4f, feather_half_thick_v);
  const float offs[5] = {-f_hw, -c_hw, 0.0f, +c_hw, +f_hw};
  const Eigen::Vector4f zero_c(corona_rgba.x(), corona_rgba.y(), corona_rgba.z(), 0.0f);
  const Eigen::Vector4f cols[5] = {zero_c, corona_rgba, core_rgba, corona_rgba, zero_c};

  for (int j = 0; j < 4; ++j) {
    if (cols[j].w() < 0.002f && cols[j + 1].w() < 0.002f) continue;
    push_quad_uv(
        dst,
        p0_uv + offs[j] * n_uv,
        p0_uv + offs[j + 1] * n_uv,
        p1_uv + offs[j + 1] * n_uv,
        p1_uv + offs[j] * n_uv,
        cols[j],
        cols[j + 1],
        cols[j + 1],
        cols[j]);
  }
}

void ScreenSpaceHudBuilder::emit_chamfered_pill_uv(
    std::vector<ScreenSpaceVertexUv>& dst,
    const Eigen::Vector2f& center_uv,
    float half_w_u,
    float half_h_v,
    float aspect_w_over_h,
    const Eigen::Vector4f& fill_rgba,
    const Eigen::Vector4f& border_rgba,
    float border_thick_v) {
  const float asp = std::max(0.25f, aspect_w_over_h);
  const float ch_v = std::min(half_h_v * 0.42f, half_w_u * asp * 0.42f);
  const float ch_u = ch_v / asp;

  const std::array<Eigen::Vector2f, 8> poly = {{
      {center_uv.x() - half_w_u + ch_u, center_uv.y() - half_h_v},
      {center_uv.x() + half_w_u - ch_u, center_uv.y() - half_h_v},
      {center_uv.x() + half_w_u, center_uv.y() - half_h_v + ch_v},
      {center_uv.x() + half_w_u, center_uv.y() + half_h_v - ch_v},
      {center_uv.x() + half_w_u - ch_u, center_uv.y() + half_h_v},
      {center_uv.x() - half_w_u + ch_u, center_uv.y() + half_h_v},
      {center_uv.x() - half_w_u, center_uv.y() + half_h_v - ch_v},
      {center_uv.x() - half_w_u, center_uv.y() - half_h_v + ch_v},
  }};

  if (fill_rgba.w() > 0.002f) {
    for (std::size_t i = 0; i < 8; ++i) {
      const std::size_t nxt = (i + 1u) % 8u;
      dst.push_back({center_uv, fill_rgba});
      dst.push_back({poly[i], fill_rgba});
      dst.push_back({poly[nxt], fill_rgba});
    }
  }
  if (border_rgba.w() > 0.002f && border_thick_v > 0.0f) {
    const Eigen::Vector4f soft_b(
        border_rgba.x(), border_rgba.y(), border_rgba.z(), border_rgba.w() * 0.45f);
    for (std::size_t i = 0; i < 8; ++i) {
      const std::size_t nxt = (i + 1u) % 8u;
      emit_feathered_line_uv(
          dst, poly[i], poly[nxt], asp, border_thick_v * 0.5f, border_thick_v * 1.15f,
          border_rgba, soft_b);
    }
  }
}

void ScreenSpaceHudBuilder::emit_circular_arc_uv(
    std::vector<ScreenSpaceVertexUv>& dst,
    const Eigen::Vector2f& center_uv,
    float radius_v,
    float aspect_w_over_h,
    float start_clock_rad,
    float end_clock_rad,
    int segments,
    float core_half_thick_v,
    const Eigen::Vector4f& core_rgba,
    const Eigen::Vector4f& corona_rgba) {
  const float asp = std::max(0.25f, aspect_w_over_h);
  const int n = std::clamp(segments, 3, 96);
  const float span = end_clock_rad - start_clock_rad;
  if (std::abs(span) <= 1e-4f) return;

  auto pt_at = [&](float ang) {
    // 0 rad = 12 o'clock (0, -r), +pi/2 = 3 o'clock (+r/asp, 0)
    return Eigen::Vector2f(
        center_uv.x() + (radius_v / asp) * std::sin(ang),
        center_uv.y() - radius_v * std::cos(ang));
  };
  for (int i = 0; i < n; ++i) {
    const float a0 = start_clock_rad + span * (static_cast<float>(i) / static_cast<float>(n));
    const float a1 = start_clock_rad + span * (static_cast<float>(i + 1) / static_cast<float>(n));
    emit_feathered_line_uv(
        dst, pt_at(a0), pt_at(a1), asp, core_half_thick_v, core_half_thick_v * 2.1f,
        core_rgba, corona_rgba);
  }
}

void ScreenSpaceHudBuilder::emit_chevron_uv(
    std::vector<ScreenSpaceVertexUv>& dst,
    const Eigen::Vector2f& apex_uv,
    const Eigen::Vector2f& dir_unit_screen,
    float aspect_w_over_h,
    float wing_span_v,
    float sweep_v,
    float stroke_thick_v,
    const DualPolarityMaterial& mat) {
  const float asp = std::max(0.25f, aspect_w_over_h);
  Eigen::Vector2f fwd = dir_unit_screen;
  if (fwd.squaredNorm() < 1e-6f) fwd = Eigen::Vector2f(0.0f, -1.0f);
  fwd.normalize();
  const Eigen::Vector2f perp(-fwd.y(), fwd.x());

  auto to_uv = [&](const Eigen::Vector2f& off_iso) {
    return Eigen::Vector2f(apex_uv.x() + off_iso.x() / asp, apex_uv.y() + off_iso.y());
  };
  const Eigen::Vector2f p_l = to_uv(-sweep_v * fwd - wing_span_v * perp);
  const Eigen::Vector2f p_r = to_uv(-sweep_v * fwd + wing_span_v * perp);

  // Smoked backing stroke + bright core stroke
  const Eigen::Vector4f ch = mat.chassis_rgba(0.85f);
  const Eigen::Vector4f ch_soft(ch.x(), ch.y(), ch.z(), 0.0f);
  emit_feathered_line_uv(dst, p_l, apex_uv, asp, stroke_thick_v * 1.4f, stroke_thick_v * 2.6f, ch, ch_soft);
  emit_feathered_line_uv(dst, p_r, apex_uv, asp, stroke_thick_v * 1.4f, stroke_thick_v * 2.6f, ch, ch_soft);

  emit_feathered_line_uv(
      dst, p_l, apex_uv, asp, stroke_thick_v * 0.55f, stroke_thick_v * 1.55f,
      mat.core_rgba(), mat.corona_rgba());
  emit_feathered_line_uv(
      dst, p_r, apex_uv, asp, stroke_thick_v * 0.55f, stroke_thick_v * 1.55f,
      mat.core_rgba(), mat.corona_rgba());
}

void ScreenSpaceHudBuilder::emit_peripheral_edge_pulse_uv(
    std::vector<ScreenSpaceVertexUv>& dst,
    float aspect_w_over_h,
    float margin_depth_v,
    const Eigen::Vector4f& edge_rgba,
    bool directional_only,
    float dir_clock_rad,
    float dir_half_cone_rad) {
  if (edge_rgba.w() <= 0.003f || margin_depth_v <= 0.002f) return;
  const float asp = std::max(0.25f, aspect_w_over_h);
  constexpr int kPerimeterSegs = 48;

  // Parameterize screen border ellipse/rounded-rect in perimeter angle around center (0.5, 0.5)
  auto border_pt = [&](float ang) -> Eigen::Vector2f {
    const float sx = std::sin(ang);
    const float cy = -std::cos(ang);
    const float scale = 0.5f / std::max(std::abs(sx), std::abs(cy));
    return Eigen::Vector2f(0.5f + sx * scale, 0.5f + cy * scale);
  };
  auto inner_pt = [&](const Eigen::Vector2f& bp) -> Eigen::Vector2f {
    const Eigen::Vector2f to_c = Eigen::Vector2f(0.5f, 0.5f) - bp;
    return Eigen::Vector2f(
        bp.x() + to_c.x() * (2.0f * margin_depth_v / asp),
        bp.y() + to_c.y() * (2.0f * margin_depth_v));
  };
  auto sector_weight = [&](float ang) -> float {
    if (!directional_only) return 1.0f;
    float d = std::fmod(ang - dir_clock_rad + 3.0f * static_cast<float>(std::numbers::pi),
                        2.0f * static_cast<float>(std::numbers::pi)) -
              static_cast<float>(std::numbers::pi);
    if (d < -static_cast<float>(std::numbers::pi)) d += 2.0f * static_cast<float>(std::numbers::pi);
    return 1.0f - curves::smoothstep(dir_half_cone_rad * 0.45f, dir_half_cone_rad, std::abs(d));
  };

  const Eigen::Vector4f zero_col(edge_rgba.x(), edge_rgba.y(), edge_rgba.z(), 0.0f);
  for (int i = 0; i < kPerimeterSegs; ++i) {
    const float a0 =
        2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i) / kPerimeterSegs);
    const float a1 =
        2.0f * static_cast<float>(std::numbers::pi) * (static_cast<float>(i + 1) / kPerimeterSegs);
    const float w0 = sector_weight(a0);
    const float w1 = sector_weight(a1);
    if (w0 <= 0.005f && w1 <= 0.005f) continue;

    const Eigen::Vector2f b0 = border_pt(a0);
    const Eigen::Vector2f b1 = border_pt(a1);
    const Eigen::Vector2f i0 = inner_pt(b0);
    const Eigen::Vector2f i1 = inner_pt(b1);
    const Eigen::Vector4f c0(edge_rgba.x(), edge_rgba.y(), edge_rgba.z(), edge_rgba.w() * w0);
    const Eigen::Vector4f c1(edge_rgba.x(), edge_rgba.y(), edge_rgba.z(), edge_rgba.w() * w1);
    push_quad_uv(dst, b0, b1, i1, i0, c0, c1, zero_col, zero_col);
  }
}

float ScreenSpaceHudBuilder::measure_vector_text_width_u(
    std::string_view text,
    float glyph_height_v,
    float aspect_w_over_h) noexcept {
  if (text.empty()) return 0.0f;
  const float asp = std::max(0.25f, aspect_w_over_h);
  float total_iso = 0.0f;
  for (std::size_t i = 0; i < text.size(); ++i) {
    const VectorGlyph g = lookup_vector_glyph(text[i]);
    const float sc = char_scale_for_smallcaps(text[i]);
    total_iso += g.advance * glyph_height_v * sc;
    if (i + 1u < text.size()) total_iso += 0.14f * glyph_height_v;
  }
  return total_iso / asp;
}

void ScreenSpaceHudBuilder::emit_vector_text_uv(
    std::vector<ScreenSpaceVertexUv>& dst,
    const Eigen::Vector2f& anchor_uv,
    std::string_view text,
    float glyph_height_v,
    float aspect_w_over_h,
    const Eigen::Vector4f& fg_rgba,
    float align_x,
    bool subtle_shadow) {
  if (text.empty() || glyph_height_v <= 1e-4f || fg_rgba.w() <= 0.003f) return;
  const float asp = std::max(0.25f, aspect_w_over_h);
  const float total_u = measure_vector_text_width_u(text, glyph_height_v, asp);
  const float start_u = anchor_uv.x() - align_x * total_u;
  const float top_v = anchor_uv.y() - 0.5f * glyph_height_v;
  const float stroke_v = std::max(0.00075f, glyph_height_v * 0.082f);

  auto draw_pass = [&](float du, float dv, const Eigen::Vector4f& col, const Eigen::Vector4f& soft) {
    float cur_u = start_u + du;
    for (std::size_t i = 0; i < text.size(); ++i) {
      const char ch = text[i];
      const VectorGlyph g = lookup_vector_glyph(ch);
      const float sc = char_scale_for_smallcaps(ch);
      const float gh_v = glyph_height_v * sc;
      const float gh_u = gh_v / asp;
      const float y_off = top_v + dv + (glyph_height_v - gh_v);
      for (int s = 0; s < g.count; ++s) {
        const auto& seg = g.segs[static_cast<std::size_t>(s)];
        const Eigen::Vector2f p0(cur_u + seg.x0 * gh_u, y_off + seg.y0 * gh_v);
        const Eigen::Vector2f p1(cur_u + seg.x1 * gh_u, y_off + seg.y1 * gh_v);
        emit_feathered_line_uv(dst, p0, p1, asp, stroke_v, stroke_v * 1.9f, col, soft);
      }
      cur_u += g.advance * gh_u + (0.14f * glyph_height_v) / asp;
    }
  };

  if (subtle_shadow) {
    const Eigen::Vector4f sh(0.02f, 0.04f, 0.07f, fg_rgba.w() * 0.72f);
    const Eigen::Vector4f sh_soft(0.02f, 0.04f, 0.07f, 0.0f);
    draw_pass(0.0010f, 0.0015f, sh, sh_soft);
  }
  const Eigen::Vector4f fg_soft(fg_rgba.x(), fg_rgba.y(), fg_rgba.z(), fg_rgba.w() * 0.35f);
  draw_pass(0.0f, 0.0f, fg_rgba, fg_soft);
}

}  // namespace ar_fpv::visual_design
