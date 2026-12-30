#include "roi_projector_and_occlusion_gate.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include "kannala_brandt.hpp"

namespace ar_fpv {
namespace {

bool ray_aabb_hit(
    const Eigen::Vector3f& orig,
    const Eigen::Vector3f& inv_dir,
    const Eigen::Vector3f& bmin,
    const Eigen::Vector3f& bmax,
    float t_min,
    float t_max) noexcept {
  for (int a = 0; a < 3; ++a) {
    float t0 = (bmin[a] - orig[a]) * inv_dir[a];
    float t1 = (bmax[a] - orig[a]) * inv_dir[a];
    if (t0 > t1) std::swap(t0, t1);
    t_min = std::max(t_min, t0);
    t_max = std::min(t_max, t1);
    if (t_max < t_min) return false;
  }
  return true;
}

float ray_tri_hit(
    const Eigen::Vector3f& orig,
    const Eigen::Vector3f& dir,
    const Eigen::Vector3f& v0,
    const Eigen::Vector3f& e1,
    const Eigen::Vector3f& e2,
    float t_min,
    float t_max) noexcept {
  const Eigen::Vector3f pvec = dir.cross(e2);
  const float det = e1.dot(pvec);
  if (std::fabs(det) < 1e-8f) return -1.0f;
  const float inv_det = 1.0f / det;
  const Eigen::Vector3f tvec = orig - v0;
  const float u = tvec.dot(pvec) * inv_det;
  if (u < 0.0f || u > 1.0f) return -1.0f;
  const Eigen::Vector3f qvec = tvec.cross(e1);
  const float v = dir.dot(qvec) * inv_det;
  if (v < 0.0f || (u + v) > 1.0f) return -1.0f;
  const float t = e2.dot(qvec) * inv_det;
  if (t >= t_min && t <= t_max) return t;
  return -1.0f;
}

}  // namespace

void StaticMeshRayOccluder::build(const StaticTerrainMesh& mesh) {
  tris_.clear();
  nodes_.clear();
  const std::size_t n_tris = mesh.indices.size() / 3u;
  if (n_tris == 0 || mesh.vertices_enu_m.empty()) return;

  tris_.reserve(n_tris);
  for (std::size_t i = 0; i < n_tris; ++i) {
    const std::uint32_t i0 = mesh.indices[3u * i + 0u];
    const std::uint32_t i1 = mesh.indices[3u * i + 1u];
    const std::uint32_t i2 = mesh.indices[3u * i + 2u];
    if (i0 >= mesh.vertices_enu_m.size() ||
        i1 >= mesh.vertices_enu_m.size() ||
        i2 >= mesh.vertices_enu_m.size()) {
      continue;
    }
    const Eigen::Vector3f& v0 = mesh.vertices_enu_m[i0];
    const Eigen::Vector3f& v1 = mesh.vertices_enu_m[i1];
    const Eigen::Vector3f& v2 = mesh.vertices_enu_m[i2];
    Tri t{};
    t.v0 = v0;
    t.e1 = v1 - v0;
    t.e2 = v2 - v0;
    t.centroid = (v0 + v1 + v2) * (1.0f / 3.0f);
    t.bmin = v0.cwiseMin(v1).cwiseMin(v2);
    t.bmax = v0.cwiseMax(v1).cwiseMax(v2);
    tris_.push_back(t);
  }
  if (!tris_.empty()) {
    nodes_.reserve(2u * tris_.size());
    build_recursive(0, static_cast<int>(tris_.size()));
  }
}

void StaticMeshRayOccluder::build_from_expanded_triangles(
    std::span<const Eigen::Vector3f> expanded_tris_enu) {
  tris_.clear();
  nodes_.clear();
  const std::size_t n_tris = expanded_tris_enu.size() / 3u;
  if (n_tris == 0) return;

  tris_.reserve(n_tris);
  for (std::size_t i = 0; i < n_tris; ++i) {
    const Eigen::Vector3f& v0 = expanded_tris_enu[3u * i + 0u];
    const Eigen::Vector3f& v1 = expanded_tris_enu[3u * i + 1u];
    const Eigen::Vector3f& v2 = expanded_tris_enu[3u * i + 2u];
    Tri t{};
    t.v0 = v0;
    t.e1 = v1 - v0;
    t.e2 = v2 - v0;
    t.centroid = (v0 + v1 + v2) * (1.0f / 3.0f);
    t.bmin = v0.cwiseMin(v1).cwiseMin(v2);
    t.bmax = v0.cwiseMax(v1).cwiseMax(v2);
    tris_.push_back(t);
  }
  nodes_.reserve(2u * tris_.size());
  build_recursive(0, static_cast<int>(tris_.size()));
}

int StaticMeshRayOccluder::build_recursive(int begin, int end) {
  const int node_idx = static_cast<int>(nodes_.size());
  nodes_.push_back(Node{});

  Eigen::Vector3f bmin = tris_[static_cast<std::size_t>(begin)].bmin;
  Eigen::Vector3f bmax = tris_[static_cast<std::size_t>(begin)].bmax;
  Eigen::Vector3f cmin = tris_[static_cast<std::size_t>(begin)].centroid;
  Eigen::Vector3f cmax = tris_[static_cast<std::size_t>(begin)].centroid;
  for (int i = begin + 1; i < end; ++i) {
    const auto& tr = tris_[static_cast<std::size_t>(i)];
    bmin = bmin.cwiseMin(tr.bmin);
    bmax = bmax.cwiseMax(tr.bmax);
    cmin = cmin.cwiseMin(tr.centroid);
    cmax = cmax.cwiseMax(tr.centroid);
  }
  nodes_[static_cast<std::size_t>(node_idx)].bmin = bmin;
  nodes_[static_cast<std::size_t>(node_idx)].bmax = bmax;

  const int count = end - begin;
  if (count <= 8) {
    nodes_[static_cast<std::size_t>(node_idx)].tri_begin = begin;
    nodes_[static_cast<std::size_t>(node_idx)].tri_count = count;
    return node_idx;
  }

  const Eigen::Vector3f ext = cmax - cmin;
  int axis = 0;
  if (ext.y() > ext.x() && ext.y() >= ext.z()) axis = 1;
  else if (ext.z() > ext.x() && ext.z() > ext.y()) axis = 2;

  const int mid = begin + count / 2;
  std::nth_element(
      tris_.begin() + begin,
      tris_.begin() + mid,
      tris_.begin() + end,
      [axis](const Tri& a, const Tri& b) { return a.centroid[axis] < b.centroid[axis]; });

  const int left_idx = build_recursive(begin, mid);
  const int right_idx = build_recursive(mid, end);
  nodes_[static_cast<std::size_t>(node_idx)].left = left_idx;
  nodes_[static_cast<std::size_t>(node_idx)].right = right_idx;
  return node_idx;
}

double StaticMeshRayOccluder::raycast_distance(
    const Eigen::Vector3d& origin_enu,
    const Eigen::Vector3d& unit_dir_enu,
    double t_min_m,
    double t_max_m) const noexcept {
  if (nodes_.empty()) return t_max_m + 1.0;

  const Eigen::Vector3f orig = origin_enu.cast<float>();
  const Eigen::Vector3f dir = unit_dir_enu.cast<float>();
  Eigen::Vector3f inv_dir;
  for (int a = 0; a < 3; ++a) {
    const float d = dir[a];
    inv_dir[a] = (std::fabs(d) > 1e-8f) ? (1.0f / d) : ((d >= 0.0f) ? 1e8f : -1e8f);
  }

  float closest = static_cast<float>(t_max_m);
  bool hit_any = false;
  const float t_min_f = static_cast<float>(t_min_m);

  int stack[64];
  int sp = 0;
  stack[sp++] = 0;

  while (sp > 0) {
    const Node& nd = nodes_[static_cast<std::size_t>(stack[--sp])];
    if (!ray_aabb_hit(orig, inv_dir, nd.bmin, nd.bmax, t_min_f, closest)) {
      continue;
    }
    if (nd.left < 0) {
      for (int i = 0; i < nd.tri_count; ++i) {
        const Tri& tr = tris_[static_cast<std::size_t>(nd.tri_begin + i)];
        const float th = ray_tri_hit(orig, dir, tr.v0, tr.e1, tr.e2, t_min_f, closest);
        if (th >= t_min_f && th < closest) {
          closest = th;
          hit_any = true;
        }
      }
    } else {
      if (sp + 2 <= 64) {
        stack[sp++] = nd.right;
        stack[sp++] = nd.left;
      }
    }
  }
  return hit_any ? static_cast<double>(closest) : (t_max_m + 1.0);
}

RoiWindow compute_peer_roi_window(
    const KannalaBrandtIntrinsics& intr,
    const Sophus::SE3d& T_world_ego_cam,
    float ego_pos_std_m,
    float ego_att_std_rad,
    const StampedPoseState& peer_state,
    const PeerGraphicsConfig& cfg,
    const StaticMeshRayOccluder* optional_occluder) noexcept {
  RoiWindow out{};
  if (intr.width == 0 || intr.height == 0) {
    return out;
  }

  const Eigen::Vector3d p_peer_enu = peer_state.T_world_body.translation();
  const Eigen::Vector3d p_ego_cam_enu = T_world_ego_cam.translation();
  const Eigen::Vector3d diff_enu = p_peer_enu - p_ego_cam_enu;
  const double r = diff_enu.norm();
  out.range_m = r;
  if (r < 0.25 || r > cfg.max_cv_range_m * 2.5) {
    return out;
  }

  const Eigen::Vector3d p_cam_rdf = T_world_ego_cam.inverse() * p_peer_enu;
  if (p_cam_rdf.z() <= 0.10) {
    return out;
  }

  const auto px_opt = project_rdf_to_pixel(intr, p_cam_rdf);
  if (!px_opt.has_value()) {
    return out;
  }
  const double u0 = px_opt->x();
  const double v0 = px_opt->y();
  if (u0 < -16.0 || u0 >= static_cast<double>(intr.width) + 16.0 ||
      v0 < -16.0 || v0 >= static_cast<double>(intr.height) + 16.0) {
    return out;
  }

  const double f_eq = 0.5 * (intr.fx + intr.fy);
  const double sigma_pos = std::sqrt(
      static_cast<double>(ego_pos_std_m) * ego_pos_std_m +
      static_cast<double>(peer_state.pos_std_m) * peer_state.pos_std_m);
  const double speed_mps = peer_state.v_world_enu.norm();
  const double r_px = std::hypot(u0 - intr.cx, v0 - intr.cy);
  const double att_margin_px =
      std::max(f_eq, r_px) * 3.0 * std::max(0.002, static_cast<double>(ego_att_std_rad));

  out.expected_quad_radius_px = std::max(1.0, (f_eq / r) * cfg.quad_half_span_m);
  const double raw_rad_px =
      (f_eq / r) * (cfg.quad_half_span_m + 3.0 * sigma_pos + speed_mps * cfg.residual_sync_std_s) +
      att_margin_px + 6.0;
  const int half_box = static_cast<int>(std::clamp(std::ceil(raw_rad_px), 24.0, 96.0));

  const int ix0 = std::clamp(static_cast<int>(std::floor(u0)) - half_box, 0, static_cast<int>(intr.width) - 1);
  const int iy0 = std::clamp(static_cast<int>(std::floor(v0)) - half_box, 0, static_cast<int>(intr.height) - 1);
  const int ix1 = std::clamp(static_cast<int>(std::ceil(u0)) + half_box, ix0 + 1, static_cast<int>(intr.width));
  const int iy1 = std::clamp(static_cast<int>(std::ceil(v0)) + half_box, iy0 + 1, static_cast<int>(intr.height));

  out.u0_px = u0;
  out.v0_px = v0;
  out.x0 = ix0;
  out.y0 = iy0;
  out.width = ix1 - ix0;
  out.height = iy1 - iy0;
  out.in_front_and_in_fov = (out.width >= 12 && out.height >= 12 &&
                             u0 >= 0.0 && u0 < static_cast<double>(intr.width) &&
                             v0 >= 0.0 && v0 < static_cast<double>(intr.height));

  if (out.in_front_and_in_fov && optional_occluder != nullptr && !optional_occluder->empty()) {
    const Eigen::Vector3d unit_dir = diff_enu / r;
    const double t_hit = optional_occluder->raycast_distance(p_ego_cam_enu, unit_dir, 0.20, r);
    out.static_mesh_depth_m = t_hit;
    if (t_hit < r - cfg.static_occlusion_margin_m) {
      out.occluded_by_static_mesh = true;
    }
  }
  return out;
}

Bt709Ycbcr sample_frame_bilinear_bt709(
    std::span<const std::uint8_t> frame_bytes,
    std::uint32_t width,
    std::uint32_t height,
    VideoPixelFormat format,
    float u_px,
    float v_px) noexcept {
  Bt709Ycbcr out{};
  if (width == 0 || height == 0 || frame_bytes.empty()) return out;

  const float uf = std::clamp(u_px - 0.5f, 0.0f, static_cast<float>(width - 1u));
  const float vf = std::clamp(v_px - 0.5f, 0.0f, static_cast<float>(height - 1u));
  const int x0 = static_cast<int>(std::floor(uf));
  const int y0 = static_cast<int>(std::floor(vf));
  const int x1 = std::min(x0 + 1, static_cast<int>(width) - 1);
  const int y1 = std::min(y0 + 1, static_cast<int>(height) - 1);
  const float fx = uf - static_cast<float>(x0);
  const float fy = vf - static_cast<float>(y0);
  const float w00 = (1.0f - fx) * (1.0f - fy);
  const float w10 = fx * (1.0f - fy);
  const float w01 = (1.0f - fx) * fy;
  const float w11 = fx * fy;

  if (format == VideoPixelFormat::kRgba8Unorm) {
    const std::size_t need = static_cast<std::size_t>(width) * height * 4u;
    if (frame_bytes.size() < need) return out;
    auto px = [&](int x, int y, int c) -> float {
      const std::size_t idx = (static_cast<std::size_t>(y) * width + static_cast<std::size_t>(x)) * 4u +
                              static_cast<std::size_t>(c);
      return static_cast<float>(frame_bytes[idx]) * (1.0f / 255.0f);
    };
    out.r = w00 * px(x0, y0, 0) + w10 * px(x1, y0, 0) + w01 * px(x0, y1, 0) + w11 * px(x1, y1, 0);
    out.g = w00 * px(x0, y0, 1) + w10 * px(x1, y0, 1) + w01 * px(x0, y1, 1) + w11 * px(x1, y1, 1);
    out.b = w00 * px(x0, y0, 2) + w10 * px(x1, y0, 2) + w01 * px(x0, y1, 2) + w11 * px(x1, y1, 2);
    out.y = 0.2126f * out.r + 0.7152f * out.g + 0.0722f * out.b;
    out.cb = 0.5389f * (out.b - out.y);
    out.cr = 0.6350f * (out.r - out.y);
    return out;
  }

  // 2-plane NV12: Y plane [W * H], interleaved UV plane [(W/2) * (H/2) * 2]
  const std::size_t y_plane_bytes = static_cast<std::size_t>(width) * height;
  const std::uint32_t cw = width / 2u;
  const std::uint32_t ch = height / 2u;
  const std::size_t uv_plane_bytes = static_cast<std::size_t>(cw) * ch * 2u;
  if (cw == 0 || ch == 0 || frame_bytes.size() < y_plane_bytes + uv_plane_bytes) {
    return out;
  }

  auto y_tap = [&](int x, int y) -> float {
    return static_cast<float>(
        frame_bytes[static_cast<std::size_t>(y) * width + static_cast<std::size_t>(x)]);
  };
  const float y_raw =
      w00 * y_tap(x0, y0) + w10 * y_tap(x1, y0) + w01 * y_tap(x0, y1) + w11 * y_tap(x1, y1);

  const float cuf = std::clamp(0.5f * u_px - 0.5f, 0.0f, static_cast<float>(cw - 1u));
  const float cvf = std::clamp(0.5f * v_px - 0.5f, 0.0f, static_cast<float>(ch - 1u));
  const int cx0 = static_cast<int>(std::floor(cuf));
  const int cy0 = static_cast<int>(std::floor(cvf));
  const int cx1 = std::min(cx0 + 1, static_cast<int>(cw) - 1);
  const int cy1 = std::min(cy0 + 1, static_cast<int>(ch) - 1);
  const float cfx = cuf - static_cast<float>(cx0);
  const float cfy = cvf - static_cast<float>(cy0);
  const float cw00 = (1.0f - cfx) * (1.0f - cfy);
  const float cw10 = cfx * (1.0f - cfy);
  const float cw01 = (1.0f - cfx) * cfy;
  const float cw11 = cfx * cfy;

  auto uv_tap = [&](int x, int y, int c) -> float {
    const std::size_t idx =
        y_plane_bytes + (static_cast<std::size_t>(y) * cw + static_cast<std::size_t>(x)) * 2u +
        static_cast<std::size_t>(c);
    return static_cast<float>(frame_bytes[idx]);
  };
  const float cb_raw = cw00 * uv_tap(cx0, cy0, 0) + cw10 * uv_tap(cx1, cy0, 0) +
                       cw01 * uv_tap(cx0, cy1, 0) + cw11 * uv_tap(cx1, cy1, 0);
  const float cr_raw = cw00 * uv_tap(cx0, cy0, 1) + cw10 * uv_tap(cx1, cy0, 1) +
                       cw01 * uv_tap(cx0, cy1, 1) + cw11 * uv_tap(cx1, cy1, 1);

  if (format == VideoPixelFormat::kNv12Bt709Narrow) {
    out.y = std::clamp((y_raw - 16.0f) * (1.0f / 219.0f), 0.0f, 1.0f);
    out.cb = std::clamp((cb_raw - 128.0f) * (1.0f / 224.0f), -0.5f, 0.5f);
    out.cr = std::clamp((cr_raw - 128.0f) * (1.0f / 224.0f), -0.5f, 0.5f);
  } else {
    out.y = std::clamp(y_raw * (1.0f / 255.0f), 0.0f, 1.0f);
    out.cb = std::clamp((cb_raw - 128.0f) * (1.0f / 255.0f), -0.5f, 0.5f);
    out.cr = std::clamp((cr_raw - 128.0f) * (1.0f / 255.0f), -0.5f, 0.5f);
  }

  out.r = std::clamp(out.y + 1.5748f * out.cr, 0.0f, 1.0f);
  out.g = std::clamp(out.y - 0.1873f * out.cb - 0.4681f * out.cr, 0.0f, 1.0f);
  out.b = std::clamp(out.y + 1.8556f * out.cb, 0.0f, 1.0f);
  return out;
}

}  // namespace ar_fpv
