#include "compound_arena_simulator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <thread>

#include <Eigen/Geometry>

#include "kannala_brandt.hpp"

namespace ar_fpv::mapping {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

enum BoxFaceMask : std::uint8_t {
  kFaceSouth = 1u << 0,   // -Y
  kFaceNorth = 1u << 1,   // +Y
  kFaceWest = 1u << 2,    // -X
  kFaceEast = 1u << 3,    // +X
  kFaceTop = 1u << 4,     // +Z
  kFaceBottom = 1u << 5,  // -Z
  kFacesNoBottom = kFaceSouth | kFaceNorth | kFaceWest | kFaceEast | kFaceTop,
  kFacesAll = kFacesNoBottom | kFaceBottom,
};

void append_subdivided_box(
    StaticTerrainMesh& mesh,
    std::vector<ArenaSurfaceClass>& tri_classes,
    const Eigen::Vector3f& bmin,
    const Eigen::Vector3f& bmax,
    ArenaSurfaceClass wall_class,
    ArenaSurfaceClass roof_class,
    bool include_bottom,
    ArenaSurfaceClass bottom_class,
    float max_subdiv_m = 0.85f,
    std::uint8_t face_mask = kFacesAll) {
  auto emit_quad_grid = [&](const Eigen::Vector3f& origin,
                            const Eigen::Vector3f& u_vec,
                            const Eigen::Vector3f& v_vec,
                            ArenaSurfaceClass cls) {
    const int nu = std::max(1, static_cast<int>(std::ceil(u_vec.norm() / max_subdiv_m)));
    const int nv = std::max(1, static_cast<int>(std::ceil(v_vec.norm() / max_subdiv_m)));
    const auto base = static_cast<std::uint32_t>(mesh.vertices_enu_m.size());
    for (int iv = 0; iv <= nv; ++iv) {
      const float fv = static_cast<float>(iv) / static_cast<float>(nv);
      for (int iu = 0; iu <= nu; ++iu) {
        const float fu = static_cast<float>(iu) / static_cast<float>(nu);
        mesh.vertices_enu_m.push_back(origin + fu * u_vec + fv * v_vec);
      }
    }
    const int stride = nu + 1;
    for (int iv = 0; iv < nv; ++iv) {
      for (int iu = 0; iu < nu; ++iu) {
        const auto v00 = base + static_cast<std::uint32_t>(iv * stride + iu);
        const auto v10 = base + static_cast<std::uint32_t>(iv * stride + iu + 1);
        const auto v01 = base + static_cast<std::uint32_t>((iv + 1) * stride + iu);
        const auto v11 = base + static_cast<std::uint32_t>((iv + 1) * stride + iu + 1);
        mesh.indices.insert(mesh.indices.end(), {v00, v10, v11, v00, v11, v01});
        tri_classes.push_back(cls);
        tri_classes.push_back(cls);
      }
    }
  };

  const float dx = bmax.x() - bmin.x();
  const float dy = bmax.y() - bmin.y();
  const float dz = bmax.z() - bmin.z();

  if (face_mask & kFaceSouth) {
    emit_quad_grid(bmin, Eigen::Vector3f(dx, 0, 0), Eigen::Vector3f(0, 0, dz), wall_class);
  }
  if (face_mask & kFaceNorth) {
    emit_quad_grid(
        Eigen::Vector3f(bmax.x(), bmax.y(), bmin.z()),
        Eigen::Vector3f(-dx, 0, 0),
        Eigen::Vector3f(0, 0, dz),
        wall_class);
  }
  if (face_mask & kFaceWest) {
    emit_quad_grid(
        Eigen::Vector3f(bmin.x(), bmax.y(), bmin.z()),
        Eigen::Vector3f(0, -dy, 0),
        Eigen::Vector3f(0, 0, dz),
        wall_class);
  }
  if (face_mask & kFaceEast) {
    emit_quad_grid(
        Eigen::Vector3f(bmax.x(), bmin.y(), bmin.z()),
        Eigen::Vector3f(0, dy, 0),
        Eigen::Vector3f(0, 0, dz),
        wall_class);
  }
  if (face_mask & kFaceTop) {
    emit_quad_grid(
        Eigen::Vector3f(bmin.x(), bmin.y(), bmax.z()),
        Eigen::Vector3f(dx, 0, 0),
        Eigen::Vector3f(0, dy, 0),
        roof_class);
  }
  if (include_bottom && (face_mask & kFaceBottom)) {
    emit_quad_grid(
        Eigen::Vector3f(bmin.x(), bmax.y(), bmin.z()),
        Eigen::Vector3f(dx, 0, 0),
        Eigen::Vector3f(0, -dy, 0),
        bottom_class);
  }
}

void append_cylinder_z(
    StaticTerrainMesh& mesh,
    std::vector<ArenaSurfaceClass>& tri_classes,
    double cx,
    double cy,
    double z0,
    double z1,
    double r0,
    double r1,
    int n_seg,
    int n_bands,
    bool cap_top,
    ArenaSurfaceClass cls,
    bool cap_bottom = false) {
  const auto base = static_cast<std::uint32_t>(mesh.vertices_enu_m.size());
  for (int b = 0; b <= n_bands; ++b) {
    const double fb = static_cast<double>(b) / static_cast<double>(n_bands);
    const double z = z0 + fb * (z1 - z0);
    const double r = r0 + fb * (r1 - r0);
    for (int s = 0; s < n_seg; ++s) {
      const double ang = (2.0 * kPi * s) / n_seg;
      mesh.vertices_enu_m.emplace_back(
          static_cast<float>(cx + r * std::cos(ang)),
          static_cast<float>(cy + r * std::sin(ang)),
          static_cast<float>(z));
    }
  }
  for (int b = 0; b < n_bands; ++b) {
    const int r_lo = b * n_seg;
    const int r_hi = (b + 1) * n_seg;
    for (int s = 0; s < n_seg; ++s) {
      const int sn = (s + 1) % n_seg;
      const auto i00 = base + static_cast<std::uint32_t>(r_lo + s);
      const auto i10 = base + static_cast<std::uint32_t>(r_lo + sn);
      const auto i01 = base + static_cast<std::uint32_t>(r_hi + s);
      const auto i11 = base + static_cast<std::uint32_t>(r_hi + sn);
      mesh.indices.insert(mesh.indices.end(), {i00, i10, i11, i00, i11, i01});
      tri_classes.push_back(cls);
      tri_classes.push_back(cls);
    }
  }
  if (cap_top) {
    const auto apex = static_cast<std::uint32_t>(mesh.vertices_enu_m.size());
    mesh.vertices_enu_m.emplace_back(
        static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(z1 + 0.04));
    const int r_top = n_bands * n_seg;
    for (int s = 0; s < n_seg; ++s) {
      const int sn = (s + 1) % n_seg;
      mesh.indices.insert(
          mesh.indices.end(),
          {base + static_cast<std::uint32_t>(r_top + s),
           base + static_cast<std::uint32_t>(r_top + sn),
           apex});
      tri_classes.push_back(cls);
    }
  }
  if (cap_bottom) {
    const auto nadir = static_cast<std::uint32_t>(mesh.vertices_enu_m.size());
    mesh.vertices_enu_m.emplace_back(
        static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(z0 - 0.02));
    for (int s = 0; s < n_seg; ++s) {
      const int sn = (s + 1) % n_seg;
      mesh.indices.insert(
          mesh.indices.end(),
          {base + static_cast<std::uint32_t>(sn),
           base + static_cast<std::uint32_t>(s),
           nadir});
      tri_classes.push_back(cls);
    }
  }
}

void append_tree_with_canopy(
    StaticTerrainMesh& mesh,
    std::vector<ArenaSurfaceClass>& tri_classes,
    double tx,
    double ty,
    double z_ground,
    double r_trunk,
    double h_trunk,
    double r_can,
    double h_can) {
  const double zb = z_ground - 0.10;
  const double zc0 = zb + h_trunk - 0.25;
  append_cylinder_z(
      mesh, tri_classes, tx, ty, zb, zc0, r_trunk, 0.92 * r_trunk, 24, 4, false,
      ArenaSurfaceClass::kTreeTrunkOrCanopy);
  append_cylinder_z(
      mesh, tri_classes, tx, ty, zc0, zc0 + 0.14 * h_can, 0.92 * r_trunk, 0.74 * r_can, 26, 2,
      false, ArenaSurfaceClass::kTreeTrunkOrCanopy);
  append_cylinder_z(
      mesh, tri_classes, tx, ty, zc0 + 0.14 * h_can, zc0 + 0.58 * h_can, 0.74 * r_can, r_can, 26,
      3, false, ArenaSurfaceClass::kTreeTrunkOrCanopy);
  append_cylinder_z(
      mesh, tri_classes, tx, ty, zc0 + 0.58 * h_can, zc0 + h_can, r_can, 0.22 * r_can, 26, 3, true,
      ArenaSurfaceClass::kTreeTrunkOrCanopy);
}

// Exact Euclidean point-to-3D-triangle squared distance (Ericson, Real-Time Collision Detection)
float point_to_triangle_dist_sq(
    const Eigen::Vector3f& p,
    const Eigen::Vector3f& a,
    const Eigen::Vector3f& ab,
    const Eigen::Vector3f& ac) noexcept {
  const Eigen::Vector3f ap = p - a;
  const float d1 = ab.dot(ap);
  const float d2 = ac.dot(ap);
  if (d1 <= 0.0f && d2 <= 0.0f) return ap.squaredNorm();

  const Eigen::Vector3f bp = p - (a + ab);
  const float d3 = ab.dot(bp);
  const float d4 = ac.dot(bp);
  if (d3 >= 0.0f && d4 <= d3) return bp.squaredNorm();

  const float vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
    const float v = d1 / (d1 - d3);
    return (p - (a + v * ab)).squaredNorm();
  }

  const Eigen::Vector3f cp = p - (a + ac);
  const float d5 = ab.dot(cp);
  const float d6 = ac.dot(cp);
  if (d6 >= 0.0f && d5 <= d6) return cp.squaredNorm();

  const float vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
    const float w = d2 / (d2 - d6);
    return (p - (a + w * ac)).squaredNorm();
  }

  const float va = d3 * d6 - d5 * d4;
  if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
    const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return (p - (a + ab + w * (ac - ab))).squaredNorm();
  }

  const float denom = 1.0f / (va + vb + vc);
  const float v = vb * denom;
  const float w = vc * denom;
  return (p - (a + ab * v + ac * w)).squaredNorm();
}

struct RayBvhNode {
  Eigen::Vector3f bmin = Eigen::Vector3f::Zero();
  Eigen::Vector3f bmax = Eigen::Vector3f::Zero();
  int left = -1;
  int right = -1;
  int start = 0;
  int count = 0;
  bool has_non_terrain = false;
};

class MeshRaycasterBvh {
 public:
  struct Hit {
    float t = std::numeric_limits<float>::infinity();
    std::uint32_t tri_idx = 0;
    Eigen::Vector3f normal = Eigen::Vector3f::UnitZ();
  };

  void build(const StaticTerrainMesh& mesh, const std::vector<ArenaSurfaceClass>& classes) {
    const std::size_t n_t = mesh.indices.size() / 3u;
    tris_.resize(n_t);
    order_.resize(n_t);
    for (std::size_t t = 0; t < n_t; ++t) {
      const Eigen::Vector3f& a = mesh.vertices_enu_m[mesh.indices[3u * t + 0u]];
      const Eigen::Vector3f& b = mesh.vertices_enu_m[mesh.indices[3u * t + 1u]];
      const Eigen::Vector3f& c = mesh.vertices_enu_m[mesh.indices[3u * t + 2u]];
      tris_[t].a = a;
      tris_[t].e1 = b - a;
      tris_[t].e2 = c - a;
      Eigen::Vector3f n = tris_[t].e1.cross(tris_[t].e2);
      const float nl = n.norm();
      tris_[t].normal =
          (nl > 1e-8f) ? Eigen::Vector3f(n / nl) : Eigen::Vector3f(0.0f, 0.0f, 1.0f);
      tris_[t].bmin = a.cwiseMin(b).cwiseMin(c);
      tris_[t].bmax = a.cwiseMax(b).cwiseMax(c);
      tris_[t].centroid = (a + b + c) * (1.0f / 3.0f);
      tris_[t].is_obstacle =
          (t < classes.size()) && (classes[t] != ArenaSurfaceClass::kTerrain);
      order_[t] = static_cast<std::uint32_t>(t);
    }
    nodes_.clear();
    nodes_.reserve(n_t * 2u);
    if (n_t > 0u) {
      build_rec(0, static_cast<int>(n_t));
    }
  }

  [[nodiscard]] bool intersect(
      const Eigen::Vector3f& orig,
      const Eigen::Vector3f& dir,
      float t_max,
      Hit* out_hit) const noexcept {
    if (nodes_.empty()) return false;
    const Eigen::Vector3f inv_dir(
        1.0f / ((std::abs(dir.x()) > 1e-8f) ? dir.x() : 1e-8f),
        1.0f / ((std::abs(dir.y()) > 1e-8f) ? dir.y() : 1e-8f),
        1.0f / ((std::abs(dir.z()) > 1e-8f) ? dir.z() : 1e-8f));

    Hit best{};
    best.t = t_max;
    bool hit_any = false;

    std::array<int, 64> stack{};
    int sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
      const RayBvhNode& node = nodes_[static_cast<std::size_t>(stack[--sp])];
      const Eigen::Vector3f t0 = (node.bmin - orig).cwiseProduct(inv_dir);
      const Eigen::Vector3f t1 = (node.bmax - orig).cwiseProduct(inv_dir);
      const Eigen::Vector3f tsmall = t0.cwiseMin(t1);
      const Eigen::Vector3f tbig = t0.cwiseMax(t1);
      const float tmin = std::max({0.05f, tsmall.x(), tsmall.y(), tsmall.z()});
      const float tmax = std::min({best.t, tbig.x(), tbig.y(), tbig.z()});
      if (tmax < tmin) continue;

      if (node.count > 0) {
        for (int i = 0; i < node.count; ++i) {
          const std::uint32_t ti = order_[static_cast<std::size_t>(node.start + i)];
          const auto& tr = tris_[ti];
          const Eigen::Vector3f pvec = dir.cross(tr.e2);
          const float det = tr.e1.dot(pvec);
          if (std::abs(det) < 1e-8f) continue;
          const float inv_det = 1.0f / det;
          const Eigen::Vector3f tvec = orig - tr.a;
          const float u = tvec.dot(pvec) * inv_det;
          if (u < 0.0f || u > 1.0f) continue;
          const Eigen::Vector3f qvec = tvec.cross(tr.e1);
          const float v = dir.dot(qvec) * inv_det;
          if (v < 0.0f || u + v > 1.0f) continue;
          const float t = tr.e2.dot(qvec) * inv_det;
          if (t >= 0.08f && t < best.t) {
            best.t = t;
            best.tri_idx = ti;
            best.normal = (tr.normal.dot(dir) < 0.0f) ? tr.normal : -tr.normal;
            hit_any = true;
          }
        }
      } else {
        if (node.left >= 0 && sp < 62) stack[sp++] = node.left;
        if (node.right >= 0 && sp < 62) stack[sp++] = node.right;
      }
    }

    if (hit_any && out_hit) *out_hit = best;
    return hit_any;
  }

  [[nodiscard]] double min_distance_m(
      const Eigen::Vector3f& p,
      float max_r,
      bool obstacles_only) const noexcept {
    if (nodes_.empty()) return static_cast<double>(max_r);
    float best_d2 = max_r * max_r;

    auto box_d2 = [&](const RayBvhNode& nd) -> float {
      const float dx = std::max({0.0f, nd.bmin.x() - p.x(), p.x() - nd.bmax.x()});
      const float dy = std::max({0.0f, nd.bmin.y() - p.y(), p.y() - nd.bmax.y()});
      const float dz = std::max({0.0f, nd.bmin.z() - p.z(), p.z() - nd.bmax.z()});
      return dx * dx + dy * dy + dz * dz;
    };

    std::array<int, 64> stack{};
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
      const RayBvhNode& node = nodes_[static_cast<std::size_t>(stack[--sp])];
      if (obstacles_only && !node.has_non_terrain) continue;
      if (box_d2(node) >= best_d2) continue;

      if (node.count > 0) {
        for (int i = 0; i < node.count; ++i) {
          const auto& tr = tris_[order_[static_cast<std::size_t>(node.start + i)]];
          if (obstacles_only && !tr.is_obstacle) continue;
          const float d2 = point_to_triangle_dist_sq(p, tr.a, tr.e1, tr.e2);
          if (d2 < best_d2) best_d2 = d2;
        }
      } else {
        const int l = node.left;
        const int r = node.right;
        if (l >= 0 && r >= 0) {
          const float dl = box_d2(nodes_[static_cast<std::size_t>(l)]);
          const float dr = box_d2(nodes_[static_cast<std::size_t>(r)]);
          if (dl < dr) {
            if (dr < best_d2 && sp < 62) stack[sp++] = r;
            if (dl < best_d2 && sp < 62) stack[sp++] = l;
          } else {
            if (dl < best_d2 && sp < 62) stack[sp++] = l;
            if (dr < best_d2 && sp < 62) stack[sp++] = r;
          }
        } else if (l >= 0 && sp < 62) {
          stack[sp++] = l;
        } else if (r >= 0 && sp < 62) {
          stack[sp++] = r;
        }
      }
    }
    return std::sqrt(static_cast<double>(best_d2));
  }

 private:
  struct FastTri {
    Eigen::Vector3f a;
    Eigen::Vector3f e1;
    Eigen::Vector3f e2;
    Eigen::Vector3f normal;
    Eigen::Vector3f bmin;
    Eigen::Vector3f bmax;
    Eigen::Vector3f centroid;
    bool is_obstacle = false;
  };

  int build_rec(int start, int end) {
    const int idx = static_cast<int>(nodes_.size());
    nodes_.emplace_back();

    Eigen::Vector3f bmin = Eigen::Vector3f::Constant(1e9f);
    Eigen::Vector3f bmax = Eigen::Vector3f::Constant(-1e9f);
    Eigen::Vector3f cmin = Eigen::Vector3f::Constant(1e9f);
    Eigen::Vector3f cmax = Eigen::Vector3f::Constant(-1e9f);
    bool any_obs = false;
    for (int i = start; i < end; ++i) {
      const auto& t = tris_[order_[static_cast<std::size_t>(i)]];
      bmin = bmin.cwiseMin(t.bmin);
      bmax = bmax.cwiseMax(t.bmax);
      cmin = cmin.cwiseMin(t.centroid);
      cmax = cmax.cwiseMax(t.centroid);
      if (t.is_obstacle) any_obs = true;
    }
    nodes_[static_cast<std::size_t>(idx)].bmin = bmin;
    nodes_[static_cast<std::size_t>(idx)].bmax = bmax;
    nodes_[static_cast<std::size_t>(idx)].has_non_terrain = any_obs;

    const int count = end - start;
    if (count <= 8) {
      nodes_[static_cast<std::size_t>(idx)].start = start;
      nodes_[static_cast<std::size_t>(idx)].count = count;
      return idx;
    }

    const Eigen::Vector3f ext = cmax - cmin;
    int axis = 0;
    if (ext.y() > ext.x() && ext.y() >= ext.z()) axis = 1;
    if (ext.z() > ext.x() && ext.z() > ext.y()) axis = 2;

    const int mid = (start + end) / 2;
    std::nth_element(
        order_.begin() + start,
        order_.begin() + mid,
        order_.begin() + end,
        [&](std::uint32_t a, std::uint32_t b) {
          return tris_[a].centroid[axis] < tris_[b].centroid[axis];
        });

    const int left = build_rec(start, mid);
    const int right = build_rec(mid, end);
    nodes_[static_cast<std::size_t>(idx)].left = left;
    nodes_[static_cast<std::size_t>(idx)].right = right;
    return idx;
  }

  std::vector<FastTri> tris_;
  std::vector<std::uint32_t> order_;
  std::vector<RayBvhNode> nodes_;
};

inline float hash3_f32(int ix, int iy, int iz) noexcept {
  std::uint32_t n = static_cast<std::uint32_t>(ix) * 374761393U +
                    static_cast<std::uint32_t>(iy) * 668265263U +
                    static_cast<std::uint32_t>(iz) * 2147483647U;
  n = (n ^ (n >> 13U)) * 1274126177U;
  return static_cast<float>((n ^ (n >> 16U)) & 0xFFFFU) / 65535.0f;
}

float smooth_noise3(float x, float y, float z) noexcept {
  const int ix = static_cast<int>(std::floor(x));
  const int iy = static_cast<int>(std::floor(y));
  const int iz = static_cast<int>(std::floor(z));
  const float fx = x - ix;
  const float fy = y - iy;
  const float fz = z - iz;
  const float ux = fx * fx * (3.0f - 2.0f * fx);
  const float uy = fy * fy * (3.0f - 2.0f * fy);
  const float uz = fz * fz * (3.0f - 2.0f * fz);

  auto c = [&](int dx, int dy, int dz) { return hash3_f32(ix + dx, iy + dy, iz + dz); };
  const float c00 = c(0, 0, 0) + ux * (c(1, 0, 0) - c(0, 0, 0));
  const float c10 = c(0, 1, 0) + ux * (c(1, 1, 0) - c(0, 1, 0));
  const float c01 = c(0, 0, 1) + ux * (c(1, 0, 1) - c(0, 0, 1));
  const float c11 = c(0, 1, 1) + ux * (c(1, 1, 1) - c(0, 1, 1));
  const float c0 = c00 + uy * (c10 - c00);
  const float c1 = c01 + uy * (c11 - c01);
  return c0 + uz * (c1 - c0);
}

float fbm_texture3(const Eigen::Vector3f& p, float base_freq) noexcept {
  return 0.38f * smooth_noise3(p.x() * base_freq, p.y() * base_freq, p.z() * base_freq) +
         0.31f * smooth_noise3(
                     p.x() * base_freq * 2.6f, p.y() * base_freq * 2.6f, p.z() * base_freq * 2.6f) +
         0.20f * smooth_noise3(
                     p.x() * base_freq * 5.8f, p.y() * base_freq * 5.8f, p.z() * base_freq * 5.8f) +
         0.11f * smooth_noise3(
                     p.x() * base_freq * 13.5f, p.y() * base_freq * 13.5f, p.z() * base_freq * 13.5f);
}

bool is_building_glass_window_bay(const Eigen::Vector3f& p, const Eigen::Vector3f& n) noexcept {
  if (std::abs(n.z()) > 0.25f) return false;
  if (std::abs(p.y() - (-3.20f)) < 0.08f && p.x() >= 23.3f && p.x() <= 25.2f &&
      p.z() >= 1.35f && p.z() <= 3.85f) {
    return true;
  }
  if (std::abs(p.x() - 18.50f) < 0.08f && p.y() >= -7.6f && p.y() <= -5.2f &&
      p.z() >= 1.35f && p.z() <= 3.85f) {
    return true;
  }
  if (std::abs(p.y() - 3.80f) < 0.08f && p.x() >= 24.6f && p.x() <= 27.4f &&
      p.z() >= 3.6f && p.z() <= 5.6f) {
    return true;
  }
  return false;
}

void shade_raycast_frame(
    const MeshRaycasterBvh& bvh,
    const CompoundArenaGroundTruth& arena,
    const std::vector<float>& ray_lut,
    int w,
    int h,
    double t_s,
    const Sophus::SE3d& T_world_cam_true,
    const SyntheticCaptureOptions& opts,
    std::vector<std::uint8_t>* out_rgb) {
  out_rgb->assign(static_cast<std::size_t>(w * h * 3), 0u);
  const Eigen::Vector3f cam_o = T_world_cam_true.translation().cast<float>();
  const Eigen::Matrix3f R_wc = T_world_cam_true.so3().matrix().cast<float>();
  const float t_f = static_cast<float>(t_s);
  const Eigen::Vector3f sun_dir = Eigen::Vector3f(0.46f, -0.35f, 0.815f).normalized();

  auto shade_rows = [&](int y0, int y1) {
    for (int y = y0; y < y1; ++y) {
    for (int x = 0; x < w; ++x) {
      const std::size_t idx = static_cast<std::size_t>(y * w + x);
      const float rx = ray_lut[4u * idx + 0u];
      const float ry = ray_lut[4u * idx + 1u];
      const float rz = ray_lut[4u * idx + 2u];
      const float valid = ray_lut[4u * idx + 3u];
      if (valid < 0.5f) continue;

      const Eigen::Vector3f dir_w = (R_wc * Eigen::Vector3f(rx, ry, rz)).normalized();
      MeshRaycasterBvh::Hit hit{};
      if (!bvh.intersect(cam_o, dir_w, 85.0f, &hit)) {
        const float sky_t = std::clamp(dir_w.z(), 0.0f, 1.0f);
        (*out_rgb)[3u * idx + 0u] = static_cast<std::uint8_t>(155.0f - 45.0f * sky_t);
        (*out_rgb)[3u * idx + 1u] = static_cast<std::uint8_t>(192.0f - 30.0f * sky_t);
        (*out_rgb)[3u * idx + 2u] = static_cast<std::uint8_t>(238.0f - 12.0f * sky_t);
        continue;
      }

      const Eigen::Vector3f p_hit = cam_o + hit.t * dir_w;
      const ArenaSurfaceClass cls = arena.triangle_classes[hit.tri_idx];

      Eigen::Vector3f albedo(0.5f, 0.5f, 0.5f);
      float spec_strength = 0.05f;
      float shininess = 16.0f;

      switch (cls) {
        case ArenaSurfaceClass::kTerrain: {
          const float tex = fbm_texture3(p_hit, 1.4f);
          const float med = smooth_noise3(p_hit.x() * 4.2f, p_hit.y() * 4.2f, 1.3f);
          const float m = 0.72f + 0.42f * tex + 0.20f * med;
          albedo = m * Eigen::Vector3f(0.24f, 0.42f, 0.19f);
          if (p_hit.x() > 17.0f && p_hit.x() < 21.0f && p_hit.y() > 0.2f && p_hit.y() < 2.8f) {
            spec_strength = 0.72f;
            shininess = 48.0f;
          }
          break;
        }
        case ArenaSurfaceClass::kBuildingConcrete:
        case ArenaSurfaceClass::kBuildingOverhang: {
          const float tex = fbm_texture3(p_hit, 1.6f);
          const float stain = smooth_noise3(p_hit.x() * 0.65f, p_hit.y() * 0.65f, p_hit.z() * 0.85f);
          const float m = 0.74f + 0.36f * tex + 0.22f * stain;
          albedo = m * Eigen::Vector3f(0.62f, 0.61f, 0.58f);
          spec_strength = 0.08f;
          break;
        }
        case ArenaSurfaceClass::kSpecularGlassOrMetal: {
          if (std::abs(hit.normal.z()) > 0.5f) {
            const float ox = 0.76f + 0.38f * fbm_texture3(p_hit, 1.5f) +
                             0.18f * smooth_noise3(p_hit.x() * 0.5f, p_hit.y() * 0.7f, 2.1f);
            albedo = ox * Eigen::Vector3f(0.50f, 0.55f, 0.61f);
            spec_strength = 0.95f;
            shininess = 42.0f;
          } else {
            const float mx = std::abs(std::fmod(std::abs(p_hit.x() + p_hit.y()), 0.95f) - 0.475f);
            const float mz = std::abs(std::fmod(std::abs(p_hit.z()), 1.15f) - 0.575f);
            if (mx > 0.42f || mz > 0.52f) {
              albedo = (0.80f + 0.30f * fbm_texture3(p_hit, 2.2f)) *
                       Eigen::Vector3f(0.32f, 0.35f, 0.38f);
              spec_strength = 0.45f;
            } else {
              const float faint = 0.82f + 0.28f * fbm_texture3(p_hit, 1.8f);
              albedo = faint * Eigen::Vector3f(0.18f, 0.26f, 0.32f);
              spec_strength = 1.45f;
              shininess = 56.0f;
            }
          }
          break;
        }
        case ArenaSurfaceClass::kTreeTrunkOrCanopy: {
          const float tex = fbm_texture3(p_hit, 2.1f);
          const double zg = CompoundUrbanParkSimulator::terrain_height_for_preset_enu(
              arena.preset, p_hit.x(), p_hit.y());
          if (p_hit.z() < static_cast<float>(zg + 3.7)) {
            albedo = (0.68f + 0.56f * tex) * Eigen::Vector3f(0.38f, 0.26f, 0.16f);
          } else {
            albedo = (0.66f + 0.58f * tex) * Eigen::Vector3f(0.17f, 0.38f, 0.15f);
          }
          break;
        }
        case ArenaSurfaceClass::kThinUtilityPole: {
          const float tex = fbm_texture3(p_hit, 2.4f);
          const float weather = smooth_noise3(p_hit.x() * 1.1f, p_hit.y() * 1.1f, p_hit.z() * 0.9f);
          albedo = (0.72f + 0.44f * tex + 0.22f * weather) * Eigen::Vector3f(0.55f, 0.53f, 0.46f);
          spec_strength = 0.30f;
          break;
        }
      }

      const float ndotl = std::max(0.0f, hit.normal.dot(sun_dir));
      float cloud_trans = 1.0f;
      if (opts.enable_dynamic_cloud_shadows) {
        const float phase =
            0.14f * (p_hit.x() - 0.85f * t_f) + 0.11f * (p_hit.y() - 0.45f * t_f);
        const float wave = 0.5f + 0.5f * std::sin(phase) * std::cos(0.43f * phase + 0.7f);
        cloud_trans = 0.44f + 0.56f * wave;
      }

      const float hemi = 0.32f + 0.16f * (0.5f + 0.5f * hit.normal.z());
      const float diffuse_light = hemi + 0.82f * cloud_trans * ndotl;
      Eigen::Vector3f color = diffuse_light * albedo;

      if (opts.enable_specular_glare && spec_strength > 0.12f) {
        const Eigen::Vector3f view_dir = -dir_w;
        const Eigen::Vector3f half_v = (sun_dir + view_dir).normalized();
        const float ndoth = std::max(0.0f, hit.normal.dot(half_v));
        const float sun_glare = spec_strength * std::pow(ndoth, shininess);
        const float fresnel =
            0.25f * spec_strength *
            std::pow(1.0f - std::clamp(hit.normal.dot(view_dir), 0.0f, 1.0f), 3.0f);
        color += Eigen::Vector3f::Constant(sun_glare) +
                 fresnel * Eigen::Vector3f(0.68f, 0.80f, 0.96f);
      }

      (*out_rgb)[3u * idx + 0u] =
          static_cast<std::uint8_t>(std::clamp(color.x() * 255.0f, 0.0f, 255.0f));
      (*out_rgb)[3u * idx + 1u] =
          static_cast<std::uint8_t>(std::clamp(color.y() * 255.0f, 0.0f, 255.0f));
      (*out_rgb)[3u * idx + 2u] =
          static_cast<std::uint8_t>(std::clamp(color.z() * 255.0f, 0.0f, 255.0f));
    }
    }
  };

  const int n_threads = static_cast<int>(
      std::min<unsigned>(16u, std::max<unsigned>(1u, std::thread::hardware_concurrency())));
  if (n_threads <= 1 || h < 64) {
    shade_rows(0, h);
  } else {
    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(n_threads - 1));
    const int chunk = (h + n_threads - 1) / n_threads;
    for (int ti = 1; ti < n_threads; ++ti) {
      const int y0 = ti * chunk;
      const int y1 = std::min(h, y0 + chunk);
      if (y0 < y1) workers.emplace_back(shade_rows, y0, y1);
    }
    shade_rows(0, std::min(h, chunk));
    for (auto& th : workers) th.join();
  }
}

}  // namespace

struct SimulatedArenaRaySensor::Impl {
  const CompoundArenaGroundTruth& arena;
  SyntheticCaptureOptions opts;
  KannalaBrandtIntrinsics full_intr{};
  KannalaBrandtIntrinsics nav_intr{};
  std::vector<float> full_lut;
  std::vector<float> nav_lut;
  MeshRaycasterBvh bvh;

  Impl(const CompoundArenaGroundTruth& ar, const SyntheticCaptureOptions& o)
      : arena(ar), opts(o), full_intr(ar.intrinsics), nav_intr(ar.intrinsics) {
    nav_intr.width = std::max(160u, full_intr.width / 2u);
    nav_intr.height = std::max(90u, full_intr.height / 2u);
    const double sx = static_cast<double>(nav_intr.width) / static_cast<double>(full_intr.width);
    const double sy = static_cast<double>(nav_intr.height) / static_cast<double>(full_intr.height);
    nav_intr.fx *= sx;
    nav_intr.fy *= sy;
    nav_intr.cx *= sx;
    nav_intr.cy *= sy;

    full_lut = generate_ray_lut_rgba32f(full_intr);
    nav_lut = generate_ray_lut_rgba32f(nav_intr);
    bvh.build(arena.gt_mesh_enu, arena.triangle_classes);
  }
};

SimulatedArenaRaySensor::SimulatedArenaRaySensor(
    const CompoundArenaGroundTruth& arena,
    const SyntheticCaptureOptions& opts)
    : impl_(std::make_unique<Impl>(arena, opts)) {}

SimulatedArenaRaySensor::~SimulatedArenaRaySensor() = default;

const KannalaBrandtIntrinsics& SimulatedArenaRaySensor::full_intrinsics() const noexcept {
  return impl_->full_intr;
}

const KannalaBrandtIntrinsics& SimulatedArenaRaySensor::half_nav_intrinsics() const noexcept {
  return impl_->nav_intr;
}

CapturedMappingKeyframe SimulatedArenaRaySensor::render_fisheye_frame(
    std::uint64_t frame_id,
    double t_s,
    const Sophus::SE3d& T_world_cam_true,
    const Sophus::SE3d& T_world_cam_noisy_prior,
    bool half_res_nav) const {
  const auto& intr = half_res_nav ? impl_->nav_intr : impl_->full_intr;
  const auto& lut = half_res_nav ? impl_->nav_lut : impl_->full_lut;
  CapturedMappingKeyframe kf{};
  kf.frame_id = frame_id;
  kf.t_exp_mid_us = static_cast<std::uint64_t>(std::llround(t_s * 1.0e6));
  kf.width = intr.width;
  kf.height = intr.height;
  kf.T_world_cam_prior = T_world_cam_noisy_prior;
  kf.pos_std_m = static_cast<float>(std::max(0.005, impl_->opts.rtk_pos_noise_std_m));
  kf.att_std_rad = static_cast<float>(std::max(0.0005, impl_->opts.imu_att_noise_std_deg * kDegToRad));
  shade_raycast_frame(
      impl_->bvh,
      impl_->arena,
      lut,
      static_cast<int>(intr.width),
      static_cast<int>(intr.height),
      t_s,
      T_world_cam_true,
      impl_->opts,
      &kf.rgb_u8);
  return kf;
}

double SimulatedArenaRaySensor::min_true_clearance_to_all_surfaces_m(
    const Eigen::Vector3d& p_enu_m,
    double search_radius_m) const noexcept {
  return impl_->bvh.min_distance_m(
      p_enu_m.cast<float>(), static_cast<float>(search_radius_m), false);
}

double SimulatedArenaRaySensor::min_true_clearance_to_obstacles_only_m(
    const Eigen::Vector3d& p_enu_m,
    double search_radius_m) const noexcept {
  return impl_->bvh.min_distance_m(
      p_enu_m.cast<float>(), static_cast<float>(search_radius_m), true);
}

double CompoundUrbanParkSimulator::terrain_height_enu(double x_enu_m, double y_enu_m) noexcept {
  const double r = std::hypot(x_enu_m, y_enu_m);
  const double t = std::clamp((r - 3.0) / 4.0, 0.0, 1.0);
  const double blend = t * t * (3.0 - 2.0 * t);

  double slab_atten = 1.0;
  if (x_enu_m >= 16.5 && x_enu_m <= 31.5 && y_enu_m >= -11.5 && y_enu_m <= 10.0) {
    slab_atten = 0.28;
  }

  const double undulation =
      0.34 * std::sin(0.11 * x_enu_m) * std::cos(0.13 * y_enu_m) +
      0.42 * std::exp(-((y_enu_m - 9.5) * (y_enu_m - 9.5)) / 30.0) *
          (0.5 + 0.5 * std::sin(0.09 * x_enu_m)) +
      0.38 * std::exp(-((y_enu_m + 10.5) * (y_enu_m + 10.5)) / 30.0) *
          (0.5 + 0.5 * std::cos(0.08 * x_enu_m));
  return blend * slab_atten * undulation;
}

double CompoundUrbanParkSimulator::terrain_height_for_preset_enu(
    ChallengeArenaPreset preset,
    double x_enu_m,
    double y_enu_m) noexcept {
  const double base_z = terrain_height_enu(x_enu_m, y_enu_m);
  if (preset != ChallengeArenaPreset::kSteepHillsideAndShadowedThinBranches) {
    return base_z;
  }
  // Steep +6.2 m (~14 deg) terraced hillside & ravine ridge rising East-Northeast of the flat pad
  const double r = std::hypot(x_enu_m, y_enu_m);
  const double pad_mask = std::clamp((r - 4.2) / 3.8, 0.0, 1.0);
  const double smooth_pad = pad_mask * pad_mask * (3.0 - 2.0 * pad_mask);
  const double slope_coord = 0.78 * (x_enu_m - 6.0) + 0.62 * (y_enu_m + 2.0);
  const double hill_ramp = 6.20 * std::clamp(slope_coord / 27.0, 0.0, 1.0);
  const double ravine_dip =
      -0.85 * std::exp(-((y_enu_m + 6.5) * (y_enu_m + 6.5)) / 14.0) *
      std::clamp((x_enu_m - 10.0) / 10.0, 0.0, 1.0);
  return smooth_pad * (hill_ramp + ravine_dip + 0.55 * base_z);
}

CompoundArenaGroundTruth CompoundUrbanParkSimulator::build_ground_truth(bool mode_1080p) {
  return build_challenge_ground_truth(ChallengeArenaPreset::kStandardCompoundUrbanPark, mode_1080p);
}

CompoundArenaGroundTruth CompoundUrbanParkSimulator::build_challenge_ground_truth(
    ChallengeArenaPreset preset,
    bool mode_1080p) {
  CompoundArenaGroundTruth out{};
  out.preset = preset;

  out.intrinsics.intrinsics_id = 0;
  out.intrinsics.width = mode_1080p ? 1920u : 1280u;
  out.intrinsics.height = mode_1080p ? 1080u : 720u;
  out.intrinsics.fx = mode_1080p ? 916.725 : 611.15;
  out.intrinsics.fy = out.intrinsics.fx;
  out.intrinsics.cx = 0.5 * out.intrinsics.width;
  out.intrinsics.cy = 0.5 * out.intrinsics.height;
  out.intrinsics.k = {-0.018, 0.003, -0.0004, 0.0};
  out.intrinsics.max_fov_deg = 140.0;

  Wgs84Datum datum{};
  datum.lat_deg = 30.267153;
  datum.lon_deg = -97.743061;
  datum.alt_ellipsoid_m = 165.0;

  if (preset == ChallengeArenaPreset::kCeilingBlockedCulDeSacTrap) {
    // Narrow corridor geofence capped at max_alt = 15.0 m with a U-shaped 19.5 m canopy/wall dead end!
    const std::vector<Eigen::Vector2d> cul_enu = {
        {-5.5, -5.8},
        {24.5, -5.8},
        {24.5, +5.8},
        {-5.5, +5.8},
    };
    ArenaGeofence tmp_gf;
    tmp_gf.set_from_enu_polygon(cul_enu, 0.0, 15.0, 1.6, datum);
    out.frontend_geojson = tmp_gf.export_frontend_geojson();
    out.geofence.load_from_geojson_or_enu_string(out.frontend_geojson);

    const Eigen::Vector2d bmin = out.geofence.aabb_min_xy();
    const Eigen::Vector2d bmax = out.geofence.aabb_max_xy();
    constexpr double kStep = 0.60;
    const int nx = static_cast<int>(std::ceil((bmax.x() - bmin.x()) / kStep)) + 1;
    const int ny = static_cast<int>(std::ceil((bmax.y() - bmin.y()) / kStep)) + 1;
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const double x = bmin.x() + ix * kStep;
        const double y = bmin.y() + iy * kStep;
        out.gt_mesh_enu.vertices_enu_m.emplace_back(
            static_cast<float>(x), static_cast<float>(y), 0.0f);
      }
    }
    for (int iy = 0; iy + 1 < ny; ++iy) {
      for (int ix = 0; ix + 1 < nx; ++ix) {
        const double cx = bmin.x() + (ix + 0.5) * kStep;
        const double cy = bmin.y() + (iy + 0.5) * kStep;
        if (std::hypot(cx, cy) < 1.0) continue;
        const auto v00 = static_cast<std::uint32_t>(iy * nx + ix);
        const auto v10 = static_cast<std::uint32_t>(iy * nx + ix + 1);
        const auto v01 = static_cast<std::uint32_t>((iy + 1) * nx + ix);
        const auto v11 = static_cast<std::uint32_t>((iy + 1) * nx + ix + 1);
        out.gt_mesh_enu.indices.insert(out.gt_mesh_enu.indices.end(), {v00, v10, v11, v00, v11, v01});
        out.triangle_classes.push_back(ArenaSurfaceClass::kTerrain);
        out.triangle_classes.push_back(ArenaSurfaceClass::kTerrain);
      }
    }

    // Overhead canopy shelf over x in [9.5, 22.0] at z = 13.8..19.5 m + U-shaped cul-de-sac walls
    // blocking forward (x = 17.5 m) and lateral (y = +-3.8 m) escape below z = 15.0 m!
    append_subdivided_box(
        out.gt_mesh_enu,
        out.triangle_classes,
        Eigen::Vector3f(17.2f, -5.8f, -0.1f),
        Eigen::Vector3f(22.5f, +5.8f, 19.5f),
        ArenaSurfaceClass::kBuildingConcrete,
        ArenaSurfaceClass::kTreeTrunkOrCanopy,
        false,
        ArenaSurfaceClass::kBuildingConcrete);
    append_subdivided_box(
        out.gt_mesh_enu,
        out.triangle_classes,
        Eigen::Vector3f(9.5f, -5.8f, -0.1f),
        Eigen::Vector3f(17.2f, -2.5f, 19.5f),
        ArenaSurfaceClass::kTreeTrunkOrCanopy,
        ArenaSurfaceClass::kTreeTrunkOrCanopy,
        false,
        ArenaSurfaceClass::kTreeTrunkOrCanopy);
    append_subdivided_box(
        out.gt_mesh_enu,
        out.triangle_classes,
        Eigen::Vector3f(9.5f, +2.5f, -0.1f),
        Eigen::Vector3f(17.2f, +5.8f, 19.5f),
        ArenaSurfaceClass::kTreeTrunkOrCanopy,
        ArenaSurfaceClass::kTreeTrunkOrCanopy,
        false,
        ArenaSurfaceClass::kTreeTrunkOrCanopy);
    append_subdivided_box(
        out.gt_mesh_enu,
        out.triangle_classes,
        Eigen::Vector3f(9.5f, -2.5f, 12.6f),
        Eigen::Vector3f(17.2f, +2.5f, 19.5f),
        ArenaSurfaceClass::kBuildingOverhang,
        ArenaSurfaceClass::kTreeTrunkOrCanopy,
        true,
        ArenaSurfaceClass::kBuildingOverhang);
    return out;
  }

  const std::vector<Eigen::Vector2d> poly_enu = {
      {-9.0, -7.5},
      {12.0, -7.5},
      {14.5, -15.5},
      {46.0, -15.5},
      {46.0, +15.5},
      {-9.0, +15.5},
  };
  const double max_alt =
      (preset == ChallengeArenaPreset::kStandardCompoundUrbanPark) ? 22.0 : 25.5;
  ArenaGeofence tmp_gf;
  tmp_gf.set_from_enu_polygon(poly_enu, 0.0, max_alt, 2.4, datum);

  out.virtual_gates = {
      {0, "race_gate", Eigen::Vector3d(11.5, -0.2, 2.25), 0.0, 1.65},
      {1, "race_gate", Eigen::Vector3d(20.8, -1.75, 1.95), 0.0, 1.50},
      {2, "race_gate", Eigen::Vector3d(26.5, +0.90, 2.55), 15.0, 1.65},
      {3, "race_gate", Eigen::Vector3d(34.5, -2.40, 2.40), -25.0, 1.65},
      {4, "race_gate", Eigen::Vector3d(21.0, +6.20, 2.65), 90.0, 1.65},
  };
  out.frontend_geojson = tmp_gf.export_frontend_geojson(out.virtual_gates);
  out.geofence.load_from_geojson_or_enu_string(out.frontend_geojson);

  // Ground Terrain Mesh
  const Eigen::Vector2d bmin = out.geofence.aabb_min_xy();
  const Eigen::Vector2d bmax = out.geofence.aabb_max_xy();
  constexpr double kStep = 0.60;
  const int nx = static_cast<int>(std::ceil((bmax.x() - bmin.x()) / kStep)) + 1;
  const int ny = static_cast<int>(std::ceil((bmax.y() - bmin.y()) / kStep)) + 1;

  for (int iy = 0; iy < ny; ++iy) {
    for (int ix = 0; ix < nx; ++ix) {
      const double x = bmin.x() + ix * kStep;
      const double y = bmin.y() + iy * kStep;
      const double z = terrain_height_for_preset_enu(preset, x, y);
      out.gt_mesh_enu.vertices_enu_m.emplace_back(
          static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
    }
  }
  for (int iy = 0; iy + 1 < ny; ++iy) {
    for (int ix = 0; ix + 1 < nx; ++ix) {
      const double cx = bmin.x() + (ix + 0.5) * kStep;
      const double cy = bmin.y() + (iy + 0.5) * kStep;
      if (!out.geofence.contains_xy(cx, cy)) continue;
      if (std::hypot(cx, cy) < 1.0) continue;
      const auto v00 = static_cast<std::uint32_t>(iy * nx + ix);
      const auto v10 = static_cast<std::uint32_t>(iy * nx + ix + 1);
      const auto v01 = static_cast<std::uint32_t>((iy + 1) * nx + ix);
      const auto v11 = static_cast<std::uint32_t>((iy + 1) * nx + ix + 1);
      out.gt_mesh_enu.indices.insert(out.gt_mesh_enu.indices.end(), {v00, v10, v11, v00, v11, v01});
      out.triangle_classes.push_back(ArenaSurfaceClass::kTerrain);
      out.triangle_classes.push_back(ArenaSurfaceClass::kTerrain);
    }
  }

  auto gnd_at = [&](double x, double y) -> double {
    return terrain_height_for_preset_enu(preset, x, y);
  };

  // Buildings & Overhangs (anchored cleanly to local terrain elevation)
  const float h_off = static_cast<float>(gnd_at(24.0, -6.5) - terrain_height_enu(24.0, -6.5));
  const float z_hangar_base = static_cast<float>(gnd_at(24.0, -6.5) - 0.18);
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(18.5f, -9.8f, z_hangar_base),
      Eigen::Vector3f(25.8f, -3.2f, 5.40f + h_off),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kSpecularGlassOrMetal,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.85f,
      static_cast<std::uint8_t>(kFacesNoBottom & ~(kFaceEast | kFaceNorth)));
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(18.5f, -3.4f, z_hangar_base),
      Eigen::Vector3f(25.8f, -3.2f, 3.20f + h_off),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kBuildingConcrete,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.85f,
      kFaceNorth);
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(23.1f, -3.4f, 3.20f + h_off),
      Eigen::Vector3f(25.8f, -3.2f, 3.65f + h_off),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kBuildingConcrete,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.55f,
      kFaceNorth);
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(18.5f, -3.4f, 3.65f + h_off),
      Eigen::Vector3f(25.8f, -3.2f, 5.40f + h_off),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kBuildingConcrete,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.85f,
      kFaceNorth);
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(25.8f, -9.8f, z_hangar_base),
      Eigen::Vector3f(29.5f, -3.2f, 5.40f + h_off),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kSpecularGlassOrMetal,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.85f,
      static_cast<std::uint8_t>(kFacesNoBottom & ~(kFaceWest | kFaceNorth)));
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(25.8f, -3.2f, z_hangar_base),
      Eigen::Vector3f(29.5f, -1.35f, 5.40f + h_off),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kSpecularGlassOrMetal,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.85f,
      static_cast<std::uint8_t>(kFacesNoBottom & ~kFaceSouth));
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(18.5f, -3.2f, 3.20f + h_off),
      Eigen::Vector3f(23.1f, -0.85f, 3.65f + h_off),
      ArenaSurfaceClass::kBuildingOverhang,
      ArenaSurfaceClass::kSpecularGlassOrMetal,
      true,
      ArenaSurfaceClass::kBuildingOverhang,
      0.55f,
      static_cast<std::uint8_t>(kFacesAll & ~kFaceSouth));

  const float t_off = static_cast<float>(gnd_at(26.0, 6.0) - terrain_height_enu(26.0, 6.0));
  const float z_tower_base = static_cast<float>(gnd_at(26.0, 6.0) - 0.18);
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(23.5f, 3.8f, z_tower_base),
      Eigen::Vector3f(28.5f, 8.4f, 6.45f + t_off),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kSpecularGlassOrMetal,
      false,
      ArenaSurfaceClass::kBuildingConcrete);

  const float b_off = static_cast<float>(gnd_at(14.5, 2.5) - terrain_height_enu(14.5, 2.5));
  const float z_bar_base = static_cast<float>(gnd_at(14.5, 2.5) - 0.14);
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(12.6f, 2.25f, z_bar_base),
      Eigen::Vector3f(16.6f, 2.85f, 1.25f + b_off),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kBuildingConcrete,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.50f);

  for (const auto& [px, py] : std::array<std::pair<double, double>, 2>{{{15.2, -2.5}, {33.4, 2.1}}}) {
    const double zb = gnd_at(px, py) - 0.10;
    append_cylinder_z(
        out.gt_mesh_enu,
        out.triangle_classes,
        px,
        py,
        zb,
        zb + 5.10,
        0.19,
        0.17,
        20,
        8,
        true,
        ArenaSurfaceClass::kThinUtilityPole);
  }

  struct TreeDef {
    double x;
    double y;
    double r_trunk;
    double h_trunk;
    double r_can;
    double h_can;
  };
  static constexpr std::array<TreeDef, 8> kTrees{{
      {9.2, -0.85, 0.37, 3.8, 1.32, 2.5},
      {16.2, +1.12, 0.38, 4.1, 1.38, 2.6},
      {31.8, -0.78, 0.38, 4.2, 1.40, 2.6},
      {7.8, +5.40, 0.39, 4.5, 1.50, 2.8},
      {17.0, +7.80, 0.40, 4.6, 1.52, 2.9},
      {36.5, +6.40, 0.41, 4.8, 1.55, 2.9},
      {37.8, -6.80, 0.40, 4.6, 1.50, 2.8},
      {41.2, +0.40, 0.38, 4.3, 1.42, 2.7},
  }};
  for (const auto& tr : kTrees) {
    append_tree_with_canopy(
        out.gt_mesh_enu,
        out.triangle_classes,
        tr.x,
        tr.y,
        gnd_at(tr.x, tr.y),
        tr.r_trunk,
        tr.h_trunk,
        tr.r_can,
        tr.h_can);
  }

  // Inject Challenging Unmapped Obstacles per Preset
  if (preset == ChallengeArenaPreset::kStaleSatelliteTallOaksAndPerimeterTrees) {
    // 1. Two 16.5 m tall mature oaks directly across the 9.45 m & 11.15 m interior cross-grids!
    append_tree_with_canopy(
        out.gt_mesh_enu, out.triangle_classes, 19.0, +4.6, gnd_at(19.0, +4.6), 0.56, 8.3, 2.45, 8.4);
    append_tree_with_canopy(
        out.gt_mesh_enu, out.triangle_classes, 34.5, -9.2, gnd_at(34.5, -9.2), 0.54, 8.0, 2.35, 8.2);
    // 2. Three stale-satellite perimeter trees directly blocking the 2.4 m inset perimeter orbits
    //    (including right beside the non-convex SW spectator notch!)
    append_tree_with_canopy(
        out.gt_mesh_enu, out.triangle_classes, 13.5, +13.1, gnd_at(13.5, +13.1), 0.44, 3.6, 1.65, 3.2);
    append_tree_with_canopy(
        out.gt_mesh_enu, out.triangle_classes, 43.5, +5.2, gnd_at(43.5, +5.2), 0.42, 3.5, 1.60, 3.0);
    append_tree_with_canopy(
        out.gt_mesh_enu, out.triangle_classes, 15.2, -12.6, gnd_at(15.2, -12.6), 0.43, 3.5, 1.55, 3.1);
  } else if (preset == ChallengeArenaPreset::kSteepHillsideAndShadowedThinBranches) {
    // Overhanging canopy umbrella at z = 7.4..10.5 m around (-1.5, +11.8) shading the North-West
    // low perimeter corridor, hiding a thin r = 0.09 m guy-pole / dead snag directly on the
    // z_agl = 1.85 m low perimeter track at (+2.5, +13.1) from top-down Phase 1 rays!
    const double zg_umb = gnd_at(2.5, 11.6);
    append_tree_with_canopy(
        out.gt_mesh_enu, out.triangle_classes, 2.5, 10.6, zg_umb, 0.45, 7.6, 3.45, 3.1);
    const double zg_pole = gnd_at(2.5, 13.1);
    append_cylinder_z(
        out.gt_mesh_enu,
        out.triangle_classes,
        2.5,
        13.1,
        zg_pole - 0.10,
        zg_pole + 4.20,
        0.095,
        0.085,
        18,
        8,
        true,
        ArenaSurfaceClass::kThinUtilityPole);
  }

  if (preset == ChallengeArenaPreset::kStandardCompoundUrbanPark) {
    for (std::size_t t = 0; t < out.triangle_classes.size(); ++t) {
      const Eigen::Vector3f& a = out.gt_mesh_enu.vertices_enu_m[out.gt_mesh_enu.indices[3u * t + 0u]];
      const Eigen::Vector3f& b = out.gt_mesh_enu.vertices_enu_m[out.gt_mesh_enu.indices[3u * t + 1u]];
      const Eigen::Vector3f& c = out.gt_mesh_enu.vertices_enu_m[out.gt_mesh_enu.indices[3u * t + 2u]];
      const Eigen::Vector3f cen = (a + b + c) * (1.0f / 3.0f);
      const Eigen::Vector3f n = (b - a).cross(c - a).normalized();
      if (is_building_glass_window_bay(cen, n)) {
        out.triangle_classes[t] = ArenaSurfaceClass::kSpecularGlassOrMetal;
      }
    }
  }

  return out;
}

std::vector<CapturedMappingKeyframe> CompoundUrbanParkSimulator::capture_mapping_keyframes(
    const CompoundArenaGroundTruth& arena,
    const PlannedMappingMission& mission,
    const SyntheticCaptureOptions& opts) {
  std::vector<CapturedMappingKeyframe> out;
  if (mission.keyframe_sample_indices.empty()) return out;

  SimulatedArenaRaySensor sensor(arena, opts);

  const std::size_t n_kf = mission.keyframe_sample_indices.size();
  out.resize(n_kf);

  std::mt19937_64 rng(opts.rng_seed);
  std::normal_distribution<double> n_pos(0.0, opts.rtk_pos_noise_std_m);
  std::normal_distribution<double> n_att(0.0, opts.imu_att_noise_std_deg * kDegToRad);

  std::vector<Sophus::SE3d> noisy_priors(n_kf);
  for (std::size_t k = 0; k < n_kf; ++k) {
    const auto& samp = mission.samples[mission.keyframe_sample_indices[k]];
    if (opts.inject_no_cheat_rtk_imu_noise) {
      const Eigen::Vector3d dp(n_pos(rng), n_pos(rng), 0.85 * n_pos(rng));
      const Eigen::Vector3d dw(n_att(rng), n_att(rng), n_att(rng));
      noisy_priors[k] = Sophus::SE3d(
          samp.T_world_cam.so3() * Sophus::SO3d::exp(dw),
          samp.T_world_cam.translation() + dp);
    } else {
      noisy_priors[k] = samp.T_world_cam;
    }
  }

  const int n_threads = (opts.num_threads > 0)
                            ? opts.num_threads
                            : std::max(1, static_cast<int>(std::thread::hardware_concurrency()));

  auto render_worker = [&](std::size_t tid) {
    for (std::size_t k = tid; k < n_kf; k += static_cast<std::size_t>(n_threads)) {
      const auto& samp = mission.samples[mission.keyframe_sample_indices[k]];
      out[k] = sensor.render_fisheye_frame(
          k, samp.t_s, samp.T_world_cam, noisy_priors[k], false);
    }
  };

  std::vector<std::thread> pool;
  for (int t = 0; t < n_threads; ++t) pool.emplace_back(render_worker, static_cast<std::size_t>(t));
  for (auto& th : pool) th.join();
  return out;
}

}  // namespace ar_fpv::mapping
