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

  // Outward CCW faces:
  // South (-Y): normal (0, -1, 0)
  if (face_mask & kFaceSouth) {
    emit_quad_grid(bmin, Eigen::Vector3f(dx, 0, 0), Eigen::Vector3f(0, 0, dz), wall_class);
  }
  // North (+Y): normal (0, +1, 0)
  if (face_mask & kFaceNorth) {
    emit_quad_grid(
        Eigen::Vector3f(bmax.x(), bmax.y(), bmin.z()),
        Eigen::Vector3f(-dx, 0, 0),
        Eigen::Vector3f(0, 0, dz),
        wall_class);
  }
  // West (-X): normal (-1, 0, 0)
  if (face_mask & kFaceWest) {
    emit_quad_grid(
        Eigen::Vector3f(bmin.x(), bmax.y(), bmin.z()),
        Eigen::Vector3f(0, -dy, 0),
        Eigen::Vector3f(0, 0, dz),
        wall_class);
  }
  // East (+X): normal (+1, 0, 0)
  if (face_mask & kFaceEast) {
    emit_quad_grid(
        Eigen::Vector3f(bmax.x(), bmin.y(), bmin.z()),
        Eigen::Vector3f(0, dy, 0),
        Eigen::Vector3f(0, 0, dz),
        wall_class);
  }
  // Roof (+Z): normal (0, 0, +1)
  if (face_mask & kFaceTop) {
    emit_quad_grid(
        Eigen::Vector3f(bmin.x(), bmin.y(), bmax.z()),
        Eigen::Vector3f(dx, 0, 0),
        Eigen::Vector3f(0, dy, 0),
        roof_class);
  }
  if (include_bottom && (face_mask & kFaceBottom)) {
    // Underside (-Z): normal (0, 0, -1) — crucial for cantilevered overhangs!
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
    ArenaSurfaceClass cls) {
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
}

// Fast Flat Bounding-Volume Hierarchy (BVH) over static triangles for C++20 multi-view raycasting
struct RayBvhNode {
  Eigen::Vector3f bmin = Eigen::Vector3f::Zero();
  Eigen::Vector3f bmax = Eigen::Vector3f::Zero();
  int left = -1;
  int right = -1;
  int start = 0;
  int count = 0;
};

class MeshRaycasterBvh {
 public:
  struct Hit {
    float t = std::numeric_limits<float>::infinity();
    std::uint32_t tri_idx = 0;
    Eigen::Vector3f normal = Eigen::Vector3f::UnitZ();
  };

  void build(const StaticTerrainMesh& mesh) {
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
          // Moller-Trumbore intersection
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

 private:
  struct FastTri {
    Eigen::Vector3f a;
    Eigen::Vector3f e1;
    Eigen::Vector3f e2;
    Eigen::Vector3f normal;
    Eigen::Vector3f bmin;
    Eigen::Vector3f bmax;
    Eigen::Vector3f centroid;
  };

  int build_rec(int start, int end) {
    const int idx = static_cast<int>(nodes_.size());
    nodes_.emplace_back();

    Eigen::Vector3f bmin = Eigen::Vector3f::Constant(1e9f);
    Eigen::Vector3f bmax = Eigen::Vector3f::Constant(-1e9f);
    Eigen::Vector3f cmin = Eigen::Vector3f::Constant(1e9f);
    Eigen::Vector3f cmax = Eigen::Vector3f::Constant(-1e9f);
    for (int i = start; i < end; ++i) {
      const auto& t = tris_[order_[static_cast<std::size_t>(i)]];
      bmin = bmin.cwiseMin(t.bmin);
      bmax = bmax.cwiseMax(t.bmax);
      cmin = cmin.cwiseMin(t.centroid);
      cmax = cmax.cwiseMax(t.centroid);
    }
    nodes_[static_cast<std::size_t>(idx)].bmin = bmin;
    nodes_[static_cast<std::size_t>(idx)].bmax = bmax;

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

// Deterministic multi-octave 3D spatial value noise for realistic diffuse micro-texture on
// concrete mortar, brick seams, bark ridges, and grass clumps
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
  // Multi-scale outdoor surface texture (1.5 m stains down to ~3.5 cm aggregate mortar grain so
  // both 3 m close-up perimeter passes and 15 m oblique cross-grids have realistic micro-detail)
  return 0.38f * smooth_noise3(p.x() * base_freq, p.y() * base_freq, p.z() * base_freq) +
         0.31f * smooth_noise3(
                     p.x() * base_freq * 2.6f, p.y() * base_freq * 2.6f, p.z() * base_freq * 2.6f) +
         0.20f * smooth_noise3(
                     p.x() * base_freq * 5.8f, p.y() * base_freq * 5.8f, p.z() * base_freq * 5.8f) +
         0.11f * smooth_noise3(
                     p.x() * base_freq * 13.5f, p.y() * base_freq * 13.5f, p.z() * base_freq * 13.5f);
}

// Checks whether a hit point on a building facade lies inside a reflective glass window bay
bool is_building_glass_window_bay(const Eigen::Vector3f& p, const Eigen::Vector3f& n) noexcept {
  if (std::abs(n.z()) > 0.25f) return false;
  // Hangar North facade (y ~= -3.20, x in [23.4, 25.1], z in [1.4, 3.8])
  if (std::abs(p.y() - (-3.20f)) < 0.08f && p.x() >= 23.3f && p.x() <= 25.2f &&
      p.z() >= 1.35f && p.z() <= 3.85f) {
    return true;
  }
  // Hangar West facade (x ~= 18.50, y in [-7.6, -5.2], z in [1.4, 3.8])
  if (std::abs(p.x() - 18.50f) < 0.08f && p.y() >= -7.6f && p.y() <= -5.2f &&
      p.z() >= 1.35f && p.z() <= 3.85f) {
    return true;
  }
  // North Tower South observation glazing (y ~= +3.80, x in [24.6, 27.4], z in [3.6, 5.6])
  if (std::abs(p.y() - 3.80f) < 0.08f && p.x() >= 24.6f && p.x() <= 27.4f &&
      p.z() >= 3.6f && p.z() <= 5.6f) {
    return true;
  }
  return false;
}

}  // namespace

double CompoundUrbanParkSimulator::terrain_height_enu(double x_enu_m, double y_enu_m) noexcept {
  const double r = std::hypot(x_enu_m, y_enu_m);
  const double t = std::clamp((r - 3.0) / 4.0, 0.0, 1.0);
  const double blend = t * t * (3.0 - 2.0 * t);

  // Flatten building foundation pads smoothly so hangar and tower sit on realistic graded slabs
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

CompoundArenaGroundTruth CompoundUrbanParkSimulator::build_ground_truth(bool mode_1080p) {
  CompoundArenaGroundTruth out{};

  // 1. Intrinsics matching Milestone 3-5 kb4 fisheye sensor
  out.intrinsics.intrinsics_id = 0;
  out.intrinsics.width = mode_1080p ? 1920u : 1280u;
  out.intrinsics.height = mode_1080p ? 1080u : 720u;
  out.intrinsics.fx = mode_1080p ? 916.725 : 611.15;
  out.intrinsics.fy = out.intrinsics.fx;
  out.intrinsics.cx = 0.5 * out.intrinsics.width;
  out.intrinsics.cy = 0.5 * out.intrinsics.height;
  out.intrinsics.k = {-0.018, 0.003, -0.0004, 0.0};
  out.intrinsics.max_fov_deg = 140.0;

  // 2. Non-Convex 6-Vertex Geofence (with South-West spectator safety notch!) round-tripped
  //    through RFC 7946 WGS-84 GeoJSON!
  Wgs84Datum datum{};
  datum.lat_deg = 30.267153;
  datum.lon_deg = -97.743061;
  datum.alt_ellipsoid_m = 165.0;

  const std::vector<Eigen::Vector2d> nonconvex_enu = {
      {-9.0, -7.5},
      {12.0, -7.5},
      {14.5, -15.5},  // Concave reflex step around SW spectator bleacher zone!
      {46.0, -15.5},
      {46.0, +15.5},
      {-9.0, +15.5},
  };
  ArenaGeofence tmp_gf;
  tmp_gf.set_from_enu_polygon(nonconvex_enu, 0.0, 22.0, 2.4, datum);

  out.virtual_gates = {
      {0, "race_gate", Eigen::Vector3d(11.5, -0.2, 2.25), 0.0, 1.65},
      {1, "race_gate", Eigen::Vector3d(20.8, -1.75, 1.95), 0.0, 1.50},  // Right under/beside portico!
      {2, "race_gate", Eigen::Vector3d(26.5, +0.90, 2.55), 15.0, 1.65}, // Between hangar & N tower!
      {3, "race_gate", Eigen::Vector3d(34.5, -2.40, 2.40), -25.0, 1.65},// Behind hangar glass/corner!
      {4, "race_gate", Eigen::Vector3d(21.0, +6.20, 2.65), 90.0, 1.65}, // Behind North tower & trees!
  };
  out.frontend_geojson = tmp_gf.export_frontend_geojson(out.virtual_gates);
  // Load back directly from the exported RFC 7946 WGS-84 GeoJSON string to verify round-trip!
  out.geofence.load_from_geojson_or_enu_string(out.frontend_geojson);

  // 3. Ground Terrain Mesh (0.60 m grid clipped to geofence + 1.0 m pad exclusion)
  const Eigen::Vector2d bmin = out.geofence.aabb_min_xy();
  const Eigen::Vector2d bmax = out.geofence.aabb_max_xy();
  constexpr double kStep = 0.60;
  const int nx = static_cast<int>(std::ceil((bmax.x() - bmin.x()) / kStep)) + 1;
  const int ny = static_cast<int>(std::ceil((bmax.y() - bmin.y()) / kStep)) + 1;

  for (int iy = 0; iy < ny; ++iy) {
    for (int ix = 0; ix < nx; ++ix) {
      const double x = bmin.x() + ix * kStep;
      const double y = bmin.y() + iy * kStep;
      const double z = terrain_height_enu(x, y);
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

  // 4. Buildings, Overhangs & Architectural Structures (100% manifold exterior faces, zero buried
  //    interior concrete partition walls inside L-wing or portico junctions!)
  const float z_hangar_base = static_cast<float>(terrain_height_enu(24.0, -6.5) - 0.12);
  // 4a. South-East Hangar West Lobe [18.5..25.8] x [-9.8..-3.2] (omits buried +X seam at x=25.8
  //     and splits North wall around solid portico slab [18.5..23.1] x [3.20..3.65] so zero buried
  //     interior concrete partition triangles exist inside the portico root!)
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(18.5f, -9.8f, z_hangar_base),
      Eigen::Vector3f(25.8f, -3.2f, 5.40f),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kSpecularGlassOrMetal,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.85f,
      static_cast<std::uint8_t>(kFacesNoBottom & ~(kFaceEast | kFaceNorth)));
  // Exterior North wall below portico (z_hangar_base .. 3.20)
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(18.5f, -3.4f, z_hangar_base),
      Eigen::Vector3f(25.8f, -3.2f, 3.20f),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kBuildingConcrete,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.85f,
      kFaceNorth);
  // Exterior North wall east of portico slab (x in [23.1..25.8], z in [3.20..3.65])
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(23.1f, -3.4f, 3.20f),
      Eigen::Vector3f(25.8f, -3.2f, 3.65f),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kBuildingConcrete,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.55f,
      kFaceNorth);
  // Exterior North wall above portico slab (z in [3.65..5.40])
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(18.5f, -3.4f, 3.65f),
      Eigen::Vector3f(25.8f, -3.2f, 5.40f),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kBuildingConcrete,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.85f,
      kFaceNorth);

  // 4b. Hangar East Lobe South Section [25.8..29.5] x [-9.8..-3.2] (omits buried -X at x=25.8 & buried +Y at y=-3.2)
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(25.8f, -9.8f, z_hangar_base),
      Eigen::Vector3f(29.5f, -3.2f, 5.40f),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kSpecularGlassOrMetal,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.85f,
      static_cast<std::uint8_t>(kFacesNoBottom & ~(kFaceWest | kFaceNorth)));

  // 4b2. Hangar East L-Wing North Projection [25.8..29.5] x [-3.2..-1.35] (omits buried -Y at y=-3.2)
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(25.8f, -3.2f, z_hangar_base),
      Eigen::Vector3f(29.5f, -1.35f, 5.40f),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kSpecularGlassOrMetal,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.85f,
      static_cast<std::uint8_t>(kFacesNoBottom & ~kFaceSouth));

  // 4c. Cantilevered Portico Overhang projecting North over y in [-3.2, -0.85], z in [3.20, 3.65]
  //     (Hollow open flight space underneath z < 3.20 m; omits buried -Y face against hangar wall!)
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(18.5f, -3.2f, 3.20f),
      Eigen::Vector3f(23.1f, -0.85f, 3.65f),
      ArenaSurfaceClass::kBuildingOverhang,
      ArenaSurfaceClass::kSpecularGlassOrMetal,
      true,
      ArenaSurfaceClass::kBuildingOverhang,
      0.55f,
      static_cast<std::uint8_t>(kFacesAll & ~kFaceSouth));

  // 4d. North Control Tower (2-tier concrete + specular roof)
  const float z_tower_base = static_cast<float>(terrain_height_enu(26.0, 6.0) - 0.12);
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(23.5f, 3.8f, z_tower_base),
      Eigen::Vector3f(28.5f, 8.4f, 6.45f),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kSpecularGlassOrMetal,
      false,
      ArenaSurfaceClass::kBuildingConcrete);

  // 4e. Courtyard Concrete Jersey Barrier
  const float z_bar_base = static_cast<float>(terrain_height_enu(14.5, 2.5) - 0.10);
  append_subdivided_box(
      out.gt_mesh_enu,
      out.triangle_classes,
      Eigen::Vector3f(12.6f, 2.25f, z_bar_base),
      Eigen::Vector3f(16.6f, 2.85f, 1.25f),
      ArenaSurfaceClass::kBuildingConcrete,
      ArenaSurfaceClass::kBuildingConcrete,
      false,
      ArenaSurfaceClass::kBuildingConcrete,
      0.50f);

  // 4f. Two Thin Utility Light Poles (r = 0.19 m, h = 5.1 m)
  for (const auto& [px, py] : std::array<std::pair<double, double>, 2>{{{15.2, -2.5}, {33.4, 2.1}}}) {
    const double zb = terrain_height_enu(px, py) - 0.08;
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

  // 5. Corridor & Courtyard Trees (8 multi-ring trunks + foliage crowns)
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
    const double zb = terrain_height_enu(tr.x, tr.y) - 0.10;
    const double zc0 = zb + tr.h_trunk - 0.25;
    // Trunk terminates cleanly at the foliage crown base zc0 (zero buried trunk inside opaque crown!)
    append_cylinder_z(
        out.gt_mesh_enu,
        out.triangle_classes,
        tr.x,
        tr.y,
        zb,
        zc0,
        tr.r_trunk,
        0.92 * tr.r_trunk,
        24,
        4,
        false,
        ArenaSurfaceClass::kTreeTrunkOrCanopy);
    // Tapered 3-stage closed exterior crown (annular underside skirt from trunk out to 0.72*r_can
    // + mid swell + top dome!)
    append_cylinder_z(
        out.gt_mesh_enu,
        out.triangle_classes,
        tr.x,
        tr.y,
        zc0,
        zc0 + 0.14 * tr.h_can,
        0.92 * tr.r_trunk,
        0.74 * tr.r_can,
        26,
        2,
        false,
        ArenaSurfaceClass::kTreeTrunkOrCanopy);
    append_cylinder_z(
        out.gt_mesh_enu,
        out.triangle_classes,
        tr.x,
        tr.y,
        zc0 + 0.14 * tr.h_can,
        zc0 + 0.58 * tr.h_can,
        0.74 * tr.r_can,
        tr.r_can,
        26,
        3,
        false,
        ArenaSurfaceClass::kTreeTrunkOrCanopy);
    append_cylinder_z(
        out.gt_mesh_enu,
        out.triangle_classes,
        tr.x,
        tr.y,
        zc0 + 0.58 * tr.h_can,
        zc0 + tr.h_can,
        tr.r_can,
        0.22 * tr.r_can,
        26,
        3,
        true,
        ArenaSurfaceClass::kTreeTrunkOrCanopy);
  }

  // Re-tag glass window triangles explicitly so per-class specular accuracy is tracked cleanly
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

  return out;
}

std::vector<CapturedMappingKeyframe> CompoundUrbanParkSimulator::capture_mapping_keyframes(
    const CompoundArenaGroundTruth& arena,
    const PlannedMappingMission& mission,
    const SyntheticCaptureOptions& opts) {
  std::vector<CapturedMappingKeyframe> out;
  if (mission.keyframe_sample_indices.empty()) return out;

  MeshRaycasterBvh bvh;
  bvh.build(arena.gt_mesh_enu);

  const int w = static_cast<int>(arena.intrinsics.width);
  const int h = static_cast<int>(arena.intrinsics.height);
  const auto ray_lut = generate_ray_lut_rgba32f(arena.intrinsics);

  const std::size_t n_kf = mission.keyframe_sample_indices.size();
  out.resize(n_kf);

  // Pre-draw deterministic per-keyframe no-cheat RTK + IMU pose noise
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

  const Eigen::Vector3f sun_dir = Eigen::Vector3f(0.46f, -0.35f, 0.815f).normalized();

  auto render_worker = [&](std::size_t tid) {
    for (std::size_t k = tid; k < n_kf; k += static_cast<std::size_t>(n_threads)) {
      const auto& samp = mission.samples[mission.keyframe_sample_indices[k]];
      CapturedMappingKeyframe kf{};
      kf.frame_id = k;
      kf.t_exp_mid_us = static_cast<std::uint64_t>(std::llround(samp.t_s * 1.0e6));
      kf.width = static_cast<std::uint32_t>(w);
      kf.height = static_cast<std::uint32_t>(h);
      kf.T_world_cam_prior = noisy_priors[k];
      kf.pos_std_m = static_cast<float>(std::max(0.005, opts.rtk_pos_noise_std_m));
      kf.att_std_rad = static_cast<float>(std::max(0.0005, opts.imu_att_noise_std_deg * kDegToRad));
      kf.rgb_u8.resize(static_cast<std::size_t>(w * h * 3), 0u);

      const Eigen::Vector3f cam_o = samp.T_world_cam.translation().cast<float>();
      const Eigen::Matrix3f R_wc = samp.T_world_cam.so3().matrix().cast<float>();
      const float t_f = static_cast<float>(samp.t_s);

      for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
          const std::size_t idx = static_cast<std::size_t>(y * w + x);
          const float rx = ray_lut[4u * idx + 0u];
          const float ry = ray_lut[4u * idx + 1u];
          const float rz = ray_lut[4u * idx + 2u];
          const float valid = ray_lut[4u * idx + 3u];
          if (valid < 0.5f) continue;

          const Eigen::Vector3f dir_w = (R_wc * Eigen::Vector3f(rx, ry, rz)).normalized();
          MeshRaycasterBvh::Hit hit{};
          if (!bvh.intersect(cam_o, dir_w, 75.0f, &hit)) {
            // Sky gradient
            const float sky_t = std::clamp(dir_w.z(), 0.0f, 1.0f);
            kf.rgb_u8[3u * idx + 0u] = static_cast<std::uint8_t>(155.0f - 45.0f * sky_t);
            kf.rgb_u8[3u * idx + 1u] = static_cast<std::uint8_t>(192.0f - 30.0f * sky_t);
            kf.rgb_u8[3u * idx + 2u] = static_cast<std::uint8_t>(238.0f - 12.0f * sky_t);
            continue;
          }

          const Eigen::Vector3f p_hit = cam_o + hit.t * dir_w;
          const ArenaSurfaceClass cls = arena.triangle_classes[hit.tri_idx];

          // Material base albedo + realistic high-frequency stationary world micro-texture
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
                // Weathered glossy metallic roof panels (aperiodic oxidation + high specular glare)
                const float ox = 0.76f + 0.38f * fbm_texture3(p_hit, 1.5f) +
                                 0.18f * smooth_noise3(p_hit.x() * 0.5f, p_hit.y() * 0.7f, 2.1f);
                albedo = ox * Eigen::Vector3f(0.50f, 0.55f, 0.61f);
                spec_strength = 0.95f;
                shininess = 42.0f;
              } else {
                // Reflective tinted glass window bay with aluminum frame + intense sun/sky glare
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
              if (p_hit.z() < static_cast<float>(terrain_height_enu(p_hit.x(), p_hit.y()) + 3.7)) {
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

          // Lambertian sun + hemisphere sky ambient + dynamic passing-cloud shadow modulation!
          const float ndotl = std::max(0.0f, hit.normal.dot(sun_dir));
          float cloud_trans = 1.0f;
          if (opts.enable_dynamic_cloud_shadows) {
            // Sweeping cloud shadow wave moving at (0.85, 0.45) m/s across the 6-min flight
            const float phase =
                0.14f * (p_hit.x() - 0.85f * t_f) + 0.11f * (p_hit.y() - 0.45f * t_f);
            const float wave = 0.5f + 0.5f * std::sin(phase) * std::cos(0.43f * phase + 0.7f);
            cloud_trans = 0.44f + 0.56f * wave;  // Up to 56% dynamic brightness drop!
          }

          const float hemi = 0.32f + 0.16f * (0.5f + 0.5f * hit.normal.z());
          const float diffuse_light = hemi + 0.82f * cloud_trans * ndotl;
          Eigen::Vector3f color = diffuse_light * albedo;

          // View-dependent Blinn-Phong sun + sky-dome reflection glare
          if (opts.enable_specular_glare && spec_strength > 0.12f) {
            const Eigen::Vector3f view_dir = -dir_w;
            const Eigen::Vector3f half_v = (sun_dir + view_dir).normalized();
            const float ndoth = std::max(0.0f, hit.normal.dot(half_v));
            const float sun_glare = spec_strength * std::pow(ndoth, shininess);
            // Fresnel grazing sky reflection on windows & metal
            const float fresnel =
                0.25f * spec_strength *
                std::pow(1.0f - std::clamp(hit.normal.dot(view_dir), 0.0f, 1.0f), 3.0f);
            color += Eigen::Vector3f::Constant(sun_glare) +
                     fresnel * Eigen::Vector3f(0.68f, 0.80f, 0.96f);
          }

          kf.rgb_u8[3u * idx + 0u] =
              static_cast<std::uint8_t>(std::clamp(color.x() * 255.0f, 0.0f, 255.0f));
          kf.rgb_u8[3u * idx + 1u] =
              static_cast<std::uint8_t>(std::clamp(color.y() * 255.0f, 0.0f, 255.0f));
          kf.rgb_u8[3u * idx + 2u] =
              static_cast<std::uint8_t>(std::clamp(color.z() * 255.0f, 0.0f, 255.0f));
        }
      }

      out[k] = std::move(kf);
    }
  };

  std::vector<std::thread> pool;
  for (int t = 0; t < n_threads; ++t) pool.emplace_back(render_worker, static_cast<std::size_t>(t));
  for (auto& th : pool) th.join();
  return out;
}

}  // namespace ar_fpv::mapping
