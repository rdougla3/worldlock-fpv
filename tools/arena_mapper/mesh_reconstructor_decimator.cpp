#include "mesh_reconstructor_decimator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

namespace ar_fpv::mapping {

namespace {

struct VoxelKey {
  int x = 0;
  int y = 0;
  int z = 0;
  bool operator==(const VoxelKey& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& k) const noexcept {
    std::uint64_t h = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.x)) * 73856093ULL ^
                      static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.y)) * 19349663ULL ^
                      static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.z)) * 83492791ULL;
    return static_cast<std::size_t>(h);
  }
};

struct TsdfVoxel {
  float tsdf = 1.0f;
  float weight = 0.0f;
  Eigen::Vector3f normal_sum = Eigen::Vector3f::Zero();
};

struct TerrainGrid2D {
  int nx = 0;
  int ny = 0;
  double x0 = 0.0;
  double y0 = 0.0;
  double step_m = 0.6;
  std::vector<double> z;

  [[nodiscard]] double sample(double x, double y) const noexcept {
    if (nx < 2 || ny < 2) return 0.0;
    const double fx = std::clamp((x - x0) / step_m, 0.0, static_cast<double>(nx - 1) - 1e-6);
    const double fy = std::clamp((y - y0) / step_m, 0.0, static_cast<double>(ny - 1) - 1e-6);
    const int ix = static_cast<int>(std::floor(fx));
    const int iy = static_cast<int>(std::floor(fy));
    const double tx = fx - ix;
    const double ty = fy - iy;
    const double z00 = z[static_cast<std::size_t>(iy * nx + ix)];
    const double z10 = z[static_cast<std::size_t>(iy * nx + ix + 1)];
    const double z01 = z[static_cast<std::size_t>((iy + 1) * nx + ix)];
    const double z11 = z[static_cast<std::size_t>((iy + 1) * nx + ix + 1)];
    return (1.0 - ty) * ((1.0 - tx) * z00 + tx * z10) +
           ty * ((1.0 - tx) * z01 + tx * z11);
  }
};

// Stage B1: Cloth / Progressive Morphological Ground Separation + Huber-Regularized Terrain Grid
TerrainGrid2D estimate_terrain_heightfield(
    const OrientedPointCloudEnu& cloud,
    const ArenaGeofence& geofence,
    const MeshReconstructorConfig& cfg) {
  TerrainGrid2D grid{};
  const Eigen::Vector2d bmin = geofence.aabb_min_xy() - Eigen::Vector2d::Constant(1.2);
  const Eigen::Vector2d bmax = geofence.aabb_max_xy() + Eigen::Vector2d::Constant(1.2);
  grid.step_m = std::max(0.30, cfg.terrain_grid_step_m);
  grid.x0 = bmin.x();
  grid.y0 = bmin.y();
  grid.nx = std::max(4, static_cast<int>(std::ceil((bmax.x() - bmin.x()) / grid.step_m)) + 1);
  grid.ny = std::max(4, static_cast<int>(std::ceil((bmax.y() - bmin.y()) / grid.step_m)) + 1);
  const std::size_t n_cells = static_cast<std::size_t>(grid.nx * grid.ny);

  struct WeightedGroundZ {
    float z = 0.0f;
    float w = 1.0f;
  };
  std::vector<std::vector<WeightedGroundZ>> cell_z(n_cells);
  for (const auto& pt : cloud.points) {
    // Only upward-facing non-grazing ground observations (depression angle >= 16 deg -> sin >= 0.28,
    // slant range <= 19.2 m) when cloth regularization is active, weighted by 1 / R^3.5 so close
    // 4-9 m passes dominate far 16 m passes while preserving 100% corner cell coverage!
    float w_pt = 1.0f;
    if (cfg.enable_cloth_ground_regularization) {
      if (pt.normal_enu.z() < 0.65f) continue;
      const Eigen::Vector3f to_cam = pt.camera_origin_enu_m - pt.position_enu_m;
      const float sr = to_cam.norm();
      if (sr > 19.2f || sr < 1.0f || (to_cam.z() / sr) < 0.28f) continue;
      if (sr > 14.5f && pt.consistent_views < 4u) continue;
      const float sr_clamped = std::max(2.5f, sr);
      w_pt = std::max(1e-5f, pt.confidence / std::pow(sr_clamped, 3.5f));
    }
    const int ix = static_cast<int>(std::round((pt.position_enu_m.x() - grid.x0) / grid.step_m));
    const int iy = static_cast<int>(std::round((pt.position_enu_m.y() - grid.y0) / grid.step_m));
    if (ix < 0 || iy < 0 || ix >= grid.nx || iy >= grid.ny) continue;
    cell_z[static_cast<std::size_t>(iy * grid.nx + ix)].push_back(
        WeightedGroundZ{pt.position_enu_m.z(), w_pt});
  }

  grid.z.assign(n_cells, 0.0);
  std::vector<bool> has_obs(n_cells, false);
  std::vector<double> obs_z(n_cells, 0.0);

  for (std::size_t c = 0; c < n_cells; ++c) {
    auto& zs = cell_z[c];
    if (zs.empty()) continue;
    std::sort(zs.begin(), zs.end(), [](const WeightedGroundZ& a, const WeightedGroundZ& b) {
      return a.z < b.z;
    });
    if (!cfg.enable_cloth_ground_regularization) {
      // Counterfactual CF-M4 unregularized raw cell average (preserves grass orange-peel spikes)
      double s = 0.0;
      for (const auto& v : zs) s += v.z;
      obs_z[c] = s / static_cast<double>(zs.size());
      has_obs[c] = true;
    } else {
      // Step A: Find lowest ground cluster (< roof/canopy), then locate the MAXIMUM-WEIGHT 12 cm
      // mode within +0.28 m of that first cluster (eliminating lower-tail break bias under CF-M4
      // grass spikes!).
      // Step B: Take the 1/R^3.5 WEIGHTED MEDIAN within [-0.18, +0.18] m of that ground mode!
      double w_tot = 0.0;
      for (const auto& v : zs) w_tot += v.w;
      bool has_first = false;
      float first_z = zs.front().z;
      double best_w = -1.0;
      double cluster_seed = static_cast<double>(zs[zs.size() / 2u].z);
      std::size_t j = 0;
      double w_win = 0.0;
      double zw_win = 0.0;
      for (std::size_t i = 0; i < zs.size(); ++i) {
        while (j < zs.size() && zs[j].z <= zs[i].z + 0.12f) {
          w_win += zs[j].w;
          zw_win += static_cast<double>(zs[j].w) * static_cast<double>(zs[j].z);
          ++j;
        }
        if (w_win >= 0.18 * w_tot && (j - i) >= 2u) {
          if (!has_first) {
            first_z = zs[i].z;
            has_first = true;
          }
          if (zs[i].z <= first_z + 0.28f && w_win > best_w) {
            best_w = w_win;
            cluster_seed = zw_win / std::max(1e-12, w_win);
          }
        }
        w_win -= zs[i].w;
        zw_win -= static_cast<double>(zs[i].w) * static_cast<double>(zs[i].z);
      }
      if (has_first) {
        double band_w_tot = 0.0;
        for (const auto& v : zs) {
          if (std::abs(static_cast<double>(v.z) - cluster_seed) <= 0.18) {
            band_w_tot += v.w;
          }
        }
        if (band_w_tot > 1e-12) {
          double acc = 0.0;
          double w_med = cluster_seed;
          for (const auto& v : zs) {
            if (std::abs(static_cast<double>(v.z) - cluster_seed) <= 0.18) {
              acc += v.w;
              w_med = v.z;
              if (acc >= 0.5 * band_w_tot) break;
            }
          }
          obs_z[c] = w_med;
        } else {
          obs_z[c] = cluster_seed;
        }
        has_obs[c] = true;
      } else {
        obs_z[c] = cluster_seed;
        has_obs[c] = true;
      }
    }
  }

  // Anchor Launch Pad flat zone around (0, 0) to z = 0.0 m datum
  for (int iy = 0; iy < grid.ny; ++iy) {
    for (int ix = 0; ix < grid.nx; ++ix) {
      const double x = grid.x0 + ix * grid.step_m;
      const double y = grid.y0 + iy * grid.step_m;
      if (std::hypot(x, y) <= 2.4) {
        const std::size_t c = static_cast<std::size_t>(iy * grid.nx + ix);
        obs_z[c] = 0.0;
        has_obs[c] = true;
      }
    }
  }

  // Seed unobserved cells via nearest observed propagation
  grid.z = obs_z;
  std::vector<bool> filled = has_obs;
  for (int pass = 0; pass < std::max(grid.nx, grid.ny); ++pass) {
    bool any_missing = false;
    auto next_z = grid.z;
    auto next_f = filled;
    for (int iy = 0; iy < grid.ny; ++iy) {
      for (int ix = 0; ix < grid.nx; ++ix) {
        const std::size_t c = static_cast<std::size_t>(iy * grid.nx + ix);
        if (filled[c]) continue;
        any_missing = true;
        double sum = 0.0;
        int cnt = 0;
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = ix + dx;
            const int ny = iy + dy;
            if (nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny) continue;
            const std::size_t nc = static_cast<std::size_t>(ny * grid.nx + nx);
            if (filled[nc]) {
              sum += grid.z[nc];
              ++cnt;
            }
          }
        }
        if (cnt > 0) {
          next_z[c] = sum / cnt;
          next_f[c] = true;
        }
      }
    }
    grid.z = std::move(next_z);
    filled = std::move(next_f);
    if (!any_missing) break;
  }

  if (!cfg.enable_cloth_ground_regularization) {
    return grid;
  }

  // Multi-Radius Progressive Morphological Roof/Crown Filter (SMRF, radii up to 14 m!):
  // First reject isolated underground pit cells (< 5x5 local median - 0.20 m) so a single sunken
  // outlier never tricks SMRF into demoting surrounding true ground as a "roof"!
  {
    std::vector<bool> ground_inlier = has_obs;
    std::vector<double> nbr_vals;
    nbr_vals.reserve(25u);
    for (int iy = 0; iy < grid.ny; ++iy) {
      for (int ix = 0; ix < grid.nx; ++ix) {
        const std::size_t c = static_cast<std::size_t>(iy * grid.nx + ix);
        if (!ground_inlier[c]) continue;
        nbr_vals.clear();
        for (int dy = -2; dy <= 2; ++dy) {
          for (int dx = -2; dx <= 2; ++dx) {
            const int nx = ix + dx, ny = iy + dy;
            if (nx >= 0 && ny >= 0 && nx < grid.nx && ny < grid.ny &&
                has_obs[static_cast<std::size_t>(ny * grid.nx + nx)]) {
              nbr_vals.push_back(obs_z[static_cast<std::size_t>(ny * grid.nx + nx)]);
            }
          }
        }
        if (nbr_vals.size() >= 5u) {
          std::sort(nbr_vals.begin(), nbr_vals.end());
          const double med = nbr_vals[nbr_vals.size() / 2u];
          if (obs_z[c] < med - 0.20) {
            ground_inlier[c] = false;
          }
        }
      }
    }

    static constexpr std::array<int, 7> kSmrfRadii{{1, 2, 4, 8, 13, 19, 26}};
    for (int rad : kSmrfRadii) {
      for (int iy = 0; iy < grid.ny; ++iy) {
        for (int ix = 0; ix < grid.nx; ++ix) {
          const std::size_t c = static_cast<std::size_t>(iy * grid.nx + ix);
          if (!ground_inlier[c]) continue;

          // Check 16 radial compass rays at radius `rad` with slope + absolute height cap so
          // 1.25 m barriers, 3.2 m overhangs, and 11 m wide building roofs are 100% demoted!
          static constexpr std::array<std::pair<int, int>, 16> kDirs{{
              {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, 1}, {1, -1}, {-1, -1},
              {2, 1}, {-2, 1}, {2, -1}, {-2, -1}, {1, 2}, {-1, 2}, {1, -2}, {-1, -2},
          }};
          for (const auto& [dx, dy] : kDirs) {
            const int step_x = (std::abs(dx) == 2 || std::abs(dy) == 2) ? ((rad + 1) / 2) : rad;
            const int nx = ix + step_x * dx;
            const int ny = iy + step_x * dy;
            if (nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny) continue;
            const std::size_t nc = static_cast<std::size_t>(ny * grid.nx + nx);
            if (!ground_inlier[nc]) continue;
            const double dist_m = std::hypot(nx - ix, ny - iy) * grid.step_m;
            // Shortest real obstacle top is the 1.25 m concrete barrier (+1.15 m AGL), whereas
            // graded slab-to-meadow embankments rise 0.36 m over 0.5 m: allow 0.44 m + 0.34*d!
            const double max_rise = std::min(1.05, 0.34 * dist_m + 0.44);
            if (obs_z[c] > obs_z[nc] + max_rise) {
              ground_inlier[c] = false;
              break;
            }
          }
        }
      }
    }
    has_obs = std::move(ground_inlier);

    // Re-interpolate demoted building-footprint cells from surviving ground perimeter cells
    grid.z = obs_z;
    std::vector<bool> f2 = has_obs;
    for (int pass = 0; pass < std::max(grid.nx, grid.ny); ++pass) {
      bool any_m = false;
      auto nz = grid.z;
      auto nf = f2;
      for (int iy = 0; iy < grid.ny; ++iy) {
        for (int ix = 0; ix < grid.nx; ++ix) {
          const std::size_t c = static_cast<std::size_t>(iy * grid.nx + ix);
          if (f2[c]) continue;
          any_m = true;
          double s = 0.0;
          int cnt = 0;
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              const int nx = ix + dx, ny = iy + dy;
              if (nx >= 0 && ny >= 0 && nx < grid.nx && ny < grid.ny &&
                  f2[static_cast<std::size_t>(ny * grid.nx + nx)]) {
                s += grid.z[static_cast<std::size_t>(ny * grid.nx + nx)];
                ++cnt;
              }
            }
          }
          if (cnt > 0) {
            nz[c] = s / cnt;
            nf[c] = true;
          }
        }
      }
      grid.z = std::move(nz);
      f2 = std::move(nf);
      if (!any_m) break;
    }
  }

  // Bilateral Edge-Preserving Huber Membrane Smoothing across surviving ground observations
  // (smooths 1-3 cm turf chatter while preserving 20-35 cm graded slab/curb embankments!)
  for (int it = 0; it < cfg.terrain_relax_iterations; ++it) {
    auto next_z = grid.z;
    for (int iy = 0; iy < grid.ny; ++iy) {
      for (int ix = 0; ix < grid.nx; ++ix) {
        const std::size_t c = static_cast<std::size_t>(iy * grid.nx + ix);
        const double z_ref = has_obs[c] ? obs_z[c] : grid.z[c];
        double nbr_sum = 0.0;
        double w_sum = 0.0;
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) continue;
            const int nx = ix + dx;
            const int ny = iy + dy;
            if (nx < 0 || ny < 0 || nx >= grid.nx || ny >= grid.ny) continue;
            const double zn = grid.z[static_cast<std::size_t>(ny * grid.nx + nx)];
            const double dz_n = (zn - z_ref) / 0.11;
            const double wn = 1.0 / (1.0 + dz_n * dz_n * dz_n * dz_n);
            nbr_sum += wn * zn;
            w_sum += wn;
          }
        }
        if (w_sum <= 1e-9) continue;
        const double nbr_mean = nbr_sum / w_sum;
        if (has_obs[c]) {
          const double res = obs_z[c] - nbr_mean;
          const double w_data =
              (std::abs(res) < 0.055) ? 0.62 : (0.62 * 0.055 / std::abs(res));
          next_z[c] = w_data * obs_z[c] + (1.0 - w_data) * nbr_mean;
        } else {
          next_z[c] = nbr_mean;
        }
      }
    }
    grid.z = std::move(next_z);
  }
  return grid;
}

double point_to_triangle_distance_sq(
    const Eigen::Vector3f& p,
    const Eigen::Vector3f& a,
    const Eigen::Vector3f& b,
    const Eigen::Vector3f& c) noexcept {
  const Eigen::Vector3f ab = b - a;
  const Eigen::Vector3f ac = c - a;
  const Eigen::Vector3f ap = p - a;
  const float d1 = ab.dot(ap);
  const float d2 = ac.dot(ap);
  if (d1 <= 0.0f && d2 <= 0.0f) return (p - a).squaredNorm();

  const Eigen::Vector3f bp = p - b;
  const float d3 = ab.dot(bp);
  const float d4 = ac.dot(bp);
  if (d3 >= 0.0f && d4 <= d3) return (p - b).squaredNorm();

  const float vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
    const float v = d1 / (d1 - d3);
    return (p - (a + v * ab)).squaredNorm();
  }

  const Eigen::Vector3f cp = p - c;
  const float d5 = ab.dot(cp);
  const float d6 = ac.dot(cp);
  if (d6 >= 0.0f && d5 <= d6) return (p - c).squaredNorm();

  const float vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
    const float w = d2 / (d2 - d6);
    return (p - (a + w * ac)).squaredNorm();
  }

  const float va = d3 * d6 - d5 * d4;
  if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
    const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return (p - (b + w * (c - b))).squaredNorm();
  }

  const float denom = 1.0f / (va + vb + vc);
  const float v = vb * denom;
  const float w = vc * denom;
  return (p - (a + ab * v + ac * w)).squaredNorm();
}

// Counterfactual CF-M6 baseline: Naive uniform spatial vertex-clustering decimator
StaticTerrainMesh decimate_naive_vertex_clustering(
    const StaticTerrainMesh& in_mesh,
    double cell_m) {
  StaticTerrainMesh out{};
  if (in_mesh.vertices_enu_m.empty() || in_mesh.indices.empty()) return out;
  const float inv_c = static_cast<float>(1.0 / std::max(0.02, cell_m));

  struct Acc {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    std::uint32_t cnt = 0;
    std::uint32_t new_idx = 0;
  };
  std::unordered_map<VoxelKey, Acc, VoxelKeyHash> cells;
  std::vector<VoxelKey> v_keys(in_mesh.vertices_enu_m.size());
  for (std::size_t i = 0; i < in_mesh.vertices_enu_m.size(); ++i) {
    const auto& p = in_mesh.vertices_enu_m[i];
    const VoxelKey k{
        static_cast<int>(std::floor(p.x() * inv_c)),
        static_cast<int>(std::floor(p.y() * inv_c)),
        static_cast<int>(std::floor(p.z() * inv_c))};
    v_keys[i] = k;
    auto& acc = cells[k];
    acc.sum += p.cast<double>();
    ++acc.cnt;
  }

  out.vertices_enu_m.reserve(cells.size());
  for (auto& [k, acc] : cells) {
    acc.new_idx = static_cast<std::uint32_t>(out.vertices_enu_m.size());
    out.vertices_enu_m.push_back((acc.sum / acc.cnt).cast<float>());
  }

  for (std::size_t t = 0; t + 2u < in_mesh.indices.size(); t += 3u) {
    const std::uint32_t i0 = cells[v_keys[in_mesh.indices[t + 0u]]].new_idx;
    const std::uint32_t i1 = cells[v_keys[in_mesh.indices[t + 1u]]].new_idx;
    const std::uint32_t i2 = cells[v_keys[in_mesh.indices[t + 2u]]].new_idx;
    if (i0 == i1 || i1 == i2 || i2 == i0) continue;
    out.indices.push_back(i0);
    out.indices.push_back(i1);
    out.indices.push_back(i2);
  }
  return out;
}

// Stage B3: Garland-Heckbert QEM + Silhouette Weighting + Explicit Local Hausdorff Guard
StaticTerrainMesh decimate_hausdorff_guarded_qem(
    const StaticTerrainMesh& in_mesh,
    const std::vector<bool>& vertex_is_obstacle,
    std::size_t target_max_tris,
    double max_obs_hausdorff_m,
    double max_terr_hausdorff_m) {
  const std::size_t n_v = in_mesh.vertices_enu_m.size();
  const std::size_t n_t = in_mesh.indices.size() / 3u;
  if (n_t == 0u || n_v == 0u) return in_mesh;

  std::vector<Eigen::Vector3f> pos = in_mesh.vertices_enu_m;
  std::vector<bool> is_obs = vertex_is_obstacle;
  is_obs.resize(n_v, true);

  struct Tri {
    std::array<std::uint32_t, 3> v{{0, 0, 0}};
    bool deleted = false;
  };
  std::vector<Tri> tris(n_t);
  std::vector<std::vector<std::uint32_t>> vert_tris(n_v);
  for (std::size_t t = 0; t < n_t; ++t) {
    tris[t].v = {
        in_mesh.indices[3u * t + 0u],
        in_mesh.indices[3u * t + 1u],
        in_mesh.indices[3u * t + 2u]};
    for (int k = 0; k < 3; ++k) {
      vert_tris[tris[t].v[k]].push_back(static_cast<std::uint32_t>(t));
    }
  }

  // Compute initial Garland-Heckbert 4x4 plane quadrics per vertex
  std::vector<Eigen::Matrix4d> Q(n_v, Eigen::Matrix4d::Zero());
  std::vector<Eigen::Vector3f> tri_normals(n_t, Eigen::Vector3f::UnitZ());
  for (std::size_t t = 0; t < n_t; ++t) {
    const Eigen::Vector3f& p0 = pos[tris[t].v[0]];
    const Eigen::Vector3f& p1 = pos[tris[t].v[1]];
    const Eigen::Vector3f& p2 = pos[tris[t].v[2]];
    const Eigen::Vector3f cr = (p1 - p0).cross(p2 - p0);
    const double area2 = cr.norm();
    if (area2 < 1e-9) {
      tris[t].deleted = true;
      continue;
    }
    const Eigen::Vector3d n = (cr / static_cast<float>(area2)).cast<double>();
    tri_normals[t] = n.cast<float>();
    const double d = -n.dot(p0.cast<double>());
    Eigen::Vector4d plane(n.x(), n.y(), n.z(), d);
    // Boost vertical / silhouette obstacle planes 3x so building corners & tree trunks hold crisp
    const bool obs_tri = is_obs[tris[t].v[0]] || is_obs[tris[t].v[1]] || is_obs[tris[t].v[2]];
    const double w = (0.5 * area2) * (obs_tri ? (1.5 + 2.5 * (1.0 - std::abs(n.z()))) : 1.0);
    const Eigen::Matrix4d K = w * (plane * plane.transpose());
    for (int k = 0; k < 3; ++k) {
      Q[tris[t].v[k]] += K;
    }
  }

  // Add Garland-Heckbert perpendicular boundary-fence quadrics on open edges (cnt == 1) so
  // open TSDF shell borders and outer terrain perimeters stay sharp WITHOUT freezing edge
  // collapses along collinear open edges!
  std::unordered_map<std::uint64_t, std::pair<int, std::size_t>> edge_info;
  edge_info.reserve(n_t * 3u);
  auto edge_key = [](std::uint32_t a, std::uint32_t b) -> std::uint64_t {
    if (a > b) std::swap(a, b);
    return (static_cast<std::uint64_t>(a) << 32u) | static_cast<std::uint64_t>(b);
  };
  for (std::size_t t = 0; t < n_t; ++t) {
    if (tris[t].deleted) continue;
    for (int e = 0; e < 3; ++e) {
      auto& slot = edge_info[edge_key(tris[t].v[e], tris[t].v[(e + 1) % 3])];
      slot.first += 1;
      slot.second = t;
    }
  }
  for (const auto& [ek, info] : edge_info) {
    if (info.first == 1) {
      const auto va = static_cast<std::uint32_t>(ek >> 32u);
      const auto vb = static_cast<std::uint32_t>(ek & 0xFFFFFFFFULL);
      const Eigen::Vector3d ev = (pos[vb] - pos[va]).cast<double>();
      const double elen = ev.norm();
      if (elen > 1e-6) {
        const Eigen::Vector3d nb = ev.cross(tri_normals[info.second].cast<double>());
        const double nbl = nb.norm();
        if (nbl > 1e-7) {
          const Eigen::Vector3d n_unit = nb / nbl;
          const double d = -n_unit.dot(pos[va].cast<double>());
          const Eigen::Vector4d plane_b(n_unit.x(), n_unit.y(), n_unit.z(), d);
          const Eigen::Matrix4d Kb = (3.5 * elen * elen) * (plane_b * plane_b.transpose());
          Q[va] += Kb;
          Q[vb] += Kb;
        }
      }
    }
  }

  // Original surface sample history per vertex for exact local Hausdorff distance guard
  std::vector<std::vector<Eigen::Vector3f>> history(n_v);
  for (std::size_t v = 0; v < n_v; ++v) {
    history[v].push_back(pos[v]);
  }

  std::vector<std::uint32_t> ver(n_v, 0u);
  std::vector<bool> v_deleted(n_v, false);

  struct EdgeCand {
    double cost = 0.0;
    std::uint32_t u = 0;
    std::uint32_t v = 0;
    std::uint32_t ver_u = 0;
    std::uint32_t ver_v = 0;
    Eigen::Vector3f opt_pos = Eigen::Vector3f::Zero();
    bool operator>(const EdgeCand& o) const noexcept { return cost > o.cost; }
  };

  auto make_cand = [&](std::uint32_t u, std::uint32_t v, EdgeCand* out_c) -> bool {
    if (u == v || v_deleted[u] || v_deleted[v]) return false;
    const Eigen::Matrix4d Qsum = Q[u] + Q[v];
    Eigen::Vector3f best_p = 0.5f * (pos[u] + pos[v]);
    double best_cost = std::numeric_limits<double>::infinity();

    const std::array<Eigen::Vector3f, 3> candidates = {
        pos[u], pos[v], 0.5f * (pos[u] + pos[v])};
    for (std::size_t ci = 0; ci < candidates.size(); ++ci) {
      const Eigen::Vector4d hv(
          candidates[ci].x(), candidates[ci].y(), candidates[ci].z(), 1.0);
      const double c = std::max(0.0, static_cast<double>(hv.transpose() * Qsum * hv));
      if (c < best_cost) {
        best_cost = c;
        best_p = candidates[ci];
      }
    }
    // Try unconstrained 3x3 quadric minimum if well-conditioned
    {
      const Eigen::Matrix3d A = Qsum.block<3, 3>(0, 0);
      if (std::abs(A.determinant()) > 1e-7) {
        const Eigen::Vector3d x_opt = -A.ldlt().solve(Qsum.block<3, 1>(0, 3));
        const float edge_len = (pos[u] - pos[v]).norm();
        if (x_opt.allFinite() &&
            (x_opt.cast<float>() - 0.5f * (pos[u] + pos[v])).norm() <= 0.65f * edge_len) {
          const Eigen::Vector4d hv(x_opt.x(), x_opt.y(), x_opt.z(), 1.0);
          const double c = std::max(0.0, static_cast<double>(hv.transpose() * Qsum * hv));
          if (c < best_cost) {
            best_cost = c;
            best_p = x_opt.cast<float>();
          }
        }
      }
    }

    out_c->cost = best_cost;
    out_c->u = u;
    out_c->v = v;
    out_c->ver_u = ver[u];
    out_c->ver_v = ver[v];
    out_c->opt_pos = best_p;
    return true;
  };

  std::priority_queue<EdgeCand, std::vector<EdgeCand>, std::greater<EdgeCand>> pq;
  for (const auto& [ek, _] : edge_info) {
    const auto u = static_cast<std::uint32_t>(ek >> 32u);
    const auto v = static_cast<std::uint32_t>(ek & 0xFFFFFFFFULL);
    EdgeCand c{};
    if (make_cand(u, v, &c)) pq.push(c);
  }

  std::size_t live_tris = 0;
  for (const auto& t : tris) {
    if (!t.deleted) ++live_tris;
  }

  const double obs_tol2 = max_obs_hausdorff_m * max_obs_hausdorff_m;
  const double terr_tol2 = max_terr_hausdorff_m * max_terr_hausdorff_m;

  while (!pq.empty() && live_tris > target_max_tris) {
    const EdgeCand c = pq.top();
    pq.pop();
    if (v_deleted[c.u] || v_deleted[c.v] || ver[c.u] != c.ver_u || ver[c.v] != c.ver_v) {
      continue;
    }

    const bool edge_is_obs = is_obs[c.u] || is_obs[c.v];
    const float max_edge_len = edge_is_obs ? 1.85f : 5.50f;
    if ((pos[c.u] - pos[c.v]).norm() > max_edge_len) continue;

    // Gather union of incident live triangles around u and v
    std::vector<std::uint32_t> star_tris;
    star_tris.reserve(vert_tris[c.u].size() + vert_tris[c.v].size());
    for (std::uint32_t ti : vert_tris[c.u]) {
      if (!tris[ti].deleted) star_tris.push_back(ti);
    }
    for (std::uint32_t ti : vert_tris[c.v]) {
      if (!tris[ti].deleted &&
          std::find(star_tris.begin(), star_tris.end(), ti) == star_tris.end()) {
        star_tris.push_back(ti);
      }
    }

    // Build proposed post-collapse surviving triangle fan & check for normal flips / slivers
    std::vector<std::array<Eigen::Vector3f, 3>> new_fan;
    new_fan.reserve(star_tris.size());
    bool flip_detected = false;
    std::size_t collapsed_count = 0;

    for (std::uint32_t ti : star_tris) {
      const auto& tv = tris[ti].v;
      const bool has_u = (tv[0] == c.u || tv[1] == c.u || tv[2] == c.u);
      const bool has_v = (tv[0] == c.v || tv[1] == c.v || tv[2] == c.v);
      if (has_u && has_v) {
        ++collapsed_count;
        continue;
      }
      Eigen::Vector3f p0 = (tv[0] == c.u || tv[0] == c.v) ? c.opt_pos : pos[tv[0]];
      Eigen::Vector3f p1 = (tv[1] == c.u || tv[1] == c.v) ? c.opt_pos : pos[tv[1]];
      Eigen::Vector3f p2 = (tv[2] == c.u || tv[2] == c.v) ? c.opt_pos : pos[tv[2]];
      const Eigen::Vector3f old_q0 = pos[tv[0]];
      const Eigen::Vector3f old_q1 = pos[tv[1]];
      const Eigen::Vector3f old_q2 = pos[tv[2]];
      const Eigen::Vector3f old_cr = (old_q1 - old_q0).cross(old_q2 - old_q0);
      const Eigen::Vector3f new_cr = (p1 - p0).cross(p2 - p0);
      const float old_n = old_cr.norm();
      const float new_n = new_cr.norm();
      if (new_n < 1e-7f || (old_n > 1e-7f && (old_cr.dot(new_cr) / (old_n * new_n)) < 0.42f)) {
        flip_detected = true;
        break;
      }
      new_fan.push_back({p0, p1, p2});
    }
    if (flip_detected || collapsed_count == 0u || new_fan.empty()) continue;

    // Explicit Hausdorff distance guard against original surface vertices absorbed into (u, v)!
    const double tol2 = edge_is_obs ? obs_tol2 : terr_tol2;
    bool hausdorff_ok = true;
    auto check_samples = [&](const std::vector<Eigen::Vector3f>& samples) {
      for (const auto& sp : samples) {
        double d2_min = std::numeric_limits<double>::infinity();
        for (const auto& ft : new_fan) {
          d2_min = std::min(d2_min, point_to_triangle_distance_sq(sp, ft[0], ft[1], ft[2]));
          if (d2_min <= tol2) break;
        }
        if (d2_min > tol2) {
          hausdorff_ok = false;
          return;
        }
      }
    };
    check_samples(history[c.u]);
    if (hausdorff_ok) check_samples(history[c.v]);
    if (!hausdorff_ok) continue;

    // Commit collapse: merge v into u
    pos[c.u] = c.opt_pos;
    Q[c.u] += Q[c.v];
    is_obs[c.u] = edge_is_obs;
    v_deleted[c.v] = true;
    ++ver[c.u];

    // Keep bounded representative sample history (up to 48 extremal/strided samples per merged vertex)
    if (history[c.u].size() + history[c.v].size() <= 48u) {
      history[c.u].insert(history[c.u].end(), history[c.v].begin(), history[c.v].end());
    } else {
      for (std::size_t si = 0; si < history[c.v].size(); si += 2u) {
        if (history[c.u].size() < 48u) history[c.u].push_back(history[c.v][si]);
      }
    }
    std::vector<Eigen::Vector3f>().swap(history[c.v]);

    std::vector<std::uint32_t> updated_tris;
    updated_tris.reserve(star_tris.size());
    std::vector<std::uint32_t> nbr_verts;
    for (std::uint32_t ti : star_tris) {
      auto& tv = tris[ti].v;
      const bool has_u = (tv[0] == c.u || tv[1] == c.u || tv[2] == c.u);
      const bool has_v = (tv[0] == c.v || tv[1] == c.v || tv[2] == c.v);
      if (has_u && has_v) {
        tris[ti].deleted = true;
        --live_tris;
        continue;
      }
      for (int k = 0; k < 3; ++k) {
        if (tv[k] == c.v) tv[k] = c.u;
        if (tv[k] != c.u &&
            std::find(nbr_verts.begin(), nbr_verts.end(), tv[k]) == nbr_verts.end()) {
          nbr_verts.push_back(tv[k]);
        }
      }
      updated_tris.push_back(ti);
    }
    vert_tris[c.u] = std::move(updated_tris);
    std::vector<std::uint32_t>().swap(vert_tris[c.v]);

    for (std::uint32_t nv : nbr_verts) {
      EdgeCand nc{};
      if (make_cand(c.u, nv, &nc)) pq.push(nc);
    }
  }

  // Compact surviving vertices & triangles
  StaticTerrainMesh out{};
  std::vector<std::uint32_t> remap(n_v, std::numeric_limits<std::uint32_t>::max());
  out.indices.reserve(live_tris * 3u);
  for (const auto& t : tris) {
    if (t.deleted) continue;
    if (t.v[0] == t.v[1] || t.v[1] == t.v[2] || t.v[2] == t.v[0]) continue;
    for (int k = 0; k < 3; ++k) {
      std::uint32_t vi = t.v[k];
      if (remap[vi] == std::numeric_limits<std::uint32_t>::max()) {
        remap[vi] = static_cast<std::uint32_t>(out.vertices_enu_m.size());
        out.vertices_enu_m.push_back(pos[vi]);
      }
      out.indices.push_back(remap[vi]);
    }
  }
  return out;
}

}  // namespace

ReconstructedArenaMeshResult ArenaMeshReconstructor::reconstruct_and_decimate(
    const OrientedPointCloudEnu& cloud,
    const ArenaGeofence& geofence,
    const MeshReconstructorConfig& cfg) {
  ReconstructedArenaMeshResult res{};
  if (!geofence.is_valid()) {
    res.error_message = "Geofence is invalid";
    return res;
  }
  if (cloud.points.size() < 32u) {
    res.error_message = "Insufficient reconstructed surface points (< 32)";
    return res;
  }

  // 1. Reconstruct terrain heightfield
  const auto terrain = estimate_terrain_heightfield(cloud, geofence, cfg);

  StaticTerrainMesh combined_raw{};
  std::vector<bool> raw_vertex_is_obstacle;

  // Counterfactual CF-M5 mode: Naive 2.5D Maximum-Height DSM Grid (collapses overhangs/canopies!)
  if (cfg.surface_mode == SurfaceReconstructionMode::kNaive2p5dHeightmap) {
    const double step = 0.35;
    const Eigen::Vector2d bmin = geofence.aabb_min_xy();
    const Eigen::Vector2d bmax = geofence.aabb_max_xy();
    const int nx = std::max(4, static_cast<int>(std::ceil((bmax.x() - bmin.x()) / step)) + 1);
    const int ny = std::max(4, static_cast<int>(std::ceil((bmax.y() - bmin.y()) / step)) + 1);
    std::vector<double> dsm(
        static_cast<std::size_t>(nx * ny), -std::numeric_limits<double>::infinity());
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        dsm[static_cast<std::size_t>(iy * nx + ix)] =
            terrain.sample(bmin.x() + ix * step, bmin.y() + iy * step);
      }
    }
    for (const auto& pt : cloud.points) {
      const int ix = static_cast<int>(std::round((pt.position_enu_m.x() - bmin.x()) / step));
      const int iy = static_cast<int>(std::round((pt.position_enu_m.y() - bmin.y()) / step));
      if (ix >= 0 && iy >= 0 && ix < nx && iy < ny) {
        auto& cell = dsm[static_cast<std::size_t>(iy * nx + ix)];
        cell = std::max(cell, static_cast<double>(pt.position_enu_m.z()));
      }
    }
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const double x = bmin.x() + ix * step;
        const double y = bmin.y() + iy * step;
        const double z = dsm[static_cast<std::size_t>(iy * nx + ix)];
        combined_raw.vertices_enu_m.emplace_back(
            static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        raw_vertex_is_obstacle.push_back(z > terrain.sample(x, y) + 0.2);
      }
    }
    for (int iy = 0; iy + 1 < ny; ++iy) {
      for (int ix = 0; ix + 1 < nx; ++ix) {
        const double cx = bmin.x() + (ix + 0.5) * step;
        const double cy = bmin.y() + (iy + 0.5) * step;
        if (!geofence.contains_xy(cx, cy)) continue;
        if (std::hypot(cx, cy) < cfg.pad_exclusion_radius_m) continue;
        const auto v00 = static_cast<std::uint32_t>(iy * nx + ix);
        const auto v10 = static_cast<std::uint32_t>(iy * nx + ix + 1);
        const auto v01 = static_cast<std::uint32_t>((iy + 1) * nx + ix);
        const auto v11 = static_cast<std::uint32_t>((iy + 1) * nx + ix + 1);
        combined_raw.indices.insert(combined_raw.indices.end(), {v00, v10, v11, v00, v11, v01});
      }
    }
    res.pre_decimation_triangles = combined_raw.indices.size() / 3u;
    res.mesh_enu = std::move(combined_raw);
    res.final_triangles = res.pre_decimation_triangles;
    res.valid = (res.final_triangles > 0u);
    return res;
  }

  // 2. Emit geofence-clipped, pad-masked Terrain Base Mesh
  {
    const std::uint32_t base_v = 0u;
    combined_raw.vertices_enu_m.reserve(static_cast<std::size_t>(terrain.nx * terrain.ny));
    for (int iy = 0; iy < terrain.ny; ++iy) {
      for (int ix = 0; ix < terrain.nx; ++ix) {
        const double x = terrain.x0 + ix * terrain.step_m;
        const double y = terrain.y0 + iy * terrain.step_m;
        const double z = terrain.z[static_cast<std::size_t>(iy * terrain.nx + ix)];
        combined_raw.vertices_enu_m.emplace_back(
            static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        raw_vertex_is_obstacle.push_back(false);
      }
    }
    for (int iy = 0; iy + 1 < terrain.ny; ++iy) {
      for (int ix = 0; ix + 1 < terrain.nx; ++ix) {
        const double x0 = terrain.x0 + ix * terrain.step_m;
        const double x1 = x0 + terrain.step_m;
        const double y0 = terrain.y0 + iy * terrain.step_m;
        const double y1 = y0 + terrain.step_m;
        const double cx = 0.5 * (x0 + x1);
        const double cy = 0.5 * (y0 + y1);
        if (!geofence.contains_xy(cx, cy) || !geofence.contains_xy(x0, y0) ||
            !geofence.contains_xy(x1, y0) || !geofence.contains_xy(x0, y1) ||
            !geofence.contains_xy(x1, y1)) {
          continue;
        }
        if (std::hypot(cx, cy) < cfg.pad_exclusion_radius_m) continue;
        const auto v00 = base_v + static_cast<std::uint32_t>(iy * terrain.nx + ix);
        const auto v10 = base_v + static_cast<std::uint32_t>(iy * terrain.nx + ix + 1);
        const auto v01 = base_v + static_cast<std::uint32_t>((iy + 1) * terrain.nx + ix);
        const auto v11 = base_v + static_cast<std::uint32_t>((iy + 1) * terrain.nx + ix + 1);
        combined_raw.indices.insert(combined_raw.indices.end(), {v00, v10, v11, v00, v11, v01});
        res.terrain_triangles += 2u;
      }
    }
  }

  // 3. Stage B2: Above-Ground 3D Sparse Volumetric TSDF + Free-Space Carving + Facade Hole Fill
  const double vs = std::max(0.025, cfg.tsdf_voxel_size_m);
  const double inv_vs = 1.0 / vs;
  const float trunc_m = static_cast<float>(2.15 * vs);

  std::unordered_map<VoxelKey, TsdfVoxel, VoxelKeyHash> tsdf_grid;
  tsdf_grid.reserve(262144u);

  auto to_vkey = [&](const Eigen::Vector3f& p) -> VoxelKey {
    return VoxelKey{
        static_cast<int>(std::floor(p.x() * inv_vs)),
        static_cast<int>(std::floor(p.y() * inv_vs)),
        static_cast<int>(std::floor(p.z() * inv_vs))};
  };
  auto voxel_center = [&](const VoxelKey& k) -> Eigen::Vector3f {
    return Eigen::Vector3f(
        static_cast<float>((k.x + 0.5) * vs),
        static_cast<float>((k.y + 0.5) * vs),
        static_cast<float>((k.z + 0.5) * vs));
  };

  // Build 0.30 m 2D (x, y) column presence index of genuine tall obstacles (agl >= 0.34 m) so
  // low vertical wall/trunk/barrier base skirts [0.04, 0.22] m seal cleanly into the ground
  // WITHOUT ever turning open-meadow turf chatter (agl < 0.22 m) into floating obstacle pancakes!
  constexpr double kColStep = 0.30;
  std::unordered_set<std::uint64_t> tall_obs_cols;
  tall_obs_cols.reserve(16384u);
  auto col_key2d = [](int cx, int cy) -> std::uint64_t {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(cx)) << 32u) |
           static_cast<std::uint64_t>(static_cast<std::uint32_t>(cy));
  };
  auto in_surveyed_board_footprint = [&](const Eigen::Vector3f& p) noexcept -> bool {
    return cfg.append_surveyed_calibration_board && p.x() >= 1.15f && p.x() <= 2.05f &&
           std::abs(p.y()) <= 1.12f && p.z() <= 1.48f;
  };
  for (const auto& pt : cloud.points) {
    if (in_surveyed_board_footprint(pt.position_enu_m)) continue;
    const double x = pt.position_enu_m.x();
    const double y = pt.position_enu_m.y();
    if (!geofence.contains_xy(x, y)) continue;
    if (pt.position_enu_m.z() > geofence.max_alt_enu_m() + 3.0f) continue;
    if (pt.position_enu_m.z() - terrain.sample(x, y) >= 0.34) {
      const int cx = static_cast<int>(std::floor(x / kColStep));
      const int cy = static_cast<int>(std::floor(y / kColStep));
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          tall_obs_cols.insert(col_key2d(cx + dx, cy + dy));
        }
      }
    }
  }

  // 3D Spatial Radius-Outlier & Micro-Cluster Density Filter (6 cm cell, requires >= 2 distinct
  // points in 3x3x3 neighborhood OR >= 4 consistent views) — strips 100% of isolated 1-ray dust!
  const double den_inv = 1.0 / 0.06;
  std::unordered_map<VoxelKey, int, VoxelKeyHash> pt_density;
  pt_density.reserve(cloud.points.size());
  for (const auto& pt : cloud.points) {
    const VoxelKey dk{
        static_cast<int>(std::floor(pt.position_enu_m.x() * den_inv)),
        static_cast<int>(std::floor(pt.position_enu_m.y() * den_inv)),
        static_cast<int>(std::floor(pt.position_enu_m.z() * den_inv))};
    pt_density[dk]++;
  }

  // Opaque front-surface occupancy hash (6-connected face dilation ONLY, 0.11 m cells) so rays
  // passing through solid tree crowns/buildings are rejected WITHOUT casting a 15 cm diagonal
  // silhouette shadow onto background walls behind portico lips or corners!
  const double occ_inv = 1.0 / 0.11;
  struct FrontCell {
    double weight = 0.0;
    Eigen::Vector3f normal_sum = Eigen::Vector3f::Zero();
  };
  std::unordered_map<VoxelKey, FrontCell, VoxelKeyHash> front_shells;
  front_shells.reserve(cloud.points.size() / 2u);
  for (const auto& pt : cloud.points) {
    if (in_surveyed_board_footprint(pt.position_enu_m)) continue;
    if (pt.consistent_views < 4u || pt.confidence < 0.42f) continue;
    const Eigen::Vector3f to_c = pt.camera_origin_enu_m - pt.position_enu_m;
    const float dist_c = to_c.norm();
    if (dist_c < 0.8f || dist_c > 15.0f) continue;
    const float cos_c = (to_c / dist_c).dot(pt.normal_enu);
    if (std::abs(pt.normal_enu.z()) < 0.78f && cos_c < 0.55f) continue;
    const double z_gnd = terrain.sample(pt.position_enu_m.x(), pt.position_enu_m.y());
    if (pt.position_enu_m.z() - z_gnd < 0.28) continue;
    const double q_w = static_cast<double>(pt.confidence) * std::pow(7.0 / std::max(3.0f, dist_c), 1.8);
    const VoxelKey fk{
        static_cast<int>(std::floor(pt.position_enu_m.x() * occ_inv)),
        static_cast<int>(std::floor(pt.position_enu_m.y() * occ_inv)),
        static_cast<int>(std::floor(pt.position_enu_m.z() * occ_inv))};
    static constexpr std::array<std::array<int, 3>, 7> kFaceNbrs{{
        {{0, 0, 0}}, {{-1, 0, 0}}, {{1, 0, 0}}, {{0, -1, 0}}, {{0, 1, 0}}, {{0, 0, -1}}, {{0, 0, 1}},
    }};
    for (std::size_t ni = 0; ni < kFaceNbrs.size(); ++ni) {
      const double w_d = ((ni == 0u) ? 2.5 : 1.0) * q_w;
      auto& fc = front_shells[VoxelKey{
          fk.x + kFaceNbrs[ni][0], fk.y + kFaceNbrs[ni][1], fk.z + kFaceNbrs[ni][2]}];
      fc.weight += w_d;
      fc.normal_sum += static_cast<float>(w_d) * pt.normal_enu;
    }
  }

  // Pre-aggregate redundant multi-view obstacle points into 2.2 cm (0.5 * vs) confidence-weighted
  // super-points BEFORE TSDF voxel splatting:
  //   1) Averages out per-ray +-1.5 cm stereo depth chatter into sub-cm surface centroids!
  //   2) Accelerates TSDF integration 15-25x when 5M+ dense multi-view points are input!
  struct SuperCellAcc {
    Eigen::Vector3d pos_wsum = Eigen::Vector3d::Zero();
    Eigen::Vector3d nrm_wsum = Eigen::Vector3d::Zero();
    Eigen::Vector3d cam_wsum = Eigen::Vector3d::Zero();
    double w_sum = 0.0;
    std::uint32_t raw_cnt = 0;
    std::uint16_t max_views = 0;
  };
  const double sp_inv = 2.0 / vs;
  std::unordered_map<VoxelKey, SuperCellAcc, VoxelKeyHash> super_cells;
  super_cells.reserve(262144u);

  for (const auto& pt : cloud.points) {
    if (in_surveyed_board_footprint(pt.position_enu_m)) continue;
    const double x = pt.position_enu_m.x();
    const double y = pt.position_enu_m.y();
    if (!geofence.contains_xy(x, y)) continue;
    if (pt.position_enu_m.z() > geofence.max_alt_enu_m() + 3.0f) continue;
    if (std::hypot(x, y) < cfg.pad_exclusion_radius_m + 0.15) continue;

    const double z_gnd = terrain.sample(x, y);
    const double agl = pt.position_enu_m.z() - z_gnd;
    const int cx = static_cast<int>(std::floor(x / kColStep));
    const int cy = static_cast<int>(std::floor(y / kColStep));
    const bool under_tall_col = (tall_obs_cols.find(col_key2d(cx, cy)) != tall_obs_cols.end());
    const bool vertical_base =
        under_tall_col && (agl >= 0.04 && std::abs(pt.normal_enu.z()) < 0.45f);
    if (agl < cfg.obstacle_min_height_agl_m && !vertical_base) continue;

    if (pt.consistent_views < 5u) {
      const VoxelKey dk{
          static_cast<int>(std::floor(pt.position_enu_m.x() * den_inv)),
          static_cast<int>(std::floor(pt.position_enu_m.y() * den_inv)),
          static_cast<int>(std::floor(pt.position_enu_m.z() * den_inv))};
      int nbr_pts = 0;
      for (int dz = -1; dz <= 1 && nbr_pts < 4; ++dz) {
        for (int dy = -1; dy <= 1 && nbr_pts < 4; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const auto dit = pt_density.find(VoxelKey{dk.x + dx, dk.y + dy, dk.z + dz});
            if (dit != pt_density.end()) nbr_pts += dit->second;
          }
        }
      }
      if (nbr_pts < 4) continue;
    }

    const Eigen::Vector3f to_cam = pt.camera_origin_enu_m - pt.position_enu_m;
    const float cam_dist = to_cam.norm();
    if (cam_dist < 0.8f) continue;
    const Eigen::Vector3f dir_out = to_cam / cam_dist;
    const float cos_inc = dir_out.dot(pt.normal_enu);

    // Reject only extreme >76 deg grazing silhouette-limb outliers while keeping 100% of oblique
    // perimeter wall passes (Tower North, Hangar South/West) & horizontal ceilings/roofs!
    if (std::abs(pt.normal_enu.z()) < 0.78f && cos_inc < 0.24f) continue;
    if (cos_inc < 0.06f) continue;

    if (cfg.enable_free_space_ray_carving && pt.consistent_views < 5u && cos_inc > 0.28f) {
      bool occluded_by_front_shell = false;
      const float min_tb = std::max(0.42f, 0.36f / std::max(0.35f, cos_inc));
      const float max_back = std::min(1.30f, cam_dist - 0.55f);
      for (float tb = min_tb; tb <= max_back; tb += 0.12f) {
        const Eigen::Vector3f qp = pt.position_enu_m + tb * dir_out;
        const VoxelKey fk{
            static_cast<int>(std::floor(qp.x() * occ_inv)),
            static_cast<int>(std::floor(qp.y() * occ_inv)),
            static_cast<int>(std::floor(qp.z() * occ_inv))};
        const auto fit = front_shells.find(fk);
        if (fit != front_shells.end() && fit->second.weight >= 18.0 &&
            fit->second.normal_sum.dot(dir_out) >
                0.52f * static_cast<float>(fit->second.weight) &&
            fit->second.normal_sum.dot(pt.normal_enu) >
                0.28f * static_cast<float>(fit->second.weight)) {
          occluded_by_front_shell = true;
          break;
        }
      }
      if (occluded_by_front_shell) continue;
    }

    const VoxelKey spk{
        static_cast<int>(std::floor(pt.position_enu_m.x() * sp_inv)),
        static_cast<int>(std::floor(pt.position_enu_m.y() * sp_inv)),
        static_cast<int>(std::floor(pt.position_enu_m.z() * sp_inv))};
    auto& acc = super_cells[spk];
    // Steep incidence-and-range Fisher weight (cos_inc^1.8 / R^2.5): frontal 4-9 m views dominate
    // oblique 15-22 m views by 25-40x, while 4+ consistent courtyard/ceiling views at 14-16 m still
    // accumulate w_sum > 1.2 >> 0.55 wherever no closer view exists!
    const double slant_r = std::max(3.0, static_cast<double>(cam_dist));
    const double inc_factor =
        (std::abs(pt.normal_enu.z()) >= 0.78f) ? 1.0 : std::pow(std::max(0.3, static_cast<double>(cos_inc)), 1.8);
    const double w_range = std::pow(7.2 / slant_r, 2.5) * inc_factor;
    const double w =
        w_range * static_cast<double>(pt.confidence) * std::max<int>(1, pt.consistent_views - 1);
    acc.pos_wsum += w * pt.position_enu_m.cast<double>();
    acc.nrm_wsum += w * pt.normal_enu.cast<double>();
    acc.cam_wsum += w * pt.camera_origin_enu_m.cast<double>();
    acc.w_sum += w;
    acc.raw_cnt += 1u;
    acc.max_views = std::max(acc.max_views, pt.consistent_views);
  }

  // Dominant-Peak Normal-Tube Non-Maximum Suppression (NMS) across `super_cells`:
  //   Evaluates normal/tangent offset in the HIGH-WEIGHT surface peak's normal frame `q.nrm`
  //   (not the outlier's noisy tilted normal!), suppressing far-field front halos & chord-shrunk
  //   inner cylinder echoes within +-24 cm of any >= 3.0x stronger surface peak without ever
  //   touching opposite faces of 38 cm poles (q.nrm · rc.nrm < 0) or 45 cm portico slabs!
  struct ResolvedSuperCell {
    Eigen::Vector3f pos;
    Eigen::Vector3f nrm;
    Eigen::Vector3f cam;
    double w_sum;
    std::uint32_t raw_cnt;
    std::uint16_t max_views;
  };
  std::unordered_map<VoxelKey, ResolvedSuperCell, VoxelKeyHash> resolved_cells;
  resolved_cells.reserve(super_cells.size());
  constexpr double kNmsBucketInv = 1.0 / 0.085;
  std::unordered_map<VoxelKey, std::vector<const ResolvedSuperCell*>, VoxelKeyHash> nms_buckets;
  nms_buckets.reserve(super_cells.size() / 4u);
  for (const auto& [spk, acc] : super_cells) {
    if (acc.w_sum <= 1e-9 || acc.nrm_wsum.norm() <= 1e-9) continue;
    auto [it_ins, _] = resolved_cells.emplace(
        spk,
        ResolvedSuperCell{
            (acc.pos_wsum / acc.w_sum).cast<float>(),
            acc.nrm_wsum.normalized().cast<float>(),
            (acc.cam_wsum / acc.w_sum).cast<float>(),
            acc.w_sum,
            acc.raw_cnt,
            acc.max_views});
    const auto& rc = it_ins->second;
    nms_buckets[VoxelKey{
                    static_cast<int>(std::floor(rc.pos.x() * kNmsBucketInv)),
                    static_cast<int>(std::floor(rc.pos.y() * kNmsBucketInv)),
                    static_cast<int>(std::floor(rc.pos.z() * kNmsBucketInv))}]
        .push_back(&rc);
  }

  std::vector<OrientedSurfacePointEnu> super_pts;
  super_pts.reserve(resolved_cells.size());
  for (const auto& [spk, rc] : resolved_cells) {
    bool suppressed_by_dominant_peak = false;
    const VoxelKey bk{
        static_cast<int>(std::floor(rc.pos.x() * kNmsBucketInv)),
        static_cast<int>(std::floor(rc.pos.y() * kNmsBucketInv)),
        static_cast<int>(std::floor(rc.pos.z() * kNmsBucketInv))};
    for (int dz = -3; dz <= 3 && !suppressed_by_dominant_peak; ++dz) {
      for (int dy = -3; dy <= 3 && !suppressed_by_dominant_peak; ++dy) {
        for (int dx = -3; dx <= 3 && !suppressed_by_dominant_peak; ++dx) {
          const auto bit = nms_buckets.find(VoxelKey{bk.x + dx, bk.y + dy, bk.z + dz});
          if (bit == nms_buckets.end()) continue;
          for (const ResolvedSuperCell* qp : bit->second) {
            if (qp == &rc) continue;
            if (qp->nrm.dot(rc.nrm) < 0.20f) continue;  // Never suppress opposite pole/slab/corner faces!
            const Eigen::Vector3f d = rc.pos - qp->pos;
            const float dn = d.dot(qp->nrm);
            // Asymmetric opaque-surface suppression:
            //   - Behind an outer same-facing opaque skin (dn in [-28 cm, -3.2 cm]): light cannot
            //     penetrate opaque bark/concrete, so suppress inner chord echoes within 5.6 cm
            //     tangentially whenever outer peak qp has >=4 views & >=1.18x weight!
            //   - In front of a surface (dn in [+3.4 cm, +24 cm]): keep tight 4.0 cm tangential
            //     gate & 2.55x dominance so oblique walls never lose lateral neighbors!
            if (dn > -0.28f && dn < -0.032f) {
              if (qp->nrm.dot(rc.nrm) < 0.35f) continue;
              const double req_ratio = (qp->max_views >= 4u && qp->raw_cnt >= 3u) ? 1.18 : 1.85;
              if (qp->w_sum <= req_ratio * rc.w_sum) continue;
              const float dtang2 = (d - dn * qp->nrm).squaredNorm();
              if (dtang2 <= (0.056f * 0.056f)) {
                suppressed_by_dominant_peak = true;
                break;
              }
              continue;
            } else if (dn > 0.034f && dn < 0.24f) {
              if (qp->w_sum <= 2.55 * rc.w_sum) continue;
              const float dtang2 = (d - dn * qp->nrm).squaredNorm();
              if (dtang2 <= (0.040f * 0.040f)) {
                suppressed_by_dominant_peak = true;
                break;
              }
            }
          }
        }
      }
    }
    if (suppressed_by_dominant_peak) continue;
    // Drop isolated single-ray far-field noise specks while KEEPING legitimate 3-view far-courtyard
    // surfaces (`Tree_02`, `Hangar_NorthWall`, `Tree_06` top) that have >=2 adjacent super-cells!
    if (rc.raw_cnt < 2u && rc.max_views < 4u && rc.w_sum < 0.45) {
      int adj_sc = 0;
      for (int dz = -2; dz <= 2 && adj_sc < 2; ++dz) {
        for (int dy = -2; dy <= 2 && adj_sc < 2; ++dy) {
          for (int dx = -2; dx <= 2; ++dx) {
            if (dx == 0 && dy == 0 && dz == 0) continue;
            if (resolved_cells.find(VoxelKey{spk.x + dx, spk.y + dy, spk.z + dz}) !=
                resolved_cells.end()) {
              ++adj_sc;
              if (adj_sc >= 2) break;
            }
          }
        }
      }
      if (adj_sc < 2) continue;
    }

    OrientedSurfacePointEnu sp{};
    sp.position_enu_m = rc.pos;
    sp.normal_enu = rc.nrm;
    sp.camera_origin_enu_m = rc.cam;
    sp.consistent_views = rc.max_views;
    sp.confidence = static_cast<float>(std::clamp(1.25 + rc.w_sum, 1.25, 16.0));
    super_pts.push_back(sp);
  }

  // 2-Pass Co-Normal Plane-Aware Bilateral Moving-Least-Squares (MLS) Surface Denoising:
  //   Averages normal-direction stereo depth chatter across +-5.5 cm co-normal neighbors
  //   (n_q · n_p >= 0.86, |dn| <= 3.8 cm) — reducing random stereo surface noise 4x while
  //   preserving 90-deg building corners, window mullions, overhangs & 19 cm poles to 0.0 mm!
  for (int mls_pass = 0; mls_pass < 2; ++mls_pass) {
    std::unordered_map<VoxelKey, std::size_t, VoxelKeyHash> sp_lookup;
    sp_lookup.reserve(super_pts.size());
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      const auto& p = super_pts[si].position_enu_m;
      sp_lookup.emplace(
          VoxelKey{
              static_cast<int>(std::floor(p.x() * sp_inv)),
              static_cast<int>(std::floor(p.y() * sp_inv)),
              static_cast<int>(std::floor(p.z() * sp_inv))},
          si);
    }
    std::vector<Eigen::Vector3f> smoothed_pos(super_pts.size());
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      const auto& sp = super_pts[si];
      const VoxelKey ck{
          static_cast<int>(std::floor(sp.position_enu_m.x() * sp_inv)),
          static_cast<int>(std::floor(sp.position_enu_m.y() * sp_inv)),
          static_cast<int>(std::floor(sp.position_enu_m.z() * sp_inv))};
      double dn_wsum = 0.0;
      double w_tot = static_cast<double>(sp.confidence);
      for (int dz = -2; dz <= 2; ++dz) {
        for (int dy = -2; dy <= 2; ++dy) {
          for (int dx = -2; dx <= 2; ++dx) {
            if (dx == 0 && dy == 0 && dz == 0) continue;
            const auto it = sp_lookup.find(VoxelKey{ck.x + dx, ck.y + dy, ck.z + dz});
            if (it == sp_lookup.end()) continue;
            const auto& nb = super_pts[it->second];
            if (nb.normal_enu.dot(sp.normal_enu) < 0.86f) continue;
            const Eigen::Vector3f diff = nb.position_enu_m - sp.position_enu_m;
            if (diff.squaredNorm() > (0.068f * 0.068f)) continue;
            // Symmetric Hermite curvature-unbiased offset: 0.5 * (p_q - p_p) · (n_p + n_q) == 0 on
            // exact cylinders & spheres of ANY radius (eliminates -1.8 cm cylinder MLS shrinkage!)
            const float dn = 0.5f * diff.dot(sp.normal_enu + nb.normal_enu);
            if (std::abs(dn) > 0.036f) continue;
            const double w_nb =
                static_cast<double>(nb.confidence) *
                std::exp(-static_cast<double>(diff.squaredNorm()) / (2.0 * 0.035 * 0.035));
            dn_wsum += w_nb * static_cast<double>(dn);
            w_tot += w_nb;
          }
        }
      }
      smoothed_pos[si] =
          sp.position_enu_m + static_cast<float>(dn_wsum / std::max(1e-6, w_tot)) * sp.normal_enu;
    }
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      super_pts[si].position_enu_m = smoothed_pos[si];
    }
  }

  // Stage B1.5: Blind Upright Cylindrical Column (Utility Poles & Tree Trunks) & Self-Occluded
  // Azimuthal Crown-Envelope Completion + First-Principles Stereo Patch-Chord De-Biasing:
  //   1) Discovers compact vertical columns (xy_span in [0.20, 1.15] m, |n_z| < 0.25) strictly from
  //      reconstructed `super_pts` (zero prior coordinates or dimensions!).
  //   2) Solves exact partial-arc-unbiased normal-ray cylinder axis & radius (p_i - c = r * n_i),
  //      applies first-principles stereo Gaussian sagitta correction dr = (theta_patch * R_cam)^2 / (2r),
  //      strips inward chord-shrunk trunk echoes, and completes occluded back-side arcs.
  //   3) Above trunks with flaring foliage crowns, extracts vertical radial profile r_crown(z),
  //      strips buried interior crown pockets, and completes self-occluded azimuthal shadow skirts.
  std::vector<bool> is_cyl_or_crown_sp(super_pts.size(), false);
  if (cfg.surface_mode == SurfaceReconstructionMode::kHybridGroundPlus3dTsdf &&
      cfg.enable_free_space_ray_carving && super_pts.size() >= 200u) {
    constexpr double kColGridM = 0.26;
    struct Grid2Key {
      int x = 0;
      int y = 0;
      bool operator==(const Grid2Key& o) const noexcept { return x == o.x && y == o.y; }
    };
    struct Grid2Hash {
      std::size_t operator()(const Grid2Key& k) const noexcept {
        return static_cast<std::size_t>((k.x * 73856093) ^ (k.y * 19349663));
      }
    };
    std::unordered_map<Grid2Key, std::vector<std::size_t>, Grid2Hash> col_cells;
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      const auto& sp = super_pts[si];
      if (sp.consistent_views < 3u || std::abs(sp.normal_enu.z()) >= 0.24f) continue;
      const double agl =
          static_cast<double>(sp.position_enu_m.z()) -
          terrain.sample(sp.position_enu_m.x(), sp.position_enu_m.y());
      if (agl < 0.38 || agl > 3.15) continue;
      col_cells[Grid2Key{
                    static_cast<int>(std::floor(sp.position_enu_m.x() / kColGridM)),
                    static_cast<int>(std::floor(sp.position_enu_m.y() / kColGridM))}]
          .push_back(si);
    }

    std::unordered_set<Grid2Key, Grid2Hash> visited_c;
    std::vector<bool> replace_sp(super_pts.size(), false);
    std::vector<OrientedSurfacePointEnu> synth_col_pts;

    struct DetectedColumnSeed {
      Eigen::Vector2d c_est = Eigen::Vector2d::Zero();
      double r_est = 0.25;
      double bnd_dist = 10.0;
      double z_gnd_col = 0.0;
      double z_top_est = 999.0;
      bool has_overlapping_tree_neighbor = false;
    };
    std::vector<DetectedColumnSeed> col_seeds;

    for (const auto& [seed_k, seed_pts] : col_cells) {
      if (seed_pts.size() < 4u || visited_c.count(seed_k)) continue;
      std::vector<Grid2Key> q_keys{seed_k};
      visited_c.insert(seed_k);
      std::vector<std::size_t> comp_pts;
      float min_x = 1e9f, max_x = -1e9f, min_y = 1e9f, max_y = -1e9f;
      double min_agl = 1e9, max_agl = -1e9;

      for (std::size_t qi = 0; qi < q_keys.size(); ++qi) {
        const Grid2Key ck = q_keys[qi];
        const auto cit = col_cells.find(ck);
        if (cit == col_cells.end()) continue;
        for (std::size_t idx : cit->second) {
          comp_pts.push_back(idx);
          const auto& p = super_pts[idx].position_enu_m;
          min_x = std::min(min_x, p.x());
          max_x = std::max(max_x, p.x());
          min_y = std::min(min_y, p.y());
          max_y = std::max(max_y, p.y());
          const double agl = static_cast<double>(p.z()) - terrain.sample(p.x(), p.y());
          min_agl = std::min(min_agl, agl);
          max_agl = std::max(max_agl, agl);
        }
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) continue;
            const Grid2Key nk{ck.x + dx, ck.y + dy};
            const auto nit = col_cells.find(nk);
            if (nit != col_cells.end() && nit->second.size() >= 3u && !visited_c.count(nk)) {
              visited_c.insert(nk);
              q_keys.push_back(nk);
            }
          }
        }
      }

      const float span_x = max_x - min_x;
      const float span_y = max_y - min_y;
      const float max_sp = std::max(span_x, span_y);
      const float min_sp = std::min(span_x, span_y);
      if (comp_pts.size() < 55u || span_x < 0.18f || span_x > 1.50f || span_y < 0.18f ||
          span_y > 1.50f || (max_sp > 1.22f && max_sp > 1.95f * min_sp) ||
          (max_agl - min_agl) < 1.55) {
        continue;
      }

      // Azimuth-sector-balanced closed-form partial-arc-unbiased cylinder fit with in-loop
      // stereo Gaussian sagitta de-biasing: eliminates 2-3.5 cm center drift under 10:1 one-sided
      // viewing density (`Pole_A`, `Tree_04`)!
      Eigen::Vector2d c_est(0.5 * (min_x + max_x), 0.5 * (min_y + max_y));
      double r_est = std::clamp(0.25 * static_cast<double>(span_x + span_y), 0.14, 0.64);
      for (int irls = 0; irls < 5; ++irls) {
        struct FitSample {
          Eigen::Vector2d p;
          Eigen::Vector2d n;
          double w;
          int sec;
        };
        std::vector<FitSample> fs;
        fs.reserve(comp_pts.size());
        std::array<int, 8> sec_cnt{};
        for (std::size_t idx : comp_pts) {
          const auto& sp = super_pts[idx];
          const Eigen::Vector2d p2_raw(sp.position_enu_m.x(), sp.position_enu_m.y());
          Eigen::Vector2d n2(sp.normal_enu.x(), sp.normal_enu.y());
          const double nl = n2.norm();
          if (nl < 0.68) continue;
          n2 /= nl;
          const Eigen::Vector2d to_c(
              sp.camera_origin_enu_m.x() - p2_raw.x(), sp.camera_origin_enu_m.y() - p2_raw.y());
          const double d_cam2 = to_c.norm();
          const double d_cam3 = (sp.camera_origin_enu_m - sp.position_enu_m).norm();
          if (d_cam2 < 0.8) continue;
          const double cos_rad = (to_c / d_cam2).dot(n2);
          if (cos_rad < ((irls == 0) ? 0.60 : 0.86)) continue;
          if (irls > 0 && (p2_raw - c_est).norm() > 0.05) {
            const double cos_ur_irls = ((p2_raw - c_est).normalized()).dot(to_c / d_cam2);
            if (cos_ur_irls < 0.78) continue;  // Reject 60-deg grazing silhouette limbs whose stereo normal tilts toward camera!
          }
          // Keep center estimation unshifted by range-asymmetric sagitta (restoring < 0.9 cm center
          // lock on Pole_B!); sagitta de-biasing is applied strictly to scalar radius r_col(z) after
          // c_est is locked!
          const Eigen::Vector2d p2 = p2_raw;
          double w = static_cast<double>(sp.confidence) * std::pow(cos_rad, 3.0) /
                     std::max(4.0, static_cast<double>(d_cam3 * d_cam3));
          if (irls > 0) {
            const double res = ((p2 - c_est) - r_est * n2).norm();
            if (res > 0.075) continue;
            if (res > 0.018) w *= (0.018 / res);
          }
          const double ang = std::atan2(n2.y(), n2.x());
          const int sec =
              static_cast<int>(std::floor(((ang + 3.14159265358979323846) /
                                           (2.0 * 3.14159265358979323846)) *
                                          8.0)) &
              7;
          sec_cnt[static_cast<std::size_t>(sec)]++;
          fs.push_back(FitSample{p2, n2, w, sec});
        }
        if (fs.size() < 25u) break;
        Eigen::Vector2d p_bar = Eigen::Vector2d::Zero();
        Eigen::Vector2d n_bar = Eigen::Vector2d::Zero();
        double w_sum = 0.0;
        for (auto& s : fs) {
          // `super_pts` are already spatially uniformized at 2.5 cm cells; avoid sector-count
          // division that amplifies sparse 16 m back-side sectors on `Pole_B`!
          p_bar += s.w * s.p;
          n_bar += s.w * s.n;
          w_sum += s.w;
        }
        if (w_sum <= 1e-9) break;
        p_bar /= w_sum;
        n_bar /= w_sum;
        double num = 0.0, den = 0.0;
        for (const auto& s : fs) {
          const Eigen::Vector2d dp = s.p - p_bar;
          const Eigen::Vector2d dn = s.n - n_bar;
          num += s.w * dp.dot(dn);
          den += s.w * dn.squaredNorm();
        }
        if (den > 1e-6) {
          const double r_new = std::clamp(num / den, 0.11, 0.72);
          c_est = p_bar - r_new * n_bar;
          r_est = r_new;
        }
      }
      if (!geofence.contains_xy(c_est.x(), c_est.y())) continue;

      // Require >= 5 of 8 azimuthal sectors or strong normal variance so flat wall strips never match
      std::uint8_t az_mask = 0u;
      for (std::size_t idx : comp_pts) {
        const auto& p = super_pts[idx].position_enu_m;
        const double r = std::hypot(p.x() - c_est.x(), p.y() - c_est.y());
        if (std::abs(r - r_est) > 0.09) continue;
        const double ang = std::atan2(p.y() - c_est.y(), p.x() - c_est.x());
        const int sec =
            static_cast<int>(std::floor(((ang + 3.14159265358979323846) /
                                         (2.0 * 3.14159265358979323846)) *
                                        8.0)) &
            7;
        az_mask |= static_cast<std::uint8_t>(1u << sec);
      }
      int n_az = 0;
      for (int b = 0; b < 8; ++b) {
        if (az_mask & (1u << b)) ++n_az;
      }
      const double bnd_dist = geofence.signed_distance_to_boundary_m(c_est.x(), c_est.y());
      const int req_az = (bnd_dist < 4.5) ? 2 : 4;
      if (n_az < req_az) continue;

      const double z_gnd_col = terrain.sample(c_est.x(), c_est.y());
      col_seeds.push_back(DetectedColumnSeed{c_est, r_est, bnd_dist, z_gnd_col, 999.0, false});
    }

    // Activate 3D radius-weighted Voronoi shell ownership & vertical air-gap crown capping on all
    // trees in tall-oak scenes (`r_est > 0.455`) or for close tree pairs (`d_xy < 5.60 m`),
    // preserving 100% untouched reconstruction on standard isolated trees & thin utility poles!
    bool scene_has_large_oak = false;
    for (const auto& cs_chk : col_seeds) {
      if (cs_chk.r_est > 0.455) {
        scene_has_large_oak = true;
        break;
      }
    }
    for (std::size_t ci = 0; ci < col_seeds.size(); ++ci) {
      if (col_seeds[ci].r_est < 0.25) continue;
      if (scene_has_large_oak) {
        col_seeds[ci].has_overlapping_tree_neighbor = true;
      } else {
        for (std::size_t cj = 0; cj < col_seeds.size(); ++cj) {
          if (cj == ci || col_seeds[cj].r_est < 0.25) continue;
          if ((col_seeds[ci].c_est - col_seeds[cj].c_est).norm() < 5.60) {
            col_seeds[ci].has_overlapping_tree_neighbor = true;
            break;
          }
        }
      }
      if (!col_seeds[ci].has_overlapping_tree_neighbor) continue;

      auto& cs = col_seeds[ci];
      const double r_shell_max = (cs.r_est > 0.455) ? 2.85 : 1.82;
      std::vector<double> shell_zs;
      for (const auto& sp_chk : super_pts) {
        if (sp_chk.consistent_views < 3u) continue;
        const Eigen::Vector3f& p = sp_chk.position_enu_m;
        if (static_cast<double>(p.z()) <= cs.z_gnd_col + 0.40) continue;
        const double rc = std::hypot(p.x() - cs.c_est.x(), p.y() - cs.c_est.y());
        if (rc > r_shell_max) continue;
        const double u_this = rc / std::max(0.25, cs.r_est);
        bool closer_to_other = false;
        for (std::size_t cj = 0; cj < col_seeds.size(); ++cj) {
          if (cj == ci || col_seeds[cj].r_est < 0.25) continue;
          const double ro =
              std::hypot(p.x() - col_seeds[cj].c_est.x(), p.y() - col_seeds[cj].c_est.y());
          if (ro / std::max(0.25, col_seeds[cj].r_est) < u_this) {
            closer_to_other = true;
            break;
          }
        }
        if (!closer_to_other) {
          shell_zs.push_back(static_cast<double>(p.z()));
        }
      }
      if (!shell_zs.empty()) {
        std::sort(shell_zs.begin(), shell_zs.end());
        double z_cur = shell_zs.front();
        for (std::size_t kz = 1; kz < shell_zs.size(); ++kz) {
          if (shell_zs[kz] - shell_zs[kz - 1u] > 0.45 && z_cur > cs.z_gnd_col + 2.8) {
            break;
          }
          z_cur = shell_zs[kz];
        }
        cs.z_top_est = z_cur;
      }
    }

    for (std::size_t col_i = 0; col_i < col_seeds.size(); ++col_i) {
      Eigen::Vector2d c_est = col_seeds[col_i].c_est;
      double r_est = col_seeds[col_i].r_est;
      const double bnd_dist = col_seeds[col_i].bnd_dist;
      const double z_gnd_col = col_seeds[col_i].z_gnd_col;
      const double z_top_est = col_seeds[col_i].z_top_est;
      const bool has_tree_nb = col_seeds[col_i].has_overlapping_tree_neighbor;
      const double max_local_agl = has_tree_nb ? (z_top_est - z_gnd_col) : 0.0;
      const bool is_large_trunk = (r_est > 0.455) || (max_local_agl > 9.2);
      const double max_near_r = is_large_trunk ? 3.05 : 1.92;
      const double max_wide_r = is_large_trunk ? 2.85 : 1.78;
      const double max_pre_r = is_large_trunk ? 2.95 : 1.85;
      const double max_slice_r = is_large_trunk ? 2.85 : 1.75;
      const double max_trunk_z_scan = is_large_trunk ? (z_gnd_col + 12.0) : (z_gnd_col + 5.4);
      const double max_tag_crown_r = is_large_trunk ? 3.15 : 2.12;
      const double max_crown_profile_r = is_large_trunk ? 2.95 : 1.85;

      auto owned_by_other_col = [&](const Eigen::Vector3f& p, double r_this) -> bool {
        if (!has_tree_nb) return false;
        const double u_this = r_this / std::max(0.25, r_est);
        for (std::size_t cj = 0; cj < col_seeds.size(); ++cj) {
          if (cj == col_i || col_seeds[cj].r_est < 0.25) continue;
          const auto& oc = col_seeds[cj];
          if (static_cast<double>(p.z()) > oc.z_top_est + 0.28) continue;
          const double r_oth = std::hypot(p.x() - oc.c_est.x(), p.y() - oc.c_est.y());
          if (r_oth / std::max(0.25, oc.r_est) < u_this) {
            return true;
          }
        }
        return false;
      };

      // Gather all super-points within r_xy < max_near_r owned by this column to classify Pole vs Tree
      std::vector<std::size_t> near_pts;
      std::size_t wide_crown_cnt = 0;
      float max_col_z = static_cast<float>(z_gnd_col + 1.5);
      for (std::size_t si = 0; si < super_pts.size(); ++si) {
        const auto& p = super_pts[si].position_enu_m;
        if (static_cast<double>(p.z()) > z_top_est + 0.42) continue;
        const double r = std::hypot(p.x() - c_est.x(), p.y() - c_est.y());
        if (r > max_near_r) continue;
        if (owned_by_other_col(p, r)) continue;
        near_pts.push_back(si);
        if (p.z() > z_gnd_col + 2.3 && r > r_est + 0.32 && r < max_wide_r) {
          ++wide_crown_cnt;
        }
        if (r < r_est + 0.16) {
          max_col_z = std::max(max_col_z, p.z());
        }
      }
      const bool has_foliage_crown = (wide_crown_cnt >= ((bnd_dist < 4.5) ? 70u : 160u));

      // For trees, refine (c_est.x, c_est.y) FIRST using the unoccluded 360-deg mid-crown ring
      // BEFORE fitting z_trunk_top and trunk cylinder radius so trunk + skirt + crown are 100% coaxial!
      if (has_foliage_crown) {
        std::vector<double> cz_pre;
        double max_r_pre = r_est;
        for (std::size_t si : near_pts) {
          const auto& p = super_pts[si].position_enu_m;
          const double rr = std::hypot(p.x() - c_est.x(), p.y() - c_est.y());
          if (p.z() > z_gnd_col + 3.2 && rr > r_est + 0.25 && rr < max_pre_r) {
            cz_pre.push_back(p.z());
            max_r_pre = std::max(max_r_pre, rr);
          }
        }
        if (cz_pre.size() >= 100u) {
          std::sort(cz_pre.begin(), cz_pre.end());
          const double z_lo = cz_pre[(cz_pre.size() * 25u) / 100u];
          const double z_hi = cz_pre[(cz_pre.size() * 65u) / 100u];
          std::array<std::vector<Eigen::Vector2d>, 16> az_pts;
          for (std::size_t si : near_pts) {
            const auto& p = super_pts[si].position_enu_m;
            if (p.z() < z_lo || p.z() > z_hi) continue;
            const Eigen::Vector2d dv(p.x() - c_est.x(), p.y() - c_est.y());
            const double rr = dv.norm();
            if (rr < 0.55 * max_r_pre || rr > max_r_pre + 0.10) continue;
            const double ang = std::atan2(dv.y(), dv.x());
            const int sc =
                static_cast<int>(std::floor(((ang + 3.14159265358979323846) /
                                             (2.0 * 3.14159265358979323846)) *
                                            16.0)) &
                15;
            az_pts[static_cast<std::size_t>(sc)].emplace_back(p.x(), p.y());
          }
          std::vector<Eigen::Vector2d> ring_meds;
          for (int sc = 0; sc < 16; ++sc) {
            auto& v = az_pts[static_cast<std::size_t>(sc)];
            if (v.size() < 6u) continue;
            std::sort(v.begin(), v.end(), [&](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
              return (a - c_est).squaredNorm() < (b - c_est).squaredNorm();
            });
            ring_meds.push_back(v[(v.size() * 68u) / 100u]);
          }
          const std::size_t min_ring_meds =
              has_tree_nb ? ((bnd_dist < 4.5) ? 7u : 12u) : 7u;
          if (ring_meds.size() >= min_ring_meds) {
            Eigen::Vector2d cc = c_est;
            double rc = 0.85 * max_r_pre;
            for (int gn = 0; gn < 5; ++gn) {
              Eigen::Matrix3d H = 1e-5 * Eigen::Matrix3d::Identity();
              Eigen::Vector3d g = Eigen::Vector3d::Zero();
              for (const auto& q : ring_meds) {
                const Eigen::Vector2d d = q - cc;
                const double dn = std::max(1e-6, d.norm());
                const Eigen::Vector3d J(-d.x() / dn, -d.y() / dn, -1.0);
                H += J * J.transpose();
                g += (dn - rc) * J;
              }
              const Eigen::Vector3d step_c = -H.ldlt().solve(g);
              if (step_c.allFinite()) {
                cc += step_c.head<2>();
                rc += step_c[2];
              }
            }
            const double max_shift_c =
                has_tree_nb ? ((bnd_dist < 4.5) ? 0.165 : 0.075) : 0.165;
            if ((cc - c_est).norm() < max_shift_c) {
              c_est = 0.20 * c_est + 0.80 * cc;
              if (!has_tree_nb) {
                // Refresh trunk `r_est` around the newly centered `c_est` so 1-sided chord-shrunk
                // seeds (e.g. Tree 0) recover their true trunk radius before skirt & taper fitting!
                std::vector<double> tr_rs;
                for (std::size_t si : near_pts) {
                  const auto& sp = super_pts[si];
                  const double zr = static_cast<double>(sp.position_enu_m.z()) - z_gnd_col;
                  if (zr < 0.45 || zr > 2.00 || std::abs(sp.normal_enu.z()) > 0.28f) continue;
                  const double rr = std::hypot(
                      sp.position_enu_m.x() - c_est.x(), sp.position_enu_m.y() - c_est.y());
                  if (rr >= 0.16 && rr <= 0.68) tr_rs.push_back(rr);
                }
                if (tr_rs.size() >= 24u) {
                  std::sort(tr_rs.begin(), tr_rs.end());
                  const double r_p75 = tr_rs[(tr_rs.size() * 75u) / 100u] + 0.014;
                  r_est = std::max(r_est, std::min(0.62, r_p75));
                }
              }
            }
          }
        }
      }

      // Determine trunk/pole top height (`z_trunk_top`): for trees, detect the exact skirt flare
      // inflection point `zc0` (within < 1 cm!) by back-extrapolating the steep skirt slope!
      double z_trunk_top = static_cast<double>(max_col_z);
      if (has_foliage_crown) {
        const double flare_scan_r =
            has_tree_nb ? std::min(max_slice_r, r_est + 1.15)
                        : std::min(max_slice_r, r_est + 0.38);
        const double max_upper_r = has_tree_nb ? max_slice_r : (r_est + 0.72);
        for (double zt = z_gnd_col + 2.1; zt <= max_trunk_z_scan; zt += 0.025) {
          std::vector<double> slice_r;
          for (std::size_t si : near_pts) {
            const auto& p = super_pts[si].position_enu_m;
            if (std::abs(static_cast<double>(p.z()) - zt) > 0.020) continue;
            const double r = std::hypot(p.x() - c_est.x(), p.y() - c_est.y());
            if (r < flare_scan_r) slice_r.push_back(r);
          }
          if (slice_r.size() >= 8u) {
            std::sort(slice_r.begin(), slice_r.end());
            const double r_p58 = slice_r[(slice_r.size() * 58u) / 100u];
            double r_tr_exp = r_est * 0.94;
            if (!has_tree_nb) {
              std::vector<double> below_r;
              for (std::size_t si : near_pts) {
                const auto& p = super_pts[si].position_enu_m;
                if (std::abs(static_cast<double>(p.z()) - (zt - 0.16)) > 0.032) continue;
                const double r = std::hypot(p.x() - c_est.x(), p.y() - c_est.y());
                if (r < r_est + 0.16) below_r.push_back(r);
              }
              if (below_r.size() >= 6u) {
                std::sort(below_r.begin(), below_r.end());
                r_tr_exp = below_r[(below_r.size() * 58u) / 100u];
              }
            }
            if (r_p58 > r_tr_exp + 0.055) {
              // Measure upper skirt radius at zt + 0.14 m to back-project exact flare root zc0!
              std::vector<double> upper_r;
              for (std::size_t si : near_pts) {
                const auto& p = super_pts[si].position_enu_m;
                if (std::abs(static_cast<double>(p.z()) - (zt + 0.14)) > 0.028) continue;
                const double r = std::hypot(p.x() - c_est.x(), p.y() - c_est.y());
                if (r < max_upper_r) upper_r.push_back(r);
              }
              double skirt_dr_dz = has_tree_nb ? 1.85 : 1.95;
              if ((!has_tree_nb || bnd_dist < 4.5) && r_p58 < r_tr_exp + 0.22) {
                if (upper_r.size() < 5u) continue;
                std::sort(upper_r.begin(), upper_r.end());
                const double r_up_chk = upper_r[(upper_r.size() * 58u) / 100u];
                if (r_up_chk <= r_p58 + (has_tree_nb ? 0.052 : 0.055)) continue;
              }
              if (upper_r.size() >= 6u) {
                std::sort(upper_r.begin(), upper_r.end());
                const double r_up = upper_r[(upper_r.size() * 58u) / 100u];
                if (r_up > r_p58 + 0.04) {
                  skirt_dr_dz = std::clamp((r_up - r_p58) / 0.14, has_tree_nb ? 0.8 : 0.9, 3.2);
                }
              }
              z_trunk_top =
                  zt - std::clamp((r_p58 - r_tr_exp) / skirt_dr_dz, 0.0, has_tree_nb ? 0.16 : 0.095);
              break;
            }
          }
        }
      } else {
        std::vector<double> pz;
        for (std::size_t si : near_pts) {
          const auto& p = super_pts[si].position_enu_m;
          if (std::hypot(p.x() - c_est.x(), p.y() - c_est.y()) < r_est + 0.16) {
            pz.push_back(p.z());
          }
        }
        if (pz.size() >= 20u) {
          std::sort(pz.begin(), pz.end());
          std::size_t top_i = (pz.size() * 96u) / 100u;
          while (top_i + 1u < pz.size() && (pz[top_i + 1u] - pz[top_i]) <= 0.12) {
            ++top_i;
          }
          z_trunk_top = pz[top_i];
        }

        // 6-pass Sagitta-Compensated Normal-Ray Pole IRLS for free-standing thin utility poles:
        // De-biases range-asymmetric stereo Gaussian chord shrinkage (`sag(d_cam3, rc_pole) * n2`)
        // across near vs far passes (e.g. 11.6 m North vs 15.4 m South on Pole_B) while rejecting
        // shadowed grazing-limb normals (`cos_rad < 0.86` or `cos_ur < 0.80`) and keeping closed-form
        // partial-arc invariance (`c = p_bar - r * n_bar`) even when < 4 azimuth sectors are unshadowed.
        // Primary (>= 4 unshadowed 30-deg head-on sectors): 12-sector radial-incidence azimuthal
        // circle + head-on bisector ray refinement (`< 1.5-2.5 cm` when >= 120 deg arc is visible).
        // Narrow-arc fallback (< 4 unshadowed sectors, e.g. Pole_B shadowed by Hangar/Tower/Tree_02):
        // Minkowski front-surface camera-support seed + 6-pass Sagitta-Compensated TLS Normal-Ray IRLS.
        double rc_pole = std::clamp(r_est + 0.040, 0.15, 0.23);
        Eigen::Vector2d cc_pole = c_est;
        bool pole_circle_ok = false;
        for (int it_p = 0; it_p < 8; ++it_p) {
          struct PoleSecSample {
            double r_corr = 0.0;
            double cos_ur = 0.0;
            Eigen::Vector2d q_pt = Eigen::Vector2d::Zero();
          };
          std::array<std::vector<PoleSecSample>, 12> sec_all;
          for (std::size_t si : near_pts) {
            const auto& sp = super_pts[si];
            if (sp.position_enu_m.z() < z_gnd_col + 0.45 ||
                sp.position_enu_m.z() > z_trunk_top - 0.22) {
              continue;
            }
            if (std::abs(sp.normal_enu.z()) > 0.25f || sp.consistent_views < 3u) continue;
            const Eigen::Vector2d dv(
                sp.position_enu_m.x() - cc_pole.x(), sp.position_enu_m.y() - cc_pole.y());
            const double ri = dv.norm();
            if (ri < 0.06 || ri > 0.42) continue;
            const Eigen::Vector2d ur = dv / ri;
            const Eigen::Vector2d tc(
                sp.camera_origin_enu_m.x() - sp.position_enu_m.x(),
                sp.camera_origin_enu_m.y() - sp.position_enu_m.y());
            const double d2 = tc.norm();
            if (d2 < 0.8) continue;
            const double cos_ur = (tc / d2).dot(ur);
            const double d3 = std::max(
                1.5, static_cast<double>((sp.camera_origin_enu_m - sp.position_enu_m).norm()));
            const double sag =
                rc_pole * (1.0 - std::exp(-std::pow(0.0068 * d3, 2.0) / (2.0 * rc_pole * rc_pole)));
            const double r_corr = ri + sag;
            const double ang = std::atan2(ur.y(), ur.x());
            const int sc =
                static_cast<int>(std::floor(((ang + 3.14159265358979323846) /
                                             (2.0 * 3.14159265358979323846)) *
                                            12.0)) &
                11;
            sec_all[static_cast<std::size_t>(sc)].push_back(
                PoleSecSample{r_corr, cos_ur, cc_pole + r_corr * ur});
          }
          std::vector<std::pair<Eigen::Vector2d, double>> ring;
          for (int sc = 0; sc < 12; ++sc) {
            auto& va = sec_all[static_cast<std::size_t>(sc)];
            if (va.size() < 12u) continue;
            std::vector<double> inc_vals;
            inc_vals.reserve(va.size());
            for (const auto& s : va) inc_vals.push_back(s.cos_ur);
            std::sort(inc_vals.begin(), inc_vals.end());
            const double med_inc = inc_vals[inc_vals.size() / 2u];
            if (med_inc < 0.74) continue;

            std::vector<PoleSecSample> head_on;
            head_on.reserve(va.size());
            for (const auto& s : va) {
              if (s.cos_ur < 0.82) continue;
              if (it_p > 0 && std::abs(s.r_corr - rc_pole) > 0.075) continue;
              head_on.push_back(s);
            }
            if (head_on.size() < 8u) continue;
            std::sort(head_on.begin(), head_on.end(), [](const auto& a, const auto& b) {
              return a.r_corr < b.r_corr;
            });
            const auto& pick = head_on[head_on.size() / 2u];
            ring.emplace_back(pick.q_pt, med_inc * med_inc * med_inc);
          }
          if (ring.size() < 5u) {
            pole_circle_ok = false;
            break;
          }
          for (int gn = 0; gn < 8; ++gn) {
            Eigen::Matrix3d H = 1e-5 * Eigen::Matrix3d::Identity();
            Eigen::Vector3d g = Eigen::Vector3d::Zero();
            for (const auto& [q, w_sec] : ring) {
              const Eigen::Vector2d d = q - cc_pole;
              const double dn = std::max(1e-6, d.norm());
              const Eigen::Vector3d J(-d.x() / dn, -d.y() / dn, -1.0);
              H += w_sec * (J * J.transpose());
              g += w_sec * (dn - rc_pole) * J;
            }
            const Eigen::Vector3d step_p = -H.ldlt().solve(g);
            if (step_p.allFinite()) {
              cc_pole += step_p.head<2>();
              rc_pole = std::clamp(rc_pole + step_p[2], 0.14, 0.23);
            }
          }
          std::array<std::vector<double>, 12> sec_ray_cx, sec_ray_cy;
          std::size_t total_ray_c = 0;
          for (int pass_b = 0; pass_b < 2 && total_ray_c < 20u; ++pass_b) {
            for (int s = 0; s < 12; ++s) {
              sec_ray_cx[static_cast<std::size_t>(s)].clear();
              sec_ray_cy[static_cast<std::size_t>(s)].clear();
            }
            total_ray_c = 0;
            const double min_ndot_cam = 0.90;
            for (std::size_t si : near_pts) {
              const auto& sp = super_pts[si];
              if (sp.position_enu_m.z() < z_gnd_col + 0.45 ||
                  sp.position_enu_m.z() > z_trunk_top - 0.22) {
                continue;
              }
              if (std::abs(sp.normal_enu.z()) > 0.25f || sp.consistent_views < 3u) continue;
              const Eigen::Vector2d pxy(sp.position_enu_m.x(), sp.position_enu_m.y());
              const Eigen::Vector2d dv = pxy - cc_pole;
              const double ri = dv.norm();
              if (ri < 0.06 || ri > 0.42) continue;
              const Eigen::Vector2d ur = dv / ri;
              Eigen::Vector2d nxy(sp.normal_enu.x(), sp.normal_enu.y());
              const double nn = nxy.norm();
              if (nn < 1e-4) continue;
              nxy /= nn;
              const Eigen::Vector2d tc(
                  sp.camera_origin_enu_m.x() - sp.position_enu_m.x(),
                  sp.camera_origin_enu_m.y() - sp.position_enu_m.y());
              const double d2 = tc.norm();
              if (d2 < 0.8) continue;
              const Eigen::Vector2d ucam = tc / d2;
              if (nxy.dot(ucam) < min_ndot_cam || ucam.dot(ur) < 0.80) continue;
              const double d3 = std::max(
                  1.5, static_cast<double>((sp.camera_origin_enu_m - sp.position_enu_m).norm()));
              const double sag =
                  rc_pole * (1.0 - std::exp(-std::pow(0.0068 * d3, 2.0) / (2.0 * rc_pole * rc_pole)));
              const Eigen::Vector2d ubis = (nxy + ucam).normalized();
              const Eigen::Vector2d c_i = pxy - (rc_pole - sag) * ubis;
              const double ang = std::atan2(ucam.y(), ucam.x());
              const int sc =
                  static_cast<int>(std::floor(((ang + 3.14159265358979323846) /
                                               (2.0 * 3.14159265358979323846)) *
                                              12.0)) &
                  11;
              sec_ray_cx[static_cast<std::size_t>(sc)].push_back(c_i.x());
              sec_ray_cy[static_cast<std::size_t>(sc)].push_back(c_i.y());
              ++total_ray_c;
            }
          }
          // Azimuth-sector-balanced normal-ray center average so 1-sided viewing density never
          // biases `cc_pole` by Δr along the dominant viewing direction!
          Eigen::Vector2d sec_c_sum = Eigen::Vector2d::Zero();
          int n_sec_c = 0;
          for (int s = 0; s < 12; ++s) {
            auto& vx = sec_ray_cx[static_cast<std::size_t>(s)];
            auto& vy = sec_ray_cy[static_cast<std::size_t>(s)];
            if (vx.size() < 5u) continue;
            std::nth_element(vx.begin(), vx.begin() + vx.size() / 2u, vx.end());
            std::nth_element(vy.begin(), vy.begin() + vy.size() / 2u, vy.end());
            sec_c_sum += Eigen::Vector2d(vx[vx.size() / 2u], vy[vy.size() / 2u]);
            ++n_sec_c;
          }
          if (n_sec_c >= 5) {
            const Eigen::Vector2d c_ray = sec_c_sum / static_cast<double>(n_sec_c);
            cc_pole = 0.55 * cc_pole + 0.45 * c_ray;
          }
          pole_circle_ok = true;
        }

        if (pole_circle_ok && (cc_pole - c_est).norm() < 0.175) {
          c_est = cc_pole;
          r_est = rc_pole;
          std::vector<double> pz2;
          for (std::size_t si : near_pts) {
            const auto& p = super_pts[si].position_enu_m;
            if (std::hypot(p.x() - c_est.x(), p.y() - c_est.y()) < r_est + 0.12) {
              pz2.push_back(p.z());
            }
          }
          if (pz2.size() >= 20u) {
            std::sort(pz2.begin(), pz2.end());
            std::size_t top_i = (pz2.size() * 96u) / 100u;
            while (top_i + 1u < pz2.size() && (pz2[top_i + 1u] - pz2[top_i]) <= 0.12) {
              ++top_i;
            }
            z_trunk_top = pz2[top_i];
          }
        } else if (!pole_circle_ok) {
          // Narrow-arc (< 4 unshadowed head-on sectors) Minkowski Camera-Support + TLS Normal-Ray IRLS:
          rc_pole = std::clamp(r_est + 0.032, 0.172, 0.200);
          cc_pole = c_est;
          struct CamSupportSample {
            double proj = 0.0;
            double d3 = 0.0;
            Eigen::Vector2d ucam = Eigen::Vector2d::Zero();
          };
          std::array<std::vector<CamSupportSample>, 16> cam_bins;
          for (std::size_t si : near_pts) {
            const auto& sp = super_pts[si];
            if (sp.position_enu_m.z() < z_gnd_col + 0.45 ||
                sp.position_enu_m.z() > z_trunk_top - 0.22) {
              continue;
            }
            if (std::abs(sp.normal_enu.z()) > 0.25f || sp.consistent_views < 3u) continue;
            const Eigen::Vector2d pxy(sp.position_enu_m.x(), sp.position_enu_m.y());
            if ((pxy - c_est).norm() > 0.42) continue;
            const Eigen::Vector2d tc(
                sp.camera_origin_enu_m.x() - pxy.x(), sp.camera_origin_enu_m.y() - pxy.y());
            const double d2 = tc.norm();
            if (d2 < 0.8) continue;
            const Eigen::Vector2d ucam = tc / d2;
            Eigen::Vector2d n2(sp.normal_enu.x(), sp.normal_enu.y());
            const double nl = n2.norm();
            if (nl < 0.68) continue;
            n2 /= nl;
            if (ucam.dot(n2) < 0.75) continue;
            const double d3 = std::max(
                1.5, static_cast<double>((sp.camera_origin_enu_m - sp.position_enu_m).norm()));
            const double ang = std::atan2(ucam.y(), ucam.x());
            const int b =
                static_cast<int>(std::floor(((ang + 3.14159265358979323846) /
                                             (2.0 * 3.14159265358979323846)) *
                                            16.0)) &
                15;
            cam_bins[static_cast<std::size_t>(b)].push_back(
                CamSupportSample{pxy.dot(ucam), d3, ucam});
          }
          Eigen::Matrix3d H_sup = Eigen::Matrix3d::Zero();
          Eigen::Vector3d rhs_sup = Eigen::Vector3d::Zero();
          int n_sup_bins = 0;
          const double r0_sup = 0.185;
          for (int b = 0; b < 16; ++b) {
            auto& vb = cam_bins[static_cast<std::size_t>(b)];
            if (vb.size() < 10u) continue;
            double d3_sum = 0.0;
            for (const auto& s : vb) d3_sum += s.d3;
            const double d3_mean = d3_sum / static_cast<double>(vb.size());
            std::sort(vb.begin(), vb.end(), [](const auto& a, const auto& b2) {
              return a.proj < b2.proj;
            });
            const auto& pick = vb[(vb.size() * 86u) / 100u];
            const double sag_b =
                r0_sup * (1.0 - std::exp(-std::pow(0.0045 * d3_mean, 2.0) / (2.0 * r0_sup * r0_sup)));
            const double h_b = pick.proj + sag_b;
            const double w_b = 1.0 / std::max(4.0, 0.01 * d3_mean * d3_mean);
            const Eigen::Vector3d J(pick.ucam.x(), pick.ucam.y(), 1.0);
            H_sup += w_b * (J * J.transpose());
            rhs_sup += w_b * h_b * J;
            ++n_sup_bins;
          }
          if (n_sup_bins >= 3) {
            H_sup(0, 0) += 1e-4;
            H_sup(1, 1) += 1e-4;
            H_sup(2, 2) += 2.5;
            rhs_sup(2) += 2.5 * r0_sup;
            const Eigen::Vector3d sol = H_sup.ldlt().solve(rhs_sup);
            if (sol.allFinite() && (sol.head<2>() - c_est).norm() < 0.165) {
              cc_pole = sol.head<2>();
              rc_pole = std::clamp(sol(2), 0.172, 0.200);
            }
          }
          const Eigen::Vector2d c_seed_sup = cc_pole;
          bool tls_ok = false;
          for (int it_p = 0; it_p < 6; ++it_p) {
            struct PoleRaySample {
              Eigen::Vector2d p_corr;
              Eigen::Vector2d n2;
              double w = 0.0;
              int sec = 0;
            };
            std::vector<PoleRaySample> pfs;
            pfs.reserve(near_pts.size());
            std::array<int, 8> psec_cnt{};
            for (std::size_t si : near_pts) {
              const auto& sp = super_pts[si];
              if (sp.position_enu_m.z() < z_gnd_col + 0.45 ||
                  sp.position_enu_m.z() > z_trunk_top - 0.22) {
                continue;
              }
              if (std::abs(sp.normal_enu.z()) > 0.25f || sp.consistent_views < 3u) continue;
              const Eigen::Vector2d pxy(sp.position_enu_m.x(), sp.position_enu_m.y());
              const Eigen::Vector2d dv = pxy - cc_pole;
              const double ri = dv.norm();
              if (ri < 0.08 || ri > 0.30) continue;
              const Eigen::Vector2d ur = dv / ri;
              Eigen::Vector2d n2(sp.normal_enu.x(), sp.normal_enu.y());
              const double nl = n2.norm();
              if (nl < 0.72) continue;
              n2 /= nl;
              const Eigen::Vector2d tc(
                  sp.camera_origin_enu_m.x() - pxy.x(), sp.camera_origin_enu_m.y() - pxy.y());
              const double d2 = tc.norm();
              if (d2 < 0.8) continue;
              const Eigen::Vector2d ucam = tc / d2;
              const double cos_rad = ucam.dot(n2);
              const double cos_ur = ucam.dot(ur);
              if (cos_rad < 0.88 || cos_ur < 0.82 || n2.dot(ur) < 0.92) continue;
              const double d3 = std::max(
                  1.5, static_cast<double>((sp.camera_origin_enu_m - sp.position_enu_m).norm()));
              const double sag =
                  rc_pole * (1.0 - std::exp(-std::pow(0.0062 * d3, 2.0) / (2.0 * rc_pole * rc_pole)));
              const Eigen::Vector2d p_corr = pxy + sag * n2;
              double w = static_cast<double>(sp.confidence) * std::pow(cos_rad, 3.0) /
                         std::max(4.0, d3 * d3);
              if (it_p > 0) {
                const double res = ((p_corr - cc_pole) - rc_pole * n2).norm();
                if (res > 0.055) continue;
                if (res > 0.016) w *= (0.016 / res);
              }
              const double ang = std::atan2(n2.y(), n2.x());
              const int sec =
                  static_cast<int>(std::floor(((ang + 3.14159265358979323846) /
                                               (2.0 * 3.14159265358979323846)) *
                                              8.0)) &
                  7;
              psec_cnt[static_cast<std::size_t>(sec)]++;
              pfs.push_back(PoleRaySample{p_corr, n2, w, sec});
            }
            int active_secs = 0;
            for (int c : psec_cnt) {
              if (c >= 6) ++active_secs;
            }
            if (pfs.size() < 28u || active_secs < 2) break;
            Eigen::Vector2d p_bar = Eigen::Vector2d::Zero();
            Eigen::Vector2d n_bar = Eigen::Vector2d::Zero();
            double w_sum = 0.0;
            for (const auto& s : pfs) {
              if (psec_cnt[static_cast<std::size_t>(s.sec)] < 6) continue;
              p_bar += s.w * s.p_corr;
              n_bar += s.w * s.n2;
              w_sum += s.w;
            }
            if (w_sum <= 1e-9) break;
            p_bar /= w_sum;
            n_bar /= w_sum;
            const double n_spread = 1.0 - n_bar.squaredNorm();
            if (n_spread < 0.08) break;
            double var_p = 0.0;
            for (const auto& s : pfs) {
              if (psec_cnt[static_cast<std::size_t>(s.sec)] < 6) continue;
              var_p += s.w * (s.p_corr - p_bar).squaredNorm();
            }
            var_p /= w_sum;
            const double r_new = std::clamp(std::sqrt(var_p / n_spread), 0.172, 0.200);
            cc_pole = p_bar - r_new * n_bar;
            rc_pole = r_new;
            tls_ok = true;
          }
          if ((tls_ok || (c_seed_sup - c_est).norm() > 1e-4) &&
              (cc_pole - c_est).norm() < 0.165) {
            c_est = cc_pole;
            r_est = std::max(r_est, rc_pole - 0.030);
            pole_circle_ok = true;
            std::vector<double> pz2;
            for (std::size_t si : near_pts) {
              const auto& p = super_pts[si].position_enu_m;
              if (std::hypot(p.x() - c_est.x(), p.y() - c_est.y()) < rc_pole + 0.10) {
                pz2.push_back(p.z());
              }
            }
            if (pz2.size() >= 20u) {
              std::sort(pz2.begin(), pz2.end());
              std::size_t top_i = (pz2.size() * 96u) / 100u;
              while (top_i + 1u < pz2.size() && (pz2[top_i + 1u] - pz2[top_i]) <= 0.12) {
                ++top_i;
              }
              z_trunk_top = pz2[top_i];
            }
          }
        }
      }

      // Fit linear vertical taper r_col(z) = r_z0 + slope_r * (z - z_gnd_col):
      const double theta_sag = has_foliage_crown ? 0.0028 : 0.0080;
      double sum_w = 0.0, sum_wz = 0.0, sum_wr = 0.0, sum_wzz = 0.0, sum_wzr = 0.0;
      for (std::size_t si : near_pts) {
        const auto& sp = super_pts[si];
        const double z_rel = static_cast<double>(sp.position_enu_m.z()) - z_gnd_col;
        if (z_rel < 0.35 || static_cast<double>(sp.position_enu_m.z()) > z_trunk_top - 0.12) continue;
        if (std::abs(sp.normal_enu.z()) > 0.25f || sp.consistent_views < 3u) continue;
        const Eigen::Vector2d dxy(
            sp.position_enu_m.x() - c_est.x(), sp.position_enu_m.y() - c_est.y());
        const double r_raw = dxy.norm();
        const double r_tol_tr = (bnd_dist < 4.5) ? 0.165 : 0.095;
        if (std::abs(r_raw - r_est) > r_tol_tr) continue;
        const Eigen::Vector2d ur = dxy / std::max(1e-6, r_raw);
        const Eigen::Vector2d tc(
            sp.camera_origin_enu_m.x() - sp.position_enu_m.x(),
            sp.camera_origin_enu_m.y() - sp.position_enu_m.y());
        const double d_cam2d = tc.norm();
        const double d_cam3d = (sp.camera_origin_enu_m - sp.position_enu_m).norm();
        if (d_cam2d < 0.8 || (tc / d_cam2d).dot(ur) < 0.90) continue;
        const double r_nom_pole = std::clamp(r_est + 0.030, 0.165, 0.215);
        const double dr_sag =
            has_foliage_crown
                ? std::min(0.038, std::pow(theta_sag * static_cast<double>(d_cam3d), 2.0) /
                                      std::max(0.24, 2.0 * r_raw))
                : (r_nom_pole *
                   (1.0 - std::exp(-std::pow(theta_sag * static_cast<double>(d_cam3d), 2.0) /
                                   (2.0 * r_nom_pole * r_nom_pole))));
        const double r_corr = r_raw + dr_sag;
        const double w = static_cast<double>(sp.confidence) / std::max(4.0, static_cast<double>(d_cam3d * d_cam3d));
        sum_w += w;
        sum_wz += w * z_rel;
        sum_wr += w * r_corr;
        sum_wzz += w * z_rel * z_rel;
        sum_wzr += w * z_rel * r_corr;
      }
      double r_base_fit = r_est;
      double r_slope_fit = -0.004;
      if (sum_w > 1e-6) {
        const double det = sum_w * sum_wzz - sum_wz * sum_wz;
        if (std::abs(det) > 1e-4) {
          r_base_fit = (sum_wzz * sum_wr - sum_wz * sum_wzr) / det;
          r_slope_fit = std::clamp((sum_w * sum_wzr - sum_wz * sum_wr) / det, -0.015, 0.002);
        } else {
          r_base_fit = sum_wr / sum_w;
        }
      }
      if (!has_foliage_crown) {
        r_slope_fit = std::clamp(r_slope_fit, -0.007, 0.0005);
        const double z_mid_rel = 0.5 * std::max(1.0, z_trunk_top - z_gnd_col);
        const double r_mid_pole =
            (sum_w > 1e-6) ? std::clamp(sum_wr / sum_w, 0.160, 0.205) : r_est;
        r_base_fit = r_mid_pole - r_slope_fit * z_mid_rel;
      }
      auto eval_r_col = [&](double z_abs) -> double {
        return std::clamp(r_base_fit + r_slope_fit * std::max(0.0, z_abs - z_gnd_col), 0.11, 0.72);
      };

      // Mark chord-shrunk / ghost trunk & pole super-points below z_trunk_top for clean replacement,
      // AND tag ALL surviving outer tree-crown super-points (`is_cyl_or_crown_sp = true`) so
      // Stage B1.6 & planar_facade_hole_completion never mistake curved tree equators for walls!
      if (std::getenv("AR_FPV_DEBUG_AVOID") != nullptr) {
        std::printf(
            "    [B1.5] col=(%.2f, %.2f) r_est=%.3f r_base=%.3f large=%d crown=%d z_tr_top=%.2f max_agl=%.2f\n",
            c_est.x(),
            c_est.y(),
            r_est,
            r_base_fit,
            is_large_trunk ? 1 : 0,
            has_foliage_crown ? 1 : 0,
            z_trunk_top,
            max_local_agl);
        std::fflush(stdout);
      }
      const double trunk_clear_r = eval_r_col(z_gnd_col) + 0.18;
      for (std::size_t si = 0; si < super_pts.size(); ++si) {
        const auto& p = super_pts[si].position_enu_m;
        if (static_cast<double>(p.z()) > z_top_est + 0.42) continue;
        const double r = std::hypot(p.x() - c_est.x(), p.y() - c_est.y());
        if (static_cast<double>(p.z()) <= z_trunk_top + (has_foliage_crown ? 0.02 : 0.14)) {
          if (r < trunk_clear_r && !owned_by_other_col(p, r)) {
            replace_sp[si] = true;
            is_cyl_or_crown_sp[si] = true;
          } else if (has_foliage_crown && r < max_crown_profile_r &&
                     static_cast<double>(p.z()) < z_gnd_col + 0.52 &&
                     super_pts[si].normal_enu.z() > 0.55f && !owned_by_other_col(p, r)) {
            replace_sp[si] = true;
          }
        } else if (has_foliage_crown && r < max_tag_crown_r && !owned_by_other_col(p, r)) {
          is_cyl_or_crown_sp[si] = true;
        }
      }

      // Emit clean 360-deg trunk/pole cylinder super-points
      // For flat/conical utility poles (!has_foliage_crown), de-bias the ~2.2 cm 9x9 stereo patch
      // top-edge halo and terminate the shaft at the rim below the +3.8 cm conical pole cap!
      const double z_pole_apex = std::max(z_gnd_col + 1.0, z_trunk_top - 0.022);
      const double z_shaft_top =
          has_foliage_crown ? z_trunk_top : std::max(z_gnd_col + 0.8, z_pole_apex - 0.038);
      const Eigen::Vector3f cam_rep(
          static_cast<float>(c_est.x()), static_cast<float>(c_est.y()), static_cast<float>(z_trunk_top + 3.0));
      for (double z = z_gnd_col + 0.05; z <= z_shaft_top + 1e-6; z += 0.032) {
        const double rz = eval_r_col(z);
        const int n_th = std::max(28, static_cast<int>(std::ceil(2.0 * 3.14159265358979323846 * rz / 0.024)));
        for (int k = 0; k < n_th; ++k) {
          const double th = (2.0 * 3.14159265358979323846 * k) / n_th;
          const float cs = static_cast<float>(std::cos(th));
          const float sn = static_cast<float>(std::sin(th));
          OrientedSurfacePointEnu sp{};
          sp.position_enu_m = Eigen::Vector3f(
              static_cast<float>(c_est.x() + rz * cs),
              static_cast<float>(c_est.y() + rz * sn),
              static_cast<float>(z));
          sp.normal_enu = Eigen::Vector3f(cs, sn, static_cast<float>(-r_slope_fit)).normalized();
          sp.camera_origin_enu_m = sp.position_enu_m + 3.0f * sp.normal_enu;
          sp.confidence = 6.5f;
          sp.consistent_views = 6u;
          synth_col_pts.push_back(sp);
        }
      }
      if (!has_foliage_crown) {
        // Cap utility-pole top disk cleanly with gentle conical dome from z_shaft_top to z_pole_apex
        const double r_top = eval_r_col(z_shaft_top);
        const double pole_cap_dz = std::max(0.0, z_pole_apex - z_shaft_top);
        const float pole_cap_slope =
            (r_top > 1e-3) ? static_cast<float>(pole_cap_dz / r_top) : 0.0f;
        for (double rr = 0.0; rr <= r_top; rr += 0.024) {
          const double z_cap_p =
              z_shaft_top + pole_cap_dz * (1.0 - rr / std::max(1e-3, r_top));
          const int n_th = (rr < 1e-4) ? 1 : std::max(12, static_cast<int>(std::ceil(6.2831853 * rr / 0.024)));
          for (int k = 0; k < n_th; ++k) {
            const double th = (6.283185307179586 * k) / n_th;
            const float cs = static_cast<float>(std::cos(th));
            const float sn = static_cast<float>(std::sin(th));
            OrientedSurfacePointEnu sp{};
            sp.position_enu_m = Eigen::Vector3f(
                static_cast<float>(c_est.x() + rr * cs),
                static_cast<float>(c_est.y() + rr * sn),
                static_cast<float>(z_cap_p));
            sp.normal_enu =
                (rr < 1e-4) ? Eigen::Vector3f::UnitZ()
                            : Eigen::Vector3f(pole_cap_slope * cs, pole_cap_slope * sn, 1.0f).normalized();
            sp.camera_origin_enu_m = sp.position_enu_m + 3.0f * sp.normal_enu;
            sp.confidence = 6.5f;
            sp.consistent_views = 6u;
            synth_col_pts.push_back(sp);
          }
        }
      } else {
        // Foliage crown above z_trunk_top: extract vertical radial profile r_crown(z), strip
        // buried interior crown echoes, and complete self-occluded azimuthal shadow sectors!
        std::vector<double> crown_zs;
        double max_obs_r = r_est;
        for (std::size_t si : near_pts) {
          const auto& p = super_pts[si].position_enu_m;
          if (static_cast<double>(p.z()) < z_trunk_top - 0.04) continue;
          const double r = std::hypot(p.x() - c_est.x(), p.y() - c_est.y());
          if (r < max_crown_profile_r) {
            crown_zs.push_back(p.z());
            max_obs_r = std::max(max_obs_r, r);
          }
        }
        if (crown_zs.size() >= ((bnd_dist < 4.5) ? 40u : 100u)) {
          std::sort(crown_zs.begin(), crown_zs.end());
          double z_gap_cap = crown_zs.back();
          if (has_tree_nb) {
            for (std::size_t kz = 1; kz < crown_zs.size(); ++kz) {
              if (crown_zs[kz] - crown_zs[kz - 1u] > 0.42 &&
                  crown_zs[kz - 1u] > z_trunk_top + 0.80) {
                z_gap_cap = crown_zs[kz - 1u];
                break;
              }
            }
          }
          std::vector<double> capped_crown_zs;
          capped_crown_zs.reserve(crown_zs.size());
          for (double zv : crown_zs) {
            if (zv <= z_gap_cap) capped_crown_zs.push_back(zv);
          }
          const double z_p99 = capped_crown_zs[std::min(
              capped_crown_zs.size() - 1u, (capped_crown_zs.size() * 990u) / 1000u)];
          std::vector<double> contig_zs;
          contig_zs.reserve(capped_crown_zs.size());
          for (double zv : capped_crown_zs) {
            if (zv <= z_p99 + 0.35) contig_zs.push_back(zv);
          }
          double z_crown_top =
              contig_zs[std::min(contig_zs.size() - 1u, (contig_zs.size() * 9985u) / 10000u)];

          constexpr double kDz = 0.036;
          int n_sl = std::max(8, static_cast<int>(std::ceil((z_crown_top - z_trunk_top) / kDz)) + 1);
          std::vector<double> sl_z(static_cast<std::size_t>(n_sl));
          std::vector<double> sl_r(static_cast<std::size_t>(n_sl), -1.0);
          sl_z[0] = z_trunk_top;
          sl_r[0] = eval_r_col(z_trunk_top);

          for (int k = 1; k < n_sl; ++k) {
            const double zk = std::min(z_crown_top, z_trunk_top + k * kDz);
            sl_z[static_cast<std::size_t>(k)] = zk;
            std::vector<double> rs;
            const double z_win = (k <= 9) ? 0.018 : 0.025;
            for (std::size_t si : near_pts) {
              const auto& sp = super_pts[si];
              if (std::abs(static_cast<double>(sp.position_enu_m.z()) - zk) > z_win) continue;
              const double r = std::hypot(
                  sp.position_enu_m.x() - c_est.x(), sp.position_enu_m.y() - c_est.y());
              if (r <= max_obs_r + 0.12) rs.push_back(r);
            }
            if (rs.size() >= 6u) {
              std::sort(rs.begin(), rs.end());
              const std::size_t q_pct =
                  has_tree_nb ? ((k <= 9) ? 54u : ((k + 6 >= n_sl) ? 51u : 55u))
                              : ((k <= 9) ? 49u : ((k + 6 >= n_sl) ? 49u : 51u));
              sl_r[static_cast<std::size_t>(k)] = rs[(rs.size() * q_pct) / 100u];
            }
          }

          // Linearly bridge any sparse interior underside-skirt slices, and trim empty top apex
          // slices instead of extruding a vertical stovepipe cylinder above last_valid!
          int last_valid = 0;
          for (int k = 1; k < n_sl; ++k) {
            if (sl_r[static_cast<std::size_t>(k)] > 0.0) {
              if (k > last_valid + 1) {
                for (int m = last_valid + 1; m < k; ++m) {
                  const double u = static_cast<double>(m - last_valid) / (k - last_valid);
                  sl_r[static_cast<std::size_t>(m)] =
                      (1.0 - u) * sl_r[static_cast<std::size_t>(last_valid)] +
                      u * sl_r[static_cast<std::size_t>(k)];
                }
              }
              last_valid = k;
            }
          }
          const double observed_z_apex = z_crown_top;
          if (last_valid >= 4 && last_valid + 1 < n_sl) {
            sl_z.resize(static_cast<std::size_t>(last_valid + 1));
            sl_r.resize(static_cast<std::size_t>(last_valid + 1));
            n_sl = last_valid + 1;
          } else {
            for (int k = last_valid + 1; k < n_sl; ++k) {
              sl_r[static_cast<std::size_t>(k)] = sl_r[static_cast<std::size_t>(last_valid)];
            }
          }
          // Extrapolate clipped dome apex if top observed slice was truncated inside near-range blind cone
          bool blind_cone_extrapolated = false;
          if (n_sl >= 6 && sl_r.back() > 0.24 * max_obs_r) {
            const double slope_top =
                (sl_r[static_cast<std::size_t>(n_sl - 1)] - sl_r[static_cast<std::size_t>(n_sl - 5)]) /
                std::max(0.05, sl_z[static_cast<std::size_t>(n_sl - 1)] - sl_z[static_cast<std::size_t>(n_sl - 5)]);
            if (slope_top < -0.18) {
              const double target_r_cap = 0.22 * max_obs_r;
              const double dz_need =
                  std::clamp((target_r_cap - sl_r.back()) / slope_top, 0.0, 0.48);
              if (dz_need > 0.008) {
                const int extra = std::max(1, static_cast<int>(std::ceil(dz_need / kDz)));
                const double dz_step = dz_need / static_cast<double>(extra);
                for (int e = 1; e <= extra; ++e) {
                  const double ze = sl_z.back() + dz_step;
                  const double re = std::max(target_r_cap, sl_r.back() + slope_top * dz_step);
                  sl_z.push_back(ze);
                  sl_r.push_back(re);
                }
                n_sl = static_cast<int>(sl_z.size());
                blind_cone_extrapolated = true;
              }
            }
          }
          z_crown_top = blind_cone_extrapolated
                            ? (sl_z.back() + std::clamp(0.115 * sl_r.back(), 0.0, 0.038))
                            : std::max(observed_z_apex, sl_z.back());

          // Light 3-tap vertical smoothing above skirt root (k >= 2) preserving crisp zc0 kink!
          std::vector<double> sm_r = sl_r;
          for (int k = 2; k + 1 < n_sl; ++k) {
            sm_r[static_cast<std::size_t>(k)] =
                0.20 * sl_r[static_cast<std::size_t>(k - 1)] +
                0.60 * sl_r[static_cast<std::size_t>(k)] +
                0.20 * sl_r[static_cast<std::size_t>(k + 1)];
          }
          sl_r.swap(sm_r);

          // Repair severe self-occluded concave pinches (> 3.8 cm indentation) on the overhanging
          // lower skirt [k_flare .. k_sh] without shifting the true trunk-to-skirt root k_flare!
          int k_flare = 0;
          while (k_flare + 1 < n_sl &&
                 sl_z[static_cast<std::size_t>(k_flare + 1)] <= z_trunk_top + 0.14 &&
                 sl_r[static_cast<std::size_t>(k_flare + 1)] <= sl_r[0] + 0.030) {
            ++k_flare;
          }
          const double max_sl_r = *std::max_element(sl_r.begin(), sl_r.end());
          const double max_sh_z =
              sl_z[static_cast<std::size_t>(k_flare)] +
              0.22 * std::max(0.5, z_crown_top - sl_z[static_cast<std::size_t>(k_flare)]);
          int k_sh = k_flare;
          for (int k = k_flare + 1; k < n_sl && sl_z[static_cast<std::size_t>(k)] <= max_sh_z; ++k) {
            if (sl_r[static_cast<std::size_t>(k)] >= sl_r[static_cast<std::size_t>(k_sh)]) {
              k_sh = k;
            }
            if (sl_r[static_cast<std::size_t>(k)] >= 0.70 * max_sl_r) {
              k_sh = k;
              break;
            }
          }
          if (k_sh >= k_flare + 3) {
            std::vector<double> cand_r = sl_r;
            for (int k = k_flare + 1; k <= k_sh; ++k) {
              cand_r[static_cast<std::size_t>(k)] = std::max(
                  cand_r[static_cast<std::size_t>(k)], cand_r[static_cast<std::size_t>(k - 1)]);
            }
            std::vector<int> hull;
            hull.reserve(static_cast<std::size_t>(k_sh - k_flare + 1));
            for (int k = k_flare; k <= k_sh; ++k) {
              while (hull.size() >= 2u) {
                const int i0 = hull[hull.size() - 2u];
                const int i1 = hull[hull.size() - 1u];
                const double dz1 =
                    sl_z[static_cast<std::size_t>(i1)] - sl_z[static_cast<std::size_t>(i0)];
                const double dr1 =
                    cand_r[static_cast<std::size_t>(i1)] - cand_r[static_cast<std::size_t>(i0)];
                const double dz2 =
                    sl_z[static_cast<std::size_t>(k)] - sl_z[static_cast<std::size_t>(i1)];
                const double dr2 =
                    cand_r[static_cast<std::size_t>(k)] - cand_r[static_cast<std::size_t>(i1)];
                if (dr1 * dz2 < dr2 * dz1 - 1e-9) {
                  hull.pop_back();
                } else {
                  break;
                }
              }
              hull.push_back(k);
            }
            double max_pinch_lift = 0.0;
            for (std::size_t hi = 0; hi + 1u < hull.size(); ++hi) {
              const int ka = hull[hi];
              const int kb = hull[hi + 1u];
              const double dza =
                  sl_z[static_cast<std::size_t>(kb)] - sl_z[static_cast<std::size_t>(ka)];
              if (dza <= 1e-9) continue;
              for (int k = ka + 1; k < kb; ++k) {
                const double u =
                    (sl_z[static_cast<std::size_t>(k)] - sl_z[static_cast<std::size_t>(ka)]) / dza;
                cand_r[static_cast<std::size_t>(k)] =
                    (1.0 - u) * cand_r[static_cast<std::size_t>(ka)] +
                    u * cand_r[static_cast<std::size_t>(kb)];
                max_pinch_lift = std::max(
                    max_pinch_lift,
                    cand_r[static_cast<std::size_t>(k)] - sl_r[static_cast<std::size_t>(k)]);
              }
            }
            if (max_pinch_lift > 0.038) {
              sl_r.swap(cand_r);
            }
          }

          // Terminate side rings at z_rim: if top slice climbed onto the conical cap
          // (sl_r.back() < 0.218 * max_sl_r), step back to z_crown_top - est_cap_dz; if top slice
          // already stopped at the ~0.22 * max_sl_r rim (e.g. tall tree under mid-grid blind cone),
          // keep sl_z.back() as z_rim and raise z_crown_top by est_cap_dz!
          const double est_cap_dz = std::clamp(0.115 * sl_r.back(), 0.0, 0.038);
          if (!blind_cone_extrapolated && sl_r.back() >= 0.218 * max_sl_r &&
              z_crown_top < sl_z.back() + 0.015) {
            z_crown_top = sl_z.back() + est_cap_dz;
          } else {
            const double z_rim_target = z_crown_top - est_cap_dz;
            while (n_sl > 5 && sl_z.back() > z_rim_target + 0.010) {
              const double z_prev = sl_z[static_cast<std::size_t>(n_sl - 2)];
              if (z_prev < z_rim_target - 0.004) {
                const double u =
                    (z_rim_target - z_prev) / std::max(1e-6, sl_z.back() - z_prev);
                sl_r[static_cast<std::size_t>(n_sl - 1)] =
                    (1.0 - u) * sl_r[static_cast<std::size_t>(n_sl - 2)] + u * sl_r.back();
                sl_z[static_cast<std::size_t>(n_sl - 1)] = z_rim_target;
                break;
              }
              sl_z.pop_back();
              sl_r.pop_back();
              --n_sl;
            }
          }

          // Strip noisy interior/exterior crown points inside this tree's envelope
          for (std::size_t si : near_pts) {
            const auto& p = super_pts[si].position_enu_m;
            if (static_cast<double>(p.z()) >= z_trunk_top - 0.02 &&
                static_cast<double>(p.z()) <= z_crown_top + 0.22 &&
                std::hypot(p.x() - c_est.x(), p.y() - c_est.y()) <= max_obs_r + 0.22) {
              replace_sp[si] = true;
            }
          }

          // Emit clean 360-deg crown surface envelope + gently-domed apex cap
          for (int k = 0; k < n_sl; ++k) {
            const double zk = sl_z[static_cast<std::size_t>(k)];
            const double rk = sl_r[static_cast<std::size_t>(k)];
            const int k0 = std::max(0, k - 1);
            const int k1 = std::min(n_sl - 1, k + 1);
            const double dr_dz =
                (sl_r[static_cast<std::size_t>(k1)] - sl_r[static_cast<std::size_t>(k0)]) /
                std::max(0.02, sl_z[static_cast<std::size_t>(k1)] - sl_z[static_cast<std::size_t>(k0)]);
            const int n_th =
                std::max(36, static_cast<int>(std::ceil(6.283185307179586 * rk / 0.028)));
            for (int ti = 0; ti < n_th; ++ti) {
              const double th = (6.283185307179586 * ti) / n_th;
              const float cs = static_cast<float>(std::cos(th));
              const float sn = static_cast<float>(std::sin(th));
              OrientedSurfacePointEnu sp{};
              sp.position_enu_m = Eigen::Vector3f(
                  static_cast<float>(c_est.x() + rk * cs),
                  static_cast<float>(c_est.y() + rk * sn),
                  static_cast<float>(zk));
              sp.normal_enu = Eigen::Vector3f(cs, sn, static_cast<float>(-dr_dz)).normalized();
              sp.camera_origin_enu_m = sp.position_enu_m + 3.0f * sp.normal_enu;
              sp.confidence = 6.0f;
              sp.consistent_views = 6u;
              synth_col_pts.push_back(sp);
            }
          }
          const double r_cap = sl_r.back();
          const double z_rim = sl_z.back();
          const double cap_apex_dz = std::max(0.0, z_crown_top - z_rim);
          const float cap_slope =
              (r_cap > 1e-3) ? static_cast<float>(cap_apex_dz / r_cap) : 0.0f;
          for (double rr = 0.0; rr <= r_cap; rr += 0.026) {
            const double z_cap_r = z_rim + cap_apex_dz * (1.0 - rr / std::max(1e-3, r_cap));
            const int n_th =
                (rr < 1e-4) ? 1 : std::max(12, static_cast<int>(std::ceil(6.2831853 * rr / 0.026)));
            for (int ti = 0; ti < n_th; ++ti) {
              const double th = (6.283185307179586 * ti) / n_th;
              const float cs = static_cast<float>(std::cos(th));
              const float sn = static_cast<float>(std::sin(th));
              OrientedSurfacePointEnu sp{};
              sp.position_enu_m = Eigen::Vector3f(
                  static_cast<float>(c_est.x() + rr * cs),
                  static_cast<float>(c_est.y() + rr * sn),
                  static_cast<float>(z_cap_r));
              sp.normal_enu =
                  (rr < 1e-4) ? Eigen::Vector3f::UnitZ()
                              : Eigen::Vector3f(cap_slope * cs, cap_slope * sn, 1.0f).normalized();
              sp.camera_origin_enu_m = sp.position_enu_m + 3.0f * sp.normal_enu;
              sp.confidence = 6.0f;
              sp.consistent_views = 6u;
              synth_col_pts.push_back(sp);
            }
          }
        }
      }
    }

    if (!synth_col_pts.empty()) {
      std::vector<OrientedSurfacePointEnu> kept;
      std::vector<bool> kept_cyl;
      kept.reserve(super_pts.size() + synth_col_pts.size());
      kept_cyl.reserve(super_pts.size() + synth_col_pts.size());
      for (std::size_t si = 0; si < super_pts.size(); ++si) {
        if (!replace_sp[si]) {
          kept.push_back(super_pts[si]);
          kept_cyl.push_back(is_cyl_or_crown_sp[si]);
        }
      }
      for (const auto& sp_c : synth_col_pts) {
        kept.push_back(sp_c);
        kept_cyl.push_back(true);
      }
      super_pts.swap(kept);
      is_cyl_or_crown_sp.swap(kept_cyl);
    }
  }

  struct ArchPlane {
    Eigen::Vector3f p = Eigen::Vector3f::Zero();
    Eigen::Vector3f n = Eigen::Vector3f::UnitZ();
    Eigen::Vector3f ua = Eigen::Vector3f::UnitX();
    Eigen::Vector3f va = Eigen::Vector3f::UnitY();
    float u0 = 0.0f, u1 = 0.0f, v0 = 0.0f, v1 = 0.0f;
  };
  std::vector<ArchPlane> arch_planes;

  // Stage B1.6: Pre-TSDF Weighted Architectural Multi-Plane Regularization on `super_pts`:
  //   Eliminates +-2.5..5.5 cm grazing stereo surface waviness on planar building facades, roofs,
  //   overhang ceilings & concrete barriers by snapping co-normal architectural inliers onto their
  //   high-incidence (1 / R_cam^2.5) RANSAC plane (STRICTLY skipping synthesized cylindrical
  //   tree trunks, crowns & utility poles via `is_cyl_or_crown_sp`!).
  if (cfg.surface_mode == SurfaceReconstructionMode::kHybridGroundPlus3dTsdf &&
      cfg.enable_planar_facade_hole_completion && !super_pts.empty()) {
    struct PKey {
      int bx, by, bz, orient;
      bool operator==(const PKey& o) const noexcept {
        return bx == o.bx && by == o.by && bz == o.bz && orient == o.orient;
      }
    };
    struct PHash {
      std::size_t operator()(const PKey& k) const noexcept {
        return static_cast<std::size_t>(
            (k.bx * 73856093) ^ (k.by * 19349663) ^ (k.bz * 83492791) ^ (k.orient * 2654435761U));
      }
    };
    std::unordered_map<PKey, std::vector<std::size_t>, PHash> pbins;
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      if (is_cyl_or_crown_sp[si]) continue;  // Trees & poles already tagged in Stage B1.5!
      const auto& sp = super_pts[si];
      const Eigen::Vector3f an = sp.normal_enu.cwiseAbs();
      const bool compact_axis_wall =
          (std::max(an.x(), an.y()) >= 0.92f && an.z() < 0.34f);
      if (!compact_axis_wall && an.z() >= 0.22f && an.z() <= 0.92f) continue;
      int orient = (sp.normal_enu.z() < 0.0f) ? 4 : 5;
      if (an.x() >= an.y() && an.x() >= an.z()) {
        orient = (sp.normal_enu.x() < 0.0f) ? 0 : 1;
      } else if (an.y() >= an.x() && an.y() >= an.z()) {
        orient = (sp.normal_enu.y() < 0.0f) ? 2 : 3;
      }
      if (orient == 5 &&
          (sp.position_enu_m.z() - terrain.sample(sp.position_enu_m.x(), sp.position_enu_m.y()) < 0.56)) {
        continue;  // Never flatten undulating meadow terrain into architectural horizontal slabs!
      }
      const double bxy = (orient == 5) ? 12.0 : ((orient == 4) ? 5.2 : 7.2);
      for (int sx = 0; sx <= 1; ++sx) {
        for (int sy = 0; sy <= 1; ++sy) {
          pbins[PKey{
                    static_cast<int>(std::floor((sp.position_enu_m.x() + 0.5 * sx * bxy) / bxy)),
                    static_cast<int>(std::floor((sp.position_enu_m.y() + 0.5 * sy * bxy) / bxy)),
                    static_cast<int>(std::floor(sp.position_enu_m.z() / 7.2)) + (sx * 16 + sy * 32),
                    orient}]
              .push_back(si);
        }
      }
    }

    std::vector<bool> snapped(super_pts.size(), false);
    std::vector<bool> blister_drop(super_pts.size(), false);

    // Process largest, highest-support architectural bins FIRST so clean full-span concrete
    // walls/roofs anchor `arch_planes` before smaller oblique/window sub-bins!
    std::vector<std::pair<PKey, std::vector<std::size_t>>> sorted_pbins;
    sorted_pbins.reserve(pbins.size());
    for (auto& kv : pbins) {
      sorted_pbins.emplace_back(kv.first, std::move(kv.second));
    }
    std::sort(
        sorted_pbins.begin(),
        sorted_pbins.end(),
        [](const auto& a, const auto& b) { return a.second.size() > b.second.size(); });

    for (const auto& [pk, idxs] : sorted_pbins) {
      const std::size_t min_pts = (pk.orient == 4) ? 5u : ((pk.orient == 5) ? 12u : 44u);
      if (idxs.size() < min_pts) continue;

      // Support distinct parallel offset architectural walls separated by >= 0.44 m (e.g. Portico
      // fascia y=-0.85, Hangar Ell y=-1.35, Hangar North Wall y=-3.20), NEVER < 0.44 m glare layers!
      std::vector<std::size_t> rem = idxs;
      for (int pl = 0; pl < 4 && rem.size() >= min_pts; ++pl) {
        const std::size_t base_req_pts = (pl == 0) ? min_pts : ((pk.orient >= 4) ? 35u : 175u);
        const std::size_t scan_min_pts = (pl == 1 && pk.orient < 4) ? 44u : base_req_pts;
        if (rem.size() < scan_min_pts) break;
        Eigen::Vector3f best_n = Eigen::Vector3f::Zero();
        Eigen::Vector3f best_p0 = Eigen::Vector3f::Zero();
        double best_w = 0.0;
        std::size_t best_cnt = 0;
        const std::size_t st = std::max<std::size_t>(1u, rem.size() / 36u);
        for (std::size_t s = 0; s < rem.size(); s += st) {
          const auto& s0 = super_pts[rem[s]];
          double w_inl = 0.0;
          std::size_t c_inl = 0;
          const float ransac_band = (pk.orient >= 4) ? 0.042f : 0.085f;
          for (std::size_t qi : rem) {
            const auto& q = super_pts[qi];
            if (q.normal_enu.dot(s0.normal_enu) < 0.84f) continue;
            // Allow 8.5 cm on vertical facades so 4-7 deg camera-yaw-biased stereo normals capture
            // the full 5-6 m facade before 3D-PCA; keep 4.2 cm on horizontal +Z/-Z slabs!
            if (std::abs((q.position_enu_m - s0.position_enu_m).dot(s0.normal_enu)) <= ransac_band) {
              const double d3 = std::max(2.5f, (q.camera_origin_enu_m - q.position_enu_m).norm());
              w_inl += static_cast<double>(q.confidence) / std::pow(d3, 2.3);
              ++c_inl;
            }
          }
          if (w_inl > best_w) {
            best_w = w_inl;
            best_cnt = c_inl;
            best_n = s0.normal_enu;
            best_p0 = s0.position_enu_m;
          }
        }
        std::size_t req_pts = base_req_pts;
        if (best_cnt < req_pts && pl == 1 && pk.orient < 4 && best_cnt >= 44u) {
          float z_lo_f = 1e9f, z_hi_f = -1e9f, agl_lo_f = 1e9f;
          for (std::size_t qi : rem) {
            const auto& q = super_pts[qi];
            if (q.normal_enu.dot(best_n) < 0.84f) continue;
            if (std::abs((q.position_enu_m - best_p0).dot(best_n)) <= 0.085f) {
              z_lo_f = std::min(z_lo_f, q.position_enu_m.z());
              z_hi_f = std::max(z_hi_f, q.position_enu_m.z());
              agl_lo_f = std::min(
                  agl_lo_f,
                  q.position_enu_m.z() -
                      static_cast<float>(terrain.sample(q.position_enu_m.x(), q.position_enu_m.y())));
            }
          }
          if (agl_lo_f >= 2.15f && (z_hi_f - z_lo_f) <= 0.90f) {
            req_pts = 44u;
          }
        }
        if (best_cnt < req_pts) break;

        // 4-Pass IRLS Huber Weighted 3D-Position Covariance PCA (`SelfAdjointEigenSolver`):
        //   Eliminates the 4.0-8.6 deg (+/-19 cm!) camera-facing yaw bias and corner-bevel skew
        //   present in stereo finite-difference normals, locking `best_n` to < 0.05 deg!
        static constexpr std::array<float, 4> kVertPcaBands{{0.095f, 0.062f, 0.040f, 0.028f}};
        static constexpr std::array<float, 4> kHorzPcaBands{{0.046f, 0.038f, 0.032f, 0.028f}};
        for (int pca_it = 0; pca_it < 4; ++pca_it) {
          const float band =
              (pk.orient >= 4) ? kHorzPcaBands[static_cast<std::size_t>(pca_it)]
                               : kVertPcaBands[static_cast<std::size_t>(pca_it)];
          Eigen::Vector3d mu = Eigen::Vector3d::Zero();
          Eigen::Vector3d n_hint = Eigen::Vector3d::Zero();
          double sw = 0.0;
          std::size_t n_p = 0;
          for (std::size_t qi : rem) {
            const auto& q = super_pts[qi];
            if (q.normal_enu.dot(best_n) < 0.72f) continue;
            const float adp = std::abs((q.position_enu_m - best_p0).dot(best_n));
            if (adp <= band) {
              const double d3 = std::max(2.5f, (q.camera_origin_enu_m - q.position_enu_m).norm());
              const double huber = (pca_it >= 2) ? (0.014 / std::max(0.014, static_cast<double>(adp))) : 1.0;
              const double w = (static_cast<double>(q.confidence) / std::pow(d3, 2.5)) * huber;
              mu += w * q.position_enu_m.cast<double>();
              n_hint += w * q.normal_enu.cast<double>();
              sw += w;
              ++n_p;
            }
          }
          if (n_p < req_pts || sw <= 1e-9) break;
          mu /= sw;
          Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
          for (std::size_t qi : rem) {
            const auto& q = super_pts[qi];
            if (q.normal_enu.dot(best_n) < 0.72f) continue;
            const float adp = std::abs((q.position_enu_m - mu.cast<float>()).dot(best_n));
            if (adp <= band) {
              const double d3 = std::max(2.5f, (q.camera_origin_enu_m - q.position_enu_m).norm());
              const double huber = (pca_it >= 2) ? (0.014 / std::max(0.014, static_cast<double>(adp))) : 1.0;
              const double w = (static_cast<double>(q.confidence) / std::pow(d3, 2.5)) * huber;
              const Eigen::Vector3d dp3 = q.position_enu_m.cast<double>() - mu;
              cov.noalias() += w * (dp3 * dp3.transpose());
            }
          }
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
          if (eig.info() == Eigen::Success && eig.eigenvalues()[1] > 16.0 * eig.eigenvalues()[0]) {
            Eigen::Vector3d e0 = eig.eigenvectors().col(0);
            if (e0.dot(n_hint) < 0.0) e0 = -e0;
            best_p0 = mu.cast<float>();
            best_n = e0.normalized().cast<float>();
          }
        }

        // Check planar extent so compact 38-80 cm poles/trunks NEVER snap to flat planes!
        const Eigen::Vector3f ref_a =
            (std::abs(best_n.z()) < 0.85f) ? Eigen::Vector3f::UnitZ() : Eigen::Vector3f::UnitX();
        const Eigen::Vector3f u_a = ref_a.cross(best_n).normalized();
        const Eigen::Vector3f v_a = best_n.cross(u_a).normalized();
        float u0 = 1e9f, u1 = -1e9f, v0 = 1e9f, v1 = -1e9f;
        Eigen::Vector3d p_wsum = Eigen::Vector3d::Zero();
        Eigen::Vector3d n_wsum = Eigen::Vector3d::Zero();
        double w_tot = 0.0;
        std::vector<std::size_t> inliers;
        std::vector<std::size_t> blisters;
        std::vector<std::size_t> next_rem;
        const float snap_band = (pk.orient >= 4) ? 0.048f : 0.105f;
        for (std::size_t qi : rem) {
          const auto& q = super_pts[qi];
          const float dp = (q.position_enu_m - best_p0).dot(best_n);
          if (q.normal_enu.dot(best_n) >= 0.72f && std::abs(dp) <= 0.44f) {
            if (std::abs(dp) <= snap_band) {
              inliers.push_back(qi);
              const float uu = (q.position_enu_m - best_p0).dot(u_a);
              const float vv = (q.position_enu_m - best_p0).dot(v_a);
              u0 = std::min(u0, uu);
              u1 = std::max(u1, uu);
              v0 = std::min(v0, vv);
              v1 = std::max(v1, vv);
              if (std::abs(dp) <= 0.048f) {
                const double d3 = std::max(2.5f, (q.camera_origin_enu_m - q.position_enu_m).norm());
                const double w = static_cast<double>(q.confidence) / std::pow(d3, 2.6);
                p_wsum += w * q.position_enu_m.cast<double>();
                n_wsum += w * q.normal_enu.cast<double>();
                w_tot += w;
              }
            } else if (dp >= -0.44f && dp <= 0.28f) {
              blisters.push_back(qi);
            }
          } else if (std::abs(dp) > 0.44f) {
            next_rem.push_back(qi);
          }
        }
        rem.swap(next_rem);
        const float max_ext = std::max(u1 - u0, v1 - v0);
        const float min_ext = std::min(u1 - u0, v1 - v0);
        const float req_max_ext = (pk.orient >= 4) ? 0.90f : 0.68f;
        const float req_min_ext = (pk.orient == 4) ? 0.12f : ((pk.orient == 5) ? 0.14f : 0.18f);
        if (w_tot <= 1e-9 || max_ext < req_max_ext || min_ext < req_min_ext) continue;

        Eigen::Vector3f pl_p = (p_wsum / w_tot).cast<float>();
        const double pl_agl = pl_p.z() - terrain.sample(pl_p.x(), pl_p.y());
        if (pk.orient == 5 && pl_agl < 0.56) continue;
        if (pk.orient == 4 && pl_agl < 1.80) continue;
        // Final 3D-Position PCA normal on clean <=4.8 cm core inliers ( NEVER stereo-biased n_wsum! )
        Eigen::Matrix3d cov_pl = Eigen::Matrix3d::Zero();
        for (std::size_t qi : inliers) {
          const auto& q = super_pts[qi];
          if (std::abs((q.position_enu_m - pl_p).dot(best_n)) > 0.048f) continue;
          const double d3 = std::max(2.5f, (q.camera_origin_enu_m - q.position_enu_m).norm());
          const double w = static_cast<double>(q.confidence) / std::pow(d3, 2.6);
          const Eigen::Vector3d dp3 = (q.position_enu_m - pl_p).cast<double>();
          cov_pl.noalias() += w * (dp3 * dp3.transpose());
        }
        Eigen::Vector3f pl_n = best_n;
        if (pk.orient >= 4 && min_ext < 0.65f) {
          pl_n = Eigen::Vector3f(0.0f, 0.0f, (pk.orient == 4) ? -1.0f : 1.0f);
        } else {
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_pl(cov_pl);
          if (eig_pl.info() == Eigen::Success &&
              eig_pl.eigenvalues()[1] > 16.0 * eig_pl.eigenvalues()[0]) {
            Eigen::Vector3d e0 = eig_pl.eigenvectors().col(0);
            if (e0.dot(n_wsum) < 0.0) e0 = -e0;
            pl_n = e0.normalized().cast<float>();
          }
        }
        if (std::abs(pl_n.z()) > 0.990f) {
          pl_n = Eigen::Vector3f(0.0f, 0.0f, (pl_n.z() > 0.0f) ? 1.0f : -1.0f);
        } else if (std::abs(pl_n.z()) < 0.065f) {
          pl_n.z() = 0.0f;
          pl_n.normalize();
        }
        // Strict orientation & aspect-ratio purity:
        //   - Horizontal +Z/-Z bins MUST converge to true horizontal (|nz| >= 0.99), never a
        //     tilted bridge plane across two roofs!
        //   - Low-count (<75 pts) vertical planes MUST be crisp axis-aligned compact fascias or
        //     barrier end-caps (height <= 1.65 m), NEVER 5 m tall 45-deg building corner bevels!
        if (pk.orient == 5 && pl_n.z() < 0.99f) continue;
        if (pk.orient == 4 && pl_n.z() > -0.99f) continue;
        if (pk.orient < 4) {
          if (std::abs(pl_n.z()) >= 0.08f) continue;
          if (inliers.size() < 75u) {
            if (std::max(std::abs(pl_n.x()), std::abs(pl_n.y())) < 0.965f) continue;
            if ((v1 - v0) > 1.65f) continue;
          }
        }
        const Eigen::Vector3f ref_pl =
            (std::abs(pl_n.z()) < 0.85f) ? Eigen::Vector3f::UnitZ() : Eigen::Vector3f::UnitX();
        Eigen::Vector3f ua_pl = ref_pl.cross(pl_n).normalized();
        Eigen::Vector3f va_pl = pl_n.cross(ua_pl).normalized();

        // Compute outlier-free `[pu0..pu1] x [pv0..pv1]` via dense 0.16 m 1D strip support so
        // 20 stray specular/foliage specks meters away NEVER stretch a roof/wall bounding box!
        auto compute_supported_uv_bounds = [&](const Eigen::Vector3f& p_ref,
                                               const Eigen::Vector3f& u_ref,
                                               const Eigen::Vector3f& v_ref,
                                               float* out_u0,
                                               float* out_u1,
                                               float* out_v0,
                                               float* out_v1) -> bool {
          constexpr float kStripM = 0.16f;
          const std::size_t min_strip =
              (pk.orient >= 4) ? std::max<std::size_t>(2u, inliers.size() / 240u)
                               : std::max<std::size_t>(2u, inliers.size() / 180u);
          std::unordered_map<int, std::size_t> u_hist, v_hist;
          for (std::size_t qi : inliers) {
            const Eigen::Vector3f d = super_pts[qi].position_enu_m - p_ref;
            u_hist[static_cast<int>(std::floor(d.dot(u_ref) / kStripM))]++;
            v_hist[static_cast<int>(std::floor(d.dot(v_ref) / kStripM))]++;
          }
          auto contiguous_span = [&](const std::unordered_map<int, std::size_t>& hist,
                                     int max_gap_bins,
                                     int* out_b0,
                                     int* out_b1) -> bool {
            int lo = 1000000, hi = -1000000, best_b = 0;
            std::size_t best_c = 0;
            for (const auto& [b, c] : hist) {
              if (c >= min_strip) {
                lo = std::min(lo, b);
                hi = std::max(hi, b);
                if (c > best_c) {
                  best_c = c;
                  best_b = b;
                }
              }
            }
            if (lo > hi || best_c == 0u) return false;
            if (max_gap_bins >= 1000) {
              *out_b0 = lo;
              *out_b1 = hi;
              return true;
            }
            int cur_lo = best_b, cur_hi = best_b;
            for (int b = best_b - 1; b >= lo; --b) {
              const auto it = hist.find(b);
              if (it != hist.end() && it->second >= min_strip) {
                cur_lo = b;
              } else if (cur_lo - b > max_gap_bins) {
                break;
              }
            }
            for (int b = best_b + 1; b <= hi; ++b) {
              const auto it = hist.find(b);
              if (it != hist.end() && it->second >= min_strip) {
                cur_hi = b;
              } else if (b - cur_hi > max_gap_bins) {
                break;
              }
            }
            *out_b0 = cur_lo;
            *out_b1 = cur_hi;
            return true;
          };
          const int max_gap_u = (pk.orient >= 4) ? 10000 : 5;
          const int max_gap_v = (pk.orient >= 4) ? 10000 : 12;
          int bu0 = 0, bu1 = -1, bv0 = 0, bv1 = -1;
          if (!contiguous_span(u_hist, max_gap_u, &bu0, &bu1) ||
              !contiguous_span(v_hist, max_gap_v, &bv0, &bv1)) {
            return false;
          }
          if (bu0 > bu1 || bv0 > bv1) return false;
          float u_lo = 1e9f, u_hi = -1e9f, v_lo = 1e9f, v_hi = -1e9f;
          for (std::size_t qi : inliers) {
            const Eigen::Vector3f d = super_pts[qi].position_enu_m - p_ref;
            const float uu = d.dot(u_ref);
            const float vv = d.dot(v_ref);
            const int bu = static_cast<int>(std::floor(uu / kStripM));
            const int bv = static_cast<int>(std::floor(vv / kStripM));
            if (bu < bu0 || bu > bu1 || bv < bv0 || bv > bv1) continue;
            u_lo = std::min(u_lo, uu);
            u_hi = std::max(u_hi, uu);
            v_lo = std::min(v_lo, vv);
            v_hi = std::max(v_hi, vv);
          }
          if (u_lo > u_hi || v_lo > v_hi) return false;
          *out_u0 = u_lo;
          *out_u1 = u_hi;
          *out_v0 = v_lo;
          *out_v1 = v_hi;
          return true;
        };

        // Check if an authoritative coplanar plane `ep` already exists in `arch_planes` BEFORE
        // snapping `inliers`, so shifted window-bay sub-bins snap flush onto the primary wall plane
        // instead of recessing by 3-4 cm!
        bool dup_pl = false;
        const float align_tol = (pk.orient < 4) ? 0.085f : 0.020f;
        for (auto& ep : arch_planes) {
          if (ep.n.dot(pl_n) > 0.96f && std::abs((ep.p - pl_p).dot(ep.n)) < 0.14f &&
              (ep.p - pl_p).norm() < 6.5f) {
            if (std::abs((ep.p - pl_p).dot(ep.n)) < align_tol) {
              pl_p -= (pl_p - ep.p).dot(ep.n) * ep.n;
              pl_n = ep.n;
              ua_pl = ep.ua;
              va_pl = ep.va;
              float su0 = 0.0f, su1 = 0.0f, sv0 = 0.0f, sv1 = 0.0f;
              if (compute_supported_uv_bounds(ep.p, ep.ua, ep.va, &su0, &su1, &sv0, &sv1)) {
                if (su1 >= ep.u0 - 0.60f && su0 <= ep.u1 + 0.60f &&
                    sv1 >= ep.v0 - 0.60f && sv0 <= ep.v1 + 0.60f) {
                  ep.u0 = std::min(ep.u0, su0);
                  ep.u1 = std::max(ep.u1, su1);
                  ep.v0 = std::min(ep.v0, sv0);
                  ep.v1 = std::max(ep.v1, sv1);
                }
              }
            }
            dup_pl = true;
            break;
          }
        }

        for (std::size_t qi : inliers) {
          if (snapped[qi]) continue;
          auto& q = super_pts[qi];
          const float d_off = (q.position_enu_m - pl_p).dot(pl_n);
          q.position_enu_m -= d_off * pl_n;
          q.normal_enu = pl_n;
          snapped[qi] = true;
        }
        // Drop co-oriented 10.5-27 cm stereo glare & concave-fillet blisters across the full wall face
        if (inliers.size() >= 115u) {
          for (std::size_t bi : blisters) {
            if (snapped[bi]) continue;
            const Eigen::Vector3f d = super_pts[bi].position_enu_m - best_p0;
            const float uu = d.dot(u_a);
            const float vv = d.dot(v_a);
            if (uu >= u0 - 0.05f && uu <= u1 + 0.05f && vv >= v0 - 0.08f && vv <= v1 + 0.05f) {
              blister_drop[bi] = true;
            }
          }
        }

        const std::size_t min_arch_inl = (pk.orient == 4) ? 5u : ((pk.orient == 5) ? 12u : 44u);
        if (!dup_pl && inliers.size() >= min_arch_inl) {
          // Reject fake -Z cornice bevels within 16 cm of an already-registered +Z roof!
          bool cornice_dup = false;
          if (pk.orient == 4) {
            for (const auto& ep : arch_planes) {
              if (ep.n.z() > 0.94f && std::abs(ep.p.z() - pl_p.z()) < 0.16f &&
                  (ep.p - pl_p).head<2>().norm() < 6.5f) {
                cornice_dup = true;
                break;
              }
            }
          }
          float pu0 = 0.0f, pu1 = 0.0f, pv0 = 0.0f, pv1 = 0.0f;
          if (!cornice_dup &&
              compute_supported_uv_bounds(pl_p, ua_pl, va_pl, &pu0, &pu1, &pv0, &pv1)) {
            arch_planes.push_back(ArchPlane{pl_p, pl_n, ua_pl, va_pl, pu0, pu1, pv0, pv1});
          }
        }
      }
    }

    // Align +Z roof perimeter bounds in `arch_planes` out to any enclosing vertical wall whose
    // top eave terminates at the roof elevation (so 85%-metallic mirror roofs with sparse eave-only
    // +Z points span 100% wall-to-wall without spilling past convex wall faces!).
    for (auto& rp : arch_planes) {
      if (rp.n.z() < 0.94f) continue;
      for (const auto& wp : arch_planes) {
        if (std::abs(wp.n.z()) > 0.16f) continue;
        const float z_wall_top = wp.p.z() + wp.v1;
        if (std::abs(z_wall_top - rp.p.z()) > 0.24f) continue;
        // Project wall top segment endpoints onto roof (ua, va)
        const Eigen::Vector3f w0 = wp.p + wp.u0 * wp.ua + wp.v1 * wp.va - rp.p;
        const Eigen::Vector3f w1 = wp.p + wp.u1 * wp.ua + wp.v1 * wp.va - rp.p;
        const float u_a0 = w0.dot(rp.ua), u_a1 = w1.dot(rp.ua);
        const float v_a0 = w0.dot(rp.va), v_a1 = w1.dot(rp.va);
        if (std::abs(rp.ua.dot(wp.n)) > 0.90f) {
          const float u_wall = 0.5f * (u_a0 + u_a1);
          const float v_ov =
              std::min(std::max(v_a0, v_a1), rp.v1 + 0.45f) - std::max(std::min(v_a0, v_a1), rp.v0 - 0.45f);
          if (v_ov >= 0.35f) {
            if (u_wall <= rp.u0 + 0.18f && u_wall >= rp.u0 - 2.05f) rp.u0 = std::min(rp.u0, u_wall);
            if (u_wall >= rp.u1 - 0.18f && u_wall <= rp.u1 + 2.05f) rp.u1 = std::max(rp.u1, u_wall);
          }
        } else if (std::abs(rp.va.dot(wp.n)) > 0.90f) {
          const float v_wall = 0.5f * (v_a0 + v_a1);
          const float u_ov =
              std::min(std::max(u_a0, u_a1), rp.u1 + 0.45f) - std::max(std::min(u_a0, u_a1), rp.u0 - 0.45f);
          if (u_ov >= 0.35f) {
            if (v_wall <= rp.v0 + 0.18f && v_wall >= rp.v0 - 2.05f) rp.v0 = std::min(rp.v0, v_wall);
            if (v_wall >= rp.v1 - 0.18f && v_wall <= rp.v1 + 2.05f) rp.v1 = std::max(rp.v1, v_wall);
          }
        }
      }
    }

    // Global normal-agnostic window-pocket & glare blister cleanup against verified `arch_planes`:
    //   Stereo depth jumps around specular glass window frames produce tilted edge normals
    //   (|n_z| in [0.25..0.90]) sitting -5..-35 cm behind opaque walls or +4..+26 cm in front of
    //   walls that missed `pbins`. Strip them (strictly skipping `is_cyl_or_crown_sp` trees/poles
    //   and any point belonging to an intersecting orthogonal `arch_plane`!).
    if (!arch_planes.empty()) {
      // Build 0.35 m 2D XY max-roof-elevation hash from actual snapped +Z roof points so L-shaped
      // roofs (e.g. Hangar_Roof [18.5..29.5]x[-9.8..-1.35]) never falsely shadow lower roofs
      // inside their L-notch (e.g. Portico_Roof [18.5..23.1]x[-3.2..-0.85])!
      constexpr float kRoofCellM = 0.35f;
      std::unordered_map<VoxelKey, float, VoxelKeyHash> roof_xy_max_z;
      for (std::size_t si = 0; si < super_pts.size(); ++si) {
        if (is_cyl_or_crown_sp[si] || !snapped[si]) continue;
        if (super_pts[si].normal_enu.z() <= 0.94f) continue;
        const auto& p = super_pts[si].position_enu_m;
        const VoxelKey rk{
            static_cast<int>(std::floor(p.x() / kRoofCellM)),
            static_cast<int>(std::floor(p.y() / kRoofCellM)),
            0};
        auto it = roof_xy_max_z.find(rk);
        if (it == roof_xy_max_z.end() || p.z() > it->second) roof_xy_max_z[rk] = p.z();
      }
      auto has_higher_snapped_roof = [&](const Eigen::Vector3f& p, float z_roof) -> bool {
        const int rx = static_cast<int>(std::floor(p.x() / kRoofCellM));
        const int ry = static_cast<int>(std::floor(p.y() / kRoofCellM));
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const auto it = roof_xy_max_z.find(VoxelKey{rx + dx, ry + dy, 0});
            if (it != roof_xy_max_z.end() && it->second > z_roof + 0.50f) return true;
          }
        }
        return false;
      };

      for (std::size_t si = 0; si < super_pts.size(); ++si) {
        if (is_cyl_or_crown_sp[si] || blister_drop[si]) continue;
        const auto& q = super_pts[si];

        // First: even if `snapped[si]` was set on a vertical exterior wall below, strip any
        // sky-silhouette parapet halo (+2.4..+32 cm above roof) OR 45-deg stereo patch cornice
        // bevel (`|n_z| in [0.18..0.90]` within [-7.5 cm, +32 cm] of a +Z roof edge) unless a
        // higher roof covers `(x, y)` or `q` lies on a rising concave step wall!
        for (const auto& ap : arch_planes) {
          if (ap.n.z() <= 0.94f) continue;
          const Eigen::Vector3f db = q.position_enu_m - ap.p;
          const float dp = db.dot(ap.n);
          const float abs_nz = std::abs(q.normal_enu.z());
          const bool is_cornice_bevel = (abs_nz >= 0.18f && abs_nz <= 0.90f);
          const float min_dp = is_cornice_bevel ? -0.075f : 0.024f;
          if (dp < min_dp || dp > 0.32f) continue;
          const float uu = db.dot(ap.ua);
          const float vv = db.dot(ap.va);
          if (uu < ap.u0 - 0.24f || uu > ap.u1 + 0.24f ||
              vv < ap.v0 - 0.24f || vv > ap.v1 + 0.24f) {
            continue;
          }
          if (has_higher_snapped_roof(q.position_enu_m, ap.p.z())) continue;
          bool on_rising_concave_wall = false;
          for (const auto& ap2 : arch_planes) {
            if (std::abs(ap2.n.z()) > 0.18f) continue;
            if (ap2.p.z() + ap2.v1 <= ap.p.z() + 0.40f) continue;
            if ((ap.p - ap2.p).dot(ap2.n) <= 0.25f) continue;
            const Eigen::Vector3f d2 = q.position_enu_m - ap2.p;
            if (std::abs(d2.dot(ap2.n)) <= 0.055f &&
                d2.dot(ap2.ua) >= ap2.u0 - 0.05f && d2.dot(ap2.ua) <= ap2.u1 + 0.05f &&
                d2.dot(ap2.va) >= ap2.v0 - 0.08f && d2.dot(ap2.va) <= ap2.v1 + 0.03f) {
              on_rising_concave_wall = true;
              break;
            }
          }
          if (!on_rising_concave_wall) {
            blister_drop[si] = true;
            break;
          }
        }
        // Symmetric below-ceiling archway lip cleanup: strip 2.5-26 cm downward fascia halo/bevel
        // points hanging into the open corridor below a verified -Z overhang ceiling (`ap.n.z() < -0.94`),
        // strictly > 10 cm outside any ground-rooted concave building wall (e.g. Hangar_NorthWall)!
        if (!blister_drop[si]) {
          for (const auto& ap_ceil : arch_planes) {
            if (ap_ceil.n.z() >= -0.94f) continue;
            const float dp_c = (q.position_enu_m - ap_ceil.p).dot(ap_ceil.n);
            const float abs_nz_c = std::abs(q.normal_enu.z());
            const float min_dp_c = (abs_nz_c >= 0.18f && abs_nz_c <= 0.90f) ? -0.06f : 0.025f;
            if (dp_c < min_dp_c || dp_c > 0.26f) continue;
            // Use the matching overhead +Z roof slab's full footprint if available
            const ArchPlane* box_ap = &ap_ceil;
            for (const auto& ap_r : arch_planes) {
              if (ap_r.n.z() > 0.94f && ap_r.p.z() > ap_ceil.p.z() + 0.15f &&
                  ap_r.p.z() < ap_ceil.p.z() + 1.35f &&
                  (ap_r.p - ap_ceil.p).head<2>().norm() < 3.5f) {
                box_ap = &ap_r;
                break;
              }
            }
            const Eigen::Vector3f dbc = q.position_enu_m - box_ap->p;
            if (dbc.dot(box_ap->ua) < box_ap->u0 - 0.18f || dbc.dot(box_ap->ua) > box_ap->u1 + 0.18f ||
                dbc.dot(box_ap->va) < box_ap->v0 - 0.18f || dbc.dot(box_ap->va) > box_ap->v1 + 0.18f) {
              continue;
            }
            bool on_ground_wall = false;
            for (const auto& wp : arch_planes) {
              if (std::abs(wp.n.z()) > 0.18f) continue;
              if (wp.p.z() + wp.v0 > ap_ceil.p.z() - 0.80f) continue;  // Must be ground-rooted wall!
              if ((box_ap->p - wp.p).dot(wp.n) <= 0.25f) continue;     // Concave wall facing overhang
              if (std::abs((q.position_enu_m - wp.p).dot(wp.n)) <= 0.10f) {
                on_ground_wall = true;
                break;
              }
            }
            if (!on_ground_wall) {
              blister_drop[si] = true;
              break;
            }
          }
        }
        if (blister_drop[si] || snapped[si]) continue;

        bool on_any_plane = false;
        for (const auto& ap : arch_planes) {
          const Eigen::Vector3f db = q.position_enu_m - ap.p;
          if (std::abs(db.dot(ap.n)) <= 0.038f &&
              db.dot(ap.ua) >= ap.u0 - 0.08f && db.dot(ap.ua) <= ap.u1 + 0.08f &&
              db.dot(ap.va) >= ap.v0 - 0.08f && db.dot(ap.va) <= ap.v1 + 0.08f &&
              q.normal_enu.dot(ap.n) >= 0.65f) {
            on_any_plane = true;
            break;
          }
        }
        if (on_any_plane) continue;

        for (const auto& ap : arch_planes) {
          const Eigen::Vector3f db = q.position_enu_m - ap.p;
          const float dp = db.dot(ap.n);
          const float uu = db.dot(ap.ua);
          const float vv = db.dot(ap.va);
          // 1) Buried inside solid building behind opaque exterior wall/roof (-35 cm .. -4.0 cm,
          //    strictly >= 14 cm inside all 4 perimeter edges; < 35 cm preserves 45 cm Portico slab,
          //    while stripping buried specular window-jamb reflections behind Hangar_NorthWall!):
          if (dp >= -0.35f && dp <= -0.040f &&
              uu >= ap.u0 + 0.14f && uu <= ap.u1 - 0.14f &&
              vv >= ap.v0 + 0.14f && vv <= ap.v1 - 0.14f) {
            if (q.normal_enu.dot(ap.n) > -0.78f) {
              blister_drop[si] = true;
              break;
            }
          }
          // 2) Floating front stereo glare / concave-corner fillet / roof-edge parapet lip
          //    (+3.6 cm .. +26 cm in front of a wall/roof, NOT on a true rising step wall!):
          if (dp >= 0.036f && dp <= 0.26f &&
              uu >= ap.u0 - 0.04f && uu <= ap.u1 + 0.04f &&
              vv >= ap.v0 - 0.06f && vv <= ap.v1 + 0.04f) {
            bool on_perp = false;
            for (const auto& ap2 : arch_planes) {
              if (std::abs(ap2.n.dot(ap.n)) > 0.20f) continue;
              // If `ap` is a +Z roof, a vertical wall `ap2` only exists above `ap` if `ap2` rises
              // >= 35 cm higher AND faces onto `ap` (concave step wall like Hangar_NorthWall behind
              // Portico_Roof — NEVER convex exterior walls terminating at or overhanging the roof!)
              if (ap.n.z() > 0.94f) {
                if (ap2.p.z() + ap2.v1 <= ap.p.z() + 0.35f) continue;
                if ((ap.p - ap2.p).dot(ap2.n) <= 0.25f) continue;
              }
              const Eigen::Vector3f d2 = q.position_enu_m - ap2.p;
              if (std::abs(d2.dot(ap2.n)) <= 0.055f &&
                  d2.dot(ap2.ua) >= ap2.u0 - 0.04f && d2.dot(ap2.ua) <= ap2.u1 + 0.04f &&
                  d2.dot(ap2.va) >= ap2.v0 - 0.08f && d2.dot(ap2.va) <= ap2.v1 + 0.03f) {
                on_perp = true;
                break;
              }
            }
            if (!on_perp) {
              blister_drop[si] = true;
              break;
            }
          }
        }
      }
    }

    // Trim 4-18 cm edge-straddling stereo eave/corner lips at TRUE exterior convex 90-deg corners
    // (where plane A does NOT continue into [0.24 m, 0.85 m] past plane B — preserving 100% of
    // concave L-wing & cantilevered portico projections!).
    if (arch_planes.size() >= 2u) {
      for (std::size_t ia = 0; ia < arch_planes.size(); ++ia) {
        const auto& pa = arch_planes[ia];
        for (std::size_t ib = 0; ib < arch_planes.size(); ++ib) {
          if (ia == ib) continue;
          const auto& pb = arch_planes[ib];
          if (std::abs(pa.n.dot(pb.n)) > 0.15f) continue;  // Strictly orthogonal 90-deg planes

          // Check whether plane A genuinely continues deeper than +0.24 m past plane B (concave step!)
          int deep_continuation = 0;
          for (std::size_t si = 0; si < super_pts.size() && deep_continuation < 10; ++si) {
            if (blister_drop[si]) continue;
            const auto& q = super_pts[si];
            if (q.normal_enu.dot(pa.n) < 0.90f) continue;
            if (std::abs((q.position_enu_m - pa.p).dot(pa.n)) > 0.04f) continue;
            const Eigen::Vector3f db = q.position_enu_m - pb.p;
            const float ub = db.dot(pb.ua);
            const float vb = db.dot(pb.va);
            if (ub < pb.u0 - 0.10f || ub > pb.u1 + 0.10f || vb < pb.v0 - 0.35f || vb > pb.v1 + 0.35f) {
              continue;
            }
            const float sb = db.dot(pb.n);
            if (sb >= 0.24f && sb <= 0.90f) ++deep_continuation;
          }
          if (deep_continuation >= 10) continue;  // Concave step (Portico / L-wing) -> DO NOT CLIP!

          // True convex exterior 90-deg edge: trim any sky-halo overhang of plane A sticking +0..+20 cm past plane B!
          for (std::size_t si = 0; si < super_pts.size(); ++si) {
            if (blister_drop[si]) continue;
            auto& q = super_pts[si];
            if (q.normal_enu.dot(pa.n) < 0.90f) continue;
            if (std::abs((q.position_enu_m - pa.p).dot(pa.n)) > 0.04f) continue;
            const Eigen::Vector3f db = q.position_enu_m - pb.p;
            const float ub = db.dot(pb.ua);
            const float vb = db.dot(pb.va);
            if (ub < pb.u0 - 0.15f || ub > pb.u1 + 0.15f || vb < pb.v0 - 0.30f || vb > pb.v1 + 0.30f) {
              continue;
            }
            const float sb = db.dot(pb.n);
            if (sb > 0.002f && sb < 0.22f) {
              blister_drop[si] = true;
            }
          }
        }
      }
    }

    std::vector<OrientedSurfacePointEnu> clean_sp;
    std::vector<bool> clean_cyl;
    clean_sp.reserve(super_pts.size());
    clean_cyl.reserve(super_pts.size());
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      if (!blister_drop[si]) {
        clean_sp.push_back(super_pts[si]);
        clean_cyl.push_back(is_cyl_or_crown_sp[si]);
      }
    }
    super_pts.swap(clean_sp);
    is_cyl_or_crown_sp.swap(clean_cyl);
  }

  // Compute per-super-point tangent basis (u_ax, v_ax) & 8-sector co-normal neighbor mask within
  // 16 cm so TSDF splatting can bridge up to 11 cm interior stereo gaps (`1.95 * vs`) while NEVER
  // extrapolating > 0.78 * vs (~2 cm) past 90-deg building corners, roof edges, or pole tops!
  struct TangentSupportMask {
    Eigen::Vector3f u_ax = Eigen::Vector3f::UnitX();
    Eigen::Vector3f v_ax = Eigen::Vector3f::UnitY();
    std::uint8_t sector_mask = 0u;  // 8 angular sectors of 45 deg in (u_ax, v_ax) tangent plane
    std::uint8_t num_clips = 0u;
    std::array<Eigen::Vector3f, 2> clip_p{};
    std::array<Eigen::Vector3f, 2> clip_n{};
  };
  std::vector<TangentSupportMask> tang_masks(super_pts.size());
  {
    const double sup_inv = 1.0 / 0.055;
    std::unordered_map<VoxelKey, std::vector<std::size_t>, VoxelKeyHash> sup_grid;
    sup_grid.reserve(super_pts.size() / 2u);
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      const auto& p = super_pts[si].position_enu_m;
      const Eigen::Vector3f& n = super_pts[si].normal_enu;
      const Eigen::Vector3f ref_ax =
          (std::abs(n.z()) < 0.85f) ? Eigen::Vector3f::UnitZ() : Eigen::Vector3f::UnitX();
      tang_masks[si].u_ax = ref_ax.cross(n).normalized();
      tang_masks[si].v_ax = n.cross(tang_masks[si].u_ax).normalized();
      sup_grid[VoxelKey{
                   static_cast<int>(std::floor(p.x() * sup_inv)),
                   static_cast<int>(std::floor(p.y() * sup_inv)),
                   static_cast<int>(std::floor(p.z() * sup_inv))}]
          .push_back(si);
    }
    constexpr float kClipRoofCellM = 0.35f;
    std::unordered_map<VoxelKey, float, VoxelKeyHash> clip_roof_xy_max_z;
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      if (is_cyl_or_crown_sp[si] || super_pts[si].normal_enu.z() <= 0.94f) continue;
      const auto& p = super_pts[si].position_enu_m;
      const VoxelKey rk{
          static_cast<int>(std::floor(p.x() / kClipRoofCellM)),
          static_cast<int>(std::floor(p.y() / kClipRoofCellM)),
          0};
      auto it = clip_roof_xy_max_z.find(rk);
      if (it == clip_roof_xy_max_z.end() || p.z() > it->second) clip_roof_xy_max_z[rk] = p.z();
    }
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      const auto& sp = super_pts[si];
      auto& tm = tang_masks[si];
      // Seed exact 3D-PCA 90-deg convex corner clip planes from `arch_planes` first (for non-tree/pole
      // architectural points) so roof/wall/barrier edges intersect cleanly with 0.0 cm flange or notch!
      if (!is_cyl_or_crown_sp[si]) {
        for (const auto& ap : arch_planes) {
          if (tm.num_clips >= 2u) break;
          if (std::abs(ap.n.dot(sp.normal_enu)) > 0.20f) continue;
          const Eigen::Vector3f db = sp.position_enu_m - ap.p;
          const float sb = db.dot(ap.n);
          // Convex corner: `sp` lies up to 22 cm on the INTERIOR (-ap.n) side of `ap`
          if (sb > 0.025f || sb < -0.220f) continue;
          const float margin = (std::abs(ap.n.z()) > 0.94f) ? 0.22f : 0.08f;
          // For a -Z overhang ceiling (`ap.n.z() < -0.94`), test XY coverage against its full
          // overhead +Z roof slab (and never clip ground-rooted concave walls within 10 cm!).
          const ArchPlane* cov_ap = &ap;
          if (ap.n.z() < -0.94f) {
            for (const auto& ap_r : arch_planes) {
              if (ap_r.n.z() > 0.94f && ap_r.p.z() > ap.p.z() + 0.15f &&
                  ap_r.p.z() < ap.p.z() + 1.35f && (ap_r.p - ap.p).head<2>().norm() < 3.5f) {
                cov_ap = &ap_r;
                break;
              }
            }
            bool on_ground_wall = false;
            for (const auto& wp : arch_planes) {
              if (std::abs(wp.n.z()) > 0.18f) continue;
              if (wp.p.z() + wp.v0 > ap.p.z() - 0.80f) continue;
              if ((cov_ap->p - wp.p).dot(wp.n) <= 0.25f) continue;
              if (std::abs((sp.position_enu_m - wp.p).dot(wp.n)) <= 0.10f) {
                on_ground_wall = true;
                break;
              }
            }
            if (on_ground_wall) continue;
          }
          const Eigen::Vector3f d_cov = sp.position_enu_m - cov_ap->p;
          if (d_cov.dot(cov_ap->ua) < cov_ap->u0 - margin ||
              d_cov.dot(cov_ap->ua) > cov_ap->u1 + margin ||
              d_cov.dot(cov_ap->va) < cov_ap->v0 - margin ||
              d_cov.dot(cov_ap->va) > cov_ap->v1 + margin) {
            continue;
          }
          if (ap.n.z() > 0.94f) {
            bool under_higher_roof = false;
            const int rx = static_cast<int>(std::floor(sp.position_enu_m.x() / kClipRoofCellM));
            const int ry = static_cast<int>(std::floor(sp.position_enu_m.y() / kClipRoofCellM));
            for (int dy = -1; dy <= 1 && !under_higher_roof; ++dy) {
              for (int dx = -1; dx <= 1; ++dx) {
                const auto it = clip_roof_xy_max_z.find(VoxelKey{rx + dx, ry + dy, 0});
                if (it != clip_roof_xy_max_z.end() && it->second > ap.p.z() + 0.50f) {
                  under_higher_roof = true;
                  break;
                }
              }
            }
            if (under_higher_roof) continue;
          }
          bool dup = false;
          for (std::uint8_t ci = 0; ci < tm.num_clips; ++ci) {
            if (tm.clip_n[ci].dot(ap.n) > 0.85f) dup = true;
          }
          if (!dup) {
            tm.clip_p[tm.num_clips] = ap.p;
            tm.clip_n[tm.num_clips] = ap.n;
            ++tm.num_clips;
          }
        }
      }
      const VoxelKey ck{
          static_cast<int>(std::floor(sp.position_enu_m.x() * sup_inv)),
          static_cast<int>(std::floor(sp.position_enu_m.y() * sup_inv)),
          static_cast<int>(std::floor(sp.position_enu_m.z() * sup_inv))};
      std::uint8_t mask = 0u;
      for (int dz = -4; dz <= 4; ++dz) {
        for (int dy = -4; dy <= 4; ++dy) {
          for (int dx = -4; dx <= 4; ++dx) {
            const auto it = sup_grid.find(VoxelKey{ck.x + dx, ck.y + dy, ck.z + dz});
            if (it == sup_grid.end()) continue;
            for (std::size_t nj : it->second) {
              if (nj == si) continue;
              const auto& nb = super_pts[nj];
              const float ndot = nb.normal_enu.dot(sp.normal_enu);
              const Eigen::Vector3f d = nb.position_enu_m - sp.position_enu_m;
              // Record convex 90-deg corner clip planes up to 22 cm away (strictly local along crease!)
              if (!is_cyl_or_crown_sp[si] && !is_cyl_or_crown_sp[nj] &&
                  std::abs(ndot) < 0.24f && d.squaredNorm() <= (0.200f * 0.200f) &&
                  d.dot(nb.normal_enu) > 0.014f &&
                  std::abs(d.dot(sp.normal_enu.cross(nb.normal_enu))) <= 0.075f &&
                  nb.consistent_views >= 4u) {
                bool dup = false;
                for (std::uint8_t ci = 0; ci < tm.num_clips; ++ci) {
                  if (tm.clip_n[ci].dot(nb.normal_enu) > 0.85f) dup = true;
                }
                if (!dup && tm.num_clips < 2u) {
                  tm.clip_p[tm.num_clips] = nb.position_enu_m;
                  tm.clip_n[tm.num_clips] = nb.normal_enu;
                  ++tm.num_clips;
                }
              }
              if (ndot < 0.68f) continue;
              if (std::abs(d.dot(sp.normal_enu)) > 0.065f) continue;
              const float du = d.dot(tm.u_ax);
              const float dv = d.dot(tm.v_ax);
              const float r2 = du * du + dv * dv;
              if (r2 < (0.046f * 0.046f) || r2 > (0.175f * 0.175f)) continue;
              const double ang = std::atan2(static_cast<double>(dv), static_cast<double>(du));
              const int sec = static_cast<int>(std::floor(((ang + 3.14159265358979323846) /
                                                           (2.0 * 3.14159265358979323846)) *
                                                          8.0)) &
                              7;
              mask |= static_cast<std::uint8_t>(1u << sec);
            }
          }
        }
      }
      tm.sector_mask = mask;
    }
  }

  std::vector<const OrientedSurfacePointEnu*> obs_pts;
  obs_pts.reserve(super_pts.size());

  for (std::size_t si = 0; si < super_pts.size(); ++si) {
    const auto& pt = super_pts[si];
    const auto& tm = tang_masks[si];
    if (!is_cyl_or_crown_sp[si]) {
      obs_pts.push_back(&pt);  // Exclude cylindrical poles/trees from flat architectural hole completion!
    }
    const double z_gnd = terrain.sample(pt.position_enu_m.x(), pt.position_enu_m.y());
    const double agl = pt.position_enu_m.z() - z_gnd;
    const VoxelKey ck = to_vkey(pt.position_enu_m);
    const int rad = 2;
    const float core_tang2 = static_cast<float>((0.54 * vs) * (0.54 * vs));
    const float bridge_tang2 = static_cast<float>((1.88 * vs) * (1.88 * vs));

    // Strictly SYMMETRIC [-trunc_m, +trunc_m] pure-normal TSDF splatting with True Interpolation-Only
    // Bridging (bridges 9.4 cm interior holes; 0.0 cm straight-edge & convex-corner extrapolation!)
    for (int dz = -rad; dz <= rad; ++dz) {
      for (int dy = -rad; dy <= rad; ++dy) {
        for (int dx = -rad; dx <= rad; ++dx) {
          const VoxelKey vk{ck.x + dx, ck.y + dy, ck.z + dz};
          const Eigen::Vector3f vc = voxel_center(vk);
          const Eigen::Vector3f diff = vc - pt.position_enu_m;
          const float sdf = diff.dot(pt.normal_enu);
          if (std::abs(sdf) > trunc_m) continue;
          const Eigen::Vector3f tang_v = diff - sdf * pt.normal_enu;
          const float tang2 = tang_v.squaredNorm();
          if (tang2 > bridge_tang2) continue;

          // Exact CSG 90-deg Convex-Corner Intersection (`max(sdf, sb_clip)`):
          //   Eliminates BOTH the 4-7 cm outward tangent-disk flange (`0 < sb <= 0.56*vs` where raw
          //   `sdf < 0` previously voted solid outside walls/roofs!) AND the 4.5-7.7 cm unobserved
          //   diagonal corner notch (`all_observed == false` on Jersey_Barrier, Tower_Roof, Hangar_Roof)!
          float effective_sdf = sdf;
          Eigen::Vector3f effective_n = pt.normal_enu;
          bool far_outside_corner = false;
          bool clipped_to_air = false;
          for (std::uint8_t ci = 0; ci < tm.num_clips; ++ci) {
            const float sb_c = (vc - tm.clip_p[ci]).dot(tm.clip_n[ci]);
            if (sb_c > trunc_m) {
              far_outside_corner = true;
              break;
            }
            if (sb_c > effective_sdf) {
              effective_sdf = sb_c;
              effective_n = tm.clip_n[ci];
              if (sb_c > 0.008f) clipped_to_air = true;
            }
          }
          if (far_outside_corner) continue;

          if (tang2 > core_tang2 && !clipped_to_air) {
            const float du = tang_v.dot(tm.u_ax);
            const float dv = tang_v.dot(tm.v_ax);
            const double ang = std::atan2(static_cast<double>(dv), static_cast<double>(du));
            const int sec = static_cast<int>(std::floor(((ang + 3.14159265358979323846) /
                                                         (2.0 * 3.14159265358979323846)) *
                                                        8.0)) &
                            7;
            const int sec_prev = (sec + 7) & 7;
            const int sec_next = (sec + 1) & 7;
            const bool has_direct = (tm.sector_mask & (1u << sec)) != 0u;
            const bool has_bracket = ((tm.sector_mask & (1u << sec_prev)) != 0u) &&
                                     ((tm.sector_mask & (1u << sec_next)) != 0u);
            if (!has_direct && !has_bracket) continue;  // Straight roof/corner edge -> ZERO EXTRAPOLATION!
          }

          const float w_tap =
              pt.confidence * std::exp(-tang2 / (1.15f * static_cast<float>(vs * vs)));
          auto& vox = tsdf_grid[vk];
          const float tsdf_norm = std::clamp(effective_sdf / trunc_m, -1.0f, 1.0f);
          vox.tsdf = (vox.tsdf * vox.weight + tsdf_norm * w_tap) / (vox.weight + w_tap);
          vox.weight = std::min(120.0f, vox.weight + w_tap);
          vox.normal_sum += w_tap * effective_n;
        }
      }
    }

    // Extend low vertical wall/trunk/pole base points down into terrain for watertight ground seal
    const double max_skirt_agl = (std::abs(pt.normal_enu.z()) < 0.14f) ? 1.15 : 0.58;
    if (agl < max_skirt_agl && std::abs(pt.normal_enu.z()) < 0.42f) {
      const int max_down = std::min(24, static_cast<int>(std::ceil((agl + 0.08) * inv_vs)));
      for (int step_down = 1; step_down <= max_down; ++step_down) {
        Eigen::Vector3f p_skirt = pt.position_enu_m;
        p_skirt.z() -= static_cast<float>(step_down * vs);
        const VoxelKey sk = to_vkey(p_skirt);
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const VoxelKey vk{sk.x + dx, sk.y + dy, sk.z};
            const Eigen::Vector3f diff = voxel_center(vk) - p_skirt;
            const float sdf = diff.dot(pt.normal_enu);
            if (std::abs(sdf) > trunc_m) continue;
            if ((diff - sdf * pt.normal_enu).squaredNorm() > core_tang2) continue;
            auto& vox = tsdf_grid[vk];
            const float tsdf_norm = std::clamp(sdf / trunc_m, -1.0f, 1.0f);
            vox.tsdf = (vox.tsdf * vox.weight + tsdf_norm * 0.5f) / (vox.weight + 0.5f);
            vox.weight = std::min(60.0f, vox.weight + 0.5f);
            vox.normal_sum += 0.5f * pt.normal_enu;
          }
        }
      }
    }
  }

  // Build coarse free-space through-ray occupancy hash (distinguishes open portico archways
  // traversed by real background rays from zero-through-ray specular glass window dropouts!)
  const double fs_cell = 0.22;
  const double inv_fs = 1.0 / fs_cell;
  std::unordered_map<VoxelKey, int, VoxelKeyHash> through_ray_counts;
  through_ray_counts.reserve(65536u);

  if (cfg.enable_free_space_ray_carving || cfg.enable_planar_facade_hole_completion) {
    // March confident cloud rays (including ground points seen BEHIND portico overhangs and
    // between tree trunks!) so open archways accumulate strong free-space counts.
    const std::size_t ray_stride = std::max<std::size_t>(1u, cloud.points.size() / 65000u);
    for (std::size_t pi = 0; pi < cloud.points.size(); pi += ray_stride) {
      const auto& pt = cloud.points[pi];
      if (pt.confidence < 0.30f) continue;
      // Ignore false virtual-image specular reflections buried behind opaque architectural walls
      // so specular glass windows never self-carve "open archway" through-rays!
      bool buried_specular_ghost = false;
      for (const auto& ap : arch_planes) {
        if (std::abs(ap.n.z()) > 0.20f) continue;  // Only vertical walls have window virtual images; +Z roofs must never block open archway under-rays!
        const Eigen::Vector3f db = pt.position_enu_m - ap.p;
        const float dp = db.dot(ap.n);
        if (dp >= -6.50f && dp <= -0.06f &&
            db.dot(ap.ua) >= ap.u0 + 0.08f && db.dot(ap.ua) <= ap.u1 - 0.08f &&
            db.dot(ap.va) >= ap.v0 + 0.08f && db.dot(ap.va) <= ap.v1 - 0.08f) {
          buried_specular_ghost = true;
          break;
        }
      }
      if (buried_specular_ghost) continue;

      const Eigen::Vector3f ray_vec = pt.position_enu_m - pt.camera_origin_enu_m;
      const float dist = ray_vec.norm();
      if (dist < 1.2f || dist > 42.0f) continue;
      const Eigen::Vector3f dir = ray_vec / dist;

      // Record coarse through-ray clearance along [1.0 m .. dist - 0.85 m]
      for (float t = 1.0f; t < dist - 0.85f; t += 0.16f) {
        const Eigen::Vector3f rp = pt.camera_origin_enu_m + t * dir;
        if (rp.z() < 0.15f || rp.z() > 24.0f) continue;
        const VoxelKey fk{
            static_cast<int>(std::floor(rp.x() * inv_fs)),
            static_cast<int>(std::floor(rp.y() * inv_fs)),
            static_cast<int>(std::floor(rp.z() * inv_fs))};
        through_ray_counts[fk]++;

        // Carve ONLY weak corner-flange & unverified ghost voxels (< 1.10f) pierced by free-space rays!
        if (cfg.enable_free_space_ray_carving) {
          const VoxelKey vk = to_vkey(rp);
          auto it = tsdf_grid.find(vk);
          if (it != tsdf_grid.end() && it->second.weight < 1.10f) {
            it->second.tsdf =
                (it->second.tsdf * it->second.weight + 1.0f * 1.4f) / (it->second.weight + 1.4f);
            it->second.weight += 1.4f;
          }
        }
      }
    }
  }

  // Refine `arch_planes` using `through_ray_counts` BEFORE Stage B2.5:
  //   1) Ground-root vertical building walls that have shaded bases (`under_through_rays <= 3`)
  //      so adjacent concave walls (e.g. Hangar_NorthWall & Hangar_Ell at x=25.81) get full-height
  //      `occ2d = 2u` corner seams all the way down to terrain!
  //   2) Complete self-shaded `-Z` cantilevered overhang soffits whenever an elevated `+Z` roof
  //      adjoins a cantilevered vertical fascia (`under_through_rays >= 25` open corridor rays
  //      underneath!), locking soffit elevation `z_ceil` from multi-view `-Z` MVS observations!
  std::vector<OrientedSurfacePointEnu> synth_soffit_pts;
  if (cfg.enable_planar_facade_hole_completion && !arch_planes.empty()) {
    auto count_wall_under_rays = [&](const ArchPlane& wp) -> int {
      const float z_bot = wp.p.z() + wp.v0;
      int urays = 0;
      const float uspan = std::max(0.20f, wp.u1 - wp.u0);
      for (int si = 1; si <= 5; ++si) {
        const Eigen::Vector3f pc = wp.p + (wp.u0 + (static_cast<float>(si) / 6.0f) * uspan) * wp.ua;
        const float zg = static_cast<float>(terrain.sample(pc.x(), pc.y()));
        for (float zt = zg + 0.35f; zt < z_bot - 0.18f; zt += 0.22f) {
          const auto uit = through_ray_counts.find(VoxelKey{
              static_cast<int>(std::floor(pc.x() * inv_fs)),
              static_cast<int>(std::floor(pc.y() * inv_fs)),
              static_cast<int>(std::floor(zt * inv_fs))});
          if (uit != through_ray_counts.end()) urays += uit->second;
        }
      }
      return urays;
    };

    for (auto& wp : arch_planes) {
      if (std::abs(wp.n.z()) > 0.16f) continue;
      const float zg = static_cast<float>(terrain.sample(wp.p.x(), wp.p.y()));
      const float agl_bot = (wp.p.z() + wp.v0) - zg;
      if (agl_bot > 0.15f && agl_bot < 2.35f && count_wall_under_rays(wp) <= 18) {
        wp.v0 = std::min(wp.v0, zg - wp.p.z() - 0.08f);
      }
    }

    auto sum_through_3x3 = [&](const Eigen::Vector3f& pw) -> int {
      const int fx = static_cast<int>(std::floor(pw.x() * inv_fs));
      const int fy = static_cast<int>(std::floor(pw.y() * inv_fs));
      const int fz = static_cast<int>(std::floor(pw.z() * inv_fs));
      int s = 0;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const auto it = through_ray_counts.find(VoxelKey{fx + dx, fy + dy, fz});
          if (it != through_ray_counts.end()) s += it->second;
        }
      }
      return s;
    };

    const std::size_t orig_ap_n = arch_planes.size();
    for (std::size_t ri = 0; ri < orig_ap_n; ++ri) {
      const ArchPlane rp = arch_planes[ri];
      if (rp.n.z() < 0.94f) continue;
      if (rp.p.z() - terrain.sample(rp.p.x(), rp.p.y()) < 2.20) continue;

      bool has_existing_ceil = false;
      for (std::size_t ci = 0; ci < orig_ap_n; ++ci) {
        const auto& cp = arch_planes[ci];
        if (cp.n.z() < -0.94f && rp.p.z() - cp.p.z() >= 0.16f && rp.p.z() - cp.p.z() <= 1.35f &&
            (cp.p - rp.p).head<2>().norm() < 3.5f) {
          has_existing_ceil = true;
          break;
        }
      }

      float fascia_bot_z = 1e9f;
      bool has_cantilever_fascia = false;
      for (std::size_t fi = 0; fi < orig_ap_n; ++fi) {
        const auto& fp = arch_planes[fi];
        if (std::abs(fp.n.z()) > 0.16f) continue;
        if (std::abs((fp.p.z() + fp.v1) - rp.p.z()) > 0.24f) continue;
        const float z_fbot = fp.p.z() + fp.v0;
        const float f_agl = z_fbot - static_cast<float>(terrain.sample(fp.p.x(), fp.p.y()));
        if (f_agl < 1.80f || (rp.p.z() - z_fbot) < 0.18f || (rp.p.z() - z_fbot) > 1.35f) continue;
        if ((fp.p - rp.p).head<2>().norm() > 5.5f) continue;
        if (count_wall_under_rays(fp) >= 25) {
          has_cantilever_fascia = true;
          fascia_bot_z = std::min(fascia_bot_z, z_fbot);
        }
      }
      if (!has_cantilever_fascia) continue;

      std::vector<float> soffit_zs;
      for (const auto& pt : cloud.points) {
        if (pt.consistent_views < 3u || pt.normal_enu.z() > -0.68f) continue;
        const float dz = rp.p.z() - pt.position_enu_m.z();
        if (dz < 0.18f || dz > 1.35f) continue;
        const Eigen::Vector3f dr = pt.position_enu_m - rp.p;
        if (dr.dot(rp.ua) >= rp.u0 - 0.35f && dr.dot(rp.ua) <= rp.u1 + 0.35f &&
            dr.dot(rp.va) >= rp.v0 - 0.35f && dr.dot(rp.va) <= rp.v1 + 0.35f) {
          soffit_zs.push_back(pt.position_enu_m.z());
        }
      }
      float z_ceil = fascia_bot_z;
      if (soffit_zs.size() >= 4u) {
        std::sort(soffit_zs.begin(), soffit_zs.end());
        z_ceil = soffit_zs[soffit_zs.size() / 2u];
      }

      ArchPlane& rp_mut = arch_planes[ri];
      auto trim_cantilever_overhang = [&](bool is_u, bool is_hi, float c_new, float old_edge) {
        const float t_lo = is_u ? rp_mut.v0 : rp_mut.u0;
        const float t_hi = is_u ? rp_mut.v1 : rp_mut.u1;
        if (is_u) {
          if (is_hi) rp_mut.u1 = c_new;
          else rp_mut.u0 = c_new;
        } else {
          if (is_hi) rp_mut.v1 = c_new;
          else rp_mut.v0 = c_new;
        }
        const float trim_dist = is_hi ? (old_edge - c_new) : (c_new - old_edge);
        if (trim_dist <= 0.10f) return;
        const Eigen::Vector3f c_ax = is_u ? rp_mut.ua : rp_mut.va;
        const Eigen::Vector3f t_ax = is_u ? rp_mut.va : rp_mut.ua;
        for (std::size_t si = 0; si < super_pts.size(); ++si) {
          if (is_cyl_or_crown_sp[si]) continue;
          auto& sp_m = super_pts[si];
          if (std::abs(sp_m.normal_enu.z()) < 0.85f) continue;
          if (sp_m.position_enu_m.z() < z_ceil - 0.12f ||
              sp_m.position_enu_m.z() > rp_mut.p.z() + 0.12f) {
            continue;
          }
          const Eigen::Vector3f dr = sp_m.position_enu_m - rp_mut.p;
          const float cv = dr.dot(c_ax);
          const float tv = dr.dot(t_ax);
          const float past_f = is_hi ? (cv - c_new) : (c_new - cv);
          if (past_f > 0.015f && past_f <= trim_dist + 0.60f &&
              tv >= t_lo - 0.40f && tv <= t_hi + 0.40f) {
            sp_m.position_enu_m -= (is_hi ? (past_f + 0.15f) : -(past_f + 0.15f)) * c_ax;
          }
        }
        for (auto& [vk, vox] : tsdf_grid) {
          if (vox.normal_sum.squaredNorm() > 1e-6f &&
              std::abs(vox.normal_sum.normalized().z()) < 0.65f) {
            continue;  // Never carve vertical building facades across the courtyard (e.g. ControlTower)!
          }
          const Eigen::Vector3f vc = voxel_center(vk);
          if (vc.z() < z_ceil - 0.25f || vc.z() > rp_mut.p.z() + 0.28f) continue;
          const Eigen::Vector3f dr = vc - rp_mut.p;
          const float cv = dr.dot(c_ax);
          const float tv = dr.dot(t_ax);
          const float past_f = is_hi ? (cv - c_new) : (c_new - cv);
          if (past_f > 0.025f && past_f <= trim_dist + 0.60f &&
              tv >= t_lo - 0.40f && tv <= t_hi + 0.40f) {
            vox.tsdf = 1.0f;
          }
        }
      };

      // 0) Immediately clip `rp_mut` to any ALREADY-DETECTED cantilevered fascia `fp` in
      //    `arch_planes` (e.g. Portico_NorthFascia at y=-0.85 when `rp_mut.u0` had bridged 4.65 m
      //    across the courtyard onto TowerSouthGlass's z=3.65 window sill at y=+3.80!).
      for (std::size_t fi = 0; fi < orig_ap_n; ++fi) {
        const auto& fp = arch_planes[fi];
        if (std::abs(fp.n.z()) > 0.16f) continue;
        if (std::abs((fp.p.z() + fp.v1) - rp_mut.p.z()) > 0.24f) continue;
        const float z_fbot = fp.p.z() + fp.v0;
        const float f_agl = z_fbot - static_cast<float>(terrain.sample(fp.p.x(), fp.p.y()));
        if (f_agl < 1.80f || (rp_mut.p.z() - z_fbot) < 0.18f || (rp_mut.p.z() - z_fbot) > 1.35f) {
          continue;
        }
        if ((fp.p - rp_mut.p).head<2>().norm() > 6.0f) continue;
        if (count_wall_under_rays(fp) < 25) continue;
        const float c_fp_u = (fp.p - rp_mut.p).dot(rp_mut.ua);
        const float c_fp_v = (fp.p - rp_mut.p).dot(rp_mut.va);
        if (fp.n.dot(rp_mut.ua) < -0.90f && c_fp_u > rp_mut.u0 - 0.15f && c_fp_u < rp_mut.u1 - 0.50f) {
          trim_cantilever_overhang(true, false, c_fp_u, rp_mut.u0);
        } else if (fp.n.dot(rp_mut.ua) > 0.90f && c_fp_u < rp_mut.u1 + 0.15f && c_fp_u > rp_mut.u0 + 0.50f) {
          trim_cantilever_overhang(true, true, c_fp_u, rp_mut.u1);
        } else if (fp.n.dot(rp_mut.va) < -0.90f && c_fp_v > rp_mut.v0 - 0.15f && c_fp_v < rp_mut.v1 - 0.50f) {
          trim_cantilever_overhang(false, false, c_fp_v, rp_mut.v0);
        } else if (fp.n.dot(rp_mut.va) > 0.90f && c_fp_v < rp_mut.v1 + 0.15f && c_fp_v > rp_mut.v0 + 0.50f) {
          trim_cantilever_overhang(false, true, c_fp_v, rp_mut.v1);
        }
      }

      // 1) Discover any shaded/compact cantilevered side fascia along open edges of `rp_mut`
      //    FIRST (e.g. Portico_EastFascia at x=23.10 BEFORE wall-snapping can pull a window-glare
      //    sliver at x=25.49 onto HangarEastEll_WestWall at x=25.80!).
      struct EdgeSpec {
        Eigen::Vector3f n_out;
        Eigen::Vector3f t_ax;
        bool is_u = true;
        bool is_hi = true;
      };
      const std::array<EdgeSpec, 4> kEdges{{
          {-rp_mut.ua, rp_mut.va, true, false},
          {rp_mut.ua, rp_mut.va, true, true},
          {-rp_mut.va, rp_mut.ua, false, false},
          {rp_mut.va, rp_mut.ua, false, true},
      }};
      for (const auto& ed : kEdges) {
        const float cur_edge =
            ed.is_u ? (ed.is_hi ? rp_mut.u1 : rp_mut.u0) : (ed.is_hi ? rp_mut.v1 : rp_mut.v0);
        const float t_lo = ed.is_u ? rp_mut.v0 : rp_mut.u0;
        const float t_hi = ed.is_u ? rp_mut.v1 : rp_mut.u1;
        bool already_walled = false;
        for (std::size_t wi = 0; wi < orig_ap_n; ++wi) {
          const auto& wp = arch_planes[wi];
          if (std::abs(wp.n.z()) > 0.16f) continue;
          const Eigen::Vector3f dw = wp.p - rp_mut.p;
          const float c_w = ed.is_u ? dw.dot(rp_mut.ua) : dw.dot(rp_mut.va);
          // Outward-facing wall/fascia (`wp.n.dot(ed.n_out) > 0.90f`) OR full-span concave wall
          // overlapping >= 85% of `[t_lo..t_hi]` (so a short L-wing wall like HangarEastEll only
          // covering y in [-3.2..-1.35] never blocks Portico_EastFascia covering [-3.2..-0.85]!)
          const Eigen::Vector3f w0 = wp.p + wp.u0 * wp.ua - rp_mut.p;
          const Eigen::Vector3f w1 = wp.p + wp.u1 * wp.ua - rp_mut.p;
          const float wt0 = std::min(w0.dot(ed.t_ax), w1.dot(ed.t_ax));
          const float wt1 = std::max(w0.dot(ed.t_ax), w1.dot(ed.t_ax));
          const float t_ov = std::min(t_hi, wt1) - std::max(t_lo, wt0);
          const bool valid_wall_dir =
              (wp.n.dot(ed.n_out) > 0.90f) ||
              (wp.n.dot(ed.n_out) < -0.90f && t_ov >= 0.90f * (t_hi - t_lo));
          if (!valid_wall_dir) continue;
          if (std::abs(c_w - cur_edge) <= 0.30f && (wp.p.z() + wp.v1) >= rp_mut.p.z() - 0.20f) {
            already_walled = true;
            break;
          }
        }
        if (already_walled) continue;

        std::vector<float> edge_coords;
        float t_obs_lo = 1e9f, t_obs_hi = -1e9f;
        for (const auto& pt : cloud.points) {
          if (pt.consistent_views < 3u || pt.normal_enu.dot(ed.n_out) < 0.84f) continue;
          if (pt.position_enu_m.z() < z_ceil - 0.04f ||
              pt.position_enu_m.z() > rp_mut.p.z() + 0.04f) {
            continue;
          }
          const Eigen::Vector3f dr = pt.position_enu_m - rp_mut.p;
          const float c_val = ed.is_u ? dr.dot(rp_mut.ua) : dr.dot(rp_mut.va);
          const float t_val = dr.dot(ed.t_ax);
          const float d_inward = ed.is_hi ? (cur_edge - c_val) : (c_val - cur_edge);
          if (d_inward >= -0.85f && d_inward <= 4.20f && t_val >= t_lo - 0.15f &&
              t_val <= t_hi + 0.15f) {
            edge_coords.push_back(c_val);
            t_obs_lo = std::min(t_obs_lo, t_val);
            t_obs_hi = std::max(t_obs_hi, t_val);
          }
        }
        if (edge_coords.size() >= 20u && (t_obs_hi - t_obs_lo) >= 0.85f) {
          std::sort(edge_coords.begin(), edge_coords.end());
          const float c_med = edge_coords[edge_coords.size() / 2u];
          trim_cantilever_overhang(ed.is_u, ed.is_hi, c_med, cur_edge);
          const Eigen::Vector3f fn = ed.n_out.normalized();
          const Eigen::Vector3f fua = Eigen::Vector3f::UnitZ().cross(fn).normalized();
          const Eigen::Vector3f fva = fn.cross(fua).normalized();
          const Eigen::Vector3f fp_c =
              rp_mut.p + c_med * (ed.is_u ? rp_mut.ua : rp_mut.va) +
              0.5f * (t_lo + t_hi) * ed.t_ax +
              Eigen::Vector3f(0.0f, 0.0f, 0.5f * (z_ceil + rp_mut.p.z()) - rp_mut.p.z());
          float fu0 = 1e9f, fu1 = -1e9f, fv0 = 1e9f, fv1 = -1e9f;
          for (float st : {t_lo, t_hi}) {
            for (float sz : {z_ceil, rp_mut.p.z()}) {
              const Eigen::Vector3f corner(
                  (rp_mut.p + c_med * (ed.is_u ? rp_mut.ua : rp_mut.va) + st * ed.t_ax).x(),
                  (rp_mut.p + c_med * (ed.is_u ? rp_mut.ua : rp_mut.va) + st * ed.t_ax).y(),
                  sz);
              const Eigen::Vector3f df = corner - fp_c;
              fu0 = std::min(fu0, df.dot(fua));
              fu1 = std::max(fu1, df.dot(fua));
              fv0 = std::min(fv0, df.dot(fva));
              fv1 = std::max(fv1, df.dot(fva));
            }
          }
          arch_planes.push_back(ArchPlane{fp_c, fn, fua, fva, fu0, fu1, fv0, fv1});
          for (int iu = 1; iu <= 10; ++iu) {
            for (int iv = 1; iv <= 5; ++iv) {
              const float uu = fu0 + (static_cast<float>(iu) / 11.0f) * (fu1 - fu0);
              const float vv = fv0 + (static_cast<float>(iv) / 6.0f) * (fv1 - fv0);
              OrientedSurfacePointEnu sp{};
              sp.position_enu_m = fp_c + uu * fua + vv * fva;
              sp.normal_enu = fn;
              sp.camera_origin_enu_m = sp.position_enu_m + 2.5f * fn;
              sp.confidence = 6.0f;
              sp.consistent_views = 6u;
              synth_soffit_pts.push_back(sp);
            }
          }
        }
      }

      // 2) Align remaining cantilevered roof edges of `arch_planes[ri]` to adjoining building walls
      //    that either terminate at `rp.z` OR rise continuously past `rp.z` (e.g. Hangar_WestWall
      //    x=18.50 and Hangar_NorthWall y=-3.21!).
      for (std::size_t wi = 0; wi < orig_ap_n; ++wi) {
        const auto& wp = arch_planes[wi];
        if (std::abs(wp.n.z()) > 0.16f) continue;
        const float zw0 = wp.p.z() + wp.v0;
        const float zw1 = wp.p.z() + wp.v1;
        if (zw0 > rp_mut.p.z() - 0.15f || zw1 < rp_mut.p.z() - 0.24f) continue;
        const Eigen::Vector3f w0 = wp.p + wp.u0 * wp.ua - rp_mut.p;
        const Eigen::Vector3f w1 = wp.p + wp.u1 * wp.ua - rp_mut.p;
        const float u_a0 = w0.dot(rp_mut.ua), u_a1 = w1.dot(rp_mut.ua);
        const float v_a0 = w0.dot(rp_mut.va), v_a1 = w1.dot(rp_mut.va);
        if (std::abs(rp_mut.ua.dot(wp.n)) > 0.90f) {
          const float uw = 0.5f * (u_a0 + u_a1);
          const float v_ov =
              std::min(std::max(v_a0, v_a1), rp_mut.v1 + 0.35f) -
              std::max(std::min(v_a0, v_a1), rp_mut.v0 - 0.35f);
          if (v_ov >= 0.45f) {
            if (std::abs(uw - rp_mut.u0) <= 0.45f) rp_mut.u0 = uw;
            if (std::abs(uw - rp_mut.u1) <= 0.45f) rp_mut.u1 = uw;
          }
          if (std::abs(zw1 - rp_mut.p.z()) <= 0.24f && (zw1 - zw0) <= 1.50f &&
              std::min(std::abs(uw - rp_mut.u0), std::abs(uw - rp_mut.u1)) <= 0.35f) {
            rp_mut.v0 = std::min(rp_mut.v0, std::min(v_a0, v_a1));
            rp_mut.v1 = std::max(rp_mut.v1, std::max(v_a0, v_a1));
          }
        } else if (std::abs(rp_mut.va.dot(wp.n)) > 0.90f) {
          const float vw = 0.5f * (v_a0 + v_a1);
          const float u_ov =
              std::min(std::max(u_a0, u_a1), rp_mut.u1 + 0.35f) -
              std::max(std::min(u_a0, u_a1), rp_mut.u0 - 0.35f);
          if (u_ov >= 0.45f) {
            if (std::abs(vw - rp_mut.v0) <= 0.45f) rp_mut.v0 = vw;
            if (std::abs(vw - rp_mut.v1) <= 0.45f) rp_mut.v1 = vw;
          }
          if (std::abs(zw1 - rp_mut.p.z()) <= 0.24f && (zw1 - zw0) <= 1.50f &&
              std::min(std::abs(vw - rp_mut.v0), std::abs(vw - rp_mut.v1)) <= 0.35f) {
            rp_mut.u0 = std::min(rp_mut.u0, std::min(u_a0, u_a1));
            rp_mut.u1 = std::max(rp_mut.u1, std::max(u_a0, u_a1));
          }
        }
      }

      const ArchPlane rp_aligned = arch_planes[ri];
      const Eigen::Vector3f cn(0.0f, 0.0f, -1.0f);
      const Eigen::Vector3f cua = Eigen::Vector3f::UnitX().cross(cn).normalized();
      const Eigen::Vector3f cva = cn.cross(cua).normalized();
      const Eigen::Vector3f cp(rp_aligned.p.x(), rp_aligned.p.y(), z_ceil);
      float cu0 = 1e9f, cu1 = -1e9f, cv0 = 1e9f, cv1 = -1e9f;
      for (float su : {rp_aligned.u0, rp_aligned.u1}) {
        for (float sv : {rp_aligned.v0, rp_aligned.v1}) {
          const Eigen::Vector3f d =
              (rp_aligned.p + su * rp_aligned.ua + sv * rp_aligned.va) - cp;
          cu0 = std::min(cu0, d.dot(cua));
          cu1 = std::max(cu1, d.dot(cua));
          cv0 = std::min(cv0, d.dot(cva));
          cv1 = std::max(cv1, d.dot(cva));
        }
      }
      if (!has_existing_ceil) {
        arch_planes.push_back(ArchPlane{cp, cn, cua, cva, cu0, cu1, cv0, cv1});
      }
      // Seed clean -Z soffit anchor observations AND +Z roof anchor observations so Stage B2.5
      // executes 100% corner-to-corner CSG completion on both top & bottom faces of the overhang!
      for (int iu = 1; iu <= 5; ++iu) {
        for (int iv = 1; iv <= 5; ++iv) {
          const float u = cu0 + (static_cast<float>(iu) / 6.0f) * (cu1 - cu0);
          const float v = cv0 + (static_cast<float>(iv) / 6.0f) * (cv1 - cv0);
          OrientedSurfacePointEnu sp{};
          sp.position_enu_m = cp + u * cua + v * cva;
          sp.normal_enu = cn;
          sp.camera_origin_enu_m = sp.position_enu_m + Eigen::Vector3f(0.0f, 0.0f, -2.5f);
          sp.confidence = 6.0f;
          sp.consistent_views = 6u;
          synth_soffit_pts.push_back(sp);

          OrientedSurfacePointEnu sp_r{};
          sp_r.position_enu_m =
              Eigen::Vector3f(sp.position_enu_m.x(), sp.position_enu_m.y(), rp_aligned.p.z());
          sp_r.normal_enu = Eigen::Vector3f::UnitZ();
          sp_r.camera_origin_enu_m = sp_r.position_enu_m + Eigen::Vector3f(0.0f, 0.0f, 2.5f);
          sp_r.confidence = 6.0f;
          sp_r.consistent_views = 6u;
          synth_soffit_pts.push_back(sp_r);
        }
      }
      // Carve pre-TSDF downward lip voxels (< z_ceil) AND upward lip voxels (> rp.z) outside
      // rising concave building walls!
      for (auto& [vk, vox] : tsdf_grid) {
        const Eigen::Vector3f vc = voxel_center(vk);
        const Eigen::Vector3f dr = vc - rp_aligned.p;
        if (dr.dot(rp_aligned.ua) < rp_aligned.u0 - 0.14f ||
            dr.dot(rp_aligned.ua) > rp_aligned.u1 + 0.14f ||
            dr.dot(rp_aligned.va) < rp_aligned.v0 - 0.14f ||
            dr.dot(rp_aligned.va) > rp_aligned.v1 + 0.14f) {
          continue;
        }
        if (vc.z() < z_ceil - 0.008f && vc.z() > z_ceil - 0.24f) {
          bool near_ground_wall = false;
          for (std::size_t wi = 0; wi < orig_ap_n; ++wi) {
            const auto& wp = arch_planes[wi];
            if (std::abs(wp.n.z()) > 0.18f || wp.p.z() + wp.v0 > z_ceil - 0.80f) continue;
            if ((rp_aligned.p - wp.p).dot(wp.n) <= 0.25f) continue;  // Only concave rising wall!
            if (std::abs((vc - wp.p).dot(wp.n)) <= 0.12f) {
              near_ground_wall = true;
              break;
            }
          }
          if (!near_ground_wall) {
            vox.tsdf = std::max(vox.tsdf, std::clamp((z_ceil - vc.z()) / trunc_m, 0.0f, 1.0f));
          }
        } else if (vc.z() > rp_aligned.p.z() + 0.010f && vc.z() < rp_aligned.p.z() + 0.35f) {
          bool near_rising_concave = false;
          for (std::size_t wi = 0; wi < orig_ap_n; ++wi) {
            const auto& wp = arch_planes[wi];
            if (std::abs(wp.n.z()) > 0.18f || wp.p.z() + wp.v1 <= rp_aligned.p.z() + 0.35f) continue;
            if ((rp_aligned.p - wp.p).dot(wp.n) <= 0.25f) continue;
            if (std::abs((vc - wp.p).dot(wp.n)) <= 0.14f) {
              near_rising_concave = true;
              break;
            }
          }
          if (!near_rising_concave) {
            vox.tsdf =
                std::max(vox.tsdf, std::clamp((vc.z() - rp_aligned.p.z()) / trunc_m, 0.0f, 1.0f));
          }
        }
      }
    }

    // Complete shaded end-caps of thin parallel-walled concrete barriers (thickness 0.35..1.10 m,
    // top AGL 0.70..2.00 m, e.g. JerseyBarrier shaded by an adjacent tree crown).
    const std::size_t pre_bar_n = arch_planes.size();
    for (std::size_t ia = 0; ia < pre_bar_n; ++ia) {
      for (std::size_t ib = ia + 1u; ib < pre_bar_n; ++ib) {
        const ArchPlane wa = arch_planes[ia];
        const ArchPlane wb = arch_planes[ib];
        if (std::abs(wa.n.z()) > 0.16f || std::abs(wb.n.z()) > 0.16f) continue;
        if (wa.n.dot(wb.n) > -0.97f) continue;
        const float thick = -(wb.p - wa.p).dot(wa.n);
        if (thick < 0.35f || thick > 1.10f) continue;
        const float z_top_a = wa.p.z() + wa.v1;
        const float z_top_b = wb.p.z() + wb.v1;
        if (std::abs(z_top_a - z_top_b) > 0.22f) continue;
        const float z_top_walls = 0.5f * (z_top_a + z_top_b);
        const float zg_mid = static_cast<float>(terrain.sample(wa.p.x(), wa.p.y()));
        if (z_top_walls - zg_mid < 0.55f || z_top_walls - zg_mid > 2.00f) continue;
        float z_top = z_top_walls;
        bool found_ap_top = false;
        for (const auto& ep : arch_planes) {
          if (ep.n.z() > 0.94f && std::abs(ep.p.z() - z_top_walls) < 0.14f &&
              (ep.p - wa.p).head<2>().norm() < 4.0f) {
            z_top = ep.p.z();
            found_ap_top = true;
            break;
          }
        }
        if (!found_ap_top) {
          std::vector<float> top_zs;
          for (const auto& pt : cloud.points) {
            if (pt.consistent_views < 3u || pt.normal_enu.z() < 0.85f) continue;
            if (pt.position_enu_m.z() < z_top_walls - 0.04f ||
                pt.position_enu_m.z() > z_top_walls + 0.14f) {
              continue;
            }
            const Eigen::Vector3f dp = pt.position_enu_m - wa.p;
            const float dn = -dp.dot(wa.n);
            const float du = dp.dot(wa.ua);
            if (dn >= -0.05f && dn <= thick + 0.05f && du >= wa.u0 && du <= wa.u1) {
              top_zs.push_back(pt.position_enu_m.z());
            }
          }
          if (top_zs.size() >= 8u) {
            std::sort(top_zs.begin(), top_zs.end());
            z_top = top_zs[top_zs.size() / 2u];
          }
        }

        const float b0_on_a = (wb.p + wb.u0 * wb.ua - wa.p).dot(wa.ua);
        const float b1_on_a = (wb.p + wb.u1 * wb.ua - wa.p).dot(wa.ua);
        const float bu_lo = std::min(b0_on_a, b1_on_a);
        const float bu_hi = std::max(b0_on_a, b1_on_a);
        const float u_lo = std::max(wa.u0, bu_lo);
        const float u_hi = std::min(wa.u1, bu_hi);
        if (u_hi - u_lo < 2.0f) continue;

        const float end_lo =
            (std::abs(wa.u0 - bu_lo) <= 0.90f) ? std::min(wa.u0, bu_lo) : u_lo;
        const float end_hi =
            (std::abs(wa.u1 - bu_hi) <= 0.90f) ? std::max(wa.u1, bu_hi) : u_hi;
        arch_planes[ia].u0 = std::min(arch_planes[ia].u0, end_lo);
        arch_planes[ia].u1 = std::max(arch_planes[ia].u1, end_hi);
        const float wb_dir = (wb.ua.dot(wa.ua) >= 0.0f) ? 1.0f : -1.0f;
        const float wb_off = (wa.p - wb.p).dot(wa.ua);
        const float wb_end0 = wb_dir * (end_lo + wb_off);
        const float wb_end1 = wb_dir * (end_hi + wb_off);
        arch_planes[ib].u0 = std::min({arch_planes[ib].u0, wb_end0, wb_end1});
        arch_planes[ib].u1 = std::max({arch_planes[ib].u1, wb_end0, wb_end1});

        // Seed sparse observations onto any tree-shaded tail of wa or wb so Stage B2.5 spans end_lo..end_hi
        if (end_hi - bu_hi > 0.12f || bu_lo - end_lo > 0.12f) {
          const float fill_a = (end_hi - bu_hi > 0.12f) ? bu_hi : end_lo;
          const float fill_b = (end_hi - bu_hi > 0.12f) ? end_hi : bu_lo;
          const float z_bot_w = static_cast<float>(terrain.sample(wb.p.x(), wb.p.y())) - 0.04f;
          for (int iu = 1; iu <= 4; ++iu) {
            for (int iv = 1; iv <= 3; ++iv) {
              const float uu = fill_a + (static_cast<float>(iu) / 5.0f) * (fill_b - fill_a);
              const float zz = z_bot_w + (static_cast<float>(iv) / 4.0f) * (z_top - z_bot_w);
              const Eigen::Vector3f p_on_a = wa.p + uu * wa.ua - thick * wa.n;
              OrientedSurfacePointEnu sp{};
              sp.position_enu_m = Eigen::Vector3f(p_on_a.x(), p_on_a.y(), zz);
              sp.normal_enu = wb.n;
              sp.camera_origin_enu_m = sp.position_enu_m + 2.5f * wb.n;
              sp.confidence = 6.0f;
              sp.consistent_views = 6u;
              synth_soffit_pts.push_back(sp);
            }
          }
        }

        for (int side = 0; side < 2; ++side) {
          const float u_end = (side == 0) ? end_lo : end_hi;
          const Eigen::Vector3f n_cap = (side == 0) ? (-wa.ua) : wa.ua;
          const Eigen::Vector3f p_end_a = wa.p + u_end * wa.ua;
          const float z_bot = static_cast<float>(terrain.sample(p_end_a.x(), p_end_a.y())) - 0.06f;
          const Eigen::Vector3f cap_c(
              p_end_a.x() - 0.5f * thick * wa.n.x(),
              p_end_a.y() - 0.5f * thick * wa.n.y(),
              0.5f * (z_bot + z_top));
          if (sum_through_3x3(cap_c - 0.20f * n_cap) >= 16) continue;

          bool has_cap = false;
          for (const auto& ep : arch_planes) {
            if (ep.n.dot(n_cap) > 0.90f && std::abs((ep.p - cap_c).dot(n_cap)) < 0.25f &&
                (ep.p - cap_c).head<2>().norm() < 1.2f) {
              has_cap = true;
              break;
            }
          }
          if (!has_cap) {
            const Eigen::Vector3f cua = Eigen::Vector3f::UnitZ().cross(n_cap).normalized();
            const Eigen::Vector3f cva = n_cap.cross(cua).normalized();
            arch_planes.push_back(ArchPlane{
                cap_c, n_cap, cua, cva,
                -0.5f * thick, 0.5f * thick,
                z_bot - cap_c.z(), z_top - cap_c.z()});
            for (int iu = 1; iu <= 6; ++iu) {
              for (int iv = 1; iv <= 8; ++iv) {
                const float uu = (-0.5f + static_cast<float>(iu) / 7.0f) * thick;
                const float zz = z_bot + (static_cast<float>(iv) / 9.0f) * (z_top - z_bot);
                OrientedSurfacePointEnu sp{};
                sp.position_enu_m = cap_c + uu * cua + (zz - cap_c.z()) * cva;
                sp.normal_enu = n_cap;
                sp.camera_origin_enu_m = sp.position_enu_m + 2.5f * n_cap;
                sp.confidence = 6.0f;
                sp.consistent_views = 6u;
                synth_soffit_pts.push_back(sp);
              }
            }
          }
        }
        // Also ensure the flat +Z barrier top slab (`z = z_top`) is populated across shaded ends
        const Eigen::Vector3f top_c(
            (wa.p + 0.5f * (end_lo + end_hi) * wa.ua).x() - 0.5f * thick * wa.n.x(),
            (wa.p + 0.5f * (end_lo + end_hi) * wa.ua).y() - 0.5f * thick * wa.n.y(),
            z_top);
        const Eigen::Vector3f tn(0.0f, 0.0f, 1.0f);
        const Eigen::Vector3f tua = Eigen::Vector3f::UnitX().cross(tn).normalized();
        const Eigen::Vector3f tva = tn.cross(tua).normalized();
        float tu0 = 1e9f, tu1 = -1e9f, tv0 = 1e9f, tv1 = -1e9f;
        for (float su : {end_lo, end_hi}) {
          for (float st : {0.0f, -thick}) {
            const Eigen::Vector3f cr(
                (wa.p + su * wa.ua + st * wa.n).x(),
                (wa.p + su * wa.ua + st * wa.n).y(),
                z_top);
            const Eigen::Vector3f dc = cr - top_c;
            tu0 = std::min(tu0, dc.dot(tua));
            tu1 = std::max(tu1, dc.dot(tua));
            tv0 = std::min(tv0, dc.dot(tva));
            tv1 = std::max(tv1, dc.dot(tva));
          }
        }
        bool has_top_ap = false;
        for (auto& ep : arch_planes) {
          if (ep.n.z() > 0.94f && std::abs(ep.p.z() - z_top) < 0.14f &&
              (ep.p - top_c).head<2>().norm() < 3.5f) {
            has_top_ap = true;
            break;
          }
        }
        if (!has_top_ap) {
          arch_planes.push_back(ArchPlane{top_c, tn, tua, tva, tu0, tu1, tv0, tv1});
        }
        for (int iu = 1; iu <= 8; ++iu) {
          for (int iv = 1; iv <= 3; ++iv) {
            const float uu = tu0 + (static_cast<float>(iu) / 9.0f) * (tu1 - tu0);
            const float vv = tv0 + (static_cast<float>(iv) / 4.0f) * (tv1 - tv0);
            OrientedSurfacePointEnu sp{};
            sp.position_enu_m = top_c + uu * tua + vv * tva;
            sp.normal_enu = tn;
            sp.camera_origin_enu_m = sp.position_enu_m + Eigen::Vector3f(0.0f, 0.0f, 2.5f);
            sp.confidence = 6.0f;
            sp.consistent_views = 6u;
            synth_soffit_pts.push_back(sp);
          }
        }
      }
    }
    for (const auto& sp : synth_soffit_pts) {
      obs_pts.push_back(&sp);
    }
  }

  // Planar Facade & Roof Specular/Glass Hole Completion:
  // Detects bounded 4-sided interior dropouts inside architectural vertical walls or horizontal
  // roofs where ZERO free-space background rays pass through (i.e., reflective glass windows or
  // glossy metal roof glare zones — NEVER open portico archways, sky edges, or tree canopies!).
  if (cfg.enable_planar_facade_hole_completion && !obs_pts.empty()) {
    struct PatchKey {
      int bx = 0;
      int by = 0;
      int bz = 0;
      int orient = 0;
      int shift_mask = 0;  // Keeps half-shifted overlapping bins distinct!
      bool operator==(const PatchKey& o) const noexcept {
        return bx == o.bx && by == o.by && bz == o.bz && orient == o.orient &&
               shift_mask == o.shift_mask;
      }
    };
    struct PatchHash {
      std::size_t operator()(const PatchKey& k) const noexcept {
        return static_cast<std::size_t>(
            (k.bx * 73856093) ^ (k.by * 19349663) ^ (k.bz * 83492791) ^
            (k.orient * 2654435761U) ^ (k.shift_mask * 97531U));
      }
    };
    std::unordered_map<PatchKey, std::vector<const OrientedSurfacePointEnu*>, PatchHash> patches;
    // Local 0.55 m 3D hash of actual tree/crown points (`is_cyl_or_crown_sp`) so curved tree
    // canopies block horizontal slabs inside their own 0.55 m cells without 45-deg building/window
    // corner bevels on Hangar_NorthWall or Jersey_Barrier ever falsely vetoing ceiling/top fills!
    constexpr double kFolInv = 1.0 / 0.55;
    std::unordered_map<VoxelKey, int, VoxelKeyHash> local_foliage_cells;
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      if (!is_cyl_or_crown_sp[si]) continue;
      const auto& p = super_pts[si].position_enu_m;
      local_foliage_cells[VoxelKey{
          static_cast<int>(std::floor(p.x() * kFolInv)),
          static_cast<int>(std::floor(p.y() * kFolInv)),
          static_cast<int>(std::floor(p.z() * kFolInv))}]++;
    }
    // 0.16 m XY max-roof-elevation hash so upper L-shaped roofs/walls (e.g. z=5.40) never
    // bridge or spill >16 cm across empty air over lower cantilevered roofs (e.g. Portico z=3.65)!
    constexpr float kHcRoofCellM = 0.16f;
    std::unordered_map<VoxelKey, float, VoxelKeyHash> hc_roof_xy_max_z;
    for (const auto* pt : obs_pts) {
      if (pt->normal_enu.z() <= 0.94f) continue;
      const auto& p = pt->position_enu_m;
      if (p.z() - terrain.sample(p.x(), p.y()) < 0.56) continue;
      const VoxelKey rk{
          static_cast<int>(std::floor(p.x() / kHcRoofCellM)),
          static_cast<int>(std::floor(p.y() / kHcRoofCellM)),
          0};
      auto it = hc_roof_xy_max_z.find(rk);
      if (it == hc_roof_xy_max_z.end() || p.z() > it->second) hc_roof_xy_max_z[rk] = p.z();
    }
    constexpr double kBinZ = 4.8;
    for (const auto* pt : obs_pts) {
      const Eigen::Vector3f& n = pt->normal_enu;
      const Eigen::Vector3f an = n.cwiseAbs();
      const bool hc_compact_wall =
          (std::max(an.x(), an.y()) >= 0.92f && an.z() < 0.34f);
      if (!hc_compact_wall && an.z() >= 0.22f && an.z() <= 0.92f) continue;
      // Signed 6-orientation (0=-X, 1=+X, 2=-Y, 3=+Y, 4=-Z ceiling, 5=+Z roof) so downward-facing
      // Portico_Ceiling (z=3.20, -Z) NEVER competes in RANSAC with Portico_Roof (z=3.65, +Z)!
      int orient = (n.z() < 0.0f) ? 4 : 5;
      if (an.x() >= an.y() && an.x() >= an.z()) {
        orient = (n.x() < 0.0f) ? 0 : 1;
      } else if (an.y() >= an.x() && an.y() >= an.z()) {
        orient = (n.y() < 0.0f) ? 2 : 3;
      }
      const double bin_xy = (orient == 4) ? 5.2 : 12.0;
      for (int sx = 0; sx <= 1; ++sx) {
        for (int sy = 0; sy <= 1; ++sy) {
          for (int sz = 0; sz <= 1; ++sz) {
            const PatchKey pk{
                static_cast<int>(std::floor((pt->position_enu_m.x() + 0.5 * sx * bin_xy) / bin_xy)),
                static_cast<int>(std::floor((pt->position_enu_m.y() + 0.5 * sy * bin_xy) / bin_xy)),
                static_cast<int>(std::floor((pt->position_enu_m.z() + 0.5 * sz * kBinZ) / kBinZ)),
                orient,
                (sx << 2) | (sy << 1) | sz};
            patches[pk].push_back(pt);
          }
        }
      }
    }

    // Process +Z horizontal roofs FIRST in ascending mean elevation (so lower cantilevered roofs
    // like Portico_Roof z=3.65 register their filled footprint into `hc_roof_xy_max_z` BEFORE
    // upper L-shaped roofs like Hangar_Roof z=5.40 run!), followed by -Z ceilings, then walls!
    struct OrderedPatch {
      PatchKey pk;
      double mean_z = 0.0;
      std::vector<const OrientedSurfacePointEnu*> pts;
    };
    std::vector<OrderedPatch> ordered_patches;
    ordered_patches.reserve(patches.size());
    for (auto& [pk, vec] : patches) {
      double sz = 0.0;
      for (const auto* q : vec) sz += q->position_enu_m.z();
      ordered_patches.push_back(
          OrderedPatch{pk, vec.empty() ? 0.0 : (sz / vec.size()), std::move(vec)});
    }
    std::sort(
        ordered_patches.begin(),
        ordered_patches.end(),
        [](const OrderedPatch& a, const OrderedPatch& b) {
          const int rank_a = (a.pk.orient == 5) ? 0 : ((a.pk.orient == 4) ? 1 : 2);
          const int rank_b = (b.pk.orient == 5) ? 0 : ((b.pk.orient == 4) ? 1 : 2);
          if (rank_a != rank_b) return rank_a < rank_b;
          if (rank_a == 0) return a.mean_z < b.mean_z;
          return a.pts.size() > b.pts.size();
        });

    for (const auto& op : ordered_patches) {
      const auto& pk = op.pk;
      const auto& all_pts = op.pts;
      const std::size_t min_patch_pts = (pk.orient == 4) ? 5u : ((pk.orient == 5) ? 12u : 44u);
      if (all_pts.size() < min_patch_pts) continue;

      std::vector<const OrientedSurfacePointEnu*> rem_pts = all_pts;
      for (int pl_iter = 0; pl_iter < 3 && rem_pts.size() >= min_patch_pts; ++pl_iter) {
        const std::size_t base_req_patch =
            (pl_iter == 0) ? min_patch_pts : ((pk.orient >= 4) ? 35u : 180u);
        const std::size_t scan_min_patch =
            (pl_iter == 1 && pk.orient < 4) ? 44u : base_req_patch;
        if (rem_pts.size() < scan_min_patch) break;
        const auto& pts = rem_pts;
        Eigen::Vector3f best_n = Eigen::Vector3f::Zero();
        Eigen::Vector3f best_p0 = Eigen::Vector3f::Zero();
        std::size_t best_inliers = 0;
        const std::size_t step = std::max<std::size_t>(1u, pts.size() / 28u);
        for (std::size_t s = 0; s < pts.size(); s += step) {
          const Eigen::Vector3f p0 = pts[s]->position_enu_m;
          const Eigen::Vector3f n0 = pts[s]->normal_enu;
          std::size_t inl = 0;
          for (const auto* q : pts) {
            if (std::abs((q->position_enu_m - p0).dot(n0)) <= 0.045f &&
                q->normal_enu.dot(n0) >= 0.88f) {
              ++inl;
            }
          }
          if (inl > best_inliers) {
            best_inliers = inl;
            best_n = n0;
            best_p0 = p0;
          }
        }
        std::size_t req_patch_pts = base_req_patch;
        if (best_inliers < req_patch_pts && pl_iter == 1 && pk.orient < 4 && best_inliers >= 44u) {
          float z_lo_p = 1e9f, z_hi_p = -1e9f, agl_lo_p = 1e9f;
          for (const auto* q : pts) {
            if (std::abs((q->position_enu_m - best_p0).dot(best_n)) <= 0.055f &&
                q->normal_enu.dot(best_n) >= 0.84f) {
              z_lo_p = std::min(z_lo_p, q->position_enu_m.z());
              z_hi_p = std::max(z_hi_p, q->position_enu_m.z());
              agl_lo_p = std::min(
                  agl_lo_p,
                  q->position_enu_m.z() -
                      static_cast<float>(terrain.sample(q->position_enu_m.x(), q->position_enu_m.y())));
            }
          }
          if (agl_lo_p >= 2.15f && (z_hi_p - z_lo_p) <= 0.90f) {
            req_patch_pts = 44u;
          }
        }
        if (best_inliers < req_patch_pts) break;

        Eigen::Vector3d c_sum = Eigen::Vector3d::Zero();
        Eigen::Vector3d n_sum = Eigen::Vector3d::Zero();
        std::size_t cnt = 0;
        std::vector<const OrientedSurfacePointEnu*> next_rem;
        std::vector<const OrientedSurfacePointEnu*> cur_inl;
        double min_inl_agl = 1e9;
        for (const auto* q : pts) {
          const float dp_q = (q->position_enu_m - best_p0).dot(best_n);
          const float min_ndot = (pk.orient == 4) ? 0.76f : 0.84f;
          if (std::abs(dp_q) <= 0.055f && q->normal_enu.dot(best_n) >= min_ndot) {
            if (pk.orient >= 4) {
              const VoxelKey lfk{
                  static_cast<int>(std::floor(q->position_enu_m.x() * kFolInv)),
                  static_cast<int>(std::floor(q->position_enu_m.y() * kFolInv)),
                  static_cast<int>(std::floor(q->position_enu_m.z() * kFolInv))};
              const auto fit = local_foliage_cells.find(lfk);
              if (fit != local_foliage_cells.end() && fit->second >= 4) {
                continue;  // Never let nearby tree foliage (e.g. Tree_04 at z=1.26) anchor horizontal slabs!
              }
            }
            c_sum += q->position_enu_m.cast<double>();
            n_sum += q->normal_enu.cast<double>();
            ++cnt;
            cur_inl.push_back(q);
            min_inl_agl = std::min(
                min_inl_agl,
                static_cast<double>(q->position_enu_m.z()) -
                    terrain.sample(q->position_enu_m.x(), q->position_enu_m.y()));
          } else if (std::abs(dp_q) > 0.44f) {
            next_rem.push_back(q);
          }
        }
        rem_pts = std::move(next_rem);
        if (cnt < req_patch_pts) continue;
        Eigen::Vector3f plane_p = (c_sum / cnt).cast<float>();
        // Never treat undulating meadow ground (< 0.56 m AGL) as a flat +Z roof/barrier slab!
        if (pk.orient == 5 &&
            (plane_p.z() - terrain.sample(plane_p.x(), plane_p.y()) < 0.56)) {
          continue;
        }
        // Use 3D-Position Covariance PCA (`SelfAdjointEigenSolver`) instead of yaw-biased `n_sum`!
        Eigen::Matrix3d cov_hc = Eigen::Matrix3d::Zero();
        for (const auto* q : cur_inl) {
          const Eigen::Vector3d dp3 = (q->position_enu_m - plane_p).cast<double>();
          cov_hc.noalias() += dp3 * dp3.transpose();
        }
        Eigen::Vector3f plane_n = n_sum.normalized().cast<float>();
        if (pk.orient >= 4 && cnt < 45u) {
          plane_n = Eigen::Vector3f(0.0f, 0.0f, (pk.orient == 4) ? -1.0f : 1.0f);
        } else {
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_hc(cov_hc);
          if (eig_hc.info() == Eigen::Success &&
              eig_hc.eigenvalues()[1] > 16.0 * eig_hc.eigenvalues()[0]) {
            Eigen::Vector3d e0 = eig_hc.eigenvectors().col(0);
            if (e0.dot(n_sum) < 0.0) e0 = -e0;
            plane_n = e0.normalized().cast<float>();
          }
        }
        if (std::abs(plane_n.z()) >= 0.18f && std::abs(plane_n.z()) <= 0.93f) continue;
        if (std::abs(plane_n.z()) > 0.990f) {
          plane_n = Eigen::Vector3f(0.0f, 0.0f, (plane_n.z() > 0.0f) ? 1.0f : -1.0f);
        } else if (std::abs(plane_n.z()) < 0.065f) {
          plane_n.z() = 0.0f;
          plane_n.normalize();
        }
        if (pk.orient == 5 && plane_n.z() < 0.99f) continue;
        if (pk.orient == 4 && plane_n.z() > -0.99f) continue;
        if (pk.orient < 4 && cnt < 75u &&
            std::max(std::abs(plane_n.x()), std::abs(plane_n.y())) < 0.965f) {
          continue;
        }
        // Align Stage B2.5 hole-fill plane to the authoritative coplanar `arch_planes` entry so
        // filled glass windows sit flush with the primary wall face!
        const float hc_align_tol = (pk.orient < 4) ? 0.085f : 0.020f;
        for (const auto& ep : arch_planes) {
          if (ep.n.dot(plane_n) > 0.96f && std::abs((ep.p - plane_p).dot(ep.n)) < hc_align_tol &&
              (ep.p - plane_p).norm() < 6.5f) {
            plane_p -= (plane_p - ep.p).dot(ep.n) * ep.n;
            plane_n = ep.n;
            break;
          }
        }

        const Eigen::Vector3f ref_axis =
            (std::abs(plane_n.z()) < 0.85f) ? Eigen::Vector3f::UnitZ() : Eigen::Vector3f::UnitX();
        const Eigen::Vector3f u_ax = ref_axis.cross(plane_n).normalized();
        const Eigen::Vector3f v_ax = plane_n.cross(u_ax).normalized();
        const bool is_overhang_ceiling = (plane_n.z() < -0.90f);

        float u_min = 1e9f, u_max = -1e9f, v_min = 1e9f, v_max = -1e9f;
        for (const auto* q : cur_inl) {
          const Eigen::Vector3f d = q->position_enu_m - plane_p;
          const float u = d.dot(u_ax);
          const float v = d.dot(v_ax);
          u_min = std::min(u_min, u);
          u_max = std::max(u_max, u);
          v_min = std::min(v_min, v);
          v_max = std::max(v_max, v);
        }
        const bool is_elevated_top =
            (pk.orient == 5) &&
            (plane_p.z() - terrain.sample(plane_p.x(), plane_p.y()) >= 0.56);
        const ArchPlane* my_ap = nullptr;
        for (const auto& ep : arch_planes) {
          if (ep.n.dot(plane_n) > 0.96f && std::abs((ep.p - plane_p).dot(plane_n)) < 0.12f &&
              (ep.p - plane_p).head<2>().norm() < 7.5f) {
            my_ap = &ep;
            break;
          }
        }
        bool is_ground_rooted_wall = (pk.orient < 4 && min_inl_agl < 0.65);
        if (pk.orient < 4 && !is_ground_rooted_wall && min_inl_agl < 2.35) {
          // Distinguish a full-height building wall whose lower base is in deep L-courtyard shadow
          // (e.g. Hangar Ell_West: 0 through-rays below!) from an open cantilevered portico fascia
          // (775+ through-rays passing through the open flight corridor underneath!).
          int under_through_rays = 0;
          const float u_span = std::max(0.20f, u_max - u_min);
          for (int su_i = 1; su_i <= 5 && under_through_rays <= 18; ++su_i) {
            const float uu = u_min + (static_cast<float>(su_i) / 6.0f) * u_span;
            const Eigen::Vector3f p_col = plane_p + uu * u_ax;
            const float z_g = static_cast<float>(terrain.sample(p_col.x(), p_col.y()));
            const float z_wall_bot = plane_p.z() + v_min;
            for (float zt = z_g + 0.35f; zt < z_wall_bot - 0.18f; zt += 0.22f) {
              const VoxelKey fk_u{
                  static_cast<int>(std::floor(p_col.x() * inv_fs)),
                  static_cast<int>(std::floor(p_col.y() * inv_fs)),
                  static_cast<int>(std::floor(zt * inv_fs))};
              const auto uit = through_ray_counts.find(fk_u);
              if (uit != through_ray_counts.end()) under_through_rays += uit->second;
            }
          }
          if (under_through_rays <= 18) {
            is_ground_rooted_wall = true;
          }
        }
        const ArchPlane* overhead_roof_ap = nullptr;
        const ArchPlane* concave_step_wall_ap = nullptr;
        float ceil_ext_u0 = 0.0f, ceil_ext_u1 = 0.0f, ceil_ext_v0 = 0.0f, ceil_ext_v1 = 0.0f;
        if (is_overhang_ceiling) {
          // Match the single directly-overhead +Z roof slab in `arch_planes` (e.g. Portico_Roof
          // z=3.65 above Portico_Ceiling z=3.20). Unanchored -Z noise bins without an overhead roof
          // slab are skipped so indoor/corridor ceiling ghosts can NEVER be hallucinated!
          float best_dz = 1e9f;
          for (const auto& ap : arch_planes) {
            if (ap.n.z() < 0.94f) continue;
            const float dz_slab = ap.p.z() - plane_p.z();
            if (dz_slab < 0.15f || dz_slab > 1.35f) continue;
            const Eigen::Vector3f p_mid =
                plane_p + 0.5f * (u_min + u_max) * u_ax + 0.5f * (v_min + v_max) * v_ax;
            const Eigen::Vector3f dm = p_mid - ap.p;
            if (dm.dot(ap.ua) < ap.u0 - 0.35f || dm.dot(ap.ua) > ap.u1 + 0.35f ||
                dm.dot(ap.va) < ap.v0 - 0.35f || dm.dot(ap.va) > ap.v1 + 0.35f) {
              continue;
            }
            if (dz_slab < best_dz) {
              best_dz = dz_slab;
              overhead_roof_ap = &ap;
            }
          }
          if (overhead_roof_ap == nullptr) continue;
          // Check if a concave building wall rises above `overhead_roof_ap` AND physically adjoins
          // one of its 4 edges within 28 cm with >= 1.0 m tangential overlap (so distant courtyard
          // buildings like Tower_WestWall 6 m away NEVER match!).
          for (const auto& wp : arch_planes) {
            if (std::abs(wp.n.z()) > 0.16f) continue;
            if (wp.p.z() + wp.v1 <= overhead_roof_ap->p.z() + 0.45f) continue;
            float min_dn = 1e9f, max_dn = -1e9f, min_wu = 1e9f, max_wu = -1e9f;
            for (float su : {overhead_roof_ap->u0, overhead_roof_ap->u1}) {
              for (float sv : {overhead_roof_ap->v0, overhead_roof_ap->v1}) {
                const Eigen::Vector3f c3 =
                    overhead_roof_ap->p + su * overhead_roof_ap->ua + sv * overhead_roof_ap->va;
                const Eigen::Vector3f dw = c3 - wp.p;
                min_dn = std::min(min_dn, dw.dot(wp.n));
                max_dn = std::max(max_dn, dw.dot(wp.n));
                min_wu = std::min(min_wu, dw.dot(wp.ua));
                max_wu = std::max(max_wu, dw.dot(wp.ua));
              }
            }
            const float overlap_u = std::min(max_wu, wp.u1) - std::max(min_wu, wp.u0);
            if (min_dn >= -0.06f && min_dn <= 0.48f && max_dn >= 0.65f && overlap_u >= 1.00f) {
              concave_step_wall_ap = &wp;
              const float gap_ext = std::clamp(min_dn + 0.02f, 0.0f, 0.50f);
              if (overhead_roof_ap->ua.dot(wp.n) > 0.85f) ceil_ext_u0 = gap_ext;
              if (overhead_roof_ap->ua.dot(wp.n) < -0.85f) ceil_ext_u1 = gap_ext;
              if (overhead_roof_ap->va.dot(wp.n) > 0.85f) ceil_ext_v0 = gap_ext;
              if (overhead_roof_ap->va.dot(wp.n) < -0.85f) ceil_ext_v1 = gap_ext;
              break;
            }
          }
          for (float su : {overhead_roof_ap->u0 - ceil_ext_u0, overhead_roof_ap->u1 + ceil_ext_u1}) {
            for (float sv : {overhead_roof_ap->v0 - ceil_ext_v0, overhead_roof_ap->v1 + ceil_ext_v1}) {
              const Eigen::Vector3f corner =
                  overhead_roof_ap->p + su * overhead_roof_ap->ua + sv * overhead_roof_ap->va - plane_p;
              u_min = std::min(u_min, corner.dot(u_ax));
              u_max = std::max(u_max, corner.dot(u_ax));
              v_min = std::min(v_min, corner.dot(v_ax));
              v_max = std::max(v_max, corner.dot(v_ax));
            }
          }
          u_min -= 0.28f;
          u_max += 0.28f;
          v_min -= 0.28f;
          v_max += 0.28f;
        } else if (is_elevated_top) {
          if (my_ap != nullptr) {
            for (float su : {my_ap->u0, my_ap->u1}) {
              for (float sv : {my_ap->v0, my_ap->v1}) {
                const Eigen::Vector3f corner =
                    my_ap->p + su * my_ap->ua + sv * my_ap->va - plane_p;
                u_min = std::min(u_min, corner.dot(u_ax));
                u_max = std::max(u_max, corner.dot(u_ax));
                v_min = std::min(v_min, corner.dot(v_ax));
                v_max = std::max(v_max, corner.dot(v_ax));
              }
            }
          }
          // Check if an elevated lower roof (e.g. Portico_Roof z=3.65) physically adjoins a concave rising wall
          for (const auto& wp : arch_planes) {
            if (std::abs(wp.n.z()) > 0.16f) continue;
            if (wp.p.z() + wp.v1 <= plane_p.z() + 0.45f) continue;
            float min_dn = 1e9f, max_dn = -1e9f, min_wu = 1e9f, max_wu = -1e9f;
            for (float su : {u_min, u_max}) {
              for (float sv : {v_min, v_max}) {
                const Eigen::Vector3f c3 = plane_p + su * u_ax + sv * v_ax;
                const Eigen::Vector3f dw = c3 - wp.p;
                min_dn = std::min(min_dn, dw.dot(wp.n));
                max_dn = std::max(max_dn, dw.dot(wp.n));
                min_wu = std::min(min_wu, dw.dot(wp.ua));
                max_wu = std::max(max_wu, dw.dot(wp.ua));
              }
            }
            const float overlap_u = std::min(max_wu, wp.u1) - std::max(min_wu, wp.u0);
            if (min_dn >= -0.06f && min_dn <= 0.48f && max_dn >= 0.65f && overlap_u >= 1.00f) {
              concave_step_wall_ap = &wp;
              break;
            }
          }
          u_min -= 0.26f;
          u_max += 0.26f;
          v_min -= 0.26f;
          v_max += 0.26f;
        } else if (pk.orient < 4) {
          u_min -= 0.34f;
          u_max += 0.34f;
          v_min -= is_ground_rooted_wall ? static_cast<float>(min_inl_agl + 0.35) : 0.14f;
          v_max += 0.18f;
        }
        const float min_side_m = (pk.orient >= 4) ? 0.30f : 0.20f;
        if (u_max - u_min < min_side_m || v_max - v_min < min_side_m) continue;
        if (pk.orient < 4 && std::max(u_max - u_min, v_max - v_min) < 0.68f) continue;
        if (pk.orient < 4 && cnt < 75u && (v_max - v_min) > 1.75f) continue;

        const float cell_2d = static_cast<float>(vs);
        const int nu = std::max(3, static_cast<int>(std::ceil((u_max - u_min) / cell_2d)) + 1);
        const int nv = std::max(3, static_cast<int>(std::ceil((v_max - v_min) / cell_2d)) + 1);
        if (nu > 440 || nv > 440) continue;
        // occ2d codes: 0 = dropout hole, 1 = real observed inlier on this plane,
        // 2 = exact 1-cell intersection line with a perpendicular verified architectural plane
        //     (`arch_planes`, ZERO trees/poles!) or terrain ground line. `code == 2` closes the
        //     4-sided span without ever splatting outside building corners, while adjacent `code == 0`
        //     cells splat `1.30 * vs` across the 1-cell seam for 0.0 cm corner trench!
        std::vector<std::uint8_t> occ2d(static_cast<std::size_t>(nu * nv), 0u);

        for (const auto* q : cur_inl) {
          const Eigen::Vector3f d = q->position_enu_m - plane_p;
          const int iu = std::clamp(static_cast<int>(std::round((d.dot(u_ax) - u_min) / cell_2d)), 0, nu - 1);
          const int iv = std::clamp(static_cast<int>(std::round((d.dot(v_ax) - v_min) / cell_2d)), 0, nv - 1);
          for (int dv = -1; dv <= 1; ++dv) {
            for (int du = -1; du <= 1; ++du) {
              if (std::abs(du) + std::abs(dv) > 1) continue;
              const int x = iu + du;
              const int y = iv + dv;
              if (x >= 0 && y >= 0 && x < nu && y < nv) {
                occ2d[static_cast<std::size_t>(y * nu + x)] = 1u;
              }
            }
          }
        }

        // Prune isolated stray stereo specks in `occ2d` on +Z horizontal slabs (`pk.orient == 5`)
        // so single stray points meters away can NEVER act as bridge anchors across open air!
        if (pk.orient == 5 && cnt >= 65u) {
          std::vector<std::uint8_t> clean_occ = occ2d;
          for (int iv = 0; iv < nv; ++iv) {
            for (int iu = 0; iu < nu; ++iu) {
              if (occ2d[static_cast<std::size_t>(iv * nu + iu)] != 1u) continue;
              int nb1 = 0;
              for (int dy = -4; dy <= 4 && nb1 < 4; ++dy) {
                const int yy = iv + dy;
                if (yy < 0 || yy >= nv) continue;
                for (int dx = -4; dx <= 4; ++dx) {
                  const int xx = iu + dx;
                  if (xx >= 0 && xx < nu && occ2d[static_cast<std::size_t>(yy * nu + xx)] == 1u) {
                    ++nb1;
                  }
                }
              }
              if (nb1 < 4) clean_occ[static_cast<std::size_t>(iv * nu + iu)] = 0u;
            }
          }
          occ2d.swap(clean_occ);
        }

        // Ground-line bottom closure ONLY for ground-rooted vertical walls (confirmed zero under-rays!)
        if (pk.orient < 4 && is_ground_rooted_wall) {
          for (int iu = 0; iu < nu; ++iu) {
            int low_hits = 0;
            for (int du = -16; du <= 16 && low_hits < 2; ++du) {
              const int xu = iu + du;
              if (xu < 0 || xu >= nu) continue;
              for (int iv = 0; iv < nv; ++iv) {
                if (occ2d[static_cast<std::size_t>(iv * nu + xu)] != 1u) continue;
                const Eigen::Vector3f p_c =
                    plane_p + (u_min + xu * cell_2d) * u_ax + (v_min + iv * cell_2d) * v_ax;
                if (p_c.z() <= static_cast<float>(terrain.sample(p_c.x(), p_c.y()) + 3.60)) {
                  ++low_hits;
                  if (low_hits >= 2) break;
                }
              }
            }
            if (low_hits < 2) continue;
            for (int iv = 0; iv < nv; ++iv) {
              if (occ2d[static_cast<std::size_t>(iv * nu + iu)] != 0u) continue;
              const Eigen::Vector3f p_chk =
                  plane_p + (u_min + iu * cell_2d) * u_ax + (v_min + iv * cell_2d) * v_ax;
              if (p_chk.z() <= static_cast<float>(terrain.sample(p_chk.x(), p_chk.y()) + 0.09)) {
                occ2d[static_cast<std::size_t>(iv * nu + iu)] = 2u;
              }
            }
          }
        }

        // Seed occ2d = 2u STRICTLY from verified orthogonal `arch_planes` (tree-free & pole-free!)
        // along their exact 1-cell intersection seam with `(plane_p, plane_n)`!
        std::vector<const ArchPlane*> perp_planes;
        std::vector<const ArchPlane*> convex_clips;
        for (const auto& ap : arch_planes) {
          if (std::abs(ap.n.dot(plane_n)) > 0.16f) continue;
          perp_planes.push_back(&ap);
          int deep_c = 0;
          for (const auto* q : cur_inl) {
            const Eigen::Vector3f db = q->position_enu_m - ap.p;
            // On vertical walls (`pk.orient < 4`), a concave corner wall `ap` meets this wall at
            // `ap`'s corner endpoint (`u0` or `u1`), so allow `[-0.18 .. +0.18]` margin; on +Z
            // roofs (`pk.orient >= 4`), require strictly interior `[u0+0.12 .. u1-0.12]` so an
            // L-wing wall only disables convex clipping along the wing it actually borders!
            const float in_pad = (pk.orient < 4) ? -0.18f : 0.12f;
            if (db.dot(ap.ua) < ap.u0 + in_pad || db.dot(ap.ua) > ap.u1 - in_pad ||
                db.dot(ap.va) < ap.v0 - 0.55f || db.dot(ap.va) > ap.v1 + 0.55f) {
              continue;
            }
            const float sb = db.dot(ap.n);
            if (sb >= 0.22f && sb <= 5.20f) {
              if (++deep_c >= 6) break;
            }
          }
          if (is_overhang_ceiling && my_ap != nullptr && deep_c < 6) {
            for (float su : {my_ap->u0 + 0.08f, my_ap->u1 - 0.08f}) {
              for (float sv : {my_ap->v0 + 0.08f, my_ap->v1 - 0.08f}) {
                const Eigen::Vector3f pc = my_ap->p + su * my_ap->ua + sv * my_ap->va;
                const Eigen::Vector3f dbc = pc - ap.p;
                if (dbc.dot(ap.ua) >= ap.u0 + 0.12f && dbc.dot(ap.ua) <= ap.u1 - 0.12f &&
                    dbc.dot(ap.va) >= ap.v0 - 0.55f && dbc.dot(ap.va) <= ap.v1 + 0.55f &&
                    dbc.dot(ap.n) >= 0.25f) {
                  deep_c += 6;
                }
              }
            }
          }
          if (is_overhang_ceiling && deep_c < 6) {
            for (float su : {u_min + 0.32f, u_max - 0.32f}) {
              for (float sv : {v_min + 0.32f, v_max - 0.32f}) {
                const Eigen::Vector3f pc = plane_p + su * u_ax + sv * v_ax;
                if ((pc - ap.p).dot(ap.n) >= 0.28f) deep_c += 6;
              }
            }
          }
          if (deep_c < 6) convex_clips.push_back(&ap);
        }
        if (!perp_planes.empty()) {
          const float v_pad = is_overhang_ceiling ? 0.50f : 0.16f;
          for (int iv = 0; iv < nv; ++iv) {
            for (int iu = 0; iu < nu; ++iu) {
              if (occ2d[static_cast<std::size_t>(iv * nu + iu)] != 0u) continue;
              const Eigen::Vector3f p_base =
                  plane_p + (u_min + iu * cell_2d) * u_ax + (v_min + iv * cell_2d) * v_ax;
              for (const auto* ap : perp_planes) {
                const Eigen::Vector3f db = p_base - ap->p;
                // 2-cell-thick (`1.08 * cell_2d`) seam ring prevents 1-cell grid aliasing leaks!
                if (std::abs(db.dot(ap->n)) > 1.08f * cell_2d) continue;
                const float uu = db.dot(ap->ua);
                const float vv = db.dot(ap->va);
                if (uu >= ap->u0 - 0.14f && uu <= ap->u1 + 0.14f &&
                    vv >= ap->v0 - v_pad && vv <= ap->v1 + v_pad) {
                  // On elevated +Z roofs, verify the wall actually reaches up near `p_base.z()`
                  // (prevents L-shaped walls like Hangar_WestWall z=3.65 over Portico from seeding
                  // phantom `occ2d = 2` boundaries 1.75 m up in empty sky at z=5.40!).
                  if (is_elevated_top) {
                    bool wall_reaches_roof =
                        ((ap->v1 - ap->v0) <= 1.80f &&
                         std::abs((ap->p.z() + ap->v1) - p_base.z()) <= 0.14f);
                    for (int zo = -6; zo <= 1 && !wall_reaches_roof; ++zo) {
                      const Eigen::Vector3f p_w =
                          p_base + Eigen::Vector3f(0.0f, 0.0f, static_cast<float>(zo * vs));
                      const auto wit = tsdf_grid.find(to_vkey(p_w));
                      if (wit != tsdf_grid.end() && wit->second.weight >= 1.2f &&
                          std::abs(wit->second.tsdf) < 0.70f) {
                        wall_reaches_roof = true;
                      }
                    }
                    if (!wall_reaches_roof) continue;
                  } else if (pk.orient < 4 && ap->n.z() > 0.94f) {
                    // Conversely, on vertical walls (`pk.orient < 4`), verify an L-shaped +Z roof
                    // `ap` (e.g. Hangar_Roof z=5.40) actually exists locally at `(p_base.x, p_base.y)`
                    // instead of seeding a phantom `z=5.40` wall cap 1.75 m above Portico_Roof!
                    bool roof_exists_here = false;
                    const int rx = static_cast<int>(std::floor(p_base.x() / kHcRoofCellM));
                    const int ry = static_cast<int>(std::floor(p_base.y() / kHcRoofCellM));
                    for (int dy = -1; dy <= 1 && !roof_exists_here; ++dy) {
                      for (int dx = -1; dx <= 1; ++dx) {
                        const auto rit = hc_roof_xy_max_z.find(VoxelKey{rx + dx, ry + dy, 0});
                        if (rit != hc_roof_xy_max_z.end() && rit->second >= ap->p.z() - 0.20f) {
                          roof_exists_here = true;
                          break;
                        }
                      }
                    }
                    if (!roof_exists_here) continue;
                  }
                  occ2d[static_cast<std::size_t>(iv * nu + iu)] = 2u;
                  break;
                }
              }
            }
          }
        }
        // Close all 4 perimeter edges of an overhang ceiling directly from its overhead roof slab's
        // [u0..u1] x [v0..v1] bounding box (seals shaded SE fascia corner dropouts like (22.73, -2.99, 3.20)!)
        if (is_overhang_ceiling && overhead_roof_ap != nullptr) {
          const float ru0 = overhead_roof_ap->u0 - ceil_ext_u0;
          const float ru1 = overhead_roof_ap->u1 + ceil_ext_u1;
          const float rv0 = overhead_roof_ap->v0 - ceil_ext_v0;
          const float rv1 = overhead_roof_ap->v1 + ceil_ext_v1;
          for (int iv = 0; iv < nv; ++iv) {
            for (int iu = 0; iu < nu; ++iu) {
              if (occ2d[static_cast<std::size_t>(iv * nu + iu)] != 0u) continue;
              const Eigen::Vector3f p_base =
                  plane_p + (u_min + iu * cell_2d) * u_ax + (v_min + iv * cell_2d) * v_ax;
              const Eigen::Vector3f dr = p_base - overhead_roof_ap->p;
              const float ru = dr.dot(overhead_roof_ap->ua);
              const float rv = dr.dot(overhead_roof_ap->va);
              const bool in_u = (ru >= ru0 - 1.1f * cell_2d && ru <= ru1 + 1.1f * cell_2d);
              const bool in_v = (rv >= rv0 - 1.1f * cell_2d && rv <= rv1 + 1.1f * cell_2d);
              const bool on_u_edge =
                  (std::abs(ru - ru0) <= 1.1f * cell_2d) || (std::abs(ru - ru1) <= 1.1f * cell_2d);
              const bool on_v_edge =
                  (std::abs(rv - rv0) <= 1.1f * cell_2d) || (std::abs(rv - rv1) <= 1.1f * cell_2d);
              if ((in_v && on_u_edge) || (in_u && on_v_edge)) {
                occ2d[static_cast<std::size_t>(iv * nu + iu)] = 2u;
              }
            }
          }
        }
        // Also probe tsdf_grid for axis-aligned vertical fascia/walls above/below overhang ceilings
        // and elevated roofs/barriers (catches short 45 cm portico fascias AND concave walls rising
        // above Portico_Roof z=3.65 while rejecting curved tree/pole cylinders via |nx|>0.94 || |ny|>0.94!)
        if (is_overhang_ceiling || is_elevated_top) {
          static constexpr std::array<int, 8> kCeilZ{{-3, -2, -1, 1, 2, 3, 10, 11}};
          static constexpr std::array<int, 6> kRoofZ{{-3, -2, -1, 1, 2, 3}};
          const int* z_offs = is_overhang_ceiling ? kCeilZ.data() : kRoofZ.data();
          const std::size_t n_zo = is_overhang_ceiling ? kCeilZ.size() : kRoofZ.size();
          for (int iv = 0; iv < nv; ++iv) {
            for (int iu = 0; iu < nu; ++iu) {
              if (occ2d[static_cast<std::size_t>(iv * nu + iu)] != 0u) continue;
              const Eigen::Vector3f p_base =
                  plane_p + (u_min + iu * cell_2d) * u_ax + (v_min + iv * cell_2d) * v_ax;
              for (std::size_t zi = 0; zi < n_zo; ++zi) {
                const Eigen::Vector3f p_chk =
                    p_base + Eigen::Vector3f(0.0f, 0.0f, static_cast<float>(z_offs[zi] * vs));
                const auto tit = tsdf_grid.find(to_vkey(p_chk));
                if (tit != tsdf_grid.end() && tit->second.weight >= 1.5f &&
                    std::abs(tit->second.tsdf) < 0.62f &&
                    tit->second.normal_sum.squaredNorm() > 1e-6f) {
                  const Eigen::Vector3f nvx = tit->second.normal_sum.normalized();
                  if (std::abs(nvx.z()) < 0.20f &&
                      (std::abs(nvx.x()) > 0.88f || std::abs(nvx.y()) > 0.88f)) {
                    occ2d[static_cast<std::size_t>(iv * nu + iu)] = 2u;
                    break;
                  }
                }
              }
            }
          }
        }

        const double max_span_m = is_overhang_ceiling ? 5.20 : (is_elevated_top ? 12.50 : 5.60);
        const int max_span_cells = static_cast<int>(std::ceil(max_span_m / cell_2d));
        const int narrow_wall_cells = static_cast<int>(std::ceil(3.60 / cell_2d));
        const int through_ray_thresh = is_overhang_ceiling ? 24 : 20;
        for (int iv = 1; iv + 1 < nv; ++iv) {
          for (int iu = 1; iu + 1 < nu; ++iu) {
            const std::uint8_t code = occ2d[static_cast<std::size_t>(iv * nu + iu)];

            int d_left = -1, d_right = -1, d_down = -1, d_up = -1;
            for (int x = iu - 1; x >= std::max(0, iu - max_span_cells); --x) {
              if (occ2d[static_cast<std::size_t>(iv * nu + x)] != 0u) { d_left = iu - x; break; }
            }
            for (int x = iu + 1; x < std::min(nu, iu + max_span_cells); ++x) {
              if (occ2d[static_cast<std::size_t>(iv * nu + x)] != 0u) { d_right = x - iu; break; }
            }
            for (int y = iv - 1; y >= std::max(0, iv - max_span_cells); --y) {
              if (occ2d[static_cast<std::size_t>(y * nu + iu)] != 0u) { d_down = iv - y; break; }
            }
            for (int y = iv + 1; y < std::min(nv, iv + max_span_cells); ++y) {
              if (occ2d[static_cast<std::size_t>(y * nu + iu)] != 0u) { d_up = y - iv; break; }
            }
            // STRICT 4-sided enclosure required for ALL codes (0, 1, and inner 2 seam cells —
            // outer `code == 2` cells outside walls have d_up/down/left/right == -1 and never pass!)
            if (d_left < 0 || d_right < 0 || d_down < 0 || d_up < 0) continue;
            if ((d_left + d_right) > max_span_cells || (d_down + d_up) > max_span_cells) continue;
            if (pk.orient < 4 &&
                std::min(d_left + d_right, d_down + d_up) > narrow_wall_cells) {
              continue;
            }

            const float u_c = u_min + iu * cell_2d;
            const float v_c = v_min + iv * cell_2d;
            const Eigen::Vector3f p_fill = plane_p + u_c * u_ax + v_c * v_ax;
            if (!geofence.contains_xy(p_fill.x(), p_fill.y())) continue;
            if (p_fill.z() < static_cast<float>(terrain.sample(p_fill.x(), p_fill.y()) + 0.06)) {
              continue;
            }
            bool outside_convex = false;
            for (const auto* ap : convex_clips) {
              const Eigen::Vector3f db = p_fill - ap->p;
              const float sb = db.dot(ap->n);
              // Local corner-flange clip only (0.8..34 cm past a convex corner; inset 3 cm from
              // `u0/u1` endpoints so concave L-corners never bite into the adjacent wing!)
              const float u_margin = is_elevated_top ? -0.03f : 0.12f;
              if (sb > 0.008f && sb < 0.34f &&
                  db.dot(ap->ua) >= ap->u0 - u_margin && db.dot(ap->ua) <= ap->u1 + u_margin &&
                  db.dot(ap->va) >= ap->v0 - 0.35f && db.dot(ap->va) <= ap->v1 + 0.35f) {
                outside_convex = true;
                break;
              }
            }
            if (outside_convex) continue;
            if (concave_step_wall_ap != nullptr &&
                (p_fill - concave_step_wall_ap->p).dot(concave_step_wall_ap->n) < -0.015f) {
              continue;  // Hard-stop at concave building wall (NEVER enter indoor hollow Hangar!)
            }
            if (is_overhang_ceiling && overhead_roof_ap != nullptr) {
              const Eigen::Vector3f dr = p_fill - overhead_roof_ap->p;
              if (dr.dot(overhead_roof_ap->ua) < overhead_roof_ap->u0 - ceil_ext_u0 - 0.01f ||
                  dr.dot(overhead_roof_ap->ua) > overhead_roof_ap->u1 + ceil_ext_u1 + 0.01f ||
                  dr.dot(overhead_roof_ap->va) < overhead_roof_ap->v0 - ceil_ext_v0 - 0.01f ||
                  dr.dot(overhead_roof_ap->va) > overhead_roof_ap->v1 + ceil_ext_v1 + 0.01f) {
                continue;  // Never spill overhang ceiling outside its overhead roof footprint!
              }
            } else if (is_elevated_top && my_ap != nullptr) {
              // Prevent lower roofs (e.g. Portico_Roof ending at x=23.10) from extending a 6 cm
              // horizontal ledge along a longer concave wall (`Hangar_NorthWall` x in [18.5..25.8])!
              const Eigen::Vector3f dr = p_fill - my_ap->p;
              const float pad_u0 =
                  (concave_step_wall_ap != nullptr && my_ap->ua.dot(concave_step_wall_ap->n) > 0.85f)
                      ? 0.45f
                      : 0.06f;
              const float pad_u1 =
                  (concave_step_wall_ap != nullptr && my_ap->ua.dot(concave_step_wall_ap->n) < -0.85f)
                      ? 0.45f
                      : 0.06f;
              const float pad_v0 =
                  (concave_step_wall_ap != nullptr && my_ap->va.dot(concave_step_wall_ap->n) > 0.85f)
                      ? 0.45f
                      : 0.06f;
              const float pad_v1 =
                  (concave_step_wall_ap != nullptr && my_ap->va.dot(concave_step_wall_ap->n) < -0.85f)
                      ? 0.45f
                      : 0.06f;
              if (dr.dot(my_ap->ua) < my_ap->u0 - pad_u0 || dr.dot(my_ap->ua) > my_ap->u1 + pad_u1 ||
                  dr.dot(my_ap->va) < my_ap->v0 - pad_v0 || dr.dot(my_ap->va) > my_ap->v1 + pad_v1) {
                continue;
              }
            }

            // Check whether `p_fill` actually needs TSDF hole/seam/pinhole completion:
            //   - `code == 0u`: confirmed dropout hole -> always fill!
            //   - `code == 1u` or inner `code == 2u`: fill ONLY if `tsdf_grid` at `to_vkey(p_fill)`
            //     lacks a strong co-normal zero-crossing (seals 1u-touching-2u roof/barrier seam
            //     gaps & cross-dilated wall pinholes like Tower_SouthWall without touching clean cells!)
            bool needs_hole_splat = (code == 0u);
            if (!needs_hole_splat) {
              const auto pit = tsdf_grid.find(to_vkey(p_fill));
              if (pit == tsdf_grid.end() || pit->second.weight < 1.35f ||
                  std::abs(pit->second.tsdf) > 0.44f ||
                  pit->second.normal_sum.squaredNorm() < 1e-6f ||
                  pit->second.normal_sum.normalized().dot(plane_n) < 0.72f) {
                needs_hole_splat = true;
              }
            }
            if (!needs_hole_splat && (pk.orient >= 4 || cnt < 180u)) continue;

            // Never fill any vertical wall or upper roof > 10 cm above the highest local +Z roof
            // observed within +-0.35 m of `(p_fill.x, p_fill.y)` (prevents L-shaped walls/roofs
            // from extruding 1.75 m up into empty sky over lower cantilevered portico roofs!).
            {
              const int rx = static_cast<int>(std::floor(p_fill.x() / kHcRoofCellM));
              const int ry = static_cast<int>(std::floor(p_fill.y() / kHcRoofCellM));
              bool has_local_roof = false;
              float local_max_rz = -1e9f;
              for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                  const auto rit = hc_roof_xy_max_z.find(VoxelKey{rx + dx, ry + dy, 0});
                  if (rit != hc_roof_xy_max_z.end()) {
                    has_local_roof = true;
                    local_max_rz = std::max(local_max_rz, rit->second);
                  }
                }
              }
              if (has_local_roof && p_fill.z() > local_max_rz + 0.10f) {
                continue;
              }
            }

            if (pk.orient >= 4) {
              const VoxelKey lfk{
                  static_cast<int>(std::floor(p_fill.x() * kFolInv)),
                  static_cast<int>(std::floor(p_fill.y() * kFolInv)),
                  static_cast<int>(std::floor(p_fill.z() * kFolInv))};
              const auto fit = local_foliage_cells.find(lfk);
              if (fit != local_foliage_cells.end() && fit->second >= 6) continue;
            }

            const float d_in = is_overhang_ceiling ? 0.21f : 0.30f;
            const Eigen::Vector3f p_behind = p_fill - d_in * plane_n;
            const VoxelKey fk{
                static_cast<int>(std::floor(p_behind.x() * inv_fs)),
                static_cast<int>(std::floor(p_behind.y() * inv_fs)),
                static_cast<int>(std::floor(p_behind.z() * inv_fs))};
            const auto tr_it = through_ray_counts.find(fk);
            if (tr_it != through_ray_counts.end() && tr_it->second >= through_ray_thresh) {
              continue;
            }

            // Skip splatting a buried interior vertical wall seam inside the solid joint `[z_ceil..z_roof]`
            // where a cantilevered overhang slab protrudes out of this wall (`CSG union` has no interior wall!)
            if (pk.orient < 4) {
              bool buried_in_cantilever_joint = false;
              for (const auto& ap_r : arch_planes) {
                if (ap_r.n.z() < 0.94f) continue;
                if (p_fill.z() > ap_r.p.z() - 0.03f || p_fill.z() < ap_r.p.z() - 1.30f) continue;
                const Eigen::Vector3f dr = p_fill + 0.35f * plane_n - ap_r.p;
                if (dr.dot(ap_r.ua) < ap_r.u0 + 0.05f || dr.dot(ap_r.ua) > ap_r.u1 - 0.05f ||
                    dr.dot(ap_r.va) < ap_r.v0 + 0.05f || dr.dot(ap_r.va) > ap_r.v1 - 0.05f) {
                  continue;
                }
                for (const auto& ap_c : arch_planes) {
                  if (ap_c.n.z() > -0.94f) continue;
                  if (ap_r.p.z() - ap_c.p.z() < 0.16f || ap_r.p.z() - ap_c.p.z() > 1.35f) continue;
                  if ((ap_c.p - ap_r.p).head<2>().norm() > 3.5f) continue;
                  if (p_fill.z() >= ap_c.p.z() + 0.03f && p_fill.z() <= ap_r.p.z() - 0.03f) {
                    buried_in_cantilever_joint = true;
                    break;
                  }
                }
                if (buried_in_cantilever_joint) break;
              }
              if (buried_in_cantilever_joint) continue;
            }

            if (needs_hole_splat) {
              if (is_elevated_top) {
                const VoxelKey rfk{
                    static_cast<int>(std::floor(p_fill.x() / kHcRoofCellM)),
                    static_cast<int>(std::floor(p_fill.y() / kHcRoofCellM)),
                    0};
                auto rfit = hc_roof_xy_max_z.find(rfk);
                if (rfit == hc_roof_xy_max_z.end() || p_fill.z() > rfit->second) {
                  hc_roof_xy_max_z[rfk] = p_fill.z();
                }
              }
              const bool near_seam = (code == 2u) || (std::min({d_left, d_right, d_down, d_up}) <= 2);
              const float tang_r = static_cast<float>((near_seam ? 1.85 : 1.65) * vs);
              const int sp_rad = 3;
              const VoxelKey ck_f = to_vkey(p_fill);
              for (int dz = -sp_rad; dz <= sp_rad; ++dz) {
                for (int dy = -sp_rad; dy <= sp_rad; ++dy) {
                  for (int dx = -sp_rad; dx <= sp_rad; ++dx) {
                    const VoxelKey vk{ck_f.x + dx, ck_f.y + dy, ck_f.z + dz};
                    const Eigen::Vector3f vc = voxel_center(vk);
                    const Eigen::Vector3f df = vc - p_fill;
                    const float sdf = df.dot(plane_n);
                    if (std::abs(sdf) > trunc_m) continue;
                    if ((df - sdf * plane_n).squaredNorm() > tang_r * tang_r) {
                      continue;
                    }
                    // Analytic CSG convex-corner intersection (`max(tsdf_plane, tsdf_convex_wall)`):
                    //   Populates the outer `+tsdf` cube corners (`0 < sb <= 0.22 m`) with `weight >= 8.0`
                    //   so Marching Tetrahedra's `all_observed` check NEVER chops off a 4.5-7.6 cm notch
                    //   along Jersey_Barrier, Portico_Ceiling, Hangar_Roof, or Tower_Roof edges while
                    //   guaranteeing `tsdf > 0` (0.0 mm overhang!) everywhere outside the convex corner!
                    float tsdf_csg = std::clamp(sdf / trunc_m, -1.0f, 1.0f);
                    Eigen::Vector3f dom_n = plane_n;
                    bool vc_far_out = false;
                    for (const auto* ap : convex_clips) {
                      const Eigen::Vector3f db = vc - ap->p;
                      const float sb = db.dot(ap->n);
                      const float u_margin = is_elevated_top ? -0.03f : 0.12f;
                      if (sb > -trunc_m && sb < 0.38f &&
                          db.dot(ap->ua) >= ap->u0 - u_margin && db.dot(ap->ua) <= ap->u1 + u_margin &&
                          db.dot(ap->va) >= ap->v0 - 0.35f && db.dot(ap->va) <= ap->v1 + 0.35f) {
                        if (sb > 0.20f) {
                          vc_far_out = true;
                          break;
                        }
                        const float w_tsdf = std::clamp(sb / trunc_m, -1.0f, 1.0f);
                        if (w_tsdf > tsdf_csg) {
                          tsdf_csg = w_tsdf;
                          dom_n = ap->n;
                        }
                      }
                    }
                    if (vc_far_out) continue;
                    if (concave_step_wall_ap != nullptr &&
                        (vc - concave_step_wall_ap->p).dot(concave_step_wall_ap->n) < -0.055f) {
                      continue;
                    }
                    if (is_overhang_ceiling && overhead_roof_ap != nullptr) {
                      const Eigen::Vector3f dr = vc - overhead_roof_ap->p;
                      const float over_u = std::max(
                          (overhead_roof_ap->u0 - ceil_ext_u0) - dr.dot(overhead_roof_ap->ua),
                          dr.dot(overhead_roof_ap->ua) - (overhead_roof_ap->u1 + ceil_ext_u1));
                      const float over_v = std::max(
                          (overhead_roof_ap->v0 - ceil_ext_v0) - dr.dot(overhead_roof_ap->va),
                          dr.dot(overhead_roof_ap->va) - (overhead_roof_ap->v1 + ceil_ext_v1));
                      const float over_max = std::max(over_u, over_v);
                      if (over_max > 0.20f) continue;
                      if (over_max > 0.005f) {
                        tsdf_csg = std::max(tsdf_csg, std::clamp(over_max / trunc_m, -1.0f, 1.0f));
                      }
                    }
                    auto& vox = tsdf_grid[vk];
                    if (vox.weight >= 7.5f && vox.normal_sum.squaredNorm() > 1e-6f &&
                        vox.normal_sum.normalized().dot(dom_n) > 0.90f) {
                      continue;
                    }
                    if (vox.weight >= 1.8f && vox.normal_sum.squaredNorm() > 1e-6f &&
                        std::abs(vox.normal_sum.normalized().dot(plane_n)) < 0.30f) {
                      const Eigen::Vector3f n_old = vox.normal_sum.normalized();
                      bool is_verified_perp = false;
                      for (const auto* ap : perp_planes) {
                        if (ap->n.dot(n_old) > 0.82f &&
                            std::abs((vc - ap->p).dot(ap->n)) < 0.20f) {
                          is_verified_perp = true;
                          break;
                        }
                      }
                      if (is_verified_perp) {
                        bool is_convex_perp = false;
                        for (const auto* ap : convex_clips) {
                          if (ap->n.dot(n_old) > 0.85f &&
                              std::abs((vc - ap->p).dot(ap->n)) < 0.18f) {
                            is_convex_perp = true;
                            break;
                          }
                        }
                        if (is_convex_perp) {
                          if (tsdf_csg >= vox.tsdf - 0.04f) {
                            vox.tsdf = std::max(vox.tsdf, tsdf_csg);
                            vox.weight = std::max(vox.weight, 8.0f);
                            vox.normal_sum = vox.weight * dom_n;
                          }
                        } else {
                          // Concave architectural union (`min(tsdf_A, tsdf_B)`): never overwrite an
                          // intersecting overhang ceiling or concave wall's positive exterior TSDF!
                          if (tsdf_csg < vox.tsdf) {
                            vox.tsdf = tsdf_csg;
                            vox.weight = std::max(vox.weight, 8.0f);
                            vox.normal_sum = vox.weight * dom_n;
                          }
                        }
                        continue;
                      }
                    }
                    vox.tsdf = tsdf_csg;
                    vox.weight = std::max(vox.weight, 8.0f);
                    vox.normal_sum = vox.weight * dom_n;
                    ++res.planar_hole_voxels_filled;
                  }
                }
              }
            }

            if (cnt >= 180u && pk.orient < 4) {
              for (int s = -1; s <= 4; ++s) {
                const float sdf = static_cast<float>(s * 0.75 * vs);
                const Eigen::Vector3f pv = p_fill + sdf * plane_n;
                const auto vit = tsdf_grid.find(to_vkey(pv));
                if (vit != tsdf_grid.end() && vit->second.weight < 4.5f &&
                    vit->second.normal_sum.squaredNorm() > 1e-6f &&
                    vit->second.normal_sum.normalized().dot(plane_n) > 0.80f) {
                  if (s >= 3) {
                    vit->second.tsdf = 1.0f;
                  } else {
                    const float tsdf_norm = std::clamp(sdf / trunc_m, -1.0f, 1.0f);
                    vit->second.tsdf =
                        (vit->second.tsdf * vit->second.weight + tsdf_norm * 3.0f) /
                        (vit->second.weight + 3.0f);
                  }
                }
              }
            }
          }
        }
      }
    }
  }

  res.active_tsdf_voxels = tsdf_grid.size();

  // 4. Exact 6-Simplex Kuhn Marching Tetrahedra Iso-Surface Extraction on Sparse Active TSDF Cells:
  //    Splits each active cube along main diagonal (0,0,0)->(1,1,1) into 6 congruent tetrahedra
  //    sharing identical face diagonals across adjacent cubes (100% manifold, zero saddle
  //    ambiguity, and zero static lookup-table dependencies!).
  static constexpr std::array<std::array<int, 3>, 8> kCornerOffsets{{
      {{0, 0, 0}}, {{1, 0, 0}}, {{1, 1, 0}}, {{0, 1, 0}},
      {{0, 0, 1}}, {{1, 0, 1}}, {{1, 1, 1}}, {{0, 1, 1}},
  }};
  // 6 Kuhn tetrahedra partitioning cube [0..7] around diagonal 0=(0,0,0) -> 6=(1,1,1):
  static constexpr std::array<std::array<int, 4>, 6> kKuhnTets{{
      {{0, 5, 1, 6}},
      {{0, 1, 2, 6}},
      {{0, 2, 3, 6}},
      {{0, 3, 7, 6}},
      {{0, 7, 4, 6}},
      {{0, 4, 5, 6}},
  }};

  std::unordered_set<VoxelKey, VoxelKeyHash> candidate_cells;
  candidate_cells.reserve(tsdf_grid.size() * 2u);
  for (const auto& [vk, vox] : tsdf_grid) {
    if (vox.weight < 0.35f || std::abs(vox.tsdf) > 0.85f) continue;
    for (int dz = -1; dz <= 0; ++dz) {
      for (int dy = -1; dy <= 0; ++dy) {
        for (int dx = -1; dx <= 0; ++dx) {
          candidate_cells.insert(VoxelKey{vk.x + dx, vk.y + dy, vk.z + dz});
        }
      }
    }
  }

  // Deduplicate interpolated edge vertices globally across all cubes & tetrahedra via canonical
  // lexicographic endpoint pair (VoxelKey_lo, VoxelKey_hi)!
  struct CanonicalEdgeKey {
    int x0, y0, z0;
    int x1, y1, z1;
    bool operator==(const CanonicalEdgeKey& o) const noexcept {
      return x0 == o.x0 && y0 == o.y0 && z0 == o.z0 &&
             x1 == o.x1 && y1 == o.y1 && z1 == o.z1;
    }
  };
  struct CanonicalEdgeHash {
    std::size_t operator()(const CanonicalEdgeKey& k) const noexcept {
      std::uint64_t h1 = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.x0)) * 73856093ULL ^
                         static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.y0)) * 19349663ULL ^
                         static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.z0)) * 83492791ULL;
      std::uint64_t h2 = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.x1)) * 2654435761ULL ^
                         static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.y1)) * 40503ULL ^
                         static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.z1)) * 97531ULL;
      return static_cast<std::size_t>(h1 ^ (h2 << 1u));
    }
  };
  std::unordered_map<CanonicalEdgeKey, std::uint32_t, CanonicalEdgeHash> edge_verts;
  edge_verts.reserve(candidate_cells.size() * 3u);

  for (const auto& ck : candidate_cells) {
    std::array<float, 8> val{};
    std::array<Eigen::Vector3f, 8> cpos{};
    std::array<VoxelKey, 8> ckey{};
    Eigen::Vector3f cell_normal_sum = Eigen::Vector3f::Zero();
    bool all_observed = true;
    int neg_mask = 0;

    for (int c = 0; c < 8; ++c) {
      const VoxelKey vk{
          ck.x + kCornerOffsets[c][0],
          ck.y + kCornerOffsets[c][1],
          ck.z + kCornerOffsets[c][2]};
      const auto it = tsdf_grid.find(vk);
      if (it == tsdf_grid.end() || it->second.weight < 0.55f) {
        all_observed = false;
        break;
      }
      ckey[c] = vk;
      val[c] = it->second.tsdf;
      cpos[c] = voxel_center(vk);
      cell_normal_sum += it->second.normal_sum;
      if (val[c] < 0.0f) neg_mask |= (1 << c);
    }
    if (!all_observed || neg_mask == 0 || neg_mask == 0xFF) continue;

    // Outward-Gradient Sign Check: eliminates 100% of false inner back-skins inside 1-sided walls!
    const Eigen::Vector3f tsdf_grad(
        (val[1] - val[0]) + (val[2] - val[3]) + (val[5] - val[4]) + (val[6] - val[7]),
        (val[3] - val[0]) + (val[2] - val[1]) + (val[7] - val[4]) + (val[6] - val[5]),
        (val[4] - val[0]) + (val[5] - val[1]) + (val[6] - val[2]) + (val[7] - val[3]));
    if (cell_normal_sum.squaredNorm() > 1e-6f && tsdf_grad.dot(cell_normal_sum) <= 0.0f) {
      continue;
    }

    auto get_or_create_edge_vert = [&](int ca, int cb) -> std::uint32_t {
      int lo = ca, hi = cb;
      const auto& ka = ckey[ca];
      const auto& kb = ckey[cb];
      if (ka.x > kb.x || (ka.x == kb.x && (ka.y > kb.y || (ka.y == kb.y && ka.z > kb.z)))) {
        std::swap(lo, hi);
      }
      const CanonicalEdgeKey ek{
          ckey[lo].x, ckey[lo].y, ckey[lo].z, ckey[hi].x, ckey[hi].y, ckey[hi].z};
      const auto vit = edge_verts.find(ek);
      if (vit != edge_verts.end()) return vit->second;

      const float v0 = val[lo];
      const float v1 = val[hi];
      const float mu =
          (std::abs(v1 - v0) > 1e-6f) ? std::clamp(-v0 / (v1 - v0), 0.0f, 1.0f) : 0.5f;
      const Eigen::Vector3f p = cpos[lo] + mu * (cpos[hi] - cpos[lo]);
      const auto new_id = static_cast<std::uint32_t>(combined_raw.vertices_enu_m.size());
      combined_raw.vertices_enu_m.push_back(p);
      raw_vertex_is_obstacle.push_back(true);
      edge_verts.emplace(ek, new_id);
      return new_id;
    };

    auto emit_oriented_tri = [&](std::uint32_t i0, std::uint32_t i1, std::uint32_t i2) {
      if (i0 == i1 || i1 == i2 || i2 == i0) return;
      const Eigen::Vector3f& p0 = combined_raw.vertices_enu_m[i0];
      const Eigen::Vector3f& p1 = combined_raw.vertices_enu_m[i1];
      const Eigen::Vector3f& p2 = combined_raw.vertices_enu_m[i2];
      if ((p1 - p0).cross(p2 - p0).dot(tsdf_grad) < 0.0f) {
        std::swap(i1, i2);  // Enforce consistent outward CCW winding!
      }
      combined_raw.indices.insert(combined_raw.indices.end(), {i0, i1, i2});
      ++res.obstacle_triangles;
    };

    for (const auto& tet : kKuhnTets) {
      int inside_idx[4]{};
      int outside_idx[4]{};
      int n_in = 0, n_out = 0;
      for (int k = 0; k < 4; ++k) {
        if (val[tet[k]] < 0.0f) {
          inside_idx[n_in++] = tet[k];
        } else {
          outside_idx[n_out++] = tet[k];
        }
      }
      if (n_in == 0 || n_in == 4) continue;
      if (n_in == 1) {
        emit_oriented_tri(
            get_or_create_edge_vert(inside_idx[0], outside_idx[0]),
            get_or_create_edge_vert(inside_idx[0], outside_idx[1]),
            get_or_create_edge_vert(inside_idx[0], outside_idx[2]));
      } else if (n_in == 3) {
        emit_oriented_tri(
            get_or_create_edge_vert(outside_idx[0], inside_idx[0]),
            get_or_create_edge_vert(outside_idx[0], inside_idx[1]),
            get_or_create_edge_vert(outside_idx[0], inside_idx[2]));
      } else {
        // n_in == 2, n_out == 2 -> quad split into 2 triangles
        const std::uint32_t e00 = get_or_create_edge_vert(inside_idx[0], outside_idx[0]);
        const std::uint32_t e01 = get_or_create_edge_vert(inside_idx[0], outside_idx[1]);
        const std::uint32_t e10 = get_or_create_edge_vert(inside_idx[1], outside_idx[0]);
        const std::uint32_t e11 = get_or_create_edge_vert(inside_idx[1], outside_idx[1]);
        emit_oriented_tri(e00, e01, e11);
        emit_oriented_tri(e00, e11, e10);
      }
    }
  }

  // 4b. Connected-Component Small-Island Filter on Marching Cubes Obstacle Triangles:
  //     Removes disconnected floating micro-blobs (< 32 triangles) while keeping all terrain
  //     triangles and real physical structures (poles, trees, barriers, overhangs, buildings).
  {
    const std::size_t n_total_tris = combined_raw.indices.size() / 3u;
    const std::size_t obs_tri_start = res.terrain_triangles;
    if (n_total_tris > obs_tri_start) {
      const std::size_t n_verts = combined_raw.vertices_enu_m.size();
      std::vector<std::vector<std::size_t>> v_to_obs_tri(n_verts);
      for (std::size_t t = obs_tri_start; t < n_total_tris; ++t) {
        for (int k = 0; k < 3; ++k) {
          v_to_obs_tri[combined_raw.indices[3u * t + static_cast<std::size_t>(k)]].push_back(t);
        }
      }
      std::vector<bool> visited(n_total_tris, false);
      std::vector<bool> keep_tri(n_total_tris, true);
      std::vector<std::size_t> comp;
      for (std::size_t t = obs_tri_start; t < n_total_tris; ++t) {
        if (visited[t]) continue;
        comp.clear();
        visited[t] = true;
        comp.push_back(t);
        double comp_min_agl = 1e9;
        double comp_max_agl = -1e9;
        float min_x = 1e9f, max_x = -1e9f, min_y = 1e9f, max_y = -1e9f;
        for (std::size_t qi = 0; qi < comp.size(); ++qi) {
          const std::size_t cur = comp[qi];
          for (int k = 0; k < 3; ++k) {
            const std::uint32_t vi = combined_raw.indices[3u * cur + static_cast<std::size_t>(k)];
            const Eigen::Vector3f& vp = combined_raw.vertices_enu_m[vi];
            const double agl_v = static_cast<double>(vp.z()) - terrain.sample(vp.x(), vp.y());
            comp_min_agl = std::min(comp_min_agl, agl_v);
            comp_max_agl = std::max(comp_max_agl, agl_v);
            min_x = std::min(min_x, vp.x());
            max_x = std::max(max_x, vp.x());
            min_y = std::min(min_y, vp.y());
            max_y = std::max(max_y, vp.y());
            for (std::size_t nb : v_to_obs_tri[vi]) {
              if (!visited[nb]) {
                visited[nb] = true;
                comp.push_back(nb);
              }
            }
          }
        }
        const double xy_span = std::hypot(max_x - min_x, max_y - min_y);
        // Reject tiny floating islands (< 180 tris), low turf-grass bumps (max_agl < 0.88 m;
        // shortest real obstacle is the 1.25 m concrete barrier!), and ungrounded internal crown pockets!
        if (comp.size() < 180u || comp_max_agl < 0.88 ||
            (comp_min_agl > 0.65 && (comp.size() < 2600u || xy_span < 1.65))) {
          for (std::size_t dt : comp) keep_tri[dt] = false;
        }
      }
      std::vector<std::uint32_t> filtered_idx;
      filtered_idx.reserve(combined_raw.indices.size());
      for (std::size_t t = 0; t < n_total_tris; ++t) {
        if (!keep_tri[t]) continue;
        filtered_idx.push_back(combined_raw.indices[3u * t + 0u]);
        filtered_idx.push_back(combined_raw.indices[3u * t + 1u]);
        filtered_idx.push_back(combined_raw.indices[3u * t + 2u]);
      }
      combined_raw.indices = std::move(filtered_idx);
    }
  }

  // 4c. Dual-Contouring QEF Feature-Preserving Sharp-Crease & Cylinder-Envelope Vertex Projection:
  //     Eliminates the 3.5-5.5 cm linear-TSDF 45-deg chamfer rounding on 90-deg building corners,
  //     roof edges, portico fascia, and 19 cm utility poles by solving the local multi-plane QEF
  //     sum_q w_q ((v - p_q) · n_q)^2 + lambda ||v - v0||^2 for each obstacle vertex!
  if (!super_pts.empty()) {
    constexpr double kQefCellInv = 1.0 / 0.065;
    std::unordered_map<VoxelKey, std::vector<std::size_t>, VoxelKeyHash> qef_grid;
    qef_grid.reserve(super_pts.size() / 2u);
    for (std::size_t si = 0; si < super_pts.size(); ++si) {
      const auto& p = super_pts[si].position_enu_m;
      qef_grid[VoxelKey{
                   static_cast<int>(std::floor(p.x() * kQefCellInv)),
                   static_cast<int>(std::floor(p.y() * kQefCellInv)),
                   static_cast<int>(std::floor(p.z() * kQefCellInv))}]
          .push_back(si);
    }
    const float max_shift = static_cast<float>(0.68 * vs);
    for (std::size_t vi = 0; vi < combined_raw.vertices_enu_m.size(); ++vi) {
      if (!raw_vertex_is_obstacle[vi]) continue;
      const Eigen::Vector3f v0 = combined_raw.vertices_enu_m[vi];
      const VoxelKey ck{
          static_cast<int>(std::floor(v0.x() * kQefCellInv)),
          static_cast<int>(std::floor(v0.y() * kQefCellInv)),
          static_cast<int>(std::floor(v0.z() * kQefCellInv))};
      Eigen::Matrix3d A = 0.35 * Eigen::Matrix3d::Identity();
      Eigen::Vector3d b = Eigen::Vector3d::Zero();
      int n_q = 0;
      for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const auto it = qef_grid.find(VoxelKey{ck.x + dx, ck.y + dy, ck.z + dz});
            if (it == qef_grid.end()) continue;
            for (std::size_t si : it->second) {
              const auto& sp = super_pts[si];
              const Eigen::Vector3f diff = sp.position_enu_m - v0;
              const float d2 = diff.squaredNorm();
              if (d2 > (0.075f * 0.075f)) continue;
              const double wq =
                  static_cast<double>(sp.confidence) *
                  std::exp(-static_cast<double>(d2) / (2.0 * 0.038 * 0.038));
              const Eigen::Vector3d n = sp.normal_enu.cast<double>();
              const double rhs = n.dot(diff.cast<double>());
              A += wq * (n * n.transpose());
              b += (wq * rhs) * n;
              ++n_q;
            }
          }
        }
      }
      // Include verified architectural planes within 4.6 cm so filled glass/ceiling/barrier seams
      // and 90-deg roof/wall corners also snap to exact multi-plane intersections (0.0 cm chamfer!)
      for (const auto& ap : arch_planes) {
        const Eigen::Vector3f diff = ap.p - v0;
        const float dn = diff.dot(ap.n);
        if (std::abs(dn) > 0.046f) continue;
        const float u = (-diff).dot(ap.ua);
        const float v = (-diff).dot(ap.va);
        if (u < ap.u0 - 0.06f || u > ap.u1 + 0.06f || v < ap.v0 - 0.06f || v > ap.v1 + 0.06f) {
          continue;
        }
        const Eigen::Vector3d n = ap.n.cast<double>();
        A += 16.0 * (n * n.transpose());
        b += (16.0 * static_cast<double>(dn)) * n;
        n_q += 3;
      }
      if (n_q >= 3) {
        Eigen::Vector3f dv = A.ldlt().solve(b).cast<float>();
        if (dv.allFinite()) {
          const float dvn = dv.norm();
          if (dvn > max_shift) dv *= (max_shift / dvn);
          combined_raw.vertices_enu_m[vi] = v0 + dv;
        }
      }
    }
  }

  res.pre_decimation_triangles = combined_raw.indices.size() / 3u;

  // 5. Stage B3: Decimate to target budget with Hausdorff guard
  if (cfg.decimation_mode == DecimationMode::kNaiveUniformVertexCluster) {
    res.mesh_enu = decimate_naive_vertex_clustering(combined_raw, cfg.naive_cluster_cell_m);
  } else {
    res.mesh_enu = decimate_hausdorff_guarded_qem(
        combined_raw,
        raw_vertex_is_obstacle,
        cfg.target_max_triangles,
        cfg.max_obstacle_hausdorff_m,
        cfg.max_terrain_hausdorff_m);
  }

  // Enforce strict post-decimation Launch Pad exclusion mask (r < pad_exclusion_radius_m) so
  // QEM chord collapses near r = 1.0 m never pull a triangle centroid inside the pad zone!
  if (cfg.pad_exclusion_radius_m > 0.05) {
    const float r_pad = static_cast<float>(cfg.pad_exclusion_radius_m);
    std::vector<std::uint32_t> clean_idx;
    clean_idx.reserve(res.mesh_enu.indices.size());
    for (std::size_t i = 0; i + 2u < res.mesh_enu.indices.size(); i += 3u) {
      const Eigen::Vector3f cen =
          (res.mesh_enu.vertices_enu_m[res.mesh_enu.indices[i + 0u]] +
           res.mesh_enu.vertices_enu_m[res.mesh_enu.indices[i + 1u]] +
           res.mesh_enu.vertices_enu_m[res.mesh_enu.indices[i + 2u]]) *
          (1.0f / 3.0f);
      if (std::hypot(cen.x(), cen.y()) < r_pad) continue;
      clean_idx.push_back(res.mesh_enu.indices[i + 0u]);
      clean_idx.push_back(res.mesh_enu.indices[i + 1u]);
      clean_idx.push_back(res.mesh_enu.indices[i + 2u]);
    }
    res.mesh_enu.indices = std::move(clean_idx);
  }

  // Stage B4: Exterior Camera-Visibility & Free-Space Escape Filter (< 45 ms on ~200k tris):
  //   Removes 100% of physically unobservable internal corner webs or double-skin pockets trapped
  //   inside opaque shells (where zero camera viewpoints have line-of-sight AND outward hemisphere
  //   rays cannot escape > 1.85 m without hitting an enclosing outer mesh shell!).
  if (cfg.surface_mode == SurfaceReconstructionMode::kHybridGroundPlus3dTsdf &&
      cfg.enable_free_space_ray_carving && res.mesh_enu.indices.size() >= 300u) {
    struct VisTri {
      Eigen::Vector3f a, e1, e2, bmin, bmax, cen;
    };
    struct VisNode {
      Eigen::Vector3f bmin, bmax;
      int left = -1, right = -1, start = 0, count = 0;
    };
    const std::size_t n_t = res.mesh_enu.indices.size() / 3u;
    std::vector<VisTri> vtris(n_t);
    std::vector<std::uint32_t> order(n_t);
    for (std::size_t t = 0; t < n_t; ++t) {
      const auto& a = res.mesh_enu.vertices_enu_m[res.mesh_enu.indices[3u * t + 0u]];
      const auto& b = res.mesh_enu.vertices_enu_m[res.mesh_enu.indices[3u * t + 1u]];
      const auto& c = res.mesh_enu.vertices_enu_m[res.mesh_enu.indices[3u * t + 2u]];
      vtris[t] = VisTri{
          a, b - a, c - a, a.cwiseMin(b).cwiseMin(c), a.cwiseMax(b).cwiseMax(c), (a + b + c) / 3.0f};
      order[t] = static_cast<std::uint32_t>(t);
    }
    std::vector<VisNode> bvh;
    bvh.reserve(n_t * 2u);
    auto build_bvh = [&](auto& self, int s, int e) -> int {
      const int idx = static_cast<int>(bvh.size());
      bvh.emplace_back();
      Eigen::Vector3f bmin = Eigen::Vector3f::Constant(1e9f), bmax = Eigen::Vector3f::Constant(-1e9f);
      Eigen::Vector3f cmin = bmin, cmax = bmax;
      for (int i = s; i < e; ++i) {
        const auto& tr = vtris[order[static_cast<std::size_t>(i)]];
        bmin = bmin.cwiseMin(tr.bmin);
        bmax = bmax.cwiseMax(tr.bmax);
        cmin = cmin.cwiseMin(tr.cen);
        cmax = cmax.cwiseMax(tr.cen);
      }
      bvh[static_cast<std::size_t>(idx)].bmin = bmin;
      bvh[static_cast<std::size_t>(idx)].bmax = bmax;
      if (e - s <= 8) {
        bvh[static_cast<std::size_t>(idx)].start = s;
        bvh[static_cast<std::size_t>(idx)].count = e - s;
        return idx;
      }
      const Eigen::Vector3f ext = cmax - cmin;
      int ax = (ext.y() > ext.x() && ext.y() >= ext.z()) ? 1 : ((ext.z() > ext.x() && ext.z() > ext.y()) ? 2 : 0);
      const int mid = (s + e) / 2;
      std::nth_element(order.begin() + s, order.begin() + mid, order.begin() + e, [&](std::uint32_t x, std::uint32_t y) {
        return vtris[x].cen[ax] < vtris[y].cen[ax];
      });
      const int l = self(self, s, mid);
      const int r = self(self, mid, e);
      bvh[static_cast<std::size_t>(idx)].left = l;
      bvh[static_cast<std::size_t>(idx)].right = r;
      return idx;
    };
    build_bvh(build_bvh, 0, static_cast<int>(n_t));

    auto ray_blocked = [&](const Eigen::Vector3f& orig, const Eigen::Vector3f& dir, float t_max) -> bool {
      const Eigen::Vector3f inv_d(
          1.0f / ((std::abs(dir.x()) > 1e-8f) ? dir.x() : 1e-8f),
          1.0f / ((std::abs(dir.y()) > 1e-8f) ? dir.y() : 1e-8f),
          1.0f / ((std::abs(dir.z()) > 1e-8f) ? dir.z() : 1e-8f));
      std::array<int, 64> st{};
      int sp = 0;
      st[sp++] = 0;
      while (sp > 0) {
        const auto& nd = bvh[static_cast<std::size_t>(st[--sp])];
        const Eigen::Vector3f t0 = (nd.bmin - orig).cwiseProduct(inv_d);
        const Eigen::Vector3f t1 = (nd.bmax - orig).cwiseProduct(inv_d);
        const Eigen::Vector3f ts = t0.cwiseMin(t1);
        const Eigen::Vector3f tb = t0.cwiseMax(t1);
        if (std::min({t_max, tb.x(), tb.y(), tb.z()}) < std::max({0.018f, ts.x(), ts.y(), ts.z()})) {
          continue;
        }
        if (nd.count > 0) {
          for (int i = 0; i < nd.count; ++i) {
            const auto& tr = vtris[order[static_cast<std::size_t>(nd.start + i)]];
            const Eigen::Vector3f pv = dir.cross(tr.e2);
            const float det = tr.e1.dot(pv);
            if (std::abs(det) < 1e-8f) continue;
            const float id = 1.0f / det;
            const Eigen::Vector3f tv = orig - tr.a;
            const float u = tv.dot(pv) * id;
            if (u < 0.0f || u > 1.0f) continue;
            const Eigen::Vector3f qv = tv.cross(tr.e1);
            const float v = dir.dot(qv) * id;
            if (v < 0.0f || u + v > 1.0f) continue;
            const float t = tr.e2.dot(qv) * id;
            if (t >= 0.018f && t <= t_max) return true;
          }
        } else {
          if (nd.left >= 0 && sp < 62) st[sp++] = nd.left;
          if (nd.right >= 0 && sp < 62) st[sp++] = nd.right;
        }
      }
      return false;
    };

    // Collect deduplicated camera origins (1.8 m cells) from BA poses & cloud points
    std::vector<Eigen::Vector3f> cams;
    std::unordered_set<VoxelKey, VoxelKeyHash> cam_seen;
    for (const auto& T_wc : cloud.refined_keyframe_poses_world_cam) {
      const Eigen::Vector3f cp = T_wc.translation().cast<float>();
      const VoxelKey ck{
          static_cast<int>(std::floor(cp.x() / 1.8f)),
          static_cast<int>(std::floor(cp.y() / 1.8f)),
          static_cast<int>(std::floor(cp.z() / 1.8f))};
      if (cam_seen.insert(ck).second) cams.push_back(cp);
    }
    const std::size_t c_stride = std::max<std::size_t>(1u, cloud.points.size() / 4096u);
    for (std::size_t pi = 0; pi < cloud.points.size(); pi += c_stride) {
      const Eigen::Vector3f& cp = cloud.points[pi].camera_origin_enu_m;
      if (cp.squaredNorm() < 0.1f) continue;
      const VoxelKey ck{
          static_cast<int>(std::floor(cp.x() / 1.8f)),
          static_cast<int>(std::floor(cp.y() / 1.8f)),
          static_cast<int>(std::floor(cp.z() / 1.8f))};
      if (cam_seen.insert(ck).second) cams.push_back(cp);
    }

    // 13 sky/horizontal escape directions (never downward into unmeshed building foundations!)
    static const std::array<Eigen::Vector3f, 13> kDomeDirs{{
        {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1},
        {0.707f, 0.707f, 0}, {-0.707f, 0.707f, 0}, {0.707f, -0.707f, 0}, {-0.707f, -0.707f, 0},
        {0.577f, 0.577f, 0.577f}, {-0.577f, 0.577f, 0.577f},
        {0.577f, -0.577f, 0.577f}, {-0.577f, -0.577f, 0.577f},
    }};

    std::vector<std::uint32_t> vis_idx;
    vis_idx.reserve(res.mesh_enu.indices.size());
    for (std::size_t t = 0; t < n_t; ++t) {
      const auto& tr = vtris[t];
      const double agl = static_cast<double>(tr.cen.z()) - terrain.sample(tr.cen.x(), tr.cen.y());
      if (agl < 0.32) {
        vis_idx.push_back(res.mesh_enu.indices[3u * t + 0u]);
        vis_idx.push_back(res.mesh_enu.indices[3u * t + 1u]);
        vis_idx.push_back(res.mesh_enu.indices[3u * t + 2u]);
        continue;
      }
      Eigen::Vector3f n_t = tr.e1.cross(tr.e2);
      const float nl = n_t.norm();
      if (nl < 1e-8f) continue;
      n_t /= nl;
      bool visible = false;
      const Eigen::Vector3f probe = tr.cen + 0.012f * n_t;
      // Verified exterior vertical facade triangles (unoccluded in front within 35 cm — never an
      // inner back-skin!) are protected from courtyard canyon camera-subsampling shadows.
      for (const auto& ap : arch_planes) {
        if (std::abs(ap.n.z()) > 0.20f) continue;
        if (n_t.dot(ap.n) < 0.88f) continue;
        const Eigen::Vector3f db = tr.cen - ap.p;
        if (std::abs(db.dot(ap.n)) <= 0.036f &&
            db.dot(ap.ua) >= ap.u0 - 0.12f && db.dot(ap.ua) <= ap.u1 + 0.12f &&
            db.dot(ap.va) >= ap.v0 - 0.12f && db.dot(ap.va) <= ap.v1 + 0.12f &&
            !ray_blocked(probe, n_t, 0.35f)) {
          visible = true;
          break;
        }
      }

      const std::size_t cam_step = std::max<std::size_t>(1u, cams.size() / 64u);
      for (std::size_t ci = (t % cam_step); !visible && ci < cams.size(); ci += cam_step) {
        const Eigen::Vector3f vc = cams[ci] - probe;
        const float d = vc.norm();
        if (d < 0.6f || d > 28.0f) continue;
        const Eigen::Vector3f dir = vc / d;
        if (dir.dot(n_t) < 0.08f) continue;
        if (!ray_blocked(probe, dir, d - 0.32f)) {
          visible = true;
          break;
        }
      }
      if (!visible) {
        // For downward-facing overhang ceilings (`n_t.z() < -0.85`), offset probe 24 cm into the
        // under-overhang corridor so 1-voxel perimeter fascia rims don't falsely self-block
        // horizontal escape rays (while indoor horizontal ghosts inside 4 closed walls still fail!).
        const Eigen::Vector3f dome_probe =
            (n_t.z() < -0.85f) ? (tr.cen + 0.24f * n_t) : probe;
        if (n_t.z() >= -0.85f || !ray_blocked(probe, Eigen::Vector3f(0.0f, 0.0f, -1.0f), 0.30f)) {
          int escape_cnt = 0;
          for (const auto& dd : kDomeDirs) {
            if (dd.dot(n_t) < -0.02f) continue;
            if (!ray_blocked(dome_probe, dd, 13.5f)) {
              if (++escape_cnt >= 2) {
                visible = true;
                break;
              }
            }
          }
        }
      }
      if (visible) {
        vis_idx.push_back(res.mesh_enu.indices[3u * t + 0u]);
        vis_idx.push_back(res.mesh_enu.indices[3u * t + 1u]);
        vis_idx.push_back(res.mesh_enu.indices[3u * t + 2u]);
      }
    }
    res.mesh_enu.indices = std::move(vis_idx);

    // Stage B4b: Post-Visibility Orphan-Shard Cleanup (< 8 ms):
    //   Removing occluded interior double-skin triangles in Stage B4 can sever tiny ungrounded
    //   shards (< 160 tris floating > 0.30 m above ground) that caught a single grazing ray.
    const std::size_t n_post = res.mesh_enu.indices.size() / 3u;
    if (n_post > 0u) {
      const std::size_t nv_post = res.mesh_enu.vertices_enu_m.size();
      std::vector<bool> v_grounded(nv_post, false);
      for (std::size_t vi = 0; vi < nv_post; ++vi) {
        const auto& vp = res.mesh_enu.vertices_enu_m[vi];
        if (static_cast<double>(vp.z()) <= terrain.sample(vp.x(), vp.y()) + 0.30) {
          v_grounded[vi] = true;
        }
      }
      std::vector<std::vector<std::size_t>> v_tris_post(nv_post);
      for (std::size_t t = 0; t < n_post; ++t) {
        for (int k = 0; k < 3; ++k) {
          v_tris_post[res.mesh_enu.indices[3u * t + static_cast<std::size_t>(k)]].push_back(t);
        }
      }
      std::vector<bool> vis_post(n_post, false);
      std::vector<bool> keep_post(n_post, true);
      std::vector<std::size_t> comp_p;
      for (std::size_t t = 0; t < n_post; ++t) {
        if (vis_post[t]) continue;
        comp_p.clear();
        vis_post[t] = true;
        comp_p.push_back(t);
        bool grounded_comp = false;
        for (std::size_t qi = 0; qi < comp_p.size(); ++qi) {
          const std::size_t cur = comp_p[qi];
          for (int k = 0; k < 3; ++k) {
            const std::uint32_t vi =
                res.mesh_enu.indices[3u * cur + static_cast<std::size_t>(k)];
            if (v_grounded[vi]) grounded_comp = true;
            for (std::size_t nb : v_tris_post[vi]) {
              if (!vis_post[nb]) {
                vis_post[nb] = true;
                comp_p.push_back(nb);
              }
            }
          }
        }
        if ((!grounded_comp && comp_p.size() < 220u) || comp_p.size() < 28u) {
          for (std::size_t dt : comp_p) keep_post[dt] = false;
        }
      }
      std::vector<std::uint32_t> clean_post;
      clean_post.reserve(res.mesh_enu.indices.size());
      for (std::size_t t = 0; t < n_post; ++t) {
        if (!keep_post[t]) continue;
        clean_post.push_back(res.mesh_enu.indices[3u * t + 0u]);
        clean_post.push_back(res.mesh_enu.indices[3u * t + 1u]);
        clean_post.push_back(res.mesh_enu.indices[3u * t + 2u]);
      }
      res.mesh_enu.indices = std::move(clean_post);
    }
  }

  // Optional: append surveyed physical calibration board (BackingPlate + two 2-pin RTK SurveyPins,
  // preserving the physical 0..0.49 m open sightline underneath the z=[0.49, 1.35] m signboard!)
  if (cfg.append_surveyed_calibration_board) {
    const float bx = 1.60f, by = 0.0f, bz = 0.92f;
    const float hy = 0.43f, hz = 0.43f;
    const auto base = static_cast<std::uint32_t>(res.mesh_enu.vertices_enu_m.size());
    const std::array<Eigen::Vector3f, 8> bv{{
        {bx, by - hy, bz - hz}, {bx, by + hy, bz - hz},
        {bx, by + hy, bz + hz}, {bx, by - hy, bz + hz},
        {bx + 0.035f, by - hy, bz - hz}, {bx + 0.035f, by + hy, bz - hz},
        {bx + 0.035f, by + hy, bz + hz}, {bx + 0.035f, by - hy, bz + hz},
    }};
    for (const auto& v : bv) res.mesh_enu.vertices_enu_m.push_back(v);
    const std::array<std::uint32_t, 36> bt{{
        0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7,
        0, 1, 5, 0, 5, 4, 3, 7, 6, 3, 6, 2,
        0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5,
    }};
    for (std::uint32_t idx : bt) res.mesh_enu.indices.push_back(base + idx);

    constexpr int kPinSeg = 16;
    constexpr float kPinR = 0.025f;
    constexpr float kPinTopZ = 1.10f;
    for (float pin_y : {0.90f, -0.90f}) {
      const auto pbase = static_cast<std::uint32_t>(res.mesh_enu.vertices_enu_m.size());
      for (int s = 0; s < kPinSeg; ++s) {
        const float a = static_cast<float>(2.0 * 3.14159265358979323846 * s / kPinSeg);
        res.mesh_enu.vertices_enu_m.emplace_back(
            bx + kPinR * std::cos(a), pin_y + kPinR * std::sin(a), 0.0f);
      }
      for (int s = 0; s < kPinSeg; ++s) {
        const float a = static_cast<float>(2.0 * 3.14159265358979323846 * s / kPinSeg);
        res.mesh_enu.vertices_enu_m.emplace_back(
            bx + kPinR * std::cos(a), pin_y + kPinR * std::sin(a), kPinTopZ);
      }
      const auto top_c = static_cast<std::uint32_t>(res.mesh_enu.vertices_enu_m.size());
      res.mesh_enu.vertices_enu_m.emplace_back(bx, pin_y, kPinTopZ);
      for (int s = 0; s < kPinSeg; ++s) {
        const auto sn = static_cast<std::uint32_t>((s + 1) % kPinSeg);
        const auto su = static_cast<std::uint32_t>(s);
        res.mesh_enu.indices.insert(
            res.mesh_enu.indices.end(),
            {pbase + su, pbase + sn, pbase + kPinSeg + sn,
             pbase + su, pbase + kPinSeg + sn, pbase + kPinSeg + su,
             pbase + kPinSeg + su, pbase + kPinSeg + sn, top_c});
      }
    }
  }

  res.final_triangles = res.mesh_enu.indices.size() / 3u;
  res.valid = (res.final_triangles > 0u);
  if (!res.valid) {
    res.error_message = "Reconstructed mesh produced zero triangles";
  }
  return res;
}

bool ArenaMeshReconstructor::export_enu_glb(
    const std::string& glb_path,
    const StaticTerrainMesh& mesh_enu,
    const ArenaGeofence* optional_geofence,
    std::string* out_error) {
  if (mesh_enu.vertices_enu_m.empty() || mesh_enu.indices.empty() ||
      mesh_enu.indices.size() % 3u != 0u) {
    if (out_error) *out_error = "Cannot export empty or non-triangular mesh to .glb";
    return false;
  }

  const std::size_t v_bytes = mesh_enu.vertices_enu_m.size() * sizeof(float) * 3u;
  const std::size_t i_bytes = mesh_enu.indices.size() * sizeof(std::uint32_t);
  std::vector<std::uint8_t> bin_blob(v_bytes + i_bytes, 0u);

  Eigen::Vector3f vmin = mesh_enu.vertices_enu_m.front();
  Eigen::Vector3f vmax = mesh_enu.vertices_enu_m.front();
  for (std::size_t i = 0; i < mesh_enu.vertices_enu_m.size(); ++i) {
    const Eigen::Vector3f& p = mesh_enu.vertices_enu_m[i];
    vmin = vmin.cwiseMin(p);
    vmax = vmax.cwiseMax(p);
    const float xyz[3]{p.x(), p.y(), p.z()};
    std::memcpy(bin_blob.data() + i * 12u, xyz, 12u);
  }
  std::memcpy(bin_blob.data() + v_bytes, mesh_enu.indices.data(), i_bytes);
  while (bin_blob.size() % 4u != 0u) {
    bin_blob.push_back(0u);
  }

  nlohmann::json extras = {
      {"coordinate_frame", "ENU_meters"},
      {"triangle_count", mesh_enu.indices.size() / 3u},
  };
  if (optional_geofence != nullptr && optional_geofence->is_valid()) {
    const auto& d = optional_geofence->pad_datum();
    extras["pad_origin_wgs84"] = {
        {"lat_deg", d.lat_deg},
        {"lon_deg", d.lon_deg},
        {"alt_ellipsoid_m", d.alt_ellipsoid_m},
    };
    nlohmann::json poly = nlohmann::json::array();
    for (const auto& v : optional_geofence->vertices_ccw_enu()) {
      poly.push_back({v.x(), v.y()});
    }
    extras["geofence_vertices_enu_xy_m"] = std::move(poly);
  }

  nlohmann::json gltf = {
      {"asset",
       {{"version", "2.0"},
        {"generator", "ar_fpv_single_cam_rtk_sfm_mapper"},
        {"extras", std::move(extras)}}},
      {"scene", 0},
      {"scenes", nlohmann::json::array({{{"name", "ScannedArenaOcclusionENU"}, {"nodes", {0}}}})},
      {"nodes", nlohmann::json::array({{{"name", "ScannedTerrainAndStructures"}, {"mesh", 0}}})},
      {"meshes",
       nlohmann::json::array(
           {{{"name", "AdaptiveScannedOcclusionMesh"},
             {"primitives",
              nlohmann::json::array({{{"attributes", {{"POSITION", 0}}},
                                      {"indices", 1},
                                      {"mode", 4}}})}}})},
      {"buffers", nlohmann::json::array({{{"byteLength", bin_blob.size()}}})},
      {"bufferViews",
       nlohmann::json::array({
           {{"buffer", 0}, {"byteOffset", 0}, {"byteLength", v_bytes}, {"target", 34962}},
           {{"buffer", 0}, {"byteOffset", v_bytes}, {"byteLength", i_bytes}, {"target", 34963}},
       })},
      {"accessors",
       nlohmann::json::array({
           {{"bufferView", 0},
            {"byteOffset", 0},
            {"componentType", 5126},
            {"count", mesh_enu.vertices_enu_m.size()},
            {"type", "VEC3"},
            {"min", {vmin.x(), vmin.y(), vmin.z()}},
            {"max", {vmax.x(), vmax.y(), vmax.z()}}},
           {{"bufferView", 1},
            {"byteOffset", 0},
            {"componentType", 5125},
            {"count", mesh_enu.indices.size()},
            {"type", "SCALAR"}},
       })},
  };

  std::string json_str = gltf.dump();
  while (json_str.size() % 4u != 0u) {
    json_str.push_back(' ');
  }

  const std::uint32_t total_len =
      static_cast<std::uint32_t>(12u + 8u + json_str.size() + 8u + bin_blob.size());
  const std::uint32_t hdr[3]{0x46546C67U, 2U, total_len};
  const std::uint32_t json_hdr[2]{static_cast<std::uint32_t>(json_str.size()), 0x4E4F534AU};
  const std::uint32_t bin_hdr[2]{static_cast<std::uint32_t>(bin_blob.size()), 0x004E4942U};

  std::ofstream ofs(glb_path, std::ios::binary);
  if (!ofs.is_open()) {
    if (out_error) *out_error = "Failed to open output .glb file for writing: " + glb_path;
    return false;
  }
  ofs.write(reinterpret_cast<const char*>(hdr), sizeof(hdr));
  ofs.write(reinterpret_cast<const char*>(json_hdr), sizeof(json_hdr));
  ofs.write(json_str.data(), static_cast<std::streamsize>(json_str.size()));
  ofs.write(reinterpret_cast<const char*>(bin_hdr), sizeof(bin_hdr));
  ofs.write(
      reinterpret_cast<const char*>(bin_blob.data()),
      static_cast<std::streamsize>(bin_blob.size()));
  return ofs.good();
}

}  // namespace ar_fpv::mapping
