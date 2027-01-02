#include "mesh_accuracy_evaluator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <random>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include "kannala_brandt.hpp"
#include "static_mesh_occlusion_provider.hpp"

namespace ar_fpv::mapping {

namespace {

double percentile_sorted(const std::vector<double>& sorted_vals, double pct) noexcept {
  if (sorted_vals.empty()) return 0.0;
  const double idx_f =
      std::clamp(pct * 0.01, 0.0, 1.0) * static_cast<double>(sorted_vals.size() - 1u);
  const auto i0 = static_cast<std::size_t>(std::floor(idx_f));
  const auto i1 = std::min(sorted_vals.size() - 1u, i0 + 1u);
  const double u = idx_f - static_cast<double>(i0);
  return (1.0 - u) * sorted_vals[i0] + u * sorted_vals[i1];
}

double compute_rmse(const std::vector<double>& vals) noexcept {
  if (vals.empty()) return 0.0;
  double s2 = 0.0;
  for (double v : vals) s2 += v * v;
  return std::sqrt(s2 / static_cast<double>(vals.size()));
}

float point_to_tri_dist_sq(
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

// Fast BVH Nearest-Point-on-Mesh & Ray-Intersection Index for Mesh Evaluation
class EvalMeshBvh {
 public:
  void build(const StaticTerrainMesh& mesh) {
    const std::size_t n_t = mesh.indices.size() / 3u;
    tris_.resize(n_t);
    order_.resize(n_t);
    for (std::size_t t = 0; t < n_t; ++t) {
      tris_[t].a = mesh.vertices_enu_m[mesh.indices[3u * t + 0u]];
      tris_[t].b = mesh.vertices_enu_m[mesh.indices[3u * t + 1u]];
      tris_[t].c = mesh.vertices_enu_m[mesh.indices[3u * t + 2u]];
      tris_[t].e1 = tris_[t].b - tris_[t].a;
      tris_[t].e2 = tris_[t].c - tris_[t].a;
      tris_[t].bmin = tris_[t].a.cwiseMin(tris_[t].b).cwiseMin(tris_[t].c);
      tris_[t].bmax = tris_[t].a.cwiseMax(tris_[t].b).cwiseMax(tris_[t].c);
      tris_[t].cen = (tris_[t].a + tris_[t].b + tris_[t].c) * (1.0f / 3.0f);
      order_[t] = static_cast<std::uint32_t>(t);
    }
    nodes_.clear();
    nodes_.reserve(n_t * 2u);
    if (n_t > 0u) build_rec(0, static_cast<int>(n_t));
  }

  [[nodiscard]] float nearest_surface_distance_m(const Eigen::Vector3f& p) const noexcept {
    if (nodes_.empty()) return 1e6f;
    float best_d2 = 1e12f;
    std::array<int, 64> stack{};
    int sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
      const Node& nd = nodes_[static_cast<std::size_t>(stack[--sp])];
      if (aabb_point_dist_sq(p, nd.bmin, nd.bmax) >= best_d2) continue;

      if (nd.count > 0) {
        for (int i = 0; i < nd.count; ++i) {
          const auto& tr = tris_[order_[static_cast<std::size_t>(nd.start + i)]];
          const float d2 = point_to_tri_dist_sq(p, tr.a, tr.b, tr.c);
          if (d2 < best_d2) best_d2 = d2;
        }
      } else {
        const float dl =
            (nd.left >= 0)
                ? aabb_point_dist_sq(
                      p,
                      nodes_[static_cast<std::size_t>(nd.left)].bmin,
                      nodes_[static_cast<std::size_t>(nd.left)].bmax)
                : 1e18f;
        const float dr =
            (nd.right >= 0)
                ? aabb_point_dist_sq(
                      p,
                      nodes_[static_cast<std::size_t>(nd.right)].bmin,
                      nodes_[static_cast<std::size_t>(nd.right)].bmax)
                : 1e18f;
        if (dl < dr) {
          if (dr < best_d2 && sp < 62) stack[sp++] = nd.right;
          if (dl < best_d2 && sp < 62) stack[sp++] = nd.left;
        } else {
          if (dl < best_d2 && sp < 62) stack[sp++] = nd.left;
          if (dr < best_d2 && sp < 62) stack[sp++] = nd.right;
        }
      }
    }
    return std::sqrt(best_d2);
  }

  [[nodiscard]] float raycast_depth_m(
      const Eigen::Vector3f& orig,
      const Eigen::Vector3f& dir,
      float t_max = 65.0f) const noexcept {
    if (nodes_.empty()) return t_max;
    const Eigen::Vector3f inv_dir(
        1.0f / ((std::abs(dir.x()) > 1e-8f) ? dir.x() : 1e-8f),
        1.0f / ((std::abs(dir.y()) > 1e-8f) ? dir.y() : 1e-8f),
        1.0f / ((std::abs(dir.z()) > 1e-8f) ? dir.z() : 1e-8f));

    float best_t = t_max;
    std::array<int, 64> stack{};
    int sp = 0;
    stack[sp++] = 0;

    while (sp > 0) {
      const Node& nd = nodes_[static_cast<std::size_t>(stack[--sp])];
      const Eigen::Vector3f t0 = (nd.bmin - orig).cwiseProduct(inv_dir);
      const Eigen::Vector3f t1 = (nd.bmax - orig).cwiseProduct(inv_dir);
      const Eigen::Vector3f ts = t0.cwiseMin(t1);
      const Eigen::Vector3f tb = t0.cwiseMax(t1);
      const float tmin = std::max({0.05f, ts.x(), ts.y(), ts.z()});
      const float tmax = std::min({best_t, tb.x(), tb.y(), tb.z()});
      if (tmax < tmin) continue;

      if (nd.count > 0) {
        for (int i = 0; i < nd.count; ++i) {
          const auto& tr = tris_[order_[static_cast<std::size_t>(nd.start + i)]];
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
          if (t >= 0.08f && t < best_t) best_t = t;
        }
      } else {
        if (nd.left >= 0 && sp < 62) stack[sp++] = nd.left;
        if (nd.right >= 0 && sp < 62) stack[sp++] = nd.right;
      }
    }
    return best_t;
  }

 private:
  struct Tri {
    Eigen::Vector3f a, b, c, e1, e2, bmin, bmax, cen;
  };
  struct Node {
    Eigen::Vector3f bmin, bmax;
    int left = -1;
    int right = -1;
    int start = 0;
    int count = 0;
  };

  static float aabb_point_dist_sq(
      const Eigen::Vector3f& p,
      const Eigen::Vector3f& bmin,
      const Eigen::Vector3f& bmax) noexcept {
    float d2 = 0.0f;
    for (int a = 0; a < 3; ++a) {
      if (p[a] < bmin[a]) {
        const float d = bmin[a] - p[a];
        d2 += d * d;
      } else if (p[a] > bmax[a]) {
        const float d = p[a] - bmax[a];
        d2 += d * d;
      }
    }
    return d2;
  }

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
      cmin = cmin.cwiseMin(t.cen);
      cmax = cmax.cwiseMax(t.cen);
    }
    nodes_[static_cast<std::size_t>(idx)].bmin = bmin;
    nodes_[static_cast<std::size_t>(idx)].bmax = bmax;

    if (end - start <= 8) {
      nodes_[static_cast<std::size_t>(idx)].start = start;
      nodes_[static_cast<std::size_t>(idx)].count = end - start;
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
        [&](std::uint32_t a, std::uint32_t b) { return tris_[a].cen[axis] < tris_[b].cen[axis]; });
    const int l = build_rec(start, mid);
    const int r = build_rec(mid, end);
    nodes_[static_cast<std::size_t>(idx)].left = l;
    nodes_[static_cast<std::size_t>(idx)].right = r;
    return idx;
  }

  std::vector<Tri> tris_;
  std::vector<std::uint32_t> order_;
  std::vector<Node> nodes_;
};

}  // namespace

MeshAccuracyReport MeshAccuracyEvaluator::evaluate_against_compound_gt(
    const StaticTerrainMesh& scanned_mesh_enu,
    const CompoundArenaGroundTruth& gt_arena,
    const MeshAccuracyGates& gates) {
  MeshAccuracyReport rep{};
  rep.scanned_triangles = scanned_mesh_enu.indices.size() / 3u;
  rep.gt_triangles = gt_arena.gt_mesh_enu.indices.size() / 3u;
  if (rep.scanned_triangles == 0u || rep.gt_triangles == 0u) {
    rep.error_message = "Scanned or ground-truth mesh is empty";
    return rep;
  }

  // Check pad exclusion zone (r < 0.98 m around Launch Pad (0,0), excluding surveyed board at x=1.60)
  for (std::size_t t = 0; t < rep.scanned_triangles; ++t) {
    const Eigen::Vector3f& a = scanned_mesh_enu.vertices_enu_m[scanned_mesh_enu.indices[3u * t + 0u]];
    const Eigen::Vector3f& b = scanned_mesh_enu.vertices_enu_m[scanned_mesh_enu.indices[3u * t + 1u]];
    const Eigen::Vector3f& c = scanned_mesh_enu.vertices_enu_m[scanned_mesh_enu.indices[3u * t + 2u]];
    const Eigen::Vector3f cen = (a + b + c) * (1.0f / 3.0f);
    if (std::hypot(cen.x(), cen.y()) < 0.98f) {
      ++rep.pad_zone_violating_triangles;
    }
  }

  EvalMeshBvh scan_bvh;
  scan_bvh.build(scanned_mesh_enu);

  EvalMeshBvh gt_bvh;
  gt_bvh.build(gt_arena.gt_mesh_enu);

  // 1. Sample area-weighted points across all visible GT obstacle triangles (`z > z_gnd + 0.25 m`)
  std::mt19937_64 rng(424242ULL);
  std::uniform_real_distribution<float> u01(0.0f, 1.0f);

  std::vector<double> obs_gt_to_scan_cm;
  std::vector<double> bldg_gt_to_scan_cm;
  std::vector<double> spec_gt_to_scan_cm;
  std::vector<double> tree_pole_gt_to_scan_cm;

  for (std::size_t t = 0; t < rep.gt_triangles; ++t) {
    const ArenaSurfaceClass cls =
        (t < gt_arena.triangle_classes.size()) ? gt_arena.triangle_classes[t]
                                               : ArenaSurfaceClass::kBuildingConcrete;
    if (cls == ArenaSurfaceClass::kTerrain) continue;

    const Eigen::Vector3f& a = gt_arena.gt_mesh_enu.vertices_enu_m[gt_arena.gt_mesh_enu.indices[3u * t + 0u]];
    const Eigen::Vector3f& b = gt_arena.gt_mesh_enu.vertices_enu_m[gt_arena.gt_mesh_enu.indices[3u * t + 1u]];
    const Eigen::Vector3f& c = gt_arena.gt_mesh_enu.vertices_enu_m[gt_arena.gt_mesh_enu.indices[3u * t + 2u]];
    const float area = 0.5f * (b - a).cross(c - a).norm();
    const int n_samp = std::max(2, static_cast<int>(std::ceil(area * 12.0f)));

    for (int s = 0; s < n_samp; ++s) {
      const float r1 = std::sqrt(u01(rng));
      const float r2 = u01(rng);
      const Eigen::Vector3f p = (1.0f - r1) * a + (r1 * (1.0f - r2)) * b + (r1 * r2) * c;
      const double z_gnd = CompoundUrbanParkSimulator::terrain_height_enu(p.x(), p.y());
      if (p.z() < z_gnd + 0.25) continue;

      const double d_cm = static_cast<double>(scan_bvh.nearest_surface_distance_m(p)) * 100.0;
      obs_gt_to_scan_cm.push_back(d_cm);

      if (cls == ArenaSurfaceClass::kBuildingConcrete ||
          cls == ArenaSurfaceClass::kBuildingOverhang ||
          cls == ArenaSurfaceClass::kSpecularGlassOrMetal) {
        bldg_gt_to_scan_cm.push_back(d_cm);
      }
      if (cls == ArenaSurfaceClass::kSpecularGlassOrMetal) {
        spec_gt_to_scan_cm.push_back(d_cm);
      }
      if (cls == ArenaSurfaceClass::kTreeTrunkOrCanopy ||
          cls == ArenaSurfaceClass::kThinUtilityPole) {
        tree_pole_gt_to_scan_cm.push_back(d_cm);
      }
    }
  }

  // 2. Sample area-weighted points across Scanned obstacle triangles -> GT (Precision & Bidirectional Hausdorff!)
  std::vector<double> obs_scan_to_gt_cm;
  struct GhostDiag {
    double d_cm = 0.0;
    Eigen::Vector3f p = Eigen::Vector3f::Zero();
  };
  std::vector<GhostDiag> worst_ghosts;
  const bool dbg_ghosts = (std::getenv("AR_FPV_DEBUG_AVOID") != nullptr);
  for (std::size_t t = 0; t < rep.scanned_triangles; ++t) {
    const Eigen::Vector3f& a = scanned_mesh_enu.vertices_enu_m[scanned_mesh_enu.indices[3u * t + 0u]];
    const Eigen::Vector3f& b = scanned_mesh_enu.vertices_enu_m[scanned_mesh_enu.indices[3u * t + 1u]];
    const Eigen::Vector3f& c = scanned_mesh_enu.vertices_enu_m[scanned_mesh_enu.indices[3u * t + 2u]];
    const Eigen::Vector3f cen = (a + b + c) * (1.0f / 3.0f);
    // Ignore calibration board box around (1.60, 0.0) if appended (board width = 1.80 m)
    if (std::abs(cen.x() - 1.60f) < 0.25f && std::abs(cen.y()) < 1.12f && cen.z() < 1.45f) continue;

    const double z_gnd = CompoundUrbanParkSimulator::terrain_height_enu(cen.x(), cen.y());
    if (cen.z() < z_gnd + 0.30) continue;

    const float area = 0.5f * (b - a).cross(c - a).norm();
    const int n_samp = std::max(1, static_cast<int>(std::ceil(area * 8.0f)));
    for (int s = 0; s < n_samp; ++s) {
      const float r1 = std::sqrt(u01(rng));
      const float r2 = u01(rng);
      const Eigen::Vector3f p = (1.0f - r1) * a + (r1 * (1.0f - r2)) * b + (r1 * r2) * c;
      if (p.z() < CompoundUrbanParkSimulator::terrain_height_enu(p.x(), p.y()) + 0.30) continue;
      const double d_cm = static_cast<double>(gt_bvh.nearest_surface_distance_m(p)) * 100.0;
      obs_scan_to_gt_cm.push_back(d_cm);
      if (dbg_ghosts && d_cm > 3.0) {
        worst_ghosts.push_back(GhostDiag{d_cm, p});
      }
    }
  }
  if (dbg_ghosts && !worst_ghosts.empty()) {
    std::sort(worst_ghosts.begin(), worst_ghosts.end(), [](const GhostDiag& x, const GhostDiag& y) {
      return x.d_cm > y.d_cm;
    });
    std::printf("    [EvalGhosts] total_over_3cm=%zu / %zu:\n", worst_ghosts.size(), obs_scan_to_gt_cm.size());
    for (std::size_t gi = 0; gi < std::min<std::size_t>(16u, worst_ghosts.size()); ++gi) {
      const std::size_t idx = (gi * (worst_ghosts.size() - 1u)) / std::max<std::size_t>(1u, std::min<std::size_t>(15u, worst_ghosts.size() - 1u));
      const auto& g = worst_ghosts[idx];
      std::printf("      ghost[%zu/%zu]: d=%.2f cm at (%.2f, %.2f, %.2f)\n",
                  idx, worst_ghosts.size(), g.d_cm, g.p.x(), g.p.y(), g.p.z());
    }
    std::fflush(stdout);
  }

  // Compute completeness (recall) and ghost-free precision before sorting
  if (!obs_gt_to_scan_cm.empty()) {
    std::size_t hit3 = 0, hit5 = 0;
    for (double d : obs_gt_to_scan_cm) {
      if (d <= 3.0) ++hit3;
      if (d <= 5.0) ++hit5;
    }
    rep.obstacle_recall_3cm_pct =
        100.0 * static_cast<double>(hit3) / static_cast<double>(obs_gt_to_scan_cm.size());
    rep.obstacle_recall_5cm_pct =
        100.0 * static_cast<double>(hit5) / static_cast<double>(obs_gt_to_scan_cm.size());
  }
  if (!spec_gt_to_scan_cm.empty()) {
    std::size_t hit5 = 0;
    for (double d : spec_gt_to_scan_cm) {
      if (d <= 5.0) ++hit5;
    }
    rep.specular_zone_recall_5cm_pct =
        100.0 * static_cast<double>(hit5) / static_cast<double>(spec_gt_to_scan_cm.size());
  }
  if (!obs_scan_to_gt_cm.empty()) {
    std::size_t ok5 = 0;
    for (double d : obs_scan_to_gt_cm) {
      if (d <= 5.0) ++ok5;
    }
    rep.ghost_free_precision_5cm_pct =
        100.0 * static_cast<double>(ok5) / static_cast<double>(obs_scan_to_gt_cm.size());
  }

  std::vector<double> bidir_obs = obs_gt_to_scan_cm;
  bidir_obs.insert(bidir_obs.end(), obs_scan_to_gt_cm.begin(), obs_scan_to_gt_cm.end());
  std::sort(bidir_obs.begin(), bidir_obs.end());
  rep.obstacle_rmse_cm = compute_rmse(bidir_obs);
  rep.obstacle_p95_cm = percentile_sorted(bidir_obs, 95.0);
  rep.obstacle_hausdorff_p99_cm = percentile_sorted(bidir_obs, 99.0);

  std::sort(bldg_gt_to_scan_cm.begin(), bldg_gt_to_scan_cm.end());
  rep.building_overhang_rmse_cm = compute_rmse(bldg_gt_to_scan_cm);
  rep.building_hausdorff_p99_cm = percentile_sorted(bldg_gt_to_scan_cm, 99.0);

  rep.specular_zone_rmse_cm = compute_rmse(spec_gt_to_scan_cm);

  std::sort(tree_pole_gt_to_scan_cm.begin(), tree_pole_gt_to_scan_cm.end());
  rep.tree_and_pole_rmse_cm = compute_rmse(tree_pole_gt_to_scan_cm);
  rep.tree_pole_hausdorff_p99_cm = percentile_sorted(tree_pole_gt_to_scan_cm, 99.0);

  // 3. Terrain Ground-Lock Vertical Accuracy across open flight corridor (downward raycast from +0.8 m AGL)
  std::vector<double> terr_dz_cm;
  const Eigen::Vector2d bmin = gt_arena.geofence.aabb_min_xy();
  const Eigen::Vector2d bmax = gt_arena.geofence.aabb_max_xy();
  for (double y = bmin.y() + 3.0; y <= bmax.y() - 3.0; y += 1.25) {
    for (double x = bmin.x() + 3.0; x <= bmax.x() - 3.0; x += 1.25) {
      if (gt_arena.geofence.signed_distance_to_boundary_m(x, y) < 2.8) continue;
      if (std::hypot(x, y) < 2.0) continue;
      const float z_true = static_cast<float>(CompoundUrbanParkSimulator::terrain_height_enu(x, y));
      // Only test open outdoor ground points (sky ray from z = 15.0 m downward hits z_true directly,
      // not a 5.4 m solid building roof or tree canopy!)
      const Eigen::Vector3f sky_probe(static_cast<float>(x), static_cast<float>(y), 15.0f);
      const float t_gt = gt_bvh.raycast_depth_m(sky_probe, Eigen::Vector3f(0.0f, 0.0f, -1.0f), 20.0f);
      if (std::abs((15.0f - t_gt) - z_true) > 0.08f) continue;

      const Eigen::Vector3f probe(static_cast<float>(x), static_cast<float>(y), z_true + 0.90f);
      const float t_sc = scan_bvh.raycast_depth_m(probe, Eigen::Vector3f(0.0f, 0.0f, -1.0f), 3.0f);
      if (t_sc < 2.9f) {
        const double z_sc = static_cast<double>(probe.z() - t_sc);
        terr_dz_cm.push_back(std::abs(z_sc - static_cast<double>(z_true)) * 100.0);
      }
    }
  }
  std::sort(terr_dz_cm.begin(), terr_dz_cm.end());
  rep.terrain_z_rmse_cm = compute_rmse(terr_dz_cm);
  rep.terrain_z_p95_cm = percentile_sorted(terr_dz_cm, 95.0);

  // 4. Under-Overhang Cantilevered Portico Corridor Clearance Check:
  //    Horizontal East-West rays underneath the portico (x: 17.0 -> 24.5, y in [-2.8, -1.1], z in [0.8, 2.85])
  //    must pass cleanly through without hitting collapsed 2.5D curtain walls!
  {
    int total_rays = 0;
    int clear_rays = 0;
    for (float y = -2.75f; y <= -1.10f; y += 0.35f) {
      for (float z = 0.85f; z <= 2.80f; z += 0.35f) {
        ++total_rays;
        const float d_hit = scan_bvh.raycast_depth_m(
            Eigen::Vector3f(17.0f, y, z), Eigen::Vector3f(1.0f, 0.0f, 0.0f), 8.0f);
        if (d_hit > 7.5f) ++clear_rays;
      }
    }
    rep.under_overhang_clear_pct =
        (total_rays > 0) ? (100.0 * static_cast<double>(clear_rays) / total_rays) : 100.0;
  }

  // 5. 32-Pose Horizontal FPV Fisheye Silhouette Occlusion IoU Sweep around Buildings, Poles & Trees
  {
    // Evaluate virtual background plane at r_gate = 18.0 m behind occluding foreground structures
    // from 32 diverse FPV flight poses across the corridor & 360-deg orbit!
    struct EvalView {
      Eigen::Vector3f pos_enu;
      Eigen::Vector3f look_target_enu;
      float gate_dist_m;
    };
    std::vector<EvalView> views;
    // 16 corridor & slalom views looking through trees, poles, portico overhang, and hangar glass corner
    for (int k = 0; k < 16; ++k) {
      const float u = static_cast<float>(k) / 15.0f;
      const float x = 4.5f + 24.0f * u;
      const float y = 2.8f * std::sin(3.4f * u) - 0.5f;
      const float z = 1.9f + 0.7f * std::cos(2.7f * u);
      views.push_back(EvalView{
          Eigen::Vector3f(x, y, z),
          Eigen::Vector3f(x + 11.0f, -1.2f * std::sin(2.5f * u), 2.5f),
          14.5f});
    }
    // 16 360-deg orbit views looking inward across hangar walls, glass bays, tower & trees
    for (int k = 0; k < 16; ++k) {
      const float ang = static_cast<float>((2.0 * 3.14159265358979323846 * k) / 16.0);
      const Eigen::Vector3f center(24.0f, -0.5f, 2.8f);
      const Eigen::Vector3f pos(
          center.x() + 14.5f * std::cos(ang),
          center.y() + 11.5f * std::sin(ang),
          2.6f + 1.1f * std::sin(2.0f * ang));
      if (!gt_arena.geofence.contains_xy(pos.x(), pos.y())) continue;
      views.push_back(EvalView{pos, center, 17.5f});
    }

    // Subsampled 160x90 fisheye ray grid for fast 32-view silhouette mask IoU
    const int sw = 160;
    const int sh = 90;
    const double sx = static_cast<double>(gt_arena.intrinsics.width) / sw;
    const double sy = static_cast<double>(gt_arena.intrinsics.height) / sh;
    std::vector<Eigen::Vector3f> sub_rays(static_cast<std::size_t>(sw * sh));
    for (int iy = 0; iy < sh; ++iy) {
      for (int ix = 0; ix < sw; ++ix) {
        sub_rays[static_cast<std::size_t>(iy * sw + ix)] =
            unproject_pixel_to_unit_ray_rdf(
                gt_arena.intrinsics, (ix + 0.5) * sx, (iy + 0.5) * sy)
                .cast<float>();
      }
    }

    std::vector<double> ious;
    for (const auto& vw : views) {
      const Eigen::Vector3f fwd = (vw.look_target_enu - vw.pos_enu).normalized();
      const Eigen::Vector3f right = fwd.cross(Eigen::Vector3f::UnitZ()).normalized();
      const Eigen::Vector3f down = fwd.cross(right).normalized();
      Eigen::Matrix3f R_wc;
      R_wc.col(0) = right;
      R_wc.col(1) = down;
      R_wc.col(2) = fwd;

      std::size_t inter = 0;
      std::size_t uni = 0;
      for (const auto& r_rdf : sub_rays) {
        if (r_rdf.z() <= 0.15f) continue;
        const Eigen::Vector3f dir_w = (R_wc * r_rdf).normalized();
        const float d_gt = gt_bvh.raycast_depth_m(vw.pos_enu, dir_w, vw.gate_dist_m + 2.0f);
        const float d_sc = scan_bvh.raycast_depth_m(vw.pos_enu, dir_w, vw.gate_dist_m + 2.0f);
        // Occluded = foreground obstacle closer than virtual entity plane at `vw.gate_dist_m`
        const bool occ_gt = (d_gt < vw.gate_dist_m);
        const bool occ_sc = (d_sc < vw.gate_dist_m);
        if (occ_gt && occ_sc) ++inter;
        if (occ_gt || occ_sc) ++uni;
      }
      if (uni >= 30u) {
        ious.push_back(static_cast<double>(inter) / static_cast<double>(uni));
      }
    }

    std::sort(ious.begin(), ious.end());
    if (!ious.empty()) {
      double s = 0.0;
      for (double v : ious) s += v;
      rep.mean_silhouette_iou = s / static_cast<double>(ious.size());
      rep.p05_silhouette_iou = percentile_sorted(ious, 5.0);
      rep.min_silhouette_iou = ious.front();
    }
  }

  // 6. Enforce all quantitative Mesh-vs-GT accuracy gates
  if (rep.scanned_triangles < gates.min_triangles || rep.scanned_triangles > gates.max_triangles) {
    rep.failed_gates.push_back("triangle_budget");
  }
  if (rep.pad_zone_violating_triangles > 0u) {
    rep.failed_gates.push_back("pad_exclusion_mask");
  }
  if (rep.obstacle_rmse_cm > gates.max_obstacle_rmse_cm) {
    rep.failed_gates.push_back("obstacle_rmse_cm");
  }
  if (rep.obstacle_p95_cm > gates.max_obstacle_p95_cm) {
    rep.failed_gates.push_back("obstacle_p95_cm");
  }
  if (rep.obstacle_hausdorff_p99_cm > gates.max_obstacle_hausdorff_p99_cm) {
    rep.failed_gates.push_back("obstacle_hausdorff_p99_cm");
  }
  if (rep.building_hausdorff_p99_cm > gates.max_building_hausdorff_p99_cm) {
    rep.failed_gates.push_back("building_hausdorff_p99_cm");
  }
  if (rep.tree_pole_hausdorff_p99_cm > gates.max_tree_pole_hausdorff_p99_cm) {
    rep.failed_gates.push_back("tree_pole_hausdorff_p99_cm");
  }
  if (rep.terrain_z_rmse_cm > gates.max_terrain_z_rmse_cm) {
    rep.failed_gates.push_back("terrain_z_rmse_cm");
  }
  if (rep.terrain_z_p95_cm > gates.max_terrain_z_p95_cm) {
    rep.failed_gates.push_back("terrain_z_p95_cm");
  }
  if (rep.obstacle_recall_3cm_pct < gates.min_obstacle_recall_3cm_pct) {
    rep.failed_gates.push_back("obstacle_recall_3cm_pct");
  }
  if (rep.obstacle_recall_5cm_pct < gates.min_obstacle_recall_5cm_pct) {
    rep.failed_gates.push_back("obstacle_recall_5cm_pct");
  }
  if (rep.specular_zone_recall_5cm_pct < gates.min_specular_zone_recall_5cm_pct) {
    rep.failed_gates.push_back("specular_zone_recall_5cm_pct");
  }
  if (rep.ghost_free_precision_5cm_pct < gates.min_ghost_free_precision_5cm_pct) {
    rep.failed_gates.push_back("ghost_free_precision_5cm_pct");
  }
  if (rep.mean_silhouette_iou < gates.min_mean_silhouette_iou) {
    rep.failed_gates.push_back("mean_silhouette_iou");
  }
  if (rep.p05_silhouette_iou < gates.min_p05_silhouette_iou) {
    rep.failed_gates.push_back("p05_silhouette_iou");
  }
  if (rep.under_overhang_clear_pct < gates.min_under_overhang_clear_pct) {
    rep.failed_gates.push_back("under_overhang_clear_pct");
  }

  rep.valid = true;
  rep.passes_all_gates = rep.failed_gates.empty();
  return rep;
}

MeshAccuracyReport MeshAccuracyEvaluator::evaluate_glb_against_gt_glb(
    const std::string& scanned_glb_path,
    const std::string& gt_glb_path,
    bool use_compound_urban_park_classes,
    const MeshAccuracyGates& gates) {
  MeshAccuracyReport rep{};
  StaticMeshOcclusionProvider scan_loader(1.0f);
  std::string err;
  if (!scan_loader.load_from_glb_file(scanned_glb_path, &err)) {
    rep.error_message = "Failed to load scanned .glb: " + err;
    return rep;
  }

  CompoundArenaGroundTruth gt = CompoundUrbanParkSimulator::build_ground_truth(false);
  if (!use_compound_urban_park_classes && !gt_glb_path.empty()) {
    StaticMeshOcclusionProvider gt_loader(1.0f);
    if (!gt_loader.load_from_glb_file(gt_glb_path, &err)) {
      rep.error_message = "Failed to load ground-truth .glb: " + err;
      return rep;
    }
    gt.gt_mesh_enu = gt_loader.filtered_mesh();
    gt.triangle_classes.assign(
        gt.gt_mesh_enu.indices.size() / 3u, ArenaSurfaceClass::kBuildingConcrete);
  }
  return evaluate_against_compound_gt(scan_loader.filtered_mesh(), gt, gates);
}

bool MeshAccuracyEvaluator::write_report_json(
    const MeshAccuracyReport& rep,
    const std::string& out_json_path) {
  nlohmann::json j = {
      {"valid", rep.valid},
      {"passes_all_gates", rep.passes_all_gates},
      {"failed_gates", rep.failed_gates},
      {"scanned_triangles", rep.scanned_triangles},
      {"gt_triangles", rep.gt_triangles},
      {"pad_zone_violating_triangles", rep.pad_zone_violating_triangles},
      {"obstacle_rmse_cm", rep.obstacle_rmse_cm},
      {"obstacle_p95_cm", rep.obstacle_p95_cm},
      {"obstacle_hausdorff_p99_cm", rep.obstacle_hausdorff_p99_cm},
      {"building_overhang_rmse_cm", rep.building_overhang_rmse_cm},
      {"building_hausdorff_p99_cm", rep.building_hausdorff_p99_cm},
      {"specular_zone_rmse_cm", rep.specular_zone_rmse_cm},
      {"specular_zone_recall_5cm_pct", rep.specular_zone_recall_5cm_pct},
      {"tree_and_pole_rmse_cm", rep.tree_and_pole_rmse_cm},
      {"tree_pole_hausdorff_p99_cm", rep.tree_pole_hausdorff_p99_cm},
      {"terrain_z_rmse_cm", rep.terrain_z_rmse_cm},
      {"terrain_z_p95_cm", rep.terrain_z_p95_cm},
      {"obstacle_recall_3cm_pct", rep.obstacle_recall_3cm_pct},
      {"obstacle_recall_5cm_pct", rep.obstacle_recall_5cm_pct},
      {"ghost_free_precision_5cm_pct", rep.ghost_free_precision_5cm_pct},
      {"mean_silhouette_iou", rep.mean_silhouette_iou},
      {"p05_silhouette_iou", rep.p05_silhouette_iou},
      {"min_silhouette_iou", rep.min_silhouette_iou},
      {"under_overhang_clear_pct", rep.under_overhang_clear_pct},
  };
  std::ofstream ofs(out_json_path);
  if (!ofs.is_open()) return false;
  ofs << j.dump(2) << "\n";
  return ofs.good();
}

void MeshAccuracyEvaluator::print_scorecard(const MeshAccuracyReport& rep) {
  std::printf(
      "\n================================================================================\n"
      "  AR FPV Scanned Arena Mesh vs. Ground-Truth Geometric Accuracy Scorecard\n"
      "================================================================================\n"
      "  Triangles (Scanned / GT)          : %zu / %zu (budget 4k..250k, pad_violations=%zu)\n"
      "  Overall Obstacle Surface Error    : RMSE=%.2f cm (<=1.85) | P95=%.2f cm (<=2.60) | P99 Hausdorff=%.2f cm (<=3.00)\n"
      "  Buildings & Portico Overhang      : RMSE=%.2f cm | P99 Hausdorff=%.2f cm (<=3.00)\n"
      "  Specular Glass & Metal Zones      : RMSE=%.2f cm | Recall@5cm=%.2f%% (>=94.0%%)\n"
      "  Trees, Canopies & Thin Poles      : RMSE=%.2f cm | P99 Hausdorff=%.2f cm (<=3.00)\n"
      "  Terrain Ground-Lock Elevation |Z| : RMSE=%.2f cm (<=2.00) | P95=%.2f cm (<=3.50)\n"
      "  Completeness & Ghost-Free Rate    : Recall@3cm=%.2f%% (>=90%%) | Recall@5cm=%.2f%% (>=96.5%%) | Precision@5cm=%.2f%% (>=97.5%%)\n"
      "  Under-Portico Corridor Clearance  : %.2f%% (>=98.0%% open rays)\n"
      "  32-View FPV Silhouette Occlusion  : Mean IoU=%.4f (>=0.955) | P05=%.4f (>=0.910) | Min=%.4f\n"
      "  OVERALL MESH GATE VERDICT         : %s\n",
      rep.scanned_triangles,
      rep.gt_triangles,
      rep.pad_zone_violating_triangles,
      rep.obstacle_rmse_cm,
      rep.obstacle_p95_cm,
      rep.obstacle_hausdorff_p99_cm,
      rep.building_overhang_rmse_cm,
      rep.building_hausdorff_p99_cm,
      rep.specular_zone_rmse_cm,
      rep.specular_zone_recall_5cm_pct,
      rep.tree_and_pole_rmse_cm,
      rep.tree_pole_hausdorff_p99_cm,
      rep.terrain_z_rmse_cm,
      rep.terrain_z_p95_cm,
      rep.obstacle_recall_3cm_pct,
      rep.obstacle_recall_5cm_pct,
      rep.ghost_free_precision_5cm_pct,
      rep.under_overhang_clear_pct,
      rep.mean_silhouette_iou,
      rep.p05_silhouette_iou,
      rep.min_silhouette_iou,
      rep.passes_all_gates ? "PASS (16/16 MESH GATES)" : "FAIL");
  if (!rep.failed_gates.empty()) {
    std::printf("  Failed Gates                      : ");
    for (std::size_t i = 0; i < rep.failed_gates.size(); ++i) {
      std::printf("%s%s", i ? ", " : "", rep.failed_gates[i].c_str());
    }
    std::printf("\n");
  }
  std::printf("================================================================================\n");
}

}  // namespace ar_fpv::mapping
