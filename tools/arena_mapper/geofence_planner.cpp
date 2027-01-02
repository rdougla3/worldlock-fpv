#include "geofence_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <queue>
#include <sstream>
#include <tuple>
#include <unordered_map>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include "kannala_brandt.hpp"

namespace ar_fpv::mapping {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

// WGS-84 reference ellipsoid constants
constexpr double kWgs84A = 6378137.0;
constexpr double kWgs84F = 1.0 / 298.257223563;
constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);

Eigen::Matrix3d enu_from_ecef_rotation(double lat0_deg, double lon0_deg) noexcept {
  const double phi = lat0_deg * kDegToRad;
  const double lam = lon0_deg * kDegToRad;
  const double sp = std::sin(phi);
  const double cp = std::cos(phi);
  const double sl = std::sin(lam);
  const double cl = std::cos(lam);

  Eigen::Matrix3d R;
  R << -sl,        cl,       0.0,
       -sp * cl,  -sp * sl,  cp,
        cp * cl,   cp * sl,  sp;
  return R;
}

double wrap_angle_pi(double a) noexcept {
  while (a > kPi) {
    a -= 2.0 * kPi;
  }
  while (a < -kPi) {
    a += 2.0 * kPi;
  }
  return a;
}

double point_to_segment_distance_2d(
    const Eigen::Vector2d& p,
    const Eigen::Vector2d& a,
    const Eigen::Vector2d& b) noexcept {
  const Eigen::Vector2d ab = b - a;
  const double len2 = ab.squaredNorm();
  if (len2 <= 1e-16) {
    return (p - a).norm();
  }
  const double t = std::clamp((p - a).dot(ab) / len2, 0.0, 1.0);
  return (p - (a + t * ab)).norm();
}

bool segments_properly_intersect_2d(
    const Eigen::Vector2d& a1,
    const Eigen::Vector2d& a2,
    const Eigen::Vector2d& b1,
    const Eigen::Vector2d& b2) noexcept {
  auto cross2 = [](const Eigen::Vector2d& u, const Eigen::Vector2d& v) {
    return u.x() * v.y() - u.y() * v.x();
  };
  const Eigen::Vector2d da = a2 - a1;
  const Eigen::Vector2d db = b2 - b1;
  const double d1 = cross2(da, b1 - a1);
  const double d2 = cross2(da, b2 - a1);
  const double d3 = cross2(db, a1 - b1);
  const double d4 = cross2(db, a2 - b1);
  return ((d1 > 1e-9 && d2 < -1e-9) || (d1 < -1e-9 && d2 > 1e-9)) &&
         ((d3 > 1e-9 && d4 < -1e-9) || (d3 < -1e-9 && d4 > 1e-9));
}

double polygon_signed_area_2d(const std::vector<Eigen::Vector2d>& poly) noexcept {
  if (poly.size() < 3u) {
    return 0.0;
  }
  double acc = 0.0;
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const auto& p0 = poly[i];
    const auto& p1 = poly[(i + 1u) % poly.size()];
    acc += p0.x() * p1.y() - p1.x() * p0.y();
  }
  return 0.5 * acc;
}

bool is_simple_polygon_2d(const std::vector<Eigen::Vector2d>& poly) noexcept {
  const std::size_t n = poly.size();
  if (n < 3u) {
    return false;
  }
  for (std::size_t i = 0; i < n; ++i) {
    const auto& a1 = poly[i];
    const auto& a2 = poly[(i + 1u) % n];
    if ((a2 - a1).norm() < 1e-4) {
      return false;
    }
    for (std::size_t j = i + 2u; j < n; ++j) {
      if (i == 0u && j == n - 1u) {
        continue;
      }
      const auto& b1 = poly[j];
      const auto& b2 = poly[(j + 1u) % n];
      if (segments_properly_intersect_2d(a1, a2, b1, b2)) {
        return false;
      }
    }
  }
  return true;
}

bool polygon_contains_xy(
    const std::vector<Eigen::Vector2d>& ccw,
    const Eigen::Vector2d& bmin,
    const Eigen::Vector2d& bmax,
    double x,
    double y) noexcept {
  if (ccw.size() < 3u || x < bmin.x() - 1e-6 || x > bmax.x() + 1e-6 || y < bmin.y() - 1e-6 ||
      y > bmax.y() + 1e-6) {
    return false;
  }
  const Eigen::Vector2d p(x, y);
  bool inside = false;
  const std::size_t n = ccw.size();
  for (std::size_t i = 0, j = n - 1u; i < n; j = i++) {
    const Eigen::Vector2d& pi = ccw[i];
    const Eigen::Vector2d& pj = ccw[j];
    if (point_to_segment_distance_2d(p, pj, pi) <= 1e-7) {
      return true;
    }
    const bool cond = ((pi.y() > y) != (pj.y() > y)) &&
                      (x < (pj.x() - pi.x()) * (y - pi.y()) / (pj.y() - pi.y()) + pi.x());
    if (cond) {
      inside = !inside;
    }
  }
  return inside;
}

double polygon_signed_distance_m(
    const std::vector<Eigen::Vector2d>& ccw,
    const Eigen::Vector2d& bmin,
    const Eigen::Vector2d& bmax,
    double x,
    double y) noexcept {
  if (ccw.size() < 3u) {
    return -std::numeric_limits<double>::infinity();
  }
  const Eigen::Vector2d p(x, y);
  double min_d = std::numeric_limits<double>::infinity();
  const std::size_t n = ccw.size();
  for (std::size_t i = 0; i < n; ++i) {
    min_d = std::min(min_d, point_to_segment_distance_2d(p, ccw[i], ccw[(i + 1u) % n]));
  }
  return polygon_contains_xy(ccw, bmin, bmax, x, y) ? min_d : -min_d;
}

bool clean_and_orient_ccw_ring(
    const std::vector<Eigen::Vector2d>& raw_pts,
    std::vector<Eigen::Vector2d>* out_ccw,
    double* out_area,
    Eigen::Vector2d* out_bmin,
    Eigen::Vector2d* out_bmax,
    std::string* out_error) {
  std::vector<Eigen::Vector2d> ring;
  ring.reserve(raw_pts.size());
  for (const auto& v : raw_pts) {
    if (!v.allFinite()) {
      if (out_error) *out_error = "Geofence contains non-finite vertex coordinates";
      return false;
    }
    if (v.norm() > 10000.0) {
      if (out_error) *out_error = "Geofence vertex exceeds 10 km local ENU float32 guardrail";
      return false;
    }
    if (ring.empty() || (v - ring.back()).norm() > 1e-3) {
      ring.push_back(v);
    }
  }
  if (ring.size() >= 2u && (ring.front() - ring.back()).norm() <= 1e-3) {
    ring.pop_back();
  }
  if (ring.size() < 3u) {
    if (out_error) *out_error = "Geofence polygon requires at least 3 distinct vertices";
    return false;
  }
  double s_area = polygon_signed_area_2d(ring);
  if (std::abs(s_area) < 25.0) {
    if (out_error) *out_error = "Geofence polygon area is too small (< 25 m^2)";
    return false;
  }
  if (s_area < 0.0) {
    std::reverse(ring.begin(), ring.end());
    s_area = -s_area;
  }
  if (!is_simple_polygon_2d(ring)) {
    if (out_error) *out_error = "Geofence polygon has self-intersecting or degenerate edges";
    return false;
  }
  Eigen::Vector2d bmin = ring.front();
  Eigen::Vector2d bmax = ring.front();
  for (const auto& v : ring) {
    bmin = bmin.cwiseMin(v);
    bmax = bmax.cwiseMax(v);
  }
  *out_ccw = std::move(ring);
  *out_area = s_area;
  *out_bmin = bmin;
  *out_bmax = bmax;
  return true;
}

// Computes an inward miter-clamped offset ring for a CCW simple polygon.
std::vector<Eigen::Vector2d> build_ccw_inward_offset_ring(
    const std::vector<Eigen::Vector2d>& ccw,
    double inset_m) {
  const std::size_t n = ccw.size();
  if (n < 3u || inset_m <= 1e-6) {
    return ccw;
  }
  std::vector<Eigen::Vector2d> out;
  out.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d& prev = ccw[(i + n - 1u) % n];
    const Eigen::Vector2d& curr = ccw[i];
    const Eigen::Vector2d& next = ccw[(i + 1u) % n];

    Eigen::Vector2d e0 = (curr - prev);
    Eigen::Vector2d e1 = (next - curr);
    const double l0 = e0.norm();
    const double l1 = e1.norm();
    if (l0 < 1e-6 || l1 < 1e-6) {
      continue;
    }
    e0 /= l0;
    e1 /= l1;

    const Eigen::Vector2d n0(-e0.y(), e0.x());
    const Eigen::Vector2d n1(-e1.y(), e1.x());
    Eigen::Vector2d bis = n0 + n1;
    const double bis_norm = bis.norm();
    if (bis_norm < 1e-6) {
      out.push_back(curr + inset_m * n0);
    } else {
      bis /= bis_norm;
      const double denom = std::max(0.38, bis.dot(n0));
      out.push_back(curr + (inset_m / denom) * bis);
    }
  }
  return out;
}

// Ramer-Douglas-Peucker simplification for closed 2D polygon rings
std::vector<Eigen::Vector2d> simplify_closed_ring_rdp(
    const std::vector<Eigen::Vector2d>& ring,
    double eps_m) {
  if (ring.size() <= 6u) return ring;

  auto rdp_open = [&](auto& self,
                      const std::vector<Eigen::Vector2d>& pts,
                      std::size_t i0,
                      std::size_t i1,
                      std::vector<bool>& keep) -> void {
    if (i1 <= i0 + 1u) return;
    double max_d = -1.0;
    std::size_t best_k = i0;
    for (std::size_t k = i0 + 1u; k < i1; ++k) {
      const double d = point_to_segment_distance_2d(pts[k], pts[i0], pts[i1]);
      if (d > max_d) {
        max_d = d;
        best_k = k;
      }
    }
    if (max_d > eps_m) {
      keep[best_k] = true;
      self(self, pts, i0, best_k, keep);
      self(self, pts, best_k, i1, keep);
    }
  };

  // Split closed ring at diametrically opposite extreme vertices
  std::size_t idx_a = 0;
  std::size_t idx_b = ring.size() / 2u;
  double best_span = -1.0;
  for (std::size_t i = 0; i < ring.size(); ++i) {
    const std::size_t j = (i + ring.size() / 2u) % ring.size();
    const double d = (ring[i] - ring[j]).squaredNorm();
    if (d > best_span) {
      best_span = d;
      idx_a = i;
      idx_b = j;
    }
  }
  if (idx_a > idx_b) std::swap(idx_a, idx_b);

  std::vector<Eigen::Vector2d> chain1(ring.begin() + idx_a, ring.begin() + idx_b + 1);
  std::vector<Eigen::Vector2d> chain2(ring.begin() + idx_b, ring.end());
  chain2.insert(chain2.end(), ring.begin(), ring.begin() + idx_a + 1);

  std::vector<bool> k1(chain1.size(), false);
  std::vector<bool> k2(chain2.size(), false);
  k1.front() = k1.back() = true;
  k2.front() = k2.back() = true;
  rdp_open(rdp_open, chain1, 0, chain1.size() - 1u, k1);
  rdp_open(rdp_open, chain2, 0, chain2.size() - 1u, k2);

  std::vector<Eigen::Vector2d> out;
  for (std::size_t i = 0; i + 1u < chain1.size(); ++i) {
    if (k1[i]) out.push_back(chain1[i]);
  }
  for (std::size_t i = 0; i + 1u < chain2.size(); ++i) {
    if (k2[i]) out.push_back(chain2[i]);
  }
  return out;
}

// Computes a guaranteed-simple CCW outward offset ring (`+buffer_m` Hard Flight Geofence around a
// drawn Target Arena polygon), using beveled analytic offsets first and falling back to 2D
// signed-distance contour extraction if a narrow non-convex notch would self-intersect.
std::vector<Eigen::Vector2d> build_ccw_outward_offset_ring(
    const std::vector<Eigen::Vector2d>& target_ccw,
    const Eigen::Vector2d& t_bmin,
    const Eigen::Vector2d& t_bmax,
    double buffer_m) {
  const std::size_t n = target_ccw.size();
  if (n < 3u || buffer_m <= 1e-6) {
    return target_ccw;
  }

  // 1. Analytic beveled outward offset
  std::vector<Eigen::Vector2d> cand;
  cand.reserve(n * 2u);
  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d& prev = target_ccw[(i + n - 1u) % n];
    const Eigen::Vector2d& curr = target_ccw[i];
    const Eigen::Vector2d& next = target_ccw[(i + 1u) % n];

    Eigen::Vector2d e0 = curr - prev;
    Eigen::Vector2d e1 = next - curr;
    const double l0 = e0.norm();
    const double l1 = e1.norm();
    if (l0 < 1e-6 || l1 < 1e-6) continue;
    e0 /= l0;
    e1 /= l1;

    // For a CCW polygon, outward unit normal points RIGHT of each directed edge: (+ey, -ex)
    const Eigen::Vector2d n0(e0.y(), -e0.x());
    const Eigen::Vector2d n1(e1.y(), -e1.x());
    const double turn_cross = e0.x() * e1.y() - e0.y() * e1.x();

    if (turn_cross > 0.0 && e0.dot(e1) < 0.15) {
      // Convex corner > ~81 deg: 2-vertex chamfer prevents long miter spikes
      cand.push_back(curr + buffer_m * (n0 + 0.36 * e0));
      cand.push_back(curr + buffer_m * (n1 - 0.36 * e1));
    } else {
      Eigen::Vector2d bis = n0 + n1;
      const double bn = bis.norm();
      if (bn < 1e-6) {
        cand.push_back(curr + buffer_m * n0);
      } else {
        bis /= bn;
        const double denom = std::max(0.45, bis.dot(n0));
        cand.push_back(curr + (buffer_m / denom) * bis);
      }
    }
  }

  if (cand.size() >= 3u && polygon_signed_area_2d(cand) > polygon_signed_area_2d(target_ccw) &&
      is_simple_polygon_2d(cand)) {
    Eigen::Vector2d cbmin = cand.front();
    Eigen::Vector2d cbmax = cand.front();
    for (const auto& v : cand) {
      cbmin = cbmin.cwiseMin(v);
      cbmax = cbmax.cwiseMax(v);
    }
    bool encloses_all = true;
    for (const auto& tv : target_ccw) {
      if (polygon_signed_distance_m(cand, cbmin, cbmax, tv.x(), tv.y()) < 0.65 * buffer_m) {
        encloses_all = false;
        break;
      }
    }
    if (encloses_all) {
      return cand;
    }
  }

  // 2. Narrow non-convex notch fallback: 2D signed-distance boundary loop extraction
  const double pad = buffer_m + 3.0;
  const double step = std::clamp(buffer_m / 6.0, 0.45, 1.20);
  const double x0 = t_bmin.x() - pad;
  const double y0 = t_bmin.y() - pad;
  const int nx = std::max(8, static_cast<int>(std::ceil((t_bmax.x() - t_bmin.x() + 2.0 * pad) / step)) + 1);
  const int ny = std::max(8, static_cast<int>(std::ceil((t_bmax.y() - t_bmin.y() + 2.0 * pad) / step)) + 1);

  std::vector<std::uint8_t> inside(static_cast<std::size_t>(nx * ny), 0u);
  for (int iy = 0; iy < ny; ++iy) {
    const double y = y0 + (iy + 0.5) * step;
    for (int ix = 0; ix < nx; ++ix) {
      const double x = x0 + (ix + 0.5) * step;
      const double sd = polygon_signed_distance_m(target_ccw, t_bmin, t_bmax, x, y);
      if (sd >= -buffer_m) {
        inside[static_cast<std::size_t>(iy * nx + ix)] = 1u;
      }
    }
  }

  // Collect directed CCW boundary grid edges around occupied cells
  std::map<std::pair<int, int>, std::pair<int, int>> next_edge;
  auto cell_on = [&](int ix, int iy) -> bool {
    if (ix < 0 || ix >= nx || iy < 0 || iy >= ny) return false;
    return inside[static_cast<std::size_t>(iy * nx + ix)] != 0u;
  };
  for (int iy = 0; iy < ny; ++iy) {
    for (int ix = 0; ix < nx; ++ix) {
      if (!cell_on(ix, iy)) continue;
      if (!cell_on(ix, iy - 1)) next_edge[{ix, iy}] = {ix + 1, iy};
      if (!cell_on(ix + 1, iy)) next_edge[{ix + 1, iy}] = {ix + 1, iy + 1};
      if (!cell_on(ix, iy + 1)) next_edge[{ix + 1, iy + 1}] = {ix, iy + 1};
      if (!cell_on(ix - 1, iy)) next_edge[{ix, iy + 1}] = {ix, iy};
    }
  }

  std::vector<Eigen::Vector2d> best_loop;
  double best_area = 0.0;
  while (!next_edge.empty()) {
    auto start = next_edge.begin()->first;
    auto cur = start;
    std::vector<Eigen::Vector2d> loop;
    for (std::size_t guard = 0; guard < 20000u; ++guard) {
      loop.emplace_back(x0 + cur.first * step, y0 + cur.second * step);
      auto it = next_edge.find(cur);
      if (it == next_edge.end()) break;
      auto nxt = it->second;
      next_edge.erase(it);
      cur = nxt;
      if (cur == start) break;
    }
    const double a = polygon_signed_area_2d(loop);
    if (a > best_area) {
      best_area = a;
      best_loop = std::move(loop);
    }
  }

  for (double eps : {0.35, 0.20, 0.10}) {
    auto simp = simplify_closed_ring_rdp(best_loop, eps);
    if (simp.size() >= 3u && is_simple_polygon_2d(simp) && polygon_signed_area_2d(simp) > 25.0) {
      return simp;
    }
  }
  return target_ccw;
}

// Shortest safe interior 2D path between two points inside `geofence` maintaining `clearance_m`
std::vector<Eigen::Vector2d> route_inside_geofence_2d(
    const ArenaGeofence& geofence,
    const Eigen::Vector2d& start_xy,
    const Eigen::Vector2d& goal_xy,
    double clearance_m) {
  if ((goal_xy - start_xy).norm() < 1e-3 ||
      geofence.segment_stays_inside(start_xy, goal_xy, clearance_m)) {
    return {start_xy, goal_xy};
  }

  std::vector<Eigen::Vector2d> nodes;
  nodes.push_back(start_xy);
  nodes.push_back(goal_xy);
  for (const auto& iv : geofence.inset_vertices_ccw_enu()) {
    if (geofence.signed_distance_to_boundary_m(iv.x(), iv.y()) >= clearance_m - 0.05) {
      nodes.push_back(iv);
    }
  }
  const Eigen::Vector2d bmin = geofence.aabb_min_xy();
  const Eigen::Vector2d bmax = geofence.aabb_max_xy();
  const double step_x = std::max(3.0, (bmax.x() - bmin.x()) / 12.0);
  const double step_y = std::max(3.0, (bmax.y() - bmin.y()) / 12.0);
  for (double x = bmin.x() + clearance_m; x <= bmax.x() - clearance_m; x += step_x) {
    for (double y = bmin.y() + clearance_m; y <= bmax.y() - clearance_m; y += step_y) {
      if (geofence.signed_distance_to_boundary_m(x, y) >= clearance_m) {
        nodes.emplace_back(x, y);
      }
    }
  }

  const std::size_t n = nodes.size();
  std::vector<double> dist(n, std::numeric_limits<double>::infinity());
  std::vector<int> parent(n, -1);
  using QItem = std::pair<double, std::size_t>;
  std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem>> pq;
  dist[0] = 0.0;
  pq.push({0.0, 0u});

  while (!pq.empty()) {
    const auto [d_u, u] = pq.top();
    pq.pop();
    if (d_u > dist[u] + 1e-9) continue;
    if (u == 1u) break;
    for (std::size_t v = 1u; v < n; ++v) {
      if (v == u) continue;
      const double w = (nodes[v] - nodes[u]).norm();
      if (d_u + w >= dist[v]) continue;
      if (geofence.segment_stays_inside(nodes[u], nodes[v], clearance_m)) {
        dist[v] = d_u + w;
        parent[v] = static_cast<int>(u);
        pq.push({dist[v], v});
      }
    }
  }

  if (parent[1] < 0) {
    if (clearance_m > 0.30) {
      return route_inside_geofence_2d(geofence, start_xy, goal_xy, 0.25);
    }
    return {start_xy, goal_xy};
  }

  std::vector<Eigen::Vector2d> path;
  for (int cur = 1; cur >= 0; cur = parent[static_cast<std::size_t>(cur)]) {
    path.push_back(nodes[static_cast<std::size_t>(cur)]);
  }
  std::reverse(path.begin(), path.end());
  return path;
}

bool segment_3d_is_carve_free(
    const ArenaGeofence& geofence,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    double min_geofence_clear_m,
    double max_z_m,
    double obstacle_radius_m,
    const CarvingEnvironmentCallbacks* carve_env) {
  const double len = (b - a).norm();
  const int steps = std::max(2, static_cast<int>(std::ceil(len / 0.55)));
  for (int s = 0; s <= steps; ++s) {
    const double u = static_cast<double>(s) / static_cast<double>(steps);
    const Eigen::Vector3d pt = (1.0 - u) * a + u * b;
    if (pt.z() > max_z_m + 0.05) return false;
    if (geofence.signed_distance_to_boundary_m(pt.x(), pt.y()) < min_geofence_clear_m) {
      return false;
    }
    if (carve_env != nullptr) {
      if (carve_env->ground_height_enu) {
        const double zg = carve_env->ground_height_enu(pt.x(), pt.y());
        if (pt.z() < zg + 1.05) return false;
      }
      if (carve_env->is_sphere_free && !carve_env->is_sphere_free(pt, obstacle_radius_m)) {
        return false;
      }
    }
  }
  return true;
}

// 3D A* free-space detour planner strictly inside `geofence` (`Hard Flight Geofence`) and
// `<= max_z_m`, preferring inward/upward obstacle-free corridors discovered by Phase 1.
bool route_3d_free_inside_geofence(
    const ArenaGeofence& geofence,
    const Eigen::Vector3d& start_enu,
    const Eigen::Vector3d& goal_enu,
    double min_geofence_clear_m,
    double max_z_m,
    double obstacle_radius_m,
    const CarvingEnvironmentCallbacks& carve_env,
    std::vector<Eigen::Vector3d>* out_path) {
  if (segment_3d_is_carve_free(
          geofence, start_enu, goal_enu, min_geofence_clear_m, max_z_m, obstacle_radius_m, &carve_env)) {
    *out_path = {start_enu, goal_enu};
    return true;
  }

  const bool is_tall_site = (carve_env.max_obstacle_agl_m > 12.0);
  const double kStepXy = (is_tall_site && obstacle_radius_m < 1.35) ? 1.35 : 2.0;
  constexpr double kStepZ = 1.5;
  const Eigen::Vector2d bmin = geofence.aabb_min_xy();
  const Eigen::Vector2d bmax = geofence.aabb_max_xy();
  const Eigen::Vector2d center = 0.5 * (bmin + bmax);
  const double z_floor = geofence.min_alt_enu_m() + 1.15;

  const int nx = std::max(4, static_cast<int>(std::ceil((bmax.x() - bmin.x()) / kStepXy)) + 1);
  const int ny = std::max(4, static_cast<int>(std::ceil((bmax.y() - bmin.y()) / kStepXy)) + 1);
  const int nz = std::max(3, static_cast<int>(std::ceil((max_z_m - z_floor) / kStepZ)) + 1);

  auto to_key = [&](int ix, int iy, int iz) -> int {
    return (iz * ny + iy) * nx + ix;
  };
  auto to_pos = [&](int ix, int iy, int iz) -> Eigen::Vector3d {
    return Eigen::Vector3d(
        bmin.x() + ix * kStepXy,
        bmin.y() + iy * kStepXy,
        std::min(max_z_m, z_floor + iz * kStepZ));
  };
  auto snap_idx = [&](const Eigen::Vector3d& p) -> std::array<int, 3> {
    const int ix = std::clamp(static_cast<int>(std::llround((p.x() - bmin.x()) / kStepXy)), 0, nx - 1);
    const int iy = std::clamp(static_cast<int>(std::llround((p.y() - bmin.y()) / kStepXy)), 0, ny - 1);
    const int iz = std::clamp(static_cast<int>(std::llround((p.z() - z_floor) / kStepZ)), 0, nz - 1);
    return {ix, iy, iz};
  };
  auto node_free = [&](const Eigen::Vector3d& p) -> bool {
    if (p.z() > max_z_m + 0.05) return false;
    if (geofence.signed_distance_to_boundary_m(p.x(), p.y()) < min_geofence_clear_m) return false;
    if (carve_env.ground_height_enu && p.z() < carve_env.ground_height_enu(p.x(), p.y()) + 1.05) {
      return false;
    }
    if (carve_env.is_sphere_free && !carve_env.is_sphere_free(p, obstacle_radius_m)) return false;
    return true;
  };

  auto segment_escape_free = [&](const Eigen::Vector3d& a,
                                 const Eigen::Vector3d& b,
                                 double seg_r,
                                 bool allow_low_start) -> bool {
    const double len = (b - a).norm();
    const int steps = std::max(2, static_cast<int>(std::ceil(len / 0.55)));
    const double zg_a =
        carve_env.ground_height_enu ? carve_env.ground_height_enu(a.x(), a.y()) : 0.0;
    const double start_agl_floor =
        allow_low_start ? std::min(1.05, std::max(0.50, (a.z() - zg_a) - 0.06)) : 1.05;
    for (int s = 0; s <= steps; ++s) {
      const double u = static_cast<double>(s) / static_cast<double>(steps);
      const Eigen::Vector3d pt = (1.0 - u) * a + u * b;
      if (pt.z() > max_z_m + 0.05) return false;
      if (geofence.signed_distance_to_boundary_m(pt.x(), pt.y()) < min_geofence_clear_m) {
        return false;
      }
      if (carve_env.ground_height_enu) {
        const double zg = carve_env.ground_height_enu(pt.x(), pt.y());
        const double req_agl = (1.0 - u) * start_agl_floor + u * 1.05;
        if (pt.z() < zg + req_agl) return false;
      }
      if (carve_env.is_sphere_free && !carve_env.is_sphere_free(pt, seg_r)) {
        return false;
      }
    }
    return true;
  };

  auto find_nearest_free_grid = [&](const Eigen::Vector3d& p,
                                    bool is_start_escape,
                                    std::array<int, 3>* out_ijk) -> bool {
    const auto base = snap_idx(p);
    const int rad_xy = is_start_escape ? 4 : 2;
    const int max_dz_up = (is_tall_site && is_start_escape) ? 6 : 4;
    auto try_with_seg_r = [&](double seg_r) -> bool {
      double best_d = 1e9;
      bool found = false;
      for (int dz = -2; dz <= max_dz_up; ++dz) {
        for (int dx = -rad_xy; dx <= rad_xy; ++dx) {
          for (int dy = -rad_xy; dy <= rad_xy; ++dy) {
            const int ix = base[0] + dx;
            const int iy = base[1] + dy;
            const int iz = base[2] + dz;
            if (ix < 0 || ix >= nx || iy < 0 || iy >= ny || iz < 0 || iz >= nz) continue;
            const Eigen::Vector3d gp = to_pos(ix, iy, iz);
            if (!node_free(gp)) continue;
            if (!segment_escape_free(p, gp, seg_r, is_start_escape)) {
              continue;
            }
            const double d = (gp - p).norm();
            if (d < best_d) {
              best_d = d;
              *out_ijk = {ix, iy, iz};
              found = true;
            }
          }
        }
      }
      return found;
    };
    if (is_start_escape) {
      if (is_tall_site) {
        if (try_with_seg_r(std::min(0.94, 0.62 * obstacle_radius_m))) return true;
        return try_with_seg_r(std::min(0.62, 0.45 * obstacle_radius_m));
      }
      return try_with_seg_r(std::min(0.65, 0.45 * obstacle_radius_m));
    }
    return try_with_seg_r(0.90 * obstacle_radius_m);
  };

  std::array<int, 3> s_ijk{};
  std::array<int, 3> g_ijk{};
  if (!find_nearest_free_grid(start_enu, true, &s_ijk) ||
      !find_nearest_free_grid(goal_enu, false, &g_ijk)) {
    return false;
  }

  const int s_key = to_key(s_ijk[0], s_ijk[1], s_ijk[2]);
  const int g_key = to_key(g_ijk[0], g_ijk[1], g_ijk[2]);

  using PQItem = std::pair<double, int>;
  std::priority_queue<PQItem, std::vector<PQItem>, std::greater<PQItem>> pq;
  std::unordered_map<int, double> g_score;
  std::unordered_map<int, int> parent;
  g_score[s_key] = 0.0;
  pq.push({(to_pos(s_ijk[0], s_ijk[1], s_ijk[2]) - goal_enu).norm(), s_key});

  bool reached = false;
  int expansions = 0;
  while (!pq.empty() && expansions < 6500) {
    const auto [f_cur, u_key] = pq.top();
    pq.pop();
    (void)f_cur;
    if (u_key == g_key) {
      reached = true;
      break;
    }
    const double gu = g_score[u_key];
    const int ux = u_key % nx;
    const int uy = (u_key / nx) % ny;
    const int uz = u_key / (nx * ny);
    const Eigen::Vector3d up = to_pos(ux, uy, uz);
    ++expansions;

    for (int dz = -1; dz <= 1; ++dz) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0 && dz == 0) continue;
          if (std::abs(dx) + std::abs(dy) + std::abs(dz) > 2) continue;
          const int vx = ux + dx;
          const int vy = uy + dy;
          const int vz = uz + dz;
          if (vx < 0 || vx >= nx || vy < 0 || vy >= ny || vz < 0 || vz >= nz) continue;
          const Eigen::Vector3d vp = to_pos(vx, vy, vz);
          if (!node_free(vp)) continue;
          if (!segment_3d_is_carve_free(
                  geofence, up, vp, min_geofence_clear_m, max_z_m, 0.92 * obstacle_radius_m, &carve_env)) {
            continue;
          }
          // Prefer inward / slightly upward detours over skimming outer boundary walls or diving
          // downward below min(start.z, goal.z) onto lower specular building roofs!
          const double b_clear = geofence.signed_distance_to_boundary_m(vp.x(), vp.y());
          const double edge_pen = (b_clear < min_geofence_clear_m + 1.5) ? 0.35 : 0.0;
          const double center_bias =
              0.015 * (vp.head<2>() - center).norm() / std::max(10.0, (bmax - bmin).norm());
          const double ref_z_floor = std::min(start_enu.z(), goal_enu.z()) - 0.65;
          const double dive_pen =
              (is_tall_site && vp.z() < ref_z_floor) ? (1.35 * (ref_z_floor - vp.z())) : 0.0;
          const double step_cost = (vp - up).norm() + edge_pen + center_bias + dive_pen;
          const int v_key = to_key(vx, vy, vz);
          const double cand_g = gu + step_cost;
          auto it = g_score.find(v_key);
          if (it == g_score.end() || cand_g + 1e-6 < it->second) {
            g_score[v_key] = cand_g;
            parent[v_key] = u_key;
            pq.push({cand_g + (vp - goal_enu).norm(), v_key});
          }
        }
      }
    }
  }

  if (!reached) return false;

  std::vector<Eigen::Vector3d> rev;
  rev.push_back(goal_enu);
  for (int cur = g_key; cur != s_key;) {
    const int cx = cur % nx;
    const int cy = (cur / nx) % ny;
    const int cz = cur / (nx * ny);
    rev.push_back(to_pos(cx, cy, cz));
    cur = parent[cur];
  }
  rev.push_back(start_enu);
  std::reverse(rev.begin(), rev.end());

  // Greedy line-of-sight string-pulling shortcutting
  std::vector<Eigen::Vector3d> pulled;
  pulled.push_back(rev.front());
  std::size_t idx = 0;
  while (idx + 1u < rev.size()) {
    std::size_t furthest = idx + 1u;
    for (std::size_t j = rev.size() - 1u; j > idx + 1u; --j) {
      if (segment_3d_is_carve_free(
              geofence, rev[idx], rev[j], min_geofence_clear_m, max_z_m, obstacle_radius_m, &carve_env)) {
        furthest = j;
        break;
      }
    }
    pulled.push_back(rev[furthest]);
    idx = furthest;
  }
  *out_path = std::move(pulled);
  return true;
}

// Smooths sharp 3D polyline corners via quadratic Bezier corner fillets while rejecting any
// fillet that violates `min_clearance_m` from the geofence or enters a scouted obstacle sphere.
std::vector<Eigen::Vector3d> smooth_waypoints_geofence_safe(
    const ArenaGeofence& geofence,
    const std::vector<Eigen::Vector3d>& raw_wps,
    double blend_radius_m,
    double min_clearance_m,
    double max_z_m,
    double obstacle_radius_m,
    const CarvingEnvironmentCallbacks* carve_env) {
  if (raw_wps.size() <= 2u || blend_radius_m <= 0.1) {
    return raw_wps;
  }
  std::vector<Eigen::Vector3d> out;
  out.push_back(raw_wps.front());
  constexpr int kArcSteps = 6;

  for (std::size_t i = 1u; i + 1u < raw_wps.size(); ++i) {
    const Eigen::Vector3d& p_prev = raw_wps[i - 1u];
    const Eigen::Vector3d& p_curr = raw_wps[i];
    const Eigen::Vector3d& p_next = raw_wps[i + 1u];

    const Eigen::Vector3d d0 = p_curr - p_prev;
    const Eigen::Vector3d d1 = p_next - p_curr;
    const double l0 = d0.norm();
    const double l1 = d1.norm();
    if (l0 < 0.4 || l1 < 0.4) {
      out.push_back(p_curr);
      continue;
    }
    const double r = std::min({blend_radius_m, 0.42 * l0, 0.42 * l1});
    const Eigen::Vector3d a = p_curr - (r / l0) * d0;
    const Eigen::Vector3d b = p_curr + (r / l1) * d1;

    std::vector<Eigen::Vector3d> arc;
    bool arc_safe = true;
    for (int s = 0; s <= kArcSteps; ++s) {
      const double u = static_cast<double>(s) / static_cast<double>(kArcSteps);
      const double om = 1.0 - u;
      const Eigen::Vector3d pt = (om * om) * a + (2.0 * om * u) * p_curr + (u * u) * b;
      if (pt.z() > max_z_m + 0.05 ||
          geofence.signed_distance_to_boundary_m(pt.x(), pt.y()) < min_clearance_m) {
        arc_safe = false;
        break;
      }
      if (carve_env != nullptr) {
        if (carve_env->ground_height_enu &&
            pt.z() < carve_env->ground_height_enu(pt.x(), pt.y()) + 1.05) {
          arc_safe = false;
          break;
        }
        if (carve_env->is_sphere_free &&
            !carve_env->is_sphere_free(pt, 0.88 * obstacle_radius_m)) {
          arc_safe = false;
          break;
        }
      }
      arc.push_back(pt);
    }
    if (arc_safe) {
      for (const auto& pt : arc) {
        if ((pt - out.back()).norm() > 0.05) {
          out.push_back(pt);
        }
      }
    } else {
      out.push_back(p_curr);
    }
  }
  if ((raw_wps.back() - out.back()).norm() > 1e-3) {
    out.push_back(raw_wps.back());
  }
  return out;
}

// Converts steep vertical waypoint jumps (|dz| > 0.34 * d_xy + 0.25, i.e. > ~18.8 deg glide/climb)
// into compact horizontal spiral/arc glides strictly inside the geofence and free of scouted
// obstacles so forward translation keeps the 3D velocity vector centered in the +28 deg fisheye.
std::vector<Eigen::Vector3d> enforce_fov_safe_glide_slopes(
    const ArenaGeofence& geofence,
    const std::vector<Eigen::Vector3d>& wps,
    double min_clearance_m,
    double max_z_m,
    double obstacle_radius_m,
    const CarvingEnvironmentCallbacks* carve_env) {
  if (wps.size() < 2u) return wps;
  const Eigen::Vector2d arena_center =
      0.5 * (geofence.target_aabb_min_xy() + geofence.target_aabb_max_xy());

  auto point_ok = [&](const Eigen::Vector3d& pt, double r_scale = 1.0) -> bool {
    if (pt.z() > max_z_m + 0.05 ||
        geofence.signed_distance_to_boundary_m(pt.x(), pt.y()) < min_clearance_m) {
      return false;
    }
    if (carve_env != nullptr) {
      if (carve_env->ground_height_enu &&
          pt.z() < carve_env->ground_height_enu(pt.x(), pt.y()) + 1.05) {
        return false;
      }
      if (carve_env->is_sphere_free &&
          !carve_env->is_sphere_free(pt, r_scale * obstacle_radius_m)) {
        return false;
      }
    }
    return true;
  };

  std::vector<Eigen::Vector3d> out;
  out.reserve(wps.size() + 32u);
  out.push_back(wps.front());

  for (std::size_t i = 1u; i < wps.size(); ++i) {
    const Eigen::Vector3d a = out.back();
    const Eigen::Vector3d b = wps[i];
    const double dz = b.z() - a.z();
    const double d_xy = (b.head<2>() - a.head<2>()).norm();

    if (std::abs(dz) > 0.34 * d_xy + 0.25) {
      const double needed_arc_m = std::max(2.5, std::abs(dz) / 0.33);
      const Eigen::Vector2d mid_xy = 0.5 * (a.head<2>() + b.head<2>());
      Eigen::Vector2d to_ctr = arena_center - mid_xy;
      if (to_ctr.norm() > 1e-3) {
        to_ctr.normalize();
      } else {
        to_ctr = Eigen::Vector2d(1.0, 0.0);
      }

      const bool tall_site = (carve_env != nullptr && obstacle_radius_m > 1.50);
      bool spliced_glide = false;

      if (!tall_site) {
        // Standard sites: helical view-sweeping loop (provides 360-deg multi-azimuth coverage of
        // portico corners, eaves, and trunks during inter-tier altitude steps). If blocked on a
        // steep hillside, leave segment linear so the trajectory synthesizer regulates speed
        // without lateral zig-zags across terrain slopes.
        const double r_loop = std::clamp(needed_arc_m / (2.0 * kPi), 1.45, 2.65);
        Eigen::Vector2d center_xy = mid_xy + r_loop * to_ctr;
        if (geofence.signed_distance_to_boundary_m(center_xy.x(), center_xy.y()) <
            min_clearance_m + r_loop) {
          center_xy = mid_xy + std::min(4.5, 2.0 * r_loop) * to_ctr;
        }

        const double th0 = std::atan2(a.y() - center_xy.y(), a.x() - center_xy.x());
        const double total_th = needed_arc_m / r_loop;
        const int n_steps = std::max(10, static_cast<int>(std::ceil(total_th / (22.0 * kDegToRad))));
        for (double dir_sign : {1.0, -1.0}) {
          std::vector<Eigen::Vector3d> spiral_pts;
          bool spiral_ok = true;
          Eigen::Vector3d prev_sp = a;
          for (int k = 1; k < n_steps; ++k) {
            const double u = static_cast<double>(k) / static_cast<double>(n_steps);
            const double env = std::sin(kPi * u);
            const double th = th0 + dir_sign * u * total_th;
            const Eigen::Vector2d base_xy = (1.0 - u) * a.head<2>() + u * b.head<2>();
            const Eigen::Vector2d h_xy =
                center_xy + r_loop * Eigen::Vector2d(std::cos(th), std::sin(th));
            const Eigen::Vector2d xy = (1.0 - env) * base_xy + env * h_xy;
            const Eigen::Vector3d cand(xy.x(), xy.y(), a.z() + u * dz);
            if (!point_ok(cand, 0.85) ||
                (carve_env != nullptr &&
                 !segment_3d_is_carve_free(
                     geofence,
                     prev_sp,
                     cand,
                     min_clearance_m,
                     max_z_m,
                     0.80 * obstacle_radius_m,
                     carve_env))) {
              spiral_ok = false;
              break;
            }
            if ((cand - prev_sp).norm() > 0.25) {
              spiral_pts.push_back(cand);
              prev_sp = cand;
            }
          }
          if (spiral_ok && carve_env != nullptr &&
              !segment_3d_is_carve_free(
                  geofence,
                  prev_sp,
                  b,
                  min_clearance_m,
                  max_z_m,
                  0.80 * obstacle_radius_m,
                  carve_env)) {
            spiral_ok = false;
          }
          if (spiral_ok) {
            for (const auto& sp : spiral_pts) out.push_back(sp);
            spliced_glide = true;
            break;
          }
        }
      } else {
        // Tall-canopy carved sites (`obstacle_radius_m > 1.50 m`): prefer a compact in-corridor
        // arc-length-parameterized S-wave when descending off carved perimeter overflights so the
        // path never swings 3.5 m inward into adjacent building eaves.
        if (d_xy >= 2.0) {
          const Eigen::Vector2d u_seg = (b.head<2>() - a.head<2>()) / d_xy;
          Eigen::Vector2d n_in(-u_seg.y(), u_seg.x());
          if (n_in.dot(to_ctr) < 0.0) n_in = -n_in;

          struct WaveCand {
            double bias_m;
            double amp_m;
            double cycles;
          };
          static constexpr std::array<WaveCand, 8> kWaves{{
              {-0.08, 0.68, 1.5},
              {-0.05, 0.78, 1.5},
              {0.12, 0.78, 1.5},
              {0.25, 0.78, 1.5},
              {0.35, 0.75, 1.5},
              {0.35, 0.88, 1.5},
              {0.10, 0.95, 1.5},
              {0.40, 0.95, 2.0},
          }};
          const int n_sw = std::max(16, static_cast<int>(std::ceil(needed_arc_m / 0.50)));
          for (double r_scale : {1.00, 0.90}) {
            if (spliced_glide) break;
            for (const auto& wc : kWaves) {
              std::vector<Eigen::Vector2d> xys(static_cast<std::size_t>(n_sw + 1));
              std::vector<double> s_cum(static_cast<std::size_t>(n_sw + 1), 0.0);
              xys[0] = a.head<2>();
              for (int k = 1; k <= n_sw; ++k) {
                const double u = static_cast<double>(k) / static_cast<double>(n_sw);
                const double env = std::sin(kPi * u);
                const double lat =
                    wc.bias_m * env + wc.amp_m * std::sin(2.0 * kPi * wc.cycles * u) * env;
                xys[static_cast<std::size_t>(k)] =
                    (1.0 - u) * a.head<2>() + u * b.head<2>() + lat * n_in;
                s_cum[static_cast<std::size_t>(k)] =
                    s_cum[static_cast<std::size_t>(k - 1)] +
                    (xys[static_cast<std::size_t>(k)] - xys[static_cast<std::size_t>(k - 1)]).norm();
              }
              const double total_xy = s_cum.back();
              if (total_xy < needed_arc_m) continue;

              std::vector<Eigen::Vector3d> wave_pts;
              bool wave_ok = true;
              Eigen::Vector3d prev_w = a;
              for (int k = 1; k < n_sw; ++k) {
                const double frac = s_cum[static_cast<std::size_t>(k)] / total_xy;
                const Eigen::Vector2d& xy = xys[static_cast<std::size_t>(k)];
                const Eigen::Vector3d cand(xy.x(), xy.y(), a.z() + frac * dz);
                if (!point_ok(cand, r_scale) ||
                    !segment_3d_is_carve_free(
                        geofence,
                        prev_w,
                        cand,
                        min_clearance_m,
                        max_z_m,
                        0.96 * r_scale * obstacle_radius_m,
                        carve_env)) {
                  wave_ok = false;
                  break;
                }
                if ((cand - prev_w).norm() > 0.25) {
                  wave_pts.push_back(cand);
                  prev_w = cand;
                }
              }
              if (wave_ok &&
                  !segment_3d_is_carve_free(
                      geofence,
                      prev_w,
                      b,
                      min_clearance_m,
                      max_z_m,
                      0.96 * r_scale * obstacle_radius_m,
                      carve_env)) {
                wave_ok = false;
              }
              if (wave_ok) {
                for (const auto& wp : wave_pts) out.push_back(wp);
                spliced_glide = true;
                break;
              }
            }
          }
        }
        if (!spliced_glide) {
          const double r_loop = std::clamp(needed_arc_m / (2.0 * kPi), 1.45, 2.65);
          Eigen::Vector2d center_xy = mid_xy + r_loop * to_ctr;
          if (geofence.signed_distance_to_boundary_m(center_xy.x(), center_xy.y()) <
              min_clearance_m + r_loop) {
            center_xy = mid_xy + std::min(4.5, 2.0 * r_loop) * to_ctr;
          }
          const double th0 = std::atan2(a.y() - center_xy.y(), a.x() - center_xy.x());
          const double total_th = needed_arc_m / r_loop;
          const int n_steps = std::max(10, static_cast<int>(std::ceil(total_th / (22.0 * kDegToRad))));
          for (double dir_sign : {1.0, -1.0}) {
            std::vector<Eigen::Vector3d> spiral_pts;
            bool spiral_ok = true;
            Eigen::Vector3d prev_sp = a;
            for (int k = 1; k < n_steps; ++k) {
              const double u = static_cast<double>(k) / static_cast<double>(n_steps);
              const double env = std::sin(kPi * u);
              const double th = th0 + dir_sign * u * total_th;
              const Eigen::Vector2d base_xy = (1.0 - u) * a.head<2>() + u * b.head<2>();
              const Eigen::Vector2d h_xy =
                  center_xy + r_loop * Eigen::Vector2d(std::cos(th), std::sin(th));
              const Eigen::Vector2d xy = (1.0 - env) * base_xy + env * h_xy;
              const Eigen::Vector3d cand(xy.x(), xy.y(), a.z() + u * dz);
              if (!point_ok(cand, 1.15) ||
                  !segment_3d_is_carve_free(
                      geofence,
                      prev_sp,
                      cand,
                      min_clearance_m,
                      max_z_m,
                      1.10 * obstacle_radius_m,
                      carve_env)) {
                spiral_ok = false;
                break;
              }
              if ((cand - prev_sp).norm() > 0.25) {
                spiral_pts.push_back(cand);
                prev_sp = cand;
              }
            }
            if (spiral_ok &&
                !segment_3d_is_carve_free(
                    geofence,
                    prev_sp,
                    b,
                    min_clearance_m,
                    max_z_m,
                    1.10 * obstacle_radius_m,
                    carve_env)) {
              spiral_ok = false;
            }
            if (spiral_ok) {
              for (const auto& sp : spiral_pts) out.push_back(sp);
              spliced_glide = true;
              break;
            }
          }
        }
      }
    }
    if ((b - out.back()).norm() > 1e-3) {
      out.push_back(b);
    }
  }
  return out;
}

Eigen::Matrix3d make_R_enu_flu(double yaw_rad, double pitch_down_rad, double roll_rad) noexcept {
  return (Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(+pitch_down_rad, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll_rad, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

struct WaypointPhaseTag {
  Eigen::Vector3d pos = Eigen::Vector3d::Zero();
  std::string phase = "mapping_pass";
};

// Synthesizes rate-limited, curvature-speed-regulated, exact Velocity-in-FOV trajectory samples
// along a tagged 3D waypoint chain and appends them onto `io_mission`.
void append_synthesized_waypoint_segment(
    const ArenaGeofence& geofence,
    const std::vector<WaypointPhaseTag>& tagged_wps,
    double target_segment_budget_s,
    double start_t_s,
    bool include_pad_ritual_prefix,
    const MappingPlannerConfig& cfg,
    PlannedMappingMission* io_mission,
    const CarvingEnvironmentCallbacks* carve_env = nullptr) {
  if (tagged_wps.size() < 2u) return;

  const Eigen::Vector2d bmin = geofence.target_aabb_min_xy();
  const Eigen::Vector2d bmax = geofence.target_aabb_max_xy();
  const Eigen::Vector2d arena_center = 0.5 * (bmin + bmax);
  const Eigen::Matrix3d R_flu_cam = compute_R_flu_cam_rdf(cfg.camera_uptilt_deg);
  const double dt = std::max(0.01, cfg.sample_dt_s);

  std::vector<double> cum_s(tagged_wps.size(), 0.0);
  for (std::size_t i = 1u; i < tagged_wps.size(); ++i) {
    cum_s[i] = cum_s[i - 1u] + (tagged_wps[i].pos - tagged_wps[i - 1u].pos).norm();
  }
  const double total_path_m = cum_s.back();
  if (total_path_m < 0.05) return;

  auto interp_pos_and_phase = [&](double s_query, std::string* out_phase) -> Eigen::Vector3d {
    const double sq = std::clamp(s_query, 0.0, total_path_m);
    const auto it = std::lower_bound(cum_s.begin(), cum_s.end(), sq);
    if (it == cum_s.begin()) {
      if (out_phase) *out_phase = tagged_wps.front().phase;
      return tagged_wps.front().pos;
    }
    if (it == cum_s.end()) {
      if (out_phase) *out_phase = tagged_wps.back().phase;
      return tagged_wps.back().pos;
    }
    const std::size_t idx = static_cast<std::size_t>(std::distance(cum_s.begin(), it));
    const double s0 = cum_s[idx - 1u];
    const double s1 = cum_s[idx];
    const double u = (s1 > s0 + 1e-9) ? ((sq - s0) / (s1 - s0)) : 0.0;
    if (out_phase) *out_phase = tagged_wps[idx].phase;
    return (1.0 - u) * tagged_wps[idx - 1u].pos + u * tagged_wps[idx].pos;
  };

  // Pre-evaluate path curvature profile kappa(s) on a 0.40 m table so tight corners smoothly
  // slow down within the 48 deg/s tame yaw rate limit (preventing yaw lag out of camera FOV!).
  const int n_s_bins = std::max(8, static_cast<int>(std::ceil(total_path_m / 0.40)) + 1);
  std::vector<double> s_grid(static_cast<std::size_t>(n_s_bins), 0.0);
  std::vector<double> speed_factor(static_cast<std::size_t>(n_s_bins), 1.0);
  const bool regulate_turn_speed =
      cfg.enforce_velocity_in_fov && !cfg.counterfactual_naive_nadir_lawnmower &&
      !cfg.counterfactual_legacy_blind_crab;

  for (int i = 0; i < n_s_bins; ++i) {
    const double sq = total_path_m * static_cast<double>(i) / static_cast<double>(n_s_bins - 1);
    s_grid[static_cast<std::size_t>(i)] = sq;
    if (!regulate_turn_speed) continue;

    double max_ang_per_m = 0.0;
    for (double win : {0.65, 1.35}) {
      const Eigen::Vector3d pm = interp_pos_and_phase(sq - win, nullptr);
      const Eigen::Vector3d p0 = interp_pos_and_phase(sq, nullptr);
      const Eigen::Vector3d pp = interp_pos_and_phase(sq + win, nullptr);
      const Eigen::Vector3d d0 = p0 - pm;
      const Eigen::Vector3d d1 = pp - p0;
      if (d0.norm() > 0.08 && d1.norm() > 0.08) {
        const double c = std::clamp(d0.normalized().dot(d1.normalized()), -1.0, 1.0);
        const double ang = std::acos(c);
        max_ang_per_m = std::max(max_ang_per_m, ang / win);
      }
    }
    // Limit turn angular rate kappa * v <= 0.62 rad/s (~35.5 deg/s < 46 deg/s attitude rate cap)
    if (max_ang_per_m > 0.06) {
      const double f = std::clamp(0.62 / (max_ang_per_m * cfg.nominal_cruise_speed_mps), 0.18, 1.0);
      speed_factor[static_cast<std::size_t>(i)] = f;
    }

    // Cautious Canopy-Shadow & Low-Terrain-Slope Speed Regulation:
    // Whenever flying low underneath an overhanging canopy/roof shadow (where overhead Phase 1 rays
    // were occluded from verifying thin shaded sub-canopy poles/branches) or skimming low onto a
    // rising hillside, regulate speed to ~2.75-3.8 m/s!
    if (carve_env != nullptr && carve_env->is_sphere_free) {
      const Eigen::Vector3d p_cur = interp_pos_and_phase(sq, nullptr);
      const Eigen::Vector3d p_fwd = interp_pos_and_phase(std::min(total_path_m, sq + 2.8), nullptr);
      const double zg_cur =
          carve_env->ground_height_enu ? carve_env->ground_height_enu(p_cur.x(), p_cur.y()) : 0.0;
      const double zg_fwd =
          carve_env->ground_height_enu ? carve_env->ground_height_enu(p_fwd.x(), p_fwd.y()) : zg_cur;
      const bool low_pass = (p_cur.z() < zg_cur + 4.2);
      const bool under_canopy_shadow =
          low_pass &&
          (!carve_env->is_sphere_free(p_cur + Eigen::Vector3d(0.0, 0.0, 3.8), 1.75) ||
           !carve_env->is_sphere_free(p_cur + Eigen::Vector3d(0.0, 0.0, 5.8), 1.75) ||
           !carve_env->is_sphere_free(p_fwd + Eigen::Vector3d(0.0, 0.0, 3.8), 1.75) ||
           !carve_env->is_sphere_free(p_fwd + Eigen::Vector3d(0.0, 0.0, 5.8), 1.75));
      const bool low_upslope =
          (p_cur.z() < zg_cur + 2.1) && (std::abs(zg_fwd - zg_cur) > 0.32);
      if (under_canopy_shadow || low_upslope) {
        const double v_cap = under_canopy_shadow ? 2.75 : 3.80;
        const double f_prox = std::clamp(v_cap / std::max(3.0, cfg.max_tame_speed_mps), 0.28, 0.55);
        speed_factor[static_cast<std::size_t>(i)] =
            std::min(speed_factor[static_cast<std::size_t>(i)], f_prox);
      }
    }
  }

  // Smooth speed_factor forward & backward with max 3.8 m/s^2 longitudinal accel envelope
  if (regulate_turn_speed) {
    speed_factor.front() = 0.22;
    speed_factor.back() = 0.22;
    for (int pass = 0; pass < 2; ++pass) {
      for (int i = 1; i < n_s_bins; ++i) {
        const double ds = s_grid[static_cast<std::size_t>(i)] - s_grid[static_cast<std::size_t>(i - 1)];
        const double f_prev = speed_factor[static_cast<std::size_t>(i - 1)];
        const double f_cap = std::sqrt(f_prev * f_prev + 2.0 * (3.6 * ds) /
                                                             std::max(4.0, cfg.nominal_cruise_speed_mps *
                                                                               cfg.nominal_cruise_speed_mps));
        speed_factor[static_cast<std::size_t>(i)] =
            std::min(speed_factor[static_cast<std::size_t>(i)], f_cap);
      }
      for (int i = n_s_bins - 2; i >= 0; --i) {
        const double ds = s_grid[static_cast<std::size_t>(i + 1)] - s_grid[static_cast<std::size_t>(i)];
        const double f_next = speed_factor[static_cast<std::size_t>(i + 1)];
        const double f_cap = std::sqrt(f_next * f_next + 2.0 * (3.6 * ds) /
                                                             std::max(4.0, cfg.nominal_cruise_speed_mps *
                                                                               cfg.nominal_cruise_speed_mps));
        speed_factor[static_cast<std::size_t>(i)] =
            std::min(speed_factor[static_cast<std::size_t>(i)], f_cap);
      }
    }
  }

  double norm_time_integral = 0.0;
  for (int i = 1; i < n_s_bins; ++i) {
    const double ds = s_grid[static_cast<std::size_t>(i)] - s_grid[static_cast<std::size_t>(i - 1)];
    const double favg =
        0.5 * (speed_factor[static_cast<std::size_t>(i - 1)] + speed_factor[static_cast<std::size_t>(i)]);
    norm_time_integral += ds / std::max(0.12, favg);
  }

  const double pad_hold_s = include_pad_ritual_prefix ? 3.8 : 0.0;
  const double avail_s = std::max(8.0, target_segment_budget_s - pad_hold_s);
  double cruise_v = std::max(cfg.nominal_cruise_speed_mps, norm_time_integral / avail_s);
  cruise_v = std::clamp(cruise_v, cfg.min_cruise_speed_mps, cfg.max_tame_speed_mps);
  io_mission->chosen_cruise_speed_mps = std::max(io_mission->chosen_cruise_speed_mps, cruise_v);

  auto eval_speed_mps = [&](double sq) -> double {
    if (!regulate_turn_speed) return cruise_v;
    const double f_idx =
        std::clamp(sq / total_path_m, 0.0, 1.0) * static_cast<double>(n_s_bins - 1);
    const int i0 = std::clamp(static_cast<int>(std::floor(f_idx)), 0, n_s_bins - 1);
    const int i1 = std::min(n_s_bins - 1, i0 + 1);
    const double u = f_idx - i0;
    const double sf =
        (1.0 - u) * speed_factor[static_cast<std::size_t>(i0)] + u * speed_factor[static_cast<std::size_t>(i1)];
    return std::max(0.65, cruise_v * sf);
  };

  // Initialize attitude continuity from previous sample if appending, else initial 3D path tangent
  double prev_yaw = 0.0;
  double prev_pitch = 0.0;
  double prev_roll = 0.0;
  Eigen::Vector3d last_kf_pos = Eigen::Vector3d::Constant(1e9);
  Eigen::Matrix3d last_kf_R_cam = Eigen::Matrix3d::Identity();

  const Eigen::Vector3d d_init0 = (tagged_wps[1].pos - tagged_wps[0].pos);
  const Eigen::Vector3d t_init0 =
      (d_init0.norm() > 1e-5) ? d_init0.normalized() : Eigen::Vector3d(1.0, 0.0, 0.0);
  const double init_yaw0 =
      (t_init0.head<2>().norm() > 1e-3) ? std::atan2(t_init0.y(), t_init0.x()) : 0.0;
  const double init_gamma0 = std::asin(std::clamp(t_init0.z(), -0.96, 0.96));
  const double init_pitch0 =
      std::clamp(cfg.camera_uptilt_deg * kDegToRad - init_gamma0, -34.0 * kDegToRad, 34.0 * kDegToRad);

  if (!io_mission->samples.empty()) {
    const Eigen::Matrix3d& R_last = io_mission->samples.back().R_enu_flu;
    const Eigen::Vector3d fwd = R_last.col(0);
    prev_yaw = std::atan2(fwd.y(), fwd.x());
    prev_pitch = std::asin(std::clamp(-fwd.z(), -0.85, 0.85));
    prev_roll = std::atan2(R_last(2, 1), R_last(2, 2));
    if (!io_mission->keyframe_sample_indices.empty()) {
      const auto& kf_s = io_mission->samples[io_mission->keyframe_sample_indices.back()];
      last_kf_pos = kf_s.T_world_cam.translation();
      last_kf_R_cam = kf_s.T_world_cam.so3().matrix();
    }
  } else {
    prev_yaw = init_yaw0;
    prev_pitch = include_pad_ritual_prefix ? 0.0 : init_pitch0;
    prev_roll = 0.0;
  }

  double t_cur = start_t_s;

  // Optional 3.8-second Pad Origin Ritual prefix on initial liftoff (creeping hover liftoff < 0.50 m/s)
  if (include_pad_ritual_prefix) {
    const int n_pad = static_cast<int>(std::llround(pad_hold_s / dt));
    const double t_lift0 = 0.35;
    const double t_lift1 = pad_hold_s;
    const double t_ramp = 0.25;
    const double v_lift_max = 1.46 / ((t_lift1 - t_lift0) - t_ramp);  // ~0.456 m/s < 0.50 m/s!
    double z_acc = 0.14;

    for (int k = 0; k < n_pad; ++k) {
      const double tau = k * dt;
      MappingTrajectorySample samp{};
      samp.t_s = start_t_s + tau;
      samp.phase = (tau < 1.2) ? "pad_ritual" : "clock_sync_hover";
      double vz = 0.0;
      if (tau >= t_lift0 && tau <= t_lift1) {
        const double up = std::clamp((tau - t_lift0) / t_ramp, 0.0, 1.0);
        const double dn = std::clamp((t_lift1 - tau) / t_ramp, 0.0, 1.0);
        vz = v_lift_max * std::min(up, dn);
      }
      samp.p_enu_body_m = Eigen::Vector3d(0.0, 0.0, std::min(1.60, z_acc));
      samp.v_enu_body_mps = Eigen::Vector3d(0.0, 0.0, vz);
      z_acc += vz * dt;

      const double u_y = std::clamp((tau - 1.1) / (pad_hold_s - 1.1), 0.0, 1.0);
      const double s_y = u_y * u_y * (3.0 - 2.0 * u_y);
      const double gentle_yaw = (tau > 1.1) ? (init_yaw0 * s_y) : 0.0;
      const double gentle_roll =
          (tau > 1.2) ? (0.05 * std::sin(kPi * u_y) * std::sin(2.0 * kPi * 0.8 * (tau - 1.2))) : 0.0;
      const double u_p = std::clamp((tau - 1.4) / (pad_hold_s - 1.4), 0.0, 1.0);
      const double s_p = u_p * u_p * (3.0 - 2.0 * u_p);
      const double gentle_pitch = (tau > 1.4) ? (init_pitch0 * s_p) : 0.0;
      prev_yaw = gentle_yaw;
      prev_pitch = gentle_pitch;
      prev_roll = gentle_roll;
      samp.R_enu_flu = make_R_enu_flu(prev_yaw, prev_pitch, prev_roll);
      const Eigen::Vector3d p_cam_enu = samp.p_enu_body_m + samp.R_enu_flu * cfg.p_body_cam_flu_m;
      const Eigen::Matrix3d R_enu_cam = samp.R_enu_flu * R_flu_cam;
      samp.T_world_cam = Sophus::SE3d(Eigen::Quaterniond(R_enu_cam).normalized(), p_cam_enu);

      const auto fov_chk = evaluate_velocity_in_fov(
          samp.T_world_cam,
          samp.R_enu_flu,
          samp.v_enu_body_mps,
          cfg.fov_check_intrinsics,
          cfg.min_speed_for_fov_check_mps,
          cfg.max_horizontal_crab_deg,
          cfg.max_velocity_off_axis_deg,
          cfg.min_velocity_pixel_border_px);
      samp.velocity_in_fov = fov_chk.in_fov;
      samp.velocity_off_axis_deg = fov_chk.off_axis_deg;
      samp.horizontal_crab_deg = fov_chk.horizontal_crab_deg;

      io_mission->samples.push_back(samp);
    }
    t_cur = start_t_s + pad_hold_s;
  } else if (!io_mission->samples.empty() && regulate_turn_speed) {
    // Hover-align attitude cleanly across phase stitch boundary before translating (`v = 0`)
    while (std::abs(wrap_angle_pi(init_yaw0 - prev_yaw)) > 6.0 * kDegToRad ||
           std::abs(init_pitch0 - prev_pitch) > 5.0 * kDegToRad ||
           std::abs(prev_roll) > 6.0 * kDegToRad) {
      prev_yaw += std::clamp(wrap_angle_pi(init_yaw0 - prev_yaw), -42.0 * kDegToRad * dt, 42.0 * kDegToRad * dt);
      prev_pitch += std::clamp(init_pitch0 - prev_pitch, -28.0 * kDegToRad * dt, 28.0 * kDegToRad * dt);
      prev_roll += std::clamp(-prev_roll, -28.0 * kDegToRad * dt, 28.0 * kDegToRad * dt);
      MappingTrajectorySample hs{};
      hs.t_s = t_cur;
      hs.phase = tagged_wps.front().phase;
      hs.p_enu_body_m = tagged_wps.front().pos;
      hs.v_enu_body_mps = Eigen::Vector3d::Zero();
      hs.R_enu_flu = make_R_enu_flu(prev_yaw, prev_pitch, prev_roll);
      hs.T_world_cam = Sophus::SE3d(
          Eigen::Quaterniond(hs.R_enu_flu * R_flu_cam).normalized(),
          hs.p_enu_body_m + hs.R_enu_flu * cfg.p_body_cam_flu_m);
      io_mission->samples.push_back(hs);
      t_cur += dt;
    }
  }

  double s_cur = 0.0;
  int hover_align_steps = 0;
  const int max_hover_align_steps = std::max(10, static_cast<int>(std::ceil(4.5 / dt)));
  for (int guard = 0; guard < 30000; ++guard) {
    std::string phase_tag = "mapping_pass";
    const Eigen::Vector3d p0 = interp_pos_and_phase(s_cur, &phase_tag);
    const double eps_s = 0.35;
    const Eigen::Vector3d pp = interp_pos_and_phase(std::min(total_path_m, s_cur + eps_s), nullptr);
    const Eigen::Vector3d pm = interp_pos_and_phase(std::max(0.0, s_cur - eps_s), nullptr);
    Eigen::Vector3d tang_3d = pp - pm;
    if (tang_3d.norm() < 1e-5) {
      tang_3d = Eigen::Vector3d(std::cos(prev_yaw), std::sin(prev_yaw), 0.0);
    } else {
      tang_3d.normalize();
    }

    double v_cmd_mps = eval_speed_mps(s_cur);
    if (s_cur >= total_path_m - 1e-4) {
      v_cmd_mps = 0.0;
    }

    const Eigen::Vector2d tang_xy(tang_3d.x(), tang_3d.y());
    const double tang_yaw =
        (tang_xy.norm() > 1e-3) ? std::atan2(tang_xy.y(), tang_xy.x()) : prev_yaw;
    const double climb_gamma_rad = std::asin(std::clamp(tang_3d.z(), -0.96, 0.96));

    // Velocity-aligned reference attitude (places 3D velocity vector dead-center in +28 deg lens!)
    const double align_yaw = tang_yaw;
    const double align_pitch =
        std::clamp(cfg.camera_uptilt_deg * kDegToRad - climb_gamma_rad, -34.0 * kDegToRad, 34.0 * kDegToRad);
    const double align_roll = 0.0;

    // Desired oblique viewing attitude for arena coverage
    double des_yaw = tang_yaw;
    double des_pitch = 0.13;
    double des_roll = 0.0;

    if (cfg.counterfactual_naive_nadir_lawnmower) {
      des_yaw = tang_yaw;
      des_pitch = 0.05;
      des_roll = 0.0;
    } else if (phase_tag == "periscope_climb") {
      // Helical periscope climb around (0,0): gentle inward/horizon tilt while keeping helical
      // climb velocity comfortably inside the +28 deg uptilted fisheye cone!
      des_yaw = tang_yaw + 18.0 * kDegToRad;
      des_pitch = std::clamp(cfg.camera_uptilt_deg * kDegToRad - climb_gamma_rad - 6.0 * kDegToRad,
                             -15.0 * kDegToRad,
                             18.0 * kDegToRad);
      des_roll = -10.0 * kDegToRad;
    } else {
      const auto& gf_verts = geofence.target_arena_vertices_ccw_enu();
      Eigen::Vector2d nearest_inward_n = Eigen::Vector2d::Zero();
      double best_edge_d = 1e9;
      for (std::size_t ei = 0; ei < gf_verts.size(); ++ei) {
        const Eigen::Vector2d& ea = gf_verts[ei];
        const Eigen::Vector2d& eb = gf_verts[(ei + 1u) % gf_verts.size()];
        const Eigen::Vector2d ab = eb - ea;
        const double len = ab.norm();
        if (len < 1e-6) continue;
        const double t_proj =
            std::clamp((Eigen::Vector2d(p0.x(), p0.y()) - ea).dot(ab) / (len * len), 0.0, 1.0);
        const double d = (Eigen::Vector2d(p0.x(), p0.y()) - (ea + t_proj * ab)).norm();
        if (d < best_edge_d) {
          best_edge_d = d;
          nearest_inward_n = Eigen::Vector2d(-ab.y() / len, ab.x() / len);
        }
      }

      const Eigen::Vector2d to_center = arena_center - Eigen::Vector2d(p0.x(), p0.y());
      Eigen::Vector2d look_dir =
          (to_center.norm() > 1.0) ? to_center.normalized() : Eigen::Vector2d(1.0, 0.0);
      if (best_edge_d < 8.5 && nearest_inward_n.norm() > 0.5) {
        look_dir = (0.68 * nearest_inward_n + 0.32 * look_dir).normalized();
      }

      const double z_ulow = cfg.ultra_low_perimeter_alt_m;
      const double z_low = cfg.low_orbit_alt_m;
      const double z_mid = cfg.mid_grid_alt_m;

      bool in_unverified_canopy_shade = false;
      if (carve_env != nullptr && carve_env->is_sphere_free) {
        const double zg_here =
            carve_env->ground_height_enu ? carve_env->ground_height_enu(p0.x(), p0.y()) : 0.0;
        in_unverified_canopy_shade =
            (p0.z() < zg_here + 4.2) &&
            (!carve_env->is_sphere_free(p0 + Eigen::Vector3d(0.0, 0.0, 3.8), 1.75) ||
             !carve_env->is_sphere_free(p0 + Eigen::Vector3d(0.0, 0.0, 5.8), 1.75));
      }

      if (to_center.norm() > 2.0 || best_edge_d < 8.5) {
        const double inward_yaw = std::atan2(look_dir.y(), look_dir.x());
        const double diff = wrap_angle_pi(inward_yaw - tang_yaw);
        if (cfg.counterfactual_legacy_blind_crab) {
          // Legacy CF-M7 baseline: ~83 deg blind sideways crab
          const double w_in = (p0.z() < z_low + 0.6) ? 0.92 : 0.48;
          des_yaw = tang_yaw + w_in * diff;
        } else {
          // Hard Velocity-in-FOV cap: <= 41 deg crab in open sky; tighten to <= 15 deg forward
          // look-ahead when flying underneath an unverified overhanging canopy shadow!
          const double crab_cap_deg =
              in_unverified_canopy_shade ? 15.0 : std::min(41.0, cfg.max_horizontal_crab_deg - 3.0);
          const double max_crab = crab_cap_deg * kDegToRad;
          const double w_in = (p0.z() < z_low + 0.6) ? 0.85 : 0.46;
          des_yaw = tang_yaw + std::clamp(w_in * diff, -max_crab, +max_crab);
        }
        const double side_sign = (diff >= 0.0) ? -1.0 : +1.0;
        const double bank_deg =
            in_unverified_canopy_shade
                ? 8.5
                : ((p0.z() < z_ulow + 0.5) ? 12.0 : ((p0.z() < z_low + 0.6) ? 18.5 : 23.0));
        des_roll = side_sign * (bank_deg * kDegToRad);
      } else {
        des_roll = 22.0 * kDegToRad * std::sin(0.35 * s_cur);
      }

      if (phase_tag == "overhead_scout") {
        des_pitch = 30.0 * kDegToRad;
      } else if (p0.z() < 1.62) {
        des_pitch = 16.5 * kDegToRad;  // +11.5 deg axis sees under 3.2 m portico ceilings!
      } else if (p0.z() < z_ulow + 0.15) {
        des_pitch = 22.5 * kDegToRad;
      } else if (p0.z() < z_ulow + 0.65) {
        des_pitch = 23.5 * kDegToRad;
      } else if (p0.z() < z_low + 0.65) {
        des_pitch = 16.5 * kDegToRad;
      } else if (p0.z() < z_mid + 0.5) {
        des_pitch = 29.5 * kDegToRad;
      } else {
        des_pitch = 31.5 * kDegToRad;
      }
    }

    // If enforce_velocity_in_fov is active, find the largest blend lambda in [0, 1] toward the
    // oblique coverage attitude whose rate-limited step keeps v_enu strictly inside the FOV cone!
    auto step_attitude = [&](double tgt_y, double tgt_p, double tgt_r) -> std::array<double, 3> {
      const double max_dyaw = (38.0 * kDegToRad) * dt;
      const double max_datt = (25.0 * kDegToRad) * dt;
      double dy = std::clamp(wrap_angle_pi(tgt_y - prev_yaw), -max_dyaw, max_dyaw);
      double dp = std::clamp(tgt_p - prev_pitch, -max_datt, max_datt);
      double dr = std::clamp(tgt_r - prev_roll, -max_datt, max_datt);
      const double d_tot = std::sqrt(dy * dy + dp * dp + dr * dr);
      const double max_dtot = (46.0 * kDegToRad) * dt;
      if (d_tot > max_dtot) {
        const double sc = max_dtot / d_tot;
        dy *= sc;
        dp *= sc;
        dr *= sc;
      }
      return {prev_yaw + dy, prev_pitch + dp, prev_roll + dr};
    };

    std::array<double, 3> chosen_ypr = step_attitude(des_yaw, des_pitch, des_roll);
    Eigen::Vector3d v_enu = v_cmd_mps * tang_3d;

    if (regulate_turn_speed && v_cmd_mps >= cfg.min_speed_for_fov_check_mps) {
      auto check_ypr = [&](const std::array<double, 3>& ypr, const Eigen::Vector3d& v_test) -> bool {
        const Eigen::Matrix3d Rf = make_R_enu_flu(ypr[0], ypr[1], ypr[2]);
        const Sophus::SE3d Twc(
            Eigen::Quaterniond(Rf * R_flu_cam).normalized(), p0 + Rf * cfg.p_body_cam_flu_m);
        return evaluate_velocity_in_fov(
                   Twc,
                   Rf,
                   v_test,
                   cfg.fov_check_intrinsics,
                   cfg.min_speed_for_fov_check_mps,
                   cfg.max_horizontal_crab_deg,
                   cfg.max_velocity_off_axis_deg,
                   cfg.min_velocity_pixel_border_px)
            .in_fov;
      };

      if (!check_ypr(chosen_ypr, v_enu)) {
        // Binary-search blend lambda in [0, 1] between pure velocity-aligned attitude and oblique look
        double lo = 0.0;
        double hi = 1.0;
        std::array<double, 3> best_ypr = step_attitude(align_yaw, align_pitch, align_roll);
        bool any_ok = check_ypr(best_ypr, v_enu);
        if (any_ok) {
          for (int it = 0; it < 9; ++it) {
            const double mid = 0.5 * (lo + hi);
            const double by = align_yaw + mid * wrap_angle_pi(des_yaw - align_yaw);
            const double bp = (1.0 - mid) * align_pitch + mid * des_pitch;
            const double br = (1.0 - mid) * align_roll + mid * des_roll;
            const auto cand = step_attitude(by, bp, br);
            if (check_ypr(cand, v_enu)) {
              best_ypr = cand;
              lo = mid;
            } else {
              hi = mid;
            }
          }
            chosen_ypr = best_ypr;
          hover_align_steps = 0;
        } else if (hover_align_steps < max_hover_align_steps) {
          // Look-Before-You-Move hover-yaw: pause forward translation (`v = 0`) while slewing
          // smoothly within the 56 deg/s rate limit until the new tangent enters camera FOV!
          chosen_ypr = best_ypr;
          v_cmd_mps = 0.0;
          v_enu = Eigen::Vector3d::Zero();
          ++hover_align_steps;
        } else {
          // Already slewed to mechanical attitude limit on a residual steep vertical micro-step:
          // creep across it at hover speed (< min_speed_for_fov_check_mps) so s_cur never stalls!
          chosen_ypr = best_ypr;
          v_cmd_mps = std::min(0.44, 0.88 * cfg.min_speed_for_fov_check_mps);
          v_enu = v_cmd_mps * tang_3d;
        }
      } else {
        hover_align_steps = 0;
      }
    }

    prev_yaw = chosen_ypr[0];
    prev_pitch = chosen_ypr[1];
    prev_roll = chosen_ypr[2];

    MappingTrajectorySample samp{};
    samp.t_s = t_cur;
    samp.phase = phase_tag;
    samp.p_enu_body_m = p0;
    samp.v_enu_body_mps = v_enu;
    samp.R_enu_flu = make_R_enu_flu(prev_yaw, prev_pitch, prev_roll);
    const Eigen::Vector3d p_cam_enu = samp.p_enu_body_m + samp.R_enu_flu * cfg.p_body_cam_flu_m;
    const Eigen::Matrix3d R_enu_cam = samp.R_enu_flu * R_flu_cam;
    samp.T_world_cam = Sophus::SE3d(Eigen::Quaterniond(R_enu_cam).normalized(), p_cam_enu);

    const auto fov_chk = evaluate_velocity_in_fov(
        samp.T_world_cam,
        samp.R_enu_flu,
        samp.v_enu_body_mps,
        cfg.fov_check_intrinsics,
        cfg.min_speed_for_fov_check_mps,
        cfg.max_horizontal_crab_deg,
        cfg.max_velocity_off_axis_deg,
        cfg.min_velocity_pixel_border_px);
    samp.velocity_in_fov = fov_chk.in_fov;
    samp.velocity_off_axis_deg = fov_chk.off_axis_deg;
    samp.horizontal_crab_deg = fov_chk.horizontal_crab_deg;

    // Trigger keyframe on baseline translation or viewing-angle parallax change
    if (v_cmd_mps > 0.05) {
      const double dp = (p_cam_enu - last_kf_pos).norm();
      const double cos_ang =
          std::clamp(0.5 * ((last_kf_R_cam.transpose() * R_enu_cam).trace() - 1.0), -1.0, 1.0);
      const double dang_deg = std::acos(cos_ang) * kRadToDeg;
      if (dp >= cfg.keyframe_translation_step_m ||
          (dp >= 0.22 && dang_deg >= cfg.keyframe_rotation_step_deg)) {
        samp.trigger_keyframe = true;
        last_kf_pos = p_cam_enu;
        last_kf_R_cam = R_enu_cam;
        io_mission->keyframe_sample_indices.push_back(io_mission->samples.size());
      }
    }

    io_mission->samples.push_back(samp);
    if (s_cur >= total_path_m - 1e-4) break;
    s_cur = std::min(total_path_m, s_cur + v_cmd_mps * dt);
    t_cur += dt;
  }
}

void finalize_mission_metrics(
    const ArenaGeofence& geofence,
    const MappingPlannerConfig& cfg,
    PlannedMappingMission* out) {
  if (out->samples.empty()) {
    out->valid = false;
    return;
  }

  out->total_duration_s = out->samples.back().t_s - out->samples.front().t_s;
  double dist_acc = 0.0;
  double min_clear = std::numeric_limits<double>::infinity();
  std::size_t moving_fov_checked = 0;
  std::size_t moving_fov_ok = 0;
  out->geofence_violation_samples = 0;
  out->velocity_outside_fov_samples = 0;
  out->max_velocity_off_axis_deg = 0.0;
  out->max_horizontal_crab_deg = 0.0;
  out->peak_omega_deg_s = 0.0;
  out->peak_accel_g = 1.0;

  for (std::size_t i = 0; i < out->samples.size(); ++i) {
    const auto& s = out->samples[i];
    if (i > 0u) {
      dist_acc += (s.p_enu_body_m - out->samples[i - 1u].p_enu_body_m).norm();
    }
    const double clear_m =
        geofence.signed_distance_to_boundary_m(s.p_enu_body_m.x(), s.p_enu_body_m.y());
    min_clear = std::min(min_clear, clear_m);
    if (clear_m < 0.0 || s.p_enu_body_m.z() > geofence.max_alt_enu_m() + 1e-3) {
      ++out->geofence_violation_samples;
    }

    const auto fov_chk = evaluate_velocity_in_fov(
        s.T_world_cam,
        s.R_enu_flu,
        s.v_enu_body_mps,
        cfg.fov_check_intrinsics,
        cfg.min_speed_for_fov_check_mps,
        cfg.max_horizontal_crab_deg,
        cfg.max_velocity_off_axis_deg,
        cfg.min_velocity_pixel_border_px);
    if (fov_chk.checked) {
      ++moving_fov_checked;
      out->max_velocity_off_axis_deg = std::max(out->max_velocity_off_axis_deg, fov_chk.off_axis_deg);
      out->max_horizontal_crab_deg =
          std::max(out->max_horizontal_crab_deg, fov_chk.horizontal_crab_deg);
      if (fov_chk.in_fov) {
        ++moving_fov_ok;
      } else {
        ++out->velocity_outside_fov_samples;
      }
    }
  }

  for (std::size_t i = 1u; i + 1u < out->samples.size(); ++i) {
    const double two_dt = out->samples[i + 1u].t_s - out->samples[i - 1u].t_s;
    if (two_dt <= 1e-6) continue;
    const Eigen::Matrix3d dR =
        out->samples[i - 1u].R_enu_flu.transpose() * out->samples[i + 1u].R_enu_flu;
    const Eigen::AngleAxisd aa(dR);
    out->samples[i].omega_flu_rad_s = (aa.angle() / two_dt) * aa.axis();
    const double w_deg = out->samples[i].omega_flu_rad_s.norm() * kRadToDeg;
    out->peak_omega_deg_s = std::max(out->peak_omega_deg_s, w_deg);

    const Eigen::Vector3d a_enu =
        (out->samples[i + 1u].v_enu_body_mps - out->samples[i - 1u].v_enu_body_mps) / two_dt +
        Eigen::Vector3d(0.0, 0.0, 9.80665);
    const double g_load = a_enu.norm() / 9.80665;
    out->samples[i].accel_norm_g = g_load;
    out->peak_accel_g = std::max(out->peak_accel_g, g_load);
  }

  out->total_distance_m = dist_acc;
  out->min_geofence_clearance_m = min_clear;
  out->keyframe_count = out->keyframe_sample_indices.size();
  out->velocity_in_fov_compliance_pct =
      (moving_fov_checked > 0u)
          ? (100.0 * static_cast<double>(moving_fov_ok) / static_cast<double>(moving_fov_checked))
          : 100.0;

  const double v_eff =
      (out->total_duration_s > 1.0) ? (out->total_distance_m / out->total_duration_s) : 4.5;
  const double avg_amps = cfg.hover_current_amps_6s * (1.0 + 0.0045 * std::pow(v_eff, 2.4));
  out->estimated_consumed_mah = avg_amps * (out->total_duration_s / 3600.0) * 1000.0;
  out->estimated_remaining_soc_pct = std::max(
      0.0, 100.0 * (1.0 - out->estimated_consumed_mah / std::max(100.0, cfg.battery_capacity_mah)));

  if (out->total_duration_s > cfg.hard_cap_duration_s) {
    out->error_message = "Planned trajectory exceeds 6-8 min 6S LiPo hard endurance cap";
    out->valid = false;
    return;
  }

  const bool fov_gate_ok =
      !cfg.enforce_velocity_in_fov || cfg.counterfactual_naive_nadir_lawnmower ||
      cfg.counterfactual_legacy_blind_crab || (out->velocity_outside_fov_samples == 0u);

  out->valid =
      (cfg.counterfactual_naive_nadir_lawnmower || out->geofence_violation_samples == 0u) &&
      fov_gate_ok && (out->total_duration_s <= cfg.hard_cap_duration_s) &&
      (out->keyframe_count >= 8u);
  if (!out->valid && out->error_message.empty()) {
    if (out->geofence_violation_samples > 0u) {
      out->error_message = "Planned trajectory contains geofence violation samples";
    } else if (!fov_gate_ok) {
      out->error_message = "Planned trajectory violated Velocity-in-FOV safety contract";
    } else if (out->keyframe_count < 8u) {
      out->error_message = "Planned trajectory produced fewer than 8 SfM keyframes";
    }
  }
}

}  // namespace

Eigen::Matrix3d compute_R_flu_cam_rdf(double camera_uptilt_deg) noexcept {
  Eigen::Matrix3d R_flu_rdf0;
  R_flu_rdf0 << 0.0, 0.0, 1.0,
               -1.0, 0.0, 0.0,
                0.0, -1.0, 0.0;
  const double a = camera_uptilt_deg * kDegToRad;
  const Eigen::Matrix3d R_uptilt = Eigen::AngleAxisd(a, Eigen::Vector3d::UnitX()).toRotationMatrix();
  return R_flu_rdf0 * R_uptilt;
}

VelocityFovCheck evaluate_velocity_in_fov(
    const Sophus::SE3d& T_world_cam,
    const Eigen::Matrix3d& R_enu_flu,
    const Eigen::Vector3d& v_enu_mps,
    const KannalaBrandtIntrinsics& intr,
    double min_speed_mps,
    double max_horizontal_crab_deg,
    double max_off_axis_deg,
    double min_border_px) noexcept {
  (void)R_enu_flu;
  VelocityFovCheck res{};
  res.speed_mps = v_enu_mps.norm();
  if (res.speed_mps < min_speed_mps) {
    res.checked = false;
    res.in_fov = true;
    return res;
  }
  res.checked = true;

  const Eigen::Matrix3d R_enu_cam = T_world_cam.so3().matrix();
  const Eigen::Vector3d v_hat = v_enu_mps / res.speed_mps;
  const Eigen::Vector3d v_rdf = R_enu_cam.transpose() * v_hat;
  res.off_axis_deg = std::acos(std::clamp(v_rdf.z(), -1.0, 1.0)) * kRadToDeg;

  const Eigen::Vector2d v_xy(v_hat.x(), v_hat.y());
  const Eigen::Vector3d cam_fwd_enu = R_enu_cam.col(2);
  const Eigen::Vector2d cam_xy(cam_fwd_enu.x(), cam_fwd_enu.y());
  if (v_xy.norm() >= 0.38 && cam_xy.norm() >= 0.25) {
    const double psi_v = std::atan2(v_xy.y(), v_xy.x());
    const double psi_c = std::atan2(cam_xy.y(), cam_xy.x());
    res.horizontal_crab_deg = std::abs(wrap_angle_pi(psi_c - psi_v)) * kRadToDeg;
  }

  const auto uv_opt = project_rdf_to_pixel(intr, v_rdf);
  const double scale_px = static_cast<double>(intr.height) / 720.0;
  const double req_border = min_border_px * scale_px;
  if (!uv_opt.has_value() || v_rdf.z() <= 0.12) {
    res.in_fov = false;
    return res;
  }
  res.pixel_uv = *uv_opt;
  res.min_border_dist_px = std::min({
      uv_opt->x(),
      static_cast<double>(intr.width) - uv_opt->x(),
      uv_opt->y(),
      static_cast<double>(intr.height) - uv_opt->y(),
  });

  res.in_fov = (res.off_axis_deg <= max_off_axis_deg + 1e-6) &&
               (res.horizontal_crab_deg <= max_horizontal_crab_deg + 1e-6) &&
               (res.min_border_dist_px >= req_border - 1e-6);
  return res;
}

Eigen::Vector3d wgs84_to_ecef(
    double lat_deg,
    double lon_deg,
    double alt_ellipsoid_m) noexcept {
  const double phi = lat_deg * kDegToRad;
  const double lam = lon_deg * kDegToRad;
  const double sp = std::sin(phi);
  const double cp = std::cos(phi);
  const double sl = std::sin(lam);
  const double cl = std::cos(lam);
  const double N = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sp * sp);

  return Eigen::Vector3d(
      (N + alt_ellipsoid_m) * cp * cl,
      (N + alt_ellipsoid_m) * cp * sl,
      (N * (1.0 - kWgs84E2) + alt_ellipsoid_m) * sp);
}

Eigen::Vector3d wgs84_to_local_enu(
    const Wgs84Datum& pad_datum,
    double lat_deg,
    double lon_deg,
    double alt_ellipsoid_m) noexcept {
  const Eigen::Vector3d p0 =
      wgs84_to_ecef(pad_datum.lat_deg, pad_datum.lon_deg, pad_datum.alt_ellipsoid_m);
  const Eigen::Vector3d p = wgs84_to_ecef(lat_deg, lon_deg, alt_ellipsoid_m);
  return enu_from_ecef_rotation(pad_datum.lat_deg, pad_datum.lon_deg) * (p - p0);
}

Eigen::Vector3d local_enu_to_wgs84(
    const Wgs84Datum& pad_datum,
    const Eigen::Vector3d& p_enu_m) noexcept {
  const Eigen::Vector3d p0 =
      wgs84_to_ecef(pad_datum.lat_deg, pad_datum.lon_deg, pad_datum.alt_ellipsoid_m);
  const Eigen::Matrix3d R = enu_from_ecef_rotation(pad_datum.lat_deg, pad_datum.lon_deg);
  const Eigen::Vector3d ecef = p0 + R.transpose() * p_enu_m;

  const double x = ecef.x();
  const double y = ecef.y();
  const double z = ecef.z();
  const double p = std::hypot(x, y);
  const double lon_rad = std::atan2(y, x);

  double lat_rad = std::atan2(z, p * (1.0 - kWgs84E2));
  double alt_m = 0.0;
  for (int iter = 0; iter < 5; ++iter) {
    const double sp = std::sin(lat_rad);
    const double cp = std::cos(lat_rad);
    const double N = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sp * sp);
    alt_m = (cp > 1e-10) ? (p / cp - N) : (std::abs(z) - N * (1.0 - kWgs84E2));
    lat_rad = std::atan2(z, p * (1.0 - kWgs84E2 * (N / (N + alt_m))));
  }
  return Eigen::Vector3d(lat_rad * kRadToDeg, lon_rad * kRadToDeg, alt_m);
}

bool ArenaGeofence::set_from_enu_polygon(
    const std::vector<Eigen::Vector2d>& vertices_enu_xy_m,
    double min_alt_enu_m,
    double max_alt_enu_m,
    double safety_inset_m,
    const Wgs84Datum& pad_datum,
    std::string* out_error) {
  valid_ = false;
  has_distinct_target_arena_ = false;
  auto_outer_buffer_m_ = 0.0;
  if (max_alt_enu_m <= min_alt_enu_m + 2.0) {
    if (out_error) *out_error = "Geofence max_alt_enu_m must exceed min_alt_enu_m by >= 2.0 m";
    return false;
  }

  std::vector<Eigen::Vector2d> ring;
  double s_area = 0.0;
  Eigen::Vector2d bmin, bmax;
  if (!clean_and_orient_ccw_ring(vertices_enu_xy_m, &ring, &s_area, &bmin, &bmax, out_error)) {
    return false;
  }

  vertices_ccw_enu_ = std::move(ring);
  area_m2_ = s_area;
  min_alt_enu_m_ = min_alt_enu_m;
  max_alt_enu_m_ = max_alt_enu_m;
  safety_inset_m_ = std::max(0.5, safety_inset_m);
  pad_datum_ = pad_datum;
  aabb_min_ = bmin;
  aabb_max_ = bmax;

  target_arena_vertices_ccw_enu_ = vertices_ccw_enu_;
  target_area_m2_ = area_m2_;
  target_aabb_min_ = aabb_min_;
  target_aabb_max_ = aabb_max_;

  valid_ = true;
  if (!contains_xy(0.0, 0.0)) {
    valid_ = false;
    if (out_error) *out_error = "Launch Pad origin (0, 0) must lie inside the geofence boundary";
    return false;
  }

  double active_inset = safety_inset_m_;
  for (int attempt = 0; attempt < 6; ++attempt) {
    auto candidate = build_ccw_inward_offset_ring(vertices_ccw_enu_, active_inset);
    if (candidate.size() >= 3u && polygon_signed_area_2d(candidate) > 9.0 &&
        is_simple_polygon_2d(candidate)) {
      bool all_inside = true;
      for (const auto& cv : candidate) {
        if (signed_distance_to_boundary_m(cv.x(), cv.y()) < 0.35 * active_inset) {
          all_inside = false;
          break;
        }
      }
      if (all_inside) {
        inset_vertices_ccw_enu_ = std::move(candidate);
        safety_inset_m_ = active_inset;
        return true;
      }
    }
    active_inset *= 0.65;
  }
  inset_vertices_ccw_enu_ = vertices_ccw_enu_;
  return true;
}

bool ArenaGeofence::set_from_dual_enu_polygons(
    const std::vector<Eigen::Vector2d>& target_arena_enu_xy_m,
    const std::vector<Eigen::Vector2d>& hard_flight_geofence_enu_xy_m,
    double min_alt_enu_m,
    double max_alt_enu_m,
    double safety_inset_m,
    const Wgs84Datum& pad_datum,
    std::string* out_error) {
  std::vector<Eigen::Vector2d> t_ring;
  double t_area = 0.0;
  Eigen::Vector2d t_bmin, t_bmax;
  if (!clean_and_orient_ccw_ring(
          target_arena_enu_xy_m, &t_ring, &t_area, &t_bmin, &t_bmax, out_error)) {
    return false;
  }

  if (!set_from_enu_polygon(
          hard_flight_geofence_enu_xy_m,
          min_alt_enu_m,
          max_alt_enu_m,
          safety_inset_m,
          pad_datum,
          out_error)) {
    return false;
  }

  for (const auto& tv : t_ring) {
    if (signed_distance_to_boundary_m(tv.x(), tv.y()) < -1e-2) {
      valid_ = false;
      if (out_error) {
        *out_error = "Target Arena polygon must lie strictly inside the Hard Flight Geofence";
      }
      return false;
    }
  }

  target_arena_vertices_ccw_enu_ = std::move(t_ring);
  target_area_m2_ = t_area;
  target_aabb_min_ = t_bmin;
  target_aabb_max_ = t_bmax;
  has_distinct_target_arena_ = (std::abs(area_m2_ - target_area_m2_) > 1.0);
  return true;
}

bool ArenaGeofence::set_from_target_arena_with_outer_buffer(
    const std::vector<Eigen::Vector2d>& target_arena_enu_xy_m,
    double outer_buffer_m,
    double min_alt_enu_m,
    double max_alt_enu_m,
    double safety_inset_m,
    const Wgs84Datum& pad_datum,
    std::string* out_error) {
  const double buf = std::max(0.0, outer_buffer_m);
  if (buf <= 1e-4) {
    return set_from_enu_polygon(
        target_arena_enu_xy_m, min_alt_enu_m, max_alt_enu_m, safety_inset_m, pad_datum, out_error);
  }
  std::vector<Eigen::Vector2d> t_ring;
  double t_area = 0.0;
  Eigen::Vector2d t_bmin, t_bmax;
  if (!clean_and_orient_ccw_ring(
          target_arena_enu_xy_m, &t_ring, &t_area, &t_bmin, &t_bmax, out_error)) {
    return false;
  }
  const auto outer_ring = build_ccw_outward_offset_ring(t_ring, t_bmin, t_bmax, buf);
  if (!set_from_dual_enu_polygons(
          t_ring, outer_ring, min_alt_enu_m, max_alt_enu_m, safety_inset_m, pad_datum, out_error)) {
    return false;
  }
  auto_outer_buffer_m_ = buf;
  return true;
}

bool ArenaGeofence::load_from_geojson_or_enu_string(
    const std::string& json_text,
    std::string* out_error) {
  nlohmann::json j;
  try {
    j = nlohmann::json::parse(json_text);
  } catch (const std::exception& e) {
    if (out_error) *out_error = std::string("Invalid JSON: ") + e.what();
    return false;
  }

  Wgs84Datum datum{};
  double min_alt = 0.0;
  double max_alt = 25.0;
  double inset_m = 2.5;
  double auto_outer_buf_m = 0.0;
  bool has_auto_outer_buf = false;

  auto read_props = [&](const nlohmann::json& props) {
    if (!props.is_object()) return;
    if (props.contains("pad_origin_wgs84") && props["pad_origin_wgs84"].is_object()) {
      const auto& po = props["pad_origin_wgs84"];
      datum.lat_deg = po.value("lat_deg", datum.lat_deg);
      datum.lon_deg = po.value("lon_deg", datum.lon_deg);
      datum.alt_ellipsoid_m = po.value("alt_ellipsoid_m", datum.alt_ellipsoid_m);
    }
    min_alt = props.value("min_alt_enu_m", min_alt);
    max_alt = props.value("max_alt_enu_m", max_alt);
    inset_m = props.value("safety_inset_m", inset_m);
    if (props.contains("auto_outer_buffer_m")) {
      auto_outer_buf_m = props.value("auto_outer_buffer_m", 0.0);
      has_auto_outer_buf = true;
    }
  };

  read_props(j);

  // Case 1: Direct local ENU polygon JSON
  if (j.contains("vertices_enu_xy_m") && j["vertices_enu_xy_m"].is_array()) {
    std::vector<Eigen::Vector2d> pts;
    for (const auto& item : j["vertices_enu_xy_m"]) {
      if (!item.is_array() || item.size() < 2u) continue;
      pts.emplace_back(item[0].get<double>(), item[1].get<double>());
    }
    if (j.contains("target_arena_vertices_enu_xy_m") &&
        j["target_arena_vertices_enu_xy_m"].is_array()) {
      std::vector<Eigen::Vector2d> t_pts;
      for (const auto& item : j["target_arena_vertices_enu_xy_m"]) {
        if (!item.is_array() || item.size() < 2u) continue;
        t_pts.emplace_back(item[0].get<double>(), item[1].get<double>());
      }
      return set_from_dual_enu_polygons(t_pts, pts, min_alt, max_alt, inset_m, datum, out_error);
    }
    if (has_auto_outer_buf && auto_outer_buf_m > 1e-4) {
      return set_from_target_arena_with_outer_buffer(
          pts, auto_outer_buf_m, min_alt, max_alt, inset_m, datum, out_error);
    }
    return set_from_enu_polygon(pts, min_alt, max_alt, inset_m, datum, out_error);
  }

  auto ring_to_enu = [&](const nlohmann::json& geom_obj) -> std::vector<Eigen::Vector2d> {
    std::vector<Eigen::Vector2d> enu_pts;
    if (geom_obj.is_null() || geom_obj.value("type", "") != "Polygon" ||
        !geom_obj.contains("coordinates") || !geom_obj["coordinates"].is_array() ||
        geom_obj["coordinates"].empty()) {
      return enu_pts;
    }
    for (const auto& ll : geom_obj["coordinates"][0]) {
      if (!ll.is_array() || ll.size() < 2u) continue;
      const double lon_deg = ll[0].get<double>();
      const double lat_deg = ll[1].get<double>();
      const Eigen::Vector3d p_enu =
          wgs84_to_local_enu(datum, lat_deg, lon_deg, datum.alt_ellipsoid_m);
      enu_pts.emplace_back(p_enu.x(), p_enu.y());
    }
    return enu_pts;
  };

  // Case 2: RFC 7946 GeoJSON
  nlohmann::json outer_geom;
  nlohmann::json target_geom;
  if (j.value("type", "") == "FeatureCollection" && j.contains("features") &&
      j["features"].is_array()) {
    if (j.contains("properties")) read_props(j["properties"]);
    for (const auto& feat : j["features"]) {
      if (!feat.is_object()) continue;
      const auto props = feat.value("properties", nlohmann::json::object());
      if (props.value("role", "") == "pad_origin" && feat.contains("geometry") &&
          feat["geometry"].value("type", "") == "Point") {
        const auto& coords = feat["geometry"]["coordinates"];
        if (coords.is_array() && coords.size() >= 2u) {
          datum.lon_deg = coords[0].get<double>();
          datum.lat_deg = coords[1].get<double>();
          if (coords.size() >= 3u) datum.alt_ellipsoid_m = coords[2].get<double>();
        }
      }
    }
    for (const auto& feat : j["features"]) {
      if (!feat.is_object() || !feat.contains("geometry")) continue;
      if (feat["geometry"].value("type", "") != "Polygon") continue;
      const auto props = feat.value("properties", nlohmann::json::object());
      const std::string role = props.value("role", "");
      if (role == "target_arena") {
        read_props(props);
        target_geom = feat["geometry"];
      } else if (role == "geofence" || role == "outer_geofence" || role == "hard_flight_geofence") {
        read_props(props);
        outer_geom = feat["geometry"];
      } else if (outer_geom.is_null() && role != "safety_inset_boundary") {
        read_props(props);
        outer_geom = feat["geometry"];
      }
    }
  } else if (j.value("type", "") == "Feature" && j.contains("geometry")) {
    if (j.contains("properties")) read_props(j["properties"]);
    const auto props = j.value("properties", nlohmann::json::object());
    if (props.value("role", "") == "target_arena") {
      target_geom = j["geometry"];
    } else {
      outer_geom = j["geometry"];
    }
  } else if (j.value("type", "") == "Polygon") {
    outer_geom = j;
  }

  const auto outer_pts = ring_to_enu(outer_geom);
  const auto target_pts = ring_to_enu(target_geom);

  if (!target_pts.empty() && !outer_pts.empty()) {
    return set_from_dual_enu_polygons(
        target_pts, outer_pts, min_alt, max_alt, inset_m, datum, out_error);
  }
  if (!target_pts.empty() && outer_pts.empty()) {
    const double eff_buf = has_auto_outer_buf ? auto_outer_buf_m : 6.0;
    return set_from_target_arena_with_outer_buffer(
        target_pts, eff_buf, min_alt, max_alt, inset_m, datum, out_error);
  }
  if (!outer_pts.empty()) {
    if (has_auto_outer_buf && auto_outer_buf_m > 1e-4) {
      return set_from_target_arena_with_outer_buffer(
          outer_pts, auto_outer_buf_m, min_alt, max_alt, inset_m, datum, out_error);
    }
    return set_from_enu_polygon(outer_pts, min_alt, max_alt, inset_m, datum, out_error);
  }

  if (out_error) *out_error = "JSON is neither a GeoJSON Polygon nor an ENU geofence spec";
  return false;
}

bool ArenaGeofence::load_from_file(
    const std::string& path,
    std::string* out_error) {
  std::ifstream ifs(path);
  if (!ifs.is_open()) {
    if (out_error) *out_error = "Cannot open geofence file: " + path;
    return false;
  }
  std::ostringstream ss;
  ss << ifs.rdbuf();
  return load_from_geojson_or_enu_string(ss.str(), out_error);
}

std::string ArenaGeofence::export_frontend_geojson(
    const std::vector<VirtualEntityPlacement>& entities) const {
  nlohmann::json fc;
  fc["type"] = "FeatureCollection";
  fc["properties"] = {
      {"coordinate_contract", "RFC7946_WGS84_synced_with_ar_fpv_ENU_meters"},
      {"pad_origin_wgs84",
       {{"lat_deg", pad_datum_.lat_deg},
        {"lon_deg", pad_datum_.lon_deg},
        {"alt_ellipsoid_m", pad_datum_.alt_ellipsoid_m}}},
      {"min_alt_enu_m", min_alt_enu_m_},
      {"max_alt_enu_m", max_alt_enu_m_},
      {"safety_inset_m", safety_inset_m_},
      {"area_m2", area_m2_},
      {"target_arena_area_m2", target_area_m2_},
      {"has_distinct_target_arena", has_distinct_target_arena_},
      {"auto_outer_buffer_m", auto_outer_buffer_m_},
  };

  auto make_ring_coords = [&](const std::vector<Eigen::Vector2d>& ring_enu) {
    nlohmann::json coords = nlohmann::json::array();
    for (const auto& xy : ring_enu) {
      const Eigen::Vector3d lla =
          local_enu_to_wgs84(pad_datum_, Eigen::Vector3d(xy.x(), xy.y(), 0.0));
      coords.push_back({lla.y(), lla.x()});
    }
    if (!ring_enu.empty()) {
      const Eigen::Vector3d lla0 = local_enu_to_wgs84(
          pad_datum_, Eigen::Vector3d(ring_enu.front().x(), ring_enu.front().y(), 0.0));
      coords.push_back({lla0.y(), lla0.x()});
    }
    return coords;
  };

  nlohmann::json features = nlohmann::json::array();

  // 1. Launch Pad (0, 0, 0) Point Feature
  features.push_back({
      {"type", "Feature"},
      {"properties", {{"role", "pad_origin"}, {"enu_m", {0.0, 0.0, 0.0}}}},
      {"geometry",
       {{"type", "Point"},
        {"coordinates",
         {pad_datum_.lon_deg, pad_datum_.lat_deg, pad_datum_.alt_ellipsoid_m}}}},
  });

  // 2. Outer Hard Flight Geofence Polygon Feature (`role: "geofence"` for backward compatibility)
  nlohmann::json enu_outer = nlohmann::json::array();
  for (const auto& v : vertices_ccw_enu_) {
    enu_outer.push_back({v.x(), v.y()});
  }
  features.push_back({
      {"type", "Feature"},
      {"properties",
       {{"role", "geofence"},
        {"boundary_kind", "hard_flight_geofence"},
        {"min_alt_enu_m", min_alt_enu_m_},
        {"max_alt_enu_m", max_alt_enu_m_},
        {"safety_inset_m", safety_inset_m_},
        {"pad_origin_wgs84",
         {{"lat_deg", pad_datum_.lat_deg},
          {"lon_deg", pad_datum_.lon_deg},
          {"alt_ellipsoid_m", pad_datum_.alt_ellipsoid_m}}},
        {"vertices_enu_xy_m", enu_outer}}},
      {"geometry",
       {{"type", "Polygon"},
        {"coordinates", nlohmann::json::array({make_ring_coords(vertices_ccw_enu_)})}}},
  });

  // 3. Target Arena Polygon Feature (`role: "target_arena"`) when distinct from outer wall
  if (has_distinct_target_arena_ && !target_arena_vertices_ccw_enu_.empty()) {
    nlohmann::json enu_target = nlohmann::json::array();
    for (const auto& v : target_arena_vertices_ccw_enu_) {
      enu_target.push_back({v.x(), v.y()});
    }
    features.push_back({
        {"type", "Feature"},
        {"properties",
         {{"role", "target_arena"},
          {"target_arena_area_m2", target_area_m2_},
          {"vertices_enu_xy_m", enu_target}}},
        {"geometry",
         {{"type", "Polygon"},
          {"coordinates",
           nlohmann::json::array({make_ring_coords(target_arena_vertices_ccw_enu_)})}}},
    });
  }

  // 4. Safety-Inset Flight Polygon Feature
  features.push_back({
      {"type", "Feature"},
      {"properties", {{"role", "safety_inset_boundary"}, {"inset_m", safety_inset_m_}}},
      {"geometry",
       {{"type", "Polygon"},
        {"coordinates", nlohmann::json::array({make_ring_coords(inset_vertices_ccw_enu_)})}}},
  });

  // 5. Placed Virtual Gates / Entities
  for (const auto& ent : entities) {
    const Eigen::Vector3d lla = local_enu_to_wgs84(pad_datum_, ent.center_enu_m);
    const double req_r = std::max(0.25, 0.5 * ent.bounding_radius_m);
    const bool inside_target = signed_distance_to_target_arena_m(
                                   ent.center_enu_m.x(), ent.center_enu_m.y()) >= req_r;
    const bool inside = contains_3d(ent.center_enu_m, req_r) && inside_target;
    features.push_back({
        {"type", "Feature"},
        {"properties",
         {{"role", "virtual_entity"},
          {"entity_id", ent.entity_id},
          {"kind", ent.kind},
          {"center_enu_m", {ent.center_enu_m.x(), ent.center_enu_m.y(), ent.center_enu_m.z()}},
          {"yaw_enu_deg", ent.yaw_enu_deg},
          {"bounding_radius_m", ent.bounding_radius_m},
          {"inside_geofence", inside}}},
        {"geometry", {{"type", "Point"}, {"coordinates", {lla.y(), lla.x(), lla.z()}}}},
    });
  }

  fc["features"] = std::move(features);
  return fc.dump(2);
}

bool ArenaGeofence::contains_xy(double x_enu_m, double y_enu_m) const noexcept {
  if (!valid_) return false;
  return polygon_contains_xy(vertices_ccw_enu_, aabb_min_, aabb_max_, x_enu_m, y_enu_m);
}

double ArenaGeofence::signed_distance_to_boundary_m(double x_enu_m, double y_enu_m) const noexcept {
  if (!valid_) return -std::numeric_limits<double>::infinity();
  return polygon_signed_distance_m(vertices_ccw_enu_, aabb_min_, aabb_max_, x_enu_m, y_enu_m);
}

bool ArenaGeofence::target_arena_contains_xy(double x_enu_m, double y_enu_m) const noexcept {
  if (!valid_) return false;
  return polygon_contains_xy(
      target_arena_vertices_ccw_enu_, target_aabb_min_, target_aabb_max_, x_enu_m, y_enu_m);
}

double ArenaGeofence::signed_distance_to_target_arena_m(
    double x_enu_m,
    double y_enu_m) const noexcept {
  if (!valid_) return -std::numeric_limits<double>::infinity();
  return polygon_signed_distance_m(
      target_arena_vertices_ccw_enu_, target_aabb_min_, target_aabb_max_, x_enu_m, y_enu_m);
}

bool ArenaGeofence::contains_3d(
    const Eigen::Vector3d& p_enu_m,
    double required_margin_m) const noexcept {
  if (!valid_) return false;
  if (p_enu_m.z() < min_alt_enu_m_ || p_enu_m.z() > max_alt_enu_m_ - required_margin_m) {
    return false;
  }
  return signed_distance_to_boundary_m(p_enu_m.x(), p_enu_m.y()) >= required_margin_m;
}

bool ArenaGeofence::segment_stays_inside(
    const Eigen::Vector2d& a_xy,
    const Eigen::Vector2d& b_xy,
    double min_clearance_m) const noexcept {
  if (!valid_) return false;
  const double len = (b_xy - a_xy).norm();
  const int steps = std::max(4, static_cast<int>(std::ceil(len / 0.40)));
  for (int s = 0; s <= steps; ++s) {
    const double u = static_cast<double>(s) / static_cast<double>(steps);
    const Eigen::Vector2d pt = (1.0 - u) * a_xy + u * b_xy;
    if (signed_distance_to_boundary_m(pt.x(), pt.y()) < min_clearance_m) {
      return false;
    }
  }
  return true;
}

GeofenceValidationResult ArenaGeofence::validate_entities(
    const std::vector<VirtualEntityPlacement>& entities) const {
  GeofenceValidationResult res{};
  if (!valid_) {
    res.error_message = "Geofence is not initialized";
    return res;
  }
  res.signed_area_m2 = area_m2_;
  res.target_arena_area_m2 = target_area_m2_;
  for (std::size_t i = 0; i < vertices_ccw_enu_.size(); ++i) {
    res.perimeter_m +=
        (vertices_ccw_enu_[(i + 1u) % vertices_ccw_enu_.size()] - vertices_ccw_enu_[i]).norm();
  }
  res.pad_clearance_m = signed_distance_to_boundary_m(0.0, 0.0);
  res.pad_inside = (res.pad_clearance_m > 0.0);

  for (const auto& ent : entities) {
    const double req_r = std::max(0.25, 0.5 * ent.bounding_radius_m);
    const bool in_outer = contains_3d(ent.center_enu_m, req_r);
    const bool in_target =
        signed_distance_to_target_arena_m(ent.center_enu_m.x(), ent.center_enu_m.y()) >= req_r;
    if (!in_outer || !in_target) {
      res.out_of_bounds_entity_ids.push_back(ent.entity_id);
    }
  }
  res.valid = res.pad_inside && res.out_of_bounds_entity_ids.empty();
  if (!res.valid && !res.out_of_bounds_entity_ids.empty()) {
    res.error_message = "One or more virtual entities violate the Target Arena / Geofence boundary";
  }
  return res;
}

PlannedMappingMission MappingFlightPlanner::plan_phase0_periscope_climb(
    const ArenaGeofence& geofence,
    double max_climb_alt_m,
    const MappingPlannerConfig& cfg) {
  PlannedMappingMission out{};
  if (!geofence.is_valid()) {
    out.error_message = "Cannot plan Phase 0 Periscope Climb: invalid geofence";
    return out;
  }
  const double max_z = std::max(4.5, geofence.max_alt_enu_m() - 1.5);
  const double z_top = std::clamp(max_climb_alt_m, 4.5, max_z);
  const double safe_margin = std::max(0.55, 0.70 * geofence.safety_inset_m());
  const double pad_clear = geofence.signed_distance_to_boundary_m(0.0, 0.0);
  const double r_hel = std::clamp(
      std::min(cfg.periscope_helix_radius_m, 0.55 * std::max(0.6, pad_clear - safe_margin)),
      0.45,
      2.20);

  std::vector<WaypointPhaseTag> wps;
  wps.push_back({Eigen::Vector3d(0.0, 0.0, 1.60), "periscope_climb"});

  // Helical Periscope Climb around (0,0) with ~26 deg climb angle so helical velocity sits straight
  // inside the +28 deg uptilted camera center while sweeping 360+ deg of horizon & vertical stereo!
  const double dz_tot = std::max(1.5, z_top - 1.60);
  const double horiz_arc_needed = dz_tot / std::tan(26.5 * kDegToRad);
  const double total_theta = std::max(2.15 * kPi, horiz_arc_needed / std::max(0.5, r_hel));
  const int n_hel = std::max(18, static_cast<int>(std::ceil(total_theta / (15.0 * kDegToRad))));

  for (int k = 1; k <= n_hel; ++k) {
    const double u = static_cast<double>(k) / static_cast<double>(n_hel);
    const double r_taper = r_hel * std::min(1.0, 3.0 * u);
    const double th = u * total_theta;
    Eigen::Vector2d xy(r_taper * std::cos(th), r_taper * std::sin(th));
    if (geofence.signed_distance_to_boundary_m(xy.x(), xy.y()) < safe_margin) {
      xy *= 0.4;
    }
    const double z = 1.60 + u * dz_tot;
    wps.push_back({Eigen::Vector3d(xy.x(), xy.y(), z), "periscope_climb"});
  }

  for (const auto& w : wps) out.coarse_waypoints_enu_m.push_back(w.pos);

  MappingPlannerConfig p0_cfg = cfg;
  p0_cfg.keyframe_translation_step_m = 1.45;
  p0_cfg.keyframe_rotation_step_deg = 22.0;
  p0_cfg.nominal_cruise_speed_mps = 3.4;

  append_synthesized_waypoint_segment(geofence, wps, 32.0, 0.0, true, p0_cfg, &out);
  out.resolved_scout_alt_m = z_top;
  finalize_mission_metrics(geofence, p0_cfg, &out);
  return out;
}

PlannedMappingMission MappingFlightPlanner::plan_phase1_overhead_scout(
    const ArenaGeofence& geofence,
    double scout_alt_m,
    double start_t_s,
    const Eigen::Vector3d& start_pos_enu_m,
    const MappingPlannerConfig& cfg) {
  PlannedMappingMission out{};
  if (!geofence.is_valid()) {
    out.error_message = "Cannot plan Phase 1 Overhead Scout: invalid geofence";
    return out;
  }
  const double max_z = std::max(4.5, geofence.max_alt_enu_m() - 1.5);
  const double z_scout = std::clamp(scout_alt_m, 4.5, max_z);
  const double safe_margin = std::max(0.6, 0.85 * geofence.safety_inset_m());

  std::vector<Eigen::Vector3d> raw_wps;
  raw_wps.push_back(start_pos_enu_m);
  if (std::abs(start_pos_enu_m.z() - z_scout) > 0.25) {
    raw_wps.emplace_back(start_pos_enu_m.x(), start_pos_enu_m.y(), z_scout);
  }

  auto append_routed_2d = [&](const Eigen::Vector2d& target_xy) {
    const Eigen::Vector2d cur_xy(raw_wps.back().x(), raw_wps.back().y());
    const auto path2d = route_inside_geofence_2d(geofence, cur_xy, target_xy, safe_margin);
    for (std::size_t k = 1u; k < path2d.size(); ++k) {
      const Eigen::Vector3d pt(path2d[k].x(), path2d[k].y(), z_scout);
      if ((pt - raw_wps.back()).norm() > 0.25) {
        raw_wps.push_back(pt);
      }
    }
  };

  // 1. Banked Overhead Perimeter Loop at z_scout
  const auto& inset_ring = geofence.inset_vertices_ccw_enu();
  if (!inset_ring.empty()) {
    std::size_t best_idx = 0;
    double best_d = 1e9;
    for (std::size_t i = 0; i < inset_ring.size(); ++i) {
      const double d = (inset_ring[i] - start_pos_enu_m.head<2>()).norm();
      if (d < best_d) {
        best_d = d;
        best_idx = i;
      }
    }
    for (std::size_t k = 0; k <= inset_ring.size(); ++k) {
      append_routed_2d(inset_ring[(best_idx + k) % inset_ring.size()]);
    }
  }

  // 2. Three Overhead Cross-Chords eliminating interior courtyard & hillside occlusion shadows
  const Eigen::Vector2d bmin = geofence.aabb_min_xy();
  const Eigen::Vector2d bmax = geofence.aabb_max_xy();
  const double span_y = bmax.y() - bmin.y();
  for (double y_frac : {0.26, 0.50, 0.74}) {
    const double yc = bmin.y() + y_frac * span_y;
    double x_lo = bmax.x();
    double x_hi = bmin.x();
    for (int si = 0; si <= 64; ++si) {
      const double x = bmin.x() + (bmax.x() - bmin.x()) * static_cast<double>(si) / 64.0;
      if (geofence.signed_distance_to_boundary_m(x, yc) >= safe_margin) {
        x_lo = std::min(x_lo, x);
        x_hi = std::max(x_hi, x);
      }
    }
    if (x_hi > x_lo + 3.0) {
      const bool near_hi =
          std::abs(raw_wps.back().x() - x_hi) < std::abs(raw_wps.back().x() - x_lo);
      append_routed_2d(Eigen::Vector2d(near_hi ? x_hi : x_lo, yc));
      append_routed_2d(Eigen::Vector2d(near_hi ? x_lo : x_hi, yc));
    }
  }

  const auto sloped = enforce_fov_safe_glide_slopes(
      geofence, raw_wps, 0.80 * safe_margin, max_z, 0.0, nullptr);
  const auto smooth = smooth_waypoints_geofence_safe(
      geofence, sloped, cfg.turn_blend_radius_m, 0.75 * safe_margin, max_z, 0.0, nullptr);
  out.coarse_waypoints_enu_m = smooth;

  std::vector<WaypointPhaseTag> tagged;
  tagged.reserve(smooth.size());
  for (const auto& p : smooth) tagged.push_back({p, "overhead_scout"});

  MappingPlannerConfig p1_cfg = cfg;
  p1_cfg.nominal_cruise_speed_mps = std::min(cfg.max_tame_speed_mps, 6.4);
  p1_cfg.keyframe_translation_step_m = 1.90;
  p1_cfg.keyframe_rotation_step_deg = 16.0;
  append_synthesized_waypoint_segment(geofence, tagged, 68.0, start_t_s, false, p1_cfg, &out);
  out.resolved_scout_alt_m = z_scout;
  finalize_mission_metrics(geofence, p1_cfg, &out);
  return out;
}

PlannedMappingMission MappingFlightPlanner::plan_phase2_carved_oblique(
    const ArenaGeofence& geofence,
    double start_t_s,
    const Eigen::Vector3d& start_pos_enu_m,
    const CarvingEnvironmentCallbacks& carve_env,
    const MappingPlannerConfig& cfg) {
  PlannedMappingMission out{};
  if (!geofence.is_valid()) {
    out.error_message = "Cannot plan Phase 2 Carved Oblique scan: invalid geofence";
    return out;
  }

  const double max_z = std::max(4.0, geofence.max_alt_enu_m() - 1.5);
  const double z_ulow = std::min(cfg.ultra_low_perimeter_alt_m, max_z);
  const double z_low = std::min(cfg.low_orbit_alt_m, max_z);
  const double z_mid = std::min(cfg.mid_grid_alt_m, max_z);
  const double z_high = std::min(cfg.high_grid_alt_m, max_z);
  const double safe_margin = std::max(0.6, 0.85 * geofence.safety_inset_m());
  const bool has_obs_cb = static_cast<bool>(carve_env.is_sphere_free);
  const bool tall_canopy_site =
      has_obs_cb && (carve_env.max_obstacle_agl_m > cfg.high_grid_alt_m + 0.85);
  const double r_carve =
      tall_canopy_site ? std::max(cfg.obstacle_carve_inflation_m, 1.56) : cfg.obstacle_carve_inflation_m;

  const Eigen::Vector2d bmin = geofence.target_aabb_min_xy();
  const Eigen::Vector2d bmax = geofence.target_aabb_max_xy();
  const Eigen::Vector2d arena_center = 0.5 * (bmin + bmax);

  auto eval_z_agl = [&](double x, double y, double agl_m) -> double {
    const double zg = carve_env.ground_height_enu ? carve_env.ground_height_enu(x, y) : 0.0;
    return std::clamp(std::max(agl_m, zg + agl_m), geofence.min_alt_enu_m() + 1.15, max_z);
  };

  std::vector<Eigen::Vector3d> raw_wps;
  raw_wps.push_back(start_pos_enu_m);

  auto append_carved_routed = [&](const Eigen::Vector2d& target_xy, double target_agl_m, const char* label) {
    Eigen::Vector3d goal(target_xy.x(), target_xy.y(), eval_z_agl(target_xy.x(), target_xy.y(), target_agl_m));
    if (geofence.signed_distance_to_boundary_m(goal.x(), goal.y()) < safe_margin) {
      return;
    }

    if (has_obs_cb && !carve_env.is_sphere_free(goal, r_carve)) {
      // Try inward or upward safe candidate shifts inside Hard Flight Geofence
      bool shifted = false;
      Eigen::Vector2d in_dir = arena_center - target_xy;
      if (in_dir.norm() > 1e-3) in_dir.normalize();
      for (double dz : {0.0, 1.8, 3.6, 5.5, 8.0}) {
        for (double din : {0.0, 2.0, 4.0}) {
          if (dz == 0.0 && din == 0.0) continue;
          const Eigen::Vector2d cxy = target_xy + din * in_dir;
          if (geofence.signed_distance_to_boundary_m(cxy.x(), cxy.y()) < safe_margin) continue;
          const double cz = std::min(max_z, eval_z_agl(cxy.x(), cxy.y(), target_agl_m) + dz);
          const Eigen::Vector3d cand(cxy.x(), cxy.y(), cz);
          const double shift_clear_r = tall_canopy_site ? (r_carve + 0.42) : r_carve;
          if (carve_env.is_sphere_free(cand, shift_clear_r)) {
            goal = cand;
            shifted = true;
            ++out.carved_or_rerouted_waypoints;
            break;
          }
        }
        if (shifted) break;
      }
      if (!shifted) {
        ++out.skipped_blocked_waypoints;
        if (out.coverage_warnings.size() < 12u) {
          char buf[160];
          std::snprintf(
              buf,
              sizeof(buf),
              "Skipped obstructed %s waypoint at (%.1f, %.1f, %.1f) m ENU",
              label,
              target_xy.x(),
              target_xy.y(),
              goal.z());
          out.coverage_warnings.emplace_back(buf);
        }
        return;
      }
    }

    if (!has_obs_cb) {
      const Eigen::Vector2d cur_xy(raw_wps.back().x(), raw_wps.back().y());
      const auto path2d = route_inside_geofence_2d(geofence, cur_xy, goal.head<2>(), safe_margin);
      const double z_start = raw_wps.back().z();
      for (std::size_t k = 1u; k < path2d.size(); ++k) {
        const double frac = static_cast<double>(k) / static_cast<double>(path2d.size() - 1u);
        const double z_i = std::max(
            (1.0 - frac) * z_start + frac * goal.z(),
            eval_z_agl(path2d[k].x(), path2d[k].y(), std::min(target_agl_m, z_start)));
        const Eigen::Vector3d pt(path2d[k].x(), path2d[k].y(), std::min(max_z, z_i));
        if ((pt - raw_wps.back()).norm() > 0.25) raw_wps.push_back(pt);
      }
      return;
    }

    std::vector<Eigen::Vector3d> path3d;
    if (route_3d_free_inside_geofence(
            geofence, raw_wps.back(), goal, safe_margin, max_z, r_carve, carve_env, &path3d)) {
      if (path3d.size() > 2u) ++out.carved_or_rerouted_waypoints;
      for (std::size_t k = 1u; k < path3d.size(); ++k) {
        if ((path3d[k] - raw_wps.back()).norm() > 0.25) {
          raw_wps.push_back(path3d[k]);
        }
      }
    } else {
      ++out.skipped_blocked_waypoints;
      if (out.coverage_warnings.size() < 12u) {
        char buf[160];
        std::snprintf(
            buf,
            sizeof(buf),
            "Unreachable obstructed %s corridor toward (%.1f, %.1f, %.1f) m ENU; segment skipped",
            label,
            goal.x(),
            goal.y(),
            goal.z());
        out.coverage_warnings.emplace_back(buf);
      }
    }
  };

  auto append_grid_passes = [&](bool sweep_along_x, double z_agl, double spacing_m, const char* tag) {
    const double c0 = sweep_along_x ? (bmin.y() + safe_margin) : (bmin.x() + safe_margin);
    const double c1 = sweep_along_x ? (bmax.y() - safe_margin) : (bmax.x() - safe_margin);
    const double s0 = sweep_along_x ? (bmin.x() + safe_margin) : (bmin.y() + safe_margin);
    const double s1 = sweep_along_x ? (bmax.x() - safe_margin) : (bmax.y() - safe_margin);
    if (c1 <= c0 || s1 <= s0) return;

    const int n_lines = std::max(2, static_cast<int>(std::ceil((c1 - c0) / spacing_m)) + 1);
    bool forward = true;
    for (int li = 0; li < n_lines; ++li) {
      const double c = (n_lines == 1)
                           ? (0.5 * (c0 + c1))
                           : (c0 + (c1 - c0) * static_cast<double>(li) / (n_lines - 1));
      constexpr int kScanSamples = 72;
      std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> intervals;
      bool in_seg = false;
      Eigen::Vector2d seg_a = Eigen::Vector2d::Zero();
      Eigen::Vector2d seg_b = Eigen::Vector2d::Zero();
      for (int si = 0; si <= kScanSamples; ++si) {
        const double s = s0 + (s1 - s0) * static_cast<double>(si) / kScanSamples;
        const Eigen::Vector2d pt =
            sweep_along_x ? Eigen::Vector2d(s, c) : Eigen::Vector2d(c, s);
        bool ok = geofence.signed_distance_to_boundary_m(pt.x(), pt.y()) >= safe_margin;
        if (ok && has_obs_cb) {
          const double zp = eval_z_agl(pt.x(), pt.y(), z_agl);
          // Subdivide grid scanline around tall scouted canopies unless overflight below max_z clears them
          if (!carve_env.is_sphere_free(Eigen::Vector3d(pt.x(), pt.y(), zp), r_carve) &&
              !carve_env.is_sphere_free(
                  Eigen::Vector3d(pt.x(), pt.y(), std::min(max_z, zp + 4.0)), r_carve)) {
            ok = false;
          }
        }
        if (ok && !in_seg) {
          in_seg = true;
          seg_a = pt;
          seg_b = pt;
        } else if (ok && in_seg) {
          seg_b = pt;
        } else if (!ok && in_seg) {
          in_seg = false;
          if ((seg_b - seg_a).norm() >= 2.2) intervals.emplace_back(seg_a, seg_b);
        }
      }
      if (in_seg && (seg_b - seg_a).norm() >= 2.2) intervals.emplace_back(seg_a, seg_b);

      if (!forward) std::reverse(intervals.begin(), intervals.end());
      for (const auto& iv : intervals) {
        const Eigen::Vector2d& p_a = forward ? iv.first : iv.second;
        const Eigen::Vector2d& p_b = forward ? iv.second : iv.first;
        // Sub-sample long intervals every ~8 m so terrain height & obstacle overflight adapt locally!
        const double seg_len = (p_b - p_a).norm();
        const int n_sub = std::max(1, static_cast<int>(std::ceil(seg_len / 8.0)));
        for (int sub = 0; sub <= n_sub; ++sub) {
          const double u = static_cast<double>(sub) / static_cast<double>(n_sub);
          append_carved_routed((1.0 - u) * p_a + u * p_b, z_agl, tag);
        }
      }
      forward = !forward;
    }
  };

  std::vector<Eigen::Vector2d> phase2_perim_ring = geofence.inset_vertices_ccw_enu();
  if (geofence.has_distinct_target_arena() &&
      !geofence.target_arena_vertices_ccw_enu().empty()) {
    const auto cand_ring = build_ccw_inward_offset_ring(
        geofence.target_arena_vertices_ccw_enu(), std::max(1.8, geofence.safety_inset_m()));
    bool all_safe = cand_ring.size() >= 3u && is_simple_polygon_2d(cand_ring);
    for (const auto& cv : cand_ring) {
      if (geofence.signed_distance_to_boundary_m(cv.x(), cv.y()) < safe_margin) {
        all_safe = false;
        break;
      }
    }
    if (all_safe) {
      phase2_perim_ring = cand_ring;
    } else {
      phase2_perim_ring = geofence.target_arena_vertices_ccw_enu();
    }
  }
  const auto& inset_ring = phase2_perim_ring;
  auto append_perimeter_ring = [&](double z_agl, bool reverse_cw, const char* tag) {
    if (inset_ring.empty()) return;
    std::size_t best_idx = 0;
    double best_d = 1e9;
    for (std::size_t i = 0; i < inset_ring.size(); ++i) {
      const double d = (inset_ring[i] - raw_wps.back().head<2>()).norm();
      if (d < best_d) {
        best_d = d;
        best_idx = i;
      }
    }
    for (std::size_t k = 0; k <= inset_ring.size(); ++k) {
      const std::size_t idx =
          reverse_cw ? ((best_idx + inset_ring.size() - (k % inset_ring.size())) % inset_ring.size())
                     : ((best_idx + k) % inset_ring.size());
      const std::size_t prev_idx =
          reverse_cw
              ? ((best_idx + inset_ring.size() - ((k == 0 ? 0 : k - 1) % inset_ring.size())) %
                 inset_ring.size())
              : ((best_idx + (k == 0 ? 0 : k - 1)) % inset_ring.size());
      if (k > 0u) {
        const Eigen::Vector2d a = inset_ring[prev_idx];
        const Eigen::Vector2d b = inset_ring[idx];
        const int n_sub = std::max(1, static_cast<int>(std::ceil((b - a).norm() / 8.5)));
        for (int sub = 1; sub <= n_sub; ++sub) {
          const double u = static_cast<double>(sub) / static_cast<double>(n_sub);
          append_carved_routed((1.0 - u) * a + u * b, z_agl, tag);
        }
      } else if ((inset_ring[idx] - raw_wps.back().head<2>()).norm() >= 2.2) {
        append_carved_routed(inset_ring[idx], z_agl, tag);
      }
    }
  };

  const int max_trim_level = cfg.trim_redundant_loops_for_hard_cap ? 3 : 0;
  for (int trim_level = 0; trim_level <= max_trim_level; ++trim_level) {
    raw_wps.clear();
    raw_wps.push_back(start_pos_enu_m);
    out = PlannedMappingMission{};

    if (cfg.top_down_tier_ordering && !cfg.counterfactual_legacy_blind_crab) {
      // STRICT TOP-DOWN TIER EXECUTION (tall-canopy cap -> high -> mid -> canopy loop -> low -> pad)
      // When trim_level >= 1 (heavily detoured tall-canopy site approaching 480 s 6S hard cap),
      // drop ONLY duplicate middle/standoff loops while preserving 100% of low & ultra-low
      // under-overhang/facade perimeter rings!
      if (tall_canopy_site) {
        const double z_crown_cap = std::min(max_z, carve_env.max_obstacle_agl_m + 2.45);
        if (z_crown_cap > z_high + 2.0) {
          append_grid_passes(false, z_crown_cap, cfg.grid_line_spacing_m * 1.30, "tall_canopy_ns_grid");
        }
      }
      append_grid_passes(false, z_high, cfg.grid_line_spacing_m, "high_ns_grid");
      append_grid_passes(true, z_mid, cfg.grid_line_spacing_m, "mid_ew_grid");

      if (!inset_ring.empty()) {
        for (std::size_t k = 0; k <= inset_ring.size(); ++k) {
          const auto& v = inset_ring[k % inset_ring.size()];
          const Eigen::Vector2d v_inner = arena_center + 0.44 * (v - arena_center);
          if (geofence.signed_distance_to_boundary_m(v_inner.x(), v_inner.y()) >= safe_margin) {
            append_carved_routed(v_inner, std::min(max_z, 8.55), "above_canopy_loop");
          }
        }
        if (trim_level == 0) {
          for (std::size_t k = 0; k <= inset_ring.size(); ++k) {
            const std::size_t ridx = (inset_ring.size() - (k % inset_ring.size())) % inset_ring.size();
            const auto& v = inset_ring[ridx];
            const Eigen::Vector2d v_inner = arena_center + 0.68 * (v - arena_center);
            if (geofence.signed_distance_to_boundary_m(v_inner.x(), v_inner.y()) >= safe_margin) {
              append_carved_routed(v_inner, std::min(max_z, 7.75), "above_canopy_cw_loop");
            }
          }
        }
      }

      append_perimeter_ring(std::min(max_z, z_low + 0.20), false, "mid_low_ccw_perimeter");
      if (trim_level < 2) {
        append_perimeter_ring(z_low, true, "mid_low_cw_perimeter");
      }
      append_perimeter_ring(std::min(max_z, z_ulow + 0.12), true, "low_cw_perimeter");
      append_perimeter_ring(
          std::max(geofence.min_alt_enu_m() + 1.15, 1.26), false, "ulow_ceiling_perimeter");

      if (trim_level == 0) {
        for (const auto& pad_pt : std::array<Eigen::Vector2d, 5>{
                 {{-3.2, -3.0}, {+3.8, -3.0}, {+3.8, +3.2}, {-3.2, +3.2}, {-3.2, -3.0}}}) {
          if (geofence.signed_distance_to_boundary_m(pad_pt.x(), pad_pt.y()) >= safe_margin) {
            append_carved_routed(pad_pt, z_ulow, "pad_standoff_box");
          }
        }
      }
    } else {
      // Legacy bottom-up ordering (used ONLY when counterfactual_legacy_blind_crab == true)
      for (const auto& pad_pt : std::array<Eigen::Vector2d, 5>{
               {{-3.2, -3.0}, {+3.8, -3.0}, {+3.8, +3.2}, {-3.2, +3.2}, {-3.2, -3.0}}}) {
        if (geofence.signed_distance_to_boundary_m(pad_pt.x(), pad_pt.y()) >= safe_margin) {
          append_carved_routed(pad_pt, z_ulow, "pad_standoff_box");
        }
      }
      append_perimeter_ring(
          std::max(geofence.min_alt_enu_m() + 1.15, 1.22), false, "ulow_ceiling_perimeter");
      append_perimeter_ring(z_ulow, false, "low_ccw_perimeter");
      append_perimeter_ring(std::min(max_z, z_ulow + 0.20), true, "low_cw_perimeter");
      append_perimeter_ring(z_low, true, "mid_low_cw_perimeter");
      append_perimeter_ring(std::min(max_z, z_low + 0.20), false, "mid_low_ccw_perimeter");
      append_grid_passes(true, z_mid, cfg.grid_line_spacing_m, "mid_ew_grid");
      append_grid_passes(false, z_high, cfg.grid_line_spacing_m, "high_ns_grid");
    }

    append_carved_routed(Eigen::Vector2d(0.0, 0.0), 1.60, "pad_return");

    const auto sloped = enforce_fov_safe_glide_slopes(
        geofence,
        raw_wps,
        0.80 * safe_margin,
        max_z,
        r_carve,
        has_obs_cb ? &carve_env : nullptr);
    const auto smooth = smooth_waypoints_geofence_safe(
        geofence,
        sloped,
        cfg.turn_blend_radius_m,
        0.75 * safe_margin,
        max_z,
        r_carve,
        has_obs_cb ? &carve_env : nullptr);
    out.coarse_waypoints_enu_m = smooth;

    std::vector<WaypointPhaseTag> tagged;
    tagged.reserve(smooth.size());
    for (const auto& p : smooth) tagged.push_back({p, "mapping_pass"});

    const double rem_budget_s =
        tall_canopy_site
            ? std::max(345.0, cfg.hard_cap_duration_s - start_t_s)
            : std::max(45.0,
                       std::min(cfg.target_max_duration_s, cfg.hard_cap_duration_s) - start_t_s - 2.0);
    MappingPlannerConfig p2_cfg = cfg;
    if (tall_canopy_site && trim_level < 3) {
      p2_cfg.max_tame_speed_mps = std::min(cfg.max_tame_speed_mps, 6.20);
    }
    append_synthesized_waypoint_segment(
        geofence, tagged, rem_budget_s, start_t_s, false, p2_cfg, &out,
        has_obs_cb ? &carve_env : nullptr);
    finalize_mission_metrics(geofence, cfg, &out);

    if (out.valid || out.total_duration_s <= cfg.hard_cap_duration_s ||
        !cfg.top_down_tier_ordering || cfg.counterfactual_legacy_blind_crab) {
      if (trim_level > 0 && out.coverage_warnings.size() < 12u) {
        out.coverage_warnings.emplace_back(
            "Omitted duplicate redundant middle loop to fit within 480 s 6S LiPo endurance cap");
      }
      break;
    }
  }
  return out;
}

bool MappingFlightPlanner::route_safe_detour_3d(
    const ArenaGeofence& geofence,
    const Eigen::Vector3d& start_enu_m,
    const Eigen::Vector3d& goal_enu_m,
    double min_geofence_clear_m,
    double max_z_m,
    double obstacle_radius_m,
    const CarvingEnvironmentCallbacks& carve_env,
    std::vector<Eigen::Vector3d>* out_path_enu_m) {
  return route_3d_free_inside_geofence(
      geofence,
      start_enu_m,
      goal_enu_m,
      min_geofence_clear_m,
      max_z_m,
      obstacle_radius_m,
      carve_env,
      out_path_enu_m);
}

PlannedMappingMission MappingFlightPlanner::plan_mission(
    const ArenaGeofence& geofence,
    const MappingPlannerConfig& cfg,
    const CarvingEnvironmentCallbacks* optional_carve_env) {
  PlannedMappingMission out{};
  if (!geofence.is_valid()) {
    out.error_message = "Cannot plan mapping flight: invalid geofence";
    return out;
  }

  const double max_z = std::max(4.0, geofence.max_alt_enu_m() - 1.5);
  const double safe_margin = std::max(0.6, 0.85 * geofence.safety_inset_m());

  // CF-M1 Baseline: Naive single-altitude wings-level AABB lawnmower
  if (cfg.counterfactual_naive_nadir_lawnmower) {
    const Eigen::Vector2d bmin = geofence.aabb_min_xy();
    const Eigen::Vector2d bmax = geofence.aabb_max_xy();
    const double z_high = std::min(cfg.high_grid_alt_m, max_z);
    std::vector<WaypointPhaseTag> wps;
    wps.push_back({Eigen::Vector3d(0.0, 0.0, 1.6), "mapping_pass"});
    const double c0 = bmin.y() + safe_margin;
    const double c1 = bmax.y() - safe_margin;
    const double s0 = bmin.x() + safe_margin;
    const double s1 = bmax.x() - safe_margin;
    const int n_lines =
        std::max(2, static_cast<int>(std::ceil((c1 - c0) / (cfg.grid_line_spacing_m * 1.35))) + 1);
    bool fwd = true;
    for (int li = 0; li < n_lines; ++li) {
      const double c = c0 + (c1 - c0) * static_cast<double>(li) / std::max(1, n_lines - 1);
      wps.push_back({Eigen::Vector3d(fwd ? s0 : s1, c, z_high), "mapping_pass"});
      wps.push_back({Eigen::Vector3d(fwd ? s1 : s0, c, z_high), "mapping_pass"});
      fwd = !fwd;
    }
    wps.push_back({Eigen::Vector3d(0.0, 0.0, 1.6), "mapping_pass"});
    for (const auto& w : wps) out.coarse_waypoints_enu_m.push_back(w.pos);
    append_synthesized_waypoint_segment(
        geofence, wps, cfg.target_max_duration_s, 0.0, true, cfg, &out);
    finalize_mission_metrics(geofence, cfg, &out);
    return out;
  }

  // Legacy CF-M7 Baseline (no 3-stage scout, bottom-up blind crab)
  if (!cfg.enable_three_stage_scout || cfg.counterfactual_legacy_blind_crab) {
    CarvingEnvironmentCallbacks empty_env{};
    const auto p2 = plan_phase2_carved_oblique(
        geofence,
        3.0,
        Eigen::Vector3d(0.0, 0.0, 1.6),
        optional_carve_env ? *optional_carve_env : empty_env,
        cfg);
    // Prepend 3s pad ritual
    std::vector<WaypointPhaseTag> wps;
    for (const auto& p : p2.coarse_waypoints_enu_m) wps.push_back({p, "mapping_pass"});
    out.coarse_waypoints_enu_m = p2.coarse_waypoints_enu_m;
    append_synthesized_waypoint_segment(
        geofence, wps, cfg.target_max_duration_s, 0.0, true, cfg, &out);
    out.carved_or_rerouted_waypoints = p2.carved_or_rerouted_waypoints;
    out.skipped_blocked_waypoints = p2.skipped_blocked_waypoints;
    out.coverage_warnings = p2.coverage_warnings;
    finalize_mission_metrics(geofence, cfg, &out);
    return out;
  }

  // Full 3-Stage Single-Camera Scout + Top-Down Carved Mission:
  //   Stage 0: Helical Periscope Climb over Launch Pad (0,0) -> z_scout
  //   Stage 1: Overhead Coarse Scout at z_scout
  //   Stage 2: Top-Down Carved Multi-Tier Oblique + Cross-Grid scan
  const double z_scout =
      (cfg.scout_altitude_override_m > 0.0)
          ? std::clamp(cfg.scout_altitude_override_m, cfg.min_scout_alt_m, max_z)
          : std::clamp(std::max(cfg.periscope_target_alt_m, cfg.high_grid_alt_m + 1.5), 4.5, max_z);

  PlannedMappingMission p0 = plan_phase0_periscope_climb(geofence, z_scout, cfg);
  if (p0.samples.empty()) {
    out.error_message = "Failed generating Phase 0 Periscope Climb";
    return out;
  }

  out = std::move(p0);
  const Eigen::Matrix3d R_flu_cam = compute_R_flu_cam_rdf(cfg.camera_uptilt_deg);
  const double dt = std::max(0.01, cfg.sample_dt_s);

  auto append_stage_with_hover_slew = [&](PlannedMappingMission seg, const char* slew_phase) {
    if (seg.samples.empty()) return;
    if (!out.samples.empty()) {
      const Eigen::Quaterniond q0(out.samples.back().R_enu_flu);
      const Eigen::Quaterniond q1(seg.samples.front().R_enu_flu);
      const double ang = q0.angularDistance(q1);
      const int n_slew = static_cast<int>(std::ceil(ang / ((38.0 * kDegToRad) * dt)));
      double t_cur = out.samples.back().t_s;
      const Eigen::Vector3d p_hold = out.samples.back().p_enu_body_m;
      for (int k = 1; k < n_slew; ++k) {
        t_cur += dt;
        const double u = static_cast<double>(k) / static_cast<double>(n_slew);
        MappingTrajectorySample hs{};
        hs.t_s = t_cur;
        hs.phase = slew_phase;
        hs.p_enu_body_m = p_hold;
        hs.v_enu_body_mps = Eigen::Vector3d::Zero();
        hs.R_enu_flu = q0.slerp(u, q1).normalized().toRotationMatrix();
        hs.T_world_cam = Sophus::SE3d(
            Eigen::Quaterniond(hs.R_enu_flu * R_flu_cam).normalized(),
            hs.p_enu_body_m + hs.R_enu_flu * cfg.p_body_cam_flu_m);
        out.samples.push_back(hs);
      }
      const double t_shift = (out.samples.back().t_s + dt) - seg.samples.front().t_s;
      for (auto& s : seg.samples) s.t_s += t_shift;
    }

    const std::size_t base_idx = out.samples.size();
    out.coarse_waypoints_enu_m.insert(
        out.coarse_waypoints_enu_m.end(),
        seg.coarse_waypoints_enu_m.begin(),
        seg.coarse_waypoints_enu_m.end());
    out.samples.insert(out.samples.end(), seg.samples.begin(), seg.samples.end());
    for (std::size_t kfi : seg.keyframe_sample_indices) {
      out.keyframe_sample_indices.push_back(base_idx + kfi);
    }
  };

  const double t_after_p0 = out.samples.back().t_s + dt;
  const Eigen::Vector3d pos_after_p0 = out.samples.back().p_enu_body_m;
  append_stage_with_hover_slew(
      plan_phase1_overhead_scout(geofence, z_scout, t_after_p0, pos_after_p0, cfg),
      "overhead_scout");

  const double t_after_p1 = out.samples.back().t_s + dt;
  const Eigen::Vector3d pos_after_p1 = out.samples.back().p_enu_body_m;
  CarvingEnvironmentCallbacks empty_env{};
  PlannedMappingMission p2 = plan_phase2_carved_oblique(
      geofence,
      t_after_p1,
      pos_after_p1,
      optional_carve_env ? *optional_carve_env : empty_env,
      cfg);
  const auto p2_carved = p2.carved_or_rerouted_waypoints;
  const auto p2_skipped = p2.skipped_blocked_waypoints;
  const auto p2_warn = p2.coverage_warnings;
  append_stage_with_hover_slew(std::move(p2), "mapping_pass");
  out.carved_or_rerouted_waypoints = p2_carved;
  out.skipped_blocked_waypoints = p2_skipped;
  out.coverage_warnings = p2_warn;

  out.resolved_scout_alt_m = z_scout;
  finalize_mission_metrics(geofence, cfg, &out);
  return out;
}

FrustumCoverageReport MappingFlightPlanner::evaluate_surface_coverage(
    const PlannedMappingMission& mission,
    const KannalaBrandtIntrinsics& intr,
    const std::vector<Eigen::Vector3d>& surface_points_enu,
    const std::vector<Eigen::Vector3d>& surface_normals_enu,
    const std::vector<bool>& is_vertical_obstacle,
    double max_slant_range_m) {
  FrustumCoverageReport rep{};
  const std::size_t n_pts = surface_points_enu.size();
  if (n_pts == 0u || surface_normals_enu.size() != n_pts ||
      is_vertical_obstacle.size() != n_pts) {
    return rep;
  }
  rep.total_test_points = n_pts;

  std::size_t vert_total = 0;
  std::size_t vert_cov = 0;
  std::size_t gnd_total = 0;
  std::size_t gnd_cov = 0;
  std::size_t sum_obs = 0;

  const double border_px = 14.0;
  const double w_max = static_cast<double>(intr.width) - border_px;
  const double h_max = static_cast<double>(intr.height) - border_px;

  std::vector<Sophus::SE3d> kf_T_cw;
  std::vector<Eigen::Vector3d> kf_centers;
  kf_T_cw.reserve(mission.keyframe_sample_indices.size());
  kf_centers.reserve(mission.keyframe_sample_indices.size());
  for (std::size_t idx : mission.keyframe_sample_indices) {
    if (idx >= mission.samples.size()) continue;
    kf_T_cw.push_back(mission.samples[idx].T_world_cam.inverse());
    kf_centers.push_back(mission.samples[idx].T_world_cam.translation());
  }

  for (std::size_t i = 0; i < n_pts; ++i) {
    const Eigen::Vector3d& p_w = surface_points_enu[i];
    const Eigen::Vector3d& n_w = surface_normals_enu[i];
    const bool is_vert = is_vertical_obstacle[i];
    if (is_vert) {
      ++vert_total;
    } else {
      ++gnd_total;
    }

    std::size_t obs = 0;
    for (std::size_t k = 0; k < kf_T_cw.size(); ++k) {
      const Eigen::Vector3d to_cam = kf_centers[k] - p_w;
      const double dist = to_cam.norm();
      if (dist < 1.2 || dist > max_slant_range_m) continue;
      if (n_w.dot(to_cam / dist) < 0.28) continue;

      const Eigen::Vector3d p_rdf = kf_T_cw[k] * p_w;
      if (p_rdf.z() <= 0.35) continue;
      const auto uv_opt = project_rdf_to_pixel(intr, p_rdf);
      if (!uv_opt.has_value()) continue;
      if (uv_opt->x() >= border_px && uv_opt->x() <= w_max && uv_opt->y() >= border_px &&
          uv_opt->y() <= h_max) {
        ++obs;
      }
    }

    sum_obs += obs;
    if (obs >= 3u) {
      ++rep.covered_ge_3_views;
      if (is_vert) {
        ++vert_cov;
      } else {
        ++gnd_cov;
      }
    }
  }

  rep.multi_view_coverage_pct =
      100.0 * static_cast<double>(rep.covered_ge_3_views) / static_cast<double>(n_pts);
  rep.vertical_facade_coverage_pct =
      (vert_total > 0u) ? (100.0 * static_cast<double>(vert_cov) / static_cast<double>(vert_total))
                        : 100.0;
  rep.ground_coverage_pct =
      (gnd_total > 0u) ? (100.0 * static_cast<double>(gnd_cov) / static_cast<double>(gnd_total))
                       : 100.0;
  rep.mean_observations_per_point =
      static_cast<double>(sum_obs) / static_cast<double>(n_pts);
  return rep;
}

}  // namespace ar_fpv::mapping
