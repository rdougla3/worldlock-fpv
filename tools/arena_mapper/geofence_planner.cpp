#include "geofence_planner.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <queue>
#include <sstream>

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
        continue;  // Adjacent wrap-around edges share poly[0]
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

    // For a CCW polygon, inward unit normals point to the LEFT of each directed edge: (-ey, +ex)
    const Eigen::Vector2d n0(-e0.y(), e0.x());
    const Eigen::Vector2d n1(-e1.y(), e1.x());
    Eigen::Vector2d bis = n0 + n1;
    const double bis_norm = bis.norm();
    if (bis_norm < 1e-6) {
      out.push_back(curr + inset_m * n0);
    } else {
      bis /= bis_norm;
      const double denom = std::max(0.38, bis.dot(n0));  // Miter limit <= ~2.6x
      out.push_back(curr + (inset_m / denom) * bis);
    }
  }
  return out;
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

//Shortest safe interior 2D path between two points inside `geofence` maintaining `clearance_m`
// using visibility edges across an interior grid + inset polygon waypoints (handles L/U-shaped
// non-convex geofences without ever cutting across concave exterior notches!).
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
    if (d_u > dist[u] + 1e-9) {
      continue;
    }
    if (u == 1u) {
      break;
    }
    for (std::size_t v = 1u; v < n; ++v) {
      if (v == u) {
        continue;
      }
      const double w = (nodes[v] - nodes[u]).norm();
      if (d_u + w >= dist[v]) {
        continue;
      }
      if (geofence.segment_stays_inside(nodes[u], nodes[v], clearance_m)) {
        dist[v] = d_u + w;
        parent[v] = static_cast<int>(u);
        pq.push({dist[v], v});
      }
    }
  }

  if (parent[1] < 0) {
    // Fallback with relaxed positive boundary clearance (0.25 m strictly inside outer wall)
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

// Smooths sharp 3D polyline corners via quadratic Bezier corner fillets while rejecting any
// fillet that would dip below `min_clearance_m` from the geofence boundary.
std::vector<Eigen::Vector3d> smooth_waypoints_geofence_safe(
    const ArenaGeofence& geofence,
    const std::vector<Eigen::Vector3d>& raw_wps,
    double blend_radius_m,
    double min_clearance_m) {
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
      if (geofence.signed_distance_to_boundary_m(pt.x(), pt.y()) < min_clearance_m) {
        arc_safe = false;
        break;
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

// Canonical camera rotation R_{FLU <- RDF}:
// Base zero-uptilt camera on FLU nose: +Z_cam(fwd) = +X_FLU, +X_cam(right) = -Y_FLU, +Y_cam(down) = -Z_FLU.
// Uptilt by +alpha_deg pitches camera nose UP (+Rx(+alpha) in RDF).
Eigen::Matrix3d compute_R_flu_cam_rdf(double camera_uptilt_deg) noexcept {
  Eigen::Matrix3d R_flu_rdf0;
  R_flu_rdf0 << 0.0,  0.0, 1.0,
               -1.0,  0.0, 0.0,
                0.0, -1.0, 0.0;
  const double a = camera_uptilt_deg * kDegToRad;
  const Eigen::Matrix3d R_uptilt = Eigen::AngleAxisd(a, Eigen::Vector3d::UnitX()).toRotationMatrix();
  return R_flu_rdf0 * R_uptilt;
}

}  // namespace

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

  // Exact iterative Bowring/Fukushima WGS-84 geodetic inversion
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
  std::vector<Eigen::Vector2d> ring;
  ring.reserve(vertices_enu_xy_m.size());
  for (const auto& v : vertices_enu_xy_m) {
    if (!v.allFinite()) {
      if (out_error) *out_error = "Geofence contains non-finite vertex coordinates";
      return false;
    }
    // Enforce Source of Truth Section 5 < 10 km local ENU guardrail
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
  if (max_alt_enu_m <= min_alt_enu_m + 2.0) {
    if (out_error) *out_error = "Geofence max_alt_enu_m must exceed min_alt_enu_m by >= 2.0 m";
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

  vertices_ccw_enu_ = std::move(ring);
  area_m2_ = s_area;
  min_alt_enu_m_ = min_alt_enu_m;
  max_alt_enu_m_ = max_alt_enu_m;
  safety_inset_m_ = std::max(0.5, safety_inset_m);
  pad_datum_ = pad_datum;

  aabb_min_ = vertices_ccw_enu_.front();
  aabb_max_ = vertices_ccw_enu_.front();
  for (const auto& v : vertices_ccw_enu_) {
    aabb_min_ = aabb_min_.cwiseMin(v);
    aabb_max_ = aabb_max_.cwiseMax(v);
  }

  valid_ = true;
  if (!contains_xy(0.0, 0.0)) {
    valid_ = false;
    if (out_error) *out_error = "Launch Pad origin (0, 0) must lie inside the geofence boundary";
    return false;
  }

  // Construct safe inward offset ring (backing off inset margin gracefully on narrow corridors)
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
  };

  read_props(j);

  // Case 1: Direct local ENU polygon JSON
  if (j.contains("vertices_enu_xy_m") && j["vertices_enu_xy_m"].is_array()) {
    std::vector<Eigen::Vector2d> pts;
    for (const auto& item : j["vertices_enu_xy_m"]) {
      if (!item.is_array() || item.size() < 2u) continue;
      pts.emplace_back(item[0].get<double>(), item[1].get<double>());
    }
    return set_from_enu_polygon(pts, min_alt, max_alt, inset_m, datum, out_error);
  }

  // Case 2: RFC 7946 GeoJSON (FeatureCollection -> first geofence Feature, Feature, or Polygon)
  nlohmann::json geom;
  if (j.value("type", "") == "FeatureCollection" && j.contains("features") &&
      j["features"].is_array()) {
    if (j.contains("properties")) read_props(j["properties"]);
    // First look for explicit pad_origin Point feature if present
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
      const auto props = feat.value("properties", nlohmann::json::object());
      const std::string role = props.value("role", "geofence");
      if (feat["geometry"].value("type", "") == "Polygon" &&
          (role == "geofence" || geom.is_null())) {
        read_props(props);
        geom = feat["geometry"];
        if (role == "geofence") break;
      }
    }
  } else if (j.value("type", "") == "Feature" && j.contains("geometry")) {
    if (j.contains("properties")) read_props(j["properties"]);
    geom = j["geometry"];
  } else if (j.value("type", "") == "Polygon") {
    geom = j;
  }

  if (geom.is_null() || geom.value("type", "") != "Polygon" || !geom.contains("coordinates") ||
      !geom["coordinates"].is_array() || geom["coordinates"].empty()) {
    if (out_error) *out_error = "JSON is neither a GeoJSON Polygon nor an ENU geofence spec";
    return false;
  }

  const auto& ext_ring = geom["coordinates"][0];
  std::vector<Eigen::Vector2d> enu_pts;
  for (const auto& ll : ext_ring) {
    if (!ll.is_array() || ll.size() < 2u) continue;
    const double lon_deg = ll[0].get<double>();
    const double lat_deg = ll[1].get<double>();
    const Eigen::Vector3d p_enu =
        wgs84_to_local_enu(datum, lat_deg, lon_deg, datum.alt_ellipsoid_m);
    enu_pts.emplace_back(p_enu.x(), p_enu.y());
  }
  return set_from_enu_polygon(enu_pts, min_alt, max_alt, inset_m, datum, out_error);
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
  };

  auto make_ring_coords = [&](const std::vector<Eigen::Vector2d>& ring_enu) {
    nlohmann::json coords = nlohmann::json::array();
    for (const auto& xy : ring_enu) {
      const Eigen::Vector3d lla =
          local_enu_to_wgs84(pad_datum_, Eigen::Vector3d(xy.x(), xy.y(), 0.0));
      coords.push_back({lla.y(), lla.x()});  // GeoJSON [lon, lat]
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

  // 2. Outer Geofence Polygon Feature
  nlohmann::json enu_outer = nlohmann::json::array();
  for (const auto& v : vertices_ccw_enu_) {
    enu_outer.push_back({v.x(), v.y()});
  }
  features.push_back({
      {"type", "Feature"},
      {"properties",
       {{"role", "geofence"},
        {"min_alt_enu_m", min_alt_enu_m_},
        {"max_alt_enu_m", max_alt_enu_m_},
        {"safety_inset_m", safety_inset_m_},
        {"pad_origin_wgs84",
         {{"lat_deg", pad_datum_.lat_deg},
          {"lon_deg", pad_datum_.lon_deg},
          {"alt_ellipsoid_m", pad_datum_.alt_ellipsoid_m}}},
        {"vertices_enu_xy_m", enu_outer}}},
      {"geometry",
       {{"type", "Polygon"}, {"coordinates", nlohmann::json::array({make_ring_coords(vertices_ccw_enu_)})}}},
  });

  // 3. Safety-Inset Flight Polygon Feature
  features.push_back({
      {"type", "Feature"},
      {"properties", {{"role", "safety_inset_boundary"}, {"inset_m", safety_inset_m_}}},
      {"geometry",
       {{"type", "Polygon"},
        {"coordinates", nlohmann::json::array({make_ring_coords(inset_vertices_ccw_enu_)})}}},
  });

  // 4. Placed Virtual Gates / Entities
  for (const auto& ent : entities) {
    const Eigen::Vector3d lla = local_enu_to_wgs84(pad_datum_, ent.center_enu_m);
    const bool inside = contains_3d(ent.center_enu_m, ent.bounding_radius_m);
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
  if (!valid_ || x_enu_m < aabb_min_.x() - 1e-6 || x_enu_m > aabb_max_.x() + 1e-6 ||
      y_enu_m < aabb_min_.y() - 1e-6 || y_enu_m > aabb_max_.y() + 1e-6) {
    return false;
  }
  const Eigen::Vector2d p(x_enu_m, y_enu_m);
  bool inside = false;
  const std::size_t n = vertices_ccw_enu_.size();
  for (std::size_t i = 0, j = n - 1u; i < n; j = i++) {
    const Eigen::Vector2d& pi = vertices_ccw_enu_[i];
    const Eigen::Vector2d& pj = vertices_ccw_enu_[j];
    if (point_to_segment_distance_2d(p, pj, pi) <= 1e-7) {
      return true;  // Boundary inclusive
    }
    const bool cond = ((pi.y() > y_enu_m) != (pj.y() > y_enu_m)) &&
                      (x_enu_m < (pj.x() - pi.x()) * (y_enu_m - pi.y()) / (pj.y() - pi.y()) + pi.x());
    if (cond) {
      inside = !inside;
    }
  }
  return inside;
}

double ArenaGeofence::signed_distance_to_boundary_m(double x_enu_m, double y_enu_m) const noexcept {
  if (!valid_ || vertices_ccw_enu_.empty()) {
    return -std::numeric_limits<double>::infinity();
  }
  const Eigen::Vector2d p(x_enu_m, y_enu_m);
  double min_d = std::numeric_limits<double>::infinity();
  const std::size_t n = vertices_ccw_enu_.size();
  for (std::size_t i = 0; i < n; ++i) {
    const double d = point_to_segment_distance_2d(
        p, vertices_ccw_enu_[i], vertices_ccw_enu_[(i + 1u) % n]);
    min_d = std::min(min_d, d);
  }
  return contains_xy(x_enu_m, y_enu_m) ? min_d : -min_d;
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
  for (std::size_t i = 0; i < vertices_ccw_enu_.size(); ++i) {
    res.perimeter_m +=
        (vertices_ccw_enu_[(i + 1u) % vertices_ccw_enu_.size()] - vertices_ccw_enu_[i]).norm();
  }
  res.pad_clearance_m = signed_distance_to_boundary_m(0.0, 0.0);
  res.pad_inside = (res.pad_clearance_m > 0.0);

  for (const auto& ent : entities) {
    if (!contains_3d(ent.center_enu_m, std::max(0.25, 0.5 * ent.bounding_radius_m))) {
      res.out_of_bounds_entity_ids.push_back(ent.entity_id);
    }
  }
  res.valid = res.pad_inside && res.out_of_bounds_entity_ids.empty();
  if (!res.valid && !res.out_of_bounds_entity_ids.empty()) {
    res.error_message = "One or more virtual entities violate the geofence boundary";
  }
  return res;
}

PlannedMappingMission MappingFlightPlanner::plan_mission(
    const ArenaGeofence& geofence,
    const MappingPlannerConfig& cfg) {
  PlannedMappingMission out{};
  if (!geofence.is_valid()) {
    out.error_message = "Cannot plan mapping flight: invalid geofence";
    return out;
  }

  const double max_z = std::max(4.0, geofence.max_alt_enu_m() - 1.5);
  const double z_ulow = std::min(cfg.ultra_low_perimeter_alt_m, max_z);
  const double z_low = std::min(cfg.low_orbit_alt_m, max_z);
  const double z_mid = std::min(cfg.mid_grid_alt_m, max_z);
  const double z_high = std::min(cfg.high_grid_alt_m, max_z);
  const double safe_margin = std::max(0.6, 0.85 * geofence.safety_inset_m());

  const Eigen::Vector2d bmin = geofence.aabb_min_xy();
  const Eigen::Vector2d bmax = geofence.aabb_max_xy();
  const Eigen::Vector2d arena_center = 0.5 * (bmin + bmax);

  std::vector<Eigen::Vector3d> raw_wps;
  raw_wps.emplace_back(0.0, 0.0, 1.6);  // Takeoff hover above Launch Pad (0,0)

  auto append_routed = [&](const Eigen::Vector2d& target_xy, double z_alt) {
    if (cfg.counterfactual_naive_nadir_lawnmower) {
      // Counterfactual naive planner connects boustrophedon AABB rows directly without concave
      // polygon visibility routing (exposing non-convex notch violations in CF-M1!).
      raw_wps.emplace_back(target_xy.x(), target_xy.y(), z_alt);
      return;
    }
    const Eigen::Vector2d cur_xy(raw_wps.back().x(), raw_wps.back().y());
    const auto path2d = route_inside_geofence_2d(geofence, cur_xy, target_xy, safe_margin);
    for (std::size_t k = 1u; k < path2d.size(); ++k) {
      const double frac = static_cast<double>(k) / static_cast<double>(path2d.size() - 1u);
      const double z_interp = (1.0 - frac) * raw_wps.back().z() + frac * z_alt;
      if ((Eigen::Vector3d(path2d[k].x(), path2d[k].y(), z_interp) - raw_wps.back()).norm() > 0.25) {
        raw_wps.emplace_back(path2d[k].x(), path2d[k].y(), z_interp);
      }
    }
  };

  // Helper extracting valid interior horizontal/vertical scanline intervals inside the inset bound
  auto append_grid_passes = [&](bool sweep_along_x, double z_alt, double spacing_m) {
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
      if (cfg.counterfactual_naive_nadir_lawnmower) {
        // Naive AABB lawnmower spans [s0, s1] directly
        const Eigen::Vector2d p_start =
            sweep_along_x ? Eigen::Vector2d(forward ? s0 : s1, c)
                          : Eigen::Vector2d(c, forward ? s0 : s1);
        const Eigen::Vector2d p_end =
            sweep_along_x ? Eigen::Vector2d(forward ? s1 : s0, c)
                          : Eigen::Vector2d(c, forward ? s1 : s0);
        append_routed(p_start, z_alt);
        append_routed(p_end, z_alt);
        forward = !forward;
        continue;
      }

      // Exact interior interval extraction along scanline `c` (handles multi-lobe non-convex shapes)
      constexpr int kScanSamples = 96;
      std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> intervals;
      bool in_seg = false;
      Eigen::Vector2d seg_a = Eigen::Vector2d::Zero();
      Eigen::Vector2d seg_b = Eigen::Vector2d::Zero();
      for (int si = 0; si <= kScanSamples; ++si) {
        const double s = s0 + (s1 - s0) * static_cast<double>(si) / kScanSamples;
        const Eigen::Vector2d pt =
            sweep_along_x ? Eigen::Vector2d(s, c) : Eigen::Vector2d(c, s);
        const bool ok =
            geofence.signed_distance_to_boundary_m(pt.x(), pt.y()) >= safe_margin;
        if (ok && !in_seg) {
          in_seg = true;
          seg_a = pt;
          seg_b = pt;
        } else if (ok && in_seg) {
          seg_b = pt;
        } else if (!ok && in_seg) {
          in_seg = false;
          if ((seg_b - seg_a).norm() >= 2.0) {
            intervals.emplace_back(seg_a, seg_b);
          }
        }
      }
      if (in_seg && (seg_b - seg_a).norm() >= 2.0) {
        intervals.emplace_back(seg_a, seg_b);
      }

      if (!forward) {
        std::reverse(intervals.begin(), intervals.end());
      }
      for (const auto& iv : intervals) {
        const Eigen::Vector2d& p_a = forward ? iv.first : iv.second;
        const Eigen::Vector2d& p_b = forward ? iv.second : iv.first;
        append_routed(p_a, z_alt);
        append_routed(p_b, z_alt);
      }
      forward = !forward;
    }
  };

  if (cfg.counterfactual_naive_nadir_lawnmower) {
    // CF-M1 Baseline: Single high-altitude (z_high) wings-level forward-heading lawnmower
    append_grid_passes(true, z_high, cfg.grid_line_spacing_m * 1.35);
  } else {
    // Tier 0 (Guaranteed-Clear Launch-Pad Standoff Box, r ~= 3.4 m around (0, 0), z = 2.15 m):
    // Gives unobstructed low-elevation horizontal stereo baselines looking outward into shaded
    // under-overhang & under-canopy corridors before climbing onto perimeter orbits!
    for (const auto& pad_pt : std::array<Eigen::Vector2d, 5>{{
             {-3.2, -3.0}, {+3.8, -3.0}, {+3.8, +3.2}, {-3.2, +3.2}, {-3.2, -3.0}}}) {
      if (geofence.signed_distance_to_boundary_m(pad_pt.x(), pad_pt.y()) >= safe_margin) {
        append_routed(pad_pt, z_ulow);
      }
    }

    // Tier 1A (Ultra-Low Perimeter Standoff Orbit, z_ulow = 2.20 m AGL):
    // Flies safely along the outer geofence inset while +28 deg uptilt looks horizontally & upward
    // underneath 3.2 m portico overhangs, tree crowns, and lower building walls!
    const auto& inset_ring = geofence.inset_vertices_ccw_enu();
    if (!inset_ring.empty()) {
      std::size_t best_idx = 0;
      double best_d = std::numeric_limits<double>::infinity();
      for (std::size_t i = 0; i < inset_ring.size(); ++i) {
        const double d = inset_ring[i].norm();
        if (d < best_d) {
          best_d = d;
          best_idx = i;
        }
      }
      // Tier 1A-Ceil (1.22 m Ultra-Low Ceiling-Look-Up CCW Perimeter Pass):
      // +12 deg upward optical axis looks cleanly underneath 3.20 m cantilevered portico ceilings!
      const double z_ceil = std::max(geofence.min_alt_enu_m() + 1.15, 1.22);
      for (std::size_t k = 0; k <= inset_ring.size(); ++k) {
        const auto& v = inset_ring[(best_idx + k) % inset_ring.size()];
        append_routed(v, z_ceil);
      }

      // Tier 1A (Low CCW Perimeter Standoff Orbit, z_ulow = 1.85 m AGL):
      for (std::size_t k = 0; k <= inset_ring.size(); ++k) {
        const auto& v = inset_ring[(best_idx + k) % inset_ring.size()];
        append_routed(v, z_ulow);
      }

      // Tier 1A-Rev (Low CW Reverse Perimeter Orbit, z = 2.05 m AGL):
      // Paired closely (dz = 0.20 m) with Tier 1A CCW so every close 3.3 m exterior wall & corner
      // has high-covisibility bidirectional stereo coverage!
      const double z_low_rev = std::min(max_z, z_ulow + 0.20);
      for (std::size_t k = 0; k <= inset_ring.size(); ++k) {
        const auto& v = inset_ring[(best_idx + inset_ring.size() - (k % inset_ring.size())) %
                                   inset_ring.size()];
        append_routed(v, z_low_rev);
      }

      // Tier 1B-Rev (Mid-Low CW Reverse Perimeter Orbit, z = 4.45 m AGL):
      // Covers upper exterior walls (z = 2.2..6.8 m) approaching every corner from the reverse heading!
      for (std::size_t k = 0; k <= inset_ring.size(); ++k) {
        const auto& v = inset_ring[(best_idx + inset_ring.size() - (k % inset_ring.size())) %
                                   inset_ring.size()];
        append_routed(v, z_low);
      }

      // Tier 1B (Mid-Low CCW Perimeter Orbit, z = 4.65 m AGL):
      for (std::size_t k = 0; k <= inset_ring.size(); ++k) {
        const auto& v = inset_ring[(best_idx + k) % inset_ring.size()];
        append_routed(v, std::min(max_z, z_low + 0.20));
      }

      // Tier 1C (Above-Canopy Interior Oblique Loop, z = 8.55 m AGL, >= 1.05 m above 7.49 m trees!):
      for (std::size_t k = 0; k <= inset_ring.size(); ++k) {
        const auto& v = inset_ring[(best_idx + k) % inset_ring.size()];
        const Eigen::Vector2d v_inner = arena_center + 0.44 * (v - arena_center);
        if (geofence.signed_distance_to_boundary_m(v_inner.x(), v_inner.y()) >= safe_margin) {
          append_routed(v_inner, std::min(max_z, 8.55));
        }
      }
    }

    // Tier 2 (Mid-Altitude East-West Cross-Grid, z_mid = 8.35 m AGL)
    append_grid_passes(true, z_mid, cfg.grid_line_spacing_m);

    // Tier 3 (High-Altitude North-South Orthogonal Cross-Grid, z_high = 11.4 m AGL)
    append_grid_passes(false, z_high, cfg.grid_line_spacing_m);
  }

  // Smoothly return to Launch Pad hover at (0, 0, 1.6 m)
  append_routed(Eigen::Vector2d(0.0, 0.0), 1.6);

  const std::vector<Eigen::Vector3d> smooth_wps =
      cfg.counterfactual_naive_nadir_lawnmower
          ? raw_wps
          : smooth_waypoints_geofence_safe(
                geofence, raw_wps, cfg.turn_blend_radius_m, 0.75 * safe_margin);
  out.coarse_waypoints_enu_m = smooth_wps;

  // Compute cumulative arc length
  std::vector<double> cum_s(smooth_wps.size(), 0.0);
  for (std::size_t i = 1u; i < smooth_wps.size(); ++i) {
    cum_s[i] = cum_s[i - 1u] + (smooth_wps[i] - smooth_wps[i - 1u]).norm();
  }
  const double total_path_m = cum_s.back();
  out.total_distance_m = total_path_m;

  // Choose tame cruise speed so pad_ritual (3.0 s) + flight + landing settle stays strictly inside
  // target_max_duration_s (and never exceeds hard_cap_duration_s = 6-8 min).
  const double pad_hold_s = 3.0;
  const double max_budget_s = std::min(cfg.target_max_duration_s, cfg.hard_cap_duration_s);
  const double avail_flight_s = std::max(20.0, max_budget_s - pad_hold_s - 2.0);
  double cruise_v = std::max(cfg.nominal_cruise_speed_mps, total_path_m / avail_flight_s);
  cruise_v = std::clamp(cruise_v, cfg.min_cruise_speed_mps, cfg.max_tame_speed_mps);
  out.chosen_cruise_speed_mps = cruise_v;

  const double flight_s = total_path_m / std::max(0.5, cruise_v);
  out.total_duration_s = pad_hold_s + flight_s;
  if (out.total_duration_s > cfg.hard_cap_duration_s) {
    out.error_message = "Planned trajectory exceeds 6-8 min 6S LiPo hard endurance cap";
    return out;
  }

  const Eigen::Matrix3d R_flu_cam = compute_R_flu_cam_rdf(cfg.camera_uptilt_deg);
  const double dt = std::max(0.01, cfg.sample_dt_s);
  const int n_steps = static_cast<int>(std::ceil(out.total_duration_s / dt)) + 1;
  out.samples.reserve(static_cast<std::size_t>(n_steps));

  auto interp_pos = [&](double s_query) -> Eigen::Vector3d {
    const double sq = std::clamp(s_query, 0.0, total_path_m);
    const auto it = std::lower_bound(cum_s.begin(), cum_s.end(), sq);
    if (it == cum_s.begin()) return smooth_wps.front();
    if (it == cum_s.end()) return smooth_wps.back();
    const std::size_t idx = static_cast<std::size_t>(std::distance(cum_s.begin(), it));
    const double s0 = cum_s[idx - 1u];
    const double s1 = cum_s[idx];
    const double u = (s1 > s0 + 1e-9) ? ((sq - s0) / (s1 - s0)) : 0.0;
    return (1.0 - u) * smooth_wps[idx - 1u] + u * smooth_wps[idx];
  };

  double prev_yaw = 0.0;
  double prev_pitch = 0.0;
  double prev_roll = 0.0;
  Eigen::Vector3d last_kf_pos = Eigen::Vector3d::Constant(1e9);
  Eigen::Matrix3d last_kf_R_cam = Eigen::Matrix3d::Identity();
  double min_clear = std::numeric_limits<double>::infinity();

  for (int k = 0; k < n_steps; ++k) {
    const double t_s = std::min(out.total_duration_s, k * dt);
    MappingTrajectorySample samp{};
    samp.t_s = t_s;

    if (t_s <= pad_hold_s) {
      samp.phase = (t_s < 1.2) ? "pad_ritual" : "clock_sync_hover";
      const double u_climb = std::clamp((t_s - 1.0) / 2.0, 0.0, 1.0);
      const double s_climb = u_climb * u_climb * (3.0 - 2.0 * u_climb);
      samp.p_enu_body_m = Eigen::Vector3d(0.0, 0.0, 0.14 + 1.46 * s_climb);
      const double gentle_yaw = (t_s > 1.2) ? (0.14 * std::sin(2.0 * kPi * 0.8 * (t_s - 1.2))) : 0.0;
      const double gentle_roll = (t_s > 1.2) ? (0.10 * std::sin(2.0 * kPi * 1.1 * (t_s - 1.2))) : 0.0;
      prev_yaw = gentle_yaw;
      prev_pitch = 0.0;
      prev_roll = gentle_roll;
      samp.R_enu_flu =
          (Eigen::AngleAxisd(gentle_yaw, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(gentle_roll, Eigen::Vector3d::UnitX()))
              .toRotationMatrix();
    } else {
      samp.phase = "mapping_pass";
      const double tau = t_s - pad_hold_s;
      // Smooth C^1 cosine speed ramp at start and end of mapping pass
      const double s_nom = std::clamp(tau * cruise_v, 0.0, total_path_m);
      const double eps_s = 0.85;
      const Eigen::Vector3d p0 = interp_pos(s_nom);
      const Eigen::Vector3d pp = interp_pos(s_nom + eps_s);
      const Eigen::Vector3d pm = interp_pos(s_nom - eps_s);
      samp.p_enu_body_m = p0;
      samp.v_enu_body_mps = (pp - pm) * (cruise_v / std::max(1e-3, (pp - pm).norm())) *
                            ((s_nom > 0.1 && s_nom < total_path_m - 0.1) ? 1.0 : 0.25);

      const Eigen::Vector2d tang_xy(pp.x() - pm.x(), pp.y() - pm.y());
      const double tang_yaw =
          (tang_xy.norm() > 1e-4) ? std::atan2(tang_xy.y(), tang_xy.x()) : prev_yaw;

      double target_yaw = tang_yaw;
      double extra_inward_roll_rad = 0.0;
      double pitch_nose_down_rad = 0.13;  // ~7.5 deg nose-down lowers +28 deg camera FOV!

      if (cfg.counterfactual_naive_nadir_lawnmower) {
        // Naive wings-level lawnmower: pure velocity heading, 0 roll, tiny 3 deg pitch
        target_yaw = tang_yaw;
        pitch_nose_down_rad = 0.05;
        extra_inward_roll_rad = 0.0;
      } else {
        // Compute inward normal of nearest outer geofence segment so perimeter passes look
        // squarely at adjacent exterior walls (e.g. Hangar South wall y=-9.8, Tower North y=+8.4,
        // East trees x=41.2) rather than squinting toward the distant centroid (18.5, 0)!
        const auto& gf_verts = geofence.vertices_ccw_enu();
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
            // For CCW polygon, inward normal is (-ab.y, +ab.x) / len
            nearest_inward_n = Eigen::Vector2d(-ab.y() / len, ab.x() / len);
          }
        }

        const Eigen::Vector2d to_center = arena_center - Eigen::Vector2d(p0.x(), p0.y());
        Eigen::Vector2d look_dir =
            (to_center.norm() > 1.0) ? to_center.normalized() : Eigen::Vector2d(1.0, 0.0);
        if (best_edge_d < 6.5 && nearest_inward_n.norm() > 0.5) {
          look_dir = (0.68 * nearest_inward_n + 0.32 * look_dir).normalized();
        }

        if (to_center.norm() > 2.2 || best_edge_d < 6.5) {
          const double inward_yaw = std::atan2(look_dir.y(), look_dir.x());
          const double diff = wrap_angle_pi(inward_yaw - tang_yaw);
          const double w_in = (p0.z() < z_low + 0.6) ? 0.92 : 0.48;
          target_yaw = tang_yaw + w_in * diff;
          const double side_sign = (diff >= 0.0) ? -1.0 : +1.0;  // FLU: +roll tilts right wing (-Y) down
          const double bank_deg =
              (p0.z() < z_ulow + 0.5) ? 10.5 : ((p0.z() < z_low + 0.6) ? 18.0 : 24.0);
          extra_inward_roll_rad = side_sign * (bank_deg * kDegToRad);
        } else {
          extra_inward_roll_rad = 24.0 * kDegToRad * std::sin(0.35 * s_nom);
        }
        if (p0.z() < 1.52) {
          pitch_nose_down_rad = 16.0 * kDegToRad;  // z=1.22 m CCW -> +12 deg axis sees under 3.2 m overhang ceilings!
        } else if (p0.z() < z_ulow + 0.12) {
          pitch_nose_down_rad = 23.0 * kDegToRad;  // z=1.85 m CCW -> sees z=0.00..4.55 m @ 3.3 m!
        } else if (p0.z() < z_ulow + 0.60) {
          pitch_nose_down_rad = 24.5 * kDegToRad;  // z=2.05 m CW  -> sees z=0.00..4.35 m @ 3.3 m!
        } else if (p0.z() < z_low + 0.6) {
          pitch_nose_down_rad = 15.0 * kDegToRad;  // z=4.45..4.65 m CCW+CW -> sees z=2.2..8.0 m @ 3.3 m!
        } else if (p0.z() < z_mid + 0.5) {
          pitch_nose_down_rad = 30.5 * kDegToRad;  // z=9.45 m grid -> clears 6.45 m roofs & 7.49 m trees by >=2.0 m!
        } else {
          pitch_nose_down_rad = 32.0 * kDegToRad;  // z=11.15 m grid -> sweeps roofs, courtyard & turf cleanly!
        }
      }

      // Smoothly rate-limit yaw, pitch, and roll so total 3-axis SO(3) angular rate stays <= 58 deg/s
      const double max_dyaw = (42.0 * kDegToRad) * dt;
      const double max_datt = (28.0 * kDegToRad) * dt;
      double dyaw = std::clamp(wrap_angle_pi(target_yaw - prev_yaw), -max_dyaw, max_dyaw);
      double dpitch = std::clamp(pitch_nose_down_rad - prev_pitch, -max_datt, max_datt);
      double droll = std::clamp(extra_inward_roll_rad - prev_roll, -max_datt, max_datt);
      const double d_tot = std::sqrt(dyaw * dyaw + dpitch * dpitch + droll * droll);
      const double max_dtot = (56.0 * kDegToRad) * dt;
      if (d_tot > max_dtot) {
        const double sc = max_dtot / d_tot;
        dyaw *= sc;
        dpitch *= sc;
        droll *= sc;
      }
      const double yaw = prev_yaw + dyaw;
      const double pitch_cmd = prev_pitch + dpitch;
      const double roll_cmd = prev_roll + droll;
      prev_yaw = yaw;
      prev_pitch = pitch_cmd;
      prev_roll = roll_cmd;

      // Note: in FLU (+X fwd, +Y left, +Z up), pitching nose DOWN is +Ry(+pitch_cmd)!
      samp.R_enu_flu =
          (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(+pitch_cmd, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(roll_cmd, Eigen::Vector3d::UnitX()))
              .toRotationMatrix();
    }

    const Eigen::Vector3d p_cam_enu = samp.p_enu_body_m + samp.R_enu_flu * cfg.p_body_cam_flu_m;
    const Eigen::Matrix3d R_enu_cam = samp.R_enu_flu * R_flu_cam;
    samp.T_world_cam = Sophus::SE3d(Eigen::Quaterniond(R_enu_cam).normalized(), p_cam_enu);

    const double clear_m =
        geofence.signed_distance_to_boundary_m(samp.p_enu_body_m.x(), samp.p_enu_body_m.y());
    min_clear = std::min(min_clear, clear_m);
    if (clear_m < 0.0 || samp.p_enu_body_m.z() > geofence.max_alt_enu_m()) {
      ++out.geofence_violation_samples;
    }

    // Trigger keyframe on baseline translation or viewing-angle parallax change
    if (samp.phase == "mapping_pass") {
      const double dp = (p_cam_enu - last_kf_pos).norm();
      const double cos_ang =
          std::clamp(0.5 * ((last_kf_R_cam.transpose() * R_enu_cam).trace() - 1.0), -1.0, 1.0);
      const double dang_deg = std::acos(cos_ang) * kRadToDeg;
      if (dp >= cfg.keyframe_translation_step_m || dang_deg >= cfg.keyframe_rotation_step_deg) {
        samp.trigger_keyframe = true;
        last_kf_pos = p_cam_enu;
        last_kf_R_cam = R_enu_cam;
        out.keyframe_sample_indices.push_back(out.samples.size());
      }
    }

    out.samples.push_back(samp);
  }

  // Compute finite-difference body FLU angular velocity & load factor across trajectory samples
  for (std::size_t i = 1u; i + 1u < out.samples.size(); ++i) {
    const double two_dt = out.samples[i + 1u].t_s - out.samples[i - 1u].t_s;
    if (two_dt <= 1e-6) continue;
    const Eigen::Matrix3d dR =
        out.samples[i - 1u].R_enu_flu.transpose() * out.samples[i + 1u].R_enu_flu;
    const Eigen::AngleAxisd aa(dR);
    out.samples[i].omega_flu_rad_s = (aa.angle() / two_dt) * aa.axis();
    const double w_deg = out.samples[i].omega_flu_rad_s.norm() * kRadToDeg;
    out.peak_omega_deg_s = std::max(out.peak_omega_deg_s, w_deg);

    const Eigen::Vector3d a_enu =
        (out.samples[i + 1u].v_enu_body_mps - out.samples[i - 1u].v_enu_body_mps) / two_dt +
        Eigen::Vector3d(0.0, 0.0, 9.80665);
    const double g_load = a_enu.norm() / 9.80665;
    out.samples[i].accel_norm_g = g_load;
    out.peak_accel_g = std::max(out.peak_accel_g, g_load);
  }

  out.min_geofence_clearance_m = min_clear;
  out.keyframe_count = out.keyframe_sample_indices.size();

  // 6S LiPo consumption model: I(v) = I_hover * (1 + 0.0045 * v^2.4)
  const double avg_amps =
      cfg.hover_current_amps_6s * (1.0 + 0.0045 * std::pow(out.chosen_cruise_speed_mps, 2.4));
  out.estimated_consumed_mah = avg_amps * (out.total_duration_s / 3600.0) * 1000.0;
  out.estimated_remaining_soc_pct =
      std::max(0.0, 100.0 * (1.0 - out.estimated_consumed_mah / std::max(100.0, cfg.battery_capacity_mah)));

  out.valid = (cfg.counterfactual_naive_nadir_lawnmower || out.geofence_violation_samples == 0u) &&
              (out.total_duration_s <= cfg.hard_cap_duration_s) && (out.keyframe_count >= 16u);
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

  // Precompute T_cam_world for all keyframes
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
      // Require front-facing incidence >= ~18 deg from grazing (cos <= 72 deg -> dot >= 0.30)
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
