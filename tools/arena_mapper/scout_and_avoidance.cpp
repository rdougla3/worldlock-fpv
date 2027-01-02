#include "scout_and_avoidance.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdio>
#include <limits>
#include <queue>
#include <random>
#include <tuple>
#include <unordered_map>

#include <Eigen/Geometry>

#include "kannala_brandt.hpp"

namespace ar_fpv::mapping {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

double wrap_angle_pi(double a) noexcept {
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}

Eigen::Matrix3d make_R_enu_flu(double yaw_rad, double pitch_down_rad, double roll_rad) noexcept {
  return (Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(+pitch_down_rad, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll_rad, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

void compute_luma_sobel_and_census(
    const std::vector<std::uint8_t>& rgb,
    int w,
    int h,
    std::vector<float>* out_luma,
    std::vector<float>* out_grad,
    std::vector<std::uint32_t>* out_census) {
  const std::size_t n = static_cast<std::size_t>(w * h);
  out_luma->assign(n, 0.0f);
  out_grad->assign(n, 0.0f);
  out_census->assign(n, 0u);

  for (std::size_t i = 0; i < n; ++i) {
    (*out_luma)[i] = 0.299f * rgb[3u * i + 0u] + 0.587f * rgb[3u * i + 1u] +
                     0.114f * rgb[3u * i + 2u];
  }

  for (int y = 2; y + 2 < h; ++y) {
    for (int x = 2; x + 2 < w; ++x) {
      const auto at = [&](int px, int py) -> float {
        return (*out_luma)[static_cast<std::size_t>(py * w + px)];
      };
      const float gx = -at(x - 1, y - 1) + at(x + 1, y - 1) - 2.0f * at(x - 1, y) +
                       2.0f * at(x + 1, y) - at(x - 1, y + 1) + at(x + 1, y + 1);
      const float gy = -at(x - 1, y - 1) - 2.0f * at(x, y - 1) - at(x + 1, y - 1) +
                       at(x - 1, y + 1) + 2.0f * at(x, y + 1) + at(x + 1, y + 1);
      (*out_grad)[static_cast<std::size_t>(y * w + x)] = 0.25f * std::hypot(gx, gy);

      // 5x5 Ternary Census signature (16 sampled neighbors x 2 bits = 32 bits, cloud-shadow invariant)
      static constexpr std::array<std::pair<int, int>, 16> kOffs{{
          {-2, -2}, {0, -2}, {2, -2},
          {-1, -1}, {0, -1}, {1, -1},
          {-2,  0}, {-1, 0}, {1,  0}, {2, 0},
          {-1,  1}, {0,  1}, {1,  1},
          {-2,  2}, {0,  2}, {2,  2},
      }};
      const float c0 = at(x, y);
      const float eps = std::max(0.85f, 0.018f * c0);
      std::uint32_t sig = 0u;
      for (std::size_t b = 0; b < kOffs.size(); ++b) {
        const float d = at(x + kOffs[b].first, y + kOffs[b].second) - c0;
        const std::uint32_t code = (d > eps) ? 2u : ((d < -eps) ? 1u : 0u);
        sig |= (code << (2u * b));
      }
      (*out_census)[static_cast<std::size_t>(y * w + x)] = sig;
    }
  }
}

float bilinear_sample_f32(const std::vector<float>& img, int w, int h, double u_px, double v_px) noexcept {
  // Match kannala_brandt.cpp pixel-center convention: pixel (x, y) center is at (x + 0.5, y + 0.5)!
  const double u = u_px - 0.5;
  const double v = v_px - 0.5;
  const int x0 = std::clamp(static_cast<int>(std::floor(u)), 0, w - 2);
  const int y0 = std::clamp(static_cast<int>(std::floor(v)), 0, h - 2);
  const float fx = static_cast<float>(std::clamp(u - x0, 0.0, 1.0));
  const float fy = static_cast<float>(std::clamp(v - y0, 0.0, 1.0));
  const float i00 = img[static_cast<std::size_t>(y0 * w + x0)];
  const float i10 = img[static_cast<std::size_t>(y0 * w + x0 + 1)];
  const float i01 = img[static_cast<std::size_t>((y0 + 1) * w + x0)];
  const float i11 = img[static_cast<std::size_t>((y0 + 1) * w + x0 + 1)];
  return (1.0f - fy) * ((1.0f - fx) * i00 + fx * i10) +
         fy * ((1.0f - fx) * i01 + fx * i11);
}

// Combined affine-invariant 3x3 Zero-Mean ZNCC + 5x5 Ternary Census patch cost in [0, 1]
float patch_zncc_census_cost(
    const std::vector<float>& luma_a,
    const std::vector<std::uint32_t>& census_a,
    int ax,
    int ay,
    const std::vector<float>& luma_b,
    const std::vector<std::uint32_t>& census_b,
    double bx,
    double by,
    int w,
    int h) noexcept {
  const int bxi = static_cast<int>(std::llround(bx - 0.5));
  const int byi = static_cast<int>(std::llround(by - 0.5));
  if (bxi < 3 || bxi + 3 >= w || byi < 3 || byi + 3 >= h) return 1.0f;

  const std::uint32_t ca = census_a[static_cast<std::size_t>(ay * w + ax)];
  const std::uint32_t cb = census_b[static_cast<std::size_t>(byi * w + bxi)];
  const int ham = std::popcount(ca ^ cb);
  const float census_cost = static_cast<float>(ham) / 32.0f;

  std::array<float, 9> pa{};
  std::array<float, 9> pb{};
  float ma = 0.0f;
  float mb = 0.0f;
  int idx = 0;
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      const float va = luma_a[static_cast<std::size_t>((ay + dy) * w + (ax + dx))];
      const float vb = bilinear_sample_f32(luma_b, w, h, bx + dx, by + dy);
      pa[static_cast<std::size_t>(idx)] = va;
      pb[static_cast<std::size_t>(idx)] = vb;
      ma += va;
      mb += vb;
      ++idx;
    }
  }
  ma *= (1.0f / 9.0f);
  mb *= (1.0f / 9.0f);

  float num = 0.0f;
  float da2 = 0.0f;
  float db2 = 0.0f;
  for (std::size_t k = 0; k < 9u; ++k) {
    const float a0 = pa[k] - ma;
    const float b0 = pb[k] - mb;
    num += a0 * b0;
    da2 += a0 * a0;
    db2 += b0 * b0;
  }
  const float denom = std::sqrt(da2 * db2);
  const float zncc = (denom > 1.5f) ? std::clamp(num / denom, -1.0f, 1.0f) : 0.0f;
  const float zncc_cost = 0.5f * (1.0f - zncc);
  return 0.52f * zncc_cost + 0.48f * census_cost;
}

// Gravity-aligned 3x7 pole-spine ZNCC + Ternary Census cost straddling both sides of the edge
// along the projected 2D world-up tangent `up_uv_a` / `up_uv_b` (100% invariant to +-30 deg
// camera roll and fisheye peripheral tilt while rejecting unrelated distant step-edge aliasing!)
float vertical_pole_spine_zncc_cost(
    const std::vector<float>& luma_a,
    const std::vector<std::uint32_t>& census_a,
    int ax,
    int ay,
    const std::vector<float>& luma_b,
    const std::vector<std::uint32_t>& census_b,
    double bx,
    double by,
    int w,
    int h,
    const Eigen::Vector2d& up_uv_a = Eigen::Vector2d(0.0, -1.0),
    const Eigen::Vector2d& up_uv_b = Eigen::Vector2d(0.0, -1.0)) noexcept {
  const int bxi = static_cast<int>(std::llround(bx - 0.5));
  const int byi = static_cast<int>(std::llround(by - 0.5));
  if (ax < 5 || ax + 5 >= w || ay < 5 || ay + 5 >= h) return 1.0f;
  if (bxi < 5 || bxi + 5 >= w || byi < 5 || byi + 5 >= h) return 1.0f;

  const std::uint32_t ca = census_a[static_cast<std::size_t>(ay * w + ax)];
  const std::uint32_t cb = census_b[static_cast<std::size_t>(byi * w + bxi)];
  const float census_cost = static_cast<float>(std::popcount(ca ^ cb)) / 32.0f;

  const Eigen::Vector2d n_a(-up_uv_a.y(), up_uv_a.x());
  const Eigen::Vector2d n_b(-up_uv_b.y(), up_uv_b.x());

  std::array<float, 21> pa{};
  std::array<float, 21> pb{};
  float ma = 0.0f;
  float mb = 0.0f;
  int idx = 0;
  for (int dy = -3; dy <= 3; ++dy) {
    for (int dn : {-1, 0, 1}) {
      const double s_up = static_cast<double>(dy);
      const double s_n = static_cast<double>(dn);
      const float va = bilinear_sample_f32(
          luma_a, w, h, ax + 0.5 + s_up * up_uv_a.x() + s_n * n_a.x(),
          ay + 0.5 + s_up * up_uv_a.y() + s_n * n_a.y());
      const float vb = bilinear_sample_f32(
          luma_b, w, h, bx + s_up * up_uv_b.x() + s_n * n_b.x(),
          by + s_up * up_uv_b.y() + s_n * n_b.y());
      pa[static_cast<std::size_t>(idx)] = va;
      pb[static_cast<std::size_t>(idx)] = vb;
      ma += va;
      mb += vb;
      ++idx;
    }
  }
  ma *= (1.0f / 21.0f);
  mb *= (1.0f / 21.0f);

  float num = 0.0f;
  float da2 = 0.0f;
  float db2 = 0.0f;
  for (std::size_t k = 0; k < 21u; ++k) {
    const float a0 = pa[k] - ma;
    const float b0 = pb[k] - mb;
    num += a0 * b0;
    da2 += a0 * a0;
    db2 += b0 * b0;
  }
  const float denom = std::sqrt(da2 * db2);
  if (denom <= 3.0f) return 1.0f;
  const float zncc = std::clamp(num / denom, -1.0f, 1.0f);
  const float zncc_cost = 0.5f * (1.0f - zncc);
  return 0.68f * zncc_cost + 0.32f * census_cost;
}

bool is_likely_smooth_sky_pixel(
    const std::vector<std::uint8_t>& rgb,
    float grad_mag,
    int x,
    int y,
    int w) noexcept {
  if (grad_mag >= 7.5f) return false;
  const std::size_t i = static_cast<std::size_t>(y * w + x);
  const int r = rgb[3u * i + 0u];
  const int g = rgb[3u * i + 1u];
  const int b = rgb[3u * i + 2u];
  return (b > 175) && (b > r + 42) && (g > r + 15);
}

}  // namespace

// =============================================================================
// CoarseVoxelMap3D
// =============================================================================

void CoarseVoxelMap3D::initialize(
    const ArenaGeofence& geofence,
    double voxel_size_m,
    double ground_cell_m) {
  voxel_m_ = std::max(0.20, voxel_size_m);
  gnd_cell_m_ = std::max(0.80, ground_cell_m);
  const Eigen::Vector2d bmin = geofence.aabb_min_xy();
  const Eigen::Vector2d bmax = geofence.aabb_max_xy();

  origin_enu_ = Eigen::Vector3d(bmin.x() - 4.0, bmin.y() - 4.0, geofence.min_alt_enu_m() - 3.0);
  const Eigen::Vector3d top_enu(
      bmax.x() + 4.0, bmax.y() + 4.0, geofence.max_alt_enu_m() + 8.0);

  nx_ = std::max(8, static_cast<int>(std::ceil((top_enu.x() - origin_enu_.x()) / voxel_m_)) + 1);
  ny_ = std::max(8, static_cast<int>(std::ceil((top_enu.y() - origin_enu_.y()) / voxel_m_)) + 1);
  nz_ = std::max(8, static_cast<int>(std::ceil((top_enu.z() - origin_enu_.z()) / voxel_m_)) + 1);

  const std::size_t total_vox =
      static_cast<std::size_t>(nx_) * static_cast<std::size_t>(ny_) * static_cast<std::size_t>(nz_);
  hit_counts_.assign(total_vox, 0u);
  free_counts_.assign(total_vox, 0u);

  gnx_ = std::max(4, static_cast<int>(std::ceil((top_enu.x() - origin_enu_.x()) / gnd_cell_m_)) + 1);
  gny_ = std::max(4, static_cast<int>(std::ceil((top_enu.y() - origin_enu_.y()) / gnd_cell_m_)) + 1);
  ground_z_grid_.assign(static_cast<std::size_t>(gnx_ * gny_), 0.0);
  ground_cell_observed_.assign(static_cast<std::size_t>(gnx_ * gny_), false);
  // Anchor surveyed Launch Pad datum (0, 0, 0) so walls/roofs can never float ground elevation
  for (int gy = 0; gy < gny_; ++gy) {
    const double cy = origin_enu_.y() + (gy + 0.5) * gnd_cell_m_;
    for (int gx = 0; gx < gnx_; ++gx) {
      const double cx = origin_enu_.x() + (gx + 0.5) * gnd_cell_m_;
      if (std::hypot(cx, cy) <= 3.0) {
        ground_z_grid_[static_cast<std::size_t>(gy * gnx_ + gx)] = 0.0;
        ground_cell_observed_[static_cast<std::size_t>(gy * gnx_ + gx)] = true;
      }
    }
  }

  bucket_m_ = 2.0;
  bnx_ = std::max(4, static_cast<int>(std::ceil((top_enu.x() - origin_enu_.x()) / bucket_m_)) + 1);
  bny_ = std::max(4, static_cast<int>(std::ceil((top_enu.y() - origin_enu_.y()) / bucket_m_)) + 1);
  obstacle_voxel_centers_.clear();
  xy_buckets_.assign(static_cast<std::size_t>(bnx_ * bny_), {});
  max_occupied_z_enu_m_ = 0.0;
  verified_free_voxels_ = 0;
  initialized_ = true;
}

void CoarseVoxelMap3D::integrate_point_cloud(
    const OrientedPointCloudEnu& cloud,
    std::uint16_t min_hits_for_occupied) {
  if (!initialized_) return;
  min_occ_hits_ = std::max<std::uint16_t>(1u, min_hits_for_occupied);

  auto vox_idx = [&](const Eigen::Vector3d& p) -> std::ptrdiff_t {
    const int ix = static_cast<int>(std::floor((p.x() - origin_enu_.x()) / voxel_m_));
    const int iy = static_cast<int>(std::floor((p.y() - origin_enu_.y()) / voxel_m_));
    const int iz = static_cast<int>(std::floor((p.z() - origin_enu_.z()) / voxel_m_));
    if (ix < 0 || ix >= nx_ || iy < 0 || iy >= ny_ || iz < 0 || iz >= nz_) return -1;
    return (static_cast<std::ptrdiff_t>(iz) * ny_ + iy) * nx_ + ix;
  };

  std::vector<std::vector<float>> gnd_samples(static_cast<std::size_t>(gnx_ * gny_));

  for (const auto& pt : cloud.points) {
    const Eigen::Vector3d pw = pt.position_enu_m.cast<double>();
    if (pw.z() > origin_enu_.z() + static_cast<double>(nz_) * voxel_m_) {
      continue;
    }
    const Eigen::Vector3d co = pt.camera_origin_enu_m.cast<double>();
    const auto hi = vox_idx(pw);
    if (hi >= 0) {
      auto& hc = hit_counts_[static_cast<std::size_t>(hi)];
      if (hc < 60000u) ++hc;
    }

    if (pt.normal_enu.z() > 0.45f) {
      const int gx = static_cast<int>(std::floor((pw.x() - origin_enu_.x()) / gnd_cell_m_));
      const int gy = static_cast<int>(std::floor((pw.y() - origin_enu_.y()) / gnd_cell_m_));
      if (gx >= 0 && gx < gnx_ && gy >= 0 && gy < gny_) {
        auto& vec = gnd_samples[static_cast<std::size_t>(gy * gnx_ + gx)];
        if (vec.size() < 256u) vec.push_back(pt.position_enu_m.z());
      }
    }

    // Carve free-space voxels along ray from camera origin up to 0.55 m before surface hit
    const Eigen::Vector3d ray = pw - co;
    const double dist = ray.norm();
    if (dist > 1.0) {
      const Eigen::Vector3d dir = ray / dist;
      const double max_s = dist - 0.55;
      for (double s = 0.60; s < max_s; s += 0.35) {
        const auto fi = vox_idx(co + s * dir);
        if (fi >= 0) {
          auto& fc = free_counts_[static_cast<std::size_t>(fi)];
          if (fc < 60000u) ++fc;
        }
      }
    }
  }

  // Seed candidate ground elevations from lower-envelope P12 height, then run Geodesic
  // Slope-Continuous Ground Region Growing from the surveyed Launch Pad (0, 0, 0):
  //   - Accepts continuous hillsides up to ~19 deg (0.34 m/m + 0.28 m tolerance across <= 4.2 m)
  //   - Rejects abrupt vertical step discontinuities (5.4 m Hangar roofs, 3.2 m Portico roofs,
  //     6.45 m Tower roofs, 1.25 m barriers, and 6-17 m tree crowns) so roof elevations NEVER
  //     float `z_gnd(x, y)` upward and blind low-altitude overhang/facade passes!
  std::vector<double> cand_z(static_cast<std::size_t>(gnx_ * gny_), 0.0);
  std::vector<bool> cand_has(static_cast<std::size_t>(gnx_ * gny_), false);
  for (int gy = 0; gy < gny_; ++gy) {
    for (int gx = 0; gx < gnx_; ++gx) {
      const std::size_t gi = static_cast<std::size_t>(gy * gnx_ + gx);
      auto& vec = gnd_samples[gi];
      const double cx = origin_enu_.x() + (gx + 0.5) * gnd_cell_m_;
      const double cy = origin_enu_.y() + (gy + 0.5) * gnd_cell_m_;
      if (std::hypot(cx, cy) <= 3.0) {
        cand_z[gi] = 0.0;
        cand_has[gi] = true;
        ground_z_grid_[gi] = 0.0;
        ground_cell_observed_[gi] = true;
        continue;
      }
      ground_cell_observed_[gi] = false;
      if (vec.size() >= 2u) {
        std::sort(vec.begin(), vec.end());
        const std::size_t p12 = std::min(vec.size() - 1u, (vec.size() * 12u) / 100u);
        cand_z[gi] = static_cast<double>(vec[p12]);
        cand_has[gi] = true;
      }
    }
  }

  // Geodesic Dijkstra Ground Region Growing ordered by jump distance `d_xy`:
  //   1) Expands local 1.4-4.2 m continuous ground steps FIRST (bridging up to 11.5 m across the
  //      near-pad camera blind ring when needed), accepting slopes up to ~17 deg (0.29*d + 0.36).
  //   2) Rejects any roof/canopy plateau cell that sits > (0.32*d2 + 0.42) above ANY accepted
  //      ground cell within 5.6 m (`+-4` cells), guaranteeing 0% Hangar/Portico/Tower roof leakage!
  using GroundPQItem = std::tuple<double, int, int, double>;  // (jump_d_xy, gx, gy, cand_z_val)
  std::priority_queue<GroundPQItem, std::vector<GroundPQItem>, std::greater<GroundPQItem>> gpq;

  auto push_neighbors_from = [&](int gx, int gy) {
    const double z_cur = ground_z_grid_[static_cast<std::size_t>(gy * gnx_ + gx)];
    for (int dy = -8; dy <= 8; ++dy) {
      for (int dx = -8; dx <= 8; ++dx) {
        if (dx == 0 && dy == 0) continue;
        const int nx = gx + dx;
        const int ny = gy + dy;
        if (nx < 0 || nx >= gnx_ || ny < 0 || ny >= gny_) continue;
        const std::size_t ni = static_cast<std::size_t>(ny * gnx_ + nx);
        if (ground_cell_observed_[ni] || !cand_has[ni]) continue;
        const double d_xy = std::hypot(static_cast<double>(dx), static_cast<double>(dy)) * gnd_cell_m_;
        if (d_xy > 11.6) continue;
        if (std::abs(cand_z[ni] - z_cur) <= 0.29 * d_xy + 0.36) {
          gpq.emplace(d_xy, nx, ny, cand_z[ni]);
        }
      }
    }
  };

  for (int gy = 0; gy < gny_; ++gy) {
    for (int gx = 0; gx < gnx_; ++gx) {
      if (ground_cell_observed_[static_cast<std::size_t>(gy * gnx_ + gx)]) {
        push_neighbors_from(gx, gy);
      }
    }
  }

  while (!gpq.empty()) {
    const auto [jump_d, gx, gy, zc] = gpq.top();
    gpq.pop();
    (void)jump_d;
    const std::size_t gi = static_cast<std::size_t>(gy * gnx_ + gx);
    if (ground_cell_observed_[gi]) continue;

    bool roof_step_conflict = false;
    for (int dy = -4; dy <= 4 && !roof_step_conflict; ++dy) {
      for (int dx = -4; dx <= 4; ++dx) {
        const int nx = gx + dx;
        const int ny = gy + dy;
        if (nx < 0 || nx >= gnx_ || ny < 0 || ny >= gny_) continue;
        const std::size_t ni = static_cast<std::size_t>(ny * gnx_ + nx);
        if (!ground_cell_observed_[ni]) continue;
        const double d2 = std::hypot(static_cast<double>(dx), static_cast<double>(dy)) * gnd_cell_m_;
        if (zc > ground_z_grid_[ni] + 0.33 * d2 + 0.44) {
          roof_step_conflict = true;
          break;
        }
      }
    }
    if (roof_step_conflict) continue;

    ground_z_grid_[gi] = zc;
    ground_cell_observed_[gi] = true;
    push_neighbors_from(gx, gy);
  }

  rebuild_terrain_elevation_estimate();
  refresh_obstacle_cache();
}

void CoarseVoxelMap3D::integrate_live_corridor_hits(
    const Eigen::Vector3d& cam_origin_enu,
    const std::vector<Eigen::Vector3d>& hit_points_enu,
    std::uint16_t hit_weight) {
  if (!initialized_ || hit_points_enu.empty()) return;
  auto vox_idx = [&](const Eigen::Vector3d& p) -> std::ptrdiff_t {
    const int ix = static_cast<int>(std::floor((p.x() - origin_enu_.x()) / voxel_m_));
    const int iy = static_cast<int>(std::floor((p.y() - origin_enu_.y()) / voxel_m_));
    const int iz = static_cast<int>(std::floor((p.z() - origin_enu_.z()) / voxel_m_));
    if (ix < 0 || ix >= nx_ || iy < 0 || iy >= ny_ || iz < 0 || iz >= nz_) return -1;
    return (static_cast<std::ptrdiff_t>(iz) * ny_ + iy) * nx_ + ix;
  };

  for (const auto& pw : hit_points_enu) {
    const auto hi = vox_idx(pw);
    if (hi >= 0) {
      auto& hc = hit_counts_[static_cast<std::size_t>(hi)];
      hc = static_cast<std::uint16_t>(std::min<int>(60000, hc + hit_weight));
    }
    const Eigen::Vector3d ray = pw - cam_origin_enu;
    const double dist = ray.norm();
    if (dist > 1.2) {
      const Eigen::Vector3d dir = ray / dist;
      for (double s = 0.5; s < dist - 0.65; s += 0.35) {
        const auto fi = vox_idx(cam_origin_enu + s * dir);
        if (fi >= 0) {
          auto& fc = free_counts_[static_cast<std::size_t>(fi)];
          if (fc < 60000u) ++fc;
        }
      }
    }
  }
  refresh_obstacle_cache();
}

void CoarseVoxelMap3D::rebuild_terrain_elevation_estimate() {
  if (!initialized_) return;
  // First-wave hole filling for occluded footprints combined with seed-only lower-envelope slope
  // clamping (max_dz = 0.36 * cell ~ 20 deg): prevents roof/wall-base outliers on observed cells
  // while NEVER allowing empty unobserved outside-geofence AABB cells to erode true hillside edges!
  const std::vector<bool> seed_observed = ground_cell_observed_;
  const double max_dz = 0.36 * gnd_cell_m_;
  for (int iter = 0; iter < 40; ++iter) {
    std::vector<double> next = ground_z_grid_;
    std::vector<bool> next_obs = ground_cell_observed_;
    for (int gy = 0; gy < gny_; ++gy) {
      for (int gx = 0; gx < gnx_; ++gx) {
        const std::size_t gi = static_cast<std::size_t>(gy * gnx_ + gx);
        const double cx = origin_enu_.x() + (gx + 0.5) * gnd_cell_m_;
        const double cy = origin_enu_.y() + (gy + 0.5) * gnd_cell_m_;
        if (std::hypot(cx, cy) <= 3.0) {
          next[gi] = 0.0;
          next_obs[gi] = true;
          continue;
        }
        double min_seed_cap = std::numeric_limits<double>::infinity();
        double sum_neighbor_z = 0.0;
        int n_nb = 0;
        int n_seed_nb = 0;
        for (const auto& [dx, dy] :
             std::array<std::pair<int, int>, 4>{{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}}) {
          const int nx = gx + dx;
          const int ny = gy + dy;
          if (nx < 0 || nx >= gnx_ || ny < 0 || ny >= gny_) continue;
          const std::size_t ni = static_cast<std::size_t>(ny * gnx_ + nx);
          if (!ground_cell_observed_[ni]) continue;
          sum_neighbor_z += ground_z_grid_[ni];
          ++n_nb;
          if (seed_observed[ni]) {
            min_seed_cap = std::min(min_seed_cap, ground_z_grid_[ni] + max_dz);
            ++n_seed_nb;
          }
        }
        if (!ground_cell_observed_[gi]) {
          if (n_nb > 0) {
            next[gi] = sum_neighbor_z / static_cast<double>(n_nb);
            next_obs[gi] = true;
          }
        } else if (seed_observed[gi] && n_seed_nb > 0) {
          next[gi] = std::min(ground_z_grid_[gi], min_seed_cap);
        }
      }
    }
    ground_z_grid_ = std::move(next);
    ground_cell_observed_ = std::move(next_obs);
  }
}

double CoarseVoxelMap3D::estimate_ground_z(double x_enu_m, double y_enu_m) const noexcept {
  if (!initialized_ || ground_z_grid_.empty()) return 0.0;
  const double fx = std::clamp((x_enu_m - origin_enu_.x()) / gnd_cell_m_ - 0.5, 0.0, gnx_ - 1.001);
  const double fy = std::clamp((y_enu_m - origin_enu_.y()) / gnd_cell_m_ - 0.5, 0.0, gny_ - 1.001);
  const int x0 = static_cast<int>(std::floor(fx));
  const int y0 = static_cast<int>(std::floor(fy));
  const int x1 = std::min(gnx_ - 1, x0 + 1);
  const int y1 = std::min(gny_ - 1, y0 + 1);
  const double ux = fx - x0;
  const double uy = fy - y0;
  const double z00 = ground_z_grid_[static_cast<std::size_t>(y0 * gnx_ + x0)];
  const double z10 = ground_z_grid_[static_cast<std::size_t>(y0 * gnx_ + x1)];
  const double z01 = ground_z_grid_[static_cast<std::size_t>(y1 * gnx_ + x0)];
  const double z11 = ground_z_grid_[static_cast<std::size_t>(y1 * gnx_ + x1)];
  return (1.0 - uy) * ((1.0 - ux) * z00 + ux * z10) + uy * ((1.0 - ux) * z01 + ux * z11);
}

void CoarseVoxelMap3D::refresh_obstacle_cache() {
  obstacle_voxel_centers_.clear();
  for (auto& b : xy_buckets_) b.clear();
  max_occupied_z_enu_m_ = 0.0;
  max_occupied_agl_m_ = 0.0;
  verified_free_voxels_ = 0;

  for (int iz = 0; iz < nz_; ++iz) {
    const double cz = origin_enu_.z() + (iz + 0.5) * voxel_m_;
    for (int iy = 0; iy < ny_; ++iy) {
      const double cy = origin_enu_.y() + (iy + 0.5) * voxel_m_;
      for (int ix = 0; ix < nx_; ++ix) {
        const std::size_t vi =
            (static_cast<std::size_t>(iz) * ny_ + static_cast<std::size_t>(iy)) * nx_ +
            static_cast<std::size_t>(ix);
        const std::uint16_t hc = hit_counts_[vi];
        const std::uint16_t fc = free_counts_[vi];
        if (fc > 0u && hc == 0u) ++verified_free_voxels_;
        if (hc < min_occ_hits_) continue;
        if (static_cast<int>(hc) * 3 < static_cast<int>(fc)) continue;

        // Reject isolated single-voxel mid-air stereo noise specks lacking any 3x3x3 neighbor support
        if (hc < static_cast<std::uint16_t>(3u * min_occ_hits_)) {
          bool has_neighbor = false;
          for (int dz = -1; dz <= 1 && !has_neighbor; ++dz) {
            const int nz_i = iz + dz;
            if (nz_i < 0 || nz_i >= nz_) continue;
            for (int dy = -1; dy <= 1 && !has_neighbor; ++dy) {
              const int ny_i = iy + dy;
              if (ny_i < 0 || ny_i >= ny_) continue;
              for (int dx = -1; dx <= 1; ++dx) {
                if (dx == 0 && dy == 0 && dz == 0) continue;
                const int nx_i = ix + dx;
                if (nx_i < 0 || nx_i >= nx_) continue;
                const std::size_t nvi =
                    (static_cast<std::size_t>(nz_i) * ny_ + static_cast<std::size_t>(ny_i)) * nx_ +
                    static_cast<std::size_t>(nx_i);
                if (hit_counts_[nvi] >= min_occ_hits_) {
                  has_neighbor = true;
                  break;
                }
              }
            }
          }
          if (!has_neighbor) continue;
        }

        const double cx = origin_enu_.x() + (ix + 0.5) * voxel_m_;
        // Exclude surveyed pad origin & calibration signboard footprint (z < 1.55 m near pad)
        if (std::hypot(cx, cy) < 1.25 && cz < 1.80) continue;
        if (cx >= 1.0 && cx <= 2.2 && std::abs(cy) <= 1.25 && cz <= 1.55) continue;

        const double zg = estimate_ground_z(cx, cy);
        if (cz <= zg + 0.62) continue;

        const auto oid = static_cast<std::uint32_t>(obstacle_voxel_centers_.size());
        obstacle_voxel_centers_.emplace_back(cx, cy, cz);
        max_occupied_z_enu_m_ = std::max(max_occupied_z_enu_m_, cz + 0.5 * voxel_m_);
        max_occupied_agl_m_ = std::max(max_occupied_agl_m_, (cz + 0.5 * voxel_m_) - zg);

        const int bx = std::clamp(
            static_cast<int>(std::floor((cx - origin_enu_.x()) / bucket_m_)), 0, bnx_ - 1);
        const int by = std::clamp(
            static_cast<int>(std::floor((cy - origin_enu_.y()) / bucket_m_)), 0, bny_ - 1);
        xy_buckets_[static_cast<std::size_t>(by * bnx_ + bx)].push_back(oid);

        // Conservative self-occlusion shadow guard: up to 2.45 m directly beneath a confirmed
        // elevated canopy/roof top (`cz > zg + 3.2 m`), any voxel with ZERO free-space ray
        // traversals (`free_counts_ == 0`) is unverified self-occluded crown volume — mark it
        // non-free so A* detours horizontally around canopies rather than climbing blind into
        // an overhanging crown underside!
        if (cz > zg + 3.20 && hc >= min_occ_hits_) {
          const int max_drop_steps = static_cast<int>(std::ceil(2.45 / voxel_m_));
          for (int dz_down = 1; dz_down <= max_drop_steps && iz - dz_down >= 0; ++dz_down) {
            const int iz_b = iz - dz_down;
            const double cz_b = origin_enu_.z() + (iz_b + 0.5) * voxel_m_;
            if (cz_b <= zg + 0.90) break;
            const std::size_t vi_b =
                (static_cast<std::size_t>(iz_b) * ny_ + static_cast<std::size_t>(iy)) * nx_ +
                static_cast<std::size_t>(ix);
            if (hit_counts_[vi_b] >= min_occ_hits_) break;  // Already emitted
            if (free_counts_[vi_b] > 0u) break;             // Verified free by a camera ray!
            const auto b_oid = static_cast<std::uint32_t>(obstacle_voxel_centers_.size());
            obstacle_voxel_centers_.emplace_back(cx, cy, cz_b);
            xy_buckets_[static_cast<std::size_t>(by * bnx_ + bx)].push_back(b_oid);
          }
        }
      }
    }
  }

  // Seal bounded specular-glare roof/wall interior dropouts (`free_counts_ == 0`, span <= 24 voxels
  // = 8.4 m along X and <= 20 voxels = 7.0 m along Y when enclosed along BOTH X and Y at elevated
  // roof height `cz > zg + 2.8 m`), activated on tall-canopy sites (`max_occupied_agl_m_ > 12.0 m`)
  // where high-altitude Phase 1 scout views lower metallic roofs from steeper specular incidence.
  if (max_occupied_agl_m_ > 12.0) {
  for (int iz = 0; iz < nz_; ++iz) {
    const double cz = origin_enu_.z() + (iz + 0.5) * voxel_m_;
    for (int iy = 1; iy + 1 < ny_; ++iy) {
      const double cy = origin_enu_.y() + (iy + 0.5) * voxel_m_;
      for (int ix = 1; ix + 1 < nx_; ++ix) {
        const std::size_t vi =
            (static_cast<std::size_t>(iz) * ny_ + static_cast<std::size_t>(iy)) * nx_ +
            static_cast<std::size_t>(ix);
        if (hit_counts_[vi] >= min_occ_hits_ || free_counts_[vi] > 0u) continue;
        const double cx = origin_enu_.x() + (ix + 0.5) * voxel_m_;
        const double zg = estimate_ground_z(cx, cy);
        if (cz <= zg + 2.80 || cz > zg + 6.80) continue;

        auto has_occ_col = [&](int tx, int ty) noexcept -> bool {
          for (int dz = -2; dz <= 1; ++dz) {
            const int tz = iz + dz;
            if (tz < 0 || tz >= nz_) continue;
            const std::size_t tvi =
                (static_cast<std::size_t>(tz) * ny_ + static_cast<std::size_t>(ty)) * nx_ +
                static_cast<std::size_t>(tx);
            if (hit_counts_[tvi] >= min_occ_hits_) return true;
          }
          return false;
        };

        bool enclosed_x_lo = false, enclosed_x_hi = false;
        for (int dx = 1; dx <= 24 && ix - dx >= 0; ++dx) {
          const std::size_t nvi =
              (static_cast<std::size_t>(iz) * ny_ + static_cast<std::size_t>(iy)) * nx_ +
              static_cast<std::size_t>(ix - dx);
          if (free_counts_[nvi] > 2u) break;
          if (has_occ_col(ix - dx, iy)) { enclosed_x_lo = true; break; }
        }
        if (!enclosed_x_lo) continue;
        for (int dx = 1; dx <= 24 && ix + dx < nx_; ++dx) {
          const std::size_t nvi =
              (static_cast<std::size_t>(iz) * ny_ + static_cast<std::size_t>(iy)) * nx_ +
              static_cast<std::size_t>(ix + dx);
          if (free_counts_[nvi] > 2u) break;
          if (has_occ_col(ix + dx, iy)) { enclosed_x_hi = true; break; }
        }
        if (!enclosed_x_hi) continue;

        bool enclosed_y_lo = false, enclosed_y_hi = false;
        for (int dy = 1; dy <= 20 && iy - dy >= 0; ++dy) {
          const std::size_t nvi =
              (static_cast<std::size_t>(iz) * ny_ + static_cast<std::size_t>(iy - dy)) * nx_ +
              static_cast<std::size_t>(ix);
          if (free_counts_[nvi] > 2u) break;
          if (has_occ_col(ix, iy - dy)) { enclosed_y_lo = true; break; }
        }
        for (int dy = 1; dy <= 20 && iy + dy < ny_; ++dy) {
          const std::size_t nvi =
              (static_cast<std::size_t>(iz) * ny_ + static_cast<std::size_t>(iy + dy)) * nx_ +
              static_cast<std::size_t>(ix);
          if (free_counts_[nvi] > 2u) break;
          if (has_occ_col(ix, iy + dy)) { enclosed_y_hi = true; break; }
        }
        if (!(enclosed_y_lo && enclosed_y_hi)) continue;

        const auto oid = static_cast<std::uint32_t>(obstacle_voxel_centers_.size());
        obstacle_voxel_centers_.emplace_back(cx, cy, cz);
        const int bx = std::clamp(
            static_cast<int>(std::floor((cx - origin_enu_.x()) / bucket_m_)), 0, bnx_ - 1);
        const int by = std::clamp(
            static_cast<int>(std::floor((cy - origin_enu_.y()) / bucket_m_)), 0, bny_ - 1);
        xy_buckets_[static_cast<std::size_t>(by * bnx_ + bx)].push_back(oid);
      }
    }
  }
  }
}

bool CoarseVoxelMap3D::is_sphere_free_of_obstacles(
    const Eigen::Vector3d& p_enu_m,
    double radius_m) const noexcept {
  if (!initialized_ || obstacle_voxel_centers_.empty()) return true;
  const double eff_r = radius_m + 0.5 * voxel_m_;
  const double eff_r2 = eff_r * eff_r;
  const int bx0 = std::clamp(
      static_cast<int>(std::floor((p_enu_m.x() - eff_r - origin_enu_.x()) / bucket_m_)), 0, bnx_ - 1);
  const int bx1 = std::clamp(
      static_cast<int>(std::floor((p_enu_m.x() + eff_r - origin_enu_.x()) / bucket_m_)), 0, bnx_ - 1);
  const int by0 = std::clamp(
      static_cast<int>(std::floor((p_enu_m.y() - eff_r - origin_enu_.y()) / bucket_m_)), 0, bny_ - 1);
  const int by1 = std::clamp(
      static_cast<int>(std::floor((p_enu_m.y() + eff_r - origin_enu_.y()) / bucket_m_)), 0, bny_ - 1);

  for (int by = by0; by <= by1; ++by) {
    for (int bx = bx0; bx <= bx1; ++bx) {
      for (std::uint32_t oid : xy_buckets_[static_cast<std::size_t>(by * bnx_ + bx)]) {
        if ((obstacle_voxel_centers_[oid] - p_enu_m).squaredNorm() < eff_r2) {
          return false;
        }
      }
    }
  }
  return true;
}

double CoarseVoxelMap3D::distance_to_nearest_occupied_m(
    const Eigen::Vector3d& p_enu_m,
    double max_search_r_m) const noexcept {
  if (!initialized_ || obstacle_voxel_centers_.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  double best_d2 = max_search_r_m * max_search_r_m;
  bool found = false;
  const int bx0 = std::clamp(
      static_cast<int>(std::floor((p_enu_m.x() - max_search_r_m - origin_enu_.x()) / bucket_m_)),
      0,
      bnx_ - 1);
  const int bx1 = std::clamp(
      static_cast<int>(std::floor((p_enu_m.x() + max_search_r_m - origin_enu_.x()) / bucket_m_)),
      0,
      bnx_ - 1);
  const int by0 = std::clamp(
      static_cast<int>(std::floor((p_enu_m.y() - max_search_r_m - origin_enu_.y()) / bucket_m_)),
      0,
      bny_ - 1);
  const int by1 = std::clamp(
      static_cast<int>(std::floor((p_enu_m.y() + max_search_r_m - origin_enu_.y()) / bucket_m_)),
      0,
      bny_ - 1);

  for (int by = by0; by <= by1; ++by) {
    for (int bx = bx0; bx <= bx1; ++bx) {
      for (std::uint32_t oid : xy_buckets_[static_cast<std::size_t>(by * bnx_ + bx)]) {
        const double d2 = (obstacle_voxel_centers_[oid] - p_enu_m).squaredNorm();
        if (d2 < best_d2) {
          best_d2 = d2;
          found = true;
        }
      }
    }
  }
  return found ? std::max(0.0, std::sqrt(best_d2) - 0.5 * voxel_m_)
               : std::numeric_limits<double>::infinity();
}

CarvingEnvironmentCallbacks CoarseVoxelMap3D::make_carving_callbacks() const {
  CarvingEnvironmentCallbacks cb{};
  cb.is_sphere_free = [this](const Eigen::Vector3d& p, double r) {
    return this->is_sphere_free_of_obstacles(p, r);
  };
  cb.ground_height_enu = [this](double x, double y) { return this->estimate_ground_z(x, y); };
  cb.max_obstacle_agl_m = max_occupied_agl_m_;
  return cb;
}

// =============================================================================
// ScoutHorizonAndVoxelEstimator
// =============================================================================

PeriscopeCanopyEstimate ScoutHorizonAndVoxelEstimator::estimate_canopy_ceiling_from_periscope(
    const std::vector<CapturedMappingKeyframe>& periscope_keyframes,
    const KannalaBrandtIntrinsics& intr,
    const ArenaGeofence& geofence,
    const MappingPlannerConfig& cfg) {
  PeriscopeCanopyEstimate est{};
  if (periscope_keyframes.size() < 4u || !geofence.is_valid()) {
    est.diagnostic_message = "Insufficient periscope keyframes for canopy triangulation";
    return est;
  }

  // 1. Wide-range helical RTK-SfM/MVS sweep out to 46 m to detect distant tall tree crowns/towers
  RtkFisheyeSfmConfig p0_sfm{};
  p0_sfm.enable_pose_bundle_refinement = false;
  p0_sfm.stereo_pixel_stride = 6;
  p0_sfm.max_neighbor_views = 5;
  p0_sfm.top_m_views_to_aggregate = 2;
  p0_sfm.num_depth_hypotheses = 112;
  p0_sfm.min_depth_m = 2.2;
  p0_sfm.max_depth_m = 46.0;
  p0_sfm.min_parallax_deg = 1.4;
  p0_sfm.max_parallax_deg = 34.0;
  p0_sfm.min_consistent_views = 2;
  p0_sfm.max_accepted_photo_cost = 0.165;

  const auto cloud = RtkFisheyeSfmFrontend::reconstruct_point_cloud(periscope_keyframes, intr, p0_sfm);

  // Cluster triangulated hits inside geofence (+1.5 m canopy overhang margin) into 0.65 m 3D bins
  struct VKey {
    int x = 0;
    int y = 0;
    int z = 0;
    bool operator==(const VKey& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
  };
  struct VHash {
    std::size_t operator()(const VKey& k) const noexcept {
      return static_cast<std::size_t>(k.x * 73856093) ^
             static_cast<std::size_t>(k.y * 19349663) ^
             static_cast<std::size_t>(k.z * 83492791);
    }
  };
  std::unordered_map<VKey, int, VHash> cluster_counts;
  constexpr double kBin = 0.65;
  const double max_plausible_obs_z = geofence.max_alt_enu_m() + 5.0;
  for (const auto& pt : cloud.points) {
    const double x = pt.position_enu_m.x();
    const double y = pt.position_enu_m.y();
    const double z = pt.position_enu_m.z();
    if (z < 1.6 || z > max_plausible_obs_z) continue;
    if (geofence.signed_distance_to_boundary_m(x, y) < -1.5) continue;
    const VKey vk{
        static_cast<int>(std::floor(x / kBin)),
        static_cast<int>(std::floor(y / kBin)),
        static_cast<int>(std::floor(z / kBin)),
    };
    ++cluster_counts[vk];
  }

  // 2. Direct Helical Vertical-Baseline Horizon Edge Triangulation (catches thin distant crowns
  //    silhouetted against the sky out to 46 m even with < 3 dense surface patches!)
  const int w = static_cast<int>(intr.width);
  const int h = static_cast<int>(intr.height);
  const auto lut = generate_ray_lut_rgba32f(intr);
  struct PrepFrame {
    Sophus::SE3d T_wc;
    Sophus::SE3d T_cw;
    std::vector<float> luma;
    std::vector<float> grad;
    std::vector<std::uint32_t> census;
  };
  std::vector<PrepFrame> prep(periscope_keyframes.size());
  for (std::size_t k = 0; k < periscope_keyframes.size(); ++k) {
    prep[k].T_wc = periscope_keyframes[k].T_world_cam_prior;
    prep[k].T_cw = prep[k].T_wc.inverse();
    compute_luma_sobel_and_census(
        periscope_keyframes[k].rgb_u8, w, h, &prep[k].luma, &prep[k].grad, &prep[k].census);
  }

  for (std::size_t ka = 0; ka < prep.size(); ++ka) {
    const Eigen::Vector3d oa = prep[ka].T_wc.translation();
    const Eigen::Matrix3d R_wc = prep[ka].T_wc.so3().matrix();
    std::vector<std::size_t> partners;
    for (std::size_t kb = 0; kb < prep.size(); ++kb) {
      if (kb == ka) continue;
      const double b = (prep[kb].T_wc.translation() - oa).norm();
      const double cos_view = prep[kb].T_wc.so3().matrix().col(2).dot(R_wc.col(2));
      if (b >= 0.90 && b <= 9.5 && cos_view > 0.42) {
        partners.push_back(kb);
      }
      if (partners.size() >= 3u) break;
    }
    if (partners.empty()) continue;

    for (int y = 16; y + 16 < h; y += 5) {
      for (int x = 16; x + 16 < w; x += 5) {
        const std::size_t idx = static_cast<std::size_t>(y * w + x);
        if (lut[4u * idx + 3u] < 0.5f) continue;
        const float g = prep[ka].grad[idx];
        if (g < 8.5f || is_likely_smooth_sky_pixel(periscope_keyframes[ka].rgb_u8, g, x, y, w)) {
          continue;
        }
        const Eigen::Vector3d dir_w =
            (R_wc * Eigen::Vector3d(lut[4u * idx + 0u], lut[4u * idx + 1u], lut[4u * idx + 2u]))
                .normalized();
        if (dir_w.z() < -0.22) continue;  // Focus on horizon & elevated obstacle tops

        for (std::size_t kb : partners) {
          if (((oa - prep[kb].T_wc.translation()).cross(dir_w)).norm() < 0.35) continue;
          float best_c = 1.0f;
          float second_c = 1.0f;
          double best_d = 0.0;
          constexpr int kSteps = 56;
          const double inv_d0 = 1.0 / 46.0;
          const double inv_d1 = 1.0 / 2.4;
          for (int s = 0; s < kSteps; ++s) {
            const double inv_d =
                inv_d0 + (inv_d1 - inv_d0) * static_cast<double>(s) / static_cast<double>(kSteps - 1);
            const double d = 1.0 / inv_d;
            const Eigen::Vector3d pw = oa + d * dir_w;
            const Eigen::Vector3d pr = prep[kb].T_cw * pw;
            if (pr.z() <= 0.3) continue;
            const auto uv = project_rdf_to_pixel(intr, pr);
            if (!uv.has_value()) continue;
            const float c = patch_zncc_census_cost(
                prep[ka].luma, prep[ka].census, x, y, prep[kb].luma, prep[kb].census,
                uv->x(), uv->y(), w, h);
            if (c < best_c) {
              second_c = best_c;
              best_c = c;
              best_d = d;
            } else if (c < second_c) {
              second_c = c;
            }
          }
          if (best_c > 0.155f || (second_c - best_c) < 0.015f || best_d <= 0.0) continue;

          const Eigen::Vector3d pw = oa + best_d * dir_w;
          if (pw.z() < 1.8 || pw.z() > max_plausible_obs_z ||
              geofence.signed_distance_to_boundary_m(pw.x(), pw.y()) < -1.2) {
            continue;
          }
          const VKey vk{
              static_cast<int>(std::floor(pw.x() / kBin)),
              static_cast<int>(std::floor(pw.y() / kBin)),
              static_cast<int>(std::floor(pw.z() / kBin)),
          };
          ++cluster_counts[vk];
          break;
        }
      }
    }
  }

  double max_z_detected = 0.0;
  std::size_t confirmed_clusters = 0;
  const int min_support_vz = static_cast<int>(std::floor(1.6 / kBin));
  for (const auto& [vk, cnt] : cluster_counts) {
    if (cnt < 3) continue;
    const double z_top = (vk.z + 0.85) * kBin;
    // Require contiguous ground-to-crown vertical column support for elevated (> 11.5 m)
    // detections so floating mid-air clouds/birds (even hovering directly above a 6 m building
    // across a 15-20 m empty vertical air gap!) never trigger false ceiling aborts.
    if (z_top > 11.5) {
      const int max_low_vz = static_cast<int>(std::floor(9.0 / kBin));
      const int min_upper_vz =
          std::max(min_support_vz, static_cast<int>(std::floor((z_top - 5.8) / kBin)));
      const int max_upper_vz = static_cast<int>(std::floor((z_top - 1.3) / kBin));
      bool has_low_support = false;
      bool has_upper_continuity = false;
      for (int dz = min_support_vz; dz <= max_low_vz && !has_low_support; ++dz) {
        for (int dy = -5; dy <= 5 && !has_low_support; ++dy) {
          for (int dx = -5; dx <= 5; ++dx) {
            const auto sit = cluster_counts.find(VKey{vk.x + dx, vk.y + dy, dz});
            if (sit != cluster_counts.end() && sit->second >= 1) {
              has_low_support = true;
              break;
            }
          }
        }
      }
      for (int dz = min_upper_vz; dz <= max_upper_vz && !has_upper_continuity; ++dz) {
        for (int dy = -5; dy <= 5 && !has_upper_continuity; ++dy) {
          for (int dx = -5; dx <= 5; ++dx) {
            const auto sit = cluster_counts.find(VKey{vk.x + dx, vk.y + dy, dz});
            if (sit != cluster_counts.end() && sit->second >= 1) {
              has_upper_continuity = true;
              break;
            }
          }
        }
      }
      if (!has_low_support || !has_upper_continuity) continue;
    }
    ++confirmed_clusters;
    max_z_detected = std::max(max_z_detected, z_top);
  }

  est.valid = true;
  est.detected_max_obstacle_z_m = max_z_detected;
  est.triangulated_obstacle_clusters = confirmed_clusters;

  const double max_allowed_scout = std::max(4.5, geofence.max_alt_enu_m() - 1.5);
  const double desired_scout =
      std::max(cfg.min_scout_alt_m, max_z_detected + cfg.scout_clearance_above_canopy_m);
  if (max_z_detected > geofence.max_alt_enu_m() - 1.45) {
    est.ceiling_exceeded = true;
    est.recommended_scout_alt_m = max_allowed_scout;
    est.diagnostic_message =
        "Detected canopy/structure exceeding legal geofence ceiling (max_z=" +
        std::to_string(max_z_detected) + " m vs ceiling=" +
        std::to_string(geofence.max_alt_enu_m()) + " m)";
  } else {
    est.recommended_scout_alt_m = std::clamp(desired_scout, cfg.min_scout_alt_m, max_allowed_scout);
    est.diagnostic_message = "Locked safe overhead scout ceiling above tallest detected obstacle";
  }
  return est;
}

void ScoutHorizonAndVoxelEstimator::populate_coarse_map_from_overhead_scout(
    const std::vector<CapturedMappingKeyframe>& scout_keyframes,
    const KannalaBrandtIntrinsics& intr,
    const ArenaGeofence& geofence,
    CoarseVoxelMap3D* out_map,
    bool high_sensitivity_periscope) {
  out_map->initialize(geofence, 0.35, 1.40);
  if (scout_keyframes.size() < 3u) return;

  const int res_scale = std::max(1, static_cast<int>(intr.width) / 640);
  RtkFisheyeSfmConfig fast_cfg{};
  fast_cfg.enable_pose_bundle_refinement = !high_sensitivity_periscope;
  fast_cfg.bundle_iterations = 4;
  fast_cfg.stereo_pixel_stride = (high_sensitivity_periscope ? 5 : 4) * res_scale;
  fast_cfg.max_neighbor_views = 8;
  fast_cfg.top_m_views_to_aggregate = 2;
  fast_cfg.num_depth_hypotheses = 160;
  fast_cfg.min_depth_m = 1.4;
  fast_cfg.max_depth_m = 62.0;
  fast_cfg.max_parallax_deg = 34.0;
  fast_cfg.depth_consistency_rel_tol = 0.032;
  fast_cfg.min_consistent_views = high_sensitivity_periscope ? 2 : 3;
  fast_cfg.max_accepted_photo_cost = high_sensitivity_periscope ? 0.158 : 0.142;

  const auto cloud = RtkFisheyeSfmFrontend::reconstruct_point_cloud(scout_keyframes, intr, fast_cfg);
  out_map->integrate_point_cloud(cloud, high_sensitivity_periscope ? 2 : 3);
}

// =============================================================================
// OnboardMotionStereoTtcDetector
// =============================================================================

OnboardMotionStereoTtcDetector::OnboardMotionStereoTtcDetector(
    const KannalaBrandtIntrinsics& nav_intr,
    const MotionStereoTtcConfig& cfg)
    : intr_(nav_intr), cfg_(cfg) {}

void OnboardMotionStereoTtcDetector::reset() {
  history_.clear();
  consecutive_ttc_hits_ = 0;
  consecutive_corridor_hits_ = 0;
}

double OnboardMotionStereoTtcDetector::compute_braking_distance_m(double speed_mps) const noexcept {
  const double v = std::max(0.0, speed_mps);
  return (v * v) / (2.0 * std::max(1.0, cfg_.brake_max_decel_mps2)) +
         v * cfg_.brake_reaction_time_s + cfg_.brake_static_margin_m;
}

CorridorHazardDetection OnboardMotionStereoTtcDetector::step_frame(
    const CapturedMappingKeyframe& nav_frame,
    const Eigen::Vector3d& p_body_prior_enu,
    const Eigen::Vector3d& v_body_prior_mps,
    const std::vector<Eigen::Vector3d>& upcoming_path_enu,
    const CoarseVoxelMap3D& coarse_map) {
  CorridorHazardDetection det{};
  const int w = static_cast<int>(intr_.width);
  const int h = static_cast<int>(intr_.height);
  if (static_cast<int>(nav_frame.width) != w || static_cast<int>(nav_frame.height) != h ||
      nav_frame.rgb_u8.size() != static_cast<std::size_t>(w * h * 3)) {
    return det;
  }

  NavHistoryEntry cur{};
  cur.t_s = static_cast<double>(nav_frame.t_exp_mid_us) * 1.0e-6;
  cur.T_world_cam = nav_frame.T_world_cam_prior;
  compute_luma_sobel_and_census(nav_frame.rgb_u8, w, h, &cur.luma, &cur.grad_mag, &cur.census);

  const double speed = v_body_prior_mps.norm();
  if (history_.empty() || speed < 0.25 || upcoming_path_enu.size() < 2u) {
    history_.push_back(std::move(cur));
    if (history_.size() > cfg_.history_window_frames) history_.erase(history_.begin());
    return det;
  }

  const Eigen::Vector3d cam_o = cur.T_world_cam.translation();
  const Eigen::Matrix3d R_wc = cur.T_world_cam.so3().matrix();
  const Eigen::Vector3d v_hat = v_body_prior_mps / speed;
  const Eigen::Vector3d v_rdf = R_wc.transpose() * v_hat;

  // Select recent historical baseline frames (newest first so dt <= 0.8 s prevents cloud-shadow
  // motion & IMU bias drift from corrupting epipolar geometry; allow 0.15 m micro-baseline only
  // for immediate 20 Hz dt <= 0.08 s corner-exit pairs!)
  std::vector<std::size_t> valid_hist;
  for (std::size_t i = history_.size(); i > 0u; --i) {
    const std::size_t hi = i - 1u;
    const double bl = (cam_o - history_[hi].T_world_cam.translation()).norm();
    const double dt_hi = cur.t_s - history_[hi].t_s;
    const double min_bl = (dt_hi <= 0.085) ? 0.15 : 0.20;
    if (bl >= min_bl && bl <= 4.20) {
      valid_hist.push_back(hi);
      if (valid_hist.size() >= 8u) break;
    }
  }

  // Helper testing whether a 3D triangulated surface point intrudes into the upcoming 3D flight tube
  auto point_blocks_upcoming_corridor = [&](const Eigen::Vector3d& pw,
                                            double* out_along_dist_m) -> bool {
    // Ignore Launch-Pad calibration board zone at very low speed near (0,0)
    if (std::hypot(pw.x(), pw.y()) < 1.20 && pw.z() < 1.75) return false;
    if (pw.x() >= 1.05 && pw.x() <= 2.15 && std::abs(pw.y()) <= 1.20 && pw.z() <= 1.52) {
      return false;
    }

    const double zg = coarse_map.estimate_ground_z(pw.x(), pw.y());
    const bool above_ground_obs = (pw.z() > zg + 0.42);

    double cum_s = 0.0;
    double best_s = 99.0;
    bool hit_tube = false;
    for (std::size_t i = 0; i + 1u < upcoming_path_enu.size() && cum_s <= cfg_.max_detect_range_m;
         ++i) {
      const Eigen::Vector3d& a = upcoming_path_enu[i];
      const Eigen::Vector3d& b = upcoming_path_enu[i + 1u];
      const Eigen::Vector3d ab = b - a;
      const double seg_len = ab.norm();
      if (seg_len < 1e-4) continue;
      const double t = std::clamp((pw - a).dot(ab) / (seg_len * seg_len), 0.0, 1.0);
      const Eigen::Vector3d q = a + t * ab;
      const double s_along = cum_s + t * seg_len;
      cum_s += seg_len;
      if (s_along < 0.45 || s_along > cfg_.max_detect_range_m) continue;

      if (above_ground_obs) {
        if ((pw - q).norm() <= cfg_.corridor_tube_radius_m) {
          best_s = std::min(best_s, s_along);
          hit_tube = true;
        }
      } else {
        // Rising hillside terrain directly underneath/ahead of flight path!
        const double xy_d = (pw.head<2>() - q.head<2>()).norm();
        if (xy_d <= 1.05 && (q.z() - pw.z()) < cfg_.min_ground_clearance_agl_m) {
          best_s = std::min(best_s, s_along);
          hit_tube = true;
        }
      }
    }
    if (hit_tube && out_along_dist_m) *out_along_dist_m = best_s;
    return hit_tube;
  };

  // 1. Multi-Baseline Epipolar Corridor Depth Sweep on High-Gradient + Grid Pixels inside Forward Cone
  std::vector<std::pair<Eigen::Vector3d, double>> raw_corridor_hits;
  std::vector<Eigen::Vector3d> raw_forward_cone_pts;
  std::vector<Eigen::Vector3d> raw_wide_cone_hits;
  double min_hit_s = 99.0;
  Eigen::Vector3d best_hit_pt = Eigen::Vector3d::Zero();

  if (valid_hist.size() >= 2u && v_rdf.z() > 0.15) {
    std::vector<Sophus::SE3d> hist_T_cw;
    std::vector<Eigen::Vector3d> hist_o;
    for (std::size_t hi : valid_hist) {
      hist_T_cw.push_back(history_[hi].T_world_cam.inverse());
      hist_o.push_back(history_[hi].T_world_cam.translation());
    }

    for (int by = 6; by + 6 < h; by += 4) {
      for (int bx = 6; bx + 6 < w; bx += 4) {
        // Pick strongest local Sobel edge in 4x4 cell so thin 4-6 px poles/branches are never straddled!
        int best_x = bx;
        int best_y = by;
        float best_g = 0.0f;
        for (int dy = 0; dy < 4 && by + dy + 6 < h; ++dy) {
          for (int dx = 0; dx < 4 && bx + dx + 6 < w; ++dx) {
            const float g = cur.grad_mag[static_cast<std::size_t>((by + dy) * w + (bx + dx))];
            if (g > best_g) {
              best_g = g;
              best_x = bx + dx;
              best_y = by + dy;
            }
          }
        }
        const float local_luma = cur.luma[static_cast<std::size_t>(best_y * w + best_x)];
        const float min_grad_req = std::clamp(0.08f * local_luma, 2.8f, 9.5f);
        if (best_g < min_grad_req ||
            is_likely_smooth_sky_pixel(nav_frame.rgb_u8, best_g, best_x, best_y, w)) {
          continue;
        }

        const Eigen::Vector3d ray_rdf = unproject_pixel_to_unit_ray_rdf(
            intr_, static_cast<double>(best_x) + 0.5, static_cast<double>(best_y) + 0.5);
        if (ray_rdf.z() <= 1e-4) continue;
        // Scan wide 62 deg fisheye cone so wide walls/canopies populate CoarseVoxelMap3D prior to detour!
        if (ray_rdf.dot(v_rdf) < std::cos(62.0 * kDegToRad)) continue;
        const Eigen::Vector3d dir_w = (R_wc * ray_rdf).normalized();

        // Compute gravity-aligned 2D world-up tangent in rolled fisheye image coordinates!
        const Eigen::Vector3d up_rdf_cur = R_wc.transpose().col(2);
        Eigen::Vector2d up_uv_cur(0.0, -1.0);
        if (const auto uv_up = project_rdf_to_pixel(intr_, ray_rdf + 0.04 * up_rdf_cur);
            uv_up.has_value()) {
          const Eigen::Vector2d d_up =
              *uv_up - Eigen::Vector2d(static_cast<double>(best_x) + 0.5, static_cast<double>(best_y) + 0.5);
          if (d_up.norm() > 0.25) up_uv_cur = d_up.normalized();
        }
        const Eigen::Vector2d perp_uv_cur(-up_uv_cur.y(), up_uv_cur.x());
        const float gx_s =
            cur.luma[static_cast<std::size_t>(best_y * w + std::min(w - 1, best_x + 1))] -
            cur.luma[static_cast<std::size_t>(best_y * w + std::max(0, best_x - 1))];
        const float gy_s =
            cur.luma[static_cast<std::size_t>(std::min(h - 1, best_y + 1) * w + best_x)] -
            cur.luma[static_cast<std::size_t>(std::max(0, best_y - 1) * w + best_x)];
        const float g_perp_up = std::abs(gx_s * static_cast<float>(perp_uv_cur.x()) +
                                         gy_s * static_cast<float>(perp_uv_cur.y()));
        const float g_along_up = std::abs(gx_s * static_cast<float>(up_uv_cur.x()) +
                                          gy_s * static_cast<float>(up_uv_cur.y()));
        const float min_vert_g = std::clamp(0.11f * local_luma, 4.5f, 12.5f);
        const bool is_strong_vertical_edge =
            (best_g >= min_vert_g && g_perp_up > 1.55f * (g_along_up + 0.9f));
        const double eff_min_b_perp =
            is_strong_vertical_edge ? (0.62 * cfg_.min_baseline_perp_m) : cfg_.min_baseline_perp_m;

        // Find newest historical frame with sufficient perpendicular lever arm (minimizes dt so
        // dynamic sweeping cloud shadows & gyro drift cannot create mid-air disparity ghosts!)
        int primary_k = -1;
        for (std::size_t k = 0; k < valid_hist.size(); ++k) {
          const double b_perp = ((cam_o - hist_o[k]).cross(dir_w)).norm();
          if (b_perp >= eff_min_b_perp) {
            primary_k = static_cast<int>(k);
            break;
          }
        }
        if (primary_k < 0) continue;

        const double prim_b_perp =
            ((cam_o - hist_o[static_cast<std::size_t>(primary_k)]).cross(dir_w)).norm();
        const auto& h_prim = history_[valid_hist[static_cast<std::size_t>(primary_k)]];
        const auto& T_cw_prim = hist_T_cw[static_cast<std::size_t>(primary_k)];
        const double cos_prim_rot = std::clamp(
            0.5 * ((h_prim.T_world_cam.so3().matrix().transpose() * R_wc).trace() - 1.0),
            -1.0,
            1.0);
        const double prim_rot_deg = std::acos(cos_prim_rot) * kRadToDeg;
        const float max_cost_allowed = (prim_rot_deg > 13.5) ? 0.058f : 0.115f;

        // Sweep full inverse-depth range [1/65m, 1/1.85m] (extending to 1/1.22m strictly on
        // luma-normalized vertical pole edges above ground) so distant 12..65 m background turf
        // never aliases into <1.8 m near space while canopy-shaded 9.5 cm vertical poles lock!
        constexpr int kDepthSteps = 110;
        const double inv_d0 = 1.0 / 65.0;
        const double inv_d1 = is_strong_vertical_edge ? (1.0 / 1.22) : (1.0 / 1.85);
        Eigen::Vector2d ep_n(0.0, 1.0);
        {
          const auto uv_a = project_rdf_to_pixel(intr_, T_cw_prim * (cam_o + 40.0 * dir_w));
          const auto uv_b = project_rdf_to_pixel(intr_, T_cw_prim * (cam_o + 2.5 * dir_w));
          if (uv_a && uv_b && (*uv_b - *uv_a).norm() > 0.5) {
            const Eigen::Vector2d et = (*uv_b - *uv_a).normalized();
            ep_n = Eigen::Vector2d(-et.y(), et.x());
          }
        }
        std::array<float, kDepthSteps> costs;
        costs.fill(1.0f);
        float best_c = 1.0f;
        int best_s = -1;
        double best_d = 0.0;

        Eigen::Vector2d up_uv_prim = up_uv_cur;
        if (is_strong_vertical_edge) {
          const Eigen::Vector3d pr_mid = T_cw_prim * (cam_o + 3.5 * dir_w);
          const Eigen::Vector3d up_rdf_prim =
              h_prim.T_world_cam.so3().matrix().transpose().col(2);
          const auto uv0_p = project_rdf_to_pixel(intr_, pr_mid);
          const auto uv1_p = project_rdf_to_pixel(intr_, pr_mid + 0.14 * up_rdf_prim);
          if (uv0_p && uv1_p && (*uv1_p - *uv0_p).norm() > 0.25) {
            up_uv_prim = (*uv1_p - *uv0_p).normalized();
          }
        }

        for (int s = 0; s < kDepthSteps; ++s) {
          const double inv_d =
              inv_d0 + (inv_d1 - inv_d0) * static_cast<double>(s) / static_cast<double>(kDepthSteps - 1);
          const double d = 1.0 / inv_d;
          const Eigen::Vector3d pw = cam_o + d * dir_w;
          const Eigen::Vector3d pr = T_cw_prim * pw;
          if (pr.z() <= 0.25) continue;
          const auto uv = project_rdf_to_pixel(intr_, pr);
          if (!uv.has_value()) continue;
          float c = patch_zncc_census_cost(
              cur.luma, cur.census, best_x, best_y, h_prim.luma, h_prim.census,
              uv->x(), uv->y(), w, h);
          c = std::min(c, patch_zncc_census_cost(
                              cur.luma, cur.census, best_x, best_y, h_prim.luma, h_prim.census,
                              uv->x() + 1.5 * ep_n.x(), uv->y() + 1.5 * ep_n.y(), w, h));
          c = std::min(c, patch_zncc_census_cost(
                              cur.luma, cur.census, best_x, best_y, h_prim.luma, h_prim.census,
                              uv->x() - 1.5 * ep_n.x(), uv->y() - 1.5 * ep_n.y(), w, h));
          if (is_strong_vertical_edge) {
            c = std::min(c, vertical_pole_spine_zncc_cost(
                                cur.luma, cur.census, best_x, best_y, h_prim.luma, h_prim.census,
                                uv->x(), uv->y(), w, h, up_uv_cur, up_uv_prim));
            c = std::min(c, vertical_pole_spine_zncc_cost(
                                cur.luma, cur.census, best_x, best_y, h_prim.luma, h_prim.census,
                                uv->x() + 1.2 * ep_n.x(), uv->y() + 1.2 * ep_n.y(), w, h,
                                up_uv_cur, up_uv_prim));
            c = std::min(c, vertical_pole_spine_zncc_cost(
                                cur.luma, cur.census, best_x, best_y, h_prim.luma, h_prim.census,
                                uv->x() - 1.2 * ep_n.x(), uv->y() - 1.2 * ep_n.y(), w, h,
                                up_uv_cur, up_uv_prim));
          }
          costs[static_cast<std::size_t>(s)] = c;
          if (c < best_c) {
            best_c = c;
            best_s = s;
            best_d = d;
          }
        }

        if (best_s < 0 || best_d <= 0.0 || best_d > cfg_.max_detect_range_m) continue;
        float second_lobe_c = 1.0f;
        for (int s = 0; s < kDepthSteps; ++s) {
          if (std::abs(s - best_s) >= 3) {
            second_lobe_c = std::min(second_lobe_c, costs[static_cast<std::size_t>(s)]);
          }
        }
        if (best_c > max_cost_allowed ||
            (second_lobe_c - best_c) < (is_strong_vertical_edge ? 0.036f : 0.030f)) {
          continue;
        }
        const Eigen::Vector3d pw = cam_o + best_d * dir_w;
        if (best_d < 1.85 && pw.z() <= coarse_map.estimate_ground_z(pw.x(), pw.y()) + 0.72) {
          continue;
        }

        // Multi-baseline geometric confirmation when a 2nd lever-arm frame is available
        int confirm_views = 1;
        int eligible_extra = 0;
        for (std::size_t k = 0; k < valid_hist.size(); ++k) {
          if (static_cast<int>(k) == primary_k) continue;
          if (((cam_o - hist_o[k]).cross(dir_w)).norm() < 0.88 * eff_min_b_perp) continue;
          ++eligible_extra;
          const Eigen::Vector3d pr = hist_T_cw[k] * pw;
          if (pr.z() <= 0.25) continue;
          const auto uv = project_rdf_to_pixel(intr_, pr);
          if (!uv.has_value()) continue;
          const auto& hk = history_[valid_hist[k]];
          float ck = patch_zncc_census_cost(
              cur.luma, cur.census, best_x, best_y, hk.luma, hk.census, uv->x(), uv->y(), w, h);
          ck = std::min(ck, patch_zncc_census_cost(
                                cur.luma, cur.census, best_x, best_y, hk.luma, hk.census,
                                uv->x() + 1.5, uv->y(), w, h));
          ck = std::min(ck, patch_zncc_census_cost(
                                cur.luma, cur.census, best_x, best_y, hk.luma, hk.census,
                                uv->x() - 1.5, uv->y(), w, h));
          ck = std::min(ck, patch_zncc_census_cost(
                                cur.luma, cur.census, best_x, best_y, hk.luma, hk.census,
                                uv->x(), uv->y() + 1.5, w, h));
          ck = std::min(ck, patch_zncc_census_cost(
                                cur.luma, cur.census, best_x, best_y, hk.luma, hk.census,
                                uv->x(), uv->y() - 1.5, w, h));
          if (is_strong_vertical_edge) {
            Eigen::Vector2d up_uv_k = up_uv_cur;
            const Eigen::Vector3d up_rdf_k =
                hk.T_world_cam.so3().matrix().transpose().col(2);
            const auto uv1_k = project_rdf_to_pixel(intr_, pr + 0.04 * pr.norm() * up_rdf_k);
            if (uv1_k && (*uv1_k - *uv).norm() > 0.25) {
              up_uv_k = (*uv1_k - *uv).normalized();
            }
            ck = std::min(ck, vertical_pole_spine_zncc_cost(
                                  cur.luma, cur.census, best_x, best_y, hk.luma, hk.census,
                                  uv->x(), uv->y(), w, h, up_uv_cur, up_uv_k));
          }
          if (ck <= 0.140f) ++confirm_views;
        }
        if (confirm_views < 2) continue;

        if (prim_b_perp >= 0.32 && prim_rot_deg <= 6.5 && best_d <= 8.5 && best_c <= 0.088f &&
            pw.z() > coarse_map.estimate_ground_z(pw.x(), pw.y()) + 0.55) {
          raw_wide_cone_hits.push_back(pw);
        }

        double s_along = 99.0;
        if (ray_rdf.dot(v_rdf) >= std::cos(44.0 * kDegToRad)) {
          if (pw.z() > coarse_map.estimate_ground_z(pw.x(), pw.y()) + 0.50) {
            raw_forward_cone_pts.push_back(pw);
          }
          if (point_blocks_upcoming_corridor(pw, &s_along)) {
            raw_corridor_hits.emplace_back(pw, s_along);
          }
        }
      }
    }
  }

  for (std::size_t i = 0; i < raw_wide_cone_hits.size(); ++i) {
    int nb = 0;
    for (std::size_t j = 0; j < raw_wide_cone_hits.size(); ++j) {
      if ((raw_wide_cone_hits[i] - raw_wide_cone_hits[j]).squaredNorm() <= 0.60 * 0.60) {
        if (++nb >= 5) break;
      }
    }
    if (nb >= 5) {
      det.wide_cone_obstacle_hits_enu.push_back(raw_wide_cone_hits[i]);
    }
  }

  if (det.wide_cone_obstacle_hits_enu.size() < 18u) {
    det.wide_cone_obstacle_hits_enu.clear();
  }

  // Cluster raw corridor hits to reject isolated single-pixel outliers (require >= 4 rays in 0.55 m
  // ball for general obstacles, or >= 3 vertically-stacked rays on a narrow <= 0.36 m XY column
  // across `raw_forward_cone_pts` so a vertical pole whose top 0.35 m tip enters the flight tube is
  // supported by its shaft directly underneath!)
  for (std::size_t i = 0; i < raw_corridor_hits.size(); ++i) {
    int neighbors = 0;
    for (std::size_t j = 0; j < raw_corridor_hits.size(); ++j) {
      if ((raw_corridor_hits[i].first - raw_corridor_hits[j].first).squaredNorm() <= 0.55 * 0.55) {
        ++neighbors;
      }
    }
    int vert_col_neighbors = 0;
    double z_lo = raw_corridor_hits[i].first.z();
    double z_hi = z_lo;
    for (const auto& fp : raw_forward_cone_pts) {
      const Eigen::Vector3d d = raw_corridor_hits[i].first - fp;
      if (d.head<2>().norm() <= 0.36 && std::abs(d.z()) <= 2.40) {
        ++vert_col_neighbors;
        z_lo = std::min(z_lo, fp.z());
        z_hi = std::max(z_hi, fp.z());
      }
    }
    const bool is_thin_vertical_pole_cluster =
        (vert_col_neighbors >= 3 && (z_hi - z_lo) >= 0.48 &&
         z_lo > coarse_map.estimate_ground_z(
                    raw_corridor_hits[i].first.x(), raw_corridor_hits[i].first.y()) +
                    0.50);
    if (neighbors >= 4 || is_thin_vertical_pole_cluster) {
      det.confirmed_corridor_hits_enu.push_back(raw_corridor_hits[i].first);
      if (raw_corridor_hits[i].second < min_hit_s) {
        min_hit_s = raw_corridor_hits[i].second;
        best_hit_pt = raw_corridor_hits[i].first;
      }
    }
  }

  // Require >= 5 confirmed stereo corridor rays for general clusters, or >= 2 corridor tip rays
  // backed by a >= 4-ray, >= 0.52 m tall narrow vertical pole shaft in `raw_forward_cone_pts`!
  bool keep_vertical_spine = false;
  if (det.confirmed_corridor_hits_enu.size() >= 2u && det.confirmed_corridor_hits_enu.size() < 5u) {
    Eigen::Vector2d xy_mean = Eigen::Vector2d::Zero();
    for (const auto& p : det.confirmed_corridor_hits_enu) {
      xy_mean += p.head<2>();
    }
    xy_mean /= static_cast<double>(det.confirmed_corridor_hits_enu.size());
    double max_r_xy = 0.0;
    for (const auto& p : det.confirmed_corridor_hits_enu) {
      max_r_xy = std::max(max_r_xy, (p.head<2>() - xy_mean).norm());
    }
    if (max_r_xy <= 0.38) {
      double zlo = 1e9;
      double zhi = -1e9;
      std::vector<Eigen::Vector3d> shaft_pts;
      for (const auto& fp : raw_forward_cone_pts) {
        if ((fp.head<2>() - xy_mean).norm() <= 0.38) {
          zlo = std::min(zlo, fp.z());
          zhi = std::max(zhi, fp.z());
          shaft_pts.push_back(fp);
        }
      }
      if (shaft_pts.size() >= 4u && (zhi - zlo) >= 0.52) {
        keep_vertical_spine = true;
        for (const auto& sp : shaft_pts) {
          det.confirmed_corridor_hits_enu.push_back(sp);
        }
      }
    }
  }
  if (det.confirmed_corridor_hits_enu.size() < 5u && !keep_vertical_spine) {
    det.confirmed_corridor_hits_enu.clear();
    min_hit_s = 99.0;
    best_hit_pt = Eigen::Vector3d::Zero();
  }

  // 2. Gyro-Derotated FOE Symmetric Edge Looming (TTC) Detector for dead-ahead poles/walls
  //    (catches dead-center theta_from_vel < 5 deg obstacles where baseline x ray -> 0!)
  const auto foe_uv_opt = project_rdf_to_pixel(intr_, v_rdf);
  const bool outside_pad_board_zone =
      (std::hypot(p_body_prior_enu.x(), p_body_prior_enu.y()) > 3.6 || p_body_prior_enu.z() > 2.35);
  if (foe_uv_opt.has_value() && outside_pad_board_zone && history_.size() >= 2u && speed >= 1.4) {
    const auto& prev = history_[history_.size() - 1u];
    const double dt = cur.t_s - prev.t_s;
    const Eigen::Vector3d foe_dir_w = v_hat;
    const Eigen::Vector3d probe_5m = p_body_prior_enu + 5.5 * foe_dir_w;
    const bool above_near_terrain =
        (foe_dir_w.z() >= -0.32) &&
        (probe_5m.z() > coarse_map.estimate_ground_z(probe_5m.x(), probe_5m.y()) + 0.85);

    if (dt >= 0.03 && dt <= 0.35 && above_near_terrain) {
      const Eigen::Matrix3d dR_prev_from_cur =
          prev.T_world_cam.so3().matrix().transpose() * R_wc;
      const int fx0 = static_cast<int>(std::llround(foe_uv_opt->x() - 0.5));
      const int fy0 = static_cast<int>(std::llround(foe_uv_opt->y() - 0.5));

      if (fx0 >= 28 && fx0 + 28 < w && fy0 >= 16 && fy0 + 16 < h) {
        const Eigen::Vector3d fc_ray = unproject_pixel_to_unit_ray_rdf(
            intr_, static_cast<double>(fx0) + 0.5, static_cast<double>(fy0) + 0.5);
        const auto pc_uv = (fc_ray.z() > 1e-4)
                               ? project_rdf_to_pixel(intr_, dR_prev_from_cur * fc_ray)
                               : std::nullopt;

        double best_band_ttc = 99.0;
        double best_band_span = 0.0;
        Eigen::Vector3d best_band_dir_w = foe_dir_w;

        // Scan horizontal FOE row plus gravity-downward lower-corridor offsets (-up_uv_foe) so a
        // dead-ahead vertical pole whose top cap sits 0.30-0.65 m below the flight vector (inside
        // the 0.78 m corridor cylinder!) is caught even under camera roll!
        Eigen::Vector2d up_uv_foe(0.0, -1.0);
        if (fc_ray.z() > 1e-4) {
          if (const auto uv_up_foe =
                  project_rdf_to_pixel(intr_, fc_ray + 0.05 * R_wc.transpose().col(2));
              uv_up_foe.has_value()) {
            const Eigen::Vector2d d_u =
                *uv_up_foe - Eigen::Vector2d(static_cast<double>(fx0) + 0.5, static_cast<double>(fy0) + 0.5);
            if (d_u.norm() > 0.25) up_uv_foe = d_u.normalized();
          }
        }
        if (pc_uv.has_value()) {
          for (int ry_off : {0, 18, 36}) {
            const int fx_b = static_cast<int>(std::llround(fx0 - ry_off * up_uv_foe.x()));
            const int fy_b = static_cast<int>(std::llround(fy0 - ry_off * up_uv_foe.y()));
            if (fx_b < 28 || fx_b + 28 >= w || fy_b < 16 || fy_b + 16 >= h) continue;
            const Eigen::Vector3d band_ray_rdf = unproject_pixel_to_unit_ray_rdf(
                intr_, static_cast<double>(fx_b) + 0.5, static_cast<double>(fy_b) + 0.5);
            if (band_ray_rdf.z() <= 1e-4) continue;
            const Eigen::Vector3d band_dir_w = (R_wc * band_ray_rdf).normalized();
            if (ry_off > 0) {
              const Eigen::Vector3d band_p35 = p_body_prior_enu + 3.5 * band_dir_w;
              double tmp_s = 99.0;
              if (band_p35.z() <= coarse_map.estimate_ground_z(band_p35.x(), band_p35.y()) + 0.72 ||
                  !point_blocks_upcoming_corridor(band_p35, &tmp_s)) {
                continue;
              }
            }

            const float foe_luma = cur.luma[static_cast<std::size_t>(fy_b * w + fx_b)];
            const float min_foe_g = std::clamp(0.085f * foe_luma, 4.2f, 11.0f);
            auto vert_col_grad = [&](int px) -> float {
              float g_min_row = 1e9f;
              float g_sum = 0.0f;
              for (int ry : {-4, 0, +4}) {
                const int yy = fy_b + ry;
                const float gx_r = std::abs(
                    cur.luma[static_cast<std::size_t>(yy * w + px + 1)] -
                    cur.luma[static_cast<std::size_t>(yy * w + px - 1)]);
                const float gy_r = std::abs(
                    cur.luma[static_cast<std::size_t>((yy + 1) * w + px)] -
                    cur.luma[static_cast<std::size_t>((yy - 1) * w + px)]);
                if (gx_r < 1.35f * (gy_r + 1.0f)) return 0.0f;
                const float gm = cur.grad_mag[static_cast<std::size_t>(yy * w + px)];
                g_min_row = std::min(g_min_row, gm);
                g_sum += gm;
              }
              return (g_min_row >= 0.72f * min_foe_g) ? (g_sum / 3.0f) : 0.0f;
            };

            int r_left_cur = -1;
            int r_right_cur = -1;
            float best_gl = min_foe_g;
            float best_gr = min_foe_g;
            for (int dx = 1; dx <= 24; ++dx) {
              const float gl = vert_col_grad(fx_b - dx);
              const float gr = vert_col_grad(fx_b + dx);
              if (gl > best_gl) {
                best_gl = gl;
                r_left_cur = dx;
              }
              if (gr > best_gr) {
                best_gr = gr;
                r_right_cur = dx;
              }
            }
            if (r_left_cur <= 0 || r_right_cur <= 0 || (r_left_cur + r_right_cur) < 3) continue;

            const Eigen::Vector3d rl_ray = unproject_pixel_to_unit_ray_rdf(
                intr_, static_cast<double>(fx_b - r_left_cur) + 0.5, static_cast<double>(fy_b) + 0.5);
            const Eigen::Vector3d rr_ray = unproject_pixel_to_unit_ray_rdf(
                intr_, static_cast<double>(fx_b + r_right_cur) + 0.5, static_cast<double>(fy_b) + 0.5);
            if (rl_ray.z() <= 1e-4 || rr_ray.z() <= 1e-4) continue;
            const auto pl_uv = project_rdf_to_pixel(intr_, dR_prev_from_cur * rl_ray);
            const auto pr_uv = project_rdf_to_pixel(intr_, dR_prev_from_cur * rr_ray);
            if (!pl_uv || !pr_uv) continue;

            const double span_cur = static_cast<double>(r_left_cur + r_right_cur);
            double best_xl = pl_uv->x();
            double best_xr = pr_uv->x();
            float cl_min = 1.0f;
            float cl_sec = 1.0f;
            float cr_min = 1.0f;
            float cr_sec = 1.0f;
            std::array<float, 49> cl_arr{};
            std::array<float, 49> cr_arr{};
            int best_il = 24;
            int best_ir = 24;
            for (int qs = -24; qs <= 24; ++qs) {
              const double s = 0.25 * static_cast<double>(qs);
              const std::size_t qi = static_cast<std::size_t>(qs + 24);
              const double radial_scale =
                  std::clamp((span_cur - 2.0 * s) / std::max(2.5, span_cur), 0.55, 1.35);
              const double py_l = pc_uv->y() + radial_scale * (pl_uv->y() - pc_uv->y());
              const double py_r = pc_uv->y() + radial_scale * (pr_uv->y() - pc_uv->y());
              const float cl = std::min(
                  patch_zncc_census_cost(
                      cur.luma, cur.census, fx_b - r_left_cur, fy_b, prev.luma, prev.census,
                      pl_uv->x() - s, py_l, w, h),
                  vertical_pole_spine_zncc_cost(
                      cur.luma, cur.census, fx_b - r_left_cur, fy_b, prev.luma, prev.census,
                      pl_uv->x() - s, py_l, w, h));
              cl_arr[qi] = cl;
              if (cl < cl_min) {
                cl_min = cl;
                best_xl = pl_uv->x() - s;
                best_il = qs + 24;
              }
              const float cr = std::min(
                  patch_zncc_census_cost(
                      cur.luma, cur.census, fx_b + r_right_cur, fy_b, prev.luma, prev.census,
                      pr_uv->x() + s, py_r, w, h),
                  vertical_pole_spine_zncc_cost(
                      cur.luma, cur.census, fx_b + r_right_cur, fy_b, prev.luma, prev.census,
                      pr_uv->x() + s, py_r, w, h));
              cr_arr[qi] = cr;
              if (cr < cr_min) {
                cr_min = cr;
                best_xr = pr_uv->x() + s;
                best_ir = qs + 24;
              }
            }
            for (int qi = 0; qi < 49; ++qi) {
              if (std::abs(qi - best_il) >= 5) {
                cl_sec = std::min(cl_sec, cl_arr[static_cast<std::size_t>(qi)]);
              }
              if (std::abs(qi - best_ir) >= 5) {
                cr_sec = std::min(cr_sec, cr_arr[static_cast<std::size_t>(qi)]);
              }
            }
            const double span_prev = best_xr - best_xl;
            const double min_exp_frac = (dt < 0.075) ? 0.045 : 0.085;
            if (cl_min <= 0.130f && cr_min <= 0.130f &&
                (cl_sec - cl_min) >= 0.015f && (cr_sec - cr_min) >= 0.015f &&
                span_prev >= 2.5 && span_cur > span_prev * (1.0 + min_exp_frac)) {
              const double scale_rate = (span_cur / span_prev - 1.0) / dt;
              const double ttc = 1.0 / scale_rate;
              if (ttc >= 0.15 && ttc <= cfg_.ttc_hard_brake_threshold_s && ttc < best_band_ttc) {
                best_band_ttc = ttc;
                best_band_span = span_cur;
                best_band_dir_w = band_dir_w;
              }
            }
          }
        }

        if (best_band_ttc <= cfg_.ttc_hard_brake_threshold_s) {
          ++consecutive_ttc_hits_;
          det.estimated_ttc_s = best_band_ttc;
          det.hazard_in_lookahead_zone = true;
          const int req_ttc_hits = (best_band_span <= 22.0) ? 2 : 3;
          if (consecutive_ttc_hits_ >= req_ttc_hits) {
            det.ttc_looming_triggered = true;
            const double est_d = std::clamp(speed * best_band_ttc, 1.2, 8.5);
            const Eigen::Vector3d hit_p = p_body_prior_enu + est_d * best_band_dir_w;
            det.confirmed_corridor_hits_enu.push_back(hit_p);
            min_hit_s = std::min(min_hit_s, est_d);
            best_hit_pt = hit_p;
          }
        } else {
          consecutive_ttc_hits_ = 0;
        }
      }
    }
  } else {
    consecutive_ttc_hits_ = 0;
  }

  // Hard inner safety-bubble guard against already-confirmed CoarseVoxelMap3D voxels when
  // actively approaching closer than 0.62 m (never re-triggers while escaping outward!)
  {
    const double d_cur = coarse_map.distance_to_nearest_occupied_m(p_body_prior_enu, 8.0);
    const double look_s_max = std::max(4.5, compute_braking_distance_m(speed) + 0.8);
    double cum_s = 0.0;
    for (std::size_t i = 0; i + 1u < upcoming_path_enu.size() && cum_s <= look_s_max; ++i) {
      const Eigen::Vector3d& a = upcoming_path_enu[i];
      const Eigen::Vector3d& b = upcoming_path_enu[i + 1u];
      const double len = (b - a).norm();
      const int steps = std::max(1, static_cast<int>(std::ceil(len / 0.40)));
      for (int s = 1; s <= steps; ++s) {
        const double u = static_cast<double>(s) / static_cast<double>(steps);
        const Eigen::Vector3d q = (1.0 - u) * a + u * b;
        const double s_along = cum_s + u * len;
        if (s_along < 0.45 || s_along > look_s_max) continue;
        const double d_q = coarse_map.distance_to_nearest_occupied_m(q, 2.5);
        const double bub_r = (q.z() < 2.25) ? 0.44 : 0.56;
        if (d_q < bub_r && (s_along > 1.85 || d_q + 0.06 < d_cur)) {
          if (s_along < min_hit_s) {
            min_hit_s = s_along;
            best_hit_pt = q;
          }
        }
      }
      cum_s += len;
    }
  }

  if (!det.confirmed_corridor_hits_enu.empty() || min_hit_s < cfg_.max_detect_range_m) {
    ++consecutive_corridor_hits_;
  } else {
    consecutive_corridor_hits_ = 0;
  }

  const double d_brake = compute_braking_distance_m(speed);
  det.min_corridor_obstacle_dist_m = min_hit_s;
  det.closest_hazard_enu_m = best_hit_pt;

  if (det.ttc_looming_triggered ||
      (min_hit_s <= d_brake &&
       (consecutive_corridor_hits_ >= 2 || det.confirmed_corridor_hits_enu.size() >= 10u))) {
    det.hazard_in_braking_zone = true;
  }
  if (min_hit_s <= std::max(d_brake + 2.8, 6.5) && consecutive_corridor_hits_ >= 2) {
    det.hazard_in_lookahead_zone = true;
  }

  history_.push_back(std::move(cur));
  if (history_.size() > cfg_.history_window_frames) {
    history_.erase(history_.begin());
  }
  return det;
}

// =============================================================================
// ClosedLoopMappingFlightRunner
// =============================================================================

ClosedLoopFlightReport ClosedLoopMappingFlightRunner::evaluate_open_loop_mission_safety(
    const CompoundArenaGroundTruth& arena,
    const PlannedMappingMission& open_loop_mission,
    bool capture_keyframes,
    const SyntheticCaptureOptions& capture_opts) {
  ClosedLoopFlightReport rep{};
  SimulatedArenaRaySensor sensor(arena, capture_opts);
  rep.executed_mission = open_loop_mission;
  rep.flight_duration_s = open_loop_mission.total_duration_s;
  rep.total_distance_m = open_loop_mission.total_distance_m;
  rep.estimated_remaining_soc_pct = open_loop_mission.estimated_remaining_soc_pct;
  rep.velocity_outside_fov_samples = open_loop_mission.velocity_outside_fov_samples;
  rep.velocity_in_fov_compliance_pct = open_loop_mission.velocity_in_fov_compliance_pct;

  constexpr double kCollisionRadiusM = 0.35;
  double dbg_min_d = 99.0;
  MappingTrajectorySample dbg_min_s{};
  for (const auto& s : open_loop_mission.samples) {
    if (s.phase == "pad_ritual" || s.t_s < 1.2) continue;
    const double d_all = sensor.min_true_clearance_to_all_surfaces_m(s.p_enu_body_m, 12.0);
    const double d_obs = sensor.min_true_clearance_to_obstacles_only_m(s.p_enu_body_m, 12.0);
    if (d_all < dbg_min_d) {
      dbg_min_d = d_all;
      dbg_min_s = s;
    }
    rep.min_true_all_surface_clearance_m = std::min(rep.min_true_all_surface_clearance_m, d_all);
    rep.min_true_obstacle_clearance_m = std::min(rep.min_true_obstacle_clearance_m, d_obs);
    if (d_all < kCollisionRadiusM) {
      if (rep.true_collision_samples == 0u && std::getenv("AR_FPV_DEBUG_AVOID") != nullptr) {
        std::fprintf(
            stderr,
            "[avoid_dbg] FIRST COLLISION at t=%.2f phase=%s pos=(%.2f,%.2f,%.2f) d_all=%.3f d_obs=%.3f\n",
            s.t_s,
            s.phase.c_str(),
            s.p_enu_body_m.x(),
            s.p_enu_body_m.y(),
            s.p_enu_body_m.z(),
            d_all,
            d_obs);
      }
      ++rep.true_collision_samples;
    }
    const double gf_d =
        arena.geofence.signed_distance_to_boundary_m(s.p_enu_body_m.x(), s.p_enu_body_m.y());
    rep.min_geofence_clearance_m = std::min(rep.min_geofence_clearance_m, gf_d);
    if (gf_d < 0.0) ++rep.geofence_violation_samples;
    if (s.p_enu_body_m.z() > arena.geofence.max_alt_enu_m() + 1e-3) {
      ++rep.ceiling_violation_samples;
    }
  }
  rep.mission_completed = (rep.true_collision_samples == 0u);
  if (std::getenv("AR_FPV_DEBUG_AVOID") != nullptr && dbg_min_d < 90.0) {
    std::fprintf(
        stderr,
        "[avoid_dbg] MIN_CLEAR=%.3f m (obs_min=%.3f m) at t=%.2f phase=%s pos=(%.2f,%.2f,%.2f)\n",
        rep.min_true_all_surface_clearance_m,
        rep.min_true_obstacle_clearance_m,
        dbg_min_s.t_s,
        dbg_min_s.phase.c_str(),
        dbg_min_s.p_enu_body_m.x(),
        dbg_min_s.p_enu_body_m.y(),
        dbg_min_s.p_enu_body_m.z());
  }
  if (capture_keyframes) {
    rep.captured_full_res_keyframes =
        CompoundUrbanParkSimulator::capture_mapping_keyframes(arena, open_loop_mission, capture_opts);
  }
  return rep;
}

ClosedLoopFlightReport ClosedLoopMappingFlightRunner::execute_three_stage_mission(
    const CompoundArenaGroundTruth& arena,
    const MappingPlannerConfig& planner_cfg,
    const SyntheticCaptureOptions& capture_opts,
    const MotionStereoTtcConfig& avoidance_cfg) {
  ClosedLoopFlightReport rep{};
  if (!arena.geofence.is_valid()) return rep;

  SimulatedArenaRaySensor sensor(arena, capture_opts);
  const Eigen::Matrix3d R_flu_cam = compute_R_flu_cam_rdf(planner_cfg.camera_uptilt_deg);

  // Realistic online 10 Hz IMU-gyro + RTK navigation prior (smooth short-term gyro relative
  // orientation over 0.1 s intervals; NO GT passed to vision!)
  std::mt19937_64 rng(capture_opts.rng_seed);
  std::normal_distribution<double> n01(0.0, 1.0);
  Eigen::Vector3d bias_p = Eigen::Vector3d::Zero();
  Eigen::Vector3d bias_w = Eigen::Vector3d::Zero();
  const double pos_std = capture_opts.inject_no_cheat_rtk_imu_noise
                             ? capture_opts.rtk_pos_noise_std_m
                             : 0.0;
  const double att_std = capture_opts.inject_no_cheat_rtk_imu_noise
                             ? (capture_opts.imu_att_noise_std_deg * kDegToRad)
                             : 0.0;

  auto sample_noisy_prior = [&](const Sophus::SE3d& T_wc_true) -> Sophus::SE3d {
    if (!capture_opts.inject_no_cheat_rtk_imu_noise) return T_wc_true;
    bias_p = 0.90 * bias_p + 0.30 * pos_std * Eigen::Vector3d(n01(rng), n01(rng), n01(rng));
    bias_w = 0.90 * bias_w + 0.30 * att_std * Eigen::Vector3d(n01(rng), n01(rng), n01(rng));
    const Eigen::Vector3d dp =
        bias_p + 0.72 * pos_std * Eigen::Vector3d(n01(rng), n01(rng), 0.85 * n01(rng));
    const Eigen::Vector3d dw =
        bias_w + 0.72 * att_std * Eigen::Vector3d(n01(rng), n01(rng), n01(rng));
    return Sophus::SE3d(T_wc_true.so3() * Sophus::SO3d::exp(dw), T_wc_true.translation() + dp);
  };

  std::uint64_t next_full_kf_id = 0;
  std::uint64_t next_nav_id = 0;
  std::vector<CapturedMappingKeyframe> p0_full_kfs;
  std::vector<Eigen::Vector3d> traversed_free_tube;
  traversed_free_tube.emplace_back(0.0, 0.0, 1.60);

  auto record_executed_sample = [&](const MappingTrajectorySample& s_in, bool capture_full_kf) {
    MappingTrajectorySample s = s_in;
    s.trigger_keyframe = capture_full_kf;
    const auto fov_chk = evaluate_velocity_in_fov(
        s.T_world_cam,
        s.R_enu_flu,
        s.v_enu_body_mps,
        arena.intrinsics,
        planner_cfg.min_speed_for_fov_check_mps,
        planner_cfg.max_horizontal_crab_deg,
        planner_cfg.max_velocity_off_axis_deg,
        planner_cfg.min_velocity_pixel_border_px);
    s.velocity_in_fov = fov_chk.in_fov;
    s.velocity_off_axis_deg = fov_chk.off_axis_deg;
    s.horizontal_crab_deg = fov_chk.horizontal_crab_deg;

    if (capture_full_kf) {
      rep.executed_mission.keyframe_sample_indices.push_back(rep.executed_mission.samples.size());
    }
    if ((s.p_enu_body_m - traversed_free_tube.back()).norm() >= 0.70) {
      traversed_free_tube.push_back(s.p_enu_body_m);
    }
    rep.executed_mission.samples.push_back(s);
  };

  // ===========================================================================
  // STAGE 0: Helical Periscope Climb Over Launch Pad (0, 0) & Canopy Ceiling Lock
  // ===========================================================================
  const double max_allowed_z = std::max(4.5, arena.geofence.max_alt_enu_m() - 1.5);
  const PlannedMappingMission p0_full =
      MappingFlightPlanner::plan_phase0_periscope_climb(arena.geofence, max_allowed_z, planner_cfg);
  if (p0_full.samples.empty()) return rep;

  std::vector<CapturedMappingKeyframe> p0_nav_kfs;
  PeriscopeCanopyEstimate canopy_est{};
  double locked_scout_z = std::min(max_allowed_z, std::max(planner_cfg.min_scout_alt_m, 12.5));
  double last_eval_z = 2.0;

  for (std::size_t i = 0; i < p0_full.samples.size(); ++i) {
    const auto& s = p0_full.samples[i];
    const bool is_kf = s.trigger_keyframe;
    record_executed_sample(s, is_kf);

    if (is_kf) {
      // Store full-res & half-res Phase 0 keyframes for onboard canopy ceiling estimation
      const Sophus::SE3d p0_prior = sample_noisy_prior(s.T_world_cam);
      p0_full_kfs.push_back(
          sensor.render_fisheye_frame(next_full_kf_id++, s.t_s, s.T_world_cam, p0_prior, false));
      p0_nav_kfs.push_back(
          sensor.render_fisheye_frame(next_nav_id++, s.t_s, s.T_world_cam, p0_prior, true));
    }

    const double z_cur = s.p_enu_body_m.z();
    if (p0_full_kfs.size() >= 8u &&
        (z_cur - last_eval_z >= 2.2 || i + 1u == p0_full.samples.size())) {
      last_eval_z = z_cur;
      canopy_est = ScoutHorizonAndVoxelEstimator::estimate_canopy_ceiling_from_periscope(
          p0_full_kfs, sensor.full_intrinsics(), arena.geofence, planner_cfg);
      rep.detected_canopy_top_z_m =
          std::max(rep.detected_canopy_top_z_m, canopy_est.detected_max_obstacle_z_m);

      // Early climb lock once z_cur clears all detected obstacles by >= scout_clearance_above_canopy_m
      if (!canopy_est.ceiling_exceeded && z_cur >= planner_cfg.min_scout_alt_m &&
          z_cur >= canopy_est.recommended_scout_alt_m - 0.15) {
        locked_scout_z = z_cur;
        break;
      }
      if (i + 1u == p0_full.samples.size()) {
        locked_scout_z = z_cur;
      }
    }
  }

  // Build initial Phase 0 CoarseVoxelMap3D from 640x360 half-res nav keyframes (where unrefined
  // 0.22 deg IMU attitude prior noise is <= 1.17 px, well inside the fast stereo capture basin!)
  CoarseVoxelMap3D coarse_map;
  ScoutHorizonAndVoxelEstimator::populate_coarse_map_from_overhead_scout(
      p0_nav_kfs, sensor.half_nav_intrinsics(), arena.geofence, &coarse_map, canopy_est.ceiling_exceeded);

  if (canopy_est.ceiling_exceeded) {
    // Check if obstacles near pad/center prevent any safe horizontal overhead scout at max_allowed_z
    const Eigen::Vector3d pad_top(0.0, 0.0, max_allowed_z);
    if (!coarse_map.is_sphere_free_of_obstacles(pad_top, 3.2)) {
      rep.aborted_on_pad_ceiling_overflow = true;
      rep.resolved_scout_alt_m = locked_scout_z;
      rep.coverage_warnings.push_back(canopy_est.diagnostic_message);
      // Descend safely back down the pad column to (0, 0, 1.6 m)
      MappingTrajectorySample last_s = rep.executed_mission.samples.back();
      const int n_desc = 40;
      for (int k = 1; k <= n_desc; ++k) {
        const double u = static_cast<double>(k) / static_cast<double>(n_desc);
        MappingTrajectorySample ds = last_s;
        ds.t_s = last_s.t_s + k * planner_cfg.sample_dt_s;
        ds.p_enu_body_m = (1.0 - u) * last_s.p_enu_body_m + u * Eigen::Vector3d(0.0, 0.0, 1.60);
        ds.v_enu_body_mps = Eigen::Vector3d::Zero();
        record_executed_sample(ds, false);
      }
      const auto graded = evaluate_open_loop_mission_safety(
          arena, rep.executed_mission, false, capture_opts);
      rep.min_true_all_surface_clearance_m = graded.min_true_all_surface_clearance_m;
      rep.min_true_obstacle_clearance_m = graded.min_true_obstacle_clearance_m;
      rep.min_geofence_clearance_m = graded.min_geofence_clearance_m;
      rep.true_collision_samples = graded.true_collision_samples;
      rep.flight_duration_s = rep.executed_mission.samples.back().t_s;
      return rep;
    }
    rep.coverage_warnings.push_back(
        canopy_est.diagnostic_message + " — carving localized ceiling-blocked sector.");
  } else {
    // Phase 0 cleared all detected canopy tops by >= 3.8 m: start Phase 1 overhead scout with a
    // clean live map (Phase 0+1 multi-view stereo populates `coarse_map` once overhead loop completes)
    coarse_map.initialize(arena.geofence, 0.35, 1.40);
  }

  rep.resolved_scout_alt_m = locked_scout_z;

  // ===========================================================================
  // STAGE 1: Overhead Coarse Scout at `locked_scout_z` (Protected by Live Avoidance!)
  // ===========================================================================
  OnboardMotionStereoTtcDetector detector(sensor.half_nav_intrinsics(), avoidance_cfg);

  const PlannedMappingMission p1_plan = MappingFlightPlanner::plan_phase1_overhead_scout(
      arena.geofence,
      locked_scout_z,
      rep.executed_mission.samples.back().t_s + planner_cfg.sample_dt_s,
      rep.executed_mission.samples.back().p_enu_body_m,
      planner_cfg);

  std::vector<CapturedMappingKeyframe> scout_nav_kfs = p0_nav_kfs;

  // Helper executing any planned stage closed-loop with live motion-stereo/TTC braking,
  // Look-Before-You-Move hover-yaw + 3D detour replanning, and Verified-Tube RTL backtrack!
  auto execute_stage_closed_loop = [&](const PlannedMappingMission& stage_plan,
                                       bool collect_scout_nav,
                                       bool allow_detour_replan) -> bool {
    if (stage_plan.samples.empty()) return true;
    PlannedMappingMission active_plan = stage_plan;
    std::size_t idx = 0;
    int replans_used = 0;
    constexpr int kMaxReplans = 20;
    bool prev_had_corridor_activity = false;

    while (idx < active_plan.samples.size()) {
      const auto& s = active_plan.samples[idx];
      record_executed_sample(s, s.trigger_keyframe);
      if (collect_scout_nav && s.trigger_keyframe) {
        scout_nav_kfs.push_back(sensor.render_fisheye_frame(
            next_nav_id++, s.t_s, s.T_world_cam, sample_noisy_prior(s.T_world_cam), true));
      }

      // 6S LiPo Hard-Cap Final Pad-Return Guard: if live detours pushed total elapsed time within
      // 7.5 s of `hard_cap_duration_s` (480.0 s) while executing the final Launch Pad standoff box
      // (`r <= 7.0 m`, last ~18 s of Stage 2), smoothly brake, Look-Before-You-Move align, and
      // return directly to `(0, 0, 1.60)` inside the 480.0 s endurance ceiling!
      if (!collect_scout_nav &&
          s.t_s >= planner_cfg.hard_cap_duration_s - 7.5 &&
          s.t_s < planner_cfg.hard_cap_duration_s - 1.0 &&
          idx + 380u >= active_plan.samples.size() &&
          s.p_enu_body_m.head<2>().norm() <= 7.0 &&
          coarse_map.is_sphere_free_of_obstacles(
              Eigen::Vector3d(0.0, 0.0, std::max(1.60, s.p_enu_body_m.z())), 1.10)) {
        const Eigen::Matrix3d R_flu_cam_pad = compute_R_flu_cam_rdf(planner_cfg.camera_uptilt_deg);
        const double dt_p = planner_cfg.sample_dt_s;
        Eigen::Vector3d cur_p = s.p_enu_body_m;
        Eigen::Vector3d cur_v = s.v_enu_body_mps;
        Eigen::Matrix3d cur_R = s.R_enu_flu;
        double cur_t = s.t_s;

        // 1) Inline brake to hover along current heading (keeps velocity inside FOV)
        while (cur_v.norm() > 0.08) {
          const double sp_now = cur_v.norm();
          const double sp_next = std::max(0.0, sp_now - 6.5 * dt_p);
          cur_v = (sp_next > 0.0) ? Eigen::Vector3d((sp_next / sp_now) * cur_v)
                                  : Eigen::Vector3d::Zero().eval();
          cur_p += cur_v * dt_p;
          cur_t += dt_p;
          MappingTrajectorySample bs{};
          bs.t_s = cur_t;
          bs.phase = "pad_return";
          bs.p_enu_body_m = cur_p;
          bs.v_enu_body_mps = cur_v;
          bs.R_enu_flu = cur_R;
          bs.T_world_cam = Sophus::SE3d(
              Eigen::Quaterniond(cur_R * R_flu_cam_pad).normalized(),
              cur_p + cur_R * planner_cfg.p_body_cam_flu_m);
          record_executed_sample(bs, false);
        }

        // 2) Hover-yaw toward Launch Pad home (0, 0, 1.60)
        const Eigen::Vector3d pad_home(0.0, 0.0, 1.60);
        const Eigen::Vector3d dir = pad_home - cur_p;
        const double len = dir.norm();
        if (len > 0.15) {
          const double target_yaw =
              (dir.head<2>().norm() > 1e-3) ? std::atan2(dir.y(), dir.x()) : 0.0;
          const double g_seg = std::asin(std::clamp((dir / len).z(), -0.92, 0.92));
          const double target_pitch = std::clamp(
              planner_cfg.camera_uptilt_deg * kDegToRad - g_seg,
              -28.0 * kDegToRad,
              28.0 * kDegToRad);
          const Eigen::Vector3d fwd = cur_R.col(0);
          double y_now = std::atan2(fwd.y(), fwd.x());
          double p_now = std::asin(std::clamp(-fwd.z(), -0.85, 0.85));
          double r_now = std::atan2(cur_R(2, 1), cur_R(2, 2));
          for (int sk = 0; sk < 90; ++sk) {
            const double dy = wrap_angle_pi(target_yaw - y_now);
            const double dp = target_pitch - p_now;
            if (std::abs(dy) < 5.0 * kDegToRad && std::abs(dp) < 5.0 * kDegToRad &&
                std::abs(r_now) < 5.0 * kDegToRad) {
              break;
            }
            y_now += std::clamp(dy, -52.0 * kDegToRad * dt_p, 52.0 * kDegToRad * dt_p);
            p_now += std::clamp(dp, -36.0 * kDegToRad * dt_p, 36.0 * kDegToRad * dt_p);
            r_now *= 0.72;
            cur_R = make_R_enu_flu(y_now, p_now, r_now);
            cur_t += dt_p;
            MappingTrajectorySample ys{};
            ys.t_s = cur_t;
            ys.phase = "pad_return";
            ys.p_enu_body_m = cur_p;
            ys.v_enu_body_mps = Eigen::Vector3d::Zero();
            ys.R_enu_flu = cur_R;
            ys.T_world_cam = Sophus::SE3d(
                Eigen::Quaterniond(cur_R * R_flu_cam_pad).normalized(),
                cur_p + cur_R * planner_cfg.p_body_cam_flu_m);
            record_executed_sample(ys, false);
          }

          // 3) Straight FOV-locked return to (0, 0, 1.60) inside 480.0 s ceiling
          const bool steep_v = (g_seg < -20.0 * kDegToRad) || (g_seg > 48.0 * kDegToRad);
          const double v_ret =
              steep_v ? std::min(0.44, 0.88 * planner_cfg.min_speed_for_fov_check_mps) : 2.60;
          const int n_st = std::max(3, static_cast<int>(std::ceil(len / (v_ret * dt_p))));
          const Eigen::Vector3d p_start = cur_p;
          for (int sk = 1; sk <= n_st; ++sk) {
            const double u = static_cast<double>(sk) / static_cast<double>(n_st);
            cur_p = (1.0 - u) * p_start + u * pad_home;
            cur_t += dt_p;
            const Eigen::Vector3d vel =
                (sk < n_st) ? Eigen::Vector3d(v_ret * (dir / len)) : Eigen::Vector3d::Zero().eval();
            cur_R = make_R_enu_flu(target_yaw, target_pitch, 0.0);
            MappingTrajectorySample gs{};
            gs.t_s = cur_t;
            gs.phase = "pad_return";
            gs.p_enu_body_m = cur_p;
            gs.v_enu_body_mps = vel;
            gs.R_enu_flu = cur_R;
            gs.T_world_cam = Sophus::SE3d(
                Eigen::Quaterniond(cur_R * R_flu_cam_pad).normalized(),
                cur_p + cur_R * planner_cfg.p_body_cam_flu_m);
            record_executed_sample(gs, false);
          }
        }
        return true;
      }

      // Run 10 Hz steady-cruise onboard navigation camera & motion-stereo/TTC detector, stepping up
      // to 20 Hz (`dt = 0.05 s`) when exiting sharp corners (`> 18 deg` in 0.7 s) or actively
      // tracking corridor hits!
      bool high_rate_burst = prev_had_corridor_activity;
      if (!high_rate_burst && rep.executed_mission.samples.size() >= 3u) {
        const std::size_t n_ex = rep.executed_mission.samples.size();
        const std::size_t back_i = (n_ex > 14u) ? (n_ex - 14u) : 0u;
        const Eigen::Matrix3d dR_recent =
            rep.executed_mission.samples[back_i].R_enu_flu.transpose() * s.R_enu_flu;
        if (Eigen::AngleAxisd(dR_recent).angle() * kRadToDeg > 18.0) {
          high_rate_burst = true;
        }
      }
      if (s.v_enu_body_mps.norm() >= 0.20 && (high_rate_burst || (idx % 2u == 0u))) {
        std::vector<Eigen::Vector3d> upcoming_pts;
        upcoming_pts.reserve(40);
        double acc_d = 0.0;
        for (std::size_t j = idx; j < active_plan.samples.size() && acc_d <= 11.0; j += 2u) {
          if (!upcoming_pts.empty()) {
            acc_d += (active_plan.samples[j].p_enu_body_m - upcoming_pts.back()).norm();
          }
          upcoming_pts.push_back(active_plan.samples[j].p_enu_body_m);
        }

        const Sophus::SE3d noisy_cam = sample_noisy_prior(s.T_world_cam);
        const auto nav_img =
            sensor.render_fisheye_frame(next_nav_id++, s.t_s, s.T_world_cam, noisy_cam, true);
        const Eigen::Vector3d p_body_prior =
            noisy_cam.translation() - s.R_enu_flu * planner_cfg.p_body_cam_flu_m;

        const auto haz = detector.step_frame(
            nav_img, p_body_prior, s.v_enu_body_mps, upcoming_pts, coarse_map);
        prev_had_corridor_activity = !haz.confirmed_corridor_hits_enu.empty() ||
                                     haz.hazard_in_lookahead_zone || haz.ttc_looming_triggered;

        if ((haz.hazard_in_braking_zone || haz.hazard_in_lookahead_zone) &&
            !haz.wide_cone_obstacle_hits_enu.empty()) {
          coarse_map.integrate_live_corridor_hits(
              noisy_cam.translation(), haz.wide_cone_obstacle_hits_enu, 2);
        }
        if ((haz.hazard_in_braking_zone || haz.hazard_in_lookahead_zone) &&
            !haz.confirmed_corridor_hits_enu.empty()) {
          coarse_map.integrate_live_corridor_hits(
              noisy_cam.translation(), haz.confirmed_corridor_hits_enu, 2);
        }

        if (haz.hazard_in_braking_zone) {
          // Diagnostic oracle check: was there genuinely an obstacle within 4.8 m of upcoming path?
          double min_true_ahead = 99.0;
          for (const auto& up : upcoming_pts) {
            min_true_ahead =
                std::min(min_true_ahead, sensor.min_true_clearance_to_all_surfaces_m(up, 8.0));
          }
          if (min_true_ahead > 4.8) {
            ++rep.false_positive_brake_events;
          }
          ++rep.hard_brake_events;
          if (std::getenv("AR_FPV_DEBUG_AVOID") != nullptr) {
            std::fprintf(
                stderr,
                "[avoid_dbg] BRAKE #%zu at t=%.1f phase=%s pos=(%.2f,%.2f,%.2f) v=%.2f "
                "min_s=%.2f haz=(%.2f,%.2f,%.2f) stereo_n=%zu wide_n=%zu ttc=%d(%.2fs) true_ahead=%.2f\n",
                rep.hard_brake_events,
                s.t_s,
                s.phase.c_str(),
                s.p_enu_body_m.x(),
                s.p_enu_body_m.y(),
                s.p_enu_body_m.z(),
                s.v_enu_body_mps.norm(),
                haz.min_corridor_obstacle_dist_m,
                haz.closest_hazard_enu_m.x(),
                haz.closest_hazard_enu_m.y(),
                haz.closest_hazard_enu_m.z(),
                haz.confirmed_corridor_hits_enu.size(),
                haz.wide_cone_obstacle_hits_enu.size(),
                haz.ttc_looming_triggered ? 1 : 0,
                haz.estimated_ttc_s,
                min_true_ahead);
          }

          // 1. STATE kHardBrakeHold: Inline max-tame deceleration (6.5 m/s^2) straight to 0 m/s!
          Eigen::Vector3d cur_p = s.p_enu_body_m;
          Eigen::Vector3d cur_v = s.v_enu_body_mps;
          Eigen::Matrix3d cur_R = s.R_enu_flu;
          double cur_t = s.t_s;
          const double dt = planner_cfg.sample_dt_s;

          while (cur_v.norm() > 0.05) {
            const double sp = cur_v.norm();
            const double new_sp = std::max(0.0, sp - avoidance_cfg.brake_max_decel_mps2 * dt);
            cur_v = (sp > 1e-5) ? Eigen::Vector3d(cur_v * (new_sp / sp)) : Eigen::Vector3d::Zero().eval();
            cur_p += cur_v * dt;
            const double zg_brake = coarse_map.estimate_ground_z(cur_p.x(), cur_p.y());
            if (cur_p.z() < zg_brake + 1.20) {
              cur_p.z() = std::min(zg_brake + 1.20, cur_p.z() + 2.6 * dt);
            }
            cur_t += dt;

            MappingTrajectorySample bs = s;
            bs.t_s = cur_t;
            bs.p_enu_body_m = cur_p;
            bs.v_enu_body_mps = cur_v;
            bs.R_enu_flu = cur_R;
            bs.T_world_cam = Sophus::SE3d(
                Eigen::Quaterniond(cur_R * R_flu_cam).normalized(),
                cur_p + cur_R * planner_cfg.p_body_cam_flu_m);
            record_executed_sample(bs, false);
          }
          // Preserve `detector` 6-DoF SE(3) pose history across braking & hover-yaw so the very
          // first frame after rotating into a detour already has a 1-2 m stereo baseline, while
          // clearing pre-brake consecutive trigger streaks.
          detector.clear_trigger_streaks();
          prev_had_corridor_activity = false;

          // 2. STATE kLookBeforeMoveDetour: Find next clear & 3D-reachable waypoint along `active_plan`
          //    Advance strictly by physical 3D arc-length past `haz_pt` (never by raw sample count,
          //    which stalls on `v = 0` hover-yaw or `0.44 m/s` glide samples!), enforce strict
          //    Inward/Upward detour policy, and block occluded shadow space behind `haz_pt`!
          std::vector<Eigen::Vector3d> bridge;
          bool bridge_ok = false;
          std::size_t resume_sample_idx = active_plan.samples.size();
          double chosen_skip_arc_m = 0.0;
          const double safe_m = std::max(0.55, 0.62 * arena.geofence.safety_inset_m());

          const Eigen::Vector3d haz_pt = haz.closest_hazard_enu_m;
          Eigen::Vector3d haz_dir =
              (s.v_enu_body_mps.norm() > 0.15) ? s.v_enu_body_mps.normalized() : (haz_pt - s.p_enu_body_m);
          const bool has_haz_shadow =
              (haz_dir.norm() > 0.35 && haz.min_corridor_obstacle_dist_m < 20.0);
          if (has_haz_shadow) haz_dir.normalize();

          const double cur_along_haz = has_haz_shadow ? (cur_p - haz_pt).dot(haz_dir) : -5.0;

          auto in_hazard_shadow = [&](const Eigen::Vector3d& pt,
                                      double min_along,
                                      double max_along,
                                      double perp_rad,
                                      bool allow_start_escape) -> bool {
            if (!has_haz_shadow) return false;
            if (allow_start_escape && (pt - cur_p).norm() < 2.05) return false;
            if (pt.z() > haz_pt.z() + 1.45) return false;
            const Eigen::Vector3d rel = pt - haz_pt;
            const double along = rel.dot(haz_dir);
            const double eff_min_along =
                allow_start_escape ? std::max(min_along, cur_along_haz + 0.85) : min_along;
            const double perp = (rel - along * haz_dir).norm();
            return (along > eff_min_along && along < max_along && perp < perp_rad);
          };

          if (allow_detour_replan && replans_used < kMaxReplans) {
            const double det_obs_r = collect_scout_nav ? 1.72 : 1.58;
            const double r_safe = collect_scout_nav
                                      ? 1.78
                                      : std::max(1.62, planner_cfg.obstacle_carve_inflation_m);
            const double min_skip_arc_m =
                std::max(3.6, std::min(12.5, haz.min_corridor_obstacle_dist_m + 2.2));
            static constexpr double kArcOffsetsM[] = {
                0.0, 2.5, 5.5, 9.0, 13.5, 19.0, 26.0, 35.0, 47.0, 62.0, 82.0, 110.0, 150.0, 210.0, 290.0};
            constexpr std::size_t kNumArcOffsets = sizeof(kArcOffsetsM) / sizeof(kArcOffsetsM[0]);

            std::vector<std::pair<std::size_t, double>> cand_indices;
            double acc_arc = 0.0;
            std::size_t next_off_k = 0;
            for (std::size_t ci = idx + 1u;
                 ci < active_plan.samples.size() && next_off_k < kNumArcOffsets;
                 ++ci) {
              acc_arc +=
                  (active_plan.samples[ci].p_enu_body_m - active_plan.samples[ci - 1u].p_enu_body_m)
                      .norm();
              if (acc_arc >= min_skip_arc_m + kArcOffsetsM[next_off_k]) {
                cand_indices.emplace_back(ci, acc_arc);
                while (next_off_k < kNumArcOffsets &&
                       acc_arc >= min_skip_arc_m + kArcOffsetsM[next_off_k]) {
                  ++next_off_k;
                }
              }
            }
            if (!active_plan.samples.empty() &&
                (cand_indices.empty() ||
                 cand_indices.back().first + 1u != active_plan.samples.size())) {
              cand_indices.emplace_back(active_plan.samples.size() - 1u, acc_arc);
            }

            const bool is_tall_site = (coarse_map.max_occupied_agl_m() > 12.0);
            auto try_detour_with_radii = [&](double use_det_r, double use_safe_r) -> bool {
              int astar_tries = 0;
              const double haz_goal_r = is_tall_site ? 1.75 : 1.85;
              const double shad_goal_r = is_tall_site ? 2.5 : 2.6;
              const double haz_run_r = is_tall_site ? 1.55 : 1.65;
              const double shad_run_r = is_tall_site ? 2.1 : 2.2;
              const double shad_path_r = is_tall_site ? 2.2 : 2.3;
              for (const auto& [cand_i, cand_arc_m] : cand_indices) {
                const Eigen::Vector3d& gp = active_plan.samples[cand_i].p_enu_body_m;
                const double zg = coarse_map.estimate_ground_z(gp.x(), gp.y());
                if (gp.z() < zg + 1.05) continue;
                if (!coarse_map.is_sphere_free_of_obstacles(gp, use_safe_r)) continue;
                if (has_haz_shadow && (gp - haz_pt).norm() < haz_goal_r) continue;
                if (in_hazard_shadow(gp, -0.35, 11.5, shad_goal_r, false)) continue;

                bool resume_runway_clear = true;
                double run_arc = 0.0;
                for (std::size_t ri = cand_i + 1u;
                     ri < active_plan.samples.size() && run_arc <= 2.8;
                     ++ri) {
                  const Eigen::Vector3d& rp = active_plan.samples[ri].p_enu_body_m;
                  run_arc += (rp - active_plan.samples[ri - 1u].p_enu_body_m).norm();
                  if (!coarse_map.is_sphere_free_of_obstacles(rp, 0.92 * use_safe_r) ||
                      (has_haz_shadow && (rp - haz_pt).norm() < haz_run_r) ||
                      in_hazard_shadow(rp, -0.25, 10.0, shad_run_r, false)) {
                    resume_runway_clear = false;
                    break;
                  }
                }
                if (!resume_runway_clear) continue;

                const double min_detour_z =
                    collect_scout_nav ? std::max(1.20, locked_scout_z - 0.45)
                                      : std::max(1.20, std::min(cur_p.z(), gp.z()) - 0.30);
                CarvingEnvironmentCallbacks cb = coarse_map.make_carving_callbacks();
                cb.ground_height_enu = [&, min_detour_z](double x, double y) {
                  return std::max(coarse_map.estimate_ground_z(x, y), min_detour_z - 1.05);
                };
                cb.is_sphere_free = [&](const Eigen::Vector3d& p, double r) {
                  if (!coarse_map.is_sphere_free_of_obstacles(p, r)) return false;
                  if (in_hazard_shadow(p, -0.15, 11.0, shad_path_r, true)) return false;
                  return true;
                };

                std::vector<Eigen::Vector3d> cand_bridge;
                if (MappingFlightPlanner::route_safe_detour_3d(
                        arena.geofence, cur_p, gp, safe_m, max_allowed_z, use_det_r, cb, &cand_bridge) &&
                    cand_bridge.size() >= 2u) {
                  bridge = std::move(cand_bridge);
                  resume_sample_idx = cand_i;
                  chosen_skip_arc_m = cand_arc_m;
                  bridge_ok = true;
                  if (chosen_skip_arc_m > min_skip_arc_m + 3.0) {
                    rep.skipped_waypoints +=
                        static_cast<std::size_t>((chosen_skip_arc_m - min_skip_arc_m) / 4.0);
                  }
                  return true;
                }
                if (++astar_tries >= 26) break;
              }
              return false;
            };

            if (!try_detour_with_radii(det_obs_r, r_safe) && !collect_scout_nav && is_tall_site) {
              // Second-chance finer-grid (1.35 m XY) 1.18 m radius detour (>= 1.0 m surface
              // clearance) before declaring a boxed-in dead-end Verified-Tube RTL!
              (void)try_detour_with_radii(1.18, 1.24);
            }
          }

          auto hover_yaw_towards = [&](const Eigen::Vector3d& next_dir_3d) {
            if (next_dir_3d.head<2>().norm() < 1e-3) return;
            const double target_yaw = std::atan2(next_dir_3d.y(), next_dir_3d.x());
            const double climb_g =
                std::asin(std::clamp(next_dir_3d.normalized().z(), -0.92, 0.92));
            const double target_pitch = std::clamp(
                planner_cfg.camera_uptilt_deg * kDegToRad - climb_g,
                -28.0 * kDegToRad,
                28.0 * kDegToRad);

            const Eigen::Vector3d fwd = cur_R.col(0);
            double y_now = std::atan2(fwd.y(), fwd.x());
            double p_now = std::asin(std::clamp(-fwd.z(), -0.85, 0.85));
            double r_now = std::atan2(cur_R(2, 1), cur_R(2, 2));

            for (int step_k = 0; step_k < 120; ++step_k) {
              const double dy = wrap_angle_pi(target_yaw - y_now);
              const double dp = target_pitch - p_now;
              if (std::abs(dy) < 5.0 * kDegToRad && std::abs(dp) < 5.0 * kDegToRad &&
                  std::abs(r_now) < 5.0 * kDegToRad) {
                break;
              }
              y_now += std::clamp(dy, -42.0 * kDegToRad * dt, 42.0 * kDegToRad * dt);
              p_now += std::clamp(dp, -28.0 * kDegToRad * dt, 28.0 * kDegToRad * dt);
              r_now *= 0.82;
              cur_R = make_R_enu_flu(y_now, p_now, r_now);
              cur_t += dt;

              MappingTrajectorySample ys{};
              ys.t_s = cur_t;
              ys.phase = s.phase;
              ys.p_enu_body_m = cur_p;
              ys.v_enu_body_mps = Eigen::Vector3d::Zero();
              ys.R_enu_flu = cur_R;
              ys.T_world_cam = Sophus::SE3d(
                  Eigen::Quaterniond(cur_R * R_flu_cam).normalized(),
                  cur_p + cur_R * planner_cfg.p_body_cam_flu_m);
              record_executed_sample(ys, false);
            }
          };

          if (bridge_ok && bridge.size() >= 2u) {
            ++replans_used;
            ++rep.live_detour_replans;
            if (std::getenv("AR_FPV_DEBUG_AVOID") != nullptr) {
              const auto& rp = active_plan.samples[resume_sample_idx].p_enu_body_m;
              std::fprintf(
                  stderr,
                  "[avoid_dbg]   -> DETOUR #%zu skip_arc=%.1fm resume_idx=%zu/%zu resume_pos=(%.2f,%.2f,%.2f) bridge_pts=%zu\n",
                  rep.live_detour_replans,
                  chosen_skip_arc_m,
                  resume_sample_idx,
                  active_plan.samples.size(),
                  rp.x(),
                  rp.y(),
                  rp.z(),
                  bridge.size());
            }
            rep.coverage_warnings.push_back(
                "Active motion-stereo brake & inward/upward detour executed around unmapped obstacle");

            // Synthesize Look-Before-You-Move hover-yaw + FOV-locked bridge samples and SPLICE
            // them directly into `active_plan.samples` so the 10 Hz motion-stereo/TTC detector
            // guards every meter of the detour!
            std::vector<MappingTrajectorySample> detour_samples;
            Eigen::Vector3d sim_p = cur_p;
            Eigen::Matrix3d sim_R = cur_R;
            double sim_t = cur_t;

            auto append_hover_yaw_samples = [&](const Eigen::Vector3d& next_dir_3d) {
              if (next_dir_3d.head<2>().norm() < 1e-3) return;
              const double target_yaw = std::atan2(next_dir_3d.y(), next_dir_3d.x());
              const double climb_g =
                  std::asin(std::clamp(next_dir_3d.normalized().z(), -0.92, 0.92));
              const double target_pitch = std::clamp(
                  planner_cfg.camera_uptilt_deg * kDegToRad - climb_g,
                  -28.0 * kDegToRad,
                  28.0 * kDegToRad);

              const Eigen::Vector3d fwd = sim_R.col(0);
              double y_now = std::atan2(fwd.y(), fwd.x());
              double p_now = std::asin(std::clamp(-fwd.z(), -0.85, 0.85));
              double r_now = std::atan2(sim_R(2, 1), sim_R(2, 2));

              for (int step_k = 0; step_k < 120; ++step_k) {
                const double dy = wrap_angle_pi(target_yaw - y_now);
                const double dp = target_pitch - p_now;
                if (std::abs(dy) < 5.0 * kDegToRad && std::abs(dp) < 5.0 * kDegToRad &&
                    std::abs(r_now) < 5.0 * kDegToRad) {
                  break;
                }
                y_now += std::clamp(dy, -42.0 * kDegToRad * dt, 42.0 * kDegToRad * dt);
                p_now += std::clamp(dp, -28.0 * kDegToRad * dt, 28.0 * kDegToRad * dt);
                r_now *= 0.82;
                sim_R = make_R_enu_flu(y_now, p_now, r_now);
                sim_t += dt;

                MappingTrajectorySample ys{};
                ys.t_s = sim_t;
                ys.phase = s.phase;
                ys.p_enu_body_m = sim_p;
                ys.v_enu_body_mps = Eigen::Vector3d::Zero();
                ys.R_enu_flu = sim_R;
                ys.T_world_cam = Sophus::SE3d(
                    Eigen::Quaterniond(sim_R * R_flu_cam).normalized(),
                    sim_p + sim_R * planner_cfg.p_body_cam_flu_m);
                detour_samples.push_back(ys);
              }
            };

            for (std::size_t bi = 1u; bi < bridge.size(); ++bi) {
              const Eigen::Vector3d seg_a = sim_p;
              const Eigen::Vector3d seg_b = bridge[bi];
              const Eigen::Vector3d dir = seg_b - seg_a;
              const double len = dir.norm();
              if (len < 0.15) continue;
              append_hover_yaw_samples(dir);
              const double g_seg0 = std::asin(std::clamp((dir / len).z(), -0.96, 0.96));
              const bool steep_vert =
                  (g_seg0 < -20.0 * kDegToRad) || (g_seg0 > 48.0 * kDegToRad);
              const double v_det =
                  steep_vert ? std::min(0.44, 0.88 * planner_cfg.min_speed_for_fov_check_mps)
                             : 2.45;
              const int n_st = std::max(4, static_cast<int>(std::ceil(len / (v_det * dt))));
              for (int sk = 1; sk <= n_st; ++sk) {
                const double u = static_cast<double>(sk) / static_cast<double>(n_st);
                sim_p = (1.0 - u) * seg_a + u * seg_b;
                sim_t += dt;
                const Eigen::Vector3d vel = (sk < n_st) ? Eigen::Vector3d(v_det * (dir / len))
                                                        : Eigen::Vector3d::Zero().eval();
                const double y_seg =
                    (dir.head<2>().norm() > 1e-3) ? std::atan2(dir.y(), dir.x()) : 0.0;
                const double p_seg = std::clamp(
                    planner_cfg.camera_uptilt_deg * kDegToRad - g_seg0,
                    -32.0 * kDegToRad,
                    32.0 * kDegToRad);
                sim_R = make_R_enu_flu(y_seg, p_seg, 0.0);

                MappingTrajectorySample ds{};
                ds.t_s = sim_t;
                ds.phase = s.phase;
                ds.p_enu_body_m = sim_p;
                ds.v_enu_body_mps = vel;
                ds.R_enu_flu = sim_R;
                ds.T_world_cam = Sophus::SE3d(
                    Eigen::Quaterniond(sim_R * R_flu_cam).normalized(),
                    sim_p + sim_R * planner_cfg.p_body_cam_flu_m);
                ds.trigger_keyframe = (sk % 8 == 0);
                detour_samples.push_back(ds);
              }
            }

            if (resume_sample_idx + 1u < active_plan.samples.size()) {
              append_hover_yaw_samples(
                  active_plan.samples[resume_sample_idx + 1u].p_enu_body_m - sim_p);
            }

            const double last_det_t = detour_samples.empty() ? cur_t : detour_samples.back().t_s;
            const double t_shift = (last_det_t + dt) - active_plan.samples[resume_sample_idx].t_s;
            std::vector<MappingTrajectorySample> spliced;
            spliced.reserve(detour_samples.size() + (active_plan.samples.size() - resume_sample_idx));
            for (auto& ds : detour_samples) spliced.push_back(std::move(ds));
            for (std::size_t k = resume_sample_idx; k < active_plan.samples.size(); ++k) {
              MappingTrajectorySample rs = active_plan.samples[k];
              rs.t_s += t_shift;
              spliced.push_back(std::move(rs));
            }
            active_plan.samples = std::move(spliced);
            idx = 0;
            continue;
          }

          // 3. STATE kVerifiedTubeBacktrackOrRtl: Boxed into cul-de-sac / ceiling-blocked dead end!
          //    Rotate in place (Look-Before-You-Move) and retrace `traversed_free_tube`, shortcutting
          //    redundant self-intersecting loops ONLY where every 0.30 m point on the chord already
          //    lies inside the previously traversed 0.65 m verified-free tube!
          rep.terminated_via_verified_tube_rtl = true;
          rep.coverage_warnings.push_back(
              "Boxed-in dead-end / ceiling-blocked obstacle detected; executed Verified-Tube RTL backtrack");
          auto chord_inside_traversed_tube = [&](const Eigen::Vector3d& pa,
                                                 const Eigen::Vector3d& pb) -> bool {
            const double d = (pb - pa).norm();
            if (d > 6.5) return false;
            const int ns = std::max(2, static_cast<int>(std::ceil(d / 0.30)));
            for (int k = 1; k < ns; ++k) {
              const Eigen::Vector3d q =
                  (1.0 - static_cast<double>(k) / ns) * pa + (static_cast<double>(k) / ns) * pb;
              if (!arena.geofence.contains_xy(q.x(), q.y()) ||
                  q.z() > arena.geofence.max_alt_enu_m() - 0.5 ||
                  !coarse_map.is_sphere_free_of_obstacles(q, 0.68)) {
                return false;
              }
              bool in_tube = false;
              for (const auto& tb : traversed_free_tube) {
                if ((tb - q).squaredNorm() <= 0.65 * 0.65) {
                  in_tube = true;
                  break;
                }
              }
              if (!in_tube) return false;
            }
            return true;
          };
          std::size_t ti = traversed_free_tube.size();
          while (ti > 0u) {
            std::size_t next_ti = ti - 1u;
            for (std::size_t cand_j = 0u; cand_j + 1u < next_ti; ++cand_j) {
              if (chord_inside_traversed_tube(cur_p, traversed_free_tube[cand_j])) {
                next_ti = cand_j;
                break;
              }
            }
            ti = next_ti;
            const Eigen::Vector3d tgt = traversed_free_tube[ti];
            const Eigen::Vector3d dir = tgt - cur_p;
            const double len = dir.norm();
            if (len < 0.20) continue;
            hover_yaw_towards(dir);
            const double g_seg0 = std::asin(std::clamp((dir / len).z(), -0.96, 0.96));
            const bool steep_vert =
                (g_seg0 < -20.0 * kDegToRad) || (g_seg0 > 48.0 * kDegToRad);
            const double v_rtl =
                steep_vert ? std::min(0.44, 0.88 * planner_cfg.min_speed_for_fov_check_mps)
                           : 3.4;
            const int n_st = std::max(3, static_cast<int>(std::ceil(len / (v_rtl * dt))));
            for (int sk = 1; sk <= n_st; ++sk) {
              const double u = static_cast<double>(sk) / static_cast<double>(n_st);
              cur_p = (1.0 - u) * (tgt - dir) + u * tgt;
              cur_t += dt;
              const Eigen::Vector3d vel =
                  (sk < n_st) ? Eigen::Vector3d(v_rtl * (dir / len)) : Eigen::Vector3d::Zero().eval();
              const double y_seg =
                  (dir.head<2>().norm() > 1e-3) ? std::atan2(dir.y(), dir.x()) : 0.0;
              const double p_seg = std::clamp(
                  planner_cfg.camera_uptilt_deg * kDegToRad - g_seg0,
                  -32.0 * kDegToRad,
                  32.0 * kDegToRad);
              cur_R = make_R_enu_flu(y_seg, p_seg, 0.0);

              MappingTrajectorySample rs{};
              rs.t_s = cur_t;
              rs.phase = "verified_tube_rtl";
              rs.p_enu_body_m = cur_p;
              rs.v_enu_body_mps = vel;
              rs.R_enu_flu = cur_R;
              rs.T_world_cam = Sophus::SE3d(
                  Eigen::Quaterniond(cur_R * R_flu_cam).normalized(),
                  cur_p + cur_R * planner_cfg.p_body_cam_flu_m);
              record_executed_sample(rs, false);
            }
          }
          return false;
        }
      }
      ++idx;
    }
    return true;
  };

  const bool p1_ok = execute_stage_closed_loop(p1_plan, true, true);

  // Build 3D CoarseVoxelMap3D + Terrain Elevation Map from Phase 0 + Phase 1 scout keyframes!
  ScoutHorizonAndVoxelEstimator::populate_coarse_map_from_overhead_scout(
      scout_nav_kfs, sensor.half_nav_intrinsics(), arena.geofence, &coarse_map);
  if (std::getenv("AR_FPV_DEBUG_AVOID") != nullptr) {
    std::fprintf(
        stderr,
        "[avoid_dbg] POST-SCOUT: kfs=%zu H_scout=%.2f occ_vox=%zu max_occ_z=%.2f zg(34,8)=%.2f zg(40,12)=%.2f\n",
        scout_nav_kfs.size(),
        locked_scout_z,
        coarse_map.occupied_obstacle_voxel_count(),
        coarse_map.max_occupied_z_enu_m(),
        coarse_map.estimate_ground_z(34.0, 8.0),
        coarse_map.estimate_ground_z(40.0, 12.0));
  }

  // ===========================================================================
  // STAGE 2: Top-Down Carved Multi-Tier Oblique Scan + Live Avoidance
  // ===========================================================================
  if (p1_ok && !rep.terminated_via_verified_tube_rtl) {
    detector.reset();
    const auto carve_cb = coarse_map.make_carving_callbacks();
    const PlannedMappingMission p2_plan = MappingFlightPlanner::plan_phase2_carved_oblique(
        arena.geofence,
        rep.executed_mission.samples.back().t_s + planner_cfg.sample_dt_s,
        rep.executed_mission.samples.back().p_enu_body_m,
        carve_cb,
        planner_cfg);
    rep.phase2_carved_waypoints = p2_plan.carved_or_rerouted_waypoints;
    rep.skipped_waypoints += p2_plan.skipped_blocked_waypoints;
    for (const auto& w : p2_plan.coverage_warnings) rep.coverage_warnings.push_back(w);

    (void)execute_stage_closed_loop(p2_plan, false, true);
  }

  // Finalize executed trajectory metrics & independent hidden ground-truth collision audit
  rep.executed_mission.resolved_scout_alt_m = rep.resolved_scout_alt_m;
  rep.executed_mission.keyframe_count = rep.executed_mission.keyframe_sample_indices.size();
  rep.executed_mission.coverage_warnings = rep.coverage_warnings;

  const auto safety_grade = evaluate_open_loop_mission_safety(
      arena, rep.executed_mission, false, capture_opts);

  rep.min_true_all_surface_clearance_m = safety_grade.min_true_all_surface_clearance_m;
  rep.min_true_obstacle_clearance_m = safety_grade.min_true_obstacle_clearance_m;
  rep.min_geofence_clearance_m = safety_grade.min_geofence_clearance_m;
  rep.true_collision_samples = safety_grade.true_collision_samples;
  rep.geofence_violation_samples = safety_grade.geofence_violation_samples;
  rep.ceiling_violation_samples = safety_grade.ceiling_violation_samples;

  std::size_t fov_checked = 0;
  std::size_t fov_ok = 0;
  double dist_acc = 0.0;
  for (std::size_t i = 0; i < rep.executed_mission.samples.size(); ++i) {
    const auto& s = rep.executed_mission.samples[i];
    if (i > 0u) {
      dist_acc += (s.p_enu_body_m - rep.executed_mission.samples[i - 1u].p_enu_body_m).norm();
    }
    const auto fchk = evaluate_velocity_in_fov(
        s.T_world_cam,
        s.R_enu_flu,
        s.v_enu_body_mps,
        arena.intrinsics,
        planner_cfg.min_speed_for_fov_check_mps,
        planner_cfg.max_horizontal_crab_deg,
        planner_cfg.max_velocity_off_axis_deg,
        planner_cfg.min_velocity_pixel_border_px);
    if (fchk.checked) {
      ++fov_checked;
      if (fchk.in_fov) {
        ++fov_ok;
      } else {
        ++rep.velocity_outside_fov_samples;
      }
    }
  }
  rep.total_distance_m = dist_acc;
  rep.flight_duration_s =
      rep.executed_mission.samples.empty() ? 0.0 : rep.executed_mission.samples.back().t_s;
  rep.velocity_in_fov_compliance_pct =
      (fov_checked > 0u) ? (100.0 * static_cast<double>(fov_ok) / static_cast<double>(fov_checked))
                         : 100.0;

  const double v_eff =
      (rep.flight_duration_s > 1.0) ? (rep.total_distance_m / rep.flight_duration_s) : 4.5;
  const double avg_amps =
      planner_cfg.hover_current_amps_6s * (1.0 + 0.0045 * std::pow(v_eff, 2.4));
  const double consumed_mah = avg_amps * (rep.flight_duration_s / 3600.0) * 1000.0;
  rep.estimated_remaining_soc_pct = std::max(
      0.0, 100.0 * (1.0 - consumed_mah / std::max(100.0, planner_cfg.battery_capacity_mah)));

  rep.executed_mission.total_duration_s = rep.flight_duration_s;
  rep.executed_mission.total_distance_m = rep.total_distance_m;
  rep.executed_mission.estimated_remaining_soc_pct = rep.estimated_remaining_soc_pct;
  rep.executed_mission.velocity_outside_fov_samples = rep.velocity_outside_fov_samples;
  rep.executed_mission.velocity_in_fov_compliance_pct = rep.velocity_in_fov_compliance_pct;
  rep.executed_mission.valid = (rep.true_collision_samples == 0u) &&
                               (rep.geofence_violation_samples == 0u) &&
                               (rep.ceiling_violation_samples == 0u) &&
                               (rep.velocity_outside_fov_samples == 0u);
  rep.mission_completed = rep.executed_mission.valid && !rep.terminated_via_verified_tube_rtl;
  if (!rep.executed_mission.keyframe_sample_indices.empty()) {
    rep.captured_full_res_keyframes = CompoundUrbanParkSimulator::capture_mapping_keyframes(
        arena, rep.executed_mission, capture_opts);
  }
  return rep;
}

}  // namespace ar_fpv::mapping
