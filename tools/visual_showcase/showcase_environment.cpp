#include "showcase_environment.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <numbers>

#include <nlohmann/json.hpp>
#if defined(AR_FPV_HAS_ZLIB)
#include <zlib.h>
#endif

#include "kannala_brandt.hpp"

namespace ar_fpv::visual_showcase {
namespace {

void append_aabb_occlusion_tris(
    const Eigen::Vector3f& mn,
    const Eigen::Vector3f& mx,
    std::vector<Eigen::Vector3f>& dst) {
  auto quad = [&](const Eigen::Vector3f& a,
                  const Eigen::Vector3f& b,
                  const Eigen::Vector3f& c,
                  const Eigen::Vector3f& d) {
    dst.push_back(a);
    dst.push_back(b);
    dst.push_back(c);
    dst.push_back(a);
    dst.push_back(c);
    dst.push_back(d);
  };
  const Eigen::Vector3f v000(mn.x(), mn.y(), mn.z());
  const Eigen::Vector3f v100(mx.x(), mn.y(), mn.z());
  const Eigen::Vector3f v110(mx.x(), mx.y(), mn.z());
  const Eigen::Vector3f v010(mn.x(), mx.y(), mn.z());
  const Eigen::Vector3f v001(mn.x(), mn.y(), mx.z());
  const Eigen::Vector3f v101(mx.x(), mn.y(), mx.z());
  const Eigen::Vector3f v111(mx.x(), mx.y(), mx.z());
  const Eigen::Vector3f v011(mn.x(), mx.y(), mx.z());

  quad(v000, v010, v011, v001);
  quad(v110, v100, v101, v111);
  quad(v000, v100, v101, v001);
  quad(v110, v010, v011, v111);
  quad(v001, v011, v111, v101);
  quad(v100, v110, v010, v000);
}

bool ray_hit_aabb(
    const Eigen::Vector3f& orig,
    const Eigen::Vector3f& inv_dir,
    const Eigen::Vector3f& bmin,
    const Eigen::Vector3f& bmax,
    float& io_best_t,
    Eigen::Vector3f& out_normal) noexcept {
  const Eigen::Vector3f t0 = (bmin - orig).cwiseProduct(inv_dir);
  const Eigen::Vector3f t1 = (bmax - orig).cwiseProduct(inv_dir);
  const Eigen::Vector3f tsmaller = t0.cwiseMin(t1);
  const Eigen::Vector3f tbigger = t0.cwiseMax(t1);

  float tmin = std::max({0.15f, tsmaller.x(), tsmaller.y(), tsmaller.z()});
  const float tmax = std::min({io_best_t, tbigger.x(), tbigger.y(), tbigger.z()});
  if (tmin >= tmax) return false;

  io_best_t = tmin;
  if (std::abs(tmin - tsmaller.x()) < 1e-4f) {
    out_normal = Eigen::Vector3f((inv_dir.x() > 0.0f) ? -1.0f : +1.0f, 0.0f, 0.0f);
  } else if (std::abs(tmin - tsmaller.y()) < 1e-4f) {
    out_normal = Eigen::Vector3f(0.0f, (inv_dir.y() > 0.0f) ? -1.0f : +1.0f, 0.0f);
  } else {
    out_normal = Eigen::Vector3f(0.0f, 0.0f, (inv_dir.z() > 0.0f) ? -1.0f : +1.0f);
  }
  return true;
}

std::uint32_t crc32_png(std::span<const std::uint8_t> bytes) noexcept {
  std::uint32_t crc = 0xFFFFFFFFu;
  for (std::uint8_t b : bytes) {
    crc ^= b;
    for (int k = 0; k < 8; ++k) {
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
  }
  return ~crc;
}

void write_be32(std::vector<std::uint8_t>& out, std::uint32_t v) {
  out.push_back(static_cast<std::uint8_t>((v >> 24) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((v >> 16) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>(v & 0xFFu));
}

void append_png_chunk(
    std::vector<std::uint8_t>& out,
    const char type[4],
    std::span<const std::uint8_t> payload) {
  write_be32(out, static_cast<std::uint32_t>(payload.size()));
  const std::size_t type_off = out.size();
  for (int i = 0; i < 4; ++i) out.push_back(static_cast<std::uint8_t>(type[i]));
  out.insert(out.end(), payload.begin(), payload.end());
  const std::uint32_t crc =
      crc32_png(std::span<const std::uint8_t>(out.data() + type_off, 4u + payload.size()));
  write_be32(out, crc);
}

}  // namespace

ShowcasePhysicalArena::ShowcasePhysicalArena(const KannalaBrandtIntrinsics& intr) : intr_(intr) {
  // Precompute unit fisheye rays in canonical cam RDF for fast multi-frame ray-casting
  precomputed_cam_rays_rdf_.resize(static_cast<std::size_t>(intr_.width) * intr_.height);
  for (std::uint32_t y = 0; y < intr_.height; ++y) {
    for (std::uint32_t x = 0; x < intr_.width; ++x) {
      precomputed_cam_rays_rdf_[static_cast<std::size_t>(y) * intr_.width + x] =
          unproject_pixel_to_unit_ray_rdf(intr_, x + 0.5, y + 0.5).cast<float>();
    }
  }

  auto add_box = [&](Eigen::Vector3f mn, Eigen::Vector3f mx, Eigen::Vector3f col, bool fol = false) {
    boxes_.push_back({mn, mx, col, fol});
    append_aabb_occlusion_tris(mn, mx, occ_tris_enu_);
  };

  // 1. Concrete Hangar Building + Portico Overhang + Support Columns (for real occlusion & X-ray tests!)
  add_box({21.0f, 5.2f, 0.0f}, {33.0f, 14.5f, 6.2f}, {0.48f, 0.50f, 0.53f});   // Main hangar block
  add_box({14.0f, 3.6f, 3.7f}, {21.0f, 10.6f, 4.35f}, {0.54f, 0.56f, 0.58f});  // Portico overhang slab
  add_box({14.2f, 3.8f, 0.0f}, {15.0f, 4.6f, 3.7f}, {0.44f, 0.46f, 0.49f});    // South portico pillar
  add_box({14.2f, 9.6f, 0.0f}, {15.0f, 10.4f, 3.7f}, {0.44f, 0.46f, 0.49f});   // North portico pillar
  add_box({9.5f, -5.8f, 0.0f}, {13.5f, -4.6f, 1.15f}, {0.50f, 0.52f, 0.54f});  // Low concrete jersey wall

  // 2. Flanking & Corridor Trees (trunks + canopies)
  struct TreeSpec {
    float x, y, h_trunk, r_crown;
  };
  const std::array<TreeSpec, 6> trees = {{
      {12.5f, -3.4f, 3.4f, 1.65f},
      {18.5f, +2.6f, 3.8f, 1.75f},
      {26.5f, -4.2f, 4.0f, 1.85f},
      {34.0f, +3.2f, 4.2f, 1.95f},
      {42.0f, -3.0f, 4.0f, 1.85f},
      {24.0f, -10.5f, 4.4f, 2.10f},
  }};
  for (const auto& tr : trees) {
    add_box(
        {tr.x - 0.24f, tr.y - 0.24f, 0.0f},
        {tr.x + 0.24f, tr.y + 0.24f, tr.h_trunk},
        {0.34f, 0.24f, 0.16f});
    add_box(
        {tr.x - tr.r_crown, tr.y - tr.r_crown, tr.h_trunk - 0.2f},
        {tr.x + tr.r_crown, tr.y + tr.r_crown, tr.h_trunk + 1.85f * tr.r_crown},
        {0.20f, 0.38f, 0.16f},
        true);
  }
}

void ShowcasePhysicalArena::render_fisheye_camera_feed_rgba8(
    const Sophus::SE3d& T_world_cam,
    ShowcaseLightingMode lighting,
    std::span<const PhysicalQuadInFeed> physical_peers,
    std::vector<std::uint8_t>& out_rgba8) const {
  const std::size_t num_px = static_cast<std::size_t>(intr_.width) * intr_.height;
  out_rgba8.resize(num_px * 4u);

  const Eigen::Matrix3f R_wc = T_world_cam.so3().matrix().cast<float>();
  const Eigen::Vector3f cam_o = T_world_cam.translation().cast<float>();

  Eigen::Vector3f sun_dir = Eigen::Vector3f(0.45f, -0.38f, 0.81f).normalized();
  if (lighting == ShowcaseLightingMode::kBrightDaylightGlare) {
    sun_dir = Eigen::Vector3f(0.88f, -0.18f, 0.44f).normalized();  // Low bright sun straight ahead!
  } else if (lighting == ShowcaseLightingMode::kTwilightHangar) {
    sun_dir = Eigen::Vector3f(-0.35f, 0.55f, 0.76f).normalized();
  }
  const Eigen::Vector3f inv_sun(
      1.0f / (std::abs(sun_dir.x()) > 1e-5f ? sun_dir.x() : 1e-5f),
      1.0f / (std::abs(sun_dir.y()) > 1e-5f ? sun_dir.y() : 1e-5f),
      1.0f / (std::abs(sun_dir.z()) > 1e-5f ? sun_dir.z() : 1e-5f));

  // Keep per-pixel depth buffer so physical peer drones in the camera feed occlude properly behind buildings!
  std::vector<float> ray_depth_m(num_px, 500.0f);

  for (std::size_t idx = 0; idx < num_px; ++idx) {
    const Eigen::Vector3f d_enu = (R_wc * precomputed_cam_rays_rdf_[idx]).normalized();
    const Eigen::Vector3f inv_d(
        1.0f / (std::abs(d_enu.x()) > 1e-6f ? d_enu.x() : 1e-6f),
        1.0f / (std::abs(d_enu.y()) > 1e-6f ? d_enu.y() : 1e-6f),
        1.0f / (std::abs(d_enu.z()) > 1e-6f ? d_enu.z() : 1e-6f));

    float best_t = 450.0f;
    int hit_kind = 0;  // 0 = sky, 1 = ground, 2 = box
    int hit_box_idx = -1;
    Eigen::Vector3f hit_n = Eigen::Vector3f::UnitZ();

    // Ground plane z = 0
    if (d_enu.z() < -1e-4f && cam_o.z() > 0.0f) {
      const float tg = -cam_o.z() / d_enu.z();
      if (tg > 0.15f && tg < best_t) {
        best_t = tg;
        hit_kind = 1;
        hit_n = Eigen::Vector3f::UnitZ();
      }
    }

    // Obstacles
    for (std::size_t b = 0; b < boxes_.size(); ++b) {
      Eigen::Vector3f nb;
      if (ray_hit_aabb(cam_o, inv_d, boxes_[b].bmin, boxes_[b].bmax, best_t, nb)) {
        hit_kind = 2;
        hit_box_idx = static_cast<int>(b);
        hit_n = nb;
      }
    }

    ray_depth_m[idx] = best_t;
    Eigen::Vector3f rgb(0.5f, 0.7f, 0.9f);

    // Sky synthesis
    auto eval_sky = [&](const Eigen::Vector3f& dir) -> Eigen::Vector3f {
      const float z_up = std::clamp(dir.z(), 0.0f, 1.0f);
      const float sun_dot = std::max(0.0f, dir.dot(sun_dir));
      if (lighting == ShowcaseLightingMode::kBrightDaylightGlare) {
        const float cloud =
            0.05f * std::sin(5.5f * dir.x() + 4.2f * dir.y()) * std::cos(7.0f * dir.z());
        Eigen::Vector3f s =
            Eigen::Vector3f(0.84f, 0.89f, 0.95f) * (1.0f - 0.18f * z_up) +
            Eigen::Vector3f(cloud, cloud, cloud);
        s += Eigen::Vector3f(0.32f, 0.28f, 0.20f) * std::pow(sun_dot, 8.0f);
        return s.cwiseMax(0.0f).cwiseMin(1.0f);
      }
      if (lighting == ShowcaseLightingMode::kTwilightHangar) {
        Eigen::Vector3f zenith(0.035f, 0.050f, 0.095f);
        Eigen::Vector3f horiz(0.11f, 0.12f, 0.19f);
        Eigen::Vector3f s = (1.0f - std::pow(z_up, 0.6f)) * horiz + std::pow(z_up, 0.6f) * zenith;
        s += Eigen::Vector3f(0.14f, 0.07f, 0.04f) * std::pow(sun_dot, 10.0f);
        return s.cwiseMax(0.0f).cwiseMin(1.0f);
      }
      // Standard crisp outdoor sky + soft clouds
      const float cloud =
          0.07f * std::max(0.0f, std::sin(6.5f * dir.x() + 5.0f * dir.y()) * std::cos(8.5f * dir.z()));
      Eigen::Vector3f zenith(0.26f, 0.50f, 0.86f);
      Eigen::Vector3f horiz(0.64f, 0.78f, 0.93f);
      Eigen::Vector3f s = (1.0f - std::pow(z_up, 0.55f)) * horiz + std::pow(z_up, 0.55f) * zenith;
      s += Eigen::Vector3f(cloud, cloud, 0.8f * cloud);
      s += Eigen::Vector3f(0.25f, 0.22f, 0.16f) * std::pow(sun_dot, 18.0f);
      return s.cwiseMax(0.0f).cwiseMin(1.0f);
    };

    const Eigen::Vector3f sky_col = eval_sky(d_enu);
    if (hit_kind == 0) {
      rgb = sky_col;
    } else {
      const Eigen::Vector3f hp = cam_o + best_t * d_enu;
      // Fast hard/soft sun shadow test
      float shadow = 1.0f;
      const Eigen::Vector3f sh_o = hp + 0.04f * hit_n;
      for (const auto& bx : boxes_) {
        float t_sh = 120.0f;
        Eigen::Vector3f dummy_n;
        if (ray_hit_aabb(sh_o, inv_sun, bx.bmin, bx.bmax, t_sh, dummy_n)) {
          shadow = 0.42f;
          break;
        }
      }

      Eigen::Vector3f albedo(0.25f, 0.40f, 0.18f);
      if (hit_kind == 1) {
        // Tarmac/asphalt apron near hangar (Y in [2.5..15.5], X in [6..36]), meadow grass elsewhere
        const bool on_tarmac = (hp.x() > 6.0f && hp.x() < 36.0f && hp.y() > 2.2f && hp.y() < 15.5f);
        if (on_tarmac) {
          const float panel =
              ((std::abs(std::fmod(hp.x(), 4.0f)) < 0.07f) ||
               (std::abs(std::fmod(hp.y(), 4.0f)) < 0.07f))
                  ? -0.04f
                  : 0.0f;
          const float grain = 0.015f * std::sin(9.0f * hp.x()) * std::cos(9.0f * hp.y());
          albedo = Eigen::Vector3f(0.27f + panel + grain, 0.29f + panel + grain, 0.32f + panel + grain);
        } else {
          const float mottle =
              0.045f * std::sin(1.4f * hp.x() + 0.9f * hp.y()) +
              0.025f * std::cos(4.3f * hp.x() - 3.7f * hp.y());
          albedo = Eigen::Vector3f(0.21f + 0.7f * mottle, 0.36f + 1.1f * mottle, 0.15f + 0.5f * mottle);
        }
      } else if (hit_box_idx >= 0) {
        const auto& bx = boxes_[static_cast<std::size_t>(hit_box_idx)];
        albedo = bx.albedo_rgb;
        if (bx.is_foliage) {
          const float leaf = 0.05f * std::sin(5.5f * hp.x() + 6.0f * hp.y() + 5.0f * hp.z());
          albedo += Eigen::Vector3f(0.6f * leaf, 1.1f * leaf, 0.4f * leaf);
        } else {
          // Architectural concrete seam lines every 1.5 m
          const bool seam = (std::abs(std::fmod(std::abs(hp.z()), 1.5f)) < 0.04f) ||
                            (std::abs(std::fmod(std::abs(hp.x() + hp.y()), 2.0f)) < 0.04f);
          if (seam) albedo *= 0.84f;
        }
      }

      const float ndotl = std::max(0.0f, hit_n.dot(sun_dir));
      const float hemi = 0.5f + 0.5f * hit_n.z();
      if (lighting == ShowcaseLightingMode::kBrightDaylightGlare) {
        rgb = albedo * (0.58f + 0.82f * ndotl * shadow + 0.22f * hemi);
      } else if (lighting == ShowcaseLightingMode::kTwilightHangar) {
        // Cool twilight ambient + warm hangar worklight near portico (15.5, 7.0, 3.5)
        const float d_lamp = (hp - Eigen::Vector3f(16.0f, 7.0f, 3.4f)).norm();
        const float lamp = 1.6f / (1.0f + 0.14f * d_lamp * d_lamp);
        rgb = albedo.cwiseProduct(
            Eigen::Vector3f(0.14f, 0.17f, 0.26f) * (0.5f + 0.5f * hemi) +
            Eigen::Vector3f(0.16f, 0.14f, 0.20f) * (ndotl * shadow) +
            Eigen::Vector3f(0.95f, 0.68f, 0.36f) * lamp);
      } else {
        rgb = albedo * (0.34f + 0.78f * ndotl * shadow + 0.18f * hemi);
      }

      // Distance atmospheric perspective blend into horizon sky
      const float fog = 1.0f - std::exp(-best_t * 0.0055f);
      rgb = (1.0f - fog) * rgb + fog * sky_col;
    }

    rgb = rgb.cwiseMax(0.0f).cwiseMin(1.0f);
    out_rgba8[idx * 4u + 0] = static_cast<std::uint8_t>(std::lround(rgb.x() * 255.0f));
    out_rgba8[idx * 4u + 1] = static_cast<std::uint8_t>(std::lround(rgb.y() * 255.0f));
    out_rgba8[idx * 4u + 2] = static_cast<std::uint8_t>(std::lround(rgb.z() * 255.0f));
    out_rgba8[idx * 4u + 3] = 255u;
  }

  // Paint visible physical 5" carbon quadrotors into the simulated camera video (respecting ray_depth_m!)
  const Sophus::SE3d T_cam_world = T_world_cam.inverse();
  for (const auto& pq : physical_peers) {
    const Eigen::Vector3d p_rdf = T_cam_world * pq.pos_enu_m;
    const double r_peer = p_rdf.norm();
    if (p_rdf.z() <= 0.25 || r_peer < 0.5 || r_peer > 65.0) continue;

    const auto px_opt = project_rdf_to_pixel(intr_, p_rdf);
    if (!px_opt.has_value()) continue;
    const double cx = px_opt->x();
    const double cy = px_opt->y();
    const double arm_px = std::clamp((intr_.fx * 0.19) / r_peer, 2.2, 160.0);

    const int x0 = std::max(0, static_cast<int>(std::floor(cx - 2.1 * arm_px)));
    const int x1 = std::min(static_cast<int>(intr_.width) - 1, static_cast<int>(std::ceil(cx + 2.1 * arm_px)));
    const int y0 = std::max(0, static_cast<int>(std::floor(cy - 2.1 * arm_px)));
    const int y1 = std::min(static_cast<int>(intr_.height) - 1, static_cast<int>(std::ceil(cy + 2.1 * arm_px)));

    const double angles[4] = {0.68, 2.46, 3.82, 5.60};
    const double tilt = 0.62;
    const double prop_r = 0.52 * arm_px;
    const double arm_hw = std::max(0.75, 0.10 * arm_px);

    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const std::size_t pidx = static_cast<std::size_t>(y) * intr_.width + static_cast<std::size_t>(x);
        if (ray_depth_m[pidx] < static_cast<float>(r_peer) - 0.15f) {
          continue;  // Occluded behind physical building/tree!
        }
        const double dx = (x + 0.5) - cx;
        const double dy = (y + 0.5) - cy;
        Eigen::Vector3d col(
            out_rgba8[pidx * 4u + 0] / 255.0,
            out_rgba8[pidx * 4u + 1] / 255.0,
            out_rgba8[pidx * 4u + 2] / 255.0);
        const Eigen::Vector3d carbon(0.06, 0.07, 0.09);

        for (double ang : angles) {
          const double vx = arm_px * std::cos(ang);
          const double vy = arm_px * std::sin(ang) * tilt;
          const double v2 = std::max(1e-4, vx * vx + vy * vy);
          const double t_seg = std::clamp((dx * vx + dy * vy) / v2, 0.0, 1.0);
          const double d_arm = std::hypot(dx - t_seg * vx, dy - t_seg * vy);
          const double a_arm = std::clamp(arm_hw + 0.55 - d_arm, 0.0, 1.0) * 0.94;
          col = (1.0 - a_arm) * col + a_arm * carbon;

          const double pd = std::hypot(dx - vx, (dy - vy) / tilt);
          const double a_prop = std::clamp(1.0 - pd / std::max(prop_r, 0.9), 0.0, 1.0) * 0.22;
          col = (1.0 - a_prop) * col + a_prop * Eigen::Vector3d(0.22, 0.24, 0.27);

          if (pq.has_cob_beacon) {
            const double d_led = std::hypot(dx - 0.72 * vx, dy - 0.72 * vy);
            const double glow = std::exp(-(d_led * d_led) / std::max(1.8, 0.08 * arm_px * arm_px));
            if (glow > 0.02) {
              const Eigen::Vector3d led_c = pq.cob_rgb.cast<double>();
              col = (1.0 - 0.85 * glow) * col + (0.85 * glow) * led_c;
            }
          }
        }
        const double ell = std::hypot(dx / std::max(0.9, 0.44 * arm_px), dy / std::max(0.7, 0.26 * arm_px));
        const double a_fuse = std::clamp((1.15 - ell) * 2.2, 0.0, 1.0);
        col = (1.0 - a_fuse) * col + a_fuse * carbon;

        out_rgba8[pidx * 4u + 0] = static_cast<std::uint8_t>(std::clamp(col.x() * 255.0, 0.0, 255.0));
        out_rgba8[pidx * 4u + 1] = static_cast<std::uint8_t>(std::clamp(col.y() * 255.0, 0.0, 255.0));
        out_rgba8[pidx * 4u + 2] = static_cast<std::uint8_t>(std::clamp(col.z() * 255.0, 0.0, 255.0));
      }
    }
  }
}

bool write_rgba8_png(
    const std::string& path,
    std::uint32_t width,
    std::uint32_t height,
    std::span<const std::uint8_t> rgba8) {
  if (width == 0 || height == 0 || rgba8.size() != static_cast<std::size_t>(width) * height * 4u) {
    return false;
  }
  std::filesystem::create_directories(std::filesystem::path(path).parent_path());

  // Build filtered scanlines (filter byte 0 = None per row)
  const std::size_t row_bytes = static_cast<std::size_t>(width) * 4u;
  std::vector<std::uint8_t> raw;
  raw.reserve(static_cast<std::size_t>(height) * (1u + row_bytes));
  for (std::uint32_t y = 0; y < height; ++y) {
    raw.push_back(0u);
    const auto* src = rgba8.data() + static_cast<std::size_t>(y) * row_bytes;
    raw.insert(raw.end(), src, src + row_bytes);
  }

  // Wrap in valid RFC 1950 zlib stream (compressed DEFLATE when ZLIB is available, else stored blocks)
  std::vector<std::uint8_t> zdat;
#if defined(AR_FPV_HAS_ZLIB)
  uLongf comp_bound = compressBound(static_cast<uLong>(raw.size()));
  zdat.resize(static_cast<std::size_t>(comp_bound));
  if (compress2(
          zdat.data(),
          &comp_bound,
          raw.data(),
          static_cast<uLong>(raw.size()),
          6) == Z_OK) {
    zdat.resize(static_cast<std::size_t>(comp_bound));
  } else {
    zdat.clear();
  }
#endif
  if (zdat.empty()) {
    zdat.reserve(raw.size() + (raw.size() / 65535u + 2u) * 5u + 6u);
    zdat.push_back(0x78u);
    zdat.push_back(0x01u);

    std::uint32_t s1 = 1u;
    std::uint32_t s2 = 0u;
    std::size_t pos = 0;
    while (pos < raw.size()) {
      const std::size_t chunk = std::min<std::size_t>(65535u, raw.size() - pos);
      const bool is_last = (pos + chunk == raw.size());
      zdat.push_back(is_last ? 0x01u : 0x00u);
      const auto len16 = static_cast<std::uint16_t>(chunk);
      const auto nlen16 = static_cast<std::uint16_t>(~len16);
      zdat.push_back(static_cast<std::uint8_t>(len16 & 0xFFu));
      zdat.push_back(static_cast<std::uint8_t>((len16 >> 8) & 0xFFu));
      zdat.push_back(static_cast<std::uint8_t>(nlen16 & 0xFFu));
      zdat.push_back(static_cast<std::uint8_t>((nlen16 >> 8) & 0xFFu));
      zdat.insert(zdat.end(), raw.data() + pos, raw.data() + pos + chunk);

      for (std::size_t i = 0; i < chunk; ++i) {
        s1 = (s1 + raw[pos + i]) % 65521u;
        s2 = (s2 + s1) % 65521u;
      }
      pos += chunk;
    }
    const std::uint32_t adler = (s2 << 16) | s1;
    write_be32(zdat, adler);
  }

  std::vector<std::uint8_t> png = {0x89u, 'P', 'N', 'G', 0x0Du, 0x0Au, 0x1Au, 0x0Au};
  std::vector<std::uint8_t> ihdr;
  write_be32(ihdr, width);
  write_be32(ihdr, height);
  ihdr.push_back(8u);  // 8-bit
  ihdr.push_back(6u);  // RGBA truecolor+alpha
  ihdr.push_back(0u);
  ihdr.push_back(0u);
  ihdr.push_back(0u);
  append_png_chunk(png, "IHDR", ihdr);
  append_png_chunk(png, "IDAT", zdat);
  append_png_chunk(png, "IEND", {});

  std::ofstream ofs(path, std::ios::binary);
  if (!ofs) return false;
  ofs.write(reinterpret_cast<const char*>(png.data()), static_cast<std::streamsize>(png.size()));
  return ofs.good();
}

std::vector<std::uint8_t> compose_2x2_grid_rgba8(
    std::uint32_t pw,
    std::uint32_t ph,
    const std::vector<std::uint8_t>& tl,
    const std::vector<std::uint8_t>& tr,
    const std::vector<std::uint8_t>& bl,
    const std::vector<std::uint8_t>& br) {
  const std::uint32_t gw = pw * 2u;
  const std::uint32_t gh = ph * 2u;
  std::vector<std::uint8_t> out(static_cast<std::size_t>(gw) * gh * 4u, 255u);
  auto blit = [&](const std::vector<std::uint8_t>& src, std::uint32_t ox, std::uint32_t oy) {
    if (src.size() != static_cast<std::size_t>(pw) * ph * 4u) return;
    for (std::uint32_t y = 0; y < ph; ++y) {
      std::memcpy(
          &out[(static_cast<std::size_t>(oy + y) * gw + ox) * 4u],
          &src[(static_cast<std::size_t>(y) * pw) * 4u],
          static_cast<std::size_t>(pw) * 4u);
    }
  };
  blit(tl, 0u, 0u);
  blit(tr, pw, 0u);
  blit(bl, 0u, ph);
  blit(br, pw, ph);
  return out;
}

bool load_real_rtx_keyframe(
    const std::string& capture_dir,
    int keyframe_index,
    KannalaBrandtIntrinsics* out_intr,
    RealRtxKeyframe* out_kf) {
  if (out_intr == nullptr || out_kf == nullptr) return false;
  const std::filesystem::path man_path =
      std::filesystem::path(capture_dir) / "capture_manifest.json";
  if (!std::filesystem::exists(man_path)) return false;

  std::ifstream ifs(man_path);
  if (!ifs) return false;
  nlohmann::json j;
  try {
    ifs >> j;
  } catch (...) {
    return false;
  }
  if (!j.contains("keyframes") || !j["keyframes"].is_array() || j["keyframes"].empty()) {
    return false;
  }

  KannalaBrandtIntrinsics intr{};
  if (j.contains("intrinsics")) {
    const auto& ij = j["intrinsics"];
    intr.width = ij.value("width", 1280u);
    intr.height = ij.value("height", 720u);
    intr.fx = ij.value("fx", 611.15);
    intr.fy = ij.value("fy", 611.15);
    intr.cx = ij.value("cx", 640.0);
    intr.cy = ij.value("cy", 360.0);
    if (ij.contains("k") && ij["k"].is_array() && ij["k"].size() >= 4u) {
      for (std::size_t i = 0; i < 4; ++i) intr.k[i] = ij["k"][i].get<double>();
    }
    intr.max_fov_deg = ij.value("max_fov_deg", 140.0);
  }

  const auto& kfs = j["keyframes"];
  const int idx = std::clamp(keyframe_index, 0, static_cast<int>(kfs.size()) - 1);
  const auto& kfj = kfs[static_cast<std::size_t>(idx)];
  const std::filesystem::path rgb_path =
      std::filesystem::path(capture_dir) / kfj.value("rgb_raw_file", std::string{});
  const std::size_t rgb_bytes = static_cast<std::size_t>(intr.width) * intr.height * 3u;
  std::ifstream rfs(rgb_path, std::ios::binary);
  if (!rfs) return false;
  std::vector<std::uint8_t> rgb(rgb_bytes);
  rfs.read(reinterpret_cast<char*>(rgb.data()), static_cast<std::streamsize>(rgb_bytes));
  if (static_cast<std::size_t>(rfs.gcount()) != rgb_bytes) return false;

  Eigen::Vector3d p(0.0, 0.0, 2.0);
  if (kfj.contains("p_enu_cam_prior_m") && kfj["p_enu_cam_prior_m"].size() == 3u) {
    p = Eigen::Vector3d(
        kfj["p_enu_cam_prior_m"][0].get<double>(),
        kfj["p_enu_cam_prior_m"][1].get<double>(),
        kfj["p_enu_cam_prior_m"][2].get<double>());
  }
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  if (kfj.contains("q_enu_cam_prior_xyzw") && kfj["q_enu_cam_prior_xyzw"].size() == 4u) {
    q = Eigen::Quaterniond(
        kfj["q_enu_cam_prior_xyzw"][3].get<double>(),
        kfj["q_enu_cam_prior_xyzw"][0].get<double>(),
        kfj["q_enu_cam_prior_xyzw"][1].get<double>(),
        kfj["q_enu_cam_prior_xyzw"][2].get<double>());
    if (q.squaredNorm() > 1e-12) q.normalize();
  }

  out_kf->T_world_cam = Sophus::SE3d(q, p);
  out_kf->t_exp_mid_us = kfj.value("t_exp_mid_us", 1000000ULL);
  out_kf->rgba8.resize(static_cast<std::size_t>(intr.width) * intr.height * 4u);
  for (std::size_t i = 0; i < static_cast<std::size_t>(intr.width) * intr.height; ++i) {
    out_kf->rgba8[i * 4u + 0] = rgb[i * 3u + 0];
    out_kf->rgba8[i * 4u + 1] = rgb[i * 3u + 1];
    out_kf->rgba8[i * 4u + 2] = rgb[i * 3u + 2];
    out_kf->rgba8[i * 4u + 3] = 255u;
  }
  *out_intr = intr;
  return true;
}

}  // namespace ar_fpv::visual_showcase
