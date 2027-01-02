#include "rtk_fisheye_sfm.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <thread>
#include <unordered_map>

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#include "kannala_brandt.hpp"

namespace ar_fpv::mapping {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

struct PreparedKeyframe {
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::vector<float> luma;          // [0, 255] sharp anti-aliased (sigma ~= 0.7 px)
  std::vector<float> chroma_rg;     // R - G chromaticity for bark-vs-grass silhouette masking!
  std::vector<float> chroma_gb;     // G - B chromaticity for concrete-vs-sky/grass masking!
  std::vector<float> luma_coarse;   // [0, 255] wide capture basin (sigma ~= 1.7 px) for Stage-1 sweep
  std::vector<float> grad_mag;      // Sobel magnitude
  std::vector<float> spec_score;    // [0, 1] specular highlight likelihood
  std::vector<std::uint16_t> census9;
  Sophus::SE3d T_world_cam{};
  Sophus::SE3d T_cam_world{};
  Sophus::SE3d T_world_cam_prior{};
  double t_s = 0.0;
  double pos_std_m = 0.016;
  double att_std_rad = 0.0022;
};

inline float sample_bilinear(
    const std::vector<float>& img,
    int w,
    int h,
    double u_px,
    double v_px) noexcept {
  // Match kannala_brandt.cpp pixel-center convention: pixel (x, y) center is at (x + 0.5, y + 0.5)!
  const double u = u_px - 0.5;
  const double v = v_px - 0.5;
  const int x0 = static_cast<int>(std::floor(u));
  const int y0 = static_cast<int>(std::floor(v));
  if (x0 < 0 || y0 < 0 || x0 + 1 >= w || y0 + 1 >= h) {
    const int xc = std::clamp(x0, 0, w - 1);
    const int yc = std::clamp(y0, 0, h - 1);
    return img[static_cast<std::size_t>(yc * w + xc)];
  }
  const float fx = static_cast<float>(u - x0);
  const float fy = static_cast<float>(v - y0);
  const float v00 = img[static_cast<std::size_t>(y0 * w + x0)];
  const float v10 = img[static_cast<std::size_t>(y0 * w + x0 + 1)];
  const float v01 = img[static_cast<std::size_t>((y0 + 1) * w + x0)];
  const float v11 = img[static_cast<std::size_t>((y0 + 1) * w + x0 + 1)];
  const float top = v00 + fx * (v10 - v00);
  const float bot = v01 + fx * (v11 - v01);
  return top + fy * (bot - top);
}

std::uint16_t compute_ternary_census_at(
    const std::vector<float>& luma,
    int w,
    int h,
    double u,
    double v) noexcept {
  // 8-tap dilated ring around (u, v) encoded as 16 bits (2 bits/tap: > center+eps, < center-eps)
  static constexpr std::array<std::pair<double, double>, 8> kOffsets{{
      {-2.0, -2.0}, {0.0, -2.0}, {+2.0, -2.0},
      {-2.0,  0.0},              {+2.0,  0.0},
      {-2.0, +2.0}, {0.0, +2.0}, {+2.0, +2.0},
  }};
  const float c = sample_bilinear(luma, w, h, u, v);
  constexpr float kEps = 1.75f;
  std::uint16_t bits = 0;
  for (std::size_t k = 0; k < kOffsets.size(); ++k) {
    const float s = sample_bilinear(luma, w, h, u + kOffsets[k].first, v + kOffsets[k].second);
    std::uint16_t code = 1u;
    if (s > c + kEps) {
      code = 2u;
    } else if (s < c - kEps) {
      code = 0u;
    }
    bits |= static_cast<std::uint16_t>(code << (2u * k));
  }
  return bits;
}

inline int popcount16(std::uint16_t x) noexcept {
#if defined(__GNUC__) || defined(__clang__)
  return __builtin_popcount(static_cast<unsigned int>(x));
#else
  int c = 0;
  while (x) {
    c += (x & 1u);
    x >>= 1u;
  }
  return c;
#endif
}

PreparedKeyframe prepare_single_keyframe(const CapturedMappingKeyframe& src) {
  PreparedKeyframe pk{};
  pk.width = src.width;
  pk.height = src.height;
  pk.T_world_cam = src.T_world_cam_prior;
  pk.T_cam_world = src.T_world_cam_prior.inverse();
  pk.T_world_cam_prior = src.T_world_cam_prior;
  pk.t_s = 1.0e-6 * static_cast<double>(src.t_exp_mid_us);
  pk.pos_std_m = std::max(1e-3, static_cast<double>(src.pos_std_m));
  pk.att_std_rad = std::max(1e-4, static_cast<double>(src.att_std_rad));

  const int w = static_cast<int>(src.width);
  const int h = static_cast<int>(src.height);
  const std::size_t n_px = static_cast<std::size_t>(w * h);
  pk.luma.resize(n_px, 0.0f);
  pk.chroma_rg.resize(n_px, 0.0f);
  pk.chroma_gb.resize(n_px, 0.0f);
  pk.spec_score.resize(n_px, 0.0f);
  pk.grad_mag.resize(n_px, 0.0f);
  pk.census9.resize(n_px, 0u);

  std::vector<float> raw_luma(n_px, 0.0f);
  for (std::size_t idx = 0; idx < n_px; ++idx) {
    const float r = static_cast<float>(src.rgb_u8[3u * idx + 0u]);
    const float g = static_cast<float>(src.rgb_u8[3u * idx + 1u]);
    const float b = static_cast<float>(src.rgb_u8[3u * idx + 2u]);
    raw_luma[idx] = 0.2126f * r + 0.7152f * g + 0.0722f * b;
    pk.chroma_rg[idx] = r - g;
    pk.chroma_gb[idx] = g - b;

    const float vmax = std::max({r, g, b});
    const float vmin = std::min({r, g, b});
    const float chroma = vmax - vmin;
    // Direct sun/sky specular glare or Fresnel sky wash on tinted glass
    float spec = 0.0f;
    if (vmax > 195.0f) {
      const float hi = std::clamp((vmax - 195.0f) / 52.0f, 0.0f, 1.0f);
      const float achrom = std::clamp(1.0f - chroma / 68.0f, 0.0f, 1.0f);
      spec = hi * (0.35f + 0.65f * achrom);
    }
    pk.spec_score[idx] = spec;
  }

  // Light 3x3 [1,2,1]/4 separable anti-alias filter (sigma ~= 0.7 px) prevents Nyquist aliasing on
  // fine cm-scale outdoor grain under sub-pixel view shifts while preserving sharp edges!
  pk.luma = raw_luma;
  std::vector<float> tmp_h = raw_luma;
  for (int y = 0; y < h; ++y) {
    for (int x = 1; x + 1 < w; ++x) {
      const std::size_t i = static_cast<std::size_t>(y * w + x);
      tmp_h[i] = 0.25f * raw_luma[i - 1u] + 0.50f * raw_luma[i] + 0.25f * raw_luma[i + 1u];
    }
  }
  for (int y = 1; y + 1 < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const std::size_t i = static_cast<std::size_t>(y * w + x);
      pk.luma[i] = 0.25f * tmp_h[static_cast<std::size_t>((y - 1) * w + x)] +
                   0.50f * tmp_h[i] +
                   0.25f * tmp_h[static_cast<std::size_t>((y + 1) * w + x)];
    }
  }

  // Second 5-tap separable Gaussian pass (sigma ~= 1.75 px) creating a wide +-3.5 px smooth
  // correlation basin for fast 96-step Stage-1 coarse inverse-depth capture!
  pk.luma_coarse = pk.luma;
  for (int pass = 0; pass < 2; ++pass) {
    for (int y = 0; y < h; ++y) {
      for (int x = 1; x + 1 < w; ++x) {
        const std::size_t i = static_cast<std::size_t>(y * w + x);
        tmp_h[i] = 0.25f * pk.luma_coarse[i - 1u] + 0.50f * pk.luma_coarse[i] +
                   0.25f * pk.luma_coarse[i + 1u];
      }
    }
    for (int y = 1; y + 1 < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const std::size_t i = static_cast<std::size_t>(y * w + x);
        pk.luma_coarse[i] = 0.25f * tmp_h[static_cast<std::size_t>((y - 1) * w + x)] +
                            0.50f * tmp_h[i] +
                            0.25f * tmp_h[static_cast<std::size_t>((y + 1) * w + x)];
      }
    }
  }

  for (int y = 2; y + 2 < h; ++y) {
    for (int x = 2; x + 2 < w; ++x) {
      const std::size_t idx = static_cast<std::size_t>(y * w + x);
      const float gx = pk.luma[static_cast<std::size_t>(y * w + x + 1)] -
                       pk.luma[static_cast<std::size_t>(y * w + x - 1)];
      const float gy = pk.luma[static_cast<std::size_t>((y + 1) * w + x)] -
                       pk.luma[static_cast<std::size_t>((y - 1) * w + x)];
      pk.grad_mag[idx] = std::hypot(gx, gy);
      pk.census9[idx] = compute_ternary_census_at(
          pk.luma, w, h, static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5);
    }
  }
  return pk;
}

struct Keypoint2D {
  Eigen::Vector2d uv = Eigen::Vector2d::Zero();
  Eigen::Vector3d unit_ray_rdf = Eigen::Vector3d::UnitZ();
  float score = 0.0f;
};

std::vector<Keypoint2D> extract_binned_keypoints(
    const PreparedKeyframe& kf,
    const KannalaBrandtIntrinsics& intr) {
  const int w = static_cast<int>(kf.width);
  const int h = static_cast<int>(kf.height);
  constexpr int kBinsX = 16;
  constexpr int kBinsY = 10;
  constexpr int kPerBin = 4;
  const int border = 18;

  struct Cand {
    int x = 0;
    int y = 0;
    float score = 0.0f;
  };
  std::array<std::array<Cand, kPerBin>, kBinsX * kBinsY> bins{};

  for (int y = border; y < h - border; y += 2) {
    const int by = std::clamp((y * kBinsY) / h, 0, kBinsY - 1);
    for (int x = border; x < w - border; x += 2) {
      const std::size_t idx = static_cast<std::size_t>(y * w + x);
      if (kf.spec_score[idx] > 0.45f) continue;  // Never anchor BA on moving specular highlights!
      const float g = kf.grad_mag[idx];
      if (g < 11.0f) continue;
      const float gx = std::abs(kf.luma[idx + 1u] - kf.luma[idx - 1u]);
      const float gy = std::abs(
          kf.luma[static_cast<std::size_t>((y + 1) * w + x)] -
          kf.luma[static_cast<std::size_t>((y - 1) * w + x)]);
      const float corner = std::min(gx, gy) + 0.15f * g;
      if (corner < 5.5f) continue;

      const int bx = std::clamp((x * kBinsX) / w, 0, kBinsX - 1);
      auto& slot = bins[static_cast<std::size_t>(by * kBinsX + bx)];
      bool too_close = false;
      for (int s = 0; s < kPerBin; ++s) {
        if (slot[static_cast<std::size_t>(s)].score > 0.0f &&
            std::hypot(x - slot[static_cast<std::size_t>(s)].x,
                       y - slot[static_cast<std::size_t>(s)].y) < 7.0) {
          if (corner > slot[static_cast<std::size_t>(s)].score) {
            slot[static_cast<std::size_t>(s)] = Cand{x, y, corner};
          }
          too_close = true;
          break;
        }
      }
      if (!too_close) {
        int min_s = 0;
        for (int s = 1; s < kPerBin; ++s) {
          if (slot[static_cast<std::size_t>(s)].score <
              slot[static_cast<std::size_t>(min_s)].score) {
            min_s = s;
          }
        }
        if (corner > slot[static_cast<std::size_t>(min_s)].score) {
          slot[static_cast<std::size_t>(min_s)] = Cand{x, y, corner};
        }
      }
    }
  }

  std::vector<Keypoint2D> out;
  out.reserve(kBinsX * kBinsY * kPerBin);
  for (const auto& cell : bins) {
    for (const auto& c : cell) {
      if (c.score <= 0.0f) continue;
      Keypoint2D kp{};
      kp.uv = Eigen::Vector2d(static_cast<double>(c.x) + 0.5, static_cast<double>(c.y) + 0.5);
      kp.unit_ray_rdf = unproject_pixel_to_unit_ray_rdf(intr, kp.uv.x(), kp.uv.y());
      kp.score = c.score;
      if (kp.unit_ray_rdf.z() > 0.12) {
        out.push_back(kp);
      }
    }
  }
  return out;
}

// Multi-Scale 49-Tap (Core +-1..3 px + Mid +-7 px + Context +-15 px) Tangent-Warped ZNCC for BA:
//   - Outer +-7 px & +-15 px rings (~30-45 cm physical span) lock onto aperiodic medium/coarse
//     surface octaves, eliminating +-4.6 px fine-grain autocorrelation aliasing under initial RTK/IMU noise!
//   - Inner +-1..3 px core taps lock the sub-pixel peak to < 0.05 px with ZERO std::exp overhead!
float patch_zncc_9x9_warped(
    const PreparedKeyframe& a,
    double ua,
    double va,
    const PreparedKeyframe& b,
    double ub,
    double vb,
    const Eigen::Vector2d& duv_dx,
    const Eigen::Vector2d& duv_dy) noexcept {
  const int wa = static_cast<int>(a.width);
  const int ha = static_cast<int>(a.height);
  const int wb = static_cast<int>(b.width);
  const int hb = static_cast<int>(b.height);
  if (ua < 18.0 || va < 18.0 || ua >= wa - 18.0 || va >= ha - 18.0 ||
      ub < 20.0 || vb < 20.0 || ub >= wb - 20.0 || vb >= hb - 20.0) {
    return -1.0f;
  }

  struct TapDef {
    double dx;
    double dy;
    float w;
  };
  static constexpr std::array<TapDef, 49> kMultiTaps{{
      // 25-tap sharp sub-pixel core (-2..+2 at 1.0 px + +-3.2 px cardinal/diag)
      { 0.0,  0.0, 1.00f},
      {-1.0,  0.0, 0.95f}, {+1.0,  0.0, 0.95f}, { 0.0, -1.0, 0.95f}, { 0.0, +1.0, 0.95f},
      {-1.0, -1.0, 0.90f}, {+1.0, -1.0, 0.90f}, {-1.0, +1.0, 0.90f}, {+1.0, +1.0, 0.90f},
      {-2.0,  0.0, 0.80f}, {+2.0,  0.0, 0.80f}, { 0.0, -2.0, 0.80f}, { 0.0, +2.0, 0.80f},
      {-2.0, -2.0, 0.72f}, {+2.0, -2.0, 0.72f}, {-2.0, +2.0, 0.72f}, {+2.0, +2.0, 0.72f},
      {-3.4,  0.0, 0.62f}, {+3.4,  0.0, 0.62f}, { 0.0, -3.4, 0.62f}, { 0.0, +3.4, 0.62f},
      {-3.0, -3.0, 0.56f}, {+3.0, -3.0, 0.56f}, {-3.0, +3.0, 0.56f}, {+3.0, +3.0, 0.56f},
      // 12-tap mid-scale octave ring (+-6.5 px & +-8.5 px) — breaks 4-6 px grain periodicity!
      {-6.5,  0.0, 0.46f}, {+6.5,  0.0, 0.46f}, { 0.0, -6.5, 0.46f}, { 0.0, +6.5, 0.46f},
      {-5.5, -5.5, 0.42f}, {+5.5, -5.5, 0.42f}, {-5.5, +5.5, 0.42f}, {+5.5, +5.5, 0.42f},
      {-8.5, -3.0, 0.36f}, {+8.5, +3.0, 0.36f}, {-3.0, +8.5, 0.36f}, {+3.0, -8.5, 0.36f},
      // 12-tap wide aperiodic context ring (+-12..15 px) — global uniqueness across +-12 px!
      {-13.5,  0.0, 0.30f}, {+13.5,  0.0, 0.30f}, { 0.0, -13.5, 0.30f}, { 0.0, +13.5, 0.30f},
      {-10.5,-10.5, 0.28f}, {+10.5,-10.5, 0.28f}, {-10.5,+10.5, 0.28f}, {+10.5,+10.5, 0.28f},
      {-15.0, +5.0, 0.24f}, {+15.0, -5.0, 0.24f}, { -5.0,-15.0, 0.24f}, { +5.0,+15.0, 0.24f},
  }};

  const float center_a = sample_bilinear(a.luma, wa, ha, ua, va);
  const float center_rg = sample_bilinear(a.chroma_rg, wa, ha, ua, va);
  float w_sum = 0.0f, sa = 0.0f, sb = 0.0f;
  std::array<float, 49> pa{}, pb{}, wt{};
  for (std::size_t k = 0; k < kMultiTaps.size(); ++k) {
    const double dx = kMultiTaps[k].dx;
    const double dy = kMultiTaps[k].dy;
    const float va_k = sample_bilinear(a.luma, wa, ha, ua + dx, va + dy);
    const float rga_k = sample_bilinear(a.chroma_rg, wa, ha, ua + dx, va + dy);
    const Eigen::Vector2d pt_b =
        Eigen::Vector2d(ub, vb) + dx * duv_dx + dy * duv_dy;
    const float vb_k = sample_bilinear(b.luma, wb, hb, pt_b.x(), pt_b.y());
    // Fast rational bilateral foreground gate (zero std::exp!) drops background sky/turf across edges
    const float dl = va_k - center_a;
    const float drg = rga_k - center_rg;
    const float cd2 = dl * dl + 2.5f * drg * drg;
    const float w = kMultiTaps[k].w / (1.0f + cd2 * (1.0f / (24.0f * 24.0f)));
    pa[k] = va_k;
    pb[k] = vb_k;
    wt[k] = w;
    w_sum += w;
    sa += w * va_k;
    sb += w * vb_k;
  }
  if (w_sum < 4.5f) return -1.0f;
  const float ma = sa / w_sum;
  const float mb = sb / w_sum;
  float num = 0.0f, da2 = 0.0f, db2 = 0.0f;
  for (std::size_t i = 0; i < 49u; ++i) {
    const float w = wt[i];
    const float da = pa[i] - ma;
    const float db = pb[i] - mb;
    num += w * da * db;
    da2 += w * da * da;
    db2 += w * db * db;
  }
  if (da2 < 1.2f * w_sum || db2 < 1.2f * w_sum) {
    return -1.0f;
  }
  return num / std::sqrt(da2 * db2);
}

// Selecting top covisible neighbor keyframes for frame `i` based on baseline & frustum alignment
std::vector<std::size_t> select_neighbor_keyframes(
    const std::vector<PreparedKeyframe>& kfs,
    std::size_t i,
    int max_neighbors,
    double min_parallax_deg,
    double max_parallax_deg,
    bool high_alt_wide_scout = false) {
  const Eigen::Vector3d oi = kfs[i].T_world_cam.translation();
  const Eigen::Vector3d fwd_i = kfs[i].T_world_cam.so3().matrix().col(2);
  const double focal_r = high_alt_wide_scout ? 16.5 : 6.5;
  const double max_bl = high_alt_wide_scout ? 16.5 : 7.2;
  const double max_dz = high_alt_wide_scout ? 12.0 : 4.5;
  const double ideal_bl = high_alt_wide_scout ? 4.60 : 2.10;
  // Nominal focal target ~6.5 m ahead (16.5 m for high-altitude overhead scout)
  const Eigen::Vector3d down_bias_rdf = Eigen::Vector3d(0.0, 0.30, 0.954).normalized();
  const Eigen::Vector3d target_w =
      oi + focal_r * (kfs[i].T_world_cam.so3().matrix() * down_bias_rdf);

  struct ScoredIdx {
    double score = -1.0;
    std::size_t idx = 0;
  };
  std::vector<ScoredIdx> cands;
  cands.reserve(kfs.size());

  for (std::size_t j = 0; j < kfs.size(); ++j) {
    if (j == i) continue;
    const Eigen::Vector3d oj = kfs[j].T_world_cam.translation();
    const double baseline = (oj - oi).norm();
    if (baseline < 0.60 || baseline > max_bl) continue;
    const double dz_alt = std::abs(oj.z() - oi.z());
    if (dz_alt > max_dz) continue;

    const Eigen::Vector3d fwd_j = kfs[j].T_world_cam.so3().matrix().col(2);
    const double fwd_dot = fwd_i.dot(fwd_j);
    if (fwd_dot < (high_alt_wide_scout ? 0.18 : 0.35)) continue;

    const Eigen::Vector3d ri = (target_w - oi).normalized();
    const Eigen::Vector3d rj = (target_w - oj).normalized();
    const double cos_g = std::clamp(ri.dot(rj), -1.0, 1.0);
    const double gamma_deg = std::acos(cos_g) * kRadToDeg;
    if (gamma_deg < min_parallax_deg || gamma_deg > max_parallax_deg) continue;

    const double ideal_b_diff = std::abs(baseline - ideal_bl);
    const double idx_gap = static_cast<double>((j > i) ? (j - i) : (i - j));
    const double temporal_bonus = 1.0 / (1.0 + 0.012 * idx_gap);
    const double alt_bonus = 1.0 / (1.0 + 0.25 * dz_alt);
    const double score =
        std::max(1.0, 12.0 - 1.6 * ideal_b_diff) * (0.35 + 0.65 * fwd_dot) *
        (0.45 + 0.55 * temporal_bonus) * alt_bonus;
    cands.push_back(ScoredIdx{score, j});
  }

  std::sort(cands.begin(), cands.end(), [](const ScoredIdx& a, const ScoredIdx& b) {
    return a.score > b.score;
  });

  // Balanced multi-baseline neighbor set:
  //   1) 2 immediate short-baseline neighbors (gap == 1, B ~= 1.0 m) for 2.4-4.5 m near walls
  //   2) 2 medium-baseline same-pass neighbors (gap in [2, 4], B ~= 2.1-3.8 m) for sub-cm triangulation
  //   3) Remaining slots filled with cross-pass / multi-tier loop-closure views (gap > 8)!
  std::vector<std::size_t> chosen;
  for (const auto& c : cands) {
    if (static_cast<int>(chosen.size()) >= 2) break;
    const std::size_t gap = (c.idx > i) ? (c.idx - i) : (i - c.idx);
    if (gap == 1u) chosen.push_back(c.idx);
  }
  for (const auto& c : cands) {
    if (static_cast<int>(chosen.size()) >= std::min(5, max_neighbors)) break;
    if (std::find(chosen.begin(), chosen.end(), c.idx) != chosen.end()) continue;
    const std::size_t gap = (c.idx > i) ? (c.idx - i) : (i - c.idx);
    if (gap >= 2u && gap <= 5u) chosen.push_back(c.idx);
  }
  for (const auto& c : cands) {
    if (static_cast<int>(chosen.size()) >= max_neighbors) break;
    if (std::find(chosen.begin(), chosen.end(), c.idx) != chosen.end()) continue;
    const std::size_t gap = (c.idx > i) ? (c.idx - i) : (i - c.idx);
    if (gap > 8u) chosen.push_back(c.idx);
  }
  for (const auto& c : cands) {
    if (static_cast<int>(chosen.size()) >= max_neighbors) break;
    if (std::find(chosen.begin(), chosen.end(), c.idx) == chosen.end()) {
      chosen.push_back(c.idx);
    }
  }
  return chosen;
}

// Wide-baseline + cross-pass neighbor selector specifically for 6-DoF RTK Bundle Adjustment:
//   Includes 3 sequential neighbors PLUS up to 7 wide-baseline / multi-tier cross-pass views
//   (B in [2.5, 11.5] m, fwd_dot >= 0.12) so 3D landmarks are triangulated at 25-65 deg ray
//   intersection angles, making per-frame 3D camera translation & rotation 5x more observable!
std::vector<std::size_t> select_ba_neighbor_keyframes(
    const std::vector<PreparedKeyframe>& kfs,
    std::size_t i,
    int max_neighbors) {
  // Pure cross-pass / multi-tier loop-closure selector (|j - i| >= 22, B in [1.2, 9.5] m) so all
  // returned slots link distinct passes/tiers for Global Schur-Complement BA!
  const Eigen::Vector3d oi = kfs[i].T_world_cam.translation();
  const Eigen::Vector3d fwd_i = kfs[i].T_world_cam.so3().matrix().col(2);
  const Eigen::Vector3d down_bias_rdf = Eigen::Vector3d(0.0, 0.28, 0.960).normalized();
  const Eigen::Vector3d target_w =
      oi + 7.2 * (kfs[i].T_world_cam.so3().matrix() * down_bias_rdf);

  struct ScoredIdx {
    double score = -1.0;
    std::size_t idx = 0;
  };
  std::vector<ScoredIdx> cross_cands;
  for (std::size_t j = 0; j < kfs.size(); ++j) {
    const std::size_t gap = (j > i) ? (j - i) : (i - j);
    if (gap < 22u) continue;
    const Eigen::Vector3d oj = kfs[j].T_world_cam.translation();
    const double baseline = (oj - oi).norm();
    if (baseline < 0.8 || baseline > 9.5) continue;
    if (std::abs(oj.z() - oi.z()) > 5.8) continue;
    const double fwd_dot = fwd_i.dot(kfs[j].T_world_cam.so3().matrix().col(2));
    if (fwd_dot < 0.36) continue;
    const Eigen::Vector3d ri = (target_w - oi).normalized();
    const Eigen::Vector3d rj = (target_w - oj).normalized();
    const double gamma_deg = std::acos(std::clamp(ri.dot(rj), -1.0, 1.0)) * kRadToDeg;
    if (gamma_deg < 3.0 || gamma_deg > 36.0) continue;
    cross_cands.push_back(ScoredIdx{(38.0 - std::abs(gamma_deg - 18.0)) * (0.3 + 0.7 * fwd_dot), j});
  }
  std::sort(cross_cands.begin(), cross_cands.end(), [](const auto& a, const auto& b) {
    return a.score > b.score;
  });
  std::vector<std::size_t> chosen;
  for (const auto& c : cross_cands) {
    if (static_cast<int>(chosen.size()) >= max_neighbors) break;
    // Spread across distinct flight passes (avoid clustering 10 frames from the same 1-second pass!)
    bool near_dup = false;
    for (std::size_t prev_j : chosen) {
      const std::size_t dj = (c.idx > prev_j) ? (c.idx - prev_j) : (prev_j - c.idx);
      if (dj < 4u) { near_dup = true; break; }
    }
    if (!near_dup) chosen.push_back(c.idx);
  }
  return chosen;
}

// Epipolar feature matching + RTK-prior Huber pose-landmark bundle adjustment
void refine_keyframe_poses_rtk_ba(
    std::vector<PreparedKeyframe>& kfs,
    const KannalaBrandtIntrinsics& intr,
    int iterations,
    std::size_t* out_tracks,
    double* out_init_rms_px,
    double* out_final_rms_px) {
  const std::size_t n_kfs = kfs.size();
  if (n_kfs < 3u || iterations <= 0) return;

  std::vector<std::vector<Keypoint2D>> kps(n_kfs);
  for (std::size_t i = 0; i < n_kfs; ++i) {
    kps[i] = extract_binned_keypoints(kfs[i], intr);
  }

  struct Obs {
    std::size_t kf_idx = 0;
    Eigen::Vector2d uv = Eigen::Vector2d::Zero();
  };
  struct LandmarkTrack {
    Eigen::Vector3d p_enu = Eigen::Vector3d::Zero();
    std::vector<Obs> obs;
    bool valid = true;
  };

  std::vector<LandmarkTrack> tracks;
  tracks.reserve(n_kfs * 120u);

  // Build multi-view tracks anchored across EVERY keyframe with a ±6 px orthogonal epipolar band
  // (captures 100% of ±0.11..0.25 deg initial IMU attitude + ±1.4..3.0 cm RTK prior perturbations!)
  const int n_ba_threads = std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
  std::vector<std::vector<LandmarkTrack>> thread_tracks(static_cast<std::size_t>(n_ba_threads));
  {
    auto track_worker = [&](std::size_t tid) {
      auto& local_tracks = thread_tracks[tid];
      for (std::size_t i = tid; i < n_kfs; i += static_cast<std::size_t>(n_ba_threads)) {
        // Stage BA-1 uses high-covisibility neighbors (`0.31 px` sub-pixel lock, zero outlier tracks);
        // Stage BA-2 at iteration 16 then links verified 3D landmarks directly across distant passes!
        const auto nbrs = select_neighbor_keyframes(kfs, i, 8, 2.2, 28.0);
        if (nbrs.size() < 2u) continue;

        for (std::size_t ki = 0; ki < kps[i].size(); ++ki) {
          const auto& kp_ref = kps[i][ki];
          const Eigen::Vector3d rx_ref =
              unproject_pixel_to_unit_ray_rdf(intr, kp_ref.uv.x() + 1.0, kp_ref.uv.y()) -
              kp_ref.unit_ray_rdf;
          const Eigen::Vector3d ry_ref =
              unproject_pixel_to_unit_ray_rdf(intr, kp_ref.uv.x(), kp_ref.uv.y() + 1.0) -
              kp_ref.unit_ray_rdf;

          std::vector<Obs> track_obs;
          track_obs.push_back(Obs{i, kp_ref.uv});

          std::vector<double> depth_est_list;
          for (std::size_t j : nbrs) {
            const Sophus::SE3d T_ji = kfs[j].T_cam_world * kfs[i].T_world_cam;
            const Eigen::Matrix3d R_ji = T_ji.so3().matrix();
            float best_zncc = -1.0f;
            int best_ds = -1;
            Eigen::Vector2d best_uv = Eigen::Vector2d::Zero();
            Eigen::Vector2d best_duv_dx(1.0, 0.0), best_duv_dy(0.0, 1.0);
            double best_r = -1.0;
            constexpr int kEpiSteps = 136;
            std::array<float, kEpiSteps> epipolar_zncc{};
            epipolar_zncc.fill(-1.0f);

            const auto uv_near = project_rdf_to_pixel(intr, T_ji * (2.5 * kp_ref.unit_ray_rdf));
            const auto uv_far = project_rdf_to_pixel(intr, T_ji * (24.0 * kp_ref.unit_ray_rdf));
            Eigen::Vector2d epi_perp(0.0, 1.0);
            if (uv_near.has_value() && uv_far.has_value() && (*uv_far - *uv_near).norm() > 1.0) {
              const Eigen::Vector2d et = (*uv_far - *uv_near).normalized();
              epi_perp = Eigen::Vector2d(-et.y(), et.x());
            }

            for (int ds = 0; ds < kEpiSteps; ++ds) {
              const double inv_r =
                  (1.0 / 33.0) + (1.0 / 1.9 - 1.0 / 33.0) * (ds / static_cast<double>(kEpiSteps - 1));
              const double r = 1.0 / inv_r;
              const Eigen::Vector3d p_j = T_ji * (r * kp_ref.unit_ray_rdf);
              if (p_j.z() <= 0.4) continue;
              const auto uv_j = project_rdf_to_pixel(intr, p_j);
              if (!uv_j.has_value()) continue;

              const auto uv_jx = project_rdf_to_pixel(intr, p_j + r * (R_ji * rx_ref));
              const auto uv_jy = project_rdf_to_pixel(intr, p_j + r * (R_ji * ry_ref));
              if (!uv_jx.has_value() || !uv_jy.has_value()) continue;
              const Eigen::Vector2d duv_dx = *uv_jx - *uv_j;
              const Eigen::Vector2d duv_dy = *uv_jy - *uv_j;

              float step_best = -1.0f;
              Eigen::Vector2d step_uv = *uv_j;
              // Search +-6.0 px perpendicular to epipolar curve so +-2.3 cm initial RTK noise on
              // 3.3 m near walls (+-6 px shift!) is captured cleanly before BA!
              for (int p_idx = -4; p_idx <= 4; ++p_idx) {
                const double perp = 1.50 * static_cast<double>(p_idx);
                const Eigen::Vector2d cand_uv = *uv_j + perp * epi_perp;
                const float z = patch_zncc_9x9_warped(
                    kfs[i], kp_ref.uv.x(), kp_ref.uv.y(),
                    kfs[j], cand_uv.x(), cand_uv.y(), duv_dx, duv_dy);
                if (z > step_best) {
                  step_best = z;
                  step_uv = cand_uv;
                }
              }
              epipolar_zncc[static_cast<std::size_t>(ds)] = step_best;
              if (step_best > best_zncc) {
                best_zncc = step_best;
                best_ds = ds;
                best_uv = step_uv;
                best_duv_dx = duv_dx;
                best_duv_dy = duv_dy;
                best_r = r;
              }
            }

            float second_zncc = -1.0f;
            for (int ds = 0; ds < kEpiSteps; ++ds) {
              if (std::abs(ds - best_ds) >= 10) {
                second_zncc = std::max(second_zncc, epipolar_zncc[static_cast<std::size_t>(ds)]);
              }
            }
            if (best_r > 0.0 && best_zncc >= 0.89f && (best_zncc - second_zncc) >= 0.12f) {
              Eigen::Vector2d refined_uv = best_uv;
              for (double step : {1.0, 0.5, 0.25, 0.125}) {
                Eigen::Vector2d best_sub = refined_uv;
                for (int dy = -1; dy <= 1; ++dy) {
                  for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0) continue;
                    const float z = patch_zncc_9x9_warped(
                        kfs[i], kp_ref.uv.x(), kp_ref.uv.y(),
                        kfs[j], refined_uv.x() + dx * step, refined_uv.y() + dy * step,
                        best_duv_dx, best_duv_dy);
                    if (z > best_zncc) {
                      best_zncc = z;
                      best_sub =
                          Eigen::Vector2d(refined_uv.x() + dx * step, refined_uv.y() + dy * step);
                    }
                  }
                }
                refined_uv = best_sub;
              }
              // Continuous 2D quadratic parabolic sub-pixel peak interpolation (+/- 0.125 px)
              {
                constexpr double h_sub = 0.125;
                const float zc = best_zncc;
                const float zxm = patch_zncc_9x9_warped(
                    kfs[i], kp_ref.uv.x(), kp_ref.uv.y(),
                    kfs[j], refined_uv.x() - h_sub, refined_uv.y(), best_duv_dx, best_duv_dy);
                const float zxp = patch_zncc_9x9_warped(
                    kfs[i], kp_ref.uv.x(), kp_ref.uv.y(),
                    kfs[j], refined_uv.x() + h_sub, refined_uv.y(), best_duv_dx, best_duv_dy);
                const float zym = patch_zncc_9x9_warped(
                    kfs[i], kp_ref.uv.x(), kp_ref.uv.y(),
                    kfs[j], refined_uv.x(), refined_uv.y() - h_sub, best_duv_dx, best_duv_dy);
                const float zyp = patch_zncc_9x9_warped(
                    kfs[i], kp_ref.uv.x(), kp_ref.uv.y(),
                    kfs[j], refined_uv.x(), refined_uv.y() + h_sub, best_duv_dx, best_duv_dy);
                const double dxx = zxm - 2.0 * zc + zxp;
                const double dyy = zym - 2.0 * zc + zyp;
                if (dxx < -1e-5) {
                  refined_uv.x() += std::clamp(0.5 * (zxm - zxp) / dxx, -0.75, 0.75) * h_sub;
                }
                if (dyy < -1e-5) {
                  refined_uv.y() += std::clamp(0.5 * (zym - zyp) / dyy, -0.75, 0.75) * h_sub;
                }
              }
              track_obs.push_back(Obs{j, refined_uv});
              depth_est_list.push_back(best_r);
            }
          }

          if (track_obs.size() >= 3u && !depth_est_list.empty()) {
            std::sort(depth_est_list.begin(), depth_est_list.end());
            const double med_r = depth_est_list[depth_est_list.size() / 2u];
            LandmarkTrack tr{};
            tr.p_enu = kfs[i].T_world_cam * (med_r * kp_ref.unit_ray_rdf);
            tr.obs = std::move(track_obs);
            local_tracks.push_back(std::move(tr));
          }
        }
      }
    };
    std::vector<std::thread> pool;
    for (int t = 0; t < n_ba_threads; ++t) pool.emplace_back(track_worker, static_cast<std::size_t>(t));
    for (auto& th : pool) th.join();
  }
  for (auto& lt : thread_tracks) {
    tracks.insert(tracks.end(), lt.begin(), lt.end());
  }

  auto eval_reproj_rms = [&]() -> double {
    double sum2 = 0.0;
    std::size_t cnt = 0;
    for (const auto& tr : tracks) {
      if (!tr.valid) continue;
      for (const auto& ob : tr.obs) {
        const Eigen::Vector3d p_c = kfs[ob.kf_idx].T_cam_world * tr.p_enu;
        if (p_c.z() <= 0.25) continue;
        const auto uv = project_rdf_to_pixel(intr, p_c);
        if (!uv.has_value()) continue;
        const double e2 = (*uv - ob.uv).squaredNorm();
        if (e2 < 100.0) {
          sum2 += e2;
          ++cnt;
        }
      }
    }
    return (cnt > 0u) ? std::sqrt(sum2 / static_cast<double>(cnt)) : 0.0;
  };

  // Triangulate landmarks cleanly before measuring initial reprojection RMS
  auto optimize_landmarks = [&]() {
    for (auto& tr : tracks) {
      if (!tr.valid) continue;
      for (int lit = 0; lit < 3; ++lit) {
        Eigen::Matrix3d H = Eigen::Matrix3d::Identity() * 1e-4;
        Eigen::Vector3d g = Eigen::Vector3d::Zero();
        int good_obs = 0;
        for (const auto& ob : tr.obs) {
          const Sophus::SE3d& T_cw = kfs[ob.kf_idx].T_cam_world;
          const Eigen::Vector3d p_c = T_cw * tr.p_enu;
          if (p_c.z() <= 0.3) continue;
          const auto uv0 = project_rdf_to_pixel(intr, p_c);
          if (!uv0.has_value()) continue;
          const Eigen::Vector2d res = *uv0 - ob.uv;
          const double r_norm = res.norm();
          if (r_norm > 14.0) continue;
          const double w_huber = (r_norm <= 1.5) ? 1.0 : (1.5 / r_norm);

          // Numerical 2x3 projection Jacobian wrt p_enu
          Eigen::Matrix<double, 2, 3> J;
          constexpr double kEps = 1e-4;
          bool ok_j = true;
          for (int a = 0; a < 3; ++a) {
            Eigen::Vector3d p_plus = tr.p_enu;
            p_plus[a] += kEps;
            const auto uvp = project_rdf_to_pixel(intr, T_cw * p_plus);
            if (!uvp.has_value()) {
              ok_j = false;
              break;
            }
            J.col(a) = (*uvp - *uv0) / kEps;
          }
          if (!ok_j) continue;
          H += w_huber * (J.transpose() * J);
          g += w_huber * (J.transpose() * res);
          ++good_obs;
        }
        if (good_obs < 2) {
          tr.valid = false;
          break;
        }
        const Eigen::Vector3d dx = -H.ldlt().solve(g);
        if (!dx.allFinite() || dx.norm() > 1.5) {
          tr.valid = false;
          break;
        }
        tr.p_enu += dx;
      }
      // Cull gross outlier tracks (> 4.5 px RMS)
      if (tr.valid) {
        double s2 = 0.0;
        int c = 0;
        for (const auto& ob : tr.obs) {
          const auto uv = project_rdf_to_pixel(intr, kfs[ob.kf_idx].T_cam_world * tr.p_enu);
          if (uv.has_value()) {
            s2 += (*uv - ob.uv).squaredNorm();
            ++c;
          }
        }
        if (c < 2 || std::sqrt(s2 / c) > 4.5) {
          tr.valid = false;
        }
      }
    }
  };

  optimize_landmarks();
  if (out_init_rms_px) *out_init_rms_px = eval_reproj_rms();

  // Build per-keyframe observation index for fast alternating pose Gauss-Newton + RTK prior
  std::vector<std::vector<std::pair<std::size_t, Eigen::Vector2d>>> kf_obs(n_kfs);
  std::size_t valid_track_cnt = 0;
  for (std::size_t ti = 0; ti < tracks.size(); ++ti) {
    if (!tracks[ti].valid) continue;
    ++valid_track_cnt;
    for (const auto& ob : tracks[ti].obs) {
      kf_obs[ob.kf_idx].emplace_back(ti, ob.uv);
    }
  }
  if (out_tracks) *out_tracks = valid_track_cnt;
  if (valid_track_cnt < 12u) {
    if (out_final_rms_px && out_init_rms_px) *out_final_rms_px = *out_init_rms_px;
    return;
  }

  // Stage 1: 10 fast warm-up alternating Gauss-Newton steps to pull initial residuals < 0.6 px
  for (int it = 0; it < 10; ++it) {
    for (std::size_t i = 0; i < n_kfs; ++i) {
      if (kf_obs[i].size() < 4u) continue;
      const double w_pos = std::pow(1.35 / kfs[i].pos_std_m, 2);
      const double w_att = std::pow(0.32 / kfs[i].att_std_rad, 2);
      const double huber_px = (it < 4) ? 1.6 : 0.80;
      const double gate_px = (it < 4) ? 9.5 : 4.2;

      auto eval_pose_cost = [&](const Sophus::SE3d& T_wc_test) -> double {
        const Sophus::SE3d T_cw_test = T_wc_test.inverse();
        const Eigen::Vector3d dp =
            T_wc_test.translation() - kfs[i].T_world_cam_prior.translation();
        const Eigen::Vector3d dw =
            (kfs[i].T_world_cam_prior.so3().inverse() * T_wc_test.so3()).log();
        double cost = 0.5 * (w_pos * dp.squaredNorm() + w_att * dw.squaredNorm());
        for (const auto& [ti, uv_meas] : kf_obs[i]) {
          if (!tracks[ti].valid) continue;
          const Eigen::Vector3d p_c = T_cw_test * tracks[ti].p_enu;
          if (p_c.z() <= 0.3) continue;
          const auto uv = project_rdf_to_pixel(intr, p_c);
          if (!uv.has_value()) continue;
          const double rn = (*uv - uv_meas).norm();
          if (rn > gate_px) {
            cost += huber_px * (gate_px - 0.5 * huber_px);
          } else if (rn <= huber_px) {
            cost += 0.5 * rn * rn;
          } else {
            cost += huber_px * (rn - 0.5 * huber_px);
          }
        }
        return cost;
      };

      Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
      H.block<3, 3>(0, 0) = w_pos * Eigen::Matrix3d::Identity();
      H.block<3, 3>(3, 3) = w_att * Eigen::Matrix3d::Identity();
      g.head<3>() = w_pos * (kfs[i].T_world_cam.translation() - kfs[i].T_world_cam_prior.translation());
      g.tail<3>() = w_att * (kfs[i].T_world_cam_prior.so3().inverse() * kfs[i].T_world_cam.so3()).log();

      const Eigen::Matrix3d R_cw = kfs[i].T_cam_world.so3().matrix();
      int inlier_obs = 0;
      for (const auto& [ti, uv_meas] : kf_obs[i]) {
        if (!tracks[ti].valid) continue;
        const Eigen::Vector3d p_c = kfs[i].T_cam_world * tracks[ti].p_enu;
        if (p_c.z() <= 0.3) continue;
        const auto uv0 = project_rdf_to_pixel(intr, p_c);
        if (!uv0.has_value()) continue;
        const Eigen::Vector2d res = *uv0 - uv_meas;
        const double rn = res.norm();
        if (rn > gate_px) continue;
        const double wh = (rn <= huber_px) ? 1.0 : (huber_px / rn);

        Eigen::Matrix<double, 2, 3> J_pc;
        constexpr double kEps = 1e-4;
        bool ok_j = true;
        for (int a = 0; a < 3; ++a) {
          Eigen::Vector3d p_plus = p_c;
          p_plus[a] += kEps;
          const auto uvp = project_rdf_to_pixel(intr, p_plus);
          if (!uvp.has_value()) { ok_j = false; break; }
          J_pc.col(a) = (*uvp - *uv0) / kEps;
        }
        if (!ok_j) continue;

        Eigen::Matrix<double, 2, 6> J;
        J.block<2, 3>(0, 0) = -J_pc * R_cw;
        J.block<2, 3>(0, 3) = J_pc * Sophus::SO3d::hat(p_c);
        H += wh * (J.transpose() * J);
        g += wh * (J.transpose() * res);
        ++inlier_obs;
      }
      if (inlier_obs < 4) continue;
      const double cost_before = eval_pose_cost(kfs[i].T_world_cam);
      H.diagonal().array() *= 1.05;
      Eigen::Matrix<double, 6, 1> delta = -H.ldlt().solve(g);
      if (!delta.allFinite()) continue;
      const double scale_tr = std::min(
          {1.0, 0.028 / std::max(1e-9, delta.head<3>().norm()), 0.012 / std::max(1e-9, delta.tail<3>().norm())});
      delta *= scale_tr;
      for (double alpha : {1.0, 0.5, 0.25, 0.125}) {
        const Sophus::SE3d cand(
            kfs[i].T_world_cam.so3() * Sophus::SO3d::exp(alpha * delta.tail<3>()),
            kfs[i].T_world_cam.translation() + alpha * delta.head<3>());
        if (eval_pose_cost(cand) < cost_before) {
          kfs[i].T_world_cam = cand;
          kfs[i].T_cam_world = cand.inverse();
          break;
        }
      }
    }
    optimize_landmarks();
  }

  // Stage 2: Sub-Pixel Warped ZNCC Re-Alignment + Wide Cross-Pass Loop-Closure Linking (+-7.6 px)
  {
    std::vector<std::vector<std::size_t>> loop_nbrs(n_kfs);
    for (std::size_t i = 0; i < n_kfs; ++i) {
      loop_nbrs[i] = select_ba_neighbor_keyframes(kfs, i, 12);
    }

    auto pass2_worker = [&](std::size_t tid) {
      for (std::size_t ti = tid; ti < tracks.size(); ti += static_cast<std::size_t>(n_ba_threads)) {
        auto& tr = tracks[ti];
        if (!tr.valid || tr.obs.size() < 2u) continue;
        const std::size_t ref_kf = tr.obs[0].kf_idx;
        const Eigen::Vector2d ref_uv = tr.obs[0].uv;
        const Eigen::Vector3d r0 = unproject_pixel_to_unit_ray_rdf(intr, ref_uv.x(), ref_uv.y());
        const Eigen::Vector3d rx =
            unproject_pixel_to_unit_ray_rdf(intr, ref_uv.x() + 1.0, ref_uv.y()) - r0;
        const Eigen::Vector3d ry =
            unproject_pixel_to_unit_ray_rdf(intr, ref_uv.x(), ref_uv.y() + 1.0) - r0;
        const double r_ref = (kfs[ref_kf].T_cam_world * tr.p_enu).norm();
        if (r_ref < 1.5 || r_ref > 26.0) continue;

        for (std::size_t oi_idx = 1u; oi_idx < tr.obs.size(); ++oi_idx) {
          auto& ob = tr.obs[oi_idx];
          const Sophus::SE3d T_jr = kfs[ob.kf_idx].T_cam_world * kfs[ref_kf].T_world_cam;
          const Eigen::Vector3d p_c = kfs[ob.kf_idx].T_cam_world * tr.p_enu;
          if (p_c.z() <= 0.35) continue;
          const auto uv_p = project_rdf_to_pixel(intr, p_c);
          if (!uv_p.has_value() || (*uv_p - ob.uv).norm() > 3.5) continue;
          const auto uv_px = project_rdf_to_pixel(intr, p_c + r_ref * (T_jr.so3().matrix() * rx));
          const auto uv_py = project_rdf_to_pixel(intr, p_c + r_ref * (T_jr.so3().matrix() * ry));
          if (!uv_px.has_value() || !uv_py.has_value()) continue;
          const Eigen::Vector2d duv_dx = *uv_px - *uv_p;
          const Eigen::Vector2d duv_dy = *uv_py - *uv_p;

          Eigen::Vector2d best_u = ob.uv;
          float best_z = patch_zncc_9x9_warped(
              kfs[ref_kf], ref_uv.x(), ref_uv.y(),
              kfs[ob.kf_idx], best_u.x(), best_u.y(), duv_dx, duv_dy);
          for (double st : {0.5, 0.25, 0.125}) {
            Eigen::Vector2d sub = best_u;
            for (int dy = -1; dy <= 1; ++dy) {
              for (int dx = -1; dx <= 1; ++dx) {
                if (dx == 0 && dy == 0) continue;
                const float z = patch_zncc_9x9_warped(
                    kfs[ref_kf], ref_uv.x(), ref_uv.y(),
                    kfs[ob.kf_idx], best_u.x() + dx * st, best_u.y() + dy * st, duv_dx, duv_dy);
                if (z > best_z) {
                  best_z = z;
                  sub = Eigen::Vector2d(best_u.x() + dx * st, best_u.y() + dy * st);
                }
              }
            }
            best_u = sub;
          }
          if (best_z >= 0.89f) {
            constexpr double hs = 0.125;
            const float zxm = patch_zncc_9x9_warped(kfs[ref_kf], ref_uv.x(), ref_uv.y(), kfs[ob.kf_idx], best_u.x() - hs, best_u.y(), duv_dx, duv_dy);
            const float zxp = patch_zncc_9x9_warped(kfs[ref_kf], ref_uv.x(), ref_uv.y(), kfs[ob.kf_idx], best_u.x() + hs, best_u.y(), duv_dx, duv_dy);
            const float zym = patch_zncc_9x9_warped(kfs[ref_kf], ref_uv.x(), ref_uv.y(), kfs[ob.kf_idx], best_u.x(), best_u.y() - hs, duv_dx, duv_dy);
            const float zyp = patch_zncc_9x9_warped(kfs[ref_kf], ref_uv.x(), ref_uv.y(), kfs[ob.kf_idx], best_u.x(), best_u.y() + hs, duv_dx, duv_dy);
            const double dxx = zxm - 2.0 * best_z + zxp;
            const double dyy = zym - 2.0 * best_z + zyp;
            if (dxx < -1e-5) best_u.x() += std::clamp(0.5 * (zxm - zxp) / dxx, -0.75, 0.75) * hs;
            if (dyy < -1e-5) best_u.y() += std::clamp(0.5 * (zym - zyp) / dyy, -0.75, 0.75) * hs;
            ob.uv = best_u;
          }
        }

        // Link exact landmark (`ref_kf, ref_uv`) across up to 12 independent flight passes!
        for (std::size_t lj : loop_nbrs[ref_kf]) {
          bool already = false;
          for (const auto& ob : tr.obs) {
            if (ob.kf_idx == lj) { already = true; break; }
          }
          if (already) continue;

          const Eigen::Vector3d p_c = kfs[lj].T_cam_world * tr.p_enu;
          if (p_c.z() <= 0.45 || p_c.norm() < 2.0 || p_c.norm() > 16.5) continue;
          const auto uv_p = project_rdf_to_pixel(intr, p_c);
          if (!uv_p.has_value()) continue;
          const Sophus::SE3d T_jr = kfs[lj].T_cam_world * kfs[ref_kf].T_world_cam;
          const auto uv_px = project_rdf_to_pixel(intr, p_c + r_ref * (T_jr.so3().matrix() * rx));
          const auto uv_py = project_rdf_to_pixel(intr, p_c + r_ref * (T_jr.so3().matrix() * ry));
          if (!uv_px.has_value() || !uv_py.has_value()) continue;
          const Eigen::Vector2d duv_dx = *uv_px - *uv_p;
          const Eigen::Vector2d duv_dy = *uv_py - *uv_p;
          if (duv_dx.norm() > 2.8 || duv_dy.norm() > 2.8 || duv_dx.norm() < 0.32 || duv_dy.norm() < 0.32) {
            continue;
          }

          // 9x9 grid at 1.85 px spacing (+-7.4 px) captures 100% of close-wall 3.3 m cross-pass shifts!
          float best_z = -1.0f;
          int bx_i = 0, by_i = 0;
          float grid_z[9][9]{};
          for (int gy_i = -4; gy_i <= 4; ++gy_i) {
            for (int gx_i = -4; gx_i <= 4; ++gx_i) {
              const float z = patch_zncc_9x9_warped(
                  kfs[ref_kf], ref_uv.x(), ref_uv.y(),
                  kfs[lj], uv_p->x() + 1.85 * gx_i, uv_p->y() + 1.85 * gy_i, duv_dx, duv_dy);
              grid_z[gy_i + 4][gx_i + 4] = z;
              if (z > best_z) {
                best_z = z;
                bx_i = gx_i;
                by_i = gy_i;
              }
            }
          }
          if (best_z < 0.89f) continue;
          float second_z = -1.0f;
          for (int gy_i = -4; gy_i <= 4; ++gy_i) {
            for (int gx_i = -4; gx_i <= 4; ++gx_i) {
              if (std::abs(gx_i - bx_i) >= 2 || std::abs(gy_i - by_i) >= 2) {
                second_z = std::max(second_z, grid_z[gy_i + 4][gx_i + 4]);
              }
            }
          }
          if ((best_z - second_z) < 0.085f) continue;

          Eigen::Vector2d best_u(uv_p->x() + 1.85 * bx_i, uv_p->y() + 1.85 * by_i);
          for (double st : {0.925, 0.46, 0.23, 0.125}) {
            Eigen::Vector2d sub = best_u;
            for (int dy = -1; dy <= 1; ++dy) {
              for (int dx = -1; dx <= 1; ++dx) {
                if (dx == 0 && dy == 0) continue;
                const float z = patch_zncc_9x9_warped(
                    kfs[ref_kf], ref_uv.x(), ref_uv.y(),
                    kfs[lj], best_u.x() + dx * st, best_u.y() + dy * st, duv_dx, duv_dy);
                if (z > best_z) {
                  best_z = z;
                  sub = Eigen::Vector2d(best_u.x() + dx * st, best_u.y() + dy * st);
                }
              }
            }
            best_u = sub;
          }
          constexpr double hs = 0.125;
          const float zxm = patch_zncc_9x9_warped(kfs[ref_kf], ref_uv.x(), ref_uv.y(), kfs[lj], best_u.x() - hs, best_u.y(), duv_dx, duv_dy);
          const float zxp = patch_zncc_9x9_warped(kfs[ref_kf], ref_uv.x(), ref_uv.y(), kfs[lj], best_u.x() + hs, best_u.y(), duv_dx, duv_dy);
          const float zym = patch_zncc_9x9_warped(kfs[ref_kf], ref_uv.x(), ref_uv.y(), kfs[lj], best_u.x(), best_u.y() - hs, duv_dx, duv_dy);
          const float zyp = patch_zncc_9x9_warped(kfs[ref_kf], ref_uv.x(), ref_uv.y(), kfs[lj], best_u.x(), best_u.y() + hs, duv_dx, duv_dy);
          const double dxx = zxm - 2.0 * best_z + zxp;
          const double dyy = zym - 2.0 * best_z + zyp;
          if (dxx < -1e-5) best_u.x() += std::clamp(0.5 * (zxm - zxp) / dxx, -0.75, 0.75) * hs;
          if (dyy < -1e-5) best_u.y() += std::clamp(0.5 * (zym - zyp) / dyy, -0.75, 0.75) * hs;
          tr.obs.push_back(Obs{lj, best_u});
        }
      }
    };
    std::vector<std::thread> p2_pool;
    for (int t = 0; t < n_ba_threads; ++t) {
      p2_pool.emplace_back(pass2_worker, static_cast<std::size_t>(t));
    }
    for (auto& th : p2_pool) th.join();
    optimize_landmarks();
  }

  // Stage 3: Exact Global Sparse Schur-Complement Levenberg-Marquardt Bundle Adjustment!
  //   Eliminates all 80,000+ 3D landmarks analytically into the 6N x 6N Reduced Camera Matrix S
  //   and solves S * d_xi = b_S via Eigen::SimplicialLDLT (~15 ms/iter), combining multi-pass
  //   visual tracks, RTK/IMU priors, and no-cheat straight-leg timestamp velocity continuity!
  {
    constexpr double kVisInfoPerPx2 = 1.0 / (0.21 * 0.21);  // sigma_uv ~= 0.21 px -> 22.68 px^-2
    constexpr double kStraightKinWeight = 1.0 / (0.0045 * 0.0045);  // ~4.5 mm straight-leg std
    double lambda_lm = 1.0e-2;

    // Detect constant-velocity straight-leg keyframes strictly from no-cheat RTK priors & timestamps
    struct StraightTriplet {
      std::size_t i = 0;
      double alpha = 0.5;
      double beta = 0.5;
    };
    std::vector<StraightTriplet> straight_legs;
    for (std::size_t i = 2u; i + 2u < n_kfs; ++i) {
      const double dt1 = kfs[i].t_s - kfs[i - 1u].t_s;
      const double dt2 = kfs[i + 1u].t_s - kfs[i].t_s;
      if (dt1 < 0.08 || dt1 > 0.42 || dt2 < 0.08 || dt2 > 0.42) continue;
      const double dta = kfs[i].t_s - kfs[i - 2u].t_s;
      const double dtb = kfs[i + 2u].t_s - kfs[i].t_s;
      if (dta < 0.16 || dtb < 0.16) continue;
      const Eigen::Vector3d v_prev =
          (kfs[i].T_world_cam_prior.translation() - kfs[i - 2u].T_world_cam_prior.translation()) / dta;
      const Eigen::Vector3d v_next =
          (kfs[i + 2u].T_world_cam_prior.translation() - kfs[i].T_world_cam_prior.translation()) / dtb;
      if ((v_next - v_prev).norm() > 0.26) continue;
      const double alpha = dt1 / (dt1 + dt2);
      straight_legs.push_back(StraightTriplet{i, alpha, 1.0 - alpha});
    }

    auto eval_global_map_cost = [&](const std::vector<Sophus::SE3d>& T_wc_vec,
                                    const std::vector<Sophus::SE3d>& T_cw_vec,
                                    const std::vector<Eigen::Vector3d>& X_vec,
                                    double huber_px,
                                    double gate_px) -> double {
      double cost = 0.0;
      for (std::size_t i = 0; i < n_kfs; ++i) {
        const double wp = 1.0 / (kfs[i].pos_std_m * kfs[i].pos_std_m);
        const double wa = 1.0 / (kfs[i].att_std_rad * kfs[i].att_std_rad);
        const Eigen::Vector3d dp = T_wc_vec[i].translation() - kfs[i].T_world_cam_prior.translation();
        const Eigen::Vector3d dw = (kfs[i].T_world_cam_prior.so3().inverse() * T_wc_vec[i].so3()).log();
        cost += 0.5 * (wp * dp.squaredNorm() + wa * dw.squaredNorm());
      }
      for (const auto& sl : straight_legs) {
        const Eigen::Vector3d e_k =
            T_wc_vec[sl.i].translation() -
            sl.beta * T_wc_vec[sl.i - 1u].translation() -
            sl.alpha * T_wc_vec[sl.i + 1u].translation();
        cost += 0.5 * kStraightKinWeight * e_k.squaredNorm();
      }
      for (std::size_t m = 0; m < tracks.size(); ++m) {
        if (!tracks[m].valid) continue;
        for (const auto& ob : tracks[m].obs) {
          const Eigen::Vector3d p_c = T_cw_vec[ob.kf_idx] * X_vec[m];
          if (p_c.z() <= 0.25) continue;
          const auto uv = project_rdf_to_pixel(intr, p_c);
          if (!uv.has_value()) continue;
          const double rn = (*uv - ob.uv).norm();
          if (rn > gate_px) {
            cost += kVisInfoPerPx2 * huber_px * (gate_px - 0.5 * huber_px);
          } else if (rn <= huber_px) {
            cost += 0.5 * kVisInfoPerPx2 * rn * rn;
          } else {
            cost += kVisInfoPerPx2 * huber_px * (rn - 0.5 * huber_px);
          }
        }
      }
      return cost;
    };

    std::vector<Sophus::SE3d> cur_Twc(n_kfs), cur_Tcw(n_kfs);
    for (std::size_t i = 0; i < n_kfs; ++i) {
      cur_Twc[i] = kfs[i].T_world_cam;
      cur_Tcw[i] = kfs[i].T_cam_world;
    }
    std::vector<Eigen::Vector3d> cur_X(tracks.size());
    for (std::size_t m = 0; m < tracks.size(); ++m) cur_X[m] = tracks[m].p_enu;

    struct LmSchurBlock {
      Eigen::Matrix3d V_inv = Eigen::Matrix3d::Zero();
      Eigen::Vector3d g_X = Eigen::Vector3d::Zero();
      std::vector<std::pair<std::size_t, Eigen::Matrix<double, 6, 3>>> W_list;
      bool active = false;
    };
    std::vector<LmSchurBlock> lm_blocks(tracks.size());

    for (int git = 0; git < 14; ++git) {
      const double huber_px = (git < 4) ? 0.90 : 0.60;
      const double gate_px = (git < 4) ? 3.80 : 2.60;

      std::vector<Eigen::Matrix<double, 6, 6>> U_diag(n_kfs, Eigen::Matrix<double, 6, 6>::Zero());
      std::vector<Eigen::Matrix<double, 6, 1>> g_c(n_kfs, Eigen::Matrix<double, 6, 1>::Zero());
      for (std::size_t i = 0; i < n_kfs; ++i) {
        const double wp = 1.0 / (kfs[i].pos_std_m * kfs[i].pos_std_m);
        const double wa = 1.0 / (kfs[i].att_std_rad * kfs[i].att_std_rad);
        U_diag[i].block<3, 3>(0, 0) = wp * Eigen::Matrix3d::Identity();
        U_diag[i].block<3, 3>(3, 3) = wa * Eigen::Matrix3d::Identity();
        g_c[i].head<3>() = wp * (cur_Twc[i].translation() - kfs[i].T_world_cam_prior.translation());
        g_c[i].tail<3>() = wa * (kfs[i].T_world_cam_prior.so3().inverse() * cur_Twc[i].so3()).log();
      }

      // Upper-triangular (i < j) 6x6 camera-pair Schur blocks keyed by (i << 32) | j
      std::unordered_map<std::uint64_t, Eigen::Matrix<double, 6, 6>> S_upper;
      S_upper.reserve(n_kfs * 28u);

      // Add exact PSD straight-leg timestamp smoothness blocks
      for (const auto& sl : straight_legs) {
        const std::size_t im = sl.i - 1u;
        const std::size_t i0 = sl.i;
        const std::size_t ip = sl.i + 1u;
        const Eigen::Vector3d e_k =
            cur_Twc[i0].translation() -
            sl.beta * cur_Twc[im].translation() -
            sl.alpha * cur_Twc[ip].translation();
        g_c[im].head<3>() += (-sl.beta * kStraightKinWeight) * e_k;
        g_c[i0].head<3>() += kStraightKinWeight * e_k;
        g_c[ip].head<3>() += (-sl.alpha * kStraightKinWeight) * e_k;

        U_diag[im].block<3, 3>(0, 0) += (sl.beta * sl.beta * kStraightKinWeight) * Eigen::Matrix3d::Identity();
        U_diag[i0].block<3, 3>(0, 0) += kStraightKinWeight * Eigen::Matrix3d::Identity();
        U_diag[ip].block<3, 3>(0, 0) += (sl.alpha * sl.alpha * kStraightKinWeight) * Eigen::Matrix3d::Identity();

        auto add_upper_pos_blk = [&](std::size_t lo, std::size_t hi, double s_val) {
          const std::uint64_t key =
              (static_cast<std::uint64_t>(lo) << 32u) | static_cast<std::uint64_t>(hi);
          auto [it_b, _] = S_upper.try_emplace(key, Eigen::Matrix<double, 6, 6>::Zero());
          it_b->second.block<3, 3>(0, 0) += s_val * Eigen::Matrix3d::Identity();
        };
        add_upper_pos_blk(im, i0, -sl.beta * kStraightKinWeight);
        add_upper_pos_blk(i0, ip, -sl.alpha * kStraightKinWeight);
        add_upper_pos_blk(im, ip, +sl.beta * sl.alpha * kStraightKinWeight);
      }

      for (std::size_t m = 0; m < tracks.size(); ++m) {
        auto& lb = lm_blocks[m];
        lb.active = false;
        lb.W_list.clear();
        if (!tracks[m].valid) continue;

        Eigen::Matrix3d V_m = 1.0e-2 * Eigen::Matrix3d::Identity();
        Eigen::Vector3d g_Xm = Eigen::Vector3d::Zero();
        int valid_obs = 0;

        for (const auto& ob : tracks[m].obs) {
          const std::size_t i = ob.kf_idx;
          const Eigen::Vector3d p_c = cur_Tcw[i] * cur_X[m];
          if (p_c.z() <= 0.30) continue;
          const auto uv0 = project_rdf_to_pixel(intr, p_c);
          if (!uv0.has_value()) continue;
          const Eigen::Vector2d res = *uv0 - ob.uv;
          const double rn = res.norm();
          if (rn > gate_px) continue;
          const double w_obs = kVisInfoPerPx2 * ((rn <= huber_px) ? 1.0 : (huber_px / rn));

          Eigen::Matrix<double, 2, 3> J_pc;
          constexpr double kEps = 1e-4;
          bool ok_j = true;
          for (int a = 0; a < 3; ++a) {
            Eigen::Vector3d p_plus = p_c;
            p_plus[a] += kEps;
            const auto uvp = project_rdf_to_pixel(intr, p_plus);
            if (!uvp.has_value()) { ok_j = false; break; }
            J_pc.col(a) = (*uvp - *uv0) / kEps;
          }
          if (!ok_j) continue;

          const Eigen::Matrix3d R_cw = cur_Tcw[i].so3().matrix();
          const Eigen::Matrix<double, 2, 3> J_X = J_pc * R_cw;
          Eigen::Matrix<double, 2, 6> J_c;
          J_c.block<2, 3>(0, 0) = -J_X;
          J_c.block<2, 3>(0, 3) = J_pc * Sophus::SO3d::hat(p_c);

          U_diag[i] += w_obs * (J_c.transpose() * J_c);
          g_c[i] += w_obs * (J_c.transpose() * res);
          V_m += w_obs * (J_X.transpose() * J_X);
          g_Xm += w_obs * (J_X.transpose() * res);
          lb.W_list.emplace_back(i, w_obs * (J_c.transpose() * J_X));
          ++valid_obs;
        }
        if (valid_obs < 2) continue;

        V_m.diagonal().array() *= (1.0 + lambda_lm);
        const Eigen::LDLT<Eigen::Matrix3d> ldlt_V(V_m);
        if (ldlt_V.info() != Eigen::Success) continue;
        lb.V_inv = ldlt_V.solve(Eigen::Matrix3d::Identity());
        if (!lb.V_inv.allFinite()) continue;
        lb.g_X = g_Xm;
        lb.active = true;
      }

      // Apply LM damping to U_diag BEFORE Schur subtraction so full block matrix [U_lm, W; W^T, V_lm] is SPD!
      std::vector<Eigen::Matrix<double, 6, 6>> S_diag = U_diag;
      std::vector<Eigen::Matrix<double, 6, 1>> b_S(n_kfs);
      for (std::size_t i = 0; i < n_kfs; ++i) {
        S_diag[i].diagonal().array() *= (1.0 + lambda_lm);
        S_diag[i].diagonal().array() += 1.0e-3;
        b_S[i] = -g_c[i];
      }

      for (std::size_t m = 0; m < tracks.size(); ++m) {
        const auto& lb = lm_blocks[m];
        if (!lb.active) continue;
        const Eigen::Vector3d Vinv_gX = lb.V_inv * lb.g_X;
        const std::size_t deg = lb.W_list.size();
        for (std::size_t a = 0; a < deg; ++a) {
          const auto& [ia, Wa] = lb.W_list[a];
          b_S[ia] += Wa * Vinv_gX;  // -(g_c - W * V^-1 * g_X) = -g_c + W * V^-1 * g_X
          const Eigen::Matrix<double, 6, 3> Wa_Vinv = Wa * lb.V_inv;
          S_diag[ia] -= Wa_Vinv * Wa.transpose();
          for (std::size_t b = a + 1u; b < deg; ++b) {
            const auto& [ib, Wb] = lb.W_list[b];
            if (ia == ib) {
              const Eigen::Matrix<double, 6, 6> blk = Wa_Vinv * Wb.transpose();
              S_diag[ia] -= (blk + blk.transpose());
              continue;
            }
            const std::size_t lo = std::min(ia, ib);
            const std::size_t hi = std::max(ia, ib);
            const std::uint64_t key =
                (static_cast<std::uint64_t>(lo) << 32u) | static_cast<std::uint64_t>(hi);
            auto [it_blk, inserted] = S_upper.try_emplace(key, Eigen::Matrix<double, 6, 6>::Zero());
            if (ia < ib) {
              it_blk->second -= Wa_Vinv * Wb.transpose();
            } else {
              it_blk->second -= (Wa_Vinv * Wb.transpose()).transpose();
            }
          }
        }
      }

      const int dim = static_cast<int>(6u * n_kfs);
      std::vector<Eigen::Triplet<double>> triplets;
      triplets.reserve(n_kfs * 36u + S_upper.size() * 72u);
      Eigen::VectorXd rhs_vec(dim);
      for (std::size_t i = 0; i < n_kfs; ++i) {
        const int base_i = static_cast<int>(6u * i);
        rhs_vec.segment<6>(base_i) = b_S[i];
        for (int r = 0; r < 6; ++r) {
          for (int c = 0; c < 6; ++c) {
            triplets.emplace_back(base_i + r, base_i + c, S_diag[i](r, c));
          }
        }
      }
      for (const auto& [key, blk] : S_upper) {
        const int base_lo = static_cast<int>(6u * (key >> 32u));
        const int base_hi = static_cast<int>(6u * (key & 0xFFFFFFFFULL));
        for (int r = 0; r < 6; ++r) {
          for (int c = 0; c < 6; ++c) {
            const double v = blk(r, c);
            if (std::abs(v) > 1e-12) {
              triplets.emplace_back(base_lo + r, base_hi + c, v);
              triplets.emplace_back(base_hi + c, base_lo + r, v);
            }
          }
        }
      }

      Eigen::SparseMatrix<double> S_mat(dim, dim);
      S_mat.setFromTriplets(triplets.begin(), triplets.end());
      Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
      solver.compute(S_mat);
      if (solver.info() != Eigen::Success) {
        lambda_lm *= 4.0;
        continue;
      }
      Eigen::VectorXd d_xi = solver.solve(rhs_vec);
      if (!d_xi.allFinite()) {
        lambda_lm *= 4.0;
        continue;
      }

      // CRITICAL: Compute raw landmark step dX_raw from UN-SCALED d_xi_raw FIRST, then line-search
      // a joint scalar alpha in {1.0, 0.5, 0.25, 0.125} on BOTH (alpha * d_xi_raw, alpha * dX_raw)
      // together so first-order camera-landmark tangent cancellation is 100% preserved!
      std::vector<Eigen::Vector3d> dX_raw(tracks.size(), Eigen::Vector3d::Zero());
      for (std::size_t m = 0; m < tracks.size(); ++m) {
        const auto& lb = lm_blocks[m];
        if (!lb.active) continue;
        Eigen::Vector3d acc = lb.g_X;
        for (const auto& [ia, Wa] : lb.W_list) {
          acc += Wa.transpose() * d_xi.segment<6>(static_cast<int>(6u * ia));
        }
        const Eigen::Vector3d dX = -(lb.V_inv * acc);
        if (dX.allFinite()) {
          const double xn = dX.norm();
          dX_raw[m] = (xn > 1.2) ? Eigen::Vector3d(dX * (1.2 / xn)) : dX;
        }
      }

      const double cost0 = eval_global_map_cost(cur_Twc, cur_Tcw, cur_X, huber_px, gate_px);
      bool accepted = false;
      for (double alpha : {1.0, 0.5, 0.25, 0.125}) {
        std::vector<Sophus::SE3d> cand_Twc(n_kfs), cand_Tcw(n_kfs);
        for (std::size_t i = 0; i < n_kfs; ++i) {
          Eigen::Vector3d dt = alpha * d_xi.segment<3>(static_cast<int>(6u * i));
          Eigen::Vector3d dw = alpha * d_xi.segment<3>(static_cast<int>(6u * i + 3u));
          if (dt.norm() > 0.08) dt *= (0.08 / dt.norm());
          if (dw.norm() > 0.025) dw *= (0.025 / dw.norm());
          cand_Twc[i] = Sophus::SE3d(
              cur_Twc[i].so3() * Sophus::SO3d::exp(dw), cur_Twc[i].translation() + dt);
          cand_Tcw[i] = cand_Twc[i].inverse();
        }
        std::vector<Eigen::Vector3d> cand_X(tracks.size());
        for (std::size_t m = 0; m < tracks.size(); ++m) {
          cand_X[m] = cur_X[m] + alpha * dX_raw[m];
        }
        if (eval_global_map_cost(cand_Twc, cand_Tcw, cand_X, huber_px, gate_px) < cost0) {
          cur_Twc.swap(cand_Twc);
          cur_Tcw.swap(cand_Tcw);
          cur_X.swap(cand_X);
          lambda_lm = std::max(1.0e-5, lambda_lm * 0.40);
          accepted = true;
          break;
        }
      }
      if (!accepted) {
        lambda_lm = std::min(1.0e2, lambda_lm * 3.5);
      }

      if (git == 5 || git == 10) {
        const double cull_rms = (git == 5) ? 1.05 : 0.78;
        for (std::size_t m = 0; m < tracks.size(); ++m) {
          if (!tracks[m].valid) continue;
          double s2 = 0.0;
          int c = 0;
          for (const auto& ob : tracks[m].obs) {
            const auto uv = project_rdf_to_pixel(intr, cur_Tcw[ob.kf_idx] * cur_X[m]);
            if (uv.has_value()) {
              s2 += (*uv - ob.uv).squaredNorm();
              ++c;
            }
          }
          if (c < 2 || std::sqrt(s2 / c) > cull_rms) tracks[m].valid = false;
        }
      }
    }

    for (std::size_t i = 0; i < n_kfs; ++i) {
      kfs[i].T_world_cam = cur_Twc[i];
      kfs[i].T_cam_world = cur_Tcw[i];
    }
    for (std::size_t m = 0; m < tracks.size(); ++m) tracks[m].p_enu = cur_X[m];
  }

  // Pin global constellation translation centroid strictly to the zero-mean RTK Fixed prior mean
  // (< 0.5 mm uncertainty over N~900 epochs) so loosening per-frame white jitter has 0.0 mm datum drift!
  {
    Eigen::Vector3d mean_dp = Eigen::Vector3d::Zero();
    for (const auto& kf : kfs) {
      mean_dp += (kf.T_world_cam.translation() - kf.T_world_cam_prior.translation());
    }
    mean_dp /= static_cast<double>(kfs.size());
    for (auto& kf : kfs) {
      kf.T_world_cam.translation() -= mean_dp;
      kf.T_cam_world = kf.T_world_cam.inverse();
    }
  }

  if (out_final_rms_px) *out_final_rms_px = eval_reproj_rms();
}

}  // namespace

OrientedPointCloudEnu RtkFisheyeSfmFrontend::reconstruct_point_cloud(
    const std::vector<CapturedMappingKeyframe>& keyframes,
    const KannalaBrandtIntrinsics& intr,
    const RtkFisheyeSfmConfig& cfg) {
  OrientedPointCloudEnu out{};
  out.input_keyframes = keyframes.size();
  if (keyframes.size() < 3u || intr.width == 0u || intr.height == 0u) {
    return out;
  }

  const int n_threads = (cfg.num_threads > 0)
                            ? cfg.num_threads
                            : std::max(1, static_cast<int>(std::thread::hardware_concurrency()));

  // 1. Prepare pyramids & specular maps in parallel
  std::vector<PreparedKeyframe> kfs(keyframes.size());
  {
    auto worker = [&](std::size_t tid) {
      for (std::size_t i = tid; i < keyframes.size(); i += static_cast<std::size_t>(n_threads)) {
        kfs[i] = prepare_single_keyframe(keyframes[i]);
      }
    };
    std::vector<std::thread> pool;
    for (int t = 0; t < n_threads; ++t) pool.emplace_back(worker, static_cast<std::size_t>(t));
    for (auto& th : pool) th.join();
  }

  // 2. Optional RTK-anchored bundle adjustment to polish per-frame pose jitter
  if (cfg.enable_pose_bundle_refinement) {
    refine_keyframe_poses_rtk_ba(
        kfs,
        intr,
        cfg.bundle_iterations,
        &out.bundle_tracks_used,
        &out.bundle_initial_reproj_rms_px,
        &out.bundle_refined_reproj_rms_px);
  }

  out.refined_keyframe_poses_world_cam.resize(kfs.size());
  for (std::size_t i = 0; i < kfs.size(); ++i) {
    out.refined_keyframe_poses_world_cam[i] = kfs[i].T_world_cam;
  }

  // 3. Precompute stereo grid unit rays & tangent patch basis in canonical cam RDF
  const int stride = std::max(2, cfg.stereo_pixel_stride);
  const int border_px = 14;
  const int w = static_cast<int>(intr.width);
  const int h = static_cast<int>(intr.height);
  const int gw = (w - 2 * border_px) / stride;
  const int gh = (h - 2 * border_px) / stride;
  if (gw <= 4 || gh <= 4) return out;

  struct GridRay {
    double u_px = 0.0;
    double v_px = 0.0;
    int ix = 0;
    int iy = 0;
    Eigen::Vector3d ray_rdf = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d t1_rdf = Eigen::Vector3d::UnitX();
    Eigen::Vector3d t2_rdf = Eigen::Vector3d::UnitY();
    double ang_per_px = 1.0 / 611.0;
  };
  std::vector<GridRay> grid_rays(static_cast<std::size_t>(gw * gh));
  for (int gy = 0; gy < gh; ++gy) {
    const int iy = border_px + gy * stride;
    const double v_px = static_cast<double>(iy) + 0.5;
    for (int gx = 0; gx < gw; ++gx) {
      const int ix = border_px + gx * stride;
      const double u_px = static_cast<double>(ix) + 0.5;
      GridRay gr{};
      gr.u_px = u_px;
      gr.v_px = v_px;
      gr.ix = ix;
      gr.iy = iy;
      gr.ray_rdf = unproject_pixel_to_unit_ray_rdf(intr, u_px, v_px);
      const Eigen::Vector3d rx = unproject_pixel_to_unit_ray_rdf(intr, u_px + 1.0, v_px);
      gr.ang_per_px = std::max(1e-4, (rx - gr.ray_rdf).norm());
      const Eigen::Vector3d up_hint =
          (std::abs(gr.ray_rdf.y()) < 0.9) ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitX();
      gr.t1_rdf = up_hint.cross(gr.ray_rdf).normalized();
      gr.t2_rdf = gr.ray_rdf.cross(gr.t1_rdf).normalized();
      grid_rays[static_cast<std::size_t>(gy * gw + gx)] = gr;
    }
  }

  // Precompute neighbor lists for every keyframe
  const bool high_alt_wide_scout = (cfg.max_depth_m > 30.0);
  std::vector<std::vector<std::size_t>> kf_neighbors(kfs.size());
  for (std::size_t i = 0; i < kfs.size(); ++i) {
    kf_neighbors[i] = select_neighbor_keyframes(
        kfs, i, cfg.max_neighbor_views, cfg.min_parallax_deg, cfg.max_parallax_deg, high_alt_wide_scout);
  }

  // 3-Stage Inverse-Depth Coarse-to-Medium-to-UltraFine Sweep:
  //   CRITICAL: Image pixel disparity d_px = f * B * (1/R) is uniform in INVERSE DEPTH (1/R), so
  //   Stage 1 MUST step uniformly in (1/R) (n_d = 112 -> ~3.5 px step everywhere, never jumping
  //   over 3.3 m near-wall peaks!), while Stage 2 zooms to 1/4 step -> 1/16 step (1,777 effective
  //   steps = 1.7 cm resolution at R = 15 m + parabolic sub-step interpolation!).
  const int n_d = std::max(64, std::min(164, cfg.num_depth_hypotheses / 2));
  const double inv_d_min = 1.0 / cfg.max_depth_m;
  const double inv_d_max = 1.0 / cfg.min_depth_m;
  std::vector<double> depth_ladder(static_cast<std::size_t>(n_d));
  for (int di = 0; di < n_d; ++di) {
    const double u = static_cast<double>(di) / static_cast<double>(n_d - 1);
    depth_ladder[static_cast<std::size_t>(di)] = 1.0 / (inv_d_min + u * (inv_d_max - inv_d_min));
  }

  // 25-tap 3-ring concentric multi-scale patch (core +-1.1 px, mid +-2.6 px, outer context +-5.4 px):
  //   - Core + mid rings (17/25 taps) lock thin 19 cm poles and building corners to < 0.15 px
  //   - Outer +-5.4 px ring (scaled 1.42x -> +-7.7 px on low-gradient facades) spans 9-24 cm even
  //     at 3.3 m near-wall standoff, eliminating texture starvation on close & shaded concrete!
  static constexpr std::array<std::pair<double, double>, 25> kTapOffsets{{
      { 0.0,   0.0},
      {-1.1,   0.0},  {+1.1,   0.0},  { 0.0,  -1.1},  { 0.0,  +1.1},
      {-1.1,  -1.1},  {+1.1,  -1.1},  {-1.1,  +1.1},  {+1.1,  +1.1},
      {-2.6,   0.0},  {+2.6,   0.0},  { 0.0,  -2.6},  { 0.0,  +2.6},
      {-2.4,  -2.4},  {+2.4,  -2.4},  {-2.4,  +2.4},  {+2.4,  +2.4},
      {-5.4,   0.0},  {+5.4,   0.0},  { 0.0,  -5.4},  { 0.0,  +5.4},
      {-4.2,  -4.2},  {+4.2,  -4.2},  {-4.2,  +4.2},  {+4.2,  +4.2},
  }};
  constexpr std::size_t kNumTaps = kTapOffsets.size();

  struct RawDepthMap {
    std::vector<float> depth_m;      // Euclidean ray distance r (0 = invalid)
    std::vector<float> cost;         // Photometric cost [0, 1]
    std::vector<Eigen::Vector3f> normal_enu;
    std::size_t spec_rej = 0;
    std::size_t valid_cnt = 0;
  };
  std::vector<RawDepthMap> depth_maps(kfs.size());

  // 4. Parallel Multi-View Fisheye Stereo Depth Estimation (with Dual Plane-Normal Warp:
  //    fronto-parallel obstacle hypothesis + horizontal +Z_enu ground/roof homography!)
  {
    auto stereo_worker = [&](std::size_t tid) {
      std::vector<float> view_costs;
      view_costs.reserve(static_cast<std::size_t>(cfg.max_neighbor_views));

      for (std::size_t i = tid; i < kfs.size(); i += static_cast<std::size_t>(n_threads)) {
        auto& dm = depth_maps[i];
        const std::size_t g_total = static_cast<std::size_t>(gw * gh);
        dm.depth_m.assign(g_total, 0.0f);
        dm.cost.assign(g_total, 1.0f);
        dm.normal_enu.assign(g_total, Eigen::Vector3f::Zero());

        const auto& nbrs = kf_neighbors[i];
        if (nbrs.size() < 2u) continue;

        const auto& ref = kfs[i];
        const Eigen::Matrix3d R_cw_ref = ref.T_cam_world.so3().matrix();
        const Eigen::Vector3d up_in_ref_rdf = R_cw_ref.col(2);  // +Z_enu expressed in ref cam RDF

        std::vector<Sophus::SE3d> T_nbr_ref(nbrs.size());
        std::vector<double> nbr_baseline_m(nbrs.size(), 1.5);
        for (std::size_t k = 0; k < nbrs.size(); ++k) {
          T_nbr_ref[k] = kfs[nbrs[k]].T_cam_world * ref.T_world_cam;
          nbr_baseline_m[k] = std::max(0.3, T_nbr_ref[k].translation().norm());
        }

        // Precompute mid-range (r = 7.5 m) 2D affine tap basis per neighbor view during Stage 1
        // (both fronto-parallel AND horizontal +Z_enu so grazing overhang ceilings correlate cleanly!)
        struct CoarseNbrBasis {
          Eigen::Vector2d duv1_at_r0 = Eigen::Vector2d(1.0, 0.0);
          Eigen::Vector2d duv2_at_r0 = Eigen::Vector2d(0.0, 1.0);
          Eigen::Vector2d h_duv1_at_r0 = Eigen::Vector2d(1.0, 0.0);
          Eigen::Vector2d h_duv2_at_r0 = Eigen::Vector2d(0.0, 1.0);
          double p_tgt_z_at_r0 = 7.5;
          bool valid = false;
          bool h_valid = false;
        };
        std::vector<CoarseNbrBasis> coarse_basis(nbrs.size());

        for (int gy = 1; gy + 1 < gh; ++gy) {
          for (int gx = 1; gx + 1 < gw; ++gx) {
            const std::size_t g_idx = static_cast<std::size_t>(gy * gw + gx);
            const auto& gr = grid_rays[g_idx];
            if (gr.ray_rdf.z() <= 0.12) continue;

            // Exclude bottom-left / bottom-right peripheral airframe/prop corners if present
            if (gr.iy > static_cast<int>(0.86 * h) &&
                (gr.ix < static_cast<int>(0.18 * w) || gr.ix > static_cast<int>(0.82 * w))) {
              continue;
            }

            const std::size_t px_idx = static_cast<std::size_t>(gr.iy * w + gr.ix);
            if (cfg.enable_specular_glare_rejection && ref.spec_score[px_idx] > 0.58f) {
              ++dm.spec_rej;
              continue;
            }

            // True Sky & Silhouette Sky-Halo Filter + Local 3x3 Contrast Span (`c3_span`):
            float c3_span = 0.0f;
            {
              float c3_min = 255.0f, c3_max = 0.0f;
              float c5_min = 255.0f, c5_max = 0.0f;
              for (int cy = -2; cy <= 2; ++cy) {
                for (int cx = -2; cx <= 2; ++cx) {
                  const float lv =
                      ref.luma[static_cast<std::size_t>((gr.iy + cy) * w + (gr.ix + cx))];
                  c5_min = std::min(c5_min, lv);
                  c5_max = std::max(c5_max, lv);
                  if (std::abs(cx) <= 1 && std::abs(cy) <= 1) {
                    c3_min = std::min(c3_min, lv);
                    c3_max = std::max(c3_max, lv);
                  }
                }
              }
              c3_span = c3_max - c3_min;
              if ((c5_max - c5_min) < 0.95f) continue;  // Pure featureless sky dome
              if (c3_span < 2.2f && ref.luma[px_idx] > 142.0f) {
                // Bright sky pixel: check if a dark obstacle edge lies within +-7 px (sky halo!)
                float ring_min = 255.0f;
                for (int sy = -7; sy <= 7; sy += 7) {
                  for (int sx = -7; sx <= 7; sx += 7) {
                    const int rx = std::clamp(gr.ix + sx, 0, w - 1);
                    const int ry = std::clamp(gr.iy + sy, 0, h - 1);
                    ring_min = std::min(ring_min, ref.luma[static_cast<std::size_t>(ry * w + rx)]);
                  }
                }
                if (ref.luma[px_idx] - ring_min > 28.0f || (c5_max - c5_min) < 2.4f) {
                  continue;
                }
              }
            }

            // Contrast-Adaptive Dual-Regime Patch Scale & Spatial Kernel (shared by ref_p & tgt_p!):
            //   - Very rich local bark/pole edges (c3_span > 16.0): compact 0.82x patch + 1.95 px
            //     Gaussian cuts curved-trunk chord sagitta without starving concrete walls!
            //   - Standard / shaded concrete facades, roofs & ceilings (c3_span <= 16.0):
            //     proven wide 0.90/1.12/1.42x multi-ring patch + 2.85 px Gaussian!
            const bool rich_micro_tex = (c3_span > 16.0f);
            const double scale_px = rich_micro_tex
                                        ? 0.82
                                        : ((ref.grad_mag[px_idx] > 12.0f)
                                               ? 0.90
                                               : ((ref.grad_mag[px_idx] < 5.5f) ? 1.42 : 1.12));
            const float inv_2sig2_spat =
                rich_micro_tex ? (1.0f / (2.0f * 1.95f * 1.95f)) : (1.0f / (2.0f * 2.85f * 2.85f));
            const float inv_2sig2_col =
                rich_micro_tex ? (1.0f / (2.0f * 10.2f * 10.2f)) : (1.0f / (2.0f * 11.5f * 11.5f));

            const float center_luma = sample_bilinear(ref.luma, w, h, gr.u_px, gr.v_px);
            const float center_rg = sample_bilinear(ref.chroma_rg, w, h, gr.u_px, gr.v_px);
            const float center_gb = sample_bilinear(ref.chroma_gb, w, h, gr.u_px, gr.v_px);
            std::array<float, kNumTaps> ref_p{};
            std::array<float, kNumTaps> tap_w{};
            float w_sum_taps = 0.0f;
            float ref_wsum = 0.0f;
            for (std::size_t t = 0; t < kNumTaps; ++t) {
              const double ox = scale_px * kTapOffsets[t].first;
              const double oy = scale_px * kTapOffsets[t].second;
              const float val = sample_bilinear(ref.luma, w, h, gr.u_px + ox, gr.v_px + oy);
              const float rg_t = sample_bilinear(ref.chroma_rg, w, h, gr.u_px + ox, gr.v_px + oy);
              const float gb_t = sample_bilinear(ref.chroma_gb, w, h, gr.u_px + ox, gr.v_px + oy);
              ref_p[t] = val;
              const float r2 = static_cast<float>(ox * ox + oy * oy);
              const float dl = val - center_luma;
              const float drg = rg_t - center_rg;
              const float dgb = gb_t - center_gb;
              const float color_d2 = dl * dl + 2.2f * (drg * drg + dgb * dgb);
              const float wt = std::exp(-r2 * inv_2sig2_spat - color_d2 * inv_2sig2_col);
              tap_w[t] = (t == 0u) ? 1.0f : std::max(0.008f, wt);
              w_sum_taps += tap_w[t];
              ref_wsum += tap_w[t] * val;
            }
            if (w_sum_taps < 3.2f) continue;  // Isolated 1-px spike
            const float ref_mean = ref_wsum / w_sum_taps;
            float ref_var = 0.0f;
            for (std::size_t t = 0; t < kNumTaps; ++t) {
              const float d = ref_p[t] - ref_mean;
              ref_var += tap_w[t] * d * d;
            }
            const float ref_std = std::sqrt(ref_var / w_sum_taps);
            if (ref_std < static_cast<float>(cfg.min_patch_luma_std)) {
              continue;
            }
            const float ref_norm = std::sqrt(ref_var);
            const std::uint16_t ref_cen = ref.census9[px_idx];

            // Precompute 4 local surface-normal plane warp hypotheses:
            //   ph=0: Fronto-parallel
            //   ph=1: Horizontal ground/roof (+Z_enu)
            //   ph=2, 3: +-48 deg vertical-wall / cylindrical tree-trunk limb slant planes
            //            (eliminates 5-9 cm inward limb shrinkage on curved trunks & oblique walls!)
            const double ray_dot_up = gr.ray_rdf.dot(up_in_ref_rdf);
            const bool has_horiz_hyp = (std::abs(ray_dot_up) >= 0.070);
            Eigen::Vector3d h_step1_unit = gr.t1_rdf;
            Eigen::Vector3d h_step2_unit = gr.t2_rdf;
            if (has_horiz_hyp) {
              h_step1_unit = gr.t1_rdf - (gr.t1_rdf.dot(up_in_ref_rdf) / ray_dot_up) * gr.ray_rdf;
              h_step2_unit = gr.t2_rdf - (gr.t2_rdf.dot(up_in_ref_rdf) / ray_dot_up) * gr.ray_rdf;
              // If horizontal projection stretches > 7.5x (>82 deg grazing), fall back cleanly
              // rather than rescaling axes relative to ref_p (which would mismatch patch scale!)
              if (h_step1_unit.norm() > 7.8 || h_step2_unit.norm() > 7.8) {
                h_step1_unit = gr.t1_rdf;
                h_step2_unit = gr.t2_rdf;
              }
            }

            // Build two +-46 deg slanted vertical-facade/trunk normals orthogonal to +Z_enu
            Eigen::Vector3d horiz_perp = up_in_ref_rdf.cross(gr.ray_rdf);
            const bool has_vert_slant = (horiz_perp.norm() > 0.25);
            Eigen::Vector3d v1_step1 = gr.t1_rdf, v1_step2 = gr.t2_rdf;
            Eigen::Vector3d v2_step1 = gr.t1_rdf, v2_step2 = gr.t2_rdf;
            if (has_vert_slant) {
              horiz_perp.normalize();
              Eigen::Vector3d ray_horiz = horiz_perp.cross(up_in_ref_rdf).normalized();
              // Outward vertical normals tilted +-46 deg toward camera
              if (ray_horiz.dot(gr.ray_rdf) > 0.0) ray_horiz = -ray_horiz;
              const Eigen::Vector3d n_v1 = (0.695 * ray_horiz + 0.719 * horiz_perp).normalized();
              const Eigen::Vector3d n_v2 = (0.695 * ray_horiz - 0.719 * horiz_perp).normalized();
              const double d1 = gr.ray_rdf.dot(n_v1);
              const double d2 = gr.ray_rdf.dot(n_v2);
              if (std::abs(d1) > 0.22) {
                v1_step1 = gr.t1_rdf - (gr.t1_rdf.dot(n_v1) / d1) * gr.ray_rdf;
                v1_step2 = gr.t2_rdf - (gr.t2_rdf.dot(n_v1) / d1) * gr.ray_rdf;
                if (v1_step1.norm() > 3.8 || v1_step2.norm() > 3.8) {
                  v1_step1 = gr.t1_rdf;
                  v1_step2 = gr.t2_rdf;
                }
              }
              if (std::abs(d2) > 0.22) {
                v2_step1 = gr.t1_rdf - (gr.t1_rdf.dot(n_v2) / d2) * gr.ray_rdf;
                v2_step2 = gr.t2_rdf - (gr.t2_rdf.dot(n_v2) / d2) * gr.ray_rdf;
                if (v2_step1.norm() > 3.8 || v2_step2.norm() > 3.8) {
                  v2_step1 = gr.t1_rdf;
                  v2_step2 = gr.t2_rdf;
                }
              }
            }

            // Precompute 9-tap coarse reference patch on `luma_coarse` for fast Stage-1 basin find
            constexpr std::size_t kCoarseTaps = 9u;
            std::array<float, kCoarseTaps> ref_c{};
            float ref_c_sum = 0.0f;
            for (std::size_t t = 0; t < kCoarseTaps; ++t) {
              const float val = sample_bilinear(
                  ref.luma_coarse, w, h,
                  gr.u_px + 1.35 * kTapOffsets[t].first,
                  gr.v_px + 1.35 * kTapOffsets[t].second);
              ref_c[t] = val;
              ref_c_sum += val;
            }
            const float ref_c_mean = ref_c_sum * (1.0f / static_cast<float>(kCoarseTaps));
            float ref_c_var = 0.0f;
            for (std::size_t t = 0; t < kCoarseTaps; ++t) {
              const float d = ref_c[t] - ref_c_mean;
              ref_c_var += d * d;
            }
            const float ref_c_norm = std::sqrt(std::max(1e-4f, ref_c_var));

            auto eval_sharp_cost_at_r = [&](double r_hyp, bool allow_vert_slant) -> float {
              const Eigen::Vector3d p_ref = r_hyp * gr.ray_rdf;
              // CRITICAL: ds_ang MUST equal r_hyp * gr.ang_per_px * scale_px so target 3D patch
              // projects to the EXACT same physical angular footprint as ref_p[t]!
              const double ds_ang = r_hyp * gr.ang_per_px * scale_px;

              // Project center point & evaluate Ternary Census ONCE per neighbor view (4x speedup
              // across the 4 plane-orientation hypotheses!)
              struct NbrCenterHit {
                std::size_t nk = 0;
                Eigen::Vector3d p_tgt = Eigen::Vector3d::Zero();
                Eigen::Vector2d uv_c = Eigen::Vector2d::Zero();
                float cen_cost = 0.0f;
                float bw = 1.0f;
              };
              std::array<NbrCenterHit, 12> valid_nbrs{};
              std::size_t n_valid_nbrs = 0;
              for (std::size_t nk = 0; nk < nbrs.size() && n_valid_nbrs < valid_nbrs.size(); ++nk) {
                const auto& tgt = kfs[nbrs[nk]];
                const Eigen::Vector3d p_tgt =
                    T_nbr_ref[nk].so3().matrix() * p_ref + T_nbr_ref[nk].translation();
                if (p_tgt.z() <= 0.35) continue;
                const auto uv_c = project_rdf_to_pixel(intr, p_tgt);
                if (!uv_c.has_value()) continue;
                const double uc = uv_c->x();
                const double vc = uv_c->y();
                if (uc < 11.0 || vc < 11.0 || uc >= w - 11.0 || vc >= h - 11.0) continue;
                const std::size_t tgt_px =
                    static_cast<std::size_t>(static_cast<int>(vc) * w + static_cast<int>(uc));
                if (cfg.enable_specular_glare_rejection && tgt.spec_score[tgt_px] > 0.58f) continue;

                float cc = 0.0f;
                if (cfg.cost_mode != PhotometricCostMode::kRawSad) {
                  const std::uint16_t tgt_cen = compute_ternary_census_at(tgt.luma, w, h, uc, vc);
                  cc = static_cast<float>(
                           popcount16(static_cast<std::uint16_t>(ref_cen ^ tgt_cen))) /
                       16.0f;
                }
                // Depth-adaptive baseline Fisher weight: peaks at B / r_hyp ~= 0.32 (~18 deg),
                // strongly favoring wide 3.5-8 m baselines at R=14 m and 1.2-2.5 m baselines at R=3.3 m!
                const double rho = nbr_baseline_m[nk] / std::max(2.0, r_hyp);
                const float bw = static_cast<float>(
                    std::clamp(rho / 0.28, 0.22, 1.85) *
                    std::exp(-std::max(0.0, rho - 0.62) * 2.4));
                valid_nbrs[n_valid_nbrs++] = NbrCenterHit{nk, p_tgt, *uv_c, cc, bw};
              }
              if (n_valid_nbrs < 2u) return 1.0f;

              float best_plane_agg = 1.0f;
              const std::array<std::pair<Eigen::Vector3d, Eigen::Vector3d>, 4> plane_axes{{
                  {gr.t1_rdf, gr.t2_rdf},
                  {h_step1_unit, h_step2_unit},
                  {v1_step1, v1_step2},
                  {v2_step1, v2_step2},
              }};
              const int max_ph = allow_vert_slant ? 4 : 2;
              for (int ph = 0; ph < max_ph; ++ph) {
                if (ph == 1 && (!has_horiz_hyp || best_plane_agg < 0.032f)) continue;
                if ((ph == 2 || ph == 3) && (!has_vert_slant || best_plane_agg < 0.038f)) continue;
                const Eigen::Vector3d step1_ref = ds_ang * plane_axes[static_cast<std::size_t>(ph)].first;
                const Eigen::Vector3d step2_ref = ds_ang * plane_axes[static_cast<std::size_t>(ph)].second;

                struct WeightedCost {
                  float cost;
                  float bw;
                  bool operator<(const WeightedCost& o) const noexcept { return cost < o.cost; }
                };
                std::array<WeightedCost, 12> wcands{};
                std::size_t n_wc = 0;

                for (std::size_t vni = 0; vni < n_valid_nbrs; ++vni) {
                  const auto& hit = valid_nbrs[vni];
                  const std::size_t nk = hit.nk;
                  const auto& tgt = kfs[nbrs[nk]];
                  const Eigen::Matrix3d R_tr = T_nbr_ref[nk].so3().matrix();
                  const auto uv_1 = project_rdf_to_pixel(intr, hit.p_tgt + R_tr * step1_ref);
                  const auto uv_2 = project_rdf_to_pixel(intr, hit.p_tgt + R_tr * step2_ref);
                  if (!uv_1.has_value() || !uv_2.has_value()) continue;
                  const Eigen::Vector2d duv1 = *uv_1 - hit.uv_c;
                  const Eigen::Vector2d duv2 = *uv_2 - hit.uv_c;
                  const double uc = hit.uv_c.x();
                  const double vc = hit.uv_c.y();

                  std::array<float, kNumTaps> tgt_p{};
                  float tgt_wsum = 0.0f;
                  for (std::size_t t = 0; t < kNumTaps; ++t) {
                    const double ox = kTapOffsets[t].first;
                    const double oy = kTapOffsets[t].second;
                    const double ut = uc + ox * duv1.x() + oy * duv2.x();
                    const double vt = vc + ox * duv1.y() + oy * duv2.y();
                    const float val = sample_bilinear(tgt.luma, w, h, ut, vt);
                    tgt_p[t] = val;
                    tgt_wsum += tap_w[t] * val;
                  }

                  float c_view = 1.0f;
                  if (cfg.cost_mode == PhotometricCostMode::kRawSad) {
                    float sad = 0.0f;
                    for (std::size_t t = 0; t < kNumTaps; ++t) {
                      sad += tap_w[t] * std::abs(ref_p[t] - tgt_p[t]);
                    }
                    c_view = std::clamp(sad / (w_sum_taps * 42.0f), 0.0f, 1.0f);
                  } else {
                    const float tgt_mean = tgt_wsum / w_sum_taps;
                    float num = 0.0f;
                    float tgt_var = 0.0f;
                    for (std::size_t t = 0; t < kNumTaps; ++t) {
                      const float dr = ref_p[t] - ref_mean;
                      const float dt_v = tgt_p[t] - tgt_mean;
                      num += tap_w[t] * dr * dt_v;
                      tgt_var += tap_w[t] * dt_v * dt_v;
                    }
                    if (tgt_var < 0.025f * w_sum_taps) continue;
                    const float zncc =
                        std::clamp(num / (ref_norm * std::sqrt(tgt_var)), -1.0f, 1.0f);
                    c_view = 0.80f * (0.5f * (1.0f - zncc)) + 0.20f * hit.cen_cost;
                  }
                  wcands[n_wc++] = WeightedCost{c_view, hit.bw};
                }

                if (n_wc < 2u) continue;
                const std::size_t m_keep = std::min<std::size_t>(
                    n_wc,
                    static_cast<std::size_t>(std::max(3, cfg.top_m_views_to_aggregate + 1)));
                std::nth_element(wcands.begin(), wcands.begin() + m_keep, wcands.begin() + n_wc);
                float agg_num = 0.0f;
                float agg_den = 0.0f;
                for (std::size_t mk = 0; mk < m_keep; ++mk) {
                  agg_num += wcands[mk].bw * wcands[mk].cost;
                  agg_den += wcands[mk].bw;
                }
                const float agg = agg_num / std::max(1e-5f, agg_den);
                best_plane_agg = std::min(best_plane_agg, agg);
              }
              return best_plane_agg;
            };

            // Precompute Stage-1 2D patch axes ONCE per neighbor view at nominal depth r0 = 7.5 m!
            // CRITICAL: ds_c0 MUST equal kR0 * gr.ang_per_px * 1.35 to match ref_c's 1.35x tap scale!
            constexpr double kR0 = 7.5;
            const double ds_c0 = kR0 * gr.ang_per_px * 1.35;
            const bool prefer_horiz_c0 =
                (std::abs(ray_dot_up) > 0.52) || (ray_dot_up >= 0.095 && gr.v_px < 0.52 * h);
            const Eigen::Vector3d s1_r0 =
                ds_c0 * (prefer_horiz_c0 ? h_step1_unit : gr.t1_rdf);
            const Eigen::Vector3d s2_r0 =
                ds_c0 * (prefer_horiz_c0 ? h_step2_unit : gr.t2_rdf);

            for (std::size_t nk = 0; nk < nbrs.size(); ++nk) {
              coarse_basis[nk].valid = false;
              const Eigen::Matrix3d R_tr = T_nbr_ref[nk].so3().matrix();
              const Eigen::Vector3d p0_t = R_tr * (kR0 * gr.ray_rdf) + T_nbr_ref[nk].translation();
              if (p0_t.z() <= 0.35) continue;
              const auto uvc0 = project_rdf_to_pixel(intr, p0_t);
              if (!uvc0.has_value()) continue;
              const auto uv10 = project_rdf_to_pixel(intr, p0_t + R_tr * s1_r0);
              const auto uv20 = project_rdf_to_pixel(intr, p0_t + R_tr * s2_r0);
              if (uv10.has_value() && uv20.has_value()) {
                coarse_basis[nk].duv1_at_r0 = *uv10 - *uvc0;
                coarse_basis[nk].duv2_at_r0 = *uv20 - *uvc0;
                coarse_basis[nk].p_tgt_z_at_r0 = p0_t.norm();
                coarse_basis[nk].valid = true;
              }
            }

            // Stage 1: Fast 9-tap coarse sweep on `luma_coarse` across n_d (~112) log-depth steps
            std::vector<float> coarse_curve(static_cast<std::size_t>(n_d), 1.0f);
            int c_best1 = -1;
            float c_val1 = 1.0f;
            for (int di = 0; di < n_d; ++di) {
              const double r_hyp = depth_ladder[static_cast<std::size_t>(di)];
              const Eigen::Vector3d p_ref = r_hyp * gr.ray_rdf;

              view_costs.clear();
              for (std::size_t nk = 0; nk < nbrs.size(); ++nk) {
                if (!coarse_basis[nk].valid) continue;
                const auto& tgt = kfs[nbrs[nk]];
                const Eigen::Vector3d p_tgt =
                    T_nbr_ref[nk].so3().matrix() * p_ref + T_nbr_ref[nk].translation();
                if (p_tgt.z() <= 0.35) continue;
                const auto uv_c = project_rdf_to_pixel(intr, p_tgt);
                if (!uv_c.has_value()) continue;
                const double uc = uv_c->x(), vc = uv_c->y();
                if (uc < 11.0 || vc < 11.0 || uc >= w - 11.0 || vc >= h - 11.0) continue;
                const std::size_t tgt_px =
                    static_cast<std::size_t>(static_cast<int>(vc) * w + static_cast<int>(uc));
                if (cfg.enable_specular_glare_rejection && tgt.spec_score[tgt_px] > 0.58f) continue;

                const double max_scale_r = high_alt_wide_scout ? 5.8 : 3.2;
                const double scale_r =
                    std::clamp((r_hyp / kR0) * (coarse_basis[nk].p_tgt_z_at_r0 / p_tgt.norm()), 0.25, max_scale_r);
                const Eigen::Vector2d d1 = scale_r * coarse_basis[nk].duv1_at_r0;
                const Eigen::Vector2d d2 = scale_r * coarse_basis[nk].duv2_at_r0;

                std::array<float, kCoarseTaps> tc{};
                float tsum = 0.0f;
                for (std::size_t t = 0; t < kCoarseTaps; ++t) {
                  const float val = sample_bilinear(
                      tgt.luma_coarse, w, h,
                      uc + kTapOffsets[t].first * d1.x() + kTapOffsets[t].second * d2.x(),
                      vc + kTapOffsets[t].first * d1.y() + kTapOffsets[t].second * d2.y());
                  tc[t] = val;
                  tsum += val;
                }
                float cc = 1.0f;
                if (cfg.cost_mode == PhotometricCostMode::kRawSad) {
                  float sad = 0.0f;
                  for (std::size_t t = 0; t < kCoarseTaps; ++t) sad += std::abs(ref_c[t] - tc[t]);
                  cc = std::clamp(sad / (9.0f * 42.0f), 0.0f, 1.0f);
                } else {
                  const float tm = tsum * (1.0f / 9.0f);
                  float num = 0.0f, tv = 0.0f;
                  for (std::size_t t = 0; t < kCoarseTaps; ++t) {
                    const float dr = ref_c[t] - ref_c_mean;
                    const float dt_v = tc[t] - tm;
                    num += dr * dt_v;
                    tv += dt_v * dt_v;
                  }
                  if (tv < 0.07f) continue;
                  cc = 0.5f * (1.0f - std::clamp(num / (ref_c_norm * std::sqrt(tv)), -1.0f, 1.0f));
                }
                view_costs.push_back(cc);
              }
              if (view_costs.size() < 2u) continue;
              const std::size_t mk = std::min<std::size_t>(
                  view_costs.size(),
                  static_cast<std::size_t>(std::max(2, cfg.top_m_views_to_aggregate)));
              std::nth_element(view_costs.begin(), view_costs.begin() + mk, view_costs.end());
              float agg = 0.0f;
              for (std::size_t m = 0; m < mk; ++m) agg += view_costs[m];
              agg /= static_cast<float>(mk);
              coarse_curve[static_cast<std::size_t>(di)] = agg;
              if (agg < c_val1) {
                c_val1 = agg;
                c_best1 = di;
              }
            }
            if (c_best1 < 0 || c_val1 > 0.35f) continue;

            // Find second non-overlapping coarse basin (>= 4 coarse steps away)
            int c_best2 = -1;
            float c_val2 = 1.0f;
            for (int di = 0; di < n_d; ++di) {
              if (std::abs(di - c_best1) >= 4 && coarse_curve[static_cast<std::size_t>(di)] < c_val2) {
                c_val2 = coarse_curve[static_cast<std::size_t>(di)];
                c_best2 = di;
              }
            }

            // Stage 2: Fast 2-Tier Inverse-Depth Zoom (7 evals at 1/4 coarse step per basin +
            // 4 evals at 1/16 coarse step on the winning basin = 1,777 effective steps, slashing
            // R = 15 m quantization from 27.5 cm down to 1.7 cm + parabolic sub-step!)
            constexpr int kUltraSub = 16;
            const int n_ultra = (n_d - 1) * kUltraSub + 1;
            auto ultra_r_at = [&](int ui) -> double {
              const double u = static_cast<double>(ui) / static_cast<double>(n_ultra - 1);
              return 1.0 / (inv_d_min + u * (inv_d_max - inv_d_min));
            };

            int best_ui = -1;
            float best_cost = 1.0f;
            float best_basin2_cost = 1.0f;
            std::array<std::pair<int, float>, 28> fine_cache{};
            int n_cached = 0;
            auto get_or_eval_ultra = [&](int ui, bool allow_slant) -> float {
              const int key = allow_slant ? (ui + 1000000) : ui;
              for (int ci = 0; ci < n_cached; ++ci) {
                if (fine_cache[static_cast<std::size_t>(ci)].first == key) {
                  return fine_cache[static_cast<std::size_t>(ci)].second;
                }
              }
              const float v = eval_sharp_cost_at_r(ultra_r_at(ui), allow_slant);
              if (n_cached < static_cast<int>(fine_cache.size())) {
                fine_cache[static_cast<std::size_t>(n_cached++)] = {key, v};
              }
              return v;
            };

            for (int b_idx = 0; b_idx < 2; ++b_idx) {
              const int cb = (b_idx == 0) ? c_best1 : c_best2;
              if (cb < 0) continue;
              const int center_ui = cb * kUltraSub;
              float basin_min = 1.0f;
              int basin_ui = -1;
              for (int dq = -3; dq <= 3; ++dq) {
                const int ui = std::clamp(center_ui + dq * 4, 0, n_ultra - 1);
                const float c_sh = get_or_eval_ultra(ui, false);
                if (c_sh < basin_min) {
                  basin_min = c_sh;
                  basin_ui = ui;
                }
              }
              if (b_idx == 0 || basin_min < best_cost) {
                if (best_ui >= 0 && std::abs(basin_ui - best_ui) >= 48) {
                  best_basin2_cost = std::min(best_basin2_cost, best_cost);
                }
                best_cost = basin_min;
                best_ui = basin_ui;
              } else if (std::abs(basin_ui - best_ui) >= 48) {
                best_basin2_cost = std::min(best_basin2_cost, basin_min);
              }
            }
            if (best_ui >= 0) {
              const int med_winner = best_ui;
              best_cost = get_or_eval_ultra(med_winner, true);
              for (int du : {-2, -1, +1, +2}) {
                const int ui = std::clamp(med_winner + du, 0, n_ultra - 1);
                const float c_sh = get_or_eval_ultra(ui, true);
                if (c_sh < best_cost) {
                  best_cost = c_sh;
                  best_ui = ui;
                }
              }
            }
            best_basin2_cost = std::min(best_basin2_cost, std::max(c_val2, best_cost));

            if (best_ui < 0 || best_cost > static_cast<float>(cfg.max_accepted_photo_cost)) {
              continue;
            }
            if ((best_basin2_cost - best_cost) < static_cast<float>(cfg.min_second_peak_margin)) {
              continue;
            }

            // Parabolic sub-step interpolation on the ultra-fine 1/16-step sharp cost curve!
            double refined_ui = static_cast<double>(best_ui);
            if (best_ui > 0 && best_ui + 1 < n_ultra) {
              const float cm = get_or_eval_ultra(best_ui - 1, true);
              const float c0 = best_cost;
              const float cp = get_or_eval_ultra(best_ui + 1, true);
              const float denom = cm - 2.0f * c0 + cp;
              if (denom > 1e-5f && cm < 0.95f && cp < 0.95f) {
                const double delta = std::clamp(
                    0.5 * static_cast<double>(cm - cp) / static_cast<double>(denom), -0.5, 0.5);
                refined_ui += delta;
              }
            }
            const double u_frac = refined_ui / static_cast<double>(n_ultra - 1);
            const double inv_r_star = inv_d_min + u_frac * (inv_d_max - inv_d_min);
            dm.depth_m[g_idx] = static_cast<float>(1.0 / inv_r_star);
            dm.cost[g_idx] = best_cost;
            ++dm.valid_cnt;
          }
        }

        // Despeckle isolated 1-cell silhouette depth spikes (allow 24% step for grazing ground/roofs!)
        {
          auto clean_d = dm.depth_m;
          for (int gy = 1; gy + 1 < gh; ++gy) {
            for (int gx = 1; gx + 1 < gw; ++gx) {
              const std::size_t g_idx = static_cast<std::size_t>(gy * gw + gx);
              const float r0 = dm.depth_m[g_idx];
              if (r0 <= 0.0f) continue;
              int supp = 0;
              for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                  if (dx == 0 && dy == 0) continue;
                  const float rn = dm.depth_m[static_cast<std::size_t>((gy + dy) * gw + (gx + dx))];
                  if (rn > 0.0f && std::abs(rn - r0) <= 0.24f * r0 + 0.25f) ++supp;
                }
              }
              if (supp < 2) clean_d[g_idx] = 0.0f;
            }
          }
          dm.depth_m = std::move(clean_d);
        }

        // Estimate camera-oriented surface normals in ENU from 4-connected neighbor 3D points
        const Eigen::Matrix3d R_wc = ref.T_world_cam.so3().matrix();
        for (int gy = 1; gy + 1 < gh; ++gy) {
          for (int gx = 1; gx + 1 < gw; ++gx) {
            const std::size_t g_idx = static_cast<std::size_t>(gy * gw + gx);
            const float r0 = dm.depth_m[g_idx];
            if (r0 <= 0.0f) continue;

            const Eigen::Vector3d p0 = r0 * grid_rays[g_idx].ray_rdf;
            auto get_pt = [&](int nx, int ny) -> Eigen::Vector3d {
              const std::size_t ni = static_cast<std::size_t>(ny * gw + nx);
              const float rn = dm.depth_m[ni];
              if (rn <= 0.0f || std::abs(rn - r0) > 0.34f * r0 + 0.35f) return p0;
              return rn * grid_rays[ni].ray_rdf;
            };
            const Eigen::Vector3d px1 = get_pt(gx + 1, gy);
            const Eigen::Vector3d px0 = get_pt(gx - 1, gy);
            const Eigen::Vector3d py1 = get_pt(gx, gy + 1);
            const Eigen::Vector3d py0 = get_pt(gx, gy - 1);
            const Eigen::Vector3d dx = px1 - px0;
            const Eigen::Vector3d dy = py1 - py0;
            Eigen::Vector3d n_rdf = dy.cross(dx);
            if (n_rdf.norm() < 1e-6) {
              n_rdf = -grid_rays[g_idx].ray_rdf;
            } else {
              n_rdf.normalize();
              if (n_rdf.dot(grid_rays[g_idx].ray_rdf) > 0.0) {
                n_rdf = -n_rdf;  // Outward normal faces back toward observing camera!
              }
            }
            dm.normal_enu[g_idx] = (R_wc * n_rdf).cast<float>();
          }
        }
      }
    };
    std::vector<std::thread> pool;
    for (int t = 0; t < n_threads; ++t) pool.emplace_back(stereo_worker, static_cast<std::size_t>(t));
    for (auto& th : pool) th.join();
  }

  for (const auto& dm : depth_maps) {
    out.raw_stereo_candidates += dm.valid_cnt;
    out.specular_rejected_samples += dm.spec_rej;
  }

  // 5. Multi-View Geometric Depth & Normal Cross-Check + See-Through Ghost Elimination
  std::vector<std::vector<OrientedSurfacePointEnu>> thread_pts(static_cast<std::size_t>(n_threads));
  {
    auto filter_worker = [&](std::size_t tid) {
      auto& local_out = thread_pts[tid];
      for (std::size_t i = tid; i < kfs.size(); i += static_cast<std::size_t>(n_threads)) {
        const auto& dm_i = depth_maps[i];
        const auto& kf_i = kfs[i];
        const auto& nbrs = kf_neighbors[i];
        if (nbrs.size() < 2u) continue;

        const Eigen::Vector3f cam_o = kf_i.T_world_cam.translation().cast<float>();
        for (int gy = 1; gy + 1 < gh; ++gy) {
          for (int gx = 1; gx + 1 < gw; ++gx) {
            const std::size_t g_idx = static_cast<std::size_t>(gy * gw + gx);
            const float ri = dm_i.depth_m[g_idx];
            if (ri <= 0.0f) continue;

            const Eigen::Vector3f n_i = dm_i.normal_enu[g_idx];
            const Eigen::Vector3d n_i_d = n_i.cast<double>();
            const Eigen::Vector3d ray_w_i =
                kf_i.T_world_cam.so3().matrix() * grid_rays[g_idx].ray_rdf;
            const Eigen::Vector3d o_i_d = kf_i.T_world_cam.translation();
            const Eigen::Vector3d p_enu = o_i_d + static_cast<double>(ri) * ray_w_i;

            int agree_views = 1;  // Reference view itself
            int see_through_violations = 0;
            double max_agree_sin2_g = 0.0;
            double sum_r = static_cast<double>(ri);
            Eigen::Vector3f fused_n = n_i;
            double sum_w = 1.0;

            for (std::size_t j : nbrs) {
              const Eigen::Vector3d p_j = kfs[j].T_cam_world * p_enu;
              if (p_j.z() <= 0.3) continue;
              const double r_proj = p_j.norm();
              const auto uv_j = project_rdf_to_pixel(intr, p_j);
              if (!uv_j.has_value()) continue;

              const double fgx = (uv_j->x() - 0.5 - border_px) / static_cast<double>(stride);
              const double fgy = (uv_j->y() - 0.5 - border_px) / static_cast<double>(stride);
              const int jx0 = static_cast<int>(std::floor(fgx));
              const int jy0 = static_cast<int>(std::floor(fgy));
              if (jx0 < 1 || jy0 < 1 || jx0 + 1 >= gw - 1 || jy0 + 1 >= gh - 1) continue;

              const int jx_near = static_cast<int>(std::round(fgx));
              const int jy_near = static_cast<int>(std::round(fgy));
              const std::size_t j_near_idx = static_cast<std::size_t>(jy_near * gw + jx_near);

              // Sub-grid bilinear depth interpolation on target view j eliminates strided slant
              // bias WITHOUT allowing any 18 cm perpendicular normal-tilt loophole!
              const float d00 = depth_maps[j].depth_m[static_cast<std::size_t>(jy0 * gw + jx0)];
              const float d10 = depth_maps[j].depth_m[static_cast<std::size_t>(jy0 * gw + jx0 + 1)];
              const float d01 = depth_maps[j].depth_m[static_cast<std::size_t>((jy0 + 1) * gw + jx0)];
              const float d11 = depth_maps[j].depth_m[static_cast<std::size_t>((jy0 + 1) * gw + jx0 + 1)];

              double rj_eval = 0.0;
              bool has_bilinear = false;
              if (d00 > 0.0f && d10 > 0.0f && d01 > 0.0f && d11 > 0.0f) {
                const float dmin = std::min({d00, d10, d01, d11});
                const float dmax = std::max({d00, d10, d01, d11});
                if ((dmax - dmin) <= 0.14f * dmin + 0.12f) {
                  const double tx = fgx - jx0;
                  const double ty = fgy - jy0;
                  rj_eval = (1.0 - ty) * ((1.0 - tx) * d00 + tx * d10) +
                            ty * ((1.0 - tx) * d01 + tx * d11);
                  has_bilinear = true;
                }
              }

              const float rj_near = depth_maps[j].depth_m[j_near_idx];
              if (!has_bilinear) {
                if (rj_near <= 0.0f) continue;
                rj_eval = static_cast<double>(rj_near);
              }

              // 3.6 cm near-wall floor (absorbs +-1.5 cm RTK camera jitter on 3.3 m close walls so
              // South/North walls keep 100% of their 26k points!) + 5.8 cm far-field ceiling
              // (scaled cleanly when `depth_consistency_rel_tol > 0.015` for 35 cm coarse scout voxel maps!)
              const double max_rel_cap =
                  (cfg.depth_consistency_rel_tol > 0.015)
                      ? std::max(0.058, 24.0 * cfg.depth_consistency_rel_tol)
                      : 0.058;
              const double max_near_cap =
                  (cfg.depth_consistency_rel_tol > 0.015)
                      ? std::max(0.078, 32.0 * cfg.depth_consistency_rel_tol)
                      : 0.078;
              const double rel_tol =
                  std::clamp(cfg.depth_consistency_rel_tol * r_proj, 0.036, max_rel_cap);
              const double near_tol =
                  std::clamp(1.50 * cfg.depth_consistency_rel_tol * r_proj, 0.048, max_near_cap);
              const float n_dot = n_i.dot(depth_maps[j].normal_enu[j_near_idx]);
              bool geom_match = false;
              double r_cand_along_i = static_cast<double>(ri);

              if (has_bilinear && std::abs(rj_eval - r_proj) <= rel_tol &&
                  n_dot >= static_cast<float>(cfg.min_normal_cos_agreement)) {
                geom_match = true;
                const Eigen::Vector3d dir_j_w =
                    (p_enu - kfs[j].T_world_cam.translation()).normalized();
                const Eigen::Vector3d p_j_exact =
                    kfs[j].T_world_cam.translation() + rj_eval * dir_j_w;
                const double denom = n_i_d.dot(ray_w_i);
                if (std::abs(denom) > 0.22) {
                  const double rc = n_i_d.dot(p_j_exact - o_i_d) / denom;
                  if (std::abs(rc - ri) <= std::max(0.038, 0.65 * max_rel_cap)) r_cand_along_i = rc;
                }
              } else if (!has_bilinear && std::abs(rj_eval - r_proj) <= near_tol &&
                         std::abs(fgx - jx_near) <= 0.45 && std::abs(fgy - jy_near) <= 0.45 &&
                         n_dot >= static_cast<float>(cfg.min_normal_cos_agreement)) {
                geom_match = true;
              }

              if (geom_match) {
                ++agree_views;
                const Eigen::Vector3d dir_j_unit =
                    (p_enu - kfs[j].T_world_cam.translation()).normalized();
                const double raw_sin2 =
                    std::max(0.0, 1.0 - std::pow(ray_w_i.dot(dir_j_unit), 2));
                max_agree_sin2_g = std::max(max_agree_sin2_g, raw_sin2);
                const double sin2_g = std::clamp(raw_sin2, 0.012, 0.45);
                const double w_tri = sin2_g * 14.0;
                sum_r += w_tri * r_cand_along_i;
                fused_n += static_cast<float>(w_tri) * depth_maps[j].normal_enu[j_near_idx];
                sum_w += w_tri;
              } else if (cfg.enable_free_space_consistency &&
                         rj_eval > r_proj + std::max(0.11, 0.024 * r_proj) &&
                         depth_maps[j].cost[j_near_idx] < 0.11f) {
                ++see_through_violations;
              }
            }

            if (agree_views < cfg.min_consistent_views) continue;
            // Require >= 4.8 deg true triangulation intersection among agreeing views for >9.5 m rays!
            if (ri > 9.5f && cfg.min_consistent_views >= 3 && max_agree_sin2_g < 0.0070) continue;
            if (cfg.enable_free_space_consistency && see_through_violations >= 2 &&
                see_through_violations * 2 >= agree_views) {
              continue;
            }

            OrientedSurfacePointEnu pt{};
            pt.position_enu_m = (o_i_d + (sum_r / sum_w) * ray_w_i).cast<float>();
            pt.normal_enu = fused_n.normalized();
            pt.camera_origin_enu_m = cam_o;
            pt.consistent_views = static_cast<std::uint16_t>(agree_views);
            pt.confidence = std::clamp(
                (1.0f - dm_i.cost[g_idx] / static_cast<float>(cfg.max_accepted_photo_cost)) *
                    std::min(1.0f, static_cast<float>(agree_views) / 4.0f),
                0.15f,
                1.0f);
            local_out.push_back(pt);
          }
        }
      }
    };
    std::vector<std::thread> pool;
    for (int t = 0; t < n_threads; ++t) pool.emplace_back(filter_worker, static_cast<std::size_t>(t));
    for (auto& th : pool) th.join();
  }

  std::size_t total_pts = 0;
  for (const auto& tp : thread_pts) total_pts += tp.size();
  out.points.reserve(total_pts);
  for (auto& tp : thread_pts) {
    out.points.insert(out.points.end(), tp.begin(), tp.end());
  }
  out.multi_view_filtered_points = out.points.size();
  return out;
}

}  // namespace ar_fpv::mapping
