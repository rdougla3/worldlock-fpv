#include "kannala_brandt.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ar_fpv {
namespace {

constexpr double kPi = std::numbers::pi;

inline double eval_kb4_theta_d(double theta, const std::array<double, 4>& k) noexcept {
  const double t2 = theta * theta;
  const double t4 = t2 * t2;
  const double t6 = t4 * t2;
  const double t8 = t4 * t4;
  return theta * (1.0 + k[0] * t2 + k[1] * t4 + k[2] * t6 + k[3] * t8);
}

inline double eval_kb4_dtheta_d(double theta, const std::array<double, 4>& k) noexcept {
  const double t2 = theta * theta;
  const double t4 = t2 * t2;
  const double t6 = t4 * t2;
  const double t8 = t4 * t4;
  return 1.0 + 3.0 * k[0] * t2 + 5.0 * k[1] * t4 + 7.0 * k[2] * t6 + 9.0 * k[3] * t8;
}

}  // namespace

std::optional<Eigen::Vector2d> project_rdf_to_pixel(
    const KannalaBrandtIntrinsics& intr,
    const Eigen::Vector3d& p_cam_rdf) noexcept {
  const double norm = p_cam_rdf.norm();
  if (norm < 1e-12) {
    return std::nullopt;
  }
  const double r_xy = std::hypot(p_cam_rdf.x(), p_cam_rdf.y());
  const double theta = std::atan2(r_xy, p_cam_rdf.z());
  const double max_theta = 0.5 * (intr.max_fov_deg * kPi / 180.0);
  if (theta > max_theta * 1.15 || p_cam_rdf.z() <= 0.0) {
    // Guard extreme rear hemisphere rays for standard < 180 deg FPV lenses
    if (theta > 0.5 * kPi) {
      return std::nullopt;
    }
  }
  if (r_xy < 1e-12) {
    return Eigen::Vector2d(intr.cx, intr.cy);
  }
  const double theta_d = eval_kb4_theta_d(theta, intr.k);
  const double scale = theta_d / r_xy;
  return Eigen::Vector2d(
      intr.fx * (p_cam_rdf.x() * scale) + intr.cx,
      intr.fy * (p_cam_rdf.y() * scale) + intr.cy);
}

Eigen::Vector3d unproject_pixel_to_unit_ray_rdf(
    const KannalaBrandtIntrinsics& intr,
    double u_px,
    double v_px) noexcept {
  const double mx = (u_px - intr.cx) / intr.fx;
  const double my = (v_px - intr.cy) / intr.fy;
  const double theta_d = std::hypot(mx, my);
  if (theta_d < 1e-12) {
    return Eigen::Vector3d(0.0, 0.0, 1.0);
  }

  // Newton-Raphson inversion of theta_d(theta)
  double theta = std::min(theta_d, 0.499 * kPi);
  for (int iter = 0; iter < 7; ++iter) {
    const double f = eval_kb4_theta_d(theta, intr.k) - theta_d;
    const double df = eval_kb4_dtheta_d(theta, intr.k);
    if (std::fabs(df) < 1e-9) {
      break;
    }
    theta = std::clamp(theta - f / df, 0.0, 0.4999 * kPi);
    if (std::fabs(f) < 1e-13) {
      break;
    }
  }

  const double sin_t = std::sin(theta);
  const double cos_t = std::cos(theta);
  return Eigen::Vector3d(
      sin_t * (mx / theta_d),
      sin_t * (my / theta_d),
      cos_t).normalized();
}

std::vector<float> generate_ray_lut_rgba32f(const KannalaBrandtIntrinsics& intr) {
  const std::size_t total = static_cast<std::size_t>(intr.width) * intr.height * 4u;
  std::vector<float> lut(total, 0.0f);
  const double max_theta = 0.5 * (intr.max_fov_deg * kPi / 180.0);

  for (std::uint32_t y = 0; y < intr.height; ++y) {
    for (std::uint32_t x = 0; x < intr.width; ++x) {
      const Eigen::Vector3d d = unproject_pixel_to_unit_ray_rdf(
          intr, static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5);
      const double theta = std::acos(std::clamp(d.z(), -1.0, 1.0));
      const std::size_t idx = (static_cast<std::size_t>(y) * intr.width + x) * 4u;
      lut[idx + 0] = static_cast<float>(d.x());
      lut[idx + 1] = static_cast<float>(d.y());
      lut[idx + 2] = static_cast<float>(d.z());
      lut[idx + 3] = (theta <= max_theta * 1.15) ? 1.0f : 0.0f;
    }
  }
  return lut;
}

OmniverseFthetaConfig map_kb4_to_omniverse_ftheta(
    const KannalaBrandtIntrinsics& intr) noexcept {
  const double f_eq = 0.5 * (intr.fx + intr.fy);
  OmniverseFthetaConfig out{};
  out.width = intr.width;
  out.height = intr.height;
  out.optical_center_x = intr.cx;
  out.optical_center_y = intr.cy;
  out.max_fov_deg = intr.max_fov_deg;
  // c0, c2, c4 MUST be 0.0; odd terms scale by f_eq: r(theta) = f_eq*(theta + k1*theta^3 + k2*theta^5)
  out.coeffs = {
      0.0,
      f_eq,
      0.0,
      f_eq * intr.k[0],
      0.0,
      f_eq * intr.k[1]};
  return out;
}

std::array<Eigen::Matrix3f, PyramidMultiviewConfig::kFaceCount>
compute_pyramid_face_rotations_from_rdf(float tilt_tan) noexcept {
  // Quadrant signs: 0=(-X,-Y), 1=(+X,-Y), 2=(-X,+Y), 3=(+X,+Y)
  constexpr std::array<std::pair<float, float>, 4> kSigns = {{
      {-1.0f, -1.0f},
      {+1.0f, -1.0f},
      {-1.0f, +1.0f},
      {+1.0f, +1.0f},
  }};

  std::array<Eigen::Matrix3f, PyramidMultiviewConfig::kFaceCount> mats{};
  const Eigen::Vector3f down_rdf(0.0f, 1.0f, 0.0f);

  for (std::size_t k = 0; k < 4; ++k) {
    const Eigen::Vector3f f =
        Eigen::Vector3f(kSigns[k].first * tilt_tan, kSigns[k].second * tilt_tan, 1.0f).normalized();
    // In right-handed RDF (+X right, +Y down, +Z forward): down x forward = right
    const Eigen::Vector3f r = down_rdf.cross(f).normalized();
    const Eigen::Vector3f d = f.cross(r).normalized();

    Eigen::Matrix3f R_face_from_cam;
    R_face_from_cam.row(0) = r.transpose();
    R_face_from_cam.row(1) = d.transpose();
    R_face_from_cam.row(2) = f.transpose();
    mats[k] = R_face_from_cam;
  }
  return mats;
}

Eigen::Matrix4f compute_vulkan_perspective_rdf(
    float face_fov_deg,
    float z_near_m,
    float z_far_m) noexcept {
  const float half_rad = 0.5f * face_fov_deg * static_cast<float>(kPi / 180.0);
  const float inv_tan = 1.0f / std::tan(half_rad);

  // RDF (+X right, +Y down, +Z forward) matches Vulkan NDC (+X right, +Y down, Z in [0, 1]) 1:1.
  Eigen::Matrix4f P = Eigen::Matrix4f::Zero();
  P(0, 0) = inv_tan;
  P(1, 1) = inv_tan;
  P(2, 2) = z_far_m / (z_far_m - z_near_m);
  P(2, 3) = -(z_far_m * z_near_m) / (z_far_m - z_near_m);
  P(3, 2) = 1.0f;
  return P;
}

PyramidSampleCoords project_ray_to_pyramid_uv(
    const PyramidMultiviewConfig& cfg,
    const Eigen::Vector3f& unit_ray_rdf) noexcept {
  const Eigen::Vector3f d_cam = unit_ray_rdf.normalized();
  const std::uint32_t layer =
      (d_cam.y() >= 0.0f ? 2u : 0u) | (d_cam.x() >= 0.0f ? 1u : 0u);

  const auto R_faces = compute_pyramid_face_rotations_from_rdf(cfg.tilt_tan);
  const Eigen::Vector3f d_face = R_faces[layer] * d_cam;

  PyramidSampleCoords out{};
  out.layer = layer;
  out.cos_gamma = d_face.z();
  if (d_face.z() <= 1e-5f) {
    out.inside_frustum = false;
    return out;
  }

  const float tan_half = std::tan(0.5f * cfg.face_fov_deg * static_cast<float>(kPi / 180.0));
  const float ndc_x = (d_face.x() / d_face.z()) / tan_half;
  const float ndc_y = (d_face.y() / d_face.z()) / tan_half;

  out.u = 0.5f * (ndc_x + 1.0f);
  out.v = 0.5f * (ndc_y + 1.0f);
  out.inside_frustum = (std::fabs(ndc_x) <= 1.0f && std::fabs(ndc_y) <= 1.0f);
  return out;
}

float linearize_pyramid_euclidean_depth(
    float d_ndc,
    float cos_gamma,
    float z_near_m,
    float z_far_m) noexcept {
  const float denom = z_far_m - d_ndc * (z_far_m - z_near_m);
  if (denom <= 1e-6f || cos_gamma <= 1e-5f) {
    return z_far_m;
  }
  const float z_face = (z_near_m * z_far_m) / denom;
  return z_face / cos_gamma;
}

}  // namespace ar_fpv
