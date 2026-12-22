#pragma once

#include <array>
#include <cstdint>

namespace ar_fpv {

// Kalibr / OpenCV equidistant fisheye model (kb4):
//   theta = acos(d_z / ||d||)
//   theta_d = theta * (1 + k1*theta^2 + k2*theta^4 + k3*theta^6 + k4*theta^8)
//   u = fx * theta_d * (d_x / r_xy) + cx
//   v = fy * theta_d * (d_y / r_xy) + cy
struct KannalaBrandtIntrinsics {
  std::uint16_t intrinsics_id = 0;
  std::uint32_t width = 1280;
  std::uint32_t height = 720;
  double fx = 611.15;
  double fy = 611.15;
  double cx = 640.0;
  double cy = 360.0;
  std::array<double, 4> k{0.0, 0.0, 0.0, 0.0};
  double max_fov_deg = 140.0;
};

// Omniverse RTX ftheta radial polynomial (consecutive powers of theta in radians):
//   r_px(theta) = c0 + c1*theta + c2*theta^2 + c3*theta^3 + c4*theta^4 (+ higher odd terms if supported)
// Note (Source of Truth Section 8): Kalibr kb4 uses odd powers (theta, theta^3, theta^5, ...).
// Even powers (c0, c2, c4) MUST be zeroed when mapping kb4 -> Omniverse ftheta.
struct OmniverseFthetaConfig {
  std::uint32_t width = 1280;
  std::uint32_t height = 720;
  double optical_center_x = 640.0;
  double optical_center_y = 360.0;
  double max_fov_deg = 140.0;
  // c[i] multiplies theta^i for i = 0..5 (supports c1 = f_eq, c3 = f_eq*k1, c5 = f_eq*k2).
  std::array<double, 6> coeffs{0.0, 611.15, 0.0, 0.0, 0.0, 0.0};
};

}  // namespace ar_fpv
