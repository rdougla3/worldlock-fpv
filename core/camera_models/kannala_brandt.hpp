#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/occlusion_provider.hpp"

namespace ar_fpv {

struct PyramidSampleCoords {
  std::uint32_t layer = 0;  // 0..3 in 2x2 tilted-frustum pyramid
  float u = 0.5f;           // [0, 1] normalized texture coordinate inside face
  float v = 0.5f;           // [0, 1] normalized texture coordinate inside face
  float cos_gamma = 1.0f;   // dot(face_forward_rdf, unit_ray_rdf) for Euclidean depth recovery
  bool inside_frustum = false;
};

// Forward projection: 3D point in canonical cam (RDF, +Z forward) -> fisheye pixel (u, v).
[[nodiscard]] std::optional<Eigen::Vector2d> project_rdf_to_pixel(
    const KannalaBrandtIntrinsics& intr,
    const Eigen::Vector3d& p_cam_rdf) noexcept;

// Inverse projection: fisheye pixel (u, v) -> 3D unit ray in canonical cam (RDF).
[[nodiscard]] Eigen::Vector3d unproject_pixel_to_unit_ray_rdf(
    const KannalaBrandtIntrinsics& intr,
    double u_px,
    double v_px) noexcept;

// Precomputes the W x H x 4 RGBA32F unit-ray LUT texture (d_x, d_y, d_z, valid_mask)
// uploaded once to Vulkan for the < 0.15 ms fullscreen ray-LUT composite pass.
[[nodiscard]] std::vector<float> generate_ray_lut_rgba32f(
    const KannalaBrandtIntrinsics& intr);

// Maps Kalibr/OpenCV kb4 odd-power coefficients into Omniverse RTX ftheta consecutive powers
// (zeroing even powers c0 = c2 = c4 = 0 per Source of Truth Section 8).
[[nodiscard]] OmniverseFthetaConfig map_kb4_to_omniverse_ftheta(
    const KannalaBrandtIntrinsics& intr) noexcept;

// Returns R_{face,k <- cam_rdf} (SO(3), det = +1) for the 4-face 2x2 tilted-frustum pyramid.
[[nodiscard]] std::array<Eigen::Matrix3f, PyramidMultiviewConfig::kFaceCount>
compute_pyramid_face_rotations_from_rdf(float tilt_tan) noexcept;

// Standard Vulkan [0, 1] depth perspective projection matrix for a symmetric RDF face frustum.
[[nodiscard]] Eigen::Matrix4f compute_vulkan_perspective_rdf(
    float face_fov_deg,
    float z_near_m,
    float z_far_m) noexcept;

// Maps a canonical cam (RDF) unit ray into its owning 2x2 tilted-pyramid layer and (u, v) UV.
[[nodiscard]] PyramidSampleCoords project_ray_to_pyramid_uv(
    const PyramidMultiviewConfig& cfg,
    const Eigen::Vector3f& unit_ray_rdf) noexcept;

// Linearizes hardware D32_SFLOAT depth d_ndc in [0, 1] from pyramid face k into exact metric
// Euclidean ray distance r = ||p_cam||_2 so depth feathering and stereo merging are seam-free.
[[nodiscard]] float linearize_pyramid_euclidean_depth(
    float d_ndc,
    float cos_gamma,
    float z_near_m,
    float z_far_m) noexcept;

}  // namespace ar_fpv
