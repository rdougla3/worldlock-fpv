#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

namespace ar_fpv {

// Configuration of the 4-face 2x2 tilted-frustum VK_KHR_multiview pyramid (Source of Truth Sec 6.2).
// Layer mapping by RDF ray sign:
//   layer 0: (-X, -Y) Top-Left       layer 1: (+X, -Y) Top-Right
//   layer 2: (-X, +Y) Bottom-Left    layer 3: (+X, +Y) Bottom-Right
// With tilt_tan = 0.70 (~35 deg quadrant tilt) and face_fov_deg = 92.0 deg (1-2 deg seam overlap),
// all rays up to 145+ deg HFOV (160 deg DFOV) fall strictly inside their quadrant's frustum.
struct PyramidMultiviewConfig {
  static constexpr std::uint32_t kFaceCount = 4;
  std::uint32_t face_resolution = 1280;
  float tilt_tan = 0.70f;
  float face_fov_deg = 92.0f;
  float z_near_m = 0.15f;
  float z_far_m = 500.0f;
};

struct StaticTerrainMesh {
  // Vertex positions in local world ENU meters (centered at Launch Pad (0,0,0), ~1 m pad masked).
  std::vector<Eigen::Vector3f> vertices_enu_m;
  std::vector<std::uint32_t> indices;
};

class IOcclusionProvider {
 public:
  virtual ~IOcclusionProvider() = default;

  // Uploads or updates occlusion geometry (e.g., adaptive-decimated .glb/.ply static arena mesh).
  virtual bool load_static_mesh(const StaticTerrainMesh& mesh) = 0;

  // Records depth-only (colorWriteMask = 0) occlusion commands into an active Vulkan multiview
  // command buffer for camera pose T_world_cam (RDF -> ENU).
  virtual void record_multiview_depth(
      std::uint64_t vk_command_buffer,
      const Sophus::SE3d& T_world_cam,
      const std::array<Eigen::Matrix4f, PyramidMultiviewConfig::kFaceCount>& view_proj_matrices) = 0;
};

}  // namespace ar_fpv
