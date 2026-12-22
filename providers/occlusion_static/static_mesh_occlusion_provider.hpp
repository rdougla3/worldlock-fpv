#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "ar_fpv/occlusion_provider.hpp"

namespace ar_fpv {

// Tier 1 Static Terrain Mesh Occlusion Provider (Source of Truth Section 6.3):
// Loads adaptive error-bounded binary glTF 2.0 (.glb) arena meshes in local ENU meters, applies
// the ~1.0 m Launch Pad / Calibration Board exclusion mask around local ENU (0, 0), and exposes
// contiguous triangle vertices for depth-only (colorWriteMask = 0) 4-face multiview rasterization.
class StaticMeshOcclusionProvider final : public IOcclusionProvider {
 public:
  explicit StaticMeshOcclusionProvider(float pad_exclusion_radius_m = 1.0f) noexcept
      : pad_exclusion_radius_m_(pad_exclusion_radius_m) {}

  bool load_static_mesh(const StaticTerrainMesh& mesh) override;

  // Loads a binary glTF 2.0 (.glb) or ASCII glTF (.gltf) static arena mesh, flattening node
  // transforms into canonical local ENU meters and applying the pad exclusion mask.
  bool load_from_glb_file(const std::string& glb_path, std::string* out_error = nullptr);

  void record_multiview_depth(
      std::uint64_t vk_command_buffer,
      const Sophus::SE3d& T_world_cam,
      const std::array<Eigen::Matrix4f, PyramidMultiviewConfig::kFaceCount>& view_proj_matrices)
      override;

  [[nodiscard]] std::size_t active_triangle_count() const noexcept {
    return filtered_mesh_.indices.size() / 3u;
  }

  [[nodiscard]] std::size_t excluded_pad_triangle_count() const noexcept {
    return excluded_pad_triangles_;
  }

  [[nodiscard]] const StaticTerrainMesh& filtered_mesh() const noexcept {
    return filtered_mesh_;
  }

  // Flat 3*N vertex list ready for VulkanMultiviewPipeline::render_zero_copy_nv12 / rgba8.
  [[nodiscard]] const std::vector<Eigen::Vector3f>& expanded_triangles_enu() const noexcept {
    return expanded_triangles_enu_;
  }

 private:
  float pad_exclusion_radius_m_ = 1.0f;
  std::size_t excluded_pad_triangles_ = 0;
  StaticTerrainMesh filtered_mesh_{};
  std::vector<Eigen::Vector3f> expanded_triangles_enu_;
};

}  // namespace ar_fpv
