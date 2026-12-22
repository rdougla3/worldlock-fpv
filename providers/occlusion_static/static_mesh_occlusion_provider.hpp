#pragma once

#include <cstddef>

#include "ar_fpv/occlusion_provider.hpp"

namespace ar_fpv {

// Tier 1 Static Terrain Mesh Occlusion Provider (Source of Truth Section 6.3):
// Applies the ~1.0 m Launch Pad / Calibration Board exclusion mask around local ENU (0, 0) and
// prepares triangle geometry for depth-only (colorWriteMask = 0) 4-face multiview rasterization.
class StaticMeshOcclusionProvider final : public IOcclusionProvider {
 public:
  explicit StaticMeshOcclusionProvider(float pad_exclusion_radius_m = 1.0f) noexcept
      : pad_exclusion_radius_m_(pad_exclusion_radius_m) {}

  bool load_static_mesh(const StaticTerrainMesh& mesh) override;

  void record_multiview_depth(
      std::uint64_t vk_command_buffer,
      const Sophus::SE3d& T_world_cam,
      const std::array<Eigen::Matrix4f, PyramidMultiviewConfig::kFaceCount>& view_proj_matrices)
      override;

  [[nodiscard]] std::size_t active_triangle_count() const noexcept {
    return filtered_mesh_.indices.size() / 3u;
  }

 private:
  float pad_exclusion_radius_m_ = 1.0f;
  StaticTerrainMesh filtered_mesh_{};
};

}  // namespace ar_fpv
