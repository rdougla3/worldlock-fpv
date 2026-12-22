#include "static_mesh_occlusion_provider.hpp"

namespace ar_fpv {

bool StaticMeshOcclusionProvider::load_static_mesh(const StaticTerrainMesh& mesh) {
  if (mesh.indices.size() % 3u != 0u) {
    return false;
  }
  filtered_mesh_.vertices_enu_m = mesh.vertices_enu_m;
  filtered_mesh_.indices.clear();
  filtered_mesh_.indices.reserve(mesh.indices.size());

  const float r2_min = pad_exclusion_radius_m_ * pad_exclusion_radius_m_;
  for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
    const std::uint32_t i0 = mesh.indices[i + 0];
    const std::uint32_t i1 = mesh.indices[i + 1];
    const std::uint32_t i2 = mesh.indices[i + 2];
    if (i0 >= mesh.vertices_enu_m.size() ||
        i1 >= mesh.vertices_enu_m.size() ||
        i2 >= mesh.vertices_enu_m.size()) {
      return false;
    }
    const Eigen::Vector3f centroid =
        (mesh.vertices_enu_m[i0] + mesh.vertices_enu_m[i1] + mesh.vertices_enu_m[i2]) / 3.0f;
    const float horiz_r2 = centroid.x() * centroid.x() + centroid.y() * centroid.y();
    // Exclude triangles inside ~1 m radius of Takeoff Pad (0,0,0) to prevent self-occluding pad checks
    if (horiz_r2 < r2_min) {
      continue;
    }
    filtered_mesh_.indices.push_back(i0);
    filtered_mesh_.indices.push_back(i1);
    filtered_mesh_.indices.push_back(i2);
  }
  return true;
}

void StaticMeshOcclusionProvider::record_multiview_depth(
    std::uint64_t vk_command_buffer,
    const Sophus::SE3d& T_world_cam,
    const std::array<Eigen::Matrix4f, PyramidMultiviewConfig::kFaceCount>& view_proj_matrices) {
  (void)vk_command_buffer;
  (void)T_world_cam;
  (void)view_proj_matrices;
}

}  // namespace ar_fpv
