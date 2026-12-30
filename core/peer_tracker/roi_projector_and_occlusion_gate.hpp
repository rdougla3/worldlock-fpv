#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/occlusion_provider.hpp"
#include "ar_fpv/peer_drone_tracker.hpp"
#include "ar_fpv/pose_provider.hpp"

namespace ar_fpv {

// Lightweight flat AABB-BVH ray-occlusion accelerator over the static .glb arena mesh.
// Evaluates single-ray static terrain/tree line-of-sight in ~1-2 us so ROI CV skips immediately
// whenever a peer drone passes behind a physical tree trunk or building.
class StaticMeshRayOccluder {
 public:
  StaticMeshRayOccluder() = default;

  void build(const StaticTerrainMesh& mesh);
  void build_from_expanded_triangles(std::span<const Eigen::Vector3f> expanded_tris_enu);

  [[nodiscard]] bool empty() const noexcept { return tris_.empty(); }

  // Returns closest intersection distance t in [t_min_m, t_max_m] along unit ray `dir_enu`,
  // or `t_max_m + 1.0` if unobstructed.
  [[nodiscard]] double raycast_distance(
      const Eigen::Vector3d& origin_enu,
      const Eigen::Vector3d& unit_dir_enu,
      double t_min_m,
      double t_max_m) const noexcept;

 private:
  struct Tri {
    Eigen::Vector3f v0;
    Eigen::Vector3f e1;
    Eigen::Vector3f e2;
    Eigen::Vector3f centroid;
    Eigen::Vector3f bmin;
    Eigen::Vector3f bmax;
  };
  struct Node {
    Eigen::Vector3f bmin = Eigen::Vector3f::Zero();
    Eigen::Vector3f bmax = Eigen::Vector3f::Zero();
    int left = -1;       // < 0 => leaf
    int right = -1;
    int tri_begin = 0;
    int tri_count = 0;
  };

  int build_recursive(int begin, int end);

  std::vector<Tri> tris_;
  std::vector<Node> nodes_;
};

// Computes the uncertainty-gated pixel ROI for a peer drone at ego exposure midpoint t_exp_mid_us,
// and optionally checks static .glb mesh line-of-sight occlusion.
[[nodiscard]] RoiWindow compute_peer_roi_window(
    const KannalaBrandtIntrinsics& intr,
    const Sophus::SE3d& T_world_ego_cam,
    float ego_pos_std_m,
    float ego_att_std_rad,
    const StampedPoseState& peer_state,
    const PeerGraphicsConfig& cfg,
    const StaticMeshRayOccluder* optional_occluder = nullptr) noexcept;

// Shared pixel format conversion helpers matching Vulkan ITU-R BT.709 VkSamplerYcbcrConversion.
struct Bt709Ycbcr {
  float y = 0.0f;   // [0, 1]
  float cb = 0.0f;  // [-0.5, +0.5]
  float cr = 0.0f;  // [-0.5, +0.5]
  float r = 0.0f;   // [0, 1]
  float g = 0.0f;   // [0, 1]
  float b = 0.0f;   // [0, 1]
};

[[nodiscard]] Bt709Ycbcr sample_frame_bilinear_bt709(
    std::span<const std::uint8_t> frame_bytes,
    std::uint32_t width,
    std::uint32_t height,
    VideoPixelFormat format,
    float u_px,
    float v_px) noexcept;

}  // namespace ar_fpv
