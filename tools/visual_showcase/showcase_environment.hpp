#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"

namespace ar_fpv::visual_showcase {

enum class ShowcaseLightingMode : std::uint8_t {
  kStandardOutdoor = 0,
  kBrightDaylightGlare = 1,
  kTwilightHangar = 2,
};

struct PhysicalQuadInFeed {
  Eigen::Vector3d pos_enu_m = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q_body_enu = Eigen::Quaterniond::Identity();
  bool has_cob_beacon = true;
  Eigen::Vector3f cob_rgb{0.96f, 0.14f, 0.72f};
};

struct AabbObstacle {
  Eigen::Vector3f bmin = Eigen::Vector3f::Zero();
  Eigen::Vector3f bmax = Eigen::Vector3f::Zero();
  Eigen::Vector3f albedo_rgb{0.5f, 0.52f, 0.55f};
  bool is_foliage = false;
};

// Fast 3D physical compound arena producing synchronized `.glb`-equivalent depth-occlusion
// triangles AND ray-cast Kannala-Brandt fisheye camera footage across daylight/glare/twilight.
class ShowcasePhysicalArena {
 public:
  explicit ShowcasePhysicalArena(const KannalaBrandtIntrinsics& intr);

  [[nodiscard]] const std::vector<Eigen::Vector3f>& occlusion_triangles_enu() const noexcept {
    return occ_tris_enu_;
  }

  void render_fisheye_camera_feed_rgba8(
      const Sophus::SE3d& T_world_cam,
      ShowcaseLightingMode lighting,
      std::span<const PhysicalQuadInFeed> physical_peers,
      std::vector<std::uint8_t>& out_rgba8) const;

 private:
  KannalaBrandtIntrinsics intr_{};
  std::vector<Eigen::Vector3f> precomputed_cam_rays_rdf_;
  std::vector<AabbObstacle> boxes_;
  std::vector<Eigen::Vector3f> occ_tris_enu_;
};

// Self-contained zero-dependency lossless PNG writer (RFC 2083 + RFC 1950 stored DEFLATE + CRC32/Adler32).
bool write_rgba8_png(
    const std::string& path,
    std::uint32_t width,
    std::uint32_t height,
    std::span<const std::uint8_t> rgba8);

// Stitches a 2x2 comparison contact sheet from four equal-sized RGBA8 frames.
std::vector<std::uint8_t> compose_2x2_grid_rgba8(
    std::uint32_t panel_w,
    std::uint32_t panel_h,
    const std::vector<std::uint8_t>& tl,
    const std::vector<std::uint8_t>& tr,
    const std::vector<std::uint8_t>& bl,
    const std::vector<std::uint8_t>& br);

// Optional real captured Isaac Sim RTX fisheye keyframe loader.
struct RealRtxKeyframe {
  Sophus::SE3d T_world_cam{};
  std::uint64_t t_exp_mid_us = 0;
  std::vector<std::uint8_t> rgba8;
};

bool load_real_rtx_keyframe(
    const std::string& capture_dir,
    int keyframe_index,
    KannalaBrandtIntrinsics* out_intr,
    RealRtxKeyframe* out_kf);

}  // namespace ar_fpv::visual_showcase
