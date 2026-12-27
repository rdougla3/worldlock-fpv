#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"

namespace ar_fpv::mapping {

enum class PhotometricCostMode {
  kZnccPlusCensus = 0,  // Illumination-invariant ZNCC + Ternary Census (cloud-shadow immune)
  kRawSad = 1,          // Counterfactual CF-M2 baseline: raw |I_a - I_b| photometric difference
};

struct CapturedMappingKeyframe {
  std::uint64_t frame_id = 0;
  std::uint64_t t_exp_mid_us = 0;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::vector<std::uint8_t> rgb_u8;  // Interleaved RGB8 (size = width * height * 3)

  // No-cheat airborne RTK-Fixed + IMU prior pose (T_{world_ENU <- cam_RDF})
  Sophus::SE3d T_world_cam_prior{};
  float pos_std_m = 0.016f;
  float att_std_rad = 0.0022f;
};

struct OrientedSurfacePointEnu {
  Eigen::Vector3f position_enu_m = Eigen::Vector3f::Zero();
  Eigen::Vector3f normal_enu = Eigen::Vector3f::UnitZ();
  Eigen::Vector3f camera_origin_enu_m = Eigen::Vector3f::Zero();
  float confidence = 1.0f;
  std::uint16_t consistent_views = 0;
  bool likely_specular_neighbor = false;
};

// Canonical sensor-agnostic seam between Frontend A (Single-Camera RTK-SfM/MVS today, or future
// Tier B2 stereo / Phase M4 handheld LiDAR) and Backend B (Ground + 3D TSDF + QEM .glb Mesher).
struct OrientedPointCloudEnu {
  std::vector<OrientedSurfacePointEnu> points;
  std::vector<Sophus::SE3d> refined_keyframe_poses_world_cam;

  // Diagnostic telemetry
  std::size_t input_keyframes = 0;
  std::size_t bundle_tracks_used = 0;
  double bundle_initial_reproj_rms_px = 0.0;
  double bundle_refined_reproj_rms_px = 0.0;
  std::size_t raw_stereo_candidates = 0;
  std::size_t specular_rejected_samples = 0;
  std::size_t multi_view_filtered_points = 0;
};

struct RtkFisheyeSfmConfig {
  // Epipolar feature-track pose bundle refinement (anchored by RTK covariance prior)
  bool enable_pose_bundle_refinement = true;
  int bundle_iterations = 5;

  // Dense multi-view fisheye plane/ray-depth sweep stereo parameters
  int stereo_pixel_stride = 3;        // 1 ray per 3x3 px (100% watertight TSDF surface coverage!)
  int max_neighbor_views = 7;         // High-covisibility short + medium + cross-pass neighbors
  int top_m_views_to_aggregate = 3;   // Occlusion/glare-robust best-M view selection
  int num_depth_hypotheses = 312;     // 3-stage inverse-depth coarse(156)->med(1/4)->fine(1/16)!
  double min_depth_m = 1.15;          // Captures 1.25 m near-perimeter tree crowns & roof domes!
  double max_depth_m = 21.8;          // Full courtyard/ceiling reach with < 1.8 cm fine step @ 15 m!
  double min_parallax_deg = 2.2;
  double max_parallax_deg = 28.0;

  PhotometricCostMode cost_mode = PhotometricCostMode::kZnccPlusCensus;
  double max_accepted_photo_cost = 0.150; // Equivalent to ZNCC >= ~0.74 + Census match
  double min_second_peak_margin = 0.018;  // Rejects flat linear-gradient multi-peak ambiguity
  double min_patch_luma_std = 0.36;       // Captures dark ndotl=0, hemi=0.32 overhang ceilings & shaded concrete!

  // Specular & multi-view geometric consistency gates
  bool enable_specular_glare_rejection = true;  // Counterfactual CF-M3 toggle
  bool enable_free_space_consistency = true;    // Counterfactual CF-M3/M5 ghost carving toggle
  int min_consistent_views = 3;
  double depth_consistency_rel_tol = 0.011;     // 1.1% bilinear depth agreement (~1.1 cm @ 10 m)
  double min_normal_cos_agreement = 0.52;

  // Multi-threading (0 = hardware_concurrency)
  int num_threads = 0;
};

class RtkFisheyeSfmFrontend {
 public:
  [[nodiscard]] static OrientedPointCloudEnu reconstruct_point_cloud(
      const std::vector<CapturedMappingKeyframe>& keyframes,
      const KannalaBrandtIntrinsics& intr,
      const RtkFisheyeSfmConfig& cfg = RtkFisheyeSfmConfig{});
};

}  // namespace ar_fpv::mapping
