#include "minimal_test.hpp"

#include <cstdio>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "drm_lease_presenter.hpp"
#include "kannala_brandt.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace {

// Exact analytical Möller-Trumbore ray-triangle intersection in local ENU for ground-truth IoU check
bool ray_intersects_triangle(
    const Eigen::Vector3d& orig,
    const Eigen::Vector3d& dir,
    const Eigen::Vector3d& v0,
    const Eigen::Vector3d& v1,
    const Eigen::Vector3d& v2,
    double& out_t) {
  const Eigen::Vector3d e1 = v1 - v0;
  const Eigen::Vector3d e2 = v2 - v0;
  const Eigen::Vector3d h = dir.cross(e2);
  const double a = e1.dot(h);
  if (std::fabs(a) < 1e-9) {
    return false;
  }
  const double f = 1.0 / a;
  const Eigen::Vector3d s = orig - v0;
  const double u = f * s.dot(h);
  if (u < 0.0 || u > 1.0) {
    return false;
  }
  const Eigen::Vector3d q = s.cross(e1);
  const double v = f * dir.dot(q);
  if (v < 0.0 || u + v > 1.0) {
    return false;
  }
  const double t = f * e2.dot(q);
  if (t > 0.15) {
    out_t = t;
    return true;
  }
  return false;
}

}  // namespace

AR_FPV_TEST(VulkanMultiviewGpuCurvedCoarseTriangleOcclusionAndTiming) {
  // Audit DRM async page-flip support on /dev/dri/card1 (nvidia-drm modeset=Y)
  const auto drm_audit = ar_fpv::DrmLeasePresenter::probe_drm_async_flip("/dev/dri/card1");
  std::printf(
      "  [DRM Audit] /dev/dri/card1 opened=%d, DRM_CAP_ASYNC_PAGE_FLIP=%d\n",
      drm_audit.device_opened ? 1 : 0,
      drm_audit.async_page_flip_supported ? 1 : 0);

  ar_fpv::KannalaBrandtIntrinsics intr{};
  intr.width = 1280;
  intr.height = 720;
  intr.fx = 550.0;
  intr.fy = 550.0;
  intr.cx = 640.0;
  intr.cy = 360.0;
  intr.k = {-0.02, 0.003, 0.0, 0.0};
  intr.max_fov_deg = 140.0;

  ar_fpv::PyramidMultiviewConfig pyr{};
  pyr.face_resolution = 1024;
  pyr.tilt_tan = 0.70f;
  pyr.face_fov_deg = 92.0f;

  ar_fpv::VulkanMultiviewPipeline pipeline;
  AR_EXPECT_TRUE(pipeline.initialize(intr, pyr));

  // Camera at (0, 0, 2.0) looking East (+X_ENU): +Z_RDF = +X_ENU, +X_RDF = -Y_ENU, +Y_RDF = -Z_ENU
  Eigen::Matrix3d R_enu_rdf = Eigen::Matrix3d::Zero();
  R_enu_rdf(1, 0) = -1.0;
  R_enu_rdf(2, 1) = -1.0;
  R_enu_rdf(0, 2) = +1.0;
  const Sophus::SE3d T_world_cam(Eigen::Quaterniond(R_enu_rdf), Eigen::Vector3d(0.0, 0.0, 2.0));

  // Single giant coarse occlusion triangle (e.g., decimated building/wall edge spanning 120 deg FOV
  // right across the 4-way pyramid seam at X = 6.0 m!)
  const std::vector<Eigen::Vector3f> occ_tris = {
      {6.0f, -8.0f, -2.0f},
      {6.0f, +0.4f, -2.0f},
      {6.0f, +0.4f, +7.0f},
  };

  // Bright cyan virtual AR gate quad behind the obstacle at X = 12.0 m (spanning Y in [-5, +5])
  const Eigen::Vector4f cyan(0.0f, 1.0f, 1.0f, 1.0f);
  const std::vector<ar_fpv::ColoredVertexEnu> ar_tris = {
      {{12.0f, -5.0f, -1.0f}, cyan}, {{12.0f, +5.0f, -1.0f}, cyan}, {{12.0f, +5.0f, +5.0f}, cyan},
      {{12.0f, -5.0f, -1.0f}, cyan}, {{12.0f, +5.0f, +5.0f}, cyan}, {{12.0f, -5.0f, +5.0f}, cyan},
  };

  // Dark gray raw video background (R=30, G=30, B=30, A=255)
  std::vector<std::uint8_t> raw_bg(intr.width * intr.height * 4u, 30u);
  for (std::size_t i = 3; i < raw_bg.size(); i += 4) {
    raw_bg[i] = 255u;
  }

  std::vector<std::uint8_t> out_rgba;
  ar_fpv::VulkanRenderMetrics metrics{};
  // Warmup pass + timed pass
  AR_EXPECT_TRUE(pipeline.render_and_readback_rgba8(
      T_world_cam, raw_bg, occ_tris, ar_tris, 1.0f, out_rgba, nullptr));
  AR_EXPECT_TRUE(pipeline.render_and_readback_rgba8(
      T_world_cam, raw_bg, occ_tris, ar_tris, 1.0f, out_rgba, &metrics));

  std::printf(
      "  [Vulkan GPU] %s | Multiview=%.3f ms | Ray-LUT=%.3f ms | Total=%.3f ms (budget < 1.0 ms)\n",
      metrics.gpu_name.c_str(),
      metrics.multiview_pass_gpu_ms,
      metrics.ray_lut_composite_gpu_ms,
      metrics.total_gpu_ms);
  AR_EXPECT_TRUE(metrics.total_gpu_ms < 1.0);

  // Grade GPU composited gate mask against exact analytical curved fisheye ray-triangle occlusion!
  std::size_t intersection = 0;
  std::size_t union_cnt = 0;
  for (std::uint32_t y = 0; y < intr.height; y += 2) {
    for (std::uint32_t x = 0; x < intr.width; x += 2) {
      const std::size_t idx = (static_cast<std::size_t>(y) * intr.width + x) * 4u;
      const bool gpu_ar_visible = (out_rgba[idx + 1] > 100u && out_rgba[idx + 2] > 100u);

      const Eigen::Vector3d d_rdf =
          ar_fpv::unproject_pixel_to_unit_ray_rdf(intr, x + 0.5, y + 0.5);
      const Eigen::Vector3d d_enu = T_world_cam.so3() * d_rdf;
      const Eigen::Vector3d o_enu = T_world_cam.translation();

      double t_ar = 0.0;
      const bool hit_ar1 = ray_intersects_triangle(
          o_enu, d_enu,
          ar_tris[0].pos_enu_m.cast<double>(),
          ar_tris[1].pos_enu_m.cast<double>(),
          ar_tris[2].pos_enu_m.cast<double>(), t_ar);
      const bool hit_ar2 = !hit_ar1 && ray_intersects_triangle(
          o_enu, d_enu,
          ar_tris[3].pos_enu_m.cast<double>(),
          ar_tris[4].pos_enu_m.cast<double>(),
          ar_tris[5].pos_enu_m.cast<double>(), t_ar);

      double t_occ = 1e9;
      const bool hit_occ = ray_intersects_triangle(
          o_enu, d_enu,
          occ_tris[0].cast<double>(),
          occ_tris[1].cast<double>(),
          occ_tris[2].cast<double>(), t_occ);

      const bool gt_ar_visible = (hit_ar1 || hit_ar2) && !(hit_occ && t_occ < t_ar);
      if (gpu_ar_visible && gt_ar_visible) {
        ++intersection;
      }
      if (gpu_ar_visible || gt_ar_visible) {
        ++union_cnt;
      }
    }
  }

  const double iou = (union_cnt > 0) ? static_cast<double>(intersection) / union_cnt : 0.0;
  std::printf("  [Occlusion Grader] Coarse-triangle fisheye mask IoU = %.5f (budget > 0.95)\n", iou);
  AR_EXPECT_TRUE(iou > 0.98);
}

int main() { return ar_fpv::testing::run_all(); }
