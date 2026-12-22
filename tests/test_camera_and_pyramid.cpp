#include "minimal_test.hpp"

#include "ar_fpv/coordinate_frames.hpp"
#include "kannala_brandt.hpp"
#include "pad_calibrator.hpp"
#include "static_mesh_occlusion_provider.hpp"

AR_FPV_TEST(KannalaBrandtInvertibilityAndOmniverseFthetaParity) {
  ar_fpv::KannalaBrandtIntrinsics intr{};
  intr.width = 1920;
  intr.height = 1080;
  intr.fx = 820.0;
  intr.fy = 820.0;
  intr.cx = 960.0;
  intr.cy = 540.0;
  intr.k = {-0.021, 0.0042, -0.0005, 0.0};
  intr.max_fov_deg = 145.0;

  for (int y = 40; y < 1080; y += 130) {
    for (int x = 40; x < 1920; x += 170) {
      const Eigen::Vector3d ray = ar_fpv::unproject_pixel_to_unit_ray_rdf(intr, x, y);
      const auto px = ar_fpv::project_rdf_to_pixel(intr, ray * 15.0);
      AR_EXPECT_TRUE(px.has_value());
      AR_EXPECT_NEAR(px->x(), x, 1e-6);
      AR_EXPECT_NEAR(px->y(), y, 1e-6);
    }
  }

  // Verify Omniverse RTX ftheta zeroes even powers (c0, c2, c4)
  const auto ftheta = ar_fpv::map_kb4_to_omniverse_ftheta(intr);
  AR_EXPECT_NEAR(ftheta.coeffs[0], 0.0, 1e-12);
  AR_EXPECT_NEAR(ftheta.coeffs[1], 820.0, 1e-9);
  AR_EXPECT_NEAR(ftheta.coeffs[2], 0.0, 1e-12);
  AR_EXPECT_NEAR(ftheta.coeffs[3], 820.0 * intr.k[0], 1e-9);
  AR_EXPECT_NEAR(ftheta.coeffs[4], 0.0, 1e-12);
}

AR_FPV_TEST(FourFaceTiltedPyramidCovers145DegFisheyeAndLinearizesEuclideanDepth) {
  ar_fpv::KannalaBrandtIntrinsics intr{};
  intr.width = 1920;
  intr.height = 1440;  // Challenging 4:3 sensor @ 145 deg HFOV!
  intr.fx = 758.4;
  intr.fy = 758.4;
  intr.cx = 960.0;
  intr.cy = 720.0;
  intr.max_fov_deg = 145.0;

  ar_fpv::PyramidMultiviewConfig cfg{};
  cfg.tilt_tan = 0.70f;
  cfg.face_fov_deg = 92.0f;
  cfg.z_near_m = 0.15f;
  cfg.z_far_m = 500.0f;

  const Eigen::Matrix4f P =
      ar_fpv::compute_vulkan_perspective_rdf(cfg.face_fov_deg, cfg.z_near_m, cfg.z_far_m);
  const auto R_faces = ar_fpv::compute_pyramid_face_rotations_from_rdf(cfg.tilt_tan);

  for (int y = 0; y < 1440; y += 90) {
    for (int x = 0; x < 1920; x += 120) {
      const Eigen::Vector3f d_cam =
          ar_fpv::unproject_pixel_to_unit_ray_rdf(intr, x + 0.5, y + 0.5).cast<float>();
      const auto uv = ar_fpv::project_ray_to_pyramid_uv(cfg, d_cam);
      AR_EXPECT_TRUE(uv.inside_frustum);

      // Place a 3D point at exact Euclidean range r_true = 37.5 m along this ray (even on seams!)
      const float r_true = 37.5f;
      const Eigen::Vector3f p_face = R_faces[uv.layer] * (r_true * d_cam);
      const Eigen::Vector4f clip = P * Eigen::Vector4f(p_face.x(), p_face.y(), p_face.z(), 1.0f);
      const float d_ndc = clip.z() / clip.w();
      const float r_recovered = ar_fpv::linearize_pyramid_euclidean_depth(
          d_ndc, uv.cos_gamma, cfg.z_near_m, cfg.z_far_m);
      AR_EXPECT_NEAR(r_recovered, r_true, 1e-3);
    }
  }
}

AR_FPV_TEST(CoordinateAdaptersPadExclusionAndGroundSurveyedBoardLock) {
  AR_EXPECT_NEAR(ar_fpv::rotation_enu_from_ned().determinant(), 1.0, 1e-12);
  AR_EXPECT_NEAR(ar_fpv::rotation_flu_from_frd().determinant(), 1.0, 1e-12);
  AR_EXPECT_NEAR(ar_fpv::rotation_rdf_from_isaac_usd_cam().determinant(), 1.0, 1e-12);

  // Static mesh 1.0 m pad exclusion check
  ar_fpv::StaticTerrainMesh mesh{};
  mesh.vertices_enu_m = {
      {0.1f, 0.1f, 0.0f}, {0.3f, 0.1f, 0.0f}, {0.2f, 0.3f, 0.0f},    // Inside 1 m pad -> excluded
      {15.0f, 2.0f, 0.0f}, {15.5f, 2.0f, 0.0f}, {15.2f, 2.0f, 4.0f}  // Tree trunk @ 15 m -> kept
  };
  mesh.indices = {0, 1, 2, 3, 4, 5};
  ar_fpv::StaticMeshOcclusionProvider occ(1.0f);
  AR_EXPECT_TRUE(occ.load_static_mesh(mesh));
  AR_EXPECT_TRUE(occ.active_triangle_count() == 1u);

  // Ground-surveyed vertical AprilTag board facing due South (-Y_ENU) at +2.0 m North of pad:
  // Camera looking North (+Y_ENU): left pin is West (-1.0, 2.0, 0.5), right pin is East (+1.0, 2.0, 0.5)
  const auto T_enu_board = ar_fpv::PadCalibrator::compute_board_pose_in_enu(
      Eigen::Vector3d(-1.0, 2.0, 0.5),
      Eigen::Vector3d(+1.0, 2.0, 0.5),
      Eigen::Vector3d(0.0, 2.0, 0.5));
  AR_EXPECT_TRUE(T_enu_board.has_value());

  // Camera sits at ENU (0, 0, 0.12) facing straight at the board (2.0 m forward in cam +Z_RDF,
  // board center 0.38 m above camera -> -0.38 m in cam +Y_RDF down!)
  const Sophus::SE3d T_cam_board(Eigen::Quaterniond::Identity(), Eigen::Vector3d(0.0, -0.38, 2.0));
  const Sophus::SE3d T_enu_cam =
      ar_fpv::PadCalibrator::resolve_pad_camera_pose_enu(*T_enu_board, T_cam_board);
  AR_EXPECT_NEAR(T_enu_cam.translation().x(), 0.0, 1e-9);
  AR_EXPECT_NEAR(T_enu_cam.translation().y(), 0.0, 1e-9);
  AR_EXPECT_NEAR(T_enu_cam.translation().z(), 0.12, 1e-9);
}

int main() { return ar_fpv::testing::run_all(); }
