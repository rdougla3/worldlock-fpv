#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "compound_arena_simulator.hpp"
#include "geofence_planner.hpp"
#include "mesh_accuracy_evaluator.hpp"
#include "mesh_reconstructor_decimator.hpp"
#include "rtk_fisheye_sfm.hpp"
#include "static_mesh_occlusion_provider.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace {

int g_failures = 0;

void check_cond(bool ok, const char* expr, int line) {
  if (!ok) {
    std::fprintf(stderr, "[FAIL] Line %d: %s\n", line, expr);
    ++g_failures;
  }
}

#define CHECK(expr) check_cond((expr), #expr, __LINE__)

void test_wgs84_geojson_roundtrip_and_nonconvex_geofence() {
  using namespace ar_fpv::mapping;

  Wgs84Datum pad{};
  pad.lat_deg = 30.267153;
  pad.lon_deg = -97.743061;
  pad.alt_ellipsoid_m = 165.4;

  // Verify sub-0.01 mm round-trip across < 10 km arena envelope
  const std::vector<Eigen::Vector3d> test_enu = {
      {0.0, 0.0, 0.0},
      {42.5, -18.2, 12.4},
      {-2450.0, 3180.0, 85.0},
  };
  for (const auto& p : test_enu) {
    const Eigen::Vector3d lla = local_enu_to_wgs84(pad, p);
    const Eigen::Vector3d p_back = wgs84_to_local_enu(pad, lla.x(), lla.y(), lla.z());
    CHECK((p_back - p).norm() < 1.0e-5);  // < 0.01 mm!
  }

  // Non-convex geofence with SW concave notch + virtual gate validation
  const auto gt = CompoundUrbanParkSimulator::build_ground_truth(false);
  CHECK(gt.geofence.is_valid());
  CHECK(gt.geofence.contains_xy(0.0, 0.0));
  // Point inside the concave exterior notch (x = 2.0, y = -12.0) MUST be outside!
  CHECK(!gt.geofence.contains_xy(2.0, -12.0));
  CHECK(gt.geofence.signed_distance_to_boundary_m(2.0, -12.0) < -3.0);
  // Point inside the SE lobe (x = 24.0, y = -12.0) MUST be inside!
  CHECK(gt.geofence.contains_xy(24.0, -12.0));

  const auto val_ok = gt.geofence.validate_entities(gt.virtual_gates);
  CHECK(val_ok.valid);
  CHECK(val_ok.out_of_bounds_entity_ids.empty());

  auto bad_gates = gt.virtual_gates;
  bad_gates.push_back({99, "race_gate", Eigen::Vector3d(2.0, -12.0, 2.0), 0.0, 1.5});
  const auto val_bad = gt.geofence.validate_entities(bad_gates);
  CHECK(!val_bad.valid);
  CHECK(val_bad.out_of_bounds_entity_ids.size() == 1u &&
        val_bad.out_of_bounds_entity_ids[0] == 99);
}

void test_end_to_end_single_cam_sfm_glb_and_vulkan_render() {
  using namespace ar_fpv::mapping;

  const auto gt = CompoundUrbanParkSimulator::build_ground_truth(false);
  MappingPlannerConfig pcfg{};
  const auto mission = MappingFlightPlanner::plan_mission(gt.geofence, pcfg);
  CHECK(mission.valid);
  CHECK(mission.geofence_violation_samples == 0u);
  CHECK(mission.velocity_outside_fov_samples == 0u);
  CHECK(mission.total_duration_s <= 480.0);
  CHECK(mission.peak_omega_deg_s <= 65.0);
  CHECK(mission.estimated_remaining_soc_pct >= 20.0);

  const auto keyframes = CompoundUrbanParkSimulator::capture_mapping_keyframes(gt, mission);
  CHECK(keyframes.size() == mission.keyframe_count);

  const auto cloud = RtkFisheyeSfmFrontend::reconstruct_point_cloud(keyframes, gt.intrinsics);
  CHECK(cloud.multi_view_filtered_points > 5000u);
  CHECK(cloud.bundle_refined_reproj_rms_px <= cloud.bundle_initial_reproj_rms_px + 0.05);

  const auto rec = ArenaMeshReconstructor::reconstruct_and_decimate(cloud, gt.geofence);
  CHECK(rec.valid);
  CHECK(rec.final_triangles >= 4000u && rec.final_triangles <= 250000u);

  const auto tmp_glb =
      (std::filesystem::temp_directory_path() / "test_scanned_compound_arena.glb").string();
  std::string err;
  CHECK(ArenaMeshReconstructor::export_enu_glb(tmp_glb, rec.mesh_enu, &gt.geofence, &err));

  ar_fpv::StaticMeshOcclusionProvider occ(1.0f);
  CHECK(occ.load_from_glb_file(tmp_glb, &err));
  CHECK(occ.active_triangle_count() == rec.final_triangles);

  const auto eval = MeshAccuracyEvaluator::evaluate_against_compound_gt(occ.filtered_mesh(), gt);
  MeshAccuracyEvaluator::print_scorecard(eval);
  CHECK(eval.passes_all_gates);

  // Verify real hardware Vulkan 4-face multiview rendering with the scanned .glb!
  ar_fpv::VulkanMultiviewPipeline vk_pipe;
  ar_fpv::PyramidMultiviewConfig pyr_cfg{};
  if (vk_pipe.initialize(gt.intrinsics, pyr_cfg)) {
    std::vector<std::uint8_t> dummy_bg(
        static_cast<std::size_t>(gt.intrinsics.width * gt.intrinsics.height * 4u), 90u);
    std::vector<ar_fpv::ColoredVertexEnu> gate_tris;
    // Place a virtual gate quad behind the scanned hangar at x = 34.5, y = -4.5, z = 2.4
    const ar_fpv::ColoredVertexEnu v0{Eigen::Vector3f(34.5f, -5.5f, 1.4f), Eigen::Vector4f(0.1f, 1.0f, 0.4f, 1.0f)};
    const ar_fpv::ColoredVertexEnu v1{Eigen::Vector3f(34.5f, -3.5f, 1.4f), Eigen::Vector4f(0.1f, 1.0f, 0.4f, 1.0f)};
    const ar_fpv::ColoredVertexEnu v2{Eigen::Vector3f(34.5f, -3.5f, 3.4f), Eigen::Vector4f(0.1f, 1.0f, 0.4f, 1.0f)};
    gate_tris = {v0, v1, v2};

    Eigen::Matrix3d R_east;
    R_east << 0.0, 0.0, 1.0,
             -1.0, 0.0, 0.0,
              0.0, -1.0, 0.0;
    const Sophus::SE3d T_wc(Eigen::Quaterniond(R_east), Eigen::Vector3d(12.0, -4.5, 2.4));

    std::vector<std::uint8_t> out_rgba;
    ar_fpv::VulkanRenderMetrics metrics{};
    const bool rendered = vk_pipe.render_and_readback_rgba8(
        T_wc,
        dummy_bg,
        occ.expanded_triangles_enu(),
        gate_tris,
        1.0f,
        out_rgba,
        &metrics);
    CHECK(rendered);
    CHECK(metrics.total_gpu_ms < 2.5);
    // Center pixel looking straight East at x=12, y=-4.5, z=2.4 hits the scanned Hangar West wall
    // (x=18.5), which MUST occlude the virtual gate at x=34.5 (leaving center pixel == background 90)!
    const std::size_t c_idx =
        (static_cast<std::size_t>(gt.intrinsics.height / 2u) * gt.intrinsics.width +
         (gt.intrinsics.width / 2u)) *
        4u;
    CHECK(out_rgba[c_idx + 1u] < 120u);
  }
  std::filesystem::remove(tmp_glb);
}

}  // namespace

int main() {
  test_wgs84_geojson_roundtrip_and_nonconvex_geofence();
  test_end_to_end_single_cam_sfm_glb_and_vulkan_render();
  if (g_failures == 0) {
    std::printf("[PASS] test_arena_mapper passed all assertions.\n");
    return 0;
  }
  std::fprintf(stderr, "[FAIL] test_arena_mapper failed (%d assertions).\n", g_failures);
  return 1;
}
