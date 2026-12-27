#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include "compound_arena_simulator.hpp"
#include "geofence_planner.hpp"
#include "mesh_accuracy_evaluator.hpp"
#include "mesh_reconstructor_decimator.hpp"
#include "rtk_fisheye_sfm.hpp"

namespace {

bool load_raw_rgb_file(
    const std::string& path,
    std::size_t expected_bytes,
    std::vector<std::uint8_t>* out_buf) {
  std::ifstream ifs(path, std::ios::binary);
  if (!ifs.is_open()) return false;
  out_buf->resize(expected_bytes);
  ifs.read(reinterpret_cast<char*>(out_buf->data()), static_cast<std::streamsize>(expected_bytes));
  return static_cast<std::size_t>(ifs.gcount()) == expected_bytes;
}

}  // namespace

int main(int argc, char** argv) {
  std::string geofence_path;
  std::string capture_manifest_path;
  std::string out_glb_path;
  std::string out_plan_json_path;
  std::string out_frontend_geojson_path;
  std::string out_stats_json_path;
  bool plan_only = false;
  bool synth_self_test = false;
  bool append_calib_board = false;
  double target_duration_s = 390.0;
  int stereo_stride = 3;
  double tsdf_voxel_m = 0.050;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--geofence" && i + 1 < argc) {
      geofence_path = argv[++i];
    } else if (arg == "--capture-manifest" && i + 1 < argc) {
      capture_manifest_path = argv[++i];
    } else if (arg == "--out-glb" && i + 1 < argc) {
      out_glb_path = argv[++i];
    } else if (arg == "--out-plan-json" && i + 1 < argc) {
      out_plan_json_path = argv[++i];
    } else if (arg == "--out-frontend-geojson" && i + 1 < argc) {
      out_frontend_geojson_path = argv[++i];
    } else if (arg == "--out-stats-json" && i + 1 < argc) {
      out_stats_json_path = argv[++i];
    } else if (arg == "--target-duration-s" && i + 1 < argc) {
      target_duration_s = std::stod(argv[++i]);
    } else if (arg == "--stereo-stride" && i + 1 < argc) {
      stereo_stride = std::stoi(argv[++i]);
    } else if (arg == "--tsdf-voxel-m" && i + 1 < argc) {
      tsdf_voxel_m = std::stod(argv[++i]);
    } else if (arg == "--plan-only") {
      plan_only = true;
    } else if (arg == "--append-calibration-board") {
      append_calib_board = true;
    } else if (arg == "--synthetic-self-test") {
      synth_self_test = true;
    }
  }

  using namespace ar_fpv::mapping;

  if (synth_self_test) {
    const auto gt = CompoundUrbanParkSimulator::build_ground_truth(false);
    MappingPlannerConfig pcfg{};
    pcfg.target_max_duration_s = target_duration_s;
    const auto plan = MappingFlightPlanner::plan_mission(gt.geofence, pcfg);
    if (!plan.valid) {
      std::fprintf(stderr, "[arena_mapper] Flight planning failed: %s\n", plan.error_message.c_str());
      return 1;
    }
    std::printf(
        "[arena_mapper] Planned tame 6S mission: T=%.1f s (<=480 s), dist=%.1f m, v=%.2f m/s, "
        "keyframes=%zu, SoC_rem=%.1f%%, min_geofence_clear=%.2f m\n",
        plan.total_duration_s,
        plan.total_distance_m,
        plan.chosen_cruise_speed_mps,
        plan.keyframe_count,
        plan.estimated_remaining_soc_pct,
        plan.min_geofence_clearance_m);

    const auto t0_cap = std::chrono::steady_clock::now();
    const SyntheticCaptureOptions cap_opts{};
    const auto kfs = CompoundUrbanParkSimulator::capture_mapping_keyframes(gt, plan, cap_opts);
    const auto t1_sfm = std::chrono::steady_clock::now();
    RtkFisheyeSfmConfig scfg{};
    scfg.stereo_pixel_stride = stereo_stride;
    const OrientedPointCloudEnu cloud =
        RtkFisheyeSfmFrontend::reconstruct_point_cloud(kfs, gt.intrinsics, scfg);
    const auto t2_tsdf = std::chrono::steady_clock::now();

    std::printf(
        "[arena_mapper] Frontend A RTK-SfM/MVS: tracks=%zu (reproj %.3f -> %.3f px), "
        "raw_stereo=%zu, specular_rej=%zu, multi_view_pts=%zu\n",
        cloud.bundle_tracks_used,
        cloud.bundle_initial_reproj_rms_px,
        cloud.bundle_refined_reproj_rms_px,
        cloud.raw_stereo_candidates,
        cloud.specular_rejected_samples,
        cloud.multi_view_filtered_points);

    MeshReconstructorConfig mcfg{};
    mcfg.tsdf_voxel_size_m = tsdf_voxel_m;
    mcfg.append_surveyed_calibration_board = append_calib_board;
    const auto rec = ArenaMeshReconstructor::reconstruct_and_decimate(cloud, gt.geofence, mcfg);
    const auto t3_done = std::chrono::steady_clock::now();
    std::printf(
        "[arena_mapper] Timing: capture=%.1fs | sfm_mvs=%.1fs | tsdf_qem=%.1fs\n",
        std::chrono::duration<double>(t1_sfm - t0_cap).count(),
        std::chrono::duration<double>(t2_tsdf - t1_sfm).count(),
        std::chrono::duration<double>(t3_done - t2_tsdf).count());
    if (!rec.valid) {
      std::fprintf(stderr, "[arena_mapper] Reconstruction failed: %s\n", rec.error_message.c_str());
      return 1;
    }
    std::printf(
        "[arena_mapper] Backend B TSDF+QEM: active_voxels=%zu, hole_voxels_filled=%zu, "
        "pre_decim_tris=%zu (terrain=%zu, obs=%zu) -> final_tris=%zu\n",
        rec.active_tsdf_voxels,
        rec.planar_hole_voxels_filled,
        rec.pre_decimation_triangles,
        rec.terrain_triangles,
        rec.obstacle_triangles,
        rec.final_triangles);
    if (!out_glb_path.empty()) {
      std::string err;
      if (!ArenaMeshReconstructor::export_enu_glb(out_glb_path, rec.mesh_enu, &gt.geofence, &err)) {
        std::fprintf(stderr, "[arena_mapper] GLB export failed: %s\n", err.c_str());
        return 1;
      }
    }
    const auto eval = MeshAccuracyEvaluator::evaluate_against_compound_gt(rec.mesh_enu, gt);
    MeshAccuracyEvaluator::print_scorecard(eval);
    return eval.passes_all_gates ? 0 : 2;
  }

  ArenaGeofence geofence;
  std::string err;
  if (!geofence_path.empty()) {
    if (!geofence.load_from_file(geofence_path, &err)) {
      std::fprintf(stderr, "[arena_mapper] Failed to load geofence: %s\n", err.c_str());
      return 1;
    }
  } else {
    geofence = CompoundUrbanParkSimulator::build_ground_truth(false).geofence;
  }

  if (!out_frontend_geojson_path.empty()) {
    std::ofstream gfs(out_frontend_geojson_path);
    gfs << geofence.export_frontend_geojson() << "\n";
  }

  MappingPlannerConfig pcfg{};
  pcfg.target_max_duration_s = target_duration_s;
  const auto plan = MappingFlightPlanner::plan_mission(geofence, pcfg);
  if (!plan.valid) {
    std::fprintf(stderr, "[arena_mapper] Mission planner error: %s\n", plan.error_message.c_str());
    return 1;
  }

  if (!out_plan_json_path.empty()) {
    nlohmann::json pj;
    pj["total_duration_s"] = plan.total_duration_s;
    pj["total_distance_m"] = plan.total_distance_m;
    pj["chosen_cruise_speed_mps"] = plan.chosen_cruise_speed_mps;
    pj["min_geofence_clearance_m"] = plan.min_geofence_clearance_m;
    pj["peak_omega_deg_s"] = plan.peak_omega_deg_s;
    pj["peak_accel_g"] = plan.peak_accel_g;
    pj["estimated_consumed_mah"] = plan.estimated_consumed_mah;
    pj["estimated_remaining_soc_pct"] = plan.estimated_remaining_soc_pct;
    pj["keyframe_count"] = plan.keyframe_count;

    nlohmann::json kfs_j = nlohmann::json::array();
    for (std::size_t idx : plan.keyframe_sample_indices) {
      const auto& s = plan.samples[idx];
      const Eigen::Quaterniond q_flu(s.R_enu_flu);
      const Eigen::Quaterniond q_cam = s.T_world_cam.unit_quaternion();
      const Eigen::Vector3d p_cam = s.T_world_cam.translation();
      kfs_j.push_back({
          {"sample_idx", idx},
          {"t_s", s.t_s},
          {"p_enu_body_m", {s.p_enu_body_m.x(), s.p_enu_body_m.y(), s.p_enu_body_m.z()}},
          {"q_enu_flu_xyzw", {q_flu.x(), q_flu.y(), q_flu.z(), q_flu.w()}},
          {"p_enu_cam_m", {p_cam.x(), p_cam.y(), p_cam.z()}},
          {"q_enu_cam_xyzw", {q_cam.x(), q_cam.y(), q_cam.z(), q_cam.w()}},
      });
    }
    pj["keyframes"] = std::move(kfs_j);

    std::filesystem::create_directories(std::filesystem::path(out_plan_json_path).parent_path());
    std::ofstream ofs(out_plan_json_path);
    ofs << pj.dump(2) << "\n";
  }

  if (plan_only) {
    std::printf(
        "[arena_mapper] Exported tame mapping flight plan (%zu keyframes, %.1f s, %.1f%% 6S reserve).\n",
        plan.keyframe_count,
        plan.total_duration_s,
        plan.estimated_remaining_soc_pct);
    return 0;
  }

  if (capture_manifest_path.empty() || out_glb_path.empty()) {
    std::fprintf(
        stderr,
        "Usage: ar_fpv_arena_mapper --geofence <file.geojson> "
        "[--plan-only --out-plan-json <plan.json>] "
        "[--capture-manifest <captured.json> --out-glb <scanned.glb>]\n");
    return 1;
  }

  std::ifstream mfs(capture_manifest_path);
  if (!mfs.is_open()) {
    std::fprintf(stderr, "[arena_mapper] Cannot open capture manifest: %s\n", capture_manifest_path.c_str());
    return 1;
  }
  nlohmann::json cm;
  mfs >> cm;

  ar_fpv::KannalaBrandtIntrinsics intr{};
  const auto& ij = cm.at("intrinsics");
  intr.width = ij.at("width").get<std::uint32_t>();
  intr.height = ij.at("height").get<std::uint32_t>();
  intr.fx = ij.at("fx").get<double>();
  intr.fy = ij.at("fy").get<double>();
  intr.cx = ij.at("cx").get<double>();
  intr.cy = ij.at("cy").get<double>();
  for (std::size_t k = 0; k < 4u; ++k) {
    intr.k[k] = ij.at("k").at(k).get<double>();
  }
  intr.max_fov_deg = ij.value("max_fov_deg", 140.0);

  const std::filesystem::path base_dir = std::filesystem::path(capture_manifest_path).parent_path();
  const std::size_t frame_bytes = static_cast<std::size_t>(intr.width) * intr.height * 3u;
  std::vector<CapturedMappingKeyframe> keyframes;
  for (const auto& fj : cm.at("keyframes")) {
    CapturedMappingKeyframe kf{};
    kf.frame_id = fj.value("frame_id", 0ULL);
    kf.t_exp_mid_us = fj.value("t_exp_mid_us", 0ULL);
    kf.width = intr.width;
    kf.height = intr.height;
    kf.pos_std_m = fj.value("pos_std_m", 0.016f);
    kf.att_std_rad = fj.value("att_std_rad", 0.0022f);

    const auto& p = fj.at("p_enu_cam_prior_m");
    const auto& q = fj.at("q_enu_cam_prior_xyzw");
    const Eigen::Quaterniond quat(
        q[3].get<double>(), q[0].get<double>(), q[1].get<double>(), q[2].get<double>());
    kf.T_world_cam_prior = Sophus::SE3d(
        quat.normalized(),
        Eigen::Vector3d(p[0].get<double>(), p[1].get<double>(), p[2].get<double>()));

    std::filesystem::path rgb_path = fj.at("rgb_raw_file").get<std::string>();
    if (rgb_path.is_relative()) rgb_path = base_dir / rgb_path;
    if (!load_raw_rgb_file(rgb_path.string(), frame_bytes, &kf.rgb_u8)) {
      std::fprintf(stderr, "[arena_mapper] Failed reading raw RGB frame: %s\n", rgb_path.c_str());
      return 1;
    }
    keyframes.push_back(std::move(kf));
  }

  RtkFisheyeSfmConfig scfg{};
  scfg.stereo_pixel_stride = stereo_stride;
  const OrientedPointCloudEnu cloud =
      RtkFisheyeSfmFrontend::reconstruct_point_cloud(keyframes, intr, scfg);

  MeshReconstructorConfig mcfg{};
  mcfg.tsdf_voxel_size_m = tsdf_voxel_m;
  mcfg.append_surveyed_calibration_board = append_calib_board;
  const auto rec = ArenaMeshReconstructor::reconstruct_and_decimate(cloud, geofence, mcfg);
  if (!rec.valid) {
    std::fprintf(stderr, "[arena_mapper] Mesh reconstruction failed: %s\n", rec.error_message.c_str());
    return 1;
  }

  std::filesystem::create_directories(std::filesystem::path(out_glb_path).parent_path());
  if (!ArenaMeshReconstructor::export_enu_glb(out_glb_path, rec.mesh_enu, &geofence, &err)) {
    std::fprintf(stderr, "[arena_mapper] Failed exporting .glb: %s\n", err.c_str());
    return 1;
  }

  if (!out_stats_json_path.empty()) {
    nlohmann::json sj = {
        {"input_keyframes", cloud.input_keyframes},
        {"bundle_tracks_used", cloud.bundle_tracks_used},
        {"bundle_initial_reproj_rms_px", cloud.bundle_initial_reproj_rms_px},
        {"bundle_refined_reproj_rms_px", cloud.bundle_refined_reproj_rms_px},
        {"raw_stereo_candidates", cloud.raw_stereo_candidates},
        {"specular_rejected_samples", cloud.specular_rejected_samples},
        {"multi_view_filtered_points", cloud.multi_view_filtered_points},
        {"active_tsdf_voxels", rec.active_tsdf_voxels},
        {"planar_hole_voxels_filled", rec.planar_hole_voxels_filled},
        {"pre_decimation_triangles", rec.pre_decimation_triangles},
        {"final_triangles", rec.final_triangles},
        {"out_glb_path", out_glb_path},
    };
    std::filesystem::create_directories(std::filesystem::path(out_stats_json_path).parent_path());
    std::ofstream sfs(out_stats_json_path);
    sfs << sj.dump(2) << "\n";
  }

  std::printf(
      "[arena_mapper] Reconstructed %s (%zu -> %zu tris, %zu MVS pts, %zu glass/planar voxels filled).\n",
      out_glb_path.c_str(),
      rec.pre_decimation_triangles,
      rec.final_triangles,
      cloud.multi_view_filtered_points,
      rec.planar_hole_voxels_filled);
  return 0;
}
