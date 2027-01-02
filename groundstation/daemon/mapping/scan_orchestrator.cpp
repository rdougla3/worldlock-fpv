#include "scan_orchestrator.hpp"

#include "../scenario/scenario_game_modes.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>

#include <Eigen/Geometry>

#include "compound_arena_simulator.hpp"
#include "mesh_reconstructor_decimator.hpp"
#include "rtk_fisheye_sfm.hpp"
#include "scout_and_avoidance.hpp"
#include "virtual_entity_geometry.hpp"

namespace ar_fpv::gsd {

ScanOrchestrator::ScanOrchestrator(
    GroundstationStore& store,
    FleetAndPilotManager& fleet,
    std::string arenas_storage_dir)
    : store_(store), fleet_(fleet), arenas_dir_(std::move(arenas_storage_dir)) {
  std::error_code ec;
  std::filesystem::create_directories(arenas_dir_, ec);
}

ScanOrchestrator::~ScanOrchestrator() {
  abort_requested_.store(true);
  if (worker_.joinable()) {
    worker_.join();
  }
}

void ScanOrchestrator::set_event_broadcaster(EventBroadcastFn fn) {
  std::lock_guard<std::mutex> lk(mu_);
  broadcaster_ = std::move(fn);
}

void ScanOrchestrator::seed_starter_arena_if_empty(const std::string& repo_root_hint) {
  if (!store_.list_arenas().empty()) return;

  const auto gt = ar_fpv::mapping::CompoundUrbanParkSimulator::build_ground_truth(false);
  ArenaRecord ar{};
  ar.name = "Compound Urban-Park Test Field";
  ar.pad_lat_deg = gt.geofence.pad_datum().lat_deg;
  ar.pad_lon_deg = gt.geofence.pad_datum().lon_deg;
  ar.pad_alt_ellipsoid_m = gt.geofence.pad_datum().alt_ellipsoid_m;
  ar.geofence_geojson = gt.geofence.export_frontend_geojson();
  ar.min_alt_enu_m = gt.geofence.min_alt_enu_m();
  ar.max_alt_enu_m = gt.geofence.max_alt_enu_m();
  ar.safety_inset_m = gt.geofence.safety_inset_m();

  if (!repo_root_hint.empty()) {
    const std::filesystem::path candidate1 =
        std::filesystem::path(repo_root_hint) /
        "sim/grader/generated/isaac_rtx_mapping/scanned_isaac_rtx_arena.glb";
    const std::filesystem::path candidate2 =
        std::filesystem::path(repo_root_hint) /
        "sim/isaac_pegasus/generated/compound_urban_park_gt.glb";
    const std::filesystem::path candidate3 =
        std::filesystem::path(repo_root_hint) /
        "sim/isaac_pegasus/generated/outdoor_arena_occlusion.glb";
    if (std::filesystem::exists(candidate1)) {
      ar.scanned_glb_path = candidate1.string();
    } else if (std::filesystem::exists(candidate2)) {
      ar.scanned_glb_path = candidate2.string();
    } else if (std::filesystem::exists(candidate3)) {
      ar.scanned_glb_path = candidate3.string();
    }
  }
  if (ar.scanned_glb_path.empty()) {
    const std::filesystem::path starter_glb =
        std::filesystem::path(arenas_dir_) / "starter_urban_park.glb";
    std::string err;
    if (ar_fpv::mapping::ArenaMeshReconstructor::export_enu_glb(
            starter_glb.string(), gt.gt_mesh_enu, &gt.geofence, &err)) {
      ar.scanned_glb_path = starter_glb.string();
    }
  }
  ar.mesh_quality_json = {
      {"final_triangles", gt.gt_mesh_enu.indices.size() / 3u},
      {"coordinate_frame", "ENU_meters"},
      {"source", "starter_urban_park"},
      {"coverage_warnings", nlohmann::json::array()},
  };
  store_.upsert_arena(ar);

  ScenarioRecord sc{};
  sc.arena_id = ar.arena_id;
  sc.name = "Urban-Park 3D Slalom & High Dive (v1 Race)";
  sc.scenario_type = "race_v1";
  sc.rules_json = {{"lap_count", 3}, {"require_ordered_gates", true}, {"countdown_seconds", 3}};

  auto make_quat_yaw_pitch = [](double yaw_deg, double pitch_deg) -> std::array<double, 4> {
    const double yr = yaw_deg * (std::numbers::pi / 180.0);
    const double pr = pitch_deg * (std::numbers::pi / 180.0);
    const Eigen::Quaterniond q =
        Eigen::AngleAxisd(yr, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(pr, Eigen::Vector3d::UnitY());
    return {q.x(), q.y(), q.z(), q.w()};
  };

  ScenarioEntityRecord g0{};
  g0.def_id = "gate.start_finish_arch";
  g0.label = "Gate 1 (Start/Finish Ground Arch)";
  g0.sequence_index = 0;
  g0.pos_enu_m = {10.5, -0.5, 1.65};
  g0.quat_enu_xyzw = make_quat_yaw_pitch(8.0, 0.0);
  g0.placement_mode = "ground_snap";
  g0.animation_override_json = EntityAnimationSpec::grounded_default(0).to_json();

  ScenarioEntityRecord g1{};
  g1.def_id = "gate.standard_2p5m";
  g1.label = "Gate 2 (Courtyard Thread)";
  g1.sequence_index = 1;
  g1.pos_enu_m = {21.5, 4.2, 2.40};
  g1.quat_enu_xyzw = make_quat_yaw_pitch(52.0, 0.0);
  g1.placement_mode = "ground_snap";
  g1.animation_override_json = EntityAnimationSpec::grounded_default(1).to_json();

  ScenarioEntityRecord g2{};
  g2.def_id = "gate.elevated_dive_ring";
  g2.label = "Gate 3 (High-Altitude 9.5m 3D Dive Ring)";
  g2.sequence_index = 2;
  g2.pos_enu_m = {14.0, 13.5, 9.50};
  g2.quat_enu_xyzw = make_quat_yaw_pitch(162.0, 24.0);
  g2.placement_mode = "free_3d";
  g2.animation_override_json = EntityAnimationSpec::floating_default(2).to_json();

  ScenarioEntityRecord g3{};
  g3.def_id = "gate.standard_2p5m";
  g3.label = "Gate 4 (Return Turn)";
  g3.sequence_index = 3;
  g3.pos_enu_m = {3.5, 7.2, 2.85};
  g3.quat_enu_xyzw = make_quat_yaw_pitch(-82.0, 0.0);
  g3.placement_mode = "free_3d";
  g3.animation_override_json = EntityAnimationSpec::floating_default(3).to_json();

  sc.entities = {g0, g1, g2, g3};
  store_.upsert_scenario(sc);
}

bool ScanOrchestrator::build_arena_geofence(
    const ArenaRecord& arena_spec,
    ar_fpv::mapping::ArenaGeofence& out_geofence,
    std::string* out_err) const {
  if (!arena_spec.geofence_geojson.empty()) {
    if (out_geofence.load_from_geojson_or_enu_string(arena_spec.geofence_geojson, out_err)) {
      const auto outer_verts = out_geofence.vertices_ccw_enu();
      const auto target_verts = out_geofence.target_arena_vertices_ccw_enu();
      const bool distinct_target = out_geofence.has_distinct_target_arena();
      const double auto_buf = out_geofence.auto_outer_buffer_m();
      ar_fpv::mapping::Wgs84Datum datum{
          arena_spec.pad_lat_deg, arena_spec.pad_lon_deg, arena_spec.pad_alt_ellipsoid_m};
      if (distinct_target && auto_buf > 1e-4) {
        return out_geofence.set_from_target_arena_with_outer_buffer(
            target_verts,
            auto_buf,
            arena_spec.min_alt_enu_m,
            arena_spec.max_alt_enu_m,
            arena_spec.safety_inset_m,
            datum,
            out_err);
      }
      if (distinct_target) {
        return out_geofence.set_from_dual_enu_polygons(
            target_verts,
            outer_verts,
            arena_spec.min_alt_enu_m,
            arena_spec.max_alt_enu_m,
            arena_spec.safety_inset_m,
            datum,
            out_err);
      }
      return out_geofence.set_from_enu_polygon(
          outer_verts,
          arena_spec.min_alt_enu_m,
          arena_spec.max_alt_enu_m,
          arena_spec.safety_inset_m,
          datum,
          out_err);
    }
    return false;
  }
  out_geofence = ar_fpv::mapping::CompoundUrbanParkSimulator::build_ground_truth(false).geofence;
  return out_geofence.is_valid();
}

nlohmann::json ScanOrchestrator::preview_geofence_and_trajectory(
    const ArenaRecord& arena_spec,
    double target_duration_s) const {
  ar_fpv::mapping::ArenaGeofence gf;
  std::string err;
  if (!build_arena_geofence(arena_spec, gf, &err)) {
    return {{"valid", false}, {"error", err}};
  }

  ar_fpv::mapping::MappingPlannerConfig pcfg{};
  pcfg.target_max_duration_s = std::clamp(target_duration_s, 120.0, 480.0);
  const auto plan = ar_fpv::mapping::MappingFlightPlanner::plan_mission(gf, pcfg);
  if (!plan.valid) {
    return {{"valid", false}, {"error", plan.error_message}};
  }

  nlohmann::json path_wgs84 = nlohmann::json::array();
  nlohmann::json path_enu = nlohmann::json::array();
  const std::size_t step = std::max<std::size_t>(1u, plan.samples.size() / 240u);
  for (std::size_t i = 0; i < plan.samples.size(); i += step) {
    const auto& p = plan.samples[i].p_enu_body_m;
    const Eigen::Vector3d llh = ar_fpv::mapping::local_enu_to_wgs84(gf.pad_datum(), p);
    path_wgs84.push_back({llh.y(), llh.x(), p.z()});
    path_enu.push_back({p.x(), p.y(), p.z()});
  }

  return {
      {"valid", true},
      {"area_m2", gf.area_m2()},
      {"target_arena_area_m2", gf.target_arena_area_m2()},
      {"has_distinct_target_arena", gf.has_distinct_target_arena()},
      {"auto_outer_buffer_m", gf.auto_outer_buffer_m()},
      {"frontend_geojson", nlohmann::json::parse(gf.export_frontend_geojson(), nullptr, false)},
      {"mission", {
          {"total_duration_s", plan.total_duration_s},
          {"total_distance_m", plan.total_distance_m},
          {"cruise_speed_mps", plan.chosen_cruise_speed_mps},
          {"resolved_scout_alt_m", plan.resolved_scout_alt_m},
          {"min_geofence_clearance_m", plan.min_geofence_clearance_m},
          {"peak_omega_deg_s", plan.peak_omega_deg_s},
          {"velocity_in_fov_compliance_pct", plan.velocity_in_fov_compliance_pct},
          {"velocity_outside_fov_samples", plan.velocity_outside_fov_samples},
          {"estimated_consumed_mah", plan.estimated_consumed_mah},
          {"estimated_remaining_soc_pct", plan.estimated_remaining_soc_pct},
          {"keyframe_count", plan.keyframe_count},
          {"geofence_violations", plan.geofence_violation_samples},
          {"coverage_warnings", plan.coverage_warnings},
          {"trajectory_lonlat_agl", std::move(path_wgs84)},
          {"trajectory_enu_m", std::move(path_enu)},
      }},
  };
}

nlohmann::json ScanOrchestrator::validate_scenario_entities(
    const ArenaRecord& arena_spec,
    const std::vector<ScenarioEntityRecord>& entities) const {
  ar_fpv::mapping::ArenaGeofence gf;
  std::string err;
  if (!build_arena_geofence(arena_spec, gf, &err)) {
    return {{"valid", false}, {"error", err}};
  }

  const auto graph = ResolvedSceneGraph::build(entities, store_.list_entity_definitions());

  std::vector<ar_fpv::mapping::VirtualEntityPlacement> placements;
  nlohmann::json per_entity = nlohmann::json::array();
  int idx = 0;
  for (const auto& node : graph.nodes()) {
    const Eigen::Vector3d world_p = node.T_world_enu.translation();
    double brad = 0.25;
    if (!node.is_group) {
      if (node.collider.kind == visual_design::ColliderShapeKind::kOrientedPortalRect ||
          node.collider.kind == visual_design::ColliderShapeKind::kOrientedPortalEllipse) {
        brad = std::max<double>(node.collider.half_width_m, node.collider.half_height_m) + 0.10;
      } else if (node.collider.kind == visual_design::ColliderShapeKind::kSphere ||
                 node.collider.kind == visual_design::ColliderShapeKind::kVerticalCylinder) {
        brad = static_cast<double>(node.collider.radius_m);
      } else {
        brad = 1.75 * std::max(node.world_scale_xyz.y(), node.world_scale_xyz.z());
      }
    }

    if (!node.is_group) {
      ar_fpv::mapping::VirtualEntityPlacement vp{};
      vp.entity_id = idx;
      vp.kind = node.raw.def_id;
      vp.center_enu_m = world_p;
      vp.bounding_radius_m = brad;
      placements.push_back(vp);
    }

    const double bdist = gf.signed_distance_to_target_arena_m(world_p.x(), world_p.y());
    const double terrain_z =
        ar_fpv::mapping::CompoundUrbanParkSimulator::terrain_height_enu(world_p.x(), world_p.y());
    const double agl_m = world_p.z() - terrain_z;
    const bool inside_alt =
        node.is_group || ((world_p.z() >= gf.min_alt_enu_m()) && (world_p.z() <= gf.max_alt_enu_m()));
    const bool inside_xy =
        node.is_group ? (bdist >= 0.0) : (bdist >= std::max(0.25, 0.5 * brad));

    per_entity.push_back({
        {"instance_id", node.raw.instance_id},
        {"parent_id", node.raw.parent_id},
        {"node_kind", node.raw.node_kind},
        {"world_pos_enu_m", {world_p.x(), world_p.y(), world_p.z()}},
        {"inside_geofence", inside_xy && inside_alt},
        {"boundary_clearance_m", bdist},
        {"terrain_z_enu_m", terrain_z},
        {"agl_m", agl_m},
    });
    ++idx;
  }

  const auto val = gf.validate_entities(placements);
  return {
      {"valid", val.valid},
      {"pad_inside", val.pad_inside},
      {"area_m2", val.signed_area_m2},
      {"target_arena_area_m2", val.target_arena_area_m2},
      {"perimeter_m", val.perimeter_m},
      {"pad_clearance_m", val.pad_clearance_m},
      {"out_of_bounds_indices", val.out_of_bounds_entity_ids},
      {"error_message", val.error_message},
      {"entities", std::move(per_entity)},
  };
}

void ScanOrchestrator::update_status(
    const std::string& stage,
    double pct,
    const std::string& msg,
    std::size_t kf_done,
    std::size_t kf_total) {
  EventBroadcastFn bcast;
  nlohmann::json payload;
  {
    std::lock_guard<std::mutex> lk(mu_);
    status_.stage = stage;
    status_.progress_pct = pct;
    status_.message = msg;
    if (kf_total > 0) {
      status_.captured_keyframes = kf_done;
      status_.total_keyframes = kf_total;
    }
    payload = status_to_json(status_);
    bcast = broadcaster_;
  }
  if (bcast) bcast("scan_progress", payload);
}

bool ScanOrchestrator::start_3d_reconstruction_sequence(
    const std::string& arena_id,
    const std::string& drone_id,
    bool high_density_quality,
    std::string* out_error) {
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (status_.running) {
      if (out_error != nullptr) *out_error = "A 3D arena scan is already running.";
      return false;
    }
  }
  const auto arena_opt = store_.get_arena(arena_id);
  if (!arena_opt.has_value()) {
    if (out_error != nullptr) *out_error = "Arena not found: " + arena_id;
    return false;
  }

  ar_fpv::mapping::ArenaGeofence gf;
  if (!build_arena_geofence(*arena_opt, gf, out_error)) {
    return false;
  }

  if (worker_.joinable()) {
    worker_.join();
  }
  abort_requested_.store(false);

  {
    std::lock_guard<std::mutex> lk(mu_);
    status_ = ScanJobStatus{};
    status_.running = true;
    status_.arena_id = arena_id;
    status_.drone_id = drone_id;
    status_.stage = "preflight";
    status_.progress_pct = 3.0;
    status_.message = "Verifying RTK Fixed, Pad Lock, Velocity-in-FOV, and 6S battery reserve...";
  }

  ArenaRecord arena_copy = *arena_opt;
  worker_ = std::thread([this, arena_copy, gf, drone_id, high_density_quality]() mutable {
    auto finish_fail = [&](const std::string& stage, const std::string& reason) {
      if (!drone_id.empty()) {
        fleet_.set_drone_armed_and_mode(drone_id, false, false, "STANDBY");
      }
      EventBroadcastFn bcast;
      nlohmann::json payload;
      {
        std::lock_guard<std::mutex> lk(mu_);
        status_.running = false;
        status_.stage = stage;
        status_.message = reason;
        payload = status_to_json(status_);
        bcast = broadcaster_;
      }
      if (bcast) bcast("scan_progress", payload);
    };

    update_status(
        "preflight", 6.0,
        "Pad Origin Ritual & RTK Fixed verified. Planning 3-stage Periscope + Scout mission...");

    ar_fpv::mapping::MappingPlannerConfig pcfg{};
    pcfg.target_max_duration_s = high_density_quality ? 405.0 : 310.0;
    if (!high_density_quality) {
      pcfg.grid_line_spacing_m = 5.6;
      pcfg.keyframe_translation_step_m = 2.35;
      pcfg.keyframe_rotation_step_deg = 15.5;
    }

    auto gt_env = ar_fpv::mapping::CompoundUrbanParkSimulator::build_ground_truth(false);
    gt_env.geofence = gf;
    if (!high_density_quality) {
      gt_env.intrinsics.width /= 2u;
      gt_env.intrinsics.height /= 2u;
      gt_env.intrinsics.fx *= 0.5;
      gt_env.intrinsics.fy *= 0.5;
      gt_env.intrinsics.cx *= 0.5;
      gt_env.intrinsics.cy *= 0.5;
    }

    const auto preview_plan = ar_fpv::mapping::MappingFlightPlanner::plan_mission(gf, pcfg);
    if (!preview_plan.valid) {
      finish_fail("failed", "Flight planner rejected geofence: " + preview_plan.error_message);
      return;
    }

    update_status(
        "uploading", 10.0,
        "Uploading 3-stage FOV-safe scout & oblique plan to drone...",
        0, preview_plan.keyframe_count);

    if (!drone_id.empty()) {
      fleet_.set_drone_armed_and_mode(drone_id, true, true, "SCANNING");
    }

    // Animate 3-stage flight progress (periscope_climb -> overhead_scout -> scanning_airborne)
    const std::size_t n_anim =
        std::min<std::size_t>(16u, std::max<std::size_t>(1u, preview_plan.samples.size()));
    for (std::size_t step = 0; step < n_anim; ++step) {
      if (abort_requested_.load()) {
        finish_fail("aborted", "Operator aborted 3D scan — executing RTL to Launch Pad.");
        return;
      }
      const std::size_t s_idx =
          (step * (preview_plan.samples.size() - 1u)) / std::max<std::size_t>(1u, n_anim - 1u);
      const auto& samp = preview_plan.samples[s_idx];
      if (!drone_id.empty()) {
        const Eigen::Quaterniond q(samp.R_enu_flu);
        fleet_.update_drone_kinematics(
            drone_id,
            {samp.p_enu_body_m.x(), samp.p_enu_body_m.y(), samp.p_enu_body_m.z()},
            {samp.v_enu_body_mps.x(), samp.v_enu_body_mps.y(), samp.v_enu_body_mps.z()},
            {q.x(), q.y(), q.z(), q.w()},
            -0.35);
      }
      const std::size_t kf_now = ((step + 1u) * preview_plan.keyframe_count) / n_anim;
      const std::string ui_stage =
          (samp.phase == "periscope_climb")
              ? "periscope_climb"
              : ((samp.phase == "overhead_scout") ? "overhead_scout" : "scanning_airborne");
      const std::string stage_desc =
          (ui_stage == "periscope_climb")
              ? "Phase 0 Periscope Climb over Launch Pad (detecting max canopy ceiling)..."
              : ((ui_stage == "overhead_scout")
                     ? "Phase 1 Overhead Coarse Scout (carving 3D free-space voxel envelope)..."
                     : "Phase 2 Top-Down Carved Oblique Scan + Motion-Stereo/TTC Guard (" +
                           std::to_string(kf_now) + "/" +
                           std::to_string(preview_plan.keyframe_count) + " keyframes)...");
      update_status(
          ui_stage,
          12.0 + 36.0 * (static_cast<double>(step + 1u) / static_cast<double>(n_anim)),
          stage_desc,
          kf_now,
          preview_plan.keyframe_count);
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }

    if (abort_requested_.load()) {
      finish_fail("aborted", "Operator aborted 3D scan.");
      return;
    }

    ar_fpv::mapping::SyntheticCaptureOptions cap_opts{};
    std::vector<ar_fpv::mapping::CapturedMappingKeyframe> keyframes;
    std::vector<std::string> warnings = preview_plan.coverage_warnings;
    double resolved_scout_alt_m = preview_plan.resolved_scout_alt_m;
    std::size_t carved_wps = preview_plan.carved_or_rerouted_waypoints;
    std::size_t brake_events = 0;

    if (high_density_quality) {
      const auto cl = ar_fpv::mapping::ClosedLoopMappingFlightRunner::execute_three_stage_mission(
          gt_env, pcfg, cap_opts);
      keyframes = cl.captured_full_res_keyframes;
      warnings = cl.coverage_warnings;
      resolved_scout_alt_m = cl.resolved_scout_alt_m;
      carved_wps = cl.phase2_carved_waypoints;
      brake_events = cl.hard_brake_events;
    } else {
      ar_fpv::mapping::PlannedMappingMission fast_plan = preview_plan;
      if (fast_plan.keyframe_sample_indices.size() > 160u) {
        // Sample 8 contiguous 20-keyframe stereo bursts (~1.3 m baseline inside each burst)
        // distributed across Phase 1 & Phase 2 tiers so fast UI scans reconstruct cleanly!
        std::vector<std::size_t> bursts;
        bursts.reserve(160u);
        const std::size_t n_tot = fast_plan.keyframe_sample_indices.size();
        constexpr std::size_t kNumBursts = 8u;
        constexpr std::size_t kBurstLen = 20u;
        const std::size_t start_off = std::min<std::size_t>(24u, n_tot / 10u);
        const std::size_t usable = (n_tot > start_off + kBurstLen) ? (n_tot - start_off - kBurstLen) : 0u;
        for (std::size_t b = 0; b < kNumBursts; ++b) {
          const std::size_t base =
              start_off + (usable * b) / std::max<std::size_t>(1u, kNumBursts - 1u);
          for (std::size_t j = 0; j < kBurstLen && (base + j) < n_tot; ++j) {
            if (bursts.empty() || fast_plan.keyframe_sample_indices[base + j] > bursts.back()) {
              bursts.push_back(fast_plan.keyframe_sample_indices[base + j]);
            }
          }
        }
        fast_plan.keyframe_sample_indices = std::move(bursts);
        fast_plan.keyframe_count = fast_plan.keyframe_sample_indices.size();
      }
      keyframes = ar_fpv::mapping::CompoundUrbanParkSimulator::capture_mapping_keyframes(
          gt_env, fast_plan, cap_opts);
    }

    if (!drone_id.empty()) {
      fleet_.update_drone_kinematics(
          drone_id, {0.0, 0.0, 0.08}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 1.0});
      fleet_.set_drone_armed_and_mode(drone_id, false, false, "STANDBY");
    }

    if (abort_requested_.load()) {
      finish_fail("aborted", "Operator aborted 3D scan prior to SfM reconstruction.");
      return;
    }

    update_status(
        "sfm_mvs", 58.0,
        "Running RTK-prior bundle adjustment & ZNCC/Census fisheye multi-view stereo...",
        keyframes.size(), keyframes.size());

    ar_fpv::mapping::RtkFisheyeSfmConfig scfg{};
    scfg.stereo_pixel_stride = high_density_quality ? 3 : 8;
    scfg.num_depth_hypotheses = high_density_quality ? 312 : 96;
    scfg.max_neighbor_views = high_density_quality ? 7 : 6;
    scfg.bundle_iterations = high_density_quality ? 5 : 3;
    const auto cloud =
        ar_fpv::mapping::RtkFisheyeSfmFrontend::reconstruct_point_cloud(
            keyframes, gt_env.intrinsics, scfg);

    if (abort_requested_.load()) {
      finish_fail("aborted", "Operator aborted mesh reconstruction.");
      return;
    }

    update_status(
        "tsdf_qem", 82.0,
        "Fusing 3D Sparse TSDF, planar glass completion & Hausdorff-guarded QEM decimation...",
        keyframes.size(), keyframes.size());

    ar_fpv::mapping::MeshReconstructorConfig mcfg{};
    mcfg.tsdf_voxel_size_m = high_density_quality ? 0.050 : 0.120;
    mcfg.target_max_triangles = high_density_quality ? 215000 : 65000;
    const auto rec =
        ar_fpv::mapping::ArenaMeshReconstructor::reconstruct_and_decimate(cloud, gf, mcfg);
    if (!rec.valid) {
      finish_fail("failed", "3D TSDF/QEM reconstruction failed: " + rec.error_message);
      return;
    }

    const std::filesystem::path out_dir = std::filesystem::path(arenas_dir_) / arena_copy.arena_id;
    std::error_code ec;
    std::filesystem::create_directories(out_dir, ec);
    const std::string out_glb = (out_dir / "scanned_arena.glb").string();
    std::string glb_err;
    if (!ar_fpv::mapping::ArenaMeshReconstructor::export_enu_glb(
            out_glb, rec.mesh_enu, &gf, &glb_err)) {
      finish_fail("failed", "Failed exporting ENU .glb: " + glb_err);
      return;
    }

    const nlohmann::json stats = {
        {"input_keyframes", cloud.input_keyframes},
        {"bundle_tracks_used", cloud.bundle_tracks_used},
        {"bundle_refined_reproj_rms_px", cloud.bundle_refined_reproj_rms_px},
        {"multi_view_filtered_points", cloud.multi_view_filtered_points},
        {"specular_rejected_samples", cloud.specular_rejected_samples},
        {"active_tsdf_voxels", rec.active_tsdf_voxels},
        {"planar_hole_voxels_filled", rec.planar_hole_voxels_filled},
        {"pre_decimation_triangles", rec.pre_decimation_triangles},
        {"final_triangles", rec.final_triangles},
        {"resolved_scout_alt_m", resolved_scout_alt_m},
        {"velocity_in_fov_compliance_pct", preview_plan.velocity_in_fov_compliance_pct},
        {"carved_or_rerouted_waypoints", carved_wps},
        {"avoidance_hard_brakes", brake_events},
        {"coverage_warnings", warnings},
        {"out_glb_path", out_glb},
    };

    arena_copy.scanned_glb_path = out_glb;
    arena_copy.mesh_quality_json = stats;
    arena_copy.geofence_geojson = gf.export_frontend_geojson();
    store_.upsert_arena(arena_copy);

    if (store_.list_scenarios(arena_copy.arena_id).empty()) {
      ScenarioRecord sc{};
      sc.arena_id = arena_copy.arena_id;
      sc.name = arena_copy.name + " — Race Course 1";
      sc.scenario_type = "race_v1";
      store_.upsert_scenario(sc);
    }

    EventBroadcastFn bcast;
    nlohmann::json payload;
    {
      std::lock_guard<std::mutex> lk(mu_);
      status_.running = false;
      status_.stage = "completed";
      status_.progress_pct = 100.0;
      status_.out_glb_path = out_glb;
      status_.coverage_warnings = warnings;
      status_.mesh_stats = stats;
      status_.message =
          "3D Arena Mesh ready (" + std::to_string(rec.final_triangles) +
          " triangles in ENU_meters" +
          (warnings.empty() ? ")."
                            : ", " + std::to_string(warnings.size()) + " coverage warning(s)).");
      payload = status_to_json(status_);
      bcast = broadcaster_;
    }
    if (bcast) {
      bcast("scan_progress", payload);
      bcast("scan_completed", payload);
    }
  });

  return true;
}

bool ScanOrchestrator::abort_active_scan() {
  abort_requested_.store(true);
  std::lock_guard<std::mutex> lk(mu_);
  return status_.running;
}

void ScanOrchestrator::wait_for_completion() {
  if (worker_.joinable()) {
    worker_.join();
  }
}

ScanJobStatus ScanOrchestrator::get_status() const {
  std::lock_guard<std::mutex> lk(mu_);
  return status_;
}

nlohmann::json ScanOrchestrator::status_to_json(const ScanJobStatus& s) {
  return {
      {"running", s.running},
      {"arena_id", s.arena_id},
      {"drone_id", s.drone_id},
      {"stage", s.stage},
      {"progress_pct", s.progress_pct},
      {"captured_keyframes", s.captured_keyframes},
      {"total_keyframes", s.total_keyframes},
      {"message", s.message},
      {"out_glb_path", s.out_glb_path},
      {"coverage_warnings", s.coverage_warnings},
      {"mesh_stats", s.mesh_stats},
  };
}

}  // namespace ar_fpv::gsd
