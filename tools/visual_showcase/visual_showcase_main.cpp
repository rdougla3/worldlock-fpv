#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>

#include "ar_fpv/visual_design/worldlock_visual_library.hpp"
#include "kannala_brandt.hpp"
#include "pose_ring_buffer.hpp"
#include "showcase_environment.hpp"
#include "static_mesh_occlusion_provider.hpp"
#include "virtual_entity_geometry.hpp"
#include "vulkan_multiview_pipeline.hpp"
#include "windowed_swapchain_presenter.hpp"

namespace {

using namespace ar_fpv;
using namespace ar_fpv::visual_design;
using namespace ar_fpv::visual_showcase;

KannalaBrandtIntrinsics make_720p_fisheye_intrinsics() {
  KannalaBrandtIntrinsics intr{};
  intr.width = 1280;
  intr.height = 720;
  intr.fx = 611.15;
  intr.fy = 611.15;
  intr.cx = 640.0;
  intr.cy = 360.0;
  intr.k = {-0.018, 0.003, -0.0004, 0.0};
  intr.max_fov_deg = 140.0;
  return intr;
}

// Builds canonical camera pose in ENU looking toward `look_target_enu` with optional optical-axis roll!
Sophus::SE3d make_look_at_cam_pose_enu(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3d& look_target_enu,
    double roll_deg = 0.0) {
  Eigen::Vector3d z_fwd = (look_target_enu - cam_pos_enu);
  if (z_fwd.squaredNorm() < 1e-8) z_fwd = Eigen::Vector3d::UnitX();
  z_fwd.normalize();
  const Eigen::Vector3d world_up =
      (std::abs(z_fwd.z()) < 0.96) ? Eigen::Vector3d(0.0, 0.0, 1.0) : Eigen::Vector3d(0.0, 1.0, 0.0);
  const Eigen::Vector3d x_right = z_fwd.cross(world_up).normalized();
  const Eigen::Vector3d y_down = z_fwd.cross(x_right).normalized();

  Eigen::Matrix3d R_enu_rdf;
  R_enu_rdf.col(0) = x_right;
  R_enu_rdf.col(1) = y_down;
  R_enu_rdf.col(2) = z_fwd;

  const double roll_rad = roll_deg * (std::numbers::pi / 180.0);
  const Sophus::SO3d R_rolled =
      Sophus::SO3d(R_enu_rdf) * Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, roll_rad));
  return Sophus::SE3d(R_rolled.unit_quaternion(), cam_pos_enu);
}

Sophus::SE3d make_gate_pose_enu(double x, double y, double z, double yaw_deg, double pitch_deg = 0.0) {
  const Eigen::Quaterniond q =
      Eigen::AngleAxisd(yaw_deg * (std::numbers::pi / 180.0), Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(pitch_deg * (std::numbers::pi / 180.0), Eigen::Vector3d::UnitY());
  return Sophus::SE3d(q, Eigen::Vector3d(x, y, z));
}

void stamp_panel_banner(
    const KannalaBrandtIntrinsics& intr,
    std::string_view title,
    std::string_view subtitle,
    WorldlockRenderBatch& batch) {
  const float aspect = static_cast<float>(intr.width) / static_cast<float>(intr.height);
  const DualPolarityMaterial hud_m =
      lookup_semantic_material(SemanticTokenId::kNeutralTelemetryHud);
  const DualPolarityMaterial cy_m =
      lookup_semantic_material(SemanticTokenId::kRaceGateActive);

  const float gh1 = 0.022f;
  const float gh2 = 0.0145f;
  const float w1 = ScreenSpaceHudBuilder::measure_vector_text_width_u(title, gh1, aspect);
  const float w2 = ScreenSpaceHudBuilder::measure_vector_text_width_u(subtitle, gh2, aspect);
  const float hw = 0.5f * std::max(w1, w2) + 0.020f;
  const Eigen::Vector2f c(0.03f + hw, 0.062f);

  ScreenSpaceHudBuilder::emit_chamfered_pill_uv(
      batch.screen_hud_tris_uv,
      c,
      hw,
      0.032f,
      aspect,
      hud_m.chassis_rgba(0.86f),
      cy_m.accent_rgba(0.55f));
  ScreenSpaceHudBuilder::emit_vector_text_uv(
      batch.screen_hud_tris_uv,
      Eigen::Vector2f(c.x() - hw + 0.016f, c.y() - 0.010f),
      title,
      gh1,
      aspect,
      cy_m.core_rgba(0.98f),
      0.0f);
  if (!subtitle.empty()) {
    ScreenSpaceHudBuilder::emit_vector_text_uv(
        batch.screen_hud_tris_uv,
        Eigen::Vector2f(c.x() - hw + 0.016f, c.y() + 0.014f),
        subtitle,
        gh2,
        aspect,
        hud_m.core_rgba(0.82f),
        0.0f);
  }
}

class FfmpegMp4Pipe {
 public:
  bool open(const std::string& mp4_path, std::uint32_t w, std::uint32_t h, int fps) {
    std::filesystem::create_directories(std::filesystem::path(mp4_path).parent_path());
    char cmd[1024]{};
    std::snprintf(
        cmd,
        sizeof(cmd),
        "ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgba -s %ux%u -r %d -i - "
        "-c:v libx264 -preset fast -crf 17 -pix_fmt yuv420p \"%s\"",
        w,
        h,
        fps,
        mp4_path.c_str());
#if defined(_WIN32)
    pipe_ = _popen(cmd, "wb");
#else
    pipe_ = popen(cmd, "w");
#endif
    frame_bytes_ = static_cast<std::size_t>(w) * h * 4u;
    return pipe_ != nullptr;
  }

  void write_frame(const std::vector<std::uint8_t>& rgba) {
    if (pipe_ != nullptr && rgba.size() == frame_bytes_) {
      std::fwrite(rgba.data(), 1u, rgba.size(), pipe_);
    }
  }

  void close() {
    if (pipe_ != nullptr) {
#if defined(_WIN32)
      _pclose(pipe_);
#else
      pclose(pipe_);
#endif
      pipe_ = nullptr;
    }
  }

  ~FfmpegMp4Pipe() { close(); }

 private:
  std::FILE* pipe_ = nullptr;
  std::size_t frame_bytes_ = 0;
};

struct SceneMetricRecord {
  std::string scene_id;
  double multiview_gpu_ms = 0.0;
  double ray_lut_gpu_ms = 0.0;
  double total_gpu_ms = 0.0;
  std::size_t opaque_verts = 0;
  std::size_t translucent_verts = 0;
  std::size_t xray_verts = 0;
  std::size_t hud_verts = 0;
};

bool render_batch_on_vulkan(
    VulkanMultiviewPipeline& vk,
    const Sophus::SE3d& T_world_cam,
    const std::vector<std::uint8_t>& bg_rgba8,
    std::span<const Eigen::Vector3f> occ_tris,
    WorldlockRenderBatch& batch,
    std::vector<std::uint8_t>& out_rgba8,
    SceneMetricRecord* out_metric = nullptr,
    WindowedSwapchainPresenter* optional_win = nullptr,
    std::uint64_t t_exp_mid_us = 1000000ULL) {
  std::vector<ColoredVertexEnu> trans_tris;
  std::vector<ColoredVertexEnu> xray_tris;
  batch.finalize_sorted_layers(trans_tris, xray_tris);

  VulkanRenderMetrics vm{};
  if (out_metric != nullptr) {
    // Warmup submit wakes GPU from idle clock after host CPU scene synthesis (matches 120 Hz flight state)
    (void)vk.render_and_readback_rgba8(
        T_world_cam,
        bg_rgba8,
        occ_tris,
        batch.opaque_tris_enu,
        1.0f,
        out_rgba8,
        nullptr,
        trans_tris,
        xray_tris,
        batch.screen_hud_tris_uv);
  }
  if (!vk.render_and_readback_rgba8(
          T_world_cam,
          bg_rgba8,
          occ_tris,
          batch.opaque_tris_enu,
          1.0f,
          out_rgba8,
          &vm,
          trans_tris,
          xray_tris,
          batch.screen_hud_tris_uv)) {
    return false;
  }
  if (optional_win != nullptr) {
    optional_win->present_composited_frame(
        vk.output_rgba_image_handle(), T_world_cam, T_world_cam, t_exp_mid_us);
  }
  if (out_metric != nullptr) {
    out_metric->multiview_gpu_ms = vm.multiview_pass_gpu_ms;
    out_metric->ray_lut_gpu_ms = vm.ray_lut_composite_gpu_ms;
    out_metric->total_gpu_ms = vm.total_gpu_ms;
    out_metric->opaque_verts = batch.opaque_tris_enu.size();
    out_metric->translucent_verts = trans_tris.size();
    out_metric->xray_verts = xray_tris.size();
    out_metric->hud_verts = batch.screen_hud_tris_uv.size();
  }
  return true;
}

// Populates a smooth 3D banked figure-8 / dogfight peer trajectory into `ring`.
StampedPoseState eval_peer_helix_state(
    std::uint64_t t_us,
    const Eigen::Vector3d& anchor_enu,
    double speed_mps,
    double weave_amp_y,
    double weave_freq_rad,
    double climb_amp_z) {
  const double t = static_cast<double>(t_us) * 1e-6;
  const Eigen::Vector3d pos(
      anchor_enu.x() + speed_mps * t,
      anchor_enu.y() + weave_amp_y * std::sin(weave_freq_rad * t),
      anchor_enu.z() + climb_amp_z * std::cos(0.75 * weave_freq_rad * t));
  const Eigen::Vector3d vel(
      speed_mps,
      weave_amp_y * weave_freq_rad * std::cos(weave_freq_rad * t),
      -climb_amp_z * 0.75 * weave_freq_rad * std::sin(0.75 * weave_freq_rad * t));
  // Realistic banked roll proportional to lateral acceleration!
  const double lat_acc = -weave_amp_y * weave_freq_rad * weave_freq_rad * std::sin(weave_freq_rad * t);
  const double bank_rad = std::atan2(-lat_acc, 9.81);
  const double yaw_rad = std::atan2(vel.y(), vel.x());
  const Eigen::Quaterniond q =
      Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(0.28, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(bank_rad, Eigen::Vector3d::UnitX());

  StampedPoseState s{};
  s.t_us = t_us;
  s.T_world_body = Sophus::SE3d(q, pos);
  s.T_world_cam = s.T_world_body;
  s.v_world_enu = vel;
  s.pos_std_m = 0.015f;
  return s;
}

}  // namespace

int main(int argc, char** argv) {
  std::string out_dir = "build/visual_showcase_gallery";
  std::string target_scene = "all";
  std::string rtx_capture_dir =
      "/home/dougl/ar_fpv/sim/grader/generated/isaac_rtx_mapping/captured_rtx_keyframes";
  std::string rtx_glb_path =
      "/home/dougl/ar_fpv/sim/grader/generated/isaac_rtx_mapping/scanned_isaac_rtx_arena.glb";
  bool encode_mp4 = false;
  bool enable_window = false;
  bool list_only = false;

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    if (arg == "--list-scenes") {
      list_only = true;
    } else if (arg == "--encode-mp4") {
      encode_mp4 = true;
    } else if (arg == "--window") {
      enable_window = true;
    } else if (arg == "--out-dir" && i + 1 < argc) {
      out_dir = argv[++i];
    } else if (arg == "--scene" && i + 1 < argc) {
      target_scene = argv[++i];
    } else if (arg == "--rtx-capture-dir" && i + 1 < argc) {
      rtx_capture_dir = argv[++i];
    } else if (arg == "--rtx-glb" && i + 1 < argc) {
      rtx_glb_path = argv[++i];
    }
  }

  if (list_only) {
    std::printf(
        "Worldlock Visual Design Showcase Scenes:\n"
        "  01_gate_variants      : Prototype opaque gate vs. 4 new architectural gate variants\n"
        "  02_race_flight        : High-speed slalom flight, countdown, shockwave clear & racing line\n"
        "  03_lighting_matrix    : Dual-polarity legibility across Daylight Glare, Outdoor & Twilight\n"
        "  04_peer_lod_trails    : Far/Mid/Close LOD, Team/Opponent, 4 trail variants & off-screen cues\n"
        "  05_battle_xray        : Seeker convergence, lead pip, .glb-gated X-Ray reveal & capture zone\n"
        "  06_pickups_spatial    : 6 pickup archetypes, cooldown/respawn & reactive geofence boundary\n"
        "  07_real_rtx           : Composite onto real Isaac Sim 6.0.1 RTX keyframes + scanned .glb\n");
    return 0;
  }

  const KannalaBrandtIntrinsics intr = make_720p_fisheye_intrinsics();
  PyramidMultiviewConfig pyr{};
  pyr.face_resolution = 1024;
  VulkanMultiviewPipeline vk;
  if (!vk.initialize(intr, pyr)) {
    std::fprintf(stderr, "[FAIL] Failed to initialize hardware VulkanMultiviewPipeline\n");
    return 1;
  }

  WindowedSwapchainPresenter win_pres;
  WindowedSwapchainPresenter* win_ptr = nullptr;
  if (enable_window && win_pres.initialize_window(vk, intr.width, intr.height)) {
    win_ptr = &win_pres;
  }

  ShowcasePhysicalArena arena(intr);
  std::filesystem::create_directories(out_dir);
  std::vector<SceneMetricRecord> metrics;

  auto want = [&](std::string_view s) { return target_scene == "all" || target_scene == s; };

  // ==========================================================================
  // SCENE 01: Prototype Legacy Gate vs. 4 New Gate Architectural Variants
  // ==========================================================================
  if (want("01_gate_variants")) {
    const Sophus::SE3d T_cam =
        make_look_at_cam_pose_enu(Eigen::Vector3d(3.2, -0.8, 2.05), Eigen::Vector3d(13.0, -0.6, 2.05));
    std::vector<std::uint8_t> bg;
    arena.render_fisheye_camera_feed_rgba8(T_cam, ShowcaseLightingMode::kStandardOutdoor, {}, bg);

    RaceGateNode gnode{};
    gnode.sequence_index = 0;
    gnode.T_world_gate_enu = make_gate_pose_enu(9.8, -0.6, 1.75, 8.0);
    gnode.half_width_m = 1.65f;
    gnode.half_height_m = 1.55f;
    gnode.grounded = true;
    gnode.animation = EntityAnimationSpec::grounded_default(0);

    const std::uint64_t t_us = 2400000ULL;
    RaceVisualStyleConfig rstyle{};
    const DualPolarityMaterial active_m =
        lookup_semantic_material(SemanticTokenId::kRaceGateActive);

    // Panel A: Legacy flat opaque prototype gate (for direct A/B visual comparison!)
    std::vector<std::uint8_t> img_proto, img_pylon, img_aperture, img_halo_gantry;
    {
      WorldlockRenderBatch b;
      VirtualSceneEntity legacy{};
      legacy.shape_kind = "rect_gate";
      legacy.T_world_entity_enu = gnode.T_world_gate_enu;
      legacy.half_width_m = gnode.half_width_m;
      legacy.half_height_m = gnode.half_height_m;
      legacy.highlight = EntityHighlightState::kNextTarget;
      VirtualEntityGeometryBuilder::append_entity_triangles(legacy, t_us, b.opaque_tris_enu);
      stamp_panel_banner(intr, "BASELINE PROTOTYPE GATE", "FLAT OPAQUE UNSHADED BOXES", b);
      render_batch_on_vulkan(vk, T_cam, bg, arena.occlusion_triangles_enu(), b, img_proto, nullptr, win_ptr, t_us);
      write_rgba8_png(out_dir + "/01a_baseline_prototype_gate.png", intr.width, intr.height, img_proto);
    }
    // Panel B: Hero Precision Aperture (Active 3.9x HDR -> Upcoming 0.86x Standby -> Dormant 0.11x Off!)
    {
      WorldlockRenderBatch b;
      RaceGateNode dorm_g = gnode;
      dorm_g.T_world_gate_enu = make_gate_pose_enu(31.5, -2.5, 1.75, +10.0);
      RaceVisualEffectSystem::emit_single_gate(
          T_cam, t_us, dorm_g, GateVisualVariant::kPrecisionAperture,
          lookup_semantic_material(SemanticTokenId::kRaceGateDormant), 0.0f, 0.0f,
          false, 0.0f, 1.0f, rstyle, b, 0.11f);

      RaceGateNode up_g = gnode;
      up_g.T_world_gate_enu = make_gate_pose_enu(20.5, -1.6, 1.75, -14.0);
      RaceVisualEffectSystem::emit_single_gate(
          T_cam, t_us, up_g, GateVisualVariant::kPrecisionAperture,
          lookup_semantic_material(SemanticTokenId::kRaceGateUpcoming), 0.35f, 0.0f,
          false, 0.0f, 1.0f, rstyle, b, 0.86f);

      RaceGateNode hero_g = gnode;
      hero_g.T_world_gate_enu = make_gate_pose_enu(9.6, -0.5, 1.75, +14.0);
      RaceVisualEffectSystem::emit_single_gate(
          T_cam, t_us, hero_g, GateVisualVariant::kPrecisionAperture, active_m, 1.0f, 0.0f,
          false, 0.0f, 1.0f, rstyle, b, 3.95f);

      SceneMetricRecord mr{"01_precision_aperture_hdr_neon"};
      stamp_panel_banner(
          intr,
          "HERO: PRECISION APERTURE (HDR NEON + ANODIZED COWL)",
          "INTENSITY STATES: ACTIVE 3.9X -> STANDBY 0.86X -> DORMANT 0.11X",
          b);
      render_batch_on_vulkan(vk, T_cam, bg, arena.occlusion_triangles_enu(), b, img_pylon, &mr, win_ptr, t_us);
      metrics.push_back(mr);
      write_rgba8_png(out_dir + "/01b_precision_aperture_hdr_neon.png", intr.width, intr.height, img_pylon);
    }
    // Panel C: Full-Perimeter AeroPylon Tunnel Collar in DRL Crimson-Orange Neon Hue
    {
      WorldlockRenderBatch b;
      RaceVisualStyleConfig drl_style = rstyle;
      drl_style.gate_neon_hue_rgb = Eigen::Vector3f(1.00f, 0.20f, 0.05f);
      RaceGateNode up_g = gnode;
      up_g.T_world_gate_enu = make_gate_pose_enu(21.5, -1.8, 1.75, -14.0);
      RaceVisualEffectSystem::emit_single_gate(
          T_cam, t_us, up_g, GateVisualVariant::kAeroPylon, active_m, 0.35f, 0.0f,
          false, 0.0f, 1.0f, drl_style, b, 0.86f);
      RaceGateNode fg_g = gnode;
      fg_g.T_world_gate_enu = make_gate_pose_enu(9.8, -0.6, 1.75, +12.0);
      RaceVisualEffectSystem::emit_single_gate(
          T_cam, t_us, fg_g, GateVisualVariant::kAeroPylon, active_m, 1.0f, 0.0f,
          false, 0.0f, 1.0f, drl_style, b, 4.10f);
      stamp_panel_banner(
          intr,
          "AERO PYLON TUNNEL (DRL PLASMA RED-ORANGE HUE)",
          "34CM ANODIZED TUNNEL COLLAR + WHITE-HOT CORE & GROUND SPILL",
          b);
      render_batch_on_vulkan(vk, T_cam, bg, arena.occlusion_triangles_enu(), b, img_aperture, nullptr, win_ptr, t_us);
      write_rgba8_png(out_dir + "/01c_aero_pylon_drl_plasma_gate.png", intr.width, intr.height, img_aperture);
    }
    // Panel D: Start/Finish Countdown Gantry + Elevated Dive Halo in background
    {
      WorldlockRenderBatch b;
      RaceGateNode halo_g = gnode;
      halo_g.T_world_gate_enu = make_gate_pose_enu(20.5, +0.9, 3.3, -18.0, -14.0);
      halo_g.half_width_m = 1.75f;
      halo_g.half_height_m = 1.75f;
      halo_g.grounded = false;
      halo_g.ground_elevation_enu_m = 0.0f;
      RaceVisualEffectSystem::emit_single_gate(
          T_cam, t_us, halo_g, GateVisualVariant::kDiveHalo,
          lookup_semantic_material(SemanticTokenId::kRaceGateUpcoming), 0.35f, 0.0f,
          false, 0.0f, 1.0f, rstyle, b, 0.92f);
      RaceVisualEffectSystem::emit_single_gate(
          T_cam, t_us, gnode, GateVisualVariant::kStartFinishGantry, active_m, 1.0f, 0.0f,
          true, 2.2f, 0.0f, rstyle, b, 3.85f);
      stamp_panel_banner(
          intr,
          "START GANTRY COUNTDOWN + TURBINE DIVE HALO",
          "ANODIZED ARCH, 5 HDR RED PODS, SHUTTER & TURBINE SHROUD",
          b);
      render_batch_on_vulkan(vk, T_cam, bg, arena.occlusion_triangles_enu(), b, img_halo_gantry, nullptr, win_ptr, t_us);
      write_rgba8_png(out_dir + "/01d_start_gantry_and_dive_halo.png", intr.width, intr.height, img_halo_gantry);
    }

    const auto grid =
        compose_2x2_grid_rgba8(intr.width, intr.height, img_proto, img_pylon, img_aperture, img_halo_gantry);
    write_rgba8_png(out_dir + "/01_gate_variants_2x2_comparison.png", intr.width * 2u, intr.height * 2u, grid);
    std::printf("  [Showcase 01] Rendered 01_gate_variants_2x2_comparison.png\n");
  }

  // ==========================================================================
  // SCENE 02: High-Speed Race Flight, Portal Shockwave & State Handoff (.mp4 + keyframes)
  // ==========================================================================
  if (want("02_race_flight")) {
    RaceCourseGameplayState rstate{};
    rstate.total_laps = 3;
    rstate.current_lap = 2;
    rstate.ego_position = 1;
    rstate.total_racers = 4;

    auto mk_gate = [](int seq, double x, double y, double z, double yaw, bool start, bool ring) {
      RaceGateNode g{};
      g.sequence_index = seq;
      g.T_world_gate_enu = make_gate_pose_enu(x, y, z, yaw);
      g.half_width_m = ring ? 1.75f : 1.65f;
      g.half_height_m = ring ? 1.75f : 1.55f;
      g.is_start_finish = start;
      g.is_dive_ring = ring;
      g.grounded = !ring;
      g.animation = ring ? EntityAnimationSpec::floating_default(seq)
                         : EntityAnimationSpec::grounded_default(seq);
      return g;
    };
    rstate.gates = {
        mk_gate(0, 8.0, 0.0, 1.75, 0.0, true, false),
        mk_gate(1, 17.5, -1.6, 1.75, -14.0, false, false),
        mk_gate(2, 27.5, +1.8, 3.10, +18.0, false, true),
        mk_gate(3, 38.0, -0.8, 1.75, -8.0, false, false),
    };

    RaceVisualStyleConfig rstyle{};
    rstyle.show_exit_flow_chevrons = true;
    rstyle.show_racing_line_ribbon = true;
    rstyle.show_screen_space_guidance = true;

    FfmpegMp4Pipe mp4;
    if (encode_mp4) {
      mp4.open(out_dir + "/02_race_flight_handoff_and_shockwave.mp4", intr.width, intr.height, 60);
    }

    // Build a C^1 Catmull-Rom 3D flight spline that genuinely threads through every gate aperture
    // (including climbing cleanly through the elevated DiveHalo at (27.5, +1.8, 3.10))!
    const std::vector<Eigen::Vector3d> flight_wps = {
        {1.8, +0.00, 1.72},   // Pre-start hover / launch
        {4.5, +0.05, 1.74},   // Launch acceleration into Start Gantry
        {8.0, +0.12, 1.82},   // Gate 0 (Start Gantry center = 8.0, 0.0, 1.75)
        {12.8, -0.75, 1.78},  // Mid-slalom transition
        {17.5, -1.45, 1.84},  // Gate 1 (AeroPylon center = 17.5, -1.6, 1.75)
        {22.4, +0.15, 2.52},  // Pull-up climb toward DiveHalo
        {27.5, +1.72, 3.14},  // Gate 2 (DiveHalo center = 27.5, +1.8, 3.10 — dead inside ring!)
        {32.8, +0.60, 2.45},  // Dive exit toward Gate 3
        {38.0, -0.72, 1.80},  // Gate 3 (AeroPylon center = 38.0, -0.8, 1.75)
        {43.5, -1.10, 1.82},  // Follow-through runout
    };

    auto eval_flight_spline = [&](double u_clamped) -> Eigen::Vector3d {
      const int max_seg = static_cast<int>(flight_wps.size()) - 2;
      const double s_scaled = std::clamp(u_clamped, 0.0, 1.0) * static_cast<double>(max_seg);
      const int i1 = std::clamp(static_cast<int>(std::floor(s_scaled)), 0, max_seg - 1);
      const double t = s_scaled - static_cast<double>(i1);
      const Eigen::Vector3d& p0 = flight_wps[static_cast<std::size_t>(std::max(0, i1 - 1))];
      const Eigen::Vector3d& p1 = flight_wps[static_cast<std::size_t>(i1)];
      const Eigen::Vector3d& p2 = flight_wps[static_cast<std::size_t>(i1 + 1)];
      const Eigen::Vector3d& p3 =
          flight_wps[static_cast<std::size_t>(std::min(static_cast<int>(flight_wps.size()) - 1, i1 + 2))];
      const double t2 = t * t;
      const double t3 = t2 * t;
      return 0.5 * ((2.0 * p1) +
                    (-p0 + p2) * t +
                    (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                    (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
    };

    auto eval_ego_pos_at_time = [&](double ts) -> Eigen::Vector3d {
      if (ts <= 0.35) {
        // Staging / countdown creep before GO!
        return eval_flight_spline(0.04 * (ts / 0.35));
      }
      const double flight_u = 0.04 + 0.94 * std::clamp((ts - 0.35) / 2.15, 0.0, 1.0);
      return eval_flight_spline(flight_u);
    };

    // Real 6-DoF sub-frame portal plane + aperture intersection state (never advances on a miss!)
    rstate.active_gate_seq = 0;
    rstate.last_traversal.reset();
    bool has_prev_pos = false;
    Eigen::Vector3d prev_ego_pos = Eigen::Vector3d::Zero();
    std::uint64_t prev_t_us = 1000000ULL;
    const std::array<float, 4> ref_splits_delta = {-0.142f, -0.218f, -0.305f, -0.340f};

    const int total_frames = encode_mp4 ? 150 : 4;  // 2.5 s @ 60 FPS
    for (int f = 0; f < total_frames; ++f) {
      const double t_s = encode_mp4 ? (static_cast<double>(f) / 60.0)
                                    : (0.25 + 0.65 * static_cast<double>(f));
      const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(std::llround(t_s * 1e6));

      const Eigen::Vector3d ego_pos = eval_ego_pos_at_time(t_s);
      const Eigen::Vector3d pos_ahead = eval_ego_pos_at_time(t_s + 0.22);
      const Eigen::Vector3d pos_prev_dt = eval_ego_pos_at_time(std::max(0.0, t_s - 0.05));
      const Eigen::Vector3d pos_next_dt = eval_ego_pos_at_time(t_s + 0.05);
      const Eigen::Vector3d vel_est = (pos_next_dt - pos_prev_dt) / 0.10;
      const Eigen::Vector3d acc_est = (pos_next_dt - 2.0 * ego_pos + pos_prev_dt) / (0.05 * 0.05);
      // Coordinated bank roll from true lateral acceleration!
      Eigen::Vector3d horiz_tan(vel_est.x(), vel_est.y(), 0.0);
      if (horiz_tan.squaredNorm() < 1e-6) horiz_tan = Eigen::Vector3d::UnitX();
      horiz_tan.normalize();
      const Eigen::Vector3d horiz_left(-horiz_tan.y(), horiz_tan.x(), 0.0);
      const double lat_acc = acc_est.dot(horiz_left);
      const double roll_deg =
          std::clamp(-std::atan2(lat_acc, 9.81) * (180.0 / std::numbers::pi), -38.0, +38.0);

      rstate.race_go_exp_us = 1350000ULL;
      if (t_s < 0.35) {
        rstate.phase = RaceLifecyclePhase::kCountdown;
        rstate.countdown_remaining_s = static_cast<float>((0.35 - t_s) * 8.5);
      } else {
        rstate.phase = RaceLifecyclePhase::kRacing;
        // Step sub-frame 6-DoF portal crossing detector from prev_ego_pos -> ego_pos
        if (has_prev_pos && rstate.active_gate_seq < static_cast<int>(rstate.gates.size())) {
          // Check across sub-steps so even coarse 4-frame still mode catches all intermediate clears!
          constexpr int kSubSteps = 24;
          for (int s = 0; s < kSubSteps; ++s) {
            if (rstate.active_gate_seq >= static_cast<int>(rstate.gates.size())) break;
            const double a0 = static_cast<double>(s) / kSubSteps;
            const double a1 = static_cast<double>(s + 1) / kSubSteps;
            const double ts0 = (static_cast<double>(prev_t_us - 1000000ULL) * 1e-6) * (1.0 - a0) + t_s * a0;
            const double ts1 = (static_cast<double>(prev_t_us - 1000000ULL) * 1e-6) * (1.0 - a1) + t_s * a1;
            const Eigen::Vector3d p0 = eval_ego_pos_at_time(ts0);
            const Eigen::Vector3d p1 = eval_ego_pos_at_time(ts1);

            const auto& active_g = rstate.gates[static_cast<std::size_t>(rstate.active_gate_seq)];
            const Sophus::SE3d T_gw = active_g.T_world_gate_enu.inverse();
            const Eigen::Vector3d l0 = T_gw * p0;
            const Eigen::Vector3d l1 = T_gw * p1;
            if (l0.x() < 0.0 && l1.x() >= 0.0) {
              const double frac = -l0.x() / std::max(1e-9, l1.x() - l0.x());
              const Eigen::Vector3d l_cross = l0 + frac * (l1 - l0);
              const float ny = static_cast<float>(l_cross.y()) / active_g.half_width_m;
              const float nz = static_cast<float>(l_cross.z()) / active_g.half_height_m;
              const bool inside_aperture =
                  active_g.is_dive_ring
                      ? ((ny * ny + nz * nz) <= 1.0f)
                      : (std::abs(ny) <= 1.0f && std::abs(nz) <= 1.0f);
              if (inside_aperture) {
                const double t_cross_s = ts0 + frac * (ts1 - ts0);
                const int cleared_seq = rstate.active_gate_seq;
                rstate.last_traversal = GateTraversalEvent{
                    .gate_seq = cleared_seq,
                    .t_cross_exp_us =
                        1000000ULL + static_cast<std::uint64_t>(std::llround(t_cross_s * 1e6)),
                    .portal_offset_yz_m =
                        Eigen::Vector2f(static_cast<float>(l_cross.y()), static_cast<float>(l_cross.z())),
                    .crossing_speed_mps = static_cast<float>(vel_est.norm()),
                    .split_delta_s = ref_splits_delta[static_cast<std::size_t>(cleared_seq % 4)],
                    .has_split_delta = true,
                    .is_personal_best = (cleared_seq >= 1),
                };
                rstate.active_gate_seq =
                    (cleared_seq + 1) % static_cast<int>(rstate.gates.size());
              }
            }
          }
        }
      }
      has_prev_pos = true;
      prev_ego_pos = ego_pos;
      prev_t_us = t_us;

      const Sophus::SE3d T_cam = make_look_at_cam_pose_enu(ego_pos, pos_ahead, roll_deg);

      std::vector<std::uint8_t> bg, out_img;
      arena.render_fisheye_camera_feed_rgba8(T_cam, ShowcaseLightingMode::kStandardOutdoor, {}, bg);

      WorldlockRenderBatch b;
      RaceVisualEffectSystem::emit_course_effects(T_cam, intr, t_us, rstate, rstyle, b);

      SceneMetricRecord mr{"02_race_flight"};
      render_batch_on_vulkan(vk, T_cam, bg, arena.occlusion_triangles_enu(), b, out_img, &mr, win_ptr, t_us);
      if (f == (encode_mp4 ? (total_frames - 15) : (total_frames - 1))) metrics.push_back(mr);
      if (encode_mp4) mp4.write_frame(out_img);

      // Save key diagnostic frames: (1) Gantry Countdown, (2) Portal Shockwave & Handoff, (3) Banked Dive Halo + PB
      if ((!encode_mp4 && f == 0) || (encode_mp4 && f == 12)) {
        write_rgba8_png(out_dir + "/02a_race_countdown_shutter.png", intr.width, intr.height, out_img);
      } else if ((!encode_mp4 && f == 1) || (encode_mp4 && f == 57)) {
        write_rgba8_png(out_dir + "/02b_race_portal_shockwave_handoff.png", intr.width, intr.height, out_img);
      } else if ((!encode_mp4 && f == 3) || (encode_mp4 && f == 106)) {
        write_rgba8_png(out_dir + "/02c_race_dive_halo_and_pb_hud.png", intr.width, intr.height, out_img);
      }
    }
    mp4.close();
    std::printf("  [Showcase 02] Rendered race flight keyframes%s\n", encode_mp4 ? " + MP4" : "");
  }

  // ==========================================================================
  // SCENE 03: Ambient Lighting & Glare Legibility Matrix (Bright Glare vs. Outdoor vs. Twilight)
  // ==========================================================================
  if (want("03_lighting_matrix")) {
    const Sophus::SE3d T_cam =
        make_look_at_cam_pose_enu(Eigen::Vector3d(3.5, 1.0, 2.1), Eigen::Vector3d(18.0, 2.4, 2.4));

    auto render_for_env = [&](ShowcaseLightingMode lm,
                              AmbientExposureProfile prof,
                              std::string_view label,
                              std::vector<std::uint8_t>& out_img) {
      PoseRingBuffer peer_ring(256, 30000);
      for (std::uint64_t t = 500000ULL; t <= 2200000ULL; t += 10000ULL) {
        peer_ring.push_state(eval_peer_helix_state(t, Eigen::Vector3d(-8.0, 1.8, 2.6), 14.5, 2.1, 2.4, 0.35));
      }
      const std::uint64_t t_now = 2100000ULL;
      const auto pqr = peer_ring.query_pose_at(t_now);
      const std::array<PhysicalQuadInFeed, 1> phys_q = {{
          {pqr.state.T_world_body.translation(), pqr.state.T_world_body.unit_quaternion(), true,
           Eigen::Vector3f(0.95f, 0.15f, 0.66f)}}};

      std::vector<std::uint8_t> bg;
      arena.render_fisheye_camera_feed_rgba8(T_cam, lm, phys_q, bg);

      WorldlockRenderBatch b;
      // Active HDR Neon PrecisionAperture + Upcoming Standby gate + SpeedBoost pickup + Rival contrail
      RaceGateNode g{};
      g.T_world_gate_enu = make_gate_pose_enu(12.2, 1.8, 1.75, -14.0);
      g.grounded = true;
      RaceVisualStyleConfig rs{};
      rs.exposure_profile = prof;
      rs.standard_gate_variant = GateVisualVariant::kPrecisionAperture;
      RaceGateNode g_up = g;
      g_up.T_world_gate_enu = make_gate_pose_enu(23.5, 3.2, 1.75, +12.0);
      RaceVisualEffectSystem::emit_single_gate(
          T_cam, t_now, g_up, GateVisualVariant::kPrecisionAperture,
          lookup_semantic_material(SemanticTokenId::kRaceGateUpcoming, prof),
          0.35f, 0.0f, false, 0.0f, 1.0f, rs, b, 0.86f);
      RaceVisualEffectSystem::emit_single_gate(
          T_cam, t_now, g, GateVisualVariant::kPrecisionAperture,
          lookup_semantic_material(SemanticTokenId::kRaceGateActive, prof),
          1.0f, 0.0f, false, 0.0f, 1.0f, rs, b, 3.95f);

      PickupVisualNode pk{};
      pk.archetype = PickupArchetype::kSpeedBoost;
      pk.T_world_pickup_enu = make_gate_pose_enu(9.2, -1.3, 1.45, 12.0);
      PickupAndSpatialVisualSystem::emit_pickup_node(T_cam, t_now, pk, prof, b);

      PeerGraphicsConfig pcfg{};
      pcfg.enabled = true;
      PeerOverlayFrameContext pctx{T_cam, intr, t_now, &pcfg, nullptr};
      ResolvedPeerTargetView pv{};
      pv.peer_id = "VIPER";
      pv.pose_buffer = &peer_ring;
      pv.pose_available = true;
      pv.fused_com_enu_m = pqr.state.T_world_body.translation();
      pv.velocity_enu_mps = pqr.state.v_world_enu;
      pv.range_m = (pv.fused_com_enu_m - T_cam.translation()).norm();
      pv.accent_rgb = Eigen::Vector3f(0.95f, 0.15f, 0.66f);

      PeerVisualStyleConfig ps{};
      ps.exposure_profile = prof;
      PeerWakeTrailOverlayEffect wake_fx(ps);
      AdaptivePeerSpatialIndicatorEffect ind_fx(ps);
      ind_fx.set_peer_metadata("VIPER", {.callsign = "VIPER", .relation = PeerRelation::kOpponent, .race_position = 1});
      const std::array<ResolvedPeerTargetView, 1> pviews = {pv};
      wake_fx.emit_quads(pctx, pviews, b.translucent_quads_enu);
      ind_fx.emit_quads(pctx, pviews, b.translucent_quads_enu);

      stamp_panel_banner(intr, label, exposure_profile_to_string(prof), b);
      render_batch_on_vulkan(vk, T_cam, bg, arena.occlusion_triangles_enu(), b, out_img, nullptr, win_ptr, t_now);
    };

    std::vector<std::uint8_t> img_glare, img_std, img_twi, img_comp;
    render_for_env(ShowcaseLightingMode::kBrightDaylightGlare, AmbientExposureProfile::kBrightDaylightGlare,
                   "BRIGHT SKY & SUN GLARE (Y ~ 0.92)", img_glare);
    render_for_env(ShowcaseLightingMode::kStandardOutdoor, AmbientExposureProfile::kStandardOutdoor,
                   "STANDARD OUTDOOR FOLIAGE & TARMAC", img_std);
    render_for_env(ShowcaseLightingMode::kTwilightHangar, AmbientExposureProfile::kTwilightHangar,
                   "TWILIGHT HANGAR LOW-LIGHT (Y ~ 0.08)", img_twi);
    render_for_env(ShowcaseLightingMode::kBrightDaylightGlare, AmbientExposureProfile::kHighContrastCompetitive,
                   "HIGH-CONTRAST TOURNAMENT PROFILE", img_comp);

    write_rgba8_png(out_dir + "/03a_lighting_bright_glare.png", intr.width, intr.height, img_glare);
    write_rgba8_png(out_dir + "/03b_lighting_twilight_hangar.png", intr.width, intr.height, img_twi);
    const auto grid =
        compose_2x2_grid_rgba8(intr.width, intr.height, img_glare, img_std, img_twi, img_comp);
    write_rgba8_png(out_dir + "/03_lighting_legibility_2x2_matrix.png", intr.width * 2u, intr.height * 2u, grid);
    std::printf("  [Showcase 03] Rendered 03_lighting_legibility_2x2_matrix.png\n");
  }

  // ==========================================================================
  // SCENE 04: Peer Distance LOD Continuum, Team/Rival, 4 Trail Variants & Off-Screen Cues
  // ==========================================================================
  if (want("04_peer_lod_trails")) {
    const Sophus::SE3d T_cam =
        make_look_at_cam_pose_enu(Eigen::Vector3d(2.0, 0.0, 2.2), Eigen::Vector3d(24.0, 0.0, 2.5));
    const std::uint64_t t_now = 2400000ULL;

    // 4 simultaneous peers:
    //  1) Close Rival (5.2 m, right in front — unobtrusive wing-flank ticks + TwinWingtipVortex!)
    //  2) Mid Friendly Wingman (13.5 m, left — overhead protective cobalt chevron + AeroContrail!)
    //  3) Mid Boosting Leader (16.5 m, right — Gold P1 split-diamond + AfterburnerPlasma + BoostSurge ring!)
    //  4) Far Rival (34.0 m, upper-center — closed constant-angular diamond + TelemetryGhostTape!)
    //  5) Off-Screen Rear Chaser (-6.0 m behind on right flank — triggers `>>` rear-chase HUD chevron!)
    PoseRingBuffer r_close(256, 30000), r_ally(256, 30000), r_boost(256, 30000), r_far(256, 30000), r_behind(256, 30000);
    for (std::uint64_t t = 600000ULL; t <= t_now; t += 10000ULL) {
      r_close.push_state(eval_peer_helix_state(t, Eigen::Vector3d(-19.5, -0.4, 2.0), 11.2, 1.3, 3.2, 0.25));
      r_ally.push_state(eval_peer_helix_state(t, Eigen::Vector3d(-11.0, +4.2, 2.8), 11.0, 1.1, 2.1, 0.20));
      r_boost.push_state(eval_peer_helix_state(t, Eigen::Vector3d(-12.5, -4.6, 3.1), 13.0, 1.5, 2.6, 0.30));
      r_far.push_state(eval_peer_helix_state(t, Eigen::Vector3d(+8.0, +1.2, 4.6), 11.5, 2.2, 1.8, 0.35));
      r_behind.push_state(eval_peer_helix_state(t, Eigen::Vector3d(-24.0, -5.5, 2.3), 8.5, 0.5, 1.5, 0.10));
    }

    auto mk_view = [&](std::string id, const PoseRingBuffer& rb, Eigen::Vector3f rgb) {
      const auto qr = rb.query_pose_at(t_now);
      ResolvedPeerTargetView v{};
      v.peer_id = std::move(id);
      v.pose_buffer = &rb;
      v.pose_available = true;
      v.fused_com_enu_m = qr.state.T_world_body.translation();
      v.velocity_enu_mps = qr.state.v_world_enu;
      v.range_m = (v.fused_com_enu_m - T_cam.translation()).norm();
      v.accent_rgb = rgb;
      return v;
    };

    const std::array<ResolvedPeerTargetView, 5> views = {{
        mk_view("RAZOR", r_close, {0.95f, 0.15f, 0.66f}),
        mk_view("ECHO", r_ally, {0.22f, 0.76f, 0.98f}),
        mk_view("APEX", r_boost, {0.98f, 0.80f, 0.10f}),
        mk_view("GHOST", r_far, {0.68f, 0.42f, 1.00f}),
        mk_view("BANDIT", r_behind, {1.00f, 0.24f, 0.34f}),
    }};

    std::vector<PhysicalQuadInFeed> phys;
    for (std::size_t i = 0; i < 4; ++i) {
      phys.push_back({views[i].fused_com_enu_m, Eigen::Quaterniond::Identity(), true, views[i].accent_rgb});
    }
    std::vector<std::uint8_t> bg, out_img;
    arena.render_fisheye_camera_feed_rgba8(T_cam, ShowcaseLightingMode::kStandardOutdoor, phys, bg);

    PeerVisualStyleConfig pstyle{};
    PeerWakeTrailOverlayEffect wake_fx(pstyle);
    AdaptivePeerSpatialIndicatorEffect ind_fx(pstyle);

    std::unordered_map<std::string, PeerVisualMetadata> meta_map;
    meta_map["RAZOR"] = {
        .callsign = "RAZOR",
        .relation = PeerRelation::kOpponent,
        .race_position = 3,
        .trail_variant_override = PeerTrailVariant::kTwinWingtipVortex,
        .has_trail_override = true,
    };
    meta_map["ECHO"] = {
        .callsign = "ALLY ECHO",
        .relation = PeerRelation::kFriendly,
        .trail_variant_override = PeerTrailVariant::kAeroContrail,
        .has_trail_override = true,
    };
    meta_map["APEX"] = {
        .callsign = "APEX",
        .relation = PeerRelation::kRaceLeader,
        .race_position = 1,
        .trail_variant_override = PeerTrailVariant::kAfterburnerPlasma,
        .has_trail_override = true,
        .active_event = PeerInteractionEventKind::kBoostSurge,
        .event_start_t_us = t_now - 320000ULL,
    };
    meta_map["GHOST"] = {
        .callsign = "GHOST",
        .relation = PeerRelation::kOpponent,
        .race_position = 4,
        .trail_variant_override = PeerTrailVariant::kTelemetryGhostTape,
        .has_trail_override = true,
    };
    meta_map["BANDIT"] = {
        .callsign = "BANDIT",
        .relation = PeerRelation::kOpponent,
        .incoming_threat_to_ego = true,
    };
    for (const auto& [k, m] : meta_map) {
      wake_fx.set_peer_metadata(k, m);
      ind_fx.set_peer_metadata(k, m);
    }

    PeerGraphicsConfig pcfg{};
    pcfg.enabled = true;
    PeerOverlayFrameContext pctx{T_cam, intr, t_now, &pcfg, nullptr};

    WorldlockRenderBatch b;
    wake_fx.emit_quads(pctx, views, b.translucent_quads_enu);
    ind_fx.emit_quads(pctx, views, b.translucent_quads_enu);
    emit_offscreen_peer_indicators_uv(T_cam, intr, t_now, views, meta_map, pstyle, b.screen_hud_tris_uv);
    stamp_panel_banner(
        intr,
        "PEER LOD CONTINUUM & 4 TRAIL VARIANTS",
        "CLOSE FLANK PIPS | MID ALLY & PLASMA BOOST | FAR DIAMOND | REAR >> THREAT",
        b);

    SceneMetricRecord mr{"04_peer_lod_trails"};
    render_batch_on_vulkan(vk, T_cam, bg, arena.occlusion_triangles_enu(), b, out_img, &mr, win_ptr, t_now);
    metrics.push_back(mr);
    write_rgba8_png(out_dir + "/04_peer_lod_and_trail_variants.png", intr.width, intr.height, out_img);

    if (encode_mp4) {
      FfmpegMp4Pipe mp4_peer;
      mp4_peer.open(out_dir + "/04_peer_dogfight_lod_and_trails.mp4", intr.width, intr.height, 60);
      PoseRingBuffer m_close(512, 30000), m_ally(512, 30000), m_boost(512, 30000), m_far(512, 30000), m_behind(512, 30000);
      for (std::uint64_t t = 200000ULL; t <= 4200000ULL; t += 10000ULL) {
        m_close.push_state(eval_peer_helix_state(t, Eigen::Vector3d(-19.5, -0.4, 2.0), 11.2, 1.4, 3.2, 0.28));
        m_ally.push_state(eval_peer_helix_state(t, Eigen::Vector3d(-11.0, +4.2, 2.8), 11.0, 1.1, 2.1, 0.22));
        m_boost.push_state(eval_peer_helix_state(t, Eigen::Vector3d(-12.5, -4.6, 3.1), 13.0, 1.6, 2.6, 0.32));
        m_far.push_state(eval_peer_helix_state(t, Eigen::Vector3d(+8.0, +1.2, 4.6), 11.5, 2.2, 1.8, 0.35));
        m_behind.push_state(eval_peer_helix_state(t, Eigen::Vector3d(-26.0, -4.5, 2.3), 14.5, 0.6, 1.5, 0.12));
      }
      for (int f = 0; f < 100; ++f) {
        const double ts = 1.9 + static_cast<double>(f) / 60.0;
        const std::uint64_t tu = static_cast<std::uint64_t>(std::llround(ts * 1e6));
        const Sophus::SE3d Tc = make_look_at_cam_pose_enu(
            Eigen::Vector3d(2.0 + 9.5 * (ts - 1.9), 0.3 * std::sin(ts * 2.0), 2.2),
            Eigen::Vector3d(24.0 + 9.5 * (ts - 1.9), 0.0, 2.5),
            8.0 * std::sin(ts * 2.4));
        auto mv = [&](std::string id, const PoseRingBuffer& rb, Eigen::Vector3f rgb) {
          const auto qr = rb.query_pose_at(tu);
          ResolvedPeerTargetView v{};
          v.peer_id = std::move(id);
          v.pose_buffer = &rb;
          v.pose_available = true;
          v.fused_com_enu_m = qr.state.T_world_body.translation();
          v.velocity_enu_mps = qr.state.v_world_enu;
          v.range_m = (v.fused_com_enu_m - Tc.translation()).norm();
          v.accent_rgb = rgb;
          return v;
        };
        const std::array<ResolvedPeerTargetView, 5> mviews = {{
            mv("RAZOR", m_close, {0.95f, 0.15f, 0.66f}),
            mv("ECHO", m_ally, {0.22f, 0.76f, 0.98f}),
            mv("APEX", m_boost, {0.98f, 0.80f, 0.10f}),
            mv("GHOST", m_far, {0.68f, 0.42f, 1.00f}),
            mv("BANDIT", m_behind, {1.00f, 0.24f, 0.34f}),
        }};
        std::vector<PhysicalQuadInFeed> mphys;
        for (const auto& v : mviews) {
          mphys.push_back({v.fused_com_enu_m, Eigen::Quaterniond::Identity(), true, v.accent_rgb});
        }
        std::vector<std::uint8_t> mbg, mout;
        arena.render_fisheye_camera_feed_rgba8(Tc, ShowcaseLightingMode::kStandardOutdoor, mphys, mbg);
        PeerOverlayFrameContext mpctx{Tc, intr, tu, &pcfg, nullptr};
        WorldlockRenderBatch mb;
        wake_fx.emit_quads(mpctx, mviews, mb.translucent_quads_enu);
        ind_fx.emit_quads(mpctx, mviews, mb.translucent_quads_enu);
        emit_offscreen_peer_indicators_uv(Tc, intr, tu, mviews, meta_map, pstyle, mb.screen_hud_tris_uv);
        render_batch_on_vulkan(vk, Tc, mbg, arena.occlusion_triangles_enu(), mb, mout, nullptr, win_ptr, tu);
        mp4_peer.write_frame(mout);
      }
      mp4_peer.close();
    }
    std::printf("  [Showcase 04] Rendered 04_peer_lod_and_trail_variants.png%s\n",
                encode_mp4 ? " + MP4" : "");
  }

  // ==========================================================================
  // SCENE 05: Battle Mode Lock Seeker, .glb Behind-Wall X-Ray Reveal & Combat (.mp4 + keyframes)
  // ==========================================================================
  if (want("05_battle_xray")) {
    // Peer A ("KESTREL"): In open view acquiring -> full weapon lock + shield impact!
    // Peer B ("PHANTOM"): Flying across the concrete portico pillar & hangar wall (X=22, Y=5.2..8.0)
    //   so half/all of PHANTOM is occluded behind `.glb` concrete and revealed via Sonar X-Ray!
    PoseRingBuffer r_lock(512, 30000), r_xray(512, 30000);
    for (std::uint64_t t = 200000ULL; t <= 4000000ULL; t += 10000ULL) {
      r_lock.push_state(eval_peer_helix_state(t, Eigen::Vector3d(12.5, -0.5, 2.5), 3.5, 1.4, 2.2, 0.3));
      r_xray.push_state(eval_peer_helix_state(t, Eigen::Vector3d(18.5, +7.6, 2.4), 3.4, 1.6, 1.6, 0.25));
    }

    FfmpegMp4Pipe mp4;
    if (encode_mp4) {
      mp4.open(out_dir + "/05_battle_seeker_and_sonar_xray.mp4", intr.width, intr.height, 60);
    }

    const int total_frames = encode_mp4 ? 120 : 2;
    for (int f = 0; f < total_frames; ++f) {
      const double t_s = encode_mp4 ? (1.0 + static_cast<double>(f) / 60.0)
                                    : (1.35 + 0.95 * static_cast<double>(f));
      const std::uint64_t t_us = static_cast<std::uint64_t>(std::llround(t_s * 1e6));

      const Sophus::SE3d T_cam = make_look_at_cam_pose_enu(
          Eigen::Vector3d(4.0 + 1.8 * (t_s - 1.0), 1.5, 2.15),
          Eigen::Vector3d(20.0, 2.6, 2.35),
          5.0 * std::sin(t_s * 2.5));

      const auto q_l = r_lock.query_pose_at(t_us);
      const auto q_x = r_xray.query_pose_at(t_us);

      const std::array<PhysicalQuadInFeed, 2> phys = {{
          {q_l.state.T_world_body.translation(), q_l.state.T_world_body.unit_quaternion(), true,
           {0.95f, 0.18f, 0.55f}},
          {q_x.state.T_world_body.translation(), q_x.state.T_world_body.unit_quaternion(), true,
           {1.00f, 0.42f, 0.16f}},
      }};
      std::vector<std::uint8_t> bg, out_img;
      arena.render_fisheye_camera_feed_rgba8(T_cam, ShowcaseLightingMode::kStandardOutdoor, phys, bg);

      EgoGameplayOverlayState gp{};
      gp.effects_enabled = true;
      gp.ability_trigger_active = true;
      gp.ammo_remaining = 3;
      const float lock_prog = static_cast<float>(std::clamp((t_s - 1.05) / 0.85, 0.0, 1.0));
      const bool locked = (lock_prog >= 0.999f);
      gp.peer_directives["KESTREL"] = {
          .allow_trail = true,
          .allow_reticle = true,
          .targetable = true,
          .lock_state = locked ? PeerLockVisualState::kLocked : PeerLockVisualState::kAcquiring,
          .lock_progress_01 = lock_prog,
      };
      gp.peer_directives["PHANTOM"] = {
          .allow_trail = true,
          .allow_reticle = true,
          .targetable = true,
          .lock_state = PeerLockVisualState::kOccludedHold,
          .lock_progress_01 = 0.65f,
      };

      ResolvedPeerTargetView v_l{};
      v_l.peer_id = "KESTREL";
      v_l.pose_buffer = &r_lock;
      v_l.pose_available = true;
      v_l.fused_com_enu_m = q_l.state.T_world_body.translation();
      v_l.velocity_enu_mps = q_l.state.v_world_enu;
      v_l.range_m = (v_l.fused_com_enu_m - T_cam.translation()).norm();
      v_l.accent_rgb = {0.95f, 0.18f, 0.55f};
      v_l.directive = &gp.peer_directives["KESTREL"];

      ResolvedPeerTargetView v_x{};
      v_x.peer_id = "PHANTOM";
      v_x.pose_buffer = &r_xray;
      v_x.pose_available = true;
      v_x.fused_com_enu_m = q_x.state.T_world_body.translation();
      v_x.velocity_enu_mps = q_x.state.v_world_enu;
      v_x.range_m = (v_x.fused_com_enu_m - T_cam.translation()).norm();
      v_x.accent_rgb = {1.00f, 0.42f, 0.16f};
      v_x.occluded_by_static_mesh = true;
      v_x.directive = &gp.peer_directives["PHANTOM"];

      const std::array<ResolvedPeerTargetView, 2> pviews = {v_l, v_x};
      PeerGraphicsConfig pcfg{};
      pcfg.enabled = true;
      PeerOverlayFrameContext pctx{T_cam, intr, t_us, &pcfg, &gp};

      BattleVisualGameplayState bstate{};
      bstate.shield_01 = locked ? 0.72f : 0.94f;
      bstate.hull_01 = 0.88f;
      bstate.ordnance_charges = locked ? 2 : 3;
      bstate.ordnance_max_charges = 4;
      bstate.sonar_reveal_active = true;
      bstate.t_sonar_activated_exp_us = 950000ULL;
      bstate.sonar_duration_s = 4.5f;
      bstate.sonar_pulse_origin_enu_m = Eigen::Vector3d(6.0, 1.5, 0.0);

      bstate.capture_zones.push_back({
          .label = "ZONE ALPHA",
          .base_center_enu_m = Eigen::Vector3d(17.0, -4.6, 0.0),
          .radius_m = 3.2f,
          .cylinder_height_m = 2.4f,
          .owner = CaptureZoneOwner::kFriendly,
          .capture_progress_01 = 0.75f,
      });
      bstate.active_statuses = {
          {"SONAR X-RAY", SemanticTokenId::kBattleSonarXray, static_cast<float>(3.8 - (t_s - 1.0)), 4.0f},
          {"AEGIS OVERCHARGE", SemanticTokenId::kBattleShield, static_cast<float>(1.2 - 0.3 * (t_s - 1.0)), 5.0f},
      };

      if (t_s >= 2.05) {
        bstate.eliminations.push_back({
            .origin_enu_m = Eigen::Vector3d(24.0, -1.5, 3.4),
            .accent_rgb = {1.0f, 0.28f, 0.36f},
            .t_eliminated_exp_us = 2050000ULL,
        });
        bstate.recent_hits.push_back({
            .source_enu_m = Eigen::Vector3d(16.0, 8.0, 2.5),
            .t_hit_exp_us = 2080000ULL,
            .absorbed_by_shield = true,
            .severity_01 = 0.85f,
        });
      }
      bstate.respawns.push_back({
          .pad_enu_m = Eigen::Vector3d(27.0, +0.8, 0.0),
          .callsign = "TALON",
          .accent_rgb = {0.22f, 0.76f, 0.98f},
          .respawn_progress_01 = static_cast<float>(std::clamp((t_s - 1.0) * 0.45, 0.15, 0.95)),
      });

      WorldlockRenderBatch b;
      PeerWakeTrailOverlayEffect wake_fx;
      AdaptivePeerSpatialIndicatorEffect ind_fx;
      if (locked) {
        ind_fx.set_peer_metadata(
            "KESTREL",
            {.callsign = "KESTREL",
             .active_event = PeerInteractionEventKind::kHitImpact,
             .event_start_t_us = 2020000ULL,
             .event_direction_enu = (T_cam.translation() - v_l.fused_com_enu_m).normalized().cast<float>()});
      } else {
        ind_fx.set_peer_metadata("KESTREL", {.callsign = "KESTREL"});
      }

      BattleVisualStyleConfig bstyle{};
      BattleTacticalSeekerOverlayEffect seeker_fx(bstyle);

      wake_fx.emit_quads(pctx, pviews, b.translucent_quads_enu);
      ind_fx.emit_quads(pctx, pviews, b.translucent_quads_enu);
      seeker_fx.emit_quads(pctx, pviews, b.translucent_quads_enu);
      BattleVisualEffectSystem::emit_sonar_xray_reveal(T_cam, t_us, pviews, bstate, bstyle, b);
      BattleVisualEffectSystem::emit_battle_environment_and_hud(T_cam, intr, t_us, bstate, bstyle, b);

      SceneMetricRecord mr{"05_battle_xray"};
      render_batch_on_vulkan(vk, T_cam, bg, arena.occlusion_triangles_enu(), b, out_img, &mr, win_ptr, t_us);
      if (f == (encode_mp4 ? 24 : 0)) metrics.push_back(mr);
      if (encode_mp4) mp4.write_frame(out_img);

      if ((!encode_mp4 && f == 0) || (encode_mp4 && f == 24)) {
        write_rgba8_png(out_dir + "/05a_battle_acquiring_and_sonar_xray.png", intr.width, intr.height, out_img);
      } else if ((!encode_mp4 && f == 1) || (encode_mp4 && f == 76)) {
        write_rgba8_png(out_dir + "/05b_battle_locked_lead_pip_and_shield_hit.png", intr.width, intr.height, out_img);
      }
    }
    mp4.close();
    std::printf("  [Showcase 05] Rendered Battle Mode seeker & behind-wall X-Ray plates%s\n",
                encode_mp4 ? " + MP4" : "");
  }

  // ==========================================================================
  // SCENE 06: 6 Pickup Archetypes, Cooldown/Respawn Lifecycle & Reactive Geofence UI
  // ==========================================================================
  if (want("06_pickups_spatial")) {
    const Sophus::SE3d T_cam =
        make_look_at_cam_pose_enu(Eigen::Vector3d(4.0, 0.0, 2.5), Eigen::Vector3d(16.0, 0.0, 1.4));
    const std::uint64_t t_us = 2800000ULL;

    std::vector<std::uint8_t> bg, out_img;
    arena.render_fisheye_camera_feed_rgba8(T_cam, ShowcaseLightingMode::kStandardOutdoor, {}, bg);

    SpatialEnvironmentVisualState sstate{};
    // Front arc displaying all 6 category-distinct pickup archetypes + 2 cooldown/burst states!
    const std::array<PickupArchetype, 6> archs = {{
        PickupArchetype::kSpeedBoost,
        PickupArchetype::kShieldCell,
        PickupArchetype::kRepairIntegrity,
        PickupArchetype::kOrdnanceCharge,
        PickupArchetype::kSonarRevealOrb,
        PickupArchetype::kObjectiveRelic,
    }};
    const std::array<const char*, 6> arch_labels = {
        "BOOST", "SHIELD", "REPAIR", "ORDNANCE", "SONAR", "RELIC"};
    for (int i = 0; i < 6; ++i) {
      // Unobstructed arc in front of the X=12.5m tree line so all 6 silhouettes compare cleanly!
      const double y = -3.8 + 1.85 * static_cast<double>(i);
      const double x = 9.9 + 0.18 * std::abs(y - 0.8);
      PickupVisualNode n{};
      n.instance_id = "pk_" + std::to_string(i);
      n.archetype = archs[static_cast<std::size_t>(i)];
      n.state = PickupLifecycleState::kAvailable;
      n.T_world_pickup_enu = make_gate_pose_enu(x, y, 1.32, 180.0 - (y - 0.8) * 6.0);
      n.radius_scale = 0.82f;
      sstate.pickups.push_back(n);
      sstate.markers.push_back({
          .kind = SpatialMarkerKind::kWorldNotification,
          .anchor_enu_m = Eigen::Vector3d(x, y, 2.28),
          .label = arch_labels[static_cast<std::size_t>(i)],
      });
    }
    // Cooldown clock pad (84% materializing hologram) + freshly collected burst in foreground flanks!
    PickupVisualNode cd_node{};
    cd_node.archetype = PickupArchetype::kShieldCell;
    cd_node.state = PickupLifecycleState::kCooldownRespawning;
    cd_node.T_world_pickup_enu = make_gate_pose_enu(7.4, -2.4, 1.15, 0.0);
    cd_node.radius_scale = 0.76f;
    cd_node.cooldown_progress_01 = 0.84f;
    sstate.pickups.push_back(cd_node);
    sstate.markers.push_back({
        .kind = SpatialMarkerKind::kWorldNotification,
        .anchor_enu_m = Eigen::Vector3d(7.4, -2.4, 0.92),
        .label = "COOLDOWN 84%",
    });

    PickupVisualNode burst_node{};
    burst_node.archetype = PickupArchetype::kSpeedBoost;
    burst_node.state = PickupLifecycleState::kCollectedBurst;
    burst_node.T_world_pickup_enu = make_gate_pose_enu(7.4, +3.6, 1.15, 0.0);
    burst_node.radius_scale = 0.62f;
    burst_node.t_collected_exp_us = t_us - 210000ULL;
    sstate.pickups.push_back(burst_node);
    sstate.markers.push_back({
        .kind = SpatialMarkerKind::kWorldNotification,
        .anchor_enu_m = Eigen::Vector3d(7.4, +3.6, 1.95),
        .label = "COLLECTED!",
    });

    // Distance-reactive Geofence Boundary on left flank (only reveals panels within 16 m of ego!)
    GeofenceBoundaryVisualSpec gf{};
    gf.vertices_enu_xy_m = {{0.0, -7.8}, {30.0, -7.8}, {30.0, 18.0}, {0.0, 18.0}};
    gf.curtain_height_m = 4.5f;
    sstate.geofences.push_back(gf);

    // Spatial Navigation Waypoint & Ally POI Ping in mid-distance
    sstate.markers.push_back({
        .kind = SpatialMarkerKind::kNavigationWaypoint,
        .anchor_enu_m = Eigen::Vector3d(24.0, -2.0, 0.0),
        .label = "WP-2 SLALOM",
        .pillar_height_m = 9.0f,
    });
    sstate.markers.push_back({
        .kind = SpatialMarkerKind::kSharedPointOfInterest,
        .anchor_enu_m = Eigen::Vector3d(18.0, +4.2, 0.0),
        .label = "ALLY PING",
        .pillar_height_m = 7.5f,
    });

    WorldlockRenderBatch b;
    PickupAndSpatialVisualSystem::emit_all(
        T_cam, t_us, sstate, AmbientExposureProfile::kStandardOutdoor, b);
    stamp_panel_banner(
        intr,
        "6 PICKUP ARCHETYPES, COOLDOWN & SPATIAL UI",
        "BOOST | SHIELD | REPAIR | ORDNANCE | SONAR | RELIC + REACTIVE GEOFENCE",
        b);

    SceneMetricRecord mr{"06_pickups_spatial"};
    render_batch_on_vulkan(vk, T_cam, bg, arena.occlusion_triangles_enu(), b, out_img, &mr, win_ptr, t_us);
    metrics.push_back(mr);
    write_rgba8_png(out_dir + "/06_pickups_lifecycle_and_spatial_ui.png", intr.width, intr.height, out_img);

    if (encode_mp4) {
      FfmpegMp4Pipe mp4_pk;
      mp4_pk.open(out_dir + "/06_pickups_cooldown_and_geofence_flyby.mp4", intr.width, intr.height, 60);
      for (int f = 0; f < 96; ++f) {
        const double ts = 2.2 + static_cast<double>(f) / 60.0;
        const std::uint64_t tu = static_cast<std::uint64_t>(std::llround(ts * 1e6));
        // Pan smoothly along the pickup showcase arc & approach the reactive geofence boundary!
        const Sophus::SE3d Tc = make_look_at_cam_pose_enu(
            Eigen::Vector3d(3.8 + 1.8 * (ts - 2.2), -2.2 * std::sin((ts - 2.2) * 1.1), 2.35),
            Eigen::Vector3d(14.5, 0.5, 1.35),
            -6.0 * std::sin((ts - 2.2) * 1.8));
        SpatialEnvironmentVisualState ms = sstate;
        // Animate cooldown sweeping from 55% -> 100% -> Available!
        const float cd_p = static_cast<float>(0.55 + 0.35 * (ts - 2.2));
        for (auto& p : ms.pickups) {
          if (p.state == PickupLifecycleState::kCooldownRespawning) {
            if (cd_p >= 1.0f) {
              p.state = PickupLifecycleState::kAvailable;
            } else {
              p.cooldown_progress_01 = cd_p;
            }
          } else if (p.state == PickupLifecycleState::kCollectedBurst) {
            p.t_collected_exp_us = 2500000ULL;
            if (tu < 2500000ULL) p.state = PickupLifecycleState::kAvailable;
          }
        }
        std::vector<std::uint8_t> mbg, mout;
        arena.render_fisheye_camera_feed_rgba8(Tc, ShowcaseLightingMode::kStandardOutdoor, {}, mbg);
        WorldlockRenderBatch mb;
        PickupAndSpatialVisualSystem::emit_all(
            Tc, tu, ms, AmbientExposureProfile::kStandardOutdoor, mb);
        render_batch_on_vulkan(vk, Tc, mbg, arena.occlusion_triangles_enu(), mb, mout, nullptr, win_ptr, tu);
        mp4_pk.write_frame(mout);
      }
      mp4_pk.close();
    }
    std::printf("  [Showcase 06] Rendered 06_pickups_lifecycle_and_spatial_ui.png%s\n",
                encode_mp4 ? " + MP4" : "");
  }

  // ==========================================================================
  // SCENE 07: Real Captured Isaac Sim 6.0.1 RTX Fisheye Keyframe + Scanned .glb Mesh
  // ==========================================================================
  if (want("07_real_rtx") && std::filesystem::exists(rtx_capture_dir) &&
      std::filesystem::exists(rtx_glb_path)) {
    StaticMeshOcclusionProvider real_glb(1.0f);
    std::string err;
    KannalaBrandtIntrinsics rtx_intr{};
    RealRtxKeyframe kf{};
    if (real_glb.load_from_glb_file(rtx_glb_path, &err) &&
        load_real_rtx_keyframe(rtx_capture_dir, 18, &rtx_intr, &kf) &&
        rtx_intr.width == intr.width && rtx_intr.height == intr.height) {
      // Place an AeroPylon gate, a SpeedBoost pickup, and an opponent behind/near scanned buildings
      // directly in front of the real RTX camera ray!
      const Eigen::Vector3d cam_o = kf.T_world_cam.translation();
      const Eigen::Vector3d cam_fwd = kf.T_world_cam.so3() * Eigen::Vector3d::UnitZ();
      Eigen::Vector3d horiz_fwd(cam_fwd.x(), cam_fwd.y(), 0.0);
      if (horiz_fwd.squaredNorm() < 1e-4) horiz_fwd = Eigen::Vector3d::UnitX();
      horiz_fwd.normalize();
      const double yaw_deg = std::atan2(horiz_fwd.y(), horiz_fwd.x()) * (180.0 / std::numbers::pi);
      const Eigen::Vector3d horiz_left(-horiz_fwd.y(), horiz_fwd.x(), 0.0);

      WorldlockRenderBatch b;
      RaceGateNode rg{};
      rg.T_world_gate_enu = make_gate_pose_enu(
          cam_o.x() + 10.5 * horiz_fwd.x(), cam_o.y() + 10.5 * horiz_fwd.y(), 1.65, yaw_deg + 10.0);
      rg.grounded = true;
      RaceVisualStyleConfig rs{};
      RaceVisualEffectSystem::emit_single_gate(
          kf.T_world_cam, kf.t_exp_mid_us, rg, GateVisualVariant::kPrecisionAperture,
          lookup_semantic_material(SemanticTokenId::kRaceGateActive),
          1.0f, 0.0f, false, 0.0f, 1.0f, rs, b, 3.95f);

      PickupVisualNode pk{};
      pk.archetype = PickupArchetype::kObjectiveRelic;
      const Eigen::Vector3d pk_p = cam_o + 8.5 * horiz_fwd + 2.8 * horiz_left;
      pk.T_world_pickup_enu = make_gate_pose_enu(pk_p.x(), pk_p.y(), 1.4, yaw_deg);
      PickupAndSpatialVisualSystem::emit_pickup_node(
          kf.T_world_cam, kf.t_exp_mid_us, pk, AmbientExposureProfile::kStandardOutdoor, b);

      stamp_panel_banner(
          intr,
          "REAL ISAAC SIM 6.0.1 RTX + SCANNED .GLB OCCLUSION",
          "214K-TRI SCANNED URBAN PARK MESH DEPTH-COMPOSITING",
          b);

      std::vector<std::uint8_t> out_img;
      SceneMetricRecord mr{"07_real_rtx_scanned_glb"};
      render_batch_on_vulkan(
          vk, kf.T_world_cam, kf.rgba8, real_glb.expanded_triangles_enu(), b, out_img, &mr, win_ptr,
          kf.t_exp_mid_us);
      metrics.push_back(mr);
      write_rgba8_png(out_dir + "/07_real_isaac_rtx_scanned_glb_composite.png", intr.width, intr.height, out_img);
      std::printf(
          "  [Showcase 07] Rendered real RTX + scanned .glb (%zu occ tris, GPU=%.3f ms)\n",
          real_glb.active_triangle_count(), mr.total_gpu_ms);
    }
  }

  // Write hardware GPU performance report JSON
  nlohmann::json rep;
  rep["gpu_device"] = vk.device_name();
  rep["resolution"] = "1280x720_kb4_140deg_4face_multiview_8xMSAA";
  rep["budget_total_gpu_ms"] = 1.0;
  rep["scenes"] = nlohmann::json::array();
  for (const auto& m : metrics) {
    rep["scenes"].push_back({
        {"scene_id", m.scene_id},
        {"multiview_gpu_ms", m.multiview_gpu_ms},
        {"ray_lut_gpu_ms", m.ray_lut_gpu_ms},
        {"total_gpu_ms", m.total_gpu_ms},
        {"opaque_vertices", m.opaque_verts},
        {"translucent_vertices", m.translucent_verts},
        {"xray_vertices", m.xray_verts},
        {"screen_hud_vertices", m.hud_verts},
    });
  }
  {
    std::ofstream mfs(out_dir + "/showcase_gpu_metrics.json");
    mfs << rep.dump(2) << "\n";
  }
  std::printf("[ar_fpv_visual_showcase] Complete -> %s/showcase_gpu_metrics.json\n", out_dir.c_str());
  return 0;
}
