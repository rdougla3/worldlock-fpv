#include "minimal_test.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <sophus/se3.hpp>

#include "ar_fpv/visual_design/worldlock_visual_library.hpp"
#include "kannala_brandt.hpp"
#include "peer_swarm_overlay_manager.hpp"
#include "pose_ring_buffer.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace {

ar_fpv::KannalaBrandtIntrinsics make_720p_intr() {
  ar_fpv::KannalaBrandtIntrinsics intr{};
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

Sophus::SE3d make_east_cam_pose(const Eigen::Vector3d& pos_enu) {
  // +Z_RDF = +X_ENU (East), +X_RDF = -Y_ENU (South), +Y_RDF = -Z_ENU (Down)
  Eigen::Matrix3d R = Eigen::Matrix3d::Zero();
  R(1, 0) = -1.0;
  R(2, 1) = -1.0;
  R(0, 2) = +1.0;
  return Sophus::SE3d(Eigen::Quaterniond(R), pos_enu);
}

}  // namespace

AR_FPV_TEST(DualPolarityTokensContrastAndExposureAdaptation) {
  using namespace ar_fpv::visual_design;

  const AmbientExposureProfile profiles[4] = {
      AmbientExposureProfile::kStandardOutdoor,
      AmbientExposureProfile::kBrightDaylightGlare,
      AmbientExposureProfile::kTwilightHangar,
      AmbientExposureProfile::kHighContrastCompetitive,
  };

  for (std::uint8_t tid = 0; tid <= static_cast<std::uint8_t>(SemanticTokenId::kNeutralTelemetryHud);
       ++tid) {
    const auto token = static_cast<SemanticTokenId>(tid);
    AR_EXPECT_TRUE(!semantic_token_name(token).empty());

    for (AmbientExposureProfile prof : profiles) {
      const DualPolarityMaterial m = lookup_semantic_material(token, prof);
      // All RGB & alpha components must remain strictly within [0, 1]
      for (int c = 0; c < 3; ++c) {
        AR_EXPECT_TRUE(m.core_rgb[c] >= 0.0f && m.core_rgb[c] <= 1.0f);
        AR_EXPECT_TRUE(m.accent_rgb[c] >= 0.0f && m.accent_rgb[c] <= 1.0f);
        AR_EXPECT_TRUE(m.corona_rgb[c] >= 0.0f && m.corona_rgb[c] <= 1.0f);
        AR_EXPECT_TRUE(m.chassis_rgb[c] >= 0.0f && m.chassis_rgb[c] <= 1.0f);
      }
      // Dual-polarity contrast invariant: ionized core must maintain crisp luminance separation
      // above its smoked obsidian dielectric chassis across every lighting preset!
      const float y_core = relative_luma_bt709(m.core_rgb);
      const float y_chassis = relative_luma_bt709(m.chassis_rgb);
      AR_EXPECT_TRUE(y_core - y_chassis > 0.42f);
    }
  }

  // Bright glare adaptation must boost smoked chassis backing vs. twilight hangar
  const auto m_glare = lookup_semantic_material(
      SemanticTokenId::kRaceGateActive, AmbientExposureProfile::kBrightDaylightGlare);
  const auto m_twilight = lookup_semantic_material(
      SemanticTokenId::kRaceGateActive, AmbientExposureProfile::kTwilightHangar);
  AR_EXPECT_TRUE(m_glare.chassis_alpha > m_twilight.chassis_alpha);

  // Material interpolation endpoint exactness
  const auto m_lerp0 = lerp_material(m_glare, m_twilight, 0.0f);
  const auto m_lerp1 = lerp_material(m_glare, m_twilight, 1.0f);
  AR_EXPECT_NEAR(m_lerp0.core_alpha, m_glare.core_alpha, 1e-6);
  AR_EXPECT_NEAR(m_lerp1.core_alpha, m_twilight.core_alpha, 1e-6);
}

AR_FPV_TEST(ExposureLockedCurvesAndContinuousPeerDistanceLod) {
  using namespace ar_fpv::visual_design::curves;

  AR_EXPECT_NEAR(smootherstep(0.0f, 1.0f, 0.0f), 0.0f, 1e-6f);
  AR_EXPECT_NEAR(smootherstep(0.0f, 1.0f, 0.5f), 0.5f, 1e-6f);
  AR_EXPECT_NEAR(smootherstep(0.0f, 1.0f, 1.0f), 1.0f, 1e-6f);

  // Impulse attack-decay peaks at attack_s and decays monotonically thereafter
  const float p_peak = impulse_attack_decay(0.08f, 0.08f, 0.25f);
  const float p_tail = impulse_attack_decay(0.33f, 0.08f, 0.25f);
  AR_EXPECT_NEAR(p_peak, 1.0f, 1e-5f);
  AR_EXPECT_NEAR(p_tail, std::exp(-1.0f), 1e-4f);

  // Continuous 3-band peer LOD partition of unity: w_close + w_mid + w_far == 1.0 everywhere!
  DistanceLodWeights prev = eval_peer_distance_lod(0.5);
  AR_EXPECT_NEAR(prev.w_close, 1.0f, 1e-5f);
  for (double r = 1.0; r <= 50.0; r += 0.5) {
    const DistanceLodWeights cur = eval_peer_distance_lod(r);
    AR_EXPECT_NEAR(cur.w_close + cur.w_mid + cur.w_far, 1.0f, 1e-5f);
    // Smoothness: 0.5 m step cannot cause an abrupt > 0.20 weight jump
    AR_EXPECT_TRUE(std::abs(cur.w_close - prev.w_close) < 0.20f);
    AR_EXPECT_TRUE(std::abs(cur.w_far - prev.w_far) < 0.20f);
    prev = cur;
  }
  AR_EXPECT_NEAR(prev.w_far, 1.0f, 1e-5f);
}

AR_FPV_TEST(ContrailNearCameraFlythroughGuardAndFourTrailVariants) {
  using namespace ar_fpv;
  using namespace ar_fpv::visual_design;

  PoseRingBuffer peer_ring(512, 30000);
  for (std::uint64_t t_us = 0; t_us <= 2000000ULL; t_us += 10000ULL) {
    const double t = static_cast<double>(t_us) * 1e-6;
    StampedPoseState s{};
    s.t_us = t_us;
    s.T_world_body = Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(10.0 * t, 0.0, 2.0));
    s.T_world_cam = s.T_world_body;
    s.v_world_enu = Eigen::Vector3d(10.0, 0.0, 0.0);
    peer_ring.push_state(s);
  }

  // Ego camera at X = 12.0 m (flying directly inside the peer's 0.8 s old historical wake along +X!)
  const Sophus::SE3d T_ego_in_wake = make_east_cam_pose(Eigen::Vector3d(12.0, 0.02, 2.0));
  const auto intr = make_720p_intr();
  PeerGraphicsConfig cfg{};
  cfg.enabled = true;
  cfg.trail_duration_s = 1.6;

  ResolvedPeerTargetView pv{};
  pv.peer_id = "LEAD";
  pv.pose_buffer = &peer_ring;
  pv.pose_available = true;
  pv.fused_com_enu_m = Eigen::Vector3d(20.0, 0.0, 2.0);
  pv.velocity_enu_mps = Eigen::Vector3d(10.0, 0.0, 0.0);
  pv.range_m = 8.0;

  PeerOverlayFrameContext ctx{T_ego_in_wake, intr, 2000000ULL, &cfg, nullptr};
  const std::array<ResolvedPeerTargetView, 1> peers = {pv};

  // 1. Verify legacy RibbonTrailOverlayEffect suppresses alpha inside 0.45 m of lens (no sky-fan!)
  {
    std::vector<DepthSortedPeerQuad> quads;
    RibbonTrailOverlayEffect legacy_trail;
    legacy_trail.emit_quads(ctx, peers, quads);
    AR_EXPECT_TRUE(!quads.empty());
    for (const auto& q : quads) {
      if (q.dist_cam_m < 0.40) {
        for (const auto& v : q.v) {
          AR_EXPECT_TRUE(v.rgba.w() < 0.01f);
        }
      }
    }
  }

  // 2. Verify all 4 PeerTrailVariants emit valid geometry and plug into PeerSwarmOverlayManager
  const PeerTrailVariant variants[4] = {
      PeerTrailVariant::kAeroContrail,
      PeerTrailVariant::kTwinWingtipVortex,
      PeerTrailVariant::kAfterburnerPlasma,
      PeerTrailVariant::kTelemetryGhostTape,
  };
  for (PeerTrailVariant var : variants) {
    PeerVisualStyleConfig style{};
    style.default_trail_variant = var;
    PeerWakeTrailOverlayEffect fx(style);
    std::vector<DepthSortedPeerQuad> quads;
    fx.emit_quads(ctx, peers, quads);
    AR_EXPECT_TRUE(!quads.empty());
  }

  PeerSwarmOverlayManager mgr(cfg);
  SceneEntityVisualAdapter::install_worldlock_peer_effects(mgr);
  const auto ids = mgr.registered_effect_ids();
  AR_EXPECT_TRUE(ids.size() == 3u);
}

AR_FPV_TEST(RaceGateVariantsContinuousStateHandoffAndOffscreenGuidance) {
  using namespace ar_fpv;
  using namespace ar_fpv::visual_design;

  const auto intr = make_720p_intr();
  const Sophus::SE3d T_cam_aligned = make_east_cam_pose(Eigen::Vector3d(0.0, 0.0, 2.0));

  RaceCourseGameplayState state{};
  state.phase = RaceLifecyclePhase::kRacing;
  for (int i = 0; i < 3; ++i) {
    RaceGateNode g{};
    g.sequence_index = i;
    g.T_world_gate_enu = Sophus::SE3d(
        Eigen::Quaterniond::Identity(), Eigen::Vector3d(10.0 + 10.0 * i, 0.0, 2.0));
    g.is_start_finish = (i == 0);
    g.is_dive_ring = (i == 2);
    state.gates.push_back(g);
  }
  state.active_gate_seq = 1;
  state.last_traversal = GateTraversalEvent{
      .gate_seq = 0,
      .t_cross_exp_us = 1000000ULL,
      .portal_offset_yz_m = Eigen::Vector2f(0.15f, -0.10f),
      .crossing_speed_mps = 22.0f,
      .split_delta_s = -0.125f,
      .has_split_delta = true,
      .is_personal_best = true,
  };

  RaceVisualStyleConfig style{};
  style.show_racing_line_ribbon = true;
  WorldlockRenderBatch batch;
  RaceVisualEffectSystem::emit_course_effects(
      T_cam_aligned, intr, 1080000ULL, state, style, batch);
  AR_EXPECT_TRUE(!batch.translucent_quads_enu.empty());
  AR_EXPECT_TRUE(!batch.screen_hud_tris_uv.empty());

  // Off-screen peer indicator check: peer behind ego (-X_ENU) must emit rear-chase `>>` HUD verts
  ResolvedPeerTargetView behind_peer{};
  behind_peer.peer_id = "CHASER";
  behind_peer.pose_available = true;
  behind_peer.fused_com_enu_m = Eigen::Vector3d(-12.0, -2.0, 2.0);
  behind_peer.range_m = 12.16;
  std::vector<ScreenSpaceVertexUv> hud_behind;
  emit_offscreen_peer_indicators_uv(
      T_cam_aligned, intr, 1080000ULL, std::span(&behind_peer, 1), {}, PeerVisualStyleConfig{},
      hud_behind);
  AR_EXPECT_TRUE(!hud_behind.empty());

  // Peer directly in front on boresight (+X_ENU) must emit 0 off-screen HUD vertices!
  ResolvedPeerTargetView front_peer = behind_peer;
  front_peer.fused_com_enu_m = Eigen::Vector3d(+14.0, 0.0, 2.0);
  std::vector<ScreenSpaceVertexUv> hud_front;
  emit_offscreen_peer_indicators_uv(
      T_cam_aligned, intr, 1080000ULL, std::span(&front_peer, 1), {}, PeerVisualStyleConfig{},
      hud_front);
  AR_EXPECT_TRUE(hud_front.empty());
}

AR_FPV_TEST(PickupArchetypesAndReactiveGeofenceZeroClutterWhenSafe) {
  using namespace ar_fpv;
  using namespace ar_fpv::visual_design;

  const Sophus::SE3d T_cam = make_east_cam_pose(Eigen::Vector3d(0.0, 0.0, 2.0));

  // Geofence 30 m away (> reveal_outer_distance_m = 16 m) must emit ZERO quads!
  GeofenceBoundaryVisualSpec safe_fence{};
  safe_fence.vertices_enu_xy_m = {{-40.0, -40.0}, {+40.0, -40.0}, {+40.0, +40.0}, {-40.0, +40.0}};
  WorldlockRenderBatch safe_batch;
  PickupAndSpatialVisualSystem::emit_geofence_boundary(
      T_cam, 1000000ULL, safe_fence, AmbientExposureProfile::kStandardOutdoor, safe_batch);
  AR_EXPECT_TRUE(safe_batch.translucent_quads_enu.empty());

  // Approaching within 6 m of the East wall (+6.0 m) illuminates localized warning lattice!
  GeofenceBoundaryVisualSpec close_fence{};
  close_fence.vertices_enu_xy_m = {{-20.0, -20.0}, {+6.0, -20.0}, {+6.0, +20.0}, {-20.0, +20.0}};
  WorldlockRenderBatch close_batch;
  PickupAndSpatialVisualSystem::emit_geofence_boundary(
      T_cam, 1000000ULL, close_fence, AmbientExposureProfile::kStandardOutdoor, close_batch);
  AR_EXPECT_TRUE(!close_batch.translucent_quads_enu.empty());

  // Verify all 6 PickupArchetypes + SceneEntityVisualAdapter
  for (int i = 0; i < 6; ++i) {
    PickupVisualNode n{};
    n.archetype = static_cast<PickupArchetype>(i);
    n.T_world_pickup_enu = Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(8.0, 0.0, 1.5));
    WorldlockRenderBatch pb;
    PickupAndSpatialVisualSystem::emit_pickup_node(
        T_cam, 1500000ULL, n, AmbientExposureProfile::kStandardOutdoor, pb);
    AR_EXPECT_TRUE(!pb.translucent_quads_enu.empty());
  }
}

AR_FPV_TEST(VulkanHardwareXrayOcclusionBypassAndScreenSpaceHud) {
  using namespace ar_fpv;
  using namespace ar_fpv::visual_design;

  const auto intr = make_720p_intr();
  PyramidMultiviewConfig pyr{};
  pyr.face_resolution = 1024;
  VulkanMultiviewPipeline pipeline;
  AR_EXPECT_TRUE(pipeline.initialize(intr, pyr));

  const Sophus::SE3d T_cam = make_east_cam_pose(Eigen::Vector3d(0.0, 0.0, 2.0));

  // Concrete wall covering ONLY the Left half of camera view (`Y_ENU in [+0.2, +10.0]` -> `x_px < 640`)
  // at X = 6.0 m; Right half (`Y_ENU < 0` -> `x_px > 640`) is unobstructed open sky!
  const std::vector<Eigen::Vector3f> occ_wall = {
      {6.0f, +0.2f, -2.0f}, {6.0f, +10.0f, -2.0f}, {6.0f, +10.0f, +8.0f},
      {6.0f, +0.2f, -2.0f}, {6.0f, +10.0f, +8.0f}, {6.0f, +0.2f, +8.0f},
  };

  // Peer A behind the wall at (14.0, +2.8, 2.0); Peer B in open sky at (14.0, -2.8, 2.0)
  ResolvedPeerTargetView occluded_peer{};
  occluded_peer.peer_id = "HIDDEN";
  occluded_peer.pose_available = true;
  occluded_peer.fused_com_enu_m = Eigen::Vector3d(14.0, +2.8, 2.0);
  occluded_peer.occluded_by_static_mesh = true;

  ResolvedPeerTargetView open_peer{};
  open_peer.peer_id = "OPEN";
  open_peer.pose_available = true;
  open_peer.fused_com_enu_m = Eigen::Vector3d(14.0, -2.8, 2.0);
  open_peer.occluded_by_static_mesh = false;

  BattleVisualGameplayState bstate{};
  bstate.sonar_reveal_active = true;
  bstate.t_sonar_activated_exp_us = 1000000ULL;
  bstate.sonar_duration_s = 5.0f;

  BattleVisualStyleConfig bstyle{};
  bstyle.show_sonar_world_wave = false;  // Isolate pure `VK_COMPARE_OP_GREATER` X-ray layer!

  WorldlockRenderBatch batch;
  const std::array<ResolvedPeerTargetView, 2> peers = {occluded_peer, open_peer};
  BattleVisualEffectSystem::emit_sonar_xray_reveal(
      T_cam, 1500000ULL, peers, bstate, bstyle, batch);
  BattleVisualEffectSystem::emit_battle_environment_and_hud(
      T_cam, intr, 1500000ULL, bstate, bstyle, batch);
  AR_EXPECT_TRUE(!batch.xray_quads_enu.empty());
  AR_EXPECT_TRUE(!batch.screen_hud_tris_uv.empty());

  std::vector<ColoredVertexEnu> trans_tris, xray_tris;
  batch.finalize_sorted_layers(trans_tris, xray_tris);

  // Uniform dark background (R=24, G=24, B=24, A=255)
  std::vector<std::uint8_t> bg(static_cast<std::size_t>(intr.width) * intr.height * 4u, 24u);
  for (std::size_t i = 3; i < bg.size(); i += 4) bg[i] = 255u;

  std::vector<std::uint8_t> out_rgba;
  VulkanRenderMetrics metrics{};
  AR_EXPECT_TRUE(pipeline.render_and_readback_rgba8(
      T_cam, bg, occ_wall, batch.opaque_tris_enu, 1.0f, out_rgba, nullptr,
      trans_tris, xray_tris, batch.screen_hud_tris_uv));
  AR_EXPECT_TRUE(pipeline.render_and_readback_rgba8(
      T_cam, bg, occ_wall, batch.opaque_tris_enu, 1.0f, out_rgba, &metrics,
      trans_tris, xray_tris, batch.screen_hud_tris_uv));

  std::printf(
      "  [Visual Design GPU] %s | Total=%.3f ms (Multiview+XRay=%.3f ms, RayLUT+HUD=%.3f ms)\n",
      metrics.gpu_name.c_str(),
      metrics.total_gpu_ms,
      metrics.multiview_pass_gpu_ms,
      metrics.ray_lut_composite_gpu_ms);
  AR_EXPECT_TRUE(metrics.total_gpu_ms < 1.0);

  // Count illuminated X-ray pixels around projected HIDDEN peer ( behind wall ) vs. OPEN peer ( no wall )!
  const auto px_hidden = project_rdf_to_pixel(intr, T_cam.inverse() * occluded_peer.fused_com_enu_m);
  const auto px_open = project_rdf_to_pixel(intr, T_cam.inverse() * open_peer.fused_com_enu_m);
  AR_EXPECT_TRUE(px_hidden.has_value() && px_open.has_value());

  auto count_lit_box = [&](double cx, double cy) {
    int lit = 0;
    for (int dy = -35; dy <= 35; ++dy) {
      for (int dx = -35; dx <= 35; ++dx) {
        const int x = std::clamp(static_cast<int>(cx) + dx, 0, static_cast<int>(intr.width) - 1);
        const int y = std::clamp(static_cast<int>(cy) + dy, 0, static_cast<int>(intr.height) - 1);
        const std::size_t idx = (static_cast<std::size_t>(y) * intr.width + x) * 4u;
        if (out_rgba[idx + 2] > 55u) ++lit;  // Blue/violet channel well above 24u dark background
      }
    }
    return lit;
  };

  const int lit_behind_wall = count_lit_box(px_hidden->x(), px_hidden->y());
  const int lit_open_sky = count_lit_box(px_open->x(), px_open->y());
  AR_EXPECT_TRUE(lit_behind_wall > 120);  // Clearly revealed behind `.glb` wall!
  AR_EXPECT_TRUE(lit_open_sky == 0);      // Strictly 0 X-ray bleed in unobstructed sky!

  // Bottom-left screen-space HUD vitals bar (`u ~ 0.20, v ~ 0.935`) must be rendered, while center
  // flight boresight (`u = 0.5, v = 0.5`) remains 100% clear (`== 24u`)!
  const std::size_t center_idx =
      (static_cast<std::size_t>(intr.height / 2u) * intr.width + (intr.width / 2u)) * 4u;
  AR_EXPECT_TRUE(out_rgba[center_idx + 0] == 24u && out_rgba[center_idx + 1] == 24u);

  int lit_bottom_hud = 0;
  for (std::uint32_t y = static_cast<std::uint32_t>(0.91 * intr.height);
       y < static_cast<std::uint32_t>(0.96 * intr.height);
       ++y) {
    for (std::uint32_t x = static_cast<std::uint32_t>(0.10 * intr.width);
         x < static_cast<std::uint32_t>(0.34 * intr.width);
         ++x) {
      const std::size_t idx = (static_cast<std::size_t>(y) * intr.width + x) * 4u;
      if (out_rgba[idx + 1] > 45u || out_rgba[idx + 2] > 45u) ++lit_bottom_hud;
    }
  }
  AR_EXPECT_TRUE(lit_bottom_hud > 80);
}

AR_FPV_TEST(HdrNeonAnodizedGateOpticalBloomWhiteCoreAndDaylightContrast) {
  using namespace ar_fpv;
  using namespace ar_fpv::visual_design;

  const auto intr = make_720p_intr();
  PyramidMultiviewConfig pyr{};
  pyr.face_resolution = 1024;
  VulkanMultiviewPipeline pipeline;
  AR_EXPECT_TRUE(pipeline.initialize(intr, pyr));

  const Sophus::SE3d T_cam = make_east_cam_pose(Eigen::Vector3d(0.0, 0.0, 1.75));
  RaceGateNode gate{};
  gate.T_world_gate_enu =
      Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(8.0, 0.0, 1.75));
  gate.half_width_m = 1.65f;
  gate.half_height_m = 1.55f;
  gate.grounded = true;

  RaceVisualStyleConfig style{};
  style.standard_gate_variant = GateVisualVariant::kPrecisionAperture;
  style.intensity_driven_gate_states = true;
  style.gate_neon_hue_rgb = Eigen::Vector3f(0.05f, 0.88f, 1.00f);  // Pure cyan (low R=0.05!)

  // 1. Verify monotonic electrical power states (Active > Upcoming > Dormant) on single hue
  auto peak_opaque_radiance = [&](float pwr, std::size_t* out_spill_quads = nullptr) {
    WorldlockRenderBatch b;
    RaceVisualEffectSystem::emit_single_gate(
        T_cam, 1000000ULL, gate, GateVisualVariant::kPrecisionAperture,
        lookup_semantic_material(SemanticTokenId::kRaceGateActive),
        (pwr > 2.0f) ? 1.0f : ((pwr > 0.5f) ? 0.35f : 0.0f),
        0.0f, false, 0.0f, 1.0f, style, b, pwr);
    AR_EXPECT_TRUE(!b.opaque_tris_enu.empty());
    float max_c = 0.0f;
    for (const auto& v : b.opaque_tris_enu) {
      max_c = std::max({max_c, v.rgba.x(), v.rgba.y(), v.rgba.z()});
    }
    if (out_spill_quads != nullptr) {
      std::size_t add_cnt = 0;
      for (const auto& q : b.translucent_quads_enu) {
        if (q.v[0].rgba.w() < -0.001f) ++add_cnt;
      }
      *out_spill_quads = add_cnt;
    }
    return max_c;
  };

  std::size_t spill_dormant = 0, spill_upcoming = 0, spill_active = 0;
  const float rad_dormant = peak_opaque_radiance(0.11f, &spill_dormant);
  const float rad_upcoming = peak_opaque_radiance(0.86f, &spill_upcoming);
  const float rad_active = peak_opaque_radiance(3.95f, &spill_active);
  AR_EXPECT_TRUE(rad_active > 3.5f && rad_upcoming < 1.02f && rad_dormant < 0.25f);
  AR_EXPECT_TRUE(rad_active > rad_upcoming && rad_upcoming > rad_dormant);
  AR_EXPECT_TRUE(spill_dormant == 0u && spill_active > 0u);

  // 2. Render Active HDR Neon PrecisionAperture over dark arena (R=18,G=18,B=20) to verify BOTH
  //    incandescent white-hot core desaturation (R > 205 despite cyan input R=0.05!) AND
  //    wide chromatic Dual-Kawase optical bloom scatter (B > R + 45 outside the bar)!
  WorldlockRenderBatch batch_dark;
  RaceVisualEffectSystem::emit_single_gate(
      T_cam, 1000000ULL, gate, GateVisualVariant::kPrecisionAperture,
      lookup_semantic_material(SemanticTokenId::kRaceGateActive),
      1.0f, 0.0f, false, 0.0f, 1.0f, style, batch_dark, 3.95f);
  std::vector<ColoredVertexEnu> trans_tris, xray_tris;
  batch_dark.finalize_sorted_layers(trans_tris, xray_tris);

  std::vector<std::uint8_t> bg_dark(static_cast<std::size_t>(intr.width) * intr.height * 4u, 18u);
  for (std::size_t i = 3; i < bg_dark.size(); i += 4) bg_dark[i] = 255u;

  std::vector<std::uint8_t> out_dark;
  VulkanRenderMetrics gpu_m{};
  AR_EXPECT_TRUE(pipeline.render_and_readback_rgba8(
      T_cam, bg_dark, {}, batch_dark.opaque_tris_enu, 1.0f, out_dark, &gpu_m,
      trans_tris, xray_tris, {}));
  AR_EXPECT_TRUE(gpu_m.total_gpu_ms < 1.0);

  std::size_t white_hot_core_px = 0;
  std::size_t saturated_cyan_bloom_px = 0;
  for (std::size_t i = 0; i < out_dark.size(); i += 4u) {
    const int r = out_dark[i + 0];
    const int g = out_dark[i + 1];
    const int b = out_dark[i + 2];
    if (r >= 205 && g >= 240 && b >= 245) {
      ++white_hot_core_px;
    } else if (b >= 70 && (b - r) >= 42) {
      ++saturated_cyan_bloom_px;
    }
  }
  AR_EXPECT_TRUE(white_hot_core_px > 250u);
  AR_EXPECT_TRUE(saturated_cyan_bloom_px > 2500u);

  // 3. Render over blown-out Bright Daylight Glare sky (R=242, G=246, B=250) and verify the dark
  //    anodized U-channel housing carves high-contrast dark silhouette pixels (luma < 95)!
  style.exposure_profile = AmbientExposureProfile::kBrightDaylightGlare;
  WorldlockRenderBatch batch_sky;
  RaceVisualEffectSystem::emit_single_gate(
      T_cam, 1000000ULL, gate, GateVisualVariant::kPrecisionAperture,
      lookup_semantic_material(SemanticTokenId::kRaceGateActive, style.exposure_profile),
      1.0f, 0.0f, false, 0.0f, 1.0f, style, batch_sky, 3.95f);
  batch_sky.finalize_sorted_layers(trans_tris, xray_tris);

  std::vector<std::uint8_t> bg_sky(static_cast<std::size_t>(intr.width) * intr.height * 4u, 245u);
  for (std::size_t i = 3; i < bg_sky.size(); i += 4) bg_sky[i] = 255u;

  std::vector<std::uint8_t> out_sky;
  AR_EXPECT_TRUE(pipeline.render_and_readback_rgba8(
      T_cam, bg_sky, {}, batch_sky.opaque_tris_enu, 1.0f, out_sky, nullptr,
      trans_tris, xray_tris, {}));

  std::size_t dark_anodized_housing_px = 0;
  for (std::size_t i = 0; i < out_sky.size(); i += 4u) {
    if (out_sky[i + 0] < 95u && out_sky[i + 1] < 110u) {
      ++dark_anodized_housing_px;
    }
  }
  AR_EXPECT_TRUE(dark_anodized_housing_px > 400u);
}

int main() { return ar_fpv::testing::run_all(); }
