#include "minimal_test.hpp"

#include "ar_fpv/platform_sockets.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include "compositor/compositor_session_pool.hpp"
#include "db/groundstation_store.hpp"
#include "fleet/crsf_bind_codec.hpp"
#include "ipc/local_api_server.hpp"
#include "policy_beta_coaster.hpp"
#include "sei_codec.hpp"
#include "udp_link_emulator.hpp"
#include "virtual_entity_geometry.hpp"
#include "vulkan_multiview_pipeline.hpp"
#include "vulkan_roi_compute_dispatcher.hpp"

namespace {

std::filesystem::path make_temp_test_dir(const std::string& suffix) {
  const auto p = std::filesystem::temp_directory_path() /
                 ("ar_fpv_gsd_test_" + suffix + "_" + std::to_string(ar_fpv::net::current_process_id()));
  std::error_code ec;
  std::filesystem::remove_all(p, ec);
  std::filesystem::create_directories(p, ec);
  return p;
}

void cleanup_temp_test_dir(const std::filesystem::path& p) {
  // Use error_code overload so Windows NTFS file-lock sharing rules do not throw
  // while an in-scope SQLite database handle is still closing at test block exit.
  std::error_code ec;
  std::filesystem::remove_all(p, ec);
}

nlohmann::json parse_resp(const ar_fpv::gsd::GroundstationDaemon::HttpResponse& r) {
  const std::string s(r.body.begin(), r.body.end());
  return nlohmann::json::parse(s);
}

}  // namespace

AR_FPV_TEST(EntityAnimationExposureDeterminismAndGroundSafety) {
  using namespace ar_fpv;

  // 1. Legacy manifest without "animation" defaults strictly to kStatic (0.0 displacement)
  const nlohmann::json legacy_man = {
      {"virtual_race_gates", nlohmann::json::array({
          {{"gate_id", 0}, {"x_enu_m", 16.5}, {"y_enu_m", -0.15}, {"z_enu_m", 1.55},
           {"half_width_m", 1.65}, {"half_height_m", 1.55}, {"bar_thickness_m", 0.32}},
      })},
  };
  const auto loaded = VirtualEntityGeometryBuilder::load_entities_from_manifest_json(legacy_man);
  AR_EXPECT_TRUE(loaded.size() == 1u);
  AR_EXPECT_TRUE(loaded[0].animation.mode == EntityAnimationMode::kStatic);
  const auto ev_static = VirtualEntityGeometryBuilder::evaluate_animation(loaded[0], 12345678ULL);
  AR_EXPECT_NEAR(ev_static.world_z_offset_m, 0.0, 1e-12);
  AR_EXPECT_NEAR(ev_static.scale_y, 1.0, 1e-6);

  // 2. Grounded breathe invariant: bottom-most triangle vertex NEVER dips below base z - half_height
  VirtualSceneEntity grounded = loaded[0];
  grounded.animation = EntityAnimationSpec::grounded_default(0);
  grounded.animation.bob_amp_m = 0.06;
  grounded.animation.scale_amp_ratio = 0.04;
  const float ground_floor_z =
      static_cast<float>(grounded.T_world_entity_enu.translation().z()) - grounded.half_height_m;

  std::vector<ColoredVertexEnu> tris;
  double max_hover_z = 0.0;
  for (int k = 0; k < 240; ++k) {
    const std::uint64_t t_us = static_cast<std::uint64_t>(k) * 18000ULL;
    const auto ev = VirtualEntityGeometryBuilder::evaluate_animation(grounded, t_us);
    AR_EXPECT_TRUE(ev.world_z_offset_m >= -1e-12);
    max_hover_z = std::max(max_hover_z, ev.world_z_offset_m);

    tris.clear();
    VirtualEntityGeometryBuilder::append_entity_triangles(grounded, t_us, tris);
    AR_EXPECT_TRUE(!tris.empty());
    for (const auto& v : tris) {
      AR_EXPECT_TRUE(v.pos_enu_m.z() >= ground_floor_z - 1e-4f);
    }
  }
  AR_EXPECT_TRUE(max_hover_z > 0.055);

  // 3. Floating breathe & bob determinism on t_exp_mid_us + Policy beta coast timestamp continuity
  VirtualSceneEntity floating = loaded[0];
  floating.T_world_entity_enu.translation() = Eigen::Vector3d(20.0, 4.0, 12.0);
  floating.animation = EntityAnimationSpec::floating_default(2);
  const auto a1 = VirtualEntityGeometryBuilder::evaluate_animation(floating, 2500000ULL);
  const auto a2 = VirtualEntityGeometryBuilder::evaluate_animation(floating, 2500000ULL);
  AR_EXPECT_NEAR(a1.world_z_offset_m, a2.world_z_offset_m, 1e-12);
  AR_EXPECT_NEAR(a1.scale_y, a2.scale_y, 1e-7);

  PolicyBetaCoaster coaster{};
  FramePoseHeader hdr{};
  hdr.flags = PoseHeaderFlags::kPoseValid | PoseHeaderFlags::kRtkFixed;
  hdr.t_exp_mid_us = 1000000ULL;
  hdr.pos_std_m = 0.01f;
  hdr.att_std_rad = 0.002f;
  const auto r0 = coaster.update(true, hdr);
  AR_EXPECT_TRUE(r0.resolved_t_exp_mid_us == 1000000ULL);
  const auto r_coast = coaster.update(false, FramePoseHeader{}, 1.0 / 120.0);
  AR_EXPECT_TRUE(r_coast.render_world_ar);
  AR_EXPECT_NEAR(static_cast<double>(r_coast.resolved_t_exp_mid_us), 1008333.0, 5.0);
}

AR_FPV_TEST(CrsfElrsBindCodecAndSafetyInterlock) {
  using namespace ar_fpv::gsd;

  const auto frame = CrsfBindCodec::encode_rx_enter_bind_frame();
  AR_EXPECT_TRUE(CrsfBindCodec::verify_rx_enter_bind_frame(frame));

  auto corrupted = frame;
  corrupted[6] ^= 0x02u;
  AR_EXPECT_TRUE(!CrsfBindCodec::verify_rx_enter_bind_frame(corrupted));

  std::string err;
  const auto blocked_armed = CrsfBindCodec::build_safe_ota_bind_packet(1, 1, true, false, &err);
  AR_EXPECT_TRUE(!blocked_armed.has_value());
  AR_EXPECT_TRUE(err.find("SAFETY INTERLOCK") != std::string::npos);

  const auto blocked_air = CrsfBindCodec::build_safe_ota_bind_packet(1, 1, false, true, &err);
  AR_EXPECT_TRUE(!blocked_air.has_value());

  const auto allowed = CrsfBindCodec::build_safe_ota_bind_packet(2, 2, false, false, &err);
  AR_EXPECT_TRUE(allowed.has_value());
  AR_EXPECT_TRUE(CrsfBindCodec::verify_rx_enter_bind_frame(allowed->crsf_wire_bytes));
}

AR_FPV_TEST(SharedFleetBindingAndPilotMemoryLobby) {
  using namespace ar_fpv::gsd;
  const auto tmp = make_temp_test_dir("fleet_bind");

  DaemonConfig cfg{};
  cfg.data_dir = tmp.string();
  GroundstationDaemon daemon(cfg);
  std::string err;
  AR_EXPECT_TRUE(daemon.initialize(&err));

  // Create new pilot + radio via REST dispatcher
  const auto pil_resp = parse_resp(daemon.handle_http_request(
      "POST", "/api/v1/pilots",
      nlohmann::json({
          {"callsign", "CYPHER"},
          {"display_name", "Jordan Vance"},
          {"accent_color_hex", "#a855f7"},
          {"channel_map", "AETR"},
      }).dump()));
  AR_EXPECT_TRUE(pil_resp["ok"].get<bool>());
  const std::string cypher_id = pil_resp["pilot"]["pilot_id"].get<std::string>();

  const auto rad_resp = parse_resp(daemon.handle_http_request(
      "POST", "/api/v1/radios",
      nlohmann::json({
          {"friendly_name", "Jumper T20S ELRS"},
          {"elrs_uid_hex", "AA:BB:CC:DD:EE:FF"},
          {"elrs_model_id", 4},
          {"default_pilot_id", cypher_id},
      }).dump()));
  AR_EXPECT_TRUE(rad_resp["ok"].get<bool>());
  const std::string radio_id = rad_resp["radio"]["radio_id"].get<std::string>();

  // Locate unbound QUAD-03
  const auto drones_resp = parse_resp(daemon.handle_http_request("GET", "/api/v1/drones", ""));
  AR_EXPECT_TRUE(drones_resp["drones"].size() >= 3u);
  std::string quad3_id;
  for (const auto& d : drones_resp["drones"]) {
    if (d["callsign"].get<std::string>() == "QUAD-03") {
      quad3_id = d["drone_id"].get<std::string>();
    }
  }
  AR_EXPECT_TRUE(!quad3_id.empty());

  // Verify armed safety interlock returns 409 Conflict
  daemon.fleet().set_drone_armed_and_mode(quad3_id, true, false, "ACRO_RACE");
  const auto armed_bind = daemon.handle_http_request(
      "POST", "/api/v1/drones/" + quad3_id + "/elrs-bind",
      nlohmann::json({{"radio_id", radio_id}, {"pilot_id", cypher_id}}).dump());
  AR_EXPECT_TRUE(armed_bind.status_code == 409);

  // Disarm and trigger 1-click OTA ELRS Bind Mode
  daemon.fleet().set_drone_armed_and_mode(quad3_id, false, false, "STANDBY");
  const auto ok_bind = parse_resp(daemon.handle_http_request(
      "POST", "/api/v1/drones/" + quad3_id + "/elrs-bind",
      nlohmann::json({{"radio_id", radio_id}, {"pilot_id", cypher_id}}).dump()));
  AR_EXPECT_TRUE(ok_bind["ok"].get<bool>());
  AR_EXPECT_TRUE(ok_bind["bind"]["elrs_bind_state"].get<std::string>() == "LISTENING_BIND");

  // Simulate 1.5s SITL tick auto-completing the 2.4 GHz handset bind handshake
  daemon.fleet().tick(1.5, "sitl");

  // Verify Pre-Race Lobby automatically remembers CYPHER for QUAD-03 via its bound radio!
  const auto lobby = parse_resp(daemon.handle_http_request("GET", "/api/v1/race/lobby", ""));
  bool found_match = false;
  for (const auto& slot : lobby["drone_slots"]) {
    if (slot["drone"]["drone_id"].get<std::string>() == quad3_id) {
      AR_EXPECT_TRUE(slot["recommended_match"]["pilot_id"].get<std::string>() == cypher_id);
      AR_EXPECT_TRUE(slot["recommended_match"]["match_reason"].get<std::string>() == "bound_radio");
      found_match = true;
    }
  }
  AR_EXPECT_TRUE(found_match);

  cleanup_temp_test_dir(tmp);
}

AR_FPV_TEST(SatelliteGeofencePreviewAnd3dArenaScanToGlb) {
  using namespace ar_fpv::gsd;
  const auto tmp = make_temp_test_dir("scan_glb");

  DaemonConfig cfg{};
  cfg.data_dir = tmp.string();
  GroundstationDaemon daemon(cfg);
  AR_EXPECT_TRUE(daemon.initialize(nullptr));

  const auto arenas = parse_resp(daemon.handle_http_request("GET", "/api/v1/arenas", ""));
  AR_EXPECT_TRUE(!arenas["arenas"].empty());
  const std::string arena_id = arenas["arenas"][0]["arena_id"].get<std::string>();

  // Preview trajectory plan
  const auto prev = parse_resp(daemon.handle_http_request(
      "POST", "/api/v1/arenas/preview-plan",
      nlohmann::json({
          {"geofence_geojson", arenas["arenas"][0]["geofence_geojson"]},
          {"target_duration_s", 300.0},
      }).dump()));
  AR_EXPECT_TRUE(prev["ok"].get<bool>());
  AR_EXPECT_TRUE(prev["preview"]["valid"].get<bool>());
  AR_EXPECT_TRUE(prev["preview"]["mission"]["geofence_violations"].get<int>() == 0);
  AR_EXPECT_TRUE(prev["preview"]["mission"]["keyframe_count"].get<int>() > 20);

  // Trigger 3D scan & desktop SfM/MVS -> TSDF/QEM .glb reconstruction
  const auto drones = parse_resp(daemon.handle_http_request("GET", "/api/v1/drones", ""));
  const std::string drone_id = drones["drones"][0]["drone_id"].get<std::string>();

  const auto start_scan = parse_resp(daemon.handle_http_request(
      "POST", "/api/v1/arenas/" + arena_id + "/scan",
      nlohmann::json({{"drone_id", drone_id}, {"high_density_quality", false}}).dump()));
  AR_EXPECT_TRUE(start_scan["ok"].get<bool>());

  daemon.scanner().wait_for_completion();
  const auto st = daemon.scanner().get_status();
  AR_EXPECT_TRUE(st.stage == "completed");
  AR_EXPECT_TRUE(std::filesystem::exists(st.out_glb_path));
  AR_EXPECT_TRUE(st.mesh_stats.value("final_triangles", 0) > 1000);

  // Verify binary .glb streaming endpoint returns glTF 2.0 binary magic ("glTF")
  const auto glb_http =
      daemon.handle_http_request("GET", "/api/v1/arenas/" + arena_id + "/mesh.glb", "");
  AR_EXPECT_TRUE(glb_http.status_code == 200);
  AR_EXPECT_TRUE(glb_http.content_type == "model/gltf-binary");
  AR_EXPECT_TRUE(glb_http.body.size() > 128u);
  AR_EXPECT_TRUE(std::memcmp(glb_http.body.data(), "glTF", 4) == 0);

  cleanup_temp_test_dir(tmp);
}

AR_FPV_TEST(MultiDrone6DofRaceTimingFairHitboxAndBlackboxVault) {
  using namespace ar_fpv;
  using namespace ar_fpv::gsd;
  const auto tmp = make_temp_test_dir("race_timing");

  DaemonConfig cfg{};
  cfg.data_dir = tmp.string();
  GroundstationDaemon daemon(cfg);
  AR_EXPECT_TRUE(daemon.initialize(nullptr));

  const auto arenas = daemon.store().list_arenas();
  const auto drones = daemon.store().list_drones();
  const auto pilots = daemon.store().list_pilots();
  AR_EXPECT_TRUE(!arenas.empty() && drones.size() >= 2u && pilots.size() >= 2u);

  // Build a 2-gate scenario featuring a grounded breathing gate AND a 14m-high 35-deg pitched 3D dive ring
  ScenarioRecord sc{};
  sc.arena_id = arenas[0].arena_id;
  sc.name = "High-Altitude 3D Test Course";
  sc.rules_json = {{"lap_count", 2}, {"require_ordered_gates", true}};

  ScenarioEntityRecord gate0{};
  gate0.def_id = "gate.standard_2p5m";  // half_width = 1.65, half_height = 1.55
  gate0.label = "Gate 0 Ground";
  gate0.sequence_index = 0;
  gate0.pos_enu_m = {10.0, 0.0, 1.8};
  gate0.quat_enu_xyzw = {0.0, 0.0, 0.0, 1.0};
  gate0.placement_mode = "ground_snap";
  gate0.animation_override_json = {
      {"mode", "grounded_breathe"},
      {"scale_amp_ratio", 0.08},  // Strong +-8% visual breathing contraction to test fair hitbox!
      {"scale_freq_hz", 1.0},
      {"phase_offset_rad", 0.0},
  };

  // Gate 1: Elevated 14.0 m in 3D space, yawed +90 deg (+Y_world forward) and pitched +35 deg!
  const Eigen::Quaterniond q_elev =
      Eigen::AngleAxisd(0.5 * std::numbers::pi, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(35.0 * (std::numbers::pi / 180.0), Eigen::Vector3d::UnitY());
  ScenarioEntityRecord gate1{};
  gate1.def_id = "gate.elevated_dive_ring";  // half_width = 1.80, half_height = 1.80
  gate1.label = "Gate 1 Elevated 14m Dive";
  gate1.sequence_index = 1;
  gate1.pos_enu_m = {20.0, 15.0, 14.0};
  gate1.quat_enu_xyzw = {q_elev.x(), q_elev.y(), q_elev.z(), q_elev.w()};
  gate1.placement_mode = "free_3d";
  gate1.animation_override_json = EntityAnimationSpec::floating_default(1).to_json();

  sc.entities = {gate0, gate1};
  AR_EXPECT_TRUE(daemon.store().upsert_scenario(sc));

  // Start 2-drone race (swapping pilot assignment on Drone 0 right before start!)
  const auto start_resp = parse_resp(daemon.handle_http_request(
      "POST", "/api/v1/race/start",
      nlohmann::json({
          {"scenario_id", sc.scenario_id},
          {"countdown_seconds", 0.0},
          {"participants", nlohmann::json::array({
              {{"drone_id", drones[0].drone_id}, {"pilot_id", pilots[1].pilot_id}},
              {{"drone_id", drones[1].drone_id}, {"pilot_id", pilots[0].pilot_id}},
          })},
      }).dump()));
  AR_EXPECT_TRUE(start_resp["ok"].get<bool>());
  const std::string session_id = start_resp["session"]["session_id"].get<std::string>();

  auto make_hdr = [](std::uint64_t frame_id, std::uint64_t t_us, const Eigen::Vector3d& p) {
    FramePoseHeader h{};
    h.flags = PoseHeaderFlags::kPoseValid | PoseHeaderFlags::kRtkFixed | PoseHeaderFlags::kPadLocked;
    h.frame_id = frame_id;
    h.t_exp_mid_us = t_us;
    const Sophus::SE3d T(Eigen::Quaterniond::Identity(), p);
    h.T_world_body = FramePoseHeader::to_wire_pose(T);
    h.T_world_cam = FramePoseHeader::to_wire_pose(T);
    h.pos_std_m = 0.01f;
    h.att_std_rad = 0.002f;
    return h;
  };

  const std::string d0 = drones[0].drone_id;
  std::uint64_t fid = 1;

  // Initialize race start clock at t = 1,000,000 us
  {
    const auto h0 = make_hdr(fid++, 1000000ULL, Eigen::Vector3d(0.0, 0.0, 1.8));
    const auto sei = pack_h265_prefix_sei_nalu(h0).value();
    daemon.race_engine().ingest_drone_pose_sample(d0, 1000000ULL, h0, true, 0, 0.4, 0.3, sei);
  }

  // Case A: Fly OUTSIDE Gate 0 post (y = 2.60 m > 1.65 + 0.12 m) -> must NOT count!
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 1500000ULL, make_hdr(fid++, 1500000ULL, Eigen::Vector3d(9.0, 2.60, 1.8)));
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 1508333ULL, make_hdr(fid++, 1508333ULL, Eigen::Vector3d(11.0, 2.60, 1.8)));
  AR_EXPECT_TRUE(daemon.store().list_session_splits(session_id).empty());

  // Case B: Fly BACKWARDS (+X -> -X) through Gate 0 center -> must NOT count!
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 1800000ULL, make_hdr(fid++, 1800000ULL, Eigen::Vector3d(11.0, 0.0, 1.8)));
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 1808333ULL, make_hdr(fid++, 1808333ULL, Eigen::Vector3d(9.0, 0.0, 1.8)));
  AR_EXPECT_TRUE(daemon.store().list_session_splits(session_id).empty());

  // Case C: Near-edge forward pass (y = 1.62 m < 1.65 m canonical half-width, even though visual
  // breathing contraction would shrink visual width to 1.65 * 0.92 = 1.518 m!) at 24 m/s:
  // x goes from 9.90 m at t=2,000,000 us to 10.10 m at t=2,008,333 us => exact crossing at alpha=0.5
  // => analytical t_cross = 2,004,167 us!
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 2000000ULL, make_hdr(fid++, 2000000ULL, Eigen::Vector3d(9.90, 1.62, 1.8)));
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 2008333ULL, make_hdr(fid++, 2008333ULL, Eigen::Vector3d(10.10, 1.62, 1.8)));

  auto splits = daemon.store().list_session_splits(session_id);
  AR_EXPECT_TRUE(splits.size() == 1u);
  AR_EXPECT_TRUE(splits[0].to_gate_seq == 0);
  AR_EXPECT_NEAR(static_cast<double>(splits[0].t_cross_steady_us), 2004166.5, 5.0);
  AR_EXPECT_NEAR(splits[0].portal_offset_y_m, 1.62, 1e-4);

  // Case D: Traverse elevated 14m-high 35-deg pitched Gate 1 along its local +X normal -> completes Lap 1!
  const Sophus::SE3d T_wg1(q_elev, Eigen::Vector3d(20.0, 15.0, 14.0));
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 4000000ULL, make_hdr(fid++, 4000000ULL, T_wg1 * Eigen::Vector3d(-0.8, -0.2, 0.3)));
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 4008333ULL, make_hdr(fid++, 4008333ULL, T_wg1 * Eigen::Vector3d(+0.8, -0.2, 0.3)));

  auto laps = daemon.store().list_session_laps(session_id);
  AR_EXPECT_TRUE(laps.size() == 1u);
  AR_EXPECT_TRUE(laps[0].lap_number == 1);
  AR_EXPECT_NEAR(static_cast<double>(laps[0].lap_duration_us), 3004166.5, 10.0);

  // Complete Lap 2 on Drone 0 (Gate 0 at ~5.5s, Gate 1 at ~7.0s)
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 5500000ULL, make_hdr(fid++, 5500000ULL, Eigen::Vector3d(9.5, 0.1, 1.8)));
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 5508333ULL, make_hdr(fid++, 5508333ULL, Eigen::Vector3d(10.5, 0.1, 1.8)));
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 7000000ULL, make_hdr(fid++, 7000000ULL, T_wg1 * Eigen::Vector3d(-0.6, 0.0, 0.0)));
  daemon.race_engine().ingest_drone_pose_sample(
      d0, 7008333ULL, make_hdr(fid++, 7008333ULL, T_wg1 * Eigen::Vector3d(+0.6, 0.0, 0.0)));

  // Step SITL spline engine so Drone 1 also finishes its 2 laps automatically!
  std::uint64_t sim_t = 7016666ULL;
  for (int step = 0; step < 3600 && daemon.race_engine().has_active_session(); ++step) {
    sim_t += 8333ULL;
    daemon.race_engine().tick(1.0 / 120.0, sim_t);
  }
  AR_EXPECT_TRUE(!daemon.race_engine().has_active_session());

  // Verify Blackbox Vault artifacts, SQLite stats, and CRC32-valid H.265 PREFIX_SEI_NUT payload!
  const auto details = parse_resp(daemon.handle_http_request(
      "GET", "/api/v1/sessions/" + session_id + "/details", ""));
  AR_EXPECT_TRUE(details["ok"].get<bool>());
  AR_EXPECT_TRUE(details["session"]["state"].get<std::string>() == "completed");
  AR_EXPECT_TRUE(details["laps"].size() == 4u);  // 2 drones x 2 laps
  AR_EXPECT_TRUE(details["blackbox_artifacts"].size() == 2u);

  for (const auto& art : details["blackbox_artifacts"]) {
    const std::string h265_p = art["video_sei_h265_path"].get<std::string>();
    const std::string tel_p = art["telemetry_jsonl_path"].get<std::string>();
    AR_EXPECT_TRUE(std::filesystem::exists(h265_p));
    AR_EXPECT_TRUE(std::filesystem::exists(tel_p));
    AR_EXPECT_TRUE(art["recorded_frames"].get<int>() > 5);

    std::ifstream hfs(h265_p, std::ios::binary);
    std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(hfs)),
                                    std::istreambuf_iterator<char>());
    AR_EXPECT_TRUE(!bytes.empty());
    const auto unpacked_sei = extract_pose_sei_from_annex_b_au(bytes);
    AR_EXPECT_TRUE(unpacked_sei.has_value());
    AR_EXPECT_TRUE((unpacked_sei->flags & PoseHeaderFlags::kPoseValid) != 0);
  }

  cleanup_temp_test_dir(tmp);
}

AR_FPV_TEST(LiveLoopbackHttpAndTileCacheRoundtrip) {
  using namespace ar_fpv::gsd;
  const auto tmp = make_temp_test_dir("http_socket");

  DaemonConfig cfg{};
  cfg.data_dir = tmp.string();
  cfg.port = 0;  // Ephemeral OS port
  GroundstationDaemon daemon(cfg);
  AR_EXPECT_TRUE(daemon.initialize(nullptr));
  AR_EXPECT_TRUE(daemon.start_server(nullptr));
  AR_EXPECT_TRUE(daemon.bound_port() > 0);

  auto raw_http_get = [&](const std::string& path) -> std::string {
    AR_EXPECT_TRUE(ar_fpv::net::ensure_sockets_initialized());
    const ar_fpv::net::SocketHandle fd = ::socket(AF_INET, SOCK_STREAM, 0);
    AR_EXPECT_TRUE(fd != ar_fpv::net::kInvalidSocket);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(daemon.bound_port());
    ::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    AR_EXPECT_TRUE(::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    const std::string req =
        "GET " + path + " HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n";
    AR_EXPECT_TRUE(
        ar_fpv::net::socket_send(fd, req.data(), req.size()) ==
        static_cast<ar_fpv::net::SSize>(req.size()));
    std::string resp;
    char buf[2048];
    while (true) {
      const ar_fpv::net::SSize n = ar_fpv::net::socket_recv(fd, buf, sizeof(buf));
      if (n <= 0) break;
      resp.append(buf, static_cast<std::size_t>(n));
    }
    ar_fpv::net::close_socket(fd);
    return resp;
  };

  const std::string health_raw = raw_http_get("/api/v1/health");
  AR_EXPECT_TRUE(health_raw.find("200 OK") != std::string::npos);
  AR_EXPECT_TRUE(health_raw.find("\"ar_fpv_gsd\"") != std::string::npos);

  const std::string tile_raw = raw_http_get("/api/v1/tiles/offline_tactical_grid/16/15000/27000");
  AR_EXPECT_TRUE(tile_raw.find("200 OK") != std::string::npos);
  AR_EXPECT_TRUE(tile_raw.find("<svg") != std::string::npos);

  daemon.stop_server();
  cleanup_temp_test_dir(tmp);
}

AR_FPV_TEST(MultiDronePeerTrailCompositorSessionIsolation) {
  using namespace ar_fpv;
  using namespace ar_fpv::gsd;

  CompositorSessionPool pool;
  PeerGraphicsConfig pcfg{};
  pcfg.enabled = true;
  pcfg.trail_duration_s = 1.5;
  pcfg.tracker_mode = PeerTrackerMode::kNullRtkOnly;

  pool.register_participant_appearance("drone_alpha", "#14f1d9", BeaconColorPreset::electric_cyan(), 0);
  pool.register_participant_appearance("drone_bravo", "#f226d9", BeaconColorPreset::electric_magenta(), 0);
  pool.configure_drone_session("drone_alpha", "HDMI-A-1", {}, pcfg);
  pool.configure_drone_session("drone_bravo", "DP-1", {}, pcfg);

  // Push 1.0 s of forward motion for drone_bravo ONLY; drone_alpha stays near pad
  for (int k = 0; k <= 30; ++k) {
    StampedPoseState sb{};
    sb.t_us = 1000000ULL + static_cast<std::uint64_t>(k) * 33333ULL;
    sb.T_world_body = Sophus::SE3d(
        Eigen::Quaterniond::Identity(), Eigen::Vector3d(6.0 + 0.4 * k, 0.5, 2.0));
    sb.T_world_cam = sb.T_world_body;
    pool.broadcast_drone_pose_state("drone_bravo", sb);
  }

  KannalaBrandtIntrinsics intr{};
  intr.width = 1280;
  intr.height = 720;
  intr.fx = 611.15;
  intr.fy = 611.15;
  intr.cx = 640.0;
  intr.cy = 360.0;

  SyncedFramePacket pkt_alpha{};
  pkt_alpha.has_valid_sei = true;
  pkt_alpha.intrinsics = intr;
  pkt_alpha.pose_header.flags = PoseHeaderFlags::kPoseValid | PoseHeaderFlags::kRtkFixed;
  pkt_alpha.pose_header.t_exp_mid_us = 2000000ULL;
  pkt_alpha.pose_header.T_world_cam =
      FramePoseHeader::to_wire_pose(Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(0.0, 0.0, 2.0)));
  pkt_alpha.pose_header.T_world_body = pkt_alpha.pose_header.T_world_cam;

  std::vector<ColoredVertexEnu> gates_a, peer_trails_a;
  const auto res_a = pool.process_drone_frame("drone_alpha", pkt_alpha, &gates_a, &peer_trails_a);
  AR_EXPECT_TRUE(res_a.render_world_ar);
  // drone_alpha MUST see drone_bravo's magenta trail!
  AR_EXPECT_TRUE(!peer_trails_a.empty());
  AR_EXPECT_TRUE(peer_trails_a[0].rgba.x() > 0.8f && peer_trails_a[0].rgba.z() > 0.7f);

  // Meanwhile drone_bravo has NO peer telemetry from drone_alpha yet -> MUST NOT draw its own self-trail!
  std::vector<ColoredVertexEnu> gates_b, peer_trails_b;
  const auto res_b = pool.process_drone_frame("drone_bravo", pkt_alpha, &gates_b, &peer_trails_b);
  AR_EXPECT_TRUE(res_b.render_world_ar);
  AR_EXPECT_TRUE(peer_trails_b.empty());

  const auto diag = pool.snapshot_diagnostics_json();
  AR_EXPECT_TRUE(diag["sessions"].size() == 2u);

  // Verify live toggle & ammo-gated Battle Mode gameplay directives via GroundstationDaemon HTTP API
  const auto tmp = make_temp_test_dir("peer_fx_api");
  DaemonConfig dcfg{};
  dcfg.data_dir = tmp.string();
  dcfg.port = 0;
  GroundstationDaemon daemon(dcfg);
  AR_EXPECT_TRUE(daemon.initialize(nullptr));

  daemon.compositor_pool().register_participant_appearance(
      "drone_alpha", "#14f1d9", BeaconColorPreset::electric_cyan(), 0);
  daemon.compositor_pool().register_participant_appearance(
      "drone_bravo", "#f226d9", BeaconColorPreset::electric_magenta(), 0);
  daemon.compositor_pool().configure_drone_session("drone_alpha", "HDMI-A-1", {}, pcfg);
  daemon.compositor_pool().configure_drone_session("drone_bravo", "DP-1", {}, pcfg);
  for (int k = 0; k <= 10; ++k) {
    StampedPoseState sb{};
    sb.t_us = 1000000ULL + static_cast<std::uint64_t>(k) * 100000ULL;
    sb.T_world_body = Sophus::SE3d(
        Eigen::Quaterniond::Identity(), Eigen::Vector3d(18.0 + 0.2 * k, 0.0, 2.0));
    sb.T_world_cam = sb.T_world_body;
    daemon.compositor_pool().broadcast_drone_pose_state("drone_bravo", sb);
  }

  // Live PATCH /api/v1/race/peer_graphics: turn trails OFF, keep distant diamond ON
  const auto patch_resp = daemon.handle_http_request(
      "PATCH",
      "/api/v1/race/peer_graphics",
      R"({"trail_enabled": false, "distant_reticle_enabled": true})");
  AR_EXPECT_TRUE(patch_resp.status_code == 200);
  std::vector<ColoredVertexEnu> ga, pa;
  daemon.compositor_pool().process_drone_frame("drone_alpha", pkt_alpha, &ga, &pa);
  AR_EXPECT_TRUE(pa.size() == 24u);  // Only the 4-quad distant diamond reticle!

  // Live PUT /api/v1/race/gameplay_overlay: disable racing diamond, engage ammo-gated lock-on (ammo=1)
  const auto lock_resp = daemon.handle_http_request(
      "PUT",
      "/api/v1/race/gameplay_overlay",
      R"({
        "drone_id": "drone_alpha",
        "ammo_remaining": 1,
        "ability_trigger_active": true,
        "peer_directives": {
          "drone_bravo": {
            "allow_trail": false,
            "allow_reticle": false,
            "targetable": true,
            "lock_state": "locked",
            "lock_progress_01": 1.0
          }
        }
      })");
  AR_EXPECT_TRUE(lock_resp.status_code == 200);
  pa.clear();
  daemon.compositor_pool().process_drone_frame("drone_alpha", pkt_alpha, &ga, &pa);
  AR_EXPECT_TRUE(pa.size() == 72u);  // 4 corner brackets (48) + inner locked pip (24)

  // Deplete ammo to 0 with trigger released -> lock overlay immediately extinguishes!
  const auto empty_resp = daemon.handle_http_request(
      "PUT",
      "/api/v1/race/gameplay_overlay",
      R"({
        "drone_id": "drone_alpha",
        "ammo_remaining": 0,
        "ability_trigger_active": false,
        "peer_directives": {
          "drone_bravo": {
            "allow_trail": false,
            "allow_reticle": false,
            "targetable": true,
            "lock_state": "locked",
            "lock_progress_01": 1.0
          }
        }
      })");
  AR_EXPECT_TRUE(empty_resp.status_code == 200);
  pa.clear();
  daemon.compositor_pool().process_drone_frame("drone_alpha", pkt_alpha, &ga, &pa);
  AR_EXPECT_TRUE(pa.empty());

  cleanup_temp_test_dir(tmp);
}

AR_FPV_TEST(MastBridgeUdpTelemetryHeartbeatAndRtpH265Reassembly) {
  using namespace ar_fpv;
  using namespace ar_fpv::gsd;

  const auto tmp = make_temp_test_dir("mast_bridge");
  DaemonConfig dcfg{};
  dcfg.data_dir = tmp.string();
  dcfg.port = 0;
  GroundstationDaemon daemon(dcfg);
  AR_EXPECT_TRUE(daemon.initialize(nullptr));

  // Switch Stage 1 RF topology to Ethernet / USB-C Ground-Mast Bridge on ephemeral UDP port
  const nlohmann::json set_body = {
      {"backend_mode", "hardware"},
      {"wfb_config", {
          {"transport_mode", "mast_bridge_udp"},
          {"channel_5ghz", 153},
          {"fec_k", 8},
          {"fec_n", 12},
          {"mast_bind_host", "127.0.0.1"},
          {"mast_video_udp_port", 5600},
          {"mast_telemetry_udp_port", 0},
          {"mast_control_endpoint", "127.0.0.1:59999"},
      }},
  };
  const auto save_resp = daemon.handle_http_request("PUT", "/api/v1/setup/settings", set_body.dump());
  AR_EXPECT_TRUE(save_resp.status_code == 200);
  AR_EXPECT_TRUE(daemon.mast_bridge().is_listening());
  const std::uint16_t mast_port = daemon.mast_bridge().bound_port();
  AR_EXPECT_TRUE(mast_port > 0);

  // Configure two sessions in CompositorSessionPool to verify 1PPS UDP peer poses stream through
  PeerGraphicsConfig pcfg{};
  pcfg.enabled = true;
  pcfg.tracker_mode = PeerTrackerMode::kNullRtkOnly;
  daemon.compositor_pool().register_participant_appearance("drone_alpha", "#14f1d9");
  daemon.compositor_pool().register_participant_appearance("drone_bravo", "#f226d9");
  daemon.compositor_pool().configure_drone_session("drone_alpha", "HDMI-A-1", {}, pcfg);
  daemon.compositor_pool().configure_drone_session("drone_bravo", "DP-1", {}, pcfg);

  // Transmit 1 Hz mast heartbeat + 1PPS peer pose packets over real OS UDP socket
  AR_EXPECT_TRUE(net::ensure_sockets_initialized());
  const net::SocketHandle tx = ::socket(AF_INET, SOCK_DGRAM, 0);
  AR_EXPECT_TRUE(tx != net::kInvalidSocket);
  sockaddr_in dst{};
  dst.sin_family = AF_INET;
  dst.sin_port = htons(mast_port);
  ::inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);

  auto send_json_udp = [&](const nlohmann::json& j) {
    const std::string s = j.dump();
    AR_EXPECT_TRUE(
        net::socket_sendto(
            tx, s.data(), s.size(), reinterpret_cast<const sockaddr*>(&dst), sizeof(dst)) ==
        static_cast<net::SSize>(s.size()));
  };

  send_json_udp({
      {"type", "mast_status"},
      {"mast_id", "mast_test_sbc"},
      {"wfb_ready", true},
      {"channel_5ghz", 153},
      {"rssi_dbm", -46},
      {"rtk_fix", "FIXED_BASE_RTCM3"},
      {"satellites", 24},
      {"survey_acc_m", 0.011},
  });

  for (int k = 0; k <= 12; ++k) {
    send_json_udp({
        {"type", "peer_pose_1pps"},
        {"drone_id", "drone_bravo"},
        {"t_1pps_us", 5000000ULL + static_cast<std::uint64_t>(k) * 50000ULL},
        {"p_enu_m", {8.0 + 0.3 * k, 0.2, 2.5}},
        {"q_enu_flu_xyzw", {0.0, 0.0, 0.0, 1.0}},
        {"v_enu_mps", {6.0, 0.0, 0.0}},
    });
  }
  net::close_socket(tx);

  std::size_t n_pkts = 0;
  for (int attempt = 0; attempt < 40 && n_pkts < 14u; ++attempt) {
    const std::uint64_t now_us = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    n_pkts += daemon.mast_bridge().poll_and_dispatch(now_us, &daemon.compositor_pool());
    if (n_pkts < 14u) {
      std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
  }
  AR_EXPECT_TRUE(n_pkts == 14u);

  const auto probe_j = parse_resp(daemon.handle_http_request("GET", "/api/v1/setup/probe", ""));
  AR_EXPECT_TRUE(probe_j["readiness"]["overall_ready"].get<bool>());
  AR_EXPECT_TRUE(probe_j["readiness"]["wfb_rf_audit"]["ready"].get<bool>());
  AR_EXPECT_TRUE(probe_j["readiness"]["wfb_rf_audit"]["mast_bridge"]["heartbeat_fresh"].get<bool>());
  AR_EXPECT_TRUE(probe_j["readiness"]["wfb_rf_audit"]["mast_bridge"]["rssi_dbm"].get<int>() == -46);
  AR_EXPECT_TRUE(probe_j["readiness"]["rtk_base_audit"]["ready"].get<bool>());

  // Verify RFC 7798 RTP H.265 (Single-NALU PREFIX_SEI_NUT + FU-fragmented Slice + Marker M=1)
  UdpLinkEmulator rtp_rx;
  AR_EXPECT_TRUE(rtp_rx.initialize_receiver("127.0.0.1", 0));

  FramePoseHeader hdr{};
  hdr.frame_id = 77;
  hdr.t_exp_mid_us = 5500000ULL;
  hdr.flags = PoseHeaderFlags::kPoseValid | PoseHeaderFlags::kRtkFixed;
  const auto sei_annex_b_opt = pack_h265_prefix_sei_nalu(hdr);
  AR_EXPECT_TRUE(sei_annex_b_opt.has_value());
  const std::vector<std::uint8_t>& sei_annex_b = *sei_annex_b_opt;
  // Strip 4-byte 00 00 00 01 start code to form raw HEVC NALU for RTP Single-NALU packet
  AR_EXPECT_TRUE(sei_annex_b.size() > 6u);
  const std::vector<std::uint8_t> sei_nalu(sei_annex_b.begin() + 4, sei_annex_b.end());

  const net::SocketHandle rtp_tx = ::socket(AF_INET, SOCK_DGRAM, 0);
  AR_EXPECT_TRUE(rtp_tx != net::kInvalidSocket);
  sockaddr_in rtp_dst{};
  rtp_dst.sin_family = AF_INET;
  rtp_dst.sin_port = htons(rtp_rx.bound_port());
  ::inet_pton(AF_INET, "127.0.0.1", &rtp_dst.sin_addr);

  auto make_rtp_hdr = [](bool marker, std::uint16_t seq, std::uint32_t ts) {
    std::vector<std::uint8_t> h(12, 0u);
    h[0] = 0x80u;  // V=2
    h[1] = static_cast<std::uint8_t>((marker ? 0x80u : 0x00u) | 96u);
    h[2] = static_cast<std::uint8_t>((seq >> 8u) & 0xFFu);
    h[3] = static_cast<std::uint8_t>(seq & 0xFFu);
    h[4] = static_cast<std::uint8_t>((ts >> 24u) & 0xFFu);
    h[5] = static_cast<std::uint8_t>((ts >> 16u) & 0xFFu);
    h[6] = static_cast<std::uint8_t>((ts >> 8u) & 0xFFu);
    h[7] = static_cast<std::uint8_t>(ts & 0xFFu);
    return h;
  };

  // Packet 1: Single-NALU PREFIX_SEI_NUT (M=0, ts=90000)
  {
    auto p1 = make_rtp_hdr(false, 1, 90000u);
    p1.insert(p1.end(), sei_nalu.begin(), sei_nalu.end());
    net::socket_sendto(rtp_tx, p1.data(), p1.size(), reinterpret_cast<const sockaddr*>(&rtp_dst), sizeof(rtp_dst));
  }
  // Packet 2 & 3: FU-fragmented IDR slice (orig nal_type = 19 -> PayloadHdr nal_type = 49)
  {
    auto p2 = make_rtp_hdr(false, 2, 90000u);
    p2.push_back(static_cast<std::uint8_t>(49u << 1u));
    p2.push_back(0x01u);
    p2.push_back(static_cast<std::uint8_t>(0x80u | 19u));  // S=1, E=0, Type=19
    for (int i = 0; i < 64; ++i) p2.push_back(static_cast<std::uint8_t>(0xA0 + (i & 0x0F)));
    net::socket_sendto(rtp_tx, p2.data(), p2.size(), reinterpret_cast<const sockaddr*>(&rtp_dst), sizeof(rtp_dst));

    auto p3 = make_rtp_hdr(true, 3, 90000u);  // M=1 completes Access Unit!
    p3.push_back(static_cast<std::uint8_t>(49u << 1u));
    p3.push_back(0x01u);
    p3.push_back(static_cast<std::uint8_t>(0x40u | 19u));  // S=0, E=1, Type=19
    for (int i = 0; i < 48; ++i) p3.push_back(static_cast<std::uint8_t>(0xB0 + (i & 0x0F)));
    net::socket_sendto(rtp_tx, p3.data(), p3.size(), reinterpret_cast<const sockaddr*>(&rtp_dst), sizeof(rtp_dst));
  }
  net::close_socket(rtp_tx);

  std::optional<std::vector<std::uint8_t>> rtp_au;
  for (int attempt = 0; attempt < 40 && !rtp_au.has_value(); ++attempt) {
    rtp_au = rtp_rx.receive_access_unit();
    if (!rtp_au.has_value()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
  }
  AR_EXPECT_TRUE(rtp_au.has_value());
  AuSeqKeyedSeiDemuxer demux(16);
  const std::uint64_t seq = demux.ingest_access_unit(*rtp_au);
  const auto unpacked = demux.take_pose_for_decoded_au(seq);
  AR_EXPECT_TRUE(unpacked.has_value());
  AR_EXPECT_TRUE(unpacked->frame_id == 77ULL);
  AR_EXPECT_TRUE(unpacked->t_exp_mid_us == 5500000ULL);

  cleanup_temp_test_dir(tmp);
}

AR_FPV_TEST(StaticWebAssetServingPathTraversalAndAuthShutdown) {
  using namespace ar_fpv::gsd;

  const auto tmp = make_temp_test_dir("static_web_and_shutdown");
  const auto web_dir = tmp / "web";
  std::filesystem::create_directories(web_dir / "assets");
  {
    std::ofstream ofs(web_dir / "index.html");
    ofs << "<!doctype html><html><body>WorldLock Portable UI</body></html>";
  }
  {
    std::ofstream ofs(web_dir / "assets" / "app.js");
    ofs << "console.log('worldlock_ok');";
  }

  DaemonConfig cfg{};
  cfg.data_dir = (tmp / "data").string();
  cfg.static_web_dir = web_dir.string();
  cfg.shutdown_token = "secret_supervisor_tok_42";
  cfg.port = 0;

  GroundstationDaemon daemon(cfg);
  AR_EXPECT_TRUE(daemon.initialize(nullptr));

  const auto root_r = daemon.handle_http_request("GET", "/", "");
  AR_EXPECT_TRUE(root_r.status_code == 200);
  AR_EXPECT_TRUE(root_r.content_type.find("text/html") != std::string::npos);

  const auto js_r = daemon.handle_http_request("GET", "/assets/app.js", "");
  AR_EXPECT_TRUE(js_r.status_code == 200);
  AR_EXPECT_TRUE(js_r.content_type.find("javascript") != std::string::npos);

  // SPA extensionless route falls back to index.html
  const auto spa_r = daemon.handle_http_request("GET", "/stage/race-control", "");
  AR_EXPECT_TRUE(spa_r.status_code == 200);

  // Directory traversal MUST be rejected with 403
  const auto trav_r = daemon.handle_http_request("GET", "/../../etc/passwd", "");
  AR_EXPECT_TRUE(trav_r.status_code == 403);

  // Shutdown security: non-loopback or missing/invalid token MUST fail with 403
  AR_EXPECT_TRUE(
      daemon.handle_http_request("POST", "/api/v1/system/shutdown", "{}", {}, true).status_code ==
      403);
  AR_EXPECT_TRUE(
      daemon.handle_http_request(
                "POST",
                "/api/v1/system/shutdown",
                "{}",
                {{"x-worldlock-shutdown-token", "secret_supervisor_tok_42"}},
                false)
          .status_code == 403);
  AR_EXPECT_TRUE(!daemon.shutdown_requested());

  // Valid loopback + token triggers clean shutdown
  bool cb_fired = false;
  daemon.set_shutdown_callback([&]() { cb_fired = true; });
  const auto ok_shut = daemon.handle_http_request(
      "POST",
      "/api/v1/system/shutdown",
      "{}",
      {{"x-worldlock-shutdown-token", "secret_supervisor_tok_42"}},
      true);
  AR_EXPECT_TRUE(ok_shut.status_code == 200);
  AR_EXPECT_TRUE(daemon.shutdown_requested());
  AR_EXPECT_TRUE(cb_fired);

  cleanup_temp_test_dir(tmp);
}

#if defined(AR_FPV_HAS_VULKAN)
AR_FPV_TEST(EmbeddedSpirvZeroDiskShaderRelocatability) {
  using namespace ar_fpv;
  KannalaBrandtIntrinsics intr{};
  intr.width = 640;
  intr.height = 360;
  intr.fx = 305.0;
  intr.fy = 305.0;
  intr.cx = 320.0;
  intr.cy = 180.0;

  PyramidMultiviewConfig pyr{};
  pyr.face_resolution = 256;

  // Pass a nonexistent directory so shader creation MUST succeed purely from embedded C++20 SPIR-V
  VulkanMultiviewPipeline pipe;
  if (pipe.initialize(intr, pyr, "/tmp/ar_fpv_nonexistent_spv_dir_reloc_check")) {
    VulkanRoiComputeDispatcher roi_disp;
    AR_EXPECT_TRUE(roi_disp.initialize_shared(
        pipe.shared_video_device(),
        [&]() { pipe.lock_queue(); },
        [&]() { pipe.unlock_queue(); },
        ""));
  }
}
#endif

int main() {
  return ar_fpv::testing::run_all();
}
