#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <numbers>
#include <numeric>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include "ar_compositor_engine.hpp"
#include "capture_stamper.hpp"
#include "in_band_sei_vulkan_transport.hpp"
#include "kannala_brandt.hpp"
#include "nvenc_hevc_encoder.hpp"
#include "pose_ring_buffer.hpp"
#include "udp_link_emulator.hpp"
#include "vulkan_multiview_pipeline.hpp"
#include "drm_lease_presenter.hpp"
#include "windowed_swapchain_presenter.hpp"

namespace {

struct Stats {
  double mean = 0.0;
  double p50 = 0.0;
  double p99 = 0.0;
};

Stats summarize(std::vector<double> v) {
  Stats s{};
  if (v.empty()) {
    return s;
  }
  std::sort(v.begin(), v.end());
  s.mean = std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
  s.p50 = v[v.size() / 2u];
  s.p99 = v[std::min(v.size() - 1u, static_cast<std::size_t>(v.size() * 99u / 100u))];
  return s;
}

ar_fpv::StampedPoseState make_acro_pose(std::uint64_t t_us) {
  constexpr double kPi = std::numbers::pi;
  const double t = static_cast<double>(t_us) * 1e-6;
  const double peak_roll_rad_s = 400.0 * (kPi / 180.0);
  const double freq = 2.0 * kPi * 1.25;

  Eigen::Matrix3d R_enu_rdf_east = Eigen::Matrix3d::Zero();
  R_enu_rdf_east(1, 0) = -1.0;
  R_enu_rdf_east(2, 1) = -1.0;
  R_enu_rdf_east(0, 2) = +1.0;
  const Sophus::SO3d R_base(R_enu_rdf_east);

  auto make_rot = [&](double ts) {
    const double r = (peak_roll_rad_s / freq) * std::sin(freq * ts);
    return R_base * Sophus::SO3d::exp(Eigen::Vector3d(0.15 * r, 0.0, r));
  };

  constexpr double kEps = 1e-5;
  const Sophus::SO3d R_now = make_rot(t);
  const Eigen::Vector3d omega_rdf =
      (make_rot(t - kEps).inverse() * make_rot(t + kEps)).log() / (2.0 * kEps);

  ar_fpv::StampedPoseState s{};
  s.t_us = t_us;
  s.T_world_cam = Sophus::SE3d(R_now.unit_quaternion(), Eigen::Vector3d(10.0 * t, 0.0, 2.5));
  s.T_world_body = s.T_world_cam;
  s.omega_cam_rdf = omega_rdf;
  s.v_world_enu = Eigen::Vector3d(10.0, 0.0, 0.0);
  s.pos_std_m = 0.015f;
  s.att_std_rad = 0.002f;
  s.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
  return s;
}

// Appends a 3D hollow FPV race gate frame (4 emissive posts/bars) in local ENU meters
void append_hollow_race_gate(
    std::vector<ar_fpv::ColoredVertexEnu>& tris,
    float x_enu,
    float y_center_enu,
    float z_center_enu,
    float half_w,
    float half_h,
    float bar_thick,
    const Eigen::Vector4f& color) {
  auto add_quad_yz = [&](float y0, float z0, float y1, float z1) {
    tris.push_back({{x_enu, y0, z0}, color});
    tris.push_back({{x_enu, y1, z0}, color});
    tris.push_back({{x_enu, y1, z1}, color});
    tris.push_back({{x_enu, y0, z0}, color});
    tris.push_back({{x_enu, y1, z1}, color});
    tris.push_back({{x_enu, y0, z1}, color});
  };
  const float yl = y_center_enu - half_w;
  const float yr = y_center_enu + half_w;
  const float zb = z_center_enu - half_h;
  const float zt = z_center_enu + half_h;
  add_quad_yz(yl, zb, yl + bar_thick, zt);  // Left post
  add_quad_yz(yr - bar_thick, zb, yr, zt);  // Right post
  add_quad_yz(yl, zt - bar_thick, yr, zt);  // Top bar
  add_quad_yz(yl, zb, yr, zb + bar_thick);  // Bottom bar
}

}  // namespace

int main(int argc, char** argv) {
  bool mode_1080p = false;
  bool enable_window = false;
  bool enable_drm = false;
  std::string drm_connector = "HDMI-A-1";
  int profile_frames = 180;
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    if (arg == "--1080p") {
      mode_1080p = true;
    } else if (arg == "--window") {
      enable_window = true;
    } else if (arg == "--drm") {
      enable_drm = true;
    } else if (arg == "--drm-connector" && i + 1 < argc) {
      drm_connector = argv[++i];
    } else if (arg == "--frames" && i + 1 < argc) {
      profile_frames = std::max(30, std::atoi(argv[++i]));
    }
  }

  ar_fpv::KannalaBrandtIntrinsics intr{};
  intr.width = mode_1080p ? 1920 : 1280;
  intr.height = mode_1080p ? 1080 : 720;
  intr.fx = mode_1080p ? 916.7 : 611.15;
  intr.fy = intr.fx;
  intr.cx = 0.5 * intr.width;
  intr.cy = 0.5 * intr.height;
  intr.k = {-0.018, 0.003, -0.0004, 0.0};
  intr.max_fov_deg = 140.0;

  ar_fpv::PoseRingBuffer pose_ring(4096, 15000);
  const std::uint64_t max_sim_us =
      100000ULL + static_cast<std::uint64_t>(profile_frames + 30) * 8333ULL;
  for (std::uint64_t t_us = 0; t_us <= max_sim_us; t_us += 2000) {
    pose_ring.push_state(make_acro_pose(t_us));
  }

  ar_fpv::CaptureStamper stamper(pose_ring, intr.intrinsics_id);
  ar_fpv::NvencEncoderConfig enc_cfg{};
  enc_cfg.width = intr.width;
  enc_cfg.height = intr.height;
  enc_cfg.fps = 120;
  enc_cfg.bitrate_bps = mode_1080p ? 22000000 : 14000000;
  enc_cfg.slices = 4;
  enc_cfg.periodic_intra_refresh = true;

  ar_fpv::NvencHevcEncoder encoder;
  if (!encoder.initialize(enc_cfg)) {
    std::fprintf(stderr, "[FAIL] Failed to initialize hardware hevc_nvenc encoder\n");
    return 1;
  }

  ar_fpv::UdpLinkEmulator udp_link;
  if (!udp_link.initialize()) {
    std::fprintf(stderr, "[FAIL] Failed to bind loopback UDP sockets\n");
    return 1;
  }

  ar_fpv::PyramidMultiviewConfig pyr{};
  ar_fpv::VulkanMultiviewPipeline vk_pipeline;
  if (!vk_pipeline.initialize(intr, pyr)) {
    std::fprintf(stderr, "[FAIL] Failed to initialize VulkanMultiviewPipeline\n");
    return 1;
  }

  ar_fpv::InBandSeiVulkanVideoTransport transport;
  if (!transport.initialize(vk_pipeline, intr, &udp_link)) {
    std::fprintf(stderr, "[FAIL] Failed to initialize zero-copy Vulkan Video H.265 decoder\n");
    return 1;
  }

  ar_fpv::WindowedSwapchainPresenter win_presenter;
  ar_fpv::DrmLeasePresenter drm_presenter;
  if (enable_drm) {
    ar_fpv::DrmLeaseConfig dcfg{};
    dcfg.preferred_connector = drm_connector;
    dcfg.target_width = intr.width;
    dcfg.target_height = intr.height;
    if (drm_presenter.initialize_direct_display(vk_pipeline, dcfg)) {
      std::printf("  Direct DRM Goggle Presenter       : %s\n",
                  drm_presenter.status_message().c_str());
    } else {
      std::printf("  Direct DRM Goggle Audit           : %s\n",
                  drm_presenter.status_message().c_str());
    }
  }
  if (enable_window) {
    if (!win_presenter.initialize_window(vk_pipeline, intr.width, intr.height)) {
      std::fprintf(stderr, "[FAIL] Failed to open GLFW Vulkan immediate swapchain window\n");
      return 1;
    }
    std::printf("  Live Window Presenter             : %s (%ux%u)\n",
                win_presenter.active_present_mode_name().c_str(), intr.width, intr.height);
  }

  ar_fpv::ArCompositorEngine compositor(pyr);

  // Static phantom depth-only tree-trunk / pylon obstacle at X = 21 m, Y in [-0.9, -0.1]
  const std::vector<Eigen::Vector3f> occ_tris = {
      {21.0f, -0.9f, 0.0f}, {21.0f, -0.1f, 0.0f}, {21.0f, -0.1f, 5.5f},
      {21.0f, -0.9f, 0.0f}, {21.0f, -0.1f, 5.5f}, {21.0f, -0.9f, 5.5f},
  };
  std::vector<ar_fpv::ColoredVertexEnu> gate_tris;
  append_hollow_race_gate(
      gate_tris, 16.0f, 0.0f, 2.5f, 1.5f, 1.5f, 0.18f, Eigen::Vector4f(0.05f, 0.98f, 0.88f, 1.0f));
  append_hollow_race_gate(
      gate_tris, 27.0f, -0.4f, 2.6f, 1.6f, 1.6f, 0.20f, Eigen::Vector4f(1.00f, 0.45f, 0.10f, 1.0f));
  append_hollow_race_gate(
      gate_tris, 38.0f, +0.5f, 2.5f, 1.6f, 1.6f, 0.20f, Eigen::Vector4f(0.20f, 0.95f, 0.35f, 1.0f));

  std::vector<std::uint8_t> y_plane(static_cast<std::size_t>(intr.width) * intr.height, 150u);
  std::vector<std::uint8_t> uv_plane(
      static_cast<std::size_t>(intr.width) * (intr.height / 2u), 128u);
  // Subtle sky/ground horizon shading in NV12 background (sky slightly blue, ground slightly warm)
  std::memset(y_plane.data(), 182u, y_plane.size() / 2u);
  std::memset(y_plane.data() + y_plane.size() / 2u, 112u, y_plane.size() / 2u);

  constexpr int kWarmupFrames = 12;

  std::vector<double> v_sei_pack_us;
  std::vector<double> v_nvenc_ms;
  std::vector<double> v_udp_ms;
  std::vector<double> v_sei_demux_us;
  std::vector<double> v_vk_dec_ms;
  std::vector<double> v_vk_comp_ms;
  std::vector<double> v_present_ms;
  std::vector<double> v_total_compute_ms;

  for (int f = 0; f < kWarmupFrames + profile_frames; ++f) {
    if (enable_window && win_presenter.window_should_close()) {
      break;
    }
    const std::uint8_t band_luma = static_cast<std::uint8_t>(168 + (f * 3) % 28);
    std::memset(y_plane.data(), band_luma, static_cast<std::size_t>(intr.width) * 32u);

    const std::uint64_t t_trig_us = 20000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
    const auto t_frame0 = std::chrono::steady_clock::now();

    const auto enc_res = encoder.encode_and_stamp_nv12(
        stamper, static_cast<std::uint64_t>(f), t_trig_us, 2000ULL, y_plane, uv_plane);
    if (!enc_res.has_value()) {
      std::fprintf(stderr, "[FAIL] Encode failed on frame %d\n", f);
      return 1;
    }

    const auto t_udp0 = std::chrono::steady_clock::now();
    if (!udp_link.transmit_access_unit(
            static_cast<std::uint32_t>(f), enc_res->access_unit.annex_b_bytes)) {
      std::fprintf(stderr, "[FAIL] UDP transmit failed on frame %d\n", f);
      return 1;
    }
    const auto t_udp1 = std::chrono::steady_clock::now();

    auto pkt_opt = transport.poll_next_frame();
    if (!pkt_opt.has_value() || !pkt_opt->has_valid_sei ||
        pkt_opt->pose_header.frame_id != static_cast<std::uint64_t>(f)) {
      std::fprintf(stderr, "[FAIL] Frame/pose mismatch on frame %d\n", f);
      return 1;
    }

    const auto resolved = compositor.process_frame(*pkt_opt);
    ar_fpv::VulkanRenderMetrics gpu_m{};
    if (!vk_pipeline.render_zero_copy_nv12(
            resolved.T_world_cam, pkt_opt->image, occ_tris, gate_tris,
            resolved.ar_opacity, nullptr, &gpu_m)) {
      std::fprintf(stderr, "[FAIL] Zero-copy NV12 Vulkan composite failed on frame %d\n", f);
      return 1;
    }
    transport.release_active_frame(pkt_opt->image.vk_wait_value);

    const auto t_pres0 = std::chrono::steady_clock::now();
    if (enable_drm && drm_presenter.is_direct_scanout_active()) {
      drm_presenter.present_composited_frame(
          vk_pipeline.output_rgba_image_handle(),
          resolved.T_world_cam,
          resolved.T_world_cam,
          pkt_opt->pose_header.t_exp_mid_us);
    }
    if (enable_window) {
      win_presenter.present_composited_frame(
          vk_pipeline.output_rgba_image_handle(),
          resolved.T_world_cam,
          resolved.T_world_cam,
          pkt_opt->pose_header.t_exp_mid_us);
    }
    const auto t_frame1 = std::chrono::steady_clock::now();

    if (f >= kWarmupFrames) {
      const auto rx_t = transport.last_timings();
      const double udp_tx_ms =
          std::chrono::duration<double, std::milli>(t_udp1 - t_udp0).count();
      const double pres_ms =
          std::chrono::duration<double, std::milli>(t_frame1 - t_pres0).count();
      const double total_ms =
          std::chrono::duration<double, std::milli>(t_frame1 - t_frame0).count();

      v_sei_pack_us.push_back(enc_res->pose_sei_pack_ms * 1000.0);
      v_nvenc_ms.push_back(enc_res->nvenc_encode_ms);
      v_udp_ms.push_back(udp_tx_ms + rx_t.udp_rx_ms);
      v_sei_demux_us.push_back(rx_t.sei_demux_us);
      v_vk_dec_ms.push_back(rx_t.vk_video_decode_ms);
      v_vk_comp_ms.push_back(gpu_m.total_gpu_ms);
      v_present_ms.push_back(pres_ms);
      v_total_compute_ms.push_back(total_ms);
    }

    // Pace windowed preview at ~120 Hz so a human viewer can watch the 3D acro flight!
    if (enable_window) {
      const auto target_end = t_frame0 + std::chrono::microseconds(8333);
      while (std::chrono::steady_clock::now() < target_end) {
      }
    }
  }

  const Stats s_pack = summarize(v_sei_pack_us);
  const Stats s_enc = summarize(v_nvenc_ms);
  const Stats s_udp = summarize(v_udp_ms);
  const Stats s_demux = summarize(v_sei_demux_us);
  const Stats s_dec = summarize(v_vk_dec_ms);
  const Stats s_comp = summarize(v_vk_comp_ms);
  const Stats s_pres = summarize(v_present_ms);
  const Stats s_tot = summarize(v_total_compute_ms);

  constexpr double kPhysicalHardwareBudgetsMs = 1.0 + 7.4 + 3.5 + 4.2;
  const double projected_g2g_mean_ms = s_tot.mean + kPhysicalHardwareBudgetsMs;
  const double projected_g2g_p99_ms = s_tot.p99 + kPhysicalHardwareBudgetsMs;

  std::printf(
      "=== AR FPV Milestone 2 Zero-Copy Hardware Loopback (%ux%u @ 120 Hz, %zu frames) ===\n"
      "  GPU / Codec                       : %s (%s + VK_KHR_video_decode_h265)\n"
      "  Stage 3a Pose Lookup + SEI Pack   : mean=%6.2f us | p50=%6.2f us | p99=%6.2f us\n"
      "  Stage 3b NVENC H.265 ULL Encode   : mean=%6.3f ms | p50=%6.3f ms | p99=%6.3f ms\n"
      "  Stage 4  Kernel UDP MTU Loopback  : mean=%6.3f ms | p50=%6.3f ms | p99=%6.3f ms\n"
      "  Stage 5a Pre-Decode SEI Demux     : mean=%6.2f us | p50=%6.2f us | p99=%6.2f us\n"
      "  Stage 5b Zero-Copy VkVideo Decode : mean=%6.3f ms | p50=%6.3f ms | p99=%6.3f ms\n"
      "  Stage 6  Vulkan Multiview+RayLUT  : mean=%6.3f ms | p50=%6.3f ms | p99=%6.3f ms\n",
      intr.width, intr.height, v_total_compute_ms.size(),
      vk_pipeline.device_name().c_str(), encoder.encoder_name().c_str(),
      s_pack.mean, s_pack.p50, s_pack.p99,
      s_enc.mean, s_enc.p50, s_enc.p99,
      s_udp.mean, s_udp.p50, s_udp.p99,
      s_demux.mean, s_demux.p50, s_demux.p99,
      s_dec.mean, s_dec.p50, s_dec.p99,
      s_comp.mean, s_comp.p50, s_comp.p99);
  if (enable_window) {
    std::printf(
        "  Stage 7w Immediate Swapchain Blit : mean=%6.3f ms | p50=%6.3f ms | p99=%6.3f ms\n",
        s_pres.mean, s_pres.p50, s_pres.p99);
  }
  std::printf(
      "  -------------------------------------------------------------------------------\n"
      "  Measured Codec+UDP+Vulkan Total   : mean=%6.3f ms | p50=%6.3f ms | p99=%6.3f ms\n"
      "  Projected Full Glass-to-Glass     : mean=%6.2f ms | p99=%6.2f ms (budget < 28.0 ms)\n",
      s_tot.mean, s_tot.p50, s_tot.p99,
      projected_g2g_mean_ms, projected_g2g_p99_ms);

  return (projected_g2g_mean_ms < 28.0 && projected_g2g_p99_ms < 30.0) ? 0 : 1;
}
