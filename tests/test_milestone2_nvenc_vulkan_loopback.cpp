#include "minimal_test.hpp"

#include <cstdio>
#include <unordered_set>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_compositor_engine.hpp"
#include "capture_stamper.hpp"
#include "in_band_sei_vulkan_transport.hpp"
#include "kannala_brandt.hpp"
#include "nvenc_hevc_encoder.hpp"
#include "pose_ring_buffer.hpp"
#include "udp_link_emulator.hpp"
#include "vulkan_multiview_pipeline.hpp"

AR_FPV_TEST(ZeroCopyNvencToVulkanVideoNv12CompositeAndPacketLossResilience) {
  ar_fpv::KannalaBrandtIntrinsics intr{};
  intr.width = 1280;
  intr.height = 720;
  intr.fx = 550.0;
  intr.fy = 550.0;
  intr.cx = 640.0;
  intr.cy = 360.0;
  intr.k = {-0.02, 0.003, 0.0, 0.0};
  intr.max_fov_deg = 140.0;

  // Camera at (0, 0, 2.0) looking East (+X_ENU)
  Eigen::Matrix3d R_enu_rdf = Eigen::Matrix3d::Zero();
  R_enu_rdf(1, 0) = -1.0;
  R_enu_rdf(2, 1) = -1.0;
  R_enu_rdf(0, 2) = +1.0;

  ar_fpv::PoseRingBuffer pose_ring(512, 15000);
  for (std::uint64_t t_us = 0; t_us <= 600000; t_us += 2000) {
    ar_fpv::StampedPoseState s{};
    s.t_us = t_us;
    s.T_world_cam = Sophus::SE3d(
        Eigen::Quaterniond(R_enu_rdf),
        Eigen::Vector3d(0.00001 * static_cast<double>(t_us), 0.0, 2.0));
    s.T_world_body = s.T_world_cam;
    s.omega_cam_rdf = Eigen::Vector3d(0.0, 0.0, 2.5);
    s.pos_std_m = 0.01f;
    s.att_std_rad = 0.001f;
    s.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    pose_ring.push_state(s);
  }

  ar_fpv::CaptureStamper stamper(pose_ring, intr.intrinsics_id);
  ar_fpv::NvencEncoderConfig enc_cfg{};
  enc_cfg.width = intr.width;
  enc_cfg.height = intr.height;
  enc_cfg.fps = 120;
  enc_cfg.bitrate_bps = 16000000;
  enc_cfg.slices = 4;
  enc_cfg.periodic_intra_refresh = true;
  enc_cfg.intra_refresh_period_frames = 20;

  ar_fpv::NvencHevcEncoder encoder;
  AR_EXPECT_TRUE(encoder.initialize(enc_cfg));

  ar_fpv::UdpLinkEmulator udp_link;
  AR_EXPECT_TRUE(udp_link.initialize());

  // Inject BOTH RF fault classes over real Linux UDP sockets + verify intra-refresh healing:
  // 1. Frames 3, 4, 5: Corrupt PREFIX_SEI_NUT while keeping H.265 video slices intact!
  //    (Verifies Policy beta coasts frames 3 & 4, suppresses AR + displays intact 191-gray video
  //     on frame 5, and recovers AR immediately on frame 6!)
  // 2. Frames 10 & 11: Drop H.265 video slice packets while keeping PREFIX_SEI_NUT intact!
  //    (Verifies AuSeqKeyedSeiDemuxer evicts orphaned SEIs so Frame 12+ has 0 pose desync, AND
  //     periodic intra-refresh heals the decoded video back to 191-gray by Frame 35 without IDRs!)
  udp_link.set_corrupt_sei_keep_video_frames({3u, 4u, 5u});
  udp_link.set_drop_video_keep_sei_frames({10u, 11u});

  ar_fpv::PyramidMultiviewConfig pyr{};
  ar_fpv::VulkanMultiviewPipeline vk_pipeline;
  AR_EXPECT_TRUE(vk_pipeline.initialize(intr, pyr));

  ar_fpv::InBandSeiVulkanVideoTransport transport;
  AR_EXPECT_TRUE(transport.initialize(vk_pipeline, intr, &udp_link));

  ar_fpv::ArCompositorEngine compositor(pyr);

  const std::vector<Eigen::Vector3f> occ_tris = {
      {6.0f, -8.0f, -2.0f}, {6.0f, +0.4f, -2.0f}, {6.0f, +0.4f, +7.0f},
  };
  const Eigen::Vector4f cyan(0.0f, 1.0f, 1.0f, 1.0f);
  const std::vector<ar_fpv::ColoredVertexEnu> ar_tris = {
      {{12.0f, -5.0f, -1.0f}, cyan}, {{12.0f, +5.0f, -1.0f}, cyan}, {{12.0f, +5.0f, +5.0f}, cyan},
      {{12.0f, -5.0f, -1.0f}, cyan}, {{12.0f, +5.0f, +5.0f}, cyan}, {{12.0f, -5.0f, +5.0f}, cyan},
  };

  // Narrow-range ITU-R BT.709 neutral gray NV12 frame: Y=180 -> linear RGB ~191, UV=128
  const std::vector<std::uint8_t> y_plane(intr.width * intr.height, 180u);
  const std::vector<std::uint8_t> uv_plane(intr.width * (intr.height / 2u), 128u);

  int valid_decoded_frames = 0;
  bool saw_coast_1 = false;
  bool saw_coast_2 = false;
  bool saw_suppress_3 = false;
  bool saw_recovery_after_suppress = false;
  bool saw_post_drop_pose_sync = false;

  for (std::uint32_t fid = 0; fid < 36; ++fid) {
    const std::uint64_t t_trig_us = 10000ULL + static_cast<std::uint64_t>(fid) * 8333ULL;
    const auto enc_res =
        encoder.encode_and_stamp_nv12(stamper, fid, t_trig_us, 2000ULL, y_plane, uv_plane);
    AR_EXPECT_TRUE(enc_res.has_value());
    AR_EXPECT_TRUE(udp_link.transmit_access_unit(fid, enc_res->access_unit.annex_b_bytes));

    auto pkt_opt = transport.poll_next_frame();
    if (fid == 10u || fid == 11u) {
      AR_EXPECT_TRUE(!pkt_opt.has_value());
      continue;
    }

    AR_EXPECT_TRUE(pkt_opt.has_value());
    ++valid_decoded_frames;

    const ar_fpv::ResolvedRenderPose resolved = compositor.process_frame(*pkt_opt);

    if (fid == 3u) {
      AR_EXPECT_TRUE(!pkt_opt->has_valid_sei);
      AR_EXPECT_TRUE(resolved.render_world_ar && resolved.coasted_frames == 1u);
      saw_coast_1 = true;
    } else if (fid == 4u) {
      AR_EXPECT_TRUE(!pkt_opt->has_valid_sei);
      AR_EXPECT_TRUE(resolved.render_world_ar && resolved.coasted_frames == 2u);
      saw_coast_2 = true;
    } else if (fid == 5u) {
      AR_EXPECT_TRUE(!pkt_opt->has_valid_sei);
      AR_EXPECT_TRUE(!resolved.render_world_ar && resolved.hud_tracking_warning);
      saw_suppress_3 = true;
    } else {
      // Every surviving frame (including Frame 12 right after dropped P-frames 10 & 11!)
      // MUST match its exact transmitted frame_id (0 FIFO pose shift!)
      AR_EXPECT_TRUE(pkt_opt->has_valid_sei);
      AR_EXPECT_TRUE(pkt_opt->pose_header.frame_id == fid);
      AR_EXPECT_TRUE(resolved.render_world_ar && !resolved.hud_tracking_warning);
      if (fid == 6u) {
        saw_recovery_after_suppress = true;
      }
      if (fid == 12u) {
        saw_post_drop_pose_sync = true;
      }
    }

    std::vector<std::uint8_t> rgba_out;
    const bool do_readback = (fid == 0u || fid == 5u || fid == 35u);
    AR_EXPECT_TRUE(vk_pipeline.render_zero_copy_nv12(
        resolved.T_world_cam, pkt_opt->image, occ_tris, ar_tris,
        resolved.ar_opacity, do_readback ? &rgba_out : nullptr, nullptr));
    transport.release_active_frame(pkt_opt->image.vk_wait_value);

    if (fid == 0u) {
      const std::size_t bg_idx = (10u * intr.width + 10u) * 4u;
      AR_EXPECT_TRUE(rgba_out[bg_idx + 0] >= 180u && rgba_out[bg_idx + 0] <= 202u);
      AR_EXPECT_TRUE(rgba_out[bg_idx + 1] >= 180u && rgba_out[bg_idx + 1] <= 202u);
      AR_EXPECT_TRUE(rgba_out[bg_idx + 2] >= 180u && rgba_out[bg_idx + 2] <= 202u);

      const std::size_t unocc_idx = (360u * intr.width + 520u) * 4u;
      const std::size_t occ_idx = (360u * intr.width + 760u) * 4u;
      AR_EXPECT_TRUE(rgba_out[unocc_idx + 0] < 30u && rgba_out[unocc_idx + 1] > 230u &&
                     rgba_out[unocc_idx + 2] > 230u);
      AR_EXPECT_TRUE(rgba_out[occ_idx + 0] >= 180u && rgba_out[occ_idx + 0] <= 202u);
    }
    if (fid == 5u) {
      // Frame 5 (3rd corrupt SEI): Policy beta suppresses cyan gate (ar_opacity = 0) while intact
      // decoded NV12 video presents exact BT.709 gray (~191)!
      const std::size_t unocc_idx = (360u * intr.width + 520u) * 4u;
      AR_EXPECT_TRUE(rgba_out[unocc_idx + 0] >= 180u && rgba_out[unocc_idx + 0] <= 202u);
      AR_EXPECT_TRUE(rgba_out[unocc_idx + 1] >= 180u && rgba_out[unocc_idx + 1] <= 202u);
      AR_EXPECT_TRUE(rgba_out[unocc_idx + 2] >= 180u && rgba_out[unocc_idx + 2] <= 202u);
    }
    if (fid == 35u) {
      // Frame 35 (>20 frames after dropped P-frames 10 & 11): NVENC periodic intra-refresh wave has
      // completely healed the background video back to ~191 gray without a single IDR spike!
      const std::size_t bg_idx = (10u * intr.width + 10u) * 4u;
      AR_EXPECT_TRUE(rgba_out[bg_idx + 0] >= 180u && rgba_out[bg_idx + 0] <= 202u);
    }
  }

  AR_EXPECT_TRUE(valid_decoded_frames == 34);
  AR_EXPECT_TRUE(saw_coast_1 && saw_coast_2 && saw_suppress_3 &&
                 saw_recovery_after_suppress && saw_post_drop_pose_sync);
}

int main() { return ar_fpv::testing::run_all(); }
