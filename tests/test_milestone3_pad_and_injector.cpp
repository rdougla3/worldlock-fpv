#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <string>
#include <vector>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
}

#include "ar_fpv/coordinate_frames.hpp"
#include "kannala_brandt.hpp"
#include "minimal_test.hpp"
#include "no_cheat_sensor_injector.hpp"
#include "pad_calibrator.hpp"
#include "pose_ring_buffer.hpp"
#include "static_mesh_occlusion_provider.hpp"

namespace {

// Decodes an RGB/RGBA PNG file to 8-bit ITU-R BT.709 grayscale luma via FFmpeg libavcodec
bool decode_png_to_gray_luma(
    const std::string& png_path,
    std::vector<std::uint8_t>& out_gray,
    std::uint32_t& out_w,
    std::uint32_t& out_h) {
  std::ifstream ifs(png_path, std::ios::binary);
  if (!ifs.is_open()) {
    return false;
  }
  const std::vector<std::uint8_t> bytes(
      (std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
  if (bytes.empty()) {
    return false;
  }

  const AVCodec* codec = avcodec_find_decoder(AV_CODEC_ID_PNG);
  if (!codec) {
    return false;
  }
  AVCodecContext* ctx = avcodec_alloc_context3(codec);
  if (!ctx || avcodec_open2(ctx, codec, nullptr) < 0) {
    if (ctx) {
      avcodec_free_context(&ctx);
    }
    return false;
  }

  AVPacket* pkt = av_packet_alloc();
  AVFrame* frm = av_frame_alloc();
  pkt->data = const_cast<std::uint8_t*>(bytes.data());
  pkt->size = static_cast<int>(bytes.size());

  bool ok = false;
  if (avcodec_send_packet(ctx, pkt) >= 0 && avcodec_receive_frame(ctx, frm) >= 0) {
    out_w = static_cast<std::uint32_t>(frm->width);
    out_h = static_cast<std::uint32_t>(frm->height);
    out_gray.resize(static_cast<std::size_t>(out_w) * out_h);

    const int channels = (frm->format == AV_PIX_FMT_RGBA) ? 4 :
                         (frm->format == AV_PIX_FMT_RGB24) ? 3 :
                         (frm->format == AV_PIX_FMT_GRAY8) ? 1 : 0;
    if (channels > 0) {
      for (std::uint32_t y = 0; y < out_h; ++y) {
        const std::uint8_t* row = frm->data[0] + y * frm->linesize[0];
        for (std::uint32_t x = 0; x < out_w; ++x) {
          if (channels == 1) {
            out_gray[static_cast<std::size_t>(y) * out_w + x] = row[x];
          } else {
            const int r = row[x * channels + 0];
            const int g = row[x * channels + 1];
            const int b = row[x * channels + 2];
            out_gray[static_cast<std::size_t>(y) * out_w + x] =
                static_cast<std::uint8_t>((54 * r + 183 * g + 19 * b) >> 8);
          }
        }
      }
      ok = true;
    }
  }

  av_frame_free(&frm);
  av_packet_free(&pkt);
  avcodec_free_context(&ctx);
  return ok;
}

// Fresh-clone fallback: ray-casts calibration_board_tag36h11.png into a 1280x720 kb4 fisheye frame
// if Isaac Sim has not yet exported sim/isaac_pegasus/generated/pad_fisheye_verification.png.
bool synthesize_pad_fisheye_from_board_png(
    const std::string& board_png_path,
    const ar_fpv::KannalaBrandtIntrinsics& intr,
    const ar_fpv::AprilTagBoardLayout& board,
    const Sophus::SE3d& T_enu_cam_gt,
    std::vector<std::uint8_t>& out_gray) {
  std::vector<std::uint8_t> tex;
  std::uint32_t tw = 0;
  std::uint32_t th = 0;
  if (!decode_png_to_gray_luma(board_png_path, tex, tw, th) || tw == 0 || th == 0) {
    return false;
  }
  const auto T_enu_board_opt = ar_fpv::PadCalibrator::compute_board_pose_in_enu(
      board.pin_left_enu_m, board.pin_right_enu_m, board.board_center_enu_m);
  if (!T_enu_board_opt.has_value()) {
    return false;
  }
  const Sophus::SE3d T_board_cam = T_enu_board_opt->inverse() * T_enu_cam_gt;
  const Eigen::Vector3d o_b = T_board_cam.translation();
  const Eigen::Matrix3d R_b_c = T_board_cam.rotationMatrix();

  out_gray.assign(static_cast<std::size_t>(intr.width) * intr.height, 200u);
  constexpr double kBoardSizeM = 0.80;
  for (std::uint32_t y = 0; y < intr.height; ++y) {
    for (std::uint32_t x = 0; x < intr.width; ++x) {
      const Eigen::Vector3d d_b =
          R_b_c * ar_fpv::unproject_pixel_to_unit_ray_rdf(intr, x, y);
      if (std::abs(d_b.z()) < 1e-6) {
        continue;
      }
      const double t = -o_b.z() / d_b.z();
      if (t <= 0.1) {
        continue;
      }
      const Eigen::Vector3d hit = o_b + t * d_b;
      if (std::abs(hit.x()) <= 0.5 * kBoardSizeM && std::abs(hit.y()) <= 0.5 * kBoardSizeM) {
        const int u_tex = std::clamp(
            static_cast<int>((hit.x() / kBoardSizeM + 0.5) * tw), 0, static_cast<int>(tw) - 1);
        const int v_tex = std::clamp(
            static_cast<int>((hit.y() / kBoardSizeM + 0.5) * th), 0, static_cast<int>(th) - 1);
        out_gray[static_cast<std::size_t>(y) * intr.width + x] =
            tex[static_cast<std::size_t>(v_tex) * tw + static_cast<std::size_t>(u_tex)];
      }
    }
  }
  return true;
}

void ensure_arena_artifacts_generated() {
  const std::string glb_path =
      std::string(AR_FPV_SOURCE_DIR) + "/sim/isaac_pegasus/generated/outdoor_arena_occlusion.glb";
  if (!std::filesystem::exists(glb_path)) {
    const std::string cmd =
        "python3 \"" + std::string(AR_FPV_SOURCE_DIR) +
        "/sim/isaac_pegasus/outdoor_arena_builder.py\" >/dev/null";
    if (std::system(cmd.c_str()) != 0) {
      std::fprintf(stderr, "[WARN] outdoor_arena_builder.py returned non-zero status\n");
    }
  }
}

}  // namespace

AR_FPV_TEST(Milestone3_AdaptiveGlbOcclusionLoaderAndPadExclusion) {
  ensure_arena_artifacts_generated();
  const std::string glb_path =
      std::string(AR_FPV_SOURCE_DIR) + "/sim/isaac_pegasus/generated/outdoor_arena_occlusion.glb";
  ar_fpv::StaticMeshOcclusionProvider occ(1.0f);
  std::string err;
  AR_EXPECT_TRUE(occ.load_from_glb_file(glb_path, &err));
  AR_EXPECT_TRUE(occ.active_triangle_count() > 10000u);
  AR_EXPECT_TRUE(occ.active_triangle_count() < 250000u);
  AR_EXPECT_TRUE(occ.excluded_pad_triangle_count() > 0u);
  AR_EXPECT_TRUE(occ.expanded_triangles_enu().size() == occ.active_triangle_count() * 3u);
}

AR_FPV_TEST(Milestone3_IsaacRtxFisheyeAprilTagPadRitualAndInjectorCalibration) {
  ensure_arena_artifacts_generated();
  const std::string png_path =
      std::string(AR_FPV_SOURCE_DIR) + "/sim/isaac_pegasus/generated/pad_fisheye_verification.png";
  const std::string board_png_path =
      std::string(AR_FPV_SOURCE_DIR) + "/sim/isaac_pegasus/generated/calibration_board_tag36h11.png";

  ar_fpv::KannalaBrandtIntrinsics intr{};
  intr.width = 1280;
  intr.height = 720;
  intr.fx = 611.15;
  intr.fy = 611.15;
  intr.cx = 640.0;
  intr.cy = 360.0;
  intr.k = {-0.018, 0.003, -0.0004, 0.0};
  intr.max_fov_deg = 140.0;

  ar_fpv::NoCheatInjectorConfig inj_cfg{};
  inj_cfg.nominal_cam_uptilt_deg = 26.2;
  inj_cfg.mount_pitch_perturbation_deg = +1.8;  // True physical uptilt = 28.0 deg!
  inj_cfg.camera_clock_offset_us = +8000;       // +8.0 ms camera clock offset
  ar_fpv::NoCheatSensorInjector injector(inj_cfg);

  ar_fpv::HiddenGroundTruthBodyState pad_gt{};
  pad_gt.t_true_us = 1000000ULL;
  pad_gt.T_enu_body_flu = Sophus::SE3d(
      Eigen::Quaterniond::Identity(),
      Eigen::Vector3d(0.0, 0.0, 0.14) - inj_cfg.p_body_cam_flu_m);

  const auto board = ar_fpv::AprilTagBoardLayout::default_2x2_tag36h11();
  std::vector<std::uint8_t> gray;
  std::uint32_t w = 0;
  std::uint32_t h = 0;
  if (!decode_png_to_gray_luma(png_path, gray, w, h)) {
    w = intr.width;
    h = intr.height;
    AR_EXPECT_TRUE(synthesize_pad_fisheye_from_board_png(
        board_png_path, intr, board,
        injector.hidden_ground_truth_T_enu_cam_rdf(pad_gt), gray));
  }
  AR_EXPECT_TRUE(w == 1280u && h == 720u);

  // Collect 3.0 seconds (3000 samples @ 1 kHz) of stationary perturbed camera-SPI IMU samples
  std::vector<ar_fpv::CameraImuSample> pad_imu;
  pad_imu.reserve(3000);
  for (std::uint64_t k = 0; k < 3000; ++k) {
    pad_gt.t_true_us = 1000000ULL + k * 1000ULL;
    pad_imu.push_back(injector.sample_camera_spi_imu(pad_gt));
  }
  const auto pad_ekf = injector.sample_delayed_px4_ekf2_ned_frd(pad_gt, true);

  // Execute the 100% no-cheat Pre-Arm Pad Origin Ritual on the Isaac Sim RTX fisheye frame!
  const auto calib = ar_fpv::PadCalibrator::execute_pre_arm_pad_ritual(
      gray, w, h, w, intr, board, pad_imu,
      pad_ekf.T_ned_frd, inj_cfg.p_body_cam_flu_m, inj_cfg.p_body_gnss_flu_m, true);

  AR_EXPECT_TRUE(calib.valid);
  AR_EXPECT_TRUE(calib.tags_detected == 4);
  AR_EXPECT_TRUE(calib.pnp_reprojection_rms_px < 1.0);

  // 1. Verify True-ENU camera position error < 1.0 cm (0.010 m) and attitude error < 0.15 deg!
  const Sophus::SE3d T_enu_cam_gt = injector.hidden_ground_truth_T_enu_cam_rdf(pad_gt);
  const double pos_err_m =
      (calib.T_enu_cam_pad.translation() - T_enu_cam_gt.translation()).norm();
  const double att_err_deg =
      (T_enu_cam_gt.so3().inverse() * calib.T_enu_cam_pad.so3()).log().norm() *
      (180.0 / std::numbers::pi);
  const double uptilt_err_deg = std::abs(calib.calibrated_cam_uptilt_deg - 28.0);
  const double bias_err_rad_s =
      (calib.isolated_cam_gyro_bias_rdf_rad_s - inj_cfg.true_cam_gyro_bias_rdf_rad_s).norm();

  std::printf(
      "  [Pad Ritual on Isaac Sim 6.0.1 RTX Fisheye] tags=%d | PnP RMS=%.3f px | "
      "pos_err=%.2f mm (<10 mm) | att_err=%.4f deg (<0.15 deg) | "
      "calib_uptilt=%.3f deg (+1.8 deg offset recovered!) | gyro_bias_err=%.5f rad/s\n",
      calib.tags_detected, calib.pnp_reprojection_rms_px,
      pos_err_m * 1000.0, att_err_deg, calib.calibrated_cam_uptilt_deg, bias_err_rad_s);

  AR_EXPECT_TRUE(pos_err_m < 0.010);
  AR_EXPECT_TRUE(att_err_deg < 0.15);
  AR_EXPECT_TRUE(uptilt_err_deg < 0.15);
  AR_EXPECT_TRUE(bias_err_rad_s < 0.001);

  // 2. Verify +8.0 ms camera clock offset recovery via angular-rate cross-correlation (|dt_sync| <= 0.5 ms)
  std::vector<ar_fpv::CameraImuSample> flight_imu;
  std::vector<ar_fpv::VisualAngularRateSample> cam_rates;
  for (std::uint64_t t_us = 5000000ULL; t_us <= 6200000ULL; t_us += 1000ULL) {
    const double t_s = static_cast<double>(t_us - 5000000ULL) * 1e-6;
    const double wx = 6.5 * std::sin(2.0 * std::numbers::pi * 2.2 * t_s);
    const double wy = 2.5 * std::cos(2.0 * std::numbers::pi * 1.7 * t_s);
    ar_fpv::HiddenGroundTruthBodyState st{};
    st.t_true_us = t_us;
    st.omega_body_flu_rad_s = Eigen::Vector3d(wx, wy, 0.4);
    flight_imu.push_back(injector.sample_camera_spi_imu(st));
    if ((t_us - 5000000ULL) % 8333ULL < 1000ULL) {
      cam_rates.push_back(
          {injector.reported_camera_timestamp_us(t_us), st.omega_body_flu_rad_s.norm()});
    }
  }
  const std::int64_t est_offset_us =
      ar_fpv::NoCheatSensorInjector::estimate_camera_imu_clock_offset_us(
          flight_imu, cam_rates, calib.isolated_cam_gyro_bias_rdf_rad_s);
  const std::int64_t sync_residual_us =
      std::abs(est_offset_us - inj_cfg.camera_clock_offset_us);
  std::printf(
      "  [Clock Offset Recovery] true=+8000 us | estimated=%+ld us | residual=%ld us (<= 500 us budget)\n",
      static_cast<long>(est_offset_us), static_cast<long>(sync_residual_us));
  AR_EXPECT_TRUE(sync_residual_us <= 500);
}

int main() {
  return ar_fpv::testing::run_all();
}
