#include "minimal_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <numbers>
#include <string>
#include <vector>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
}

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include "ar_compositor_engine.hpp"
#include "ar_fpv/coordinate_frames.hpp"
#include "ar_fpv/frame_pose_header.hpp"
#include "ar_fpv/pose_provider.hpp"
#include "kannala_brandt.hpp"
#include "no_cheat_sensor_injector.hpp"
#include "pad_calibrator.hpp"
#include "perf_analyzer.hpp"
#include "policy_beta_coaster.hpp"
#include "pose_ring_buffer.hpp"
#include "sei_codec.hpp"
#include "static_mesh_occlusion_provider.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace {

struct AuditRng {
  std::uint64_t s = 0x20261225FACEULL;
  explicit AuditRng(std::uint64_t seed) : s(seed ? seed : 1ULL) {}
  double u01() noexcept {
    s += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = s;
    z = (z ^ (z >> 30u)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27u)) * 0x94D049BB133111EBULL;
    z ^= (z >> 31u);
    return (static_cast<double>(z >> 11u) + 0.5) * (1.0 / 9007199254740992.0);
  }
  double normal(double sigma) noexcept {
    const double a = std::max(1e-12, u01());
    const double b = u01();
    return sigma * std::sqrt(-2.0 * std::log(a)) * std::cos(2.0 * std::numbers::pi * b);
  }
  Eigen::Vector3d normal3(double sigma) noexcept {
    return {normal(sigma), normal(sigma), normal(sigma)};
  }
};

Sophus::SE3d build_T_flu_rdf_full(
    const Eigen::Vector3d& p_flu,
    double uptilt_deg,
    double mount_roll_deg = 0.0,
    double mount_yaw_deg = 0.0) {
  Eigen::Matrix3d R0 = Eigen::Matrix3d::Zero();
  R0(1, 0) = -1.0;
  R0(2, 1) = -1.0;
  R0(0, 2) = +1.0;
  const double d2r = std::numbers::pi / 180.0;
  const Eigen::Matrix3d Ryaw =
      Eigen::AngleAxisd(mount_yaw_deg * d2r, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d Rup =
      Eigen::AngleAxisd(uptilt_deg * d2r, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Matrix3d Rroll =
      Eigen::AngleAxisd(mount_roll_deg * d2r, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return Sophus::SE3d(Eigen::Quaterniond(Ryaw * R0 * Rup * Rroll).normalized(), p_flu);
}

struct BodyKin {
  Sophus::SE3d T_enu_flu{};
  Eigen::Vector3d v_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d a_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d omega_flu = Eigen::Vector3d::Zero();
  Eigen::Vector3d alpha_flu = Eigen::Vector3d::Zero();
};

template <typename Fn>
BodyKin eval_kin(Fn&& fn, double t_s) {
  constexpr double h = 1e-4;
  const Sophus::SE3d Tm = fn(t_s - h);
  const Sophus::SE3d T0 = fn(t_s);
  const Sophus::SE3d Tp = fn(t_s + h);
  const Sophus::SE3d Tmm = fn(t_s - 2.0 * h);
  const Sophus::SE3d Tpp = fn(t_s + 2.0 * h);

  BodyKin k{};
  k.T_enu_flu = T0;
  k.v_enu = (Tp.translation() - Tm.translation()) / (2.0 * h);
  k.a_enu = (Tp.translation() - 2.0 * T0.translation() + Tm.translation()) / (h * h);
  const Eigen::Vector3d wm = (Tmm.so3().inverse() * T0.so3()).log() / (2.0 * h);
  const Eigen::Vector3d wp = (T0.so3().inverse() * Tpp.so3()).log() / (2.0 * h);
  k.omega_flu = (Tm.so3().inverse() * Tp.so3()).log() / (2.0 * h);
  k.alpha_flu = (wp - wm) / (2.0 * h);
  return k;
}

ar_fpv::CameraImuSample synth_imu(
    std::uint64_t t_us,
    const BodyKin& bk,
    const Sophus::SE3d& T_flu_rdf,
    const Eigen::Vector3d& b_g_rdf,
    const Eigen::Vector3d& b_a_rdf,
    AuditRng& rng,
    double gyro_sigma = 0.0028,
    double accel_sigma = 0.0080) {
  const Eigen::Matrix3d R_wb = bk.T_enu_flu.rotationMatrix();
  const Eigen::Matrix3d R_bc = T_flu_rdf.rotationMatrix();
  const Eigen::Matrix3d R_wc = R_wb * R_bc;
  const Eigen::Vector3d r_flu = T_flu_rdf.translation();
  const Eigen::Vector3d a_cent = bk.omega_flu.cross(bk.omega_flu.cross(r_flu));
  const Eigen::Vector3d a_eul = bk.alpha_flu.cross(r_flu);
  const Eigen::Vector3d a_cam_enu = bk.a_enu + R_wb * (a_cent + a_eul);
  const Eigen::Vector3d f_rdf =
      R_wc.transpose() * (a_cam_enu + Eigen::Vector3d(0.0, 0.0, 9.80665));
  const Eigen::Vector3d w_rdf = R_bc.transpose() * bk.omega_flu;

  ar_fpv::CameraImuSample s{};
  s.t_us = t_us;
  s.gyro_rad_s = w_rdf + b_g_rdf + rng.normal3(gyro_sigma);
  s.accel_mps2 = f_rdf + b_a_rdf + rng.normal3(accel_sigma);
  return s;
}

ar_fpv::KannalaBrandtIntrinsics make_intr_720p() {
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

ar_fpv::KannalaBrandtIntrinsics make_intr_1080p() {
  ar_fpv::KannalaBrandtIntrinsics intr{};
  intr.width = 1920;
  intr.height = 1080;
  intr.fx = 916.725;
  intr.fy = 916.725;
  intr.cx = 960.0;
  intr.cy = 540.0;
  intr.k = {-0.018, 0.003, -0.0004, 0.0};
  intr.max_fov_deg = 140.0;
  return intr;
}

void write_gate_manifest(
    const std::filesystem::path& path,
    const ar_fpv::KannalaBrandtIntrinsics& intr,
    const std::vector<Eigen::Vector3d>& gate_centers) {
  nlohmann::json m;
  m["intrinsics"] = {
      {"width", intr.width},
      {"height", intr.height},
      {"fx", intr.fx},
      {"fy", intr.fy},
      {"cx", intr.cx},
      {"cy", intr.cy},
      {"k", {intr.k[0], intr.k[1], intr.k[2], intr.k[3]}},
      {"max_fov_deg", intr.max_fov_deg},
  };
  m["virtual_race_gates"] = nlohmann::json::array();
  for (const auto& gc : gate_centers) {
    m["virtual_race_gates"].push_back({
        {"x_enu_m", gc.x()},
        {"y_enu_m", gc.y()},
        {"z_enu_m", gc.z()},
        {"half_width_m", 1.35},
        {"half_height_m", 1.35},
        {"bar_thickness_m", 0.18},
        {"rgba", {0.10, 0.95, 0.85, 1.0}},
    });
  }
  std::ofstream(path) << m.dump(2);
}

ar_fpv::FlightPerfReport eval_blackbox(
    const std::filesystem::path& dir,
    const std::filesystem::path& manifest_path,
    const nlohmann::json& gt_frames,
    const nlohmann::json& ar_frames) {
  const auto gt_dir = dir / "gt";
  const auto ar_dir = dir / "ar";
  std::filesystem::create_directories(gt_dir);
  std::filesystem::create_directories(ar_dir);
  nlohmann::json gt_j, ar_j;
  gt_j["arena_manifest"] = manifest_path.string();
  gt_j["frames"] = gt_frames;
  ar_j["frames"] = ar_frames;
  std::ofstream(gt_dir / "hidden_gt_log.json") << gt_j.dump();
  std::ofstream(ar_dir / "ar_output_log.json") << ar_j.dump();
  return ar_fpv::FlightPerfAnalyzer::analyze_blackbox_dirs(gt_dir.string(), ar_dir.string());
}

bool decode_png_gray(
    const std::string& png_path,
    std::vector<std::uint8_t>& out_gray,
    std::uint32_t& out_w,
    std::uint32_t& out_h) {
  std::ifstream ifs(png_path, std::ios::binary);
  if (!ifs.is_open()) return false;
  const std::vector<std::uint8_t> bytes(
      (std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
  if (bytes.empty()) return false;
  const AVCodec* codec = avcodec_find_decoder(AV_CODEC_ID_PNG);
  if (!codec) return false;
  AVCodecContext* ctx = avcodec_alloc_context3(codec);
  if (!ctx || avcodec_open2(ctx, codec, nullptr) < 0) {
    if (ctx) avcodec_free_context(&ctx);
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
    const int ch = (frm->format == AV_PIX_FMT_RGBA) ? 4 :
                   (frm->format == AV_PIX_FMT_RGB24) ? 3 :
                   (frm->format == AV_PIX_FMT_GRAY8) ? 1 : 0;
    if (ch > 0) {
      for (std::uint32_t y = 0; y < out_h; ++y) {
        const std::uint8_t* row = frm->data[0] + y * frm->linesize[0];
        for (std::uint32_t x = 0; x < out_w; ++x) {
          out_gray[static_cast<std::size_t>(y) * out_w + x] =
              (ch == 1)
                  ? row[x]
                  : static_cast<std::uint8_t>(
                        (54 * row[x * ch] + 183 * row[x * ch + 1] + 19 * row[x * ch + 2]) >> 8);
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

bool render_board_fisheye_luma(
    const std::string& board_png_path,
    const ar_fpv::KannalaBrandtIntrinsics& intr,
    const ar_fpv::AprilTagBoardLayout& board,
    const Sophus::SE3d& T_enu_cam_gt,
    std::vector<std::uint8_t>& out_gray,
    bool occlude_three_tags_glare = false) {
  std::vector<std::uint8_t> tex;
  std::uint32_t tw = 0, th = 0;
  if (!decode_png_gray(board_png_path, tex, tw, th) || tw == 0 || th == 0) {
    return false;
  }
  const auto T_enu_board_opt = ar_fpv::PadCalibrator::compute_board_pose_in_enu(
      board.pin_left_enu_m, board.pin_right_enu_m, board.board_center_enu_m);
  if (!T_enu_board_opt.has_value()) return false;

  const Sophus::SE3d T_board_cam = T_enu_board_opt->inverse() * T_enu_cam_gt;
  const Eigen::Vector3d o_b = T_board_cam.translation();
  const Eigen::Matrix3d R_b_c = T_board_cam.rotationMatrix();

  out_gray.assign(static_cast<std::size_t>(intr.width) * intr.height, 195u);
  constexpr double kBoardSizeM = 0.80;
  for (std::uint32_t y = 0; y < intr.height; ++y) {
    for (std::uint32_t x = 0; x < intr.width; ++x) {
      // 2x2 sub-pixel optical pixel-aperture integration across [x, x+1] x [y, y+1] (center x+0.5, y+0.5)
      double acc_luma = 0.0;
      for (int sy = 0; sy < 2; ++sy) {
        for (int sx = 0; sx < 2; ++sx) {
          const Eigen::Vector3d d_c =
              ar_fpv::unproject_pixel_to_unit_ray_rdf(intr, x + 0.25 + 0.5 * sx, y + 0.25 + 0.5 * sy);
          double sample_v = 195.0;
          if (d_c.z() > 0.05) {
            const Eigen::Vector3d d_b = R_b_c * d_c;
            if (std::abs(d_b.z()) >= 1e-6) {
              const double t = -o_b.z() / d_b.z();
              if (t > 0.05) {
                const Eigen::Vector3d hit = o_b + t * d_b;
                if (std::abs(hit.x()) <= 0.5 * kBoardSizeM && std::abs(hit.y()) <= 0.5 * kBoardSizeM) {
                  if (occlude_three_tags_glare && (hit.x() > 0.0 || hit.y() > 0.0)) {
                    sample_v = 252.0;
                  } else {
                    const double fx_t = std::clamp(
                        ((hit.x() + 0.5 * kBoardSizeM) / kBoardSizeM) * tw - 0.5,
                        0.0, static_cast<double>(tw - 1));
                    const double fy_t = std::clamp(
                        ((hit.y() + 0.5 * kBoardSizeM) / kBoardSizeM) * th - 0.5,
                        0.0, static_cast<double>(th - 1));
                    const int x0 = static_cast<int>(std::floor(fx_t));
                    const int y0 = static_cast<int>(std::floor(fy_t));
                    const int x1 = std::min(x0 + 1, static_cast<int>(tw) - 1);
                    const int y1 = std::min(y0 + 1, static_cast<int>(th) - 1);
                    const double wx = fx_t - x0;
                    const double wy = fy_t - y0;
                    sample_v =
                        (1.0 - wy) * ((1.0 - wx) * tex[static_cast<std::size_t>(y0) * tw + x0] +
                                      wx * tex[static_cast<std::size_t>(y0) * tw + x1]) +
                        wy * ((1.0 - wx) * tex[static_cast<std::size_t>(y1) * tw + x0] +
                              wx * tex[static_cast<std::size_t>(y1) * tw + x1]);
                  }
                }
              }
            }
          }
          acc_luma += sample_v;
        }
      }
      out_gray[static_cast<std::size_t>(y) * intr.width + x] =
          static_cast<std::uint8_t>(std::lround(std::clamp(0.25 * acc_luma, 0.0, 255.0)));
    }
  }
  return true;
}

}  // namespace

// ============================================================================
// G1: PolicyBetaCoaster Post-Pullout (>3.87G) Velocity-Collapse Regression
// ============================================================================
AR_FPV_TEST(G1_PolicyBetaPostPullout55gVelocityCollapseAndCoastSnap) {
  const auto tmp = std::filesystem::temp_directory_path() / "ar_fpv_gap_g1";
  std::filesystem::remove_all(tmp);
  std::filesystem::create_directories(tmp);

  const auto intr = make_intr_720p();
  const auto manifest = tmp / "manifest.json";
  write_gate_manifest(manifest, intr, {Eigen::Vector3d(18.5, 0.0, 2.5)});
  const Sophus::SE3d T_flu_rdf = build_T_flu_rdf_full(Eigen::Vector3d(0.11, 0.0, 0.035), 28.0);

  // High-speed 18.5 m/s banked aerobatic turn pulling 5.4 G (53 m/s^2 centripetal acceleration,
  // zero collision!) slicing through d in [1.9, 4.5] m of Gate 0, with a 2-frame SEI burst drop
  // 3 frames after the >5G turn segment tapers below 3.8G!
  auto pose_fn = [](double t_s) {
    // Circular banked pullout: R = 6.4 m at v = 18.5 m/s => v^2/R = 53.5 m/s^2 (~5.45 G) for t <= 0.50 s,
    // smoothly flattening out to straight 18.5 m/s tangent flight for t > 0.50 s toward Gate 0 (18.5, 0, 2.5)!
    const double t_turn_end = 0.50;
    const double v = 18.5;
    const double R = 6.4;
    const double w = v / R;
    Eigen::Vector3d pos;
    double yaw = 0.0;
    double roll = 0.0;
    if (t_s <= t_turn_end) {
      const double th = -w * (t_turn_end - t_s);
      pos = Eigen::Vector3d(9.25 + R * std::sin(th), R * (1.0 - std::cos(th)), 2.5);
      yaw = -th;
      roll = -1.12;
    } else {
      const double dt = t_s - t_turn_end;
      const double u = std::clamp(dt / 0.12, 0.0, 1.0);
      const double s = u * u * (3.0 - 2.0 * u);
      pos = Eigen::Vector3d(9.25 + v * dt, 0.0, 2.5);
      yaw = 0.0;
      roll = -1.12 * (1.0 - s);
    }
    const Sophus::SO3d R_wb =
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, yaw)) *
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, -0.35, 0.0)) *
        Sophus::SO3d::exp(Eigen::Vector3d(roll, 0.0, 0.0));
    return Sophus::SE3d(R_wb.unit_quaternion(), pos);
  };

  ar_fpv::PolicyBetaCoaster coaster;
  nlohmann::json gt_f = nlohmann::json::array();
  nlohmann::json ar_f = nlohmann::json::array();

  for (int f = 0; f < 105; ++f) {
    const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
    const double t_s = static_cast<double>(t_us - 1000000ULL) * 1e-6;
    const auto bk = eval_kin(pose_fn, t_s);
    const Sophus::SE3d T_cam = bk.T_enu_flu * T_flu_rdf;
    const Eigen::Vector3d w_rdf = T_flu_rdf.rotationMatrix().transpose() * bk.omega_flu;

    ar_fpv::FramePoseHeader sei{};
    sei.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    sei.frame_id = static_cast<std::uint64_t>(f);
    sei.t_exp_mid_us = t_us;
    sei.T_world_cam = ar_fpv::FramePoseHeader::to_wire_pose(T_cam);
    sei.T_world_body = ar_fpv::FramePoseHeader::to_wire_pose(bk.T_enu_flu);
    sei.omega_cam_rdf = {
        static_cast<float>(w_rdf.x()), static_cast<float>(w_rdf.y()), static_cast<float>(w_rdf.z())};
    sei.pos_std_m = 0.012f;
    sei.att_std_rad = 0.002f;

    // Frame 60 is t=0.50s (turn exit); frames 64 & 65 (t=0.533..0.542s, d ~ 3.2 m from Gate 0!) drop SEI!
    const bool drop_sei = (f == 64 || f == 65);
    const auto res = coaster.update(!drop_sei, sei, 1.0 / 120.0);

    const Eigen::Vector3d pg = T_cam.translation();
    const Eigen::Quaterniond qg = T_cam.unit_quaternion();
    const Eigen::Vector3d pe = res.T_world_cam.translation();
    const Eigen::Quaterniond qe = res.T_world_cam.unit_quaternion();
    const double g_norm = (bk.a_enu + Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665;

    gt_f.push_back({
        {"frame_idx", f},
        {"true_render_t_us", t_us},
        {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
        {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
        {"omega_body_flu_norm_deg_s", bk.omega_flu.norm() * (180.0 / std::numbers::pi)},
        {"accel_body_norm_g", g_norm},
    });
    ar_f.push_back({
        {"frame_idx", f},
        {"sei_t_exp_mid_us", t_us},
        {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
        {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
        {"pose_lookup_mode", 1},
        {"coasted_sei", res.coasted_frames > 0},
    });
  }

  const auto rep = eval_blackbox(tmp, manifest, gt_f, ar_f);
  std::printf(
      "  [G1 Metric] coast_snap=%.3f px (<2.50) | near_field=%.3f px (<2.50) | max_3d=%.2f cm | gates=%d\n",
      rep.coast_to_recovery_peak_snap_px, rep.near_field_slip_rms_px, rep.pos_3d_max_cm,
      rep.passes_phase2_stability_gates ? 1 : 0);
  std::filesystem::remove_all(tmp);

  AR_EXPECT_TRUE(rep.coast_recovery_events >= 1u);
  AR_EXPECT_TRUE(rep.coast_to_recovery_peak_snap_px < 2.50);
  AR_EXPECT_TRUE(rep.near_field_slip_rms_px < 2.50);
  AR_EXPECT_TRUE(rep.passes_phase2_stability_gates);
}

// ============================================================================
// G2: Mid-Air Low-Speed (1.85 m/s) Obstacle-Tap False Ground-ZUPT Latch
// ============================================================================
AR_FPV_TEST(G2_MidAirLowSpeedObstacleTapFalseGroundZuptLatch) {
  const auto tmp = std::filesystem::temp_directory_path() / "ar_fpv_gap_g2";
  std::filesystem::remove_all(tmp);
  std::filesystem::create_directories(tmp);

  const auto intr = make_intr_720p();
  const auto manifest = tmp / "manifest.json";
  write_gate_manifest(manifest, intr, {Eigen::Vector3d(16.0, 0.0, 2.35)});
  const Sophus::SE3d T_flu_rdf = build_T_flu_rdf_full(Eigen::Vector3d(0.11, 0.0, 0.035), 28.0);
  const Eigen::Vector3d b_g(+0.012, -0.009, +0.007);

  // Quad flies at 1.95 m/s in mid-air (z = 2.35 m), rubs a plastic gate pole at t = 0.500..0.506 s
  // (~24 G contact pulse -> sheds 0.25 m/s to 1.70 m/s, clipping FC +/-16G accel for 110 ms),
  // then continues steady 1.70 m/s level mid-air cruise toward Gate 0 for 1.8 seconds!
  auto pose_fn = [](double t_s) {
    const double t_tap = 0.500;
    constexpr double kDur = 0.006;
    const Eigen::Vector3d p0(10.0, 0.0, 2.35);
    const Eigen::Vector3d v0(1.95, 0.0, 0.0);
    const Eigen::Vector3d dv(-0.25, +0.12, 0.0);
    //Wait: peak bell accel = 1.5 * |dv| / 0.006 -> for 24G (~235 m/s^2) with low net dv, add elastic rebound!
    // Elastic 6 ms pole slap: sin(2*pi*u) bounce + net dv gives 24G peak contact shock while keeping speed 1.70 m/s!
    Eigen::Vector3d pos = p0 + v0 * t_s;
    if (t_s > t_tap && t_s <= t_tap + kDur) {
      const double u = (t_s - t_tap) / kDur;
      pos += dv * (kDur * (u * u * u - 0.5 * u * u * u * u));
      pos.y() += 0.00022 * (1.0 - std::cos(2.0 * std::numbers::pi * u));  // ~24G elastic lateral slap
    } else if (t_s > t_tap + kDur) {
      pos += dv * (0.5 * kDur + (t_s - (t_tap + kDur)));
    }
    return Sophus::SE3d(
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, -0.08, 0.0)).unit_quaternion(), pos);
  };

  AuditRng rng(2026122502ULL);
  ar_fpv::ImuPropagatedPoseProvider provider(T_flu_rdf);
  provider.set_isolated_camera_gyro_bias_rdf(b_g);

  {
    const auto bk0 = eval_kin(pose_fn, 0.0);
    ar_fpv::StampedPoseState s0{};
    s0.t_us = 1000000ULL;
    s0.T_world_body = bk0.T_enu_flu;
    s0.T_world_cam = bk0.T_enu_flu * T_flu_rdf;
    s0.v_world_enu = bk0.v_enu;
    s0.omega_cam_rdf = Eigen::Vector3d::Zero();
    s0.pos_std_m = 0.012f;
    s0.att_std_rad = 0.0025f;
    s0.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    provider.push_delayed_fused_state(s0);
  }

  std::uint64_t last_imu_us = 1000000ULL;
  nlohmann::json gt_f = nlohmann::json::array();
  nlohmann::json ar_f = nlohmann::json::array();

  for (int f = 0; f < 264; ++f) {  // 2.2 s @ 120 Hz
    const std::uint64_t t_exp_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
    const std::uint64_t t_readout_us = t_exp_us + 6000ULL;
    double max_interval_g = 1.0;

    while (last_imu_us + 1000ULL <= t_readout_us) {
      last_imu_us += 1000ULL;
      const double ts = static_cast<double>(last_imu_us - 1000000ULL) * 1e-6;
      const auto bk = eval_kin(pose_fn, ts);
      if (last_imu_us <= t_exp_us && last_imu_us + 8333ULL >= t_exp_us) {
        const double inst_g = (bk.a_enu + Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665;
        max_interval_g = std::max(max_interval_g, inst_g);
      }
      provider.push_camera_imu_sample(
          synth_imu(last_imu_us, bk, T_flu_rdf, b_g, Eigen::Vector3d::Zero(), rng));

      if (((last_imu_us - 1000000ULL) % 5000ULL) == 0ULL) {
        ar_fpv::StampedPoseState es{};
        es.t_us = last_imu_us;
        Eigen::Vector3d fc_v_err = Eigen::Vector3d::Zero();
        if (ts >= 0.500 && ts < 0.620) {
          const double decay = std::exp(-(ts - 0.500) / 0.045);
          fc_v_err = Eigen::Vector3d(+0.55 * decay, -0.35 * decay, 0.0);
        }
        es.T_world_body = Sophus::SE3d(
            (bk.T_enu_flu.so3() * Sophus::SO3d::exp(rng.normal3(0.0018))).unit_quaternion(),
            bk.T_enu_flu.translation() + rng.normal3(0.008));
        es.T_world_cam = es.T_world_body * T_flu_rdf;
        es.v_world_enu = bk.v_enu + fc_v_err + rng.normal3(0.020);
        es.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk.omega_flu;
        es.pos_std_m = 0.012f;
        es.att_std_rad = 0.0025f;
        es.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
        provider.push_delayed_fused_state(es);
      }
    }

    const double ts_f = static_cast<double>(t_exp_us - 1000000ULL) * 1e-6;
    const auto bk_gt = eval_kin(pose_fn, ts_f);
    const Sophus::SE3d T_gt = bk_gt.T_enu_flu * T_flu_rdf;
    const auto qres = provider.query_pose_at(t_exp_us);
    const Sophus::SE3d T_est = qres.state.T_world_cam;

    const Eigen::Vector3d pg = T_gt.translation();
    const Eigen::Quaterniond qg = T_gt.unit_quaternion();
    const Eigen::Vector3d pe = T_est.translation();
    const Eigen::Quaterniond qe = T_est.unit_quaternion();
    const double g_norm =
        std::max(max_interval_g, (bk_gt.a_enu + Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665);

    gt_f.push_back({
        {"frame_idx", f},
        {"true_render_t_us", t_exp_us},
        {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
        {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
        {"omega_body_flu_norm_deg_s", bk_gt.omega_flu.norm() * (180.0 / std::numbers::pi)},
        {"accel_body_norm_g", g_norm},
    });
    ar_f.push_back({
        {"frame_idx", f},
        {"sei_t_exp_mid_us", t_exp_us},
        {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
        {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
        {"pose_lookup_mode", static_cast<int>(qres.mode)},
        {"coasted_sei", false},
    });
  }

  const auto rep = eval_blackbox(tmp, manifest, gt_f, ar_f);
  std::printf(
      "  [G2 Metric] pos_3d_rmse=%.2f cm (<=2.50) | max_3d=%.2f cm | near_field=%.3f px (<2.50) | rec=%.1f ms | gates=%d\n",
      rep.pos_3d_rmse_cm, rep.pos_3d_max_cm, rep.near_field_slip_rms_px,
      rep.post_crash_recovery_ms, rep.passes_phase2_stability_gates ? 1 : 0);
  std::filesystem::remove_all(tmp);

  AR_EXPECT_TRUE(rep.pos_3d_rmse_cm <= 2.50);
  AR_EXPECT_TRUE(rep.pos_3d_max_cm <= 5.00);
  AR_EXPECT_TRUE(rep.near_field_slip_rms_px < 2.50);
  AR_EXPECT_TRUE(rep.post_crash_recovery_ms <= 25.0);
  AR_EXPECT_TRUE(rep.passes_phase2_stability_gates);
}

// ============================================================================
// G3: Prolonged GNSS+VIO Blackout Safety Cutoff & Non-Latching Float Recovery
// ============================================================================
AR_FPV_TEST(G3_ProlongedGnssVioBlackoutUncertaintySafetyCutoffAndFloatRecovery) {
  const Sophus::SE3d T_flu_rdf = build_T_flu_rdf_full(Eigen::Vector3d(0.11, 0.0, 0.035), 28.0);
  const Eigen::Vector3d b_g(+0.010, -0.008, +0.005);
  const Eigen::Vector3d uncomp_b_a(+0.035, -0.025, +0.015);  // ~4.5 mg realistic thermal accel bias

  auto cruise_fn = [](double t_s) {
    return Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(2.0 + 6.0 * t_s, 0.0, 2.3));
  };

  // Part A: 7.5 s complete GNSS+VIO blackout (zero fused states after t=0)
  double pos_std_at_7s = 0.0;
  double true_err_at_cutoff_m = 1e9;
  bool safety_warning_triggered = false;
  {
    AuditRng rng(2026122503ULL);
    ar_fpv::ImuPropagatedPoseProvider provider(T_flu_rdf);
    provider.set_isolated_camera_gyro_bias_rdf(b_g);
    ar_fpv::PolicyBetaCoaster coaster;

    const auto bk0 = eval_kin(cruise_fn, 0.0);
    ar_fpv::StampedPoseState s0{};
    s0.t_us = 1000000ULL;
    s0.T_world_body = bk0.T_enu_flu;
    s0.T_world_cam = bk0.T_enu_flu * T_flu_rdf;
    s0.v_world_enu = bk0.v_enu;
    s0.pos_std_m = 0.012f;
    s0.att_std_rad = 0.002f;
    s0.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    provider.push_delayed_fused_state(s0);

    std::uint64_t last_imu_us = 1000000ULL;
    for (int f = 1; f <= 900; ++f) {  // 7.5 s @ 120 Hz
      const std::uint64_t t_exp_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
      while (last_imu_us + 1000ULL <= t_exp_us + 2000ULL) {
        last_imu_us += 1000ULL;
        const double ts = static_cast<double>(last_imu_us - 1000000ULL) * 1e-6;
        provider.push_camera_imu_sample(
            synth_imu(last_imu_us, eval_kin(cruise_fn, ts), T_flu_rdf, b_g, uncomp_b_a, rng));
      }
      const auto q = provider.query_pose_at(t_exp_us);
      const double ts_f = static_cast<double>(t_exp_us - 1000000ULL) * 1e-6;
      const Sophus::SE3d T_gt = eval_kin(cruise_fn, ts_f).T_enu_flu * T_flu_rdf;
      const double err_m = (q.state.T_world_cam.translation() - T_gt.translation()).norm();
      if (f == 840) {  // t = 7.0 s
        pos_std_at_7s = q.state.pos_std_m;
      }

      ar_fpv::FramePoseHeader sei{};
      sei.flags = q.state.flags | ar_fpv::PoseHeaderFlags::kPoseValid;
      sei.t_exp_mid_us = t_exp_us;
      sei.T_world_cam = ar_fpv::FramePoseHeader::to_wire_pose(q.state.T_world_cam);
      sei.T_world_body = ar_fpv::FramePoseHeader::to_wire_pose(q.state.T_world_body);
      sei.pos_std_m = q.state.pos_std_m;
      sei.att_std_rad = q.state.att_std_rad;
      const auto dec = coaster.update(true, sei, 1.0 / 120.0);
      if (!safety_warning_triggered && dec.hud_tracking_warning && !dec.render_world_ar) {
        safety_warning_triggered = true;
        true_err_at_cutoff_m = err_m;
      }
    }
  }

  // Part B: 4.5 s total blackout (drifting ~45 cm) followed by 2.0 s consistent DGPS/float GNSS
  // recovery (pos_std = 0.055 m, kRtkFixed = 0, clean Doppler velocity)
  double err_after_float_recovery_cm = 1e9;
  {
    AuditRng rng(2026122533ULL);
    ar_fpv::ImuPropagatedPoseProvider provider(T_flu_rdf);
    provider.set_isolated_camera_gyro_bias_rdf(b_g);
    const auto bk0 = eval_kin(cruise_fn, 0.0);
    ar_fpv::StampedPoseState s0{};
    s0.t_us = 1000000ULL;
    s0.T_world_body = bk0.T_enu_flu;
    s0.T_world_cam = bk0.T_enu_flu * T_flu_rdf;
    s0.v_world_enu = bk0.v_enu;
    s0.pos_std_m = 0.012f;
    s0.att_std_rad = 0.002f;
    s0.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    provider.push_delayed_fused_state(s0);

    for (std::uint64_t t_us = 1001000ULL; t_us <= 7500000ULL; t_us += 1000ULL) {
      const double ts = static_cast<double>(t_us - 1000000ULL) * 1e-6;
      const auto bk = eval_kin(cruise_fn, ts);
      provider.push_camera_imu_sample(
          synth_imu(t_us, bk, T_flu_rdf, b_g, uncomp_b_a, rng));
      // After 4.5 s blackout, 20 Hz clean DGPS/float returns (pos_std = 0.055 m, NOT RTK Fixed!)
      if (ts >= 4.5 && ((t_us - 1000000ULL) % 50000ULL) == 0ULL) {
        ar_fpv::StampedPoseState es{};
        es.t_us = t_us;
        es.T_world_body = Sophus::SE3d(
            bk.T_enu_flu.unit_quaternion(), bk.T_enu_flu.translation() + rng.normal3(0.025));
        es.T_world_cam = es.T_world_body * T_flu_rdf;
        es.v_world_enu = bk.v_enu + rng.normal3(0.030);
        es.pos_std_m = 0.055f;
        es.att_std_rad = 0.0025f;
        es.flags = ar_fpv::PoseHeaderFlags::kPoseValid;  // Float/DGPS, kRtkFixed == 0
        provider.push_delayed_fused_state(es);
      }
    }
    const auto q_end = provider.query_pose_at(7495000ULL);
    const Sophus::SE3d T_gt_end = eval_kin(cruise_fn, 6.495).T_enu_flu * T_flu_rdf;
    err_after_float_recovery_cm =
        (q_end.state.T_world_cam.translation() - T_gt_end.translation()).norm() * 100.0;
  }

  // Part C: 0.65 s sub-canopy GNSS dropout (dt_s = 0.65 s >= 0.50 s!) followed by a corrupt +1.25 m
  // NLOS multipath bounce (pos_std = 0.30 m, kRtkFixed = 0): must NOT bypass gating and teleport!
  double err_after_650ms_dropout_nlos_spike_cm = 1e9;
  {
    AuditRng rng(2026122544ULL);
    ar_fpv::ImuPropagatedPoseProvider provider(T_flu_rdf);
    provider.set_isolated_camera_gyro_bias_rdf(b_g);
    const auto bk0 = eval_kin(cruise_fn, 0.0);
    ar_fpv::StampedPoseState s0{};
    s0.t_us = 1000000ULL;
    s0.T_world_body = bk0.T_enu_flu;
    s0.T_world_cam = bk0.T_enu_flu * T_flu_rdf;
    s0.v_world_enu = bk0.v_enu;
    s0.pos_std_m = 0.012f;
    s0.att_std_rad = 0.002f;
    s0.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    provider.push_delayed_fused_state(s0);

    for (std::uint64_t t_us = 1001000ULL; t_us <= 1660000ULL; t_us += 1000ULL) {
      const double ts = static_cast<double>(t_us - 1000000ULL) * 1e-6;
      provider.push_camera_imu_sample(
          synth_imu(t_us, eval_kin(cruise_fn, ts), T_flu_rdf, b_g, Eigen::Vector3d::Zero(), rng));
    }
    // Inject corrupt +1.25 m NLOS float spike after 650 ms gap (dt_s = 0.65 s >= 0.50 s!)
    const auto bk_sp = eval_kin(cruise_fn, 0.650);
    ar_fpv::StampedPoseState nlos{};
    nlos.t_us = 1650000ULL;
    nlos.T_world_body = Sophus::SE3d(
        bk_sp.T_enu_flu.unit_quaternion(),
        bk_sp.T_enu_flu.translation() + Eigen::Vector3d(0.85, -0.92, 0.0));
    nlos.T_world_cam = nlos.T_world_body * T_flu_rdf;
    nlos.v_world_enu = bk_sp.v_enu + Eigen::Vector3d(1.1, -0.8, 0.0);
    nlos.pos_std_m = 0.30f;
    nlos.att_std_rad = 0.003f;
    nlos.flags = ar_fpv::PoseHeaderFlags::kPoseValid;  // Degraded float NLOS
    provider.push_delayed_fused_state(nlos);

    const auto q_sp = provider.query_pose_at(1655000ULL);
    const Sophus::SE3d T_gt_sp = eval_kin(cruise_fn, 0.655).T_enu_flu * T_flu_rdf;
    err_after_650ms_dropout_nlos_spike_cm =
        (q_sp.state.T_world_cam.translation() - T_gt_sp.translation()).norm() * 100.0;
  }

  std::printf(
      "  [G3 Metric] pos_std@7s=%.4f m (>0.15) | warning=%d (err@cutoff=%.2f m) | float_rec=%.2f cm (<7.0) | 650ms_nlos_rej=%.2f cm (<3.0)\n",
      pos_std_at_7s, safety_warning_triggered ? 1 : 0, true_err_at_cutoff_m,
      err_after_float_recovery_cm, err_after_650ms_dropout_nlos_spike_cm);

  AR_EXPECT_TRUE(pos_std_at_7s > 0.15);
  AR_EXPECT_TRUE(safety_warning_triggered);
  AR_EXPECT_TRUE(true_err_at_cutoff_m < 0.75);
  AR_EXPECT_TRUE(err_after_float_recovery_cm < 7.0);
  AR_EXPECT_TRUE(err_after_650ms_dropout_nlos_spike_cm < 3.0);
}

// ============================================================================
// G4: FlightPerfAnalyzer High-G Aerobatic Masking, Sub-Frame Shock & P95 Gates
// ============================================================================
AR_FPV_TEST(G4_PerfAnalyzerAerodynamicHighGCrashMaskingSubframeImpactAndP95Enforcement) {
  const auto tmp = std::filesystem::temp_directory_path() / "ar_fpv_gap_g4";
  std::filesystem::remove_all(tmp);
  std::filesystem::create_directories(tmp);

  const auto intr = make_intr_720p();
  const auto manifest = tmp / "manifest.json";
  write_gate_manifest(manifest, intr, {Eigen::Vector3d(16.0, 0.0, 2.3)});
  const Sophus::SE3d T_flu_rdf = build_T_flu_rdf_full(Eigen::Vector3d(0.11, 0.0, 0.035), 0.0);

  // Sub-audit 4A: Smooth 6.2 G aerodynamic pullout (zero collision!) with BAD +4.8 cm 3D drift &
  // 4.2 px near-field slip. Analyzer MUST NOT excuse 6.2 G smooth flight as a crash!
  nlohmann::json gt_a = nlohmann::json::array();
  nlohmann::json ar_a = nlohmann::json::array();
  for (int f = 0; f < 96; ++f) {
    const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
    const double t_s = static_cast<double>(f) / 120.0;
    const Sophus::SE3d T_cam =
        Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(11.8 + 1.5 * t_s, 0.0, 2.3)) *
        T_flu_rdf;
    const bool in_pullout = (f >= 15 && f <= 85);
    const double g_aero = in_pullout ? 6.2 : 1.1;  // Smooth aerodynamic 6.2 G (< 11.5 G 5" 6S TWR!)
    const Eigen::Vector3d pg = T_cam.translation();
    const Eigen::Quaterniond qg = T_cam.unit_quaternion();
    // Inject +5.2 cm vertical drift ONLY during the 6.2 G aerodynamic pullout!
    const Eigen::Vector3d pe = pg + (in_pullout ? Eigen::Vector3d(0.0, 0.0, 0.052) : Eigen::Vector3d::Zero());

    gt_a.push_back({
        {"frame_idx", f},
        {"true_render_t_us", t_us},
        {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
        {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
        {"omega_body_flu_norm_deg_s", in_pullout ? 290.0 : 20.0},
        {"accel_body_norm_g", g_aero},
    });
    ar_a.push_back({
        {"frame_idx", f},
        {"sei_t_exp_mid_us", t_us},
        {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
        {"q_enu_cam_est_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
        {"pose_lookup_mode", 1},
        {"coasted_sei", false},
    });
  }
  const auto rep_4a = eval_blackbox(tmp / "sub4a", manifest, gt_a, ar_a);

  // Sub-audit 4B: P95 & 2.5 cm & 0.25 deg attitude enforcement (RMS passes 2.4 cm / 1.1 px, but
  // pos_3d_rmse = 2.75 cm > 2.50 cm AND att_3d_rmse_deg = 0.34 deg > 0.25 deg!)
  nlohmann::json gt_b = nlohmann::json::array();
  nlohmann::json ar_b = nlohmann::json::array();
  for (int f = 0; f < 96; ++f) {
    const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
    const Sophus::SE3d T_cam =
        Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(1.0, 0.0, 2.3)) * T_flu_rdf;
    const Eigen::Vector3d pg = T_cam.translation();
    const Eigen::Quaterniond qg = T_cam.unit_quaternion();
    // Distant gate (15 m away): +2.75 cm 3D offset + 0.34 deg roll around optical axis keeps pixel
    // slip < 1.2 px, testing whether 2.50 cm 3D RMSE and 0.25 deg 3D attitude gates are enforced!
    const Eigen::Vector3d pe = pg + Eigen::Vector3d(0.0275, 0.0, 0.0);
    const Eigen::Quaterniond qe =
        (T_cam.so3() * Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, 0.34 * std::numbers::pi / 180.0)))
            .unit_quaternion();
    gt_b.push_back({
        {"frame_idx", f},
        {"true_render_t_us", t_us},
        {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
        {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
        {"omega_body_flu_norm_deg_s", 35.0},
        {"accel_body_norm_g", 1.1},
    });
    ar_b.push_back({
        {"frame_idx", f},
        {"sei_t_exp_mid_us", t_us},
        {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
        {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
        {"pose_lookup_mode", 1},
        {"coasted_sei", false},
    });
  }
  const auto rep_4b = eval_blackbox(tmp / "sub4b", manifest, gt_b, ar_b);

  std::printf(
      "  [G4 Metric] 4A_aero6g_caught=%d (3d=%.2f cm, nf=%.2f px, crash_f=%zu) | 4B_2p5cm_att_caught=%d (3d=%.2f cm, att=%.3f deg)\n",
      !rep_4a.passes_phase2_stability_gates ? 1 : 0, rep_4a.pos_3d_rmse_cm,
      rep_4a.near_field_slip_rms_px, rep_4a.crash_impulse_frames,
      !rep_4b.passes_phase2_stability_gates ? 1 : 0, rep_4b.pos_3d_rmse_cm, rep_4b.att_3d_rmse_deg);
  std::filesystem::remove_all(tmp);

  AR_EXPECT_TRUE(!rep_4a.passes_phase2_stability_gates);
  AR_EXPECT_TRUE(rep_4a.pos_3d_rmse_cm > 3.5);
  AR_EXPECT_TRUE(rep_4a.near_field_slip_rms_px >= 2.50);
  AR_EXPECT_TRUE(!rep_4b.passes_phase2_stability_gates);
}

// ============================================================================
// G5: Operational 1080p90 (90 Hz) & Dropped Video P-Frame PolicyBetaCoaster
// ============================================================================
AR_FPV_TEST(G5_Operational1080p90AndDroppedVideoPFramePolicyBetaCoasting) {
  const auto tmp = std::filesystem::temp_directory_path() / "ar_fpv_gap_g5";
  std::filesystem::remove_all(tmp);
  std::filesystem::create_directories(tmp);

  const auto intr = make_intr_1080p();
  const auto manifest = tmp / "manifest_1080p90.json";
  write_gate_manifest(manifest, intr, {Eigen::Vector3d(18.0, 0.0, 2.35)});
  const Sophus::SE3d T_flu_rdf = build_T_flu_rdf_full(Eigen::Vector3d(0.11, 0.0, 0.035), 28.0);

  auto pose_fn = [](double t_s) {
    const double x = 3.0 + 13.5 * t_s;
    const double y = 0.35 * std::sin(2.0 * std::numbers::pi * 1.1 * t_s);
    const double z = 2.35 + 0.12 * std::cos(2.0 * std::numbers::pi * 0.9 * t_s);
    const double roll = 0.55 * std::sin(2.0 * std::numbers::pi * 1.8 * t_s);
    const Sophus::SO3d R =
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, -0.28, 0.0)) *
        Sophus::SO3d::exp(Eigen::Vector3d(roll, 0.0, 0.0));
    return Sophus::SE3d(R.unit_quaternion(), Eigen::Vector3d(x, y, z));
  };

  // Default PolicyBetaCoaster (as instantiated inside ArCompositorEngine without manual 90Hz config!)
  ar_fpv::PolicyBetaCoaster coaster;
  nlohmann::json gt_f = nlohmann::json::array();
  nlohmann::json ar_f = nlohmann::json::array();

  bool coast_frame2_rendered_at_90hz = true;
  bool coast_frame3_suppressed = false;
  int out_idx = 0;

  // 100 frames @ 90 Hz (dt = 11,111 us; slight +150 us CSI jitter on frame 37 -> 22.37 ms 2-frame coast!)
  for (int f = 0; f < 100; ++f) {
    // Frame 68 is a completely dropped H.265 P-frame (never emerges from decoder)!
    if (f == 68) {
      continue;
    }
    const std::uint64_t jitter_us = (f == 37) ? 150ULL : 0ULL;
    const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(f) * 11111ULL + jitter_us;
    const double t_s = static_cast<double>(t_us - 1000000ULL) * 1e-6;
    const auto bk = eval_kin(pose_fn, t_s);
    const Sophus::SE3d T_cam = bk.T_enu_flu * T_flu_rdf;
    const Eigen::Vector3d w_rdf = T_flu_rdf.rotationMatrix().transpose() * bk.omega_flu;

    ar_fpv::FramePoseHeader sei{};
    sei.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    sei.frame_id = static_cast<std::uint64_t>(f);
    sei.t_exp_mid_us = t_us;
    sei.T_world_cam = ar_fpv::FramePoseHeader::to_wire_pose(T_cam);
    sei.T_world_body = ar_fpv::FramePoseHeader::to_wire_pose(bk.T_enu_flu);
    sei.omega_cam_rdf = {
        static_cast<float>(w_rdf.x()), static_cast<float>(w_rdf.y()), static_cast<float>(w_rdf.z())};
    sei.pos_std_m = 0.012f;
    sei.att_std_rad = 0.002f;

    // 2-frame SEI burst drop at 90 Hz (f=36, 37) + 1-frame SEI drop right after P-frame drop (f=70)
    const bool drop_sei = (f == 36 || f == 37 || f == 70);
    // Notice ArCompositorEngine::process_frame calls coaster_.update(has_valid_sei, pose_header) with
    // default fallback_frame_dt_s = -1.0 (using coaster's learned est_frame_dt_s_)!
    const auto res = coaster.update(!drop_sei, sei);
    if (f == 37) {
      coast_frame2_rendered_at_90hz = res.render_world_ar && (res.coasted_frames == 2u);
    }

    const Eigen::Vector3d pg = T_cam.translation();
    const Eigen::Quaterniond qg = T_cam.unit_quaternion();
    const Eigen::Vector3d pe = res.T_world_cam.translation();
    const Eigen::Quaterniond qe = res.T_world_cam.unit_quaternion();
    const double g_norm = (bk.a_enu + Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665;

    gt_f.push_back({
        {"frame_idx", out_idx},
        {"true_render_t_us", t_us},
        {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
        {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
        {"omega_body_flu_norm_deg_s", bk.omega_flu.norm() * (180.0 / std::numbers::pi)},
        {"accel_body_norm_g", g_norm},
    });
    ar_f.push_back({
        {"frame_idx", out_idx},
        {"sei_t_exp_mid_us", t_us},
        {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
        {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
        {"pose_lookup_mode", 1},
        {"coasted_sei", res.coasted_frames > 0},
    });
    ++out_idx;
  }

  // Also verify 3rd consecutive missing SEI at 90 Hz suppresses AR
  {
    ar_fpv::FramePoseHeader dummy{};
    (void)coaster.update(false, dummy);
    (void)coaster.update(false, dummy);
    const auto r3 = coaster.update(false, dummy);
    coast_frame3_suppressed = (!r3.render_world_ar && r3.hud_tracking_warning);
  }

  const auto rep = eval_blackbox(tmp, manifest, gt_f, ar_f);
  std::printf(
      "  [G5 Metric] 90Hz_f2_active=%d | f3_suppressed=%d | coast_snap_1080p90=%.3f px (<2.50) | gates=%d\n",
      coast_frame2_rendered_at_90hz ? 1 : 0, coast_frame3_suppressed ? 1 : 0,
      rep.coast_to_recovery_peak_snap_px, rep.passes_phase2_stability_gates ? 1 : 0);
  std::filesystem::remove_all(tmp);

  AR_EXPECT_TRUE(coast_frame2_rendered_at_90hz);
  AR_EXPECT_TRUE(coast_frame3_suppressed);
  AR_EXPECT_TRUE(rep.coast_to_recovery_peak_snap_px < 2.50);
  AR_EXPECT_TRUE(rep.passes_phase2_stability_gates);
}

// ============================================================================
// G6: 60s Pitched-Forward Cruise (-24 deg) With Thermal Gyro+Accel Drift (No VIO)
// ============================================================================
AR_FPV_TEST(G6_60sPitchedForwardCruiseThermalGyroAccelBiasDriftWithoutVio) {
  const auto tmp = std::filesystem::temp_directory_path() / "ar_fpv_gap_g6";
  std::filesystem::remove_all(tmp);
  std::filesystem::create_directories(tmp);

  const auto intr = make_intr_720p();
  const auto manifest = tmp / "manifest.json";
  write_gate_manifest(manifest, intr, {Eigen::Vector3d(24.0, 0.0, 3.0)});
  const Sophus::SE3d T_flu_rdf = build_T_flu_rdf_full(Eigen::Vector3d(0.11, 0.0, 0.035), 28.0);
  const Eigen::Vector3d b_g0(+0.015, -0.011, +0.009);

  // Continuous 60-second pitched-forward (-24 deg nose-down, body_up_z = 0.913 < 0.96!) translational
  // cruise around (12, 0, 3.0) facing East (+X_ENU) so Gate 0 remains visible while body stays pitched!
  auto pose_fn = [](double t_s) {
    const double x = 11.0 + 3.5 * std::sin(0.35 * t_s);
    const double y = 2.2 * std::cos(0.28 * t_s);
    const double z = 3.0 + 0.35 * std::sin(0.42 * t_s);
    const double pitch = -24.0 * (std::numbers::pi / 180.0);  // Constant 24 deg nose-down forward cruise tilt!
    const double roll = 0.14 * std::sin(0.55 * t_s);
    const double yaw = 0.08 * std::sin(0.31 * t_s);
    const Sophus::SO3d R =
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, yaw)) *
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, pitch, 0.0)) *
        Sophus::SO3d::exp(Eigen::Vector3d(roll, 0.0, 0.0));
    return Sophus::SE3d(R.unit_quaternion(), Eigen::Vector3d(x, y, z));
  };

  AuditRng rng(2026122506ULL);
  ar_fpv::ImuPropagatedPoseProvider provider(T_flu_rdf);
  provider.set_isolated_camera_gyro_bias_rdf(b_g0);

  {
    const auto bk0 = eval_kin(pose_fn, 0.0);
    ar_fpv::StampedPoseState s0{};
    s0.t_us = 1000000ULL;
    s0.T_world_body = bk0.T_enu_flu;
    s0.T_world_cam = bk0.T_enu_flu * T_flu_rdf;
    s0.v_world_enu = bk0.v_enu;
    s0.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk0.omega_flu;
    s0.pos_std_m = 0.012f;
    s0.att_std_rad = 0.0062f;
    s0.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    provider.push_delayed_fused_state(s0);
  }

  std::uint64_t last_imu_us = 1000000ULL;
  nlohmann::json gt_f = nlohmann::json::array();
  nlohmann::json ar_f = nlohmann::json::array();

  // 60.0 s flight sampled at 20 Hz for blackbox (1200 frames, full 1 kHz IMU + 200 Hz RTK EKF2)
  for (int f = 0; f < 1200; ++f) {
    const std::uint64_t t_exp_us = 1000000ULL + static_cast<std::uint64_t>(f) * 50000ULL;
    const std::uint64_t t_readout_us = t_exp_us + 6000ULL;

    while (last_imu_us + 1000ULL <= t_readout_us) {
      last_imu_us += 1000ULL;
      const double ts = static_cast<double>(last_imu_us - 1000000ULL) * 1e-6;
      const auto bk = eval_kin(pose_fn, ts);
      // Camera/NVENC +18 C thermal warm-up over 60 s: +0.09 deg/s gyro bias drift & +0.16 m/s^2 accel drift
      const double therm = std::clamp(ts / 45.0, 0.0, 1.0);
      const Eigen::Vector3d b_g_now =
          b_g0 + therm * Eigen::Vector3d(0.0014, -0.0012, +0.0016);  // ~0.09 deg/s per axis
      const Eigen::Vector3d b_a_now = therm * Eigen::Vector3d(+0.14, -0.11, +0.16);
      provider.push_camera_imu_sample(
          synth_imu(last_imu_us, bk, T_flu_rdf, b_g_now, b_a_now, rng));

      if (((last_imu_us - 1000000ULL) % 5000ULL) == 0ULL) {
        ar_fpv::StampedPoseState es{};
        es.t_us = last_imu_us;
        // Tier B1 / non-VIO RTK Fixed EKF2: att_std_rad = 0.0062 rad (~0.35 deg, > 0.0045 gate!)
        // with zero-mean RTK-velocity-aided EKF2 heading (no 0.35 deg unbounded mag creep)
        es.T_world_body = Sophus::SE3d(
            (bk.T_enu_flu.so3() * Sophus::SO3d::exp(rng.normal3(0.0022))).unit_quaternion(),
            bk.T_enu_flu.translation() + rng.normal3(0.008));
        es.T_world_cam = es.T_world_body * T_flu_rdf;
        es.v_world_enu = bk.v_enu + rng.normal3(0.020);
        es.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk.omega_flu;
        es.pos_std_m = 0.012f;
        es.att_std_rad = 0.0062f;  // Realistic PX4 EKF2 GPS-velocity heading std (> 0.0045f!)
        es.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
        provider.push_delayed_fused_state(es);
      }
    }

    const double ts_f = static_cast<double>(t_exp_us - 1000000ULL) * 1e-6;
    const auto bk_gt = eval_kin(pose_fn, ts_f);
    const Sophus::SE3d T_gt = bk_gt.T_enu_flu * T_flu_rdf;
    const auto qres = provider.query_pose_at(t_exp_us);
    const Sophus::SE3d T_est = qres.state.T_world_cam;

    const Eigen::Vector3d pg = T_gt.translation();
    const Eigen::Quaterniond qg = T_gt.unit_quaternion();
    const Eigen::Vector3d pe = T_est.translation();
    const Eigen::Quaterniond qe = T_est.unit_quaternion();
    const double g_norm = (bk_gt.a_enu + Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665;

    gt_f.push_back({
        {"frame_idx", f},
        {"true_render_t_us", t_exp_us},
        {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
        {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
        {"omega_body_flu_norm_deg_s", bk_gt.omega_flu.norm() * (180.0 / std::numbers::pi)},
        {"accel_body_norm_g", g_norm},
    });
    ar_f.push_back({
        {"frame_idx", f},
        {"sei_t_exp_mid_us", t_exp_us},
        {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
        {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
        {"pose_lookup_mode", static_cast<int>(qres.mode)},
        {"coasted_sei", false},
    });
  }

  const auto rep = eval_blackbox(tmp, manifest, gt_f, ar_f);
  std::printf(
      "  [G6 Metric] att_rmse=%.3f deg (<=0.25) | pos_3d=%.2f cm (<=2.50) | slip=%.3f px (<2.50) | gates=%d\n",
      rep.att_3d_rmse_deg, rep.pos_3d_rmse_cm, rep.overall_slip_rms_px,
      rep.passes_phase2_stability_gates ? 1 : 0);
  std::filesystem::remove_all(tmp);

  AR_EXPECT_TRUE(rep.att_3d_rmse_deg <= 0.25);
  AR_EXPECT_TRUE(rep.pos_3d_rmse_cm <= 2.50);
  AR_EXPECT_TRUE(rep.overall_slip_rms_px < 2.50);
  AR_EXPECT_TRUE(rep.passes_phase2_stability_gates);
}

// ============================================================================
// G7: Sloped Grass Pad + TPU Camera Mount Roll Perturbation (+2.2 deg) & 1-Tag Glare Guard
// ============================================================================
AR_FPV_TEST(G7_SlopedPadCameraMountRollPerturbationAndSingleTagGlareGuard) {
  const auto intr = make_intr_720p();
  const auto board = ar_fpv::AprilTagBoardLayout::default_2x2_tag36h11();
  const std::string board_png =
      std::string(AR_FPV_SOURCE_DIR) + "/sim/isaac_pegasus/generated/calibration_board_tag36h11.png";

  // Physical quad sits on a 5.0 deg rolled, 4.0 deg pitched grass launch mat at (0, 0, 0.14),
  // with +1.8 deg camera pitch perturbation AND +2.2 deg TPU camera mount roll perturbation!
  const double d2r = std::numbers::pi / 180.0;
  const Sophus::SO3d R_true_enu_flu_pad =
      Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, 0.0)) *
      Sophus::SO3d::exp(Eigen::Vector3d(0.0, -4.0 * d2r, 0.0)) *
      Sophus::SO3d::exp(Eigen::Vector3d(5.0 * d2r, 0.0, 0.0));
  const Sophus::SE3d T_true_enu_body_pad(
      R_true_enu_flu_pad.unit_quaternion(), Eigen::Vector3d(0.0, 0.0, 0.14));

  const Eigen::Vector3d p_body_cam_flu(0.11, 0.0, 0.035);
  const Eigen::Vector3d p_body_gnss_flu(-0.04, 0.0, +0.03);
  const Sophus::SE3d T_flu_rdf_true = build_T_flu_rdf_full(p_body_cam_flu, 29.8, +2.2, 0.0);
  const Sophus::SE3d T_true_enu_cam_pad = T_true_enu_body_pad * T_flu_rdf_true;

  std::vector<std::uint8_t> gray_4tag;
  AR_EXPECT_TRUE(render_board_fisheye_luma(board_png, intr, board, T_true_enu_cam_pad, gray_4tag, false));

  // Uncalibrated PX4 EKF2 on pad has -3.400 deg compass yaw error -> true_from_ekf_yaw = +3.400 deg
  const double true_delta_yaw_deg = +3.400;
  const Eigen::Matrix3d R_z_true =
      Eigen::AngleAxisd(true_delta_yaw_deg * d2r, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d R_ekf_enu_flu_pad = R_z_true.transpose() * R_true_enu_flu_pad.matrix();
  const Eigen::Vector3d p_ekf_ant_enu =
      R_z_true.transpose() *
          (T_true_enu_body_pad.translation() + R_true_enu_flu_pad.matrix() * p_body_gnss_flu) +
      Eigen::Vector3d(-0.04, +0.03, -0.05);
  const Sophus::SE3d T_ekf_enu_flu_pad(Eigen::Quaterniond(R_ekf_enu_flu_pad).normalized(), p_ekf_ant_enu);
  // Convert EKF ENU/FLU -> PX4 NED/FRD (symmetric involution: R_ned_enu == R_enu_ned, R_frd_flu == R_flu_frd)
  const Sophus::SE3d raw_pad_ned_frd = ar_fpv::px4_ned_frd_to_enu_flu(T_ekf_enu_flu_pad);

  std::vector<ar_fpv::CameraImuSample> pad_imu(300);
  const Eigen::Vector3d true_bg(+0.015, -0.012, +0.008);
  const Eigen::Vector3d g_rdf =
      T_true_enu_cam_pad.rotationMatrix().transpose() * Eigen::Vector3d(0.0, 0.0, 9.80665);
  for (std::size_t i = 0; i < pad_imu.size(); ++i) {
    pad_imu[i].t_us = 100000ULL + i * 1000ULL;
    pad_imu[i].gyro_rad_s = true_bg;
    pad_imu[i].accel_mps2 = g_rdf;
  }

  const auto calib = ar_fpv::PadCalibrator::execute_pre_arm_pad_ritual(
      gray_4tag, intr.width, intr.height, intr.width, intr, board,
      pad_imu, raw_pad_ned_frd, p_body_cam_flu, p_body_gnss_flu, true);
  AR_EXPECT_TRUE(calib.valid);

  const double yaw_datum_err_deg =
      std::abs((calib.ekf_to_true_yaw_rad / d2r) - true_delta_yaw_deg);

  // Evaluate 3D camera position error at Gate 2 (x = 38.0 m East, inverted 180 deg Split-S!)
  const Sophus::SE3d T_true_body_gate2(
      Sophus::SO3d::exp(Eigen::Vector3d(std::numbers::pi, 0.0, 0.0)).unit_quaternion(),
      Eigen::Vector3d(38.0, 0.0, 4.5));
  const Eigen::Matrix3d R_ekf_gate2 = R_z_true.transpose() * T_true_body_gate2.rotationMatrix();
  const Eigen::Vector3d p_ekf_gate2 =
      R_z_true.transpose() *
          (T_true_body_gate2.translation() + T_true_body_gate2.rotationMatrix() * p_body_gnss_flu) +
      Eigen::Vector3d(-0.04, +0.03, -0.05);
  const Sophus::SE3d raw_gate2_ned_frd = ar_fpv::px4_ned_frd_to_enu_flu(
      Sophus::SE3d(Eigen::Quaterniond(R_ekf_gate2).normalized(), p_ekf_gate2));

  const auto aligned_gate2 = ar_fpv::PadCalibrator::align_live_px4_state_to_true_enu(
      5000000ULL, raw_gate2_ned_frd, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      0.012f, 0.002f, true, calib, p_body_gnss_flu, true);
  const Sophus::SE3d T_true_cam_gate2 = T_true_body_gate2 * T_flu_rdf_true;
  const double gate2_pos_err_cm =
      (aligned_gate2.T_world_cam.translation() - T_true_cam_gate2.translation()).norm() * 100.0;
  const double gate2_att_err_deg =
      (aligned_gate2.T_world_cam.so3().inverse() * T_true_cam_gate2.so3()).log().norm() / d2r;

  // Sub-test 7B: Sun glare washing out 3 of 4 tags AND adding 2.8 px corner glare distortion on the
  // lone surviving single tag -> Pad Ritual must reject single-tag / high-RMS (>1.5 px) ambiguous lock!
  std::vector<std::uint8_t> gray_1tag;
  AR_EXPECT_TRUE(render_board_fisheye_luma(board_png, intr, board, T_true_enu_cam_pad, gray_1tag, true));
  const auto calib_1tag = ar_fpv::PadCalibrator::execute_pre_arm_pad_ritual(
      gray_1tag, intr.width, intr.height, intr.width, intr, board,
      pad_imu, raw_pad_ned_frd, p_body_cam_flu, p_body_gnss_flu, true);

  std::printf(
      "  [G7 Metric] yaw_datum_err=%.4f deg (<0.10) | gate2_38m_err=%.2f cm (<2.50) | inv_att_err=%.4f deg (<0.10) | 1tag_glare_rejected=%d\n",
      yaw_datum_err_deg, gate2_pos_err_cm, gate2_att_err_deg, !calib_1tag.valid ? 1 : 0);

  AR_EXPECT_TRUE(yaw_datum_err_deg < 0.10);
  AR_EXPECT_TRUE(gate2_pos_err_cm < 2.50);
  AR_EXPECT_TRUE(gate2_att_err_deg < 0.10);
  AR_EXPECT_TRUE(!calib_1tag.valid);
}

// ============================================================================
// G8: 60k-Triangle Field Occlusion Mesh (>65,536 Vertices) on VulkanMultiviewPipeline
// ============================================================================
AR_FPV_TEST(G8_LargeField60kTriangleOcclusionMeshVulkanRenderAndGpuBudget) {
  const auto intr = make_intr_720p();
  ar_fpv::PyramidMultiviewConfig pyr{};
  ar_fpv::VulkanMultiviewPipeline vk;
  AR_EXPECT_TRUE(vk.initialize(intr, pyr));

  // Source of Truth Section 6.3: 50k-250k triangles -> build a 60,000-triangle (180,000-vertex!)
  // outdoor terrain + foreground tree-trunk occlusion mesh!
  std::vector<Eigen::Vector3f> occ_verts;
  occ_verts.reserve(180000);
  // Foreground tree trunk cylinder at x = 6.0 m, y = 0.0 m, r = 0.45 m, z in [0, 5.0] m (occluding Gate at x = 10 m)
  constexpr int kCylSlices = 120;
  for (int i = 0; i < kCylSlices; ++i) {
    const float a0 = static_cast<float>(2.0 * std::numbers::pi * i / kCylSlices);
    const float a1 = static_cast<float>(2.0 * std::numbers::pi * (i + 1) / kCylSlices);
    const float x0 = 6.0f + 0.45f * std::cos(a0), y0 = 0.45f * std::sin(a0);
    const float x1 = 6.0f + 0.45f * std::cos(a1), y1 = 0.45f * std::sin(a1);
    occ_verts.emplace_back(x0, y0, 0.0f);
    occ_verts.emplace_back(x1, y1, 0.0f);
    occ_verts.emplace_back(x1, y1, 5.0f);
    occ_verts.emplace_back(x0, y0, 0.0f);
    occ_verts.emplace_back(x1, y1, 5.0f);
    occ_verts.emplace_back(x0, y0, 5.0f);
  }
  // Fill remaining triangles up to 60,000 triangles (180,000 vertices) across surrounding terrain hills
  while (occ_verts.size() < 180000u) {
    const std::size_t tid = occ_verts.size() / 3u;
    const float gx = 15.0f + static_cast<float>(tid % 250u) * 0.4f;
    const float gy = -50.0f + static_cast<float>((tid / 250u) % 250u) * 0.4f;
    occ_verts.emplace_back(gx, gy, -0.5f);
    occ_verts.emplace_back(gx + 0.35f, gy, -0.5f);
    occ_verts.emplace_back(gx, gy + 0.35f, -0.45f);
  }

  // Virtual gate bar at x = 10.0 m, y in [-1.5, +1.5] m, z in [1.9, 2.3] m (sliced in half by tree trunk at x = 6.0 m!)
  const Eigen::Vector4f cyan(0.1f, 0.95f, 0.85f, 1.0f);
  std::vector<ar_fpv::ColoredVertexEnu> ar_verts = {
      {{10.0f, -1.5f, 1.9f}, cyan}, {{10.0f, +1.5f, 1.9f}, cyan}, {{10.0f, +1.5f, 2.3f}, cyan},
      {{10.0f, -1.5f, 1.9f}, cyan}, {{10.0f, +1.5f, 2.3f}, cyan}, {{10.0f, -1.5f, 2.3f}, cyan},
  };

  const Sophus::SE3d T_world_cam =
      Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(2.0, 0.0, 2.1)) *
      build_T_flu_rdf_full(Eigen::Vector3d::Zero(), 0.0);

  std::vector<std::uint8_t> bg(static_cast<std::size_t>(intr.width) * intr.height * 4u, 40u);
  std::vector<std::uint8_t> out_rgba;
  ar_fpv::VulkanRenderMetrics metrics{};
  const bool render_ok = vk.render_and_readback_rgba8(
      T_world_cam, bg, occ_verts, ar_verts, 1.0f, out_rgba, &metrics);

  // Verify center pixel (640, 360) is occluded by the x=6m tree trunk (stays bg=40) while left/right
  // flanking gate pixels (540, 360) and (740, 360) render bright cyan!
  bool occlusion_correct = false;
  if (render_ok && out_rgba.size() == bg.size()) {
    const std::uint8_t c_mid_g = out_rgba[(360u * intr.width + 640u) * 4u + 1u];
    const std::uint8_t c_left_g = out_rgba[(360u * intr.width + 540u) * 4u + 1u];
    const std::uint8_t c_right_g = out_rgba[(360u * intr.width + 740u) * 4u + 1u];
    occlusion_correct = (c_mid_g == 40u) && (c_left_g > 180u) && (c_right_g > 180u);
  }

  std::printf(
      "  [G8 Metric] 60k_tri_render_ok=%d | occlusion_correct=%d | gpu_ms=%.3f ms (<2.0 ms)\n",
      render_ok ? 1 : 0, occlusion_correct ? 1 : 0, metrics.total_gpu_ms);

  AR_EXPECT_TRUE(render_ok);
  AR_EXPECT_TRUE(occlusion_correct);
  AR_EXPECT_TRUE(metrics.total_gpu_ms < 2.0);
}

// ============================================================================
// G9: Delayed Pilot Liftoff (>4.5s / 540 Frames Hover Wait) Clock-Sync Recovery
// ============================================================================
AR_FPV_TEST(G9_DelayedPilotLiftoff540FramesPreintPnpAndRateClockSyncAccuracy) {
  // Pilot arms and sits hovering gently for 4.5 s (540 frames @ 120 Hz, well past hardcoded
  // rx_frame_idx_ < 340!) with +13,400 us (+13.4 ms) camera clock offset before executing a brief
  // asymmetric 3D roll/pitch/yaw liftoff check!
  constexpr std::int64_t kTrueOffsetUs = +13400;
  const Eigen::Vector3d b_g(+0.014, -0.011, +0.008);
  AuditRng rng(2026122509ULL);

  auto rot_fn = [](double t_s) {
    if (t_s < 4.5) {
      return Sophus::SO3d{};  // 4.5 s (540 frames) motionless pad/hover wait!
    }
    const double u = t_s - 4.5;
    const double env = std::clamp(u / 0.15, 0.0, 1.0);
    return Sophus::SO3d::exp(Eigen::Vector3d(
        env * 0.22 * std::sin(9.5 * u),
        env * 0.18 * std::sin(7.2 * u + 0.4),
        env * 0.35 * std::sin(11.3 * u)));
  };

  std::vector<ar_fpv::CameraImuSample> imu_buf;
  for (int m = 0; m <= 5600; ++m) {
    const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(m) * 1000ULL;
    const double ts = static_cast<double>(m) * 1e-3;
    constexpr double h = 1e-4;
    const Sophus::SO3d Rm = rot_fn(ts - h);
    const Sophus::SO3d Rp = rot_fn(ts + h);
    const Eigen::Vector3d w_rdf = (Rm.inverse() * Rp).log() / (2.0 * h);
    ar_fpv::CameraImuSample s{};
    s.t_us = t_us;
    s.gyro_rad_s = w_rdf + b_g + rng.normal3(0.0028);
    s.accel_mps2 = Eigen::Vector3d(0.0, 9.80665, 0.0);
    imu_buf.push_back(s);
  }

  // Generate noisy 120 Hz camera orientation/rate samples across frames 0..640 (with 0.12 deg PnP
  // single-frame corner quantization noise, which amplifies by 120x under 8.33 ms finite differences!)
  std::vector<ar_fpv::VisualAngularRateSample> vis_rates;
  std::vector<ar_fpv::StampedVisualOrientationSample> vis_orients;
  Sophus::SO3d prev_R_meas{};
  std::uint64_t prev_rep_us = 0;
  for (int f = 0; f <= 640; ++f) {
    const std::uint64_t true_t_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
    const std::uint64_t rep_t_us = static_cast<std::uint64_t>(
        static_cast<std::int64_t>(true_t_us) + kTrueOffsetUs);
    const double ts = static_cast<double>(true_t_us - 1000000ULL) * 1e-6;
    // Realistic 0.12 deg (~2.1 mrad) single-frame AprilTag corner quantization noise!
    // Note: R_cam_rdf_target = R_world_cam(ts)^-1 (board pose in camera RDF frame)
    const Sophus::SO3d R_world_cam_meas = rot_fn(ts) * Sophus::SO3d::exp(rng.normal3(0.0021));
    vis_orients.push_back({rep_t_us, R_world_cam_meas.inverse()});
    if (f > 0) {
      const double dt_s = static_cast<double>(rep_t_us - prev_rep_us) * 1e-6;
      const double w_norm = (prev_R_meas.inverse() * R_world_cam_meas).log().norm() / dt_s;
      vis_rates.push_back({(prev_rep_us + rep_t_us) / 2ULL, w_norm});
    }
    prev_R_meas = R_world_cam_meas;
    prev_rep_us = rep_t_us;
  }

  const auto preint_off_opt =
      ar_fpv::NoCheatSensorInjector::estimate_preintegrated_so3_clock_offset_us(
          imu_buf, vis_orients, b_g, -20000, +20000, 50);
  AR_EXPECT_TRUE(preint_off_opt.has_value());
  const std::int64_t preint_err_us = std::abs(*preint_off_opt - kTrueOffsetUs);

  const std::int64_t rate_off_us =
      ar_fpv::NoCheatSensorInjector::estimate_camera_imu_clock_offset_us(
          imu_buf, vis_rates, b_g, -20000, +20000, 50);
  const std::int64_t rate_err_us = std::abs(rate_off_us - kTrueOffsetUs);

  std::printf(
      "  [G9 Metric] delayed_540f_preint_so3=%+ld us (|err|=%ld us <= 150 us) | rate_fallback=%+ld us (|err|=%ld us < 2000 us vs 3650 us legacy)\n",
      static_cast<long>(*preint_off_opt), static_cast<long>(preint_err_us),
      static_cast<long>(rate_off_us), static_cast<long>(rate_err_us));

  AR_EXPECT_TRUE(preint_err_us <= 150);
  AR_EXPECT_TRUE(rate_err_us < 2000);
}

// ============================================================================
// G10: Far-Arena (4.8 km) float32 Wire Pose Quantization & 4-Face Seam Shimmer
// ============================================================================
AR_FPV_TEST(G10_FarArenaFloat32WireQuantizationCoastStabilityAnd4FaceSeamShimmer) {
  const auto tmp = std::filesystem::temp_directory_path() / "ar_fpv_gap_g10";
  std::filesystem::remove_all(tmp);
  std::filesystem::create_directories(tmp);

  const auto intr = make_intr_720p();
  // Place arena cluster at (4850.0, -3920.0, 120.0) m ENU (inside < 10 km FramePoseHeader contract,
  // where float32 ULP = 2^-11 = 0.488 mm -> 2nd-difference acceleration quantization noise is
  // 2 * 0.488 mm / (8.33 ms)^2 = 14.1 m/s^2 per axis, testing float32 wire stability!)
  const Eigen::Vector3d arena_offset(4850.0, -3920.0, 120.0);
  const auto manifest = tmp / "manifest_far.json";
  // Place Gate 0 dead-center along optical axis (+X_ENU) so its 4 bars cross all four 2x2 pyramid
  // seam planes (d_cam.x == 0 and d_cam.y == 0) simultaneously!
  write_gate_manifest(manifest, intr, {arena_offset + Eigen::Vector3d(4.0, 0.0, 0.0)});
  const Sophus::SE3d T_flu_rdf = build_T_flu_rdf_full(Eigen::Vector3d(0.11, 0.0, 0.0), 0.0);

  ar_fpv::PyramidMultiviewConfig pyr{};
  ar_fpv::VulkanMultiviewPipeline vk;
  AR_EXPECT_TRUE(vk.initialize(intr, pyr));

  const Eigen::Vector4f orange(0.95f, 0.55f, 0.12f, 1.0f);
  const float gx = static_cast<float>(arena_offset.x() + 4.0);
  const float gy = static_cast<float>(arena_offset.y());
  const float gz = static_cast<float>(arena_offset.z());
  // Crosshair + hollow gate bars intersecting exact (d_cam.x = 0, d_cam.y = 0) 4-face pyramid apex seam!
  std::vector<ar_fpv::ColoredVertexEnu> seam_tris;
  auto add_q = [&](float y0, float z0, float y1, float z1) {
    seam_tris.push_back({{gx, y0, z0}, orange});
    seam_tris.push_back({{gx, y1, z0}, orange});
    seam_tris.push_back({{gx, y1, z1}, orange});
    seam_tris.push_back({{gx, y0, z0}, orange});
    seam_tris.push_back({{gx, y1, z1}, orange});
    seam_tris.push_back({{gx, y0, z1}, orange});
  };
  add_q(gy - 1.35f, gz - 0.09f, gy + 1.35f, gz + 0.09f);  // Horizontal bar along d_cam.y == 0 seam!
  add_q(gy - 0.09f, gz - 1.35f, gy + 0.09f, gz + 1.35f);  // Vertical bar along d_cam.x == 0 seam!

  const std::size_t num_px = static_cast<std::size_t>(intr.width) * intr.height;
  std::vector<std::uint8_t> bg(num_px * 4u, 48u);
  const auto ar_dir = tmp / "ar";
  std::filesystem::create_directories(ar_dir);

  ar_fpv::PolicyBetaCoaster coaster;
  nlohmann::json gt_f = nlohmann::json::array();
  nlohmann::json ar_f = nlohmann::json::array();

  for (int f = 0; f < 40; ++f) {
    const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
    const double t_s = static_cast<double>(f) / 120.0;
    // Sub-millimeter hover tremor right at 4.85 km ENU coordinates + 2-frame SEI coast on f=24,25
    const Eigen::Vector3d p_body =
        arena_offset + Eigen::Vector3d(
                           0.0015 * std::sin(2.1 * t_s),
                           0.0015 * std::cos(1.7 * t_s),
                           0.0012 * std::sin(2.5 * t_s));
    const Sophus::SE3d T_wb(Eigen::Quaterniond::Identity(), p_body);
    const Sophus::SE3d T_wc = T_wb * T_flu_rdf;

    // Pack & unpack through actual 116-byte float32 H.265 PREFIX_SEI_NUT wire format!
    ar_fpv::FramePoseHeader hdr{};
    hdr.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    hdr.frame_id = static_cast<std::uint64_t>(f);
    hdr.t_exp_mid_us = t_us;
    hdr.T_world_cam = ar_fpv::FramePoseHeader::to_wire_pose(T_wc);
    hdr.T_world_body = ar_fpv::FramePoseHeader::to_wire_pose(T_wb);
    hdr.pos_std_m = 0.012f;
    hdr.att_std_rad = 0.002f;
    const auto nalu = ar_fpv::pack_h265_prefix_sei_nalu(hdr);
    AR_EXPECT_TRUE(nalu.has_value());
    const auto unpacked = ar_fpv::extract_pose_sei_from_annex_b_au(*nalu);
    AR_EXPECT_TRUE(unpacked.has_value());

    const bool drop_sei = (f == 24 || f == 25);
    const auto res = coaster.update(!drop_sei, *unpacked, 1.0 / 120.0);

    std::vector<std::uint8_t> comp_rgba;
    AR_EXPECT_TRUE(vk.render_and_readback_rgba8(
        res.T_world_cam, bg, {}, seam_tris, res.ar_opacity, comp_rgba, nullptr));

    std::vector<std::uint8_t> mask_u8(num_px, 0u);
    for (std::size_t p = 0; p < num_px; ++p) {
      const int md = std::max({
          std::abs(static_cast<int>(comp_rgba[p * 4u + 0u]) - 48),
          std::abs(static_cast<int>(comp_rgba[p * 4u + 1u]) - 48),
          std::abs(static_cast<int>(comp_rgba[p * 4u + 2u]) - 48),
      });
      if (md >= 6) mask_u8[p] = static_cast<std::uint8_t>(std::min(255, md));
    }
    char mname[64];
    std::snprintf(mname, sizeof(mname), "ar_mask_%04d.bin", f);
    std::ofstream(ar_dir / mname, std::ios::binary)
        .write(reinterpret_cast<const char*>(mask_u8.data()),
               static_cast<std::streamsize>(mask_u8.size()));

    const Eigen::Vector3d pg = T_wc.translation();
    const Eigen::Quaterniond qg = T_wc.unit_quaternion();
    const Eigen::Vector3d pe = res.T_world_cam.translation();
    const Eigen::Quaterniond qe = res.T_world_cam.unit_quaternion();
    gt_f.push_back({
        {"frame_idx", f},
        {"true_render_t_us", t_us},
        {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
        {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
        {"omega_body_flu_norm_deg_s", 0.5},
        {"accel_body_norm_g", 1.0},
    });
    ar_f.push_back({
        {"frame_idx", f},
        {"sei_t_exp_mid_us", t_us},
        {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
        {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
        {"pose_lookup_mode", 1},
        {"coasted_sei", res.coasted_frames > 0},
        {"mask_bin", std::string(mname)},
    });
  }

  const auto rep = eval_blackbox(tmp, manifest, gt_f, ar_f);
  std::printf(
      "  [G10 Metric] 4p85km_3d_rmse=%.3f cm (<0.50) | coast_snap=%.3f px (<2.50) | seam_shimmer=%.3f%% (<0.50%%) | gates=%d\n",
      rep.pos_3d_rmse_cm, rep.coast_to_recovery_peak_snap_px, rep.boundary_shimmer_pct,
      rep.passes_phase2_stability_gates ? 1 : 0);
  std::filesystem::remove_all(tmp);

  AR_EXPECT_TRUE(rep.pos_3d_rmse_cm < 0.50);
  AR_EXPECT_TRUE(rep.coast_to_recovery_peak_snap_px < 2.50);
  AR_EXPECT_TRUE(rep.has_shimmer_eval && rep.boundary_shimmer_pct < 0.50);
  AR_EXPECT_TRUE(rep.passes_phase2_stability_gates);
}

int main(int argc, char** argv) {
  bool audit_matrix = false;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--audit-matrix") == 0) {
      audit_matrix = true;
    }
  }
  if (!audit_matrix) {
    return ar_fpv::testing::run_all();
  }

  int passed = 0;
  int failed = 0;
  for (const auto& tc : ar_fpv::testing::registry()) {
    std::printf("[ AUDIT    ] %s\n", tc.name.c_str());
    try {
      tc.fn();
      std::printf("[     PASS ] %s\n", tc.name.c_str());
      ++passed;
    } catch (const std::exception& e) {
      std::printf("[     FAIL ] %s -> %s\n", tc.name.c_str(), e.what());
      ++failed;
    }
  }
  std::printf("\n=== MILESTONE 5 GAP AUDIT MATRIX: %d PASSED, %d FAILED (of %zu) ===\n",
              passed, failed, ar_fpv::testing::registry().size());
  return (failed == 0) ? 0 : 1;
}
