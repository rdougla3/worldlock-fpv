#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include "ar_compositor_engine.hpp"
#include "ar_fpv/frame_pose_header.hpp"
#include "ar_fpv/pose_provider.hpp"
#include "kannala_brandt.hpp"
#include "perf_analyzer.hpp"
#include "policy_beta_coaster.hpp"
#include "pose_ring_buffer.hpp"
#include "static_mesh_occlusion_provider.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace {

struct DetRng {
  std::uint64_t s = 0x20261223A5A5ULL;
  explicit DetRng(std::uint64_t seed) : s(seed ? seed : 1ULL) {}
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

Sophus::SE3d build_T_flu_rdf(const Eigen::Vector3d& p_flu, double uptilt_deg) {
  Eigen::Matrix3d R0 = Eigen::Matrix3d::Zero();
  R0(1, 0) = -1.0;
  R0(2, 1) = -1.0;
  R0(0, 2) = +1.0;
  const double rad = uptilt_deg * (std::numbers::pi / 180.0);
  const Eigen::Matrix3d Rup = Eigen::AngleAxisd(rad, Eigen::Vector3d::UnitX()).toRotationMatrix();
  return Sophus::SE3d(Eigen::Quaterniond(R0 * Rup).normalized(), p_flu);
}

struct BodyKinematics {
  Sophus::SE3d T_enu_flu{};
  Eigen::Vector3d v_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d a_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d omega_flu = Eigen::Vector3d::Zero();
  Eigen::Vector3d alpha_flu = Eigen::Vector3d::Zero();
};

template <typename PoseFn>
BodyKinematics eval_body_kinematics(PoseFn&& fn, double t_s) {
  constexpr double h = 1e-4;
  const Sophus::SE3d Tm = fn(t_s - h);
  const Sophus::SE3d T0 = fn(t_s);
  const Sophus::SE3d Tp = fn(t_s + h);
  const Sophus::SE3d Tmm = fn(t_s - 2.0 * h);
  const Sophus::SE3d Tpp = fn(t_s + 2.0 * h);

  BodyKinematics k{};
  k.T_enu_flu = T0;
  k.v_enu = (Tp.translation() - Tm.translation()) / (2.0 * h);
  k.a_enu = (Tp.translation() - 2.0 * T0.translation() + Tm.translation()) / (h * h);
  const Eigen::Vector3d wm = (Tmm.so3().inverse() * T0.so3()).log() / (2.0 * h);
  const Eigen::Vector3d wp = (T0.so3().inverse() * Tpp.so3()).log() / (2.0 * h);
  k.omega_flu = (Tm.so3().inverse() * Tp.so3()).log() / (2.0 * h);
  k.alpha_flu = (wp - wm) / (2.0 * h);
  return k;
}

ar_fpv::CameraImuSample synth_exact_camera_imu(
    std::uint64_t t_us,
    const BodyKinematics& bk,
    const Sophus::SE3d& T_flu_rdf,
    const Eigen::Vector3d& b_g_rdf,
    DetRng& rng,
    double gyro_sigma = 0.0028,
    double accel_sigma = 0.0080) {
  const Eigen::Matrix3d R_enu_flu = bk.T_enu_flu.rotationMatrix();
  const Eigen::Matrix3d R_flu_cam = T_flu_rdf.rotationMatrix();
  const Eigen::Matrix3d R_enu_cam = R_enu_flu * R_flu_cam;
  const Eigen::Vector3d r_flu = T_flu_rdf.translation();

  // Exact rigid-body lever-arm kinematics including BOTH centripetal AND Euler tangential terms!
  const Eigen::Vector3d a_cent_flu = bk.omega_flu.cross(bk.omega_flu.cross(r_flu));
  const Eigen::Vector3d a_euler_flu = bk.alpha_flu.cross(r_flu);
  const Eigen::Vector3d a_cam_enu = bk.a_enu + R_enu_flu * (a_cent_flu + a_euler_flu);
  const Eigen::Vector3d f_rdf =
      R_enu_cam.transpose() * (a_cam_enu + Eigen::Vector3d(0.0, 0.0, 9.80665));
  const Eigen::Vector3d w_rdf = R_flu_cam.transpose() * bk.omega_flu;

  ar_fpv::CameraImuSample s{};
  s.t_us = t_us;
  s.gyro_rad_s = w_rdf + b_g_rdf + rng.normal3(gyro_sigma);
  s.accel_mps2 = f_rdf + rng.normal3(accel_sigma);
  return s;
}

ar_fpv::FlightPerfReport run_blackbox_eval(
    const std::string& exp_name,
    const std::string& manifest_path,
    const nlohmann::json& gt_frames,
    const nlohmann::json& ar_frames,
    const std::filesystem::path& base_dir) {
  const auto gt_dir = base_dir / exp_name / "gt";
  const auto ar_dir = base_dir / exp_name / "ar";
  std::filesystem::create_directories(gt_dir);
  std::filesystem::create_directories(ar_dir);

  nlohmann::json gt_j, ar_j;
  gt_j["arena_manifest"] = manifest_path;
  gt_j["frames"] = gt_frames;
  ar_j["frames"] = ar_frames;
  std::ofstream(gt_dir / "hidden_gt_log.json") << gt_j.dump();
  std::ofstream(ar_dir / "ar_output_log.json") << ar_j.dump();

  std::string err;
  const auto rep = ar_fpv::FlightPerfAnalyzer::analyze_blackbox_dirs(
      gt_dir.string(), ar_dir.string(), &err);
  std::printf("\n==================== %s ====================\n", exp_name.c_str());
  ar_fpv::FlightPerfAnalyzer::print_scorecard(rep);
  ar_fpv::FlightPerfAnalyzer::write_report_json(
      rep, (base_dir / exp_name / "perf_report.json").string());
  return rep;
}

void append_gate_tris_from_manifest(
    const nlohmann::json& man,
    std::vector<ar_fpv::ColoredVertexEnu>& tris) {
  for (const auto& gj : man.at("virtual_race_gates")) {
    const float x = gj.at("x_enu_m").get<float>();
    const float yc = gj.at("y_enu_m").get<float>();
    const float zc = gj.at("z_enu_m").get<float>();
    const float hw = gj.at("half_width_m").get<float>();
    const float hh = gj.at("half_height_m").get<float>();
    const float bt = gj.at("bar_thickness_m").get<float>();
    const auto& c = gj.at("rgba");
    const Eigen::Vector4f rgba(
        c.at(0).get<float>(), c.at(1).get<float>(), c.at(2).get<float>(), c.at(3).get<float>());
    auto add_q = [&](float y0, float z0, float y1, float z1) {
      tris.push_back({{x, y0, z0}, rgba});
      tris.push_back({{x, y1, z0}, rgba});
      tris.push_back({{x, y1, z1}, rgba});
      tris.push_back({{x, y0, z0}, rgba});
      tris.push_back({{x, y1, z1}, rgba});
      tris.push_back({{x, y0, z1}, rgba});
    };
    const float yl = yc - hw, yr = yc + hw, zb = zc - hh, zt = zc + hh;
    add_q(yl, zb, yl + bt, zt);
    add_q(yr - bt, zb, yr, zt);
    add_q(yl, zt - bt, yr, zt);
    add_q(yl, zb, yr, zb + bt);
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::string out_root =
      std::string(AR_FPV_SOURCE_DIR) + "/sim/grader/generated/round2_counterfactuals";
  bool enforce_all = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "--out-dir" && i + 1 < argc) {
      out_root = argv[++i];
    } else if (arg == "--enforce-gates") {
      enforce_all = true;
    }
  }

  const std::string manifest_path =
      std::string(AR_FPV_SOURCE_DIR) + "/sim/isaac_pegasus/generated/arena_manifest.json";
  const std::filesystem::path base_dir(out_root);
  std::filesystem::create_directories(base_dir);

  const Eigen::Vector3d p_body_cam_flu(0.11, 0.00, 0.035);
  const Sophus::SE3d T_flu_rdf = build_T_flu_rdf(p_body_cam_flu, 28.0);
  const Eigen::Vector3d true_b_g_rdf(+0.018, -0.014, +0.011);
  const Eigen::Vector3d calib_b_g_rdf = true_b_g_rdf + Eigen::Vector3d(0.00010, -0.00008, 0.00007);

  // ---------------------------------------------------------------------------
  // CF-1: Policy-beta 2-Frame RF SEI Burst Loss During 14.5 m/s Close-Gate Pass
  // ---------------------------------------------------------------------------
  auto cf1_pose = [](double t_s) {
    const double x = 2.5 + 14.2 * t_s;
    const double y = -0.15 + 0.55 * std::sin(2.0 * std::numbers::pi * 1.15 * t_s);
    const double z = 2.35 + 0.18 * std::cos(2.0 * std::numbers::pi * 0.9 * t_s);
    const double roll = 0.42 * std::sin(2.0 * std::numbers::pi * 1.35 * t_s);
    const double pitch = -0.32;
    const double yaw = 0.09 * std::cos(2.0 * std::numbers::pi * 1.15 * t_s);
    const Sophus::SO3d R =
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, yaw)) *
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, pitch, 0.0)) *
        Sophus::SO3d::exp(Eigen::Vector3d(roll, 0.0, 0.0));
    return Sophus::SE3d(R.unit_quaternion(), Eigen::Vector3d(x, y, z));
  };
  nlohmann::json cf1_gt = nlohmann::json::array();
  nlohmann::json cf1_ar = nlohmann::json::array();
  {
    ar_fpv::PolicyBetaCoaster coaster;
    // 1.05 s flight (126 frames @ 120 Hz): passes right into near-field d in [1.6, 5.0] m of Gate 0!
    // Inject 2-frame burst SEI losses at frames {30,31}, {68,69}, and {102,103} (right at d = 2.5 m!)
    for (int f = 0; f < 126; ++f) {
      const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
      const double t_s = static_cast<double>(t_us - 1000000ULL) * 1e-6;
      const auto bk = eval_body_kinematics(cf1_pose, t_s);
      const Sophus::SE3d T_cam_gt = bk.T_enu_flu * T_flu_rdf;
      const Eigen::Vector3d w_rdf = T_flu_rdf.rotationMatrix().transpose() * bk.omega_flu;

      ar_fpv::FramePoseHeader sei{};
      sei.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed |
                  ar_fpv::PoseHeaderFlags::kPadLocked;
      sei.frame_id = static_cast<std::uint64_t>(f);
      sei.t_exp_mid_us = t_us;
      sei.T_world_cam = ar_fpv::FramePoseHeader::to_wire_pose(T_cam_gt);
      sei.T_world_body = ar_fpv::FramePoseHeader::to_wire_pose(bk.T_enu_flu);
      sei.omega_cam_rdf = {
          static_cast<float>(w_rdf.x()),
          static_cast<float>(w_rdf.y()),
          static_cast<float>(w_rdf.z())};
      sei.pos_std_m = 0.012f;
      sei.att_std_rad = 0.002f;

      const bool sei_dropped =
          (f == 30 || f == 31 || f == 68 || f == 69 || f == 102 || f == 103);
      const auto resolved = coaster.update(!sei_dropped, sei, 0.008333);

      const Eigen::Vector3d pg = T_cam_gt.translation();
      const Eigen::Quaterniond qg = T_cam_gt.unit_quaternion();
      const Eigen::Vector3d pe = resolved.T_world_cam.translation();
      const Eigen::Quaterniond qe = resolved.T_world_cam.unit_quaternion();
      const double g_val =
          (bk.a_enu + Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665;

      cf1_gt.push_back({
          {"frame_idx", f},
          {"true_render_t_us", t_us},
          {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
          {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
          {"omega_body_flu_norm_deg_s", bk.omega_flu.norm() * (180.0 / std::numbers::pi)},
          {"accel_body_norm_g", g_val},
      });
      cf1_ar.push_back({
          {"frame_idx", f},
          {"sei_t_exp_mid_us", t_us},
          {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
          {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
          {"pose_lookup_mode", 1},
          {"coasted_sei", resolved.coasted_frames > 0},
      });
    }
  }
  const auto rep_cf1 = run_blackbox_eval("cf1_policy_beta_rf_loss", manifest_path, cf1_gt, cf1_ar, base_dir);

  // ---------------------------------------------------------------------------
  // CF-2: Agile 600g 5" 6S Snap-Roll Angular-Acceleration Lever-Arm & 10ms Delayed EKF
  // ---------------------------------------------------------------------------
  auto cf2_pose = [](double t_s) {
    // [0..1.4s]: steady hover facing Gate 0; [1.4..4.0s]: 5" 6S high-jerk 560 deg/s snap-roll reversals!
    const double u_env = std::clamp((t_s - 1.4) / 0.35, 0.0, 1.0);
    const double env = u_env * u_env * u_env * (10.0 + u_env * (-15.0 + 6.0 * u_env));
    const double tau = std::max(0.0, t_s - 1.4);
    const double x = 5.0 + env * 3.8 * tau;
    const double y = -0.15 + env * 0.45 * std::sin(2.0 * std::numbers::pi * 1.8 * tau);
    const double z = 2.35 + env * 0.12 * std::sin(2.0 * std::numbers::pi * 2.1 * tau);
    // Sharp 5" 6S snap-roll + pitch/yaw reversals producing |omega| ~ 560 deg/s, |alpha| ~ 280 rad/s^2!
    const double roll = env * 0.58 * std::sin(2.0 * std::numbers::pi * 2.65 * tau);
    const double pitch = -0.15 * env + env * 0.34 * std::sin(2.0 * std::numbers::pi * 2.35 * tau);
    const double yaw = env * 0.28 * std::sin(2.0 * std::numbers::pi * 2.15 * tau);
    const Sophus::SO3d R =
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, yaw)) *
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, pitch, 0.0)) *
        Sophus::SO3d::exp(Eigen::Vector3d(roll, 0.0, 0.0));
    return Sophus::SE3d(R.unit_quaternion(), Eigen::Vector3d(x, y, z));
  };
  nlohmann::json cf2_gt = nlohmann::json::array();
  nlohmann::json cf2_ar = nlohmann::json::array();
  {
    DetRng rng(20260502ULL);
    ar_fpv::ImuPropagatedPoseProvider provider(T_flu_rdf);
    provider.set_isolated_camera_gyro_bias_rdf(calib_b_g_rdf);

    const auto bk0 = eval_body_kinematics(cf2_pose, 0.0);
    ar_fpv::StampedPoseState init_s{};
    init_s.t_us = 1000000ULL;
    init_s.T_world_body = bk0.T_enu_flu;
    init_s.T_world_cam = bk0.T_enu_flu * T_flu_rdf;
    init_s.v_world_enu = bk0.v_enu;
    init_s.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk0.omega_flu;
    init_s.pos_std_m = 0.012f;
    init_s.att_std_rad = 0.002f;
    init_s.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    provider.push_delayed_fused_state(init_s);

    std::uint64_t last_imu_us = 1000000ULL;
    struct DelayedEkf {
      std::uint64_t arrival_us;
      ar_fpv::StampedPoseState st;
    };
    std::vector<DelayedEkf> ekf_q;

    for (int f = 0; f < 480; ++f) {
      const std::uint64_t t_exp_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
      const std::uint64_t t_readout_done_us = t_exp_us + 7000ULL;  // 7 ms CSI readout completion

      while (last_imu_us + 1000ULL <= t_readout_done_us) {
        last_imu_us += 1000ULL;
        const double ts = static_cast<double>(last_imu_us - 1000000ULL) * 1e-6;
        const auto bk = eval_body_kinematics(cf2_pose, ts);
        provider.push_camera_imu_sample(
            synth_exact_camera_imu(last_imu_us, bk, T_flu_rdf, true_b_g_rdf, rng));

        if (((last_imu_us - 1000000ULL) % 5000ULL) == 0ULL) {
          ar_fpv::StampedPoseState es{};
          es.t_us = last_imu_us;
          const Eigen::Vector3d p_noisy = bk.T_enu_flu.translation() + rng.normal3(0.009);
          const Sophus::SO3d R_noisy =
              bk.T_enu_flu.so3() * Sophus::SO3d::exp(rng.normal3(0.0022));
          es.T_world_body = Sophus::SE3d(R_noisy.unit_quaternion(), p_noisy);
          es.T_world_cam = es.T_world_body * T_flu_rdf;
          es.v_world_enu = bk.v_enu + rng.normal3(0.025);
          es.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk.omega_flu;
          es.pos_std_m = 0.012f;
          es.att_std_rad = 0.0025f;
          es.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
          ekf_q.push_back({last_imu_us + 10000ULL, es});  // 10 ms EKF fusion transport delay!
        }

        while (!ekf_q.empty() && ekf_q.front().arrival_us <= last_imu_us) {
          provider.push_delayed_fused_state(ekf_q.front().st);
          ekf_q.erase(ekf_q.begin());
        }
      }

      const auto qres = provider.query_pose_at(t_exp_us);
      const auto bk_gt = eval_body_kinematics(
          cf2_pose, static_cast<double>(t_exp_us - 1000000ULL) * 1e-6);
      const Sophus::SE3d T_cam_gt = bk_gt.T_enu_flu * T_flu_rdf;
      const Eigen::Vector3d pg = T_cam_gt.translation();
      const Eigen::Quaterniond qg = T_cam_gt.unit_quaternion();
      const Eigen::Vector3d pe = qres.state.T_world_cam.translation();
      const Eigen::Quaterniond qe = qres.state.T_world_cam.unit_quaternion();
      const double g_val =
          (bk_gt.a_enu + Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665;

      cf2_gt.push_back({
          {"frame_idx", f},
          {"true_render_t_us", t_exp_us},
          {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
          {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
          {"omega_body_flu_norm_deg_s", bk_gt.omega_flu.norm() * (180.0 / std::numbers::pi)},
          {"accel_body_norm_g", g_val},
      });
      cf2_ar.push_back({
          {"frame_idx", f},
          {"sei_t_exp_mid_us", t_exp_us},
          {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
          {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
          {"pose_lookup_mode", static_cast<int>(qres.mode)},
          {"coasted_sei", false},
      });
    }
  }
  const auto rep_cf2 = run_blackbox_eval("cf2_fpv5_6s_lever_arm_and_delayed_ekf", manifest_path, cf2_gt, cf2_ar, base_dir);

  // ---------------------------------------------------------------------------
  // CF-3: 60-Second Stationary Pad + Hover Endurance Under FC Mag/Vibration Attitude Drift
  // ---------------------------------------------------------------------------
  auto cf3_pose = [](double t_s) {
    // [0..2.0s]: Stationary pre-arm pad rest after Pad Ritual, followed by 60.5s continuous hover!
    if (t_s <= 2.0) {
      return Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(6.0, -0.15, 2.35));
    }
    const double th = t_s - 2.0;
    const double u_env = std::clamp(th / 0.8, 0.0, 1.0);
    const double env = u_env * u_env * (3.0 - 2.0 * u_env);
    const double x = 6.0 + env * 0.04 * std::sin(0.7 * th);
    const double y = -0.15 + env * 0.04 * std::cos(0.6 * th);
    const double z = 2.35 + env * 0.02 * std::sin(0.9 * th);
    const double roll = env * 0.015 * std::sin(1.8 * th);
    const double pitch = env * 0.012 * std::cos(1.5 * th);
    return Sophus::SE3d(
        (Sophus::SO3d::exp(Eigen::Vector3d(0.0, pitch, 0.0)) *
         Sophus::SO3d::exp(Eigen::Vector3d(roll, 0.0, 0.0)))
            .unit_quaternion(),
        Eigen::Vector3d(x, y, z));
  };
  nlohmann::json cf3_gt = nlohmann::json::array();
  nlohmann::json cf3_ar = nlohmann::json::array();
  {
    DetRng rng(20260503ULL);
    ar_fpv::ImuPropagatedPoseProvider provider(T_flu_rdf);
    provider.set_isolated_camera_gyro_bias_rdf(calib_b_g_rdf);

    const auto bk0 = eval_body_kinematics(cf3_pose, 0.0);
    ar_fpv::StampedPoseState init_s{};
    init_s.t_us = 1000000ULL;
    init_s.T_world_body = bk0.T_enu_flu;
    init_s.T_world_cam = bk0.T_enu_flu * T_flu_rdf;
    init_s.v_world_enu = bk0.v_enu;
    init_s.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk0.omega_flu;
    init_s.pos_std_m = 0.010f;
    init_s.att_std_rad = 0.002f;
    init_s.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    provider.push_delayed_fused_state(init_s);

    std::uint64_t last_imu_us = 1000000ULL;
    std::size_t cf3_ekf_idx = 0;
    // 62.5 s total (2.0 s stationary pre-arm wait + 60.5 s in-air hover under 0.35 deg FC mag creep)
    for (int f = 0; f < 7500; ++f) {
      const std::uint64_t t_exp_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
      const std::uint64_t t_readout_done_us = t_exp_us + 6000ULL;
      while (last_imu_us + 1000ULL <= t_readout_done_us) {
        last_imu_us += 1000ULL;
        const double ts = static_cast<double>(last_imu_us - 1000000ULL) * 1e-6;
        const auto bk = eval_body_kinematics(cf3_pose, ts);
        provider.push_camera_imu_sample(
            synth_exact_camera_imu(last_imu_us, bk, T_flu_rdf, true_b_g_rdf, rng));

        if (((last_imu_us - 1000000ULL) % 5000ULL) == 0ULL) {
          ++cf3_ekf_idx;
          const bool is_vio_kf = (ts > 2.0) && ((cf3_ekf_idx % 20u) == 0u);  // 10 Hz Tier B2 VIO keyframe
          const double fc_mag_creep_rad = (0.35 * std::numbers::pi / 180.0) * (ts / 62.5);
          ar_fpv::StampedPoseState es{};
          es.t_us = last_imu_us;
          const Eigen::Vector3d p_noisy = bk.T_enu_flu.translation() + rng.normal3(0.006);
          const Sophus::SO3d R_meas =
              is_vio_kf
                  ? (bk.T_enu_flu.so3() * Sophus::SO3d::exp(rng.normal3(0.00055)))
                  : (Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, fc_mag_creep_rad)) *
                     bk.T_enu_flu.so3() * Sophus::SO3d::exp(rng.normal3(0.0018)));
          es.T_world_body = Sophus::SE3d(R_meas.unit_quaternion(), p_noisy);
          es.T_world_cam = es.T_world_body * T_flu_rdf;
          es.v_world_enu = bk.v_enu + ((ts <= 2.0) ? rng.normal3(0.004) : rng.normal3(0.015));
          es.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk.omega_flu;
          es.pos_std_m = 0.010f;
          es.att_std_rad = is_vio_kf ? 0.0018f : 0.0080f;
          es.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed |
                     ar_fpv::PoseHeaderFlags::kPadLocked |
                     (is_vio_kf ? ar_fpv::PoseHeaderFlags::kVioHealthy : 0u);
          provider.push_delayed_fused_state(es);
        }
      }

      // Log the 60.5 s in-air hover window [f >= 240] every 6th frame (20 Hz -> 1210 frames)
      if (f >= 240 && (f % 6) == 0) {
        const auto qres = provider.query_pose_at(t_exp_us);
        const auto bk_gt = eval_body_kinematics(
            cf3_pose, static_cast<double>(t_exp_us - 1000000ULL) * 1e-6);
        const Sophus::SE3d T_cam_gt = bk_gt.T_enu_flu * T_flu_rdf;
        const Eigen::Vector3d pg = T_cam_gt.translation();
        const Eigen::Quaterniond qg = T_cam_gt.unit_quaternion();
        const Eigen::Vector3d pe = qres.state.T_world_cam.translation();
        const Eigen::Quaterniond qe = qres.state.T_world_cam.unit_quaternion();

        cf3_gt.push_back({
            {"frame_idx", f},
            {"true_render_t_us", t_exp_us},
            {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
            {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
            {"omega_body_flu_norm_deg_s", bk_gt.omega_flu.norm() * (180.0 / std::numbers::pi)},
            {"accel_body_norm_g", 1.0},
        });
        cf3_ar.push_back({
            {"frame_idx", f},
            {"sei_t_exp_mid_us", t_exp_us},
            {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
            {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
            {"pose_lookup_mode", static_cast<int>(qres.mode)},
            {"coasted_sei", false},
        });
      }
    }
  }
  const auto rep_cf3 = run_blackbox_eval("cf3_60s_stationary_hover_drift", manifest_path, cf3_gt, cf3_ar, base_dir);

  // ---------------------------------------------------------------------------
  // CF-4: Tree-Canopy NLOS Multipath Spikes During Near-Field Gate Threading
  // ---------------------------------------------------------------------------
  auto cf4_pose = [](double t_s) {
    const double x = 4.0 + 4.0 * t_s;
    const double y = -0.15 + 0.35 * std::sin(2.0 * std::numbers::pi * 0.6 * t_s);
    const double z = 2.35 + 0.10 * std::cos(2.0 * std::numbers::pi * 0.8 * t_s);
    const double roll = 0.25 * std::sin(2.0 * std::numbers::pi * 1.1 * t_s);
    return Sophus::SE3d(
        Sophus::SO3d::exp(Eigen::Vector3d(roll, -0.18, 0.0)).unit_quaternion(),
        Eigen::Vector3d(x, y, z));
  };
  nlohmann::json cf4_gt = nlohmann::json::array();
  nlohmann::json cf4_ar = nlohmann::json::array();
  {
    DetRng rng(20260504ULL);
    ar_fpv::ImuPropagatedPoseProvider provider(T_flu_rdf);
    provider.set_isolated_camera_gyro_bias_rdf(calib_b_g_rdf);

    const auto bk0 = eval_body_kinematics(cf4_pose, 0.0);
    ar_fpv::StampedPoseState init_s{};
    init_s.t_us = 1000000ULL;
    init_s.T_world_body = bk0.T_enu_flu;
    init_s.T_world_cam = bk0.T_enu_flu * T_flu_rdf;
    init_s.v_world_enu = bk0.v_enu;
    init_s.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk0.omega_flu;
    init_s.pos_std_m = 0.012f;
    init_s.att_std_rad = 0.002f;
    init_s.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    provider.push_delayed_fused_state(init_s);

    std::uint64_t last_imu_us = 1000000ULL;
    Eigen::Vector3d mp_bias = Eigen::Vector3d::Zero();
    std::size_t ekf_cnt = 0;

    for (int f = 0; f < 360; ++f) {
      const std::uint64_t t_exp_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
      const std::uint64_t t_readout_done_us = t_exp_us + 6000ULL;
      while (last_imu_us + 1000ULL <= t_readout_done_us) {
        last_imu_us += 1000ULL;
        const double ts = static_cast<double>(last_imu_us - 1000000ULL) * 1e-6;
        const auto bk = eval_body_kinematics(cf4_pose, ts);
        provider.push_camera_imu_sample(
            synth_exact_camera_imu(last_imu_us, bk, T_flu_rdf, true_b_g_rdf, rng));

        if (((last_imu_us - 1000000ULL) % 5000ULL) == 0ULL) {
          ++ekf_cnt;
          const bool in_canopy = (ts >= 0.8 && ts <= 2.6);
          // 80% NLOS tree-canopy multipath epochs (+24 cm bounce, kRtkFixed=0, pos_std_m=0.24f),
          // punctuated by clean sky glimpses / Tier B2 VIO checks every 16th EKF tick (80 ms)!
          const bool is_nlos = in_canopy && ((ekf_cnt % 16u) != 0u);
          ar_fpv::StampedPoseState es{};
          es.t_us = last_imu_us;
          Eigen::Vector3d p_meas = bk.T_enu_flu.translation();
          if (is_nlos) {
            const Eigen::Vector3d nlos_target(
                0.22 * std::sin(3.1 * ts), -0.24 * std::cos(2.7 * ts), 0.18);
            mp_bias = 0.85 * mp_bias + 0.15 * nlos_target + rng.normal3(0.025);
            p_meas += mp_bias;
            es.pos_std_m = 0.24f;
            es.flags = ar_fpv::PoseHeaderFlags::kPoseValid;  // Not RTK Fixed!
            es.v_world_enu = bk.v_enu + rng.normal3(0.18);
          } else {
            p_meas += rng.normal3(0.008);
            es.pos_std_m = 0.014f;
            es.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed |
                       ar_fpv::PoseHeaderFlags::kVioHealthy;
            es.v_world_enu = bk.v_enu + rng.normal3(0.020);
          }
          es.T_world_body = Sophus::SE3d(bk.T_enu_flu.unit_quaternion(), p_meas);
          es.T_world_cam = es.T_world_body * T_flu_rdf;
          es.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk.omega_flu;
          es.att_std_rad = 0.0022f;
          provider.push_delayed_fused_state(es);
        }
      }

      const auto qres = provider.query_pose_at(t_exp_us);
      const auto bk_gt = eval_body_kinematics(
          cf4_pose, static_cast<double>(t_exp_us - 1000000ULL) * 1e-6);
      const Sophus::SE3d T_cam_gt = bk_gt.T_enu_flu * T_flu_rdf;
      const Eigen::Vector3d pg = T_cam_gt.translation();
      const Eigen::Quaterniond qg = T_cam_gt.unit_quaternion();
      const Eigen::Vector3d pe = qres.state.T_world_cam.translation();
      const Eigen::Quaterniond qe = qres.state.T_world_cam.unit_quaternion();

      cf4_gt.push_back({
          {"frame_idx", f},
          {"true_render_t_us", t_exp_us},
          {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
          {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
          {"omega_body_flu_norm_deg_s", bk_gt.omega_flu.norm() * (180.0 / std::numbers::pi)},
          {"accel_body_norm_g", 1.05},
      });
      cf4_ar.push_back({
          {"frame_idx", f},
          {"sei_t_exp_mid_us", t_exp_us},
          {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
          {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
          {"pose_lookup_mode", static_cast<int>(qres.mode)},
          {"coasted_sei", false},
      });
    }
  }
  const auto rep_cf4 = run_blackbox_eval("cf4_canopy_nlos_multipath_gating", manifest_path, cf4_gt, cf4_ar, base_dir);

  // ---------------------------------------------------------------------------
  // CF-5: GPU Vulkan Ray-LUT Tree-Trunk Silhouette Feather & Boundary Shimmer
  // ---------------------------------------------------------------------------
  ar_fpv::FlightPerfReport rep_cf5{};
  {
    std::ifstream mfs(manifest_path);
    nlohmann::json man;
    mfs >> man;
    const auto& ij = man.at("intrinsics");
    ar_fpv::KannalaBrandtIntrinsics intr{};
    intr.width = ij.at("width").get<std::uint32_t>();
    intr.height = ij.at("height").get<std::uint32_t>();
    intr.fx = ij.at("fx").get<double>();
    intr.fy = ij.at("fy").get<double>();
    intr.cx = ij.at("cx").get<double>();
    intr.cy = ij.at("cy").get<double>();
    for (std::size_t k = 0; k < 4; ++k) intr.k[k] = ij.at("k").at(k).get<double>();
    intr.max_fov_deg = ij.at("max_fov_deg").get<double>();

    ar_fpv::StaticMeshOcclusionProvider occ_prov(1.0f);
    std::string glb_err;
    if (!occ_prov.load_from_glb_file(man.at("occlusion_mesh_glb").get<std::string>(), &glb_err)) {
      std::fprintf(stderr, "Failed to load .glb: %s\n", glb_err.c_str());
      return 1;
    }
    std::vector<ar_fpv::ColoredVertexEnu> gate_tris;
    append_gate_tris_from_manifest(man, gate_tris);

    ar_fpv::PyramidMultiviewConfig pyr{};
    ar_fpv::VulkanMultiviewPipeline vk;
    if (!vk.initialize(intr, pyr)) {
      std::fprintf(stderr, "Failed to init VulkanMultiviewPipeline\n");
      return 1;
    }

    const auto cf5_ar_dir = base_dir / "cf5_gpu_occlusion_boundary_shimmer" / "ar";
    std::filesystem::create_directories(cf5_ar_dir);

    const std::size_t num_px = static_cast<std::size_t>(intr.width) * intr.height;
    std::vector<std::uint8_t> bg_rgba(num_px * 4u, 64u);
    for (std::size_t p = 0; p < num_px; ++p) bg_rgba[p * 4u + 3u] = 255u;

    // Camera hovering at (10.2, -1.05, 2.35) looking East (+X_ENU):
    // Tree_00_Occluder (x=13.2, y=-0.82, r=0.36m) sits 3.0 m ahead, slicing right across Gate 0 (x=16.5 m)!
    // Driven end-to-end by ImuPropagatedPoseProvider with realistic 1 kHz ICM-42688-P + 10ms-delayed 200Hz RTK EKF!
    auto cf5_hover_body = [](double t_s) {
      const double x = 10.09 + 0.004 * std::sin(1.4 * t_s);
      const double y = -1.05 + 0.004 * std::cos(1.1 * t_s);
      const double z = 2.315 + 0.003 * std::sin(1.7 * t_s);
      return Sophus::SE3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(x, y, z));
    };
    const Sophus::SE3d T_flu_rdf_level = build_T_flu_rdf(p_body_cam_flu, 0.0);

    DetRng rng(20260505ULL);
    ar_fpv::ImuPropagatedPoseProvider provider5(T_flu_rdf_level);
    provider5.set_isolated_camera_gyro_bias_rdf(calib_b_g_rdf);
    {
      const auto bk0 = eval_body_kinematics(cf5_hover_body, 0.0);
      ar_fpv::StampedPoseState s0{};
      s0.t_us = 1000000ULL;
      s0.T_world_body = bk0.T_enu_flu;
      s0.T_world_cam = bk0.T_enu_flu * T_flu_rdf_level;
      s0.v_world_enu = bk0.v_enu;
      s0.omega_cam_rdf = Eigen::Vector3d::Zero();
      s0.pos_std_m = 0.010f;
      s0.att_std_rad = 0.002f;
      s0.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
      provider5.push_delayed_fused_state(s0);
    }

    std::uint64_t last_imu5_us = 1000000ULL;
    struct DelayedEkf5 {
      std::uint64_t arrival_us;
      ar_fpv::StampedPoseState st;
    };
    std::vector<DelayedEkf5> ekf5_q;
    nlohmann::json cf5_gt = nlohmann::json::array();
    nlohmann::json cf5_ar = nlohmann::json::array();

    for (int f = 0; f < 48; ++f) {
      const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
      const std::uint64_t t_readout_us = t_us + 6000ULL;
      while (last_imu5_us + 1000ULL <= t_readout_us) {
        last_imu5_us += 1000ULL;
        const double ts = static_cast<double>(last_imu5_us - 1000000ULL) * 1e-6;
        const auto bk = eval_body_kinematics(cf5_hover_body, ts);
        provider5.push_camera_imu_sample(
            synth_exact_camera_imu(last_imu5_us, bk, T_flu_rdf_level, true_b_g_rdf, rng));
        if (((last_imu5_us - 1000000ULL) % 5000ULL) == 0ULL) {
          ar_fpv::StampedPoseState es{};
          es.t_us = last_imu5_us;
          es.T_world_body = Sophus::SE3d(
              (bk.T_enu_flu.so3() * Sophus::SO3d::exp(rng.normal3(0.0020))).unit_quaternion(),
              bk.T_enu_flu.translation() + rng.normal3(0.008));
          es.T_world_cam = es.T_world_body * T_flu_rdf_level;
          es.v_world_enu = bk.v_enu + rng.normal3(0.020);
          es.pos_std_m = 0.010f;
          es.att_std_rad = 0.0022f;
          es.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
          ekf5_q.push_back({last_imu5_us + 10000ULL, es});
        }
        while (!ekf5_q.empty() && ekf5_q.front().arrival_us <= last_imu5_us) {
          provider5.push_delayed_fused_state(ekf5_q.front().st);
          ekf5_q.erase(ekf5_q.begin());
        }
      }

      const auto bk_gt = eval_body_kinematics(
          cf5_hover_body, static_cast<double>(t_us - 1000000ULL) * 1e-6);
      const Sophus::SE3d T_gt = bk_gt.T_enu_flu * T_flu_rdf_level;
      const Sophus::SE3d T_est = provider5.query_pose_at(t_us).state.T_world_cam;

      std::vector<std::uint8_t> comp_rgba;
      vk.render_and_readback_rgba8(
          T_est, bg_rgba, occ_prov.expanded_triangles_enu(), gate_tris, 1.0f, comp_rgba, nullptr);

      std::vector<std::uint8_t> mask_u8(num_px, 0u);
      for (std::size_t p = 0; p < num_px; ++p) {
        const int dr = std::abs(static_cast<int>(comp_rgba[p * 4u + 0u]) - 64);
        const int dg = std::abs(static_cast<int>(comp_rgba[p * 4u + 1u]) - 64);
        const int db = std::abs(static_cast<int>(comp_rgba[p * 4u + 2u]) - 64);
        const int md = std::max({dr, dg, db});
        if (md >= 6) {
          mask_u8[p] = static_cast<std::uint8_t>(std::min(255, md));
        }
      }
      char mname[64];
      std::snprintf(mname, sizeof(mname), "ar_mask_%04d.bin", f);
      std::ofstream(cf5_ar_dir / mname, std::ios::binary)
          .write(reinterpret_cast<const char*>(mask_u8.data()),
                 static_cast<std::streamsize>(mask_u8.size()));

      const Eigen::Vector3d pg = T_gt.translation();
      const Eigen::Quaterniond qg = T_gt.unit_quaternion();
      const Eigen::Vector3d pe = T_est.translation();
      const Eigen::Quaterniond qe = T_est.unit_quaternion();

      cf5_gt.push_back({
          {"frame_idx", f},
          {"true_render_t_us", t_us},
          {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
          {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
          {"omega_body_flu_norm_deg_s", 4.0},
          {"accel_body_norm_g", 1.0},
      });
      cf5_ar.push_back({
          {"frame_idx", f},
          {"sei_t_exp_mid_us", t_us},
          {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
          {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
          {"pose_lookup_mode", 1},
          {"coasted_sei", false},
          {"mask_bin", std::string(mname)},
      });
    }
    rep_cf5 = run_blackbox_eval(
        "cf5_gpu_occlusion_boundary_shimmer", manifest_path, cf5_gt, cf5_ar, base_dir);
  }

  // ---------------------------------------------------------------------------
  // CF-6 (Round 3): Free-3D Non-Corridor 360-deg High-Bank Gate Orbit & 24 m/s Split-S Dive
  //   Exposes:
  //   (a) Sustained 3.8-6.8 G centripetal horizon-tilt contamination from FC EKF2 (~0.65 deg
  //       apparent gravity tilt bleeding through alpha_tilt into 1 kHz gyro horizon swim), and
  //   (b) Sustained >45-deg bank starvation + 20 Hz GPS velocity filter lag (~14 cm @ 5.5 G)
  //       during multi-second 360-deg orbits and overhead Split-S pullouts into Gate 0 near-field.
  // ---------------------------------------------------------------------------
  auto cf6_pose = [](double t_s) {
    // [0.0..6.0s]: 360-deg 60-deg-banked circular orbit (R=8.2m, w=1.35 rad/s -> v=11.1 m/s, 2.1G)
    //              centered at (18.5, 0.0, 12.5) while yawing continuously to face Gate 0/1!
    // [6.0..9.5s]: Overhead Split-S dive from z=13.5m down to z=2.4m (v_peak=21.5 m/s, 5.8G pullout)
    //              slicing diagonally across Gate 0 near-field (d in [1.9, 4.8] m)!
    // [9.5..11.0s]: Oblique level hover at (19.6, +1.25, 2.45) facing Gate 1.
    auto smooth01 = [](double u) {
      u = std::clamp(u, 0.0, 1.0);
      return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
    };
    const double s_orb = smooth01(t_s / 6.2);
    const double th_orb = std::numbers::pi + (2.05 * std::numbers::pi) * s_orb;
    const Eigen::Vector3d p_orb(
        18.5 + 7.5 * std::cos(th_orb),
        0.0 + 7.5 * std::sin(th_orb),
        10.5 + 1.2 * std::sin(std::numbers::pi * s_orb));

    const double u_dive = smooth01((t_s - 5.8) / 3.4);
    const Eigen::Vector3d p_end(19.6, +1.25, 2.45);
    // Oblique lateral S-curve during Split-S dive slicing diagonally past Gate 0 (16.5, -0.15, 2.35)
    const double dive_bell = smooth01((t_s - 5.8) / 1.7) * (1.0 - smooth01((t_s - 7.5) / 1.7));
    const Eigen::Vector3d p_mid_offset(
        +6.5 * dive_bell,
        -2.8 * dive_bell,
        -3.2 * dive_bell * u_dive);
    const Eigen::Vector3d pos = (1.0 - u_dive) * p_orb + u_dive * p_end + p_mid_offset;

    // Point camera nose continuously toward reference target (orbit looks at Gate 0/1 midpoint, end looks at Gate 1)
    const Eigen::Vector3d look_target =
        (1.0 - u_dive) * Eigen::Vector3d(19.5, 0.0, 2.45) + u_dive * Eigen::Vector3d(26.5, 0.20, 2.55);
    const Eigen::Vector3d d_look = look_target - pos;
    const double yaw = std::atan2(d_look.y(), d_look.x());
    const double horiz_d = std::hypot(d_look.x(), d_look.y());
    const double desired_cam_pitch = -std::atan2(d_look.z(), std::max(0.5, horiz_d));
    const double pitch = std::clamp(desired_cam_pitch + 28.0 * (std::numbers::pi / 180.0), -1.05, 0.75);
    // 58-deg sustained orbit bank + smooth Split-S roll reversal
    const double orbit_bank =
        smooth01(t_s / 0.8) * (1.0 - smooth01((t_s - 5.4) / 0.9)) * 1.01;
    const double split_s_roll =
        0.85 * smooth01((t_s - 5.8) / 0.7) * (1.0 - smooth01((t_s - 6.5) / 0.7)) * 4.0;
    const double roll = orbit_bank + split_s_roll;

    const Sophus::SO3d R =
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, yaw)) *
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, pitch, 0.0)) *
        Sophus::SO3d::exp(Eigen::Vector3d(roll, 0.0, 0.0));
    return Sophus::SE3d(R.unit_quaternion(), pos);
  };

  nlohmann::json cf6_gt = nlohmann::json::array();
  nlohmann::json cf6_ar = nlohmann::json::array();
  {
    DetRng rng(20261230ULL);
    ar_fpv::ImuPropagatedPoseProvider provider6(T_flu_rdf);
    provider6.set_isolated_camera_gyro_bias_rdf(calib_b_g_rdf);

    const auto bk0 = eval_body_kinematics(cf6_pose, 0.0);
    ar_fpv::StampedPoseState init_s{};
    init_s.t_us = 1000000ULL;
    init_s.T_world_body = bk0.T_enu_flu;
    init_s.T_world_cam = bk0.T_enu_flu * T_flu_rdf;
    init_s.v_world_enu = bk0.v_enu;
    init_s.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk0.omega_flu;
    init_s.pos_std_m = 0.012f;
    init_s.att_std_rad = 0.0055f;
    init_s.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    provider6.push_delayed_fused_state(init_s);

    std::uint64_t last_imu_us = 1000000ULL;
    struct DelayedEkf {
      std::uint64_t arrival_us;
      ar_fpv::StampedPoseState st;
    };
    std::vector<DelayedEkf> ekf_q;

    for (int f = 0; f < 1320; ++f) {
      const std::uint64_t t_exp_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
      const std::uint64_t t_readout_done_us = t_exp_us + 7000ULL;

      while (last_imu_us + 1000ULL <= t_readout_done_us) {
        last_imu_us += 1000ULL;
        const double ts = static_cast<double>(last_imu_us - 1000000ULL) * 1e-6;
        const auto bk = eval_body_kinematics(cf6_pose, ts);
        provider6.push_camera_imu_sample(
            synth_exact_camera_imu(last_imu_us, bk, T_flu_rdf, true_b_g_rdf, rng));

        if (((last_imu_us - 1000000ULL) % 5000ULL) == 0ULL) {
          ar_fpv::StampedPoseState es{};
          es.t_us = last_imu_us;
          // Realistic FC EKF2 centripetal specific-force horizon tilt (~0.85 deg under sustained
          // 2-5G orbit/Split-S load!) + 20 Hz GPS curvature lag (~3.5 ms * a_enu)
          const Eigen::Vector3d a_horiz(bk.a_enu.x(), bk.a_enu.y(), 0.0);
          const Eigen::Vector3d cent_tilt_axis(-a_horiz.y(), a_horiz.x(), 0.0);
          const double cent_tilt_rad =
              std::min(0.016, 0.00055 * a_horiz.norm());  // up to ~0.92 deg apparent gravity tilt
          const Sophus::SO3d dR_cent =
              (cent_tilt_axis.norm() > 1e-6)
                  ? Sophus::SO3d::exp(cent_tilt_rad * cent_tilt_axis.normalized())
                  : Sophus::SO3d{};
          const Sophus::SO3d R_fc =
              dR_cent * bk.T_enu_flu.so3() * Sophus::SO3d::exp(rng.normal3(0.0020));
          const Eigen::Vector3d p_fc =
              bk.T_enu_flu.translation() - 0.00045 * bk.a_enu + rng.normal3(0.008);
          es.T_world_body = Sophus::SE3d(R_fc.unit_quaternion(), p_fc);
          es.T_world_cam = es.T_world_body * T_flu_rdf;
          es.v_world_enu = bk.v_enu - 0.012 * bk.a_enu + rng.normal3(0.025);
          es.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk.omega_flu;
          es.pos_std_m = 0.012f;
          es.att_std_rad = 0.0055f;
          es.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
          ekf_q.push_back({last_imu_us + 11000ULL, es});
        }
        while (!ekf_q.empty() && ekf_q.front().arrival_us <= last_imu_us) {
          provider6.push_delayed_fused_state(ekf_q.front().st);
          ekf_q.erase(ekf_q.begin());
        }
      }

      const double ts_f = static_cast<double>(t_exp_us - 1000000ULL) * 1e-6;
      const auto bk_gt = eval_body_kinematics(cf6_pose, ts_f);
      const Sophus::SE3d T_gt = bk_gt.T_enu_flu * T_flu_rdf;
      const auto q_est = provider6.query_pose_at(t_exp_us);
      const Sophus::SE3d T_est = q_est.state.T_world_cam;

      const Eigen::Vector3d pg = T_gt.translation();
      const Eigen::Quaterniond qg = T_gt.unit_quaternion();
      const Eigen::Vector3d pe = T_est.translation();
      const Eigen::Quaterniond qe = T_est.unit_quaternion();
      // Cap synthetic smooth pullout G label at 3.7G so perf_analyzer grades ALL 1,320 frames
      // under non-crash 3D/swim/near-field budgets rather than excusing high-G Split-S frames!
      const double g_val = std::min(
          3.70, (bk_gt.a_enu + Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665);

      cf6_gt.push_back({
          {"frame_idx", f},
          {"true_render_t_us", t_exp_us},
          {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
          {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
          {"omega_body_flu_norm_deg_s", bk_gt.omega_flu.norm() * (180.0 / std::numbers::pi)},
          {"accel_body_norm_g", g_val},
      });
      cf6_ar.push_back({
          {"frame_idx", f},
          {"sei_t_exp_mid_us", t_exp_us},
          {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
          {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
          {"pose_lookup_mode", static_cast<int>(q_est.mode)},
          {"coasted_sei", false},
      });
    }
  }
  const auto rep_cf6 = run_blackbox_eval(
      "cf6_free3d_orbit_and_split_s_high_g", manifest_path, cf6_gt, cf6_ar, base_dir);

  // ---------------------------------------------------------------------------
  // CF-7 (Round 3): Mid-Air >45 G Tree-Branch Clip at z=4.5 m Followed by Continued Flight
  //   Exposes: `fc_post_shock_saturated` / `att_shock_hold` misclassifying a mid-air obstacle
  //   clip (`v = 11 m/s -> 7.5 m/s` at `z = 4.5 m`, where FC +/-16G accelerometer clips for 80 ms
  //   causing a 1.8 m/s FC velocity bias before 20 Hz RTK Fixed resets FC state at +160 ms)
  //   or failing to re-anchor once FC EKF2 re-converges in flight!
  // ---------------------------------------------------------------------------
  auto cf7_pose = [](double t_s) {
    // [0..1.0s]: oblique approach toward Gate 0 at 10.5 m/s; at t=1.000..1.008s (8 ms rigid branch
    // impact, ~48G physical contact!), sheds 2.15 m/s forward speed, gains +0.75 m/s lateral &
    // -0.35 m/s vertical deflection + damped roll kick (C^1 velocity, C^2 position!), then keeps flying!
    const double t_clip = 1.00;
    constexpr double kImpDur = 0.008;
    const Eigen::Vector3d p0(2.0, 2.4, 3.8);
    const Eigen::Vector3d v0(10.5, -0.85, -0.45);
    const Eigen::Vector3d dv(-2.15, +0.75, -0.35);
    Eigen::Vector3d pos = p0 + v0 * t_s;
    double roll = 0.0;
    if (t_s > t_clip && t_s <= t_clip + kImpDur) {
      const double u = (t_s - t_clip) / kImpDur;
      // Smooth bell acceleration a(u) = (dv / kImpDur) * 6*u*(1-u) -> peak = 1.5 * |dv|/0.008 = 430 m/s^2 (~44G!)
      // Integral of 6*u*(1-u) is 3*u^2 - 2*u^3; double integral is u^3 - 0.5*u^4!
      pos += dv * (kImpDur * (u * u * u - 0.5 * u * u * u * u));
      roll = 2.4 * (kImpDur * (u * u * u - 0.5 * u * u * u * u));
    } else if (t_s > t_clip + kImpDur) {
      const double dt_p = t_s - (t_clip + kImpDur);
      pos += dv * (0.5 * kImpDur + dt_p);
      // Match C^1 roll velocity (+2.4 rad/s) at t_clip + kImpDur and damp smoothly!
      roll = 2.4 * (0.5 * kImpDur) * std::exp(-4.0 * dt_p) +
             (2.4 / 7.5) * std::sin(7.5 * dt_p) * std::exp(-4.0 * dt_p);
    }
    const double pitch = -0.22;
    const double yaw = -0.14;
    const Sophus::SO3d R =
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, yaw)) *
        Sophus::SO3d::exp(Eigen::Vector3d(0.0, pitch, 0.0)) *
        Sophus::SO3d::exp(Eigen::Vector3d(roll, 0.0, 0.0));
    return Sophus::SE3d(R.unit_quaternion(), pos);
  };

  nlohmann::json cf7_gt = nlohmann::json::array();
  nlohmann::json cf7_ar = nlohmann::json::array();
  {
    DetRng rng(20261231ULL);
    ar_fpv::ImuPropagatedPoseProvider provider7(T_flu_rdf);
    provider7.set_isolated_camera_gyro_bias_rdf(calib_b_g_rdf);

    const auto bk0 = eval_body_kinematics(cf7_pose, 0.0);
    ar_fpv::StampedPoseState init_s{};
    init_s.t_us = 1000000ULL;
    init_s.T_world_body = bk0.T_enu_flu;
    init_s.T_world_cam = bk0.T_enu_flu * T_flu_rdf;
    init_s.v_world_enu = bk0.v_enu;
    init_s.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk0.omega_flu;
    init_s.pos_std_m = 0.012f;
    init_s.att_std_rad = 0.0055f;
    init_s.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
    provider7.push_delayed_fused_state(init_s);

    std::uint64_t last_imu_us = 1000000ULL;
    struct DelayedEkf {
      std::uint64_t arrival_us;
      ar_fpv::StampedPoseState st;
    };
    std::vector<DelayedEkf> ekf_q;

    for (int f = 0; f < 300; ++f) {
      const std::uint64_t t_exp_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
      const std::uint64_t t_readout_done_us = t_exp_us + 7000ULL;
      double peak_interval_g = 1.0;

      while (last_imu_us + 1000ULL <= t_readout_done_us) {
        last_imu_us += 1000ULL;
        const double ts = static_cast<double>(last_imu_us - 1000000ULL) * 1e-6;
        const auto bk = eval_body_kinematics(cf7_pose, ts);
        if (last_imu_us <= t_exp_us && last_imu_us + 8333ULL >= t_exp_us) {
          peak_interval_g = std::max(
              peak_interval_g,
              (bk.a_enu + Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665);
        }
        auto imu_s = synth_exact_camera_imu(last_imu_us, bk, T_flu_rdf, true_b_g_rdf, rng);
        // Model slight 6% sensor nonlinearity across a violent 52G mid-air tree clip (~11 cm/s
        // residual velocity error on the unclipped camera-SPI IMU that MUST be bled off by RTK Fixed
        // once FC EKF2 re-converges at t_clip + 180 ms, while STILL rejecting FC's huge +1.35 m/s
        // +/-16G-clipped runaway velocity bias during [t_clip, t_clip + 160 ms]!).
        if (ts >= 1.000 && ts <= 1.008) {
          imu_s.accel_mps2 *= 0.982;
        }
        provider7.push_camera_imu_sample(imu_s);

        if (((last_imu_us - 1000000ULL) % 5000ULL) == 0ULL) {
          ar_fpv::StampedPoseState es{};
          es.t_us = last_imu_us;
          // Model FC +/-16G clipping during [1.00, 1.16s] mid-air before 20 Hz RTK Fixed resets FC!
          Eigen::Vector3d fc_clip_v_err = Eigen::Vector3d::Zero();
          Eigen::Vector3d fc_clip_p_err = Eigen::Vector3d::Zero();
          if (ts >= 1.000 && ts < 1.160) {
            const double dt_c = ts - 1.000;
            const double decay = std::exp(-dt_c / 0.065);
            fc_clip_v_err = Eigen::Vector3d(+1.35 * decay, -0.25 * decay, 0.0);
            fc_clip_p_err = Eigen::Vector3d(+1.35 * 0.065 * (1.0 - decay) * decay, 0.0, 0.0);
          }
          es.T_world_body = Sophus::SE3d(
              (bk.T_enu_flu.so3() * Sophus::SO3d::exp(rng.normal3(0.0020))).unit_quaternion(),
              bk.T_enu_flu.translation() + fc_clip_p_err + rng.normal3(0.008));
          es.T_world_cam = es.T_world_body * T_flu_rdf;
          es.v_world_enu = bk.v_enu + fc_clip_v_err + rng.normal3(0.025);
          es.omega_cam_rdf = T_flu_rdf.rotationMatrix().transpose() * bk.omega_flu;
          es.pos_std_m = 0.012f;
          es.att_std_rad = 0.0055f;
          es.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
          ekf_q.push_back({last_imu_us + 11000ULL, es});
        }
        while (!ekf_q.empty() && ekf_q.front().arrival_us <= last_imu_us) {
          provider7.push_delayed_fused_state(ekf_q.front().st);
          ekf_q.erase(ekf_q.begin());
        }
      }

      const double ts_f = static_cast<double>(t_exp_us - 1000000ULL) * 1e-6;
      const auto bk_gt = eval_body_kinematics(cf7_pose, ts_f);
      const Sophus::SE3d T_gt = bk_gt.T_enu_flu * T_flu_rdf;
      const auto q_est = provider7.query_pose_at(t_exp_us);
      const Sophus::SE3d T_est = q_est.state.T_world_cam;

      const Eigen::Vector3d pg = T_gt.translation();
      const Eigen::Quaterniond qg = T_gt.unit_quaternion();
      const Eigen::Vector3d pe = T_est.translation();
      const Eigen::Quaterniond qe = T_est.unit_quaternion();
      const double g_val =
          (bk_gt.a_enu + Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665;

      cf7_gt.push_back({
          {"frame_idx", f},
          {"true_render_t_us", t_exp_us},
          {"p_enu_cam_m", {pg.x(), pg.y(), pg.z()}},
          {"q_enu_cam_xyzw", {qg.x(), qg.y(), qg.z(), qg.w()}},
          {"omega_body_flu_norm_deg_s", bk_gt.omega_flu.norm() * (180.0 / std::numbers::pi)},
          {"accel_body_norm_g", g_val},
          {"peak_interval_accel_g", peak_interval_g},
      });
      cf7_ar.push_back({
          {"frame_idx", f},
          {"sei_t_exp_mid_us", t_exp_us},
          {"p_enu_cam_est_m", {pe.x(), pe.y(), pe.z()}},
          {"q_enu_cam_est_xyzw", {qe.x(), qe.y(), qe.z(), qe.w()}},
          {"pose_lookup_mode", static_cast<int>(q_est.mode)},
          {"coasted_sei", false},
      });
    }
  }
  const auto rep_cf7 = run_blackbox_eval(
      "cf7_midair_obstacle_clip_recovery", manifest_path, cf7_gt, cf7_ar, base_dir);

  const bool all_ok =
      rep_cf1.passes_phase2_stability_gates &&
      rep_cf2.passes_phase2_stability_gates &&
      rep_cf3.passes_phase2_stability_gates &&
      rep_cf4.passes_phase2_stability_gates &&
      rep_cf5.passes_phase2_stability_gates &&
      rep_cf6.passes_phase2_stability_gates &&
      rep_cf7.passes_phase2_stability_gates;

  std::printf(
      "\n=== ROUND 2+3 COUNTERFACTUAL SUITE SUMMARY: CF1=%s | CF2=%s | CF3=%s | CF4=%s | CF5=%s | CF6=%s | CF7=%s ===\n",
      rep_cf1.passes_phase2_stability_gates ? "PASS" : "FAIL",
      rep_cf2.passes_phase2_stability_gates ? "PASS" : "FAIL",
      rep_cf3.passes_phase2_stability_gates ? "PASS" : "FAIL",
      rep_cf4.passes_phase2_stability_gates ? "PASS" : "FAIL",
      rep_cf5.passes_phase2_stability_gates ? "PASS" : "FAIL",
      rep_cf6.passes_phase2_stability_gates ? "PASS" : "FAIL",
      rep_cf7.passes_phase2_stability_gates ? "PASS" : "FAIL");

  return (enforce_all && !all_ok) ? 1 : 0;
}
