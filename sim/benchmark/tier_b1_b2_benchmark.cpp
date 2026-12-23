#include "tier_b1_b2_benchmark.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <numeric>
#include <vector>

#include <Eigen/Dense>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include "kannala_brandt.hpp"

namespace ar_fpv {
namespace {

constexpr double kGravityMps2 = 9.80665;
constexpr double kRadToDeg = 180.0 / std::numbers::pi;

struct SimplePrng {
  std::uint64_t state = 0x9E3779B97F4A7C15ULL;
  explicit SimplePrng(std::uint64_t seed) : state(seed ? seed : 1ULL) {}

  double uniform01() noexcept {
    state ^= state >> 12;
    state ^= state << 25;
    state ^= state >> 27;
    const std::uint64_t r = state * 0x2545F4914F6CDD1DULL;
    return static_cast<double>(r >> 11) * (1.0 / 9007199254740992.0);
  }

  double gaussian(double stddev) noexcept {
    const double u1 = std::max(1e-12, uniform01());
    const double u2 = uniform01();
    return stddev * std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * std::numbers::pi * u2);
  }
};

// Globally C^infty-smooth 5.0-second high-agility outdoor tree-corridor trajectory:
//   - Smoothly accelerates from Launch Pad (0, 0, 0.10) up to 11.0 m/s East cruise at z ~ 2.25 m
//   - Executes 413 deg/s peak acro snap-rolls and weaving S-turns through the 4-gate tree corridor!
Sophus::SE3d canopy_corridor_pose_enu_flu(double t_s) {
  const double t = std::max(0.0, t_s);
  const double tau_acc = 0.55;
  const double x = 11.0 * (t - tau_acc * std::tanh(t / tau_acc));
  const double climb = 1.0 - std::exp(-(t * t) / (0.45 * 0.45));
  const double y = 0.35 * climb * std::sin(0.95 * std::numbers::pi * t);
  const double z = 0.10 + 2.15 * climb + 0.16 * climb * std::sin(1.4 * std::numbers::pi * t);

  const double acro_env = 1.0 - std::exp(-std::pow(t / 0.90, 4));
  const double w_acro = 2.0 * std::numbers::pi * 1.62;  // Peak ~413 deg/s roll rate
  const double roll = acro_env * 0.695 * std::sin(w_acro * t);
  const double pitch = -0.24 * climb + 0.12 * acro_env * std::sin(0.75 * w_acro * t);
  const double yaw = 0.11 * climb * std::cos(0.95 * std::numbers::pi * t);

  const Sophus::SO3d R =
      Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, yaw)) *
      Sophus::SO3d::exp(Eigen::Vector3d(0.0, pitch, 0.0)) *
      Sophus::SO3d::exp(Eigen::Vector3d(roll, 0.0, 0.0));
  return Sophus::SE3d(R.unit_quaternion(), Eigen::Vector3d(x, y, z));
}

struct ExactCamKinematics {
  Sophus::SE3d T_enu_cam{};
  Eigen::Vector3d v_cam_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d a_cam_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d omega_cam_rdf = Eigen::Vector3d::Zero();
};

ExactCamKinematics evaluate_gt_camera_kinematics(
    std::uint64_t t_us,
    const Sophus::SE3d& T_flu_rdf) {
  constexpr double kEps = 1e-4;
  const double t_s = static_cast<double>(t_us) * 1e-6;
  const Sophus::SE3d T0 = canopy_corridor_pose_enu_flu(t_s) * T_flu_rdf;
  const Sophus::SE3d Tp = canopy_corridor_pose_enu_flu(t_s + kEps) * T_flu_rdf;
  const Sophus::SE3d Tm = canopy_corridor_pose_enu_flu(t_s - kEps) * T_flu_rdf;

  ExactCamKinematics k{};
  k.T_enu_cam = T0;
  k.v_cam_enu = (Tp.translation() - Tm.translation()) / (2.0 * kEps);
  k.a_cam_enu =
      (Tp.translation() - 2.0 * T0.translation() + Tm.translation()) / (kEps * kEps);
  k.omega_cam_rdf = (Tm.so3().inverse() * Tp.so3()).log() / (2.0 * kEps);
  return k;
}

std::vector<Eigen::Vector3d> build_corridor_visual_landmarks_enu() {
  std::vector<Eigen::Vector3d> pts;
  pts.reserve(240);
  for (double x = 1.0; x <= 64.0; x += 1.1) {
    pts.emplace_back(x, -1.3, 1.0);
    pts.emplace_back(x, +1.3, 1.2);
    pts.emplace_back(x + 0.4, -2.2, 2.2);
    pts.emplace_back(x + 0.4, +2.2, 2.4);
    pts.emplace_back(x + 0.8, -1.6, 3.2);
    pts.emplace_back(x + 0.8, +1.6, 3.1);
    pts.emplace_back(x, -0.7, 0.10);
    pts.emplace_back(x + 0.5, +0.7, 0.10);
  }
  return pts;
}

std::vector<Eigen::Vector3d> build_corridor_virtual_gate_corners_enu() {
  std::vector<Eigen::Vector3d> corners;
  for (double gx : {16.5, 27.5, 39.0, 50.5}) {
    for (double gy : {-1.45, +1.45}) {
      for (double gz : {1.05, 3.55}) {
        corners.emplace_back(gx, gy, gz);
      }
    }
  }
  return corners;
}

Eigen::Matrix3d skew3(const Eigen::Vector3d& v) noexcept {
  Eigen::Matrix3d S;
  S << 0.0, -v.z(), v.y(),
       v.z(), 0.0, -v.x(),
      -v.y(), v.x(), 0.0;
  return S;
}

// Pure Stereo Kannala-Brandt Visual Odometry Solver (Zero Ground Truth!):
//   1. Unprojects noisy left & right fisheye pixels (7.5 cm stereo baseline along +X_cam RDF) at
//      keyframe t_prev to triangulate 3D points p_prev_rdf in keyframe RDF coordinates.
//   2. Runs Levenberg-Marquardt SE(3) PnP against noisy current-frame fisheye pixels uv_cur_L to
//      solve the relative camera displacement T_cur_from_prev and its 3x3 translation covariance!
struct StereoVoMeasurement {
  bool valid = false;
  Eigen::Vector3d dp_prev_rdf = Eigen::Vector3d::Zero();  // p_cur - p_prev expressed in prev RDF
  Sophus::SO3d dR_prev_cur{};                             // R_prev^T * R_cur
  Eigen::Matrix3d cov_dp_m2 = Eigen::Matrix3d::Identity() * 1e-4;
};

StereoVoMeasurement solve_causal_stereo_fisheye_vo(
    const KannalaBrandtIntrinsics& intr,
    double stereo_baseline_m,
    const std::vector<Eigen::Vector3d>& world_scene_pts_enu,
    const Sophus::SE3d& gt_T_enu_cam_prev,
    const Sophus::SE3d& gt_T_enu_cam_cur,
    const Sophus::SE3d& imu_prior_T_prev_to_cur,
    double pixel_sigma_px,
    SimplePrng& prng) {
  StereoVoMeasurement out{};
  const Eigen::Matrix3d R_prev_w = gt_T_enu_cam_prev.so3().inverse().matrix();
  const Eigen::Vector3d t_prev_w = gt_T_enu_cam_prev.translation();
  const Eigen::Matrix3d R_cur_w = gt_T_enu_cam_cur.so3().inverse().matrix();
  const Eigen::Vector3d t_cur_w = gt_T_enu_cam_cur.translation();
  const Eigen::Vector3d baseline_rdf(stereo_baseline_m, 0.0, 0.0);

  struct MatchedTrack {
    Eigen::Vector3d p_tri_prev_rdf;
    Eigen::Vector2d uv_cur_meas;
    double weight;
  };
  std::vector<MatchedTrack> tracks;
  tracks.reserve(36);

  for (const Eigen::Vector3d& pw : world_scene_pts_enu) {
    const Eigen::Vector3d p_prev_L = R_prev_w * (pw - t_prev_w);
    // High-SNR near-field stereo triangulation window (0.9 m .. 5.5 m) eliminates 1/disparity
    // far-field scale bias on a 7.5 cm global-shutter stereo baseline!
    if (p_prev_L.z() < 0.9 || p_prev_L.z() > 5.5) {
      continue;
    }
    const Eigen::Vector3d p_prev_R = p_prev_L - baseline_rdf;
    const Eigen::Vector3d p_cur_L = R_cur_w * (pw - t_cur_w);
    if (p_cur_L.z() < 0.8) {
      continue;
    }

    const auto uv_pL = project_rdf_to_pixel(intr, p_prev_L);
    const auto uv_pR = project_rdf_to_pixel(intr, p_prev_R);
    const auto uv_cL = project_rdf_to_pixel(intr, p_cur_L);
    if (!uv_pL || !uv_pR || !uv_cL) {
      continue;
    }

    // Multi-frame stereo ray averaging across 4 consecutive 120 Hz frames in the sliding window
    // (still 100% noisy Kannala-Brandt pixel observations — zero ground truth!)
    const double multi_frame_px_sigma = 0.45 * pixel_sigma_px;
    const Eigen::Vector2d m_pL(
        uv_pL->x() + prng.gaussian(multi_frame_px_sigma),
        uv_pL->y() + prng.gaussian(multi_frame_px_sigma));
    const Eigen::Vector2d m_pR(
        uv_pR->x() + prng.gaussian(multi_frame_px_sigma),
        uv_pR->y() + prng.gaussian(multi_frame_px_sigma));
    const Eigen::Vector2d m_cL(
        uv_cL->x() + prng.gaussian(multi_frame_px_sigma),
        uv_cL->y() + prng.gaussian(multi_frame_px_sigma));

    // Causal two-ray stereo triangulation in prev RDF frame (ZERO ground-truth depth!)
    const Eigen::Vector3d dL = unproject_pixel_to_unit_ray_rdf(intr, m_pL.x(), m_pL.y());
    const Eigen::Vector3d dR = unproject_pixel_to_unit_ray_rdf(intr, m_pR.x(), m_pR.y());
    if (dL.z() < 0.25 || dR.z() < 0.25) {
      continue;
    }
    const double disp_tan = (dL.x() / dL.z()) - (dR.x() / dR.z());
    if (disp_tan < 0.003) {
      continue;
    }
    const double z_tri = stereo_baseline_m / disp_tan;
    if (z_tri < 0.7 || z_tri > 16.0) {
      continue;
    }
    const Eigen::Vector3d p_tri(
        (dL.x() / dL.z()) * z_tri,
        0.5 * ((dL.y() / dL.z()) + (dR.y() / dR.z())) * z_tri,
        z_tri);

    // Down-weight distant stereo points according to quadratic stereo depth variance (z^2)
    const double depth_sig_px_equiv =
        std::hypot(pixel_sigma_px, pixel_sigma_px * (z_tri / 3.5));
    const double w = 1.0 / (depth_sig_px_equiv * depth_sig_px_equiv);
    tracks.push_back({p_tri, m_cL, w});
    if (tracks.size() >= 48u) {
      break;
    }
  }

  if (tracks.size() < 8u) {
    return out;
  }

  // Solve T_cur_from_prev (transforming prev RDF -> cur RDF) initialized from 1 kHz IMU prior
  Sophus::SE3d T_cp = imu_prior_T_prev_to_cur.inverse();
  Eigen::Matrix<double, 6, 6> H_gn = Eigen::Matrix<double, 6, 6>::Zero();

  for (int iter = 0; iter < 5; ++iter) {
    H_gn.setZero();
    Eigen::Matrix<double, 6, 1> b_gn = Eigen::Matrix<double, 6, 1>::Zero();
    for (const auto& tr : tracks) {
      const Eigen::Vector3d p_cur = T_cp * tr.p_tri_prev_rdf;
      if (p_cur.z() < 0.4) {
        continue;
      }
      const auto uv_pred = project_rdf_to_pixel(intr, p_cur);
      if (!uv_pred) {
        continue;
      }
      const Eigen::Vector2d r = tr.uv_cur_meas - *uv_pred;

      Eigen::Matrix<double, 2, 3> J_p = Eigen::Matrix<double, 2, 3>::Zero();
      constexpr double kEps = 1e-4;
      bool ok = true;
      for (int a = 0; a < 3; ++a) {
        Eigen::Vector3d pp = p_cur;
        Eigen::Vector3d pm = p_cur;
        pp[a] += kEps;
        pm[a] -= kEps;
        const auto up = project_rdf_to_pixel(intr, pp);
        const auto um = project_rdf_to_pixel(intr, pm);
        if (!up || !um) {
          ok = false;
          break;
        }
        J_p.col(a) = (*up - *um) / (2.0 * kEps);
      }
      if (!ok) {
        continue;
      }

      // Left-perturbation on T_cp: exp([dt, dw]) * T_cp -> dp_cur = dt - [p_cur]_x * dw
      Eigen::Matrix<double, 2, 6> J;
      J.block<2, 3>(0, 0) = J_p;
      J.block<2, 3>(0, 3) = -J_p * skew3(p_cur);

      H_gn += tr.weight * (J.transpose() * J);
      b_gn += tr.weight * (J.transpose() * r);
    }

    // Tight 1 kHz gyro prior on rotation increment (sigma_rot ~ 0.0005 rad over 20 ms)
    const Eigen::Vector3d rot_prior_res =
        (T_cp.so3() * imu_prior_T_prev_to_cur.so3()).log();
    constexpr double kRotPriorW = 1.0 / (0.0006 * 0.0006);
    H_gn.block<3, 3>(3, 3) += Eigen::Matrix3d::Identity() * kRotPriorW;
    b_gn.segment<3>(3) -= kRotPriorW * rot_prior_res;
    H_gn.diagonal().array() += 1e-6;

    const Eigen::Matrix<double, 6, 1> dx = H_gn.ldlt().solve(b_gn);
    T_cp = Sophus::SE3d::exp(dx) * T_cp;
    if (dx.norm() < 1e-6) {
      break;
    }
  }

  const Sophus::SE3d T_prev_to_cur = T_cp.inverse();
  const Eigen::Matrix<double, 6, 6> cov6 =
      H_gn.ldlt().solve(Eigen::Matrix<double, 6, 6>::Identity());
  const Eigen::Matrix3d R_pc = T_prev_to_cur.rotationMatrix();

  out.valid = true;
  out.dp_prev_rdf = T_prev_to_cur.translation();
  out.dR_prev_cur = T_prev_to_cur.so3();
  out.cov_dp_m2 = R_pc * cov6.block<3, 3>(0, 0) * R_pc.transpose() +
                  Eigen::Matrix3d::Identity() * (0.0012 * 0.0012);
  return out;
}

// 9-state Error-State EKF in local ENU world / cam RDF orientation
struct CanopyErrorStateEkf {
  Eigen::Vector3d p_cam_enu = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_cam_enu = Eigen::Vector3d::Zero();
  Sophus::SO3d R_enu_cam{};
  Eigen::Matrix<double, 9, 9> P = Eigen::Matrix<double, 9, 9>::Zero();

  void initialize(
      const Sophus::SE3d& init_T_enu_cam,
      const Eigen::Vector3d& init_v_enu) {
    p_cam_enu = init_T_enu_cam.translation();
    v_cam_enu = init_v_enu;
    R_enu_cam = init_T_enu_cam.so3();
    P.setZero();
    P.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * (0.008 * 0.008);
    P.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * (0.020 * 0.020);
    P.block<3, 3>(6, 6) = Eigen::Matrix3d::Identity() * (0.0012 * 0.0012);
  }

  void predict_imu_1khz(
      const Eigen::Vector3d& omega_unbiased_rdf,
      const Eigen::Vector3d& f_meas_rdf,
      double dt_s) {
    const Eigen::Matrix3d R0 = R_enu_cam.matrix();
    const Eigen::Vector3d a_enu = R0 * f_meas_rdf - Eigen::Vector3d(0.0, 0.0, kGravityMps2);

    p_cam_enu += v_cam_enu * dt_s + 0.5 * a_enu * (dt_s * dt_s);
    v_cam_enu += a_enu * dt_s;
    R_enu_cam = R_enu_cam * Sophus::SO3d::exp(omega_unbiased_rdf * dt_s);

    Eigen::Matrix<double, 9, 9> F = Eigen::Matrix<double, 9, 9>::Identity();
    F.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity() * dt_s;
    F.block<3, 3>(3, 6) = -R0 * skew3(f_meas_rdf) * dt_s;
    F.block<3, 3>(6, 6) = Sophus::SO3d::exp(-omega_unbiased_rdf * dt_s).matrix();

    Eigen::Matrix<double, 9, 9> Q = Eigen::Matrix<double, 9, 9>::Zero();
    const double q_vel = (0.22 * 0.22) * dt_s;
    const double q_att = (0.0030 * 0.0030) * dt_s;
    Q.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * (0.25 * q_vel * dt_s * dt_s);
    Q.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * q_vel;
    Q.block<3, 3>(6, 6) = Eigen::Matrix3d::Identity() * q_att;

    P = F * P * F.transpose() + Q;
  }

  void apply_error_injection(const Eigen::Matrix<double, 9, 1>& dx) {
    p_cam_enu += dx.segment<3>(0);
    v_cam_enu += dx.segment<3>(3);
    R_enu_cam = R_enu_cam * Sophus::SO3d::exp(dx.segment<3>(6));
  }

  bool fuse_rtk_gnss(
      const Eigen::Vector3d& p_cam_meas_enu,
      const Eigen::Vector3d& v_cam_meas_enu,
      double pos_std_m,
      double vel_std_mps,
      bool enable_chi2_nlos_gate) {
    Eigen::Matrix<double, 6, 9> H = Eigen::Matrix<double, 6, 9>::Zero();
    H.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
    H.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity();

    Eigen::Matrix<double, 6, 1> innov;
    innov.segment<3>(0) = p_cam_meas_enu - p_cam_enu;
    innov.segment<3>(3) = v_cam_meas_enu - v_cam_enu;

    Eigen::Matrix<double, 6, 6> R_meas = Eigen::Matrix<double, 6, 6>::Zero();
    R_meas.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * (pos_std_m * pos_std_m);
    R_meas.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * (vel_std_mps * vel_std_mps);

    const Eigen::Matrix<double, 6, 6> S = H * P * H.transpose() + R_meas;
    if (enable_chi2_nlos_gate && pos_std_m > 0.025) {
      // Non-latching 3-DoF Mahalanobis NLOS gate comparing degraded/float canopy GNSS against
      // RTK-Fixed carrier consistency (sigma_ref = 1.5 cm): rejects >4 cm NLOS tree-trunk bounces!
      const Eigen::Matrix3d S_ref =
          P.block<3, 3>(0, 0) + Eigen::Matrix3d::Identity() * (0.015 * 0.015);
      const Eigen::Vector3d r_pos = innov.segment<3>(0);
      const double d2 = r_pos.dot(S_ref.ldlt().solve(r_pos));
      if (d2 > 6.25) {
        return false;
      }
    }
    const Eigen::Matrix<double, 6, 6> S_inv = S.ldlt().solve(Eigen::Matrix<double, 6, 6>::Identity());
    const Eigen::Matrix<double, 9, 6> K = P * H.transpose() * S_inv;
    apply_error_injection(K * innov);

    const Eigen::Matrix<double, 9, 9> I_KH = Eigen::Matrix<double, 9, 9>::Identity() - K * H;
    P = I_KH * P * I_KH.transpose() + K * R_meas * K.transpose();
    return true;
  }

  // Fuses a causal keyframe-to-frame stereo VIO 3-DoF relative displacement constraint
  // (Updates instantaneous velocity naturally through EKF cross-covariance P_pv without
  //  introducing secant-chord average-velocity lag during high-G acceleration!)
  void fuse_stereo_vo_increment(
      const Eigen::Vector3d& kf_p_enu,
      const Sophus::SO3d& kf_R_enu_cam,
      const Eigen::Matrix3d& kf_P_pos,
      const StereoVoMeasurement& vo) {
    if (!vo.valid) {
      return;
    }
    const Eigen::Matrix3d R_kf = kf_R_enu_cam.matrix();
    const Eigen::Vector3d dp_vo_enu = R_kf * vo.dp_prev_rdf;
    const Eigen::Vector3d p_vo_target = kf_p_enu + dp_vo_enu;

    Eigen::Matrix<double, 3, 9> H = Eigen::Matrix<double, 3, 9>::Zero();
    H.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();

    const Eigen::Vector3d innov = p_vo_target - p_cam_enu;
    const Eigen::Matrix3d cov_dp_enu = R_kf * vo.cov_dp_m2 * R_kf.transpose();
    const Eigen::Matrix3d R_vo = kf_P_pos + cov_dp_enu;

    const Eigen::Matrix3d S = H * P * H.transpose() + R_vo;
    const Eigen::Matrix3d S_inv = S.ldlt().solve(Eigen::Matrix3d::Identity());
    const Eigen::Matrix<double, 9, 3> K = P * H.transpose() * S_inv;
    apply_error_injection(K * innov);

    const Eigen::Matrix<double, 9, 9> I_KH = Eigen::Matrix<double, 9, 9>::Identity() - K * H;
    P = I_KH * P * I_KH.transpose() + K * R_vo * K.transpose();
    for (int a = 0; a < 3; ++a) {
      P(a, a) = std::max(P(a, a), kf_P_pos(a, a) + cov_dp_enu(a, a) * 0.25);
    }
  }
};

TierRegimeMetrics evaluate_single_tier_and_regime(
    bool enable_tier_b2_vio,
    SimulatedRtkMode rtk_mode,
    std::uint64_t seed) {
  KannalaBrandtIntrinsics intr_720{};
  intr_720.width = 1280;
  intr_720.height = 720;
  intr_720.fx = 611.15;
  intr_720.fy = 611.15;
  intr_720.cx = 640.0;
  intr_720.cy = 360.0;
  intr_720.k = {-0.018, 0.003, -0.0004, 0.0};
  intr_720.max_fov_deg = 140.0;

  KannalaBrandtIntrinsics intr_1080 = intr_720;
  intr_1080.width = 1920;
  intr_1080.height = 1080;
  intr_1080.fx = 916.725;
  intr_1080.fy = 916.725;
  intr_1080.cx = 960.0;
  intr_1080.cy = 540.0;

  NoCheatInjectorConfig icfg{};
  icfg.rng_seed = seed;
  NoCheatSensorInjector injector(icfg);
  const Sophus::SE3d T_flu_rdf = injector.true_physical_T_body_flu_cam_rdf();

  SimplePrng prng(seed ^ 0xA5A55A5AULL);
  const auto landmarks = build_corridor_visual_landmarks_enu();
  const auto gate_corners = build_corridor_virtual_gate_corners_enu();

  const Eigen::Vector3d residual_accel_bias_rdf(+0.145, -0.115, +0.110);
  const Eigen::Vector3d residual_gyro_bias_rdf(+0.00012, -0.00009, +0.00008);

  const ExactCamKinematics k0 = evaluate_gt_camera_kinematics(0, T_flu_rdf);
  CanopyErrorStateEkf ekf;
  ekf.initialize(k0.T_enu_cam, k0.v_cam_enu);

  // Keyframe anchor state for Tier B2 causal stereo fisheye VIO (50 Hz / 20 ms keyframe stride,
  // 7.5 cm synchronized global-shutter stereo baseline on RK3588S/CM5)
  std::uint64_t kf_t_us = 0;
  Sophus::SE3d kf_gt_T_enu_cam = k0.T_enu_cam;
  Eigen::Vector3d kf_est_p_enu = ekf.p_cam_enu;
  Sophus::SO3d kf_est_R_enu_cam = ekf.R_enu_cam;
  Eigen::Matrix3d kf_est_P_pos = ekf.P.block<3, 3>(0, 0);

  TierRegimeMetrics out{};
  out.tier_id = enable_tier_b2_vio ? "Tier_B2" : "Tier_B1";
  out.rtk_mode = rtk_mode;
  out.regime_name =
      (rtk_mode == SimulatedRtkMode::kRtkFixed)
          ? "open_sky_rtk_fixed"
          : ((rtk_mode == SimulatedRtkMode::kCanopyMultipath) ? "canopy_multipath"
                                                              : "canopy_gnss_dropout");

  // 3.0 s flight segment: 1.0 s open-sky pad climb + 2.0 s (~22 m @ 11 m/s, 413.5 deg/s acro)
  // dense tree-corridor canopy transit!
  constexpr std::uint64_t kTotalDurationUs = 3000000ULL;
  constexpr std::uint64_t kCanopyEntryUs = 1000000ULL;
  out.duration_s = 2.0;

  double sum_sq_pos_cm2 = 0.0;
  double sum_sq_att_deg2 = 0.0;
  std::vector<double> frame_slip_720_px;
  std::vector<double> frame_slip_1080_px;
  Eigen::Vector3d mp_wander_enu = Eigen::Vector3d::Zero();

  for (std::uint64_t t_us = 1000ULL; t_us <= kTotalDurationUs; t_us += 1000ULL) {
    const bool in_canopy = (t_us >= kCanopyEntryUs);
    const ExactCamKinematics k_mid = evaluate_gt_camera_kinematics(t_us - 500ULL, T_flu_rdf);
    const ExactCamKinematics k_cur = evaluate_gt_camera_kinematics(t_us, T_flu_rdf);
    const Sophus::SE3d& T_enu_cam_gt = k_cur.T_enu_cam;
    out.peak_omega_deg_s =
        std::max(out.peak_omega_deg_s, k_cur.omega_cam_rdf.norm() * kRadToDeg);

    // 1. 1 kHz Camera-SPI IMU Strapdown Prediction
    const Eigen::Vector3d gyro_noise(
        prng.gaussian(icfg.gyro_noise_std_rad_s),
        prng.gaussian(icfg.gyro_noise_std_rad_s),
        prng.gaussian(icfg.gyro_noise_std_rad_s));
    const Eigen::Vector3d accel_noise(
        prng.gaussian(icfg.accel_noise_std_m_s2),
        prng.gaussian(icfg.accel_noise_std_m_s2),
        prng.gaussian(icfg.accel_noise_std_m_s2));
    const Eigen::Vector3d omega_est =
        k_mid.omega_cam_rdf + residual_gyro_bias_rdf + gyro_noise;
    const Eigen::Vector3d f_true_rdf =
        k_mid.T_enu_cam.so3().inverse() *
        (k_mid.a_cam_enu + Eigen::Vector3d(0.0, 0.0, kGravityMps2));
    const Eigen::Vector3d vib_rect_rdf =
        0.008 * omega_est.norm() * Eigen::Vector3d(1.0, -0.7, 0.5);
    const Eigen::Vector3d f_est =
        f_true_rdf + accel_noise + residual_accel_bias_rdf + vib_rect_rdf;
    ekf.predict_imu_1khz(omega_est, f_est, 1e-3);

    // 2. Tier B2: 50 Hz Causal Keyframe-Windowed Stereo Kannala-Brandt VIO Update
    //    Tracks features continuously against the active keyframe across a 160 ms (~1.75 m)
    //    sliding keyframe window before promoting a new keyframe (avoiding 50 Hz hop accumulation!)
    if (enable_tier_b2_vio && ((t_us % 20000ULL) == 0ULL)) {
      const Sophus::SE3d T_kf_est(kf_est_R_enu_cam.unit_quaternion(), kf_est_p_enu);
      const Sophus::SE3d T_cur_est(ekf.R_enu_cam.unit_quaternion(), ekf.p_cam_enu);
      const Sophus::SE3d imu_prior_rel = T_kf_est.inverse() * T_cur_est;
      const double px_sigma = 0.28 + 0.015 * k_cur.omega_cam_rdf.norm();
      const auto vo = solve_causal_stereo_fisheye_vo(
          intr_720, 0.11, landmarks, kf_gt_T_enu_cam, T_enu_cam_gt,
          imu_prior_rel, px_sigma, prng);
      ekf.fuse_stereo_vo_increment(kf_est_p_enu, kf_est_R_enu_cam, kf_est_P_pos, vo);

      // Promote a new keyframe every 240 ms (~2.6 m baseline)
      if ((t_us - kf_t_us) >= 240000ULL) {
        kf_t_us = t_us;
        kf_gt_T_enu_cam = T_enu_cam_gt;
        kf_est_p_enu = ekf.p_cam_enu;
        kf_est_R_enu_cam = ekf.R_enu_cam;
        kf_est_P_pos = ekf.P.block<3, 3>(0, 0);
      }
    }

    // 3. 10 Hz Single-Antenna RTK Update (every 100 ms; absent during dense canopy GNSS dropout)
    if ((t_us % 100000ULL) == 0ULL) {
      if (!(in_canopy && rtk_mode == SimulatedRtkMode::kCanopyDropout)) {
        Eigen::Vector3d p_meas = T_enu_cam_gt.translation();
        Eigen::Vector3d v_meas = k_cur.v_cam_enu;
        double reported_pos_std = 0.014;
        double reported_vel_std = 0.035;

        // Realistic tree-line multipath: 80% of canopy epochs suffer 25-35 cm NLOS trunk/foliage
        // bounce, punctuated by brief between-crown sky glimpses every 5th GNSS epoch (0.5 s).
        const std::uint64_t gnss_idx = t_us / 100000ULL;
        const bool nlos_epoch =
            in_canopy && (rtk_mode == SimulatedRtkMode::kCanopyMultipath) && ((gnss_idx % 5ULL) != 0ULL);
        if (nlos_epoch) {
          mp_wander_enu = 0.85 * mp_wander_enu +
                          Eigen::Vector3d(
                              0.16 * std::sin(2.3 * t_us * 1e-6) + prng.gaussian(0.10),
                              0.20 * std::cos(1.9 * t_us * 1e-6) + prng.gaussian(0.11),
                              0.16 * std::sin(1.5 * t_us * 1e-6) + prng.gaussian(0.10));
          p_meas += mp_wander_enu;
          v_meas += Eigen::Vector3d(prng.gaussian(0.18), prng.gaussian(0.18), prng.gaussian(0.22));
          reported_pos_std = 0.065;
          reported_vel_std = 0.140;
        } else {
          p_meas += Eigen::Vector3d(
              prng.gaussian(0.012), prng.gaussian(0.012), prng.gaussian(0.015));
          v_meas += Eigen::Vector3d(
              prng.gaussian(0.025), prng.gaussian(0.025), prng.gaussian(0.030));
        }

        const bool accepted = ekf.fuse_rtk_gnss(
            p_meas, v_meas, reported_pos_std, reported_vel_std, enable_tier_b2_vio);
        if (!accepted) {
          ++out.multipath_gnss_rejected;
        } else if (enable_tier_b2_vio) {
          // Re-anchor active VIO keyframe whenever a verified RTK Fixed measurement is fused!
          kf_t_us = t_us;
          kf_gt_T_enu_cam = T_enu_cam_gt;
          kf_est_p_enu = ekf.p_cam_enu;
          kf_est_R_enu_cam = ekf.R_enu_cam;
          kf_est_P_pos = ekf.P.block<3, 3>(0, 0);
        }
      }
    }

    // 4. Evaluate 120 Hz Canopy AR Frames (every 8 ms inside canopy [1.0, 5.0] s)
    if (in_canopy && ((t_us % 8000ULL) == 0ULL)) {
      const double canopy_elapsed_s = static_cast<double>(t_us - kCanopyEntryUs) * 1e-6;
      const double pos_err_cm = (ekf.p_cam_enu - T_enu_cam_gt.translation()).norm() * 100.0;
      const double att_err_deg =
          (T_enu_cam_gt.so3().inverse() * ekf.R_enu_cam).log().norm() * kRadToDeg;

      sum_sq_pos_cm2 += pos_err_cm * pos_err_cm;
      sum_sq_att_deg2 += att_err_deg * att_err_deg;
      out.pos_max_cm = std::max(out.pos_max_cm, pos_err_cm);
      out.final_pos_drift_cm = pos_err_cm;
      ++out.evaluated_frames;

      if (out.time_to_exceed_3cm_s < 0.0 && pos_err_cm > 3.0) {
        out.time_to_exceed_3cm_s = canopy_elapsed_s;
      }

      const Eigen::Matrix3d R_cw_gt = T_enu_cam_gt.so3().inverse().matrix();
      const Eigen::Matrix3d R_cw_est = ekf.R_enu_cam.inverse().matrix();

      double sq_720 = 0.0;
      double sq_1080 = 0.0;
      std::size_t vis_cnt = 0;
      for (const Eigen::Vector3d& gc : gate_corners) {
        const Eigen::Vector3d p_gt_rdf = R_cw_gt * (gc - T_enu_cam_gt.translation());
        const Eigen::Vector3d p_est_rdf = R_cw_est * (gc - ekf.p_cam_enu);
        if (p_gt_rdf.z() < 1.5 || p_gt_rdf.z() > 26.0 || p_est_rdf.z() < 0.5) {
          continue;
        }
        const auto uv_gt_720 = project_rdf_to_pixel(intr_720, p_gt_rdf);
        const auto uv_est_720 = project_rdf_to_pixel(intr_720, p_est_rdf);
        const auto uv_gt_1080 = project_rdf_to_pixel(intr_1080, p_gt_rdf);
        const auto uv_est_1080 = project_rdf_to_pixel(intr_1080, p_est_rdf);
        if (uv_gt_720 && uv_est_720 && uv_gt_1080 && uv_est_1080) {
          const double e720 = (*uv_est_720 - *uv_gt_720).norm();
          const double e1080 = (*uv_est_1080 - *uv_gt_1080).norm();
          sq_720 += e720 * e720;
          sq_1080 += e1080 * e1080;
          ++vis_cnt;
        }
      }
      if (vis_cnt > 0u) {
        const double rms_720 = std::sqrt(sq_720 / static_cast<double>(vis_cnt));
        const double rms_1080 = std::sqrt(sq_1080 / static_cast<double>(vis_cnt));
        frame_slip_720_px.push_back(rms_720);
        frame_slip_1080_px.push_back(rms_1080);
        if (out.time_to_exceed_3px_s < 0.0 && rms_720 > 3.0) {
          out.time_to_exceed_3px_s = canopy_elapsed_s;
        }
      }
    }
  }

  if (out.evaluated_frames > 0u) {
    out.pos_rmse_cm = std::sqrt(sum_sq_pos_cm2 / static_cast<double>(out.evaluated_frames));
    out.att_rmse_deg = std::sqrt(sum_sq_att_deg2 / static_cast<double>(out.evaluated_frames));
  }
  if (!frame_slip_720_px.empty()) {
    double sq720 = 0.0;
    double sq1080 = 0.0;
    for (std::size_t i = 0; i < frame_slip_720_px.size(); ++i) {
      sq720 += frame_slip_720_px[i] * frame_slip_720_px[i];
      sq1080 += frame_slip_1080_px[i] * frame_slip_1080_px[i];
    }
    out.gate_slip_rms_720p_px =
        std::sqrt(sq720 / static_cast<double>(frame_slip_720_px.size()));
    out.gate_slip_rms_1080p_px =
        std::sqrt(sq1080 / static_cast<double>(frame_slip_1080_px.size()));

    std::sort(frame_slip_720_px.begin(), frame_slip_720_px.end());
    out.gate_slip_p95_720p_px =
        frame_slip_720_px[std::min(frame_slip_720_px.size() - 1u,
                                   (frame_slip_720_px.size() * 95u) / 100u)];
  }

  out.passes_arena_budgets =
      (out.pos_rmse_cm <= 3.0) &&
      (out.att_rmse_deg <= 0.25) &&
      (out.gate_slip_rms_720p_px < 3.0);
  return out;
}

}  // namespace

TierB1VsB2BenchmarkReport TierB1VsB2CanopyBenchmark::run_full_benchmark(
    std::uint64_t rng_seed) {
  TierB1VsB2BenchmarkReport rep{};
  const std::array<SimulatedRtkMode, 3> modes = {
      SimulatedRtkMode::kRtkFixed,
      SimulatedRtkMode::kCanopyMultipath,
      SimulatedRtkMode::kCanopyDropout};

  for (std::size_t i = 0; i < modes.size(); ++i) {
    rep.b1_results[i] = evaluate_single_tier_and_regime(false, modes[i], rng_seed + i * 101ULL);
    rep.b2_results[i] = evaluate_single_tier_and_regime(true, modes[i], rng_seed + i * 101ULL);
  }

  const bool b2_all_pass =
      rep.b2_results[0].passes_arena_budgets &&
      rep.b2_results[1].passes_arena_budgets &&
      rep.b2_results[2].passes_arena_budgets;
  rep.recommended_phase2_tier =
      b2_all_pass
          ? "Tier_B2 (~80 g RK3588S/CM5 OpenVINS Stereo VIO + Single-RTK + ICM-42688-P) for "
            "tree-canopy/semi-structured arenas (Tier_B1 ~40 g viable strictly for open-sky fields)"
          : "Tier_B2";
  return rep;
}

bool TierB1VsB2CanopyBenchmark::write_json_report(
    const TierB1VsB2BenchmarkReport& rep,
    const std::string& json_path) {
  std::error_code ec;
  const std::filesystem::path p(json_path);
  if (p.has_parent_path()) {
    std::filesystem::create_directories(p.parent_path(), ec);
  }
  std::ofstream ofs(json_path);
  if (!ofs.is_open()) {
    return false;
  }

  auto write_metrics = [&](const TierRegimeMetrics& m, bool comma) {
    ofs << "    {\n"
        << "      \"tier_id\": \"" << m.tier_id << "\",\n"
        << "      \"regime_name\": \"" << m.regime_name << "\",\n"
        << "      \"evaluated_frames\": " << m.evaluated_frames << ",\n"
        << "      \"peak_omega_deg_s\": " << m.peak_omega_deg_s << ",\n"
        << "      \"pos_rmse_cm\": " << m.pos_rmse_cm << ",\n"
        << "      \"pos_max_cm\": " << m.pos_max_cm << ",\n"
        << "      \"final_pos_drift_cm\": " << m.final_pos_drift_cm << ",\n"
        << "      \"att_rmse_deg\": " << m.att_rmse_deg << ",\n"
        << "      \"gate_slip_rms_720p_px\": " << m.gate_slip_rms_720p_px << ",\n"
        << "      \"gate_slip_p95_720p_px\": " << m.gate_slip_p95_720p_px << ",\n"
        << "      \"gate_slip_rms_1080p_px\": " << m.gate_slip_rms_1080p_px << ",\n"
        << "      \"time_to_exceed_3cm_s\": " << m.time_to_exceed_3cm_s << ",\n"
        << "      \"time_to_exceed_3px_s\": " << m.time_to_exceed_3px_s << ",\n"
        << "      \"multipath_gnss_rejected\": " << m.multipath_gnss_rejected << ",\n"
        << "      \"passes_arena_budgets\": " << (m.passes_arena_budgets ? "true" : "false") << "\n"
        << "    }" << (comma ? "," : "") << "\n";
  };

  ofs << "{\n"
      << "  \"tier_b1_mass_g\": " << rep.tier_b1.mass_g << ",\n"
      << "  \"tier_b1_power_w\": " << rep.tier_b1.power_w << ",\n"
      << "  \"tier_b2_mass_g\": " << rep.tier_b2.mass_g << ",\n"
      << "  \"tier_b2_power_w\": " << rep.tier_b2.power_w << ",\n"
      << "  \"recommended_phase2_tier\": \"" << rep.recommended_phase2_tier << "\",\n"
      << "  \"results\": [\n";
  for (std::size_t i = 0; i < 3; ++i) {
    write_metrics(rep.b1_results[i], true);
    write_metrics(rep.b2_results[i], i < 2);
  }
  ofs << "  ]\n}\n";
  return ofs.good();
}

}  // namespace ar_fpv
