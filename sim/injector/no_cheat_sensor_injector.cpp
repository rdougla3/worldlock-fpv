#include "no_cheat_sensor_injector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include <Eigen/Geometry>
#include <sophus/so3.hpp>

#include "ar_fpv/coordinate_frames.hpp"

namespace ar_fpv {

namespace {

Sophus::SE3d build_T_body_flu_cam_rdf(
    const Eigen::Vector3d& p_flu_m,
    double uptilt_deg) noexcept {
  // At 0 deg uptilt, body FLU (+X Fwd, +Y Left, +Z Up) maps to cam RDF (+X Right, +Y Down, +Z Fwd):
  //   +X_cam (Right)   = -Y_FLU (0, -1, 0)
  //   +Y_cam (Down)    = -Z_FLU (0, 0, -1)
  //   +Z_cam (Forward) = +X_FLU (+1, 0, 0)
  Eigen::Matrix3d R_flu_rdf_zero = Eigen::Matrix3d::Zero();
  R_flu_rdf_zero(1, 0) = -1.0;
  R_flu_rdf_zero(2, 1) = -1.0;
  R_flu_rdf_zero(0, 2) = +1.0;

  // Pitching camera nose UP rotates +Z_cam toward -Y_cam, which is a +uptilt rotation about +X_cam!
  const double uptilt_rad = uptilt_deg * (std::numbers::pi / 180.0);
  const Eigen::Matrix3d R_uptilt_rdf =
      Eigen::AngleAxisd(uptilt_rad, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Matrix3d R_flu_rdf = R_flu_rdf_zero * R_uptilt_rdf;
  return Sophus::SE3d(Eigen::Quaterniond(R_flu_rdf).normalized(), p_flu_m);
}

double interp_imu_omega_norm(
    std::span<const CameraImuSample> imu_samples,
    std::int64_t query_t_us,
    const Eigen::Vector3d& gyro_bias_rdf,
    bool* out_valid) noexcept {
  if (imu_samples.size() < 2u || query_t_us < static_cast<std::int64_t>(imu_samples.front().t_us) ||
      query_t_us > static_cast<std::int64_t>(imu_samples.back().t_us)) {
    *out_valid = false;
    return 0.0;
  }
  const std::uint64_t qt = static_cast<std::uint64_t>(query_t_us);
  auto it = std::lower_bound(
      imu_samples.begin(),
      imu_samples.end(),
      qt,
      [](const CameraImuSample& s, std::uint64_t t) { return s.t_us < t; });
  if (it == imu_samples.begin()) {
    *out_valid = true;
    return (it->gyro_rad_s - gyro_bias_rdf).norm();
  }
  if (it == imu_samples.end()) {
    *out_valid = true;
    return (imu_samples.back().gyro_rad_s - gyro_bias_rdf).norm();
  }
  const auto& s1 = *it;
  const auto& s0 = *(it - 1);
  const double denom = static_cast<double>(s1.t_us - s0.t_us);
  const double alpha = (denom > 0.0) ? (static_cast<double>(qt - s0.t_us) / denom) : 0.0;
  const Eigen::Vector3d w =
      (1.0 - alpha) * (s0.gyro_rad_s - gyro_bias_rdf) +
      alpha * (s1.gyro_rad_s - gyro_bias_rdf);
  *out_valid = true;
  return w.norm();
}

}  // namespace

NoCheatSensorInjector::NoCheatSensorInjector(const NoCheatInjectorConfig& cfg)
    : cfg_(cfg), prng_state_(cfg.rng_seed ^ 0x9E3779B97F4A7C15ULL) {}

double NoCheatSensorInjector::next_gaussian(double stddev) noexcept {
  if (stddev <= 0.0) {
    return 0.0;
  }
  auto next_u01 = [this]() noexcept -> double {
    // SplitMix64 deterministic PRNG
    prng_state_ += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = prng_state_;
    z = (z ^ (z >> 30u)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27u)) * 0x94D049BB133111EBULL;
    z = z ^ (z >> 31u);
    return (static_cast<double>(z >> 11u) + 0.5) * (1.0 / 9007199254740992.0);
  };
  const double u1 = std::max(1e-12, next_u01());
  const double u2 = next_u01();
  const double mag = std::sqrt(-2.0 * std::log(u1));
  return stddev * mag * std::cos(2.0 * std::numbers::pi * u2);
}

Sophus::SE3d NoCheatSensorInjector::nominal_T_body_flu_cam_rdf() const noexcept {
  return build_T_body_flu_cam_rdf(cfg_.p_body_cam_flu_m, cfg_.nominal_cam_uptilt_deg);
}

Sophus::SE3d NoCheatSensorInjector::true_physical_T_body_flu_cam_rdf() const noexcept {
  return build_T_body_flu_cam_rdf(
      cfg_.p_body_cam_flu_m, cfg_.nominal_cam_uptilt_deg + cfg_.mount_pitch_perturbation_deg);
}

Sophus::SE3d NoCheatSensorInjector::hidden_ground_truth_T_enu_cam_rdf(
    const HiddenGroundTruthBodyState& gt_body) const noexcept {
  return gt_body.T_enu_body_flu * true_physical_T_body_flu_cam_rdf();
}

std::uint64_t NoCheatSensorInjector::reported_camera_timestamp_us(
    std::uint64_t true_t_exp_mid_us) const noexcept {
  const std::int64_t shifted =
      static_cast<std::int64_t>(true_t_exp_mid_us) + cfg_.camera_clock_offset_us;
  return static_cast<std::uint64_t>(std::max<std::int64_t>(0, shifted));
}

CameraImuSample NoCheatSensorInjector::sample_camera_spi_imu(
    const HiddenGroundTruthBodyState& gt_body) {
  const Sophus::SE3d T_body_cam = true_physical_T_body_flu_cam_rdf();
  const Eigen::Matrix3d R_cam_body = T_body_cam.rotationMatrix().transpose();
  const Sophus::SE3d T_enu_cam = gt_body.T_enu_body_flu * T_body_cam;
  const Eigen::Matrix3d R_cam_enu = T_enu_cam.rotationMatrix().transpose();

  // Exact angular velocity in camera housing RDF + isolated turn-on bias + white gyro noise
  const Eigen::Vector3d omega_true_rdf = R_cam_body * gt_body.omega_body_flu_rad_s;
  const Eigen::Vector3d gyro_noise(
      next_gaussian(cfg_.gyro_noise_std_rad_s),
      next_gaussian(cfg_.gyro_noise_std_rad_s),
      next_gaussian(cfg_.gyro_noise_std_rad_s));

  // Centripetal acceleration from camera mount lever arm p_body_cam_flu_m: omega x (omega x r)
  const Eigen::Vector3d a_centripetal_flu =
      gt_body.omega_body_flu_rad_s.cross(gt_body.omega_body_flu_rad_s.cross(cfg_.p_body_cam_flu_m));
  const Eigen::Vector3d a_cam_enu =
      gt_body.a_enu_m_s2 + gt_body.T_enu_body_flu.rotationMatrix() * a_centripetal_flu;
  const Eigen::Vector3d g_up_enu(0.0, 0.0, 9.80665);
  const Eigen::Vector3d specific_force_rdf = R_cam_enu * (a_cam_enu + g_up_enu);
  const Eigen::Vector3d accel_noise(
      next_gaussian(cfg_.accel_noise_std_m_s2),
      next_gaussian(cfg_.accel_noise_std_m_s2),
      next_gaussian(cfg_.accel_noise_std_m_s2));

  CameraImuSample out{};
  out.t_us = gt_body.t_true_us;
  out.gyro_rad_s = omega_true_rdf + cfg_.true_cam_gyro_bias_rdf_rad_s + gyro_noise;
  out.accel_mps2 = specific_force_rdf + accel_noise;
  return out;
}

std::optional<PerturbedGnssSample> NoCheatSensorInjector::sample_single_antenna_rtk(
    const HiddenGroundTruthBodyState& gt_body) {
  if (cfg_.rtk_mode == SimulatedRtkMode::kCanopyDropout) {
    return std::nullopt;
  }

  const Eigen::Matrix3d R_enu_body = gt_body.T_enu_body_flu.rotationMatrix();
  const Eigen::Vector3d p_ant_true_enu =
      gt_body.T_enu_body_flu.translation() + R_enu_body * cfg_.p_body_gnss_flu_m;
  const Eigen::Vector3d v_ant_true_enu =
      gt_body.v_enu_m_s +
      R_enu_body * (gt_body.omega_body_flu_rad_s.cross(cfg_.p_body_gnss_flu_m));

  PerturbedGnssSample s{};
  s.t_meas_us = gt_body.t_true_us;
  if (cfg_.rtk_mode == SimulatedRtkMode::kRtkFixed) {
    multipath_bias_enu_m_ *= 0.7;
    const Eigen::Vector3d noise(
        next_gaussian(cfg_.rtk_fixed_pos_std_m),
        next_gaussian(cfg_.rtk_fixed_pos_std_m),
        next_gaussian(cfg_.rtk_fixed_pos_std_m * 1.4));
    s.p_antenna_enu_m = p_ant_true_enu + noise;
    s.v_antenna_enu_m_s = v_ant_true_enu + Eigen::Vector3d(
        next_gaussian(0.03), next_gaussian(0.03), next_gaussian(0.04));
    s.pos_std_m = static_cast<float>(cfg_.rtk_fixed_pos_std_m);
    s.rtk_fixed = true;
  } else {
    // Gauss-Markov correlated tree-line multipath wander
    multipath_bias_enu_m_ =
        0.92 * multipath_bias_enu_m_ +
        Eigen::Vector3d(
            next_gaussian(0.09), next_gaussian(0.09), next_gaussian(0.14));
    const Eigen::Vector3d noise(
        next_gaussian(0.10), next_gaussian(0.10), next_gaussian(0.15));
    s.p_antenna_enu_m = p_ant_true_enu + multipath_bias_enu_m_ + noise;
    s.v_antenna_enu_m_s = v_ant_true_enu + Eigen::Vector3d(
        next_gaussian(0.12), next_gaussian(0.12), next_gaussian(0.16));
    s.pos_std_m = static_cast<float>(cfg_.canopy_multipath_std_m);
    s.rtk_fixed = false;
  }
  return s;
}

PerturbedPx4Ekf2StateNedFrd NoCheatSensorInjector::sample_delayed_px4_ekf2_ned_frd(
    const HiddenGroundTruthBodyState& gt_body,
    bool raw_antenna_position) {
  const double dt_s =
      (last_ekf_t_us_ > 0 && gt_body.t_true_us > last_ekf_t_us_)
          ? (static_cast<double>(gt_body.t_true_us - last_ekf_t_us_) * 1e-6)
          : 0.005;
  last_ekf_t_us_ = gt_body.t_true_us;

  // Apply uncalibrated initial EKF pad datum & magnetometer yaw offset (which the 3-second
  // Pre-Arm Pad Origin Ritual will observe and cancel without touching hidden ground truth!).
  const double yaw_off_rad = cfg_.initial_ekf_yaw_offset_deg * (std::numbers::pi / 180.0);
  const Eigen::Matrix3d R_yaw_off =
      Eigen::AngleAxisd(yaw_off_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  const Eigen::Matrix3d R_enu_body_true = gt_body.T_enu_body_flu.rotationMatrix();
  Eigen::Vector3d p_body_or_ant_enu = gt_body.T_enu_body_flu.translation();
  if (raw_antenna_position) {
    p_body_or_ant_enu += R_enu_body_true * cfg_.p_body_gnss_flu_m;
  }

  float pos_std = 0.015f;
  bool rtk_fixed = true;
  if (cfg_.rtk_mode == SimulatedRtkMode::kRtkFixed) {
    canopy_drift_enu_m_ *= 0.85;
    p_body_or_ant_enu += Eigen::Vector3d(
        next_gaussian(0.004), next_gaussian(0.004), next_gaussian(0.005));
    pos_std = 0.015f;
    rtk_fixed = true;
  } else if (cfg_.rtk_mode == SimulatedRtkMode::kCanopyMultipath) {
    canopy_drift_enu_m_ =
        0.96 * canopy_drift_enu_m_ +
        Eigen::Vector3d(next_gaussian(0.035), next_gaussian(0.035), next_gaussian(0.045));
    p_body_or_ant_enu += canopy_drift_enu_m_;
    pos_std = 0.22f;
    rtk_fixed = false;
  } else {
    // Tier B1 inertial dead-reckoning drift during complete canopy GNSS dropout (~0.5*b_a*t^2 + RW)
    canopy_drift_enu_m_ +=
        Eigen::Vector3d(0.18 * dt_s, -0.14 * dt_s, 0.09 * dt_s) +
        Eigen::Vector3d(
            next_gaussian(0.025 * std::sqrt(dt_s)),
            next_gaussian(0.025 * std::sqrt(dt_s)),
            next_gaussian(0.020 * std::sqrt(dt_s)));
    p_body_or_ant_enu += canopy_drift_enu_m_;
    pos_std = static_cast<float>(0.03 + canopy_drift_enu_m_.norm());
    rtk_fixed = false;
  }

  // Transform true ENU frame into uncalibrated EKF local ENU frame:
  //   T_ekf_enu_body = T_ekf_from_true_enu * T_true_enu_body
  const Eigen::Vector3d p_ekf_enu =
      R_yaw_off * p_body_or_ant_enu + cfg_.initial_ekf_datum_offset_enu_m;
  const Eigen::Matrix3d R_ekf_enu_flu = R_yaw_off * R_enu_body_true;
  const Eigen::Vector3d v_ekf_enu = R_yaw_off * gt_body.v_enu_m_s;

  // Convert canonical ENU/FLU into PX4 native NED/FRD across the boundary!
  const Eigen::Matrix3d R_ned_enu = rotation_enu_from_ned().transpose();
  const Eigen::Matrix3d R_flu_frd = rotation_flu_from_frd();
  const Eigen::Matrix3d R_ned_frd = R_ned_enu * R_ekf_enu_flu * R_flu_frd;
  const Eigen::Vector3d p_ned = enu_to_ned_vec(p_ekf_enu);

  PerturbedPx4Ekf2StateNedFrd out{};
  out.t_state_us = gt_body.t_true_us;
  out.t_arrival_us = gt_body.t_true_us + cfg_.ekf_fusion_delay_us;
  out.T_ned_frd = Sophus::SE3d(Eigen::Quaterniond(R_ned_frd).normalized(), p_ned);
  out.v_ned_m_s = enu_to_ned_vec(v_ekf_enu);
  out.omega_frd_rad_s = frd_to_flu_vec(gt_body.omega_body_flu_rad_s);  // symmetric involution
  out.pos_std_m = pos_std;
  out.att_std_rad = 0.0025f;
  out.rtk_fixed = rtk_fixed;
  return out;
}

Eigen::Vector3d NoCheatSensorInjector::compensate_gnss_lever_arm_enu(
    const Eigen::Vector3d& p_antenna_reported_enu_m,
    const Eigen::Matrix3d& R_enu_body_flu,
    const Eigen::Vector3d& p_body_gnss_flu_m) noexcept {
  return p_antenna_reported_enu_m - R_enu_body_flu * p_body_gnss_flu_m;
}

std::int64_t NoCheatSensorInjector::estimate_camera_imu_clock_offset_us(
    std::span<const CameraImuSample> imu_samples,
    std::span<const VisualAngularRateSample> cam_rate_samples,
    const Eigen::Vector3d& estimated_gyro_bias_rdf,
    std::int64_t search_min_us,
    std::int64_t search_max_us,
    std::int64_t search_step_us) {
  if (imu_samples.size() < 4u || cam_rate_samples.size() < 4u || search_step_us <= 0) {
    return 0;
  }

  // Preintegrate 1 kHz SPI gyro onto a cumulative SO(3) curve so camera finite-difference chord
  // rates ||log(R_{k-1}^T R_k)|| / dt_cam are matched against exact SO(3) IMU chord rotations over
  // [t_mid - dt_cam/2, t_mid + dt_cam/2] rather than single-instant point samples!
  std::vector<std::pair<std::int64_t, Sophus::SO3d>> q_imu;
  q_imu.reserve(imu_samples.size());
  Sophus::SO3d R_acc{};
  q_imu.push_back({static_cast<std::int64_t>(imu_samples.front().t_us), R_acc});
  for (std::size_t i = 1; i < imu_samples.size(); ++i) {
    const auto& s0 = imu_samples[i - 1];
    const auto& s1 = imu_samples[i];
    if (s1.t_us <= s0.t_us) {
      continue;
    }
    const double dt_s = static_cast<double>(s1.t_us - s0.t_us) * 1e-6;
    if (dt_s <= 0.050) {
      const Eigen::Vector3d w_mid =
          0.5 * ((s0.gyro_rad_s - estimated_gyro_bias_rdf) +
                 (s1.gyro_rad_s - estimated_gyro_bias_rdf));
      R_acc = R_acc * Sophus::SO3d::exp(w_mid * dt_s);
    }
    q_imu.push_back({static_cast<std::int64_t>(s1.t_us), R_acc});
  }

  auto interp_R_imu = [&](std::int64_t tq, Sophus::SO3d& out_R) -> bool {
    if (q_imu.size() < 2u || tq < q_imu.front().first || tq > q_imu.back().first) {
      return false;
    }
    auto it = std::lower_bound(
        q_imu.begin(), q_imu.end(), tq,
        [](const auto& e, std::int64_t t) { return e.first < t; });
    if (it == q_imu.begin()) {
      out_R = it->second;
      return true;
    }
    if (it == q_imu.end()) {
      return false;
    }
    const auto& a = *(it - 1);
    const auto& b = *it;
    const double u =
        (b.first > a.first)
            ? (static_cast<double>(tq - a.first) / static_cast<double>(b.first - a.first))
            : 0.0;
    out_R = a.second * Sophus::SO3d::exp(u * (a.second.inverse() * b.second).log());
    return true;
  };

  // Estimate nominal camera inter-frame half-period and isolate active rotational excitation
  // intervals so prolonged pre-flight stationary hover waits (carrying positive Rayleigh PnP
  // quantization bias ||noise||/dt > 0 while true gyro == 0) never corrupt ZNCC phase!
  std::vector<double> dts_us;
  std::vector<double> mags;
  mags.reserve(cam_rate_samples.size());
  for (std::size_t k = 0; k < cam_rate_samples.size(); ++k) {
    mags.push_back(cam_rate_samples[k].omega_norm_rad_s);
    if (k > 0 && cam_rate_samples[k].t_cam_reported_us > cam_rate_samples[k - 1].t_cam_reported_us) {
      const double d = static_cast<double>(
          cam_rate_samples[k].t_cam_reported_us - cam_rate_samples[k - 1].t_cam_reported_us);
      if (d >= 2000.0 && d <= 40000.0) {
        dts_us.push_back(d);
      }
    }
  }
  double half_dt_us = 4166.5;
  if (!dts_us.empty()) {
    std::nth_element(dts_us.begin(), dts_us.begin() + static_cast<std::ptrdiff_t>(dts_us.size() / 2u), dts_us.end());
    half_dt_us = 0.5 * dts_us[dts_us.size() / 2u];
  }

  std::sort(mags.begin(), mags.end());
  const double p25_floor = mags[mags.size() / 4u];
  const double p95_peak = mags[std::min(mags.size() - 1u, (mags.size() * 95u) / 100u)];
  // Rayleigh corner-noise bias floor subtraction + active-window selection (>= 16 excited samples)
  const bool has_long_quiet_wait = (p95_peak > 2.4 * std::max(0.15, p25_floor)) && (cam_rate_samples.size() >= 48u);
  const double noise_bias = has_long_quiet_wait ? p25_floor : 0.0;
  const double min_active_rate = p25_floor + 0.22 * std::max(0.25, p95_peak - p25_floor);

  std::vector<VisualAngularRateSample> active_samples;
  if (has_long_quiet_wait) {
    // Include +/-2 neighbor transition samples around every excited interval to preserve sharp onsets!
    std::vector<bool> keep(cam_rate_samples.size(), false);
    for (std::size_t k = 0; k < cam_rate_samples.size(); ++k) {
      if (cam_rate_samples[k].omega_norm_rad_s >= min_active_rate) {
        const std::size_t j0 = (k >= 2u) ? (k - 2u) : 0u;
        const std::size_t j1 = std::min(cam_rate_samples.size() - 1u, k + 2u);
        for (std::size_t j = j0; j <= j1; ++j) {
          keep[j] = true;
        }
      }
    }
    for (std::size_t k = 0; k < cam_rate_samples.size(); ++k) {
      if (keep[k]) {
        // Rayleigh bias correction in quadrature: E[||w + n||^2] ~= ||w||^2 + E[||n||^2]
        const double w_raw = cam_rate_samples[k].omega_norm_rad_s;
        const double w_debiased =
            (w_raw > noise_bias) ? std::sqrt(w_raw * w_raw - 0.85 * noise_bias * noise_bias) : 0.0;
        active_samples.push_back({cam_rate_samples[k].t_cam_reported_us, w_debiased});
      }
    }
  }
  const std::span<const VisualAngularRateSample> eval_samples =
      (active_samples.size() >= 16u)
          ? std::span<const VisualAngularRateSample>(active_samples)
          : cam_rate_samples;

  // Enforce common IMU support across the entire [search_min_us, search_max_us] sweep so boundary
  // candidates never drop high-rate endpoints!
  const std::int64_t imu_min = q_imu.front().first;
  const std::int64_t imu_max = q_imu.back().first;
  const std::int64_t h_us = static_cast<std::int64_t>(std::llround(half_dt_us));
  std::vector<VisualAngularRateSample> common_samples;
  common_samples.reserve(eval_samples.size());
  for (const auto& cs : eval_samples) {
    const std::int64_t tc = static_cast<std::int64_t>(cs.t_cam_reported_us);
    if ((tc - h_us - search_max_us) >= imu_min && (tc + h_us - search_min_us) <= imu_max) {
      common_samples.push_back(cs);
    }
  }
  const std::span<const VisualAngularRateSample> used_samples =
      (common_samples.size() >= 12u)
          ? std::span<const VisualAngularRateSample>(common_samples)
          : eval_samples;

  std::int64_t best_offset_us = 0;
  double best_score = -2.0;
  std::size_t best_idx = 0;
  std::vector<std::pair<std::int64_t, double>> curve;

  std::vector<double> vis_vals;
  std::vector<double> imu_vals;
  vis_vals.reserve(used_samples.size());
  imu_vals.reserve(used_samples.size());
  const double chord_dt_s = std::max(1e-4, static_cast<double>(2 * h_us) * 1e-6);

  for (std::int64_t cand_off = search_min_us; cand_off <= search_max_us;
       cand_off += search_step_us) {
    vis_vals.clear();
    imu_vals.clear();
    for (const auto& cs : used_samples) {
      const std::int64_t t_mid = static_cast<std::int64_t>(cs.t_cam_reported_us) - cand_off;
      Sophus::SO3d R0, R1;
      if (h_us >= 500 && interp_R_imu(t_mid - h_us, R0) && interp_R_imu(t_mid + h_us, R1)) {
        const double w_chord = (R0.inverse() * R1).log().norm() / chord_dt_s;
        vis_vals.push_back(cs.omega_norm_rad_s);
        imu_vals.push_back(w_chord);
      } else {
        bool valid = false;
        const double w_imu =
            interp_imu_omega_norm(imu_samples, t_mid, estimated_gyro_bias_rdf, &valid);
        if (valid) {
          vis_vals.push_back(cs.omega_norm_rad_s);
          imu_vals.push_back(w_imu);
        }
      }
    }
    if (vis_vals.size() < std::max<std::size_t>(4u, used_samples.size() / 2u)) {
      continue;
    }

    // Zero-phase symmetric 5-tap binomial filter [1, 4, 6, 4, 1]/16 cancels anti-correlated
    // (-n_k, +n_k) finite-difference corner-noise dipoles across BOTH series with zero phase shift!
    if (has_long_quiet_wait && vis_vals.size() >= 12u) {
      auto smooth5 = [](const std::vector<double>& src, std::vector<double>& dst) {
        dst = src;
        for (std::size_t k = 2; k + 2 < src.size(); ++k) {
          dst[k] = (src[k - 2] + 4.0 * src[k - 1] + 6.0 * src[k] +
                    4.0 * src[k + 1] + src[k + 2]) * 0.0625;
        }
      };
      std::vector<double> sv, si;
      smooth5(vis_vals, sv);
      smooth5(imu_vals, si);
      vis_vals.swap(sv);
      imu_vals.swap(si);
    }

    double mean_v = 0.0;
    double mean_i = 0.0;
    for (std::size_t k = 0; k < vis_vals.size(); ++k) {
      mean_v += vis_vals[k];
      mean_i += imu_vals[k];
    }
    mean_v /= static_cast<double>(vis_vals.size());
    mean_i /= static_cast<double>(imu_vals.size());

    double num = 0.0;
    double den_v = 0.0;
    double den_i = 0.0;
    for (std::size_t k = 0; k < vis_vals.size(); ++k) {
      const double dv = vis_vals[k] - mean_v;
      const double di = imu_vals[k] - mean_i;
      num += dv * di;
      den_v += dv * dv;
      den_i += di * di;
    }
    const double denom = std::sqrt(den_v * den_i);
    if (denom > 1e-9) {
      const double zncc = num / denom;
      if (zncc > best_score) {
        best_score = zncc;
        best_offset_us = cand_off;
        best_idx = curve.size();
      }
      curve.push_back({cand_off, zncc});
    }
  }

  if (best_idx > 0u && best_idx + 1u < curve.size()) {
    const double ym = curve[best_idx - 1u].second;
    const double y0 = curve[best_idx].second;
    const double yp = curve[best_idx + 1u].second;
    const double den = ym - 2.0 * y0 + yp;
    if (den < -1e-12) {
      const double frac = std::clamp(0.5 * (ym - yp) / (-den), -0.5, 0.5);
      best_offset_us = static_cast<std::int64_t>(
          std::lround(static_cast<double>(curve[best_idx].first) +
                      static_cast<double>(search_step_us) * frac));
    }
  }
  return best_offset_us;
}

std::optional<std::int64_t> NoCheatSensorInjector::estimate_preintegrated_so3_clock_offset_us(
    std::span<const CameraImuSample> imu_samples,
    std::span<const StampedVisualOrientationSample> cam_orient_samples,
    const Eigen::Vector3d& estimated_gyro_bias_rdf,
    std::int64_t search_min_us,
    std::int64_t search_max_us,
    std::int64_t search_step_us) {
  if (imu_samples.size() < 20u || cam_orient_samples.size() < 16u || search_step_us <= 0) {
    return std::nullopt;
  }

  std::vector<std::pair<std::int64_t, Sophus::SO3d>> q_imu;
  q_imu.reserve(imu_samples.size());
  Sophus::SO3d R_acc{};
  q_imu.push_back({static_cast<std::int64_t>(imu_samples.front().t_us), R_acc});
  for (std::size_t i = 1; i < imu_samples.size(); ++i) {
    const auto& s0 = imu_samples[i - 1];
    const auto& s1 = imu_samples[i];
    if (s1.t_us <= s0.t_us) continue;
    const double dt_s = static_cast<double>(s1.t_us - s0.t_us) * 1e-6;
    if (dt_s <= 0.050) {
      const Eigen::Vector3d w_mid =
          0.5 * ((s0.gyro_rad_s - estimated_gyro_bias_rdf) +
                 (s1.gyro_rad_s - estimated_gyro_bias_rdf));
      R_acc = R_acc * Sophus::SO3d::exp(w_mid * dt_s);
    }
    q_imu.push_back({static_cast<std::int64_t>(s1.t_us), R_acc});
  }

  auto interp_R_imu = [&](std::int64_t tq, Sophus::SO3d& out_R) -> bool {
    if (q_imu.size() < 2u || tq < q_imu.front().first || tq > q_imu.back().first) {
      return false;
    }
    auto it = std::lower_bound(
        q_imu.begin(), q_imu.end(), tq,
        [](const auto& e, std::int64_t t) { return e.first < t; });
    if (it == q_imu.begin()) {
      out_R = it->second;
      return true;
    }
    if (it == q_imu.end()) return false;
    const auto& a = *(it - 1);
    const auto& b = *it;
    const double u =
        (b.first > a.first)
            ? (static_cast<double>(tq - a.first) / static_cast<double>(b.first - a.first))
            : 0.0;
    out_R = a.second * Sophus::SO3d::exp(u * (a.second.inverse() * b.second).log());
    return true;
  };

  // Keep poses with common IMU support and isolate active maneuver window (so 500+ stationary
  // pad/hover frames before liftoff do not dilute the Huber cost curvature!).
  const std::int64_t imu_min = q_imu.front().first;
  const std::int64_t imu_max = q_imu.back().first;
  std::vector<StampedVisualOrientationSample> common;
  common.reserve(cam_orient_samples.size());
  for (const auto& sp : cam_orient_samples) {
    const std::int64_t tr = static_cast<std::int64_t>(sp.t_cam_reported_us);
    if ((tr - search_max_us) >= imu_min && (tr - search_min_us) <= imu_max) {
      common.push_back(sp);
    }
  }
  if (common.size() < 16u) {
    return std::nullopt;
  }

  std::vector<bool> excited(common.size(), false);
  for (std::size_t k = 1; k < common.size(); ++k) {
    const double dt_s =
        static_cast<double>(common[k].t_cam_reported_us - common[k - 1].t_cam_reported_us) * 1e-6;
    if (dt_s > 0.002 && dt_s < 0.050) {
      const double ang =
          (common[k - 1].R_cam_rdf_target * common[k].R_cam_rdf_target.inverse()).log().norm();
      if (ang / dt_s >= 0.75) {
        const std::size_t j0 = (k >= 3u) ? (k - 3u) : 0u;
        const std::size_t j1 = std::min(common.size() - 1u, k + 3u);
        for (std::size_t j = j0; j <= j1; ++j) excited[j] = true;
      }
    }
  }
  std::vector<StampedVisualOrientationSample> usable;
  for (std::size_t k = 0; k < common.size(); ++k) {
    if (excited[k]) usable.push_back(common[k]);
  }
  if (usable.size() < 16u) {
    usable = std::move(common);
  }

  const std::size_t n_p = usable.size();
  std::vector<Sophus::SO3d> qs(n_p);
  std::vector<Eigen::Vector3d> vecs(n_p);
  std::vector<double> ax_buf(n_p);
  std::vector<std::pair<std::int64_t, double>> cost_curve;
  double best_cost = 1e18;
  std::int64_t best_d = 0;
  std::size_t best_idx = 0;
  constexpr double kHuberDeltaRad = 0.0030;

  for (std::int64_t d = search_min_us; d <= search_max_us; d += search_step_us) {
    bool ok = true;
    for (std::size_t k = 0; k < n_p; ++k) {
      Sophus::SO3d R_i;
      if (!interp_R_imu(static_cast<std::int64_t>(usable[k].t_cam_reported_us) - d, R_i)) {
        ok = false;
        break;
      }
      qs[k] = R_i * usable[k].R_cam_rdf_target;
    }
    if (!ok) continue;
    const Sophus::SO3d Q_ref_inv = qs[n_p / 2u].inverse();
    for (std::size_t k = 0; k < n_p; ++k) {
      vecs[k] = (Q_ref_inv * qs[k]).log();
    }
    Eigen::Vector3d med = Eigen::Vector3d::Zero();
    for (int a = 0; a < 3; ++a) {
      for (std::size_t k = 0; k < n_p; ++k) ax_buf[k] = vecs[k][a];
      std::nth_element(
          ax_buf.begin(), ax_buf.begin() + static_cast<std::ptrdiff_t>(n_p / 2u), ax_buf.end());
      med[a] = ax_buf[n_p / 2u];
    }
    double c_sum = 0.0;
    for (std::size_t k = 0; k < n_p; ++k) {
      const double r = (vecs[k] - med).norm();
      c_sum += (r <= kHuberDeltaRad)
                   ? (0.5 * r * r)
                   : (kHuberDeltaRad * (r - 0.5 * kHuberDeltaRad));
    }
    const double mean_c = c_sum / static_cast<double>(n_p);
    if (mean_c < best_cost) {
      best_cost = mean_c;
      best_d = d;
      best_idx = cost_curve.size();
    }
    cost_curve.push_back({d, mean_c});
  }
  if (cost_curve.size() < 5u) {
    return std::nullopt;
  }
  if (best_idx > 0u && best_idx + 1u < cost_curve.size()) {
    const double ym = cost_curve[best_idx - 1u].second;
    const double y0 = cost_curve[best_idx].second;
    const double yp = cost_curve[best_idx + 1u].second;
    const double den = ym - 2.0 * y0 + yp;
    if (den > 1e-12) {
      const double frac = std::clamp(0.5 * (ym - yp) / den, -0.5, 0.5);
      best_d = static_cast<std::int64_t>(
          std::lround(static_cast<double>(cost_curve[best_idx].first) +
                      static_cast<double>(search_step_us) * frac));
    }
  }
  return best_d;
}

}  // namespace ar_fpv
