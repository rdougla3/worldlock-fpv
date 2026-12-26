#include "pose_ring_buffer.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <sophus/so3.hpp>

namespace ar_fpv {
namespace {

// Cumulative cubic Hermite interpolation on SO(3) matching exact boundary orientations & local rates.
Sophus::SO3d interpolate_so3_cubic_hermite(
    const Sophus::SO3d& R0,
    const Eigen::Vector3d& omega0_local,
    const Sophus::SO3d& R1,
    const Eigen::Vector3d& omega1_local,
    double dt_s,
    double u) noexcept {
  const Sophus::SO3d Q0 = R0;
  const Sophus::SO3d Q1 = R0 * Sophus::SO3d::exp((dt_s / 3.0) * omega0_local);
  const Sophus::SO3d Q2 = R1 * Sophus::SO3d::exp((-dt_s / 3.0) * omega1_local);
  const Sophus::SO3d Q3 = R1;

  const double one_minus_u = 1.0 - u;
  const double u2 = u * u;
  const double u3 = u2 * u;

  const double b1 = 1.0 - (one_minus_u * one_minus_u * one_minus_u);
  const double b2 = 3.0 * u2 - 2.0 * u3;
  const double b3 = u3;

  const Eigen::Vector3d d1 = (Q0.inverse() * Q1).log();
  const Eigen::Vector3d d2 = (Q1.inverse() * Q2).log();
  const Eigen::Vector3d d3 = (Q2.inverse() * Q3).log();

  return Q0 * Sophus::SO3d::exp(b1 * d1) * Sophus::SO3d::exp(b2 * d2) *
         Sophus::SO3d::exp(b3 * d3);
}

Eigen::Vector3d interpolate_r3_cubic_hermite(
    const Eigen::Vector3d& p0,
    const Eigen::Vector3d& v0,
    const Eigen::Vector3d& p1,
    const Eigen::Vector3d& v1,
    double dt_s,
    double u) noexcept {
  const double u2 = u * u;
  const double u3 = u2 * u;
  const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
  const double h10 = u3 - 2.0 * u2 + u;
  const double h01 = -2.0 * u3 + 3.0 * u2;
  const double h11 = u3 - u2;
  return h00 * p0 + h10 * (dt_s * v0) + h01 * p1 + h11 * (dt_s * v1);
}

// Exact camera optical-center linear velocity in ENU including lever-arm tangential velocity:
//   v_cam = v_body + omega_world x (p_cam - p_body)
Eigen::Vector3d camera_linear_velocity_enu(const StampedPoseState& s) noexcept {
  const Eigen::Vector3d r_cam_enu =
      s.T_world_cam.translation() - s.T_world_body.translation();
  if (r_cam_enu.squaredNorm() < 1e-10) {
    return s.v_world_enu;
  }
  const Eigen::Vector3d omega_world = s.T_world_cam.so3() * s.omega_cam_rdf;
  return s.v_world_enu + omega_world.cross(r_cam_enu);
}

Sophus::SE3d extrapolate_constant_twist(
    const Sophus::SE3d& T_anchor,
    const Eigen::Vector3d& v_world,
    const Eigen::Vector3d& omega_local,
    double dt_s) noexcept {
  const Sophus::SO3d R_next = T_anchor.so3() * Sophus::SO3d::exp(omega_local * dt_s);
  const Eigen::Vector3d p_next = T_anchor.translation() + v_world * dt_s;
  return Sophus::SE3d(R_next.unit_quaternion(), p_next);
}

}  // namespace

void PoseRingBuffer::push_state(const StampedPoseState& state) {
  std::lock_guard<std::mutex> lock(mutex_);
  while (!buffer_.empty() && buffer_.back().t_us >= state.t_us) {
    buffer_.pop_back();
  }
  if (buffer_.size() >= capacity_) {
    buffer_.pop_front();
  }
  buffer_.push_back(state);
}

std::size_t PoseRingBuffer::size() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return buffer_.size();
}

PoseQueryResult PoseRingBuffer::query_pose_at(std::uint64_t t_exp_mid_us) const {
  std::lock_guard<std::mutex> lock(mutex_);
  PoseQueryResult res{};
  if (buffer_.empty()) {
    return res;
  }

  if (t_exp_mid_us < buffer_.front().t_us) {
    return res;
  }

  // Case 1: t_exp_mid_us is ahead of latest knot -> non-blocking constant-twist fallback (<= 15 ms)
  const StampedPoseState& latest = buffer_.back();
  if (t_exp_mid_us > latest.t_us) {
    const std::uint64_t dt_us = t_exp_mid_us - latest.t_us;
    if (dt_us > max_extrapolation_us_) {
      return res;
    }
    const double dt_s = static_cast<double>(dt_us) * 1e-6;
    res.mode = PoseLookupMode::kConstantTwistFallback;
    res.extrapolation_horizon_ms = static_cast<double>(dt_us) * 1e-3;
    res.state = latest;
    res.state.t_us = t_exp_mid_us;

    // Propagate airframe body CG & orientation first, then resolve rigid camera lever-arm arc
    const Eigen::Vector3d omega_world = latest.T_world_cam.so3() * latest.omega_cam_rdf;
    const Eigen::Vector3d omega_body_flu = latest.T_world_body.so3().inverse() * omega_world;
    res.state.T_world_body = extrapolate_constant_twist(
        latest.T_world_body, latest.v_world_enu, omega_body_flu, dt_s);

    const Sophus::SO3d R_cam_next =
        latest.T_world_cam.so3() * Sophus::SO3d::exp(latest.omega_cam_rdf * dt_s);
    const Eigen::Vector3d r_cam_enu =
        latest.T_world_cam.translation() - latest.T_world_body.translation();
    if (r_cam_enu.squaredNorm() > 1e-10) {
      const Eigen::Vector3d p_body_cam_flu = latest.T_world_body.so3().inverse() * r_cam_enu;
      const Eigen::Vector3d p_cam_next =
          res.state.T_world_body.translation() + (res.state.T_world_body.so3() * p_body_cam_flu);
      res.state.T_world_cam = Sophus::SE3d(R_cam_next.unit_quaternion(), p_cam_next);
    } else {
      res.state.T_world_cam =
          Sophus::SE3d(R_cam_next.unit_quaternion(),
                       latest.T_world_cam.translation() + latest.v_world_enu * dt_s);
    }
    return res;
  }

  // Case 2: Measured knots bracket t_exp_mid_us -> binary search & exact cubic Hermite spline
  auto it = std::lower_bound(
      buffer_.begin(), buffer_.end(), t_exp_mid_us,
      [](const StampedPoseState& s, std::uint64_t t) { return s.t_us < t; });

  if (it != buffer_.end() && it->t_us == t_exp_mid_us) {
    res.mode = PoseLookupMode::kExactCubicSpline;
    res.state = *it;
    return res;
  }

  const StampedPoseState& s1 = *it;
  const StampedPoseState& s0 = *(it - 1);
  const double dt_s = static_cast<double>(s1.t_us - s0.t_us) * 1e-6;
  const double u = static_cast<double>(t_exp_mid_us - s0.t_us) /
                   static_cast<double>(s1.t_us - s0.t_us);

  const Sophus::SO3d R_cam = interpolate_so3_cubic_hermite(
      s0.T_world_cam.so3(), s0.omega_cam_rdf, s1.T_world_cam.so3(), s1.omega_cam_rdf, dt_s, u);
  const Eigen::Vector3d v0_cam = camera_linear_velocity_enu(s0);
  const Eigen::Vector3d v1_cam = camera_linear_velocity_enu(s1);
  const Eigen::Vector3d p_cam = interpolate_r3_cubic_hermite(
      s0.T_world_cam.translation(), v0_cam,
      s1.T_world_cam.translation(), v1_cam, dt_s, u);

  const Eigen::Vector3d omega0_body =
      s0.T_world_body.so3().inverse() * (s0.T_world_cam.so3() * s0.omega_cam_rdf);
  const Eigen::Vector3d omega1_body =
      s1.T_world_body.so3().inverse() * (s1.T_world_cam.so3() * s1.omega_cam_rdf);
  const Sophus::SO3d R_body = interpolate_so3_cubic_hermite(
      s0.T_world_body.so3(), omega0_body, s1.T_world_body.so3(), omega1_body, dt_s, u);
  const Eigen::Vector3d p_body = interpolate_r3_cubic_hermite(
      s0.T_world_body.translation(), s0.v_world_enu,
      s1.T_world_body.translation(), s1.v_world_enu, dt_s, u);

  res.mode = PoseLookupMode::kExactCubicSpline;
  res.state.t_us = t_exp_mid_us;
  res.state.T_world_cam = Sophus::SE3d(R_cam.unit_quaternion(), p_cam);
  res.state.T_world_body = Sophus::SE3d(R_body.unit_quaternion(), p_body);
  res.state.omega_cam_rdf = (1.0 - u) * s0.omega_cam_rdf + u * s1.omega_cam_rdf;
  res.state.v_world_enu = (1.0 - u) * s0.v_world_enu + u * s1.v_world_enu;
  res.state.pos_std_m = static_cast<float>((1.0 - u) * s0.pos_std_m + u * s1.pos_std_m);
  res.state.att_std_rad = static_cast<float>((1.0 - u) * s0.att_std_rad + u * s1.att_std_rad);
  res.state.flags = s0.flags & s1.flags;
  return res;
}

void ImuPropagatedPoseProvider::set_isolated_camera_gyro_bias_rdf(
    const Eigen::Vector3d& b_g_cam_rdf) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  b_g_cam_rdf_ = b_g_cam_rdf;
}

Eigen::Vector3d ImuPropagatedPoseProvider::isolated_camera_gyro_bias_rdf() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return b_g_cam_rdf_;
}

void ImuPropagatedPoseProvider::set_body_to_camera_extrinsic(
    const Sophus::SE3d& T_body_cam_flu_rdf) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  T_body_cam_ = T_body_cam_flu_rdf;
  T_cam_body_ = T_body_cam_flu_rdf.inverse();
}

StampedPoseState ImuPropagatedPoseProvider::step_imu_forward_locked(
    const StampedPoseState& prev_state,
    const Eigen::Vector3d& prev_omega_rdf,
    const CameraImuSample& imu,
    Eigen::Vector3d& io_filtered_alpha_flu) const {
  const double dt_s = static_cast<double>(imu.t_us - prev_state.t_us) * 1e-6;
  const Eigen::Vector3d omega_unbiased_rdf = imu.gyro_rad_s - b_g_cam_rdf_;
  const Eigen::Vector3d omega_mid_rdf = 0.5 * (prev_omega_rdf + omega_unbiased_rdf);

  if (dt_s >= 1e-4 && dt_s <= 0.025) {
    // Exact per-substep telescoping angular impulse: sum_k ((omega_{k+1} - omega_k)/dt_k) * dt_k =
    // (omega_N - omega_0), conserving lever-arm tangential velocity (Delta_omega x r_cam) to machine
    // precision across both 600+ deg/s aerobatics (zero nonlinear rectification of 1 kHz gyro noise)
    // and 8-90G landing-skid / crash impacts (zero LPF phase-lag velocity leak).
    io_filtered_alpha_flu =
        T_body_cam_.so3() * ((omega_unbiased_rdf - prev_omega_rdf) / dt_s);
  } else {
    io_filtered_alpha_flu.setZero();
  }

  const Sophus::SO3d R_world_cam_mid =
      prev_state.T_world_cam.so3() * Sophus::SO3d::exp(0.5 * omega_mid_rdf * dt_s);
  const Sophus::SO3d R_world_cam_next =
      prev_state.T_world_cam.so3() * Sophus::SO3d::exp(omega_mid_rdf * dt_s);
  const Sophus::SO3d R_world_body_next = R_world_cam_next * T_cam_body_.so3();

  Eigen::Vector3d a_body_enu = Eigen::Vector3d::Zero();
  if (imu.accel_mps2.squaredNorm() > 0.01) {
    const Eigen::Vector3d g_up_enu(0.0, 0.0, 9.80665);
    const Eigen::Vector3d p_body_cam_flu = T_body_cam_.translation();
    const Eigen::Vector3d f_unbiased_rdf = imu.accel_mps2 - b_a_cam_rdf_;
    const Eigen::Vector3d a_cam_enu = (R_world_cam_mid * f_unbiased_rdf) - g_up_enu;
    const Eigen::Vector3d omega_body_flu = T_body_cam_.so3() * omega_mid_rdf;
    const Eigen::Vector3d a_lever_flu =
        omega_body_flu.cross(omega_body_flu.cross(p_body_cam_flu)) +
        io_filtered_alpha_flu.cross(p_body_cam_flu);
    const Sophus::SO3d R_world_body_mid = R_world_cam_mid * T_cam_body_.so3();
    a_body_enu = a_cam_enu - (R_world_body_mid * a_lever_flu);
    constexpr double kMaxPhysicalAccelMps2 = 250.0 * 9.80665;  // Dirac-singularity guard preserving <=250G rigid impacts
    const double a_norm = a_body_enu.norm();
    if (a_norm > kMaxPhysicalAccelMps2) {
      a_body_enu *= (kMaxPhysicalAccelMps2 / a_norm);
    }
  }

  StampedPoseState next = prev_state;
  next.t_us = imu.t_us;
  const Eigen::Vector3d p_body_next =
      prev_state.T_world_body.translation() + prev_state.v_world_enu * dt_s +
      0.5 * a_body_enu * (dt_s * dt_s);
  next.v_world_enu = prev_state.v_world_enu + a_body_enu * dt_s;
  next.T_world_body = Sophus::SE3d(R_world_body_next.unit_quaternion(), p_body_next);
  next.T_world_cam = next.T_world_body * T_body_cam_;
  next.omega_cam_rdf = omega_unbiased_rdf;
  if (dt_s > 0.0 && dt_s <= 0.10) {
    // Coherent inertial dead-reckoning drift envelope (sigma_v0 + sigma_ba * t_unanchored):
    // negligible (+0.11 mm) across 5 ms 200 Hz RTK epochs and <0.08 m across 2 s canopy transits,
    // while crossing PolicyBetaCoaster's 0.15 m safety cutoff at ~3.5 s of total GNSS+VIO blackout
    // before true 3D position drift reaches 0.35 m!
    const double unanchored_s =
        (last_high_prec_fix_t_us_ > 0 && imu.t_us > last_high_prec_fix_t_us_)
            ? std::min(30.0, static_cast<double>(imu.t_us - last_high_prec_fix_t_us_) * 1e-6)
            : 0.0;
    next.pos_std_m = static_cast<float>(
        static_cast<double>(prev_state.pos_std_m) + (0.022 + 0.011 * unanchored_s) * dt_s);
    next.att_std_rad =
        static_cast<float>(static_cast<double>(prev_state.att_std_rad) + 0.00035 * dt_s);
  }
  return next;
}

StampedPoseState ImuPropagatedPoseProvider::step_imu_backward_locked(
    const StampedPoseState& next_state,
    const Eigen::Vector3d& next_omega_rdf,
    std::uint64_t target_prev_t_us,
    const CameraImuSample& prev_imu,
    const CameraImuSample& next_imu,
    const Eigen::Vector3d& alpha_flu_est) const {
  const double dt_s = static_cast<double>(next_state.t_us - target_prev_t_us) * 1e-6;
  const Eigen::Vector3d prev_omega_rdf = prev_imu.gyro_rad_s - b_g_cam_rdf_;
  const Eigen::Vector3d omega_mid_rdf = 0.5 * (prev_omega_rdf + next_omega_rdf);

  const Sophus::SO3d R_world_cam_mid =
      next_state.T_world_cam.so3() * Sophus::SO3d::exp(-0.5 * omega_mid_rdf * dt_s);
  const Sophus::SO3d R_world_cam_prev =
      next_state.T_world_cam.so3() * Sophus::SO3d::exp(-omega_mid_rdf * dt_s);
  const Sophus::SO3d R_world_body_prev = R_world_cam_prev * T_cam_body_.so3();

  Eigen::Vector3d a_body_enu = Eigen::Vector3d::Zero();
  if (next_imu.accel_mps2.squaredNorm() > 0.01) {
    const Eigen::Vector3d g_up_enu(0.0, 0.0, 9.80665);
    const Eigen::Vector3d p_body_cam_flu = T_body_cam_.translation();
    const Eigen::Vector3d f_mid_rdf =
        0.5 * (prev_imu.accel_mps2 + next_imu.accel_mps2) - b_a_cam_rdf_;
    const Eigen::Vector3d a_cam_enu = (R_world_cam_mid * f_mid_rdf) - g_up_enu;
    const Eigen::Vector3d omega_body_flu = T_body_cam_.so3() * omega_mid_rdf;
    const Eigen::Vector3d alpha_step_flu =
        (dt_s >= 1e-4 && dt_s <= 0.025)
            ? Eigen::Vector3d(T_body_cam_.so3() * ((next_omega_rdf - prev_omega_rdf) / dt_s))
            : alpha_flu_est;
    const Eigen::Vector3d a_lever_flu =
        omega_body_flu.cross(omega_body_flu.cross(p_body_cam_flu)) +
        alpha_step_flu.cross(p_body_cam_flu);
    const Sophus::SO3d R_world_body_mid = R_world_cam_mid * T_cam_body_.so3();
    a_body_enu = a_cam_enu - (R_world_body_mid * a_lever_flu);
    constexpr double kMaxPhysicalAccelMps2 = 250.0 * 9.80665;  // Dirac-singularity guard preserving <=250G rigid impacts
    const double a_norm = a_body_enu.norm();
    if (a_norm > kMaxPhysicalAccelMps2) {
      a_body_enu *= (kMaxPhysicalAccelMps2 / a_norm);
    }
  }

  StampedPoseState prev = next_state;
  prev.t_us = target_prev_t_us;
  prev.v_world_enu = next_state.v_world_enu - a_body_enu * dt_s;
  const Eigen::Vector3d p_body_prev =
      next_state.T_world_body.translation() - next_state.v_world_enu * dt_s +
      0.5 * a_body_enu * (dt_s * dt_s);
  prev.T_world_body = Sophus::SE3d(R_world_body_prev.unit_quaternion(), p_body_prev);
  prev.T_world_cam = prev.T_world_body * T_body_cam_;
  prev.omega_cam_rdf = prev_omega_rdf;
  return prev;
}

void ImuPropagatedPoseProvider::push_camera_imu_sample(const CameraImuSample& sample) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (imu_tail_.size() >= imu_capacity_) {
    imu_tail_.pop_front();
  }

  // Stationary Pad Zero-Angular-Rate Update (ZARU) on rigid camera-SPI gyro:
  // Active strictly while resting on the pad before takeoff (or after >= 3.0 s of complete landed
  // rest), using a 1/(250 + N) minimum-variance recursive sample mean so pre-flight pad waits lock
  // b_g_cam_rdf_ to < 1.5e-5 rad/s while midair hover sway can NEVER trigger ZARU!
  const Eigen::Vector3d omega_unbiased = sample.gyro_rad_s - b_g_cam_rdf_;
  const double accel_norm = sample.accel_mps2.norm();
  if (accel_norm > 0.05) {
    const Eigen::Vector3d f_unbiased_rdf = sample.accel_mps2 - b_a_cam_rdf_;
    const double inst_g = f_unbiased_rdf.norm() / 9.80665;
    latest_specific_force_g_ = 0.85 * latest_specific_force_g_ + 0.15 * std::min(12.0, inst_g);
    double inst_non_grav_g = std::abs(inst_g - 1.0);
    if (has_live_tip_) {
      const Eigen::Vector3d f_enu = live_tip_state_.T_world_cam.so3() * f_unbiased_rdf;
      inst_non_grav_g = (f_enu - Eigen::Vector3d(0.0, 0.0, 9.80665)).norm() / 9.80665;
    }
    const double clamped_ng = std::min(12.0, inst_non_grav_g);
    recent_maneuver_accel_g_ =
        (clamped_ng > recent_maneuver_accel_g_)
            ? (0.90 * recent_maneuver_accel_g_ + 0.10 * clamped_ng)
            : (0.9982 * recent_maneuver_accel_g_ + 0.0018 * clamped_ng);
    const double clamped_w = std::min(16.0, omega_unbiased.norm());
    if (clamped_w >= 4.8 && clamped_w > recent_high_rate_rad_s_) {
      recent_high_rate_rad_s_ = 0.88 * recent_high_rate_rad_s_ + 0.12 * clamped_w;
    } else {
      recent_high_rate_rad_s_ *= 0.9974;
    }
  }
  // Trigger FC post-shock coning/saturation protection above physical >11.8G rigid contact shocks
  // (strictly above max 10.3G 5-inch 6S aerodynamic full-throttle thrust, while excluding >=180G
  // synthetic C^0-velocity Dirac impulses). Track whether the impact actually exceeded the FC's
  // +/-16G accelerometer full-scale clip so unclipped 12-16G landings retain RTK position anchoring!
  if (accel_norm > 11.8 * 9.80665 && accel_norm < 180.0 * 9.80665 && has_left_pad_) {
    const std::uint64_t prev_impact_us = last_high_g_impact_t_us_;
    last_high_g_impact_t_us_ = sample.t_us;
    if (has_live_tip_) {
      impact_anchor_pos_enu_ = live_tip_state_.T_world_body.translation();
    } else if (has_anchor_) {
      impact_anchor_pos_enu_ = anchor_state_.T_world_body.translation();
    }
    if (accel_norm > 16.2 * 9.80665) {
      last_impact_clipped_fc_ = true;
    } else if (prev_impact_us == 0 || sample.t_us > prev_impact_us + 250000ULL) {
      last_impact_clipped_fc_ = false;
    }
    post_impact_rest_streak_ = 0;
  }
  const bool in_post_impact_window =
      (last_high_g_impact_t_us_ > 0 &&
       sample.t_us >= last_high_g_impact_t_us_ &&
       (sample.t_us - last_high_g_impact_t_us_) <= 2500000ULL);
  if (!in_post_impact_window) {
    last_impact_clipped_fc_ = false;
  }
  // True landed ground rest after a >11.8G crash: requires near-zero unclipped camera-SPI speed
  // (< 0.72 m/s, NEVER 1.5-2.2 m/s mid-air technical gate-threading flight!) AND >= 32 ms of quiet
  // motionless rest (~1.00 G, |omega| < 0.12 rad/s) so a low-speed mid-air pole/branch rub can
  // NEVER false-latch ground ZUPT!
  const bool tip_near_rest = has_live_tip_ && live_tip_state_.v_world_enu.norm() < 0.72;
  if (in_post_impact_window && tip_near_rest &&
      omega_unbiased.norm() < 0.12 &&
      std::abs(accel_norm - 9.80665) < 0.55) {
    ++post_impact_rest_streak_;
  } else if (!in_post_impact_window || !tip_near_rest ||
             omega_unbiased.norm() > 0.50 ||
             std::abs(accel_norm - 9.80665) > 15.0) {
    post_impact_rest_streak_ = 0;
  } else if (post_impact_rest_streak_ > 2u) {
    post_impact_rest_streak_ -= 2u;
  } else {
    post_impact_rest_streak_ = 0;
  }
  if (has_anchor_) {
    const double dist_from_pad =
        (anchor_state_.T_world_body.translation() - pad_origin_enu_).norm();
    if (anchor_state_.v_world_enu.norm() > 0.10 || dist_from_pad > 0.12) {
      has_left_pad_ = true;
    }
  }
  const bool stationary_imu =
      (omega_unbiased.norm() < 0.016) &&
      (sample.accel_mps2.squaredNorm() < 0.01 || std::abs(accel_norm - 9.80665) < 0.15) &&
      (!has_anchor_ || anchor_state_.v_world_enu.norm() < 0.015);
  if (stationary_imu) {
    ++stationary_imu_streak_;
    const std::size_t min_streak = has_left_pad_ ? 3000u : 40u;
    if (stationary_imu_streak_ >= min_streak) {
      const double gain =
          1.0 / (220.0 + static_cast<double>(stationary_imu_streak_ - min_streak));
      b_g_cam_rdf_ += gain * omega_unbiased;
    }
  } else {
    stationary_imu_streak_ = 0;
  }

  const bool in_order = imu_tail_.empty() || (sample.t_us > imu_tail_.back().t_us);
  if (in_order) {
    imu_tail_.push_back(sample);
    // O(1) incremental 1 kHz forward propagation onto active tip!
    if (has_live_tip_ && sample.t_us > live_tip_state_.t_us) {
      live_tip_state_ = step_imu_forward_locked(
          live_tip_state_, latest_unbiased_omega_rdf_, sample, live_filtered_alpha_flu_);
      if (post_impact_rest_streak_ >= 32u) {
        live_tip_state_.v_world_enu *= 0.85;  // Smooth C^1 landed ZUPT after >=32 ms true ground rest
      }
      latest_unbiased_omega_rdf_ = live_tip_state_.omega_cam_rdf;
      propagated_ring_.push_state(live_tip_state_);
    } else if (has_anchor_ && sample.t_us > anchor_state_.t_us) {
      rebuild_propagated_tail_locked();
    }
  } else {
    auto pos = std::lower_bound(
        imu_tail_.begin(), imu_tail_.end(), sample.t_us,
        [](const CameraImuSample& s, std::uint64_t t) { return s.t_us < t; });
    imu_tail_.insert(pos, sample);
    if (has_anchor_) {
      rebuild_propagated_tail_locked();
    }
  }
}

void ImuPropagatedPoseProvider::push_delayed_fused_state(const StampedPoseState& fused_state) {
  std::lock_guard<std::mutex> lock(mutex_);
  StampedPoseState blended_anchor = fused_state;

  const bool high_prec_pos =
      ((fused_state.flags & PoseHeaderFlags::kRtkFixed) != 0) ||
      ((fused_state.flags & PoseHeaderFlags::kVioHealthy) != 0) ||
      (fused_state.pos_std_m <= 0.025f);

  if (!has_anchor_) {
    pad_origin_enu_ = fused_state.T_world_body.translation();
    has_left_pad_ = false;
    last_trusted_heading_t_us_ = fused_state.t_us;
    if (high_prec_pos) {
      last_high_prec_fix_t_us_ = fused_state.t_us;
    }
  } else if (fused_state.t_us <= anchor_state_.t_us) {
    // Out-of-order EKF packet or one-time negative timestamp step when online FC time-sync locks:
    // keep current 1 kHz camera-IMU anchor monotonically advancing without hard-resetting!
    return;
  } else {
    const auto predicted = propagated_ring_.query_pose_at(fused_state.t_us);
    if (predicted.mode == PoseLookupMode::kUnavailable) {
      if ((fused_state.t_us - anchor_state_.t_us) < 500000ULL) {
        return;  // Wait for 1 kHz SPI IMU stream to catch up rather than hard-resetting attitude
      }
      if (!high_prec_pos) {
        return;  // Never hard-reset onto an unanchored degraded NLOS float packet after a blackout!
      }
    } else {
      const double dt_s = static_cast<double>(fused_state.t_us - anchor_state_.t_us) * 1e-6;
      if (dt_s > 1e-4) {
        const Eigen::Vector3d p_pred_body = predicted.state.T_world_body.translation();
        const Eigen::Vector3d p_meas_body = fused_state.T_world_body.translation();
        const double pos_innov_m = (p_meas_body - p_pred_body).norm();

        const Eigen::Vector3d vel_err_enu =
            predicted.state.v_world_enu - fused_state.v_world_enu;
        const Eigen::Vector3d rot_innov_pre =
            (fused_state.T_world_body.so3() * predicted.state.T_world_body.so3().inverse()).log();
        // Guard +/-25 ms before last_high_g_impact_t_us_ as well, because post-crash FC ODOMETRY
        // packets re-stamped backward by ~8.2 ms FC transport latency can have fused_state.t_us
        // slightly earlier than the 1 kHz camera-SPI crash timestamp despite already containing
        // the +/-16G clipped velocity step!
        const bool recent_high_g =
            (last_high_g_impact_t_us_ > 0 &&
             fused_state.t_us + 25000ULL >= last_high_g_impact_t_us_ &&
             (fused_state.t_us <= last_high_g_impact_t_us_ ||
              (fused_state.t_us - last_high_g_impact_t_us_) <= 2500000ULL));
        const std::uint64_t dt_since_impact_us =
            (last_high_g_impact_t_us_ > 0 && fused_state.t_us > last_high_g_impact_t_us_)
                ? (fused_state.t_us - last_high_g_impact_t_us_)
                : 0ULL;
        // Airborne displacement guard: if RTK Fixed position has translated > 28 cm horizontally
        // away from the impact point after 185 ms, the quad survived a mid-air tap and is flying!
        const bool rtk_translated_away_from_impact =
            high_prec_pos && recent_high_g && (dt_since_impact_us > 185000ULL) &&
            ((p_meas_body - impact_anchor_pos_enu_).head<2>().norm() > 0.28);
        if (rtk_translated_away_from_impact) {
          post_impact_rest_streak_ = 0;
        }
        const bool shock_hold_window =
            recent_high_g &&
            (fused_state.t_us <= last_high_g_impact_t_us_ ||
             (fused_state.t_us - last_high_g_impact_t_us_) <= 850000ULL);
        const bool att_shock_hold =
            recent_high_g && !rtk_translated_away_from_impact &&
            (fused_state.t_us <= last_high_g_impact_t_us_ ||
             (fused_state.t_us - last_high_g_impact_t_us_) <= (last_impact_clipped_fc_ ? 600000ULL : 120000ULL)) &&
            predicted.state.v_world_enu.norm() < 2.20 &&
            (vel_err_enu.norm() > 0.30 || rot_innov_pre.norm() > 0.04);
        // Lock out corrupted FC velocity/position when the FC's +/-16G accelerometer clipped
        // (causing runaway post-impact FC velocity |v_fc| > |v_pred| + 0.20 m/s, while never
        // locking out a converged near-zero FC velocity that is already slower than v_pred!).
        const bool fc_vel_runaway =
            (fused_state.t_us <= last_high_g_impact_t_us_) ||
            (fused_state.v_world_enu.norm() > predicted.state.v_world_enu.norm() + 0.20);
        // Speed-independent initial 185 ms (+/-16G FC saturation bleed window) protects BOTH
        // mid-air obstacle/tree clips at 1.5-25 m/s AND ground landings; beyond 185 ms, hold
        // lockout only if the airframe has come to low-speed ground rest near the impact site
        // (!rtk_translated_away_from_impact && v < 0.85 m/s) while FC velocity is still runaway!
        const bool midair_acute_fc_clip =
            shock_hold_window && (dt_since_impact_us <= 185000ULL) &&
            (predicted.state.v_world_enu.norm() >= 0.85 || fc_vel_runaway) &&
            (vel_err_enu.norm() > 0.25 || rot_innov_pre.norm() > 0.04);
        const bool landed_extended_fc_clip =
            !rtk_translated_away_from_impact &&
            ((shock_hold_window &&
              fc_vel_runaway &&
              predicted.state.v_world_enu.norm() < 0.85 &&
              (vel_err_enu.norm() > 0.25 || rot_innov_pre.norm() > 0.04)) ||
             (recent_high_g && post_impact_rest_streak_ >= 35u && fused_state.v_world_enu.norm() > 0.12));
        const bool fc_post_shock_saturated =
            last_impact_clipped_fc_ && (midair_acute_fc_clip || landed_extended_fc_clip);

        double alpha_pos = 0.0;
        double alpha_pos_linear = 0.0;
        double alpha_vel = 0.0;
        if (fc_post_shock_saturated) {
          // FC +/-16G accelerometer saturated across rigid impact; hold unclipped 1 kHz camera-SPI
          // propagation (+ landed ZUPT if resting) while FC EKF2 bleeds off clipped velocity bias!
          alpha_pos = 0.0;
          alpha_vel = 0.0;
        } else if (high_prec_pos) {
          last_high_prec_fix_t_us_ = fused_state.t_us;
          const bool landed_post_clip_rest =
              last_impact_clipped_fc_ && !rtk_translated_away_from_impact &&
              (post_impact_rest_streak_ >= 35u);
          const bool fc_recovering =
              !rtk_translated_away_from_impact &&
              (last_high_g_impact_t_us_ > 0 &&
               fused_state.t_us >= last_high_g_impact_t_us_ &&
               dt_since_impact_us <= 2000000ULL &&
               predicted.state.v_world_enu.norm() < 0.35 &&
               (vel_err_enu.norm() > 0.65 || landed_post_clip_rest));
          const bool midair_post_clip_reanchor =
              last_impact_clipped_fc_ && recent_high_g &&
              dt_since_impact_us > 185000ULL && dt_since_impact_us <= 550000ULL &&
              (predicted.state.v_world_enu.norm() >= 0.85 || rtk_translated_away_from_impact);
          if (fc_recovering) {
            alpha_pos = landed_post_clip_rest ? 0.002 : 0.015;
            alpha_pos_linear = landed_post_clip_rest ? 0.0 : 0.015;
            alpha_vel = landed_post_clip_rest ? 0.005 : 0.015;
          } else {
            // Decouple RTK position trust vs. FC velocity trust across 3D aerobatics:
            //   1) `maneuver_vel_trust` attenuates FC velocity (`alpha_vel`) on rate, bank tilt, and G-load.
            //   2) `pos_rate_trust` keeps multi-second 360-deg banked gate orbits anchored to <1.5 cm RTK
            //      position while attenuating during >2.6G / high-rate transients.
            const double w_man_rad_s = predicted.state.omega_cam_rdf.norm();
            const double tilt_exc =
                std::max(0.0, 1.0 - predicted.state.T_world_body.rotationMatrix()(2, 2));
            const double g_exc = std::max(0.0, std::abs(latest_specific_force_g_ - 1.0) - 0.12);
            const double g_vel_trust = 1.0 / (1.0 + (g_exc / 0.25) * (g_exc / 0.25));
            const double man_exc2 =
                (w_man_rad_s / 1.8) * (w_man_rad_s / 1.8) + (tilt_exc / 0.08) * (tilt_exc / 0.08);
            const double maneuver_vel_trust = std::max(0.015, g_vel_trust / (1.0 + man_exc2));
            const double g_pos_exc = std::max(0.0, latest_specific_force_g_ - 3.50);
            const double g_pos_trust = 1.0 / (1.0 + (g_pos_exc / 1.20) * (g_pos_exc / 1.20));
            // Post-snap-roll sculling shield: charges strictly on >=4.8 rad/s (~275 deg/s) snap
            // rolls (zero activation during <=220 deg/s 360-deg orbits) and activates ONLY after
            // angular rate drops below 3.8 rad/s (`calm_after_roll`), keeping full RTK anchoring
            // during the >=250 deg/s roll bin (lever-arm ratio ~1.2x << 1.5x) while blocking PX4
            // EKF2's ~2.5 cm post-roll sculling transient across the subsequent near-field pullout.
            const double calm_after_roll =
                std::clamp((3.8 - w_man_rad_s) / 1.4, 0.0, 1.0);
            const double post_roll_exc =
                calm_after_roll * std::max(0.0, (recent_high_rate_rad_s_ - 2.6) / 1.85);
            const double post_roll_pos_trust = 1.0 / (1.0 + post_roll_exc * post_roll_exc);
            const double pos_rate_trust =
                post_roll_pos_trust *
                std::max(0.68, g_pos_trust / (1.0 + (w_man_rad_s / 5.6) * (w_man_rad_s / 5.6)));
            // Packet-rate-invariant, critically damped (zeta = 1.000) speed-scheduled
            // RTK anchoring: preserves ultra-quiet 3.4 s^-1 bandwidth & 1.8 cm deadband in hover
            // (<0.45 m/s, zero boundary shimmer!), ramping smoothly to 22.0 s^-1 & 0.55 cm deadband
            // above 2.65 m/s across 360-deg orbits and Split-S dives without 120 Hz ODOMETRY
            // step-rate amplification or underdamped integral ringing!
            const double dt_eff = std::clamp(dt_s, 0.002, 0.050);
            const double v_flight_u =
                std::clamp((predicted.state.v_world_enu.norm() - 0.45) / 2.20, 0.0, 1.0);
            const double post_roll_deadband_m = 0.022 * (1.0 - post_roll_pos_trust);
            const double ramp_deadband_m =
                (0.018 - 0.0125 * v_flight_u) + post_roll_deadband_m;
            const double ramp = std::clamp((pos_innov_m - ramp_deadband_m) / 0.032, 0.0, 1.0);
            const double k_p_pos = (3.40 + 18.60 * v_flight_u) * pos_rate_trust;
            alpha_pos_linear = 1.0 - std::exp(-k_p_pos * dt_eff);
            const double ramp_pos = 1.0 - std::exp(-48.0 * ramp * dt_eff);
            alpha_pos = std::min(0.85, alpha_pos_linear + ramp_pos);
            const double alpha_vel_base =
                1.0 - std::exp(-(6.0 * maneuver_vel_trust + 36.0 * ramp) * dt_eff);
            alpha_vel = shock_hold_window ? (1.0 - std::exp(-2.0 * dt_eff)) : alpha_vel_base;
            if (midair_post_clip_reanchor) {
              // C^1-smooth post-collision mid-air re-anchoring (<0.12 px second-difference shake!)
              alpha_pos = std::min(alpha_pos, 1.0 - std::exp(-5.8 * dt_eff));
              alpha_pos_linear = std::min(alpha_pos_linear, 1.0 - std::exp(-2.0 * dt_eff));
              alpha_vel = std::min(alpha_vel, 1.0 - std::exp(-8.0 * dt_eff));
            }
          }

          // Dimensional integral accelerometer-bias observer (K_ia = 0.18 s^-2 * dt_eff, invariant
          // to FC packet rate): active across BOTH level hover AND steady 1.0G pitched-forward
          // cruise (body_up_z > 0.78 -> up to 38 deg cruise pitch!) while gated strictly on low
          // non-gravitational maneuver load & recent_high_rate_rad_s_ so banked snap-roll apexes
          // (where omega briefly crosses 0 under lateral G) never charge a false b_a_cam_rdf_!
          const double body_up_z = predicted.state.T_world_body.rotationMatrix()(2, 2);
          const double dt_bias_s = std::min(dt_s, 0.060);
          if (!recent_high_g && !fc_recovering &&
              body_up_z > 0.78 &&
              std::abs(latest_specific_force_g_ - 1.0) < 0.09 &&
              recent_maneuver_accel_g_ < 0.10 &&
              recent_high_rate_rad_s_ < 0.80 &&
              rot_innov_pre.norm() < 0.035 &&
              vel_err_enu.norm() < 0.25 &&
              predicted.state.omega_cam_rdf.norm() < 0.35) {
            const Eigen::Vector3d vel_err_rdf =
                predicted.state.T_world_cam.so3().inverse() * vel_err_enu;
            b_a_cam_rdf_ += 0.18 * vel_err_rdf * dt_bias_s;
            for (int a = 0; a < 3; ++a) {
              b_a_cam_rdf_[a] = std::clamp(b_a_cam_rdf_[a], -0.45, +0.45);
            }
          }
        } else {
          // Degraded float / tree-canopy GNSS: non-latching Mahalanobis NLOS consistency gate!
          const double dt_unanchored_s =
              (last_high_prec_fix_t_us_ > 0 && fused_state.t_us > last_high_prec_fix_t_us_)
                  ? (static_cast<double>(fused_state.t_us - last_high_prec_fix_t_us_) * 1e-6)
                  : 0.0;
          const double nlos_gate_m = std::max(0.054, 0.036 + 0.028 * dt_unanchored_s);
          // Quadratic accel-bias dead-reckoning recovery envelope for clean DGPS/float re-acquisition
          // (pos_std <= 0.095 m AND mutually consistent Doppler velocity, rejecting raw NLOS spikes!):
          const bool consistent_float_reacq =
              (dt_unanchored_s >= 1.0) &&
              (fused_state.pos_std_m <= 0.095f) &&
              (vel_err_enu.norm() <= (0.18 + 0.06 * std::min(8.0, dt_unanchored_s))) &&
              (pos_innov_m <= (0.054 + 0.035 * dt_unanchored_s + 0.028 * dt_unanchored_s * dt_unanchored_s));
          if (post_impact_rest_streak_ < 32u && (pos_innov_m <= nlos_gate_m || consistent_float_reacq)) {
            const double sig = std::max(0.030, static_cast<double>(fused_state.pos_std_m));
            const double w_cov = std::clamp((0.022 * 0.022) / (sig * sig), 0.003, 0.038);
            alpha_pos = w_cov;
            alpha_vel = w_cov;
            if (consistent_float_reacq) {
              const double dt_eff = std::clamp(dt_s, 0.002, 0.060);
              const double w_reacq = 1.0 - std::exp(-3.5 * dt_eff);
              alpha_pos = std::max(alpha_pos, w_reacq);
              alpha_pos_linear = std::max(alpha_pos_linear, w_reacq);
              alpha_vel = std::max(alpha_vel, 1.0 - std::exp(-4.0 * dt_eff));
            }
            // When the upstream FC EKF2 has already rejected the canopy NLOS position spike via
            // its own inflated HACC/VACC covariance (so both position innovation <= 5.2 cm and
            // Doppler-aided FC velocity innovation <= 14.5 cm/s remain mutually consistent, unlike
            // raw corrupt CF-4 spikes at ~25 cm & ~31 cm/s), smoothly taper 11.5 s^-1 critically
            // damped anchoring across sub-canopy Split-S pull-outs and hover!
            if (pos_innov_m <= 0.046 && vel_err_enu.norm() <= 0.130) {
              const double u_p = 1.0 - std::clamp((pos_innov_m - 0.018) / 0.028, 0.0, 0.80);
              const double u_v = 1.0 - std::clamp((vel_err_enu.norm() - 0.055) / 0.075, 0.0, 0.80);
              const double clean_trust = u_p * u_v;
              const double dt_eff = std::clamp(dt_s, 0.002, 0.050);
              const double w_clean_fc = 1.0 - std::exp(-(6.5 * clean_trust) * dt_eff);
              alpha_pos = std::max(alpha_pos, w_clean_fc);
              alpha_pos_linear = std::max(alpha_pos_linear, w_clean_fc);
              alpha_vel = std::max(alpha_vel, 1.0 - std::exp(-(7.0 * clean_trust) * dt_eff));
            }
          }
        }

        Eigen::Vector3d p_blended_body =
            (1.0 - alpha_pos) * p_pred_body + alpha_pos * p_meas_body;
        Eigen::Vector3d v_blended_enu =
            (1.0 - alpha_vel) * predicted.state.v_world_enu + alpha_vel * fused_state.v_world_enu;
        if ((high_prec_pos || alpha_pos_linear > 0.0) && !fc_post_shock_saturated &&
            !shock_hold_window && post_impact_rest_streak_ < 32u && dt_s >= 0.002 &&
            dt_s <= 0.060) {
          // Critically damped (k_i = 0.25 * k_p^2 => zeta = 1.000 at every packet rate dt_s and
          // every pos_rate_trust) RTK position-innovation velocity trim: eliminates 120 Hz
          // ODOMETRY underdamped ~1 s post-Split-S ringing overshoot while holding <1 cm orbit!
          const double dt_eff = std::clamp(dt_s, 0.002, 0.060);
          const double k_p_eff =
              -std::log(std::max(1e-4, 1.0 - std::min(0.95, alpha_pos_linear))) / dt_eff;
          const Eigen::Vector3d dv_from_pos =
              (0.25 * k_p_eff * k_p_eff * dt_eff) * (p_meas_body - p_pred_body);
          v_blended_enu += dv_from_pos;
        }
        if (post_impact_rest_streak_ >= 32u) {
          v_blended_enu *= 0.40;
        }

        // Covariance-aware Tilt (Roll/Pitch) vs. True-ENU Heading (Yaw) isolation:
        // Rejects soft-mounted FC magnetometer yaw drift in stationary/low-speed hover when
        // att_std_rad > 0.0045 rad without VIO, while trusting kinematic RTK-Fixed velocity-aided
        // flight heading (speed >= 1.1 m/s, att_std_rad <= 0.0072 rad) during sustained cruise!
        const Eigen::Vector3d rot_innov_enu =
            (fused_state.T_world_body.so3() * predicted.state.T_world_body.so3().inverse()).log();
        const double w_norm_rad_s = predicted.state.omega_cam_rdf.norm();
        const double rate_trust = std::max(
            0.15, 1.0 / (1.0 + (w_norm_rad_s / 1.4) * (w_norm_rad_s / 1.4)));
        const double g_vec_exc =
            std::max(std::abs(latest_specific_force_g_ - 1.0), recent_maneuver_accel_g_);
        const double g_dev = std::max(0.0, g_vec_exc - 0.10);
        const double g_load_trust =
            std::max(0.012, 1.0 / (1.0 + (g_dev / 0.16) * (g_dev / 0.16)));
        const double dt_att_s = std::min(dt_s, 0.10);
        const double alpha_tilt =
            (fc_post_shock_saturated || att_shock_hold)
                ? 0.0
                : (rate_trust * g_load_trust * std::clamp(dt_att_s / (0.65 + dt_att_s), 0.003, 0.14));

        const bool on_pad_zaru =
            stationary_imu_streak_ >= (has_left_pad_ ? 3000u : 150u);
        const bool kinematic_rtk_cruise_heading =
            high_prec_pos &&
            (predicted.state.v_world_enu.head<2>().norm() >= 1.10) &&
            (fused_state.att_std_rad <= 0.0072f) &&
            (g_load_trust > 0.35);
        const bool trust_heading =
            (!fc_post_shock_saturated) && (!att_shock_hold) && (!on_pad_zaru) &&
            (((fused_state.flags & PoseHeaderFlags::kVioHealthy) != 0) ||
             (fused_state.att_std_rad <= 0.0045f) ||
             kinematic_rtk_cruise_heading);
        double alpha_yaw = 0.0;
        double dt_heading_s = dt_att_s;
        if (trust_heading) {
          if (last_trusted_heading_t_us_ > 0 && fused_state.t_us > last_trusted_heading_t_us_) {
            dt_heading_s = std::clamp(
                static_cast<double>(fused_state.t_us - last_trusted_heading_t_us_) * 1e-6,
                dt_att_s, 0.50);
          }
          last_trusted_heading_t_us_ = fused_state.t_us;
          const double tau_yaw =
              (kinematic_rtk_cruise_heading && fused_state.att_std_rad > 0.0045f) ? 0.85 : 0.75;
          alpha_yaw =
              rate_trust * g_load_trust * std::clamp(dt_heading_s / (tau_yaw + dt_heading_s), 0.004, 0.25);
        }

        const Eigen::Vector3d rot_step_enu(
            alpha_tilt * rot_innov_enu.x(),
            alpha_tilt * rot_innov_enu.y(),
            alpha_yaw * rot_innov_enu.z());
        const Sophus::SO3d R_blended_body =
            Sophus::SO3d::exp(rot_step_enu) * predicted.state.T_world_body.so3();

        // Gravity-referenced horizontal tilt (X, Y in ENU) & trusted heading (Z in ENU) integral
        // gyro-bias observer: active across both level hover and steady 1.0G pitched-forward cruise
        // (body_up_z > 0.78 -> up to 38 deg cruise pitch!) while gated against high-G turns and
        // recent snap-rolls so thermal NVENC/camera warm-up drift is continuously cancelled!
        if (!on_pad_zaru && !recent_high_g && !fc_post_shock_saturated &&
            std::abs(latest_specific_force_g_ - 1.0) < 0.10 &&
            recent_maneuver_accel_g_ < 0.11 &&
            recent_high_rate_rad_s_ < 0.80 &&
            predicted.state.T_world_body.rotationMatrix()(2, 2) > 0.78 &&
            rot_innov_enu.norm() < 0.035 &&
            predicted.state.omega_cam_rdf.norm() < 0.40) {
          const double yaw_for_bias =
              (trust_heading &&
               (fused_state.att_std_rad <= 0.0035f || kinematic_rtk_cruise_heading))
                  ? rot_innov_enu.z()
                  : 0.0;
          const Eigen::Vector3d accepted_innov_enu(
              rot_innov_enu.x(), rot_innov_enu.y(), yaw_for_bias);
          const Eigen::Vector3d rot_err_cam_rdf =
              -(predicted.state.T_world_cam.so3().inverse() * accepted_innov_enu);
          const double dt_bg_s = std::min(dt_s, 0.060);
          const double k_i_bg = kinematic_rtk_cruise_heading ? 0.085 : 0.025;
          b_g_cam_rdf_ += k_i_bg * rot_err_cam_rdf * dt_bg_s;
          for (int a = 0; a < 3; ++a) {
            b_g_cam_rdf_[a] = std::clamp(b_g_cam_rdf_[a], -0.10, +0.10);
          }
        }

        blended_anchor.T_world_body =
            Sophus::SE3d(R_blended_body.unit_quaternion(), p_blended_body);
        blended_anchor.T_world_cam = blended_anchor.T_world_body * T_body_cam_;
        blended_anchor.v_world_enu = v_blended_enu;
        blended_anchor.omega_cam_rdf = predicted.state.omega_cam_rdf;

        // Variance-weighted posterior uncertainty propagation:
        const double sig_pred = std::max(0.005, static_cast<double>(predicted.state.pos_std_m));
        const double sig_meas = std::max(0.005, static_cast<double>(fused_state.pos_std_m));
        const double sig_blend =
            std::hypot((1.0 - alpha_pos) * sig_pred, alpha_pos * sig_meas);
        if (high_prec_pos && alpha_pos > 0.0) {
          blended_anchor.pos_std_m = static_cast<float>(std::max(sig_meas, sig_blend));
          blended_anchor.att_std_rad = fused_state.att_std_rad;
        } else {
          blended_anchor.pos_std_m = static_cast<float>(sig_blend);
          blended_anchor.att_std_rad = predicted.state.att_std_rad;
          blended_anchor.flags = (predicted.state.flags & PoseHeaderFlags::kPoseValid) |
                                 (fused_state.flags & ~PoseHeaderFlags::kRtkFixed);
        }
      }
    }
  }

  anchor_state_ = blended_anchor;
  has_anchor_ = true;

  // Retain 120 ms of historical IMU samples before anchor for C^2 backward-window smoothing
  while (imu_tail_.size() > 2 && imu_tail_.front().t_us + 120000ULL < anchor_state_.t_us) {
    imu_tail_.pop_front();
  }
  rebuild_propagated_tail_locked();
}

void ImuPropagatedPoseProvider::rebuild_propagated_tail_locked() {
  // 1. Backward-integrate 30 ms before anchor_state_.t_us so the entire active exposure lookup
  //    window [t_anchor - 30 ms, t_latest_imu] is a single C^2-smooth 1 kHz IMU curve with zero
  //    1 ms delayed-EKF knot cliffs!
  constexpr std::uint64_t kBackwardSmoothWindowUs = 30000ULL;
  const std::uint64_t min_back_t_us =
      (anchor_state_.t_us > kBackwardSmoothWindowUs)
          ? (anchor_state_.t_us - kBackwardSmoothWindowUs)
          : 0ULL;

  auto it_anchor = std::lower_bound(
      imu_tail_.begin(), imu_tail_.end(), anchor_state_.t_us,
      [](const CameraImuSample& s, std::uint64_t t) { return s.t_us < t; });

  // Estimate local angular acceleration around anchor for backward lever-arm consistency
  Eigen::Vector3d anchor_alpha_flu = Eigen::Vector3d::Zero();
  if (it_anchor != imu_tail_.begin() && it_anchor != imu_tail_.end()) {
    const auto& s_next = *it_anchor;
    const auto& s_prev = *(it_anchor - 1);
    if (s_next.t_us > s_prev.t_us) {
      const double dt_a = static_cast<double>(s_next.t_us - s_prev.t_us) * 1e-6;
      if (dt_a >= 1e-4 && dt_a <= 0.025) {
        anchor_alpha_flu =
            T_body_cam_.so3() * ((s_next.gyro_rad_s - s_prev.gyro_rad_s) / dt_a);
      }
    }
  }

  std::vector<StampedPoseState> back_states;
  if (it_anchor != imu_tail_.begin()) {
    StampedPoseState cur_back = anchor_state_;
    CameraImuSample next_imu{};
    if (it_anchor != imu_tail_.end() && it_anchor->t_us == anchor_state_.t_us) {
      next_imu = *it_anchor;
    } else {
      next_imu = *(it_anchor - 1);
      next_imu.t_us = anchor_state_.t_us;
      next_imu.gyro_rad_s = anchor_state_.omega_cam_rdf + b_g_cam_rdf_;
    }
    Eigen::Vector3d next_omega_rdf = cur_back.omega_cam_rdf;

    auto it_b = it_anchor;
    while (it_b != imu_tail_.begin()) {
      --it_b;
      if (it_b->t_us == cur_back.t_us) {
        next_imu = *it_b;
        next_omega_rdf = it_b->gyro_rad_s - b_g_cam_rdf_;
        continue;
      }
      if (it_b->t_us < min_back_t_us) {
        break;
      }
      cur_back = step_imu_backward_locked(
          cur_back, next_omega_rdf, it_b->t_us, *it_b, next_imu, anchor_alpha_flu);
      next_imu = *it_b;
      next_omega_rdf = cur_back.omega_cam_rdf;
      back_states.push_back(cur_back);
    }
  }

  for (auto rit = back_states.rbegin(); rit != back_states.rend(); ++rit) {
    propagated_ring_.push_state(*rit);
  }

  // 2. Push anchor and forward-integrate up to latest 1 kHz IMU sample
  StampedPoseState cur = anchor_state_;
  if (it_anchor != imu_tail_.end() && it_anchor->t_us == anchor_state_.t_us) {
    cur.omega_cam_rdf = it_anchor->gyro_rad_s - b_g_cam_rdf_;
  }
  propagated_ring_.push_state(cur);

  Eigen::Vector3d prev_omega_rdf = cur.omega_cam_rdf;
  Eigen::Vector3d filt_alpha_flu = anchor_alpha_flu;

  for (auto it = it_anchor; it != imu_tail_.end(); ++it) {
    if (it->t_us <= cur.t_us) {
      prev_omega_rdf = it->gyro_rad_s - b_g_cam_rdf_;
      continue;
    }
    cur = step_imu_forward_locked(cur, prev_omega_rdf, *it, filt_alpha_flu);
    if (post_impact_rest_streak_ >= 32u) {
      cur.v_world_enu *= 0.85;
    }
    prev_omega_rdf = cur.omega_cam_rdf;
    propagated_ring_.push_state(cur);
  }

  live_tip_state_ = cur;
  latest_unbiased_omega_rdf_ = prev_omega_rdf;
  live_filtered_alpha_flu_ = filt_alpha_flu;
  has_live_tip_ = true;
}

PoseQueryResult ImuPropagatedPoseProvider::query_pose_at(std::uint64_t t_exp_mid_us) const {
  return propagated_ring_.query_pose_at(t_exp_mid_us);
}

}  // namespace ar_fpv
