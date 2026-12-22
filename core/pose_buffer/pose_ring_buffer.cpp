#include "pose_ring_buffer.hpp"

#include <algorithm>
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
    res.state.T_world_cam = extrapolate_constant_twist(
        latest.T_world_cam, latest.v_world_enu, latest.omega_cam_rdf, dt_s);

    // Propagate airframe pose using equivalent world angular velocity mapped into body FLU
    const Eigen::Vector3d omega_world = latest.T_world_cam.so3() * latest.omega_cam_rdf;
    const Eigen::Vector3d omega_body_flu = latest.T_world_body.so3().inverse() * omega_world;
    res.state.T_world_body = extrapolate_constant_twist(
        latest.T_world_body, latest.v_world_enu, omega_body_flu, dt_s);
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
  const Eigen::Vector3d p_cam = interpolate_r3_cubic_hermite(
      s0.T_world_cam.translation(), s0.v_world_enu,
      s1.T_world_cam.translation(), s1.v_world_enu, dt_s, u);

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

void ImuPropagatedPoseProvider::push_camera_imu_sample(const CameraImuSample& sample) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (imu_tail_.size() >= imu_capacity_) {
    imu_tail_.pop_front();
  }
  imu_tail_.push_back(sample);

  if (has_anchor_ && sample.t_us > anchor_state_.t_us) {
    rebuild_propagated_tail_locked();
  }
}

void ImuPropagatedPoseProvider::push_delayed_fused_state(const StampedPoseState& fused_state) {
  std::lock_guard<std::mutex> lock(mutex_);
  // Lightweight residual gyro-bias observer comparing prior IMU-propagated orientation against
  // newly arrived fused orientation (keeps camera-SPI IMU bias strictly isolated from FC IMU).
  if (has_anchor_) {
    const auto predicted = propagated_ring_.query_pose_at(fused_state.t_us);
    if (predicted.mode == PoseLookupMode::kExactCubicSpline &&
        fused_state.t_us > anchor_state_.t_us) {
      const double dt_s = static_cast<double>(fused_state.t_us - anchor_state_.t_us) * 1e-6;
      if (dt_s > 1e-4 && dt_s < 0.25) {
        const Eigen::Vector3d rot_err_rdf =
            (fused_state.T_world_cam.so3().inverse() * predicted.state.T_world_cam.so3()).log();
        constexpr double kBiasGain = 0.02;
        b_g_cam_rdf_ += kBiasGain * (rot_err_rdf / dt_s);
      }
    }
  }

  anchor_state_ = fused_state;
  has_anchor_ = true;

  // Prune IMU samples older than 100 ms before anchor
  while (imu_tail_.size() > 2 && imu_tail_.front().t_us + 100000 < anchor_state_.t_us) {
    imu_tail_.pop_front();
  }
  rebuild_propagated_tail_locked();
}

void ImuPropagatedPoseProvider::rebuild_propagated_tail_locked() {
  propagated_ring_.push_state(anchor_state_);
  StampedPoseState cur = anchor_state_;

  for (const CameraImuSample& imu : imu_tail_) {
    if (imu.t_us <= cur.t_us) {
      continue;
    }
    const double dt_s = static_cast<double>(imu.t_us - cur.t_us) * 1e-6;
    const Eigen::Vector3d omega_unbiased_rdf = imu.gyro_rad_s - b_g_cam_rdf_;

    const Sophus::SO3d R_world_cam_next =
        cur.T_world_cam.so3() * Sophus::SO3d::exp(omega_unbiased_rdf * dt_s);
    const Sophus::SO3d R_world_body_next = R_world_cam_next * T_cam_body_.so3();

    // Propagate body CG translation cleanly and re-apply rigid camera lever arm T_body_cam_
    // so high-rate 400 deg/s snap-rolls preserve exact body-to-camera lever-arm kinematics.
    const Eigen::Vector3d p_body_next =
        cur.T_world_body.translation() + cur.v_world_enu * dt_s;
    cur.T_world_body = Sophus::SE3d(R_world_body_next.unit_quaternion(), p_body_next);
    cur.T_world_cam = cur.T_world_body * T_body_cam_;
    cur.omega_cam_rdf = omega_unbiased_rdf;
    cur.t_us = imu.t_us;
    propagated_ring_.push_state(cur);
  }
}

PoseQueryResult ImuPropagatedPoseProvider::query_pose_at(std::uint64_t t_exp_mid_us) const {
  return propagated_ring_.query_pose_at(t_exp_mid_us);
}

}  // namespace ar_fpv
