#include "peer_bias_kalman_filter.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/LU>

#include "kannala_brandt.hpp"

namespace ar_fpv {

void PeerBiasKalmanFilter::reset() noexcept {
  has_prev_t_ = false;
  prev_t_us_ = 0;
  bias_enu_.setZero();
  cov_ = Eigen::Matrix3d::Identity() * (0.25 * 0.25);
  accepted_updates_ = 0;
  rejected_outliers_ = 0;
}

void PeerBiasKalmanFilter::predict(std::uint64_t t_exp_mid_us) noexcept {
  if (!has_prev_t_) {
    has_prev_t_ = true;
    prev_t_us_ = t_exp_mid_us;
    return;
  }
  const double dt_s =
      (t_exp_mid_us > prev_t_us_)
          ? std::min(2.0, static_cast<double>(t_exp_mid_us - prev_t_us_) * 1e-6)
          : 0.0;
  prev_t_us_ = t_exp_mid_us;
  if (dt_s <= 0.0) return;

  // Mean-reverting hold (tau = 8.0 s): retains > 94% of learned offset across a 0.5 s tree
  // occlusion while gently relaxing toward zero if peer stays unseen for tens of seconds.
  constexpr double kTauHoldS = 8.0;
  constexpr double kProcessRwMPerSqrtS = 0.022;
  const double alpha = std::exp(-dt_s / kTauHoldS);
  bias_enu_ *= alpha;
  cov_ = (alpha * alpha) * cov_ +
         (kProcessRwMPerSqrtS * kProcessRwMPerSqrtS * dt_s) * Eigen::Matrix3d::Identity();

  // Bound maximum prior uncertainty to 0.50 m
  for (int i = 0; i < 3; ++i) {
    if (cov_(i, i) > 0.25) cov_(i, i) = 0.25;
  }
}

bool PeerBiasKalmanFilter::update_from_roi_observation(
    const KannalaBrandtIntrinsics& intr,
    const Sophus::SE3d& T_world_ego_cam,
    const StampedPoseState& peer_rtk_state,
    const RoiWindow& roi,
    const RoiCentroidObservation& obs,
    const PeerGraphicsConfig& cfg) noexcept {
  if (!obs.valid || !roi.in_front_and_in_fov || roi.occluded_by_static_mesh ||
      obs.peak_to_sidelobe_ratio < cfg.min_psr || roi.range_m > cfg.max_cv_range_m ||
      roi.range_m < 0.30) {
    return false;
  }

  const Eigen::Vector3d p_cam_enu = T_world_ego_cam.translation();
  const Eigen::Vector3d p_peer_rtk = peer_rtk_state.T_world_body.translation();
  const Eigen::Vector3d los = p_peer_rtk - p_cam_enu;
  const double r = los.norm();
  if (r < 0.30) return false;
  const Eigen::Vector3d u_los = los / r;

  // Orthonormal 2x3 tangent-plane basis H orthogonal to u_los
  const Eigen::Vector3d ref_axis =
      (std::fabs(u_los.z()) < 0.9) ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitX();
  const Eigen::Vector3d e1 = u_los.cross(ref_axis).normalized();
  const Eigen::Vector3d e2 = u_los.cross(e1).normalized();
  Eigen::Matrix<double, 2, 3> H;
  H.row(0) = e1.transpose();
  H.row(1) = e2.transpose();

  // Observed 3D point along CV ray at RTK range r
  const Eigen::Vector3d d_cam_rdf =
      unproject_pixel_to_unit_ray_rdf(intr, obs.u_px, obs.v_px);
  const Eigen::Vector3d d_enu = (T_world_ego_cam.so3() * d_cam_rdf).normalized();
  const Eigen::Vector3d p_obs_3d = p_cam_enu + r * d_enu;
  const Eigen::Vector3d z_bias_3d = p_obs_3d - p_peer_rtk;

  const Eigen::Vector2d innov_2d = H * (z_bias_3d - bias_enu_);

  // Smooth range confidence taper [cv_taper_start_m .. max_cv_range_m] -> 0
  double w_range = 1.0;
  if (r > cfg.cv_taper_start_m && cfg.max_cv_range_m > cfg.cv_taper_start_m + 1e-3) {
    const double t =
        std::clamp((r - cfg.cv_taper_start_m) / (cfg.max_cv_range_m - cfg.cv_taper_start_m), 0.0, 1.0);
    w_range = (1.0 - t) * (1.0 - t);
  }
  w_range = std::max(0.05, w_range * std::clamp(obs.confidence, 0.15, 1.0));

  const double f_eq = 0.5 * (intr.fx + intr.fy);
  const double sigma_px_eff = std::max(2.0, obs.sigma_px);
  // Temporal smoothing factor keeps steady-state 120 Hz Kalman gain K ~ 0.09..0.15 so per-frame
  // detector quantization jitter is attenuated > 4x (< 0.25 px high-frequency shake).
  const double sigma_m = std::max(0.030, (r / std::max(f_eq, 100.0)) * sigma_px_eff * 3.2 / std::sqrt(w_range));
  const Eigen::Matrix2d R2 = (sigma_m * sigma_m) * Eigen::Matrix2d::Identity();

  const Eigen::Matrix2d S2 = H * cov_ * H.transpose() + R2;
  const Eigen::Matrix2d S2_inv = S2.inverse();
  const double maha2 = innov_2d.transpose() * S2_inv * innov_2d;

  // Enforce strict 2-DoF 99.5% chi^2 gate (10.60) once filter has initial lock
  const double chi2_limit = (accepted_updates_ >= 4) ? 10.60 : 28.0;
  if (!std::isfinite(maha2) || maha2 > chi2_limit) {
    ++rejected_outliers_;
    return false;
  }

  const Eigen::Matrix<double, 3, 2> K = cov_ * H.transpose() * S2_inv;
  Eigen::Vector3d delta_b = K * innov_2d;
  // Smooth rate-limited glide (~3.2 cm/frame = 3.84 m/s at 120 Hz) prevents an instantaneous
  // single-frame trail-head pop when a rival drone first enters the camera FOV cold.
  constexpr double kMaxStepPerFrameM = 0.032;
  const double step_norm = delta_b.norm();
  if (step_norm > kMaxStepPerFrameM) {
    delta_b *= (kMaxStepPerFrameM / step_norm);
  }
  bias_enu_ += delta_b;

  // Clamp sanity bound (<= 0.85 m) so catastrophic multi-second telemetry loss never stretches
  // trails indefinitely across the arena.
  const double bnorm = bias_enu_.norm();
  if (bnorm > 0.85) {
    bias_enu_ *= (0.85 / bnorm);
  }

  const Eigen::Matrix3d I_KH = Eigen::Matrix3d::Identity() - K * H;
  cov_ = I_KH * cov_ * I_KH.transpose() + K * R2 * K.transpose();
  ++accepted_updates_;
  return true;
}

}  // namespace ar_fpv
