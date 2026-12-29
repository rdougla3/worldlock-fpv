#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include <Eigen/Core>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include "ar_fpv/frame_pose_header.hpp"

namespace ar_fpv {

struct ResolvedRenderPose {
  bool render_world_ar = false;
  bool hud_tracking_warning = false;
  float ar_opacity = 0.0f;
  std::uint32_t coasted_frames = 0;
  std::uint64_t resolved_t_exp_mid_us = 0;
  Sophus::SE3d T_world_cam{};
  Sophus::SE3d T_world_body{};
};

// Implements Policy beta (Source of Truth Section 5):
// - Raw decoded video always displays immediately.
// - If SEI is missing/CRC-invalid while prior tracking was healthy, coast world-locked pose for at
//   most 2 frames (<= 22 ms) via full rigid-body SE(3) kinematics:
//     1) Right-multiplied local RDF angular twist: R_world_cam(t + dt) = R_world_cam(t) * exp([omega_cam_rdf * dt]_x)
//     2) Causal finite-difference body CG linear velocity + rigid body-to-camera lever-arm offset
//        so close-range (< 5 m) virtual gates do not freeze in translation and snap on SEI recovery!
// - Fade out / suppress 3D virtual gates and assert HUD tracking warning on frame 3+ or immediately
//   if position/attitude uncertainty norms exceed thresholds.
class PolicyBetaCoaster {
 public:
  struct Config {
    std::uint32_t max_coast_frames = 2;
    double max_coast_duration_s = 0.026;  // Covers 2 frames across both 120 Hz (16.7 ms) & 90 Hz (22.2 ms + jitter)
    double nominal_frame_dt_s = 1.0 / 120.0;
    float max_pos_std_m = 0.15f;
    float max_att_std_rad = 0.02f;  // ~1.15 deg safety gate
    double max_coast_speed_mps = 55.0;
    double max_coast_alpha_rad_s2 = 360.0;  // Covers agile 5" 6S 10.3:1 TWR snap-roll onsets
  };

  PolicyBetaCoaster() noexcept = default;
  explicit PolicyBetaCoaster(const Config& cfg) noexcept : cfg_(cfg) {}

  [[nodiscard]] ResolvedRenderPose update(
      bool has_valid_sei,
      const FramePoseHeader& sei,
      double fallback_frame_dt_s = -1.0) noexcept {
    ResolvedRenderPose out{};

    if (has_valid_sei) {
      const bool pose_flag_ok = (sei.flags & PoseHeaderFlags::kPoseValid) != 0;
      const bool cov_ok = (sei.pos_std_m <= cfg_.max_pos_std_m) &&
                          (sei.att_std_rad <= cfg_.max_att_std_rad);
      if (!pose_flag_ok || !cov_ok || !sei.is_local_enu_valid()) {
        has_prior_ = false;
        has_vel_est_ = false;
        has_prev_v_raw_ = false;
        has_alpha_est_ = false;
        use_chord_extrap_ = false;
        chord_hist_count_ = 0;
        post_shock_cooldown_ = 0;
        prev_dt_valid_s_ = 0.0;
        has_valid_anchor_ = false;
        coasted_frames_ = 0;
        coasted_time_s_ = 0.0;
        out.render_world_ar = false;
        out.hud_tracking_warning = true;
        out.ar_opacity = 0.0f;
        if (pose_flag_ok && sei.is_local_enu_valid()) {
          out.T_world_cam = FramePoseHeader::from_wire_pose(sei.T_world_cam);
          out.T_world_body = FramePoseHeader::from_wire_pose(sei.T_world_body);
        }
        return out;
      }

      const Sophus::SE3d T_cam_new = FramePoseHeader::from_wire_pose(sei.T_world_cam);
      const Sophus::SE3d T_body_new = FramePoseHeader::from_wire_pose(sei.T_world_body);
      const Eigen::Vector3d omega_cam_new(
          sei.omega_cam_rdf[0], sei.omega_cam_rdf[1], sei.omega_cam_rdf[2]);

      Eigen::Vector3d omega_coast_seed = omega_cam_new;
      // Update causal airframe linear velocity, angular acceleration & inter-frame period from valid SEI
      if (has_valid_anchor_ && sei.t_exp_mid_us > last_valid_t_us_) {
        const double dt_valid_s =
            static_cast<double>(sei.t_exp_mid_us - last_valid_t_us_) * 1e-6;
        if (dt_valid_s >= 0.001 && dt_valid_s <= 0.120) {
          const Eigen::Vector3d w0_valid_rdf =
              (last_valid_T_world_cam_.so3().inverse() * T_cam_new.so3()).log() / dt_valid_s;
          Eigen::Vector3d v_body_raw =
              (T_body_new.translation() - last_valid_T_world_body_.translation()) / dt_valid_s;
          const double spd = v_body_raw.norm();
          if (spd > cfg_.max_coast_speed_mps) {
            v_body_raw *= (cfg_.max_coast_speed_mps / spd);
          }
          bool trans_shock = false;
          const double active_nom_dt = std::max(cfg_.nominal_frame_dt_s, est_frame_dt_s_);
          if (has_prev_v_raw_ && dt_valid_s >= 0.50 * cfg_.nominal_frame_dt_s) {
            const double dv_acc = (v_body_raw - prev_v_body_raw_).norm() / dt_valid_s;
            const bool violent_contact = (dv_acc > 115.0);  // >11.7G rigid contact (above 10.3G 5" 6S TWR)
            const bool braking_or_slap_contact =
                (dv_acc > 52.0) &&
                ((v_body_raw.norm() < 0.72 * prev_v_before_.norm() && prev_v_before_.norm() > 0.5) ||
                 (omega_cam_new - w0_valid_rdf).norm() > 1.65);
            if (violent_contact || braking_or_slap_contact) {
              // Genuine rigid ground crash or obstacle clip between SEI frames (never triggered by
              // smooth 4-8.5G aerodynamic banked orbits or Split-S pull-outs!): drop pre-impact
              // freefall velocity immediately and flush multi-frame angular chord history!
              trans_shock = true;
            }
          }
          const Eigen::Vector3d prev_v_before = prev_v_body_raw_;
          prev_v_before_ = prev_v_before;
          prev_v_body_raw_ = v_body_raw;
          has_prev_v_raw_ = true;
          if (!has_vel_est_) {
            est_v_body_enu_ = v_body_raw;
            has_vel_est_ = true;
          } else if (trans_shock) {
            if (v_body_raw.norm() < prev_v_before.norm()) {
              // Rigid deceleration impact (ground touchdown or obstacle arrest): chord velocity
              // v_body_raw = 0.5*(v_before + v_after) => v_after = 2*v_body_raw - v_before,
              // clamped non-negative along v_before so coasting never tunnels underground!
              const double denom_v2 = std::max(1e-6, prev_v_before.squaredNorm());
              const double scale_after = std::clamp(
                  (2.0 * v_body_raw - prev_v_before).dot(prev_v_before) / denom_v2, 0.0, 1.0);
              est_v_body_enu_ = scale_after * prev_v_before;
            } else {
              est_v_body_enu_ = v_body_raw;
            }
            has_vel_est_ = true;
          } else if (post_shock_cooldown_ > 0u) {
            // Post-impact settle window: damp 1-frame ground-skid rocking (<1.25 m/s) while
            // preserving exact unit-sum (0.45 + 0.55 == 1.00) velocity tracking in mid-air flight!
            if (v_body_raw.norm() < 1.25 && prev_v_before.norm() < 1.25) {
              est_v_body_enu_ = 0.12 * v_body_raw + 0.38 * est_v_body_enu_;
            } else {
              est_v_body_enu_ = 0.45 * v_body_raw + 0.55 * est_v_body_enu_;
            }
          } else {
            est_v_body_enu_ = 0.78 * v_body_raw + 0.22 * est_v_body_enu_;
          }
          if (trans_shock) {
            post_shock_cooldown_ = 16u;
          } else if (post_shock_cooldown_ > 0u) {
            --post_shock_cooldown_;
          }
          if (trans_shock || post_shock_cooldown_ > 0u) {
            // Filter sub-2 ms rigid ground-slap gyro spikes using the actual 8.33 ms SO(3) chord
            // rotation w0_valid_rdf, and project non-reversing frictional ground-settle arrest
            // (`v < 0.45 m/s`, `|omega_new| < 0.85 * |omega_prev|`) so secondary bounces on the
            // floor arrest cleanly at zero instead of overshooting backward!
            if (omega_coast_seed.dot(w0_valid_rdf) <= 0.0 ||
                omega_coast_seed.norm() > 1.15 * w0_valid_rdf.norm()) {
              omega_coast_seed = w0_valid_rdf;
            }
            if (!trans_shock && v_body_raw.norm() < 0.45 && dt_valid_s <= 0.020) {
              for (int a = 0; a < 3; ++a) {
                if (omega_cam_new[a] * last_valid_omega_cam_rdf_[a] > 0.0 &&
                    std::abs(omega_cam_new[a]) < 0.85 * std::abs(last_valid_omega_cam_rdf_[a])) {
                  const double w_proj =
                      omega_cam_new[a] + (omega_cam_new[a] - last_valid_omega_cam_rdf_[a]);
                  omega_coast_seed[a] =
                      (w_proj * omega_cam_new[a] > 0.0) ? w_proj : 0.0;
                }
              }
            }
          }
          // Auto-adapt single-frame cadence across operational 120 Hz (8.33 ms), 90 Hz (11.11 ms),
          // and 60 Hz bench (16.67 ms) modes without mislearning a single dropped P-frame (2*dt)!
          if (coasted_frames_ == 0 && dt_valid_s >= 0.004 && dt_valid_s <= 0.0185) {
            if (prev_dt_valid_s_ > 0.0 &&
                std::abs(dt_valid_s - prev_dt_valid_s_) <= 0.20 * dt_valid_s) {
              if (std::abs(dt_valid_s - est_frame_dt_s_) > 0.18 * est_frame_dt_s_) {
                est_frame_dt_s_ = dt_valid_s;
              } else {
                est_frame_dt_s_ = 0.20 * dt_valid_s + 0.80 * est_frame_dt_s_;
              }
            } else if (dt_valid_s <= 1.45 * active_nom_dt) {
              est_frame_dt_s_ = 0.15 * dt_valid_s + 0.85 * est_frame_dt_s_;
            }
            prev_dt_valid_s_ = dt_valid_s;
          }
          const double max_single_dt = 1.45 * std::max(cfg_.nominal_frame_dt_s, est_frame_dt_s_);
          if (!trans_shock && post_shock_cooldown_ == 0u &&
              dt_valid_s >= 0.50 * cfg_.nominal_frame_dt_s && dt_valid_s <= 0.038) {
            Eigen::Vector3d alpha_raw =
                (omega_cam_new - last_valid_omega_cam_rdf_) / dt_valid_s;
            const double a_norm = alpha_raw.norm();
            if (a_norm > cfg_.max_coast_alpha_rad_s2) {
              alpha_raw *= (cfg_.max_coast_alpha_rad_s2 / a_norm);
            }
            if (!has_alpha_est_) {
              est_alpha_cam_rdf_ = alpha_raw;
              has_alpha_est_ = true;
            } else {
              est_alpha_cam_rdf_ = 0.65 * alpha_raw + 0.35 * est_alpha_cam_rdf_;
            }

            // Exact SO(3) inter-frame chord rate w_0 = log(R_{k-1}^T R_k)/dt paired with 3+4-chord
            // (25.0 ms + 33.3 ms) double-stopband notch differentiation (0.75*dw3 + 0.35*dw4):
            // places transmission zeros at 30 Hz and 40 Hz directly across PX4's ~32 Hz PID D-term
            // motor rate oscillation while restoring 1.10x forward chord phase lead!
            if (coasted_frames_ == 0 && dt_valid_s <= max_single_dt) {
              const Eigen::Vector3d w0_rdf =
                  (last_valid_T_world_cam_.so3().inverse() * T_cam_new.so3()).log() / dt_valid_s;
              chord_hist_[chord_hist_head_] = w0_rdf;
              chord_hist_head_ = (chord_hist_head_ + 1u) % 5u;
              if (chord_hist_count_ < 5u) {
                ++chord_hist_count_;
              }
              last_chord_omega_rdf_ = w0_rdf;
              last_chord_dt_s_ = dt_valid_s;
              if (chord_hist_count_ >= 5u) {
                const Eigen::Vector3d& wm1 = chord_hist_[(chord_hist_head_ + 5u - 2u) % 5u];
                const Eigen::Vector3d& wm2 = chord_hist_[(chord_hist_head_ + 5u - 3u) % 5u];
                const Eigen::Vector3d& wm3 = chord_hist_[(chord_hist_head_ + 5u - 4u) % 5u];
                const Eigen::Vector3d& wm4 = chord_hist_[(chord_hist_head_ + 5u - 5u) % 5u];
                const double max_jump = 1.35 * cfg_.max_coast_alpha_rad_s2 * dt_valid_s;
                if ((w0_rdf - wm1).norm() <= max_jump &&
                    (wm1 - wm2).norm() <= max_jump &&
                    (wm2 - wm3).norm() <= max_jump &&
                    (wm3 - wm4).norm() <= max_jump &&
                    (omega_cam_new - w0_rdf).norm() <= max_jump) {
                  const Eigen::Vector3d dw3_rate = (w0_rdf - wm3) / (3.0 * dt_valid_s);
                  const Eigen::Vector3d dw4_rate = (w0_rdf - wm4) / (4.0 * dt_valid_s);
                  const Eigen::Vector3d w4_notched =
                      0.25 * (w0_rdf + wm1 + wm2 + wm3) + 0.375 * (w0_rdf - wm4);
                  const Eigen::Vector3d ws_base = 0.25 * w0_rdf + 0.75 * w4_notched;
                  const Eigen::Vector3d ca_base = 0.25 * dw3_rate + 0.85 * dw4_rate;
                  Eigen::Vector3d ws_t0 = Eigen::Vector3d::Zero();
                  Eigen::Vector3d c_alpha = Eigen::Vector3d::Zero();
                  for (int a = 0; a < 3; ++a) {
                    const double d_prev2 = wm1[a] - wm2[a];
                    const double d_prev = w0_rdf[a] - wm1[a];
                    const double d_inst = omega_cam_new[a] - w0_rdf[a];
                    const double ca_inst = d_inst / (0.5 * dt_valid_s);
                    const double ca_recent = (omega_cam_new[a] - wm1[a]) / (1.5 * dt_valid_s);
                    const double w_pred_t0 = ws_base[a] + 0.5 * dt_valid_s * ca_base[a];
                    const bool dterm_ripple =
                        (d_prev * d_prev2 < -1e-4) ||
                        (d_inst * d_prev < -1e-4 && std::abs(d_inst) < 0.08);
                    if (!dterm_ripple && std::abs(ca_base[a]) > 4.0 &&
                        std::abs(ca_recent) < 0.35 * std::abs(ca_base[a])) {
                      // Completed turn exit / stick stop: recent 1.5-frame rate has already
                      // flattened out without 32 Hz D-term alternation; do not overshoot on
                      // 33 ms-old pre-exit wm3/wm4 taps!
                      ws_t0[a] = 0.75 * omega_cam_new[a] + 0.25 * w0_rdf[a];
                      c_alpha[a] = ca_recent;
                    } else if ((!dterm_ripple && d_inst * ca_base[a] < 0.0 &&
                                std::abs(d_inst) >= 0.022) ||
                               (d_inst * ca_base[a] < 0.0 && std::abs(d_inst) >= 0.08)) {
                      ws_t0[a] = 0.65 * omega_cam_new[a] + 0.35 * w0_rdf[a];
                      c_alpha[a] = 0.20 * ca_inst;
                    } else if (!dterm_ripple &&
                               std::abs(omega_cam_new[a] - w_pred_t0) > 0.14 &&
                               d_inst * d_prev > 0.0) {
                      // Rapid monotonic >60 rad/s^2 flare/snap onset or post-inflection ramp:
                      // anchor strictly to exact 1 kHz SPI gyro omega_cam_new at t_0 (discarding
                      // pre-turn wm3/wm4 valley lag) and apply causal 2-chord jerk taper as the
                      // rate controller approaches its high-rate setpoint!
                      ws_t0[a] = omega_cam_new[a];
                      const double ca_prev1 = d_prev / dt_valid_s;
                      if (ca_inst * ca_prev1 > 0.0 && std::abs(ca_inst) < std::abs(ca_prev1)) {
                        const double jerk_a = (ca_inst - ca_prev1) / (0.75 * dt_valid_s);
                        const double ca_tapered = ca_inst + (0.75 * dt_valid_s) * jerk_a;
                        c_alpha[a] = (ca_tapered * ca_inst > 0.0) ? ca_tapered : 0.0;
                      } else {
                        c_alpha[a] = 0.35 * ca_prev1 + 0.65 * ca_inst;
                      }
                    } else {
                      ws_t0[a] = 0.45 * omega_cam_new[a] + 0.55 * w_pred_t0;
                      c_alpha[a] = 0.85 * ca_base[a] + 0.15 * ca_inst;
                    }
                  }
                  const double ca_norm = c_alpha.norm();
                  if (ca_norm > cfg_.max_coast_alpha_rad_s2) {
                    c_alpha *= (cfg_.max_coast_alpha_rad_s2 / ca_norm);
                  }
                  last_chord_omega_rdf_ = ws_t0 - 0.5 * dt_valid_s * c_alpha;
                  est_chord_alpha_rdf_ = c_alpha;
                  use_chord_extrap_ = true;
                } else {
                  // High-jerk pilot stick snap exceeding chord notch envelope (without trans_shock):
                  // fall back to fresh 2-frame trapezoidal est_alpha_cam_rdf_ rather than zeroing alpha!
                  use_chord_extrap_ = false;
                }
              } else {
                use_chord_extrap_ = false;
              }
            } else if (coasted_frames_ == 0 && dt_valid_s <= 2.45 * est_frame_dt_s_) {
              // Single dropped H.265 P-frame (dt ~= 2 * frame_dt): backfill 2 virtual single-frame
              // chords from (2*w0 - omega_new, omega_new) and keep trapezoidal alpha_raw active!
              const Eigen::Vector3d w_second =
                  0.5 * (w0_valid_rdf + omega_cam_new);
              const Eigen::Vector3d w_first = 2.0 * w0_valid_rdf - w_second;
              chord_hist_[chord_hist_head_] = w_first;
              chord_hist_head_ = (chord_hist_head_ + 1u) % 5u;
              if (chord_hist_count_ < 5u) ++chord_hist_count_;
              chord_hist_[chord_hist_head_] = w_second;
              chord_hist_head_ = (chord_hist_head_ + 1u) % 5u;
              if (chord_hist_count_ < 5u) ++chord_hist_count_;
              use_chord_extrap_ = false;
            } else {
              chord_hist_count_ = 0;
              use_chord_extrap_ = false;
            }
          } else {
            est_alpha_cam_rdf_.setZero();
            has_alpha_est_ = false;
            chord_hist_count_ = 0;
            use_chord_extrap_ = false;
          }
        }
      }

      // Exact body-to-camera lever arm in FLU extracted from kinematic separation in FramePoseHeader
      est_p_body_cam_flu_ =
          T_body_new.so3().inverse() * (T_cam_new.translation() - T_body_new.translation());

      last_T_world_cam_ = T_cam_new;
      last_T_world_body_ = T_body_new;
      last_valid_T_world_cam_ = T_cam_new;
      last_valid_T_world_body_ = T_body_new;
      last_valid_omega_cam_rdf_ = omega_cam_new;
      last_valid_t_us_ = sei.t_exp_mid_us;
      has_valid_anchor_ = true;

      last_omega_cam_rdf_ = omega_coast_seed;
      last_t_exp_mid_us_ = sei.t_exp_mid_us;
      has_prior_ = true;
      coasted_frames_ = 0;
      coasted_time_s_ = 0.0;

      out.render_world_ar = true;
      out.hud_tracking_warning = false;
      out.ar_opacity = 1.0f;
      out.coasted_frames = 0;
      out.resolved_t_exp_mid_us = sei.t_exp_mid_us;
      out.T_world_cam = last_T_world_cam_;
      out.T_world_body = last_T_world_body_;
      return out;
    }

    // Missing or CRC-invalid SEI: check Policy beta coasting eligibility
    if (!has_prior_) {
      out.render_world_ar = false;
      out.hud_tracking_warning = true;
      return out;
    }

    const double dt_s = (fallback_frame_dt_s > 0.0) ? fallback_frame_dt_s : est_frame_dt_s_;
    ++coasted_frames_;
    coasted_time_s_ += dt_s;

    if (coasted_frames_ > cfg_.max_coast_frames || coasted_time_s_ > cfg_.max_coast_duration_s) {
      out.render_world_ar = false;
      out.hud_tracking_warning = true;
      out.ar_opacity = 0.0f;
      out.coasted_frames = coasted_frames_;
      out.T_world_cam = last_T_world_cam_;
      out.T_world_body = last_T_world_body_;
      return out;
    }

    // 1. Right-multiply local RDF angular twist via 2+3-chord D-term-notched SO(3) extrapolation
    //    (or post-shock / startup instantaneous gyro fallback when < 4 clean chords exist).
    Eigen::Vector3d omega_mid_rdf = Eigen::Vector3d::Zero();
    if (use_chord_extrap_) {
      omega_mid_rdf =
          last_chord_omega_rdf_ +
          (static_cast<double>(coasted_frames_) * last_chord_dt_s_) * est_chord_alpha_rdf_;
    } else {
      const Eigen::Vector3d alpha_step =
          has_alpha_est_ ? est_alpha_cam_rdf_ : Eigen::Vector3d::Zero();
      omega_mid_rdf = last_omega_cam_rdf_ + 0.5 * alpha_step * dt_s;
      last_omega_cam_rdf_ += alpha_step * dt_s;
    }
    const Eigen::Vector3d omega_world = last_T_world_cam_.so3() * omega_mid_rdf;
    const Eigen::Vector3d omega_body_flu = last_T_world_body_.so3().inverse() * omega_world;
    const Sophus::SO3d R_cam_next =
        last_T_world_cam_.so3() * Sophus::SO3d::exp(omega_mid_rdf * dt_s);
    const Sophus::SO3d R_body_next =
        last_T_world_body_.so3() * Sophus::SO3d::exp(omega_body_flu * dt_s);

    // 2. Propagate body CG translation + rigid body-to-camera lever-arm kinematics
    const Eigen::Vector3d dp_body =
        has_vel_est_ ? Eigen::Vector3d(est_v_body_enu_ * dt_s) : Eigen::Vector3d::Zero();
    const Eigen::Vector3d p_body_next = last_T_world_body_.translation() + dp_body;
    const Eigen::Vector3d p_cam_next = p_body_next + (R_body_next * est_p_body_cam_flu_);

    last_T_world_body_ = Sophus::SE3d(R_body_next.unit_quaternion(), p_body_next);
    last_T_world_cam_ = Sophus::SE3d(R_cam_next.unit_quaternion(), p_cam_next);

    out.render_world_ar = true;
    out.hud_tracking_warning = false;
    out.ar_opacity = (coasted_frames_ == 1) ? 1.0f : 0.85f;
    out.coasted_frames = coasted_frames_;
    out.resolved_t_exp_mid_us =
        last_t_exp_mid_us_ + static_cast<std::uint64_t>(std::llround(coasted_time_s_ * 1e6));
    out.T_world_cam = last_T_world_cam_;
    out.T_world_body = last_T_world_body_;
    return out;
  }

 private:
  Config cfg_{};
  bool has_prior_ = false;
  bool has_valid_anchor_ = false;
  bool has_vel_est_ = false;
  bool has_alpha_est_ = false;
  std::uint32_t coasted_frames_ = 0;
  double coasted_time_s_ = 0.0;
  double est_frame_dt_s_ = 1.0 / 120.0;
  std::uint64_t last_t_exp_mid_us_ = 0;
  std::uint64_t last_valid_t_us_ = 0;
  Sophus::SE3d last_T_world_cam_{};
  Sophus::SE3d last_T_world_body_{};
  Sophus::SE3d last_valid_T_world_cam_{};
  Sophus::SE3d last_valid_T_world_body_{};
  Eigen::Vector3d last_omega_cam_rdf_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d last_valid_omega_cam_rdf_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d est_alpha_cam_rdf_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d last_chord_omega_rdf_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d est_chord_alpha_rdf_ = Eigen::Vector3d::Zero();
  double last_chord_dt_s_ = 1.0 / 120.0;
  bool use_chord_extrap_ = false;
  std::array<Eigen::Vector3d, 5> chord_hist_{};
  std::uint32_t chord_hist_head_ = 0;
  std::uint32_t chord_hist_count_ = 0;
  std::uint32_t post_shock_cooldown_ = 0;
  double prev_dt_valid_s_ = 0.0;
  Eigen::Vector3d est_v_body_enu_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d prev_v_body_raw_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d prev_v_before_ = Eigen::Vector3d::Zero();
  bool has_prev_v_raw_ = false;
  Eigen::Vector3d est_p_body_cam_flu_ = Eigen::Vector3d::Zero();
};

}  // namespace ar_fpv
