#pragma once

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
  Sophus::SE3d T_world_cam{};
  Sophus::SE3d T_world_body{};
};

// Implements Policy beta (Source of Truth Section 5):
// - Raw decoded video always displays immediately.
// - If SEI is missing/CRC-invalid while prior tracking was healthy, coast world-locked pose for at
//   most 2 frames (<= 22 ms) via right-multiplied local RDF twist:
//     T_world_cam(t + dt) = T_world_cam(t) * exp([omega_cam_rdf * dt]_x)
// - Fade out / suppress 3D virtual gates and assert HUD tracking warning on frame 3+ or immediately
//   if position/attitude uncertainty norms exceed thresholds.
class PolicyBetaCoaster {
 public:
  struct Config {
    std::uint32_t max_coast_frames = 2;
    double max_coast_duration_s = 0.022;
    double nominal_frame_dt_s = 1.0 / 120.0;
    float max_pos_std_m = 0.15f;
    float max_att_std_rad = 0.02f;  // ~1.15 deg safety gate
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
        coasted_frames_ = 0;
        coasted_time_s_ = 0.0;
        out.render_world_ar = false;
        out.hud_tracking_warning = true;
        out.ar_opacity = 0.0f;
        return out;
      }

      last_T_world_cam_ = FramePoseHeader::from_wire_pose(sei.T_world_cam);
      last_T_world_body_ = FramePoseHeader::from_wire_pose(sei.T_world_body);
      last_omega_cam_rdf_ = Eigen::Vector3d(
          sei.omega_cam_rdf[0], sei.omega_cam_rdf[1], sei.omega_cam_rdf[2]);
      last_t_exp_mid_us_ = sei.t_exp_mid_us;
      has_prior_ = true;
      coasted_frames_ = 0;
      coasted_time_s_ = 0.0;

      out.render_world_ar = true;
      out.hud_tracking_warning = false;
      out.ar_opacity = 1.0f;
      out.coasted_frames = 0;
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

    const double dt_s = (fallback_frame_dt_s > 0.0) ? fallback_frame_dt_s : cfg_.nominal_frame_dt_s;
    ++coasted_frames_;
    coasted_time_s_ += dt_s;

    if (coasted_frames_ > cfg_.max_coast_frames || coasted_time_s_ > cfg_.max_coast_duration_s) {
      out.render_world_ar = false;
      out.hud_tracking_warning = true;
      out.ar_opacity = 0.0f;
      out.coasted_frames = coasted_frames_;
      return out;
    }

    // Right-multiply local RDF angular velocity twist on T_world_cam
    const Sophus::SO3d dR_rdf = Sophus::SO3d::exp(last_omega_cam_rdf_ * dt_s);
    last_T_world_cam_ = Sophus::SE3d(
        (last_T_world_cam_.so3() * dR_rdf).unit_quaternion(),
        last_T_world_cam_.translation());

    const Eigen::Vector3d omega_world = last_T_world_cam_.so3() * last_omega_cam_rdf_;
    const Eigen::Vector3d omega_body_flu = last_T_world_body_.so3().inverse() * omega_world;
    last_T_world_body_ = Sophus::SE3d(
        (last_T_world_body_.so3() * Sophus::SO3d::exp(omega_body_flu * dt_s)).unit_quaternion(),
        last_T_world_body_.translation());

    out.render_world_ar = true;
    out.hud_tracking_warning = false;
    out.ar_opacity = (coasted_frames_ == 1) ? 1.0f : 0.85f;
    out.coasted_frames = coasted_frames_;
    out.T_world_cam = last_T_world_cam_;
    out.T_world_body = last_T_world_body_;
    return out;
  }

 private:
  Config cfg_{};
  bool has_prior_ = false;
  std::uint32_t coasted_frames_ = 0;
  double coasted_time_s_ = 0.0;
  std::uint64_t last_t_exp_mid_us_ = 0;
  Sophus::SE3d last_T_world_cam_{};
  Sophus::SE3d last_T_world_body_{};
  Eigen::Vector3d last_omega_cam_rdf_ = Eigen::Vector3d::Zero();
};

}  // namespace ar_fpv
