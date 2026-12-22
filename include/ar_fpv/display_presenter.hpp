#pragma once

#include <cstdint>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/synced_frame_packet.hpp"

namespace ar_fpv {

// Post-MVP seam: Head-tracked gimbal rate/angle setpoints sent over WFB-ng uplink.
struct GimbalSetpointCommand {
  std::uint64_t t_host_us = 0;
  Eigen::Quaterniond q_body_cam_desired = Eigen::Quaterniond::Identity();
  Eigen::Vector3d omega_feedforward_rad_s = Eigen::Vector3d::Zero();
};

class UplinkControlChannel {
 public:
  virtual ~UplinkControlChannel() = default;
  virtual bool send_gimbal_setpoint(const GimbalSetpointCommand& cmd) = 0;
};

// Decouples Camera Capture Pose T_world_cam(t_exp_mid_us) from Viewer Display Pose T_world_viewer(t_now).
// - v1 WindowedSwapchainPresenter & DrmLeasePresenter enforce T_world_viewer == T_world_cam.
// - Post-MVP VrTimewarpPresenter late-warps the composited frame at 90/120 Hz using live HMD pose.
class IDisplayPresenter {
 public:
  virtual ~IDisplayPresenter() = default;

  virtual bool present_composited_frame(
      const GpuImageHandle& composited_rgba,
      const Sophus::SE3d& T_world_cam_exp,
      const Sophus::SE3d& T_world_viewer_now,
      std::uint64_t t_exp_mid_us) = 0;
};

}  // namespace ar_fpv
