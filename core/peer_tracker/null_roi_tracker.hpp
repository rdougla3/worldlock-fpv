#pragma once

#include "ar_fpv/peer_drone_tracker.hpp"

namespace ar_fpv {

// Baseline zero-CV ROI plugin: relies strictly on 1PPS-synchronized PoseRingBuffer(t_exp_mid_us)
// RTK+IMU trajectories with zero computer-vision bias updates.
class NullRoiTracker final : public IRoiCentroidTracker {
 public:
  [[nodiscard]] PeerTrackerMode mode() const noexcept override {
    return PeerTrackerMode::kNullRtkOnly;
  }

  [[nodiscard]] RoiCentroidObservation detect_cpu(
      const RoiFrameContext& ctx,
      std::span<const std::uint8_t> curr_frame_bytes,
      std::span<const std::uint8_t> prev_frame_bytes,
      VideoPixelFormat format) override {
    (void)ctx;
    (void)curr_frame_bytes;
    (void)prev_frame_bytes;
    (void)format;
    return RoiCentroidObservation{};
  }
};

}  // namespace ar_fpv
