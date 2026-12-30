#pragma once

#include "ar_fpv/peer_drone_tracker.hpp"

namespace ar_fpv {

class VulkanRoiComputeDispatcher;

// Passive Zero-ML Ego-Rotation-Compensated Motion + Local Contrast Tracker:
// Uses Ego Drone A's exact inter-frame camera rotation R_{cam}(t_{k-1} <- t_k) from FramePoseHeader
// and Kannala-Brandt ray projection to warp Frame k-1 into Frame k's ROI, suppressing static distant
// scenery during 400+ deg/s snap-rolls while isolating Rival Drone B's independent motion + center-
// surround dark fuselage contrast.
class EgoMotionContrastTracker final : public IRoiCentroidTracker {
 public:
  explicit EgoMotionContrastTracker(VulkanRoiComputeDispatcher* gpu_dispatcher = nullptr) noexcept
      : gpu_dispatcher_(gpu_dispatcher) {}

  void set_gpu_dispatcher(VulkanRoiComputeDispatcher* dispatcher) noexcept {
    gpu_dispatcher_ = dispatcher;
  }

  [[nodiscard]] PeerTrackerMode mode() const noexcept override {
    return PeerTrackerMode::kEgoMotionContrast;
  }

  [[nodiscard]] RoiCentroidObservation detect_cpu(
      const RoiFrameContext& ctx,
      std::span<const std::uint8_t> curr_frame_bytes,
      std::span<const std::uint8_t> prev_frame_bytes,
      VideoPixelFormat format) override;

  [[nodiscard]] std::optional<RoiCentroidObservation> detect_gpu(
      const RoiFrameContext& ctx,
      const GpuImageHandle& curr_gpu_image,
      const GpuImageHandle* prev_gpu_image = nullptr) override;

 private:
  VulkanRoiComputeDispatcher* gpu_dispatcher_ = nullptr;
};

}  // namespace ar_fpv
