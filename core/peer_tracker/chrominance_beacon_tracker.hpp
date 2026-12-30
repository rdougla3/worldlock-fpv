#pragma once

#include "ar_fpv/peer_drone_tracker.hpp"

namespace ar_fpv {

class VulkanRoiComputeDispatcher;

// Active Narrowband LED Beacon ROI Centroid Tracker:
//   - Continuous Mode (`kContinuous`): Evaluates BT.709 YCbCr projection onto the peer drone's
//     assigned beacon quadrant (e.g., Electric Magenta `+Cb, +Cr` or Electric Cyan `+Cb, -Cr`),
//     rejects saturated white specular sun glints, checks physical blob area vs. range r, and
//     enforces Peak-to-Sidelobe Ratio (PSR) sharpness.
//   - Optional Strobe Mode (`kFrameAlternatingStrobe`): Uses ego-rotation ray warping between
//     frames k-1 and k to isolate 1PPS+FSYNC even/odd frame-modulated high-peak luma pulses on the
//     full-resolution Y plane out to 50+ m even in zero-transverse-velocity tail-chases.
class ChrominanceBeaconTracker final : public IRoiCentroidTracker {
 public:
  explicit ChrominanceBeaconTracker(VulkanRoiComputeDispatcher* gpu_dispatcher = nullptr) noexcept
      : gpu_dispatcher_(gpu_dispatcher) {}

  void set_gpu_dispatcher(VulkanRoiComputeDispatcher* dispatcher) noexcept {
    gpu_dispatcher_ = dispatcher;
  }

  [[nodiscard]] PeerTrackerMode mode() const noexcept override {
    return PeerTrackerMode::kChrominanceBeacon;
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
