#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "ar_fpv/peer_drone_tracker.hpp"

namespace ar_fpv {

class VulkanRoiComputeDispatcher;

// Portable Zero-SDK-Lock-In 64x64 -> 16x16 Micro Center-of-Mass Heatmap CNN Tracker:
//   - Executes a 4-layer translation-equivariant fully-convolutional keypoint network (9,161 fp32
//     weights = 36.6 KB) over a patch-normalized 64x64 BT.709 YCbCr ROI crop.
//   - Runs natively in < 0.15 ms via a single-workgroup Vulkan Compute Shader (`detect_gpu`) on
//     both x86_64 RTX GPUs and embedded RK3588S Mali-G610 GPUs, with a bit-matched CPU C++20
//     reference path (`detect_cpu`).
//   - Embeds verified default weights while supporting runtime `.bin` weight hot-loading.
class MicroHeatmapCnnTracker final : public IRoiCentroidTracker {
 public:
  static constexpr std::size_t kExpectedWeightCount = 9161u;

  explicit MicroHeatmapCnnTracker(VulkanRoiComputeDispatcher* gpu_dispatcher = nullptr);

  void set_gpu_dispatcher(VulkanRoiComputeDispatcher* dispatcher) noexcept;

  // Loads CRC32-verified `ARFPCNN1` binary weight file exported by `train_micro_quad_cnn.py`.
  bool load_weights_from_file(const std::string& bin_path, std::string* out_error = nullptr);

  [[nodiscard]] const std::vector<float>& weights() const noexcept { return weights_; }

  [[nodiscard]] PeerTrackerMode mode() const noexcept override {
    return PeerTrackerMode::kMicroHeatmapCnn;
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
  float min_confidence_ = 0.36f;
  std::vector<float> weights_;
  VulkanRoiComputeDispatcher* gpu_dispatcher_ = nullptr;
};

}  // namespace ar_fpv
