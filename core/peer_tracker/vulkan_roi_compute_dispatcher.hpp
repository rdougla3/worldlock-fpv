#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "ar_fpv/peer_drone_tracker.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace ar_fpv {

// Zero-Copy Vulkan Compute Dispatcher for all 3 GPU-accelerated ROI Centroid Plugins:
//   1. `roi_chrominance_beacon.comp`  (< 0.03 ms)
//   2. `roi_ego_motion_contrast.comp` (< 0.06 ms)
//   3. `roi_micro_heatmap_cnn.comp`   (< 0.12 ms)
// Supports both attaching directly to `VulkanMultiviewPipeline::shared_video_device()` (sampling
// live zero-copy NV12 / RGBA8 VkImages via immutable VkSamplerYcbcrConversion) and standalone
// headless initialization for deterministic GPU-vs-CPU parity unit tests.
class VulkanRoiComputeDispatcher {
 public:
  VulkanRoiComputeDispatcher();
  ~VulkanRoiComputeDispatcher();

  VulkanRoiComputeDispatcher(const VulkanRoiComputeDispatcher&) = delete;
  VulkanRoiComputeDispatcher& operator=(const VulkanRoiComputeDispatcher&) = delete;

  // Initializes standalone headless Vulkan compute device.
  bool initialize_standalone(const std::string& spv_dir = AR_FPV_PEER_SHADER_SPV_DIR);

  // Attaches to an existing SharedVulkanVideoDevice (e.g., VulkanMultiviewPipeline) for zero-copy
  // NV12 / RGBA8 compute dispatch on the shared VkQueue.
  bool initialize_shared(
      const SharedVulkanVideoDevice& shared_dev,
      std::function<void()> lock_queue_fn = {},
      std::function<void()> unlock_queue_fn = {},
      const std::string& spv_dir = AR_FPV_PEER_SHADER_SPV_DIR);

  [[nodiscard]] bool is_initialized() const noexcept;

  bool upload_cnn_weights(std::span<const float> weights);

  // Convenience uploader into internal RGBA8 slot (0 = curr, 1 = prev) for CPU-buffer callers/tests.
  [[nodiscard]] std::optional<GpuImageHandle> upload_rgba8_test_frame(
      int slot,
      std::uint32_t width,
      std::uint32_t height,
      std::span<const std::uint8_t> rgba8_bytes);

  [[nodiscard]] std::optional<RoiCentroidObservation> dispatch_chrominance_beacon(
      const RoiFrameContext& ctx,
      const GpuImageHandle& curr_img,
      const GpuImageHandle* prev_img = nullptr);

  [[nodiscard]] std::optional<RoiCentroidObservation> dispatch_ego_motion_contrast(
      const RoiFrameContext& ctx,
      const GpuImageHandle& curr_img,
      const GpuImageHandle& prev_img);

  [[nodiscard]] std::optional<RoiCentroidObservation> dispatch_micro_heatmap_cnn(
      const RoiFrameContext& ctx,
      const GpuImageHandle& curr_img);

  [[nodiscard]] double last_gpu_compute_ms() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ar_fpv
