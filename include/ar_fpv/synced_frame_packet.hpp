#pragma once

#include <cstdint>
#include <optional>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/frame_pose_header.hpp"

namespace ar_fpv {

// Supported raw video pixel formats for zero-copy background compositing.
// Hardware H.265 decoders (NVDEC / Vulkan Video / MPP DMA-BUF) output 2-plane NV12;
// synthetic Milestone 1 test vectors and RGB camera rigs may provide RGBA8.
enum class VideoPixelFormat : std::uint8_t {
  kRgba8Unorm = 0,
  kNv12Bt709Narrow = 1,  // ITU-R BT.709 studio swing (Y: 16..235) via VkSamplerYcbcrConversion
  kNv12Bt709Full = 2,    // ITU-R BT.709 full swing (Y: 0..255) via VkSamplerYcbcrConversion
};

// Transport- and platform-agnostic GPU image descriptor handed to ArCompositorEngine.
// Underlying VkImage / VkImageView / VkSamplerYcbcrConversion pointers are stored as opaque
// handles in the header so non-Vulkan unit tests and codecs remain free of <vulkan/vulkan.h>.
struct GpuImageHandle {
  std::uint64_t vk_image = 0;
  std::uint64_t vk_image_view = 0;
  std::uint64_t vk_ycbcr_sampler = 0;
  std::uint64_t vk_timeline_semaphore = 0;
  std::uint64_t vk_wait_value = 0;
  std::int32_t vk_current_layout = 0;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  VideoPixelFormat format = VideoPixelFormat::kRgba8Unorm;
};

struct SyncedFramePacket {
  GpuImageHandle image{};
  bool has_valid_sei = false;
  FramePoseHeader pose_header{};
  KannalaBrandtIntrinsics intrinsics{};
  std::uint64_t host_decode_ready_us = 0;
};

class ISyncedVideoTransport {
 public:
  virtual ~ISyncedVideoTransport() = default;

  // Non-blocking or bounded-wait poll for the next decoded video frame and its au_seq-paired SEI.
  // Note: If SEI was corrupt or missing on the RF link, raw video still returns immediately with
  // has_valid_sei = false so ArCompositorEngine can execute Policy beta (<= 2-frame coasting).
  virtual std::optional<SyncedFramePacket> poll_next_frame() = 0;
};

}  // namespace ar_fpv
