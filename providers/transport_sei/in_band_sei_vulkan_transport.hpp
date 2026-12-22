#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <span>

#include "ar_fpv/synced_frame_packet.hpp"
#include "udp_link_emulator.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace ar_fpv {

struct TransportDecodeTimings {
  double udp_rx_ms = 0.0;
  double sei_demux_us = 0.0;
  double vk_video_decode_ms = 0.0;
};

// Ground Pre-Decoder SEI Demux + Zero-Copy Vulkan Video (VK_KHR_video_decode_h265) Transport:
// - Shares VulkanMultiviewPipeline's VkDevice so hardware-decoded multiplane NV12 AVVkFrame images
//   remain 100% in VRAM with zero CPU copies.
// - Pairs FramePoseHeader via AuSeqKeyedSeiDemuxer (immune to dropped P-frame FIFO shifts).
class InBandSeiVulkanVideoTransport final : public ISyncedVideoTransport {
 public:
  InBandSeiVulkanVideoTransport();
  ~InBandSeiVulkanVideoTransport() override;

  InBandSeiVulkanVideoTransport(const InBandSeiVulkanVideoTransport&) = delete;
  InBandSeiVulkanVideoTransport& operator=(const InBandSeiVulkanVideoTransport&) = delete;

  bool initialize(
      VulkanMultiviewPipeline& shared_pipeline,
      const KannalaBrandtIntrinsics& intr,
      UdpLinkEmulator* optional_udp_source = nullptr);

  // Directly ingests one Annex-B Access Unit into the pre-decoder SEI demuxer + hardware decoder.
  bool ingest_annex_b_access_unit(std::span<const std::uint8_t> annex_b_au);

  // Polls UDP source (if attached) and drains the next zero-copy decoded NV12 SyncedFramePacket.
  // Note: Caller MUST call release_active_frame(packet.image.vk_wait_value) after submitting its
  // Vulkan compositing command buffer so the timeline semaphore value is written back to AVVkFrame.
  std::optional<SyncedFramePacket> poll_next_frame() override;

  void release_active_frame(std::uint64_t updated_timeline_sem_value);

  [[nodiscard]] TransportDecodeTimings last_timings() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ar_fpv
