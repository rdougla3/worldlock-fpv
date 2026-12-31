#pragma once

#include <cstdint>
#include <memory>
#include <optional>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/synced_frame_packet.hpp"
#include "udp_link_emulator.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace ar_fpv {

struct VideoToolboxDecodeTimings {
  double sei_demux_us = 0.0;
  double vt_decode_ms = 0.0;
};

// Barrier B (macOS Apple Silicon) — Pre-Decoder SEI Demux + Zero-Copy VideoToolbox -> IOSurface ->
// MoltenVK (`VK_EXT_metal_objects`) H.265 Transport:
// 1. Pulls reassembled Annex-B Access Units from `UdpLinkEmulator` (or Ground-Mast UDP Bridge).
// 2. Extracts the 116-byte `FramePoseHeader` from `PREFIX_SEI_NUT` prior to hardware decode (< 5 us)
//    and tags the Access Unit with monotonic `au_seq` (`AuSeqKeyedSeiDemuxer` packet-loss safe).
// 3. Hardware-decodes HEVC slices via Apple `VTDecompressionSession` into `IOSurface`-backed
//    `CVPixelBuffer`s and imports them directly onto `VulkanMultiviewPipeline`'s shared `VkDevice`
//    via `CVMetalTextureCache` + `VK_EXT_metal_objects` (with host-coherent fallback for headless CI).
class InBandSeiVideoToolboxTransport final : public ISyncedVideoTransport {
 public:
  InBandSeiVideoToolboxTransport();
  ~InBandSeiVideoToolboxTransport() override;

  InBandSeiVideoToolboxTransport(const InBandSeiVideoToolboxTransport&) = delete;
  InBandSeiVideoToolboxTransport& operator=(const InBandSeiVideoToolboxTransport&) = delete;

  bool initialize(
      VulkanMultiviewPipeline& shared_pipeline,
      UdpLinkEmulator& udp_rx,
      const KannalaBrandtIntrinsics& intr);

  std::optional<SyncedFramePacket> poll_next_frame() override;

  [[nodiscard]] VideoToolboxDecodeTimings last_timings() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ar_fpv
