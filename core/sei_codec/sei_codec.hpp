#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "ar_fpv/frame_pose_header.hpp"

namespace ar_fpv {

// IEEE 802.3 CRC32 (polynomial 0xEDB88320, standard Ethernet/ZIP reflection).
[[nodiscard]] std::uint32_t compute_crc32_ieee(std::span<const std::uint8_t> data) noexcept;

// Packs FramePoseHeader into its exact 116-byte little-endian raw wire payload (populates crc32).
// Returns std::nullopt if local ENU arena bounds (> 10 km) or finite checks fail.
[[nodiscard]] std::optional<std::array<std::uint8_t, kFramePoseWireBytes>>
serialize_frame_pose_wire(FramePoseHeader header) noexcept;

// Unpacks and verifies UUID, protocol version, CRC32, and local ENU bounds from a 116-byte buffer.
[[nodiscard]] std::optional<FramePoseHeader>
deserialize_frame_pose_wire(std::span<const std::uint8_t> wire_bytes) noexcept;

// Annex-B emulation prevention byte stuffing (inserts 0x03 before 0x000000..0x000003).
[[nodiscard]] std::vector<std::uint8_t>
annex_b_escape_rbsp(std::span<const std::uint8_t> rbsp);

// Removes Annex-B 0x000003 emulation prevention bytes back to raw RBSP.
[[nodiscard]] std::vector<std::uint8_t>
annex_b_unescape_ebsp(std::span<const std::uint8_t> ebsp);

// Builds a complete Annex-B H.265 PREFIX_SEI_NUT NALU (0x00 0x00 0x00 0x01 start code +
// 2-byte HEVC NALU header [nal_unit_type=39] + user_data_unregistered payloadType=5 +
// 0x000003-escaped 116-byte FramePoseHeader + rbsp_trailing_bits).
[[nodiscard]] std::optional<std::vector<std::uint8_t>>
pack_h265_prefix_sei_nalu(const FramePoseHeader& header);

// Scans an Annex-B Access Unit byte buffer for an ar_fpv PREFIX_SEI_NUT and unpacks it (< 5 us).
[[nodiscard]] std::optional<FramePoseHeader>
extract_pose_sei_from_annex_b_au(std::span<const std::uint8_t> annex_b_au) noexcept;

// Sequence-keyed Pre-Decoder SEI Demuxer (Source of Truth Section 5):
// Tags each input Access Unit fed to NVDEC / Vulkan Video with monotonic au_seq, stores any valid
// FramePoseHeader in a bounded map, pairs surviving decoded VkImage frames by echoed au_seq, and
// evicts all entries < decoded_au_seq so dropped P-frames never cause FIFO pose desynchronization.
class AuSeqKeyedSeiDemuxer {
 public:
  explicit AuSeqKeyedSeiDemuxer(std::size_t max_in_flight = 64) noexcept
      : max_in_flight_(max_in_flight) {}

  // Call prior to submitting an Annex-B Access Unit to the hardware H.265 decoder.
  // Returns the monotonic au_seq timestamp to attach to the decoder's input packet.
  std::uint64_t ingest_access_unit(std::span<const std::uint8_t> annex_b_au);

  // Call when a decoded GPU frame emerges with its echoed parser timestamp decoded_au_seq.
  // Automatically evicts orphaned SEI entries from dropped/undecodable earlier frames.
  [[nodiscard]] std::optional<FramePoseHeader>
  take_pose_for_decoded_au(std::uint64_t decoded_au_seq) noexcept;

  [[nodiscard]] std::size_t buffered_count() const noexcept { return entries_.size(); }

 private:
  std::size_t max_in_flight_ = 64;
  std::uint64_t next_au_seq_ = 1;
  std::deque<std::pair<std::uint64_t, FramePoseHeader>> entries_;
};

}  // namespace ar_fpv
