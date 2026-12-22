#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <unordered_set>
#include <vector>

namespace ar_fpv {

// Real Linux Kernel Loopback UDP MTU Fragmenter + WFB-ng RF Fault Injector:
// - Transmits Annex-B Access Units across real AF_INET SOCK_DGRAM sockets (127.0.0.1 ephemeral port)
//   in <= 1180 B MTU datagrams (Chunk 0 = leading PREFIX_SEI_NUT NALU when present; Chunks 1..N-1 =
//   H.265 video slices).
// - Supports deterministic RF fault injection for Milestone 2 acceptance tests:
//   1. drop_video_keep_sei_frames: drops H.265 video slice datagrams while delivering PREFIX_SEI_NUT
//      (verifies AuSeqKeyedSeiDemuxer evicts orphaned SEIs without shifting pose-to-frame sync).
//   2. corrupt_sei_keep_video_frames: flips a byte inside PREFIX_SEI_NUT while delivering intact
//      H.265 video slices (verifies CRC32 rejection + Policy beta <= 2-frame coasting).
class UdpLinkEmulator {
 public:
  UdpLinkEmulator();
  ~UdpLinkEmulator();

  UdpLinkEmulator(const UdpLinkEmulator&) = delete;
  UdpLinkEmulator& operator=(const UdpLinkEmulator&) = delete;

  bool initialize(std::uint16_t port = 0);

  void set_drop_video_keep_sei_frames(std::unordered_set<std::uint32_t> frames) {
    drop_video_keep_sei_ = std::move(frames);
  }
  void set_corrupt_sei_keep_video_frames(std::unordered_set<std::uint32_t> frames) {
    corrupt_sei_keep_video_ = std::move(frames);
  }

  // Fragments and sends one Access Unit across the kernel UDP socket.
  bool transmit_access_unit(std::uint32_t tx_seq, std::span<const std::uint8_t> annex_b_au);

  // Drains UDP datagrams and returns the next reassembled (potentially partial/corrupted) AU.
  [[nodiscard]] std::optional<std::vector<std::uint8_t>> receive_access_unit();

 private:
  int tx_fd_ = -1;
  int rx_fd_ = -1;
  std::uint16_t bound_port_ = 0;
  std::unordered_set<std::uint32_t> drop_video_keep_sei_;
  std::unordered_set<std::uint32_t> corrupt_sei_keep_video_;
};

}  // namespace ar_fpv
