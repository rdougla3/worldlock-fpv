#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <unordered_set>
#include <vector>

#include "ar_fpv/platform_sockets.hpp"

namespace ar_fpv {

// Cross-Platform Kernel UDP MTU Fragmenter, WFB-ng / Ground-Mast Bridge Receiver & Fault Injector:
// - Supports both loopback SITL (`127.0.0.1`) and external Gigabit Ethernet / USB-C NCM Ground-Mast
//   Bridge (`0.0.0.0:5600`) UDP H.265 + PREFIX_SEI_NUT ingestion across Linux, Windows, and macOS.
// - Accepts three inbound UDP framing modes automatically:
//   1. `ARUD` (`0x41525544`) chunked Access Units (Chunk 0 = isolated leading PREFIX_SEI_NUT).
//   2. Raw Annex-B (`0x00000001` / `0x000001`) Access-Unit datagrams.
//   3. RFC 7798 RTP H.265 Single-NALU / AP (`48`) / FU (`49`) packets emitted by stock `wfb_rx`.
class UdpLinkEmulator {
 public:
  UdpLinkEmulator();
  ~UdpLinkEmulator();

  UdpLinkEmulator(const UdpLinkEmulator&) = delete;
  UdpLinkEmulator& operator=(const UdpLinkEmulator&) = delete;

  bool initialize(std::uint16_t port = 0);
  bool initialize_receiver(const std::string& bind_host, std::uint16_t port);

  [[nodiscard]] std::uint16_t bound_port() const noexcept { return bound_port_; }

  void set_drop_video_keep_sei_frames(std::unordered_set<std::uint32_t> frames) {
    drop_video_keep_sei_ = std::move(frames);
  }
  void set_corrupt_sei_keep_video_frames(std::unordered_set<std::uint32_t> frames) {
    corrupt_sei_keep_video_ = std::move(frames);
  }

  // Fragments and sends one Access Unit across the kernel UDP socket.
  bool transmit_access_unit(
      std::uint32_t tx_seq,
      std::span<const std::uint8_t> annex_b_au,
      const std::string& dst_host = "127.0.0.1",
      std::uint16_t dst_port = 0);

  // Drains UDP datagrams and returns the next reassembled (potentially partial/corrupted) AU.
  [[nodiscard]] std::optional<std::vector<std::uint8_t>> receive_access_unit();

 private:
  net::SocketHandle tx_fd_ = net::kInvalidSocket;
  net::SocketHandle rx_fd_ = net::kInvalidSocket;
  std::uint16_t bound_port_ = 0;
  std::unordered_set<std::uint32_t> drop_video_keep_sei_;
  std::unordered_set<std::uint32_t> corrupt_sei_keep_video_;

  // Stateful RFC 7798 RTP H.265 Access-Unit accumulator across non-blocking polls
  std::uint32_t rtp_active_timestamp_ = 0;
  bool rtp_has_active_au_ = false;
  std::vector<std::uint8_t> rtp_au_accum_;
  std::vector<std::uint8_t> rtp_fu_accum_;
  bool rtp_fu_in_progress_ = false;
};

}  // namespace ar_fpv
