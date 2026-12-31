#include "udp_link_emulator.hpp"

#include <algorithm>
#include <cstring>
#include <map>

namespace ar_fpv {
namespace {

constexpr std::size_t kMaxPayloadPerUdpChunk = 1160;
constexpr std::uint32_t kChunkMagic = 0x41525544u;  // "ARUD"

struct UdpChunkHeader {
  std::uint32_t magic = kChunkMagic;
  std::uint32_t tx_seq = 0;
  std::uint16_t chunk_idx = 0;
  std::uint16_t total_sent_chunks = 0;
  std::uint16_t payload_len = 0;
  std::uint16_t reserved = 0;
};
static_assert(sizeof(UdpChunkHeader) == 16);

void append_annex_b_start_code(std::vector<std::uint8_t>& dst) {
  static constexpr std::uint8_t kSc[4] = {0x00u, 0x00u, 0x00u, 0x01u};
  dst.insert(dst.end(), kSc, kSc + 4);
}

bool starts_with_annex_b_start_code(const std::uint8_t* p, std::size_t n) noexcept {
  if (n >= 4 && p[0] == 0u && p[1] == 0u && p[2] == 0u && p[3] == 1u) return true;
  if (n >= 3 && p[0] == 0u && p[1] == 0u && p[2] == 1u) return true;
  return false;
}

// Finds the byte boundary right after a leading PREFIX_SEI_NUT NALU (nal_unit_type == 39) so Chunk 0
// isolates the SEI header packet from subsequent H.265 video slice packets (matching RFC 7798 RTP).
std::size_t find_leading_sei_end_offset(std::span<const std::uint8_t> au) noexcept {
  if (au.size() < 8) {
    return 0;
  }
  if (!(au[0] == 0 && au[1] == 0 && au[2] == 0 && au[3] == 1)) {
    return 0;
  }
  const std::uint8_t nal_type = static_cast<std::uint8_t>((au[4] >> 1u) & 0x3Fu);
  if (nal_type != 39u) {
    return 0;
  }
  for (std::size_t p = 6; p + 4 <= au.size(); ++p) {
    if (au[p] == 0 && au[p + 1] == 0 &&
        (au[p + 2] == 1 || (au[p + 2] == 0 && au[p + 3] == 1))) {
      return p;
    }
  }
  return au.size();
}

}  // namespace

UdpLinkEmulator::UdpLinkEmulator() = default;

UdpLinkEmulator::~UdpLinkEmulator() {
  net::close_socket(tx_fd_);
  net::close_socket(rx_fd_);
}

bool UdpLinkEmulator::initialize(std::uint16_t port) {
  return initialize_receiver("127.0.0.1", port);
}

bool UdpLinkEmulator::initialize_receiver(const std::string& bind_host, std::uint16_t port) {
  if (!net::ensure_sockets_initialized()) {
    return false;
  }
  net::close_socket(tx_fd_);
  net::close_socket(rx_fd_);

  rx_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  tx_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (rx_fd_ == net::kInvalidSocket || tx_fd_ == net::kInvalidSocket) {
    net::close_socket(tx_fd_);
    net::close_socket(rx_fd_);
    tx_fd_ = net::kInvalidSocket;
    rx_fd_ = net::kInvalidSocket;
    return false;
  }
  net::disable_udp_connreset(rx_fd_);
  net::disable_udp_connreset(tx_fd_);

  if (!net::set_socket_nonblocking(rx_fd_) || !net::set_socket_nonblocking(tx_fd_)) {
    return false;
  }

  net::set_socket_reuseaddr(rx_fd_);
  const int buf_bytes = 4 * 1024 * 1024;
  net::set_socket_buffer_sizes(rx_fd_, buf_bytes, buf_bytes);
  net::set_socket_buffer_sizes(tx_fd_, buf_bytes, buf_bytes);

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (bind_host.empty() || bind_host == "0.0.0.0") {
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
  } else if (::inet_pton(AF_INET, bind_host.c_str(), &addr.sin_addr) != 1) {
    return false;
  }

  if (::bind(rx_fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
    return false;
  }

  net::SockLen len = sizeof(addr);
  if (::getsockname(rx_fd_, reinterpret_cast<sockaddr*>(&addr), &len) != 0) {
    return false;
  }
  bound_port_ = ntohs(addr.sin_port);
  return true;
}

bool UdpLinkEmulator::transmit_access_unit(
    std::uint32_t tx_seq,
    std::span<const std::uint8_t> annex_b_au,
    const std::string& dst_host,
    std::uint16_t dst_port) {
  if (tx_fd_ == net::kInvalidSocket || annex_b_au.empty()) {
    return false;
  }

  std::vector<std::vector<std::uint8_t>> chunks;
  const std::size_t sei_end = find_leading_sei_end_offset(annex_b_au);
  std::size_t offset = 0;

  if (sei_end > 0 && sei_end <= kMaxPayloadPerUdpChunk) {
    std::vector<std::uint8_t> sei_chunk(annex_b_au.begin(), annex_b_au.begin() + sei_end);
    if (corrupt_sei_keep_video_.contains(tx_seq) && sei_chunk.size() > 24) {
      sei_chunk[24] ^= 0xFFu;  // Flip payload byte -> triggers IEEE CRC32 rejection
    }
    chunks.push_back(std::move(sei_chunk));
    offset = sei_end;
  }

  const bool drop_video = drop_video_keep_sei_.contains(tx_seq);
  if (!drop_video) {
    while (offset < annex_b_au.size()) {
      const std::size_t take = std::min(kMaxPayloadPerUdpChunk, annex_b_au.size() - offset);
      chunks.emplace_back(annex_b_au.begin() + offset, annex_b_au.begin() + offset + take);
      offset += take;
    }
  }

  if (chunks.empty()) {
    return true;
  }

  sockaddr_in dst{};
  dst.sin_family = AF_INET;
  const std::uint16_t target_port = (dst_port != 0) ? dst_port : bound_port_;
  dst.sin_port = htons(target_port);
  if (::inet_pton(AF_INET, dst_host.c_str(), &dst.sin_addr) != 1) {
    return false;
  }

  std::vector<std::uint8_t> datagram;
  datagram.reserve(sizeof(UdpChunkHeader) + kMaxPayloadPerUdpChunk);

  for (std::size_t idx = 0; idx < chunks.size(); ++idx) {
    UdpChunkHeader hdr{};
    hdr.tx_seq = tx_seq;
    hdr.chunk_idx = static_cast<std::uint16_t>(idx);
    hdr.total_sent_chunks = static_cast<std::uint16_t>(chunks.size());
    hdr.payload_len = static_cast<std::uint16_t>(chunks[idx].size());

    datagram.resize(sizeof(UdpChunkHeader) + chunks[idx].size());
    std::memcpy(datagram.data(), &hdr, sizeof(UdpChunkHeader));
    std::memcpy(datagram.data() + sizeof(UdpChunkHeader), chunks[idx].data(), chunks[idx].size());

    const net::SSize sent = net::socket_sendto(
        tx_fd_,
        datagram.data(),
        datagram.size(),
        reinterpret_cast<const sockaddr*>(&dst),
        static_cast<net::SockLen>(sizeof(dst)));
    if (sent != static_cast<net::SSize>(datagram.size())) {
      return false;
    }
  }
  return true;
}

std::optional<std::vector<std::uint8_t>> UdpLinkEmulator::receive_access_unit() {
  if (rx_fd_ == net::kInvalidSocket) {
    return std::nullopt;
  }

  std::uint8_t buf[65507];
  net::SSize n = net::socket_recvfrom(rx_fd_, buf, sizeof(buf));
  if (n <= 0) {
    return std::nullopt;
  }
  const auto pkt_len = static_cast<std::size_t>(n);

  // Mode 1: WorldLock ARUD 16-byte chunked framing
  if (pkt_len >= sizeof(UdpChunkHeader)) {
    UdpChunkHeader first_hdr{};
    std::memcpy(&first_hdr, buf, sizeof(UdpChunkHeader));
    if (first_hdr.magic == kChunkMagic &&
        pkt_len >= sizeof(UdpChunkHeader) + first_hdr.payload_len) {
      std::map<std::uint16_t, std::vector<std::uint8_t>> parts;
      parts[first_hdr.chunk_idx] = std::vector<std::uint8_t>(
          buf + sizeof(UdpChunkHeader), buf + sizeof(UdpChunkHeader) + first_hdr.payload_len);

      while (parts.size() < first_hdr.total_sent_chunks) {
        n = net::socket_recvfrom(rx_fd_, buf, sizeof(buf));
        if (n < static_cast<net::SSize>(sizeof(UdpChunkHeader))) {
          break;
        }
        UdpChunkHeader hdr{};
        std::memcpy(&hdr, buf, sizeof(UdpChunkHeader));
        if (hdr.magic == kChunkMagic && hdr.tx_seq == first_hdr.tx_seq &&
            static_cast<std::size_t>(n) >= sizeof(UdpChunkHeader) + hdr.payload_len) {
          parts[hdr.chunk_idx] = std::vector<std::uint8_t>(
              buf + sizeof(UdpChunkHeader), buf + sizeof(UdpChunkHeader) + hdr.payload_len);
        }
      }

      std::vector<std::uint8_t> reassembled;
      for (auto& [k, bytes] : parts) {
        (void)k;
        reassembled.insert(reassembled.end(), bytes.begin(), bytes.end());
      }
      return reassembled;
    }
  }

  // Mode 2: Direct raw Annex-B Access-Unit UDP datagram (e.g. wfb_rx raw pipe)
  if (starts_with_annex_b_start_code(buf, pkt_len)) {
    return std::vector<std::uint8_t>(buf, buf + pkt_len);
  }

  // Mode 3: RFC 7798 RTP H.265 packet stream from Ethernet / USB-C Ground-Mast Bridge (`wfb_rx`)
  auto ingest_rtp_packet = [&](const std::uint8_t* p, std::size_t len) -> std::optional<std::vector<std::uint8_t>> {
    if (len < 14u || ((p[0] >> 6u) & 0x03u) != 2u) {
      return std::nullopt;
    }
    const bool has_padding = (p[0] & 0x20u) != 0u;
    const bool has_ext = (p[0] & 0x10u) != 0u;
    const std::size_t csrc_cnt = static_cast<std::size_t>(p[0] & 0x0Fu);
    const bool marker = (p[1] & 0x80u) != 0u;
    const std::uint32_t rtp_ts =
        (static_cast<std::uint32_t>(p[4]) << 24u) |
        (static_cast<std::uint32_t>(p[5]) << 16u) |
        (static_cast<std::uint32_t>(p[6]) << 8u) |
        static_cast<std::uint32_t>(p[7]);

    std::size_t off = 12u + csrc_cnt * 4u;
    if (has_ext) {
      if (off + 4u > len) return std::nullopt;
      const std::size_t ext_words =
          (static_cast<std::size_t>(p[off + 2u]) << 8u) | static_cast<std::size_t>(p[off + 3u]);
      off += 4u + ext_words * 4u;
    }
    std::size_t end = len;
    if (has_padding && end > off) {
      const std::size_t pad = p[end - 1u];
      if (pad <= end - off) end -= pad;
    }
    if (off + 2u > end) return std::nullopt;

    std::optional<std::vector<std::uint8_t>> flushed_prev;
    if (rtp_has_active_au_ && rtp_ts != rtp_active_timestamp_ && !rtp_au_accum_.empty()) {
      flushed_prev = std::move(rtp_au_accum_);
      rtp_au_accum_.clear();
      rtp_fu_accum_.clear();
      rtp_fu_in_progress_ = false;
    }
    rtp_has_active_au_ = true;
    rtp_active_timestamp_ = rtp_ts;

    const std::uint8_t hdr0 = p[off];
    const std::uint8_t hdr1 = p[off + 1u];
    const std::uint8_t nal_type = static_cast<std::uint8_t>((hdr0 >> 1u) & 0x3Fu);

    if (nal_type <= 47u) {
      append_annex_b_start_code(rtp_au_accum_);
      rtp_au_accum_.insert(rtp_au_accum_.end(), p + off, p + end);
    } else if (nal_type == 48u) {
      // Aggregation Packet (AP): sequence of 16-bit big-endian length-prefixed NALUs
      std::size_t q = off + 2u;
      while (q + 2u <= end) {
        const std::size_t nsz =
            (static_cast<std::size_t>(p[q]) << 8u) | static_cast<std::size_t>(p[q + 1u]);
        q += 2u;
        if (nsz == 0 || q + nsz > end) break;
        append_annex_b_start_code(rtp_au_accum_);
        rtp_au_accum_.insert(rtp_au_accum_.end(), p + q, p + q + nsz);
        q += nsz;
      }
    } else if (nal_type == 49u && off + 3u <= end) {
      // Fragmentation Unit (FU)
      const std::uint8_t fu_hdr = p[off + 2u];
      const bool fu_start = (fu_hdr & 0x80u) != 0u;
      const bool fu_end = (fu_hdr & 0x40u) != 0u;
      const std::uint8_t orig_type = static_cast<std::uint8_t>(fu_hdr & 0x3Fu);
      if (fu_start) {
        rtp_fu_accum_.clear();
        const std::uint8_t reconstructed_h0 =
            static_cast<std::uint8_t>((hdr0 & 0x81u) | (orig_type << 1u));
        rtp_fu_accum_.push_back(reconstructed_h0);
        rtp_fu_accum_.push_back(hdr1);
        rtp_fu_accum_.insert(rtp_fu_accum_.end(), p + off + 3u, p + end);
        rtp_fu_in_progress_ = true;
      } else if (rtp_fu_in_progress_) {
        rtp_fu_accum_.insert(rtp_fu_accum_.end(), p + off + 3u, p + end);
      }
      if (fu_end && rtp_fu_in_progress_) {
        append_annex_b_start_code(rtp_au_accum_);
        rtp_au_accum_.insert(rtp_au_accum_.end(), rtp_fu_accum_.begin(), rtp_fu_accum_.end());
        rtp_fu_accum_.clear();
        rtp_fu_in_progress_ = false;
      }
    }

    // Limit accumulator to 4 MiB against malformed non-marker streams
    if (rtp_au_accum_.size() > 4u * 1024u * 1024u) {
      rtp_au_accum_.clear();
      rtp_fu_accum_.clear();
      rtp_fu_in_progress_ = false;
      rtp_has_active_au_ = false;
    }

    if (marker && !rtp_au_accum_.empty()) {
      std::vector<std::uint8_t> completed = std::move(rtp_au_accum_);
      rtp_au_accum_.clear();
      rtp_fu_accum_.clear();
      rtp_fu_in_progress_ = false;
      rtp_has_active_au_ = false;
      return completed;
    }
    return flushed_prev;
  };

  if (auto au = ingest_rtp_packet(buf, pkt_len); au.has_value()) {
    return au;
  }
  // Drain remaining non-blocking fragments of the current RTP Access Unit if already queued
  for (int spin = 0; spin < 128; ++spin) {
    n = net::socket_recvfrom(rx_fd_, buf, sizeof(buf));
    if (n <= 0) break;
    if (auto au = ingest_rtp_packet(buf, static_cast<std::size_t>(n)); au.has_value()) {
      return au;
    }
  }
  return std::nullopt;
}

}  // namespace ar_fpv
