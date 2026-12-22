#include "udp_link_emulator.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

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
  if (tx_fd_ >= 0) ::close(tx_fd_);
  if (rx_fd_ >= 0) ::close(rx_fd_);
}

bool UdpLinkEmulator::initialize(std::uint16_t port) {
  rx_fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  tx_fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (rx_fd_ < 0 || tx_fd_ < 0) {
    return false;
  }

  const int buf_bytes = 4 * 1024 * 1024;
  ::setsockopt(rx_fd_, SOL_SOCKET, SO_RCVBUF, &buf_bytes, sizeof(buf_bytes));
  ::setsockopt(tx_fd_, SOL_SOCKET, SO_SNDBUF, &buf_bytes, sizeof(buf_bytes));

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(port);
  if (::bind(rx_fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
    return false;
  }

  socklen_t len = sizeof(addr);
  if (::getsockname(rx_fd_, reinterpret_cast<sockaddr*>(&addr), &len) < 0) {
    return false;
  }
  bound_port_ = ntohs(addr.sin_port);
  return true;
}

bool UdpLinkEmulator::transmit_access_unit(
    std::uint32_t tx_seq, std::span<const std::uint8_t> annex_b_au) {
  if (tx_fd_ < 0 || annex_b_au.empty()) {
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
  dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  dst.sin_port = htons(bound_port_);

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

    const ssize_t sent = ::sendto(
        tx_fd_, datagram.data(), datagram.size(), 0,
        reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
    if (sent != static_cast<ssize_t>(datagram.size())) {
      return false;
    }
  }
  return true;
}

std::optional<std::vector<std::uint8_t>> UdpLinkEmulator::receive_access_unit() {
  if (rx_fd_ < 0) {
    return std::nullopt;
  }

  std::uint8_t buf[1500];
  ssize_t n = ::recvfrom(rx_fd_, buf, sizeof(buf), 0, nullptr, nullptr);
  if (n < static_cast<ssize_t>(sizeof(UdpChunkHeader))) {
    return std::nullopt;
  }

  UdpChunkHeader first_hdr{};
  std::memcpy(&first_hdr, buf, sizeof(UdpChunkHeader));
  if (first_hdr.magic != kChunkMagic ||
      static_cast<std::size_t>(n) < sizeof(UdpChunkHeader) + first_hdr.payload_len) {
    return std::nullopt;
  }

  std::map<std::uint16_t, std::vector<std::uint8_t>> parts;
  parts[first_hdr.chunk_idx] = std::vector<std::uint8_t>(
      buf + sizeof(UdpChunkHeader), buf + sizeof(UdpChunkHeader) + first_hdr.payload_len);

  while (parts.size() < first_hdr.total_sent_chunks) {
    n = ::recvfrom(rx_fd_, buf, sizeof(buf), 0, nullptr, nullptr);
    if (n < static_cast<ssize_t>(sizeof(UdpChunkHeader))) {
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

}  // namespace ar_fpv
