#include "sei_codec.hpp"

#include <algorithm>
#include <bit>
#include <cstring>

namespace ar_fpv {
namespace {

constexpr std::uint8_t kHevcNalPrefixSeiNut = 39;
constexpr std::uint8_t kSeiPayloadUserDataUnregistered = 5;

constexpr auto make_crc32_table() noexcept {
  std::array<std::uint32_t, 256> table{};
  for (std::uint32_t i = 0; i < 256; ++i) {
    std::uint32_t c = i;
    for (int k = 0; k < 8; ++k) {
      c = (c & 1u) ? (0xEDB88320u ^ (c >> 1u)) : (c >> 1u);
    }
    table[i] = c;
  }
  return table;
}

constexpr auto kCrc32Table = make_crc32_table();

inline void write_u16_le(std::uint8_t* dst, std::uint16_t v) noexcept {
  dst[0] = static_cast<std::uint8_t>(v & 0xFFu);
  dst[1] = static_cast<std::uint8_t>((v >> 8u) & 0xFFu);
}

inline void write_u32_le(std::uint8_t* dst, std::uint32_t v) noexcept {
  dst[0] = static_cast<std::uint8_t>(v & 0xFFu);
  dst[1] = static_cast<std::uint8_t>((v >> 8u) & 0xFFu);
  dst[2] = static_cast<std::uint8_t>((v >> 16u) & 0xFFu);
  dst[3] = static_cast<std::uint8_t>((v >> 24u) & 0xFFu);
}

inline void write_u64_le(std::uint8_t* dst, std::uint64_t v) noexcept {
  for (int i = 0; i < 8; ++i) {
    dst[i] = static_cast<std::uint8_t>((v >> (8 * i)) & 0xFFu);
  }
}

inline void write_f32_le(std::uint8_t* dst, float f) noexcept {
  write_u32_le(dst, std::bit_cast<std::uint32_t>(f));
}

inline std::uint16_t read_u16_le(const std::uint8_t* src) noexcept {
  return static_cast<std::uint16_t>(src[0]) |
         (static_cast<std::uint16_t>(src[1]) << 8u);
}

inline std::uint32_t read_u32_le(const std::uint8_t* src) noexcept {
  return static_cast<std::uint32_t>(src[0]) |
         (static_cast<std::uint32_t>(src[1]) << 8u) |
         (static_cast<std::uint32_t>(src[2]) << 16u) |
         (static_cast<std::uint32_t>(src[3]) << 24u);
}

inline std::uint64_t read_u64_le(const std::uint8_t* src) noexcept {
  std::uint64_t v = 0;
  for (int i = 0; i < 8; ++i) {
    v |= (static_cast<std::uint64_t>(src[i]) << (8 * i));
  }
  return v;
}

inline float read_f32_le(const std::uint8_t* src) noexcept {
  return std::bit_cast<float>(read_u32_le(src));
}

}  // namespace

std::uint32_t compute_crc32_ieee(std::span<const std::uint8_t> data) noexcept {
  std::uint32_t crc = 0xFFFFFFFFu;
  for (const std::uint8_t b : data) {
    crc = kCrc32Table[(crc ^ b) & 0xFFu] ^ (crc >> 8u);
  }
  return crc ^ 0xFFFFFFFFu;
}

std::optional<std::array<std::uint8_t, kFramePoseWireBytes>>
serialize_frame_pose_wire(FramePoseHeader header) noexcept {
  if (!header.is_local_enu_valid()) {
    return std::nullopt;
  }
  header.uuid = kArFpvSeiUuid;
  header.version = kFramePoseProtocolVersion;

  std::array<std::uint8_t, kFramePoseWireBytes> buf{};
  std::size_t off = 0;

  std::memcpy(buf.data() + off, header.uuid.data(), 16);
  off += 16;
  buf[off++] = header.version;
  buf[off++] = header.flags;
  write_u16_le(buf.data() + off, header.intrinsics_id);
  off += 2;
  write_u64_le(buf.data() + off, header.frame_id);
  off += 8;
  write_u64_le(buf.data() + off, header.t_exp_mid_us);
  off += 8;

  for (float v : header.T_world_cam.translation_enu_m) {
    write_f32_le(buf.data() + off, v);
    off += 4;
  }
  for (float v : header.T_world_cam.quat_xyzw) {
    write_f32_le(buf.data() + off, v);
    off += 4;
  }
  for (float v : header.omega_cam_rdf) {
    write_f32_le(buf.data() + off, v);
    off += 4;
  }
  for (float v : header.T_world_body.translation_enu_m) {
    write_f32_le(buf.data() + off, v);
    off += 4;
  }
  for (float v : header.T_world_body.quat_xyzw) {
    write_f32_le(buf.data() + off, v);
    off += 4;
  }
  write_f32_le(buf.data() + off, header.pos_std_m);
  off += 4;
  write_f32_le(buf.data() + off, header.att_std_rad);
  off += 4;

  // Exact 112 bytes precede CRC32
  const std::uint32_t crc = compute_crc32_ieee(std::span<const std::uint8_t>(buf.data(), 112));
  write_u32_le(buf.data() + off, crc);
  return buf;
}

std::optional<FramePoseHeader>
deserialize_frame_pose_wire(std::span<const std::uint8_t> wire_bytes) noexcept {
  if (wire_bytes.size() < kFramePoseWireBytes) {
    return std::nullopt;
  }
  FramePoseHeader out{};
  std::memcpy(out.uuid.data(), wire_bytes.data(), 16);
  if (out.uuid != kArFpvSeiUuid) {
    return std::nullopt;
  }

  const std::uint32_t expected_crc =
      compute_crc32_ieee(wire_bytes.subspan(0, kFramePoseWireBytes - 4));
  const std::uint32_t actual_crc = read_u32_le(wire_bytes.data() + 112);
  if (expected_crc != actual_crc) {
    return std::nullopt;
  }

  std::size_t off = 16;
  out.version = wire_bytes[off++];
  if (out.version != kFramePoseProtocolVersion) {
    return std::nullopt;
  }
  out.flags = wire_bytes[off++];
  out.intrinsics_id = read_u16_le(wire_bytes.data() + off);
  off += 2;
  out.frame_id = read_u64_le(wire_bytes.data() + off);
  off += 8;
  out.t_exp_mid_us = read_u64_le(wire_bytes.data() + off);
  off += 8;

  for (float& v : out.T_world_cam.translation_enu_m) {
    v = read_f32_le(wire_bytes.data() + off);
    off += 4;
  }
  for (float& v : out.T_world_cam.quat_xyzw) {
    v = read_f32_le(wire_bytes.data() + off);
    off += 4;
  }
  for (float& v : out.omega_cam_rdf) {
    v = read_f32_le(wire_bytes.data() + off);
    off += 4;
  }
  for (float& v : out.T_world_body.translation_enu_m) {
    v = read_f32_le(wire_bytes.data() + off);
    off += 4;
  }
  for (float& v : out.T_world_body.quat_xyzw) {
    v = read_f32_le(wire_bytes.data() + off);
    off += 4;
  }
  out.pos_std_m = read_f32_le(wire_bytes.data() + off);
  off += 4;
  out.att_std_rad = read_f32_le(wire_bytes.data() + off);
  off += 4;
  out.crc32 = actual_crc;

  if (!out.is_local_enu_valid()) {
    return std::nullopt;
  }
  return out;
}

std::vector<std::uint8_t> annex_b_escape_rbsp(std::span<const std::uint8_t> rbsp) {
  std::vector<std::uint8_t> out;
  out.reserve(rbsp.size() + 8);
  int zero_run = 0;
  for (const std::uint8_t b : rbsp) {
    if (zero_run == 2 && b <= 0x03u) {
      out.push_back(0x03u);
      zero_run = 0;
    }
    out.push_back(b);
    if (b == 0x00u) {
      ++zero_run;
    } else {
      zero_run = 0;
    }
  }
  return out;
}

std::vector<std::uint8_t> annex_b_unescape_ebsp(std::span<const std::uint8_t> ebsp) {
  std::vector<std::uint8_t> out;
  out.reserve(ebsp.size());
  int zero_run = 0;
  for (std::size_t i = 0; i < ebsp.size(); ++i) {
    const std::uint8_t b = ebsp[i];
    if (zero_run == 2 && b == 0x03u && (i + 1 < ebsp.size()) && ebsp[i + 1] <= 0x03u) {
      zero_run = 0;
      continue;  // Strip emulation-prevention byte
    }
    out.push_back(b);
    if (b == 0x00u) {
      ++zero_run;
    } else {
      zero_run = 0;
    }
  }
  return out;
}

std::optional<std::vector<std::uint8_t>>
pack_h265_prefix_sei_nalu(const FramePoseHeader& header) {
  const auto wire_opt = serialize_frame_pose_wire(header);
  if (!wire_opt.has_value()) {
    return std::nullopt;
  }

  // Build SEI RBSP: payloadType (5) + payloadSize (116) + 116-byte wire payload + 0x80 trailing bits
  std::vector<std::uint8_t> rbsp;
  rbsp.reserve(1 + 1 + kFramePoseWireBytes + 1);
  rbsp.push_back(kSeiPayloadUserDataUnregistered);
  rbsp.push_back(static_cast<std::uint8_t>(kFramePoseWireBytes));
  rbsp.insert(rbsp.end(), wire_opt->begin(), wire_opt->end());
  rbsp.push_back(0x80u);  // rbsp_trailing_bits

  const std::vector<std::uint8_t> ebsp = annex_b_escape_rbsp(rbsp);

  // Annex-B 4-byte start code + 2-byte HEVC NALU header (forbidden=0, type=39, layer=0, tid=1)
  std::vector<std::uint8_t> nalu;
  nalu.reserve(4 + 2 + ebsp.size());
  nalu.insert(nalu.end(), {0x00u, 0x00u, 0x00u, 0x01u});
  nalu.push_back(static_cast<std::uint8_t>(kHevcNalPrefixSeiNut << 1u));
  nalu.push_back(0x01u);
  nalu.insert(nalu.end(), ebsp.begin(), ebsp.end());
  return nalu;
}

std::optional<FramePoseHeader>
extract_pose_sei_from_annex_b_au(std::span<const std::uint8_t> annex_b_au) noexcept {
  std::size_t i = 0;
  const std::size_t n = annex_b_au.size();

  auto find_start_code = [&](std::size_t from) -> std::pair<std::size_t, std::size_t> {
    for (std::size_t p = from; p + 3 <= n; ++p) {
      if (annex_b_au[p] == 0x00u && annex_b_au[p + 1] == 0x00u) {
        if (annex_b_au[p + 2] == 0x01u) {
          return {p, p + 3};
        }
        if (p + 4 <= n && annex_b_au[p + 2] == 0x00u && annex_b_au[p + 3] == 0x01u) {
          return {p, p + 4};
        }
      }
    }
    return {n, n};
  };

  auto [sc_pos, nalu_start] = find_start_code(0);
  while (nalu_start + 2 < n) {
    const auto [next_sc_pos, next_nalu_start] = find_start_code(nalu_start);
    const std::size_t nalu_end = next_sc_pos;
    const std::uint8_t nal_type = static_cast<std::uint8_t>((annex_b_au[nalu_start] >> 1u) & 0x3Fu);

    if (nal_type == kHevcNalPrefixSeiNut && nalu_end > nalu_start + 4) {
      const auto ebsp = annex_b_au.subspan(nalu_start + 2, nalu_end - (nalu_start + 2));
      const std::vector<std::uint8_t> rbsp = annex_b_unescape_ebsp(ebsp);
      if (rbsp.size() >= 2 + kFramePoseWireBytes &&
          rbsp[0] == kSeiPayloadUserDataUnregistered &&
          rbsp[1] == kFramePoseWireBytes) {
        auto parsed = deserialize_frame_pose_wire(
            std::span<const std::uint8_t>(rbsp.data() + 2, kFramePoseWireBytes));
        if (parsed.has_value()) {
          return parsed;
        }
      }
    }
    i = next_sc_pos;
    (void)i;
    sc_pos = next_sc_pos;
    nalu_start = next_nalu_start;
  }
  return std::nullopt;
}

std::uint64_t AuSeqKeyedSeiDemuxer::ingest_access_unit(
    std::span<const std::uint8_t> annex_b_au) {
  const std::uint64_t au_seq = next_au_seq_++;
  if (auto hdr = extract_pose_sei_from_annex_b_au(annex_b_au); hdr.has_value()) {
    if (entries_.size() >= max_in_flight_) {
      entries_.pop_front();
    }
    entries_.emplace_back(au_seq, *hdr);
  }
  return au_seq;
}

std::optional<FramePoseHeader>
AuSeqKeyedSeiDemuxer::take_pose_for_decoded_au(std::uint64_t decoded_au_seq) noexcept {
  // Evict all older entries whose video slices failed to decode on a lossy RF link.
  while (!entries_.empty() && entries_.front().first < decoded_au_seq) {
    entries_.pop_front();
  }
  if (!entries_.empty() && entries_.front().first == decoded_au_seq) {
    FramePoseHeader matched = entries_.front().second;
    entries_.pop_front();
    return matched;
  }
  return std::nullopt;
}

}  // namespace ar_fpv
