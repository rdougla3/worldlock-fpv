#include "crsf_bind_codec.hpp"

namespace ar_fpv::gsd {
namespace {

std::uint8_t compute_crc8(std::span<const std::uint8_t> data, std::uint8_t poly) noexcept {
  std::uint8_t crc = 0;
  for (std::uint8_t b : data) {
    crc ^= b;
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x80u) != 0u) {
        crc = static_cast<std::uint8_t>((crc << 1u) ^ poly);
      } else {
        crc = static_cast<std::uint8_t>(crc << 1u);
      }
    }
  }
  return crc;
}

}  // namespace

std::uint8_t CrsfBindCodec::crc8_dvb_s2(std::span<const std::uint8_t> data) noexcept {
  return compute_crc8(data, 0xD5u);
}

std::uint8_t CrsfBindCodec::crc8_command_ba(std::span<const std::uint8_t> data) noexcept {
  return compute_crc8(data, 0xBAu);
}

std::array<std::uint8_t, 9> CrsfBindCodec::encode_rx_enter_bind_frame(
    std::uint8_t origin_addr) noexcept {
  // CRSF frame layout:
  // [0] sync/dest_addr = 0xEC (CRSF Receiver)
  // [1] frame_length   = 0x07 (type + ext_dest + ext_orig + subcmd + action + crc_ba + crc_d5)
  // [2] type           = 0x32 (CRSF_FRAMETYPE_COMMAND)
  // [3] ext_dest       = 0xEC (Receiver)
  // [4] ext_orig       = origin_addr (0xC8 Flight Controller or 0xEA Handset/GS)
  // [5] subcmd         = 0x10 (CRSF_COMMAND_SUBCMD_RX)
  // [6] action         = 0x01 (CRSF_COMMAND_SUBCMD_RX_BIND)
  // [7] cmd_crc8_ba    = CRC8(0xBA) over bytes [2..6]
  // [8] frame_crc8_d5  = CRC8(0xD5) over bytes [2..7]
  std::array<std::uint8_t, 9> f{
      crsf::kAddrCrsfReceiver,
      0x07u,
      crsf::kFrameTypeCommand,
      crsf::kAddrCrsfReceiver,
      origin_addr,
      crsf::kSubCmdReceiver,
      crsf::kSubCmdRxEnterBind,
      0x00u,
      0x00u,
  };
  f[7] = crc8_command_ba(std::span<const std::uint8_t>(f.data() + 2, 5));
  f[8] = crc8_dvb_s2(std::span<const std::uint8_t>(f.data() + 2, 6));
  return f;
}

std::array<std::uint8_t, 10> CrsfBindCodec::encode_rx_model_select_frame(
    std::uint8_t model_id,
    std::uint8_t origin_addr) noexcept {
  std::array<std::uint8_t, 10> f{
      crsf::kAddrCrsfReceiver,
      0x08u,
      crsf::kFrameTypeCommand,
      crsf::kAddrCrsfReceiver,
      origin_addr,
      crsf::kSubCmdReceiver,
      crsf::kSubCmdRxModelSelect,
      static_cast<std::uint8_t>(model_id & 0x3Fu),
      0x00u,
      0x00u,
  };
  f[8] = crc8_command_ba(std::span<const std::uint8_t>(f.data() + 2, 6));
  f[9] = crc8_dvb_s2(std::span<const std::uint8_t>(f.data() + 2, 7));
  return f;
}

bool CrsfBindCodec::verify_rx_enter_bind_frame(std::span<const std::uint8_t> frame) noexcept {
  if (frame.size() != 9u) return false;
  if (frame[0] != crsf::kAddrCrsfReceiver || frame[1] != 0x07u ||
      frame[2] != crsf::kFrameTypeCommand || frame[3] != crsf::kAddrCrsfReceiver ||
      frame[5] != crsf::kSubCmdReceiver || frame[6] != crsf::kSubCmdRxEnterBind) {
    return false;
  }
  const std::uint8_t expected_ba = crc8_command_ba(frame.subspan(2, 5));
  const std::uint8_t expected_d5 = crc8_dvb_s2(frame.subspan(2, 6));
  return (frame[7] == expected_ba) && (frame[8] == expected_d5);
}

std::optional<OtaElrsBindPacket> CrsfBindCodec::build_safe_ota_bind_packet(
    int mavlink_sysid,
    int wfb_link_id,
    bool drone_is_armed,
    bool drone_is_airborne,
    std::string* out_error) {
  if (drone_is_armed || drone_is_airborne) {
    if (out_error != nullptr) {
      *out_error =
          "SAFETY INTERLOCK: Refusing to put ExpressLRS receiver into Bind Mode while drone is "
          "ARMED or airborne.";
    }
    return std::nullopt;
  }
  OtaElrsBindPacket pkt{};
  pkt.mavlink_sysid = mavlink_sysid;
  pkt.wfb_link_id = wfb_link_id;
  pkt.crsf_wire_bytes = encode_rx_enter_bind_frame(crsf::kAddrFlightController);
  return pkt;
}

}  // namespace ar_fpv::gsd
