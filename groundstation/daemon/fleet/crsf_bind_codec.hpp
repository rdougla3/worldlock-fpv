#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace ar_fpv::gsd {

// TBS Crossfire (CRSF) Protocol Constants for ExpressLRS 3.x Over-The-Air / UART Receiver Binding
namespace crsf {
inline constexpr std::uint8_t kAddrFlightController = 0xC8;
inline constexpr std::uint8_t kAddrRadioTransmitter = 0xEA;
inline constexpr std::uint8_t kAddrCrsfReceiver     = 0xEC;

inline constexpr std::uint8_t kFrameTypeCommand     = 0x32;
inline constexpr std::uint8_t kSubCmdReceiver       = 0x10;
inline constexpr std::uint8_t kSubCmdRxEnterBind    = 0x01;
inline constexpr std::uint8_t kSubCmdRxCancelBind   = 0x00;
inline constexpr std::uint8_t kSubCmdRxModelSelect  = 0x05;
}  // namespace crsf

struct OtaElrsBindPacket {
  int mavlink_sysid = 1;
  int wfb_link_id = 1;
  std::array<std::uint8_t, 9> crsf_wire_bytes{};
};

class CrsfBindCodec {
 public:
  // Polynomial 0xD5 (DVB-S2) used across all standard CRSF frame trailers.
  [[nodiscard]] static std::uint8_t crc8_dvb_s2(std::span<const std::uint8_t> data) noexcept;

  // Polynomial 0xBA used specifically for CRSF_FRAMETYPE_COMMAND (0x32) inner command checks.
  [[nodiscard]] static std::uint8_t crc8_command_ba(std::span<const std::uint8_t> data) noexcept;

  // Builds the exact 9-byte CRSF Direct Command putting an ExpressLRS receiver (RP3 / EP1) into
  // Bind Mode over its 420000-baud FC UART without power-cycling the battery 3 times.
  [[nodiscard]] static std::array<std::uint8_t, 9> encode_rx_enter_bind_frame(
      std::uint8_t origin_addr = crsf::kAddrFlightController) noexcept;

  // Builds a 10-byte CRSF Model-Match ID assignment frame (0..63).
  [[nodiscard]] static std::array<std::uint8_t, 10> encode_rx_model_select_frame(
      std::uint8_t model_id,
      std::uint8_t origin_addr = crsf::kAddrFlightController) noexcept;

  // Verifies both inner 0xBA command CRC and outer 0xD5 frame CRC on a 9-byte RX_BIND frame.
  [[nodiscard]] static bool verify_rx_enter_bind_frame(
      std::span<const std::uint8_t> frame) noexcept;

  // Enforces the mandatory flight-safety interlock: refuses to emit an OTA ELRS bind packet if the
  // target drone is currently ARMED or airborne.
  [[nodiscard]] static std::optional<OtaElrsBindPacket> build_safe_ota_bind_packet(
      int mavlink_sysid,
      int wfb_link_id,
      bool drone_is_armed,
      bool drone_is_airborne,
      std::string* out_error = nullptr);
};

}  // namespace ar_fpv::gsd
