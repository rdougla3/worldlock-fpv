#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include <nlohmann/json.hpp>

#include "../compositor/compositor_session_pool.hpp"
#include "ar_fpv/platform_sockets.hpp"

namespace ar_fpv::gsd {

struct MastBridgeStatusSnapshot {
  bool socket_listening = false;
  std::uint16_t bound_telemetry_port = 0;
  bool heartbeat_fresh = false;
  std::uint64_t last_heartbeat_steady_us = 0;
  std::uint64_t heartbeats_received = 0;
  std::uint64_t peer_poses_received = 0;
  std::uint64_t control_packets_sent = 0;

  bool mast_wfb_ready = false;
  int channel_5ghz = 149;
  int rssi_dbm = -95;
  std::uint64_t fec_recovered_pkts = 0;
  std::uint64_t fec_lost_pkts = 0;
  std::string rtk_fix_status = "WAITING_MAST_HEARTBEAT";
  int satellites_tracked = 0;
  double survey_accuracy_m = 99.9;
  std::string mast_node_id;
};

// Barrier A — Cross-Platform Ethernet / USB-C Ground-Mast Bridge Telemetry & Control Link:
// - Eliminates direct host USB Wi-Fi 802.11 monitor-mode driver dependencies on Windows & macOS
//   (and long 5.8 GHz SMA coax loss on Linux) by receiving `100 Hz` `1PPS`-synchronized peer poses
//   and `1 Hz` mast RF/RTK status heartbeats over standard UDP sockets (`:5602` default) while
//   forwarding UNII-3 channel / FEC reconfiguration datagrams to the mast SBC (`:5601` default).
class MastBridgeUdpReceiver {
 public:
  MastBridgeUdpReceiver() = default;
  ~MastBridgeUdpReceiver();

  MastBridgeUdpReceiver(const MastBridgeUdpReceiver&) = delete;
  MastBridgeUdpReceiver& operator=(const MastBridgeUdpReceiver&) = delete;

  bool bind_or_rebind(const std::string& bind_host, std::uint16_t telemetry_udp_port);
  void close() noexcept;

  [[nodiscard]] bool is_listening() const noexcept;
  [[nodiscard]] std::uint16_t bound_port() const noexcept;

  // Non-blocking drain of pending mast heartbeat & 1PPS peer pose datagrams.
  // Returns total valid packets processed.
  std::size_t poll_and_dispatch(
      std::uint64_t now_steady_us,
      CompositorSessionPool* optional_pool = nullptr);

  // Sends JSON WFB channel / FEC configuration datagram to `host:port` (e.g. "192.168.144.1:5601").
  bool send_wfb_control_config(
      const std::string& control_endpoint,
      const nlohmann::json& wfb_config);

  [[nodiscard]] MastBridgeStatusSnapshot snapshot_status(
      std::uint64_t now_steady_us,
      std::uint64_t stale_timeout_us = 2500000ULL) const;

 private:
  mutable std::mutex mu_;
  net::SocketHandle sock_ = net::kInvalidSocket;
  std::string bound_host_;
  std::uint16_t requested_port_ = 0;
  std::uint16_t bound_port_ = 0;
  MastBridgeStatusSnapshot state_{};
};

}  // namespace ar_fpv::gsd
