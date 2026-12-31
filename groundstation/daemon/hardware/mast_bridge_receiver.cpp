#include "mast_bridge_receiver.hpp"

#include <cstdlib>
#include <cstring>

#include <Eigen/Geometry>

namespace ar_fpv::gsd {
namespace {

bool parse_host_port(
    const std::string& endpoint,
    std::string& out_host,
    std::uint16_t& out_port) {
  const auto colon = endpoint.rfind(':');
  if (colon == std::string::npos || colon == 0 || colon + 1 >= endpoint.size()) {
    return false;
  }
  out_host = endpoint.substr(0, colon);
  const int p = std::atoi(endpoint.substr(colon + 1).c_str());
  if (p <= 0 || p > 65535) return false;
  out_port = static_cast<std::uint16_t>(p);
  return true;
}

Eigen::Vector3d read_vec3(const nlohmann::json& j, const char* key, const Eigen::Vector3d& def) {
  if (!j.contains(key) || !j[key].is_array() || j[key].size() < 3u) return def;
  return Eigen::Vector3d(
      j[key][0].get<double>(), j[key][1].get<double>(), j[key][2].get<double>());
}

Eigen::Quaterniond read_quat_xyzw(const nlohmann::json& j, const char* key) {
  if (!j.contains(key) || !j[key].is_array() || j[key].size() < 4u) {
    return Eigen::Quaterniond::Identity();
  }
  const double x = j[key][0].get<double>();
  const double y = j[key][1].get<double>();
  const double z = j[key][2].get<double>();
  const double w = j[key][3].get<double>();
  Eigen::Quaterniond q(w, x, y, z);
  if (q.squaredNorm() < 1e-12) return Eigen::Quaterniond::Identity();
  q.normalize();
  return q;
}

}  // namespace

MastBridgeUdpReceiver::~MastBridgeUdpReceiver() { close(); }

void MastBridgeUdpReceiver::close() noexcept {
  std::lock_guard<std::mutex> lk(mu_);
  net::close_socket(sock_);
  sock_ = net::kInvalidSocket;
  bound_port_ = 0;
  requested_port_ = 0;
  bound_host_.clear();
  state_.socket_listening = false;
  state_.bound_telemetry_port = 0;
}

bool MastBridgeUdpReceiver::bind_or_rebind(
    const std::string& bind_host,
    std::uint16_t telemetry_udp_port) {
  std::lock_guard<std::mutex> lk(mu_);
  const std::string norm_host = bind_host.empty() ? "0.0.0.0" : bind_host;
  if (sock_ != net::kInvalidSocket &&
      bound_host_ == norm_host &&
      requested_port_ == telemetry_udp_port &&
      telemetry_udp_port != 0) {
    return true;
  }

  net::close_socket(sock_);
  sock_ = net::kInvalidSocket;
  state_.socket_listening = false;
  state_.bound_telemetry_port = 0;

  if (!net::ensure_sockets_initialized()) {
    return false;
  }

  sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (sock_ == net::kInvalidSocket) {
    return false;
  }
  net::disable_udp_connreset(sock_);
  if (!net::set_socket_nonblocking(sock_)) {
    net::close_socket(sock_);
    sock_ = net::kInvalidSocket;
    return false;
  }
  net::set_socket_reuseaddr(sock_);
  net::set_socket_buffer_sizes(sock_, 1024 * 1024, 256 * 1024);

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(telemetry_udp_port);
  if (norm_host == "0.0.0.0") {
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
  } else if (::inet_pton(AF_INET, norm_host.c_str(), &addr.sin_addr) != 1) {
    net::close_socket(sock_);
    sock_ = net::kInvalidSocket;
    return false;
  }

  if (::bind(sock_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
    net::close_socket(sock_);
    sock_ = net::kInvalidSocket;
    return false;
  }

  net::SockLen alen = sizeof(addr);
  if (::getsockname(sock_, reinterpret_cast<sockaddr*>(&addr), &alen) == 0) {
    bound_port_ = ntohs(addr.sin_port);
  } else {
    bound_port_ = telemetry_udp_port;
  }

  bound_host_ = norm_host;
  requested_port_ = telemetry_udp_port;
  state_.socket_listening = true;
  state_.bound_telemetry_port = bound_port_;
  return true;
}

bool MastBridgeUdpReceiver::is_listening() const noexcept {
  std::lock_guard<std::mutex> lk(mu_);
  return sock_ != net::kInvalidSocket && state_.socket_listening;
}

std::uint16_t MastBridgeUdpReceiver::bound_port() const noexcept {
  std::lock_guard<std::mutex> lk(mu_);
  return bound_port_;
}

std::size_t MastBridgeUdpReceiver::poll_and_dispatch(
    std::uint64_t now_steady_us,
    CompositorSessionPool* optional_pool) {
  std::vector<std::pair<std::string, StampedPoseState>> pending_poses;
  std::size_t count = 0;

  {
    std::lock_guard<std::mutex> lk(mu_);
    if (sock_ == net::kInvalidSocket) return 0;

    char buf[4096];
    for (int i = 0; i < 256; ++i) {
      const net::SSize n = net::socket_recvfrom(sock_, buf, sizeof(buf) - 1u);
      if (n <= 0) break;
      buf[n] = '\0';

      auto j = nlohmann::json::parse(buf, buf + n, nullptr, false);
      if (j.is_discarded() || !j.is_object()) continue;

      const std::string msg_type = j.value("type", std::string(""));
      if (msg_type == "mast_status") {
        state_.last_heartbeat_steady_us = now_steady_us;
        state_.heartbeat_fresh = true;
        ++state_.heartbeats_received;
        state_.mast_wfb_ready = j.value("wfb_ready", true);
        state_.channel_5ghz = j.value("channel_5ghz", state_.channel_5ghz);
        state_.rssi_dbm = j.value("rssi_dbm", state_.rssi_dbm);
        state_.fec_recovered_pkts = j.value("fec_recovered", state_.fec_recovered_pkts);
        state_.fec_lost_pkts = j.value("fec_lost", state_.fec_lost_pkts);
        state_.rtk_fix_status = j.value("rtk_fix", std::string("RTCM3_MAST_STREAMING"));
        state_.satellites_tracked = j.value("satellites", state_.satellites_tracked);
        state_.survey_accuracy_m = j.value("survey_acc_m", state_.survey_accuracy_m);
        state_.mast_node_id = j.value("mast_id", std::string("ground_mast_01"));
        ++count;
      } else if (msg_type == "peer_pose_1pps") {
        const std::string drone_id = j.value("drone_id", std::string(""));
        const std::uint64_t t_us = j.value("t_1pps_us", std::uint64_t{0});
        if (drone_id.empty() || t_us == 0) continue;

        StampedPoseState st{};
        st.t_us = t_us;
        const Eigen::Vector3d p_enu = read_vec3(j, "p_enu_m", Eigen::Vector3d::Zero());
        const Eigen::Quaterniond q_body = read_quat_xyzw(j, "q_enu_flu_xyzw");
        st.T_world_body = Sophus::SE3d(q_body, p_enu);
        if (j.contains("q_enu_cam_rdf_xyzw")) {
          const Eigen::Vector3d p_cam = read_vec3(j, "p_cam_enu_m", p_enu);
          st.T_world_cam = Sophus::SE3d(read_quat_xyzw(j, "q_enu_cam_rdf_xyzw"), p_cam);
        } else {
          st.T_world_cam = st.T_world_body;
        }
        st.v_world_enu = read_vec3(j, "v_enu_mps", Eigen::Vector3d::Zero());
        st.omega_cam_rdf = read_vec3(j, "omega_cam_rdf_rad_s", Eigen::Vector3d::Zero());
        st.pos_std_m = j.value("pos_std_m", 0.02f);
        st.att_std_rad = j.value("att_std_rad", 0.004f);

        ++state_.peer_poses_received;
        ++count;
        pending_poses.emplace_back(drone_id, st);
      }
    }
  }

  if (optional_pool != nullptr) {
    for (const auto& [did, st] : pending_poses) {
      optional_pool->broadcast_drone_pose_state(did, st);
    }
  }
  return count;
}

bool MastBridgeUdpReceiver::send_wfb_control_config(
    const std::string& control_endpoint,
    const nlohmann::json& wfb_config) {
  std::string host;
  std::uint16_t port = 0;
  if (!parse_host_port(control_endpoint, host, port)) {
    return false;
  }

  std::lock_guard<std::mutex> lk(mu_);
  if (!net::ensure_sockets_initialized()) return false;

  net::SocketHandle tx = sock_;
  bool temp_sock = false;
  if (tx == net::kInvalidSocket) {
    tx = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (tx == net::kInvalidSocket) return false;
    temp_sock = true;
  }

  sockaddr_in dst{};
  dst.sin_family = AF_INET;
  dst.sin_port = htons(port);
  if (::inet_pton(AF_INET, host.c_str(), &dst.sin_addr) != 1) {
    if (temp_sock) net::close_socket(tx);
    return false;
  }

  const nlohmann::json pkt = {
      {"type", "configure_wfb"},
      {"channel_5ghz", wfb_config.value("channel_5ghz", 149)},
      {"bandwidth_mhz", wfb_config.value("bandwidth_mhz", 20)},
      {"fec_k", wfb_config.value("fec_k", 8)},
      {"fec_n", wfb_config.value("fec_n", 12)},
      {"tx_power_dbm", wfb_config.value("tx_power_dbm", 25)},
  };
  const std::string payload = pkt.dump();
  const net::SSize sent = net::socket_sendto(
      tx,
      payload.data(),
      payload.size(),
      reinterpret_cast<const sockaddr*>(&dst),
      static_cast<net::SockLen>(sizeof(dst)));
  if (temp_sock) net::close_socket(tx);
  if (sent == static_cast<net::SSize>(payload.size())) {
    ++state_.control_packets_sent;
    return true;
  }
  return false;
}

MastBridgeStatusSnapshot MastBridgeUdpReceiver::snapshot_status(
    std::uint64_t now_steady_us,
    std::uint64_t stale_timeout_us) const {
  std::lock_guard<std::mutex> lk(mu_);
  MastBridgeStatusSnapshot out = state_;
  out.heartbeat_fresh =
      (out.last_heartbeat_steady_us > 0) &&
      (now_steady_us >= out.last_heartbeat_steady_us) &&
      ((now_steady_us - out.last_heartbeat_steady_us) <= stale_timeout_us);
  return out;
}

}  // namespace ar_fpv::gsd
