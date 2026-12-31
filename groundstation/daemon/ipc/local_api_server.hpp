#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>

#include "../compositor/compositor_session_pool.hpp"
#include "../db/groundstation_store.hpp"
#include "../fleet/fleet_and_pilot_manager.hpp"
#include "../hardware/mast_bridge_receiver.hpp"
#include "../hardware/station_setup_probe.hpp"
#include "../mapping/scan_orchestrator.hpp"
#include "../mapping/tile_cache_service.hpp"
#include "../race/race_timing_engine.hpp"
#include "ar_fpv/platform_sockets.hpp"

namespace ar_fpv::gsd {

struct DaemonConfig {
  std::string bind_host = "127.0.0.1";
  std::uint16_t port = 8765;
  std::string data_dir;
  std::string repo_root_hint;
  std::string static_web_dir;
  std::string shutdown_token;
};

// Complete Groundstation Application Orchestrator + Loopback HTTP/1.1 & RFC 6455 WebSocket Server.
class GroundstationDaemon {
 public:
  explicit GroundstationDaemon(DaemonConfig cfg);
  ~GroundstationDaemon();

  GroundstationDaemon(const GroundstationDaemon&) = delete;
  GroundstationDaemon& operator=(const GroundstationDaemon&) = delete;

  bool initialize(std::string* out_error = nullptr);
  bool start_server(std::string* out_error = nullptr);
  void stop_server() noexcept;

  void set_shutdown_callback(std::function<void()> cb);
  [[nodiscard]] bool shutdown_requested() const noexcept { return shutdown_requested_.load(); }

  [[nodiscard]] std::uint16_t bound_port() const noexcept { return bound_port_; }
  [[nodiscard]] GroundstationStore& store() noexcept { return store_; }
  [[nodiscard]] FleetAndPilotManager& fleet() noexcept { return fleet_; }
  [[nodiscard]] ScanOrchestrator& scanner() noexcept { return scanner_; }
  [[nodiscard]] RaceTimingEngine& race_engine() noexcept { return race_; }
  [[nodiscard]] CompositorSessionPool& compositor_pool() noexcept { return comp_pool_; }
  [[nodiscard]] TileCacheService& tile_cache() noexcept { return tiles_; }
  [[nodiscard]] MastBridgeUdpReceiver& mast_bridge() noexcept { return mast_bridge_; }

  // Direct in-process JSON API dispatcher (also callable from unit tests without sockets!)
  struct HttpResponse {
    int status_code = 200;
    std::string content_type = "application/json; charset=utf-8";
    std::vector<std::uint8_t> body;

    static HttpResponse json(int code, const nlohmann::json& j);
    static HttpResponse error(int code, const std::string& message);
  };

  [[nodiscard]] HttpResponse handle_http_request(
      const std::string& method,
      const std::string& target_path,
      const std::string& body_str,
      const std::unordered_map<std::string, std::string>& req_headers = {},
      bool is_loopback_peer = true);

  void broadcast_ws_event(const std::string& topic, const nlohmann::json& payload);

 private:
  void sync_mast_bridge_binding(const StationSettingsRecord& settings, bool send_ctrl);
  [[nodiscard]] HttpResponse try_serve_static_web_asset(const std::string& path_only) const;
  void accept_loop();
  void handle_client_socket(net::SocketHandle client_fd, bool is_loopback_peer);
  void sim_and_telemetry_loop();

  DaemonConfig cfg_;
  GroundstationStore store_;
  TileCacheService tiles_;
  FleetAndPilotManager fleet_;
  ScanOrchestrator scanner_;
  RaceTimingEngine race_;
  CompositorSessionPool comp_pool_;
  MastBridgeUdpReceiver mast_bridge_;

  std::atomic<bool> running_{false};
  std::atomic<bool> shutdown_requested_{false};
  std::function<void()> on_shutdown_cb_;
  net::SocketHandle listen_fd_ = net::kInvalidSocket;
  std::uint16_t bound_port_ = 0;
  std::thread accept_thread_;
  std::thread tick_thread_;

  mutable std::mutex ws_mu_;
  std::vector<net::SocketHandle> ws_clients_;
};

}  // namespace ar_fpv::gsd
