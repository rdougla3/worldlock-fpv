#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "../compositor/compositor_session_pool.hpp"
#include "../db/groundstation_store.hpp"
#include "../fleet/fleet_and_pilot_manager.hpp"
#include "../hardware/station_setup_probe.hpp"
#include "../mapping/scan_orchestrator.hpp"
#include "../mapping/tile_cache_service.hpp"
#include "../race/race_timing_engine.hpp"

namespace ar_fpv::gsd {

struct DaemonConfig {
  std::string bind_host = "127.0.0.1";
  std::uint16_t port = 8765;
  std::string data_dir;
  std::string repo_root_hint;
  std::string static_web_dir;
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

  [[nodiscard]] std::uint16_t bound_port() const noexcept { return bound_port_; }
  [[nodiscard]] GroundstationStore& store() noexcept { return store_; }
  [[nodiscard]] FleetAndPilotManager& fleet() noexcept { return fleet_; }
  [[nodiscard]] ScanOrchestrator& scanner() noexcept { return scanner_; }
  [[nodiscard]] RaceTimingEngine& race_engine() noexcept { return race_; }
  [[nodiscard]] CompositorSessionPool& compositor_pool() noexcept { return comp_pool_; }
  [[nodiscard]] TileCacheService& tile_cache() noexcept { return tiles_; }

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
      const std::string& body_str);

  void broadcast_ws_event(const std::string& topic, const nlohmann::json& payload);

 private:
  void accept_loop();
  void handle_client_socket(int client_fd);
  void sim_and_telemetry_loop();

  DaemonConfig cfg_;
  GroundstationStore store_;
  TileCacheService tiles_;
  FleetAndPilotManager fleet_;
  ScanOrchestrator scanner_;
  RaceTimingEngine race_;
  CompositorSessionPool comp_pool_;

  std::atomic<bool> running_{false};
  int listen_fd_ = -1;
  std::uint16_t bound_port_ = 0;
  std::thread accept_thread_;
  std::thread tick_thread_;

  mutable std::mutex ws_mu_;
  std::vector<int> ws_clients_;
};

}  // namespace ar_fpv::gsd
