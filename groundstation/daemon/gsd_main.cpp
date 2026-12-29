#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <thread>

#include "ipc/local_api_server.hpp"

namespace {
std::atomic<bool> g_quit{false};
void on_signal(int) noexcept { g_quit.store(true); }
}  // namespace

int main(int argc, char** argv) {
  ar_fpv::gsd::DaemonConfig cfg{};
  const char* home = std::getenv("HOME");
  cfg.data_dir = (home != nullptr)
                     ? (std::filesystem::path(home) / ".local/share/ar_fpv/groundstation").string()
                     : "/tmp/ar_fpv_groundstation";
  cfg.repo_root_hint = AR_FPV_REPO_ROOT_DIR;

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--port" && i + 1 < argc) {
      cfg.port = static_cast<std::uint16_t>(std::atoi(argv[++i]));
    } else if (a == "--host" && i + 1 < argc) {
      cfg.bind_host = argv[++i];
    } else if (a == "--data-dir" && i + 1 < argc) {
      cfg.data_dir = argv[++i];
    } else if (a == "--repo-root" && i + 1 < argc) {
      cfg.repo_root_hint = argv[++i];
    }
  }

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  ar_fpv::gsd::GroundstationDaemon daemon(cfg);
  std::string err;
  if (!daemon.initialize(&err)) {
    std::fprintf(stderr, "[ar_fpv_gsd] Initialization failed: %s\n", err.c_str());
    return 1;
  }
  if (!daemon.start_server(&err)) {
    std::fprintf(stderr, "[ar_fpv_gsd] Failed starting loopback IPC server: %s\n", err.c_str());
    return 1;
  }

  std::printf(
      "[ar_fpv_gsd] WorldLock Groundstation C++20 daemon listening on http://%s:%u (data: %s)\n",
      cfg.bind_host.c_str(),
      daemon.bound_port(),
      cfg.data_dir.c_str());
  std::fflush(stdout);

  while (!g_quit.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  std::printf("[ar_fpv_gsd] Shutting down cleanly...\n");
  daemon.stop_server();
  return 0;
}
