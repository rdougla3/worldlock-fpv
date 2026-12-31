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

std::string resolve_default_data_dir() {
#if defined(_WIN32)
  if (const char* local_app = std::getenv("LOCALAPPDATA")) {
    return (std::filesystem::path(local_app) / "WorldLockFPV" / "groundstation").string();
  }
#elif defined(__APPLE__)
  if (const char* home = std::getenv("HOME")) {
    return (std::filesystem::path(home) / "Library" / "Application Support" /
            "WorldLockFPV" / "groundstation")
        .string();
  }
#endif
  if (const char* home = std::getenv("HOME")) {
    return (std::filesystem::path(home) / ".local/share/ar_fpv/groundstation").string();
  }
  return (std::filesystem::temp_directory_path() / "ar_fpv_groundstation").string();
}
}  // namespace

int main(int argc, char** argv) {
  ar_fpv::gsd::DaemonConfig cfg{};
  cfg.data_dir = resolve_default_data_dir();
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
    } else if (a == "--web-dir" && i + 1 < argc) {
      cfg.static_web_dir = argv[++i];
    } else if (a == "--shutdown-token" && i + 1 < argc) {
      cfg.shutdown_token = argv[++i];
    }
  }

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  ar_fpv::gsd::GroundstationDaemon daemon(cfg);
  daemon.set_shutdown_callback([]() { g_quit.store(true); });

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
      "[ar_fpv_gsd] WorldLock Groundstation C++20 daemon listening on http://%s:%u (data: %s%s)\n",
      cfg.bind_host.c_str(),
      daemon.bound_port(),
      cfg.data_dir.c_str(),
      cfg.static_web_dir.empty() ? "" : (", web: " + cfg.static_web_dir).c_str());
  std::fflush(stdout);

  while (!g_quit.load() && !daemon.shutdown_requested()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  std::printf("[ar_fpv_gsd] Shutting down cleanly...\n");
  std::fflush(stdout);
  daemon.stop_server();
  return 0;
}
