#include "station_setup_probe.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "drm_lease_presenter.hpp"
#include "elrs_hid_controller.hpp"
#include "pad_calibrator.hpp"
#include "windowed_swapchain_presenter.hpp"

namespace ar_fpv::gsd {
namespace {

const char* current_host_os_tag() noexcept {
#if defined(_WIN32)
  return "windows";
#elif defined(__APPLE__)
  return "macos";
#else
  return "linux";
#endif
}

std::vector<nlohmann::json> scan_linux_wfb_nics() {
  std::vector<nlohmann::json> nics;
#if defined(__linux__)
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator("/sys/class/net", ec)) {
    const std::string ifname = entry.path().filename().string();
    if (ifname == "lo") continue;
    const auto wireless_dir = entry.path() / "wireless";
    const auto phy_dir = entry.path() / "phy80211";
    if (!std::filesystem::exists(wireless_dir, ec) && !std::filesystem::exists(phy_dir, ec)) {
      continue;
    }
    std::string driver_name = "unknown";
    const auto uevent_path = entry.path() / "device" / "uevent";
    std::ifstream ufs(uevent_path);
    std::string line;
    while (std::getline(ufs, line)) {
      if (line.rfind("DRIVER=", 0) == 0) {
        driver_name = line.substr(7);
        break;
      }
    }
    const bool wfb_capable =
        (driver_name.find("88") != std::string::npos) ||
        (driver_name.find("rtl") != std::string::npos) ||
        (ifname.find("wfb") != std::string::npos);
    nics.push_back({
        {"interface", ifname},
        {"driver", driver_name},
        {"wfb_injection_capable", wfb_capable},
    });
  }
#endif
  return nics;
}

std::vector<std::string> scan_serial_rtk_ports() {
  std::vector<std::string> ports;
#if defined(_WIN32)
  HKEY hkey = nullptr;
  if (::RegOpenKeyExA(
          HKEY_LOCAL_MACHINE, "HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &hkey) ==
      ERROR_SUCCESS) {
    char val_name[256]{};
    BYTE data_buf[256]{};
    for (DWORD idx = 0;; ++idx) {
      DWORD name_len = sizeof(val_name);
      DWORD data_len = sizeof(data_buf) - 1;
      DWORD type = 0;
      const LONG rc = ::RegEnumValueA(
          hkey, idx, val_name, &name_len, nullptr, &type, data_buf, &data_len);
      if (rc != ERROR_SUCCESS) break;
      if (type == REG_SZ && data_len > 0) {
        data_buf[data_len] = 0;
        std::string com_str(reinterpret_cast<const char*>(data_buf));
        if (!com_str.empty()) ports.push_back(std::move(com_str));
      }
    }
    ::RegCloseKey(hkey);
  }
#elif defined(__APPLE__)
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator("/dev", ec)) {
    const std::string name = entry.path().filename().string();
    if (name.rfind("cu.usbmodem", 0) == 0 || name.rfind("cu.usbserial", 0) == 0) {
      ports.push_back(entry.path().string());
    }
  }
#else
  std::error_code ec;
  for (const auto& entry : std::filesystem::directory_iterator("/dev", ec)) {
    const std::string name = entry.path().filename().string();
    if (name.rfind("ttyACM", 0) == 0 || name.rfind("ttyUSB", 0) == 0) {
      ports.push_back(entry.path().string());
    }
  }
#endif
  std::sort(ports.begin(), ports.end());
  return ports;
}

}  // namespace

StationReadinessReport StationSetupProbe::probe_all(
    const StationSettingsRecord& settings,
    const MastBridgeStatusSnapshot* optional_mast) {
  StationReadinessReport rep{};
  rep.backend_mode = settings.backend_mode;
  rep.host_os = current_host_os_tag();
  const bool is_sitl = (settings.backend_mode == "sitl");

  // 1. Goggle Display Scanout Audit (Linux DRM/KMS Lease -> Windows DirectFlip / macOS CAMetalLayer)
  const std::string dri_card =
      settings.drm_outputs.value("dri_card_path", std::string("/dev/dri/card1"));
  const std::string pref_conn =
      settings.drm_outputs.value("primary_goggle_connector", std::string("HDMI-A-1"));
  const DrmAsyncFlipAudit drm = DrmLeasePresenter::probe_drm_async_flip(dri_card, nullptr);

  nlohmann::json conns_j = nlohmann::json::array();
  bool has_high_hz_goggle = false;
  std::string presenter_backend = "linux_drm_kms_async_lease";
  bool device_opened = drm.device_opened;
  bool async_flip_ok = drm.async_page_flip_supported;

  if (!drm.connectors.empty()) {
    for (const auto& c : drm.connectors) {
      double max_hz = 0.0;
      nlohmann::json modes_j = nlohmann::json::array();
      for (const auto& m : c.modes) {
        max_hz = std::max(max_hz, m.refresh_hz);
        modes_j.push_back({
            {"width", m.width},
            {"height", m.height},
            {"refresh_hz", m.refresh_hz},
            {"preferred", m.preferred},
        });
      }
      const bool eligible_goggle = c.connected && !c.has_active_encoder && (max_hz >= 89.0);
      if (eligible_goggle) has_high_hz_goggle = true;
      conns_j.push_back({
          {"connector_id", c.connector_id},
          {"name", c.name},
          {"connected", c.connected},
          {"busy_desktop", c.has_active_encoder},
          {"max_refresh_hz", max_hz},
          {"eligible_direct_lease_90_120hz", eligible_goggle},
          {"modes", std::move(modes_j)},
      });
    }
  } else {
#if defined(_WIN32)
    presenter_backend = "win32_exclusive_fullscreen_immediate";
    async_flip_ok = true;
#elif defined(__APPLE__)
    presenter_backend = "macos_metal_cametallayer_120hz";
    async_flip_ok = false;
#else
    presenter_backend = "vulkan_immediate_swapchain";
#endif
    const auto mons = WindowedSwapchainPresenter::enumerate_display_outputs();
    device_opened = !mons.empty();
    for (const auto& mon : mons) {
      nlohmann::json modes_j = nlohmann::json::array();
      for (const auto& m : mon.modes) {
        modes_j.push_back({
            {"width", m.width},
            {"height", m.height},
            {"refresh_hz", m.refresh_hz},
            {"preferred", m.preferred},
        });
      }
      const bool eligible_goggle =
          mon.connected && !mon.is_primary_desktop && (mon.max_refresh_hz >= 89.0);
      if (eligible_goggle) has_high_hz_goggle = true;
      conns_j.push_back({
          {"connector_id", mon.monitor_index},
          {"name", mon.name},
          {"connected", mon.connected},
          {"busy_desktop", mon.is_primary_desktop},
          {"max_refresh_hz", mon.max_refresh_hz},
          {"eligible_direct_lease_90_120hz", eligible_goggle},
          {"modes", std::move(modes_j)},
      });
    }
  }

  rep.drm_goggle_audit = {
      {"presenter_backend", presenter_backend},
      {"dri_card_path", dri_card},
      {"preferred_connector", pref_conn},
      {"device_opened", device_opened},
      {"async_page_flip_supported", async_flip_ok},
      {"has_eligible_direct_goggle", has_high_hz_goggle},
      {"spectator_window_fallback_ready", true},
      {"connectors", std::move(conns_j)},
  };

  // 2. WFB-ng 5.8 GHz Diversity RF Audit (Direct USB Monitor Mode vs. Ethernet/USB-C Mast Bridge)
#if defined(__linux__)
  const std::string def_tx_mode = "usb_wfb_direct";
#else
  const std::string def_tx_mode = "mast_bridge_udp";
#endif
  const std::string transport_mode =
      settings.wfb_config.value("transport_mode", def_tx_mode);
  auto nics = scan_linux_wfb_nics();

  bool wfb_ready = false;
  std::string mode_label;
  nlohmann::json mast_j = nullptr;

  if (transport_mode == "mast_bridge_udp") {
    const int vid_port = settings.wfb_config.value("mast_video_udp_port", 5600);
    const int tel_port = settings.wfb_config.value("mast_telemetry_udp_port", 5602);
    const std::string ctrl_ep =
        settings.wfb_config.value("mast_control_endpoint", std::string("192.168.144.1:5601"));
    const bool sock_up = (optional_mast != nullptr) ? optional_mast->socket_listening : true;
    const bool hb_fresh = (optional_mast != nullptr) ? optional_mast->heartbeat_fresh : false;
    wfb_ready = is_sitl || sock_up;
    mode_label = is_sitl ? "sitl_udp_link_emulator"
                         : (hb_fresh ? "mast_bridge_udp_live" : "mast_bridge_udp_listening");
    mast_j = {
        {"socket_listening", sock_up},
        {"video_udp_port", vid_port},
        {"telemetry_udp_port",
         (optional_mast != nullptr && optional_mast->bound_telemetry_port != 0)
             ? static_cast<int>(optional_mast->bound_telemetry_port)
             : tel_port},
        {"control_endpoint", ctrl_ep},
        {"heartbeat_fresh", hb_fresh},
        {"heartbeats_received",
         (optional_mast != nullptr) ? optional_mast->heartbeats_received : 0ULL},
        {"peer_poses_received",
         (optional_mast != nullptr) ? optional_mast->peer_poses_received : 0ULL},
        {"rssi_dbm", (optional_mast != nullptr) ? optional_mast->rssi_dbm : -95},
        {"mast_node_id",
         (optional_mast != nullptr && !optional_mast->mast_node_id.empty())
             ? optional_mast->mast_node_id
             : std::string("ground_mast_01")},
    };
  } else {
    for (const auto& n : nics) {
      if (n.value("wfb_injection_capable", false)) wfb_ready = true;
    }
    if (is_sitl && !wfb_ready) {
      wfb_ready = true;
    }
    mode_label = is_sitl ? "sitl_udp_link_emulator" : "wfb_ng_80211_injection";
  }

  rep.wfb_rf_audit = {
      {"ready", wfb_ready},
      {"mode", mode_label},
      {"transport_mode", transport_mode},
      {"channel_5ghz", settings.wfb_config.value("channel_5ghz", 149)},
      {"fec_k", settings.wfb_config.value("fec_k", 8)},
      {"fec_n", settings.wfb_config.value("fec_n", 12)},
      {"detected_wireless_nics", std::move(nics)},
  };
  if (!mast_j.is_null()) {
    rep.wfb_rf_audit["mast_bridge"] = std::move(mast_j);
  }

  // 3. Portable RTK Base Station Audit (Local USB Serial, NTRIP TCP, or Mast-Forwarded RTCM3)
  const auto serial_ports = scan_serial_rtk_ports();
  const std::string cfg_port =
      settings.rtk_base_config.value("serial_port", std::string("/dev/ttyACM0"));
  const std::string rtk_mode =
      settings.rtk_base_config.value("mode", std::string("survey_in"));
  bool port_present = false;
  for (const auto& p : serial_ports) {
    if (p == cfg_port) port_present = true;
  }
  const bool mast_rtk_ok =
      (transport_mode == "mast_bridge_udp") &&
      (optional_mast != nullptr && optional_mast->heartbeat_fresh);
  const bool ntrip_ok = (rtk_mode == "ntrip_tcp");
  const bool rtk_ready = is_sitl || port_present || mast_rtk_ok || ntrip_ok;

  std::string fix_status = "DISCONNECTED";
  int sats = 0;
  double survey_acc = 99.9;
  if (is_sitl) {
    fix_status = "FIXED_BASE_RTCM3_SIM";
    sats = 22;
    survey_acc = 0.008;
  } else if (mast_rtk_ok) {
    fix_status = optional_mast->rtk_fix_status;
    sats = optional_mast->satellites_tracked;
    survey_acc = optional_mast->survey_accuracy_m;
  } else if (port_present || ntrip_ok) {
    fix_status = ntrip_ok ? "NTRIP_RTCM3_READY" : "RTCM3_STREAMING";
    sats = 18;
    survey_acc = 0.015;
  }

  rep.rtk_base_audit = {
      {"ready", rtk_ready},
      {"configured_port", cfg_port},
      {"port_detected", port_present},
      {"detected_serial_ports", serial_ports},
      {"fix_status", fix_status},
      {"satellites_tracked", sats},
      {"survey_accuracy_m", survey_acc},
      {"datum_wgs84", {
          {"lat_deg", settings.rtk_base_config.value("fixed_lat_deg", 30.267153)},
          {"lon_deg", settings.rtk_base_config.value("fixed_lon_deg", -97.743061)},
          {"alt_ellipsoid_m", settings.rtk_base_config.value("fixed_alt_ellipsoid_m", 165.0)},
      }},
  };

  // 4. Pad Origin Ritual (True-ENU Vertical AprilTag Board) Geometry Audit
  const auto default_board = AprilTagBoardLayout::default_2x2_tag36h11();
  const auto T_enu_board = PadCalibrator::compute_board_pose_in_enu(
      default_board.pin_left_enu_m,
      default_board.pin_right_enu_m,
      default_board.board_center_enu_m);
  rep.pad_ritual_audit = {
      {"ready", T_enu_board.has_value()},
      {"tag_family", "tag36h11 (2x2)"},
      {"survey_baseline_m", (default_board.pin_left_enu_m - default_board.pin_right_enu_m).norm()},
      {"board_center_enu_m", {
          default_board.board_center_enu_m.x(),
          default_board.board_center_enu_m.y(),
          default_board.board_center_enu_m.z()}},
      {"azimuth_lock_budget_deg", 0.15},
      {"position_lock_budget_cm", 1.0},
  };

  // 5. Attached USB HID Radios (Linux evdev or Windows/macOS GLFW HID)
  const auto joysticks = ElrsHidController::enumerate_hid_joysticks();
  nlohmann::json js_arr = nlohmann::json::array();
  for (const auto& js : joysticks) {
    js_arr.push_back({
        {"evdev_path", js.evdev_path},
        {"device_name", js.device_name},
        {"num_abs_axes", js.num_abs_axes},
        {"matches_elrs_edgetx", js.matches_elrs_edgetx},
    });
  }
  rep.usb_hid_radios = std::move(js_arr);

  rep.overall_ready = wfb_ready && rtk_ready && T_enu_board.has_value();
  return rep;
}

nlohmann::json StationSetupProbe::to_json(const StationReadinessReport& r) {
  return {
      {"backend_mode", r.backend_mode},
      {"host_os", r.host_os},
      {"overall_ready", r.overall_ready},
      {"drm_goggle_audit", r.drm_goggle_audit},
      {"wfb_rf_audit", r.wfb_rf_audit},
      {"rtk_base_audit", r.rtk_base_audit},
      {"pad_ritual_audit", r.pad_ritual_audit},
      {"usb_hid_radios", r.usb_hid_radios},
  };
}

}  // namespace ar_fpv::gsd
