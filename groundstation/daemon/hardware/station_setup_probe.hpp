#pragma once

#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "../db/groundstation_store.hpp"
#include "mast_bridge_receiver.hpp"

namespace ar_fpv::gsd {

struct StationReadinessReport {
  std::string backend_mode = "sitl";
  std::string host_os = "linux";
  bool overall_ready = true;
  nlohmann::json drm_goggle_audit;
  nlohmann::json wfb_rf_audit;
  nlohmann::json rtk_base_audit;
  nlohmann::json pad_ritual_audit;
  nlohmann::json usb_hid_radios;
};

class StationSetupProbe {
 public:
  [[nodiscard]] static StationReadinessReport probe_all(
      const StationSettingsRecord& settings,
      const MastBridgeStatusSnapshot* optional_mast = nullptr);
  [[nodiscard]] static nlohmann::json to_json(const StationReadinessReport& r);
};

}  // namespace ar_fpv::gsd
