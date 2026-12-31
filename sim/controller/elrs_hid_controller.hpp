#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace ar_fpv {

enum class ElrsChannelMap : std::uint8_t {
  kAETR = 0,  // Standard EdgeTX / ExpressLRS default: Ch1=Roll, Ch2=Pitch, Ch3=Throttle, Ch4=Yaw
  kTAER = 1,  // Ch1=Throttle, Ch2=Roll, Ch3=Pitch, Ch4=Yaw
  kRETA = 2,  // Ch1=Yaw, Ch2=Pitch, Ch3=Throttle, Ch4=Roll
};

enum class ElrsFlightMode : std::uint8_t {
  kAcroRate = 0,
  kAngleStabilized = 1,
};

// Actual Rates curve parameters (standard FPV 5" freestyle/racing tuning)
struct AcroRateCurveConfig {
  double center_sensitivity_deg_s = 180.0;
  double max_rate_deg_s = 520.0;
  double expo = 0.35;
  double stick_deadband = 0.015;
};

struct ElrsControllerConfig {
  std::string preferred_evdev_path;  // Empty = auto-discover EdgeTX/Radiomaster/ExpressLRS USB HID
  ElrsChannelMap channel_map = ElrsChannelMap::kAETR;
  AcroRateCurveConfig roll_rates{180.0, 540.0, 0.35, 0.015};
  AcroRateCurveConfig pitch_rates{180.0, 540.0, 0.35, 0.015};
  AcroRateCurveConfig yaw_rates{160.0, 420.0, 0.25, 0.020};
  bool invert_pitch = false;
  bool invert_roll = false;
  bool invert_yaw = false;
  bool invert_throttle = false;
};

struct ElrsStickState {
  std::uint64_t t_host_us = 0;
  double roll_norm = 0.0;      // [-1.0, +1.0], +right roll
  double pitch_norm = 0.0;     // [-1.0, +1.0], +nose up / forward per MAVLink convention
  double throttle_norm = 0.0;  // [ 0.0, +1.0]
  double yaw_norm = 0.0;       // [-1.0, +1.0], +clockwise/right yaw
  bool armed_switch = false;   // AUX1 (CH5 > 1600 us)
  ElrsFlightMode mode_switch = ElrsFlightMode::kAcroRate;  // AUX2 (CH6)

  // Mapped body FRD angular rate setpoint [p, q, r] (rad/s) for PX4 Acro / SET_ATTITUDE_TARGET
  Eigen::Vector3d acro_omega_frd_rad_s = Eigen::Vector3d::Zero();

  // MAVLink MANUAL_CONTROL integer fields (x, y, r in [-1000, 1000], z in [0, 1000])
  std::int16_t mavlink_x = 0;
  std::int16_t mavlink_y = 0;
  std::int16_t mavlink_z = 0;
  std::int16_t mavlink_r = 0;
  std::uint16_t mavlink_buttons = 0;
};

struct DiscoveredHidJoystick {
  std::string evdev_path;
  std::string device_name;
  int num_abs_axes = 0;
  bool matches_elrs_edgetx = false;
};

// Linux evdev USB HID ExpressLRS Radio Controller Driver (EdgeTX / OpenTX / Radiomaster / Jumper).
class ElrsHidController {
 public:
  explicit ElrsHidController(const ElrsControllerConfig& cfg = ElrsControllerConfig{});
  ~ElrsHidController();

  ElrsHidController(const ElrsHidController&) = delete;
  ElrsHidController& operator=(const ElrsHidController&) = delete;

  // Scans /dev/input/event* for USB HID multi-axis joysticks & EdgeTX/ExpressLRS radios.
  [[nodiscard]] static std::vector<DiscoveredHidJoystick> enumerate_hid_joysticks();

  // Pure stateless Actual-Rates FPV curve evaluator (stick in [-1, +1] -> deg/s).
  [[nodiscard]] static double evaluate_actual_rate_deg_s(
      double stick_norm,
      const AcroRateCurveConfig& curve) noexcept;

  // Maps raw normalized 6-channel array (ch[0..3] in [-1, +1], ch[4..5] in [-1, +1]) to ElrsStickState.
  [[nodiscard]] ElrsStickState map_normalized_channels(
      const std::array<double, 8>& raw_channels_norm,
      std::uint64_t t_host_us) const noexcept;

  // Opens preferred or auto-discovered ExpressLRS USB HID device in non-blocking O_RDONLY | O_NONBLOCK mode.
  bool open_device(std::string* out_status = nullptr);
  void close_device() noexcept;

  [[nodiscard]] bool is_open() const noexcept { return fd_ >= 0 || glfw_joy_id_ >= 0; }
  [[nodiscard]] const std::string& active_device_name() const noexcept { return device_name_; }
  [[nodiscard]] const std::string& active_device_path() const noexcept { return device_path_; }

  // Drains all pending non-blocking HID events and returns latest stick state.
  [[nodiscard]] ElrsStickState poll_latest(std::uint64_t t_host_us) noexcept;

 private:
  struct AxisCalib {
    int min_val = -32768;
    int max_val = +32767;
    bool valid = false;
  };

  ElrsControllerConfig cfg_{};
  int fd_ = -1;
  int glfw_joy_id_ = -1;
  std::string device_path_;
  std::string device_name_;
  std::array<AxisCalib, 16> axis_calib_{};
  std::array<double, 8> raw_channels_norm_{0.0, 0.0, -1.0, 0.0, -1.0, -1.0, -1.0, -1.0};
  bool btn_arm_latched_ = false;
};

}  // namespace ar_fpv
