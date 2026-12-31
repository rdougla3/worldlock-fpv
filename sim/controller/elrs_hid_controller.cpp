#include "elrs_hid_controller.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <numbers>

#if defined(__linux__)
#include <fcntl.h>
#include <linux/input.h>
#include <sys/ioctl.h>
#include <unistd.h>
#elif defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#elif defined(__APPLE__)
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <IOKit/hid/IOHIDManager.h>
#include <pthread.h>
#if defined(AR_FPV_HAS_GLFW_HID)
#include <GLFW/glfw3.h>
#endif
#elif defined(AR_FPV_HAS_GLFW_HID)
#include <GLFW/glfw3.h>
#endif

namespace ar_fpv {
namespace {

std::string to_lower_ascii(std::string s) {
  for (char& c : s) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

bool is_elrs_or_edgetx_name(const std::string& name) {
  const std::string low = to_lower_ascii(name);
  for (const char* kw :
       {"edgetx", "opentx", "expresslrs", "elrs", "radiomaster", "tx16s", "boxer", "pocket",
        "zorro", "jumper", "tbs", "tango", "mambo", "betaflight", "joystick", "gamepad"}) {
    if (low.find(kw) != std::string::npos) {
      return true;
    }
  }
  return false;
}

#if defined(__linux__)
bool test_bit(int bit, const unsigned long* array) noexcept {
  constexpr int kBitsPerLong = static_cast<int>(sizeof(unsigned long) * 8u);
  return ((array[bit / kBitsPerLong] >> (bit % kBitsPerLong)) & 1UL) != 0UL;
}

int map_evdev_abs_code_to_channel(std::uint16_t code) noexcept {
  switch (code) {
    case ABS_X:
      return 0;
    case ABS_Y:
      return 1;
    case ABS_Z:
      return 2;
    case ABS_RX:
      return 3;
    case ABS_RY:
      return 4;
    case ABS_RZ:
      return 5;
    case ABS_THROTTLE:
      return 6;
    case ABS_RUDDER:
      return 7;
    default:
      return -1;
  }
}
#endif

}  // namespace

ElrsHidController::ElrsHidController(const ElrsControllerConfig& cfg) : cfg_(cfg) {}

ElrsHidController::~ElrsHidController() {
  close_device();
}

std::vector<DiscoveredHidJoystick> ElrsHidController::enumerate_hid_joysticks() {
  std::vector<DiscoveredHidJoystick> out;
#if defined(__linux__)
  std::error_code ec;
  const std::filesystem::path dev_input("/dev/input");
  if (!std::filesystem::exists(dev_input, ec)) {
    return out;
  }

  for (const auto& entry : std::filesystem::directory_iterator(dev_input, ec)) {
    const std::string fname = entry.path().filename().string();
    if (fname.rfind("event", 0) != 0) {
      continue;
    }
    const int fd = ::open(entry.path().c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      continue;
    }

    unsigned long ev_bits[(EV_MAX + sizeof(unsigned long) * 8) / (sizeof(unsigned long) * 8)]{};
    unsigned long abs_bits[(ABS_MAX + sizeof(unsigned long) * 8) / (sizeof(unsigned long) * 8)]{};
    int abs_cnt = 0;
    if (::ioctl(fd, EVIOCGBIT(0, sizeof(ev_bits)), ev_bits) >= 0 && test_bit(EV_ABS, ev_bits) &&
        ::ioctl(fd, EVIOCGBIT(EV_ABS, sizeof(abs_bits)), abs_bits) >= 0) {
      for (int a = 0; a <= ABS_MISC; ++a) {
        if (test_bit(a, abs_bits)) {
          ++abs_cnt;
        }
      }
    }

    // Require at least 4 analog axes (Roll, Pitch, Throttle, Yaw) to avoid mice/touchpads
    if (abs_cnt >= 4) {
      char name_buf[256]{};
      if (::ioctl(fd, EVIOCGNAME(sizeof(name_buf) - 1), name_buf) < 0) {
        std::snprintf(name_buf, sizeof(name_buf), "Unknown HID Joystick");
      }
      DiscoveredHidJoystick info{};
      info.evdev_path = entry.path().string();
      info.device_name = name_buf;
      info.num_abs_axes = abs_cnt;
      info.matches_elrs_edgetx = is_elrs_or_edgetx_name(info.device_name);
      out.push_back(std::move(info));
    }
    ::close(fd);
  }

  std::sort(out.begin(), out.end(),
            [](const DiscoveredHidJoystick& a, const DiscoveredHidJoystick& b) {
              if (a.matches_elrs_edgetx != b.matches_elrs_edgetx) {
                return a.matches_elrs_edgetx > b.matches_elrs_edgetx;
              }
              return a.evdev_path < b.evdev_path;
            });
#elif defined(_WIN32)
  const UINT num_devs = std::min<UINT>(::joyGetNumDevs(), 16u);
  for (UINT jid = 0; jid < num_devs; ++jid) {
    JOYINFOEX ji{};
    ji.dwSize = sizeof(ji);
    ji.dwFlags = JOY_RETURNALL;
    if (::joyGetPosEx(jid, &ji) != JOYERR_NOERROR) {
      continue;
    }
    JOYCAPSW caps{};
    if (::joyGetDevCapsW(jid, &caps, sizeof(caps)) != JOYERR_NOERROR || caps.wNumAxes < 4) {
      continue;
    }
    std::string dev_name = "USB HID Controller";
    if (caps.szPname[0] != L'\0') {
      const int needed = ::WideCharToMultiByte(CP_UTF8, 0, caps.szPname, -1, nullptr, 0, nullptr, nullptr);
      if (needed > 1) {
        dev_name.assign(static_cast<std::size_t>(needed - 1), '\0');
        ::WideCharToMultiByte(CP_UTF8, 0, caps.szPname, -1, dev_name.data(), needed, nullptr, nullptr);
      }
    }
    DiscoveredHidJoystick info{};
    info.evdev_path = "hid:joy" + std::to_string(jid);
    info.device_name = std::move(dev_name);
    info.num_abs_axes = static_cast<int>(caps.wNumAxes);
    info.matches_elrs_edgetx = is_elrs_or_edgetx_name(info.device_name);
    out.push_back(std::move(info));
  }
  std::sort(out.begin(), out.end(),
            [](const DiscoveredHidJoystick& a, const DiscoveredHidJoystick& b) {
              if (a.matches_elrs_edgetx != b.matches_elrs_edgetx) {
                return a.matches_elrs_edgetx > b.matches_elrs_edgetx;
              }
              return a.evdev_path < b.evdev_path;
            });
#elif defined(__APPLE__)
  // On macOS Cocoa, GLFW's glfwInit()/glfwPollEvents() invoke [NSApp nextEventMatchingMask:...]
  // which throws NSInternalInconsistencyException if called off the main thread (such as from
  // GroundstationDaemon's background tick_thread_ or HTTP worker threads). When off the main
  // thread, enumerate joysticks/gamepads thread-safely via IOKit IOHIDManager without touching AppKit.
  if (pthread_main_np() == 0) {
    IOHIDManagerRef mgr = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    if (mgr != nullptr) {
      auto make_match_dict = [](int usage_page, int usage) -> CFMutableDictionaryRef {
        CFMutableDictionaryRef dict = CFDictionaryCreateMutable(
            kCFAllocatorDefault, 2, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
        if (dict == nullptr) return nullptr;
        CFNumberRef page_num = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &usage_page);
        CFNumberRef usage_num = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &usage);
        if (page_num != nullptr) {
          CFDictionarySetValue(dict, CFSTR(kIOHIDDeviceUsagePageKey), page_num);
          CFRelease(page_num);
        }
        if (usage_num != nullptr) {
          CFDictionarySetValue(dict, CFSTR(kIOHIDDeviceUsageKey), usage_num);
          CFRelease(usage_num);
        }
        return dict;
      };
      // Generic Desktop (0x01): Joystick (0x04), GamePad (0x05), MultiAxisController (0x08)
      CFMutableArrayRef criteria = CFArrayCreateMutable(kCFAllocatorDefault, 3, &kCFTypeArrayCallBacks);
      if (criteria != nullptr) {
        for (int usage : {0x04, 0x05, 0x08}) {
          if (CFMutableDictionaryRef d = make_match_dict(0x01, usage)) {
            CFArrayAppendValue(criteria, d);
            CFRelease(d);
          }
        }
        IOHIDManagerSetDeviceMatchingMultiple(mgr, criteria);
        CFRelease(criteria);
      }
      if (CFSetRef dev_set = IOHIDManagerCopyDevices(mgr)) {
        const CFIndex n = CFSetGetCount(dev_set);
        if (n > 0) {
          std::vector<const void*> vals(static_cast<std::size_t>(n), nullptr);
          CFSetGetValues(dev_set, vals.data());
          int idx = 0;
          for (const void* raw_dev : vals) {
            auto dev = static_cast<IOHIDDeviceRef>(const_cast<void*>(raw_dev));
            if (dev == nullptr) continue;
            std::string prod_name = "USB HID Controller";
            if (CFTypeRef prop = IOHIDDeviceGetProperty(dev, CFSTR(kIOHIDProductKey))) {
              if (CFGetTypeID(prop) == CFStringGetTypeID()) {
                char buf[256]{};
                if (CFStringGetCString(
                        static_cast<CFStringRef>(prop), buf, sizeof(buf), kCFStringEncodingUTF8)) {
                  prod_name = buf;
                }
              }
            }
            DiscoveredHidJoystick info{};
            info.evdev_path = "iokit:joy" + std::to_string(idx++);
            info.device_name = std::move(prod_name);
            info.num_abs_axes = 6;
            info.matches_elrs_edgetx = is_elrs_or_edgetx_name(info.device_name);
            out.push_back(std::move(info));
          }
        }
        CFRelease(dev_set);
      }
      CFRelease(mgr);
    }
    std::sort(out.begin(), out.end(),
              [](const DiscoveredHidJoystick& a, const DiscoveredHidJoystick& b) {
                if (a.matches_elrs_edgetx != b.matches_elrs_edgetx) {
                  return a.matches_elrs_edgetx > b.matches_elrs_edgetx;
                }
                return a.evdev_path < b.evdev_path;
              });
  }
#if defined(AR_FPV_HAS_GLFW_HID)
  else if (glfwInit() == GLFW_TRUE) {
    glfwPollEvents();
    for (int jid = GLFW_JOYSTICK_1; jid <= GLFW_JOYSTICK_LAST; ++jid) {
      if (glfwJoystickPresent(jid) != GLFW_TRUE) continue;
      int axes_cnt = 0;
      (void)glfwGetJoystickAxes(jid, &axes_cnt);
      if (axes_cnt < 4) continue;
      const char* raw_name = glfwGetJoystickName(jid);
      DiscoveredHidJoystick info{};
      info.evdev_path = "hid:joy" + std::to_string(jid);
      info.device_name = (raw_name != nullptr) ? raw_name : "USB HID Controller";
      info.num_abs_axes = axes_cnt;
      info.matches_elrs_edgetx = is_elrs_or_edgetx_name(info.device_name);
      out.push_back(std::move(info));
    }
    std::sort(out.begin(), out.end(),
              [](const DiscoveredHidJoystick& a, const DiscoveredHidJoystick& b) {
                if (a.matches_elrs_edgetx != b.matches_elrs_edgetx) {
                  return a.matches_elrs_edgetx > b.matches_elrs_edgetx;
                }
                return a.evdev_path < b.evdev_path;
              });
  }
#endif
#elif defined(AR_FPV_HAS_GLFW_HID)
  if (glfwInit() == GLFW_TRUE) {
    glfwPollEvents();
    for (int jid = GLFW_JOYSTICK_1; jid <= GLFW_JOYSTICK_LAST; ++jid) {
      if (glfwJoystickPresent(jid) != GLFW_TRUE) continue;
      int axes_cnt = 0;
      (void)glfwGetJoystickAxes(jid, &axes_cnt);
      if (axes_cnt < 4) continue;
      const char* raw_name = glfwGetJoystickName(jid);
      DiscoveredHidJoystick info{};
      info.evdev_path = "hid:joy" + std::to_string(jid);
      info.device_name = (raw_name != nullptr) ? raw_name : "USB HID Controller";
      info.num_abs_axes = axes_cnt;
      info.matches_elrs_edgetx = is_elrs_or_edgetx_name(info.device_name);
      out.push_back(std::move(info));
    }
    std::sort(out.begin(), out.end(),
              [](const DiscoveredHidJoystick& a, const DiscoveredHidJoystick& b) {
                if (a.matches_elrs_edgetx != b.matches_elrs_edgetx) {
                  return a.matches_elrs_edgetx > b.matches_elrs_edgetx;
                }
                return a.evdev_path < b.evdev_path;
              });
  }
#endif
  return out;
}

double ElrsHidController::evaluate_actual_rate_deg_s(
    double stick_norm,
    const AcroRateCurveConfig& curve) noexcept {
  const double clamped = std::clamp(stick_norm, -1.0, +1.0);
  const double sign = (clamped >= 0.0) ? 1.0 : -1.0;
  const double abs_raw = std::abs(clamped);
  const double db = std::clamp(curve.stick_deadband, 0.0, 0.25);
  if (abs_raw <= db) {
    return 0.0;
  }
  const double x = (abs_raw - db) / (1.0 - db);
  const double expo = std::clamp(curve.expo, 0.0, 1.0);
  // Actual Rates formula: linear center_sensitivity blended smoothly with cubic/quintic max_rate
  const double expo_factor = x * (std::pow(x, 5) * expo + x * (1.0 - expo));
  const double max_non_linear = std::max(0.0, curve.max_rate_deg_s - curve.center_sensitivity_deg_s);
  const double rate_deg_s = curve.center_sensitivity_deg_s * x + max_non_linear * expo_factor;
  return sign * rate_deg_s;
}

ElrsStickState ElrsHidController::map_normalized_channels(
    const std::array<double, 8>& ch,
    std::uint64_t t_host_us) const noexcept {
  ElrsStickState st{};
  st.t_host_us = t_host_us;

  double r = 0.0;
  double p = 0.0;
  double t_bi = -1.0;
  double y = 0.0;

  switch (cfg_.channel_map) {
    case ElrsChannelMap::kAETR:
      r = ch[0];
      p = ch[1];
      t_bi = ch[2];
      y = ch[3];
      break;
    case ElrsChannelMap::kTAER:
      t_bi = ch[0];
      r = ch[1];
      p = ch[2];
      y = ch[3];
      break;
    case ElrsChannelMap::kRETA:
      y = ch[0];
      p = ch[1];
      t_bi = ch[2];
      r = ch[3];
      break;
  }

  if (cfg_.invert_roll) r = -r;
  if (cfg_.invert_pitch) p = -p;
  if (cfg_.invert_yaw) y = -y;
  if (cfg_.invert_throttle) t_bi = -t_bi;

  st.roll_norm = std::clamp(r, -1.0, +1.0);
  st.pitch_norm = std::clamp(p, -1.0, +1.0);
  st.throttle_norm = std::clamp(0.5 * (t_bi + 1.0), 0.0, 1.0);
  st.yaw_norm = std::clamp(y, -1.0, +1.0);

  st.armed_switch = (ch[4] > 0.25) || btn_arm_latched_;
  st.mode_switch = (ch[5] > 0.25) ? ElrsFlightMode::kAngleStabilized : ElrsFlightMode::kAcroRate;

  constexpr double kDegToRad = std::numbers::pi / 180.0;
  const double p_deg_s = evaluate_actual_rate_deg_s(st.roll_norm, cfg_.roll_rates);
  const double q_deg_s = evaluate_actual_rate_deg_s(st.pitch_norm, cfg_.pitch_rates);
  const double r_deg_s = evaluate_actual_rate_deg_s(st.yaw_norm, cfg_.yaw_rates);
  st.acro_omega_frd_rad_s =
      Eigen::Vector3d(p_deg_s * kDegToRad, q_deg_s * kDegToRad, r_deg_s * kDegToRad);

  st.mavlink_x = static_cast<std::int16_t>(std::lround(st.pitch_norm * 1000.0));
  st.mavlink_y = static_cast<std::int16_t>(std::lround(st.roll_norm * 1000.0));
  st.mavlink_z = static_cast<std::int16_t>(std::lround(st.throttle_norm * 1000.0));
  st.mavlink_r = static_cast<std::int16_t>(std::lround(st.yaw_norm * 1000.0));
  st.mavlink_buttons = static_cast<std::uint16_t>(
      (st.armed_switch ? 0x0001u : 0x0000u) |
      (st.mode_switch == ElrsFlightMode::kAngleStabilized ? 0x0002u : 0x0000u));
  return st;
}

bool ElrsHidController::open_device(std::string* out_status) {
  close_device();
#if defined(__linux__)
  std::string target_path = cfg_.preferred_evdev_path;
  if (target_path.empty()) {
    const auto devs = enumerate_hid_joysticks();
    if (devs.empty()) {
      if (out_status) {
        *out_status = "No 4+ axis USB HID ExpressLRS/EdgeTX joystick detected under /dev/input/event*";
      }
      return false;
    }
    target_path = devs.front().evdev_path;
  }

  fd_ = ::open(target_path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    if (out_status) {
      *out_status = "Failed to open evdev joystick at " + target_path;
    }
    return false;
  }

  char name_buf[256]{};
  if (::ioctl(fd_, EVIOCGNAME(sizeof(name_buf) - 1), name_buf) < 0) {
    std::snprintf(name_buf, sizeof(name_buf), "USB HID ExpressLRS Controller");
  }
  device_path_ = target_path;
  device_name_ = name_buf;

  const std::array<std::uint16_t, 8> codes = {
      ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ, ABS_THROTTLE, ABS_RUDDER};
  for (std::size_t idx = 0; idx < codes.size(); ++idx) {
    input_absinfo ai{};
    if (::ioctl(fd_, EVIOCGABS(codes[idx]), &ai) >= 0 && ai.maximum > ai.minimum) {
      axis_calib_[idx] = {ai.minimum, ai.maximum, true};
      const double mid = 0.5 * (static_cast<double>(ai.minimum) + static_cast<double>(ai.maximum));
      const double half = 0.5 * (static_cast<double>(ai.maximum) - static_cast<double>(ai.minimum));
      raw_channels_norm_[idx] = std::clamp((static_cast<double>(ai.value) - mid) / half, -1.0, +1.0);
    }
  }

  if (out_status) {
    *out_status = "Opened ExpressLRS/HID controller '" + device_name_ + "' at " + device_path_;
  }
  return true;
#elif defined(_WIN32) || defined(AR_FPV_HAS_GLFW_HID)
  const auto devs = enumerate_hid_joysticks();
  if (devs.empty()) {
    if (out_status) {
      *out_status = "No 4+ axis USB HID ExpressLRS/EdgeTX joystick detected";
    }
    return false;
  }
  const DiscoveredHidJoystick* chosen = &devs.front();
  for (const auto& d : devs) {
    if (!cfg_.preferred_evdev_path.empty() && d.evdev_path == cfg_.preferred_evdev_path) {
      chosen = &d;
      break;
    }
  }
  if (chosen->evdev_path.rfind("hid:joy", 0) == 0) {
    glfw_joy_id_ = std::atoi(chosen->evdev_path.substr(7).c_str());
    device_path_ = chosen->evdev_path;
    device_name_ = chosen->device_name;
    if (out_status) {
      *out_status = "Opened USB HID controller '" + device_name_ + "' (" + device_path_ + ")";
    }
    return true;
  }
  if (out_status) {
    *out_status = "Detected USB HID controller '" + chosen->device_name +
                  "' (" + chosen->evdev_path + "), main-thread polling required";
  }
  return false;
#else
  if (out_status) {
    *out_status = "USB HID joystick driver not enabled in this build";
  }
  return false;
#endif
}

void ElrsHidController::close_device() noexcept {
#if defined(__linux__)
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
#endif
  glfw_joy_id_ = -1;
  device_path_.clear();
  device_name_.clear();
}

ElrsStickState ElrsHidController::poll_latest(std::uint64_t t_host_us) noexcept {
#if defined(__linux__)
  if (fd_ >= 0) {
    input_event ev{};
    while (::read(fd_, &ev, sizeof(ev)) == static_cast<ssize_t>(sizeof(ev))) {
      if (ev.type == EV_ABS) {
        const int ch = map_evdev_abs_code_to_channel(ev.code);
        if (ch >= 0 && ch < 8) {
          const AxisCalib& cal = axis_calib_[static_cast<std::size_t>(ch)];
          const int mn = cal.valid ? cal.min_val : -32768;
          const int mx = cal.valid ? cal.max_val : +32767;
          if (mx > mn) {
            const double mid = 0.5 * (static_cast<double>(mn) + static_cast<double>(mx));
            const double half = 0.5 * (static_cast<double>(mx) - static_cast<double>(mn));
            raw_channels_norm_[static_cast<std::size_t>(ch)] =
                std::clamp((static_cast<double>(ev.value) - mid) / half, -1.0, +1.0);
          }
        }
      } else if (ev.type == EV_KEY && ev.code == BTN_TRIGGER && ev.value == 1) {
        btn_arm_latched_ = !btn_arm_latched_;
      }
    }
  }
#elif defined(_WIN32)
  if (glfw_joy_id_ >= 0) {
    JOYINFOEX ji{};
    ji.dwSize = sizeof(ji);
    ji.dwFlags = JOY_RETURNALL;
    if (::joyGetPosEx(static_cast<UINT>(glfw_joy_id_), &ji) == JOYERR_NOERROR) {
      const std::array<DWORD, 6> raw_axes = {
          ji.dwXpos, ji.dwYpos, ji.dwZpos, ji.dwRpos, ji.dwUpos, ji.dwVpos};
      for (std::size_t i = 0; i < raw_axes.size(); ++i) {
        raw_channels_norm_[i] =
            std::clamp((static_cast<double>(raw_axes[i]) - 32767.5) / 32767.5, -1.0, +1.0);
      }
      if ((ji.dwButtons & 0x1u) != 0u) {
        btn_arm_latched_ = true;
      }
    }
  }
#elif defined(AR_FPV_HAS_GLFW_HID)
#if defined(__APPLE__)
  if (pthread_main_np() != 0 && glfw_joy_id_ >= 0 &&
      glfwJoystickPresent(glfw_joy_id_) == GLFW_TRUE)
#else
  if (glfw_joy_id_ >= 0 && glfwJoystickPresent(glfw_joy_id_) == GLFW_TRUE)
#endif
  {
    glfwPollEvents();
    int axes_cnt = 0;
    const float* axes = glfwGetJoystickAxes(glfw_joy_id_, &axes_cnt);
    if (axes != nullptr) {
      const int n = std::min(axes_cnt, 8);
      for (int i = 0; i < n; ++i) {
        raw_channels_norm_[static_cast<std::size_t>(i)] =
            std::clamp(static_cast<double>(axes[i]), -1.0, +1.0);
      }
    }
  }
#endif
  return map_normalized_channels(raw_channels_norm_, t_host_us);
}

}  // namespace ar_fpv
