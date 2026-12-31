#include "windowed_swapchain_presenter.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string_view>
#include <vector>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#if defined(AR_FPV_HAS_VULKAN) && !defined(VK_USE_PLATFORM_WIN32_KHR)
#define VK_USE_PLATFORM_WIN32_KHR
#endif
#include <windows.h>
#elif defined(__APPLE__)
#include <CoreFoundation/CoreFoundation.h>
#include <CoreGraphics/CoreGraphics.h>
#endif

#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
#define GLFW_INCLUDE_VULKAN
#include <GLFW/glfw3.h>
#if defined(_WIN32)
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>
#endif
#endif

namespace ar_fpv {
namespace {

constexpr std::uint32_t kHudBaseWidth = 88u;
constexpr std::uint32_t kHudBaseHeight = 22u;
constexpr std::uint32_t kHudBaseMargin = 10u;

// Returns horizontal corner inset (in base 1x pixels) for a rounded HUD pill row y in [0, 22).
constexpr std::uint32_t pill_row_inset_base(std::uint32_t base_y) noexcept {
  if (base_y == 0u || base_y + 1u == kHudBaseHeight) {
    return 2u;
  }
  if (base_y == 1u || base_y + 2u == kHudBaseHeight) {
    return 1u;
  }
  return 0u;
}

struct Glyph7x12 {
  std::uint8_t width = 7u;
  std::array<std::uint8_t, 12> rows{};
};

// Crisp 7x12 bold (2 px stroke) tabular HUD font for '0'..'9', '.', '-', ' ', 'F', 'P', 'S'.
constexpr Glyph7x12 lookup_hud_glyph(char c) noexcept {
  switch (c) {
    case '0':
      return {7u, {0b0111110, 0b1111111, 0b1100011, 0b1100011, 0b1100011, 0b1100011,
                   0b1100011, 0b1100011, 0b1100011, 0b1100011, 0b1111111, 0b0111110}};
    case '1':
      return {7u, {0b0011100, 0b0111100, 0b1101100, 0b0001100, 0b0001100, 0b0001100,
                   0b0001100, 0b0001100, 0b0001100, 0b0001100, 0b0111111, 0b0111111}};
    case '2':
      return {7u, {0b0111110, 0b1111111, 0b1100011, 0b0000011, 0b0000111, 0b0001110,
                   0b0011100, 0b0111000, 0b1110000, 0b1100000, 0b1111111, 0b1111111}};
    case '3':
      return {7u, {0b0111110, 0b1111111, 0b1100011, 0b0000011, 0b0011110, 0b0011110,
                   0b0000011, 0b0000011, 0b0000011, 0b1100011, 0b1111111, 0b0111110}};
    case '4':
      return {7u, {0b0001110, 0b0011110, 0b0110110, 0b1100110, 0b1100110, 0b1100110,
                   0b1111111, 0b1111111, 0b0000110, 0b0000110, 0b0000110, 0b0000110}};
    case '5':
      return {7u, {0b1111111, 0b1111111, 0b1100000, 0b1100000, 0b1111110, 0b1111111,
                   0b0000011, 0b0000011, 0b0000011, 0b1100011, 0b1111111, 0b0111110}};
    case '6':
      return {7u, {0b0111110, 0b1111111, 0b1100000, 0b1100000, 0b1111110, 0b1111111,
                   0b1100011, 0b1100011, 0b1100011, 0b1100011, 0b1111111, 0b0111110}};
    case '7':
      return {7u, {0b1111111, 0b1111111, 0b0000011, 0b0000111, 0b0000110, 0b0001100,
                   0b0001100, 0b0011000, 0b0011000, 0b0011000, 0b0011000, 0b0011000}};
    case '8':
      return {7u, {0b0111110, 0b1111111, 0b1100011, 0b1100011, 0b0111110, 0b0111110,
                   0b1100011, 0b1100011, 0b1100011, 0b1100011, 0b1111111, 0b0111110}};
    case '9':
      return {7u, {0b0111110, 0b1111111, 0b1100011, 0b1100011, 0b1100011, 0b1111111,
                   0b0111111, 0b0000011, 0b0000011, 0b0000011, 0b1111111, 0b0111110}};
    case 'F':
      return {7u, {0b1111111, 0b1111111, 0b1100000, 0b1100000, 0b1100000, 0b1111110,
                   0b1111110, 0b1100000, 0b1100000, 0b1100000, 0b1100000, 0b1100000}};
    case 'P':
      return {7u, {0b1111110, 0b1111111, 0b1100011, 0b1100011, 0b1100011, 0b1111111,
                   0b1111110, 0b1100000, 0b1100000, 0b1100000, 0b1100000, 0b1100000}};
    case 'S':
      return {7u, {0b0111110, 0b1111111, 0b1100011, 0b1100000, 0b1111100, 0b0111110,
                   0b0001111, 0b0000011, 0b0000011, 0b1100011, 0b1111111, 0b0111110}};
    case '-':
      return {7u, {0, 0, 0, 0, 0, 0b0111110, 0b0111110, 0, 0, 0, 0, 0}};
    case '.':
      return {2u, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0b11, 0b11}};
    case ' ':
    default:
      return {4u, {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  }
}

#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
std::uint32_t find_vk_memory_type(
    VkPhysicalDevice phys,
    std::uint32_t type_bits,
    VkMemoryPropertyFlags required_props,
    bool* out_found) {
  VkPhysicalDeviceMemoryProperties mp{};
  vkGetPhysicalDeviceMemoryProperties(phys, &mp);
  for (std::uint32_t i = 0; i < mp.memoryTypeCount; ++i) {
    if (((type_bits & (1u << i)) != 0u) &&
        ((mp.memoryTypes[i].propertyFlags & required_props) == required_props)) {
      *out_found = true;
      return i;
    }
  }
  *out_found = false;
  return 0u;
}
#endif

}  // namespace

void WindowedSwapchainPresenter::rasterize_fps_badge_rgba8(
    double fps,
    bool has_sample,
    std::uint32_t scale,
    std::vector<std::uint8_t>& out_rgba8,
    std::uint32_t* out_width,
    std::uint32_t* out_height) {
  const std::uint32_t s = std::max(1u, scale);
  const std::uint32_t w = kHudBaseWidth * s;
  const std::uint32_t h = kHudBaseHeight * s;
  if (out_width != nullptr) *out_width = w;
  if (out_height != nullptr) *out_height = h;

  out_rgba8.assign(static_cast<std::size_t>(w) * h * 4u, 0u);

  const auto is_inside_base = [](int bx, int by) noexcept -> bool {
    if (bx < 0 || by < 0 ||
        bx >= static_cast<int>(kHudBaseWidth) || by >= static_cast<int>(kHudBaseHeight)) {
      return false;
    }
    const int inset = static_cast<int>(pill_row_inset_base(static_cast<std::uint32_t>(by)));
    return bx >= inset && bx < static_cast<int>(kHudBaseWidth) - inset;
  };

  auto put_base_px = [&](std::uint32_t bx, std::uint32_t by,
                         std::uint8_t r, std::uint8_t g, std::uint8_t b, std::uint8_t a = 255u) {
    if (bx >= kHudBaseWidth || by >= kHudBaseHeight) return;
    for (std::uint32_t dy = 0; dy < s; ++dy) {
      const std::size_t row_off = static_cast<std::size_t>(by * s + dy) * w;
      for (std::uint32_t dx = 0; dx < s; ++dx) {
        std::uint8_t* px = &out_rgba8[(row_off + (bx * s + dx)) * 4u];
        px[0] = r;
        px[1] = g;
        px[2] = b;
        px[3] = a;
      }
    }
  };

  // 1. Dark slate HUD pill fill (#0E131B) + 1x continuous rounded border (#2E3D52)
  for (std::uint32_t by = 0; by < kHudBaseHeight; ++by) {
    for (std::uint32_t bx = 0; bx < kHudBaseWidth; ++bx) {
      const int ibx = static_cast<int>(bx);
      const int iby = static_cast<int>(by);
      if (!is_inside_base(ibx, iby)) {
        continue;
      }
      const bool is_border =
          !is_inside_base(ibx - 1, iby) || !is_inside_base(ibx + 1, iby) ||
          !is_inside_base(ibx, iby - 1) || !is_inside_base(ibx, iby + 1);
      if (is_border) {
        put_base_px(bx, by, 46u, 61u, 82u, 255u);
      } else {
        put_base_px(bx, by, 14u, 19u, 27u, 255u);
      }
    }
  }

  // 2. Status indicator dot (4x4 rounded circle at base x=[6..9], y=[9..12])
  std::uint8_t dot_r = 100u, dot_g = 116u, dot_b = 139u;  // Slate before first sample
  if (has_sample) {
    if (fps >= 90.0) {
      dot_r = 52u;
      dot_g = 211u;
      dot_b = 153u;  // Emerald (#34D399)
    } else if (fps >= 45.0) {
      dot_r = 251u;
      dot_g = 191u;
      dot_b = 36u;   // Amber (#FBBF24)
    } else {
      dot_r = 248u;
      dot_g = 113u;
      dot_b = 113u;  // Coral (#F87171)
    }
  }
  for (std::uint32_t dy = 0; dy < 4u; ++dy) {
    for (std::uint32_t dx = 0; dx < 4u; ++dx) {
      const bool corner = (dx == 0u || dx == 3u) && (dy == 0u || dy == 3u);
      if (!corner) {
        put_base_px(6u + dx, 9u + dy, dot_r, dot_g, dot_b, 255u);
      }
    }
  }

  // 3. Format fixed-width tabular readout (e.g. "120.0 FPS" or " --.- FPS")
  char label[16]{};
  if (has_sample && std::isfinite(fps) && fps >= 0.0) {
    const double clamped = std::min(999.9, fps);
    std::snprintf(label, sizeof(label), "%5.1f FPS", clamped);
  } else {
    std::snprintf(label, sizeof(label), " --.- FPS");
  }

  const auto draw_string_pass = [&](bool shadow_pass) {
    std::uint32_t cursor_x = 15u;
    constexpr std::uint32_t kTextTopY = 5u;
    bool in_unit_suffix = false;
    for (std::size_t idx = 0; label[idx] != '\0'; ++idx) {
      const char ch = label[idx];
      if (ch == 'F') {
        in_unit_suffix = true;
      }
      const Glyph7x12 g = lookup_hud_glyph(ch);
      if (ch != ' ') {
        for (std::uint32_t gy = 0; gy < 12u; ++gy) {
          const std::uint8_t row_bits = g.rows[gy];
          for (std::uint32_t gx = 0; gx < g.width; ++gx) {
            const std::uint8_t bit = static_cast<std::uint8_t>(1u << (g.width - 1u - gx));
            if ((row_bits & bit) != 0u) {
              if (shadow_pass) {
                put_base_px(cursor_x + gx + 1u, kTextTopY + gy + 1u, 4u, 6u, 10u, 255u);
              } else if (in_unit_suffix) {
                put_base_px(cursor_x + gx, kTextTopY + gy, 148u, 163u, 184u, 255u);  // #94A3B8
              } else {
                put_base_px(cursor_x + gx, kTextTopY + gy, 241u, 245u, 249u, 255u);  // #F1F5F9
              }
            }
          }
        }
      }
      const std::uint32_t gap = (ch == ' ' || label[idx + 1] == '\0' || label[idx + 1] == ' ')
                                    ? 0u
                                    : 2u;
      cursor_x += g.width + gap;
    }
  };

  draw_string_pass(true);   // 1x drop-shadow for crisp contrast
  draw_string_pass(false);  // Foreground digits + unit suffix
}

struct WindowedSwapchainPresenter::Impl {
  std::uint64_t presented_frames = 0;
  bool window_active = false;
  bool exclusive_fullscreen_acquired = false;
  bool show_fps_overlay = true;
  double displayed_fps = 0.0;
  bool has_fps_sample = false;
  std::string present_mode_str = "HEADLESS";

  std::chrono::steady_clock::time_point last_present_tp{};
  std::chrono::steady_clock::time_point last_hud_refresh_tp{};
  std::uint64_t frames_since_hud_refresh = 0;

#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
  VulkanMultiviewPipeline* pipeline = nullptr;
  GLFWwindow* window = nullptr;
  VkInstance inst = VK_NULL_HANDLE;
  VkPhysicalDevice phys = VK_NULL_HANDLE;
  VkDevice dev = VK_NULL_HANDLE;
  VkQueue queue = VK_NULL_HANDLE;
  std::uint32_t qf_gfx = 0;

  VkSurfaceKHR surface = VK_NULL_HANDLE;
  VkSwapchainKHR swapchain = VK_NULL_HANDLE;
  VkExtent2D extent{};
  VkFormat swap_format = VK_FORMAT_B8G8R8A8_UNORM;
  std::vector<VkImage> swap_images;

  VkCommandPool cmd_pool = VK_NULL_HANDLE;
  VkCommandBuffer cmd = VK_NULL_HANDLE;
  VkSemaphore sem_img_avail = VK_NULL_HANDLE;
  VkSemaphore sem_blit_done = VK_NULL_HANDLE;
  VkFence fence_in_flight = VK_NULL_HANDLE;

  // Compact GPU FPS HUD overlay resources (blitted only onto swapchain images, never offscreen GT)
  bool hud_ready = false;
  bool hud_image_initialized = false;
  bool hud_dirty = false;
  std::uint32_t hud_scale = 1u;
  std::uint32_t hud_width = 0u;
  std::uint32_t hud_height = 0u;
  VkBuffer hud_staging_buf = VK_NULL_HANDLE;
  VkDeviceMemory hud_staging_mem = VK_NULL_HANDLE;
  void* hud_staging_mapped = nullptr;
  VkImage hud_image = VK_NULL_HANDLE;
  VkDeviceMemory hud_image_mem = VK_NULL_HANDLE;
  std::vector<std::uint8_t> hud_scratch_rgba8;
  char last_hud_label[16]{};
#endif

  ~Impl() {
#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
    if (window_active && dev != VK_NULL_HANDLE) {
      if (pipeline) pipeline->lock_queue();
      vkDeviceWaitIdle(dev);
      if (pipeline) pipeline->unlock_queue();

      if (hud_image) vkDestroyImage(dev, hud_image, nullptr);
      if (hud_image_mem) vkFreeMemory(dev, hud_image_mem, nullptr);
      if (hud_staging_mapped && hud_staging_mem) vkUnmapMemory(dev, hud_staging_mem);
      if (hud_staging_buf) vkDestroyBuffer(dev, hud_staging_buf, nullptr);
      if (hud_staging_mem) vkFreeMemory(dev, hud_staging_mem, nullptr);

      if (fence_in_flight) vkDestroyFence(dev, fence_in_flight, nullptr);
      if (sem_blit_done) vkDestroySemaphore(dev, sem_blit_done, nullptr);
      if (sem_img_avail) vkDestroySemaphore(dev, sem_img_avail, nullptr);
      if (cmd_pool) vkDestroyCommandPool(dev, cmd_pool, nullptr);
      if (swapchain) {
#if defined(_WIN32) && defined(VK_EXT_full_screen_exclusive)
        if (exclusive_fullscreen_acquired) {
          auto pfn_rel = reinterpret_cast<PFN_vkReleaseFullScreenExclusiveModeEXT>(
              vkGetDeviceProcAddr(dev, "vkReleaseFullScreenExclusiveModeEXT"));
          if (pfn_rel) {
            (void)pfn_rel(dev, swapchain);
          }
          exclusive_fullscreen_acquired = false;
        }
#endif
        vkDestroySwapchainKHR(dev, swapchain, nullptr);
      }
    }
    if (surface != VK_NULL_HANDLE && inst != VK_NULL_HANDLE) {
      vkDestroySurfaceKHR(inst, surface, nullptr);
    }
    if (window != nullptr) {
      glfwDestroyWindow(window);
      glfwTerminate();
    }
#endif
  }

#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
  bool init_fps_hud_resources() {
    hud_scale = (extent.height >= 960u) ? 2u : 1u;
    hud_width = kHudBaseWidth * hud_scale;
    hud_height = kHudBaseHeight * hud_scale;
    const VkDeviceSize byte_sz = static_cast<VkDeviceSize>(hud_width) * hud_height * 4u;

    VkBufferCreateInfo bci{};
    bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bci.size = byte_sz;
    bci.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateBuffer(dev, &bci, nullptr, &hud_staging_buf) != VK_SUCCESS) {
      return false;
    }

    VkMemoryRequirements bmreq{};
    vkGetBufferMemoryRequirements(dev, hud_staging_buf, &bmreq);
    bool mem_ok = false;
    VkMemoryAllocateInfo bmai{};
    bmai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    bmai.allocationSize = bmreq.size;
    bmai.memoryTypeIndex = find_vk_memory_type(
        phys, bmreq.memoryTypeBits,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
        &mem_ok);
    if (!mem_ok || vkAllocateMemory(dev, &bmai, nullptr, &hud_staging_mem) != VK_SUCCESS ||
        vkBindBufferMemory(dev, hud_staging_buf, hud_staging_mem, 0) != VK_SUCCESS ||
        vkMapMemory(dev, hud_staging_mem, 0, byte_sz, 0, &hud_staging_mapped) != VK_SUCCESS) {
      return false;
    }

    VkImageCreateInfo ici{};
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = VK_FORMAT_R8G8B8A8_UNORM;
    ici.extent = {hud_width, hud_height, 1u};
    ici.mipLevels = 1u;
    ici.arrayLayers = 1u;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (vkCreateImage(dev, &ici, nullptr, &hud_image) != VK_SUCCESS) {
      return false;
    }

    VkMemoryRequirements imreq{};
    vkGetImageMemoryRequirements(dev, hud_image, &imreq);
    VkMemoryAllocateInfo imai{};
    imai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    imai.allocationSize = imreq.size;
    imai.memoryTypeIndex = find_vk_memory_type(
        phys, imreq.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, &mem_ok);
    if (!mem_ok || vkAllocateMemory(dev, &imai, nullptr, &hud_image_mem) != VK_SUCCESS ||
        vkBindImageMemory(dev, hud_image, hud_image_mem, 0) != VK_SUCCESS) {
      return false;
    }

    WindowedSwapchainPresenter::rasterize_fps_badge_rgba8(
        0.0, false, hud_scale, hud_scratch_rgba8);
    std::memcpy(hud_staging_mapped, hud_scratch_rgba8.data(), hud_scratch_rgba8.size());
    std::snprintf(last_hud_label, sizeof(last_hud_label), " --.- FPS");
    hud_dirty = true;
    hud_ready = true;
    return true;
  }

  void update_fps_hud_if_due() {
    const auto now = std::chrono::steady_clock::now();
    if (last_present_tp.time_since_epoch().count() == 0) {
      last_present_tp = now;
      last_hud_refresh_tp = now;
      return;
    }
    last_present_tp = now;
    ++frames_since_hud_refresh;

    const double dt_refresh_s =
        std::chrono::duration<double>(now - last_hud_refresh_tp).count();
    const bool quick_boot_ready =
        !has_fps_sample && frames_since_hud_refresh >= 2u && dt_refresh_s >= 0.015;
    const bool periodic_ready = dt_refresh_s >= 0.25 && frames_since_hud_refresh >= 1u;
    if (!quick_boot_ready && !periodic_ready) {
      return;
    }

    const double win_fps = static_cast<double>(frames_since_hud_refresh) / dt_refresh_s;
    displayed_fps = has_fps_sample ? (0.30 * displayed_fps + 0.70 * win_fps) : win_fps;
    has_fps_sample = true;
    last_hud_refresh_tp = now;
    frames_since_hud_refresh = 0;

    if (!show_fps_overlay || !hud_ready || hud_staging_mapped == nullptr) {
      return;
    }
    char next_label[16]{};
    std::snprintf(next_label, sizeof(next_label), "%5.1f FPS", std::min(999.9, displayed_fps));
    if (std::strcmp(next_label, last_hud_label) == 0) {
      return;
    }
    std::snprintf(last_hud_label, sizeof(last_hud_label), "%s", next_label);
    WindowedSwapchainPresenter::rasterize_fps_badge_rgba8(
        displayed_fps, true, hud_scale, hud_scratch_rgba8);
    std::memcpy(hud_staging_mapped, hud_scratch_rgba8.data(), hud_scratch_rgba8.size());
    hud_dirty = true;
  }
#endif
};

WindowedSwapchainPresenter::WindowedSwapchainPresenter() : impl_(std::make_unique<Impl>()) {}
WindowedSwapchainPresenter::~WindowedSwapchainPresenter() = default;

std::uint64_t WindowedSwapchainPresenter::presented_frames() const noexcept {
  return impl_->presented_frames;
}

std::vector<DisplayOutputDescriptor> WindowedSwapchainPresenter::enumerate_display_outputs() {
  std::vector<DisplayOutputDescriptor> out;
#if defined(_WIN32)
  auto wide_to_utf8 = [](const wchar_t* ws) -> std::string {
    if (ws == nullptr || ws[0] == L'\0') return {};
    const int needed = ::WideCharToMultiByte(CP_UTF8, 0, ws, -1, nullptr, 0, nullptr, nullptr);
    if (needed <= 1) return {};
    std::string s(static_cast<std::size_t>(needed - 1), '\0');
    ::WideCharToMultiByte(CP_UTF8, 0, ws, -1, s.data(), needed, nullptr, nullptr);
    return s;
  };

  std::uint32_t active_idx = 0;
  for (DWORD dev_idx = 0; dev_idx < 16; ++dev_idx) {
    DISPLAY_DEVICEW dd{};
    dd.cb = sizeof(dd);
    if (!::EnumDisplayDevicesW(nullptr, dev_idx, &dd, 0)) {
      break;
    }
    if ((dd.StateFlags & DISPLAY_DEVICE_ACTIVE) == 0) {
      continue;
    }
    DisplayOutputDescriptor desc{};
    desc.monitor_index = active_idx++;
    const std::string dev_name = wide_to_utf8(dd.DeviceName);
    const std::string dev_str = wide_to_utf8(dd.DeviceString);
    desc.name = "DISP-" + std::to_string(desc.monitor_index) +
                (dev_str.empty() ? (dev_name.empty() ? "" : (":" + dev_name)) : (":" + dev_str));
    desc.connected = true;
    desc.is_primary_desktop = ((dd.StateFlags & DISPLAY_DEVICE_PRIMARY_DEVICE) != 0);

    DEVMODEW cur_dm{};
    cur_dm.dmSize = sizeof(cur_dm);
    const bool have_cur =
        (::EnumDisplaySettingsW(dd.DeviceName, ENUM_CURRENT_SETTINGS, &cur_dm) != FALSE);

    for (DWORD mode_idx = 0; mode_idx < 512; ++mode_idx) {
      DEVMODEW dm{};
      dm.dmSize = sizeof(dm);
      if (!::EnumDisplaySettingsW(dd.DeviceName, mode_idx, &dm)) {
        break;
      }
      if (dm.dmPelsWidth == 0 || dm.dmPelsHeight == 0) {
        continue;
      }
      const double hz = (dm.dmDisplayFrequency > 1) ? static_cast<double>(dm.dmDisplayFrequency) : 60.0;
      const auto w = static_cast<std::uint32_t>(dm.dmPelsWidth);
      const auto h = static_cast<std::uint32_t>(dm.dmPelsHeight);
      const bool dup = std::any_of(desc.modes.begin(), desc.modes.end(), [&](const auto& m) {
        return m.width == w && m.height == h && std::abs(m.refresh_hz - hz) < 0.5;
      });
      if (dup) {
        continue;
      }
      desc.max_refresh_hz = std::max(desc.max_refresh_hz, hz);
      const bool pref = have_cur &&
                        dm.dmPelsWidth == cur_dm.dmPelsWidth &&
                        dm.dmPelsHeight == cur_dm.dmPelsHeight &&
                        dm.dmDisplayFrequency == cur_dm.dmDisplayFrequency;
      desc.modes.push_back({w, h, hz, pref});
    }
    out.push_back(std::move(desc));
  }
#elif defined(__APPLE__)
  // Thread-safe CoreGraphics display enumeration (safe on background HTTP / daemon threads
  // without touching AppKit NSApplication main-thread event queues).
  CGDirectDisplayID displays[16]{};
  std::uint32_t disp_cnt = 0;
  if (CGGetActiveDisplayList(16, displays, &disp_cnt) == kCGErrorSuccess && disp_cnt > 0) {
    const CGDirectDisplayID main_id = CGMainDisplayID();
    for (std::uint32_t i = 0; i < disp_cnt; ++i) {
      const CGDirectDisplayID did = displays[i];
      DisplayOutputDescriptor desc{};
      desc.monitor_index = i;
      desc.name = "DISP-" + std::to_string(i) + (CGDisplayIsBuiltin(did) ? ":BuiltIn" : ":External");
      desc.connected = true;
      desc.is_primary_desktop = (did == main_id);

      CGDisplayModeRef cur_mode = CGDisplayCopyDisplayMode(did);
      const std::uint32_t cur_w = cur_mode ? static_cast<std::uint32_t>(CGDisplayModeGetWidth(cur_mode))
                                           : static_cast<std::uint32_t>(CGDisplayPixelsWide(did));
      const std::uint32_t cur_h = cur_mode ? static_cast<std::uint32_t>(CGDisplayModeGetHeight(cur_mode))
                                           : static_cast<std::uint32_t>(CGDisplayPixelsHigh(did));
      double cur_hz = cur_mode ? CGDisplayModeGetRefreshRate(cur_mode) : 60.0;
      if (cur_hz <= 1.0) cur_hz = 60.0;

      CFArrayRef all_modes = CGDisplayCopyAllDisplayModes(did, nullptr);
      if (all_modes != nullptr) {
        const CFIndex n_modes = CFArrayGetCount(all_modes);
        for (CFIndex k = 0; k < n_modes; ++k) {
          auto mode = static_cast<CGDisplayModeRef>(
              const_cast<void*>(CFArrayGetValueAtIndex(all_modes, k)));
          if (mode == nullptr) continue;
          const auto w = static_cast<std::uint32_t>(CGDisplayModeGetWidth(mode));
          const auto h = static_cast<std::uint32_t>(CGDisplayModeGetHeight(mode));
          if (w == 0 || h == 0) continue;
          double hz = CGDisplayModeGetRefreshRate(mode);
          if (hz <= 1.0) hz = 60.0;
          const bool dup = std::any_of(desc.modes.begin(), desc.modes.end(), [&](const auto& m) {
            return m.width == w && m.height == h && std::abs(m.refresh_hz - hz) < 0.5;
          });
          if (dup) continue;
          desc.max_refresh_hz = std::max(desc.max_refresh_hz, hz);
          const bool pref = (w == cur_w && h == cur_h && std::abs(hz - cur_hz) < 0.5);
          desc.modes.push_back({w, h, hz, pref});
        }
        CFRelease(all_modes);
      }
      if (desc.modes.empty() && cur_w > 0 && cur_h > 0) {
        desc.max_refresh_hz = cur_hz;
        desc.modes.push_back({cur_w, cur_h, cur_hz, true});
      }
      if (cur_mode != nullptr) {
        CGDisplayModeRelease(cur_mode);
      }
      out.push_back(std::move(desc));
    }
  }
#elif defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
  if (glfwInit() != GLFW_TRUE) {
    return out;
  }
  int mon_cnt = 0;
  GLFWmonitor** mons = glfwGetMonitors(&mon_cnt);
  GLFWmonitor* primary = glfwGetPrimaryMonitor();
  for (int i = 0; i < mon_cnt && mons != nullptr; ++i) {
    GLFWmonitor* m = mons[i];
    if (m == nullptr) continue;
    DisplayOutputDescriptor desc{};
    desc.monitor_index = static_cast<std::uint32_t>(i);
    const char* mname = glfwGetMonitorName(m);
    desc.name = (mname != nullptr && mname[0] != '\0')
                    ? (std::string("DISP-") + std::to_string(i) + ":" + mname)
                    : (std::string("DISP-") + std::to_string(i));
    desc.connected = true;
    desc.is_primary_desktop = (m == primary);

    const GLFWvidmode* cur_mode = glfwGetVideoMode(m);
    int mode_cnt = 0;
    const GLFWvidmode* vmodes = glfwGetVideoModes(m, &mode_cnt);
    for (int k = 0; k < mode_cnt && vmodes != nullptr; ++k) {
      const double hz = static_cast<double>(vmodes[k].refreshRate);
      desc.max_refresh_hz = std::max(desc.max_refresh_hz, hz);
      const bool pref = (cur_mode != nullptr &&
                         vmodes[k].width == cur_mode->width &&
                         vmodes[k].height == cur_mode->height &&
                         vmodes[k].refreshRate == cur_mode->refreshRate);
      desc.modes.push_back({
          static_cast<std::uint32_t>(vmodes[k].width),
          static_cast<std::uint32_t>(vmodes[k].height),
          hz,
          pref,
      });
    }
    out.push_back(std::move(desc));
  }
#endif
  return out;
}

bool WindowedSwapchainPresenter::exclusive_fullscreen_active() const noexcept {
  return impl_->exclusive_fullscreen_acquired;
}

std::string WindowedSwapchainPresenter::active_present_mode_name() const {
  return impl_->present_mode_str;
}

void WindowedSwapchainPresenter::set_fps_overlay_enabled(bool enabled) noexcept {
  impl_->show_fps_overlay = enabled;
}

bool WindowedSwapchainPresenter::fps_overlay_enabled() const noexcept {
  return impl_->show_fps_overlay;
}

double WindowedSwapchainPresenter::current_fps() const noexcept {
  return impl_->displayed_fps;
}

bool WindowedSwapchainPresenter::window_should_close() const noexcept {
#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
  if (impl_->window_active && impl_->window != nullptr) {
    return glfwWindowShouldClose(impl_->window) != 0;
  }
#endif
  return false;
}

bool WindowedSwapchainPresenter::initialize_window(
    VulkanMultiviewPipeline& shared_pipeline,
    std::uint32_t width,
    std::uint32_t height,
    const char* window_title) {
  return initialize_window(shared_pipeline, width, height, window_title, WindowPresenterOptions{});
}

bool WindowedSwapchainPresenter::initialize_window(
    VulkanMultiviewPipeline& shared_pipeline,
    std::uint32_t width,
    std::uint32_t height,
    const char* window_title,
    const WindowPresenterOptions& opts) {
#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
  const SharedVulkanVideoDevice shared = shared_pipeline.shared_video_device();
  if (!shared.has_swapchain || shared.vk_device == 0 || shared.qf_graphics < 0) {
    return false;
  }
  if (!glfwInit()) {
    return false;
  }
  glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
  glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);

  GLFWmonitor* target_mon = nullptr;
  int mon_x = 0;
  int mon_y = 0;
  bool place_borderless_on_mon = false;
  if (opts.target_monitor_index >= 0) {
    int mon_cnt = 0;
    GLFWmonitor** mons = glfwGetMonitors(&mon_cnt);
    GLFWmonitor* primary = glfwGetPrimaryMonitor();
    if (mons != nullptr && opts.target_monitor_index < mon_cnt) {
      GLFWmonitor* cand = mons[opts.target_monitor_index];
      // Protect primary desktop monitor when engaging exclusive fullscreen goggle mode
      if (!opts.exclusive_fullscreen_goggle || cand != primary || mon_cnt == 1) {
        target_mon = cand;
        if (const GLFWvidmode* vm = glfwGetVideoMode(target_mon)) {
          width = static_cast<std::uint32_t>(vm->width);
          height = static_cast<std::uint32_t>(vm->height);
          glfwWindowHint(GLFW_REFRESH_RATE, static_cast<int>(opts.target_refresh_hz));
        }
        glfwGetMonitorPos(target_mon, &mon_x, &mon_y);
      }
    }
  }

#if defined(_WIN32)
  // On Win32 with VK_EXT_full_screen_exclusive (APPLICATION_CONTROLLED), create a borderless
  // monitor-sized popup positioned directly over the goggle HMONITOR so Vulkan controls acquisition.
  if (target_mon != nullptr && opts.exclusive_fullscreen_goggle && shared.has_full_screen_exclusive) {
    glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
    glfwWindowHint(GLFW_AUTO_ICONIFY, GLFW_FALSE);
    place_borderless_on_mon = true;
    target_mon = nullptr;
  }
#endif

  impl_->window = glfwCreateWindow(
      static_cast<int>(width), static_cast<int>(height), window_title, target_mon, nullptr);
  if (!impl_->window) {
    glfwTerminate();
    return false;
  }
  if (place_borderless_on_mon) {
    glfwSetWindowPos(impl_->window, mon_x, mon_y);
  }

  impl_->pipeline = &shared_pipeline;
  impl_->inst = reinterpret_cast<VkInstance>(shared.vk_instance);
  impl_->phys = reinterpret_cast<VkPhysicalDevice>(shared.vk_physical_device);
  impl_->dev = reinterpret_cast<VkDevice>(shared.vk_device);
  impl_->queue = reinterpret_cast<VkQueue>(shared.vk_graphics_queue);
  impl_->qf_gfx = static_cast<std::uint32_t>(shared.qf_graphics);

  if (glfwCreateWindowSurface(impl_->inst, impl_->window, nullptr, &impl_->surface) != VK_SUCCESS) {
    return false;
  }

  VkBool32 present_supported = VK_FALSE;
  vkGetPhysicalDeviceSurfaceSupportKHR(impl_->phys, impl_->qf_gfx, impl_->surface, &present_supported);
  if (!present_supported) {
    return false;
  }

  VkSurfaceCapabilitiesKHR caps{};
  vkGetPhysicalDeviceSurfaceCapabilitiesKHR(impl_->phys, impl_->surface, &caps);

  std::uint32_t fmt_cnt = 0;
  vkGetPhysicalDeviceSurfaceFormatsKHR(impl_->phys, impl_->surface, &fmt_cnt, nullptr);
  std::vector<VkSurfaceFormatKHR> fmts(fmt_cnt);
  vkGetPhysicalDeviceSurfaceFormatsKHR(impl_->phys, impl_->surface, &fmt_cnt, fmts.data());
  if (fmts.empty()) {
    return false;
  }
  VkSurfaceFormatKHR chosen_fmt = fmts[0];
  for (const auto& f : fmts) {
    if ((f.format == VK_FORMAT_B8G8R8A8_UNORM || f.format == VK_FORMAT_R8G8B8A8_UNORM) &&
        f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
      chosen_fmt = f;
      break;
    }
  }
  impl_->swap_format = chosen_fmt.format;

  // Prefer tear-tolerant VK_PRESENT_MODE_IMMEDIATE_KHR for minimum SITL display latency
  std::uint32_t pm_cnt = 0;
  vkGetPhysicalDeviceSurfacePresentModesKHR(impl_->phys, impl_->surface, &pm_cnt, nullptr);
  std::vector<VkPresentModeKHR> pms(pm_cnt);
  vkGetPhysicalDeviceSurfacePresentModesKHR(impl_->phys, impl_->surface, &pm_cnt, pms.data());

  VkPresentModeKHR chosen_pm = VK_PRESENT_MODE_FIFO_KHR;
  impl_->present_mode_str = "VK_PRESENT_MODE_FIFO_KHR";
  if (std::find(pms.begin(), pms.end(), VK_PRESENT_MODE_IMMEDIATE_KHR) != pms.end()) {
    chosen_pm = VK_PRESENT_MODE_IMMEDIATE_KHR;
    impl_->present_mode_str = "VK_PRESENT_MODE_IMMEDIATE_KHR";
  } else if (std::find(pms.begin(), pms.end(), VK_PRESENT_MODE_MAILBOX_KHR) != pms.end()) {
    chosen_pm = VK_PRESENT_MODE_MAILBOX_KHR;
    impl_->present_mode_str = "VK_PRESENT_MODE_MAILBOX_KHR";
  }

  impl_->extent = {
      std::clamp(width, caps.minImageExtent.width, caps.maxImageExtent.width),
      std::clamp(height, caps.minImageExtent.height, caps.maxImageExtent.height)};

  std::uint32_t img_cnt = std::max(2u, caps.minImageCount);
  if (caps.maxImageCount > 0 && img_cnt > caps.maxImageCount) {
    img_cnt = caps.maxImageCount;
  }

  VkSwapchainCreateInfoKHR scci{};
  scci.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
  scci.surface = impl_->surface;
  scci.minImageCount = img_cnt;
  scci.imageFormat = chosen_fmt.format;
  scci.imageColorSpace = chosen_fmt.colorSpace;
  scci.imageExtent = impl_->extent;
  scci.imageArrayLayers = 1;
  scci.imageUsage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
  scci.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
  scci.preTransform = caps.currentTransform;
  scci.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
  scci.presentMode = chosen_pm;
  scci.clipped = VK_TRUE;

#if defined(_WIN32) && defined(VK_EXT_full_screen_exclusive)
  VkSurfaceFullScreenExclusiveWin32InfoEXT fse_win32{};
  VkSurfaceFullScreenExclusiveInfoEXT fse_info{};
  const bool want_win32_fse =
      opts.exclusive_fullscreen_goggle && shared.has_full_screen_exclusive;
  if (want_win32_fse) {
    HWND hwnd = glfwGetWin32Window(impl_->window);
    fse_win32.sType = VK_STRUCTURE_TYPE_SURFACE_FULL_SCREEN_EXCLUSIVE_WIN32_INFO_EXT;
    fse_win32.hmonitor = ::MonitorFromWindow(hwnd, MONITOR_DEFAULTTONEAREST);
    fse_info.sType = VK_STRUCTURE_TYPE_SURFACE_FULL_SCREEN_EXCLUSIVE_INFO_EXT;
    fse_info.pNext = &fse_win32;
    fse_info.fullScreenExclusive = VK_FULL_SCREEN_EXCLUSIVE_APPLICATION_CONTROLLED_EXT;
    scci.pNext = &fse_info;
  }
#endif

  if (vkCreateSwapchainKHR(impl_->dev, &scci, nullptr, &impl_->swapchain) != VK_SUCCESS) {
    scci.pNext = nullptr;
    if (vkCreateSwapchainKHR(impl_->dev, &scci, nullptr, &impl_->swapchain) != VK_SUCCESS) {
      return false;
    }
  }

#if defined(_WIN32) && defined(VK_EXT_full_screen_exclusive)
  if (scci.pNext != nullptr) {
    auto pfn_acq = reinterpret_cast<PFN_vkAcquireFullScreenExclusiveModeEXT>(
        vkGetDeviceProcAddr(impl_->dev, "vkAcquireFullScreenExclusiveModeEXT"));
    if (pfn_acq && pfn_acq(impl_->dev, impl_->swapchain) == VK_SUCCESS) {
      impl_->exclusive_fullscreen_acquired = true;
      impl_->present_mode_str += "+WIN32_DIRECTFLIP";
    }
  }
#endif

  std::uint32_t sc_cnt = 0;
  vkGetSwapchainImagesKHR(impl_->dev, impl_->swapchain, &sc_cnt, nullptr);
  impl_->swap_images.resize(sc_cnt);
  vkGetSwapchainImagesKHR(impl_->dev, impl_->swapchain, &sc_cnt, impl_->swap_images.data());

  VkCommandPoolCreateInfo cpci{};
  cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
  cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
  cpci.queueFamilyIndex = impl_->qf_gfx;
  if (vkCreateCommandPool(impl_->dev, &cpci, nullptr, &impl_->cmd_pool) != VK_SUCCESS) {
    return false;
  }

  VkCommandBufferAllocateInfo cbai{};
  cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
  cbai.commandPool = impl_->cmd_pool;
  cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
  cbai.commandBufferCount = 1;
  if (vkAllocateCommandBuffers(impl_->dev, &cbai, &impl_->cmd) != VK_SUCCESS) {
    return false;
  }

  VkSemaphoreCreateInfo sci{};
  sci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
  VkFenceCreateInfo fci{};
  fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
  fci.flags = VK_FENCE_CREATE_SIGNALED_BIT;

  if (vkCreateSemaphore(impl_->dev, &sci, nullptr, &impl_->sem_img_avail) != VK_SUCCESS ||
      vkCreateSemaphore(impl_->dev, &sci, nullptr, &impl_->sem_blit_done) != VK_SUCCESS ||
      vkCreateFence(impl_->dev, &fci, nullptr, &impl_->fence_in_flight) != VK_SUCCESS) {
    return false;
  }

  (void)impl_->init_fps_hud_resources();

  impl_->window_active = true;
  return true;
#else
  (void)shared_pipeline;
  (void)width;
  (void)height;
  (void)window_title;
  return false;
#endif
}

bool WindowedSwapchainPresenter::present_composited_frame(
    const GpuImageHandle& composited_rgba,
    const Sophus::SE3d& T_world_cam_exp,
    const Sophus::SE3d& T_world_viewer_now,
    std::uint64_t t_exp_mid_us) {
  (void)T_world_cam_exp;
  (void)T_world_viewer_now;
  (void)t_exp_mid_us;

#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
  if (impl_->window_active && composited_rgba.vk_image != 0) {
    glfwPollEvents();
    if (glfwWindowShouldClose(impl_->window)) {
      return false;
    }

    vkWaitForFences(impl_->dev, 1, &impl_->fence_in_flight, VK_TRUE, UINT64_MAX);
    impl_->update_fps_hud_if_due();

    std::uint32_t img_idx = 0;
    const VkResult acq_res = vkAcquireNextImageKHR(
        impl_->dev, impl_->swapchain, UINT64_MAX, impl_->sem_img_avail, VK_NULL_HANDLE, &img_idx);
    if (acq_res != VK_SUCCESS && acq_res != VK_SUBOPTIMAL_KHR) {
      return false;
    }
    vkResetFences(impl_->dev, 1, &impl_->fence_in_flight);

    VkImage src_img = reinterpret_cast<VkImage>(composited_rgba.vk_image);
    VkImage dst_img = impl_->swap_images[img_idx];

    vkResetCommandBuffer(impl_->cmd, 0);
    VkCommandBufferBeginInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(impl_->cmd, &bi);

    if (impl_->show_fps_overlay && impl_->hud_ready && impl_->hud_dirty) {
      VkImageMemoryBarrier b_hud_to_dst{};
      b_hud_to_dst.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
      b_hud_to_dst.oldLayout = impl_->hud_image_initialized
                                   ? VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL
                                   : VK_IMAGE_LAYOUT_UNDEFINED;
      b_hud_to_dst.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
      b_hud_to_dst.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
      b_hud_to_dst.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
      b_hud_to_dst.image = impl_->hud_image;
      b_hud_to_dst.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
      b_hud_to_dst.srcAccessMask =
          impl_->hud_image_initialized ? VK_ACCESS_TRANSFER_READ_BIT : 0;
      b_hud_to_dst.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
      vkCmdPipelineBarrier(
          impl_->cmd,
          impl_->hud_image_initialized ? VK_PIPELINE_STAGE_TRANSFER_BIT
                                       : VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT,
          0, 0, nullptr, 0, nullptr, 1, &b_hud_to_dst);

      VkBufferImageCopy copy_reg{};
      copy_reg.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
      copy_reg.imageExtent = {impl_->hud_width, impl_->hud_height, 1u};
      vkCmdCopyBufferToImage(
          impl_->cmd, impl_->hud_staging_buf, impl_->hud_image,
          VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy_reg);

      VkImageMemoryBarrier b_hud_to_src = b_hud_to_dst;
      b_hud_to_src.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
      b_hud_to_src.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
      b_hud_to_src.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
      b_hud_to_src.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
      vkCmdPipelineBarrier(
          impl_->cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
          0, 0, nullptr, 0, nullptr, 1, &b_hud_to_src);

      impl_->hud_image_initialized = true;
      impl_->hud_dirty = false;
    }

    VkImageMemoryBarrier b_dst{};
    b_dst.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    b_dst.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    b_dst.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    b_dst.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b_dst.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b_dst.image = dst_img;
    b_dst.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    b_dst.srcAccessMask = 0;
    b_dst.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    vkCmdPipelineBarrier(
        impl_->cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
        0, 0, nullptr, 0, nullptr, 1, &b_dst);

    VkImageBlit blit{};
    blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    blit.srcOffsets[1] = {
        static_cast<std::int32_t>(composited_rgba.width),
        static_cast<std::int32_t>(composited_rgba.height), 1};
    blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    blit.dstOffsets[1] = {
        static_cast<std::int32_t>(impl_->extent.width),
        static_cast<std::int32_t>(impl_->extent.height), 1};
    vkCmdBlitImage(
        impl_->cmd, src_img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        dst_img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &blit, VK_FILTER_LINEAR);

    const std::uint32_t margin = kHudBaseMargin * impl_->hud_scale;
    if (impl_->show_fps_overlay && impl_->hud_ready && impl_->hud_image_initialized &&
        impl_->extent.width >= margin + impl_->hud_width &&
        impl_->extent.height >= margin + impl_->hud_height) {
      VkMemoryBarrier b_waw{};
      b_waw.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
      b_waw.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
      b_waw.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
      vkCmdPipelineBarrier(
          impl_->cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
          0, 1, &b_waw, 0, nullptr, 0, nullptr);

      const auto s = static_cast<std::int32_t>(impl_->hud_scale);
      const auto w = static_cast<std::int32_t>(impl_->hud_width);
      const auto h = static_cast<std::int32_t>(impl_->hud_height);
      const auto mx = static_cast<std::int32_t>(margin);
      const auto my = static_cast<std::int32_t>(margin);

      const auto make_band = [&](std::int32_t y0, std::int32_t y1, std::int32_t inset_px) {
        VkImageBlit b{};
        b.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        b.srcOffsets[0] = {inset_px, y0, 0};
        b.srcOffsets[1] = {w - inset_px, y1, 1};
        b.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        b.dstOffsets[0] = {mx + inset_px, my + y0, 0};
        b.dstOffsets[1] = {mx + w - inset_px, my + y1, 1};
        return b;
      };

      const std::array<VkImageBlit, 5> hud_blits = {
          make_band(0, 1 * s, 2 * s),
          make_band(1 * s, 2 * s, 1 * s),
          make_band(2 * s, h - 2 * s, 0),
          make_band(h - 2 * s, h - 1 * s, 1 * s),
          make_band(h - 1 * s, h, 2 * s),
      };
      vkCmdBlitImage(
          impl_->cmd, impl_->hud_image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
          dst_img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
          static_cast<std::uint32_t>(hud_blits.size()), hud_blits.data(),
          VK_FILTER_NEAREST);
    }

    VkImageMemoryBarrier b_pres = b_dst;
    b_pres.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    b_pres.newLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
    b_pres.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    b_pres.dstAccessMask = 0;
    vkCmdPipelineBarrier(
        impl_->cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
        0, 0, nullptr, 0, nullptr, 1, &b_pres);

    vkEndCommandBuffer(impl_->cmd);

    VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_TRANSFER_BIT;
    VkSubmitInfo si{};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.waitSemaphoreCount = 1;
    si.pWaitSemaphores = &impl_->sem_img_avail;
    si.pWaitDstStageMask = &wait_stage;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &impl_->cmd;
    si.signalSemaphoreCount = 1;
    si.pSignalSemaphores = &impl_->sem_blit_done;

    VkPresentInfoKHR pi{};
    pi.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
    pi.waitSemaphoreCount = 1;
    pi.pWaitSemaphores = &impl_->sem_blit_done;
    pi.swapchainCount = 1;
    pi.pSwapchains = &impl_->swapchain;
    pi.pImageIndices = &img_idx;

    impl_->pipeline->lock_queue();
    const VkResult sub_res = vkQueueSubmit(impl_->queue, 1, &si, impl_->fence_in_flight);
    const VkResult pres_res = (sub_res == VK_SUCCESS)
                                  ? vkQueuePresentKHR(impl_->queue, &pi)
                                  : sub_res;
    impl_->pipeline->unlock_queue();

    if (sub_res != VK_SUCCESS || (pres_res != VK_SUCCESS && pres_res != VK_SUBOPTIMAL_KHR)) {
      return false;
    }
  }
#else
  (void)composited_rgba;
#endif

  ++impl_->presented_frames;
  return true;
}

}  // namespace ar_fpv
