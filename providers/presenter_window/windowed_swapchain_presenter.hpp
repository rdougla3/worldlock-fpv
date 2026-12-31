#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "ar_fpv/display_presenter.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace ar_fpv {

struct DisplayOutputModeInfo {
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  double refresh_hz = 0.0;
  bool preferred = false;
};

struct DisplayOutputDescriptor {
  std::uint32_t monitor_index = 0;
  std::string name;
  bool connected = true;
  bool is_primary_desktop = false;
  double max_refresh_hz = 0.0;
  std::vector<DisplayOutputModeInfo> modes;
};

struct WindowPresenterOptions {
  int target_monitor_index = -1;            // -1 = windowed desktop; >= 0 = dedicated monitor output
  double target_refresh_hz = 120.0;         // Preferred 90/120 Hz scanout refresh rate
  bool exclusive_fullscreen_goggle = false; // Engages Win32 VK_EXT_full_screen_exclusive DirectFlip
};

// Cross-Platform Low-Latency Swapchain Presenter (GLFW + VK_PRESENT_MODE_IMMEDIATE_KHR):
// - Linux/macOS/Windows windowed preview + Windows 11 VK_EXT_full_screen_exclusive Independent Flip
//   direct goggle scanout (~0.5-1.5 ms overhead, holding < 30 ms glass-to-glass).
// - Enforces viewer pose == historical capture pose T_world_cam(t_exp_mid_us).
class WindowedSwapchainPresenter final : public IDisplayPresenter {
 public:
  WindowedSwapchainPresenter();
  ~WindowedSwapchainPresenter() override;

  WindowedSwapchainPresenter(const WindowedSwapchainPresenter&) = delete;
  WindowedSwapchainPresenter& operator=(const WindowedSwapchainPresenter&) = delete;

  // Enumerates attached OS display outputs and 90/120 Hz capabilities (Windows / macOS / X11 / Wayland).
  [[nodiscard]] static std::vector<DisplayOutputDescriptor> enumerate_display_outputs();

  // Optional live window initialization; if not called, operates as a lightweight headless counter
  // for CI / offscreen unit tests.
  bool initialize_window(
      VulkanMultiviewPipeline& shared_pipeline,
      std::uint32_t width,
      std::uint32_t height,
      const char* window_title = "AR FPV Compositor (VK_PRESENT_MODE_IMMEDIATE_KHR)");

  bool initialize_window(
      VulkanMultiviewPipeline& shared_pipeline,
      std::uint32_t width,
      std::uint32_t height,
      const char* window_title,
      const WindowPresenterOptions& opts);

  [[nodiscard]] bool window_should_close() const noexcept;
  [[nodiscard]] bool exclusive_fullscreen_active() const noexcept;
  [[nodiscard]] std::string active_present_mode_name() const;

  void set_fps_overlay_enabled(bool enabled) noexcept;
  [[nodiscard]] bool fps_overlay_enabled() const noexcept;
  [[nodiscard]] double current_fps() const noexcept;

  // Rasterizes the compact top-left FPS HUD badge into an RGBA8 buffer
  // (88 * scale x 22 * scale) for swapchain blit and unit testing.
  static void rasterize_fps_badge_rgba8(
      double fps,
      bool has_sample,
      std::uint32_t scale,
      std::vector<std::uint8_t>& out_rgba8,
      std::uint32_t* out_width = nullptr,
      std::uint32_t* out_height = nullptr);

  bool present_composited_frame(
      const GpuImageHandle& composited_rgba,
      const Sophus::SE3d& T_world_cam_exp,
      const Sophus::SE3d& T_world_viewer_now,
      std::uint64_t t_exp_mid_us) override;

  [[nodiscard]] std::uint64_t presented_frames() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ar_fpv
