#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "ar_fpv/display_presenter.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace ar_fpv {

// v1 Single-Monitor SITL Presenter (GLFW + VK_PRESENT_MODE_IMMEDIATE_KHR):
// - Shares VulkanMultiviewPipeline's VkInstance / VkDevice so composited RGBA8 frames blit directly
//   onto the X11/Wayland desktop swapchain in < 0.03 ms with zero host copies.
// - Enforces viewer pose == historical capture pose T_world_cam(t_exp_mid_us).
class WindowedSwapchainPresenter final : public IDisplayPresenter {
 public:
  WindowedSwapchainPresenter();
  ~WindowedSwapchainPresenter() override;

  WindowedSwapchainPresenter(const WindowedSwapchainPresenter&) = delete;
  WindowedSwapchainPresenter& operator=(const WindowedSwapchainPresenter&) = delete;

  // Optional live window initialization; if not called, operates as a lightweight headless counter
  // for CI / offscreen unit tests.
  bool initialize_window(
      VulkanMultiviewPipeline& shared_pipeline,
      std::uint32_t width,
      std::uint32_t height,
      const char* window_title = "AR FPV Compositor (VK_PRESENT_MODE_IMMEDIATE_KHR)");

  [[nodiscard]] bool window_should_close() const noexcept;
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
