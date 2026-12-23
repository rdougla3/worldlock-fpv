#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "ar_fpv/display_presenter.hpp"
#include "vulkan_multiview_pipeline.hpp"

namespace ar_fpv {

struct DrmDisplayModeInfo {
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  double refresh_hz = 0.0;
  bool preferred = false;
};

struct DrmConnectorInfo {
  std::uint32_t connector_id = 0;
  std::string name;  // e.g., "HDMI-A-1", "DP-1", "DP-3"
  bool connected = false;
  bool has_active_encoder = false;
  std::vector<DrmDisplayModeInfo> modes;
};

struct DrmAsyncFlipAudit {
  bool device_opened = false;
  bool async_page_flip_supported = false;
  bool vk_khr_display_ready = false;
  bool vk_ext_acquire_drm_display_ready = false;
  bool vk_ext_acquire_xlib_display_ready = false;
  std::vector<DrmConnectorInfo> connectors;
};

enum class DrmLeaseStatus : std::uint8_t {
  kUninitialized = 0,
  kActiveDirectScanout = 1,
  kConnectorNotFound = 2,
  kConnectorDisconnected = 3,
  kConnectorBusyDesktop = 4,
  kNoHighRefreshMode = 5,
  kLeaseAcquisitionFailed = 6,
  kSwapchainCreationFailed = 7,
};

struct DrmLeaseConfig {
  std::string dri_card_path = "/dev/dri/card1";
  std::string preferred_connector = "HDMI-A-1";
  std::uint32_t target_width = 1280;
  std::uint32_t target_height = 720;
  double min_operational_refresh_hz = 89.0;  // Enforces >= 90/120 Hz flight budget (60 Hz rejected)
  double preferred_refresh_hz = 120.0;
  bool allow_bench_60hz = false;
  bool allow_x11_randr_lease = true;
  int preleased_drm_fd = -1;  // Optional pre-acquired DRM lease FD from external compositor
};

// v1 Bare-Metal Goggle Presenter (VK_EXT_acquire_drm_display + DRM_MODE_PAGE_FLIP_ASYNC):
// - Claims a dedicated physical HDMI/DP connector (default card1-HDMI-A-1) directly on the shared
//   VulkanMultiviewPipeline VkDevice without copying pixels through host RAM or an X11 compositor.
// - Presents via VK_PRESENT_MODE_IMMEDIATE_KHR, which maps to tear-tolerant DRM_MODE_PAGE_FLIP_ASYNC
//   on nvidia-drm modeset=1, eliminating 0-8.3 ms asynchronous clock beat-frequency latency into
//   zero-frame-buffer 90/120 Hz OLED FPV goggles.
class DrmLeasePresenter final : public IDisplayPresenter {
 public:
  DrmLeasePresenter();
  ~DrmLeasePresenter() override;

  DrmLeasePresenter(const DrmLeasePresenter&) = delete;
  DrmLeasePresenter& operator=(const DrmLeasePresenter&) = delete;

  // Audits DRM_CAP_ASYNC_PAGE_FLIP, KMS connector topology (e.g., card1-HDMI-A-1), and optional
  // Vulkan direct-display extension entry points on the shared compositor pipeline.
  [[nodiscard]] static DrmAsyncFlipAudit probe_drm_async_flip(
      const std::string& dri_card_path = "/dev/dri/card1",
      const VulkanMultiviewPipeline* optional_pipeline = nullptr) noexcept;

  // Acquires direct DRM/KMS display lease on cfg.preferred_connector and creates a zero-copy
  // VK_PRESENT_MODE_IMMEDIATE_KHR (DRM_MODE_PAGE_FLIP_ASYNC) scanout swapchain.
  // Safely refuses to hijack active desktop monitors and reports kConnectorDisconnected cleanly
  // when no physical goggle EDID is plugged into card1-HDMI-A-1.
  bool initialize_direct_display(
      VulkanMultiviewPipeline& shared_pipeline,
      const DrmLeaseConfig& cfg = DrmLeaseConfig{});

  [[nodiscard]] bool is_direct_scanout_active() const noexcept;
  [[nodiscard]] DrmLeaseStatus status() const noexcept;
  [[nodiscard]] const std::string& status_message() const noexcept;
  [[nodiscard]] const std::string& active_present_mode_name() const noexcept;
  [[nodiscard]] double active_refresh_hz() const noexcept;
  [[nodiscard]] std::uint64_t presented_frames() const noexcept;

  bool present_composited_frame(
      const GpuImageHandle& composited_rgba,
      const Sophus::SE3d& T_world_cam_exp,
      const Sophus::SE3d& T_world_viewer_now,
      std::uint64_t t_exp_mid_us) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ar_fpv
