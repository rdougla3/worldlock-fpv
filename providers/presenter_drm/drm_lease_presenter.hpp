#pragma once

#include <cstdint>
#include <string>

#include "ar_fpv/display_presenter.hpp"

namespace ar_fpv {

struct DrmAsyncFlipAudit {
  bool device_opened = false;
  bool async_page_flip_supported = false;
};

// v1 Bare-Metal Goggle Presenter (VK_EXT_acquire_drm_display + DRM_MODE_PAGE_FLIP_ASYNC).
// Eliminates 0-8.3 ms asynchronous clock beat-frequency latency into direct-scanout 90/120 Hz goggles.
class DrmLeasePresenter final : public IDisplayPresenter {
 public:
  // Audits whether the active DRM driver (e.g., nvidia-drm modeset=1 on /dev/dri/card1) advertises
  // DRM_CAP_ASYNC_PAGE_FLIP.
  [[nodiscard]] static DrmAsyncFlipAudit probe_drm_async_flip(
      const std::string& dri_card_path = "/dev/dri/card1") noexcept;

  bool present_composited_frame(
      const GpuImageHandle& composited_rgba,
      const Sophus::SE3d& T_world_cam_exp,
      const Sophus::SE3d& T_world_viewer_now,
      std::uint64_t t_exp_mid_us) override;

 private:
  std::uint64_t presented_frames_ = 0;
};

}  // namespace ar_fpv
