#include "drm_lease_presenter.hpp"

#if defined(AR_FPV_HAS_LIBDRM)
#include <fcntl.h>
#include <unistd.h>
#include <xf86drm.h>
#endif

namespace ar_fpv {

DrmAsyncFlipAudit DrmLeasePresenter::probe_drm_async_flip(
    const std::string& dri_card_path) noexcept {
  DrmAsyncFlipAudit out{};
#if defined(AR_FPV_HAS_LIBDRM)
  const int fd = ::open(dri_card_path.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd < 0) {
    return out;
  }
  out.device_opened = true;
  std::uint64_t cap_val = 0;
  if (drmGetCap(fd, DRM_CAP_ASYNC_PAGE_FLIP, &cap_val) == 0) {
    out.async_page_flip_supported = (cap_val != 0);
  }
  ::close(fd);
#else
  (void)dri_card_path;
#endif
  return out;
}

bool DrmLeasePresenter::present_composited_frame(
    const GpuImageHandle& composited_rgba,
    const Sophus::SE3d& T_world_cam_exp,
    const Sophus::SE3d& T_world_viewer_now,
    std::uint64_t t_exp_mid_us) {
  (void)composited_rgba;
  (void)T_world_cam_exp;
  (void)T_world_viewer_now;
  (void)t_exp_mid_us;
  ++presented_frames_;
  return true;
}

}  // namespace ar_fpv
