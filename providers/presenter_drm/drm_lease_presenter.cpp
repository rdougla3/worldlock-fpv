#include "drm_lease_presenter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#if defined(AR_FPV_HAS_LIBDRM)
#include <fcntl.h>
#include <unistd.h>
#include <xf86drm.h>
#include <xf86drmMode.h>
#endif

#if defined(AR_FPV_HAS_VULKAN)
#include <vulkan/vulkan.h>
#if defined(AR_FPV_HAS_X11_XRANDR)
#include <X11/Xlib.h>
#include <X11/extensions/Xrandr.h>
#include <vulkan/vulkan_xlib_xrandr.h>
#endif
#endif

namespace ar_fpv {
namespace {

#if defined(AR_FPV_HAS_LIBDRM)
std::string drm_connector_type_name(std::uint32_t conn_type, std::uint32_t type_id) {
  const char* prefix = "Unknown";
  switch (conn_type) {
    case DRM_MODE_CONNECTOR_HDMIA:
      prefix = "HDMI-A";
      break;
    case DRM_MODE_CONNECTOR_HDMIB:
      prefix = "HDMI-B";
      break;
    case DRM_MODE_CONNECTOR_DisplayPort:
      prefix = "DP";
      break;
    case DRM_MODE_CONNECTOR_eDP:
      prefix = "eDP";
      break;
    case DRM_MODE_CONNECTOR_DVID:
      prefix = "DVI-D";
      break;
    case DRM_MODE_CONNECTOR_USB:
      prefix = "USB";
      break;
    default:
      prefix = "CONN";
      break;
  }
  return std::string(prefix) + "-" + std::to_string(type_id);
}
#endif

// Fallback sysfs connector probe when non-root /dev/dri/cardN lacks KMS resource permissions.
void populate_connectors_from_sysfs(
    const std::string& dri_card_path,
    std::vector<DrmConnectorInfo>& out_connectors) {
  const auto slash = dri_card_path.find_last_of('/');
  const std::string card_name =
      (slash == std::string::npos) ? dri_card_path : dri_card_path.substr(slash + 1u);
  const std::filesystem::path sys_drm("/sys/class/drm");
  std::error_code ec;
  if (!std::filesystem::exists(sys_drm, ec)) {
    return;
  }
  const std::string prefix = card_name + "-";
  for (const auto& entry : std::filesystem::directory_iterator(sys_drm, ec)) {
    const std::string fname = entry.path().filename().string();
    if (fname.rfind(prefix, 0) != 0) {
      continue;
    }
    DrmConnectorInfo ci{};
    ci.name = fname.substr(prefix.size());
    std::ifstream st_ifs(entry.path() / "status");
    std::string st;
    if (st_ifs >> st) {
      ci.connected = (st == "connected");
    }
    std::ifstream id_ifs(entry.path() / "connector_id");
    std::uint32_t cid = 0;
    if (id_ifs >> cid) {
      ci.connector_id = cid;
    }
    out_connectors.push_back(std::move(ci));
  }
  std::sort(out_connectors.begin(), out_connectors.end(),
            [](const DrmConnectorInfo& a, const DrmConnectorInfo& b) {
              return a.name < b.name;
            });
}

bool connector_names_match(const std::string& candidate, const std::string& requested) {
  if (candidate == requested) {
    return true;
  }
  // X11 RandR on NVIDIA often names HDMI-A-1 as "HDMI-0" and HDMI-A-2 as "HDMI-1"
  if (requested == "HDMI-A-1" && (candidate == "HDMI-0" || candidate == "HDMI-1")) {
    return true;
  }
  return false;
}

}  // namespace

struct DrmLeasePresenter::Impl {
  std::uint64_t presented_frames = 0;
  bool direct_active = false;
  DrmLeaseStatus status = DrmLeaseStatus::kUninitialized;
  std::string status_msg = "Uninitialized";
  std::string present_mode_str = "HEADLESS_AUDIT";
  double active_hz = 0.0;

  int owned_drm_fd = -1;

#if defined(AR_FPV_HAS_VULKAN)
  VulkanMultiviewPipeline* pipeline = nullptr;
  VkInstance inst = VK_NULL_HANDLE;
  VkPhysicalDevice phys = VK_NULL_HANDLE;
  VkDevice dev = VK_NULL_HANDLE;
  VkQueue queue = VK_NULL_HANDLE;
  std::uint32_t qf_gfx = 0;

  VkDisplayKHR vk_display = VK_NULL_HANDLE;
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

#if defined(AR_FPV_HAS_X11_XRANDR)
  Display* xdisplay = nullptr;
#endif
#endif

  void teardown() {
#if defined(AR_FPV_HAS_VULKAN)
    if (direct_active && dev != VK_NULL_HANDLE) {
      if (pipeline) pipeline->lock_queue();
      vkDeviceWaitIdle(dev);
      if (pipeline) pipeline->unlock_queue();
    }
    if (dev != VK_NULL_HANDLE) {
      if (fence_in_flight) vkDestroyFence(dev, fence_in_flight, nullptr);
      if (sem_blit_done) vkDestroySemaphore(dev, sem_blit_done, nullptr);
      if (sem_img_avail) vkDestroySemaphore(dev, sem_img_avail, nullptr);
      if (cmd_pool) vkDestroyCommandPool(dev, cmd_pool, nullptr);
      if (swapchain) vkDestroySwapchainKHR(dev, swapchain, nullptr);
      fence_in_flight = VK_NULL_HANDLE;
      sem_blit_done = VK_NULL_HANDLE;
      sem_img_avail = VK_NULL_HANDLE;
      cmd_pool = VK_NULL_HANDLE;
      swapchain = VK_NULL_HANDLE;
    }
    if (surface != VK_NULL_HANDLE && inst != VK_NULL_HANDLE) {
      vkDestroySurfaceKHR(inst, surface, nullptr);
      surface = VK_NULL_HANDLE;
    }
    if (vk_display != VK_NULL_HANDLE && phys != VK_NULL_HANDLE && inst != VK_NULL_HANDLE) {
      auto pfn_release = reinterpret_cast<PFN_vkReleaseDisplayEXT>(
          vkGetInstanceProcAddr(inst, "vkReleaseDisplayEXT"));
      if (pfn_release) {
        pfn_release(phys, vk_display);
      }
      vk_display = VK_NULL_HANDLE;
    }
#if defined(AR_FPV_HAS_X11_XRANDR)
    if (xdisplay != nullptr) {
      XCloseDisplay(xdisplay);
      xdisplay = nullptr;
    }
#endif
#endif
#if defined(AR_FPV_HAS_LIBDRM)
    if (owned_drm_fd >= 0) {
      ::close(owned_drm_fd);
      owned_drm_fd = -1;
    }
#endif
    direct_active = false;
  }

  ~Impl() { teardown(); }
};

DrmLeasePresenter::DrmLeasePresenter() : impl_(std::make_unique<Impl>()) {}
DrmLeasePresenter::~DrmLeasePresenter() = default;

bool DrmLeasePresenter::is_direct_scanout_active() const noexcept {
  return impl_->direct_active;
}

DrmLeaseStatus DrmLeasePresenter::status() const noexcept {
  return impl_->status;
}

const std::string& DrmLeasePresenter::status_message() const noexcept {
  return impl_->status_msg;
}

const std::string& DrmLeasePresenter::active_present_mode_name() const noexcept {
  return impl_->present_mode_str;
}

double DrmLeasePresenter::active_refresh_hz() const noexcept {
  return impl_->active_hz;
}

std::uint64_t DrmLeasePresenter::presented_frames() const noexcept {
  return impl_->presented_frames;
}

DrmAsyncFlipAudit DrmLeasePresenter::probe_drm_async_flip(
    const std::string& dri_card_path,
    const VulkanMultiviewPipeline* optional_pipeline) noexcept {
  DrmAsyncFlipAudit out{};
#if defined(AR_FPV_HAS_LIBDRM)
  const int fd = ::open(dri_card_path.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd >= 0) {
    out.device_opened = true;
    std::uint64_t cap_val = 0;
    if (drmGetCap(fd, DRM_CAP_ASYNC_PAGE_FLIP, &cap_val) == 0) {
      out.async_page_flip_supported = (cap_val != 0);
    }

    drmModeRes* res = drmModeGetResources(fd);
    if (res != nullptr) {
      for (int i = 0; i < res->count_connectors; ++i) {
        drmModeConnector* conn = drmModeGetConnector(fd, res->connectors[i]);
        if (conn == nullptr) {
          continue;
        }
        DrmConnectorInfo ci{};
        ci.connector_id = conn->connector_id;
        ci.name = drm_connector_type_name(conn->connector_type, conn->connector_type_id);
        ci.connected = (conn->connection == DRM_MODE_CONNECTED);
        ci.has_active_encoder = (conn->encoder_id != 0);
        for (int m = 0; m < conn->count_modes; ++m) {
          const drmModeModeInfo& dm = conn->modes[m];
          DrmDisplayModeInfo mi{};
          mi.width = dm.hdisplay;
          mi.height = dm.vdisplay;
          if (dm.htotal > 0 && dm.vtotal > 0 && dm.clock > 0) {
            mi.refresh_hz =
                (static_cast<double>(dm.clock) * 1000.0) /
                (static_cast<double>(dm.htotal) * static_cast<double>(dm.vtotal));
          } else {
            mi.refresh_hz = static_cast<double>(dm.vrefresh);
          }
          mi.preferred = ((dm.type & DRM_MODE_TYPE_PREFERRED) != 0);
          ci.modes.push_back(mi);
        }
        out.connectors.push_back(std::move(ci));
        drmModeFreeConnector(conn);
      }
      drmModeFreeResources(res);
    }
    ::close(fd);
  }
#endif

  if (out.connectors.empty()) {
    populate_connectors_from_sysfs(dri_card_path, out.connectors);
  }

#if defined(AR_FPV_HAS_VULKAN)
  if (optional_pipeline != nullptr) {
    const SharedVulkanVideoDevice sv = optional_pipeline->shared_video_device();
    const VkInstance inst = reinterpret_cast<VkInstance>(sv.vk_instance);
    if (inst != VK_NULL_HANDLE) {
      out.vk_khr_display_ready =
          (vkGetInstanceProcAddr(inst, "vkCreateDisplayPlaneSurfaceKHR") != nullptr) &&
          (vkGetInstanceProcAddr(inst, "vkGetDisplayModePropertiesKHR") != nullptr);
      out.vk_ext_acquire_drm_display_ready =
          (vkGetInstanceProcAddr(inst, "vkGetDrmDisplayEXT") != nullptr) &&
          (vkGetInstanceProcAddr(inst, "vkAcquireDrmDisplayEXT") != nullptr);
      out.vk_ext_acquire_xlib_display_ready =
          (vkGetInstanceProcAddr(inst, "vkGetRandROutputDisplayEXT") != nullptr) &&
          (vkGetInstanceProcAddr(inst, "vkAcquireXlibDisplayEXT") != nullptr);
    }
  }
#else
  (void)optional_pipeline;
#endif

  return out;
}

bool DrmLeasePresenter::initialize_direct_display(
    VulkanMultiviewPipeline& shared_pipeline,
    const DrmLeaseConfig& cfg) {
  impl_->teardown();

  const DrmAsyncFlipAudit audit = probe_drm_async_flip(cfg.dri_card_path, &shared_pipeline);
  if (!audit.device_opened || !audit.async_page_flip_supported) {
    impl_->status = DrmLeaseStatus::kLeaseAcquisitionFailed;
    impl_->status_msg =
        "DRM device " + cfg.dri_card_path + " missing or DRM_CAP_ASYNC_PAGE_FLIP unsupported";
    return false;
  }

  const DrmConnectorInfo* target_conn = nullptr;
  for (const auto& c : audit.connectors) {
    if (c.name == cfg.preferred_connector) {
      target_conn = &c;
      break;
    }
  }
  if (target_conn == nullptr) {
    impl_->status = DrmLeaseStatus::kConnectorNotFound;
    impl_->status_msg = "Requested connector " + cfg.preferred_connector + " not found on " +
                        cfg.dri_card_path;
    return false;
  }

  if (!target_conn->connected) {
    impl_->status = DrmLeaseStatus::kConnectorDisconnected;
    impl_->status_msg =
        "Connector " + cfg.dri_card_path + ":" + target_conn->name +
        " (id=" + std::to_string(target_conn->connector_id) +
        ") is disconnected (no HDMI/DP FPV goggle EDID detected); verified "
        "DRM_CAP_ASYNC_PAGE_FLIP=1 and VK_EXT_acquire_drm_display=" +
        std::to_string(audit.vk_ext_acquire_drm_display_ready ? 1 : 0) + " ready for hot-plug.";
    return false;
  }

#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_LIBDRM)
  const SharedVulkanVideoDevice shared = shared_pipeline.shared_video_device();
  if (!shared.has_swapchain || shared.vk_instance == 0 || shared.vk_device == 0 ||
      shared.qf_graphics < 0 || !audit.vk_khr_display_ready) {
    impl_->status = DrmLeaseStatus::kLeaseAcquisitionFailed;
    impl_->status_msg = "Shared VulkanMultiviewPipeline lacks VK_KHR_display / VK_KHR_swapchain";
    return false;
  }

  impl_->pipeline = &shared_pipeline;
  impl_->inst = reinterpret_cast<VkInstance>(shared.vk_instance);
  impl_->phys = reinterpret_cast<VkPhysicalDevice>(shared.vk_physical_device);
  impl_->dev = reinterpret_cast<VkDevice>(shared.vk_device);
  impl_->queue = reinterpret_cast<VkQueue>(shared.vk_graphics_queue);
  impl_->qf_gfx = static_cast<std::uint32_t>(shared.qf_graphics);

  // Step 1: Acquire VkDisplayKHR via VK_EXT_acquire_drm_display (bare-TTY KMS master or pre-leased
  // DRM FD) or VK_EXT_acquire_xlib_display (X11 RandR DRM lease when Xorg holds master on :0).
  bool lease_acquired = false;
  if (audit.vk_ext_acquire_drm_display_ready && target_conn->connector_id != 0) {
    auto pfn_get_drm_disp = reinterpret_cast<PFN_vkGetDrmDisplayEXT>(
        vkGetInstanceProcAddr(impl_->inst, "vkGetDrmDisplayEXT"));
    auto pfn_acq_drm_disp = reinterpret_cast<PFN_vkAcquireDrmDisplayEXT>(
        vkGetInstanceProcAddr(impl_->inst, "vkAcquireDrmDisplayEXT"));

    int lease_fd = cfg.preleased_drm_fd;
    if (lease_fd < 0) {
      impl_->owned_drm_fd = ::open(cfg.dri_card_path.c_str(), O_RDWR | O_CLOEXEC);
      lease_fd = impl_->owned_drm_fd;
    }
    if (lease_fd >= 0 && pfn_get_drm_disp && pfn_acq_drm_disp) {
      VkDisplayKHR cand_disp = VK_NULL_HANDLE;
      if (pfn_get_drm_disp(impl_->phys, lease_fd, target_conn->connector_id, &cand_disp) ==
              VK_SUCCESS &&
          cand_disp != VK_NULL_HANDLE) {
        if (pfn_acq_drm_disp(impl_->phys, lease_fd, cand_disp) == VK_SUCCESS) {
          impl_->vk_display = cand_disp;
          lease_acquired = true;
        }
      }
    }
    if (!lease_acquired && impl_->owned_drm_fd >= 0) {
      ::close(impl_->owned_drm_fd);
      impl_->owned_drm_fd = -1;
    }
  }

#if defined(AR_FPV_HAS_X11_XRANDR)
  if (!lease_acquired && cfg.allow_x11_randr_lease && audit.vk_ext_acquire_xlib_display_ready &&
      std::getenv("DISPLAY") != nullptr) {
    auto pfn_get_rr_disp = reinterpret_cast<PFN_vkGetRandROutputDisplayEXT>(
        vkGetInstanceProcAddr(impl_->inst, "vkGetRandROutputDisplayEXT"));
    auto pfn_acq_xlib_disp = reinterpret_cast<PFN_vkAcquireXlibDisplayEXT>(
        vkGetInstanceProcAddr(impl_->inst, "vkAcquireXlibDisplayEXT"));

    impl_->xdisplay = XOpenDisplay(nullptr);
    if (impl_->xdisplay != nullptr && pfn_get_rr_disp && pfn_acq_xlib_disp) {
      XRRScreenResources* sr =
          XRRGetScreenResourcesCurrent(impl_->xdisplay, DefaultRootWindow(impl_->xdisplay));
      if (sr != nullptr) {
        for (int i = 0; i < sr->noutput && !lease_acquired; ++i) {
          XRROutputInfo* oi = XRRGetOutputInfo(impl_->xdisplay, sr, sr->outputs[i]);
          if (oi == nullptr) {
            continue;
          }
          const std::string rr_name(oi->name, static_cast<std::size_t>(oi->nameLen));
          const bool active_desktop = (oi->crtc != 0);
          if (connector_names_match(rr_name, cfg.preferred_connector)) {
            if (active_desktop) {
              impl_->status = DrmLeaseStatus::kConnectorBusyDesktop;
              impl_->status_msg = "Connector " + rr_name +
                                  " is actively bound to an X11 desktop CRTC; unmap or mark "
                                  "Non-Desktop before acquiring a dedicated goggle DRM lease.";
            } else {
              VkDisplayKHR cand_disp = VK_NULL_HANDLE;
              if (pfn_get_rr_disp(impl_->phys, impl_->xdisplay, sr->outputs[i], &cand_disp) ==
                      VK_SUCCESS &&
                  cand_disp != VK_NULL_HANDLE &&
                  pfn_acq_xlib_disp(impl_->phys, impl_->xdisplay, cand_disp) == VK_SUCCESS) {
                impl_->vk_display = cand_disp;
                lease_acquired = true;
              }
            }
          }
          XRRFreeOutputInfo(oi);
        }
        XRRFreeScreenResources(sr);
      }
    }
  }
#endif

  if (!lease_acquired || impl_->vk_display == VK_NULL_HANDLE) {
    if (impl_->status != DrmLeaseStatus::kConnectorBusyDesktop) {
      impl_->status = DrmLeaseStatus::kLeaseAcquisitionFailed;
      impl_->status_msg =
          "Failed to acquire DRM display lease on " + cfg.preferred_connector +
          " (ensure output is set Non-Desktop under X11/Wayland or run from a bare TTY)";
    }
    impl_->teardown();
    return false;
  }

  // Step 2: Select >= 90/120 Hz operational display mode (rejecting 60 Hz unless allow_bench_60hz)
  auto pfn_get_modes = reinterpret_cast<PFN_vkGetDisplayModePropertiesKHR>(
      vkGetInstanceProcAddr(impl_->inst, "vkGetDisplayModePropertiesKHR"));
  auto pfn_get_planes = reinterpret_cast<PFN_vkGetPhysicalDeviceDisplayPlanePropertiesKHR>(
      vkGetInstanceProcAddr(impl_->inst, "vkGetPhysicalDeviceDisplayPlanePropertiesKHR"));
  auto pfn_get_plane_displays = reinterpret_cast<PFN_vkGetDisplayPlaneSupportedDisplaysKHR>(
      vkGetInstanceProcAddr(impl_->inst, "vkGetDisplayPlaneSupportedDisplaysKHR"));
  auto pfn_create_disp_surf = reinterpret_cast<PFN_vkCreateDisplayPlaneSurfaceKHR>(
      vkGetInstanceProcAddr(impl_->inst, "vkCreateDisplayPlaneSurfaceKHR"));

  std::uint32_t mode_cnt = 0;
  pfn_get_modes(impl_->phys, impl_->vk_display, &mode_cnt, nullptr);
  std::vector<VkDisplayModePropertiesKHR> modes(mode_cnt);
  pfn_get_modes(impl_->phys, impl_->vk_display, &mode_cnt, modes.data());

  const double min_hz = cfg.allow_bench_60hz ? 55.0 : cfg.min_operational_refresh_hz;
  const VkDisplayModePropertiesKHR* best_mode = nullptr;
  double best_score = -1e18;
  for (const auto& m : modes) {
    const double hz = static_cast<double>(m.parameters.refreshRate) * 1e-3;
    if (hz < min_hz) {
      continue;
    }
    const double res_err =
        std::abs(static_cast<double>(m.parameters.visibleRegion.width) - cfg.target_width) +
        std::abs(static_cast<double>(m.parameters.visibleRegion.height) - cfg.target_height);
    const double hz_err = std::abs(hz - cfg.preferred_refresh_hz);
    const double score = -res_err * 10.0 - hz_err;
    if (score > best_score) {
      best_score = score;
      best_mode = &m;
    }
  }

  if (best_mode == nullptr) {
    impl_->status = DrmLeaseStatus::kNoHighRefreshMode;
    impl_->status_msg = "Connected goggle EDID on " + cfg.preferred_connector +
                        " advertises no operational >= 90/120 Hz mode (60 Hz rejected by < 30 ms G2G budget)";
    impl_->teardown();
    return false;
  }

  // Step 3: Bind compatible hardware scanout plane and create VkDisplaySurfaceKHR
  std::uint32_t plane_cnt = 0;
  pfn_get_planes(impl_->phys, &plane_cnt, nullptr);
  std::vector<VkDisplayPlanePropertiesKHR> planes(plane_cnt);
  pfn_get_planes(impl_->phys, &plane_cnt, planes.data());

  std::uint32_t chosen_plane = UINT32_MAX;
  std::uint32_t chosen_stack = 0;
  for (std::uint32_t p = 0; p < plane_cnt; ++p) {
    if (planes[p].currentDisplay != VK_NULL_HANDLE &&
        planes[p].currentDisplay != impl_->vk_display) {
      continue;
    }
    std::uint32_t sup_cnt = 0;
    pfn_get_plane_displays(impl_->phys, p, &sup_cnt, nullptr);
    std::vector<VkDisplayKHR> sup(sup_cnt);
    pfn_get_plane_displays(impl_->phys, p, &sup_cnt, sup.data());
    if (std::find(sup.begin(), sup.end(), impl_->vk_display) != sup.end()) {
      chosen_plane = p;
      chosen_stack = planes[p].currentStackIndex;
      break;
    }
  }

  if (chosen_plane == UINT32_MAX) {
    impl_->status = DrmLeaseStatus::kSwapchainCreationFailed;
    impl_->status_msg = "No free hardware KMS display plane available for " + cfg.preferred_connector;
    impl_->teardown();
    return false;
  }

  VkDisplaySurfaceCreateInfoKHR dsci{};
  dsci.sType = VK_STRUCTURE_TYPE_DISPLAY_SURFACE_CREATE_INFO_KHR;
  dsci.displayMode = best_mode->displayMode;
  dsci.planeIndex = chosen_plane;
  dsci.planeStackIndex = chosen_stack;
  dsci.transform = VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR;
  dsci.globalAlpha = 1.0f;
  dsci.alphaMode = VK_DISPLAY_PLANE_ALPHA_OPAQUE_BIT_KHR;
  dsci.imageExtent = best_mode->parameters.visibleRegion;

  if (pfn_create_disp_surf(impl_->inst, &dsci, nullptr, &impl_->surface) != VK_SUCCESS) {
    impl_->status = DrmLeaseStatus::kSwapchainCreationFailed;
    impl_->status_msg = "vkCreateDisplayPlaneSurfaceKHR failed on " + cfg.preferred_connector;
    impl_->teardown();
    return false;
  }

  // Step 4: Create tear-tolerant VK_PRESENT_MODE_IMMEDIATE_KHR (DRM_MODE_PAGE_FLIP_ASYNC) swapchain
  VkSurfaceCapabilitiesKHR caps{};
  vkGetPhysicalDeviceSurfaceCapabilitiesKHR(impl_->phys, impl_->surface, &caps);

  std::uint32_t fmt_cnt = 0;
  vkGetPhysicalDeviceSurfaceFormatsKHR(impl_->phys, impl_->surface, &fmt_cnt, nullptr);
  std::vector<VkSurfaceFormatKHR> fmts(fmt_cnt);
  vkGetPhysicalDeviceSurfaceFormatsKHR(impl_->phys, impl_->surface, &fmt_cnt, fmts.data());
  if (fmts.empty()) {
    impl_->status = DrmLeaseStatus::kSwapchainCreationFailed;
    impl_->status_msg = "No surface formats reported on direct display surface";
    impl_->teardown();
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

  std::uint32_t pm_cnt = 0;
  vkGetPhysicalDeviceSurfacePresentModesKHR(impl_->phys, impl_->surface, &pm_cnt, nullptr);
  std::vector<VkPresentModeKHR> pms(pm_cnt);
  vkGetPhysicalDeviceSurfacePresentModesKHR(impl_->phys, impl_->surface, &pm_cnt, pms.data());

  VkPresentModeKHR chosen_pm = VK_PRESENT_MODE_FIFO_KHR;
  impl_->present_mode_str = "VK_PRESENT_MODE_FIFO_KHR";
  if (std::find(pms.begin(), pms.end(), VK_PRESENT_MODE_IMMEDIATE_KHR) != pms.end()) {
    chosen_pm = VK_PRESENT_MODE_IMMEDIATE_KHR;
    impl_->present_mode_str = "VK_PRESENT_MODE_IMMEDIATE_KHR (DRM_MODE_PAGE_FLIP_ASYNC)";
  } else if (std::find(pms.begin(), pms.end(), VK_PRESENT_MODE_MAILBOX_KHR) != pms.end()) {
    chosen_pm = VK_PRESENT_MODE_MAILBOX_KHR;
    impl_->present_mode_str = "VK_PRESENT_MODE_MAILBOX_KHR";
  }

  impl_->extent = best_mode->parameters.visibleRegion;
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

  if (vkCreateSwapchainKHR(impl_->dev, &scci, nullptr, &impl_->swapchain) != VK_SUCCESS) {
    impl_->status = DrmLeaseStatus::kSwapchainCreationFailed;
    impl_->status_msg = "vkCreateSwapchainKHR failed on leased display " + cfg.preferred_connector;
    impl_->teardown();
    return false;
  }

  std::uint32_t sc_cnt = 0;
  vkGetSwapchainImagesKHR(impl_->dev, impl_->swapchain, &sc_cnt, nullptr);
  impl_->swap_images.resize(sc_cnt);
  vkGetSwapchainImagesKHR(impl_->dev, impl_->swapchain, &sc_cnt, impl_->swap_images.data());

  VkCommandPoolCreateInfo cpci{};
  cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
  cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
  cpci.queueFamilyIndex = impl_->qf_gfx;
  VkCommandBufferAllocateInfo cbai{};
  cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
  cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
  cbai.commandBufferCount = 1;

  VkSemaphoreCreateInfo sci{};
  sci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
  VkFenceCreateInfo fci{};
  fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
  fci.flags = VK_FENCE_CREATE_SIGNALED_BIT;

  if (vkCreateCommandPool(impl_->dev, &cpci, nullptr, &impl_->cmd_pool) != VK_SUCCESS) {
    impl_->status = DrmLeaseStatus::kSwapchainCreationFailed;
    impl_->teardown();
    return false;
  }
  cbai.commandPool = impl_->cmd_pool;
  if (vkAllocateCommandBuffers(impl_->dev, &cbai, &impl_->cmd) != VK_SUCCESS ||
      vkCreateSemaphore(impl_->dev, &sci, nullptr, &impl_->sem_img_avail) != VK_SUCCESS ||
      vkCreateSemaphore(impl_->dev, &sci, nullptr, &impl_->sem_blit_done) != VK_SUCCESS ||
      vkCreateFence(impl_->dev, &fci, nullptr, &impl_->fence_in_flight) != VK_SUCCESS) {
    impl_->status = DrmLeaseStatus::kSwapchainCreationFailed;
    impl_->teardown();
    return false;
  }

  impl_->active_hz = static_cast<double>(best_mode->parameters.refreshRate) * 1e-3;
  impl_->direct_active = true;
  impl_->status = DrmLeaseStatus::kActiveDirectScanout;
  char msg_buf[256];
  std::snprintf(
      msg_buf, sizeof(msg_buf),
      "Active DRM direct lease on %s:%s (%ux%u @ %.2f Hz, %s)",
      cfg.dri_card_path.c_str(), cfg.preferred_connector.c_str(),
      impl_->extent.width, impl_->extent.height, impl_->active_hz,
      impl_->present_mode_str.c_str());
  impl_->status_msg = msg_buf;
  return true;
#else
  impl_->status = DrmLeaseStatus::kLeaseAcquisitionFailed;
  impl_->status_msg = "Built without Vulkan or libdrm support";
  return false;
#endif
}

bool DrmLeasePresenter::present_composited_frame(
    const GpuImageHandle& composited_rgba,
    const Sophus::SE3d& T_world_cam_exp,
    const Sophus::SE3d& T_world_viewer_now,
    std::uint64_t t_exp_mid_us) {
  (void)T_world_cam_exp;
  (void)T_world_viewer_now;
  (void)t_exp_mid_us;

#if defined(AR_FPV_HAS_VULKAN)
  if (impl_->direct_active && composited_rgba.vk_image != 0) {
    vkWaitForFences(impl_->dev, 1, &impl_->fence_in_flight, VK_TRUE, UINT64_MAX);
    vkResetFences(impl_->dev, 1, &impl_->fence_in_flight);

    std::uint32_t img_idx = 0;
    const VkResult acq_res = vkAcquireNextImageKHR(
        impl_->dev, impl_->swapchain, UINT64_MAX, impl_->sem_img_avail, VK_NULL_HANDLE, &img_idx);
    if (acq_res != VK_SUCCESS && acq_res != VK_SUBOPTIMAL_KHR) {
      return false;
    }

    VkImage src_img = reinterpret_cast<VkImage>(composited_rgba.vk_image);
    VkImage dst_img = impl_->swap_images[img_idx];

    vkResetCommandBuffer(impl_->cmd, 0);
    VkCommandBufferBeginInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(impl_->cmd, &bi);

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
    const VkResult pres_res =
        (sub_res == VK_SUCCESS) ? vkQueuePresentKHR(impl_->queue, &pi) : sub_res;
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
