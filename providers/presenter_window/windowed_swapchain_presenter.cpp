#include "windowed_swapchain_presenter.hpp"

#include <algorithm>
#include <vector>

#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
#define GLFW_INCLUDE_VULKAN
#include <GLFW/glfw3.h>
#endif

namespace ar_fpv {

struct WindowedSwapchainPresenter::Impl {
  std::uint64_t presented_frames = 0;
  bool window_active = false;
  std::string present_mode_str = "HEADLESS";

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
#endif

  ~Impl() {
#if defined(AR_FPV_HAS_VULKAN) && defined(AR_FPV_HAS_GLFW)
    if (window_active && dev != VK_NULL_HANDLE) {
      if (pipeline) pipeline->lock_queue();
      vkDeviceWaitIdle(dev);
      if (pipeline) pipeline->unlock_queue();

      if (fence_in_flight) vkDestroyFence(dev, fence_in_flight, nullptr);
      if (sem_blit_done) vkDestroySemaphore(dev, sem_blit_done, nullptr);
      if (sem_img_avail) vkDestroySemaphore(dev, sem_img_avail, nullptr);
      if (cmd_pool) vkDestroyCommandPool(dev, cmd_pool, nullptr);
      if (swapchain) vkDestroySwapchainKHR(dev, swapchain, nullptr);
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
};

WindowedSwapchainPresenter::WindowedSwapchainPresenter() : impl_(std::make_unique<Impl>()) {}
WindowedSwapchainPresenter::~WindowedSwapchainPresenter() = default;

std::uint64_t WindowedSwapchainPresenter::presented_frames() const noexcept {
  return impl_->presented_frames;
}

std::string WindowedSwapchainPresenter::active_present_mode_name() const {
  return impl_->present_mode_str;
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

  impl_->window = glfwCreateWindow(
      static_cast<int>(width), static_cast<int>(height), window_title, nullptr, nullptr);
  if (!impl_->window) {
    glfwTerminate();
    return false;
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

  if (vkCreateSwapchainKHR(impl_->dev, &scci, nullptr, &impl_->swapchain) != VK_SUCCESS) {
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
