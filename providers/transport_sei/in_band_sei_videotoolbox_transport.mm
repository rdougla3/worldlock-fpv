#include "in_band_sei_videotoolbox_transport.hpp"

#include <chrono>
#include <cstdint>
#include <cstring>
#include <deque>
#include <span>
#include <vector>

#if defined(__APPLE__) && defined(AR_FPV_HAS_VULKAN)
#ifndef VK_USE_PLATFORM_METAL_EXT
#define VK_USE_PLATFORM_METAL_EXT
#endif
#include <vulkan/vulkan.h>

#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>
#import <Foundation/Foundation.h>
#import <IOSurface/IOSurface.h>
#import <Metal/Metal.h>
#import <VideoToolbox/VideoToolbox.h>
#endif

#include "sei_codec.hpp"

namespace ar_fpv {

#if defined(__APPLE__) && defined(AR_FPV_HAS_VULKAN)
namespace {

struct AnnexBNaluSpan {
  std::uint8_t nal_type = 0;
  const std::uint8_t* ptr = nullptr;
  std::size_t len = 0;
};

std::vector<AnnexBNaluSpan> split_annex_b_nalus(std::span<const std::uint8_t> au) {
  std::vector<AnnexBNaluSpan> out;
  const std::size_t n = au.size();
  std::size_t i = 0;

  auto find_sc = [&](std::size_t from, std::size_t& sc_len) -> std::size_t {
    for (std::size_t p = from; p + 3 <= n; ++p) {
      if (au[p] == 0u && au[p + 1] == 0u) {
        if (au[p + 2] == 1u) {
          sc_len = 3u;
          return p;
        }
        if (p + 4 <= n && au[p + 2] == 0u && au[p + 3] == 1u) {
          sc_len = 4u;
          return p;
        }
      }
    }
    sc_len = 0u;
    return n;
  };

  std::size_t sc_len = 0;
  i = find_sc(0, sc_len);
  while (i < n) {
    const std::size_t nal_start = i + sc_len;
    std::size_t next_sc_len = 0;
    const std::size_t next_sc = find_sc(nal_start, next_sc_len);
    if (nal_start + 2 <= next_sc) {
      AnnexBNaluSpan s{};
      s.nal_type = static_cast<std::uint8_t>((au[nal_start] >> 1u) & 0x3Fu);
      s.ptr = au.data() + nal_start;
      s.len = next_sc - nal_start;
      out.push_back(s);
    }
    i = next_sc;
    sc_len = next_sc_len;
  }
  return out;
}

std::uint32_t find_mem_type(
    VkPhysicalDevice phys,
    std::uint32_t bits,
    VkMemoryPropertyFlags req) {
  VkPhysicalDeviceMemoryProperties mp{};
  vkGetPhysicalDeviceMemoryProperties(phys, &mp);
  for (std::uint32_t i = 0; i < mp.memoryTypeCount; ++i) {
    if ((bits & (1u << i)) && ((mp.memoryTypes[i].propertyFlags & req) == req)) {
      return i;
    }
  }
  return UINT32_MAX;
}

}  // namespace
#endif

struct InBandSeiVideoToolboxTransport::Impl {
#if defined(__APPLE__) && defined(AR_FPV_HAS_VULKAN)
  VulkanMultiviewPipeline* pipeline = nullptr;
  UdpLinkEmulator* udp_source = nullptr;
  KannalaBrandtIntrinsics intr{};
  AuSeqKeyedSeiDemuxer demuxer{128};
  VideoToolboxDecodeTimings timings{};

  VkPhysicalDevice phys = VK_NULL_HANDLE;
  VkDevice dev = VK_NULL_HANDLE;
  VkQueue queue = VK_NULL_HANDLE;
  std::uint32_t qf_gfx = 0;
  bool use_zero_copy_metal = false;

  id<MTLDevice> mtl_device = nil;
  CVMetalTextureCacheRef mtl_cache = nullptr;
  CMVideoFormatDescriptionRef fmt_desc = nullptr;
  VTDecompressionSessionRef vt_session = nullptr;

  std::vector<std::uint8_t> vps;
  std::vector<std::uint8_t> sps;
  std::vector<std::uint8_t> pps;
  bool params_dirty = false;

  // Retained zero-copy Metal-imported VkImage for current active frame
  CVMetalTextureRef active_cv_mtl_tex = nullptr;
  VkImage active_zc_image = VK_NULL_HANDLE;
  VkImageView active_zc_view = VK_NULL_HANDLE;

  // Fallback staging buffer + VkImage when VK_EXT_metal_objects is unavailable
  VkCommandPool cmd_pool = VK_NULL_HANDLE;
  VkCommandBuffer cmd = VK_NULL_HANDLE;
  VkBuffer fb_staging_buf = VK_NULL_HANDLE;
  VkDeviceMemory fb_staging_mem = VK_NULL_HANDLE;
  void* fb_staging_mapped = nullptr;
  VkDeviceSize fb_staging_size = 0;
  VkImage fb_image = VK_NULL_HANDLE;
  VkDeviceMemory fb_image_mem = VK_NULL_HANDLE;
  VkImageView fb_view = VK_NULL_HANDLE;
  std::uint32_t fb_w = 0;
  std::uint32_t fb_h = 0;

  std::deque<SyncedFramePacket> ready_queue;

  void release_active_zero_copy_frame() {
    if (dev != VK_NULL_HANDLE) {
      if (active_zc_view != VK_NULL_HANDLE) {
        vkDestroyImageView(dev, active_zc_view, nullptr);
        active_zc_view = VK_NULL_HANDLE;
      }
      if (active_zc_image != VK_NULL_HANDLE) {
        vkDestroyImage(dev, active_zc_image, nullptr);
        active_zc_image = VK_NULL_HANDLE;
      }
    }
    if (active_cv_mtl_tex != nullptr) {
      CFRelease(active_cv_mtl_tex);
      active_cv_mtl_tex = nullptr;
    }
  }

  ~Impl() {
    release_active_zero_copy_frame();
    if (vt_session != nullptr) {
      VTDecompressionSessionInvalidate(vt_session);
      CFRelease(vt_session);
      vt_session = nullptr;
    }
    if (fmt_desc != nullptr) {
      CFRelease(fmt_desc);
      fmt_desc = nullptr;
    }
    if (mtl_cache != nullptr) {
      CFRelease(mtl_cache);
      mtl_cache = nullptr;
    }
    if (dev != VK_NULL_HANDLE) {
      if (pipeline) pipeline->lock_queue();
      vkDeviceWaitIdle(dev);
      if (pipeline) pipeline->unlock_queue();
      if (fb_view) vkDestroyImageView(dev, fb_view, nullptr);
      if (fb_image) vkDestroyImage(dev, fb_image, nullptr);
      if (fb_image_mem) vkFreeMemory(dev, fb_image_mem, nullptr);
      if (fb_staging_mapped && fb_staging_mem) vkUnmapMemory(dev, fb_staging_mem);
      if (fb_staging_buf) vkDestroyBuffer(dev, fb_staging_buf, nullptr);
      if (fb_staging_mem) vkFreeMemory(dev, fb_staging_mem, nullptr);
      if (cmd_pool) vkDestroyCommandPool(dev, cmd_pool, nullptr);
    }
  }

  bool ensure_vt_session() {
    if (vps.empty() || sps.empty() || pps.empty()) {
      return vt_session != nullptr;
    }
    if (!params_dirty && vt_session != nullptr) {
      return true;
    }

    if (vt_session != nullptr) {
      VTDecompressionSessionInvalidate(vt_session);
      CFRelease(vt_session);
      vt_session = nullptr;
    }
    if (fmt_desc != nullptr) {
      CFRelease(fmt_desc);
      fmt_desc = nullptr;
    }

    const std::uint8_t* param_ptrs[3] = {vps.data(), sps.data(), pps.data()};
    const std::size_t param_sizes[3] = {vps.size(), sps.size(), pps.size()};
    const OSStatus fmt_st = CMVideoFormatDescriptionCreateFromHEVCParameterSets(
        kCFAllocatorDefault, 3, param_ptrs, param_sizes, 4, nullptr, &fmt_desc);
    if (fmt_st != noErr || fmt_desc == nullptr) {
      return false;
    }

    @autoreleasepool {
      NSDictionary* pix_attrs = @{
        (NSString*)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_32BGRA),
        (NSString*)kCVPixelBufferMetalCompatibilityKey : @YES,
        (NSString*)kCVPixelBufferIOSurfacePropertiesKey : @{},
      };
      NSDictionary* dec_spec = @{
        (NSString*)
        kVTVideoDecoderSpecification_EnableHardwareAcceleratedVideoDecoder : @YES,
      };

      VTDecompressionOutputCallbackRecord cb{};
      cb.decompressionOutputCallback = &Impl::on_vt_decoded_frame;
      cb.decompressionOutputRefCon = this;

      const OSStatus sess_st = VTDecompressionSessionCreate(
          kCFAllocatorDefault,
          fmt_desc,
          (CFDictionaryRef)dec_spec,
          (CFDictionaryRef)pix_attrs,
          &cb,
          &vt_session);
      if (sess_st != noErr || vt_session == nullptr) {
        return false;
      }
      VTSessionSetProperty(vt_session, kVTDecompressionPropertyKey_RealTime, kCFBooleanTrue);
      params_dirty = false;
      return true;
    }
  }

  bool import_zero_copy_metal_bgra(CVImageBufferRef img_buf, GpuImageHandle& out_handle) {
#if defined(VK_EXT_metal_objects)
    if (!use_zero_copy_metal || mtl_cache == nullptr) return false;
    const std::size_t w = CVPixelBufferGetWidth(img_buf);
    const std::size_t h = CVPixelBufferGetHeight(img_buf);
    if (w == 0 || h == 0) return false;

    release_active_zero_copy_frame();

    CVMetalTextureRef cv_tex = nullptr;
    const CVReturn rc = CVMetalTextureCacheCreateTextureFromImage(
        kCFAllocatorDefault,
        mtl_cache,
        img_buf,
        nullptr,
        MTLPixelFormatBGRA8Unorm,
        w,
        h,
        0,
        &cv_tex);
    if (rc != kCVReturnSuccess || cv_tex == nullptr) {
      return false;
    }
    id<MTLTexture> mtl_tex = CVMetalTextureGetTexture(cv_tex);
    if (mtl_tex == nil) {
      CFRelease(cv_tex);
      return false;
    }

    VkImportMetalTextureInfoEXT import_tex{};
    import_tex.sType = VK_STRUCTURE_TYPE_IMPORT_METAL_TEXTURE_INFO_EXT;
    import_tex.plane = VK_IMAGE_ASPECT_COLOR_BIT;
    import_tex.mtlTexture = mtl_tex;

    VkImageCreateInfo ici{};
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.pNext = &import_tex;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = VK_FORMAT_B8G8R8A8_UNORM;
    ici.extent = {static_cast<std::uint32_t>(w), static_cast<std::uint32_t>(h), 1u};
    ici.mipLevels = 1u;
    ici.arrayLayers = 1u;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_SAMPLED_BIT;
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

    if (vkCreateImage(dev, &ici, nullptr, &active_zc_image) != VK_SUCCESS) {
      CFRelease(cv_tex);
      return false;
    }

    VkImageViewCreateInfo ivci{};
    ivci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    ivci.image = active_zc_image;
    ivci.viewType = VK_IMAGE_VIEW_TYPE_2D;
    ivci.format = VK_FORMAT_B8G8R8A8_UNORM;
    ivci.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    if (vkCreateImageView(dev, &ivci, nullptr, &active_zc_view) != VK_SUCCESS) {
      vkDestroyImage(dev, active_zc_image, nullptr);
      active_zc_image = VK_NULL_HANDLE;
      CFRelease(cv_tex);
      return false;
    }

    active_cv_mtl_tex = cv_tex;
    out_handle = GpuImageHandle{};
    out_handle.vk_image = reinterpret_cast<std::uint64_t>(active_zc_image);
    out_handle.vk_image_view = reinterpret_cast<std::uint64_t>(active_zc_view);
    out_handle.vk_current_layout = static_cast<std::int32_t>(VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    out_handle.width = static_cast<std::uint32_t>(w);
    out_handle.height = static_cast<std::uint32_t>(h);
    out_handle.format = VideoPixelFormat::kRgba8Unorm;
    return true;
#else
    (void)img_buf;
    (void)out_handle;
    return false;
#endif
  }

  bool upload_fallback_bgra_to_rgba(CVImageBufferRef img_buf, GpuImageHandle& out_handle) {
    const auto w = static_cast<std::uint32_t>(CVPixelBufferGetWidth(img_buf));
    const auto h = static_cast<std::uint32_t>(CVPixelBufferGetHeight(img_buf));
    if (w == 0 || h == 0) return false;
    const VkDeviceSize need = static_cast<VkDeviceSize>(w) * h * 4u;

    pipeline->lock_queue();
    if (fb_staging_size < need) {
      if (fb_staging_mapped && fb_staging_mem) vkUnmapMemory(dev, fb_staging_mem);
      if (fb_staging_buf) vkDestroyBuffer(dev, fb_staging_buf, nullptr);
      if (fb_staging_mem) vkFreeMemory(dev, fb_staging_mem, nullptr);
      fb_staging_mapped = nullptr;
      fb_staging_buf = VK_NULL_HANDLE;
      fb_staging_mem = VK_NULL_HANDLE;

      VkBufferCreateInfo bci{};
      bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
      bci.size = need;
      bci.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
      bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
      if (vkCreateBuffer(dev, &bci, nullptr, &fb_staging_buf) != VK_SUCCESS) {
        pipeline->unlock_queue();
        return false;
      }
      VkMemoryRequirements mr{};
      vkGetBufferMemoryRequirements(dev, fb_staging_buf, &mr);
      const std::uint32_t mt = find_mem_type(
          phys, mr.memoryTypeBits,
          VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
      VkMemoryAllocateInfo mai{};
      mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
      mai.allocationSize = mr.size;
      mai.memoryTypeIndex = mt;
      if (mt == UINT32_MAX || vkAllocateMemory(dev, &mai, nullptr, &fb_staging_mem) != VK_SUCCESS ||
          vkBindBufferMemory(dev, fb_staging_buf, fb_staging_mem, 0) != VK_SUCCESS ||
          vkMapMemory(dev, fb_staging_mem, 0, need, 0, &fb_staging_mapped) != VK_SUCCESS) {
        pipeline->unlock_queue();
        return false;
      }
      fb_staging_size = need;
    }

    if (fb_image == VK_NULL_HANDLE || fb_w != w || fb_h != h) {
      if (fb_view) vkDestroyImageView(dev, fb_view, nullptr);
      if (fb_image) vkDestroyImage(dev, fb_image, nullptr);
      if (fb_image_mem) vkFreeMemory(dev, fb_image_mem, nullptr);
      fb_view = VK_NULL_HANDLE;
      fb_image = VK_NULL_HANDLE;
      fb_image_mem = VK_NULL_HANDLE;

      VkImageCreateInfo ici{};
      ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
      ici.imageType = VK_IMAGE_TYPE_2D;
      ici.format = VK_FORMAT_B8G8R8A8_UNORM;
      ici.extent = {w, h, 1u};
      ici.mipLevels = 1u;
      ici.arrayLayers = 1u;
      ici.samples = VK_SAMPLE_COUNT_1_BIT;
      ici.tiling = VK_IMAGE_TILING_OPTIMAL;
      ici.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
      ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
      ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
      if (vkCreateImage(dev, &ici, nullptr, &fb_image) != VK_SUCCESS) {
        pipeline->unlock_queue();
        return false;
      }
      VkMemoryRequirements mr{};
      vkGetImageMemoryRequirements(dev, fb_image, &mr);
      const std::uint32_t mt = find_mem_type(phys, mr.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
      VkMemoryAllocateInfo mai{};
      mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
      mai.allocationSize = mr.size;
      mai.memoryTypeIndex = mt;
      if (mt == UINT32_MAX || vkAllocateMemory(dev, &mai, nullptr, &fb_image_mem) != VK_SUCCESS ||
          vkBindImageMemory(dev, fb_image, fb_image_mem, 0) != VK_SUCCESS) {
        pipeline->unlock_queue();
        return false;
      }
      VkImageViewCreateInfo ivci{};
      ivci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
      ivci.image = fb_image;
      ivci.viewType = VK_IMAGE_VIEW_TYPE_2D;
      ivci.format = VK_FORMAT_B8G8R8A8_UNORM;
      ivci.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
      if (vkCreateImageView(dev, &ivci, nullptr, &fb_view) != VK_SUCCESS) {
        pipeline->unlock_queue();
        return false;
      }
      fb_w = w;
      fb_h = h;
    }

    CVPixelBufferLockBaseAddress(img_buf, kCVPixelBufferLock_ReadOnly);
    const auto* src_base = static_cast<const std::uint8_t*>(CVPixelBufferGetBaseAddress(img_buf));
    const std::size_t stride = CVPixelBufferGetBytesPerRow(img_buf);
    auto* dst = static_cast<std::uint8_t*>(fb_staging_mapped);
    for (std::uint32_t y = 0; y < h; ++y) {
      std::memcpy(dst + static_cast<std::size_t>(y) * w * 4u, src_base + y * stride, w * 4u);
    }
    CVPixelBufferUnlockBaseAddress(img_buf, kCVPixelBufferLock_ReadOnly);

    vkResetCommandBuffer(cmd, 0);
    VkCommandBufferBeginInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &bi);

    VkImageMemoryBarrier b0{};
    b0.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    b0.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    b0.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    b0.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b0.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b0.image = fb_image;
    b0.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    b0.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    vkCmdPipelineBarrier(
        cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
        0, 0, nullptr, 0, nullptr, 1, &b0);

    VkBufferImageCopy bic{};
    bic.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    bic.imageExtent = {w, h, 1};
    vkCmdCopyBufferToImage(
        cmd, fb_staging_buf, fb_image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &bic);

    VkImageMemoryBarrier b1 = b0;
    b1.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    b1.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    b1.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    b1.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    vkCmdPipelineBarrier(
        cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
        0, 0, nullptr, 0, nullptr, 1, &b1);

    vkEndCommandBuffer(cmd);
    VkSubmitInfo si{};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cmd;
    vkQueueSubmit(queue, 1, &si, VK_NULL_HANDLE);
    vkQueueWaitIdle(queue);
    pipeline->unlock_queue();

    out_handle = GpuImageHandle{};
    out_handle.vk_image = reinterpret_cast<std::uint64_t>(fb_image);
    out_handle.vk_image_view = reinterpret_cast<std::uint64_t>(fb_view);
    out_handle.vk_current_layout = static_cast<std::int32_t>(VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    out_handle.width = w;
    out_handle.height = h;
    out_handle.format = VideoPixelFormat::kRgba8Unorm;
    return true;
  }

  static void on_vt_decoded_frame(
      void* refcon,
      void* source_frame_refcon,
      OSStatus status,
      VTDecodeInfoFlags /*info_flags*/,
      CVImageBufferRef image_buffer,
      CMTime /*pts*/,
      CMTime /*dur*/) {
    if (status != noErr || image_buffer == nullptr || refcon == nullptr) return;
    auto* self = static_cast<Impl*>(refcon);
    const auto au_seq =
        static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(source_frame_refcon));

    GpuImageHandle gpu_img{};
    if (!self->import_zero_copy_metal_bgra(image_buffer, gpu_img)) {
      if (!self->upload_fallback_bgra_to_rgba(image_buffer, gpu_img)) {
        return;
      }
    }

    const auto matched_sei = self->demuxer.take_pose_for_decoded_au(au_seq);
    SyncedFramePacket pkt{};
    pkt.image = gpu_img;
    pkt.intrinsics = self->intr;
    pkt.has_valid_sei = matched_sei.has_value();
    if (matched_sei.has_value()) {
      pkt.pose_header = *matched_sei;
    }
    pkt.host_decode_ready_us = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    self->ready_queue.push_back(pkt);
  }
#else
  VideoToolboxDecodeTimings timings{};
#endif
};

InBandSeiVideoToolboxTransport::InBandSeiVideoToolboxTransport()
    : impl_(std::make_unique<Impl>()) {}
InBandSeiVideoToolboxTransport::~InBandSeiVideoToolboxTransport() = default;

VideoToolboxDecodeTimings InBandSeiVideoToolboxTransport::last_timings() const noexcept {
  return impl_->timings;
}

bool InBandSeiVideoToolboxTransport::initialize(
    VulkanMultiviewPipeline& shared_pipeline,
    UdpLinkEmulator& udp_rx,
    const KannalaBrandtIntrinsics& intr) {
#if defined(__APPLE__) && defined(AR_FPV_HAS_VULKAN)
  const SharedVulkanVideoDevice shared = shared_pipeline.shared_video_device();
  if (shared.vk_device == 0 || shared.vk_physical_device == 0 || shared.qf_graphics < 0) {
    return false;
  }
  impl_->pipeline = &shared_pipeline;
  impl_->udp_source = &udp_rx;
  impl_->intr = intr;
  impl_->phys = reinterpret_cast<VkPhysicalDevice>(shared.vk_physical_device);
  impl_->dev = reinterpret_cast<VkDevice>(shared.vk_device);
  impl_->queue = reinterpret_cast<VkQueue>(shared.vk_graphics_queue);
  impl_->qf_gfx = static_cast<std::uint32_t>(shared.qf_graphics);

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

#if defined(VK_EXT_metal_objects)
  if (shared.has_metal_objects) {
    auto pfn_export = reinterpret_cast<PFN_vkExportMetalObjectsEXT>(
        vkGetDeviceProcAddr(impl_->dev, "vkExportMetalObjectsEXT"));
    if (pfn_export != nullptr) {
      VkExportMetalDeviceInfoEXT dev_info{};
      dev_info.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_DEVICE_INFO_EXT;
      VkExportMetalObjectsInfoEXT exp_info{};
      exp_info.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_OBJECTS_INFO_EXT;
      exp_info.pNext = &dev_info;
      pfn_export(impl_->dev, &exp_info);
      if (dev_info.mtlDevice != nil) {
        impl_->mtl_device = dev_info.mtlDevice;
        if (CVMetalTextureCacheCreate(
                kCFAllocatorDefault, nullptr, impl_->mtl_device, nullptr, &impl_->mtl_cache) ==
            kCVReturnSuccess) {
          impl_->use_zero_copy_metal = true;
        }
      }
    }
  }
#endif
  return true;
#else
  (void)shared_pipeline;
  (void)udp_rx;
  (void)intr;
  return false;
#endif
}

std::optional<SyncedFramePacket> InBandSeiVideoToolboxTransport::poll_next_frame() {
#if defined(__APPLE__) && defined(AR_FPV_HAS_VULKAN)
  if (!impl_->ready_queue.empty()) {
    SyncedFramePacket p = impl_->ready_queue.front();
    impl_->ready_queue.pop_front();
    return p;
  }
  if (impl_->udp_source == nullptr) return std::nullopt;

  for (int attempt = 0; attempt < 8 && impl_->ready_queue.empty(); ++attempt) {
    const auto raw_au = impl_->udp_source->receive_access_unit();
    if (!raw_au.has_value()) break;

    const auto t0 = std::chrono::steady_clock::now();
    const std::uint64_t au_seq = impl_->demuxer.ingest_access_unit(*raw_au);
    const auto t1 = std::chrono::steady_clock::now();
    impl_->timings.sei_demux_us = std::chrono::duration<double, std::micro>(t1 - t0).count();

    const auto nalus = split_annex_b_nalus(*raw_au);
    std::vector<std::uint8_t> avcc_slices;
    for (const auto& nalu : nalus) {
      if (nalu.nal_type == 32u) {
        impl_->vps.assign(nalu.ptr, nalu.ptr + nalu.len);
        impl_->params_dirty = true;
      } else if (nalu.nal_type == 33u) {
        impl_->sps.assign(nalu.ptr, nalu.ptr + nalu.len);
        impl_->params_dirty = true;
      } else if (nalu.nal_type == 34u) {
        impl_->pps.assign(nalu.ptr, nalu.ptr + nalu.len);
        impl_->params_dirty = true;
      } else if (nalu.nal_type <= 31u) {
        const auto sz = static_cast<std::uint32_t>(nalu.len);
        avcc_slices.push_back(static_cast<std::uint8_t>((sz >> 24u) & 0xFFu));
        avcc_slices.push_back(static_cast<std::uint8_t>((sz >> 16u) & 0xFFu));
        avcc_slices.push_back(static_cast<std::uint8_t>((sz >> 8u) & 0xFFu));
        avcc_slices.push_back(static_cast<std::uint8_t>(sz & 0xFFu));
        avcc_slices.insert(avcc_slices.end(), nalu.ptr, nalu.ptr + nalu.len);
      }
    }

    if (avcc_slices.empty() || !impl_->ensure_vt_session()) {
      continue;
    }

    CMBlockBufferRef block_buf = nullptr;
    if (CMBlockBufferCreateWithMemoryBlock(
            kCFAllocatorDefault,
            avcc_slices.data(),
            avcc_slices.size(),
            kCFAllocatorNull,
            nullptr,
            0,
            avcc_slices.size(),
            0,
            &block_buf) != kCMBlockBufferNoErr ||
        block_buf == nullptr) {
      continue;
    }

    const std::size_t sample_size = avcc_slices.size();
    CMSampleBufferRef sample_buf = nullptr;
    if (CMSampleBufferCreateReady(
            kCFAllocatorDefault,
            block_buf,
            impl_->fmt_desc,
            1,
            0,
            nullptr,
            1,
            &sample_size,
            &sample_buf) == noErr &&
        sample_buf != nullptr) {
      VTDecodeInfoFlags info_out = 0;
      VTDecompressionSessionDecodeFrame(
          impl_->vt_session,
          sample_buf,
          kVTDecodeFrame_1xRealTimePlayback,
          reinterpret_cast<void*>(static_cast<std::uintptr_t>(au_seq)),
          &info_out);
      VTDecompressionSessionWaitForAsynchronousFrames(impl_->vt_session);
      CFRelease(sample_buf);
    }
    CFRelease(block_buf);
    const auto t2 = std::chrono::steady_clock::now();
    impl_->timings.vt_decode_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
  }

  if (!impl_->ready_queue.empty()) {
    SyncedFramePacket p = impl_->ready_queue.front();
    impl_->ready_queue.pop_front();
    return p;
  }
#endif
  return std::nullopt;
}

}  // namespace ar_fpv
