#include "vulkan_roi_compute_dispatcher.hpp"

#include <vulkan/vulkan.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <mutex>
#include <string_view>

#include "micro_quad_default_weights.hpp"

#if defined(AR_FPV_HAS_EMBEDDED_PEER_SPV)
#include "embedded_peer_roi_shaders.hpp"
#endif

namespace ar_fpv {
namespace {

struct alignas(16) RoiComputeParamsStd140 {
  Eigen::Matrix4f R_prev_from_curr = Eigen::Matrix4f::Identity();
  float intr_f_c[4]{611.15f, 611.15f, 640.0f, 360.0f};
  float intr_k[4]{0.0f, 0.0f, 0.0f, 0.0f};
  std::int32_t roi_rect[4]{0, 0, 64, 64};
  std::int32_t img_flags[4]{1280, 720, 0, 8};
  float beacon_dir_thresh[4]{0.70710678f, 0.70710678f, 0.14f, 0.22f};
  float beacon_luma_glint[4]{0.22f, 0.96f, 0.09f, 1.0f};
  float gates[4]{8.0f, 1.85f, 0.36f, 6.0f};
};
static_assert(sizeof(RoiComputeParamsStd140) == 176);

std::vector<std::uint32_t> load_spv_words(const std::string& path) {
  std::ifstream ifs(path, std::ios::binary | std::ios::ate);
  if (!ifs) return {};
  const std::streamsize sz = ifs.tellg();
  if (sz <= 0 || (sz % 4) != 0) return {};
  std::vector<std::uint32_t> words(static_cast<std::size_t>(sz) / 4u);
  ifs.seekg(0);
  ifs.read(reinterpret_cast<char*>(words.data()), sz);
  return words;
}

}  // namespace

struct VulkanRoiComputeDispatcher::Impl {
  bool owns_device = false;
  bool initialized = false;
  VkInstance instance = VK_NULL_HANDLE;
  VkPhysicalDevice phys = VK_NULL_HANDLE;
  VkDevice dev = VK_NULL_HANDLE;
  VkQueue queue = VK_NULL_HANDLE;
  int qf_idx = -1;
  float timestamp_period_ns = 1.0f;

  std::function<void()> ext_lock;
  std::function<void()> ext_unlock;
  mutable std::mutex local_mu;
  double last_gpu_ms = 0.0;

  VkCommandPool cmd_pool = VK_NULL_HANDLE;
  VkCommandBuffer cmd = VK_NULL_HANDLE;
  VkQueryPool query_pool = VK_NULL_HANDLE;

  struct BufferAlloc {
    VkBuffer buf = VK_NULL_HANDLE;
    VkDeviceMemory mem = VK_NULL_HANDLE;
    void* mapped = nullptr;
    VkDeviceSize size = 0;
  };
  struct ImageSlot {
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory mem = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    std::uint32_t w = 0;
    std::uint32_t h = 0;
  };

  VkSampler linear_sampler = VK_NULL_HANDLE;
  VkSamplerYcbcrConversion ycbcr_narrow = VK_NULL_HANDLE;
  VkSampler sampler_nv12_narrow = VK_NULL_HANDLE;
  VkSamplerYcbcrConversion ycbcr_full = VK_NULL_HANDLE;
  VkSampler sampler_nv12_full = VK_NULL_HANDLE;

  // Format index: 0 = RGBA8, 1 = NV12 BT.709 Narrow, 2 = NV12 BT.709 Full
  std::array<VkDescriptorSetLayout, 3> dsl{};
  std::array<VkPipelineLayout, 3> pipe_layout{};
  std::array<VkPipeline, 3> pipe_beacon{};
  std::array<VkPipeline, 3> pipe_motion{};
  std::array<VkPipeline, 3> pipe_cnn{};
  VkDescriptorPool desc_pool = VK_NULL_HANDLE;
  std::array<VkDescriptorSet, 3> ds{};

  BufferAlloc weights_buf{};
  BufferAlloc scratch_buf{};
  BufferAlloc result_buf{};
  BufferAlloc params_ubo{};
  BufferAlloc upload_staging{};
  std::array<ImageSlot, 2> rgba_slots{};
  ImageSlot dummy_rgba{};

  std::uint32_t find_mem_type(std::uint32_t bits, VkMemoryPropertyFlags props) const {
    VkPhysicalDeviceMemoryProperties mp{};
    vkGetPhysicalDeviceMemoryProperties(phys, &mp);
    for (std::uint32_t i = 0; i < mp.memoryTypeCount; ++i) {
      if ((bits & (1u << i)) && ((mp.memoryTypes[i].propertyFlags & props) == props)) {
        return i;
      }
    }
    return UINT32_MAX;
  }

  bool create_buf(VkDeviceSize sz, VkBufferUsageFlags usage, VkMemoryPropertyFlags props, BufferAlloc& b) {
    VkBufferCreateInfo bci{};
    bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bci.size = sz;
    bci.usage = usage;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateBuffer(dev, &bci, nullptr, &b.buf) != VK_SUCCESS) return false;
    VkMemoryRequirements mr{};
    vkGetBufferMemoryRequirements(dev, b.buf, &mr);
    const std::uint32_t mt = find_mem_type(mr.memoryTypeBits, props);
    if (mt == UINT32_MAX) return false;
    VkMemoryAllocateInfo mai{};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = mr.size;
    mai.memoryTypeIndex = mt;
    if (vkAllocateMemory(dev, &mai, nullptr, &b.mem) != VK_SUCCESS) return false;
    if (vkBindBufferMemory(dev, b.buf, b.mem, 0) != VK_SUCCESS) return false;
    b.size = sz;
    if (props & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) {
      if (vkMapMemory(dev, b.mem, 0, sz, 0, &b.mapped) != VK_SUCCESS) return false;
    }
    return true;
  }

  void destroy_buf(BufferAlloc& b) {
    if (!dev) return;
    if (b.mapped) {
      vkUnmapMemory(dev, b.mem);
      b.mapped = nullptr;
    }
    if (b.buf) {
      vkDestroyBuffer(dev, b.buf, nullptr);
      b.buf = VK_NULL_HANDLE;
    }
    if (b.mem) {
      vkFreeMemory(dev, b.mem, nullptr);
      b.mem = VK_NULL_HANDLE;
    }
  }

  void destroy_slot(ImageSlot& s) {
    if (!dev) return;
    if (s.view) vkDestroyImageView(dev, s.view, nullptr);
    if (s.image) vkDestroyImage(dev, s.image, nullptr);
    if (s.mem) vkFreeMemory(dev, s.mem, nullptr);
    s = ImageSlot{};
  }

  bool ensure_rgba_slot(ImageSlot& s, std::uint32_t w, std::uint32_t h) {
    if (s.image != VK_NULL_HANDLE && s.w == w && s.h == h) return true;
    destroy_slot(s);
    VkImageCreateInfo ici{};
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = VK_FORMAT_R8G8B8A8_UNORM;
    ici.extent = {w, h, 1};
    ici.mipLevels = 1;
    ici.arrayLayers = 1;
    ici.samples = VK_SAMPLE_COUNT_1_BIT;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (vkCreateImage(dev, &ici, nullptr, &s.image) != VK_SUCCESS) return false;
    VkMemoryRequirements mr{};
    vkGetImageMemoryRequirements(dev, s.image, &mr);
    const std::uint32_t mt = find_mem_type(mr.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (mt == UINT32_MAX) return false;
    VkMemoryAllocateInfo mai{};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = mr.size;
    mai.memoryTypeIndex = mt;
    if (vkAllocateMemory(dev, &mai, nullptr, &s.mem) != VK_SUCCESS) return false;
    if (vkBindImageMemory(dev, s.image, s.mem, 0) != VK_SUCCESS) return false;

    VkImageViewCreateInfo ivci{};
    ivci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    ivci.image = s.image;
    ivci.viewType = VK_IMAGE_VIEW_TYPE_2D;
    ivci.format = VK_FORMAT_R8G8B8A8_UNORM;
    ivci.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    if (vkCreateImageView(dev, &ivci, nullptr, &s.view) != VK_SUCCESS) return false;
    s.w = w;
    s.h = h;
    return true;
  }

  VkShaderModule create_shader_mod(const std::string& spv_dir, std::string_view spv_filename) {
    std::vector<std::uint32_t> disk_words;
    std::span<const std::uint32_t> code_span{};
    if (!spv_dir.empty()) {
      disk_words = load_spv_words(spv_dir + "/" + std::string(spv_filename));
      if (!disk_words.empty()) {
        code_span = disk_words;
      }
    }
#if defined(AR_FPV_HAS_EMBEDDED_PEER_SPV)
    if (code_span.empty()) {
      code_span = embedded_spv::lookup_peer_roi_shader_spv(spv_filename);
    }
#endif
    if (code_span.empty()) return VK_NULL_HANDLE;
    VkShaderModuleCreateInfo smci{};
    smci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    smci.codeSize = code_span.size() * sizeof(std::uint32_t);
    smci.pCode = code_span.data();
    VkShaderModule mod = VK_NULL_HANDLE;
    if (vkCreateShaderModule(dev, &smci, nullptr, &mod) != VK_SUCCESS) return VK_NULL_HANDLE;
    return mod;
  }

  bool setup_resources(const std::string& spv_dir, bool enable_ycbcr) {
    VkPhysicalDeviceProperties props{};
    vkGetPhysicalDeviceProperties(phys, &props);
    timestamp_period_ns = props.limits.timestampPeriod;

    VkCommandPoolCreateInfo cpci{};
    cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    cpci.queueFamilyIndex = static_cast<std::uint32_t>(qf_idx);
    if (vkCreateCommandPool(dev, &cpci, nullptr, &cmd_pool) != VK_SUCCESS) return false;

    VkCommandBufferAllocateInfo cbai{};
    cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    cbai.commandPool = cmd_pool;
    cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbai.commandBufferCount = 1;
    if (vkAllocateCommandBuffers(dev, &cbai, &cmd) != VK_SUCCESS) return false;

    VkQueryPoolCreateInfo qpci{};
    qpci.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
    qpci.queryType = VK_QUERY_TYPE_TIMESTAMP;
    qpci.queryCount = 2;
    if (vkCreateQueryPool(dev, &qpci, nullptr, &query_pool) != VK_SUCCESS) return false;

    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = VK_FILTER_LINEAR;
    sci.minFilter = VK_FILTER_LINEAR;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    if (vkCreateSampler(dev, &sci, nullptr, &linear_sampler) != VK_SUCCESS) return false;

    if (enable_ycbcr) {
      auto make_ycbcr = [&](VkSamplerYcbcrRange rng,
                            VkSamplerYcbcrConversion& conv,
                            VkSampler& samp) -> bool {
        VkSamplerYcbcrConversionCreateInfo yci{};
        yci.sType = VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_CREATE_INFO;
        yci.format = VK_FORMAT_G8_B8R8_2PLANE_420_UNORM;
        yci.ycbcrModel = VK_SAMPLER_YCBCR_MODEL_CONVERSION_YCBCR_709;
        yci.ycbcrRange = rng;
        yci.xChromaOffset = VK_CHROMA_LOCATION_MIDPOINT;
        yci.yChromaOffset = VK_CHROMA_LOCATION_MIDPOINT;
        yci.chromaFilter = VK_FILTER_LINEAR;
        if (vkCreateSamplerYcbcrConversion(dev, &yci, nullptr, &conv) != VK_SUCCESS) return false;
        VkSamplerYcbcrConversionInfo yinfo{};
        yinfo.sType = VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_INFO;
        yinfo.conversion = conv;
        VkSamplerCreateInfo ysci = sci;
        ysci.pNext = &yinfo;
        return vkCreateSampler(dev, &ysci, nullptr, &samp) == VK_SUCCESS;
      };
      make_ycbcr(VK_SAMPLER_YCBCR_RANGE_ITU_NARROW, ycbcr_narrow, sampler_nv12_narrow);
      make_ycbcr(VK_SAMPLER_YCBCR_RANGE_ITU_FULL, ycbcr_full, sampler_nv12_full);
    }

    const VkMemoryPropertyFlags host_coh =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    if (!create_buf(
            kMicroQuadCnnWeightCount * sizeof(float),
            VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
            host_coh,
            weights_buf) ||
        !create_buf(
            131072u * sizeof(float),
            VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
            scratch_buf) ||
        !create_buf(
            16u * sizeof(float),
            VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
            host_coh,
            result_buf) ||
        !create_buf(
            sizeof(RoiComputeParamsStd140),
            VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
            host_coh,
            params_ubo)) {
      return false;
    }

    const auto& def_w = default_micro_quad_cnn_weights();
    std::memcpy(weights_buf.mapped, def_w.data(), def_w.size() * sizeof(float));

    // Create 4x4 dummy RGBA8 image so unused prev_video bindings always have a valid view
    if (!ensure_rgba_slot(dummy_rgba, 4, 4)) return false;
    {
      lock_q();
      VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
      bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
      vkBeginCommandBuffer(cmd, &bi);
      VkImageMemoryBarrier bar{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
      bar.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
      bar.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
      bar.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
      bar.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
      bar.image = dummy_rgba.image;
      bar.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
      bar.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
      vkCmdPipelineBarrier(
          cmd,
          VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          0, 0, nullptr, 0, nullptr, 1, &bar);
      vkEndCommandBuffer(cmd);
      VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
      si.commandBufferCount = 1;
      si.pCommandBuffers = &cmd;
      vkQueueSubmit(queue, 1, &si, VK_NULL_HANDLE);
      vkQueueWaitIdle(queue);
      unlock_q();
    }

    VkShaderModule sm_beacon = create_shader_mod(spv_dir, "roi_chrominance_beacon.comp.spv");
    VkShaderModule sm_motion = create_shader_mod(spv_dir, "roi_ego_motion_contrast.comp.spv");
    VkShaderModule sm_cnn = create_shader_mod(spv_dir, "roi_micro_heatmap_cnn.comp.spv");
    if (!sm_beacon || !sm_motion || !sm_cnn) {
      if (sm_beacon) vkDestroyShaderModule(dev, sm_beacon, nullptr);
      if (sm_motion) vkDestroyShaderModule(dev, sm_motion, nullptr);
      if (sm_cnn) vkDestroyShaderModule(dev, sm_cnn, nullptr);
      return false;
    }

    const int max_fmt = (sampler_nv12_narrow && sampler_nv12_full) ? 3 : 1;
    for (int f = 0; f < max_fmt; ++f) {
      VkSampler imm = VK_NULL_HANDLE;
      if (f == 1) imm = sampler_nv12_narrow;
      else if (f == 2) imm = sampler_nv12_full;

      std::array<VkDescriptorSetLayoutBinding, 6> b{};
      b[0] = {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, imm ? &imm : nullptr};
      b[1] = {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, imm ? &imm : nullptr};
      b[2] = {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
      b[3] = {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
      b[4] = {4, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
      b[5] = {5, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};

      VkDescriptorSetLayoutCreateInfo dslci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
      dslci.bindingCount = static_cast<std::uint32_t>(b.size());
      dslci.pBindings = b.data();
      if (vkCreateDescriptorSetLayout(dev, &dslci, nullptr, &dsl[f]) != VK_SUCCESS) return false;

      VkPipelineLayoutCreateInfo plci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
      plci.setLayoutCount = 1;
      plci.pSetLayouts = &dsl[f];
      if (vkCreatePipelineLayout(dev, &plci, nullptr, &pipe_layout[f]) != VK_SUCCESS) return false;

      auto make_cpipe = [&](VkShaderModule sm, VkPipeline& out_p) -> bool {
        VkComputePipelineCreateInfo cp{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
        cp.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
                    VK_SHADER_STAGE_COMPUTE_BIT, sm, "main", nullptr};
        cp.layout = pipe_layout[f];
        return vkCreateComputePipelines(dev, VK_NULL_HANDLE, 1, &cp, nullptr, &out_p) == VK_SUCCESS;
      };
      if (!make_cpipe(sm_beacon, pipe_beacon[f]) ||
          !make_cpipe(sm_motion, pipe_motion[f]) ||
          !make_cpipe(sm_cnn, pipe_cnn[f])) {
        return false;
      }
    }

    vkDestroyShaderModule(dev, sm_beacon, nullptr);
    vkDestroyShaderModule(dev, sm_motion, nullptr);
    vkDestroyShaderModule(dev, sm_cnn, nullptr);

    std::array<VkDescriptorPoolSize, 3> psz = {{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 12},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 12},
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 6},
    }};
    VkDescriptorPoolCreateInfo dpci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    dpci.maxSets = 3;
    dpci.poolSizeCount = static_cast<std::uint32_t>(psz.size());
    dpci.pPoolSizes = psz.data();
    if (vkCreateDescriptorPool(dev, &dpci, nullptr, &desc_pool) != VK_SUCCESS) return false;

    for (int f = 0; f < max_fmt; ++f) {
      VkDescriptorSetAllocateInfo dsai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
      dsai.descriptorPool = desc_pool;
      dsai.descriptorSetCount = 1;
      dsai.pSetLayouts = &dsl[f];
      if (vkAllocateDescriptorSets(dev, &dsai, &ds[f]) != VK_SUCCESS) return false;

      VkDescriptorBufferInfo bi_w{weights_buf.buf, 0, weights_buf.size};
      VkDescriptorBufferInfo bi_s{scratch_buf.buf, 0, scratch_buf.size};
      VkDescriptorBufferInfo bi_r{result_buf.buf, 0, result_buf.size};
      VkDescriptorBufferInfo bi_u{params_ubo.buf, 0, params_ubo.size};

      std::array<VkWriteDescriptorSet, 4> wr{};
      for (int i = 0; i < 4; ++i) {
        wr[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        wr[i].dstSet = ds[f];
        wr[i].dstBinding = static_cast<std::uint32_t>(2 + i);
        wr[i].descriptorCount = 1;
        wr[i].descriptorType = (i < 3) ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER
                                       : VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
      }
      wr[0].pBufferInfo = &bi_w;
      wr[1].pBufferInfo = &bi_s;
      wr[2].pBufferInfo = &bi_r;
      wr[3].pBufferInfo = &bi_u;
      vkUpdateDescriptorSets(dev, 4, wr.data(), 0, nullptr);
    }

    initialized = true;
    return true;
  }

  void lock_q() const {
    local_mu.lock();
    if (ext_lock) ext_lock();
  }

  void unlock_q() const {
    if (ext_unlock) ext_unlock();
    local_mu.unlock();
  }

  void teardown() {
    if (!dev) return;
    lock_q();
    vkQueueWaitIdle(queue);
    unlock_q();

    destroy_slot(dummy_rgba);
    for (auto& s : rgba_slots) destroy_slot(s);
    destroy_buf(upload_staging);
    destroy_buf(params_ubo);
    destroy_buf(result_buf);
    destroy_buf(scratch_buf);
    destroy_buf(weights_buf);

    if (desc_pool) vkDestroyDescriptorPool(dev, desc_pool, nullptr);
    for (int f = 0; f < 3; ++f) {
      if (pipe_beacon[f]) vkDestroyPipeline(dev, pipe_beacon[f], nullptr);
      if (pipe_motion[f]) vkDestroyPipeline(dev, pipe_motion[f], nullptr);
      if (pipe_cnn[f]) vkDestroyPipeline(dev, pipe_cnn[f], nullptr);
      if (pipe_layout[f]) vkDestroyPipelineLayout(dev, pipe_layout[f], nullptr);
      if (dsl[f]) vkDestroyDescriptorSetLayout(dev, dsl[f], nullptr);
    }
    if (sampler_nv12_narrow) vkDestroySampler(dev, sampler_nv12_narrow, nullptr);
    if (sampler_nv12_full) vkDestroySampler(dev, sampler_nv12_full, nullptr);
    if (ycbcr_narrow) vkDestroySamplerYcbcrConversion(dev, ycbcr_narrow, nullptr);
    if (ycbcr_full) vkDestroySamplerYcbcrConversion(dev, ycbcr_full, nullptr);
    if (linear_sampler) vkDestroySampler(dev, linear_sampler, nullptr);
    if (query_pool) vkDestroyQueryPool(dev, query_pool, nullptr);
    if (cmd_pool) vkDestroyCommandPool(dev, cmd_pool, nullptr);

    if (owns_device) {
      vkDestroyDevice(dev, nullptr);
      if (instance) vkDestroyInstance(instance, nullptr);
    }
    dev = VK_NULL_HANDLE;
    instance = VK_NULL_HANDLE;
    initialized = false;
  }

  std::optional<RoiCentroidObservation> run_dispatch(
      int plugin_kind,  // 0 = beacon, 1 = motion, 2 = cnn
      const RoiFrameContext& ctx,
      const GpuImageHandle& curr_img,
      const GpuImageHandle* prev_img) {
    if (!initialized || !ctx.roi.in_front_and_in_fov || ctx.roi.occluded_by_static_mesh ||
        (curr_img.vk_image_view == 0 && curr_img.vk_image == 0) ||
        ctx.roi.width < 4 || ctx.roi.height < 4) {
      return RoiCentroidObservation{};
    }

    int fmt_idx = 0;
    if (curr_img.format == VideoPixelFormat::kNv12Bt709Narrow) fmt_idx = 1;
    else if (curr_img.format == VideoPixelFormat::kNv12Bt709Full) fmt_idx = 2;
    if (!ds[fmt_idx]) return std::nullopt;

    VkPipeline pipe = VK_NULL_HANDLE;
    if (plugin_kind == 0) pipe = pipe_beacon[fmt_idx];
    else if (plugin_kind == 1) pipe = pipe_motion[fmt_idx];
    else pipe = pipe_cnn[fmt_idx];
    if (!pipe) return std::nullopt;

    RoiComputeParamsStd140 ubo{};
    if (ctx.has_prev_ego_pose) {
      const Sophus::SE3d T_wc_curr = FramePoseHeader::from_wire_pose(ctx.curr_ego_pose.T_world_cam);
      const Sophus::SE3d T_wc_prev = FramePoseHeader::from_wire_pose(ctx.prev_ego_pose.T_world_cam);
      const Eigen::Matrix3f R_pc =
          (T_wc_prev.so3().inverse().matrix() * T_wc_curr.so3().matrix()).cast<float>();
      ubo.R_prev_from_curr.block<3, 3>(0, 0) = R_pc;
    }
    ubo.intr_f_c[0] = static_cast<float>(ctx.intrinsics.fx);
    ubo.intr_f_c[1] = static_cast<float>(ctx.intrinsics.fy);
    ubo.intr_f_c[2] = static_cast<float>(ctx.intrinsics.cx);
    ubo.intr_f_c[3] = static_cast<float>(ctx.intrinsics.cy);
    for (int i = 0; i < 4; ++i) ubo.intr_k[i] = static_cast<float>(ctx.intrinsics.k[i]);

    const int rw = std::min(ctx.roi.width, 192);
    const int rh = std::min(ctx.roi.height, 192);
    ubo.roi_rect[0] = ctx.roi.x0;
    ubo.roi_rect[1] = ctx.roi.y0;
    ubo.roi_rect[2] = rw;
    ubo.roi_rect[3] = rh;

    const bool use_strobe =
        (plugin_kind == 0) &&
        (ctx.strobe_mode == ChrominanceStrobeMode::kFrameAlternatingStrobe) &&
        ctx.has_prev_ego_pose && (prev_img != nullptr && prev_img->vk_image_view != 0);
    const int cluster_r = (plugin_kind == 0)
                              ? std::clamp(static_cast<int>(std::ceil(2.35 * ctx.roi.expected_quad_radius_px)) + 4, 5, 128)
                              : std::clamp(static_cast<int>(std::ceil(2.20 * ctx.roi.expected_quad_radius_px)) + 4, 6, 48);
    const int ring_r = std::clamp(
        static_cast<int>(std::round(1.35 * ctx.roi.expected_quad_radius_px)), 3, 18);

    ubo.img_flags[0] = static_cast<std::int32_t>(curr_img.width);
    ubo.img_flags[1] = static_cast<std::int32_t>(curr_img.height);
    ubo.img_flags[2] = use_strobe ? 1 : 0;
    ubo.img_flags[3] = cluster_r;

    ubo.beacon_dir_thresh[0] = ctx.beacon_preset.cb_dir;
    ubo.beacon_dir_thresh[1] = ctx.beacon_preset.cr_dir;
    ubo.beacon_dir_thresh[2] = ctx.beacon_preset.min_chroma_proj;
    ubo.beacon_dir_thresh[3] = ctx.beacon_preset.max_ortho_chroma;

    const bool curr_on =
        ((ctx.curr_ego_pose.frame_id % 2ULL) == static_cast<std::uint64_t>(ctx.expected_strobe_on_parity));
    ubo.beacon_luma_glint[0] = ctx.beacon_preset.min_luma;
    ubo.beacon_luma_glint[1] = ctx.beacon_preset.glint_luma_ceil;
    ubo.beacon_luma_glint[2] = ctx.beacon_preset.glint_min_chroma;
    ubo.beacon_luma_glint[3] = curr_on ? +1.0f : -1.0f;

    ubo.gates[0] = static_cast<float>(ctx.roi.expected_quad_radius_px);
    ubo.gates[1] = static_cast<float>(ctx.min_psr);
    ubo.gates[2] = 0.36f;
    ubo.gates[3] = static_cast<float>(ring_r);

    lock_q();
    std::memcpy(params_ubo.mapped, &ubo, sizeof(ubo));
    std::memset(result_buf.mapped, 0, 16u * sizeof(float));

    VkImageView temp_curr_nv12_view = VK_NULL_HANDLE;
    VkImageView curr_view = reinterpret_cast<VkImageView>(curr_img.vk_image_view);
    if (curr_view == VK_NULL_HANDLE && curr_img.vk_image != 0 && fmt_idx > 0) {
      VkSamplerYcbcrConversionInfo yinfo{VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_INFO};
      yinfo.conversion = (fmt_idx == 2) ? ycbcr_full : ycbcr_narrow;
      VkImageViewCreateInfo ivci{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      ivci.pNext = &yinfo;
      ivci.image = reinterpret_cast<VkImage>(curr_img.vk_image);
      ivci.viewType = VK_IMAGE_VIEW_TYPE_2D;
      ivci.format = VK_FORMAT_G8_B8R8_2PLANE_420_UNORM;
      ivci.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
      if (vkCreateImageView(dev, &ivci, nullptr, &temp_curr_nv12_view) != VK_SUCCESS) {
        unlock_q();
        return std::nullopt;
      }
      curr_view = temp_curr_nv12_view;
    }
    if (curr_view == VK_NULL_HANDLE) {
      unlock_q();
      return std::nullopt;
    }

    const VkImageView prev_view =
        (prev_img != nullptr && prev_img->vk_image_view != 0 && prev_img->format == curr_img.format)
            ? reinterpret_cast<VkImageView>(prev_img->vk_image_view)
            : ((fmt_idx == 0) ? dummy_rgba.view : curr_view);

    const VkSampler desc_samp = (fmt_idx == 0) ? linear_sampler : VK_NULL_HANDLE;
    VkDescriptorImageInfo ii_curr{desc_samp, curr_view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo ii_prev{desc_samp, prev_view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    std::array<VkWriteDescriptorSet, 2> iwr{};
    for (int i = 0; i < 2; ++i) {
      iwr[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
      iwr[i].dstSet = ds[fmt_idx];
      iwr[i].dstBinding = static_cast<std::uint32_t>(i);
      iwr[i].descriptorCount = 1;
      iwr[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
      iwr[i].pImageInfo = (i == 0) ? &ii_curr : &ii_prev;
    }
    vkUpdateDescriptorSets(dev, 2, iwr.data(), 0, nullptr);

    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &bi);
    vkCmdResetQueryPool(cmd, query_pool, 0, 2);
    vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, query_pool, 0);

    // Transition curr_img to SHADER_READ_ONLY_OPTIMAL if needed (restoring layout only if not already read-only)
    const VkImage raw_vk_img = reinterpret_cast<VkImage>(curr_img.vk_image);
    const bool need_layout_xform =
        (raw_vk_img != VK_NULL_HANDLE) &&
        (curr_img.vk_current_layout != VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) &&
        (curr_img.vk_current_layout != 0);
    if (need_layout_xform) {
      VkImageMemoryBarrier b_in{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
      b_in.oldLayout = static_cast<VkImageLayout>(curr_img.vk_current_layout);
      b_in.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
      b_in.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
      b_in.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
      b_in.image = raw_vk_img;
      b_in.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
      b_in.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT;
      b_in.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
      vkCmdPipelineBarrier(
          cmd,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          0, 0, nullptr, 0, nullptr, 1, &b_in);
    }

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipe);
    vkCmdBindDescriptorSets(
        cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipe_layout[fmt_idx], 0, 1, &ds[fmt_idx], 0, nullptr);
    vkCmdDispatch(cmd, 1, 1, 1);

    VkBufferMemoryBarrier out_bar{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
    out_bar.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    out_bar.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    out_bar.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    out_bar.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    out_bar.buffer = result_buf.buf;
    out_bar.offset = 0;
    out_bar.size = result_buf.size;
    vkCmdPipelineBarrier(
        cmd,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
        VK_PIPELINE_STAGE_HOST_BIT,
        0, 0, nullptr, 1, &out_bar, 0, nullptr);

    if (need_layout_xform) {
      VkImageMemoryBarrier b_out{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
      b_out.oldLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
      b_out.newLayout = static_cast<VkImageLayout>(curr_img.vk_current_layout);
      b_out.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
      b_out.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
      b_out.image = raw_vk_img;
      b_out.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
      b_out.srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
      b_out.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT;
      vkCmdPipelineBarrier(
          cmd,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          0, 0, nullptr, 0, nullptr, 1, &b_out);
    }

    vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, query_pool, 1);
    vkEndCommandBuffer(cmd);

    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cmd;
    VkSemaphore wait_sem = reinterpret_cast<VkSemaphore>(curr_img.vk_timeline_semaphore);
    std::uint64_t wait_val = curr_img.vk_wait_value;
    VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
    VkTimelineSemaphoreSubmitInfo tssi{VK_STRUCTURE_TYPE_TIMELINE_SEMAPHORE_SUBMIT_INFO};
    if (wait_sem != VK_NULL_HANDLE && wait_val > 0) {
      tssi.waitSemaphoreValueCount = 1;
      tssi.pWaitSemaphoreValues = &wait_val;
      si.pNext = &tssi;
      si.waitSemaphoreCount = 1;
      si.pWaitSemaphores = &wait_sem;
      si.pWaitDstStageMask = &wait_stage;
    }

    if (vkQueueSubmit(queue, 1, &si, VK_NULL_HANDLE) != VK_SUCCESS) {
      if (temp_curr_nv12_view) vkDestroyImageView(dev, temp_curr_nv12_view, nullptr);
      unlock_q();
      return std::nullopt;
    }
    vkQueueWaitIdle(queue);
    if (temp_curr_nv12_view) vkDestroyImageView(dev, temp_curr_nv12_view, nullptr);

    std::uint64_t ts[2]{0, 0};
    if (vkGetQueryPoolResults(
            dev, query_pool, 0, 2, sizeof(ts), ts, sizeof(std::uint64_t),
            VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT) == VK_SUCCESS &&
        ts[1] >= ts[0]) {
      last_gpu_ms = static_cast<double>(ts[1] - ts[0]) * static_cast<double>(timestamp_period_ns) * 1e-6;
    }

    float res[6]{};
    std::memcpy(res, result_buf.mapped, sizeof(res));
    unlock_q();

    RoiCentroidObservation obs{};
    obs.valid = (res[0] > 0.5f);
    obs.u_px = static_cast<double>(res[1]);
    obs.v_px = static_cast<double>(res[2]);
    obs.sigma_px = static_cast<double>(res[3]);
    obs.confidence = static_cast<double>(res[4]);
    obs.peak_to_sidelobe_ratio = static_cast<double>(res[5]);
    return obs;
  }
};

VulkanRoiComputeDispatcher::VulkanRoiComputeDispatcher() : impl_(std::make_unique<Impl>()) {}
VulkanRoiComputeDispatcher::~VulkanRoiComputeDispatcher() { impl_->teardown(); }

bool VulkanRoiComputeDispatcher::initialize_standalone(const std::string& spv_dir) {
  impl_->teardown();
  VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
  app.pApplicationName = "ar_fpv_roi_compute";
  app.apiVersion = VK_API_VERSION_1_2;

  std::uint32_t inst_ext_cnt = 0;
  vkEnumerateInstanceExtensionProperties(nullptr, &inst_ext_cnt, nullptr);
  std::vector<VkExtensionProperties> avail_inst_exts(inst_ext_cnt);
  vkEnumerateInstanceExtensionProperties(nullptr, &inst_ext_cnt, avail_inst_exts.data());
  bool has_portability_enum = false;
  std::vector<const char*> inst_exts;
  for (const auto& e : avail_inst_exts) {
    if (std::string_view(e.extensionName) == "VK_KHR_portability_enumeration") {
      has_portability_enum = true;
      inst_exts.push_back("VK_KHR_portability_enumeration");
    } else if (std::string_view(e.extensionName) == "VK_KHR_get_physical_device_properties2") {
      inst_exts.push_back("VK_KHR_get_physical_device_properties2");
    }
  }

  VkInstanceCreateInfo ici{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
  if (has_portability_enum) {
#if defined(VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR)
    ici.flags |= VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;
#else
    ici.flags |= 0x00000001u;
#endif
  }
  ici.pApplicationInfo = &app;
  ici.enabledExtensionCount = static_cast<std::uint32_t>(inst_exts.size());
  ici.ppEnabledExtensionNames = inst_exts.data();
  if (vkCreateInstance(&ici, nullptr, &impl_->instance) != VK_SUCCESS) return false;

  std::uint32_t pcnt = 0;
  vkEnumeratePhysicalDevices(impl_->instance, &pcnt, nullptr);
  if (pcnt == 0) return false;
  std::vector<VkPhysicalDevice> pdevs(pcnt);
  vkEnumeratePhysicalDevices(impl_->instance, &pcnt, pdevs.data());
  impl_->phys = pdevs[0];
  for (VkPhysicalDevice pd : pdevs) {
    VkPhysicalDeviceProperties pr{};
    vkGetPhysicalDeviceProperties(pd, &pr);
    if (pr.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
      impl_->phys = pd;
      break;
    }
  }

  std::uint32_t qcnt = 0;
  vkGetPhysicalDeviceQueueFamilyProperties(impl_->phys, &qcnt, nullptr);
  std::vector<VkQueueFamilyProperties> qprops(qcnt);
  vkGetPhysicalDeviceQueueFamilyProperties(impl_->phys, &qcnt, qprops.data());
  for (std::uint32_t i = 0; i < qcnt; ++i) {
    if ((qprops[i].queueFlags & VK_QUEUE_COMPUTE_BIT) &&
        (qprops[i].queueFlags & VK_QUEUE_TRANSFER_BIT)) {
      impl_->qf_idx = static_cast<int>(i);
      break;
    }
  }
  if (impl_->qf_idx < 0) return false;

  float prio = 1.0f;
  VkDeviceQueueCreateInfo dqci{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
  dqci.queueFamilyIndex = static_cast<std::uint32_t>(impl_->qf_idx);
  dqci.queueCount = 1;
  dqci.pQueuePriorities = &prio;

  VkPhysicalDeviceVulkan11Features v11{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES};
  VkPhysicalDeviceFeatures2 f2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
  f2.pNext = &v11;
  vkGetPhysicalDeviceFeatures2(impl_->phys, &f2);
  const bool has_ycbcr = (v11.samplerYcbcrConversion == VK_TRUE);

  VkPhysicalDeviceVulkan11Features en_v11{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES};
  en_v11.samplerYcbcrConversion = has_ycbcr ? VK_TRUE : VK_FALSE;

  std::uint32_t dev_ext_cnt = 0;
  vkEnumerateDeviceExtensionProperties(impl_->phys, nullptr, &dev_ext_cnt, nullptr);
  std::vector<VkExtensionProperties> avail_dev_exts(dev_ext_cnt);
  vkEnumerateDeviceExtensionProperties(impl_->phys, nullptr, &dev_ext_cnt, avail_dev_exts.data());
  std::vector<const char*> dev_exts;
  for (const auto& e : avail_dev_exts) {
    if (std::string_view(e.extensionName) == "VK_KHR_portability_subset") {
      dev_exts.push_back("VK_KHR_portability_subset");
      break;
    }
  }

  VkDeviceCreateInfo dci{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
  dci.pNext = &en_v11;
  dci.queueCreateInfoCount = 1;
  dci.pQueueCreateInfos = &dqci;
  dci.enabledExtensionCount = static_cast<std::uint32_t>(dev_exts.size());
  dci.ppEnabledExtensionNames = dev_exts.data();
  if (vkCreateDevice(impl_->phys, &dci, nullptr, &impl_->dev) != VK_SUCCESS) return false;

  vkGetDeviceQueue(impl_->dev, static_cast<std::uint32_t>(impl_->qf_idx), 0, &impl_->queue);
  impl_->owns_device = true;
  return impl_->setup_resources(spv_dir, has_ycbcr);
}

bool VulkanRoiComputeDispatcher::initialize_shared(
    const SharedVulkanVideoDevice& shared_dev,
    std::function<void()> lock_queue_fn,
    std::function<void()> unlock_queue_fn,
    const std::string& spv_dir) {
  impl_->teardown();
  if (shared_dev.vk_device == 0 || shared_dev.vk_physical_device == 0 ||
      shared_dev.vk_graphics_queue == 0 || shared_dev.qf_graphics < 0) {
    return false;
  }
  impl_->instance = reinterpret_cast<VkInstance>(shared_dev.vk_instance);
  impl_->phys = reinterpret_cast<VkPhysicalDevice>(shared_dev.vk_physical_device);
  impl_->dev = reinterpret_cast<VkDevice>(shared_dev.vk_device);
  impl_->queue = reinterpret_cast<VkQueue>(shared_dev.vk_graphics_queue);
  impl_->qf_idx = shared_dev.qf_graphics;
  impl_->ext_lock = std::move(lock_queue_fn);
  impl_->ext_unlock = std::move(unlock_queue_fn);
  impl_->owns_device = false;
  return impl_->setup_resources(spv_dir, true);
}

bool VulkanRoiComputeDispatcher::is_initialized() const noexcept {
  return impl_->initialized;
}

bool VulkanRoiComputeDispatcher::upload_cnn_weights(std::span<const float> weights) {
  if (!impl_->initialized || weights.size() != kMicroQuadCnnWeightCount) return false;
  impl_->lock_q();
  std::memcpy(impl_->weights_buf.mapped, weights.data(), weights.size() * sizeof(float));
  impl_->unlock_q();
  return true;
}

std::optional<GpuImageHandle> VulkanRoiComputeDispatcher::upload_rgba8_test_frame(
    int slot,
    std::uint32_t width,
    std::uint32_t height,
    std::span<const std::uint8_t> rgba8_bytes) {
  if (!impl_->initialized || slot < 0 || slot > 1 || width == 0 || height == 0) {
    return std::nullopt;
  }
  const VkDeviceSize need = static_cast<VkDeviceSize>(width) * height * 4u;
  if (rgba8_bytes.size() < need) return std::nullopt;

  impl_->lock_q();
  if (impl_->upload_staging.size < need) {
    impl_->destroy_buf(impl_->upload_staging);
    const VkMemoryPropertyFlags host_coh =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    if (!impl_->create_buf(need, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, host_coh, impl_->upload_staging)) {
      impl_->unlock_q();
      return std::nullopt;
    }
  }
  auto& img_slot = impl_->rgba_slots[static_cast<std::size_t>(slot)];
  if (!impl_->ensure_rgba_slot(img_slot, width, height)) {
    impl_->unlock_q();
    return std::nullopt;
  }
  std::memcpy(impl_->upload_staging.mapped, rgba8_bytes.data(), need);

  VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
  bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  vkBeginCommandBuffer(impl_->cmd, &bi);

  VkImageMemoryBarrier b0{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
  b0.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
  b0.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
  b0.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  b0.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  b0.image = img_slot.image;
  b0.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  b0.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  vkCmdPipelineBarrier(
      impl_->cmd,
      VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
      VK_PIPELINE_STAGE_TRANSFER_BIT,
      0, 0, nullptr, 0, nullptr, 1, &b0);

  VkBufferImageCopy bic{};
  bic.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
  bic.imageExtent = {width, height, 1};
  vkCmdCopyBufferToImage(
      impl_->cmd, impl_->upload_staging.buf, img_slot.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &bic);

  VkImageMemoryBarrier b1 = b0;
  b1.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
  b1.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
  b1.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  b1.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
  vkCmdPipelineBarrier(
      impl_->cmd,
      VK_PIPELINE_STAGE_TRANSFER_BIT,
      VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
      0, 0, nullptr, 0, nullptr, 1, &b1);

  vkEndCommandBuffer(impl_->cmd);
  VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
  si.commandBufferCount = 1;
  si.pCommandBuffers = &impl_->cmd;
  vkQueueSubmit(impl_->queue, 1, &si, VK_NULL_HANDLE);
  vkQueueWaitIdle(impl_->queue);
  impl_->unlock_q();

  GpuImageHandle h{};
  h.vk_image = reinterpret_cast<std::uint64_t>(img_slot.image);
  h.vk_image_view = reinterpret_cast<std::uint64_t>(img_slot.view);
  h.vk_current_layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
  h.width = width;
  h.height = height;
  h.format = VideoPixelFormat::kRgba8Unorm;
  return h;
}

std::optional<RoiCentroidObservation> VulkanRoiComputeDispatcher::dispatch_chrominance_beacon(
    const RoiFrameContext& ctx,
    const GpuImageHandle& curr_img,
    const GpuImageHandle* prev_img) {
  return impl_->run_dispatch(0, ctx, curr_img, prev_img);
}

std::optional<RoiCentroidObservation> VulkanRoiComputeDispatcher::dispatch_ego_motion_contrast(
    const RoiFrameContext& ctx,
    const GpuImageHandle& curr_img,
    const GpuImageHandle& prev_img) {
  return impl_->run_dispatch(1, ctx, curr_img, &prev_img);
}

std::optional<RoiCentroidObservation> VulkanRoiComputeDispatcher::dispatch_micro_heatmap_cnn(
    const RoiFrameContext& ctx,
    const GpuImageHandle& curr_img) {
  return impl_->run_dispatch(2, ctx, curr_img, nullptr);
}

double VulkanRoiComputeDispatcher::last_gpu_compute_ms() const noexcept {
  return impl_->last_gpu_ms;
}

}  // namespace ar_fpv
