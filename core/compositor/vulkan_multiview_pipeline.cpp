#include "vulkan_multiview_pipeline.hpp"

#include <vulkan/vulkan.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <mutex>
#include <numbers>
#include <string_view>

#include "ar_compositor_engine.hpp"
#include "kannala_brandt.hpp"

#if defined(AR_FPV_HAS_EMBEDDED_COMP_SPV)
#include "embedded_compositor_shaders.hpp"
#endif

namespace ar_fpv {
namespace {

struct alignas(16) MultiviewUboStd140 {
  std::array<Eigen::Matrix4f, 4> view_proj;
};

struct alignas(16) CompositeParamsStd140 {
  std::array<Eigen::Matrix4f, 4> face_rot_from_rdf;
  float tan_half_fov = 1.0f;
  float z_near_m = 0.15f;
  float z_far_m = 500.0f;
  float ar_global_opacity = 1.0f;
  float feather_depth_jump_m = 0.25f;
  float bloom_intensity = 0.36f;
  float core_white_desat = 0.85f;
  float pad2 = 0.0f;
};
static_assert(sizeof(CompositeParamsStd140) == 288);

struct BloomDownPush {
  float inv_src_size[2];
  float threshold;
  float soft_knee;
  std::int32_t is_first_mip;
};
static_assert(sizeof(BloomDownPush) == 20);

struct BloomUpPush {
  float radius_uv[2];
  float blend_weight;
  float pad0;
};
static_assert(sizeof(BloomUpPush) == 16);

struct GpuVertex {
  float pos[3];
  float rgba[4];
};

std::vector<std::uint32_t> read_spv_file(const std::string& path) {
  std::ifstream ifs(path, std::ios::binary | std::ios::ate);
  if (!ifs) {
    return {};
  }
  const std::streamsize sz = ifs.tellg();
  if (sz <= 0 || (sz % 4) != 0) {
    return {};
  }
  std::vector<std::uint32_t> words(static_cast<std::size_t>(sz) / 4u);
  ifs.seekg(0);
  ifs.read(reinterpret_cast<char*>(words.data()), sz);
  return words;
}

}  // namespace

struct VulkanMultiviewPipeline::Impl {
  KannalaBrandtIntrinsics intr{};
  PyramidMultiviewConfig pyr{};
  std::string gpu_name;
  float timestamp_period_ns = 1.0f;

  VkInstance instance = VK_NULL_HANDLE;
  VkPhysicalDevice phys = VK_NULL_HANDLE;
  VkDevice dev = VK_NULL_HANDLE;
  int qf_gfx = -1;
  int qf_tx = -1;
  int qf_comp = -1;
  int qf_dec = -1;
  bool has_h265_decode = false;
  bool has_swapchain = false;
  bool has_full_screen_exclusive = false;
  bool has_metal_objects = false;
  std::vector<const char*> enabled_exts;

  mutable std::mutex queue_mutex;
  VkQueue queue = VK_NULL_HANDLE;
  VkCommandPool cmd_pool = VK_NULL_HANDLE;
  VkCommandBuffer cmd = VK_NULL_HANDLE;
  VkQueryPool query_pool = VK_NULL_HANDLE;

  struct ImageAlloc {
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory mem = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
  };
  struct BufferAlloc {
    VkBuffer buf = VK_NULL_HANDLE;
    VkDeviceMemory mem = VK_NULL_HANDLE;
    void* mapped = nullptr;
    VkDeviceSize size = 0;
  };

  static constexpr std::size_t kBloomMips = 4;

  ImageAlloc mv_msaa_color{};
  ImageAlloc mv_msaa_depth{};
  ImageAlloc mv_color{};
  ImageAlloc mv_depth{};
  ImageAlloc ar_fisheye_hdr{};
  std::array<ImageAlloc, kBloomMips> bloom_mips{};
  std::array<std::uint32_t, kBloomMips> bloom_w{};
  std::array<std::uint32_t, kBloomMips> bloom_h{};
  ImageAlloc raw_video{};
  ImageAlloc ray_lut{};
  ImageAlloc out_color{};
  VkSampleCountFlagBits mv_msaa_samples = VK_SAMPLE_COUNT_1_BIT;

  VkSampler linear_sampler = VK_NULL_HANDLE;
  VkSampler nearest_sampler = VK_NULL_HANDLE;
  VkSamplerYcbcrConversion ycbcr_conv_narrow = VK_NULL_HANDLE;
  VkSampler ycbcr_sampler_narrow = VK_NULL_HANDLE;
  VkSamplerYcbcrConversion ycbcr_conv_full = VK_NULL_HANDLE;
  VkSampler ycbcr_sampler_full = VK_NULL_HANDLE;

  VkRenderPass mv_render_pass = VK_NULL_HANDLE;
  VkFramebuffer mv_fb = VK_NULL_HANDLE;
  VkDescriptorSetLayout mv_dsl = VK_NULL_HANDLE;
  VkPipelineLayout mv_pipe_layout = VK_NULL_HANDLE;
  VkPipeline mv_occ_pipe = VK_NULL_HANDLE;
  VkPipeline mv_xray_translucent_pipe = VK_NULL_HANDLE;
  VkPipeline mv_ar_pipe = VK_NULL_HANDLE;
  VkPipeline mv_translucent_ar_pipe = VK_NULL_HANDLE;

  // Post-LUT FP16 HDR AR Extraction + 4-Mip Dual-Kawase Optical Bloom Passes
  VkRenderPass ar_extract_rp = VK_NULL_HANDLE;
  VkFramebuffer ar_extract_fb = VK_NULL_HANDLE;
  VkDescriptorSetLayout ar_extract_dsl = VK_NULL_HANDLE;
  VkPipelineLayout ar_extract_pipe_layout = VK_NULL_HANDLE;
  VkPipeline ar_extract_pipe = VK_NULL_HANDLE;

  VkRenderPass bloom_down_rp = VK_NULL_HANDLE;
  VkRenderPass bloom_up_rp = VK_NULL_HANDLE;
  std::array<VkFramebuffer, kBloomMips> bloom_down_fbs{};
  std::array<VkFramebuffer, kBloomMips - 1> bloom_up_fbs{};
  VkDescriptorSetLayout bloom_dsl = VK_NULL_HANDLE;
  VkPipelineLayout bloom_down_pipe_layout = VK_NULL_HANDLE;
  VkPipeline bloom_down_pipe = VK_NULL_HANDLE;
  VkPipelineLayout bloom_up_pipe_layout = VK_NULL_HANDLE;
  VkPipeline bloom_up_pipe = VK_NULL_HANDLE;

  VkRenderPass comp_render_pass = VK_NULL_HANDLE;
  VkFramebuffer comp_fb = VK_NULL_HANDLE;
  VkPipelineLayout comp_hud_pipe_layout = VK_NULL_HANDLE;
  VkPipeline comp_hud_pipe = VK_NULL_HANDLE;

  // RGBA8 raw background composite pipeline
  VkDescriptorSetLayout comp_dsl = VK_NULL_HANDLE;
  VkPipelineLayout comp_pipe_layout = VK_NULL_HANDLE;
  VkPipeline comp_pipe = VK_NULL_HANDLE;

  // Zero-copy NV12 (VkSamplerYcbcrConversion BT.709 Narrow & Full Range) composite pipelines
  VkDescriptorSetLayout comp_dsl_nv12 = VK_NULL_HANDLE;
  VkPipelineLayout comp_pipe_layout_nv12 = VK_NULL_HANDLE;
  VkPipeline comp_pipe_nv12 = VK_NULL_HANDLE;
  VkDescriptorSetLayout comp_dsl_nv12_full = VK_NULL_HANDLE;
  VkPipelineLayout comp_pipe_layout_nv12_full = VK_NULL_HANDLE;
  VkPipeline comp_pipe_nv12_full = VK_NULL_HANDLE;

  VkDescriptorPool desc_pool = VK_NULL_HANDLE;
  VkDescriptorSet mv_ds = VK_NULL_HANDLE;
  VkDescriptorSet ar_extract_ds = VK_NULL_HANDLE;
  VkDescriptorSet bloom_src_hdr_ds = VK_NULL_HANDLE;
  std::array<VkDescriptorSet, kBloomMips> bloom_mip_ds{};
  VkDescriptorSet comp_ds = VK_NULL_HANDLE;
  VkDescriptorSet comp_ds_nv12 = VK_NULL_HANDLE;
  VkDescriptorSet comp_ds_nv12_full = VK_NULL_HANDLE;

  BufferAlloc mv_ubo{};
  BufferAlloc comp_ubo{};
  BufferAlloc vbo{};
  BufferAlloc staging_bg{};
  BufferAlloc staging_readback{};

  // Supports 50k-250k+ static terrain occlusion triangles (Source of Truth Section 6.3):
  // starts at 262,144 vertices (~87k triangles) and dynamically expands on demand up to 1,048,576!
  static constexpr std::size_t kInitialVertices = 262144;
  static constexpr std::size_t kMaxAllowedVertices = 1048576;
  std::size_t vbo_capacity_verts = kInitialVertices;

  bool ensure_vbo_capacity(std::size_t required_verts) {
    if (required_verts <= vbo_capacity_verts) {
      return true;
    }
    if (required_verts > kMaxAllowedVertices || !dev) {
      return false;
    }
    std::size_t new_cap = vbo_capacity_verts;
    while (new_cap < required_verts) {
      new_cap *= 2u;
    }
    new_cap = std::min(new_cap, kMaxAllowedVertices);
    vkQueueWaitIdle(queue);
    destroy_buffer(vbo);
    const VkMemoryPropertyFlags host_props =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    if (!create_buffer(
            new_cap * sizeof(GpuVertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, host_props, vbo)) {
      vbo_capacity_verts = 0;
      return false;
    }
    vbo_capacity_verts = new_cap;
    return true;
  }

  std::uint32_t find_mem_type(std::uint32_t type_bits, VkMemoryPropertyFlags props) const {
    VkPhysicalDeviceMemoryProperties mp{};
    vkGetPhysicalDeviceMemoryProperties(phys, &mp);
    for (std::uint32_t i = 0; i < mp.memoryTypeCount; ++i) {
      if ((type_bits & (1u << i)) && ((mp.memoryTypes[i].propertyFlags & props) == props)) {
        return i;
      }
    }
    return UINT32_MAX;
  }

  bool create_buffer(
      VkDeviceSize sz, VkBufferUsageFlags usage, VkMemoryPropertyFlags props, BufferAlloc& out) {
    VkBufferCreateInfo bci{};
    bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    bci.size = sz;
    bci.usage = usage;
    bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateBuffer(dev, &bci, nullptr, &out.buf) != VK_SUCCESS) {
      return false;
    }
    VkMemoryRequirements mr{};
    vkGetBufferMemoryRequirements(dev, out.buf, &mr);
    const std::uint32_t mt = find_mem_type(mr.memoryTypeBits, props);
    if (mt == UINT32_MAX) {
      return false;
    }
    VkMemoryAllocateInfo mai{};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = mr.size;
    mai.memoryTypeIndex = mt;
    if (vkAllocateMemory(dev, &mai, nullptr, &out.mem) != VK_SUCCESS) {
      return false;
    }
    if (vkBindBufferMemory(dev, out.buf, out.mem, 0) != VK_SUCCESS) {
      return false;
    }
    out.size = sz;
    if (props & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) {
      if (vkMapMemory(dev, out.mem, 0, sz, 0, &out.mapped) != VK_SUCCESS) {
        return false;
      }
    }
    return true;
  }

  void destroy_buffer(BufferAlloc& b) {
    if (b.mapped && dev) {
      vkUnmapMemory(dev, b.mem);
      b.mapped = nullptr;
    }
    if (b.buf && dev) {
      vkDestroyBuffer(dev, b.buf, nullptr);
      b.buf = VK_NULL_HANDLE;
    }
    if (b.mem && dev) {
      vkFreeMemory(dev, b.mem, nullptr);
      b.mem = VK_NULL_HANDLE;
    }
  }

  bool create_image(
      std::uint32_t w,
      std::uint32_t h,
      std::uint32_t layers,
      VkFormat fmt,
      VkImageUsageFlags usage,
      VkImageAspectFlags aspect,
      ImageAlloc& out,
      VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT) {
    VkImageCreateInfo ici{};
    ici.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = fmt;
    ici.extent = {w, h, 1};
    ici.mipLevels = 1;
    ici.arrayLayers = layers;
    ici.samples = samples;
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.usage = usage;
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (vkCreateImage(dev, &ici, nullptr, &out.image) != VK_SUCCESS) {
      return false;
    }
    VkMemoryRequirements mr{};
    vkGetImageMemoryRequirements(dev, out.image, &mr);
    const std::uint32_t mt = find_mem_type(mr.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (mt == UINT32_MAX) {
      return false;
    }
    VkMemoryAllocateInfo mai{};
    mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    mai.allocationSize = mr.size;
    mai.memoryTypeIndex = mt;
    if (vkAllocateMemory(dev, &mai, nullptr, &out.mem) != VK_SUCCESS) {
      return false;
    }
    if (vkBindImageMemory(dev, out.image, out.mem, 0) != VK_SUCCESS) {
      return false;
    }
    VkImageViewCreateInfo ivci{};
    ivci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    ivci.image = out.image;
    ivci.viewType = (layers > 1) ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D;
    ivci.format = fmt;
    ivci.subresourceRange.aspectMask = aspect;
    ivci.subresourceRange.baseMipLevel = 0;
    ivci.subresourceRange.levelCount = 1;
    ivci.subresourceRange.baseArrayLayer = 0;
    ivci.subresourceRange.layerCount = layers;
    return vkCreateImageView(dev, &ivci, nullptr, &out.view) == VK_SUCCESS;
  }

  void destroy_image(ImageAlloc& img) {
    if (img.view && dev) {
      vkDestroyImageView(dev, img.view, nullptr);
      img.view = VK_NULL_HANDLE;
    }
    if (img.image && dev) {
      vkDestroyImage(dev, img.image, nullptr);
      img.image = VK_NULL_HANDLE;
    }
    if (img.mem && dev) {
      vkFreeMemory(dev, img.mem, nullptr);
      img.mem = VK_NULL_HANDLE;
    }
  }

  VkShaderModule create_shader(const std::string& spv_dir, std::string_view spv_filename) const {
    std::vector<std::uint32_t> disk_words;
    std::span<const std::uint32_t> code_span{};
    if (!spv_dir.empty()) {
      disk_words = read_spv_file(spv_dir + "/" + std::string(spv_filename));
      if (!disk_words.empty()) {
        code_span = disk_words;
      }
    }
#if defined(AR_FPV_HAS_EMBEDDED_COMP_SPV)
    if (code_span.empty()) {
      code_span = embedded_spv::lookup_compositor_shader_spv(spv_filename);
    }
#endif
    if (code_span.empty()) {
      return VK_NULL_HANDLE;
    }
    VkShaderModuleCreateInfo smci{};
    smci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    smci.codeSize = code_span.size() * sizeof(std::uint32_t);
    smci.pCode = code_span.data();
    VkShaderModule mod = VK_NULL_HANDLE;
    if (vkCreateShaderModule(dev, &smci, nullptr, &mod) != VK_SUCCESS) {
      return VK_NULL_HANDLE;
    }
    return mod;
  }

  void upload_ubos_and_vertices(
      const Sophus::SE3d& T_world_cam,
      std::span<const Eigen::Vector3f> occlusion_triangles_enu,
      std::span<const ColoredVertexEnu> xray_translucent_ar_triangles_enu,
      std::span<const ColoredVertexEnu> virtual_ar_triangles_enu,
      std::span<const ColoredVertexEnu> translucent_ar_triangles_enu,
      std::span<const ScreenSpaceVertexUv> screen_space_hud_triangles_uv,
      float ar_global_opacity,
      std::uint32_t& out_xray_first_vert,
      std::uint32_t& out_ar_first_vert,
      std::uint32_t& out_trans_first_vert,
      std::uint32_t& out_hud_first_vert) {
    ArCompositorEngine helper(pyr);
    MultiviewUboStd140 mv_data{};
    mv_data.view_proj = helper.compute_multiview_vp_matrices(T_world_cam);
    std::memcpy(mv_ubo.mapped, &mv_data, sizeof(mv_data));

    CompositeParamsStd140 cp_data{};
    const auto R_faces = compute_pyramid_face_rotations_from_rdf(pyr.tilt_tan);
    for (std::size_t k = 0; k < 4; ++k) {
      cp_data.face_rot_from_rdf[k] = Eigen::Matrix4f::Identity();
      cp_data.face_rot_from_rdf[k].block<3, 3>(0, 0) = R_faces[k];
    }
    cp_data.tan_half_fov = std::tan(
        0.5f * pyr.face_fov_deg * static_cast<float>(std::numbers::pi / 180.0));
    cp_data.z_near_m = pyr.z_near_m;
    cp_data.z_far_m = pyr.z_far_m;
    cp_data.ar_global_opacity = ar_global_opacity;
    cp_data.feather_depth_jump_m = 0.25f;
    cp_data.bloom_intensity = 0.36f;
    cp_data.core_white_desat = 0.85f;
    std::memcpy(comp_ubo.mapped, &cp_data, sizeof(cp_data));

    auto* vdst = static_cast<GpuVertex*>(vbo.mapped);
    std::size_t v_idx = 0;
    for (const Eigen::Vector3f& p : occlusion_triangles_enu) {
      vdst[v_idx++] = {{p.x(), p.y(), p.z()}, {0.0f, 0.0f, 0.0f, 0.0f}};
    }
    out_xray_first_vert = static_cast<std::uint32_t>(v_idx);
    for (const ColoredVertexEnu& cv : xray_translucent_ar_triangles_enu) {
      vdst[v_idx++] = {
          {cv.pos_enu_m.x(), cv.pos_enu_m.y(), cv.pos_enu_m.z()},
          {cv.rgba.x(), cv.rgba.y(), cv.rgba.z(), cv.rgba.w()}};
    }
    out_ar_first_vert = static_cast<std::uint32_t>(v_idx);
    for (const ColoredVertexEnu& cv : virtual_ar_triangles_enu) {
      vdst[v_idx++] = {
          {cv.pos_enu_m.x(), cv.pos_enu_m.y(), cv.pos_enu_m.z()},
          {cv.rgba.x(), cv.rgba.y(), cv.rgba.z(), cv.rgba.w()}};
    }
    out_trans_first_vert = static_cast<std::uint32_t>(v_idx);
    for (const ColoredVertexEnu& cv : translucent_ar_triangles_enu) {
      vdst[v_idx++] = {
          {cv.pos_enu_m.x(), cv.pos_enu_m.y(), cv.pos_enu_m.z()},
          {cv.rgba.x(), cv.rgba.y(), cv.rgba.z(), cv.rgba.w()}};
    }
    out_hud_first_vert = static_cast<std::uint32_t>(v_idx);
    for (const ScreenSpaceVertexUv& sv : screen_space_hud_triangles_uv) {
      vdst[v_idx++] = {
          {sv.uv_norm.x(), sv.uv_norm.y(), 0.0f},
          {sv.rgba.x(), sv.rgba.y(), sv.rgba.z(), sv.rgba.w()}};
    }
  }

  void record_multiview_and_composite_passes(
      std::size_t occ_vert_count,
      std::size_t xray_vert_count,
      std::uint32_t xray_first_vert,
      std::size_t ar_vert_count,
      std::uint32_t ar_first_vert,
      std::size_t trans_vert_count,
      std::uint32_t trans_first_vert,
      std::size_t hud_vert_count,
      std::uint32_t hud_first_vert,
      VkPipeline active_comp_pipe,
      VkPipelineLayout active_comp_layout,
      VkDescriptorSet active_comp_ds) {
    vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, query_pool, 0);

    std::array<VkClearValue, 4> clears{};
    clears[0].color = {{0.0f, 0.0f, 0.0f, 0.0f}};
    clears[1].depthStencil = {1.0f, 0};

    VkRenderPassBeginInfo mv_rpbi{};
    mv_rpbi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    mv_rpbi.renderPass = mv_render_pass;
    mv_rpbi.framebuffer = mv_fb;
    mv_rpbi.renderArea = {{0, 0}, {pyr.face_resolution, pyr.face_resolution}};
    mv_rpbi.clearValueCount = (mv_msaa_samples > VK_SAMPLE_COUNT_1_BIT) ? 4u : 2u;
    mv_rpbi.pClearValues = clears.data();
    vkCmdBeginRenderPass(cmd, &mv_rpbi, VK_SUBPASS_CONTENTS_INLINE);

    VkDeviceSize v_off = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &vbo.buf, &v_off);
    vkCmdBindDescriptorSets(
        cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mv_pipe_layout, 0, 1, &mv_ds, 0, nullptr);

    if (occ_vert_count > 0) {
      vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mv_occ_pipe);
      vkCmdDraw(cmd, static_cast<std::uint32_t>(occ_vert_count), 1, 0, 0);
    }
    if (xray_vert_count > 0) {
      vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mv_xray_translucent_pipe);
      vkCmdDraw(cmd, static_cast<std::uint32_t>(xray_vert_count), 1, xray_first_vert, 0);
    }
    if (ar_vert_count > 0) {
      vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mv_ar_pipe);
      vkCmdDraw(cmd, static_cast<std::uint32_t>(ar_vert_count), 1, ar_first_vert, 0);
    }
    if (trans_vert_count > 0) {
      vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mv_translucent_ar_pipe);
      vkCmdDraw(cmd, static_cast<std::uint32_t>(trans_vert_count), 1, trans_first_vert, 0);
    }
    vkCmdEndRenderPass(cmd);
    vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, query_pool, 1);

    vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, query_pool, 2);

    // 2A. Ray-LUT Unprojection & Occlusion-Feathered FP16 HDR AR Extraction
    VkRenderPassBeginInfo ex_rpbi{};
    ex_rpbi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    ex_rpbi.renderPass = ar_extract_rp;
    ex_rpbi.framebuffer = ar_extract_fb;
    ex_rpbi.renderArea = {{0, 0}, {intr.width, intr.height}};
    vkCmdBeginRenderPass(cmd, &ex_rpbi, VK_SUBPASS_CONTENTS_INLINE);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ar_extract_pipe);
    vkCmdBindDescriptorSets(
        cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, ar_extract_pipe_layout, 0, 1, &ar_extract_ds, 0, nullptr);
    vkCmdDraw(cmd, 3, 1, 0, 0);
    vkCmdEndRenderPass(cmd);

    // 2B. 4-Mip Dual-Kawase Optical Bloom Downsample Pyramid (Threshold > 1.02 + 13-tap Jimenez filter)
    for (std::size_t i = 0; i < kBloomMips; ++i) {
      VkRenderPassBeginInfo bd_rpbi{};
      bd_rpbi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
      bd_rpbi.renderPass = bloom_down_rp;
      bd_rpbi.framebuffer = bloom_down_fbs[i];
      bd_rpbi.renderArea = {{0, 0}, {bloom_w[i], bloom_h[i]}};
      vkCmdBeginRenderPass(cmd, &bd_rpbi, VK_SUBPASS_CONTENTS_INLINE);
      vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, bloom_down_pipe);

      VkViewport vp{0.0f, 0.0f, static_cast<float>(bloom_w[i]), static_cast<float>(bloom_h[i]), 0.0f, 1.0f};
      VkRect2D sc{{0, 0}, {bloom_w[i], bloom_h[i]}};
      vkCmdSetViewport(cmd, 0, 1, &vp);
      vkCmdSetScissor(cmd, 0, 1, &sc);

      VkDescriptorSet src_ds = (i == 0) ? bloom_src_hdr_ds : bloom_mip_ds[i - 1];
      const std::uint32_t src_w = (i == 0) ? intr.width : bloom_w[i - 1];
      const std::uint32_t src_h = (i == 0) ? intr.height : bloom_h[i - 1];
      vkCmdBindDescriptorSets(
          cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, bloom_down_pipe_layout, 0, 1, &src_ds, 0, nullptr);

      BloomDownPush pc{};
      pc.inv_src_size[0] = 1.0f / static_cast<float>(src_w);
      pc.inv_src_size[1] = 1.0f / static_cast<float>(src_h);
      pc.threshold = 1.02f;
      pc.soft_knee = 0.35f;
      pc.is_first_mip = (i == 0) ? 1 : 0;
      vkCmdPushConstants(
          cmd, bloom_down_pipe_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pc), &pc);
      vkCmdDraw(cmd, 3, 1, 0, 0);
      vkCmdEndRenderPass(cmd);
    }

    // 2C. 9-Tap Tent Filter Additive Upsample Chain (mip[3] -> mip[2] -> mip[1] -> mip[0])
    constexpr std::array<float, 3> kUpWeights = {0.85f, 0.78f, 0.72f};  // indexed by dst mip 0, 1, 2
    constexpr std::array<float, 3> kUpRadii = {1.15f, 1.25f, 1.35f};
    for (int dst_i = static_cast<int>(kBloomMips) - 2; dst_i >= 0; --dst_i) {
      const auto di = static_cast<std::size_t>(dst_i);
      const auto si = di + 1u;
      VkRenderPassBeginInfo bu_rpbi{};
      bu_rpbi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
      bu_rpbi.renderPass = bloom_up_rp;
      bu_rpbi.framebuffer = bloom_up_fbs[di];
      bu_rpbi.renderArea = {{0, 0}, {bloom_w[di], bloom_h[di]}};
      vkCmdBeginRenderPass(cmd, &bu_rpbi, VK_SUBPASS_CONTENTS_INLINE);
      vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, bloom_up_pipe);

      VkViewport vp{0.0f, 0.0f, static_cast<float>(bloom_w[di]), static_cast<float>(bloom_h[di]), 0.0f, 1.0f};
      VkRect2D sc{{0, 0}, {bloom_w[di], bloom_h[di]}};
      vkCmdSetViewport(cmd, 0, 1, &vp);
      vkCmdSetScissor(cmd, 0, 1, &sc);

      vkCmdBindDescriptorSets(
          cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, bloom_up_pipe_layout, 0, 1, &bloom_mip_ds[si], 0, nullptr);

      BloomUpPush pc{};
      pc.radius_uv[0] = kUpRadii[di] / static_cast<float>(bloom_w[si]);
      pc.radius_uv[1] = kUpRadii[di] / static_cast<float>(bloom_h[si]);
      pc.blend_weight = kUpWeights[di];
      pc.pad0 = 0.0f;
      vkCmdPushConstants(
          cmd, bloom_up_pipe_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pc), &pc);
      vkCmdDraw(cmd, 3, 1, 0, 0);
      vkCmdEndRenderPass(cmd);
    }

    // 2D. Final Camera Video + HDR AR + Optical Bloom Sensor Tone-Map + Crisp 2D Vector HUD
    VkRenderPassBeginInfo cp_rpbi{};
    cp_rpbi.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    cp_rpbi.renderPass = comp_render_pass;
    cp_rpbi.framebuffer = comp_fb;
    cp_rpbi.renderArea = {{0, 0}, {intr.width, intr.height}};
    vkCmdBeginRenderPass(cmd, &cp_rpbi, VK_SUBPASS_CONTENTS_INLINE);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, active_comp_pipe);
    vkCmdBindDescriptorSets(
        cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, active_comp_layout, 0, 1, &active_comp_ds, 0, nullptr);
    vkCmdDraw(cmd, 3, 1, 0, 0);
    if (hud_vert_count > 0 && comp_hud_pipe != VK_NULL_HANDLE) {
      VkDeviceSize hud_off = 0;
      vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, comp_hud_pipe);
      vkCmdBindVertexBuffers(cmd, 0, 1, &vbo.buf, &hud_off);
      vkCmdDraw(cmd, static_cast<std::uint32_t>(hud_vert_count), 1, hud_first_vert, 0);
    }
    vkCmdEndRenderPass(cmd);
    vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, query_pool, 3);
  }

  void collect_gpu_timestamps(VulkanRenderMetrics* out_metrics) const {
    if (out_metrics == nullptr) {
      return;
    }
    std::uint64_t ts[4] = {};
    if (vkGetQueryPoolResults(
            dev, query_pool, 0, 4, sizeof(ts), ts, sizeof(std::uint64_t),
            VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT) == VK_SUCCESS) {
      const double ns_to_ms = static_cast<double>(timestamp_period_ns) * 1e-6;
      out_metrics->gpu_name = gpu_name;
      out_metrics->multiview_pass_gpu_ms = static_cast<double>(ts[1] - ts[0]) * ns_to_ms;
      out_metrics->ray_lut_composite_gpu_ms = static_cast<double>(ts[3] - ts[2]) * ns_to_ms;
      out_metrics->total_gpu_ms =
          out_metrics->multiview_pass_gpu_ms + out_metrics->ray_lut_composite_gpu_ms;
    }
  }

  ~Impl() {
    if (dev) {
      vkDeviceWaitIdle(dev);
      destroy_buffer(mv_ubo);
      destroy_buffer(comp_ubo);
      destroy_buffer(vbo);
      destroy_buffer(staging_bg);
      destroy_buffer(staging_readback);
      destroy_image(mv_msaa_color);
      destroy_image(mv_msaa_depth);
      destroy_image(mv_color);
      destroy_image(mv_depth);
      destroy_image(ar_fisheye_hdr);
      for (auto& bm : bloom_mips) {
        destroy_image(bm);
      }
      destroy_image(raw_video);
      destroy_image(ray_lut);
      destroy_image(out_color);
      if (desc_pool) vkDestroyDescriptorPool(dev, desc_pool, nullptr);
      if (mv_occ_pipe) vkDestroyPipeline(dev, mv_occ_pipe, nullptr);
      if (mv_xray_translucent_pipe) vkDestroyPipeline(dev, mv_xray_translucent_pipe, nullptr);
      if (mv_ar_pipe) vkDestroyPipeline(dev, mv_ar_pipe, nullptr);
      if (mv_translucent_ar_pipe) vkDestroyPipeline(dev, mv_translucent_ar_pipe, nullptr);
      if (mv_pipe_layout) vkDestroyPipelineLayout(dev, mv_pipe_layout, nullptr);
      if (mv_dsl) vkDestroyDescriptorSetLayout(dev, mv_dsl, nullptr);
      if (mv_fb) vkDestroyFramebuffer(dev, mv_fb, nullptr);
      if (mv_render_pass) vkDestroyRenderPass(dev, mv_render_pass, nullptr);
      if (ar_extract_pipe) vkDestroyPipeline(dev, ar_extract_pipe, nullptr);
      if (ar_extract_pipe_layout) vkDestroyPipelineLayout(dev, ar_extract_pipe_layout, nullptr);
      if (ar_extract_dsl) vkDestroyDescriptorSetLayout(dev, ar_extract_dsl, nullptr);
      if (ar_extract_fb) vkDestroyFramebuffer(dev, ar_extract_fb, nullptr);
      if (ar_extract_rp) vkDestroyRenderPass(dev, ar_extract_rp, nullptr);
      if (bloom_down_pipe) vkDestroyPipeline(dev, bloom_down_pipe, nullptr);
      if (bloom_down_pipe_layout) vkDestroyPipelineLayout(dev, bloom_down_pipe_layout, nullptr);
      if (bloom_up_pipe) vkDestroyPipeline(dev, bloom_up_pipe, nullptr);
      if (bloom_up_pipe_layout) vkDestroyPipelineLayout(dev, bloom_up_pipe_layout, nullptr);
      if (bloom_dsl) vkDestroyDescriptorSetLayout(dev, bloom_dsl, nullptr);
      for (auto& fb : bloom_down_fbs) {
        if (fb) vkDestroyFramebuffer(dev, fb, nullptr);
      }
      for (auto& fb : bloom_up_fbs) {
        if (fb) vkDestroyFramebuffer(dev, fb, nullptr);
      }
      if (bloom_down_rp) vkDestroyRenderPass(dev, bloom_down_rp, nullptr);
      if (bloom_up_rp) vkDestroyRenderPass(dev, bloom_up_rp, nullptr);
      if (comp_hud_pipe) vkDestroyPipeline(dev, comp_hud_pipe, nullptr);
      if (comp_hud_pipe_layout) vkDestroyPipelineLayout(dev, comp_hud_pipe_layout, nullptr);
      if (comp_pipe) vkDestroyPipeline(dev, comp_pipe, nullptr);
      if (comp_pipe_layout) vkDestroyPipelineLayout(dev, comp_pipe_layout, nullptr);
      if (comp_dsl) vkDestroyDescriptorSetLayout(dev, comp_dsl, nullptr);
      if (comp_pipe_nv12) vkDestroyPipeline(dev, comp_pipe_nv12, nullptr);
      if (comp_pipe_layout_nv12) vkDestroyPipelineLayout(dev, comp_pipe_layout_nv12, nullptr);
      if (comp_dsl_nv12) vkDestroyDescriptorSetLayout(dev, comp_dsl_nv12, nullptr);
      if (comp_pipe_nv12_full) vkDestroyPipeline(dev, comp_pipe_nv12_full, nullptr);
      if (comp_pipe_layout_nv12_full)
        vkDestroyPipelineLayout(dev, comp_pipe_layout_nv12_full, nullptr);
      if (comp_dsl_nv12_full) vkDestroyDescriptorSetLayout(dev, comp_dsl_nv12_full, nullptr);
      if (comp_fb) vkDestroyFramebuffer(dev, comp_fb, nullptr);
      if (comp_render_pass) vkDestroyRenderPass(dev, comp_render_pass, nullptr);
      if (ycbcr_sampler_full) vkDestroySampler(dev, ycbcr_sampler_full, nullptr);
      if (ycbcr_conv_full) vkDestroySamplerYcbcrConversion(dev, ycbcr_conv_full, nullptr);
      if (ycbcr_sampler_narrow) vkDestroySampler(dev, ycbcr_sampler_narrow, nullptr);
      if (ycbcr_conv_narrow) vkDestroySamplerYcbcrConversion(dev, ycbcr_conv_narrow, nullptr);
      if (linear_sampler) vkDestroySampler(dev, linear_sampler, nullptr);
      if (nearest_sampler) vkDestroySampler(dev, nearest_sampler, nullptr);
      if (query_pool) vkDestroyQueryPool(dev, query_pool, nullptr);
      if (cmd_pool) vkDestroyCommandPool(dev, cmd_pool, nullptr);
      vkDestroyDevice(dev, nullptr);
    }
    if (instance) {
      vkDestroyInstance(instance, nullptr);
    }
  }
};

VulkanMultiviewPipeline::VulkanMultiviewPipeline() : impl_(std::make_unique<Impl>()) {}
VulkanMultiviewPipeline::~VulkanMultiviewPipeline() = default;

std::string VulkanMultiviewPipeline::device_name() const { return impl_->gpu_name; }

SharedVulkanVideoDevice VulkanMultiviewPipeline::shared_video_device() const {
  SharedVulkanVideoDevice out{};
  out.vk_instance = reinterpret_cast<std::uint64_t>(impl_->instance);
  out.vk_physical_device = reinterpret_cast<std::uint64_t>(impl_->phys);
  out.vk_device = reinterpret_cast<std::uint64_t>(impl_->dev);
  out.vk_graphics_queue = reinterpret_cast<std::uint64_t>(impl_->queue);
  out.qf_graphics = impl_->qf_gfx;
  out.qf_transfer = impl_->qf_tx;
  out.qf_compute = impl_->qf_comp;
  out.qf_video_decode = impl_->qf_dec;
  out.has_h265_decode = impl_->has_h265_decode;
  out.has_swapchain = impl_->has_swapchain;
  out.has_full_screen_exclusive = impl_->has_full_screen_exclusive;
  out.has_metal_objects = impl_->has_metal_objects;
  out.enabled_dev_extensions = impl_->enabled_exts;
  return out;
}

GpuImageHandle VulkanMultiviewPipeline::output_rgba_image_handle() const noexcept {
  GpuImageHandle h{};
  h.vk_image = reinterpret_cast<std::uint64_t>(impl_->out_color.image);
  h.vk_image_view = reinterpret_cast<std::uint64_t>(impl_->out_color.view);
  h.vk_current_layout = static_cast<std::int32_t>(VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
  h.width = impl_->intr.width;
  h.height = impl_->intr.height;
  h.format = VideoPixelFormat::kRgba8Unorm;
  return h;
}

void VulkanMultiviewPipeline::lock_queue() const { impl_->queue_mutex.lock(); }
void VulkanMultiviewPipeline::unlock_queue() const { impl_->queue_mutex.unlock(); }

bool VulkanMultiviewPipeline::initialize(
    const KannalaBrandtIntrinsics& intr,
    const PyramidMultiviewConfig& pyr_cfg,
    const std::string& spv_dir) {
  impl_->intr = intr;
  impl_->pyr = pyr_cfg;

  std::uint32_t loader_api_ver = VK_API_VERSION_1_2;
  vkEnumerateInstanceVersion(&loader_api_ver);

  VkApplicationInfo app{};
  app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
  app.pApplicationName = "ar_fpv_compositor";
  app.apiVersion =
      (loader_api_ver >= VK_API_VERSION_1_3) ? VK_API_VERSION_1_3 : VK_API_VERSION_1_2;

  // Enable available window-system & portability extensions across Linux (X11/Wayland/DRM),
  // Windows (Win32 + FullScreenExclusive), and macOS (Metal/MoltenVK portability).
  std::uint32_t inst_ext_cnt = 0;
  vkEnumerateInstanceExtensionProperties(nullptr, &inst_ext_cnt, nullptr);
  std::vector<VkExtensionProperties> avail_inst_exts(inst_ext_cnt);
  vkEnumerateInstanceExtensionProperties(nullptr, &inst_ext_cnt, avail_inst_exts.data());
  auto has_inst_ext = [&](std::string_view name) {
    return std::any_of(avail_inst_exts.begin(), avail_inst_exts.end(),
                       [&](const VkExtensionProperties& e) {
                         return std::string_view(e.extensionName) == name;
                       });
  };
  std::vector<const char*> inst_exts;
  for (const char* cand : {"VK_KHR_surface",
                           "VK_KHR_xcb_surface",
                           "VK_KHR_xlib_surface",
                           "VK_KHR_wayland_surface",
                           "VK_KHR_win32_surface",
                           "VK_EXT_metal_surface",
                           "VK_MVK_macos_surface",
                           "VK_KHR_get_surface_capabilities2",
                           "VK_KHR_get_physical_device_properties2",
                           "VK_KHR_display",
                           "VK_EXT_direct_mode_display",
                           "VK_EXT_acquire_drm_display",
                           "VK_EXT_acquire_xlib_display",
                           "VK_KHR_portability_enumeration"}) {
    if (has_inst_ext(cand)) {
      inst_exts.push_back(cand);
    }
  }

  VkInstanceCreateInfo ici{};
  ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
  if (has_inst_ext("VK_KHR_portability_enumeration")) {
#if defined(VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR)
    ici.flags |= VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;
#else
    ici.flags |= 0x00000001u;
#endif
  }
  ici.pApplicationInfo = &app;
  ici.enabledExtensionCount = static_cast<std::uint32_t>(inst_exts.size());
  ici.ppEnabledExtensionNames = inst_exts.data();
  if (vkCreateInstance(&ici, nullptr, &impl_->instance) != VK_SUCCESS) {
    return false;
  }

  std::uint32_t gpu_count = 0;
  vkEnumeratePhysicalDevices(impl_->instance, &gpu_count, nullptr);
  if (gpu_count == 0) {
    return false;
  }
  std::vector<VkPhysicalDevice> gpus(gpu_count);
  vkEnumeratePhysicalDevices(impl_->instance, &gpu_count, gpus.data());

  for (VkPhysicalDevice cand : gpus) {
    VkPhysicalDeviceProperties props{};
    vkGetPhysicalDeviceProperties(cand, &props);
    if (impl_->phys == VK_NULL_HANDLE || props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
      impl_->phys = cand;
      impl_->gpu_name = props.deviceName;
      impl_->timestamp_period_ns = props.limits.timestampPeriod;
      if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
        break;
      }
    }
  }

  // Enumerate queue families (graphics, dedicated transfer, compute, and Vulkan Video decode)
  std::uint32_t qf_count = 0;
  vkGetPhysicalDeviceQueueFamilyProperties(impl_->phys, &qf_count, nullptr);
  std::vector<VkQueueFamilyProperties> qfs(qf_count);
  vkGetPhysicalDeviceQueueFamilyProperties(impl_->phys, &qf_count, qfs.data());
  for (std::uint32_t i = 0; i < qf_count; ++i) {
    const auto fl = qfs[i].queueFlags;
    if ((fl & VK_QUEUE_GRAPHICS_BIT) && impl_->qf_gfx < 0) {
      impl_->qf_gfx = static_cast<int>(i);
    }
    if ((fl & VK_QUEUE_TRANSFER_BIT) && !(fl & VK_QUEUE_GRAPHICS_BIT) &&
        !(fl & VK_QUEUE_COMPUTE_BIT) && impl_->qf_tx < 0) {
      impl_->qf_tx = static_cast<int>(i);
    }
    if ((fl & VK_QUEUE_COMPUTE_BIT) && !(fl & VK_QUEUE_GRAPHICS_BIT) && impl_->qf_comp < 0) {
      impl_->qf_comp = static_cast<int>(i);
    }
    if ((fl & VK_QUEUE_VIDEO_DECODE_BIT_KHR) && impl_->qf_dec < 0) {
      impl_->qf_dec = static_cast<int>(i);
    }
  }
  if (impl_->qf_gfx < 0) {
    return false;
  }
  if (impl_->qf_tx < 0) {
    impl_->qf_tx = impl_->qf_gfx;
  }
  if (impl_->qf_comp < 0) {
    impl_->qf_comp = impl_->qf_gfx;
  }

  // Probe available device extensions for Vulkan Video H.265 decode + external FD interop
  std::uint32_t ext_cnt = 0;
  vkEnumerateDeviceExtensionProperties(impl_->phys, nullptr, &ext_cnt, nullptr);
  std::vector<VkExtensionProperties> avail_exts(ext_cnt);
  vkEnumerateDeviceExtensionProperties(impl_->phys, nullptr, &ext_cnt, avail_exts.data());
  auto has_ext = [&](std::string_view name) {
    return std::any_of(avail_exts.begin(), avail_exts.end(), [&](const VkExtensionProperties& e) {
      return std::string_view(e.extensionName) == name;
    });
  };

  if (impl_->qf_dec >= 0 &&
      has_ext(VK_KHR_VIDEO_QUEUE_EXTENSION_NAME) &&
      has_ext(VK_KHR_VIDEO_DECODE_QUEUE_EXTENSION_NAME) &&
      has_ext(VK_KHR_VIDEO_DECODE_H265_EXTENSION_NAME)) {
    impl_->enabled_exts.push_back(VK_KHR_VIDEO_QUEUE_EXTENSION_NAME);
    impl_->enabled_exts.push_back(VK_KHR_VIDEO_DECODE_QUEUE_EXTENSION_NAME);
    impl_->enabled_exts.push_back(VK_KHR_VIDEO_DECODE_H265_EXTENSION_NAME);
    impl_->has_h265_decode = true;
  } else {
    impl_->qf_dec = -1;
  }
  if (has_ext(VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME)) {
    impl_->enabled_exts.push_back(VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME);
  }
  if (has_ext(VK_KHR_EXTERNAL_SEMAPHORE_FD_EXTENSION_NAME)) {
    impl_->enabled_exts.push_back(VK_KHR_EXTERNAL_SEMAPHORE_FD_EXTENSION_NAME);
  }
  if (has_ext("VK_KHR_external_memory_win32")) {
    impl_->enabled_exts.push_back("VK_KHR_external_memory_win32");
  }
  if (has_ext("VK_KHR_external_semaphore_win32")) {
    impl_->enabled_exts.push_back("VK_KHR_external_semaphore_win32");
  }
  if (has_ext(VK_KHR_SWAPCHAIN_EXTENSION_NAME)) {
    impl_->enabled_exts.push_back(VK_KHR_SWAPCHAIN_EXTENSION_NAME);
    impl_->has_swapchain = true;
  }
  if (has_ext("VK_KHR_portability_subset")) {
    impl_->enabled_exts.push_back("VK_KHR_portability_subset");
  }
  if (has_ext("VK_EXT_full_screen_exclusive")) {
    impl_->enabled_exts.push_back("VK_EXT_full_screen_exclusive");
    impl_->has_full_screen_exclusive = true;
  }
  if (has_ext("VK_EXT_metal_objects")) {
    impl_->enabled_exts.push_back("VK_EXT_metal_objects");
    impl_->has_metal_objects = true;
  }

  std::vector<int> unique_qfs;
  for (int q : {impl_->qf_gfx, impl_->qf_tx, impl_->qf_comp, impl_->qf_dec}) {
    if (q >= 0 && std::find(unique_qfs.begin(), unique_qfs.end(), q) == unique_qfs.end()) {
      unique_qfs.push_back(q);
    }
  }
  float q_prio = 1.0f;
  std::vector<VkDeviceQueueCreateInfo> qcis;
  for (int q : unique_qfs) {
    VkDeviceQueueCreateInfo dqci{};
    dqci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    dqci.queueFamilyIndex = static_cast<std::uint32_t>(q);
    dqci.queueCount = 1;
    dqci.pQueuePriorities = &q_prio;
    qcis.push_back(dqci);
  }

  VkPhysicalDeviceProperties dev_props{};
  vkGetPhysicalDeviceProperties(impl_->phys, &dev_props);
  const bool dev_supports_1_3 = (dev_props.apiVersion >= VK_API_VERSION_1_3);

  VkPhysicalDeviceVulkan13Features supp_v13{};
  supp_v13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
  VkPhysicalDeviceVulkan12Features supp_v12{};
  supp_v12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
  supp_v12.pNext = dev_supports_1_3 ? &supp_v13 : nullptr;
  VkPhysicalDeviceVulkan11Features supp_v11{};
  supp_v11.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES;
  supp_v11.pNext = &supp_v12;
  VkPhysicalDeviceFeatures2 supp_f2{};
  supp_f2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
  supp_f2.pNext = &supp_v11;
  vkGetPhysicalDeviceFeatures2(impl_->phys, &supp_f2);

  VkPhysicalDeviceVulkan13Features v13{};
  v13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
  v13.synchronization2 = (dev_supports_1_3 && supp_v13.synchronization2) ? VK_TRUE : VK_FALSE;

  VkPhysicalDeviceVulkan12Features v12{};
  v12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
  v12.pNext = (dev_supports_1_3 && supp_v13.synchronization2) ? &v13 : nullptr;
  v12.timelineSemaphore = supp_v12.timelineSemaphore;

  VkPhysicalDeviceVulkan11Features v11{};
  v11.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES;
  v11.pNext = &v12;
  v11.multiview = supp_v11.multiview;
  v11.samplerYcbcrConversion = supp_v11.samplerYcbcrConversion;

  VkPhysicalDeviceFeatures2 f2{};
  f2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
  f2.pNext = &v11;

  VkDeviceCreateInfo dci{};
  dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
  dci.pNext = &f2;
  dci.queueCreateInfoCount = static_cast<std::uint32_t>(qcis.size());
  dci.pQueueCreateInfos = qcis.data();
  dci.enabledExtensionCount = static_cast<std::uint32_t>(impl_->enabled_exts.size());
  dci.ppEnabledExtensionNames = impl_->enabled_exts.data();
  if (vkCreateDevice(impl_->phys, &dci, nullptr, &impl_->dev) != VK_SUCCESS) {
    return false;
  }
  vkGetDeviceQueue(impl_->dev, static_cast<std::uint32_t>(impl_->qf_gfx), 0, &impl_->queue);

  VkCommandPoolCreateInfo cpci{};
  cpci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
  cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
  cpci.queueFamilyIndex = static_cast<std::uint32_t>(impl_->qf_gfx);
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

  VkQueryPoolCreateInfo qpci{};
  qpci.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
  qpci.queryType = VK_QUERY_TYPE_TIMESTAMP;
  qpci.queryCount = 4;
  if (vkCreateQueryPool(impl_->dev, &qpci, nullptr, &impl_->query_pool) != VK_SUCCESS) {
    return false;
  }

  // Probe hardware MSAA + Vulkan 1.2 min-depth resolve support for sub-pixel anti-shimmer multiview
  {
    VkPhysicalDeviceVulkan12Properties v12_props{};
    v12_props.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_PROPERTIES;
    VkPhysicalDeviceProperties2 p2{};
    p2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
    p2.pNext = &v12_props;
    vkGetPhysicalDeviceProperties2(impl_->phys, &p2);
    const VkSampleCountFlags counts = p2.properties.limits.framebufferColorSampleCounts &
                                      p2.properties.limits.framebufferDepthSampleCounts;
    const bool has_min_depth_resolve =
        (v12_props.supportedDepthResolveModes & VK_RESOLVE_MODE_MIN_BIT) != 0;
    if (has_min_depth_resolve && (counts & VK_SAMPLE_COUNT_8_BIT)) {
      impl_->mv_msaa_samples = VK_SAMPLE_COUNT_8_BIT;
    } else if (has_min_depth_resolve && (counts & VK_SAMPLE_COUNT_4_BIT)) {
      impl_->mv_msaa_samples = VK_SAMPLE_COUNT_4_BIT;
    } else {
      impl_->mv_msaa_samples = VK_SAMPLE_COUNT_1_BIT;
    }
  }

  // Allocate GPU images (FP16 HDR Multiview + Fisheye HDR + 4-Mip Dual-Kawase Bloom Pyramid)
  const std::uint32_t R = pyr_cfg.face_resolution;
  if (impl_->mv_msaa_samples > VK_SAMPLE_COUNT_1_BIT) {
    if (!impl_->create_image(
            R, R, 4, VK_FORMAT_R16G16B16A16_SFLOAT,
            VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT,
            VK_IMAGE_ASPECT_COLOR_BIT, impl_->mv_msaa_color, impl_->mv_msaa_samples) ||
        !impl_->create_image(
            R, R, 4, VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,
            VK_IMAGE_ASPECT_DEPTH_BIT, impl_->mv_msaa_depth, impl_->mv_msaa_samples)) {
      return false;
    }
  }
  if (!impl_->create_image(
          R, R, 4, VK_FORMAT_R16G16B16A16_SFLOAT,
          VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
          VK_IMAGE_ASPECT_COLOR_BIT, impl_->mv_color) ||
      !impl_->create_image(
          R, R, 4, VK_FORMAT_D32_SFLOAT,
          VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
          VK_IMAGE_ASPECT_DEPTH_BIT, impl_->mv_depth) ||
      !impl_->create_image(
          intr.width, intr.height, 1, VK_FORMAT_R16G16B16A16_SFLOAT,
          VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
          VK_IMAGE_ASPECT_COLOR_BIT, impl_->ar_fisheye_hdr) ||
      !impl_->create_image(
          intr.width, intr.height, 1, VK_FORMAT_R8G8B8A8_UNORM,
          VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
          VK_IMAGE_ASPECT_COLOR_BIT, impl_->raw_video) ||
      !impl_->create_image(
          intr.width, intr.height, 1, VK_FORMAT_R32G32B32A32_SFLOAT,
          VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
          VK_IMAGE_ASPECT_COLOR_BIT, impl_->ray_lut) ||
      !impl_->create_image(
          intr.width, intr.height, 1, VK_FORMAT_R8G8B8A8_UNORM,
          VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
          VK_IMAGE_ASPECT_COLOR_BIT, impl_->out_color)) {
    return false;
  }
  for (std::size_t i = 0; i < Impl::kBloomMips; ++i) {
    impl_->bloom_w[i] = std::max(1u, intr.width >> static_cast<std::uint32_t>(i + 1u));
    impl_->bloom_h[i] = std::max(1u, intr.height >> static_cast<std::uint32_t>(i + 1u));
    if (!impl_->create_image(
            impl_->bloom_w[i], impl_->bloom_h[i], 1, VK_FORMAT_R16G16B16A16_SFLOAT,
            VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
            VK_IMAGE_ASPECT_COLOR_BIT, impl_->bloom_mips[i])) {
      return false;
    }
  }

  // Standard Samplers + Immutable NV12 ITU-R BT.709 YCbCr Conversion Sampler
  VkSamplerCreateInfo sci{};
  sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
  sci.magFilter = VK_FILTER_LINEAR;
  sci.minFilter = VK_FILTER_LINEAR;
  sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
  sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
  sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
  if (vkCreateSampler(impl_->dev, &sci, nullptr, &impl_->linear_sampler) != VK_SUCCESS) {
    return false;
  }
  sci.magFilter = VK_FILTER_NEAREST;
  sci.minFilter = VK_FILTER_NEAREST;
  if (vkCreateSampler(impl_->dev, &sci, nullptr, &impl_->nearest_sampler) != VK_SUCCESS) {
    return false;
  }

  VkSamplerYcbcrConversionCreateInfo ycci{};
  ycci.sType = VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_CREATE_INFO;
  ycci.format = VK_FORMAT_G8_B8R8_2PLANE_420_UNORM;
  ycci.ycbcrModel = VK_SAMPLER_YCBCR_MODEL_CONVERSION_YCBCR_709;
  ycci.ycbcrRange = VK_SAMPLER_YCBCR_RANGE_ITU_NARROW;
  ycci.xChromaOffset = VK_CHROMA_LOCATION_COSITED_EVEN;
  ycci.yChromaOffset = VK_CHROMA_LOCATION_COSITED_EVEN;
  ycci.chromaFilter = VK_FILTER_LINEAR;
  if (vkCreateSamplerYcbcrConversion(impl_->dev, &ycci, nullptr, &impl_->ycbcr_conv_narrow) !=
      VK_SUCCESS) {
    return false;
  }

  VkSamplerYcbcrConversionInfo yinfo{};
  yinfo.sType = VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_INFO;
  yinfo.conversion = impl_->ycbcr_conv_narrow;

  VkSamplerCreateInfo ysci{};
  ysci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
  ysci.pNext = &yinfo;
  ysci.magFilter = VK_FILTER_LINEAR;
  ysci.minFilter = VK_FILTER_LINEAR;
  ysci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
  ysci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
  ysci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
  if (vkCreateSampler(impl_->dev, &ysci, nullptr, &impl_->ycbcr_sampler_narrow) != VK_SUCCESS) {
    return false;
  }

  VkSamplerYcbcrConversionCreateInfo ycci_full = ycci;
  ycci_full.ycbcrRange = VK_SAMPLER_YCBCR_RANGE_ITU_FULL;
  if (vkCreateSamplerYcbcrConversion(impl_->dev, &ycci_full, nullptr, &impl_->ycbcr_conv_full) !=
      VK_SUCCESS) {
    return false;
  }
  VkSamplerYcbcrConversionInfo yinfo_full{};
  yinfo_full.sType = VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_INFO;
  yinfo_full.conversion = impl_->ycbcr_conv_full;
  VkSamplerCreateInfo ysci_full = ysci;
  ysci_full.pNext = &yinfo_full;
  if (vkCreateSampler(impl_->dev, &ysci_full, nullptr, &impl_->ycbcr_sampler_full) != VK_SUCCESS) {
    return false;
  }

  // Buffers
  const VkMemoryPropertyFlags host_props =
      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
  const VkDeviceSize rgba_bytes = static_cast<VkDeviceSize>(intr.width) * intr.height * 4u;
  impl_->vbo_capacity_verts = Impl::kInitialVertices;
  if (!impl_->create_buffer(
          sizeof(MultiviewUboStd140), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, host_props, impl_->mv_ubo) ||
      !impl_->create_buffer(
          sizeof(CompositeParamsStd140), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, host_props, impl_->comp_ubo) ||
      !impl_->create_buffer(
          impl_->vbo_capacity_verts * sizeof(GpuVertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, host_props, impl_->vbo) ||
      !impl_->create_buffer(
          rgba_bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, host_props, impl_->staging_bg) ||
      !impl_->create_buffer(
          rgba_bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, host_props, impl_->staging_readback)) {
    return false;
  }

  // Upload precomputed 2D Kannala-Brandt RGBA32F unit-ray LUT once
  {
    const std::vector<float> lut_data = generate_ray_lut_rgba32f(intr);
    Impl::BufferAlloc lut_stage{};
    const VkDeviceSize lut_bytes = lut_data.size() * sizeof(float);
    if (!impl_->create_buffer(lut_bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, host_props, lut_stage)) {
      return false;
    }
    std::memcpy(lut_stage.mapped, lut_data.data(), lut_bytes);

    VkCommandBufferBeginInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(impl_->cmd, &bi);

    VkImageMemoryBarrier imb{};
    imb.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    imb.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    imb.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    imb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    imb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    imb.image = impl_->ray_lut.image;
    imb.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    imb.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    vkCmdPipelineBarrier(
        impl_->cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
        0, 0, nullptr, 0, nullptr, 1, &imb);

    VkBufferImageCopy bic{};
    bic.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    bic.imageExtent = {intr.width, intr.height, 1};
    vkCmdCopyBufferToImage(
        impl_->cmd, lut_stage.buf, impl_->ray_lut.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &bic);

    imb.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    imb.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    imb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    imb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    vkCmdPipelineBarrier(
        impl_->cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
        0, 0, nullptr, 0, nullptr, 1, &imb);

    vkEndCommandBuffer(impl_->cmd);
    VkSubmitInfo si{};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &impl_->cmd;
    vkQueueSubmit(impl_->queue, 1, &si, VK_NULL_HANDLE);
    vkQueueWaitIdle(impl_->queue);
    impl_->destroy_buffer(lut_stage);
  }

  // Pass 1: 4-Face VK_KHR_multiview RenderPass (viewMask = 0x0F, 8x/4x hardware MSAA + MIN depth resolve)
  if (impl_->mv_msaa_samples > VK_SAMPLE_COUNT_1_BIT) {
    std::array<VkAttachmentDescription2, 4> atts{};
    for (auto& a : atts) {
      a.sType = VK_STRUCTURE_TYPE_ATTACHMENT_DESCRIPTION_2;
      a.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
      a.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
      a.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    }
    // [0] MSAA FP16 HDR color
    atts[0].format = VK_FORMAT_R16G16B16A16_SFLOAT;
    atts[0].samples = impl_->mv_msaa_samples;
    atts[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    atts[0].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    atts[0].finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    // [1] MSAA depth
    atts[1].format = VK_FORMAT_D32_SFLOAT;
    atts[1].samples = impl_->mv_msaa_samples;
    atts[1].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    atts[1].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    atts[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    // [2] Resolved 1x sampled FP16 HDR color
    atts[2].format = VK_FORMAT_R16G16B16A16_SFLOAT;
    atts[2].samples = VK_SAMPLE_COUNT_1_BIT;
    atts[2].loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    atts[2].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    atts[2].finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    // [3] Resolved 1x MIN-resolved depth (preserves closest obstacle silhouette ray distance!)
    atts[3].format = VK_FORMAT_D32_SFLOAT;
    atts[3].samples = VK_SAMPLE_COUNT_1_BIT;
    atts[3].loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    atts[3].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    atts[3].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;

    VkAttachmentReference2 color_ref{
        VK_STRUCTURE_TYPE_ATTACHMENT_REFERENCE_2, nullptr, 0,
        VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_ASPECT_COLOR_BIT};
    VkAttachmentReference2 depth_ref{
        VK_STRUCTURE_TYPE_ATTACHMENT_REFERENCE_2, nullptr, 1,
        VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL, VK_IMAGE_ASPECT_DEPTH_BIT};
    VkAttachmentReference2 color_res_ref{
        VK_STRUCTURE_TYPE_ATTACHMENT_REFERENCE_2, nullptr, 2,
        VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_ASPECT_COLOR_BIT};
    VkAttachmentReference2 depth_res_ref{
        VK_STRUCTURE_TYPE_ATTACHMENT_REFERENCE_2, nullptr, 3,
        VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL, VK_IMAGE_ASPECT_DEPTH_BIT};

    VkSubpassDescriptionDepthStencilResolve dsr{};
    dsr.sType = VK_STRUCTURE_TYPE_SUBPASS_DESCRIPTION_DEPTH_STENCIL_RESOLVE;
    dsr.depthResolveMode = VK_RESOLVE_MODE_MIN_BIT;
    dsr.stencilResolveMode = VK_RESOLVE_MODE_NONE;
    dsr.pDepthStencilResolveAttachment = &depth_res_ref;

    const std::uint32_t view_mask = 0x0Fu;
    VkSubpassDescription2 sub{};
    sub.sType = VK_STRUCTURE_TYPE_SUBPASS_DESCRIPTION_2;
    sub.pNext = &dsr;
    sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    sub.viewMask = view_mask;
    sub.colorAttachmentCount = 1;
    sub.pColorAttachments = &color_ref;
    sub.pResolveAttachments = &color_res_ref;
    sub.pDepthStencilAttachment = &depth_ref;

    VkSubpassDependency2 dep{};
    dep.sType = VK_STRUCTURE_TYPE_SUBPASS_DEPENDENCY_2;
    dep.srcSubpass = 0;
    dep.dstSubpass = VK_SUBPASS_EXTERNAL;
    dep.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                       VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    dep.dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    dep.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                        VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    dep.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;

    VkRenderPassCreateInfo2 rpci{};
    rpci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO_2;
    rpci.attachmentCount = static_cast<std::uint32_t>(atts.size());
    rpci.pAttachments = atts.data();
    rpci.subpassCount = 1;
    rpci.pSubpasses = &sub;
    rpci.dependencyCount = 1;
    rpci.pDependencies = &dep;
    rpci.correlatedViewMaskCount = 1;
    rpci.pCorrelatedViewMasks = &view_mask;
    if (vkCreateRenderPass2(impl_->dev, &rpci, nullptr, &impl_->mv_render_pass) != VK_SUCCESS) {
      return false;
    }

    std::array<VkImageView, 4> fb_views = {
        impl_->mv_msaa_color.view, impl_->mv_msaa_depth.view,
        impl_->mv_color.view, impl_->mv_depth.view};
    VkFramebufferCreateInfo fbci{};
    fbci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fbci.renderPass = impl_->mv_render_pass;
    fbci.attachmentCount = 4;
    fbci.pAttachments = fb_views.data();
    fbci.width = R;
    fbci.height = R;
    fbci.layers = 1;
    if (vkCreateFramebuffer(impl_->dev, &fbci, nullptr, &impl_->mv_fb) != VK_SUCCESS) {
      return false;
    }
  } else {
    std::array<VkAttachmentDescription, 2> atts{};
    atts[0].format = VK_FORMAT_R16G16B16A16_SFLOAT;
    atts[0].samples = VK_SAMPLE_COUNT_1_BIT;
    atts[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    atts[0].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    atts[0].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    atts[0].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    atts[0].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    atts[0].finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

    atts[1].format = VK_FORMAT_D32_SFLOAT;
    atts[1].samples = VK_SAMPLE_COUNT_1_BIT;
    atts[1].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    atts[1].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    atts[1].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    atts[1].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    atts[1].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    atts[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;

    VkAttachmentReference color_ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkAttachmentReference depth_ref{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};

    VkSubpassDescription sub{};
    sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    sub.colorAttachmentCount = 1;
    sub.pColorAttachments = &color_ref;
    sub.pDepthStencilAttachment = &depth_ref;

    VkSubpassDependency dep{};
    dep.srcSubpass = 0;
    dep.dstSubpass = VK_SUBPASS_EXTERNAL;
    dep.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT |
                       VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
    dep.dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
    dep.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT |
                        VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
    dep.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;

    const std::uint32_t view_mask = 0x0Fu;
    VkRenderPassMultiviewCreateInfo mvci{};
    mvci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_MULTIVIEW_CREATE_INFO;
    mvci.subpassCount = 1;
    mvci.pViewMasks = &view_mask;
    mvci.correlationMaskCount = 1;
    mvci.pCorrelationMasks = &view_mask;

    VkRenderPassCreateInfo rpci{};
    rpci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    rpci.pNext = &mvci;
    rpci.attachmentCount = static_cast<std::uint32_t>(atts.size());
    rpci.pAttachments = atts.data();
    rpci.subpassCount = 1;
    rpci.pSubpasses = &sub;
    rpci.dependencyCount = 1;
    rpci.pDependencies = &dep;
    if (vkCreateRenderPass(impl_->dev, &rpci, nullptr, &impl_->mv_render_pass) != VK_SUCCESS) {
      return false;
    }

    std::array<VkImageView, 2> fb_views = {impl_->mv_color.view, impl_->mv_depth.view};
    VkFramebufferCreateInfo fbci{};
    fbci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fbci.renderPass = impl_->mv_render_pass;
    fbci.attachmentCount = 2;
    fbci.pAttachments = fb_views.data();
    fbci.width = R;
    fbci.height = R;
    fbci.layers = 1;
    if (vkCreateFramebuffer(impl_->dev, &fbci, nullptr, &impl_->mv_fb) != VK_SUCCESS) {
      return false;
    }
  }

  // Pass 2A/2B/2C: FP16 HDR AR Extract + Dual-Kawase Bloom Down/Up + Final Composite RenderPasses
  {
    auto make_fp16_pass = [&](VkImageLayout init_layout,
                              VkAttachmentLoadOp load_op,
                              VkRenderPass& out_rp) -> bool {
      VkAttachmentDescription att{};
      att.format = VK_FORMAT_R16G16B16A16_SFLOAT;
      att.samples = VK_SAMPLE_COUNT_1_BIT;
      att.loadOp = load_op;
      att.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
      att.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
      att.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
      att.initialLayout = init_layout;
      att.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

      VkAttachmentReference color_ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
      VkSubpassDescription sub{};
      sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
      sub.colorAttachmentCount = 1;
      sub.pColorAttachments = &color_ref;

      std::array<VkSubpassDependency, 2> deps{};
      deps[0].srcSubpass = VK_SUBPASS_EXTERNAL;
      deps[0].dstSubpass = 0;
      deps[0].srcStageMask =
          VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
      deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
      deps[0].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
      deps[0].dstAccessMask =
          VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;

      deps[1].srcSubpass = 0;
      deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
      deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
      deps[1].dstStageMask =
          VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
      deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
      deps[1].dstAccessMask =
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_READ_BIT |
          VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;

      VkRenderPassCreateInfo rpci{};
      rpci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
      rpci.attachmentCount = 1;
      rpci.pAttachments = &att;
      rpci.subpassCount = 1;
      rpci.pSubpasses = &sub;
      rpci.dependencyCount = static_cast<std::uint32_t>(deps.size());
      rpci.pDependencies = deps.data();
      return vkCreateRenderPass(impl_->dev, &rpci, nullptr, &out_rp) == VK_SUCCESS;
    };

    if (!make_fp16_pass(VK_IMAGE_LAYOUT_UNDEFINED, VK_ATTACHMENT_LOAD_OP_DONT_CARE, impl_->ar_extract_rp) ||
        !make_fp16_pass(VK_IMAGE_LAYOUT_UNDEFINED, VK_ATTACHMENT_LOAD_OP_DONT_CARE, impl_->bloom_down_rp) ||
        !make_fp16_pass(VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ATTACHMENT_LOAD_OP_LOAD, impl_->bloom_up_rp)) {
      return false;
    }

    VkFramebufferCreateInfo ex_fbci{};
    ex_fbci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    ex_fbci.renderPass = impl_->ar_extract_rp;
    ex_fbci.attachmentCount = 1;
    ex_fbci.pAttachments = &impl_->ar_fisheye_hdr.view;
    ex_fbci.width = intr.width;
    ex_fbci.height = intr.height;
    ex_fbci.layers = 1;
    if (vkCreateFramebuffer(impl_->dev, &ex_fbci, nullptr, &impl_->ar_extract_fb) != VK_SUCCESS) {
      return false;
    }

    for (std::size_t i = 0; i < Impl::kBloomMips; ++i) {
      VkFramebufferCreateInfo bd_fbci{};
      bd_fbci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
      bd_fbci.renderPass = impl_->bloom_down_rp;
      bd_fbci.attachmentCount = 1;
      bd_fbci.pAttachments = &impl_->bloom_mips[i].view;
      bd_fbci.width = impl_->bloom_w[i];
      bd_fbci.height = impl_->bloom_h[i];
      bd_fbci.layers = 1;
      if (vkCreateFramebuffer(impl_->dev, &bd_fbci, nullptr, &impl_->bloom_down_fbs[i]) != VK_SUCCESS) {
        return false;
      }
      if (i + 1u < Impl::kBloomMips) {
        VkFramebufferCreateInfo bu_fbci = bd_fbci;
        bu_fbci.renderPass = impl_->bloom_up_rp;
        if (vkCreateFramebuffer(impl_->dev, &bu_fbci, nullptr, &impl_->bloom_up_fbs[i]) != VK_SUCCESS) {
          return false;
        }
      }
    }

    VkAttachmentDescription att{};
    att.format = VK_FORMAT_R8G8B8A8_UNORM;
    att.samples = VK_SAMPLE_COUNT_1_BIT;
    att.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    att.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    att.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    att.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    att.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    att.finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;

    VkAttachmentReference color_ref{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkSubpassDescription sub{};
    sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    sub.colorAttachmentCount = 1;
    sub.pColorAttachments = &color_ref;

    VkRenderPassCreateInfo rpci{};
    rpci.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    rpci.attachmentCount = 1;
    rpci.pAttachments = &att;
    rpci.subpassCount = 1;
    rpci.pSubpasses = &sub;
    if (vkCreateRenderPass(impl_->dev, &rpci, nullptr, &impl_->comp_render_pass) != VK_SUCCESS) {
      return false;
    }

    VkFramebufferCreateInfo fbci{};
    fbci.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
    fbci.renderPass = impl_->comp_render_pass;
    fbci.attachmentCount = 1;
    fbci.pAttachments = &impl_->out_color.view;
    fbci.width = intr.width;
    fbci.height = intr.height;
    fbci.layers = 1;
    if (vkCreateFramebuffer(impl_->dev, &fbci, nullptr, &impl_->comp_fb) != VK_SUCCESS) {
      return false;
    }
  }

  // Descriptor Layouts & Pipelines (RGBA8 + Zero-Copy NV12 Immutable YCbCr Sampler)
  {
    VkDescriptorSetLayoutBinding b0{};
    b0.binding = 0;
    b0.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    b0.descriptorCount = 1;
    b0.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
    VkDescriptorSetLayoutCreateInfo dslci{};
    dslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    dslci.bindingCount = 1;
    dslci.pBindings = &b0;
    if (vkCreateDescriptorSetLayout(impl_->dev, &dslci, nullptr, &impl_->mv_dsl) != VK_SUCCESS) {
      return false;
    }
    VkPipelineLayoutCreateInfo plci{};
    plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    plci.setLayoutCount = 1;
    plci.pSetLayouts = &impl_->mv_dsl;
    if (vkCreatePipelineLayout(impl_->dev, &plci, nullptr, &impl_->mv_pipe_layout) != VK_SUCCESS) {
      return false;
    }

    std::array<VkDescriptorSetLayoutBinding, 5> cb{};
    for (std::uint32_t i = 0; i < 4; ++i) {
      cb[i].binding = i;
      cb[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
      cb[i].descriptorCount = 1;
      cb[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    }
    cb[4].binding = 4;
    cb[4].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    cb[4].descriptorCount = 1;
    cb[4].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;

    VkDescriptorSetLayoutCreateInfo cdslci{};
    cdslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    cdslci.bindingCount = 5;
    cdslci.pBindings = cb.data();
    if (vkCreateDescriptorSetLayout(impl_->dev, &cdslci, nullptr, &impl_->comp_dsl) != VK_SUCCESS) {
      return false;
    }
    VkPipelineLayoutCreateInfo cplci{};
    cplci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    cplci.setLayoutCount = 1;
    cplci.pSetLayouts = &impl_->comp_dsl;
    if (vkCreatePipelineLayout(impl_->dev, &cplci, nullptr, &impl_->comp_pipe_layout) != VK_SUCCESS) {
      return false;
    }

    // NV12 YCbCr variant: binding 0 MUST specify pImmutableSamplers per Vulkan spec
    std::array<VkDescriptorSetLayoutBinding, 5> cb_nv12 = cb;
    cb_nv12[0].pImmutableSamplers = &impl_->ycbcr_sampler_narrow;
    VkDescriptorSetLayoutCreateInfo cdslci_nv12{};
    cdslci_nv12.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    cdslci_nv12.bindingCount = 5;
    cdslci_nv12.pBindings = cb_nv12.data();
    if (vkCreateDescriptorSetLayout(impl_->dev, &cdslci_nv12, nullptr, &impl_->comp_dsl_nv12) !=
        VK_SUCCESS) {
      return false;
    }
    VkPipelineLayoutCreateInfo cplci_nv12{};
    cplci_nv12.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    cplci_nv12.setLayoutCount = 1;
    cplci_nv12.pSetLayouts = &impl_->comp_dsl_nv12;
    if (vkCreatePipelineLayout(impl_->dev, &cplci_nv12, nullptr, &impl_->comp_pipe_layout_nv12) !=
        VK_SUCCESS) {
      return false;
    }

    std::array<VkDescriptorSetLayoutBinding, 5> cb_nv12_full = cb;
    cb_nv12_full[0].pImmutableSamplers = &impl_->ycbcr_sampler_full;
    VkDescriptorSetLayoutCreateInfo cdslci_nv12_full{};
    cdslci_nv12_full.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    cdslci_nv12_full.bindingCount = 5;
    cdslci_nv12_full.pBindings = cb_nv12_full.data();
    if (vkCreateDescriptorSetLayout(
            impl_->dev, &cdslci_nv12_full, nullptr, &impl_->comp_dsl_nv12_full) != VK_SUCCESS) {
      return false;
    }
    VkPipelineLayoutCreateInfo cplci_nv12_full{};
    cplci_nv12_full.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    cplci_nv12_full.setLayoutCount = 1;
    cplci_nv12_full.pSetLayouts = &impl_->comp_dsl_nv12_full;
    if (vkCreatePipelineLayout(
            impl_->dev, &cplci_nv12_full, nullptr, &impl_->comp_pipe_layout_nv12_full) !=
        VK_SUCCESS) {
      return false;
    }

    // AR Extract Descriptor Layout (0=ray_lut, 1=mv_color, 2=mv_depth, 3=comp_ubo)
    std::array<VkDescriptorSetLayoutBinding, 4> ex_b{};
    for (std::uint32_t i = 0; i < 3; ++i) {
      ex_b[i].binding = i;
      ex_b[i].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
      ex_b[i].descriptorCount = 1;
      ex_b[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    }
    ex_b[3].binding = 3;
    ex_b[3].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    ex_b[3].descriptorCount = 1;
    ex_b[3].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    VkDescriptorSetLayoutCreateInfo ex_dslci{};
    ex_dslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    ex_dslci.bindingCount = 4;
    ex_dslci.pBindings = ex_b.data();
    if (vkCreateDescriptorSetLayout(impl_->dev, &ex_dslci, nullptr, &impl_->ar_extract_dsl) != VK_SUCCESS) {
      return false;
    }
    VkPipelineLayoutCreateInfo ex_plci{};
    ex_plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    ex_plci.setLayoutCount = 1;
    ex_plci.pSetLayouts = &impl_->ar_extract_dsl;
    if (vkCreatePipelineLayout(impl_->dev, &ex_plci, nullptr, &impl_->ar_extract_pipe_layout) != VK_SUCCESS) {
      return false;
    }

    // Bloom Single-Sampler Descriptor Layout + Down/Up Push-Constant Pipeline Layouts
    VkDescriptorSetLayoutBinding bl_b{};
    bl_b.binding = 0;
    bl_b.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bl_b.descriptorCount = 1;
    bl_b.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    VkDescriptorSetLayoutCreateInfo bl_dslci{};
    bl_dslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    bl_dslci.bindingCount = 1;
    bl_dslci.pBindings = &bl_b;
    if (vkCreateDescriptorSetLayout(impl_->dev, &bl_dslci, nullptr, &impl_->bloom_dsl) != VK_SUCCESS) {
      return false;
    }
    VkPushConstantRange bd_pcr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(BloomDownPush)};
    VkPipelineLayoutCreateInfo bd_plci{};
    bd_plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    bd_plci.setLayoutCount = 1;
    bd_plci.pSetLayouts = &impl_->bloom_dsl;
    bd_plci.pushConstantRangeCount = 1;
    bd_plci.pPushConstantRanges = &bd_pcr;
    if (vkCreatePipelineLayout(impl_->dev, &bd_plci, nullptr, &impl_->bloom_down_pipe_layout) != VK_SUCCESS) {
      return false;
    }
    VkPushConstantRange bu_pcr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(BloomUpPush)};
    VkPipelineLayoutCreateInfo bu_plci{};
    bu_plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    bu_plci.setLayoutCount = 1;
    bu_plci.pSetLayouts = &impl_->bloom_dsl;
    bu_plci.pushConstantRangeCount = 1;
    bu_plci.pPushConstantRanges = &bu_pcr;
    if (vkCreatePipelineLayout(impl_->dev, &bu_plci, nullptr, &impl_->bloom_up_pipe_layout) != VK_SUCCESS) {
      return false;
    }

    VkShaderModule mv_vs = impl_->create_shader(spv_dir, "multiview_depth_ar.vert.spv");
    VkShaderModule mv_fs = impl_->create_shader(spv_dir, "multiview_depth_ar.frag.spv");
    VkShaderModule cp_vs = impl_->create_shader(spv_dir, "fullscreen_ray_lut.vert.spv");
    VkShaderModule ex_fs = impl_->create_shader(spv_dir, "ray_lut_ar_extract.frag.spv");
    VkShaderModule bd_fs = impl_->create_shader(spv_dir, "bloom_downsample.frag.spv");
    VkShaderModule bu_fs = impl_->create_shader(spv_dir, "bloom_upsample.frag.spv");
    VkShaderModule cp_fs = impl_->create_shader(spv_dir, "fullscreen_ray_lut.frag.spv");
    VkShaderModule hud_vs = impl_->create_shader(spv_dir, "screen_space_hud.vert.spv");
    VkShaderModule hud_fs = impl_->create_shader(spv_dir, "screen_space_hud.frag.spv");
    if (!mv_vs || !mv_fs || !cp_vs || !ex_fs || !bd_fs || !bu_fs || !cp_fs || !hud_vs || !hud_fs) {
      return false;
    }

    VkPipelineShaderStageCreateInfo mv_stages[2] = {
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_VERTEX_BIT, mv_vs, "main", nullptr},
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_FRAGMENT_BIT, mv_fs, "main", nullptr},
    };

    VkVertexInputBindingDescription vib{0, sizeof(GpuVertex), VK_VERTEX_INPUT_RATE_VERTEX};
    VkVertexInputAttributeDescription via[2] = {
        {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(GpuVertex, pos)},
        {1, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(GpuVertex, rgba)},
    };
    VkPipelineVertexInputStateCreateInfo pvi{};
    pvi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    pvi.vertexBindingDescriptionCount = 1;
    pvi.pVertexBindingDescriptions = &vib;
    pvi.vertexAttributeDescriptionCount = 2;
    pvi.pVertexAttributeDescriptions = via;

    VkPipelineInputAssemblyStateCreateInfo pia{};
    pia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    pia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

    VkViewport vp_mv{0.0f, 0.0f, static_cast<float>(R), static_cast<float>(R), 0.0f, 1.0f};
    VkRect2D sc_mv{{0, 0}, {R, R}};
    VkPipelineViewportStateCreateInfo pvp{};
    pvp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    pvp.viewportCount = 1;
    pvp.pViewports = &vp_mv;
    pvp.scissorCount = 1;
    pvp.pScissors = &sc_mv;

    VkPipelineRasterizationStateCreateInfo prs{};
    prs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    prs.polygonMode = VK_POLYGON_MODE_FILL;
    prs.cullMode = VK_CULL_MODE_NONE;
    prs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    prs.lineWidth = 1.0f;

    VkPipelineMultisampleStateCreateInfo pms_mv{};
    pms_mv.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    pms_mv.rasterizationSamples = impl_->mv_msaa_samples;

    VkPipelineMultisampleStateCreateInfo pms_cp{};
    pms_cp.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    pms_cp.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

    VkPipelineDepthStencilStateCreateInfo pds{};
    pds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    pds.depthTestEnable = VK_TRUE;
    pds.depthWriteEnable = VK_TRUE;
    pds.depthCompareOp = VK_COMPARE_OP_LESS;

    VkPipelineColorBlendAttachmentState cba_occ{};
    cba_occ.colorWriteMask = 0;
    VkPipelineColorBlendStateCreateInfo pcb_occ{};
    pcb_occ.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    pcb_occ.attachmentCount = 1;
    pcb_occ.pAttachments = &cba_occ;

    VkGraphicsPipelineCreateInfo gpci{};
    gpci.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    gpci.stageCount = 2;
    gpci.pStages = mv_stages;
    gpci.pVertexInputState = &pvi;
    gpci.pInputAssemblyState = &pia;
    gpci.pViewportState = &pvp;
    gpci.pRasterizationState = &prs;
    gpci.pMultisampleState = &pms_mv;
    gpci.pDepthStencilState = &pds;
    gpci.pColorBlendState = &pcb_occ;
    gpci.layout = impl_->mv_pipe_layout;
    gpci.renderPass = impl_->mv_render_pass;
    gpci.subpass = 0;
    if (vkCreateGraphicsPipelines(impl_->dev, VK_NULL_HANDLE, 1, &gpci, nullptr, &impl_->mv_occ_pipe) !=
        VK_SUCCESS) {
      return false;
    }

    VkPipelineColorBlendAttachmentState cba_ar{};
    cba_ar.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                            VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    VkPipelineColorBlendStateCreateInfo pcb_ar{};
    pcb_ar.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    pcb_ar.attachmentCount = 1;
    pcb_ar.pAttachments = &cba_ar;
    gpci.pColorBlendState = &pcb_ar;
    if (vkCreateGraphicsPipelines(impl_->dev, VK_NULL_HANDLE, 1, &gpci, nullptr, &impl_->mv_ar_pipe) !=
        VK_SUCCESS) {
      return false;
    }

    // Premultiplied alpha multiview pipeline for far-to-near sorted translucent peer trails/reticles.
    // Keep depthTestEnable = VK_TRUE (so .glb trees & foreground gates occlude contrails) while
    // setting depthWriteEnable = VK_FALSE so feathered translucent plume strips never Z-clip each other.
    VkPipelineDepthStencilStateCreateInfo pds_trans = pds;
    pds_trans.depthWriteEnable = VK_FALSE;
    VkPipelineColorBlendAttachmentState cba_trans{};
    cba_trans.blendEnable = VK_TRUE;
    cba_trans.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
    cba_trans.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cba_trans.colorBlendOp = VK_BLEND_OP_ADD;
    cba_trans.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cba_trans.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cba_trans.alphaBlendOp = VK_BLEND_OP_ADD;
    cba_trans.colorWriteMask = cba_ar.colorWriteMask;
    VkPipelineColorBlendStateCreateInfo pcb_trans{};
    pcb_trans.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    pcb_trans.attachmentCount = 1;
    pcb_trans.pAttachments = &cba_trans;
    VkGraphicsPipelineCreateInfo gpci_trans = gpci;
    gpci_trans.pDepthStencilState = &pds_trans;
    gpci_trans.pColorBlendState = &pcb_trans;
    if (vkCreateGraphicsPipelines(
            impl_->dev, VK_NULL_HANDLE, 1, &gpci_trans, nullptr, &impl_->mv_translucent_ar_pipe) !=
        VK_SUCCESS) {
      return false;
    }

    // Intentional occlusion-bypass ("X-Ray / Behind-Wall Reveal") pipeline:
    // Renders strictly where virtual depth > static .glb terrain depth (`VK_COMPARE_OP_GREATER`)
    // without modifying depth (`depthWriteEnable = VK_FALSE`).
    VkPipelineDepthStencilStateCreateInfo pds_xray = pds_trans;
    pds_xray.depthCompareOp = VK_COMPARE_OP_GREATER;
    VkGraphicsPipelineCreateInfo gpci_xray = gpci_trans;
    gpci_xray.pDepthStencilState = &pds_xray;
    if (vkCreateGraphicsPipelines(
            impl_->dev, VK_NULL_HANDLE, 1, &gpci_xray, nullptr, &impl_->mv_xray_translucent_pipe) !=
        VK_SUCCESS) {
      return false;
    }

    VkPipelineShaderStageCreateInfo cp_stages[2] = {
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_VERTEX_BIT, cp_vs, "main", nullptr},
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_FRAGMENT_BIT, cp_fs, "main", nullptr},
    };
    VkPipelineVertexInputStateCreateInfo empty_vi{};
    empty_vi.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    VkViewport vp_cp{
        0.0f, 0.0f, static_cast<float>(intr.width), static_cast<float>(intr.height), 0.0f, 1.0f};
    VkRect2D sc_cp{{0, 0}, {intr.width, intr.height}};
    VkPipelineViewportStateCreateInfo pvp_cp{};
    pvp_cp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    pvp_cp.viewportCount = 1;
    pvp_cp.pViewports = &vp_cp;
    pvp_cp.scissorCount = 1;
    pvp_cp.pScissors = &sc_cp;

    VkPipelineDepthStencilStateCreateInfo pds_off{};
    pds_off.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    VkGraphicsPipelineCreateInfo cgpci{};
    cgpci.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    cgpci.stageCount = 2;
    cgpci.pStages = cp_stages;
    cgpci.pVertexInputState = &empty_vi;
    cgpci.pInputAssemblyState = &pia;
    cgpci.pViewportState = &pvp_cp;
    cgpci.pRasterizationState = &prs;
    cgpci.pMultisampleState = &pms_cp;
    cgpci.pDepthStencilState = &pds_off;
    cgpci.pColorBlendState = &pcb_ar;
    cgpci.layout = impl_->comp_pipe_layout;
    cgpci.renderPass = impl_->comp_render_pass;
    cgpci.subpass = 0;
    const VkResult r_rgba =
        vkCreateGraphicsPipelines(impl_->dev, VK_NULL_HANDLE, 1, &cgpci, nullptr, &impl_->comp_pipe);

    cgpci.layout = impl_->comp_pipe_layout_nv12;
    const VkResult r_nv12 =
        vkCreateGraphicsPipelines(impl_->dev, VK_NULL_HANDLE, 1, &cgpci, nullptr, &impl_->comp_pipe_nv12);

    cgpci.layout = impl_->comp_pipe_layout_nv12_full;
    const VkResult r_nv12_full = vkCreateGraphicsPipelines(
        impl_->dev, VK_NULL_HANDLE, 1, &cgpci, nullptr, &impl_->comp_pipe_nv12_full);

    // FP16 HDR AR Extract Pipeline
    VkPipelineShaderStageCreateInfo ex_stages[2] = {
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_VERTEX_BIT, cp_vs, "main", nullptr},
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_FRAGMENT_BIT, ex_fs, "main", nullptr},
    };
    VkGraphicsPipelineCreateInfo ex_gpci = cgpci;
    ex_gpci.pStages = ex_stages;
    ex_gpci.layout = impl_->ar_extract_pipe_layout;
    ex_gpci.renderPass = impl_->ar_extract_rp;
    const VkResult r_extract = vkCreateGraphicsPipelines(
        impl_->dev, VK_NULL_HANDLE, 1, &ex_gpci, nullptr, &impl_->ar_extract_pipe);

    // Dual-Kawase Bloom Downsample & Additive Tent Upsample Pipelines (Dynamic Viewport/Scissor)
    VkDynamicState dyn_states[2] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo pdyn{};
    pdyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    pdyn.dynamicStateCount = 2;
    pdyn.pDynamicStates = dyn_states;

    VkPipelineShaderStageCreateInfo bd_stages[2] = {
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_VERTEX_BIT, cp_vs, "main", nullptr},
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_FRAGMENT_BIT, bd_fs, "main", nullptr},
    };
    VkGraphicsPipelineCreateInfo bd_gpci = cgpci;
    bd_gpci.pStages = bd_stages;
    bd_gpci.pDynamicState = &pdyn;
    bd_gpci.layout = impl_->bloom_down_pipe_layout;
    bd_gpci.renderPass = impl_->bloom_down_rp;
    const VkResult r_bdown = vkCreateGraphicsPipelines(
        impl_->dev, VK_NULL_HANDLE, 1, &bd_gpci, nullptr, &impl_->bloom_down_pipe);

    VkPipelineShaderStageCreateInfo bu_stages[2] = {
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_VERTEX_BIT, cp_vs, "main", nullptr},
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_FRAGMENT_BIT, bu_fs, "main", nullptr},
    };
    VkPipelineColorBlendAttachmentState cba_add{};
    cba_add.blendEnable = VK_TRUE;
    cba_add.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
    cba_add.dstColorBlendFactor = VK_BLEND_FACTOR_ONE;
    cba_add.colorBlendOp = VK_BLEND_OP_ADD;
    cba_add.srcAlphaBlendFactor = VK_BLEND_FACTOR_ZERO;
    cba_add.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cba_add.alphaBlendOp = VK_BLEND_OP_ADD;
    cba_add.colorWriteMask = cba_ar.colorWriteMask;
    VkPipelineColorBlendStateCreateInfo pcb_add{};
    pcb_add.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    pcb_add.attachmentCount = 1;
    pcb_add.pAttachments = &cba_add;

    VkGraphicsPipelineCreateInfo bu_gpci = bd_gpci;
    bu_gpci.pStages = bu_stages;
    bu_gpci.pColorBlendState = &pcb_add;
    bu_gpci.layout = impl_->bloom_up_pipe_layout;
    bu_gpci.renderPass = impl_->bloom_up_rp;
    const VkResult r_bup = vkCreateGraphicsPipelines(
        impl_->dev, VK_NULL_HANDLE, 1, &bu_gpci, nullptr, &impl_->bloom_up_pipe);

    // Post-LUT 2D Screen-Space Peripheral & Micro-HUD Pipeline
    VkPipelineLayoutCreateInfo hud_plci{};
    hud_plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    const VkResult r_hud_layout =
        vkCreatePipelineLayout(impl_->dev, &hud_plci, nullptr, &impl_->comp_hud_pipe_layout);

    VkPipelineShaderStageCreateInfo hud_stages[2] = {
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_VERTEX_BIT, hud_vs, "main", nullptr},
        {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0,
         VK_SHADER_STAGE_FRAGMENT_BIT, hud_fs, "main", nullptr},
    };
    VkPipelineColorBlendAttachmentState cba_hud{};
    cba_hud.blendEnable = VK_TRUE;
    cba_hud.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
    cba_hud.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    cba_hud.colorBlendOp = VK_BLEND_OP_ADD;
    cba_hud.srcAlphaBlendFactor = VK_BLEND_FACTOR_ZERO;
    cba_hud.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    cba_hud.alphaBlendOp = VK_BLEND_OP_ADD;
    cba_hud.colorWriteMask = cba_ar.colorWriteMask;
    VkPipelineColorBlendStateCreateInfo pcb_hud{};
    pcb_hud.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    pcb_hud.attachmentCount = 1;
    pcb_hud.pAttachments = &cba_hud;

    VkGraphicsPipelineCreateInfo hud_gpci = cgpci;
    hud_gpci.pStages = hud_stages;
    hud_gpci.pVertexInputState = &pvi;
    hud_gpci.pColorBlendState = &pcb_hud;
    hud_gpci.layout = impl_->comp_hud_pipe_layout;
    const VkResult r_hud_pipe =
        (r_hud_layout == VK_SUCCESS)
            ? vkCreateGraphicsPipelines(
                  impl_->dev, VK_NULL_HANDLE, 1, &hud_gpci, nullptr, &impl_->comp_hud_pipe)
            : r_hud_layout;

    vkDestroyShaderModule(impl_->dev, mv_vs, nullptr);
    vkDestroyShaderModule(impl_->dev, mv_fs, nullptr);
    vkDestroyShaderModule(impl_->dev, cp_vs, nullptr);
    vkDestroyShaderModule(impl_->dev, ex_fs, nullptr);
    vkDestroyShaderModule(impl_->dev, bd_fs, nullptr);
    vkDestroyShaderModule(impl_->dev, bu_fs, nullptr);
    vkDestroyShaderModule(impl_->dev, cp_fs, nullptr);
    vkDestroyShaderModule(impl_->dev, hud_vs, nullptr);
    vkDestroyShaderModule(impl_->dev, hud_fs, nullptr);
    if (r_rgba != VK_SUCCESS || r_nv12 != VK_SUCCESS || r_nv12_full != VK_SUCCESS ||
        r_extract != VK_SUCCESS || r_bdown != VK_SUCCESS || r_bup != VK_SUCCESS ||
        r_hud_pipe != VK_SUCCESS) {
      return false;
    }
  }

  // Descriptor Pool & Set Binding
  {
    VkDescriptorPoolSize sizes[2] = {
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 16},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 36},
    };
    VkDescriptorPoolCreateInfo dpci{};
    dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    dpci.maxSets = 16;
    dpci.poolSizeCount = 2;
    dpci.pPoolSizes = sizes;
    if (vkCreateDescriptorPool(impl_->dev, &dpci, nullptr, &impl_->desc_pool) != VK_SUCCESS) {
      return false;
    }

    std::array<VkDescriptorSetLayout, 10> layouts = {
        impl_->mv_dsl,
        impl_->ar_extract_dsl,
        impl_->bloom_dsl,
        impl_->bloom_dsl,
        impl_->bloom_dsl,
        impl_->bloom_dsl,
        impl_->bloom_dsl,
        impl_->comp_dsl,
        impl_->comp_dsl_nv12,
        impl_->comp_dsl_nv12_full};
    std::array<VkDescriptorSet, 10> sets = {};
    VkDescriptorSetAllocateInfo dsai{};
    dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    dsai.descriptorPool = impl_->desc_pool;
    dsai.descriptorSetCount = static_cast<std::uint32_t>(layouts.size());
    dsai.pSetLayouts = layouts.data();
    if (vkAllocateDescriptorSets(impl_->dev, &dsai, sets.data()) != VK_SUCCESS) {
      return false;
    }
    impl_->mv_ds = sets[0];
    impl_->ar_extract_ds = sets[1];
    impl_->bloom_src_hdr_ds = sets[2];
    for (std::size_t i = 0; i < Impl::kBloomMips; ++i) {
      impl_->bloom_mip_ds[i] = sets[3 + i];
    }
    impl_->comp_ds = sets[7];
    impl_->comp_ds_nv12 = sets[8];
    impl_->comp_ds_nv12_full = sets[9];

    VkDescriptorBufferInfo mv_bi{impl_->mv_ubo.buf, 0, sizeof(MultiviewUboStd140)};
    VkDescriptorBufferInfo cp_bi{impl_->comp_ubo.buf, 0, sizeof(CompositeParamsStd140)};
    VkDescriptorImageInfo ii_bg{
        impl_->linear_sampler, impl_->raw_video.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo ii_lut{
        impl_->linear_sampler, impl_->ray_lut.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo ii_mvc{
        impl_->linear_sampler, impl_->mv_color.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo ii_mvd{
        impl_->nearest_sampler, impl_->mv_depth.view,
        VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo ii_ar_hdr{
        impl_->linear_sampler, impl_->ar_fisheye_hdr.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    std::array<VkDescriptorImageInfo, Impl::kBloomMips> ii_bloom{};
    for (std::size_t i = 0; i < Impl::kBloomMips; ++i) {
      ii_bloom[i] = {
          impl_->linear_sampler, impl_->bloom_mips[i].view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    }

    std::vector<VkWriteDescriptorSet> writes;
    writes.reserve(24);
    auto push_buf = [&](VkDescriptorSet ds, std::uint32_t binding, const VkDescriptorBufferInfo* bi) {
      writes.push_back({VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, ds, binding, 0, 1,
                        VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, nullptr, bi, nullptr});
    };
    auto push_img = [&](VkDescriptorSet ds, std::uint32_t binding, const VkDescriptorImageInfo* ii) {
      writes.push_back({VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, ds, binding, 0, 1,
                        VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, ii, nullptr, nullptr});
    };

    push_buf(impl_->mv_ds, 0, &mv_bi);

    // ar_extract_ds: 0=ray_lut, 1=mv_color, 2=mv_depth, 3=comp_ubo
    push_img(impl_->ar_extract_ds, 0, &ii_lut);
    push_img(impl_->ar_extract_ds, 1, &ii_mvc);
    push_img(impl_->ar_extract_ds, 2, &ii_mvd);
    push_buf(impl_->ar_extract_ds, 3, &cp_bi);

    // bloom_src_hdr_ds & bloom_mip_ds[0..3]
    push_img(impl_->bloom_src_hdr_ds, 0, &ii_ar_hdr);
    for (std::size_t i = 0; i < Impl::kBloomMips; ++i) {
      push_img(impl_->bloom_mip_ds[i], 0, &ii_bloom[i]);
    }

    // Final composite sets: 0=raw_video/nv12, 1=ray_lut, 2=ar_fisheye_hdr, 3=bloom_mips[0], 4=comp_ubo
    push_img(impl_->comp_ds, 0, &ii_bg);
    for (VkDescriptorSet ds : {impl_->comp_ds, impl_->comp_ds_nv12, impl_->comp_ds_nv12_full}) {
      push_img(ds, 1, &ii_lut);
      push_img(ds, 2, &ii_ar_hdr);
      push_img(ds, 3, &ii_bloom[0]);
      push_buf(ds, 4, &cp_bi);
    }

    vkUpdateDescriptorSets(
        impl_->dev, static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);
  }

  return true;
}

bool VulkanMultiviewPipeline::render_and_readback_rgba8(
    const Sophus::SE3d& T_world_cam,
    std::span<const std::uint8_t> raw_bg_rgba8,
    std::span<const Eigen::Vector3f> occlusion_triangles_enu,
    std::span<const ColoredVertexEnu> virtual_ar_triangles_enu,
    float ar_global_opacity,
    std::vector<std::uint8_t>& out_composited_rgba8,
    VulkanRenderMetrics* out_metrics,
    std::span<const ColoredVertexEnu> translucent_ar_triangles_enu,
    std::span<const ColoredVertexEnu> xray_translucent_ar_triangles_enu,
    std::span<const ScreenSpaceVertexUv> screen_space_hud_triangles_uv) {
  const std::size_t expected_bg =
      static_cast<std::size_t>(impl_->intr.width) * impl_->intr.height * 4u;
  if (raw_bg_rgba8.size() != expected_bg) {
    return false;
  }
  const std::size_t total_verts = occlusion_triangles_enu.size() +
                                  xray_translucent_ar_triangles_enu.size() +
                                  virtual_ar_triangles_enu.size() +
                                  translucent_ar_triangles_enu.size() +
                                  screen_space_hud_triangles_uv.size();
  std::lock_guard<std::mutex> qlock(impl_->queue_mutex);
  if (!impl_->ensure_vbo_capacity(total_verts)) {
    return false;
  }

  std::uint32_t xray_first_vert = 0;
  std::uint32_t ar_first_vert = 0;
  std::uint32_t trans_first_vert = 0;
  std::uint32_t hud_first_vert = 0;
  impl_->upload_ubos_and_vertices(
      T_world_cam,
      occlusion_triangles_enu,
      xray_translucent_ar_triangles_enu,
      virtual_ar_triangles_enu,
      translucent_ar_triangles_enu,
      screen_space_hud_triangles_uv,
      ar_global_opacity,
      xray_first_vert,
      ar_first_vert,
      trans_first_vert,
      hud_first_vert);
  std::memcpy(impl_->staging_bg.mapped, raw_bg_rgba8.data(), expected_bg);

  vkResetCommandBuffer(impl_->cmd, 0);
  VkCommandBufferBeginInfo bi{};
  bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
  bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  vkBeginCommandBuffer(impl_->cmd, &bi);
  vkCmdResetQueryPool(impl_->cmd, impl_->query_pool, 0, 4);

  VkImageMemoryBarrier imb{};
  imb.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
  imb.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
  imb.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
  imb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  imb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  imb.image = impl_->raw_video.image;
  imb.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  imb.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  vkCmdPipelineBarrier(
      impl_->cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
      0, 0, nullptr, 0, nullptr, 1, &imb);

  VkBufferImageCopy bic{};
  bic.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
  bic.imageExtent = {impl_->intr.width, impl_->intr.height, 1};
  vkCmdCopyBufferToImage(
      impl_->cmd, impl_->staging_bg.buf, impl_->raw_video.image,
      VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &bic);

  imb.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
  imb.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
  imb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  imb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
  vkCmdPipelineBarrier(
      impl_->cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
      0, 0, nullptr, 0, nullptr, 1, &imb);

  impl_->record_multiview_and_composite_passes(
      occlusion_triangles_enu.size(),
      xray_translucent_ar_triangles_enu.size(),
      xray_first_vert,
      virtual_ar_triangles_enu.size(),
      ar_first_vert,
      translucent_ar_triangles_enu.size(),
      trans_first_vert,
      screen_space_hud_triangles_uv.size(),
      hud_first_vert,
      impl_->comp_pipe,
      impl_->comp_pipe_layout,
      impl_->comp_ds);

  VkImageMemoryBarrier out_imb{};
  out_imb.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
  out_imb.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
  out_imb.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
  out_imb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  out_imb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  out_imb.image = impl_->out_color.image;
  out_imb.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  out_imb.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
  out_imb.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
  vkCmdPipelineBarrier(
      impl_->cmd, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
      0, 0, nullptr, 0, nullptr, 1, &out_imb);

  vkCmdCopyImageToBuffer(
      impl_->cmd, impl_->out_color.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
      impl_->staging_readback.buf, 1, &bic);

  vkEndCommandBuffer(impl_->cmd);
  VkSubmitInfo si{};
  si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
  si.commandBufferCount = 1;
  si.pCommandBuffers = &impl_->cmd;
  if (vkQueueSubmit(impl_->queue, 1, &si, VK_NULL_HANDLE) != VK_SUCCESS) {
    return false;
  }
  vkQueueWaitIdle(impl_->queue);

  out_composited_rgba8.resize(expected_bg);
  std::memcpy(out_composited_rgba8.data(), impl_->staging_readback.mapped, expected_bg);
  impl_->collect_gpu_timestamps(out_metrics);
  return true;
}

bool VulkanMultiviewPipeline::render_zero_copy_nv12(
    const Sophus::SE3d& T_world_cam,
    GpuImageHandle& nv12_image,
    std::span<const Eigen::Vector3f> occlusion_triangles_enu,
    std::span<const ColoredVertexEnu> virtual_ar_triangles_enu,
    float ar_global_opacity,
    std::vector<std::uint8_t>* out_composited_rgba8,
    VulkanRenderMetrics* out_metrics,
    std::span<const ColoredVertexEnu> translucent_ar_triangles_enu,
    std::span<const ColoredVertexEnu> xray_translucent_ar_triangles_enu,
    std::span<const ScreenSpaceVertexUv> screen_space_hud_triangles_uv) {
  if (nv12_image.vk_image == 0) {
    return false;
  }
  const std::size_t total_verts = occlusion_triangles_enu.size() +
                                  xray_translucent_ar_triangles_enu.size() +
                                  virtual_ar_triangles_enu.size() +
                                  translucent_ar_triangles_enu.size() +
                                  screen_space_hud_triangles_uv.size();
  std::lock_guard<std::mutex> qlock(impl_->queue_mutex);
  if (!impl_->ensure_vbo_capacity(total_verts)) {
    return false;
  }

  VkImage ext_img = reinterpret_cast<VkImage>(nv12_image.vk_image);
  VkSemaphore ext_sem = reinterpret_cast<VkSemaphore>(nv12_image.vk_timeline_semaphore);
  const auto orig_layout = static_cast<VkImageLayout>(nv12_image.vk_current_layout);
  const bool is_full_range = (nv12_image.format == VideoPixelFormat::kNv12Bt709Full);
  VkDescriptorSet active_nv12_ds = is_full_range ? impl_->comp_ds_nv12_full : impl_->comp_ds_nv12;
  VkPipeline active_nv12_pipe = is_full_range ? impl_->comp_pipe_nv12_full : impl_->comp_pipe_nv12;
  VkPipelineLayout active_nv12_layout =
      is_full_range ? impl_->comp_pipe_layout_nv12_full : impl_->comp_pipe_layout_nv12;

  // Create YCbCr-conversion-bound VkImageView onto the decoded multiplane NV12 VkImage
  VkSamplerYcbcrConversionInfo yinfo{};
  yinfo.sType = VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_INFO;
  yinfo.conversion = is_full_range ? impl_->ycbcr_conv_full : impl_->ycbcr_conv_narrow;

  VkImageViewCreateInfo ivci{};
  ivci.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
  ivci.pNext = &yinfo;
  ivci.image = ext_img;
  ivci.viewType = VK_IMAGE_VIEW_TYPE_2D;
  ivci.format = VK_FORMAT_G8_B8R8_2PLANE_420_UNORM;
  ivci.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

  VkImageView nv12_view = VK_NULL_HANDLE;
  if (vkCreateImageView(impl_->dev, &ivci, nullptr, &nv12_view) != VK_SUCCESS) {
    return false;
  }

  VkDescriptorImageInfo ii_nv12{
      VK_NULL_HANDLE, nv12_view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
  VkWriteDescriptorSet w0{
      VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, active_nv12_ds, 0, 0, 1,
      VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &ii_nv12, nullptr, nullptr};
  vkUpdateDescriptorSets(impl_->dev, 1, &w0, 0, nullptr);

  std::uint32_t xray_first_vert = 0;
  std::uint32_t ar_first_vert = 0;
  std::uint32_t trans_first_vert = 0;
  std::uint32_t hud_first_vert = 0;
  impl_->upload_ubos_and_vertices(
      T_world_cam,
      occlusion_triangles_enu,
      xray_translucent_ar_triangles_enu,
      virtual_ar_triangles_enu,
      translucent_ar_triangles_enu,
      screen_space_hud_triangles_uv,
      ar_global_opacity,
      xray_first_vert,
      ar_first_vert,
      trans_first_vert,
      hud_first_vert);

  vkResetCommandBuffer(impl_->cmd, 0);
  VkCommandBufferBeginInfo bi{};
  bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
  bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  vkBeginCommandBuffer(impl_->cmd, &bi);
  vkCmdResetQueryPool(impl_->cmd, impl_->query_pool, 0, 4);

  // Transition decoded NV12 VkImage -> SHADER_READ_ONLY_OPTIMAL
  VkImageMemoryBarrier b_in{};
  b_in.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
  b_in.oldLayout = orig_layout;
  b_in.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
  b_in.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  b_in.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  b_in.image = ext_img;
  b_in.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  b_in.srcAccessMask = 0;
  b_in.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
  vkCmdPipelineBarrier(
      impl_->cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
      0, 0, nullptr, 0, nullptr, 1, &b_in);

  impl_->record_multiview_and_composite_passes(
      occlusion_triangles_enu.size(),
      xray_translucent_ar_triangles_enu.size(),
      xray_first_vert,
      virtual_ar_triangles_enu.size(),
      ar_first_vert,
      translucent_ar_triangles_enu.size(),
      trans_first_vert,
      screen_space_hud_triangles_uv.size(),
      hud_first_vert,
      active_nv12_pipe,
      active_nv12_layout,
      active_nv12_ds);

  // Restore DPB image layout so hardware H.265 decoder can reference it for subsequent P-frames
  VkImageMemoryBarrier b_restore = b_in;
  b_restore.oldLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
  b_restore.newLayout = orig_layout;
  b_restore.srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
  b_restore.dstAccessMask = 0;
  vkCmdPipelineBarrier(
      impl_->cmd, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
      0, 0, nullptr, 0, nullptr, 1, &b_restore);

  const std::size_t expected_bg =
      static_cast<std::size_t>(impl_->intr.width) * impl_->intr.height * 4u;
  if (out_composited_rgba8 != nullptr) {
    VkImageMemoryBarrier out_imb{};
    out_imb.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    out_imb.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    out_imb.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    out_imb.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    out_imb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    out_imb.image = impl_->out_color.image;
    out_imb.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    out_imb.srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
    out_imb.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    vkCmdPipelineBarrier(
        impl_->cmd, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
        0, 0, nullptr, 0, nullptr, 1, &out_imb);

    VkBufferImageCopy bic{};
    bic.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    bic.imageExtent = {impl_->intr.width, impl_->intr.height, 1};
    vkCmdCopyImageToBuffer(
        impl_->cmd, impl_->out_color.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        impl_->staging_readback.buf, 1, &bic);
  }

  vkEndCommandBuffer(impl_->cmd);

  const std::uint64_t wait_val = nv12_image.vk_wait_value;
  const std::uint64_t sig_val = wait_val + 1u;

  VkTimelineSemaphoreSubmitInfo tssi{};
  tssi.sType = VK_STRUCTURE_TYPE_TIMELINE_SEMAPHORE_SUBMIT_INFO;
  tssi.waitSemaphoreValueCount = (ext_sem != VK_NULL_HANDLE) ? 1u : 0u;
  tssi.pWaitSemaphoreValues = &wait_val;
  tssi.signalSemaphoreValueCount = (ext_sem != VK_NULL_HANDLE) ? 1u : 0u;
  tssi.pSignalSemaphoreValues = &sig_val;

  VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
  VkSubmitInfo si{};
  si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
  if (ext_sem != VK_NULL_HANDLE) {
    si.pNext = &tssi;
    si.waitSemaphoreCount = 1;
    si.pWaitSemaphores = &ext_sem;
    si.pWaitDstStageMask = &wait_stage;
    si.signalSemaphoreCount = 1;
    si.pSignalSemaphores = &ext_sem;
  }
  si.commandBufferCount = 1;
  si.pCommandBuffers = &impl_->cmd;

  const VkResult sub_res = vkQueueSubmit(impl_->queue, 1, &si, VK_NULL_HANDLE);
  if (ext_sem != VK_NULL_HANDLE && sub_res == VK_SUCCESS) {
    nv12_image.vk_wait_value = sig_val;
  }
  vkQueueWaitIdle(impl_->queue);
  vkDestroyImageView(impl_->dev, nv12_view, nullptr);

  if (sub_res != VK_SUCCESS) {
    return false;
  }
  if (out_composited_rgba8 != nullptr) {
    out_composited_rgba8->resize(expected_bg);
    std::memcpy(out_composited_rgba8->data(), impl_->staging_readback.mapped, expected_bg);
  }
  impl_->collect_gpu_timestamps(out_metrics);
  return true;
}

}  // namespace ar_fpv
