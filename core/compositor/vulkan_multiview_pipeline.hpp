#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/camera_intrinsics.hpp"
#include "ar_fpv/occlusion_provider.hpp"
#include "ar_fpv/synced_frame_packet.hpp"
#include "virtual_entity_geometry.hpp"

namespace ar_fpv {

struct VulkanRenderMetrics {
  std::string gpu_name;
  double multiview_pass_gpu_ms = 0.0;
  double ray_lut_composite_gpu_ms = 0.0;
  double total_gpu_ms = 0.0;
};

// Shared Vulkan 1.3 device handles exported to InBandSeiVulkanVideoTransport so FFmpeg's
// VK_KHR_video_decode_h265 hardware decoder allocates NV12 AVVkFrame images on the exact same
// VkDevice as the 4-face VK_KHR_multiview + Ray-LUT compositor (true zero-copy).
struct SharedVulkanVideoDevice {
  std::uint64_t vk_instance = 0;
  std::uint64_t vk_physical_device = 0;
  std::uint64_t vk_device = 0;
  std::uint64_t vk_graphics_queue = 0;
  int qf_graphics = -1;
  int qf_transfer = -1;
  int qf_compute = -1;
  int qf_video_decode = -1;
  bool has_h265_decode = false;
  bool has_swapchain = false;
  bool has_full_screen_exclusive = false;
  bool has_metal_objects = false;
  std::vector<const char*> enabled_dev_extensions;
};

class VulkanMultiviewPipeline {
 public:
  VulkanMultiviewPipeline();
  ~VulkanMultiviewPipeline();

  VulkanMultiviewPipeline(const VulkanMultiviewPipeline&) = delete;
  VulkanMultiviewPipeline& operator=(const VulkanMultiviewPipeline&) = delete;

  bool initialize(
      const KannalaBrandtIntrinsics& intr,
      const PyramidMultiviewConfig& pyr_cfg = PyramidMultiviewConfig{},
      const std::string& spv_dir = AR_FPV_SHADER_SPV_DIR);

  [[nodiscard]] SharedVulkanVideoDevice shared_video_device() const;
  [[nodiscard]] GpuImageHandle output_rgba_image_handle() const noexcept;
  void lock_queue() const;
  void unlock_queue() const;

  // Milestone 1 standalone RGBA8 render + host readback path.
  // Optional `xray_translucent_ar_triangles_enu` renders strictly behind `.glb` static obstacles
  // (`VK_COMPARE_OP_GREATER`, `depthWrite=FALSE`) for explicit gameplay states (e.g. map-reveal),
  // and `screen_space_hud_triangles_uv` composites crisp 2D peripheral/HUD geometry post-LUT.
  bool render_and_readback_rgba8(
      const Sophus::SE3d& T_world_cam,
      std::span<const std::uint8_t> raw_bg_rgba8,
      std::span<const Eigen::Vector3f> occlusion_triangles_enu,
      std::span<const ColoredVertexEnu> virtual_ar_triangles_enu,
      float ar_global_opacity,
      std::vector<std::uint8_t>& out_composited_rgba8,
      VulkanRenderMetrics* out_metrics = nullptr,
      std::span<const ColoredVertexEnu> translucent_ar_triangles_enu = {},
      std::span<const ColoredVertexEnu> xray_translucent_ar_triangles_enu = {},
      std::span<const ScreenSpaceVertexUv> screen_space_hud_triangles_uv = {});

  // Milestone 2+ Zero-Copy NV12 (VK_FORMAT_G8_B8R8_2PLANE_420_UNORM via VkSamplerYcbcrConversion
  // ITU-R BT.709) render path directly over a decoded Vulkan Video VkImage + timeline semaphore.
  // If out_composited_rgba8 is non-null, copies the final RGBA8 image back to host RAM for testing;
  // pass nullptr on the live hot path to keep 100% of pixels on GPU.
  // Updates nv12_image.vk_wait_value in place to the signaled timeline semaphore value.
  bool render_zero_copy_nv12(
      const Sophus::SE3d& T_world_cam,
      GpuImageHandle& nv12_image,
      std::span<const Eigen::Vector3f> occlusion_triangles_enu,
      std::span<const ColoredVertexEnu> virtual_ar_triangles_enu,
      float ar_global_opacity,
      std::vector<std::uint8_t>* out_composited_rgba8 = nullptr,
      VulkanRenderMetrics* out_metrics = nullptr,
      std::span<const ColoredVertexEnu> translucent_ar_triangles_enu = {},
      std::span<const ColoredVertexEnu> xray_translucent_ar_triangles_enu = {},
      std::span<const ScreenSpaceVertexUv> screen_space_hud_triangles_uv = {});

  [[nodiscard]] std::string device_name() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ar_fpv
