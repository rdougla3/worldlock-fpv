#pragma once

#include <array>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/display_presenter.hpp"
#include "ar_fpv/occlusion_provider.hpp"
#include "ar_fpv/synced_frame_packet.hpp"
#include "policy_beta_coaster.hpp"

namespace ar_fpv {

struct VirtualGateEntity {
  Sophus::SE3d T_world_gate_enu{};
  float width_m = 2.5f;
  float height_m = 2.5f;
  Eigen::Vector4f emissive_rgba{0.1f, 0.95f, 0.85f, 1.0f};
};

// Transport-agnostic AR Compositor Engine (Source of Truth Sections 6 & 7):
// 1. Resolves historical exposure-midpoint pose T_world_cam(t_exp_mid_us) + Policy beta coasting.
// 2. Computes the 4-face 2x2 tilted-frustum VK_KHR_multiview view-projection matrices.
// 3. Invokes IOcclusionProvider (depth-only colorWriteMask = 0) + 3D virtual gate rasterization.
// 4. Executes the < 0.15 ms fullscreen Kannala-Brandt ray-LUT composite with Euclidean ray-depth
//    linearization over the untouched raw NV12/RGBA8 camera VkImage, and forwards to IDisplayPresenter.
class ArCompositorEngine {
 public:
  explicit ArCompositorEngine(
      const PyramidMultiviewConfig& multiview_cfg = PyramidMultiviewConfig{}) noexcept
      : multiview_cfg_(multiview_cfg) {}

  void set_occlusion_provider(IOcclusionProvider* occ) noexcept { occlusion_provider_ = occ; }
  void set_display_presenter(IDisplayPresenter* pres) noexcept { display_presenter_ = pres; }
  void set_virtual_gates(std::vector<VirtualGateEntity> gates) { gates_ = std::move(gates); }

  // Computes the 4 view-projection matrices (world ENU -> face RDF -> Vulkan [0,1] Clip Space)
  // for the 4-face 2x2 tilted-frustum VK_KHR_multiview pass.
  [[nodiscard]] std::array<Eigen::Matrix4f, PyramidMultiviewConfig::kFaceCount>
  compute_multiview_vp_matrices(const Sophus::SE3d& T_world_cam) const noexcept;

  // Processes one synced video frame packet and returns the resolved Policy beta pose decision.
  ResolvedRenderPose process_frame(const SyncedFramePacket& packet);

 private:
  PyramidMultiviewConfig multiview_cfg_{};
  PolicyBetaCoaster coaster_{};
  IOcclusionProvider* occlusion_provider_ = nullptr;
  IDisplayPresenter* display_presenter_ = nullptr;
  std::vector<VirtualGateEntity> gates_;
};

}  // namespace ar_fpv
