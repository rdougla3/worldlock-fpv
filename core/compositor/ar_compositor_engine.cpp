#include "ar_compositor_engine.hpp"

#include "kannala_brandt.hpp"

namespace ar_fpv {

std::array<Eigen::Matrix4f, PyramidMultiviewConfig::kFaceCount>
ArCompositorEngine::compute_multiview_vp_matrices(const Sophus::SE3d& T_world_cam) const noexcept {
  const Eigen::Matrix4f T_cam_from_world = T_world_cam.inverse().matrix().cast<float>();
  const Eigen::Matrix4f P_vk = compute_vulkan_perspective_rdf(
      multiview_cfg_.face_fov_deg, multiview_cfg_.z_near_m, multiview_cfg_.z_far_m);
  const auto R_faces = compute_pyramid_face_rotations_from_rdf(multiview_cfg_.tilt_tan);

  std::array<Eigen::Matrix4f, PyramidMultiviewConfig::kFaceCount> vp{};
  for (std::size_t k = 0; k < PyramidMultiviewConfig::kFaceCount; ++k) {
    Eigen::Matrix4f T_face_from_cam = Eigen::Matrix4f::Identity();
    T_face_from_cam.block<3, 3>(0, 0) = R_faces[k];
    vp[k] = P_vk * T_face_from_cam * T_cam_from_world;
  }
  return vp;
}

ResolvedRenderPose ArCompositorEngine::process_frame(const SyncedFramePacket& packet) {
  const ResolvedRenderPose resolved =
      coaster_.update(packet.has_valid_sei, packet.pose_header);

  if (resolved.render_world_ar) {
    const auto vp_mats = compute_multiview_vp_matrices(resolved.T_world_cam);
    if (occlusion_provider_ != nullptr) {
      occlusion_provider_->record_multiview_depth(0, resolved.T_world_cam, vp_mats);
    }
  }

  if (display_presenter_ != nullptr) {
    // v1 presenters enforce T_viewer == T_cam(t_exp_mid_us)
    display_presenter_->present_composited_frame(
        packet.image,
        resolved.T_world_cam,
        resolved.T_world_cam,
        packet.pose_header.t_exp_mid_us);
  }
  return resolved;
}

}  // namespace ar_fpv
