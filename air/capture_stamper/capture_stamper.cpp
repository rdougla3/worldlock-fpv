#include "capture_stamper.hpp"

#include "sei_codec.hpp"

namespace ar_fpv {

std::optional<StampedAccessUnit> CaptureStamper::stamp_encoded_frame(
    std::uint64_t frame_id,
    std::uint64_t t_trig_us,
    std::uint64_t t_exp_dur_us,
    std::span<const std::uint8_t> encoded_hevc_slices) const {
  const std::uint64_t t_exp_mid_us = t_trig_us + (t_exp_dur_us / 2u);
  const PoseQueryResult query = pose_provider_.query_pose_at(t_exp_mid_us);

  FramePoseHeader hdr{};
  hdr.intrinsics_id = intrinsics_id_;
  hdr.frame_id = frame_id;
  hdr.t_exp_mid_us = t_exp_mid_us;

  if (query.mode != PoseLookupMode::kUnavailable) {
    hdr.flags = query.state.flags | PoseHeaderFlags::kPoseValid;
    hdr.T_world_cam = FramePoseHeader::to_wire_pose(query.state.T_world_cam);
    hdr.omega_cam_rdf = {
        static_cast<float>(query.state.omega_cam_rdf.x()),
        static_cast<float>(query.state.omega_cam_rdf.y()),
        static_cast<float>(query.state.omega_cam_rdf.z())};
    hdr.T_world_body = FramePoseHeader::to_wire_pose(query.state.T_world_body);
    hdr.pos_std_m = query.state.pos_std_m;
    hdr.att_std_rad = query.state.att_std_rad;
  } else {
    hdr.flags = 0;
  }

  auto sei_nalu = pack_h265_prefix_sei_nalu(hdr);
  if (!sei_nalu.has_value()) {
    return std::nullopt;
  }

  StampedAccessUnit out{};
  out.pose_header = hdr;
  out.lookup_mode = query.mode;
  out.annex_b_bytes.reserve(sei_nalu->size() + encoded_hevc_slices.size());
  out.annex_b_bytes.insert(out.annex_b_bytes.end(), sei_nalu->begin(), sei_nalu->end());
  out.annex_b_bytes.insert(
      out.annex_b_bytes.end(), encoded_hevc_slices.begin(), encoded_hevc_slices.end());
  return out;
}

}  // namespace ar_fpv
