#include "minimal_test.hpp"

#include <vector>

#include "ar_fpv/frame_pose_header.hpp"
#include "sei_codec.hpp"

AR_FPV_TEST(WireSizeAndEmulationPreventionRoundtrip) {
  ar_fpv::FramePoseHeader hdr{};
  hdr.flags = ar_fpv::PoseHeaderFlags::kPoseValid | ar_fpv::PoseHeaderFlags::kRtkFixed;
  hdr.intrinsics_id = 7;
  // Embed 0x00 0x00 0x01 byte sequences to trigger Annex-B 0x000003 emulation-prevention stuffing
  hdr.frame_id = 0x00000100000001ULL;
  hdr.t_exp_mid_us = 123456789ULL;
  hdr.T_world_cam.translation_enu_m = {12.5f, -34.25f, 4.125f};
  hdr.T_world_cam.quat_xyzw = {0.0f, 0.0f, 0.70710678f, 0.70710678f};
  hdr.omega_cam_rdf = {0.25f, -1.5f, 6.9813f};
  hdr.T_world_body = hdr.T_world_cam;
  hdr.pos_std_m = 0.02f;
  hdr.att_std_rad = 0.003f;

  const auto wire = ar_fpv::serialize_frame_pose_wire(hdr);
  AR_EXPECT_TRUE(wire.has_value());
  AR_EXPECT_TRUE(wire->size() == 116u);

  const auto nalu = ar_fpv::pack_h265_prefix_sei_nalu(hdr);
  AR_EXPECT_TRUE(nalu.has_value());
  // Stuffing must expand the NALU beyond raw 4 + 2 + 2 + 116 + 1 = 125 bytes
  AR_EXPECT_TRUE(nalu->size() > 125u);

  // Append a dummy HEVC IDR slice NALU and verify pre-decoder extraction
  std::vector<std::uint8_t> au = *nalu;
  au.insert(au.end(), {0x00, 0x00, 0x00, 0x01, 0x26, 0x01, 0xAF, 0x55});

  const auto extracted = ar_fpv::extract_pose_sei_from_annex_b_au(au);
  AR_EXPECT_TRUE(extracted.has_value());
  AR_EXPECT_TRUE(extracted->frame_id == hdr.frame_id);
  AR_EXPECT_TRUE(extracted->t_exp_mid_us == hdr.t_exp_mid_us);
  AR_EXPECT_NEAR(extracted->omega_cam_rdf[2], 6.9813f, 1e-5);

  // Reject raw ECEF/UTM (> 10 km) coordinates in float32
  ar_fpv::FramePoseHeader bad_ecef = hdr;
  bad_ecef.T_world_cam.translation_enu_m[0] = 4500000.0f;
  AR_EXPECT_TRUE(!ar_fpv::serialize_frame_pose_wire(bad_ecef).has_value());
}

AR_FPV_TEST(AuSeqKeyedDemuxerSurvivesDroppedPFramesWithoutDesync) {
  ar_fpv::AuSeqKeyedSeiDemuxer demuxer(16);
  std::vector<std::uint64_t> seqs;

  for (std::uint64_t fid = 100; fid < 105; ++fid) {
    ar_fpv::FramePoseHeader h{};
    h.flags = ar_fpv::PoseHeaderFlags::kPoseValid;
    h.frame_id = fid;
    h.t_exp_mid_us = fid * 8333ULL;
    const auto nalu = ar_fpv::pack_h265_prefix_sei_nalu(h);
    AR_EXPECT_TRUE(nalu.has_value());
    seqs.push_back(demuxer.ingest_access_unit(*nalu));
  }

  // Frame 100 decodes cleanly
  auto p0 = demuxer.take_pose_for_decoded_au(seqs[0]);
  AR_EXPECT_TRUE(p0.has_value() && p0->frame_id == 100);

  // Frames 101 and 102 had surviving PREFIX_SEI_NUT headers, but their P-slices dropped on RF!
  // Decoder outputs Frame 103 next (echoing seqs[3]). Demuxer must evict 101 & 102 and return 103!
  auto p3 = demuxer.take_pose_for_decoded_au(seqs[3]);
  AR_EXPECT_TRUE(p3.has_value() && p3->frame_id == 103);
  AR_EXPECT_TRUE(demuxer.buffered_count() == 1u);
}

int main() { return ar_fpv::testing::run_all(); }
