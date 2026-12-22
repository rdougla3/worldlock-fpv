#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>

#include "capture_stamper.hpp"

namespace ar_fpv {

struct NvencEncoderConfig {
  std::uint32_t width = 1280;
  std::uint32_t height = 720;
  std::uint32_t fps = 120;
  std::uint32_t bitrate_bps = 15000000;
  std::uint32_t slices = 4;
  bool periodic_intra_refresh = true;
  // In hevc_nvenc, gop_size controls intraRefreshCnt (number of frames for one full intra-refresh
  // sweep across the picture without IDR frame spikes; 30 frames = 250 ms healing @ 120 Hz).
  std::uint32_t intra_refresh_period_frames = 30;
};

struct EncodedStampedFrame {
  StampedAccessUnit access_unit{};
  double nvenc_encode_ms = 0.0;
  double pose_sei_pack_ms = 0.0;
};

// Hardware Ultra-Low-Latency H.265 Encoder + Exposure-Midpoint SEI Stamper:
// Drives NVIDIA NVENC (`hevc_nvenc`: preset=p1, tune=ull, zerolatency=1, delay=0, 0 B-frames,
// single-frame VBV, periodic intra-refresh, multi-slice, ITU-R BT.709) and stamps each emitted
// Annex-B Access Unit with FramePoseHeader at t_exp_mid_us.
class NvencHevcEncoder {
 public:
  NvencHevcEncoder();
  ~NvencHevcEncoder();

  NvencHevcEncoder(const NvencHevcEncoder&) = delete;
  NvencHevcEncoder& operator=(const NvencHevcEncoder&) = delete;

  bool initialize(const NvencEncoderConfig& cfg);

  [[nodiscard]] std::optional<EncodedStampedFrame> encode_and_stamp_nv12(
      const CaptureStamper& stamper,
      std::uint64_t frame_id,
      std::uint64_t t_trig_us,
      std::uint64_t t_exp_dur_us,
      std::span<const std::uint8_t> y_plane,
      std::span<const std::uint8_t> uv_plane);

  [[nodiscard]] std::string encoder_name() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ar_fpv
