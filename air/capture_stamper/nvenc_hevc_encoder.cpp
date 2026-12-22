#include "nvenc_hevc_encoder.hpp"

#include <chrono>
#include <cstring>
#include <vector>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/opt.h>
}

namespace ar_fpv {

struct NvencHevcEncoder::Impl {
  NvencEncoderConfig cfg{};
  const AVCodec* codec = nullptr;
  AVCodecContext* ctx = nullptr;
  AVFrame* frame = nullptr;
  AVPacket* pkt = nullptr;
  std::string active_name;

  ~Impl() {
    if (pkt) av_packet_free(&pkt);
    if (frame) av_frame_free(&frame);
    if (ctx) avcodec_free_context(&ctx);
  }
};

NvencHevcEncoder::NvencHevcEncoder() : impl_(std::make_unique<Impl>()) {}
NvencHevcEncoder::~NvencHevcEncoder() = default;

std::string NvencHevcEncoder::encoder_name() const { return impl_->active_name; }

bool NvencHevcEncoder::initialize(const NvencEncoderConfig& cfg) {
  impl_->cfg = cfg;
  impl_->codec = avcodec_find_encoder_by_name("hevc_nvenc");
  if (!impl_->codec) {
    return false;
  }
  impl_->active_name = impl_->codec->name;

  impl_->ctx = avcodec_alloc_context3(impl_->codec);
  if (!impl_->ctx) {
    return false;
  }

  impl_->ctx->width = static_cast<int>(cfg.width);
  impl_->ctx->height = static_cast<int>(cfg.height);
  impl_->ctx->time_base = AVRational{1, static_cast<int>(cfg.fps)};
  impl_->ctx->framerate = AVRational{static_cast<int>(cfg.fps), 1};
  impl_->ctx->pix_fmt = AV_PIX_FMT_NV12;
  impl_->ctx->max_b_frames = 0;  // Strictly zero B-frames (Source of Truth Section 2)
  impl_->ctx->gop_size = cfg.periodic_intra_refresh
                             ? static_cast<int>(cfg.intra_refresh_period_frames)
                             : static_cast<int>(cfg.fps);
  impl_->ctx->bit_rate = cfg.bitrate_bps;
  impl_->ctx->rc_max_rate = cfg.bitrate_bps;
  // Single-frame VBV buffer budget (~1.5x mean frame size to prevent IDR/refresh spike bloat)
  impl_->ctx->rc_buffer_size = static_cast<int>((cfg.bitrate_bps / cfg.fps) * 2u);
  impl_->ctx->slices = static_cast<int>(cfg.slices);
  impl_->ctx->color_primaries = AVCOL_PRI_BT709;
  impl_->ctx->color_trc = AVCOL_TRC_BT709;
  impl_->ctx->colorspace = AVCOL_SPC_BT709;
  impl_->ctx->color_range = AVCOL_RANGE_MPEG;  // ITU-R BT.709 narrow studio range

  av_opt_set(impl_->ctx->priv_data, "preset", "p1", 0);
  av_opt_set(impl_->ctx->priv_data, "tune", "ull", 0);
  av_opt_set_int(impl_->ctx->priv_data, "zerolatency", 1, 0);
  av_opt_set_int(impl_->ctx->priv_data, "delay", 0, 0);
  av_opt_set_int(impl_->ctx->priv_data, "rc-lookahead", 0, 0);
  av_opt_set_int(impl_->ctx->priv_data, "no-scenecut", 1, 0);
  av_opt_set_int(impl_->ctx->priv_data, "forced-idr", 0, 0);
  av_opt_set_int(impl_->ctx->priv_data, "aud", 1, 0);
  if (cfg.periodic_intra_refresh) {
    av_opt_set_int(impl_->ctx->priv_data, "intra-refresh", 1, 0);
  }

  if (avcodec_open2(impl_->ctx, impl_->codec, nullptr) < 0) {
    return false;
  }

  impl_->frame = av_frame_alloc();
  impl_->pkt = av_packet_alloc();
  if (!impl_->frame || !impl_->pkt) {
    return false;
  }
  impl_->frame->format = AV_PIX_FMT_NV12;
  impl_->frame->width = static_cast<int>(cfg.width);
  impl_->frame->height = static_cast<int>(cfg.height);
  impl_->frame->colorspace = AVCOL_SPC_BT709;
  impl_->frame->color_range = AVCOL_RANGE_MPEG;
  return av_frame_get_buffer(impl_->frame, 32) >= 0;
}

std::optional<EncodedStampedFrame> NvencHevcEncoder::encode_and_stamp_nv12(
    const CaptureStamper& stamper,
    std::uint64_t frame_id,
    std::uint64_t t_trig_us,
    std::uint64_t t_exp_dur_us,
    std::span<const std::uint8_t> y_plane,
    std::span<const std::uint8_t> uv_plane) {
  const std::size_t w = impl_->cfg.width;
  const std::size_t h = impl_->cfg.height;
  if (y_plane.size() < w * h || uv_plane.size() < w * (h / 2u)) {
    return std::nullopt;
  }
  if (av_frame_make_writable(impl_->frame) < 0) {
    return std::nullopt;
  }

  for (std::size_t row = 0; row < h; ++row) {
    std::memcpy(
        impl_->frame->data[0] + row * static_cast<std::size_t>(impl_->frame->linesize[0]),
        y_plane.data() + row * w,
        w);
  }
  for (std::size_t row = 0; row < h / 2u; ++row) {
    std::memcpy(
        impl_->frame->data[1] + row * static_cast<std::size_t>(impl_->frame->linesize[1]),
        uv_plane.data() + row * w,
        w);
  }
  impl_->frame->pts = static_cast<std::int64_t>(frame_id);

  const auto t0 = std::chrono::steady_clock::now();
  if (avcodec_send_frame(impl_->ctx, impl_->frame) < 0) {
    return std::nullopt;
  }

  std::vector<std::uint8_t> hevc_slices;
  while (avcodec_receive_packet(impl_->ctx, impl_->pkt) == 0) {
    hevc_slices.insert(
        hevc_slices.end(), impl_->pkt->data, impl_->pkt->data + impl_->pkt->size);
    av_packet_unref(impl_->pkt);
  }
  const auto t1 = std::chrono::steady_clock::now();
  if (hevc_slices.empty()) {
    return std::nullopt;
  }

  auto stamped = stamper.stamp_encoded_frame(frame_id, t_trig_us, t_exp_dur_us, hevc_slices);
  const auto t2 = std::chrono::steady_clock::now();
  if (!stamped.has_value()) {
    return std::nullopt;
  }

  EncodedStampedFrame out{};
  out.access_unit = std::move(*stamped);
  out.nvenc_encode_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  out.pose_sei_pack_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
  return out;
}

}  // namespace ar_fpv
