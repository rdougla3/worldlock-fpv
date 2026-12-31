#include "in_band_sei_vulkan_transport.hpp"

#include <chrono>
#include <cstring>
#include <deque>
#include <vector>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/hwcontext.h>
#include <libavutil/hwcontext_vulkan.h>
}

#include "sei_codec.hpp"

namespace ar_fpv {
namespace {

template <typename VkDevCtx>
void configure_ffmpeg_vulkan_queues(
    VkDevCtx* vk,
    const SharedVulkanVideoDevice& shared,
    void (*lock_cb)(AVHWDeviceContext*, std::uint32_t, std::uint32_t),
    void (*unlock_cb)(AVHWDeviceContext*, std::uint32_t, std::uint32_t)) {
  if constexpr (requires(VkDevCtx c) { c.qf; c.nb_qf; }) {
    vk->nb_qf = 0;
    auto push_qf = [&](int qf_idx,
                       VkQueueFlagBits flags,
                       VkVideoCodecOperationFlagBitsKHR vcaps) {
      if (qf_idx < 0 || vk->nb_qf >= 64) {
        return;
      }
      auto& entry = vk->qf[vk->nb_qf++];
      entry.idx = qf_idx;
      entry.num = 1;
      entry.flags = flags;
      entry.video_caps = vcaps;
    };
    push_qf(shared.qf_graphics,
            VK_QUEUE_GRAPHICS_BIT,
            static_cast<VkVideoCodecOperationFlagBitsKHR>(0));
    push_qf(shared.qf_transfer,
            VK_QUEUE_TRANSFER_BIT,
            static_cast<VkVideoCodecOperationFlagBitsKHR>(0));
    push_qf(shared.qf_compute,
            VK_QUEUE_COMPUTE_BIT,
            static_cast<VkVideoCodecOperationFlagBitsKHR>(0));
    push_qf(shared.qf_video_decode,
            VK_QUEUE_VIDEO_DECODE_BIT_KHR,
            VK_VIDEO_CODEC_OPERATION_DECODE_H265_BIT_KHR);
  }

#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996)
#elif defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
  if constexpr (requires(VkDevCtx c) { c.queue_family_tx_index; }) {
    vk->queue_family_index = shared.qf_graphics;
    vk->nb_graphics_queues = 1;
    vk->queue_family_tx_index = shared.qf_transfer;
    vk->nb_tx_queues = 1;
    vk->queue_family_comp_index = shared.qf_compute;
    vk->nb_comp_queues = 1;
    vk->queue_family_encode_index = -1;
    vk->nb_encode_queues = 0;
    vk->queue_family_decode_index = shared.qf_video_decode;
    vk->nb_decode_queues = 1;
  }
  if constexpr (requires(VkDevCtx c) { c.lock_queue; c.unlock_queue; }) {
    vk->lock_queue = lock_cb;
    vk->unlock_queue = unlock_cb;
  } else {
    (void)lock_cb;
    (void)unlock_cb;
  }
#if defined(_MSC_VER)
#pragma warning(pop)
#elif defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif
}

}  // namespace

struct InBandSeiVulkanVideoTransport::Impl {
  VulkanMultiviewPipeline* pipeline = nullptr;
  UdpLinkEmulator* udp_source = nullptr;
  KannalaBrandtIntrinsics intr{};
  AuSeqKeyedSeiDemuxer demuxer{128};

  std::vector<const char*> dev_exts_copy;
  VkPhysicalDeviceVulkan13Features f13{};
  VkPhysicalDeviceVulkan12Features f12{};
  VkPhysicalDeviceVulkan11Features f11{};
  VkPhysicalDeviceFeatures2 f2{};

  AVBufferRef* hw_dev_ref = nullptr;
  AVCodecContext* dec_ctx = nullptr;
  AVFrame* active_frame = nullptr;
  bool frame_locked = false;

  std::deque<SyncedFramePacket> ready_queue;
  TransportDecodeTimings timings{};

  static void lock_vk_queue_cb(AVHWDeviceContext* ctx, std::uint32_t qf, std::uint32_t idx) {
    (void)qf;
    (void)idx;
    auto* self = static_cast<Impl*>(ctx->user_opaque);
    if (self && self->pipeline) {
      self->pipeline->lock_queue();
    }
  }

  static void unlock_vk_queue_cb(AVHWDeviceContext* ctx, std::uint32_t qf, std::uint32_t idx) {
    (void)qf;
    (void)idx;
    auto* self = static_cast<Impl*>(ctx->user_opaque);
    if (self && self->pipeline) {
      self->pipeline->unlock_queue();
    }
  }

  void unlock_and_unref_active() {
    if (active_frame) {
      if (frame_locked && active_frame->hw_frames_ctx && active_frame->data[0]) {
        auto* fctx = reinterpret_cast<AVHWFramesContext*>(active_frame->hw_frames_ctx->data);
        auto* vkfctx = static_cast<AVVulkanFramesContext*>(fctx->hwctx);
        auto* vkf = reinterpret_cast<AVVkFrame*>(active_frame->data[0]);
        vkfctx->unlock_frame(fctx, vkf);
        frame_locked = false;
      }
      av_frame_unref(active_frame);
    }
  }

  ~Impl() {
    unlock_and_unref_active();
    if (active_frame) av_frame_free(&active_frame);
    if (dec_ctx) avcodec_free_context(&dec_ctx);
    if (hw_dev_ref) av_buffer_unref(&hw_dev_ref);
  }
};

InBandSeiVulkanVideoTransport::InBandSeiVulkanVideoTransport()
    : impl_(std::make_unique<Impl>()) {}
InBandSeiVulkanVideoTransport::~InBandSeiVulkanVideoTransport() = default;

TransportDecodeTimings InBandSeiVulkanVideoTransport::last_timings() const noexcept {
  return impl_->timings;
}

bool InBandSeiVulkanVideoTransport::initialize(
    VulkanMultiviewPipeline& shared_pipeline,
    const KannalaBrandtIntrinsics& intr,
    UdpLinkEmulator* optional_udp_source) {
  impl_->pipeline = &shared_pipeline;
  impl_->intr = intr;
  impl_->udp_source = optional_udp_source;

  const SharedVulkanVideoDevice shared = shared_pipeline.shared_video_device();
  if (!shared.has_h265_decode || shared.qf_video_decode < 0 || shared.vk_device == 0) {
    return false;
  }

  impl_->dev_exts_copy = shared.enabled_dev_extensions;

  impl_->f13 = {};
  impl_->f13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
  impl_->f13.synchronization2 = VK_TRUE;

  impl_->f12 = {};
  impl_->f12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
  impl_->f12.pNext = &impl_->f13;
  impl_->f12.timelineSemaphore = VK_TRUE;

  impl_->f11 = {};
  impl_->f11.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES;
  impl_->f11.pNext = &impl_->f12;
  impl_->f11.multiview = VK_TRUE;
  impl_->f11.samplerYcbcrConversion = VK_TRUE;

  impl_->f2 = {};
  impl_->f2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
  impl_->f2.pNext = &impl_->f11;

  impl_->hw_dev_ref = av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_VULKAN);
  if (!impl_->hw_dev_ref) {
    return false;
  }
  auto* hwctx = reinterpret_cast<AVHWDeviceContext*>(impl_->hw_dev_ref->data);
  hwctx->user_opaque = impl_.get();

  auto* vk = static_cast<AVVulkanDeviceContext*>(hwctx->hwctx);
  vk->get_proc_addr = vkGetInstanceProcAddr;
  vk->inst = reinterpret_cast<VkInstance>(shared.vk_instance);
  vk->phys_dev = reinterpret_cast<VkPhysicalDevice>(shared.vk_physical_device);
  vk->act_dev = reinterpret_cast<VkDevice>(shared.vk_device);
  vk->device_features = impl_->f2;
  vk->enabled_dev_extensions = impl_->dev_exts_copy.data();
  vk->nb_enabled_dev_extensions = static_cast<int>(impl_->dev_exts_copy.size());
  configure_ffmpeg_vulkan_queues(
      vk, shared, &Impl::lock_vk_queue_cb, &Impl::unlock_vk_queue_cb);

  if (av_hwdevice_ctx_init(impl_->hw_dev_ref) < 0) {
    return false;
  }

  const AVCodec* dec = avcodec_find_decoder(AV_CODEC_ID_HEVC);
  if (!dec) {
    return false;
  }
  impl_->dec_ctx = avcodec_alloc_context3(dec);
  if (!impl_->dec_ctx) {
    return false;
  }
  impl_->dec_ctx->hw_device_ctx = av_buffer_ref(impl_->hw_dev_ref);
  impl_->dec_ctx->flags |= AV_CODEC_FLAG_LOW_DELAY;
  if (avcodec_open2(impl_->dec_ctx, dec, nullptr) < 0) {
    return false;
  }

  impl_->active_frame = av_frame_alloc();
  return impl_->active_frame != nullptr;
}

bool InBandSeiVulkanVideoTransport::ingest_annex_b_access_unit(
    std::span<const std::uint8_t> annex_b_au) {
  if (!impl_->dec_ctx || annex_b_au.empty()) {
    return false;
  }

  // Stage 5a: < 5 us Pre-Decoder Annex-B PREFIX_SEI_NUT extraction keyed by monotonic au_seq
  const auto t0 = std::chrono::steady_clock::now();
  const std::uint64_t au_seq = impl_->demuxer.ingest_access_unit(annex_b_au);
  const auto t1 = std::chrono::steady_clock::now();
  impl_->timings.sei_demux_us =
      std::chrono::duration<double, std::micro>(t1 - t0).count();

  AVPacket* pkt = av_packet_alloc();
  if (!pkt) {
    return false;
  }
  if (av_new_packet(pkt, static_cast<int>(annex_b_au.size())) < 0) {
    av_packet_free(&pkt);
    return false;
  }
  std::memcpy(pkt->data, annex_b_au.data(), annex_b_au.size());
  pkt->pts = static_cast<std::int64_t>(au_seq);

  // Stage 5b: Zero-copy Vulkan Video H.265 hardware decode
  const int send_rc = avcodec_send_packet(impl_->dec_ctx, pkt);
  av_packet_free(&pkt);

  // Note: When a P-frame's video slices were dropped over RF (leaving only PREFIX_SEI_NUT),
  // avcodec_send_packet or avcodec_receive_frame produces no output frame; au_seq stays in the
  // demuxer map and will be evicted cleanly as soon as the next valid AU decodes!
  if (send_rc < 0) {
    return false;
  }
  return true;
}

std::optional<SyncedFramePacket> InBandSeiVulkanVideoTransport::poll_next_frame() {
  impl_->unlock_and_unref_active();

  while (true) {
    const auto t_dec0 = std::chrono::steady_clock::now();
    const int rx_rc = avcodec_receive_frame(impl_->dec_ctx, impl_->active_frame);
    const auto t_dec1 = std::chrono::steady_clock::now();

    if (rx_rc == 0) {
      impl_->timings.vk_video_decode_ms +=
          std::chrono::duration<double, std::milli>(t_dec1 - t_dec0).count();

      const auto decoded_au_seq = static_cast<std::uint64_t>(impl_->active_frame->pts);
      const auto matched_sei = impl_->demuxer.take_pose_for_decoded_au(decoded_au_seq);

      auto* fctx = reinterpret_cast<AVHWFramesContext*>(impl_->active_frame->hw_frames_ctx->data);
      auto* vkfctx = static_cast<AVVulkanFramesContext*>(fctx->hwctx);
      auto* vkf = reinterpret_cast<AVVkFrame*>(impl_->active_frame->data[0]);

      vkfctx->lock_frame(fctx, vkf);
      impl_->frame_locked = true;

      SyncedFramePacket out{};
      out.image.vk_image = reinterpret_cast<std::uint64_t>(vkf->img[0]);
      out.image.vk_timeline_semaphore = reinterpret_cast<std::uint64_t>(vkf->sem[0]);
      out.image.vk_wait_value = vkf->sem_value[0];
      out.image.vk_current_layout = static_cast<std::int32_t>(vkf->layout[0]);
      out.image.width = static_cast<std::uint32_t>(impl_->active_frame->width);
      out.image.height = static_cast<std::uint32_t>(impl_->active_frame->height);
      out.image.format = (impl_->active_frame->color_range == AVCOL_RANGE_JPEG)
                             ? VideoPixelFormat::kNv12Bt709Full
                             : VideoPixelFormat::kNv12Bt709Narrow;
      out.has_valid_sei = matched_sei.has_value();
      if (matched_sei.has_value()) {
        out.pose_header = *matched_sei;
      }
      out.intrinsics = impl_->intr;
      out.host_decode_ready_us = static_cast<std::uint64_t>(
          std::chrono::duration_cast<std::chrono::microseconds>(
              t_dec1.time_since_epoch())
              .count());
      return out;
    }

    // Need more bitstream packets: poll UDP socket if attached
    if (impl_->udp_source == nullptr) {
      return std::nullopt;
    }
    const auto t_u0 = std::chrono::steady_clock::now();
    auto au_opt = impl_->udp_source->receive_access_unit();
    const auto t_u1 = std::chrono::steady_clock::now();
    if (!au_opt.has_value()) {
      return std::nullopt;
    }
    impl_->timings.udp_rx_ms =
        std::chrono::duration<double, std::milli>(t_u1 - t_u0).count();
    impl_->timings.vk_video_decode_ms = 0.0;

    const auto t_d0 = std::chrono::steady_clock::now();
    ingest_annex_b_access_unit(*au_opt);
    const auto t_d1 = std::chrono::steady_clock::now();
    // Account for hardware decode submission time inside avcodec_send_packet
    impl_->timings.vk_video_decode_ms =
        std::chrono::duration<double, std::milli>(t_d1 - t_d0).count() -
        (impl_->timings.sei_demux_us * 1e-3);
  }
}

void InBandSeiVulkanVideoTransport::release_active_frame(
    std::uint64_t updated_timeline_sem_value) {
  if (impl_->active_frame && impl_->frame_locked && impl_->active_frame->data[0]) {
    auto* vkf = reinterpret_cast<AVVkFrame*>(impl_->active_frame->data[0]);
    vkf->sem_value[0] = updated_timeline_sem_value;
  }
  impl_->unlock_and_unref_active();
}

}  // namespace ar_fpv
