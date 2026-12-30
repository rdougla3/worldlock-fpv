#include "micro_heatmap_cnn_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>

#include "micro_quad_default_weights.hpp"
#include "roi_projector_and_occlusion_gate.hpp"
#include "vulkan_roi_compute_dispatcher.hpp"

namespace ar_fpv {
namespace {

std::uint32_t compute_ieee_crc32(const std::uint8_t* data, std::size_t len) noexcept {
  std::uint32_t crc = 0xFFFFFFFFu;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc >> 1) ^ (0xEDB88320u & (-(crc & 1u)));
    }
  }
  return ~crc;
}

inline float silu_f(float x) noexcept {
  const float xc = std::clamp(x, -30.0f, 30.0f);
  return xc / (1.0f + std::exp(-xc));
}

inline float sigmoid_f(float x) noexcept {
  const float xc = std::clamp(x, -30.0f, 30.0f);
  return 1.0f / (1.0f + std::exp(-xc));
}

}  // namespace

MicroHeatmapCnnTracker::MicroHeatmapCnnTracker(VulkanRoiComputeDispatcher* gpu_dispatcher)
    : gpu_dispatcher_(gpu_dispatcher) {
  const auto& def = default_micro_quad_cnn_weights();
  weights_.assign(def.begin(), def.end());
  if (gpu_dispatcher_ != nullptr) {
    gpu_dispatcher_->upload_cnn_weights(weights_);
  }
}

void MicroHeatmapCnnTracker::set_gpu_dispatcher(VulkanRoiComputeDispatcher* dispatcher) noexcept {
  gpu_dispatcher_ = dispatcher;
  if (gpu_dispatcher_ != nullptr && weights_.size() == kExpectedWeightCount) {
    gpu_dispatcher_->upload_cnn_weights(weights_);
  }
}

bool MicroHeatmapCnnTracker::load_weights_from_file(
    const std::string& bin_path,
    std::string* out_error) {
  std::ifstream ifs(bin_path, std::ios::binary | std::ios::ate);
  if (!ifs) {
    if (out_error != nullptr) *out_error = "Cannot open CNN weights file: " + bin_path;
    return false;
  }
  const std::streamsize sz = ifs.tellg();
  const std::size_t expected_bytes = 8u + 8u + kExpectedWeightCount * sizeof(float) + 4u;
  if (sz != static_cast<std::streamsize>(expected_bytes)) {
    if (out_error != nullptr) *out_error = "Invalid CNN weight file size";
    return false;
  }
  std::vector<std::uint8_t> blob(expected_bytes);
  ifs.seekg(0);
  ifs.read(reinterpret_cast<char*>(blob.data()), sz);

  if (std::memcmp(blob.data(), "ARFPCNN1", 8) != 0) {
    if (out_error != nullptr) *out_error = "Invalid CNN weight magic header";
    return false;
  }
  std::uint32_t ver = 0;
  std::uint32_t count = 0;
  std::memcpy(&ver, blob.data() + 8, 4);
  std::memcpy(&count, blob.data() + 12, 4);
  if (ver != 1u || count != kExpectedWeightCount) {
    if (out_error != nullptr) *out_error = "Unsupported CNN weight version or parameter count";
    return false;
  }

  std::uint32_t stored_crc = 0;
  std::memcpy(&stored_crc, blob.data() + expected_bytes - 4u, 4);
  const std::uint32_t calc_crc = compute_ieee_crc32(blob.data(), expected_bytes - 4u);
  if (stored_crc != calc_crc) {
    if (out_error != nullptr) *out_error = "CNN weight file CRC32 mismatch";
    return false;
  }

  weights_.resize(kExpectedWeightCount);
  std::memcpy(weights_.data(), blob.data() + 16u, kExpectedWeightCount * sizeof(float));
  if (gpu_dispatcher_ != nullptr) {
    gpu_dispatcher_->upload_cnn_weights(weights_);
  }
  return true;
}

RoiCentroidObservation MicroHeatmapCnnTracker::detect_cpu(
    const RoiFrameContext& ctx,
    std::span<const std::uint8_t> curr_frame_bytes,
    std::span<const std::uint8_t> prev_frame_bytes,
    VideoPixelFormat format) {
  (void)prev_frame_bytes;
  RoiCentroidObservation obs{};
  const auto& roi = ctx.roi;
  if (!roi.in_front_and_in_fov || roi.occluded_by_static_mesh ||
      roi.width < 8 || roi.height < 8 || curr_frame_bytes.empty() ||
      weights_.size() != kExpectedWeightCount || roi.range_m > 28.0) {
    return obs;
  }

  // 1. Sample 64x64 ROI patch in BT.709 YCbCr and apply patch-wise luminance standardization
  std::array<float, 3 * 64 * 64> patch{};
  std::array<float, 64 * 64> raw_y{};
  double y_sum = 0.0;
  const float scale_x = static_cast<float>(roi.width) / 64.0f;
  const float scale_y = static_cast<float>(roi.height) / 64.0f;

  for (int py = 0; py < 64; ++py) {
    const float v = static_cast<float>(roi.y0) + (static_cast<float>(py) + 0.5f) * scale_y;
    for (int px = 0; px < 64; ++px) {
      const float u = static_cast<float>(roi.x0) + (static_cast<float>(px) + 0.5f) * scale_x;
      const Bt709Ycbcr s = sample_frame_bilinear_bt709(
          curr_frame_bytes, ctx.intrinsics.width, ctx.intrinsics.height, format, u, v);
      const std::size_t idx = static_cast<std::size_t>(py * 64 + px);
      raw_y[idx] = s.y;
      y_sum += static_cast<double>(s.y);
      patch[1 * 4096 + idx] = 2.0f * s.cb;
      patch[2 * 4096 + idx] = 2.0f * s.cr;
    }
  }
  const float y_mean = static_cast<float>(y_sum / 4096.0);
  double var_sum = 0.0;
  for (std::size_t i = 0; i < 4096u; ++i) {
    const double d = static_cast<double>(raw_y[i] - y_mean);
    var_sum += d * d;
  }
  const float y_std = std::max(std::sqrt(static_cast<float>(var_sum / 4096.0) + 1e-6f), 0.08f);
  const float inv_std = 1.0f / y_std;
  for (std::size_t i = 0; i < 4096u; ++i) {
    patch[i] = (raw_y[i] - y_mean) * inv_std;
  }

  const float* w1 = weights_.data() + 0;     // [16, 3, 3, 3]
  const float* b1 = weights_.data() + 432;   // [16]
  const float* w2 = weights_.data() + 448;   // [24, 16, 3, 3]
  const float* b2 = weights_.data() + 3904;  // [24]
  const float* w3 = weights_.data() + 3928;  // [24, 24, 3, 3]
  const float* b3 = weights_.data() + 9112;  // [24]
  const float* w4 = weights_.data() + 9136;  // [1, 24, 1, 1]
  const float b4 = weights_[9160];

  // 2. Layer 1: Conv2d(3 -> 16, k=3, stride=2, pad=1) + SiLU -> [16, 32, 32]
  std::array<float, 16 * 32 * 32> l1{};
  for (int co = 0; co < 16; ++co) {
    for (int oy = 0; oy < 32; ++oy) {
      for (int ox = 0; ox < 32; ++ox) {
        float acc = b1[co];
        for (int ci = 0; ci < 3; ++ci) {
          const float* wc = w1 + (co * 3 + ci) * 9;
          const float* pc = patch.data() + ci * 4096;
          for (int ky = 0; ky < 3; ++ky) {
            const int iy = oy * 2 + ky - 1;
            if (iy < 0 || iy >= 64) continue;
            for (int kx = 0; kx < 3; ++kx) {
              const int ix = ox * 2 + kx - 1;
              if (ix < 0 || ix >= 64) continue;
              acc += pc[iy * 64 + ix] * wc[ky * 3 + kx];
            }
          }
        }
        l1[(co * 32 + oy) * 32 + ox] = silu_f(acc);
      }
    }
  }

  // 3. Layer 2: Conv2d(16 -> 24, k=3, stride=2, pad=1) + SiLU -> [24, 16, 16]
  std::array<float, 24 * 16 * 16> l2{};
  for (int co = 0; co < 24; ++co) {
    for (int oy = 0; oy < 16; ++oy) {
      for (int ox = 0; ox < 16; ++ox) {
        float acc = b2[co];
        for (int ci = 0; ci < 16; ++ci) {
          const float* wc = w2 + (co * 16 + ci) * 9;
          const float* lc = l1.data() + ci * 1024;
          for (int ky = 0; ky < 3; ++ky) {
            const int iy = oy * 2 + ky - 1;
            if (iy < 0 || iy >= 32) continue;
            for (int kx = 0; kx < 3; ++kx) {
              const int ix = ox * 2 + kx - 1;
              if (ix < 0 || ix >= 32) continue;
              acc += lc[iy * 32 + ix] * wc[ky * 3 + kx];
            }
          }
        }
        l2[(co * 16 + oy) * 16 + ox] = silu_f(acc);
      }
    }
  }

  // 4. Layer 3 (Dilated=2 Residual) + Layer 4 (1x1 Head) -> [16, 16] CoM logits
  std::array<float, 16 * 16> hm{};
  std::array<float, 16 * 16> probs{};
  int gx_max = 0;
  int gy_max = 0;
  float z_max = -1e9f;

  for (int oy = 0; oy < 16; ++oy) {
    for (int ox = 0; ox < 16; ++ox) {
      float head_acc = b4;
      for (int co = 0; co < 24; ++co) {
        float res = b3[co];
        for (int ci = 0; ci < 24; ++ci) {
          const float* wc = w3 + (co * 24 + ci) * 9;
          const float* lc = l2.data() + ci * 256;
          for (int ky = 0; ky < 3; ++ky) {
            const int iy = oy + (ky - 1) * 2;
            if (iy < 0 || iy >= 16) continue;
            for (int kx = 0; kx < 3; ++kx) {
              const int ix = ox + (kx - 1) * 2;
              if (ix < 0 || ix >= 16) continue;
              res += lc[iy * 16 + ix] * wc[ky * 3 + kx];
            }
          }
        }
        const float l3_val = l2[(co * 16 + oy) * 16 + ox] + silu_f(res);
        head_acc += l3_val * w4[co];
      }
      hm[oy * 16 + ox] = head_acc;
      probs[oy * 16 + ox] = sigmoid_f(head_acc);
      if (head_acc > z_max) {
        z_max = head_acc;
        gx_max = ox;
        gy_max = oy;
      }
    }
  }

  const float p_max = probs[gy_max * 16 + gx_max];
  float side_max = 0.05f;
  for (int gy = 0; gy < 16; ++gy) {
    for (int gx = 0; gx < 16; ++gx) {
      if (std::abs(gx - gx_max) > 2 || std::abs(gy - gy_max) > 2) {
        side_max = std::max(side_max, probs[gy * 16 + gx]);
      }
    }
  }

  const double psr = static_cast<double>(p_max / std::max(side_max, 0.05f));
  obs.confidence = static_cast<double>(p_max);
  obs.peak_to_sidelobe_ratio = psr;
  if (p_max < min_confidence_ || psr < ctx.min_psr) {
    return obs;
  }

  // 5. Sub-pixel 3x3 temperature-scaled soft-argmax decode -> full-frame (u_px, v_px)
  double w_sum = 0.0;
  double sx = 0.0;
  double sy = 0.0;
  for (int dy = -1; dy <= 1; ++dy) {
    const int ny = gy_max + dy;
    if (ny < 0 || ny >= 16) continue;
    for (int dx = -1; dx <= 1; ++dx) {
      const int nx = gx_max + dx;
      if (nx < 0 || nx >= 16) continue;
      const double w = std::exp(2.0 * static_cast<double>(hm[ny * 16 + nx] - z_max));
      w_sum += w;
      sx += w * (static_cast<double>(nx) + 0.5);
      sy += w * (static_cast<double>(ny) + 0.5);
    }
  }

  const double patch_x_norm = (sx / std::max(w_sum, 1e-6)) / 16.0;
  const double patch_y_norm = (sy / std::max(w_sum, 1e-6)) / 16.0;
  obs.valid = true;
  obs.u_px = static_cast<double>(roi.x0) + patch_x_norm * static_cast<double>(roi.width);
  obs.v_px = static_cast<double>(roi.y0) + patch_y_norm * static_cast<double>(roi.height);
  obs.sigma_px = std::clamp(1.6 * (static_cast<double>(roi.width) / 64.0) / std::sqrt(obs.confidence),
                            0.9,
                            4.5);
  return obs;
}

std::optional<RoiCentroidObservation> MicroHeatmapCnnTracker::detect_gpu(
    const RoiFrameContext& ctx,
    const GpuImageHandle& curr_gpu_image,
    const GpuImageHandle* prev_gpu_image) {
  (void)prev_gpu_image;
  if (gpu_dispatcher_ == nullptr) {
    return std::nullopt;
  }
  return gpu_dispatcher_->dispatch_micro_heatmap_cnn(ctx, curr_gpu_image);
}

}  // namespace ar_fpv
