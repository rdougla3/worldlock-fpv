#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "ar_fpv/pose_provider.hpp"

namespace ar_fpv {

struct StampedAccessUnit {
  FramePoseHeader pose_header{};
  PoseLookupMode lookup_mode = PoseLookupMode::kUnavailable;
  std::vector<std::uint8_t> annex_b_bytes;
};

// Airborne Exposure-Midpoint Capture Stamper (Source of Truth Sections 2, 4 & 5):
// Queries IPoseProvider at exact t_exp_mid_us = t_trig_us + 0.5 * t_exp_dur_us and prepends a
// 116-byte user_data_unregistered H.265 PREFIX_SEI_NUT NALU ahead of the encoded frame slices.
class CaptureStamper {
 public:
  CaptureStamper(const IPoseProvider& pose_provider, std::uint16_t intrinsics_id = 0) noexcept
      : pose_provider_(pose_provider), intrinsics_id_(intrinsics_id) {}

  [[nodiscard]] std::optional<StampedAccessUnit> stamp_encoded_frame(
      std::uint64_t frame_id,
      std::uint64_t t_trig_us,
      std::uint64_t t_exp_dur_us,
      std::span<const std::uint8_t> encoded_hevc_slices) const;

 private:
  const IPoseProvider& pose_provider_;
  std::uint16_t intrinsics_id_ = 0;
};

}  // namespace ar_fpv
