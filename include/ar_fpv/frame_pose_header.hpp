#pragma once

#include <array>
#include <cmath>
#include <cstdint>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <sophus/se3.hpp>

namespace ar_fpv {

// Fixed 16-byte UUID identifying ar_fpv user_data_unregistered H.265 PREFIX_SEI_NUT payloads.
inline constexpr std::array<std::uint8_t, 16> kArFpvSeiUuid = {
    0x41, 0x52, 0x46, 0x50, 0x56, 0x2D, 0x53, 0x45,
    0x49, 0x2D, 0x56, 0x30, 0x30, 0x30, 0x31, 0x00};

inline constexpr std::uint8_t kFramePoseProtocolVersion = 1;
inline constexpr std::size_t kFramePoseWireBytes = 116;

// Local ENU arena coordinate guardrail (< 10 km from Launch Pad (0,0,0)).
// Prevents callers from accidentally passing raw ECEF/UTM (> 1e6 m) into float32 fields.
inline constexpr float kMaxLocalEnuCoordMeters = 10000.0f;

namespace PoseHeaderFlags {
inline constexpr std::uint8_t kPoseValid  = 1u << 0;
inline constexpr std::uint8_t kRtkFixed   = 1u << 1;
inline constexpr std::uint8_t kVioHealthy = 1u << 2;
inline constexpr std::uint8_t kPadLocked  = 1u << 3;
}  // namespace PoseHeaderFlags

struct Pose3fWire {
  std::array<float, 3> translation_enu_m{0.0f, 0.0f, 0.0f};
  // Unit quaternion (x, y, z, w) rotating local frame (RDF or FLU) into world ENU.
  std::array<float, 4> quat_xyzw{0.0f, 0.0f, 0.0f, 1.0f};
};

// Host-side unpacked representation of the 116-byte in-band SEI pose header.
// Explicit little-endian serialization in core/sei_codec guarantees exact 116-byte wire packing
// across x86_64 and aarch64 without relying on compiler-specific struct padding.
struct FramePoseHeader {
  std::array<std::uint8_t, 16> uuid = kArFpvSeiUuid;
  std::uint8_t version = kFramePoseProtocolVersion;
  std::uint8_t flags = 0;
  std::uint16_t intrinsics_id = 0;
  std::uint64_t frame_id = 0;
  std::uint64_t t_exp_mid_us = 0;  // Exposure midpoint (air monotonic FSYNC steady clock)
  Pose3fWire T_world_cam{};        // RDF -> ENU
  std::array<float, 3> omega_cam_rdf{0.0f, 0.0f, 0.0f};  // Instantaneous rad/s in cam (RDF)
  Pose3fWire T_world_body{};       // FLU -> ENU (for airframe-relative HUD vectors)
  float pos_std_m = 0.0f;
  float att_std_rad = 0.0f;
  std::uint32_t crc32 = 0;

  [[nodiscard]] bool is_local_enu_valid() const noexcept {
    for (int i = 0; i < 3; ++i) {
      const float c = T_world_cam.translation_enu_m[i];
      const float b = T_world_body.translation_enu_m[i];
      if (!std::isfinite(c) || !std::isfinite(b) ||
          std::fabs(c) > kMaxLocalEnuCoordMeters ||
          std::fabs(b) > kMaxLocalEnuCoordMeters) {
        return false;
      }
    }
    return true;
  }

  static Pose3fWire to_wire_pose(const Sophus::SE3d& T) noexcept {
    Pose3fWire out;
    out.translation_enu_m = {
        static_cast<float>(T.translation().x()),
        static_cast<float>(T.translation().y()),
        static_cast<float>(T.translation().z())};
    const Eigen::Quaterniond q = T.unit_quaternion().normalized();
    out.quat_xyzw = {
        static_cast<float>(q.x()),
        static_cast<float>(q.y()),
        static_cast<float>(q.z()),
        static_cast<float>(q.w())};
    return out;
  }

  static Sophus::SE3d from_wire_pose(const Pose3fWire& w) noexcept {
    Eigen::Quaterniond q(
        static_cast<double>(w.quat_xyzw[3]),
        static_cast<double>(w.quat_xyzw[0]),
        static_cast<double>(w.quat_xyzw[1]),
        static_cast<double>(w.quat_xyzw[2]));
    if (q.squaredNorm() < 1e-12) {
      q = Eigen::Quaterniond::Identity();
    } else {
      q.normalize();
    }
    const Eigen::Vector3d t(
        static_cast<double>(w.translation_enu_m[0]),
        static_cast<double>(w.translation_enu_m[1]),
        static_cast<double>(w.translation_enu_m[2]));
    return Sophus::SE3d(q, t);
  }
};

}  // namespace ar_fpv
