#include "minimal_test.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include "ar_fpv/pose_provider.hpp"
#include "perf_analyzer.hpp"

namespace {

Sophus::SE3d synthetic_cam_pose(double t_s) {
  // East flight facing +X_ENU with 320 deg/s sinusoidal acro roll
  Eigen::Matrix3d R_east = Eigen::Matrix3d::Zero();
  R_east(1, 0) = -1.0;
  R_east(2, 1) = -1.0;
  R_east(0, 2) = +1.0;
  const double roll = 0.55 * std::sin(2.0 * std::numbers::pi * 1.6 * t_s);
  const Sophus::SO3d R = Sophus::SO3d(R_east) * Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, roll));
  return Sophus::SE3d(R.unit_quaternion(), Eigen::Vector3d(6.0 + 5.0 * t_s, 0.0, 2.2));
}

void write_synthetic_manifest(const std::filesystem::path& p) {
  nlohmann::json m;
  m["intrinsics"] = {
      {"width", 1280},
      {"height", 720},
      {"fx", 611.15},
      {"fy", 611.15},
      {"cx", 640.0},
      {"cy", 360.0},
      {"k", {-0.018, 0.003, -0.0004, 0.0}},
      {"max_fov_deg", 140.0},
  };
  m["virtual_race_gates"] = nlohmann::json::array({
      {
          {"x_enu_m", 16.0},
          {"y_enu_m", 0.0},
          {"z_enu_m", 2.2},
          {"half_width_m", 1.4},
          {"half_height_m", 1.4},
          {"bar_thickness_m", 0.18},
      },
  });
  std::ofstream(p) << m.dump(2);
}

}  // namespace

AR_FPV_TEST(Phase2PerfAnalyzerIsolatesLagSelfOcclusionAndJitterThenVerifiesCleanFlight) {
  const auto tmp = std::filesystem::temp_directory_path() / "ar_fpv_perf_analyzer_test";
  const auto gt_dir = tmp / "gt";
  const auto ar_bad_dir = tmp / "ar_bad";
  const auto ar_good_dir = tmp / "ar_good";
  std::filesystem::create_directories(gt_dir);
  std::filesystem::create_directories(ar_bad_dir);
  std::filesystem::create_directories(ar_good_dir);

  const auto manifest_path = tmp / "manifest.json";
  write_synthetic_manifest(manifest_path);

  nlohmann::json gt_bad_j, gt_good_j, ar_bad_j, ar_good_j;
  gt_bad_j["arena_manifest"] = manifest_path.string();
  gt_good_j["arena_manifest"] = manifest_path.string();
  gt_bad_j["frames"] = nlohmann::json::array();
  gt_good_j["frames"] = nlohmann::json::array();
  ar_bad_j["frames"] = nlohmann::json::array();
  ar_good_j["frames"] = nlohmann::json::array();

  // Generate 120 frames @ 120 Hz (1.0 s):
  //   - Bad run has +16.0 ms temporal lag, +-1.8 cm alternating 120 Hz staircase jitter,
  //     twist-fallback mode, and 25% airframe self-occlusion!
  //   - Good run has 0.0 ms lag, exact cubic spline mode, 0% self-occlusion, < 1 mm smooth pose!
  for (int f = 0; f < 120; ++f) {
    const std::uint64_t t_us = 1000000ULL + static_cast<std::uint64_t>(f) * 8333ULL;
    const double t_s = static_cast<double>(f) * (1.0 / 120.0);
    const Sophus::SE3d T_gt = synthetic_cam_pose(t_s);
    const Sophus::SE3d T_lagged = synthetic_cam_pose(t_s + 0.016);  // +16.0 ms lag

    const Eigen::Vector3d p_gt = T_gt.translation();
    const Eigen::Quaterniond q_gt = T_gt.unit_quaternion();

    nlohmann::json gf = {
        {"frame_idx", f},
        {"true_render_t_us", t_us},
        {"p_enu_cam_m", {p_gt.x(), p_gt.y(), p_gt.z()}},
        {"q_enu_cam_xyzw", {q_gt.x(), q_gt.y(), q_gt.z(), q_gt.w()}},
        {"omega_body_flu_norm_deg_s", 220.0},
        {"accel_body_norm_g", (f == 90) ? 8.5 : 1.2},
        {"self_occlusion_ratio", 0.25},
    };
    gt_bad_j["frames"].push_back(gf);
    // Fixed peripheral propeller sweep (~8.5% FOV, 0.0% frame-to-frame delta) is normal & passes!
    gf["self_occlusion_ratio"] = 0.085;
    gt_good_j["frames"].push_back(gf);

    const double alt_sign = (f % 2 == 0) ? 1.0 : -1.0;
    const Eigen::Vector3d p_bad = T_lagged.translation() + Eigen::Vector3d(0.0, 0.018 * alt_sign, 0.0);
    const Eigen::Quaterniond q_bad = T_lagged.unit_quaternion();
    ar_bad_j["frames"].push_back({
        {"frame_idx", f},
        {"sei_t_exp_mid_us", t_us + 16000ULL},
        {"p_enu_cam_est_m", {p_bad.x(), p_bad.y(), p_bad.z()}},
        {"q_enu_cam_est_xyzw", {q_bad.x(), q_bad.y(), q_bad.z(), q_bad.w()}},
        {"pose_lookup_mode", static_cast<int>(ar_fpv::PoseLookupMode::kConstantTwistFallback)},
    });

    ar_good_j["frames"].push_back({
        {"frame_idx", f},
        {"sei_t_exp_mid_us", t_us},
        {"p_enu_cam_est_m", {p_gt.x(), p_gt.y(), p_gt.z()}},
        {"q_enu_cam_est_xyzw", {q_gt.x(), q_gt.y(), q_gt.z(), q_gt.w()}},
        {"pose_lookup_mode", static_cast<int>(ar_fpv::PoseLookupMode::kExactCubicSpline)},
    });
  }

  std::ofstream(gt_dir / "hidden_gt_log.json") << gt_bad_j.dump();
  std::ofstream(ar_bad_dir / "ar_output_log.json") << ar_bad_j.dump();
  const auto bad_rep =
      ar_fpv::FlightPerfAnalyzer::analyze_blackbox_dirs(gt_dir.string(), ar_bad_dir.string());
  AR_EXPECT_TRUE(bad_rep.valid);
  AR_EXPECT_TRUE(!bad_rep.passes_phase2_stability_gates);
  AR_EXPECT_TRUE(bad_rep.self_occluded_frames == 120u);
  AR_EXPECT_NEAR(bad_rep.effective_pipeline_lag_ms, +16.0, 0.6);
  AR_EXPECT_TRUE(bad_rep.overall_high_freq_jitter_rms_px > 0.8);
  AR_EXPECT_TRUE(bad_rep.twist_fallback_frames == 120u);
  AR_EXPECT_TRUE(bad_rep.findings.size() >= 3u);

  std::ofstream(gt_dir / "hidden_gt_log.json") << gt_good_j.dump();
  std::ofstream(ar_good_dir / "ar_output_log.json") << ar_good_j.dump();
  const auto good_rep =
      ar_fpv::FlightPerfAnalyzer::analyze_blackbox_dirs(gt_dir.string(), ar_good_dir.string());
  AR_EXPECT_TRUE(good_rep.valid);
  AR_EXPECT_TRUE(good_rep.passes_phase2_stability_gates);
  AR_EXPECT_TRUE(good_rep.self_occluded_frames == 0u);
  AR_EXPECT_NEAR(good_rep.effective_pipeline_lag_ms, 0.0, 0.5);
  AR_EXPECT_TRUE(good_rep.overall_high_freq_jitter_rms_px < 0.05);
  AR_EXPECT_NEAR(good_rep.exact_cubic_spline_pct, 100.0, 1e-6);
  AR_EXPECT_TRUE(good_rep.findings.empty());

  std::filesystem::remove_all(tmp);
}

int main() {
  return ar_fpv::testing::run_all();
}
