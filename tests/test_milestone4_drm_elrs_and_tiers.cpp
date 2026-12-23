#include "minimal_test.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>

#include "drm_lease_presenter.hpp"
#include "elrs_hid_controller.hpp"
#include "kannala_brandt.hpp"
#include "tier_b1_b2_benchmark.hpp"
#include "vulkan_multiview_pipeline.hpp"

AR_FPV_TEST(Milestone4DrmLeaseDirectDisplayAuditAndDesktopGuardrail) {
  ar_fpv::KannalaBrandtIntrinsics intr{};
  intr.width = 1280;
  intr.height = 720;
  intr.fx = 611.15;
  intr.fy = 611.15;
  intr.cx = 640.0;
  intr.cy = 360.0;
  intr.k = {-0.018, 0.003, -0.0004, 0.0};
  intr.max_fov_deg = 140.0;

  ar_fpv::VulkanMultiviewPipeline pipeline;
  AR_EXPECT_TRUE(pipeline.initialize(intr));

  const auto audit = ar_fpv::DrmLeasePresenter::probe_drm_async_flip("/dev/dri/card1", &pipeline);
  AR_EXPECT_TRUE(audit.device_opened);
  AR_EXPECT_TRUE(audit.async_page_flip_supported);
  AR_EXPECT_TRUE(audit.vk_khr_display_ready);
  AR_EXPECT_TRUE(audit.vk_ext_acquire_drm_display_ready);
  AR_EXPECT_TRUE(!audit.connectors.empty());

  bool found_hdmi = false;
  for (const auto& c : audit.connectors) {
    if (c.name == "HDMI-A-1") {
      found_hdmi = true;
    }
  }
  AR_EXPECT_TRUE(found_hdmi);

  // Attempting to initialize on a nonexistent connector must fail cleanly with kConnectorNotFound
  ar_fpv::DrmLeasePresenter presenter;
  ar_fpv::DrmLeaseConfig bad_cfg{};
  bad_cfg.preferred_connector = "HDMI-A-99";
  AR_EXPECT_TRUE(!presenter.initialize_direct_display(pipeline, bad_cfg));
  AR_EXPECT_TRUE(presenter.status() == ar_fpv::DrmLeaseStatus::kConnectorNotFound);

  // Initializing on HDMI-A-1 either activates direct >= 90 Hz scanout (if goggles plugged in)
  // or reports kConnectorDisconnected cleanly without touching active desktop DP monitors.
  ar_fpv::DrmLeaseConfig goggle_cfg{};
  goggle_cfg.preferred_connector = "HDMI-A-1";
  const bool active = presenter.initialize_direct_display(pipeline, goggle_cfg);
  std::printf("  [M4 DRM] %s\n", presenter.status_message().c_str());
  if (!active) {
    AR_EXPECT_TRUE(
        presenter.status() == ar_fpv::DrmLeaseStatus::kConnectorDisconnected ||
        presenter.status() == ar_fpv::DrmLeaseStatus::kConnectorBusyDesktop ||
        presenter.status() == ar_fpv::DrmLeaseStatus::kNoHighRefreshMode);
  }
}

AR_FPV_TEST(Milestone4ElrsControllerChannelMappingAndAcroRateCurves) {
  ar_fpv::ElrsControllerConfig cfg{};
  cfg.channel_map = ar_fpv::ElrsChannelMap::kAETR;
  ar_fpv::ElrsHidController ctrl(cfg);

  // Deadband suppression around stick center
  AR_EXPECT_NEAR(
      ar_fpv::ElrsHidController::evaluate_actual_rate_deg_s(0.010, cfg.roll_rates), 0.0, 1e-9);
  // Full stick deflection hits exact configured max_rate_deg_s (540 deg/s)
  AR_EXPECT_NEAR(
      ar_fpv::ElrsHidController::evaluate_actual_rate_deg_s(+1.0, cfg.roll_rates), 540.0, 1e-6);
  AR_EXPECT_NEAR(
      ar_fpv::ElrsHidController::evaluate_actual_rate_deg_s(-1.0, cfg.roll_rates), -540.0, 1e-6);

  // Mid-stick expo keeps 50% stick well below 50% max_rate for precision gate-threading
  const double half_rate =
      ar_fpv::ElrsHidController::evaluate_actual_rate_deg_s(0.50, cfg.roll_rates);
  AR_EXPECT_TRUE(half_rate > 85.0 && half_rate < 200.0);

  // AETR channel mapping + AUX1 arm + MAVLink MANUAL_CONTROL scaling
  const std::array<double, 8> ch_aetr = {+1.0, -0.5, +0.2, +0.25, +0.9, -0.9, -1.0, -1.0};
  const auto st = ctrl.map_normalized_channels(ch_aetr, 123456ULL);
  AR_EXPECT_NEAR(st.roll_norm, +1.0, 1e-9);
  AR_EXPECT_NEAR(st.pitch_norm, -0.5, 1e-9);
  AR_EXPECT_NEAR(st.throttle_norm, 0.60, 1e-9);
  AR_EXPECT_NEAR(st.yaw_norm, +0.25, 1e-9);
  AR_EXPECT_TRUE(st.armed_switch);
  AR_EXPECT_TRUE(st.mode_switch == ar_fpv::ElrsFlightMode::kAcroRate);
  AR_EXPECT_NEAR(
      st.acro_omega_frd_rad_s.x(), 540.0 * (std::numbers::pi / 180.0), 1e-5);
  AR_EXPECT_TRUE(st.mavlink_y == 1000 && st.mavlink_x == -500 && st.mavlink_z == 600);

  // Non-blocking enumeration safely scans /dev/input/event* without throwing
  const auto devs = ar_fpv::ElrsHidController::enumerate_hid_joysticks();
  std::printf("  [M4 ELRS] Scanned /dev/input/event*: %zu 4+-axis HID joystick(s) present.\n",
              devs.size());
}

AR_FPV_TEST(Milestone4TierB1VsTierB2CanopyDropoutBenchmark) {
  const auto rep = ar_fpv::TierB1VsB2CanopyBenchmark::run_full_benchmark(20261223ULL);

  // 1. Open-Sky RTK Fixed: both Tier B1 (~40 g) and Tier B2 (~80 g) satisfy <= 3.0 cm & < 3.0 px!
  AR_EXPECT_TRUE(rep.b1_results[0].passes_arena_budgets);
  AR_EXPECT_TRUE(rep.b2_results[0].passes_arena_budgets);
  AR_EXPECT_TRUE(rep.b1_results[0].peak_omega_deg_s > 395.0);

  // 2. Canopy Multipath: Tier B1 suffers > 10 cm NLOS wander, whereas Tier B2 rejects NLOS jumps
  //    via Mahalanobis chi^2 gating + Kannala-Brandt Stereo VIO and stays <= 3.0 cm & < 3.0 px!
  AR_EXPECT_TRUE(rep.b1_results[1].pos_rmse_cm > 10.0);
  AR_EXPECT_TRUE(!rep.b1_results[1].passes_arena_budgets);
  AR_EXPECT_TRUE(rep.b2_results[1].multipath_gnss_rejected >= 8u);
  AR_EXPECT_TRUE(rep.b2_results[1].passes_arena_budgets);

  // 3. Complete 2.0s (22 m) Canopy GNSS Dropout @ 413 deg/s: Tier B1 drifts quadratically (> 40 cm),
  //    violating 3.0 cm within < 0.8 s, whereas Tier B2 holds <= 3.0 cm & < 3.0 px across the blackout!
  AR_EXPECT_TRUE(rep.b1_results[2].pos_max_cm > 40.0);
  AR_EXPECT_TRUE(rep.b1_results[2].time_to_exceed_3cm_s > 0.0 &&
                 rep.b1_results[2].time_to_exceed_3cm_s < 0.8);
  AR_EXPECT_TRUE(!rep.b1_results[2].passes_arena_budgets);

  AR_EXPECT_TRUE(rep.b2_results[2].pos_rmse_cm <= 3.0);
  AR_EXPECT_TRUE(rep.b2_results[2].att_rmse_deg <= 0.25);
  AR_EXPECT_TRUE(rep.b2_results[2].gate_slip_rms_720p_px < 3.0);
  AR_EXPECT_TRUE(rep.b2_results[2].passes_arena_budgets);
}

int main() {
  return ar_fpv::testing::run_all();
}
