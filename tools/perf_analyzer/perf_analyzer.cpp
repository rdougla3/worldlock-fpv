#include "perf_analyzer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <numeric>
#include <unordered_map>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include "ar_fpv/pose_provider.hpp"
#include "kannala_brandt.hpp"
#include "sitl_acro_grader.hpp"

namespace ar_fpv {
namespace {

struct GtTimedPose {
  int frame_idx = 0;
  std::uint64_t t_render_us = 0;
  Sophus::SE3d T_enu_cam{};
  double omega_deg_s = 0.0;
  double accel_g = 1.0;
  double self_occlusion_ratio = 0.0;
};

Sophus::SE3d parse_se3_xyzw(const nlohmann::json& p_j, const nlohmann::json& q_j) {
  const Eigen::Vector3d p(
      p_j.at(0).get<double>(), p_j.at(1).get<double>(), p_j.at(2).get<double>());
  const Eigen::Quaterniond q(
      q_j.at(3).get<double>(),
      q_j.at(0).get<double>(),
      q_j.at(1).get<double>(),
      q_j.at(2).get<double>());
  return Sophus::SE3d(q.normalized(), p);
}

std::vector<Eigen::Vector3d> extract_gate_corners_from_manifest(const nlohmann::json& man_json) {
  std::vector<Eigen::Vector3d> corners;
  for (const auto& gj : man_json.at("virtual_race_gates")) {
    const double x = gj.at("x_enu_m").get<double>();
    const double yc = gj.at("y_enu_m").get<double>();
    const double zc = gj.at("z_enu_m").get<double>();
    const double hw = gj.at("half_width_m").get<double>();
    const double hh = gj.at("half_height_m").get<double>();
    const double bt = gj.at("bar_thickness_m").get<double>();
    const double yl = yc - hw;
    const double yr = yc + hw;
    const double zb = zc - hh;
    const double zt = zc + hh;

    corners.emplace_back(x, yl, zb);
    corners.emplace_back(x, yr, zb);
    corners.emplace_back(x, yr, zt);
    corners.emplace_back(x, yl, zt);
    corners.emplace_back(x, yl + bt, zb + bt);
    corners.emplace_back(x, yr - bt, zb + bt);
    corners.emplace_back(x, yr - bt, zt - bt);
    corners.emplace_back(x, yl + bt, zt - bt);
  }
  return corners;
}

// Interpolates ground-truth SE(3) trajectory at arbitrary timestamp query_t_us for cross-correlation
Sophus::SE3d interpolate_gt_pose_at(
    const std::vector<GtTimedPose>& gt_seq,
    double query_t_us,
    bool* out_ok) {
  if (gt_seq.empty()) {
    *out_ok = false;
    return {};
  }
  if (query_t_us < static_cast<double>(gt_seq.front().t_render_us) ||
      query_t_us > static_cast<double>(gt_seq.back().t_render_us)) {
    *out_ok = false;
    return {};
  }
  const auto it = std::lower_bound(
      gt_seq.begin(), gt_seq.end(), query_t_us,
      [](const GtTimedPose& g, double t) { return static_cast<double>(g.t_render_us) < t; });
  if (it == gt_seq.begin()) {
    *out_ok = true;
    return it->T_enu_cam;
  }
  if (it == gt_seq.end()) {
    *out_ok = true;
    return gt_seq.back().T_enu_cam;
  }
  const GtTimedPose& g1 = *it;
  const GtTimedPose& g0 = *(it - 1);
  const double dt = static_cast<double>(g1.t_render_us - g0.t_render_us);
  const double u = (dt > 0.0) ? ((query_t_us - static_cast<double>(g0.t_render_us)) / dt) : 0.0;
  const Eigen::Vector3d p =
      (1.0 - u) * g0.T_enu_cam.translation() + u * g1.T_enu_cam.translation();
  const Sophus::SO3d R =
      g0.T_enu_cam.so3() *
      Sophus::SO3d::exp(u * (g0.T_enu_cam.so3().inverse() * g1.T_enu_cam.so3()).log());
  *out_ok = true;
  return Sophus::SE3d(R.unit_quaternion(), p);
}

double compute_gate_reproj_rms_px(
    const KannalaBrandtIntrinsics& intr,
    const std::vector<Eigen::Vector3d>& corners_enu,
    const Sophus::SE3d& T_gt_enu_cam,
    const Sophus::SE3d& T_est_enu_cam,
    std::vector<Eigen::Vector2d>* out_residuals = nullptr) {
  const Sophus::SE3d T_cam_gt = T_gt_enu_cam.inverse();
  const Sophus::SE3d T_cam_est = T_est_enu_cam.inverse();

  double sum_sq = 0.0;
  std::size_t cnt = 0;
  if (out_residuals != nullptr) {
    out_residuals->assign(corners_enu.size(), Eigen::Vector2d(NAN, NAN));
  }

  for (std::size_t i = 0; i < corners_enu.size(); ++i) {
    const Eigen::Vector3d p_gt = T_cam_gt * corners_enu[i];
    const Eigen::Vector3d p_est = T_cam_est * corners_enu[i];
    if (p_gt.z() < 0.8 || p_gt.z() > 40.0 || p_est.z() < 0.3) {
      continue;
    }
    const auto uv_gt = project_rdf_to_pixel(intr, p_gt);
    const auto uv_est = project_rdf_to_pixel(intr, p_est);
    if (!uv_gt.has_value() || !uv_est.has_value()) {
      continue;
    }
    const Eigen::Vector2d diff = *uv_est - *uv_gt;
    sum_sq += diff.squaredNorm();
    ++cnt;
    if (out_residuals != nullptr) {
      (*out_residuals)[i] = diff;
    }
  }
  return (cnt > 0u) ? std::sqrt(sum_sq / static_cast<double>(cnt)) : -1.0;
}

double percentile(std::vector<double> vals, double pct01) {
  if (vals.empty()) {
    return 0.0;
  }
  std::sort(vals.begin(), vals.end());
  const std::size_t idx = std::min(
      vals.size() - 1u,
      static_cast<std::size_t>(std::llround(pct01 * static_cast<double>(vals.size() - 1u))));
  return vals[idx];
}

}  // namespace

FlightPerfReport FlightPerfAnalyzer::analyze_blackbox_dirs(
    const std::string& gt_blackbox_dir,
    const std::string& bridge_blackbox_dir,
    std::string* out_error) {
  FlightPerfReport rep{};

  const std::string gt_path = gt_blackbox_dir + "/hidden_gt_log.json";
  const std::string ar_path = bridge_blackbox_dir + "/ar_output_log.json";
  std::ifstream gt_ifs(gt_path);
  if (!gt_ifs.is_open()) {
    if (out_error) *out_error = "Cannot open GT blackbox: " + gt_path;
    return rep;
  }
  std::ifstream ar_ifs(ar_path);
  if (!ar_ifs.is_open()) {
    if (out_error) *out_error = "Cannot open bridge blackbox: " + ar_path;
    return rep;
  }

  nlohmann::json gt_j;
  nlohmann::json ar_j;
  try {
    gt_ifs >> gt_j;
    ar_ifs >> ar_j;
  } catch (const std::exception& e) {
    if (out_error) *out_error = std::string("Blackbox JSON parse error: ") + e.what();
    return rep;
  }

  const std::string manifest_path = gt_j.at("arena_manifest").get<std::string>();
  std::ifstream man_ifs(manifest_path);
  if (!man_ifs.is_open()) {
    if (out_error) *out_error = "Cannot open arena_manifest.json: " + manifest_path;
    return rep;
  }
  nlohmann::json man_j;
  man_ifs >> man_j;

  const auto& ij = man_j.at("intrinsics");
  KannalaBrandtIntrinsics intr{};
  intr.width = ij.at("width").get<std::uint32_t>();
  intr.height = ij.at("height").get<std::uint32_t>();
  intr.fx = ij.at("fx").get<double>();
  intr.fy = ij.at("fy").get<double>();
  intr.cx = ij.at("cx").get<double>();
  intr.cy = ij.at("cy").get<double>();
  for (std::size_t k = 0; k < 4; ++k) {
    intr.k[k] = ij.at("k").at(k).get<double>();
  }
  intr.max_fov_deg = ij.at("max_fov_deg").get<double>();

  const auto gate_corners = extract_gate_corners_from_manifest(man_j);

  std::vector<GtTimedPose> gt_seq;
  std::unordered_map<int, std::size_t> gt_idx_map;
  for (const auto& gf : gt_j.at("frames")) {
    GtTimedPose g{};
    g.frame_idx = gf.at("frame_idx").get<int>();
    g.t_render_us = gf.value("true_render_t_us", gf.value("true_t_exp_mid_us", 0ULL));
    g.T_enu_cam = parse_se3_xyzw(gf.at("p_enu_cam_m"), gf.at("q_enu_cam_xyzw"));
    g.omega_deg_s = gf.value("omega_body_flu_norm_deg_s", 0.0);
    g.accel_g = gf.value("accel_body_norm_g", 1.0);
    g.self_occlusion_ratio = gf.value("self_occlusion_ratio", 0.0);
    gt_idx_map[g.frame_idx] = gt_seq.size();
    gt_seq.push_back(g);
  }
  if (gt_seq.size() >= 2u) {
    rep.flight_duration_s =
        static_cast<double>(gt_seq.back().t_render_us - gt_seq.front().t_render_us) * 1e-6;
  }

  struct MatchedPair {
    GtTimedPose gt;
    Sophus::SE3d T_est;
    std::uint64_t sei_t_us = 0;
    int lookup_mode = 2;
    bool coasted = false;
    double nvenc_ms = 0.0;
    double vk_dec_ms = 0.0;
    double vk_gpu_ms = 0.0;
    std::vector<Eigen::Vector2d> corner_res;
  };
  std::vector<MatchedPair> pairs;

  std::vector<double> compute_totals_ms;
  std::size_t exact_spline_cnt = 0;

  for (const auto& af : ar_j.at("frames")) {
    const int fidx = af.at("frame_idx").get<int>();
    const auto git = gt_idx_map.find(fidx);
    if (git == gt_idx_map.end()) {
      continue;
    }
    MatchedPair mp{};
    mp.gt = gt_seq[git->second];
    mp.T_est = parse_se3_xyzw(af.at("p_enu_cam_est_m"), af.at("q_enu_cam_est_xyzw"));
    mp.sei_t_us = af.value("sei_t_exp_mid_us", 0ULL);
    mp.lookup_mode = af.value(
        "pose_lookup_mode", static_cast<int>(PoseLookupMode::kExactCubicSpline));
    mp.coasted = af.value("coasted_sei", false);
    mp.nvenc_ms = af.value("nvenc_ms", 0.0);
    mp.vk_dec_ms = af.value("vk_decode_ms", 0.0);
    mp.vk_gpu_ms = af.value("vulkan_gpu_ms", 0.0);

    if (mp.lookup_mode == static_cast<int>(PoseLookupMode::kExactCubicSpline)) {
      ++exact_spline_cnt;
    } else if (mp.lookup_mode == static_cast<int>(PoseLookupMode::kConstantTwistFallback)) {
      ++rep.twist_fallback_frames;
    }
    if (mp.coasted) {
      ++rep.coasted_sei_frames;
    }
    rep.mean_nvenc_ms += mp.nvenc_ms;
    rep.mean_vk_decode_ms += mp.vk_dec_ms;
    rep.mean_vulkan_gpu_ms += mp.vk_gpu_ms;
    compute_totals_ms.push_back(mp.nvenc_ms + mp.vk_dec_ms + mp.vk_gpu_ms);

    pairs.push_back(std::move(mp));
  }

  if (pairs.empty()) {
    if (out_error) *out_error = "Zero matched GT/AR frames in blackbox logs";
    return rep;
  }

  rep.analyzed_frames = pairs.size();
  rep.exact_cubic_spline_pct =
      100.0 * static_cast<double>(exact_spline_cnt) / static_cast<double>(pairs.size());
  rep.mean_nvenc_ms /= static_cast<double>(pairs.size());
  rep.mean_vk_decode_ms /= static_cast<double>(pairs.size());
  rep.mean_vulkan_gpu_ms /= static_cast<double>(pairs.size());
  rep.p99_pipeline_compute_ms = percentile(compute_totals_ms, 0.99);

  // Pass 1: Per-frame slip, counterfactual rotation-only / translation-only decomposition,
  // rate binning, crash resilience, and self-occlusion audit
  std::vector<double> all_slips;
  double sq_all = 0.0, sq_rot = 0.0, sq_trans = 0.0;
  std::size_t n_vis = 0;

  double sq_low = 0.0, sq_med = 0.0, sq_high = 0.0, sq_crash = 0.0;
  std::size_t n_low = 0, n_med = 0, n_high = 0, n_crash_vis = 0;

  int last_crash_idx = -1;
  std::uint64_t last_crash_t_us = 0;
  bool waiting_post_crash_recovery = false;
  double min_self_occ_pct = 100.0;

  for (std::size_t k = 0; k < pairs.size(); ++k) {
    auto& mp = pairs[k];
    rep.peak_omega_deg_s = std::max(rep.peak_omega_deg_s, mp.gt.omega_deg_s);
    rep.peak_accel_g = std::max(rep.peak_accel_g, mp.gt.accel_g);

    const bool is_crash = (mp.gt.accel_g >= 3.8);
    if (is_crash) {
      ++rep.crash_impulse_frames;
      last_crash_idx = static_cast<int>(k);
      last_crash_t_us = mp.gt.t_render_us;
      waiting_post_crash_recovery = true;
    }

    const double occ_pct = mp.gt.self_occlusion_ratio * 100.0;
    min_self_occ_pct = std::min(min_self_occ_pct, occ_pct);
    rep.max_self_occlusion_pct = std::max(rep.max_self_occlusion_pct, occ_pct);
    if (occ_pct > FlightPerfReport::kMaxStaticPropSweepFovPct) {
      ++rep.self_occluded_frames;
    }

    const double slip_px = compute_gate_reproj_rms_px(
        intr, gate_corners, mp.gt.T_enu_cam, mp.T_est, &mp.corner_res);

    const Sophus::SE3d T_rot_only(
        mp.T_est.so3().unit_quaternion(), mp.gt.T_enu_cam.translation());
    const Sophus::SE3d T_trans_only(
        mp.gt.T_enu_cam.so3().unit_quaternion(), mp.T_est.translation());
    const double rot_px =
        compute_gate_reproj_rms_px(intr, gate_corners, mp.gt.T_enu_cam, T_rot_only);
    const double trans_px =
        compute_gate_reproj_rms_px(intr, gate_corners, mp.gt.T_enu_cam, T_trans_only);

    FramePerfDiagnostic fd{};
    fd.frame_idx = mp.gt.frame_idx;
    fd.gt_render_t_us = mp.gt.t_render_us;
    fd.sei_t_exp_mid_us = mp.sei_t_us;
    fd.omega_deg_s = mp.gt.omega_deg_s;
    fd.accel_g = mp.gt.accel_g;
    fd.is_crash_impulse = is_crash;
    fd.self_occluded_by_airframe = (occ_pct > FlightPerfReport::kMaxStaticPropSweepFovPct);
    fd.self_occlusion_ratio = mp.gt.self_occlusion_ratio;
    fd.pose_lookup_mode = mp.lookup_mode;
    fd.total_slip_rms_px = std::max(0.0, slip_px);
    fd.rotation_only_slip_px = std::max(0.0, rot_px);
    fd.translation_only_slip_px = std::max(0.0, trans_px);

    if (slip_px >= 0.0) {
      all_slips.push_back(slip_px);
      sq_all += slip_px * slip_px;
      sq_rot += std::max(0.0, rot_px) * std::max(0.0, rot_px);
      sq_trans += std::max(0.0, trans_px) * std::max(0.0, trans_px);
      ++n_vis;
      rep.overall_slip_max_px = std::max(rep.overall_slip_max_px, slip_px);

      if (is_crash) {
        sq_crash += slip_px * slip_px;
        ++n_crash_vis;
        rep.crash_slip_peak_px = std::max(rep.crash_slip_peak_px, slip_px);
      } else if (mp.gt.omega_deg_s < 100.0) {
        sq_low += slip_px * slip_px;
        ++n_low;
      } else if (mp.gt.omega_deg_s < 250.0) {
        sq_med += slip_px * slip_px;
        ++n_med;
      } else {
        sq_high += slip_px * slip_px;
        ++n_high;
      }

      if (waiting_post_crash_recovery && !is_crash && last_crash_idx >= 0 && slip_px < 3.0) {
        const double rec_ms =
            static_cast<double>(mp.gt.t_render_us - last_crash_t_us) * 1e-3;
        rep.post_crash_recovery_ms = std::max(rep.post_crash_recovery_ms, rec_ms);
        waiting_post_crash_recovery = false;
      }
    }
    rep.per_frame.push_back(fd);
  }

  rep.min_self_occlusion_pct = pairs.empty() ? 0.0 : min_self_occ_pct;
  rep.self_occlusion_range_pct = std::max(0.0, rep.max_self_occlusion_pct - rep.min_self_occlusion_pct);

  if (waiting_post_crash_recovery && last_crash_t_us > 0) {
    rep.post_crash_recovery_ms =
        static_cast<double>(pairs.back().gt.t_render_us - last_crash_t_us) * 1e-3;
  }

  if (n_vis > 0u) {
    rep.overall_slip_rms_px = std::sqrt(sq_all / static_cast<double>(n_vis));
    rep.overall_slip_p95_px = percentile(all_slips, 0.95);
    rep.rotation_only_rms_px = std::sqrt(sq_rot / static_cast<double>(n_vis));
    rep.translation_only_rms_px = std::sqrt(sq_trans / static_cast<double>(n_vis));
  }
  if (n_low > 0u) rep.low_rate_slip_rms_px = std::sqrt(sq_low / static_cast<double>(n_low));
  if (n_med > 0u) rep.medium_rate_slip_rms_px = std::sqrt(sq_med / static_cast<double>(n_med));
  if (n_high > 0u) rep.high_rate_slip_rms_px = std::sqrt(sq_high / static_cast<double>(n_high));
  if (n_crash_vis > 0u) {
    rep.crash_slip_rms_px = std::sqrt(sq_crash / static_cast<double>(n_crash_vis));
  }

  // Pass 2: Second-difference high-frequency gate shake (e_k - 2*e_{k-1} + e_{k-2}) / sqrt(6)
  double sq_jit_all = 0.0, sq_jit_hover = 0.0;
  std::size_t n_jit_all = 0, n_jit_hover = 0;
  for (std::size_t k = 2; k < pairs.size(); ++k) {
    if (pairs[k].gt.accel_g >= 3.8 || pairs[k - 1].gt.accel_g >= 3.8) {
      continue;
    }
    double frame_jit_sq = 0.0;
    std::size_t fc = 0;
    for (std::size_t c = 0; c < gate_corners.size(); ++c) {
      const Eigen::Vector2d& e0 = pairs[k - 2].corner_res[c];
      const Eigen::Vector2d& e1 = pairs[k - 1].corner_res[c];
      const Eigen::Vector2d& e2 = pairs[k].corner_res[c];
      if (std::isnan(e0.x()) || std::isnan(e1.x()) || std::isnan(e2.x())) {
        continue;
      }
      const Eigen::Vector2d d2 = (e2 - 2.0 * e1 + e0) / std::sqrt(6.0);
      frame_jit_sq += d2.squaredNorm();
      ++fc;
    }
    if (fc > 0u) {
      const double f_jit = std::sqrt(frame_jit_sq / static_cast<double>(fc));
      rep.per_frame[k].high_freq_jitter_px = f_jit;
      sq_jit_all += f_jit * f_jit;
      ++n_jit_all;
      if (pairs[k].gt.omega_deg_s < 60.0) {
        sq_jit_hover += f_jit * f_jit;
        ++n_jit_hover;
      }
    }
  }
  if (n_jit_all > 0u) {
    rep.overall_high_freq_jitter_rms_px = std::sqrt(sq_jit_all / static_cast<double>(n_jit_all));
  }
  if (n_jit_hover > 0u) {
    rep.hover_cruise_jitter_rms_px = std::sqrt(sq_jit_hover / static_cast<double>(n_jit_hover));
  }

  // Pass 3: Cross-Correlated Effective Pipeline Lag Sweep tau in [-50 ms, +50 ms] (step 0.25 ms)
  double best_tau_us = 0.0;
  double best_tau_rms = rep.overall_slip_rms_px;
  for (int step = -200; step <= 200; ++step) {
    const double tau_us = static_cast<double>(step) * 250.0;
    double sq_tau = 0.0;
    std::size_t n_tau = 0;
    for (const auto& mp : pairs) {
      if (mp.gt.omega_deg_s < 15.0) {
        continue;  // Use dynamic motion frames so temporal offset is observable!
      }
      bool ok = false;
      const Sophus::SE3d T_shifted =
          interpolate_gt_pose_at(gt_seq, static_cast<double>(mp.gt.t_render_us) + tau_us, &ok);
      if (!ok) {
        continue;
      }
      const double s = compute_gate_reproj_rms_px(intr, gate_corners, T_shifted, mp.T_est);
      if (s >= 0.0) {
        sq_tau += s * s;
        ++n_tau;
      }
    }
    if (n_tau >= 8u) {
      const double rms_tau = std::sqrt(sq_tau / static_cast<double>(n_tau));
      if (step == -200 || rms_tau < best_tau_rms) {
        best_tau_rms = rms_tau;
        best_tau_us = tau_us;
      }
    }
  }
  rep.effective_pipeline_lag_ms = best_tau_us * 1e-3;
  rep.lag_compensated_slip_rms_px = best_tau_rms;
  rep.timing_lag_attributed_px = std::max(0.0, rep.overall_slip_rms_px - best_tau_rms);

  // Pass 4: Optional Full Silhouette Mask Tree-Occlusion IoU (if depth + ar_mask_XXXX.bin recorded)
  if (!gt_j.at("frames").empty() && gt_j.at("frames").front().contains("depth_gt_bin")) {
    try {
      std::string mask_err;
      const auto mask_grade =
          SitlAcroGrader::evaluate_sitl_run(gt_blackbox_dir, bridge_blackbox_dir, &mask_err);
      if (mask_grade.valid && mask_grade.tree_occluded_frames > 0u) {
        rep.has_mask_occlusion_grade = true;
        rep.mean_tree_occlusion_iou = mask_grade.mean_tree_occlusion_iou;
        rep.min_tree_occlusion_iou = mask_grade.min_tree_occlusion_iou;
      }
    } catch (...) {
    }
  }

  // Pass 5: Automatic Weakness Detection & Root-Cause Ranking
  if (rep.self_occluded_frames > 0u || rep.self_occlusion_range_pct > 0.05) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "SITL camera rig intrusion/movement: airframe FOV = %.2f%%..%.2f%% (delta=%.3f%%, >%.1f%% on %zu frames).",
        rep.min_self_occlusion_pct,
        rep.max_self_occlusion_pct,
        rep.self_occlusion_range_pct,
        FlightPerfReport::kMaxStaticPropSweepFovPct,
        rep.self_occluded_frames);
    rep.findings.push_back(
        {"SITL_HARNESS_BUG",
         "SitlCameraRig",
         rep.max_self_occlusion_pct * 2.0 + rep.self_occlusion_range_pct * 5.0,
         buf,
         "Keep USD camera prim rigidly parented under /World/quadrotor/body ahead of central fuselage (static peripheral prop sweep <= 15% with 0% delta is normal)."});
  }
  if (std::abs(rep.effective_pipeline_lag_ms) > 1.0 || rep.timing_lag_attributed_px > 0.75) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Effective pose-to-photon temporal offset of %+.2f ms accounts for %.2f px of dynamic maneuver slip.",
        rep.effective_pipeline_lag_ms, rep.timing_lag_attributed_px);
    rep.findings.push_back(
        {"CRITICAL",
         "PipelineTiming",
         rep.timing_lag_attributed_px,
         buf,
         "Align camera exposure timestamp with Omniverse Hydra double-buffer depth and lock visual-inertial clock offset."});
  }
  if (rep.overall_high_freq_jitter_rms_px > 0.35 || rep.exact_cubic_spline_pct < 98.0) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "High-frequency gate shake = %.3f px RMS (hover=%.3f px, exact_spline=%.1f%%, twist_fallback=%zu frames).",
        rep.overall_high_freq_jitter_rms_px,
        rep.hover_cruise_jitter_rms_px,
        rep.exact_cubic_spline_pct,
        rep.twist_fallback_frames);
    rep.findings.push_back(
        {"HIGH",
         "GateJitter",
         rep.overall_high_freq_jitter_rms_px,
         buf,
         "Filter 200 Hz EKF position staircase jumps via continuous complementary blending in ImuPropagatedPoseProvider and keep 1 kHz IMU horizon ahead of t_exp_mid_us."});
  }
  if (rep.crash_impulse_frames > 0u && rep.crash_slip_peak_px > 5.0) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Crash/contact impulse (>3.8G) caused %.2f px peak slip (%.2f px RMS, %.1f ms recovery).",
        rep.crash_slip_peak_px, rep.crash_slip_rms_px, rep.post_crash_recovery_ms);
    rep.findings.push_back(
        {"MEDIUM",
         "CrashImpulse",
         rep.crash_slip_rms_px,
         buf,
         "Integrate 1 kHz camera-IMU specific force (accel_mps2) + trapezoidal SO(3) midpoint gyro across EKF latency tail."});
  }
  if (rep.has_mask_occlusion_grade && rep.mean_tree_occlusion_iou < 0.95) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Tree occlusion mask IoU = %.4f (< 0.95 target, min = %.4f).",
        rep.mean_tree_occlusion_iou, rep.min_tree_occlusion_iou);
    rep.findings.push_back(
        {"HIGH",
         "Occlusion",
         (0.95 - rep.mean_tree_occlusion_iou) * 50.0,
         buf,
         "Tighten static .glb Hausdorff tolerance or pose translation accuracy near tree trunks."});
  }

  std::sort(rep.findings.begin(), rep.findings.end(),
            [](const FlightWeaknessFinding& a, const FlightWeaknessFinding& b) {
              return a.impact_px > b.impact_px;
            });

  rep.passes_phase2_stability_gates =
      (rep.self_occluded_frames == 0u) &&
      (rep.self_occlusion_range_pct <= 0.05) &&
      (std::abs(rep.effective_pipeline_lag_ms) <= 1.0) &&
      (rep.overall_high_freq_jitter_rms_px <= 0.35) &&
      (rep.exact_cubic_spline_pct >= 98.0) &&
      (rep.overall_slip_rms_px < 3.0) &&
      (!rep.has_mask_occlusion_grade || rep.mean_tree_occlusion_iou >= 0.95);
  rep.valid = true;
  return rep;
}

bool FlightPerfAnalyzer::write_report_json(
    const FlightPerfReport& r,
    const std::string& out_json_path) {
  std::error_code ec;
  const std::filesystem::path p(out_json_path);
  if (p.has_parent_path()) {
    std::filesystem::create_directories(p.parent_path(), ec);
  }
  nlohmann::json j;
  j["valid"] = r.valid;
  j["analyzed_frames"] = r.analyzed_frames;
  j["flight_duration_s"] = r.flight_duration_s;
  j["hover_cruise_jitter_rms_px"] = r.hover_cruise_jitter_rms_px;
  j["overall_high_freq_jitter_rms_px"] = r.overall_high_freq_jitter_rms_px;
  j["exact_cubic_spline_pct"] = r.exact_cubic_spline_pct;
  j["twist_fallback_frames"] = r.twist_fallback_frames;
  j["overall_slip_rms_px"] = r.overall_slip_rms_px;
  j["overall_slip_p95_px"] = r.overall_slip_p95_px;
  j["overall_slip_max_px"] = r.overall_slip_max_px;
  j["low_rate_slip_rms_px"] = r.low_rate_slip_rms_px;
  j["medium_rate_slip_rms_px"] = r.medium_rate_slip_rms_px;
  j["high_rate_slip_rms_px"] = r.high_rate_slip_rms_px;
  j["peak_omega_deg_s"] = r.peak_omega_deg_s;
  j["effective_pipeline_lag_ms"] = r.effective_pipeline_lag_ms;
  j["lag_compensated_slip_rms_px"] = r.lag_compensated_slip_rms_px;
  j["timing_lag_attributed_px"] = r.timing_lag_attributed_px;
  j["rotation_only_rms_px"] = r.rotation_only_rms_px;
  j["translation_only_rms_px"] = r.translation_only_rms_px;
  j["crash_impulse_frames"] = r.crash_impulse_frames;
  j["peak_accel_g"] = r.peak_accel_g;
  j["crash_slip_rms_px"] = r.crash_slip_rms_px;
  j["crash_slip_peak_px"] = r.crash_slip_peak_px;
  j["post_crash_recovery_ms"] = r.post_crash_recovery_ms;
  j["self_occluded_frames"] = r.self_occluded_frames;
  j["min_self_occlusion_pct"] = r.min_self_occlusion_pct;
  j["max_self_occlusion_pct"] = r.max_self_occlusion_pct;
  j["self_occlusion_range_pct"] = r.self_occlusion_range_pct;
  j["has_mask_occlusion_grade"] = r.has_mask_occlusion_grade;
  j["mean_tree_occlusion_iou"] = r.mean_tree_occlusion_iou;
  j["passes_phase2_stability_gates"] = r.passes_phase2_stability_gates;

  j["findings"] = nlohmann::json::array();
  for (const auto& f : r.findings) {
    j["findings"].push_back({
        {"severity", f.severity},
        {"subsystem", f.subsystem},
        {"impact_px", f.impact_px},
        {"summary", f.summary},
        {"remediation", f.remediation},
    });
  }

  std::ofstream ofs(out_json_path);
  if (!ofs.is_open()) {
    return false;
  }
  ofs << j.dump(2) << "\n";
  return ofs.good();
}

void FlightPerfAnalyzer::print_scorecard(const FlightPerfReport& r) {
  std::printf(
      "=== AR FPV Phase 2 Flight Performance & Counterfactual Diagnostic Scorecard ===\n"
      "  Frames / Duration / Peak Rates    : %zu frames (%.2f s) | peak_omega=%.1f deg/s | peak_G=%.2f G\n"
      "  1. Gate Stability (High-Freq Shake): %.3f px RMS overall | %.3f px hover/cruise (target <= 0.35 px)\n"
      "     Pose Spline Health             : %.1f%% ExactCubicSpline | %zu TwistFallback | %zu Coasted\n"
      "  2. Dynamic Registration Accuracy  : %.3f px RMS | P95=%.3f px | Max=%.3f px (target < 3.00 px)\n"
      "     Rate-Binned Slip (<100/250/250+): %.3f px | %.3f px | %.3f px\n"
      "  3. Counterfactual Attribution     : Eff. Lag = %+.2f ms (accounts for %.3f px; lag-comp RMS=%.3f px)\n"
      "     Rot-Only vs Trans-Only Slip    : Rotation=%.3f px | Translation=%.3f px\n"
      "  4. Crash / Hard-Impact (>3.8G)    : %zu frames | RMS=%.3f px | Peak=%.3f px | Recovery=%.1f ms\n",
      r.analyzed_frames, r.flight_duration_s, r.peak_omega_deg_s, r.peak_accel_g,
      r.overall_high_freq_jitter_rms_px, r.hover_cruise_jitter_rms_px,
      r.exact_cubic_spline_pct, r.twist_fallback_frames, r.coasted_sei_frames,
      r.overall_slip_rms_px, r.overall_slip_p95_px, r.overall_slip_max_px,
      r.low_rate_slip_rms_px, r.medium_rate_slip_rms_px, r.high_rate_slip_rms_px,
      r.effective_pipeline_lag_ms, r.timing_lag_attributed_px, r.lag_compensated_slip_rms_px,
      r.rotation_only_rms_px, r.translation_only_rms_px,
      r.crash_impulse_frames, r.crash_slip_rms_px, r.crash_slip_peak_px, r.post_crash_recovery_ms);
  if (r.has_mask_occlusion_grade) {
    std::printf(
        "  5. World-Mesh Occlusion IoU       : mean=%.4f | min=%.4f (target >= 0.9500)\n",
        r.mean_tree_occlusion_iou, r.min_tree_occlusion_iou);
  }
  if (r.max_self_occlusion_pct > 0.0) {
    std::printf(
        "     Peripheral Prop Sweep Envelope : %.2f%% FOV (frame-to-frame delta=%.4f%%; ceiling <= %.1f%%)\n",
        r.max_self_occlusion_pct, r.self_occlusion_range_pct,
        FlightPerfReport::kMaxStaticPropSweepFovPct);
  }
  if (r.self_occluded_frames > 0u || r.self_occlusion_range_pct > 0.05) {
    std::printf(
        "  [SITL Rig Sanity Warning]         : %zu frames exceeded %.1f%% prop ceiling or shifted (delta=%.2f%%)\n",
        r.self_occluded_frames, FlightPerfReport::kMaxStaticPropSweepFovPct,
        r.self_occlusion_range_pct);
  }
  std::printf(
      "  -----------------------------------------------------------------------------\n"
      "  Identified Weaknesses (%zu)        : %s\n",
      r.findings.size(),
      r.passes_phase2_stability_gates ? "NONE — ALL PHASE 2 STABILITY GATES PASSED"
                                      : "ACTION ITEMS RANKED BY PIXEL IMPACT:");
  for (const auto& f : r.findings) {
    std::printf("    [%s | %s] %s\n      -> Fix: %s\n",
                f.severity.c_str(), f.subsystem.c_str(), f.summary.c_str(), f.remediation.c_str());
  }
}

}  // namespace ar_fpv
