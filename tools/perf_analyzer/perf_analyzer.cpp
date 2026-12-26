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
  bool explicit_contact_impact = false;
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

std::vector<Eigen::Vector3d> extract_obstacle_ray_targets_from_manifest(
    const nlohmann::json& man_json,
    const std::vector<Eigen::Vector3d>& gate_corners) {
  std::vector<Eigen::Vector3d> targets = gate_corners;
  if (man_json.contains("trees") && man_json.at("trees").is_array()) {
    for (const auto& tj : man_json.at("trees")) {
      const double tx = tj.value("x_enu", 0.0);
      const double ty = tj.value("y_enu", 0.0);
      const double tr = tj.value("trunk_radius_m", 0.36);
      for (double z : {1.4, 2.3}) {
        targets.emplace_back(tx, ty - tr, z);
        targets.emplace_back(tx, ty + tr, z);
      }
    }
  }
  return targets;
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
    std::vector<Eigen::Vector2d>* out_residuals = nullptr,
    std::vector<Eigen::Vector2d>* out_gt_uvs = nullptr,
    double* out_near_field_rms_px = nullptr) {
  const Sophus::SE3d T_cam_gt = T_gt_enu_cam.inverse();
  const Sophus::SE3d T_cam_est = T_est_enu_cam.inverse();

  double sum_sq = 0.0;
  std::size_t cnt = 0;
  double nf_sum_sq = 0.0;
  std::size_t nf_cnt = 0;
  if (out_residuals != nullptr) {
    out_residuals->assign(corners_enu.size(), Eigen::Vector2d(NAN, NAN));
  }
  if (out_gt_uvs != nullptr) {
    out_gt_uvs->assign(corners_enu.size(), Eigen::Vector2d(NAN, NAN));
  }

  for (std::size_t i = 0; i < corners_enu.size(); ++i) {
    const Eigen::Vector3d p_gt = T_cam_gt * corners_enu[i];
    const Eigen::Vector3d p_est = T_cam_est * corners_enu[i];
    if (p_gt.z() < 1.15 || p_gt.z() > 40.0 || p_est.z() < 0.3) {
      continue;
    }
    const auto uv_gt = project_rdf_to_pixel(intr, p_gt);
    const auto uv_est = project_rdf_to_pixel(intr, p_est);
    if (!uv_gt.has_value() || !uv_est.has_value()) {
      continue;
    }
    if (out_gt_uvs != nullptr) {
      (*out_gt_uvs)[i] = *uv_gt;
    }
    const Eigen::Vector2d diff = *uv_est - *uv_gt;
    const double d2 = diff.squaredNorm();
    sum_sq += d2;
    ++cnt;
    if (out_residuals != nullptr) {
      (*out_residuals)[i] = diff;
    }
    const double dist_m = p_gt.norm();
    if (p_gt.z() >= 1.5 && dist_m >= 1.5 && dist_m <= 5.0) {
      nf_sum_sq += d2;
      ++nf_cnt;
    }
  }
  if (out_near_field_rms_px != nullptr) {
    *out_near_field_rms_px =
        (nf_cnt > 0u) ? std::sqrt(nf_sum_sq / static_cast<double>(nf_cnt)) : -1.0;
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

// Zero-phase forward-backward first-order exponential low-pass filter on 2D trajectories
std::vector<Eigen::Vector2d> zero_phase_lowpass_2d(
    const std::vector<Eigen::Vector2d>& sig,
    double cutoff_hz,
    double sample_dt_s) {
  if (sig.size() < 2u || cutoff_hz <= 0.0 || sample_dt_s <= 0.0) {
    return sig;
  }
  // Adjust single-pole cutoff by sqrt(sqrt(2)-1) ~= 0.6436 so 2-pass cascade has -3 dB at cutoff_hz
  const double tau = 0.64359425 / (2.0 * std::numbers::pi * cutoff_hz);
  const double alpha = sample_dt_s / (tau + sample_dt_s);

  std::vector<Eigen::Vector2d> fwd(sig.size());
  fwd[0] = sig[0];
  for (std::size_t i = 1; i < sig.size(); ++i) {
    fwd[i] = (1.0 - alpha) * fwd[i - 1] + alpha * sig[i];
  }
  std::vector<Eigen::Vector2d> bwd(sig.size());
  bwd.back() = fwd.back();
  for (std::size_t i = sig.size() - 1; i-- > 0;) {
    bwd[i] = (1.0 - alpha) * bwd[i + 1] + alpha * fwd[i];
  }
  return bwd;
}

bool read_mask_u8(
    const std::string& path,
    std::size_t num_px,
    std::vector<std::uint8_t>& out) {
  std::ifstream ifs(path, std::ios::binary);
  if (!ifs.is_open()) {
    return false;
  }
  out.resize(num_px);
  ifs.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(num_px));
  return ifs.good() || (static_cast<std::size_t>(ifs.gcount()) == num_px);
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
  const auto ray_targets = extract_obstacle_ray_targets_from_manifest(man_j, gate_corners);

  std::vector<GtTimedPose> gt_seq;
  std::unordered_map<int, std::size_t> gt_idx_map;
  for (const auto& gf : gt_j.at("frames")) {
    GtTimedPose g{};
    g.frame_idx = gf.at("frame_idx").get<int>();
    g.t_render_us = gf.value("true_render_t_us", gf.value("true_t_exp_mid_us", 0ULL));
    g.T_enu_cam = parse_se3_xyzw(gf.at("p_enu_cam_m"), gf.at("q_enu_cam_xyzw"));
    if (gf.contains("omega_body_flu_norm_deg_s")) {
      g.omega_deg_s = gf.at("omega_body_flu_norm_deg_s").get<double>();
    } else if (gf.contains("omega_body_flu_rad_s")) {
      const Eigen::Vector3d w_flu(
          gf.at("omega_body_flu_rad_s").at(0).get<double>(),
          gf.at("omega_body_flu_rad_s").at(1).get<double>(),
          gf.at("omega_body_flu_rad_s").at(2).get<double>());
      g.omega_deg_s = w_flu.norm() * (180.0 / std::numbers::pi);
    }
    g.accel_g = std::max(
        gf.value("accel_body_norm_g", 1.0),
        gf.value("peak_interval_accel_g", 0.0));
    g.explicit_contact_impact = gf.value("is_contact_impact", false);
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
    int lookup_mode = 1;
    bool coasted = false;
    double nvenc_ms = 0.0;
    double vk_dec_ms = 0.0;
    double vk_gpu_ms = 0.0;
    std::string mask_bin;
    std::vector<Eigen::Vector2d> corner_res;
    std::vector<Eigen::Vector2d> gt_uvs;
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
    mp.mask_bin = af.value("mask_bin", "");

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

  // Pass 1: Per-frame 3D metric ENU pose errors, screen-space slip, counterfactual split,
  // near-field gate-threading slip (1.5-5.0 m), along-ray depth-ordering accuracy, rate binning,
  // crash resilience, and peripheral rotor FOV envelope.
  std::vector<double> all_slips;
  std::vector<double> near_field_slips;
  std::vector<double> pos_3d_errs_cm;
  std::vector<double> pos_z_errs_cm;

  double sq_all = 0.0, sq_rot = 0.0, sq_trans = 0.0, sq_nf = 0.0;
  std::size_t n_vis = 0;

  double sq_low = 0.0, sq_med = 0.0, sq_high = 0.0, sq_crash = 0.0;
  std::size_t n_low = 0, n_med = 0, n_high = 0, n_crash_vis = 0;

  double sq_pos_3d_cm = 0.0, sq_pos_z_cm = 0.0, sq_att_deg = 0.0;
  std::size_t n_non_crash_pose = 0;
  double sq_pos_low_cm = 0.0, sq_pos_high_cm = 0.0;
  std::size_t n_pos_low = 0, n_pos_high = 0;
  double sq_along_ray_cm = 0.0;
  std::size_t n_along_ray = 0;

  struct HoverSample {
    double t_s = 0.0;
    Eigen::Vector2d mean_err_px = Eigen::Vector2d::Zero();
    double yaw_err_deg = 0.0;
  };
  std::vector<HoverSample> hover_samples;
  bool has_hover_anchor_pos = false;
  Eigen::Vector3d hover_anchor_pos_enu = Eigen::Vector3d::Zero();

  int last_crash_idx = -1;
  std::uint64_t last_crash_t_us = 0;
  bool waiting_post_crash_recovery = false;
  double min_self_occ_pct = 100.0;
  double non_crash_max_slip_px = 0.0;
  const std::uint64_t t0_us = pairs.front().gt.t_render_us;

  // Distinguish physical rigid-contact collisions/shocks from smooth 3.8-10.3G 5" 6S aerodynamic
  // pull-outs/banked turns so sustained high-G aerobatics are never excused from 3D/near-field gates!
  std::vector<bool> is_crash_frame(pairs.size(), false);
  for (std::size_t k = 0; k < pairs.size(); ++k) {
    const double gk = pairs[k].gt.accel_g;
    if (pairs[k].gt.explicit_contact_impact || gk >= 11.5) {
      is_crash_frame[k] = true;
    } else if (gk >= 3.8) {
      const std::size_t km = (k >= 2u) ? (k - 2u) : 0u;
      const std::size_t kp = std::min(pairs.size() - 1u, k + 2u);
      const double jump_before = gk - pairs[km].gt.accel_g;
      const double jump_after = gk - pairs[kp].gt.accel_g;
      if (std::max(jump_before, jump_after) >= 2.6) {
        is_crash_frame[k] = true;
      }
    }
  }

  for (std::size_t k = 0; k < pairs.size(); ++k) {
    auto& mp = pairs[k];
    rep.peak_omega_deg_s = std::max(rep.peak_omega_deg_s, mp.gt.omega_deg_s);
    rep.peak_accel_g = std::max(rep.peak_accel_g, mp.gt.accel_g);

    const bool is_crash = is_crash_frame[k];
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

    // 3D Metric Camera Pose Accuracy (ENU cm & deg)
    const Eigen::Vector3d dp_enu = mp.T_est.translation() - mp.gt.T_enu_cam.translation();
    const double err_3d_cm = dp_enu.norm() * 100.0;
    const double err_z_cm = std::abs(dp_enu.z()) * 100.0;
    const Eigen::Vector3d rot_err_world =
        (mp.T_est.so3() * mp.gt.T_enu_cam.so3().inverse()).log();
    const double err_att_deg = rot_err_world.norm() * (180.0 / std::numbers::pi);
    const double yaw_err_deg = rot_err_world.z() * (180.0 / std::numbers::pi);

    if (!is_crash) {
      sq_pos_3d_cm += err_3d_cm * err_3d_cm;
      sq_pos_z_cm += err_z_cm * err_z_cm;
      sq_att_deg += err_att_deg * err_att_deg;
      ++n_non_crash_pose;
      pos_3d_errs_cm.push_back(err_3d_cm);
      pos_z_errs_cm.push_back(err_z_cm);
      rep.pos_3d_max_cm = std::max(rep.pos_3d_max_cm, err_3d_cm);

      if (mp.gt.omega_deg_s < 100.0) {
        sq_pos_low_cm += err_3d_cm * err_3d_cm;
        ++n_pos_low;
      } else if (mp.gt.omega_deg_s >= 250.0) {
        sq_pos_high_cm += err_3d_cm * err_3d_cm;
        ++n_pos_high;
      }

      // Along-ray depth-ordering accuracy toward visible obstacles & gates
      const Sophus::SE3d T_cam_gt = mp.gt.T_enu_cam.inverse();
      for (const Eigen::Vector3d& q_enu : ray_targets) {
        const Eigen::Vector3d q_cam = T_cam_gt * q_enu;
        const double dist_m = q_cam.norm();
        if (q_cam.z() < 0.8 || dist_m < 1.0 || dist_m > 25.0) {
          continue;
        }
        const Eigen::Vector3d d_ray_enu = (q_enu - mp.gt.T_enu_cam.translation()) / dist_m;
        const double ray_err_cm = std::abs(d_ray_enu.dot(dp_enu)) * 100.0;
        sq_along_ray_cm += ray_err_cm * ray_err_cm;
        ++n_along_ray;
      }
    }

    double nf_slip_px = -1.0;
    const double slip_px = compute_gate_reproj_rms_px(
        intr, gate_corners, mp.gt.T_enu_cam, mp.T_est, &mp.corner_res, &mp.gt_uvs, &nf_slip_px);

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
    fd.coasted_sei = mp.coasted;
    fd.self_occluded_by_airframe = (occ_pct > FlightPerfReport::kMaxStaticPropSweepFovPct);
    fd.self_occlusion_ratio = mp.gt.self_occlusion_ratio;
    fd.pose_lookup_mode = mp.lookup_mode;
    fd.pos_err_3d_cm = err_3d_cm;
    fd.pos_err_z_cm = err_z_cm;
    fd.att_err_deg = err_att_deg;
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
      if (!is_crash) {
        non_crash_max_slip_px = std::max(non_crash_max_slip_px, slip_px);
      }

      if (!is_crash && nf_slip_px >= 0.0) {
        near_field_slips.push_back(nf_slip_px);
        sq_nf += nf_slip_px * nf_slip_px;
      }

      double gt_speed_mps = 0.0;
      if (k > 0u && mp.gt.t_render_us > pairs[k - 1].gt.t_render_us) {
        const double dt_gt_s =
            static_cast<double>(mp.gt.t_render_us - pairs[k - 1].gt.t_render_us) * 1e-6;
        if (dt_gt_s > 1e-4) {
          gt_speed_mps =
              (mp.gt.T_enu_cam.translation() - pairs[k - 1].gt.T_enu_cam.translation()).norm() /
              dt_gt_s;
        }
      }
      if (!is_crash && mp.gt.omega_deg_s < 60.0 && gt_speed_mps < 0.45 && !mp.coasted) {
        if (!has_hover_anchor_pos) {
          hover_anchor_pos_enu = mp.gt.T_enu_cam.translation();
          has_hover_anchor_pos = true;
        }
        if ((mp.gt.T_enu_cam.translation() - hover_anchor_pos_enu).norm() <= 0.65) {
          Eigen::Vector2d mean_e = Eigen::Vector2d::Zero();
          std::size_t ec = 0;
          for (const auto& e : mp.corner_res) {
            if (!std::isnan(e.x())) {
              mean_e += e;
              ++ec;
            }
          }
          if (ec > 0u) {
            hover_samples.push_back({
                static_cast<double>(mp.gt.t_render_us - t0_us) * 1e-6,
                mean_e / static_cast<double>(ec),
                yaw_err_deg,
            });
          }
        }
      }

      if (is_crash) {
        if (!mp.coasted) {
          sq_crash += slip_px * slip_px;
          ++n_crash_vis;
          rep.crash_slip_peak_px = std::max(rep.crash_slip_peak_px, slip_px);
        }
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

      if (waiting_post_crash_recovery && !is_crash && last_crash_idx >= 0 &&
          (slip_px < 3.5 || (err_3d_cm <= 3.0 && err_att_deg <= 0.45))) {
        const double rec_ms =
            static_cast<double>(mp.gt.t_render_us - last_crash_t_us) * 1e-3;
        rep.post_crash_recovery_ms = std::max(rep.post_crash_recovery_ms, rec_ms);
        waiting_post_crash_recovery = false;
      }
    } else if (waiting_post_crash_recovery && !is_crash && last_crash_idx >= 0 &&
               err_3d_cm <= 3.0 && err_att_deg <= 0.45) {
      // Quad came to rest facing away from all virtual gates: verify 3D metric pose recovery!
      const double rec_ms =
          static_cast<double>(mp.gt.t_render_us - last_crash_t_us) * 1e-3;
      rep.post_crash_recovery_ms = std::max(rep.post_crash_recovery_ms, rec_ms);
      waiting_post_crash_recovery = false;
    }
    rep.per_frame.push_back(fd);
  }

  rep.min_self_occlusion_pct = pairs.empty() ? 0.0 : min_self_occ_pct;
  rep.self_occlusion_range_pct =
      std::max(0.0, rep.max_self_occlusion_pct - rep.min_self_occlusion_pct);

  if (waiting_post_crash_recovery && last_crash_t_us > 0) {
    rep.post_crash_recovery_ms =
        static_cast<double>(pairs.back().gt.t_render_us - last_crash_t_us) * 1e-3;
  }

  if (n_non_crash_pose > 0u) {
    rep.pos_3d_rmse_cm = std::sqrt(sq_pos_3d_cm / static_cast<double>(n_non_crash_pose));
    rep.pos_3d_p95_cm = percentile(pos_3d_errs_cm, 0.95);
    rep.pos_z_rmse_cm = std::sqrt(sq_pos_z_cm / static_cast<double>(n_non_crash_pose));
    rep.pos_z_p95_cm = percentile(pos_z_errs_cm, 0.95);
    rep.att_3d_rmse_deg = std::sqrt(sq_att_deg / static_cast<double>(n_non_crash_pose));
  }
  if (n_pos_low > 0u) {
    rep.low_rate_pos_rmse_cm = std::sqrt(sq_pos_low_cm / static_cast<double>(n_pos_low));
  }
  if (n_pos_high > 0u) {
    rep.high_rate_pos_rmse_cm = std::sqrt(sq_pos_high_cm / static_cast<double>(n_pos_high));
  }
  if (n_pos_low >= 5u && n_pos_high >= 5u && rep.low_rate_pos_rmse_cm > 0.05) {
    // Anchor low-rate baseline at the 1.0 cm RTK Fixed carrier-phase noise floor so sub-centimeter
    // (e.g. 0.85 cm vs 0.54 cm) trajectories are not misclassified as lever-arm coupling faults.
    rep.lever_arm_coupling_ratio =
        rep.high_rate_pos_rmse_cm / std::max(1.0, rep.low_rate_pos_rmse_cm);
  } else {
    rep.lever_arm_coupling_ratio = 1.0;
  }
  if (n_along_ray > 0u) {
    rep.along_ray_depth_rmse_cm =
        std::sqrt(sq_along_ray_cm / static_cast<double>(n_along_ray));
  }

  if (n_vis > 0u) {
    rep.overall_slip_rms_px = std::sqrt(sq_all / static_cast<double>(n_vis));
    rep.overall_slip_p95_px = percentile(all_slips, 0.95);
    rep.rotation_only_rms_px = std::sqrt(sq_rot / static_cast<double>(n_vis));
    rep.translation_only_rms_px = std::sqrt(sq_trans / static_cast<double>(n_vis));
  }
  rep.near_field_gate_frames = near_field_slips.size();
  if (!near_field_slips.empty()) {
    rep.near_field_slip_rms_px =
        std::sqrt(sq_nf / static_cast<double>(near_field_slips.size()));
    rep.near_field_slip_p95_px = percentile(near_field_slips, 0.95);
  }
  if (n_low > 0u) rep.low_rate_slip_rms_px = std::sqrt(sq_low / static_cast<double>(n_low));
  if (n_med > 0u) rep.medium_rate_slip_rms_px = std::sqrt(sq_med / static_cast<double>(n_med));
  if (n_high > 0u) rep.high_rate_slip_rms_px = std::sqrt(sq_high / static_cast<double>(n_high));
  if (n_crash_vis > 0u) {
    rep.crash_slip_rms_px = std::sqrt(sq_crash / static_cast<double>(n_crash_vis));
  }

  // Stationary / Hover Drift Evaluation (and 60-Second Pad/Hover Drift when span >= 55 s)
  if (hover_samples.size() >= 24u) {
    const double t_start = hover_samples.front().t_s;
    const double t_end = hover_samples.back().t_s;
    const double span_s = t_end - t_start;
    if (span_s >= 0.8) {
      rep.hover_eval_span_s = span_s;
      const double win_s = std::min(1.0, 0.25 * span_s);
      Eigen::Vector2d e0 = Eigen::Vector2d::Zero(), e1 = Eigen::Vector2d::Zero();
      double y0 = 0.0, y1 = 0.0;
      std::size_t c0 = 0, c1 = 0;
      const double target_end_t = (span_s >= 60.0) ? (t_start + 60.0) : t_end;
      for (const auto& hs : hover_samples) {
        if (hs.t_s <= t_start + win_s) {
          e0 += hs.mean_err_px;
          y0 += hs.yaw_err_deg;
          ++c0;
        }
        if (hs.t_s >= target_end_t - win_s && hs.t_s <= target_end_t + 0.05) {
          e1 += hs.mean_err_px;
          y1 += hs.yaw_err_deg;
          ++c1;
        }
      }
      if (c0 > 0u && c1 > 0u) {
        e0 /= static_cast<double>(c0);
        e1 /= static_cast<double>(c1);
        y0 /= static_cast<double>(c0);
        y1 /= static_cast<double>(c1);
        rep.hover_centroid_drift_px = (e1 - e0).norm();
        rep.hover_yaw_creep_deg = std::abs(y1 - y0);
        if (span_s >= 55.0) {
          rep.has_60s_drift_eval = true;
          const double scale_60 = 60.0 / std::min(60.0, span_s);
          rep.stationary_60s_drift_px = rep.hover_centroid_drift_px * scale_60;
          rep.stationary_60s_yaw_creep_deg = rep.hover_yaw_creep_deg * scale_60;
        }
      }
    }
  }

  // Pass 2: Second-difference high-frequency gate shake, Policy-beta coast-to-recovery snap,
  // and 0.5-15 Hz mid-band gate swim / breathing.
  for (std::size_t k = 1; k < pairs.size(); ++k) {
    const bool crash_during_coast =
        is_crash_frame[k] || is_crash_frame[k - 1] ||
        (k >= 2u && pairs[k - 2].coasted && is_crash_frame[k - 2]);
    if (pairs[k - 1].coasted && !pairs[k].coasted && !crash_during_coast) {
      double snap_sq = 0.0;
      std::size_t sc = 0;
      for (std::size_t c = 0; c < gate_corners.size(); ++c) {
        const Eigen::Vector2d& ep = pairs[k - 1].corner_res[c];
        const Eigen::Vector2d& ec = pairs[k].corner_res[c];
        if (!std::isnan(ep.x()) && !std::isnan(ec.x())) {
          snap_sq += (ec - ep).squaredNorm();
          ++sc;
        }
      }
      if (sc > 0u) {
        ++rep.coast_recovery_events;
        const double snap_rms = std::sqrt(snap_sq / static_cast<double>(sc));
        rep.coast_to_recovery_peak_snap_px =
            std::max(rep.coast_to_recovery_peak_snap_px, snap_rms);
      }
    }
  }

  double sq_jit_all = 0.0, sq_jit_hover = 0.0;
  std::size_t n_jit_all = 0, n_jit_hover = 0;
  for (std::size_t k = 2; k < pairs.size(); ++k) {
    if (is_crash_frame[k] || is_crash_frame[k - 1] || is_crash_frame[k - 2]) {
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

  // Mid-band (0.5 - 15.0 Hz) zero-phase band-passed corner swim across contiguous non-crash runs
  const double nominal_dt_s =
      (pairs.size() >= 2u && rep.flight_duration_s > 0.0)
          ? (rep.flight_duration_s / static_cast<double>(pairs.size() - 1u))
          : (1.0 / 120.0);
  std::vector<double> frame_swim_sq_sum(pairs.size(), 0.0);
  std::vector<std::size_t> frame_swim_cnt(pairs.size(), 0u);

  for (std::size_t c = 0; c < gate_corners.size(); ++c) {
    std::size_t run_start = 0;
    while (run_start < pairs.size()) {
      while (run_start < pairs.size() &&
             (is_crash_frame[run_start] ||
              std::isnan(pairs[run_start].corner_res[c].x()))) {
        ++run_start;
      }
      std::size_t run_end = run_start;
      std::vector<Eigen::Vector2d> seg;
      while (run_end < pairs.size() &&
             !is_crash_frame[run_end] &&
             !std::isnan(pairs[run_end].corner_res[c].x())) {
        seg.push_back(pairs[run_end].corner_res[c]);
        ++run_end;
      }
      if (seg.size() >= 18u) {
        const auto lp15 = zero_phase_lowpass_2d(seg, 15.0, nominal_dt_s);
        const auto lp05 = zero_phase_lowpass_2d(seg, 0.5, nominal_dt_s);
        for (std::size_t i = 0; i < seg.size(); ++i) {
          const Eigen::Vector2d swim = lp15[i] - lp05[i];
          frame_swim_sq_sum[run_start + i] += swim.squaredNorm();
          ++frame_swim_cnt[run_start + i];
        }
      }
      run_start = run_end + 1u;
    }
  }

  std::vector<double> frame_swims;
  double sq_swim_all = 0.0;
  for (std::size_t k = 0; k < pairs.size(); ++k) {
    if (frame_swim_cnt[k] > 0u) {
      const double sw =
          std::sqrt(frame_swim_sq_sum[k] / static_cast<double>(frame_swim_cnt[k]));
      rep.per_frame[k].mid_band_swim_px = sw;
      frame_swims.push_back(sw);
      sq_swim_all += sw * sw;
    }
  }
  if (!frame_swims.empty()) {
    rep.mid_band_swim_rms_px = std::sqrt(sq_swim_all / static_cast<double>(frame_swims.size()));
    rep.mid_band_swim_p95_px = percentile(frame_swims, 0.95);
  }

  // Pass 3: Cross-Correlated Effective Pipeline Lag Sweep tau in [-50 ms, +50 ms] (step 0.25 ms)
  // Evaluate tau = 0.0 ms first as the tie-breaking baseline so flat/constant-error runs never
  // rail to -50.00 ms!
  auto eval_lag_rms = [&](double tau_us, double* out_rms) -> bool {
    double sq_tau = 0.0;
    std::size_t n_tau = 0;
    for (const auto& mp : pairs) {
      if (mp.gt.omega_deg_s < 15.0) {
        continue;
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
    if (n_tau < 8u) {
      return false;
    }
    *out_rms = std::sqrt(sq_tau / static_cast<double>(n_tau));
    return true;
  };

  double best_tau_us = 0.0;
  double best_tau_rms = rep.overall_slip_rms_px;
  double zero_tau_rms = rep.overall_slip_rms_px;
  const bool has_zero_tau = eval_lag_rms(0.0, &zero_tau_rms);
  if (has_zero_tau) {
    best_tau_rms = zero_tau_rms;
  }
  for (int step = -200; step <= 200; ++step) {
    if (step == 0) continue;
    const double tau_us = static_cast<double>(step) * 250.0;
    double rms_tau = 0.0;
    if (eval_lag_rms(tau_us, &rms_tau)) {
      if ((!has_zero_tau && best_tau_us == 0.0 && step == -200) ||
          (rms_tau + 1e-6 < best_tau_rms) ||
          (std::abs(rms_tau - best_tau_rms) <= 1e-6 && std::abs(tau_us) < std::abs(best_tau_us))) {
        best_tau_rms = rms_tau;
        best_tau_us = tau_us;
      }
    }
  }
  rep.effective_pipeline_lag_ms = best_tau_us * 1e-3;
  rep.lag_compensated_slip_rms_px = best_tau_rms;
  rep.timing_lag_attributed_px = std::max(0.0, rep.overall_slip_rms_px - best_tau_rms);

  // Pass 4A: Optional Full Silhouette Mask Tree-Occlusion IoU (Mean, P05, Min)
  const bool gt_has_depth =
      !gt_j.at("frames").empty() &&
      std::any_of(gt_j.at("frames").begin(), gt_j.at("frames").end(), [](const nlohmann::json& jf) {
        return !jf.value("depth_bin", "").empty() || !jf.value("depth_gt_bin", "").empty();
      });
  if (gt_has_depth) {
    try {
      std::string mask_err;
      const auto mask_grade =
          SitlAcroGrader::evaluate_sitl_run(gt_blackbox_dir, bridge_blackbox_dir, &mask_err);
      if (mask_grade.valid && mask_grade.tree_occluded_frames > 0u) {
        rep.has_mask_occlusion_grade = true;
        rep.mean_tree_occlusion_iou = mask_grade.mean_tree_occlusion_iou;
        rep.p05_tree_occlusion_iou = mask_grade.p05_tree_occlusion_iou;
        rep.min_tree_occlusion_iou = mask_grade.min_tree_occlusion_iou;
      }
    } catch (...) {
    }
  }

  // Pass 4B: Occlusion & Gate-Edge Temporal Shimmer Audit on quasi-stationary hover frames
  // Evaluates % of silhouette boundary pixels exhibiting spurious AB-A state/feather reversals
  // across consecutive stationary/hover frames (where GT corner motion <= 0.45 px/frame).
  const std::size_t num_px = static_cast<std::size_t>(intr.width) * intr.height;
  std::size_t total_boundary_px = 0;
  std::size_t total_shimmer_px = 0;
  std::size_t shimmer_triplets = 0;
  std::vector<std::uint8_t> m0, m1, m2;

  for (std::size_t k = 2; k < pairs.size(); ++k) {
    if (pairs[k - 2].mask_bin.empty() || pairs[k - 1].mask_bin.empty() ||
        pairs[k].mask_bin.empty() || pairs[k - 2].coasted || pairs[k - 1].coasted ||
        pairs[k].coasted) {
      continue;
    }
    if (pairs[k].gt.accel_g >= 3.8 || pairs[k].gt.omega_deg_s >= 25.0 ||
        pairs[k - 1].gt.omega_deg_s >= 25.0) {
      continue;
    }
    // Check true GT image-plane motion so physical camera translation is not miscounted as shimmer
    double gt_motion_sq = 0.0;
    std::size_t mc = 0;
    for (std::size_t c = 0; c < gate_corners.size(); ++c) {
      const Eigen::Vector2d& u0 = pairs[k - 2].gt_uvs[c];
      const Eigen::Vector2d& u1 = pairs[k - 1].gt_uvs[c];
      const Eigen::Vector2d& u2 = pairs[k].gt_uvs[c];
      if (!std::isnan(u0.x()) && !std::isnan(u1.x()) && !std::isnan(u2.x())) {
        gt_motion_sq += 0.5 * ((u1 - u0).squaredNorm() + (u2 - u1).squaredNorm());
        ++mc;
      }
    }
    if (mc == 0u || std::sqrt(gt_motion_sq / static_cast<double>(mc)) > 0.25) {
      continue;
    }

    if (!read_mask_u8(bridge_blackbox_dir + "/" + pairs[k - 2].mask_bin, num_px, m0) ||
        !read_mask_u8(bridge_blackbox_dir + "/" + pairs[k - 1].mask_bin, num_px, m1) ||
        !read_mask_u8(bridge_blackbox_dir + "/" + pairs[k].mask_bin, num_px, m2)) {
      continue;
    }

    const bool is_binary_01_mask =
        (*std::max_element(m1.begin(), m1.end()) <= 1u);
    auto fg_on = [is_binary_01_mask](std::uint8_t v) noexcept {
      return is_binary_01_mask ? (v != 0u) : (v >= 24u);
    };

    const int w = static_cast<int>(intr.width);
    const int h = static_cast<int>(intr.height);
    std::size_t frame_boundary = 0;
    std::size_t frame_shimmer = 0;
    for (int y = 2; y < h - 2; ++y) {
      const std::size_t row = static_cast<std::size_t>(y) * intr.width;
      for (int x = 2; x < w - 2; ++x) {
        const std::size_t idx = row + static_cast<std::size_t>(x);
        const bool b1 = fg_on(m1[idx]);
        const bool is_edge =
            (b1 != fg_on(m1[idx - 1])) || (b1 != fg_on(m1[idx + 1])) ||
            (b1 != fg_on(m1[idx - intr.width])) || (b1 != fg_on(m1[idx + intr.width])) ||
            (b1 != fg_on(m1[idx - 2])) || (b1 != fg_on(m1[idx + 2])) ||
            (b1 != fg_on(m1[idx - 2u * intr.width])) ||
            (b1 != fg_on(m1[idx + 2u * intr.width]));
        if (!is_edge) {
          continue;
        }
        ++frame_boundary;
        if (is_binary_01_mask) {
          const bool b0 = (m0[idx] != 0u);
          const bool b2 = (m2[idx] != 0u);
          if ((b0 == b2) && (b1 != b0)) {
            ++frame_shimmer;
          }
        } else {
          // True 8-bit composited contrast AB-A shimmer check (hysteresis >= 28 RGB counts, ~11% full-scale)
          const int d01 = static_cast<int>(m1[idx]) - static_cast<int>(m0[idx]);
          const int d12 = static_cast<int>(m2[idx]) - static_cast<int>(m1[idx]);
          if ((std::abs(d01) >= 28) && (std::abs(d12) >= 28) && ((d01 * d12) < 0)) {
            ++frame_shimmer;
          }
        }
      }
    }
    if (frame_boundary >= 100u) {
      total_boundary_px += frame_boundary;
      total_shimmer_px += frame_shimmer;
      ++shimmer_triplets;
    }
  }
  if (shimmer_triplets > 0u && total_boundary_px > 0u) {
    rep.has_shimmer_eval = true;
    rep.boundary_shimmer_pct =
        100.0 * static_cast<double>(total_shimmer_px) / static_cast<double>(total_boundary_px);
  }

  // Pass 5: Automatic Weakness Detection & Root-Cause Ranking Across All 5 Categories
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
         std::max(1.5, rep.timing_lag_attributed_px),
         buf,
         "Align camera exposure timestamp with Omniverse Hydra double-buffer depth and run post-ritual online visual-inertial clock-offset lock."});
  }
  if (rep.overall_high_freq_jitter_rms_px > 0.35 ||
      rep.hover_cruise_jitter_rms_px > 0.20 ||
      rep.exact_cubic_spline_pct < 98.0) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "High-frequency gate shake = %.3f px RMS (hover=%.3f px [target <=0.20], exact_spline=%.1f%%, twist_fallback=%zu frames).",
        rep.overall_high_freq_jitter_rms_px,
        rep.hover_cruise_jitter_rms_px,
        rep.exact_cubic_spline_pct,
        rep.twist_fallback_frames);
    rep.findings.push_back(
        {"HIGH",
         "GateJitter",
         std::max(rep.overall_high_freq_jitter_rms_px, rep.hover_cruise_jitter_rms_px) * 3.0,
         buf,
         "Eliminate 1 ms delayed-EKF spline knot steps via continuous C^1 error-state innovation smoothing and keep 1 kHz IMU tail ahead of t_exp_mid_us."});
  }
  if (rep.mid_band_swim_rms_px > 1.25 || rep.mid_band_swim_p95_px > 2.00) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Mid-band (0.5-15 Hz) gate swim/breathing = %.3f px RMS (P95=%.3f px; target <= 1.25 / 2.00 px).",
        rep.mid_band_swim_rms_px, rep.mid_band_swim_p95_px);
    rep.findings.push_back(
        {"HIGH",
         "MidBandSwim",
         rep.mid_band_swim_rms_px,
         buf,
         "Compensate Euler angular-acceleration lever arm (alpha x p_body_cam), camera velocity tangents, and isolate camera-IMU gyro bias from FC EKF phase lag."});
  }
  if (rep.pos_3d_rmse_cm > 2.50 || rep.pos_3d_p95_cm > 4.00 ||
      rep.pos_z_rmse_cm > 2.00 || rep.pos_z_p95_cm > 3.50 ||
      rep.att_3d_rmse_deg > 0.25 ||
      rep.translation_only_rms_px > 0.75 || rep.along_ray_depth_rmse_cm > 3.00) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "3D ENU pose RMSE = %.2f cm (P95=%.2f), Z = %.2f cm (P95=%.2f), att = %.3f deg, along-ray = %.2f cm, trans-only = %.3f px.",
        rep.pos_3d_rmse_cm, rep.pos_3d_p95_cm, rep.pos_z_rmse_cm, rep.pos_z_p95_cm,
        rep.att_3d_rmse_deg, rep.along_ray_depth_rmse_cm, rep.translation_only_rms_px);
    rep.findings.push_back(
        {"HIGH",
         "Position3D",
         std::max({rep.translation_only_rms_px, rep.pos_3d_rmse_cm * 0.5, rep.att_3d_rmse_deg * 6.0}),
         buf,
         "Suppress barometer height drift under RTK/VIO (EKF2_HGT_REF=1), gate canopy NLOS multipath via Mahalanobis chi^2 + VIO aiding, and remove GNSS antenna lever arm."});
  }
  if (rep.near_field_gate_frames > 0u &&
      (rep.near_field_slip_rms_px >= 2.50 || rep.near_field_slip_p95_px >= 4.00)) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Near-field gate-threading slip (1.5-5.0 m) = %.3f px RMS (P95=%.3f px across %zu frames; target < 2.50 / 4.00 px).",
        rep.near_field_slip_rms_px, rep.near_field_slip_p95_px, rep.near_field_gate_frames);
    rep.findings.push_back(
        {"HIGH",
         "NearFieldParallax",
         rep.near_field_slip_rms_px,
         buf,
         "Tighten < 2.5 cm 3D ENU position tracking and camera lever-arm velocity/acceleration propagation during close gate passes."});
  }
  if (rep.high_rate_pos_rmse_cm > 3.0 ||
      (rep.high_rate_pos_rmse_cm > 0.75 && rep.lever_arm_coupling_ratio >= 1.50)) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "High-rate (>=250 deg/s) position coupling = %.2f cm (ratio = %.2fx vs <100 deg/s %.2f cm; target <= 3.0 cm & < 1.5x).",
        rep.high_rate_pos_rmse_cm, rep.lever_arm_coupling_ratio, rep.low_rate_pos_rmse_cm);
    rep.findings.push_back(
        {"MEDIUM",
         "LeverArmCoupling",
         rep.high_rate_pos_rmse_cm * 0.6,
         buf,
         "Subtract both centripetal omega x (omega x r) and Euler tangential alpha x r lever-arm accelerations and propagate v_cam = v_body + omega x r."});
  }
  if (rep.coast_recovery_events > 0u && rep.coast_to_recovery_peak_snap_px >= 2.50) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Policy-beta coast-to-recovery inter-frame snap = %.3f px peak across %zu RF recovery event(s) (target < 2.50 px).",
        rep.coast_to_recovery_peak_snap_px, rep.coast_recovery_events);
    rep.findings.push_back(
        {"HIGH",
         "CoastRecoverySnap",
         rep.coast_to_recovery_peak_snap_px,
         buf,
         "Propagate causal rigid-body linear velocity + camera lever-arm kinematics alongside local RDF SO(3) twist inside PolicyBetaCoaster."});
  }
  if (rep.has_60s_drift_eval &&
      (rep.stationary_60s_drift_px > 0.25 || rep.stationary_60s_yaw_creep_deg > 0.04)) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "60-second stationary/hover drift = %.3f px (yaw creep = %.4f deg; target <= 0.25 px / <= 0.04 deg).",
        rep.stationary_60s_drift_px, rep.stationary_60s_yaw_creep_deg);
    rep.findings.push_back(
        {"MEDIUM",
         "StationaryDrift",
         rep.stationary_60s_drift_px * 4.0,
         buf,
         "Gate camera-IMU gyro bias observer strictly on low-rate consistent innovations so FC attitude noise cannot induce yaw creep."});
  }
  if (rep.crash_impulse_frames > 0u &&
      (rep.crash_slip_peak_px >= 5.0 || rep.post_crash_recovery_ms > 25.0)) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Crash/contact impulse (>3.8G) caused %.2f px peak slip (%.2f px RMS, %.1f ms recovery; target < 5.0 px & <= 25 ms).",
        rep.crash_slip_peak_px, rep.crash_slip_rms_px, rep.post_crash_recovery_ms);
    rep.findings.push_back(
        {"MEDIUM",
         "CrashImpulse",
         rep.crash_slip_rms_px,
         buf,
         "Integrate 1 kHz camera-IMU specific force (accel_mps2) + trapezoidal SO(3) midpoint gyro across EKF latency tail."});
  }
  if (rep.has_mask_occlusion_grade &&
      (rep.mean_tree_occlusion_iou < 0.95 || rep.p05_tree_occlusion_iou < 0.90)) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Tree occlusion mask IoU: mean=%.4f (target >=0.95), P05=%.4f (target >=0.90), min=%.4f.",
        rep.mean_tree_occlusion_iou, rep.p05_tree_occlusion_iou, rep.min_tree_occlusion_iou);
    rep.findings.push_back(
        {"HIGH",
         "Occlusion",
         std::max(0.5, (0.95 - rep.mean_tree_occlusion_iou) * 50.0),
         buf,
         "Tighten static .glb Hausdorff tolerance and < 2.5 cm 3D translation / along-ray depth accuracy near tree trunks."});
  }
  if (rep.has_shimmer_eval && rep.boundary_shimmer_pct >= 0.50) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Occlusion/gate-edge temporal shimmer = %.3f%% of boundary pixels toggling spuriously in hover (target < 0.50%%).",
        rep.boundary_shimmer_pct);
    rep.findings.push_back(
        {"MEDIUM",
         "BoundaryShimmer",
         rep.boundary_shimmer_pct * 2.0,
         buf,
         "Replace hard depth-discontinuity step in fullscreen_ray_lut.frag with smoothstep Euclidean depth ramp + multi-tap sub-pixel edge filtering."});
  }

  std::sort(rep.findings.begin(), rep.findings.end(),
            [](const FlightWeaknessFinding& a, const FlightWeaknessFinding& b) {
              return a.impact_px > b.impact_px;
            });

  rep.passes_phase2_stability_gates =
      (rep.self_occluded_frames == 0u) &&
      (rep.self_occlusion_range_pct <= 0.05) &&
      (std::abs(rep.effective_pipeline_lag_ms) <= 1.0) &&
      (rep.hover_cruise_jitter_rms_px <= 0.20) &&
      (rep.overall_high_freq_jitter_rms_px <= 0.35) &&
      (rep.mid_band_swim_rms_px <= 1.25) &&
      (rep.mid_band_swim_p95_px <= 2.00) &&
      (rep.exact_cubic_spline_pct >= 98.0) &&
      (rep.pos_3d_rmse_cm <= 2.50) &&
      (rep.pos_3d_p95_cm <= 4.00) &&
      (rep.pos_z_rmse_cm <= 2.00) &&
      (rep.pos_z_p95_cm <= 3.50) &&
      (rep.att_3d_rmse_deg <= 0.25) &&
      (rep.translation_only_rms_px <= 0.75) &&
      (rep.along_ray_depth_rmse_cm <= 3.00) &&
      (rep.near_field_gate_frames == 0u ||
       (rep.near_field_slip_rms_px < 2.50 && rep.near_field_slip_p95_px < 4.00)) &&
      (rep.high_rate_pos_rmse_cm <= 3.00) &&
      (rep.high_rate_pos_rmse_cm <= 0.75 || rep.lever_arm_coupling_ratio < 1.50) &&
      (rep.coast_recovery_events == 0u || rep.coast_to_recovery_peak_snap_px < 2.50) &&
      (!rep.has_60s_drift_eval ||
       (rep.stationary_60s_drift_px <= 0.25 && rep.stationary_60s_yaw_creep_deg <= 0.04)) &&
      (rep.overall_slip_rms_px < 3.00) &&
      (rep.overall_slip_p95_px < 4.00) &&
      (non_crash_max_slip_px < 8.00) &&
      (n_high == 0u || rep.high_rate_slip_rms_px < 3.00) &&
      (rep.crash_impulse_frames == 0u ||
       (rep.crash_slip_peak_px < 5.00 && rep.post_crash_recovery_ms <= 25.0)) &&
      (!rep.has_mask_occlusion_grade ||
       (rep.mean_tree_occlusion_iou >= 0.95 && rep.p05_tree_occlusion_iou >= 0.90)) &&
      (!rep.has_shimmer_eval || rep.boundary_shimmer_pct < 0.50);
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

  // 1A. Temporal Gate Stability
  j["hover_cruise_jitter_rms_px"] = r.hover_cruise_jitter_rms_px;
  j["overall_high_freq_jitter_rms_px"] = r.overall_high_freq_jitter_rms_px;
  j["mid_band_swim_rms_px"] = r.mid_band_swim_rms_px;
  j["mid_band_swim_p95_px"] = r.mid_band_swim_p95_px;
  j["hover_eval_span_s"] = r.hover_eval_span_s;
  j["has_60s_drift_eval"] = r.has_60s_drift_eval;
  j["hover_centroid_drift_px"] = r.hover_centroid_drift_px;
  j["hover_yaw_creep_deg"] = r.hover_yaw_creep_deg;
  j["stationary_60s_drift_px"] = r.stationary_60s_drift_px;
  j["stationary_60s_yaw_creep_deg"] = r.stationary_60s_yaw_creep_deg;
  j["exact_cubic_spline_pct"] = r.exact_cubic_spline_pct;
  j["twist_fallback_frames"] = r.twist_fallback_frames;
  j["coasted_sei_frames"] = r.coasted_sei_frames;
  j["coast_recovery_events"] = r.coast_recovery_events;
  j["coast_to_recovery_peak_snap_px"] = r.coast_to_recovery_peak_snap_px;
  j["has_shimmer_eval"] = r.has_shimmer_eval;
  j["boundary_shimmer_pct"] = r.boundary_shimmer_pct;

  // 1B. 3D Positional & Kinematic Accuracy
  j["pos_3d_rmse_cm"] = r.pos_3d_rmse_cm;
  j["pos_3d_p95_cm"] = r.pos_3d_p95_cm;
  j["pos_3d_max_cm"] = r.pos_3d_max_cm;
  j["pos_z_rmse_cm"] = r.pos_z_rmse_cm;
  j["pos_z_p95_cm"] = r.pos_z_p95_cm;
  j["att_3d_rmse_deg"] = r.att_3d_rmse_deg;
  j["near_field_gate_frames"] = r.near_field_gate_frames;
  j["near_field_slip_rms_px"] = r.near_field_slip_rms_px;
  j["near_field_slip_p95_px"] = r.near_field_slip_p95_px;
  j["low_rate_pos_rmse_cm"] = r.low_rate_pos_rmse_cm;
  j["high_rate_pos_rmse_cm"] = r.high_rate_pos_rmse_cm;
  j["lever_arm_coupling_ratio"] = r.lever_arm_coupling_ratio;
  j["along_ray_depth_rmse_cm"] = r.along_ray_depth_rmse_cm;

  // 1C. Dynamic Registration, Counterfactual Lag, Crash & Occlusion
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
  j["p05_tree_occlusion_iou"] = r.p05_tree_occlusion_iou;
  j["min_tree_occlusion_iou"] = r.min_tree_occlusion_iou;
  j["mean_nvenc_ms"] = r.mean_nvenc_ms;
  j["mean_vk_decode_ms"] = r.mean_vk_decode_ms;
  j["mean_vulkan_gpu_ms"] = r.mean_vulkan_gpu_ms;
  j["p99_pipeline_compute_ms"] = r.p99_pipeline_compute_ms;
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
      "  1A. Gate Stability (>15 Hz Shake) : %.3f px RMS overall (<=0.35) | %.3f px hover (<=0.20 px)\n"
      "      Mid-Band Gate Swim (0.5-15Hz) : %.3f px RMS (<=1.25) | P95=%.3f px (<=2.00 px)\n"
      "      Pose Spline & Policy-b Coast  : %.1f%% ExactCubicSpline | %zu Fallback | %zu Coasted (snap=%.3f px)\n"
      "  1B. 3D Camera ENU & Ground-Lock Z : 3D=%.2f cm RMSE (P95=%.2f cm) | Z=%.2f cm RMSE (P95=%.2f cm)\n"
      "      Near-Field (1.5-5m) & Ray Z   : Near=%.3f px RMS (P95=%.3f, n=%zu) | Along-Ray=%.2f cm RMS\n"
      "      High-Rate Lever-Arm Coupling  : %.2f cm @ >=250 deg/s vs %.2f cm @ <100 deg/s (ratio=%.2fx)\n"
      "  1C. Dynamic Registration Accuracy : %.3f px RMS | P95=%.3f px | Max=%.3f px (target < 3.00 px)\n"
      "      Rate-Binned Slip (<100/250/+) : %.3f px | %.3f px | %.3f px (3D att=%.3f deg RMS)\n"
      "      Counterfactual Attribution    : Eff. Lag = %+.2f ms (%.3f px; lag-comp RMS=%.3f px)\n"
      "      Rot-Only vs Trans-Only Slip   : Rotation=%.3f px | Translation=%.3f px (<=0.75 px)\n"
      "      Crash / Hard-Impact (>3.8G)   : %zu frames | RMS=%.3f px | Peak=%.3f px | Recovery=%.1f ms\n",
      r.analyzed_frames, r.flight_duration_s, r.peak_omega_deg_s, r.peak_accel_g,
      r.overall_high_freq_jitter_rms_px, r.hover_cruise_jitter_rms_px,
      r.mid_band_swim_rms_px, r.mid_band_swim_p95_px,
      r.exact_cubic_spline_pct, r.twist_fallback_frames, r.coasted_sei_frames,
      r.coast_to_recovery_peak_snap_px,
      r.pos_3d_rmse_cm, r.pos_3d_p95_cm, r.pos_z_rmse_cm, r.pos_z_p95_cm,
      r.near_field_slip_rms_px, r.near_field_slip_p95_px, r.near_field_gate_frames,
      r.along_ray_depth_rmse_cm,
      r.high_rate_pos_rmse_cm, r.low_rate_pos_rmse_cm, r.lever_arm_coupling_ratio,
      r.overall_slip_rms_px, r.overall_slip_p95_px, r.overall_slip_max_px,
      r.low_rate_slip_rms_px, r.medium_rate_slip_rms_px, r.high_rate_slip_rms_px,
      r.att_3d_rmse_deg,
      r.effective_pipeline_lag_ms, r.timing_lag_attributed_px, r.lag_compensated_slip_rms_px,
      r.rotation_only_rms_px, r.translation_only_rms_px,
      r.crash_impulse_frames, r.crash_slip_rms_px, r.crash_slip_peak_px, r.post_crash_recovery_ms);
  if (r.has_60s_drift_eval) {
    std::printf(
        "      60s Stationary/Hover Drift    : %.3f px (<=0.25 px) | yaw_creep=%.4f deg (<=0.04 deg)\n",
        r.stationary_60s_drift_px, r.stationary_60s_yaw_creep_deg);
  } else if (r.hover_eval_span_s > 0.0) {
    std::printf(
        "      Hover Span Drift (%.1f s)      : %.3f px | yaw_creep=%.4f deg\n",
        r.hover_eval_span_s, r.hover_centroid_drift_px, r.hover_yaw_creep_deg);
  }
  if (r.has_mask_occlusion_grade) {
    std::printf(
        "      World-Mesh Occlusion IoU      : mean=%.4f (>=0.95) | P05=%.4f (>=0.90) | min=%.4f\n",
        r.mean_tree_occlusion_iou, r.p05_tree_occlusion_iou, r.min_tree_occlusion_iou);
  }
  if (r.has_shimmer_eval) {
    std::printf(
        "      Silhouette Boundary Shimmer   : %.3f%% toggling boundary px (target < 0.50%%)\n",
        r.boundary_shimmer_pct);
  }
  if (r.max_self_occlusion_pct > 0.0) {
    std::printf(
        "      Peripheral Prop Sweep Envelope: %.2f%% FOV (frame-to-frame delta=%.4f%%; ceiling <= %.1f%%)\n",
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
