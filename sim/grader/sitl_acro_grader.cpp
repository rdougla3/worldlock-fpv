#include "sitl_acro_grader.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <unordered_map>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <sophus/se3.hpp>

#include "kannala_brandt.hpp"

namespace ar_fpv {

namespace {

struct GateQuadTri {
  Eigen::Vector3d v0;
  Eigen::Vector3d v1;
  Eigen::Vector3d v2;
};

void append_gate_geometry(
    const nlohmann::json& gate_j,
    std::vector<GateQuadTri>& out_tris,
    std::vector<Eigen::Vector3d>& out_landmarks) {
  const double x = gate_j.at("x_enu_m").get<double>();
  const double yc = gate_j.at("y_enu_m").get<double>();
  const double zc = gate_j.at("z_enu_m").get<double>();
  const double hw = gate_j.at("half_width_m").get<double>();
  const double hh = gate_j.at("half_height_m").get<double>();
  const double bt = gate_j.at("bar_thickness_m").get<double>();

  auto add_quad_yz = [&](double y0, double z0, double y1, double z1) {
    const Eigen::Vector3d p00(x, y0, z0);
    const Eigen::Vector3d p10(x, y1, z0);
    const Eigen::Vector3d p11(x, y1, z1);
    const Eigen::Vector3d p01(x, y0, z1);
    out_tris.push_back({p00, p10, p11});
    out_tris.push_back({p00, p11, p01});
  };

  const double yl = yc - hw;
  const double yr = yc + hw;
  const double zb = zc - hh;
  const double zt = zc + hh;
  add_quad_yz(yl, zb, yl + bt, zt);
  add_quad_yz(yr - bt, zb, yr, zt);
  add_quad_yz(yl, zt - bt, yr, zt);
  add_quad_yz(yl, zb, yr, zb + bt);

  // 8 outer & inner gate corners for sub-pixel landmark registration slip evaluation
  out_landmarks.emplace_back(x, yl, zb);
  out_landmarks.emplace_back(x, yr, zb);
  out_landmarks.emplace_back(x, yr, zt);
  out_landmarks.emplace_back(x, yl, zt);
  out_landmarks.emplace_back(x, yl + bt, zb + bt);
  out_landmarks.emplace_back(x, yr - bt, zb + bt);
  out_landmarks.emplace_back(x, yr - bt, zt - bt);
  out_landmarks.emplace_back(x, yl + bt, zt - bt);
}

// Ray-triangle intersection from origin (0,0,0) along unit ray `dir_rdf` (Moller-Trumbore).
// Returns Euclidean ray distance r > 0 if hit, else -1.0.
double intersect_ray_tri_origin(
    const Eigen::Vector3d& dir_rdf,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c) noexcept {
  constexpr double kEps = 1e-8;
  const Eigen::Vector3d e1 = b - a;
  const Eigen::Vector3d e2 = c - a;
  const Eigen::Vector3d h = dir_rdf.cross(e2);
  const double det = e1.dot(h);
  if (std::abs(det) < kEps) {
    return -1.0;
  }
  const double inv_det = 1.0 / det;
  // s = origin - a = -a
  const Eigen::Vector3d s = -a;
  const double u = inv_det * s.dot(h);
  if (u < 0.0 || u > 1.0) {
    return -1.0;
  }
  const Eigen::Vector3d q = s.cross(e1);
  const double v = inv_det * dir_rdf.dot(q);
  if (v < 0.0 || (u + v) > 1.0) {
    return -1.0;
  }
  const double r = inv_det * e2.dot(q);
  return (r > 0.08) ? r : -1.0;
}

template <typename T>
bool read_binary_vec(const std::string& path, std::size_t count, std::vector<T>& out) {
  std::ifstream ifs(path, std::ios::binary);
  if (!ifs.is_open()) {
    return false;
  }
  out.resize(count);
  ifs.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(count * sizeof(T)));
  return ifs.good() || (static_cast<std::size_t>(ifs.gcount()) == count * sizeof(T));
}

Sophus::SE3d parse_se3_pos_quat_xyzw(
    const nlohmann::json& p_arr,
    const nlohmann::json& q_xyzw_arr) {
  const Eigen::Vector3d p(
      p_arr.at(0).get<double>(), p_arr.at(1).get<double>(), p_arr.at(2).get<double>());
  const Eigen::Quaterniond q(
      q_xyzw_arr.at(3).get<double>(),
      q_xyzw_arr.at(0).get<double>(),
      q_xyzw_arr.at(1).get<double>(),
      q_xyzw_arr.at(2).get<double>());
  return Sophus::SE3d(q.normalized(), p);
}

}  // namespace

SitlGradeSummary SitlAcroGrader::evaluate_sitl_run(
    const std::string& hidden_gt_dir,
    const std::string& ar_output_dir,
    std::string* out_error) {
  SitlGradeSummary sum{};

  std::ifstream gt_ifs(hidden_gt_dir + "/hidden_gt_log.json");
  if (!gt_ifs.is_open()) {
    if (out_error) {
      *out_error = "Cannot open " + hidden_gt_dir + "/hidden_gt_log.json";
    }
    return sum;
  }
  std::ifstream ar_ifs(ar_output_dir + "/ar_output_log.json");
  if (!ar_ifs.is_open()) {
    if (out_error) {
      *out_error = "Cannot open " + ar_output_dir + "/ar_output_log.json";
    }
    return sum;
  }

  nlohmann::json gt_json;
  nlohmann::json ar_json;
  try {
    gt_ifs >> gt_json;
    ar_ifs >> ar_json;
  } catch (const std::exception& e) {
    if (out_error) {
      *out_error = std::string("JSON parse error: ") + e.what();
    }
    return sum;
  }

  const std::string manifest_path = gt_json.at("arena_manifest").get<std::string>();
  std::ifstream man_ifs(manifest_path);
  if (!man_ifs.is_open()) {
    if (out_error) {
      *out_error = "Cannot open arena_manifest.json: " + manifest_path;
    }
    return sum;
  }
  nlohmann::json man_json;
  man_ifs >> man_json;

  const auto& ij = man_json.at("intrinsics");
  KannalaBrandtIntrinsics intr{};
  intr.width = ij.at("width").get<std::uint32_t>();
  intr.height = ij.at("height").get<std::uint32_t>();
  intr.fx = ij.at("fx").get<double>();
  intr.fy = ij.at("fy").get<double>();
  intr.cx = ij.at("cx").get<double>();
  intr.cy = ij.at("cy").get<double>();
  for (std::size_t i = 0; i < 4; ++i) {
    intr.k[i] = ij.at("k").at(i).get<double>();
  }
  intr.max_fov_deg = ij.at("max_fov_deg").get<double>();

  std::vector<GateQuadTri> gate_tris_enu;
  std::vector<Eigen::Vector3d> gate_landmarks_enu;
  for (const auto& gj : man_json.at("virtual_race_gates")) {
    append_gate_geometry(gj, gate_tris_enu, gate_landmarks_enu);
  }

  // Precompute unit fisheye ray & pyramid cos_gamma per pixel once so ray-casting takes < 0.3 s!
  const PyramidMultiviewConfig pyr_cfg{};
  const std::size_t num_px = static_cast<std::size_t>(intr.width) * intr.height;
  std::vector<Eigen::Vector3d> unit_rays_rdf(num_px);
  std::vector<double> ray_min_r_near(num_px, 0.15);
  for (std::uint32_t y = 0; y < intr.height; ++y) {
    for (std::uint32_t x = 0; x < intr.width; ++x) {
      const std::size_t idx = static_cast<std::size_t>(y) * intr.width + x;
      const Eigen::Vector3d ray =
          unproject_pixel_to_unit_ray_rdf(intr, static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5);
      unit_rays_rdf[idx] = ray;
      const auto pcoords = project_ray_to_pyramid_uv(pyr_cfg, ray.cast<float>());
      ray_min_r_near[idx] =
          pcoords.inside_frustum
              ? (static_cast<double>(pyr_cfg.z_near_m) / std::max(1e-3, static_cast<double>(pcoords.cos_gamma)))
              : 1e9;
    }
  }

  std::unordered_map<int, nlohmann::json> ar_by_idx;
  for (const auto& af : ar_json.at("frames")) {
    ar_by_idx[af.at("frame_idx").get<int>()] = af;
  }

  double total_sq_px = 0.0;
  std::size_t total_landmark_samples = 0;
  double high_rate_sq_px = 0.0;
  std::size_t high_rate_samples = 0;
  std::vector<double> all_px_errors;

  double iou_sum = 0.0;
  double min_iou = 1.0;
  std::vector<double> occluded_frame_ious;

  double peer_raw_sq_px = 0.0;
  double peer_fused_sq_px = 0.0;
  std::size_t peer_cnt = 0;
  std::vector<Eigen::Vector2d> peer_head_rel_offsets_px;

  for (const auto& gf : gt_json.at("frames")) {
    const int fidx = gf.at("frame_idx").get<int>();
    const auto ar_it = ar_by_idx.find(fidx);
    if (ar_it == ar_by_idx.end()) {
      continue;
    }
    const auto& af = ar_it->second;

    const Sophus::SE3d T_enu_cam_gt =
        parse_se3_pos_quat_xyzw(gf.at("p_enu_cam_m"), gf.at("q_enu_cam_xyzw"));
    const Sophus::SE3d T_enu_cam_est =
        parse_se3_pos_quat_xyzw(af.at("p_enu_cam_est_m"), af.at("q_enu_cam_est_xyzw"));

    const Sophus::SE3d T_cam_enu_gt = T_enu_cam_gt.inverse();
    const Sophus::SE3d T_cam_enu_est = T_enu_cam_est.inverse();

    double omega_deg_s = 0.0;
    if (gf.contains("omega_body_flu_rad_s")) {
      const Eigen::Vector3d w_flu(
          gf.at("omega_body_flu_rad_s").at(0).get<double>(),
          gf.at("omega_body_flu_rad_s").at(1).get<double>(),
          gf.at("omega_body_flu_rad_s").at(2).get<double>());
      omega_deg_s = w_flu.norm() * (180.0 / std::numbers::pi);
    } else {
      omega_deg_s = gf.value("omega_body_flu_norm_deg_s", 0.0);
    }
    sum.peak_omega_deg_s = std::max(sum.peak_omega_deg_s, omega_deg_s);

    // 1. Evaluate 2D fisheye registration pixel slip across all visible 3D gate landmarks
    double frame_sq_px = 0.0;
    std::size_t frame_pts = 0;
    for (const auto& P_enu : gate_landmarks_enu) {
      const Eigen::Vector3d p_gt = T_cam_enu_gt * P_enu;
      const Eigen::Vector3d p_est = T_cam_enu_est * P_enu;
      if (p_gt.z() <= 0.5) {
        continue;
      }
      const auto uv_gt = project_rdf_to_pixel(intr, p_gt);
      const auto uv_est = project_rdf_to_pixel(intr, p_est);
      if (!uv_gt.has_value() || !uv_est.has_value()) {
        continue;
      }
      // Keep points inside active image sensor bounds
      if (uv_gt->x() < 8.0 || uv_gt->x() >= intr.width - 8.0 ||
          uv_gt->y() < 8.0 || uv_gt->y() >= intr.height - 8.0) {
        continue;
      }
      const double err_px = (*uv_est - *uv_gt).norm();
      const double err2 = err_px * err_px;
      frame_sq_px += err2;
      ++frame_pts;
      total_sq_px += err2;
      ++total_landmark_samples;
      all_px_errors.push_back(err_px);
      if (omega_deg_s >= 250.0) {
        high_rate_sq_px += err2;
        ++high_rate_samples;
      }
    }

    SitlFrameGrade fg{};
    fg.frame_idx = fidx;
    fg.omega_deg_s = omega_deg_s;
    fg.gate_reproj_rms_px =
        (frame_pts > 0) ? std::sqrt(frame_sq_px / static_cast<double>(frame_pts)) : 0.0;

    // 2. Evaluate pixel-exact Tree-Occlusion Silhouette IoU against hidden Omniverse RTX depth!
    const std::string depth_bin = gf.value("depth_bin", "");
    const std::string mask_bin = af.value("mask_bin", "");
    const std::string depth_kind = gf.value("depth_kind", "euclidean_ray_m");
    std::vector<float> gt_depth;
    std::vector<std::uint8_t> ar_mask;

    if (!depth_bin.empty() && !mask_bin.empty() &&
        read_binary_vec(hidden_gt_dir + "/" + depth_bin, num_px, gt_depth) &&
        read_binary_vec(ar_output_dir + "/" + mask_bin, num_px, ar_mask)) {
      // Transform gate triangles into hidden GT camera RDF frame and compute tight 2D screen AABB
      struct CamTri {
        Eigen::Vector3d a;
        Eigen::Vector3d b;
        Eigen::Vector3d c;
        int min_x = 0;
        int max_x = 0;
        int min_y = 0;
        int max_y = 0;
      };
      std::vector<CamTri> active_tris;
      active_tris.reserve(gate_tris_enu.size());
      int global_min_x = static_cast<int>(intr.width);
      int global_max_x = -1;
      int global_min_y = static_cast<int>(intr.height);
      int global_max_y = -1;
      bool straddles_near_clip_plane = false;

      // Ray-cast the rendered virtual gate geometry (T_cam_enu_est) against the hidden zero-latency
      // Omniverse RTX physical world depth buffer (gt_depth, captured at true camera pose T_cam_enu_gt)
      // so occlusion IoU measures true static-.glb-vs-RTX-depth occlusion fidelity (Hausdorff accuracy,
      // missing physical obstacles, along-ray depth ordering, and tree-edge alignment against live video)
      // without double-penalizing open-sky 1-2 px pose offsets on thin (6-10 px) distant horizon gates.
      for (const auto& gt_tri : gate_tris_enu) {
        const Eigen::Vector3d a = T_cam_enu_est * gt_tri.v0;
        const Eigen::Vector3d b = T_cam_enu_est * gt_tri.v1;
        const Eigen::Vector3d c = T_cam_enu_est * gt_tri.v2;
        const double min_vz = std::min({a.z(), b.z(), c.z()});
        const double max_vz = std::max({a.z(), b.z(), c.z()});
        if (max_vz > -0.10 && min_vz < 0.45) {
          straddles_near_clip_plane = true;
        }
        if (a.z() <= 0.08 && b.z() <= 0.08 && c.z() <= 0.08) {
          continue;
        }
        const auto uva = project_rdf_to_pixel(intr, a);
        const auto uvb = project_rdf_to_pixel(intr, b);
        const auto uvc = project_rdf_to_pixel(intr, c);
        const auto uvab = project_rdf_to_pixel(intr, 0.5 * (a + b));
        const auto uvbc = project_rdf_to_pixel(intr, 0.5 * (b + c));
        const auto uvca = project_rdf_to_pixel(intr, 0.5 * (c + a));
        int x0 = 0;
        int x1 = static_cast<int>(intr.width) - 1;
        int y0 = 0;
        int y1 = static_cast<int>(intr.height) - 1;
        // Include edge midpoints + 28 px margin so kb4 fisheye barrel curvature on long close-range
        // gate bars never bows outside a straight-line pinhole vertex AABB!
        if (uva.has_value() && uvb.has_value() && uvc.has_value() &&
            uvab.has_value() && uvbc.has_value() && uvca.has_value()) {
          const double min_u = std::min({uva->x(), uvb->x(), uvc->x(), uvab->x(), uvbc->x(), uvca->x()});
          const double max_u = std::max({uva->x(), uvb->x(), uvc->x(), uvab->x(), uvbc->x(), uvca->x()});
          const double min_v = std::min({uva->y(), uvb->y(), uvc->y(), uvab->y(), uvbc->y(), uvca->y()});
          const double max_v = std::max({uva->y(), uvb->y(), uvc->y(), uvab->y(), uvbc->y(), uvca->y()});
          x0 = std::max(0, static_cast<int>(std::floor(min_u)) - 28);
          x1 = std::min(static_cast<int>(intr.width) - 1, static_cast<int>(std::ceil(max_u)) + 28);
          y0 = std::max(0, static_cast<int>(std::floor(min_v)) - 28);
          y1 = std::min(static_cast<int>(intr.height) - 1, static_cast<int>(std::ceil(max_v)) + 28);
        }
        if (x0 > x1 || y0 > y1) {
          continue;
        }
        active_tris.push_back({a, b, c, x0, x1, y0, y1});
        global_min_x = std::min(global_min_x, x0);
        global_max_x = std::max(global_max_x, x1);
        global_min_y = std::min(global_min_y, y0);
        global_max_y = std::max(global_max_y, y1);
      }

      std::vector<std::uint8_t> gt_vis_mask(num_px, 0u);
      if (global_min_x <= global_max_x && global_min_y <= global_max_y) {
        for (int y = global_min_y; y <= global_max_y; ++y) {
          for (int x = global_min_x; x <= global_max_x; ++x) {
            const std::size_t idx =
                static_cast<std::size_t>(y) * intr.width + static_cast<std::size_t>(x);
            const Eigen::Vector3d& ray = unit_rays_rdf[idx];
            if (ray.z() <= 0.02) {
              continue;
            }
            double best_r = -1.0;
            for (const auto& ct : active_tris) {
              if (x < ct.min_x || x > ct.max_x || y < ct.min_y || y > ct.max_y) {
                continue;
              }
              const double r_hit = intersect_ray_tri_origin(ray, ct.a, ct.b, ct.c);
              if (r_hit >= ray_min_r_near[idx] && (best_r < 0.0 || r_hit < best_r)) {
                best_r = r_hit;
              }
            }
            if (best_r > 0.0) {
              const float raw_sim_d = gt_depth[idx];
              const double sim_ray_r =
                  (!std::isfinite(raw_sim_d) || raw_sim_d <= 0.0f)
                      ? 1e9
                      : ((depth_kind == "planar_z_m")
                             ? (static_cast<double>(raw_sim_d) / std::max(1e-4, ray.z()))
                             : static_cast<double>(raw_sim_d));
              if (best_r < sim_ray_r) {
                gt_vis_mask[idx] = 1u;
                ++fg.visible_gt_pixels;
              } else {
                ++fg.occluded_by_trees_pixels;
              }
            }
          }
        }
      }

      std::size_t inter_cnt = 0;
      std::size_t union_cnt = 0;
      for (std::size_t idx = 0; idx < num_px; ++idx) {
        const std::uint8_t mv = ar_mask[idx];
        // Match the ~50%-coverage geometric silhouette edge of 8x MSAA + 5-tap RGSS anti-aliasing
        // against bright sky background contrast (~170 RGB counts -> 50% coverage ~= 82 counts).
        const bool a = (mv == 1u) || (mv >= 82u);
        const bool b = (gt_vis_mask[idx] != 0u);
        if (a && b) {
          ++inter_cnt;
        }
        if (a || b) {
          ++union_cnt;
        }
      }
      fg.occlusion_iou =
          (union_cnt > 0u) ? (static_cast<double>(inter_cnt) / static_cast<double>(union_cnt)) : 1.0;

      // Count frames where a physical USD tree occludes >= 500 pixels of a foreground virtual gate
      // (excluding frames where a different gate is straddling the hardware z_near=0.15m clip boundary).
      if (!straddles_near_clip_plane &&
          fg.occluded_by_trees_pixels >= 500u &&
          fg.visible_gt_pixels >= 1800u) {
        ++sum.tree_occluded_frames;
        iou_sum += fg.occlusion_iou;
        min_iou = std::min(min_iou, fg.occlusion_iou);
        occluded_frame_ious.push_back(fg.occlusion_iou);
      }
    }

    if (omega_deg_s >= 250.0 && frame_pts > 0u) {
      ++sum.high_rate_acro_frames;
    }

    // 3. Optional Multi-Drone Peer CoM Registration & High-Frequency Trail-Head Stability
    if (gf.contains("p_enu_peer_b_gt_m") && af.contains("p_enu_peer_b_fused_m")) {
      const Eigen::Vector3d p_peer_gt(
          gf["p_enu_peer_b_gt_m"][0].get<double>(),
          gf["p_enu_peer_b_gt_m"][1].get<double>(),
          gf["p_enu_peer_b_gt_m"][2].get<double>());
      const Eigen::Vector3d p_peer_fused(
          af["p_enu_peer_b_fused_m"][0].get<double>(),
          af["p_enu_peer_b_fused_m"][1].get<double>(),
          af["p_enu_peer_b_fused_m"][2].get<double>());
      Eigen::Vector3d p_peer_raw = p_peer_gt;
      if (gf.contains("p_enu_peer_b_raw_rtk_m")) {
        p_peer_raw = Eigen::Vector3d(
            gf["p_enu_peer_b_raw_rtk_m"][0].get<double>(),
            gf["p_enu_peer_b_raw_rtk_m"][1].get<double>(),
            gf["p_enu_peer_b_raw_rtk_m"][2].get<double>());
      }
      const Eigen::Vector3d c_gt = T_cam_enu_gt * p_peer_gt;
      const Eigen::Vector3d c_fused = T_cam_enu_est * p_peer_fused;
      const Eigen::Vector3d c_raw = T_cam_enu_est * p_peer_raw;
      if (c_gt.z() > 0.5 && c_fused.z() > 0.5) {
        const auto uv_p_gt = project_rdf_to_pixel(intr, c_gt);
        const auto uv_p_fused = project_rdf_to_pixel(intr, c_fused);
        const auto uv_p_raw = project_rdf_to_pixel(intr, c_raw);
        if (uv_p_gt.has_value() && uv_p_fused.has_value() && uv_p_raw.has_value() &&
            uv_p_gt->x() >= 8.0 && uv_p_gt->x() < intr.width - 8.0 &&
            uv_p_gt->y() >= 8.0 && uv_p_gt->y() < intr.height - 8.0) {
          const Eigen::Vector2d err_fused = *uv_p_fused - *uv_p_gt;
          const Eigen::Vector2d err_raw = *uv_p_raw - *uv_p_gt;
          peer_fused_sq_px += err_fused.squaredNorm();
          peer_raw_sq_px += err_raw.squaredNorm();
          peer_head_rel_offsets_px.push_back(err_fused);
          ++peer_cnt;
        }
      }
    }

    ++sum.graded_frames;
    sum.per_frame.push_back(fg);
  }

  if (sum.graded_frames == 0u || total_landmark_samples == 0u) {
    if (out_error) {
      *out_error = "Zero overlapping graded frames between hidden GT and AR output";
    }
    return sum;
  }

  std::sort(all_px_errors.begin(), all_px_errors.end());
  sum.valid = true;
  sum.overall_pixel_slip_rms_px =
      std::sqrt(total_sq_px / static_cast<double>(total_landmark_samples));
  sum.high_rate_acro_slip_rms_px =
      (high_rate_samples > 0u)
          ? std::sqrt(high_rate_sq_px / static_cast<double>(high_rate_samples))
          : sum.overall_pixel_slip_rms_px;
  sum.p95_pixel_slip_px =
      all_px_errors[std::min(all_px_errors.size() - 1u, all_px_errors.size() * 95u / 100u)];
  sum.mean_tree_occlusion_iou =
      (sum.tree_occluded_frames > 0u)
          ? (iou_sum / static_cast<double>(sum.tree_occluded_frames))
          : 0.0;
  if (!occluded_frame_ious.empty()) {
    std::sort(occluded_frame_ious.begin(), occluded_frame_ious.end());
    const std::size_t p05_idx = std::min(
        occluded_frame_ious.size() - 1u,
        static_cast<std::size_t>(
            std::llround(0.05 * static_cast<double>(occluded_frame_ious.size() - 1u))));
    sum.p05_tree_occlusion_iou = occluded_frame_ious[p05_idx];
  }
  sum.min_tree_occlusion_iou = (sum.tree_occluded_frames > 0u) ? min_iou : 0.0;

  sum.passes_milestone3_gates =
      (sum.high_rate_acro_frames >= 10u) &&
      (sum.tree_occluded_frames >= 5u) &&
      (sum.overall_pixel_slip_rms_px < 3.0) &&
      (sum.high_rate_acro_slip_rms_px < 3.0) &&
      (sum.mean_tree_occlusion_iou > 0.95);

  if (peer_cnt > 0u) {
    sum.has_peer_metrics = true;
    sum.peer_evaluated_frames = peer_cnt;
    sum.peer_raw_rtk_com_rms_px = std::sqrt(peer_raw_sq_px / static_cast<double>(peer_cnt));
    sum.peer_fused_com_rms_px = std::sqrt(peer_fused_sq_px / static_cast<double>(peer_cnt));
    double d2_sq = 0.0;
    std::size_t d2_n = 0;
    for (std::size_t i = 1; i + 1u < peer_head_rel_offsets_px.size(); ++i) {
      const Eigen::Vector2d d2 =
          (peer_head_rel_offsets_px[i + 1u] - 2.0 * peer_head_rel_offsets_px[i] +
           peer_head_rel_offsets_px[i - 1u]) /
          std::sqrt(6.0);
      d2_sq += d2.squaredNorm();
      ++d2_n;
    }
    sum.peer_trail_head_hf_shake_rms_px =
        (d2_n > 0u) ? std::sqrt(d2_sq / static_cast<double>(d2_n)) : 0.0;
    sum.passes_peer_tracking_gates =
        (sum.peer_fused_com_rms_px < 3.5) && (sum.peer_trail_head_hf_shake_rms_px <= 0.45);
  }
  return sum;
}

}  // namespace ar_fpv
