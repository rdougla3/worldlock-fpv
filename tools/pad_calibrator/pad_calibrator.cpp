#include "pad_calibrator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <numbers>
#include <unordered_map>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <sophus/so3.hpp>

#include "ar_fpv/coordinate_frames.hpp"
#include "ar_fpv/frame_pose_header.hpp"
#include "kannala_brandt.hpp"

#if defined(AR_FPV_HAS_APRILTAG)
#include <apriltag/apriltag.h>
#include <apriltag/apriltag_pose.h>
#include <apriltag/tag36h11.h>
#endif

namespace ar_fpv {

namespace {

struct CornerCorrespondence {
  Eigen::Vector3d p_board_m = Eigen::Vector3d::Zero();
  Eigen::Vector2d uv_px = Eigen::Vector2d::Zero();
};

// Refines T_cam_rdf_board directly against exact Kannala-Brandt (kb4) fisheye pixel projections
// (plus optional stationary 1 kHz camera-SPI gravity-up prior R_cam_board * (0, -1, 0) == u_up_rdf,
// eliminating planar foreshortening tilt scatter!) using damped Levenberg-Marquardt on se(3).
Sophus::SE3d refine_fisheye_se3_pnp(
    const Sophus::SE3d& T_init,
    const KannalaBrandtIntrinsics& intr,
    std::span<const CornerCorrespondence> corrs,
    double* out_rms_px,
    const Eigen::Vector3d* optional_gravity_up_cam_rdf = nullptr) {
  Sophus::SE3d T = T_init;
  double lambda = 1e-3;
  const bool use_grav =
      (optional_gravity_up_cam_rdf != nullptr) &&
      (std::abs(optional_gravity_up_cam_rdf->norm() - 1.0) < 0.05);
  constexpr double kGravWeightPxPerRad = 450.0;

  auto eval_cost = [&](const Sophus::SE3d& pose,
                       Eigen::VectorXd* residuals,
                       double* out_reproj_sq_only = nullptr) -> double {
    const Eigen::Index n_reproj = static_cast<Eigen::Index>(corrs.size() * 2u);
    const Eigen::Index n_tot = n_reproj + (use_grav ? 3 : 0);
    if (residuals) {
      residuals->resize(n_tot);
    }
    double reproj_sq = 0.0;
    for (std::size_t i = 0; i < corrs.size(); ++i) {
      const Eigen::Vector3d p_cam = pose * corrs[i].p_board_m;
      const auto uv_opt = project_rdf_to_pixel(intr, p_cam);
      const Eigen::Vector2d err =
          uv_opt.has_value() ? (*uv_opt - corrs[i].uv_px) : Eigen::Vector2d(1e4, 1e4);
      if (residuals) {
        (*residuals)(static_cast<Eigen::Index>(2u * i + 0u)) = err.x();
        (*residuals)(static_cast<Eigen::Index>(2u * i + 1u)) = err.y();
      }
      reproj_sq += err.squaredNorm();
    }
    if (out_reproj_sq_only) {
      *out_reproj_sq_only = reproj_sq;
    }
    double total_sq = reproj_sq;
    if (use_grav) {
      // Board +Y_board points vertically Down in True ENU (-Z_ENU), so -col(1) of R_cam_board
      // must align with the stationary 1 kHz camera-SPI accelerometer specific-force unit vector!
      const Eigen::Vector3d g_err =
          kGravWeightPxPerRad * (-pose.rotationMatrix().col(1) - (*optional_gravity_up_cam_rdf));
      if (residuals) {
        (*residuals)(n_reproj + 0) = g_err.x();
        (*residuals)(n_reproj + 1) = g_err.y();
        (*residuals)(n_reproj + 2) = g_err.z();
      }
      total_sq += g_err.squaredNorm();
    }
    return total_sq;
  };

  Eigen::VectorXd r_curr;
  double reproj_sq_curr = 0.0;
  double cost_curr = eval_cost(T, &r_curr, &reproj_sq_curr);

  constexpr double kEps = 1e-6;
  for (int iter = 0; iter < 18; ++iter) {
    Eigen::MatrixXd J(r_curr.size(), 6);
    for (int d = 0; d < 6; ++d) {
      Eigen::Matrix<double, 6, 1> dx_plus = Eigen::Matrix<double, 6, 1>::Zero();
      dx_plus(d) = kEps;
      Eigen::VectorXd r_plus;
      eval_cost(Sophus::SE3d::exp(dx_plus) * T, &r_plus);

      Eigen::Matrix<double, 6, 1> dx_minus = Eigen::Matrix<double, 6, 1>::Zero();
      dx_minus(d) = -kEps;
      Eigen::VectorXd r_minus;
      eval_cost(Sophus::SE3d::exp(dx_minus) * T, &r_minus);

      J.col(d) = (r_plus - r_minus) / (2.0 * kEps);
    }

    Eigen::Matrix<double, 6, 6> H = J.transpose() * J;
    for (int d = 0; d < 6; ++d) {
      H(d, d) += lambda * std::max(1.0, H(d, d));
    }
    const Eigen::Matrix<double, 6, 1> g = -J.transpose() * r_curr;
    const Eigen::Matrix<double, 6, 1> step = H.ldlt().solve(g);
    if (!step.allFinite() || step.norm() < 1e-10) {
      break;
    }

    const Sophus::SE3d T_cand = Sophus::SE3d::exp(step) * T;
    Eigen::VectorXd r_cand;
    double reproj_sq_cand = 0.0;
    const double cost_cand = eval_cost(T_cand, &r_cand, &reproj_sq_cand);
    if (cost_cand < cost_curr) {
      T = T_cand;
      r_curr = std::move(r_cand);
      cost_curr = cost_cand;
      reproj_sq_curr = reproj_sq_cand;
      lambda = std::max(1e-7, lambda * 0.35);
    } else {
      lambda = std::min(1e3, lambda * 4.0);
    }
  }

  if (out_rms_px) {
    *out_rms_px = corrs.empty()
                      ? 0.0
                      : std::sqrt(reproj_sq_curr / static_cast<double>(corrs.size()));
  }
  return T;
}

}  // namespace

AprilTagBoardLayout AprilTagBoardLayout::default_2x2_tag36h11() {
  AprilTagBoardLayout b{};
  b.pin_left_enu_m = Eigen::Vector3d(1.60, +0.90, 0.00);
  b.pin_right_enu_m = Eigen::Vector3d(1.60, -0.90, 0.00);
  b.board_center_enu_m = Eigen::Vector3d(1.60, 0.00, 0.92);
  constexpr double kHalfPitch = 0.17;
  constexpr double kTagSize = 0.22;
  b.tags = {
      {0, Eigen::Vector3d(-kHalfPitch, -kHalfPitch, 0.0), kTagSize},
      {1, Eigen::Vector3d(+kHalfPitch, -kHalfPitch, 0.0), kTagSize},
      {2, Eigen::Vector3d(-kHalfPitch, +kHalfPitch, 0.0), kTagSize},
      {3, Eigen::Vector3d(+kHalfPitch, +kHalfPitch, 0.0), kTagSize},
  };
  return b;
}

std::optional<AprilTagBoardLayout> AprilTagBoardLayout::load_from_manifest_json(
    const std::string& manifest_json_path) {
  std::ifstream ifs(manifest_json_path);
  if (!ifs.is_open()) {
    return std::nullopt;
  }
  nlohmann::json root;
  try {
    ifs >> root;
    const auto& cb = root.at("calibration_board");
    auto vec3 = [](const nlohmann::json& arr) {
      return Eigen::Vector3d(arr.at(0).get<double>(), arr.at(1).get<double>(), arr.at(2).get<double>());
    };
    AprilTagBoardLayout layout{};
    layout.pin_left_enu_m = vec3(cb.at("pin_left_enu_m"));
    layout.pin_right_enu_m = vec3(cb.at("pin_right_enu_m"));
    layout.board_center_enu_m = vec3(cb.at("board_center_enu_m"));
    for (const auto& t : cb.at("tags")) {
      AprilTagTargetSpec spec{};
      spec.id = t.at("id").get<int>();
      spec.center_board_m = vec3(t.at("center_board_m"));
      spec.tag_size_m = t.at("tag_size_m").get<double>();
      layout.tags.push_back(spec);
    }
    if (layout.tags.empty()) {
      return std::nullopt;
    }
    return layout;
  } catch (...) {
    return std::nullopt;
  }
}

std::optional<Sophus::SE3d> PadCalibrator::compute_board_pose_in_enu(
    const Eigen::Vector3d& pin_left_enu_m,
    const Eigen::Vector3d& pin_right_enu_m,
    const Eigen::Vector3d& board_center_enu_m,
    double min_baseline_m) noexcept {
  Eigen::Vector3d horiz_right = pin_right_enu_m - pin_left_enu_m;
  horiz_right.z() = 0.0;  // Level vertical board projected onto local ENU horizontal plane
  const double baseline_m = horiz_right.norm();
  if (!std::isfinite(baseline_m) || baseline_m < min_baseline_m) {
    return std::nullopt;
  }

  const Eigen::Vector3d x_board_enu = horiz_right / baseline_m;
  const Eigen::Vector3d y_board_enu(0.0, 0.0, -1.0);  // Vertical down in ENU (+Z is Up)
  const Eigen::Vector3d z_board_enu = x_board_enu.cross(y_board_enu).normalized();

  Eigen::Matrix3d R_enu_board;
  R_enu_board.col(0) = x_board_enu;
  R_enu_board.col(1) = y_board_enu;
  R_enu_board.col(2) = z_board_enu;
  return Sophus::SE3d(Eigen::Quaterniond(R_enu_board).normalized(), board_center_enu_m);
}

Sophus::SE3d PadCalibrator::resolve_pad_camera_pose_enu(
    const Sophus::SE3d& T_enu_board,
    const Sophus::SE3d& T_cam_rdf_board) noexcept {
  return T_enu_board * T_cam_rdf_board.inverse();
}

FisheyeBoardPnpResult PadCalibrator::detect_and_solve_fisheye_pnp(
    std::span<const std::uint8_t> gray_luma,
    std::uint32_t width,
    std::uint32_t height,
    std::uint32_t stride,
    const KannalaBrandtIntrinsics& intr,
    const AprilTagBoardLayout& board,
    const Eigen::Vector3d* optional_gravity_up_cam_rdf) {
  FisheyeBoardPnpResult out{};
#if !defined(AR_FPV_HAS_APRILTAG)
  (void)gray_luma;
  (void)width;
  (void)height;
  (void)stride;
  (void)intr;
  (void)board;
  (void)optional_gravity_up_cam_rdf;
  return out;
#else
  if (width == 0 || height == 0 || stride < width ||
      gray_luma.size() < static_cast<std::size_t>(stride) * height) {
    return out;
  }
  const auto T_enu_board_opt = compute_board_pose_in_enu(
      board.pin_left_enu_m, board.pin_right_enu_m, board.board_center_enu_m);
  if (!T_enu_board_opt.has_value()) {
    return out;
  }

  std::unordered_map<int, AprilTagTargetSpec> spec_by_id;
  for (const auto& t : board.tags) {
    spec_by_id[t.id] = t;
  }

  apriltag_family_t* tf = tag36h11_create();
  apriltag_detector_t* td = apriltag_detector_create();
  apriltag_detector_add_family_bits(td, tf, 2);
  td->quad_decimate = 1.0f;
  td->quad_sigma = 0.0f;
  td->nthreads = 4;
  td->refine_edges = true;

  // image_u8_t takes a non-const uint8_t* buffer pointer even though detect treats input read-only;
  // make a fast local copy to preserve strict const-safety.
  std::vector<std::uint8_t> luma_copy(gray_luma.begin(), gray_luma.end());
  image_u8_t im{
      static_cast<int32_t>(width),
      static_cast<int32_t>(height),
      static_cast<int32_t>(stride),
      luma_copy.data()};

  zarray_t* detections = apriltag_detector_detect(td, &im);

  std::vector<CornerCorrespondence> corrs;
  bool has_init_pose = false;
  Sophus::SE3d T_cam_board_init{};
  float best_margin = -1.0f;

  for (int i = 0; i < zarray_size(detections); ++i) {
    apriltag_detection_t* det = nullptr;
    zarray_get(detections, i, &det);
    if (!det || det->hamming > 1 || det->decision_margin < 25.0f) {
      continue;
    }
    const auto it = spec_by_id.find(det->id);
    if (it == spec_by_id.end()) {
      continue;
    }
    const AprilTagTargetSpec& spec = it->second;
    const double h = 0.5 * spec.tag_size_m;
    const Eigen::Vector3d& c = spec.center_board_m;

    // Exact libapriltag corner winding verified on tag36h11 in (+X_board right, +Y_board down, +Z_board into board):
    //   p[0]: bottom-left  (-h, +h, 0)
    //   p[1]: bottom-right (+h, +h, 0)
    //   p[2]: top-right    (+h, -h, 0)
    //   p[3]: top-left     (-h, -h, 0)
    const Eigen::Vector3d corners_board[4] = {
        c + Eigen::Vector3d(-h, +h, 0.0),
        c + Eigen::Vector3d(+h, +h, 0.0),
        c + Eigen::Vector3d(+h, -h, 0.0),
        c + Eigen::Vector3d(-h, -h, 0.0),
    };
    for (int k = 0; k < 4; ++k) {
      corrs.push_back(
          {corners_board[k], Eigen::Vector2d(det->p[k][0], det->p[k][1])});
    }
    ++out.detected_tag_count;

    // Compute Schweighofer-Pinz planar pose initialization using undistorted virtual-pinhole rays
    if (det->decision_margin > best_margin) {
      apriltag_detection_t undist_det = *det;
      bool rays_forward = true;
      for (int k = 0; k < 4; ++k) {
        const Eigen::Vector3d ray =
            unproject_pixel_to_unit_ray_rdf(intr, det->p[k][0], det->p[k][1]);
        if (ray.z() <= 0.05) {
          rays_forward = false;
          break;
        }
        undist_det.p[k][0] = intr.fx * (ray.x() / ray.z()) + intr.cx;
        undist_det.p[k][1] = intr.fy * (ray.y() / ray.z()) + intr.cy;
      }
      const Eigen::Vector3d ray_c =
          unproject_pixel_to_unit_ray_rdf(intr, det->c[0], det->c[1]);
      if (rays_forward && ray_c.z() > 0.05) {
        undist_det.c[0] = intr.fx * (ray_c.x() / ray_c.z()) + intr.cx;
        undist_det.c[1] = intr.fy * (ray_c.y() / ray_c.z()) + intr.cy;

        apriltag_detection_info_t info{};
        info.det = &undist_det;
        info.tagsize = spec.tag_size_m;
        info.fx = intr.fx;
        info.fy = intr.fy;
        info.cx = intr.cx;
        info.cy = intr.cy;

        apriltag_pose_t pose{};
        estimate_tag_pose(&info, &pose);
        if (pose.R && pose.t) {
          Eigen::Matrix3d R_cam_tag;
          for (int r = 0; r < 3; ++r) {
            for (int col = 0; col < 3; ++col) {
              R_cam_tag(r, col) = MATD_EL(pose.R, r, col);
            }
          }
          const Eigen::Vector3d t_cam_tag(
              MATD_EL(pose.t, 0, 0), MATD_EL(pose.t, 1, 0), MATD_EL(pose.t, 2, 0));
          std::free(pose.R);
          std::free(pose.t);

          // Project R_cam_tag onto nearest valid SO(3) rotation
          Eigen::JacobiSVD<Eigen::Matrix3d> svd(
              R_cam_tag, Eigen::ComputeFullU | Eigen::ComputeFullV);
          Eigen::Matrix3d R_orth = svd.matrixU() * svd.matrixV().transpose();
          if (R_orth.determinant() < 0.0) {
            Eigen::Matrix3d U = svd.matrixU();
            U.col(2) *= -1.0;
            R_orth = U * svd.matrixV().transpose();
          }

          const Sophus::SE3d T_cam_tag(Eigen::Quaterniond(R_orth).normalized(), t_cam_tag);
          const Sophus::SE3d T_board_tag(Eigen::Quaterniond::Identity(), spec.center_board_m);
          T_cam_board_init = T_cam_tag * T_board_tag.inverse();
          has_init_pose = true;
          best_margin = det->decision_margin;
        }
      }
    }
  }

  apriltag_detections_destroy(detections);
  apriltag_detector_destroy(td);
  tag36h11_destroy(tf);

  if (!has_init_pose || corrs.size() < 4u) {
    return out;
  }

  double rms_px = 0.0;
  const Sophus::SE3d T_cam_board_refined =
      refine_fisheye_se3_pnp(T_cam_board_init, intr, corrs, &rms_px, optional_gravity_up_cam_rdf);
  if (rms_px > 5.0 || T_cam_board_refined.translation().z() <= 0.1) {
    return out;
  }

  out.valid = true;
  out.reprojection_rms_px = rms_px;
  out.T_cam_rdf_board = T_cam_board_refined;
  out.T_enu_cam_rdf = resolve_pad_camera_pose_enu(*T_enu_board_opt, T_cam_board_refined);
  return out;
#endif
}

std::optional<Eigen::Vector3d> PadCalibrator::estimate_stationary_camera_gyro_bias_rdf(
    std::span<const CameraImuSample> stationary_imu_samples,
    double max_rate_deviation_rad_s) noexcept {
  if (stationary_imu_samples.size() < 20u) {
    return std::nullopt;
  }
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto& s : stationary_imu_samples) {
    mean += s.gyro_rad_s;
  }
  mean /= static_cast<double>(stationary_imu_samples.size());

  Eigen::Vector3d filtered_sum = Eigen::Vector3d::Zero();
  std::size_t inliers = 0;
  for (const auto& s : stationary_imu_samples) {
    if ((s.gyro_rad_s - mean).norm() <= max_rate_deviation_rad_s) {
      filtered_sum += s.gyro_rad_s;
      ++inliers;
    }
  }
  if (inliers < stationary_imu_samples.size() / 2u) {
    return std::nullopt;
  }
  return filtered_sum / static_cast<double>(inliers);
}

PreArmPadCalibrationResult PadCalibrator::execute_pre_arm_pad_ritual(
    std::span<const std::uint8_t> pad_gray_luma,
    std::uint32_t width,
    std::uint32_t height,
    std::uint32_t stride,
    const KannalaBrandtIntrinsics& intr,
    const AprilTagBoardLayout& board,
    std::span<const CameraImuSample> stationary_cam_imu_samples,
    const Sophus::SE3d& raw_pad_ekf_T_ned_frd,
    const Eigen::Vector3d& p_body_cam_flu_m,
    const Eigen::Vector3d& p_body_gnss_flu_m,
    bool ekf_reports_antenna_position) {
  // Extract stationary 1 kHz camera-SPI gravity unit vector (+Z_ENU in cam RDF) when available
  Eigen::Vector3d grav_acc = Eigen::Vector3d::Zero();
  std::size_t grav_cnt = 0;
  for (const auto& s : stationary_cam_imu_samples) {
    const double an = s.accel_mps2.norm();
    if (an > 8.5 && an < 11.2) {
      grav_acc += s.accel_mps2;
      ++grav_cnt;
    }
  }
  Eigen::Vector3d grav_up_rdf = Eigen::Vector3d::Zero();
  const Eigen::Vector3d* grav_ptr = nullptr;
  if (grav_cnt >= 20u && grav_acc.norm() > 1e-3) {
    grav_up_rdf = grav_acc.normalized();
    grav_ptr = &grav_up_rdf;
  }

  const FisheyeBoardPnpResult pnp =
      detect_and_solve_fisheye_pnp(pad_gray_luma, width, height, stride, intr, board, grav_ptr);
  const int min_tags = (board.tags.size() >= 3u) ? 2 : 1;
  return execute_pre_arm_pad_ritual_from_pnp(
      pnp, 1, stationary_cam_imu_samples, raw_pad_ekf_T_ned_frd, p_body_cam_flu_m,
      p_body_gnss_flu_m, ekf_reports_antenna_position, min_tags);
}

PreArmPadCalibrationResult PadCalibrator::execute_pre_arm_pad_ritual_from_pnp(
    const FisheyeBoardPnpResult& pnp,
    int frames_used,
    std::span<const CameraImuSample> stationary_cam_imu_samples,
    const Sophus::SE3d& raw_pad_ekf_T_ned_frd,
    const Eigen::Vector3d& p_body_cam_flu_m,
    const Eigen::Vector3d& p_body_gnss_flu_m,
    bool ekf_reports_antenna_position,
    int min_required_tags) {
  PreArmPadCalibrationResult res{};
  if (!pnp.valid || pnp.detected_tag_count < std::max(1, min_required_tags) ||
      pnp.reprojection_rms_px > 1.85) {
    return res;
  }

  // 2. Stationary 1 kHz camera-SPI IMU turn-on gyro bias lock
  const auto bias_opt =
      estimate_stationary_camera_gyro_bias_rdf(stationary_cam_imu_samples);
  if (!bias_opt.has_value()) {
    return res;
  }

  // 3. Convert raw pad PX4 NED/FRD state into raw EKF ENU/FLU and remove GNSS lever arm
  const Sophus::SE3d T_ekf_enu_flu_raw = px4_ned_frd_to_enu_flu(raw_pad_ekf_T_ned_frd);
  const Eigen::Matrix3d R_ekf_enu_flu = T_ekf_enu_flu_raw.rotationMatrix();
  Eigen::Vector3d p_ekf_body_enu = T_ekf_enu_flu_raw.translation();
  if (ekf_reports_antenna_position) {
    p_ekf_body_enu -= R_ekf_enu_flu * p_body_gnss_flu_m;
  }

  // 4. Roll- & Slope-Invariant Closed-Form True-ENU Yaw Datum Solver (+Z_cam _|_ +Y_FLU):
  //    Unlike +X_cam (which tilts out of -Y_FLU whenever the TPU camera mount has small roll
  //    tolerance phi_cam != 0 around its +28..35 deg uptilted optical axis, leaking ~1 deg into
  //    azimuth!), the optical axis +Z_cam = R_flu_rdf.col(2) is 100% invariant to camera mount
  //    roll phi_cam AND camera uptilt theta_up, lying strictly in the airframe's sagittal X-Z
  //    plane (+Z_cam . +Y_FLU == 0) on ANY sloped grass launch pad!
  const Eigen::Vector3d z_cam_true_enu = pnp.T_enu_cam_rdf.rotationMatrix().col(2);
  const Eigen::Vector3d y_flu_ekf_enu = R_ekf_enu_flu.col(1);
  const Eigen::Vector3d x_flu_ekf_enu = R_ekf_enu_flu.col(0);

  const double A_orth =
      z_cam_true_enu.x() * y_flu_ekf_enu.x() + z_cam_true_enu.y() * y_flu_ekf_enu.y();
  const double B_orth =
      z_cam_true_enu.y() * y_flu_ekf_enu.x() - z_cam_true_enu.x() * y_flu_ekf_enu.y();
  const double C_orth = -z_cam_true_enu.z() * y_flu_ekf_enu.z();
  const double R_hyp = std::hypot(A_orth, B_orth);

  double delta_yaw_rad = 0.0;
  if (R_hyp > 1e-6 && std::abs(C_orth) <= R_hyp * 1.000001) {
    const double beta = std::atan2(B_orth, A_orth);
    const double gamma = std::acos(std::clamp(C_orth / R_hyp, -1.0, 1.0));
    const double cand1 = beta + gamma;
    const double cand2 = beta - gamma;
    const Eigen::Vector3d f1 =
        Eigen::AngleAxisd(cand1, Eigen::Vector3d::UnitZ()).toRotationMatrix() * x_flu_ekf_enu;
    const Eigen::Vector3d f2 =
        Eigen::AngleAxisd(cand2, Eigen::Vector3d::UnitZ()).toRotationMatrix() * x_flu_ekf_enu;
    delta_yaw_rad = (z_cam_true_enu.dot(f1) >= z_cam_true_enu.dot(f2)) ? cand1 : cand2;
  } else {
    const Eigen::Vector3d x_cam_in_true_enu = pnp.T_enu_cam_rdf.rotationMatrix().col(0);
    const Eigen::Vector3d x_cam_in_ekf_enu = R_ekf_enu_flu * Eigen::Vector3d(0.0, -1.0, 0.0);
    delta_yaw_rad = std::atan2(x_cam_in_true_enu.y(), x_cam_in_true_enu.x()) -
                    std::atan2(x_cam_in_ekf_enu.y(), x_cam_in_ekf_enu.x());
  }
  while (delta_yaw_rad > std::numbers::pi) {
    delta_yaw_rad -= 2.0 * std::numbers::pi;
  }
  while (delta_yaw_rad < -std::numbers::pi) {
    delta_yaw_rad += 2.0 * std::numbers::pi;
  }

  const Eigen::Matrix3d R_z_datum =
      Eigen::AngleAxisd(delta_yaw_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d R_true_enu_flu_pad = R_z_datum * R_ekf_enu_flu;

  // 5. Recover exact physical camera mount rotation R_body_flu_cam_rdf (including +1.8 deg pitch!)
  const Eigen::Matrix3d R_flu_rdf_calib =
      R_true_enu_flu_pad.transpose() * pnp.T_enu_cam_rdf.rotationMatrix();
  // In FLU, optical axis +Z_cam = R_flu_rdf_calib.col(2) = (cos(uptilt), 0, +sin(uptilt))
  const Eigen::Vector3d z_cam_in_flu = R_flu_rdf_calib.col(2);
  const double calib_uptilt_deg =
      std::atan2(z_cam_in_flu.z(), z_cam_in_flu.x()) * (180.0 / std::numbers::pi);

  const Sophus::SE3d T_body_cam_calib(
      Eigen::Quaterniond(R_flu_rdf_calib).normalized(), p_body_cam_flu_m);

  // 6. Recover True-ENU airframe body pose on pad and 3D datum translation offset
  const Eigen::Vector3d p_true_body_pad_enu =
      pnp.T_enu_cam_rdf.translation() - R_true_enu_flu_pad * p_body_cam_flu_m;
  const Sophus::SE3d T_true_enu_body_pad(
      Eigen::Quaterniond(R_true_enu_flu_pad).normalized(), p_true_body_pad_enu);
  const Eigen::Vector3d t_true_from_ekf =
      p_true_body_pad_enu - R_z_datum * p_ekf_body_enu;

  res.valid = true;
  res.frames_used = std::max(1, frames_used);
  res.tags_detected = pnp.detected_tag_count;
  res.pnp_reprojection_rms_px = pnp.reprojection_rms_px;
  res.T_enu_cam_pad = pnp.T_enu_cam_rdf;
  res.T_enu_body_pad = T_true_enu_body_pad;
  res.T_body_flu_cam_rdf_calibrated = T_body_cam_calib;
  res.calibrated_cam_uptilt_deg = calib_uptilt_deg;
  res.ekf_to_true_yaw_rad = delta_yaw_rad;
  res.R_true_from_ekf_enu = R_z_datum;
  res.t_true_from_ekf_enu_m = t_true_from_ekf;
  res.isolated_cam_gyro_bias_rdf_rad_s = *bias_opt;
  return res;
}

StampedPoseState PadCalibrator::align_live_px4_state_to_true_enu(
    std::uint64_t t_state_us,
    const Sophus::SE3d& raw_T_ned_frd,
    const Eigen::Vector3d& raw_v_ned_m_s,
    const Eigen::Vector3d& raw_omega_frd_rad_s,
    float pos_std_m,
    float att_std_rad,
    bool rtk_fixed,
    const PreArmPadCalibrationResult& pad_calib,
    const Eigen::Vector3d& p_body_gnss_flu_m,
    bool ekf_reports_antenna_position) noexcept {
  const Sophus::SE3d T_ekf_enu_flu = px4_ned_frd_to_enu_flu(raw_T_ned_frd);
  const Eigen::Matrix3d R_ekf_enu_flu = T_ekf_enu_flu.rotationMatrix();
  Eigen::Vector3d p_ekf_body_enu = T_ekf_enu_flu.translation();
  if (ekf_reports_antenna_position) {
    p_ekf_body_enu -= R_ekf_enu_flu * p_body_gnss_flu_m;
  }

  const Eigen::Matrix3d R_true_enu_flu = pad_calib.R_true_from_ekf_enu * R_ekf_enu_flu;
  const Eigen::Vector3d p_true_body_enu =
      pad_calib.R_true_from_ekf_enu * p_ekf_body_enu + pad_calib.t_true_from_ekf_enu_m;
  const Sophus::SE3d T_true_enu_body(
      Eigen::Quaterniond(R_true_enu_flu).normalized(), p_true_body_enu);
  const Sophus::SE3d T_true_enu_cam =
      T_true_enu_body * pad_calib.T_body_flu_cam_rdf_calibrated;

  const Eigen::Vector3d v_ekf_enu = ned_to_enu_vec(raw_v_ned_m_s);
  const Eigen::Vector3d v_true_enu = pad_calib.R_true_from_ekf_enu * v_ekf_enu;

  const Eigen::Vector3d omega_flu = frd_to_flu_vec(raw_omega_frd_rad_s);
  const Eigen::Vector3d omega_cam_rdf =
      pad_calib.T_body_flu_cam_rdf_calibrated.rotationMatrix().transpose() * omega_flu;

  StampedPoseState s{};
  s.t_us = t_state_us;
  s.T_world_body = T_true_enu_body;
  s.T_world_cam = T_true_enu_cam;
  s.v_world_enu = v_true_enu;
  s.omega_cam_rdf = omega_cam_rdf;
  s.pos_std_m = pos_std_m;
  s.att_std_rad = att_std_rad;
  s.flags = PoseHeaderFlags::kPoseValid |
            (pad_calib.valid ? PoseHeaderFlags::kPadLocked : 0u) |
            (rtk_fixed ? PoseHeaderFlags::kRtkFixed : 0u);
  return s;
}

}  // namespace ar_fpv
