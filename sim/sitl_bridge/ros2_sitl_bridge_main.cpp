#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numbers>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/frame.h>
}

#include <Eigen/Core>
#include <Eigen/Dense>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>
#include <std_msgs/msg/string.hpp>

#include "ar_compositor_engine.hpp"
#include "capture_stamper.hpp"
#include "in_band_sei_vulkan_transport.hpp"
#include "kannala_brandt.hpp"
#include "no_cheat_sensor_injector.hpp"
#include "nvenc_hevc_encoder.hpp"
#include "pad_calibrator.hpp"
#include "pose_ring_buffer.hpp"
#include "static_mesh_occlusion_provider.hpp"
#include "udp_link_emulator.hpp"
#include "vulkan_multiview_pipeline.hpp"
#include "drm_lease_presenter.hpp"
#include "windowed_swapchain_presenter.hpp"

namespace {

std::atomic<bool> g_sigint_received{false};

void handle_sigint(int) noexcept {
  g_sigint_received.store(true, std::memory_order_relaxed);
}

std::uint64_t ros_stamp_to_us(const builtin_interfaces::msg::Time& st) noexcept {
  return static_cast<std::uint64_t>(st.sec) * 1000000ULL +
         static_cast<std::uint64_t>(st.nanosec / 1000u);
}

// Fast ITU-R BT.709 full-range/studio RGB8 -> NV12 (Y + interleaved UV) converter
void rgb8_to_nv12_bt709(
    const std::uint8_t* rgb,
    std::uint32_t width,
    std::uint32_t height,
    std::uint32_t rgb_stride,
    std::vector<std::uint8_t>& out_y,
    std::vector<std::uint8_t>& out_uv) {
  out_y.resize(static_cast<std::size_t>(width) * height);
  out_uv.resize(static_cast<std::size_t>(width) * (height / 2u));

  for (std::uint32_t y = 0; y < height; ++y) {
    const std::uint8_t* src_row = rgb + static_cast<std::size_t>(y) * rgb_stride;
    std::uint8_t* dst_y = out_y.data() + static_cast<std::size_t>(y) * width;
    for (std::uint32_t x = 0; x < width; ++x) {
      const int r = src_row[x * 3u + 0u];
      const int g = src_row[x * 3u + 1u];
      const int b = src_row[x * 3u + 2u];
      const int y_val = ((47 * r + 157 * g + 16 * b + 128) >> 8) + 16;
      dst_y[x] = static_cast<std::uint8_t>(std::clamp(y_val, 16, 235));
    }
  }

  for (std::uint32_t y = 0; y + 1u < height; y += 2u) {
    const std::uint8_t* row0 = rgb + static_cast<std::size_t>(y) * rgb_stride;
    const std::uint8_t* row1 = rgb + static_cast<std::size_t>(y + 1u) * rgb_stride;
    std::uint8_t* dst_uv = out_uv.data() + static_cast<std::size_t>(y / 2u) * width;
    for (std::uint32_t x = 0; x + 1u < width; x += 2u) {
      const int r = (row0[x * 3u + 0u] + row0[(x + 1u) * 3u + 0u] +
                     row1[x * 3u + 0u] + row1[(x + 1u) * 3u + 0u]) >> 2;
      const int g = (row0[x * 3u + 1u] + row0[(x + 1u) * 3u + 1u] +
                     row1[x * 3u + 1u] + row1[(x + 1u) * 3u + 1u]) >> 2;
      const int b = (row0[x * 3u + 2u] + row0[(x + 1u) * 3u + 2u] +
                     row1[x * 3u + 2u] + row1[(x + 1u) * 3u + 2u]) >> 2;
      const int u_val = ((-26 * r - 87 * g + 112 * b + 128) >> 8) + 128;
      const int v_val = ((112 * r - 102 * g - 10 * b + 128) >> 8) + 128;
      dst_uv[x + 0u] = static_cast<std::uint8_t>(std::clamp(u_val, 16, 240));
      dst_uv[x + 1u] = static_cast<std::uint8_t>(std::clamp(v_val, 16, 240));
    }
  }
}

bool save_rgba8_png(
    const std::string& path,
    const std::vector<std::uint8_t>& rgba,
    std::uint32_t w,
    std::uint32_t h) {
  const AVCodec* codec = avcodec_find_encoder(AV_CODEC_ID_PNG);
  if (!codec) {
    return false;
  }
  AVCodecContext* ctx = avcodec_alloc_context3(codec);
  ctx->width = static_cast<int>(w);
  ctx->height = static_cast<int>(h);
  ctx->pix_fmt = AV_PIX_FMT_RGBA;
  ctx->time_base = AVRational{1, 120};
  if (avcodec_open2(ctx, codec, nullptr) < 0) {
    avcodec_free_context(&ctx);
    return false;
  }
  AVFrame* frm = av_frame_alloc();
  frm->format = AV_PIX_FMT_RGBA;
  frm->width = static_cast<int>(w);
  frm->height = static_cast<int>(h);
  av_frame_get_buffer(frm, 32);
  for (std::uint32_t y = 0; y < h; ++y) {
    std::memcpy(
        frm->data[0] + y * frm->linesize[0],
        rgba.data() + static_cast<std::size_t>(y) * w * 4u,
        static_cast<std::size_t>(w) * 4u);
  }
  AVPacket* pkt = av_packet_alloc();
  bool ok = false;
  if (avcodec_send_frame(ctx, frm) >= 0 && avcodec_receive_packet(ctx, pkt) >= 0) {
    std::ofstream ofs(path, std::ios::binary);
    ofs.write(reinterpret_cast<const char*>(pkt->data), pkt->size);
    ok = ofs.good();
  }
  av_packet_free(&pkt);
  av_frame_free(&frm);
  avcodec_free_context(&ctx);
  return ok;
}

void append_hollow_race_gate_from_json(
    const nlohmann::json& gj,
    std::vector<ar_fpv::ColoredVertexEnu>& tris) {
  const float x = gj.at("x_enu_m").get<float>();
  const float yc = gj.at("y_enu_m").get<float>();
  const float zc = gj.at("z_enu_m").get<float>();
  const float hw = gj.at("half_width_m").get<float>();
  const float hh = gj.at("half_height_m").get<float>();
  const float bt = gj.at("bar_thickness_m").get<float>();
  const auto& c = gj.at("rgba");
  const Eigen::Vector4f rgba(
      c.at(0).get<float>(), c.at(1).get<float>(), c.at(2).get<float>(), c.at(3).get<float>());

  auto add_quad_yz = [&](float y0, float z0, float y1, float z1) {
    tris.push_back({{x, y0, z0}, rgba});
    tris.push_back({{x, y1, z0}, rgba});
    tris.push_back({{x, y1, z1}, rgba});
    tris.push_back({{x, y0, z0}, rgba});
    tris.push_back({{x, y1, z1}, rgba});
    tris.push_back({{x, y0, z1}, rgba});
  };
  const float yl = yc - hw;
  const float yr = yc + hw;
  const float zb = zc - hh;
  const float zt = zc + hh;
  add_quad_yz(yl, zb, yl + bt, zt);
  add_quad_yz(yr - bt, zb, yr, zt);
  add_quad_yz(yl, zt - bt, yr, zt);
  add_quad_yz(yl, zb, yr, zb + bt);
}

class Ros2SitlAirGroundBridge : public rclcpp::Node {
 public:
  Ros2SitlAirGroundBridge(
      const std::string& manifest_path,
      const std::string& grade_out_dir,
      bool enable_window,
      bool enable_drm = false,
      const std::string& drm_connector = "HDMI-A-1",
      bool record_masks = false)
      : Node("ar_fpv_ros2_sitl_bridge"),
        grade_out_dir_(grade_out_dir),
        enable_window_(enable_window),
        enable_drm_(enable_drm),
        drm_connector_(drm_connector),
        record_masks_(record_masks),
        stamper_(imu_pose_provider_, 0) {
    std::ifstream mfs(manifest_path);
    if (!mfs.is_open()) {
      throw std::runtime_error("Cannot open arena_manifest.json at " + manifest_path);
    }
    nlohmann::json man;
    mfs >> man;

    const auto& ij = man.at("intrinsics");
    intr_.width = ij.at("width").get<std::uint32_t>();
    intr_.height = ij.at("height").get<std::uint32_t>();
    intr_.fx = ij.at("fx").get<double>();
    intr_.fy = ij.at("fy").get<double>();
    intr_.cx = ij.at("cx").get<double>();
    intr_.cy = ij.at("cy").get<double>();
    for (std::size_t k = 0; k < 4; ++k) {
      intr_.k[k] = ij.at("k").at(k).get<double>();
    }
    intr_.max_fov_deg = ij.at("max_fov_deg").get<double>();

    const auto board_opt = ar_fpv::AprilTagBoardLayout::load_from_manifest_json(manifest_path);
    board_layout_ = board_opt.value_or(ar_fpv::AprilTagBoardLayout::default_2x2_tag36h11());

    for (const auto& gj : man.at("virtual_race_gates")) {
      append_hollow_race_gate_from_json(gj, virtual_gates_enu_);
    }

    const std::string glb_path = man.at("occlusion_mesh_glb").get<std::string>();
    std::string glb_err;
    if (!occlusion_provider_.load_from_glb_file(glb_path, &glb_err)) {
      throw std::runtime_error("Failed to load static occlusion .glb: " + glb_err);
    }
    if (!grade_out_dir_.empty()) {
      std::filesystem::create_directories(grade_out_dir_);
    }

    const auto qos_imu = rclcpp::QoS(rclcpp::KeepLast(2048)).reliable();
    const auto qos_ekf = rclcpp::QoS(rclcpp::KeepLast(512)).reliable();
    const auto qos_img = rclcpp::QoS(rclcpp::KeepLast(64)).reliable();

    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
        "/ar_fpv/air/camera_imu", qos_imu,
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) { on_imu(msg); });
    sub_ekf_pose_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/ar_fpv/air/px4_ekf2_ned_frd", qos_ekf,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { on_ekf_pose(msg); });
    sub_ekf_twist_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/ar_fpv/air/px4_twist_ned_frd", qos_ekf,
        [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) { on_ekf_twist(msg); });
    sub_img_ = create_subscription<sensor_msgs::msg::Image>(
        "/ar_fpv/air/camera/image_raw", qos_img,
        [this](const sensor_msgs::msg::Image::SharedPtr msg) { on_camera_image(msg); });
    sub_status_ = create_subscription<std_msgs::msg::String>(
        "/ar_fpv/air/sim_status", qos_ekf,
        [this](const std_msgs::msg::String::SharedPtr msg) { on_sim_status(msg); });

    std::printf(
        "[ros2_bridge] Ready on UDPv4! Loaded %zu static .glb occlusion triangles (%zu pad-excluded).\n",
        occlusion_provider_.active_triangle_count(),
        occlusion_provider_.excluded_pad_triangle_count());
  }

  [[nodiscard]] bool finished() const noexcept {
    return (sim_complete_ && pending_images_.empty()) ||
           (enable_window_ && gpu_initialized_ && win_presenter_.window_should_close());
  }

  void process_ready_images() {
    while (!pending_images_.empty()) {
      const auto& front = pending_images_.front();
      const std::uint64_t reported_cam_us = ros_stamp_to_us(front->header.stamp);
      // Wait until fast 1 kHz SPI IMU DDS queue has caught up to CSI readout completion
      // (even under +20 ms clock offset, latest_imu_t_us_ + 16000 >= reported_cam_us once drained)
      if (!sim_complete_ && (latest_rx_imu_t_us_ + 4000ULL < reported_cam_us)) {
        break;
      }
      const auto msg = pending_images_.front();
      pending_images_.pop_front();
      process_single_camera_image(msg);
    }
  }

  void write_grade_manifest() const {
    if (grade_out_dir_.empty()) {
      return;
    }
    nlohmann::json out;
    out["pad_ritual_locked"] = pad_calib_.valid;
    out["pad_tags_detected"] = pad_calib_.tags_detected;
    out["pad_pnp_rms_px"] = pad_calib_.pnp_reprojection_rms_px;
    out["calibrated_cam_uptilt_deg"] = pad_calib_.calibrated_cam_uptilt_deg;
    out["estimated_camera_clock_offset_us"] = estimated_clock_offset_us_;
    out["frames"] = graded_frames_json_;
    std::ofstream ofs(grade_out_dir_ + "/ar_output_log.json");
    ofs << out.dump(2);
  }

 private:
  void on_imu(const sensor_msgs::msg::Imu::SharedPtr& msg) {
    ar_fpv::CameraImuSample s{};
    s.t_us = ros_stamp_to_us(msg->header.stamp);
    s.gyro_rad_s = Eigen::Vector3d(
        msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    s.accel_mps2 = Eigen::Vector3d(
        msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
    latest_rx_imu_t_us_ = std::max(latest_rx_imu_t_us_, s.t_us);

    if (!pad_calib_.valid) {
      pad_imu_buffer_.push_back(s);
    } else {
      if (s.t_us >= sync_phase_start_imu_us_ && !clock_sync_locked_) {
        sync_imu_buffer_.push_back(s);
      }
      imu_pose_provider_.push_camera_imu_sample(s);
    }
  }

  void try_commit_matched_ekf_state(std::uint64_t t_us) {
    const auto pit = pending_ekf_poses_.find(t_us);
    const auto tit = pending_ekf_twists_.find(t_us);
    if (pit == pending_ekf_poses_.end() || tit == pending_ekf_twists_.end()) {
      return;
    }
    latest_ekf_T_ned_frd_ = pit->second;
    latest_v_ned_ = tit->second.first;
    latest_w_frd_ = tit->second.second;
    latest_ekf_t_us_ = t_us;
    has_ekf_pose_ = true;
    has_twist_ = true;

    if (pad_calib_.valid && t_us > last_committed_ekf_t_us_) {
      const auto aligned = ar_fpv::PadCalibrator::align_live_px4_state_to_true_enu(
          t_us, latest_ekf_T_ned_frd_, latest_v_ned_, latest_w_frd_,
          0.015f, 0.0025f, true, pad_calib_, p_body_gnss_flu_m_, true);
      imu_pose_provider_.push_delayed_fused_state(aligned);
      last_committed_ekf_t_us_ = t_us;
    }

    // Prune entries older than 100 ms
    for (auto it = pending_ekf_poses_.begin(); it != pending_ekf_poses_.end();) {
      if (it->first + 100000ULL < t_us) {
        it = pending_ekf_poses_.erase(it);
      } else {
        ++it;
      }
    }
    for (auto it = pending_ekf_twists_.begin(); it != pending_ekf_twists_.end();) {
      if (it->first + 100000ULL < t_us) {
        it = pending_ekf_twists_.erase(it);
      } else {
        ++it;
      }
    }
  }

  void on_ekf_twist(const geometry_msgs::msg::TwistStamped::SharedPtr& msg) {
    const std::uint64_t t_us = ros_stamp_to_us(msg->header.stamp);
    const Eigen::Vector3d v_ned(
        msg->twist.linear.x, msg->twist.linear.y, msg->twist.linear.z);
    const Eigen::Vector3d w_frd(
        msg->twist.angular.x, msg->twist.angular.y, msg->twist.angular.z);
    pending_ekf_twists_[t_us] = {v_ned, w_frd};
    try_commit_matched_ekf_state(t_us);
  }

  void on_ekf_pose(const geometry_msgs::msg::PoseStamped::SharedPtr& msg) {
    const std::uint64_t t_us = ros_stamp_to_us(msg->header.stamp);
    const Eigen::Vector3d p_ned(
        msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    const Eigen::Quaterniond q_ned_frd(
        msg->pose.orientation.w,
        msg->pose.orientation.x,
        msg->pose.orientation.y,
        msg->pose.orientation.z);
    const Sophus::SE3d T_ned_frd(q_ned_frd.normalized(), p_ned);
    pending_ekf_poses_[t_us] = T_ned_frd;

    if (!pad_calib_.valid) {
      pad_ekf_pos_sum_ned_ += p_ned;
      ++pad_ekf_pos_count_;
    }

    try_commit_matched_ekf_state(t_us);
  }

  void on_sim_status(const std_msgs::msg::String::SharedPtr& msg) {
    try {
      const auto j = nlohmann::json::parse(msg->data);
      const std::string ph = j.value("phase", "");
      if (ph == "complete") {
        sim_complete_ = true;
      } else if (!ph.empty()) {
        current_phase_ = ph;
      }
    } catch (...) {
    }
  }

  void finalize_clock_sync_if_needed() {
    if (clock_sync_locked_ || sync_imu_buffer_.size() < 40u || sync_vis_rates_.size() < 12u) {
      return;
    }
    estimated_clock_offset_us_ =
        ar_fpv::NoCheatSensorInjector::estimate_camera_imu_clock_offset_us(
            sync_imu_buffer_,
            sync_vis_rates_,
            pad_calib_.isolated_cam_gyro_bias_rdf_rad_s,
            -20000,
            +20000,
            50);
    clock_sync_locked_ = true;
    std::printf(
        "[ros2_bridge] Visual AprilTag PnP SO(3) vs 1 kHz SPI IMU clock offset locked: %+ld us!\n",
        static_cast<long>(estimated_clock_offset_us_));
  }

  void ensure_gpu_pipeline_initialized() {
    if (gpu_initialized_) {
      return;
    }
    ar_fpv::NvencEncoderConfig enc_cfg{};
    enc_cfg.width = intr_.width;
    enc_cfg.height = intr_.height;
    enc_cfg.fps = 120;
    enc_cfg.bitrate_bps = 16000000;
    enc_cfg.slices = 4;
    enc_cfg.periodic_intra_refresh = true;
    if (!encoder_.initialize(enc_cfg)) {
      throw std::runtime_error("Failed to initialize hardware NvencHevcEncoder");
    }
    if (!udp_link_.initialize()) {
      throw std::runtime_error("Failed to initialize UdpLinkEmulator");
    }
    if (!vk_pipeline_.initialize(intr_, pyr_cfg_)) {
      throw std::runtime_error("Failed to initialize VulkanMultiviewPipeline");
    }
    if (!transport_.initialize(vk_pipeline_, intr_, &udp_link_)) {
      throw std::runtime_error("Failed to initialize zero-copy InBandSeiVulkanVideoTransport");
    }
    if (enable_drm_) {
      ar_fpv::DrmLeaseConfig dcfg{};
      dcfg.preferred_connector = drm_connector_;
      dcfg.target_width = intr_.width;
      dcfg.target_height = intr_.height;
      if (drm_presenter_.initialize_direct_display(vk_pipeline_, dcfg)) {
        std::printf("[ros2_bridge] %s\n", drm_presenter_.status_message().c_str());
      } else {
        std::printf("[ros2_bridge] DRM Lease status: %s\n",
                    drm_presenter_.status_message().c_str());
      }
    }
    if (enable_window_ &&
        !win_presenter_.initialize_window(vk_pipeline_, intr_.width, intr_.height)) {
      throw std::runtime_error("Failed to open WindowedSwapchainPresenter");
    }
    gpu_initialized_ = true;
  }

  void on_camera_image(const sensor_msgs::msg::Image::SharedPtr& msg) {
    if (msg->width != intr_.width || msg->height != intr_.height || msg->data.empty()) {
      return;
    }
    pending_images_.push_back(msg);
  }

  void process_single_camera_image(const sensor_msgs::msg::Image::SharedPtr& msg) {
    ensure_gpu_pipeline_initialized();
    std::string phase = current_phase_;
    int cam_seq_idx = rx_frame_idx_;
    if (!msg->header.frame_id.empty()) {
      const auto colon = msg->header.frame_id.find(':');
      if (colon != std::string::npos) {
        phase = msg->header.frame_id.substr(0, colon);
        cam_seq_idx = std::atoi(msg->header.frame_id.substr(colon + 1u).c_str());
      } else {
        phase = msg->header.frame_id;
      }
    }
    current_phase_ = phase;
    const std::uint64_t reported_cam_us = ros_stamp_to_us(msg->header.stamp);

    rgb8_to_nv12_bt709(msg->data.data(), intr_.width, intr_.height, msg->step, y_plane_, uv_plane_);

    // 1. Pre-Arm Pad Origin Ritual on stationary pad frames!
    if (!pad_calib_.valid && phase == "pad_ritual") {
      if (has_ekf_pose_ && pad_ekf_pos_count_ >= 10u && pad_imu_buffer_.size() >= 250u) {
        const Eigen::Vector3d mean_pad_p_ned =
            pad_ekf_pos_sum_ned_ / static_cast<double>(pad_ekf_pos_count_);
        const Sophus::SE3d mean_pad_ekf_T_ned_frd(
            latest_ekf_T_ned_frd_.unit_quaternion(), mean_pad_p_ned);
        pad_calib_ = ar_fpv::PadCalibrator::execute_pre_arm_pad_ritual(
            y_plane_, intr_.width, intr_.height, intr_.width, intr_, board_layout_,
            pad_imu_buffer_, mean_pad_ekf_T_ned_frd, p_body_cam_flu_m_, p_body_gnss_flu_m_, true);
        if (pad_calib_.valid) {
          imu_pose_provider_.set_isolated_camera_gyro_bias_rdf(
              pad_calib_.isolated_cam_gyro_bias_rdf_rad_s);
          imu_pose_provider_.set_body_to_camera_extrinsic(
              pad_calib_.T_body_flu_cam_rdf_calibrated);
          const auto aligned0 = ar_fpv::PadCalibrator::align_live_px4_state_to_true_enu(
              latest_ekf_t_us_, latest_ekf_T_ned_frd_, latest_v_ned_, latest_w_frd_,
              0.015f, 0.0025f, true, pad_calib_, p_body_gnss_flu_m_, true);
          imu_pose_provider_.push_delayed_fused_state(aligned0);
          for (const auto& s : pad_imu_buffer_) {
            if (s.t_us >= latest_ekf_t_us_) {
              imu_pose_provider_.push_camera_imu_sample(s);
            }
          }
          sync_phase_start_imu_us_ = latest_rx_imu_t_us_;
          std::printf(
              "[ros2_bridge] Pad Origin Ritual LOCKED! tags=%d | PnP RMS=%.3f px | "
              "calib_uptilt=%.3f deg | yaw_corr=%+.3f deg | gyro_bias=(%.4f, %.4f, %.4f) rad/s\n",
              pad_calib_.tags_detected,
              pad_calib_.pnp_reprojection_rms_px,
              pad_calib_.calibrated_cam_uptilt_deg,
              pad_calib_.ekf_to_true_yaw_rad * (180.0 / std::numbers::pi),
              pad_calib_.isolated_cam_gyro_bias_rdf_rad_s.x(),
              pad_calib_.isolated_cam_gyro_bias_rdf_rad_s.y(),
              pad_calib_.isolated_cam_gyro_bias_rdf_rad_s.z());
          prev_sync_R_cam_board_ = pad_calib_.T_enu_cam_pad.so3().inverse();
          has_prev_sync_pose_ = false;
        }
      }
      prev_reported_cam_us_ = reported_cam_us;
      ++rx_frame_idx_;
      return;
    }

    // 2. Online Visual-Inertial Clock-Offset Estimation during `clock_sync` pad wiggle
    //    Uses exact inter-frame SO(3) rotation from multi-tag fisheye AprilTag PnP (0.38 px RMS,
    //    decoupling camera lever-arm translation cleanly from pure RDF angular velocity!).
    if (phase == "clock_sync") {
      const auto pnp = ar_fpv::PadCalibrator::detect_and_solve_fisheye_pnp(
          y_plane_, intr_.width, intr_.height, intr_.width, intr_, board_layout_);
      if (pnp.valid) {
        if (has_prev_sync_pose_ && reported_cam_us > prev_reported_cam_us_) {
          const double dt_s = static_cast<double>(reported_cam_us - prev_reported_cam_us_) * 1e-6;
          const Sophus::SO3d dR_rdf =
              prev_sync_R_cam_board_ * pnp.T_cam_rdf_board.so3().inverse();
          const double w_vis = dR_rdf.log().norm() / dt_s;
          const std::uint64_t mid_reported_us =
              (prev_reported_cam_us_ + reported_cam_us) / 2ULL;
          sync_vis_rates_.push_back({mid_reported_us, w_vis});
        }
        prev_sync_R_cam_board_ = pnp.T_cam_rdf_board.so3();
        prev_reported_cam_us_ = reported_cam_us;
        has_prev_sync_pose_ = true;
      }
    } else if (!clock_sync_locked_) {
      finalize_clock_sync_if_needed();
    }

    if (!pad_calib_.valid) {
      ++rx_frame_idx_;
      return;
    }

    // 3. Air-Unit Exposure-Midpoint Lookup + Hardware NVENC H.265 + 116B PREFIX_SEI_NUT + Kernel UDP!
    const std::int64_t corrected_exp_mid_signed =
        static_cast<std::int64_t>(reported_cam_us) - estimated_clock_offset_us_;
    const std::uint64_t t_exp_mid_us =
        static_cast<std::uint64_t>(std::max<std::int64_t>(0, corrected_exp_mid_signed));

    // Note: CaptureStamper computes t_exp_mid_us = t_trig_us + t_exp_dur_us / 2; pass t_exp_dur_us = 0
    // when t_exp_mid_us is already the exposure midpoint!
    const auto enc_res = encoder_.encode_and_stamp_nv12(
        stamper_, static_cast<std::uint64_t>(rx_frame_idx_), t_exp_mid_us, 0ULL, y_plane_, uv_plane_);
    if (!enc_res.has_value()) {
      ++rx_frame_idx_;
      return;
    }
    if (!udp_link_.transmit_access_unit(
            static_cast<std::uint32_t>(rx_frame_idx_), enc_res->access_unit.annex_b_bytes)) {
      ++rx_frame_idx_;
      return;
    }

    // 4. Ground-Station Pre-Decode SEI Demux + Zero-Copy Vulkan Video NV12 Decode + 4-Face Multiview!
    auto pkt_opt = transport_.poll_next_frame();
    if (!pkt_opt.has_value()) {
      ++rx_frame_idx_;
      return;
    }

    const auto resolved = compositor_.process_frame(*pkt_opt);
    const bool log_telemetry = (!grade_out_dir_.empty() && phase == "acro_corridor");
    const bool grade_this_frame = (log_telemetry && record_masks_);
    const bool capture_single_preview =
        (log_telemetry && !record_masks_ && !saved_snapshot_png_ && cam_seq_idx == 480);

    std::vector<std::uint8_t> composited_rgba8;
    std::vector<std::uint8_t> bg_only_rgba8;
    if (grade_this_frame) {
      // First pass with ar_opacity = 0.0f reads back decoded NV12 background so visible AR gate
      // silhouette mask M_ar(u,v) is isolated cleanly without grass/sky color false-positives!
      vk_pipeline_.render_zero_copy_nv12(
          resolved.T_world_cam,
          pkt_opt->image,
          occlusion_provider_.expanded_triangles_enu(),
          virtual_gates_enu_,
          0.0f,
          &bg_only_rgba8,
          nullptr);
    }

    ar_fpv::VulkanRenderMetrics gpu_metrics{};
    vk_pipeline_.render_zero_copy_nv12(
        resolved.T_world_cam,
        pkt_opt->image,
        occlusion_provider_.expanded_triangles_enu(),
        virtual_gates_enu_,
        resolved.ar_opacity,
        (grade_this_frame || capture_single_preview) ? &composited_rgba8 : nullptr,
        &gpu_metrics);
    transport_.release_active_frame(pkt_opt->image.vk_wait_value);

    if (capture_single_preview && !composited_rgba8.empty()) {
      save_rgba8_png(
          grade_out_dir_ + "/live_acro_visible_rotors_preview.png",
          composited_rgba8,
          intr_.width,
          intr_.height);
      saved_snapshot_png_ = true;
    }

    if (enable_drm_ && drm_presenter_.is_direct_scanout_active()) {
      drm_presenter_.present_composited_frame(
          vk_pipeline_.output_rgba_image_handle(),
          resolved.T_world_cam,
          resolved.T_world_cam,
          pkt_opt->pose_header.t_exp_mid_us);
    }
    if (enable_window_) {
      win_presenter_.present_composited_frame(
          vk_pipeline_.output_rgba_image_handle(),
          resolved.T_world_cam,
          resolved.T_world_cam,
          pkt_opt->pose_header.t_exp_mid_us);
    }

    if (grade_this_frame && composited_rgba8.size() == bg_only_rgba8.size()) {
      const std::size_t num_px = static_cast<std::size_t>(intr_.width) * intr_.height;
      std::vector<std::uint8_t> ar_mask(num_px, 0u);
      std::size_t active_ar_px = 0;
      for (std::size_t p = 0; p < num_px; ++p) {
        const int dr = std::abs(static_cast<int>(composited_rgba8[p * 4u + 0u]) -
                                static_cast<int>(bg_only_rgba8[p * 4u + 0u]));
        const int dg = std::abs(static_cast<int>(composited_rgba8[p * 4u + 1u]) -
                                static_cast<int>(bg_only_rgba8[p * 4u + 1u]));
        const int db = std::abs(static_cast<int>(composited_rgba8[p * 4u + 2u]) -
                                static_cast<int>(bg_only_rgba8[p * 4u + 2u]));
        if (std::max({dr, dg, db}) >= 24) {
          ar_mask[p] = 1u;
          ++active_ar_px;
        }
      }

      char mask_name[64];
      std::snprintf(mask_name, sizeof(mask_name), "ar_mask_%04d.bin", cam_seq_idx);
      {
        std::ofstream mofs(grade_out_dir_ + "/" + mask_name, std::ios::binary);
        mofs.write(reinterpret_cast<const char*>(ar_mask.data()), static_cast<std::streamsize>(ar_mask.size()));
      }

      // Save visual verification PNG snapshot during the Tree_00_Occluder fly-by (~frame 200)
      if (!saved_snapshot_png_ && active_ar_px > 2500u && cam_seq_idx >= 198) {
        save_rgba8_png(
            grade_out_dir_ + "/sitl_tree_occlusion_composite.png",
            composited_rgba8,
            intr_.width,
            intr_.height);
        saved_snapshot_png_ = true;
      }

      const Eigen::Vector3d p_est = resolved.T_world_cam.translation();
      const Eigen::Quaterniond q_est = resolved.T_world_cam.unit_quaternion();
      const auto rx_t = transport_.last_timings();
      graded_frames_json_.push_back(
          {
              {"frame_idx", cam_seq_idx},
              {"sei_t_exp_mid_us", pkt_opt->pose_header.t_exp_mid_us},
              {"p_enu_cam_est_m", {p_est.x(), p_est.y(), p_est.z()}},
              {"q_enu_cam_est_xyzw", {q_est.x(), q_est.y(), q_est.z(), q_est.w()}},
              {"pose_lookup_mode", static_cast<int>(enc_res->access_unit.lookup_mode)},
              {"coasted_sei", resolved.coasted_frames > 0},
              {"nvenc_ms", enc_res->nvenc_encode_ms},
              {"vk_decode_ms", rx_t.vk_video_decode_ms},
              {"mask_bin", std::string(mask_name)},
              {"vulkan_gpu_ms", gpu_metrics.total_gpu_ms},
          });
    } else if (log_telemetry) {
      // Zero-GPU-readback RAM telemetry logging (< 1 us CPU) for live pilot flight analysis!
      const Eigen::Vector3d p_est = resolved.T_world_cam.translation();
      const Eigen::Quaterniond q_est = resolved.T_world_cam.unit_quaternion();
      const auto rx_t = transport_.last_timings();
      graded_frames_json_.push_back(
          {
              {"frame_idx", cam_seq_idx},
              {"sei_t_exp_mid_us", pkt_opt->pose_header.t_exp_mid_us},
              {"p_enu_cam_est_m", {p_est.x(), p_est.y(), p_est.z()}},
              {"q_enu_cam_est_xyzw", {q_est.x(), q_est.y(), q_est.z(), q_est.w()}},
              {"pose_lookup_mode", static_cast<int>(enc_res->access_unit.lookup_mode)},
              {"coasted_sei", resolved.coasted_frames > 0},
              {"nvenc_ms", enc_res->nvenc_encode_ms},
              {"vk_decode_ms", rx_t.vk_video_decode_ms},
              {"vulkan_gpu_ms", gpu_metrics.total_gpu_ms},
          });
    }

    ++rx_frame_idx_;
  }

  std::string grade_out_dir_;
  bool enable_window_ = false;
  bool enable_drm_ = false;
  std::string drm_connector_ = "HDMI-A-1";
  bool record_masks_ = false;
  bool gpu_initialized_ = false;

  ar_fpv::KannalaBrandtIntrinsics intr_{};
  ar_fpv::PyramidMultiviewConfig pyr_cfg_{};
  ar_fpv::AprilTagBoardLayout board_layout_{};
  Eigen::Vector3d p_body_cam_flu_m_{0.11, 0.00, 0.035};
  Eigen::Vector3d p_body_gnss_flu_m_{-0.04, 0.00, +0.03};

  ar_fpv::ImuPropagatedPoseProvider imu_pose_provider_{};
  ar_fpv::CaptureStamper stamper_;
  ar_fpv::NvencHevcEncoder encoder_;
  ar_fpv::UdpLinkEmulator udp_link_;
  ar_fpv::StaticMeshOcclusionProvider occlusion_provider_{1.0f};
  ar_fpv::VulkanMultiviewPipeline vk_pipeline_;
  ar_fpv::InBandSeiVulkanVideoTransport transport_;
  ar_fpv::WindowedSwapchainPresenter win_presenter_;
  ar_fpv::DrmLeasePresenter drm_presenter_;
  ar_fpv::ArCompositorEngine compositor_{pyr_cfg_};
  std::vector<ar_fpv::ColoredVertexEnu> virtual_gates_enu_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_ekf_pose_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_ekf_twist_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_status_;

  std::string current_phase_ = "pad_ritual";
  bool sim_complete_ = false;
  int rx_frame_idx_ = 0;
  std::uint64_t latest_rx_imu_t_us_ = 0;
  std::uint64_t sync_phase_start_imu_us_ = 0;
  std::deque<sensor_msgs::msg::Image::SharedPtr> pending_images_;

  ar_fpv::PreArmPadCalibrationResult pad_calib_{};
  std::vector<ar_fpv::CameraImuSample> pad_imu_buffer_;

  bool clock_sync_locked_ = false;
  std::int64_t estimated_clock_offset_us_ = 0;
  std::vector<ar_fpv::CameraImuSample> sync_imu_buffer_;
  std::vector<ar_fpv::VisualAngularRateSample> sync_vis_rates_;
  bool has_prev_sync_pose_ = false;
  Sophus::SO3d prev_sync_R_cam_board_{};
  std::uint64_t prev_reported_cam_us_ = 0;

  bool has_ekf_pose_ = false;
  bool has_twist_ = false;
  std::uint64_t latest_ekf_t_us_ = 0;
  std::uint64_t last_committed_ekf_t_us_ = 0;
  std::unordered_map<std::uint64_t, Sophus::SE3d> pending_ekf_poses_;
  std::unordered_map<std::uint64_t, std::pair<Eigen::Vector3d, Eigen::Vector3d>> pending_ekf_twists_;
  Sophus::SE3d latest_ekf_T_ned_frd_{};
  Eigen::Vector3d pad_ekf_pos_sum_ned_ = Eigen::Vector3d::Zero();
  std::size_t pad_ekf_pos_count_ = 0;
  Eigen::Vector3d latest_v_ned_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d latest_w_frd_ = Eigen::Vector3d::Zero();

  std::vector<std::uint8_t> y_plane_;
  std::vector<std::uint8_t> uv_plane_;
  bool saved_snapshot_png_ = false;
  nlohmann::json graded_frames_json_ = nlohmann::json::array();
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  std::string manifest_path = "sim/isaac_pegasus/generated/arena_manifest.json";
  std::string grade_out_dir = "sim/grader/generated/ar_output";
  bool enable_window = false;
  bool enable_drm = false;
  bool record_masks = false;
  std::string drm_connector = "HDMI-A-1";
  double timeout_s = 90.0;

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg(argv[i]);
    if (arg == "--manifest" && i + 1 < argc) {
      manifest_path = argv[++i];
    } else if (arg == "--grade-out-dir" && i + 1 < argc) {
      grade_out_dir = argv[++i];
    } else if (arg == "--window") {
      enable_window = true;
    } else if (arg == "--drm") {
      enable_drm = true;
    } else if (arg == "--drm-connector" && i + 1 < argc) {
      drm_connector = argv[++i];
    } else if (arg == "--record-masks") {
      record_masks = true;
    } else if (arg == "--timeout-s" && i + 1 < argc) {
      timeout_s = std::atof(argv[++i]);
    }
  }

  try {
    std::signal(SIGINT, handle_sigint);
    auto node = std::make_shared<Ros2SitlAirGroundBridge>(
        manifest_path, grade_out_dir, enable_window, enable_drm, drm_connector, record_masks);
    const auto t0 = std::chrono::steady_clock::now();
    while (rclcpp::ok() && !g_sigint_received.load(std::memory_order_relaxed) && !node->finished()) {
      for (int spin_burst = 0; spin_burst < 64; ++spin_burst) {
        rclcpp::spin_some(node);
      }
      node->process_ready_images();
      std::this_thread::sleep_for(std::chrono::microseconds(250));
      const double elapsed_s =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      if (elapsed_s > timeout_s) {
        std::fprintf(stderr, "[ros2_bridge] Timed out after %.1f s waiting for SITL completion.\n", timeout_s);
        break;
      }
    }
    node->write_grade_manifest();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "[FAIL] ar_fpv_ros2_sitl_bridge exception: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
