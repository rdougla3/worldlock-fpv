#!/usr/bin/env python3
"""
Milestone 3 (Tasks 3.3, 3.4 & 3.6): No-Cheat Outdoor SITL Simulator Node
(NVIDIA Isaac Sim 6.0.1 + Pegasus Simulator 6.0 + ROS 2 Jazzy UDPv4).

Enforces all Milestone 3 guardrails:
  1. Renderer pinned strictly to `RTX - Real-Time` (`RaytracedLighting`) for 12 GB VRAM safety.
  2. Publishes ONLY perturbed no-cheat sensor streams over ROS 2 Jazzy `UDPv4`:
       - `/ar_fpv/air/camera_imu` (`sensor_msgs/msg/Imu` @ 1 kHz in cam RDF with isolated turn-on bias + noise)
       - `/ar_fpv/air/px4_ekf2_ned_frd` (`geometry_msgs/msg/PoseStamped` @ 200 Hz, 10 ms delayed, PX4 NED/FRD,
         corrupted by +3.4 deg initial pad yaw error, datum offset, and 5.0 cm GNSS antenna lever arm)
       - `/ar_fpv/air/px4_twist_ned_frd` (`geometry_msgs/msg/TwistStamped` @ 200 Hz in PX4 NED/FRD)
       - `/ar_fpv/air/camera/image_raw` (`sensor_msgs/msg/Image` `rgb8` 1280x720, stamped with +8.0 ms
         perturbed camera clock offset!)
       - `/ar_fpv/air/sim_status` (`std_msgs/msg/String` lifecycle phase JSON — zero GT poses/timestamps)
  3. Writes hidden zero-latency ground-truth camera poses & RTX Euclidean ray-depth maps (`distance_to_camera`)
     exclusively to `--gt-out-dir` for post-run evaluation by `ar_fpv_sitl_grader`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

# Ensure local imports from sim/isaac_pegasus work regardless of cwd
THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from outdoor_arena_builder import (
    ARENA_TREES,
    VIRTUAL_RACE_GATES,
    build_adaptive_arena_geometry_enu,
    calibration_board_spec,
    compute_usd_camera_pose_from_enu_rdf,
    configure_fpv_fisheye_camera,
    default_fisheye_intrinsics,
    export_binary_glb_enu,
    generate_calibration_board_png,
    populate_isaac_usd_stage,
)


def smoothstep5(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def scripted_body_pose_enu_flu(t_s: float) -> Tuple[np.ndarray, np.ndarray]:
    """
    Smooth C^2 4-stage flight trajectory in canonical local ENU (world) / FLU (body):
      - Stage 1 [0.00, 0.40] s (`pad_ritual`): Stationary on Launch Pad (0, 0, 0.105) facing East
        so camera at (0.11, 0.0, 0.14) views the 4-tag surveyed vertical AprilTag board.
      - Stage 2 [0.40, 1.05] s (`clock_sync`): Pure in-place rotational sync wiggle (~230 deg/s roll)
        with zero translation so raw-pixel SO(3) Lucas-Kanade vs 1 kHz SPI IMU locks +8.0 ms offset.
      - Stage 3 [1.05, 1.45] s (`takeoff_transit`): Smooth C^2 climb into tree corridor entry.
      - Stage 4 [1.45, 2.95] s (`acro_corridor`): East tree-corridor pass (x: 8.5 -> 29.0 m) combining
        tree-trunk occlusion of Virtual Gates 0 & 1 with 404 deg/s peak acro snap-rolls!
    """
    from scipy.spatial.transform import Rotation

    p_pad = np.array([0.0, 0.0, 0.105], dtype=np.float64)
    if t_s <= 0.40:
        return p_pad, np.eye(3, dtype=np.float64)

    if t_s <= 1.05:
        u = (t_s - 0.40) / 0.65
        env = math.sin(math.pi * u) ** 2
        dt = t_s - 0.40
        roll = env * 0.24 * math.sin(2.0 * math.pi * 2.6 * dt)
        pitch = env * 0.10 * math.sin(2.0 * math.pi * 1.8 * dt)
        R = Rotation.from_euler("ZYX", [0.0, pitch, roll], degrees=False).as_matrix()
        return p_pad, R

    if t_s <= 1.45:
        u = (t_s - 1.05) / 0.40
        s = smoothstep5(u)
        h11 = (-3.0 * (u**5)) + (7.0 * (u**4)) - (4.0 * (u**3))
        p_entry = np.array([8.5, +0.28, 2.22], dtype=np.float64)
        v_entry = np.array([20.5 / 1.50, 0.0, (2.0 * math.pi * 0.14) / 1.50], dtype=np.float64)
        pos = (1.0 - s) * p_pad + s * p_entry + (0.40 * h11) * v_entry
        R = Rotation.from_euler("ZYX", [0.0, -0.28 * s, 0.0], degrees=False).as_matrix()
        return pos, R

    # Stage 4: Collision-free East tree-corridor pass (x: 8.5 -> 29.0 m, clearance >= 1.1 m from trunks!)
    # Weaves smoothly through y in [+0.28 -> -0.28] m so Tree_00 (y=-0.82) occludes the left side of Gate 0
    # and Tree_01 (y=+0.82) occludes the right side of Gate 1 while executing 406 deg/s acro snap-rolls!
    tau = max(0.0, min(1.50, t_s - 1.45))
    u = tau / 1.50
    x = 8.5 + 20.5 * u
    y = +0.28 * math.cos(math.pi * u)
    z = 2.22 + 0.14 * math.sin(2.0 * math.pi * u)
    pos = np.array([x, y, z], dtype=np.float64)

    # 400 deg/s (~7.05 rad/s) peak acro snap-roll with smooth C^1 sin^2 ramp-in over 0.40 s
    ramp = min(1.0, tau / 0.40)
    env = math.sin(0.5 * math.pi * ramp) ** 2
    w_acro = 2.0 * math.pi * 1.60
    roll = env * 0.702 * math.sin(w_acro * tau)
    pitch = -0.28 + env * 0.11 * math.sin(0.75 * w_acro * tau)
    yaw = 0.08 * math.sin(math.pi * u)
    R = Rotation.from_euler("ZYX", [yaw, pitch, roll], degrees=False).as_matrix()
    return pos, R


def evaluate_kinematics_enu_flu(t_us: int) -> Dict[str, object]:
    """Computes exact C^2 position, velocity, acceleration, and body FLU angular velocity via central differences."""
    from scipy.spatial.transform import Rotation

    t_s = t_us * 1e-6
    eps = 5e-4  # 2*eps = 1.0 ms matches 1 kHz MEMS anti-alias integration period!
    p0, R0 = scripted_body_pose_enu_flu(t_s)
    pp, Rp = scripted_body_pose_enu_flu(t_s + eps)
    pm, Rm = scripted_body_pose_enu_flu(t_s - eps)

    v_enu = (pp - pm) / (2.0 * eps)
    a_enu = (pp - 2.0 * p0 + pm) / (eps * eps)
    omega_flu = Rotation.from_matrix(Rm.T @ Rp).as_rotvec() / (2.0 * eps)
    return {
        "t_us": t_us,
        "p_enu": p0,
        "R_enu_flu": R0,
        "v_enu": v_enu,
        "a_enu": a_enu,
        "omega_flu": omega_flu,
    }


def build_T_flu_rdf(p_flu: np.ndarray, uptilt_deg: float) -> Tuple[np.ndarray, np.ndarray]:
    from scipy.spatial.transform import Rotation

    R_flu_rdf_zero = np.array(
        [
            [0.0, 0.0, 1.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
        ],
        dtype=np.float64,
    )
    R_up = Rotation.from_rotvec([math.radians(uptilt_deg), 0.0, 0.0]).as_matrix()
    return p_flu.copy(), R_flu_rdf_zero @ R_up


def main() -> None:
    parser = argparse.ArgumentParser(description="Run AR FPV Milestone 3 No-Cheat Outdoor SITL (Isaac Sim 6.0.1)")
    parser.add_argument(
        "--arena-dir",
        type=Path,
        default=THIS_DIR / "generated",
        help="Directory for outdoor arena .glb, AprilTag board texture, and arena_manifest.json",
    )
    parser.add_argument(
        "--gt-out-dir",
        type=Path,
        default=THIS_DIR.parent / "grader" / "generated" / "hidden_gt",
        help="Hidden ground-truth output directory (read ONLY post-run by ar_fpv_sitl_grader)",
    )
    parser.add_argument(
        "--rtk-mode",
        choices=["fixed", "multipath", "dropout"],
        default="fixed",
        help="Single-antenna RTK condition (fixed=1.2 cm, multipath=tree wander, dropout=GNSS outage)",
    )
    parser.add_argument("--fps", type=int, default=120, help="Simulated global-shutter FPV camera frame rate")
    parser.add_argument("--gui", action="store_true", help="Open Isaac Sim 6.0.1 viewport GUI")
    parser.add_argument(
        "--wait-subscriber-s",
        type=float,
        default=15.0,
        help="Max seconds to wait for C++20 ROS 2 Jazzy Air Unit subscriber discovery over UDPv4",
    )
    parser.add_argument(
        "--ready-file",
        type=Path,
        default=None,
        help="Optional sentinel file touched once SimulationApp RTX renderer + ROS 2 Jazzy publisher are ready",
    )
    args = parser.parse_args()

    os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")

    # Ensure arena artifacts (.glb + tag36h11 PNG + manifest) are up to date
    args.arena_dir.mkdir(parents=True, exist_ok=True)
    args.gt_out_dir.mkdir(parents=True, exist_ok=True)
    board_png = args.arena_dir / "calibration_board_tag36h11.png"
    glb_path = args.arena_dir / "outdoor_arena_occlusion.glb"
    manifest_path = args.arena_dir / "arena_manifest.json"

    board_spec = generate_calibration_board_png(board_png, tex_px=2048)
    verts_enu, tris, mesh_stats = build_adaptive_arena_geometry_enu()
    glb_info = export_binary_glb_enu(glb_path, verts_enu, tris)
    intr = default_fisheye_intrinsics(mode_1080p=False)

    manifest = {
        "coordinate_frame": "ENU_meters",
        "intrinsics": intr,
        "calibration_board": board_spec,
        "calibration_board_texture_png": str(board_png),
        "occlusion_mesh_glb": str(glb_path),
        "occlusion_mesh_stats": {**mesh_stats, **glb_info},
        "trees": [t.__dict__ for t in ARENA_TREES],
        "virtual_race_gates": list(VIRTUAL_RACE_GATES),
    }
    with open(manifest_path, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)

    from isaacsim import SimulationApp

    sim_app = SimulationApp(
        {
            "headless": not args.gui,
            "renderer": "RaytracedLighting",  # Mandatory RTX - Real-Time VRAM guardrail
            "anti_aliasing": 3,
            "width": int(intr["width"]),
            "height": int(intr["height"]),
        }
    )

    try:
        from isaacsim.core.experimental.utils.app import enable_extension

        enable_extension("isaacsim.ros2.bridge")
        sim_app.update()

        import omni.timeline
        import omni.usd
        import rclpy
        from builtin_interfaces.msg import Time as RosTime
        from geometry_msgs.msg import PoseStamped, TwistStamped
        from isaacsim.sensors.camera.camera import Camera
        from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
        from pxr import Gf, Sdf, UsdGeom
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from scipy.spatial.transform import Rotation
        from sensor_msgs.msg import Image as RosImage
        from sensor_msgs.msg import Imu as RosImu
        from std_msgs.msg import String as RosString

        pg = PegasusInterface()
        pg.initialize_world()

        stage = omni.usd.get_context().get_stage()
        populate_isaac_usd_stage(stage, board_png, verts_enu, tris)

        # Visual 5" FPV airframe body (kept strictly outside camera forward FOV)
        drone_xf = UsdGeom.Xform.Define(stage, "/World/FpvQuadBody")
        chassis = UsdGeom.Cube.Define(stage, "/World/FpvQuadBody/CarbonChassis")
        chassis.CreateSizeAttr(1.0)
        c_xf = UsdGeom.Xformable(chassis.GetPrim())
        c_xf.ClearXformOpOrder()
        c_xf.AddTranslateOp().Set(Gf.Vec3d(-0.04, 0.0, 0.0))
        c_xf.AddScaleOp().Set(Gf.Vec3f(0.22, 0.16, 0.04))
        UsdGeom.PrimvarsAPI(chassis).CreatePrimvar(
            "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
        ).Set([Gf.Vec3f(0.12, 0.12, 0.14)])

        drone_xformable = UsdGeom.Xformable(drone_xf.GetPrim())
        drone_xformable.ClearXformOpOrder()
        drone_t_op = drone_xformable.AddTranslateOp()
        drone_r_op = drone_xformable.AddOrientOp()

        cam = Camera(
            prim_path="/World/FpvFisheyeCamera",
            frequency=args.fps,
            resolution=(int(intr["width"]), int(intr["height"])),
        )
        configure_fpv_fisheye_camera(cam, intr, enable_depth_gt=True)
        try:
            cam.add_distance_to_camera_to_frame()
        except Exception:
            pass

        # Task 3.3 Perturbation Parameters (STRICT NO-CHEAT):
        rng = np.random.default_rng(20261222)
        p_body_cam_flu = np.array([0.11, 0.00, 0.035], dtype=np.float64)
        nominal_uptilt_deg = 26.2
        mount_pitch_perturbation_deg = +1.8  # Actual physical mount = +28.0 deg!
        true_uptilt_deg = nominal_uptilt_deg + mount_pitch_perturbation_deg
        _, R_flu_rdf_true = build_T_flu_rdf(p_body_cam_flu, true_uptilt_deg)

        camera_clock_offset_us = +8000  # +8.0 ms perturbed camera clock
        true_gyro_bias_rdf = np.array([+0.018, -0.014, +0.011], dtype=np.float64)
        gyro_noise_std = 0.0028
        accel_noise_std = 0.0080

        p_body_gnss_flu = np.array([-0.04, 0.00, +0.03], dtype=np.float64)  # 5.0 cm lever arm
        init_ekf_yaw_off_rad = math.radians(+3.4)
        R_ekf_yaw_off = Rotation.from_rotvec([0.0, 0.0, init_ekf_yaw_off_rad]).as_matrix()
        init_ekf_datum_off_enu = np.array([+0.04, -0.03, +0.06], dtype=np.float64)
        ekf_delay_us = 10000  # 10 ms delayed EKF2 fusion arrival

        R_ned_enu = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
        R_flu_frd = np.diag([1.0, -1.0, -1.0])

        # Initialize ROS 2 Jazzy UDPv4 publishers
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("ar_fpv_isaac_no_cheat_sim")

        qos_imu = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1024,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_ekf = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=256,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_img = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=64,
            durability=DurabilityPolicy.VOLATILE,
        )

        pub_imu = node.create_publisher(RosImu, "/ar_fpv/air/camera_imu", qos_imu)
        pub_ekf_pose = node.create_publisher(PoseStamped, "/ar_fpv/air/px4_ekf2_ned_frd", qos_ekf)
        pub_ekf_twist = node.create_publisher(TwistStamped, "/ar_fpv/air/px4_twist_ned_frd", qos_ekf)
        pub_img = node.create_publisher(RosImage, "/ar_fpv/air/camera/image_raw", qos_img)
        pub_status = node.create_publisher(RosString, "/ar_fpv/air/sim_status", qos_ekf)

        def us_to_ros_time(ts_us: int) -> RosTime:
            msg = RosTime()
            msg.sec = int(ts_us // 1_000_000)
            msg.nanosec = int((ts_us % 1_000_000) * 1000)
            return msg

        # Warm up RTX Real-Time renderer on pad pose
        timeline = omni.timeline.get_timeline_interface()
        kin0 = evaluate_kinematics_enu_flu(0)
        p_cam0 = kin0["p_enu"] + kin0["R_enu_flu"] @ p_body_cam_flu
        R_cam0 = kin0["R_enu_flu"] @ R_flu_rdf_true
        pos_usd0, quat_wxyz0 = compute_usd_camera_pose_from_enu_rdf(p_cam0, R_cam0)
        cam.set_world_pose(pos_usd0, quat_wxyz0, camera_axes="usd")

        timeline.play()
        for _ in range(20):
            sim_app.update()

        if args.ready_file is not None:
            args.ready_file.parent.mkdir(parents=True, exist_ok=True)
            args.ready_file.write_text("ready\n", encoding="utf-8")

        # Wait for C++20 ROS 2 Jazzy Air Unit subscriber over UDPv4
        t_wait0 = time.monotonic()
        while (time.monotonic() - t_wait0) < args.wait_subscriber_s:
            rclpy.spin_once(node, timeout_sec=0.02)
            if pub_img.get_subscription_count() > 0 and pub_imu.get_subscription_count() > 0:
                break
            time.sleep(0.05)

        print(
            f"[isaac_sitl] Subscribers discovered (img={pub_img.get_subscription_count()}, "
            f"imu={pub_imu.get_subscription_count()}). Running 3-phase outdoor flight..."
        )

        # Simulation clock starts at t_base_us = 1_000_000 us (1.0 s monotonic)
        t_base_us = 1_000_000
        frame_dt_us = int(round(1_000_000.0 / float(args.fps)))  # 8333 us @ 120 Hz
        total_sim_duration_us = 2_950_000  # 2.95 s (~354 frames @ 120 Hz)
        last_imu_t_us = t_base_us - 1000
        delayed_ekf_queue: List[Tuple[int, PoseStamped, TwistStamped]] = []
        canopy_drift_enu = np.zeros(3, dtype=np.float64)

        hidden_gt_frames: List[Dict[str, object]] = []
        frame_idx = 0
        t_curr_us = t_base_us

        while t_curr_us <= t_base_us + total_sim_duration_us:
            rel_s = (t_curr_us - t_base_us) * 1e-6
            if rel_s <= 0.40:
                phase = "pad_ritual"
            elif rel_s <= 1.05:
                phase = "clock_sync"
            elif rel_s <= 1.45:
                phase = "takeoff_transit"
            else:
                phase = "acro_corridor"

            # 1. Step 1 kHz Camera-SPI IMU & 200 Hz Delayed PX4 EKF2 up to t_curr_us + 6500 us
            #    (models the 6.5 ms global-shutter CSI readout window after t_exp_mid_us during which
            #    1 kHz SPI IMU samples arrive at the Air Unit before NVENC frame encode begins!)
            imu_horizon_us = t_curr_us + 6500
            while last_imu_t_us + 1000 <= imu_horizon_us:
                last_imu_t_us += 1000
                k_sub = evaluate_kinematics_enu_flu(last_imu_t_us - t_base_us)
                R_enu_flu = k_sub["R_enu_flu"]
                R_enu_cam = R_enu_flu @ R_flu_rdf_true
                omega_cam_rdf = R_flu_rdf_true.T @ k_sub["omega_flu"]
                gyro_meas = omega_cam_rdf + true_gyro_bias_rdf + rng.normal(0.0, gyro_noise_std, 3)

                a_cent_flu = np.cross(k_sub["omega_flu"], np.cross(k_sub["omega_flu"], p_body_cam_flu))
                a_cam_enu = k_sub["a_enu"] + R_enu_flu @ a_cent_flu
                f_rdf = R_enu_cam.T @ (a_cam_enu + np.array([0.0, 0.0, 9.80665]))
                accel_meas = f_rdf + rng.normal(0.0, accel_noise_std, 3)

                imu_msg = RosImu()
                imu_msg.header.stamp = us_to_ros_time(last_imu_t_us)
                imu_msg.header.frame_id = "cam_rdf"
                imu_msg.angular_velocity.x = float(gyro_meas[0])
                imu_msg.angular_velocity.y = float(gyro_meas[1])
                imu_msg.angular_velocity.z = float(gyro_meas[2])
                imu_msg.linear_acceleration.x = float(accel_meas[0])
                imu_msg.linear_acceleration.y = float(accel_meas[1])
                imu_msg.linear_acceleration.z = float(accel_meas[2])
                pub_imu.publish(imu_msg)

                # 200 Hz PX4 EKF2 state (every 5 ms), queued for delayed arrival (+10 ms)
                if ((last_imu_t_us - t_base_us) % 5000) == 0:
                    p_ant_enu = k_sub["p_enu"] + R_enu_flu @ p_body_gnss_flu
                    if args.rtk_mode == "fixed":
                        p_ant_enu = p_ant_enu + rng.normal(0.0, 0.004, 3)
                    elif args.rtk_mode == "multipath":
                        canopy_drift_enu = 0.96 * canopy_drift_enu + rng.normal(0.0, 0.035, 3)
                        p_ant_enu = p_ant_enu + canopy_drift_enu
                    else:
                        if rel_s > 1.15:
                            canopy_drift_enu += np.array([0.18, -0.14, 0.09]) * 0.005 + rng.normal(0.0, 0.002, 3)
                        p_ant_enu = p_ant_enu + canopy_drift_enu

                    p_ekf_enu = R_ekf_yaw_off @ p_ant_enu + init_ekf_datum_off_enu
                    R_ekf_enu_flu = R_ekf_yaw_off @ R_enu_flu
                    v_ekf_enu = R_ekf_yaw_off @ k_sub["v_enu"]

                    R_ned_frd = R_ned_enu @ R_ekf_enu_flu @ R_flu_frd
                    p_ned = R_ned_enu @ p_ekf_enu
                    v_ned = R_ned_enu @ v_ekf_enu
                    q_ned_frd = Rotation.from_matrix(R_ned_frd).as_quat()  # [x, y, z, w]

                    ps = PoseStamped()
                    ps.header.stamp = us_to_ros_time(last_imu_t_us)
                    ps.header.frame_id = "px4_ned"
                    ps.pose.position.x = float(p_ned[0])
                    ps.pose.position.y = float(p_ned[1])
                    ps.pose.position.z = float(p_ned[2])
                    ps.pose.orientation.x = float(q_ned_frd[0])
                    ps.pose.orientation.y = float(q_ned_frd[1])
                    ps.pose.orientation.z = float(q_ned_frd[2])
                    ps.pose.orientation.w = float(q_ned_frd[3])

                    ts_msg = TwistStamped()
                    ts_msg.header = ps.header
                    ts_msg.twist.linear.x = float(v_ned[0])
                    ts_msg.twist.linear.y = float(v_ned[1])
                    ts_msg.twist.linear.z = float(v_ned[2])
                    ts_msg.twist.angular.x = float(k_sub["omega_flu"][0])
                    ts_msg.twist.angular.y = float(-k_sub["omega_flu"][1])
                    ts_msg.twist.angular.z = float(-k_sub["omega_flu"][2])

                    delayed_ekf_queue.append((last_imu_t_us + ekf_delay_us, ps, ts_msg))

                # Flush any delayed EKF2 packets whose arrival time <= last_imu_t_us
                while delayed_ekf_queue and delayed_ekf_queue[0][0] <= last_imu_t_us:
                    _, ps_out, ts_out = delayed_ekf_queue.pop(0)
                    pub_ekf_pose.publish(ps_out)
                    pub_ekf_twist.publish(ts_out)

            # 2. Position USD quadrotor & fisheye camera at exact exposure midpoint t_curr_us and render RTX frame!
            kin_cam = evaluate_kinematics_enu_flu(t_curr_us - t_base_us)
            p_body = kin_cam["p_enu"]
            R_body = kin_cam["R_enu_flu"]
            q_body_xyzw = Rotation.from_matrix(R_body).as_quat()
            drone_t_op.Set(Gf.Vec3d(float(p_body[0]), float(p_body[1]), float(p_body[2])))
            drone_r_op.Set(
                Gf.Quatf(
                    float(q_body_xyzw[3]),
                    float(q_body_xyzw[0]),
                    float(q_body_xyzw[1]),
                    float(q_body_xyzw[2]),
                )
            )

            p_cam_gt = p_body + R_body @ p_body_cam_flu
            R_cam_gt = R_body @ R_flu_rdf_true
            pos_usd, quat_wxyz = compute_usd_camera_pose_from_enu_rdf(p_cam_gt, R_cam_gt)
            cam.set_world_pose(pos_usd, quat_wxyz, camera_axes="usd")

            # Flush Omniverse Hydra's 2-stage async OgnSdPostRenderVarToHost render pipeline so both
            # cam.get_rgba() and distance_to_camera reflect the exact kinematic pose at t_curr_us (0-frame lag).
            for _ in range(3):
                sim_app.update()

            rgba = cam.get_rgba()
            rgb_u8 = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)

            # Publish camera image over ROS 2 Jazzy UDPv4 with +8.0 ms perturbed clock timestamp!
            reported_cam_us = t_curr_us + camera_clock_offset_us
            img_msg = RosImage()
            img_msg.header.stamp = us_to_ros_time(reported_cam_us)
            img_msg.header.frame_id = f"{phase}:{frame_idx}"
            img_msg.height = int(rgb_u8.shape[0])
            img_msg.width = int(rgb_u8.shape[1])
            img_msg.encoding = "rgb8"
            img_msg.is_bigendian = 0
            img_msg.step = int(rgb_u8.shape[1] * 3)
            img_msg.data = rgb_u8.tobytes()
            pub_img.publish(img_msg)

            st_msg = RosString()
            st_msg.data = json.dumps({"phase": phase, "frame_idx": frame_idx})
            pub_status.publish(st_msg)
            rclpy.spin_once(node, timeout_sec=0.0)

            # 3. Record HIDDEN ground-truth camera pose & RTX depth during `acro_corridor` for post-run Grader
            if phase == "acro_corridor":
                cframe = cam.get_current_frame()
                depth_kind = "euclidean_ray_m"
                depth_arr = cframe.get("distance_to_camera", None)
                if depth_arr is None:
                    depth_arr = cframe.get("distance_to_image_plane", None)
                    depth_kind = "planar_z_m"

                depth_bin_name = ""
                if depth_arr is not None:
                    d_f32 = np.ascontiguousarray(np.squeeze(depth_arr), dtype="<f4")
                    depth_bin_name = f"gt_depth_{frame_idx:04d}.bin"
                    with open(args.gt_out_dir / depth_bin_name, "wb") as df:
                        df.write(d_f32.tobytes())

                q_cam_xyzw = Rotation.from_matrix(R_cam_gt).as_quat()
                hidden_gt_frames.append(
                    {
                        "frame_idx": frame_idx,
                        "true_t_exp_mid_us": int(t_curr_us),
                        "reported_cam_t_us": int(reported_cam_us),
                        "p_enu_cam_m": [float(v) for v in p_cam_gt],
                        "q_enu_cam_xyzw": [float(v) for v in q_cam_xyzw],
                        "omega_body_flu_rad_s": [float(v) for v in kin_cam["omega_flu"]],
                        "depth_kind": depth_kind,
                        "depth_bin": depth_bin_name,
                    }
                )

            frame_idx += 1
            t_curr_us += frame_dt_us

        # Save hidden ground-truth log before signaling completion
        gt_log_path = args.gt_out_dir / "hidden_gt_log.json"
        with open(gt_log_path, "w", encoding="utf-8") as gf:
            json.dump(
                {
                    "arena_manifest": str(manifest_path),
                    "rtk_mode": args.rtk_mode,
                    "fps": args.fps,
                    "frames": hidden_gt_frames,
                },
                gf,
                indent=2,
            )

        # Send completion status pulse for 0.4 s so C++20 bridge flushes cleanly
        for _ in range(8):
            done_msg = RosString()
            done_msg.data = json.dumps({"phase": "complete", "frame_idx": frame_idx})
            pub_status.publish(done_msg)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.04)

        print(
            f"[isaac_sitl] Completed {frame_idx} frames ({len(hidden_gt_frames)} graded acro_corridor frames). "
            f"Hidden GT saved to {gt_log_path}."
        )
        timeline.stop()
        node.destroy_node()
        rclpy.shutdown()
    finally:
        sim_app.close()


if __name__ == "__main__":
    main()
