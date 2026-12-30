#!/usr/bin/env python3
"""
Multi-Drone Lead-Chase Outdoor SITL Validation Node
(NVIDIA Isaac Sim 6.0.1 + Pegasus Simulator 6.0 + ROS 2 Jazzy UDPv4).

Spawns two 5" 6S FPV quadrotors on the outdoor tree-corridor USD arena in `RTX - Real-Time` mode:
  1. Ego Drone A: Executes Pre-Arm Pad Origin Ritual, +8.0 ms visual-inertial clock sync, and a
     404 deg/s acro chase down the East tree corridor.
  2. Rival Lead Drone B (`/World/PeerFpvQuad`): Full 3D X-frame carbon fuselage + 4 diagonal arms +
     4 motor bells + 4 rotor disks + 5 symmetric Electric Magenta COB LED strips (4 arm cuffs +
     dorsal roof strip), supporting `--peer-leds {continuous,strobe,off}`.
     Flies 4.5 m -> 11.5 m ahead of Ego Drone A, weaving laterally behind Tree_00 & Tree_01 while
     publishing perturbed no-cheat 1PPS-stamped telemetry (+14 cm lateral / +9 cm vertical canopy
     multipath RTK bias + 15 ms RF transport delay) on `/ar_fpv/peer/drone_b/*`.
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

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from outdoor_arena_builder import (
    ARENA_TREES,
    VIRTUAL_RACE_GATES,
    build_adaptive_arena_geometry_enu,
    compute_usd_camera_pose_from_enu_rdf,
    configure_fpv_fisheye_camera,
    default_fisheye_intrinsics,
    export_binary_glb_enu,
    generate_calibration_board_png,
    populate_isaac_usd_stage,
)
from run_outdoor_sitl import (
    build_T_flu_rdf,
    evaluate_kinematics_enu_flu,
    smoothstep5,
)


def peer_lead_pose_enu_flu(t_s: float) -> Tuple[np.ndarray, np.ndarray]:
    """
    Smooth C^2 trajectory for Rival Lead Drone B:
      - Parked clear of the x=1.60m AprilTag board during Ego's pad_ritual & clock_sync [0, 1.05] s
        at (6.0, -3.2, 0.25) so tag36h11 detection is 100% unobstructed.
      - Smoothly merges ahead of Ego Drone A during takeoff_transit [1.05, 1.45] s.
      - Leads Ego Drone A by ~5.2..7.5 m through the East tree corridor [1.45, 2.95] s, weaving
        behind Tree_00 (x=14.0, y=-0.82) and across open center FOV for ROI CV & occlusion testing!
    """
    from scipy.spatial.transform import Rotation

    p_hold = np.array([6.0, -3.2, 0.35], dtype=np.float64)
    if t_s <= 1.00:
        return p_hold, np.eye(3, dtype=np.float64)

    p_corridor_start = np.array([12.0, 0.0, 3.66], dtype=np.float64)
    if t_s <= 1.45:
        u = (t_s - 1.00) / 0.45
        s = smoothstep5(u)
        pos = (1.0 - s) * p_hold + s * p_corridor_start
        R = Rotation.from_euler("ZYX", [0.0, -0.22 * s, 0.15 * math.sin(math.pi * u)], degrees=False).as_matrix()
        return pos, R

    tau = max(0.0, min(1.50, t_s - 1.45))
    u = tau / 1.50
    # Fly ~3.5 m ahead along the clear central corridor lane (z ~ 3.66 m, strictly below z=3.85 m
    # tree canopy bases and squarely inside Ego's fisheye FOV v ~ 540..630 px across all 180 frames!)
    x = 12.0 + 20.5 * u
    y = +0.28 * math.sin(1.6 * math.pi * u)
    z = 3.66 + 0.08 * math.sin(2.0 * math.pi * u)
    pos = np.array([x, y, z], dtype=np.float64)

    bank = 0.42 * math.sin(1.6 * math.pi * u)
    pitch = -0.26
    yaw = 0.12 * math.sin(1.6 * math.pi * u)
    R = Rotation.from_euler("ZYX", [yaw, pitch, bank], degrees=False).as_matrix()
    return pos, R


def evaluate_peer_kinematics_enu_flu(t_us: int) -> Dict[str, object]:
    from scipy.spatial.transform import Rotation

    t_s = t_us * 1e-6
    eps = 5e-4
    p0, R0 = peer_lead_pose_enu_flu(t_s)
    pp, Rp = peer_lead_pose_enu_flu(t_s + eps)
    pm, Rm = peer_lead_pose_enu_flu(t_s - eps)
    v_enu = (pp - pm) / (2.0 * eps)
    omega_flu = Rotation.from_matrix(Rm.T @ Rp).as_rotvec() / (2.0 * eps)
    return {
        "t_us": t_us,
        "p_enu": p0,
        "R_enu_flu": R0,
        "v_enu": v_enu,
        "omega_flu": omega_flu,
    }


def build_peer_quad_usd_prim(stage, prim_root: str, led_mode: str):
    """Builds a realistic 3D 5-inch AOS 5 V5.1 rival quadrotor + controllable COB LED material."""
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    quad_xf = UsdGeom.Xform.Define(stage, prim_root)

    # Dark carbon-fiber PBR material
    carbon_mat_path = Sdf.Path(f"{prim_root}/CarbonMat")
    carbon_mat = UsdShade.Material.Define(stage, carbon_mat_path)
    carbon_sh = UsdShade.Shader.Define(stage, carbon_mat_path.AppendPath("Shader"))
    carbon_sh.CreateIdAttr("UsdPreviewSurface")
    carbon_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.04, 0.04, 0.05))
    carbon_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.45)
    carbon_sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.25)
    carbon_mat.CreateSurfaceOutput().ConnectToSource(carbon_sh.ConnectableAPI(), "surface")

    # Translucent spinning rotor disk material
    prop_mat_path = Sdf.Path(f"{prim_root}/PropDiskMat")
    prop_mat = UsdShade.Material.Define(stage, prop_mat_path)
    prop_sh = UsdShade.Shader.Define(stage, prop_mat_path.AppendPath("Shader"))
    prop_sh.CreateIdAttr("UsdPreviewSurface")
    prop_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.10, 0.10, 0.12))
    prop_sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(0.42)
    prop_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
    prop_mat.CreateSurfaceOutput().ConnectToSource(prop_sh.ConnectableAPI(), "surface")

    # Electric Magenta COB LED material (emissive + diffuse)
    led_mat_path = Sdf.Path(f"{prim_root}/CobBeaconMat")
    led_mat = UsdShade.Material.Define(stage, led_mat_path)
    led_sh = UsdShade.Shader.Define(stage, led_mat_path.AppendPath("Shader"))
    led_sh.CreateIdAttr("UsdPreviewSurface")
    led_diff_in = led_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f)
    led_emis_in = led_sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f)
    led_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.2)
    if led_mode == "off":
        led_diff_in.Set(Gf.Vec3f(0.05, 0.05, 0.06))
        led_emis_in.Set(Gf.Vec3f(0.0, 0.0, 0.0))
    else:
        # Keep emissive intensity below Omniverse ACES white-desaturation clip so rendered pixels
        # stay deeply saturated Electric Magenta (+Cb, +Cr)!
        led_diff_in.Set(Gf.Vec3f(0.95, 0.02, 0.90))
        led_emis_in.Set(Gf.Vec3f(0.92, 0.01, 0.88))
    led_mat.CreateSurfaceOutput().ConnectToSource(led_sh.ConnectableAPI(), "surface")

    # 1. Central fuselage + mezzanine + belly 6S LiPo brick centered at CoM (0, 0, 0)
    fuse = UsdGeom.Cube.Define(stage, f"{prim_root}/CentralFuselage")
    fuse.CreateSizeAttr(1.0)
    f_xf = UsdGeom.Xformable(fuse.GetPrim())
    f_xf.ClearXformOpOrder()
    f_xf.AddScaleOp().Set(Gf.Vec3f(0.17, 0.075, 0.072))
    UsdShade.MaterialBindingAPI.Apply(fuse.GetPrim()).Bind(carbon_mat)

    # 2. 4 Diagonal 5" arms + motor bells + spinning rotor disks + U-wrap COB cuffs
    arm_dirs = [(+1.0, +1.0), (+1.0, -1.0), (-1.0, +1.0), (-1.0, -1.0)]
    for idx, (sx, sy) in enumerate(arm_dirs):
        yaw_deg = math.degrees(math.atan2(sy * 0.085, sx * 0.080))
        arm = UsdGeom.Cube.Define(stage, f"{prim_root}/Arm_{idx}")
        arm.CreateSizeAttr(1.0)
        axf = UsdGeom.Xformable(arm.GetPrim())
        axf.ClearXformOpOrder()
        axf.AddTranslateOp().Set(Gf.Vec3d(sx * 0.048, sy * 0.052, 0.0))
        axf.AddRotateZOp().Set(float(yaw_deg))
        axf.AddScaleOp().Set(Gf.Vec3f(0.135, 0.018, 0.010))
        UsdShade.MaterialBindingAPI.Apply(arm.GetPrim()).Bind(carbon_mat)

        bell = UsdGeom.Cylinder.Define(stage, f"{prim_root}/Motor_{idx}")
        bell.CreateRadiusAttr(0.015)
        bell.CreateHeightAttr(0.022)
        bxf = UsdGeom.Xformable(bell.GetPrim())
        bxf.ClearXformOpOrder()
        bxf.AddTranslateOp().Set(Gf.Vec3d(sx * 0.082, sy * 0.088, 0.012))
        UsdShade.MaterialBindingAPI.Apply(bell.GetPrim()).Bind(carbon_mat)

        disk = UsdGeom.Cylinder.Define(stage, f"{prim_root}/RotorDisk_{idx}")
        disk.CreateRadiusAttr(0.064)
        disk.CreateHeightAttr(0.004)
        dxf = UsdGeom.Xformable(disk.GetPrim())
        dxf.ClearXformOpOrder()
        dxf.AddTranslateOp().Set(Gf.Vec3d(sx * 0.082, sy * 0.088, 0.024))
        UsdShade.MaterialBindingAPI.Apply(disk.GetPrim()).Bind(prop_mat)

        # U-wrapped COB arm cuff at r ~ 68 mm from CoM
        cuff = UsdGeom.Sphere.Define(stage, f"{prim_root}/CobCuff_{idx}")
        cuff.CreateRadiusAttr(0.020)
        cxf = UsdGeom.Xformable(cuff.GetPrim())
        cxf.ClearXformOpOrder()
        cxf.AddTranslateOp().Set(Gf.Vec3d(sx * 0.052, sy * 0.056, 0.0))
        UsdShade.MaterialBindingAPI.Apply(cuff.GetPrim()).Bind(led_mat)

    # Dorsal roof spine COB strip
    dorsal = UsdGeom.Sphere.Define(stage, f"{prim_root}/CobDorsal")
    dorsal.CreateRadiusAttr(0.018)
    dr_xf = UsdGeom.Xformable(dorsal.GetPrim())
    dr_xf.ClearXformOpOrder()
    dr_xf.AddTranslateOp().Set(Gf.Vec3d(-0.015, 0.0, 0.042))
    UsdShade.MaterialBindingAPI.Apply(dorsal.GetPrim()).Bind(led_mat)

    q_xformable = UsdGeom.Xformable(quad_xf.GetPrim())
    q_xformable.ClearXformOpOrder()
    t_op = q_xformable.AddTranslateOp()
    r_op = q_xformable.AddOrientOp()
    return t_op, r_op, led_diff_in, led_emis_in


def main() -> None:
    parser = argparse.ArgumentParser(description="Run AR FPV 2-Drone Lead-Chase Outdoor SITL (Isaac Sim 6.0.1)")
    parser.add_argument("--arena-dir", type=Path, default=THIS_DIR / "generated")
    parser.add_argument(
        "--gt-out-dir",
        type=Path,
        default=THIS_DIR.parent / "grader" / "generated" / "multi_drone_gt",
    )
    parser.add_argument("--rtk-mode", choices=["fixed", "multipath"], default="fixed")
    parser.add_argument(
        "--peer-leds",
        choices=["continuous", "strobe", "off"],
        default="continuous",
        help="Active COB LED mode on Rival Lead Drone B",
    )
    parser.add_argument("--fps", type=int, default=120)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--wait-subscriber-s", type=float, default=18.0)
    parser.add_argument("--ready-file", type=Path, default=None)
    args = parser.parse_args()

    os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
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
        "peer_graphics": {
            "enabled": True,
            "trail_enabled": True,
            "trail_duration_s": 1.6,
            "distant_reticle_enabled": True,
        },
    }
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    from isaacsim import SimulationApp

    sim_app = SimulationApp(
        {
            "headless": not args.gui,
            "renderer": "RaytracedLighting",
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

        # Ego Drone A chassis
        ego_xf = UsdGeom.Xform.Define(stage, "/World/FpvQuadBody")
        chassis = UsdGeom.Cube.Define(stage, "/World/FpvQuadBody/CarbonChassis")
        chassis.CreateSizeAttr(1.0)
        c_xf = UsdGeom.Xformable(chassis.GetPrim())
        c_xf.ClearXformOpOrder()
        c_xf.AddTranslateOp().Set(Gf.Vec3d(-0.04, 0.0, 0.0))
        c_xf.AddScaleOp().Set(Gf.Vec3f(0.22, 0.16, 0.04))
        UsdGeom.PrimvarsAPI(chassis).CreatePrimvar(
            "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
        ).Set([Gf.Vec3f(0.12, 0.12, 0.14)])
        ego_xformable = UsdGeom.Xformable(ego_xf.GetPrim())
        ego_xformable.ClearXformOpOrder()
        ego_t_op = ego_xformable.AddTranslateOp()
        ego_r_op = ego_xformable.AddOrientOp()

        # Rival Lead Drone B physical 3D airframe + COB beacons
        peer_t_op, peer_r_op, led_diff_in, led_emis_in = build_peer_quad_usd_prim(
            stage, "/World/PeerFpvQuad", args.peer_leds
        )

        cam = Camera(
            prim_path="/World/FpvFisheyeCamera",
            frequency=args.fps,
            resolution=(int(intr["width"]), int(intr["height"])),
        )
        configure_fpv_fisheye_camera(cam, intr, enable_depth_gt=True)

        rng = np.random.default_rng(20261230)
        p_body_cam_flu = np.array([0.11, 0.00, 0.035], dtype=np.float64)
        _, R_flu_rdf_true = build_T_flu_rdf(p_body_cam_flu, 28.0)

        camera_clock_offset_us = +8000
        true_gyro_bias_rdf = np.array([+0.018, -0.014, +0.011], dtype=np.float64)
        gyro_noise_std = 0.0028
        accel_noise_std = 0.0080

        p_body_gnss_flu = np.array([-0.04, 0.00, +0.03], dtype=np.float64)
        init_ekf_yaw_off_rad = math.radians(+3.4)
        R_ekf_yaw_off = Rotation.from_rotvec([0.0, 0.0, init_ekf_yaw_off_rad]).as_matrix()
        init_ekf_datum_off_enu = np.array([+0.04, -0.03, +0.06], dtype=np.float64)
        ekf_delay_us = 10000

        # Rival Drone B tree-canopy multipath RTK bias (+13 cm lateral, +8 cm vertical).
        # Because Ego video takes ~18 ms readout+encode+RF+decode to reach the Ground Station while
        # Peer Drone B's telemetry takes ~5 ms RF, peer states up to t_curr_us + 5 ms have already
        # arrived on the Ground Station when Ground Vulkan composites Ego's frame!
        peer_multipath_bias_enu = np.array([+0.02, -0.13, +0.08], dtype=np.float64)
        peer_rf_delay_us = 4000
        peer_rw_enu = np.zeros(3, dtype=np.float64)

        R_ned_enu = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
        R_flu_frd = np.diag([1.0, -1.0, -1.0])

        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("ar_fpv_isaac_multi_drone_sim")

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
        pub_peer_pose = node.create_publisher(PoseStamped, "/ar_fpv/peer/drone_b/pose_enu_flu", qos_ekf)
        pub_peer_twist = node.create_publisher(TwistStamped, "/ar_fpv/peer/drone_b/twist_enu", qos_ekf)

        def us_to_ros_time(ts_us: int) -> RosTime:
            msg = RosTime()
            msg.sec = int(ts_us // 1_000_000)
            msg.nanosec = int((ts_us % 1_000_000) * 1000)
            return msg

        timeline = omni.timeline.get_timeline_interface()
        kin0 = evaluate_kinematics_enu_flu(0)
        p_cam0 = kin0["p_enu"] + kin0["R_enu_flu"] @ p_body_cam_flu
        R_cam0 = kin0["R_enu_flu"] @ R_flu_rdf_true
        pos_usd0, quat_wxyz0 = compute_usd_camera_pose_from_enu_rdf(p_cam0, R_cam0)
        cam.set_world_pose(pos_usd0, quat_wxyz0, camera_axes="usd")

        pkin0 = evaluate_peer_kinematics_enu_flu(0)
        peer_t_op.Set(Gf.Vec3d(*[float(v) for v in pkin0["p_enu"]]))

        timeline.play()
        for _ in range(20):
            sim_app.update()

        if args.ready_file is not None:
            args.ready_file.parent.mkdir(parents=True, exist_ok=True)
            args.ready_file.write_text("ready\n", encoding="utf-8")

        t_wait0 = time.monotonic()
        while (time.monotonic() - t_wait0) < args.wait_subscriber_s:
            rclpy.spin_once(node, timeout_sec=0.02)
            if pub_img.get_subscription_count() > 0 and pub_imu.get_subscription_count() > 0:
                break
            time.sleep(0.05)

        print(f"[multi_drone_sitl] Subscribers ready. Running 2-drone lead-chase (peer_leds={args.peer_leds})...")

        t_base_us = 1_000_000
        frame_dt_us = int(round(1_000_000.0 / float(args.fps)))
        total_sim_duration_us = 2_950_000
        last_imu_t_us = t_base_us - 1000
        delayed_ekf_queue: List[Tuple[int, PoseStamped, TwistStamped]] = []
        delayed_peer_queue: List[Tuple[int, PoseStamped, TwistStamped]] = []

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

            # 1. Step 1 kHz Ego IMU + 200 Hz Ego EKF2 + 100 Hz 1PPS-Stamped Peer Drone B Telemetry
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

                if ((last_imu_t_us - t_base_us) % 5000) == 0:
                    p_ant_enu = k_sub["p_enu"] + R_enu_flu @ p_body_gnss_flu + rng.normal(0.0, 0.004, 3)
                    p_ekf_enu = R_ekf_yaw_off @ p_ant_enu + init_ekf_datum_off_enu
                    R_ekf_enu_flu = R_ekf_yaw_off @ R_enu_flu
                    v_ekf_enu = R_ekf_yaw_off @ k_sub["v_enu"]

                    R_ned_frd = R_ned_enu @ R_ekf_enu_flu @ R_flu_frd
                    p_ned = R_ned_enu @ p_ekf_enu
                    v_ned = R_ned_enu @ v_ekf_enu
                    q_ned_frd = Rotation.from_matrix(R_ned_frd).as_quat()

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

                # 100 Hz Peer Drone B 1PPS-stamped fused EKF telemetry (with multipath bias)
                if ((last_imu_t_us - t_base_us) % 10000) == 0:
                    pk = evaluate_peer_kinematics_enu_flu(last_imu_t_us - t_base_us)
                    peer_rw_enu = 0.985 * peer_rw_enu + rng.normal(0.0, 0.0008, 3)
                    p_peer_noisy = pk["p_enu"] + peer_multipath_bias_enu + peer_rw_enu
                    q_peer = Rotation.from_matrix(pk["R_enu_flu"]).as_quat()

                    pps = PoseStamped()
                    pps.header.stamp = us_to_ros_time(last_imu_t_us)  # 1PPS GPS-synchronized clock!
                    pps.header.frame_id = "enu_flu"
                    pps.pose.position.x = float(p_peer_noisy[0])
                    pps.pose.position.y = float(p_peer_noisy[1])
                    pps.pose.position.z = float(p_peer_noisy[2])
                    pps.pose.orientation.x = float(q_peer[0])
                    pps.pose.orientation.y = float(q_peer[1])
                    pps.pose.orientation.z = float(q_peer[2])
                    pps.pose.orientation.w = float(q_peer[3])

                    pts = TwistStamped()
                    pts.header = pps.header
                    pts.twist.linear.x = float(pk["v_enu"][0])
                    pts.twist.linear.y = float(pk["v_enu"][1])
                    pts.twist.linear.z = float(pk["v_enu"][2])
                    delayed_peer_queue.append((last_imu_t_us + peer_rf_delay_us, pps, pts))

                while delayed_ekf_queue and delayed_ekf_queue[0][0] <= last_imu_t_us:
                    _, ps_out, ts_out = delayed_ekf_queue.pop(0)
                    pub_ekf_pose.publish(ps_out)
                    pub_ekf_twist.publish(ts_out)

                while delayed_peer_queue and delayed_peer_queue[0][0] <= last_imu_t_us:
                    _, pps_out, pts_out = delayed_peer_queue.pop(0)
                    # Publish twist BEFORE pose so on_peer_pose pairs exact instantaneous velocity!
                    pub_peer_twist.publish(pts_out)
                    pub_peer_pose.publish(pps_out)

            # 2. Position Ego Drone A & Rival Lead Drone B at exact t_curr_us!
            kin_cam = evaluate_kinematics_enu_flu(t_curr_us - t_base_us)
            p_body = kin_cam["p_enu"]
            R_body = kin_cam["R_enu_flu"]
            q_body = Rotation.from_matrix(R_body).as_quat()
            ego_t_op.Set(Gf.Vec3d(float(p_body[0]), float(p_body[1]), float(p_body[2])))
            ego_r_op.Set(Gf.Quatf(float(q_body[3]), float(q_body[0]), float(q_body[1]), float(q_body[2])))

            pkin = evaluate_peer_kinematics_enu_flu(t_curr_us - t_base_us)
            p_peer_gt = pkin["p_enu"]
            q_peer_gt = Rotation.from_matrix(pkin["R_enu_flu"]).as_quat()
            peer_t_op.Set(Gf.Vec3d(float(p_peer_gt[0]), float(p_peer_gt[1]), float(p_peer_gt[2])))
            peer_r_op.Set(
                Gf.Quatf(float(q_peer_gt[3]), float(q_peer_gt[0]), float(q_peer_gt[1]), float(q_peer_gt[2]))
            )

            if args.peer_leds == "strobe":
                if (frame_idx % 2) == 0:
                    led_diff_in.Set(Gf.Vec3f(0.98, 0.05, 0.92))
                    led_emis_in.Set(Gf.Vec3f(7.5, 0.12, 7.0))
                else:
                    led_diff_in.Set(Gf.Vec3f(0.05, 0.05, 0.06))
                    led_emis_in.Set(Gf.Vec3f(0.0, 0.0, 0.0))

            p_cam_gt = p_body + R_body @ p_body_cam_flu
            R_cam_gt = R_body @ R_flu_rdf_true
            pos_usd, quat_wxyz = compute_usd_camera_pose_from_enu_rdf(p_cam_gt, R_cam_gt)
            cam.set_world_pose(pos_usd, quat_wxyz, camera_axes="usd")

            for _ in range(3):
                sim_app.update()

            rgba = cam.get_rgba()
            rgb_u8 = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)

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
                p_peer_raw_rtk = p_peer_gt + peer_multipath_bias_enu
                hidden_gt_frames.append(
                    {
                        "frame_idx": frame_idx,
                        "true_t_exp_mid_us": int(t_curr_us),
                        "reported_cam_t_us": int(reported_cam_us),
                        "p_enu_cam_m": [float(v) for v in p_cam_gt],
                        "q_enu_cam_xyzw": [float(v) for v in q_cam_xyzw],
                        "omega_body_flu_rad_s": [float(v) for v in kin_cam["omega_flu"]],
                        "p_enu_peer_b_gt_m": [float(v) for v in p_peer_gt],
                        "p_enu_peer_b_raw_rtk_m": [float(v) for v in p_peer_raw_rtk],
                        "depth_kind": depth_kind,
                        "depth_bin": depth_bin_name,
                    }
                )

            frame_idx += 1
            t_curr_us += frame_dt_us

        gt_log_path = args.gt_out_dir / "hidden_gt_log.json"
        gt_log_path.write_text(
            json.dumps(
                {
                    "arena_manifest": str(manifest_path),
                    "rtk_mode": args.rtk_mode,
                    "peer_leds": args.peer_leds,
                    "fps": args.fps,
                    "frames": hidden_gt_frames,
                },
                indent=2,
            ),
            encoding="utf-8",
        )

        for _ in range(8):
            done_msg = RosString()
            done_msg.data = json.dumps({"phase": "complete", "frame_idx": frame_idx})
            pub_status.publish(done_msg)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.04)

        print(f"[multi_drone_sitl] Completed {frame_idx} frames. Hidden GT saved to {gt_log_path}.")
        timeline.stop()
        sim_app.update()
        node.destroy_node()
        rclpy.shutdown()
    finally:
        import threading

        wd = threading.Timer(5.0, lambda: os._exit(0))
        wd.daemon = True
        wd.start()
        sim_app.close()


if __name__ == "__main__":
    main()
