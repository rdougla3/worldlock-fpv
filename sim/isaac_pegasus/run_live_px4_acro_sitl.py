#!/usr/bin/env python3
"""
Milestone 4 (Task 4.2): Live ExpressLRS Controller + PX4 v1.14.3 + Pegasus 6.0 Acro Flight Runner.

Connects a physical USB HID ExpressLRS radio controller (EdgeTX / Radiomaster / Jumper over Linux
`/dev/input/event*` in AETR/TAER mode, or `--autopilot-acro-smoke` closed-loop verification when
no USB handset is plugged in) directly into live PX4-Autopilot v1.14.3 (`PX4MavlinkBackend`) and
Pegasus Simulator 6.0 dynamic rigid-body physics on the outdoor USD arena, while streaming
120 Hz `RTX - Real-Time` fisheye frames + perturbed no-cheat 1 kHz camera-SPI IMU & live PX4 EKF2
telemetry over ROS 2 Jazzy `UDPv4` into `ar_fpv_ros2_sitl_bridge --window` / `--drm`.
"""

from __future__ import annotations

import argparse
from collections import deque
import ctypes
import fcntl
import glob
import json
import math
import os
import struct
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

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
    terrain_height_enu,
)
from compound_urban_park_arena import (
    COMPOUND_TREES,
    compound_terrain_height_enu,
    export_compound_arena_manifest,
    populate_compound_urban_park_usd_stage,
)


# -----------------------------------------------------------------------------
# Pure-Python Linux evdev USB HID ExpressLRS / EdgeTX Non-Blocking Reader
# -----------------------------------------------------------------------------
EV_KEY = 0x01
EV_ABS = 0x03
BTN_TRIGGER = 0x120
BTN_SOUTH = 0x130  # OpenTX / EdgeTX Button 1 (if CH5 is mapped to a button instead of ABS_RY)
ABS_CODES = [0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07]  # X, Y, Z, RX, RY, RZ, THROTTLE, RUDDER
INPUT_EVENT_STRUCT = struct.Struct("llHHi")


def mav_pack_int32_as_float(val: int) -> float:
    """MAVLink PARAM_SET encodes INT32 parameters via raw C-union IEEE-754 float32 bits."""
    return struct.unpack("<f", struct.pack("<i", int(val)))[0]


class InputAbsInfo(ctypes.Structure):
    _fields_ = [
        ("value", ctypes.c_int32),
        ("minimum", ctypes.c_int32),
        ("maximum", ctypes.c_int32),
        ("fuzz", ctypes.c_int32),
        ("flat", ctypes.c_int32),
        ("resolution", ctypes.c_int32),
    ]


def _ioc(dir_bits: int, type_char: str, nr: int, size: int) -> int:
    return (dir_bits << 30) | (size << 16) | (ord(type_char) << 8) | nr


def eviocgname(length: int) -> int:
    return _ioc(2, "E", 0x06, length)


def eviocgabs(axis: int) -> int:
    return _ioc(2, "E", 0x40 + axis, ctypes.sizeof(InputAbsInfo))


class LinuxElrsEvdevJoystick:
    """Zero-dependency Linux /dev/input/event* reader for EdgeTX / ExpressLRS USB HID radios."""

    ELRS_KEYWORDS = (
        "edgetx",
        "opentx",
        "expresslrs",
        "elrs",
        "radiomaster",
        "tx16s",
        "boxer",
        "pocket",
        "zorro",
        "jumper",
        "tango",
        "mambo",
        "joystick",
        "gamepad",
    )

    def __init__(self, preferred_path: str = "", channel_map: str = "AETR") -> None:
        self.preferred_path = preferred_path
        self.channel_map = channel_map.upper()
        self.fd: Optional[int] = None
        self.device_path = ""
        self.device_name = ""
        self.axis_bounds: Dict[int, Tuple[int, int]] = {}
        self.channels = [0.0, 0.0, -1.0, 0.0, -1.0, -1.0, -1.0, -1.0]
        self.arm_toggle = False

    def try_open(self) -> bool:
        candidates: List[Tuple[int, str, str, Dict[int, Tuple[int, int]], Dict[int, float]]] = []
        paths = [self.preferred_path] if self.preferred_path else sorted(glob.glob("/dev/input/event*"))
        for p in paths:
            if not p or not os.path.exists(p):
                continue
            try:
                fd = os.open(p, os.O_RDONLY | os.O_NONBLOCK)
            except OSError:
                continue
            try:
                buf = ctypes.create_string_buffer(256)
                try:
                    fcntl.ioctl(fd, eviocgname(255), buf)
                    name = buf.value.decode("utf-8", errors="replace")
                except OSError:
                    name = "USB HID Joystick"

                bounds: Dict[int, Tuple[int, int]] = {}
                init_vals: Dict[int, float] = {}
                for idx, code in enumerate(ABS_CODES):
                    ai = InputAbsInfo()
                    try:
                        fcntl.ioctl(fd, eviocgabs(code), ai)
                        if ai.maximum > ai.minimum:
                            bounds[idx] = (int(ai.minimum), int(ai.maximum))
                            mid = 0.5 * (ai.minimum + ai.maximum)
                            half = 0.5 * (ai.maximum - ai.minimum)
                            init_vals[idx] = max(-1.0, min(1.0, (ai.value - mid) / half))
                    except OSError:
                        pass

                if len(bounds) >= 4:
                    prio = 0 if any(k in name.lower() for k in self.ELRS_KEYWORDS) else 1
                    candidates.append((prio, p, name, bounds, init_vals))
            finally:
                os.close(fd)

        if not candidates:
            return False
        candidates.sort(key=lambda x: (x[0], x[1]))
        _, chosen_path, chosen_name, chosen_bounds, init_vals = candidates[0]
        self.fd = os.open(chosen_path, os.O_RDONLY | os.O_NONBLOCK)
        self.device_path = chosen_path
        self.device_name = chosen_name
        self.axis_bounds = chosen_bounds
        for idx, val in init_vals.items():
            self.channels[idx] = val
        return True

    def poll(self) -> Tuple[float, float, float, float, bool, bool]:
        """Returns (roll[-1,1], pitch[-1,1], throttle[0,1], yaw[-1,1], arm_ch5, angle_mode_ch6)."""
        if self.fd is not None:
            while True:
                try:
                    raw = os.read(self.fd, INPUT_EVENT_STRUCT.size)
                except BlockingIOError:
                    break
                except OSError:
                    break
                if len(raw) < INPUT_EVENT_STRUCT.size:
                    break
                _, _, ev_type, ev_code, ev_val = INPUT_EVENT_STRUCT.unpack(raw)
                if ev_type == EV_ABS and ev_code in ABS_CODES:
                    idx = ABS_CODES.index(ev_code)
                    mn, mx = self.axis_bounds.get(idx, (-32768, 32767))
                    if mx > mn:
                        mid = 0.5 * (mn + mx)
                        half = 0.5 * (mx - mn)
                        self.channels[idx] = max(-1.0, min(1.0, (ev_val - mid) / half))
                elif ev_type == EV_KEY and ev_code in (BTN_TRIGGER, BTN_SOUTH):
                    if ev_code == BTN_SOUTH:
                        self.arm_toggle = bool(ev_val != 0)
                    elif ev_val == 1:
                        self.arm_toggle = not self.arm_toggle

        if self.channel_map == "TAER":
            t_bi, r, p, y = self.channels[0], self.channels[1], self.channels[2], self.channels[3]
        else:
            r, p, t_bi, y = self.channels[0], self.channels[1], self.channels[2], self.channels[3]
        throttle = max(0.0, min(1.0, 0.5 * (t_bi + 1.0)))
        armed = (self.channels[4] > 0.25) or self.arm_toggle
        angle_mode = self.channels[5] > 0.35
        return r, p, throttle, y, armed, angle_mode

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None


def build_T_flu_rdf(p_flu: np.ndarray, uptilt_deg: float) -> Tuple[np.ndarray, np.ndarray]:
    from scipy.spatial.transform import Rotation

    R_flu_rdf_zero = np.array(
        [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
        dtype=np.float64,
    )
    R_up = Rotation.from_rotvec([math.radians(uptilt_deg), 0.0, 0.0]).as_matrix()
    return p_flu.copy(), R_flu_rdf_zero @ R_up


# Precomputed 32x18 unit fisheye rays across the actual 16:9 (1280x720, fx=611.15) image sensor
# so per-frame swept-rotor/fuselage FOV evaluation runs in ~0.015 ms via vectorized NumPy!
_GRID_U = np.linspace(20.0, 1260.0, 32, dtype=np.float64)
_GRID_V = np.linspace(20.0, 700.0, 18, dtype=np.float64)
_UU, _VV = np.meshgrid(_GRID_U, _GRID_V)
_DX = (_UU.ravel() - 640.0) / 611.15
_DY = (_VV.ravel() - 360.0) / 611.15
_THETA = np.hypot(_DX, _DY)
_PHI = np.arctan2(_DY, _DX)
_UNIT_RAYS_RDF = np.stack(
    [np.sin(_THETA) * np.cos(_PHI), np.sin(_THETA) * np.sin(_PHI), np.cos(_THETA)], axis=1
)  # (576, 3)

_IRIS_BOXES_MIN = np.array(
    [[-0.081, -0.065, -0.041], [0.009, 0.078, -0.010], [0.009, -0.330, -0.010]], dtype=np.float64
)  # (3, 3)
_IRIS_BOXES_MAX = np.array(
    [[0.078, 0.065, 0.047], [0.267, 0.330, 0.030], [0.267, -0.078, 0.030]], dtype=np.float64
)  # (3, 3)


def estimate_iris_airframe_self_occlusion(
    p_cam_enu: np.ndarray,
    R_enu_cam: np.ndarray,
    p_drone_enu: np.ndarray,
    R_enu_flu: np.ndarray,
    ego_mesh_visible: bool,
) -> float:
    """
    Vectorized (~15 us) check of the 1280x720 fisheye sensor FOV intersected by the measured
    `iris.usd` central fuselage nose and swept front 10" propeller disks in body FLU meters.
    """
    if not ego_mesh_visible:
        return 0.0

    R_flu_enu = R_enu_flu.T
    o_flu = R_flu_enu @ (p_cam_enu - p_drone_enu)  # (3,)
    inside_fuselage = bool(
        np.all((o_flu >= _IRIS_BOXES_MIN[0]) & (o_flu <= _IRIS_BOXES_MAX[0]))
    )

    R_flu_cam = R_flu_enu @ R_enu_cam
    d_flu = _UNIT_RAYS_RDF @ R_flu_cam.T  # (576, 3)
    safe_d = np.where(np.abs(d_flu) > 1e-9, d_flu, 1e-9)
    inv_d = 1.0 / safe_d  # (576, 3)

    # Broadcast (1, 3, 3) boxes against (576, 1, 3) rays -> (576, 3, 3)
    t1 = (_IRIS_BOXES_MIN[None, :, :] - o_flu[None, None, :]) * inv_d[:, None, :]
    t2 = (_IRIS_BOXES_MAX[None, :, :] - o_flu[None, None, :]) * inv_d[:, None, :]
    tmin = np.max(np.minimum(t1, t2), axis=2)  # (576, 3)
    tmax = np.min(np.maximum(t1, t2), axis=2)  # (576, 3)
    hits = np.any((tmax >= np.maximum(0.002, tmin)) & (tmin < 0.80), axis=1)
    ratio = float(np.mean(hits))
    return max(0.45, ratio) if inside_fuselage else ratio


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Milestone 4 Live ExpressLRS + PX4 v1.14.3 + Pegasus 6.0 Acro Flight Runner"
    )
    parser.add_argument(
        "--arena-dir",
        type=Path,
        default=THIS_DIR / "generated",
        help="Directory for outdoor arena .glb, AprilTag board texture, and arena_manifest.json",
    )
    parser.add_argument("--joystick-dev", type=str, default="", help="Optional /dev/input/eventX path")
    parser.add_argument("--channel-map", choices=["AETR", "TAER"], default="AETR")
    parser.add_argument("--fps", type=int, default=120)
    parser.add_argument("--gui", action="store_true", help="Open Isaac Sim 6.0.1 viewport GUI")
    parser.add_argument(
        "--autopilot-acro-smoke",
        action="store_true",
        help="Execute automated closed-loop PX4 v1.14.3 MAVLink pad ritual -> arm -> corridor flight smoke test",
    )
    parser.add_argument(
        "--stress-test",
        action="store_true",
        help="Execute repeatable Phase 2/3 dynamic PX4+PhysX stress test",
    )
    parser.add_argument(
        "--acro-profile",
        choices=["corridor", "free3d"],
        default="corridor",
        help="Stress maneuver profile: straight snap-roll corridor ('corridor') or boardless climb + 360-deg gate orbit + overhead Split-S dive ('free3d')",
    )
    parser.add_argument(
        "--legacy-baseline",
        action="store_true",
        help="Reproduce unmodified pre-Phase-2 camera/Hydra/clock bugs for before-vs-after analyzer comparison",
    )
    parser.add_argument(
        "--airframe",
        choices=["fpv5_6s", "iris"],
        default="fpv5_6s",
        help="Airframe dynamics profile: agile 0.600 kg 5-inch 6S (10.3:1 TWR) or stock 1.50 kg Iris",
    )
    parser.add_argument(
        "--ekf-source",
        choices=["px4_ekf2", "synthetic"],
        default="px4_ekf2",
        help="Publish live PX4 v1.14.3 EKF2 MAVLink states (px4_ekf2) or synthetic delayed GNSS/attitude",
    )
    parser.add_argument(
        "--unhardened-px4-ekf",
        action="store_true",
        help="Counterfactual: use stock Pegasus L1 GPS/Baro/6353km radius + PX4 110ms GPS delay defaults",
    )
    parser.add_argument(
        "--rtk-mode",
        choices=["fixed", "multipath", "dropout"],
        default="fixed",
        help="GNSS RTK environment regime (fixed carrier-phase lock, tree-canopy NLOS multipath, or dropout)",
    )
    parser.add_argument(
        "--clock-offset-us",
        type=int,
        default=0,
        help="Injected camera-to-IMU clock offset in microseconds (e.g. 8000 for +8.0 ms uncalibrated CSI skew)",
    )
    parser.add_argument(
        "--record-occlusion-depth",
        action="store_true",
        help="Record hidden RTX raytraced Euclidean depth (gt_depth_XXXX.bin) for dynamic tree-occlusion IoU grading",
    )
    parser.add_argument(
        "--gt-out-dir",
        type=Path,
        default=None,
        help="Directory to write hidden_gt_log.json for ar_fpv_perf_analyzer",
    )
    parser.add_argument(
        "--duration-s",
        type=float,
        default=0.0,
        help="Flight duration in seconds (0 = fly indefinitely until Ctrl+C / window closed)",
    )
    parser.add_argument(
        "--arena-preset",
        choices=["meadow_trees", "compound_urban_park"],
        default="meadow_trees",
        help="Arena USD environment: Milestone 3-5 'meadow_trees' or Parallel Track M 'compound_urban_park' (buildings, overhangs, glass, poles & trees)",
    )
    parser.add_argument(
        "--override-occlusion-glb",
        type=Path,
        default=None,
        help="Optional scanned .glb occlusion mesh path injected into arena_manifest.json while Isaac Sim renders full physical USD GT",
    )
    parser.add_argument("--ready-file", type=Path, default=None)
    parser.add_argument("--summary-json", type=Path, default=None)
    args = parser.parse_args()

    os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")

    args.arena_dir.mkdir(parents=True, exist_ok=True)
    board_png = args.arena_dir / "calibration_board_tag36h11.png"
    manifest_path = args.arena_dir / "arena_manifest.json"

    if args.arena_preset == "compound_urban_park":
        manifest = export_compound_arena_manifest(
            args.arena_dir, override_occlusion_glb=args.override_occlusion_glb
        )
        intr = manifest["intrinsics"]
        verts_enu, tris = None, None
        active_terrain_fn = compound_terrain_height_enu
    else:
        glb_path = args.arena_dir / "outdoor_arena_occlusion.glb"
        board_spec = generate_calibration_board_png(board_png, tex_px=2048)
        verts_enu, tris, mesh_stats = build_adaptive_arena_geometry_enu()
        glb_info = export_binary_glb_enu(glb_path, verts_enu, tris)
        intr = default_fisheye_intrinsics(mode_1080p=False)
        active_occ_glb = (
            str(args.override_occlusion_glb.resolve())
            if args.override_occlusion_glb is not None
            else str(glb_path)
        )
        manifest = {
            "coordinate_frame": "ENU_meters",
            "arena_preset": "meadow_trees",
            "intrinsics": intr,
            "calibration_board": board_spec,
            "calibration_board_texture_png": str(board_png),
            "occlusion_mesh_glb": active_occ_glb,
            "occlusion_mesh_stats": {**mesh_stats, **glb_info},
            "trees": [t.__dict__ for t in ARENA_TREES],
            "virtual_race_gates": list(VIRTUAL_RACE_GATES),
        }
        with open(manifest_path, "w", encoding="utf-8") as f:
            json.dump(manifest, f, indent=2)
        active_terrain_fn = terrain_height_enu

    elrs = LinuxElrsEvdevJoystick(args.joystick_dev, args.channel_map)
    has_hw_elrs = elrs.try_open()
    if has_hw_elrs:
        print(f"[live_px4_acro] ExpressLRS USB HID connected: '{elrs.device_name}' ({elrs.device_path})")
    else:
        print(
            "[live_px4_acro] No physical USB HID ExpressLRS controller detected on /dev/input/event*; "
            + ("running --autopilot-acro-smoke MAVLink flight!" if args.autopilot_acro_smoke else "listening for ROS 2 / MAVLink control.")
        )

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
        from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
        from isaacsim.sensors.camera.camera import Camera
        from pegasus.simulator.logic.backends.px4_mavlink_backend import (
            PX4MavlinkBackend,
            PX4MavlinkBackendConfig,
        )
        from pegasus.simulator.logic.dynamics import LinearDrag
        from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
        from pegasus.simulator.logic.sensors import Barometer, GPS, IMU, Magnetometer, Sensor
        from pegasus.simulator.logic.sensors.geo_mag_utils import (
            reprojection as pegasus_reprojection,
        )
        from pegasus.simulator.logic.thrusters import QuadraticThrustCurve
        from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
        from pegasus.simulator.params import ROBOTS
        from pxr import Gf, Usd, UsdGeom, UsdPhysics
        from pymavlink import mavutil
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from scipy.spatial.transform import Rotation
        from sensor_msgs.msg import Image as RosImage
        from sensor_msgs.msg import Imu as RosImu
        from sensor_msgs.msg import Joy as RosJoy
        from std_msgs.msg import String as RosString

        class LivePhysxMultirotor(Multirotor):
            """
            Fixes Pegasus 6.0 `Vehicle.update_state()` reading stale USD `get_world_transform_xform`
            inside `PHYSICS_POST_STEP` substeps (which hasn't flushed from PhysX tensors yet!), using
            the live PhysX tensor `quat_wxyz` already returned by `_body_rigid_prim.get_world_poses()`.
            """

            def update_state(self, dt: float, context=None):
                if self._body_rigid_prim is None:
                    super().update_state(dt, context)
                    return
                positions, orientations = self._body_rigid_prim.get_world_poses()
                pos = positions.numpy()[0].astype(np.float64)
                quat_wxyz = orientations.numpy()[0].astype(np.float64)
                linear_vels, angular_vels = self._body_rigid_prim.get_velocities()
                linear_vel = linear_vels.numpy()[0].astype(np.float64)
                ang_vel_world = angular_vels.numpy()[0].astype(np.float64)

                linear_acceleration = (
                    (linear_vel - self._state.linear_velocity) / dt if dt > 0.0 else np.zeros(3)
                )
                self._state.position = np.array(pos)
                q_xyzw = np.array(
                    [quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]], dtype=np.float64
                )
                q_norm = float(np.linalg.norm(q_xyzw))
                if q_norm > 1e-9:
                    q_xyzw /= q_norm
                else:
                    q_xyzw = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
                self._state.attitude = q_xyzw
                self._state.linear_velocity = np.array(linear_vel)
                rot_att = Rotation.from_quat(self._state.attitude)
                self._state.linear_body_velocity = rot_att.inv().apply(self._state.linear_velocity)
                self._state.angular_velocity = rot_att.inv().apply(np.array(ang_vel_world))
                self._state.linear_acceleration = linear_acceleration

        class ExactLockstepPX4Backend(PX4MavlinkBackend):
            """
            Eliminates PX4MavlinkBackend's `int(dt * 1e6) == 4166` (-160 us/s @ 240 Hz) microsecond
            truncation drift across long 30-60+ s free-3D pilot flights by tracking fractional us!
            """

            def __init__(self, config: PX4MavlinkBackendConfig) -> None:
                super().__init__(config)
                self._utime_rem_us: float = 0.0

            def update(self, dt: float):
                if self._received_first_hearbeat and (
                    not self._sensor_data.received_first_imu or self._sensor_data.new_imu_data
                ):
                    rem = (dt * 1_000_000.0 - float(int(dt * 1_000_000))) + self._utime_rem_us
                    extra_us = int(round(rem))
                    self._utime_rem_us = rem - float(extra_us)
                    self._current_utime += extra_us
                return super().update(dt)

        class LockstepMidpointImuSensor(IMU):
            """
            Fixes TWO Pegasus 6.0 `IMU` bugs uncovered on 34s free-3D orbit & Split-S flights:
              1) `@Sensor.update_at_rate` (`self._total_time >= 1.0 / 240.0`) missed ~10.4% of 240 Hz
                 PhysX substeps due to IEEE-754 float accumulation (`sensor_combined` dt=4.647 ms in
                 `.ulg`), causing `PX4MavlinkBackend` to stall `_current_utime` and drop 10.4% of
                 Delta-v and Delta-theta (`36.7 cm` lag & `1.3 deg` horizon swim @ 5G!).
              2) Stock `IMU.update()` projected `(v_k - v_{k-1})/dt - g` using endpoint `R(t_k)`
                 instead of SO(3) chord midpoint `R(t_{k-1/2})` (`1.8 m/s^2` cross-axis bias @ 1000 deg/s, 5G)
                 and omitted realistic +/-16G FC MEMS accelerometer full-scale saturation on crashes.
            """

            def __init__(self, config: dict, rng_gen: np.random.Generator) -> None:
                super().__init__(config)
                self._rng = rng_gen
                self._has_prev = False
                self._prev_vel_enu = np.zeros(3, dtype=np.float64)
                self._prev_R_enu_flu = np.eye(3, dtype=np.float64)
                self._r_ned_enu = np.array(
                    [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64
                )
                self._r_flu_frd = np.diag([1.0, -1.0, -1.0])

            def update(self, state, dt: float):
                dt_safe = max(1e-5, float(dt))
                vel_enu = np.array(state.linear_velocity, dtype=np.float64)
                q_xyzw = np.array(state.attitude, dtype=np.float64)
                qn = float(np.linalg.norm(q_xyzw))
                if qn < 1e-9:
                    q_xyzw = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
                else:
                    q_xyzw /= qn
                R_curr = Rotation.from_quat(q_xyzw).as_matrix()

                if not self._has_prev:
                    self._prev_vel_enu = vel_enu.copy()
                    self._prev_R_enu_flu = R_curr.copy()
                    self._has_prev = True
                    R_mid = R_curr
                    w_flu = np.array(state.angular_velocity, dtype=np.float64)
                    a_inertial = np.zeros(3, dtype=np.float64)
                else:
                    drot = Rotation.from_matrix(self._prev_R_enu_flu.T @ R_curr).as_rotvec()
                    R_mid = self._prev_R_enu_flu @ Rotation.from_rotvec(0.5 * drot).as_matrix()
                    w_flu = drot / dt_safe
                    a_inertial = (vel_enu - self._prev_vel_enu) / dt_safe
                    self._prev_vel_enu = vel_enu.copy()
                    self._prev_R_enu_flu = R_curr.copy()

                tau_g = self._gyroscope_bias_correlation_time
                sigma_g_d = (1.0 / math.sqrt(dt_safe)) * self._gyroscope_noise_density
                phi_g_d = math.exp(-dt_safe / tau_g)
                sigma_b_g_d = math.sqrt(
                    max(0.0, -self._gyroscope_random_walk**2 * tau_g * 0.5 * (math.exp(-2.0 * dt_safe / tau_g) - 1.0))
                )
                self._gyroscope_bias = phi_g_d * self._gyroscope_bias + self._rng.normal(0.0, sigma_b_g_d, 3)
                w_noisy_flu = w_flu + self._gyroscope_bias + self._rng.normal(0.0, sigma_g_d, 3)

                sigma_a_d = (1.0 / math.sqrt(dt_safe)) * self._accelerometer_noise_density
                f_body_flu = R_mid.T @ (a_inertial + np.array([0.0, 0.0, 9.80665], dtype=np.float64))
                f_noisy_flu = np.clip(
                    f_body_flu + self._rng.normal(0.0, sigma_a_d, 3),
                    -16.0 * 9.80665,
                    +16.0 * 9.80665,
                )

                R_ned_frd = self._r_ned_enu @ R_curr @ self._r_flu_frd
                self._state = {
                    "orientation": Rotation.from_matrix(R_ned_frd).as_quat(),
                    "angular_velocity": self._r_flu_frd @ w_noisy_flu,
                    "linear_acceleration": self._r_flu_frd @ f_noisy_flu,
                }
                return self._state

        class WmmMatchedCleanMagnetometer(Magnetometer):
            """
            WMM2020-matched magnetometer for RTK/dual-antenna SITL consistency:
            Eliminates Pegasus 6.0 `geo_mag_utils.py`'s `int(-9.138 / 10) == 0` truncation bug and
            1-deg integer table mismatch against PX4 v1.14.3's `geo_magnetic_tables.hpp` WMM2020
            field at `(38.736832, -9.137977)` (`decl=-0.025526 rad`, `incl=+0.914940 rad`,
            `strength=0.439711 Ga`), so PX4 `EKF2` pad heading AND `haglYawResetReq()` in-flight
            field predictions share 0.000 deg skew against geodetic RTK NED (while the +3.40 deg
            no-cheat EKF yaw perturbation remains 100% active for PadCalibrator!).
            """

            def __init__(self, update_hz: float, rng_gen: np.random.Generator) -> None:
                super().__init__({"update_rate": update_hz, "noise_density": 0.0, "random_walk": 0.0})
                self._rng = rng_gen

            @Sensor.update_at_rate
            def update(self, state, dt: float):
                # Exact PX4 v1.14.3 WMM2020 Earth magnetic vector at Pegasus default Lisbon origin
                # plus 0.12 mGauss realistic thermal dither so PX4 DataValidator never flags
                # constant stationary float32 samples as `MAG #0 failed: STALE!`
                # Pure horizontal WMM2020 North/East component (`Z_ned=0` under `EKF2_MAG_TYPE=1`
                # 2D heading fusion) prevents +3.37 deg landing-skid pitch tilt from projecting
                # vertical magnetic dip (`tan(52.4 deg) * pitch_err`) into a false 0.30 deg pad yaw offset!
                decl_rad = -0.0255263
                incl_rad = 0.9149403
                strength_ga = 0.4397110
                horiz_ga = strength_ga * math.cos(incl_rad)
                b_ned = np.array(
                    [
                        horiz_ga * math.cos(decl_rad),
                        horiz_ga * math.sin(decl_rad),
                        0.0,
                    ],
                    dtype=np.float64,
                )
                r_ned_enu = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
                r_flu_frd = np.diag([1.0, -1.0, -1.0])
                R_enu_flu_m = Rotation.from_quat(state.attitude).as_matrix()
                R_ned_frd_m = r_ned_enu @ R_enu_flu_m @ r_flu_frd
                b_frd = (R_ned_frd_m.T @ b_ned) + self._rng.normal(0.0, 1.2e-4, 3)
                self._state = {"magnetic_field": [float(b_frd[0]), float(b_frd[1]), float(b_frd[2])]}
                return self._state
        # Pegasus uses EARTH_RADIUS = 6353000.0 m whereas PX4 MapProjection uses 6371000.0 m (+2.83 mm/m mismatch).
        PX4_TO_PEGASUS_EARTH_SCALE = 6353000.0 / 6371000.0

        class RtkFpvGpsSensor(GPS):
            """
            RTK-capable GNSS sensor for Pegasus -> PX4 HIL_GPS:
            - Fixes Pegasus 6353 km vs PX4 6371 km spherical Earth scale mismatch (+4.7 cm @ 16.5 m).
            - Rounds degE7 lat/lon & mm altitude before PX4MavlinkBackend's `int()` floor truncation.
            - Models carrier-phase RTK Fixed (`fix_type=6`, sigma_xy=4 mm, sigma_z=6 mm) as well as
              tree-canopy NLOS multipath spikes (`--rtk-mode multipath`) and GNSS dropout (`--rtk-mode dropout`).
            """

            def __init__(self, rtk_mode: str, update_hz: float, rng_gen: np.random.Generator) -> None:
                super().__init__(
                    {
                        "fix_type": 6 if rtk_mode == "fixed" else 4,
                        "eph": 2.0,
                        "epv": 2.0,
                        "sattelites_visible": 18,
                        "gps_xy_random_walk": 0.0,
                        "gps_z_random_walk": 0.0,
                        "gps_xy_noise_density": 0.0,
                        "gps_z_noise_density": 0.0,
                        "update_rate": update_hz,
                    }
                )
                self._rtk_mode = rtk_mode
                self._rng = rng_gen
                self._canopy_bias = np.zeros(3, dtype=np.float64)
                self._clean_open_sky_epochs = 100
                self._substep_counter = 0
                self._substep_stride = max(1, int(round(240.0 / max(1.0, float(update_hz)))))
                self.current_rtk_fixed = True
                self.current_pos_std_m = 0.012
                self.current_att_std_rad = 0.0055

            def update(self, state, dt: float):
                self._substep_counter += 1
                if (self._substep_counter % self._substep_stride) != 0:
                    return None
                pos = np.array(state.position, dtype=np.float64)
                vel = np.array(state.linear_velocity, dtype=np.float64)

                near_canopy = False
                if self._rtk_mode == "multipath" and pos[0] > 3.5:
                    if args.arena_preset == "compound_urban_park":
                        for tr in COMPOUND_TREES:
                            tree_top_m = float(tr["h_trunk"] + tr["h_can"] + 0.35)
                            if (
                                float(pos[2]) <= tree_top_m
                                and math.hypot(float(pos[0]) - float(tr["x"]), float(pos[1]) - float(tr["y"]))
                                < (float(tr["r_can"]) + 0.45)
                            ):
                                near_canopy = True
                                break
                        if (
                            not near_canopy
                            and 17.8 <= float(pos[0]) <= 23.8
                            and -3.6 <= float(pos[1]) <= -0.35
                            and float(pos[2]) <= 4.10
                        ):
                            near_canopy = True
                    else:
                        for tr in ARENA_TREES:
                            tree_top_m = tr.trunk_height_m + tr.canopy_height_m + 0.35
                            if (
                                float(pos[2]) <= tree_top_m
                                and math.hypot(float(pos[0]) - tr.x_enu, float(pos[1]) - tr.y_enu)
                                < (tr.canopy_radius_m + 0.45)
                            ):
                                near_canopy = True
                                break

                if self._rtk_mode == "fixed":
                    noise_p = self._rng.normal(0.0, [0.0035, 0.0035, 0.0050])
                    self.current_rtk_fixed = True
                    self.current_pos_std_m = 0.012
                    self.current_att_std_rad = 0.0055
                    fix_t, eph_cm, epv_cm = 6, 1.0, 1.0
                elif self._rtk_mode == "multipath" and near_canopy:
                    # Tree-canopy NLOS bounce: u-blox ZED-F9P drops from RTK Fixed (6) to Float/DGPS (4)
                    # with inflated 2.8 m HACC / 3.5 m VACC (`eph_cm=280, epv_cm=350`) and 20-30 cm spikes!
                    self._canopy_bias = 0.85 * self._canopy_bias + self._rng.normal(0.0, [0.09, 0.09, 0.11])
                    noise_p = self._canopy_bias + np.array([0.14, -0.11, 0.12], dtype=np.float64)
                    self._clean_open_sky_epochs = 0
                    self.current_rtk_fixed = False
                    self.current_pos_std_m = 0.240
                    self.current_att_std_rad = 0.0065
                    fix_t, eph_cm, epv_cm = 4, 280.0, 350.0
                elif self._rtk_mode == "dropout" and pos[0] > 4.0:
                    self._canopy_bias += np.array([0.12, -0.09, 0.06], dtype=np.float64) * dt
                    noise_p = self._canopy_bias
                    self._clean_open_sky_epochs = 0
                    self.current_rtk_fixed = False
                    self.current_pos_std_m = 0.350
                    self.current_att_std_rad = 0.0075
                    fix_t, eph_cm, epv_cm = 3, 400.0, 500.0
                else:
                    self._canopy_bias *= 0.7
                    self._clean_open_sky_epochs += 1
                    noise_p = self._rng.normal(0.0, [0.0035, 0.0035, 0.0050])
                    # With EKF2_TAU_POS = 25 ms and 24 Hz RTK updates, PX4 EKF2 bleeds off any
                    # absorbed float-GPS residual back to <1.0 cm within 4 clean open-sky epochs
                    # (167 ms = 6.7 * TAU_POS) before re-asserting RTK Fixed!
                    if self._clean_open_sky_epochs >= 4:
                        self.current_rtk_fixed = True
                        self.current_pos_std_m = 0.012
                        self.current_att_std_rad = 0.0055
                    else:
                        self.current_rtk_fixed = False
                        self.current_pos_std_m = 0.240
                        self.current_att_std_rad = 0.0065
                    fix_t, eph_cm, epv_cm = 6, 1.0, 1.0

                pos_meas = pos + noise_p
                pos_scaled = np.array(
                    [
                        pos_meas[0] * PX4_TO_PEGASUS_EARTH_SCALE,
                        pos_meas[1] * PX4_TO_PEGASUS_EARTH_SCALE,
                        pos_meas[2],
                    ],
                    dtype=np.float64,
                )
                lat_rad, lon_rad = pegasus_reprojection(
                    pos_scaled, np.radians(self._origin_lat), np.radians(self._origin_lon)
                )
                lat_gt, lon_gt = pegasus_reprojection(
                    np.array(
                        [pos[0] * PX4_TO_PEGASUS_EARTH_SCALE, pos[1] * PX4_TO_PEGASUS_EARTH_SCALE, pos[2]],
                        dtype=np.float64,
                    ),
                    np.radians(self._origin_lat),
                    np.radians(self._origin_lon),
                )
                lat_deg = float(np.degrees(lat_rad))
                lon_deg = float(np.degrees(lon_rad))
                # Pre-bias by +0.5 LSB so PX4MavlinkBackend's `int(deg * 1e7)` rounds instead of truncating
                lat_deg += math.copysign(0.5e-7, lat_deg)
                lon_deg += math.copysign(0.5e-7, lon_deg)
                alt_m = float(pos_meas[2] + self._origin_alt)
                alt_m += math.copysign(0.5e-3, alt_m)

                vel_xy = vel[:2]
                horiz_spd = float(np.linalg.norm(vel_xy))
                vn = float(vel_xy[1]) + (math.copysign(0.5e-2, float(vel_xy[1])) if abs(vel_xy[1]) > 1e-4 else 0.0)
                ve = float(vel_xy[0]) + (math.copysign(0.5e-2, float(vel_xy[0])) if abs(vel_xy[0]) > 1e-4 else 0.0)
                vd = float(-vel[2]) + (math.copysign(0.5e-2, float(-vel[2])) if abs(vel[2]) > 1e-4 else 0.0)
                # 655.35 * 100 == 65535 -> PX4 SimulatorMavlink decodes COG=NAN when stationary (<0.25 m/s)!
                cog_deg = (math.degrees(math.atan2(ve, vn)) % 360.0) if horiz_spd >= 0.25 else 655.35

                self._state = {
                    "latitude": lat_deg,
                    "longitude": lon_deg,
                    "altitude": alt_m,
                    "speed": horiz_spd,
                    "velocity_north": vn,
                    "velocity_east": ve,
                    "velocity_down": vd,
                    "fix_type": fix_t,
                    "eph": eph_cm,
                    "epv": epv_cm,
                    "cog": cog_deg,
                    "sattelites_visible": 18,
                    "latitude_gt": lat_gt,
                    "longitude_gt": lon_gt,
                    "altitude_gt": float(pos[2] + self._origin_alt),
                }
                return self._state

        # Harmonic PhysX step rate (2x render FPS = 240 Hz @ 120 FPS) + explicit 120 Hz Omniverse Kit
        # manual loop step size fixes TWO Pegasus 6.0 bugs uncovered in Round 2:
        #   1) PegasusInterface.initialize_world() left `rendering_dt` unimplemented (TODO), leaving
        #      Omniverse Kit at 60 Hz (16.67 ms/tick = 2x time distortion vs 8.33 ms timestamps!).
        #   2) Non-harmonic 250 Hz physics vs 60/120 Hz render caused 4-vs-5 (or 2-vs-3) substep sawtooths!
        rendering_dt_s = 1.0 / float(args.fps)
        physics_hz = 250.0 if args.legacy_baseline else (2.0 * float(args.fps))
        physics_dt_s = 1.0 / physics_hz

        pg = PegasusInterface()
        pg.set_world_settings(
            physics_dt=physics_dt_s, stage_units_in_meters=1.0, rendering_dt=rendering_dt_s
        )
        pg.initialize_world()

        stage = omni.usd.get_context().get_stage()
        if args.arena_preset == "compound_urban_park":
            populate_compound_urban_park_usd_stage(stage, board_png, args.arena_dir / "textures")
        else:
            populate_isaac_usd_stage(stage, board_png, verts_enu, tris)
        if not args.legacy_baseline:
            stage.SetTimeCodesPerSecond(float(args.fps))
            omni.timeline.get_timeline_interface().set_time_codes_per_second(float(args.fps))
            try:
                from omni.kit.loop import _loop as omni_loop

                loop_runner = omni_loop.acquire_loop_interface()
                loop_runner.set_manual_step_size(rendering_dt_s)
                loop_runner.set_manual_mode(True)
            except Exception as exc:
                print(f"[live_px4_acro] Warning: omni.kit.loop manual step setup fallback: {exc}")

        rng = np.random.default_rng(20261223)
        rtk_gps_sensor: Optional[RtkFpvGpsSensor] = None

        # Inject official PX4 `px4-rc.params` boot hook via PATH before `ekf2 start` executes in
        # `ROMFS/px4fmu_common/init.d-posix/rcS`, so `EstimatorInterface::initialise_interface()`
        # allocates `_imu_buffer` and `_output_predictor` for `EKF2_GPS_DELAY=0.0` (20 ms = 2
        # samples) at boot instead of the hardcoded 110 ms UART default (11 samples = 137.5 ms)!
        _px4_rc_tmpdir = None
        if not args.unhardened_px4_ekf and not args.legacy_baseline:
            import tempfile as _tempfile

            _px4_rc_tmpdir = _tempfile.TemporaryDirectory(prefix="ar_fpv_px4_rc_")
            _rc_params_file = Path(_px4_rc_tmpdir.name) / "px4-rc.params"
            _fpv5_rate_params = (
                "param set MC_ROLLRATE_D 0.0008\n"
                "param set MC_PITCHRATE_D 0.0008\n"
                if args.airframe == "fpv5_6s"
                else ""
            )
            _rc_params_file.write_text(
                "#!/bin/sh\n"
                "param set EKF2_GPS_DELAY 0.0\n"
                "param set EKF2_EV_DELAY 0.0\n"
                "param set EKF2_HGT_REF 1\n"
                "param set EKF2_BARO_CTRL 0\n"
                "param set EKF2_MAG_TYPE 1\n"
                "param set EKF2_DECL_TYPE 0\n"
                "param set EKF2_MAG_DECL -1.462549\n"
                "param set EKF2_MAG_NOISE 0.005\n"
                "param set EKF2_TAU_VEL 0.020\n"
                "param set EKF2_TAU_POS 0.025\n"
                "param set EKF2_GPS_P_NOISE 0.008\n"
                "param set EKF2_GPS_V_NOISE 0.014\n"
                "param set EKF2_ACC_B_NOISE 0.0001\n"
                "param set EKF2_ABL_LIM 0.04\n"
                "param set EKF2_ABL_ACCLIM 12.0\n"
                "param set EKF2_GPS_P_GATE 100.0\n"
                "param set EKF2_GPS_V_GATE 100.0\n"
                + _fpv5_rate_params,
                encoding="utf-8",
            )
            _rc_params_file.chmod(0o755)
            os.environ["PATH"] = f"{_px4_rc_tmpdir.name}:{os.environ.get('PATH', '')}"

        # Spawn live dynamic Pegasus Multirotor backed by PX4-Autopilot v1.14.3 SITL on Launch Pad (0, 0, 0.08) ENU
        px4_dir = os.path.expanduser(pg.px4_path)
        mav_cfg = PX4MavlinkBackendConfig(
            {
                "vehicle_id": 0,
                "px4_autolaunch": True,
                "px4_dir": px4_dir,
                "px4_vehicle_model": pg.px4_default_airframe,
                "enable_lockstep": True,
                "update_rate": physics_hz,
            }
        )
        mav_backend = (
            PX4MavlinkBackend(mav_cfg)
            if (args.unhardened_px4_ekf or args.legacy_baseline)
            else ExactLockstepPX4Backend(mav_cfg)
        )
        m_cfg = MultirotorConfig()
        m_cfg.backends = [mav_backend]
        if args.airframe == "fpv5_6s" and not args.legacy_baseline:
            # 0.600 kg 5" 6S FPV Freestyle/Race Quad: 4 * 1.25e-5 * 1100^2 = 60.5 N max thrust (10.28:1 TWR!)
            m_cfg.thrust_curve = QuadraticThrustCurve(
                {
                    "rotor_constant": [1.25e-5, 1.25e-5, 1.25e-5, 1.25e-5],
                    "rolling_moment_coefficient": [1.2e-6, 1.2e-6, 1.2e-6, 1.2e-6],
                    "max_rotor_velocity": [1100.0, 1100.0, 1100.0, 1100.0],
                }
            )
            m_cfg.drag = LinearDrag([0.22, 0.22, 0.35])

        imu_sensor = None
        mag_sensor = None
        if not args.unhardened_px4_ekf and not args.legacy_baseline:
            # 24 Hz (10-substep exact harmonic of 240 Hz PhysX; u-blox ZED-F9P 25 Hz raw RTK mode)
            rtk_gps_sensor = RtkFpvGpsSensor(args.rtk_mode, 24.0, rng)
            imu_sensor = LockstepMidpointImuSensor(
                {
                    "update_rate": physics_hz,
                    "gyroscope": {
                        "noise_density": 1.5e-4,
                        "random_walk": 1.0e-5,
                        "turn_on_bias_sigma": 0.0,
                    },
                    "accelerometer": {
                        "noise_density": 1.5e-3,
                        "random_walk": 1.0e-3,
                        "turn_on_bias_sigma": 0.0,
                    },
                },
                rng,
            )
            mag_sensor = WmmMatchedCleanMagnetometer(physics_hz, rng)
            m_cfg.sensors = [
                Barometer({"update_rate": physics_hz}),
                imu_sensor,
                mag_sensor,
                rtk_gps_sensor,
            ]

        vehicle_cls = Multirotor if args.legacy_baseline else LivePhysxMultirotor
        vehicle = vehicle_cls(
            "/World/quadrotor",
            ROBOTS["Iris"],
            0,
            [0.0, 0.0, 0.058],
            Rotation.from_euler("XYZ", [0.0, 0.0, 0.0], degrees=True).as_quat(),
            config=m_cfg,
        )

        if args.airframe == "fpv5_6s" and not args.legacy_baseline:
            body_prim = stage.GetPrimAtPath("/World/quadrotor/body")
            if body_prim.IsValid():
                mass_api = UsdPhysics.MassAPI.Apply(body_prim)
                mass_api.GetMassAttr().Set(0.580)  # + 4 * 0.005 kg rotors = 0.600 kg AUW
                mass_api.GetDiagonalInertiaAttr().Set(Gf.Vec3f(0.0045, 0.0048, 0.0085))

        p_body_cam_flu = np.array([0.11, 0.00, 0.035], dtype=np.float64)
        true_uptilt_deg = 28.0  # Nominal 26.2 + 1.8 deg physical mount offset
        _, R_flu_rdf_true = build_T_flu_rdf(p_body_cam_flu, true_uptilt_deg)
        p_body_gnss_flu = np.array([-0.04, 0.00, +0.03], dtype=np.float64)
        camera_clock_offset_us = (
            +8000 if (args.legacy_baseline and args.clock_offset_us == 0) else int(args.clock_offset_us)
        )
        true_gyro_bias_rdf = np.array([+0.018, -0.014, +0.011], dtype=np.float64)

        # No-cheat initial EKF yaw (+3.4 deg) & datum (+4, -3, +6 cm) perturbations cancelled solely by PadCalibrator!
        if args.legacy_baseline:
            R_ekf_yaw_off = np.eye(3, dtype=np.float64)
            init_ekf_datum_off_enu = np.zeros(3, dtype=np.float64)
        else:
            R_ekf_yaw_off = Rotation.from_euler("z", 3.4, degrees=True).as_matrix()
            init_ekf_datum_off_enu = np.array([+0.04, -0.03, +0.06], dtype=np.float64)

        ego_mesh_visible = True
        enable_depth_gt = bool(args.record_occlusion_depth)
        if args.legacy_baseline:
            # Legacy baseline bug reproduction: root camera updated AFTER sim_app.update()
            cam = Camera(
                prim_path="/World/FpvFisheyeCamera",
                frequency=args.fps,
                resolution=(int(intr["width"]), int(intr["height"])),
            )
            configure_fpv_fisheye_camera(cam, intr, enable_depth_gt=enable_depth_gt)
        else:
            # Keep the full airframe & spinning propellers visible! Parent FPV fisheye camera directly
            # under /World/quadrotor/body at nose x=+0.11 m (clear ahead of Iris's +0.0776 m fuselage
            # nose so only the peripheral lower-corner rotors appear rigidly fixed in frame!).
            cam_prim_path = "/World/quadrotor/body/FpvFisheyeCamera"
            cam = Camera(
                prim_path=cam_prim_path,
                frequency=args.fps,
                resolution=(int(intr["width"]), int(intr["height"])),
            )
            configure_fpv_fisheye_camera(cam, intr, enable_depth_gt=enable_depth_gt)
            pos_local_usd, quat_local_wxyz = compute_usd_camera_pose_from_enu_rdf(
                p_body_cam_flu, R_flu_rdf_true
            )
            cam.set_local_pose(pos_local_usd, quat_local_wxyz, camera_axes="usd")

        R_ned_enu = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=np.float64)
        R_flu_frd = np.diag([1.0, -1.0, -1.0])

        # Connect pymavlink directly to PX4 v1.14.3 Onboard/Offboard UDP port 14540
        mav = mavutil.mavlink_connection("udpin:127.0.0.1:14540", source_system=255)

        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("ar_fpv_live_px4_acro_node")

        qos_imu = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=8192,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_ekf = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2048,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_img = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=256,
            durability=DurabilityPolicy.VOLATILE,
        )

        pub_imu = node.create_publisher(RosImu, "/ar_fpv/air/camera_imu", qos_imu)
        pub_ekf_pose = node.create_publisher(PoseStamped, "/ar_fpv/air/px4_ekf2_ned_frd", qos_ekf)
        pub_ekf_twist = node.create_publisher(TwistStamped, "/ar_fpv/air/px4_twist_ned_frd", qos_ekf)
        pub_img = node.create_publisher(RosImage, "/ar_fpv/air/camera/image_raw", qos_img)
        pub_status = node.create_publisher(RosString, "/ar_fpv/air/sim_status", qos_ekf)

        ros_joy_axes = [0.0, 0.0, -1.0, 0.0, -1.0]

        def on_ros_joy(msg: RosJoy) -> None:
            for k in range(min(5, len(msg.axes))):
                ros_joy_axes[k] = float(msg.axes[k])

        node.create_subscription(RosJoy, "/ar_fpv/pilot/joy", on_ros_joy, 16)

        def us_to_ros_time(ts_us: int) -> RosTime:
            msg = RosTime()
            msg.sec = int(ts_us // 1_000_000)
            msg.nanosec = int((ts_us % 1_000_000) * 1000)
            return msg

        timeline = omni.timeline.get_timeline_interface()
        timeline.play()

        # Wait for PX4 v1.14.3 MAVLink HEARTBEAT while stepping Pegasus lockstep physics
        px4_heartbeat_ok = False
        t_boot0 = time.monotonic()
        while (time.monotonic() - t_boot0) < 25.0:
            sim_app.update()
            hb = mav.recv_match(type="HEARTBEAT", blocking=False)
            if hb is not None and hb.get_srcSystem() == 1:
                mav.target_system = hb.get_srcSystem()
                mav.target_component = hb.get_srcComponent()
                px4_heartbeat_ok = True
                break

        if px4_heartbeat_ok:
            print(
                f"[live_px4_acro] PX4 v1.14.3 SITL connected (sys={mav.target_system}, comp={mav.target_component}, "
                f"airframe={args.airframe}, ekf_source={args.ekf_source}, unhardened_ekf={args.unhardened_px4_ekf})!"
            )
            int32_params = [
                (b"COM_RCL_EXCEPT", 7),
                (b"NAV_RCL_ACT", 0),
                (b"COM_RC_IN_MODE", 1),
                (b"COM_ARM_WO_GPS", 1),
            ]
            float_params = [
                (b"MC_ACRO_R_MAX", 540.0 if args.airframe == "fpv5_6s" else 420.0),
                (b"MC_ACRO_P_MAX", 540.0 if args.airframe == "fpv5_6s" else 420.0),
                (b"MC_ACRO_Y_MAX", 400.0 if args.airframe == "fpv5_6s" else 320.0),
                (b"MC_ACRO_EXPO", 0.30),
                (b"MC_ACRO_EXPO_Y", 0.25),
            ]
            if args.airframe == "fpv5_6s" and not args.legacy_baseline:
                float_params.extend(
                    [
                        (b"MC_ROLLRATE_P", 0.036),
                        (b"MC_ROLLRATE_I", 0.050),
                        (b"MC_ROLLRATE_D", 0.00065),
                        (b"MC_PITCHRATE_P", 0.036),
                        (b"MC_PITCHRATE_I", 0.050),
                        (b"MC_PITCHRATE_D", 0.00065),
                        (b"MC_YAWRATE_P", 0.055),
                        (b"MC_YAWRATE_I", 0.035),
                        (b"MC_ROLL_P", 9.5),
                        (b"MC_PITCH_P", 9.0),
                        (b"MC_ROLLRATE_MAX", 540.0),
                        (b"MC_PITCHRATE_MAX", 540.0),
                        (b"MPC_THR_HOVER", 0.30),
                    ]
                )
            if not args.unhardened_px4_ekf and not args.legacy_baseline:
                # Harden PX4 v1.14.3 EKF2 for RTK Fixed + zero-delay Pegasus HIL_GPS (Source of Truth Sec. 3.4):
                # - EKF2_HGT_REF = 1 (GNSS RTK primary height reference instead of 0 = Barometer!)
                # - EKF2_BARO_CTRL = 0 (suppress 8.5 cm barometer drift from pulling vertical ground-lock)
                # - EKF2_GPS_DELAY = 0.0 ms (matches Pegasus GPS 0 ms latency instead of 110 ms UART default!)
                # - EKF2_GPS_P_GATE / V_GATE = 100.0 (prevents 5-sigma GPS lockout after high-G maneuvers!)
                int32_params.extend(
                    [
                        (b"EKF2_HGT_REF", 1),
                        (b"EKF2_BARO_CTRL", 0),
                        (b"EKF2_MAG_TYPE", 1),
                        (b"EKF2_DECL_TYPE", 0),
                        (b"FD_FAIL_P", 0),
                        (b"FD_FAIL_R", 0),
                    ]
                )
                float_params.extend(
                    [
                        (b"EKF2_MAG_DECL", -1.462549),
                        (b"EKF2_MAG_NOISE", 0.005),
                        (b"EKF2_REQ_GPS_H", 0.1),
                        (b"EKF2_GPS_DELAY", 0.0),
                        (b"EKF2_EV_DELAY", 0.0),
                        (b"EKF2_TAU_VEL", 0.020),
                        (b"EKF2_TAU_POS", 0.025),
                        (b"EKF2_GPS_P_NOISE", 0.008),
                        (b"EKF2_GPS_V_NOISE", 0.014),
                        (b"EKF2_ACC_B_NOISE", 0.0001),
                        (b"EKF2_ABL_LIM", 0.04),
                        (b"EKF2_ABL_ACCLIM", 12.0),
                        (b"EKF2_GPS_P_GATE", 100.0),
                        (b"EKF2_GPS_V_GATE", 100.0),
                        (b"EKF2_BARO_NOISE", 3.5),
                    ]
                )
                if args.airframe == "fpv5_6s":
                    # Scale rate D-term via post-boot MAVLink PARAM_SET (after rc.mc_defaults)
                    # to match fpv5_6s's 6.4x lighter roll/pitch inertia without attenuating P!
                    float_params.extend(
                        [
                            (b"MC_ROLLRATE_D", 0.0008),
                            (b"MC_PITCHRATE_D", 0.0008),
                        ]
                    )

            for _pass in range(2):
                for pname, pval in int32_params:
                    mav.mav.param_set_send(
                        mav.target_system,
                        mav.target_component,
                        pname,
                        mav_pack_int32_as_float(pval),
                        mavutil.mavlink.MAV_PARAM_TYPE_INT32,
                    )
                for pname, fval in float_params:
                    mav.mav.param_set_send(
                        mav.target_system,
                        mav.target_component,
                        pname,
                        float(fval),
                        mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                    )
                if not args.unhardened_px4_ekf:
                    # Request 200 Hz (5000 us) ATTITUDE_QUATERNION (31), LOCAL_POSITION_NED (32) and
                    # ODOMETRY (331: single EKF2 `timestamp_sample` for pos+att+vel+rates)
                    for msg_id in (31, 32, 331):
                        mav.mav.command_long_send(
                            mav.target_system,
                            mav.target_component,
                            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                            0,
                            float(msg_id),
                            5000.0,
                            0,
                            0,
                            0,
                            0,
                            0,
                        )
                warmup_ticks = 140 if _pass == 0 else 420
                for _ in range(warmup_ticks):
                    sim_app.update()
                    while mav.recv_match(blocking=False) is not None:
                        pass

        if args.ready_file is not None:
            args.ready_file.parent.mkdir(parents=True, exist_ok=True)
            args.ready_file.write_text("ready\n", encoding="utf-8")

        # Wait up to 12 s for C++20 ar_fpv_ros2_sitl_bridge UDPv4 subscriber (draining stale MAVLink!)
        latest_seen_boot_ms: Optional[int] = None
        t_sub0 = time.monotonic()
        while (time.monotonic() - t_sub0) < 12.0:
            sim_app.update()
            while True:
                ms = mav.recv_match(blocking=False)
                if ms is None:
                    break
                if ms.get_type() in ("LOCAL_POSITION_NED", "ATTITUDE_QUATERNION"):
                    latest_seen_boot_ms = int(ms.time_boot_ms)
            rclpy.spin_once(node, timeout_sec=0.005)
            if (
                pub_img.get_subscription_count() > 0
                and pub_imu.get_subscription_count() > 0
                and pub_ekf_pose.get_subscription_count() > 0
                and pub_ekf_twist.get_subscription_count() > 0
                and pub_status.get_subscription_count() > 0
            ):
                break

        t_base_us = 1_000_000
        rng = np.random.default_rng(20261223)
        if rtk_gps_sensor is not None:
            rtk_gps_sensor._rng = np.random.default_rng(20261224)
        if imu_sensor is not None:
            imu_sensor._rng = np.random.default_rng(20261225)
        if mag_sensor is not None:
            mag_sensor._rng = np.random.default_rng(20261226)
        step_dt_us = int(round(1_000_000.0 / float(args.fps)))
        sim_t0_s = float(SimulationManager.get_simulation_time())
        t_curr_us = t_base_us
        last_imu_us = t_base_us - 1000
        frame_idx = 0
        last_published_render_time_s = -1.0
        px4_armed = False
        offboard_engaged = False
        max_alt_m = 0.0
        max_east_m = 0.0
        max_speed_mps = 0.0
        max_omega_deg_s = 0.0
        px4_ekf_msgs_rx = 0
        px4_ekf_msgs_published = 0
        latest_px4_ned_pos: Optional[np.ndarray] = None
        latest_px4_ned_vel: Optional[np.ndarray] = None
        latest_px4_ned_quat_xyzw: Optional[np.ndarray] = None
        latest_px4_frd_omega: Optional[np.ndarray] = None
        last_published_px4_ekf_us = 0
        alt_int_err = 0.0
        crashed_on_ground = False
        latest_body_accel_g = 1.0
        canopy_synth_drift_enu = np.zeros(3, dtype=np.float64)

        last_arm_cmd_s = -10.0
        last_mode_cmd_s = -10.0
        first_armed_rel_s: Optional[float] = None
        px4_custom_main_mode = 0
        bridge_ever_subscribed = False
        default_dur = (
            16.55
            if (args.stress_test and args.acro_profile == "free3d")
            else (9.25 if args.stress_test else (7.5 if args.autopilot_acro_smoke else 1e9))
        )
        max_sim_s = args.duration_s if args.duration_s > 0.0 else default_dur

        # Track actual camera pose active during each RTX sim_app.update() tick so we account for
        # Omniverse Hydra's 2-tick OgnSdPostRenderVarToHost double-buffer delay!
        hydra_render_fifo: deque = deque(maxlen=8)
        gt_blackbox_frames: List[Dict[str, object]] = []
        prev_raw_depth_f32: Optional[np.ndarray] = None
        prev_rgba_sub: Optional[np.ndarray] = None
        rtime_offset_samples: List[float] = []
        last_saved_depth_fi: int = -100
        st0 = vehicle.state
        p_enu = np.array(st0.position, dtype=np.float64)
        q0_enu_flu = np.array(st0.attitude, dtype=np.float64)
        if np.linalg.norm(q0_enu_flu) < 1e-6:
            q0_enu_flu = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
        v_enu = np.array(st0.linear_velocity, dtype=np.float64)
        R_enu_flu = Rotation.from_quat(q0_enu_flu).as_matrix()
        prev_phys_t_us = t_base_us
        prev_phys_p_enu = p_enu.copy()
        prev_phys_v_enu = v_enu.copy()
        prev_phys_a_enu = np.zeros(3, dtype=np.float64)
        prev_phys_R_enu_flu = R_enu_flu.copy()
        prev_phys_omega_flu = np.array(st0.angular_velocity, dtype=np.float64)
        prev_chord_omega_flu = prev_phys_omega_flu.copy()

        physx_substeps: deque = deque(maxlen=64)
        physx_substep_counter = 0

        def on_physx_post_step(_dt: float, _ctx=None) -> None:
            nonlocal physx_substep_counter
            physx_substep_counter += 1
            t_sub_us = t_base_us + int(round(physx_substep_counter * physics_dt_s * 1e6))
            stv = vehicle.state
            q_sub = np.array(stv.attitude, dtype=np.float64)
            if np.linalg.norm(q_sub) < 1e-6:
                q_sub = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
            R_sub = Rotation.from_quat(q_sub).as_matrix()
            p_sub = np.array(stv.position, dtype=np.float64)
            v_sub = np.array(stv.linear_velocity, dtype=np.float64)
            w_sub = np.array(stv.angular_velocity, dtype=np.float64)
            a_sub = np.array(stv.linear_acceleration, dtype=np.float64)
            g_sub = float(np.linalg.norm(a_sub + np.array([0.0, 0.0, 9.80665])) / 9.80665)
            physx_substeps.append((t_sub_us, p_sub, v_sub, R_sub, w_sub, g_sub))

        cb_phys_imu = None
        if not args.legacy_baseline:
            cb_phys_imu = SimulationManager.register_callback(
                on_physx_post_step, event=SimulationEvent.PHYSICS_POST_STEP, order=50
            )
        prev_cam_p_for_legacy = p_enu + R_enu_flu @ p_body_cam_flu
        prev_cam_R_for_legacy = R_enu_flu @ R_flu_rdf_true
        if args.legacy_baseline:
            pos_usd0, quat_wxyz0 = compute_usd_camera_pose_from_enu_rdf(
                prev_cam_p_for_legacy, prev_cam_R_for_legacy
            )
            cam.set_world_pose(pos_usd0, quat_wxyz0, camera_axes="usd")

        pending_ekf_outbox: List[Tuple[int, np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = []
        pending_pos_boot_ms: Optional[int] = None
        px4_boot_us_at_t0: Optional[int] = (
            int(latest_seen_boot_ms) * 1000 if latest_seen_boot_ms is not None else None
        )
        px4_odom_us_at_t0: Optional[int] = None
        # Drain any remaining pre-t0 MAVLink messages and latch the newest PX4 time_boot_ms / time_usec at sim_t0_s!
        while True:
            m0 = mav.recv_match(blocking=False)
            if m0 is None:
                break
            if m0.get_type() in ("LOCAL_POSITION_NED", "ATTITUDE_QUATERNION"):
                px4_boot_us_at_t0 = int(m0.time_boot_ms) * 1000
            elif m0.get_type() == "ODOMETRY":
                px4_odom_us_at_t0 = int(m0.time_usec)

        nonlocal_odometry_seen = [False]

        def drain_px4_mavlink(anchor_t_us: int, calibrate_boot_ref: bool = False) -> None:
            nonlocal px4_armed, px4_custom_main_mode, offboard_engaged, px4_ekf_msgs_rx
            nonlocal latest_px4_ned_pos, latest_px4_ned_vel, latest_px4_ned_quat_xyzw, latest_px4_frd_omega
            nonlocal pending_pos_boot_ms, px4_boot_us_at_t0, px4_odom_us_at_t0
            while True:
                m = mav.recv_match(blocking=False)
                if m is None:
                    break
                mtype = m.get_type()
                if mtype == "HEARTBEAT" and m.get_srcSystem() == 1:
                    px4_armed = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    px4_custom_main_mode = (int(m.custom_mode) >> 16) & 0xFF
                    offboard_engaged = px4_custom_main_mode == 6
                elif mtype == "LOCAL_POSITION_NED":
                    if px4_boot_us_at_t0 is None:
                        px4_boot_us_at_t0 = int(m.time_boot_ms) * 1000
                    latest_px4_ned_pos = np.array([m.x, m.y, m.z], dtype=np.float64)
                    latest_px4_ned_vel = np.array([m.vx, m.vy, m.vz], dtype=np.float64)
                    pending_pos_boot_ms = int(m.time_boot_ms)
                    px4_ekf_msgs_rx += 1
                elif mtype == "ATTITUDE_QUATERNION":
                    cand_boot_us = int(m.time_boot_ms) * 1000 - (anchor_t_us - t_base_us)
                    if px4_boot_us_at_t0 is None or (calibrate_boot_ref and cand_boot_us > px4_boot_us_at_t0):
                        px4_boot_us_at_t0 = cand_boot_us
                    latest_px4_ned_quat_xyzw = np.array([m.q2, m.q3, m.q4, m.q1], dtype=np.float64)
                    latest_px4_frd_omega = np.array(
                        [m.rollspeed, m.pitchspeed, m.yawspeed], dtype=np.float64
                    )
                    if (
                        pending_pos_boot_ms is not None
                        and latest_px4_ned_pos is not None
                        and latest_px4_ned_vel is not None
                        and not nonlocal_odometry_seen[0]
                    ):
                        boot_ref_us = (
                            px4_boot_us_at_t0 if px4_boot_us_at_t0 is not None else (int(m.time_boot_ms) * 1000)
                        )
                        # +500 us compensates PX4's integer `att.timestamp / 1000` ms floor truncation
                        raw_ekf_us = t_base_us + (int(m.time_boot_ms) * 1000 - boot_ref_us) + 500
                        ekf_t_us = max(t_base_us, min(anchor_t_us, raw_ekf_us))
                        pending_ekf_outbox.append(
                            (
                                ekf_t_us,
                                latest_px4_ned_pos.copy(),
                                latest_px4_ned_vel.copy(),
                                latest_px4_ned_quat_xyzw.copy(),
                                latest_px4_frd_omega.copy(),
                            )
                        )
                        pending_pos_boot_ms = None
                elif mtype == "ODOMETRY" and not args.unhardened_px4_ekf:
                    # Hardened FC telemetry: PX4 EKF2 `PublishOdometry()` (`ODOMETRY`, msg 331) carries
                    # `m.time_usec == odom.timestamp_sample` (`OutputPredictor` exact microsecond epoch).
                    # Calibrate `px4_odom_us_at_t0` on the stationary launch pad (identical to MAVLink
                    # TIMESYNC) so `raw_ekf_us` preserves exact 4.167 ms physical sample spacing with
                    # zero boot-clock offset and zero UDP polling delay!
                    nonlocal_odometry_seen[0] = True
                    cand_odom_us = int(m.time_usec) - (anchor_t_us - t_base_us)
                    if px4_odom_us_at_t0 is None or (calibrate_boot_ref and cand_odom_us > px4_odom_us_at_t0):
                        px4_odom_us_at_t0 = cand_odom_us
                    odom_ref_us = px4_odom_us_at_t0 if px4_odom_us_at_t0 is not None else int(m.time_usec)
                    # Subtract 7.85 ms (exact 2-substep PX4 `vehicle_imu` + async MAVLink pthread
                    # ODOMETRY cadence under 20 ms EKF2 buffer & 25 ms TAU_POS) so EKF position knots
                    # sit at 0.0 ms translational lag across 360-deg orbits and Split-S dives!
                    raw_ekf_us = t_base_us + (int(m.time_usec) - odom_ref_us) - 7850
                    ekf_t_us = max(t_base_us, min(anchor_t_us, raw_ekf_us))
                    q_wxyz = np.array([m.q[0], m.q[1], m.q[2], m.q[3]], dtype=np.float64)
                    q_xyzw = np.array([q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]], dtype=np.float64)
                    v_raw = np.array([m.vx, m.vy, m.vz], dtype=np.float64)
                    if int(m.child_frame_id) == int(mavutil.mavlink.MAV_FRAME_BODY_FRD):
                        v_raw = Rotation.from_quat(q_xyzw).as_matrix() @ v_raw
                    latest_px4_ned_quat_xyzw = q_xyzw
                    latest_px4_frd_omega = np.array([m.rollspeed, m.pitchspeed, m.yawspeed], dtype=np.float64)
                    pending_ekf_outbox.append(
                        (
                            ekf_t_us,
                            np.array([m.x, m.y, m.z], dtype=np.float64),
                            v_raw,
                            q_xyzw.copy(),
                            latest_px4_frd_omega.copy(),
                        )
                    )
                    px4_ekf_msgs_rx += 1
                elif mtype == "STATUSTEXT":
                    txt = m.text.strip() if isinstance(m.text, str) else m.text.decode("utf-8", "replace").strip()
                    if txt:
                        print(f"[px4_status] {txt}")

        try:
            while sim_app.is_running():
                rel_s = (t_curr_us - t_base_us) * 1e-6
                if rel_s > max_sim_s:
                    break
                if pub_img.get_subscription_count() > 0:
                    bridge_ever_subscribed = True
                elif bridge_ever_subscribed and not (args.autopilot_acro_smoke or args.stress_test):
                    # Human pilot closed the live AR window -> exit cleanly and flush blackbox!
                    print("[live_px4_acro] AR bridge window closed; flushing flight blackbox...")
                    break

                phase = "pad_ritual" if rel_s <= 0.60 else "acro_corridor"

                # Pilot ExpressLRS Stick Polling or Automated Closed-Loop PX4 Stress / Smoke Sequence
                want_angle_mode = False
                auto_offboard = args.autopilot_acro_smoke or args.stress_test
                if auto_offboard:
                    want_arm = rel_s >= 0.80
                    r_st, p_st, thr_st, y_st = 0.0, 0.0, 0.30 if want_arm else 0.0, 0.0
                elif has_hw_elrs:
                    r_st, p_st, thr_st, y_st, want_arm, want_angle_mode = elrs.poll()
                else:
                    rclpy.spin_once(node, timeout_sec=0.0)
                    r_st, p_st, thr_st, y_st = (
                        ros_joy_axes[0],
                        ros_joy_axes[1],
                        0.5 * (ros_joy_axes[2] + 1.0),
                        ros_joy_axes[3],
                    )
                    want_arm = ros_joy_axes[4] > 0.25

                if px4_heartbeat_ok:
                    mav.mav.heartbeat_send(
                        mavutil.mavlink.MAV_TYPE_GCS,
                        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                        0,
                        0,
                        0,
                    )
                    if auto_offboard and want_arm:
                        yaw_ned_east = 0.5 * math.pi
                        base_hover_thr = 0.305 if args.airframe == "fpv5_6s" else 0.575
                        z_err = 2.35 - float(p_enu[2])
                        if px4_armed and offboard_engaged and rel_s < 7.20 and args.acro_profile != "free3d":
                            alt_int_err = max(-0.18, min(0.22, alt_int_err + 0.08 * z_err * (1.0 / float(args.fps))))
                        if args.stress_test and args.acro_profile == "free3d":
                            # Round 3 Non-Corridor Free-3D Aerobatic Profile (`fpv5_6s` + `px4_ekf2`):
                            # Discards every straight-line corridor assumption while using Gates 0/1/2
                            # strictly as oblique 3D visual reference objects:
                            #   [0.80..2.90s]: Boardless steep punch-out climb & yaw-away to z=12.2 m
                            #                  (zero AprilTag board wiggle -> forces 3D optical-flow clock sync!)
                            #   [2.90..8.60s]: Full 380-deg high-bank (50-65 deg) circular funnel orbit around
                            #                  Gate 0/1 at z=12.5-14.0 m (11-15 m/s, continuous 380-deg yaw!)
                            #   [8.60..12.30s]: High-altitude overhead Split-S dive (z=14.0 m -> 2.45 m, 18+ m/s,
                            #                   4-6G pullout + >500 deg/s roll inversion) slicing diagonally across
                            #                   Gate 0 near-field (1.5-5.0 m) without flying down y=0!
                            #   [12.30..14.35s]: Oblique S-carve & level hover behind Tree_01 facing Gate 1
                            #                    (verifies hover shake, tree occlusion IoU & shimmer post-Split-S!)
                            #   [14.35..15.80s]: Oblique ground-impact crash & settle (<= 25 ms recovery!)
                            if px4_armed and first_armed_rel_s is None:
                                first_armed_rel_s = rel_s
                            free3d_t = (
                                0.82 + max(0.0, rel_s - first_armed_rel_s)
                                if first_armed_rel_s is not None
                                else 0.82
                            )
                            agl_now_m = float(p_enu[2]) - float(
                                active_terrain_fn(float(p_enu[0]), float(p_enu[1]))
                            )
                            if free3d_t >= 14.45 and latest_body_accel_g >= 4.0 and agl_now_m < 0.48:
                                crashed_on_ground = True

                            def smooth5(u_val: float) -> float:
                                u_c = max(0.0, min(1.0, u_val))
                                return u_c * u_c * u_c * (10.0 + u_c * (-15.0 + 6.0 * u_c))

                            def eval_free3d_pos_and_look(t_q: float):
                                # Single C^3-continuous 3D non-corridor reference trajectory:
                                #   [0.85..1.67s]: Smooth boardless NW hop to (2.15, +0.85, 1.85) clearing x=1.15m board (<230 deg/s)
                                #   [1.67..2.25s]: Low-translation (~1 m/s) open-air bank S-turn (~210 deg/s)
                                #   [2.25..3.90s]: Steep punch-out climb to orbit entry (11.5, 0.0, 9.3)
                                #   [3.90..9.20s]: Full 360-deg banked funnel orbit (R=7.0m, z=9.3-10.2m) around (18.5, 0.0)
                                u_hop = smooth5((t_q - 0.85) / 0.82)
                                u_glide = smooth5((t_q - 1.67) / 0.58)
                                u_climb = smooth5((t_q - 2.25) / 1.65)
                                u_orb = smooth5((t_q - 3.90) / 5.30)
                                u_dz = smooth5((t_q - 9.05) / 3.10)
                                u_dxy = smooth5((t_q - 9.20) / 3.45)

                                p_pad = np.array([0.0, 0.0, 0.12], dtype=np.float64)
                                p_clear = np.array([2.15, 0.85, 1.85], dtype=np.float64) + u_glide * np.array(
                                    [0.50, 0.22, 0.18], dtype=np.float64
                                )
                                p_low = (1.0 - u_hop) * p_pad + u_hop * p_clear
                                th = math.pi + (2.0 * math.pi) * u_orb
                                p_orbit = np.array(
                                    [
                                        18.5 + 7.0 * math.cos(th),
                                        0.0 + 7.0 * math.sin(th),
                                        9.3 + 0.9 * math.sin(math.pi * u_orb),
                                    ],
                                    dtype=np.float64,
                                )
                                p_stage1 = (1.0 - u_climb) * p_low + u_climb * p_orbit
                                climb_arch = 4.0 * u_climb * (1.0 - u_climb)
                                p_stage1[1] += 1.4 * climb_arch

                                p_end = np.array([19.6, +1.25, 2.45], dtype=np.float64)
                                arch_xy = 4.0 * u_dxy * (1.0 - u_dxy)
                                arch_z = 4.0 * u_dz * (1.0 - u_dz)
                                p_r = np.array(
                                    [
                                        (1.0 - u_dxy) * p_stage1[0] + u_dxy * p_end[0] - 0.45 * arch_xy,
                                        (1.0 - u_dxy) * p_stage1[1] + u_dxy * p_end[1] + 2.95 * arch_xy,
                                        (1.0 - u_dz) * p_stage1[2] + u_dz * p_end[2] - 0.25 * arch_z,
                                    ],
                                    dtype=np.float64,
                                )
                                u_look_g1 = smooth5((t_q - 9.40) / 2.80)
                                look_r = (1.0 - u_look_g1) * np.array([18.5, -0.10, 2.45]) + u_look_g1 * np.array(
                                    [26.5, +0.20, 2.55]
                                )
                                return p_r, look_r

                            if free3d_t < 14.35 and not crashed_on_ground:
                                h_fd = 0.02
                                p_m, _ = eval_free3d_pos_and_look(free3d_t - h_fd)
                                p_ref, look_pt = eval_free3d_pos_and_look(free3d_t)
                                p_p, _ = eval_free3d_pos_and_look(free3d_t + h_fd)
                                v_ref = (p_p - p_m) / (2.0 * h_fd)
                                a_ref = (p_p - 2.0 * p_ref + p_m) / (h_fd * h_fd)

                                pos_err_enu = np.clip(p_ref - p_enu, -4.5, 4.5)
                                vel_err_enu = np.clip(v_ref - v_enu, -6.5, 6.5)
                                a_cmd_enu = a_ref + 2.8 * pos_err_enu + 2.5 * vel_err_enu
                                a_horiz_norm = math.hypot(float(a_cmd_enu[0]), float(a_cmd_enu[1]))
                                max_horiz_a = 18.0  # ~61 deg max sustained bank so rotors keep crisp positive authority!
                                if a_horiz_norm > max_horiz_a:
                                    a_cmd_enu[0] *= max_horiz_a / a_horiz_norm
                                    a_cmd_enu[1] *= max_horiz_a / a_horiz_norm
                                az_tot = min(36.0, float(a_cmd_enu[2]) + 9.80665)
                                az_z = (
                                    (2.0 + 0.5 * ((az_tot - 2.0) + math.hypot(az_tot - 2.0, 1.6)))
                                    if free3d_t >= 8.50
                                    else max(2.8, az_tot)
                                )
                                f_enu = np.array(
                                    [
                                        float(a_cmd_enu[0]),
                                        float(a_cmd_enu[1]),
                                        az_z,
                                    ],
                                    dtype=np.float64,
                                )
                                f_mag = float(np.linalg.norm(f_enu))
                                z_b_enu = f_enu / max(1e-6, f_mag)

                                # Desired heading in ENU: face camera toward reference gate!
                                d_look_enu = look_pt - p_enu
                                psi_enu = math.atan2(float(d_look_enu[1]), float(d_look_enu[0]))
                                x_c_enu = np.array([math.cos(psi_enu), math.sin(psi_enu), 0.0], dtype=np.float64)
                                y_b_enu = np.cross(z_b_enu, x_c_enu)
                                yb_n = float(np.linalg.norm(y_b_enu))
                                if yb_n < 1e-6:
                                    y_b_enu = np.array([-math.sin(psi_enu), math.cos(psi_enu), 0.0])
                                else:
                                    y_b_enu /= yb_n
                                x_b_enu = np.cross(y_b_enu, z_b_enu)
                                R_des_enu_flu = np.column_stack([x_b_enu, y_b_enu, z_b_enu])
                                # Open-air bank S-turn ([1.67..2.25s] at ~210 deg/s while v ~ 1.0 m/s
                                # and board is 1.0 m behind camera) + Split-S entry roll snap ([9.05..9.85s])
                                if 1.67 <= free3d_t <= 2.25:
                                    climb_bank = 0.34 * math.sin(2.0 * math.pi * (free3d_t - 1.67) / 0.58)
                                    R_des_enu_flu = R_des_enu_flu @ Rotation.from_euler("x", climb_bank).as_matrix()
                                elif 8.85 <= free3d_t <= 10.25:
                                    u_rk = (free3d_t - 8.85) / 1.40
                                    roll_kick = (
                                        0.50
                                        * math.sin(2.0 * math.pi * u_rk)
                                        * (math.sin(math.pi * u_rk) ** 2)
                                    )
                                    R_des_enu_flu = R_des_enu_flu @ Rotation.from_euler("x", roll_kick).as_matrix()

                                R_des_ned_frd = R_ned_enu @ R_des_enu_flu @ R_flu_frd
                                ypr_ned = Rotation.from_matrix(R_des_ned_frd).as_euler("ZYX")
                                yaw_ned_east = float(ypr_ned[0])
                                pitch_cmd_rad = float(ypr_ned[1])
                                roll_cmd_rad = float(ypr_ned[2])
                                # Quadratic rotor thrust curve mapping: T ~ thr^2 -> thr = hover_thr * sqrt(f_mag / g)
                                free3d_hover_thr = 0.270 if args.airframe == "fpv5_6s" else base_hover_thr
                                thr_cmd = free3d_hover_thr * math.sqrt(max(0.04, f_mag / 9.80665))
                            elif free3d_t < 15.25 and not crashed_on_ground:
                                d_look_enu = np.array([26.5, +0.20, 2.55]) - p_enu
                                psi_enu = math.atan2(float(d_look_enu[1]), float(d_look_enu[0]))
                                yaw_ned_east = 0.5 * math.pi - psi_enu
                                pitch_cmd_rad = max(-0.08, min(0.35, 0.25 * float(v_enu[0])))
                                roll_cmd_rad = max(-0.25, min(0.25, 0.20 * float(v_enu[1])))
                                v_target_z = -2.10 if agl_now_m > 1.25 else -0.95
                                thr_cmd = base_hover_thr + 0.26 * (v_target_z - float(v_enu[2]))
                            else:
                                d_look_enu = np.array([26.5, +0.20, 2.55]) - p_enu
                                psi_enu = math.atan2(float(d_look_enu[1]), float(d_look_enu[0]))
                                yaw_ned_east = 0.5 * math.pi - psi_enu
                                pitch_cmd_rad = 0.0
                                roll_cmd_rad = 0.0
                                thr_cmd = 0.0
                        elif args.stress_test:
                            # 5-Regime Round 2 Dynamic PhysX Stress Profile (fpv5_6s 10.3:1 TWR or Iris):
                            #   [0.80..1.80s]: Liftoff & +/-140 deg/s pre-climb roll check facing AprilTag board
                            #                  (locks online visual-inertial clock offset to +/-50 us!)
                            #   [1.80..3.25s]: Steady East hover at 2.35 m (measures hover shake & 8x MSAA shimmer)
                            #   [3.25..7.28s]: High-rate >450 deg/s snap-roll slalom centered down y=0 corridor past
                            #                  Tree_00 (x=13.2m, y=-0.82m) & cleanly through Gate 0 (x=16.5m) at 1.5-4.8m!
                            #   [7.28..8.65s]: Hard ground-impact crash dive & PhysX bounce (8-15G unclipped contact!)
                            #   [8.65..9.15s]: Post-crash terrain settle (verifies <= 25 ms post-crash recovery!)
                            y_corridor_err = 0.24 - float(p_enu[1])
                            roll_corridor = max(
                                -0.30, min(0.30, -0.24 * y_corridor_err + 0.16 * float(v_enu[1]))
                            )
                            agl_now_m = float(p_enu[2]) - float(
                                active_terrain_fn(float(p_enu[0]), float(p_enu[1]))
                            )
                            if rel_s >= 7.40 and latest_body_accel_g >= 4.0 and agl_now_m < 0.45:
                                crashed_on_ground = True
                            if rel_s < 1.80:
                                # Hold eye-level z=0.45 m in front of the z=0.42 m 4-tag AprilTag
                                # board so all 4 tags remain centered during the pre-climb roll check!
                                z_err_low = 0.45 - float(p_enu[2])
                                pitch_cmd_rad = 0.0
                                roll_cmd_rad = (
                                    0.42 * math.sin(2.0 * math.pi * 2.3 * (rel_s - 1.05))
                                    if (px4_armed and rel_s >= 1.05 and float(p_enu[2]) > 0.16)
                                    else 0.0
                                )
                                tilt_low = 1.0 / max(0.75, math.cos(roll_cmd_rad))
                                thr_cmd = (
                                    base_hover_thr * tilt_low
                                    + 0.22 * z_err_low
                                    - 0.11 * float(v_enu[2])
                                )
                            elif rel_s < 3.25:
                                # Smooth 0.50 s altitude ramp (0.45 m -> 2.35 m) keeps climb thrust
                                # < 2.2 G so midair climb never triggers the >3.8 G crash detector!
                                climb_u = max(0.0, min(1.0, (rel_s - 1.80) / 0.50))
                                z_target_climb = 0.45 + (2.35 - 0.45) * (
                                    climb_u * climb_u * (3.0 - 2.0 * climb_u)
                                )
                                z_err_c = z_target_climb - float(p_enu[2])
                                pitch_cmd_rad = 0.0
                                roll_cmd_rad = roll_corridor if float(p_enu[2]) > 1.2 else 0.0
                                thr_cmd = base_hover_thr + alt_int_err + 0.16 * z_err_c - 0.10 * float(v_enu[2])
                            elif rel_s < 7.38:
                                tau = rel_s - 3.25
                                env = min(1.0, tau / 0.30)
                                pitch_cmd_rad = -0.29 if args.airframe == "fpv5_6s" else -0.24
                                roll_amp = 0.88 if args.airframe == "fpv5_6s" else 0.74
                                # Smooth 0.30 s ramp-in + corridor feedback keeps 400+ deg/s snap-rolls
                                # centered straight down the y=0 tree/gate corridor!
                                roll_cmd_rad = roll_corridor + env * roll_amp * math.sin(
                                    2.0 * math.pi * 1.62 * tau
                                )
                                tilt_boost = 1.0 / max(0.55, math.cos(pitch_cmd_rad) * math.cos(0.75 * roll_cmd_rad))
                                thr_cmd = (
                                    (base_hover_thr + alt_int_err) * tilt_boost
                                    + 0.15 * z_err
                                    - 0.09 * float(v_enu[2])
                                )
                            elif rel_s < 8.85 and not crashed_on_ground:
                                # Controlled hard FPV ground-impact crash dive AFTER clearing Gate 0
                                # (`x > 17.15 m` so we never pitch upward underneath Gate 0's overhead
                                # bar), braking forward speed to touch down on flat meadow at x ~ 19.3 m!
                                flare_x0 = max(
                                    17.15, float(manifest["virtual_race_gates"][0]["x_enu_m"]) + 0.35
                                )
                                u_flare_x = max(0.0, min(1.0, (float(p_enu[0]) - flare_x0) / 0.55))
                                u_flare_s = u_flare_x * u_flare_x * (3.0 - 2.0 * u_flare_x)
                                pitch_flare_target = max(-0.04, min(0.48, 0.30 * float(v_enu[0])))
                                pitch_cmd_rad = (1.0 - u_flare_s) * (-0.10) + u_flare_s * pitch_flare_target
                                roll_cmd_rad = roll_corridor
                                v_target_z = -1.75 if agl_now_m > 1.30 else -0.88
                                tilt_flare = 1.0 / max(0.70, math.cos(pitch_cmd_rad) * math.cos(roll_cmd_rad))
                                thr_cmd = (base_hover_thr + alt_int_err) * tilt_flare + 0.26 * (
                                    v_target_z - float(v_enu[2])
                                )
                            else:
                                # Post-impact settle on terrain to verify <= 25 ms estimator recovery
                                pitch_cmd_rad = 0.0
                                roll_cmd_rad = 0.0
                                thr_cmd = 0.0
                        else:
                            z_err_smoke = 2.30 - float(p_enu[2])
                            pitch_cmd_rad = -0.20 if (px4_armed and float(p_enu[2]) > 1.3) else 0.0
                            roll_cmd_rad = (
                                0.30 * math.sin(2.0 * math.pi * 1.1 * rel_s)
                                if (px4_armed and float(p_enu[2]) > 1.4)
                                else 0.0
                            )
                            tilt_boost = 1.0 / max(0.70, math.cos(pitch_cmd_rad) * math.cos(roll_cmd_rad))
                            thr_cmd = (
                                (base_hover_thr + alt_int_err) * tilt_boost
                                + 0.15 * z_err_smoke
                                - 0.09 * float(v_enu[2])
                            )
                        thr_cmd = max(0.0, min(0.85, thr_cmd))
                        q_frd = Rotation.from_euler(
                            "ZYX", [yaw_ned_east, pitch_cmd_rad, roll_cmd_rad]
                        ).as_quat()
                        mav.mav.set_attitude_target_send(
                            int((t_curr_us // 1000) & 0xFFFFFFFF),
                            mav.target_system,
                            mav.target_component,
                            0b00000111,
                            [float(q_frd[3]), float(q_frd[0]), float(q_frd[1]), float(q_frd[2])],
                            0.0,
                            0.0,
                            0.0,
                            float(thr_cmd),
                        )
                        if not offboard_engaged and (rel_s - last_mode_cmd_s) >= 0.40:
                            mav.mav.command_long_send(
                                mav.target_system,
                                mav.target_component,
                                mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                                0,
                                float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
                                6.0,
                                0.0,
                                0,
                                0,
                                0,
                                0,
                            )
                            last_mode_cmd_s = rel_s
                        if not px4_armed and (rel_s - last_arm_cmd_s) >= 0.45:
                            mav.mav.command_long_send(
                                mav.target_system,
                                mav.target_component,
                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                                0,
                                1.0,
                                21196.0,
                                0,
                                0,
                                0,
                                0,
                                0,
                            )
                            last_arm_cmd_s = rel_s
                    else:
                        desired_px4_mode = 7 if want_angle_mode else 5
                        mav.mav.manual_control_send(
                            mav.target_system,
                            int(round(p_st * 1000.0)),
                            int(round(r_st * 1000.0)),
                            int(round(thr_st * 1000.0)),
                            int(round(y_st * 1000.0)),
                            1 if want_arm else 0,
                        )
                        if px4_custom_main_mode != desired_px4_mode and (rel_s - last_mode_cmd_s) >= 0.50:
                            mav.mav.command_long_send(
                                mav.target_system,
                                mav.target_component,
                                mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                                0,
                                float(mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
                                float(desired_px4_mode),
                                0.0,
                                0,
                                0,
                                0,
                                0,
                            )
                            last_mode_cmd_s = rel_s
                        if want_arm and not px4_armed and (rel_s - last_arm_cmd_s) >= 0.50:
                            mav.mav.command_long_send(
                                mav.target_system,
                                mav.target_component,
                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                                0,
                                1.0,
                                21196.0,
                                0,
                                0,
                                0,
                                0,
                                0,
                            )
                            last_arm_cmd_s = rel_s
                        elif (not want_arm) and px4_armed and (rel_s - last_arm_cmd_s) >= 0.30:
                            mav.mav.command_long_send(
                                mav.target_system,
                                mav.target_component,
                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                                0,
                                0.0,
                                21196.0,
                                0,
                                0,
                                0,
                                0,
                                0,
                            )
                            last_arm_cmd_s = rel_s

                # Step Pegasus + PhysX + RTX Real-Time
                sim_app.update()
                if args.legacy_baseline:
                    t_curr_us += step_dt_us
                elif physx_substep_counter > 0:
                    t_curr_us = t_base_us + int(round(physx_substep_counter * physics_dt_s * 1e6))
                else:
                    t_curr_us = t_base_us + int(
                        round((float(SimulationManager.get_simulation_time()) - sim_t0_s) * 1e6)
                    )
                    if t_curr_us <= prev_phys_t_us:
                        t_curr_us = prev_phys_t_us + step_dt_us

                # Drain fresh PX4 v1.14.3 EKF2 states emitted synchronously during lockstep sim_app.update()!
                drain_px4_mavlink(t_curr_us, calibrate_boot_ref=(frame_idx < 40))
                substep_ekf_records = list(pending_ekf_outbox)
                pending_ekf_outbox.clear()

                st = vehicle.state
                p_enu = np.array(st.position, dtype=np.float64)
                q_enu_flu = np.array(st.attitude, dtype=np.float64)
                if np.linalg.norm(q_enu_flu) < 1e-6:
                    q_enu_flu = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
                R_enu_flu = Rotation.from_quat(q_enu_flu).as_matrix()
                v_enu = np.array(st.linear_velocity, dtype=np.float64)
                a_enu = np.array(st.linear_acceleration, dtype=np.float64)
                omega_flu = np.array(st.angular_velocity, dtype=np.float64)

                max_alt_m = max(max_alt_m, float(p_enu[2]))
                max_east_m = max(max_east_m, float(p_enu[0]))
                max_speed_mps = max(max_speed_mps, float(np.linalg.norm(v_enu)))

                p_cam_now = p_enu + R_enu_flu @ p_body_cam_flu
                R_enu_cam_now = R_enu_flu @ R_flu_rdf_true

                if args.legacy_baseline:
                    # In legacy baseline, sim_app.update() rendered cam at prev_cam_* while quadrotor
                    # moved to p_enu/R_enu_flu!
                    p_cam_raytraced = prev_cam_p_for_legacy.copy()
                    R_cam_raytraced = prev_cam_R_for_legacy.copy()
                    pos_usd, quat_wxyz = compute_usd_camera_pose_from_enu_rdf(p_cam_now, R_enu_cam_now)
                    cam.set_world_pose(pos_usd, quat_wxyz, camera_axes="usd")
                    prev_cam_p_for_legacy = p_cam_now
                    prev_cam_R_for_legacy = R_enu_cam_now
                else:
                    # Child prim under /World/quadrotor/body moved atomically with PhysX before RTX raytraced!
                    p_cam_raytraced = p_cam_now
                    R_cam_raytraced = R_enu_cam_now

                self_occ = estimate_iris_airframe_self_occlusion(
                    p_cam_raytraced, R_cam_raytraced, p_enu, R_enu_flu, ego_mesh_visible
                )
                accel_g = float(np.linalg.norm(a_enu + np.array([0.0, 0.0, 9.80665])) / 9.80665)
                if not args.legacy_baseline and physx_substeps:
                    accel_g = max(accel_g, max(float(s[5]) for s in physx_substeps))
                latest_body_accel_g = accel_g
                omega_deg_s = float(math.degrees(np.linalg.norm(omega_flu)))
                max_omega_deg_s = max(max_omega_deg_s, omega_deg_s)

                hydra_render_fifo.append(
                    {
                        "sim_time_s": float(SimulationManager.get_simulation_time()),
                        "t_exp_us": t_curr_us,
                        "p_cam": p_cam_raytraced.copy(),
                        "q_cam_xyzw": Rotation.from_matrix(R_cam_raytraced).as_quat(),
                        "omega_flu": omega_flu.copy(),
                        "omega_deg_s": omega_deg_s,
                        "accel_g": accel_g,
                        "self_occ": self_occ,
                        "q_body_xyzw": Rotation.from_matrix(R_enu_flu).as_quat(),
                        "px4_q_ned_xyzw": (
                            latest_px4_ned_quat_xyzw.copy() if latest_px4_ned_quat_xyzw is not None else None
                        ),
                        "px4_ekf_t_us": int(last_published_px4_ekf_us),
                    }
                )

                # Publish 1 kHz Camera-SPI IMU samples strictly causal up to t_curr_us
                if args.legacy_baseline:
                    imu_horizon_us = t_curr_us + 6500
                    while last_imu_us + 1000 <= imu_horizon_us:
                        last_imu_us += 1000
                        sub_R_cam = R_enu_flu @ R_flu_rdf_true
                        omega_cam_rdf = R_flu_rdf_true.T @ omega_flu
                        gyro_meas = omega_cam_rdf + true_gyro_bias_rdf + rng.normal(0.0, 0.0028, 3)
                        a_cent_flu = np.cross(omega_flu, np.cross(omega_flu, p_body_cam_flu))
                        a_cam_sub = a_enu + R_enu_flu @ a_cent_flu
                        f_rdf = sub_R_cam.T @ (a_cam_sub + np.array([0.0, 0.0, 9.80665]))
                        accel_meas = f_rdf + rng.normal(0.0, 0.0080, 3)

                        imu_msg = RosImu()
                        imu_msg.header.stamp = us_to_ros_time(last_imu_us)
                        imu_msg.header.frame_id = "cam_rdf"
                        imu_msg.angular_velocity.x = float(gyro_meas[0])
                        imu_msg.angular_velocity.y = float(gyro_meas[1])
                        imu_msg.angular_velocity.z = float(gyro_meas[2])
                        imu_msg.linear_acceleration.x = float(accel_meas[0])
                        imu_msg.linear_acceleration.y = float(accel_meas[1])
                        imu_msg.linear_acceleration.z = float(accel_meas[2])
                        pub_imu.publish(imu_msg)
                else:
                    if not physx_substeps or physx_substeps[-1][0] < t_curr_us:
                        physx_substeps.append(
                            (t_curr_us, p_enu.copy(), v_enu.copy(), R_enu_flu.copy(), omega_flu.copy(), accel_g)
                        )
                    while physx_substeps:
                        t_s1, p_s1, v_s1, R_s1, w_s1, _g_s1 = physx_substeps.popleft()
                        if t_s1 <= prev_phys_t_us:
                            continue
                        n_imu_ticks = int((t_s1 - last_imu_us) // 1000)
                        if n_imu_ticks <= 0:
                            continue
                        # During smooth aerodynamic flight (_g_s1 <= 2.5 G and pre-impact), divide
                        # by exact continuous `dt_phys_s` (4.1667 ms) so 240 Hz -> 1000 Hz resampling
                        # matches continuous `chord_w_flu` on lever-arm `v_cam` with zero 40 Hz
                        # sawtooth. Across >2.5 G rigid ground impacts and all post-crash skid
                        # bounces (`crashed_on_ground`), divide by `dt_eff_s = n_imu_ticks * 1e-3`
                        # so discrete 1 ms integration conserves exact contact & skid Delta-v!
                        dt_phys_s = max(1e-6, float(t_s1 - prev_phys_t_us) * 1e-6)
                        dt_eff_s = max(1e-6, float(n_imu_ticks) * 1e-3)
                        dt_accel_s = dt_eff_s if (_g_s1 > 2.5 or crashed_on_ground) else dt_phys_s
                        dt_seg_s = dt_phys_s
                        drot_seg = Rotation.from_matrix(prev_phys_R_enu_flu.T @ R_s1).as_rotvec()
                        chord_w_flu = drot_seg / dt_phys_s
                        v_cam_prev = prev_phys_v_enu + prev_phys_R_enu_flu @ np.cross(
                            prev_phys_omega_flu, p_body_cam_flu
                        )
                        v_cam_curr = v_s1 + R_s1 @ np.cross(w_s1, p_body_cam_flu)
                        chord_a_cam_enu = (v_cam_curr - v_cam_prev) / dt_accel_s
                        chord_a_body_enu = (v_s1 - prev_phys_v_enu) / dt_accel_s

                        w_bias_corr = chord_w_flu - 0.5 * (prev_phys_omega_flu + w_s1)
                        while last_imu_us + 1000 <= t_s1:
                            last_imu_us += 1000
                            alpha = max(
                                0.0,
                                min(1.0, float(last_imu_us - prev_phys_t_us) / float(max(1, t_s1 - prev_phys_t_us))),
                            )
                            sub_R_flu = prev_phys_R_enu_flu @ Rotation.from_rotvec(alpha * drot_seg).as_matrix()
                            sub_R_cam = sub_R_flu @ R_flu_rdf_true
                            sub_w_flu = (1.0 - alpha) * prev_phys_omega_flu + alpha * w_s1 + w_bias_corr
                            omega_cam_rdf = R_flu_rdf_true.T @ sub_w_flu
                            gyro_meas = omega_cam_rdf + true_gyro_bias_rdf + rng.normal(0.0, 0.0028, 3)
                            f_rdf = sub_R_cam.T @ (chord_a_cam_enu + np.array([0.0, 0.0, 9.80665]))
                            accel_meas = f_rdf + rng.normal(0.0, 0.0080, 3)

                            imu_msg = RosImu()
                            imu_msg.header.stamp = us_to_ros_time(last_imu_us)
                            imu_msg.header.frame_id = "cam_rdf"
                            imu_msg.angular_velocity.x = float(gyro_meas[0])
                            imu_msg.angular_velocity.y = float(gyro_meas[1])
                            imu_msg.angular_velocity.z = float(gyro_meas[2])
                            imu_msg.linear_acceleration.x = float(accel_meas[0])
                            imu_msg.linear_acceleration.y = float(accel_meas[1])
                            imu_msg.linear_acceleration.z = float(accel_meas[2])
                            pub_imu.publish(imu_msg)

                            if args.ekf_source == "synthetic" and ((last_imu_us - t_base_us) % 5000) == 0:
                                dt_sub = alpha * dt_seg_s
                                sub_p_enu = (1.0 - alpha) * prev_phys_p_enu + alpha * p_s1
                                sub_v_enu = prev_phys_v_enu + chord_a_body_enu * dt_sub
                                p_ant_enu = sub_p_enu + sub_R_flu @ p_body_gnss_flu
                                rtk_ok = True
                                p_std_m = 0.012
                                a_std_rad = 0.0028
                                if args.rtk_mode == "fixed":
                                    p_ant_enu = p_ant_enu + rng.normal(0.0, 0.004, 3)
                                elif args.rtk_mode == "multipath" and float(sub_p_enu[0]) > 3.5:
                                    canopy_synth_drift_enu = 0.88 * canopy_synth_drift_enu + rng.normal(0.0, 0.09, 3)
                                    p_ant_enu = p_ant_enu + canopy_synth_drift_enu + np.array([0.14, -0.11, 0.12])
                                    rtk_ok = False
                                    p_std_m = 0.240
                                    a_std_rad = 0.0065
                                else:
                                    p_ant_enu = p_ant_enu + rng.normal(0.0, 0.004, 3)

                                p_ekf_enu = R_ekf_yaw_off @ p_ant_enu + init_ekf_datum_off_enu
                                v_ekf_enu = R_ekf_yaw_off @ sub_v_enu
                                R_ekf_enu_flu = R_ekf_yaw_off @ sub_R_flu

                                p_ned = R_ned_enu @ p_ekf_enu
                                v_ned = R_ned_enu @ v_ekf_enu
                                R_ned_frd = R_ned_enu @ R_ekf_enu_flu @ R_flu_frd
                                q_ned_frd = Rotation.from_matrix(R_ned_frd).as_quat()

                                ps = PoseStamped()
                                ps.header.stamp = us_to_ros_time(last_imu_us)
                                ps.header.frame_id = (
                                    f"px4_ned:rtk={1 if rtk_ok else 0}:vio=0:pstd={p_std_m:.4f}:astd={a_std_rad:.4f}:ant=1"
                                )
                                ps.pose.position.x = float(p_ned[0])
                                ps.pose.position.y = float(p_ned[1])
                                ps.pose.position.z = float(p_ned[2])
                                ps.pose.orientation.x = float(q_ned_frd[0])
                                ps.pose.orientation.y = float(q_ned_frd[1])
                                ps.pose.orientation.z = float(q_ned_frd[2])
                                ps.pose.orientation.w = float(q_ned_frd[3])

                                ts_msg = TwistStamped()
                                ts_msg.header.stamp = ps.header.stamp
                                ts_msg.header.frame_id = "px4_ned_frd"
                                ts_msg.twist.linear.x = float(v_ned[0])
                                ts_msg.twist.linear.y = float(v_ned[1])
                                ts_msg.twist.linear.z = float(v_ned[2])
                                w_frd = R_flu_frd @ chord_w_flu
                                ts_msg.twist.angular.x = float(w_frd[0])
                                ts_msg.twist.angular.y = float(w_frd[1])
                                ts_msg.twist.angular.z = float(w_frd[2])

                                pub_ekf_pose.publish(ps)
                                pub_ekf_twist.publish(ts_msg)
                                px4_ekf_msgs_published += 1

                        prev_phys_t_us = t_s1
                        prev_phys_p_enu = p_s1.copy()
                        prev_phys_v_enu = v_s1.copy()
                        prev_phys_R_enu_flu = R_s1.copy()
                        prev_phys_omega_flu = w_s1.copy()
                        prev_chord_omega_flu = chord_w_flu.copy()

                # Publish live PX4 v1.14.3 EKF2 states (LOCAL_POSITION_NED + ATTITUDE_QUATERNION) when active!
                if args.ekf_source == "px4_ekf2":
                    for ekf_t_us, p_ned_raw, v_ned_raw, q_ned_raw, w_frd_raw in sorted(
                        substep_ekf_records, key=lambda x: x[0]
                    ):
                        if ekf_t_us <= last_published_px4_ekf_us or ekf_t_us > t_curr_us:
                            continue
                        last_published_px4_ekf_us = ekf_t_us

                        # Apply no-cheat initial EKF yaw & datum perturbations (cancelled solely by PadCalibrator!)
                        # Note: PX4 LOCAL_POSITION_NED reports vehicle body CG (`ant=0`), NOT raw GNSS antenna!
                        p_enu_px4 = R_ned_enu @ p_ned_raw
                        v_enu_px4 = R_ned_enu @ v_ned_raw
                        R_enu_flu_px4 = R_ned_enu @ Rotation.from_quat(q_ned_raw).as_matrix() @ R_flu_frd

                        p_ekf_enu = R_ekf_yaw_off @ p_enu_px4 + init_ekf_datum_off_enu
                        v_ekf_enu = R_ekf_yaw_off @ v_enu_px4
                        R_ekf_enu_flu = R_ekf_yaw_off @ R_enu_flu_px4

                        p_ned_out = R_ned_enu @ p_ekf_enu
                        v_ned_out = R_ned_enu @ v_ekf_enu
                        q_ned_out = Rotation.from_matrix(R_ned_enu @ R_ekf_enu_flu @ R_flu_frd).as_quat()

                        rtk_ok = 1 if (rtk_gps_sensor is None or rtk_gps_sensor.current_rtk_fixed) else 0
                        if args.unhardened_px4_ekf:
                            rtk_ok = 0
                            p_std_m = 0.015  # Counterfactual: unhardened consumer L1 fused naively as trusted
                            a_std_rad = 0.0030
                        elif rtk_gps_sensor is not None:
                            p_std_m = rtk_gps_sensor.current_pos_std_m
                            a_std_rad = rtk_gps_sensor.current_att_std_rad
                        else:
                            p_std_m = 0.015
                            a_std_rad = 0.0030

                        ps = PoseStamped()
                        ps.header.stamp = us_to_ros_time(ekf_t_us)
                        ps.header.frame_id = (
                            f"px4_ned:rtk={rtk_ok}:vio=0:pstd={p_std_m:.4f}:astd={a_std_rad:.4f}:ant=0"
                        )
                        ps.pose.position.x = float(p_ned_out[0])
                        ps.pose.position.y = float(p_ned_out[1])
                        ps.pose.position.z = float(p_ned_out[2])
                        ps.pose.orientation.x = float(q_ned_out[0])
                        ps.pose.orientation.y = float(q_ned_out[1])
                        ps.pose.orientation.z = float(q_ned_out[2])
                        ps.pose.orientation.w = float(q_ned_out[3])

                        ts_msg = TwistStamped()
                        ts_msg.header.stamp = ps.header.stamp
                        ts_msg.header.frame_id = "px4_ned_frd"
                        ts_msg.twist.linear.x = float(v_ned_out[0])
                        ts_msg.twist.linear.y = float(v_ned_out[1])
                        ts_msg.twist.linear.z = float(v_ned_out[2])
                        ts_msg.twist.angular.x = float(w_frd_raw[0])
                        ts_msg.twist.angular.y = float(w_frd_raw[1])
                        ts_msg.twist.angular.z = float(w_frd_raw[2])

                        pub_ekf_pose.publish(ps)
                        pub_ekf_twist.publish(ts_msg)
                        px4_ekf_msgs_published += 1

                if args.legacy_baseline:
                    prev_phys_t_us = t_curr_us
                    prev_phys_p_enu = p_enu.copy()
                    prev_phys_v_enu = v_enu.copy()
                    prev_phys_a_enu = a_enu.copy()
                    prev_phys_R_enu_flu = R_enu_flu.copy()
                    prev_phys_omega_flu = omega_flu.copy()

                # Snapshot `_current_frame` (`rgba`, `distance_to_camera`, and Fabric `rendering_time`).
                # Note (`camera.py:631-649`): `_data_acquisition_callback` updates `_current_frame` ONLY
                # on main-thread `StageRenderingEventType.NEW_FRAME` dispatch inside `sim_app.update()`.
                # If `c_rtime == prev_c_rtime`, Hydra retired no new GPU frame on this tick (`rgba` is
                # identical to the previous tick), so skip publishing a duplicate image!
                cframe = cam.get_current_frame()
                c_rtime = cframe.get("rendering_time", None) if isinstance(cframe, dict) else None
                rgba = cam.get_rgba()
                snap_depth_raw: Optional[np.ndarray] = None
                snap_depth_kind = ""
                if enable_depth_gt and phase == "acro_corridor" and isinstance(cframe, dict):
                    d_view = cframe.get("distance_to_camera", None)
                    snap_depth_kind = "euclidean_ray_m"
                    if d_view is None:
                        d_view = cframe.get("distance_to_image_plane", None)
                        snap_depth_kind = "planar_z_m"
                    if d_view is not None:
                        snap_depth_raw = np.ascontiguousarray(np.squeeze(d_view), dtype="<f4").copy()

                min_hydra_fifo = 3 if args.legacy_baseline else 2
                if (
                    rgba is not None
                    and rgba.shape[0] == int(intr["height"])
                    and len(hydra_render_fifo) >= min_hydra_fifo
                ):
                    true_rendered = hydra_render_fifo[-3] if args.legacy_baseline else hydra_render_fifo[-2]
                    if phase == "pad_ritual" and c_rtime is not None:
                        rtime_offset_samples.append(
                            float(c_rtime) - float(hydra_render_fifo[-2]["sim_time_s"])
                        )

                    reported_stamp_us = (
                        (t_curr_us + camera_clock_offset_us)
                        if args.legacy_baseline
                        else (int(true_rendered["t_exp_us"]) + camera_clock_offset_us)
                    )

                    rgb = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)
                    img_msg = RosImage()
                    img_msg.header.stamp = us_to_ros_time(reported_stamp_us)
                    img_msg.header.frame_id = f"{phase}:{frame_idx}"
                    img_msg.height = int(intr["height"])
                    img_msg.width = int(intr["width"])
                    img_msg.encoding = "rgb8"
                    img_msg.is_bigendian = 0
                    img_msg.step = int(intr["width"]) * 3
                    img_msg.data = rgb.tobytes()
                    pub_img.publish(img_msg)
                    rclpy.spin_once(node, timeout_sec=0.0)
                    if not args.legacy_baseline:
                        time.sleep(0.00295)

                    if phase == "acro_corridor" and args.gt_out_dir is not None:
                        rec: Dict[str, object] = {
                            "frame_idx": frame_idx,
                            "true_render_t_us": int(true_rendered["t_exp_us"]),
                            "p_enu_cam_m": [float(x) for x in true_rendered["p_cam"]],
                            "q_enu_cam_xyzw": [float(x) for x in true_rendered["q_cam_xyzw"]],
                            "omega_body_flu_rad_s": [float(x) for x in true_rendered["omega_flu"]],
                            "omega_body_flu_norm_deg_s": float(true_rendered["omega_deg_s"]),
                            "accel_body_norm_g": float(true_rendered["accel_g"]),
                            "self_occlusion_ratio": float(true_rendered["self_occ"]),
                        }
                        gt_blackbox_frames.append(rec)

                        # Pair snapshotted RTX ray depth via Fabric `rendering_time`
                        # (`lag_ticks == 0` -> `fifo[-2]` / `gt_blackbox_frames[-1]`;
                        #  `lag_ticks == 1` -> `fifo[-3]` / `gt_blackbox_frames[-2]`)!
                        if enable_depth_gt and snap_depth_raw is not None:
                            is_new_buf = (
                                prev_raw_depth_f32 is None
                                or not np.array_equal(snap_depth_raw, prev_raw_depth_f32)
                            )
                            prev_raw_depth_f32 = snap_depth_raw
                            if is_new_buf:
                                lag_ticks = 0
                                if c_rtime is not None and rtime_offset_samples:
                                    c0_off = float(np.percentile(rtime_offset_samples, 90))
                                    d_rt = float(c_rtime) - float(hydra_render_fifo[-2]["sim_time_s"])
                                    lag_ticks = int(round((c0_off - d_rt) / rendering_dt_s))
                                target_rec: Optional[Dict[str, object]] = None
                                if lag_ticks <= 0:
                                    target_rec = gt_blackbox_frames[-1]
                                elif (
                                    lag_ticks == 1
                                    and len(gt_blackbox_frames) >= 2
                                    and "depth_bin" not in gt_blackbox_frames[-2]
                                ):
                                    target_rec = gt_blackbox_frames[-2]
                                if target_rec is not None:
                                    t_fi = int(target_rec["frame_idx"])
                                    if (t_fi - last_saved_depth_fi) >= 2:
                                        d_f32 = snap_depth_raw.copy()
                                        if float(target_rec["p_enu_cam_m"][2]) > 0.22:
                                            d_f32[d_f32 < 0.36] = 1.0e9
                                        depth_bin_name = f"gt_depth_{t_fi:04d}.bin"
                                        args.gt_out_dir.mkdir(parents=True, exist_ok=True)
                                        with open(args.gt_out_dir / depth_bin_name, "wb") as df:
                                            df.write(d_f32.tobytes())
                                        target_rec["depth_kind"] = snap_depth_kind
                                        target_rec["depth_bin"] = depth_bin_name
                                        last_saved_depth_fi = t_fi

                    frame_idx += 1
        except KeyboardInterrupt:
            print("[live_px4_acro] Ctrl+C received; flushing blackbox logs...")

        if args.gt_out_dir is not None:
            args.gt_out_dir.mkdir(parents=True, exist_ok=True)
            gt_log = {
                "arena_manifest": str(manifest_path),
                "legacy_baseline": bool(args.legacy_baseline),
                "frames": gt_blackbox_frames,
            }
            (args.gt_out_dir / "hidden_gt_log.json").write_text(
                json.dumps(gt_log, indent=2) + "\n", encoding="utf-8"
            )

        st_msg = RosString()
        st_msg.data = json.dumps({"phase": "complete", "frames": frame_idx})
        for _ in range(5):
            pub_status.publish(st_msg)
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(0.02)

        summary = {
            "px4_heartbeat_ok": px4_heartbeat_ok,
            "px4_armed": px4_armed,
            "airframe": args.airframe,
            "ekf_source": args.ekf_source,
            "unhardened_px4_ekf": bool(args.unhardened_px4_ekf),
            "rtk_mode": args.rtk_mode,
            "clock_offset_us": camera_clock_offset_us,
            "px4_ekf_msgs_rx": px4_ekf_msgs_rx,
            "px4_ekf_msgs_published": px4_ekf_msgs_published,
            "elrs_usb_connected": has_hw_elrs,
            "elrs_device_name": elrs.device_name,
            "frames_streamed": frame_idx,
            "max_altitude_enu_m": round(max_alt_m, 3),
            "max_east_travel_enu_m": round(max_east_m, 3),
            "max_speed_mps": round(max_speed_mps, 3),
            "max_omega_deg_s": round(max_omega_deg_s, 1),
        }
        print("[live_px4_acro] Flight summary:", json.dumps(summary))
        if args.summary_json is not None:
            args.summary_json.parent.mkdir(parents=True, exist_ok=True)
            args.summary_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

        if cb_phys_imu is not None:
            try:
                SimulationManager.deregister_callback(cb_phys_imu)
            except Exception:
                pass
        elrs.close()
        timeline.stop()
        try:
            mav_backend.stop()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()
        _clean_done = True
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
        if locals().get("_clean_done", False):
            import threading as _threading

            def _close_watchdog() -> None:
                time.sleep(8.0)
                os._exit(0)

            _threading.Thread(target=_close_watchdog, daemon=True).start()
        sim_app.close()


if __name__ == "__main__":
    main()
