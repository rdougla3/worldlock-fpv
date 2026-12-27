#!/usr/bin/env python3
"""
Parallel Track M (Phase M1 — Tasks M1.4 & M1.5):
No-Cheat Single-Camera RTK-Posed Fisheye Mapping Flight in NVIDIA Isaac Sim 6.0.1 (`RTX - Real-Time`).

Workflow:
  1. Exports the Compound Urban-Park ground-truth manifest & non-convex WGS-84 GeoJSON geofence.
  2. Invokes C++20 `ar_fpv_arena_mapper --plan-only` to plan the tame 6-8 min 6S LiPo multi-tier
     oblique + cross-grid trajectory inside the safety-inset geofence.
  3. Launches Isaac Sim 6.0.1 strictly in `RTX - Real-Time` (`RaytracedLighting`) mode, populates
     buildings, cantilevered portico overhang, PBR reflective glass windows, glossy metallic roofs,
     utility poles, trees, and high-altitude cloud-shadow slabs.
  4. Steps through every planned keyframe while dynamically sweeping cloud-shadow slabs and
     modulating sun intensity (real RTX dynamic lighting & view-dependent PBR specular glare!),
     saving ONLY raw distorted `kb4` fisheye RGB frames + perturbed no-cheat RTK-Fixed/IMU pose
     priors (`T_world_cam_prior` — ZERO USD meshes or RTX depth maps passed to the mapper!).
  5. Invokes C++20 `ar_fpv_arena_mapper` to reconstruct `scanned_isaac_rtx_arena.glb` and grades it
     against the true USD geometry via `ar_fpv_mesh_evaluator`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path
from typing import Dict, List

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from compound_urban_park_arena import (
    export_compound_arena_manifest,
    populate_compound_urban_park_usd_stage,
)
from outdoor_arena_builder import (
    compute_usd_camera_pose_from_enu_rdf,
    configure_fpv_fisheye_camera,
)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run No-Cheat Single-Camera RTK-SfM/MVS Mapping Flight in Isaac Sim 6.0.1 RTX"
    )
    parser.add_argument(
        "--build-dir",
        type=Path,
        default=THIS_DIR.parent.parent / "build",
        help="CMake build directory containing ar_fpv_arena_mapper and ar_fpv_mesh_evaluator",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=THIS_DIR.parent / "grader" / "generated" / "isaac_rtx_mapping",
        help="Output directory for captured RTX fisheye keyframes, scanned .glb, and accuracy report",
    )
    parser.add_argument("--rtk-pos-std-m", type=float, default=0.012)
    parser.add_argument("--imu-att-std-deg", type=float, default=0.09)
    parser.add_argument("--stereo-stride", type=int, default=3)
    parser.add_argument("--tsdf-voxel-m", type=float, default=0.050)
    parser.add_argument("--dynamic-lighting", action="store_true", default=True)
    parser.add_argument("--reuse-captured-frames", action="store_true")
    parser.add_argument("--enforce-gates", action="store_true")
    parser.add_argument("--gui", action="store_true")
    args = parser.parse_args()

    os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")

    arena_dir = args.out_dir / "arena"
    frames_dir = args.out_dir / "captured_rtx_keyframes"
    frames_dir.mkdir(parents=True, exist_ok=True)

    manifest = export_compound_arena_manifest(arena_dir)
    intr = manifest["intrinsics"]
    geofence_path = Path(manifest["geofence_spec_path"])
    gt_glb_path = Path(manifest["gt_occlusion_mesh_glb"])
    board_png = Path(manifest["calibration_board_texture_png"])

    mapper_bin = args.build_dir / "tools" / "arena_mapper" / "ar_fpv_arena_mapper"
    eval_bin = args.build_dir / "tools" / "arena_mapper" / "ar_fpv_mesh_evaluator"
    plan_json = args.out_dir / "planned_mapping_trajectory.json"
    frontend_geojson = args.out_dir / "frontend_geofence_and_gates.geojson"
    capture_manifest_path = frames_dir / "capture_manifest.json"
    scanned_glb = args.out_dir / "scanned_isaac_rtx_arena.glb"
    stats_json = args.out_dir / "reconstruction_stats.json"
    eval_json = args.out_dir / "mesh_accuracy_report.json"

    def run_reconstruction_and_eval() -> int:
        subprocess.run(
            [
                str(mapper_bin),
                "--geofence",
                str(geofence_path),
                "--capture-manifest",
                str(capture_manifest_path),
                "--stereo-stride",
                str(args.stereo_stride),
                "--tsdf-voxel-m",
                str(args.tsdf_voxel_m),
                "--append-calibration-board",
                "--out-glb",
                str(scanned_glb),
                "--out-stats-json",
                str(stats_json),
            ],
            check=True,
        )
        eval_cmd = [
            str(eval_bin),
            "--scanned-glb",
            str(scanned_glb),
            "--gt-glb",
            str(gt_glb_path),
            "--out-json",
            str(eval_json),
        ]
        if args.enforce_gates:
            eval_cmd.append("--enforce-gates")
        return subprocess.run(eval_cmd, check=False).returncode

    if args.reuse_captured_frames and capture_manifest_path.exists():
        sys.exit(run_reconstruction_and_eval())

    # 1. Plan tame 6-8 min 6S LiPo mission via C++20 planner
    subprocess.run(
        [
            str(mapper_bin),
            "--geofence",
            str(geofence_path),
            "--plan-only",
            "--out-plan-json",
            str(plan_json),
            "--out-frontend-geojson",
            str(frontend_geojson),
        ],
        check=True,
    )
    plan_data = json.loads(plan_json.read_text(encoding="utf-8"))
    keyframes_plan: List[Dict[str, object]] = plan_data["keyframes"]
    print(
        f"[isaac_mapping] Planned {len(keyframes_plan)} keyframes "
        f"(T={plan_data['total_duration_s']:.1f}s, SoC_rem={plan_data['estimated_remaining_soc_pct']:.1f}%). "
        f"Booting Isaac Sim 6.0.1 RTX - Real-Time..."
    )

    from isaacsim import SimulationApp

    sim_app = SimulationApp(
        {
            "headless": not args.gui,
            "renderer": "RaytracedLighting",  # Mandatory 12 GB VRAM guardrail
            "anti_aliasing": 3,
            "width": int(intr["width"]),
            "height": int(intr["height"]),
        }
    )

    rc = 1
    try:
        import omni.timeline
        import omni.usd
        from isaacsim.sensors.camera.camera import Camera
        from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
        from pxr import Gf
        from scipy.spatial.transform import Rotation

        pg = PegasusInterface()
        pg.initialize_world()

        stage = omni.usd.get_context().get_stage()
        rig_handles = populate_compound_urban_park_usd_stage(
            stage, board_png, arena_dir / "textures"
        )
        sun_prim = rig_handles["sun_prim"]
        cloud_ops = rig_handles["cloud_ops"]

        cam = Camera(
            prim_path="/World/MappingFisheyeCamera",
            frequency=120,
            resolution=(int(intr["width"]), int(intr["height"])),
        )
        configure_fpv_fisheye_camera(cam, intr, enable_depth_gt=False)

        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        # Warm up RTX shader compilation & texture streaming
        for _ in range(28):
            sim_app.update()

        rng = np.random.default_rng(20261226)
        # Realistic smooth time-correlated RTK carrier wander + 1 kHz SPI-IMU attitude residual
        # plus per-epoch carrier/gyro jitter
        slow_pos_bias = np.zeros(3, dtype=np.float64)
        slow_att_bias = np.zeros(3, dtype=np.float64)
        att_std_rad = math.radians(args.imu_att_std_deg)

        captured_records: List[Dict[str, object]] = []
        for k_idx, kf in enumerate(keyframes_plan):
            t_s = float(kf["t_s"])
            p_cam_true = np.asarray(kf["p_enu_cam_m"], dtype=np.float64)
            q_cam_xyzw = np.asarray(kf["q_enu_cam_xyzw"], dtype=np.float64)
            R_enu_rdf_true = Rotation.from_quat(q_cam_xyzw).as_matrix()

            # Dynamic Passing-Cloud Shadow Sweep & Sunlight Modulation across the 3-6 min flight!
            if args.dynamic_lighting:
                sun_scale = 0.78 + 0.28 * math.sin(0.055 * t_s)
                sun_prim.GetIntensityAttr().Set(float(2300.0 * sun_scale))
                for c_tr, cx0, cy0 in cloud_ops:
                    # Sweep cloud gobo slabs at (0.65, 0.35) m/s overhead
                    dx = ((cx0 + 0.65 * t_s + 30.0) % 90.0) - 30.0
                    dy = ((cy0 + 0.35 * t_s + 28.0) % 56.0) - 28.0
                    c_tr.Set(Gf.Vec3d(float(dx), float(dy), 44.0))

            pos_usd, quat_wxyz = compute_usd_camera_pose_from_enu_rdf(p_cam_true, R_enu_rdf_true)
            cam.set_world_pose(pos_usd, quat_wxyz, camera_axes="usd")

            # Advance 3 render ticks so Omniverse Hydra 2-tick OgnSdPostRenderVarToHost FIFO flushes
            # the exact stationary frame at `pos_usd`
            for _ in range(3):
                sim_app.update()

            rgba = cam.get_rgba()
            if rgba is None or rgba.size == 0:
                continue
            rgb = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)
            raw_name = f"kf_{k_idx:04d}.rgb"
            with open(frames_dir / raw_name, "wb") as rf:
                rf.write(rgb.tobytes())

            # Inject no-cheat Gauss-Markov + white RTK/IMU pose perturbation
            slow_pos_bias = 0.92 * slow_pos_bias + rng.normal(0.0, 0.28 * args.rtk_pos_std_m, 3)
            slow_att_bias = 0.92 * slow_att_bias + rng.normal(0.0, 0.28 * att_std_rad, 3)
            dp = slow_pos_bias + rng.normal(0.0, 0.75 * args.rtk_pos_std_m, 3)
            dw = slow_att_bias + rng.normal(0.0, 0.75 * att_std_rad, 3)

            R_prior = R_enu_rdf_true @ Rotation.from_rotvec(dw).as_matrix()
            p_prior = p_cam_true + dp
            q_prior_xyzw = Rotation.from_matrix(R_prior).as_quat()

            captured_records.append(
                {
                    "frame_id": k_idx,
                    "t_exp_mid_us": int(round(t_s * 1e6)),
                    "rgb_raw_file": raw_name,
                    "p_enu_cam_prior_m": [float(v) for v in p_prior],
                    "q_enu_cam_prior_xyzw": [float(v) for v in q_prior_xyzw],
                    "pos_std_m": float(args.rtk_pos_std_m),
                    "att_std_rad": float(att_std_rad),
                }
            )
            if (k_idx + 1) % 100 == 0 or k_idx + 1 == len(keyframes_plan):
                print(f"[isaac_mapping] Captured {k_idx + 1}/{len(keyframes_plan)} RTX fisheye keyframes...")

        cap_man = {
            "intrinsics": intr,
            "dynamic_lighting_enabled": bool(args.dynamic_lighting),
            "keyframes": captured_records,
        }
        capture_manifest_path.write_text(json.dumps(cap_man, indent=2) + "\n", encoding="utf-8")
        timeline.stop()

        # CRITICAL: Omniverse Kit's `sim_app.close()` invokes C++ `std::exit(0)` directly inside
        # Kit teardown, terminating Python before any post-`close()` statements can run! Execute
        # C++20 reconstruction & gate enforcement BEFORE `sim_app.close()`, and propagate non-zero
        # gate failures explicitly via `os._exit(rc)`!
        rc = run_reconstruction_and_eval()
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
        if rc != 0:
            os._exit(rc)
        sim_app.close()


if __name__ == "__main__":
    main()
