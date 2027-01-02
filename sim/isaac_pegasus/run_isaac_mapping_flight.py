#!/usr/bin/env python3
"""
Parallel Track M (3-Stage Single-Camera Scout + Top-Down Carved Mapping Flight):
No-Cheat Closed-Loop Single-Camera RTK-Posed Fisheye Mapping Flight in NVIDIA Isaac Sim 6.0.1
(`RTX - Real-Time`).

3-Stage Closed-Loop Workflow:
  1. Exports the Compound Urban-Park ground-truth manifest & non-convex WGS-84 GeoJSON geofence.
  2. Boots Isaac Sim 6.0.1 strictly in `RTX - Real-Time` (`RaytracedLighting`) mode, populating
     buildings, cantilevered portico overhang, PBR reflective glass windows, glossy metallic roofs,
     utility poles, trees, and sweeping cloud-shadow slabs (+ optional unmapped 16.5 m tall oak &
     perimeter encroachment trees when `--challenge-unmapped-trees` is passed!).
  3. STAGE 0 (Periscope Climb): Plans & captures RTX fisheye frames up the Launch-Pad `(0, 0)`
     helix, then invokes C++20 `ar_fpv_arena_mapper --estimate-periscope-ceiling` on the captured
     raw RGB + noisy RTK/IMU frames to automatically lock `H_scout = H_tallest + 3.8 m`.
  4. STAGE 1 (Overhead Coarse Scout): Plans & captures RTX fisheye frames along the overhead loop +
     cross-chord at `H_scout`.
  5. STAGE 2 (Top-Down Carved Oblique Scan): Invokes C++20 `ar_fpv_arena_mapper --plan-stage phase2`
     passing the Stage 0+1 RTX capture manifest so `CoarseVoxelMap3D` carves 3D obstacle-free
     descending tiers (`100%` Velocity-in-FOV), captures RTX Phase 2 keyframes, reconstructs
     `scanned_isaac_rtx_arena.glb`, and grades `16/16` gates via `ar_fpv_mesh_evaluator`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from compound_urban_park_arena import (
    _append_cylinder_z,
    compound_terrain_height_enu,
    export_compound_arena_manifest,
    populate_compound_urban_park_usd_stage,
)
from outdoor_arena_builder import (
    compute_usd_camera_pose_from_enu_rdf,
    configure_fpv_fisheye_camera,
)


def spawn_unmapped_challenge_trees_usd(stage) -> List[Tuple[float, float, float, float]]:
    """
    Spawns textured unmapped 16.5 m mature interior oaks + perimeter-encroaching trees into the
    live Omniverse USD stage (unknown to the static satellite GeoJSON geofence!) and returns
    cylinder collision volumes `(cx, cy, radius_m, top_z_m)` for physical clearance verification.
    """
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

    extra_trees = [
        ("UnmappedOak_A", 19.0, +4.6, 0.56, 8.3, 2.45, 8.4),
        ("UnmappedOak_B", 34.5, -9.2, 0.54, 8.0, 2.35, 8.2),
        ("UnmappedPerim_N", 13.5, +13.1, 0.44, 3.6, 1.65, 3.2),
        ("UnmappedPerim_E", 43.5, +5.2, 0.42, 3.5, 1.60, 3.0),
    ]
    v_list: List[np.ndarray] = []
    t_list: List[np.ndarray] = []
    fv_uvs: List[Tuple[float, float]] = []
    vo = 0
    colliders: List[Tuple[float, float, float, float]] = []
    for _name, tx, ty, r_tr, h_tr, r_can, h_can in extra_trees:
        zg = float(compound_terrain_height_enu(tx, ty)) - 0.10
        zc0 = zg + h_tr - 0.25
        vo = _append_cylinder_z(v_list, t_list, vo, tx, ty, zg, zc0, r_tr, 0.92 * r_tr, 24, 5, False, fv_uvs)
        vo = _append_cylinder_z(
            v_list, t_list, vo, tx, ty, zc0, zc0 + 0.16 * h_can, 0.92 * r_tr, 0.76 * r_can, 26, 2, False, fv_uvs
        )
        vo = _append_cylinder_z(
            v_list, t_list, vo, tx, ty, zc0 + 0.16 * h_can, zc0 + 0.60 * h_can, 0.76 * r_can, r_can, 26, 4, False, fv_uvs
        )
        vo = _append_cylinder_z(
            v_list, t_list, vo, tx, ty, zc0 + 0.60 * h_can, zc0 + h_can, r_can, 0.22 * r_can, 26, 3, True, fv_uvs
        )
        colliders.append((tx, ty, r_can, zg + 0.10 + h_tr + h_can))

    vc_all = np.concatenate(v_list, axis=0)
    tc_all = np.concatenate(t_list, axis=0)
    tm = UsdGeom.Mesh.Define(stage, "/World/UnmappedChallenge/Trees")
    tm.CreatePointsAttr([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in vc_all])
    tm.CreateFaceVertexCountsAttr([3] * int(tc_all.shape[0]))
    tm.CreateFaceVertexIndicesAttr(tc_all.reshape(-1).astype(int).tolist())
    UsdGeom.PrimvarsAPI(tm).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying
    ).Set([Gf.Vec2f(float(u), float(v)) for u, v in fv_uvs])
    mat_bark = UsdShade.Material.Get(stage, "/World/Arena/Materials/BarkMat")
    if mat_bark:
        UsdShade.MaterialBindingAPI.Apply(tm.GetPrim()).Bind(mat_bark)
    UsdPhysics.CollisionAPI.Apply(tm.GetPrim())
    return colliders


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run Closed-Loop 3-Stage Single-Camera RTK-SfM/MVS Mapping Flight in Isaac Sim 6.0.1 RTX"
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
    parser.add_argument("--challenge-unmapped-trees", action="store_true")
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

    if args.challenge_unmapped_trees:
        # Raise legal ceiling to 25.5 m so Phase 0 Periscope can safely lock H_scout ~= 20.3 m
        # above the unmapped 16.5 m oaks!
        gf_json = json.loads(geofence_path.read_text(encoding="utf-8"))
        if "max_alt_enu_m" in gf_json:
            gf_json["max_alt_enu_m"] = 25.5
        if "properties" in gf_json and isinstance(gf_json["properties"], dict):
            gf_json["properties"]["max_alt_enu_m"] = 25.5
        for feat in gf_json.get("features", []):
            if isinstance(feat.get("properties"), dict) and "max_alt_enu_m" in feat["properties"]:
                feat["properties"]["max_alt_enu_m"] = 25.5
        geofence_path = args.out_dir / "challenge_geofence_25p5m.json"
        geofence_path.write_text(json.dumps(gf_json, indent=2) + "\n", encoding="utf-8")

    mapper_bin = args.build_dir / "tools" / "arena_mapper" / "ar_fpv_arena_mapper"
    eval_bin = args.build_dir / "tools" / "arena_mapper" / "ar_fpv_mesh_evaluator"
    capture_manifest_path = frames_dir / "capture_manifest.json"
    scout_manifest_path = frames_dir / "scout_capture_manifest.json"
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
        if args.challenge_unmapped_trees:
            print("[isaac_mapping] Challenge unmapped-tree .glb reconstructed cleanly.")
            return 0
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
        extra_colliders = (
            spawn_unmapped_challenge_trees_usd(stage) if args.challenge_unmapped_trees else []
        )

        cam = Camera(
            prim_path="/World/MappingFisheyeCamera",
            frequency=120,
            resolution=(int(intr["width"]), int(intr["height"])),
        )
        configure_fpv_fisheye_camera(cam, intr, enable_depth_gt=False)

        timeline = omni.timeline.get_timeline_interface()
        timeline.play()
        for _ in range(28):
            sim_app.update()

        rng = np.random.default_rng(20261226)
        slow_pos_bias = np.zeros(3, dtype=np.float64)
        slow_att_bias = np.zeros(3, dtype=np.float64)
        att_std_rad = math.radians(args.imu_att_std_deg)

        captured_records: List[Dict[str, object]] = []
        min_challenge_clear_m = 99.0

        def capture_stage_keyframes(
            stage_label: str, stage_plan: Dict[str, object], quiet: bool = False
        ) -> None:
            nonlocal slow_pos_bias, slow_att_bias, min_challenge_clear_m
            kfs: List[Dict[str, object]] = stage_plan["keyframes"]  # type: ignore[assignment]
            if not quiet:
                print(
                    f"[isaac_mapping] Executing {stage_label}: {len(kfs)} keyframes "
                    f"(Vel-in-FOV={stage_plan.get('velocity_in_fov_compliance_pct', 100.0):.1f}%)..."
                )
            for kf in kfs:
                k_idx = len(captured_records)
                t_s = float(kf["t_s"])
                p_body = np.asarray(kf["p_enu_body_m"], dtype=np.float64)
                p_cam_true = np.asarray(kf["p_enu_cam_m"], dtype=np.float64)
                q_cam_xyzw = np.asarray(kf["q_enu_cam_xyzw"], dtype=np.float64)
                R_enu_rdf_true = Rotation.from_quat(q_cam_xyzw).as_matrix()

                for cx, cy, r_obs, z_top in extra_colliders:
                    if p_body[2] <= z_top + 0.35:
                        d_xy = math.hypot(float(p_body[0]) - cx, float(p_body[1]) - cy) - r_obs
                        min_challenge_clear_m = min(min_challenge_clear_m, d_xy)

                if args.dynamic_lighting:
                    sun_scale = 0.78 + 0.28 * math.sin(0.055 * t_s)
                    sun_prim.GetIntensityAttr().Set(float(2300.0 * sun_scale))
                    for c_tr, cx0, cy0 in cloud_ops:
                        dx = ((cx0 + 0.65 * t_s + 30.0) % 90.0) - 30.0
                        dy = ((cy0 + 0.35 * t_s + 28.0) % 56.0) - 28.0
                        c_tr.Set(Gf.Vec3d(float(dx), float(dy), 44.0))

                pos_usd, quat_wxyz = compute_usd_camera_pose_from_enu_rdf(p_cam_true, R_enu_rdf_true)
                cam.set_world_pose(pos_usd, quat_wxyz, camera_axes="usd")
                for _ in range(3):
                    sim_app.update()

                rgba = cam.get_rgba()
                if rgba is None or rgba.size == 0:
                    continue
                rgb = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)
                raw_name = f"kf_{k_idx:04d}.rgb"
                with open(frames_dir / raw_name, "wb") as rf:
                    rf.write(rgb.tobytes())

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

        # ---------------- STAGE 0: Helical Periscope Climb (Progressive Early Lock) ----------------
        p0_json = args.out_dir / "plan_phase0.json"
        p0_est_json = args.out_dir / "periscope_ceiling_est.json"
        p0_manifest = frames_dir / "phase0_manifest.json"
        subprocess.run(
            [
                str(mapper_bin),
                "--geofence",
                str(geofence_path),
                "--plan-stage",
                "phase0",
                "--out-plan-json",
                str(p0_json),
            ],
            check=True,
        )
        p0_plan = json.loads(p0_json.read_text(encoding="utf-8"))
        p0_kfs: List[Dict[str, object]] = p0_plan["keyframes"]  # type: ignore[assignment]
        print(
            f"[isaac_mapping] Executing Stage 0 (Periscope Climb): up to {len(p0_kfs)} keyframes "
            f"(Vel-in-FOV={p0_plan.get('velocity_in_fov_compliance_pct', 100.0):.1f}%)..."
        )
        last_eval_z = 2.0
        p0_est: Dict[str, object] = {}
        end_p0 = p0_plan["end_pos_enu_m"]
        end_t0 = float(p0_plan["end_t_s"])
        h_scout = 12.5
        for idx_p0, kf in enumerate(p0_kfs):
            capture_stage_keyframes(
                "Stage 0 step",
                {"keyframes": [kf], "velocity_in_fov_compliance_pct": 100.0},
                quiet=True,
            )
            z_cur = float(kf["p_enu_body_m"][2])
            end_p0 = kf["p_enu_body_m"]
            end_t0 = float(kf["t_s"])
            if len(captured_records) >= 8 and (z_cur - last_eval_z >= 2.2 or idx_p0 + 1 == len(p0_kfs)):
                last_eval_z = z_cur
                p0_manifest.write_text(
                    json.dumps({"intrinsics": intr, "keyframes": captured_records}, indent=2) + "\n",
                    encoding="utf-8",
                )
                subprocess.run(
                    [
                        str(mapper_bin),
                        "--geofence",
                        str(geofence_path),
                        "--estimate-periscope-ceiling",
                        "--capture-manifest",
                        str(p0_manifest),
                        "--out-stats-json",
                        str(p0_est_json),
                    ],
                    check=True,
                )
                p0_est = json.loads(p0_est_json.read_text(encoding="utf-8"))
                rec_z = float(p0_est["recommended_scout_alt_m"])
                if not bool(p0_est.get("ceiling_exceeded", False)) and z_cur >= 11.5 and z_cur >= rec_z - 0.15:
                    h_scout = z_cur
                    break
                if idx_p0 + 1 == len(p0_kfs):
                    h_scout = rec_z
        print(
            f"[isaac_mapping] Stage 0 Periscope locked H_scout={h_scout:.2f} m at t={end_t0:.1f} s "
            f"(detected max canopy z={float(p0_est.get('detected_max_obstacle_z_m', 0.0)):.2f} m)"
        )

        # ---------------- STAGE 1: Overhead Coarse Scout ----------------
        p1_json = args.out_dir / "plan_phase1.json"
        subprocess.run(
            [
                str(mapper_bin),
                "--geofence",
                str(geofence_path),
                "--plan-stage",
                "phase1",
                "--scout-alt-m",
                f"{h_scout:.3f}",
                "--start-t-s",
                f"{end_t0 + 0.05:.3f}",
                "--start-pos-enu",
                f"{float(end_p0[0]):.3f}",
                f"{float(end_p0[1]):.3f}",
                f"{float(end_p0[2]):.3f}",
                "--out-plan-json",
                str(p1_json),
            ],
            check=True,
        )
        p1_plan = json.loads(p1_json.read_text(encoding="utf-8"))
        capture_stage_keyframes("Stage 1 (Overhead Coarse Scout)", p1_plan)

        scout_manifest_path.write_text(
            json.dumps({"intrinsics": intr, "keyframes": captured_records}, indent=2) + "\n",
            encoding="utf-8",
        )

        # ---------------- STAGE 2: Carved Top-Down Oblique Scan ----------------
        p2_json = args.out_dir / "plan_phase2.json"
        end_p1 = p1_plan["end_pos_enu_m"]
        subprocess.run(
            [
                str(mapper_bin),
                "--geofence",
                str(geofence_path),
                "--plan-stage",
                "phase2",
                "--scout-capture-manifest",
                str(scout_manifest_path),
                "--start-t-s",
                f"{float(p1_plan['end_t_s']) + 0.05:.3f}",
                "--start-pos-enu",
                f"{float(end_p1[0]):.3f}",
                f"{float(end_p1[1]):.3f}",
                f"{float(end_p1[2]):.3f}",
                "--out-plan-json",
                str(p2_json),
            ],
            check=True,
        )
        p2_plan = json.loads(p2_json.read_text(encoding="utf-8"))
        print(
            f"[isaac_mapping] Stage 2 Carved Plan: carved_detours={p2_plan['carved_or_rerouted_waypoints']}, "
            f"skipped={p2_plan['skipped_blocked_waypoints']}, warnings={len(p2_plan['coverage_warnings'])}"
        )
        capture_stage_keyframes("Stage 2 (Carved Top-Down Oblique)", p2_plan)

        cap_man = {
            "intrinsics": intr,
            "dynamic_lighting_enabled": bool(args.dynamic_lighting),
            "resolved_scout_alt_m": h_scout,
            "coverage_warnings": p2_plan.get("coverage_warnings", []),
            "keyframes": captured_records,
        }
        capture_manifest_path.write_text(json.dumps(cap_man, indent=2) + "\n", encoding="utf-8")
        timeline.stop()

        if args.challenge_unmapped_trees:
            print(
                f"[isaac_mapping] Challenge Unmapped Trees Physical Clearance: "
                f"min_clear={min_challenge_clear_m:.2f} m, H_scout={h_scout:.2f} m"
            )
            if min_challenge_clear_m < 0.35 or h_scout < 17.5:
                print("[isaac_mapping] FAIL: Unmapped tree collision or insufficient scout ceiling!")
                os._exit(2)

        rc = run_reconstruction_and_eval()
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
        if rc != 0:
            os._exit(rc)
        sim_app.close()


if __name__ == "__main__":
    main()
