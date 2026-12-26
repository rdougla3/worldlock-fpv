#!/usr/bin/env python3
"""
Milestone 3 (Task 3.2): Semi-Structured Outdoor USD Arena, RTX Real-Time Fisheye Camera Rig,
and Adaptive Error-Bounded Binary glTF 2.0 (.glb) Static Occlusion Mesh Exporter.

Compatible with NVIDIA Isaac Sim 6.0.1 + Pegasus Simulator 6.0 (`isaac6_jazzy`) on R620+ drivers.
All arena coordinates are in canonical local ENU meters (+X East, +Y North, +Z Up) centered at
(0, 0, 0) on the Takeoff Launch Mat (docs/ar_fpv_source_of_truth.md Sections 3, 6 & 8).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np
from PIL import Image

# Official libapriltag tag36h11 10x10 bitmaps (outer ring 0,9 = 1-cell white quiet border;
# ring 1..8 = 8x8 black tag outer border matching physical `tag_size_m`).
TAG36H11_10X10: Dict[int, List[str]] = {
    0: [
        "1111111111",
        "1000000001",
        "1011010101",
        "1001110101",
        "1001100001",
        "1010100001",
        "1001011001",
        "1000010001",
        "1000000001",
        "1111111111",
    ],
    1: [
        "1111111111",
        "1000000001",
        "1011011001",
        "1001011101",
        "1011110001",
        "1001100001",
        "1010110101",
        "1000100101",
        "1000000001",
        "1111111111",
    ],
    2: [
        "1111111111",
        "1000000001",
        "1011011101",
        "1001001001",
        "1010000001",
        "1000100101",
        "1000010001",
        "1000111001",
        "1000000001",
        "1111111111",
    ],
    3: [
        "1111111111",
        "1000000001",
        "1011100101",
        "1000011101",
        "1010011101",
        "1010100101",
        "1011001001",
        "1001100001",
        "1000000001",
        "1111111111",
    ],
}


@dataclass(frozen=True)
class TreeSpec:
    name: str
    x_enu: float
    y_enu: float
    trunk_radius_m: float
    trunk_height_m: float
    canopy_radius_m: float
    canopy_height_m: float


# Strategic tree layout along the East (+X_ENU) race corridor:
# Trees 0..2 partially occlude virtual race gates during low passes; Trees 3..7 frame the meadow.
ARENA_TREES: Tuple[TreeSpec, ...] = (
    TreeSpec("Tree_00_Occluder", 13.2, -0.82, 0.36, 4.2, 1.40, 2.6),
    TreeSpec("Tree_01_Occluder", 22.5, +0.82, 0.38, 4.5, 1.48, 2.8),
    TreeSpec("Tree_02_Occluder", 32.0, -0.82, 0.37, 4.4, 1.45, 2.7),
    TreeSpec("Tree_03_FlankN", 10.5, +4.80, 0.38, 4.8, 1.60, 3.0),
    TreeSpec("Tree_04_FlankS", 17.5, -4.60, 0.40, 5.0, 1.65, 3.1),
    TreeSpec("Tree_05_FlankN", 27.0, +5.10, 0.37, 4.7, 1.55, 2.9),
    TreeSpec("Tree_06_FlankS", 37.5, -4.90, 0.42, 5.2, 1.75, 3.2),
    TreeSpec("Tree_07_FarN", 46.0, +4.20, 0.39, 4.9, 1.60, 3.0),
)

# Virtual 3D hollow FPV race gates in local ENU meters (rendered ONLY by Ground ArCompositorEngine
# and hidden Grader; never placed as physical USD meshes in the simulated live camera feed).
VIRTUAL_RACE_GATES: Tuple[Dict[str, object], ...] = (
    {
        "gate_id": 0,
        "x_enu_m": 16.5,
        "y_enu_m": -0.15,
        "z_enu_m": 2.35,
        "half_width_m": 1.65,
        "half_height_m": 1.55,
        "bar_thickness_m": 0.34,
        "rgba": [0.05, 0.98, 0.88, 1.0],
    },
    {
        "gate_id": 1,
        "x_enu_m": 26.5,
        "y_enu_m": +0.20,
        "z_enu_m": 2.55,
        "half_width_m": 1.70,
        "half_height_m": 1.60,
        "bar_thickness_m": 0.34,
        "rgba": [1.00, 0.45, 0.10, 1.0],
    },
    {
        "gate_id": 2,
        "x_enu_m": 36.5,
        "y_enu_m": -0.18,
        "z_enu_m": 2.45,
        "half_width_m": 1.70,
        "half_height_m": 1.60,
        "bar_thickness_m": 0.34,
        "rgba": [0.20, 0.95, 0.35, 1.0],
    },
)


def default_fisheye_intrinsics(mode_1080p: bool = False) -> Dict[str, object]:
    width = 1920 if mode_1080p else 1280
    height = 1080 if mode_1080p else 720
    fx = 916.725 if mode_1080p else 611.15
    k = [-0.018, 0.003, -0.0004, 0.0]
    # Forward odd-power ftheta mapping (even powers strictly zeroed per Source of Truth Section 8)
    ftheta_forward_odd = [0.0, fx, 0.0, fx * k[0], 0.0, fx * k[1]]
    # Backward DriveWorks/RTX OmniLensDistortionFthetaAPI series reversion theta(r_px) odd powers:
    # r = f*(theta + k1*theta^3) => theta(r) = (1/f)*r - (k1 / f^3)*r^3 + O(r^5), even terms = 0.
    inv_f = 1.0 / fx
    ftheta_rtx_backward_k0_k4 = [0.0, inv_f, 0.0, -k[0] * (inv_f**3), 0.0]
    return {
        "intrinsics_id": 0,
        "width": width,
        "height": height,
        "fx": fx,
        "fy": fx,
        "cx": 0.5 * width,
        "cy": 0.5 * height,
        "k": k,
        "max_fov_deg": 140.0,
        "omniverse_ftheta_forward_odd_coeffs": ftheta_forward_odd,
        "omniverse_ftheta_rtx_backward_k0_k4": ftheta_rtx_backward_k0_k4,
    }


def calibration_board_spec() -> Dict[str, object]:
    """
    Ground-Surveyed True-ENU Vertical AprilTag Calibration Board (Source of Truth Section 3):
    - Positioned East of Launch Pad (0, 0, 0) at x = +1.60 m, y = 0.00 m, center z = 0.92 m so a
      +28 deg uptilted FPV camera resting at z ~= 0.12 m sees the 2x2 tag grid centered in FOV.
    - Two ground/frame RTK survey pins provide a 1.80 m True-ENU baseline (< 0.1 deg azimuth):
        pin_left_enu  = [1.60, +0.90, 0.00]
        pin_right_enu = [1.60, -0.90, 0.00]
      By PadCalibrator::compute_board_pose_in_enu:
        +X_board = (0, -1, 0) (horizontal right when looking East at the board)
        +Y_board = (0,  0, -1) (vertical down)
        +Z_board = (+1, 0, 0) (horizontal East into the board, away from camera)
    """
    board_width_m = 0.80
    board_height_m = 0.80
    tag_size_m = 0.22
    half_pitch_m = 0.17  # 0.34 m center-to-center spacing on 0.80 m square board
    # 2x2 layout in board frame (+X_board right, +Y_board down, Z_board = 0):
    tags = [
        {"id": 0, "center_board_m": [-half_pitch_m, -half_pitch_m, 0.0], "tag_size_m": tag_size_m},
        {"id": 1, "center_board_m": [+half_pitch_m, -half_pitch_m, 0.0], "tag_size_m": tag_size_m},
        {"id": 2, "center_board_m": [-half_pitch_m, +half_pitch_m, 0.0], "tag_size_m": tag_size_m},
        {"id": 3, "center_board_m": [+half_pitch_m, +half_pitch_m, 0.0], "tag_size_m": tag_size_m},
    ]
    return {
        "board_center_enu_m": [1.60, 0.00, 0.92],
        "pin_left_enu_m": [1.60, +0.90, 0.00],
        "pin_right_enu_m": [1.60, -0.90, 0.00],
        "board_width_m": board_width_m,
        "board_height_m": board_height_m,
        "tag_family": "tag36h11",
        "tag_size_m": tag_size_m,
        "tags": tags,
    }


def generate_calibration_board_png(output_png: Path, tex_px: int = 1024) -> Dict[str, object]:
    """
    Renders a crisp, metric-accurate 1024x1024 grayscale/RGB PNG texture for the 0.80 m x 0.80 m
    vertical AprilTag board. Note that each official 10x10 bitmap has an 8x8 black tag outer square
    (cells 1..8), so 1 tag bit cell = tag_size_m / 8.0.
    """
    spec = calibration_board_spec()
    bw = float(spec["board_width_m"])
    bh = float(spec["board_height_m"])
    img = np.full((tex_px, tex_px, 3), 242, dtype=np.uint8)

    # Subtle outer frame border (12 px dark border at extreme edge so white quiet zone stays wide)
    img[:8, :, :] = 45
    img[-8:, :, :] = 45
    img[:, :8, :] = 45
    img[:, -8:, :] = 45

    for tag in spec["tags"]:
        tid = int(tag["id"])
        cx_b, cy_b, _ = tag["center_board_m"]
        tsize = float(tag["tag_size_m"])
        cell_m = tsize / 8.0
        grid = TAG36H11_10X10[tid]
        # Cell (col_idx, row_idx) in 0..9 spans [-5*cell_m, +5*cell_m] around (cx_b, cy_b)
        for r_idx in range(10):
            y0_m = cy_b + (r_idx - 5.0) * cell_m
            y1_m = cy_b + (r_idx - 4.0) * cell_m
            py0 = max(0, min(tex_px, int(round((y0_m / bh + 0.5) * tex_px))))
            py1 = max(0, min(tex_px, int(round((y1_m / bh + 0.5) * tex_px))))
            for c_idx in range(10):
                x0_m = cx_b + (c_idx - 5.0) * cell_m
                x1_m = cx_b + (c_idx - 4.0) * cell_m
                px0 = max(0, min(tex_px, int(round((x0_m / bw + 0.5) * tex_px))))
                px1 = max(0, min(tex_px, int(round((x1_m / bw + 0.5) * tex_px))))
                val = 245 if grid[r_idx][c_idx] == "1" else 12
                img[py0:py1, px0:px1, :] = val

    output_png.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(img, mode="RGB").save(output_png)
    return spec


def terrain_height_enu(x: np.ndarray | float, y: np.ndarray | float) -> np.ndarray | float:
    """
    Smooth C^2 outdoor terrain relief z(x, y) in local ENU meters:
    - Flat leveled pad zone (z = 0.0) inside r <= 3.0 m around (0, 0) for stable pad takeoff & board survey.
    - Gentle rolling hills / berms further downrange along the East corridor.
    """
    x_arr = np.asarray(x, dtype=np.float64)
    y_arr = np.asarray(y, dtype=np.float64)
    r = np.hypot(x_arr, y_arr)
    # Smooth C^1 ramp from 0 inside r <= 3.0 m to 1 at r >= 7.0 m
    t = np.clip((r - 3.0) / 4.0, 0.0, 1.0)
    blend = t * t * (3.0 - 2.0 * t)

    undulation = (
        0.38 * np.sin(0.11 * x_arr) * np.cos(0.14 * y_arr)
        + 0.55 * np.exp(-((y_arr - 7.5) ** 2) / 28.0) * (0.5 + 0.5 * np.sin(0.09 * x_arr))
        + 0.50 * np.exp(-((y_arr + 7.5) ** 2) / 28.0) * (0.5 + 0.5 * np.cos(0.08 * x_arr))
    )
    z = blend * undulation
    if np.ndim(x) == 0 and np.ndim(y) == 0:
        return float(z)
    return z


def build_adaptive_arena_geometry_enu() -> Tuple[np.ndarray, np.ndarray, Dict[str, object]]:
    """
    Generates adaptive error-bounded static arena occlusion geometry (Terrain + Tree trunks/canopies)
    in canonical local ENU meters:
    - Cylindrical tree trunks use N_seg circumferential facets chosen so chordal sagitta
      e_hausdorff = R * (1 - cos(pi / N_seg)) <= 0.012 m (< 0.03 m Hausdorff requirement!).
    - Terrain uses finer cells near the flight corridor (|y| <= 10 m, x in [-4, 52] m) and coarser
      cells in the far field, keeping total triangle count well within 10k..80k (< 250k budget).
    """
    verts_list: List[np.ndarray] = []
    tris_list: List[np.ndarray] = []
    v_offset = 0

    # 1. Adaptive 2-zone terrain grid (fine corridor + coarse outer meadow without T-junction cracks
    #    via non-uniform tensor-product grid spacing!)
    xs = np.unique(
        np.concatenate(
            [
                np.linspace(-18.0, -4.0, 8),
                np.linspace(-4.0, 52.0, 85),  # 0.67 m step along flight corridor
                np.linspace(52.0, 80.0, 11),
            ]
        )
    )
    ys = np.unique(
        np.concatenate(
            [
                np.linspace(-36.0, -10.0, 11),
                np.linspace(-10.0, 10.0, 41),  # 0.50 m step across corridor
                np.linspace(10.0, 36.0, 11),
            ]
        )
    )
    xx, yy = np.meshgrid(xs, ys, indexing="ij")
    zz = terrain_height_enu(xx, yy)
    nx, ny = xs.size, ys.size
    t_verts = np.stack([xx, yy, zz], axis=-1).reshape(-1, 3).astype(np.float32)

    i_grid = np.arange(nx - 1, dtype=np.uint32)[:, None]
    j_grid = np.arange(ny - 1, dtype=np.uint32)[None, :]
    v00 = (i_grid * ny + j_grid).ravel()
    v10 = ((i_grid + 1) * ny + j_grid).ravel()
    v01 = (i_grid * ny + (j_grid + 1)).ravel()
    v11 = ((i_grid + 1) * ny + (j_grid + 1)).ravel()
    t_tris = np.concatenate(
        [
            np.stack([v00, v10, v11], axis=-1),
            np.stack([v00, v11, v01], axis=-1),
        ],
        axis=0,
    ).astype(np.uint32)

    verts_list.append(t_verts)
    tris_list.append(t_tris + v_offset)
    v_offset += t_verts.shape[0]

    # Estimate terrain midpoint chordal error across corridor cells
    mid_x = 0.5 * (xx[:-1, :-1] + xx[1:, 1:])
    mid_y = 0.5 * (yy[:-1, :-1] + yy[1:, 1:])
    interp_z = 0.5 * (zz[:-1, :-1] + zz[1:, 1:])
    corridor_mask = (mid_x >= -3.0) & (mid_x <= 50.0) & (np.abs(mid_y) <= 9.0)
    max_terrain_corridor_err_m = float(np.max(np.abs(terrain_height_enu(mid_x, mid_y) - interp_z)[corridor_mask]))

    # 2. High-accuracy tree trunks + tapered foliage crowns (Hausdorff error <= 1.5 cm)
    max_trunk_hausdorff_m = 0.0
    for tree in ARENA_TREES:
        z_base = float(terrain_height_enu(tree.x_enu, tree.y_enu)) - 0.08
        # Choose circumferential segments so R*(1 - cos(pi/N)) <= 0.008 m (8 mm!)
        n_ring = max(20, int(math.ceil(math.pi / math.acos(max(-1.0, 1.0 - 0.008 / tree.trunk_radius_m)))))
        trunk_sagitta_m = tree.trunk_radius_m * (1.0 - math.cos(math.pi / n_ring))
        max_trunk_hausdorff_m = max(max_trunk_hausdorff_m, trunk_sagitta_m)

        angles = np.linspace(0.0, 2.0 * math.pi, n_ring, endpoint=False)
        ca, sa = np.cos(angles), np.sin(angles)

        # 3-ring trunk (base -> mid -> top with slight natural 0.92 taper)
        z_rings = [z_base, z_base + 0.5 * tree.trunk_height_m, z_base + tree.trunk_height_m]
        r_rings = [tree.trunk_radius_m, 0.96 * tree.trunk_radius_m, 0.90 * tree.trunk_radius_m]
        trunk_v = []
        for zr, rr in zip(z_rings, r_rings):
            ring_xyz = np.stack(
                [tree.x_enu + rr * ca, tree.y_enu + rr * sa, np.full_like(ca, zr)], axis=-1
            )
            trunk_v.append(ring_xyz)
        trunk_v_arr = np.concatenate(trunk_v, axis=0).astype(np.float32)

        trunk_t = []
        for band in range(len(z_rings) - 1):
            b0 = band * n_ring
            b1 = (band + 1) * n_ring
            for k in range(n_ring):
                kn = (k + 1) % n_ring
                trunk_t.append([b0 + k, b0 + kn, b1 + kn])
                trunk_t.append([b0 + k, b1 + kn, b1 + k])
        trunk_t_arr = np.asarray(trunk_t, dtype=np.uint32)
        verts_list.append(trunk_v_arr)
        tris_list.append(trunk_t_arr + v_offset)
        v_offset += trunk_v_arr.shape[0]

        # Multi-ring foliage canopy ellipsoid/cone above trunk
        n_can = max(24, int(math.ceil(math.pi / math.acos(max(-1.0, 1.0 - 0.015 / tree.canopy_radius_m)))))
        canopy_sagitta_m = tree.canopy_radius_m * (1.0 - math.cos(math.pi / n_can))
        max_trunk_hausdorff_m = max(max_trunk_hausdorff_m, canopy_sagitta_m)

        c_ang = np.linspace(0.0, 2.0 * math.pi, n_can, endpoint=False)
        cca, csa = np.cos(c_ang), np.sin(c_ang)
        z_c0 = z_base + tree.trunk_height_m - 0.35
        n_lat = 7
        can_v = [[tree.x_enu, tree.y_enu, z_c0]]  # bottom cap center idx 0
        for lat_i in range(n_lat):
            frac = lat_i / (n_lat - 1)
            # Smooth pine/deciduous crown profile
            rad = tree.canopy_radius_m * math.sin(math.pi * (0.12 + 0.80 * frac)) * (1.0 - 0.25 * frac)
            zc = z_c0 + frac * tree.canopy_height_m
            ring = np.stack([tree.x_enu + rad * cca, tree.y_enu + rad * csa, np.full_like(cca, zc)], axis=-1)
            can_v.extend(ring.tolist())
        apex_idx = 1 + n_lat * n_can
        can_v.append([tree.x_enu, tree.y_enu, z_c0 + tree.canopy_height_m + 0.15])
        can_v_arr = np.asarray(can_v, dtype=np.float32)

        can_t = []
        # Bottom cap
        for k in range(n_can):
            kn = (k + 1) % n_can
            can_t.append([0, 1 + kn, 1 + k])
        # Lateral bands
        for band in range(n_lat - 1):
            b0 = 1 + band * n_can
            b1 = 1 + (band + 1) * n_can
            for k in range(n_can):
                kn = (k + 1) % n_can
                can_t.append([b0 + k, b0 + kn, b1 + kn])
                can_t.append([b0 + k, b1 + kn, b1 + k])
        # Top cap
        top_ring = 1 + (n_lat - 1) * n_can
        for k in range(n_can):
            kn = (k + 1) % n_can
            can_t.append([top_ring + k, top_ring + kn, apex_idx])

        can_t_arr = np.asarray(can_t, dtype=np.uint32)
        verts_list.append(can_v_arr)
        tris_list.append(can_t_arr + v_offset)
        v_offset += can_v_arr.shape[0]

    all_verts = np.concatenate(verts_list, axis=0).astype(np.float32)
    all_tris = np.concatenate(tris_list, axis=0).astype(np.uint32)
    stats = {
        "vertex_count": int(all_verts.shape[0]),
        "triangle_count": int(all_tris.shape[0]),
        "max_obstacle_hausdorff_error_m": round(max_trunk_hausdorff_m, 5),
        "max_corridor_terrain_error_m": round(max_terrain_corridor_err_m, 5),
        "coordinate_frame": "ENU_meters",
    }
    return all_verts, all_tris, stats


def append_calibration_board_occlusion_enu(
    vertices_enu: np.ndarray, triangles: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:
    """
    Appends the surveyed physical AprilTag Calibration Board (BackingPlate + TagFace + SurveyPins)
    placed in `populate_isaac_usd_stage` to the static `.glb` occlusion mesh so virtual gates
    behind the physical calibration board at x = 1.60 m are accurately occluded during pad/low-hover
    views without duplicating prims or Z-fighting the textured TagFace in `/World/Arena/StaticTerrainAndTrees`.
    """
    bspec = calibration_board_spec()
    bx, by, bz = [float(v) for v in bspec["board_center_enu_m"]]
    bw = float(bspec["board_width_m"])
    bh = float(bspec["board_height_m"])

    verts_list = [np.asarray(vertices_enu, dtype=np.float32)]
    tris_list = [np.asarray(triangles, dtype=np.uint32)]
    v_off = int(verts_list[0].shape[0])

    # 1. BackingPlate + TagFace bounding box: x in [bx, bx + 0.035], y in [by - (bw+0.06)/2, by + (bw+0.06)/2],
    #    z in [bz - (bh+0.06)/2, bz + (bh+0.06)/2] (plus crisp TagFace front quad at x = bx).
    hy = 0.5 * (bw + 0.06)
    hz = 0.5 * (bh + 0.06)
    x0, x1 = bx, bx + 0.035
    box_v = np.array(
        [
            [x0, by - hy, bz - hz],
            [x0, by + hy, bz - hz],
            [x0, by + hy, bz + hz],
            [x0, by - hy, bz + hz],
            [x1, by - hy, bz - hz],
            [x1, by + hy, bz - hz],
            [x1, by + hy, bz + hz],
            [x1, by - hy, bz + hz],
        ],
        dtype=np.float32,
    )
    box_t = np.array(
        [
            [0, 2, 1], [0, 3, 2],  # West front face (-X)
            [4, 5, 6], [4, 6, 7],  # East back face (+X)
            [0, 1, 5], [0, 5, 4],  # Bottom (-Z)
            [3, 7, 6], [3, 6, 2],  # Top (+Z)
            [0, 4, 7], [0, 7, 3],  # South (-Y)
            [1, 2, 6], [1, 6, 5],  # North (+Y)
        ],
        dtype=np.uint32,
    )
    verts_list.append(box_v)
    tris_list.append(box_t + v_off)
    v_off += int(box_v.shape[0])

    # 2. SurveyPinLeft & SurveyPinRight vertical posts (radius = 0.025 m, z in [0.0, 1.10] m)
    n_pin = 16
    ang = np.linspace(0.0, 2.0 * math.pi, n_pin, endpoint=False)
    ca, sa = np.cos(ang), np.sin(ang)
    r_pin = 0.025
    for pin_xyz in (bspec["pin_left_enu_m"], bspec["pin_right_enu_m"]):
        px, py = float(pin_xyz[0]), float(pin_xyz[1])
        ring_b = np.stack([px + r_pin * ca, py + r_pin * sa, np.zeros_like(ca)], axis=-1)
        ring_t = np.stack([px + r_pin * ca, py + r_pin * sa, np.full_like(ca, 1.10)], axis=-1)
        top_c = np.array([[px, py, 1.10]], dtype=np.float64)
        pv = np.concatenate([ring_b, ring_t, top_c], axis=0).astype(np.float32)
        pt = []
        top_idx = 2 * n_pin
        for k in range(n_pin):
            kn = (k + 1) % n_pin
            pt.append([k, kn, n_pin + kn])
            pt.append([k, n_pin + kn, n_pin + k])
            pt.append([n_pin + k, n_pin + kn, top_idx])
        pt_arr = np.asarray(pt, dtype=np.uint32)
        verts_list.append(pv)
        tris_list.append(pt_arr + v_off)
        v_off += int(pv.shape[0])

    return np.concatenate(verts_list, axis=0), np.concatenate(tris_list, axis=0)


def export_binary_glb_enu(
    output_glb: Path,
    vertices_enu: np.ndarray,
    triangles: np.ndarray,
    include_calibration_board: bool = True,
) -> Dict[str, object]:
    """
    Writes a standards-compliant binary glTF 2.0 (.glb) file with zero external dependencies.
    Stores `asset.extras.coordinate_frame = "ENU_meters"` so `StaticMeshOcclusionProvider` ingests
    canonical local ENU coordinates directly without axis ambiguity.
    """
    if include_calibration_board:
        vertices_enu, triangles = append_calibration_board_occlusion_enu(vertices_enu, triangles)
    v_f32 = np.ascontiguousarray(vertices_enu, dtype="<f4")
    idx_u32 = np.ascontiguousarray(triangles.reshape(-1), dtype="<u4")

    v_bytes = v_f32.tobytes()
    idx_bytes = idx_u32.tobytes()
    bin_blob = v_bytes + idx_bytes
    while len(bin_blob) % 4 != 0:
        bin_blob += b"\x00"

    vmin = v_f32.min(axis=0).tolist()
    vmax = v_f32.max(axis=0).tolist()

    gltf_dict = {
        "asset": {
            "version": "2.0",
            "generator": "ar_fpv_outdoor_arena_builder",
            "extras": {"coordinate_frame": "ENU_meters"},
        },
        "scene": 0,
        "scenes": [{"name": "OutdoorArenaStaticOcclusion", "nodes": [0]}],
        "nodes": [{"name": "ArenaStaticTerrainAndTrees", "mesh": 0}],
        "meshes": [
            {
                "name": "AdaptiveOcclusionMeshENU",
                "primitives": [{"attributes": {"POSITION": 0}, "indices": 1, "mode": 4}],
            }
        ],
        "buffers": [{"byteLength": len(bin_blob)}],
        "bufferViews": [
            {"buffer": 0, "byteOffset": 0, "byteLength": len(v_bytes), "target": 34962},
            {"buffer": 0, "byteOffset": len(v_bytes), "byteLength": len(idx_bytes), "target": 34963},
        ],
        "accessors": [
            {
                "bufferView": 0,
                "byteOffset": 0,
                "componentType": 5126,  # FLOAT
                "count": int(v_f32.shape[0]),
                "type": "VEC3",
                "min": [float(x) for x in vmin],
                "max": [float(x) for x in vmax],
            },
            {
                "bufferView": 1,
                "byteOffset": 0,
                "componentType": 5125,  # UNSIGNED_INT
                "count": int(idx_u32.shape[0]),
                "type": "SCALAR",
            },
        ],
    }

    json_bytes = json.dumps(gltf_dict, separators=(",", ":")).encode("utf-8")
    while len(json_bytes) % 4 != 0:
        json_bytes += b" "

    total_length = 12 + 8 + len(json_bytes) + 8 + len(bin_blob)
    header = struct.pack("<III", 0x46546C67, 2, total_length)  # 'glTF' v2
    json_chunk_hdr = struct.pack("<II", len(json_bytes), 0x4E4F534A)  # 'JSON'
    bin_chunk_hdr = struct.pack("<II", len(bin_blob), 0x004E4942)  # 'BIN\0'

    output_glb.parent.mkdir(parents=True, exist_ok=True)
    with open(output_glb, "wb") as f:
        f.write(header)
        f.write(json_chunk_hdr)
        f.write(json_bytes)
        f.write(bin_chunk_hdr)
        f.write(bin_blob)

    return {"glb_path": str(output_glb), "byte_size": total_length}


def populate_isaac_usd_stage(stage, board_png_path: Path, arena_verts: np.ndarray, arena_tris: np.ndarray) -> None:
    """
    Populates an active Isaac Sim 6.0.1 OpenUSD stage with:
    - Canonical ENU stage axes (Z-up, 1.0 m per unit)
    - Outdoor sunlight + sky dome
    - Terrain + Trees static meshes with vertex/material shading & collision
    - Takeoff Launch Mat at (0, 0, 0) ENU
    - Ground-surveyed vertical AprilTag Calibration Board with textured `tag36h11` 2x2 grid & RTK pins
    """
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.Xform.Define(stage, "/World/Arena")

    # 1. Outdoor daylight (Distant sun + ambient sky dome)
    sun = UsdLux.DistantLight.Define(stage, "/World/Arena/SunLight")
    sun.CreateIntensityAttr(2200.0)
    sun.CreateColorAttr(Gf.Vec3f(1.0, 0.98, 0.94))
    sun_xf = UsdGeom.Xformable(sun.GetPrim())
    sun_xf.ClearXformOpOrder()
    sun_xf.AddRotateXYZOp().Set(Gf.Vec3f(-48.0, 28.0, -35.0))

    dome = UsdLux.DomeLight.Define(stage, "/World/Arena/SkyDome")
    dome.CreateIntensityAttr(650.0)
    dome.CreateColorAttr(Gf.Vec3f(0.72, 0.84, 0.98))

    # 2. Static Terrain + Trees Mesh (colored by height/object for realistic outdoor NVENC texture)
    terrain_mesh = UsdGeom.Mesh.Define(stage, "/World/Arena/StaticTerrainAndTrees")
    pts_gf = [Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in arena_verts]
    terrain_mesh.CreatePointsAttr(pts_gf)
    terrain_mesh.CreateFaceVertexCountsAttr([3] * int(arena_tris.shape[0]))
    terrain_mesh.CreateFaceVertexIndicesAttr(arena_tris.reshape(-1).astype(int).tolist())

    # Assign naturalistic meadow/bark/canopy displayColor per vertex so RTX Real-Time shades cleanly
    colors = []
    for p in arena_verts:
        z_ground = float(terrain_height_enu(float(p[0]), float(p[1])))
        dz = float(p[2]) - z_ground
        if dz < 0.12:
            # Meadow grass variation
            g = 0.36 + 0.08 * math.sin(0.35 * float(p[0])) * math.cos(0.35 * float(p[1]))
            colors.append(Gf.Vec3f(0.20, float(g), 0.15))
        elif dz < 3.6:
            # Tree trunk bark
            colors.append(Gf.Vec3f(0.34, 0.23, 0.14))
        else:
            # Tree canopy foliage
            colors.append(Gf.Vec3f(0.14, 0.32, 0.13))
    pv_api = UsdGeom.PrimvarsAPI(terrain_mesh)
    color_pv = pv_api.CreatePrimvar("displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.vertex)
    color_pv.Set(colors)
    UsdPhysics.CollisionAPI.Apply(terrain_mesh.GetPrim())

    # 3. Takeoff Launch Mat at local ENU (0, 0, 0)
    mat = UsdGeom.Cube.Define(stage, "/World/Arena/LaunchMat")
    mat.CreateSizeAttr(1.0)
    mat_xf = UsdGeom.Xformable(mat.GetPrim())
    mat_xf.ClearXformOpOrder()
    mat_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.004))
    mat_xf.AddScaleOp().Set(Gf.Vec3f(1.10, 1.10, 0.008))
    UsdGeom.PrimvarsAPI(mat).CreatePrimvar(
        "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
    ).Set([Gf.Vec3f(0.18, 0.22, 0.28)])
    UsdPhysics.CollisionAPI.Apply(mat.GetPrim())

    # 4. Ground-Surveyed True-ENU Vertical AprilTag Calibration Board
    bspec = calibration_board_spec()
    bx, by, bz = [float(v) for v in bspec["board_center_enu_m"]]
    bw = float(bspec["board_width_m"])
    bh = float(bspec["board_height_m"])

    UsdGeom.Xform.Define(stage, "/World/Arena/CalibrationBoard")

    # Backing plate slightly behind x = bx (at bx + 0.015 m) so front face at x = bx has zero Z-fighting
    backing = UsdGeom.Cube.Define(stage, "/World/Arena/CalibrationBoard/BackingPlate")
    backing.CreateSizeAttr(1.0)
    b_xf = UsdGeom.Xformable(backing.GetPrim())
    b_xf.ClearXformOpOrder()
    b_xf.AddTranslateOp().Set(Gf.Vec3d(bx + 0.02, by, bz))
    b_xf.AddScaleOp().Set(Gf.Vec3f(0.03, bw + 0.06, bh + 0.06))
    UsdGeom.PrimvarsAPI(backing).CreatePrimvar(
        "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
    ).Set([Gf.Vec3f(0.15, 0.15, 0.16)])

    # Two surveyed RTK reference posts at pin_left_enu (+0.90 Y) and pin_right_enu (-0.90 Y)
    for pin_name, pin_xyz in [("SurveyPinLeft", bspec["pin_left_enu_m"]), ("SurveyPinRight", bspec["pin_right_enu_m"])]:
        post = UsdGeom.Cylinder.Define(stage, f"/World/Arena/CalibrationBoard/{pin_name}")
        post.CreateRadiusAttr(0.025)
        post.CreateHeightAttr(1.10)
        p_xf = UsdGeom.Xformable(post.GetPrim())
        p_xf.ClearXformOpOrder()
        p_xf.AddTranslateOp().Set(Gf.Vec3d(float(pin_xyz[0]), float(pin_xyz[1]), 0.55))
        UsdGeom.PrimvarsAPI(post).CreatePrimvar(
            "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
        ).Set([Gf.Vec3f(0.92, 0.75, 0.12)])

    # Front AprilTag quad in exact board frame:
    #   p_enu = board_center + x_b * (0, -1, 0) + y_b * (0, 0, -1)
    #   Normal facing West (-X_ENU) toward Launch Pad (0, 0, 0):
    #     c0: top-left     (x_b = -bw/2, y_b = -bh/2) -> (bx, +bw/2, bz + bh/2), uv = (0, 1)
    #     c1: bottom-left  (x_b = -bw/2, y_b = +bh/2) -> (bx, +bw/2, bz - bh/2), uv = (0, 0)
    #     c2: bottom-right (x_b = +bw/2, y_b = +bh/2) -> (bx, -bw/2, bz - bh/2), uv = (1, 0)
    #     c3: top-right    (x_b = +bw/2, y_b = -bh/2) -> (bx, -bw/2, bz + bh/2), uv = (1, 1)
    #   Note: PIL PNG row 0 is top of image (y_b = -bh/2), which in USD UsdUVTexture corresponds to V = 1.0!
    tag_quad = UsdGeom.Mesh.Define(stage, "/World/Arena/CalibrationBoard/TagFace")
    tag_quad.CreatePointsAttr(
        [
            Gf.Vec3f(bx, by + 0.5 * bw, bz + 0.5 * bh),
            Gf.Vec3f(bx, by + 0.5 * bw, bz - 0.5 * bh),
            Gf.Vec3f(bx, by - 0.5 * bw, bz - 0.5 * bh),
            Gf.Vec3f(bx, by - 0.5 * bw, bz + 0.5 * bh),
        ]
    )
    tag_quad.CreateFaceVertexCountsAttr([4])
    tag_quad.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    tag_quad.CreateNormalsAttr([Gf.Vec3f(-1.0, 0.0, 0.0)] * 4)
    tag_quad.SetNormalsInterpolation(UsdGeom.Tokens.vertex)

    st_pv = UsdGeom.PrimvarsAPI(tag_quad).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying
    )
    st_pv.Set([Gf.Vec2f(0.0, 1.0), Gf.Vec2f(0.0, 0.0), Gf.Vec2f(1.0, 0.0), Gf.Vec2f(1.0, 1.0)])

    # UsdPreviewSurface material bound to the PNG AprilTag board texture
    mat_path = Sdf.Path("/World/Arena/CalibrationBoard/TagMaterial")
    usd_mat = UsdShade.Material.Define(stage, mat_path)
    pbr = UsdShade.Shader.Define(stage, mat_path.AppendPath("PBRShader"))
    pbr.CreateIdAttr("UsdPreviewSurface")
    pbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.85)
    pbr.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    usd_mat.CreateSurfaceOutput().ConnectToSource(pbr.ConnectableAPI(), "surface")

    st_reader = UsdShade.Shader.Define(stage, mat_path.AppendPath("StReader"))
    st_reader.CreateIdAttr("UsdPrimvarReader_float2")
    st_reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")

    tex_sampler = UsdShade.Shader.Define(stage, mat_path.AppendPath("DiffuseTexture"))
    tex_sampler.CreateIdAttr("UsdUVTexture")
    tex_sampler.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(board_png_path.resolve())))
    tex_sampler.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_reader.ConnectableAPI(), "result")
    tex_sampler.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
    tex_sampler.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
    pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex_sampler.ConnectableAPI(), "rgb")

    UsdShade.MaterialBindingAPI.Apply(tag_quad.GetPrim()).Bind(usd_mat)


def configure_fpv_fisheye_camera(camera_obj, intr: Dict[str, object], enable_depth_gt: bool = True) -> None:
    """
    Configures an `isaacsim.sensors.camera.Camera` instance in RTX - Real-Time mode to match
    `ar_fpv::KannalaBrandtIntrinsics` (`kb4` equidistant fisheye, 1280x720 @ 120 Hz).
    """
    w = int(intr["width"])
    h = int(intr["height"])
    camera_obj.initialize()
    camera_obj.set_resolution((w, h), maintain_square_pixels=True)
    camera_obj.set_clipping_range(0.08, 160.0)
    # Prevent Isaac Sim 6.0.1 `camera.py:642` (`self._elapsed_time >= 1.0/120.0`) from skipping
    # ~21% of 120 Hz rgba + distance_to_camera frames due to IEEE-754 1-ULP subtraction jitter!
    camera_obj._frequency = -1
    camera_obj.set_opencv_fisheye_properties(
        cx=float(intr["cx"]),
        cy=float(intr["cy"]),
        fx=float(intr["fx"]),
        fy=float(intr["fy"]),
        fisheye=[float(v) for v in intr["k"]],
    )
    if enable_depth_gt:
        camera_obj.add_distance_to_image_plane_to_frame()
        try:
            camera_obj.add_distance_to_camera_to_frame()
        except Exception:
            pass


def compute_usd_camera_pose_from_enu_rdf(p_enu_m: Sequence[float], R_enu_rdf: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """
    Converts canonical camera pose (p_enu_m, R_enu_rdf where cam is RDF: +X Right, +Y Down, +Z Fwd)
    to `isaacsim.sensors.camera.Camera.set_world_pose(..., camera_axes="usd")` orientation!
    In USD camera axes (+X Right, +Y Up, -Z Forward):
      R_rdf_usd = diag(1, -1, -1), so R_enu_usd = R_enu_rdf @ diag(1, -1, -1).
    Returns (position_xyz, quat_wxyz) as expected by Isaac Sim's `set_world_pose(..., camera_axes="usd")`.
    """
    from scipy.spatial.transform import Rotation

    R_rdf_usd = np.diag([1.0, -1.0, -1.0])
    R_enu_usd = np.asarray(R_enu_rdf, dtype=np.float64) @ R_rdf_usd
    quat_xyzw = Rotation.from_matrix(R_enu_usd).as_quat()
    quat_wxyz = np.array([quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]], dtype=np.float64)
    return np.asarray(p_enu_m, dtype=np.float64), quat_wxyz


def export_all_artifacts(out_dir: Path, build_usd_in_isaac: bool = False, headless: bool = True) -> Dict[str, object]:
    out_dir.mkdir(parents=True, exist_ok=True)
    board_png = out_dir / "calibration_board_tag36h11.png"
    glb_path = out_dir / "outdoor_arena_occlusion.glb"
    manifest_path = out_dir / "arena_manifest.json"
    usd_path = out_dir / "outdoor_arena.usda"
    pad_preview_png = out_dir / "pad_fisheye_verification.png"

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
        "trees": [tree.__dict__ for tree in ARENA_TREES],
        "virtual_race_gates": list(VIRTUAL_RACE_GATES),
    }

    if build_usd_in_isaac:
        os.environ.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")
        from isaacsim import SimulationApp

        sim_app = SimulationApp(
            {
                "headless": headless,
                "renderer": "RaytracedLighting",  # Mandatory RTX - Real-Time VRAM guardrail
                "anti_aliasing": 3,
                "width": int(intr["width"]),
                "height": int(intr["height"]),
            }
        )
        try:
            import omni.timeline
            import omni.usd
            from isaacsim.sensors.camera.camera import Camera
            from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface
            from scipy.spatial.transform import Rotation

            pg = PegasusInterface()
            pg.initialize_world()

            stage = omni.usd.get_context().get_stage()
            populate_isaac_usd_stage(stage, board_png, verts_enu, tris)

            # Spawn verification fisheye camera on Launch Pad at (0, 0, 0.14) with +28 deg FPV uptilt
            cam = Camera(
                prim_path="/World/PadVerifyFisheyeCam",
                frequency=120,
                resolution=(int(intr["width"]), int(intr["height"])),
            )
            configure_fpv_fisheye_camera(cam, intr, enable_depth_gt=True)

            # Base RDF camera facing East (+X_ENU): +Z_cam = +X_ENU, +X_cam = -Y_ENU, +Y_cam = -Z_ENU
            R_enu_rdf_east = np.array(
                [
                    [0.0, 0.0, 1.0],
                    [-1.0, 0.0, 0.0],
                    [0.0, -1.0, 0.0],
                ],
                dtype=np.float64,
            )
            # Pitch up by +28.0 deg: in RDF (+X right, +Y down, +Z forward), pitching nose UP rotates +Z toward -Y (+Rx(+28 deg))!
            uptilt_rad = math.radians(28.0)
            R_uptilt_rdf = Rotation.from_rotvec(np.array([+uptilt_rad, 0.0, 0.0])).as_matrix()
            R_enu_cam_pad = R_enu_rdf_east @ R_uptilt_rdf

            pos_enu, quat_wxyz = compute_usd_camera_pose_from_enu_rdf([0.0, 0.0, 0.14], R_enu_cam_pad)
            cam.set_world_pose(pos_enu, quat_wxyz, camera_axes="usd")

            stage.GetRootLayer().Export(str(usd_path))

            timeline = omni.timeline.get_timeline_interface()
            timeline.play()
            for _ in range(24):
                sim_app.update()

            rgba = cam.get_rgba()
            if rgba is not None and rgba.size > 0:
                rgb_u8 = np.asarray(rgba[:, :, :3], dtype=np.uint8)
                Image.fromarray(rgb_u8, mode="RGB").save(pad_preview_png)
                manifest["usd_stage_path"] = str(usd_path)
                manifest["pad_fisheye_preview_png"] = str(pad_preview_png)
                manifest["pad_verify_camera_pose_enu_rdf"] = {
                    "position_enu_m": pos_enu.tolist(),
                    "R_enu_rdf": R_enu_cam_pad.tolist(),
                }

            timeline.stop()
            with open(manifest_path, "w", encoding="utf-8") as f:
                json.dump(manifest, f, indent=2)
        finally:
            with open(manifest_path, "w", encoding="utf-8") as f:
                json.dump(manifest, f, indent=2)
            sim_app.close()
    else:
        with open(manifest_path, "w", encoding="utf-8") as f:
            json.dump(manifest, f, indent=2)
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Build AR FPV Milestone 3 Outdoor USD Arena & .glb Occlusion Mesh")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path(__file__).resolve().parent / "generated",
        help="Output directory for generated .glb, AprilTag PNG, USD stage, and arena_manifest.json",
    )
    parser.add_argument(
        "--isaac-usd",
        action="store_true",
        help="Launch Isaac Sim 6.0.1 + Pegasus 6.0 in RTX - Real-Time mode to export .usda & verify fisheye pad view",
    )
    parser.add_argument("--gui", action="store_true", help="Run Isaac Sim with GUI window instead of headless")
    args = parser.parse_args()

    manifest = export_all_artifacts(args.out_dir, build_usd_in_isaac=args.isaac_usd, headless=not args.gui)
    stats = manifest["occlusion_mesh_stats"]
    print(
        f"[ar_fpv] Outdoor Arena exported to {args.out_dir}:\n"
        f"  - Static Occlusion GLB : {manifest['occlusion_mesh_glb']} "
        f"({stats['triangle_count']} tris, max obstacle Hausdorff={stats['max_obstacle_hausdorff_error_m']*100:.2f} cm <= 3.0 cm)\n"
        f"  - AprilTag Board PNG   : {manifest['calibration_board_texture_png']}\n"
        f"  - Virtual Race Gates   : {len(manifest['virtual_race_gates'])} gates in canonical ENU"
    )
    if "pad_fisheye_preview_png" in manifest:
        print(f"  - Isaac RTX Fisheye    : {manifest['pad_fisheye_preview_png']} (USD: {manifest['usd_stage_path']})")


if __name__ == "__main__":
    main()
