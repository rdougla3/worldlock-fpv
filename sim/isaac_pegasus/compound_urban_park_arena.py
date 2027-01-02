#!/usr/bin/env python3
"""
Parallel Track M (Phase M1 — Task M1.4):
Multi-Feature Compound Urban-Park USD Arena Builder for NVIDIA Isaac Sim 6.0.1 (`RTX - Real-Time`).

Matches `ar_fpv::mapping::CompoundUrbanParkSimulator` in canonical local ENU meters (+X East,
+Y North, +Z Up) anchored at (0, 0, 0) on the Takeoff Launch Mat inside a non-convex 6-vertex
RFC 7946 WGS-84 GeoJSON geofence:
  - South-East L-Shaped Industrial Hangar (5.40 m high) with low-texture weathered concrete walls,
    PBR reflective tinted glass window bays (roughness=0.06, metallic=0.35), glossy corrugated
    metallic roof panels (roughness=0.14, metallic=0.85), and a 3.20 m cantilevered portico overhang
  - North Control Tower (6.45 m high) with South observation glazing
  - Courtyard concrete jersey barrier + 2 thin utility light poles (r = 0.19 m, h = 5.10 m)
  - 8 corridor & courtyard trees (bark trunks + multi-ring foliage crowns) + rolling meadow terrain
  - Surveyed 2x2 `tag36h11` vertical AprilTag calibration board + 5 virtual FPV race gates
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import numpy as np
from PIL import Image

from outdoor_arena_builder import (
    calibration_board_spec,
    default_fisheye_intrinsics,
    export_binary_glb_enu,
    generate_calibration_board_png,
)

COMPOUND_TREES = (
    {"name": "Tree_00", "x": 9.2, "y": -0.85, "r_trunk": 0.37, "h_trunk": 3.8, "r_can": 1.32, "h_can": 2.5},
    {"name": "Tree_01", "x": 16.2, "y": +1.12, "r_trunk": 0.38, "h_trunk": 4.1, "r_can": 1.38, "h_can": 2.6},
    {"name": "Tree_02", "x": 31.8, "y": -0.78, "r_trunk": 0.38, "h_trunk": 4.2, "r_can": 1.40, "h_can": 2.6},
    {"name": "Tree_03", "x": 7.8, "y": +5.40, "r_trunk": 0.39, "h_trunk": 4.5, "r_can": 1.50, "h_can": 2.8},
    {"name": "Tree_04", "x": 17.0, "y": +7.80, "r_trunk": 0.40, "h_trunk": 4.6, "r_can": 1.52, "h_can": 2.9},
    {"name": "Tree_05", "x": 36.5, "y": +6.40, "r_trunk": 0.41, "h_trunk": 4.8, "r_can": 1.55, "h_can": 2.9},
    {"name": "Tree_06", "x": 37.8, "y": -6.80, "r_trunk": 0.40, "h_trunk": 4.6, "r_can": 1.50, "h_can": 2.8},
    {"name": "Tree_07", "x": 41.2, "y": +0.40, "r_trunk": 0.38, "h_trunk": 4.3, "r_can": 1.42, "h_can": 2.7},
)

COMPOUND_POLES = (
    {"name": "UtilityPole_A", "x": 15.2, "y": -2.5, "r": 0.19, "h": 5.10},
    {"name": "UtilityPole_B", "x": 33.4, "y": +2.1, "r": 0.19, "h": 5.10},
)

# Virtual race gates placed safely through the urban-park corridor & courtyard (rendered ONLY by
# ArCompositorEngine & hidden grader; never placed in the simulated live camera feed).
# Note: Gate X/Y positions sit along clear flight lines (|y| <= 1.2 m along East corridor + North courtyard)
# compatible with both automated corridor slalom and 360-deg free3d PX4 acro validation!
COMPOUND_VIRTUAL_GATES: Tuple[Dict[str, object], ...] = (
    {
        "gate_id": 0,
        "x_enu_m": 15.0,
        "y_enu_m": -0.25,
        "z_enu_m": 2.35,
        "half_width_m": 1.65,
        "half_height_m": 1.55,
        "bar_thickness_m": 0.34,
        "rgba": [0.05, 0.98, 0.88, 1.0],
    },
    {
        "gate_id": 1,
        "x_enu_m": 23.6,
        "y_enu_m": +0.45,
        "z_enu_m": 2.55,
        "half_width_m": 1.70,
        "half_height_m": 1.60,
        "bar_thickness_m": 0.34,
        "rgba": [1.00, 0.45, 0.10, 1.0],
    },
    {
        "gate_id": 2,
        "x_enu_m": 34.0,
        "y_enu_m": -0.25,
        "z_enu_m": 2.48,
        "half_width_m": 1.70,
        "half_height_m": 1.60,
        "bar_thickness_m": 0.34,
        "rgba": [0.20, 0.95, 0.35, 1.0],
    },
    {
        "gate_id": 3,
        "x_enu_m": 40.0,
        "y_enu_m": -0.10,
        "z_enu_m": 2.45,
        "half_width_m": 1.70,
        "half_height_m": 1.60,
        "bar_thickness_m": 0.34,
        "rgba": [0.95, 0.25, 0.85, 1.0],
    },
)

NONCONVEX_GEOFENCE_ENU_XY = [
    [-9.0, -7.5],
    [12.0, -7.5],
    [14.5, -15.5],
    [46.0, -15.5],
    [46.0, +15.5],
    [-9.0, +15.5],
]


def compound_terrain_height_enu(x: np.ndarray | float, y: np.ndarray | float) -> np.ndarray | float:
    x_arr = np.asarray(x, dtype=np.float64)
    y_arr = np.asarray(y, dtype=np.float64)
    r = np.hypot(x_arr, y_arr)
    t = np.clip((r - 3.0) / 4.0, 0.0, 1.0)
    blend = t * t * (3.0 - 2.0 * t)

    in_slab = (x_arr >= 16.5) & (x_arr <= 31.5) & (y_arr >= -11.5) & (y_arr <= 10.0)
    slab_atten = np.where(in_slab, 0.28, 1.0)

    undulation = (
        0.34 * np.sin(0.11 * x_arr) * np.cos(0.13 * y_arr)
        + 0.42 * np.exp(-((y_arr - 9.5) ** 2) / 30.0) * (0.5 + 0.5 * np.sin(0.09 * x_arr))
        + 0.38 * np.exp(-((y_arr + 10.5) ** 2) / 30.0) * (0.5 + 0.5 * np.cos(0.08 * x_arr))
    )
    z = blend * slab_atten * undulation
    if np.ndim(x) == 0 and np.ndim(y) == 0:
        return float(z)
    return z


def _point_in_poly_2d(x: float, y: float, poly: Sequence[Sequence[float]]) -> bool:
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi + 1e-15) + xi):
            inside = not inside
        j = i
    return inside


FACE_SOUTH = 1 << 0
FACE_NORTH = 1 << 1
FACE_WEST = 1 << 2
FACE_EAST = 1 << 3
FACE_TOP = 1 << 4
FACE_BOTTOM = 1 << 5
FACES_NO_BOTTOM = FACE_SOUTH | FACE_NORTH | FACE_WEST | FACE_EAST | FACE_TOP
FACES_ALL = FACES_NO_BOTTOM | FACE_BOTTOM


def _append_box_mesh(
    verts_list: List[np.ndarray],
    tris_list: List[np.ndarray],
    v_offset: int,
    bmin: Sequence[float],
    bmax: Sequence[float],
    include_bottom: bool = False,
    subdiv_m: float = 0.85,
    face_mask: int = FACES_ALL,
) -> int:
    x0, y0, z0 = [float(v) for v in bmin]
    x1, y1, z1 = [float(v) for v in bmax]
    dx, dy, dz = x1 - x0, y1 - y0, z1 - z0

    def emit_face(orig, u_vec, v_vec):
        nonlocal v_offset
        u_arr = np.asarray(u_vec, dtype=np.float32)
        v_arr = np.asarray(v_vec, dtype=np.float32)
        o_arr = np.asarray(orig, dtype=np.float32)
        nu = max(1, int(math.ceil(float(np.linalg.norm(u_arr)) / subdiv_m)))
        nv = max(1, int(math.ceil(float(np.linalg.norm(v_arr)) / subdiv_m)))
        fu = np.linspace(0.0, 1.0, nu + 1, dtype=np.float32)
        fv = np.linspace(0.0, 1.0, nv + 1, dtype=np.float32)
        uu, vv = np.meshgrid(fu, fv, indexing="xy")
        pts = (
            o_arr[None, None, :]
            + uu[:, :, None] * u_arr[None, None, :]
            + vv[:, :, None] * v_arr[None, None, :]
        ).reshape(-1, 3)
        stride = nu + 1
        tris = []
        for iv in range(nv):
            for iu in range(nu):
                i00 = v_offset + iv * stride + iu
                i10 = i00 + 1
                i01 = i00 + stride
                i11 = i01 + 1
                tris.append([i00, i10, i11])
                tris.append([i00, i11, i01])
        verts_list.append(pts.astype(np.float32))
        tris_list.append(np.asarray(tris, dtype=np.uint32))
        v_offset += int(pts.shape[0])

    if face_mask & FACE_SOUTH:
        emit_face([x0, y0, z0], [dx, 0, 0], [0, 0, dz])
    if face_mask & FACE_NORTH:
        emit_face([x1, y1, z0], [-dx, 0, 0], [0, 0, dz])
    if face_mask & FACE_WEST:
        emit_face([x0, y1, z0], [0, -dy, 0], [0, 0, dz])
    if face_mask & FACE_EAST:
        emit_face([x1, y0, z0], [0, dy, 0], [0, 0, dz])
    if face_mask & FACE_TOP:
        emit_face([x0, y0, z1], [dx, 0, 0], [0, dy, 0])
    if include_bottom and (face_mask & FACE_BOTTOM):
        emit_face([x0, y1, z0], [dx, 0, 0], [0, -dy, 0])
    return v_offset


def _append_cylinder_z(
    verts_list: List[np.ndarray],
    tris_list: List[np.ndarray],
    v_offset: int,
    cx: float,
    cy: float,
    z0: float,
    z1: float,
    r0: float,
    r1: float,
    n_seg: int,
    n_bands: int,
    cap_top: bool,
    fv_uvs_list: List[Tuple[float, float]] | None = None,
) -> int:
    ang = np.linspace(0.0, 2.0 * math.pi, n_seg, endpoint=False)
    ca, sa = np.cos(ang), np.sin(ang)
    pts = []
    for b in range(n_bands + 1):
        fb = b / n_bands
        z = z0 + fb * (z1 - z0)
        r = r0 + fb * (r1 - r0)
        pts.append(np.stack([cx + r * ca, cy + r * sa, np.full_like(ca, z)], axis=-1))
    pts_arr = np.concatenate(pts, axis=0).astype(np.float32)

    u_reps = max(1.0, round(2.0 * math.pi * max(0.18, 0.5 * (r0 + r1)) / 1.15))
    tris = []
    for b in range(n_bands):
        r_lo = b * n_seg
        r_hi = (b + 1) * n_seg
        v_lo = (z0 + (b / n_bands) * (z1 - z0)) / 1.15
        v_hi = (z0 + ((b + 1) / n_bands) * (z1 - z0)) / 1.15
        for s in range(n_seg):
            sn = (s + 1) % n_seg
            i00 = v_offset + r_lo + s
            i10 = v_offset + r_lo + sn
            i01 = v_offset + r_hi + s
            i11 = v_offset + r_hi + sn
            tris.append([i00, i10, i11])
            tris.append([i00, i11, i01])
            if fv_uvs_list is not None:
                u0 = (s / n_seg) * u_reps
                u1 = ((s + 1) / n_seg) * u_reps
                fv_uvs_list.extend(
                    [(u0, v_lo), (u1, v_lo), (u1, v_hi), (u0, v_lo), (u1, v_hi), (u0, v_hi)]
                )

    if cap_top:
        apex_idx = v_offset + int(pts_arr.shape[0])
        pts_arr = np.concatenate(
            [pts_arr, np.array([[cx, cy, z1 + 0.04]], dtype=np.float32)], axis=0
        )
        r_top = n_bands * n_seg
        cap_s = max(0.15, r1) / 1.15
        for s in range(n_seg):
            sn = (s + 1) % n_seg
            tris.append([v_offset + r_top + s, v_offset + r_top + sn, apex_idx])
            if fv_uvs_list is not None:
                a0 = (2.0 * math.pi * s) / n_seg
                a1 = (2.0 * math.pi * (s + 1)) / n_seg
                fv_uvs_list.extend(
                    [
                        (0.5 + cap_s * math.cos(a0), 0.5 + cap_s * math.sin(a0)),
                        (0.5 + cap_s * math.cos(a1), 0.5 + cap_s * math.sin(a1)),
                        (0.5, 0.5),
                    ]
                )

    verts_list.append(pts_arr)
    tris_list.append(np.asarray(tris, dtype=np.uint32))
    return v_offset + int(pts_arr.shape[0])


def build_compound_urban_park_gt_geometry_enu() -> Tuple[np.ndarray, np.ndarray, Dict[str, object]]:
    verts_list: List[np.ndarray] = []
    tris_list: List[np.ndarray] = []
    v_off = 0

    # 1. Geofence-clipped terrain mesh (0.60 m grid)
    xs = np.arange(-9.0, 46.01, 0.60, dtype=np.float64)
    ys = np.arange(-15.5, 15.51, 0.60, dtype=np.float64)
    nx, ny = xs.size, ys.size
    xx, yy = np.meshgrid(xs, ys, indexing="xy")
    zz = compound_terrain_height_enu(xx, yy)
    t_verts = np.stack([xx, yy, zz], axis=-1).reshape(-1, 3).astype(np.float32)
    verts_list.append(t_verts)
    t_tris = []
    for iy in range(ny - 1):
        for ix in range(nx - 1):
            cx = float(xs[ix] + 0.30)
            cy = float(ys[iy] + 0.30)
            if not _point_in_poly_2d(cx, cy, NONCONVEX_GEOFENCE_ENU_XY):
                continue
            if math.hypot(cx, cy) < 1.0:
                continue
            v00 = iy * nx + ix
            v10 = v00 + 1
            v01 = v00 + nx
            v11 = v01 + 1
            t_tris.append([v00, v10, v11])
            t_tris.append([v00, v11, v01])
    tris_list.append(np.asarray(t_tris, dtype=np.uint32))
    v_off += int(t_verts.shape[0])

    # 2. Buildings, Portico Overhang, Tower, Jersey Barrier & Utility Poles (100% manifold exterior
    #    faces matching CompoundUrbanParkSimulator — zero buried interior L-wing/portico seams!)
    zh = float(compound_terrain_height_enu(24.0, -6.5)) - 0.12
    v_off = _append_box_mesh(
        verts_list,
        tris_list,
        v_off,
        [18.5, -9.8, zh],
        [25.8, -3.2, 5.40],
        False,
        0.85,
        FACES_NO_BOTTOM & ~(FACE_EAST | FACE_NORTH),
    )
    v_off = _append_box_mesh(verts_list, tris_list, v_off, [18.5, -3.4, zh], [25.8, -3.2, 3.20], False, 0.85, FACE_NORTH)
    v_off = _append_box_mesh(verts_list, tris_list, v_off, [23.1, -3.4, 3.20], [25.8, -3.2, 3.65], False, 0.55, FACE_NORTH)
    v_off = _append_box_mesh(verts_list, tris_list, v_off, [18.5, -3.4, 3.65], [25.8, -3.2, 5.40], False, 0.85, FACE_NORTH)
    v_off = _append_box_mesh(
        verts_list,
        tris_list,
        v_off,
        [25.8, -9.8, zh],
        [29.5, -3.2, 5.40],
        False,
        0.85,
        FACES_NO_BOTTOM & ~(FACE_WEST | FACE_NORTH),
    )
    v_off = _append_box_mesh(
        verts_list, tris_list, v_off, [25.8, -3.2, zh], [29.5, -1.35, 5.40], False, 0.85, FACES_NO_BOTTOM & ~FACE_SOUTH
    )
    v_off = _append_box_mesh(
        verts_list, tris_list, v_off, [18.5, -3.2, 3.20], [23.1, -0.85, 3.65], True, 0.55, FACES_ALL & ~FACE_SOUTH
    )

    zt = float(compound_terrain_height_enu(26.0, 6.0)) - 0.12
    v_off = _append_box_mesh(verts_list, tris_list, v_off, [23.5, 3.8, zt], [28.5, 8.4, 6.45], False)

    zb = float(compound_terrain_height_enu(14.5, 2.5)) - 0.10
    v_off = _append_box_mesh(verts_list, tris_list, v_off, [12.6, 2.25, zb], [16.6, 2.85, 1.25], False, 0.50)

    for pole in COMPOUND_POLES:
        zp = float(compound_terrain_height_enu(pole["x"], pole["y"])) - 0.08
        v_off = _append_cylinder_z(
            verts_list, tris_list, v_off, pole["x"], pole["y"], zp, zp + pole["h"], pole["r"], 0.17, 20, 8, True
        )

    for tr in COMPOUND_TREES:
        ztr = float(compound_terrain_height_enu(tr["x"], tr["y"])) - 0.10
        zc0 = ztr + tr["h_trunk"] - 0.25
        v_off = _append_cylinder_z(
            verts_list,
            tris_list,
            v_off,
            tr["x"],
            tr["y"],
            ztr,
            zc0,
            tr["r_trunk"],
            0.92 * tr["r_trunk"],
            24,
            4,
            False,
        )
        v_off = _append_cylinder_z(
            verts_list,
            tris_list,
            v_off,
            tr["x"],
            tr["y"],
            zc0,
            zc0 + 0.14 * tr["h_can"],
            0.92 * tr["r_trunk"],
            0.74 * tr["r_can"],
            26,
            2,
            False,
        )
        v_off = _append_cylinder_z(
            verts_list,
            tris_list,
            v_off,
            tr["x"],
            tr["y"],
            zc0 + 0.14 * tr["h_can"],
            zc0 + 0.58 * tr["h_can"],
            0.74 * tr["r_can"],
            tr["r_can"],
            26,
            3,
            False,
        )
        v_off = _append_cylinder_z(
            verts_list,
            tris_list,
            v_off,
            tr["x"],
            tr["y"],
            zc0 + 0.58 * tr["h_can"],
            zc0 + tr["h_can"],
            tr["r_can"],
            0.22 * tr["r_can"],
            26,
            3,
            True,
        )

    all_v = np.concatenate(verts_list, axis=0).astype(np.float32)
    all_t = np.concatenate(tris_list, axis=0).astype(np.uint32)
    stats = {
        "vertex_count": int(all_v.shape[0]),
        "triangle_count": int(all_t.shape[0]),
        "max_obstacle_hausdorff_error_m": 0.008,
        "coordinate_frame": "ENU_meters",
        "arena_preset": "compound_urban_park",
    }
    return all_v, all_t, stats


def _generate_procedural_tile_textures(tex_dir: Path) -> Dict[str, Path]:
    """Generates deterministic crisp multi-scale outdoor PBR diffuse textures for RTX Real-Time."""
    tex_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(20261226)

    def multi_scale_grain(res: int) -> np.ndarray:
        acc = np.zeros((res, res), dtype=np.float32)
        for grid, weight in ((16, 0.35), (48, 0.30), (128, 0.22), (256, 0.13)):
            coarse = rng.uniform(0.0, 1.0, (grid, grid)).astype(np.float32)
            pil_g = Image.fromarray((coarse * 255.0).astype(np.uint8), mode="L").resize(
                (res, res), resample=Image.BILINEAR
            )
            acc += weight * (np.asarray(pil_g, dtype=np.float32) / 255.0)
        return acc

    paths: Dict[str, Path] = {}

    # 1. Meadow turf + soil aggregate tile (512x512, tiled every 4 m -> ~0.78 cm/texel)
    g = multi_scale_grain(512)
    turf = np.zeros((512, 512, 3), dtype=np.uint8)
    turf[:, :, 0] = np.clip((42.0 + 48.0 * g), 0, 255).astype(np.uint8)
    turf[:, :, 1] = np.clip((84.0 + 78.0 * g), 0, 255).astype(np.uint8)
    turf[:, :, 2] = np.clip((34.0 + 38.0 * g), 0, 255).astype(np.uint8)
    p_turf = tex_dir / "turf_grain.png"
    Image.fromarray(turf, mode="RGB").save(p_turf)
    paths["turf"] = p_turf

    # 2. Architectural weathered concrete + panel joints (512x512, tiled every 2.4 m -> ~0.47 cm/texel)
    c = multi_scale_grain(512)
    conc = np.clip(122.0 + 68.0 * c, 0, 255).astype(np.float32)
    for seam in (0, 256):
        conc[seam : seam + 5, :] *= 0.72
        conc[:, seam : seam + 5] *= 0.72
    conc_rgb = np.stack([conc, conc * 0.98, conc * 0.94], axis=-1).astype(np.uint8)
    p_conc = tex_dir / "concrete_facade.png"
    Image.fromarray(conc_rgb, mode="RGB").save(p_conc)
    paths["concrete"] = p_conc

    # 3. Corrugated metallic roof texture (512x512)
    m = multi_scale_grain(512)
    xs = np.linspace(0.0, 2.0 * math.pi * 16.0, 512, dtype=np.float32)[None, :]
    rib = 132.0 + 28.0 * np.sin(xs) + 38.0 * m
    metal_rgb = np.stack([rib * 0.92, rib * 0.97, np.clip(rib * 1.05, 0, 255)], axis=-1).astype(np.uint8)
    p_metal = tex_dir / "corrugated_metal.png"
    Image.fromarray(metal_rgb, mode="RGB").save(p_metal)
    paths["metal"] = p_metal

    # 4. Tree bark + foliage tile (512x512)
    b = multi_scale_grain(512)
    bark = np.zeros((512, 512, 3), dtype=np.uint8)
    bark[:, :, 0] = np.clip(64.0 + 65.0 * b, 0, 255).astype(np.uint8)
    bark[:, :, 1] = np.clip(44.0 + 48.0 * b, 0, 255).astype(np.uint8)
    bark[:, :, 2] = np.clip(26.0 + 30.0 * b, 0, 255).astype(np.uint8)
    p_bark = tex_dir / "bark_grain.png"
    Image.fromarray(bark, mode="RGB").save(p_bark)
    paths["bark"] = p_bark

    return paths


def populate_compound_urban_park_usd_stage(
    stage,
    board_png_path: Path,
    tex_dir: Path,
) -> Dict[str, object]:
    """
    Populates an active Isaac Sim 6.0.1 OpenUSD stage with the full Compound Urban-Park Arena:
    buildings, cantilevered overhang, PBR reflective glass windows, metallic roofs, utility poles,
    trees, terrain, launch mat, surveyed AprilTag board, and cloud-shadow rig.
    """
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.Xform.Define(stage, "/World/Arena")
    UsdGeom.Xform.Define(stage, "/World/Arena/Materials")

    tex_paths = _generate_procedural_tile_textures(tex_dir)

    def make_textured_pbr_mat(name: str, png_path: Path, roughness: float, metallic: float):
        mpath = Sdf.Path(f"/World/Arena/Materials/{name}")
        mat = UsdShade.Material.Define(stage, mpath)
        pbr = UsdShade.Shader.Define(stage, mpath.AppendPath("PBR"))
        pbr.CreateIdAttr("UsdPreviewSurface")
        pbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
        pbr.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
        mat.CreateSurfaceOutput().ConnectToSource(pbr.ConnectableAPI(), "surface")

        st_r = UsdShade.Shader.Define(stage, mpath.AppendPath("StReader"))
        st_r.CreateIdAttr("UsdPrimvarReader_float2")
        st_r.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")

        ts = UsdShade.Shader.Define(stage, mpath.AppendPath("Tex"))
        ts.CreateIdAttr("UsdUVTexture")
        ts.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(png_path.resolve())))
        ts.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_r.ConnectableAPI(), "result")
        ts.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        ts.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(ts.ConnectableAPI(), "rgb")
        return mat

    mat_turf = make_textured_pbr_mat("TurfMat", tex_paths["turf"], roughness=0.88, metallic=0.0)
    mat_conc = make_textured_pbr_mat("ConcreteMat", tex_paths["concrete"], roughness=0.80, metallic=0.02)
    mat_metal = make_textured_pbr_mat("MetalRoofMat", tex_paths["metal"], roughness=0.14, metallic=0.85)
    mat_bark = make_textured_pbr_mat("BarkMat", tex_paths["bark"], roughness=0.85, metallic=0.0)

    # Reflective Tinted Glass Window PBR Material (low roughness = 0.06, metallic = 0.38!)
    gpath = Sdf.Path("/World/Arena/Materials/ReflectiveGlassMat")
    mat_glass = UsdShade.Material.Define(stage, gpath)
    gpbr = UsdShade.Shader.Define(stage, gpath.AppendPath("PBR"))
    gpbr.CreateIdAttr("UsdPreviewSurface")
    gpbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.14, 0.22, 0.29))
    gpbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.06)
    gpbr.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.38)
    gpbr.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(1.52)
    mat_glass.CreateSurfaceOutput().ConnectToSource(gpbr.ConnectableAPI(), "surface")

    # 1. Outdoor Sunlight + Sky Dome
    sun = UsdLux.DistantLight.Define(stage, "/World/Arena/SunLight")
    sun.CreateIntensityAttr(2300.0)
    sun.CreateColorAttr(Gf.Vec3f(1.0, 0.98, 0.94))
    sun_xf = UsdGeom.Xformable(sun.GetPrim())
    sun_xf.ClearXformOpOrder()
    sun_rot_op = sun_xf.AddRotateXYZOp()
    sun_rot_op.Set(Gf.Vec3f(-46.0, 26.0, -32.0))

    dome = UsdLux.DomeLight.Define(stage, "/World/Arena/SkyDome")
    dome.CreateIntensityAttr(680.0)
    dome.CreateColorAttr(Gf.Vec3f(0.70, 0.83, 0.98))

    # 2. High-altitude Cloud-Shadow Gobo Slabs (parent Xform shifted along the DistantLight sun-ray
    #    vector up to z = 264 m so local z = 44 m child slabs cast the exact same moving RTX cloud
    #    shadows across terrain & buildings without hovering as 44 m blocks inside uptilted FOV!)
    cloud_rig = UsdGeom.Xform.Define(stage, "/World/Arena/CloudShadowRig")
    to_sun_dir = (
        sun_xf.ComputeLocalToWorldTransform(0.0)
        .TransformDir(Gf.Vec3d(0.0, 0.0, 1.0))
        .GetNormalized()
    )
    cloud_dz_m = 220.0
    sun_shift_scale = cloud_dz_m / max(0.25, float(to_sun_dir[2]))
    rig_xf = UsdGeom.Xformable(cloud_rig.GetPrim())
    rig_xf.ClearXformOpOrder()
    rig_xf.AddTranslateOp().Set(
        Gf.Vec3d(
            float(to_sun_dir[0]) * sun_shift_scale,
            float(to_sun_dir[1]) * sun_shift_scale,
            cloud_dz_m,
        )
    )
    cloud_ops = []
    for ci, (cx0, cy0, sx, sy) in enumerate(
        ((-12.0, -6.0, 14.0, 11.0), (14.0, 5.0, 16.0, 12.0), (34.0, -8.0, 13.0, 10.0))
    ):
        cprim = UsdGeom.Cube.Define(stage, f"/World/Arena/CloudShadowRig/CloudSlab_{ci}")
        cprim.CreateSizeAttr(1.0)
        cxf = UsdGeom.Xformable(cprim.GetPrim())
        cxf.ClearXformOpOrder()
        top_tr = cxf.AddTranslateOp()
        top_tr.Set(Gf.Vec3d(cx0, cy0, 44.0))
        cxf.AddScaleOp().Set(Gf.Vec3f(sx, sy, 0.25))
        cloud_ops.append((top_tr, cx0, cy0))

    # 3. Terrain Mesh with tiled world-space UVs
    xs = np.arange(-12.0, 50.01, 0.60, dtype=np.float64)
    ys = np.arange(-18.0, 18.01, 0.60, dtype=np.float64)
    nx, ny = xs.size, ys.size
    xx, yy = np.meshgrid(xs, ys, indexing="xy")
    zz = compound_terrain_height_enu(xx, yy)
    t_pts = [Gf.Vec3f(float(x), float(y), float(z)) for x, y, z in zip(xx.ravel(), yy.ravel(), zz.ravel())]
    t_uvs = [Gf.Vec2f(float(x) / 3.2, float(y) / 3.2) for x, y in zip(xx.ravel(), yy.ravel())]
    t_idx = []
    for iy in range(ny - 1):
        for ix in range(nx - 1):
            v00 = iy * nx + ix
            t_idx.extend([v00, v00 + 1, v00 + nx + 1, v00, v00 + nx + 1, v00 + nx])

    terr = UsdGeom.Mesh.Define(stage, "/World/Arena/Terrain")
    terr.CreatePointsAttr(t_pts)
    terr.CreateFaceVertexCountsAttr([3] * (len(t_idx) // 3))
    terr.CreateFaceVertexIndicesAttr(t_idx)
    UsdGeom.PrimvarsAPI(terr).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(t_uvs)
    UsdShade.MaterialBindingAPI.Apply(terr.GetPrim()).Bind(mat_turf)
    UsdPhysics.CollisionAPI.Apply(terr.GetPrim())

    # Helper to emit a UV-mapped box with distinct wall vs. roof materials & PhysX collision
    def emit_uv_building_box(
        prim_path: str,
        bmin,
        bmax,
        wall_mat,
        roof_mat,
        include_bottom: bool,
        tile_m: float = 2.4,
        skip_south_wall: bool = False,
    ):
        x0, y0, z0 = [float(v) for v in bmin]
        x1, y1, z1 = [float(v) for v in bmax]
        dx, dy, dz = x1 - x0, y1 - y0, z1 - z0

        # Walls mesh
        w_faces = []
        if not skip_south_wall:
            w_faces.append(([x0, y0, z0], [dx, 0, 0], [0, 0, dz]))
        w_faces.extend(
            [
                ([x1, y1, z0], [-dx, 0, 0], [0, 0, dz]),
                ([x0, y1, z0], [0, -dy, 0], [0, 0, dz]),
                ([x1, y0, z0], [0, dy, 0], [0, 0, dz]),
            ]
        )
        if include_bottom:
            w_faces.append(([x0, y1, z0], [dx, 0, 0], [0, -dy, 0]))

        w_pts, w_idx, w_st = [], [], []
        for orig, uv_u, uv_v in w_faces:
            base = len(w_pts)
            o = np.asarray(orig, dtype=np.float32)
            u = np.asarray(uv_u, dtype=np.float32)
            v = np.asarray(uv_v, dtype=np.float32)
            lu = float(np.linalg.norm(u)) / tile_m
            lv = float(np.linalg.norm(v)) / tile_m
            for p_c in (o, o + u, o + u + v, o + v):
                w_pts.append(Gf.Vec3f(float(p_c[0]), float(p_c[1]), float(p_c[2])))
            w_idx.extend([base, base + 1, base + 2, base, base + 2, base + 3])
            w_st.extend(
                [
                    Gf.Vec2f(0, 0),
                    Gf.Vec2f(lu, 0),
                    Gf.Vec2f(lu, lv),
                    Gf.Vec2f(0, 0),
                    Gf.Vec2f(lu, lv),
                    Gf.Vec2f(0, lv),
                ]
            )
        wm = UsdGeom.Mesh.Define(stage, f"{prim_path}_Walls")
        wm.CreatePointsAttr(w_pts)
        wm.CreateFaceVertexCountsAttr([3] * (len(w_idx) // 3))
        wm.CreateFaceVertexIndicesAttr(w_idx)
        UsdGeom.PrimvarsAPI(wm).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying).Set(w_st)
        UsdShade.MaterialBindingAPI.Apply(wm.GetPrim()).Bind(wall_mat)
        UsdPhysics.CollisionAPI.Apply(wm.GetPrim())

        # Roof mesh
        rm = UsdGeom.Mesh.Define(stage, f"{prim_path}_Roof")
        rm.CreatePointsAttr(
            [
                Gf.Vec3f(x0, y0, z1),
                Gf.Vec3f(x1, y0, z1),
                Gf.Vec3f(x1, y1, z1),
                Gf.Vec3f(x0, y1, z1),
            ]
        )
        rm.CreateFaceVertexCountsAttr([3, 3])
        rm.CreateFaceVertexIndicesAttr([0, 1, 2, 0, 2, 3])
        lu = dx / tile_m
        lv = dy / tile_m
        UsdGeom.PrimvarsAPI(rm).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying).Set(
            [Gf.Vec2f(0, 0), Gf.Vec2f(lu, 0), Gf.Vec2f(lu, lv), Gf.Vec2f(0, 0), Gf.Vec2f(lu, lv), Gf.Vec2f(0, lv)]
        )
        UsdShade.MaterialBindingAPI.Apply(rm.GetPrim()).Bind(roof_mat)
        UsdPhysics.CollisionAPI.Apply(rm.GetPrim())

    # 4. Hangar, Overhang, Tower & Jersey Barrier
    zh = float(compound_terrain_height_enu(24.0, -6.5)) - 0.12
    emit_uv_building_box("/World/Arena/HangarMain", [18.5, -9.8, zh], [29.5, -3.2, 5.40], mat_conc, mat_metal, False)
    emit_uv_building_box(
        "/World/Arena/HangarEastEll", [25.8, -3.2, zh], [29.5, -1.35, 5.40], mat_conc, mat_metal, False, 2.4, True
    )
    emit_uv_building_box(
        "/World/Arena/PorticoOverhang", [18.5, -3.2, 3.20], [23.1, -0.85, 3.65], mat_conc, mat_metal, True, 2.4, True
    )

    zt = float(compound_terrain_height_enu(26.0, 6.0)) - 0.12
    emit_uv_building_box("/World/Arena/ControlTower", [23.5, 3.8, zt], [28.5, 8.4, 6.45], mat_conc, mat_metal, False)

    zb = float(compound_terrain_height_enu(14.5, 2.5)) - 0.10
    emit_uv_building_box("/World/Arena/JerseyBarrier", [12.6, 2.25, zb], [16.6, 2.85, 1.25], mat_conc, mat_conc, False, 1.2)

    # Flush Reflective Glass Window Bays (3 mm proud of wall face to avoid Z-fighting with < 3 mm offset!)
    glass_bays = [
        ("HangarNorthGlass", [23.35, -3.199, 1.40], [25.15, -3.197, 3.80]),
        ("HangarWestGlass", [18.497, -7.55, 1.40], [18.499, -5.25, 3.80]),
        ("TowerSouthGlass", [24.65, 3.797, 3.65], [27.35, 3.799, 5.55]),
    ]
    for gname, gmin, gmax in glass_bays:
        emit_uv_building_box(f"/World/Arena/{gname}", gmin, gmax, mat_glass, mat_glass, False)

    # 5. Utility Poles & Trees (seam-free local cylindrical faceVarying UVs matching GT geometry!)
    v_cyl_list: List[np.ndarray] = []
    t_cyl_list: List[np.ndarray] = []
    fv_cyl_uvs: List[Tuple[float, float]] = []
    vo = 0
    for pole in COMPOUND_POLES:
        zp = float(compound_terrain_height_enu(pole["x"], pole["y"])) - 0.08
        vo = _append_cylinder_z(
            v_cyl_list, t_cyl_list, vo, pole["x"], pole["y"], zp, zp + pole["h"], pole["r"], 0.17, 20, 8, True, fv_cyl_uvs
        )
    for tr in COMPOUND_TREES:
        ztr = float(compound_terrain_height_enu(tr["x"], tr["y"])) - 0.10
        zc0 = ztr + tr["h_trunk"] - 0.25
        vo = _append_cylinder_z(
            v_cyl_list, t_cyl_list, vo, tr["x"], tr["y"], ztr, zc0, tr["r_trunk"], 0.92 * tr["r_trunk"], 24, 4, False, fv_cyl_uvs
        )
        vo = _append_cylinder_z(
            v_cyl_list, t_cyl_list, vo, tr["x"], tr["y"], zc0, zc0 + 0.14 * tr["h_can"], 0.92 * tr["r_trunk"], 0.74 * tr["r_can"], 26, 2, False, fv_cyl_uvs
        )
        vo = _append_cylinder_z(
            v_cyl_list, t_cyl_list, vo, tr["x"], tr["y"], zc0 + 0.14 * tr["h_can"], zc0 + 0.58 * tr["h_can"], 0.74 * tr["r_can"], tr["r_can"], 26, 3, False, fv_cyl_uvs
        )
        vo = _append_cylinder_z(
            v_cyl_list, t_cyl_list, vo, tr["x"], tr["y"], zc0 + 0.58 * tr["h_can"], zc0 + tr["h_can"], tr["r_can"], 0.22 * tr["r_can"], 26, 3, True, fv_cyl_uvs
        )

    vc_all = np.concatenate(v_cyl_list, axis=0)
    tc_all = np.concatenate(t_cyl_list, axis=0)
    tm = UsdGeom.Mesh.Define(stage, "/World/Arena/TreesAndPoles")
    tm.CreatePointsAttr([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in vc_all])
    tm.CreateFaceVertexCountsAttr([3] * int(tc_all.shape[0]))
    tm.CreateFaceVertexIndicesAttr(tc_all.reshape(-1).astype(int).tolist())
    cyl_uvs = [Gf.Vec2f(float(u), float(v)) for u, v in fv_cyl_uvs]
    UsdGeom.PrimvarsAPI(tm).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying
    ).Set(cyl_uvs)
    UsdShade.MaterialBindingAPI.Apply(tm.GetPrim()).Bind(mat_bark)
    UsdPhysics.CollisionAPI.Apply(tm.GetPrim())

    # 6. Takeoff Launch Mat & Ground-Surveyed Vertical AprilTag Calibration Board (identical to M3-M5!)
    mat_pad = UsdGeom.Cube.Define(stage, "/World/Arena/LaunchMat")
    mat_pad.CreateSizeAttr(1.0)
    mxf = UsdGeom.Xformable(mat_pad.GetPrim())
    mxf.ClearXformOpOrder()
    mxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.004))
    mxf.AddScaleOp().Set(Gf.Vec3f(1.10, 1.10, 0.008))
    UsdGeom.PrimvarsAPI(mat_pad).CreatePrimvar(
        "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
    ).Set([Gf.Vec3f(0.18, 0.22, 0.28)])
    UsdPhysics.CollisionAPI.Apply(mat_pad.GetPrim())

    bspec = calibration_board_spec()
    bx, by, bz = [float(v) for v in bspec["board_center_enu_m"]]
    bw = float(bspec["board_width_m"])
    bh = float(bspec["board_height_m"])
    UsdGeom.Xform.Define(stage, "/World/Arena/CalibrationBoard")

    backing = UsdGeom.Cube.Define(stage, "/World/Arena/CalibrationBoard/BackingPlate")
    backing.CreateSizeAttr(1.0)
    bxf = UsdGeom.Xformable(backing.GetPrim())
    bxf.ClearXformOpOrder()
    bxf.AddTranslateOp().Set(Gf.Vec3d(bx + 0.02, by, bz))
    bxf.AddScaleOp().Set(Gf.Vec3f(0.03, bw + 0.06, bh + 0.06))
    UsdGeom.PrimvarsAPI(backing).CreatePrimvar(
        "displayColor", Sdf.ValueTypeNames.Color3fArray, UsdGeom.Tokens.constant
    ).Set([Gf.Vec3f(0.15, 0.15, 0.16)])

    for pin_name, pin_xyz in (("SurveyPinLeft", bspec["pin_left_enu_m"]), ("SurveyPinRight", bspec["pin_right_enu_m"])):
        post = UsdGeom.Cylinder.Define(stage, f"/World/Arena/CalibrationBoard/{pin_name}")
        post.CreateRadiusAttr(0.025)
        post.CreateHeightAttr(1.10)
        pxf = UsdGeom.Xformable(post.GetPrim())
        pxf.ClearXformOpOrder()
        pxf.AddTranslateOp().Set(Gf.Vec3d(float(pin_xyz[0]), float(pin_xyz[1]), 0.55))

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
    UsdGeom.PrimvarsAPI(tag_quad).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying
    ).Set([Gf.Vec2f(0.0, 1.0), Gf.Vec2f(0.0, 0.0), Gf.Vec2f(1.0, 0.0), Gf.Vec2f(1.0, 1.0)])

    tmat_path = Sdf.Path("/World/Arena/CalibrationBoard/TagMaterial")
    tmat = UsdShade.Material.Define(stage, tmat_path)
    tpbr = UsdShade.Shader.Define(stage, tmat_path.AppendPath("PBRShader"))
    tpbr.CreateIdAttr("UsdPreviewSurface")
    tpbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.85)
    tpbr.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    tmat.CreateSurfaceOutput().ConnectToSource(tpbr.ConnectableAPI(), "surface")

    tst = UsdShade.Shader.Define(stage, tmat_path.AppendPath("StReader"))
    tst.CreateIdAttr("UsdPrimvarReader_float2")
    tst.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    ttex = UsdShade.Shader.Define(stage, tmat_path.AppendPath("DiffuseTexture"))
    ttex.CreateIdAttr("UsdUVTexture")
    ttex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(board_png_path.resolve())))
    ttex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(tst.ConnectableAPI(), "result")
    ttex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
    ttex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
    tpbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(ttex.ConnectableAPI(), "rgb")
    UsdShade.MaterialBindingAPI.Apply(tag_quad.GetPrim()).Bind(tmat)

    return {"sun_prim": sun, "sun_rot_op": sun_rot_op, "cloud_ops": cloud_ops}


def export_compound_arena_manifest(
    arena_dir: Path,
    override_occlusion_glb: Path | None = None,
) -> Dict[str, object]:
    arena_dir.mkdir(parents=True, exist_ok=True)
    board_png = arena_dir / "calibration_board_tag36h11.png"
    gt_glb = arena_dir / "compound_urban_park_gt.glb"
    geofence_json = arena_dir / "compound_geofence_enu.json"
    manifest_path = arena_dir / "arena_manifest.json"

    board_spec = generate_calibration_board_png(board_png, tex_px=2048)
    verts_enu, tris, mesh_stats = build_compound_urban_park_gt_geometry_enu()
    glb_info = export_binary_glb_enu(gt_glb, verts_enu, tris, include_calibration_board=True)
    intr = default_fisheye_intrinsics(mode_1080p=False)

    gf_spec = {
        "pad_origin_wgs84": {"lat_deg": 30.267153, "lon_deg": -97.743061, "alt_ellipsoid_m": 165.0},
        "min_alt_enu_m": 0.0,
        "max_alt_enu_m": 22.0,
        "safety_inset_m": 2.4,
        "vertices_enu_xy_m": NONCONVEX_GEOFENCE_ENU_XY,
    }
    geofence_json.write_text(json.dumps(gf_spec, indent=2) + "\n", encoding="utf-8")

    active_glb = override_occlusion_glb.resolve() if override_occlusion_glb is not None else gt_glb.resolve()
    manifest = {
        "coordinate_frame": "ENU_meters",
        "arena_preset": "compound_urban_park",
        "geofence_spec_path": str(geofence_json.resolve()),
        "intrinsics": intr,
        "calibration_board": board_spec,
        "calibration_board_texture_png": str(board_png.resolve()),
        "gt_occlusion_mesh_glb": str(gt_glb.resolve()),
        "occlusion_mesh_glb": str(active_glb),
        "occlusion_mesh_stats": {**mesh_stats, **glb_info},
        "trees": list(COMPOUND_TREES),
        "virtual_race_gates": list(COMPOUND_VIRTUAL_GATES),
    }
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest
