#!/usr/bin/env python3
"""
Shared OpenCASCADE HLR Multi-Body Isometric Exploded Assembly Schematic Renderer
for WorldLock FPV (`ar_fpv`) `/hardware` documentation.

Uses genuine 3D B-Rep CAD solids + OpenCASCADE `HLRBRep_Algo` global multi-body
hidden-line removal to export both GitHub-ready vector `.svg` blueprints and
high-DPI `.png` sheets with 3D dashed explosion trails, non-crossing numbered
callout balloons, inline labels, and a full non-truncated 2-line fastener/part table.
"""

from __future__ import annotations

from dataclasses import dataclass
import html
import math
from pathlib import Path
import textwrap
from typing import Dict, List, Sequence, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle as MplCircle, FancyBboxPatch

from build123d import (
    Align,
    BuildPart,
    BuildSketch,
    Compound,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Pos,
    RegularPolygon,
    Rot,
    Shape,
    Solid,
    extrude,
)
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepLib import BRepLib
from OCP.GCPnts import GCPnts_QuasiUniformDeflection
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt


# Color-coded technical blueprint palette (high contrast on white for Light & Dark GitHub themes)
CATEGORY_STYLES: Dict[str, Dict[str, object]] = {
    "printed":   {"label": "3D-Printed Structural", "stroke": "#1d4ed8", "badge": "#1e40af", "lw": 1.45},
    "pcb":       {"label": "PCBs & Electronics",    "stroke": "#0f766e", "badge": "#0f766e", "lw": 1.35},
    "metal":     {"label": "Airframe / Metal COTS", "stroke": "#334155", "badge": "#334155", "lw": 1.30},
    "optics_rf": {"label": "Optics, RF & Cooling",  "stroke": "#b45309", "badge": "#b45309", "lw": 1.35},
    "fastener":  {"label": "Fasteners & Inserts",   "stroke": "#be123c", "badge": "#be123c", "lw": 1.25},
}


@dataclass
class ExplodedGroup:
    """One logical component or fastener group in an exploded assembly schematic."""
    callout_num: int
    title: str
    spec: str
    qty: str
    note: str
    category: str  # One of CATEGORY_STYLES keys
    solids: List[Shape]
    anchor_3d: Tuple[float, float, float]
    side: str = "auto"  # "left", "right", or "auto"


@dataclass
class ExplosionTrail:
    """3D dashed centerline connecting an exploded part/fastener to its mating bore."""
    p_start: Tuple[float, float, float]
    p_end: Tuple[float, float, float]
    color: str = "#64748b"


# =============================================================================
# Reusable Parametric Fastener / Insert / Washer B-Rep Builders
# =============================================================================

def make_shcs(
    m_dia: float,
    length: float,
    head_dia: float,
    head_h: float,
    axis_dir: str = "-Z",
) -> Solid:
    """Builds a clean metric Socket-Head Cap Screw oriented with shank pointing toward `axis_dir`."""
    with BuildPart() as bp:
        Cylinder(radius=0.5 * head_dia, height=head_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with BuildSketch(Plane.XY.offset(head_h)):
            RegularPolygon(radius=0.28 * head_dia, side_count=6)
        extrude(amount=-0.55 * head_h, mode=Mode.SUBTRACT)
        Cylinder(radius=0.5 * m_dia, height=length, align=(Align.CENTER, Align.CENTER, Align.MAX))
    s = bp.part.solid()
    if axis_dir == "-Z":
        return s
    if axis_dir == "+Z":
        return s.moved(Rot(180.0, 0.0, 0.0))
    if axis_dir == "-X":
        return s.moved(Rot(0.0, 90.0, 0.0))
    if axis_dir == "+X":
        return s.moved(Rot(0.0, -90.0, 0.0))
    if axis_dir == "-Y":
        return s.moved(Rot(-90.0, 0.0, 0.0))
    if axis_dir == "+Y":
        return s.moved(Rot(90.0, 0.0, 0.0))
    raise ValueError(f"Unsupported axis_dir={axis_dir}")


def make_washer(id_mm: float, od_mm: float, thick_mm: float, axis_dir: str = "-Z") -> Solid:
    with BuildPart() as bp:
        Cylinder(radius=0.5 * od_mm, height=thick_mm, align=(Align.CENTER, Align.CENTER, Align.MIN))
        Cylinder(radius=0.5 * id_mm, height=thick_mm + 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    s = bp.part.solid()
    if axis_dir in ("-Z", "+Z"):
        return s
    if axis_dir in ("-X", "+X"):
        return s.moved(Rot(0.0, 90.0, 0.0))
    if axis_dir in ("-Y", "+Y"):
        return s.moved(Rot(90.0, 0.0, 0.0))
    return s


def make_heatset_insert(id_mm: float = 2.0, od_mm: float = 3.3, length_mm: float = 4.0) -> Solid:
    """Builds a stepped knurled-band brass heat-set insert."""
    with BuildPart() as bp:
        Cylinder(radius=0.5 * (od_mm - 0.25), height=length_mm, align=(Align.CENTER, Align.CENTER, Align.MIN))
        for z_band in (0.5, 2.3):
            with Locations(Pos(0.0, 0.0, z_band)):
                Cylinder(radius=0.5 * od_mm, height=1.1, align=(Align.CENTER, Align.CENTER, Align.MIN))
        Cylinder(radius=0.5 * id_mm, height=length_mm + 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    return bp.part.solid()


def make_hex_nut(m_dia: float, across_flats: float, thick_mm: float, axis_dir: str = "-Z") -> Solid:
    circum_r = across_flats / math.sqrt(3.0)
    with BuildPart() as bp:
        with BuildSketch(Plane.XY):
            RegularPolygon(radius=circum_r, side_count=6)
        extrude(amount=thick_mm)
        Cylinder(radius=0.5 * m_dia, height=thick_mm + 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    s = bp.part.solid()
    if axis_dir in ("-X", "+X"):
        return s.moved(Rot(0.0, 90.0, 0.0))
    if axis_dir in ("-Y", "+Y"):
        return s.moved(Rot(90.0, 0.0, 0.0))
    return s


# =============================================================================
# Exact Camera Frame & OpenCASCADE Multi-Body HLR Extraction
# =============================================================================

def _unit3(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return (v[0] / n, v[1] / n, v[2] / n)


def _cross3(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _dot3(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def compute_camera_basis(
    view_dir_from_target: Tuple[float, float, float],
    world_up: Tuple[float, float, float] = (0.0, 0.0, 1.0),
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]:
    """Returns right-handed `(x_cam, y_cam, z_cam)` where `y_cam` points UP on screen."""
    z_cam = _unit3(view_dir_from_target)
    x_cam = _unit3(_cross3(world_up, z_cam))
    y_cam = _unit3(_cross3(z_cam, x_cam))
    return x_cam, y_cam, z_cam


def project_pt(
    pt3: Tuple[float, float, float],
    x_cam: Tuple[float, float, float],
    y_cam: Tuple[float, float, float],
) -> Tuple[float, float]:
    return (_dot3(pt3, x_cam), _dot3(pt3, y_cam))


def _extract_polylines_from_hlr_shape(hlr_comp, deflection: float = 0.06) -> List[List[Tuple[float, float]]]:
    if hlr_comp is None or hlr_comp.IsNull():
        return []
    BRepLib.BuildCurves3d_s(hlr_comp)
    polylines: List[List[Tuple[float, float]]] = []
    exp = TopExp_Explorer(hlr_comp, TopAbs_EDGE)
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        exp.Next()
        try:
            curve = BRepAdaptor_Curve(edge)
            u0, u1 = curve.FirstParameter(), curve.LastParameter()
            if abs(u1 - u0) < 1e-7:
                continue
            disc = GCPnts_QuasiUniformDeflection(curve, deflection, u0, u1)
            if disc.IsDone() and disc.NbPoints() >= 2:
                pts = [(disc.Value(i).X(), disc.Value(i).Y()) for i in range(1, disc.NbPoints() + 1)]
                polylines.append(pts)
            else:
                p0, p1 = curve.Value(u0), curve.Value(u1)
                polylines.append([(p0.X(), p0.Y()), (p1.X(), p1.Y())])
        except Exception:
            continue
    return polylines


def _wrap_note_two_lines(spec: str, note: str, max_chars_per_line: int = 84) -> Tuple[str, str]:
    full = f"{spec} — {note}"
    lines = textwrap.wrap(full, width=max_chars_per_line, break_long_words=False, break_on_hyphens=False)
    if not lines:
        return ("", "")
    if len(lines) == 1:
        return (lines[0], "")
    if len(lines) == 2:
        return (lines[0], lines[1])
    rest = " ".join(lines[1:])
    if len(rest) > max_chars_per_line:
        rest = rest[: max_chars_per_line - 1].rstrip() + "…"
    return (lines[0], rest)


def render_exploded_schematic(
    sheet_title: str,
    sheet_subtitle: str,
    groups: Sequence[ExplodedGroup],
    trails: Sequence[ExplosionTrail],
    svg_out_path: Path,
    png_out_path: Path,
    view_dir: Tuple[float, float, float] = (1.15, -1.30, 0.88),
    deflection_mm: float = 0.06,
) -> Compound:
    """
    Runs global multi-body OpenCASCADE HLR projection across all groups and writes
    both an annotated vector `.svg` schematic and a `150 DPI` `.png` preview.
    """
    x_cam, y_cam, z_cam = compute_camera_basis(view_dir)
    ax2 = gp_Ax2(
        gp_Pnt(0.0, 0.0, 0.0),
        gp_Dir(z_cam[0], z_cam[1], z_cam[2]),
        gp_Dir(x_cam[0], x_cam[1], x_cam[2]),
    )

    algo = HLRBRep_Algo()
    group_solids_wrapped: List[List[object]] = []
    all_build123d_solids: List[Shape] = []

    for grp in groups:
        w_list = []
        for s in grp.solids:
            for sub_s in s.solids():
                algo.Add(sub_s.wrapped)
                w_list.append(sub_s.wrapped)
                all_build123d_solids.append(sub_s)
        group_solids_wrapped.append(w_list)

    algo.Projector(HLRAlgo_Projector(ax2))
    algo.Update()
    algo.Hide()
    h2s = HLRBRep_HLRToShape(algo)

    group_polylines: List[Tuple[ExplodedGroup, List[List[Tuple[float, float]]]]] = []
    all_x: List[float] = []
    all_y: List[float] = []

    for grp, w_list in zip(groups, group_solids_wrapped):
        polys: List[List[Tuple[float, float]]] = []
        for w_shape in w_list:
            for getter in (h2s.VCompound, h2s.OutLineVCompound, h2s.Rg1LineVCompound):
                comp = getter(w_shape)
                extracted = _extract_polylines_from_hlr_shape(comp, deflection=deflection_mm)
                polys.extend(extracted)
        for pl in polys:
            for px, py in pl:
                all_x.append(px)
                all_y.append(py)
        ax_p, ay_p = project_pt(grp.anchor_3d, x_cam, y_cam)
        all_x.append(ax_p)
        all_y.append(ay_p)
        group_polylines.append((grp, polys))

    proj_trails: List[Tuple[Tuple[float, float], Tuple[float, float], str]] = []
    for tr in trails:
        p0 = project_pt(tr.p_start, x_cam, y_cam)
        p1 = project_pt(tr.p_end, x_cam, y_cam)
        proj_trails.append((p0, p1, tr.color))
        all_x.extend([p0[0], p1[0]])
        all_y.extend([p0[1], p1[1]])

    min_x, max_x = min(all_x), max(all_x)
    min_y, max_y = min(all_y), max(all_y)
    span_x = max(1e-3, max_x - min_x)
    span_y = max(1e-3, max_y - min_y)

    # Generous 1920 x 1300 blueprint canvas so header legend & 2-line BOM table never collide
    W_PX, H_PX = 1920.0, 1300.0
    HEADER_H = 84.0
    n_rows_table = math.ceil(len(groups) / 2)
    ROW_H = 36.0
    TABLE_H = 44.0 + n_rows_table * ROW_H + 18.0
    DRAW_TOP = HEADER_H + 16.0
    DRAW_BOT = H_PX - TABLE_H - 14.0
    DRAW_H = DRAW_BOT - DRAW_TOP

    # Reserve Left [28..410] and Right [1510..1892] for callout balloons + 2-line labels;
    # CAD viewport sits cleanly in X = [465 .. 1455] (width = 990 px)
    CAD_X0, CAD_X1 = 465.0, 1455.0
    CAD_W = CAD_X1 - CAD_X0
    CAD_PAD = 28.0
    scale = min((CAD_W - 2.0 * CAD_PAD) / span_x, (DRAW_H - 2.0 * CAD_PAD) / span_y)
    cx_2d = 0.5 * (min_x + max_x)
    cy_2d = 0.5 * (min_y + max_y)
    cad_cx_px = 0.5 * (CAD_X0 + CAD_X1)
    cad_cy_px = 0.5 * (DRAW_TOP + DRAW_BOT)

    def to_sheet_px(pt2: Tuple[float, float]) -> Tuple[float, float]:
        sx = cad_cx_px + (pt2[0] - cx_2d) * scale
        sy = cad_cy_px - (pt2[1] - cy_2d) * scale
        return (sx, sy)

    left_items: List[Tuple[ExplodedGroup, Tuple[float, float]]] = []
    right_items: List[Tuple[ExplodedGroup, Tuple[float, float]]] = []
    for grp in groups:
        anch_px = to_sheet_px(project_pt(grp.anchor_3d, x_cam, y_cam))
        side = grp.side
        if side == "auto":
            side = "left" if anch_px[0] < cad_cx_px else "right"
        if side == "left":
            left_items.append((grp, anch_px))
        else:
            right_items.append((grp, anch_px))

    left_items.sort(key=lambda it: it[1][1])
    right_items.sort(key=lambda it: it[1][1])

    def assign_rail_ys(items: List[Tuple[ExplodedGroup, Tuple[float, float]]], min_gap: float = 54.0) -> List[float]:
        if not items:
            return []
        y_lo = DRAW_TOP + 28.0
        y_hi = DRAW_BOT - 30.0
        n = len(items)
        eff_gap = min(min_gap, (y_hi - y_lo) / max(1, n - 1)) if n > 1 else min_gap
        ys = [max(y_lo, min(y_hi, it[1][1])) for it in items]
        for i in range(1, n):
            if ys[i] < ys[i - 1] + eff_gap:
                ys[i] = ys[i - 1] + eff_gap
        if ys[-1] > y_hi:
            ys[-1] = y_hi
            for i in range(n - 2, -1, -1):
                if ys[i] > ys[i + 1] - eff_gap:
                    ys[i] = ys[i + 1] - eff_gap
        if ys[0] < y_lo:
            ys[0] = y_lo
            for i in range(1, n):
                if ys[i] < ys[i - 1] + eff_gap:
                    ys[i] = ys[i - 1] + eff_gap
        return ys

    left_ys = assign_rail_ys(left_items)
    right_ys = assign_rail_ys(right_items)

    BALLOON_X_L = 412.0
    BALLOON_X_R = 1508.0

    # =========================================================================
    # 1. Emit Crisp Self-Contained Vector SVG
    # =========================================================================
    svg_lines: List[str] = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W_PX:.0f} {H_PX:.0f}" width="{W_PX:.0f}" height="{H_PX:.0f}" '
        f'font-family="Inter, -apple-system, BlinkMacSystemFont, \'Segoe UI\', Roboto, Helvetica, Arial, sans-serif">',
        f'  <rect x="0" y="0" width="{W_PX:.0f}" height="{H_PX:.0f}" fill="#ffffff"/>',
        f'  <rect x="12" y="12" width="{W_PX - 24:.0f}" height="{H_PX - 24:.0f}" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>',
        f'  <rect x="12" y="12" width="{W_PX - 24:.0f}" height="{HEADER_H - 12:.0f}" rx="8" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1.2"/>',
        f'  <text x="32" y="42" font-size="18.5" font-weight="700" fill="#0f172a">{html.escape(sheet_title)}</text>',
        f'  <text x="32" y="66" font-size="13.0" font-weight="500" fill="#475569">{html.escape(sheet_subtitle)}</text>',
    ]

    # Category color legend placed cleanly at X >= 1230 (1198 px clear for header title!)
    leg_x = 1230.0
    for idx_c, (_cat_k, st) in enumerate(CATEGORY_STYLES.items()):
        lx = leg_x + (idx_c % 3) * 222.0
        ly = 37.0 if idx_c < 3 else 63.0
        svg_lines.append(f'  <rect x="{lx:.1f}" y="{ly - 10:.1f}" width="12" height="12" rx="2.5" fill="{st["stroke"]}"/>')
        svg_lines.append(f'  <text x="{lx + 18:.1f}" y="{ly:.1f}" font-size="11.2" font-weight="600" fill="#334155">{html.escape(str(st["label"]))}</text>')

    # Subtle viewport frame
    svg_lines.append(
        f'  <rect x="{CAD_X0 - 24:.0f}" y="{DRAW_TOP:.0f}" width="{CAD_W + 48:.0f}" height="{DRAW_H:.0f}" '
        f'rx="6" fill="#fcfdff" stroke="#e2e8f0" stroke-width="1.0"/>'
    )

    # Isometric orientation triad in bottom-left of CAD box
    triad_o = (CAD_X0 + 18.0, DRAW_BOT - 28.0)
    for ax_vec, ax_lbl, ax_col in (
        ((1.0, 0.0, 0.0), "+X", "#dc2626"),
        ((0.0, 1.0, 0.0), "+Y", "#16a34a"),
        ((0.0, 0.0, 1.0), "+Z", "#2563eb"),
    ):
        dx2, dy2 = project_pt(ax_vec, x_cam, y_cam)
        tx = triad_o[0] + dx2 * 26.0
        ty = triad_o[1] - dy2 * 26.0
        svg_lines.append(f'  <line x1="{triad_o[0]:.1f}" y1="{triad_o[1]:.1f}" x2="{tx:.1f}" y2="{ty:.1f}" stroke="{ax_col}" stroke-width="1.8" stroke-linecap="round"/>')
        svg_lines.append(f'  <text x="{tx + (4 if dx2 >= 0 else -16):.1f}" y="{ty + (4 if dy2 <= 0 else -3):.1f}" font-size="10.5" font-weight="700" fill="{ax_col}">{ax_lbl}</text>')

    # Explosion dashed trails
    svg_lines.append('  <g id="explosion-trails">')
    for p0, p1, tcol in proj_trails:
        s0, s1 = to_sheet_px(p0), to_sheet_px(p1)
        svg_lines.append(
            f'    <line x1="{s0[0]:.2f}" y1="{s0[1]:.2f}" x2="{s1[0]:.2f}" y2="{s1[1]:.2f}" '
            f'stroke="{tcol}" stroke-width="1.15" stroke-dasharray="5,3.5" opacity="0.82"/>'
        )
    svg_lines.append('  </g>')

    # HLR CAD Vector Polylines (white halo under-stroke + crisp category color stroke)
    svg_lines.append('  <g id="cad-hlr-halo" fill="none" stroke="#ffffff" stroke-width="3.0" stroke-linecap="round" stroke-linejoin="round">')
    for _grp, polys in group_polylines:
        for pl in polys:
            pts_str = " ".join(f"{to_sheet_px(p)[0]:.2f},{to_sheet_px(p)[1]:.2f}" for p in pl)
            svg_lines.append(f'    <polyline points="{pts_str}"/>')
    svg_lines.append('  </g>')

    svg_lines.append('  <g id="cad-hlr-edges" fill="none" stroke-linecap="round" stroke-linejoin="round">')
    for grp, polys in group_polylines:
        st = CATEGORY_STYLES[grp.category]
        svg_lines.append(f'    <g stroke="{st["stroke"]}" stroke-width="{st["lw"]:.2f}">')
        for pl in polys:
            pts_str = " ".join(f"{to_sheet_px(p)[0]:.2f},{to_sheet_px(p)[1]:.2f}" for p in pl)
            svg_lines.append(f'      <polyline points="{pts_str}"/>')
        svg_lines.append('    </g>')
    svg_lines.append('  </g>')

    # Leader lines, numbered callout balloons, & inline two-line labels
    svg_lines.append('  <g id="callouts">')
    callout_draw_records = []
    for side_tag, items, rail_ys, bx in (
        ("left", left_items, left_ys, BALLOON_X_L),
        ("right", right_items, right_ys, BALLOON_X_R),
    ):
        for (grp, anch_px), by in zip(items, rail_ys):
            st = CATEGORY_STYLES[grp.category]
            bcol = str(st["badge"])
            elbow_x = bx + (22.0 if side_tag == "left" else -22.0)
            edge_x = bx + (14.0 if side_tag == "left" else -14.0)
            callout_draw_records.append((side_tag, grp, anch_px, (bx, by), (elbow_x, by), (edge_x, by), bcol))

            svg_lines.append(
                f'    <polyline points="{anch_px[0]:.1f},{anch_px[1]:.1f} {elbow_x:.1f},{by:.1f} {edge_x:.1f},{by:.1f}" '
                f'fill="none" stroke="#ffffff" stroke-width="3.2" stroke-linecap="round" stroke-linejoin="round"/>'
            )
            svg_lines.append(
                f'    <polyline points="{anch_px[0]:.1f},{anch_px[1]:.1f} {elbow_x:.1f},{by:.1f} {edge_x:.1f},{by:.1f}" '
                f'fill="none" stroke="#475569" stroke-width="1.25" stroke-linecap="round" stroke-linejoin="round"/>'
            )
            svg_lines.append(
                f'    <circle cx="{anch_px[0]:.1f}" cy="{anch_px[1]:.1f}" r="3.4" fill="{bcol}" stroke="#ffffff" stroke-width="1.3"/>'
            )
            svg_lines.append(
                f'    <circle cx="{bx:.1f}" cy="{by:.1f}" r="13.5" fill="{bcol}" stroke="#ffffff" stroke-width="1.5"/>'
            )
            svg_lines.append(
                f'    <text x="{bx:.1f}" y="{by + 4.3:.1f}" text-anchor="middle" font-size="12.5" font-weight="700" fill="#ffffff">{grp.callout_num}</text>'
            )
            if side_tag == "left":
                tx = bx - 20.0
                anchor = "end"
            else:
                tx = bx + 20.0
                anchor = "start"
            svg_lines.append(
                f'    <text x="{tx:.1f}" y="{by - 2.0:.1f}" text-anchor="{anchor}" font-size="12.2" font-weight="700" fill="#0f172a">{html.escape(grp.title)}</text>'
            )
            sub_txt = f"[{grp.qty}] {grp.spec}"
            svg_lines.append(
                f'    <text x="{tx:.1f}" y="{by + 13.0:.1f}" text-anchor="{anchor}" font-size="10.8" font-weight="500" fill="#475569">{html.escape(sub_txt)}</text>'
            )
    svg_lines.append('  </g>')

    # Bottom Structured Parts & Fastener Schedule Table (2 balanced columns, 2-line wrapped notes!)
    tbl_y0 = DRAW_BOT + 12.0
    COL_QTY_DX = 294.0
    COL_NOTE_DX = 358.0
    svg_lines.append('  <g id="bom-table">')
    svg_lines.append(
        f'    <rect x="24" y="{tbl_y0:.1f}" width="{W_PX - 48:.0f}" height="{H_PX - tbl_y0 - 18:.1f}" '
        f'rx="6" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1.1"/>'
    )
    col_w = (W_PX - 72.0) / 2.0
    sorted_grps = sorted(groups, key=lambda g: g.callout_num)
    for col_i in (0, 1):
        cx0 = 32.0 + col_i * (col_w + 8.0)
        svg_lines.append(
            f'    <rect x="{cx0:.1f}" y="{tbl_y0 + 6:.1f}" width="{col_w:.1f}" height="24" rx="4" fill="#e2e8f0"/>'
        )
        svg_lines.append(f'    <text x="{cx0 + 18:.1f}" y="{tbl_y0 + 22:.1f}" font-size="11" font-weight="700" fill="#1e293b">#</text>')
        svg_lines.append(f'    <text x="{cx0 + 42:.1f}" y="{tbl_y0 + 22:.1f}" font-size="11" font-weight="700" fill="#1e293b">COMPONENT / FASTENER</text>')
        svg_lines.append(f'    <text x="{cx0 + COL_QTY_DX:.1f}" y="{tbl_y0 + 22:.1f}" font-size="11" font-weight="700" fill="#1e293b">QTY</text>')
        svg_lines.append(f'    <text x="{cx0 + COL_NOTE_DX:.1f}" y="{tbl_y0 + 22:.1f}" font-size="11" font-weight="700" fill="#1e293b">SPEC &amp; ASSEMBLY CHECK</text>')

    for idx_g, grp in enumerate(sorted_grps):
        col_i = 0 if idx_g < n_rows_table else 1
        row_i = idx_g if col_i == 0 else (idx_g - n_rows_table)
        cx0 = 32.0 + col_i * (col_w + 8.0)
        ry = tbl_y0 + 34.0 + row_i * ROW_H
        if row_i % 2 == 1:
            svg_lines.append(f'    <rect x="{cx0:.1f}" y="{ry:.1f}" width="{col_w:.1f}" height="{ROW_H - 2:.1f}" rx="3" fill="#f1f5f9"/>')
        bcol = str(CATEGORY_STYLES[grp.category]["badge"])
        cy_mid = ry + 0.5 * (ROW_H - 2.0)
        svg_lines.append(f'    <circle cx="{cx0 + 20:.1f}" cy="{cy_mid:.1f}" r="9.6" fill="{bcol}"/>')
        svg_lines.append(f'    <text x="{cx0 + 20:.1f}" y="{cy_mid + 3.8:.1f}" text-anchor="middle" font-size="10.4" font-weight="700" fill="#ffffff">{grp.callout_num}</text>')
        svg_lines.append(f'    <text x="{cx0 + 42:.1f}" y="{cy_mid + 3.8:.1f}" font-size="11.0" font-weight="700" fill="#0f172a">{html.escape(grp.title)}</text>')
        svg_lines.append(f'    <text x="{cx0 + COL_QTY_DX:.1f}" y="{cy_mid + 3.8:.1f}" font-size="10.8" font-weight="700" fill="#334155">{html.escape(grp.qty)}</text>')
        ln1, ln2 = _wrap_note_two_lines(grp.spec, grp.note, max_chars_per_line=86)
        if ln2:
            svg_lines.append(f'    <text x="{cx0 + COL_NOTE_DX:.1f}" y="{ry + 13.5:.1f}" font-size="10.1" fill="#334155">{html.escape(ln1)}</text>')
            svg_lines.append(f'    <text x="{cx0 + COL_NOTE_DX:.1f}" y="{ry + 27.0:.1f}" font-size="10.1" fill="#475569">{html.escape(ln2)}</text>')
        else:
            svg_lines.append(f'    <text x="{cx0 + COL_NOTE_DX:.1f}" y="{cy_mid + 3.6:.1f}" font-size="10.2" fill="#334155">{html.escape(ln1)}</text>')

    svg_lines.append('  </g>')
    svg_lines.append('</svg>')

    svg_out_path.parent.mkdir(parents=True, exist_ok=True)
    svg_out_path.write_text("\n".join(svg_lines) + "\n", encoding="utf-8")

    # =========================================================================
    # 2. Render Matching High-DPI PNG via Matplotlib for Visual Verification
    # =========================================================================
    dpi = 150
    fig = plt.figure(figsize=(W_PX / 100.0, H_PX / 100.0), dpi=dpi, facecolor="#ffffff")
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    ax.set_xlim(0.0, W_PX)
    ax.set_ylim(H_PX, 0.0)
    ax.axis("off")

    ax.add_patch(FancyBboxPatch((12, 12), W_PX - 24, H_PX - 24, boxstyle="round,pad=0,rounding_size=8",
                                facecolor="#ffffff", edgecolor="#cbd5e1", linewidth=1.3))
    ax.add_patch(FancyBboxPatch((12, 12), W_PX - 24, HEADER_H - 12, boxstyle="round,pad=0,rounding_size=8",
                                facecolor="#f8fafc", edgecolor="#cbd5e1", linewidth=1.0))
    ax.text(32, 38, sheet_title, fontsize=13.5, fontweight="bold", color="#0f172a", va="center")
    ax.text(32, 63, sheet_subtitle, fontsize=9.6, color="#475569", va="center")

    for idx_c, (_cat_k, st) in enumerate(CATEGORY_STYLES.items()):
        lx = leg_x + (idx_c % 3) * 222.0
        ly = 34.0 if idx_c < 3 else 60.0
        ax.add_patch(FancyBboxPatch((lx, ly - 6), 12, 12, boxstyle="round,pad=0,rounding_size=2",
                                    facecolor=str(st["stroke"]), edgecolor="none"))
        ax.text(lx + 18, ly, str(st["label"]), fontsize=8.2, fontweight="bold", color="#334155", va="center")

    ax.add_patch(FancyBboxPatch((CAD_X0 - 24, DRAW_TOP), CAD_W + 48, DRAW_H, boxstyle="round,pad=0,rounding_size=6",
                                facecolor="#fcfdff", edgecolor="#e2e8f0", linewidth=0.9))

    for ax_vec, ax_lbl, ax_col in (
        ((1.0, 0.0, 0.0), "+X", "#dc2626"),
        ((0.0, 1.0, 0.0), "+Y", "#16a34a"),
        ((0.0, 0.0, 1.0), "+Z", "#2563eb"),
    ):
        dx2, dy2 = project_pt(ax_vec, x_cam, y_cam)
        tx = triad_o[0] + dx2 * 26.0
        ty = triad_o[1] - dy2 * 26.0
        ax.plot([triad_o[0], tx], [triad_o[1], ty], color=ax_col, lw=1.5)
        ax.text(tx + (5 if dx2 >= 0 else -16), ty + (5 if dy2 <= 0 else -4), ax_lbl,
                fontsize=7.8, fontweight="bold", color=ax_col, va="center")

    for p0, p1, tcol in proj_trails:
        s0, s1 = to_sheet_px(p0), to_sheet_px(p1)
        ax.plot([s0[0], s1[0]], [s0[1], s1[1]], color=tcol, lw=0.95, linestyle=(0, (4, 3)), alpha=0.82)

    for _grp, polys in group_polylines:
        for pl in polys:
            xs = [to_sheet_px(p)[0] for p in pl]
            ys = [to_sheet_px(p)[1] for p in pl]
            ax.plot(xs, ys, color="#ffffff", lw=2.3, solid_capstyle="round", solid_joinstyle="round")

    for grp, polys in group_polylines:
        st = CATEGORY_STYLES[grp.category]
        for pl in polys:
            xs = [to_sheet_px(p)[0] for p in pl]
            ys = [to_sheet_px(p)[1] for p in pl]
            ax.plot(xs, ys, color=str(st["stroke"]), lw=float(st["lw"]) * 0.85,
                    solid_capstyle="round", solid_joinstyle="round")

    for side_tag, grp, anch_px, (bx, by), (elbow_x, _), (edge_x, _), bcol in callout_draw_records:
        ax.plot([anch_px[0], elbow_x, edge_x], [anch_px[1], by, by], color="#ffffff", lw=2.4)
        ax.plot([anch_px[0], elbow_x, edge_x], [anch_px[1], by, by], color="#475569", lw=1.0)
        ax.add_patch(MplCircle(anch_px, 3.3, facecolor=bcol, edgecolor="#ffffff", lw=1.1, zorder=6))
        ax.add_patch(MplCircle((bx, by), 13.2, facecolor=bcol, edgecolor="#ffffff", lw=1.3, zorder=7))
        ax.text(bx, by + 0.5, str(grp.callout_num), fontsize=9.0, fontweight="bold",
                color="#ffffff", ha="center", va="center", zorder=8)
        tx = (bx - 19.0) if side_tag == "left" else (bx + 19.0)
        ha = "right" if side_tag == "left" else "left"
        ax.text(tx, by - 5.5, grp.title, fontsize=8.8, fontweight="bold", color="#0f172a", ha=ha, va="center")
        ax.text(tx, by + 8.5, f"[{grp.qty}] {grp.spec}", fontsize=7.7, color="#475569", ha=ha, va="center")

    ax.add_patch(FancyBboxPatch((24, tbl_y0), W_PX - 48, H_PX - tbl_y0 - 18, boxstyle="round,pad=0,rounding_size=6",
                                facecolor="#f8fafc", edgecolor="#cbd5e1", linewidth=0.9))
    for col_i in (0, 1):
        cx0 = 32.0 + col_i * (col_w + 8.0)
        ax.add_patch(FancyBboxPatch((cx0, tbl_y0 + 6), col_w, 23, boxstyle="round,pad=0,rounding_size=3",
                                    facecolor="#e2e8f0", edgecolor="none"))
        ax.text(cx0 + 18, tbl_y0 + 18, "#", fontsize=7.8, fontweight="bold", color="#1e293b", va="center")
        ax.text(cx0 + 42, tbl_y0 + 18, "COMPONENT / FASTENER", fontsize=7.8, fontweight="bold", color="#1e293b", va="center")
        ax.text(cx0 + COL_QTY_DX, tbl_y0 + 18, "QTY", fontsize=7.8, fontweight="bold", color="#1e293b", va="center")
        ax.text(cx0 + COL_NOTE_DX, tbl_y0 + 18, "SPEC & ASSEMBLY CHECK", fontsize=7.8, fontweight="bold", color="#1e293b", va="center")

    for idx_g, grp in enumerate(sorted_grps):
        col_i = 0 if idx_g < n_rows_table else 1
        row_i = idx_g if col_i == 0 else (idx_g - n_rows_table)
        cx0 = 32.0 + col_i * (col_w + 8.0)
        ry = tbl_y0 + 34.0 + row_i * ROW_H
        if row_i % 2 == 1:
            ax.add_patch(FancyBboxPatch((cx0, ry), col_w, ROW_H - 2, boxstyle="round,pad=0,rounding_size=2",
                                        facecolor="#f1f5f9", edgecolor="none"))
        bcol = str(CATEGORY_STYLES[grp.category]["badge"])
        cy_mid = ry + 0.5 * (ROW_H - 2.0)
        ax.add_patch(MplCircle((cx0 + 20, cy_mid), 9.4, facecolor=bcol, edgecolor="none"))
        ax.text(cx0 + 20, cy_mid + 0.4, str(grp.callout_num), fontsize=7.5, fontweight="bold",
                color="#ffffff", ha="center", va="center")
        ax.text(cx0 + 42, cy_mid + 0.4, grp.title, fontsize=7.9, fontweight="bold", color="#0f172a", va="center")
        ax.text(cx0 + COL_QTY_DX, cy_mid + 0.4, grp.qty, fontsize=7.8, fontweight="bold", color="#334155", va="center")
        ln1, ln2 = _wrap_note_two_lines(grp.spec, grp.note, max_chars_per_line=86)
        if ln2:
            ax.text(cx0 + COL_NOTE_DX, ry + 10.5, ln1, fontsize=7.3, color="#334155", va="center")
            ax.text(cx0 + COL_NOTE_DX, ry + 23.5, ln2, fontsize=7.3, color="#475569", va="center")
        else:
            ax.text(cx0 + COL_NOTE_DX, cy_mid + 0.4, ln1, fontsize=7.4, color="#334155", va="center")

    png_out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(png_out_path), dpi=dpi)
    plt.close(fig)

    return Compound(label="exploded_assembly", children=all_build123d_solids)
