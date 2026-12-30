#!/usr/bin/env python3
"""
Parametric Build123d Mechanical Co-Design for the WorldLock FPV (`ar_fpv`)
Unified Ground Station & RTK Mast (`D1` + `D4`).

Locked Hardware Roster Supported (`docs/fleet_reorder_links.md`):
  - Tripod & GNSS Apex Pole: Bosch `BT160` (`5/8"-11` stud, flat head at Z = 0.00 mm)
    + `5/8"-11` Female-to-Male GNSS Apex Extension Pole (`35-50 cm`, clears <= Ø34.0 mm OD).
  - Powered Metal Mast USB Hub: Kingwin `KWI-TPHUB07` (`127.0 x 68.0 x 28.0 mm`, `7-30V DC`
    6S LiPo field input, `USB Type-B` forced USB 2.0 upstream, `7x USB-A` ports facing `-Z`
    downward with 48.0 mm clear plug/drip-loop bay above Z = 0.00 mm).
  - RTK Base Station (`D1`): Holybro `H-RTK F9P Base` (`34.8 x 52.7 x 12.9 mm` module) in
    rear vertical snap/strap pocket + twin figure-8 horn cleats for the `5 m` `SMA-TNC` coax.
  - Ground `WFB-ng` Diversity Radios (`D4a`): `2x` ALFA Network `Drone36` (`RTL8812EU`,
    `38.6 x 35.0 x 3.4 mm`, `29 dBm` FEM) + `2x` `35x35 mm` heatsinks inside a twin-channel
    forced-air plenum cooled by `1x` `40x40x10 mm` (or `30x30 mm`) `5V` USB fan.
  - RF Bulkheads & `5.8 GHz LHCP` Diversity Array (`D4b` + `D4c`):
    `4x` `15 cm` (`150 mm`) `u.FL -> SMA Female Bulkhead` leads feeding:
      * `2x` Elevated Rear Vertical `Lumenier AXII 2 Long-Range Omni` pedestals (`X = +-98 mm`,
        `196 mm = 3.8 lambda` spatial diversity), and
      * `2x` Outboard Forward 2-Axis Indexed Pan/Tilt (`+-45 deg` azimuth, `0..+30 deg`
        elevation) `Lumenier AXII 2 Patch` directional turrets (`X = +-138 mm`, `276 mm = 5.3 lambda`).

Manufacturing & Field Ergonomics Invariants:
  1. Passive Mechanical Rotary Collar: Stationary `5/8"-11` base journal (`Ø50.0 mm` OD,
     `3.20 mm` bottom stud web, `Ø34.0 mm` pole clearance bore) isolates rotary panning
     completely from the surveyed GNSS extension pole; hand-clamped via a single M4 pinch bolt.
  2. Double-Quick-Release Hub & Desk Mode: Every component stays at `Z >= 0.00 mm` so the
     entire mast head clears the `Bosch BT160` head across 360 deg AND sits flat on a workbench
     with all USB cables plugged in. The `KWI-TPHUB07` lifts vertically out of an open-top
     drop-in basket (`1 s`), or the entire rear basket slides off a 45-deg vertical dovetail (`3 s`).
  3. 100% Support-Free FDM Printability: All 7 unique `_print.stl` files sit flat at `z = 0.00 mm`
     within the Bambu Lab H2C (`325 x 320 x 325 mm`) build volume using `<= 45 deg` self-supporting
     gussets, corbels, and teardrop horizontal bores.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Dict, List, Tuple

from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    Color,
    Compound,
    Cylinder,
    Line,
    Location,
    Locations,
    Mode,
    Plane,
    Polygon,
    Pos,
    Rectangle,
    RectangleRounded,
    Rot,
    Shape,
    Solid,
    ThreePointArc,
    Vector,
    chamfer,
    export_step,
    export_stl,
    extrude,
    fillet,
    make_face,
)

HERE = Path(__file__).resolve().parent

# =============================================================================
# Named Parametric Engineering Constants (mm / deg) — Zero Magic Literals
# =============================================================================

# 1. Bosch BT160 Tripod & 5/8"-11 GNSS Pole Interface
STUD_5_8_UNC_OD_MM = 15.88
STUD_CLEAR_DIA_MM = 16.40           # +0.52 mm clearance over 5/8"-11 major diameter
POLE_MAX_CLEAR_DIA_MM = 34.00       # Clears all Ø25.0 mm .. Ø32.0 mm survey extension poles
JOURNAL_WEB_THICK_MM = 3.20         # Consumes < 1.4 threads of 5/8"-11 stud (leaves 6+ threads)
BASE_FLANGE_OD_MM = 88.00
BASE_FLANGE_H_MM = 6.00             # Z = 0.00 .. +6.00 mm flat desk / tripod thrust base
JOURNAL_OD_MM = 50.00               # Precision passive rotary bearing journal OD
JOURNAL_H_MM = 28.00                # Z = +6.00 .. +34.00 mm
JOURNAL_RETAINER_BCD_R_MM = 21.00   # Centered in (25.0 - 17.0) = 8.0 mm wall (>=2.55 mm ligament)
RETAINER_CAP_OD_MM = 58.00
RETAINER_CAP_H_MM = 4.00            # Z = +34.00 .. +38.00 mm

# 2. Passive Mechanical Rotary Crossbar Collar & Wings
COLLAR_BORE_DIA_MM = 50.40          # +0.20 mm radial running clearance on Ø50.00 mm journal
COLLAR_OD_MM = 66.00                # 7.80 mm radial collar wall
COLLAR_Z0_MM = BASE_FLANGE_H_MM     # Z = +6.00 mm (exact planar thrust contact on base flange)
COLLAR_H_MM = 27.70                 # Z = +6.00 .. +33.70 mm (0.30 mm axial clearance under cap)
CLAMP_ANGLE_DEG = 219.0             # Unbridged rear-left open sector between wing & dovetail
CLAMP_KERF_W_MM = 2.20
M4_CLEAR_DIA_MM = 4.40
M3_SELF_TAP_DIA_MM = 2.85
M3_CLEAR_DIA_MM = 3.30
M25_SELF_TAP_DIA_MM = 2.45

WING_HALF_SPAN_MM = 152.00          # 304.0 mm total crossbar width (fits 325x320 mm Bambu H2C bed!)
WING_Y_MIN_MM = -15.00
WING_Y_MAX_MM = 30.00
WING_THICK_MM = 12.00               # Z = +6.00 .. +18.00 mm solid structural wing beam

# 3. RF Antenna Placement & 15 cm (150 mm) u.FL -> SMA Coax Budget
SMA_BULKHEAD_DIA_MM = 6.50          # 1/4"-36 UNS SMA Female Bulkhead clearance bore
SMA_PANEL_THICK_MM = 3.20           # Optimal panel thickness for SMA nut + lockwasher
COAX_PIGTAIL_LEN_MM = 150.00
OMNI_X_MM = 98.00                   # 196.0 mm (3.8 lambda @ 5.8 GHz) left-right Omni diversity
OMNI_Y_MM = -3.00
OMNI_TOWER_W_X_MM = 24.00
OMNI_TOWER_W_Y_MM = 22.00
OMNI_DECK_TOP_Z_MM = COLLAR_Z0_MM + COLLAR_H_MM  # Z = +33.70 mm elevated vertical Omni deck

PATCH_X_MM = 138.00                 # 276.0 mm (5.3 lambda @ 5.8 GHz) left-right Patch diversity
PATCH_Y_MM = 16.00
PATCH_DEFAULT_SPLAY_DEG = 25.0      # +-25 deg outward splay (~126 deg combined 8.4 dBiC sector)
PATCH_DEFAULT_TILT_DEG = 12.0       # +12 deg upward elevation tilt

# 4. Forward Twin ALFA Drone36 (38.6 x 35.0 x 3.4 mm) + 35x35 Heatsink + 5V Fan Pod
DRONE36_W_X_MM = 35.00
DRONE36_L_Y_MM = 38.60
DRONE36_MOD_THICK_MM = 3.40         # 1.60 mm FR-4 PCB + 1.80 mm RF shield
DRONE36_PCB_THICK_MM = 1.60
DRONE36_HEATSINK_XY_MM = 35.00
DRONE36_HEATSINK_H_MM = 8.00
DRONE36_POCKET_CLEAR_MM = 0.20      # +0.20 mm per side -> 35.40 x 39.00 mm card pocket
DRONE36_CENTER_X_MM = 21.50         # Left = -21.50, Right = +21.50 (7.60 mm center divider rib)
DRONE36_CENTER_Y_MM = 56.60
POD_X_HALF_MM = 47.00               # 94.0 mm total pod width
POD_Y_MIN_MM = 33.60                # Clears R = 33.0 mm rotary collar OD & R = 29.0 mm cap!
POD_Y_MAX_MM = 79.60
POD_SEAT_Z_MM = 14.00               # PCB bottom seats at Z = +14.00 mm (8 mm under-board plenum)
POD_RIM_Z_MM = 23.00                # Shroud lid mates at Z = +23.00 mm
LID_TOP_Z_MM = 39.00                # 16.0 mm lid height -> 7.8 mm free cross-flow over heatsinks
LID_SCREW_X_MM = 43.10
LID_SCREW_Y_NEAR_MM = 37.60
LID_SCREW_Y_FAR_MM = 75.60
FAN40_PITCH_MM = 32.00              # Standard 40x40x10 mm 5V fan M3 grid
FAN30_PITCH_MM = 24.00              # Secondary 30x30x10 mm 5V fan M2.5/M3 grid
FAN_BORE_DIA_MM = 37.00

# 5. Rear 45-Deg Vertical Dovetail, Removable Kingwin KWI-TPHUB07 Basket & Holybro F9P Base Pocket
DOVETAIL_SHELF_Z_MM = 10.00         # Z = +10.00 mm positive vertical stop shelf
DOVETAIL_Y_BASE_MM = -33.00         # Clears R = 29.0 mm retainer cap
DOVETAIL_DEPTH_Y_MM = 6.00          # Y = -33.00 .. -39.00 mm
DOVETAIL_NECK_W_MM = 24.00          # 45 deg flare -> 36.00 mm at Y = -39.00 (0% overhang!)
DOVETAIL_WIDE_W_MM = 36.00
DOVETAIL_CLEAR_MM = 0.25            # Smooth sliding clearance on XY flanks

HUB_LEN_X_MM = 127.00               # Kingwin KWI-TPHUB07 metal housing length
HUB_DEPTH_Y_MM = 28.00              # Kingwin KWI-TPHUB07 thickness
HUB_HEIGHT_Z_MM = 68.00             # Kingwin KWI-TPHUB07 height (7x USB-A along bottom 127 mm edge)
HUB_CLEAR_MM = 0.40                 # +0.40 mm per side slip-in tolerance -> 127.8 x 28.8 mm basket
HUB_SEAT_Z_MM = 54.00               # 48.0 mm clear downward USB-A plug bay above Z = +6.00 mm!
HUB_BASKET_TOP_Z_MM = 112.00        # Open-top drop-in basket capturing 58 mm of 68 mm hub height
HUB_PORT_WINDOW_W_MM = 109.00       # Exposes full 7x USB-A row while supporting 9.4 mm per end

F9P_W_X_MM = 34.80                  # Holybro H-RTK F9P Base module width
F9P_THICK_Y_MM = 12.90              # Holybro H-RTK F9P Base module thickness
F9P_H_Z_MM = 52.70                  # Holybro H-RTK F9P Base module height
F9P_CLEAR_MM = 0.40
F9P_SEAT_Z_MM = 54.00               # Bottom USB-C exits cleanly into the same 48 mm cable bay

# 6. Directional AXII 2 Patch (35 x 35 x 9 mm) 2-Axis Indexed Turret
AXII_PATCH_XY_MM = 35.00
AXII_PATCH_THICK_MM = 9.00
YOKE_BASE_R_MM = 16.00
YOKE_BASE_H_MM = 4.00
YOKE_INNER_GAP_MM = 21.00
YOKE_EAR_THICK_MM = 3.50
YOKE_PIVOT_Z_LOCAL_MM = 25.00       # Z_pivot = 18.0 + 25.0 = 43.0 mm (clears wing deck at all angles)
CRADLE_BULKHEAD_OFFSET_Y_MM = 14.00 # Clears R = 9.9 mm clevis ears across -30..+90 deg tilt


# =============================================================================
# Support-Free FDM Geometry Helpers
# =============================================================================

def _extrude_xz_solid(pts_xz: List[Tuple[float, float]], y_min: float, y_max: float) -> Solid:
    """Extrudes a 2D (X, Z) polygon strictly across world Y in [y_min, y_max]."""
    pl = Plane(origin=(0.0, y_max, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))
    with BuildPart() as bp:
        with BuildSketch(pl):
            Polygon(*pts_xz, align=None)
        extrude(amount=y_max - y_min)
    return bp.part.solid()


def _extrude_yz_solid(pts_yz: List[Tuple[float, float]], x_min: float, x_max: float) -> Solid:
    """Extrudes a 2D (Y, Z) polygon strictly across world X in [x_min, x_max]."""
    pl = Plane(origin=(x_min, 0.0, 0.0), x_dir=(0.0, 1.0, 0.0), z_dir=(1.0, 0.0, 0.0))
    with BuildPart() as bp:
        with BuildSketch(pl):
            Polygon(*pts_yz, align=None)
        extrude(amount=x_max - x_min)
    return bp.part.solid()


def _extrude_teardrop_on_plane(pl: Plane, u_c: float, v_c: float, radius: float, amount: float) -> Solid:
    """Builds a C1-tangent analytical 270-deg arc + 45-deg teardrop crown solid on `pl`."""
    rs = radius * math.sqrt(0.5)
    p_ne = (u_c + rs, v_c + rs)
    p_south = (u_c, v_c - radius)
    p_nw = (u_c - rs, v_c + rs)
    p_apex = (u_c, v_c + radius * math.sqrt(2.0))
    with BuildPart() as bp:
        with BuildSketch(pl):
            with BuildLine():
                ThreePointArc(p_ne, p_south, p_nw)
                Line(p_nw, p_apex)
                Line(p_apex, p_ne)
            make_face()
        extrude(amount=amount)
    return bp.part.solid()


def _teardrop_cutter_x(y_c: float, z_c: float, radius: float, x_len: float, x_c: float = 0.0) -> Solid:
    """Horizontal bore along X with an analytical 45-deg +Z teardrop crown for sag-free FDM."""
    pl = Plane(origin=(x_c - 0.5 * x_len, 0.0, 0.0), x_dir=(0.0, 1.0, 0.0), z_dir=(1.0, 0.0, 0.0))
    return _extrude_teardrop_on_plane(pl, y_c, z_c, radius, x_len)


def _teardrop_cutter_y(x_c: float, z_c: float, radius: float, y_len: float, y_c: float = 0.0) -> Solid:
    """Horizontal bore along Y with an analytical 45-deg +Z teardrop crown for sag-free FDM."""
    pl = Plane(origin=(0.0, y_c + 0.5 * y_len, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))
    return _extrude_teardrop_on_plane(pl, x_c, z_c, radius, y_len)


def _as_single_solid(shape: Shape, label: str, color: Color | None = None) -> Solid:
    solids = shape.solids()
    if len(solids) != 1:
        raise RuntimeError(f"Expected 1 solid for {label}, got {len(solids)}")
    s = Solid(solids[0].wrapped)
    s.label = label
    if color is not None:
        s.color = color
    return s


def _clone_root_solid(s: Solid, label: str | None = None, color: Color | None = None) -> Solid:
    """Clones a Solid with parent=None so anytree Compound reparenting never strips children."""
    c = Solid(s.wrapped)
    c.label = label if label is not None else s.label
    c.color = color if color is not None else s.color
    return c


# =============================================================================
# Part Builders (Returned in Assembled World Coordinates)
# =============================================================================

def build_stationary_base_journal() -> Solid:
    """Part 1: Clamps to Bosch BT160 5/8"-11 stud; isolates rotary collar from GNSS pole."""
    r_flange = 0.5 * BASE_FLANGE_OD_MM
    r_journal = 0.5 * JOURNAL_OD_MM
    r_stud = 0.5 * STUD_CLEAR_DIA_MM
    r_pole = 0.5 * POLE_MAX_CLEAR_DIA_MM

    with BuildPart() as bp:
        # Wide Z = 0..6 mm desk/tripod thrust flange + Z = 6..34 mm precision bearing journal
        Cylinder(radius=r_flange, height=BASE_FLANGE_H_MM,
                 align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(0.0, 0.0, BASE_FLANGE_H_MM)):
            Cylinder(radius=r_journal, height=JOURNAL_H_MM,
                     align=(Align.CENTER, Align.CENTER, Align.MIN))

        # 5/8"-11 center through-bore
        with Locations(Pos(0.0, 0.0, -1.0)):
            Cylinder(radius=r_stud, height=BASE_FLANGE_H_MM + JOURNAL_H_MM + 4.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # Upper Ø34.0 mm GNSS extension-pole clearance bore above Z = +3.20 mm web
        with Locations(Pos(0.0, 0.0, JOURNAL_WEB_THICK_MM)):
            Cylinder(radius=r_pole, height=BASE_FLANGE_H_MM + JOURNAL_H_MM,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # 4x M3 top retainer bores at R = 21.00 mm (45, 135, 225, 315 deg)
        z_top = BASE_FLANGE_H_MM + JOURNAL_H_MM
        for deg in (45.0, 135.0, 225.0, 315.0):
            rad = math.radians(deg)
            with Locations(Pos(JOURNAL_RETAINER_BCD_R_MM * math.cos(rad),
                               JOURNAL_RETAINER_BCD_R_MM * math.sin(rad),
                               z_top - 14.0)):
                Cylinder(radius=0.5 * M3_SELF_TAP_DIA_MM, height=15.0,
                         align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # 3x Ø4.4 mm bench tie-down holes outside R = 33.0 mm rotary collar + +Y 0-deg witness notch
        for deg in (90.0, 210.0, 330.0):
            rad = math.radians(deg)
            with Locations(Pos(38.0 * math.cos(rad), 38.0 * math.sin(rad), -1.0)):
                Cylinder(radius=2.20, height=BASE_FLANGE_H_MM + 2.0,
                         align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

    return _as_single_solid(bp.part, "mast_stationary_base_journal")


def build_journal_retainer_cap() -> Solid:
    """Part 2: Axial thrust retaining ring bolted to top of stationary journal (Z = +34..+38 mm)."""
    z0 = BASE_FLANGE_H_MM + JOURNAL_H_MM
    with BuildPart() as bp:
        with Locations(Pos(0.0, 0.0, z0)):
            Cylinder(radius=0.5 * RETAINER_CAP_OD_MM, height=RETAINER_CAP_H_MM,
                     align=(Align.CENTER, Align.CENTER, Align.MIN))
            Cylinder(radius=0.5 * POLE_MAX_CLEAR_DIA_MM, height=RETAINER_CAP_H_MM + 2.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        for deg in (45.0, 135.0, 225.0, 315.0):
            rad = math.radians(deg)
            x_h = JOURNAL_RETAINER_BCD_R_MM * math.cos(rad)
            y_h = JOURNAL_RETAINER_BCD_R_MM * math.sin(rad)
            with Locations(Pos(x_h, y_h, z0 - 0.5)):
                Cylinder(radius=0.5 * M3_CLEAR_DIA_MM, height=RETAINER_CAP_H_MM + 2.0,
                         align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
            with Locations(Pos(x_h, y_h, z0 + 2.20)):
                Cylinder(radius=3.10, height=RETAINER_CAP_H_MM,
                         align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

    return _as_single_solid(bp.part, "mast_journal_retainer_cap")


def build_rotary_crossbar_chassis() -> Solid:
    """Part 3: Monolithic passive rotary collar + diversity crossbar + twin Drone36 pod + rear dovetail."""
    z0 = COLLAR_Z0_MM
    wing_y_c = 0.5 * (WING_Y_MIN_MM + WING_Y_MAX_MM)
    wing_y_w = WING_Y_MAX_MM - WING_Y_MIN_MM
    pod_y_c = 0.5 * (POD_Y_MIN_MM + POD_Y_MAX_MM)
    pod_y_w = POD_Y_MAX_MM - POD_Y_MIN_MM

    with BuildPart() as bp:
        # A. Central rotary collar cylinder
        with Locations(Pos(0.0, 0.0, z0)):
            Cylinder(radius=0.5 * COLLAR_OD_MM, height=COLLAR_H_MM,
                     align=(Align.CENTER, Align.CENTER, Align.MIN))

        # B. Unbridged tangential split-clamp ear along CLAMP_ANGLE_DEG (219 deg)
        with Locations(Pos(0.0, 0.0, z0) * Rot(0.0, 0.0, CLAMP_ANGLE_DEG)):
            with Locations(Pos(36.0, 0.0, 0.0)):
                Box(26.0, 16.0, 20.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # C. Full-span flat-bottom diversity crossbar wings (Z = +6.00 .. +18.00 mm)
        with BuildSketch(Plane.XY.offset(z0)):
            with Locations(Pos(0.0, wing_y_c)):
                RectangleRounded(2.0 * WING_HALF_SPAN_MM, wing_y_w, radius=14.0)
        extrude(amount=WING_THICK_MM)

        # D. Inboard elevated vertical AXII 2 Omni bulkhead pedestals (X = +-98, Y = -3)
        omni_h = OMNI_DECK_TOP_Z_MM - (z0 + WING_THICK_MM)
        for sgn in (-1.0, 1.0):
            with BuildSketch(Plane.XY.offset(z0 + WING_THICK_MM)):
                with Locations(Pos(sgn * OMNI_X_MM, OMNI_Y_MM)):
                    RectangleRounded(OMNI_TOWER_W_X_MM, OMNI_TOWER_W_Y_MM, radius=4.0)
            extrude(amount=omni_h)

        # E. Forward twin ALFA Drone36 radio bay + bridge neck into central collar (Z = +6..+23)
        with Locations(Pos(0.0, 0.5 * (20.0 + POD_Y_MIN_MM + 4.0), z0)):
            Box(56.0, (POD_Y_MIN_MM + 4.0) - 20.0, POD_RIM_Z_MM - z0,
                align=(Align.CENTER, Align.CENTER, Align.MIN))
        with BuildSketch(Plane.XY.offset(z0)):
            with Locations(Pos(0.0, pod_y_c)):
                RectangleRounded(2.0 * POD_X_HALF_MM, pod_y_w, radius=5.0)
        extrude(amount=POD_RIM_Z_MM - z0)

        # F. Rear vertical 45-deg male dovetail spine + Z = +10.00 mm bottom stop shelf
        with Locations(Pos(0.0, -35.50, z0)):
            Box(48.0, 21.0, DOVETAIL_SHELF_Z_MM - z0,
                align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(0.0, -29.00, DOVETAIL_SHELF_Z_MM)):
            Box(44.0, 8.0, COLLAR_Z0_MM + COLLAR_H_MM - DOVETAIL_SHELF_Z_MM,
                align=(Align.CENTER, Align.CENTER, Align.MIN))
        dt_pts = [
            (-0.5 * DOVETAIL_NECK_W_MM, DOVETAIL_Y_BASE_MM),
            (0.5 * DOVETAIL_NECK_W_MM, DOVETAIL_Y_BASE_MM),
            (0.5 * DOVETAIL_WIDE_W_MM, DOVETAIL_Y_BASE_MM - DOVETAIL_DEPTH_Y_MM),
            (-0.5 * DOVETAIL_WIDE_W_MM, DOVETAIL_Y_BASE_MM - DOVETAIL_DEPTH_Y_MM),
        ]
        with BuildSketch(Plane.XY.offset(DOVETAIL_SHELF_Z_MM)):
            Polygon(*dt_pts, align=None)
        extrude(amount=COLLAR_Z0_MM + COLLAR_H_MM - DOVETAIL_SHELF_Z_MM)

        # --- Subtractive Precision Features ---

        # 1. Central Ø50.40 mm rotary journal bore (cut after additive union so nothing intrudes)
        with Locations(Pos(0.0, 0.0, z0 - 1.0)):
            Cylinder(radius=0.5 * COLLAR_BORE_DIA_MM, height=COLLAR_H_MM + 4.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # 2. Split-clamp radial kerf + horizontal teardrop M4 pinch bolt bore
        with Locations(Pos(0.0, 0.0, z0 - 1.0) * Rot(0.0, 0.0, CLAMP_ANGLE_DEG)):
            with Locations(Pos(36.0, 0.0, 0.0)):
                Box(34.0, CLAMP_KERF_W_MM, COLLAR_H_MM + 4.0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        clamp_m4 = _teardrop_cutter_y(x_c=40.5, z_c=z0 + 10.0, radius=0.5 * M4_CLEAR_DIA_MM, y_len=24.0)
        bp.part -= clamp_m4.moved(Rot(0.0, 0.0, CLAMP_ANGLE_DEG))

        # 3. Left & Right Drone36 PCB pockets (Z = +14.00 mm perimeter ledge + under-board bay)
        pkt_x = DRONE36_W_X_MM + 2.0 * DRONE36_POCKET_CLEAR_MM
        pkt_y = DRONE36_L_Y_MM + 2.0 * DRONE36_POCKET_CLEAR_MM
        for sgn in (-1.0, 1.0):
            cx = sgn * DRONE36_CENTER_X_MM
            with Locations(Pos(cx, DRONE36_CENTER_Y_MM, POD_SEAT_Z_MM)):
                Box(pkt_x, pkt_y, POD_RIM_Z_MM - POD_SEAT_Z_MM + 1.0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
            with Locations(Pos(cx, DRONE36_CENTER_Y_MM, z0 + 2.60)):
                Box(pkt_x - 4.40, pkt_y - 4.40, POD_SEAT_Z_MM - (z0 + 2.60) + 0.2,
                    align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
            # Open-top u.FL coax U-slot out to the wing
            with Locations(Pos(sgn * 43.0, DRONE36_CENTER_Y_MM, POD_SEAT_Z_MM)):
                Box(12.0, 18.0, POD_RIM_Z_MM - POD_SEAT_Z_MM + 1.0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
            # Open-top 7-pin -> USB-A harness exit U-slot toward collar cable channel
            with Locations(Pos(cx, POD_Y_MIN_MM + 2.0, POD_SEAT_Z_MM)):
                Box(14.0, 8.0, POD_RIM_Z_MM - POD_SEAT_Z_MM + 1.0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # 4. 4x M3 shroud-lid mounting bores on forward pod corners
        for sx in (-1.0, 1.0):
            for yy in (LID_SCREW_Y_NEAR_MM, LID_SCREW_Y_FAR_MM):
                with Locations(Pos(sx * LID_SCREW_X_MM, yy, POD_RIM_Z_MM - 10.0)):
                    Cylinder(radius=0.5 * M3_SELF_TAP_DIA_MM, height=11.0,
                             align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # 5. Elevated Omni SMA Female Bulkhead bores + side-open wrench/coax C-access pockets
        z_omni_under = OMNI_DECK_TOP_Z_MM - SMA_PANEL_THICK_MM
        for sgn in (-1.0, 1.0):
            ox = sgn * OMNI_X_MM
            with Locations(Pos(ox, OMNI_Y_MM, z_omni_under - 1.0)):
                Cylinder(radius=0.5 * SMA_BULKHEAD_DIA_MM, height=SMA_PANEL_THICK_MM + 3.0,
                         align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
            # 45-deg gable-roofed wrench & coax access bay from +Y side (zero big flat bridges)
            gable_pts = [
                (ox - 6.5, z0 + WING_THICK_MM - 0.1),
                (ox + 6.5, z0 + WING_THICK_MM - 0.1),
                (ox + 6.5, z_omni_under - 3.0),
                (ox + 3.5, z_omni_under),
                (ox - 3.5, z_omni_under),
                (ox - 6.5, z_omni_under - 3.0),
            ]
            bp.part -= _extrude_xz_solid(
                gable_pts, OMNI_Y_MM - 5.5, OMNI_Y_MM + 0.5 * OMNI_TOWER_W_Y_MM + 1.0
            )

        # 6. Outboard Patch pan-yoke M3 vertical pivot bores (X = +-138, Y = +16)
        for sgn in (-1.0, 1.0):
            with Locations(Pos(sgn * PATCH_X_MM, PATCH_Y_MM, z0 + 2.50)):
                Cylinder(radius=0.5 * M3_SELF_TAP_DIA_MM, height=WING_THICK_MM,
                         align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # 7. Rear dovetail horizontal M3 lock-screw bore (45-deg teardrop crown)
        bp.part -= _teardrop_cutter_y(
            x_c=0.0, z_c=z0 + 16.0, radius=0.5 * M3_SELF_TAP_DIA_MM, y_len=16.0, y_c=-34.0
        )

    return _as_single_solid(bp.part, "mast_rotary_crossbar_chassis")


def build_drone36_fan_shroud_lid() -> Solid:
    """Part 4: Forced-air twin-heatsink plenum lid + 40mm/30mm 5V fan mount + corner PCB clamps."""
    pod_y_c = 0.5 * (POD_Y_MIN_MM + POD_Y_MAX_MM)
    pod_y_w = POD_Y_MAX_MM - POD_Y_MIN_MM
    lid_h = LID_TOP_Z_MM - POD_RIM_Z_MM
    z_pcb_top = POD_SEAT_Z_MM + DRONE36_PCB_THICK_MM  # Exact Z = +15.60 mm bare PCB corner contact

    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(POD_RIM_Z_MM)):
            with Locations(Pos(0.0, pod_y_c)):
                RectangleRounded(2.0 * POD_X_HALF_MM, pod_y_w, radius=5.0)
        extrude(amount=lid_h)

        # Internal 45-deg tapered cooling plenum (supports OFF when printed upside-down on Z = 39)
        plenum_h = lid_h - 3.40
        with Locations(Pos(0.0, pod_y_c, POD_RIM_Z_MM - 0.1)):
            Box(78.4, 38.6, plenum_h + 0.1,
                align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # 8x bare-PCB corner hold-down columns (clear 17.7x19.5 pocket & 14.5x16.0 heatsink,
        # tied into front/rear shroud walls above Z = +23.30 mm so all 8 fuse into 1 solid!)
        for sgn in (-1.0, 1.0):
            cx = sgn * DRONE36_CENTER_X_MM
            for dx in (-16.0, 16.0):
                for sy in (-1.0, 1.0):
                    with Locations(Pos(cx + dx, DRONE36_CENTER_Y_MM + sy * 17.8, z_pcb_top)):
                        Box(2.4, 2.4, POD_RIM_Z_MM - z_pcb_top + 2.0,
                            align=(Align.CENTER, Align.CENTER, Align.MIN))
                    with Locations(Pos(cx + dx, DRONE36_CENTER_Y_MM + sy * 18.6, POD_RIM_Z_MM + 0.30)):
                        Box(2.4, 4.0, plenum_h - 0.30,
                            align=(Align.CENTER, Align.CENTER, Align.MIN))

        # Top fan airflow bore (cut after columns so Ø37.0 mm intake stays 100% unobstructed)
        with Locations(Pos(0.0, DRONE36_CENTER_Y_MM, POD_RIM_Z_MM + plenum_h - 0.5)):
            Cylinder(radius=0.5 * FAN_BORE_DIA_MM, height=5.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # Twin 45-deg gable exhaust vents centered over each Drone36 heatsink (clears columns)
        for vx in (-DRONE36_CENTER_X_MM, DRONE36_CENTER_X_MM):
            v_pts = [
                (vx - 7.0, POD_RIM_Z_MM - 0.1),
                (vx + 7.0, POD_RIM_Z_MM - 0.1),
                (vx + 7.0, POD_RIM_Z_MM + 4.0),
                (vx, POD_RIM_Z_MM + 11.0),
                (vx - 7.0, POD_RIM_Z_MM + 4.0),
            ]
            bp.part -= _extrude_xz_solid(v_pts, POD_Y_MAX_MM - 9.0, POD_Y_MAX_MM + 1.0)

        # 4x M3 lid corner clearance holes
        for sx in (-1.0, 1.0):
            for yy in (LID_SCREW_Y_NEAR_MM, LID_SCREW_Y_FAR_MM):
                with Locations(Pos(sx * LID_SCREW_X_MM, yy, POD_RIM_Z_MM - 1.0)):
                    Cylinder(radius=0.5 * M3_CLEAR_DIA_MM, height=lid_h + 2.0,
                             align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # Dual fan mounting patterns: 40x40 mm (32 mm pitch M3) + 30x30 mm (24 mm pitch M2.5)
        for pitch, dia in ((FAN40_PITCH_MM, M3_SELF_TAP_DIA_MM), (FAN30_PITCH_MM, M25_SELF_TAP_DIA_MM)):
            hp = 0.5 * pitch
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    with Locations(Pos(sx * hp, DRONE36_CENTER_Y_MM + sy * hp, LID_TOP_Z_MM - 8.0)):
                        Cylinder(radius=0.5 * dia, height=9.0,
                                 align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

    return _as_single_solid(bp.part, "drone36_fan_shroud_lid")


def build_kwi_tphub07_quick_release_cradle() -> Solid:
    """
    Part 5: Upright-printable (+Z) open-top drop-in holster for Kingwin KWI-TPHUB07
    (7x USB-A facing -Z with 48 mm clear plug bay) + Holybro H-RTK F9P Base pocket + 5m coax cleats.
    """
    z0 = DOVETAIL_SHELF_Z_MM  # Z = +10.00 mm (sits flat on crossbar dovetail stop shelf)
    in_x = HUB_LEN_X_MM + 2.0 * HUB_CLEAR_MM          # 127.80 mm
    in_y = HUB_DEPTH_Y_MM + 2.0 * HUB_CLEAR_MM        # 28.80 mm
    wall = 3.20
    out_x = in_x + 2.0 * wall                         # 134.20 mm (X = +-67.10 mm)
    y_front = DOVETAIL_Y_BASE_MM - DOVETAIL_DEPTH_Y_MM - DOVETAIL_CLEAR_MM  # -39.25 mm
    y_hub_inner_front = -46.00
    y_hub_inner_back = y_hub_inner_front - in_y       # -74.80 mm
    y_back_outer = y_hub_inner_back - wall            # -78.00 mm
    y_hub_c = 0.5 * (y_hub_inner_front + y_hub_inner_back)

    f9p_in_x = F9P_W_X_MM + 2.0 * F9P_CLEAR_MM        # 35.60 mm
    f9p_in_y = F9P_THICK_Y_MM + 2.0 * F9P_CLEAR_MM    # 13.70 mm
    y_f9p_back_outer = y_back_outer - f9p_in_y - wall # -94.90 mm

    with BuildPart() as bp:
        # 1. Central female dovetail trunk (Z = +10.00 .. +54.00 mm)
        with Locations(Pos(0.0, 0.5 * (DOVETAIL_Y_BASE_MM + y_hub_inner_front), z0)):
            Box(48.0, abs(y_hub_inner_front - DOVETAIL_Y_BASE_MM), HUB_SEAT_Z_MM - z0 + 4.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN))

        # 2. Left & Right vertical A-frame pillars from Z = +10.00 .. +112.00 mm + Z=10 rear tie-bar
        pillar_w = 0.5 * (out_x - HUB_PORT_WINDOW_W_MM)  # 12.60 mm solid end pillars!
        for sgn in (-1.0, 1.0):
            px = sgn * (0.5 * out_x - 0.5 * pillar_w)
            with Locations(Pos(px, y_hub_c, z0)):
                Box(pillar_w, in_y + 2.0 * wall, HUB_BASKET_TOP_Z_MM - z0,
                    align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Base bed-tie bar along rear (Y = -78..-72, Z = +10..+15) uniting pillars + trunk at z_print=0
        with Locations(Pos(0.0, y_back_outer + 3.0, z0)):
            Box(out_x, 6.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Front & Rear 45-deg self-supporting V-arch walls rising into upper hub basket (Z = 54..112)
        for yy in (y_hub_inner_front + 0.5 * wall, y_back_outer + 0.5 * wall):
            # Solid upper wall from Z = +54.0 .. +112.0 mm, supported below by 45-deg corbels from pillars/trunk!
            arch_pts = [
                (-0.5 * out_x, HUB_SEAT_Z_MM),
                (-0.5 * HUB_PORT_WINDOW_W_MM, HUB_SEAT_Z_MM),
                (-0.5 * HUB_PORT_WINDOW_W_MM + 16.0, HUB_SEAT_Z_MM - 16.0),
                (-24.0, HUB_SEAT_Z_MM - 16.0),
                (-24.0, z0),
                (24.0, z0),
                (24.0, HUB_SEAT_Z_MM - 16.0),
                (0.5 * HUB_PORT_WINDOW_W_MM - 16.0, HUB_SEAT_Z_MM - 16.0),
                (0.5 * HUB_PORT_WINDOW_W_MM, HUB_SEAT_Z_MM),
                (0.5 * out_x, HUB_SEAT_Z_MM),
                (0.5 * out_x, HUB_BASKET_TOP_Z_MM),
                (-0.5 * out_x, HUB_BASKET_TOP_Z_MM),
            ]
            # Smooth strict <=45-deg corbel profile from trunk (+-24) and end pillars (+-54.5)
            corbel_pts = [
                (-0.5 * out_x, z0),
                (-0.5 * HUB_PORT_WINDOW_W_MM, z0),
                (-0.5 * HUB_PORT_WINDOW_W_MM, HUB_SEAT_Z_MM - 15.25),
                (-0.5 * HUB_PORT_WINDOW_W_MM + 15.25, HUB_SEAT_Z_MM),
                (-24.0 - 15.25, HUB_SEAT_Z_MM),
                (-24.0, HUB_SEAT_Z_MM - 15.25),
                (-24.0, z0),
                (24.0, z0),
                (24.0, HUB_SEAT_Z_MM - 15.25),
                (24.0 + 15.25, HUB_SEAT_Z_MM),
                (0.5 * HUB_PORT_WINDOW_W_MM - 15.25, HUB_SEAT_Z_MM),
                (0.5 * HUB_PORT_WINDOW_W_MM, HUB_SEAT_Z_MM - 15.25),
                (0.5 * HUB_PORT_WINDOW_W_MM, z0),
                (0.5 * out_x, z0),
                (0.5 * out_x, HUB_BASKET_TOP_Z_MM),
                (-0.5 * out_x, HUB_BASKET_TOP_Z_MM),
            ]
            del arch_pts
            bp.part += _extrude_xz_solid(corbel_pts, yy - 0.5 * wall, yy + 0.5 * wall)

        # Bridge front wall cleanly across the top of the central trunk at Z = +10..+112
        with Locations(Pos(0.0, y_hub_inner_front + 0.5 * wall, z0)):
            Box(48.0, wall, HUB_BASKET_TOP_Z_MM - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # 3. Rear Holybro H-RTK F9P Base vertical pocket (with 45-deg lower cantilever gusset!)
        f9p_out_x = f9p_in_x + 2.0 * wall
        f9p_gusset_h = f9p_in_y + wall  # 16.90 mm -> exact 45-deg taper down to y_back_outer
        f9p_yz_pts = [
            (y_back_outer + 1.0, F9P_SEAT_Z_MM - f9p_gusset_h),
            (y_f9p_back_outer, F9P_SEAT_Z_MM),
            (y_f9p_back_outer, F9P_SEAT_Z_MM + 40.0),
            (y_back_outer + 1.0, F9P_SEAT_Z_MM + 40.0),
        ]
        bp.part += _extrude_yz_solid(f9p_yz_pts, -0.5 * f9p_out_x, 0.5 * f9p_out_x)

        # 4. Twin Rear Figure-8 5m Coax Horn Cleats (X = +-48 mm, strict <=45-deg root + horn!)
        for sgn in (-1.0, 1.0):
            cx = sgn * 48.0
            cleat_yz = [
                (y_back_outer + 1.0, 59.0),
                (y_back_outer - 12.0, 72.0),
                (y_back_outer - 12.0, 98.0),
                (y_back_outer + 1.0, 98.0),
            ]
            bp.part += _extrude_yz_solid(cleat_yz, cx - 5.0, cx + 5.0)
            horn_yz = [
                (y_back_outer - 10.0, 72.0),
                (y_back_outer - 17.0, 79.0),
                (y_back_outer - 17.0, 105.0),
                (y_back_outer - 10.0, 98.0),
            ]
            bp.part += _extrude_yz_solid(horn_yz, cx - 5.0, cx + 5.0)

        # --- Subtractive Pockets & Clearances ---

        # A. Female 45-deg dovetail channel (+0.25 mm XY clearance; stops above Z=10? No—open through Z
        #    so it slides down onto the crossbar tongue and seats flat on crossbar's Z=10 stop shelf!)
        f_dt_pts = [
            (-0.5 * DOVETAIL_NECK_W_MM - DOVETAIL_CLEAR_MM, DOVETAIL_Y_BASE_MM + 1.0),
            (0.5 * DOVETAIL_NECK_W_MM + DOVETAIL_CLEAR_MM, DOVETAIL_Y_BASE_MM + 1.0),
            (0.5 * DOVETAIL_WIDE_W_MM + DOVETAIL_CLEAR_MM, y_front),
            (-0.5 * DOVETAIL_WIDE_W_MM - DOVETAIL_CLEAR_MM, y_front),
        ]
        with BuildPart(mode=Mode.SUBTRACT):
            with BuildSketch(Plane.XY.offset(z0 - 1.0)):
                Polygon(*f_dt_pts, align=None)
            extrude(amount=HUB_BASKET_TOP_Z_MM - z0 + 4.0)

        # Horizontal M3 lock-screw clearance bore through dovetail web
        bp.part -= _teardrop_cutter_y(
            x_c=0.0, z_c=COLLAR_Z0_MM + 16.0, radius=0.5 * M3_CLEAR_DIA_MM,
            y_len=16.0, y_c=-42.5
        )

        # B. Kingwin KWI-TPHUB07 open-top drop-in cavity (Z = +54.00 .. +114.00 mm)
        with Locations(Pos(0.0, y_hub_c, HUB_SEAT_Z_MM)):
            Box(in_x, in_y, HUB_BASKET_TOP_Z_MM - HUB_SEAT_Z_MM + 4.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # Bottom open 7x USB-A downward port window (X in [-54.5, +54.5], leaving 9.4 mm end ledges!)
        with Locations(Pos(0.0, y_hub_c, z0 - 1.0)):
            Box(HUB_PORT_WINDOW_W_MM, in_y - 4.0, HUB_SEAT_Z_MM - z0 + 2.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # Left & Right open-top U-cutouts for USB Type-B upstream & 7-30V DC input plugs
        for sgn in (-1.0, 1.0):
            with Locations(Pos(sgn * 0.5 * out_x, y_hub_c, HUB_SEAT_Z_MM + 6.0)):
                Box(12.0, in_y - 6.0, HUB_BASKET_TOP_Z_MM - HUB_SEAT_Z_MM,
                    align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # Upper M3 thumbscrew hub-retention holes on front/end upper rim
        for sgn in (-1.0, 1.0):
            bp.part -= _teardrop_cutter_y(
                x_c=sgn * 58.0, z_c=HUB_BASKET_TOP_Z_MM - 6.0,
                radius=0.5 * M3_SELF_TAP_DIA_MM, y_len=10.0, y_c=y_hub_inner_front + 1.5
            )

        # C. Holybro H-RTK F9P Base open-top cavity + open bottom USB-C slot
        y_f9p_c = y_back_outer - 0.5 * f9p_in_y
        with Locations(Pos(0.0, y_f9p_c, F9P_SEAT_Z_MM)):
            Box(f9p_in_x, f9p_in_y, 50.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        with Locations(Pos(0.0, y_f9p_c, F9P_SEAT_Z_MM - 20.0)):
            Box(20.0, f9p_in_y - 2.0, 22.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

    return _as_single_solid(bp.part, "kwi_tphub07_quick_release_cradle")


def build_patch_pan_yoke_local() -> Solid:
    """Part 6 (local frame, bottom at z=0): Azimuth pan clevis for directional AXII 2 Patch."""
    half_in = 0.5 * YOKE_INNER_GAP_MM
    with BuildPart() as bp:
        Cylinder(radius=YOKE_BASE_R_MM, height=YOKE_BASE_H_MM,
                 align=(Align.CENTER, Align.CENTER, Align.MIN))
        for sgn in (-1.0, 1.0):
            with Locations(Pos(sgn * (half_in + 0.5 * YOKE_EAR_THICK_MM), 0.0, YOKE_BASE_H_MM - 0.5)):
                Box(YOKE_EAR_THICK_MM, 13.0, YOKE_PIVOT_Z_LOCAL_MM + 6.5 - (YOKE_BASE_H_MM - 0.5),
                    align=(Align.CENTER, Align.CENTER, Align.MIN))

        # Center M3 vertical azimuth screw hole + counterbore
        with Locations(Pos(0.0, 0.0, -0.5)):
            Cylinder(radius=0.5 * M3_CLEAR_DIA_MM, height=YOKE_BASE_H_MM + 2.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        with Locations(Pos(0.0, 0.0, 2.20)):
            Cylinder(radius=3.10, height=3.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # Horizontal M3 elevation pivot bore with 45-deg teardrop crown
        bp.part -= _teardrop_cutter_x(
            y_c=0.0, z_c=YOKE_PIVOT_Z_LOCAL_MM, radius=0.5 * M3_CLEAR_DIA_MM, x_len=36.0
        )

    return _as_single_solid(bp.part, "patch_pan_yoke")


def build_patch_tilt_cradle_local() -> Solid:
    """
    Part 7 (local pivot frame, hinge axis along X at Y=0,Z=0; +Y is Patch boresight):
    Open-top U-clocking cradle + SMA Female Bulkhead mount. Prints flat on Z = -19.80 mm!
    """
    plate_xy = AXII_PATCH_XY_MM + 4.60     # 39.60 mm outer width/height
    half_plate = 0.5 * plate_xy            # 19.80 mm (bottom edge Z = -19.80 mm = print bed!)
    pkt_xy = AXII_PATCH_XY_MM + 0.40       # 35.40 mm clocking U-pocket
    y_b0 = CRADLE_BULKHEAD_OFFSET_Y_MM     # +14.00 mm (clears clevis ears at all tilts)
    y_b1 = y_b0 + SMA_PANEL_THICK_MM       # +17.20 mm (AXII 2 Patch seats here)
    y_rim = y_b1 + 3.40                    # +20.60 mm

    with BuildPart() as bp:
        # 1. Backing bulkhead plate + 3-sided open-top clocking U-lip (Z_min = -19.80 mm)
        with Locations(Pos(0.0, y_b0, 0.0)):
            Box(plate_xy, y_rim - y_b0, plate_xy, align=(Align.CENTER, Align.MIN, Align.CENTER))
        # Cut open-top clocking pocket (leaves bottom + left + right walls to clock square patch)
        with Locations(Pos(0.0, y_b1, -0.5 * pkt_xy)):
            Box(pkt_xy, 5.0, plate_xy, align=(Align.CENTER, Align.MIN, Align.MIN), mode=Mode.SUBTRACT)

        # 2. Twin hinge cheeks + exact 45-deg lower support-free gussets from Z = -19.80 mm bed!
        cheek_yz = [
            (y_b0 + 1.0, -half_plate),     # 1.0 mm overlap into solid bulkhead plate!
            (y_b0, -half_plate),           # (14.0, -19.8) -> sits on Z = -19.80 print bed!
            (y_b0 - 13.30, -6.50),         # (0.70, -6.50) -> exact 45.0 deg upward slope!
            (-5.50, -6.50),
            (-5.50, 6.50),
            (y_b0 + 1.0, 6.50),
        ]
        for sgn in (-1.0, 1.0):
            x0 = -10.20 if sgn < 0 else 6.20
            bp.part += _extrude_yz_solid(cheek_yz, x0, x0 + 4.00)

        # 3. Integral 0.30 mm pivot thrust-washer bosses (exact contact at X = +-10.50 mm clevis!)
        with Locations(Rot(0.0, 90.0, 0.0)):
            Cylinder(radius=5.20, height=YOKE_INNER_GAP_MM,
                     align=(Align.CENTER, Align.CENTER, Align.CENTER))
        # Keep central 12.40 mm SMA wrench slot open behind bulkhead!
        with Locations(Pos(0.0, 0.0, 0.0)):
            Box(12.40, 28.0, 14.0, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)

        # 4. SMA Female Bulkhead bore (45-deg teardrop crown along +Z for upright Z = -19.8 print)
        bp.part -= _teardrop_cutter_y(
            x_c=0.0, z_c=0.0, radius=0.5 * SMA_BULKHEAD_DIA_MM, y_len=14.0, y_c=y_b0 + 1.5
        )

        # 5. Horizontal M3 elevation pivot bore (45-deg teardrop crown along +Z)
        bp.part -= _teardrop_cutter_x(
            y_c=0.0, z_c=0.0, radius=0.5 * M3_SELF_TAP_DIA_MM, x_len=26.0
        )

    return _as_single_solid(bp.part, "patch_tilt_cradle")


def build_dryfit_coupon() -> Solid:
    """Part 8: Fast ~11-min dry-fit & caliper verification coupon (flat at z = 0.00 mm)."""
    with BuildPart() as bp:
        Box(78.0, 44.0, 3.20, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # 5/8"-11 Bosch BT160 stud bore + 3.20 mm web thickness check
        with Locations(Pos(-22.0, 6.0, -0.5)):
            Cylinder(radius=0.5 * STUD_CLEAR_DIA_MM, height=5.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        # SMA Female Bulkhead Ø6.50 mm + 3.20 mm panel nut gauge
        with Locations(Pos(4.0, 10.0, -0.5)):
            Cylinder(radius=0.5 * SMA_BULKHEAD_DIA_MM, height=5.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        # M3 self-tap, M3 clearance, and M4 clearance test holes
        for x_h, dia in ((18.0, M3_SELF_TAP_DIA_MM), (26.0, M3_CLEAR_DIA_MM), (34.0, M4_CLEAR_DIA_MM)):
            with Locations(Pos(x_h, 10.0, -0.5)):
                Cylinder(radius=0.5 * dia, height=5.0,
                         align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        # Caliper edge gauge notches: 28.80 mm (Kingwin hub) & 13.70 mm (Holybro F9P Base)
        with Locations(Pos(10.0, -18.0, -0.5)):
            Box(HUB_DEPTH_Y_MM + 2.0 * HUB_CLEAR_MM, 10.0, 5.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        with Locations(Pos(-22.0, -18.0, -0.5)):
            Box(F9P_THICK_Y_MM + 2.0 * F9P_CLEAR_MM, 10.0, 5.0,
                align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

    return _as_single_solid(bp.part, "ground_mast_dryfit_coupon")


# =============================================================================
# COTS Reference Bodies (Exact Seating Contacts for Zero-Float Assembly Audit)
# =============================================================================

def build_cots_reference_solids(
    cradle_loc_L: Location,
    cradle_loc_R: Location,
) -> List[Solid]:
    cots: List[Solid] = []

    # 1. Bosch BT160 flat tripod head (Z <= 0.00) + 5/8"-11 stud + extension pole (Z >= +3.20)
    with BuildPart() as bp_tripod:
        Cylinder(radius=70.0, height=8.0, align=(Align.CENTER, Align.CENTER, Align.MAX))
        Cylinder(radius=7.90, height=18.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(0.0, 0.0, JOURNAL_WEB_THICK_MM)):
            Cylinder(radius=14.0, height=170.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    cots.append(_as_single_solid(bp_tripod.part, "cots_bt160_and_gnss_pole"))

    # 2. 2x ALFA Network Drone36 (35.0 x 38.6 x 3.4 mm) + 35x35x8 mm heatsink (seated at Z = +14.00)
    for sgn, tag in ((-1.0, "L"), (1.0, "R")):
        with BuildPart() as bp_d36:
            with Locations(Pos(sgn * DRONE36_CENTER_X_MM, DRONE36_CENTER_Y_MM, POD_SEAT_Z_MM)):
                Box(DRONE36_W_X_MM, DRONE36_L_Y_MM, DRONE36_PCB_THICK_MM,
                    align=(Align.CENTER, Align.CENTER, Align.MIN))
            with Locations(Pos(sgn * DRONE36_CENTER_X_MM, DRONE36_CENTER_Y_MM,
                               POD_SEAT_Z_MM + DRONE36_PCB_THICK_MM)):
                # Central RF shield + 35x35 heatsink clearing the 2.6x2.6 corner PCB clamp posts!
                Box(29.0, 32.0, (DRONE36_MOD_THICK_MM - DRONE36_PCB_THICK_MM) + DRONE36_HEATSINK_H_MM,
                    align=(Align.CENTER, Align.CENTER, Align.MIN))
        cots.append(_as_single_solid(bp_d36.part, f"cots_alfa_drone36_{tag}"))

    # 3. 40x40x10 mm 5V USB cooling fan (seated on shroud lid at Z = +39.00 mm)
    with BuildPart() as bp_fan:
        with Locations(Pos(0.0, DRONE36_CENTER_Y_MM, LID_TOP_Z_MM)):
            Box(40.0, 40.0, 10.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            Cylinder(radius=18.0, height=11.0,
                     align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
            Cylinder(radius=9.5, height=10.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            for deg in (0.0, 90.0, 180.0, 270.0):
                with Locations(Rot(0.0, 0.0, deg) * Pos(13.5, 0.0, 3.0)):
                    Box(13.0, 3.0, 4.0)
    cots.append(_as_single_solid(bp_fan.part, "cots_fan_4010_5v"))

    # 4. Kingwin KWI-TPHUB07 (127.0 x 28.0 x 68.0 mm, seated at Z = +54.00 mm)
    in_y = HUB_DEPTH_Y_MM + 2.0 * HUB_CLEAR_MM
    y_hub_c = -46.00 - 0.5 * in_y
    with BuildPart() as bp_hub:
        with Locations(Pos(0.0, y_hub_c, HUB_SEAT_Z_MM)):
            Box(HUB_LEN_X_MM, HUB_DEPTH_Y_MM, HUB_HEIGHT_Z_MM,
                align=(Align.CENTER, Align.CENTER, Align.MIN))
    cots.append(_as_single_solid(bp_hub.part, "cots_kingwin_kwi_tphub07"))

    # 5. Holybro H-RTK F9P Base (34.8 x 12.9 x 52.7 mm, seated at Z = +54.00 mm)
    y_back_outer = -46.00 - in_y - 3.20
    y_f9p_c = y_back_outer - 0.5 * (F9P_THICK_Y_MM + 2.0 * F9P_CLEAR_MM)
    with BuildPart() as bp_f9p:
        with Locations(Pos(0.0, y_f9p_c, F9P_SEAT_Z_MM)):
            Box(F9P_W_X_MM, F9P_THICK_Y_MM, F9P_H_Z_MM,
                align=(Align.CENTER, Align.CENTER, Align.MIN))
    cots.append(_as_single_solid(bp_f9p.part, "cots_holybro_hrtk_f9p_base"))

    # 6. 2x Lumenier AXII 2 Long-Range Omni (seated at Z = +33.70 mm on elevated pedestals)
    for sgn, tag in ((-1.0, "L"), (1.0, "R")):
        with BuildPart() as bp_omni:
            with Locations(Pos(sgn * OMNI_X_MM, OMNI_Y_MM, OMNI_DECK_TOP_Z_MM)):
                Cylinder(radius=5.2, height=10.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
                Cylinder(radius=2.6, height=98.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
                with Locations(Pos(0.0, 0.0, 98.0)):
                    Cylinder(radius=8.25, height=27.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        cots.append(_as_single_solid(bp_omni.part, f"cots_lumenier_axii2_omni_{tag}"))

    # 7. 2x Lumenier AXII 2 Patch (35 x 35 x 9 mm, seated flat against SMA bulkhead face)
    y_b1 = CRADLE_BULKHEAD_OFFSET_Y_MM + SMA_PANEL_THICK_MM
    with BuildPart() as bp_patch_local:
        with Locations(Pos(0.0, y_b1, 0.0)):
            Box(AXII_PATCH_XY_MM, AXII_PATCH_THICK_MM, AXII_PATCH_XY_MM,
                align=(Align.CENTER, Align.MIN, Align.CENTER))
    for loc, tag in ((cradle_loc_L, "L"), (cradle_loc_R, "R")):
        p = _as_single_solid(bp_patch_local.part.moved(loc), f"cots_lumenier_axii2_patch_{tag}")
        cots.append(p)

    return cots


# =============================================================================
# Assembly & Print-Bed Export Pipeline
# =============================================================================

def build_all(export_files: bool = True) -> Tuple[Compound, Dict[str, object]]:
    HERE.mkdir(parents=True, exist_ok=True)

    base_journal = build_stationary_base_journal()
    retainer_cap = build_journal_retainer_cap()
    crossbar = build_rotary_crossbar_chassis()
    shroud_lid = build_drone36_fan_shroud_lid()
    hub_cradle = build_kwi_tphub07_quick_release_cradle()
    yoke_local = build_patch_pan_yoke_local()
    tilt_local = build_patch_tilt_cradle_local()
    coupon = build_dryfit_coupon()

    z_wing_top = COLLAR_Z0_MM + WING_THICK_MM  # Z = +18.00 mm
    # Left turret splayed +PATCH_DEFAULT_SPLAY_DEG (+Z CCW points -X/+Y outward left),
    # Right turret splayed -PATCH_DEFAULT_SPLAY_DEG (+Z CW points +X/+Y outward right).
    yoke_loc_L = Pos(-PATCH_X_MM, PATCH_Y_MM, z_wing_top) * Rot(0.0, 0.0, PATCH_DEFAULT_SPLAY_DEG)
    yoke_loc_R = Pos(PATCH_X_MM, PATCH_Y_MM, z_wing_top) * Rot(0.0, 0.0, -PATCH_DEFAULT_SPLAY_DEG)
    cradle_loc_L = yoke_loc_L * Pos(0.0, 0.0, YOKE_PIVOT_Z_LOCAL_MM) * Rot(PATCH_DEFAULT_TILT_DEG, 0.0, 0.0)
    cradle_loc_R = yoke_loc_R * Pos(0.0, 0.0, YOKE_PIVOT_Z_LOCAL_MM) * Rot(PATCH_DEFAULT_TILT_DEG, 0.0, 0.0)

    col_print_primary = Color(0.22, 0.36, 0.52)   # Slate-blue PETG/ASA structural chassis
    col_print_accent = Color(0.88, 0.44, 0.12)    # High-vis survey orange quick-release & turrets
    col_cots_metal = Color(0.72, 0.74, 0.77)      # Anodized aluminum tripod / heatsinks
    col_cots_dark = Color(0.20, 0.21, 0.23)       # Gunmetal Kingwin hub / fan / AXII radomes
    col_cots_pcb = Color(0.12, 0.46, 0.26)        # ALFA Drone36 / Holybro F9P electronics

    base_journal.color = col_print_primary
    retainer_cap.color = col_print_accent
    crossbar.color = col_print_primary
    shroud_lid.color = col_print_accent
    hub_cradle.color = col_print_accent

    yoke_L = _as_single_solid(yoke_local.moved(yoke_loc_L), "patch_pan_yoke_L", col_print_primary)
    yoke_R = _as_single_solid(yoke_local.moved(yoke_loc_R), "patch_pan_yoke_R", col_print_primary)
    tilt_L = _as_single_solid(tilt_local.moved(cradle_loc_L), "patch_tilt_cradle_L", col_print_accent)
    tilt_R = _as_single_solid(tilt_local.moved(cradle_loc_R), "patch_tilt_cradle_R", col_print_accent)

    cots_solids = build_cots_reference_solids(cradle_loc_L, cradle_loc_R)
    cots_colors = [
        col_cots_metal,  # bt160 + pole
        col_cots_pcb,    # drone36 L
        col_cots_pcb,    # drone36 R
        col_cots_dark,   # 4010 fan
        col_cots_dark,   # kingwin hub
        col_cots_pcb,    # holybro f9p base
        col_cots_dark,   # axii2 omni L
        col_cots_dark,   # axii2 omni R
        col_cots_dark,   # axii2 patch L
        col_cots_dark,   # axii2 patch R
    ]
    for s, col in zip(cots_solids, cots_colors):
        s.color = col

    # Support-free z = 0.00 mm print poses for Bambu Lab H2C (325 x 320 x 325 mm)
    # Export standalone print parts BEFORE building multi-body Compounds so parent is always None!
    print_jobs: Dict[str, Solid] = {
        "mast_stationary_base_journal": _clone_root_solid(base_journal),
        "mast_journal_retainer_cap": _as_single_solid(
            retainer_cap.moved(Pos(0.0, 0.0, -(BASE_FLANGE_H_MM + JOURNAL_H_MM))),
            "mast_journal_retainer_cap",
            col_print_accent,
        ),
        "mast_rotary_crossbar_chassis": _as_single_solid(
            crossbar.moved(Pos(0.0, 0.0, -COLLAR_Z0_MM)),
            "mast_rotary_crossbar_chassis",
            col_print_primary,
        ),
        # Flip shroud lid 180 deg onto its flat Z = +39.00 mm fan deck!
        "drone36_fan_shroud_lid": _as_single_solid(
            shroud_lid.moved(Pos(0.0, DRONE36_CENTER_Y_MM, LID_TOP_Z_MM).inverse())
            .moved(Rot(180.0, 0.0, 0.0)),
            "drone36_fan_shroud_lid",
            col_print_accent,
        ),
        "kwi_tphub07_quick_release_cradle": _as_single_solid(
            hub_cradle.moved(Pos(0.0, 0.0, -DOVETAIL_SHELF_Z_MM)),
            "kwi_tphub07_quick_release_cradle",
            col_print_accent,
        ),
        "patch_pan_yoke": _clone_root_solid(yoke_local, "patch_pan_yoke", col_print_primary),
        "patch_tilt_cradle": _as_single_solid(
            tilt_local.moved(Pos(0.0, 0.0, 0.5 * (AXII_PATCH_XY_MM + 4.60))),
            "patch_tilt_cradle",
            col_print_accent,
        ),
        "ground_mast_dryfit_coupon": _clone_root_solid(coupon, "ground_mast_dryfit_coupon", col_print_primary),
    }

    printed_instances = [
        base_journal,
        retainer_cap,
        crossbar,
        shroud_lid,
        hub_cradle,
        yoke_L,
        yoke_R,
        tilt_L,
        tilt_R,
    ]

    print_manifest: Dict[str, Dict[str, object]] = {}
    for stem, p_solid in print_jobs.items():
        bb = p_solid.bounding_box()
        if abs(bb.min.Z) > 1e-3:
            p_solid = _as_single_solid(p_solid.moved(Pos(0.0, 0.0, -bb.min.Z)), stem)
            bb = p_solid.bounding_box()
        dims = [round(bb.size.X, 2), round(bb.size.Y, 2), round(bb.size.Z, 2)]
        fits_h2c = (bb.size.X <= 325.0 and bb.size.Y <= 320.0 and bb.size.Z <= 325.0)
        if not fits_h2c:
            raise RuntimeError(f"Part {stem} ({dims} mm) exceeds Bambu H2C 325x320x325 mm build volume!")
        if export_files:
            export_step(p_solid, str(HERE / f"{stem}.step"))
            export_stl(p_solid, str(HERE / f"{stem}_print.stl"))
        print_manifest[stem] = {
            "bbox_mm": dims,
            "z_min_mm": round(bb.min.Z, 4),
            "volume_cm3": round(p_solid.volume / 1000.0, 2),
            "est_petg_mass_g_at_45pct_eff": round((p_solid.volume / 1000.0) * 1.27 * 0.55, 1),
            "fits_bambu_h2c_325x320x325": fits_h2c,
            "qty_required": 2 if stem in ("patch_pan_yoke", "patch_tilt_cradle") else 1,
        }

    # Engineering & Cable-Reach Quantitative Verification
    ufl_exit_R = Vector(DRONE36_CENTER_X_MM + 0.5 * DRONE36_W_X_MM, DRONE36_CENTER_Y_MM, POD_SEAT_Z_MM + 2.0)
    omni_sma_R = Vector(OMNI_X_MM, OMNI_Y_MM, OMNI_DECK_TOP_Z_MM - SMA_PANEL_THICK_MM)
    patch_sma_R = (cradle_loc_R * Pos(0.0, CRADLE_BULKHEAD_OFFSET_Y_MM, 0.0)).position
    d_ufl_to_omni = round((omni_sma_R - ufl_exit_R).length, 2)
    d_ufl_to_patch = round((patch_sma_R - ufl_exit_R).length, 2)

    # Verify all printed + mast-head components stay >= Z = 0.00 mm (flat desk & BT160 head safe)
    mast_head_min_z = round(min(s.bounding_box().min.Z for s in printed_instances + cots_solids[1:]), 3)
    lambda_58_mm = 299.792458 / 5.8

    audit = {
        "project": "ar_fpv_unified_ground_station_and_rtk_mast_v1",
        "cable_reach_checks": {
            "coax_pigtail_spec_mm": COAX_PIGTAIL_LEN_MM,
            "drone36_ufl_to_omni_sma_3d_mm": d_ufl_to_omni,
            "omni_coax_slack_margin_mm": round(COAX_PIGTAIL_LEN_MM - d_ufl_to_omni, 2),
            "drone36_ufl_to_patch_sma_3d_mm": d_ufl_to_patch,
            "patch_coax_slack_margin_mm": round(COAX_PIGTAIL_LEN_MM - d_ufl_to_patch, 2),
            "all_15cm_ufl_to_sma_pigtails_reach_with_bend_slack": (
                d_ufl_to_omni <= 120.0 and d_ufl_to_patch <= 120.0
            ),
        },
        "rf_spatial_diversity_5_8ghz": {
            "wavelength_mm": round(lambda_58_mm, 2),
            "omni_to_omni_span_mm": round(2.0 * OMNI_X_MM, 2),
            "omni_to_omni_wavelengths": round((2.0 * OMNI_X_MM) / lambda_58_mm, 2),
            "patch_to_patch_span_mm": round(2.0 * PATCH_X_MM, 2),
            "patch_to_patch_wavelengths": round((2.0 * PATCH_X_MM) / lambda_58_mm, 2),
            "same_wing_omni_to_patch_xy_mm": round(math.hypot(PATCH_X_MM - OMNI_X_MM, PATCH_Y_MM - OMNI_Y_MM), 2),
        },
        "desk_and_tripod_head_clearance": {
            "mast_head_min_z_mm": mast_head_min_z,
            "clears_z0_flat_desk_and_bt160_head_360deg": mast_head_min_z >= 0.0,
            "downward_usb_a_plug_bay_height_mm": round(HUB_SEAT_Z_MM - COLLAR_Z0_MM, 2),
        },
        "printable_parts": print_manifest,
    }

    printed_only_comp = Compound(
        label="unified_ground_mast_printed_parts",
        children=[_clone_root_solid(s) for s in printed_instances],
    )
    all_solids = [_clone_root_solid(cots_solids[0])] + [_clone_root_solid(s) for s in printed_instances] + [
        _clone_root_solid(s) for s in cots_solids[1:]
    ]
    assembly = Compound(label="unified_ground_mast_assembly", children=all_solids)

    if export_files:
        export_step(printed_only_comp, str(HERE / "unified_ground_mast_printed_parts.step"))
        export_step(assembly, str(HERE / "unified_ground_mast_assembly.step"))
        (HERE / "ground_mast_audit.json").write_text(json.dumps(audit, indent=2) + "\n")

    return assembly, audit


result, _audit_summary = build_all(export_files=True)
