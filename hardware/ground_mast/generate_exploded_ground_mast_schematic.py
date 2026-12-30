#!/usr/bin/env python3
"""
Generates the OpenCASCADE HLR Multi-Body Isometric Exploded Assembly Schematic
(`.svg`, `.png`, and `.step`) for the Unified Ground Station & RTK Mast (`D1 + D4`)
(`Schematic 3 of 3`).
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HW_ROOT = HERE.parent
for p in (str(HERE), str(HW_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from build123d import (
    Align,
    Box,
    BuildPart,
    Cylinder,
    Locations,
    Mode,
    Pos,
    Rot,
    Vector,
    import_step,
)

from exploded_schematic_renderer import (
    ExplodedGroup,
    ExplosionTrail,
    make_hex_nut,
    make_shcs,
    make_washer,
    render_exploded_schematic,
)

# Exact constants from build_ground_mast.py
DRONE36_CENTER_X_MM = 21.50
DRONE36_CENTER_Y_MM = 56.60
LID_SCREW_X_MM = 43.10
LID_SCREW_Y_NEAR_MM = 37.60
LID_SCREW_Y_FAR_MM = 75.60
FAN40_PITCH_MM = 32.00
OMNI_X_MM = 98.00
OMNI_Y_MM = -3.00
PATCH_X_MM = 138.00
PATCH_Y_MM = 16.00
PATCH_SPLAY_DEG = 25.0
PATCH_TILT_DEG = 12.0
CLAMP_ANGLE_DEG = 219.0
JOURNAL_BCD_R_MM = 21.00


def _classify_printed_solids(step_path: Path):
    """
    Loads `unified_ground_mast_printed_parts.step` (which stores all 9 printed solids
    in their exact assembled world coordinates!) and classifies each solid by its
    bounding-box center so zero print-pose coordinate inversions can occur.
    """
    comp = import_step(str(step_path))
    solids = list(comp.solids())
    if len(solids) != 9:
        raise RuntimeError(f"Expected 9 printed solids in {step_path.name}, got {len(solids)}")

    by_name = {}
    for s in solids:
        bb = s.bounding_box()
        cx, cy, cz = bb.center().X, bb.center().Y, bb.center().Z
        sx, sy, sz = bb.size.X, bb.size.Y, bb.size.Z
        if sx > 250.0:
            by_name["crossbar"] = s
        elif sy > 45.0 and cy < -45.0:
            by_name["hub_cradle"] = s
        elif cy > 45.0 and sx > 80.0:
            by_name["shroud_lid"] = s
        elif abs(cx) < 5.0 and abs(cy) < 5.0 and sz < 8.0:
            by_name["retainer_cap"] = s
        elif abs(cx) < 5.0 and abs(cy) < 5.0 and sz > 20.0:
            by_name["base_journal"] = s
        elif cx < -100.0 and sz < 36.0:
            by_name["yoke_L"] = s
        elif cx > 100.0 and sz < 36.0:
            by_name["yoke_R"] = s
        elif cx < -100.0 and sz >= 36.0:
            by_name["tilt_L"] = s
        elif cx > 100.0 and sz >= 36.0:
            by_name["tilt_R"] = s
        else:
            raise RuntimeError(f"Unclassified printed solid center=({cx:.1f},{cy:.1f},{cz:.1f}) size=({sx:.1f},{sy:.1f},{sz:.1f})")
    return by_name


def _build_sma_bulkhead_stub():
    with BuildPart() as bp:
        Cylinder(radius=3.2, height=9.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        Cylinder(radius=4.6, height=2.2, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    return bp.part.solid()


def build_exploded_ground_mast():
    parts = _classify_printed_solids(HERE / "unified_ground_mast_printed_parts.step")

    # -------------------------------------------------------------------------
    # Exploded Group Transforms (Crossbar stays near datum Z = +6..34 mm as hub!)
    # -------------------------------------------------------------------------
    # 1. Bosch BT160 Tripod Head (exploded down to Z = -82 mm) + GNSS Extension Pole & H-RTK F9P UFO Antenna (exploded up to Z = +145 mm)
    with BuildPart() as bp_bt160:
        with Locations(Pos(0.0, 0.0, -82.0)):
            Cylinder(radius=54.0, height=10.0, align=(Align.CENTER, Align.CENTER, Align.MAX))
            Cylinder(radius=7.9, height=18.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    with BuildPart() as bp_pole_gnss:
        with Locations(Pos(0.0, 0.0, 140.0)):
            Cylinder(radius=13.5, height=78.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Holybro H-RTK F9P Survey UFO Antenna dome on top of extension pole
        with Locations(Pos(0.0, 0.0, 218.0)):
            Cylinder(radius=44.0, height=11.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            with Locations(Pos(0.0, 0.0, 11.0)):
                Cylinder(radius=34.0, height=9.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bt160_and_pole = [bp_bt160.part.solid(), bp_pole_gnss.part.solid()]

    # 2. Stationary 5/8"-11 Base Journal (exploded down by dz = -44 mm)
    dz_journal = -44.0
    base_journal_exp = parts["base_journal"].moved(Pos(0.0, 0.0, dz_journal))

    # 3. Rotary Crossbar Chassis (at assembled Z = +6..33.7 mm) + M4 x 25 mm Collar Pinch Bolt + Washers + Wingnut
    crossbar_exp = parts["crossbar"]
    clamp_rad = math.radians(CLAMP_ANGLE_DEG)
    # Tangential ear sits at r=36 along 219 deg; pinch bolt axis is perpendicular to 219 deg (+129 deg)
    ear_dir = Vector(math.cos(clamp_rad), math.sin(clamp_rad), 0.0)
    bolt_dir = Vector(-math.sin(clamp_rad), math.cos(clamp_rad), 0.0)
    ear_c = ear_dir * 38.0 + Vector(0.0, 0.0, 16.0)
    # Build M4x25 bolt + 2x M4 washers + wingnut exploded slightly outward along ear_dir + bolt_dir
    m4_bolt_pos = ear_c + ear_dir * 26.0 + bolt_dir * 18.0
    m4_nut_pos = ear_c + ear_dir * 26.0 - bolt_dir * 18.0
    with BuildPart() as bp_m4_set:
        with Locations(Pos(m4_bolt_pos.X, m4_bolt_pos.Y, m4_bolt_pos.Z) * Rot(0.0, 0.0, CLAMP_ANGLE_DEG)):
            with Locations(Rot(90.0, 0.0, 0.0)):
                Cylinder(radius=3.5, height=4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
                Cylinder(radius=2.0, height=25.0, align=(Align.CENTER, Align.CENTER, Align.MAX))
                Cylinder(radius=4.5, height=0.9, align=(Align.CENTER, Align.CENTER, Align.MAX))
        with Locations(Pos(m4_nut_pos.X, m4_nut_pos.Y, m4_nut_pos.Z) * Rot(0.0, 0.0, CLAMP_ANGLE_DEG)):
            with Locations(Rot(90.0, 0.0, 0.0)):
                Cylinder(radius=4.5, height=0.9, align=(Align.CENTER, Align.CENTER, Align.MIN))
                Box(18.0, 3.2, 6.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    m4_clamp_solids = list(bp_m4_set.part.solids())

    # 4. Journal Retainer Cap (exploded up to Z = +68 mm) + 4x M3 x 12 mm SHCS (Z = +92 mm)
    dz_cap = 34.0  # Assembled Z=34 -> Z=68
    retainer_cap_exp = parts["retainer_cap"].moved(Pos(0.0, 0.0, dz_cap))
    m3_12_down = make_shcs(3.0, 12.0, 5.5, 3.0, axis_dir="-Z")
    cap_screws = []
    for deg in (45.0, 135.0, 225.0, 315.0):
        r = math.radians(deg)
        cap_screws.append(m3_12_down.moved(Pos(JOURNAL_BCD_R_MM * math.cos(r), JOURNAL_BCD_R_MM * math.sin(r), 94.0)))

    # 5. Forward Radio Pod Stack (at Y = +56.6 mm, exploded upward in crisp tiers!)
    # 5a. 2x ALFA Network Drone36 + 25x25x5 mm Heatsinks (Z = +56 mm)
    z_d36_exp = 56.0
    drone36_solids = []
    for sgn in (-1.0, +1.0):
        with BuildPart() as bp_d:
            with Locations(Pos(sgn * DRONE36_CENTER_X_MM, DRONE36_CENTER_Y_MM, z_d36_exp)):
                Box(35.0, 38.6, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
                with Locations(Pos(0.0, 0.0, 1.6)):
                    Box(28.0, 30.0, 1.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
                with Locations(Pos(0.0, 0.0, 3.4)):
                    Box(25.0, 25.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        drone36_solids.append(bp_d.part.solid())

    # 6. Drone36 Fan Shroud Lid (shifted from assembled Z=23..39 up by +62 -> Z = +85..101 mm) + 4x M3 x 12 mm
    shroud_lid_exp = parts["shroud_lid"].moved(Pos(0.0, 0.0, 62.0))
    lid_screw_pts = [
        (sx * LID_SCREW_X_MM, yy)
        for sx in (-1.0, +1.0)
        for yy in (LID_SCREW_Y_NEAR_MM, LID_SCREW_Y_FAR_MM)
    ]
    lid_screws = [m3_12_down.moved(Pos(x, y, 120.0)) for x, y in lid_screw_pts]

    # 7. Noctua NF-A4x20 5V (40 x 40 x 20 mm) Fan (Z = +134 mm) + 4x M3 x 25 mm SHCS (Z = +176 mm)
    z_fan_exp = 134.0
    fan_pts = [(sx * 16.0, DRONE36_CENTER_Y_MM + sy * 16.0) for sx in (-1.0, +1.0) for sy in (-1.0, +1.0)]
    with BuildPart() as bp_fan:
        with Locations(Pos(0.0, DRONE36_CENTER_Y_MM, z_fan_exp)):
            Box(40.0, 40.0, 20.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            Cylinder(radius=18.0, height=21.0, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
            Cylinder(radius=9.5, height=20.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            for deg in (45.0, 135.0, 225.0, 315.0):
                with Locations(Rot(0.0, 0.0, deg) * Pos(13.5, 0.0, 3.0)):
                    Box(13.0, 3.0, 4.0)
        for fx, fy in fan_pts:
            with Locations(Pos(fx, fy, z_fan_exp - 0.5)):
                Cylinder(radius=1.65, height=21.0, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    fan_solid = bp_fan.part.solid()
    m3_25_down = make_shcs(3.0, 25.0, 5.5, 3.0, axis_dir="-Z")
    fan_screws = [m3_25_down.moved(Pos(x, y, 178.0)) for x, y in fan_pts]

    # 8. 2x Lumenier AXII 2 Long-Range Omnis + 2x SMA Female Bulkheads (exploded above X = +-98, Y = -3)
    omni_solids = []
    sma_stub = _build_sma_bulkhead_stub()
    for sgn in (-1.0, +1.0):
        ox = sgn * OMNI_X_MM
        omni_solids.append(sma_stub.moved(Pos(ox, OMNI_Y_MM, 56.0)))
        with BuildPart() as bp_om:
            with Locations(Pos(ox, OMNI_Y_MM, 76.0)):
                Cylinder(radius=5.2, height=10.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
                Cylinder(radius=2.6, height=78.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
                with Locations(Pos(0.0, 0.0, 78.0)):
                    Cylinder(radius=8.25, height=26.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        omni_solids.append(bp_om.part.solid())

    # 9. 2x Outboard Patch Pan Yokes (shifted up by +20 mm -> Z = +38 mm) + 2x M3 x 12 mm + M3 Washers
    yoke_L_exp = parts["yoke_L"].moved(Pos(0.0, 0.0, 20.0))
    yoke_R_exp = parts["yoke_R"].moved(Pos(0.0, 0.0, 20.0))
    m3_w = make_washer(3.2, 7.0, 0.6, axis_dir="-Z")
    yoke_fasteners = [
        m3_w.moved(Pos(-PATCH_X_MM, PATCH_Y_MM, 72.0)),
        m3_12_down.moved(Pos(-PATCH_X_MM, PATCH_Y_MM, 82.0)),
        m3_w.moved(Pos(+PATCH_X_MM, PATCH_Y_MM, 72.0)),
        m3_12_down.moved(Pos(+PATCH_X_MM, PATCH_Y_MM, 82.0)),
    ]

    # 10. 2x Patch Tilt Cradles (exploded outward/forward in clean open space!) + 2x M3 x 25 mm Clevis Bolts
    tilt_shift_L = Vector(-46.0, 34.0, 12.0)
    tilt_shift_R = Vector(+46.0, 34.0, 12.0)
    tilt_L_exp = parts["tilt_L"].moved(Pos(tilt_shift_L.X, tilt_shift_L.Y, tilt_shift_L.Z))
    tilt_R_exp = parts["tilt_R"].moved(Pos(tilt_shift_R.X, tilt_shift_R.Y, tilt_shift_R.Z))
    m3_25_xL = make_shcs(3.0, 25.0, 5.5, 3.0, axis_dir="+X").moved(
        Pos(-PATCH_X_MM + tilt_shift_L.X - 32.0, PATCH_Y_MM + tilt_shift_L.Y, 43.0 + tilt_shift_L.Z)
    )
    m3_25_xR = make_shcs(3.0, 25.0, 5.5, 3.0, axis_dir="-X").moved(
        Pos(+PATCH_X_MM + tilt_shift_R.X + 32.0, PATCH_Y_MM + tilt_shift_R.Y, 43.0 + tilt_shift_R.Z)
    )

    # 11. 2x Lumenier AXII 2 Directional Patch Antennas (35 x 35 x 9 mm, exploded along boresight ahead of tilt cradles)
    patch_solids = []
    for sgn, t_shift, splay in ((-1.0, tilt_shift_L, +PATCH_SPLAY_DEG), (+1.0, tilt_shift_R, -PATCH_SPLAY_DEG)):
        loc = (
            Pos(sgn * PATCH_X_MM + t_shift.X, PATCH_Y_MM + t_shift.Y, 43.0 + t_shift.Z)
            * Rot(0.0, 0.0, splay)
            * Rot(PATCH_TILT_DEG, 0.0, 0.0)
            * Pos(0.0, 46.0, 0.0)
        )
        p_box = Box(35.0, 9.0, 35.0, align=(Align.CENTER, Align.MIN, Align.CENTER)).moved(loc)
        patch_solids.append(p_box.solid())

    # 12. Rear Quick-Release Dovetail Holster (exploded aft by dy = -72 mm) + M3x12 Lock Screw + Kingwin Hub + Holybro F9P Base
    dy_holster = -72.0
    dz_holster = 10.0
    hub_cradle_exp = parts["hub_cradle"].moved(Pos(0.0, dy_holster, dz_holster))
    dovetail_lock_screw = make_shcs(3.0, 12.0, 5.5, 3.0, axis_dir="+Y").moved(Pos(0.0, -96.0 + dy_holster, 22.0 + dz_holster))

    # Kingwin KWI-TPHUB07 + Holybro H-RTK F9P Base exploded vertically +68 mm above the holster's open-top baskets!
    z_drop_cots = 54.0 + dz_holster + 74.0
    with BuildPart() as bp_rear_cots:
        # Kingwin KWI-TPHUB07 (127 x 28 x 68 mm)
        with Locations(Pos(0.0, -60.4 + dy_holster, z_drop_cots)):
            Box(127.0, 28.0, 68.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Holybro H-RTK F9P Base (34.8 x 12.9 x 52.7 mm)
        with Locations(Pos(0.0, -84.85 + dy_holster, z_drop_cots + 8.0)):
            Box(34.8, 12.9, 52.7, align=(Align.CENTER, Align.CENTER, Align.MIN))
    rear_cots_solids = list(bp_rear_cots.part.solids())

    groups = [
        ExplodedGroup(
            callout_num=1,
            title="BT160 Tripod & GNSS Apex Pole",
            spec='Bosch 5/8"-11 + Survey Pole + F9P Dome',
            qty="1× Set",
            note='Pole threads onto BT160 5/8"-11 stud through Base Journal (2), isolating RTK antenna from mast panning',
            category="metal",
            solids=bt160_and_pole,
            anchor_3d=(-42.0, 0.0, 224.0),
            side="left",
        ),
        ExplodedGroup(
            callout_num=2,
            title="Stationary Base Journal",
            spec='PETG / ASA (Ø50.0 mm Bearing)',
            qty="1×",
            note='3.20 mm bottom web seats on Bosch BT160 head (leaves 6+ stud threads); Ø34 mm bore clears survey pole',
            category="printed",
            solids=[base_journal_exp],
            anchor_3d=(-6.0, -43.5, dz_journal + 3.0),
            side="left",
        ),
        ExplodedGroup(
            callout_num=3,
            title="Rotary Crossbar & M4 Clamp Set",
            spec="Printed Chassis + M4×25 + Wingnut",
            qty="1× + 1×",
            note="304 mm wings fit Bambu H2C bed flat; M4×25 bolt + 2× washers + wingnut pinches 219° split rotary collar",
            category="printed",
            solids=[crossbar_exp] + m4_clamp_solids,
            anchor_3d=(-12.0, +28.0, 22.0),
            side="left",
        ),
        ExplodedGroup(
            callout_num=4,
            title="Journal Retainer Cap & Screws",
            spec="Printed Cap + 4× M3 × 12 mm",
            qty="1× + 4×",
            note="Captures rotary collar axially with 0.30 mm running clearance; 4× M3×12 self-tap 10.2 mm into journal top",
            category="fastener",
            solids=[retainer_cap_exp] + cap_screws,
            anchor_3d=(-14.8, +14.8, 95.0),
            side="left",
        ),
        ExplodedGroup(
            callout_num=5,
            title="Twin ALFA Drone36 + Heatsinks",
            spec="2× RTL8812EU + 25×25×5 mm Fins",
            qty="2× Set",
            note="Drop into forward pod; click 4× 15cm u.FL->SMA leads onto Ant0/Ant1 before closing plenum shroud lid (6)",
            category="pcb",
            solids=drone36_solids,
            anchor_3d=(+36.0, DRONE36_CENTER_Y_MM + 12.0, z_d36_exp + 4.0),
            side="right",
        ),
        ExplodedGroup(
            callout_num=6,
            title="Fan Shroud Lid & Corner Screws",
            spec="Printed Plenum + 4× M3 × 12 mm",
            qty="1× + 4×",
            note="8× internal columns clamp bare Drone36 PCB corners; twin gable vents exhaust hot air across heatsinks",
            category="printed",
            solids=[shroud_lid_exp] + lid_screws,
            anchor_3d=(+44.0, DRONE36_CENTER_Y_MM + 18.0, 98.0),
            side="right",
        ),
        ExplodedGroup(
            callout_num=7,
            title="Noctua 40mm 5V Fan & Screws",
            spec="NF-A4x20 5V USB + 4× M3 × 25 mm",
            qty="1× + 4×",
            note="20 mm thick fan uses 4× M3×25 mm into 32×32 mm lid bosses (use M3×16 if substituting 10 mm thick fan)",
            category="optics_rf",
            solids=[fan_solid] + fan_screws,
            anchor_3d=(+16.0, DRONE36_CENTER_Y_MM + 16.0, 179.0),
            side="right",
        ),
        ExplodedGroup(
            callout_num=8,
            title="AXII 2 Omnis & SMA Bulkheads",
            spec="2× LHCP Omnis + 2× 15cm u.FL-SMA",
            qty="2× + 2×",
            note="196 mm (3.8λ @ 5.8 GHz) spatial diversity on Z=+33.7 mm towers; torque SMA nut on 3.2 mm deck (8mm hex)",
            category="optics_rf",
            solids=omni_solids,
            anchor_3d=(+OMNI_X_MM, OMNI_Y_MM, 176.0),
            side="right",
        ),
        ExplodedGroup(
            callout_num=9,
            title="Outboard Patch Pan Yokes",
            spec="2× Yokes + 2× M3×12 + Washers",
            qty="2× Set",
            note="276 mm (5.3λ) span at X=±138 mm; M3×12 + washer sets ±25° outward azimuth splay (~126° sector)",
            category="printed",
            solids=[yoke_L_exp, yoke_R_exp] + yoke_fasteners,
            anchor_3d=(+PATCH_X_MM + 12.0, PATCH_Y_MM, 41.0),
            side="right",
        ),
        ExplodedGroup(
            callout_num=10,
            title="Patch Tilt Cradles & Clevis Bolts",
            spec="2× Cradles + 2× M3×25 + Bulkheads",
            qty="2× Set",
            note="M3×25 mm horizontal clevis bolt bridges 28 mm yoke ears for friction-locked +12° elevation tilt",
            category="printed",
            solids=[tilt_L_exp, tilt_R_exp, m3_25_xL, m3_25_xR],
            anchor_3d=(+PATCH_X_MM + tilt_shift_R.X + 32.0, PATCH_Y_MM + tilt_shift_R.Y, 43.0 + tilt_shift_R.Z),
            side="right",
        ),
        ExplodedGroup(
            callout_num=11,
            title="Lumenier AXII 2 Patch Antennas",
            spec="2× 5.8 GHz LHCP 8.4 dBiC Patches",
            qty="2×",
            note="3-sided open-top clocking U-pocket prevents square patch spinning on its SMA Female Bulkhead thread",
            category="optics_rf",
            solids=patch_solids,
            anchor_3d=(+PATCH_X_MM + tilt_shift_R.X + 18.0, PATCH_Y_MM + tilt_shift_R.Y + 42.0, 43.0 + tilt_shift_R.Z + 17.0),
            side="right",
        ),
        ExplodedGroup(
            callout_num=12,
            title="Quick-Release Hub & F9P Holster",
            spec="Printed Holster + Hub + F9P + M3×12",
            qty="1× Assy",
            note="Slides onto 45° rear dovetail (locked by 1× M3×12); Kingwin 7-port USB hub & Holybro F9P Base drop in from top",
            category="pcb",
            solids=[hub_cradle_exp, dovetail_lock_screw] + rear_cots_solids,
            anchor_3d=(-63.5, -60.4 + dy_holster, z_drop_cots + 44.0),
            side="left",
        ),
    ]

    trails = [
        # Central 5/8"-11 survey pole & rotary axis (BT160 -> Base Journal -> Crossbar -> Cap -> GNSS Pole)
        ExplosionTrail((0.0, 0.0, -72.0), (0.0, 0.0, 140.0), color="#334155"),
        # Forward Drone36 -> Shroud Lid -> 40mm Fan vertical stack axis
        ExplosionTrail((0.0, DRONE36_CENTER_Y_MM, 14.0), (0.0, DRONE36_CENTER_Y_MM, z_fan_exp)),
        # Left & Right AXII 2 Omni vertical tower axes
        ExplosionTrail((-OMNI_X_MM, OMNI_Y_MM, 33.7), (-OMNI_X_MM, OMNI_Y_MM, 76.0), color="#b45309"),
        ExplosionTrail((+OMNI_X_MM, OMNI_Y_MM, 33.7), (+OMNI_X_MM, OMNI_Y_MM, 76.0), color="#b45309"),
        # Left & Right Patch pan yoke vertical axes
        ExplosionTrail((-PATCH_X_MM, PATCH_Y_MM, 18.0), (-PATCH_X_MM, PATCH_Y_MM, 78.0)),
        ExplosionTrail((+PATCH_X_MM, PATCH_Y_MM, 18.0), (+PATCH_X_MM, PATCH_Y_MM, 78.0)),
        # Left & Right Tilt Cradle -> Yoke clevis explosion trails
        ExplosionTrail((-PATCH_X_MM, PATCH_Y_MM, 63.0), (-PATCH_X_MM + tilt_shift_L.X, PATCH_Y_MM + tilt_shift_L.Y, 43.0 + tilt_shift_L.Z)),
        ExplosionTrail((+PATCH_X_MM, PATCH_Y_MM, 63.0), (+PATCH_X_MM + tilt_shift_R.X, PATCH_Y_MM + tilt_shift_R.Y, 43.0 + tilt_shift_R.Z)),
        # Rear 45-deg dovetail slide + drop-in Kingwin Hub / F9P Base trails
        ExplosionTrail((0.0, -36.0, 22.0), (0.0, -42.0 + dy_holster, 22.0 + dz_holster)),
        ExplosionTrail((0.0, -60.4 + dy_holster, 64.0), (0.0, -60.4 + dy_holster, z_drop_cots), color="#0f766e"),
    ]

    svg_path = HERE / "exploded_ground_mast_schematic.svg"
    png_path = HERE / "exploded_ground_mast_schematic.png"
    comp = render_exploded_schematic(
        sheet_title="WORLDLOCK FPV (ar_fpv) — EXPLODED SCHEMATIC 3/3: UNIFIED GROUND & RTK MAST",
        sheet_subtitle="Bosch BT160 + GNSS Pole • Passive Rotary Collar • 2× ALFA Drone36 + 4× AXII 2 LHCP Array • Quick-Release Hub & F9P Base",
        groups=groups,
        trails=trails,
        svg_out_path=svg_path,
        png_out_path=png_path,
        view_dir=(1.12, -1.45, 0.86),
        deflection_mm=0.12,
    )
    print(f"WROTE: {svg_path} & {png_path}")
    return comp


result = build_exploded_ground_mast()
