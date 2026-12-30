#!/usr/bin/env python3
"""
Generates the OpenCASCADE HLR Multi-Body Isometric Exploded Assembly Schematic
(`.svg`, `.png`, and `.step`) for the Orange Pi CM5 Carrier Top-Plate Mezzanine
on the iFlight AOS 5 V5.1 5-Inch Airframe (`Schematic 2 of 3`).
"""

from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HW_ROOT = HERE.parent.parent
for p in (str(HERE), str(HW_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from build123d import (
    Align,
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Cylinder,
    Locations,
    Mode,
    Plane,
    Pos,
    Rectangle,
    RectangleRounded,
    Rot,
    extrude,
    import_step,
)

from exploded_schematic_renderer import (
    ExplodedGroup,
    ExplosionTrail,
    make_shcs,
    render_exploded_schematic,
)

# Exact constants from build_aos5_v51_mount.py
AOS5_LAT_PITCH_MM = 32.00       # Y = +-16.00 mm
AOS5_LONG_PITCH_MM = 30.50      # X = +-15.25 mm
CM5_HOLE_X_PITCH_MM = 48.00     # X = +-24.00 mm
CM5_HOLE_Y_PITCH_MM = 33.00     # Y = +-16.50 mm
CARRIER_LEN_MM = 58.00
CARRIER_WID_MM = 42.00
CARRIER_THICK_MM = 1.60
CM5_LEN_MM = 55.00
CM5_WID_MM = 40.00
CM5_THICK_MM = 1.60
SPACER_OD_MM = 6.20
M25_CLEAR_DIA_MM = 2.80
DF40_STACK_HEIGHT_MM = 3.00
ROOF_TOTAL_H_MM = 13.80


def _build_clean_carrier_pcb(z_bot: float):
    """
    Clean technical B-Rep of `opi_cm5_minimal_carrier` v0.3 (`58 x 42 x 1.6 mm`):
    models the FR-4 board, 4x M2.5 corner holes, 3x Hirose DF40HC(3.0)-100DS B2B
    receptacle frames on F.Cu, and the perimeter JST-GH / MIPI FPC / USB-C housings
    on B.Cu so OpenCASCADE HLR produces crisp vector linework in <1 second.
    """
    cm5_pts = [(-24.0, -16.5), (-24.0, +16.5), (+24.0, -16.5), (+24.0, +16.5)]
    z_top = z_bot + CARRIER_THICK_MM
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(z_bot)):
            RectangleRounded(CARRIER_LEN_MM, CARRIER_WID_MM, 2.0)
            with Locations(cm5_pts):
                Circle(radius=1.35, mode=Mode.SUBTRACT)
        extrude(amount=CARRIER_THICK_MM)

        # 3x Hirose DF40HC(3.0)-100DS-0.4V U-arranged B2B receptacles on F.Cu (+Z)
        for bx, by, bw, bh in (
            (1.5, +14.8, 24.6, 4.6),   # JP2 North horizontal 100P
            (1.5, -14.8, 24.6, 4.6),   # JP1 South horizontal 100P
            (-18.5, 0.0, 4.6, 24.6),   # JP3 West vertical 100P
        ):
            with Locations(Pos(bx, by, z_top)):
                Box(bw, bh, 2.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
            with Locations(Pos(bx, by, z_top + 0.7)):
                Box(bw - 1.6, bh - 1.4, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)

        # Key perimeter connectors & buck inductor on B.Cu (-Z under-carrier bay)
        for cx, cy, cw, ch, cd in (
            (+26.2, 0.0, 4.8, 16.4, 1.9),    # +X Nose: J_CAM 22P CSI0 FPC
            (-14.2, +17.5, 8.9, 7.2, 3.1),   # +Y North: J_USBC Type-C
            (+4.5, +18.4, 16.4, 4.8, 1.9),   # +Y North: J_CAM2 22P Aux CSI1 FPC
            (-9.8, -18.2, 10.2, 4.6, 2.9),   # -Y South: J_FC 6P JST-GH
            (+0.6, -18.2, 6.5, 4.6, 2.9),    # -Y South: J_DBG 3P JST-GH
            (+12.2, -18.2, 12.7, 4.6, 2.9),  # -Y South: J_IMU 8P JST-GH
            (-26.0, +6.5, 4.6, 7.8, 2.9),    # -X Tail: J_WFB 4P JST-GH
            (-26.0, -5.5, 4.6, 10.2, 2.9),   # -X Tail: J_RTK 6P JST-GH
            (+2.0, 0.0, 6.8, 6.8, 3.8),      # Central B.Cu: L1 6S->5V Buck Inductor
        ):
            with Locations(Pos(cx, cy, z_bot)):
                Box(cw, ch, cd, align=(Align.CENTER, Align.CENTER, Align.MAX))

    return bp.part.solid()


def _build_finned_heatsink_25x25x5(z_bot: float):
    """Builds a 7-fin 25 x 25 x 5 mm anodized aluminum RK3588S adhesive heatsink."""
    with BuildPart() as bp:
        with Locations(Pos(0.0, 0.0, z_bot)):
            Box(25.0, 25.0, 1.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
        for i in range(7):
            fy = -10.8 + i * 3.6
            with Locations(Pos(0.0, fy, z_bot + 1.4)):
                Box(25.0, 1.5, 3.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return bp.part.solid()


def build_exploded_cm5_mezzanine():
    aos_pts = [(-15.25, -16.0), (-15.25, +16.0), (+15.25, -16.0), (+15.25, +16.0)]
    cm5_pts = [(-24.0, -16.5), (-24.0, +16.5), (+24.0, -16.5), (+24.0, +16.5)]

    # Load pre-verified 3D-printed parts directly from STEP
    saddle_raw = import_step(str(HERE / "aos5_v51_cm5_mezzanine_saddle.step"))
    roof_print_raw = import_step(str(HERE / "aos5_v51_cm5_roof_guard.step"))

    # Z explosion tiers (generous vertical separation so every tier & trail is crystal clear)
    z_frame_top = -10.0
    z_saddle_bot = 8.0
    z_m3_screws = 25.0
    z_carrier_bot = 40.0
    z_spacers_bot = 55.0
    z_cm5_bot = 68.0
    z_heatsink_bot = 80.0
    z_roof_legs_bot = 94.0
    z_m25_screws = 123.0

    # 1. Roof Stack Screws: 4x M2.5 x 25 mm SHCS (pointing -Z)
    m25_proto = make_shcs(2.5, 25.0, 4.5, 2.5, axis_dir="-Z")
    m25_screws = [m25_proto.moved(Pos(x, y, z_m25_screws)) for x, y in cm5_pts]

    # 2. Ventilated Ram-Air Roof Guard (flipped 180 deg around X from flat print pose!)
    roof_asm = (Pos(0.0, 0.0, z_roof_legs_bot + ROOF_TOTAL_H_MM) * Rot(180.0, 0.0, 0.0) * roof_print_raw).solid()

    # 3. Uxcell 25 x 25 x 5 mm Adhesive Aluminum Heatsink
    heatsink_solid = _build_finned_heatsink_25x25x5(z_heatsink_bot)

    # 4. Xunlong Orange Pi CM5 (55 x 40 x 1.6 mm + RK3588S SoC/eMMC/PMIC shields)
    with BuildPart() as bp_cm5:
        with BuildSketch(Plane.XY.offset(z_cm5_bot)):
            RectangleRounded(CM5_LEN_MM, CM5_WID_MM, 1.5)
            with Locations(cm5_pts):
                Circle(radius=1.35, mode=Mode.SUBTRACT)
        extrude(amount=CM5_THICK_MM)
        # RK3588S SoC package + LPDDR4X + 32GB eMMC packages on top side
        with Locations(Pos(0.0, 0.0, z_cm5_bot + CM5_THICK_MM)):
            Box(17.0, 17.0, 1.1, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(15.5, 0.0, z_cm5_bot + CM5_THICK_MM)):
            Box(11.5, 13.0, 0.9, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(-14.0, 0.0, z_cm5_bot + CM5_THICK_MM)):
            Box(10.0, 14.0, 0.9, align=(Align.CENTER, Align.CENTER, Align.MIN))
    cm5_solid = bp_cm5.part.solid()

    # 5. 4x M2.5 x 3.00 mm Printed/Nylon DF40 Stack-Height Spacers
    with BuildPart() as bp_sp:
        Cylinder(radius=0.5 * SPACER_OD_MM, height=DF40_STACK_HEIGHT_MM, align=(Align.CENTER, Align.CENTER, Align.MIN))
        Cylinder(radius=0.5 * M25_CLEAR_DIA_MM, height=DF40_STACK_HEIGHT_MM + 0.4,
                 align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
    sp_proto = bp_sp.part.solid()
    spacers = [sp_proto.moved(Pos(x, y, z_spacers_bot)) for x, y in cm5_pts]

    # 6. Orange Pi CM5 Minimalistic Carrier PCB v0.3 (`58 x 42 x 1.6 mm`)
    carrier_solid = _build_clean_carrier_pcb(z_carrier_bot)

    # 7. 4x M3 x 12 mm SHCS Saddle-to-Airframe Screws (30.5 x 32.0 mm grid, pointing -Z)
    m3_12_proto = make_shcs(3.0, 12.0, 5.5, 3.0, axis_dir="-Z")
    saddle_m3_screws = [m3_12_proto.moved(Pos(x, y, z_m3_screws)) for x, y in aos_pts]

    # 8. Mezzanine Saddle (`aos5_v51_cm5_mezzanine_saddle.step`, shifted to z_saddle_bot)
    saddle_solid = saddle_raw.moved(Pos(0.0, 0.0, z_saddle_bot)).solid()

    # 9. iFlight AOS 5 V5.1 2.0 mm Carbon Top Plate + 4x Knurled M3 Aluminum Standoffs
    with BuildPart() as bp_frame:
        with BuildSketch(Plane.XY.offset(z_frame_top - 2.0)):
            RectangleRounded(78.0, 48.0, 4.5)
            # Representative top-plate battery-strap & cooling slots
            for sx in (-25.0, +25.0):
                with Locations((sx, 0.0)):
                    RectangleRounded(4.0, 22.0, 1.5, mode=Mode.SUBTRACT)
            with Locations((0.0, 0.0)):
                RectangleRounded(16.0, 14.0, 2.5, mode=Mode.SUBTRACT)
            with Locations(aos_pts):
                Circle(radius=1.65, mode=Mode.SUBTRACT)
        extrude(amount=2.0)
        # 4x M3 x 20 mm frame aluminum standoffs beneath top plate
        for x, y in aos_pts:
            with Locations(Pos(x, y, z_frame_top - 2.0)):
                Cylinder(radius=2.5, height=18.0, align=(Align.CENTER, Align.CENTER, Align.MAX))
                Cylinder(radius=1.25, height=18.5, align=(Align.CENTER, Align.CENTER, Align.MAX), mode=Mode.SUBTRACT)
    frame_solid = bp_frame.part.solid()

    groups = [
        ExplodedGroup(
            callout_num=1,
            title="Roof Stack Screws",
            spec="M2.5 × 25 mm SHCS",
            qty="4×",
            note="48.0×33.0 mm grid; clamps Roof (2) + CM5 (4) + 3mm Spacers (5) + Carrier (6) -> 6.4 mm self-tap into Saddle (8)",
            category="fastener",
            solids=m25_screws,
            anchor_3d=(+24.0, -16.5, z_m25_screws + 1.5),
            side="right",
        ),
        ExplodedGroup(
            callout_num=2,
            title="Ram-Air Roof Guard",
            spec="PA12-CF / PETG-CF (Flipped 180°)",
            qty="1×",
            note="Prints flat upside-down (supports OFF); flip 180° so 4× legs seat on CM5 corners with 4.7 mm ram-air plenum",
            category="printed",
            solids=[roof_asm],
            anchor_3d=(-28.0, -18.0, z_roof_legs_bot + 11.5),
            side="left",
        ),
        ExplodedGroup(
            callout_num=3,
            title="RK3588S Aluminum Heatsink",
            spec="Uxcell 25 × 25 × 5 mm Finned",
            qty="1×",
            note="Pre-applied thermal tape onto RK3588S heatspreader; align fins fore-aft (+X/-X) with roof louvers",
            category="optics_rf",
            solids=[heatsink_solid],
            anchor_3d=(+12.5, -10.0, z_heatsink_bot + 3.0),
            side="right",
        ),
        ExplodedGroup(
            callout_num=4,
            title="Xunlong Orange Pi CM5",
            spec="RK3588S (8GB RAM + 32GB eMMC)",
            qty="1×",
            note="55×40 mm SoM (NOT Radxa CM5!); press straight down onto 3× DF40 headers until uniform 3.00 mm click",
            category="pcb",
            solids=[cm5_solid],
            anchor_3d=(-27.5, -14.0, z_cm5_bot + 1.0),
            side="left",
        ),
        ExplodedGroup(
            callout_num=5,
            title="DF40 Stack-Height Spacers",
            spec="M2.5 × 3.00 mm (Printed/Nylon)",
            qty="4×",
            note="Printable (aos5_v51_m25_3mm_spacer_print.stl, 30×0.10 mm layers = 3.00±0.05 mm); prevents PCB bow & DF40 unseating",
            category="printed",
            solids=spacers,
            anchor_3d=(+24.0, -16.5, z_spacers_bot + 1.5),
            side="right",
        ),
        ExplodedGroup(
            callout_num=6,
            title="Minimalistic Carrier PCB",
            spec="opi_cm5_minimal_carrier v0.3",
            qty="1×",
            note="58×42 mm 4-layer PCBA; +X J_CAM nose, -Y J_FC/J_DBG/J_IMU, -X J_WFB/J_RTK/VBAT, +Y J_USBC/J_CAM2",
            category="pcb",
            solids=[carrier_solid],
            anchor_3d=(-29.0, -15.0, z_carrier_bot + 0.8),
            side="left",
        ),
        ExplodedGroup(
            callout_num=7,
            title="Saddle Frame Bolts (Step 1!)",
            spec="M3 × 12 mm SHCS",
            qty="4×",
            note="30.5×32.0 mm grid; MUST bolt Saddle to AOS 5 V5.1 top plate BEFORE seating Carrier PCB (6) over counterbores!",
            category="fastener",
            solids=saddle_m3_screws,
            anchor_3d=(+15.25, -16.0, z_m3_screws + 1.5),
            side="right",
        ),
        ExplodedGroup(
            callout_num=8,
            title="Mezzanine Saddle",
            spec="PA12-CF / PETG-CF (9.6 mm Riser)",
            qty="1×",
            note="Support-free flat print; gives 6.20 mm under-PCB air gap for B.Cu buck inductor, JST-GH plugs & M3 screw heads",
            category="printed",
            solids=[saddle_solid],
            anchor_3d=(-30.0, -16.0, z_saddle_bot + 2.0),
            side="left",
        ),
        ExplodedGroup(
            callout_num=9,
            title="AOS 5 V5.1 Top Plate & Standoffs",
            spec="2.0 mm Carbon + 4× M3 Standoffs",
            qty="1×",
            note="Replaces stock top-deck M3×8 screws with M3×12 (7): 2mm web + 2mm carbon = 8.0 mm thread engagement in standoffs",
            category="metal",
            solids=[frame_solid],
            anchor_3d=(+36.0, -18.0, z_frame_top - 1.0),
            side="right",
        ),
    ]

    trails = (
        # Outer 48 x 33 mm M2.5 corner stack centerlines (M2.5x25 -> Roof -> CM5 -> Spacers -> Carrier -> Saddle posts)
        [ExplosionTrail((x, y, z_m25_screws - 24.0), (x, y, z_saddle_bot + 9.6)) for x, y in cm5_pts]
        # Inner 30.5 x 32.0 mm M3 frame mount centerlines (M3x12 -> Saddle counterbores -> AOS 5 V5.1 standoffs)
        + [ExplosionTrail((x, y, z_m3_screws - 11.0), (x, y, z_frame_top), color="#be123c") for x, y in aos_pts]
        # Central RK3588S thermal contact centerline
        + [ExplosionTrail((0.0, 0.0, z_heatsink_bot), (0.0, 0.0, z_cm5_bot + 2.7), color="#b45309")]
    )

    svg_path = HERE / "exploded_cm5_mezzanine_schematic.svg"
    png_path = HERE / "exploded_cm5_mezzanine_schematic.png"
    comp = render_exploded_schematic(
        sheet_title="WORLDLOCK FPV (ar_fpv) — EXPLODED SCHEMATIC 2/3: ORANGE PI CM5 MEZZANINE",
        sheet_subtitle="iFlight AOS 5 V5.1 Top-Plate Mount • Xunlong Orange Pi CM5 (RK3588S) • opi_cm5_minimal_carrier v0.3 • Ram-Air Armor",
        groups=groups,
        trails=trails,
        svg_out_path=svg_path,
        png_out_path=png_path,
        view_dir=(1.18, -1.38, 0.84),
    )
    print(f"WROTE: {svg_path} & {png_path}")
    return comp


result = build_exploded_cm5_mezzanine()
