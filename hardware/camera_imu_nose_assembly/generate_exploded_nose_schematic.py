#!/usr/bin/env python3
"""
Generates the OpenCASCADE HLR Multi-Body Isometric Exploded Assembly Schematic
(`.svg`, `.png`, and `.step`) for the AOS 5 V5.1 Monolithic +28.0° Camera-IMU Nose Assembly.
"""

from __future__ import annotations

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
    import_step,
    extrude,
)

from exploded_schematic_renderer import (
    ExplodedGroup,
    ExplosionTrail,
    make_heatset_insert,
    make_shcs,
    make_washer,
    render_exploded_schematic,
)

# Exact constants from build_aos5_v51_camera_imu_housing.py (imported without triggering top-level rebuild!)
PITCH_UPTILT_DEG = 28.00
CAGE_M2_SLOT_SPAN_MM = 5.60
CAGE_PIVOT_Y_MM = 0.00
CAGE_PIVOT_Z_MM = 6.60
CAM_PCB_XY_MM = 38.00
CAM_PCB_THICK_MM = 1.60
M12_MOUNT_BASE_XY_MM = 16.50
M12_BARREL_OD_MM = 14.00
IMU_PCB_W_MM = 18.60
IMU_PCB_H_MM = 19.00
IMU_PCB_THICK_MM = 1.60
Y_IMU_OFFSET_MM = 2.70
IMU_HOLE_X_MM = 6.80
IMU_HOLE_Y_TOP_MM = Y_IMU_OFFSET_MM + 1.20
IMU_HOLE_Y_BOT_MM = Y_IMU_OFFSET_MM - 7.00
Z_CAM_SEAT_MM = 29.00


def _cage_side_hole_yz():
    import math
    th = math.radians(PITCH_UPTILT_DEG)
    half_s = 0.5 * CAGE_M2_SLOT_SPAN_MM
    return [
        (round(CAGE_PIVOT_Y_MM + half_s * math.cos(th), 4), round(CAGE_PIVOT_Z_MM - half_s * math.sin(th), 4)),
        (round(CAGE_PIVOT_Y_MM - half_s * math.cos(th), 4), round(CAGE_PIVOT_Z_MM + half_s * math.sin(th), 4)),
    ]


def build_exploded_nose():
    housing_3dp = import_step(str(HERE / "aos5_v51_arducam_imu_housing_3dp.step"))

    cam_34_pts = [(-17.0, -17.0), (-17.0, +17.0), (+17.0, -17.0), (+17.0, +17.0)]
    imu_pts = [
        (-IMU_HOLE_X_MM, IMU_HOLE_Y_TOP_MM),
        (+IMU_HOLE_X_MM, IMU_HOLE_Y_TOP_MM),
        (-IMU_HOLE_X_MM, IMU_HOLE_Y_BOT_MM),
        (+IMU_HOLE_X_MM, IMU_HOLE_Y_BOT_MM),
    ]
    cage_yz = _cage_side_hole_yz()

    # 1. Front M2 x 6 mm Screws (Z = +112 mm, pointing -Z)
    m2_6_down = make_shcs(2.0, 6.0, 3.8, 2.0, axis_dir="-Z")
    front_screws = [m2_6_down.moved(Pos(x, y, 112.0)) for x, y in cam_34_pts]

    # 2. Front M2 x 0.5 mm Insulating Washers (Z = +98 mm)
    m2_ins_w = make_washer(2.2, 4.6, 0.6, axis_dir="-Z")
    front_washers = [m2_ins_w.moved(Pos(x, y, 98.0)) for x, y in cam_34_pts]

    # 3. Arducam LN008 (M25156H14) 1.56 mm Equidistant Fisheye M12 Lens (Z = +75 mm)
    with BuildPart() as bp_lens:
        Cylinder(radius=6.0, height=7.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(0.0, 0.0, 7.5)):
            Cylinder(radius=8.0, height=2.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(0.0, 0.0, 10.0)):
            Cylinder(radius=10.0, height=5.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(0.0, 0.0, 15.8)):
            Cylinder(radius=7.8, height=1.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    lens_solid = bp_lens.part.solid().moved(Pos(0.0, 0.0, 75.0))

    # 4. Arducam B0429 (UC-846 38x38 mm AR0234CS PCB + 13 mm M12 Holder + Rear 22P FPC, Z = +52 mm)
    z_cam_exp = 52.0
    with BuildPart() as bp_cam:
        with BuildSketch(Plane.XY):
            Rectangle(CAM_PCB_XY_MM, CAM_PCB_XY_MM)
            with Locations(cam_34_pts):
                Circle(radius=1.10, mode=Mode.SUBTRACT)
        extrude(amount=CAM_PCB_THICK_MM)
        # Image sensor die + 13 mm M12 holder
        with BuildSketch(Plane.XY.offset(CAM_PCB_THICK_MM)):
            RectangleRounded(M12_MOUNT_BASE_XY_MM, M12_MOUNT_BASE_XY_MM, 1.5)
        extrude(amount=6.0)
        with Locations(Pos(0.0, 0.0, CAM_PCB_THICK_MM + 6.0)):
            Cylinder(radius=0.5 * M12_BARREL_OD_MM, height=7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            Cylinder(radius=5.5, height=7.4, align=(Align.CENTER, Align.CENTER, Align.MIN), mode=Mode.SUBTRACT)
        # Rear 22-pin FPC housing
        with Locations(Pos(0.0, -9.0, 0.0)):
            Box(16.4, 4.8, 1.85, align=(Align.CENTER, Align.CENTER, Align.MAX))
    cam_solid = bp_cam.part.solid().moved(Pos(0.0, 0.0, z_cam_exp))

    # 5. 4x M2 x 3.2 mm OD x 4.0 mm Knurled Brass Heat-Set Inserts (Z = +37 mm)
    ins_proto = make_heatset_insert(2.0, 3.25, 4.0)
    inserts = [ins_proto.moved(Pos(x, y, 37.0)) for x, y in cam_34_pts]

    # 6. AOS 5 V5.1 7075-T6 Aluminum Cage Side Plates (X = +-26 mm)
    cage_plates = []
    for sx in (-1.0, +1.0):
        x_p = sx * 26.0
        plate_box = (
            Pos(x_p, CAGE_PIVOT_Y_MM, CAGE_PIVOT_Z_MM)
            * Rot(-PITCH_UPTILT_DEG, 0.0, 0.0)
            * Box(2.0, 13.5, 7.2)
        )
        for yh, zh in cage_yz:
            hc = Pos(x_p, yh, zh) * Rot(0.0, 90.0, 0.0) * Cylinder(radius=1.10, height=4.0)
            plate_box = plate_box - hc
        cage_plates.append(plate_box.solid())

    # 7. Side M2 Steel Washers (X = +-37 mm) + M2 x 6 mm Lock Screws (X = +-45 mm)
    side_washers_and_screws = []
    w_side_proto = make_washer(2.2, 5.0, 0.5, axis_dir="-X")
    for sx in (-1.0, +1.0):
        s_dir = "-X" if sx > 0 else "+X"
        scr_proto = make_shcs(2.0, 6.0, 3.8, 2.0, axis_dir=s_dir)
        for yh, zh in cage_yz:
            side_washers_and_screws.append(w_side_proto.moved(Pos(sx * 36.5, yh, zh)))
            side_washers_and_screws.append(scr_proto.moved(Pos(sx * 45.0, yh, zh)))

    # 8. Depaneled TDK ICM-42688-P 1 kHz SPI IMU Satellite PCB (Z = -20 mm)
    imu_step_path = HW_ROOT / "kicad" / "icm42688p_nose_imu.step"
    z_imu_exp = -20.0
    if imu_step_path.exists():
        imp = Pos(0.0, Y_IMU_OFFSET_MM, z_imu_exp - IMU_PCB_THICK_MM) * import_step(str(imu_step_path))
        imu_solids = list(imp.solids())
    else:
        with BuildPart() as bp_imu:
            with BuildSketch(Plane.XY.offset(z_imu_exp - IMU_PCB_THICK_MM)):
                with Locations((0.0, Y_IMU_OFFSET_MM)):
                    Rectangle(IMU_PCB_W_MM, IMU_PCB_H_MM)
                with Locations(imu_pts):
                    Circle(radius=1.10, mode=Mode.SUBTRACT)
            extrude(amount=IMU_PCB_THICK_MM)
        imu_solids = [bp_imu.part.solid()]

    # 9. Rear 4x M2 x 4 mm Bare Screws (Z = -36 mm, pointing +Z, NO washer!)
    m2_4_up = make_shcs(2.0, 4.0, 3.8, 2.0, axis_dir="+Z")
    rear_screws = [m2_4_up.moved(Pos(x, y, -36.0)) for x, y in imu_pts]

    groups = [
        ExplodedGroup(
            callout_num=1,
            title="Front Camera Screws",
            spec="M2 × 6 mm SHCS/BHCS",
            qty="4×",
            note="Threads 3.9 mm into brass inserts (5); purple Loctite 222 OK on metal insert",
            category="fastener",
            solids=front_screws,
            anchor_3d=(+17.0, -17.0, 113.0),
            side="right",
        ),
        ExplodedGroup(
            callout_num=2,
            title="Insulating M2 Washers",
            spec="M2 × 0.5 mm (PETG/Nylon)",
            qty="4×",
            note="Printable (0.2 mm nozzle, 5×0.10 mm layers) or nylon; protects B0429 mask",
            category="fastener",
            solids=front_washers,
            anchor_3d=(-17.0, -17.0, 98.3),
            side="left",
        ),
        ExplodedGroup(
            callout_num=3,
            title="Arducam LN008 Fisheye Lens",
            spec="M25156H14 (1.56 mm, 650nm IR)",
            qty="1×",
            note="1/2.5\" ~143° HFOV @ 720p120; lock focus w/ VC-3 or E6000 (no Loctite on plastic!)",
            category="optics_rf",
            solids=[lens_solid],
            anchor_3d=(8.5, -5.0, 86.0),
            side="right",
        ),
        ExplodedGroup(
            callout_num=4,
            title="Arducam B0429 GS Camera",
            spec="UC-846 AR0234CS + 13mm Holder",
            qty="1×",
            note="38×38 mm PCB, 34×34 mm M2 grid; wire XVS+GND pads to IMU J_FSYNC",
            category="pcb",
            solids=[cam_solid],
            anchor_3d=(-19.0, -12.0, z_cam_exp + 1.0),
            side="left",
        ),
        ExplodedGroup(
            callout_num=5,
            title="M2 Brass Heat-Set Inserts",
            spec="M2 × 3.2 mm OD × 4.0 mm L",
            qty="4×",
            note="Press flush into front Ø3.20×4.20 mm bosses @ 215°C (skip 3.5 mm OD inserts)",
            category="fastener",
            solids=inserts,
            anchor_3d=(+17.0, -17.0, 39.0),
            side="right",
        ),
        ExplodedGroup(
            callout_num=6,
            title="Monolithic Nose Housing",
            spec="PA12-CF / PETG-CF (or 7075 CNC)",
            qty="1×",
            note="Support-free flat print (Z=0 rear datum); rigid coaxial camera-to-IMU bulkhead",
            category="printed",
            solids=[housing_3dp],
            anchor_3d=(-21.0, -16.0, 26.5),
            side="left",
        ),
        ExplodedGroup(
            callout_num=7,
            title="AOS 5 V5.1 Aluminum Cage",
            spec="7075-T6 Side Plates (20.0 mm)",
            qty="2×",
            note="Frame front cage; remove stock DJI silicone gummies for rigid hard-mount",
            category="metal",
            solids=cage_plates,
            anchor_3d=(-26.0, -3.5, 6.6),
            side="left",
        ),
        ExplodedGroup(
            callout_num=8,
            title="Side Cage Screws & Steel Washers",
            spec="M2 × 6 mm + M2 Steel Washers",
            qty="4× + 4×",
            note="Real steel washers bridge 2 mm slot; 3.5 mm bite into +28° teardrop bores (no 4 mm!)",
            category="fastener",
            solids=side_washers_and_screws,
            anchor_3d=(+44.0, cage_yz[0][0], cage_yz[0][1]),
            side="right",
        ),
        ExplodedGroup(
            callout_num=9,
            title="ICM-42688-P Nose IMU PCB",
            spec="18.6 × 19.0 mm Breakaway PCBA",
            qty="1×",
            note="Depaneled from carrier panel; bare F.Cu seats flush at Z=0 coaxial (X=0,Y=0)",
            category="pcb",
            solids=imu_solids,
            anchor_3d=(-9.3, Y_IMU_OFFSET_MM - 6.0, z_imu_exp - 0.8),
            side="left",
        ),
        ExplodedGroup(
            callout_num=10,
            title="Rear IMU Self-Tap Screws",
            spec="M2 × 4 mm Bare (NO Washer)",
            qty="4×",
            note="2.4 mm bite in Ø1.80×4.20 mm blind bores (or M2×6 + 2× washers; never bare M2×6!)",
            category="fastener",
            solids=rear_screws,
            anchor_3d=(+IMU_HOLE_X_MM, IMU_HOLE_Y_BOT_MM, -37.0),
            side="right",
        ),
    ]

    trails = (
        # Front 4 corner axes (screws -> washers -> B0429 -> inserts -> housing Z=29)
        [ExplosionTrail((x, y, 106.0), (x, y, Z_CAM_SEAT_MM)) for x, y in cam_34_pts]
        # Optical lens centerline
        + [ExplosionTrail((0.0, 0.0, 75.0), (0.0, 0.0, z_cam_exp + 14.6), color="#b45309")]
        # Side cage lock horizontal axes
        + [ExplosionTrail((sx * 44.0, yh, zh), (sx * 10.0, yh, zh)) for sx in (-1.0, +1.0) for yh, zh in cage_yz]
        # Rear IMU 4 corner axes (M2x4 -> IMU PCB -> housing Z=0)
        + [ExplosionTrail((x, y, -32.0), (x, y, 0.0)) for x, y in imu_pts]
    )

    svg_path = HERE / "exploded_nose_assembly_schematic.svg"
    png_path = HERE / "exploded_nose_assembly_schematic.png"
    comp = render_exploded_schematic(
        sheet_title="WORLDLOCK FPV (ar_fpv) — EXPLODED SCHEMATIC 1/3: CAMERA-IMU NOSE ASSEMBLY",
        sheet_subtitle="Monolithic AOS 5 V5.1 +28.0° Hard-Mount • Arducam B0429 (AR0234CS) + LN008 Fisheye • Coaxial ICM-42688-P 1 kHz SPI IMU",
        groups=groups,
        trails=trails,
        svg_out_path=svg_path,
        png_out_path=png_path,
        view_dir=(1.20, -1.35, 0.78),
    )
    print(f"WROTE: {svg_path} & {png_path}")
    return comp


result = build_exploded_nose()
