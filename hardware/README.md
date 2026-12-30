# WorldLock FPV (`ar_fpv`) — Hardware CAD, PCBs & Exploded Assembly Schematics

This directory contains all **100% support-free 3D-printable mechanical CAD** (`Build123d` / `OpenCASCADE` `.step` + pre-oriented `*_print.stl`), **4-layer KiCad 9 electronics & JLCPCB production packs**, and **vector OpenCASCADE hidden-line-removed (`.svg`) exploded assembly schematics** for the physical drone and unified ground station mast.

---

## Directory Map

| Subdirectory / Doc | Role | Primary CAD / Production Artifacts |
| :--- | :--- | :--- |
| [`physical_drone_bom.md`](physical_drone_bom.md) | Authoritative `~85.7 g` single-camera `Orange Pi CM5` + `Arducam B0429` + `ICM-42688-P` + `WTRTK-M20` + `ALFA Drone36` drone & ground-kit Bill of Materials | Mass/power/cost rollup, `6S` LiPo sizing, and airborne interconnect diagram |
| [`camera_imu_nose_assembly/`](camera_imu_nose_assembly/) | Monolithic `+28.0°` hard-mounted `Arducam B0429` (`AR0234CS`) + `LN008` fisheye + coaxial `ICM-42688-P` `1 kHz` SPI IMU nose bulkhead for the `iFlight AOS 5 V5.1` (`20.0 mm` aluminum cage) | [`aos5_v51_arducam_imu_housing_3dp_print.stl`](camera_imu_nose_assembly/aos5_v51_arducam_imu_housing_3dp_print.stl), [`aos5_v51_arducam_imu_housing_cnc.step`](camera_imu_nose_assembly/aos5_v51_arducam_imu_housing_cnc.step), [`aos5_v51_camera_imu_nose_assembly.step`](camera_imu_nose_assembly/aos5_v51_camera_imu_nose_assembly.step) |
| [`cm5_carrier/mechanical/`](cm5_carrier/mechanical/) | `AOS 5 V5.1` top-plate mezzanine saddle, `3.00 mm` `DF40` stack-height spacers, ventilated ram-air roof guard, and `11-min` dry-fit calibration coupon for the `Xunlong Orange Pi CM5` (`RK3588S`) | [`aos5_v51_cm5_mezzanine_saddle_print.stl`](cm5_carrier/mechanical/aos5_v51_cm5_mezzanine_saddle_print.stl), [`aos5_v51_cm5_roof_guard_print.stl`](cm5_carrier/mechanical/aos5_v51_cm5_roof_guard_print.stl), [`aos5_v51_m25_3mm_spacer_print.stl`](cm5_carrier/mechanical/aos5_v51_m25_3mm_spacer_print.stl), [`aos5_v51_test_coupon_print.stl`](cm5_carrier/mechanical/aos5_v51_test_coupon_print.stl) |
| [`kicad/`](kicad/) & [`jlcpcb_submission/`](jlcpcb_submission/) | 4-layer panelized `opi_cm5_minimal_carrier` (`58 × 42 mm`) + breakaway `icm42688p_nose_imu` (`18.6 × 19.0 mm`) KiCad project, Gerbers, BOM, and CPL | [`opi_cm5_minimal_carrier.kicad_pcb`](kicad/opi_cm5_minimal_carrier.kicad_pcb), [`icm42688p_nose_imu.step`](kicad/icm42688p_nose_imu.step), [`JLCPCB_ORDER_SPEC.md`](jlcpcb_submission/JLCPCB_ORDER_SPEC.md) |
| [`ground_mast/`](ground_mast/) | Unified `Bosch BT160` + `5/8"-11` GNSS survey pole passive rotary mast head housing `2× ALFA Drone36`, `Noctua NF-A4x20 5V` cooling plenum, `2× AXII 2 Omnis`, `2×` 2-axis `AXII 2 Patch` turrets, `Kingwin KWI-TPHUB07` quick-release basket, and `Holybro H-RTK F9P Base` holster | [`PRINT_AND_ASSEMBLY_README.md`](ground_mast/PRINT_AND_ASSEMBLY_README.md), [`unified_ground_mast_assembly.step`](ground_mast/unified_ground_mast_assembly.step), `7× *_print.stl` + `ground_mast_dryfit_coupon_print.stl` |

---

## 1. Camera-IMU Nose Assembly (`camera_imu_nose_assembly/`)

![Exploded Schematic 1/3 — Camera-IMU Nose Assembly](camera_imu_nose_assembly/exploded_nose_assembly_schematic.svg)

- **Print Pose & Material:** [`aos5_v51_arducam_imu_housing_3dp_print.stl`](camera_imu_nose_assembly/aos5_v51_arducam_imu_housing_3dp_print.stl) prints flat on its `Z = 0.00 mm` rear IMU datum face in **PA12-CF** or **PETG-CF** (`0.40 mm` nozzle, `0.20 mm` layers, `4` walls, **Supports = OFF**).
- **Critical Fastener Rules (Standardized on `M2 × 4 mm` & `M2 × 6 mm` Only):**
  1. **Front `Arducam B0429` (`4×` corners on `34 × 34 mm` grid):** Press `4× M2 × 3.2 mm OD × 4.0 mm` knurled brass heat-set inserts flush at `210–220 °C`, then fasten with **`4× M2 × 6 mm`** + **`4× M2 × 0.5 mm` PETG/nylon insulating washers**. Lock `LN008` (`M25156H14`) focus with **Vibra-Tite VC-3** or **E6000** (never anaerobic Loctite on plastic `M12` threads).
  2. **Side `AOS 5 V5.1` Aluminum Cage (`2×` per side at `+28.0°`):** Remove stock silicone gummies completely. Fasten with **`4× M2 × 6 mm`** + **`4× M2` steel washers** (`3.50 mm` self-tap bite; never use plastic washers or `4 mm` screws across the `2 mm` cage slot).
  3. **Rear `ICM-42688-P` Breakaway IMU (`4×` blind bores, `4.20 mm` deep):** Fasten directly into `Ø1.80 mm` self-tap bosses using **`4× M2 × 4 mm` bare (NO washer)** (`2.40 mm` bite — never use bare `M2 × 6 mm`, which bottoms out before clamping).

---

## 2. Orange Pi CM5 Top-Plate Mezzanine (`cm5_carrier/mechanical/`)

![Exploded Schematic 2/3 — Orange Pi CM5 Mezzanine](cm5_carrier/mechanical/exploded_cm5_mezzanine_schematic.svg)

- **SoM Pinout Guard:** Wired exclusively for the **Xunlong Orange Pi CM5 (`RK3588S`, 8GB LPDDR4X + 32GB eMMC)** — *not* Radxa CM5 compatible. Complete the multimeter voltage gate in [`PRINT_AND_BUILD_README.txt`](PRINT_AND_BUILD_README.txt) before seating the SoM.
- **Assembly Order Matters:**
  1. **Step 1 (`M3` Saddle First!):** Bolt [`aos5_v51_cm5_mezzanine_saddle_print.stl`](cm5_carrier/mechanical/aos5_v51_cm5_mezzanine_saddle_print.stl) to the `AOS 5 V5.1` top carbon plate (`30.5 × 32.0 mm` grid) using **`4× M3 × 12 mm` SHCS** *before* seating the carrier PCB over the counterbores.
  2. **Step 2 (`DF40` + `3.00 mm` Spacers):** Seat `opi_cm5_minimal_carrier` (`J_CAM` facing `+X` nose), place **`4× M2.5 × 3.00 mm` spacers** ([`aos5_v51_m25_3mm_spacer_print.stl`](cm5_carrier/mechanical/aos5_v51_m25_3mm_spacer_print.stl), printed at `0.10 mm` layer height = `30` exact layers), and click the `Orange Pi CM5` straight down onto `JP1`/`JP2`/`JP3`.
  3. **Step 3 (`Heatsink` + `Roof Guard`):** Adhere the `25 × 25 × 5 mm` finned heatsink (fins running fore-aft), flip [`aos5_v51_cm5_roof_guard_print.stl`](cm5_carrier/mechanical/aos5_v51_cm5_roof_guard_print.stl) `180°` onto the CM5 corners, and tighten **`4× M2.5 × 25 mm` SHCS** diagonally until snug (`6.4 mm` self-tap into saddle posts).

---

## 3. Unified Ground Station & RTK Mast (`ground_mast/`)

![Exploded Schematic 3/3 — Unified Ground & RTK Mast](ground_mast/exploded_ground_mast_schematic.svg)

- **Survey-Isolated Passive Rotary Architecture:** The `5/8"-11` GNSS extension pole clamps **only** [`mast_stationary_base_journal_print.stl`](ground_mast/mast_stationary_base_journal_print.stl) onto the `Bosch BT160` tripod head. Loosening the **`M4 × 25 mm` + wingnut** split-collar pinch bolt lets you pan the entire `4-antenna` `5.8 GHz LHCP` `WFB-ng` diversity crossbar without disturbing your surveyed `Holybro H-RTK F9P Base` phase center by a millimeter.
- **Flat Workbench & 1-Second Quick Release:** Every part stays at `Z ≥ 0.00 mm`, leaving a `48 mm` sheltered downward plug bay under the `Kingwin KWI-TPHUB07` `7-port` metal USB hub so the assembled mast head sits flat on a workbench with all USB cables plugged in. See [`ground_mast/PRINT_AND_ASSEMBLY_README.md`](ground_mast/PRINT_AND_ASSEMBLY_README.md) for full print-plate & field rigging instructions.

---

## Regenerating the Exploded Schematics

All three `.svg`, `.png`, and `.step` exploded schematics are generated deterministically from the genuine 3D B-Rep models via [`exploded_schematic_renderer.py`](exploded_schematic_renderer.py) (`OpenCASCADE HLRBRep_Algo` multi-body hidden-line projection):

- [`camera_imu_nose_assembly/generate_exploded_nose_schematic.py`](camera_imu_nose_assembly/generate_exploded_nose_schematic.py)
- [`cm5_carrier/mechanical/generate_exploded_cm5_mezzanine_schematic.py`](cm5_carrier/mechanical/generate_exploded_cm5_mezzanine_schematic.py)
- [`ground_mast/generate_exploded_ground_mast_schematic.py`](ground_mast/generate_exploded_ground_mast_schematic.py)
