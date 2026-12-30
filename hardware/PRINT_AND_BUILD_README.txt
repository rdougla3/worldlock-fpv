================================================================================
WORLDLOCK FPV (ar_fpv) — ORANGE PI CM5 (RK3588S) CARRIER & AOS 5 V5.1 MOUNT
START-HERE PRINT, MULTIMETER & FAIL-EARLY ASSEMBLY GUIDE
================================================================================

0. CRITICAL COMPATIBILITY & SAFETY RULES
--------------------------------------------------------------------------------
[!] NOT RADXA CM5 COMPATIBLE:
    This carrier is wired specifically to the authentic Xunlong Orange Pi CM5
    (8GB LPDDR4X + 32GB eMMC, Rockchip RK3588S). Do NOT install a Radxa CM5;
    their U-shaped 3x100-pin DF40 footprints look identical mechanically but
    have incompatible power/IO pinouts.

[!] STRICT 3.3V vs 1.8V GPIO PROTECTION:
    R3 (0-ohm) ties JP1-78 (GPIO_VREF) to JP1-84/86 (VCC_3V3_S3 = 3.3V). All
    external drone ports (J_IMU, J_CAM, J_FC, J_RTK, J_DBG) use verified 3.3V
    pins ONLY. Zero 1.8V-only Orange Pi CM5 banks are exposed on any header.

1. STEP 0a — PRINT THE 11-MINUTE DRY-FIT TEST COUPON FIRST!
--------------------------------------------------------------------------------
File: cm5_carrier/mechanical/aos5_v51_test_coupon_print.stl (~4.5 g, ~11 min)
Printer-Agnostic Slicer Settings (All 3 Printed Parts):
  - Material      : PETG, ASA, or PA12-CF (recommended for drone vibration/heat;
                    PLA+ acceptable for bench dry-fit coupon)
  - Supports      : OFF (0.00% overhang > 45 deg across all 3 parts!)
  - Bed Pose      : Flat as exported (z = 0.00 mm) — do NOT re-orient
  - Nozzle / Layer: 0.40 mm nozzle, 0.20 mm layer height
  - Walls / Infill: 4 perimeter walls, 5 top/bottom layers, 35% gyroid infill

Dry-Fit Checks with `aos5_v51_test_coupon_print.stl`:
  1. Drop the two Ø3.30 mm M3 holes onto your AOS 5 V5.1 top-plate standoffs to
     confirm the exact 32.00 mm lateral hole pitch.
  2. Thread one M2.5 screw straight into the Ø2.40 mm self-tap boss (stop the
     moment it seats snug!) and slide one M2.5 screw freely through the Ø2.80 mm
     clearance boss.
  3. Test-slide your USB-C flashing cable plug (12.6 mm gauge notch) and 6-pin
     JST-GH housing (11.2 mm gauge notch).

2. STEP 0b — PRINT THE MODULAR MEZZANINE SADDLE & VENTILATED ROOF GUARD
--------------------------------------------------------------------------------
  1. cm5_carrier/mechanical/aos5_v51_cm5_mezzanine_saddle_print.stl (~8.2 g, supports OFF)
     - Suggest light-gray filament so counterbored M3 holes and cable routing
       corridors are easy to inspect visually.
  2. cm5_carrier/mechanical/aos5_v51_cm5_roof_guard_print.stl (~7.8 g, supports OFF)
     - Prints upside-down flat on its top armor face (0% overhang); flips 180°
       during final assembly over the Orange Pi CM5 heatsink.
  3. camera_imu_nose_assembly/aos5_v51_arducam_imu_housing_3dp_print.stl (~20.1 g, supports OFF)
     - Prints flat on its z=0.00 mm rear IMU datum face (<=1.3% overhang, supports OFF)
       with 4x Ø3.20 mm M2 brass heat-set insert pockets for the Arducam B0429 (34x34 mm)
       corners, 4x M2 coaxial bosses for the depaneled 18.6x19.0 mm ICM-42688-P satellite
       PCB, and +28.0 deg pitch-indexed M2 bores for the 20.0 mm AOS 5 V5.1 aluminum cage
       (remove stock DJI silicone gummies for rigid hard-mount!).
     - CNC Alternative: Send `camera_imu_nose_assembly/aos5_v51_arducam_imu_housing_cnc.step` to a CNC
       shop in 7075-T6 or 6061-T6 aluminum (tap all Ø1.60 mm holes M2x0.4).

3. STEP 0c — PRE-SOM MULTIMETER GATE (BEFORE INSTALLING ORANGE PI CM5!)
--------------------------------------------------------------------------------
  [ ] Check 1: Resistance J_VBAT(+) to GND > 50 kOhm (no solder short).
  [ ] Check 2: Resistance +5V_BUCK (C7+) and +5V_SYS (C5+) to GND > 10 kOhm.
  [ ] Check 3: Power J_VBAT from 20V current-limited bench PSU (0.3A limit)
               WITH NO CM5 PLUGGED IN -> confirm +5V_BUCK = 5.19V +- 0.08V,
               +5V_SYS = 5.16V +- 0.08V, and +3V3_SENS (C9+) = 3.30V +- 0.04V.
  [ ] Check 4: Confirm U3 (LM66200DRLR Dual Ideal Diode Mux) blocks +5V_BUCK
               from backfeeding J_USBC VBUS (< 0.02V on J_USBC VBUS when
               powered from J_VBAT alone) and isolates J_WFB/J_RTK when powered
               solely from USB-C during bench MASKROM eMMC flashing.

4. STEP 0d — 4-STEP MECHANICAL ASSEMBLY ON AOS 5 V5.1 (`1` Frame Screw Size!)
--------------------------------------------------------------------------------
  - Step 1: Bolt `mezzanine_saddle` to the AOS 5 V5.1 top carbon plate using
            4x M3x12 mm socket-head cap screws (Ø8 mm hex driver drops straight
            into the 4 recessed counterbores).
  - Step 2: Seat the 58x42 mm carrier PCB (`CAM CSI0` nose facing forward toward
            the AOS 5 V5.1 CNC aluminum camera cage) onto the 4 corner posts,
            place the 4x 3.0 mm M2.5 nylon spacers over `MH1..MH4`, and press
            the Orange Pi CM5 evenly onto `JP1`, `JP2`, `JP3`.
  - Step 3: Stick the 25x25x5 mm finned aluminum heatsink onto the RK3588S SoC,
            flip `roof_guard` over the CM5, and secure all 4 corners with 4x
            M2.5x25 mm screws (20.0 mm through-stack + 5.0-6.4 mm saddle thread
            engagement; snug plastic-thread torque only — never strip!).
  - Step 4: Plug locking harnesses into the 360-degree side perimeter:
            * Nose (+X) : `J_CAM` (22P 0.5mm Arducam AR0234 CSI0 FPC; external
                          XVS/GND pad on camera PCB ties to `J_IMU` J_FSYNC)
            * South (+Y): `J_FC` (6P GH to Kakute H7 v1.5, Pin 1 NC) + `J_DBG`
                          (3P GH UART2) + `J_IMU` (8P GH SPI0 + FSYNC + DRDY)
            * Tail (-X) : `J_WFB` (4P GH to lower-deck ALFA Drone36 / BL-M8812EU2) +
                          `J_RTK` (6P GH to WTRTK-M20) + `J_VBAT` (6S XT30/FC VBAT)
            * North (-Y): `J_USBC` + `J_CAM2` (spare 22P 0.5mm Arducam 2-lane
                          MIPI CSI1 / DPHY0_RX + independent I2C6) + `SW1` (MASKROM)

5. STEP 0e — CAMERA-IMU NOSE ASSEMBLY & COMPLETE FASTENER / INSERT SCHEDULE
--------------------------------------------------------------------------------
A. CM5 Carrier Top-Plate Mezzanine (`cm5_carrier/mechanical/`):
   - 4x M3 x 12 mm SHCS             : Saddle -> AOS 5 V5.1 top-plate M3 standoffs
   - 4x M2.5 x 25 mm SHCS           : Roof guard -> CM5 -> spacer -> carrier -> Ø2.40 mm self-tap saddle posts
   - 4x M2.5 Spacers (3.00 mm)      : Printable (`aos5_v51_m25_3mm_spacer_print.stl`) or nylon; matches 3.0 mm DF40 stack

B. Arducam B0429 + ICM-42688-P Nose Housing (`camera_imu_nose_assembly/` — Standardized on M2x4 & M2x6 Only):
   - Front Arducam B0429 PCB (4x holes on 34x34 mm grid):
     * 3DP Version : Press 4x M2 knurled brass heat-set inserts (3.2 mm OD x 4.0 mm L)
                     flush into the Ø3.20 x 4.20 mm front corner pockets, then secure with
                     4x M2 x 6 mm SHCS/BHCS + 4x M2 x 0.5 mm PETG/nylon insulating washers.
     * CNC Version : Tap M2x0.4 into the 4x Ø1.60 x 4.60 mm blind bores; use 4x M2 x 6 mm SHCS/BHCS +
                     4x M2 x 0.5 mm insulating washers + purple Loctite 222 (3.90 mm engagement).
   - Rear ICM-42688-P Satellite PCB (4x blind holes, 4.20 mm deep at Z = 0.00 mm):
     * 3DP Version : Direct self-tap into Ø1.80 x 4.20 mm bores (no heat-set insert here so
                     the 2.24 mm outer wall to the 19.88 mm cage cheek never heat-bulges) using
                     4x M2 x 4 mm SHCS/BHCS BARE (NO washer -> 2.40 mm bite; or M2 x 6 mm + 2x
                     0.5 mm washers; NEVER bare M2 x 6 mm or it will bottom out at 4.20 mm!).
     * CNC Version : Tap M2x0.4 (blind 4.20 mm); use 4x M2 x 4 mm SHCS/BHCS + Loctite 222.
   - Side AOS 5 V5.1 20.0 mm Aluminum Camera Cage Lock (4x horizontal blind holes, 2 per side):
     * Remove the AOS 5 V5.1 stock silicone camera gummies completely.
     * 3DP Version : Direct self-tap into Ø1.80 x 4.20 mm horizontal teardrop bores using
                     4x M2 x 6 mm BHCS/SHCS + 4x M2 STEEL flat washers (0.5 mm; bridges 2 mm slot
                     for 3.50 mm bite — do NOT use M2 x 4 mm or plastic washers on the cage slot!).
     * CNC Version : Tap M2x0.4 (blind 3.90 mm); use 4x M2 x 6 mm + 2x M2 steel washers per screw
                     (or M2 x 5 mm + 1x steel washer) + Loctite 222.
================================================================================
