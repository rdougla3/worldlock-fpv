# JLCPCB 4-Layer Fabrication & Double-Sided PCBA Order Specification

**Board:** `opi_cm5_minimal_carrier` (`v0.3` 2-Design Breakaway Panel) — Minimalistic 4-Layer Drone Carrier (`58.00 × 42.00 mm`) + Mouse-Bite Breakaway **`ICM-42688-P` Rigid Camera-Nose IMU Satellite (`18.60 × 19.00 mm`)**  
**Target Airframe & Camera:** **AOS 5 V5.1** Top-Plate Mezzanine + `20.00 mm` Front Aluminum Camera Cage (`+28°` Hard-Mounted **Arducam `B0429` (`UC-846` `AR0234CS`)** + `ICM-42688-P` Nose Housing)  
**Overall Panel Envelope:** `58.00 × 64.00 × 1.60 mm` (**`Different Design = 2`**, comfortably under JLCPCB's `100 × 100 mm` base tier)  
**Electrical Compatibility Warning:** Wired strictly to **Xunlong Orange Pi CM5 Core V1.1** (`OPi_CM5_CORE_V1.1.pdf` / `OPI_CM5_BASE_V1_2.pdf`). **DO NOT** plug a Radxa CM5 into `JP1`/`JP2`/`JP3` — although both modules use a U-shaped `3 × 100-pin` Hirose `DF40` layout, their power and signal pinouts are incompatible.

---

## 1. Files to Upload to JLCPCB

| Upload Step | File in `jlcpcb_submission/` | Purpose |
| :--- | :--- | :--- |
| **Step 1 — Gerber & Drill Archive** | `gerbers_jlcpcb.zip` | 4 copper layers (`F.Cu`, `In1.Cu`, `In2.Cu`, `B.Cu`), solder mask, paste, silkscreen, 2-loop `Edge.Cuts` (carrier + `3.0 mm` milled routing slot + `18.6×19.0 mm` IMU satellite), and Excellon PTH + NPTH `.drl` drill files (including `12× Ø0.50 mm` mouse-bite perforations) |
| **Step 2 — Bill of Materials (PCBA)** | `bom_jlcpcb.csv` | All `73` SMD placements across both sub-boards mapped to verified LCSC `Cxxxxxx` part numbers (`37` unique lines — `J_CAM` & `J_CAM2` share `C49260526`, and all IMU/CAM2 passives share existing feeders!) |
| **Step 3 — Component Placement (CPL)** | `cpl_jlcpcb.csv` | Exact courtyard-centered XY centroids (`mm` from panel lower-left `(0, 0)`) and JLCPCB 3D Bottom-mirrored rotations for `Top` (`JP1`, `JP2`, `JP3`) and `Bottom` (`70` carrier + IMU components) |
| **Reference 3D STEP Models** | `opi_cm5_panel_with_imu.step`, `opi_cm5_minimal_carrier.step`, `icm42688p_nose_imu.step` | Combined panel STEP + depaneled multi-solid STEP assemblies for top-plate mezzanine & front camera-IMU housing verification |

---

## 2. Exact JLCPCB PCB Order Form Selections

- **Base Material:** `FR-4` (`TG155` or standard `TG135–140`)
- **Layers:** `4`
- **Dimensions:** `58.0 mm × 64.0 mm`
- **Different Design:** **`2`** *(Mandatory — declares the CM5 Carrier + Mouse-Bite Breakaway `ICM-42688-P` Satellite so CAM review passes with zero engineering hold!)*
- **Delivery Format:** `Single PCB` (customer-panelized mouse-bite tab already included in `Edge.Cuts` + NPTH drills; JLCPCB Standard SMT adds temporary conveyor edge rails automatically)
- **PCB Thickness:** `1.6 mm`
- **Impedance Control:** `Yes` -> Select stackup **`JLC04161H-7628`**
  - `L1 (F.Cu)` `0.035 mm` (`1 oz`) — Orange Pi CM5 `DF40` receptacles, coupled `100 Ω` `MIPI_CSI0_RX` & `90 Ω` `USB 2.0` differential microstrips, + local GND shield pour
  - `Prepreg 7628` (`0.2104 mm`, $\varepsilon_r \approx 4.4$)
  - `L2 (In1.Cu)` `0.0175 mm` (`0.5 oz`) — **Unbroken Solid `GND` Reference Plane**
  - `Core` (`1.065 mm`)
  - `L3 (In2.Cu)` `0.0175 mm` (`0.5 oz`) — Low-speed GPIO/UART/I2C routing + stitched GND reference fill
  - `Prepreg 7628` (`0.2104 mm`)
  - `L4 (B.Cu)` `0.035 mm` (`1 oz`) — `5.19V/5A` `6S` Buck (`U1`), `LM66200` Dual Ideal Diode Mux (`U3`), `3.3V` Sensor LDO (`U2`), `JST-GH` / `22P Arducam FPC` / `USB-C` connectors + GND pour
- **Surface Finish:** **`ENIG` (`Immersion Gold`, `1U"` )** — *Strongly recommended over HASL for `0.40 mm`-pitch `3 × 100-pin` Hirose `DF40` coplanarity and zero solder bridging.*
- **Via Covering:** **`Plugged` (`Epoxy Filled & Capped` / `Solder Mask Plugged` — included as free upgrade on 4-layer ENIG)**
- **Min Via Hole Size / Diameter:** **`0.3mm/(0.4/0.45mm)`** (Standard \$0-surcharge 4-layer tier — all vias use `0.30 mm` drills with `0.45–0.54 mm` pads!)
- **Remove Order Number:** `Specify a location` (or `Yes`)

---

## 3. Exact JLCPCB PCBA (SMT Assembly) Selections

- **Assembly Side:** **`Both Sides`** (`Top` has `JP1, JP2, JP3`; `Bottom` has `U1, U2, U3, L1, D1, D3, D4, J_CAM, J_CAM2, J_USBC, J_IMU (8P), J_FC (6P), J_RTK (6P), J_WFB (4P), J_DBG (3P), SW1`, and passives)
- **PCBA Type:** `Economic` or `Standard` (note: double-sided + fine-pitch `0.40 mm` `C56379534` routes through Standard SMT automatically on JLCPCB)
- **Confirm Parts Placement:** **`Yes` (Mandatory)**
  - In JLCPCB's 3D DFM / Pin-1 Preview screen before checkout, visually confirm:
    1. **`JP1` & `JP2` (`C56379534` `SH-40HC(3.0)-100DS-0.4V(51)`, Top):** Pin `1` dot sits at the **bottom-right** pad (`+9.80, +1.32 mm` from connector center); **`JP3` (`C56379534`, Top):** rotated along the **left edge** matching the U-shaped Orange Pi CM5 outline.
    2. **`U1` (`SCT2450STER`, `C509400`, Bottom):** Pin `1` (`BOOT`) faces toward `C14` (`+Y` south-west); exposed thermal pad `9` has `6×` thermal GND vias and `4×` windowed paste apertures.
    3. **`U3` (`LM66200DRLR`, `C3235556`, Bottom):** `SOT-583-8` Dual Ideal Diode Mux between `J_USBC` and `C5/C6/C18`; Pin `1` (`GND`) at top-right (`+X, -Y` in bottom view).
    4. **`U2` (`RT9013-33GB`, `C47773`, Bottom):** `5-pin` `500 mA` `3.3 V` LDO in `SOT-23-5` (`CPL Rotation = 90.0°`: `3` pins on East/Right in bottom view = `+5V_SYS`/`GND`/`EN`, `2` pins on West/Left = `NC`/`+3V3_SENS`).
    5. **`D1` (`SMBJ28A`, `C7466434`) & `LED1`/`LED2` (`C965805` Yellow-Green / `C2286` Red Basic):** Cathode bar (`Pad 1`) on `D1` faces North (`-Y`, `+VBAT_6S`); cathode bars (`Pad 1`) on `LED1`/`LED2` face East (`+X`, `GND`).
    6. **`J_USBC` (`C165948`, `CPL Rotation = 0.0°`), `J_CAM` & `J_CAM2` (`C49260526`, 22P Arducam CSI0 Nose + CSI1 North Aux), `J_IMU` & `J_IMU2` (`C225131` `A1257WR-S-8P`, 8P GH), `J_FC`/`J_RTK` (`C133065`, 6P GH), `J_WFB` (`C189895`, 4P GH), `J_DBG` (`C514175`, 3P GH):** All connector mating openings face **outward** over unobstructed outer PCB edges (`J_CAM2` sits recessed inside `Y = 79.00 mm` with `100%` open air in front of both `J_USBC` and `J_CAM2` even before depaneling)!
    7. **`U4` (`ICM-42688-P`, `C1850418`, `3.0 × 2.5 mm` `LGA-14` on Nose IMU Satellite `B.Cu`):** Confirm `3.00 mm` `4-pin` edges run along `X`, `2.50 mm` `3-pin` edges run along `Y`, and Pin `1` (`SDO`) aligns with the white `B.SilkS` Pin-1 dot at the **North-East** pad (`+X, -Y` in KiCad top-down / Top-Left when viewing `B.Cu` directly, matching the `+Y^  +X>` MEMS axis legend on `B.SilkS`).
- **Depaneling Note:** Before or after bench testing (`J_IMU` can be plugged directly into `J_IMU2` via an 8-pin Dronecode `1-to-1` `JST-GH` harness right on the bench before depaneling!), nip the two `3.0 mm` mouse-bite breakaway tabs cleanly with flush cutters (`U4` sits `6.6 mm` clear of the break line for zero MEMS strain).

---

## 4. Post-Delivery Bench Fail-Early Bring-Up Gate (Before Plugging in the Orange Pi CM5!)

1. **Unpopulated CM5 Multimeter Continuity & Short Check (`0` Power Applied):**
   - Measure resistance across `J_VBAT (+)` and `GND`: must read **`> 50 kΩ`** (rising as `C1/C2/C16` charge).
   - Measure resistance across `+5V_BUCK` (`C7` `+` pad) and `GND`: must read **`> 10 kΩ`**.
   - Measure resistance across `+5V_SYS` (`C5` `+` pad) and `GND`: must read **`> 10 kΩ`**.
   - Measure resistance across `+3V3_SENS` (`C9` `+` pad) and `GND`: must read **`> 10 kΩ`**.
2. **Smoke-Stopper `18 V – 22.2 V` Current-Limited Bench Supply Test (Still NO Orange Pi CM5 Installed!):**
   - Apply `20.0 V` (`0.30 A` current limit) to `J_VBAT`. Quiescent draw must be **`< 15 mA`**.
   - Measure `+5V_BUCK` across `C7`: must read **`5.192 V ± 0.08 V`** (`R1 = 54.9 kΩ / R2 = 10.0 kΩ`).
   - Measure `+5V_SYS` across `C5` (after `U3` `LM66200DRLR`): must read **`5.15 V – 5.20 V`** (well inside Orange Pi CM5's `[4.75 V, 5.25 V]` spec).
   - Measure `+3V3_SENS` across `C9`: must read **`3.300 V ± 0.04 V`**.
   - Confirm `J_USBC` `VBUS` reads **`< 0.02 V`** (`U3` `LM66200DRLR` blocks reverse backfeed with `< 1 µA` leakage even at `85 °C`).
3. **Seat Orange Pi CM5 + `3.0 mm` M2.5 Corner Spacers:**
   - Place the `4× 3.0 mm` M2.5 nylon spacers over `MH1..MH4` **before** pressing the Orange Pi CM5 straight down onto `JP1`, `JP2`, `JP3` until all three `DF40` connectors click home evenly.
   - Verify `YELLOW-GREEN` power LED (`LED1`, driven by CM5's `VCC_3V3_S3` output) illuminates on boot and `JP1-78` (`GPIO_VREF` across `C12`) reads **`3.30 V`**.
   - For first-time eMMC image flashing (`rkdeveloptool`), hold `SW1` (`MASKROM`) while plugging a laptop USB-C cable into `J_USBC`.
