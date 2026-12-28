# JLCPCB 4-Layer Fabrication & Double-Sided PCBA Order Specification

**Board:** `opi_cm5_minimal_carrier` (`v1.0`) — Minimalistic Drone Carrier for **Orange Pi CM5 (`8GB RAM + 32GB eMMC`, Rockchip `RK3588S`)**  
**Target Airframe:** **AOS 5 V5.1** Top-Plate Mezzanine (`58.00 × 42.00 × 1.60 mm`, `2.0 mm` corner radii)  
**Electrical Compatibility Warning:** Wired strictly to **Xunlong Orange Pi CM5 Core V1.1** (`OPi_CM5_CORE_V1.1.pdf` / `OPI_CM5_BASE_V1_2.pdf`). **DO NOT** plug a Radxa CM5 into `JP1`/`JP2`/`JP3` — although both modules use a U-shaped `3 × 100-pin` Hirose `DF40` layout, their power and signal pinouts are incompatible.

---

## 1. Files to Upload to JLCPCB

| Upload Step | File in `jlcpcb_submission/` | Purpose |
| :--- | :--- | :--- |
| **Step 1 — Gerber & Drill Archive** | `gerbers_jlcpcb.zip` | 4 copper layers (`F.Cu`, `In1.Cu`, `In2.Cu`, `B.Cu`), solder mask, paste, silkscreen, `Edge.Cuts`, and Excellon PTH + NPTH `.drl` drill files |
| **Step 2 — Bill of Materials (PCBA)** | `bom_jlcpcb.csv` | All `54` SMD placements mapped to in-catalog LCSC `Cxxxxxx` part numbers (`19` unique lines) |
| **Step 3 — Component Placement (CPL)** | `cpl_jlcpcb.csv` | Exact XY centroids (`mm`) and rotations for `Top` (`JP1`, `JP2`, `JP3`) and `Bottom` (`51` power/IO/protection components) |
| **Reference 3D Check** | `opi_cm5_minimal_carrier.step` | ISO-10303-21 3D STEP board geometry for mechanical cross-checking |

---

## 2. Exact JLCPCB PCB Order Form Selections

- **Base Material:** `FR-4` (`TG155` or standard `TG135–140`)
- **Layers:** `4`
- **Dimensions:** `58.0 mm × 42.0 mm`
- **PCB Thickness:** `1.6 mm`
- **Impedance Control:** `Yes` -> Select stackup **`JLC04161H-7628`**
  - `L1 (F.Cu)` `0.035 mm` — Orange Pi CM5 `DF40` receptacles + local GND shield pour
  - `Prepreg 7628` (`0.2104 mm`, $\varepsilon_r \approx 4.4$)
  - `L2 (In1.Cu)` `0.0175 mm` — **Unbroken Solid `GND` Reference Plane**
  - `Core` (`1.065 mm`)
  - `L3 (In2.Cu)` `0.0175 mm` — High-speed `MIPI_CSI0_RX` / `USB 2.0` / `SPI0` routing
  - `Prepreg 7628` (`0.2104 mm`)
  - `L4 (B.Cu)` `0.035 mm` — `5V/5A` `6S` Buck, `3.3V` Sensor LDO, `JST-GH` / `22P FPC` / `USB-C` connectors + GND pour
- **Surface Finish:** **`ENIG` (`Immersion Gold`, `1U"` )** — *Strongly recommended over HASL for `0.40 mm`-pitch `3 × 100-pin` Hirose `DF40` coplanarity and zero solder bridging.*
- **Via Covering:** **`Plugged` (`Epoxy Filled & Capped` / `Solder Mask Plugged` — included as free upgrade on 4-layer ENIG)**
- **Min Via Hole Size / Diameter:** **`0.3mm/(0.4/0.45mm)`** (Standard \$0-surcharge 4-layer tier — all vias use `0.30 mm` drills with `0.45–0.54 mm` pads!)
- **Remove Order Number:** `Specify a location` (or `Yes`)

---

## 3. Exact JLCPCB PCBA (SMT Assembly) Selections

- **Assembly Side:** **`Both Sides`** (`Top` has `JP1, JP2, JP3`; `Bottom` has `U1, U2, L1, D1..D4, J_CAM, J_USBC, J_IMU, J_FC, J_RTK, J_WFB, J_DBG, SW1`, and passives)
- **PCBA Type:** `Economic` or `Standard` (note: double-sided + fine-pitch `0.40 mm` `C424649` routes through Standard SMT automatically on JLCPCB)
- **Confirm Parts Placement:** **`Yes` (Mandatory)**
  - In JLCPCB's 3D DFM / Pin-1 Preview screen before checkout, visually confirm:
    1. **`JP1` & `JP2` (`C424649`, Top):** Pin `1` dot sits at the **bottom-right** pad (`+9.80, +1.32 mm` from connector center); **`JP3` (`C424649`, Top):** rotated along the **left edge** matching the U-shaped Orange Pi CM5 outline.
    2. **`U1` (`SCT2450STER`, `C5213600`, Bottom):** Pin `1` (`BOOT`) faces toward `C14` (`+Y` south-west); exposed thermal pad `9` soldered to `GND`.
    3. **`U2` (`LP5907MFX-3.3`, `C80670`, Bottom):** `5-pin` `SOT-23-5` (`3` pins on `+5V_SYS`/`GND` side, `2` pins on `+3V3_SENS` side).
    4. **`D1` (`SMBJ28A`, `C86756`) & `D2` (`SS34`, `C8678`):** Cathode band on `D1` faces `+VBAT_6S`; cathode band on `D2` faces `+5V_SYS` (blocks `5.09 V` buck from backfeeding into a laptop USB-C port!).
    5. **`J_USBC` (`C165948`), `J_CAM` (`C49260526`), `J_IMU`/`J_FC`/`J_RTK`/`J_WFB`/`J_DBG` (`JST-GH`):** All connector mating openings face **outward** over the 4 PCB edges!

---

## 4. Post-Delivery Bench Fail-Early Bring-Up Gate (Before Plugging in the Orange Pi CM5!)

1. **Unpopulated CM5 Multimeter Continuity & Short Check (`0` Power Applied):**
   - Measure resistance across `J_VBAT (+)` and `GND`: must read **`> 50 kΩ`** (rising as `C1/C2` charge).
   - Measure resistance across `+5V_SYS` (`C7` `+` pad) and `GND`: must read **`> 10 kΩ`**.
   - Measure resistance across `+3V3_SENS` (`C9` `+` pad) and `GND`: must read **`> 10 kΩ`**.
2. **Smoke-Stopper `18 V – 22.2 V` Current-Limited Bench Supply Test (Still NO Orange Pi CM5 Installed!):**
   - Apply `20.0 V` (`0.30 A` current limit) to `J_VBAT`. quiescent draw must be **`< 15 mA`**.
   - Measure `+5V_SYS` across `C7`: must read **`5.088 V ± 0.08 V`** (`[5.01 V, 5.17 V]`, well inside Orange Pi CM5's `[4.75 V, 5.25 V]` spec).
   - Measure `+3V3_SENS` across `C9`: must read **`3.300 V ± 0.04 V`**.
3. **Seat Orange Pi CM5 + `3.0 mm` M2.5 Corner Spacers:**
   - Place the `4× 3.0 mm` M2.5 nylon spacers over `MH1..MH4` **before** pressing the Orange Pi CM5 straight down onto `JP1`, `JP2`, `JP3` until all three `DF40` connectors click home evenly.
   - Verify `GREEN` power LED (`LED1`, driven by CM5's `VCC_3V3_S3` output) illuminates on boot and `JP1-78` (`GPIO_VREF` across `C12`) reads **`3.30 V`**.
   - For first-time eMMC image flashing (`rkdeveloptool`), hold `SW1` (`MASKROM`) while plugging a laptop USB-C cable into `J_USBC`.
