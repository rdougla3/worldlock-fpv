# RK3588S Carrier PCB (`v0.3`) & ICM-42688-P Nose IMU Assembly — Cross-Validation & SPICE Power-Stage Audit

> [!IMPORTANT]
> **Audit Scope & Outcome:**
> Independent electrical, SPICE transient/thermal, KiCad schematic/PCB/DRC, 3D MCAD/DFM, and JLCPCB PCBA manufacturing cross-validation of the combined 4-layer panel (`58.0 × 64.0 × 1.6 mm`, `Different Design = 2`):
> 1. **Orange Pi CM5 (`RK3588S`) Minimalistic Carrier PCB (`Rev 0.3`, `58.0 × 42.0 mm`)** — including the newly added North auxiliary `22P` 2-lane MIPI `CSI1` (`DPHY0_RX` + `I2C6`) camera port (`J_CAM2`) and upgraded `500 mA` `RT9013-33GB` sensor LDO (`U2`).
> 2. **Camera-IMU Nose Satellite PCB (`18.6 × 19.0 mm`) & Monolithic Nose Housings (CNC `7075-T6` & Support-Free `3DP`)** — rigid zero-gummy bulkhead mounting the `TDK ICM-42688-P` (`U4`) `1 kHz` SPI IMU coaxial with the `Arducam B0429` (`AR0234CS` global-shutter M12 fisheye camera) inside the `20.0 mm` `AOS 5 V5.1` front cage at `+28.0°` pitch uptilt.
>
> - **Pre-Fabrication Defects Discovered & Remediated (`commit 2205f85`):** **7 concrete hardware, SPICE, schematic, DFM, and PCBA defects** (`D-1`–`D-7`) caught and closed prior to MOQ fabrication.
> - **Native Kernel Sign-Off:**
>   - **Ngspice Batch Transient & Worst-Case Corner Verification (`ngspice -b`):** **7/7 (`100%`)** energy-conserving transient, IR-drop, `6S` ESC braking surge, `MASKROM` USB-C isolation, and `85 °C` anti-backfeed gates passed.
>   - **KiCad Strict JLCPCB 4-Layer DRC & `eeschema` Netlist Parity:** **`0` DRC violations, `0` unconnected pads, `0` footprint errors**, and **100% pin-for-pin compiled schematic-to-PCB parity** across all `89` footprints (`73` SMD placements).
>   - **OpenCASCADE 3D B-Rep & DFM Verification:** **`0.000 mm³`** pairwise interference across all `77` panel solids and `15` nose-assembly solids, **`0.000 mm³`** `140°` fisheye FOV occlusion, and **`≥ 2.14 mm`** full-depth M2 bore ligaments across both CNC and 3DP housings.
>   - **Automated Validator & Bidirectional Regression Suite:** Expanded [validate_carrier_design.py](../../hardware/tests/validate_carrier_design.py) to **48 quantitative gates** (`Gate0`–`Gate6`) backed by **7/7 bidirectional negative/positive unit tests** in [test_validator_checks.py](../../hardware/tests/test_validator_checks.py).

---

## 1. Executive Summary of Pre-Fabrication Defects Caught & Remediated

| ID | Domain & Artifact | Pre-Audit Defect Mechanism | Manufacturing / Field Failure Prevented | Remediation (`commit 2205f85`) | Severity |
| :---: | :--- | :--- | :--- | :--- | :---: |
| **`D-1`** | **IMU Footprint** ([LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y.kicad_mod](../../hardware/kicad/ar_fpv.pretty/LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y.kicad_mod)) | `U4` (`ICM-42688-P`, `C1850418`) pad ring transposed X and Y body axes (`2.5 × 3.0 mm` with `\|py\| = 1.35 mm` extending outside the physical `2.50 mm` LGA body instead of TDK's `3.0 × 2.5 mm` land pattern). | Complete `U4` open-circuit / solder-bridge failure across every assembled IMU satellite board. | Rebuilt `LGA-14` land coordinates to datasheet `3.0 × 2.5 mm` (`\|px\| = 1.1625 mm`, `\|py\| = 0.9125 mm`) and added automated pad-to-IC-land overlap gate. | `CRITICAL` |
| **`D-2`** | **JLCPCB SMT CPL & 3D STEP** ([export_jlcpcb_packet.py](../../hardware/kicad/export_jlcpcb_packet.py), [cpl_jlcpcb.csv](../../hardware/jlcpcb_submission/cpl_jlcpcb.csv)) | `PACKAGE_JLC_ROT_OFFSET_DEG` exported `U2` (`SOT-23-5` `RT9013-33GB`) rotated `90°` off (`0.0°` instead of `90.0°`) and `J_USBC` (`TYPE-C-31-M-12`) rotated `180°` backwards (`180.0°` instead of `0.0°`), with swapped `LGA-14` 3D STEP dimensions. | Reversed/mis-rotated `U2` LDO and `J_USBC` receptacle during JLCPCB automated pick-and-place. | Corrected `SOT-23-5` (`+270°`) and `USB-C` (`+180°`) offsets, switched CPL to `(0, 0)` origin + Fab-body 3D STEP centers, and added first-principles vector Pad-1 orientation audit. | `CRITICAL` |
| **`D-3`** | **IMU Satellite Copper & Fastener Keepouts** ([build_opi_cm5_carrier.py](../../hardware/kicad/build_opi_cm5_carrier.py)) | Two `F.Cu` signal traces (`IMU_FSYNC`, `IMU_FSIN_3V3`) traversed the IMU front face clamped directly against the `7075-T6` aluminum bulkhead; `B.Cu` routing passed beneath `U4`'s MEMS belly; passives sat within M2 screw-head sweep radii. | Bulkhead anodize scratch shorting `3.3 V` `FSYNC` to chassis ground, board-flex stress coupling into `U4` gyro bias, or M2 washer crushing `0603` passives. | Restricted IMU routing strictly to `In2.Cu` + `B.Cu` (`0` `F.Cu` bulkhead traces), added under-`U4` `B.Cu` MEMS keepout (`0` vias/traces under `U4`), and aligned passives at `dx = ±3.30 mm` (`≥ 2.32 mm` pad / `≥ 2.57 mm` body clearance around `MH5..MH8`). | `HIGH` |
| **`D-4`** | **`v0.3` `J_CAM2` & Breakaway Panel Corridors** ([build_opi_cm5_carrier.py](../../hardware/kicad/build_opi_cm5_carrier.py)) | New North `J_CAM2` (`22P` MIPI `CSI1`) housing and mouse-bite breakaway tabs crowded the North edge and `J_USBC` / `J_CAM2` cable insertion corridors; footprints lacked explicit `F.Fab`/`B.Fab` body outlines. | FPC latch interference with mouse-bite rail prior to depaneling and unverified 3D housing edge overhang. | Recessed `J_CAM2` to `Y = 83.15 mm` (housing inside `Y ≥ 79.00 mm`), shifted IMU satellite + mouse-bite tabs East (`IMU_CX = 118.20 mm`), centered `CAM2_MCLK_24M` at `Y = 85.98 mm`, and added `F.Fab`/`B.Fab` outlines to all footprints. | `HIGH` |
| **`D-5`** | **KiCad Schematic Netlist** ([opi_cm5_minimal_carrier.kicad_sch](../../hardware/kicad/opi_cm5_minimal_carrier.kicad_sch)) | Fixed vertical row pitch in `generate_full_kicad_schematic` produced `13` cross-row wire collisions (net shorts in `eeschema`) and omitted `J_VBAT`, `J_FSYNC`, `TP1`, and `TP2` (`3` dangling nets). | Broken `.kicad_sch` ERC / netlist export divergence from `.kicad_pcb`. | Rebuilt schematic generator with dynamic per-column bounding-box spacing and 100% electrical footprint inclusion (`0` shorts, `0` dangling nets, 100% `kicad-cli sch export netlist` parity). | `HIGH` |
| **`D-6`** | **SPICE Power Deck & LDO Alternatives** ([cm5_carrier_power_stage.cir](../../hardware/cm5_carrier/electrical/cm5_carrier_power_stage.cir), [parts_manifest.json](../../hardware/parts_manifest.json)) | After adding `J_CAM2` in `v0.3`, SPICE still pulsed `+3V3_SENS` at single-camera `0.22 A` (`4.32 A` 5 V total) instead of dual-camera `0.36 A` (`4.44 A` 5 V total), and `parts_manifest.json` listed `250 mA` (`LP5907`) / `300 mA` (`TPS7A2033`) LDO drop-in alternatives. | Under-tested `4.44 A` 5 V / `0.36 A` 3.3 V transient margin and potential LDO thermal/current foldback if a `250/300 mA` alternate were substituted at PCBA. | Updated SPICE `I_LOAD_SENS` to `0.16 → 0.36 A` (`I_LOAD_BCM5` to `0.61 → 2.46 A`), replaced underrated LDO alternates with `600 mA` `AP2112K-3.3TRG1` (`C51118`) & `500 mA` `ME6211C33M5G-N` (`C82942`), and enforced contract parity in `Gate0`/`Gate1`. | `HIGH` |
| **`D-7`** | **Nose Housing M2 Bore Ligaments & Silkscreen** ([build_aos5_v51_camera_imu_housing.py](../../hardware/camera_imu_nose_assembly/build_aos5_v51_camera_imu_housing.py)) | The `4×` front camera M2 bores broke laterally through the tapered gusset below the seat plane, Pocket 6 thinned the rear IMU/cage M2 walls, and `U4`'s `+Y^ +X>` axis marker sat on hidden `F.SilkS`. | Exposed M2 threads / cracked heat-set insert bosses on the nose housing and invisible IMU axis silkscreen once bolted to the bulkhead. | Extended full-width bulkhead (`Z = 24.60..29.00 mm` above `44.5°` support-free gusset), narrowed Pocket 6 (`7.20 mm`, `Z ≥ 6.00 mm`) for `≥ 2.14 mm` solid M2 walls full-depth, and moved `U4` axes to mirrored `B.SilkS` (`0` mask overlaps). | `HIGH` |

---

## 2. Deep-Dive: Energy-Conserving SPICE Power-Stage Simulation

### 2.1 Why Naive Behavioral SPICE Models Fail Hardware Validation

Before validating the `Rev 0.3` netlist ([cm5_carrier_power_stage.cir](../../hardware/cm5_carrier/electrical/cm5_carrier_power_stage.cir)), we audited the simulation methodology itself against three classic behavioral-SPICE blind spots (codified as negative regression fixtures in `test_ngspice_audit_catches_energy_cheat_and_passes_rev02_deck` inside [test_validator_checks.py](../../hardware/tests/test_validator_checks.py)):

1. **Zero-Input-Current Behavioral Buck Cheat:**
   A naive behavioral buck switch node `B_SW` driven purely as a controlled voltage source regulates `5.1 V` at `4.4 A` (`~22.8 W`) while drawing **`0.00 A`** from the `6S` input rail. That hides depleted-pack (`18.0 V`) harness/bench-cord $I \cdot R$ sag, input MLCC ripple, and buck duty-cycle saturation.
   - **Enforced Physics Law (`Gate1.spice_input_power_conservation`):** Both the `22.2 V` flight buck and the `18.0 V` skinny-cord bench buck couple output inductor power back to the input bus at $\eta = 88\%$:
     $$I_{\text{in}}(t) = \max\!\left(0,\ \frac{V(\text{N\_SW}) \cdot I(L_{\text{BUCK}})}{0.88 \cdot V(\text{VIN})}\right)$$
     At the `4.44 A` (`~22.8 W`) load step, `ngspice -b` confirms true input current draw of **`1.270 A`** at `22.2 V` (`6S` flight) and **`1.702 A`** at `18.0 V` (`0.45 Ω` skinny bench PSU cord).
2. **Shared-Bus Schottky Diode (`SS34`) Brownout & `85 °C` Laptop Backfeed Failure:**
   Simulating a single shared `+5V_SYS` rail OR-ed from `USBC_VBUS` through an `SS34` Schottky diode fails two physical corners:
   - During bench-only USB-C `MASKROM` eMMC flashing (`V_6S = 0 V`), USB-C inadvertently powers the high-current RF peripherals (`J_WFB` + `J_RTK`) while dropping `~0.38–0.45 V` across the Schottky forward drop + `0.10–0.15 Ω` USB-C cable + PCB copper, collapsing `JP1 VBUS` below the **`4.750 V` Orange Pi CM5 minimum** and exceeding `1.50 A`.
   - At `85 °C` enclosure ambient with `6S` active (`+5.19 V`) and a laptop plugged into `J_USBC` (`+5.00 V`), a hot `SS34` reverse-leaks hundreds of `µA` into the laptop USB-C VBUS rail (`>> 50 µA` safety threshold).
3. **Unmodeled 4-Layer PCB Copper & Via DC Resistance:**
   Rather than guessing trace resistance, [validate_carrier_design.py](../../hardware/tests/validate_carrier_design.py) extracts the exact 3D copper graph from [opi_cm5_minimal_carrier.kicad_pcb](../../hardware/kicad/opi_cm5_minimal_carrier.kicad_pcb) at `70 °C` copper resistivity ($\rho_{\text{Cu},70^\circ\text{C}} = 2.05 \times 10^{-5}\ \Omega\cdot\text{mm}$, `1 oz = 0.035 mm` outer `F.Cu`/`B.Cu`, `0.5 oz = 0.0175 mm` inner `In1.Cu`/`In2.Cu`) and feeds the extracted resistances directly into a companion worst-case Ngspice transient deck.

---

### 2.2 Split-Rail Power Architecture & `Rev 0.3` Current Budget

```mermaid
flowchart LR
  VBAT["6S LiPo (18.0–25.2 V)\n+ 34.2 V ESC Surge"] -->|"80 mΩ + 1.2 µH\nD1 SMBJ28A + 3×10 µF 50 V"| U1["U1 SCT2450STER\n5 A 556 kHz Sync Buck\nR1=54.9k / R2=10.0k"]
  U1 -->|"L1 4.7 µH (18 mΩ)\n+5V_BUCK = 5.192 V nom"| BUCK["+5V_BUCK Direct Bus\n(Isolated on USB-C Only)"]
  BUCK -->|"26.16 mΩ B.Cu"| WFB["J_WFB: BL-M8812EU2\n0.25 A idle / 1.80 A TX peak"]
  BUCK -->|"23.87 mΩ B.Cu"| RTK["J_RTK: Unicore UM980 RTK\n0.14 A idle / 0.18 A peak"]
  BUCK -->|"Ch1: 41 mΩ RON\n< 0.03 µA rev block"| U3["U3 LM66200DRLR\nDual Ideal Diode Power Mux\n(2.5 A/ch SOT-583-8)"]
  USBC["J_USBC Laptop / Bench\n4.95–5.00 V (0.10–0.12 Ω)"] -->|"Ch2: 41 mΩ RON\n< 0.03 µA rev block"| U3
  U3 -->|"+5V_SYS Bus\n(2.46 A peak)"| CM5["JP1 VBUS (6 pins, 4 vias)\nOrange Pi CM5 RK3588S\n0.45 A idle / 2.10 A peak"]
  U3 --> U2["U2 RT9013-33GB\n500 mA Low-Noise 3.3 V LDO"]
  U2 -->|"+3V3_SENS = 3.300 V\n0.16 A idle / 0.36 A peak"| SENS["J_CAM (CSI0) + J_CAM2 (CSI1)\n+ J_IMU (ICM-42688-P 1 kHz SPI)"]
```

- **Buck Feedback Setpoint & Tolerance Compensation:**
  With $V_{\text{FB}} = 0.800\text{ V}$, `R1 = 54.9 kΩ 1%` (`C23077`), and `R2 = 10.0 kΩ 1%` (`C25804`):
  $$V_{\text{BUCK,nom}} = 0.800 \times \left(1 + \frac{54.9}{10.0}\right) = 5.192\text{ V}, \qquad V_{\text{BUCK,min }(-1\%)} = 0.792 \times \left(1 + \frac{54.9 \times 0.99}{10.0 \times 1.01}\right) = 5.0973\text{ V}$$
  Setting `+5V_BUCK` to `5.192 V` pre-compensates the `41 mΩ` `U3` ideal-diode drop (`~101 mV` at `2.46 A`) and PCB trace drop while keeping unloaded `+5V_SYS` strictly below the `5.250 V` Orange Pi CM5 ceiling.
- **Extracted PCB Power-Tree Copper Metrics ([opi_cm5_minimal_carrier.kicad_pcb](../../hardware/kicad/opi_cm5_minimal_carrier.kicad_pcb)):**
  - **Copper Layer Usage:** `115.79 mm` on `1 oz` `B.Cu` + `62.41 mm` on `1 oz` `F.Cu` (`20` stitching power vias total; **`0.00 mm`** routed on `0.5 oz` `In2.Cu`).
  - **`L1 → U3 → JP1` (`CM5 VBUS`) Total PCB Copper Resistance:** **`41.77 mΩ`** (`4` local parallel vias at `JP1`, IPC-2152 `20 °C`-rise branch ampacity `2.50 A ≥ 2.10 A` peak).
  - **`U3 → JP1` (`USB-C` Flashing Segment) PCB Copper Resistance:** **`26.04 mΩ`**.
  - **`L1 → J_WFB` (`1.80 A` RF TX) / `L1 → J_RTK` (`0.18 A` RTK) Copper Resistance:** **`26.16 mΩ`** / **`23.87 mΩ`** (ampacity `2.60 A`).
- **Simultaneous Peak Current Margins:**
  - `U1` (`SCT2450STER`, `5.00 A` continuous rating): `1.80 A (WFB) + 0.18 A (RTK) + 2.10 A (CM5) + 0.36 A (3V3_SENS) =` **`4.44 A`** (**`0.56 A` / `11.2%` continuous headroom**).
  - `U3` (`LM66200DRLR`, `2.50 A/ch` rating): `2.10 A (CM5) + 0.36 A (3V3_SENS) =` **`2.46 A`** through Ch1 (`J_WFB` and `J_RTK` bypass `U3` on `+5V_BUCK`).
  - `U2` (`RT9013-33GB`, `500 mA` rating): **`0.36 A`** across dual global-shutter MIPI cameras (`J_CAM` + `J_CAM2`) + `ICM-42688-P` (`U4`) (**`140 mA` / `28%` headroom**).

---

### 2.3 Verified Ngspice Transient & Worst-Case Corner Results

All results below were executed directly via batch **Ngspice (`ngspice -b`, `SPARSE 1.3` direct linear solver, `2,717` transient rows, `.tran 10u 22m UIC`)** on [cm5_carrier_power_stage.cir](../../hardware/cm5_carrier/electrical/cm5_carrier_power_stage.cir) and the PCB-coupled worst-case corner decks in `audit_ngspice_and_worst_case_power()`:

| Gate ID | Simulated Operating Regime & Stress Corner | Enforced Contract Limit | Measured Ngspice Result | Margin / Status |
| :--- | :--- | :---: | :---: | :---: |
| **`Gate1.spice_input_power_conservation`** | `4.44 A` (`~22.8 W`) simultaneous 5 V load step (`4 µs` edges) at $\eta = 88\%$ on `22.2 V` `6S` and `18.0 V` (`0.45 Ω` cord) | $I_{\text{in,6S}} \ge 0.90\text{ A}$<br>$I_{\text{in,18V}} \ge 1.15\text{ A}$ | **`1.270 A`** (`22.2 V` `6S`)<br>**`1.702 A`** (`18.0 V` bench) | **PASS** (True input power sink verified) |
| **`Gate1.v5v_flight_burst_regulation`** | `22.2 V` `6S` nominal flight with simultaneous step from `1.00 A` idle to `4.44 A` peak (`1.98 A` `+5V_BUCK` + `2.46 A` `+5V_SYS`) | $4.750\text{ V} \le V(\text{5V\_SYS}) \le 5.250\text{ V}$ | **`5.0016 V` min**<br>**`5.2278 V` max** | **PASS** (`+251.6 mV` low / `+22.2 mV` high margin) |
| **`Gate1.v5v_skinny_cord_and_pcb_ir_drop_worst_case`** | **Triple worst-case corner:** Depleted `18.0 V` `6S` + `0.45 Ω` skinny bench cord + `88%`-eff input sag + `-1%` divider (`5.0973 V`) + `41 mΩ` `U3` + **`41.77 mΩ` extracted PCB trace** under full burst | $V(\text{JP1\_VBUS})_{\min} \ge 4.750\text{ V}$ | **`4.9287 V`** (nom divider)<br>**`4.8010 V`** (full `-1%` + `41.8 mΩ` WC corner) | **PASS** (`+51.0 mV` above CM5 brownout at triple corner) |
| **`Gate1.usbc_bench_only_maskrom_flashing_vbus`** | `V_6S = 0 V`, USB-C bench flashing (`4.95–5.00 V` host, `0.10–0.12 Ω` cable, `41 mΩ` `U3` Ch2, **`26.04 mΩ` extracted `U3→JP1` trace**, `1.24 A` CM5 eMMC flash burst; `U3` Ch1 isolates `J_WFB`/`J_RTK` to `0 A`) | $V(\text{JP1\_VBUS})_{\min} \ge 4.750\text{ V}$<br>$I_{\text{USBC,peak}} \le 1.500\text{ A}$ | **`4.7603 V`** (`4.95 V` deck)<br>**`4.7531 V`** (extracted-PCB WC)<br>**`1.240 A`** peak USB-C current | **PASS** (`260 mA` USB-C current headroom; zero RF load bleed) |
| **`Gate1.6s_braking_surge_tvs_clamp`** | `6S` ESC active-braking regenerative spike (`22.2 V → 34.2 V` in `5 µs`, `120 µs` plateau) through `80 mΩ + 1.2 µH` battery lead into `3× 10 µF 50 V 1206` MLCCs (`~18 µF` @ bias, `25 mΩ` damping) + `D1` `SMBJ28A` (`BV = 31.2 V`, `R_S = 45 mΩ`) | $V(\text{VIN\_6S})_{\max} < 36.0\text{ V}$ (`U1` `SCT2450STER` abs-max) | **`32.997 V` clamped peak** | **PASS** (`3.00 V` below `SCT2450STER` `36 V` abs-max; `50 V` MLCCs derated `> 1.5×`) |
| **`Gate1.3v3_sensor_ldo_stability`** | `U2` (`RT9013-33GB` `500 mA` LDO + `10 µF` `0603` output MLCC) under `0.16 A → 0.36 A` (`2 µs` rise) dual-MIPI-camera (`J_CAM` + `J_CAM2`) + `1 kHz` SPI IMU (`U4`) transient | $3.234\text{ V} \le V(\text{3V3\_SENS}) \le 3.366\text{ V}$ (`±2%`) | **`3.2998 V` min**<br>**`3.2999 V` max** | **PASS** (`0.13 mV` transient droop; `140 mA` current headroom) |
| **`Gate1.usbc_zero_backfeed_25c_to_85c`** | `6S` battery active (`+5.19 V` / `+5.16 V`) while `5.00 V` laptop is simultaneously connected to `J_USBC` across `27 °C` and **`85 °C`** high-temp corner | $I_{\text{reverse}}(\text{USBC}) < 50.0\ \mu\text{A}$ (`27 °C .. 85 °C`) | **`0.023 µA` @ `27 °C`**<br>**`0.013 µA` @ `85 °C`** | **PASS** (`> 2,100×` below `50 µA` USB-IF backfeed limit) |

---

## 3. ECAD, High-Speed SI, Panelization & Mechanical Co-Design Cross-Validation

### 3.1 Orange Pi CM5 (`RK3588S`) Pinout, `1.8 V` Bank Protection & `J_CAM2` (`CSI1`) Verification
- **300-Pin Factory DXF Chirality & Registration (`Gate3.300_pad_factory_dxf_se2_chirality_match`):**
  Solved the exact 2D Euclidean $SE(2)$ alignment across all `300` pads of `JP1`, `JP2`, and `JP3` (`SH-40HC(3.0)-100DS-0.4V(51)` / Hirose `DF40HC(3.0)`, `C56379534` / `C424649`) against Xunlong's factory `OPi_CM5_BASE_V12-TOP.dxf`: **`det(R) = +1.000000` (zero mirror inversion)** and **`0.0001 mm` maximum pad residual** across all 300 pins, plus `4× Ø2.70 mm` M2.5 mounting holes on the exact `48.000 × 33.000 mm` grid.
- **Strict `1.8 V` vs. `3.3 V` RK3588S Bank Isolation (`Gate2.strict_1v8_bank_overvoltage_protection`):**
  `R3` (`0 Ω 0603`) straps `JP1-78` (`GPIO_VREF`) to `JP1-84/86` (`VCC_3V3_S3`). All **`61` strict `1.8 V`-only pins** (`GPIO0_*`, `GPIO3_*`, `GPIO1_C0..C7`, `GPIO1_D0..D5`) are verified untouched by any `3.3 V` peripheral net (`0/61` violations), and `USBC_VBUS` is scaled by `R20 = 10.0 kΩ` / `R21 = 15.0 kΩ` to `3.00 V` on `JP1-40` (`GPIO1_A6`, `3.3 V`-tolerant) for Linux OTG/ADB cable detection.
- **Dual 2-Lane MIPI Camera Ports (`J_CAM` `CSI0` + New `v0.3` North `J_CAM2` `CSI1`) & USB 2.0 SI (`Gate4`):**
  - Both `J_CAM` (`MIPI_CSI0`, Nose `+X`) and `J_CAM2` (`MIPI_DPHY0_RX` / `CSI1`, North `-Y`) follow the identical `22-pin 0.5 mm` Arducam `B0429` (`AFC01-S22FCA-00`, `C49260526`) pinout with independent `I2C` buses (`I2C4` on `J_CAM`, `I2C6` with dedicated `2.2 kΩ` `R22`/`R23` pull-ups on `J_CAM2`), dedicated `24 MHz` `MCLK` + `33 Ω` source series damping (`R19` / `R24`), dedicated `PWDN`/`RESET` GPIOs, `+3V3_SENS` on Pin `22`, and `TP2` (`CAM2_FSYNC`) trigger test pad.
  - All MIPI (`CSI0`, `CSI1`) and `USB 2.0` (`WFB-ng` + `TYPEC0`) differential pairs are tightly coupled on-layer within intra-pair/inter-lane skew and symmetric-via limits, with **`0.0%`** of `In2.Cu` high-speed traces crossing `B.Cu` ground-plane voids (`Gate4.in2_high_speed_return_plane_continuity`).

### 3.2 Depaneled `ICM-42688-P` (`U4`) Satellite PCB & Monolithic Nose Housing Verification
- **Panelization & MEMS Isolation (`Gate3.imu_satellite_breakout_and_mousebite_panel`, `Gate3.imu_bulkhead_fcu_mems_cavity_m2_heads_and_panel_clearances`):**
  - Combined `58.00 × 64.00 mm` 4-layer ENIG panel stays well inside JLCPCB's `< 100 × 100 mm` base tier (`Different Design = 2`).
  - `4×` 3-hole `0.50 mm` NPTH (`0.80 mm` pitch) mouse-bite rows (`12` NPTH drills) maintain a **`9.30 mm ≥ 5.00 mm`** snap-strain buffer from `U4`'s MEMS die, with `0` `F.Cu` bulkhead traces, `0` copper/vias under `U4`, and dual-logic `J_FSYNC` (`3.3 V` raw + `1.98 V` divided `XVS` camera shutter sync).
- **Monolithic `AOS 5 V5.1` Nose Housings (`Gate5.arducam_b0429_imu_housings_cnc_and_3dp`, `Gate5.nose_housing_full_depth_bores_m2_heads_and_plug_clearance`):**
  - Both [aos5_v51_arducam_imu_housing_cnc.step](../../hardware/camera_imu_nose_assembly/aos5_v51_arducam_imu_housing_cnc.step) (`7075-T6` billet, `min_wall = 1.62 mm`) and [aos5_v51_arducam_imu_housing_3dp.step](../../hardware/camera_imu_nose_assembly/aos5_v51_arducam_imu_housing_3dp.step) (`PA12-CF`/`ABS`/`PETG-CF`, `z_min = 0.000 mm`, `2.74–2.99% ≤ 3.5%` overhang, supports `OFF`) seat `U4` (`ICM-42688-P`) **coaxially at `(X = 0.00, Y = 0.00)`** behind the `Arducam B0429` optical center with **`0.000 mm³`** pairwise overlap across all `15` nose solids, **`0.000 mm³`** `140°` fisheye cone occlusion, and **`≥ 2.14 mm`** solid wall ligaments across the full depth of all `12` M2 bores.

### 3.3 JLCPCB PCBA Manufacturing Packet Verification (`Gate6`)
- **Gerber & Drill Completeness:** `16` files in [gerbers_jlcpcb.zip](../../hardware/jlcpcb_submission/gerbers_jlcpcb.zip) (`F.Cu`, `In1.Cu`, `In2.Cu`, `B.Cu` with pre-filled copper zones, mask, paste, silkscreen, `Edge.Cuts`, PTH + NPTH Excellon drills with `min_drill = 0.300 mm`), **`0` strict JLCPCB DRC violations**, and verified RS-274X top-down `(justify mirror)` bottom silkscreen chirality.
- **1:1 BOM / CPL / Catalog Match:** All `73` populated SMD placements match 1:1 between [bom_jlcpcb.csv](../../hardware/jlcpcb_submission/bom_jlcpcb.csv) and [cpl_jlcpcb.csv](../../hardware/jlcpcb_submission/cpl_jlcpcb.csv), with every LCSC part number verified for catalog existence, footprint geometry, electrical value, capacitor DC/surge voltage derating (`≥ 1.35×` max DC and `> 33.0 V` clamped 6S surge), and bottom-side Pad-1 pick-and-place rotation.

---

## 4. Expanded Test & Validation Architecture (`48` Gates + `7` Bidirectional Unit Tests)

To prevent silent regressions or rubber-stamp checks, every validation tier in [validate_carrier_design.py](../../hardware/tests/validate_carrier_design.py) is paired with synthetic negative (known-bad hardware defect) and positive (live `Rev 0.3` design) unit tests in [test_validator_checks.py](../../hardware/tests/test_validator_checks.py):

| Tier | Gate Count | What Is Verified Automatically | Paired Negative Unit-Test Coverage ([test_validator_checks.py](../../hardware/tests/test_validator_checks.py)) |
| :--- | :---: | :--- | :--- |
| **`Gate0` (Manifest & Sourcing)** | `4` | `4.44 A ≤ 5.00 A` buck budget, `LM66200DRLR` mux contract, feedback divider math vs. prose, and `≥ 2` footprint- & current-rated drop-in alternates per active IC/connector. | Catches fake LCSC IDs, THT-on-SMD package mismatches, wrong passive values, underrated `35 V` 6S caps, and `250/300 mA` LDO alternates on a `360 mA` rail. |
| **`Gate1` (Ngspice Power & Thermal)** | `7` | Input power conservation (`18 V` & `6S`), `4.44 A` burst regulation, `18 V` `0.45 Ω` cord + `-1%` divider + `41.8 mΩ` PCB trace corner, USB-C `MASKROM` isolation, `34.2 V → 33.0 V` TVS surge clamp, `0.36 A` `+3V3_SENS` step, and `27–85 °C` `< 50 µA` backfeed block. | Catches zero-input-current behavioral buck cheats, `SS34` USB-C `MASKROM` brownouts (`< 4.75 V`), and `85 °C` Schottky reverse leakage (`> 50 µA`). |
| **`Gate2` (ERC, Pinout & Schematic Parity)** | `10` | `89` footprints, `57` Xunlong V1.1 CM5 pins, `0/61` `1.8 V` bank touches, `66` GND returns, `R3` `GPIO_VREF` strap, Pad-1 cathode polarity, contention-free ports, `0` shorted dummy passives, OTG `VBUSDET`, `eeschema` netlist parity, and datasheet land/Fab envelopes (incl. `LGA-14` `3.0 × 2.5 mm`). | Catches reversed TVS/LED polarity, `J_FC` rail contention, shorted passives, empty/shorted `.kicad_sch` netlists, and transposed `2.5 × 3.0 mm` `LGA-14` pads. |
| **`Gate3` (Panel, DXF & IMU Bulkhead)** | `5` | `58 × 64 mm` panel (`58 × 42` carrier + `18.6 × 19.0` IMU), `9.30 mm` mouse-bite MEMS buffer, `0` `F.Cu` bulkhead traces, `0` under-`U4` copper/vias, `MH5..MH8` M2 head keepouts, `48 × 33 mm` M2.5 grid, and `0.0001 mm` `SE(2)` match across all `300` DF40 pads. | Catches `F.Cu` traces on the CNC bulkhead datum, vias under `U4`, M2 screw-head passive collisions, and North-edge connector/tab overhangs. |
| **`Gate4` (4-Layer SI, Ampacity & DRC)** | `6` | 4-layer stackup, MIPI `CSI0`/`CSI1` & `USB 2.0` diff-pair coupling/skew, `0.0%` `In2.Cu` ground-void crossings, `1 oz`/`0.5 oz` IPC-2152 power ampacity + `U1` thermal vias, un-neutered `.kicad_pro` rules, and `0` strict JLCPCB `pcbnew` DRC/unconnected errors. | Catches uncoupled/high-skew diff pairs, `CSI1` inter-lane skew or missing `I2C6`/`MCLK` termination, `In2.Cu` splits, and `0.5 oz` power bottlenecks. |
| **`Gate5` (3D MCAD, Printability & Nose Bores)** | `11` | Watertight `z = 0` STL printability (`≤ 3.5%` overhang), `≥ 2.0 mm` ligaments, `32.0 mm` `AOS 5 V5.1` pitch, `B.Cu` vs. `Ø7.4 mm` saddle-post clearance, `64`-solid populated carrier STEP, fastener thread engagement, and multi-Z full-depth 3D nose-housing bore wall audits. | Catches `B.Cu` connector/LED collisions with corner posts, bare-board-only STEP exports, fastener doc mismatches, and mid-depth tapered gusset bore breakouts. |
| **`Gate6` (JLCPCB Submission Packet)** | `5` | `16` Gerbers/drills (`min_drill = 0.300 mm`, filled pours), 1:1 `73`-part BOM/CPL parity, LCSC catalog/derating audit, silkscreen polarity/legends (`0` mask overlaps), and vector Pad-1 CPL bottom-mirror rotations. | Catches unfilled Gerber zones, silkscreen-over-pad mask overlaps, un-mirrored bottom CPL centroids, and `SOT-23-5` / `USB-C` pick-and-place rotation errors. |

> [!NOTE]
> **Standardized `M2.5 × 25 mm` Carrier Stack Fastener (`Gate5.fastener_stackup_and_thread_engagement`):**
> Both [PRINT_AND_BUILD_README.txt](../../hardware/PRINT_AND_BUILD_README.txt) and [parts_manifest.json](../../hardware/parts_manifest.json) are standardized on off-the-shelf **`M2.5 × 25 mm`** SHCS (`25.0 mm - 20.0 mm` roof+CM5+spacer+carrier stack `= 5.0 mm` thread engagement inside the `9.6 mm` saddle posts, satisfying the `≥ 5.0 mm` / `2.0×D` plastic engagement rule with **48/48 (`100%`)** validation gates passing).
