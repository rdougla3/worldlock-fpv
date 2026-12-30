# WorldLock FPV (`ar_fpv`) — Physical 5" 6S Drone Bill of Materials (Phase 4 / Milestones 8–9)

> [!IMPORTANT]
> **Architecture Alignment (Single-Camera Current Runtime Baseline):**
> This BOM implements the **Phase 4 (Milestones 8–9)** physical 5" 6S airframe and field kit matching the active single-camera C++20 runtime (`ar_fpv_ros2_sitl_bridge`, `ImuPropagatedPoseProvider`, `PadCalibrator`, and `Milestone M1` `Single-Camera RTK-SfM/MVS` in [../docs/ar_fpv_source_of_truth.md](../docs/ar_fpv_source_of_truth.md), [../docs/milestone_tasks.md](../docs/milestone_tasks.md), and [../docs/arena_mapping_pipeline.md](../docs/arena_mapping_pipeline.md)):
> - **Primary Air Payload (`~85.5 g`, `~9.0 W`):** `RK3588S` (**Xunlong `Orange Pi CM5`**, `8 GB LPDDR4X + 32 GB eMMC`, keeping a 2nd 2-lane MIPI CSI-2 port `J_CAM2` open on `opi_cm5_minimal_carrier` for future VIO expansion) + **single** `90/120 Hz` global-shutter fisheye camera (`Arducam B0429` `AR0234CS` + `LN008` `1.56 mm` fisheye) + camera-housing-bolted `ICM-42688-P` `1 kHz` SPI IMU + **`WitMotion WTRTK-M20` (`ByNav M20` `10 Hz` `L1/L2/L5` RTK)** + **`TE/Linx ANT-GNCP-C25L125100`** active multi-band antenna + **`ALFA Drone36` (`RTL8812EU`)** `WFB-ng` raw RF link.
> - **Hard System Budgets Supported:** `≤ 30 ms` glass-to-glass (`720p90–120` flight / `1200p60` mapping keyframes), `|Δt_sync| ≤ 0.2 ms` hardware `FSYNC`, `≤ 3 cm` local `ENU` position across open-sky and Mahalanobis-gated tree-canopy multipath (`18/18` Phase 2 gates — `ImuPropagatedPoseProvider` `1 kHz` propagation holds `< 0.15 mm` dead-reckoning drift between `10 Hz` RTK epochs), single-camera pre-flight `.glb` mapping, and **`~602 g` acro AUW** (matching the `600 g` `fpv5_6s` `10.28:1` TWR validation profile).

---

## 1. Mass, Power & Cost Rollup Summary

| Subsystem Group | Mass (g) | Avg Power (W) | Est. Unit Cost (USD) | Notes |
| :--- | :---: | :---: | :---: | :--- |
| **A. Primary Single-Camera AR Compute, RTK & `WFB-ng` Payload** | **85.7 g** | **8.9 W** | **\$315 – \$410** | Matches active single-cam flight + Track M mapping stack |
| **B. 5" 6S Airframe, Propulsion & PX4 Flight Control** | **311.5 g** | *Propulsion* | **\$318 – \$405** | Dry airframe + motors + H743 FC + 60A ESC + ELRS |
| **Dry Drone Total (Airframe + Primary AR Payload, No LiPo)** | **397.2 g** | **~11.8 W** *(avionics)* | **\$633 – \$815** | Ready for mission-matched 6S LiPo pack |
| **C1. 6S Acro / AR Racing LiPo (`1200–1300 mAh 6S`)** | **+205.0 g** | — | **\$32 – \$42** | **`602.2 g` Acro AUW** (`~10.25:1` TWR, matches `600 g` `fpv5_6s`) |
| **C2. 6S Arena Mapping LiPo (`1550–1800 mAh 6S`, Track M)** | *(268.0 g alt)* | — | **\$42 – \$55** | **`665.2 g` Mapping AUW** (`6–8 min` tame oblique scan) |
| **D. Pad Origin Ritual, RTK Base & Ground Station Peripherals** | *Ground* | *Ground* | **\$815 – \$1,310** | Excludes existing Ubuntu 24.04 RTX 4070 SUPER PC |

*(Optional Future Expansion — Right-Eye Stereo VIO Add-On: `+12.5 g`, `+0.5 W`, `+\$57 – \$85` if onboard `OpenVINS` stereo VIO is later added for multi-second zero-satellite GNSS blackouts.)*

---

## 2. Airborne Subsystem A — Primary Single-Camera AR Sensing, Compute & RF Payload (`~85.7 g`, `~8.9 W`)

> [!CAUTION]
> **Non-Negotiable Mechanical & Timing Rules (Tasks 6.1 & 6.2):**
> 1. **Global Shutter Only:** Never substitute rolling-shutter MIPI sensors (`IMX219`/`IMX477`/`IMX708`); `12 ms` row skew shears fisheye gates during `400°–540°/s` snap-rolls.
> 2. **Rigid Camera-IMU Co-Mount:** The `ICM-42688-P` SPI IMU **must bolt directly to the rigid metal/CF camera bracket** (zero silicone gummies between lens housing and IMU) so `Kalibr` extrinsics $T_{\text{cam}}^{\text{imu}}$ remain invariant under `> 5 G` turns and propwash.
> 3. **Hardware `FSYNC` Microsecond Domain:** Drive the `AR0234CS` `FSYNC` pin and the `ICM-42688-P` `FSYNC`/`CLKIN` pin from the same hardware timer (`|Δt_sync| ≤ 0.2 ms`), recording exposure **midpoint** `t_exp_mid_us = t_trig_us + 0.5 * t_exp_dur_us`.

| Line | Component | Recommended Part / Model | Qty | Mass (g) | Power (W) | Est. Cost | Interface & Architectural Role |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| **A1** | **Air Companion SoC Module** | **Xunlong `Orange Pi CM5`** (`Rockchip RK3588S`, 8 GB LPDDR4X, 32 GB eMMC; U-shaped `3×100P` Hirose `DF40` — **NOT Radxa CM5 compatible**) | 1 | 13.0 | 5.0 | \$75 – \$95 | Hardware H.265 `MPP` low-latency encoder (`0` B-frames, intra-refresh + `116 B` `PREFIX_SEI_NUT`), `ImuPropagatedPoseProvider` (`1 kHz` tail), Track M keyframe logger, and future VIO headroom. |
| **A2** | **Minimal Carrier PCBA + Mezzanine & Heatsink** | **Custom `opi_cm5_minimal_carrier` `v0.3`** (`58×42 mm` 4-layer JLCPCB PCBA, [JLCPCB_ORDER_SPEC.md](jlcpcb_submission/JLCPCB_ORDER_SPEC.md)) + `6 mm` low-profile aluminum heatsink + printed `AOS 5 V5.1` mezzanine saddle & roof guard | 1 | 16.0 | 0.5 | \$35 – \$55 | Integrates `SCT2450STER` `5.19 V / 5 A` 6S sync buck + `SMBJ28A` TVS, `LM66200DRLR` USB-C ideal-diode mux, `RT9013-33GB` `500 mA` `+3V3_SENS` LDO, primary `J_CAM` `CSI0` + spare `J_CAM2` `CSI1`, `SPI0` + `PWM14` `FSYNC`, `UART3` (`PX4`) + `UART0` (`UM980`), and `USB 2.0 Host0` (`WFB-ng`). |
| **A3** | **FPV & Mapping Color Global-Shutter Camera** | **Arducam `B0429` (`UC-846` `onsemi AR0234CS`, `38×38 mm`)** 2-Lane MIPI CSI-2 Module (`720p90/120` live FPV & `1920×1200@60` / `1080p60` color global-shutter `RAW10`, external `XVS` `FSYNC` pad, `34×34 mm` M2 pattern, includes `150 mm` 22P-to-22P FPC) | 1 | 8.5 | 0.7 | \$89 – \$139 | Sole airborne camera: live `90/120 Hz` pilot video feed + `tag36h11` Pad Origin Ritual + Track M single-camera RTK-SfM/MVS arena mapping. Centered on nose at `p_body_cam_flu = [+0.11, 0.00, +0.035] m`, `+28°` uptilt. |
| **A4** | **Equidistant Fisheye M12 Lens** | **Arducam `LN008` (`M25156H14`) Metal M12 Fisheye Lens** (`1/2.5"` image circle, `f = 1.56 mm`, `F2.0`, integral `650 nm` IR-cut filter, `~143°` HFOV in `720p` `90/120 fps` mode; *backups: `LN031` / `LN007`*) | 1 | 3.0 | — | \$12 – \$20 | Threads directly into `B0429`'s `13 mm` M12 holder; calibrated with `Kalibr` `pinhole-equi` (`kb4`). Lock focus with Loctite 222 (metal holder) or Vibra-Tite VC-3 / E6000 (plastic holder). |
| **A5** | **Camera-Housing Rigid `1 kHz` SPI IMU** | **Breakaway `18.6×19.0 mm` `TDK ICM-42688-P` (`LCSC C1850418`) Nose Satellite PCB** (panelized via mouse-bites on `opi_cm5_minimal_carrier` `v0.3`, `Different Design = 2`; `8-pin JST-GH` + `3.3 V`/`1.98 V` `XVS` trigger tap, fed by carrier `+3V3_SENS` `RT9013-33GB`) | 1 | 2.5 | 0.1 | *(incl. in carrier PCBA)* | Rigidly `4× M2`-bolted coaxial `(X=0, Y=0)` directly onto `A6` rear datum face (`F.Cu` full-area backplane contact). Feeds `1 kHz` unbiased gyro/accel tail into `ImuPropagatedPoseProvider`. |
| **A6** | **Rigid Single-Camera + IMU Nose Bracket** | **Monolithic AOS 5 V5.1 Camera-IMU Housing** — exported in **7075-T6 CNC Billet** (`aos5_v51_arducam_imu_housing_cnc.step`) and **Support-Free PA12-CF / PETG-CF 3DP** (`aos5_v51_arducam_imu_housing_3dp.step` / `_print.stl`) | 1 | 20.1 *(PA12-CF)* | — | \$12 – \$38 | Slides directly into the `20.0 mm` AOS 5 V5.1 7075 aluminum camera cage (silicone gummies removed) with `4× M2` side screws pre-indexed at `+28.0°` pitch uptilt. |
| **A7** | **Single-Antenna Multi-Band RTK-GNSS Module** | **WitMotion `WTRTK-M20`** (`ByNav Alice M20` `1507`-ch `L1/L2/L5` GPS/Galileo/BDS/GLONASS `10 Hz` RTK Breakout, `MMCX` RF, `≤ 20 ns` `1PPS`; configured via ByNav NovAtel-style ASCII commands) *(Alt: Unicore `UM980` `20–50 Hz`)* | 1 | 10.0 | 0.6 | \$56 | Centimeter-level (`0.8–1.0 cm`) local `ENU` anchor + `1PPS` time pulse. Wired to `J_RTK` (`UART0` `460800`/`921600` baud `NMEA`/`RTCM3` + `1PPS` GPIO) or `H743` FC (`GPS_1_PROTOCOL=6` NMEA). |
| **A8** | **Multi-Band Active RTK Antenna** | **TE Connectivity / Linx `ANT-GNCP-C25L125100`** (`L1/L2/L5` Active RHCP Stacked Ceramic Patch, `25×25 mm`, `100 mm` `u.FL` coax + `U.FL-Jack-to-SMA-Plug` adapter into `WTRTK-M20` `MMCX-SMA` pigtail) *(Alt: `5.5 g` Active Helical)* | 1 | 18.7 | *(via A7)* | \$16 – \$22 | Tilted `~15°–20°` aft at `p_body_gnss_flu = [-0.04, 0.00, +0.03] m` so patch points at zenith in forward cruise (`1 kHz` SPI IMU bridges high-bank rolls). Measure `p_body_gnss` to `< 2 mm`. |
| **A9** | **`WFB-ng` 5.8 GHz Raw Wi-Fi Air Radio + Antennas** | **ALFA Network `Drone36`** (`RTL8812EU`, `29 dBm` FEM, `7-pin` harness → `4-pin JST-GH` `J_WFB` + `30×30 mm` heatsink; *alt: bare `BL-M8812EU2`*) + `2×` **iFlight `Albatross V2` `5.8 GHz` `LHCP` `u.FL`** antennas (`90°` diversity) | 1 | 11.5 | 2.0 | \$39 + \$18 | Raw 802.11 packet injection (`svpcom/wfb-ng` + `svpcom/rtl8812eu`, `k=8, n=12` short Reed-Solomon FEC, `< 5 ms` block completion) + `RTCM3`/MAVLink uplink. |
| | **Subsystem A Total** | | | **85.7 g** | **8.9 W** | **\$315 – \$410** | |

### Optional Payload Variants & Future Add-Ons
1. **Optional Future Expansion — Right-Eye Stereo VIO Add-On (`+12.5 g`, `+0.5 W`, `+\$57 – \$85` → `81.5 g` Full `Tier B2`):**
   - *When needed:* Only if `OpenVINS` stereo VIO is later deployed onboard `CM5` to survive multi-second (`≥ 2 s`) zero-satellite GNSS blackouts under dense canopy or indoors (`ar_fpv_tier_b1_b2_benchmark`). Not used for pre-flight `.glb` arena mapping or static-mesh occlusion.
   - *Parts to add:* `1×` secondary global-shutter MIPI CSI-2 camera (`OV9782`/`OV9282` or matched 2nd `AR0234CS`, `+5.5 g`, `\$35–\$55`, plugged into `A2`'s spare CSI-2 port and shared `FSYNC` line) + `1×` matched metal M12 fisheye lens (`+3.0 g`, `\$14–\$20`), and swap `A6` for a monolithic `7.5–11.0 cm` CNC/PA12-CF stereo camera-IMU bar (`+4.0 g` net, `+\$8–\$10`).
2. **Optional Ultra-Light Open-Sky Variant — `Tier B1` (`~40.5 g`, `~4.5 W`):**
   - For strictly open-sky fields where minimum weight overrides future onboard VIO headroom, replace `A1+A2` (`Orange Pi CM5` + `opi_cm5_minimal_carrier`, `29.0 g`) with a **Radxa Zero 3W (`RK3566`) or OpenIPC `SSC338Q` board** (`~11 g`, `~2.2 W`), keeping the exact same single camera (`A3+A4`), rigid `ICM-42688-P` (`A5+A6`), `UM980` RTK (`A7+A8`), and `RTL8812EU` (`A9`).

---

## 3. Airborne Subsystem B — 5" 6S Airframe, Propulsion & PX4 Flight Control (`~311.5 g`)

Configured to match the validated `600 g` `fpv5_6s` (`10.28:1` TWR, `540°/s+` Acro rates) vehicle profile in [run_live_px4_acro_sitl.py](../sim/isaac_pegasus/run_live_px4_acro_sitl.py):

| Line | Component | Recommended Part / Model | Qty | Mass (g) | Est. Cost | Selection & PX4 Configuration Notes |
| :---: | :--- | :--- | :---: | :---: | :---: | :--- |
| **B1** | **5" Carbon Fiber Frame** | **`AOS 5 V5.1` Freestyle Frame Kit** (`228 mm` wheelbase, `6 mm` arms, `32.0×30.5 mm` top-plate M3 grid, `20.0 mm` 7075 aluminum front cage — **NOT `AOS 5R` Race**) | 1 | 120.0 | \$75 – \$95 | Exact CAD datum for `A2` top-plate mezzanine saddle and `A6` `+28.0°` hard-mounted camera-IMU nose housing while holding peripheral swept-propeller FOV `≤ 15%` (`8.3%–13.5%`). |
| **B2** | **Flight Controller (`PX4 v1.14.3`)** | **Holybro `Kakute H743`** *(or Holybro `Kakute H7 v2` / Matek `H743-SLIM V3`)* (`STM32H743` 480 MHz, dual IMU, 6+ UARTs, SD blackbox — *avoid non-PX4 `BLITZ H7`*) | 1 | 8.5 | \$65 – \$80 | Runs `PX4 v1.14.3`. Boot params: `EKF2_GPS_DELAY=0`, `EKF2_EV_DELAY=0`, `EKF2_HGT_REF=1` (GNSS/EV), `EKF2_BARO_CTRL=0` (suppress propwash baro drift). Soft-mounted on silicone gummies. |
| **B3** | **6S 4-in-1 Brushless ESC** | **iFlight `BLITZ E55` (`55A/65A`), Holybro `Tekko32 F4 65A`, or Hobbywing `XRotor Micro 60A` 4-in-1 ESC** (`30.5×30.5 mm`, `BLHeli_32` / `AM32`, `3–6S`, bidirectional `DShot600`, `1000 µF 35V` low-ESR cap) | 1 | 16.5 | \$65 – \$80 | Mandatory `1000 µF 35V` low-ESR capacitor across ESC `VBAT` (+ carrier `SMBJ28A` TVS) prevents `6S` active-braking spikes from disturbing `RK3588S` or MIPI CSI lanes. |
| **B4** | **6S Brushless Motors** | **`2207` or `2306.5` `1850–1950 KV` 6S Motors** (e.g., T-Motor `F60 Pro V 2207.5 1950KV` or RCINPOWER `Wasp Major 22.6-6.5 1860KV`) | 4 | 132.0 *(33 g ea)* | \$92 – \$112 | Produces `~1.50–1.60 kgf` thrust per motor on `5.1"` props (`~6.17 kgf` total = `10.5:1` TWR at `585.5 g`). |
| **B5** | **5.1" Tri-Blade Propellers** | **Gemfan `Hurricane 51433` or HQProp `J37 5.1×3.7×3`** Polycarbonate Props (2 CW + 2 CCW per set; buy 10+ spare sets) | 1 set | 15.0 | \$3 – \$4 *(per set)* | Crisp low-end throttle authority for hover/near-field gate threading with low blade-flutter vibration. |
| **B6** | **2.4 GHz ExpressLRS Receiver** | **Radiomaster `RP3` Diversity or Happymodel `EP1 Dual` TCXO 2.4 GHz ELRS RX** (`CRSF` at `420000` baud, `500 Hz` packet rate) | 1 | 2.5 | \$15 – \$22 | Sub-`3 ms` deterministic RC control link matching `elrs_hid_controller` `540°/s` Actual-Rates profile. |
| **B7** | **Avionics `J_VBAT` Pigtail, Locking `JST-GH` Loom & Fasteners** | **20–22 AWG Silicone `J_VBAT` Lead (or `XT30` inline tap) + Pre-Crimped `JST-GH` `1.25 mm` Harnesses (`8P`, `2× 6P`, `4P`, `3P`) + `M2`/`M2.5`/`M3` Hardware & `250 mm` Battery Straps** | 1 set | 17.0 | \$18 – \$27 | `5.19 V / 5 A` 6S synchronous buck (`SCT2450STER`) + `SMBJ28A` TVS is integrated directly on `A2` (`opi_cm5_minimal_carrier`), isolating `Orange Pi CM5` + `RTL8812EU` burst RF current from the FC's internal 5V rail. |
| | **Subsystem B Total** | | | **311.5 g** | **\$318 – \$405** | |

---

## 4. Airborne Subsystem C — Mission-Matched 6S LiPo Battery Packs

| Mission Profile | Recommended 6S Pack (`22.2 V` Nominal) | Pack Mass | Resulting AUW | Flight Envelope | Est. Cost |
| :--- | :--- | :---: | :---: | :--- | :---: |
| **C1. High-Rate Acro & Virtual Gate Racing** | **Tattu `R-Line Version 5.0` `1200 mAh` (or `1300 mAh`) `6S 150C`** XT60 | `~197 – 212 g` | **`~578 – 593 g`** | `3.5 – 4.5 min` aggressive `400°–540°/s` acro (`10.5:1` TWR) | \$32 – \$42 |
| **C2. Pre-Flight Arena Mapping (`Parallel Track M`)** | **Tattu `R-Line` / GNB `1550 mAh – 1800 mAh` `6S 120C`** XT60 | `~255 – 285 g` | **`~636 – 666 g`** | **`6.0 – 8.0 min` (`360–480 s`)** tame `4.5–6.5 m/s` oblique scan (`≥ 20%` reserve) | \$42 – \$55 |

---

## 5. Airborne Signal, Clock-Sync & Power Interconnect Diagram

```mermaid
flowchart LR
    subgraph Power["6S Power Distribution & Carrier Power Stage (opi_cm5_minimal_carrier v0.3)"]
        LiPo["6S LiPo (22.2V)"] -->|"XT60 + 1000uF Cap"| ESC["55-65A 4-in-1 ESC"]
        ESC -->|"VBAT"| FC_PWR["Kakute H743 FC (Internal 5V)"]
        ESC -->|"J_VBAT + SMBJ28A TVS"| BEC["On-Carrier U1 SCT2450STER (5.19V / 5A Sync Buck)"]
        BEC -->|"+5V_BUCK -> U3 LM66200 Ideal-Diode Mux (+5V_SYS)"| CM5["Orange Pi CM5 (RK3588S, 8GB/32GB)"]
        BEC -->|"+5V_BUCK"| WFB["BL-M8812EU2 (RTL8812EU) WFB-ng Air NIC"]
        CM5 -->|"+5V_SYS -> U2 RT9013-33GB (+3V3_SENS 500mA LDO)"| IMU["ICM-42688-P Nose Satellite IMU + J_CAM 3.3V"]
    end

    subgraph RigidNose["Rigid Monolithic Nose Camera-IMU Mount (Zero Gummies)"]
        FSYNC["CM5 PWM14 Hardware FSYNC (90/120 Hz)"] -->|"XVS Trigger"| Cam["Arducam B0429 (AR0234CS Color GS + LN008 1.56mm)"]
        FSYNC -->|"FSYNC"| IMU
        CamOpt["Optional Future 2nd GS Cam (Stereo VIO)"]
        FSYNC -.->|"Spare FSYNC Tap"| CamOpt
    end

    Cam -->|"J_CAM MIPI CSI0 (720p90-120 / 1200p60)"| CM5
    CamOpt -.->|"Spare J_CAM2 2-Lane MIPI CSI1"| CM5
    IMU -->|"J_IMU 24 MHz SPI0 + DRDY IRQ (1 kHz)"| CM5

    RTK["WTRTK-M20 (ByNav M20 10Hz L1/L2/L5 RTK) + Linx Active Patch"] -->|"J_RTK 460800/921600 Baud UART0 + 1PPS GPIO"| CM5
    ELRS["ELRS 2.4 GHz Diversity RX"] -->|"CRSF UART (500 Hz)"| H743["Kakute H743 (PX4 v1.14.3)"]
    H743 <-->|"J_FC 2M Baud UART3 + TIMESYNC GPIO (Pin 1 NC)"| CM5
    CM5 <-->|"J_WFB High-Speed USB 2.0 Host0 (H.265 + 116B PREFIX_SEI_NUT, FEC k=8,n=12 + RTCM3)"| WFB
```

---

## 6. Subsystem D — Field Calibration, RTK Base & Ground-Station Kit

Because `ar_fpv` uses **Option B (In-Band Pose-Stamped Ground Compositing)** and the **3-Second Pre-Arm Pad Origin Ritual** ([pad_calibrator.hpp](../tools/pad_calibrator/pad_calibrator.hpp)), these ground items are required to bring up Phase 3 Tasks `6.1`–`6.3`:

| Line | Component | Specification & Purpose | Qty | Est. Cost |
| :---: | :--- | :--- | :---: | :---: |
| **D1** | **Unified Mast RTK Base + Surveyor Tripod** | **Holybro `H-RTK F9P Base`** (`u-blox ZED-F9P` `L1/L2` USB-C Base + `5/8"-11` High-Gain UFO Survey Antenna) mounted atop a `5/8"-11` extension pole (`35–50 cm` above `WFB-ng` array) on a **Bosch `BT160`** `63"` Aluminum Contractor's Tripod. Streams `RTCM 3.3` (`1005, 1074, 1084, 1094, 1124, 1230`) into Ground Station → `WFB-ng` uplink to `WTRTK-M20` drone rover. | 1 | \$330 – \$365 |
| **D2** | **True-ENU Vertical `tag36h11` Pad Ritual Board & Launch Mat** | **Matte `3 mm` Aluminum Composite (`Dibond`) Board** printed with default `2×2` `tag36h11` layout (`0.22 m` tag width, board center `[1.60, 0.00, 0.92] m` ENU) on rigid frame with left/right ground survey pins at `[1.60, ±0.90, 0.00] m` (`1.80 m` baseline for `< 0.1°` True-North RTK rover touch) + weighted `(0, 0, 0)` Takeoff Mat. | 1 | \$65 – \$95 |
| **D3** | **`Kalibr` Benchtop Camera-IMU Target (`Task 6.1`)** | **Rigid Matte `Dibond` `6×6` `AprilGrid` Target** (`60×60 cm`, zero flex) for offline `Kalibr` joint `pinhole-equi` (`kb4`) + `T_cam_imu` + temporal offset calibration (`< 0.2 ms`). | 1 | \$45 – \$70 |
| **D4** | **Unified Mast `WFB-ng` Diversity Array & Hub (`Task 6.2`)** | **`2×` `ALFA Network Drone36` (`RTL8812EU`)** + `35×35 mm` heatsinks & `5V` fan + **`4×` `15 cm` `u.FL-to-SMA` Bulkheads** + **`2×` `Lumenier AXII 2` `5.8 GHz LHCP` Diversity Bundles** (`2×` Omnis + `2×` Patches) plugged into a **Kingwin `KWI-TPHUB07`** `7–30 V` Powered Metal Hub → Shielded `USB 2.0` (`Type-A` to `Type-B`) cable to Ubuntu 24.04 PC. | 1 set | \$215 – \$260 |
| **D5** | **Direct-Scanout `90/120 Hz` Zero-Buffer FPV Goggles** | **Native `90/120 Hz` HDMI / DisplayPort OLED FPV Goggles or Micro-OLED HMD** with **zero frame-buffer scaler IC** (e.g., **HDZero Goggles** via `720p90` low-latency HDMI-in, or direct-DP `90/120 Hz` SteamVR/DRM-lease micro-OLED HMD driven via `/dev/dri/card1:HDMI-A-1` `DRM_MODE_PAGE_FLIP_ASYNC`). *Avoid consumer goggles whose HDMI-in scaler buffers `15–35 ms`.* | 1 | \$350 – \$600 |
| **D6** | **ExpressLRS 2.4 GHz EdgeTX Radio Handset** | **Radiomaster `Boxer` / `TX16S MKII` / `GX12`** (`1 W` internal 2.4 GHz ExpressLRS TX, Hall gimbals, `500 Hz` packet rate; doubles as USB HID controller for SITL). | 1 | \$100 – \$140 |
| **D7** | **Glass-to-Glass Photon Latency Probe (`Task 6.3`)** | **Fast PIN Photodiode (`BPW34` + transimpedance amp) + Hardware LED Flash Trigger** connected to dual-channel oscilloscope/logic analyzer to verify end-to-end photon-to-photon latency `≤ 30 ms` in the field. | 1 | \$20 – \$30 |
| | **Subsystem D Total** *(excl. existing Ubuntu 24.04 RTX 4070 SUPER Ground PC)* | | | **\$815 – \$1,310** |

---

## 7. Pre-Purchase Verification Checklist (Before Ordering Hardware)

1. **Sensor `FSYNC` Pin Accessibility:** Confirm the specific `AR0234CS` (or `OV9782`) MIPI breakout PCB exposes a physical `FSYNC` / `XVS` pad (some low-cost webcam modules tie `FSYNC` to ground internally).
2. **Lens Image Circle Coverage:** Match the M12 fisheye lens image circle (`1/2.6"` for `AR0234`, `1/4"` for `OV9782`) so `130°–140°` HFOV fills `16:9` (`1280×720` / `1920×1080`) without hard mechanical vignetting rings.
3. **Frame Standoff Clearance:** Verify front carbon standoffs on the chosen 5" frame sit at or behind the M12 lens entrance pupil (`x = +0.11 m` in `FLU`) so standoffs do not occlude the `130°–140°` horizontal field of view.
4. **RF Band Separation:** Keep RC control on **2.4 GHz ExpressLRS** (`B6`) and video/SEI on **5.8 GHz `WFB-ng`** (`A9`/`D4`, DFS-free UNII-3 channels `149–165`) with coax routed away from `UM980` `1.17–1.57 GHz` GNSS L1/L2/L5 feedline to prevent LNA desense.
