# WorldLock FPV (`ar_fpv`) — Physical 5" 6S Drone Bill of Materials (Phase 3 / Milestone 6)

> [!IMPORTANT]
> **Architecture Alignment (Single-Camera Current Runtime Baseline):**
> This BOM implements the **Phase 3 (Milestone 6)** physical 5" 6S airframe and field kit matching the active single-camera C++20 runtime (`ar_fpv_ros2_sitl_bridge`, `ImuPropagatedPoseProvider`, `PadCalibrator`, and Parallel Track M `Single-Camera RTK-SfM/MVS` in [ar_fpv_source_of_truth.md](ar_fpv_source_of_truth.md), [milestone_tasks.md](milestone_tasks.md), and [arena_mapping_pipeline.md](arena_mapping_pipeline.md)):
> - **Primary Air Payload (`~69.0 g`, `~9.1 W`):** `RK3588S` (`Radxa CM5`, keeping a 2nd MIPI CSI-2 port open for future VIO expansion) + **single** `120 Hz` global-shutter fisheye camera (`AR0234CS`) + camera-bracket-bolted `ICM-42688-P` `1 kHz` SPI IMU + `UM980` / `ZED-F9P` single-antenna multi-band RTK + `RTL8812EU` `WFB-ng` raw RF link.
> - **Hard System Budgets Supported:** `≤ 30 ms` glass-to-glass (`720p120` / `1080p90–120`), `|Δt_sync| ≤ 0.2 ms` hardware `FSYNC`, `≤ 3 cm` local `ENU` position across open-sky and Mahalanobis-gated tree-canopy multipath (`18/18` Phase 2 gates), single-camera pre-flight `.glb` mapping, and `~585–600 g` acro AUW (`~10.5:1` thrust-to-weight on 6S).

---

## 1. Mass, Power & Cost Rollup Summary

| Subsystem Group | Mass (g) | Avg Power (W) | Est. Unit Cost (USD) | Notes |
| :--- | :---: | :---: | :---: | :--- |
| **A. Primary Single-Camera AR Compute, RTK & `WFB-ng` Payload** | **69.0 g** | **9.1 W** | **\$290 – \$390** | Matches active single-cam flight + Track M mapping stack |
| **B. 5" 6S Airframe, Propulsion & PX4 Flight Control** | **311.5 g** | *Propulsion* | **\$318 – \$405** | Dry airframe + motors + H743 FC + 60A ESC + ELRS |
| **Dry Drone Total (Airframe + Primary AR Payload, No LiPo)** | **380.5 g** | **~12.0 W** *(avionics)* | **\$608 – \$795** | Ready for mission-matched 6S LiPo pack |
| **C1. 6S Acro / AR Racing LiPo (`1200–1300 mAh 6S`)** | **+205.0 g** | — | **\$32 – \$42** | **`585.5 g` Acro AUW** (`~10.5:1` TWR, matches `fpv5_6s`) |
| **C2. 6S Arena Mapping LiPo (`1550–1800 mAh 6S`, Track M)** | *(268.0 g alt)* | — | **\$42 – \$55** | **`648.5 g` Mapping AUW** (`6–8 min` tame oblique scan) |
| **D. Pad Origin Ritual, RTK Base & Ground Station Peripherals** | *Ground* | *Ground* | **\$815 – \$1,310** | Excludes existing Ubuntu 24.04 RTX 4070 SUPER PC |

*(Optional Future Expansion — Right-Eye Stereo VIO Add-On: `+12.5 g`, `+0.5 W`, `+\$57 – \$85` if onboard `OpenVINS` stereo VIO is later added for multi-second zero-satellite GNSS blackouts.)*

---

## 2. Airborne Subsystem A — Primary Single-Camera AR Sensing, Compute & RF Payload (`~69.0 g`, `~9.1 W`)

> [!CAUTION]
> **Non-Negotiable Mechanical & Timing Rules (Tasks 6.1 & 6.2):**
> 1. **Global Shutter Only:** Never substitute rolling-shutter MIPI sensors (`IMX219`/`IMX477`/`IMX708`); `12 ms` row skew shears fisheye gates during `400°–540°/s` snap-rolls.
> 2. **Rigid Camera-IMU Co-Mount:** The `ICM-42688-P` SPI IMU **must bolt directly to the rigid metal/CF camera bracket** (zero silicone gummies between lens housing and IMU) so `Kalibr` extrinsics $T_{\text{cam}}^{\text{imu}}$ remain invariant under `> 5 G` turns and propwash.
> 3. **Hardware `FSYNC` Microsecond Domain:** Drive the `AR0234CS` `FSYNC` pin and the `ICM-42688-P` `FSYNC`/`CLKIN` pin from the same hardware timer (`|Δt_sync| ≤ 0.2 ms`), recording exposure **midpoint** `t_exp_mid_us = t_trig_us + 0.5 * t_exp_dur_us`.

| Line | Component | Recommended Part / Model | Qty | Mass (g) | Power (W) | Est. Cost | Interface & Architectural Role |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| **A1** | **Air Companion SoC Module** | **Radxa CM5** (`Rockchip RK3588S`, 8 GB LPDDR5, 64 GB eMMC) | 1 | 13.0 | 5.0 | \$85 – \$105 | Hardware H.265 `MPP` low-latency encoder (`0` B-frames, intra-refresh + `116 B` `PREFIX_SEI_NUT`), `ImuPropagatedPoseProvider` (`1 kHz` tail), Track M keyframe logger, and future VIO headroom. |
| **A2** | **Lite CSI/USB Carrier + Heatsink** | **Radxa CM5 IO / Custom Stripped Carrier** (2× 4-lane MIPI CSI-2, SPI, 2× UART, USB 3.0) + low-profile CNC aluminum finned heatsink | 1 | 16.0 | 0.5 | \$35 – \$55 | Exposes primary MIPI CSI-2 (leaving 2nd CSI-2 port open for optional future stereo expansion), hardware `SPI` + `GPIO FSYNC`, `UART` (`PX4` + `UM980`), and `USB 3.0` (`WFB-ng` NIC). |
| **A3** | **FPV & Mapping Color Global-Shutter Camera** | **Arducam `B0429` (`UC-846` `onsemi AR0234CS`, `38×38 mm`)** Raw MIPI CSI-2 Module (`1920×1200`, `720p120` & `1080p60/90` color global-shutter `RAW10`, external `XVS` `FSYNC` pad, `34×34 mm` M2 pattern) | 1 | 8.5 | 0.7 | \$89 – \$139 | Sole airborne camera: live `120 Hz` pilot video feed + `tag36h11` Pad Origin Ritual + Track M single-camera RTK-SfM/MVS arena mapping. Centered on nose at `p_body_cam_flu = [+0.11, 0.00, +0.035] m`, `+28°` uptilt. |
| **A4** | **Equidistant Fisheye M12 Lens** | **Low-Distortion-Drift Metal M12 Fisheye Lens** (`1/2.5"` image circle, `130°–140°` HFOV, `f ≈ 1.8–2.1 mm`, `F2.0`, IR-cut filter, metal lock-ring + Loctite 222) | 1 | 3.0 | — | \$14 – \$20 | Swaps onto `B0429` M12 holder; calibrated with `Kalibr` `pinhole-equi` (`kb4`). Metal barrel + threadlocked focus ring prevents thermal/crash focus shift. |
| **A5** | **Camera-Housing Rigid `1 kHz` SPI IMU** | **Breakaway `18.6×19.0 mm` `TDK ICM-42688-P` (`LCSC C1850418`) Nose Satellite PCB** (panelized via mouse-bites on `opi_cm5_minimal_carrier` `v0.3`, `Different Design = 2`; `8-pin JST-GH` + `3.3 V`/`1.98 V` `XVS` trigger tap, fed by carrier `+3V3_SENS` `LP5907-3.3`) | 1 | 2.5 | 0.1 | *(incl. in carrier PCBA)* | Rigidly `4× M2`-bolted coaxial `(X=0, Y=0)` directly onto `A6` rear datum face (`F.Cu` full-area backplane contact). Feeds `1 kHz` unbiased gyro/accel tail into `ImuPropagatedPoseProvider`. |
| **A6** | **Rigid Single-Camera + IMU Nose Bracket** | **Monolithic AOS 5 V5.1 Camera-IMU Housing** — exported in **7075-T6 CNC Billet** (`aos5_v51_arducam_imu_housing_cnc.step`) and **Support-Free PA12-CF / PETG-CF 3DP** (`aos5_v51_arducam_imu_housing_3dp.step` / `_print.stl`) | 1 | 20.1 *(PA12-CF)* | — | \$12 – \$38 | Slides directly into the `20.0 mm` AOS 5 V5.1 7075 aluminum camera cage (silicone gummies removed) with `4× M2` side screws pre-indexed at `+28.0°` pitch uptilt. |
| **A7** | **Single-Antenna Multi-Band RTK-GNSS Module** | **Unicore `UM980`** (`20–50 Hz` GPS/Galileo/BDS/GLONASS L1/L2/L5 RTK) Breakout *(Alt: u-blox `ZED-F9P` `20–25 Hz` L1/L2 RTK)* | 1 | 6.5 | 0.8 | \$55 – \$65 | Centimeter-level (`≤ 2 cm`) local `ENU` anchor + `PPS` time pulse. Wired to `CM5` (`UART` + `PPS` GPIO) or `H743` FC (`EKF2_GPS_DELAY = 0`). |
| **A8** | **Multi-Band Active RTK Helical Antenna** | **L1/L2/L5 Active Helical UAV GNSS Antenna** (`u.FL` / `SMA`, right-hand circular polarized, rigid TPU/CF tail mast at `p_body_gnss_flu = [-0.04, 0.00, +0.03] m` or rear standoff) | 1 | 5.5 | *(via A7)* | \$14 – \$20 | Helical pattern maintains carrier-phase lock during `20°–60°` high-bank turns far better than flat ceramic patch antennas. Measure `p_body_gnss` to `< 2 mm`. |
| **A9** | **`WFB-ng` 5.8 GHz Raw Wi-Fi Air Radio + Antennas** | **`RTL8812EU` (`BL-M8812EU2`)** 5.8 GHz Monitor-Mode Module *(preferred lower heat vs. `RTL8812AU`)* + `2×` 5.8 GHz LHCP linear/omni u.FL antennas (`90°` polarization diversity) + coax/MIPI flex cables | 1 | 11.5 | 2.0 | \$10 – \$20 | Raw 802.11 packet injection (`svpcom/wfb-ng`, `k=8, n=12` short Reed-Solomon FEC, `< 5 ms` block completion) + RTCM3/MAVLink uplink. |
| | **Subsystem A Total** | | | **69.0 g** | **9.1 W** | **\$290 – \$390** | |

### Optional Payload Variants & Future Add-Ons
1. **Optional Future Expansion — Right-Eye Stereo VIO Add-On (`+12.5 g`, `+0.5 W`, `+\$57 – \$85` → `81.5 g` Full `Tier B2`):**
   - *When needed:* Only if `OpenVINS` stereo VIO is later deployed onboard `CM5` to survive multi-second (`≥ 2 s`) zero-satellite GNSS blackouts under dense canopy or indoors (`ar_fpv_tier_b1_b2_benchmark`). Not used for pre-flight `.glb` arena mapping or static-mesh occlusion.
   - *Parts to add:* `1×` secondary global-shutter MIPI CSI-2 camera (`OV9782`/`OV9282` or matched 2nd `AR0234CS`, `+5.5 g`, `\$35–\$55`, plugged into `A2`'s spare CSI-2 port and shared `FSYNC` line) + `1×` matched metal M12 fisheye lens (`+3.0 g`, `\$14–\$20`), and swap `A6` for a monolithic `7.5–11.0 cm` CNC/PA12-CF stereo camera-IMU bar (`+4.0 g` net, `+\$8–\$10`).
2. **Optional Ultra-Light Open-Sky Variant — `Tier B1` (`~40.5 g`, `~4.5 W`):**
   - For strictly open-sky fields where minimum weight overrides future onboard VIO headroom, replace `A1+A2` (`Radxa CM5` + carrier, `29.0 g`) with a **Radxa Zero 3W (`RK3566`) or OpenIPC `SSC338Q` board** (`~11 g`, `~2.2 W`), keeping the exact same single camera (`A3+A4`), rigid `ICM-42688-P` (`A5+A6`), `UM980` RTK (`A7+A8`), and `RTL8812EU` (`A9`).

---

## 3. Airborne Subsystem B — 5" 6S Airframe, Propulsion & PX4 Flight Control (`~311.5 g`)

Configured to match the validated `600 g` `fpv5_6s` (`10.28:1` TWR, `540°/s+` Acro rates) vehicle profile in [run_live_px4_acro_sitl.py](../sim/isaac_pegasus/run_live_px4_acro_sitl.py):

| Line | Component | Recommended Part / Model | Qty | Mass (g) | Est. Cost | Selection & PX4 Configuration Notes |
| :---: | :--- | :--- | :---: | :---: | :---: | :--- |
| **B1** | **5" Carbon Fiber Frame** | **5" Deadcat or Wide-X Freestyle/Race Frame** (`220–225 mm` wheelbase, `5 mm` T700 arms, `2.5 mm` top/bottom plates — e.g., AOS 5 EVO, QAV-S 2 Joshua Bardwell SE, or ImpulseRC Apex 5 DC) | 1 | 120.0 | \$75 – \$95 | Standard front camera cage mounts `A6` single-camera + `ICM-42688-P` bracket cleanly at `x = +0.11 m` while holding peripheral swept-propeller FOV `≤ 15%` (`8.3%–13.5%`). |
| **B2** | **Flight Controller (`PX4 v1.14.3`)** | **Holybro `Kakute H743`** *(or Holybro `Kakute H7 v2` / Matek `H743-SLIM V3`)* (`STM32H743` 480 MHz, dual IMU, 6+ UARTs, SD blackbox) | 1 | 8.5 | \$65 – \$80 | Runs `PX4 v1.14.3`. Boot params: `EKF2_GPS_DELAY=0`, `EKF2_EV_DELAY=0`, `EKF2_HGT_REF=1` (GNSS/EV), `EKF2_BARO_CTRL=0` (suppress propwash baro drift). Soft-mounted on silicone gummies. |
| **B3** | **6S 4-in-1 Brushless ESC** | **Holybro `Tekko32 F4 65A` or Hobbywing `XRotor Micro 60A` 4-in-1 ESC** (`BLHeli_32` / `AM32`, `3–6S`, bidirectional `DShot600`, `1000 µF 35V` Panasonic FM low-ESR cap + TVS diode) | 1 | 16.5 | \$65 – \$80 | Mandatory `1000 µF 35V` low-ESR capacitor + TVS across `VBAT` prevents `6S` active-braking voltage spikes from resetting the `RK3588S` or corrupting MIPI CSI lanes. |
| **B4** | **6S Brushless Motors** | **`2207` or `2306.5` `1850–1950 KV` 6S Motors** (e.g., T-Motor `F60 Pro V 2207.5 1950KV` or RCINPOWER `Wasp Major 22.6-6.5 1860KV`) | 4 | 132.0 *(33 g ea)* | \$92 – \$112 | Produces `~1.50–1.60 kgf` thrust per motor on `5.1"` props (`~6.17 kgf` total = `10.5:1` TWR at `585.5 g`). |
| **B5** | **5.1" Tri-Blade Propellers** | **Gemfan `Hurricane 51433` or HQProp `J37 5.1×3.7×3`** Polycarbonate Props (2 CW + 2 CCW per set; buy 10+ spare sets) | 1 set | 15.0 | \$3 – \$4 *(per set)* | Crisp low-end throttle authority for hover/near-field gate threading with low blade-flutter vibration. |
| **B6** | **2.4 GHz ExpressLRS Receiver** | **Radiomaster `RP3` Diversity or Happymodel `EP1 Dual` TCXO 2.4 GHz ELRS RX** (`CRSF` at `420000` baud, `500 Hz` packet rate) | 1 | 2.5 | \$15 – \$22 | Sub-`3 ms` deterministic RC control link matching `elrs_hid_controller` `540°/s` Actual-Rates profile. |
| **B7** | **Dedicated Avionics Power BEC & Harness** | **Matek `BEC12S-PRO` or Pololu `D36V50F5` Synchronous Buck (`5.2 V / 4.5 A`)** + XT60H pigtail, twisted shielded SPI/UART Loom, M3 titanium/steel hardware & battery strap | 1 | 17.0 | \$18 – \$27 | Isolates `CM5` + `RTL8812EU` burst RF current (`~2.5 A` peaks during TX) from the Flight Controller's internal 5V rail. |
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
    subgraph Power["6S Power Distribution"]
        LiPo["6S LiPo (22.2V)"] -->|"XT60 + 1000uF Cap + TVS"| ESC["60A 4-in-1 ESC"]
        ESC -->|"VBAT"| FC_PWR["Kakute H743 FC (Internal 5V)"]
        ESC -->|"VBAT"| BEC["Dedicated 5.2V / 4.5A Sync Buck"]
        BEC -->|"Clean 5.2V"| CM5["Radxa CM5 (RK3588S)"]
        BEC -->|"Clean 5.2V"| WFB["RTL8812EU WFB-ng Air NIC"]
        CM5 -->|"3.3V -> TPS7A2033 Ultra-Low-Noise LDO"| IMU["ICM-42688-P Camera IMU"]
    end

    subgraph RigidNose["Rigid Monolithic Nose Camera-IMU Mount (Zero Gummies)"]
        FSYNC["CM5 / Timer PWM FSYNC (120 Hz)"] -->|"Hardware Trigger"| Cam["AR0234CS Color GS (Pilot + Mapping Feed)"]
        FSYNC -->|"FSYNC + 32 kHz CLKIN"| IMU
        CamOpt["Optional Future 2nd GS Cam (Stereo VIO)"]
        FSYNC -.->|"Spare FSYNC Tap"| CamOpt
    end

    Cam -->|"4-Lane MIPI CSI-2 Port 0 (720p120 / 1080p120)"| CM5
    CamOpt -.->|"Spare MIPI CSI-2 Port 1"| CM5
    IMU -->|"24 MHz SPI + DRDY IRQ (1 kHz)"| CM5

    RTK["UM980 Multi-Band RTK + Helical Ant"] -->|"921600 Baud UART + 1PPS GPIO"| CM5
    ELRS["ELRS 2.4 GHz Diversity RX"] -->|"CRSF UART (500 Hz)"| H743["Kakute H743 (PX4 v1.14.3)"]
    H743 <-->|"2M Baud UART + Hardware TIMESYNC GPIO"| CM5
    CM5 <-->|"USB 3.0 (H.265 + 116B PREFIX_SEI_NUT, FEC k=8,n=12 + RTCM3)"| WFB
```

---

## 6. Subsystem D — Field Calibration, RTK Base & Ground-Station Kit

Because `ar_fpv` uses **Option B (In-Band Pose-Stamped Ground Compositing)** and the **3-Second Pre-Arm Pad Origin Ritual** ([pad_calibrator.hpp](../tools/pad_calibrator/pad_calibrator.hpp)), these ground items are required to bring up Phase 3 Tasks `6.1`–`6.3`:

| Line | Component | Specification & Purpose | Qty | Est. Cost |
| :---: | :--- | :--- | :---: | :---: |
| **D1** | **Portable RTK Base Station + Tripod** | **Unicore `UM980` or u-blox `ZED-F9P` Base Kit** + survey-grade L1/L2/L5 UFO/choke-ring antenna on `1.8 m` tripod. Streams `RTCM 3.3` (`1005, 1074, 1084, 1094, 1124, 1230`) into Ground Station → `WFB-ng` uplink to drone. | 1 | \$160 – \$240 |
| **D2** | **True-ENU Vertical `tag36h11` Pad Ritual Board & Launch Mat** | **Matte `3 mm` Aluminum Composite (`Dibond`) Board** printed with default `2×2` `tag36h11` layout (`0.22 m` tag width, board center `[1.60, 0.00, 0.92] m` ENU) on rigid frame with left/right ground survey pins at `[1.60, ±0.90, 0.00] m` (`1.80 m` baseline for `< 0.1°` True-North RTK rover touch) + weighted `(0, 0, 0)` Takeoff Mat. | 1 | \$65 – \$95 |
| **D3** | **`Kalibr` Benchtop Camera-IMU Target (`Task 6.1`)** | **Rigid Matte `Dibond` `6×6` `AprilGrid` Target** (`60×60 cm`, zero flex) for offline `Kalibr` joint `pinhole-equi` (`kb4`) + `T_cam_imu` + temporal offset calibration (`< 0.2 ms`). | 1 | \$45 – \$70 |
| **D4** | **`WFB-ng` Ground Diversity Wi-Fi Array (`Task 6.2`)** | **`2×` to `4×` `RTL8812AU` / `RTL8812EU` High-Power Dual-Stream USB 3.0 Adapters** (e.g., ASUS `USB-AC56` or `BL-M8812EU2` Carrier) + powered USB 3.0 hub + `2×` 5.8 GHz `14 dBi` LHCP crosshair/patch antennas & `2×` LHCP omnis. Plugs into existing Ubuntu 24.04 RTX 4070 SUPER host. | 1 set | \$75 – \$135 |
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
