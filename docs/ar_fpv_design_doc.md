# AR FPV Drone System: Goals, Architecture & Early Design Decisions

> [!NOTE]
> **Document Role:** This document captures architectural rationale, prior-art lessons, trade-off matrices, made choices, and undecided/future options. For the authoritative, replace-in-place specification of **active decisions and wire/shader contracts**, always consult [ar_fpv_source_of_truth.md](ar_fpv_source_of_truth.md).

## 1. Vision, High-Level Goals & System Budgets

### Project Objective
Build a real-time **Video-See-Through Augmented Reality First-Person View (AR FPV)** drone system that renders 3D world-locked virtual entities (race gates, waypoints, geofences, tactical markers) onto a live low-latency FPV camera stream such that digital objects appear physically anchored to the ground with realistic perspective and occlusion—even under aggressive maneuvering.

### Target Outcomes & Quantitative Budgets

| Parameter | Target Budget | Engineering Rationale |
| :--- | :--- | :--- |
| **Glass-to-Glass Video Latency** | **≤ 30 ms** (stretch: ≤ 25 ms) | Keeps human pilot-in-the-loop control crisp and prevents pilot-induced oscillations (PIO) and motion sickness. |
| **Pose-to-Frame Exposure Sync** | **\|Δt_sync\| ≤ 0.5 ms** | At 300°/s roll/pitch rate on a 120° FOV 1080p feed (~16 px/deg), every 1 ms of timestamp error causes **~4.8 px** of angular slip. |
| **Angular Attitude Accuracy** | **≤ 0.25° RMS** (roll/pitch/yaw) | Keeps distant virtual entities (> 30 m) from visibly bobbing or swinging (≤ 4 px steady-state error). |
| **Positional Accuracy (Local Frame)** | **≤ 3 cm** (x, y, z relative to origin) | Prevents gate-post parallax shift and ground-plane floating during close proximity fly-throughs. |
| **Frame Rate & Resolution** | **720p120 or 1080p90/120** (`1080p60` bench-only) | `≥ 90/120 Hz` sensor readout & display scanout are required to hold glass-to-glass `≤ 30 ms` (60 Hz readout + scanout alone consumes 25–33 ms). |

> [!IMPORTANT]
> **Counter-Intuitive Principle: Exact Exposure Matching vs. Forward Pose Prediction**
> Unlike *optical see-through* AR headsets (where the pilot sees the real world instantaneously through glass and graphics must be **forward-predicted** to `t_display`), FPV is **video see-through**—the pilot views a camera frame captured in the past at `t_exp`.
> If the video takes 26 ms to reach the goggles, rendering virtual gates using a forward-predicted pose at `t_exp + 26 ms` causes the gates to **lead the video by 26 ms** and swim violently!
> - **Rule 1:** Virtual entities must be rendered at the **exact historical pose of the camera at `t_exp`**.
> - **Rule 2:** Forward pose prediction is **only** required as a fallback if ground-side telemetry arrives *later* than the video frame it describes (an anti-pattern we can eliminate via in-band pose stamping), or for goggle head-tracking reprojection.

### The Fisheye Pixel-Slip Equations
For an equidistant (Kannala-Brandt) fisheye lens ($r = f_{\text{eq}}\,\theta$, where $f_{\text{eq}} = \frac{W/2}{\theta_{\max}}$), an uncompensated timing offset $\Delta t$ between frame exposure midpoint $t_{\text{exp}}$ and sampled attitude $t_{\text{imu}}$ produces two distinct screen-space registration errors depending on rotation axis:

1. **Pitch / Yaw Rates Perpendicular to Optical Axis ($\boldsymbol{\omega}_{\perp} = [\omega_x, \omega_y]^\top$):**
$$\Delta p_{\perp} \approx f_{\text{eq}} \cdot \|\boldsymbol{\omega}_{\perp}\| \cdot \Delta t$$
2. **Roll Rate About Optical Axis ($\omega_z$, at pixel radius $r_{\text{px}}$ from principal point):**
$$\Delta p_{\text{roll}}(r_{\text{px}}) \approx r_{\text{px}} \cdot |\omega_z| \cdot \Delta t$$

At `1920×1080` width and 120° HFOV ($f_{\text{eq}} = \frac{960}{\pi/3} \approx 916.7\text{ px/rad} = 16.0\text{ px/deg}$; contrast rectilinear pinhole $f_{\text{rect}} \approx 554\text{ px}$ which underestimates center scale):
- A pitch/yaw snap maneuver of **5 rad/s (~286.5°/s)** with **15 ms** of unsynchronized telemetry produces **~68.8 pixels** of full-frame gate whiplash (`~4.8 px/ms` at 300°/s).
- A **5 rad/s** snap roll about the optical axis ($\omega_z$) with **15 ms** timing error has `0 px` slip at the crosshair center but **~82.5 pixels** of tangential tear near the frame corners ($r_{\text{px}} \approx 1100\text{ px}$).

### Locked v1 Baseline & Post-MVP Evolution Targets

| Scope Dimension | Locked v1 Baseline (Closed Decisions) | Post-MVP Modular Expansion Targets |
| :--- | :--- | :--- |
| **Compositing Topology** | **Option B: In-Band Pose-Stamped Ground Compositing** (`t_exp_mid_us` pose packed into H.265 SEI / RTP header) | **Option A: Onboard Compositing** (same AR engine running on airborne SoC before VTX encode) |
| **Occlusion Strategy** | **Tier 1: Pre-Scanned Z-Buffer Mesh** (4-face `2×2` tilted-frustum `VK_KHR_multiview` pyramid + ray-LUT warp) | **Tier 2: Live Onboard Depth Map** (hardware stereo disparity / hybrid Euclidean ray-depth merge) |
| **Operating Environment** | **Outdoor Open / Semi-Structured Terrain** (Single-Antenna RTK `WTRTK-M20` (`ByNav M20`) / `ZED-F9P` / `UM980` + IMU/VIO + Ground-Surveyed True-ENU Vertical AprilTag Board) | **Indoor / GPS-Denied Unmapped Spaces** (Stereo VIO + local SLAM loop closure, no RTK required) |
| **Target Airframe** | **Agile / Racing 5" Quad** (soft constraint: ~35–85 g air payload budget, 300°–600°/s rates) | Sub-250 g cinewhoops or larger 7"–10" indoor/outdoor utility platforms (optional dual-antenna `UM982` at `≥ 1 m` baseline) |
| **Camera & Display** | **Fixed Rigid FPV Camera → Ground Window / Direct `DRM/KMS` Async-Flip `90/120 Hz` Goggles** | **2/3-Axis Gimballed Camera → Motion-Tracked VR Headset** (head-slew uplink + client-side TimeWarp) |
| **Core Language & Graphics** | **C++20** (`CMake`, `Eigen`/`Sophus`, raw `Vulkan` + `VK_KHR_multiview`, `NVDEC` CUDA-Vulkan FD / `Vulkan Video` `NV12` on x86 & `DMA-BUF` on `aarch64`, `DRM/KMS`; Python 3.12 offline) | Direct zero-FFI compilation to `aarch64` embedded Linux air/ground SoCs (RK3588 / Jetson Orin) |
| **Dev OS & SITL Stack** | **Native Ubuntu 24.04 LTS (`noble`)** + **NVIDIA Isaac Sim + Pegasus Simulator + PX4 SITL + ROS 2 Jazzy** (`UDPv4` DDS boundary + `< 2 s` Offline Clip Replay Runner) | Hardware-in-the-Loop (HITL) + benchtop `WFB-ng` RF testing directly on the same Ubuntu 24.04 workstation |

> [!NOTE]
> **5" Air-Unit Payload Sub-Tiers & Milestone 4 Canopy Benchmark Decision:**
> Because 5" agility is a soft constraint—and True-ENU pad heading is locked optically via the ground-surveyed vertical AprilTag board rather than carrying a second GNSS antenna—Milestone 4 (`ar_fpv_tier_b1_b2_benchmark`) evaluated both air-side localization weights across a `2.0 s` (`22 m` @ `11 m/s`, `410°/s` peak acro snap-roll) tree-canopy corridor:
> - **Tier B1 (~35–45 g / ~4.5 W Ultra-Light — Open-Sky Only):** OpenIPC/Radxa Zero 3W + Global-Shutter Cam + Rigid `ICM-42688-P` Camera-SPI IMU + Single-Antenna RTK (`ZED-F9P` / `UM980`) fused with `EKF2`. Holds `1.32 cm` RMSE (`0.85 px` @ 720p) in open-sky `RTK Fixed`, but violates the `3.0 cm` budget within `0.30 s` under tree-canopy NLOS multipath (`11.97 cm` RMSE, `8.76 px` slip) and within `0.46 s` during complete canopy GNSS dropout (`22.20 cm` RMSE, `49.00 cm` max, `18.30 px` slip).
> - **Tier B2 (~85 g / ~8.9–9.5 W Canopy-Resilient — Locked Primary Phase 3 BOM):** **Orange Pi CM5 (`RK3588S`, 8 GB / 32 GB eMMC on custom `opi_cm5_minimal_carrier`)** + Synchronized Global-Shutter Fisheye (`Arducam B0429` `AR0234CS`, single-cam baseline `~85.7 g` with 2nd `CSI1` port `J_CAM2` ready for `11 cm` stereo `OpenVINS` VIO) + Rigid `ICM-42688-P` Camera-SPI IMU + Single-Antenna RTK (**`WitMotion WTRTK-M20` `ByNav M20` `10 Hz` `L1/L2/L5`** / `UM980`). Holds **`1.91 cm` RMSE (`1.22 px`)** in open sky, **`2.95 cm` RMSE (`2.32 px`)** under `80%` NLOS tree-canopy multipath via Mahalanobis $\chi^2$ rejection, and **`2.36 cm` RMSE (`1.63 px` @ 720p / `2.45 px` @ 1080p)** across a complete `2.0 s` (`22 m`) zero-satellite canopy blackout while carrying directly into post-MVP indoor flight.

---

## 2. Prior Art Landscape: What Exists Today?

### Open-Source Building Blocks (What We Can Build From)

| Layer | Project / Repo | What It Gives Us | Limitations / Gaps to Fill |
| :--- | :--- | :--- | :--- |
| **RF Video + Data Transport** | **WFB-ng** (`svpcom/wfb-ng`) | Raw Wi-Fi monitor-mode packet injection + FEC (RTL8812AU/EU). Bypasses Wi-Fi MAC retransmits; multiplexes video + custom UDP/MAVLink with < 5 ms RF latency. | Requires careful antenna diversity and RF channel selection. |
| **Ultra-Light Digital Air/Ground Video** | **OpenIPC** + **PixelPilot** (`OpenIPC/firmware`) | Open Linux firmware on 15 g camera SoCs (SigmaStar SSC338Q) achieving **22–32 ms** glass-to-glass at 720p120/1080p60; DRM/KMS direct ground rendering on Rockchip RK3588. | Currently uses 2D `msposd` overlays; needs a custom 3D OpenGL ES / Vulkan render pass + FSYNC hook. |
| **Open AR8030 VTX/VRX & In-Goggle AR Gates** | **fpvOS** + **Kestrel** (`gehee/fpvOS`, `kestrel-gnd#38`, `kestrel-air#6`; cf. `hambats/g3ar`) | Open Linux/`Open8030` stack on `AR8030`/`AR9311`/`RK3568` gear hitting **24.6–27.5 ms** glass-to-glass (`864p120`) via H.265 CTU intra-refresh, per-slice `RKMPP`/`Wave5` decode, and sensor-to-display `Refresh Sync`; AR prototype packs `1 kHz` camera-head IMU (`ICM-40609-D`) + timestamped FC MSP into H.265 SEI for virtual race gates. | **Zero real-world occlusion** (2D CPU fisheye projection + painter's sort on a separate RGBA DRM overlay plane, no Z-buffer or scene mesh); **rolling-shutter sensors only** (`CV2004`, `OS02K10`, `SC231AI`, `NT99235`, `OS04J10`, `PS5280`) on `64–148 MiB` VTX SoCs with closed `Hi3516CV610` ISP blobs / fixed-width `AR9311` VIF tables; `10 Hz` M10 GPS + baro yields **0.8–1.0 m** horizontal and **1.2–1.4 m** vertical drift (`~50 px` offset). |
| **Turnkey Digital FPV Suite** | **OpenHD** (`OpenHD/OpenHD`, `QOpenHD`) | Full air/ground management + MAVLink HUD on top of WFB-ng. | Qt/QML OSD pipeline adds slightly more latency/overhead than bare-metal DRM/Vulkan compositing. |
| **Legacy Goggle Hacks** | **WTFOS / `msp-osd`** (`fpv-wtf`) | Custom OSD daemon injected into rooted DJI Goggles V1/V2. | Locked out on modern DJI O3/O4 hardware; limited to 2D canvas bandwidth over UART MSP. |
| **Visual-Inertial Odometry (VIO)** | **OpenVINS** (`rpng/open_vins`), **Basalt**, **VINS-Fusion** | High-rate (200–500 Hz) IMU-propagated 6-DoF local pose; OpenVINS continuously estimates online camera-IMU extrinsics and time offset `t_d`. | Monocular/stereo VIO drifts slowly (0.5–1.5% of distance) unless anchored by RTK-GNSS or fiducials. |
| **Flight Stack Sensor Fusion** | **PX4 (`EKF2`)** / **ArduPilot (`EKF3`)** | Native fusion of 400–1000 Hz IMU, RTK-GNSS, dual-antenna GNSS yaw, and External Vision (`ODOMETRY`). | Needs tight hardware `TIMESYNC` and dedicated fast UART/DDS link to companion compute. |
| **Camera-IMU Calibration** | **Kalibr** (`ethz-asl/kalibr`) | Gold-standard joint calibration of fisheye intrinsics, camera-IMU extrinsics (`T_cam_imu`), and temporal offset to < 0.2 ms. | Offline calibration tool; requires rigid mechanical mounting between camera and IMU so calibration holds across crashes. |
| **Academic & Maker MR-FPV** | **UZH RPG `Flightmare`**; Crazyflie + Lighthouse + Unity MR | Proved real quadrotors racing through synthetic 3D gates using external mocap/VIO + game engine compositing. | Maker prototypes use USB HDMI/analog capture cards adding 45–70 ms latency—unusable for fast outdoor FPV. |

> [!NOTE]
> **Empirical Lessons from `fpvOS` / `kestrel-gnd#38` (`ar-racing-prototype`):**
> `fpvOS` independently validates our low-latency H.265 intra-refresh plumbing (`24.6–27.5 ms` at `864p120`), camera-head `1 kHz` SPI IMU placement (Ascent Lite `ICM-40609-D`), and in-band H.265 SEI transport, while exposing four hard limits of repurposing commercial digital VTXs for world-locked AR:
> 1. **No Real-World Occlusion:** `ar/scene.cpp` projects floating gate rings on the CPU (`r = f * theta`) into a flat 2D GLES triangle list (`Mesh2D`, no `GL_DEPTH_TEST` or terrain mesh) sorted back-to-front on a DRM overlay plane—gates behind trees/buildings draw directly on top of foreground obstacles. (`ArVision` Lucas-Kanade optical flow on `480 px` luma frames estimates only the unit 3D travel vector for compass-free North alignment, not depth.)
> 2. **Separate DRM Plane-Flip Skew:** Compositing AR on an asynchronous DRM OSD plane rather than in a single GPU pass with the decoded video frame introduced **10–20 ms (`~50 px` @ `600°/s`)** of inter-plane shake, forcing an empirical `HudLead` forward-lead estimator.
> 3. **Non-RTK Localization Ceiling:** Against an SfM field reference, `10 Hz` M10 GPS (`80 ms` lag) + FC baro + `1 kHz` camera gyro achieved **`0.8–1.0 m` horizontal error, `1.2–1.4 m` height error, and `~50 px` median offset (`4–13 px` wobble)**—confirming that centimeter-level RTK/VIO (`≤ 3 cm`) is a prerequisite before `> 0.95 IoU` obstacle occlusion is even meaningful.
> 4. **Rolling-Shutter VTX Lock-In:** Every supported VTX sensor (`CV2004`, `OS02K10`, `PS5280`, `SC231AI`, `NT99235`, `OS04J10`) is rolling-shutter (`~6.5–16 ms` top-to-bottom skew = `~50+ px` shear at `400°/s`), locked behind proprietary `Hi3516CV610` `libsns_*.so` ISP blobs or fixed-`1920`-px `AR9311` VIF tables with no `FSYNC` trigger—reinforcing our open **`AR0234CS` Global-Shutter + `RK3588S` CM5 + `WFB-ng`** air architecture.

### Closed-Source Systems (Lessons from Successes & Mistakes)

1. **Edgybees (Argus / FirstResponse)** — *ISR Live Video Georegistration*
   - **Success:** Solved telemetry drift and altitude datum mismatch on off-the-shelf drones by visually matching live video frames against satellite orthoimagery and Digital Elevation Models (DEMs).
   - **Lesson / Why Not Copy Directly:** Built for high-altitude observation (150–500+ ms pipeline latency). Satellite feature matching fails at low FPV altitudes (< 15 m AGL), during high roll rates, and over uniform grass/concrete.
2. **Red 6 (ATARS)** — *Airborne Tactical AR for Military Fast Jets*
   - **Success:** Mastered outdoor sunlight readability (high-contrast emissive vector/outline shaders rather than washed-out PBR textures) and tight inertial-optical tracking under high G-loads.
   - **Lesson:** Optical see-through helmets struggle constantly against pose-prediction overshoot; our video-see-through architecture avoids forward prediction completely if we lock pose to `t_exp`.
3. **Broadcast Drone Racing AR (DRL / DCL Live TV Graphics)**
   - **Trap to Avoid:** Broadcast AR looks locked to the millimeter because the production truck **buffers the live video feed by 100–300 ms** so smoothed RTK/tracker poses can catch up. Pilots cannot fly through a buffered feed.
4. **DJI Goggles 2/3 (AR Home Point & RTH Path) & Anarky Labs (AirHUD)**
   - **Mistake to Learn From:** DJI's in-goggle AR Home Point visibly bobs vertically by 1–3 m and renders *on top* of closer trees/buildings. **Why:** Reliance on barometric altitude + standard non-RTK GNSS and zero occlusion handling destroys human depth perception (a distant marker drawn over a nearby tree looks miniature and right in front of the lens).

---

## 3. Critical Decision 1: Onboard vs. Ground-Side Compositing

There are **three** distinct architectures—naive ground compositing fails the latency budget, leaving two strong contenders depending on drone weight class and occlusion method.

```mermaid
flowchart LR
    subgraph ArchA["Option A: Full Onboard Compositing"]
        CamA["Global Shutter Cam"] -->|"CSI + FSYNC"| SoCA["Air Companion GPU (Orin Nano)"]
        IMUA["Camera-Mounted IMU + RTK"] -->|"SPI + UART"| SoCA
        SoCA -->|"3D AR + Depth Z-Cull + NVENC"| VTXA["WFB-ng / Digital VTX"]
        VTXA -->|"RF Video"| GoggleA["VRX + FPV Goggles"]
    end
```

```mermaid
flowchart LR
    subgraph ArchB["Option B: In-Band Pose-Stamped Ground Compositing"]
        CamB["Global Shutter Cam"] -->|"CSI + FSYNC"| AirSoC["Light Air SoC (OpenIPC / CM5)"]
        IMUB["IMU + VIO/RTK Pose"] -->|"Pose at t_exp"| AirSoC
        AirSoC -->|"H.265 + SEI Pose Metadata (WFB-ng)"| GroundGPU["Ground GPU (RK3588 / Laptop)"]
        GroundGPU -->|"Decode + Z-Mesh + 3D AR (DRM/Vulkan)"| GoggleB["HDMI / DisplayPort Goggles"]
    end
```

### Architectural Trade-Off Matrix

| Criterion | Option A: Onboard Compositing | Option B: In-Band Stamped Ground Compositing | Naive Ground (Separate VTX + HDMI Capture + Radio) |
| :--- | :--- | :--- | :--- |
| **Est. Glass-to-Glass Latency** | **24–30 ms** | **23–29 ms** (direct Wi-Fi NIC decode, no capture card!) | 55–95 ms (**Fails `< 30 ms` budget**) |
| **Pose-to-Frame Sync** | Exact (`t_exp` lookup in RAM) | Exact (`t_exp` pose packed inside H.265 SEI / RTP header) | Poor (independent RF jitter; requires pose prediction) |
| **Airborne SWaP & Crash Risk** | Heavy (100–180 g, 15–25 W, costly Orin on airframe) | Light (**35–85 g total**: 20–35 g video unit + 15–50 g RTK/IMU or VIO, 4–8 W) | Ultra-light (15–30 g, video only) |
| **AR Graphic Sharpness** | Degraded by H.264/H.265 macroblocking during fast motion | **Razor-sharp native uncompressed** overlay at goggle resolution | Razor-sharp native overlay |
| **Real-Time Onboard Stereo Depth Occlusion** | **Native** (zero RF bandwidth needed for depth map) | Hard (cannot stream full 60fps depth maps over low-latency RF) | Impossible without separate link |
| **Pre-Scanned Mesh Occlusion** | Supported (limited by edge GPU) | **Ideal** (Ground RTX GPU can render massive meshes + rich shaders) | Supported |
| **Clean Feed + Multi-View Toggle** | Harder (baked into transmitted stream) | **Native** (toggle AR layers live on ground, record clean + AR feeds) | Native |

> [!TIP]
> **Recommended Split by Use Case:**
> - Choose **Option B (In-Band Pose-Stamped Ground Compositing over WFB-ng)** if you want **agile, lightweight 3.5"–5" FPV drones** flying in known/pre-scanned arenas or fields. Packing the 6-DoF pose into the video frame's H.265 SEI NAL unit (or RTP extension header) gives you zero-prediction sync, crisp uncompressed graphics, and disposable air hardware.
> - Choose **Option A (Onboard Compositing on Jetson Orin NX/Nano)** if the drone **must fly into unmapped environments** requiring on-the-fly stereo/LiDAR occlusion and onboard VIO, and a **7"–10" or cinewhoop-class frame** (> 600 g AUW) is acceptable.

### Stage-by-Stage Glass-to-Glass Latency Budget (Option B @ `720p120` / `1080p90–120`)

| Pipeline Stage | Budget (ms) | Mandatory Low-Latency Configuration |
| :--- | :--- | :--- |
| **1. Exposure Midpoint (`t_mid`) → Exposure End** | **0.5 – 1.5 ms** | Outdoor daylight shutter (`1–3 ms` exposure window; `t_mid = t_trig + 0.5 * t_exp_dur`). |
| **2. Global-Shutter MIPI CSI Readout** | **6.5 – 8.3 ms** | `120 Hz` sensor active line readout (`AR0234` / `OV9782`); slice-ready DMA trigger where supported. |
| **3. `PoseRingBuffer(t_mid)` + H.265 + SEI Encode** | **2.5 – 4.0 ms** | **Zero B-frames**, single-frame VBV, **periodic GDR/slice intra-refresh** (no large IDR frame spikes), multi-slice encode. |
| **4. `WFB-ng` Monitor Injection + FEC + RF Airtime** | **3.0 – 5.0 ms** | Raw 802.11 injection (`RTL8812AU/EU`), short FEC block size (`k=8, n=12`), MCS tuned for `< 5 ms` block completion. |
| **5. Pre-Decode Annex-B SEI Demux + H.265 Decode** | **1.5 – 3.0 ms** | `< 5 µs` `au_seq`-keyed Annex-B `PREFIX_SEI_NUT` extraction prior to zero-copy `NVDEC` CUDA-Vulkan FD / `VK_KHR_video_decode_h265` (`NV12` `VkSamplerYcbcrConversion` on x86) or `MPP` `DMA-BUF` (`aarch64`). |
| **6. Vulkan 4-Face Pyramid Z-Mesh + 3D AR + Ray-LUT** | **0.5 – 1.0 ms** | Single-pass 4-face `2×2` tilted-frustum `VK_KHR_multiview` depth + AR draw (`< 0.4 ms`) + `< 0.15 ms` Euclidean-depth Kannala-Brandt LUT composite. |
| **7. Direct `DRM/KMS` Async Flip + `90/120 Hz` Scanout** | **4.2 – 8.3 ms** | `DRM_MODE_PAGE_FLIP_ASYNC` immediate flip (eliminating `0–8.3 ms` async clock beat-frequency wait) into **zero-frame-buffer direct-scanout `90/120 Hz` OLED goggles** (avoiding `15–35 ms` goggle `HDMI-In` scaler ICs). |
| **Total End-to-End (`t_mid` → Photon)** | **18.7 – 31.1 ms** | **Typical mean: `~24–27 ms`** (`< 25 ms` with slice-pipelined encode/RF). |

> [!WARNING]
> **Why `1080p60` Cannot Meet `< 30 ms` Full-Frame:** At `60 Hz`, sensor readout (`16.7 ms`) plus `60 Hz` HDMI display scanout (`8.3–16.7 ms`) consumes **25.0–33.4 ms** *before* encoding, RF transport, decoding, or rendering. Keep `1080p60` strictly for non-flight bench debugging; operational flight targets **`720p120` or `1080p90/120`**.

---

## 4. Critical Decision 2: Occlusion Strategy

Without occlusion, any virtual object behind a physical obstacle appears pasted *in front* of it, breaking spatial judgment.

### Comparing the Three Technical Tiers

1. **Tier 1: Pre-Scanned "Phantom Depth-Only" Mesh (Static Environments — Locked v1)**
   - **Mechanism:** Perform a 3-minute pre-flight mapping pass (SfM photogrammetry via OpenDroneMap/COLMAP, phone LiDAR for small zones, or airborne LiDAR) aligned to the local RTK base ENU origin. Apply **error-bounded adaptive decimation** to a 50k–250k triangle `.glb`/`.ply` mesh (`≤ 3 cm` geometric Hausdorff tolerance preserved on vertical obstacles/tree trunks, plus a **`~1 m` exclusion mask** around the launch mat/calibration board so decimated ground triangles never self-occlude pad diagnostics).
   - **Rendering (`Option 1A` — 4-Face `2×2` Tilted-Frustum `VK_KHR_multiview` Pyramid + Ray-LUT Warp):** Rather than distorting coarse terrain vertices directly in a vertex shader (where linear 2D GPU triangle edges cut straight chords across curved 130° fisheye lines, causing 10–40+ px occlusion errors on large decimated triangles and breaking hardware `Hi-Z`) or using 3 axis-aligned 90° faces (which clip top/bottom rays at `≥ 135°` HFOV or `4:3` aspect ratios), `StaticMeshOcclusionProvider` rasterizes the terrain mesh depth-only (`colorWriteMask = 0`) into a **4-face `2×2` tilted-frustum `VK_KHR_multiview` offscreen FBO** (`VK_IMAGE_VIEW_TYPE_2D_ARRAY`, `~92°–94°` FOV per face providing a `1°–2°` seam guard-band so 2D bilinear taps never clamp at face borders; `VK_FORMAT_D32_SFLOAT`, standard projective `1/z` + Early-Z). Virtual 3D entities draw into the same multiview FBO with `VK_COMPARE_OP_LESS`, and a `< 0.15 ms` fullscreen composite pass samples the multiview RGBA+Depth buffers via a precomputed 2D **Kannala-Brandt ray-direction LUT** over the raw video `VkImage`.
   - **Cost:** **< 0.4–0.55 ms** total GPU time on RTX 4070 (`< 1.2 ms` on embedded GPUs). Works out to infinite range (hills, buildings, tree lines at 200 m) with sub-pixel curve fidelity on arbitrarily large triangles.
   - **Euclidean Depth Linearization & Edge Polish:** Because each tilted pyramid face stores planar projective depth $1/z_{\text{face},k}$ along its own local optical axis, the fullscreen ray-LUT shader linearizes sampled `D32_SFLOAT` values into **Euclidean ray distance $r = \|\mathbf{p}_{\text{cam}}\|$** before applying a **2–4 px depth-discontinuity alpha feather** (and before post-MVP `min(r_multiview_ray, r_live_stereo_uv)` merging) so seams are metric-continuous and ±3 cm pose noise near tree trunks looks natural rather than jagged.

2. **Tier 2: Onboard Active/Passive Global-Shutter Stereo Depth (Dynamic Obstacles < 25 m)**
   - **Mechanism:** Synchronized global-shutter stereo pair (e.g., dual OV9282 / OAK-D / Jetson VPI Stereo SGM / OFA hardware accelerator) computes a dense disparity map per frame.
   - **Cost & Physics Limit:** **3–6 ms** on hardware accelerators. Because stereo depth error grows quadratically with distance ($\sigma_z = \frac{z^2}{f \cdot b}\sigma_d$), a 10 cm baseline provides crisp occlusion up to **15–25 m**, beyond which depth noise degrades. Requires Option A (Onboard Compositing).

3. **Tier 3: Real-Time Monocular Metric Depth ML (e.g., `Depth Anything V2 Small` TensorRT FP16)**
   - **Reality Check:** Runs at **12–25 ms** on Jetson Orin. Running synchronously blows the 30 ms glass-to-glass budget; running asynchronously (1–2 frames behind with 3D depth-warping to `t_exp`) introduces disocclusion halos during fast rolls, plus temporal scale breathing unless continuously regressed against sparse VIO/LiDAR metric landmarks.
   - **Verdict:** Defer to Phase 3 R&D; do not put in the critical path for MVP.

**Recommended Strategy:** Start with **Tier 1 (Pre-Scanned Z-Buffer Mesh)** in SITL and Phase 1 hardware—it adds < 0.5 ms latency, works with lightweight Option B ground compositing, and simultaneously solves terrain elevation mapping. Layer Tier 2 stereo depth later only if unmapped proximity flight is required.

---

## 5. Core Subsystems: Sync, Pose, Datum & Optical Calibration

### A. Hardware Frame Locking & Shutter Choice
- **Use a Color Global-Shutter Sensor** (e.g., `AR0234` 1080p120 or `OV9782` 720p120): Eliminates rolling-shutter intra-frame skew ("jello"). *If forced to use a rolling-shutter sensor* (e.g., IMX477/IMX219 with ~12 ms readout from top to bottom row), a standard perspective projection matrix will shear during fast rolls—you must subdivide the AR render grid vertically and interpolate camera pose `T(t_row)` per scanline band in the vertex shader.
- **Microsecond Trigger Architecture:**

```mermaid
sequenceDiagram
    participant MCU as Sync MCU / FC Timer
    participant IMU as Rigid Camera IMU (1000 Hz)
    participant Cam as Global Shutter Sensor
    participant Pose as Pose Ring Buffer
    participant Comp as AR Compositor

    IMU->>Pose: Continuous (t_us, gyro, accel) -> EKF/VIO state
    MCU->>Cam: Hardware FSYNC Pulse (Frame #N, t_trig)
    Note over Cam: Exposure window [t_trig, t_trig + t_exp_dur]
    MCU->>Pose: Record Frame #N midpoint t_mid = t_trig + 0.5 * t_exp_dur
    Cam->>Comp: MIPI CSI Frame #N DMA Complete
    Comp->>Pose: Cubic SE(3) spline lookup at exact t_mid
    Pose-->>Comp: Exact 6-DoF Pose T_world_cam(t_mid)
```

- **Causal `SE(3)` B-Spline Knot Availability (`Option 5B` Core + `Option 5A` Wrapper):**
  - Evaluating a uniform cubic $C^2$ `Sophus::SE3d` B-spline at $t_{\text{mid}}$ requires at least one control knot *after* $t_{\text{mid}}$ ($t_{i+1} > t_{\text{mid}}$). While MIPI CSI readout finishes `~6–8 ms` after $t_{\text{mid}}$, fused `PX4 EKF2` (UART/DDS) or `OpenVINS` (vision feature tracking) updates can lag by `8–25 ms`.
  - **Milestone 1 Core (`PoseRingBuffer` — Option 5B):** Accepts fused 6-DoF `(t_us, T_world_cam, ω, v)` states; evaluates the exact cubic `SE(3)` B-spline whenever `t_latest >= t_mid + dt_knot`, and falls back without blocking `NVENC` to short-horizon (`≤ 15 ms`) constant-twist extrapolation $T_{\text{latest}} \cdot \exp(\hat{\boldsymbol{\xi}}\,\Delta t)$ if transport lags.
  - **Milestone 3 SITL & Hardware Decorator (`ImuPropagatedPoseProvider` — Option 5A with Camera-IMU Bias Isolation):** Wraps delayed `EKF2`/`OpenVINS` states with a ~100 ms ring of direct **1 kHz camera-SPI IMU (`ICM-42688-P`)** samples, forward-integrating true measured gyro/accel samples up through `t_now > t_exp_mid_us` (~25 µs CPU) so `PoseRingBuffer` always has exact measured spline knots across `t_exp_mid_us` with zero encoder wait. **Crucial bias-isolation rule:** Never apply the flight controller's soft-mounted IMU biases `(b_g_fc, b_a_fc)` to the camera-housing `ICM-42688-P`; either drive `OpenVINS`/`EKF2` directly from the camera `ICM-42688-P` as primary IMU, or lock stationary turn-on `b_g_cam` during the 3-second Pad Ritual and track slow residual $\Delta \mathbf{b}_g$ via a lightweight observer against delayed EKF attitudes.

### B. Drift-Free 6-DoF Pose Estimation
- **Why Standard FPV FC Telemetry Fails:** Standard GPS wanders 1.5–4 m, barometers drift 1–3 m from propwash and temperature, and **magnetometers twist 5°–15° under high-current throttle punches** due to 60–120 A DC magnetic fields around the battery leads.
- **Winning Sensor Architecture:**
  - **Outdoor:** **Tightly Coupled VIO/IMU + Single-Antenna RTK-GNSS** (e.g., u-blox `ZED-F9P` or Unicore `UM980`; dual-antenna `UM982` reserved for large `≥ 1 m` airframes). Ground-surveyed vertical AprilTag `solvePnP` locks True-ENU heading on the pad without a magnetometer or short dual-antenna baseline; IMU/VIO pre-integration + `EKF2` horizontal velocity-course alignment maintains zero-lag angular tracking in flight, while RTK pins global position to ≤ 2 cm.
  - **Indoor / GPS-Denied:** **Stereo/Mono VIO (OpenVINS/Basalt) + Fiducial Loop Closure** (periodic `AprilTag` landmarks along the floor/gates reset VIO drift to zero every lap) or SteamVR Lighthouse / UWB.

### C. Solving Altitude Datum Mismatch ("Pad Origin Ritual")
> [!WARNING]
> Never mix WGS84 Ellipsoidal Height (raw GNSS), EGM96 Orthometric MSL Height (maps/DEMs), and Barometric Relative Altitude—geoid undulation offsets alone reach 30+ m, and baro thermal drift will bury virtual gates underground mid-flight.

- **Solution — Local ENU Arena Frame + Ground-Surveyed True-ENU Vertical AprilTag Board:**
  1. Express all virtual entities and pre-scanned `.glb` occlusion meshes in a local Geographic **East-North-Up (ENU)** Cartesian frame centered at `(0, 0, 0)` on a physical **Takeoff Launch Mat**.
  2. **Vertical Calibration Board (Solves +25°–45° FPV Uptilt):** Because an agile 5" quad sits with its fixed FPV camera pitched **+25° to +45° upward** (looking above a flat floor mat), a **vertical AprilTag calibration board** stands at a known rigid offset in front of the launch mat. During the 3-second pre-arm check on the pad, `solvePnP` locks exact camera height above the ground plane, local `(0, 0, 0)` translation, and pitch/roll to `< 1 cm` and `< 0.15°`.
  3. **Ground-Surveyed Board Azimuth (Replaces Short Airborne Dual-Antenna Baseline):** On a 5" quad (`15–20 cm` max antenna separation), a dual-antenna `UM982` suffers `1.0°–1.5°` pad heading noise ($\sigma_\psi \propto 1/L$), which would rotate a 200 m terrain mesh by **~1.05 m (~19 px)** at 50 m. Instead, during pad placement we reference the **vertical AprilTag board's normal vector in True Geographic `ENU`** relative to the portable RTK Base across a `1.5–2.0 m` ground baseline (e.g., two 10-second RTK rover touches on the pad rig, giving **`< 0.1°`** True-North azimuth). `solvePnP` against the board then locks $R_{\text{ENU}\leftarrow\text{cam}}$ directly to **`< 0.15°`** on the pad while saving ~20 g and eliminating a second fragile antenna on the 5" airframe.
  4. Barometer weight in the EKF vertical channel is turned down/disabled whenever RTK Fixed + IMU/VIO are healthy. Ground level and True ENU heading are physically locked for the entire session.

### D. Optical Modeling & Rigid Mechanical Mounting
- **Keep Video Raw; 4-Face `2×2` Tilted-Frustum `VK_KHR_multiview` + Kannala-Brandt Ray-LUT Warp (`Option 1A`):** Wide-angle FPV lenses (115°–145° FOV) exhibit strong equidistant fisheye distortion. Undistorting the live 1080p video wastes bandwidth, blurs center pixels, and crops peripheral FOV; conversely, single-pinhole offscreen FBOs stretch edge pixels $5\times\text{–}8\times$ and vertex-only distortion bends coarse mesh edges into straight chords. Instead, keep the raw camera `VkImage` untouched as the background, render 3D virtual entities + Z-mesh into a **4-face `2×2` tilted-frustum `VK_KHR_multiview` FBO** (`~92°–94°` FOV per face with `1°–2°` seam guard-band), and sample it during a `< 0.15 ms` fullscreen composite pass via a precomputed 2D **Kannala-Brandt ray-direction LUT texture** (making 3D shaders 100% lens-model agnostic).
- **Rigid Camera-IMU Co-Mounting:** Put a dedicated low-noise SPI IMU (e.g., `ICM-42688-P` or `BMI088`, ~\$4) **rigidly bolted to the camera sensor housing**, rather than relying solely on the flight controller's soft-mounted IMU. Separate silicone gummies between FC and camera flex by 1°–3° under 5G turns and propwash, invalidating static `Kalibr` extrinsics ($T_{\text{cam}}^{\text{imu}}$).
- **GNSS Lever-Arm Compensation:** Measure the exact 3D vector $\mathbf{p}_{\text{gnss}}^{\text{imu}}$ from IMU to RTK antenna phase center so EKF2/VIO removes $\boldsymbol{\omega} \times \mathbf{p}_{\text{gnss}}^{\text{imu}}$ velocity coupling during fast rolls/yaws.

---

## 6. SITL Simulation Setup (Closed Native Ubuntu 24.04 Architecture)

### Target Development Workstation Profile
- **CPU / RAM:** Intel Core i7-13700KF (24 threads), 48–64 GB RAM
- **GPU:** NVIDIA GeForce RTX 4070 / 4070 SUPER (12 GB VRAM; ~10.2–11.3 GB usable on bare-metal Linux)
- **OS & Core Stack (Closed):** **Native Ubuntu 24.04 LTS (`noble`)** running **NVIDIA Isaac Sim + Pegasus Simulator + PX4 SITL + ROS 2 Jazzy** (Isaac Sim communicates with C++20 / ROS 2 Jazzy nodes strictly across process boundaries over DDS `rmw_fastrtps_cpp`/`rmw_cyclonedds_cpp` so Ubuntu 24.04 system Python 3.12 never collides with Isaac Sim's embedded Python runtime)
- **Hardware Transition Bonus:** Running bare-metal Ubuntu 24.04 allows this exact workstation to double as the Phase 2 hardware Ground Station (`RTL8812AU/EU` USB Wi-Fi monitor-mode `WFB-ng` packet injection + zero-copy `Vulkan Video` (`VK_KHR_video_decode_h265`) / CUDA-Vulkan external FD → `Vulkan` → direct `DRM/KMS` HDMI lease scanout to FPV goggles + USB HID ExpressLRS radio).

> [!TIP]
> **RTX 4070 / 4070 SUPER (12 GB VRAM) Guardrails & Isaac/ROS 2 Jazzy Integration Rules:**
> 1. **VRAM Budget:** Configure Isaac Sim in **`RTX - Real-Time`** mode (avoid 4K `Path-Traced` mode) and render the simulated FPV sensor at realistic FPV flight targets (`1280x720 @ 120 FPS` or `1920x1080 @ 90/120 FPS`). This holds Isaac Sim around ~6–8 GB VRAM, leaving ~3.5 GB headroom for hardware `NVENC` / `NVDEC` and the C++20 Vulkan Multiview AR Compositor.
> 2. **2-Second Inner Dev Loop:** Pair Isaac Sim with an **Offline Clip Replay Runner** (recorded 10-second self-contained `.h265`+SEI / `.mcap` test clips + exported `.glb` terrain + ground-truth poses) so routine C++20 shader, ray-LUT warp, and SEI codec tests run in **< 2 seconds** without waiting on Omniverse cold-boots.
> 3. **Omniverse `ftheta` ↔ Kalibr `kb4` Polynomial Mapping:** Kalibr/OpenCV `equidistant` (`kb4`) uses odd powers only ($r(\theta) = f_{\text{eq}}(\theta + k_1\theta^3 + k_2\theta^5 + k_3\theta^7 + k_4\theta^9)$), whereas Omniverse RTX `ftheta` evaluates consecutive powers ($c_0 + c_1\theta + c_2\theta^2 + c_3\theta^3 + c_4\theta^4$). Always zero even-order `ftheta` terms and scale by $f_{\text{eq}}$ when configuring the USD fisheye camera to prevent 15–40 px peripheral warp mismatches.
> 4. **ROS 2 Jazzy ↔ Isaac Sim Fast-DDS Transport Pinning:** Across Ubuntu 24.04 process boundaries, system ROS 2 Jazzy (`Fast-DDS 2.14.x`) and Isaac Sim's internal bridge can fail discovery over Fast-DDS shared memory (`SHM`). Always pin **`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`** (or a shared `rmw_cyclonedds_cpp` XML config) on both processes.

### "No-Cheat" Native Linux SITL Pipeline

```mermaid
flowchart TD
    subgraph Sim["NVIDIA Isaac Sim + Pegasus Simulator (Ubuntu 24.04 Native)"]
        World["3D Outdoor USD Terrain + Trees (No Virtual Gates in Base Render)"]
        GT["True 6-DoF State (1000 Hz)"]
        World --> RawCam["Omniverse ftheta-Mapped Fisheye RGB Cam (Stamped t_exp_mid_us)"]
        World --> PreScan["Adaptive Decimated Terrain Mesh (.glb / .ply)"]
        GT --> NoisySensors["Noise + Lever-Arm + RTK Multipath Injector"]
    end

    subgraph AirStack["Simulated Air Unit (ROS 2 Jazzy UDPv4 DDS / C++20)"]
        NoisySensors -->|"1000 Hz Camera-SPI IMU + 10-20 Hz Single-RTK"| EKF["PX4 SITL EKF2 (+ Optional OpenVINS)"]
        NoisySensors -->|"Direct 1 kHz IMU Tail (Isolated Bias)"| Prop["ImuPropagatedPoseProvider + PoseRingBuffer"]
        EKF --> Prop
        RawCam -->|"Lookup T_world_cam(t_exp_mid_us)"| SeiPack["NVENC H.265 Encoder + PREFIX_SEI_NUT Stamper"]
        Prop --> SeiPack
    end

    subgraph GroundStack["C++20 Ground Compositor (Zero-Copy NV12/RGBA VkImage Interop)"]
        SeiPack -->|"RTP / WFB-ng Link Emulator (netem Jitter + FEC)"| SeiDemux["Pre-Decoder au_seq-Keyed Annex-B SEI Demuxer"]
        SeiDemux -->|"Annex-B H.265 + au_seq"| Decoder["NVDEC CUDA-Vulkan FD / Vulkan Video Zero-Copy Decode"]
        SeiDemux -->|"FramePoseHeader (au_seq Map)"| Engine["C++20 Vulkan 4-Face Pyramid AR Compositor"]
        Decoder -->|"SyncedFramePacket (GpuImageHandle)"| Engine
        PreScan -->|"StaticMeshOcclusionProvider"| Engine
        Engine --> Display["Windowed Immediate Swapchain (SITL) / Direct DRM/KMS Async Lease (Goggles)"]
    end

    GT -.->|"Hidden Ground-Truth Gate Silhouette"| Grader["Automated Pixel-Slip & Occlusion IoU Grader"]
    Engine -.-> Grader
```

### Four Must-Have SITL Test Harnesses
1. **Synthetic Calibration Perturbation:** Inject a deliberate +1.8° camera pitch offset, 5 cm GNSS lever arm, and +8 ms camera timestamp lag in the Pegasus/USD drone model—verify `Kalibr` + online time-offset estimation recovers them.
2. **Real Codec & RF Link Emulation:** Pipe simulated frames through hardware `NVENC` H.265 encoding + SEI NAL injection + configurable Linux `tc netem` / WFB-ng FEC packet drop/jitter rather than zero-copy ROS shared memory.
3. **Automated Pixel-Slip & Occlusion Grader:** During scripted 400°/s snap-rolls and low passes behind simulated trees, compare the compositor's gate mask against a zero-latency ground-truth pass (targets: **< 3 px RMS registration error**, **> 0.95 occlusion mask IoU**).
4. **Tier B1 vs. Tier B2 Trade-Off Benchmark:** Toggle tree-line RTK multipath/dropouts in Isaac Sim to measure exact pixel drift of pure `Single-RTK + Camera-SPI IMU` (~35–45 g) vs. `OpenVINS + Single-RTK` (~75–85 g).

---

## 7. Modular C++20 Software Architecture & Post-MVP Extension Seams

To ensure **Post-MVP Goal A (Onboard Compositing + Live Depth)** and **Post-MVP Goal B (VR Headset + Motion-Controlled Gimbal)** never force a core rewrite, v1 enforces four strict C++20 interface boundaries:

```mermaid
flowchart LR
    Pose["IPoseProvider (+ ImuPropagatedPoseProvider)"] --> Ring["Sophus SE(3) PoseRingBuffer"]
    Cam["ICameraSource (CSI / Isaac Sim)"] --> Trans["ISyncedVideoTransport"]
    Ring --> Trans
    Trans -->|"SyncedFramePacket (GpuImageHandle)"| Core["ArCompositorEngine (Vulkan Multiview + Ray-LUT)"]
    Occ["IOcclusionProvider"] -->|"Multiview / Sensor D32_SFLOAT Depth"| Core
    Core --> Pres["IDisplayPresenter (Windowed / DRM Lease)"]
    Pres -.->|"UplinkControlChannel (Future Gimbal Setpoints)"| Pose
```

### The Four Core Abstractions & Why They Future-Proof the Stack

#### 1. Kinematic Frame Decoupling & Canonical Coordinate Contract in `FramePoseHeader`
- **Rule:** Never hardcode `T_world_cam = T_world_body * T_static` inside the renderer. The air unit resolves the full kinematic chain at `t_exp`:

$$T_{\text{cam}}^{\text{world}}(t_{\text{exp}}) = T_{\text{body}}^{\text{world}}(t_{\text{exp}}) \cdot T_{\text{gimbal}}^{\text{body}} \cdot T_{\text{cam}}^{\text{gimbal}}(t_{\text{exp}})$$

- **Canonical Coordinate Frame Contract (`Option 6B-1` — Enforced Across Wire & Shaders):**

| Frame | Convention | Axes | Boundary Adapters Required |
| :--- | :--- | :--- | :--- |
| **`world` (Arena Datum)** | **ENU** | `+X` East, `+Y` North, `+Z` Up (`(0,0,0)` at Launch Pad) | PX4 `NED ↔ ENU` (`swap(X,Y)`, `Z = -Z`); native to ROS 2 Jazzy, Isaac World & `.glb` elevation. |
| **`body` (Airframe)** | **FLU** | `+X` Forward, `+Y` Left, `+Z` Up | PX4 `FRD ↔ FLU` (`Y = -Y`, `Z = -Z`); native to ROS 2 `REP-103`. |
| **`cam` (Optical Sensor)** | **RDF** | `+X` Right, `+Y` Down, `+Z` Forward (optical axis) | Native to `Kalibr`/OpenCV & **1:1 with Vulkan Clip Space** (`+X` right, `+Y` down, `Z ∈ [0,1]`). Isaac USD camera (`+X` Right, `+Y` Up, `-Z` Fwd) flips `Y, Z` at sensor bridge. |

- **In-Band Binary SEI Payload (`116 B` raw struct, ~118–126 B in `PREFIX_SEI_NUT`):** Packs `16 B UUID`, `version/flags`, `intrinsics_id`, `frame_id`, **`t_exp_mid_us`** (exposure **midpoint** on the air monotonic FSYNC steady clock—never start-of-exposure), **`T_world_cam`** (`float32` local `ENU` meters **`< 10 km` from Launch Pad — never raw ECEF/UTM `> 10^6 m`** + unit quaternion `RDF → ENU`), **`omega_cam_rdf`** ($\boldsymbol{\omega}_{\text{cam}}$ in **local `cam` (`RDF`)** `rad/s`), **`T_world_body`** (airframe `FLU → ENU` pose), `pos_std_m` / `att_std_rad` uncertainty norms, and `CRC32` (with `0x000003` Annex-B emulation-prevention byte stuffing).
  - *Why carry both `T_world_cam` and `T_world_body`?* World-locked virtual gates use `T_world_cam`. When a future VR pilot turns their head 60° sideways using a gimbal, airframe-relative HUD indicators (velocity vector, prop-clearance chevron) still know where the quadcopter body is pointing via `T_world_body`!
  - *Hardware corollary:* Mounting the dedicated `ICM-42688-P` SPI IMU directly onto the camera housing in v1 carries straight over to v2 (where that IMU rides on the gimbal camera head and measures $T_{\text{cam}}^{\text{world}}$ directly without gimbal backlash error).

#### 2. Transport-Agnostic `SyncedFramePacket`, Platform Zero-Copy & SEI Resilience
- `ArCompositorEngine` accepts a single in-memory GPU struct (`SyncedFramePacket`: abstract Vulkan `GpuImageHandle` (`VkImage` + `NV12` `VkSamplerYcbcrConversion` (`ITU-R BT.709`, explicit full/narrow range) or `RGBA8` `VkImageView`) + unpacked `FramePoseHeader`) with **zero knowledge of radios, codecs, or OS memory handles**:
  - **Platform-Native Zero-Copy Backends:** Prefers **`NVDEC` (`nvcuvid` hardware parser) → CUDA-Vulkan external FD (`VK_KHR_external_memory_fd`)** or FFmpeg/GStreamer-wrapped **`VK_KHR_video_decode_h265`** on x86_64 NVIDIA Linux (sampling 2-plane `NV12` directly via `VkSamplerYcbcrConversion` without an extra blit or hand-rolled H.265 DPB state machine), and **`VK_EXT_external_memory_dma_buf` + `VK_EXT_image_drm_format_modifier`** on `aarch64` SoCs (`RK3588` / Jetson).
  - **Keyed Pre-Decoder Annex-B SEI Extraction (`Option 6A-1`, Immune to Packet-Loss Desync):** Ground `InBandSeiRemoteTransport` scans `PREFIX_SEI_NUT` out of the raw Annex-B byte buffer **before** hardware decode (`< 5 µs`), tags each input Access Unit (`AU`) submitted to the hardware decoder with a monotonic parser timestamp `au_seq`, and looks up `FramePoseHeader` from a bounded `au_seq`-keyed ring map when decoded `VkImage` frames emerge (evicting stale entries `< au_seq` so undecodable dropped P-frames with surviving `PREFIX_SEI_NUT` headers never shift FIFO alignment). Recorded `.h265` clips remain 100% self-contained (with optional RTP extension header duplication over `WFB-ng` in Phase 2 RF).
  - **Degraded-Pose / Corrupt-SEI Display Policy (`Policy β`):** Raw decoded video always presents immediately (pilot safety first). If a frame's SEI is missing/CRC-invalid while video slices survive, `ArCompositorEngine` **coasts world-locked AR pose for at most 2 frames (`≤ 22 ms`)** via right-multiplied local twist $T_{\text{cam}}^{\text{world}}(t + \Delta t) = T_{\text{cam}}^{\text{world}}(t) \cdot \exp([\boldsymbol{\omega}_{\text{cam}}^{\text{RDF}}\,\Delta t]_\times)$, then alpha-fades/suppresses 3D gates and asserts a HUD tracking flag on frame 3+ (or immediately if `pos_std_m` / `att_std_rad` exceeds threshold).
  - **Post-MVP (`ZeroCopyLocalTransport`):** Airborne Jetson/SoC passes raw CSI `DMA-BUF` `VkImage` + local `PoseRingBuffer(t_exp_mid_us)` lookup directly into the **exact same `ArCompositorEngine`** onboard, then hands the composited texture to `NVENC` → VTX.

#### 3. Unified Depth-Buffer `IOcclusionProvider` (Enables Static Mesh → Live Stereo Depth)
- Regardless of how scene geometry is sensed, occlusion populates `VK_FORMAT_D32_SFLOAT` depth attachments before virtual entities composite over the raw camera feed:
  - **v1 (`StaticMeshOcclusionProvider`):** Rasterizes the adaptive-decimated `.glb`/`.ply` terrain/obstacle mesh depth-only (`colorWriteMask = 0`) into the **4-face `2×2` tilted-frustum `VK_KHR_multiview`** `D32_SFLOAT` depth attachment in `< 0.4 ms`.
  - **Post-MVP (`LiveDepthOcclusionProvider` / `HybridOcclusionProvider`):** Supplies live onboard stereo disparity depth in sensor `(u, v)` coordinates and merges linearized **Euclidean ray distances** `min(r_multiview_ray, r_live_stereo_uv)` during the fullscreen ray-LUT composite pass—virtual entity shaders and scene logic remain 100% unchanged.

#### 4. Decoupled `IDisplayPresenter` & `UplinkControlChannel` (Windowed SITL → Direct `DRM/KMS` → VR TimeWarp)
- Separates **Camera Capture Pose** (`T_world_cam(t_exp_mid_us)` from the video frame) from **Viewer Display Pose** (`T_world_viewer(t_now)`):
  - **v1 (`WindowedSwapchainPresenter` & `DrmLeasePresenter`):** Both enforce `T_viewer == T_cam(t_exp_mid_us)`. `WindowedSwapchainPresenter` (`VK_PRESENT_MODE_IMMEDIATE_KHR`) runs tear-tolerant low-latency windowed output on a single desktop monitor alongside Isaac Sim during Milestones 1–3; `DrmLeasePresenter` (`VK_EXT_acquire_drm_display` / Linux `DRM/KMS` direct lease with `DRM_MODE_PAGE_FLIP_ASYNC` verified on `nvidia-drm`) claims a dedicated physical HDMI/DP port for zero-frame-buffer `90/120 Hz` goggle scanout in Milestone 4 & Phase 2.
  - **Post-MVP (`VrTimewarpPresenter`):** Projects the composited frame onto a world-anchored curved frustum mesh at `T_world_cam(t_exp)` while re-sampling at 90/120 Hz using live local VR HMD pose (`< 5 ms` head-motion-to-photon latency to prevent VR sickness while the physical drone gimbal slews over the WFB-ng `UplinkControlChannel` to catch up!).

#### 5. Decoupled Multi-Drone Peer Tracking & Elastic 3D World Trails (`IRoiCentroidTracker`)
- **Two-Regime Error Decomposition:** Multi-drone peer registration error splits into fast velocity lag ($\mathbf{v}_B(t)\Delta t_{\text{desync}}$, whipping `50–100 cm` in `5G` turns) and slow spatial bias ($\Delta\mathbf{p}_{\text{spatial}}$, `3–20 cm` from canopy multipath or slight pad-datum offsets).
  1. **GNSS-`1PPS` Time Alignment + `PoseRingBuffer(t_exp_mid_us)`:** Eliminates fast velocity lag prior to any image processing and shrinks the dynamic `3σ` ROI search window to `48×48 .. 160×160 px`.
  2. **Pre-CV `.glb` Ray-Occlusion Gate:** Flat AABB-BVH raycast skips ROI CV whenever static terrain/trees lie closer than $r_{\text{RTK}} - 0.35\text{ m}$, preventing false tree-branch locks.
  3. **Pluggable `IRoiCentroidTracker` (`core/peer_tracker/`):** Supports `NullRoiTracker` (pure RTK), `ChrominanceBeaconTracker` (`< 0.03 ms` Vulkan compute shader for analog DC Electric Magenta/Cyan COB arm cuffs, plus optional `1PPS+FSYNC` frame-alternating full-res luma strobe out to `50+ m`), `EgoMotionContrastTracker` (`R_{\text{cam}}(t_{k-1}\leftarrow t_k)` fisheye ray-warped residual × current-frame surround contrast), and `MicroHeatmapCnnTracker` (`9,161`-weight `64×64 → 16×16` CoM keypoint CNN running natively in a single-workgroup Vulkan Compute Shader with zero external ML SDK lock-in).
  4. **Ray-Tangent `3-DoF` Bias Kalman Filter & `C¹` Elastic 3D Ribbon:** Projects 2D pixel innovations onto the orthogonal tangent plane at RTK range $r$ (`Mahalanobis χ²` & `PSR ≥ 1.85` gated) so `> 15 Hz` trail-head jitter remains `≤ 0.35 px` RMS while `C¹` Hermite head-blending pins the disappearing 3D ribbon tip directly to the peer quad's CoM.

---

## 8. Proposed Monorepo Structure & Phase 1 SITL Roadmap

### Proposed Workspace Layout (`ar_fpv/`)
```text
ar_fpv/
├── CMakeLists.txt            # Modern C++20 superbuild / targets (x86_64 + aarch64)
├── docs/                     # ar_fpv_source_of_truth.md, ar_fpv_design_doc.md
├── include/ar_fpv/           # Public C++20 interfaces (IPoseProvider, IOcclusionProvider, SyncedFramePacket)
├── core/
│   ├── pose_buffer/          # Lock-free Sophus SE(3) cubic spline + twist fallback (5B) & ImuPropagatedPoseProvider (5A)
│   ├── camera_models/        # Kannala-Brandt equidistant model, USD ftheta mapper & 2D ray-direction LUT generator
│   ├── sei_codec/            # H.265 PREFIX_SEI_NUT packer + au_seq-keyed pre-decoder Annex-B NALU demuxer (0x000003 + CRC32)
│   └── compositor/           # C++20 Vulkan AR engine (4-face 2x2 tilted-pyramid multiview + Euclidean ray-LUT + Policy β)
├── providers/
│   ├── occlusion_static/     # v1 Adaptive-decimated .glb/.ply depth-only 4-face VK_KHR_multiview rasterizer
│   ├── occlusion_depth/      # Interface/stub for post-MVP live stereo Euclidean ray-depth merge
│   ├── presenter_window/     # v1 Immediate-mode Vulkan swapchain presenter for single-monitor SITL dev
│   └── presenter_drm/        # v1 Low-latency Linux DRM/KMS direct lease + async-flip presenter for 90/120 Hz goggles
├── air/
│   └── capture_stamper/      # CSI/Isaac frame grabber + FSYNC t_exp_mid_us lookup + low-latency NVENC H.265 + SEI pipeline
├── sim/
│   ├── isaac_pegasus/        # Isaac Sim + Pegasus outdoor USD scene, ftheta fisheye rig, AprilTag board, mesh exporter
│   ├── replay_runner/        # < 2s offline self-contained .h265+SEI / .mcap clip replay harness for fast C++20 CI
│   ├── injector/             # No-cheat 1 kHz IMU/single-RTK noise, lever-arm, timestamp-offset & netem RF jitter injector
│   └── grader/               # Automated Python/C++ pixel-slip centroid & occlusion IoU CI benchmark
└── tools/
    └── pad_calibrator/       # Pre-arm ground-surveyed True-ENU vertical AprilTag board PnP + pad origin lock
```

### Phase 1 SITL Milestones (Iterative Build Order)
1. **Milestone 1 — C++20 Core Math, `ENU/FLU/RDF` SEI Protocol & Standalone 4-Face Pyramid `VK_KHR_multiview` Replay:**
   - Scaffold CMake C++20 project (moving/linking docs under `docs/`); implement `FramePoseHeader` (`ENU/FLU/RDF`, `t_exp_mid_us`, `omega_cam_rdf`), H.265 `PREFIX_SEI_NUT` packer & `au_seq`-keyed pre-decoder Annex-B demuxer, `Sophus::SE3d` cubic spline `PoseRingBuffer` with constant-twist fallback (`Option 5B`), 4-face `2×2` tilted-frustum (`~92°–94°` guard-band) `VK_KHR_multiview` + Euclidean-depth Kannala-Brandt ray-LUT Vulkan compositor (`Option 1A`), `StaticMeshOcclusionProvider`, and `WindowedSwapchainPresenter`. Validate deterministic `< 1 px` RMS reprojection and seam-free coarse-triangle occlusion on synthetic 400°/s test vectors in `< 2 seconds`.
2. **Milestone 2 — Zero-Copy H.265 (`NVENC` → Annex-B SEI → `NVDEC` CUDA-Vulkan FD / `Vulkan Video` `NV12` → `VkImage`) Loopback & Profiler:**
   - Stand up the `capture_stamper -> low-latency NVENC H.265 (0 B-frames, intra-refresh) + PREFIX_SEI_NUT -> UDP/FEC netem link emulator -> au_seq-keyed pre-decoder SEI demux + zero-copy NVDEC / Vulkan Video (NV12 VkSamplerYcbcrConversion) -> ArCompositorEngine (with Policy β 2-frame RDF coasting)` pipeline and stage-by-stage latency profiler. Verify zero frame/pose desync under packet drops and `< 28 ms` glass-to-glass budget at `720p120` / `1080p90–120`.
3. **Milestone 3 — Full "No-Cheat" Isaac Sim + Pegasus + PX4 Outdoor SITL, `Option 5A` Camera-IMU Wrapper & Pad Ritual:**
   - Build the outdoor semi-structured USD scene (terrain, trees, launch mat + ground-surveyed True-ENU vertical AprilTag board) in Isaac Sim (`ftheta` odd-power mapped) + Pegasus + ROS 2 Jazzy (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` DDS boundary) + PX4 SITL (`RTX - Real-Time` mode). Add `ImuPropagatedPoseProvider` (`Option 5A` 1 kHz camera-IMU tail integration with isolated camera-IMU bias calibration) and `PX4 NED/FRD ↔ ENU/FLU` + USD `↔ RDF` adapters, execute vertical-board `solvePnP` True-ENU origin/yaw lock, fly scripted 400°/s acro maneuvers, and pass `< 3 px` pixel-slip and `> 0.95` occlusion IoU grading.
4. **Milestone 4 — Live Pilot-in-the-Loop Direct `DRM/KMS` Async-Flip Goggle & Controller Flight Test:**
   - Verify `DRM_MODE_PAGE_FLIP_ASYNC` on `nvidia-drm` via `DrmLeasePresenter` (`VK_EXT_acquire_drm_display` + `VK_EXT_acquire_xlib_display` + `VK_PRESENT_MODE_IMMEDIATE_KHR` on `card1-HDMI-A-1`, `id=772`) on dedicated zero-frame-buffer `90/120 Hz` HDMI/DP FPV goggles + USB HID ExpressLRS radio (`sim/controller/elrs_hid_controller` + `sim/isaac_pegasus/run_live_px4_acro_sitl.py`) on Ubuntu 24.04; lock Phase 2 BOM via the quantitative Tier B1 vs. Tier B2 canopy-dropout benchmark:

| Payload Tier | Canopy RTK Regime (`2.0 s` / `22 m` @ `410°/s`) | 3D Pos RMSE | Max Pos Drift | Att RMSE | `720p` Gate Slip | `1080p` Gate Slip | Time to `> 3 cm` | Arena Budget Gate |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Tier B1 (`~40 g`)** | Open-Sky `RTK Fixed` | `1.32 cm` | `2.16 cm` | `0.039°` | `0.85 px` | `1.28 px` | `never` | **PASS** |
| **Tier B2 (`~80 g`)** | Open-Sky `RTK Fixed` | `1.91 cm` | `2.97 cm` | `0.054°` | `1.22 px` | `1.83 px` | `never` | **PASS** |
| **Tier B1 (`~40 g`)** | Tree-Line `Canopy Multipath` | `11.97 cm` | `27.93 cm` | `0.056°` | `8.76 px` | `13.14 px` | `0.30 s` | **DRIFT** |
| **Tier B2 (`~80 g`)** | Tree-Line `Canopy Multipath` | `2.95 cm` | `5.44 cm` | `0.043°` | `2.32 px` | `3.48 px` | `0.72 s` | **PASS** |
| **Tier B1 (`~40 g`)** | Dense Canopy `GNSS Dropout` | `22.20 cm` | `49.00 cm` | `0.030°` | `18.30 px` | `27.45 px` | `0.46 s` | **DRIFT** |
| **Tier B2 (`~80 g`)** | Dense Canopy `GNSS Dropout` | `2.36 cm` | `4.61 cm` | `0.049°` | `1.63 px` | `2.45 px` | `1.48 s` | **PASS** |

5. **Phase 2 (Milestone 5) — Flight Blackbox, Counterfactual Error Attribution & Stability Hardening (Pre-Hardware Gate; Physical Bring-Up Moved to Phase 3):**
   - Live human pilot ExpressLRS flights immediately exposed both **real estimator/pipeline weaknesses** (`200 Hz` EKF position-staircase gate shaking and `ImuPropagatedPoseProvider` constant-velocity drift during high-G/crash impacts) and **SITL-only harness artifacts** (an unparented world-frame camera prim lagging PhysX so the oversized 3DR Iris mesh slid in front of the lens, plus `+27.50 ms` uncompensated Omniverse Hydra double-buffer + clock lag).
   - `tools/perf_analyzer/ar_fpv_perf_analyzer` records zero-GPU-readback flight blackboxes on every live or automated flight and decomposes screen-space pixel error into **High-Frequency Gate Shake (`> 15 Hz`)**, **Cross-Correlated Effective Pipeline Lag (`Δt_eff`)**, **Rotation-Only vs. Translation-Only Slip**, **Crash-Impulse Transients (`> 3.8 G`)**, and **World-Mesh Occlusion IoU** (while flagging detached-camera self-occlusion strictly as a SITL harness sanity check):

| Diagnostic Metric (`7.89 s`, `948` frames, `~494°–576°/s` peak, `23–65 G` crash) | Unmodified Live Baseline (`--legacy-baseline`) | Phase 2 Hardened Pipeline (Default) | Phase 2 Gate |
| :--- | :---: | :---: | :---: |
| **Effective Pose-to-Photon Lag (`Δt_eff`)** | `+27.50 ms` (`64.15 px` slip) | **`+0.00 ms` (`0.000 px`)** | `\|Δt_eff\| ≤ 1.0 ms` |
| **High-Frequency Gate Shake (`> 15 Hz`)** | `3.879 px` RMS (`0.947 px` hover) | **`0.186 px` RMS (`0.146 px` hover)** | `≤ 0.35 px` RMS |
| **`ExactCubicSpline` Lookup Health** | `0.0%` (`948` `TwistFallback`) | **`100.0%` (`0` `TwistFallback`)** | `≥ 98.0%` |
| **Overall Dynamic Registration Slip** | `68.745 px` RMS (`153.0 px` P95) | **`1.333 px` RMS (`1.691 px` P95)** | `< 3.00 px` RMS |
| **Crash / Hard-Impact Slip (`> 3.8 G`)** | `98.192 px` RMS (`190.5 px` peak) | **`1.441 px` RMS (`2.296 px` peak, `8.3 ms` rec)** | Bounded |
| *SITL Rig Sanity (Visible Airframe + Rotors)* | *`up to 100%` FOV (detached prim drifted)* | *`13.54%` swept prop corners (`0.0000%` delta)* | *`≤ 15.0%` & `≤ 0.05%` delta* |
