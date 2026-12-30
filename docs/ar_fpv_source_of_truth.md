# AR FPV Drone System — Architecture Source of Truth

> [!IMPORTANT]
> **Document Governance (Replace-in-Place Normative Spec):**
> This file is the single authoritative specification of **current active decisions, budgets, wire formats, coordinate frames, and C++20 interfaces** for `ar_fpv`.
> - **Always replace in place** when a decision changes—never preserve historical options, rejected alternatives, or changelog history here.
> - Architectural rationale, prior-art surveys, trade-off matrices, and open/post-MVP exploratory options live in [ar_fpv_design_doc.md](ar_fpv_design_doc.md).

---

## 1. Core Rendering Principle & Hard Quantitative Budgets

1. **Video-See-Through Historical Exposure Lock:** Virtual world-locked 3D entities render at the **exact historical camera pose at frame exposure midpoint** (`t_exp_mid_us = t_trig_us + 0.5 * t_exp_dur_us`). Forward pose prediction to display scanout time is prohibited for world-locked entities on the video feed.
2. **Quantitative System Budgets:**

| Parameter | Active Requirement | Enforcement Notes |
| :--- | :--- | :--- |
| **Glass-to-Glass Latency** | **≤ 30 ms** (`~24–27 ms` typical) | Measured from `t_exp_mid_us` to goggle OLED scanout. |
| **Operational Video Modes** | **`720p120` or `1080p90/120`** | Global-shutter sensor + `90/120 Hz` display (`1080p60` is bench-only). |
| **Camera-IMU Exposure Sync** | **\|Δt_sync\| ≤ 0.5 ms** | Hardware FSYNC trigger + `Kalibr` / online time-offset verification. |
| **Dynamic Registration Slip** | **< 3.0 px RMS** (`< 1.0 px` synthetic CI) | Evaluated during `400°/s` snap-rolls/pitches on a `120°+` fisheye feed. |
| **High-Frequency Gate Stability** | **≤ 0.35 px RMS** (`> 15 Hz` shake) | Second-difference residual jitter across hover, cruise, and `200 Hz` EKF updates. |
| **Occlusion Mask Accuracy** | **> 0.95 IoU** | Automated silhouette comparison against zero-latency ground truth. |
| **Multi-Drone Peer CoM Lock & Stability** | **< 3.5 px RMS slip**, **≤ 0.45 px RMS** (`> 15 Hz` shake) | `1PPS` `PoseRingBuffer(t_exp_mid_us)` + `.glb` ray-occlusion gate + ROI CV + `3-DoF` Bias-KF. |
| **Local Arena Pose Accuracy** | **≤ 3 cm** (`ENU` `x, y, z`), **≤ 0.25° RMS** (`R, P, Y`) | Relative to Launch Pad `(0, 0, 0)` origin across a `200 m` arena. |
| **Active 5" Airframe Payload** | **Tier B2: ~85 g** (`~8.9–9.5 W`, Phase 3 BOM) | **Orange Pi CM5 (`RK3588S`)** + `Arducam B0429` (`AR0234CS`) GS Fisheye (`~85.7 g` single-cam baseline; `J_CAM2` ready for stereo `OpenVINS`) + `ICM-42688-P` SPI IMU + **`WitMotion WTRTK-M20` (`ByNav M20` `10 Hz` `L1/L2/L5`)** Single-RTK (`Tier B1: ~35–45 g` open-sky only). |

---

## 2. Active System Topology & Stage Latency Budget

- **Compositing Topology:** **In-Band Pose-Stamped Ground Compositing.** The air unit samples historical camera and body poses at `t_exp_mid_us`, packs `FramePoseHeader` into each frame's H.265 `PREFIX_SEI_NUT`, and transmits over raw `WFB-ng` monitor-mode Wi-Fi injection. The ground station extracts SEI prior to zero-copy GPU decode, renders 3D virtual entities + static terrain depth occlusion in Vulkan, and presents directly to `90/120 Hz` goggles.

| Stage | Budget (ms) | Active Configuration |
| :--- | :--- | :--- |
| **1. Exposure Midpoint → End** | **0.5 – 1.5 ms** | `1–3 ms` daylight shutter; `t_exp_mid_us` recorded at midpoint. |
| **2. Global-Shutter CSI Readout** | **6.5 – 8.3 ms** | `120 Hz` global-shutter sensor (`AR0234` / `OV9782`). |
| **3. Pose Lookup + H.265 + SEI Encode** | **2.5 – 4.0 ms** | **Zero B-frames**, `zerolatency=1`, `delay=0`, single-frame VBV, **periodic intra-refresh** (`gop_size = 20..30` frames = `~200–250 ms` healing wave, zero IDR spikes), multi-slice encode. |
| **4. `WFB-ng` FEC + RF Airtime** | **3.0 – 5.0 ms** | `RTL8812AU/EU` raw injection, short FEC (`k=8, n=12`), `< 5 ms` block completion. |
| **5. Pre-Decode SEI Demux + GPU Decode** | **1.5 – 3.0 ms** | `< 5 µs` Annex-B demux (`au_seq`-keyed) → zero-copy `VK_KHR_video_decode_h265` (`NV12` `AVVkFrame` on shared `VkDevice`) / `NVDEC` (`x86_64`) or `DMA-BUF` (`aarch64`). |
| **6. Vulkan 4-Face Pyramid + Ray-LUT** | **0.5 – 1.0 ms** | Single-pass 4-face `2×2` tilted-frustum `VK_KHR_multiview` depth/AR (`< 0.4 ms`) + `< 0.15 ms` ray-LUT composite. |
| **7. Direct `DRM/KMS` Async Scanout** | **4.2 – 8.3 ms** | `DRM_MODE_PAGE_FLIP_ASYNC` / immediate flip into **zero-frame-buffer direct-scanout `90/120 Hz` HDMI/DP goggles** (no scaler-buffered `HDMI-In`). |
| **Total (`t_exp_mid_us` → Photon)** | **18.7 – 31.1 ms** | **`~24–27 ms` mean**. |

---

## 3. Canonical Coordinate Frames & Pad Origin Ritual

### Canonical Frame Contract (Enforced Across Wire & Shaders)

| Frame | Convention | Axes | Mandatory Boundary Adapters |
| :--- | :--- | :--- | :--- |
| **`world` (Arena Datum)** | **ENU** | `+X` East, `+Y` North, `+Z` Up (`(0,0,0)` at Launch Pad) | PX4 `NED ↔ ENU`: `swap(X, Y)`, `Z = -Z`. Native to ROS 2 Jazzy, Isaac World & `.glb` terrain. |
| **`body` (Airframe)** | **FLU** | `+X` Forward, `+Y` Left, `+Z` Up | PX4 `FRD ↔ FLU`: `Y = -Y`, `Z = -Z`. Native to ROS 2 `REP-103`. |
| **`cam` (Optical Sensor)** | **RDF** | `+X` Right, `+Y` Down, `+Z` Forward (optical axis) | Native to `Kalibr`/OpenCV & 1:1 with Vulkan Clip Space (`Z ∈ [0, 1]`). Isaac USD camera (`+X` Right, `+Y` Up, `-Z` Fwd) flips `Y, Z` at sensor bridge. |

### Pre-Arm Pad Origin Ritual (Solves Datum Height, Uptilt & True-ENU Yaw)
1. **Local ENU Arena Origin:** All virtual gates and pre-scanned `.glb`/`.ply` occlusion meshes reside in local `ENU` meters centered at `(0, 0, 0)` on the Takeoff Launch Mat.
2. **Ground-Surveyed True-ENU Vertical AprilTag Board:** A vertical AprilTag calibration board stands at a known rigid offset in front of the launch mat (remain visible under `+25°` to `+45°` fixed FPV camera uptilt). During pad setup, the board's normal vector is referenced in True Geographic `ENU` relative to the portable RTK Base across a `1.5–2.0 m` ground baseline (e.g., two RTK rover touches), locking True-North board azimuth to **`< 0.1°`** without relying on a short 5" airframe dual-antenna GNSS baseline.
3. **3-Second Pre-Arm `solvePnP` Lock:** On the pad, `solvePnP` against the vertical board simultaneously locks local `(0, 0, 0)` camera height/translation (`< 1 cm`), pitch/roll, and True Geographic `ENU` yaw $R_{\text{ENU}\leftarrow\text{cam}}$ (`< 0.15°`).
4. **In-Flight Tracking, NLOS Gating & Baro Suppression:** Single-antenna RTK (`ZED-F9P` / `UM980`, plus `p_gnss_imu` lever-arm compensation) pins drift-free `≤ 2–3 cm` `ENU` position while `OpenVINS` stereo fisheye VIO + Mahalanobis $\chi^2$ NLOS innovation gating rejects degraded tree-canopy multipath jumps (`> 4 cm`) and bridges zero-satellite canopy dropouts (`≤ 3 cm` RMSE across `22 m` @ `400°/s`). Barometer vertical fusion weight is suppressed whenever RTK Fixed or VIO is healthy.

---

## 4. Exposure Sync & Causal Pose Estimation

1. **Rigid Camera-Housing SPI IMU:** A dedicated `1 kHz` SPI IMU (`ICM-42688-P`) bolts directly to the camera housing (bypassing soft-mounted FC silicone gummies) and shares the hardware FSYNC monotonic microsecond clock domain with the global-shutter sensor.
2. **`PoseRingBuffer` (Core Spline + Non-Blocking Twist Fallback):** Lock-free ring buffer storing `(t_us, T_world_cam, ω_cam_rdf, v_world)`. Evaluates a uniform cubic $C^2$ `Sophus::SE3d` B-spline at `t_exp_mid_us` whenever `t_latest >= t_exp_mid_us + dt_knot`, and falls back without blocking `NVENC` to short-horizon (`≤ 15 ms`) constant-twist extrapolation $T_{\text{latest}} \cdot \exp(\hat{\boldsymbol{\xi}}\,\Delta t)$ if upstream fusion lags.
3. **`ImuPropagatedPoseProvider` (1 kHz Camera-IMU Tail Integrator, Staircase Filter & Bias Isolation):** Wraps delayed `EKF2`/`OpenVINS` states with a `~100 ms` ring of direct `1 kHz` camera-SPI `ICM-42688-P` samples, forward-integrating trapezoidal midpoint angular rates and lever-arm-compensated specific force (`accel_mps2`) up through `t_now > t_exp_mid_us` (`~25 µs` CPU) so measured `ExactCubicSpline` knots always bracket `t_exp_mid_us`—even during high-G turns and crash impacts. Incoming `200 Hz` EKF anchors use adaptive complementary innovation blending to eliminate discrete GNSS/EKF position-staircase gate shake while keeping camera-IMU gyro/accel biases strictly isolated from soft-mounted FC IMU biases.

---

## 5. In-Band H.265 SEI Wire Contract & Demux Resilience

### Binary `FramePoseHeader` Layout (`PREFIX_SEI_NUT`, `user_data_unregistered`, `116 B` Raw Payload)

| Field | Type / Size | Units & Frame Semantics |
| :--- | :--- | :--- |
| `uuid` | `uint8_t[16]` (`16 B`) | Fixed `ar_fpv` unregistered SEI UUID. |
| `version` | `uint8_t` (`1 B`) | Wire protocol version (`1`). |
| `flags` | `uint8_t` (`1 B`) | Bitflags (`RTK_FIXED`, `VIO_HEALTHY`, `PAD_LOCKED`, `POSE_VALID`). |
| `intrinsics_id` | `uint16_t` (`2 B`) | Active Kannala-Brandt calibration profile ID. |
| `frame_id` | `uint64_t` (`8 B`) | Monotonic camera capture sequence number. |
| `t_exp_mid_us` | `uint64_t` (`8 B`) | **Exposure midpoint** timestamp (`µs`, air monotonic FSYNC steady clock). |
| `T_world_cam` | `float[3]` + `float[4]` (`28 B`) | Camera pose $T_{\text{cam}}^{\text{world}}$ (`ENU` meters `< 10 km` from pad + unit quaternion `x,y,z,w` from `RDF` to `ENU`). **Never pass raw ECEF/UTM `> 10^6 m` in `float32`.** |
| `omega_cam_rdf` | `float[3]` (`12 B`) | Instantaneous camera angular velocity $\boldsymbol{\omega}_{\text{cam}}$ in **local `cam` (`RDF`)** `rad/s`. |
| `T_world_body` | `float[3]` + `float[4]` (`28 B`) | Airframe pose $T_{\text{body}}^{\text{world}}$ (`ENU` meters + unit quaternion `FLU` to `ENU` for body-locked HUD vectors). |
| `pos_std_m` | `float` (`4 B`) | 3D position `1σ` uncertainty norm (`m`). |
| `att_std_rad` | `float` (`4 B`) | 3D attitude `1σ` uncertainty norm (`rad`). |
| `crc32` | `uint32_t` (`4 B`) | IEEE 802.3 `CRC32` over preceding `112 B` (computed prior to Annex-B `0x000003` byte stuffing). |

### Pre-Decoder SEI Extraction & Packet-Loss Pairing
1. **Keyed Access-Unit Correlation (No Naive FIFO):** `InBandSeiRemoteTransport` parses `PREFIX_SEI_NUT` from the raw Annex-B stream **before** hardware decode (`< 5 µs`). Each input Access Unit (`AU`) submitted to `NVDEC` / `Vulkan Video` is tagged with a monotonic parser timestamp `au_seq` (mapped to `FramePoseHeader` in a bounded ring map). When the hardware decoder outputs a `VkImage`, it is paired by its echoed `au_seq` and older entries `< au_seq` are evicted—guaranteeing that undecodable dropped P-frames whose leading `PREFIX_SEI_NUT` survived never shift pose-to-video alignment.
2. **Corrupt/Missing SEI Coasting (`Policy β`):** Decoded raw video always displays immediately. If a decoded frame lacks a valid `CRC32` SEI while prior tracking was healthy, `ArCompositorEngine` **coasts world-locked pose for at most 2 frames (`≤ 22 ms`)** via right-multiplied local twist $T_{\text{cam}}^{\text{world}}(t + \Delta t) = T_{\text{cam}}^{\text{world}}(t) \cdot \exp([\boldsymbol{\omega}_{\text{cam}}^{\text{RDF}}\,\Delta t]_\times)$, then fades out 3D virtual gates and raises a HUD warning on frame 3+ (or immediately if `pos_std_m` / `att_std_rad` exceeds safety thresholds).

---

## 6. Vulkan Rendering, Fisheye Ray-LUT & Occlusion Contract

1. **Untouched Raw Background `VkImage` (`NV12` & `RGBA8`):** Never undistort the live camera video. `GpuImageHandle` supports zero-copy 2-plane `NV12` (`VK_FORMAT_G8_B8R8_2PLANE_420_UNORM`) sampled directly via `VkSamplerYcbcrConversion` (`ITU-R BT.709`, explicit full vs. narrow range metadata) as well as single-plane `RGBA8`.
2. **4-Face `2×2` Tilted-Frustum `VK_KHR_multiview` Pyramid:**
   - Virtual 3D entities and static occlusion geometry rasterize in a single multiview pass into a **4-layer `VK_IMAGE_VIEW_TYPE_2D_ARRAY` offscreen FBO** (`RGBA8` color + `VK_FORMAT_D32_SFLOAT` depth) configured as a symmetric **`2×2` tilted-frustum pyramid** around `+Z_cam` (`RDF`).
   - Each face uses a **`~92°–94°` rectilinear FOV** (`1°–2°` overlap guard-band across internal seams) so hardware `Hi-Z` / `Early-Z` and projective triangle edges remain exact across `115°–145°+` HFOV (`16:9` and `4:3`) and 2D bilinear texture taps never clamp at seam boundaries.
3. **Static Terrain Mesh Rules (`StaticMeshOcclusionProvider`):**
   - Pre-scanned `.glb`/`.ply` arena meshes use **error-bounded adaptive decimation** (`50k–250k` triangles, `≤ 3 cm` Hausdorff tolerance preserved on vertical obstacles/tree trunks) and exclude a **`~1 m` radius** around the takeoff mat/calibration board.
   - Rendered depth-only (`colorWriteMask = 0`) into the 4-face multiview `D32_SFLOAT` buffer prior to virtual 3D entities (`VK_COMPARE_OP_LESS`).
4. **Euclidean Ray-Distance Linearization & Fullscreen Ray-LUT Composite:**
   - A precomputed 2D **Kannala-Brandt ray-direction LUT texture** maps each physical output pixel `(u, v)` to its 3D unit ray $\hat{\mathbf{d}}_{\text{cam}}$ (`RDF`), selecting the active pyramid layer and rectilinear `(s, t)` UV in `< 0.15 ms`.
   - Per-face planar hardware `D32_SFLOAT` values are linearized to **Euclidean ray distance $r = \|\mathbf{p}_{\text{cam}}\|$** in the composite shader before computing the **2–4 px depth-discontinuity alpha feather** (and before post-MVP `min(r_multiview_ray, r_live_stereo_uv)` depth merging).
5. **Premultiplied Translucent Multi-Drone Peer Subpass (`mv_translucent_ar_pipe`):**
   - `multiview_depth_ar.frag` emits premultiplied RGBA (`vec4(rgb * a, a)`) matching `fullscreen_ray_lut.frag`'s un-premultiply edge resolve (`100%` bit-identical at `a = 1.0`), while `fullscreen_ray_lut.frag` and all ROI compute shaders normalize UVs via hardware `textureSize(..., 0)` so HEVC CTU-padded DPB `VkImage` surfaces (`1280×736` for `720p`) sample `1:1` without vertical stretch.
   - Far-to-near sorted translucent peer AR geometry (`DepthSortedPeerQuad`) renders immediately after opaque virtual gates in the same multiview subpass with `ONE, ONE_MINUS_SRC_ALPHA`, `depthTestEnable = VK_TRUE` (`VK_COMPARE_OP_LESS` against `.glb` obstacles and foreground gates), and `depthWriteEnable = VK_FALSE` (preventing feathered translucent vapor strips from Z-clipping each other).
   - Default racing trails use a continuous `C¹` Catmull-Rom spline **Airplane Contrail** profile (`trail_knot_hz = 90 Hz`, shared mitered per-knot normals, 6-strip quartic $(1 - s^2)^2$ transverse vapor feathering to `alpha = 0` at outer edges, expanding from a tight dense `0.055 m` head core along $u^{0.52}$ up to a `0.42 m` outer skirt / `~0.23 m` FWHM max plume width while dissipating via $(1 - u)^{1.70}$).

---

## 7. Mandatory C++20 Modular Interfaces

1. **Kinematic Separation in `FramePoseHeader`:** Airside resolves $T_{\text{cam}}^{\text{world}}(t_{\text{exp\_mid}}) = T_{\text{body}}^{\text{world}} \cdot T_{\text{gimbal}}^{\text{body}} \cdot T_{\text{cam}}^{\text{gimbal}}$ and transmits both `T_world_cam` and `T_world_body` in `ENU/FLU/RDF`. The renderer never hardcodes static body-to-camera transforms.
2. **`ISyncedVideoTransport` & `SyncedFramePacket`:** `ArCompositorEngine` consumes `{GpuImageHandle, FramePoseHeader, CameraIntrinsics}` with zero coupling to RF sockets, H.265 codecs, or OS memory handles (`NVDEC` CUDA-Vulkan FD, `Vulkan Video`, `DMA-BUF`, or local onboard CSI).
3. **`IOcclusionProvider`:** Populates `D32_SFLOAT` occlusion depth (`StaticMeshOcclusionProvider` 4-face multiview rasterizer in v1; `LiveDepthOcclusionProvider` / `HybridOcclusionProvider` in post-MVP).
4. **`IDisplayPresenter` & `UplinkControlChannel`:** Decouples capture pose `T_world_cam(t_exp_mid)` from viewer pose `T_world_viewer(t_now)` across `WindowedSwapchainPresenter` (`VK_PRESENT_MODE_IMMEDIATE_KHR` for single-monitor SITL), `DrmLeasePresenter` (`VK_EXT_acquire_drm_display` + `DRM_MODE_PAGE_FLIP_ASYNC` for dedicated HDMI goggles), and post-MVP `VrTimewarpPresenter`.
5. **`IRoiCentroidTracker`, `IPeerOverlayEffect` & `PeerSwarmOverlayManager` (`include/ar_fpv/peer_drone_tracker.hpp`, `core/peer_tracker/`):**
   - Separates perception (`1PPS` `PoseRingBuffer(t_exp_mid_us)` lookup, `.glb` AABB-BVH pre-CV ray-occlusion gating, pluggable `IRoiCentroidTracker` backends [`NullRoiTracker`, `ChrominanceBeaconTracker` continuous/strobe, `EgoMotionContrastTracker`, and zero-SDK Vulkan Compute / C++20 `MicroHeatmapCnnTracker`], and `3-DoF` ray-tangent `PeerBiasKalmanFilter`) from higher-level gameplay resource/rule conditions (`EgoGameplayOverlayState` — ammo, cooldowns, RC trigger, team `targetable` flags, and `lock_progress_01`) and pluggable visual effects (`IPeerOverlayEffect` — `RibbonTrailOverlayEffect`, `DistantDiamondReticleEffect`, `LockAcquisitionOverlayEffect`, or custom game-mode effects).
6. **`CompositorSessionPool` (`groundstation/daemon/compositor/`):** Shares one immutable arena `.glb` `StaticMeshOcclusionProvider` across `N` concurrent pilot goggle sessions while isolating each drone's `ArCompositorEngine`, `PolicyBetaCoaster`, next-gate highlight, `PeerSwarmOverlayManager` (strictly excluding `peer_id == ego_drone_id`), and `EgoGameplayOverlayState`.

---

## 8. Host Environment, SITL Guardrails & Repository Layout

### Workstation & SITL Integration Rules (Ubuntu 24.04 LTS)
- **Target Host & Active SITL Stack:** Bare-metal **Ubuntu 24.04 LTS (`noble`)**, Intel i7-13700KF, 94 GiB RAM, **NVIDIA RTX 4070 SUPER (12 GB VRAM, R620+ driver)** running **NVIDIA Isaac Sim `6.0.1` (`~/isaacsim_venv` Python 3.12) + Pegasus Simulator `6.0` (`isaac6_jazzy`) + PX4-Autopilot `v1.14.3` SITL + ROS 2 Jazzy**.
- **VRAM Guardrail:** Run NVIDIA Isaac Sim strictly in **`RTX - Real-Time`** mode (never `Path-Traced`) at `1280x720 @ 120 FPS` or `1920x1080 @ 90/120 FPS` (`~6–8 GB` VRAM, reserving `~3.5 GB` for `NVENC`/`NVDEC` + Vulkan `ArCompositorEngine`).
- **Isaac Sim `ftheta` ↔ Kalibr `kb4` Polynomial Mapping:** Kalibr/OpenCV `equidistant` (`kb4`) uses odd powers only, $r(\theta) = f_{\text{eq}}(\theta + k_1\theta^3 + k_2\theta^5 + k_3\theta^7 + k_4\theta^9)$, whereas Omniverse RTX `ftheta` evaluates consecutive powers ($c_0 + c_1\theta + c_2\theta^2 + c_3\theta^3 + c_4\theta^4$). Always zero even-order `ftheta` terms and scale by $f_{\text{eq}}$ when configuring USD fisheye sensors.
- **ROS 2 Jazzy ↔ Isaac Sim DDS Isolation:** Communicate strictly across process boundaries to isolate Ubuntu 24.04 Python 3.12 from Isaac Sim's embedded Python, and pin **`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`** (or a shared `rmw_cyclonedds_cpp` XML profile) on both processes to avoid Fast-DDS `SHM` version-mismatch discovery failures.
- **Fast Inner-Loop CI:** Maintain the **`< 2 s` Offline Clip Replay Runner** (`.h265`+SEI clips + `.glb` terrain + ground-truth trajectories) so C++20 shader, SEI, and spline tests run without booting Omniverse.

### Monorepo Layout (`ar_fpv/`)
```text
ar_fpv/
├── CMakeLists.txt            # C++20 superbuild / targets (x86_64 + aarch64, Ninja)
├── docs/                     # Normative spec, design doc, 4-phase roadmap, architecture refs & audit/
├── scripts/                  # Capability-named bootstrap, env_isaac_ros2_sitl & SITL validation launchers
├── include/ar_fpv/           # Public C++20 interfaces (IPoseProvider, IOcclusionProvider, peer_drone_tracker)
├── core/
│   ├── pose_buffer/          # Sophus SE(3) cubic spline + twist fallback & ImuPropagatedPoseProvider
│   ├── camera_models/        # Kannala-Brandt equidistant model, USD ftheta mapper & 2D ray-LUT generator
│   ├── sei_codec/            # H.265 PREFIX_SEI_NUT packer & au_seq-keyed pre-decoder Annex-B demuxer
│   ├── compositor/           # Vulkan 4-face 2x2 tilted-pyramid multiview + ray-LUT + translucent subpass
│   └── peer_tracker/         # 1PPS peer sync, .glb ray gate, 4 Vulkan/CPU ROI plugins, Bias-KF & IPeerOverlayEffect
├── groundstation/
│   ├── daemon/               # ar_fpv_gsd C++20 SQLite/HTTP/WS server, ELRS bind, ScanOrchestrator, RaceTiming, SessionPool
│   └── app/                  # 5-stage Linux desktop React/TypeScript/Three.js/Leaflet Groundstation UI (Tauri v2)
├── hardware/
│   ├── kicad/                # Rev 0.3 4-layer Orange Pi CM5 carrier PCB + breakaway ICM-42688-P SPI IMU panel
│   ├── jlcpcb_submission/    # Validated Gerbers, drills, BOM & 3D CPL placement package (48-gate DFM suite)
│   ├── camera_imu_nose_assembly/ # CNC & 3DP Arducam B0429 + ICM-42688-P rigid nose housings & schematics
│   ├── cm5_carrier/          # AOS 5 V5.1 3D mezzanine mount, spacers & exploded CAD assemblies
│   └── ground_mast/          # Portable surveyed RTK Base + WFB-ng antenna mast CAD
├── providers/
│   ├── occlusion_static/     # Error-bounded .glb/.ply depth-only 4-face multiview rasterizer
│   ├── occlusion_depth/      # Post-MVP live stereo sensor-grid Euclidean depth merge interface/stub
│   ├── presenter_window/     # Immediate-mode Vulkan swapchain presenter + live FPS HUD
│   ├── presenter_drm/        # Linux DRM/KMS direct lease + async page-flip presenter (90/120 Hz goggles)
│   └── transport_sei/        # Loopback/RF UDP MTU link & zero-copy VK_KHR_video_decode_h265 SEI transport
├── air/
│   └── capture_stamper/      # CSI/Isaac frame grabber + FSYNC t_exp_mid_us lookup + NVENC H.265 + SEI
├── sim/
│   ├── isaac_pegasus/        # Single-drone, compound-urban mapping & 2-drone lead-chase Isaac Sim 6.0.1 RTX runners
│   ├── sitl_bridge/          # ROS 2 Jazzy UDPv4 Air-to-Ground SITL bridge (NVENC + SEI + peer ROI/contrail composite)
│   ├── controller/           # Linux evdev USB HID ExpressLRS controller driver & Actual-Rates mapper
│   ├── benchmark/            # Tier B1 vs. Tier B2 tree-canopy multipath & GNSS-dropout benchmark
│   ├── replay_runner/        # < 2 s offline self-contained .h265+SEI clip replay harness for fast C++20 CI
│   ├── loopback_profiler/    # Hardware NVENC -> UDP -> zero-copy Vulkan Video NV12 -> Multiview profiler
│   ├── injector/             # No-cheat 1 kHz IMU/RTK noise, lever-arm, clock-offset & netem RF jitter injector
│   └── grader/               # Automated gate slip (< 3 px), occlusion (> 0.95 IoU) & peer CoM/shake CI grader
└── tools/
    ├── pad_calibrator/       # Ground-surveyed True-ENU vertical AprilTag board PnP + pad origin lock
    ├── perf_analyzer/        # 18-gate flight blackbox & counterfactual error-attribution analyzer
    ├── arena_mapper/         # GeoJSON 6S oblique planner, single-cam RTK-SfM/MVS + 3D TSDF/QEM .glb reconstructor
    └── peer_cnn_trainer/     # Reproducible PyTorch/NumPy trainer & verifier for 9,161-param MicroHeatmapCnn
```

### Phase & Milestone Acceptance Gates
1. **Phase 1 — Single-Drone World-Lock Core (`Milestones 1–4`):**
   - *M1 (`< 2 s` 4-Face Multiview Replay):* `< 1.0 px` RMS synthetic `400°/s` slip + seam-free 4-face pyramid occlusion.
   - *M2 (Zero-Copy `NVENC → SEI → Vulkan Video NV12` Loopback):* Zero pose/frame desync under packet drops (`au_seq` eviction + `Policy β`) and `< 28 ms` loopback latency at `720p120` / `1080p90–120`.
   - *M3 (No-Cheat Outdoor Isaac Sim + PX4 SITL & Pad Ritual):* `UDPv4` DDS bridge + `ftheta` parity, `< 1 cm / < 0.15°` vertical-board Pad Ritual lock, `< 3.0 px` RMS slip, and `> 0.95` occlusion IoU at `400°/s`.
   - *M4 (Direct `DRM/KMS` Goggle Flight & Tier B1/B2 Benchmark):* `DRM_MODE_PAGE_FLIP_ASYNC` direct scanout into `90/120 Hz` goggles + USB ExpressLRS radio flight + Tier B1/B2 canopy benchmark.
2. **Phase 2 — Estimator Hardening & Pre-Flight `.glb` Arena Mapping (`Milestone 5` & `Milestone M1`):**
   - *M5 (18-Gate Counterfactual Blackbox Hardening):* `|Δt_eff| ≤ 1.0 ms`, `≤ 0.35 px` RMS `> 15 Hz` shake (`≥ 98%` `ExactCubicSpline`), `< 3.0 px` dynamic slip, `> 0.95` occlusion IoU, `< 0.50%` hover shimmer, and `≤ 25 ms` crash-impulse recovery across `corridor` and `free3d` live `PX4` flights.
   - *M1 (Single-Cam RTK-SfM/MVS `.glb` Mapping):* `0` geofence violations (`T ≤ 480 s` 6S flight), `16/16` Isaac `RTX` mesh gates (`≤ 1.85 cm` RMSE, `≤ 3.0 cm` P99 Hausdorff, `> 0.955` 32-view IoU), and `18/18` live `PX4` flight gates on the scanned `.glb`.
3. **Phase 3 — Groundstation Platform & Multi-Drone AR Game Modes (`Milestones 6–7`):**
   - *M6 (5-Stage Groundstation & `CompositorSessionPool`):* Zero-CLI geofence-to-`.glb`-to-scenario authoring, disarm-interlocked OTA ELRS binding, fair un-contracted `6-DoF` gate timing, strict per-pilot session/self-trail isolation, and Blackbox Vault SEI integrity.
   - *M7 (Multi-Drone Peer CoM Tracking & Modular `IPeerOverlayEffect` Game Modes):* `< 3.50 px` RMS fused peer CoM slip, `≤ 0.45 px` RMS `> 15 Hz` trail-head shake, `0` false-positive snaps behind `.glb` obstacles, `< 0.15 ms` single-workgroup Vulkan ROI compute, and deterministic ammo/cooldown/occlusion gating for Racing & Battle Mode effects.
4. **Phase 4 — Custom Hardware Fab & Physical Field Bring-Up (`Milestones 8–9`):**
   - *M8 (Custom CM5 Carrier PCB & Opto-Mechanical Fab):* `48/48` automated KiCad/JLCPCB DFM/ERC/DRC/CPL & rigid nose/mezzanine CAD gates.
   - *M9 (Embedded CM5, `WFB-ng` & Outdoor Multi-Drone Field Flight):* `|Δt_sync| ≤ 0.2 ms` hardware FSYNC, `< 2.5 min` field `.glb` turnaround, `≤ 30 ms` high-speed LED photon-to-photon latency, and outdoor 2-drone AR Race/Battle flight closure.
