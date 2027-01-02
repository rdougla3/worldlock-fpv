# WorldLock FPV (`ar_fpv`) — 4-Phase Project & Milestone Roadmap

> [!IMPORTANT]
> **Current Project Position (`📍 YOU ARE HERE`):**
> - **Phase 1 — Single-Drone World-Lock Core (`Milestones 1–4`): `✅ COMPLETE`**
> - **Phase 2 — Estimator Hardening & Pre-Flight `.glb` Arena Mapping Core (`Milestone 5` & `Milestone M1`): `✅ COMPLETE`**
> - **Phase 3 — Groundstation Platform & Multi-Drone AR Game Modes (`Milestones 6–7`): `🟢 ACTIVE SOFTWARE TRACK`**
>   - **Milestone 6 (`✅ COMPLETE`):** 5-Stage Linux Desktop Groundstation (`ar_fpv_gsd` C++20 daemon + React/Three.js/Leaflet UI, absorbing the former `Phase M2` satellite geofence & 3D gate editor).
>   - **Milestone 7 (`🟢 IN PROGRESS`):** `Tasks 7.1–7.2 ✅ COMPLETE` (`1PPS` peer sync, `.glb` ray-occlusion gate, 4 Vulkan/CPU ROI CoM plugins, `3-DoF` Bias-KF, modular `IPeerOverlayEffect` + `EgoGameplayOverlayState`, continuous `C¹` spline airplane contrails, distant diamond reticles & 2-drone Isaac Sim `6.0.1` `RTX` SITL closure); **Next up:** `Task 7.3` (*Battle Mode Combat & Lock-On Rule Engine*) & `Task 7.4` (*Groundstation Peer/Battle UI Controls*).
> - **Phase 4 — Custom Hardware Fabrication & Physical Field Bring-Up (`Milestones 8–9`): `🔧 PARALLEL HARDWARE TRACK`**
>   - **Milestone 8 (`✅ DESIGN COMPLETE / FAB-READY`):** Rev 0.3 4-layer Orange Pi CM5 carrier PCB + breakaway `ICM-42688-P` SPI IMU panel (`48`-gate JLCPCB packet), CNC/3DP Arducam B0429 nose housings, AOS 5 V5.1 mezzanine mount, ground mast CAD & finalized BOM ([hardware/physical_drone_bom.md](../hardware/physical_drone_bom.md)).
>   - **Milestone 9 (`⬜ NEXT PHYSICAL TRACK`):** Benchtop CM5 FSYNC + `Kalibr` bring-up (`Task 9.1`), `WFB-ng` RF + `1PPS` peer RTK mesh (`Task 9.2`), and onboard mapping logger + `< 30 ms` outdoor multi-drone field flight (`Task 9.3`).

---

# Phase 1 — Single-Drone World-Locked AR Core & Live SITL (`✅ COMPLETE`)

## Milestone 1 — C++20 Core Math, `ENU/FLU/RDF` SEI Protocol & 4-Face Vulkan Multiview (`✅ COMPLETE`)

- [x] **Task 1.1 — Normative Spec & Monorepo Scaffold:** Author replace-in-place [ar_fpv_source_of_truth.md](ar_fpv_source_of_truth.md), CMake/Ninja C++20 build graph, and modular public interfaces under `include/ar_fpv/` (`IPoseProvider`, `ISyncedVideoTransport`, `IOcclusionProvider`, `IDisplayPresenter`).
- [x] **Task 1.2 — Canonical Coordinate Frames & `116 B` Wire Header:** Implement `world = ENU`, `body = FLU`, `cam = RDF` boundary `SO(3)` adapters (`PX4 NED/FRD` & `Isaac USD` camera) and little-endian `FramePoseHeader` (`t_exp_mid_us`, `omega_cam_rdf`, `< 10 km` local `ENU` `float32` guardrail).
- [x] **Task 1.3 — H.265 `PREFIX_SEI_NUT` Codec & Loss-Safe Demuxer:** Implement `user_data_unregistered` SEI packer with IEEE `CRC32` + Annex-B `0x000003` emulation-prevention byte stuffing, paired with `AuSeqKeyedSeiDemuxer` (`au_seq` map eviction preventing FIFO pose shift on dropped P-frames).
- [x] **Task 1.4 — Fisheye Optics & 4-Face `2×2` Tilted-Frustum Pyramid:** Implement Kannala-Brandt (`kb4`) Newton-Raphson unprojection, Omniverse RTX `ftheta` odd-power coefficient mapper, `RGBA32F` 2D ray-direction LUT generator, and 4-face `2×2` tilted-frustum multiview geometry (`92°` guard-band FOV + Euclidean ray-distance linearization).
- [x] **Task 1.5 — Causal `SE(3)` Pose Spline, Camera-IMU Tail & `Policy β`:** Implement `PoseRingBuffer` (`SE(3)` cubic Hermite spline + non-blocking `≤ 15 ms` constant-twist fallback), bias-isolated `ImuPropagatedPoseProvider` (1 kHz camera-SPI IMU tail), and `PolicyBetaCoaster` (`≤ 2` coasted frames, frame 3+ AR suppression & HUD warning).
- [x] **Task 1.6 — GPU Vulkan Multiview Engine & `< 2 s` Synthetic Replay Gate:** Compile SPIR-V shaders and execute hardware `VK_KHR_multiview` depth-only occlusion + 3D AR pass + ray-LUT composite on RTX 4070 SUPER (`0.00002 px` RMS slip @ `400°/s` in `0.96 ms`, `0.058 ms` GPU render time, `0.9975` coarse-triangle fisheye occlusion IoU, `/dev/dri/card1` `DRM_CAP_ASYNC_PAGE_FLIP=1`).

## Milestone 2 — Zero-Copy H.265 Hardware Loopback, RF Fault Resilience & Windowed View (`✅ COMPLETE`)

- [x] **Task 2.1 — Shared Vulkan 1.3 Multiview + Vulkan Video `NV12` Device:** Configure unified `VkDevice` enabling `multiview`, `samplerYcbcrConversion`, `timelineSemaphore`, `synchronization2`, `VK_KHR_swapchain`, and `VK_KHR_video_decode_h265` (`q_dec=3`) with immutable `ITU-R BT.709` `VkSamplerYcbcrConversion` sampling directly in `fullscreen_ray_lut.frag`.
- [x] **Task 2.2 — Ultra-Low-Latency `NVENC` Capture Stamper:** Implement `NvencHevcEncoder` (`hevc_nvenc`: `preset=p1`, `tune=ull`, `zerolatency=1`, `delay=0`, `0` B-frames, single-frame VBV, multi-slice, 20–30 frame periodic intra-refresh wave) prepending `PREFIX_SEI_NUT` at `t_exp_mid_us`.
- [x] **Task 2.3 — Kernel UDP MTU Link Emulator & Zero-Copy Transport:** Implement `AF_INET` `SOCK_DGRAM` RTP-style fragmenter/fault-injector (`UdpLinkEmulator`) and `InBandSeiVulkanVideoTransport` (`ISyncedVideoTransport` wrapping zero-copy `AVVkFrame` `NV12` images + timeline semaphores).
- [x] **Task 2.4 — Live Single-Monitor Immediate Swapchain Presenter:** Implement `WindowedSwapchainPresenter` (`GLFW` + `VK_PRESENT_MODE_IMMEDIATE_KHR`, live FPS HUD overlay, `0.090 ms` mean swapchain blit on `DISPLAY=:0`) and `--window` live 120 Hz preview in `ar_fpv_loopback_profiler`.
- [x] **Task 2.5 — Packet-Loss Resilience & `< 28 ms` Latency Gate:** Pass `test_milestone2_nvenc_vulkan_loopback` (dropped P-frame `au_seq` eviction, 3-frame corrupt-SEI `Policy β` suppression & recovery, intra-refresh healing) and stage-by-stage 120 Hz loopback benchmarks (`1.46 ms` compute/codec/UDP @ `720p120` → `17.56 ms` projected G2G; `2.74 ms` @ `1080p120` → `18.84 ms` projected G2G).

## Milestone 3 — Full "No-Cheat" Outdoor SITL (Isaac Sim 6.0.1 + Pegasus 6.0 + PX4 + ROS 2 Jazzy) (`✅ COMPLETE`)

- [x] **Task 3.1 — Ubuntu 24.04 SITL Stack & `UDPv4` DDS Provisioning:** Install and verify `ROS 2 Jazzy` (`scripts/bootstrap_ros2_jazzy_apt.sh`), `PX4-Autopilot v1.14.3` + `NVIDIA Isaac Sim 6.0.1` + `Pegasus Simulator 6.0` (`scripts/setup_isaac_px4_sitl_userspace.sh`), and `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` loopback isolation (`scripts/env_isaac_ros2_sitl.sh`).
- [x] **Task 3.2 — Outdoor USD Arena, `ftheta` Rig & `.glb` Mesh Exporter:** Author `sim/isaac_pegasus/outdoor_arena_builder.py` semi-structured outdoor USD scene (terrain relief, 8 corridor/flanking trees, takeoff mat, ground-surveyed True-ENU vertical `tag36h11` calibration board), attach `RTX - Real-Time` `120 Hz` fisheye camera, and export adaptive error-bounded `.glb` static occlusion mesh (`15,448` triangles, `1.50 cm ≤ 3.0 cm` obstacle Hausdorff tolerance + `1.0 m` pad mask).
- [x] **Task 3.3 — No-Cheat Sensor & Calibration Perturbation Injector:** Implement `sim/injector/` streaming 1 kHz camera-SPI IMU (with synthetic noise + isolated turn-on gyro bias), 10–20 Hz single-antenna RTK (with tree-line multipath/dropout toggles + `5.0 cm` `p_gnss_imu` lever arm), `+1.8°` camera mount pitch offset, `+3.4°` initial EKF pad yaw error, and `+8.0 ms` camera clock offset (with online visual-inertial sync recovery to `≤ 50 µs`).
- [x] **Task 3.4 — End-to-End ROS 2 Jazzy `UDPv4` Air-to-Ground SITL Bridge:** Connect simulated Air Unit (`sim/sitl_bridge/ar_fpv_ros2_sitl_bridge`) across ROS 2 Jazzy `UDPv4` to `sim/isaac_pegasus/run_outdoor_sitl.py` (`scripts/run_outdoor_sitl_validation.sh`).
- [x] **Task 3.5 — Pre-Arm Pad Origin Ritual (`tools/pad_calibrator/`):** Integrate `libapriltag` `tag36h11` detection + multi-tag fisheye `SE(3)` `solvePnP` against the ground-surveyed `1.80 m`-baseline vertical board (`4/4` tags, `0.349 px` PnP RMS), locking `(0,0,0)` pad position to `4.46 mm < 10 mm` and True-ENU yaw to `< 0.15°`.
- [x] **Task 3.6 — Automated `400°/s` Pixel-Slip & Occlusion IoU Grader:** Build `sim/grader/ar_fpv_sitl_grader` comparing GPU-composited virtual gate masks against hidden zero-latency Omniverse RTX depth & pose ground truth across `406.2°/s` acro snap-rolls and tree fly-behinds (**`1.154 px` overall RMS `< 3.0 px`**, **`0.9531` mean tree-occlusion IoU `> 0.95`** — `PASS`).

## Milestone 4 — Pilot-in-the-Loop Direct `DRM/KMS` Goggle Flight & Payload Benchmark (`✅ COMPLETE`)

- [x] **Task 4.1 — Bare-Metal `DrmLeasePresenter` Scanout:** Implement full `VK_KHR_display` + `VK_EXT_acquire_drm_display` + `VK_EXT_acquire_xlib_display` + `VK_PRESENT_MODE_IMMEDIATE_KHR` (`DRM_MODE_PAGE_FLIP_ASYNC` on `nvidia-drm`) direct scanout on `/dev/dri/card1:HDMI-A-1`, enforcing `≥ 90/120 Hz` operational modes and active-desktop monitor protection.
- [x] **Task 4.2 — Live ExpressLRS Controller Acro Flight Runner:** Build Linux `evdev` USB HID ExpressLRS radio driver (`sim/controller/elrs_hid_controller`, `AETR`/`TAER`/`RETA` + `540°/s` Actual-Rates curves + MAVLink `MANUAL_CONTROL`) and live dynamic PX4 `v1.14.3` + Pegasus `6.0` + Isaac Sim `6.0.1` flight launcher (`sim/isaac_pegasus/run_live_px4_acro_sitl.py`, `scripts/run_live_px4_acro_sitl.sh`).
- [x] **Task 4.3 — Tier B1 vs. Tier B2 Canopy-Dropout Benchmark:** Execute causal stereo Kannala-Brandt VIO + Mahalanobis $\chi^2$ NLOS gating benchmark (`sim/benchmark/ar_fpv_tier_b1_b2_benchmark`) across a `2.0 s` (`22 m` @ `410°/s`) tree-canopy transit (`Tier B1` Single-RTK+IMU `1.32 cm` open-sky vs. `Tier B2` Stereo-VIO+RTK `≤ 2.95 cm` across multipath & GNSS blackout).

---

# Phase 2 — Estimator Hardening & Pre-Flight `.glb` Arena Mapping Core (`✅ COMPLETE`)

## Milestone 5 — Counterfactual Flight Blackbox & Estimator/Coaster Stability Hardening (`✅ COMPLETE`)

> [!NOTE]
> Full 18-gate target definitions, counterfactual equations, and Round 1–4 before/after scorecards live in [audit/milestone_5_diagnostics_and_hardening.md](audit/milestone_5_diagnostics_and_hardening.md) and [audit/milestone_5_hardening_audit.md](audit/milestone_5_hardening_audit.md).

- [x] **Task 5.1 — 18-Gate Flight Blackbox & Counterfactual Analyzer (`tools/perf_analyzer/`):** Zero-GPU-readback flight blackbox recorder + `ar_fpv_perf_analyzer --enforce-gates` decomposing error into `> 15 Hz` shake, `0.5–15 Hz` swim, `60 s` drift, spline coverage, `Policy β` coast-exit snap, metric 3D/`Z` RMSE, `1.5–5.0 m` near-field parallax, lever-arm coupling, pipeline lag `Δt_eff`, crash recovery, occlusion IoU, and hover silhouette shimmer.
- [x] **Task 5.2 — Rigid USD Camera Parenting & Hydra Buffer Sync:** Eliminate SITL detached-camera lag (`+27.50 ms → +0.00 ms`, dynamic slip `68.75 px → 1.333 px` RMS).
- [x] **Task 5.3 — 1 kHz Camera-IMU Specific-Force Tail & Complementary EKF Blending:** Cut `> 15 Hz` gate shake (`3.879 px → 0.186 px` RMS) and `23.2 G` crash peak slip (`190.52 px → 1.365 px`) with `100.0%` `ExactCubicSpline` coverage.
- [x] **Task 5.4 — Round 2 Counterfactual Hardening & `8×` MSAA / RGSS Shimmer Closure:** Velocity/lever-arm `PolicyBetaCoaster`, `±16 G` post-shock lockout + landed ZUPT, `8×` MSAA + RGSS `C¹` depth feathering (`3.311% → 0.036–0.081%` live shimmer), and online dual-clock sync (`18/18` live `PX4` corridor gates).
- [x] **Task 5.5 — Round 3–4 Free-3D Aerobatic & Audit Gap Closure:** `Preint-PnP-SO(3)` (`30.4 µs` RMS) + `3D-so(3)-Flow` boardless clock sync, critically-damped ($\zeta = 1.0$) speed-scheduled RTK anchoring, sloped-pad/thermal-drift/blackout covariance propagation (`test_milestone5_hardening_audit_gaps` `10/10`), passing all `18/18` live `PX4` `free3d` & `corridor` gates.

## Milestone M1 — Pre-Flight Geofence Planner & Single-Camera RTK-SfM/MVS `.glb` Reconstructor (`✅ COMPLETE`)

> [!NOTE]
> Full architecture and 4-round counterfactual hardening scorecards (`CF-M1..CF-M6`) live in [arena_mapping_pipeline.md](arena_mapping_pipeline.md) and [audit/arena_mapping_phase1_hardening.md](audit/arena_mapping_phase1_hardening.md).

- [x] **Task M1.1 — Dual-Boundary `RFC 7946 GeoJSON` (`WGS84 ↔ ENU`), `Velocity-in-FOV` & 3-Stage Single-Camera Scout Planner (`tools/arena_mapper/`):** Dual-polygon `Target Arena` + `+6.0 m` auto-buffered `Hard Flight Geofence` (`< 0.01 mm` round-trip, `0` violations), strict `100.0%` 3D `kb4` `Velocity-in-FOV` enforcement (`≤ 45°` crab, `≥ 60 px` border margin, Look-Before-You-Move hover-yaw), 3-stage scout (*Phase 0* Periscope Climb → *Phase 1* Overhead Coarse Scout `CoarseVoxelMap3D` & terrain grid → *Phase 2* Top-Down Carved Oblique within `≤ 480 s` 6S cap), and onboard half-res (`640×360`) RTK Motion-Stereo + gyro-derotated FOE `TTC` 4-state collision avoidance (`test_mapping_collision_avoidance` PASS).
- [x] **Task M1.2 — Single-Camera RTK-Posed Fisheye SfM/MVS Frontend:** Schur-complement `kb4` bundle refinement (`< 0.25 cm / < 0.015°`), tangent-warped `ZNCC` + Ternary Census stereo, specular-glare rejection, and free-space ray bundles.
- [x] **Task M1.3 — Hybrid Cloth/Huber Terrain + 3D Sparse-Block TSDF Mesher & Hausdorff-Guarded QEM `.glb` Decimator:** Preserves `100.0%` hollow under-overhang/canopy flight corridors, eave-hull metallic roof & 4-sided glass-hole completion, Minkowski/TLS thin-pole + skirt-convexity/domed-cap tree refinement, and `≤ 2.2 cm` obstacle Hausdorff QEM decimation (`~214.4k–214.9k` tris).
- [x] **Task M1.4 — Compound Urban-Park Arena, 3 Challenge Obstacle/Terrain Presets & 16-Gate `ar_fpv_mesh_evaluator` Suite:** Hangar, portico overhang, specular glass/`85%`-metallic roof, control tower, poles, 8 trees, sweeping cloud shadows, plus stale-satellite `16.5 m` tall oaks (`CF-M8`), `+6.2 m` (`14°`) hillside + canopy-shadowed `9.5 cm` thin pole (`CF-M9`), and ceiling-blocked cul-de-sac dead-end trap (`CF-M10`).
- [x] **Task M1.5 — `10/10` Counterfactual Suite, Uncached Isaac Sim `6.0.1` `RTX` 3-Stage Scans & Live Scanned-Mesh `PX4` 18-Gate Closure:** `10/10` `CF-M1..CF-M10` (`0.85 cm` synthetic 3-stage RMSE, `2.66 cm` `P99`, `0.9973` Mean IoU, `0` collisions across all challenge courses), `16/16` Isaac `RTX` 3-stage mesh gates (`0.91 cm` RMSE, `2.57 cm` `P99`, `0.9959` Mean IoU), collision-free Isaac `RTX` `--challenge-unmapped-trees` flight (`H_scout = 23.45 m`, `40` carved detours, `min_clear = 0.39 m`), and `18/18` live `PX4` `corridor` & `free3d` flight gates on `scanned_isaac_rtx_arena.glb`.

---

# Phase 3 — Groundstation Platform & Multi-Drone AR Game Modes (`🟢 ACTIVE`)

> [!NOTE]
> Full Groundstation REST/WebSocket contract, `CompositorSessionPool` isolation, ROI CoM plugin benchmarks, COB beacon hardware options, and `IPeerOverlayEffect` / `EgoGameplayOverlayState` schemas are documented in [groundstation_and_multi_drone_ar.md](groundstation_and_multi_drone_ar.md).

## Milestone 6 — 5-Stage Linux Desktop Groundstation & Multi-Pilot Session Engine (`✅ COMPLETE`)

*(Absorbs and completes the former `Parallel Track M — Phase M2` satellite geofence & 3D entity editor.)*

- [x] **Task 6.1 — C++20 Groundstation Daemon (`groundstation/daemon/ar_fpv_gsd`) & Station Setup Probe:** SQLite persistent store (`GroundstationStore`), zero-dependency loopback HTTP/1.1 + RFC 6455 WebSocket (`/ws`) server (`LocalApiServer`), offline tactical/satellite tile cache (`TileCacheService`), and hardware readiness prober (`StationSetupProbe` for `WFB-ng` NICs, `RTK Base` serial/NTRIP, and `DRM` goggle connectors).
- [x] **Task 6.2 — Shared Fleet, Pilot Actual-Rates Memory & OTA CRSF/ELRS Binding Lobby:** `FleetAndPilotManager` + `CrsfElrsBindCodec` supporting shared club/fleet drones, pilot-specific Actual-Rates & accent-color profiles, recommended pilot-to-radio matching, and disarm-interlocked OTA ExpressLRS binding phrases.
- [x] **Task 6.3 — Dual-Boundary Satellite `WGS84 GeoJSON` Geofence Editor & Automated 3-Stage `.glb` Scan Orchestrator:** Interactive Leaflet satellite map dual-polygon authoring (`Target Arena` + auto `+6.0 m` or custom `Hard Flight Geofence`), 3-stage scout altitude / `100%` `Velocity-in-FOV` / 6S reserve preview, and `ScanOrchestrator` driving 3-stage single-camera RTK-SfM/MVS `.glb` arena reconstruction with `coverage_warnings` reporting (`scripts/bootstrap_groundstation_desktop.sh`, `groundstation/app`, Playwright E2E verified).
- [x] **Task 6.4 — 3D `.glb` Scenario Editor & Exposure-Deterministic Entity Animations:** Three.js `.glb` mesh inspection, drag-and-drop virtual race gate/entity authoring with geofence & obstacle clearance validation, and `EntityAnimationSpec` evaluated deterministically at `resolved_t_exp_mid_us`.
- [x] **Task 6.5 — Multi-Drone `6-DoF` Race Timing Engine, `CompositorSessionPool` & Blackbox Vault:** Fair un-contracted `6-DoF` portal plane-crossing timing (`RaceTimingEngine`, sub-frame linear interpolation, split/lap leaderboards), per-pilot `CompositorSessionPool` sharing one arena `.glb` across independent `ArCompositorEngine` goggle outputs, and per-participant H.265+SEI Blackbox Vault archival (`test_groundstation_daemon` `7/7 PASS`).

## Milestone 7 — Multi-Drone Peer Perception & Modular AR Game Modes (`🟢 IN PROGRESS`)

- [x] **Task 7.1 — `1PPS` Peer Trajectory Sync, `.glb` Ray-Occlusion Pre-Gate, 4 ROI CoM Plugins & `3-DoF` Bias-KF (`core/peer_tracker/`):**
  - Per-peer `1PPS`-aligned `PoseRingBuffer(t_exp_mid_us)` eliminating high-speed velocity desync (`< 0.5 px` @ `22 m/s`), flat AABB-BVH `.glb` ray-occlusion pre-gating (`StaticMeshRayOccluder`), and `3-DoF` ray-tangent `PeerBiasKalmanFilter` ($\tau = 8.0\text{ s}$, `99.5%` $\chi^2$ gate, `3.2 cm/frame` cold-lock rate limit).
  - Four decoupled `IRoiCentroidTracker` plugins with single-workgroup zero-copy Vulkan Compute shaders (`RGBA8` & `NV12` CTU-padding-safe `textureSize` UV mapping, `< 0.15 ms` GPU) and deterministic CPU parity (`≤ 0.75 px`): `NullRoiTracker`, `ChrominanceBeaconTracker` (continuous DC COB + `1PPS+FSYNC` frame-alternating strobe), `EgoMotionContrastTracker` (fisheye ray-warped residual × symmetric 4-pair surround blobness CoM), and zero-SDK `9,161`-parameter `MicroHeatmapCnnTracker` (`tools/peer_cnn_trainer/train_micro_quad_cnn.py`, `92.7%` recall, `0.00%` clutter FP).
- [x] **Task 7.2 — Modular `IPeerOverlayEffect` Framework, Continuous Spline Airplane Contrail & 2-Drone Isaac `RTX` SITL Closure:**
  - Premultiplied translucent Vulkan Multiview subpass (`mv_translucent_ar_pipe`, `ONE, ONE_MINUS_SRC_ALPHA`, `depthTestEnable = VK_TRUE`, `depthWriteEnable = VK_FALSE`) + decoupled `IPeerOverlayEffect` pipeline & `EgoGameplayOverlayState` (ammo, cooldowns, energy, RC trigger, and per-peer `allow_trail` / `allow_reticle` / `targetable` / `lock_state` / `lock_progress_01` directives).
  - Built-in `RibbonTrailOverlayEffect` (continuous `C¹` Catmull-Rom spline **Airplane Contrail**: tight `0.055 m` dense core expanding via $u^{0.52}$ to `0.42 m` outer skirt / `~0.23 m` FWHM max width with quartic $(1 - s^2)^2$ soft-feathered edges), `DistantDiamondReticleEffect`, and ammo/occlusion-gated `LockAcquisitionOverlayEffect`, plus live `GET/PATCH /api/v1/race/peer_graphics` & `PUT /api/v1/race/gameplay_overlay` daemon endpoints.
  - Verified across `14/14` CTest suites and **all 4 tracker modes** in 2-drone NVIDIA Isaac Sim `6.0.1` (`RTX - Real-Time`) SITL (`scripts/run_multi_drone_sitl_validation.sh` @ `406.2°/s` snap-rolls with `15.5 cm` rival RTK multipath): **`1.632 px` RMS** (`chrominance_beacon`), **`2.559 px` RMS** (`micro_heatmap_cnn` unlit), **`3.021 px` RMS** (`ego_motion_contrast` unlit), and **`3.106 px` RMS** (`chrominance_strobe`) vs. `~23.9 px` unfused RTK, with **`0.165–0.282 px` RMS** `> 15 Hz` shake (`≤ 0.45 px` budget).
- [ ] **Task 7.3 — Battle Mode Rules & Authoritative Lock-On Combat Engine (`📍 NEXT SOFTWARE TASK`):**
  - Build `BattleModeEngine` alongside `RaceTimingEngine` consuming `CompositorSessionPool::get_drone_resolved_peer_targets()` (`boresight_angle_rad`, `range_m`, `occluded_by_static_mesh`, `fused_com_enu_m`) at `60–120 Hz` to drive authoritative aim-cone lock timers (`kCandidate → kAcquiring → kLocked`), `.glb` line-of-sight lock breaks (`kOccludedHold`), ammo deduction & reload/cooldown rules, ExpressLRS aux-switch trigger binding, hit/shield/respawn scoring, Blackbox combat event logging, and a 2-drone dogfight SITL validation scenario.
- [ ] **Task 7.4 — Groundstation Desktop UI Peer Graphics & Battle Mode Controls:**
  - Expose scenario & live race/battle toggles (`trail_enabled`, `distant_reticle_enabled`, contrail duration/width, `tracker_mode`, COB color/strobe preset, and Battle Mode ammo/cooldown/lock-cone rules) in `groundstation/app`.

---

# Phase 4 — Custom Hardware Fabrication & Physical Field Bring-Up (`🔧 PARALLEL TRACK`)

## Milestone 8 — Custom Airframe Carrier PCB, Opto-Mechanical CAD & Ground Mast Fabrication (`✅ DESIGN COMPLETE / FAB-READY`)

- [x] **Task 8.1 — Rev 0.3 4-Layer Orange Pi CM5 Carrier PCB & Breakaway `ICM-42688-P` SPI IMU Panel (`hardware/kicad/`, `hardware/jlcpcb_submission/`):** Dual MIPI CSI (`J_CAM1` primary + `J_CAM2` North stereo expansion), hardware FSYNC trigger routing, `500 mA` `RT9013-33GB` LDO, standard `≥ 0.30 mm` JLCPCB drills, rigid camera-housing breakaway LGA-14 `ICM-42688-P` SPI IMU tab, `48`-gate automated DFM/ERC/DRC/CPL validator (`hardware/tests/`), and complete Gerber/drill/BOM/CPL JLCPCB submission packet.
- [x] **Task 8.2 — Rigid Camera-IMU Nose Housings & AOS 5 V5.1 Mezzanine Mount (`hardware/camera_imu_nose_assembly/`, `hardware/cm5_carrier/`):** CNC aluminum and 3D-printable (`3MF`/`.step`) `Arducam B0429` (`AR0234CS`) + `ICM-42688-P` co-mounted nose housings, AOS 5 V5.1 3D mezzanine carrier mount + `M2.5` spacers, and exploded assembly schematics ([hardware/README.md](../hardware/README.md)).
- [x] **Task 8.3 — Portable Ground RTK / `WFB-ng` Mast CAD & Finalized Fleet BOM (`hardware/ground_mast/`, [hardware/physical_drone_bom.md](../hardware/physical_drone_bom.md)):** Surveyed portable RTK Base + `WFB-ng` antenna mast mechanicals, fastener guide, and single-camera `~85.7 g` (`RK3588S` CM5 + `B0429` + `ICM-42688-P` + `WitMotion WTRTK-M20`) physical BOM.

## Milestone 9 — Embedded CM5 Bring-Up, `WFB-ng` RF Link & Outdoor Multi-Drone Field Flight (`⬜ NEXT PHYSICAL TRACK`)

- [ ] **Task 9.1 — Benchtop CM5 Hardware FSYNC Camera-IMU Bring-Up, `Kalibr` & Optional COB Beacons:** Validate `120 Hz` `AR0234CS` MIPI CSI capture + housing-bolted `ICM-42688-P` SPI IMU FSYNC trigger (`|Δt_sync| ≤ 0.2 ms`), run `Kalibr` `kb4` + camera-IMU extrinsics calibration, and optionally wire `Electric Magenta` / `Cyan` analog-DC or `1PPS+FSYNC`-strobed COB arm cuffs.
- [ ] **Task 9.2 — `WFB-ng` Raw Wi-Fi Video Downlink & `100 Hz` `1PPS` Peer RTK Telemetry Mesh:** Integrate `RTL8812AU/EU` `k=8, n=12` FEC H.265+SEI video injection and low-latency `1PPS`-stamped peer `ENU` pose/velocity telemetry broadcast into `ar_fpv_gsd`.
- [ ] **Task 9.3 — Onboard CM5 Mapping Logger, `< 30 ms` Photon Audit & Outdoor 2-Drone AR Flight:** Deploy embedded CM5 keyframe+SEI mapping capture (`< 2.5 min` field `.glb` turnaround on the RTX ground station, completing former `Phase M3`), execute outdoor Pad Origin Ritual, verify `≤ 30 ms` glass-to-glass latency via high-speed LED/photodiode audit, and fly live 2-drone outdoor AR Race & Battle sessions.

---

# Phase 5 — Optional Post-Field Hardware Expansions (`⬜ CONTINGENT`)

- [ ] **Expansion 5.1 — `J_CAM2` Dual-Fisheye Stereo `OpenVINS` Upgrade:** Populate the carrier PCB's `J_CAM2` auxiliary CSI1 port for dense-canopy GNSS-blackout resilience (`Tier B2` stereo VIO).
- [ ] **Expansion 5.2 — Handheld / Pod LiDAR `.glb` Frontend Adapter (`Livox Mid-360` + RTK Rover):** Drop-in `FAST-LIO2` `OrientedPointCloudEnu` importer feeding `Milestone M1`'s TSDF + Hausdorff-QEM `.glb` backend for extreme indoor/glass/gale-foliage sites (former `Phase M4`).
