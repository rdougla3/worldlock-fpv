# Phase 3 Architecture — Groundstation Operations Suite & Multi-Drone AR Game Modes

> [!IMPORTANT]
> **Scope & Governance:**
> This document provides the technical reference for **Phase 3 (`Milestones 6 & 7`)** in [milestone_tasks.md](milestone_tasks.md):
> - **Milestone 6 (`groundstation/`):** The 5-stage Linux Desktop Groundstation (`ar_fpv_gsd` C++20 daemon + React/TypeScript/Three.js/Leaflet app), shared fleet & OTA ExpressLRS binding lobby, satellite `GeoJSON` geofence & `.glb` scan orchestrator, 3D scenario editor, multi-pilot `CompositorSessionPool`, `6-DoF` race timing engine, and Blackbox Vault.
> - **Milestone 7 (`core/peer_tracker/`):** Multi-drone `1PPS` trajectory alignment, `.glb` static-mesh ray-occlusion pre-gating, the 4 pluggable zero-copy Vulkan Compute / CPU `IRoiCentroidTracker` backends, the `3-DoF` ray-tangent `PeerBiasKalmanFilter`, continuous `C¹` spline **Airplane Contrails**, distant diamond reticles, and the `IPeerOverlayEffect` + `EgoGameplayOverlayState` framework powering Racing and Battle Mode.

---

## 1. 5-Stage Groundstation Architecture (`Milestone 6`)

```mermaid
flowchart TD
  UI["groundstation/app\n(5-Stage React + Three.js + Leaflet Desktop UI)"] <-->|"Loopback HTTP/1.1 + RFC 6455 /ws"| API["LocalApiServer\n(groundstation/daemon/ipc)"]
  API --> Probe["Stage 1: StationSetupProbe &\nOffline TileCacheService"]
  API --> Fleet["Stage 2: FleetAndPilotManager &\nCrsfElrsBindCodec (OTA Bind)"]
  API --> Scan["Stage 3 & 4: ScanOrchestrator\n(GeoJSON Geofence -> .glb -> Scenario Validator)"]
  API --> Race["Stage 5: RaceTimingEngine\n(Fair 6-DoF Portal Timing & Blackbox Vault)"]
  Race --> Pool["CompositorSessionPool\n(1 Shared .glb + N Isolated Pilot AR Sessions)"]
  DB[("SQLite Store\nGroundstationStore")] <--> API
```

### 1.1 Stage Breakdown (`groundstation/daemon/` & `groundstation/app/`)
1. **Stage 1 — Station Hardware Readiness & Offline Map Cache:**
   - `StationSetupProbe` audits `WFB-ng` monitor-mode Wi-Fi NICs, surveyed `RTK Base` serial/NTRIP links, and direct-scanout `DRM/KMS` goggle connectors (`GET /api/v1/setup/probe`, `GET/PUT /api/v1/setup/settings`).
   - `TileCacheService` caches satellite/tactical slippy-map tiles locally on disk (`GET /api/v1/tiles/{provider}/{z}/{x}/{y}`) for zero-internet field operation.
2. **Stage 2 — Shared Fleet, Pilot Actual-Rates Memory & OTA ExpressLRS Binding:**
   - `GroundstationStore` + `FleetAndPilotManager` decouple **physical airframes**, **ExpressLRS radios**, and **pilot profiles** (each storing Actual-Rates curves and a `#RRGGBB` team/trail accent color), resolving recommended pilot-to-drone pairings from historical session memory.
   - `CrsfElrsBindCodec` constructs CRC8-validated CRSF OTA binding-phrase packets gated by a strict disarm safety interlock (`POST /api/v1/fleet/bind`).
3. **Stage 3 — Satellite `WGS84 GeoJSON` Geofence & 3D `.glb` Scan Orchestrator *(absorbs former `Phase M2`)*:**
   - Interactive Leaflet polygon geofence authoring anchored to the surveyed Launch Pad `WGS84` RTK datum, 6S tame oblique trajectory & battery preview, and one-click `.glb` reconstruction via `ScanOrchestrator` wrapping `tools/arena_mapper/`.
4. **Stage 4 — 3D `.glb` Scenario Editor & Exposure-Deterministic Entity Animations:**
   - Three.js `.glb` arena mesh viewer + virtual gate/entity placement (`POST /api/v1/scenarios/validate` checks geofence inclusion and obstacle clearances).
   - `EntityAnimationSpec` evaluates virtual entity motion deterministically as a pure function of `resolved_t_exp_mid_us` (never wall-clock render arrival time), enforcing a ground-clearance safety floor.
5. **Stage 5 — Multi-Drone `6-DoF` Race Timing, `CompositorSessionPool` & Blackbox Vault:**
   - **Fair Hitbox Contract:** `RaceTimingEngine` evaluates gate clears against canonical **un-contracted** `6-DoF` portal polygons using sub-frame linear segment intersection (`t_cross_us`), independent of visual occlusion feathering.
   - **Per-Pilot Session Isolation (`CompositorSessionPool`):** Shares a single arena `.glb` `StaticMeshOcclusionProvider` in memory while giving each participating drone its own `ArCompositorEngine`, `PolicyBetaCoaster`, next-target-gate highlight state, `PeerSwarmOverlayManager` (`ego_drone_id` self-exclusion), and `EgoGameplayOverlayState`.
   - **Blackbox Vault:** Records per-pilot Annex-B H.265 + `116 B` `PREFIX_SEI_NUT` streams, telemetry CSVs, and post-session `ar_fpv_perf_analyzer` JSON reports.

---

## 2. Multi-Drone Peer Tracking & `3-DoF` Bias-Kalman Architecture (`Milestone 7.1`)

### 2.1 Why Hybrid `1PPS` Trajectory Lookup + ROI CV + Bias-KF?
At `25–35 m/s` relative closing speeds, unsynchronized telemetry streams cause **time-desync error** ($\mathbf{v}_{\text{peer}}\,\Delta t \approx 1\text{ m}$ per `33 ms`), while tree-canopy GNSS multipath causes slowly varying **`5–25 cm` spatial datum bias** (`15–30 px` visual detachment at close range). Conversely, full-frame unconstrained CV suffers foliage/glint false positives and `O(W × H)` compute cost.

`PeerSwarmOverlayManager` ([peer_swarm_overlay_manager.hpp](../core/peer_tracker/peer_swarm_overlay_manager.hpp)) solves both cleanly:
1. **Temporal Alignment (`1PPS` `PoseRingBuffer`):** Peer drones stamp `100 Hz` fused `ENU` pose + velocity on the shared GNSS `1PPS` clock (`< 1 ms` skew). The ground compositor queries `peer_pose_ring.query_pose_at(ego_t_exp_mid_us)` via `C¹` cubic Hermite interpolation (`< 0.5 px` velocity desync at `22 m/s`).
2. **Pre-CV `.glb` Ray-Occlusion Gate & Dynamic `3σ` ROI ([roi_projector_and_occlusion_gate.cpp](../core/peer_tracker/roi_projector_and_occlusion_gate.cpp)):**
   - Projects the peer prior into the ego Kannala-Brandt fisheye frame, sizing a tight `48×48` to `192×192` ROI window from combined ego + peer `3σ` uncertainty.
   - Casts a line-of-sight ray against a flat AABB-BVH over the arena `.glb` mesh (`StaticMeshRayOccluder`). If `r_mesh + margin < r_peer`, CV is **skipped immediately** (`0` false-positive tree snaps!).
3. **Pluggable `IRoiCentroidTracker` Backends (Zero-Copy Single-Workgroup Vulkan Compute + CPU Parity):**
   - Dispatched via `VulkanRoiComputeDispatcher` (`16×16 = 256` threads, `< 0.03–0.15 ms` GPU, `textureSize` UV normalization for HEVC `1280×736` CTU-padded DPB `VkImage` surfaces):

| Plugin (`PeerTrackerMode`) | Hardware Needed | Algorithm Summary | 2-Drone Isaac `RTX` SITL (`406°/s`, `15.5 cm` Multipath) |
| :--- | :--- | :--- | :--- |
| **`chrominance_beacon`** | Continuous DC `Electric Magenta` / `Cyan` COB cuffs (`~14 g`, `~3.8 W`) | Narrowband BT.709 `(Cb, Cr)` axis projection + specular white sun-glint rejection (`Y >= 0.96`, low chroma). | **`1.632 px` RMS** CoM slip (vs. `23.88 px` unfused), **`0.165 px`** `> 15 Hz` shake |
| **`micro_heatmap_cnn`** | **None (unlit carbon quad)** | Zero-SDK `9,161`-param (`36.6 KB`) `64×64 -> 16×16` Conv/SiLU CoM keypoint net (`roi_micro_heatmap_cnn.comp`, `92.7%` recall, `0.00%` clutter FP). | **`2.559 px` RMS** CoM slip (vs. `24.21 px` unfused), **`0.206 px`** `> 15 Hz` shake |
| **`ego_motion_contrast`** | **None (unlit carbon quad)** | Fisheye ray-warped ego-rotation residual $R_{\text{cam}}(t_{k-1} \leftarrow t_k)$ × symmetric 4-pair opposite-axis surround blobness CoM. | **`3.021 px` RMS** CoM slip (vs. `23.76 px` unfused), **`0.173 px`** `> 15 Hz` shake |
| **`chrominance_strobe`** | `1PPS + FSYNC` even/odd strobed COB cuffs (`~18 W` peak @ `15%` duty) | Ego-rotation-warped differential frame subtraction gated by narrowband ON-frame chrominance (`45+ m` effective range). | **`3.106 px` RMS** CoM slip (vs. `23.39 px` unfused), **`0.282 px`** `> 15 Hz` shake |
| **`null_rtk`** | None (`1PPS` RTK+IMU only) | Pure `PoseRingBuffer(t_exp_mid_us)` lookup (`0.00 ms` CV; automatic fallback beyond `max_cv_range_m = 30 m`). | Baseline fallback beyond `25–30 m` |

4. **`3-DoF` Ray-Tangent `PeerBiasKalmanFilter` ([peer_bias_kalman_filter.cpp](../core/peer_tracker/peer_bias_kalman_filter.cpp)):**
   - Filters only the slowly varying world-space offset $\mathbf{b}_{\text{peer}} \in \mathbb{R}^3$ ($\tau_{\text{hold}} = 8.0\text{ s}$, retaining `> 94%` of learned bias across a `0.5 s` tree fly-behind) in the `2×3` tangent plane orthogonal to the viewing ray, with a `2-DoF` `99.5%` $\chi^2$ (`10.60`) outlier gate and a `3.2 cm/frame` smooth cold-lock glide.

---

## 3. Modular `IPeerOverlayEffect` Pipeline, Airplane Contrails & Battle Mode Seam (`Milestone 7.2`)

### 3.1 Three-Layer Separation (Perception → Gameplay Authority → Visual Effects)

```mermaid
flowchart LR
  Mgr["PeerSwarmOverlayManager\n(Perception & Bias-KF)"] -->|"ResolvedPeerTargetView\n(fused_com_enu_m, range_m,\nboresight_angle_rad, occluded)"| FX["Registered IPeerOverlayEffect Plugins\n1. RibbonTrailOverlayEffect\n2. DistantDiamondReticleEffect\n3. LockAcquisitionOverlayEffect\n4. Custom Game-Mode Effects"]
  GP["EgoGameplayOverlayState\n(ammo_remaining, cooldown_s,\ntrigger_active, peer_directives)"] --> FX
  FX -->|"Shared DepthSortedPeerQuad\nGlobal Far-to-Near Sort"| Sub["mv_translucent_ar_pipe\n(ONE, ONE_MINUS_SRC_ALPHA\ndepthTest=ON, depthWrite=OFF)"]
```

1. **Continuous `C¹` Spline Airplane Contrail (`RibbonTrailOverlayEffect`):**
   - Evaluates dense (`90 Hz` default + automatic `C¹` Catmull-Rom subdivision) historical knots blended with $C^1$ Hermite elastic head weighting $w(\Delta\tau)$ so the trail tip stays pinned to the rival drone's CoM without kinking historical wake curves.
   - Uses parallel-transported per-knot mitered transverse normals and shared ring vertices (`0.000 mm` seam gap/overlap) with a **6-strip quartic $(1 - s^2)^2$ transverse vapor bell profile** (`alpha = 0` at `s = ±1.0`).
   - **Turbulent Wake Expansion & Dissipation:** Starts tight and dense at the drone's CoM (`trail_head_width_m = 0.055 m`, `~3 cm` FWHM, `trail_max_alpha = 0.90` with a hot-core centerline) and smoothly widens via $w(u) = w_{\text{head}} + (w_{\text{tail}} - w_{\text{head}})\,u^{0.52}$ up to `trail_tail_width_m = 0.42 m` (`~0.23 m` perceived FWHM max plume width) while dissipating via $\alpha(u) = \alpha_{\max}(1 - u)^{1.70}$.
2. **Distant Diamond Target Indicator (`DistantDiamondReticleEffect`):**
   - Independently toggleable (`distant_reticle_enabled`); smoothly fades in across `[reticle_fade_in_start_m, reticle_fade_in_full_m]` (`14–20 m` default) and depth-occludes behind `.glb` trees/buildings.
3. **Battle-Mode-Ready Lock-Acquisition Effect (`LockAcquisitionOverlayEffect`) & `EgoGameplayOverlayState`:**
   - Completely inert (`0` quads) during standard racing (`lock_state == kNone`).
   - Driven by authoritative Ground Station gameplay state (`EgoGameplayOverlayState` in [peer_drone_tracker.hpp](../include/ar_fpv/peer_drone_tracker.hpp)):
     - **Resource Gates:** `ammo_remaining` (`-1` = unlimited, `0` = depleted, `> 0` = charges remaining), `cooldown_remaining_s`, `resource_energy_01`, and `ability_trigger_active`.
     - **Per-Peer Directives (`peer_directives[peer_id]`):** `allow_trail`, `allow_reticle`, `targetable` (`false` for teammates/respawning/shielded drones), `lock_state` (`none`, `candidate`, `acquiring`, `locked`, `occluded_hold`, `depleted_or_cooldown`), `lock_progress_01`, and extensible `custom_state` JSON.
     - **Physical `.glb` Line-of-Sight Gate:** Automatically suppresses active seeker brackets whenever `occluded_by_static_mesh == true` (unless the rule engine commands a brief `kOccludedHold` grace window).

### 3.2 Live Daemon Control Endpoints (`ar_fpv_gsd`)
- **`GET` / `PATCH /api/v1/race/peer_graphics`**: Live partial patch of `PeerGraphicsConfig` (e.g. `{"trail_enabled": true, "distant_reticle_enabled": false}`) across all active pilot sessions without resetting `PoseRingBuffer` or `PeerBiasKalmanFilter` state; broadcasts `peer_graphics_updated` over `/ws`.
- **`PUT /api/v1/race/gameplay_overlay`**: Updates a pilot session's `EgoGameplayOverlayState` (ammo, cooldowns, trigger, per-peer `lock_state` / `lock_progress_01` / `targetable`) and returns the latest `resolved_targets` (`boresight_angle_deg`, `range_m`, `occluded_by_static_mesh`, `fused_com_enu_m`) for closed-loop game-mode engines.
