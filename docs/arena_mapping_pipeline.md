# Pre-Flight Arena Mapping Pipeline — Architecture, Geofencing & Single-Camera RTK-SfM/MVS Plan

> [!IMPORTANT]
> **Parallel Track Governance:**
> This document governs **Parallel Track M** (referenced in [milestone_tasks.md](milestone_tasks.md)), a dedicated multi-stage development effort delivering the pre-flight arena mapping flight planner, geofence/frontend contract, single-camera RTK-posed fisheye SfM/MVS reconstruction pipeline, error-bounded `.glb` decimator, mesh-vs-environment accuracy suite, and live scanned-mesh flight validation.
> - Normative runtime wire, coordinate-frame (`ENU` / `FLU` / `RDF`), and Vulkan rendering contracts remain in [ar_fpv_source_of_truth.md](ar_fpv_source_of_truth.md).
> - Phase 2 live flight stability and occlusion acceptance gates (`18/18` `--enforce-gates`) remain defined in [audit/milestone_5_diagnostics_and_hardening.md](audit/milestone_5_diagnostics_and_hardening.md).
> - Every iterative hardening round on this track produces an archived counterfactual diagnostic document recording isolated failure evidence, code fixes, and before/after metric closure — see **[audit/arena_mapping_phase1_hardening.md](audit/arena_mapping_phase1_hardening.md)** for the full `Phase M1` 4-round counterfactual evidence & live `PX4` closure report.

---

## 1. Objectives, Operational Envelope & Design Decisions

### 1.1 Why a Dedicated Multi-Stage Mapping Track?
In `ar_fpv` v1 (`Option B` ground compositing + `Tier 1` static Z-buffer occlusion), virtual race gates, waypoints, and geofence curtains rely on a pre-scanned local-`ENU` `.glb` mesh rendered depth-only (`colorWriteMask = 0`) into the 4-face `2×2` tilted-frustum `VK_KHR_multiview` FBO. Earlier milestones synthesized that `.glb` directly from known simulator primitives ([outdoor_arena_builder.py](../sim/isaac_pegasus/outdoor_arena_builder.py)). Operating at real outdoor sites requires an end-to-end workflow that:

1. **Accepts a user-defined Geofence Boundary** (authored in `WGS84` `[lon, lat]` `GeoJSON` from a Google Maps satellite frontend or in local `ENU` meters, paired with an altitude ceiling and Launch Pad `(0, 0, 0)` datum).
2. **Plans a safe, tame, non-acrobatic mapping pass** within a realistic **6–8 minute (`360–480 s`) 5" 6S LiPo endurance envelope** that respects the fixed **`+28°` uptilted `140°` fisheye camera's** optical footprint.
3. **Reconstructs a metric-accurate 3D `.glb` arena mesh using Single-Camera RTK-Posed Fisheye SfM/MVS**—surviving real-world photogrammetry hazards including **dynamic cloud/sun lighting**, **reflective/specular glass and metal surfaces**, **low-texture concrete and uniform grass**, **3D building overhangs**, and **thin poles/tree trunks**—without adding a `265+ g` airborne LiDAR to the 5" airframe.
4. **Exposes a Sensor-Agnostic `Local ENU Oriented Point Cloud + Ray Bundle` Seam** so future handheld/pod LiDAR (`FAST-LIO2`) or Tier B2 stereo depth can plug directly into the identical surface reconstructor and Hausdorff-bounded `.glb` decimator with zero downstream changes.
5. **Exports Frontend-Compatible Artifacts** (`ENU_meters` `.glb` + `arena_manifest.json` carrying `WGS84 ↔ ENU` datum metadata and geofence polygon) so the same web/satellite frontend can overlay the 3D scanned mesh on Google Maps and place virtual gates or tactical entities inside the geofence.

---

## 2. Multi-Stage Parallel Roadmap (`Phases M1 – M4`)

| Phase | Scope & Deliverables | Exit Gate |
| :--- | :--- | :--- |
| **`Phase M1`** *(✅ Complete — Hardened with 3-Stage Single-Camera Scout & Active Collision Avoidance)* | **Dual-Boundary Geofence, 3-Stage Scout, Velocity-in-FOV + Onboard TTC Avoidance, Single-Cam RTK-SfM/MVS Core & Scanned-Mesh PX4 Closure:**<br>- `M1.1`: Dual-boundary `RFC 7946 GeoJSON` (`Target Arena` + `+6.0 m` auto-buffered `Hard Flight Geofence`, `WGS84 ↔ ECEF ↔ Local ENU`), **100% `Velocity-in-FOV` rule** (`|\psi_{\text{cam}} - \psi_{\text{vel}}| \le 45^\circ$, $\theta_{\text{vel}} \le 48^\circ$, `≥ 60 px` sensor margin, Look-Before-You-Move hover-yaw), and **3-Stage Single-Camera Scout** (*Phase 0* Helical Periscope Climb over `(0,0)` auto-locking $H_{\text{scout}} = H_{\text{tallest}} + 3.8\text{ m}$ → *Phase 1* Overhead Coarse Scout populating `0.35 m` `CoarseVoxelMap3D` & `1.40 m` terrain grid $z_{\text{gnd}}(x,y)$ → *Phase 2* Top-Down Carved Multi-Tier Oblique scan within `480 s` 6S LiPo endurance cap).<br>- `M1.1b`: **Onboard Half-Res (`640×360`) RTK Motion-Stereo + Gyro-Derotated FOE `TTC` Braking & 4-State Safe Avoidance Policy** (`kNominalCruise` → `kHardBrakeHold` → `kLookBeforeMoveDetour` → `kVerifiedTubeBacktrackOrRtl` with `coverage_warnings`).<br>- `M1.2`: No-cheat Single-Camera RTK-Posed Fisheye SfM/MVS frontend (Schur-complement bundle refinement, tangent-warped `ZNCC`/Census stereo, specular/multi-view consistency & free-space ray carving).<br>- `M1.3`: Cloth + inverse-range bilateral Huber terrain separator + 3D sparse-block volumetric TSDF + eave-hull/planar glass completion + Minkowski/TLS narrow-arc pole & skirt-convexity/dome-cap tree refinement + Hausdorff-guarded QEM `.glb` decimator (`214.4k–214.9k` tris, `2.57–2.66 cm ≤ 3.0 cm` obstacle `P99` Hausdorff).<br>- `M1.4`: Compound Urban-Park USD/RTX test arena + 3 stale-satellite / steep-hillside / cul-de-sac challenge presets + `ar_fpv_mesh_evaluator` 16-gate geometric accuracy suite.<br>- `M1.5`: Counterfactual hardening (`10/10` `CF-M1..CF-M10`), uncached Isaac Sim `6.0.1` (`RTX - Real-Time`) standard (`16/16` mesh gates: `0.91 cm` RMSE, `2.57 cm` `P99`, `0.9959` Mean IoU) & `--challenge-unmapped-trees` (`16.5 m` oaks, `H_scout = 23.45 m`, `0` collisions) captures + live `PX4 v1.14.3` `EKF2` `fpv5_6s` `corridor` & `free3d` `18/18` Phase 2 closure. | `16/16` CTest, `10/10` `CF-M1..CF-M10`, `16/16` Synthetic & `RTX` Mesh-vs-GT gates, `--challenge-unmapped-trees` `RTX` collision-free scan, and `18/18` Live `PX4` Phase 2 gates (**VERIFIED**). |
| **`Phase M2`** *(✅ Complete — Integrated into Phase 3 / Milestone 6 Groundstation Suite)* | **Interactive Satellite Map, Dual-Boundary Geofence & 3D Entity Placement Frontend (`groundstation/`):**<br>- Delivered in `groundstation/daemon` (`ar_fpv_gsd`) + `groundstation/app` (Stages 3 & 4): interactive Leaflet/offline-cached satellite `WGS84 GeoJSON` dual-polygon editor (`Target Arena` + auto `+6.0 m` or custom `Hard Flight Geofence`), 3-stage trajectory, `Scout Alt`, `Vel-in-FOV %`, & 6S battery preview, automated `.glb` scan orchestrator surfacing `coverage_warnings`, Three.js `.glb` mesh inspection, and 3D virtual gate authoring. | Zero-CLI dual-boundary geofence-to-gate authoring, Playwright E2E, & SQLite/manifest round-trip (**VERIFIED** — `test_groundstation_daemon`). |
| **`Phase M3`** *(Tracked under Phase 4 / Milestone 9.3)* | **Embedded Airframe FSYNC Mapping Capture & Fast Field Turnaround:**<br>- Lightweight keyframe + `FramePoseHeader` (`t_exp_mid_us`, `RTK_FIXED`, `ICM-42688-P` attitude) capture logger on `RK3588S`/CM5 + Wi-Fi offload / SD ingest.<br>- CUDA-accelerated dense stereo & TSDF kernel tuning on the Ubuntu 24.04 RTX ground station targeting `< 2.5 min` post-landing `.glb` turnaround. | `< 150 s` post-flight compute on `400–900` `1080p`/`720p` keyframes. |
| **`Phase M4`** *(Optional Post-Phase-4 Expansion)* | **Optional Handheld / Pod LiDAR Frontend Adapter (`Livox Mid-360` + RTK Rover):**<br>- Drop-in `PointCloudEnu` importer for 2-minute walk-through `FAST-LIO2` + RTK scans at extreme indoor glass/dark or gale-force foliage sites, feeding `Phase M1`'s exact Backend B TSDF + QEM `.glb` decimator. | Identical `.glb` & `ar_fpv_mesh_evaluator` compliance without touching Backend B or runtime C++. |

---

## 3. Technical Architecture (`Phase M1`)

```mermaid
flowchart TD
    subgraph FrontendUI["Future Satellite Map & Entity Frontend Contract (GeoJSON + Manifest)"]
        GF["Geofence Polygon (RFC 7946 GeoJSON WGS84 or Local ENU)\n+ Pad WGS84 Datum + Alt Floor/Ceiling"]
    end

    subgraph Planner["M1.1: Geofence & 6-8 Min 6S Tame Mapping Planner"]
        GF -->|"WGS84 <-> ECEF <-> ENU\nSafety Inset Polygon"| Traj["Multi-Tier Oblique + Cross-Grid Trajectory\n(v = 4.5-6.5 m/s, T <= 360-480 s, Bank <= 22 deg)\nCompensates +28 deg Fixed FPV Uptilt"]
    end

    subgraph Capture["No-Cheat Single-Camera Mapping Capture (Isaac RTX / Air Unit)"]
        Traj -->|"Tame Flight"| Frames["FSYNC Global-Shutter Fisheye Keyframes (kb4)\n+ Noisy RTK-Fixed / IMU FramePoseHeader (No GT!)"]
    end

    subgraph FrontendA["M1.2: Frontend A — Single-Cam RTK-Posed Fisheye SfM / MVS"]
        Frames --> BA["Epipolar Ray Feature Matching &\nRTK-Prior Huber Pose Bundle Refinement"]
        BA --> MVS["kb4 Unit-Ray Multi-View Plane/Depth Sweep\n(Zero-Mean ZNCC + Census — Cloud/Exposure Invariant)"]
        MVS --> Filter["Specular Glare Rejection + >=3-View Geometric\nDepth/Normal Consistency + Free-Space Ray Bundle"]
    end

    subgraph Seam["Canonical Sensor-Agnostic Seam"]
        Filter --> Cloud["OrientedPointCloudEnu + FreeSpaceRaysEnu\n(Also accepts future Tier B2 Stereo or Phase M4 LiDAR)"]
    end

    subgraph BackendB["M1.3: Backend B — Hybrid Ground/3D-TSDF Mesher & Hausdorff QEM Decimator"]
        Cloud --> Ground["Cloth / Huber-Regularized Terrain Grid\n(Suppresses Turf/Asphalt Noise & Shadow Ridges)"]
        Cloud --> TSDF["3D Sparse-Block Volumetric TSDF + Ray Carving\n+ Planar Facade Glass/Specular Hole Completion"]
        Ground --> Stitch["Watertight Ground + 3D Building/Overhang/Tree Mesh\n(Clipped to Geofence + 1.0 m Pad Exclusion)"]
        TSDF --> Stitch
        Stitch --> QEM["Silhouette-Weighted QEM + Explicit <= 2.5 cm\nObstacle Hausdorff Guard -> ENU_meters .glb (50k-250k tris)"]
    end

    QEM --> Eval["M1.4: ar_fpv_mesh_evaluator\n(Hausdorff, Chamfer, Recall, Terrain Z, 32-View IoU)"]
    QEM --> Flight["M1.5: Live PX4 v1.14.3 EKF2 fpv5_6s Flight\n+ ar_fpv_perf_analyzer (18/18 Phase 2 Gates)"]
```

### 3.1 Dual-Boundary Geofence Coordinate Contract (`Target Arena` + `Hard Flight Geofence`, `WGS84 GeoJSON ↔ Local ENU`)
To wire directly into a Google Maps satellite frontend while separating the inner `.glb` race-reconstruction zone from the outer legal/safety flight airspace:
- **Datum Anchor (`pad_origin_wgs84`):** Surveyed portable RTK Base / Launch Pad origin $(\phi_0, \lambda_0, h_0)$ in WGS-84 geodetic degrees and ellipsoidal height (`m`).
- **Exact Ellipsoidal Conversion:** Converts $(\phi, \lambda, h) \leftrightarrow \mathbf{p}_{\text{ECEF}}$ (`a = 6378137.0 m`, $f = 1 / 298.257223563$) and rotates via the exact local tangent plane matrix $R_{\text{ENU}\leftarrow\text{ECEF}}(\phi_0, \lambda_0)$ to local `ENU` meters (`< 0.01 mm` round-trip error across `10 km`).
- **Dual-Polygon Airspace Separation:**
  1. **`Target Arena` (`target_arena`):** Inner polygon defining the `.glb` mesh clip boundary and valid virtual-gate authoring zone.
  2. **`Hard Flight Geofence` (`outer_geofence`):** Outer legal & physical keep-in airspace wall + altitude ceiling $H_{\max}$. Neither planned 3-stage scout passes nor reactive avoidance detours may ever cross `Hard Flight Geofence`. When the operator draws only **1 polygon** in the Groundstation (`ArenaScanView.tsx` / `ScanOrchestrator`), `ArenaGeofence::set_from_target_arena_with_outer_buffer` automatically expands **`+6.0 m`** outward (`miter_limit = 2.4`) to form and visualize the `Hard Flight Geofence`, while preserving 100% backward compatibility with legacy single-polygon `GeoJSON` files.

### 3.2 Fixed `+28°` FPV Uptilt Optics, `Velocity-in-FOV` Rule, 3-Stage Single-Camera Scout & Active Collision Avoidance
A racing/freestyle 5" quad carries a **single** fixed forward camera pitched **`+28°` upward** (`140°` fisheye, `±70°` HFOV, `~±44°` VFOV at `16:9`)—no secondary `J_CAM2` camera or airborne LiDAR is required.
- **Why Naive High-Altitude Nadir Lawnmowers & Blind Lateral Crabbing Fail:** Flying wings-level at `5 m/s` leaves the optical axis `+23°` *above* the horizon (`~-21°` lower sensor edge), creating a blind cone beneath the airframe; conversely, legacy `~83°` sideways perimeter crabbing moves the velocity vector outside the active camera frustum (`82%` blind translation), making single-camera forward obstacle detection impossible when satellite maps are stale.
- **Strict `Velocity-in-FOV` Contract (`evaluate_velocity_in_fov`):** Whenever airframe speed $\|\mathbf{v}\| \ge 0.50\text{ m/s}$, the planner and closed-loop runner enforce:
  1. Horizontal crab angle $|\psi_{\text{cam}} - \psi_{\text{vel}}| \le 45^\circ$ (tightened to $\le 15^\circ$ forward look-ahead at `2.75 m/s` underneath overhanging canopy shadows), AND
  2. Exact 3D Kannala-Brandt (`kb4`) pixel projection of $\hat{\mathbf{v}}_{\text{cam}} = R_{\text{ENU}\leftarrow\text{cam}}^\top \hat{\mathbf{v}}_{\text{ENU}}$ strictly inside a `60 px`-inset active sensor cone ($\theta_{\text{vel}} \le 48^\circ$), using curvature/upslope speed regulation and **Look-Before-You-Move** hover-yaw slews (`v = 0` while rotating a new flight tangent into the FOV, achieving **`100.0%` `Velocity-in-FOV` compliance**).
- **3-Stage Single-Camera Scout Architecture (`360–480 s` 6S Hard Cap):**
  1. **Phase 0 — Helical Periscope Climb Over Launch Pad `(0, 0)`:** Ascends inside the `r = 1.65 m` pad cylinder while triangulating `360°` horizon silhouettes and vertical-baseline RTK epipolar stereo (requiring contiguous ground-to-crown vertical column support so high-altitude clouds/birds never trigger false ceiling aborts) to progressively lock $H_{\text{scout}} = H_{\text{tallest}} + 3.8\text{ m}$ (or abort safely on pad if central obstacles exceed $H_{\max} - 1.5\text{ m}$).
  2. **Phase 1 — Overhead Coarse Scout at $H_{\text{scout}}$:** Executes a banked inset perimeter loop + 3 overhead E-W cross-chords inside `Hard Flight Geofence`, populating a 3D `CoarseVoxelMap3D` (`0.35 m` occupancy + free-space ray carving + `2.45 m` downward self-occlusion crown shadow guard + tall-site specular roof seal + `1.40 m` jump-ordered geodesic Dijkstra terrain elevation map $z_{\text{gnd}}(x,y)$).
  3. **Phase 2 — Top-Down Verified-Free-Space Carved Oblique Mapping:** Executes multi-tier passes strictly **top-down** (tall-canopy cap → high N-S grid → mid E-W grid → above-canopy loops → mid-low / low / ultra-low inward-banked perimeters → Launch Pad return), adapting local altitude to $z_{\text{gnd}}(x,y)$, routing 3D A* detours around scouted `Occupied` voxels inside `Hard Flight Geofence`, and enforcing a 6S LiPo Hard-Cap Final Pad-Return Guard (`≤ 480.0 s`).
- **Onboard RTK Motion-Stereo + Gyro-Derotated FOE `TTC` Braking & 4-State Safe Avoidance (`OnboardMotionStereoTtcDetector`):**
  - Processes half-resolution (`640×360`) distorted fisheye keyframes + noisy RTK/IMU priors online (`3×3 ZNCC + 5×5 Ternary Census` + gravity-aligned `3×7` straddled vertical-pole spine sweep for thin `9.5 cm` shaded guy-poles/branches + `0.25 px` gyro-derotated multi-band radial-from-FOE symmetric-edge expansion `TTC`).
  - Drives a deterministic 4-state machine: `kNominalCruise` → `kHardBrakeHold` (inline `5.8 m/s²` emergency stop when corridor distance $\le d_{\text{brake}}(v)$ or $\text{TTC} \le 1.45\text{ s}$) → `kLookBeforeMoveDetour` (hover-yaw inspection + 3D A* replan inside `Hard Flight Geofence` & $\le H_{\max} - 1.5\text{ m}$) → `kVerifiedTubeBacktrackOrRtl` (retracing the traversed verified-free history tube to skip boxed-in/ceiling-blocked pockets or return home, finishing the scan and surfacing `coverage_warnings`).

### 3.3 Overcoming Real-World Single-Camera Photogrammetry Failure Modes
1. **Dynamic Cloud/Sun Lighting:** Multi-view stereo matches unit-ray patches in `kb4` angular coordinates using **Zero-Mean Normalized Cross-Correlation (`ZNCC`) + Ternary Census Hamming Cost**, both invariant to local affine intensity/contrast shifts $I' = \alpha I + \beta$ caused by passing cloud shadows or auto-exposure adaptation during a 6-minute flight.
2. **Reflective Glass Windows, Glossy Metal Roofs & Wet Surfaces:**
   - *Outlier Rejection:* Specular glare shifts apparent depth violently with viewing angle. Every candidate depth point must pass **`≥ 3`-view depth & surface-normal consistency** across baseline angles $\gamma \in [4^\circ, 38^\circ]$ plus **photometric view-variance ratio gating** (rejecting saturated view-dependent specular spikes) and **free-space ray carving** (deleting phantom sunken/floating points violated by nearer confident rays).
   - *Planar Facade / Roof Hole Completion:* Where mirror-like glass window bays leave clean dropouts inside a surrounding building wall or roof, **RANSAC / local-plane structural hole completion** inside the 3D volumetric TSDF bridges bounded interior planar openings (`≤ 2.5 m` window span bounded on `≥ 3` sides by coplanar wall voxels) so virtual gates behind a glassed building never bleed through window holes!
3. **Low-Texture Turf Grass & Concrete Walls:** Separates ground terrain via a **Cloth-Simulation / Progressive Morphological Ground Filter + Huber-Regularized Spline Heightfield** (`0.50 m` grid refined where curvature warrants), eliminating `8–16 cm` grass "orange-peel" spikes while keeping sharp building-base intersections.
4. **3D Overhangs & Tree Canopies (Why `2.5D` DSMs Fail):** Above-ground points and free-space camera rays fuse into a **sparse-block `2.5 cm` 3D Volumetric TSDF** extracted via **Marching Cubes**, preserving hollow flight space underneath building porticos and tree crowns.
5. **Obstacle-Preserving Decimation:** Applies **Garland-Heckbert Quadric Error Metrics (`QEM`)** weighted by verticality/silhouette curvature and guarded by an **explicit per-collapse Hausdorff check (`≤ 2.2–2.5 cm` on obstacles, `≤ 4.0 cm` on open terrain)** to hit `50k–250k` triangles without rounding off building corners or tree trunks.

---

## 4. Validation Environments, Goal Metrics & End-to-End Test Strategy

### 4.1 Simulated Multi-Feature Test Environment (`Compound Urban-Park Arena`)
Implemented in `sim/isaac_pegasus/compound_urban_park_arena.py` (and mirrored in C++ counterfactual fixtures), extending `ar_fpv` beyond pure meadow-and-trees into a realistic mixed obstacle course inside a **non-convex 6-vertex `WGS84 GeoJSON` geofence**:
- **Buildings & Overhangs:**
  - *South-East L-Shaped Hangar (`5.8 m` height):* Low-texture concrete walls, **reflective glass window bays**, **glossy metallic roof panels** (`metallic = 0.85, roughness = 0.08`), and a **`3.2 m`-high cantilevered portico overhang** framing a gate exit.
  - *North Control Tower (`7.0 m` multi-tier):* Crisp vertical architectural corners + reflective observation glazing flanking the northern orbit arc.
  - *Courtyard Concrete Jersey Barriers (`1.15 m` height) & Thin Utility Light Poles (`0.16 m` radius, `5.4 m` height).*
- **Trees & Rolling Terrain:** `8` multi-ring trunk + crown trees (`0.34–0.42 m` trunk radius) + smooth $C^2$ undulating terrain + leveled `(0,0,0)` Takeoff Mat + surveyed `tag36h11` vertical calibration board.
- **Dynamic Lighting & Specularities:** Time-varying sun intensity + moving cloud-shadow bands sweeping across the arena at `0.75 m/s` during the mapping flight, plus view-dependent PBR/Blinn-Phong specular reflections on windows, metal roofs, and a wet courtyard patch.
- **5 Virtual Race Gates:** Positioned to test near-field threading (`1.5–4.0 m`), tree-trunk partial occlusion, building-corner & glass-window occlusion, portico-overhang occlusion, and `360°` free-3D orbit fly-behinds.

### 4.2 Stage 1 Goal Metrics — Mesh-vs-Environment Geometric Accuracy (`ar_fpv_mesh_evaluator --enforce-gates`)

| Metric Category | Quantitative Target Gate | Failure Mode Caught |
| :--- | :---: | :--- |
| **Geofence & 6S Trajectory Compliance** | `0` boundary violations (`clearance ≥ inset - 0.1 m`), `T ≤ 480.0 s` (`8.0 min`), `|ω| ≤ 65°/s` | Geofence corner cutting, excessive 6S battery drain, or motion blur. |
| **Overall Obstacle Surface Accuracy (`z > z_gnd + 0.25 m`)** | **RMSE `≤ 1.75 cm`**, **P95 `≤ 2.50 cm`**, **99th-Pct Hausdorff `≤ 3.00 cm`** | Global RTK/bundle drift, poor fisheye unprojection, or coarse QEM corner rounding. |
| **Building Facade, Overhang & Specular-Zone Hausdorff** | **RMSE `≤ 1.85 cm`**, **99th-Pct Hausdorff `≤ 3.00 cm`** | Glass-window holes, specular depth pits, or `2.5D` overhang collapse. |
| **Tree Trunk, Canopy & Thin-Pole Hausdorff** | **RMSE `≤ 1.85 cm`**, **99th-Pct Hausdorff `≤ 3.00 cm`** | Eroded thin poles/trunks or chordal facet errors around curved trunks. |
| **Terrain Ground-Lock Elevation Accuracy (`|Δz|`)** | **RMSE `≤ 2.00 cm`**, **P95 `≤ 3.50 cm`** | Grass orange-peel pits/spikes or moving cloud-shadow false ridges. |
| **Obstacle Surface Completeness (Recall `@ 3 cm` / `@ 5 cm`)** | **`≥ 92.0%` @ `3 cm`**, **`≥ 97.0%` @ `5 cm`** | Missing rear building facades, blind spots from `+28°` uptilt, or glass dropouts. |
| **Ghost-Free Surface Precision (`@ 5 cm`)** | **`≥ 98.0%`** | Floating sky/cloud/glare noise triangles occluding open air in front of gates. |
| **32-Pose Horizontal FPV Silhouette IoU Sweep** | **Mean IoU `> 0.955`**, **P05 IoU `≥ 0.910`** | Pre-flight verification of occluding edges across buildings, poles, and trees. |
| **Runtime Mesh Budget & Pad Exclusion** | **`5k – 250k` triangles**, **`0` tris in `r < 1.0 m` pad zone**, **Vulkan GPU `< 1.5 ms`** | Goggle frame drops or launch-pad diagnostic self-occlusion. |

### 4.3 Stage 2 Goal Metrics — End-to-End Scanned-Mesh Flight Validation (`ar_fpv_perf_analyzer --enforce-gates`)
The reconstructed `scanned_compound_arena.glb` replaces the analytical `.glb` in `arena_manifest.json` while NVIDIA Isaac Sim `6.0.1` (`RTX - Real-Time`) renders the true physical USD buildings and trees and `PX4 v1.14.3` `EKF2` flies the `600 g` `fpv5_6s` airframe under full no-cheat perturbations (`+8.0 ms` clock skew, `2.0%` RF SEI burst loss, and urban/canopy multipath). **All 18 Phase 2 targets must pass simultaneously (`18/18`, `Exit 0`):**
- **World-Mesh Occlusion Fidelity (Scanned `.glb` vs. True RTX Ray Depth):** **Mean IoU `> 0.950`**, **P05 IoU `≥ 0.900`**, **Silhouette Boundary Shimmer `< 0.50%`**.
- **3D Positional & Depth-Ordering Lock:** **3D `ENU` RMSE `≤ 2.50 cm`** (`P95 ≤ 4.0 cm`), **`Z` Ground-Lock `≤ 2.00 cm`**, **Along-Ray Obstacle Depth RMSE `≤ 3.00 cm`**, **Near-Field (`1.5–5.0 m`) Slip `< 2.50 px`**.
- **Dynamic Registration & Temporal Stability:** **Overall & High-Rate (`≥ 250°/s`) Slip `< 3.00 px` RMS**, **Hover Shake `≤ 0.20 px`**, **Full-Flight Shake `≤ 0.35 px`**, **Mid-Band Swim `≤ 1.25 px`**, **`ExactCubicSpline` `≥ 98.0%`**, **`|Δt_eff| ≤ 0.50 ms`**, **`Policy β` Coast Snap `< 2.50 px`**, **Crash Recovery `< 5.0 px` / `≤ 25 ms`**.
