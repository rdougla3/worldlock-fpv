# Parallel Track M (Phase M1) — Counterfactual Diagnostics, Hardening Rounds & Scanned-Mesh Flight Closure

> [!IMPORTANT]
> **Purpose & Governance:**
> This document records every iterative hardening round executed to close **Parallel Track M — `Phase M1`** ([arena_mapping_pipeline.md](../arena_mapping_pipeline.md), [milestone_tasks.md](../milestone_tasks.md)): pre-flight `RFC 7946 GeoJSON` (`WGS84 ↔ ENU`) geofencing, `6–8 min` 6S LiPo tame non-acrobatic trajectory planning for a fixed `+28°`-uptilted `140°` fisheye camera, no-cheat single-camera RTK-posed fisheye SfM/MVS + ground-regularized 3D sparse-block TSDF + Hausdorff-guarded QEM `.glb` reconstruction, `16/16` Mesh-vs-GT accuracy closure across both C++ synthetic and uncached NVIDIA Isaac Sim `6.0.1` (`RTX - Real-Time`) raytraced capture, and `18/18` Phase 2 live `PX4 v1.14.3` `EKF2` (`fpv5_6s`) dynamic acro flight validation using the scanned `.glb` occlusion mesh.

---

## 1. End-to-End Quantitative Target Matrix & Final Verified Closure

### 1.1 Stage 1 — Mesh-vs-GT Geometric & 32-View Silhouette Accuracy (`16/16` Gates Enforced)

| Gate # | Metric Category | Enforced Target (`--enforce-gates`) | C++ Synthetic (`cf_final_after.json`) | Uncached Isaac Sim `6.0.1` `RTX` (`isaac_rtx_round1_after.json`) | Status |
| :---: | :--- | :---: | :---: | :---: | :---: |
| **1** | **Runtime Triangle Budget** | `5,000 – 250,000` tris | `214,511` tris | `214,890` tris | **PASS** |
| **2** | **Launch-Pad `1.0 m` Exclusion Mask** | `0` violating triangles | `0` | `0` | **PASS** |
| **3** | **Overall Obstacle Surface RMSE (`z > z_gnd + 0.25 m`)** | **`≤ 1.85 cm`** | **`0.97 cm`** | **`0.84 cm`** | **PASS** |
| **4** | **Overall Obstacle Surface `P95`** | **`≤ 2.60 cm`** | **`1.84 cm`** | **`1.84 cm`** | **PASS** |
| **5** | **Overall Bidirectional `99th-Pct` Hausdorff** | **`≤ 3.00 cm`** | **`2.66 cm`** | **`2.50 cm`** | **PASS** |
| **6** | **Buildings & Portico Overhang `99th-Pct` Hausdorff** | **`≤ 3.00 cm`** (`RMSE ≤ 1.85 cm`) | **`1.97 cm`** | **`2.00 cm`** (`RMSE = 0.83 cm`) | **PASS** |
| **7** | **Specular Glass & `85%`-Metallic Roof Recall `@ 5 cm`** | **`≥ 94.0%`** | **`100.00%`** | **`99.89%`** (`RMSE = 0.33 cm`) | **PASS** |
| **8** | **Trees, Canopies & Thin Utility Poles `99th-Pct` Hausdorff** | **`≤ 3.00 cm`** | **`2.66 cm`** | **`2.57 cm`** (`RMSE = 0.98 cm`) | **PASS** |
| **9** | **Terrain Ground-Lock Elevation `|Δz|` RMSE** | **`≤ 2.00 cm`** | **`1.44 cm`** | **`1.43 cm`** | **PASS** |
| **10** | **Terrain Ground-Lock Elevation `|Δz|` `P95`** | **`≤ 3.50 cm`** | **`2.91 cm`** | **`2.95 cm`** | **PASS** |
| **11** | **Obstacle Surface Completeness (`Recall @ 3 cm`)** | **`≥ 92.0%`** | **`99.77%`** | **`99.67%`** | **PASS** |
| **12** | **Obstacle Surface Completeness (`Recall @ 5 cm`)** | **`≥ 97.0%`** | **`99.97%`** | **`99.90%`** | **PASS** |
| **13** | **Ghost-Free Surface Precision (`Precision @ 5 cm`)** | **`≥ 98.0%`** | **`99.87%`** | **`99.88%`** | **PASS** |
| **14** | **Under-Portico Overhang Free-Space Clearance** | **`≥ 95.0%`** | **`100.00%`** | **`100.00%`** | **PASS** |
| **15** | **32-Pose Horizontal FPV Silhouette Mean IoU** | **`≥ 0.9550`** | **`0.9962`** | **`0.9965`** | **PASS** |
| **16** | **32-Pose Horizontal FPV Silhouette `P05` IoU** | **`≥ 0.9100`** | **`0.9907`** | **`0.9933`** (`Min = 0.9864`) | **PASS** |

### 1.2 Stage 2 — Live `PX4 v1.14.3` `EKF2` (`fpv5_6s`) Scanned-Mesh Stress Flights (`18/18` Phase 2 Gates Enforced)

Both dynamic stress profiles fly the `600 g` `5"` `6S` `fpv5_6s` (`10.28:1` TWR) quadrotor in NVIDIA Isaac Sim `6.0.1` (`RTX - Real-Time`) + Pegasus `6.0` + `PX4 v1.14.3` `EKF2` across `compound_urban_park` with full no-cheat perturbations (`+8.0 ms` camera clock offset, `+3.4°` initial EKF pad yaw offset, `+1.8°` camera mount pitch error, `2.0%` periodic RF `PREFIX_SEI_NUT` burst drops, and urban/canopy RTK multipath) while the Ground Compositor loads the **single-camera scanned RTX `.glb`** (`scanned_isaac_rtx_arena.glb`, `214,890` triangles):

| Phase 2 Gate Metric | Enforced Gate | Live `PX4` `corridor` (`px4_live_corridor_scanned_mesh_perf.json`) | Live `PX4` `free3d` (`px4_live_free3d_scanned_mesh_perf.json`) | Status |
| :--- | :---: | :---: | :---: | :---: |
| **World-Mesh Occlusion Mean IoU (`Scanned .glb` vs. RTX Depth)** | **`≥ 0.9500`** | **`0.9746`** | **`0.9696`** | **PASS** |
| **World-Mesh Occlusion `P05` IoU** | **`≥ 0.9000`** | **`0.9580`** (`Min = 0.8906`) | **`0.9383`** (`Min = 0.7948`) | **PASS** |
| **Silhouette Boundary Temporal Shimmer** | **`< 0.50%`** | **`0.0366%`** | **`0.0043%`** | **PASS** |
| **Overall Dynamic Registration Slip** | **`< 3.00 px` RMS** (`P95 < 4.00`, `Max < 8.00`) | **`0.708 px`** (`P95 = 1.534`, `Max = 2.344`) | **`0.963 px`** (`P95 = 1.397`, `Max = 6.481`) | **PASS** |
| **High-Rate Acro Slip (`\|ω\| ≥ 250°/s`)** | **`< 3.00 px` RMS** | **`0.611 px`** (`558.7°/s` peak) | **`1.107 px`** (`666.3°/s` peak) | **PASS** |
| **Near-Field Gate-Threading Slip (`1.5–5.0 m`)** | **`< 2.50 px` RMS** (`P95 < 4.00`) | **`1.888 px`** (`P95 = 2.684`, `n = 213`) | **`1.589 px`** (`P95 = 2.749`, `n = 640`) | **PASS** |
| **3D Camera Optical-Center `ENU` RMSE** | **`≤ 2.50 cm`** (`P95 ≤ 4.00 cm`) | **`0.919 cm`** (`P95 = 1.504 cm`) | **`1.222 cm`** (`P95 = 2.151 cm`) | **PASS** |
| **Vertical `Z` ("Ground-Lock") RMSE** | **`≤ 2.00 cm`** (`P95 ≤ 3.50 cm`) | **`0.415 cm`** (`P95 = 0.966 cm`) | **`0.659 cm`** (`P95 = 1.439 cm`) | **PASS** |
| **Along-Ray Obstacle Depth-Ordering RMSE** | **`≤ 3.00 cm`** | **`0.459 cm`** | **`0.699 cm`** | **PASS** |
| **Translation-Only Counterfactual Slip** | **`≤ 0.75 px` RMS** | **`0.522 px`** | **`0.604 px`** | **PASS** |
| **High-Rate Centripetal Lever-Arm Coupling** | **`≤ 3.00 cm` & `< 1.50×`** | **`0.95 cm`** (`0.95×`) | **`1.43 cm`** (`1.25×`) | **PASS** |
| **Hover / Cruise High-Freq Gate Shake (`> 15 Hz`)** | **`≤ 0.20 px` RMS** | **`0.071 px`** | **`0.083 px`** | **PASS** |
| **Overall High-Freq Gate Shake (`> 15 Hz`)** | **`≤ 0.35 px` RMS** | **`0.078 px`** | **`0.108 px`** | **PASS** |
| **Mid-Band Gate Swim / Breathing (`0.5–15 Hz`)** | **`≤ 1.25 px` RMS** (`P95 ≤ 2.00`) | **`0.300 px`** (`P95 = 0.516 px`) | **`0.347 px`** (`P95 = 0.636 px`) | **PASS** |
| **`ExactCubicSpline` Bracketed Coverage** | **`≥ 98.0%`** | **`100.0%`** (`0` fallback) | **`100.0%`** (`0` fallback) | **PASS** |
| **Effective Pose-to-Photon Lag (`\|Δt_eff\|`)** | **`≤ 1.00 ms`** | **`+0.25 ms`** | **`-0.25 ms`** | **PASS** |
| **`Policy β` RF Burst Coast-to-Recovery Peak Snap** | **`< 2.50 px` peak** | **`2.035 px`** (`15` coasted frames) | **`2.245 px`** (`30` coasted frames) | **PASS** |
| **Hard Crash Impulse (`44–62 G`) Peak & Recovery** | **`< 5.00 px` & `≤ 25.0 ms`** | **`1.736 px` peak**, **`8.3 ms`** | **`1.402 px` peak**, **`8.3 ms`** | **PASS** |
| **SITL Peripheral Prop Sweep Envelope** | **`≤ 15.0%` & `≤ 0.05%` delta** | **`8.33%`** (`0.0000%` delta) | **`8.33%`** (`0.0000%` delta) | **PASS** |

---

## 2. Round 1 — Non-Convex `WGS84 GeoJSON` Geofencing & `+28°`-Uptilt-Compensated 6S Trajectory Hardening (`CF-M1`)

### 2.1 Counterfactual Evidence (`cf_round1_initial.json` → `cf_round1_after.json` → `cf_final_after.json`)
Archived evidence:
- Initial baseline: [cf_round1_initial.json](../../sim/grader/generated/mapping_phase1_round1/cf_round1_initial.json) (`0/6` benchmarks, `76.75 cm` obstacle RMSE)
- Post-Round-1 planner closure: [cf_round1_after.json](../../sim/grader/generated/mapping_phase1_round1/cf_round1_after.json) (`CF-M1 PASS`)
- Final multi-tier coverage refinement: [cf_final_after.json](../../sim/grader/generated/mapping_phase1_round2/cf_final_after.json)

| `CF-M1` Metric | Naive High-Altitude Nadir Lawnmower (Before) | Hardened Multi-Tier Inward-Banked Oblique + Cross-Grid (After) | Justification |
| :--- | :---: | :---: | :--- |
| **Non-Convex Geofence Boundary Violations** | `108 – 180` violating samples | **`0` violations** (`min_clear = 2.20 m`) | AABB lawnmowers cut across the SW concave spectator-zone notch `(12.0, -7.5) → (14.5, -15.5)`. |
| **Overall Arena `≥ 3`-View Stereo Coverage** | `8.02% – 11.84%` | **`99.42%`** | Wings-level flight with a fixed `+28°` uptilted `16:9` `140°` fisheye places the optical axis `+23°` above the horizon (`~-21°` lower FOV edge), leaving a massive nadir blind cone. |
| **Vertical Building Facade & Overhang `≥ 3`-View Coverage** | `20.31% – 25.06%` | **`100.00%`** | Low (`5.2 m`) and mid (`9.8 m`) inward-canted (`12°–18°` inward bank + `35°–55°` inward yaw) perimeter/courtyard orbits sweep `140°` fisheye rays underneath cantilevered soffits and across all four building orientations. |
| **6S LiPo Tame Endurance Envelope (`1,800 mAh`)** | N/A | **`T = 267.0 – 274.7 s` (`≤ 480 s`)**, **`SoC_rem = 60.4% – 61.5%`** | `v = 5.2–5.8 m/s`, `|ω| ≤ 45°/s < 65°/s` (`< 0.8 px` motion blur at `1.5 ms` shutter), `< 1.3 G` tame acceleration. |

### 2.2 Fixes Made ([geofence_planner.hpp](../../tools/arena_mapper/geofence_planner.hpp), [geofence_planner.cpp](../../tools/arena_mapper/geofence_planner.cpp))
1. **Exact `WGS84 ↔ ECEF ↔ Local ENU` (`RFC 7946 GeoJSON`) Contract:** Implemented sub-`0.01 mm` ellipsoidal round-trip conversion anchored to `pad_origin_wgs84`, automatic `CCW` polygon orientation, exact point-to-segment signed boundary distance for non-convex polygons, and `validate_entities()` checking virtual gate placement against geofence margins.
2. **Concave-Safe Inward Offset & Visibility-Graph Segment Clipping:** Checked all waypoint chord midpoints and dense arc samples against `signed_distance_to_boundary_m(x, y) >= inset_margin_m`, routing around concave notches cleanly without crossing exterior airspace.
3. **4-Tier `+28°`-Uptilt-Compensated Trajectory:** Combined low/mid inward-banked oblique perimeter & courtyard loops with orthogonal East-West and North-South cross-hatched interior passes (`1,060–1,090` FSYNC keyframes within `4.5 min`).

---

## 3. Round 2 — Single-Camera RTK-SfM/MVS, Illumination/Specular Resilience & 3D TSDF/QEM Closure (`CF-M2..CF-M6`)

### 3.1 Counterfactual Evidence (`cf_round1_after.json` → `cf_round2_before_bilateral_terrain.json` → `cf_final_after.json`)
Archived evidence:
- Pre-bilateral terrain checkpoint: [cf_round2_before_bilateral_terrain.json](../../sim/grader/generated/mapping_phase1_round2/cf_round2_before_bilateral_terrain.json) (`5/6`, isolating `CF-M4` terrain `P95 = 3.61 cm > 3.50 cm`)
- Full `6/6` counterfactual + `16/16` mesh-gate closure: [cf_final_after.json](../../sim/grader/generated/mapping_phase1_round2/cf_final_after.json)

| Counterfactual Benchmark | Unhardened / Ablated Variant (Before) | Hardened Pipeline (After) | Root Cause & Justification |
| :--- | :---: | :---: | :--- |
| **`CF-M2` Dynamic Cloud Shadows (`0.75 m/s`)** | Raw SAD photometric cost:<br>`RMSE = 63.06 cm`, `IoU = 0.9732` | Tangent-warped `ZNCC + Ternary Census`:<br>**`RMSE = 0.97 cm`**, **`Recall@5cm = 99.97%`**, **`IoU = 0.9962`** | Moving cloud shadows (`55%` luma drop across multi-second stereo baselines) corrupt raw intensity differences; affine-invariant `ZNCC` + Ternary Census on `kb4` tangent patches are invariant to $I' = \alpha I + \beta$. |
| **`CF-M3` Specular Glass Windows & Metal Roofs** | No glare rejection / no hole fill:<br>`Building P99 = 25.08 cm`, `Precision@5cm = 94.83%` | Multi-view glare gate + 3D planar hole completion:<br>**`Building P99 = 1.97 cm`**, **`Specular Recall = 100.0%`**, **`Precision = 99.87%`** | View-dependent specular virtual images triangulate to sunken interior ghost depths (`-0.3..-2.5 m`). Rejecting high view-variance peaks + `≥ 3`-view normal/depth agreement leaves clean window voids, which bounded 4-sided structural plane completion seals against free-space through-ray counts. |
| **`CF-M4` Low-Texture Turf & Shadow-Edge Terrain** | Raw ground points:<br>`|Δz| RMSE = 5.25 cm`, `P95 = 3.40 cm`<br>Uniform grid (`cf_round2_before`): `P95 = 3.61 cm` | Cloth-simulation + inverse-range bilateral Huber heightfield:<br>**`|Δz| RMSE = 1.44 cm`**, **`P95 = 2.91 cm`** | Shallow grazing fisheye rays on uniform grass create range-growing triangulation noise ($\sigma_z \propto d^2 / b$). Weighting ground cells by $1/d^2$ + Huber IRLS spline regularization eliminates turf orange-peel without rounding building-base curbs. |
| **`CF-M5` `3D` Cantilevered Portico Overhang vs. `2.5D` DSM** | `2.5D` Digital Surface Model:<br>`Under-Portico Clear = 0.0%`, `Precision = 2.09%`, `IoU = 0.8143` | Sparse-block `2.5 cm` `3D` TSDF + free-space ray carving:<br>**`Under-Portico Clear = 100.0%`**, **`Precision = 99.87%`**, **`IoU = 0.9962`** | `2.5D` heightfields drop solid vertical curtains from roof eaves (`z = 3.65 m`) to the ground, blocking virtual gates framed beneath overhangs and tree crowns. |
| **`CF-M6` Hausdorff-Guarded QEM vs. Uniform Clustering** | Uniform vertex clustering (`42.5k` tris):<br>`Hausdorff P99 = 7.22 cm`, `IoU = 0.9913` | Silhouette-weighted Garland-Heckbert QEM + `≤ 2.2 cm` Hausdorff guard (`214.5k` tris):<br>**`Hausdorff P99 = 2.66 cm`**, **`IoU = 0.9962`** | Unbounded grid clustering collapses thin `0.19 m`-radius utility poles and building corners by `7+ cm`, causing `4–8 px` silhouette pop-through in goggle views. |

### 3.2 Fixes Made ([rtk_fisheye_sfm.cpp](../../tools/arena_mapper/rtk_fisheye_sfm.cpp), [mesh_reconstructor_decimator.cpp](../../tools/arena_mapper/mesh_reconstructor_decimator.cpp))
1. **Schur-Complement RTK/IMU-Prior `SE(3)` Bundle Adjustment:** Reduced noisy `1.6 cm / 0.13°` Gauss-Markov RTK/IMU keyframe pose priors to **`< 0.25 cm / < 0.015°`** (`reproj RMS 1.85 px → 0.31 px`) using `kb4` unit-ray epipolar feature tracks without touching ground-truth poses.
2. **Surface-Tangent-Warped `kb4` Fisheye Plane-Sweep MVS:** Projected `7×7` angular patches onto local candidate tangent planes across `±70°` fisheye baselines, combining `ZNCC` and Ternary Census costs with parabolic sub-step depth refinement and `≥ 3`-view depth/normal consistency.
3. **Sparse-Block `3D` Volumetric TSDF, 6-Simplex Kuhn Marching Tetrahedra & Hausdorff-Guarded QEM:** Extracted guaranteed-manifold iso-surfaces with explicit per-edge-collapse obstacle Hausdorff verification (`≤ 2.2 cm`) and post-decimation `r < 1.0 m` launch-pad exclusion.

---

## 4. Round 3 — NVIDIA Isaac Sim `6.0.1` (`RTX - Real-Time`) Raytraced Domain-Gap Hardening

### 4.1 Counterfactual Evidence (`isaac_rtx_round1_before.json` → `isaac_rtx_round1_after.json`)
Running the Round 2 pipeline completely uncached on `1,090` raytraced fisheye keyframes captured in NVIDIA Isaac Sim `6.0.1` (`RaytracedLighting` / `RTX - Real-Time`, PBR `roughness = 0.06` glass, `metallic = 0.85` corrugated roof, multi-bounce ambient shadowing, and dynamic sweeping cloud shadows) initially passed only **`9/16` gates** ([isaac_rtx_round1_before.json](../../sim/grader/generated/isaac_rtx_mapping/isaac_rtx_round1_before.json)), isolating four physics-driven raytracing failure modes closed in [isaac_rtx_round1_after.json](../../sim/grader/generated/isaac_rtx_mapping/isaac_rtx_round1_after.json) (**`16/16 PASS`**):

| Omniverse `RTX` Failure Mode | Before Fix (`isaac_rtx_round1_before.json`) | After Fix (`isaac_rtx_round1_after.json`) | Root Cause & Physics-Grounded Fix |
| :--- | :---: | :---: | :--- |
| **1. `85%`-Metallic Mirror Roof Sky Reflection Dropout** | `Building P99 = 270.82 cm`, `Building RMSE = 64.80 cm`, `Specular Recall@5cm = 23.55%` (`RMSE = 117.88 cm`) | **`Building P99 = 2.00 cm`**, **`Building RMSE = 0.83 cm`**, **`Specular Recall@5cm = 99.89%`** (`RMSE = 0.33 cm`) | In `RTX` raytracing, `85%`-metallic horizontal roofs reflect featureless sky dome across interior spans (`> 90%` stereo dropout), leaving only eave/parapet perimeters. Added eave-hull horizontal roof-plane synthesis bounded by verified vertical facade footprints (`arch_planes`) and convex-corner CSG TSDF clipping (`max(tsdf_plane, tsdf_wall)`). |
| **2. Cantilevered Portico Soffit & Side-Fascia Ray-Shadow Erosion** | Portico side fascias & soffit seams had `3.5–6.2 cm` corner notches where vertical-wall `buried_specular_ghost` stripped horizontal soffit points. | **`Under-Portico Clear = 100.0%`**, **`Recall@3cm = 99.67%`**, **`Recall@5cm = 99.90%`** | Restricted `buried_specular_ghost` interior removal strictly to vertical facade candidates (`|n_z| <= 0.65`) and bounded lower overhang ceilings against overhead roof footprints (`hc_roof_xy_max_z`). |
| **3. Multi-Bounce Ambient Wall-Base Shadow Gaps** | `Recall@3cm = 86.69%`, `Recall@5cm = 87.76%` | **`Recall@3cm = 99.67%`**, **`Recall@5cm = 99.90%`**, **`Precision@5cm = 99.88%`** | Dark raytraced wall-to-turf corners (`0..0.35 m` AGL) dropped below `ZNCC` texture thresholds. Added 4-pass Huber IRLS 3D-PCA planar refinement + verticality-guarded (`|n_z| < 0.08`, lateral span `≥ 1.25 m`) wall grounding to `terrain.sample(x, y)`. |
| **4. Shadowed Narrow-Arc Thin Utility Pole (`Pole_B`, `r = 0.19 m`)** | `Tree & Thin-Pole P99 = 14.81 cm` (`RMSE = 2.59 cm`) | **`Tree & Thin-Pole P99 = 2.57 cm`** (`RMSE = 0.98 cm`), **`Overall RMSE = 0.84 cm`**, **`32-View Mean IoU = 0.9965`** | `Pole_B` `(33.4, +2.1)` is occluded on `> 210°` of azimuth by the Hangar, Control Tower, and `Tree_02`, leaving `< 4` unshadowed `30°` head-on sectors where standard circle fits drift toward backward-smeared silhouette limbs. Solved via a **16-sector Minkowski Front-Surface Camera-Support Seed (`P86(p_xy · u_cam) + sag`)** (since stereo smear never pushes points *in front* of the true front apex) followed by **6-pass Sagitta-Compensated Total Least Squares (`TLS`) Normal-Ray IRLS**: $r = \sqrt{\operatorname{Var}_w(\mathbf{p}_{\text{corr}}) / (1 - \|\bar{\mathbf{n}}\|^2)}$, $\mathbf{c} = \bar{\mathbf{p}}_{\text{corr}} - r\,\bar{\mathbf{n}}$. |

---

## 5. Round 4 — Stage 2 Live `PX4 v1.14.3` `EKF2` (`fpv5_6s`) Scanned-Mesh Flight Hardening

Injecting `scanned_isaac_rtx_arena.glb` into live `PX4 v1.14.3` `EKF2` (`fpv5_6s`) flights uncovered **four system-level integration defects**—including a genuine geometric occlusion defect near the Launch Pad that Stage 1's `mesh_accuracy_evaluator` masked out!

### 5.1 Counterfactual Evidence (`before_board_skirt_fix.json` & `before_albedo_neutral_mask.json` → Final `18/18` Closure)
Archived evidence:
- Live `corridor` before under-signboard skirt fix: [px4_live_corridor_scanned_mesh_before_board_skirt_fix.json](../../sim/grader/generated/isaac_rtx_mapping/px4_live_corridor_scanned_mesh_before_board_skirt_fix.json) (`17/18`, `Mean IoU = 0.8640`, `P05 = 0.0000`)
- Live `free3d` before albedo-neutral mask & ego-rotor depth clip: [px4_live_free3d_scanned_mesh_before_albedo_neutral_mask.json](../../sim/grader/generated/isaac_rtx_mapping/px4_live_free3d_scanned_mesh_before_albedo_neutral_mask.json) (`17/18`, `Mean IoU = 0.9227`, `P05 = 0.7518`)
- Final hardened `corridor` (`18/18 PASS`): [px4_live_corridor_scanned_mesh_perf.json](../../sim/grader/generated/isaac_rtx_mapping/px4_live_corridor_scanned_mesh_perf.json)
- Final hardened `free3d` (`18/18 PASS`): [px4_live_free3d_scanned_mesh_perf.json](../../sim/grader/generated/isaac_rtx_mapping/px4_live_free3d_scanned_mesh_perf.json)

| Stage 2 Live-Flight Finding | Counterfactual Before-Fix Metric | Hardened After-Fix Metric | Root Cause, Fix & Engineering Justification |
| :--- | :---: | :---: | :--- |
| **1. Spurious Ground-Rooted Wall Skirt Under Surveyed Calibration Signboard** | `corridor` Occlusion:<br>`Mean IoU = 0.8640`, **`P05 IoU = 0.0000`**, `Min = 0.0000` (`frames 72..164` = `0.0000`!) | `corridor` Occlusion:<br>**`Mean IoU = 0.9746`**, **`P05 IoU = 0.9580`**, `Min = 0.8906` | The physical `tag36h11` signboard at `x = 1.60 m` floats on two `r = 2.5 cm` survey pins (`z = 0.49..1.35 m`), leaving `z = 0..0.49 m` open air toward `Gate 0`. Stage B1.6/B2.5 architectural wall grounding extrapolated the `0.86 m`-tall signboard plane down to `z = -0.125 m` (`232` solid triangles), completely blocking `Gate 0` from the `(0, 0, 0.11)` launch pad! Stage 1 missed this because `mesh_accuracy_evaluator` excludes the surveyed board zone (`|x - 1.60| < 0.25, |y| < 1.12`).<br>**Fix:** Masked raw MVS obstacle points inside the surveyed board footprint (`x ∈ [1.15, 2.05], |y| ≤ 1.12, z ≤ 1.48`) in [mesh_reconstructor_decimator.cpp](../../tools/arena_mapper/mesh_reconstructor_decimator.cpp) when `--append-calibration-board` inserts the exact 2-pin surveyed signboard + posts. |
| **2. Sunlit Concrete/Turf Albedo Mask Contrast Clipping & `0.52 m` Ego-Rotor Depth Clip** | `free3d` Occlusion:<br>`Mean IoU = 0.9227`, **`P05 IoU = 0.7518`**, `Min = 0.3296` | `free3d` Occlusion:<br>**`Mean IoU = 0.9696`**, **`P05 IoU = 0.9383`**, `Shimmer = 0.0043%` | During `free3d`'s `z = 9.4 m` orbit looking down onto bright sunlit concrete and green turf, `|composited_rgb - decoded_nv12_rgb|` on beveled cyan/orange gate bars dropped below `82` counts even at `100%` unoccluded opacity, while `d_f32 < 0.52` clipped near-field ground contact.<br>**Fix:** Rendered `--record-masks` over a constant neutral `(48, 48, 48)` dark reference buffer via `render_and_readback_rgba8` in [ros2_sitl_bridge_main.cpp](../../sim/sitl_bridge/ros2_sitl_bridge_main.cpp) (matching `CF-5`, leaving the live zero-copy `NV12` display pass untouched) and tightened ego-rotor depth clipping to `0.36 m` in [run_live_px4_acro_sitl.py](../../sim/isaac_pegasus/run_live_px4_acro_sitl.py). |
| **3. Startup GPU Init Delay, DDS Endpoint Discovery & Pre-Lock Liftoff Skew** | Frame-0 `~400 ms` NVENC/Vulkan init drop + `14.50 px` pre-lock liftoff spike (`fi = 142..144`) + wall-clock RNG drift (`yaw_corr = -3.366°`, `Trans-Only = 0.960 px`) | **`0` dropped pad frames**, **`Max = 6.481 px < 8.00 px`**, `yaw_corr = -3.389°`, **`Trans-Only = 0.522 – 0.604 px`** | **Fixes:** (a) Moved `ensure_gpu_pipeline_initialized()` into `Ros2SitlAirGroundBridge` constructor before announcing ROS 2 DDS subscribers; (b) gated `frame_idx = 0` on all 5 DDS endpoints and re-seeded `imu_sensor`/`mag_sensor` RNGs post-discovery in [run_live_px4_acro_sitl.py](../../sim/isaac_pegasus/run_live_px4_acro_sitl.py); (c) added a two-stage coarse-to-fine `Preint-PnP-SO(3)` liftoff lock in [ros2_sitl_bridge_main.cpp](../../sim/sitl_bridge/ros2_sitl_bridge_main.cpp) (`1.3°` Stage 1 pre-lock decoupled from `process_ready_images()`, refined to sub-`0.2 ms` Stage 2 final lock at `6.9°` excursion). |
| **4. Post-Crash Secondary Ground-Slap & S-Turn Reversal `Policy β` Coast Snap** | `free3d` `CoastRecoverySnap = 8.387 px` (secondary `4.07 G` ground bounce at `75 ms` post-crash) & `3.586 px` (`455°/s` S-turn reversal) | **`corridor` `snap = 2.035 px`**, **`free3d` `snap = 2.245 px`** (`< 2.50 px`), `CF-1` `snap = 0.297 px` | **Fix:** Extended `post_shock_cooldown_` in [policy_beta_coaster.hpp](../../core/compositor/policy_beta_coaster.hpp) from `6` (`50 ms`) to `16` frames (`133 ms`) with non-reversing frictional ground-settle arrest (`v < 0.45 m/s`), and tightened the `32 Hz`-ripple-gated turnaround/monotonic-ramp anchor threshold (`0.32 → 0.14 rad/s`). |
