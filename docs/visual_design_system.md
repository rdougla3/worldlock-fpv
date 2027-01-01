# Worldlock Visual Design System & Effect Library ("Aero-Optical Telemetry")

## 1. Philosophy & Visual Language

Worldlock differs fundamentally from conventional 3D games: every virtual element is composited onto high-speed (`720p120` / `1080p90–120`), wide-angle (`120°–140°` Kannala-Brandt fisheye) live camera video of the physical world at `15–35 m/s` and `400°/s+` angular rates, under a strict **`< 1.0 ms`** Vulkan GPU compositing budget and **exact historical exposure-midpoint pose lock** (`t_exp_mid_us`).

Early prototype visuals (flat `alpha = 1.0` unshaded cyan/orange rectangular gate slabs, low-poly 8-triangle octahedra, and flat red L-brackets) demonstrated technical registration but read as synthetic overlays pasted atop video. By contrast, the revised continuous spline airplane contrail felt natural and intentional because it used **continuous optical density gradients**, **soft transverse feathering**, and **physically plausible wake expansion and dissipation**.

The **Aero-Optical Telemetry** visual design language extends that standard across every mode in Worldlock:

1. **Dual-Polarity Optical Materials (`Smoked Obsidian Chassis + Ionized Core + Quartic Corona`)**:
   - Live outdoor camera feeds swing unpredictably between `Y ≈ 0.92` blown-out overcast sky/concrete glare and `Y ≈ 0.06` shadowed foliage or indoor hangars.
   - Pure additive glow washes out against bright skies; dark strokes vanish against tree bark and shadowed tarmac.
   - Every Worldlock material (`DualPolarityMaterial` in [design_tokens.hpp](../include/ar_fpv/visual_design/design_tokens.hpp)) combines a **smoked dielectric backing** (`chassis_rgb`, which attenuates bright backgrounds in premultiplied blending without hard opaque blocks), a **saturated chromatic corona** feathered via a quartic $(1 - s^2)^2$ bell profile to `alpha = 0` at its outer edge, and a **high-luminance white-shifted filament core** (`core_rgb`) mimicking optical sensor saturation.
2. **Pre-Attentive Silhouette & Motion Grammar**:
   - At `25 m/s`, pilots read **silhouette, motion, and color** peripherally in `< 100 ms` rather than parsing labels:
     - **Course Portals**: Hollow beveled frames, ground anchor pads, inward-pulsing approach chevrons, and forward-curving exit handoff splines.
     - **Peers**: Upright protective Sky-Cobalt canopy chevrons (`^`) for **Friendly** wingmen; split-diamond tactical framing for **Opponents**; gold accents for **P1 Race Leader**; crimson converging circular seekers for **Active Weapon Lock**.
     - **Pickups**: Six distinct 3D geometric + kinetic archetypes (4-fin sonic boost arrows, geodesic cryo-shield gyroscope, 3D symmetric med-cross, 4-fin spinning ordnance spire, radar-pinging sonar orb, and sky-pillared objective monolith).
3. **Foveal Sightline Discipline & Near-Camera Safety Parting**:
   - The central `~65%` flight cone is reserved exclusively for world-anchored 3D cues. All 2D screen-space telemetry and off-screen indicators sit along the outer `5–8%` peripheral stadium margin.
   - Every world-space filament, curtain, contrail ring, and beacon column evaluates `curves::near_camera_safety_fade(dist_m)` and culls close fill-rate quads so flying directly *through* a gate, contrail wake, or beacon parts cleanly like mist rather than blinding the pilot.
4. **Exposure-Midpoint Determinism (`t_exp_mid_us`)**:
   - All animations, state crossfades, shockwaves, cooldown sweeps, and status timers are pure deterministic functions of `FramePoseHeader::t_exp_mid_us` (never host wall-clock render arrival time), preserving `< 3.0 px` registration slip and replay/Blackbox reproducibility.

---

## 2. Library Architecture & 4-Layer Vulkan Pipeline

```mermaid
flowchart LR
  State["Decoupled Gameplay State\n• ResolvedPeerTargetView & EgoGameplayOverlayState\n• RaceCourseGameplayState\n• BattleVisualGameplayState\n• SpatialEnvironmentVisualState"] --> Sys["Worldlock Visual Design Library\n(core/visual_design/)"]
  Tokens["Foundational Tokens & Primitives\n• DualPolarityMaterial (24 Semantic Tokens)\n• AmbientExposureProfile (4 Lighting Presets)\n• Exposure-Locked Easing & 3-Band LOD\n• Chamfered Struts, Filaments, Rings & Vector Font"] --> Sys
  Sys --> Batch["WorldlockRenderBatch\n1. opaque_tris_enu\n2. translucent_quads_enu (Global Far→Near Sort)\n3. xray_quads_enu (Behind-.glb Only)\n4. screen_hud_tris_uv (Post-LUT 2D)"]
  Batch --> VK["VulkanMultiviewPipeline (< 0.45 ms GPU)\nPass 1 (4-Face 2x2 Multiview 8x MSAA):\n  mv_occ_pipe -> mv_xray_translucent_pipe (GREATER)\n  -> mv_ar_pipe -> mv_translucent_ar_pipe (LESS)\nPass 2 (Kannala-Brandt Fisheye Ray-LUT):\n  comp_pipe -> comp_hud_pipe (2D Peripheral HUD)"]
```

### 2.1 Four-Layer Hardware Compositing (`VulkanMultiviewPipeline`)

`VulkanMultiviewPipeline` ([vulkan_multiview_pipeline.hpp](../core/compositor/vulkan_multiview_pipeline.hpp)) was extended non-breakingly (defaulting new spans to `{}` for `100%` backward compatibility with all existing Milestone 1–7 tests and graders):

1. **Static Terrain Depth (`mv_occ_pipe`)**: Depth-only (`colorWriteMask = 0`, `VK_COMPARE_OP_LESS`, `depthWrite = TRUE`) `.glb` arena mesh rasterization into the 4-face `D32_SFLOAT` buffer.
2. **Intentional Occlusion-Bypass X-Ray Layer (`mv_xray_translucent_pipe`)**: Premultiplied translucent pass with **`depthCompareOp = VK_COMPARE_OP_GREATER`** and `depthWrite = FALSE`, drawn *immediately after* `.glb` terrain depth and *before* foreground virtual objects. Virtual X-ray geometry renders **strictly where occluded by real `.glb` walls, columns, or trees** (`0` bleed into open sky, and properly occluded behind closer opaque virtual gates).
3. **Opaque, HDR Emissive & Premultiplied Translucent World Layers (`mv_ar_pipe` & `mv_translucent_ar_pipe` in `VK_FORMAT_R16G16B16A16_SFLOAT`)**: Depth-tested (`VK_COMPARE_OP_LESS`) world-space 3D geometry resolved through `8×` MSAA FP16 HDR + `4`-tap RGSS Kannala-Brandt fisheye ray-LUT (`ray_lut_ar_extract.frag`), supporting both premultiplied housing absorption (`a >= 0`) and pure zero-darkening additive terrain light spill (`a < 0`).
4. **Post-LUT 4-Mip Dual-Kawase Optical Bloom & CMOS Core White-Out (`bloom_downsample.frag`, `bloom_upsample.frag`, `fullscreen_ray_lut.frag`)**: Super-luminous virtual emitters (`peak > 1.02`) are extracted *before* camera-background compositing (preventing bright overcast sky from blooming onto trees), filtered through a 4-level (`1/2 .. 1/16` res) 13-tap Jimenez downsample + 9-tap tent upsample pyramid (`~0.04–0.05 ms` GPU cost), and composited with a highlight-desaturating CMOS shoulder curve (`100%` identity for `[0, 1]` LDR geometry; smooth roll-off to an incandescent white-hot core for `> 1.0` HDR emitters while preserving crisp dark anodized housing contrast against blown-out sky).
5. **Post-Distortion 2D Screen-Space Peripheral HUD (`comp_hud_pipe`)**: Executes at the end of `comp_render_pass` (`screen_space_hud.vert` / `.frag`) using normalized `[0, 1]²` display UV coordinates so peripheral indicators, gauges, and typography remain razor-crisp without fisheye barrel warping or bloom blur.

### 2.2 Source Organization

| Header / Implementation | Responsibility |
| :--- | :--- |
| [worldlock_visual_library.hpp](../include/ar_fpv/visual_design/worldlock_visual_library.hpp) | Single-include umbrella header for the complete library. |
| [design_tokens.hpp](../include/ar_fpv/visual_design/design_tokens.hpp) / [design_tokens.cpp](../core/visual_design/design_tokens.cpp) | `WorldlockRenderBatch`, `24` `SemanticTokenId` dual-polarity materials, `4` `AmbientExposureProfile` presets, material interpolation, exposure-locked easing curves, and continuous 3-band distance LOD weights. |
| [mesh_primitives.hpp](../include/ar_fpv/visual_design/mesh_primitives.hpp) / [mesh_primitives.cpp](../core/visual_design/mesh_primitives.cpp) | 3D chamfered aero struts, 4-strip feathered optical filaments, 3D rings/arcs, planar shockwave annuli, swept chevrons, atmospheric light pillars, Fresnel energy spheres, 3D world-billboard labels, and `ScreenSpaceHudBuilder` 2D vector primitives + aerospace stroke font. |
| [peer_visual_effects.hpp](../include/ar_fpv/visual_design/peer_visual_effects.hpp) / [peer_visual_effects.cpp](../core/visual_design/peer_visual_effects.cpp) | `PeerWakeTrailOverlayEffect` (4 trail variants), `AdaptivePeerSpatialIndicatorEffect` (Far/Mid/Close LOD + team/rival + interaction pulses), and `emit_offscreen_peer_indicators_uv`. |
| [race_visual_effects.hpp](../include/ar_fpv/visual_design/race_visual_effects.hpp) / [race_visual_effects.cpp](../core/visual_design/race_visual_effects.cpp) | `RaceVisualEffectSystem`: 4 architectural gate variants, continuous state transitions, portal shockwaves, countdown gantry & shutter, exit-flow chevrons, speed-coded racing line, staging beacon, and peripheral race micro-HUD. |
| [battle_visual_effects.hpp](../include/ar_fpv/visual_design/battle_visual_effects.hpp) / [battle_visual_effects.cpp](../core/visual_design/battle_visual_effects.cpp) | `BattleTacticalSeekerOverlayEffect` (360° convergence arc, rotating seeker fins, 3D velocity lead pip) and `BattleVisualEffectSystem` (`.glb`-gated Sonar X-Ray reveal, eliminations, respawns, 24-segment capture zones, directional hit arcs, vitals & expiring status chips). |
| [pickup_and_spatial_effects.hpp](../include/ar_fpv/visual_design/pickup_and_spatial_effects.hpp) / [pickup_and_spatial_effects.cpp](../core/visual_design/pickup_and_spatial_effects.cpp) | `PickupAndSpatialVisualSystem`: 6 category-distinct pickup archetypes, `Available → CollectedBurst → CooldownRespawning` state machine, distance-reactive Geofence Boundary Curtain, waypoints, ally POI pings, and arena phase waves. |
| [scene_entity_visual_adapter.hpp](../include/ar_fpv/visual_design/scene_entity_visual_adapter.hpp) / [scene_entity_visual_adapter.cpp](../core/visual_design/scene_entity_visual_adapter.cpp) | Drop-in adapter converting existing `VirtualSceneEntity` manifests and `PeerSwarmOverlayManager` sessions to Worldlock Visual Design effects. |
| [visual_showcase_main.cpp](../tools/visual_showcase/visual_showcase_main.cpp) | Standalone `ar_fpv_visual_showcase` hardware-Vulkan preview tool, comparison contact-sheet generator, `.mp4` flight clip recorder, real RTX + `.glb` compositor, and GPU profiler. |

---

## 3. Semantic Tokens & Exposure Adaptation

Every `SemanticTokenId` resolves to a `DualPolarityMaterial` (`core_rgb`, `accent_rgb`, `corona_rgb`, `chassis_rgb`, and per-layer alphas) adapted via `AmbientExposureProfile`:

- **`kStandardOutdoor`**: Balanced outdoor contrast for mixed blue sky, tarmac, and foliage.
- **`kBrightDaylightGlare`**: Increases smoked chassis density (`1.20×`) and core whiteness (`+10%`) so effects carve clean contrast out of `Y > 0.90` overcast sky and sun glare.
- **`kTwilightHangar`**: Softens core intensity (`0.90×`) and chassis opacity (`0.78×`) while widening atmospheric corona (`1.18×`) so dark indoor/dusk feeds are not blown out.
- **`kHighContrastCompetitive`**: Tightens corona bloom (`0.85×`) and boosts core/chassis edge definition for tournament racing.

| Domain | Semantic Tokens (`SemanticTokenId`) | Visual Signature |
| :--- | :--- | :--- |
| **Race & Flow** | `kRaceGateActive`, `kRaceGateUpcoming`, `kRaceGateDormant`, `kRaceGateCleared`, `kRacePersonalBest`, `kWrongWayHazard` | Ice-white/Aero-Cyan active focus → Solar-Amber upcoming anticipation → Smoked-Slate dormant background → Bio-Emerald / Prismatic-Gold clear wave; Signal-Coral reverse-entry warning. |
| **Peers & Teams** | `kPeerFriendly`, `kPeerRivalMagenta`, `kPeerLeaderGold` | Calm Sky-Cobalt friendly wingman vs. maximum outdoor BT.709 chroma-separated Electric Magenta rival vs. P1 Pace Gold. |
| **Battle Mode** | `kBattleCandidate`, `kBattleAcquiring`, `kBattleLocked`, `kBattleShield`, `kBattleSonarXray`, `kBattleDepleted` | Slate-Amber candidate ticks → Seeker Orange convergence → Ordnance Crimson lock; Cryo-Blue Aegis shield; Ultraviolet/Cyan X-Ray signature reserved strictly for intentional occlusion bypass. |
| **Pickups & Spatial** | `kPickupSpeedBoost`, `kPickupShieldCell`, `kPickupRepairIntegrity`, `kPickupOrdnanceCharge`, `kPickupSonarReveal`, `kPickupObjectiveRelic`, `kSpatialWaypoint`, `kSpatialGeofenceBoundary`, `kNeutralTelemetryHud` | Distinct chromatic + geometric pairing per item category; Navigation Teal-Sky waypoints; Caution Amber-Coral reactive geofence lattice. |

---

## 4. Integration Guide

### 4.1 Upgrading `PeerSwarmOverlayManager` (1-Line Plugin Swap)

All peer trail, spatial LOD indicator, and Battle Mode seeker effects implement `ar_fpv::IPeerOverlayEffect` directly:

```cpp
#include "ar_fpv/visual_design/worldlock_visual_library.hpp"

ar_fpv::visual_design::PeerVisualStyleConfig peer_style{};
peer_style.exposure_profile = ar_fpv::visual_design::AmbientExposureProfile::kStandardOutdoor;
peer_style.default_trail_variant = ar_fpv::visual_design::PeerTrailVariant::kAeroContrail;

// Replaces prototype diamond/bracket overlays with polished Worldlock peer effects:
ar_fpv::visual_design::SceneEntityVisualAdapter::install_worldlock_peer_effects(
    peer_swarm_manager, peer_style, /*include_battle_seeker=*/true);
```

### 4.2 Rendering Decoupled Gameplay State Through `VulkanMultiviewPipeline`

```cpp
ar_fpv::visual_design::WorldlockRenderBatch batch;
batch.reserve_typical();

// 1. Emit Race, Battle, Pickup, or Legacy Manifest entities into the unified batch:
ar_fpv::visual_design::RaceVisualEffectSystem::emit_course_effects(
    T_world_cam, intrinsics, t_exp_mid_us, race_state, race_style, batch);
ar_fpv::visual_design::PickupAndSpatialVisualSystem::emit_all(
    T_world_cam, t_exp_mid_us, spatial_state, exposure_profile, batch);
ar_fpv::visual_design::BattleVisualEffectSystem::emit_sonar_xray_reveal(
    T_world_cam, t_exp_mid_us, resolved_peers, battle_state, battle_style, batch);

// 2. Global far-to-near sort across all translucent world quads & X-ray quads:
std::vector<ar_fpv::ColoredVertexEnu> translucent_tris, xray_tris;
batch.finalize_sorted_layers(translucent_tris, xray_tris);

// 3. Single-submit zero-copy NV12 (or RGBA8) hardware Vulkan composite:
vk_pipeline.render_zero_copy_nv12(
    T_world_cam,
    nv12_frame,
    occlusion_provider.expanded_triangles_enu(),
    batch.opaque_tris_enu,
    resolved_pose.ar_opacity,
    /*out_readback=*/nullptr,
    &gpu_metrics,
    translucent_tris,
    xray_tris,
    batch.screen_hud_tris_uv);
```

### 4.3 Authoring a New Visual Effect

1. **Choose the semantic layer**:
   - Peer-attached 3D world effect → implement `ar_fpv::IPeerOverlayEffect::emit_quads(...)`.
   - World-anchored course, objective, or environmental effect → emit into `WorldlockRenderBatch::translucent_quads_enu` (or `xray_quads_enu` *only* for explicit gameplay states that intentionally reveal occluded objects).
   - Peripheral 2D complement → emit into `WorldlockRenderBatch::screen_hud_tris_uv` via `ScreenSpaceHudBuilder`, keeping `u ∈ [0.35, 0.65] × v ∈ [0.22, 0.78]` clear.
2. **Resolve colors exclusively through `lookup_semantic_material(token, exposure_profile)`** (or `DualPolarityMaterial::from_accent_rgb` for pilot livery colors) rather than hardcoded RGBA literals.
3. **Compose from `mesh_primitives.hpp`** (`emit_chamfered_aero_strut_enu`, `emit_feathered_filament_3d`, `emit_dual_polarity_arc_ring_3d`, `emit_swept_chevron_3d`, `emit_world_billboard_label_3d`) and drive all motion from `t_exp_mid_us` using `visual_design::curves`.

---

## 5. Preview & Visual Experiment Harness (`ar_fpv_visual_showcase`)

`ar_fpv_visual_showcase` ([tools/visual_showcase/](../tools/visual_showcase/)) lets designers and engineers inspect individual tokens, variants, lighting conditions, `.glb` occlusion interactions, and state transitions without booting PX4 or Omniverse:

```bash
# List available showcase scenes:
./build/tools/visual_showcase/ar_fpv_visual_showcase --list-scenes

# Render all 7 comparison plates, 60 FPS H.264 .mp4 flight/combat clips & GPU timing JSON:
./build/tools/visual_showcase/ar_fpv_visual_showcase \
  --encode-mp4 --out-dir vids/visual_design_showcase

# Open live 120 Hz interactive Vulkan preview window for a specific scene:
./build/tools/visual_showcase/ar_fpv_visual_showcase --window --scene 05_battle_xray
```

---

## 6. Catalog of Polished, Experimental, and Deferred Concepts

### 6.1 Polished / Production-Ready Elements

| Component | Description & Integration Readiness |
| :--- | :--- |
| **Dual-Polarity Semantic Tokens & Exposure Profiles** | `24` semantic tokens + `4` exposure presets (`StandardOutdoor`, `BrightDaylightGlare`, `TwilightHangar`, `HighContrastCompetitive`); verified BT.709 core-to-chassis contrast `> 0.42` across all combinations. |
| **Contrail Near-Camera Wake-Flythrough Fix & `AeroContrail`** | Eliminates the wide sky-fan polygon artifact when chasing through a rival's historical wake (`near_camera_safety_fade` + angular half-width cap + collinear-ray parallel transport in both `RibbonTrailOverlayEffect` and `PeerWakeTrailOverlayEffect`). |
| **Continuous Far–Mid–Close Peer Distance LOD** | Partition-of-unity (`w_close + w_mid + w_far = 1`) transition: Far closed smoked-halo diamond + callsign/range pill (`> 22 m`) → Mid parting spatial diamond + 3D velocity vector whisker (`8–22 m`) → Close unobstructed center (`0%` center alpha `< 4.6 m`) with subtle wing-flank affiliation ticks. |
| **Friendly vs. Rival vs. Leader Peer Symbology & Off-Screen Cues** | Sky-Cobalt protective overhead chevron (`^`) for teammates vs. split-diamond for rivals; peripheral HUD chevrons distinguishing side-flank (`>`) from rear-hemisphere tail-chase (`>>`) and incoming threat lock. |
| **4 Architectural HDR Neon + Dark Anodized Cowl Race Gate Variants** | Watertight 45°-mitered `38 cm`-deep matte-black anodized U-channel housings (`emit_mitered_neon_cowl_segment_enu` in `opaque_tris_enu` for true 3D self-occlusion & yaw/pitch tunnel foreshortening) with recessed front & inner-bore super-bright HDR neon channels and pure-additive ground light spill (`emit_planar_ground_light_spill_enu`): `kPrecisionAperture` (default hero: 4 deep mitered corner cowls + thin laser aperture bridges), `kAeroPylon` (full-perimeter tunnel collar), `kDiveHalo` (32-segment turbine shroud), and `kStartFinishGantry` (5 HDR F1 countdown pods + parting laser shutter). |
| **Single-Hue Intensity-Driven Gate Power States & Choreography** | Differentiates `Active` (`~3.9×` HDR overdrive: white-hot incandescent core + multi-scale Dual-Kawase bloom + full ground light spill), `Upcoming` (`~0.86×` regulated sub-bloom standby filament), and `Dormant` (`~0.11×` powered-down dark anodized hardware) through electrical luminous intensity rather than jarring hue shifts, with a `5.5×` capacitor discharge flash → exponential thermal power-down upon traversal. |
| **6 Category-Distinct Pickup Archetypes & Cooldown Lifecycle** | `SpeedBoost` (3D cruciform sonic arrowheads in dual Venturi rings), `ShieldCell` (Fresnel sphere + counter-rotating gimbals), `RepairIntegrity` (3D chamfered med-cross + rising ring), `OrdnanceCharge` (spinning warhead spire + 4 swept fins), `SonarRevealOrb` (ultraviolet core + radar ping rings), and `ObjectiveRelic` (crowned monolith + sky pillar), with proximity magnetism, collection burst, and 360° radial cooldown clock + rising ghost hologram materialization. |
| **Distance-Reactive Geofence Boundary Curtain** | Evaluates per-panel horizontal distance to the drone: `0` triangles emitted beyond `16 m` (zero interior clutter), smoothly illuminating a localized 3D caution lattice inside `16 m → 3.5 m`. |

### 6.2 Experimental / Prospective-Mode Elements (Ready for Battle Mode & Team Modes)

| Component | Status & Notes |
| :--- | :--- |
| **`BattleTacticalSeekerOverlayEffect`** | Multi-stage `Candidate → Acquiring (360° sweep + rotating seeker fins) → Locked (+ 3D projectile time-of-flight velocity lead pip) → OccludedHold / Reload` reticle; ready to bind directly to `Task 7.3` `BattleModeEngine`. |
| **`.glb`-Gated Sonar X-Ray Silhouette (`VK_COMPARE_OP_GREATER`)** | Renders 3D X-frame quadrotor wireframe, 4 rotor discs, scan diamond, expanding sonar echo rings, and `0.55 s` ghost trajectory spine *strictly behind `.glb` obstacles* (`0` open-sky bleed); ready for Battle Mode Map-Reveal power-up tuning. |
| **Alternative Peer Trail Variants (`TwinWingtipVortex`, `AfterburnerPlasma`, `TelemetryGhostTape`)** | Roll-coupled dual wingtip vortices, Mach-diamond boost plasma wake, and cadence-ticked ghost-lap coaching ribbon; ready for live A/B pilot evaluation and boost-state auto-switching. |
| **Combat World & Ego Events (Shield Hemisphere, Eliminations, Respawns, Capture Zones)** | Fresnel directional shield impact shell, ballistic shard elimination burst, helical respawn column, 24-segment territory capture cylinder, directional incoming hit peripheral arcs, and expiring status chips. |
| **Curvature/Speed-Coded 3D Racing Line & Staging Beacon** | Closed Catmull-Rom trajectory guide colored continuously by local turn curvature (emerald straight → cyan apex → coral braking zone) + vertical staging pad beacon. |

### 6.3 Explored & Deferred / Discarded Concepts

| Concept Explored | Outcome | Rationale |
| :--- | :--- | :--- |
| **Post-Composite Fullscreen Video+AR Bloom** | **Replaced by Pre-Composite HDR AR Bloom** | Blooming *after* compositing onto raw camera video makes bright overcast sky (`Y ~ 0.95`) bleed onto trees and washes out dark housing borders. Extracting strictly super-luminous (`> 1.02`) virtual HDR AR energy (`ar_fisheye_hdr`) into a 4-mip Dual-Kawase pyramid *before* camera compositing delivers rich optical lens scatter at only `~0.04 ms` GPU cost with zero sky bleed. |
| **Solid Opaque High-Thickness Neon Gate Slabs** | **Replaced** | Occludes up to `18%` of adjacent obstacle sightlines during close slalom turns and looks disconnected from real camera lighting; replaced by slim chamfered smoked-obsidian aero struts (`alpha ≈ 0.68–0.78`) with bright inlaid aperture filaments. |
| **Always-Visible Full-Perimeter Geofence Walls** | **Discarded** | Creates distracting horizontal grid lines across the horizon everywhere in the arena; replaced by the distance-reactive `16 m → 3.5 m` localized proximity lattice (`0` triangles when flying safely inside the arena). |
| **Center-Screen Floating Hit Numbers & Kill Banners** | **Discarded** | Dangerous in `25+ m/s` physical FPV flight where `200 ms` of boresight obstruction can hide a tree branch; replaced by world-anchored elimination bursts and strictly peripheral (`outer 8%`) directional hit arcs and top-margin toasts. |
| **Screen-Space Post-Process Distortion Shockwaves** | **Deferred** | Warping the raw fisheye camera pixels during a gate clear or hit violates Worldlock's untouched-video perceptual stability principle and can induce vestibular discomfort in FPV goggles; planar 3D translucent shockwave annuli achieve the punch without warping the real world. |

---

## 7. Significant Design Decisions, Performance Trade-Offs & Open Issues

### 7.1 Key Iteration Findings

1. **Coplanar 3D Billboard Pythagorean Depth-Sort Trap (Caught & Fixed in Iteration 2)**:
   - In Iteration 1, 3D world-billboarded text strokes and their smoked pill backing lay in the same plane orthogonal to the viewing ray, with the pill sorted at `r_center + 3 mm`. Because outer letters at horizontal offset `x = ±0.6 m` have Euclidean distance $\sqrt{r^2 + x^2} \approx r + 12\text{ mm} > r + 3\text{ mm}$ at `r = 15 m`, far-to-near sorting placed the dark pill *in front of* the first and last characters of wide labels!
   - **Resolution**: Glyph strokes are displaced `-1 cm` forward along the viewing normal, rendered as lightweight 2-strip feathered strokes (`60%` fewer vertices), and pinned to a shared label sort key while the smoked pill backing sorts at `+35 cm` bias—guaranteeing crisp edge-to-edge typography at all ranges and angles.
2. **Close-Flythrough `8×` MSAA Fill-Rate Guard (Caught & Fixed in Iteration 2)**:
   - When punching directly through a gate portal at `< 1.0 m` distance, un-culled translucent portal curtains and shockwave rings can cover all four `1024×1024` `8×` MSAA multiview faces simultaneously, spiking multiview GPU time from `0.34 ms` to `3.57 ms`.
   - **Resolution**: Per-segment near-camera distance culling (`d < 0.75–1.15 m`) + downstream airflow drift (`+2.6 m * u` along `+X_gate`) keeps shockwaves cleanly framing the peripheral aperture while dropping GPU time back under `< 0.45 ms`.
3. **Static `.glb` Occlusion VBO Upload Trade-Off**:
   - In `VulkanMultiviewPipeline`, vertex upload currently streams `occlusion_triangles_enu` + dynamic AR vertices into a single host-coherent VBO each frame. With standard decimated arena meshes (`15k–50k` tris), total GPU time is `0.31–0.45 ms`; with dense `214.8k`-triangle raw scanned meshes (`Scene 07`), multiview rasterization is `~1.31 ms`. Moving immutable `.glb` static occlusion triangles into a dedicated `DEVICE_LOCAL` static VBO (leaving only dynamic AR vertices in the per-frame streaming VBO) is a straightforward follow-up optimization when running `> 150k`-triangle meshes at `120 Hz`.

### 7.2 Quantitative Hardware GPU Benchmarks (NVIDIA RTX 4070 SUPER, `1280×720`, 4-Face `1024²` `8×` MSAA + Ray-LUT + HUD)

| Showcase Scene | Translucent Verts | X-Ray Verts | Screen HUD Verts | Multiview GPU (`ms`) | Ray-LUT + HUD (`ms`) | **Total GPU (`ms`)** | `< 1.0 ms` Budget |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | :---: |
| **`01_aero_pylon_gate`** (2 AeroPylon portals + banner) | `3,600` | `0` | `7,776` | `0.287` | `0.056` | **`0.343 ms`** | **PASS (`34%`)** |
| **`02_race_flight`** (4-gate course + shockwave + chevrons + racing line + split HUD) | `14,064` | `0` | `4,284` | `0.321` | `0.058` | **`0.379 ms`** | **PASS (`38%`)** |
| **`04_peer_lod_trails`** (5 simultaneous peers, 4 trail variants, 3D pills & off-screen cues) | `27,402` | `0` | `11,412` | `0.313` | `0.052` | **`0.365 ms`** | **PASS (`37%`)** |
| **`05_battle_xray`** (Seeker lock, lead pip, `.glb`-gated X-Ray silhouette, capture zone & vitals HUD) | `17,556` | `5,472` | `4,896` | `0.312` | `0.053` | **`0.366 ms`** | **PASS (`37%`)** |
| **`06_pickups_spatial`** (6 pickup archetypes + cooldown + burst + reactive geofence + beacons) | `27,894` | `0` | `12,024` | `0.339` | `0.068` | **`0.406 ms`** | **PASS (`41%`)** |
| **`07_real_rtx_scanned_glb`** (`214,838`-tri dense uncached RTX `.glb` + AeroPylon + Relic) | `4,392` | `0` | `11,736` | `1.307` | `0.067` | **`1.374 ms`** | *(Dense `215k` `.glb`)* |

### 7.3 Open Questions for Field-Flight & Game-Design Tuning

1. **Automatic vs. Manual `AmbientExposureProfile` Selection**: Currently `AmbientExposureProfile` is configured per scenario/session; sampling average decoded `NV12` `Y`-plane luma once per `0.5 s` (already available during ROI compute!) could smoothly auto-adapt between `kBrightDaylightGlare`, `kStandardOutdoor`, and `kTwilightHangar` as a drone flies from bright open sky under a dark portico overhang.
2. **X-Ray Reveal Cadence (Continuous vs. Strobe-Sampled)**: Continuous `VK_COMPARE_OP_GREATER` X-ray tracking gives maximum spatial clarity behind walls, whereas freezing the X-ray wireframe snapshot onto `1.0 Hz` radar sweeps might create higher tactical skill expression in competitive Battle Mode. Both can be driven directly by holding vs. updating `ResolvedPeerTargetView::fused_com_enu_m` on sonar ticks.
3. **OLED Goggle Binocular Margin Calibration**: The `5–8%` peripheral HUD inset works cleanly on `16:9` flat monitors and standard HDMI FPV goggles, but corner micro-vignetting varies across physical goggle optics (e.g., HDZero vs. Walksnail/Orqa OLEDs); adding a user-adjustable `hud_safe_margin_scale` (`0.85–1.15`) in Pilot Profiles is recommended during Milestone 9 field bring-up.
