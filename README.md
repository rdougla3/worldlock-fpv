# AR FPV Drone System (`ar_fpv`)

Real-time **Video-See-Through Augmented Reality First-Person View (AR FPV)** C++20 monorepo targeting **≤ 30 ms** glass-to-glass latency (`720p120` / `1080p90–120`), exact exposure-midpoint pose stamping (`t_exp_mid_us`) over H.265 `PREFIX_SEI_NUT`, 4-face `2×2` tilted-frustum `VK_KHR_multiview` + Kannala-Brandt ray-LUT compositing with scanned `.glb` static mesh occlusion, a 5-stage Linux Desktop Groundstation (`ar_fpv_gsd`), and multi-drone `1PPS` + zero-copy Vulkan ROI CV peer tracking with modular AR gameplay effects (continuous spline airplane contrails, distant diamond reticles, and ammo-gated Battle Mode lock-on brackets).

## Documentation

1. **[docs/ar_fpv_source_of_truth.md](docs/ar_fpv_source_of_truth.md)** — **Authoritative normative specification** (replace-in-place active decisions, budgets, 116-byte `FramePoseHeader` wire layout, `ENU/FLU/RDF` frame contracts, and C++20 modular interfaces).
2. **[docs/ar_fpv_design_doc.md](docs/ar_fpv_design_doc.md)** — Architectural rationale, prior-art landscape, trade-off matrices, and evolution seams.
3. **[docs/milestone_tasks.md](docs/milestone_tasks.md)** — **4-Phase (`Milestones 1–9`) project roadmap** covering single-drone world-lock core (`Phase 1`), estimator & `.glb` mapping hardening (`Phase 2`), Groundstation & multi-drone AR game modes (`Phase 3`), and custom PCB/CAD fab & physical field bring-up (`Phase 4`).
4. **[docs/groundstation_and_multi_drone_ar.md](docs/groundstation_and_multi_drone_ar.md)** — Phase 3 architecture reference: 5-stage `ar_fpv_gsd` HTTP/WebSocket daemon & desktop app, per-pilot `CompositorSessionPool` isolation, `1PPS` + 4-plugin zero-copy Vulkan ROI CoM peer tracking, continuous spline airplane contrails, and `IPeerOverlayEffect` / `EgoGameplayOverlayState` Battle Mode seams.
5. **[docs/audit/milestone_5_diagnostics_and_hardening.md](docs/audit/milestone_5_diagnostics_and_hardening.md)** — Phase 2 (`Milestone 5`) 18-gate target matrix, counterfactual blackbox diagnostics, and Round 1–4 remediation log (with [docs/audit/milestone_5_hardening_audit.md](docs/audit/milestone_5_hardening_audit.md)).
6. **[docs/arena_mapping_pipeline.md](docs/arena_mapping_pipeline.md)** — Pre-flight `WGS84 GeoJSON` geofencing, `6–8 min` 6S tame oblique flight planner, single-camera RTK-SfM/MVS + 3D TSDF/QEM `.glb` mesher, and `16/16` Isaac `RTX` + `18/18` live `PX4` scanned-mesh closure (with [docs/audit/arena_mapping_phase1_hardening.md](docs/audit/arena_mapping_phase1_hardening.md)).
7. **[hardware/physical_drone_bom.md](hardware/physical_drone_bom.md)**, **[hardware/README.md](hardware/README.md)** — Phase 4 (`Milestone 8`) finalized `~85.7 g` single-camera CM5 BOM, Rev 0.3 4-layer Orange Pi CM5 carrier PCB + breakaway `ICM-42688-P` SPI IMU panel (`48`-gate JLCPCB packet & energy-conserving Ngspice power-stage cross-validation audit), CNC/3DP nose housings, AOS 5 V5.1 mount, and portable ground mast CAD (with [docs/audit/pcb_and_spice_cross_validation_audit.md](docs/audit/pcb_and_spice_cross_validation_audit.md)).
8. **[docs/visual_design_system.md](docs/visual_design_system.md)** — **Worldlock Visual Design System & Effect Library ("Aero-Optical Telemetry")**: dual-polarity optical tokens, exposure adaptation, 4-layer Vulkan multiview/X-ray/screen-HUD compositing (`< 0.41 ms` GPU), peer LOD & trail variants, architectural race gates & continuous portal transitions, prospective Battle Mode seekers & `.glb`-gated X-ray reveals, 6 pickup archetypes, reactive spatial UI, and the `ar_fpv_visual_showcase` preview harness.

---

## Quickstart on Ubuntu 24.04 LTS (`noble`)

### 1. Install C++20, Vulkan, DRM & Codec Dev Dependencies
```bash
./scripts/bootstrap_ubuntu_24_04.sh
```

### 2. Configure, Build & Run Core CTest, Replay & 120 Hz Hardware Loopback Suites
```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure

./build/sim/replay_runner/ar_fpv_replay_runner
./build/sim/loopback_profiler/ar_fpv_loopback_profiler                        # 1280x720 @ 120 Hz headless
./build/sim/loopback_profiler/ar_fpv_loopback_profiler --1080p                # 1920x1080 @ 120 Hz headless
./build/sim/loopback_profiler/ar_fpv_loopback_profiler --window --frames 360  # Live 120 Hz X11 window
```

### 3. Bootstrap & Run Outdoor SITL Stack (ROS 2 Jazzy + PX4 v1.14.3 + Isaac Sim 6.0.1 + Pegasus 6.0)
```bash
./scripts/bootstrap_ros2_jazzy_apt.sh             # 1-time sudo apt install of ROS 2 Jazzy
./scripts/setup_isaac_px4_sitl_userspace.sh       # User-space install of PX4 v1.14.3, Isaac Sim 6.0.1 & Pegasus 6.0
source ./scripts/env_isaac_ros2_sitl.sh           # Activates UDPv4 Fast-DDS + RTX Real-Time isaac_run

# Automated two-process no-cheat outdoor SITL validation + 400 deg/s pixel-slip & tree-occlusion IoU grader:
./scripts/run_outdoor_sitl_validation.sh
./scripts/run_outdoor_sitl_validation.sh --window  # With live immediate-mode Vulkan AR window
```

### 4. Direct `DRM/KMS` Goggle Scanout, Live ExpressLRS `PX4` Acro Flight & 18-Gate Blackbox Analyzer
```bash
# Audit / acquire bare-metal VK_EXT_acquire_drm_display + DRM_MODE_PAGE_FLIP_ASYNC scanout on card1-HDMI-A-1:
./build/sim/loopback_profiler/ar_fpv_loopback_profiler --drm --frames 120

# Live pilot-in-the-loop USB HID ExpressLRS + PX4 v1.14.3 + Pegasus 6.0 Acro Flight (--window and/or --drm):
./scripts/run_live_px4_acro_sitl.sh --window
./scripts/run_live_px4_acro_sitl.sh --drm --window

# Automated Dynamic PhysX Stress Flight (Hover -> High-Rate Acro Slalom -> Hard Ground Crash) + 18-Gate Enforcement:
./scripts/run_live_px4_acro_sitl.sh --stress-test --enforce-gates

# Re-analyze any recorded flight blackbox standalone:
./build/tools/perf_analyzer/ar_fpv_perf_analyzer \
  --gt-dir sim/grader/generated/live_px4_acro/gt_blackbox \
  --ar-dir sim/grader/generated/live_px4_acro/bridge_log

# Quantitative Tier B1 (~40 g Single-RTK + IMU) vs. Tier B2 (~85 g Stereo VIO + Single-RTK) canopy benchmark:
./build/sim/benchmark/ar_fpv_tier_b1_b2_benchmark
```

### 5. Pre-Flight Single-Camera RTK-SfM/MVS Arena Mapping & Scanned-Mesh `PX4` Validation
```bash
# 6/6 mapping counterfactual suite (CF-M1..CF-M6) + 16/16 Mesh-vs-GT accuracy gate enforcement:
./build/tools/arena_mapper/ar_fpv_mapping_counterfactual_bench --enforce-gates

# End-to-end C++ synthetic single-camera RTK-SfM/MVS reconstruction + 16/16 gate evaluation:
./build/tools/arena_mapper/ar_fpv_arena_mapper --synthetic-self-test --out-glb /tmp/scanned_arena.glb
./build/tools/arena_mapper/ar_fpv_mesh_evaluator --scanned-glb /tmp/scanned_arena.glb --enforce-gates

# Uncached NVIDIA Isaac Sim 6.0.1 (RTX - Real-Time) 6S tame mapping flight -> single-camera .glb reconstruction:
source ./scripts/env_isaac_ros2_sitl.sh
isaac_run ./sim/isaac_pegasus/run_isaac_mapping_flight.py --enforce-gates

# Live PX4 v1.14.3 EKF2 (fpv5_6s) dynamic acro stress flights (corridor & free3d) using the scanned RTX .glb:
./scripts/run_live_px4_acro_sitl.sh \
  --stress-test --acro-profile corridor --airframe fpv5_6s --ekf-source px4_ekf2 \
  --clock-offset-us 8000 --rf-loss-pct 2.0 --rtk-mode multipath \
  --arena-preset compound_urban_park \
  --override-occlusion-glb sim/grader/generated/isaac_rtx_mapping/scanned_isaac_rtx_arena.glb \
  --record-occlusion-depth --enforce-gates
```

### 6. Linux Desktop Groundstation Daemon (`ar_fpv_gsd`) & 5-Stage Operations UI
```bash
# Install frontend dependencies (and optional Tauri v2 WebKitGTK packaging headers):
./scripts/bootstrap_groundstation_desktop.sh

# Launch the C++20 Groundstation HTTP/WebSocket/SQLite daemon (default 127.0.0.1:8765):
./build/groundstation/daemon/ar_fpv_gsd --data-dir ./groundstation_data --port 8765

# In a second terminal, launch the interactive 5-stage Groundstation web/desktop UI:
cd groundstation/app && npm run dev
```

### 7. Multi-Drone Peer AR Contrail & Pluggable Zero-Copy ROI Tracking SITL
```bash
# Verify offline 9,161-parameter MicroHeatmapCnn weights & run unit + Vulkan Compute parity tests:
python3 tools/peer_cnn_trainer/train_micro_quad_cnn.py --verify
./build/tests/test_peer_drone_roi_and_trails

# Full 2-drone lead-chase NVIDIA Isaac Sim 6.0.1 (RTX - Real-Time) SITL + CoM slip & >15 Hz shake grader:
./scripts/run_multi_drone_sitl_validation.sh --peer-tracker chrominance_beacon
./scripts/run_multi_drone_sitl_validation.sh --peer-tracker chrominance_strobe
./scripts/run_multi_drone_sitl_validation.sh --peer-tracker micro_heatmap_cnn
./scripts/run_multi_drone_sitl_validation.sh --peer-tracker ego_motion_contrast
```
