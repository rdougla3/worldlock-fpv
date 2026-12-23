# AR FPV Drone System (`ar_fpv`)

Real-time **Video-See-Through Augmented Reality First-Person View (AR FPV)** C++20 monorepo targeting **≤ 30 ms** glass-to-glass latency (`720p120` / `1080p90–120`), exact exposure-midpoint pose stamping (`t_exp_mid_us`) over H.265 `PREFIX_SEI_NUT`, and 4-face `2×2` tilted-frustum `VK_KHR_multiview` + Kannala-Brandt ray-LUT compositing with static mesh depth occlusion.

## Documentation

1. **[docs/ar_fpv_source_of_truth.md](docs/ar_fpv_source_of_truth.md)** — **Authoritative normative specification** (replace-in-place active decisions, budgets, 116-byte `FramePoseHeader` wire layout, `ENU/FLU/RDF` frame contracts, and C++20 modular interfaces).
2. **[docs/ar_fpv_design_doc.md](docs/ar_fpv_design_doc.md)** — Architectural rationale, prior-art landscape, trade-off matrices, and post-MVP evolution seams.
3. **[docs/milestone_tasks.md](docs/milestone_tasks.md)** — Sequential task roadmap grouped by milestone with live current-position indicator.
4. **[docs/milestone_5_diagnostics_and_hardening.md](docs/milestone_5_diagnostics_and_hardening.md)** — Phase 2 (Milestone 5) comprehensive gate-stability & positional-accuracy target matrix, counterfactual blackbox diagnostics, and iterative remediation log.

## Quickstart on Ubuntu 24.04 LTS (`noble`)

### 1. Install C++20, Vulkan, DRM & Codec Dev Dependencies
```bash
./scripts/bootstrap_ubuntu_24_04.sh
```

### 2. Configure, Build & Run Milestone 1 + Milestone 2 Hardware Loopback Tests
```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
./build/sim/replay_runner/ar_fpv_replay_runner
./build/sim/loopback_profiler/ar_fpv_loopback_profiler          # 1280x720 @ 120 Hz headless
./build/sim/loopback_profiler/ar_fpv_loopback_profiler --1080p  # 1920x1080 @ 120 Hz headless
./build/sim/loopback_profiler/ar_fpv_loopback_profiler --window --frames 360  # Live 120 Hz X11 window
```

### 3. Bootstrap & Run Milestone 3 Outdoor SITL Stack (ROS 2 Jazzy + PX4 + Isaac Sim 6.0.1 + Pegasus 6.0)
```bash
./scripts/bootstrap_milestone3_ros2_apt.sh        # 1-time sudo apt install of ROS 2 Jazzy
./scripts/setup_milestone3_sitl_userspace.sh      # User-space install of PX4 v1.14.3, Isaac Sim 6.0.1 & Pegasus 6.0
source ./scripts/env_milestone3_sitl.sh           # Activates UDPv4 Fast-DDS + RTX Real-Time isaac_run

# Full automated two-process no-cheat SITL validation + 400 deg/s pixel-slip & tree-occlusion IoU grader:
./scripts/run_milestone3_sitl_validation.sh
./scripts/run_milestone3_sitl_validation.sh --window  # With live immediate-mode Vulkan AR window
```

### 4. Run Milestone 4 Direct `DRM/KMS` Goggle Scanout, Live ExpressLRS Acro Flight & Tier B1/B2 Benchmark
```bash
# Audit / acquire bare-metal VK_EXT_acquire_drm_display + DRM_MODE_PAGE_FLIP_ASYNC scanout on card1-HDMI-A-1:
./build/sim/loopback_profiler/ar_fpv_loopback_profiler --drm --frames 120

# Live pilot-in-the-loop USB HID ExpressLRS + PX4 v1.14.3 + Pegasus 6.0 Acro Flight (--window and/or --drm):
# Automatically prints a full Phase 2 Flight Performance & Counterfactual Diagnostic Scorecard on window close!
./scripts/run_milestone4_live_acro.sh --window
./scripts/run_milestone4_live_acro.sh --drm --window

# Phase 2 Automated Dynamic PhysX Stress Flight (Hover -> High-Rate Acro Slalom -> Hard Ground Crash) + Gate Enforcement:
./scripts/run_milestone4_live_acro.sh --stress-test --enforce-gates

# Re-analyze any recorded flight blackbox standalone:
./build/tools/perf_analyzer/ar_fpv_perf_analyzer \
  --gt-dir sim/grader/generated/live_px4_acro/gt_blackbox \
  --ar-dir sim/grader/generated/live_px4_acro/bridge_log

# Quantitative Tier B1 (~40 g Single-RTK + IMU) vs. Tier B2 (~80 g OpenVINS Stereo VIO + Single-RTK) benchmark:
./build/sim/benchmark/ar_fpv_tier_b1_b2_benchmark
```
