# Milestone 5 (Phase 2) — Flight Blackbox Diagnostics, Stability Targets & Iterative Hardening

> [!IMPORTANT]
> **Purpose of This Document:**
> Physical 5" airframe and `WFB-ng` RF bring-up are deferred to **Phase 3 (Milestone 6)** until live dynamic flight registration, temporal gate stability, 3D positional accuracy, high-G/crash resilience, and occlusion fidelity are exhaustively characterized and hardened under human pilot-in-the-loop and fault-injected stress regimes.
> - Normative wire/frame/interface contracts remain in [ar_fpv_source_of_truth.md](ar_fpv_source_of_truth.md).
> - Sequential project tracking lives in [milestone_tasks.md](milestone_tasks.md).
> - This document defines the **comprehensive Milestone 5 quantitative target matrix**, **counterfactual diagnostic equations**, and **round-by-round root-cause & remediation log**.

---

## 1. Comprehensive Quantitative Target Matrix (Gate Stability & Positional Accuracy)

A single flight-averaged pixel-slip RMS value can mask severe failure modes (e.g., `60–120 Hz` visual gate buzz during hover, `1–5 Hz` low-frequency "breathing" during bank reversals, or `8–12 cm` 3D translation drift that looks small on a gate `25 m` away yet shifts a gate post by `35+ px` during a `1.5 m` close fly-through and breaks tree-trunk depth ordering).

Milestone 5 evaluates every flight across **five orthogonal assessment categories**, combining our **currently enforced Round 1 hardened targets** with **expanded Round 2+ gate-stability and 3D positional-accuracy targets**:

### A. Temporal Gate Stability Targets (Anti-Shake, Anti-Swim & Anti-Shimmer)

| Metric | Mathematical Definition | Active Target (`720p120` / `1080p120`) | Status in `ar_fpv_perf_analyzer` | What Failure Mode It Catches |
| :--- | :--- | :--- | :---: | :--- |
| **Hover / Steady-Cruise High-Freq Shake** | $\sigma_{\Delta^2 e,\text{hover}} = \text{RMS}\!\left(\frac{\mathbf{e}_k - 2\mathbf{e}_{k-1} + \mathbf{e}_{k-2}}{\sqrt{6}}\right)$ for $\|\boldsymbol{\omega}\| < 60^\circ/\text{s}$ | **`≤ 0.20 px` RMS** (hard ceiling `≤ 0.35 px`) | **Enforced (`0.121 px`)** | `200 Hz` GNSS/EKF discrete position-staircase steps & white gyro noise buzz. |
| **Full-Flight High-Freq Gate Shake (`> 15 Hz`)** | Second-difference residual $\sigma_{\Delta^2 e}$ across all non-impact frames | **`≤ 0.35 px` RMS** | **Enforced (`0.176 px`)** | Frame-to-frame spline knot discontinuities, DDS queue starvation, IMU sub-step aliasing. |
| **Mid-Band Gate "Swim" / Breathing (`0.5–15 Hz`)** | Low-pass residual $\text{RMS}(\mathbf{e}_{\text{LP},k})$ after subtracting static bias & `> 15 Hz` jitter | **`≤ 1.25 px` RMS** (`P95 ≤ 2.00 px`) | *Add in Round 2* | Attitude-coupled pendulum swing from camera/GNSS lever-arm residuals or gyro scale error. |
| **60-Second Stationary Pad/Hover Drift** | $\|\bar{\mathbf{u}}(t_0 + 60\text{ s}) - \bar{\mathbf{u}}(t_0)\|$ on stationary/hover gate centroids | **`≤ 0.25 px`** (`≤ 0.04°` yaw creep) | *Add in Round 2* | Uncompensated residual camera-IMU gyro bias random walk or thermal drift. |
| **Pose Spline Bracketed Coverage** | Fraction of encoded frames resolved via `PoseLookupMode::kExactCubicSpline` | **`≥ 99.0%`** (gate `≥ 98.0%`) | **Enforced (`100.0%`)** | Camera timestamp ahead of 1 kHz IMU tail causing noisy `ConstantTwistFallback` extrapolation. |
| **`Policy β` Coast-to-Recovery Snap** | Peak inter-frame jump $\|\mathbf{e}_{k} - \mathbf{e}_{k-1}\|$ when recovering from 1–2 dropped SEIs | **`< 2.50 px` peak** | *Add in Round 2* | Visible gate "pop" when exiting 2-frame local-`RDF` twist coasting after RF burst loss. |
| **Occlusion & Gate-Edge Temporal Shimmer** | `%` of silhouette boundary pixels toggling state spuriously across consecutive hover frames | **`< 0.50%` boundary px** | *Add in Round 2* | Sub-pixel `D32_SFLOAT` depth-feather quantization chatter along tree trunks. |

### B. 3D Positional & Kinematic Accuracy Targets (Metric `ENU` & Close-Proximity Parallax)

| Metric | Mathematical Definition | Active Target | Status in `ar_fpv_perf_analyzer` | What Failure Mode It Catches |
| :--- | :--- | :--- | :---: | :--- |
| **3D Camera Optical-Center `ENU` RMSE** | $\text{RMSE}(\|\hat{\mathbf{p}}_{\text{cam}}^{\text{ENU}}(t_k) - \mathbf{p}_{\text{cam,gt}}^{\text{ENU}}(t_k)\|)$ | **`≤ 2.5 cm` RMSE** (`P95 ≤ 4.0 cm`, budget `≤ 3.0 cm`) | *Add direct `cm` readout in Round 2* | Global RTK/VIO translation drift masked when viewing distant (`> 15 m`) gates. |
| **Vertical `Z` ("Ground-Lock") Accuracy** | $\text{RMSE}(\|\hat{z}_{\text{cam}}^{\text{ENU}} - z_{\text{cam,gt}}^{\text{ENU}}\|)$ relative to `(0,0,0)` Launch Pad | **`≤ 2.0 cm` RMSE** (`P95 ≤ 3.5 cm`) | *Add in Round 2* | Gates floating above grass or sinking underground (datum mismatch, baro leak, accel `Z` bias). |
| **Translation-Only Counterfactual Slip** | Reprojection error at $(R_{\text{gt}}(t_k), \hat{\mathbf{p}}_{\text{cam}}(t_k))$ vs. $T_{\text{gt}}(t_k)$ | **`≤ 0.75 px` RMS** overall | **Tracked (`0.339 px`)** | Isolates pure 3D position error contribution to screen-space gate displacement. |
| **Near-Field Gate-Threading Slip (`1.5–5.0 m`)** | Screen-space corner RMS restricted to frames with gate distance $d \in [1.5, 5.0]\text{ m}$ | **`< 2.50 px` RMS** (`P95 < 4.00 px`) | *Add range-binning in Round 2* | Close-proximity parallax shift ($\Delta u \propto f_{\text{eq}}\,\Delta p / Z$) right as the quad threads a gate! |
| **High-Rate Centripetal Lever-Arm Coupling** | Ratio $\frac{\text{RMSE}(\|\mathbf{e}_p\| \mid \|\boldsymbol{\omega}\| \ge 250^\circ/\text{s})}{\text{RMSE}(\|\mathbf{e}_p\| \mid \|\boldsymbol{\omega}\| < 100^\circ/\text{s})}$ | **`≤ 3.0 cm` @ `400°/s`** (`ratio < 1.5×`) | *Add in Round 2* | Error in $\mathbf{p}_{\text{cam}}^{\text{body}}$ or $\mathbf{p}_{\text{gnss}}^{\text{body}}$ turning fast rolls/yaws into false lateral position swings. |
| **Along-Ray Depth-Ordering Accuracy** | $\text{RMSE}(\|\hat{\mathbf{d}}_{\text{ray}}^\top(\hat{\mathbf{p}}_{\text{cam}} - \mathbf{p}_{\text{cam,gt}})\|)$ near obstacle silhouettes | **`≤ 3.0 cm` RMS** | *Add in Round 2* | False front/back occlusion pop-through when a virtual gate sits `< 0.5 m` behind a physical tree. |

### C. Dynamic Attitude, Timing, Crash & Occlusion Targets

| Metric | Active Target | Round 1 Hardened Result | Notes |
| :--- | :--- | :---: | :--- |
| **Effective Pose-to-Photon Lag ($\Delta t_{\text{eff}}$)** | **`\|Δt_eff\| ≤ 0.5 ms`** (gate `≤ 1.0 ms`) | **`+0.00 ms`** | `SE(3)` cross-correlation minimum across $\tau \in [-50, +50]\text{ ms}$. |
| **Overall Dynamic Registration Slip** | **`< 3.00 px` RMS** (`P95 < 4.00 px`) | **`1.333 px` RMS** (`1.691 px` P95) | Measured across `509.6°/s` peak dynamic PX4 + PhysX flight with visible rotors. |
| **High-Rate Acro Slip (`\|ω\| ≥ 250°/s`)** | **`< 3.00 px` RMS** | **`1.263 px` RMS** | Rate-binned dynamic maneuvering accuracy. |
| **Hard-Impact / Crash Transient (`> 3.8 G`)** | **`< 5.00 px` Peak**, **`≤ 25 ms` recovery** | **`2.296 px` Peak**, **`8.3 ms` recovery** | Tested across `23–33 G` PhysX ground-impact rebounds. |
| **World-Mesh Tree Occlusion Accuracy** | **`> 0.950` Mean IoU**, **`≥ 0.900` P05 IoU** | **`0.9531` Mean IoU** | Static `.glb` (`≤ 1.5 cm` obstacle Hausdorff) vs. zero-latency RTX ray depth. |
| **SITL-Only Rig Sanity (Peripheral Rotor FOV)** | **`≤ 15.0%` swept FOV**, **`≤ 0.05%` frame-to-frame delta** | **`13.54%` FOV**, **`0.0000%` delta** | Simulation-only rig lock check (keeps spinning rotors visible in frame corners with zero body-to-camera drift). |

---

## 2. Counterfactual Diagnostic Architecture (`tools/perf_analyzer/`)

To prevent guesswork when tuning estimators, splines, or shaders, [perf_analyzer.cpp](../tools/perf_analyzer/perf_analyzer.cpp) (`ar_fpv_perf_analyzer`) records zero-GPU-readback flight blackboxes (`hidden_gt_log.json` + `ar_output_log.json`) on every live ExpressLRS session and automated stress test, decomposing screen-space error $\mathbf{e}_{k,i} = \pi_{\text{kb4}}(\hat{T}_{\text{cam}\leftarrow\text{world}}(t_k)\,\mathbf{g}_i) - \pi_{\text{kb4}}(T_{\text{cam}\leftarrow\text{world}}^{\text{gt}}(t_{\text{render},k})\,\mathbf{g}_i)$ via four counterfactual operations:

```mermaid
flowchart LR
    BB["Dual Flight Blackbox\n(Render-Time GT + Bridge SEI Log)"] --> J["1. Second-Difference High-Pass\n(e_k - 2e_{k-1} + e_{k-2}) / sqrt(6)\nIsolates >15 Hz Gate Shake"]
    BB --> T["2. SE(3) Time-Shift Sweep tau*\nargmin_tau RMS(T_est(t_k), T_gt(t_k + tau))\nIsolates Pipeline/Clock Lag (ms & px)"]
    BB --> CF["3. Counterfactual Pose Split\nRot-Only: (R_est, p_gt)\nTrans-Only: (R_gt, p_est)"]
    BB --> CR["4. Regime & Impact Slicing\nHover | <100 | 100-250 | 250+ deg/s\nCrash Impulses (>3.8 G) & Rig Sanity"]
```

1. **Why Second-Difference Residual Jitter ($\Delta^2 \mathbf{e}_k / \sqrt{6}$)?**
   - Raw gate pixel velocity is dominated by intentional pilot stick inputs (`400°–500°/s`), while first differences still contain slow drift slopes. Taking the second temporal difference of the *error residual* $\mathbf{e}_k$ cancels both constant bias and linear drift slopes, while normalizing by $\sqrt{1^2 + (-2)^2 + 1^2} = \sqrt{6}$ ensures independent white pixel noise of standard deviation $\sigma$ reports exact $\sigma$ in pixels.
2. **Why `SE(3)` Cross-Correlated Effective Lag ($\tau^\star$)?**
   - At `400°/s` on a `720p` `140°` fisheye (`fx = 611.15 px`), `1 ms` of uncompensated latency produces `~4.3 px` of pure rotational-looking error. Sweeping $\tau \in [-50, +50]\text{ ms}$ against interpolated $T_{\text{gt}}(t_{\text{render},k} + \tau)$ immediately separates **timing/buffer lag** (`timing_lag_attributed_px`) from true **attitude/gyro integration error** (`lag_compensated_slip_rms_px`).

---

## 3. Round 1 Diagnostics, Root Causes & Remediations (Completed)

### Context: What Live Pilot Testing Revealed
While Milestone 3's smooth $C^2$ scripted trajectory passed `1.154 px` RMS, flying live human pilot-in-the-loop ExpressLRS Acro (`OpenTX FrSky Taranis Joystick` driving live PX4 `v1.14.3` + Pegasus `6.0` PhysX rigid-body dynamics) immediately surfaced three visual defects:
1. **Noticeable high-frequency gate shaking** even in steady hover and straight cruise.
2. **Large gate movement/whiplash during fast stick reversals and especially during crashes.**
3. **The simulated quadrotor airframe periodically sliding across the camera view** during forward acceleration and hard maneuvers.

### Round 1 Baseline Counterfactual Diagnosis (`--stress-test --legacy-baseline`)
Running `ar_fpv_perf_analyzer` across a repeatable `7.89 s` (`948`-frame) dynamic PX4 + PhysX stress flight (`pad_ritual` → `2.35 m` hover → `500°+/s` acro slalom → `> 23 G` ground-impact crash) pinpointed four distinct bugs:

| Finding Rank | Subsystem | Baseline Diagnostic Evidence | Underlying Root Cause |
| :---: | :--- | :--- | :--- |
| **1** | **Pipeline Timing & Non-Causal IMU** (`CRITICAL`) | `Eff. Lag = +27.50 ms`, accounting for **`64.15 px`** of the `68.75 px` total RMS slip; **`0.0%` `ExactCubicSpline`** (`100%` `TwistFallback`). | 1) Live flight skipped the scripted `clock_sync` wiggle, leaving `+8.0 ms` uncalibrated clock offset (`t_cam > t_imu_latest`, forcing `100%` `TwistFallback`).<br>2) `cam.set_world_pose()` ran *after* `sim_app.update()` (`+8.33 ms` lag) and ignored Omniverse Hydra's 2-tick `OgnSdPostRenderVarToHost` async readback FIFO (`+16.67 ms` lag).<br>3) Publishing IMU samples to `t_curr + 6.5 ms` used *current* tick `ω` for future timestamps (`72%` of each frame carried stale zero-order-hold gyro data). |
| **2** | **Crash & High-G Tail Propagation** (`HIGH`) | **`190.52 px` peak slip** (`98.19 px` RMS, `133.3 ms` recovery) across `> 3.8 G` crash frames; `4.60 px` lag-compensated residual. | [pose_ring_buffer.cpp](../core/pose_buffer/pose_ring_buffer.cpp) (`ImuPropagatedPoseProvider::rebuild_propagated_tail_locked`) integrated body position with **constant velocity** (`p + v * dt`), completely ignoring `1 kHz` specific force (`imu.accel_mps2`) and using first-order Euler gyro steps across `20–65 G` impacts. |
| **3** | **High-Frequency Gate Shake** (`HIGH`) | **`3.879 px` RMS** high-freq shake overall; **`0.947 px` RMS** in calm hover (`2.7×` over budget). | `ImuPropagatedPoseProvider::push_delayed_fused_state` hard-reset `anchor_state_` to every raw `200 Hz` (`5 ms`) noisy GNSS/EKF sample (`±4–15 mm` discrete steps), injecting `60–120 Hz` staircase jitter directly into camera translation. |
| **4** | **SITL Detached Camera Prim** (`SITL_HARNESS_BUG`) | Airframe obstructed up to `100%` FOV on `948` frames with dynamic relative shift. | `/World/FpvFisheyeCamera` was spawned as an unparented world-root prim updated *after* `sim_app.update()`, letting PhysX advance `/World/quadrotor` by `v * dt` (`10–20 cm`) over the lens during forward flight and crashes. |

*(Additionally, an `INT32` IEEE-754 float-union bit-packing bug in `MAVLink PARAM_SET` for `COM_RC_IN_MODE = 1` was fixed in [run_live_px4_acro_sitl.py](../sim/isaac_pegasus/run_live_px4_acro_sitl.py), restoring uninterrupted USB HID ExpressLRS manual control and Acro arming on `CH5`.)*

### Round 1 Remediations Applied

1. **Core C++20 Estimator Hardening ([pose_ring_buffer.hpp](../core/pose_buffer/pose_ring_buffer.hpp), [pose_ring_buffer.cpp](../core/pose_buffer/pose_ring_buffer.cpp)):**
   - **1 kHz Specific-Force & Centripetal Tail Integration:** `rebuild_propagated_tail_locked()` now integrates unbiased `1 kHz` camera-SPI specific force (`imu.accel_mps2 - b_a_cam_rdf_`), subtracting gravity and camera lever-arm centripetal acceleration $\boldsymbol{\omega}_{\text{body}} \times (\boldsymbol{\omega}_{\text{body}} \times \mathbf{p}_{\text{cam}}^{\text{body}})$ to propagate both $\mathbf{v}_{\text{world}}$ and $\mathbf{p}_{\text{body}}$ across high-G turns and ground-impact shocks, paired with a bounded residual accelerometer-bias observer.
   - **Trapezoidal Midpoint `SO(3)` Integration:** Replaced first-order rectangle gyro steps with midpoint angular velocity $\frac{1}{2}(\boldsymbol{\omega}_{k-1} + \boldsymbol{\omega}_k)\,\Delta t$.
   - **Adaptive Complementary `200 Hz` Anchor Blending:** Replaced hard `5 ms` EKF anchor resets with adaptive innovation blending (`α_pos = 0.28` for sub-`2 cm` white GNSS noise, scaling smoothly to `1.0` above `6 cm` genuine innovations), suppressing `200 Hz` staircase buzz without adding phase lag to world-locked exposure lookups.
2. **Rigid USD Body Parenting & Visible Spinning Rotors ([run_live_px4_acro_sitl.py](../sim/isaac_pegasus/run_live_px4_acro_sitl.py)):**
   - Parented `/World/quadrotor/body/FpvFisheyeCamera` directly as a rigid USD child (`cam.set_local_pose` at `x = +0.11 m`, verified `3.24 cm` ahead of `iris.usd`'s `+0.0776 m` central fuselage nose) while keeping the **full airframe and spinning rotor visual meshes visible**.
   - Peripheral front-rotor sweep stays locked at **`13.542%` swept-box FOV (`< 0.5%` instantaneous blade pixels in lower corners) with `0.0000%` frame-to-frame relative shift** across `509.6°/s` rolls and `33.15 G` crashes.
3. **Causal Hydra Buffer Timestamping & Sub-Stepped `SO(3)` IMU Synthesis ([run_live_px4_acro_sitl.py](../sim/isaac_pegasus/run_live_px4_acro_sitl.py)):**
   - Paired each frame emerging from Omniverse Hydra's 2-tick `OgnSdPostRenderVarToHost` FIFO with its exact exposure tick timestamp (`t_{k-2}`), and synthesized `1 kHz` IMU samples strictly causally across `[t_{k-1}, t_k]` via exact `SO(3)` chord interpolation—restoring **`100.0%` `ExactCubicSpline`** coverage with `+16.67 ms` of real causal post-exposure IMU knots.

### Round 1 Verified Before vs. After Scorecard

| Diagnostic Metric (`7.89 s` Stress Flight + Crash) | Round 1 Baseline (Before) | Round 1 Hardened (After, Rotors Visible) | Improvement Factor | Target Gate |
| :--- | :---: | :---: | :---: | :---: |
| **Hover / Cruise Gate Shake (`> 15 Hz`)** | `0.947 px` RMS | **`0.121 px` RMS** | **`7.8×` smoother** | `≤ 0.20–0.35 px` (**PASS**) |
| **Overall High-Freq Gate Shake (`> 15 Hz`)** | `3.879 px` RMS | **`0.176 px` RMS** | **`22.0×` smoother** | `≤ 0.35 px` (**PASS**) |
| **`ExactCubicSpline` Knot Health** | `0.0%` (`100%` fallback) | **`100.0%`** (`0` fallback) | **Full spline lock** | `≥ 98.0%` (**PASS**) |
| **Effective Pose-to-Photon Lag ($\Delta t_{\text{eff}}$)** | `+27.50 ms` (`64.15 px`) | **`+0.00 ms`** (`0.007 px`) | **Lag eliminated** | `\|Δt_eff\| ≤ 1.0 ms` (**PASS**) |
| **Overall Dynamic Slip (`509.6°/s` peak)** | `68.745 px` RMS (`153.0 px` P95) | **`1.333 px` RMS** (`1.691 px` P95) | **`51.6×` lower slip** | `< 3.00 px` (**PASS**) |
| **High-Rate Acro Slip (`≥ 250°/s`)** | `188.511 px` RMS | **`1.263 px` RMS** | **`149.3×` lower slip** | `< 3.00 px` (**PASS**) |
| **Hard Crash Slip (`23–65 G` Ground Impact)** | `98.192 px` RMS (`190.5 px` peak) | **`1.441 px` RMS** (`2.296 px` peak, `8.3 ms` rec) | **`83.0×` lower peak** | `< 5.00 px` (**PASS**) |
| **Translation-Only Counterfactual Slip** | `1.615 px` RMS | **`0.339 px` RMS** | **`4.8×` tighter** | `≤ 0.75 px` (**PASS**) |
| *SITL Rig Sanity (Visible Rotor Envelope)* | *`up to 100%` FOV (drifting)* | *`13.54%` swept (`0.0000%` delta)* | *Locked rigid* | *`≤ 15.0%` & `≤ 0.05%` delta* |

---

## 4. Round 2+ Diagnostic & Hardening Backlog (`📍 NEXT IN MILESTONE 5`)

1. **Round 2A — Expand `ar_fpv_perf_analyzer` with Direct Metric Positional & Mid-Band Swim Readouts:**
   - Add direct **3D Camera `ENU` Position RMSE (`cm`)**, **Vertical `Z` Ground-Lock Error (`cm`)**, **Near-Field Gate-Threading Slip (`1.5–5.0 m` range bin)**, **High-Rate Lever-Arm Coupling Ratio**, **Mid-Band (`0.5–15 Hz`) Gate Swim**, and **`Policy β` Coast-Exit Snap (`px`)** to [perf_analyzer.hpp](../tools/perf_analyzer/perf_analyzer.hpp).
2. **Round 2B — Live PX4 `EKF2` Loop-Closure & Realistic Perturbation Stress Sweeps:**
   - Replace synthetic `4 mm` Gaussian EKF state taps in live mode with actual MAVLink/uORB PX4 `EKF2` fused `NED/FRD` estimates (plus realistic `10 ms` fusion transport delay, online visual-inertial clock-offset estimation under `--clock-offset-us 8000`, `2%` `UdpLinkEmulator` RF packet loss bursts, and `--rtk-mode multipath`/`dropout`).
3. **Round 2C — Agile 5" 6S Airframe Dynamics Profile in Pegasus:**
   - Tune a lightweight `600 g` 5" 6S `MultirotorConfig` (`10:1` thrust-to-weight, fast rotor time constant, higher drag/propwash authority) alongside the `1.5 kg` 3DR Iris baseline so manual ExpressLRS gate racing exercises authentic 5" snap-stop jerk and G-onset rates.
4. **Round 2D — Dynamic Close-Proximity Tree-Slalom Occlusion & Boundary-Shimmer Audit:**
   - Record full mask/depth windows during tight pilot-flown tree slaloms (`< 1.5 m` trunk clearance) to measure `P05` worst-frame occlusion IoU and boundary-pixel temporal shimmer.
