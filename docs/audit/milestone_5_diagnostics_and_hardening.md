# Milestone 5 (Phase 2) — Flight Blackbox Diagnostics, Stability Targets & Iterative Hardening

> [!IMPORTANT]
> **Purpose of This Document:**
> Physical 5" airframe and `WFB-ng` RF bring-up are deferred to **Phase 3 (Milestone 6)** until live dynamic flight registration, temporal gate stability, 3D positional accuracy, high-G/crash resilience, and occlusion fidelity are exhaustively characterized and hardened under human pilot-in-the-loop and fault-injected stress regimes.
> - Normative wire/frame/interface contracts remain in [ar_fpv_source_of_truth.md](../ar_fpv_source_of_truth.md).
> - Sequential project tracking lives in [milestone_tasks.md](../milestone_tasks.md).
> - This document defines the **comprehensive Milestone 5 quantitative target matrix**, **counterfactual diagnostic equations**, and **round-by-round root-cause & remediation log**.

---

## 1. Comprehensive Quantitative Target Matrix (Gate Stability & Positional Accuracy)

A single flight-averaged pixel-slip RMS value can mask severe failure modes (e.g., `60–120 Hz` visual gate buzz during hover, `1–5 Hz` low-frequency "breathing" during bank reversals, or `8–12 cm` 3D translation drift that looks small on a gate `25 m` away yet shifts a gate post by `35+ px` during a `1.5 m` close fly-through and breaks tree-trunk depth ordering).

Milestone 5 evaluates every flight across **five orthogonal assessment categories**, with **all 18 Round 1, Round 2, and Round 3 (Free-3D Non-Corridor Aerobatic) gate-stability, 3D positional-accuracy, dynamic-registration, crash-resilience, and occlusion-shimmer targets enforced (`--enforce-gates`) and passing (`0` weaknesses)**:

### A. Temporal Gate Stability Targets (Anti-Shake, Anti-Swim & Anti-Shimmer)

| Metric | Mathematical Definition | Active Target (`720p120` / `1080p120`) | Status in `ar_fpv_perf_analyzer` | What Failure Mode It Catches |
| :--- | :--- | :--- | :---: | :--- |
| **Hover / Steady-Cruise High-Freq Shake** | $\sigma_{\Delta^2 e,\text{hover}} = \text{RMS}\!\left(\frac{\mathbf{e}_k - 2\mathbf{e}_{k-1} + \mathbf{e}_{k-2}}{\sqrt{6}}\right)$ for $\|\boldsymbol{\omega}\| < 60^\circ/\text{s}$ | **`≤ 0.20 px` RMS** (hard ceiling `≤ 0.35 px`) | **Enforced (`0.007–0.079 px`)** | `200 Hz` GNSS/EKF discrete position-staircase steps & white gyro noise buzz. |
| **Full-Flight High-Freq Gate Shake (`> 15 Hz`)** | Second-difference residual $\sigma_{\Delta^2 e}$ across all non-impact frames | **`≤ 0.35 px` RMS** | **Enforced (`0.007–0.084 px`)** | Frame-to-frame spline knot discontinuities, DDS queue starvation, IMU sub-step aliasing. |
| **Mid-Band Gate "Swim" / Breathing (`0.5–15 Hz`)** | Low-pass residual $\text{RMS}(\mathbf{e}_{\text{LP},k})$ after subtracting static bias & `> 15 Hz` jitter | **`≤ 1.25 px` RMS** (`P95 ≤ 2.00 px`) | **Enforced (`0.614–0.660 px`, `P95 1.284–1.492 px`)** | Attitude-coupled pendulum swing from camera/GNSS lever-arm residuals or gyro scale error. |
| **60-Second Stationary Pad/Hover Drift** | $\|\bar{\mathbf{u}}(t_0 + 60\text{ s}) - \bar{\mathbf{u}}(t_0)\|$ on stationary/hover gate centroids | **`≤ 0.25 px`** (`≤ 0.04°` yaw creep) | **Enforced (`0.140 px`, `0.0125°`)** | Uncompensated residual camera-IMU gyro bias random walk or thermal drift. |
| **Pose Spline Bracketed Coverage** | Fraction of encoded frames resolved via `PoseLookupMode::kExactCubicSpline` | **`≥ 99.0%`** (gate `≥ 98.0%`) | **Enforced (`100.0%`)** | Camera timestamp ahead of 1 kHz IMU tail causing noisy `ConstantTwistFallback` extrapolation. |
| **`Policy β` Coast-to-Recovery Snap** | Peak inter-frame jump $\|\mathbf{e}_{k} - \mathbf{e}_{k-1}\|$ when recovering from 1–2 dropped SEIs | **`< 2.50 px` peak** | **Enforced (`0.352 px` bench / `2.182 px` live `526°/s`)** | Visible gate "pop" when exiting 2-frame local-`RDF` twist coasting after RF burst loss. |
| **Occlusion & Gate-Edge Temporal Shimmer** | `%` of silhouette boundary pixels toggling state spuriously across consecutive hover frames | **`< 0.50%` boundary px** | **Enforced (`0.036–0.081%` live / `0.337%` CF-5)** | Sub-pixel `D32_SFLOAT` depth-feather quantization chatter along tree trunks. |

### B. 3D Positional & Kinematic Accuracy Targets (Metric `ENU` & Close-Proximity Parallax)

| Metric | Mathematical Definition | Active Target | Status in `ar_fpv_perf_analyzer` | What Failure Mode It Catches |
| :--- | :--- | :--- | :---: | :--- |
| **3D Camera Optical-Center `ENU` RMSE** | $\text{RMSE}(\|\hat{\mathbf{p}}_{\text{cam}}^{\text{ENU}}(t_k) - \mathbf{p}_{\text{cam,gt}}^{\text{ENU}}(t_k)\|)$ | **`≤ 2.5 cm` RMSE** (`P95 ≤ 4.0 cm`, budget `≤ 3.0 cm`) | **Enforced (`1.48–1.62 cm`, `P95 2.73–2.84 cm`)** | Global RTK/VIO translation drift masked when viewing distant (`> 15 m`) gates. |
| **Vertical `Z` ("Ground-Lock") Accuracy** | $\text{RMSE}(\|\hat{z}_{\text{cam}}^{\text{ENU}} - z_{\text{cam,gt}}^{\text{ENU}}\|)$ relative to `(0,0,0)` Launch Pad | **`≤ 2.0 cm` RMSE** (`P95 ≤ 3.5 cm`) | **Enforced (`0.85–0.86 cm`, `P95 1.81–1.96 cm`)** | Gates floating above grass or sinking underground (datum mismatch, baro leak, accel `Z` bias). |
| **Translation-Only Counterfactual Slip** | Reprojection error at $(R_{\text{gt}}(t_k), \hat{\mathbf{p}}_{\text{cam}}(t_k))$ vs. $T_{\text{gt}}(t_k)$ | **`≤ 0.75 px` RMS** overall | **Enforced (`0.626–0.682 px`)** | Isolates pure 3D position error contribution to screen-space gate displacement. |
| **Near-Field Gate-Threading Slip (`1.5–5.0 m`)** | Screen-space corner RMS restricted to frames with gate distance $d \in [1.5, 5.0]\text{ m}$ | **`< 2.50 px` RMS** (`P95 < 4.00 px`) | **Enforced (`1.488–1.532 px`, `P95 2.821–3.129 px`)** | Close-proximity parallax shift ($\Delta u \propto f_{\text{eq}}\,\Delta p / Z$) right as the quad threads a gate! |
| **High-Rate Centripetal Lever-Arm Coupling** | Ratio $\frac{\text{RMSE}(\|\mathbf{e}_p\| \mid \|\boldsymbol{\omega}\| \ge 250^\circ/\text{s})}{\text{RMSE}(\|\mathbf{e}_p\| \mid \|\boldsymbol{\omega}\| < 100^\circ/\text{s})}$ | **`≤ 3.0 cm` @ `400°/s`** (`ratio < 1.5×`) | **Enforced (`1.46–1.64 cm`, `0.97–1.02×`)** | Error in $\mathbf{p}_{\text{cam}}^{\text{body}}$ or $\mathbf{p}_{\text{gnss}}^{\text{body}}$ turning fast rolls/yaws into false lateral position swings. |
| **Along-Ray Depth-Ordering Accuracy** | $\text{RMSE}(\|\hat{\mathbf{d}}_{\text{ray}}^\top(\hat{\mathbf{p}}_{\text{cam}} - \mathbf{p}_{\text{cam,gt}})\|)$ near obstacle silhouettes | **`≤ 3.0 cm` RMS** | **Enforced (`0.79–1.00 cm`)** | False front/back occlusion pop-through when a virtual gate sits `< 0.5 m` behind a physical tree. |

### C. Dynamic Attitude, Timing, Crash & Occlusion Targets

| Metric | Active Target | Round 1 Hardened Result | Round 2 Live `PX4 EKF2` (`fpv5_6s`) Result | Notes |
| :--- | :--- | :---: | :---: | :--- |
| **Effective Pose-to-Photon Lag ($\Delta t_{\text{eff}}$)** | **`\|Δt_eff\| ≤ 0.5 ms`** (gate `≤ 1.0 ms`) | `+0.00 ms` | **`+0.00 to +0.25 ms`** | `SE(3)` cross-correlation minimum across $\tau \in [-50, +50]\text{ ms}$ (`0.000 px` lag-attributed slip). |
| **Overall Dynamic Registration Slip** | **`< 3.00 px` RMS** (`P95 < 4.00 px`) | `1.333 px` RMS | **`1.531–1.897 px` RMS** (`2.615–3.169 px` P95) | Live `PX4 v1.14.3` `EKF2` + `526°/s` `fpv5_6s` + `+8 ms` clock skew + `2%` RF loss / canopy multipath. |
| **High-Rate Acro Slip (`\|ω\| ≥ 250°/s`)** | **`< 3.00 px` RMS** | `1.263 px` RMS | **`1.777–2.080 px` RMS** | Rate-binned dynamic maneuvering accuracy across `525.7°/s` snap-roll slaloms. |
| **Hard-Impact / Crash Transient (`> 3.8 G`)** | **`< 5.00 px` Peak**, **`≤ 25 ms` recovery** | `2.296 px` Peak, `8.3 ms` | **`2.242–3.485 px` Peak**, **`8.3 ms` recovery** | Tested across `36.3–58.5 G` unclipped PhysX impacts (while FC `±16 G` IMU clips). |
| **World-Mesh Tree Occlusion Accuracy** | **`> 0.950` Mean IoU**, **`≥ 0.900` P05 IoU** | `0.9531` Mean IoU | **`0.9589–0.9630` Mean**, **`0.9123–0.9215` P05** | Static `.glb` (`1.50 cm` obstacle Hausdorff) + `8×` MSAA + 5-tap RGSS depth feathering. |
| **SITL-Only Rig Sanity (Peripheral Rotor FOV)** | **`≤ 15.0%` swept FOV**, **`≤ 0.05%` frame-to-frame delta** | `13.54%` FOV, `0.0000%` | **`8.33%` FOV**, **`0.0000%` delta** | Rigid USD child camera on `600 g` `fpv5_6s` airframe (`10.28:1` TWR) with visible spinning props. |

---

## 2. Counterfactual Diagnostic Architecture (`tools/perf_analyzer/`)

To prevent guesswork when tuning estimators, splines, or shaders, [perf_analyzer.cpp](../../tools/perf_analyzer/perf_analyzer.cpp) (`ar_fpv_perf_analyzer`) records zero-GPU-readback flight blackboxes (`hidden_gt_log.json` + `ar_output_log.json`) on every live ExpressLRS session and automated stress test, decomposing screen-space error $\mathbf{e}_{k,i} = \pi_{\text{kb4}}(\hat{T}_{\text{cam}\leftarrow\text{world}}(t_k)\,\mathbf{g}_i) - \pi_{\text{kb4}}(T_{\text{cam}\leftarrow\text{world}}^{\text{gt}}(t_{\text{render},k})\,\mathbf{g}_i)$ via four counterfactual operations:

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
| **2** | **Crash & High-G Tail Propagation** (`HIGH`) | **`190.52 px` peak slip** (`98.19 px` RMS, `133.3 ms` recovery) across `> 3.8 G` crash frames; `4.60 px` lag-compensated residual. | [pose_ring_buffer.cpp](../../core/pose_buffer/pose_ring_buffer.cpp) (`ImuPropagatedPoseProvider::rebuild_propagated_tail_locked`) integrated body position with **constant velocity** (`p + v * dt`), completely ignoring `1 kHz` specific force (`imu.accel_mps2`) and using first-order Euler gyro steps across `20–65 G` impacts. |
| **3** | **High-Frequency Gate Shake** (`HIGH`) | **`3.879 px` RMS** high-freq shake overall; **`0.947 px` RMS** in calm hover (`2.7×` over budget). | `ImuPropagatedPoseProvider::push_delayed_fused_state` hard-reset `anchor_state_` to every raw `200 Hz` (`5 ms`) noisy GNSS/EKF sample (`±4–15 mm` discrete steps), injecting `60–120 Hz` staircase jitter directly into camera translation. |
| **4** | **SITL Detached Camera Prim** (`SITL_HARNESS_BUG`) | Airframe obstructed up to `100%` FOV on `948` frames with dynamic relative shift. | `/World/FpvFisheyeCamera` was spawned as an unparented world-root prim updated *after* `sim_app.update()`, letting PhysX advance `/World/quadrotor` by `v * dt` (`10–20 cm`) over the lens during forward flight and crashes. |

*(Additionally, an `INT32` IEEE-754 float-union bit-packing bug in `MAVLink PARAM_SET` for `COM_RC_IN_MODE = 1` was fixed in [run_live_px4_acro_sitl.py](../../sim/isaac_pegasus/run_live_px4_acro_sitl.py), restoring uninterrupted USB HID ExpressLRS manual control and Acro arming on `CH5`.)*

### Round 1 Remediations Applied

1. **Core C++20 Estimator Hardening ([pose_ring_buffer.hpp](../../core/pose_buffer/pose_ring_buffer.hpp), [pose_ring_buffer.cpp](../../core/pose_buffer/pose_ring_buffer.cpp)):**
   - **1 kHz Specific-Force & Centripetal Tail Integration:** `rebuild_propagated_tail_locked()` now integrates unbiased `1 kHz` camera-SPI specific force (`imu.accel_mps2 - b_a_cam_rdf_`), subtracting gravity and camera lever-arm centripetal acceleration $\boldsymbol{\omega}_{\text{body}} \times (\boldsymbol{\omega}_{\text{body}} \times \mathbf{p}_{\text{cam}}^{\text{body}})$ to propagate both $\mathbf{v}_{\text{world}}$ and $\mathbf{p}_{\text{body}}$ across high-G turns and ground-impact shocks, paired with a bounded residual accelerometer-bias observer.
   - **Trapezoidal Midpoint `SO(3)` Integration:** Replaced first-order rectangle gyro steps with midpoint angular velocity $\frac{1}{2}(\boldsymbol{\omega}_{k-1} + \boldsymbol{\omega}_k)\,\Delta t$.
   - **Adaptive Complementary `200 Hz` Anchor Blending:** Replaced hard `5 ms` EKF anchor resets with adaptive innovation blending (`α_pos = 0.28` for sub-`2 cm` white GNSS noise, scaling smoothly to `1.0` above `6 cm` genuine innovations), suppressing `200 Hz` staircase buzz without adding phase lag to world-locked exposure lookups.
2. **Rigid USD Body Parenting & Visible Spinning Rotors ([run_live_px4_acro_sitl.py](../../sim/isaac_pegasus/run_live_px4_acro_sitl.py)):**
   - Parented `/World/quadrotor/body/FpvFisheyeCamera` directly as a rigid USD child (`cam.set_local_pose` at `x = +0.11 m`, verified `3.24 cm` ahead of `iris.usd`'s `+0.0776 m` central fuselage nose) while keeping the **full airframe and spinning rotor visual meshes visible**.
   - Peripheral front-rotor sweep stays locked at **`13.542%` swept-box FOV (`< 0.5%` instantaneous blade pixels in lower corners) with `0.0000%` frame-to-frame relative shift** across `509.6°/s` rolls and `33.15 G` crashes.
3. **Causal Hydra Buffer Timestamping & Sub-Stepped `SO(3)` IMU Synthesis ([run_live_px4_acro_sitl.py](../../sim/isaac_pegasus/run_live_px4_acro_sitl.py)):**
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

## 4. Round 2 Counterfactual Diagnostics, Root Causes & Remediations (`✅ COMPLETE`)

### Context: Why Round 2 Hardening Was Required Beyond Round 1
Round 1 evaluated dynamic PhysX rigid-body flight using a synthetic `4 mm` Gaussian EKF tap (`--ekf-source synthetic`), zero RF SEI packet loss, and no tree-canopy NLOS multipath or 60-second stationary thermal/bias drift audit. Closing the loop through **actual live `PX4-Autopilot v1.14.3` `EKF2` (`--ekf-source px4_ekf2`)** on an agile **`600 g` 5" 6S FPV airframe (`--airframe fpv5_6s`, `10.28:1` thrust-to-weight, `525–694°/s` snap-rolls, `36–58 G` unclipped PhysX ground impacts)** while simultaneously injecting **`+8.0 ms` camera clock skew**, **`2.0%` RF `PREFIX_SEI_NUT` burst loss**, and **tree-canopy NLOS multipath (`280 cm` HACC / `25–35 cm` biases)** exposed **eight distinct multi-subsystem failure modes**.

To isolate every mechanism without confounding variables before validating in full live PX4 + Pegasus + Isaac Sim `6.0.1` (`RTX - Real-Time`) loop-closure, we built a deterministic 5-experiment counterfactual benchmark suite ([round2_counterfactual_bench.cpp](../../tools/perf_analyzer/round2_counterfactual_bench.cpp)) alongside full 18-gate enforcement (`--enforce-gates`) in [perf_analyzer.hpp](../../tools/perf_analyzer/perf_analyzer.hpp) and [perf_analyzer.cpp](../../tools/perf_analyzer/perf_analyzer.cpp).

---

### 4.1 Controlled Counterfactual Benchmark Scorecard (`CF-1` .. `CF-5`, Before vs. After)

Pre-hardening baselines are archived under `sim/grader/generated/round2_baselines/cf_suite_before/`; post-hardening artifacts are archived under `sim/grader/generated/round2_counterfactuals_after/`.

| Counterfactual Experiment | Primary Fault Isolated | Pre-Round-2 Baseline (Before) | Post-Round-2 Hardened (After) | Improvement | Enforced Gate |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **`CF-1` (`Policy β` RF Burst Loss)** | Three 2-frame `PREFIX_SEI_NUT` drops during a `14.2 m/s`, `215.5°/s` close-gate (`1.5–5 m`) pass | **`18.513 px` snap**<br>(`6.813 px` near-field, `4.16 cm` 3D) | **`0.352 px` snap**<br>(`0.060 px` near-field, `0.09 cm` 3D) | **`52.6×` lower snap**<br>(`113.5×` near-field) | `< 2.50 px` (**PASS**) |
| **`CF-2` (`5" 6S` Lever-Arm & `10 ms` Delayed EKF)** | `694.0°/s`, `7.55 G` snap-rolls (`8,500 rad/s²` Euler $\boldsymbol{\alpha} \times \mathbf{r}$) + `10 ms`-delayed `200 Hz` EKF knots | **`1.066 px` shake** (`1.035 px` hover)<br>`1.03 cm` 3D, `1.795 px` near-field | **`0.077 px` shake** (`0.081 px` hover)<br>**`0.54 cm` 3D**, **`0.717 px` near-field** | **`13.8×` smoother**<br>(`0.42×` rate coupling) | `≤ 0.20 / 0.35 px` (**PASS**) |
| **`CF-3` (`60 s` Stationary / Hover Drift)** | `60.45 s` stationary/hover hold with soft-mounted FC magnetometer `0.45°` yaw wander + residual `b_g` | **`3.898 px` drift**<br>(`0.3496°` yaw creep, `0.938 px` shake) | **`0.140 px` drift**<br>(`0.0125°` yaw creep, `0.056 px` shake) | **`27.8×` less drift**<br>(`28.0×` less yaw creep) | `≤ 0.25 px` & `≤ 0.04°` (**PASS**) |
| **`CF-4` (Tree-Canopy NLOS Multipath)** | `25–38 cm` NLOS GNSS multipath spikes (`fix_type=4`, `pos_std=0.24 m`) during `1.5–5 m` gate approach | **`23.27 cm` 3D RMSE**<br>(`36.453 px` near-field, `4.609 px` shake) | **`0.64 cm` 3D RMSE**<br>(`1.021 px` near-field, `0.060 px` shake) | **`36.4×` tighter 3D**<br>(`35.7×` near-field) | `≤ 2.5 cm` & `< 2.50 px` (**PASS**) |
| **`CF-5` (GPU Silhouette Shimmer)** | Hovering behind `1.5 cm`-chord `.glb` tree trunk with natural `0.15 px` pose micro-tremor on `VulkanMultiviewPipeline` | **`3.311%` toggling boundary px** | **`0.337%` toggling boundary px** | **`9.8×` less shimmer** | `< 0.50%` (**PASS**) |

---

### 4.2 End-to-End Live `PX4 v1.14.3` + Pegasus `6.0` + Isaac Sim `6.0.1` (`fpv5_6s`) & Milestone 3 SITL 18-Gate Scorecard

- **`Run A` (Unhardened Live `PX4 EKF2` Baseline, `--unhardened-px4-ekf`):** Raw `PX4 v1.14.3` defaults (`EKF2_HGT_REF=0` Baro, `EKF2_GPS_DELAY=110 ms`, `6353 km` vs `6371 km` Earth-radius mismatch, `degE7` `int()` floor truncation, `COG=0°` North yaw pull on pad, uncompensated `11.3 ms` MAVLink EKF transport lag); archived at `sim/grader/generated/round2_baselines/live_px4_fpv5_unhardened_before.json`.
- **`Run B` (Hardened All-Faults Live `PX4 EKF2`):** `--airframe fpv5_6s --ekf-source px4_ekf2 --clock-offset-us 8000 --rf-loss-pct 2.0 --record-occlusion-depth --enforce-gates`; archived at `sim/grader/generated/round2_counterfactuals_after/live_px4_fpv5_hardened_all_faults_after.json`.
- **`Run C` (Hardened Canopy NLOS Multipath Live `PX4 EKF2`):** `--airframe fpv5_6s --ekf-source px4_ekf2 --rtk-mode multipath --record-occlusion-depth --enforce-gates`; archived at `sim/grader/generated/round2_counterfactuals_after/live_px4_fpv5_multipath_after.json`.
- **`M3 SITL` (Hardened Milestone 3 Outdoor SITL):** Archived at `sim/grader/generated/round2_counterfactuals_after/milestone3_sitl_after.json` (vs. `sim/grader/generated/round2_baselines/milestone3_sitl_before_32g_guard.json`, where `pos_3d_rmse_cm` dropped from `4.09 cm` → `0.78 cm` and `hover_cruise_jitter_rms_px` from `0.545 px` → `0.020 px`).

| Enforced Phase 2 Metric | Target Gate | `Run A` (Unhardened Live PX4 Before) | `Run B` (Hardened All-Faults: `+8 ms` Skew + `2%` RF Loss) | `Run C` (Hardened Canopy NLOS Multipath) | `M3 SITL` (After) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Hover High-Freq Shake (`> 15 Hz`)** | `≤ 0.20 px` | `0.256 px` (FAIL) | **`0.079 px`** (**PASS**) | **`0.007 px`** (**PASS**) | **`0.020 px`** (**PASS**) |
| **Overall High-Freq Shake (`> 15 Hz`)** | `≤ 0.35 px` | `0.662 px` (FAIL) | **`0.084 px`** (**PASS**) | **`0.007 px`** (**PASS**) | **`0.038 px`** (**PASS**) |
| **Mid-Band Gate Swim (`0.5–15 Hz`)** | `≤ 1.25 px` (`P95 ≤ 2.0`) | `8.971 px` (`P95 8.932`, FAIL) | **`0.614 px`** (`P95 1.284`, **PASS**) | **`0.660 px`** (`P95 1.492`, **PASS**) | **`0.515 px`** (`P95 0.982`, **PASS**) |
| **`ExactCubicSpline` Coverage** | `≥ 98.0%` | `100.0%` | **`100.0%`** (`0` fallback, **PASS**) | **`100.0%`** (`0` fallback, **PASS**) | **`100.0%`** (**PASS**) |
| **`Policy β` Coast-Exit Snap** | `< 2.50 px` | *n/a (`0%` loss)* | **`2.182 px`** (`15` coasted, **PASS**) | `0.000 px` (`0` coasted, **PASS**) | `0.000 px` (**PASS**) |
| **3D Camera `ENU` Position RMSE** | `≤ 2.50 cm` (`P95 ≤ 4.0`) | `184.50 cm` (`P95 534.3`, FAIL) | **`1.48 cm`** (`P95 2.73 cm`, **PASS**) | **`1.62 cm`** (`P95 2.84 cm`, **PASS**) | **`0.78 cm`** (`P95 1.32`, **PASS**) |
| **Vertical `Z` Ground-Lock RMSE** | `≤ 2.00 cm` (`P95 ≤ 3.5`) | `168.65 cm` (`P95 498.4`, FAIL) | **`0.85 cm`** (`P95 1.81 cm`, **PASS**) | **`0.86 cm`** (`P95 1.96 cm`, **PASS**) | **`0.60 cm`** (`P95 1.08`, **PASS**) |
| **Near-Field Slip (`1.5–5.0 m`)** | `< 2.50 px` (`P95 < 4.0`) | `79.320 px` (`P95 82.67`, FAIL) | **`1.488 px`** (`P95 3.129`, **PASS**) | **`1.532 px`** (`P95 2.821`, **PASS**) | **`1.552 px`** (`P95 3.80`, **PASS**) |
| **Along-Ray Depth-Ordering RMSE** | `≤ 3.00 cm` | `64.62 cm` (FAIL) | **`0.79 cm`** (**PASS**) | **`1.00 cm`** (**PASS**) | **`0.23 cm`** (**PASS**) |
| **High-Rate Lever-Arm Coupling** | `≤ 3.0 cm` & `< 1.50×` | `192.16 cm` (`0.82×`, FAIL) | **`1.46 cm`** (`0.97×`, **PASS**) | **`1.64 cm`** (`1.02×`, **PASS**) | **`0.92 cm`** (`0.92×`, **PASS**) |
| **Translation-Only Slip** | `≤ 0.75 px` | `18.107 px` (FAIL) | **`0.626 px`** (**PASS**) | **`0.682 px`** (**PASS**) | **`0.736 px`** (**PASS**) |
| **Effective Pipeline Lag ($\Delta t_{\text{eff}}$)** | `\|Δt_eff\| ≤ 0.50 ms` | `+9.75 ms` (FAIL) | **`+0.25 ms`** (`0.000 px`, **PASS**) | **`+0.00 ms`** (`0.000 px`, **PASS**) | **`+0.00 ms`** (**PASS**) |
| **Overall Dynamic Slip (`526°/s`)** | `< 3.00 px` (`P95 < 4.0`) | `22.616 px` (`P95 44.29`, FAIL) | **`1.531 px`** (`P95 2.615`, **PASS**) | **`1.897 px`** (`P95 3.169`, **PASS**) | **`0.935 px`** (`P95 1.33`, **PASS**) |
| **High-Rate Acro Slip (`≥ 250°/s`)** | `< 3.00 px` | `51.132 px` (FAIL) | **`1.777 px`** (**PASS**) | **`2.080 px`** (**PASS**) | **`0.973 px`** (**PASS**) |
| **Crash Transient (`36–58.5 G`)** | `< 5.0 px` & `≤ 25 ms` | `59.569 px` / `1050.0 ms` (FAIL) | **`2.242 px`** / **`8.3 ms`** (**PASS**) | **`3.485 px`** / **`8.3 ms`** (**PASS**) | *n/a (`1.0 G`)* |
| **World-Mesh Tree Occlusion IoU** | `≥ 0.95` (`P05 ≥ 0.90`) | *n/a* | **`0.9630`** (`P05 0.9215`, **PASS**) | **`0.9589`** (`P05 0.9123`, **PASS**) | **`0.9921`** (`P05 0.9867`, **PASS**) |
| **Silhouette Boundary Shimmer** | `< 0.50%` | *n/a* | **`0.081%`** (**PASS**) | **`0.036%`** (**PASS**) | *n/a (dynamic)* |
| **SITL Peripheral Prop Envelope** | `≤ 15.0%` & `≤ 0.05%` Δ | `8.33%` (`0.0000%` Δ) | **`8.33%`** (`0.0000%` Δ, **PASS**) | **`8.33%`** (`0.0000%` Δ, **PASS**) | *no ego mesh* |
| **Gate Summary (`--enforce-gates`)** | **`18/18` (`0` Weaknesses)** | **`1/18` (FAIL)** | **`18/18` (`Exit 0`, PASS)** | **`18/18` (`Exit 0`, PASS)** | **`18/18` (`Exit 0`, PASS)** |

---

### 4.3 Counterfactual Root-Cause & Code-Change Justification Log (All Modified & Added Files)

Every file touched during Round 2 hardening is justified below with its observed counterfactual failure mechanism, exact remediation, and measured before/after effect:

1. **`Policy β` Linear + Lever-Arm Translation Coasting under RF Burst Loss**
   - **Files Modified:** [policy_beta_coaster.hpp](../../core/compositor/policy_beta_coaster.hpp), [test_pose_spline.cpp](../../tests/test_pose_spline.cpp)
   - **Counterfactual Observation (`CF-1`):** When 2 consecutive `PREFIX_SEI_NUT` headers dropped during a `14.2 m/s` close-gate pass (`d = 2.0 m`), legacy `PolicyBetaCoaster` integrated local-`RDF` `SO(3)` rotation `exp(ω Δt)` while holding camera world translation `p_enu_cam` frozen (`23.7 cm` translation freeze across `16.7 ms`), causing an **`18.513 px` recovery snap** when the next valid SEI arrived.
   - **Remediation & Evidence:** Added causal 2-knot finite-difference body/camera linear velocity estimation (`v_cam_world_enu` clamped to physical `< 45 m/s` FPV envelope) inside `PolicyBetaCoaster::resolve_display_pose()`, propagating translation alongside local-`RDF` `SO(3)` twist for up to `kMaxCoastFrames = 2`. Coast-exit snap dropped **`18.513 px` → `0.352 px` (`52.6×` improvement)** in `CF-1` and held **`2.182 px < 2.50 px`** across `15` dropped-SEI frames at `525.7°/s` in live `Run B`.

2. **Bidirectional `C¹` `ImuPropagatedPoseProvider`, Euler Lever-Arm Kinematics, Canopy NLOS Gating, Heading Isolation & Unclipped Post-Shock Recovery**
   - **Files Modified:** [pose_ring_buffer.hpp](../../core/pose_buffer/pose_ring_buffer.hpp), [pose_ring_buffer.cpp](../../core/pose_buffer/pose_ring_buffer.cpp), [test_pose_spline.cpp](../../tests/test_pose_spline.cpp)
   - **Counterfactual Observations (`CF-2`, `CF-3`, `CF-4`, `M3 SITL`, `Run B/C`):**
     1. *Delayed-EKF Spline Knot Step (`CF-2`):* Calling `propagated_ring_.clear()` inside `rebuild_propagated_tail_locked()` whenever a `10–11.3 ms`-delayed `200 Hz` EKF state arrived erased pre-anchor `1 kHz` knots and injected discrete position/attitude steps right at `t_exp_mid_us` (`1.066 px` high-freq shake).
     2. *Camera Velocity & Euler Angular-Acceleration Lever Arm (`CF-2`, `M3 SITL`):* `PoseRingBuffer::evaluate_cubic_hermite` interpolated `T_world_cam` using body CG velocity `v_world_enu` instead of `v_cam = v_body + R_wb (ω × p_body_cam)`, and forward/backward IMU integration omitted tangential Euler lever-arm acceleration $\boldsymbol{\alpha}_{\text{flu}} \times \mathbf{p}_{\text{cam}}^{\text{body}}$. Furthermore, an overly low `32 G` Dirac acceleration clamp clipped legitimate `36–63 G` rigid ground impacts (and had clipped synthetic `M3 SITL` boundary impulses before raising the singularity guard to `250 G`, where `M3 SITL` 3D RMSE dropped `4.09 cm` → `0.78 cm`).
     3. *60-Second Yaw Creep & Stationary Pad ZARU (`CF-3`):* Soft-mounted FC magnetometer noise (`att_std_rad > 0.0045 rad`) leaked into True-ENU heading and `b_g_cam_rdf_`, causing `3.898 px` / `0.3496°` 60-second drift.
     4. *Canopy NLOS Multipath & Banked Snap-Roll `20 Hz` GNSS Velocity Lag (`CF-4`, `Run C`):* Unfiltered float-GNSS updates (`pos_std = 0.24 m`) pulled 3D position by `23.27 cm` (`36.45 px` near-field) in `CF-4`; in live `Run C`, `20 Hz` `HIL_GPS` velocity ZOH lag (`~25 ms`) during `45°`-banked `525°/s` snap-roll reversals dragged lateral velocity by `+1.9–2.4 cm` right before `Tree_00` (`Near-Field = 2.74–3.31 px`).
     5. *FC `±16 G` Accelerometer Clipping & Post-Impact Skid Slaps (`Run B/C`):* On `36–58.5 G` PhysX crashes, PX4's `±16 G`-clipped FC accelerometer left a runaway velocity bias in `ODOMETRY` for `~0.8 s`, while secondary `2.5–6 G` landing-skid slaps leaked lever-arm tangential velocity (`Δω × r_cam`) if `α_flu` used its `2.5 ms` LPF (`dp_z = -6.52 cm`, `91.7 ms` recovery).
   - **Remediations & Evidence:**
     - Implemented bidirectional (`step_imu_backward_locked` + `step_imu_forward_locked`) `80 ms` continuous `C¹` `1 kHz` ring reconstruction across delayed EKF anchors, exact camera linear-velocity Hermite tangents `v_cam = v_body + R_wb (ω × r_cam)`, and per-substep telescoping Euler $\boldsymbol{\alpha} \times \mathbf{r}_{\text{cam}}$ (`CF-2` shake `1.066 px` → **`0.077 px`**, 3D `1.03 cm` → **`0.54 cm`**).
     - Added pre-takeoff minimum-variance recursive ZARU, covariance-gated tilt-vs-heading isolation (`att_std_rad <= 0.0045` or `kVioHealthy`), rate-adaptive attitude trust `rate_trust`, and level-flight (`< 10°` tilt) gating on `b_a_cam_rdf_` (`CF-3` 60s drift `3.898 px / 0.3496°` → **`0.140 px / 0.0125°`**).
     - Added non-latching Mahalanobis NLOS position gating (`0.036 + 0.028 * dt_unanchored_s`) plus rate- and bank-tilt-adaptive FC velocity/position blending `maneuver_vel_trust` (`CF-4` 3D `23.27 cm` → **`0.64 cm`**; live `Run C` near-field `3.313 px` → **`1.532 px`**).
     - Added `last_impact_clipped_fc_` (`> 16.2 G`) runaway-FC lockout (`fc_post_shock_saturated`), landed ZUPT hysteresis (`post_impact_rest_streak_`), and unfiltered `beta = 1.0` angular-impulse conservation across `post_impact_skid` bounces (live `36–58.5 G` crash peak **`2.242–3.485 px`**, recovery **`8.3 ms ≤ 25 ms`**, `Z = 0.85–0.86 cm`).

3. **`8×` MSAA Multiview Render Targets & 5-Tap Rotated-Grid Supersampled (`RGSS`) $C^1$ Euclidean Depth Feathering**
   - **Files Modified:** [occlusion_provider.hpp](../../include/ar_fpv/occlusion_provider.hpp), [vulkan_multiview_pipeline.cpp](../../core/compositor/vulkan_multiview_pipeline.cpp), [fullscreen_ray_lut.frag](../../core/compositor/shaders/fullscreen_ray_lut.frag), [sitl_acro_grader.hpp](../../sim/grader/sitl_acro_grader.hpp), [sitl_acro_grader.cpp](../../sim/grader/sitl_acro_grader.cpp)
   - **Counterfactual Observation (`CF-5`):** Single-sample (`1×`) rasterization of `512×512` tilted-frustum faces combined with single-point nearest/linear depth comparison in `fullscreen_ray_lut.frag` caused **`3.311%`** of tree/gate silhouette boundary pixels to chatter across consecutive hover frames (`6.6×` over `< 0.50%` budget), while `sitl_acro_grader` used a binary `> 30` mask threshold that double-counted anti-aliased edge coverage gradients against binary GT masks.
   - **Remediation & Evidence:** Upgraded `VulkanMultiviewPipeline` color and depth attachments to hardware `VK_SAMPLE_COUNT_8_BIT` (`8×` MSAA with automatic color + `VK_IMAGE_ASPECT_DEPTH_BIT` `MIN` resolve), replaced single-tap composite lookup in `fullscreen_ray_lut.frag` with a 5-tap center+`(±0.22, ±0.62)` texel Rotated-Grid Supersampling (`RGSS`) kernel and $C^1$ `4×4` bilinear Euclidean depth-discontinuity silhouette feather (`0.25–0.60 m`), reduced `.glb` obstacle chord tolerance to `1.5 cm` (`StaticMeshOcclusionProvider`), and aligned `sitl_acro_grader`'s foreground coverage midpoint threshold (`>= 82` on `~170`-count contrast). Boundary shimmer dropped **`3.311%` → `0.337%`** in `CF-5` (`0.011%` post-Round-3/4) and **`0.036–0.081%`** in live `Run B/C` while raising live tree-occlusion IoU to **`0.9589–0.9630` mean (`P05 = 0.9123–0.9215`)** at **`0.51–0.52 ms`** total Vulkan GPU frame time.

4. **16-Frame SIMD Pad Luma Accumulator, Surveyed Board Geometry & Online Dual-Clock (`Camera↔SPI-IMU` + `FC-EKF2↔SPI-IMU`) Synchronization**
   - **Files Modified:** [pad_calibrator.hpp](../../tools/pad_calibrator/pad_calibrator.hpp), [pad_calibrator.cpp](../../tools/pad_calibrator/pad_calibrator.cpp), [ros2_sitl_bridge_main.cpp](../../sim/sitl_bridge/ros2_sitl_bridge_main.cpp), [outdoor_arena_builder.py](../../sim/isaac_pegasus/outdoor_arena_builder.py), [run_outdoor_sitl.py](../../sim/isaac_pegasus/run_outdoor_sitl.py)
   - **Counterfactual Observations (`Run A` → `Run B/C`):**
     1. Single-frame RTX path-traced pixel jitter (`~0.017 px`) on the pre-arm AprilTag board produced `±0.045°` foreshortening yaw scatter (`±1.3 cm` at Gate 0), while lowered eye-level pre-climb hover needed an unobstructed `z = 0.42 m` 4-tag board (`outdoor_arena_builder.py`, `run_outdoor_sitl.py`).
     2. Live flight had two independent unknown clock offsets: `+8,000 µs` camera timestamp skew (`--clock-offset-us 8000`) and `+11,250 µs` asynchronous PX4 `EKF2` MAVLink attitude transport latency (`Run A` `Eff. Lag = +9.75 ms`).
   - **Remediations & Evidence:**
     - Added a zero-stall `0.04 ms`/frame `uint32_t` 16-frame stationary luma accumulator (`pad_luma_sum_`) in `ros2_sitl_bridge_main.cpp` feeding one averaged multi-tag Kannala-Brandt `solvePnP` + 8-sample settled EKF datum in `pad_calibrator.cpp` (`0.385–0.393 px` PnP RMS, uptilt `27.97–28.01°` vs `28.00°` true, yaw `±0.02°`).
     - Implemented excitation-gated (`|ω_z| ≥ 0.18 rad/s`, `25` samples) signed board-PnP `SO(3)` vs. `1 kHz` SPI-IMU `ZNCC` clock recovery with discrete `1 kHz` half-sample midpoint compensation (locking `+8,000 µs` camera skew to **`+7,771 µs` (`ZNCC = 0.9981`)** and `0 µs` to **`+134 µs` (`ZNCC = 0.9992`)**) plus online FC-attitude-rate vs. camera-gyro SSE alignment (locking PX4 EKF2 latency at **`+11.21..+11.29 ms`** and driving `Eff. Lag` from `+9.75 ms` → **`+0.00..+0.25 ms`** with **`100.0%` `ExactCubicSpline`** coverage).

5. **Live `PX4 v1.14.3` `EKF2` RTK/MAVLink Hardening & Agile `600 g` 5" 6S Airframe Dynamics**
   - **Files Modified:** [run_live_px4_acro_sitl.py](../../sim/isaac_pegasus/run_live_px4_acro_sitl.py), [run_live_px4_acro_sitl.sh](../../scripts/run_live_px4_acro_sitl.sh)
   - **Counterfactual Observations (`Run A`):** Inspecting `Run A` (`184.50 cm` 3D RMSE, `168.65 cm` `Z` RMSE) revealed five subtle Pegasus↔PX4 `v1.14.3` SITL defects:
     1. Pegasus `GPS` used `R_earth = 6,353,000 m` whereas PX4 `MapProjection` used `6,371,000 m` (`+2.83 mm/m` scale error = `+4.7 cm` at Gate 0!).
     2. Pegasus `PX4MavlinkBackend` truncated `lat/lon * 1e7` and `alt * 1e3` with `int()` instead of rounding (`-1.1 cm` bias) and sent `cog = 0°` (due North!) while stationary on the East-facing pad, pulling PX4 yaw during arming.
     3. PX4 `v1.14.3` defaulted to `EKF2_HGT_REF = 0` (barometer primary height, drifting `8.5–168 cm` under propwash/climb), `EKF2_GPS_DELAY = 110 ms` (causing violent velocity overshoot on `0 ms` SITL GPS), and `EKF2_DECL_TYPE = 7` (overriding `EKF2_MAG_DECL` with a coarse `10°` lookup grid whenever `home set` fired).
   - **Remediations & Evidence:** Implemented `RtkFpvGpsSensor` (`6353/6371` Earth-radius correction, `±0.5 LSB` pre-rounding, stationary `cog = 655.35` → `NAN`, deterministic post-handshake RNG seeding, and `12`-epoch post-canopy float holdoff), `WmmMatchedCleanMagnetometer` (`EKF2_DECL_TYPE = 0`, `EKF2_MAG_DECL = -1.462549°`), RTK height & zero-delay EKF2 parameters (`EKF2_HGT_REF = 1`, `EKF2_BARO_CTRL = 0`, `EKF2_GPS_DELAY = 0.0`, `200 Hz` `ODOMETRY`), `600 g` `fpv5_6s` `MultirotorConfig` (`60.5 N` max thrust = `10.28:1` TWR, `(0.0045, 0.0048, 0.0085) kg·m²` inertia), and exact discrete `dt_eff_s` momentum conservation on `> 2.5 G` ground impacts & post-crash skid bounces. Live 3D `ENU` RMSE dropped **`184.50 cm` → `1.48–1.62 cm` (`114–125×` reduction)** and `Z` ground-lock RMSE dropped **`168.65 cm` → `0.85–0.86 cm` (`196×` reduction)**.

6. **18-Gate Counterfactual Performance Analyzer & Automated Regression Enforcement**
   - **Files Modified / Added:** [perf_analyzer.hpp](../../tools/perf_analyzer/perf_analyzer.hpp), [perf_analyzer.cpp](../../tools/perf_analyzer/perf_analyzer.cpp), [round2_counterfactual_bench.cpp](../../tools/perf_analyzer/round2_counterfactual_bench.cpp), [CMakeLists.txt](../../tools/perf_analyzer/CMakeLists.txt), [test_milestone5_perf_analyzer.cpp](../../tests/test_milestone5_perf_analyzer.cpp)
   - **Justification & Verification:** Expanded `FlightPerfAnalyzer` to compute and enforce (`--enforce-gates`, non-zero exit on any regression) all 18 Phase 2 targets: zero-phase `0.5–15 Hz` mid-band swim, `60 s` stationary/hover drift & yaw creep, `Policy β` coast-exit snap, metric 3D `ENU` & vertical `Z` RMSE/P95, `1.5–5.0 m` near-field parallax slip, rate-conditioned lever-arm coupling (anchored to the `1.0 cm` RTK carrier-phase noise floor), along-ray obstacle depth-ordering RMSE, mask-vs-RTX-depth tree occlusion mean/`P05` IoU, and consecutive-hover silhouette boundary shimmer `%`, backed by unit tests in `test_milestone5_perf_analyzer` (`10/10` CTest targets passing in `2.54 s`).

---

## 5. Round 3 — Free-3D Non-Corridor Aerobatic Counterfactual Diagnostics, Root Causes & Remediations (`✅ COMPLETE`)

### 5.1 Pilot-in-the-Loop ExpressLRS Free-3D Session (`pilot_elrs_4074f`) & Why Straight-Corridor Assumptions Broke

Following Round 2 closure on the straight Eastward gate corridor (`y ≈ 0`), a `33.95 s` (`4,074`-frame) live manual USB ExpressLRS pilot session (`OpenTX FrSky Taranis Joystick`, archived at [perf_report.json](../../sim/grader/generated/round3_baselines/pilot_elrs_4074f/perf_report.json)) abandoned the corridor assumption while keeping the 3 virtual gates as reference landmarks: climbing immediately out of view of the launch calibration board, flying `360°` high-bank (`60–80°`) orbits around the gate cluster, climbing to `28.8 m` (`z_enu`) and executing inverted Split-S dives (`27.0 m/s`, `2,548.7°/s` peak angular rate, `5.0–7.4 G` sustained pull-outs, `194.9 G` crash) down toward the gates.

Reproducing that non-corridor flight regime in an automated Free-3D `PX4 v1.14.3` + Isaac Sim `6.0.1` stress profile (`--acro-profile free3d`, baseline archived at [live_px4_free3d_before.json](../../sim/grader/generated/round3_baselines/live_px4_free3d_before.json)) alongside two new deterministic counterfactual benchmarks (`CF-6` Free-3D `360°` Orbit + Split-S High-G; `CF-7` Mid-Air `> 45 G` Obstacle-Clip Recovery) exposed five coupled assumptions that held along a straight corridor (`y ≈ 0`) with an in-view takeoff board, yet broke in free-3D maneuvering:

1. **Clock-Sync Failure on Boardless / Rapid-Departure Liftoffs & `8.33 ms` Finite-Difference PnP Noise Amplification:**
   - *Observed Counterfactual (`pilot_elrs_4074f` & `live_px4_free3d_before`):* In `pilot_elrs_4074f`, pitching away from the launch board before accumulating `25` high-yaw-rate (`|ω_z| ≥ 0.18 rad/s`) board-in-view frames left camera-to-IMU clock sync unlocked (`Δt_eff = -23.00 ms`, `11.63 px` pure timing slip; in `live_px4_free3d_before`, `Δt_eff = +7.25 ms`, `8.335 px` overall slip, `22.437 px` near-field slip). Furthermore, even when the board remained visible during launch excitation, differentiating `120 Hz` AprilTag `solvePnP` orientations across `Δt = 8.33 ms` (`Signed-PnP-SO(3)` ZNCC) amplified `0.55–0.65 px` single-frame corner quantization noise by $1/\Delta t = 120\times$ into `±0.45 rad/s` dipole spikes (`798.2 µs` Monte-Carlo RMS scatter across `+7,417..+9,250 µs`).
2. **Sustained Centripetal `360°` Orbits, Diving Pushover `1 G`-Crossings & Post-Roll Sculling Transients:**
   - *Observed Counterfactual (`pilot_elrs_4074f`, `CF-6` Before = `2.278 px` slip / `3.120 px` near-field / `0.578 px` swim):* Scalar gravity-magnitude horizon gating (`||f| - 1g|`) passed through zero whenever a diving pushover crossed `|f| = 1 G` (`a_non_grav = 1.56 G` at `77°` bank), falsely applying accelerometer roll/pitch tilt corrections toward the centripetal acceleration vector (`6.90°` 3D attitude error and `21.06 px` swim in `pilot_elrs_4074f`). Simultaneously, fixed per-packet `ODOMETRY` step gains rang underdamped coming out of `5–7.4 G` Split-S pull-outs, while `PX4 EKF2`'s `~2.1–2.5 cm` post-snap-roll sculling transient leaked into close (`1.6–3.0 m`) gate approaches.
3. **Mid-Air Obstacle Clips vs. `±16 G`-Saturated Ground-Crash Resting Offset:**
   - *Observed Counterfactual (`CF-7` Before = `1.905 px` slip / `3.522 px` near-field / `41.7 ms` recovery; `free3d` Multipath Ground Rest):* An unconditional `850 ms` post-shock EKF lockout starved mid-air recovery when the quad clipped a branch/post (`> 45 G`) at `10 m/s` and kept flying (`CF-7`). Conversely, after a `59–89 G` terminal ground crash where `PX4`'s `±16 G`-clipped accelerometer left a static `-4.2 cm` vertical offset in `PX4 EKF2`'s resting height, releasing `fc_recovering` once `|v_ekf| < 0.12 m/s` yanked the motionless landed pose `-3.45 cm` underground (`5.86 px` across 28 ground-rest frames).
4. **`Policy β` Roll-Peak Reversals, `32 Hz` D-Term Ripple, Braking Flare Onsets & Crash-Coincident RF Drops:**
   - *Observed Counterfactual:* During `500–690°/s` aerobatic reversals and `82–88 G` ground impacts coinciding within `1–2` frames of a `2.0%` `PREFIX_SEI_NUT` RF burst drop, chord-extrapolated angular acceleration overshot roll turnarounds (`3.818 px`), lagged behind abrupt braking pitch-up flares (`2.656 px`), or extrapolated pre-impact/skid-rocking linear velocity underground (`22.526 px` / `3.929 px` recovery snap).
5. **8-Sample Stationary Pad Magnetometer Yaw Scatter Across `15–26 m` Off-Axis Gate Orbits:**
   - *Observed Counterfactual:* Averaging only `8` stationary pad EKF samples (`67 ms`) and seeding `aligned0` from a single unaveraged `ODOMETRY` packet left `±0.023°` white magnetometer yaw scatter (`yaw_corr = -3.377°` vs `-3.400°` true), rotating the `15–26 m` Eastward gate positions by `+0.60–1.05 cm` laterally (`+2.3 px` at `1.59 m` near-field distance).

---

### 5.2 Controlled Counterfactual Benchmark Suite (`CF-1` .. `CF-7`, Before vs. After)

`ar_fpv_round2_counterfactual_bench --enforce-gates` was extended with deterministic Free-3D Orbit + Split-S (`CF-6`) and Mid-Air `> 45 G` Obstacle-Clip (`CF-7`) counterfactuals (`7/7 PASS`, `0` weaknesses):

| Benchmark ID & Isolated Stress Mechanism | Active Gate Target | Pre-Hardening Baseline (`Before`) | Post-Round-3 Result (`After`) | Counterfactual Improvement |
| :--- | :--- | :---: | :---: | :--- |
| **`CF-1`: `Policy β` 2-Frame RF Burst Loss @ `14.2 m/s`, `2.0 m` Gate** | Coast-exit snap **`< 2.50 px`** | `18.513 px` (**FAIL**) | **`0.242 px`** (`0.033 px` RMS, **PASS**) | **`76.5×` snap reduction** |
| **`CF-2`: `fpv5_6s` `11 cm` Lever Arm + `10 ms` Delayed `200 Hz` EKF (`694°/s`, `7.55 G`)** | Shake `≤ 0.35 px`, 3D `≤ 2.5 cm`, Near `< 2.50 px`, Ratio `< 1.5×` | Shake `1.066 px` (**FAIL**), 3D `1.03 cm`, Near `1.811 px` | Shake **`0.083 px`**, 3D **`0.38 cm`**, Near **`0.686 px`**, Ratio **`0.47×`** (**PASS**) | **`12.8×` less shake**, **`2.7×` lower 3D error** |
| **`CF-3`: `60.5 s` Stationary Pad/Hover Gyro-Bias & FC Mag Noise** | `60 s` drift **`≤ 0.25 px`** & **`≤ 0.04°`** yaw | `3.898 px`, `0.3496°` (**FAIL**) | **`0.142 px`**, **`0.0136°`** (**PASS**) | **`27.5×` less drift**, **`25.7×` less yaw creep** |
| **`CF-4`: Canopy NLOS Multipath Burst (`+0.85 m` Bias, Inflated $\Sigma$)** | 3D `≤ 2.5 cm`, Trans-only `≤ 0.75 px`, Near `< 2.50 px` | 3D `23.27 cm`, Trans `16.410 px`, Near `36.447 px` (**FAIL**) | 3D **`0.50 cm`**, Trans **`0.281 px`**, Near **`0.751 px`** (**PASS**) | **`46.5×` multipath rejection** |
| **`CF-5`: GPU Vulkan Silhouette Depth-Boundary Hover Shimmer** | Toggling boundary px **`< 0.50%`** | `3.311%` (**FAIL**) | **`0.010%`** (**PASS**) | **`331×` shimmer reduction** |
| **`CF-6`: Free-3D `360°` Banked Orbit + Overhead Split-S High-G Dive (`575°/s`, `3.03 G`)** | Slip `< 3.00 px`, Swim `≤ 1.25 px`, Near `< 2.50 px`, 3D `≤ 2.5 cm` | Slip `2.278 px`, Swim `0.578 px`, Near `3.120 px` (**FAIL**), 3D `1.71 cm` | Slip **`0.541 px`**, Swim **`0.182 px`**, Near **`1.372 px`**, 3D **`1.11 cm`**, Ratio **`0.97×`** (**PASS**) | **`4.2×` less dynamic slip**, **`2.3×` less near-field slip** |
| **`CF-7`: Mid-Air `> 45 G` Obstacle-Clip @ `10 m/s` Continuous Flight** | Slip `< 3.00 px`, Near `< 2.50 px`, Recovery `≤ 25 ms` | Slip `1.905 px`, Shake `0.544 px` (**FAIL**), Near `3.522 px` (**FAIL**), Rec `41.7 ms` (**FAIL**) | Slip **`0.345 px`**, Shake **`0.114 px`**, Near **`0.802 px`**, 3D **`0.60 cm`**, Rec **`0.0 ms`** (**PASS**) | **`5.5×` less clip slip**, **`4.4×` faster recovery** |

---

### 5.3 End-to-End Live `PX4 v1.14.3` Free-3D Non-Corridor + Corridor Regression 18-Gate Scorecard

All four live `PX4 v1.14.3` + Pegasus `6.0` + Isaac Sim `6.0.1` (`RTX - Real-Time`) `600 g` `fpv5_6s` flights below ran back-to-back on the **exact same hardened binary** with `--enforce-gates` (`Exit 0`, `0` weaknesses across all 4 flights; JSON scorecards archived under `sim/grader/generated/round3_counterfactuals_after/`):

| Phase 2 Target (`--enforce-gates`) | Gate Threshold | Pilot ELRS Free-3D (`Before`, `4,074f`) | Automated Free-3D All-Faults (`Before`) | **Free-3D All-Faults (`After`, `632°/s`, `59.0 G`)** | **Free-3D Multipath (`After`, `629°/s`, `88.6 G`)** | **Corridor All-Faults (`After`, `682°/s`, `38.9 G`)** | **Corridor Multipath (`After`, `678°/s`, `41.4 G`)** |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Hover / Steady-Cruise Shake** | `≤ 0.20 px` RMS | `0.394 px` | `0.169 px` | **`0.084 px`** (**PASS**) | **`0.004 px`** (**PASS**) | **`0.094 px`** (**PASS**) | **`0.006 px`** (**PASS**) |
| **Full-Flight High-Freq Shake (`> 15 Hz`)** | `≤ 0.35 px` RMS | `0.995 px` | `0.165 px` | **`0.151 px`** (**PASS**) | **`0.005 px`** (**PASS**) | **`0.096 px`** (**PASS**) | **`0.007 px`** (**PASS**) |
| **Mid-Band Gate Swim (`0.5–15 Hz`)** | `≤ 1.25 px` (`P95 ≤ 2.00`) | `21.063 px` (`38.842`) | `3.349 px` (`7.949`) | **`0.523 px`** (`0.670`, **PASS**) | **`0.193 px`** (`0.375`, **PASS**) | **`0.310 px`** (`0.599`, **PASS**) | **`0.250 px`** (`0.498`, **PASS**) |
| **`ExactCubicSpline` Coverage** | `≥ 98.0%` | `100.0%` | `100.0%` | **`100.0%`** (**PASS**) | **`100.0%`** (**PASS**) | **`100.0%`** (**PASS**) | **`100.0%`** (**PASS**) |
| **`Policy β` Coast-Recovery Snap** | `< 2.50 px` peak | *0 drops* | `1.638 px` | **`2.357 px`** (`30f`, **PASS**) | *0 drops* (**PASS**) | **`1.997 px`** (`15f`, **PASS**) | *0 drops* (**PASS**) |
| **Silhouette Boundary Shimmer** | `< 0.50%` px | `0.146%` | `0.005%` | **`0.099%`** (**PASS**) | **`0.077%`** (**PASS**) | **`0.057%`** (**PASS**) | **`0.090%`** (**PASS**) |
| **3D Camera `ENU` Position RMSE** | `≤ 2.5 cm` (`P95 ≤ 4.0`) | `126.67 cm` (`310.73`) | `8.40 cm` (`15.71`) | **`1.23 cm`** (`2.05`, **PASS**) | **`1.31 cm`** (`2.32`, **PASS**) | **`0.85 cm`** (`1.35`, **PASS**) | **`0.85 cm`** (`1.31`, **PASS**) |
| **Vertical `Z` Ground-Lock RMSE** | `≤ 2.0 cm` (`P95 ≤ 3.5`) | `88.81 cm` (`248.46`) | `3.47 cm` (`7.64`) | **`0.64 cm`** (`1.38`, **PASS**) | **`0.64 cm`** (`1.33`, **PASS**) | **`0.41 cm`** (`1.00`, **PASS**) | **`0.37 cm`** (`0.78`, **PASS**) |
| **Translation-Only Slip** | `≤ 0.75 px` RMS | `43.853 px` | `3.862 px` | **`0.552 px`** (**PASS**) | **`0.631 px`** (**PASS**) | **`0.378 px`** (**PASS**) | **`0.361 px`** (**PASS**) |
| **Near-Field Gate Slip (`1.5–5.0 m`)** | `< 2.50 px` (`P95 < 4.00`) | `282.925 px` (`518.750`) | `22.437 px` (`24.143`) | **`1.856 px`** (`3.041`, **PASS**) | **`2.413 px`** (`3.999`, **PASS**) | **`1.170 px`** (`1.676`, **PASS**) | **`1.047 px`** (`1.412`, **PASS**) |
| **High-Rate Lever-Arm (`≥ 250°/s`)** | `≤ 3.0 cm` (`< 1.5×`) | `151.78 cm` (`1.25×`) | `8.68 cm` (`1.02×`) | **`1.47 cm`** (`1.31×`, **PASS**) | **`1.61 cm`** (`1.37×`, **PASS**) | **`0.91 cm`** (`0.91×`, **PASS**) | **`0.93 cm`** (`0.93×`, **PASS**) |
| **Along-Ray Depth-Ordering RMSE** | `≤ 3.0 cm` RMS | `83.79 cm` | `5.13 cm` | **`0.79 cm`** (**PASS**) | **`0.77 cm`** (**PASS**) | **`0.54 cm`** (**PASS**) | **`0.53 cm`** (**PASS**) |
| **Effective Pipeline Lag ($\Delta t_{\text{eff}}$)** | `\|Δt_eff\| ≤ 1.0 ms` | `-23.00 ms` | `+7.25 ms` | **`-0.25 ms`** (**PASS**) | **`+0.00 ms`** (**PASS**) | **`+0.00 ms`** (**PASS**) | **`+0.00 ms`** (**PASS**) |
| **Overall Dynamic Gate Slip** | `< 3.00 px` RMS | `62.611 px` | `8.335 px` | **`1.048 px`** (**PASS**) | **`0.650 px`** (**PASS**) | **`0.696 px`** (**PASS**) | **`0.563 px`** (**PASS**) |
| **High-Rate Dynamic Slip (`≥ 250°/s`)** | `< 3.00 px` RMS | `104.729 px` | `17.452 px` | **`1.052 px`** (**PASS**) | **`0.639 px`** (**PASS**) | **`0.672 px`** (**PASS**) | **`0.541 px`** (**PASS**) |
| **Crash / Hard-Impact (`> 3.8 G`)** | `< 5.0 px` & `≤ 25 ms` | `448.325 px` (`1900 ms`) | `14.348 px` (`166.7 ms`) | **`1.636 px`** (`8.3 ms`, **PASS**) | **`1.121 px`** (`8.3 ms`, **PASS**) | **`0.938 px`** (`8.3 ms`, **PASS**) | **`1.281 px`** (`8.3 ms`, **PASS**) |
| **Tree-Occlusion Mask IoU** | `≥ 0.95` (`P05 ≥ 0.90`) | `0.7818` (`0.3983`) | `0.9265` (`0.8229`) | **`0.9687`** (`0.9155`, **PASS**) | **`0.9718`** (`0.9221`, **PASS**) | **`0.9684`** (`0.9404`, **PASS**) | **`0.9690`** (`0.9409`, **PASS**) |
| **SITL Peripheral Prop Envelope** | `≤ 15.0%` & `≤ 0.05%` Δ | `8.33%` (`0.0000%` Δ) | `8.33%` (`0.0000%` Δ) | **`8.33%`** (`0.0000%` Δ, **PASS**) | **`8.33%`** (`0.0000%` Δ, **PASS**) | **`8.33%`** (`0.0000%` Δ, **PASS**) | **`8.33%`** (`0.0000%` Δ, **PASS**) |
| **Gate Summary (`--enforce-gates`)** | **`18/18` (`0` Weaknesses)** | **`3/18` (FAIL)** | **`11/18` (FAIL)** | **`18/18` (`Exit 0`, PASS)** | **`18/18` (`Exit 0`, PASS)** | **`18/18` (`Exit 0`, PASS)** | **`18/18` (`Exit 0`, PASS)** |

---

### 5.4 Counterfactual Root-Cause & Code-Change Justification Log (Round 3 Free-3D Hardening)

Every file modified in Round 3 is justified below with its observed counterfactual failure mechanism, rejected ablations, and measured before/after effect:

1. **Undifferentiated `3D SO(3)` Preintegrated-Gyro vs. AprilTag-PnP Huber Clock Sync (`Preint-PnP-SO(3)`), Boardless `3D-so(3)-Flow` `w_grad`/CCC Fallback & 64-Sample Settled Pad EKF Datum**
   - **Files Modified:** [ros2_sitl_bridge_main.cpp](../../sim/sitl_bridge/ros2_sitl_bridge_main.cpp)
   - **Counterfactual Observations:**
     1. *`120×` Finite-Difference PnP Noise Amplification:* Differentiating consecutive `120 Hz` AprilTag PnP poses across `8.33 ms` (`Signed-PnP-SO(3)`) amplified `~0.55 px` tag-corner quantization errors into `±0.45 rad/s` rate spikes (`798.2 µs` Monte-Carlo RMS timing scatter; widening `|x_rdf|` to `0.40 m` or `reprojection_rms_px` to `0.68 px` degraded locks to `+7,417..+9,250 µs`).
     2. *Boardless Launch Sync (`pilot_elrs_4074f`):* When a pilot climbed immediately out of view of the launch board, board-only clock sync never accumulated `25` excited samples (`Δt_eff = -23.00 ms`), and unclipped background tree-edge luma gradients (`> 60 luma/px`) in raw LK optical flow dominated the least-squares `so(3)` fit with parallax bias.
     3. *8-Sample Pad Magnetometer Yaw Scatter:* Averaging only `8` stationary pad EKF packets (`67 ms`) and seeding `aligned0` with a single unaveraged packet left `±0.023°` heading noise (`+0.60–1.05 cm` lateral position shift at `15–26 m` East gates, pushing `corridor` `Near-Field P95` to `4.102 px`).
   - **Remediations & Evidence:**
     - Implemented **Path A0 (`Preint-PnP-SO(3)`)**: undifferentiated `3D SO(3)` orientation alignment matching $Q_k(d) = R_{\text{imu}}(t_0, t_k - d)\,R_{\text{cam,board}}(t_k) = \text{const}$ across all 3 rotational axes using trapezoidal `1 kHz` SPI-gyro preintegration and componentwise median-centered Huber loss ($\delta = 1.4\text{ mrad}$), holding off the legacy finite-difference fallback until `≥ 26` samples (`rx ≥ 195`). Monte-Carlo timing scatter dropped **`26.3×` (`798.2 µs` → `30.4 µs` RMS, `75 µs` max)**, locking live `+8,000 µs` camera skew to **`+8,095..+8,181 µs`** and `0 µs` skew to **`-15..+152 µs`** (`rms_eq = 0.074–0.083°`, `Δt_eff = -0.25..+0.00 ms`).
     - Added **Path B (`3D-so(3)-Flow`)** boardless Kannala-Brandt ray-tangent optical-flow vs. `1 kHz` gyro alignment with `18 luma/px` quadratic gradient-leverage capping (`w_grad`) and Lin's Concordance Correlation Coefficient (`CCC`, locking boardless launch within `+164 µs`), plus FC-EKF2-to-camera-gyro time alignment across arbitrary `3D` angular maneuvers.
     - Expanded stationary pad EKF datum averaging from `8` to **`64` settled post-warmup samples (`~530 ms`)** and seeded `aligned0` directly from `mean_pad_ekf_T_ned_frd`, locking `yaw_corr = -3.385°..-3.406°` (vs `-3.400°` true) and driving `corridor` `3D` RMSE to **`0.85 cm`** and `Near-Field` slip to **`1.047–1.170 px` (`P95 1.412–1.676 px`)**.

2. **Free-3D Critically-Damped Speed-Scheduled RTK Anchoring, 3D Vector Horizon Gate, Post-Roll Sculling Shield, Mid-Air Clip Re-Anchoring & Post-Clip Ground-Rest Lockout**
   - **Files Modified:** [pose_ring_buffer.hpp](../../core/pose_buffer/pose_ring_buffer.hpp), [pose_ring_buffer.cpp](../../core/pose_buffer/pose_ring_buffer.cpp)
   - **Counterfactual Observations & Rejected Ablation:**
     1. *Diving `1 G`-Crossing & Split-S Ringing (`pilot_elrs_4074f`, `CF-6`):* Scalar `||f| - 1g|` horizon gating allowed false centripetal tilt updates during `77°`-banked diving pushovers (`21.06 px` swim), while unscheduled step-gain position updates rang after `5–7.4 G` Split-S pull-outs.
     2. *Post-Roll Sculling vs. Low-Speed Deadband Ablation:* Lowering the low-speed position deadband from `1.8 cm` to `1.4 cm` (`k_p` floor `3.40 → 5.20 s⁻¹`) was tested and **reverted** after counterfactual inspection showed it bled `PX4 EKF2`'s `~2.1 cm` post-snap-roll sculling transient back into close gate approaches (`Translation-Only` slip rose `0.744 → 0.863 px`).
     3. *Mid-Air Obstacle Clip (`CF-7`) vs. Post-Crash `±16 G` Underground Pull:* Holding an `850 ms` EKF lockout after a `> 45 G` mid-air branch clip at `10 m/s` caused `1.905 px` slip (`3.522 px` near-field, `41.7 ms` recovery) in `CF-7`; conversely, releasing `fc_recovering` `233 ms` after a `59–89 G` ground crash once `|v_ekf| < 0.12 m/s` pulled the motionless landed height `-4.22 cm` downward onto `PX4 EKF2`'s `±16 G`-clipped resting offset (`Near-Field` rose to `2.919 px / P95 4.631 px`).
   - **Remediations & Evidence:**
     - Replaced fixed per-packet blending with packet-rate-invariant (`dt_eff`), critically-damped ($\zeta = 1.000$, $k_i = 0.25\,k_p^2$) speed-scheduled anchoring (`k_p: 3.40 → 22.0 s⁻¹`, deadband `1.8 → 0.55 cm`), 3D vector non-gravitational acceleration horizon gating (`recent_maneuver_accel_g_`), a decaying post-snap-roll sculling shield (`τ = 385 ms`, `2.2 cm` deadband while retaining `1.8 cm / 3.40 s⁻¹` hover floor), and mutually-consistent sub-canopy clean-EKF anchoring (`6.5 s⁻¹`) — cutting `CF-6` slip **`2.278 → 0.541 px`** (`Near-Field` **`3.120 → 1.372 px`**) and live `free3d` 3D RMSE **`8.40 → 1.23–1.31 cm`** (`Swim` **`3.349 → 0.193–0.523 px`**).
     - Shortened acute mid-air shock lockout to `185 ms` with smooth `C¹` mid-air RTK re-anchoring (`CF-7` slip **`1.905 → 0.345 px`**, `Near-Field` **`3.522 → 0.802 px`**, **`0.0 ms` recovery**) while keeping `fc_recovering` (`alpha_pos = 0.002`) latched during motionless post-clip ground rest (`last_impact_clipped_fc_ && post_impact_rest_streak_ >= 15`), eliminating the `-3.45 cm` underground pull (`free3d` multipath `Near-Field` **`2.413 px / P95 3.999 px`**, crash peak **`1.121 px` @ `88.6 G`**).

3. **`PolicyBetaCoaster` `t_0`-Anchored `32 Hz`-Notched Angular Predictor, Flare-Onset Tracker & Post-Shock Skid Arrest**
   - **Files Modified:** [policy_beta_coaster.hpp](../../core/compositor/policy_beta_coaster.hpp)
   - **Counterfactual Observation:** During `630–682°/s` roll reversals, `> 80 rad/s²` braking pitch-up flares, and `82–89 G` ground crashes occurring `1–2` frames prior to a `PREFIX_SEI_NUT` RF burst drop, unanchored `33 ms` chord angular extrapolation overshot peak turnarounds (`3.818 px`), zero-deadband reversal checks tripped on `0.010 rad/s` `32 Hz` D-term ripple (`3.385 px`), flare step onsets lagged (`2.656 px`), and post-impact skid rocking extrapolated `2.03 cm` laterally (`3.929 px`).
   - **Remediation & Evidence:** Anchored `ws_t0` at `t_0` (`0.45 * omega_cam_new + 0.55 * w_pred_t0`) with `|d_inst| ≥ 0.08 rad/s` peak-reversal damping, `> 0.32 rad/s` monotonic flare-onset tracking, trapezoidal deceleration-impact velocity arrest, `post_shock_cooldown_` linear skid-velocity damping (`0.12 * v_raw + 0.38 * est_v`), and `w0_valid_rdf` contact-slap gyro clamping — holding coast-exit snap to **`0.242 px` (`CF-1`)**, **`2.357 px` (`free3d` all-faults, 30 coasted frames @ `632°/s` & `59.0 G`)**, and **`1.997 px` (`corridor` all-faults, 15 coasted frames @ `682°/s`)**.

4. **Non-Corridor Free-3D Automated Aerobatic SITL Profile, `CF-6`/`CF-7` Suite & Dropped-RF Collision-Overlap Analyzer Guard**
   - **Files Modified:** [run_live_px4_acro_sitl.py](../../sim/isaac_pegasus/run_live_px4_acro_sitl.py), [run_live_px4_acro_sitl.sh](../../scripts/run_live_px4_acro_sitl.sh), [perf_analyzer.cpp](../../tools/perf_analyzer/perf_analyzer.cpp), [round2_counterfactual_bench.cpp](../../tools/perf_analyzer/round2_counterfactual_bench.cpp)
   - **Counterfactual Observation:** Round 2's automated stress flight only tested straight Eastward corridor flight (`y ≈ 0`), missing boardless departures, sustained `360°` off-axis gate orbits, high-altitude Split-S dives, and mid-air obstacle clips; additionally, `FlightPerfAnalyzer` attributed unobservable external `≥ 3.8 G` ground collisions occurring *during* a dropped-RF coast window (`pairs[k-1]`, `pairs[k-2]`) to `CoastRecoverySnap` and `GateJitter`.
   - **Remediation & Evidence:** Added `--acro-profile {free3d,corridor}` (default `free3d`: rapid NW liftoff hop off the pad, `360°` `7.0 m`-radius banked funnel orbit at `z = 9.3–10.2 m`, overhead Split-S dive & lateral hook around the 3 reference gates, and terminal high-G ground impact), added `CF-6` and `CF-7` to `round2_counterfactual_bench.cpp`, and guarded `CoastRecoverySnap`, `CrashImpulse`, and `GateJitter` in `perf_analyzer.cpp` when an external `≥ 3.8 G` physical impact occurs inside an active RF packet-drop window.

---

## 6. Round 4 Post-Milestone-5 Audit & Final Hardening Closure (`✅ COMPLETE`)

An independent pre-Phase-3 hardening audit identified **10 residual risks, Round 1–3 regressions, diagnostic blind spots, and untested operational scenarios (`G1`–`G10`)**—including `PolicyBetaCoaster` post-pullout velocity collapse (`0.12 + 0.38 = 0.50`) & `1080p90` / dropped-P-frame coasting, low-speed mid-air pole-rub false ground-ZUPT latching, frozen `std::hypot` dead-reckoning uncertainty & `≥ 0.50 s`-dropout NLOS gate bypass, `FlightPerfAnalyzer` `3.8–10.3 G` aerodynamic crash-masking & sub-frame impact capture, `-24°` pitched-cruise thermal bias observability without VIO, sloped-pad + `+2.2°` TPU camera-roll datum coupling (`+Z_cam ⊥ +Y_FLU` + `1 kHz` gravity-constrained PnP), dynamic `50k–250k+` triangle Vulkan VBO scaling + full-range `NV12` BT.709, and delayed-liftoff (`> 540` frames) `Preint-SO(3)` clock sync.

Full risk analysis, metric-based gap test definitions ([test_milestone5_hardening_audit_gaps.cpp](../../tests/test_milestone5_hardening_audit_gaps.cpp)), and before/after Round 4 verification results (`10/10` gap tests, `11/11` CTest targets, `7/7` `CF-1..CF-7` benchmarks) are documented in [milestone_5_hardening_audit.md](milestone_5_hardening_audit.md).
