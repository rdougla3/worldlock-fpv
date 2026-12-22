# WorldLock FPV (`ar_fpv`) — Sequential Milestone Task Roadmap

> [!IMPORTANT]
> **Current Project Position (`📍 YOU ARE HERE`):**
> - **Completed:** **Milestone 1** (Core Math, `116 B` SEI Protocol & 4-Face Vulkan Multiview GPU Engine), **Milestone 2** (Zero-Copy `hevc_nvenc` → UDP → `VK_KHR_video_decode_h265` `NV12` Loopback & Live `VK_PRESENT_MODE_IMMEDIATE_KHR` Window), and **Milestone 3 — Task 3.1** (Ubuntu 24.04 SITL Stack Provisioning & `UDPv4` DDS Verification).
> - **Next Immediate Task:** **Milestone 3 — Task 3.2** (*Outdoor USD Arena, `ftheta` Fisheye Rig & Adaptive `.glb` Occlusion Mesh Exporter*).

---

## Milestone 1 — C++20 Core Math, `ENU/FLU/RDF` SEI Protocol & 4-Face Vulkan Multiview (`✅ COMPLETE`)

- [x] **Task 1.1 — Normative Spec & Monorepo Scaffold:** Author replace-in-place [ar_fpv_source_of_truth.md](ar_fpv_source_of_truth.md), CMake/Ninja C++20 build graph, and modular public interfaces under `include/ar_fpv/` (`IPoseProvider`, `ISyncedVideoTransport`, `IOcclusionProvider`, `IDisplayPresenter`).
- [x] **Task 1.2 — Canonical Coordinate Frames & `116 B` Wire Header:** Implement `world = ENU`, `body = FLU`, `cam = RDF` boundary `SO(3)` adapters (`PX4 NED/FRD` & `Isaac USD` camera) and little-endian `FramePoseHeader` (`t_exp_mid_us`, `omega_cam_rdf`, `< 10 km` local `ENU` `float32` guardrail).
- [x] **Task 1.3 — H.265 `PREFIX_SEI_NUT` Codec & Loss-Safe Demuxer:** Implement `user_data_unregistered` SEI packer with IEEE `CRC32` + Annex-B `0x000003` emulation-prevention byte stuffing, paired with `AuSeqKeyedSeiDemuxer` (`au_seq` map eviction preventing FIFO pose shift on dropped P-frames).
- [x] **Task 1.4 — Fisheye Optics & 4-Face `2×2` Tilted-Frustum Pyramid:** Implement Kannala-Brandt (`kb4`) Newton-Raphson unprojection, Omniverse RTX `ftheta` odd-power coefficient mapper, `RGBA32F` 2D ray-direction LUT generator, and 4-face `2×2` tilted-frustum multiview geometry (`92°` guard-band FOV + Euclidean ray-distance linearization).
- [x] **Task 1.5 — Causal `SE(3)` Pose Spline, Camera-IMU Tail & `Policy β`:** Implement `PoseRingBuffer` (`SE(3)` cubic Hermite spline + non-blocking `≤ 15 ms` constant-twist fallback), bias-isolated `ImuPropagatedPoseProvider` (1 kHz camera-SPI IMU tail), and `PolicyBetaCoaster` (`≤ 2` coasted frames, frame 3+ AR suppression & HUD warning).
- [x] **Task 1.6 — GPU Vulkan Multiview Engine & `< 2 s` Synthetic Replay Gate:** Compile SPIR-V shaders and execute hardware `VK_KHR_multiview` depth-only occlusion + 3D AR pass + ray-LUT composite on RTX 4070 SUPER (`0.00002 px` RMS slip @ `400°/s` in `0.96 ms`, `0.058 ms` GPU render time, `0.9975` coarse-triangle fisheye occlusion IoU, `/dev/dri/card1` `DRM_CAP_ASYNC_PAGE_FLIP=1`).

---

## Milestone 2 — Zero-Copy H.265 Hardware Loopback, RF Fault Resilience & Windowed View (`✅ COMPLETE`)

- [x] **Task 2.1 — Shared Vulkan 1.3 Multiview + Vulkan Video `NV12` Device:** Configure unified `VkDevice` enabling `multiview`, `samplerYcbcrConversion`, `timelineSemaphore`, `synchronization2`, `VK_KHR_swapchain`, and `VK_KHR_video_decode_h265` (`q_dec=3`) with immutable `ITU-R BT.709` `VkSamplerYcbcrConversion` sampling directly in `fullscreen_ray_lut.frag`.
- [x] **Task 2.2 — Ultra-Low-Latency `NVENC` Capture Stamper:** Implement `NvencHevcEncoder` (`hevc_nvenc`: `preset=p1`, `tune=ull`, `zerolatency=1`, `delay=0`, `0` B-frames, single-frame VBV, multi-slice, 20–30 frame periodic intra-refresh wave) prepending `PREFIX_SEI_NUT` at `t_exp_mid_us`.
- [x] **Task 2.3 — Kernel UDP MTU Link Emulator & Zero-Copy Transport:** Implement `AF_INET` `SOCK_DGRAM` RTP-style fragmenter/fault-injector (`UdpLinkEmulator`) and `InBandSeiVulkanVideoTransport` (`ISyncedVideoTransport` wrapping zero-copy `AVVkFrame` `NV12` images + timeline semaphores).
- [x] **Task 2.4 — Live Single-Monitor Immediate Swapchain Presenter:** Implement `WindowedSwapchainPresenter` (`GLFW` + `VK_PRESENT_MODE_IMMEDIATE_KHR`, `0.090 ms` mean swapchain blit on `DISPLAY=:0`) and `--window` live 120 Hz preview in `ar_fpv_loopback_profiler`.
- [x] **Task 2.5 — Packet-Loss Resilience & `< 28 ms` Latency Gate:** Pass `test_milestone2_nvenc_vulkan_loopback` (dropped P-frame `au_seq` eviction, 3-frame corrupt-SEI `Policy β` suppression & recovery, intra-refresh healing) and stage-by-stage 120 Hz loopback benchmarks (`1.46 ms` compute/codec/UDP @ `720p120` → `17.56 ms` projected G2G; `2.74 ms` @ `1080p120` → `18.84 ms` projected G2G).

---

## Milestone 3 — Full "No-Cheat" Outdoor SITL (Isaac Sim 6.0.1 + Pegasus 6.0 + PX4 + ROS 2 Jazzy) (`🚧 IN PROGRESS`)

- [x] **Task 3.1 — Ubuntu 24.04 SITL Stack & `UDPv4` DDS Provisioning:** Install and verify `ROS 2 Jazzy`, `PX4-Autopilot v1.14.3` (`px4_sitl_default`), `NVIDIA Isaac Sim 6.0.1` (`~/isaacsim_venv` Python 3.12 on R620+ driver), `Pegasus Simulator 6.0` (`isaac6_jazzy`), and `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` XML loopback isolation (`sim/isaac_pegasus/fastdds_udpv4_loopback.xml`).
- [ ] **Task 3.2 — Outdoor USD Arena, `ftheta` Rig & `.glb` Mesh Exporter (`📍 YOU ARE HERE`):** Author `sim/isaac_pegasus/` semi-structured outdoor USD scene (terrain relief, trees, takeoff mat, ground-surveyed True-ENU vertical AprilTag calibration board), attach `RTX - Real-Time` `120 Hz` `ftheta`-mapped fisheye camera (`map_kb4_to_omniverse_ftheta`), and export adaptive error-bounded `.glb` static occlusion mesh (`≤ 3 cm` Hausdorff tolerance + `1 m` pad mask).
- [ ] **Task 3.3 — No-Cheat Sensor & Calibration Perturbation Injector:** Implement `sim/injector/` streaming 1 kHz camera-SPI IMU (with synthetic noise + turn-on gyro bias), 10–20 Hz single-antenna RTK (with tree-line multipath/dropout toggles + `5 cm` `p_gnss_imu` lever arm), `+1.8°` camera mount offset, and `+8 ms` clock offset.
- [ ] **Task 3.4 — End-to-End ROS 2 Jazzy `UDPv4` Air-to-Ground SITL Bridge:** Connect simulated Air Unit (`PX4 EKF2` `NED/FRD → ENU/FLU` & `USD → RDF` adapters → `ImuPropagatedPoseProvider` → `NvencHevcEncoder` + `PREFIX_SEI_NUT` → `UdpLinkEmulator`) to Ground Compositor (`InBandSeiVulkanVideoTransport` → `StaticMeshOcclusionProvider` → live `WindowedSwapchainPresenter`).
- [ ] **Task 3.5 — Pre-Arm Pad Origin Ritual (`tools/pad_calibrator/`):** Integrate AprilTag detection + fisheye `solvePnP` against the ground-surveyed vertical board during the 3-second pre-arm check to lock `(0,0,0)` ground height (`< 1 cm`), pitch/roll, True-ENU yaw (`< 0.15°`), and stationary camera-IMU turn-on `b_g_cam`.
- [ ] **Task 3.6 — Automated `400°/s` Pixel-Slip & Occlusion IoU Grader:** Build `sim/grader/` comparing composited virtual gate masks against hidden zero-latency ground-truth renders across scripted `400°/s` snap-rolls and low passes behind trees (acceptance gates: **`< 3.0 px` RMS slip**, **`> 0.95` occlusion IoU**).

---

## Milestone 4 — Pilot-in-the-Loop Direct `DRM/KMS` Goggle Flight & Payload Benchmark (`⏳ PENDING`)

- [ ] **Task 4.1 — Bare-Metal `DrmLeasePresenter` Scanout:** Complete `VK_EXT_acquire_drm_display` + `DRM_MODE_PAGE_FLIP_ASYNC` direct lease presentation on `card1-HDMI-A-1` into zero-frame-buffer `90/120 Hz` HDMI/DP FPV goggles.
- [ ] **Task 4.2 — Live ExpressLRS Controller Acro Flight Test:** Connect USB HID ExpressLRS radio controller into PX4 SITL / Pegasus on Ubuntu 24.04 for live human pilot-in-the-loop gate racing through occluded tree corridors.
- [ ] **Task 4.3 — Tier B1 vs. Tier B2 Canopy-Dropout Benchmark:** Quantify registration drift under simulated tree-canopy RTK multipath/dropouts comparing **Tier B1 (`~35–45 g` Single-RTK + Camera-SPI IMU)** against **Tier B2 (`~75–85 g` `OpenVINS` + Single-RTK)** to lock Phase 2 airframe BOM.

---

## Phase 2 Preview — Physical 5" Airframe & `WFB-ng` RF Hardware Bring-Up (`⏳ FUTURE`)

- [ ] **Task 5.1 — Hardware FSYNC Camera-IMU Co-Mount & `Kalibr` Calibration:** Benchtop `120 Hz` global-shutter MIPI CSI camera (`AR0234`/`OV9782`) + housing-bolted `ICM-42688-P` SPI IMU FSYNC trigger validation (`|Δt_sync| ≤ 0.2 ms`).
- [ ] **Task 5.2 — `WFB-ng` Raw Wi-Fi Monitor-Mode Link Integration:** `RTL8812AU/EU` `k=8, n=12` FEC injection + optional dual RTP extension header pose stamping into the Ubuntu 24.04 Ground Station.
- [ ] **Task 5.3 — Outdoor Field Arena Mapping & Glass-to-Glass Photon Audit:** 3-minute pre-flight `.glb` mapping pass, Pad Origin Ritual field validation, and high-speed LED/oscilloscope photon-to-photon latency measurement (`≤ 30 ms`).
