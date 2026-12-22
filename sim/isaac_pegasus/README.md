# Isaac Sim + Pegasus Outdoor SITL Rig (Milestone 3)

Houses the Ubuntu 24.04 outdoor USD arena, Pegasus PX4 quadcopter rig, Omniverse RTX `ftheta` fisheye camera (odd-power mapped via `ar_fpv::map_kb4_to_omniverse_ftheta`), ground-surveyed vertical AprilTag calibration board, and adaptive-decimated `.glb` static occlusion mesh exporter.

- **VRAM Guardrail:** Always run in `RTX - Real-Time` mode (`1280x720 @ 120 FPS` or `1920x1080 @ 90/120 FPS`).
- **DDS Process Boundary:** Set `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` across Isaac Sim and ROS 2 Jazzy nodes.
