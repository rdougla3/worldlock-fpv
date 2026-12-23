#!/usr/bin/env bash
set -euo pipefail

# End-to-End Milestone 3 No-Cheat Outdoor SITL Validation Runner:
#   1. Launches NVIDIA Isaac Sim 6.0.1 + Pegasus 6.0 (`run_outdoor_sitl.py` in `RTX - Real-Time` mode)
#      so Omniverse Kit initializes its Vulkan RTX device cleanly without concurrent startup contention.
#   2. Once `.sim_ready` is signaled (~8.5 s), launches C++20 ROS 2 Jazzy Air-to-Ground Bridge
#      (`ar_fpv_ros2_sitl_bridge`) over Fast-DDS UDPv4.
#   3. Evaluates hidden zero-latency RTX ground truth against SEI-composited Vulkan AR output (`ar_fpv_sitl_grader`).

AR_FPV_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${AR_FPV_ROOT}/build"
ARENA_DIR="${AR_FPV_ROOT}/sim/isaac_pegasus/generated"
GT_DIR="${AR_FPV_ROOT}/sim/grader/generated/hidden_gt"
AR_DIR="${AR_FPV_ROOT}/sim/grader/generated/ar_output"
READY_FILE="${GT_DIR}/.sim_ready"

BRIDGE_ARGS=()
ISAAC_ARGS=()
for arg in "$@"; do
  if [ "$arg" = "--window" ]; then
    BRIDGE_ARGS+=("--window")
  elif [ "$arg" = "--gui" ]; then
    ISAAC_ARGS+=("--gui")
  fi
done

rm -rf "${GT_DIR}" "${AR_DIR}"
mkdir -p "${ARENA_DIR}" "${GT_DIR}" "${AR_DIR}"

# Ensure arena_manifest.json and .glb exist
python3 "${AR_FPV_ROOT}/sim/isaac_pegasus/outdoor_arena_builder.py" --out-dir "${ARENA_DIR}"

# Activate Fast-DDS UDPv4 loopback isolation
source "${AR_FPV_ROOT}/scripts/env_milestone3_sitl.sh"

ISAAC_PID=""
BRIDGE_PID=""
cleanup() {
  if [ -n "${BRIDGE_PID}" ] && kill -0 "${BRIDGE_PID}" 2>/dev/null; then
    kill "${BRIDGE_PID}" 2>/dev/null || true
  fi
  if [ -n "${ISAAC_PID}" ] && kill -0 "${ISAAC_PID}" 2>/dev/null; then
    kill "${ISAAC_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

# 1. Start Isaac Sim 6.0.1 + Pegasus 6.0 Outdoor SITL Publisher first
isaac_run "${AR_FPV_ROOT}/sim/isaac_pegasus/run_outdoor_sitl.py" \
  --arena-dir "${ARENA_DIR}" \
  --gt-out-dir "${GT_DIR}" \
  --ready-file "${READY_FILE}" \
  --wait-subscriber-s 20.0 \
  "${ISAAC_ARGS[@]}" &
ISAAC_PID=$!

# Wait for Omniverse Kit RTX Real-Time renderer + ROS 2 Jazzy node to signal ready (~8-12 s)
for _ in $(seq 1 300); do
  if [ -f "${READY_FILE}" ]; then
    break
  fi
  if ! kill -0 "${ISAAC_PID}" 2>/dev/null; then
    echo "[FAIL] Isaac Sim exited unexpectedly during startup."
    exit 1
  fi
  sleep 0.1
done

if [ ! -f "${READY_FILE}" ]; then
  echo "[FAIL] Timed out waiting for Isaac Sim RTX readiness sentinel."
  exit 1
fi

# 2. Launch C++20 ROS 2 Jazzy Air-to-Ground Bridge over UDPv4
(
  set +u
  source /opt/ros/jazzy/setup.bash
  set -u
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
  export FASTRTPS_DEFAULT_PROFILES_FILE="${AR_FPV_ROOT}/sim/isaac_pegasus/fastdds_udpv4_loopback.xml"
  exec "${BUILD_DIR}/sim/sitl_bridge/ar_fpv_ros2_sitl_bridge" \
    --manifest "${ARENA_DIR}/arena_manifest.json" \
    --grade-out-dir "${AR_DIR}" \
    --record-masks \
    --timeout-s 90 \
    "${BRIDGE_ARGS[@]}"
) &
BRIDGE_PID=$!

wait "${ISAAC_PID}"
wait "${BRIDGE_PID}"

echo ""
"${BUILD_DIR}/sim/grader/ar_fpv_sitl_grader" \
  --gt-dir "${GT_DIR}" \
  --ar-dir "${AR_DIR}"
