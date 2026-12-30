#!/usr/bin/env bash
set -euo pipefail

# End-to-End 2-Drone Lead-Chase Outdoor SITL Validation Runner:
#   1. Launches NVIDIA Isaac Sim 6.0.1 + Pegasus 6.0 (`run_multi_drone_lead_chase_sitl.py` in `RTX - Real-Time` mode)
#      rendering Rival Lead Drone B (5" X-frame quad + configurable COB LED mode) ahead of Ego Drone A.
#   2. Launches C++20 ROS 2 Jazzy Air-to-Ground Bridge (`ar_fpv_ros2_sitl_bridge --peer-tracker <mode>`) over UDPv4.
#   3. Evaluates both Milestone 3 gate slip/occlusion IoU AND Multi-Drone Peer Trail-Head CoM Registration & Shake.

AR_FPV_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${AR_FPV_ROOT}/build"
ARENA_DIR="${AR_FPV_ROOT}/sim/isaac_pegasus/generated"
GT_DIR="${AR_FPV_ROOT}/sim/grader/generated/multi_drone_gt"
AR_DIR="${AR_FPV_ROOT}/sim/grader/generated/multi_drone_ar"
READY_FILE="${GT_DIR}/.sim_ready"

PEER_TRACKER="chrominance_beacon"
PEER_LEDS=""
BRIDGE_ARGS=()
ISAAC_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --peer-tracker)
      PEER_TRACKER="$2"
      shift 2
      ;;
    --peer-leds)
      PEER_LEDS="$2"
      shift 2
      ;;
    --window)
      BRIDGE_ARGS+=("--window")
      shift
      ;;
    --gui)
      ISAAC_ARGS+=("--gui")
      shift
      ;;
    *)
      shift
      ;;
  esac
done

if [ -z "${PEER_LEDS}" ]; then
  if [ "${PEER_TRACKER}" = "chrominance_strobe" ]; then
    PEER_LEDS="strobe"
  elif [ "${PEER_TRACKER}" = "micro_heatmap_cnn" ] || [ "${PEER_TRACKER}" = "ego_motion_contrast" ]; then
    PEER_LEDS="off"
  else
    PEER_LEDS="continuous"
  fi
fi

rm -rf "${GT_DIR}" "${AR_DIR}"
mkdir -p "${ARENA_DIR}" "${GT_DIR}" "${AR_DIR}"

source "${AR_FPV_ROOT}/scripts/env_isaac_ros2_sitl.sh"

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

isaac_run "${AR_FPV_ROOT}/sim/isaac_pegasus/run_multi_drone_lead_chase_sitl.py" \
  --arena-dir "${ARENA_DIR}" \
  --gt-out-dir "${GT_DIR}" \
  --peer-leds "${PEER_LEDS}" \
  --ready-file "${READY_FILE}" \
  --wait-subscriber-s 20.0 \
  "${ISAAC_ARGS[@]}" &
ISAAC_PID=$!

for _ in $(seq 1 350); do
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
    --peer-tracker "${PEER_TRACKER}" \
    --record-masks \
    --timeout-s 90 \
    "${BRIDGE_ARGS[@]}"
) &
BRIDGE_PID=$!

wait "${BRIDGE_PID}"
wait "${ISAAC_PID}" || true

echo ""
"${BUILD_DIR}/sim/grader/ar_fpv_sitl_grader" \
  --gt-dir "${GT_DIR}" \
  --ar-dir "${AR_DIR}"
