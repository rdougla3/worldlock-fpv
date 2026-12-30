#!/usr/bin/env bash
set -euo pipefail

# Live ExpressLRS Controller + PX4 v1.14.3 + Pegasus 6.0 + Isaac Sim 6.0.1 Acro Flight & Stress-Gate Launcher.
#   - Usage (live pilot flight with USB HID ExpressLRS controller + 120 Hz Vulkan window or DRM goggle lease):
#       ./scripts/run_live_px4_acro_sitl.sh --window
#       ./scripts/run_live_px4_acro_sitl.sh --drm --window
#   - Usage (automated closed-loop PX4 v1.14.3 + Pegasus 6.0 + AR Bridge smoke or stress test):
#       ./scripts/run_live_px4_acro_sitl.sh --autopilot-acro-smoke
#       ./scripts/run_live_px4_acro_sitl.sh --stress-test --enforce-gates

AR_FPV_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${AR_FPV_ROOT}/build"
ARENA_DIR="${AR_FPV_ROOT}/sim/isaac_pegasus/generated"
LIVE_DIR="${AR_FPV_ROOT}/sim/grader/generated/live_px4_acro"
READY_FILE="${LIVE_DIR}/.px4_sim_ready"
SUMMARY_JSON="${LIVE_DIR}/px4_flight_summary.json"
GT_BLACKBOX_DIR="${LIVE_DIR}/gt_blackbox"
BRIDGE_LOG_DIR="${LIVE_DIR}/bridge_log"
PERF_REPORT_JSON="${LIVE_DIR}/perf_report.json"

BRIDGE_ARGS=()
ISAAC_ARGS=()
ANALYZER_ARGS=()
TIMEOUT_S="3600"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --window)
      BRIDGE_ARGS+=("--window")
      shift
      ;;
    --drm)
      BRIDGE_ARGS+=("--drm")
      shift
      ;;
    --drm-connector)
      BRIDGE_ARGS+=("--drm-connector" "$2")
      shift 2
      ;;
    --gui)
      ISAAC_ARGS+=("--gui")
      shift
      ;;
    --joystick-dev)
      ISAAC_ARGS+=("--joystick-dev" "$2")
      shift 2
      ;;
    --channel-map)
      ISAAC_ARGS+=("--channel-map" "$2")
      shift 2
      ;;
    --autopilot-acro-smoke)
      ISAAC_ARGS+=("--autopilot-acro-smoke")
      TIMEOUT_S="90"
      shift
      ;;
    --stress-test)
      ISAAC_ARGS+=("--stress-test")
      TIMEOUT_S="180"
      shift
      ;;
    --acro-profile)
      ISAAC_ARGS+=("--acro-profile" "$2")
      shift 2
      ;;
    --legacy-baseline)
      ISAAC_ARGS+=("--legacy-baseline")
      shift
      ;;
    --airframe)
      ISAAC_ARGS+=("--airframe" "$2")
      shift 2
      ;;
    --ekf-source)
      ISAAC_ARGS+=("--ekf-source" "$2")
      shift 2
      ;;
    --unhardened-px4-ekf)
      ISAAC_ARGS+=("--unhardened-px4-ekf")
      shift
      ;;
    --rtk-mode)
      ISAAC_ARGS+=("--rtk-mode" "$2")
      shift 2
      ;;
    --clock-offset-us)
      ISAAC_ARGS+=("--clock-offset-us" "$2")
      shift 2
      ;;
    --rf-loss-pct)
      BRIDGE_ARGS+=("--rf-loss-pct" "$2")
      shift 2
      ;;
    --disable-online-clock-sync)
      BRIDGE_ARGS+=("--disable-online-clock-sync")
      shift
      ;;
    --force-boardless-clock-sync)
      BRIDGE_ARGS+=("--force-boardless-clock-sync")
      shift
      ;;
    --record-occlusion-depth)
      ISAAC_ARGS+=("--record-occlusion-depth")
      BRIDGE_ARGS+=("--record-masks")
      shift
      ;;
    --record-masks)
      BRIDGE_ARGS+=("--record-masks")
      shift
      ;;
    --enforce-gates)
      ANALYZER_ARGS+=("--enforce-gates")
      shift
      ;;
    --duration-s)
      ISAAC_ARGS+=("--duration-s" "$2")
      shift 2
      ;;
    --arena-preset)
      ISAAC_ARGS+=("--arena-preset" "$2")
      shift 2
      ;;
    --override-occlusion-glb)
      ISAAC_ARGS+=("--override-occlusion-glb" "$2")
      shift 2
      ;;
    --out-perf-json)
      PERF_REPORT_JSON="$2"
      shift 2
      ;;
    *)
      shift
      ;;
  esac
done

rm -rf "${LIVE_DIR}"
mkdir -p "${ARENA_DIR}" "${LIVE_DIR}" "${GT_BLACKBOX_DIR}" "${BRIDGE_LOG_DIR}"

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

# 1. Boot Isaac Sim 6.0.1 + Pegasus 6.0 + PX4-Autopilot v1.14.3 SITL first
isaac_run "${AR_FPV_ROOT}/sim/isaac_pegasus/run_live_px4_acro_sitl.py" \
  --arena-dir "${ARENA_DIR}" \
  --gt-out-dir "${GT_BLACKBOX_DIR}" \
  --ready-file "${READY_FILE}" \
  --summary-json "${SUMMARY_JSON}" \
  "${ISAAC_ARGS[@]}" &
ISAAC_PID=$!

for _ in $(seq 1 900); do
  if [ -f "${READY_FILE}" ]; then
    break
  fi
  if ! kill -0 "${ISAAC_PID}" 2>/dev/null; then
    echo "[FAIL] Live PX4 + Isaac Sim process exited during startup."
    exit 1
  fi
  sleep 0.1
done

if [ ! -f "${READY_FILE}" ]; then
  echo "[FAIL] Timed out waiting for PX4 v1.14.3 + Isaac Sim readiness sentinel."
  exit 1
fi

# 2. Attach C++20 ROS 2 Jazzy Air-to-Ground SEI/NVENC/Vulkan Bridge (--window and/or --drm)
(
  set +u
  source /opt/ros/jazzy/setup.bash
  set -u
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
  export FASTRTPS_DEFAULT_PROFILES_FILE="${AR_FPV_ROOT}/sim/isaac_pegasus/fastdds_udpv4_loopback.xml"
  exec "${BUILD_DIR}/sim/sitl_bridge/ar_fpv_ros2_sitl_bridge" \
    --manifest "${ARENA_DIR}/arena_manifest.json" \
    --grade-out-dir "${BRIDGE_LOG_DIR}" \
    --timeout-s "${TIMEOUT_S}" \
    "${BRIDGE_ARGS[@]}"
) &
BRIDGE_PID=$!

ISAAC_RC=0
wait "${ISAAC_PID}" || ISAAC_RC=$?
for _ in $(seq 1 50); do
  if ! kill -0 "${BRIDGE_PID}" 2>/dev/null; then
    break
  fi
  sleep 0.1
done
if kill -0 "${BRIDGE_PID}" 2>/dev/null; then
  kill -INT "${BRIDGE_PID}" 2>/dev/null || true
fi
wait "${BRIDGE_PID}" || true
if [ "${ISAAC_RC}" -ne 0 ]; then
  echo "[FAIL] Live PX4 + Isaac Sim exited with code ${ISAAC_RC}."
  exit "${ISAAC_RC}"
fi

if [ -f "${GT_BLACKBOX_DIR}/hidden_gt_log.json" ] && [ -f "${BRIDGE_LOG_DIR}/ar_output_log.json" ]; then
  echo ""
  "${BUILD_DIR}/tools/perf_analyzer/ar_fpv_perf_analyzer" \
    --gt-dir "${GT_BLACKBOX_DIR}" \
    --ar-dir "${BRIDGE_LOG_DIR}" \
    --out-json "${PERF_REPORT_JSON}" \
    "${ANALYZER_ARGS[@]}"
fi
