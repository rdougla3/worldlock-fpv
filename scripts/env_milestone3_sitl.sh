#!/usr/bin/env bash
# Source this file (`source scripts/env_milestone3_sitl.sh`) to configure:
#   - Fast-DDS UDPv4 loopback transport (disabling SHM across system ROS 2 Jazzy <-> Isaac Sim 6.0.1)
#   - Isaac Sim 6.0.1 + Pegasus 6.0 `isaac_run` helper enforcing RTX - Real-Time VRAM guardrails

AR_FPV_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ISAACSIM_VENV="${ISAACSIM_VENV:-${HOME}/isaacsim_venv}"
export ISAACSIM_PYTHON="${ISAACSIM_VENV}/bin/python3"
export OMNI_KIT_ACCEPT_EULA=YES

if [ -x "${ISAACSIM_PYTHON}" ]; then
  export ISAACSIM_PATH="$("${ISAACSIM_PYTHON}" -c "import importlib.util; s=importlib.util.find_spec('isaacsim'); print(s.submodule_search_locations[0] if s else '')" 2>/dev/null || true)"
fi

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export FASTRTPS_DEFAULT_PROFILES_FILE="${AR_FPV_ROOT}/sim/isaac_pegasus/fastdds_udpv4_loopback.xml"

# Launches Isaac Sim 6.0.1 / Pegasus 6.0 scripts cleanly isolated from system ROS 2 PYTHONPATH while
# enabling Isaac Sim's internal ROS 2 Jazzy bridge over UDPv4 in RTX - Real-Time mode.
isaac_run() {
  if [ ! -x "${ISAACSIM_PYTHON}" ] || [ -z "${ISAACSIM_PATH:-}" ]; then
    echo "[ar_fpv] Isaac Sim 6.0.1 venv not found at ${ISAACSIM_VENV}. Run ./scripts/setup_milestone3_sitl_userspace.sh first."
    return 1
  fi

  (
    unset ROS_VERSION ROS_PYTHON_VERSION AMENT_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH
    if [ -n "${LD_LIBRARY_PATH:-}" ]; then
      export LD_LIBRARY_PATH
      LD_LIBRARY_PATH="$(echo "${LD_LIBRARY_PATH}" | tr ':' '\n' | grep -vE '^/opt/ros/(humble|iron|jazzy)' | paste -sd':' -)"
    fi

    export ROS_DISTRO=jazzy
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
    export FASTRTPS_DEFAULT_PROFILES_FILE="${AR_FPV_ROOT}/sim/isaac_pegasus/fastdds_udpv4_loopback.xml"
    if [ -d "${ISAACSIM_PATH}/exts/isaacsim.ros2.core/jazzy/lib" ]; then
      export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+${LD_LIBRARY_PATH}:}${ISAACSIM_PATH}/exts/isaacsim.ros2.core/jazzy/lib"
    elif [ -d "${ISAACSIM_PATH}/exts/isaacsim.ros2.bridge/jazzy/lib" ]; then
      export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+${LD_LIBRARY_PATH}:}${ISAACSIM_PATH}/exts/isaacsim.ros2.bridge/jazzy/lib"
    fi

    if [ $# -eq 0 ]; then
      exec "${ISAACSIM_VENV}/bin/isaacsim" --/rtx/rendermode="RaytracedLighting"
    elif [[ "$1" == --* ]]; then
      exec "${ISAACSIM_VENV}/bin/isaacsim" --/rtx/rendermode="RaytracedLighting" "$@"
    elif [ -f "$1" ]; then
      local script_path="$1"
      shift
      exec "${ISAACSIM_PYTHON}" "${script_path}" "$@"
    else
      echo "Usage: isaac_run [script.py | --isaac-flags...]"
      return 1
    fi
  )
}

echo "[ar_fpv] Milestone 3 UDPv4 Fast-DDS + Isaac Sim 6.0.1 environment active (FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS})."
