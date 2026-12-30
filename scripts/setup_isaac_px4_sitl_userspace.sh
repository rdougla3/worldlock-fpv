#!/usr/bin/env bash
set -euo pipefail

# User-space Isaac Sim 6.0.1 + Pegasus 6.0 + PX4 v1.14.3 SITL installer (NO sudo required; idempotent & driver-620+ compatible):
#   1. Isolated Python venv (~/px4_venv with empy==3.3.4) + PX4-Autopilot v1.14.3 SITL (~/PX4-Autopilot)
#   2. NVIDIA Isaac Sim 6.0.1.0 (~/isaacsim_venv on native Ubuntu 24.04 Python 3.12 — supports R595+/R620+
#      drivers without the legacy Isaac Sim 5.1 librtx.scenedb.plugin.so segfault, and bundles ROS 2 Jazzy)
#   3. Pegasus Simulator 6.0 (PR #144 commit fcb99c0 migrated for Isaac Sim 6.0 + ROS 2 Jazzy)

ISAAC_VENV="${HOME}/isaacsim_venv"
LEGACY_ISAAC5_DIR="${HOME}/isaacsim"
PEGASUS_DIR="${HOME}/PegasusSimulator"
PX4_DIR="${HOME}/PX4-Autopilot"
PX4_VENV="${HOME}/px4_venv"
export OMNI_KIT_ACCEPT_EULA=YES

echo "=== [1/3] Setting up PX4-Autopilot v1.14.3 SITL (Ubuntu 24.04 PEP-668 & empy==3.3.4 safe) ==="
if [ ! -d "${PX4_VENV}" ]; then
  python3 -m venv "${PX4_VENV}"
fi
"${PX4_VENV}/bin/pip" install --upgrade pip
"${PX4_VENV}/bin/pip" install \
  setuptools wheel kconfiglib jinja2 "empy==3.3.4" jsonschema pyros-genmsg \
  packaging toml numpy future pyyaml cerberus lxml pymavlink pyserial pyulog \
  sympy six psutil requests

if [ ! -d "${PX4_DIR}" ]; then
  git clone --branch v1.14.3 --recursive https://github.com/PX4/PX4-Autopilot.git "${PX4_DIR}"
else
  echo "[PX4] ${PX4_DIR} already exists; skipping clone."
fi

if [ ! -x "${PX4_DIR}/build/px4_sitl_default/bin/px4" ]; then
  echo "[PX4] Building px4_sitl_default (headless MAVLink binary for Pegasus)..."
  (
    export PATH="${PX4_VENV}/bin:${PATH}"
    sed -i 's/^[[:space:]]*-Werror$/\t\t-Wno-error/' "${PX4_DIR}/cmake/px4_add_common_flags.cmake"
    export CXXFLAGS="${CXXFLAGS:-} -include cstdint -Wno-error"
    export CFLAGS="${CFLAGS:-} -include stdint.h -Wno-error"
    cd "${PX4_DIR}"
    if [ -f build/px4_sitl_default/CMakeCache.txt ] && ! grep -q "cstdint" build/px4_sitl_default/CMakeCache.txt; then
      rm -f build/px4_sitl_default/CMakeCache.txt
    fi
    DONT_RUN=1 make px4_sitl_default
  )
else
  echo "[PX4] ${PX4_DIR}/build/px4_sitl_default/bin/px4 already built."
fi

# Clean up legacy Isaac Sim 5.1.0 standalone folder if present (incompatible with R620+ drivers)
if [ -d "${LEGACY_ISAAC5_DIR}" ]; then
  echo "[Isaac Sim] Removing driver-incompatible legacy 5.1.0 directory ${LEGACY_ISAAC5_DIR}..."
  rm -rf "${LEGACY_ISAAC5_DIR}"
fi

echo "=== [2/3] Installing NVIDIA Isaac Sim 6.0.1.0 into Python 3.12 venv (${ISAAC_VENV}) ==="
if [ ! -d "${ISAAC_VENV}" ]; then
  python3 -m venv "${ISAAC_VENV}"
fi
if ! "${ISAAC_VENV}/bin/python3" -c "import importlib.util, sys; sys.exit(0 if importlib.util.find_spec('isaacsim') else 1)" 2>/dev/null; then
  "${ISAAC_VENV}/bin/pip" install --upgrade pip setuptools wheel
  "${ISAAC_VENV}/bin/pip" install "isaacsim[all,extscache]==6.0.1.0" --extra-index-url https://pypi.nvidia.com
else
  echo "[Isaac Sim 6.0.1.0] Already installed in ${ISAAC_VENV}; skipping pip download."
fi

ISAAC_PKG_PATH="$("${ISAAC_VENV}/bin/python3" -c "import importlib.util; print(importlib.util.find_spec('isaacsim').submodule_search_locations[0])")"
echo "[Isaac Sim 6.0.1.0] Installed at ISAACSIM_PATH=${ISAAC_PKG_PATH}"

echo "=== [3/3] Installing Pegasus Simulator 6.0 (Isaac Sim 6.0 + ROS 2 Jazzy branch) ==="
if [ ! -d "${PEGASUS_DIR}" ]; then
  git clone https://github.com/PegasusSimulator/PegasusSimulator.git "${PEGASUS_DIR}"
fi
git -C "${PEGASUS_DIR}" fetch origin refs/pull/144/head:isaac6_jazzy --force
git -C "${PEGASUS_DIR}" checkout isaac6_jazzy

export ISAACSIM_PATH="${ISAAC_PKG_PATH}"
"${ISAAC_VENV}/bin/pip" install --no-build-isolation --editable "${PEGASUS_DIR}/extensions/pegasus.simulator"

echo "=== [DONE] User-space SITL stack (PX4 v1.14.3 + Isaac Sim 6.0.1 + Pegasus 6.0) is installed! ==="
echo "Source ./scripts/env_isaac_ros2_sitl.sh to activate UDPv4 Fast-DDS + isaac_run (RTX Real-Time mode)."
