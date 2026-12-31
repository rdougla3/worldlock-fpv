#!/usr/bin/env bash
set -euo pipefail

# One-time hardware permissions setup helper for portable Linux tarball users
# (automatically executed during `apt install` when using the `.deb` package).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RULES_SRC="${SCRIPT_DIR}/99-worldlock-fpv.rules"
GSD_BIN="${SCRIPT_DIR}/bin/ar_fpv_gsd"

if [[ "${EUID}" -ne 0 ]]; then
  echo "Re-running with sudo to install udev rules and WFB-ng network capabilities..."
  exec sudo "$0" "$@"
fi

if [[ -f "${RULES_SRC}" ]]; then
  install -m 0644 "${RULES_SRC}" /etc/udev/rules.d/99-worldlock-fpv.rules
  udevadm control --reload-rules || true
  udevadm trigger || true
  echo "[OK] Installed /etc/udev/rules.d/99-worldlock-fpv.rules"
fi

if [[ -x "${GSD_BIN}" ]] && command -v setcap >/dev/null 2>&1; then
  setcap cap_net_raw,cap_net_admin+eip "${GSD_BIN}"
  echo "[OK] Granted cap_net_raw,cap_net_admin+eip to ${GSD_BIN}"
fi
