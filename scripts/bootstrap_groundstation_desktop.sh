#!/usr/bin/env bash
set -euo pipefail

# Idempotent Ubuntu 24.04 LTS bootstrap for WorldLock FPV Linux Desktop Groundstation
# - Checks/installs Tauri v2 WebKitGTK 4.1 dev headers (when sudo is available)
# - Installs user-space Rust toolchain via rustup (if cargo/rustc are not yet present)
# - Installs npm dependencies for groundstation/app

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
APP_DIR="${REPO_ROOT}/groundstation/app"

echo "[bootstrap_groundstation] Checking Ubuntu 24.04 system packages for Tauri v2..."
MISSING_PKGS=()
for pkg in libwebkit2gtk-4.1-dev libgtk-3-dev libayatana-appindicator3-dev librsvg2-dev patchelf; do
  if ! dpkg -s "${pkg}" >/dev/null 2>&1; then
    MISSING_PKGS+=("${pkg}")
  fi
done

if (( ${#MISSING_PKGS[@]} > 0 )); then
  if sudo -n true 2>/dev/null; then
    echo "[bootstrap_groundstation] Installing missing apt packages: ${MISSING_PKGS[*]}"
    sudo apt-get update -qq
    sudo apt-get install -y "${MISSING_PKGS[@]}"
  else
    echo "[bootstrap_groundstation] NOTE: Optional native Tauri v2 apt dev packages missing (${MISSING_PKGS[*]})."
    echo "  Run manually with sudo when packaging the native .deb/Tauri binary:"
    echo "    sudo apt-get update && sudo apt-get install -y ${MISSING_PKGS[*]}"
  fi
fi

if ! command -v cargo >/dev/null 2>&1 && [[ ! -x "${HOME}/.cargo/bin/cargo" ]]; then
  echo "[bootstrap_groundstation] Installing user-space Rust stable toolchain (rustup)..."
  curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal
fi

export PATH="${HOME}/.cargo/bin:${HOME}/.local/bin:${PATH}"

if [[ -f "${APP_DIR}/package.json" ]]; then
  echo "[bootstrap_groundstation] Installing npm packages in ${APP_DIR}..."
  (cd "${APP_DIR}" && npm install)
fi

echo "[bootstrap_groundstation] Ready."
