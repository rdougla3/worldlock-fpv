#!/usr/bin/env bash
set -euo pipefail

# WorldLock FPV Groundstation — Deterministic Release Packager & Isolated-$HOME Smoke Verifier
# Builds:
#   1. Portable Linux tarball (`dist/releases/worldlock-groundstation_<ver>_linux-<arch>-portable.tar.gz`)
#      containing `bin/ar_fpv_gsd` (with embedded SPIR-V & CNN weights), compiled Vite `web/` bundle,
#      optional Tauri desktop binary (when WebKitGTK dev headers are present), and `setup_hardware_permissions.sh`.
#   2. Native Ubuntu/Debian `.deb` (`dist/releases/worldlock-groundstation_<ver>_<arch>.deb`) when
#      Tauri v2 WebKitGTK 4.1 headers & `cargo` are installed.
#   3. `dist/releases/SHA256SUMS.txt`

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${REPO_ROOT}/build-gss-release"
APP_DIR="${REPO_ROOT}/groundstation/app"
TAURI_DIR="${APP_DIR}/src-tauri"
RELEASE_OUT_DIR="${REPO_ROOT}/dist/releases"

RUN_SMOKE_TEST=0
SKIP_TAURI_DESKTOP=0
for arg in "$@"; do
  case "${arg}" in
    --smoke-test) RUN_SMOKE_TEST=1 ;;
    --skip-tauri-desktop) SKIP_TAURI_DESKTOP=1 ;;
    *)
      echo "Unknown option: ${arg} (supported: --smoke-test, --skip-tauri-desktop)" >&2
      exit 1
      ;;
  esac
done

export PATH="${HOME}/.cargo/bin:${HOME}/.local/bin:${PATH}"

VERSION="$(node -p "require('${APP_DIR}/package.json').version")"
UNAME_M="$(uname -m)"
case "${UNAME_M}" in
  x86_64|amd64) ARCH_LABEL="x64"; DEB_ARCH="amd64"; DEFAULT_TRIPLE="x86_64-unknown-linux-gnu" ;;
  aarch64|arm64) ARCH_LABEL="arm64"; DEB_ARCH="arm64"; DEFAULT_TRIPLE="aarch64-unknown-linux-gnu" ;;
  *) ARCH_LABEL="${UNAME_M}"; DEB_ARCH="${UNAME_M}"; DEFAULT_TRIPLE="${UNAME_M}-unknown-linux-gnu" ;;
esac

if command -v rustc >/dev/null 2>&1; then
  RUST_TRIPLE="$(rustc -vV | awk '/^host:/{print $2}')"
else
  RUST_TRIPLE="${DEFAULT_TRIPLE}"
fi

echo "=== [1/4] Building relocatable C++20 ar_fpv_gsd (v${VERSION}, ${ARCH_LABEL}) ==="
cmake -B "${BUILD_DIR}" -S "${REPO_ROOT}" -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DAR_FPV_GSS_RELEASE_ONLY=ON \
  -DAR_FPV_PORTABLE_RELEASE=ON \
  -DAR_FPV_BUILD_TESTS=OFF
cmake --build "${BUILD_DIR}" --target ar_fpv_gsd ar_fpv_perf_analyzer -j

GSD_BIN="${BUILD_DIR}/groundstation/daemon/ar_fpv_gsd"
PERF_BIN="${BUILD_DIR}/tools/perf_analyzer/ar_fpv_perf_analyzer"

# Verify zero leaked build-directory SPIR-V shader paths in the relocatable daemon binary
if strings "${GSD_BIN}" | grep -Eq "${BUILD_DIR}/core/(compositor|peer_tracker)"; then
  echo "[FAIL] Leaked build-tree SPIR-V shader path found inside ${GSD_BIN}!" >&2
  exit 1
fi

echo "=== [2/4] Building frontend static production bundle ==="
(
  cd "${APP_DIR}"
  if [[ ! -d node_modules ]]; then
    npm ci
  fi
  npm run build
)

mkdir -p "${RELEASE_OUT_DIR}"
STAGE_ROOT="$(mktemp -d)"
trap 'rm -rf "${STAGE_ROOT}"' EXIT

PORTABLE_NAME="worldlock-groundstation_${VERSION}_linux-${ARCH_LABEL}-portable"
PORTABLE_DIR="${STAGE_ROOT}/${PORTABLE_NAME}"
mkdir -p "${PORTABLE_DIR}/bin" "${PORTABLE_DIR}/web"

install -m 0755 "${GSD_BIN}" "${PORTABLE_DIR}/bin/ar_fpv_gsd"
strip --strip-unneeded "${PORTABLE_DIR}/bin/ar_fpv_gsd" 2>/dev/null || true
if [[ -x "${PERF_BIN}" ]]; then
  install -m 0755 "${PERF_BIN}" "${PORTABLE_DIR}/bin/ar_fpv_perf_analyzer"
  strip --strip-unneeded "${PORTABLE_DIR}/bin/ar_fpv_perf_analyzer" 2>/dev/null || true
fi

cp -r "${APP_DIR}/dist/." "${PORTABLE_DIR}/web/"
install -m 0644 "${REPO_ROOT}/groundstation/packaging/linux/99-worldlock-fpv.rules" \
  "${PORTABLE_DIR}/99-worldlock-fpv.rules"
install -m 0755 "${REPO_ROOT}/groundstation/packaging/linux/setup_hardware_permissions.sh" \
  "${PORTABLE_DIR}/setup_hardware_permissions.sh"

cat >"${PORTABLE_DIR}/launch-groundstation-browser.sh" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORT="${AR_FPV_GSD_PORT:-8765}"
echo "Starting WorldLock Groundstation on http://127.0.0.1:${PORT} ..."
"${DIR}/bin/ar_fpv_gsd" --host 127.0.0.1 --port "${PORT}" --web-dir "${DIR}/web" &
GSD_PID=$!
trap 'kill -TERM "${GSD_PID}" 2>/dev/null || true; wait "${GSD_PID}" 2>/dev/null || true' EXIT INT TERM
sleep 0.3
if command -v xdg-open >/dev/null 2>&1 && [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
  xdg-open "http://127.0.0.1:${PORT}" >/dev/null 2>&1 || true
fi
wait "${GSD_PID}"
EOF
chmod 0755 "${PORTABLE_DIR}/launch-groundstation-browser.sh"

echo "=== [3/4] Checking native Tauri v2 desktop bundle (.deb + GUI shell) ==="
HAVE_WEBKIT_DEV=0
if dpkg -s libwebkit2gtk-4.1-dev >/dev/null 2>&1 && command -v cargo >/dev/null 2>&1; then
  HAVE_WEBKIT_DEV=1
fi

if [[ "${SKIP_TAURI_DESKTOP}" -eq 0 && "${HAVE_WEBKIT_DEV}" -eq 1 ]]; then
  mkdir -p "${TAURI_DIR}/binaries"
  install -m 0755 "${PORTABLE_DIR}/bin/ar_fpv_gsd" \
    "${TAURI_DIR}/binaries/ar_fpv_gsd-${RUST_TRIPLE}"
  chmod 0755 "${REPO_ROOT}/groundstation/packaging/linux/deb_postinst.sh"
  (
    cd "${APP_DIR}"
    npx tauri icon src-tauri/icons/icon.png
    npx tauri build --config src-tauri/tauri.release.linux.json
  )
  TAURI_GUI_BIN="${TAURI_DIR}/target/release/ar-fpv-groundstation"
  if [[ -x "${TAURI_GUI_BIN}" ]]; then
    install -m 0755 "${TAURI_GUI_BIN}" "${PORTABLE_DIR}/worldlock-groundstation"
    strip --strip-unneeded "${PORTABLE_DIR}/worldlock-groundstation" 2>/dev/null || true
  fi
  find "${TAURI_DIR}/target/release/bundle/deb" -maxdepth 1 -name '*.deb' -exec \
    cp -f {} "${RELEASE_OUT_DIR}/worldlock-groundstation_${VERSION}_${DEB_ARCH}.deb" \;
else
  echo "[NOTE] Skipping Tauri WebKitGTK GUI compile (libwebkit2gtk-4.1-dev or --skip-tauri-desktop)."
  echo "       Packaging portable daemon + static web UI tarball."
fi

PORTABLE_TAR="${RELEASE_OUT_DIR}/${PORTABLE_NAME}.tar.gz"
tar -C "${STAGE_ROOT}" -czf "${PORTABLE_TAR}" "${PORTABLE_NAME}"

(
  cd "${RELEASE_OUT_DIR}"
  sha256sum *.tar.gz *.deb 2>/dev/null > SHA256SUMS.txt || sha256sum *.tar.gz > SHA256SUMS.txt
)

echo "=== [4/4] Release artifacts ready in ${RELEASE_OUT_DIR} ==="
ls -lh "${RELEASE_OUT_DIR}"

if [[ "${RUN_SMOKE_TEST}" -eq 1 ]]; then
  echo "=== Running isolated-HOME relocatable smoke test outside repo ==="
  SMOKE_DIR="$(mktemp -d)"
  SMOKE_HOME="${SMOKE_DIR}/clean_home"
  mkdir -p "${SMOKE_HOME}"
  tar -C "${SMOKE_DIR}" -xzf "${PORTABLE_TAR}"
  EXTRACTED="${SMOKE_DIR}/${PORTABLE_NAME}"

  SMOKE_TOK="smoke_tok_98765"
  SMOKE_PORT=18765
  HOME="${SMOKE_HOME}" AR_FPV_GSD_SHUTDOWN_TOKEN="${SMOKE_TOK}" \
    "${EXTRACTED}/bin/ar_fpv_gsd" \
      --host 127.0.0.1 \
      --port "${SMOKE_PORT}" \
      --web-dir "${EXTRACTED}/web" \
      >"${SMOKE_DIR}/gsd.log" 2>&1 &
  SMOKE_PID=$!

  cleanup_smoke() {
    kill -9 "${SMOKE_PID}" 2>/dev/null || true
    rm -rf "${SMOKE_DIR}"
  }
  trap cleanup_smoke EXIT

  READY=0
  for _ in $(seq 1 60); do
    if curl -fsS "http://127.0.0.1:${SMOKE_PORT}/api/v1/health" >/dev/null 2>&1; then
      READY=1
      break
    fi
    sleep 0.05
  done
  if [[ "${READY}" -ne 1 ]]; then
    echo "[FAIL] Packaged ar_fpv_gsd did not become healthy in isolated HOME!" >&2
    cat "${SMOKE_DIR}/gsd.log" >&2
    exit 1
  fi

  # 1. Static web UI root serves compiled index.html
  curl -fsS "http://127.0.0.1:${SMOKE_PORT}/" | grep -qi "<!doctype html>"
  # 2. Setup probe + self-seeded starter .glb arena work with zero git repo paths
  curl -fsS "http://127.0.0.1:${SMOKE_PORT}/api/v1/setup/probe" | grep -Fq '"ok":true'
  ARENA_ID="$(curl -fsS "http://127.0.0.1:${SMOKE_PORT}/api/v1/arenas" | python3 -c 'import sys,json; print(json.load(sys.stdin)["arenas"][0]["arena_id"])')"
  GLB_BYTES="$(curl -fsS "http://127.0.0.1:${SMOKE_PORT}/api/v1/arenas/${ARENA_ID}/mesh.glb" | wc -c)"
  if [[ "${GLB_BYTES}" -lt 1000 ]]; then
    echo "[FAIL] Starter .glb export too small (${GLB_BYTES} B)" >&2
    exit 1
  fi
  # 3. Unauthenticated shutdown is rejected (HTTP 403)
  HTTP_UNAUTH="$(curl -s -o /dev/null -w '%{http_code}' -X POST "http://127.0.0.1:${SMOKE_PORT}/api/v1/system/shutdown")"
  if [[ "${HTTP_UNAUTH}" != "403" ]]; then
    echo "[FAIL] Expected HTTP 403 on unauthenticated shutdown, got ${HTTP_UNAUTH}" >&2
    exit 1
  fi
  # 4. Token-authenticated shutdown cleanly stops the daemon (HTTP 200 & exit code 0)
  curl -fsS -X POST \
    -H "X-WorldLock-Shutdown-Token: ${SMOKE_TOK}" \
    "http://127.0.0.1:${SMOKE_PORT}/api/v1/system/shutdown" | grep -Fq '"SHUTTING_DOWN"'
  wait "${SMOKE_PID}"
  trap - EXIT
  rm -rf "${SMOKE_DIR}"
  echo "[PASS] Isolated-HOME relocatable smoke test passed (UI + probe + starter .glb + auth shutdown)."
fi
