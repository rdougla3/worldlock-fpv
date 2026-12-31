#!/bin/sh
set -e

if command -v udevadm >/dev/null 2>&1; then
  udevadm control --reload-rules >/dev/null 2>&1 || true
  udevadm trigger >/dev/null 2>&1 || true
fi

# Grant WFB-ng 802.11 monitor-mode packet injection capabilities to the C++20 daemon only,
# keeping the desktop WebKitGTK UI process completely unprivileged.
if command -v setcap >/dev/null 2>&1 && [ -x /usr/bin/ar_fpv_gsd ]; then
  setcap cap_net_raw,cap_net_admin+eip /usr/bin/ar_fpv_gsd >/dev/null 2>&1 || true
fi

exit 0
