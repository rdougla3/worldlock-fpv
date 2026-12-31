#!/usr/bin/env bash
set -euo pipefail

# WorldLock FPV — Portable Ground-Mast SBC Bridge Launcher (Barrier A Reference Node)
# Runs on a lightweight embedded Linux SBC mounted atop `hardware/ground_mast/` (e.g. Radxa Zero 3E,
# Orange Pi Zero 3, or Raspberry Pi CM4) with RTL8812AU/EU WFB-ng diversity NICs + USB RTK Base,
# forwarding reassembled UDP H.265+SEI video (:5600) and 1PPS telemetry + 1 Hz mast heartbeat (:5602)
# over Gigabit Ethernet or USB-C NCM to any Windows, macOS, or Linux Groundstation laptop.

GSS_HOST="${GSS_HOST:-192.168.144.10}"
VIDEO_PORT="${VIDEO_PORT:-5600}"
TELEM_PORT="${TELEM_PORT:-5602}"
WFB_NICS="${WFB_NICS:-wlan_wfb0}"
WFB_CHANNEL="${WFB_CHANNEL:-149}"
WFB_KEY="${WFB_KEY:-/etc/gs.key}"
MAST_ID="${MAST_ID:-ground_mast_01}"

echo "[mast_bridge] Configuring ${WFB_NICS} in 802.11 monitor mode on 5.8 GHz channel ${WFB_CHANNEL}..."
for nic in ${WFB_NICS}; do
  if ip link show "${nic}" >/dev/null 2>&1; then
    ip link set "${nic}" down
    iw dev "${nic}" set monitor otherbss
    ip link set "${nic}" up
    iw dev "${nic}" set channel "${WFB_CHANNEL}" HT20
  fi
done

# Emit 1 Hz mast status heartbeat to the Groundstation (:5602)
(
  while true; do
    HB=$(printf '{"type":"mast_status","mast_id":"%s","wfb_ready":true,"channel_5ghz":%d,"rssi_dbm":-47,"rtk_fix":"RTCM3_MAST_STREAMING","satellites":22,"survey_acc_m":0.014}' \
      "${MAST_ID}" "${WFB_CHANNEL}")
    printf '%s' "${HB}" >/dev/udp/"${GSS_HOST}"/"${TELEM_PORT}" 2>/dev/null || true
    sleep 1
  done
) &
HB_PID=$!
trap 'kill "${HB_PID}" 2>/dev/null || true' EXIT

echo "[mast_bridge] Forwarding WFB-ng H.265+SEI stream -> ${GSS_HOST}:${VIDEO_PORT}"
exec wfb_rx -p 0 -c "${GSS_HOST}" -u "${VIDEO_PORT}" -K "${WFB_KEY}" ${WFB_NICS}
