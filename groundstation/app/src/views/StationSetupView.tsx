import React, { useState } from 'react';
import {
  CheckCircle2,
  AlertTriangle,
  Radio,
  Cpu,
  Compass,
  Monitor,
  RefreshCw,
  ArrowRight,
  Gamepad2,
} from 'lucide-react';
import type {
  BackendMode,
  StationReadiness,
  StationSettings,
  WfbTransportMode,
} from '../types/groundstation';
import { gsdApi } from '../lib/api';

interface StationSetupViewProps {
  settings: StationSettings | null;
  readiness: StationReadiness | null;
  onRefresh: () => Promise<void>;
  onNextStage: () => void;
}

export const StationSetupView: React.FC<StationSetupViewProps> = ({
  settings,
  readiness,
  onRefresh,
  onNextStage,
}) => {
  const [saving, setSaving] = useState(false);
  const [errorMsg, setErrorMsg] = useState('');

  if (!settings || !readiness) {
    return <div className="panel">Probing groundstation hardware & links...</div>;
  }

  const updateBackendMode = async (mode: BackendMode) => {
    setSaving(true);
    setErrorMsg('');
    try {
      await gsdApi.saveSettings({ ...settings, backend_mode: mode });
      await onRefresh();
    } catch (e) {
      setErrorMsg(e instanceof Error ? e.message : String(e));
    } finally {
      setSaving(false);
    }
  };

  const updateWfbChannel = async (ch: number) => {
    setSaving(true);
    try {
      await gsdApi.saveSettings({
        ...settings,
        wfb_config: { ...settings.wfb_config, channel_5ghz: ch },
      });
      await onRefresh();
    } finally {
      setSaving(false);
    }
  };

  const updateWfbTransportMode = async (transport_mode: WfbTransportMode) => {
    setSaving(true);
    try {
      await gsdApi.saveSettings({
        ...settings,
        wfb_config: { ...settings.wfb_config, transport_mode },
      });
      await onRefresh();
    } finally {
      setSaving(false);
    }
  };

  const updateMastPorts = async (videoPort: number, telemPort: number, controlEp: string) => {
    setSaving(true);
    try {
      await gsdApi.saveSettings({
        ...settings,
        wfb_config: {
          ...settings.wfb_config,
          mast_video_udp_port: videoPort,
          mast_telemetry_udp_port: telemPort,
          mast_control_endpoint: controlEp,
        },
      });
      await onRefresh();
    } finally {
      setSaving(false);
    }
  };

  const updateRtkDatum = async (lat: number, lon: number, alt: number) => {
    setSaving(true);
    try {
      await gsdApi.saveSettings({
        ...settings,
        rtk_base_config: {
          ...settings.rtk_base_config,
          fixed_lat_deg: lat,
          fixed_lon_deg: lon,
          fixed_alt_ellipsoid_m: alt,
        },
      });
      await onRefresh();
    } finally {
      setSaving(false);
    }
  };

  return (
    <div style={{ display: 'flex', flexDirection: 'column', gap: '1.1rem' }}>
      <div className="panel" style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', flexWrap: 'wrap', gap: '1rem' }}>
        <div>
          <h2 style={{ margin: 0, fontSize: '1.15rem' }}>
            Stage 1 — Groundstation Hardware &amp; Link Setup
          </h2>
          <p style={{ margin: '0.25rem 0 0', fontSize: '0.83rem', color: 'var(--text-secondary)' }}>
            Configure operating backend, 5.8 GHz WFB-ng RF link, Portable RTK Base datum, True-ENU Pad Origin Ritual, and 90/120 Hz direct DRM goggle outputs.
          </p>
        </div>

        <div style={{ display: 'flex', alignItems: 'center', gap: '0.6rem' }}>
          <div style={{ display: 'inline-flex', background: 'var(--bg-input)', padding: '3px', borderRadius: '9px', border: '1px solid var(--border-subtle)' }}>
            <button
              type="button"
              data-testid="mode-sitl-btn"
              className={`btn ${settings.backend_mode === 'sitl' ? 'btn-primary' : 'btn-ghost'}`}
              disabled={saving}
              onClick={() => updateBackendMode('sitl')}
            >
              SITL / Simulator
            </button>
            <button
              type="button"
              data-testid="mode-hardware-btn"
              className={`btn ${settings.backend_mode === 'hardware' ? 'btn-primary' : 'btn-ghost'}`}
              disabled={saving}
              onClick={() => updateBackendMode('hardware')}
            >
              Physical Hardware
            </button>
          </div>
          <button type="button" className="btn" onClick={() => onRefresh()} disabled={saving}>
            <RefreshCw size={15} /> Re-Probe
          </button>
        </div>
      </div>

      {errorMsg && (
        <div className="panel" style={{ borderColor: 'var(--accent-danger)', color: '#ff8090' }}>
          {errorMsg}
        </div>
      )}

      <div className="grid-2">
        {/* 1. WFB-ng 5.8 GHz RF Link */}
        <section className="panel">
          <div className="panel-header">
            <h3 className="panel-title">
              <Radio size={18} color="var(--accent-cyan)" /> 5.8 GHz WFB-ng Video &amp; Control Array
            </h3>
            <span className={`pill ${readiness.wfb_rf_audit.ready ? 'pill-ok' : 'pill-warn'}`}>
              {readiness.wfb_rf_audit.ready ? <CheckCircle2 size={13} /> : <AlertTriangle size={13} />}
              {readiness.wfb_rf_audit.ready
                ? readiness.wfb_rf_audit.mast_bridge?.heartbeat_fresh
                  ? 'MAST LINK LIVE'
                  : 'LINK READY'
                : 'NO MONITOR NIC'}
            </span>
          </div>
          <p style={{ fontSize: '0.8rem', color: 'var(--text-secondary)', marginTop: 0 }}>
            Transport: <span className="mono">{readiness.wfb_rf_audit.mode}</span> | Reed-Solomon FEC{' '}
            <span className="mono">
              k={readiness.wfb_rf_audit.fec_k}, n={readiness.wfb_rf_audit.fec_n}
            </span>{' '}
            (&lt; 5 ms block completion)
          </p>
          <div className="field">
            <label htmlFor="wfb-transport-mode">RF Ingestion Topology</label>
            <select
              id="wfb-transport-mode"
              data-testid="wfb-transport-select"
              value={settings.wfb_config.transport_mode ?? 'usb_wfb_direct'}
              onChange={(e) => updateWfbTransportMode(e.target.value as WfbTransportMode)}
            >
              <option value="usb_wfb_direct">
                Direct Host USB WFB-ng (Linux 802.11 Monitor Mode)
              </option>
              <option value="mast_bridge_udp">
                Ethernet / USB-C Ground-Mast Bridge (Cross-Platform UDP)
              </option>
            </select>
          </div>
          <div className="field">
            <label htmlFor="wfb-channel">UNII-3 5.8 GHz Channel (DFS-Free)</label>
            <select
              id="wfb-channel"
              value={settings.wfb_config.channel_5ghz}
              onChange={(e) => updateWfbChannel(Number(e.target.value))}
            >
              <option value={149}>Channel 149 (5745 MHz — Primary Default)</option>
              <option value={153}>Channel 153 (5765 MHz)</option>
              <option value={157}>Channel 157 (5785 MHz)</option>
              <option value={161}>Channel 161 (5805 MHz)</option>
              <option value={165}>Channel 165 (5825 MHz)</option>
            </select>
          </div>
          {(settings.wfb_config.transport_mode ?? 'usb_wfb_direct') === 'mast_bridge_udp' ? (
            <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr 1.4fr', gap: '0.5rem', marginBottom: '0.45rem' }}>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="mast-vid-port">Video UDP</label>
                <input
                  id="mast-vid-port"
                  type="number"
                  defaultValue={settings.wfb_config.mast_video_udp_port ?? 5600}
                  onBlur={(e) =>
                    updateMastPorts(
                      Number(e.target.value),
                      settings.wfb_config.mast_telemetry_udp_port ?? 5602,
                      settings.wfb_config.mast_control_endpoint ?? '192.168.144.1:5601'
                    )
                  }
                />
              </div>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="mast-telem-port">1PPS UDP</label>
                <input
                  id="mast-telem-port"
                  type="number"
                  defaultValue={settings.wfb_config.mast_telemetry_udp_port ?? 5602}
                  onBlur={(e) =>
                    updateMastPorts(
                      settings.wfb_config.mast_video_udp_port ?? 5600,
                      Number(e.target.value),
                      settings.wfb_config.mast_control_endpoint ?? '192.168.144.1:5601'
                    )
                  }
                />
              </div>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="mast-ctrl-ep">Mast Control</label>
                <input
                  id="mast-ctrl-ep"
                  type="text"
                  defaultValue={settings.wfb_config.mast_control_endpoint ?? '192.168.144.1:5601'}
                  onBlur={(e) =>
                    updateMastPorts(
                      settings.wfb_config.mast_video_udp_port ?? 5600,
                      settings.wfb_config.mast_telemetry_udp_port ?? 5602,
                      e.target.value
                    )
                  }
                />
              </div>
            </div>
          ) : null}
          <div style={{ fontSize: '0.77rem', color: 'var(--text-muted)' }}>
            {(settings.wfb_config.transport_mode ?? 'usb_wfb_direct') === 'mast_bridge_udp'
              ? readiness.wfb_rf_audit.mast_bridge?.heartbeat_fresh
                ? `Mast Node ${readiness.wfb_rf_audit.mast_bridge.mast_node_id} active (RSSI ${readiness.wfb_rf_audit.mast_bridge.rssi_dbm} dBm, ${readiness.wfb_rf_audit.mast_bridge.peer_poses_received} 1PPS poses)`
                : `Listening on UDP :${readiness.wfb_rf_audit.mast_bridge?.video_udp_port ?? 5600} (video) & :${readiness.wfb_rf_audit.mast_bridge?.telemetry_udp_port ?? 5602} (1PPS/status)`
              : `Detected Wireless Interfaces: ${
                  readiness.wfb_rf_audit.detected_wireless_nics.length === 0
                    ? 'None (using loopback/UDP transport in SITL)'
                    : readiness.wfb_rf_audit.detected_wireless_nics
                        .map((n) => `${n.interface} (${n.driver})`)
                        .join(', ')
                }`}
          </div>
        </section>

        {/* 2. Portable RTK Base Station */}
        <section className="panel">
          <div className="panel-header">
            <h3 className="panel-title">
              <Compass size={18} color="var(--accent-cyan)" /> Portable RTK Base (UM980 / ZED-F9P)
            </h3>
            <span className={`pill ${readiness.rtk_base_audit.ready ? 'pill-ok' : 'pill-warn'}`}>
              {readiness.rtk_base_audit.fix_status} ({readiness.rtk_base_audit.satellites_tracked} SVs)
            </span>
          </div>
          <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr 1fr', gap: '0.6rem' }}>
            <div className="field">
              <label htmlFor="rtk-lat">Pad Latitude (°N)</label>
              <input
                id="rtk-lat"
                type="number"
                step="0.000001"
                defaultValue={settings.rtk_base_config.fixed_lat_deg}
                onBlur={(e) =>
                  updateRtkDatum(
                    Number(e.target.value),
                    settings.rtk_base_config.fixed_lon_deg,
                    settings.rtk_base_config.fixed_alt_ellipsoid_m
                  )
                }
              />
            </div>
            <div className="field">
              <label htmlFor="rtk-lon">Pad Longitude (°E)</label>
              <input
                id="rtk-lon"
                type="number"
                step="0.000001"
                defaultValue={settings.rtk_base_config.fixed_lon_deg}
                onBlur={(e) =>
                  updateRtkDatum(
                    settings.rtk_base_config.fixed_lat_deg,
                    Number(e.target.value),
                    settings.rtk_base_config.fixed_alt_ellipsoid_m
                  )
                }
              />
            </div>
            <div className="field">
              <label htmlFor="rtk-alt">WGS-84 Ellipsoid (m)</label>
              <input
                id="rtk-alt"
                type="number"
                step="0.1"
                defaultValue={settings.rtk_base_config.fixed_alt_ellipsoid_m}
                onBlur={(e) =>
                  updateRtkDatum(
                    settings.rtk_base_config.fixed_lat_deg,
                    settings.rtk_base_config.fixed_lon_deg,
                    Number(e.target.value)
                  )
                }
              />
            </div>
          </div>
          <div style={{ fontSize: '0.78rem', color: 'var(--text-secondary)' }}>
            Survey Accuracy:{' '}
            <strong className="mono">
              {(readiness.rtk_base_audit.survey_accuracy_m * 100).toFixed(1)} cm
            </strong>{' '}
            (≤ 3.0 cm local ENU budget) | Port:{' '}
            <span className="mono">{readiness.rtk_base_audit.configured_port}</span>
          </div>
        </section>

        {/* 3. Direct 90/120 Hz Goggle Scanout */}
        <section className="panel">
          <div className="panel-header">
            <h3 className="panel-title">
              <Monitor size={18} color="var(--accent-cyan)" /> Low-Latency 90/120 Hz Goggle Scanout
            </h3>
            <span className="pill pill-cyan">
              {readiness.drm_goggle_audit.async_page_flip_supported
                ? 'DIRECT ASYNC FLIP'
                : 'IMMEDIATE SWAPCHAIN'}
            </span>
          </div>
          <p style={{ fontSize: '0.8rem', color: 'var(--text-secondary)', marginTop: 0 }}>
            Backend: <span className="mono">{readiness.drm_goggle_audit.presenter_backend ?? readiness.drm_goggle_audit.dri_card_path}</span> |
            Preferred Output:{' '}
            <span className="mono">{readiness.drm_goggle_audit.preferred_connector}</span>
          </p>
          <div style={{ display: 'flex', flexDirection: 'column', gap: '0.35rem', fontSize: '0.79rem' }}>
            {readiness.drm_goggle_audit.connectors.length === 0 ? (
              <span style={{ color: 'var(--text-muted)' }}>
                No external goggle outputs enumerated — Spectator immediate-mode Vulkan preview active.
              </span>
            ) : (
              readiness.drm_goggle_audit.connectors.map((c) => (
                <div
                  key={c.name}
                  style={{
                    display: 'flex',
                    justifyContent: 'space-between',
                    padding: '0.35rem 0.55rem',
                    background: 'var(--bg-input)',
                    borderRadius: '6px',
                  }}
                >
                  <span className="mono">{c.name}</span>
                  <span>
                    {c.busy_desktop
                      ? 'Protected (Active Desktop Monitor)'
                      : c.connected
                        ? `Goggle Connected (${c.max_refresh_hz.toFixed(0)} Hz)`
                        : 'Standby (Unplugged)'}
                  </span>
                </div>
              ))
            )}
          </div>
        </section>

        {/* 4. Pad Origin Ritual & USB HID Radios */}
        <section className="panel">
          <div className="panel-header">
            <h3 className="panel-title">
              <Cpu size={18} color="var(--accent-cyan)" /> Pad Origin Ritual &amp; Local USB Radios
            </h3>
            <span className="pill pill-ok">
              <CheckCircle2 size={13} /> {readiness.pad_ritual_audit.tag_family}
            </span>
          </div>
          <p style={{ fontSize: '0.8rem', color: 'var(--text-secondary)', marginTop: 0 }}>
            Vertical Calibration Board at{' '}
            <span className="mono">
              [{readiness.pad_ritual_audit.board_center_enu_m.join(', ')}] m ENU
            </span>{' '}
            ({readiness.pad_ritual_audit.survey_baseline_m.toFixed(2)} m ground survey baseline → &lt;{' '}
            {readiness.pad_ritual_audit.azimuth_lock_budget_deg}° True-North lock).
          </p>
          <div style={{ marginTop: '0.65rem', paddingTop: '0.65rem', borderTop: '1px solid var(--border-subtle)', fontSize: '0.8rem' }}>
            <div style={{ display: 'flex', alignItems: 'center', gap: '0.45rem', fontWeight: 600, marginBottom: '0.3rem' }}>
              <Gamepad2 size={15} color="var(--accent-cyan)" /> Attached USB HID ExpressLRS Handsets:
            </div>
            {readiness.usb_hid_radios.length === 0 ? (
              <span style={{ color: 'var(--text-muted)' }}>
                No USB HID joystick plugged into host (drones use 2.4 GHz OTA ELRS RF or SITL spline pilot).
              </span>
            ) : (
              readiness.usb_hid_radios.map((js) => (
                <div key={js.evdev_path} className="mono" style={{ fontSize: '0.77rem' }}>
                  {js.device_name} ({js.evdev_path}, {js.num_abs_axes} axes)
                </div>
              ))
            )}
          </div>
        </section>
      </div>

      <div style={{ display: 'flex', justifyContent: 'flex-end' }}>
        <button
          type="button"
          data-testid="next-to-fleet-btn"
          className="btn btn-primary"
          onClick={onNextStage}
        >
          Continue to Fleet &amp; Pilots <ArrowRight size={16} />
        </button>
      </div>
    </div>
  );
};
