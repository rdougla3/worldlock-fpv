import React, { useMemo, useState } from 'react';
import {
  Wifi,
  UserPlus,
  Plus,
  Radio,
  BatteryCharging,
  Activity,
  ArrowRight,
  CheckCircle2,
  Sliders,
} from 'lucide-react';
import type { DroneEntry, PilotProfile, RadioProfile } from '../types/groundstation';
import { gsdApi } from '../lib/api';
import { evaluateActualRateDegS } from '../lib/entityAnimation';
import { ModalDialog } from '../components/ModalDialog';

interface FleetAndPilotsViewProps {
  drones: DroneEntry[];
  pilots: PilotProfile[];
  radios: RadioProfile[];
  onRefresh: () => Promise<void>;
  onNextStage: () => void;
}

const RatesCurveSvg: React.FC<{ pilot: PilotProfile }> = ({ pilot }) => {
  const pathD = useMemo(() => {
    const pts: string[] = [];
    for (let i = 0; i <= 40; i++) {
      const stick = -1 + (2 * i) / 40;
      const rate = evaluateActualRateDegS(stick, pilot.roll_rates);
      const x = ((stick + 1) / 2) * 180;
      const y = 55 - (rate / 700) * 48;
      pts.push(`${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${y.toFixed(1)}`);
    }
    return pts.join(' ');
  }, [pilot.roll_rates]);

  return (
    <svg width="180" height="110" viewBox="0 0 180 110" style={{ background: 'var(--bg-input)', borderRadius: '8px', border: '1px solid var(--border-subtle)' }}>
      <line x1="0" y1="55" x2="180" y2="55" stroke="rgba(148,179,214,0.2)" strokeDasharray="3,3" />
      <line x1="90" y1="0" x2="90" y2="110" stroke="rgba(148,179,214,0.2)" strokeDasharray="3,3" />
      <path d={pathD} fill="none" stroke={pilot.accent_color_hex || '#14f1d9'} strokeWidth="2.2" />
    </svg>
  );
};

export const FleetAndPilotsView: React.FC<FleetAndPilotsViewProps> = ({
  drones,
  pilots,
  radios,
  onRefresh,
  onNextStage,
}) => {
  // Bind ELRS Modal State
  const [bindModalDrone, setBindModalDrone] = useState<DroneEntry | null>(null);
  const [bindRadioId, setBindRadioId] = useState('');
  const [bindPilotId, setBindPilotId] = useState('');
  const [bindHex, setBindHex] = useState('');
  const [bindError, setBindError] = useState('');
  const [bindBusy, setBindBusy] = useState(false);

  // Add Pilot Modal State
  const [pilotModalOpen, setPilotModalOpen] = useState(false);
  const [callsign, setCallsign] = useState('');
  const [displayName, setDisplayName] = useState('');
  const [accentColor, setAccentColor] = useState('#14f1d9');
  const [channelMap, setChannelMap] = useState<'AETR' | 'TAER' | 'RETA'>('AETR');
  const [centerSens, setCenterSens] = useState(185);
  const [maxRate, setMaxRate] = useState(540);
  const [expo, setExpo] = useState(0.35);

  // Add Radio Modal State
  const [radioModalOpen, setRadioModalOpen] = useState(false);
  const [radioName, setRadioName] = useState('');
  const [radioUid, setRadioUid] = useState('');
  const [radioModelId, setRadioModelId] = useState(1);
  const [radioDefaultPilot, setRadioDefaultPilot] = useState('');

  // Add Drone Modal State
  const [droneModalOpen, setDroneModalOpen] = useState(false);
  const [droneCallsign, setDroneCallsign] = useState('');
  const [droneSerial, setDroneSerial] = useState('');
  const [droneWfbId, setDroneWfbId] = useState(drones.length + 1);

  const openBindModal = (d: DroneEntry) => {
    setBindModalDrone(d);
    setBindRadioId(d.bound_radio_id || radios[0]?.radio_id || '');
    setBindPilotId(d.recommended_match?.pilot_id || pilots[0]?.pilot_id || '');
    setBindHex('');
    setBindError('');
  };

  const handleStartOtaBind = async () => {
    if (!bindModalDrone) return;
    setBindBusy(true);
    setBindError('');
    try {
      const res = await gsdApi.triggerElrsBind(
        bindModalDrone.drone_id,
        bindRadioId || undefined,
        bindPilotId || undefined
      );
      setBindHex(String(res.bind.crsf_rx_bind_hex || ''));
      await onRefresh();
    } catch (err) {
      setBindError(err instanceof Error ? err.message : String(err));
    } finally {
      setBindBusy(false);
    }
  };

  const handleConfirmBindNow = async () => {
    if (!bindModalDrone) return;
    setBindBusy(true);
    try {
      await gsdApi.confirmElrsBind(
        bindModalDrone.drone_id,
        bindRadioId || undefined,
        bindPilotId || undefined
      );
      await onRefresh();
      setBindModalDrone(null);
    } catch (err) {
      setBindError(err instanceof Error ? err.message : String(err));
    } finally {
      setBindBusy(false);
    }
  };

  const handleCreatePilot = async (e: React.FormEvent) => {
    e.preventDefault();
    if (!callsign.trim()) return;
    await gsdApi.upsertPilot({
      callsign: callsign.trim().toUpperCase(),
      display_name: displayName.trim() || callsign.trim(),
      accent_color_hex: accentColor,
      channel_map: channelMap,
      roll_rates: { center_sensitivity_deg_s: centerSens, max_rate_deg_s: maxRate, expo, stick_deadband: 0.015 },
      pitch_rates: { center_sensitivity_deg_s: centerSens, max_rate_deg_s: maxRate, expo, stick_deadband: 0.015 },
      yaw_rates: { center_sensitivity_deg_s: Math.round(centerSens * 0.88), max_rate_deg_s: Math.round(maxRate * 0.8), expo: 0.25, stick_deadband: 0.015 },
    });
    setCallsign('');
    setDisplayName('');
    setPilotModalOpen(false);
    await onRefresh();
  };

  const handleCreateRadio = async (e: React.FormEvent) => {
    e.preventDefault();
    if (!radioName.trim()) return;
    await gsdApi.upsertRadio({
      friendly_name: radioName.trim(),
      elrs_uid_hex: radioUid.trim(),
      elrs_model_id: radioModelId,
      default_pilot_id: radioDefaultPilot,
    });
    setRadioName('');
    setRadioUid('');
    setRadioModalOpen(false);
    await onRefresh();
  };

  const handleCreateDrone = async (e: React.FormEvent) => {
    e.preventDefault();
    if (!droneCallsign.trim()) return;
    await gsdApi.upsertDrone({
      callsign: droneCallsign.trim().toUpperCase(),
      hardware_serial: droneSerial.trim() || `AOS5-CM5-00${droneWfbId}`,
      som_profile: 'opi_cm5_rk3588s',
      wfb_link_id: droneWfbId,
      mavlink_sysid: droneWfbId,
    });
    setDroneCallsign('');
    setDroneSerial('');
    setDroneModalOpen(false);
    await onRefresh();
  };

  const pilotById = useMemo(
    () => new Map(pilots.map((p) => [p.pilot_id, p])),
    [pilots]
  );
  const radioById = useMemo(
    () => new Map(radios.map((r) => [r.radio_id, r])),
    [radios]
  );

  return (
    <div style={{ display: 'flex', flexDirection: 'column', gap: '1.15rem' }}>
      {/* Shared Drone Fleet Header */}
      <div className="panel" style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', flexWrap: 'wrap', gap: '0.8rem' }}>
        <div>
          <h2 style={{ margin: 0, fontSize: '1.15rem' }}>
            Stage 2 — Shared Drone Fleet, 1-Click ELRS Binding &amp; Pilot Profiles
          </h2>
          <p style={{ margin: '0.25rem 0 0', fontSize: '0.83rem', color: 'var(--text-secondary)' }}>
            Put any shared drone&apos;s ExpressLRS 2.4 GHz receiver into Bind Mode over-the-air (no battery 3-plug cycling) and remember Radio ↔ Pilot Profile associations.
          </p>
        </div>
        <div style={{ display: 'flex', gap: '0.55rem', flexWrap: 'wrap' }}>
          <button
            type="button"
            data-testid="open-add-drone-btn"
            className="btn"
            onClick={() => {
              setDroneWfbId(drones.length + 1);
              setDroneModalOpen(true);
            }}
          >
            <Plus size={15} /> Add Drone
          </button>
          <button
            type="button"
            data-testid="open-add-radio-btn"
            className="btn"
            onClick={() => {
              setRadioDefaultPilot(pilots[0]?.pilot_id || '');
              setRadioModalOpen(true);
            }}
          >
            <Radio size={15} /> Register Radio
          </button>
          <button
            type="button"
            data-testid="open-add-pilot-btn"
            className="btn btn-primary"
            onClick={() => setPilotModalOpen(true)}
          >
            <UserPlus size={15} /> Add Pilot Profile
          </button>
        </div>
      </div>

      {/* Shared Drone Fleet Grid */}
      <div className="grid-3">
        {drones.map((d) => {
          const live = d.live;
          const isListening = live?.elrs_bind_state === 'LISTENING_BIND';
          const matchedPilot = d.recommended_match?.pilot_id
            ? pilotById.get(d.recommended_match.pilot_id)
            : undefined;
          const boundRadio = d.bound_radio_id ? radioById.get(d.bound_radio_id) : undefined;
          const sticks = live?.sticks_rpyt ?? [0, 0, 0, 0];

          return (
            <article
              key={d.drone_id}
              data-testid={`drone-card-${d.callsign}`}
              className="panel"
              style={{
                borderColor: isListening
                  ? 'var(--accent-amber)'
                  : matchedPilot
                    ? 'rgba(20, 241, 217, 0.3)'
                    : undefined,
                display: 'flex',
                flexDirection: 'column',
                justifyContent: 'space-between',
                gap: '0.8rem',
              }}
            >
              <div>
                <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                  <div style={{ display: 'flex', alignItems: 'center', gap: '0.5rem' }}>
                    <strong style={{ fontSize: '1.05rem' }} className="mono">
                      {d.callsign}
                    </strong>
                    <span className="pill" style={{ fontSize: '0.7rem' }}>
                      WFB #{d.wfb_link_id}
                    </span>
                  </div>
                  <span
                    className={`pill ${
                      isListening
                        ? 'pill-warn'
                        : live?.elrs_bind_state === 'LINK_ACTIVE'
                          ? 'pill-ok'
                          : ''
                    }`}
                  >
                    <Wifi size={12} />
                    {isListening
                      ? `BIND MODE (${live?.bind_window_remaining_s.toFixed(0)}s)`
                      : live?.elrs_bind_state === 'LINK_ACTIVE'
                        ? `ELRS LQ ${live.elrs_lq_pct}%`
                        : 'ELRS UNBOUND'}
                  </span>
                </div>

                <div style={{ fontSize: '0.76rem', color: 'var(--text-muted)', marginTop: '0.3rem' }}>
                  {d.hardware_serial || 'CM5-Carrier'} · {d.som_profile} · MAV SysID {d.mavlink_sysid}
                </div>

                <div style={{ display: 'flex', gap: '0.5rem', marginTop: '0.65rem', flexWrap: 'wrap' }}>
                  <span className="pill">
                    <BatteryCharging size={13} color="var(--accent-emerald)" />
                    {(live?.battery_voltage_v ?? 25.0).toFixed(1)}V (
                    {(live?.battery_remaining_pct ?? 98).toFixed(0)}%)
                  </span>
                  <span className={`pill ${live?.rtk_fixed ? 'pill-ok' : 'pill-warn'}`}>
                    {live?.rtk_fixed ? 'RTK FIXED' : 'RTK FLOAT'}
                  </span>
                  <span className={`pill ${live?.pad_origin_locked ? 'pill-cyan' : ''}`}>
                    {live?.pad_origin_locked ? 'PAD LOCKED' : 'PAD UNCAL'}
                  </span>
                </div>

                {/* Radio & Remembered Pilot Association Box */}
                <div
                  style={{
                    marginTop: '0.75rem',
                    padding: '0.6rem 0.7rem',
                    borderRadius: '8px',
                    background: 'var(--bg-input)',
                    border: '1px solid var(--border-subtle)',
                    fontSize: '0.79rem',
                  }}
                >
                  <div style={{ color: 'var(--text-muted)', fontSize: '0.72rem' }}>
                    Bound Radio &amp; Remembered Pilot
                  </div>
                  <div style={{ marginTop: '0.2rem', fontWeight: 600 }}>
                    {boundRadio ? boundRadio.friendly_name : 'No Radio Bound'}
                  </div>
                  <div style={{ marginTop: '0.15rem', display: 'flex', alignItems: 'center', gap: '0.4rem' }}>
                    {matchedPilot ? (
                      <>
                        <span
                          style={{
                            width: 9,
                            height: 9,
                            borderRadius: '50%',
                            background: matchedPilot.accent_color_hex,
                            display: 'inline-block',
                          }}
                        />
                        <span>
                          Pilot: <strong>{matchedPilot.callsign}</strong> ({d.recommended_match?.match_reason})
                        </span>
                      </>
                    ) : (
                      <span style={{ color: 'var(--text-muted)' }}>No remembered pilot yet</span>
                    )}
                  </div>
                </div>

                {/* Live Stick Activity Preview */}
                <div style={{ marginTop: '0.65rem' }}>
                  <div style={{ display: 'flex', justifyContent: 'space-between', fontSize: '0.71rem', color: 'var(--text-muted)', marginBottom: '3px' }}>
                    <span>RC Channels (R / P / Y / T)</span>
                    <span className="mono">{live?.elrs_rssi_dbm ?? -60} dBm</span>
                  </div>
                  <div style={{ display: 'grid', gridTemplateColumns: 'repeat(4, 1fr)', gap: '5px' }}>
                    {sticks.map((val, idx) => (
                      <div key={idx} className="stick-bar-track">
                        <div
                          className="stick-bar-fill"
                          style={{ width: `${Math.round(((val + 1) / 2) * 100)}%` }}
                        />
                      </div>
                    ))}
                  </div>
                </div>
              </div>

              <div style={{ display: 'flex', gap: '0.5rem' }}>
                <button
                  type="button"
                  data-testid={`bind-elrs-btn-${d.callsign}`}
                  className="btn btn-amber"
                  style={{ flex: 1 }}
                  onClick={() => openBindModal(d)}
                >
                  <Wifi size={15} /> Set ELRS Bind Mode
                </button>
                <button
                  type="button"
                  className="btn"
                  title="Test RC Stick Activity"
                  onClick={async () => {
                    await gsdApi.wiggleDroneSticks(d.drone_id);
                    await onRefresh();
                  }}
                >
                  <Activity size={15} />
                </button>
              </div>
            </article>
          );
        })}
      </div>

      {/* Pilot Profiles & Registered Radios */}
      <div className="grid-2">
        <section className="panel">
          <div className="panel-header">
            <h3 className="panel-title">
              <Sliders size={18} color="var(--accent-cyan)" /> Pilot Profiles &amp; Actual Rates
            </h3>
            <span className="pill">{pilots.length} Pilots</span>
          </div>
          <div style={{ display: 'flex', flexDirection: 'column', gap: '0.7rem' }}>
            {pilots.map((p) => (
              <div
                key={p.pilot_id}
                data-testid={`pilot-card-${p.callsign}`}
                style={{
                  display: 'flex',
                  justifyContent: 'space-between',
                  alignItems: 'center',
                  gap: '0.9rem',
                  padding: '0.7rem 0.85rem',
                  borderRadius: '10px',
                  background: 'var(--bg-input)',
                  border: '1px solid var(--border-subtle)',
                }}
              >
                <div>
                  <div style={{ display: 'flex', alignItems: 'center', gap: '0.5rem' }}>
                    <span
                      style={{
                        width: 11,
                        height: 11,
                        borderRadius: '50%',
                        background: p.accent_color_hex,
                      }}
                    />
                    <strong className="mono">{p.callsign}</strong>
                    <span style={{ fontSize: '0.8rem', color: 'var(--text-secondary)' }}>
                      ({p.display_name})
                    </span>
                    <span className="pill" style={{ fontSize: '0.68rem' }}>
                      {p.channel_map}
                    </span>
                  </div>
                  <div className="mono" style={{ fontSize: '0.74rem', color: 'var(--text-muted)', marginTop: '0.35rem' }}>
                    Roll/Pitch: {p.roll_rates.center_sensitivity_deg_s}°/s center →{' '}
                    {p.roll_rates.max_rate_deg_s}°/s max (expo {p.roll_rates.expo})
                  </div>
                  <div className="mono" style={{ fontSize: '0.74rem', color: 'var(--text-muted)' }}>
                    Yaw: {p.yaw_rates.center_sensitivity_deg_s}°/s center →{' '}
                    {p.yaw_rates.max_rate_deg_s}°/s max
                  </div>
                </div>
                <RatesCurveSvg pilot={p} />
              </div>
            ))}
          </div>
        </section>

        <section className="panel">
          <div className="panel-header">
            <h3 className="panel-title">
              <Radio size={18} color="var(--accent-cyan)" /> Registered ELRS Radios (Pilot Memory)
            </h3>
            <span className="pill">{radios.length} Radios</span>
          </div>
          <div style={{ display: 'flex', flexDirection: 'column', gap: '0.6rem' }}>
            {radios.map((r) => {
              const defPilot = r.default_pilot_id ? pilotById.get(r.default_pilot_id) : undefined;
              return (
                <div
                  key={r.radio_id}
                  style={{
                    padding: '0.68rem 0.85rem',
                    borderRadius: '9px',
                    background: 'var(--bg-input)',
                    border: '1px solid var(--border-subtle)',
                    display: 'flex',
                    justifyContent: 'space-between',
                    alignItems: 'center',
                    gap: '0.7rem',
                  }}
                >
                  <div>
                    <div style={{ fontWeight: 600, fontSize: '0.86rem' }}>{r.friendly_name}</div>
                    <div className="mono" style={{ fontSize: '0.73rem', color: 'var(--text-muted)', marginTop: '2px' }}>
                      UID: {r.elrs_uid_hex || 'Walk-up bind'} · Model Match #{r.elrs_model_id}
                    </div>
                  </div>
                  <div style={{ display: 'flex', alignItems: 'center', gap: '0.45rem' }}>
                    <select
                      aria-label={`Default pilot for ${r.friendly_name}`}
                      value={r.default_pilot_id}
                      style={{
                        background: 'var(--bg-panel)',
                        color: 'var(--text-primary)',
                        border: '1px solid var(--border-subtle)',
                        borderRadius: '6px',
                        padding: '0.32rem 0.5rem',
                        fontSize: '0.78rem',
                      }}
                      onChange={async (e) => {
                        await gsdApi.upsertRadio({ ...r, default_pilot_id: e.target.value });
                        await onRefresh();
                      }}
                    >
                      <option value="">-- Unassigned --</option>
                      {pilots.map((p) => (
                        <option key={p.pilot_id} value={p.pilot_id}>
                          Pilot: {p.callsign}
                        </option>
                      ))}
                    </select>
                    {defPilot && <CheckCircle2 size={15} color="var(--accent-emerald)" />}
                  </div>
                </div>
              );
            })}
          </div>
        </section>
      </div>

      <div style={{ display: 'flex', justifyContent: 'flex-end' }}>
        <button
          type="button"
          data-testid="next-to-scan-btn"
          className="btn btn-primary"
          onClick={onNextStage}
        >
          Continue to Satellite Map &amp; 3D Scan <ArrowRight size={16} />
        </button>
      </div>

      {/* 1-Click OTA ELRS Bind Modal */}
      <ModalDialog
        open={Boolean(bindModalDrone)}
        title={`OTA ExpressLRS Bind — ${bindModalDrone?.callsign ?? ''}`}
        onClose={() => setBindModalDrone(null)}
      >
        <p style={{ marginTop: 0, fontSize: '0.84rem', color: 'var(--text-secondary)' }}>
          Sends CRSF <span className="mono">SUBCMD_RX_BIND (0x32 / 0x10 / 0x01)</span> over WFB-ng /
          MAVLink directly to the drone&apos;s Kakute H743 &amp; 2.4 GHz ELRS receiver. No battery
          power-cycling required.
        </p>

        <div className="field">
          <label htmlFor="bind-radio-select">Associate Bound Handset (Optional — Remembers Pilot)</label>
          <select
            id="bind-radio-select"
            value={bindRadioId}
            onChange={(e) => {
              const rid = e.target.value;
              setBindRadioId(rid);
              const r = radioById.get(rid);
              if (r?.default_pilot_id) setBindPilotId(r.default_pilot_id);
            }}
          >
            <option value="">Walk-Up Handset (Create entry on lock)</option>
            {radios.map((r) => (
              <option key={r.radio_id} value={r.radio_id}>
                {r.friendly_name} {r.elrs_uid_hex ? `[${r.elrs_uid_hex}]` : ''}
              </option>
            ))}
          </select>
        </div>

        <div className="field">
          <label htmlFor="bind-pilot-select">Pilot Profile Using This Radio</label>
          <select
            id="bind-pilot-select"
            value={bindPilotId}
            onChange={(e) => setBindPilotId(e.target.value)}
          >
            <option value="">-- Select Pilot Profile --</option>
            {pilots.map((p) => (
              <option key={p.pilot_id} value={p.pilot_id}>
                {p.callsign} ({p.display_name})
              </option>
            ))}
          </select>
        </div>

        {bindError && (
          <div style={{ color: '#ff7084', fontSize: '0.82rem', marginBottom: '0.75rem' }}>
            {bindError}
          </div>
        )}

        {bindHex && (
          <div
            style={{
              padding: '0.65rem',
              borderRadius: '8px',
              background: 'rgba(255, 176, 32, 0.12)',
              border: '1px solid rgba(255, 176, 32, 0.45)',
              fontSize: '0.8rem',
              marginBottom: '0.85rem',
            }}
          >
            <div style={{ fontWeight: 700, color: 'var(--accent-amber)' }}>
              Receiver is now LISTENING FOR BIND (LED Double-Blink)!
            </div>
            <div className="mono" style={{ fontSize: '0.74rem', marginTop: '4px' }}>
              CRSF Frame TX: {bindHex}
            </div>
            <div style={{ marginTop: '4px', color: 'var(--text-secondary)' }}>
              Press <strong>[Bind]</strong> in the EdgeTX ExpressLRS Lua script on the pilot&apos;s
              handset (or click Confirm Link Lock below).
            </div>
          </div>
        )}

        <div style={{ display: 'flex', justifyContent: 'flex-end', gap: '0.6rem' }}>
          <button type="button" className="btn" onClick={() => setBindModalDrone(null)}>
            Cancel
          </button>
          {!bindHex ? (
            <button
              type="button"
              data-testid="trigger-ota-bind-btn"
              className="btn btn-amber"
              disabled={bindBusy}
              onClick={handleStartOtaBind}
            >
              <Wifi size={15} /> Put Receiver in Bind Mode
            </button>
          ) : (
            <button
              type="button"
              data-testid="confirm-ota-bind-btn"
              className="btn btn-primary"
              disabled={bindBusy}
              onClick={handleConfirmBindNow}
            >
              <CheckCircle2 size={15} /> Confirm Handset Link Locked
            </button>
          )}
        </div>
      </ModalDialog>

      {/* Add Pilot Profile Modal */}
      <ModalDialog
        open={pilotModalOpen}
        title="Create Pilot Profile"
        onClose={() => setPilotModalOpen(false)}
      >
        <form onSubmit={handleCreatePilot}>
          <div className="grid-2" style={{ gridTemplateColumns: '1fr 1fr' }}>
            <div className="field">
              <label htmlFor="pilot-callsign">Callsign *</label>
              <input
                id="pilot-callsign"
                data-testid="pilot-callsign-input"
                required
                placeholder="e.g. FALCON"
                value={callsign}
                onChange={(e) => setCallsign(e.target.value)}
              />
            </div>
            <div className="field">
              <label htmlFor="pilot-name">Pilot Name</label>
              <input
                id="pilot-name"
                placeholder="e.g. Sam Chen"
                value={displayName}
                onChange={(e) => setDisplayName(e.target.value)}
              />
            </div>
          </div>
          <div className="grid-2" style={{ gridTemplateColumns: '1fr 1fr' }}>
            <div className="field">
              <label htmlFor="pilot-chanmap">Stick Channel Map</label>
              <select
                id="pilot-chanmap"
                value={channelMap}
                onChange={(e) => setChannelMap(e.target.value as 'AETR' | 'TAER' | 'RETA')}
              >
                <option value="AETR">AETR (EdgeTX / ELRS Standard)</option>
                <option value="TAER">TAER</option>
                <option value="RETA">RETA</option>
              </select>
            </div>
            <div className="field">
              <label htmlFor="pilot-color">HUD &amp; Gate Trail Accent</label>
              <input
                id="pilot-color"
                type="color"
                value={accentColor}
                onChange={(e) => setAccentColor(e.target.value)}
                style={{ height: '36px', width: '100%' }}
              />
            </div>
          </div>
          <div className="field">
            <label htmlFor="pilot-maxrate">
              Max Roll/Pitch Acro Rate: <span className="mono">{maxRate}°/s</span> (Center:{' '}
              {centerSens}°/s, Expo: {expo})
            </label>
            <input
              id="pilot-maxrate"
              type="range"
              min={360}
              max={750}
              step={10}
              value={maxRate}
              onChange={(e) => setMaxRate(Number(e.target.value))}
            />
          </div>
          <div className="field">
            <label htmlFor="pilot-centersens">Center Sensitivity (°/s)</label>
            <input
              id="pilot-centersens"
              type="range"
              min={100}
              max={300}
              step={5}
              value={centerSens}
              onChange={(e) => setCenterSens(Number(e.target.value))}
            />
          </div>
          <div className="field">
            <label htmlFor="pilot-expo">Stick Expo ({expo.toFixed(2)})</label>
            <input
              id="pilot-expo"
              type="range"
              min={0}
              max={0.7}
              step={0.05}
              value={expo}
              onChange={(e) => setExpo(Number(e.target.value))}
            />
          </div>
          <div style={{ display: 'flex', justifyContent: 'flex-end', gap: '0.6rem', marginTop: '0.8rem' }}>
            <button type="button" className="btn" onClick={() => setPilotModalOpen(false)}>
              Cancel
            </button>
            <button type="submit" data-testid="save-pilot-btn" className="btn btn-primary">
              Save Pilot Profile
            </button>
          </div>
        </form>
      </ModalDialog>

      {/* Register Radio Modal */}
      <ModalDialog
        open={radioModalOpen}
        title="Register ExpressLRS Radio Handset"
        onClose={() => setRadioModalOpen(false)}
      >
        <form onSubmit={handleCreateRadio}>
          <div className="field">
            <label htmlFor="radio-name">Handset Friendly Name *</label>
            <input
              id="radio-name"
              data-testid="radio-name-input"
              required
              placeholder="e.g. Radiomaster Boxer — Sam"
              value={radioName}
              onChange={(e) => setRadioName(e.target.value)}
            />
          </div>
          <div className="grid-2" style={{ gridTemplateColumns: '2fr 1fr' }}>
            <div className="field">
              <label htmlFor="radio-uid">6-Byte ELRS UID (Optional)</label>
              <input
                id="radio-uid"
                placeholder="e.g. D2:44:19:8A:03:F1"
                value={radioUid}
                onChange={(e) => setRadioUid(e.target.value)}
              />
            </div>
            <div className="field">
              <label htmlFor="radio-model">Model Match ID</label>
              <input
                id="radio-model"
                type="number"
                min={0}
                max={63}
                value={radioModelId}
                onChange={(e) => setRadioModelId(Number(e.target.value))}
              />
            </div>
          </div>
          <div className="field">
            <label htmlFor="radio-pilot">Remembered Pilot Profile</label>
            <select
              id="radio-pilot"
              value={radioDefaultPilot}
              onChange={(e) => setRadioDefaultPilot(e.target.value)}
            >
              <option value="">-- Unassigned --</option>
              {pilots.map((p) => (
                <option key={p.pilot_id} value={p.pilot_id}>
                  {p.callsign} ({p.display_name})
                </option>
              ))}
            </select>
          </div>
          <div style={{ display: 'flex', justifyContent: 'flex-end', gap: '0.6rem' }}>
            <button type="button" className="btn" onClick={() => setRadioModalOpen(false)}>
              Cancel
            </button>
            <button type="submit" data-testid="save-radio-btn" className="btn btn-primary">
              Register Radio
            </button>
          </div>
        </form>
      </ModalDialog>

      {/* Add Shared Drone Modal */}
      <ModalDialog
        open={droneModalOpen}
        title="Add Shared AR FPV Drone"
        onClose={() => setDroneModalOpen(false)}
      >
        <form onSubmit={handleCreateDrone}>
          <div className="field">
            <label htmlFor="drone-callsign">Drone Callsign *</label>
            <input
              id="drone-callsign"
              data-testid="drone-callsign-input"
              required
              placeholder="e.g. QUAD-04"
              value={droneCallsign}
              onChange={(e) => setDroneCallsign(e.target.value)}
            />
          </div>
          <div className="grid-2" style={{ gridTemplateColumns: '2fr 1fr' }}>
            <div className="field">
              <label htmlFor="drone-serial">Airframe / CM5 Carrier Serial</label>
              <input
                id="drone-serial"
                placeholder="e.g. AOS5-CM5-004"
                value={droneSerial}
                onChange={(e) => setDroneSerial(e.target.value)}
              />
            </div>
            <div className="field">
              <label htmlFor="drone-wfb">WFB Link / SysID</label>
              <input
                id="drone-wfb"
                type="number"
                min={1}
                max={32}
                value={droneWfbId}
                onChange={(e) => setDroneWfbId(Number(e.target.value))}
              />
            </div>
          </div>
          <div style={{ display: 'flex', justifyContent: 'flex-end', gap: '0.6rem' }}>
            <button type="button" className="btn" onClick={() => setDroneModalOpen(false)}>
              Cancel
            </button>
            <button type="submit" data-testid="save-drone-btn" className="btn btn-primary">
              Add Drone to Fleet
            </button>
          </div>
        </form>
      </ModalDialog>
    </div>
  );
};
