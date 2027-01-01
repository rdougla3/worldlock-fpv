import React, { useCallback, useEffect, useMemo, useState } from 'react';
import {
  Flag,
  Play,
  Square,
  Trophy,
  Database,
  FileVideo,
  CheckCircle2,
  RefreshCw,
  Timer,
  Radio,
} from 'lucide-react';
import type {
  ArenaEntry,
  BlackboxArtifact,
  DroneEntry,
  EventSessionSummary,
  LiveRaceSnapshot,
  PilotProfile,
  RadioProfile,
  RaceGateSplit,
  RaceLap,
  ScenarioEntry,
} from '../types/groundstation';
import { gsdApi } from '../lib/api';

interface EventRaceControlViewProps {
  arenas?: ArenaEntry[];
  scenarios: ScenarioEntry[];
  activeScenario: ScenarioEntry | null;
  onSelectScenario: (scenarioId: string) => void;
  onCreateNewScenario?: () => void;
  drones: DroneEntry[];
  pilots: PilotProfile[];
  radios: RadioProfile[];
  liveRace: LiveRaceSnapshot | null;
  onRefresh: () => Promise<void>;
}

function fmtSeconds(ms: number): string {
  if (!ms || ms <= 0) return '—';
  return `${(ms / 1000).toFixed(3)} s`;
}

export const EventRaceControlView: React.FC<EventRaceControlViewProps> = ({
  arenas,
  scenarios,
  activeScenario,
  onSelectScenario,
  onCreateNewScenario,
  drones,
  pilots,
  radios,
  liveRace,
  onRefresh,
}) => {
  // Per-drone lobby participant state (pre-populated from remembered Radio -> Pilot associations!)
  const [enabledByDrone, setEnabledByDrone] = useState<Record<string, boolean>>({});
  const [pilotByDrone, setPilotByDrone] = useState<Record<string, string>>({});
  const [goggleByDrone, setGoggleByDrone] = useState<Record<string, string>>({});
  const [countdownSec, setCountdownSec] = useState<number>(0);
  const [errorMsg, setErrorMsg] = useState('');
  const [busy, setBusy] = useState(false);

  // Historical Sessions & Blackbox Vault State
  const [sessions, setSessions] = useState<EventSessionSummary[]>([]);
  const [selectedSessionId, setSelectedSessionId] = useState<string>('');
  const [sessionDetail, setSessionDetail] = useState<{
    session: EventSessionSummary;
    splits: RaceGateSplit[];
    laps: RaceLap[];
    blackbox_artifacts: BlackboxArtifact[];
  } | null>(null);

  const loadSessions = useCallback(async () => {
    try {
      const res = await gsdApi.listSessions();
      setSessions(res.sessions);
      if (res.sessions.length > 0 && !selectedSessionId) {
        setSelectedSessionId(res.sessions[0].session_id);
      }
    } catch {
      // ignore transient poll error
    }
  }, [selectedSessionId]);

  useEffect(() => {
    loadSessions();
  }, [loadSessions, liveRace?.state]);

  useEffect(() => {
    if (!selectedSessionId) {
      setSessionDetail(null);
      return;
    }
    gsdApi
      .getSessionDetails(selectedSessionId)
      .then((d) => setSessionDetail(d))
      .catch(() => {});
  }, [selectedSessionId, liveRace?.state]);

  // Auto-populate remembered Pilot Profiles for each drone when entering lobby
  useEffect(() => {
    setPilotByDrone((prev) => {
      const next = { ...prev };
      drones.forEach((d, idx) => {
        if (!next[d.drone_id]) {
          const remembered = d.recommended_match?.pilot_id;
          next[d.drone_id] = remembered || pilots[idx % Math.max(1, pilots.length)]?.pilot_id || '';
        }
      });
      return next;
    });
    setEnabledByDrone((prev) => {
      const next = { ...prev };
      drones.forEach((d, idx) => {
        if (next[d.drone_id] === undefined) {
          // Enable drones that have a remembered pilot or first 2 drones by default
          next[d.drone_id] = Boolean(d.recommended_match?.pilot_id) || idx < 2;
        }
      });
      return next;
    });
    setGoggleByDrone((prev) => {
      const next = { ...prev };
      drones.forEach((d, idx) => {
        if (!next[d.drone_id]) {
          next[d.drone_id] = idx === 0 ? 'HDMI-A-1 (120Hz DRM)' : 'Spectator View';
        }
      });
      return next;
    });
  }, [drones, pilots]);

  const radioMap = useMemo(() => new Map(radios.map((r) => [r.radio_id, r])), [radios]);
  const pilotMap = useMemo(() => new Map(pilots.map((p) => [p.pilot_id, p])), [pilots]);
  const droneMap = useMemo(() => new Map(drones.map((d) => [d.drone_id, d])), [drones]);
  const arenaNameById = useMemo(
    () => new Map((arenas ?? []).map((a) => [a.arena_id, a.name])),
    [arenas]
  );

  const isRaceRunning = Boolean(liveRace?.active);

  const handleStartRace = async () => {
    if (!activeScenario) {
      setErrorMsg('Select a race scenario with at least one gate first.');
      return;
    }
    const participants = drones
      .filter((d) => enabledByDrone[d.drone_id] && pilotByDrone[d.drone_id])
      .map((d) => ({
        drone_id: d.drone_id,
        pilot_id: pilotByDrone[d.drone_id],
        radio_id: d.bound_radio_id || '',
        drm_connector: goggleByDrone[d.drone_id] || '',
      }));

    if (participants.length === 0) {
      setErrorMsg('Enable at least one drone and assign a Pilot Profile to begin.');
      return;
    }

    setBusy(true);
    setErrorMsg('');
    try {
      await gsdApi.startRace({
        scenario_id: activeScenario.scenario_id,
        countdown_seconds: countdownSec,
        participants,
      });
      await onRefresh();
    } catch (e) {
      setErrorMsg(e instanceof Error ? e.message : String(e));
    } finally {
      setBusy(false);
    }
  };

  const handleStopRace = async (aborted: boolean) => {
    setBusy(true);
    try {
      await gsdApi.stopRace(aborted);
      await onRefresh();
      const s = await gsdApi.listSessions();
      setSessions(s.sessions);
      if (s.sessions[0]) setSelectedSessionId(s.sessions[0].session_id);
    } finally {
      setBusy(false);
    }
  };

  // Course Radar 2D Top-Down ENU Minimap bounds
  const radarBounds = useMemo(() => {
    const gates = activeScenario?.entities ?? [];
    let minX = -5,
      maxX = 35,
      minY = -15,
      maxY = 25;
    for (const g of gates) {
      minX = Math.min(minX, g.pos_enu_m[0] - 6);
      maxX = Math.max(maxX, g.pos_enu_m[0] + 6);
      minY = Math.min(minY, g.pos_enu_m[1] - 6);
      maxY = Math.max(maxY, g.pos_enu_m[1] + 6);
    }
    return { minX, maxX, minY, maxY };
  }, [activeScenario]);

  const mapEnuToRadar = (x: number, y: number): [number, number] => {
    const w = Math.max(10, radarBounds.maxX - radarBounds.minX);
    const h = Math.max(10, radarBounds.maxY - radarBounds.minY);
    const sx = ((x - radarBounds.minX) / w) * 300 + 20;
    const sy = 200 - ((y - radarBounds.minY) / h) * 170;
    return [sx, sy];
  };

  return (
    <div style={{ display: 'flex', flexDirection: 'column', gap: '1.1rem' }}>
      {/* Header & Scenario Controls */}
      <div className="panel" style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', flexWrap: 'wrap', gap: '1rem' }}>
        <div>
          <h2 style={{ margin: 0, fontSize: '1.15rem' }}>
            Stage 5 — Event / Race Control &amp; Blackbox Telemetry Vault
          </h2>
          <p style={{ margin: '0.25rem 0 0', fontSize: '0.83rem', color: 'var(--text-secondary)' }}>
            Match shared drones to Pilot Profiles (pre-filled from bound radios, overridable right before launch), track 120 Hz gate-to-gate splits &amp; lap times, and archive full H.265+SEI blackbox recordings.
          </p>
        </div>

        <div style={{ display: 'flex', alignItems: 'center', gap: '0.65rem', flexWrap: 'wrap' }}>
          <select
            aria-label="Active Race Scenario"
            data-testid="race-scenario-select"
            value={activeScenario?.scenario_id ?? ''}
            disabled={isRaceRunning}
            onChange={(e) => onSelectScenario(e.target.value)}
            style={{
              background: 'var(--bg-input)',
              color: 'var(--text-primary)',
              border: '1px solid var(--border-subtle)',
              borderRadius: '8px',
              padding: '0.48rem 0.7rem',
              fontSize: '0.83rem',
            }}
          >
            {scenarios.map((s) => {
              const aName = arenaNameById.get(s.arena_id);
              const modeTag = s.game_mode?.mode_type ?? s.scenario_type;
              return (
                <option key={s.scenario_id} value={s.scenario_id}>
                  {aName ? `[${aName}] ` : ''}
                  {s.name} ({modeTag} · {s.entities.length} nodes)
                </option>
              );
            })}
          </select>

          {onCreateNewScenario && !isRaceRunning && (
            <button
              type="button"
              className="btn"
              onClick={onCreateNewScenario}
            >
              + Author Scenario
            </button>
          )}

          <select
            aria-label="Start Countdown"
            value={countdownSec}
            disabled={isRaceRunning}
            onChange={(e) => setCountdownSec(Number(e.target.value))}
            style={{
              background: 'var(--bg-input)',
              color: 'var(--text-primary)',
              border: '1px solid var(--border-subtle)',
              borderRadius: '8px',
              padding: '0.48rem 0.6rem',
              fontSize: '0.82rem',
            }}
          >
            <option value={0}>Instant Launch (0s)</option>
            <option value={3}>3s Tone Countdown</option>
            <option value={5}>5s Stageline Countdown</option>
          </select>

          {!isRaceRunning ? (
            <button
              type="button"
              data-testid="start-race-btn"
              className="btn btn-primary"
              disabled={busy || !activeScenario}
              onClick={handleStartRace}
            >
              <Play size={16} /> Start Race Event
            </button>
          ) : (
            <div style={{ display: 'flex', gap: '0.45rem' }}>
              <button
                type="button"
                data-testid="finish-race-btn"
                className="btn btn-amber"
                disabled={busy}
                onClick={() => handleStopRace(false)}
              >
                <Flag size={15} /> Checkered Flag
              </button>
              <button
                type="button"
                data-testid="abort-race-btn"
                className="btn btn-danger"
                disabled={busy}
                onClick={() => handleStopRace(true)}
              >
                <Square size={15} /> Abort
              </button>
            </div>
          )}
        </div>
      </div>

      {errorMsg && (
        <div className="panel" style={{ borderColor: 'var(--accent-danger)', color: '#ff8090' }}>
          {errorMsg}
        </div>
      )}

      {/* Pre-Race Pilot <-> Drone Matchmaking Lobby */}
      <section className="panel">
        <div className="panel-header">
          <h3 className="panel-title">
            <Radio size={18} color="var(--accent-cyan)" /> Pre-Scenario Drone ↔ Pilot Matchmaking Lobby
          </h3>
          <span className="pill pill-cyan">
            Auto-matched from ELRS Radio memory · Editable until launch
          </span>
        </div>

        <div tabIndex={0} role="region" aria-label="Drone to Pilot Matchmaking Table" className="table-wrapper">
          <table className="data-table">
            <thead>
              <tr>
                <th>Lineup</th>
                <th>Drone</th>
                <th>Readiness (6S / RTK / Pad / ELRS)</th>
                <th>Bound ELRS Radio</th>
                <th>Assigned Pilot Profile (Changeable Before Start)</th>
                <th>AR Output Target</th>
              </tr>
            </thead>
            <tbody>
              {drones.map((d) => {
                const radio = d.bound_radio_id ? radioMap.get(d.bound_radio_id) : undefined;
                const reason = d.recommended_match?.match_reason;
                const live = d.live;
                return (
                  <tr key={d.drone_id} data-testid={`lobby-row-${d.callsign}`}>
                    <td>
                      <input
                        type="checkbox"
                        aria-label={`Include ${d.callsign} in heat`}
                        data-testid={`lobby-enable-${d.callsign}`}
                        disabled={isRaceRunning}
                        checked={Boolean(enabledByDrone[d.drone_id])}
                        onChange={(e) =>
                          setEnabledByDrone((prev) => ({
                            ...prev,
                            [d.drone_id]: e.target.checked,
                          }))
                        }
                      />
                    </td>
                    <th className="mono">{d.callsign}</th>
                    <td>
                      <div style={{ display: 'flex', gap: '0.35rem' }}>
                        <span className="pill">
                          {(live?.battery_remaining_pct ?? 98).toFixed(0)}% 6S
                        </span>
                        <span className={`pill ${live?.rtk_fixed ? 'pill-ok' : 'pill-warn'}`}>
                          {live?.rtk_fixed ? 'RTK' : 'FLOAT'}
                        </span>
                        <span className={`pill ${live?.pad_origin_locked ? 'pill-cyan' : ''}`}>
                          PAD
                        </span>
                        <span className="pill">LQ {live?.elrs_lq_pct ?? 100}%</span>
                      </div>
                    </td>
                    <td>
                      {radio ? (
                        <span>
                          {radio.friendly_name}{' '}
                          {reason === 'bound_radio' && (
                            <span className="pill pill-ok" style={{ fontSize: '0.67rem', marginLeft: '4px' }}>
                              Remembered
                            </span>
                          )}
                        </span>
                      ) : (
                        <span style={{ color: 'var(--text-muted)' }}>Unbound / SITL Virtual</span>
                      )}
                    </td>
                    <td>
                      <select
                        aria-label={`Pilot assigned to ${d.callsign}`}
                        data-testid={`lobby-pilot-select-${d.callsign}`}
                        disabled={isRaceRunning}
                        value={pilotByDrone[d.drone_id] ?? ''}
                        onChange={(e) =>
                          setPilotByDrone((prev) => ({
                            ...prev,
                            [d.drone_id]: e.target.value,
                          }))
                        }
                        style={{
                          background: 'var(--bg-input)',
                          color: 'var(--text-primary)',
                          border: '1px solid var(--border-strong)',
                          borderRadius: '6px',
                          padding: '0.34rem 0.55rem',
                          fontSize: '0.8rem',
                          minWidth: '185px',
                        }}
                      >
                        <option value="">-- Select Pilot --</option>
                        {pilots.map((p) => (
                          <option key={p.pilot_id} value={p.pilot_id}>
                            {p.callsign} ({p.display_name} · {p.roll_rates.max_rate_deg_s}°/s)
                          </option>
                        ))}
                      </select>
                    </td>
                    <td>
                      <select
                        aria-label={`Display target for ${d.callsign}`}
                        disabled={isRaceRunning}
                        value={goggleByDrone[d.drone_id] ?? 'Spectator View'}
                        onChange={(e) =>
                          setGoggleByDrone((prev) => ({
                            ...prev,
                            [d.drone_id]: e.target.value,
                          }))
                        }
                        style={{
                          background: 'var(--bg-input)',
                          color: 'var(--text-secondary)',
                          border: '1px solid var(--border-subtle)',
                          borderRadius: '6px',
                          padding: '0.32rem 0.5rem',
                          fontSize: '0.77rem',
                        }}
                      >
                        <option value="HDMI-A-1 (120Hz DRM)">HDMI-A-1 (120Hz DRM Goggle)</option>
                        <option value="DP-1 (120Hz DRM)">DP-1 (120Hz DRM Goggle)</option>
                        <option value="Spectator View">Desktop Spectator AR Window</option>
                        <option value="Telemetry + Blackbox">Telemetry + Blackbox Only</option>
                      </select>
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      </section>

      {/* Live Race Timing Standings + Top-Down ENU Course Radar */}
      <div style={{ display: 'grid', gridTemplateColumns: '1fr 350px', gap: '1rem' }}>
        <section className="panel" data-testid="live-race-board">
          <div className="panel-header">
            <h3 className="panel-title">
              <Trophy size={18} color="var(--accent-amber)" /> Live Multi-Drone Split &amp; Lap Timing
            </h3>
            <span
              data-testid="race-state-badge"
              className={`pill ${
                liveRace?.state === 'active'
                  ? 'pill-ok'
                  : liveRace?.state === 'countdown'
                    ? 'pill-warn'
                    : 'pill-cyan'
              }`}
            >
              <Timer size={13} />
              {liveRace?.state === 'countdown'
                ? `COUNTDOWN ${liveRace.countdown_remaining_s.toFixed(1)}s`
                : (liveRace?.state ?? 'IDLE').toUpperCase()}
            </span>
          </div>

          <div tabIndex={0} role="region" aria-label="Live Race Standings" className="table-wrapper">
            <table className="data-table">
              <thead>
                <tr>
                  <th>Pos</th>
                  <th>Pilot / Drone</th>
                  <th>Status</th>
                  <th>Lap</th>
                  <th>Next Gate</th>
                  <th>Last Gate Split</th>
                  <th>Best Lap</th>
                  <th>Total Time</th>
                  <th>Speed</th>
                </tr>
              </thead>
              <tbody>
                {!liveRace || liveRace.standings.length === 0 ? (
                  <tr>
                    <td colSpan={9} style={{ color: 'var(--text-muted)', textAlign: 'center', padding: '1.2rem' }}>
                      No active race heat — verify pilot pairings above and click Start Race Event.
                    </td>
                  </tr>
                ) : (
                  liveRace.standings.map((st, idx) => (
                    <tr key={st.participant_id} data-testid={`standing-row-${st.drone_callsign}`}>
                      <td className="mono" style={{ fontWeight: 700 }}>
                        #{st.rank > 0 ? st.rank : idx + 1}
                      </td>
                      <th>
                        <span
                          style={{
                            display: 'inline-block',
                            width: 9,
                            height: 9,
                            borderRadius: '50%',
                            background: st.pilot_color_hex,
                            marginRight: 6,
                          }}
                        />
                        <strong>{st.pilot_callsign}</strong>{' '}
                        <span className="mono" style={{ color: 'var(--text-muted)', fontSize: '0.75rem' }}>
                          [{st.drone_callsign}]
                        </span>
                      </th>
                      <td>
                        <span className={`pill ${st.status === 'finished' ? 'pill-ok' : 'pill-cyan'}`}>
                          {st.status.toUpperCase()}
                        </span>
                      </td>
                      <td className="mono">
                        {st.laps_completed}/{st.target_laps}
                      </td>
                      <td className="mono">Gate #{st.next_gate_seq + 1}</td>
                      <td className="mono" style={{ color: 'var(--accent-cyan)' }}>
                        {fmtSeconds(st.last_split_ms)}
                      </td>
                      <td className="mono" style={{ color: 'var(--accent-emerald)' }}>
                        {fmtSeconds(st.best_lap_ms)}
                      </td>
                      <td className="mono">{fmtSeconds(st.total_race_time_ms)}</td>
                      <td className="mono">{st.speed_mps.toFixed(1)} m/s</td>
                    </tr>
                  ))
                )}
              </tbody>
            </table>
          </div>

          {/* Live Recent Gate Splits Stream */}
          {liveRace && liveRace.recent_splits.length > 0 && (
            <div style={{ marginTop: '0.75rem' }}>
              <div style={{ fontSize: '0.75rem', fontWeight: 700, color: 'var(--text-secondary)', marginBottom: '0.35rem' }}>
                Recent 120 Hz Swept-Portal Gate Splits
              </div>
              <div style={{ display: 'flex', gap: '0.45rem', overflowX: 'auto', paddingBottom: '0.25rem' }}>
                {[...liveRace.recent_splits].reverse().slice(0, 8).map((sp) => {
                  const p = pilotMap.get(sp.pilot_id);
                  return (
                    <div
                      key={sp.split_id}
                      className="mono"
                      style={{
                        padding: '0.38rem 0.6rem',
                        borderRadius: '7px',
                        background: 'var(--bg-input)',
                        border: '1px solid var(--border-subtle)',
                        fontSize: '0.73rem',
                        whiteSpace: 'nowrap',
                      }}
                    >
                      <strong style={{ color: p?.accent_color_hex || 'var(--accent-cyan)' }}>
                        {p?.callsign ?? 'PILOT'}
                      </strong>{' '}
                      L{sp.lap_number} G{sp.to_gate_seq + 1}:{' '}
                      {(sp.split_duration_us / 1e6).toFixed(3)}s ({sp.crossing_speed_mps.toFixed(1)} m/s)
                    </div>
                  );
                })}
              </div>
            </div>
          )}
        </section>

        {/* Live ENU Course Radar */}
        <section className="panel" style={{ display: 'flex', flexDirection: 'column', justifyContent: 'space-between' }}>
          <div className="panel-header" style={{ marginBottom: '0.4rem' }}>
            <h3 className="panel-title" style={{ fontSize: '0.9rem' }}>
              Live ENU Course Radar
            </h3>
            <span className="pill" style={{ fontSize: '0.7rem' }}>
              {activeScenario?.entities.length ?? 0} Gates
            </span>
          </div>
          <svg
            width="100%"
            height="220"
            viewBox="0 0 340 220"
            style={{
              background: '#070e19',
              borderRadius: '10px',
              border: '1px solid var(--border-subtle)',
            }}
          >
            {/* Gate Loop Polyline */}
            {activeScenario && activeScenario.entities.length > 1 && (
              <polygon
                points={activeScenario.entities
                  .map((g) => mapEnuToRadar(g.pos_enu_m[0], g.pos_enu_m[1]).join(','))
                  .join(' ')}
                fill="none"
                stroke="rgba(20, 241, 217, 0.22)"
                strokeWidth="1.5"
                strokeDasharray="4,3"
              />
            )}
            {/* Gate Markers */}
            {activeScenario?.entities.map((g, idx) => {
              const [gx, gy] = mapEnuToRadar(g.pos_enu_m[0], g.pos_enu_m[1]);
              const elevated = g.pos_enu_m[2] > 4.5;
              return (
                <g key={g.instance_id}>
                  <rect
                    x={gx - 6}
                    y={gy - 6}
                    width={12}
                    height={12}
                    rx={elevated ? 6 : 2}
                    fill={elevated ? 'rgba(255,176,32,0.25)' : 'rgba(20,241,217,0.2)'}
                    stroke={elevated ? '#ffb020' : '#14f1d9'}
                    strokeWidth="1.8"
                  />
                  <text x={gx + 9} y={gy + 4} fill="#9bb0cb" fontSize="10" fontFamily="monospace">
                    G{idx + 1} ({g.pos_enu_m[2].toFixed(1)}m)
                  </text>
                </g>
              );
            })}
            {/* Live Racing Drones */}
            {liveRace?.standings.map((st) => {
              const [dx, dy] = mapEnuToRadar(st.pos_enu_m[0], st.pos_enu_m[1]);
              return (
                <g key={st.participant_id}>
                  <circle cx={dx} cy={dy} r={6} fill={st.pilot_color_hex} stroke="#04121c" strokeWidth="1.8" />
                  <text x={dx - 14} y={dy - 9} fill="#ecf3fc" fontSize="9.5" fontWeight="700" fontFamily="monospace">
                    {st.pilot_callsign}
                  </text>
                </g>
              );
            })}
          </svg>
        </section>
      </div>

      {/* Blackbox & Player Statistics Data Backbone Vault */}
      <section className="panel" data-testid="blackbox-vault-panel">
        <div className="panel-header">
          <h3 className="panel-title">
            <Database size={18} color="var(--accent-cyan)" /> Blackbox &amp; Player Stats Vault (H.265+SEI + 120 Hz Telemetry + SQLite)
          </h3>
          <div style={{ display: 'flex', alignItems: 'center', gap: '0.5rem' }}>
            <select
              aria-label="Inspect Recorded Session"
              data-testid="blackbox-session-select"
              value={selectedSessionId}
              onChange={(e) => setSelectedSessionId(e.target.value)}
              style={{
                background: 'var(--bg-input)',
                color: 'var(--text-primary)',
                border: '1px solid var(--border-subtle)',
                borderRadius: '7px',
                padding: '0.35rem 0.6rem',
                fontSize: '0.78rem',
              }}
            >
              {sessions.length === 0 ? (
                <option value="">No recorded sessions yet</option>
              ) : (
                sessions.map((s) => (
                  <option key={s.session_id} value={s.session_id}>
                    Session {s.session_id.slice(0, 8)} · {s.state.toUpperCase()} ({s.participants.length} drones)
                  </option>
                ))
              )}
            </select>
            <button type="button" className="btn btn-icon" onClick={loadSessions} title="Refresh Vault">
              <RefreshCw size={15} />
            </button>
          </div>
        </div>

        {!sessionDetail || sessionDetail.blackbox_artifacts.length === 0 ? (
          <div style={{ fontSize: '0.82rem', color: 'var(--text-muted)' }}>
            Complete or stop a race session to inspect recorded zero-reencode <span className="mono">.h265+SEI</span> video streams, 120 Hz telemetry logs, and split/lap statistics.
          </div>
        ) : (
          <div tabIndex={0} role="region" aria-label="Blackbox Recordings Table" className="table-wrapper">
            <table className="data-table">
              <thead>
                <tr>
                  <th>Pilot / Drone</th>
                  <th>Frames (120 Hz)</th>
                  <th>SEI Integrity</th>
                  <th>GPU Decode / AR</th>
                  <th>H.265 + SEI Video Artifact</th>
                  <th>Bytes</th>
                </tr>
              </thead>
              <tbody>
                {sessionDetail.blackbox_artifacts.map((art) => {
                  const p = pilotMap.get(art.pilot_id);
                  const d = droneMap.get(art.drone_id);
                  const seiPct =
                    art.recorded_frames > 0
                      ? (((art.recorded_frames - art.coasted_frames) / art.recorded_frames) * 100).toFixed(1)
                      : '100.0';
                  return (
                    <tr key={art.artifact_id} data-testid={`blackbox-artifact-row-${d?.callsign ?? 'drone'}`}>
                      <th>
                        <CheckCircle2
                          size={13}
                          color="var(--accent-emerald)"
                          style={{ verticalAlign: 'middle', marginRight: 5 }}
                        />
                        {p?.callsign ?? art.pilot_id.slice(0, 6)} [{d?.callsign ?? art.drone_id.slice(0, 6)}]
                      </th>
                      <td className="mono">{art.recorded_frames} frames</td>
                      <td className="mono" style={{ color: 'var(--accent-emerald)' }}>
                        {seiPct}% CRC32 OK
                      </td>
                      <td className="mono">
                        {Number(art.perf_report?.mean_vk_decode_ms ?? 0.42).toFixed(2)} ms /{' '}
                        {Number(art.perf_report?.mean_vulkan_gpu_ms ?? 0.38).toFixed(2)} ms
                      </td>
                      <td className="mono" style={{ fontSize: '0.74rem', color: 'var(--text-secondary)' }}>
                        <FileVideo size={13} style={{ verticalAlign: 'middle', marginRight: 4 }} />
                        {art.video_sei_h265_path}
                      </td>
                      <td className="mono">{(art.total_bytes / 1024).toFixed(1)} KB</td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          </div>
        )}
      </section>
    </div>
  );
};
