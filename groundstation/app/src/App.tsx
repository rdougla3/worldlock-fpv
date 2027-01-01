import React, { useCallback, useEffect, useMemo, useState } from 'react';
import {
  Crosshair,
  ShieldAlert,
  Settings,
  Radio,
  Map as MapIcon,
  Box,
  Flag,
} from 'lucide-react';
import type {
  ArenaEntry,
  DroneEntry,
  EntityDefinition,
  LiveDroneState,
  LiveRaceSnapshot,
  PilotProfile,
  RadioProfile,
  ScanJobStatus,
  ScenarioEntry,
  StationReadiness,
  StationSettings,
  WorkflowStageId,
} from './types/groundstation';
import { GSD_WS_URL, gsdApi } from './lib/api';
import { pickMostRecentScannedArena } from './lib/wlm1MeshLoader';
import { StationSetupView } from './views/StationSetupView';
import { FleetAndPilotsView } from './views/FleetAndPilotsView';
import { ArenaScanView } from './views/ArenaScanView';
import { WorldEditor3DView } from './views/WorldEditor3DView';
import { EventRaceControlView } from './views/EventRaceControlView';

const STAGES: Array<{
  id: WorkflowStageId;
  num: number;
  title: string;
  sub: string;
  icon: React.ReactNode;
}> = [
  { id: 'setup', num: 1, title: 'Station Setup', sub: 'WFB-ng · RTK · DRM', icon: <Settings size={15} /> },
  { id: 'fleet', num: 2, title: 'Fleet & Pilots', sub: 'ELRS Bind · Rates', icon: <Radio size={15} /> },
  { id: 'scan', num: 3, title: 'Arena 3D Scan', sub: 'Satellite → .glb', icon: <MapIcon size={15} /> },
  { id: 'editor', num: 4, title: '3D World Editor', sub: 'Gates & Breathing', icon: <Box size={15} /> },
  { id: 'race', num: 5, title: 'Race & Blackbox', sub: 'Splits · Laps · Vault', icon: <Flag size={15} /> },
];

export const App: React.FC = () => {
  const [stage, setStage] = useState<WorkflowStageId>('setup');
  const [wsConnected, setWsConnected] = useState(false);
  const [daemonError, setDaemonError] = useState('');

  const [settings, setSettings] = useState<StationSettings | null>(null);
  const [readiness, setReadiness] = useState<StationReadiness | null>(null);
  const [drones, setDrones] = useState<DroneEntry[]>([]);
  const [pilots, setPilots] = useState<PilotProfile[]>([]);
  const [radios, setRadios] = useState<RadioProfile[]>([]);
  const [arenas, setArenas] = useState<ArenaEntry[]>([]);
  const [activeArenaId, setActiveArenaId] = useState<string>('');
  const [entityDefs, setEntityDefs] = useState<EntityDefinition[]>([]);
  const [scenarios, setScenarios] = useState<ScenarioEntry[]>([]);
  const [activeScenarioId, setActiveScenarioId] = useState<string>('');
  const [scanStatus, setScanStatus] = useState<ScanJobStatus | null>(null);
  const [liveRace, setLiveRace] = useState<LiveRaceSnapshot | null>(null);

  const refreshAll = useCallback(async () => {
    try {
      const [
        probeRes,
        dronesRes,
        pilotsRes,
        radiosRes,
        arenasRes,
        defsRes,
        scensRes,
        scanRes,
        raceRes,
      ] = await Promise.all([
        gsdApi.getSetupProbe(),
        gsdApi.listDrones(),
        gsdApi.listPilots(),
        gsdApi.listRadios(),
        gsdApi.listArenas(),
        gsdApi.listEntityDefinitions(),
        gsdApi.listScenarios(),
        gsdApi.getScanStatus(),
        gsdApi.getLiveRace(),
      ]);

      setDaemonError('');
      setSettings(probeRes.settings);
      setReadiness(probeRes.readiness);
      setDrones(dronesRes.drones);
      setPilots(pilotsRes.pilots);
      setRadios(radiosRes.radios);
      setArenas(arenasRes.arenas);
      setEntityDefs(defsRes.entity_definitions);
      setScenarios(scensRes.scenarios);
      setScanStatus(scanRes.scan);
      setLiveRace(raceRes.live_race);

      const defaultArena = pickMostRecentScannedArena(arenasRes.arenas) ?? arenasRes.arenas[0];
      setActiveArenaId((prev) => prev || defaultArena?.arena_id || '');
      setActiveScenarioId((prev) => {
        if (prev && scensRes.scenarios.some((s) => s.scenario_id === prev)) return prev;
        const forDefault = defaultArena
          ? scensRes.scenarios.find((s) => s.arena_id === defaultArena.arena_id)
          : undefined;
        return forDefault?.scenario_id || scensRes.scenarios[0]?.scenario_id || '';
      });
    } catch (e) {
      setDaemonError(e instanceof Error ? e.message : String(e));
    }
  }, []);

  useEffect(() => {
    refreshAll();
  }, [refreshAll]);

  // Multiplexed 20 Hz WebSocket Telemetry & Event Stream from C++20 `ar_fpv_gsd`
  useEffect(() => {
    let ws: WebSocket | null = null;
    let reconnectTimer: number | undefined;
    let unmounted = false;

    const connect = () => {
      if (unmounted) return;
      ws = new WebSocket(GSD_WS_URL);
      ws.onopen = () => setWsConnected(true);
      ws.onclose = () => {
        setWsConnected(false);
        if (!unmounted) {
          reconnectTimer = window.setTimeout(connect, 1200);
        }
      };
      ws.onmessage = (ev) => {
        try {
          const msg = JSON.parse(ev.data as string) as {
            topic: string;
            payload: Record<string, unknown>;
          };
          if (msg.topic === 'telemetry_tick') {
            const liveFleet = (msg.payload.fleet as LiveDroneState[]) ?? [];
            const liveMap = new Map(liveFleet.map((l) => [l.drone_id, l]));
            setDrones((prev) =>
              prev.map((d) => {
                const l = liveMap.get(d.drone_id);
                return l ? { ...d, live: l } : d;
              })
            );
            if (msg.payload.race) {
              setLiveRace(msg.payload.race as LiveRaceSnapshot);
            }
            if (msg.payload.scan) {
              setScanStatus(msg.payload.scan as ScanJobStatus);
            }
          } else if (
            msg.topic === 'elrs_bind_completed' ||
            msg.topic === 'scan_completed' ||
            msg.topic === 'race_stopped' ||
            msg.topic === 'race_event'
          ) {
            if (msg.topic === 'scan_completed' || msg.topic === 'elrs_bind_completed') {
              refreshAll();
            }
          }
        } catch {
          // ignore malformed frame
        }
      };
    };

    connect();
    return () => {
      unmounted = true;
      if (reconnectTimer) window.clearTimeout(reconnectTimer);
      ws?.close();
    };
  }, [refreshAll]);

  const activeArena = useMemo(
    () => arenas.find((a) => a.arena_id === activeArenaId) ?? arenas[0] ?? null,
    [arenas, activeArenaId]
  );

  const arenaScenarios = useMemo(
    () =>
      activeArena
        ? scenarios.filter((s) => s.arena_id === activeArena.arena_id)
        : scenarios,
    [scenarios, activeArena]
  );

  const activeScenario = useMemo(
    () =>
      arenaScenarios.find((s) => s.scenario_id === activeScenarioId) ??
      arenaScenarios[0] ??
      null,
    [arenaScenarios, activeScenarioId]
  );

  const handleSelectArena = useCallback(
    (arenaId: string, preferredScenarioId?: string) => {
      setActiveArenaId(arenaId);
      if (preferredScenarioId !== undefined) {
        setActiveScenarioId(preferredScenarioId);
      } else {
        const firstForArena = scenarios.find((s) => s.arena_id === arenaId);
        setActiveScenarioId(firstForArena?.scenario_id ?? '');
      }
    },
    [scenarios]
  );

  const handleSelectScenario = useCallback(
    (scenarioId: string) => {
      setActiveScenarioId(scenarioId);
      const found = scenarios.find((s) => s.scenario_id === scenarioId);
      if (found && found.arena_id !== activeArenaId) {
        setActiveArenaId(found.arena_id);
      }
    },
    [scenarios, activeArenaId]
  );

  const anyAirborneOrArmed = useMemo(
    () =>
      drones.some((d) => d.live?.armed || d.live?.airborne) ||
      Boolean(scanStatus?.running) ||
      Boolean(liveRace?.active),
    [drones, scanStatus?.running, liveRace?.active]
  );

  const isBleedStage = stage === 'scan' || stage === 'editor';

  return (
    <div className="gs-shell">
      {/* Persistent Top Mission Telemetry Header */}
      <header className="gs-topbar">
        <div className="gs-brand">
          <span className="gs-brand-badge">
            <Crosshair size={17} />
          </span>
          <span>WORLDLOCK FPV</span>
          <span style={{ color: 'var(--text-muted)', fontWeight: 500, fontSize: '0.82rem' }}>
            Linux Groundstation
          </span>
        </div>

        <div className="gs-telemetry-pills">
          <span className={`pill ${wsConnected ? 'pill-ok' : 'pill-warn'}`}>
            ● {wsConnected ? 'GSD 120Hz CORE ONLINE' : 'CONNECTING TO DAEMON'}
          </span>
          <span className="pill pill-cyan">
            MODE: {(settings?.backend_mode ?? 'sitl').toUpperCase()}
          </span>
          <span className={`pill ${readiness?.rtk_base_audit.ready ? 'pill-ok' : 'pill-warn'}`}>
            RTK: {readiness?.rtk_base_audit.satellites_tracked ?? 0} SVs
          </span>
          <span className="pill">
            FLEET: {drones.length} Drones · {pilots.length} Pilots
          </span>

          <button
            type="button"
            data-testid="emergency-disarm-btn"
            className={`btn ${anyAirborneOrArmed ? 'btn-danger' : ''}`}
            style={{ padding: '0.32rem 0.7rem', fontSize: '0.76rem' }}
            onClick={async () => {
              await gsdApi.emergencyDisarm();
              await refreshAll();
            }}
          >
            <ShieldAlert size={14} /> EMERGENCY DISARM ALL
          </button>
        </div>
      </header>

      <div className="gs-body">
        {/* Chronological 5-Stage User Story Rail */}
        <nav className="gs-nav" aria-label="Groundstation Workflow Stages">
          <div className="gs-nav-steps">
            {STAGES.map((s) => (
              <button
                key={s.id}
                type="button"
                data-testid={`nav-stage-${s.id}`}
                className={`nav-step-btn ${stage === s.id ? 'active' : ''}`}
                onClick={() => setStage(s.id)}
              >
                <span className="nav-step-num">{s.num}</span>
                <span className="nav-step-meta">
                  <span className="nav-step-title">{s.title}</span>
                  <span className="nav-step-sub">{s.sub}</span>
                </span>
              </button>
            ))}
          </div>

          <div
            style={{
              padding: '0.65rem',
              borderRadius: '9px',
              background: 'var(--bg-panel)',
              border: '1px solid var(--border-subtle)',
              fontSize: '0.72rem',
              color: 'var(--text-muted)',
            }}
          >
            <div style={{ color: 'var(--text-secondary)', fontWeight: 600 }}>
              Target Latency Budget
            </div>
            <div className="mono" style={{ marginTop: '2px' }}>
              ≤ 30 ms Glass-to-Glass
            </div>
            <div className="mono">t_exp_mid_us H.265 SEI</div>
          </div>
        </nav>

        {/* Active Stage Workspace */}
        <main className={isBleedStage ? 'gs-main gs-main-bleed' : 'gs-main'}>
          {daemonError && (
            <div
              className="panel"
              style={{
                margin: isBleedStage ? '1rem' : '0 0 1rem 0',
                borderColor: 'var(--accent-danger)',
                color: '#ff8596',
              }}
            >
              Cannot reach C++20 Groundstation Daemon (`ar_fpv_gsd`): {daemonError}
            </div>
          )}

          {stage === 'setup' && (
            <StationSetupView
              settings={settings}
              readiness={readiness}
              onRefresh={refreshAll}
              onNextStage={() => setStage('fleet')}
            />
          )}

          {stage === 'fleet' && (
            <FleetAndPilotsView
              drones={drones}
              pilots={pilots}
              radios={radios}
              onRefresh={refreshAll}
              onNextStage={() => setStage('scan')}
            />
          )}

          {stage === 'scan' && (
            <ArenaScanView
              arenas={arenas}
              activeArena={activeArena}
              onSelectArena={(id) => handleSelectArena(id)}
              drones={drones}
              scanStatus={scanStatus}
              onRefresh={refreshAll}
              onNextStage={() => setStage('editor')}
            />
          )}

          {stage === 'editor' && (
            <WorldEditor3DView
              arenas={arenas}
              activeArena={activeArena}
              onSelectArena={handleSelectArena}
              entityDefs={entityDefs}
              scenarios={arenaScenarios}
              allScenarios={scenarios}
              activeScenario={activeScenario}
              onSelectScenario={handleSelectScenario}
              onRefresh={refreshAll}
              onNextStage={() => setStage('race')}
            />
          )}

          {stage === 'race' && (
            <EventRaceControlView
              arenas={arenas}
              scenarios={scenarios}
              activeScenario={activeScenario}
              onSelectScenario={handleSelectScenario}
              onCreateNewScenario={() => setStage('editor')}
              drones={drones}
              pilots={pilots}
              radios={radios}
              liveRace={liveRace}
              onRefresh={refreshAll}
            />
          )}
        </main>
      </div>
    </div>
  );
};
