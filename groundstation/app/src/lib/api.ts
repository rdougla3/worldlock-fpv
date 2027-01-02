import type {
  ArenaEntry,
  BlackboxArtifact,
  DroneEntry,
  EntityDefinition,
  EventSessionSummary,
  GameModeMetadataDescriptor,
  LiveDroneState,
  LiveRaceSnapshot,
  ModeValidationReport,
  PilotProfile,
  PrefabTemplate,
  RadioProfile,
  RaceGateSplit,
  RaceLap,
  ScanJobStatus,
  ScenarioEntity,
  ScenarioEntry,
  ScenarioGameModeConfig,
  StationReadiness,
  StationSettings,
} from '../types/groundstation';

function resolveDaemonBaseUrl(): string {
  if (typeof window !== 'undefined') {
    const params = new URLSearchParams(window.location.search);
    const explicitPort = params.get('gsd_port');
    if (explicitPort) {
      return `http://127.0.0.1:${explicitPort}`;
    }
  }
  const envUrl = (import.meta as unknown as { env?: Record<string, string> }).env?.VITE_GSD_URL;
  return envUrl || 'http://127.0.0.1:8765';
}

export const GSD_BASE_URL = resolveDaemonBaseUrl();
export const GSD_WS_URL = GSD_BASE_URL.replace(/^http/, 'ws') + '/ws';

async function requestJson<T>(path: string, init?: RequestInit): Promise<T> {
  const res = await fetch(`${GSD_BASE_URL}${path}`, {
    ...init,
    headers: {
      'Content-Type': 'application/json',
      ...(init?.headers ?? {}),
    },
  });
  const data = await res.json();
  if (!res.ok || data?.ok === false) {
    throw new Error(data?.error || `HTTP ${res.status} on ${path}`);
  }
  return data as T;
}

export const gsdApi = {
  getSetupProbe: () =>
    requestJson<{ ok: boolean; settings: StationSettings; readiness: StationReadiness }>(
      '/api/v1/setup/probe'
    ),
  saveSettings: (settings: Partial<StationSettings>) =>
    requestJson<{ ok: boolean; settings: StationSettings; readiness: StationReadiness }>(
      '/api/v1/setup/settings',
      { method: 'PUT', body: JSON.stringify(settings) }
    ),
  emergencyDisarm: () =>
    requestJson<{ ok: boolean; status: string }>('/api/v1/emergency/disarm', {
      method: 'POST',
    }),

  listPilots: () => requestJson<{ ok: boolean; pilots: PilotProfile[] }>('/api/v1/pilots'),
  upsertPilot: (pilot: Partial<PilotProfile>) =>
    requestJson<{ ok: boolean; pilot: PilotProfile }>('/api/v1/pilots', {
      method: 'POST',
      body: JSON.stringify(pilot),
    }),
  archivePilot: (pilotId: string) =>
    requestJson<{ ok: boolean }>(`/api/v1/pilots/${pilotId}`, { method: 'DELETE' }),

  listRadios: () => requestJson<{ ok: boolean; radios: RadioProfile[] }>('/api/v1/radios'),
  upsertRadio: (radio: Partial<RadioProfile>) =>
    requestJson<{ ok: boolean; radio: RadioProfile }>('/api/v1/radios', {
      method: 'POST',
      body: JSON.stringify(radio),
    }),

  listDrones: () => requestJson<{ ok: boolean; drones: DroneEntry[] }>('/api/v1/drones'),
  upsertDrone: (drone: Partial<DroneEntry>) =>
    requestJson<{ ok: boolean; drone: DroneEntry }>('/api/v1/drones', {
      method: 'POST',
      body: JSON.stringify(drone),
    }),
  triggerElrsBind: (droneId: string, radioId?: string, pilotId?: string) =>
    requestJson<{ ok: boolean; bind: Record<string, unknown> }>(
      `/api/v1/drones/${droneId}/elrs-bind`,
      {
        method: 'POST',
        body: JSON.stringify({ radio_id: radioId ?? '', pilot_id: pilotId ?? '' }),
      }
    ),
  confirmElrsBind: (droneId: string, radioId?: string, pilotId?: string) =>
    requestJson<{ ok: boolean }>(
      `/api/v1/drones/${droneId}/elrs-bind-confirm`,
      {
        method: 'POST',
        body: JSON.stringify({ radio_id: radioId ?? '', pilot_id: pilotId ?? '' }),
      }
    ),
  wiggleDroneSticks: (droneId: string) =>
    requestJson<{ ok: boolean; sticks_rpyt: [number, number, number, number] }>(
      `/api/v1/drones/${droneId}/wiggle`,
      { method: 'POST', body: '{}' }
    ),

  listArenas: () => requestJson<{ ok: boolean; arenas: ArenaEntry[] }>('/api/v1/arenas'),
  upsertArena: (arena: Partial<ArenaEntry>) =>
    requestJson<{ ok: boolean; arena: ArenaEntry }>('/api/v1/arenas', {
      method: 'POST',
      body: JSON.stringify(arena),
    }),
  previewPlan: (payload: {
    pad_lat_deg: number;
    pad_lon_deg: number;
    pad_alt_ellipsoid_m: number;
    geofence_geojson: unknown;
    min_alt_enu_m?: number;
    max_alt_enu_m?: number;
    safety_inset_m?: number;
    target_duration_s?: number;
  }) =>
    requestJson<{
      ok: boolean;
      preview: {
        valid: boolean;
        error?: string;
        area_m2?: number;
        target_arena_area_m2?: number;
        has_distinct_target_arena?: boolean;
        auto_outer_buffer_m?: number;
        frontend_geojson?: Record<string, unknown>;
        mission?: {
          total_duration_s: number;
          total_distance_m: number;
          cruise_speed_mps: number;
          resolved_scout_alt_m?: number;
          min_geofence_clearance_m: number;
          peak_omega_deg_s: number;
          velocity_in_fov_compliance_pct?: number;
          velocity_outside_fov_samples?: number;
          estimated_consumed_mah: number;
          estimated_remaining_soc_pct: number;
          keyframe_count: number;
          geofence_violations: number;
          coverage_warnings?: string[];
          trajectory_lonlat_agl: Array<[number, number, number]>;
          trajectory_enu_m: Array<[number, number, number]>;
        };
      };
    }>('/api/v1/arenas/preview-plan', {
      method: 'POST',
      body: JSON.stringify(payload),
    }),
  startArenaScan: (arenaId: string, droneId: string, highDensity = false) =>
    requestJson<{ ok: boolean; scan: ScanJobStatus }>(`/api/v1/arenas/${arenaId}/scan`, {
      method: 'POST',
      body: JSON.stringify({ drone_id: droneId, high_density_quality: highDensity }),
    }),
  abortArenaScan: () =>
    requestJson<{ ok: boolean }>('/api/v1/arenas/scan-abort', { method: 'POST' }),
  getScanStatus: () =>
    requestJson<{ ok: boolean; scan: ScanJobStatus }>('/api/v1/arenas/scan-status'),
  prefetchOfflineTiles: (payload: {
    provider: string;
    lat_deg: number;
    lon_deg: number;
    radius_m: number;
  }) =>
    requestJson<{ ok: boolean; prefetch: Record<string, number | string> }>(
      '/api/v1/tiles/prefetch',
      { method: 'POST', body: JSON.stringify(payload) }
    ),
  getTileStats: () =>
    requestJson<{ ok: boolean; cached_tile_count: number; total_bytes: number }>(
      '/api/v1/tiles/stats'
    ),
  arenaMeshUrl: (arenaId: string, cacheBuster?: string | number) =>
    `${GSD_BASE_URL}/api/v1/arenas/${arenaId}/mesh.glb${cacheBuster ? `?v=${cacheBuster}` : ''}`,
  tileTemplateUrl: (provider: string) =>
    `${GSD_BASE_URL}/api/v1/tiles/${provider}/{z}/{x}/{y}`,

  getAssetCatalog: () =>
    requestJson<{
      ok: boolean;
      blueprints: EntityDefinition[];
      prefabs: PrefabTemplate[];
      game_modes: GameModeMetadataDescriptor[];
    }>('/api/v1/assets/catalog'),
  fetchAssetPreviewMeshWlm1: async (
    defId: string,
    queryParams?: Record<string, string | number>
  ): Promise<ArrayBuffer> => {
    const qs = queryParams
      ? '?' +
        Object.entries(queryParams)
          .map(([k, v]) => `${encodeURIComponent(k)}=${encodeURIComponent(String(v))}`)
          .join('&')
      : '';
    const res = await fetch(
      `${GSD_BASE_URL}/api/v1/assets/${encodeURIComponent(defId)}/preview-mesh${qs}`
    );
    if (!res.ok) {
      throw new Error(`HTTP ${res.status} fetching WLM1 preview mesh for ${defId}`);
    }
    return res.arrayBuffer();
  },
  instantiatePrefab: (
    prefabId: string,
    posEnuM: [number, number, number],
    quatEnuXyzw: [number, number, number, number] = [0, 0, 0, 1]
  ) =>
    requestJson<{
      ok: boolean;
      prefab_id: string;
      entities: ScenarioEntity[];
    }>('/api/v1/prefabs/instantiate', {
      method: 'POST',
      body: JSON.stringify({
        prefab_id: prefabId,
        pos_enu_m: posEnuM,
        quat_enu_xyzw: quatEnuXyzw,
      }),
    }),
  listEntityDefinitions: () =>
    requestJson<{ ok: boolean; entity_definitions: EntityDefinition[] }>(
      '/api/v1/entity-definitions'
    ),
  listScenarios: () =>
    requestJson<{ ok: boolean; scenarios: ScenarioEntry[] }>('/api/v1/scenarios'),
  upsertScenario: (scenario: Partial<ScenarioEntry>) =>
    requestJson<{
      ok: boolean;
      scenario: ScenarioEntry;
      exported_manifest_path: string;
      exported_scenario_manifest_path?: string;
    }>('/api/v1/scenarios', {
      method: 'POST',
      body: JSON.stringify(scenario),
    }),
  deleteScenario: (scenarioId: string) =>
    requestJson<{ ok: boolean; deleted_scenario_id: string }>(
      `/api/v1/scenarios/${encodeURIComponent(scenarioId)}`,
      { method: 'DELETE' }
    ),
  validateScenarioEntities: (
    arenaId: string,
    entities: ScenarioEntity[],
    options?: {
      scenario_type?: string;
      game_mode?: ScenarioGameModeConfig;
      rules?: Record<string, unknown>;
    }
  ) =>
    requestJson<{
      ok: boolean;
      validation: {
        valid: boolean;
        ready_to_launch?: boolean;
        area_m2: number;
        out_of_bounds_indices: number[];
        error_message: string;
        mode_validation?: ModeValidationReport;
        entities: Array<{
          instance_id: string;
          parent_id?: string;
          node_kind?: string;
          world_pos_enu_m?: [number, number, number];
          inside_geofence: boolean;
          boundary_clearance_m: number;
          terrain_z_enu_m: number;
          agl_m: number;
        }>;
      };
      mode_validation?: ModeValidationReport;
      resolved_game_mode?: ScenarioGameModeConfig;
    }>('/api/v1/scenarios/validate', {
      method: 'POST',
      body: JSON.stringify({
        arena_id: arenaId,
        entities,
        scenario_type: options?.scenario_type,
        game_mode: options?.game_mode,
        rules: options?.rules,
      }),
    }),

  getRaceLobby: () =>
    requestJson<{
      ok: boolean;
      drone_slots: Array<{
        drone: DroneEntry;
        recommended_match: {
          drone_id: string;
          pilot_id: string;
          radio_id: string;
          match_reason: string;
        };
        live: LiveDroneState;
      }>;
      pilots: PilotProfile[];
      radios: RadioProfile[];
      live_race: LiveRaceSnapshot;
    }>('/api/v1/race/lobby'),
  startRace: (payload: {
    scenario_id: string;
    countdown_seconds: number;
    participants: Array<{
      drone_id: string;
      pilot_id: string;
      radio_id?: string;
      drm_connector?: string;
    }>;
  }) =>
    requestJson<{ ok: boolean; live_race: LiveRaceSnapshot }>('/api/v1/race/start', {
      method: 'POST',
      body: JSON.stringify(payload),
    }),
  stopRace: (aborted = false) =>
    requestJson<{ ok: boolean; live_race: LiveRaceSnapshot }>('/api/v1/race/stop', {
      method: 'POST',
      body: JSON.stringify({ aborted }),
    }),
  getLiveRace: () =>
    requestJson<{ ok: boolean; live_race: LiveRaceSnapshot }>('/api/v1/race/live'),
  listSessions: () =>
    requestJson<{ ok: boolean; sessions: EventSessionSummary[] }>('/api/v1/sessions'),
  getSessionDetails: (sessionId: string) =>
    requestJson<{
      ok: boolean;
      session: EventSessionSummary;
      splits: RaceGateSplit[];
      laps: RaceLap[];
      blackbox_artifacts: BlackboxArtifact[];
    }>(`/api/v1/sessions/${sessionId}/details`),
  listBlackboxArtifacts: () =>
    requestJson<{ ok: boolean; artifacts: BlackboxArtifact[] }>('/api/v1/blackbox'),
};
