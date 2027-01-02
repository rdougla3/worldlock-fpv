import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import maplibregl from 'maplibre-gl';
import 'maplibre-gl/dist/maplibre-gl.css';
import {
  MapPin,
  Pentagon,
  Play,
  Square,
  DownloadCloud,
  CheckCircle2,
  ArrowRight,
  RotateCcw,
  Layers,
  Plus,
  AlertTriangle,
  ShieldCheck,
} from 'lucide-react';
import type { ArenaEntry, DroneEntry, ScanJobStatus } from '../types/groundstation';
import { gsdApi } from '../lib/api';
import { ModalDialog } from '../components/ModalDialog';

interface ArenaScanViewProps {
  arenas: ArenaEntry[];
  activeArena: ArenaEntry | null;
  onSelectArena: (arenaId: string) => void;
  drones: DroneEntry[];
  scanStatus: ScanJobStatus | null;
  onRefresh: () => Promise<void>;
  onNextStage: () => void;
}

function extractPolygonRingByRoles(
  geojsonTextOrObj: string | Record<string, unknown> | undefined,
  acceptedRoles: string[]
): Array<[number, number]> {
  if (!geojsonTextOrObj) return [];
  try {
    const j =
      typeof geojsonTextOrObj === 'string'
        ? (JSON.parse(geojsonTextOrObj) as Record<string, unknown>)
        : geojsonTextOrObj;

    for (const wantedRole of acceptedRoles) {
      if (j.type === 'FeatureCollection' && Array.isArray(j.features)) {
        for (const f of j.features as Array<Record<string, unknown>>) {
          const props = (f.properties ?? {}) as Record<string, unknown>;
          const geom = f.geometry as Record<string, unknown> | undefined;
          if (props.role === wantedRole && geom?.type === 'Polygon' && Array.isArray(geom.coordinates)) {
            const ring = (geom.coordinates as Array<Array<[number, number]>>)[0] ?? [];
            return ring.slice(0, ring.length > 3 ? ring.length - 1 : ring.length);
          }
        }
      }
      if (j.type === 'Feature') {
        const props = (j.properties ?? {}) as Record<string, unknown>;
        const geom = j.geometry as Record<string, unknown> | undefined;
        if ((!props.role || props.role === wantedRole) && geom?.type === 'Polygon' && Array.isArray(geom.coordinates)) {
          const ring = (geom.coordinates as Array<Array<[number, number]>>)[0] ?? [];
          return ring.slice(0, ring.length > 3 ? ring.length - 1 : ring.length);
        }
      }
    }

    if (j.type === 'Polygon' && Array.isArray(j.coordinates)) {
      const ring = (j.coordinates as Array<Array<[number, number]>>)[0] ?? [];
      return ring.slice(0, ring.length > 3 ? ring.length - 1 : ring.length);
    }
    return [];
  } catch {
    return [];
  }
}

function buildPolygonGeoJson(
  padLat: number,
  padLon: number,
  padAlt: number,
  targetVerticesLonLat: Array<[number, number]>,
  customOuterVerticesLonLat: Array<[number, number]>,
  autoOuterBufferM: number,
  maxAltM: number,
  insetM: number
) {
  if (targetVerticesLonLat.length < 3) return null;
  const closedTarget = [...targetVerticesLonLat, targetVerticesLonLat[0]];
  const hasCustomOuter = customOuterVerticesLonLat.length >= 3;
  const features: Array<Record<string, unknown>> = [
    {
      type: 'Feature',
      properties: { role: 'target_arena' },
      geometry: {
        type: 'Polygon',
        coordinates: [closedTarget],
      },
    },
  ];
  if (hasCustomOuter) {
    const closedOuter = [...customOuterVerticesLonLat, customOuterVerticesLonLat[0]];
    features.push({
      type: 'Feature',
      properties: { role: 'outer_geofence' },
      geometry: {
        type: 'Polygon',
        coordinates: [closedOuter],
      },
    });
  }
  return {
    type: 'FeatureCollection',
    properties: {
      pad_origin_wgs84: {
        lat_deg: padLat,
        lon_deg: padLon,
        alt_ellipsoid_m: padAlt,
      },
      min_alt_enu_m: 0.0,
      max_alt_enu_m: maxAltM,
      safety_inset_m: insetM,
      auto_outer_buffer_m: hasCustomOuter ? 0.0 : autoOuterBufferM,
    },
    features,
  };
}

export const ArenaScanView: React.FC<ArenaScanViewProps> = ({
  arenas,
  activeArena,
  onSelectArena,
  drones,
  scanStatus,
  onRefresh,
  onNextStage,
}) => {
  const mapContainerRef = useRef<HTMLDivElement | null>(null);
  const mapRef = useRef<maplibregl.Map | null>(null);

  const [tileProvider, setTileProvider] = useState('esri_world_imagery');
  const [drawingMode, setDrawingMode] = useState<'none' | 'target' | 'outer'>('none');
  const [verticesLonLat, setVerticesLonLat] = useState<Array<[number, number]>>([]);
  const [customOuterLonLat, setCustomOuterLonLat] = useState<Array<[number, number]>>([]);
  const [outerBufferM, setOuterBufferM] = useState(6.0);
  const [maxAltM, setMaxAltM] = useState(25);
  const [safetyInsetM, setSafetyInsetM] = useState(2.0);
  const [selectedDroneId, setSelectedDroneId] = useState('');
  const [highDensity, setHighDensity] = useState(false);
  const [tileCacheCount, setTileCacheCount] = useState(0);
  const [prefetchBusy, setPrefetchBusy] = useState(false);
  const [actionError, setActionError] = useState('');

  // "+ New Scan Site" modal state
  const [newArenaOpen, setNewArenaOpen] = useState(false);
  const [newArenaName, setNewArenaName] = useState('');
  const [newArenaLat, setNewArenaLat] = useState(30.267153);
  const [newArenaLon, setNewArenaLon] = useState(-97.743061);
  const [newArenaAlt, setNewArenaAlt] = useState(165.0);
  const [newArenaBusy, setNewArenaBusy] = useState(false);

  const [planPreview, setPlanPreview] = useState<{
    valid: boolean;
    error?: string;
    area_m2?: number;
    target_arena_area_m2?: number;
    resolved_scout_alt_m?: number;
    velocity_in_fov_pct?: number;
    frontend_geojson?: Record<string, unknown>;
    outerRingLonLat: Array<[number, number]>;
    trajectoryLonLat: Array<[number, number]>;
    duration_s: number;
    keyframes: number;
    remaining_soc_pct: number;
    distance_m: number;
  } | null>(null);

  useEffect(() => {
    if (!selectedDroneId && drones.length > 0) {
      setSelectedDroneId(drones[0].drone_id);
    }
  }, [drones, selectedDroneId]);

  useEffect(() => {
    gsdApi.getTileStats().then((s) => setTileCacheCount(s.cached_tile_count)).catch(() => {});
  }, []);

  // Load Target Arena (& optional custom Hard Flight Geofence) whenever activeArena changes
  useEffect(() => {
    if (!activeArena) return;
    setMaxAltM(activeArena.max_alt_enu_m || 25);
    setSafetyInsetM(activeArena.safety_inset_m || 2.0);
    setCustomOuterLonLat([]);
    const targetRing = extractPolygonRingByRoles(activeArena.geofence_geojson, [
      'target_arena',
      'outer_geofence',
      'geofence',
    ]);
    if (targetRing.length >= 3) {
      setVerticesLonLat(targetRing);
    } else {
      const d = 0.00028;
      setVerticesLonLat([
        [activeArena.pad_lon_deg - d * 0.4, activeArena.pad_lat_deg - d * 0.6],
        [activeArena.pad_lon_deg + d * 1.4, activeArena.pad_lat_deg - d * 0.6],
        [activeArena.pad_lon_deg + d * 1.4, activeArena.pad_lat_deg + d * 0.9],
        [activeArena.pad_lon_deg - d * 0.4, activeArena.pad_lat_deg + d * 0.9],
      ]);
    }
  }, [activeArena?.arena_id]);

  // Compute live C++ 3-stage trajectory & +6 m Hard Flight Geofence preview
  useEffect(() => {
    if (!activeArena || verticesLonLat.length < 3) {
      setPlanPreview(null);
      return;
    }
    const gj = buildPolygonGeoJson(
      activeArena.pad_lat_deg,
      activeArena.pad_lon_deg,
      activeArena.pad_alt_ellipsoid_m,
      verticesLonLat,
      customOuterLonLat,
      outerBufferM,
      maxAltM,
      safetyInsetM
    );
    if (!gj) return;

    let cancelled = false;
    gsdApi
      .previewPlan({
        pad_lat_deg: activeArena.pad_lat_deg,
        pad_lon_deg: activeArena.pad_lon_deg,
        pad_alt_ellipsoid_m: activeArena.pad_alt_ellipsoid_m,
        geofence_geojson: gj,
        min_alt_enu_m: 0,
        max_alt_enu_m: maxAltM,
        safety_inset_m: safetyInsetM,
        target_duration_s: 390,
      })
      .then((res) => {
        if (cancelled) return;
        const p = res.preview;
        if (!p.valid || !p.mission) {
          setPlanPreview({
            valid: false,
            error: p.error || 'Invalid geofence polygon',
            outerRingLonLat: [],
            trajectoryLonLat: [],
            duration_s: 0,
            keyframes: 0,
            remaining_soc_pct: 0,
            distance_m: 0,
          });
          return;
        }
        const outerRing = extractPolygonRingByRoles(p.frontend_geojson, [
          'geofence',
          'outer_geofence',
        ]);
        setPlanPreview({
          valid: true,
          area_m2: p.area_m2,
          target_arena_area_m2: p.target_arena_area_m2 ?? p.area_m2,
          resolved_scout_alt_m: p.mission.resolved_scout_alt_m,
          velocity_in_fov_pct: p.mission.velocity_in_fov_compliance_pct ?? 100.0,
          frontend_geojson: p.frontend_geojson,
          outerRingLonLat: outerRing,
          trajectoryLonLat: p.mission.trajectory_lonlat_agl.map(([lon, lat]) => [lon, lat]),
          duration_s: p.mission.total_duration_s,
          keyframes: p.mission.keyframe_count,
          remaining_soc_pct: p.mission.estimated_remaining_soc_pct,
          distance_m: p.mission.total_distance_m,
        });
      })
      .catch((e) => {
        if (!cancelled) {
          setPlanPreview({
            valid: false,
            error: e instanceof Error ? e.message : String(e),
            outerRingLonLat: [],
            trajectoryLonLat: [],
            duration_s: 0,
            keyframes: 0,
            remaining_soc_pct: 0,
            distance_m: 0,
          });
        }
      });
    return () => {
      cancelled = true;
    };
  }, [activeArena?.arena_id, verticesLonLat, customOuterLonLat, outerBufferM, maxAltM, safetyInsetM]);

  // Initialize MapLibre GL JS Satellite Map
  useEffect(() => {
    if (!mapContainerRef.current) return;
    const centerLon = activeArena?.pad_lon_deg ?? -97.743061;
    const centerLat = activeArena?.pad_lat_deg ?? 30.267153;

    const map = new maplibregl.Map({
      container: mapContainerRef.current,
      style: {
        version: 8,
        sources: {
          satellite: {
            type: 'raster',
            tiles: [gsdApi.tileTemplateUrl(tileProvider)],
            tileSize: 256,
            maxzoom: 19,
          },
        },
        layers: [
          {
            id: 'satellite-base',
            type: 'raster',
            source: 'satellite',
          },
        ],
      },
      center: [centerLon, centerLat],
      zoom: 18.1,
      attributionControl: false,
    });

    map.on('load', () => {
      map.addSource('hard-geofence-poly', {
        type: 'geojson',
        data: { type: 'FeatureCollection', features: [] },
      });
      map.addLayer({
        id: 'hard-geofence-fill',
        type: 'fill',
        source: 'hard-geofence-poly',
        paint: { 'fill-color': '#ff4d6a', 'fill-opacity': 0.08 },
      });
      map.addLayer({
        id: 'hard-geofence-outline',
        type: 'line',
        source: 'hard-geofence-poly',
        paint: {
          'line-color': '#ff4d6a',
          'line-width': 2.2,
          'line-dasharray': [3, 2],
        },
      });

      map.addSource('geofence-poly', {
        type: 'geojson',
        data: { type: 'FeatureCollection', features: [] },
      });
      map.addLayer({
        id: 'geofence-fill',
        type: 'fill',
        source: 'geofence-poly',
        paint: { 'fill-color': '#14f1d9', 'fill-opacity': 0.16 },
      });
      map.addLayer({
        id: 'geofence-outline',
        type: 'line',
        source: 'geofence-poly',
        paint: { 'line-color': '#14f1d9', 'line-width': 2.5 },
      });

      map.addSource('scan-traj', {
        type: 'geojson',
        data: { type: 'FeatureCollection', features: [] },
      });
      map.addLayer({
        id: 'scan-traj-line',
        type: 'line',
        source: 'scan-traj',
        paint: {
          'line-color': '#ffb020',
          'line-width': 2,
          'line-dasharray': [2, 1.5],
        },
      });

      map.addSource('pad-and-verts', {
        type: 'geojson',
        data: { type: 'FeatureCollection', features: [] },
      });
      map.addLayer({
        id: 'verts-circles',
        type: 'circle',
        source: 'pad-and-verts',
        paint: {
          'circle-radius': ['match', ['get', 'kind'], 'pad', 8, 'drone', 7, 5],
          'circle-color': [
            'match',
            ['get', 'kind'],
            'pad',
            '#26e878',
            'drone',
            '#ff445a',
            'outer_vertex',
            '#ff4d6a',
            '#14f1d9',
          ],
          'circle-stroke-color': '#04121b',
          'circle-stroke-width': 2,
        },
      });
    });

    mapRef.current = map;
    return () => {
      map.remove();
      mapRef.current = null;
    };
  }, [tileProvider, activeArena?.arena_id]);

  // Handle drawing clicks on map
  useEffect(() => {
    const map = mapRef.current;
    if (!map) return;
    const onClick = (e: maplibregl.MapMouseEvent) => {
      if (drawingMode === 'target') {
        setVerticesLonLat((prev) => [...prev, [e.lngLat.lng, e.lngLat.lat]]);
      } else if (drawingMode === 'outer') {
        setCustomOuterLonLat((prev) => [...prev, [e.lngLat.lng, e.lngLat.lat]]);
      }
    };
    map.on('click', onClick);
    map.getCanvas().style.cursor = drawingMode !== 'none' ? 'crosshair' : '';
    return () => {
      map.off('click', onClick);
    };
  }, [drawingMode]);

  const activeScanningDrone = useMemo(
    () => drones.find((d) => d.drone_id === (scanStatus?.drone_id || selectedDroneId)),
    [drones, scanStatus?.drone_id, selectedDroneId]
  );

  // Sync Target Arena, +6 m Hard Flight Geofence, and 3-Stage Trajectory layers onto MapLibre
  useEffect(() => {
    const map = mapRef.current;
    if (!map || !map.isStyleLoaded() || !activeArena) return;

    const polySrc = map.getSource('geofence-poly') as maplibregl.GeoJSONSource | undefined;
    if (polySrc) {
      const closed =
        verticesLonLat.length >= 3 ? [...verticesLonLat, verticesLonLat[0]] : [];
      polySrc.setData({
        type: 'FeatureCollection',
        features:
          closed.length >= 4
            ? [
                {
                  type: 'Feature',
                  properties: {},
                  geometry: { type: 'Polygon', coordinates: [closed] },
                },
              ]
            : [],
      });
    }

    const hardSrc = map.getSource('hard-geofence-poly') as maplibregl.GeoJSONSource | undefined;
    if (hardSrc) {
      const activeOuter =
        customOuterLonLat.length >= 3
          ? customOuterLonLat
          : (planPreview?.outerRingLonLat ?? []);
      const closedOuter =
        activeOuter.length >= 3 ? [...activeOuter, activeOuter[0]] : [];
      hardSrc.setData({
        type: 'FeatureCollection',
        features:
          closedOuter.length >= 4
            ? [
                {
                  type: 'Feature',
                  properties: {},
                  geometry: { type: 'Polygon', coordinates: [closedOuter] },
                },
              ]
            : [],
      });
    }

    const trajSrc = map.getSource('scan-traj') as maplibregl.GeoJSONSource | undefined;
    if (trajSrc) {
      const coords = planPreview?.trajectoryLonLat ?? [];
      trajSrc.setData({
        type: 'FeatureCollection',
        features:
          coords.length >= 2
            ? [
                {
                  type: 'Feature',
                  properties: {},
                  geometry: { type: 'LineString', coordinates: coords },
                },
              ]
            : [],
      });
    }

    const ptsSrc = map.getSource('pad-and-verts') as maplibregl.GeoJSONSource | undefined;
    if (ptsSrc) {
      const features: Array<{
        type: 'Feature';
        properties: Record<string, unknown>;
        geometry: { type: 'Point'; coordinates: [number, number] };
      }> = [
        {
          type: 'Feature',
          properties: { kind: 'pad', label: 'Launch Pad (0,0,0)' },
          geometry: {
            type: 'Point',
            coordinates: [activeArena.pad_lon_deg, activeArena.pad_lat_deg],
          },
        },
        ...verticesLonLat.map((c, idx) => ({
          type: 'Feature' as const,
          properties: { kind: 'vertex', idx },
          geometry: { type: 'Point' as const, coordinates: c },
        })),
        ...customOuterLonLat.map((c, idx) => ({
          type: 'Feature' as const,
          properties: { kind: 'outer_vertex', idx },
          geometry: { type: 'Point' as const, coordinates: c },
        })),
      ];

      if (activeScanningDrone?.live) {
        const [eastM, northM] = activeScanningDrone.live.pos_enu_m;
        const dLat = northM / 111111.0;
        const dLon =
          eastM /
          (111111.0 * Math.max(0.1, Math.cos((activeArena.pad_lat_deg * Math.PI) / 180.0)));
        features.push({
          type: 'Feature',
          properties: { kind: 'drone' },
          geometry: {
            type: 'Point',
            coordinates: [activeArena.pad_lon_deg + dLon, activeArena.pad_lat_deg + dLat],
          },
        });
      }

      ptsSrc.setData({ type: 'FeatureCollection', features });
    }
  }, [
    activeArena,
    verticesLonLat,
    customOuterLonLat,
    planPreview,
    activeScanningDrone?.live?.pos_enu_m,
  ]);

  const handleSaveBoundaryAndCommenceScan = useCallback(async () => {
    if (!activeArena) return;
    setActionError('');
    const gj = buildPolygonGeoJson(
      activeArena.pad_lat_deg,
      activeArena.pad_lon_deg,
      activeArena.pad_alt_ellipsoid_m,
      verticesLonLat,
      customOuterLonLat,
      outerBufferM,
      maxAltM,
      safetyInsetM
    );
    if (!gj) {
      setActionError('Draw at least 3 Target Arena vertices around the Launch Pad first.');
      return;
    }
    try {
      await gsdApi.upsertArena({
        ...activeArena,
        geofence_geojson: JSON.stringify(gj),
        max_alt_enu_m: maxAltM,
        safety_inset_m: safetyInsetM,
      });
      await gsdApi.startArenaScan(activeArena.arena_id, selectedDroneId, highDensity);
      setDrawingMode('none');
      await onRefresh();
    } catch (e) {
      setActionError(e instanceof Error ? e.message : String(e));
    }
  }, [
    activeArena,
    verticesLonLat,
    customOuterLonLat,
    outerBufferM,
    maxAltM,
    safetyInsetM,
    selectedDroneId,
    highDensity,
    onRefresh,
  ]);

  const handleApplyPresetSquareBound = () => {
    if (!activeArena) return;
    setCustomOuterLonLat([]);
    setOuterBufferM(6.0);
    const ring = extractPolygonRingByRoles(activeArena.geofence_geojson, [
      'target_arena',
      'outer_geofence',
      'geofence',
    ]);
    if (ring.length >= 3) {
      setVerticesLonLat(ring);
      setDrawingMode('none');
      return;
    }
    const dLon = 0.00022;
    const dLat = 0.00018;
    setVerticesLonLat([
      [activeArena.pad_lon_deg - dLon * 0.4, activeArena.pad_lat_deg - dLat * 0.65],
      [activeArena.pad_lon_deg + dLon * 1.45, activeArena.pad_lat_deg - dLat * 0.65],
      [activeArena.pad_lon_deg + dLon * 1.45, activeArena.pad_lat_deg + dLat * 1.05],
      [activeArena.pad_lon_deg - dLon * 0.4, activeArena.pad_lat_deg + dLat * 1.05],
    ]);
    setDrawingMode('none');
  };

  const handlePrefetchTiles = async () => {
    if (!activeArena) return;
    setPrefetchBusy(true);
    try {
      const res = await gsdApi.prefetchOfflineTiles({
        provider: tileProvider,
        lat_deg: activeArena.pad_lat_deg,
        lon_deg: activeArena.pad_lon_deg,
        radius_m: 350,
      });
      setTileCacheCount(Number(res.prefetch.total_cached_tiles || 0));
    } finally {
      setPrefetchBusy(false);
    }
  };

  const isScanning = Boolean(scanStatus?.running);
  const hasReconstructedMesh = Boolean(activeArena?.scanned_glb_path);
  const activeWarnings: string[] = useMemo(() => {
    if (scanStatus?.coverage_warnings && scanStatus.coverage_warnings.length > 0) {
      return scanStatus.coverage_warnings;
    }
    const mqWarn = activeArena?.mesh_quality?.coverage_warnings;
    if (Array.isArray(mqWarn)) {
      return mqWarn.map(String);
    }
    return [];
  }, [scanStatus?.coverage_warnings, activeArena?.mesh_quality]);

  return (
    <div style={{ display: 'grid', gridTemplateColumns: '1fr 395px', height: '100%', width: '100%' }}>
      {/* Left Satellite Map Canvas */}
      <div style={{ position: 'relative', height: '100%', width: '100%' }}>
        <div ref={mapContainerRef} style={{ height: '100%', width: '100%' }} />

        {/* Floating Satellite Map Toolbar */}
        <div
          style={{
            position: 'absolute',
            top: 14,
            left: 14,
            display: 'flex',
            gap: '0.5rem',
            flexWrap: 'wrap',
            background: 'rgba(9, 17, 29, 0.9)',
            padding: '0.5rem 0.65rem',
            borderRadius: '10px',
            border: '1px solid var(--border-subtle)',
            backdropFilter: 'blur(6px)',
          }}
        >
          <button
            type="button"
            data-testid="draw-geofence-btn"
            className={`btn ${drawingMode === 'target' ? 'btn-primary' : ''}`}
            onClick={() => {
              if (drawingMode !== 'target') {
                setVerticesLonLat([]);
                setCustomOuterLonLat([]);
                setDrawingMode('target');
              } else {
                setDrawingMode('none');
              }
            }}
          >
            <Pentagon size={15} />
            {drawingMode === 'target'
              ? `Finish Target Arena (${verticesLonLat.length} pts)`
              : 'Bound Target Arena'}
          </button>

          <button
            type="button"
            data-testid="draw-outer-geofence-btn"
            className={`btn ${drawingMode === 'outer' ? 'btn-primary' : ''}`}
            onClick={() => {
              if (drawingMode !== 'outer') {
                setCustomOuterLonLat([]);
                setDrawingMode('outer');
              } else {
                setDrawingMode('none');
              }
            }}
            title="Optional: draw a custom Hard Flight Geofence instead of the automatic +6 m buffer"
          >
            <ShieldCheck size={14} />
            {drawingMode === 'outer'
              ? `Finish Hard Wall (${customOuterLonLat.length} pts)`
              : customOuterLonLat.length >= 3
                ? 'Custom Hard Wall'
                : `+${outerBufferM.toFixed(0)}m Auto Hard Wall`}
          </button>

          <button
            type="button"
            data-testid="preset-geofence-btn"
            className="btn"
            onClick={handleApplyPresetSquareBound}
          >
            <RotateCcw size={14} /> Reset Field Bounds
          </button>

          <select
            aria-label="Satellite Tile Provider"
            value={tileProvider}
            onChange={(e) => setTileProvider(e.target.value)}
            style={{
              background: 'var(--bg-input)',
              color: 'var(--text-primary)',
              border: '1px solid var(--border-subtle)',
              borderRadius: '7px',
              padding: '0 0.55rem',
              fontSize: '0.78rem',
            }}
          >
            <option value="esri_world_imagery">Esri World Satellite (Offline Cached)</option>
            <option value="osm_standard">OpenStreetMap Reference</option>
            <option value="offline_tactical_grid">Offline Tactical Survey Grid</option>
          </select>

          <button
            type="button"
            className="btn"
            disabled={prefetchBusy}
            onClick={handlePrefetchTiles}
            title="Pre-cache satellite tiles into local SQLite for offline field use"
          >
            <DownloadCloud size={14} />
            {prefetchBusy ? 'Caching...' : `Offline Cache (${tileCacheCount})`}
          </button>
        </div>

        {/* Map Legend Overlay */}
        <div
          style={{
            position: 'absolute',
            bottom: 14,
            left: 14,
            background: 'rgba(9, 17, 29, 0.88)',
            padding: '0.45rem 0.75rem',
            borderRadius: '8px',
            border: '1px solid var(--border-subtle)',
            fontSize: '0.74rem',
            display: 'flex',
            gap: '0.9rem',
            flexWrap: 'wrap',
          }}
        >
          <span>
            <strong style={{ color: '#26e878' }}>●</strong> Launch Pad (0,0,0)
          </span>
          <span>
            <strong style={{ color: '#14f1d9' }}>■</strong> Target Arena ({verticesLonLat.length} pts)
          </span>
          <span>
            <strong style={{ color: '#ff4d6a' }}>- -</strong> Hard Flight Geofence (
            {customOuterLonLat.length >= 3 ? 'Custom' : `+${outerBufferM.toFixed(0)} m`})
          </span>
          <span>
            <strong style={{ color: '#ffb020' }}>---</strong> 3-Stage Scout + Scan
          </span>
        </div>
      </div>

      {/* Right Mission Planner & 3D Mesh Reconstruction Sidebar */}
      <aside
        style={{
          background: 'var(--bg-panel)',
          borderLeft: '1px solid var(--border-subtle)',
          padding: '1.05rem',
          overflowY: 'auto',
          display: 'flex',
          flexDirection: 'column',
          gap: '0.85rem',
        }}
      >
        <div>
          <h2 style={{ margin: 0, fontSize: '1.05rem' }}>
            Stage 3 — Satellite Scan &amp; 3D Mesh Builder
          </h2>
          <p style={{ margin: '0.25rem 0 0', fontSize: '0.78rem', color: 'var(--text-secondary)' }}>
            Bound the Target Arena (+{outerBufferM.toFixed(0)} m Hard Flight Geofence), run the 3-stage Periscope + Overhead Scout + Active-Avoidance scan, and build the ENU <span className="mono">.glb</span>.
          </p>
        </div>

        <div className="field" style={{ marginBottom: 0 }}>
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
            <label htmlFor="arena-select">Active Field Arena</label>
            <button
              type="button"
              data-testid="new-arena-btn"
              className="btn"
              style={{ padding: '0.2rem 0.5rem', fontSize: '0.72rem' }}
              onClick={() => {
                setNewArenaName(`Field Site ${arenas.length + 1}`);
                setNewArenaLat(activeArena?.pad_lat_deg ?? 30.267153);
                setNewArenaLon(activeArena?.pad_lon_deg ?? -97.743061);
                setNewArenaAlt(activeArena?.pad_alt_ellipsoid_m ?? 165.0);
                setNewArenaOpen(true);
              }}
            >
              <Plus size={12} /> + New Scan Site
            </button>
          </div>
          <select
            id="arena-select"
            value={activeArena?.arena_id ?? ''}
            onChange={(e) => onSelectArena(e.target.value)}
          >
            {arenas.map((a) => (
              <option key={a.arena_id} value={a.arena_id}>
                {a.scanned_glb_path ? '✓ ' : '○ '}
                {a.name}
              </option>
            ))}
          </select>
        </div>

        <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.6rem' }}>
          <div className="field" style={{ marginBottom: 0 }}>
            <label htmlFor="ceiling-m">Max Ceiling ({maxAltM} m AGL)</label>
            <input
              id="ceiling-m"
              type="range"
              min={12}
              max={60}
              step={1}
              value={maxAltM}
              onChange={(e) => setMaxAltM(Number(e.target.value))}
            />
          </div>
          <div className="field" style={{ marginBottom: 0 }}>
            <label htmlFor="outer-buf-m">
              Hard Wall Buffer (+{outerBufferM.toFixed(1)} m)
            </label>
            <input
              id="outer-buf-m"
              type="range"
              min={0.0}
              max={15.0}
              step={0.5}
              disabled={customOuterLonLat.length >= 3}
              value={outerBufferM}
              onChange={(e) => setOuterBufferM(Number(e.target.value))}
            />
          </div>
        </div>

        {/* 6S 3-Stage Scout & Avoidance Plan Summary */}
        <div
          style={{
            padding: '0.75rem',
            borderRadius: '10px',
            background: 'var(--bg-input)',
            border: '1px solid var(--border-subtle)',
            fontSize: '0.8rem',
          }}
        >
          <div style={{ display: 'flex', justifyContent: 'space-between', fontWeight: 700, marginBottom: '0.45rem' }}>
            <span>6S 3-Stage Scout Trajectory</span>
            {planPreview?.valid ? (
              <span style={{ color: 'var(--accent-emerald)' }}>VALID (0 violations)</span>
            ) : (
              <span style={{ color: 'var(--accent-amber)' }}>INVALID</span>
            )}
          </div>
          {planPreview?.valid ? (
            <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.4rem', color: 'var(--text-secondary)' }}>
              <div>
                Target Arena:{' '}
                <strong className="mono">
                  {Math.round(planPreview.target_arena_area_m2 ?? planPreview.area_m2 ?? 0)} m²
                </strong>
              </div>
              <div>
                Duration: <strong className="mono">{planPreview.duration_s.toFixed(0)} s</strong>
              </div>
              <div>
                Scout Alt:{' '}
                <strong className="mono">
                  {(planPreview.resolved_scout_alt_m ?? 13.5).toFixed(1)} m
                </strong>
              </div>
              <div>
                Vel-in-FOV:{' '}
                <strong className="mono" style={{ color: 'var(--accent-emerald)' }}>
                  {(planPreview.velocity_in_fov_pct ?? 100).toFixed(0)}%
                </strong>
              </div>
              <div>
                FSYNC Keyframes: <strong className="mono">{planPreview.keyframes}</strong>
              </div>
              <div>
                6S Reserve:{' '}
                <strong className="mono" style={{ color: 'var(--accent-emerald)' }}>
                  {planPreview.remaining_soc_pct.toFixed(1)}%
                </strong>
              </div>
            </div>
          ) : (
            <div style={{ color: '#ff8090' }}>
              {planPreview?.error || 'Draw a polygon enclosing Launch Pad (0,0,0).'}
            </div>
          )}
        </div>

        {/* Drone Assignment & Scan Trigger */}
        <div className="field" style={{ marginBottom: 0 }}>
          <label htmlFor="scan-drone-select">Assigned Mapping Drone (6S Mapping Pack)</label>
          <select
            id="scan-drone-select"
            value={selectedDroneId}
            onChange={(e) => setSelectedDroneId(e.target.value)}
          >
            {drones.map((d) => (
              <option key={d.drone_id} value={d.drone_id}>
                {d.callsign} ({(d.live?.battery_remaining_pct ?? 98).toFixed(0)}% 6S ·{' '}
                {d.live?.rtk_fixed ? 'RTK FIXED' : 'NO RTK'})
              </option>
            ))}
          </select>
        </div>

        <label style={{ display: 'flex', alignItems: 'center', gap: '0.5rem', fontSize: '0.78rem', color: 'var(--text-secondary)', cursor: 'pointer' }}>
          <input
            type="checkbox"
            checked={highDensity}
            onChange={(e) => setHighDensity(e.target.checked)}
          />
          <span>High-Density Closed-Loop 5 cm TSDF Pass (215k max tris)</span>
        </label>

        {actionError && (
          <div style={{ color: '#ff7084', fontSize: '0.8rem' }}>{actionError}</div>
        )}

        {!isScanning ? (
          <button
            type="button"
            data-testid="commence-3d-scan-btn"
            className="btn btn-primary"
            disabled={!planPreview?.valid}
            onClick={handleSaveBoundaryAndCommenceScan}
          >
            <Play size={16} /> Commence 3D Reconstruction Sequence
          </button>
        ) : (
          <button
            type="button"
            data-testid="abort-3d-scan-btn"
            className="btn btn-danger"
            onClick={() => gsdApi.abortArenaScan()}
          >
            <Square size={15} /> Abort Scan &amp; Return to Launch
          </button>
        )}

        {/* Live Scan & Reconstruction Progress Card */}
        {scanStatus && scanStatus.stage !== 'idle' && (
          <div
            data-testid="scan-progress-card"
            style={{
              padding: '0.75rem',
              borderRadius: '10px',
              background: 'var(--bg-panel-elevated)',
              border: '1px solid var(--border-strong)',
              fontSize: '0.8rem',
            }}
          >
            <div style={{ display: 'flex', justifyContent: 'space-between', fontWeight: 700 }}>
              <span className="mono">{scanStatus.stage.toUpperCase()}</span>
              <span className="mono">{scanStatus.progress_pct.toFixed(0)}%</span>
            </div>
            <progress
              max={100}
              value={scanStatus.progress_pct}
              style={{ width: '100%', marginTop: '0.4rem' }}
            />
            <div style={{ marginTop: '0.4rem', color: 'var(--text-secondary)', fontSize: '0.76rem' }}>
              {scanStatus.message}
            </div>
          </div>
        )}

        {/* Obstacle Avoidance / Skipped-Segment Coverage Warnings */}
        {activeWarnings.length > 0 && (
          <div
            data-testid="coverage-warnings-card"
            style={{
              padding: '0.65rem 0.75rem',
              borderRadius: '9px',
              background: 'rgba(255, 176, 32, 0.10)',
              border: '1px solid rgba(255, 176, 32, 0.42)',
              fontSize: '0.75rem',
              color: '#ffd27d',
            }}
          >
            <div style={{ display: 'flex', alignItems: 'center', gap: '0.4rem', fontWeight: 700, marginBottom: '0.3rem' }}>
              <AlertTriangle size={14} /> Obstacle-Avoidance Coverage Warnings ({activeWarnings.length})
            </div>
            <ul style={{ margin: 0, paddingLeft: '1.1rem' }}>
              {activeWarnings.slice(0, 4).map((w, idx) => (
                <li key={idx}>{w}</li>
              ))}
            </ul>
          </div>
        )}

        {/* Mesh Quality Summary & Proceed CTA */}
        {hasReconstructedMesh && (
          <div
            data-testid="mesh-ready-card"
            style={{
              marginTop: 'auto',
              padding: '0.8rem',
              borderRadius: '10px',
              background: 'rgba(38, 232, 120, 0.08)',
              border: '1px solid rgba(38, 232, 120, 0.38)',
              fontSize: '0.8rem',
            }}
          >
            <div style={{ display: 'flex', alignItems: 'center', gap: '0.45rem', fontWeight: 700, color: 'var(--accent-emerald)' }}>
              <CheckCircle2 size={16} /> 3D Arena Mesh Ready (.glb ENU_meters)
            </div>
            <div className="mono" style={{ fontSize: '0.74rem', color: 'var(--text-secondary)', marginTop: '0.35rem' }}>
              <Layers size={12} style={{ verticalAlign: 'middle' }} /> Triangles:{' '}
              {String(activeArena?.mesh_quality?.final_triangles ?? 'Ready')}
              {activeArena?.mesh_quality?.bundle_refined_reproj_rms_px
                ? ` · SfM RMS: ${Number(activeArena.mesh_quality.bundle_refined_reproj_rms_px).toFixed(3)} px`
                : ''}
            </div>
            <button
              type="button"
              data-testid="next-to-editor-btn"
              className="btn btn-primary"
              style={{ width: '100%', marginTop: '0.65rem' }}
              onClick={onNextStage}
            >
              <MapPin size={15} /> Open 3D World &amp; Place Gates <ArrowRight size={15} />
            </button>
          </div>
        )}
      </aside>

      <ModalDialog
        open={newArenaOpen}
        title="Register New Field Scan Site"
        maxWidthPx={480}
        onClose={() => setNewArenaOpen(false)}
      >
        <form
          onSubmit={async (e) => {
            e.preventDefault();
            if (!newArenaName.trim()) return;
            setNewArenaBusy(true);
            try {
              const dLon = 0.00022;
              const dLat = 0.00018;
              const gj = buildPolygonGeoJson(
                newArenaLat,
                newArenaLon,
                newArenaAlt,
                [
                  [newArenaLon - dLon * 0.4, newArenaLat - dLat * 0.65],
                  [newArenaLon + dLon * 1.45, newArenaLat - dLat * 0.65],
                  [newArenaLon + dLon * 1.45, newArenaLat + dLat * 1.05],
                  [newArenaLon - dLon * 0.4, newArenaLat + dLat * 1.05],
                ],
                [],
                outerBufferM,
                25,
                2.0
              );
              const res = await gsdApi.upsertArena({
                arena_id: '',
                name: newArenaName.trim(),
                pad_lat_deg: newArenaLat,
                pad_lon_deg: newArenaLon,
                pad_alt_ellipsoid_m: newArenaAlt,
                geofence_geojson: gj ? JSON.stringify(gj) : '',
                min_alt_enu_m: 0,
                max_alt_enu_m: 25,
                safety_inset_m: 2.5,
              });
              await onRefresh();
              onSelectArena(res.arena.arena_id);
              setNewArenaOpen(false);
            } finally {
              setNewArenaBusy(false);
            }
          }}
          style={{ display: 'flex', flexDirection: 'column', gap: '0.8rem' }}
        >
          <div className="field" style={{ marginBottom: 0 }}>
            <label htmlFor="new-arena-name">Field / Scan Site Name</label>
            <input
              id="new-arena-name"
              data-testid="new-arena-name-input"
              type="text"
              required
              autoFocus
              value={newArenaName}
              onChange={(e) => setNewArenaName(e.target.value)}
            />
          </div>
          <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr 1fr', gap: '0.5rem' }}>
            <div className="field" style={{ marginBottom: 0 }}>
              <label htmlFor="new-arena-lat">Pad Lat (°)</label>
              <input
                id="new-arena-lat"
                type="number"
                step="0.000001"
                value={newArenaLat}
                onChange={(e) => setNewArenaLat(Number(e.target.value))}
              />
            </div>
            <div className="field" style={{ marginBottom: 0 }}>
              <label htmlFor="new-arena-lon">Pad Lon (°)</label>
              <input
                id="new-arena-lon"
                type="number"
                step="0.000001"
                value={newArenaLon}
                onChange={(e) => setNewArenaLon(Number(e.target.value))}
              />
            </div>
            <div className="field" style={{ marginBottom: 0 }}>
              <label htmlFor="new-arena-alt">Ellipsoid Alt (m)</label>
              <input
                id="new-arena-alt"
                type="number"
                step="0.5"
                value={newArenaAlt}
                onChange={(e) => setNewArenaAlt(Number(e.target.value))}
              />
            </div>
          </div>
          <div style={{ display: 'flex', justifyContent: 'flex-end', gap: '0.55rem' }}>
            <button type="button" className="btn" onClick={() => setNewArenaOpen(false)}>
              Cancel
            </button>
            <button
              type="submit"
              data-testid="confirm-create-arena-btn"
              className="btn btn-primary"
              disabled={newArenaBusy}
            >
              Create Scan Site
            </button>
          </div>
        </form>
      </ModalDialog>
    </div>
  );
};
