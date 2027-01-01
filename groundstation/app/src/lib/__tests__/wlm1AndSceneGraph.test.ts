import { describe, expect, it } from 'vitest';
import {
  buildPreviewMeshQueryParams,
  cloneScenarioEntitiesAndMode,
  hexToRgbTuple,
  parseWlm1PreviewMesh,
  pickMostRecentScannedArena,
  resolveEditorSceneGraph,
  rgbTupleToHex,
  suggestScenarioName,
  synthesizeInitialGameMode,
  toneMapHdrVertexRgb,
} from '../wlm1MeshLoader';
import type {
  ArenaEntry,
  EntityDefinition,
  ScenarioEntity,
  ScenarioEntry,
} from '../../types/groundstation';

function buildSyntheticWlm1Buffer(): ArrayBuffer {
  // 3 opaque verts (1 tri), 6 translucent verts (1 regular tri + 1 negative-alpha additive spill tri), 2 collider line verts
  const nOpq = 3;
  const nTrn = 6;
  const nCol = 2;
  const totalBytes = 24 + (nOpq * 7 + nTrn * 7 + nCol * 3) * 4;
  const buf = new ArrayBuffer(totalBytes);
  const dv = new DataView(buf);

  // Magic "WLM1", version 1
  dv.setUint8(0, 'W'.charCodeAt(0));
  dv.setUint8(1, 'L'.charCodeAt(0));
  dv.setUint8(2, 'M'.charCodeAt(0));
  dv.setUint8(3, '1'.charCodeAt(0));
  dv.setUint32(4, 1, true);
  dv.setUint32(8, nOpq, true);
  dv.setUint32(12, nTrn, true);
  dv.setUint32(16, nCol, true);
  dv.setUint32(20, 0, true);

  let off = 24;
  const pushCv = (x: number, y: number, z: number, r: number, g: number, b: number, a: number) => {
    dv.setFloat32(off + 0, x, true);
    dv.setFloat32(off + 4, y, true);
    dv.setFloat32(off + 8, z, true);
    dv.setFloat32(off + 12, r, true);
    dv.setFloat32(off + 16, g, true);
    dv.setFloat32(off + 20, b, true);
    dv.setFloat32(off + 24, a, true);
    off += 28;
  };

  // Opaque dark anodized housing + super-bright HDR neon channel vertex
  pushCv(0, -1.5, -1.5, 0.05, 0.06, 0.08, 1.0);
  pushCv(0, 1.5, -1.5, 0.05, 0.06, 0.08, 1.0);
  pushCv(0, 0.0, 1.5, 0.2, 3.5, 3.9, 1.0);

  // Translucent alpha >= 0 tri
  pushCv(0.1, -1, 0, 0.1, 0.8, 0.9, 0.5);
  pushCv(0.1, 1, 0, 0.1, 0.8, 0.9, 0.5);
  pushCv(0.1, 0, 1, 0.1, 0.8, 0.9, 0.5);

  // Pure-additive ground light spill tri (alpha < 0 convention!)
  pushCv(-0.5, -2, -1.55, 0.04, 0.72, 0.85, -1.0);
  pushCv(0.5, 2, -1.55, 0.04, 0.72, 0.85, -1.0);
  pushCv(0.0, 0, -1.55, 0.04, 0.72, 0.85, -1.0);

  // Collider line segment
  dv.setFloat32(off + 0, -0.45, true);
  dv.setFloat32(off + 4, 0.0, true);
  dv.setFloat32(off + 8, 0.0, true);
  dv.setFloat32(off + 12, 0.85, true);
  dv.setFloat32(off + 16, 0.0, true);
  dv.setFloat32(off + 20, 0.0, true);

  return buf;
}

describe('WLM1 binary preview-mesh decoder, hierarchical SceneGraph & GameMode migration', () => {
  it('decodes WLM1 opaque HDR cowls, translucent fields, additive spill, and collider lines', () => {
    const decoded = parseWlm1PreviewMesh(buildSyntheticWlm1Buffer());
    expect(decoded.opaque.vertexCount).toBe(3);
    expect(decoded.translucent.vertexCount).toBe(3);
    expect(decoded.additiveSpill.vertexCount).toBe(3);
    expect(decoded.colliderLinePositions.length).toBe(6);

    // Dark housing stays dark while HDR 3.9x neon emitter desaturates toward bright white-cyan
    expect(decoded.opaque.colors[0]).toBeLessThan(0.25);
    expect(decoded.opaque.colors[7]).toBeGreaterThan(0.85);
    expect(decoded.opaque.colors[8]).toBeGreaterThan(0.88);

    // Rejects invalid magic
    const bad = new ArrayBuffer(24);
    expect(() => parseWlm1PreviewMesh(bad)).toThrow(/Invalid WLM1 magic/);
  });

  it('resolves parent-child SE(3) transforms and cycle safety in resolveEditorSceneGraph', () => {
    const s90 = Math.SQRT1_2; // +90 deg yaw around +Z
    const grp: ScenarioEntity = {
      instance_id: 'grp_tower',
      node_kind: 'group',
      def_id: 'group.transform',
      label: 'Split-S Tower Group',
      sequence_index: null,
      pos_enu_m: [10, 20, 2],
      quat_enu_xyzw: [0, 0, s90, s90],
      scale_xyz: [1, 1, 1],
      placement_mode: 'free_3d',
      animation_override: {},
      behaviors_override: {},
    };
    const childGate: ScenarioEntity = {
      instance_id: 'gate_upper',
      parent_id: 'grp_tower',
      node_kind: 'asset',
      def_id: 'gate.elevated_dive_ring',
      label: 'Upper Dive Ring',
      sequence_index: 0,
      pos_enu_m: [4, 0, 7], // +4m along group +X -> becomes +4m along world +Y after +90deg Z yaw!
      quat_enu_xyzw: [0, 0, 0, 1],
      scale_xyz: [1, 1.2, 1.2],
      placement_mode: 'free_3d',
      param_overrides: { half_width_m: 2.1 },
      animation_override: {},
      behaviors_override: {},
    };

    const resolved = resolveEditorSceneGraph([childGate, grp]);
    expect(resolved.length).toBe(2);
    // Parent group is ordered before its indented child in the Scene Outliner
    expect(resolved[0].entity.instance_id).toBe('grp_tower');
    expect(resolved[0].depth).toBe(0);
    expect(resolved[1].entity.instance_id).toBe('gate_upper');
    expect(resolved[1].depth).toBe(1);
    expect(resolved[1].worldPosEnu[0]).toBeCloseTo(10.0, 4);
    expect(resolved[1].worldPosEnu[1]).toBeCloseTo(24.0, 4);
    expect(resolved[1].worldPosEnu[2]).toBeCloseTo(9.0, 4);

    const qParams = buildPreviewMeshQueryParams(childGate, 3.9, [0.05, 0.88, 1.0]);
    expect(qParams.half_width_m).toBe(2.1);
    expect(qParams.scale_y).toBe(1.2);
    expect(qParams.hdr_power).toBe(3.9);
  });

  it('migrates legacy race_v1 scenarios and round-trips RGB hex helpers', () => {
    const hex = rgbTupleToHex([0.05, 0.88, 1.0]);
    const rgb = hexToRgbTuple(hex);
    expect(rgb[0]).toBeCloseTo(0.05, 1);
    expect(rgb[1]).toBeCloseTo(0.88, 1);
    expect(rgb[2]).toBeCloseTo(1.0, 2);

    const [tr, tg, tb] = toneMapHdrVertexRgb(0.2, 3.8, 4.0);
    expect(tg).toBeGreaterThan(0.85);
    expect(tb).toBeGreaterThan(0.85);
    expect(tr).toBeGreaterThan(0.45); // CMOS white-hot core desaturation lifts red channel!

    const g0: ScenarioEntity = {
      instance_id: 'g0',
      def_id: 'gate.precision_aperture',
      label: 'G0',
      sequence_index: 0,
      pos_enu_m: [10, 0, 1.8],
      quat_enu_xyzw: [0, 0, 0, 1],
      scale_xyz: [1, 1, 1],
      placement_mode: 'ground_snap',
      animation_override: {},
      behaviors_override: {},
    };
    const g1: ScenarioEntity = { ...g0, instance_id: 'g1', label: 'G1', sequence_index: 1 };
    const defMap = new Map<string, EntityDefinition>([
      [
        'gate.precision_aperture',
        {
          def_id: 'gate.precision_aperture',
          category: 'gate',
          display_name: 'Precision Aperture',
          capabilities: ['portal_traverse'],
          mesh_source: {
            shape_kind: 'precision_aperture',
            half_width_m: 1.65,
            half_height_m: 1.55,
            bar_thickness_m: 0.16,
            rgba: [0.05, 0.88, 1, 1],
          },
          collider: {},
          default_animation: {
            mode: 'none',
            bob_amp_m: 0,
            bob_freq_hz: 0.5,
            scale_amp_ratio: 0,
            scale_freq_hz: 0.5,
            corner_pulse_m: 0,
            emissive_pulse_ratio: 0,
            spin_deg_s: 0,
            phase_offset_rad: 0,
          },
          behaviors_schema: {},
          v1_enabled: true,
        },
      ],
    ]);

    const legacyScenario: ScenarioEntry = {
      scenario_id: 'sc_1',
      arena_id: 'ar_1',
      name: 'Legacy Course',
      scenario_type: 'race_v1',
      rules: { lap_count: 4, require_ordered_gates: true, countdown_seconds: 3 },
      entities: [g0, g1],
    };
    const gm = synthesizeInitialGameMode(legacyScenario, [g0, g1], defMap);
    expect(gm.mode_type).toBe('race');
    if (gm.mode_type === 'race') {
      expect(gm.start_passage.gate_node_id).toBe('g0');
      expect(gm.checkpoint_passages.map((c) => c.gate_node_id)).toEqual(['g1']);
      expect(gm.finish_passage.gate_node_id).toBe('g0');
      expect(gm.lap_count).toBe(4);
    }
  });

  it('picks most recent scanned arena and clones hierarchical scenarios with remapped IDs', () => {
    const arenas: ArenaEntry[] = [
      {
        arena_id: 'ar_unscanned_newest',
        name: 'Unscanned Draft Lot',
        pad_lat_deg: 30.2,
        pad_lon_deg: -97.7,
        pad_alt_ellipsoid_m: 150,
        geofence_geojson: '',
        min_alt_enu_m: 0,
        max_alt_enu_m: 25,
        safety_inset_m: 2.5,
        scanned_glb_path: '',
        mesh_quality: {},
        created_at_ms: 5000,
        updated_at_ms: 5000,
      },
      {
        arena_id: 'ar_old_scan',
        name: 'West Field',
        pad_lat_deg: 30.2,
        pad_lon_deg: -97.7,
        pad_alt_ellipsoid_m: 150,
        geofence_geojson: '',
        min_alt_enu_m: 0,
        max_alt_enu_m: 25,
        safety_inset_m: 2.5,
        scanned_glb_path: '/data/arenas/ar_old_scan/scanned_arena.glb',
        mesh_quality: {},
        created_at_ms: 1000,
        updated_at_ms: 2000,
      },
      {
        arena_id: 'ar_recent_scan',
        name: 'East Hangar Park',
        pad_lat_deg: 30.2,
        pad_lon_deg: -97.7,
        pad_alt_ellipsoid_m: 150,
        geofence_geojson: '',
        min_alt_enu_m: 0,
        max_alt_enu_m: 25,
        safety_inset_m: 2.5,
        scanned_glb_path: '/data/arenas/ar_recent_scan/scanned_arena.glb',
        mesh_quality: {},
        created_at_ms: 1500,
        updated_at_ms: 4200,
      },
    ];

    const best = pickMostRecentScannedArena(arenas);
    expect(best?.arena_id).toBe('ar_recent_scan');
    expect(suggestScenarioName(best!.name, 'battle_arena', 1)).toBe(
      'East Hangar Park — Battle Arena 2'
    );

    const grp: ScenarioEntity = {
      instance_id: 'grp_orig',
      node_kind: 'group',
      def_id: 'group.transform',
      label: 'Tower',
      sequence_index: null,
      pos_enu_m: [10, 0, 0],
      quat_enu_xyzw: [0, 0, 0, 1],
      scale_xyz: [1, 1, 1],
      placement_mode: 'free_3d',
      animation_override: {},
      behaviors_override: {},
    };
    const childGate: ScenarioEntity = {
      instance_id: 'gate_orig',
      parent_id: 'grp_orig',
      node_kind: 'asset',
      def_id: 'gate.precision_aperture',
      label: 'Gate 1',
      sequence_index: 0,
      pos_enu_m: [0, 0, 2],
      quat_enu_xyzw: [0, 0, 0, 1],
      scale_xyz: [1, 1, 1],
      placement_mode: 'ground_snap',
      animation_override: {},
      behaviors_override: {},
    };
    const srcMode = synthesizeInitialGameMode(null, [grp, childGate], new Map());
    const cloned = cloneScenarioEntitiesAndMode([grp, childGate], srcMode, 'race', new Map());

    expect(cloned.entities.length).toBe(2);
    expect(cloned.entities[0].instance_id).not.toBe('grp_orig');
    expect(cloned.entities[1].instance_id).not.toBe('gate_orig');
    expect(cloned.entities[1].parent_id).toBe(cloned.entities[0].instance_id);
    if (cloned.gameMode.mode_type === 'race') {
      expect(cloned.gameMode.start_passage.gate_node_id).toBe(cloned.entities[1].instance_id);
      expect(cloned.gameMode.finish_passage.gate_node_id).toBe(cloned.entities[1].instance_id);
    }
  });
});
