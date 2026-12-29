import React, { Component, useCallback, useEffect, useMemo, useRef, useState } from 'react';
import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { Canvas, useFrame, ThreeEvent } from '@react-three/fiber';
import { OrbitControls, TransformControls, Line } from '@react-three/drei';
import {
  Box,
  Plus,
  Save,
  Trash2,
  Play,
  Pause,
  ArrowUpFromLine,
  Move3d,
  RotateCw,
  ArrowRight,
  Sparkles,
  CheckCircle2,
  AlertTriangle,
} from 'lucide-react';
import type {
  AnimationMode,
  ArenaEntry,
  EntityDefinition,
  ScenarioEntity,
  ScenarioEntry,
} from '../types/groundstation';
import { gsdApi } from '../lib/api';
import {
  evaluateEntityAnimationAtSeconds,
  makeDefaultAnimationSpec,
  resolveEntityAnimationSpec,
} from '../lib/entityAnimation';

interface WorldEditor3DViewProps {
  activeArena: ArenaEntry | null;
  entityDefs: EntityDefinition[];
  scenarios: ScenarioEntry[];
  activeScenario: ScenarioEntry | null;
  onSelectScenario: (scenarioId: string) => void;
  onRefresh: () => Promise<void>;
  onNextStage: () => void;
}

class WebGlErrorBoundary extends Component<
  { fallback: React.ReactNode; children: React.ReactNode },
  { hasError: boolean }
> {
  state = { hasError: false };
  static getDerivedStateFromError() {
    return { hasError: true };
  }
  render() {
    if (this.state.hasError) return this.props.fallback;
    return this.props.children;
  }
}

function eulerDegToQuatXyzw(yawDeg: number, pitchDeg: number, rollDeg: number): [number, number, number, number] {
  const e = new THREE.Euler(
    (rollDeg * Math.PI) / 180,
    (pitchDeg * Math.PI) / 180,
    (yawDeg * Math.PI) / 180,
    'ZYX'
  );
  const q = new THREE.Quaternion().setFromEuler(e);
  return [q.x, q.y, q.z, q.w];
}

function quatXyzwToYawPitchDeg(qArr: [number, number, number, number]): { yawDeg: number; pitchDeg: number } {
  const q = new THREE.Quaternion(qArr[0], qArr[1], qArr[2], qArr[3]).normalize();
  const e = new THREE.Euler().setFromQuaternion(q, 'ZYX');
  return {
    yawDeg: Math.round((e.z * 180) / Math.PI),
    pitchDeg: Math.round((e.y * 180) / Math.PI),
  };
}

/**
 * Loads and shades the reconstructed ENU_meters .glb mesh (+Z Up) with elevation coloring & raycast placement.
 */
const ScannedArenaMesh: React.FC<{
  glbUrl: string;
  wireframe: boolean;
  onSurfaceClick?: (pointEnu: [number, number, number]) => void;
}> = ({ glbUrl, wireframe, onSurfaceClick }) => {
  const [sceneGroup, setSceneGroup] = useState<THREE.Group | null>(null);

  useEffect(() => {
    if (!glbUrl) return;
    let cancelled = false;
    const loader = new GLTFLoader();
    loader.load(
      glbUrl,
      (gltf) => {
        if (cancelled) return;
        const root = gltf.scene;
        root.traverse((obj) => {
          if ((obj as THREE.Mesh).isMesh) {
            const mesh = obj as THREE.Mesh;
            mesh.geometry.computeVertexNormals();
            // Apply subtle height-graded tactical material so buildings, overhangs & trees pop clearly
            const posAttr = mesh.geometry.getAttribute('position');
            if (posAttr && !mesh.geometry.getAttribute('color')) {
              const colors = new Float32Array(posAttr.count * 3);
              for (let i = 0; i < posAttr.count; i++) {
                const z = posAttr.getZ(i);
                const t = Math.max(0, Math.min(1, z / 7.0));
                colors[i * 3 + 0] = 0.13 + 0.24 * t;
                colors[i * 3 + 1] = 0.24 + 0.34 * t;
                colors[i * 3 + 2] = 0.29 + 0.38 * t;
              }
              mesh.geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
            }
            mesh.material = new THREE.MeshStandardMaterial({
              vertexColors: true,
              roughness: 0.72,
              metalness: 0.15,
              wireframe,
              side: THREE.DoubleSide,
            });
          }
        });
        setSceneGroup(root);
      },
      undefined,
      () => {
        setSceneGroup(null);
      }
    );
    return () => {
      cancelled = true;
    };
  }, [glbUrl, wireframe]);

  const handleClick = (e: ThreeEvent<MouseEvent>) => {
    if (!onSurfaceClick) return;
    e.stopPropagation();
    onSurfaceClick([e.point.x, e.point.y, e.point.z]);
  };

  if (!sceneGroup) {
    // Ground reference grid fallback while .glb streams
    return (
      <mesh position={[15, 5, 0]} onClick={handleClick}>
        <planeGeometry args={[80, 80, 20, 20]} />
        <meshStandardMaterial color="#122334" wireframe={wireframe} />
      </mesh>
    );
  }

  return <primitive object={sceneGroup} onClick={handleClick} />;
};

/**
 * Renders a 3D volumetric virtual gate/entity with live perceptual slip-masking breathing/bobbing
 * animation (locked to canonical static anchor whenever `isDraggingGizmo` is true!).
 */
const AnimatedVirtualEntity3D: React.FC<{
  entity: ScenarioEntity;
  def: EntityDefinition | undefined;
  selected: boolean;
  playAnimations: boolean;
  isDraggingGizmo: boolean;
  onSelect: () => void;
}> = ({ entity, def, selected, playAnimations, isDraggingGizmo, onSelect }) => {
  const visualGroupRef = useRef<THREE.Group | null>(null);
  const frameScaleRef = useRef<THREE.Group | null>(null);

  const seq = entity.sequence_index ?? 0;
  const hw = (def?.mesh_source.half_width_m ?? 1.65) * entity.scale_xyz[1];
  const hh = (def?.mesh_source.half_height_m ?? 1.55) * entity.scale_xyz[2];
  const bt = def?.mesh_source.bar_thickness_m ?? 0.32;
  const shape = def?.mesh_source.shape_kind ?? 'rect_gate';
  const rgba = def?.mesh_source.rgba ?? [0.06, 0.96, 0.88, 1.0];
  const baseColor = useMemo(
    () => new THREE.Color(rgba[0], rgba[1], rgba[2]),
    [rgba[0], rgba[1], rgba[2]]
  );

  const animSpec = useMemo(
    () => resolveEntityAnimationSpec(def?.default_animation, entity.animation_override, seq),
    [def?.default_animation, entity.animation_override, seq]
  );

  useFrame(({ clock }) => {
    if (!visualGroupRef.current || !frameScaleRef.current) return;
    if (!playAnimations || (selected && isDraggingGizmo)) {
      visualGroupRef.current.position.set(0, 0, 0);
      visualGroupRef.current.rotation.set(0, 0, 0);
      frameScaleRef.current.scale.set(1, 1, 1);
      frameScaleRef.current.position.set(0, 0, 0);
      return;
    }
    const ev = evaluateEntityAnimationAtSeconds(animSpec, hh, clock.getElapsedTime());
    visualGroupRef.current.position.set(0, 0, ev.world_z_offset_m);
    visualGroupRef.current.rotation.set(0, 0, ev.local_spin_rad);
    frameScaleRef.current.scale.set(1, ev.scale_y, ev.scale_z);
    frameScaleRef.current.position.set(0, 0, ev.grounded_base_shift_z_m);
  });

  const quat = useMemo(
    () =>
      new THREE.Quaternion(
        entity.quat_enu_xyzw[0],
        entity.quat_enu_xyzw[1],
        entity.quat_enu_xyzw[2],
        entity.quat_enu_xyzw[3]
      ),
    [entity.quat_enu_xyzw]
  );

  const isElevated = entity.pos_enu_m[2] > 2.6 || entity.placement_mode === 'free_3d';

  return (
    <group>
      {/* Vertical Altitude Drop-Stem & Ground Shadow Ring for Elevated 3D Space Placement! */}
      {isElevated && (
        <group>
          <Line
            points={[
              [entity.pos_enu_m[0], entity.pos_enu_m[1], 0.05],
              [entity.pos_enu_m[0], entity.pos_enu_m[1], entity.pos_enu_m[2]],
            ]}
            color={selected ? '#14f1d9' : '#ffb020'}
            lineWidth={1.5}
            dashed
            dashSize={0.4}
            gapSize={0.25}
          />
          <mesh position={[entity.pos_enu_m[0], entity.pos_enu_m[1], 0.06]}>
            <ringGeometry args={[0.55, 0.75, 24]} />
            <meshBasicMaterial
              color={selected ? '#14f1d9' : '#ffb020'}
              transparent
              opacity={0.75}
              side={THREE.DoubleSide}
            />
          </mesh>
        </group>
      )}

      {/* Canonical Entity Pose Anchor */}
      <group
        position={entity.pos_enu_m}
        quaternion={quat}
        onClick={(e) => {
          e.stopPropagation();
          onSelect();
        }}
      >
        {/* Forward Traversal Direction Arrow (+X_entity) */}
        <Line
          points={[
            [-1.1, 0, 0],
            [1.4, 0, 0],
          ]}
          color={selected ? '#ffffff' : '#26e878'}
          lineWidth={2}
        />

        <group ref={visualGroupRef}>
          <group ref={frameScaleRef}>
            {shape === 'dive_ring' ? (
              <mesh rotation={[0, Math.PI / 2, 0]}>
                <torusGeometry args={[hw, bt * 0.52, 12, 28]} />
                <meshStandardMaterial
                  color={baseColor}
                  emissive={baseColor}
                  emissiveIntensity={selected ? 1.15 : 0.75}
                />
              </mesh>
            ) : shape === 'octahedron' ? (
              <mesh>
                <octahedronGeometry args={[Math.max(0.7, hw * 0.75), 0]} />
                <meshStandardMaterial
                  color={baseColor}
                  emissive={baseColor}
                  emissiveIntensity={0.85}
                />
              </mesh>
            ) : (
              <>
                {/* Left, Right, Top, and Bottom 3D volumetric bars in local YZ plane */}
                <mesh position={[0, -hw + bt * 0.5, 0]}>
                  <boxGeometry args={[0.24, bt, hh * 2]} />
                  <meshStandardMaterial
                    color={baseColor}
                    emissive={baseColor}
                    emissiveIntensity={selected ? 1.15 : 0.72}
                  />
                </mesh>
                <mesh position={[0, hw - bt * 0.5, 0]}>
                  <boxGeometry args={[0.24, bt, hh * 2]} />
                  <meshStandardMaterial
                    color={baseColor}
                    emissive={baseColor}
                    emissiveIntensity={selected ? 1.15 : 0.72}
                  />
                </mesh>
                <mesh position={[0, 0, hh - bt * 0.5]}>
                  <boxGeometry args={[0.24, hw * 2, bt]} />
                  <meshStandardMaterial
                    color={baseColor}
                    emissive={baseColor}
                    emissiveIntensity={selected ? 1.15 : 0.72}
                  />
                </mesh>
                {shape !== 'start_arch' && (
                  <mesh position={[0, 0, -hh + bt * 0.5]}>
                    <boxGeometry args={[0.24, hw * 2, bt]} />
                    <meshStandardMaterial
                      color={baseColor}
                      emissive={baseColor}
                      emissiveIntensity={selected ? 1.15 : 0.72}
                    />
                  </mesh>
                )}
              </>
            )}
          </group>
        </group>
      </group>
    </group>
  );
};

export const WorldEditor3DView: React.FC<WorldEditor3DViewProps> = ({
  activeArena,
  entityDefs,
  scenarios,
  activeScenario,
  onSelectScenario,
  onRefresh,
  onNextStage,
}) => {
  const [entities, setEntities] = useState<ScenarioEntity[]>([]);
  const [selectedId, setSelectedId] = useState<string>('');
  const [gizmoMode, setGizmoMode] = useState<'translate' | 'rotate'>('translate');
  const [clickPlaceDefId, setClickPlaceDefId] = useState<string>('');
  const [clickPlaceAglM, setClickPlaceAglM] = useState<number>(1.8);
  const [playAnimations, setPlayAnimations] = useState<boolean>(true);
  const [isDraggingGizmo, setIsDraggingGizmo] = useState<boolean>(false);
  const [wireframeMesh, setWireframeMesh] = useState<boolean>(false);
  const [lapCount, setLapCount] = useState<number>(3);
  const [saving, setSaving] = useState<boolean>(false);
  const [savedBanner, setSavedBanner] = useState<string>('');
  const [validationMap, setValidationMap] = useState<
    Record<string, { inside_geofence: boolean; agl_m: number; boundary_clearance_m: number }>
  >({});

  const selectedObjRef = useRef<THREE.Group | null>(null);

  useEffect(() => {
    if (!activeScenario) {
      setEntities([]);
      setSelectedId('');
      return;
    }
    setEntities(activeScenario.entities);
    setLapCount(activeScenario.rules?.lap_count ?? 3);
    if (activeScenario.entities.length > 0 && !selectedId) {
      setSelectedId(activeScenario.entities[0].instance_id);
    }
  }, [activeScenario?.scenario_id]);

  // Run C++ 2.5D Geofence & Terrain AGL validation whenever entities move
  useEffect(() => {
    if (!activeArena || entities.length === 0) {
      setValidationMap({});
      return;
    }
    let cancelled = false;
    gsdApi
      .validateScenarioEntities(activeArena.arena_id, entities)
      .then((res) => {
        if (cancelled) return;
        const m: Record<
          string,
          { inside_geofence: boolean; agl_m: number; boundary_clearance_m: number }
        > = {};
        for (const item of res.validation.entities) {
          m[item.instance_id] = item;
        }
        setValidationMap(m);
      })
      .catch(() => {});
    return () => {
      cancelled = true;
    };
  }, [activeArena?.arena_id, entities]);

  const defMap = useMemo(
    () => new Map(entityDefs.map((d) => [d.def_id, d])),
    [entityDefs]
  );

  const selectedEntity = useMemo(
    () => entities.find((e) => e.instance_id === selectedId) ?? null,
    [entities, selectedId]
  );

  const updateSelectedEntity = useCallback(
    (patch: Partial<ScenarioEntity>) => {
      setEntities((prev) =>
        prev.map((e) => (e.instance_id === selectedId ? { ...e, ...patch } : e))
      );
      setSavedBanner('');
    },
    [selectedId]
  );

  const spawnEntity = useCallback(
    (defId: string, posEnu: [number, number, number], elevated: boolean) => {
      const def = defMap.get(defId) ?? entityDefs[0];
      const nextSeq = entities.filter((e) => (defMap.get(e.def_id)?.category ?? 'gate') === 'gate').length;
      const animMode: AnimationMode = elevated
        ? 'floating_bob_and_breathe'
        : 'grounded_breathe';
      const newEnt: ScenarioEntity = {
        instance_id: `ent_${Date.now()}_${Math.floor(Math.random() * 999)}`,
        def_id: def?.def_id ?? 'gate.standard_2p5m',
        label: elevated
          ? `Gate ${nextSeq + 1} (Elevated ${posEnu[2].toFixed(1)}m)`
          : `Gate ${nextSeq + 1} (${def?.display_name.split(' ')[0] ?? 'Ground'})`,
        sequence_index: nextSeq,
        pos_enu_m: posEnu,
        quat_enu_xyzw: [0, 0, 0, 1],
        scale_xyz: [1, 1, 1],
        placement_mode: elevated ? 'free_3d' : 'ground_snap',
        animation_override: makeDefaultAnimationSpec(animMode, nextSeq),
        behaviors_override: {},
      };
      setEntities((prev) => [...prev, newEnt]);
      setSelectedId(newEnt.instance_id);
      setSavedBanner('');
    },
    [defMap, entityDefs, entities]
  );

  const handleSaveScenario = async () => {
    if (!activeArena) return;
    setSaving(true);
    try {
      const res = await gsdApi.upsertScenario({
        scenario_id: activeScenario?.scenario_id ?? '',
        arena_id: activeArena.arena_id,
        name: activeScenario?.name ?? `${activeArena.name} — Race Course`,
        scenario_type: 'race_v1',
        rules: {
          lap_count: lapCount,
          require_ordered_gates: true,
          countdown_seconds: 3,
        },
        entities,
      });
      setSavedBanner(`Saved ${res.scenario.entities.length} objects & exported arena_manifest.json`);
      await onRefresh();
    } finally {
      setSaving(false);
    }
  };

  const selectedAnim = useMemo(() => {
    if (!selectedEntity) return makeDefaultAnimationSpec('none', 0);
    const def = defMap.get(selectedEntity.def_id);
    return resolveEntityAnimationSpec(
      def?.default_animation,
      selectedEntity.animation_override,
      selectedEntity.sequence_index ?? 0
    );
  }, [selectedEntity, defMap]);

  const glbUrl = activeArena
    ? gsdApi.arenaMeshUrl(activeArena.arena_id, activeArena.scanned_glb_path)
    : '';

  const courseLinePoints = useMemo(() => {
    if (entities.length < 2) return [];
    const pts = entities.map((e) => e.pos_enu_m);
    return [...pts, pts[0]];
  }, [entities]);

  const selectedAngles = selectedEntity
    ? quatXyzwToYawPitchDeg(selectedEntity.quat_enu_xyzw)
    : { yawDeg: 0, pitchDeg: 0 };

  return (
    <div style={{ display: 'grid', gridTemplateColumns: '280px 1fr 350px', height: '100%', width: '100%' }}>
      {/* Left Column: Entity Library Palette & Course Order List */}
      <aside
        style={{
          background: 'var(--bg-panel)',
          borderRight: '1px solid var(--border-subtle)',
          padding: '0.95rem',
          overflowY: 'auto',
          display: 'flex',
          flexDirection: 'column',
          gap: '0.85rem',
        }}
      >
        <div>
          <h2 style={{ margin: 0, fontSize: '0.98rem' }}>Stage 4 — 3D World Editor</h2>
          <p style={{ margin: '0.2rem 0 0', fontSize: '0.75rem', color: 'var(--text-secondary)' }}>
            Place digital objects on terrain or high in 3D airspace (`ENU_meters`, +Z Up).
          </p>
        </div>

        <div className="field" style={{ marginBottom: 0 }}>
          <label htmlFor="editor-scenario-select">Active Scenario</label>
          <select
            id="editor-scenario-select"
            value={activeScenario?.scenario_id ?? ''}
            onChange={(e) => onSelectScenario(e.target.value)}
          >
            {scenarios.map((s) => (
              <option key={s.scenario_id} value={s.scenario_id}>
                {s.name}
              </option>
            ))}
          </select>
        </div>

        {/* Quick Spawn Buttons (Ground & High-Altitude 3D Airspace!) */}
        <div
          style={{
            padding: '0.7rem',
            borderRadius: '10px',
            background: 'var(--bg-input)',
            border: '1px solid var(--border-subtle)',
            display: 'flex',
            flexDirection: 'column',
            gap: '0.45rem',
          }}
        >
          <div style={{ fontSize: '0.75rem', fontWeight: 700, color: 'var(--text-secondary)' }}>
            Add Digital Objects (v1 Gates + v2 Library)
          </div>
          <button
            type="button"
            data-testid="add-ground-gate-btn"
            className="btn"
            style={{ justifyContent: 'flex-start' }}
            onClick={() =>
              spawnEntity(
                'gate.standard_2p5m',
                [12 + entities.length * 4.5, (entities.length % 2) * 3.5, 1.85],
                false
              )
            }
          >
            <Plus size={14} color="var(--accent-cyan)" /> Add Ground Race Gate
          </button>

          <button
            type="button"
            data-testid="add-elevated-gate-btn"
            className="btn btn-amber"
            style={{ justifyContent: 'flex-start' }}
            onClick={() =>
              spawnEntity(
                'gate.elevated_dive_ring',
                [16 + entities.length * 2.5, 8.0, 11.5],
                true
              )
            }
          >
            <ArrowUpFromLine size={14} /> Add High-3D Dive Gate (11.5m)
          </button>

          <button
            type="button"
            className="btn"
            style={{ justifyContent: 'flex-start', fontSize: '0.76rem' }}
            onClick={() => {
              setClickPlaceDefId((prev) =>
                prev === 'gate.standard_2p5m' ? '' : 'gate.standard_2p5m'
              );
            }}
          >
            <Box size={14} />
            {clickPlaceDefId
              ? `Click Mesh to Place (+${clickPlaceAglM}m AGL)`
              : 'Click-on-Mesh Placement Mode'}
          </button>
          {clickPlaceDefId && (
            <div className="field" style={{ marginBottom: 0 }}>
              <label htmlFor="click-agl">Spawn Height Above Mesh: {clickPlaceAglM.toFixed(1)} m</label>
              <input
                id="click-agl"
                type="range"
                min={1.5}
                max={18}
                step={0.5}
                value={clickPlaceAglM}
                onChange={(e) => setClickPlaceAglM(Number(e.target.value))}
              />
            </div>
          )}

          {/* v2 Entity Library Preview Badges */}
          <div style={{ fontSize: '0.7rem', color: 'var(--text-muted)', marginTop: '0.2rem' }}>
            v2 Library Blueprints Registered:{' '}
            {entityDefs
              .filter((d) => !d.v1_enabled)
              .map((d) => d.display_name.replace(' (v2 Preview)', ''))
              .join(' · ')}
          </div>
        </div>

        {/* Ordered Course Entities List */}
        <div style={{ display: 'flex', flexDirection: 'column', gap: '0.38rem', flex: 1 }}>
          <div style={{ fontSize: '0.75rem', fontWeight: 700, color: 'var(--text-secondary)' }}>
            Placed World Objects ({entities.length})
          </div>
          {entities.map((ent, idx) => {
            const val = validationMap[ent.instance_id];
            const oob = val && !val.inside_geofence;
            const isSel = ent.instance_id === selectedId;
            return (
              <div
                key={ent.instance_id}
                data-testid={`entity-item-${idx}`}
                onClick={() => setSelectedId(ent.instance_id)}
                style={{
                  padding: '0.5rem 0.65rem',
                  borderRadius: '8px',
                  cursor: 'pointer',
                  background: isSel ? 'var(--accent-cyan-dim)' : 'var(--bg-input)',
                  border: `1px solid ${
                    oob
                      ? 'var(--accent-danger)'
                      : isSel
                        ? 'var(--border-strong)'
                        : 'var(--border-subtle)'
                  }`,
                  fontSize: '0.78rem',
                  display: 'flex',
                  justifyContent: 'space-between',
                  alignItems: 'center',
                }}
              >
                <div>
                  <div style={{ fontWeight: 600 }}>
                    #{idx + 1} {ent.label}
                  </div>
                  <div className="mono" style={{ fontSize: '0.7rem', color: 'var(--text-muted)' }}>
                    ENU [{ent.pos_enu_m.map((v) => v.toFixed(1)).join(', ')}]m ·{' '}
                    {ent.placement_mode === 'free_3d' ? '3D AIR' : 'GROUND'}
                  </div>
                </div>
                {oob ? (
                  <AlertTriangle size={14} color="var(--accent-danger)" />
                ) : (
                  <CheckCircle2 size={13} color="var(--accent-emerald)" />
                )}
              </div>
            );
          })}
        </div>
      </aside>

      {/* Center Column: Interactive Z-Up ENU Three.js 3D World Viewport */}
      <div style={{ position: 'relative', height: '100%', width: '100%', background: '#050a12' }}>
        <WebGlErrorBoundary
          fallback={
            <div style={{ padding: '2rem', color: 'var(--text-secondary)' }}>
              <h3>3D Scene Schematic View (Headless / Software Fallback)</h3>
              <p>
                Loaded <span className="mono">{activeArena?.scanned_glb_path}</span> with{' '}
                {entities.length} placed 3D objects in <span className="mono">ENU_meters</span>.
                Use the left palette and right inspector to edit 3D coordinates and breathing animations.
              </p>
            </div>
          }
        >
          <Canvas
            camera={{ position: [-10, -18, 16], up: [0, 0, 1], fov: 55, near: 0.2, far: 600 }}
          >
            <color attach="background" args={['#060c16']} />
            <ambientLight intensity={0.65} />
            <directionalLight position={[30, -25, 45]} intensity={1.15} />
            <directionalLight position={[-20, 30, 25]} intensity={0.45} />

            {/* Launch Pad (0,0,0) ENU Origin Marker */}
            <group position={[0, 0, 0.04]}>
              <mesh>
                <ringGeometry args={[0.35, 0.95, 32]} />
                <meshBasicMaterial color="#26e878" side={THREE.DoubleSide} />
              </mesh>
            </group>

            {/* Reconstructed Arena .glb Mesh */}
            <ScannedArenaMesh
              glbUrl={glbUrl}
              wireframe={wireframeMesh}
              onSurfaceClick={
                clickPlaceDefId
                  ? (pt) => {
                      spawnEntity(
                        clickPlaceDefId,
                        [
                          Number(pt[0].toFixed(2)),
                          Number(pt[1].toFixed(2)),
                          Number((pt[2] + clickPlaceAglM).toFixed(2)),
                        ],
                        clickPlaceAglM >= 2.8
                      );
                      setClickPlaceDefId('');
                    }
                  : undefined
              }
            />

            {/* Ordered Race Course Spline Line */}
            {courseLinePoints.length >= 2 && (
              <Line
                points={courseLinePoints}
                color="#14f1d9"
                lineWidth={2}
                dashed
                dashSize={0.8}
                gapSize={0.4}
              />
            )}

            {/* Placed Ground & Elevated 3D Virtual Entities */}
            {entities.map((ent) => (
              <AnimatedVirtualEntity3D
                key={ent.instance_id}
                entity={ent}
                def={defMap.get(ent.def_id)}
                selected={ent.instance_id === selectedId}
                playAnimations={playAnimations}
                isDraggingGizmo={isDraggingGizmo}
                onSelect={() => setSelectedId(ent.instance_id)}
              />
            ))}

            {/* 6-DoF Transform Gizmo locked onto static canonical pose */}
            {selectedEntity && (
              <>
                <group
                  ref={selectedObjRef}
                  position={selectedEntity.pos_enu_m}
                  quaternion={
                    new THREE.Quaternion(
                      selectedEntity.quat_enu_xyzw[0],
                      selectedEntity.quat_enu_xyzw[1],
                      selectedEntity.quat_enu_xyzw[2],
                      selectedEntity.quat_enu_xyzw[3]
                    )
                  }
                />
                {selectedObjRef.current && (
                  <TransformControls
                    object={selectedObjRef.current}
                    mode={gizmoMode}
                    onMouseDown={() => setIsDraggingGizmo(true)}
                    onMouseUp={() => {
                      setIsDraggingGizmo(false);
                      const obj = selectedObjRef.current;
                      if (!obj) return;
                      updateSelectedEntity({
                        pos_enu_m: [
                          Number(obj.position.x.toFixed(2)),
                          Number(obj.position.y.toFixed(2)),
                          Number(obj.position.z.toFixed(2)),
                        ],
                        quat_enu_xyzw: [
                          obj.quaternion.x,
                          obj.quaternion.y,
                          obj.quaternion.z,
                          obj.quaternion.w,
                        ],
                        placement_mode: obj.position.z > 2.6 ? 'free_3d' : 'ground_snap',
                      });
                    }}
                  />
                )}
              </>
            )}

            <OrbitControls makeDefault enableDamping dampingFactor={0.08} />
          </Canvas>
        </WebGlErrorBoundary>

        {/* Top Floating 3D Gizmo & Animation Preview Toolbar */}
        <div
          style={{
            position: 'absolute',
            top: 14,
            left: 14,
            display: 'flex',
            gap: '0.45rem',
            background: 'rgba(9, 17, 29, 0.9)',
            padding: '0.45rem 0.65rem',
            borderRadius: '10px',
            border: '1px solid var(--border-subtle)',
          }}
        >
          <button
            type="button"
            className={`btn ${gizmoMode === 'translate' ? 'btn-primary' : ''}`}
            onClick={() => setGizmoMode('translate')}
          >
            <Move3d size={14} /> Move XYZ
          </button>
          <button
            type="button"
            className={`btn ${gizmoMode === 'rotate' ? 'btn-primary' : ''}`}
            onClick={() => setGizmoMode('rotate')}
          >
            <RotateCw size={14} /> Rotate 3D
          </button>
          <button
            type="button"
            data-testid="toggle-anim-preview-btn"
            className={`btn ${playAnimations ? 'btn-amber' : ''}`}
            onClick={() => setPlayAnimations((p) => !p)}
            title="Preview exposure-locked perceptual slip-masking breathing & bobbing animation"
          >
            {playAnimations ? <Pause size={14} /> : <Play size={14} />}
            {playAnimations ? 'Breathing Live' : 'Animations Paused'}
          </button>
          <button
            type="button"
            className="btn"
            onClick={() => setWireframeMesh((w) => !w)}
          >
            {wireframeMesh ? 'Solid Mesh' : 'Wireframe'}
          </button>
        </div>
      </div>

      {/* Right Column: 6-DoF Coordinate & Perceptual Slip-Masking Animation Inspector */}
      <aside
        style={{
          background: 'var(--bg-panel)',
          borderLeft: '1px solid var(--border-subtle)',
          padding: '1rem',
          overflowY: 'auto',
          display: 'flex',
          flexDirection: 'column',
          gap: '0.85rem',
        }}
      >
        {selectedEntity ? (
          <>
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
              <h3 style={{ margin: 0, fontSize: '0.96rem' }}>Object &amp; Animation Inspector</h3>
              <button
                type="button"
                className="btn btn-danger btn-icon"
                title="Delete Object"
                onClick={() => {
                  setEntities((prev) => prev.filter((e) => e.instance_id !== selectedId));
                  setSelectedId('');
                }}
              >
                <Trash2 size={15} />
              </button>
            </div>

            <div className="field" style={{ marginBottom: 0 }}>
              <label htmlFor="ent-label">Object Label</label>
              <input
                id="ent-label"
                value={selectedEntity.label}
                onChange={(e) => updateSelectedEntity({ label: e.target.value })}
              />
            </div>

            {/* 3D ENU Coordinates (Ground & High Airspace) */}
            <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr 1fr', gap: '0.45rem' }}>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="pos-east">East X (m)</label>
                <input
                  id="pos-east"
                  data-testid="inspector-pos-x"
                  type="number"
                  step="0.25"
                  value={selectedEntity.pos_enu_m[0]}
                  onChange={(e) =>
                    updateSelectedEntity({
                      pos_enu_m: [
                        Number(e.target.value),
                        selectedEntity.pos_enu_m[1],
                        selectedEntity.pos_enu_m[2],
                      ],
                    })
                  }
                />
              </div>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="pos-north">North Y (m)</label>
                <input
                  id="pos-north"
                  data-testid="inspector-pos-y"
                  type="number"
                  step="0.25"
                  value={selectedEntity.pos_enu_m[1]}
                  onChange={(e) =>
                    updateSelectedEntity({
                      pos_enu_m: [
                        selectedEntity.pos_enu_m[0],
                        Number(e.target.value),
                        selectedEntity.pos_enu_m[2],
                      ],
                    })
                  }
                />
              </div>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="pos-up">Up Z (m)</label>
                <input
                  id="pos-up"
                  data-testid="inspector-pos-z"
                  type="number"
                  step="0.25"
                  value={selectedEntity.pos_enu_m[2]}
                  onChange={(e) => {
                    const newZ = Number(e.target.value);
                    const elevated = newZ > 2.6;
                    updateSelectedEntity({
                      pos_enu_m: [
                        selectedEntity.pos_enu_m[0],
                        selectedEntity.pos_enu_m[1],
                        newZ,
                      ],
                      placement_mode: elevated ? 'free_3d' : 'ground_snap',
                    });
                  }}
                />
              </div>
            </div>

            {validationMap[selectedEntity.instance_id] && (
              <div className="mono" style={{ fontSize: '0.73rem', color: 'var(--text-secondary)' }}>
                AGL above terrain:{' '}
                <strong>{validationMap[selectedEntity.instance_id].agl_m.toFixed(2)} m</strong> ·
                Geofence clearance:{' '}
                <strong>
                  {validationMap[selectedEntity.instance_id].boundary_clearance_m.toFixed(1)} m
                </strong>
              </div>
            )}

            {/* Yaw & Dive Pitch Sliders */}
            <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.55rem' }}>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="ent-yaw">Yaw ({selectedAngles.yawDeg}°)</label>
                <input
                  id="ent-yaw"
                  type="range"
                  min={-180}
                  max={180}
                  step={2}
                  value={selectedAngles.yawDeg}
                  onChange={(e) =>
                    updateSelectedEntity({
                      quat_enu_xyzw: eulerDegToQuatXyzw(
                        Number(e.target.value),
                        selectedAngles.pitchDeg,
                        0
                      ),
                    })
                  }
                />
              </div>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="ent-pitch">3D Dive Pitch ({selectedAngles.pitchDeg}°)</label>
                <input
                  id="ent-pitch"
                  type="range"
                  min={-85}
                  max={85}
                  step={5}
                  value={selectedAngles.pitchDeg}
                  onChange={(e) =>
                    updateSelectedEntity({
                      quat_enu_xyzw: eulerDegToQuatXyzw(
                        selectedAngles.yawDeg,
                        Number(e.target.value),
                        0
                      ),
                    })
                  }
                />
              </div>
            </div>

            {/* Perceptual Slip-Masking Animation Inspector Card */}
            <div
              data-testid="animation-inspector-card"
              style={{
                padding: '0.75rem',
                borderRadius: '10px',
                background: 'var(--bg-input)',
                border: '1px solid var(--border-strong)',
                display: 'flex',
                flexDirection: 'column',
                gap: '0.55rem',
              }}
            >
              <div style={{ display: 'flex', alignItems: 'center', gap: '0.4rem', fontSize: '0.8rem', fontWeight: 700, color: 'var(--accent-cyan)' }}>
                <Sparkles size={15} /> Perceptual Slip-Masking Animation
              </div>
              <p style={{ margin: 0, fontSize: '0.72rem', color: 'var(--text-secondary)' }}>
                Evaluated deterministically at camera <span className="mono">t_exp_mid_us</span>. Masks sub-pixel slip while keeping race portal hitboxes fair.
              </p>

              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="anim-mode-select">Animation Preset</label>
                <select
                  id="anim-mode-select"
                  data-testid="anim-mode-select"
                  value={selectedAnim.mode}
                  onChange={(e) => {
                    const nextMode = e.target.value as AnimationMode;
                    updateSelectedEntity({
                      animation_override: makeDefaultAnimationSpec(
                        nextMode,
                        selectedEntity.sequence_index ?? 0
                      ),
                    });
                  }}
                >
                  <option value="grounded_breathe">
                    Ground-Safe Breathe (Δz ≥ 0, No Terrain Clip)
                  </option>
                  <option value="floating_bob_and_breathe">
                    Floating Bob &amp; Breathe (Mid-Air 3D)
                  </option>
                  <option value="spin_and_bob">Spin &amp; Bob (Pickups / Beacons)</option>
                  <option value="none">Static (Zero Motion)</option>
                </select>
              </div>

              {selectedAnim.mode !== 'none' && (
                <>
                  <div className="field" style={{ marginBottom: 0 }}>
                    <label htmlFor="anim-bob-amp">
                      Bob Amplitude: {(selectedAnim.bob_amp_m * 100).toFixed(1)} cm @{' '}
                      {selectedAnim.bob_freq_hz.toFixed(2)} Hz
                    </label>
                    <input
                      id="anim-bob-amp"
                      type="range"
                      min={0}
                      max={0.14}
                      step={0.005}
                      value={selectedAnim.bob_amp_m}
                      onChange={(e) =>
                        updateSelectedEntity({
                          animation_override: {
                            ...selectedAnim,
                            bob_amp_m: Number(e.target.value),
                          },
                        })
                      }
                    />
                  </div>
                  <div className="field" style={{ marginBottom: 0 }}>
                    <label htmlFor="anim-scale-amp">
                      Aperture Breathing: ±{(selectedAnim.scale_amp_ratio * 100).toFixed(1)}%
                    </label>
                    <input
                      id="anim-scale-amp"
                      type="range"
                      min={0}
                      max={0.08}
                      step={0.005}
                      value={selectedAnim.scale_amp_ratio}
                      onChange={(e) =>
                        updateSelectedEntity({
                          animation_override: {
                            ...selectedAnim,
                            scale_amp_ratio: Number(e.target.value),
                          },
                        })
                      }
                    />
                  </div>
                </>
              )}
            </div>
          </>
        ) : (
          <div style={{ color: 'var(--text-muted)', fontSize: '0.82rem' }}>
            Select a gate or spawn a new object from the left palette to inspect 3D coordinates and breathing animation.
          </div>
        )}

        {/* Course Rules & Save Footer */}
        <div style={{ marginTop: 'auto', paddingTop: '0.75rem', borderTop: '1px solid var(--border-subtle)', display: 'flex', flexDirection: 'column', gap: '0.55rem' }}>
          <div className="field" style={{ marginBottom: 0 }}>
            <label htmlFor="race-laps-input">Scenario Race Laps</label>
            <input
              id="race-laps-input"
              type="number"
              min={1}
              max={25}
              value={lapCount}
              onChange={(e) => setLapCount(Math.max(1, Number(e.target.value)))}
            />
          </div>

          {savedBanner && (
            <div data-testid="scenario-saved-banner" style={{ fontSize: '0.75rem', color: 'var(--accent-emerald)' }}>
              ✓ {savedBanner}
            </div>
          )}

          <button
            type="button"
            data-testid="save-scenario-btn"
            className="btn"
            disabled={saving}
            onClick={handleSaveScenario}
          >
            <Save size={15} /> {saving ? 'Saving...' : 'Save Course & Manifest'}
          </button>

          <button
            type="button"
            data-testid="next-to-race-btn"
            className="btn btn-primary"
            onClick={async () => {
              await handleSaveScenario();
              onNextStage();
            }}
          >
            Proceed to Event &amp; Race Control <ArrowRight size={15} />
          </button>
        </div>
      </aside>
    </div>
  );
};
