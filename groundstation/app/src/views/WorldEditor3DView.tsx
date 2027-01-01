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
  Layers,
  FolderPlus,
  Repeat,
  ArrowUp,
  ArrowDown,
  ShieldCheck,
  Compass,
  Copy,
  FilePlus2,
  MapPin,
} from 'lucide-react';
import type {
  AnimationMode,
  ArenaEntry,
  AssetParamField,
  BattleArenaGameModeConfig,
  CourseViolationPolicy,
  EntityDefinition,
  FreeFlightGameModeConfig,
  ModeValidationReport,
  OrbitReturnHint,
  PolymorphicGameModeType,
  PortalDirection,
  PortalPassageSpec,
  PrefabTemplate,
  RaceGameModeConfig,
  ScenarioEntity,
  ScenarioEntry,
  ScenarioGameModeConfig,
} from '../types/groundstation';
import { gsdApi } from '../lib/api';
import { ModalDialog } from '../components/ModalDialog';
import {
  evaluateEntityAnimationAtSeconds,
  makeDefaultAnimationSpec,
  resolveEntityAnimationSpec,
} from '../lib/entityAnimation';
import {
  buildPreviewMeshQueryParams,
  cloneScenarioEntitiesAndMode,
  DecodedWlm1PreviewMesh,
  hexToRgbTuple,
  parseWlm1PreviewMesh,
  pickMostRecentScannedArena,
  ResolvedEditorSceneNode,
  resolveEditorSceneGraph,
  rgbTupleToHex,
  suggestScenarioName,
  synthesizeInitialGameMode,
} from '../lib/wlm1MeshLoader';

interface WorldEditor3DViewProps {
  arenas?: ArenaEntry[];
  activeArena: ArenaEntry | null;
  onSelectArena?: (arenaId: string, preferredScenarioId?: string) => void;
  entityDefs: EntityDefinition[];
  scenarios: ScenarioEntry[];
  allScenarios?: ScenarioEntry[];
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

function eulerDegToQuatXyzw(
  yawDeg: number,
  pitchDeg: number,
  rollDeg: number
): [number, number, number, number] {
  const e = new THREE.Euler(
    (rollDeg * Math.PI) / 180,
    (pitchDeg * Math.PI) / 180,
    (yawDeg * Math.PI) / 180,
    'ZYX'
  );
  const q = new THREE.Quaternion().setFromEuler(e);
  return [q.x, q.y, q.z, q.w];
}

function quatXyzwToYawPitchDeg(qArr: [number, number, number, number]): {
  yawDeg: number;
  pitchDeg: number;
} {
  const q = new THREE.Quaternion(qArr[0], qArr[1], qArr[2], qArr[3]).normalize();
  const e = new THREE.Euler().setFromQuaternion(q, 'ZYX');
  return {
    yawDeg: Math.round((e.z * 180) / Math.PI),
    pitchDeg: Math.round((e.y * 180) / Math.PI),
  };
}

// Shared in-memory cache of decoded C++ "WLM1" procedural preview meshes
const wlm1MeshCache = new Map<string, Promise<DecodedWlm1PreviewMesh>>();

function fetchCachedWlm1Mesh(
  defId: string,
  queryParams: Record<string, string | number>
): Promise<DecodedWlm1PreviewMesh> {
  const key = `${defId}?${JSON.stringify(queryParams)}`;
  const hit = wlm1MeshCache.get(key);
  if (hit) return hit;
  const p = gsdApi
    .fetchAssetPreviewMeshWlm1(defId, queryParams)
    .then((buf) => parseWlm1PreviewMesh(buf))
    .catch((err) => {
      wlm1MeshCache.delete(key);
      throw err;
    });
  wlm1MeshCache.set(key, p);
  return p;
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
            const posAttr = mesh.geometry.getAttribute('position');
            if (posAttr && !mesh.geometry.getAttribute('color')) {
              const colors = new Float32Array(posAttr.count * 3);
              for (let i = 0; i < posAttr.count; i++) {
                const z = posAttr.getZ(i);
                const t = Math.max(0, Math.min(1, z / 7.0));
                colors[i * 3 + 0] = 0.11 + 0.21 * t;
                colors[i * 3 + 1] = 0.20 + 0.30 * t;
                colors[i * 3 + 2] = 0.26 + 0.34 * t;
              }
              mesh.geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
            }
            mesh.material = new THREE.MeshStandardMaterial({
              vertexColors: true,
              roughness: 0.75,
              metalness: 0.14,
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
    return (
      <mesh position={[15, 5, 0]} onClick={handleClick}>
        <planeGeometry args={[80, 80, 20, 20]} />
        <meshStandardMaterial color="#101e2e" wireframe={wireframe} />
      </mesh>
    );
  }

  return <primitive object={sceneGroup} onClick={handleClick} />;
};

/**
 * Renders an exact C++ `AssetCatalog` procedural mesh streamed in `"WLM1"` binary format
 * (matte-black anodized U-channel cowls, recessed HDR neon emitter channels, pure-additive
 * ground light spill, and canonical collider wireframe), with zero duplicated TypeScript geometry.
 */
const SharedCatalogNode3D: React.FC<{
  resolvedNode: ResolvedEditorSceneNode;
  def: EntityDefinition | undefined;
  selected: boolean;
  playAnimations: boolean;
  isDraggingGizmo: boolean;
  showColliders: boolean;
  hdrPowerGain: number;
  reversePortalArrow: boolean;
  courseNeonHueRgb?: [number, number, number];
  onSelect: () => void;
}> = ({
  resolvedNode,
  def,
  selected,
  playAnimations,
  isDraggingGizmo,
  showColliders,
  hdrPowerGain,
  reversePortalArrow,
  courseNeonHueRgb,
  onSelect,
}) => {
  const { entity, isGroup, worldPosEnu, worldQuatXyzw } = resolvedNode;
  const visualGroupRef = useRef<THREE.Group | null>(null);
  const frameScaleRef = useRef<THREE.Group | null>(null);
  const [wlm1Mesh, setWlm1Mesh] = useState<DecodedWlm1PreviewMesh | null>(null);

  const queryParams = useMemo(() => {
    if (isGroup) return null;
    // Note: worldScaleXyz combines entity.scale_xyz and any parent group scale
    const proxyEnt: ScenarioEntity = {
      ...entity,
      scale_xyz: resolvedNode.worldScaleXyz,
    };
    return buildPreviewMeshQueryParams(proxyEnt, hdrPowerGain, courseNeonHueRgb);
  }, [
    isGroup,
    entity.def_id,
    entity.param_overrides,
    resolvedNode.worldScaleXyz[0],
    resolvedNode.worldScaleXyz[1],
    resolvedNode.worldScaleXyz[2],
    hdrPowerGain,
    courseNeonHueRgb?.[0],
    courseNeonHueRgb?.[1],
    courseNeonHueRgb?.[2],
  ]);

  useEffect(() => {
    if (isGroup || !queryParams) {
      setWlm1Mesh(null);
      return;
    }
    let cancelled = false;
    fetchCachedWlm1Mesh(entity.def_id, queryParams)
      .then((decoded) => {
        if (!cancelled) setWlm1Mesh(decoded);
      })
      .catch(() => {
        if (!cancelled) setWlm1Mesh(null);
      });
    return () => {
      cancelled = true;
    };
  }, [isGroup, entity.def_id, queryParams]);

  const geometries = useMemo(() => {
    if (!wlm1Mesh) return null;
    const buildTriGeo = (positions: Float32Array, colors: Float32Array) => {
      if (positions.length === 0) return null;
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(positions, 3));
      g.setAttribute('color', new THREE.BufferAttribute(colors, 3));
      g.computeBoundingSphere();
      return g;
    };
    let colGeo: THREE.BufferGeometry | null = null;
    if (wlm1Mesh.colliderLinePositions.length > 0) {
      colGeo = new THREE.BufferGeometry();
      colGeo.setAttribute(
        'position',
        new THREE.BufferAttribute(wlm1Mesh.colliderLinePositions, 3)
      );
    }
    return {
      opaque: buildTriGeo(wlm1Mesh.opaque.positions, wlm1Mesh.opaque.colors),
      translucent: buildTriGeo(wlm1Mesh.translucent.positions, wlm1Mesh.translucent.colors),
      additive: buildTriGeo(wlm1Mesh.additiveSpill.positions, wlm1Mesh.additiveSpill.colors),
      collider: colGeo,
    };
  }, [wlm1Mesh]);

  useEffect(() => {
    return () => {
      geometries?.opaque?.dispose();
      geometries?.translucent?.dispose();
      geometries?.additive?.dispose();
      geometries?.collider?.dispose();
    };
  }, [geometries]);

  const seq = entity.sequence_index ?? 0;
  const hh =
    ((entity.param_overrides?.half_height_m as number | undefined) ??
      def?.mesh_source.half_height_m ??
      1.55) * resolvedNode.worldScaleXyz[2];
  const animSpec = useMemo(
    () => resolveEntityAnimationSpec(def?.default_animation, entity.animation_override, seq),
    [def?.default_animation, entity.animation_override, seq]
  );

  useFrame(({ clock }) => {
    if (!visualGroupRef.current || !frameScaleRef.current) return;
    if (isGroup || !playAnimations || (selected && isDraggingGizmo)) {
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
    () => new THREE.Quaternion(worldQuatXyzw[0], worldQuatXyzw[1], worldQuatXyzw[2], worldQuatXyzw[3]),
    [worldQuatXyzw[0], worldQuatXyzw[1], worldQuatXyzw[2], worldQuatXyzw[3]]
  );

  if (isGroup) {
    return (
      <group
        position={worldPosEnu}
        quaternion={quat}
        onClick={(e) => {
          e.stopPropagation();
          onSelect();
        }}
      >
        <mesh>
          <octahedronGeometry args={[0.38, 0]} />
          <meshBasicMaterial
            color={selected ? '#14f1d9' : '#a855f7'}
            wireframe
          />
        </mesh>
      </group>
    );
  }

  const isElevated = worldPosEnu[2] > 2.6 || entity.placement_mode === 'free_3d';
  const arrowDir = reversePortalArrow ? -1 : 1;

  return (
    <group>
      {/* Vertical Altitude Drop-Stem & Ground Shadow Ring for Elevated 3D Placement */}
      {isElevated && (
        <group>
          <Line
            points={[
              [worldPosEnu[0], worldPosEnu[1], 0.05],
              [worldPosEnu[0], worldPosEnu[1], worldPosEnu[2]],
            ]}
            color={selected ? '#14f1d9' : '#ffb020'}
            lineWidth={1.4}
            dashed
            dashSize={0.4}
            gapSize={0.25}
          />
          <mesh position={[worldPosEnu[0], worldPosEnu[1], 0.06]}>
            <ringGeometry args={[0.5, 0.7, 24]} />
            <meshBasicMaterial
              color={selected ? '#14f1d9' : '#ffb020'}
              transparent
              opacity={0.7}
              side={THREE.DoubleSide}
            />
          </mesh>
        </group>
      )}

      {/* Canonical World Pose Anchor */}
      <group
        position={worldPosEnu}
        quaternion={quat}
        onClick={(e) => {
          e.stopPropagation();
          onSelect();
        }}
      >
        {/* Active Portal Traversal Normal Arrow (+X forward or -X reverse) */}
        {(def?.capabilities?.includes('portal_traverse') || def?.category === 'gate') && (
          <Line
            points={[
              [-1.0 * arrowDir, 0, 0],
              [1.35 * arrowDir, 0, 0],
              [1.0 * arrowDir, 0.25, 0],
            ]}
            color={reversePortalArrow ? '#ffb020' : selected ? '#ffffff' : '#26e878'}
            lineWidth={2}
          />
        )}

        <group ref={visualGroupRef}>
          <group ref={frameScaleRef}>
            {geometries ? (
              <>
                {geometries.opaque && (
                  <mesh geometry={geometries.opaque}>
                    <meshBasicMaterial vertexColors side={THREE.DoubleSide} />
                  </mesh>
                )}
                {geometries.translucent && (
                  <mesh geometry={geometries.translucent}>
                    <meshBasicMaterial
                      vertexColors
                      transparent
                      opacity={0.86}
                      depthWrite={false}
                      side={THREE.DoubleSide}
                    />
                  </mesh>
                )}
                {geometries.additive && (
                  <mesh geometry={geometries.additive}>
                    <meshBasicMaterial
                      vertexColors
                      transparent
                      opacity={0.92}
                      blending={THREE.AdditiveBlending}
                      depthWrite={false}
                      side={THREE.DoubleSide}
                    />
                  </mesh>
                )}
                {(showColliders || selected) && geometries.collider && (
                  <lineSegments geometry={geometries.collider}>
                    <lineBasicMaterial
                      color={selected ? '#ffffff' : '#26e878'}
                      transparent
                      opacity={selected ? 0.72 : 0.4}
                    />
                  </lineSegments>
                )}
              </>
            ) : (
              /* Lightweight wireframe placeholder while initial WLM1 binary streams */
              <mesh>
                <boxGeometry args={[0.36, 2.2, 2.2]} />
                <meshBasicMaterial color="#14f1d9" wireframe />
              </mesh>
            )}
          </group>
        </group>
      </group>
    </group>
  );
};

export const WorldEditor3DView: React.FC<WorldEditor3DViewProps> = ({
  arenas,
  activeArena,
  onSelectArena,
  entityDefs,
  scenarios,
  allScenarios,
  activeScenario,
  onSelectScenario,
  onRefresh,
  onNextStage,
}) => {
  const effectiveArenas = useMemo(
    () => (arenas && arenas.length > 0 ? arenas : activeArena ? [activeArena] : []),
    [arenas, activeArena]
  );
  const effectiveAllScenarios = allScenarios ?? scenarios;

  const [catalogDefs, setCatalogDefs] = useState<EntityDefinition[]>([]);
  const [prefabs, setPrefabs] = useState<PrefabTemplate[]>([]);
  const [entities, setEntities] = useState<ScenarioEntity[]>([]);
  const [scenarioName, setScenarioName] = useState<string>('Race Course');
  const [gameMode, setGameMode] = useState<ScenarioGameModeConfig>(() =>
    synthesizeInitialGameMode(null, [], new Map())
  );
  const [selectedId, setSelectedId] = useState<string>('');
  const [selectedSpawnDefId, setSelectedSpawnDefId] = useState<string>('gate.precision_aperture');
  const [selectedPrefabId, setSelectedPrefabId] = useState<string>('prefab.race_start_complex');
  const [gizmoMode, setGizmoMode] = useState<'translate' | 'rotate'>('translate');
  const [clickPlaceDefId, setClickPlaceDefId] = useState<string>('');
  const [clickPlaceAglM, setClickPlaceAglM] = useState<number>(1.8);
  const [playAnimations, setPlayAnimations] = useState<boolean>(true);
  const [showColliders, setShowColliders] = useState<boolean>(false);
  const [isDraggingGizmo, setIsDraggingGizmo] = useState<boolean>(false);
  const [wireframeMesh, setWireframeMesh] = useState<boolean>(false);
  const [saving, setSaving] = useState<boolean>(false);
  const [savedBanner, setSavedBanner] = useState<string>('');
  const [validationMap, setValidationMap] = useState<
    Record<string, { inside_geofence: boolean; agl_m: number; boundary_clearance_m: number }>
  >({});
  const [modeValidation, setModeValidation] = useState<ModeValidationReport | null>(null);

  // "Create New Scenario" & "Delete Scenario" modal state
  const [newModalOpen, setNewModalOpen] = useState<boolean>(false);
  const [newScenArenaId, setNewScenArenaId] = useState<string>('');
  const [newScenMode, setNewScenMode] = useState<PolymorphicGameModeType>('race');
  const [newScenName, setNewScenName] = useState<string>('');
  const [newScenNameDirty, setNewScenNameDirty] = useState<boolean>(false);
  const [newScenCloneObjects, setNewScenCloneObjects] = useState<boolean>(false);
  const [newScenBusy, setNewScenBusy] = useState<boolean>(false);
  const [newScenError, setNewScenError] = useState<string>('');
  const [deleteConfirmOpen, setDeleteConfirmOpen] = useState<boolean>(false);

  const selectedObjRef = useRef<THREE.Group | null>(null);

  // Fetch shared C++ AssetCatalog (blueprints + compound prefabs + game mode schemas)
  useEffect(() => {
    let cancelled = false;
    gsdApi
      .getAssetCatalog()
      .then((res) => {
        if (cancelled) return;
        setCatalogDefs(res.blueprints ?? []);
        setPrefabs(res.prefabs ?? []);
        if (res.prefabs?.length && !selectedPrefabId) {
          setSelectedPrefabId(res.prefabs[0].prefab_id);
        }
      })
      .catch(() => {});
    return () => {
      cancelled = true;
    };
  }, []);

  const mergedDefs = useMemo(
    () => (catalogDefs.length > 0 ? catalogDefs : entityDefs),
    [catalogDefs, entityDefs]
  );

  const defMap = useMemo(() => {
    const m = new Map<string, EntityDefinition>();
    for (const d of entityDefs) m.set(d.def_id, d);
    for (const d of catalogDefs) m.set(d.def_id, d);
    return m;
  }, [entityDefs, catalogDefs]);

  useEffect(() => {
    if (!activeScenario) {
      setEntities([]);
      setSelectedId('');
      setScenarioName(
        suggestScenarioName(activeArena?.name ?? 'Field Arena', 'race', scenarios.length)
      );
      setGameMode(synthesizeInitialGameMode(null, [], defMap));
      return;
    }
    setEntities(activeScenario.entities);
    setScenarioName(activeScenario.name);
    setGameMode(synthesizeInitialGameMode(activeScenario, activeScenario.entities, defMap));
    if (activeScenario.entities.length > 0) {
      setSelectedId((prev) =>
        activeScenario.entities.some((e) => e.instance_id === prev)
          ? prev
          : activeScenario.entities[0].instance_id
      );
    } else {
      setSelectedId('');
    }
  }, [activeScenario?.scenario_id, activeArena?.arena_id]);

  // Run C++ 2.5D Geofence, Terrain AGL & Polymorphic Game-Mode Validation
  useEffect(() => {
    if (!activeArena) {
      setValidationMap({});
      setModeValidation(null);
      return;
    }
    let cancelled = false;
    gsdApi
      .validateScenarioEntities(activeArena.arena_id, entities, {
        scenario_type: gameMode.mode_type,
        game_mode: gameMode,
      })
      .then((res) => {
        if (cancelled) return;
        const m: Record<
          string,
          { inside_geofence: boolean; agl_m: number; boundary_clearance_m: number }
        > = {};
        for (const item of res.validation.entities ?? []) {
          m[item.instance_id] = item;
        }
        setValidationMap(m);
        setModeValidation(res.mode_validation ?? res.validation.mode_validation ?? null);
      })
      .catch(() => {});
    return () => {
      cancelled = true;
    };
  }, [activeArena?.arena_id, entities, gameMode]);

  const resolvedNodes = useMemo(() => resolveEditorSceneGraph(entities), [entities]);
  const resolvedById = useMemo(
    () => new Map(resolvedNodes.map((n) => [n.entity.instance_id, n])),
    [resolvedNodes]
  );

  const selectedEntity = useMemo(
    () => entities.find((e) => e.instance_id === selectedId) ?? null,
    [entities, selectedId]
  );
  const selectedResolved = selectedEntity ? resolvedById.get(selectedEntity.instance_id) ?? null : null;

  const portalCapableNodes = useMemo(
    () =>
      entities.filter((e) => {
        if (e.node_kind === 'group') return false;
        const d = defMap.get(e.def_id);
        return d?.capabilities?.includes('portal_traverse') || (d?.category ?? 'gate') === 'gate';
      }),
    [entities, defMap]
  );

  const groupNodes = useMemo(
    () => entities.filter((e) => e.node_kind === 'group'),
    [entities]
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

  const appendGateToActiveRaceModeIfApplicable = useCallback((newGateId: string) => {
    setGameMode((prev) => {
      if (prev.mode_type !== 'race' && prev.mode_type !== 'time_trial') return prev;
      const rm = structuredClone(prev) as RaceGameModeConfig;
      const wasSharedStartFinish =
        !rm.start_passage.gate_node_id ||
        (rm.finish_passage.gate_node_id === rm.start_passage.gate_node_id &&
          rm.finish_passage.direction === rm.start_passage.direction);

      if (!rm.start_passage.gate_node_id) {
        rm.start_passage = {
          gate_node_id: newGateId,
          direction: 'forward',
          orbit_hint: 'auto',
          passage_label: 'Start',
        };
        rm.finish_passage = {
          gate_node_id: newGateId,
          direction: 'forward',
          orbit_hint: 'auto',
          passage_label: 'Finish',
        };
      } else {
        rm.checkpoint_passages = [
          ...rm.checkpoint_passages,
          { gate_node_id: newGateId, direction: 'forward', orbit_hint: 'auto' },
        ];
        if (wasSharedStartFinish && rm.topology === 'closed_circuit') {
          rm.finish_passage = {
            ...rm.start_passage,
            passage_label: 'Finish',
          };
        } else if (!rm.finish_passage.gate_node_id) {
          rm.finish_passage = {
            gate_node_id: newGateId,
            direction: 'forward',
            orbit_hint: 'auto',
            passage_label: 'Finish',
          };
        }
      }
      return rm;
    });
  }, []);

  const spawnEntity = useCallback(
    (defId: string, posEnu: [number, number, number], elevated: boolean, parentId = '') => {
      const def = defMap.get(defId) ?? mergedDefs[0];
      const isPortal =
        def?.capabilities?.includes('portal_traverse') || (def?.category ?? 'gate') === 'gate';
      const nextSeq = isPortal ? portalCapableNodes.length : null;
      const animMode: AnimationMode =
        def?.category === 'pickup'
          ? 'spin_and_bob'
          : elevated
            ? 'floating_bob_and_breathe'
            : 'grounded_breathe';
      const baseName = def?.display_name ?? 'Object';
      const newEnt: ScenarioEntity = {
        instance_id: `ent_${Date.now()}_${Math.floor(Math.random() * 999)}`,
        parent_id: parentId,
        node_kind: 'asset',
        def_id: def?.def_id ?? 'gate.precision_aperture',
        label: isPortal
          ? `Gate ${(nextSeq ?? 0) + 1} (${elevated ? `Elevated ${posEnu[2].toFixed(1)}m` : baseName.split(' ')[0]})`
          : `${baseName}`,
        sequence_index: nextSeq,
        pos_enu_m: posEnu,
        quat_enu_xyzw: [0, 0, 0, 1],
        scale_xyz: [1, 1, 1],
        placement_mode: elevated ? 'free_3d' : 'ground_snap',
        param_overrides: {},
        animation_override: makeDefaultAnimationSpec(animMode, nextSeq ?? 0),
        behaviors_override: {},
      };
      setEntities((prev) => [...prev, newEnt]);
      setSelectedId(newEnt.instance_id);
      if (isPortal) {
        appendGateToActiveRaceModeIfApplicable(newEnt.instance_id);
      } else if (def?.capabilities?.includes('proximity_trigger')) {
        setGameMode((prev) => {
          if (prev.mode_type === 'battle_arena') {
            return {
              ...prev,
              pickup_spawners: [
                ...prev.pickup_spawners,
                { node_id: newEnt.instance_id, cooldown_s: 10 },
              ],
            };
          }
          return prev;
        });
      } else if (def?.capabilities?.includes('volume_zone')) {
        setGameMode((prev) => {
          if (prev.mode_type === 'battle_arena') {
            return {
              ...prev,
              capture_zones: [
                ...prev.capture_zones,
                { node_id: newEnt.instance_id, points_per_second: 1.0 },
              ],
            };
          }
          return prev;
        });
      }
      setSavedBanner('');
    },
    [defMap, mergedDefs, portalCapableNodes.length, appendGateToActiveRaceModeIfApplicable]
  );

  const handleSpawnGroup = useCallback(() => {
    const grp: ScenarioEntity = {
      instance_id: `grp_${Date.now()}_${Math.floor(Math.random() * 999)}`,
      parent_id: '',
      node_kind: 'group',
      def_id: 'group.transform',
      label: `Sector Group ${groupNodes.length + 1}`,
      sequence_index: null,
      pos_enu_m: [14, 0, 0],
      quat_enu_xyzw: [0, 0, 0, 1],
      scale_xyz: [1, 1, 1],
      placement_mode: 'free_3d',
      param_overrides: {},
      animation_override: makeDefaultAnimationSpec('none', 0),
      behaviors_override: {},
    };
    setEntities((prev) => [...prev, grp]);
    setSelectedId(grp.instance_id);
    setSavedBanner('');
  }, [groupNodes.length]);

  const handleInstantiatePrefab = useCallback(async () => {
    if (!selectedPrefabId) return;
    try {
      const res = await gsdApi.instantiatePrefab(selectedPrefabId, [16 + entities.length * 1.5, 4, 0]);
      setEntities((prev) => [...prev, ...res.entities]);
      if (res.entities[0]) {
        setSelectedId(res.entities[0].instance_id);
      }
      // Auto-bind any portals inside the spawned prefab into Race/Time Trial course!
      for (const n of res.entities) {
        if (n.node_kind !== 'group') {
          const d = defMap.get(n.def_id);
          if (d?.capabilities?.includes('portal_traverse') || d?.category === 'gate') {
            appendGateToActiveRaceModeIfApplicable(n.instance_id);
          }
        }
      }
      setSavedBanner('');
    } catch {
      // ignore if offline
    }
  }, [selectedPrefabId, entities.length, defMap, appendGateToActiveRaceModeIfApplicable]);

  const handleSwitchGameMode = useCallback(
    (nextType: PolymorphicGameModeType) => {
      const syntheticScenario: ScenarioEntry = {
        scenario_id: activeScenario?.scenario_id ?? '',
        arena_id: activeArena?.arena_id ?? '',
        name: scenarioName,
        scenario_type: nextType,
        rules: {
          lap_count:
            gameMode.mode_type === 'race' || gameMode.mode_type === 'time_trial'
              ? gameMode.lap_count
              : 3,
          require_ordered_gates: true,
          countdown_seconds: 3,
        },
        entities,
      };
      setGameMode(synthesizeInitialGameMode(syntheticScenario, entities, defMap));
      setSavedBanner('');
    },
    [activeScenario?.scenario_id, activeArena?.arena_id, scenarioName, gameMode, entities, defMap]
  );

  const handleDeleteNode = useCallback(
    (targetId: string) => {
      const removedIds = new Set<string>([targetId]);
      let added = true;
      while (added) {
        added = false;
        for (const e of entities) {
          if (e.parent_id && removedIds.has(e.parent_id) && !removedIds.has(e.instance_id)) {
            removedIds.add(e.instance_id);
            added = true;
          }
        }
      }
      setEntities((prev) => prev.filter((e) => !removedIds.has(e.instance_id)));
      if (removedIds.has(selectedId)) setSelectedId('');
      setGameMode((prev) => {
        if (prev.mode_type === 'race' || prev.mode_type === 'time_trial') {
          const rm = structuredClone(prev) as RaceGameModeConfig;
          rm.checkpoint_passages = rm.checkpoint_passages.filter(
            (p) => !removedIds.has(p.gate_node_id)
          );
          if (removedIds.has(rm.start_passage.gate_node_id)) rm.start_passage.gate_node_id = '';
          if (removedIds.has(rm.finish_passage.gate_node_id)) rm.finish_passage.gate_node_id = '';
          return rm;
        }
        if (prev.mode_type === 'battle_arena') {
          return {
            ...prev,
            pickup_spawners: prev.pickup_spawners.filter((p) => !removedIds.has(p.node_id)),
            capture_zones: prev.capture_zones.filter((z) => !removedIds.has(z.node_id)),
          };
        }
        return prev;
      });
      setSavedBanner('');
    },
    [entities, selectedId]
  );

  const handleSaveScenario = async () => {
    if (!activeArena) return;
    setSaving(true);
    try {
      const wasUnsavedNew = !activeScenario?.scenario_id;
      const lapCount =
        gameMode.mode_type === 'race' || gameMode.mode_type === 'time_trial'
          ? gameMode.lap_count
          : 1;
      const res = await gsdApi.upsertScenario({
        scenario_id: activeScenario?.scenario_id ?? '',
        arena_id: activeArena.arena_id,
        name: scenarioName || `${activeArena.name} — Scenario`,
        scenario_type: gameMode.mode_type,
        game_mode: gameMode,
        rules: {
          lap_count: lapCount,
          require_ordered_gates:
            gameMode.mode_type === 'race' || gameMode.mode_type === 'time_trial',
          countdown_seconds:
            gameMode.mode_type === 'race' || gameMode.mode_type === 'time_trial'
              ? gameMode.countdown_seconds
              : 3,
        },
        entities,
      });
      setSavedBanner(
        `Saved ${res.scenario.entities.length} nodes (${gameMode.mode_type}) & exported scenario manifest`
      );
      await onRefresh();
      if (wasUnsavedNew) {
        onSelectScenario(res.scenario.scenario_id);
      }
    } finally {
      setSaving(false);
    }
  };

  const openCreateScenarioModal = useCallback(
    (duplicateCurrent: boolean) => {
      // Pre-populate with the most recent scanned arena (or current arena when duplicating)
      const mostRecentScan = pickMostRecentScannedArena(effectiveArenas);
      const defaultArena = duplicateCurrent
        ? (activeArena ?? mostRecentScan ?? effectiveArenas[0] ?? null)
        : (mostRecentScan ?? activeArena ?? effectiveArenas[0] ?? null);
      const defaultArenaId = defaultArena?.arena_id ?? '';
      const defaultMode: PolymorphicGameModeType = duplicateCurrent
        ? gameMode.mode_type
        : 'race';
      const countForArena = effectiveAllScenarios.filter(
        (s) => s.arena_id === defaultArenaId
      ).length;

      setNewScenArenaId(defaultArenaId);
      setNewScenMode(defaultMode);
      setNewScenCloneObjects(duplicateCurrent && entities.length > 0);
      setNewScenNameDirty(false);
      setNewScenName(
        duplicateCurrent && activeScenario
          ? `${activeScenario.name} (Copy)`
          : suggestScenarioName(defaultArena?.name ?? 'Field Arena', defaultMode, countForArena)
      );
      setNewScenError('');
      setNewModalOpen(true);
    },
    [
      effectiveArenas,
      activeArena,
      gameMode.mode_type,
      effectiveAllScenarios,
      entities.length,
      activeScenario,
    ]
  );

  const handleCreateScenarioSubmit = async (e: React.FormEvent) => {
    e.preventDefault();
    if (!newScenArenaId) {
      setNewScenError('Select a scanned world / arena first.');
      return;
    }
    const trimmedName = newScenName.trim();
    if (!trimmedName) {
      setNewScenError('Enter a name for the new scenario.');
      return;
    }

    setNewScenBusy(true);
    setNewScenError('');
    try {
      const initPayload = newScenCloneObjects
        ? cloneScenarioEntitiesAndMode(entities, gameMode, newScenMode, defMap)
        : cloneScenarioEntitiesAndMode([], null, newScenMode, defMap);

      const lapCount =
        initPayload.gameMode.mode_type === 'race' ||
        initPayload.gameMode.mode_type === 'time_trial'
          ? initPayload.gameMode.lap_count
          : 1;

      const res = await gsdApi.upsertScenario({
        scenario_id: '',
        arena_id: newScenArenaId,
        name: trimmedName,
        scenario_type: newScenMode,
        game_mode: initPayload.gameMode,
        rules: {
          lap_count: lapCount,
          require_ordered_gates:
            newScenMode === 'race' || newScenMode === 'time_trial',
          countdown_seconds: 3,
        },
        entities: initPayload.entities,
      });

      await onRefresh();
      if (onSelectArena) {
        onSelectArena(newScenArenaId, res.scenario.scenario_id);
      } else {
        onSelectScenario(res.scenario.scenario_id);
      }
      setNewModalOpen(false);
      setSavedBanner(`Created "${res.scenario.name}" (${newScenMode})`);
    } catch (err) {
      setNewScenError(err instanceof Error ? err.message : String(err));
    } finally {
      setNewScenBusy(false);
    }
  };

  const handleConfirmDeleteScenario = async () => {
    if (!activeScenario?.scenario_id) return;
    const deletedName = activeScenario.name;
    const currentArenaId = activeArena?.arena_id ?? activeScenario.arena_id;
    const remainingForArena = scenarios.filter(
      (s) => s.scenario_id !== activeScenario.scenario_id
    );
    await gsdApi.deleteScenario(activeScenario.scenario_id);
    setDeleteConfirmOpen(false);
    await onRefresh();
    const nextId = remainingForArena[0]?.scenario_id ?? '';
    if (onSelectArena) {
      onSelectArena(currentArenaId, nextId);
    } else {
      onSelectScenario(nextId);
    }
    setSavedBanner(`Deleted scenario "${deletedName}"`);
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

  // Compute per-node HDR intensity & reverse-portal state from active GameMode!
  const portalVisualStateById = useMemo(() => {
    const map = new Map<
      string,
      { hdrPower: number; reverseArrow: boolean; badges: string[] }
    >();
    if (gameMode.mode_type === 'race' || gameMode.mode_type === 'time_trial') {
      const addBadge = (id: string, badge: string, power: number, dir: PortalDirection) => {
        if (!id) return;
        const cur = map.get(id) ?? { hdrPower: 0.22, reverseArrow: false, badges: [] };
        cur.hdrPower = Math.max(cur.hdrPower, power);
        if (power >= cur.hdrPower) cur.reverseArrow = dir === 'reverse';
        cur.badges.push(badge);
        map.set(id, cur);
      };
      addBadge(
        gameMode.start_passage.gate_node_id,
        `START${gameMode.start_passage.direction === 'reverse' ? ' (-X)' : ''}`,
        3.95,
        gameMode.start_passage.direction
      );
      gameMode.checkpoint_passages.forEach((cp, i) => {
        addBadge(
          cp.gate_node_id,
          `P${i + 1}${cp.direction === 'reverse' ? '(-X)' : ''}`,
          1.75,
          cp.direction
        );
      });
      addBadge(
        gameMode.finish_passage.gate_node_id,
        `FIN${gameMode.finish_passage.direction === 'reverse' ? ' (-X)' : ''}`,
        gameMode.finish_passage.gate_node_id === gameMode.start_passage.gate_node_id ? 3.95 : 2.1,
        gameMode.finish_passage.direction
      );
    }
    return map;
  }, [gameMode]);

  const courseNeonHueRgb: [number, number, number] | undefined =
    gameMode.mode_type === 'race' || gameMode.mode_type === 'time_trial'
      ? gameMode.course_neon_hue_rgb
      : gameMode.mode_type === 'free_flight'
        ? gameMode.sandbox_neon_hue_rgb
        : undefined;

  const courseLinePoints = useMemo(() => {
    if (modeValidation?.preview_course_spline_enu && modeValidation.preview_course_spline_enu.length >= 2) {
      return modeValidation.preview_course_spline_enu;
    }
    if (gameMode.mode_type !== 'race' && gameMode.mode_type !== 'time_trial') return [];
    const ids = [
      gameMode.start_passage.gate_node_id,
      ...gameMode.checkpoint_passages.map((c) => c.gate_node_id),
      gameMode.finish_passage.gate_node_id,
    ].filter(Boolean);
    const pts = ids
      .map((id) => resolvedById.get(id)?.worldPosEnu)
      .filter((p): p is [number, number, number] => Boolean(p));
    return pts.length >= 2 ? pts : [];
  }, [modeValidation, gameMode, resolvedById]);

  const selectedAngles = selectedEntity
    ? quatXyzwToYawPitchDeg(selectedEntity.quat_enu_xyzw)
    : { yawDeg: 0, pitchDeg: 0 };

  const selectedDef = selectedEntity ? defMap.get(selectedEntity.def_id) : undefined;

  const raceMode =
    gameMode.mode_type === 'race' || gameMode.mode_type === 'time_trial' ? gameMode : null;
  const finishSameAsStart = Boolean(
    raceMode &&
      raceMode.topology === 'closed_circuit' &&
      raceMode.finish_passage.gate_node_id === raceMode.start_passage.gate_node_id &&
      raceMode.finish_passage.direction === raceMode.start_passage.direction
  );

  const updateRaceMode = (updater: (draft: RaceGameModeConfig) => void) => {
    setGameMode((prev) => {
      if (prev.mode_type !== 'race' && prev.mode_type !== 'time_trial') return prev;
      const next = structuredClone(prev) as RaceGameModeConfig;
      updater(next);
      return next;
    });
    setSavedBanner('');
  };

  return (
    <div
      style={{
        display: 'grid',
        gridTemplateColumns: '295px 1fr 375px',
        height: '100%',
        width: '100%',
      }}
    >
      {/* Left Column: Shared Asset Catalog, Prefab Spawner & Hierarchical SceneGraph Outliner */}
      <aside
        style={{
          background: 'var(--bg-panel)',
          borderRight: '1px solid var(--border-subtle)',
          padding: '0.9rem',
          overflowY: 'auto',
          display: 'flex',
          flexDirection: 'column',
          gap: '0.8rem',
        }}
      >
        <div>
          <h2 style={{ margin: 0, fontSize: '0.98rem' }}>Stage 4 — 3D World Editor</h2>
          <p style={{ margin: '0.2rem 0 0', fontSize: '0.74rem', color: 'var(--text-secondary)' }}>
            Shared C++ <span className="mono">AssetCatalog</span> (`WLM1` HDR meshes), Prefabs &amp;
            Polymorphic Game Modes.
          </p>
        </div>

        {/* Scanned World (Arena) & Multi-Scenario Switcher + New / Duplicate / Delete */}
        <div
          style={{
            padding: '0.65rem',
            borderRadius: '10px',
            background: 'var(--bg-input)',
            border: '1px solid var(--border-strong)',
            display: 'flex',
            flexDirection: 'column',
            gap: '0.5rem',
          }}
        >
          <div className="field" style={{ marginBottom: 0 }}>
            <label htmlFor="editor-arena-select" style={{ display: 'flex', alignItems: 'center', gap: '0.3rem' }}>
              <MapPin size={12} color="var(--accent-emerald)" /> Scanned World (Arena)
            </label>
            <select
              id="editor-arena-select"
              data-testid="editor-arena-select"
              value={activeArena?.arena_id ?? ''}
              onChange={(e) => onSelectArena?.(e.target.value)}
            >
              {effectiveArenas.map((a) => (
                <option key={a.arena_id} value={a.arena_id}>
                  {a.scanned_glb_path ? '✓ ' : '○ '}
                  {a.name}
                  {a.scanned_glb_path ? ' (3D Scan)' : ' (No .glb yet)'}
                </option>
              ))}
            </select>
          </div>

          <div className="field" style={{ marginBottom: 0 }}>
            <label htmlFor="editor-scenario-select">
              Active Scenario ({scenarios.length} on this scan)
            </label>
            <select
              id="editor-scenario-select"
              data-testid="editor-scenario-select"
              value={activeScenario?.scenario_id ?? ''}
              onChange={(e) => onSelectScenario(e.target.value)}
            >
              {scenarios.length === 0 && (
                <option value="">(Unsaved Draft — Click Save or + New)</option>
              )}
              {scenarios.map((s) => (
                <option key={s.scenario_id} value={s.scenario_id}>
                  {s.name} [{s.game_mode?.mode_type ?? s.scenario_type}]
                </option>
              ))}
            </select>
          </div>

          <div style={{ display: 'flex', gap: '0.35rem' }}>
            <button
              type="button"
              data-testid="new-scenario-btn"
              className="btn btn-primary"
              style={{ flex: 1, fontSize: '0.75rem', padding: '0.38rem 0.55rem' }}
              onClick={() => openCreateScenarioModal(false)}
            >
              <FilePlus2 size={14} /> + New Scenario
            </button>
            <button
              type="button"
              data-testid="duplicate-scenario-btn"
              className="btn"
              style={{ fontSize: '0.74rem', padding: '0.38rem 0.5rem' }}
              onClick={() => openCreateScenarioModal(true)}
              aria-label="Duplicate current scenario"
            >
              <Copy size={13} /> Clone
            </button>
            {activeScenario && (
              <button
                type="button"
                data-testid="delete-scenario-btn"
                className="btn btn-danger btn-icon"
                aria-label={`Delete scenario ${activeScenario.name}`}
                onClick={() => setDeleteConfirmOpen(true)}
              >
                <Trash2 size={13} />
              </button>
            )}
          </div>
        </div>

        {/* Quick Spawn & Shared Catalog Palette */}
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
            Quick Spawn &amp; Shared Asset Catalog ({mergedDefs.length})
          </div>
          <button
            type="button"
            data-testid="add-ground-gate-btn"
            className="btn"
            style={{ justifyContent: 'flex-start' }}
            onClick={() =>
              spawnEntity(
                'gate.precision_aperture',
                [12 + portalCapableNodes.length * 4.5, (portalCapableNodes.length % 2) * 3.5, 1.85],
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
                [16 + portalCapableNodes.length * 2.5, 8.0, 11.5],
                true
              )
            }
          >
            <ArrowUpFromLine size={14} /> Add High-3D Dive Gate (11.5m)
          </button>

          <div style={{ display: 'grid', gridTemplateColumns: '1fr auto', gap: '0.35rem', marginTop: '0.15rem' }}>
            <div>
              <label htmlFor="catalog-blueprint-select" className="visually-hidden">
                Asset Blueprint
              </label>
              <select
                id="catalog-blueprint-select"
                data-testid="catalog-blueprint-select"
                value={selectedSpawnDefId}
                onChange={(e) => setSelectedSpawnDefId(e.target.value)}
                style={{ width: '100%', fontSize: '0.75rem' }}
              >
                {mergedDefs.map((d) => (
                  <option key={d.def_id} value={d.def_id}>
                    [{d.category.toUpperCase()}] {d.display_name}
                  </option>
                ))}
              </select>
            </div>
            <button
              type="button"
              data-testid="spawn-catalog-asset-btn"
              className="btn"
              onClick={() => {
                const d = defMap.get(selectedSpawnDefId);
                const isAir = selectedSpawnDefId === 'gate.elevated_dive_ring';
                const z = isAir ? 9.5 : d?.category === 'zone' || d?.category === 'anchor' ? 0.1 : 1.75;
                spawnEntity(selectedSpawnDefId, [14 + entities.length * 2.0, -3.0, z], isAir);
              }}
            >
              <Plus size={14} /> Spawn
            </button>
          </div>

          {/* 1-Click Compound Prefabs & Empty Transform Group */}
          {prefabs.length > 0 && (
            <div style={{ display: 'grid', gridTemplateColumns: '1fr auto', gap: '0.35rem' }}>
              <div>
                <label htmlFor="catalog-prefab-select" className="visually-hidden">
                  Compound Prefab
                </label>
                <select
                  id="catalog-prefab-select"
                  data-testid="catalog-prefab-select"
                  value={selectedPrefabId}
                  onChange={(e) => setSelectedPrefabId(e.target.value)}
                  style={{ width: '100%', fontSize: '0.75rem' }}
                >
                  {prefabs.map((pf) => (
                    <option key={pf.prefab_id} value={pf.prefab_id}>
                      Prefab: {pf.display_name}
                    </option>
                  ))}
                </select>
              </div>
              <button
                type="button"
                data-testid="spawn-prefab-btn"
                className="btn"
                onClick={handleInstantiatePrefab}
              >
                <Layers size={14} color="var(--accent-purple)" /> Place
              </button>
            </div>
          )}

          <div style={{ display: 'flex', gap: '0.35rem' }}>
            <button
              type="button"
              className="btn"
              style={{ flex: 1, justifyContent: 'flex-start', fontSize: '0.74rem' }}
              onClick={() =>
                setClickPlaceDefId((prev) => (prev ? '' : selectedSpawnDefId))
              }
            >
              <Box size={13} />
              {clickPlaceDefId ? `Click Mesh (+${clickPlaceAglM}m)` : 'Click-on-Mesh'}
            </button>
            <button
              type="button"
              data-testid="add-transform-group-btn"
              className="btn"
              style={{ fontSize: '0.74rem' }}
              onClick={handleSpawnGroup}
            >
              <FolderPlus size={13} /> + Group
            </button>
          </div>

          {clickPlaceDefId && (
            <div className="field" style={{ marginBottom: 0 }}>
              <label htmlFor="click-agl">Spawn Height Above Mesh: {clickPlaceAglM.toFixed(1)} m</label>
              <input
                id="click-agl"
                type="range"
                min={0.2}
                max={18}
                step={0.4}
                value={clickPlaceAglM}
                onChange={(e) => setClickPlaceAglM(Number(e.target.value))}
              />
            </div>
          )}
        </div>

        {/* Hierarchical SceneGraph Outliner */}
        <div style={{ display: 'flex', flexDirection: 'column', gap: '0.35rem', flex: 1 }}>
          <div style={{ fontSize: '0.75rem', fontWeight: 700, color: 'var(--text-secondary)' }}>
            Scene Hierarchy ({resolvedNodes.length})
          </div>
          {resolvedNodes.map((rnode, idx) => {
            const ent = rnode.entity;
            const val = validationMap[ent.instance_id];
            const oob = val && !val.inside_geofence;
            const isSel = ent.instance_id === selectedId;
            const pState = portalVisualStateById.get(ent.instance_id);
            return (
              <div
                key={ent.instance_id}
                data-testid={`entity-item-${idx}`}
                onClick={() => setSelectedId(ent.instance_id)}
                style={{
                  marginLeft: `${Math.min(3, rnode.depth) * 13}px`,
                  padding: '0.46rem 0.6rem',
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
                  fontSize: '0.76rem',
                  display: 'flex',
                  justifyContent: 'space-between',
                  alignItems: 'center',
                  gap: '0.35rem',
                }}
              >
                <div style={{ minWidth: 0 }}>
                  <div style={{ fontWeight: 600, display: 'flex', alignItems: 'center', gap: '0.3rem', flexWrap: 'wrap' }}>
                    <span>
                      {rnode.isGroup ? '▸ [GRP]' : `#${idx + 1}`} {ent.label}
                    </span>
                    {pState?.badges.map((b, bi) => (
                      <span
                        key={bi}
                        style={{
                          fontSize: '0.63rem',
                          padding: '1px 5px',
                          borderRadius: '4px',
                          background: 'rgba(20, 241, 217, 0.18)',
                          color: 'var(--accent-cyan)',
                        }}
                      >
                        {b}
                      </span>
                    ))}
                  </div>
                  <div className="mono" style={{ fontSize: '0.68rem', color: 'var(--text-muted)' }}>
                    World [{rnode.worldPosEnu.map((v) => v.toFixed(1)).join(', ')}]m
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
                {entities.length} scene nodes in <span className="mono">ENU_meters</span>.
              </p>
            </div>
          }
        >
          <Canvas
            camera={{ position: [-10, -18, 16], up: [0, 0, 1], fov: 55, near: 0.2, far: 600 }}
          >
            <color attach="background" args={['#060c16']} />
            <ambientLight intensity={0.68} />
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

            {/* 3D Catmull-Rom Course Spline (including exterior Powerloop / Side-Orbit arcs!) */}
            {courseLinePoints.length >= 2 && (
              <Line
                points={courseLinePoints}
                color="#14f1d9"
                lineWidth={2.2}
                dashed
                dashSize={0.75}
                gapSize={0.35}
              />
            )}

            {/* Placed Hierarchical SceneGraph Nodes rendered from C++ WLM1 binary meshes */}
            {resolvedNodes.map((rnode) => {
              const def = defMap.get(rnode.entity.def_id);
              const isPortal =
                def?.capabilities?.includes('portal_traverse') || def?.category === 'gate';
              const pVis = portalVisualStateById.get(rnode.entity.instance_id);
              const hdrPower =
                gameMode.mode_type === 'free_flight'
                  ? 2.8
                  : isPortal
                    ? (pVis?.hdrPower ?? 0.22)
                    : 3.4;
              return (
                <SharedCatalogNode3D
                  key={rnode.entity.instance_id}
                  resolvedNode={rnode}
                  def={def}
                  selected={rnode.entity.instance_id === selectedId}
                  playAnimations={playAnimations}
                  isDraggingGizmo={isDraggingGizmo}
                  showColliders={showColliders}
                  hdrPowerGain={hdrPower}
                  reversePortalArrow={pVis?.reverseArrow ?? false}
                  courseNeonHueRgb={courseNeonHueRgb}
                  onSelect={() => setSelectedId(rnode.entity.instance_id)}
                />
              );
            })}

            {/* 6-DoF Transform Gizmo with Parent-Relative SE(3) Back-Projection */}
            {selectedResolved && selectedEntity && (
              <>
                <group
                  ref={selectedObjRef}
                  position={selectedResolved.worldPosEnu}
                  quaternion={
                    new THREE.Quaternion(
                      selectedResolved.worldQuatXyzw[0],
                      selectedResolved.worldQuatXyzw[1],
                      selectedResolved.worldQuatXyzw[2],
                      selectedResolved.worldQuatXyzw[3]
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

                      let localPos = obj.position.clone();
                      let localQuat = obj.quaternion.clone();
                      if (selectedEntity.parent_id) {
                        const parentResolved = resolvedById.get(selectedEntity.parent_id);
                        if (parentResolved) {
                          const pPos = new THREE.Vector3(...parentResolved.worldPosEnu);
                          const pQuat = new THREE.Quaternion(...parentResolved.worldQuatXyzw).normalize();
                          const pQuatInv = pQuat.clone().invert();
                          localPos = localPos.sub(pPos).applyQuaternion(pQuatInv);
                          localPos.set(
                            localPos.x / Math.max(0.05, parentResolved.worldScaleXyz[0]),
                            localPos.y / Math.max(0.05, parentResolved.worldScaleXyz[1]),
                            localPos.z / Math.max(0.05, parentResolved.worldScaleXyz[2])
                          );
                          localQuat = pQuatInv.multiply(localQuat);
                        }
                      }

                      updateSelectedEntity({
                        pos_enu_m: [
                          Number(localPos.x.toFixed(2)),
                          Number(localPos.y.toFixed(2)),
                          Number(localPos.z.toFixed(2)),
                        ],
                        quat_enu_xyzw: [localQuat.x, localQuat.y, localQuat.z, localQuat.w],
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

        {/* Top Floating 3D Gizmo, Collider & Animation Preview Toolbar */}
        <div
          style={{
            position: 'absolute',
            top: 14,
            left: 14,
            display: 'flex',
            gap: '0.45rem',
            flexWrap: 'wrap',
            background: 'rgba(9, 17, 29, 0.92)',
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
          >
            {playAnimations ? <Pause size={14} /> : <Play size={14} />}
            {playAnimations ? 'Breathing Live' : 'Animations Paused'}
          </button>
          <button
            type="button"
            data-testid="toggle-colliders-btn"
            className={`btn ${showColliders ? 'btn-primary' : ''}`}
            onClick={() => setShowColliders((c) => !c)}
          >
            <ShieldCheck size={14} /> Hitboxes
          </button>
          <button type="button" className="btn" onClick={() => setWireframeMesh((w) => !w)}>
            {wireframeMesh ? 'Solid Terrain' : 'Terrain Wire'}
          </button>
        </div>
      </div>

      {/* Right Column: Parametric Asset Inspector + Polymorphic Game-Mode Director */}
      <aside
        style={{
          background: 'var(--bg-panel)',
          borderLeft: '1px solid var(--border-subtle)',
          padding: '0.95rem',
          overflowY: 'auto',
          display: 'flex',
          flexDirection: 'column',
          gap: '0.8rem',
        }}
      >
        {/* 1. Selected Node Transform, Hierarchy, Parametric Schema & Animation Inspector */}
        {selectedEntity ? (
          <div
            style={{
              display: 'flex',
              flexDirection: 'column',
              gap: '0.65rem',
              paddingBottom: '0.75rem',
              borderBottom: '1px solid var(--border-subtle)',
            }}
          >
            <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
              <h3 style={{ margin: 0, fontSize: '0.93rem' }}>
                {selectedEntity.node_kind === 'group' ? 'Group Transform Inspector' : 'Object & Parametric Inspector'}
              </h3>
              <button
                type="button"
                className="btn btn-danger btn-icon"
                aria-label={`Delete ${selectedEntity.label}`}
                onClick={() => handleDeleteNode(selectedEntity.instance_id)}
              >
                <Trash2 size={15} />
              </button>
            </div>

            <div style={{ display: 'grid', gridTemplateColumns: '1.2fr 1fr', gap: '0.45rem' }}>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="ent-label">Object Label</label>
                <input
                  id="ent-label"
                  value={selectedEntity.label}
                  onChange={(e) => updateSelectedEntity({ label: e.target.value })}
                />
              </div>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="ent-parent-group">Parent Group</label>
                <select
                  id="ent-parent-group"
                  data-testid="inspector-parent-select"
                  value={selectedEntity.parent_id ?? ''}
                  onChange={(e) => updateSelectedEntity({ parent_id: e.target.value })}
                >
                  <option value="">(World Root)</option>
                  {groupNodes
                    .filter((g) => g.instance_id !== selectedEntity.instance_id)
                    .map((g) => (
                      <option key={g.instance_id} value={g.instance_id}>
                        {g.label}
                      </option>
                    ))}
                </select>
              </div>
            </div>

            {/* 3D ENU Coordinates (Local when parented, World when root) */}
            <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr 1fr', gap: '0.42rem' }}>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="pos-east">{selectedEntity.parent_id ? 'Local X' : 'East X (m)'}</label>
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
                <label htmlFor="pos-north">{selectedEntity.parent_id ? 'Local Y' : 'North Y (m)'}</label>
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
                <label htmlFor="pos-up">{selectedEntity.parent_id ? 'Local Z' : 'Up Z (m)'}</label>
                <input
                  id="pos-up"
                  data-testid="inspector-pos-z"
                  type="number"
                  step="0.25"
                  value={selectedEntity.pos_enu_m[2]}
                  onChange={(e) => {
                    const newZ = Number(e.target.value);
                    updateSelectedEntity({
                      pos_enu_m: [
                        selectedEntity.pos_enu_m[0],
                        selectedEntity.pos_enu_m[1],
                        newZ,
                      ],
                      placement_mode: newZ > 2.6 ? 'free_3d' : 'ground_snap',
                    });
                  }}
                />
              </div>
            </div>

            {validationMap[selectedEntity.instance_id] && (
              <div className="mono" style={{ fontSize: '0.71rem', color: 'var(--text-secondary)' }}>
                AGL: <strong>{validationMap[selectedEntity.instance_id].agl_m.toFixed(2)} m</strong> ·
                Fence clearance:{' '}
                <strong>
                  {validationMap[selectedEntity.instance_id].boundary_clearance_m.toFixed(1)} m
                </strong>
              </div>
            )}

            {/* Yaw, Pitch & Scale Multiplier */}
            <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr 1fr', gap: '0.45rem' }}>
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
                <label htmlFor="ent-pitch">Pitch ({selectedAngles.pitchDeg}°)</label>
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
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="ent-scale">Scale ({(selectedEntity.scale_xyz?.[1] ?? 1).toFixed(2)}×)</label>
                <input
                  id="ent-scale"
                  type="range"
                  min={0.5}
                  max={2.5}
                  step={0.05}
                  value={selectedEntity.scale_xyz?.[1] ?? 1}
                  onChange={(e) => {
                    const s = Number(e.target.value);
                    updateSelectedEntity({ scale_xyz: [s, s, s] });
                  }}
                />
              </div>
            </div>

            {/* Schema-Driven Parametric Blueprint Fields */}
            {selectedDef?.param_schema && selectedDef.param_schema.length > 0 && (
              <div
                data-testid="parametric-schema-card"
                style={{
                  padding: '0.6rem',
                  borderRadius: '8px',
                  background: 'var(--bg-input)',
                  border: '1px solid var(--border-subtle)',
                  display: 'flex',
                  flexDirection: 'column',
                  gap: '0.45rem',
                }}
              >
                <div style={{ fontSize: '0.74rem', fontWeight: 700, color: 'var(--text-secondary)' }}>
                  Parametric Dimensions &amp; Optics ({selectedDef.display_name})
                </div>
                {selectedDef.param_schema.map((field: AssetParamField) => {
                  const curVal =
                    selectedEntity.param_overrides?.[field.key] ??
                    selectedDef.default_params?.[field.key] ??
                    field.default_value;
                  if (field.kind === 'rgb') {
                    const rgb = Array.isArray(curVal)
                      ? (curVal as [number, number, number])
                      : ([0.05, 0.88, 1.0] as [number, number, number]);
                    return (
                      <div
                        key={field.key}
                        style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', fontSize: '0.74rem' }}
                      >
                        <label htmlFor={`param-${field.key}`}>{field.label}</label>
                        <input
                          id={`param-${field.key}`}
                          type="color"
                          value={rgbTupleToHex(rgb)}
                          onChange={(e) =>
                            updateSelectedEntity({
                              param_overrides: {
                                ...(selectedEntity.param_overrides ?? {}),
                                [field.key]: hexToRgbTuple(e.target.value),
                              },
                            })
                          }
                        />
                      </div>
                    );
                  }
                  if (field.kind === 'float') {
                    const num = typeof curVal === 'number' ? curVal : Number(field.default_value) || 1;
                    return (
                      <div key={field.key} className="field" style={{ marginBottom: 0 }}>
                        <label htmlFor={`param-${field.key}`}>
                          {field.label}: {num.toFixed(2)} {field.unit}
                        </label>
                        <input
                          id={`param-${field.key}`}
                          type="range"
                          min={field.min}
                          max={field.max}
                          step={field.step}
                          value={num}
                          onChange={(e) =>
                            updateSelectedEntity({
                              param_overrides: {
                                ...(selectedEntity.param_overrides ?? {}),
                                [field.key]: Number(e.target.value),
                              },
                            })
                          }
                        />
                      </div>
                    );
                  }
                  return null;
                })}
              </div>
            )}

            {/* Perceptual Slip-Masking Animation Inspector Card */}
            {selectedEntity.node_kind !== 'group' && (
              <div
                data-testid="animation-inspector-card"
                style={{
                  padding: '0.65rem',
                  borderRadius: '10px',
                  background: 'var(--bg-input)',
                  border: '1px solid var(--border-strong)',
                  display: 'flex',
                  flexDirection: 'column',
                  gap: '0.45rem',
                }}
              >
                <div
                  style={{
                    display: 'flex',
                    alignItems: 'center',
                    gap: '0.4rem',
                    fontSize: '0.78rem',
                    fontWeight: 700,
                    color: 'var(--accent-cyan)',
                  }}
                >
                  <Sparkles size={14} /> Perceptual Slip-Masking Animation
                </div>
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
              </div>
            )}
          </div>
        ) : (
          <div style={{ color: 'var(--text-muted)', fontSize: '0.79rem' }}>
            Select a node from the Scene Hierarchy or 3D viewport to edit coordinates, parent groups, and parametric dimensions.
          </div>
        )}

        {/* 2. Polymorphic Game-Mode Director */}
        <details open style={{ background: 'var(--bg-input)', borderRadius: '10px', border: '1px solid var(--border-subtle)', padding: '0.7rem' }}>
          <summary style={{ cursor: 'pointer', fontWeight: 700, fontSize: '0.84rem', display: 'flex', alignItems: 'center', gap: '0.4rem' }}>
            <Compass size={15} color="var(--accent-cyan)" /> Polymorphic Game-Mode Director
          </summary>

          <div style={{ display: 'flex', flexDirection: 'column', gap: '0.55rem', marginTop: '0.6rem' }}>
            <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.45rem' }}>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="scenario-name-input">Scenario Name</label>
                <input
                  id="scenario-name-input"
                  value={scenarioName}
                  onChange={(e) => setScenarioName(e.target.value)}
                />
              </div>
              <div className="field" style={{ marginBottom: 0 }}>
                <label htmlFor="game-mode-select">Game Mode</label>
                <select
                  id="game-mode-select"
                  data-testid="game-mode-select"
                  value={gameMode.mode_type}
                  onChange={(e) =>
                    handleSwitchGameMode(e.target.value as PolymorphicGameModeType)
                  }
                >
                  <option value="race">Multi-Pilot Race</option>
                  <option value="time_trial">Time Trial &amp; Ghost</option>
                  <option value="battle_arena">Battle Arena &amp; Territory</option>
                  <option value="free_flight">Free Flight Sandbox</option>
                </select>
              </div>
            </div>

            {/* ---- RACE & TIME TRIAL MODE DIRECTOR ---- */}
            {raceMode && (
              <>
                <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.45rem' }}>
                  <div className="field" style={{ marginBottom: 0 }}>
                    <label htmlFor="race-topology-select">Topology</label>
                    <select
                      id="race-topology-select"
                      value={raceMode.topology}
                      onChange={(e) =>
                        updateRaceMode((d) => {
                          d.topology = e.target.value as 'closed_circuit' | 'point_to_point';
                          if (d.topology === 'point_to_point') d.lap_count = 1;
                        })
                      }
                    >
                      <option value="closed_circuit">Closed Circuit (Laps)</option>
                      <option value="point_to_point">Point-to-Point Sprint</option>
                    </select>
                  </div>
                  <div className="field" style={{ marginBottom: 0 }}>
                    <label htmlFor="race-laps-input">Scenario Race Laps</label>
                    <input
                      id="race-laps-input"
                      type="number"
                      min={1}
                      max={25}
                      disabled={raceMode.topology === 'point_to_point'}
                      value={raceMode.lap_count}
                      onChange={(e) =>
                        updateRaceMode((d) => {
                          d.lap_count = Math.max(1, Number(e.target.value));
                        })
                      }
                    />
                  </div>
                </div>

                {/* Course Deviation / Skipped-Gate Enforcement Policy */}
                <div className="field" style={{ marginBottom: 0 }}>
                  <label htmlFor="violation-policy-select">Course Deviation Enforcement</label>
                  <select
                    id="violation-policy-select"
                    data-testid="violation-policy-select"
                    value={raceMode.violation_policy}
                    onChange={(e) =>
                      updateRaceMode((d) => {
                        d.violation_policy = e.target.value as CourseViolationPolicy;
                      })
                    }
                  >
                    <option value="casual_no_penalty">Casual Mode (+0s, Marks Lap Non-Clean)</option>
                    <option value="time_penalty_continue">
                      Time Penalty (+{raceMode.penalty_seconds_per_skipped_gate}s / Skipped Gate)
                    </option>
                    <option value="kill_lap_proceed_to_start">
                      Kill Lap (1-Lap Penalty, Proceed to Start Gate)
                    </option>
                    <option value="disqualify_dnf">Strict Tournament DNF on Deviation</option>
                  </select>
                </div>

                {raceMode.violation_policy === 'time_penalty_continue' && (
                  <div className="field" style={{ marginBottom: 0 }}>
                    <label htmlFor="penalty-sec-input">
                      Penalty per Skipped Gate: {raceMode.penalty_seconds_per_skipped_gate.toFixed(1)} s
                    </label>
                    <input
                      id="penalty-sec-input"
                      type="range"
                      min={1}
                      max={20}
                      step={0.5}
                      value={raceMode.penalty_seconds_per_skipped_gate}
                      onChange={(e) =>
                        updateRaceMode((d) => {
                          d.penalty_seconds_per_skipped_gate = Number(e.target.value);
                        })
                      }
                    />
                  </div>
                )}

                {/* Start Line Portal + Direction */}
                <fieldset
                  style={{
                    border: '1px solid var(--border-subtle)',
                    borderRadius: '8px',
                    padding: '0.5rem',
                    margin: 0,
                  }}
                >
                  <legend style={{ fontSize: '0.73rem', fontWeight: 700, padding: '0 0.3rem', color: 'var(--accent-cyan)' }}>
                    1. Start Line Portal (Required)
                  </legend>
                  <div style={{ display: 'grid', gridTemplateColumns: '1fr auto', gap: '0.35rem' }}>
                    <div>
                      <label htmlFor="start-gate-select" className="visually-hidden">
                        Start Portal Gate
                      </label>
                      <select
                        id="start-gate-select"
                        data-testid="start-gate-select"
                        value={raceMode.start_passage.gate_node_id}
                        onChange={(e) =>
                          updateRaceMode((d) => {
                            const syncFin =
                              d.finish_passage.gate_node_id === d.start_passage.gate_node_id &&
                              d.finish_passage.direction === d.start_passage.direction;
                            d.start_passage.gate_node_id = e.target.value;
                            if (syncFin) d.finish_passage.gate_node_id = e.target.value;
                          })
                        }
                      >
                        <option value="">-- Select Start Gate --</option>
                        {portalCapableNodes.map((g) => (
                          <option key={g.instance_id} value={g.instance_id}>
                            {g.label}
                          </option>
                        ))}
                      </select>
                    </div>
                    <button
                      type="button"
                      className="btn"
                      style={{ fontSize: '0.72rem', padding: '0.3rem 0.55rem' }}
                      onClick={() =>
                        updateRaceMode((d) => {
                          const syncFin =
                            d.finish_passage.gate_node_id === d.start_passage.gate_node_id &&
                            d.finish_passage.direction === d.start_passage.direction;
                          const nextDir: PortalDirection =
                            d.start_passage.direction === 'forward' ? 'reverse' : 'forward';
                          d.start_passage.direction = nextDir;
                          if (syncFin) d.finish_passage.direction = nextDir;
                        })
                      }
                    >
                      {raceMode.start_passage.direction === 'forward' ? 'Fwd (+X)' : 'Rev (-X)'}
                    </button>
                  </div>
                </fieldset>

                {/* Ordered Intermediate Course Passages (0..N, Powerloops & Double-Pass!) */}
                <fieldset
                  style={{
                    border: '1px solid var(--border-subtle)',
                    borderRadius: '8px',
                    padding: '0.5rem',
                    margin: 0,
                    display: 'flex',
                    flexDirection: 'column',
                    gap: '0.38rem',
                  }}
                >
                  <legend style={{ fontSize: '0.73rem', fontWeight: 700, padding: '0 0.3rem', color: 'var(--text-secondary)' }}>
                    2. Checkpoints &amp; Powerloops ({raceMode.checkpoint_passages.length})
                  </legend>

                  {raceMode.checkpoint_passages.length === 0 && (
                    <div style={{ fontSize: '0.71rem', color: 'var(--text-muted)' }}>
                      0 intermediate splits (valid 1-gate loop when Start &amp; Finish share a gate).
                    </div>
                  )}

                  {raceMode.checkpoint_passages.map((cp: PortalPassageSpec, idx: number) => {
                    const prevPass =
                      idx === 0 ? raceMode.start_passage : raceMode.checkpoint_passages[idx - 1];
                    const isConsecutiveSameGate =
                      Boolean(cp.gate_node_id) && cp.gate_node_id === prevPass.gate_node_id;
                    return (
                      <div
                        key={idx}
                        data-testid={`checkpoint-passage-${idx}`}
                        style={{
                          padding: '0.35rem',
                          borderRadius: '6px',
                          background: 'var(--bg-panel)',
                          border: `1px solid ${
                            isConsecutiveSameGate ? 'var(--accent-amber)' : 'var(--border-subtle)'
                          }`,
                          display: 'flex',
                          flexDirection: 'column',
                          gap: '0.28rem',
                        }}
                      >
                        <div style={{ display: 'flex', alignItems: 'center', gap: '0.25rem' }}>
                          <span className="mono" style={{ fontSize: '0.7rem', fontWeight: 700 }}>
                            #{idx + 1}
                          </span>
                          <select
                            aria-label={`Checkpoint ${idx + 1} gate`}
                            value={cp.gate_node_id}
                            style={{ flex: 1, fontSize: '0.72rem' }}
                            onChange={(e) =>
                              updateRaceMode((d) => {
                                d.checkpoint_passages[idx].gate_node_id = e.target.value;
                              })
                            }
                          >
                            {portalCapableNodes.map((g) => (
                              <option key={g.instance_id} value={g.instance_id}>
                                {g.label}
                              </option>
                            ))}
                          </select>
                          <button
                            type="button"
                            className="btn"
                            style={{ fontSize: '0.68rem', padding: '0.2rem 0.4rem' }}
                            onClick={() =>
                              updateRaceMode((d) => {
                                d.checkpoint_passages[idx].direction =
                                  cp.direction === 'forward' ? 'reverse' : 'forward';
                              })
                            }
                          >
                            {cp.direction === 'forward' ? '+X' : '-X'}
                          </button>
                          <button
                            type="button"
                            className="btn btn-icon"
                            aria-label={`Move checkpoint ${idx + 1} up`}
                            disabled={idx === 0}
                            onClick={() =>
                              updateRaceMode((d) => {
                                const tmp = d.checkpoint_passages[idx - 1];
                                d.checkpoint_passages[idx - 1] = d.checkpoint_passages[idx];
                                d.checkpoint_passages[idx] = tmp;
                              })
                            }
                          >
                            <ArrowUp size={12} />
                          </button>
                          <button
                            type="button"
                            className="btn btn-icon"
                            aria-label={`Move checkpoint ${idx + 1} down`}
                            disabled={idx + 1 >= raceMode.checkpoint_passages.length}
                            onClick={() =>
                              updateRaceMode((d) => {
                                const tmp = d.checkpoint_passages[idx + 1];
                                d.checkpoint_passages[idx + 1] = d.checkpoint_passages[idx];
                                d.checkpoint_passages[idx] = tmp;
                              })
                            }
                          >
                            <ArrowDown size={12} />
                          </button>
                          <button
                            type="button"
                            className="btn btn-danger btn-icon"
                            aria-label={`Remove checkpoint ${idx + 1}`}
                            onClick={() =>
                              updateRaceMode((d) => {
                                d.checkpoint_passages.splice(idx, 1);
                              })
                            }
                          >
                            <Trash2 size={12} />
                          </button>
                        </div>

                        {isConsecutiveSameGate && (
                          <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', fontSize: '0.68rem', color: 'var(--accent-amber)' }}>
                            <span>⟳ Double-Pass Guide Arc:</span>
                            <select
                              aria-label={`Checkpoint ${idx + 1} advisory orbit guide`}
                              value={cp.orbit_hint ?? 'auto'}
                              style={{ fontSize: '0.68rem' }}
                              onChange={(e) =>
                                updateRaceMode((d) => {
                                  d.checkpoint_passages[idx].orbit_hint =
                                    e.target.value as OrbitReturnHint;
                                })
                              }
                            >
                              <option value="auto">Auto (Any Exterior Loop)</option>
                              <option value="over_top_powerloop">Over-Top Powerloop</option>
                              <option value="around_left_post">Left-Post Side Orbit</option>
                              <option value="around_right_post">Right-Post Side Orbit</option>
                              <option value="under_bottom">Under-Bottom Dive Loop</option>
                            </select>
                          </div>
                        )}
                      </div>
                    );
                  })}

                  <div style={{ display: 'flex', gap: '0.35rem', flexWrap: 'wrap' }}>
                    <button
                      type="button"
                      data-testid="append-gate-pass-btn"
                      className="btn"
                      style={{ flex: 1, fontSize: '0.71rem' }}
                      disabled={portalCapableNodes.length === 0}
                      onClick={() => {
                        const targetGateId =
                          selectedEntity &&
                          portalCapableNodes.some((g) => g.instance_id === selectedEntity.instance_id)
                            ? selectedEntity.instance_id
                            : portalCapableNodes[0]?.instance_id;
                        if (!targetGateId) return;
                        updateRaceMode((d) => {
                          d.checkpoint_passages.push({
                            gate_node_id: targetGateId,
                            direction: 'forward',
                            orbit_hint: 'auto',
                          });
                        });
                      }}
                    >
                      <Plus size={12} /> + Gate Pass
                    </button>
                    <button
                      type="button"
                      data-testid="append-powerloop-btn"
                      className="btn btn-amber"
                      style={{ flex: 1, fontSize: '0.71rem' }}
                      disabled={portalCapableNodes.length === 0}
                      onClick={() => {
                        const targetGateId =
                          selectedEntity &&
                          portalCapableNodes.some((g) => g.instance_id === selectedEntity.instance_id)
                            ? selectedEntity.instance_id
                            : raceMode.checkpoint_passages.at(-1)?.gate_node_id ||
                              raceMode.start_passage.gate_node_id ||
                              portalCapableNodes[0]?.instance_id;
                        if (!targetGateId) return;
                        updateRaceMode((d) => {
                          const lastId =
                            d.checkpoint_passages.at(-1)?.gate_node_id ??
                            d.start_passage.gate_node_id;
                          if (lastId !== targetGateId) {
                            d.checkpoint_passages.push({
                              gate_node_id: targetGateId,
                              direction: 'forward',
                              orbit_hint: 'auto',
                            });
                          }
                          d.checkpoint_passages.push({
                            gate_node_id: targetGateId,
                            direction: 'forward',
                            orbit_hint: 'over_top_powerloop',
                          });
                        });
                      }}
                    >
                      <Repeat size={12} /> + Powerloop ×2
                    </button>
                  </div>
                </fieldset>

                {/* Finish Line Portal + Closed-Circuit Shared Start/Finish Toggle */}
                <fieldset
                  style={{
                    border: '1px solid var(--border-subtle)',
                    borderRadius: '8px',
                    padding: '0.5rem',
                    margin: 0,
                    display: 'flex',
                    flexDirection: 'column',
                    gap: '0.35rem',
                  }}
                >
                  <legend style={{ fontSize: '0.73rem', fontWeight: 700, padding: '0 0.3rem', color: 'var(--accent-emerald)' }}>
                    3. Finish Line Portal (Required)
                  </legend>

                  {raceMode.topology === 'closed_circuit' && (
                    <div style={{ display: 'flex', alignItems: 'center', gap: '0.4rem', fontSize: '0.73rem' }}>
                      <input
                        id="finish-same-as-start"
                        type="checkbox"
                        checked={finishSameAsStart}
                        onChange={(e) =>
                          updateRaceMode((d) => {
                            if (e.target.checked) {
                              d.finish_passage = {
                                ...d.start_passage,
                                passage_label: 'Finish',
                              };
                            }
                          })
                        }
                      />
                      <label htmlFor="finish-same-as-start">
                        Same as Start Portal (Closed Circuit)
                      </label>
                    </div>
                  )}

                  {!finishSameAsStart && (
                    <div style={{ display: 'grid', gridTemplateColumns: '1fr auto', gap: '0.35rem' }}>
                      <select
                        aria-label="Finish Portal Gate"
                        value={raceMode.finish_passage.gate_node_id}
                        onChange={(e) =>
                          updateRaceMode((d) => {
                            d.finish_passage.gate_node_id = e.target.value;
                          })
                        }
                      >
                        <option value="">-- Select Finish Gate --</option>
                        {portalCapableNodes.map((g) => (
                          <option key={g.instance_id} value={g.instance_id}>
                            {g.label}
                          </option>
                        ))}
                      </select>
                      <button
                        type="button"
                        className="btn"
                        style={{ fontSize: '0.72rem', padding: '0.3rem 0.55rem' }}
                        onClick={() =>
                          updateRaceMode((d) => {
                            d.finish_passage.direction =
                              d.finish_passage.direction === 'forward' ? 'reverse' : 'forward';
                          })
                        }
                      >
                        {raceMode.finish_passage.direction === 'forward' ? 'Fwd (+X)' : 'Rev (-X)'}
                      </button>
                    </div>
                  )}
                </fieldset>

                <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', fontSize: '0.74rem' }}>
                  <label htmlFor="course-neon-color">Course HDR Neon Hue</label>
                  <input
                    id="course-neon-color"
                    type="color"
                    value={rgbTupleToHex(raceMode.course_neon_hue_rgb)}
                    onChange={(e) =>
                      updateRaceMode((d) => {
                        d.course_neon_hue_rgb = hexToRgbTuple(e.target.value);
                      })
                    }
                  />
                </div>
              </>
            )}

            {/* ---- BATTLE ARENA MODE DIRECTOR ---- */}
            {gameMode.mode_type === 'battle_arena' && (
              <div style={{ display: 'flex', flexDirection: 'column', gap: '0.45rem' }}>
                <div style={{ display: 'grid', gridTemplateColumns: '1fr 1fr', gap: '0.45rem' }}>
                  <div className="field" style={{ marginBottom: 0 }}>
                    <label htmlFor="battle-score-limit">Score Limit</label>
                    <input
                      id="battle-score-limit"
                      type="number"
                      min={1}
                      max={100}
                      value={(gameMode as BattleArenaGameModeConfig).score_limit}
                      onChange={(e) =>
                        setGameMode({
                          ...(gameMode as BattleArenaGameModeConfig),
                          score_limit: Math.max(1, Number(e.target.value)),
                        })
                      }
                    />
                  </div>
                  <div className="field" style={{ marginBottom: 0 }}>
                    <label htmlFor="battle-ammo">Initial Ordnance</label>
                    <input
                      id="battle-ammo"
                      type="number"
                      min={0}
                      max={12}
                      value={(gameMode as BattleArenaGameModeConfig).initial_ammo}
                      onChange={(e) =>
                        setGameMode({
                          ...(gameMode as BattleArenaGameModeConfig),
                          initial_ammo: Math.max(0, Number(e.target.value)),
                        })
                      }
                    />
                  </div>
                </div>
                <div style={{ fontSize: '0.72rem', color: 'var(--text-secondary)' }}>
                  Bound Pickups: {(gameMode as BattleArenaGameModeConfig).pickup_spawners.length} ·
                  Capture Zones: {(gameMode as BattleArenaGameModeConfig).capture_zones.length}
                </div>
              </div>
            )}

            {/* ---- FREE FLIGHT SANDBOX DIRECTOR ---- */}
            {gameMode.mode_type === 'free_flight' && (
              <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', fontSize: '0.74rem' }}>
                <label htmlFor="sandbox-neon-color">Sandbox HDR Neon Hue</label>
                <input
                  id="sandbox-neon-color"
                  type="color"
                  value={rgbTupleToHex((gameMode as FreeFlightGameModeConfig).sandbox_neon_hue_rgb)}
                  onChange={(e) =>
                    setGameMode({
                      ...(gameMode as FreeFlightGameModeConfig),
                      sandbox_neon_hue_rgb: hexToRgbTuple(e.target.value),
                    })
                  }
                />
              </div>
            )}

            {/* Live Mode Readiness Checklist */}
            {modeValidation && (
              <div
                role="status"
                data-testid="mode-readiness-card"
                style={{
                  padding: '0.5rem 0.6rem',
                  borderRadius: '8px',
                  background: modeValidation.ready_to_launch
                    ? 'rgba(38, 232, 120, 0.08)'
                    : 'rgba(255, 68, 90, 0.1)',
                  border: `1px solid ${
                    modeValidation.ready_to_launch
                      ? 'rgba(38, 232, 120, 0.35)'
                      : 'var(--accent-danger)'
                  }`,
                  fontSize: '0.72rem',
                  display: 'flex',
                  flexDirection: 'column',
                  gap: '0.25rem',
                }}
              >
                <div style={{ fontWeight: 700, color: modeValidation.ready_to_launch ? 'var(--accent-emerald)' : 'var(--accent-danger)' }}>
                  {modeValidation.ready_to_launch
                    ? `✓ ${gameMode.mode_type.toUpperCase()} Ready to Fly`
                    : `✕ ${gameMode.mode_type.toUpperCase()} Incomplete`}
                </div>
                {modeValidation.issues.map((iss, i) => (
                  <div
                    key={i}
                    style={{
                      color:
                        iss.severity === 'error'
                          ? 'var(--accent-danger)'
                          : iss.severity === 'warning'
                            ? 'var(--accent-amber)'
                            : 'var(--text-secondary)',
                    }}
                  >
                    • {iss.message}
                  </div>
                ))}
              </div>
            )}
          </div>
        </details>

        {/* Save & Proceed Footer */}
        <div
          style={{
            marginTop: 'auto',
            paddingTop: '0.7rem',
            borderTop: '1px solid var(--border-subtle)',
            display: 'flex',
            flexDirection: 'column',
            gap: '0.5rem',
          }}
        >
          {savedBanner && (
            <div
              role="status"
              data-testid="scenario-saved-banner"
              style={{ fontSize: '0.74rem', color: 'var(--accent-emerald)' }}
            >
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
            <Save size={15} /> {saving ? 'Saving...' : 'Save Scenario & Manifest'}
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

      {/* Native <dialog> Modal: Create New Scenario on Any Previously Scanned World */}
      <ModalDialog
        open={newModalOpen}
        title="Create New Scenario"
        onClose={() => setNewModalOpen(false)}
      >
        <form onSubmit={handleCreateScenarioSubmit} style={{ display: 'flex', flexDirection: 'column', gap: '0.85rem' }}>
          <div className="field" style={{ marginBottom: 0 }}>
            <label htmlFor="new-scen-arena-select">
              Scanned World / Field Arena (Most Recent Scan Pre-Selected)
            </label>
            <select
              id="new-scen-arena-select"
              data-testid="new-scen-arena-select"
              name="arena_id"
              value={newScenArenaId}
              onChange={(e) => {
                const nextArenaId = e.target.value;
                setNewScenArenaId(nextArenaId);
                if (!newScenNameDirty) {
                  const a = effectiveArenas.find((item) => item.arena_id === nextArenaId);
                  const cnt = effectiveAllScenarios.filter(
                    (s) => s.arena_id === nextArenaId
                  ).length;
                  setNewScenName(suggestScenarioName(a?.name ?? 'Field Arena', newScenMode, cnt));
                }
              }}
            >
              {effectiveArenas.map((a, idx) => (
                <option key={a.arena_id} value={a.arena_id}>
                  {a.scanned_glb_path ? '✓ ' : '○ '}
                  {a.name}
                  {a.scanned_glb_path
                    ? ` (3D Scan Ready${idx === 0 ? ' · Most Recent' : ''})`
                    : ' (Geofence Only — Not Scanned Yet)'}
                </option>
              ))}
            </select>
          </div>

          <fieldset
            style={{
              border: '1px solid var(--border-subtle)',
              borderRadius: '9px',
              padding: '0.65rem 0.75rem',
              margin: 0,
              display: 'grid',
              gridTemplateColumns: '1fr 1fr',
              gap: '0.5rem',
            }}
          >
            <legend style={{ fontSize: '0.76rem', fontWeight: 700, padding: '0 0.35rem', color: 'var(--text-secondary)' }}>
              Game Mode
            </legend>
            {(
              [
                ['race', 'Multi-Pilot Race'],
                ['time_trial', 'Time Trial & Ghost'],
                ['battle_arena', 'Battle Arena & Territory'],
                ['free_flight', 'Free Flight Sandbox'],
              ] as Array<[PolymorphicGameModeType, string]>
            ).map(([mId, mLabel]) => (
              <div
                key={mId}
                style={{
                  display: 'flex',
                  alignItems: 'center',
                  gap: '0.45rem',
                  padding: '0.42rem 0.55rem',
                  borderRadius: '7px',
                  background:
                    newScenMode === mId ? 'var(--accent-cyan-dim)' : 'var(--bg-input)',
                  border: `1px solid ${
                    newScenMode === mId ? 'var(--border-strong)' : 'var(--border-subtle)'
                  }`,
                  fontSize: '0.79rem',
                }}
              >
                <input
                  type="radio"
                  id={`new-scen-mode-${mId}`}
                  name="game_mode"
                  value={mId}
                  checked={newScenMode === mId}
                  onChange={() => {
                    setNewScenMode(mId);
                    if (!newScenNameDirty) {
                      const a = effectiveArenas.find(
                        (item) => item.arena_id === newScenArenaId
                      );
                      const cnt = effectiveAllScenarios.filter(
                        (s) => s.arena_id === newScenArenaId
                      ).length;
                      setNewScenName(suggestScenarioName(a?.name ?? 'Field Arena', mId, cnt));
                    }
                  }}
                />
                <label htmlFor={`new-scen-mode-${mId}`} style={{ cursor: 'pointer', fontWeight: 600 }}>
                  {mLabel}
                </label>
              </div>
            ))}
          </fieldset>

          <div className="field" style={{ marginBottom: 0 }}>
            <label htmlFor="new-scen-name-input">Scenario Name</label>
            <input
              id="new-scen-name-input"
              data-testid="new-scen-name-input"
              name="scenario_name"
              type="text"
              required
              autoFocus
              value={newScenName}
              onChange={(e) => {
                setNewScenName(e.target.value);
                setNewScenNameDirty(true);
              }}
            />
          </div>

          {entities.length > 0 && (
            <div style={{ display: 'flex', alignItems: 'center', gap: '0.5rem', fontSize: '0.8rem' }}>
              <input
                id="new-scen-clone-check"
                data-testid="new-scen-clone-check"
                type="checkbox"
                checked={newScenCloneObjects}
                onChange={(e) => setNewScenCloneObjects(e.target.checked)}
              />
              <label htmlFor="new-scen-clone-check" style={{ cursor: 'pointer' }}>
                Copy placed 3D objects ({entities.length}) from current canvas
              </label>
            </div>
          )}

          {newScenError && (
            <div role="alert" style={{ color: 'var(--accent-danger)', fontSize: '0.8rem' }}>
              {newScenError}
            </div>
          )}

          <div style={{ display: 'flex', justifyContent: 'flex-end', gap: '0.55rem', marginTop: '0.25rem' }}>
            <button
              type="button"
              className="btn"
              onClick={() => setNewModalOpen(false)}
            >
              Cancel
            </button>
            <button
              type="submit"
              data-testid="confirm-create-scenario-btn"
              className="btn btn-primary"
              disabled={newScenBusy}
            >
              <FilePlus2 size={15} />
              {newScenBusy ? 'Creating...' : 'Create & Open Scenario'}
            </button>
          </div>
        </form>
      </ModalDialog>

      {/* Native <dialog> Confirmation: Delete Scenario */}
      <ModalDialog
        open={deleteConfirmOpen}
        title="Delete Scenario?"
        maxWidthPx={440}
        onClose={() => setDeleteConfirmOpen(false)}
      >
        <div style={{ display: 'flex', flexDirection: 'column', gap: '0.9rem' }}>
          <p style={{ margin: 0, fontSize: '0.85rem', color: 'var(--text-secondary)' }}>
            Delete scenario <strong>{activeScenario?.name}</strong>? Your scanned 3D world (
            <strong>{activeArena?.name}</strong>) and all other scenarios on this scan will remain
            intact.
          </p>
          <div style={{ display: 'flex', justifyContent: 'flex-end', gap: '0.55rem' }}>
            <button
              type="button"
              autoFocus
              className="btn"
              onClick={() => setDeleteConfirmOpen(false)}
            >
              Cancel
            </button>
            <button
              type="button"
              data-testid="confirm-delete-scenario-btn"
              className="btn btn-danger"
              onClick={handleConfirmDeleteScenario}
            >
              <Trash2 size={14} /> Delete Scenario
            </button>
          </div>
        </div>
      </ModalDialog>
    </div>
  );
};
