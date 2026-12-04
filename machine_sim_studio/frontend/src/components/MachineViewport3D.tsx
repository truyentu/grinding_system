import React, {
  Component,
  useCallback,
  useEffect,
  useLayoutEffect,
  useMemo,
  useRef,
  useState,
} from "react";
import { Canvas, useFrame, useThree } from "@react-three/fiber";
import type { ThreeEvent } from "@react-three/fiber";
import {
  Grid,
  Line,
  OrbitControls,
  TransformControls,
  useGLTF,
} from "@react-three/drei";
import * as THREE from "three";
import type {
  BuilderPickMode,
  CameraPreset,
  CollisionLevel,
  DecodedWorkpieceMesh,
  GizmoMode,
  JointInfoDTO,
  LinkSpecDTO,
  MachineCategory,
  MountSpecDTO,
  RuntimeOptionsDTO,
  ShellVisibilityMode,
  SimStateFrame,
  SurfacePickHitDTO,
  Vec3,
  WorldUp,
} from "../types/sim.ts";
import {
  localOriginToWorldTransform,
  quaternionToRotationMatrix,
  rotationMatrixToQuaternion,
  roundVec3,
  worldTransformToLocalOrigin,
} from "../utils/builderTransforms.ts";
import { buildBodyMeshUrl } from "../utils/cadBuilderHelpers.ts";
import {
  buildBodyHighlightMap,
  COLLISION_LEVEL_STYLES,
  getAopdBeamAppearance,
  getCameraPresetPose,
  getFloorGridTransform,
  normalizeEventLevel,
  resolveLinkVisibility,
} from "../utils/viewportHelpers.ts";
import type { AopdBeamAppearance } from "../utils/viewportHelpers.ts";
import { isM6MachineCategory } from "../utils/m6ProcessHelpers.ts";
import { BuilderViewportAids3D } from "./BuilderViewportAids3D.tsx";
import { ProcessOverlay3D } from "./ProcessOverlay3D.tsx";

// ---------------------------------------------------------------------------
// Material helpers & Error Boundaries
// ---------------------------------------------------------------------------

interface OriginalMaterialSnapshot {
  transparent: boolean;
  opacity: number;
  depthWrite: boolean;
  colorHex: number | null;
  emissiveHex: number | null;
  emissiveIntensity: number | null;
}

type ColorMaterial = THREE.Material & {
  color: THREE.Color;
};

type EmissiveMaterial = THREE.Material & {
  emissive: THREE.Color;
  emissiveIntensity: number;
};

function isColorMaterial(mat: THREE.Material): mat is ColorMaterial {
  return "color" in mat && (mat as ColorMaterial).color instanceof THREE.Color;
}

function isEmissiveMaterial(mat: THREE.Material): mat is EmissiveMaterial {
  return (
    "emissive" in mat &&
    (mat as EmissiveMaterial).emissive instanceof THREE.Color &&
    typeof (mat as EmissiveMaterial).emissiveIntensity === "number"
  );
}

function isValidVec3(v: unknown): v is Vec3 {
  return (
    Array.isArray(v) &&
    v.length === 3 &&
    typeof v[0] === "number" &&
    typeof v[1] === "number" &&
    typeof v[2] === "number" &&
    Number.isFinite(v[0]) &&
    Number.isFinite(v[1]) &&
    Number.isFinite(v[2])
  );
}

function emitSurfacePickHit(
  e: ThreeEvent<MouseEvent>,
  bodyId: string,
  onSurfacePick?: (hit: SurfacePickHitDTO) => void,
): void {
  if (!onSurfacePick || e.delta > 5) return;
  e.stopPropagation();

  const pointWorld: Vec3 = [e.point.x, e.point.y, e.point.z];
  let normalWorld: Vec3 = [0, 0, 1];
  if (e.face) {
    const normalMatrix = new THREE.Matrix3().getNormalMatrix(
      e.object.matrixWorld,
    );
    const wn = e.face.normal.clone().applyNormalMatrix(normalMatrix).normalize();
    if (Number.isFinite(wn.x) && Number.isFinite(wn.y) && Number.isFinite(wn.z)) {
      normalWorld = [wn.x, wn.y, wn.z];
    }
  }

  onSurfacePick({ bodyId, pointWorld, normalWorld });
}

interface BodyErrorBoundaryProps {
  bodyId: string;
  resetKey?: string | number;
  onError?: (bodyId: string, error: Error) => void;
  children: React.ReactNode;
}

interface BodyErrorBoundaryState {
  hasError: boolean;
}

class BodyErrorBoundary extends Component<
  BodyErrorBoundaryProps,
  BodyErrorBoundaryState
> {
  state: BodyErrorBoundaryState = { hasError: false };

  static getDerivedStateFromError(): BodyErrorBoundaryState {
    return { hasError: true };
  }

  componentDidCatch(error: Error): void {
    this.props.onError?.(this.props.bodyId, error);
  }

  componentDidUpdate(prevProps: BodyErrorBoundaryProps): void {
    if (
      (prevProps.bodyId !== this.props.bodyId ||
        prevProps.resetKey !== this.props.resetKey) &&
      this.state.hasError
    ) {
      this.setState({ hasError: false });
    }
  }

  render(): React.ReactNode {
    if (this.state.hasError) {
      return null;
    }
    return this.props.children;
  }
}

interface CanvasErrorBoundaryProps {
  onError?: (error: Error) => void;
  children: React.ReactNode;
}

interface CanvasErrorBoundaryState {
  errorMessage: string | null;
}

class CanvasErrorBoundary extends Component<
  CanvasErrorBoundaryProps,
  CanvasErrorBoundaryState
> {
  state: CanvasErrorBoundaryState = { errorMessage: null };

  static getDerivedStateFromError(error: Error): CanvasErrorBoundaryState {
    return { errorMessage: error.message || "WebGL viewport failed to initialize." };
  }

  componentDidCatch(error: Error): void {
    this.props.onError?.(error);
  }

  render(): React.ReactNode {
    if (this.state.errorMessage) {
      return (
        <div
          style={{
            width: "100%",
            height: "100%",
            display: "flex",
            flexDirection: "column",
            alignItems: "center",
            justifyContent: "center",
            background: "#0b1120",
            color: "#f87171",
            padding: 24,
            textAlign: "center",
            gap: 8,
          }}
        >
          <strong style={{ fontSize: 15 }}>3D Viewport Unavailable</strong>
          <span style={{ fontSize: 12, color: "#94a3b8", maxWidth: 420 }}>
            {this.state.errorMessage}
          </span>
        </div>
      );
    }
    return this.props.children;
  }
}

// ---------------------------------------------------------------------------
// Rigid + Post-FK Scaled Body Mesh
// ---------------------------------------------------------------------------

interface BodyMeshProps {
  machineId: string;
  bodyId: string;
  meshRevision?: unknown;
  toolId?: string | null;
  matrixArray: number[] | undefined;
  scaleVec: Vec3 | undefined;
  visibilityMode: ShellVisibilityMode;
  xrayAlpha: number;
  highlightLevel: CollisionLevel | null;
  showCollisionHighlights: boolean;
  aopdBeamAppearance?: AopdBeamAppearance | null;
  aopdBlocked?: boolean;
  pickActive?: boolean;
  onSurfacePick?: (hit: SurfacePickHitDTO) => void;
}

const BodyMesh: React.FC<BodyMeshProps> = React.memo(
  ({
    machineId,
    bodyId,
    meshRevision,
    toolId = null,
    matrixArray,
    scaleVec,
    visibilityMode,
    xrayAlpha,
    highlightLevel,
    showCollisionHighlights,
    aopdBeamAppearance = null,
    aopdBlocked = false,
    pickActive = false,
    onSurfacePick,
  }) => {
    const url = buildBodyMeshUrl(machineId, bodyId, meshRevision, toolId);
    const gltf = useGLTF(url);

    const rigidGroupRef = useRef<THREE.Group>(null);
    const scaleGroupRef = useRef<THREE.Group>(null);

    // Clone scene graph and materials once per loaded glTF asset; keep original material snapshot.
    const { clonedScene, materialSnapshots, meshList } = useMemo(() => {
      const clone = gltf.scene.clone(true);
      const snapshots = new Map<THREE.Material, OriginalMaterialSnapshot>();
      const meshes: THREE.Mesh[] = [];

      clone.traverse((obj) => {
        if (!(obj as THREE.Mesh).isMesh) return;
        const mesh = obj as THREE.Mesh;
        meshes.push(mesh);

        const cloneOne = (mat: THREE.Material): THREE.Material => {
          const clonedMat = mat.clone();
          snapshots.set(clonedMat, {
            transparent: clonedMat.transparent,
            opacity: clonedMat.opacity,
            depthWrite: clonedMat.depthWrite,
            colorHex: isColorMaterial(clonedMat)
              ? clonedMat.color.getHex()
              : null,
            emissiveHex: isEmissiveMaterial(clonedMat)
              ? clonedMat.emissive.getHex()
              : null,
            emissiveIntensity: isEmissiveMaterial(clonedMat)
              ? clonedMat.emissiveIntensity
              : null,
          });
          return clonedMat;
        };

        if (Array.isArray(mesh.material)) {
          mesh.material = mesh.material.map(cloneOne);
        } else if (mesh.material) {
          mesh.material = cloneOne(mesh.material);
        }
      });

      return {
        clonedScene: clone,
        materialSnapshots: snapshots,
        meshList: meshes,
      };
    }, [gltf.scene]);

    // Dispose only cloned materials on unmount or asset switch (never shared useGLTF geometries).
    useEffect(() => {
      return () => {
        materialSnapshots.forEach((_snap, mat) => {
          mat.dispose();
        });
      };
    }, [materialSnapshots]);

    // Apply rigid 4x4 column-major FK matrix strictly to outer rigidGroupRef.
    useLayoutEffect(() => {
      const group = rigidGroupRef.current;
      if (!group || !matrixArray || matrixArray.length !== 16) return;
      group.matrixAutoUpdate = false;
      group.matrix.fromArray(matrixArray);
      group.updateMatrixWorld(true);
    }, [matrixArray]);

    // Apply optional post-FK linear_stretch scale strictly to inner scaleGroupRef.
    useLayoutEffect(() => {
      const scaleGroup = scaleGroupRef.current;
      if (!scaleGroup) return;
      if (isValidVec3(scaleVec)) {
        scaleGroup.scale.set(scaleVec[0], scaleVec[1], scaleVec[2]);
      } else {
        scaleGroup.scale.set(1, 1, 1);
      }
    }, [scaleVec]);

    const hasAopdAppearance = aopdBeamAppearance !== null;
    const aopdVisible = aopdBeamAppearance?.visible ?? false;
    const aopdColorHex = aopdBeamAppearance?.colorHex ?? "#22c55e";
    const aopdOpacity = aopdBeamAppearance?.opacity ?? 0;

    // Apply ShellVisibilityMode (SOLID / XRAY_GHOST / HIDDEN), AOPD laser curtain styling, and 4-tier CollisionLevel highlights.
    useLayoutEffect(() => {
      const group = rigidGroupRef.current;
      const activeHighlight =
        showCollisionHighlights && highlightLevel !== null
          ? COLLISION_LEVEL_STYLES[highlightLevel]
          : null;

      if (hasAopdAppearance) {
        if (group) {
          group.visible = aopdVisible;
        }
        for (const mesh of meshList) {
          mesh.renderOrder = 3;
        }
        materialSnapshots.forEach((_orig, mat) => {
          mat.transparent = true;
          mat.opacity = aopdOpacity;
          mat.depthWrite = false;

          if (isColorMaterial(mat)) {
            mat.color.set(aopdColorHex);
          }
          if (isEmissiveMaterial(mat)) {
            if (aopdBlocked) {
              mat.emissive.set(aopdColorHex);
              mat.emissiveIntensity = 0.75;
            } else if (activeHighlight) {
              mat.emissive.set(activeHighlight.hex);
              mat.emissiveIntensity = activeHighlight.emissiveIntensity;
            } else {
              mat.emissive.set(aopdColorHex);
              mat.emissiveIntensity = 0.35;
            }
          }

          mat.needsUpdate = true;
        });
        return;
      }

      if (group) {
        group.visible = visibilityMode !== "HIDDEN";
      }

      for (const mesh of meshList) {
        mesh.renderOrder = visibilityMode === "XRAY_GHOST" ? 2 : 0;
      }

      materialSnapshots.forEach((orig, mat) => {
        if (isColorMaterial(mat) && orig.colorHex !== null) {
          mat.color.setHex(orig.colorHex);
        }

        if (visibilityMode === "XRAY_GHOST") {
          mat.transparent = true;
          mat.opacity = xrayAlpha;
          mat.depthWrite = false;
        } else {
          mat.transparent = orig.transparent;
          mat.opacity = orig.opacity;
          mat.depthWrite = orig.depthWrite;
        }

        if (isEmissiveMaterial(mat)) {
          if (activeHighlight) {
            mat.emissive.set(activeHighlight.hex);
            mat.emissiveIntensity = activeHighlight.emissiveIntensity;
          } else {
            mat.emissive.setHex(orig.emissiveHex ?? 0x000000);
            mat.emissiveIntensity = orig.emissiveIntensity ?? 0.0;
          }
        }

        mat.needsUpdate = true;
      });
    }, [
      visibilityMode,
      xrayAlpha,
      highlightLevel,
      showCollisionHighlights,
      hasAopdAppearance,
      aopdVisible,
      aopdColorHex,
      aopdOpacity,
      aopdBlocked,
      materialSnapshots,
      meshList,
    ]);

    const canPick = pickActive && visibilityMode !== "HIDDEN" && Boolean(onSurfacePick);

    return (
      <group ref={rigidGroupRef} name={`rigid-${bodyId}`}>
        <group
          ref={scaleGroupRef}
          name={`scale-${bodyId}`}
          onClick={
            canPick
              ? (e) => emitSurfacePickHit(e, bodyId, onSurfacePick)
              : undefined
          }
        >
          <primitive object={clonedScene} />
        </group>
      </group>
    );
  },
);
BodyMesh.displayName = "BodyMesh";

// ---------------------------------------------------------------------------
// Live Binary-Streamed Subtractive Workpiece Mesh (M3 0x01)
// ---------------------------------------------------------------------------

function buildWorkpieceBufferGeometry(
  mesh: DecodedWorkpieceMesh,
): THREE.BufferGeometry {
  const geom = new THREE.BufferGeometry();
  if (mesh.vertexCount > 0 && mesh.indexCount > 0) {
    geom.setAttribute("position", new THREE.BufferAttribute(mesh.positions, 3));
    geom.setAttribute("normal", new THREE.BufferAttribute(mesh.normals, 3));
    geom.setIndex(new THREE.BufferAttribute(mesh.indices, 1));
    geom.computeBoundingSphere();
    geom.computeBoundingBox();
  } else {
    geom.setAttribute(
      "position",
      new THREE.BufferAttribute(new Float32Array(0), 3),
    );
    geom.setAttribute(
      "normal",
      new THREE.BufferAttribute(new Float32Array(0), 3),
    );
    geom.setDrawRange(0, 0);
  }
  return geom;
}

interface DynamicWorkpieceMeshProps {
  mesh: DecodedWorkpieceMesh;
  matrixArray: number[] | undefined;
  scaleVec: Vec3 | undefined;
  visibilityMode: ShellVisibilityMode;
  xrayAlpha: number;
  highlightLevel: CollisionLevel | null;
  showCollisionHighlights: boolean;
  pickActive?: boolean;
  onSurfacePick?: (hit: SurfacePickHitDTO) => void;
}

const DynamicWorkpieceMesh: React.FC<DynamicWorkpieceMeshProps> = React.memo(
  ({
    mesh,
    matrixArray,
    scaleVec,
    visibilityMode,
    xrayAlpha,
    highlightLevel,
    showCollisionHighlights,
    pickActive = false,
    onSurfacePick,
  }) => {
    const rigidGroupRef = useRef<THREE.Group>(null);
    const scaleGroupRef = useRef<THREE.Group>(null);
    const meshRef = useRef<THREE.Mesh>(null);
    const materialRef = useRef<THREE.MeshStandardMaterial>(null);
    const geometryRef = useRef<THREE.BufferGeometry | null>(null);
    const initialDefaultGeomDisposedRef = useRef(false);

    // Swap managed BufferGeometry cleanly and dispose previous GPU buffers on update/unmount.
    useLayoutEffect(() => {
      const nextGeom = buildWorkpieceBufferGeometry(mesh);
      const meshObj = meshRef.current;
      const initialGeom =
        !initialDefaultGeomDisposedRef.current && meshObj
          ? meshObj.geometry
          : null;

      geometryRef.current = nextGeom;
      if (meshObj) {
        meshObj.geometry = nextGeom;
        meshObj.visible = mesh.vertexCount > 0 && mesh.indexCount > 0;
      }

      if (initialGeom && initialGeom !== nextGeom) {
        initialGeom.dispose();
        initialDefaultGeomDisposedRef.current = true;
      }

      return () => {
        if (geometryRef.current === nextGeom) {
          nextGeom.dispose();
          geometryRef.current = null;
        }
      };
    }, [mesh]);

    // Apply rigid 4x4 column-major FK matrix strictly to outer rigidGroupRef.
    useLayoutEffect(() => {
      const group = rigidGroupRef.current;
      if (!group || !matrixArray || matrixArray.length !== 16) return;
      group.matrixAutoUpdate = false;
      group.matrix.fromArray(matrixArray);
      group.updateMatrixWorld(true);
    }, [matrixArray]);

    // Apply optional post-FK scale strictly to inner scaleGroupRef.
    useLayoutEffect(() => {
      const scaleGroup = scaleGroupRef.current;
      if (!scaleGroup) return;
      if (isValidVec3(scaleVec)) {
        scaleGroup.scale.set(scaleVec[0], scaleVec[1], scaleVec[2]);
      } else {
        scaleGroup.scale.set(1, 1, 1);
      }
    }, [scaleVec]);

    // Apply ShellVisibilityMode & 4-tier CollisionLevel emissive highlight identically to BodyMesh.
    useLayoutEffect(() => {
      const group = rigidGroupRef.current;
      if (group) {
        group.visible = visibilityMode !== "HIDDEN";
      }

      const meshObj = meshRef.current;
      if (meshObj) {
        meshObj.renderOrder = visibilityMode === "XRAY_GHOST" ? 2 : 0;
      }

      const mat = materialRef.current;
      if (!mat) return;

      if (visibilityMode === "XRAY_GHOST") {
        mat.transparent = true;
        mat.opacity = xrayAlpha;
        mat.depthWrite = false;
      } else {
        mat.transparent = false;
        mat.opacity = 1.0;
        mat.depthWrite = true;
      }

      const activeHighlight =
        showCollisionHighlights && highlightLevel !== null
          ? COLLISION_LEVEL_STYLES[highlightLevel]
          : null;

      if (activeHighlight) {
        mat.emissive.set(activeHighlight.hex);
        mat.emissiveIntensity = activeHighlight.emissiveIntensity;
      } else {
        mat.emissive.setHex(0x000000);
        mat.emissiveIntensity = 0.0;
      }

      mat.needsUpdate = true;
    }, [visibilityMode, xrayAlpha, highlightLevel, showCollisionHighlights]);

    const canPick = pickActive && visibilityMode !== "HIDDEN" && Boolean(onSurfacePick);

    return (
      <group ref={rigidGroupRef} name="rigid-WORKPIECE_STOCK">
        <group ref={scaleGroupRef} name="scale-WORKPIECE_STOCK">
          <mesh
            ref={meshRef}
            name="dynamic-WORKPIECE_STOCK"
            onClick={
              canPick
                ? (e) => emitSurfacePickHit(e, "WORKPIECE_STOCK", onSurfacePick)
                : undefined
            }
          >
            <meshStandardMaterial
              ref={materialRef}
              color="#b8c4d0"
              metalness={0.3}
              roughness={0.45}
            />
          </mesh>
        </group>
      </group>
    );
  },
);
DynamicWorkpieceMesh.displayName = "DynamicWorkpieceMesh";

// ---------------------------------------------------------------------------
// Memoized Static Machine Link Group (isolated from 10-20 Hz binary workpiece updates)
// ---------------------------------------------------------------------------

interface StaticLinkBodiesProps {
  machineId: string;
  links: LinkSpecDTO[];
  targetToolLinkId: string | null;
  activeToolId: string | null;
  linkMatrices: Record<string, number[]> | undefined;
  linkScales: Record<string, Vec3> | undefined;
  frameDisplayModeOverride: ShellVisibilityMode | null;
  machineCategory: MachineCategory | undefined;
  showAopdLaserVolume: boolean;
  aopdBlocked: boolean;
  runtimeOptions: RuntimeOptionsDTO | undefined;
  highlightMap: Map<string, CollisionLevel>;
  showCollisionHighlights: boolean;
  pickActive: boolean;
  onSurfacePick?: (hit: SurfacePickHitDTO) => void;
  onBodyError: (bodyId: string, error: Error) => void;
}

const StaticLinkBodies: React.FC<StaticLinkBodiesProps> = React.memo(
  ({
    machineId,
    links,
    targetToolLinkId,
    activeToolId,
    linkMatrices,
    linkScales,
    frameDisplayModeOverride,
    machineCategory,
    showAopdLaserVolume,
    aopdBlocked,
    runtimeOptions,
    highlightMap,
    showCollisionHighlights,
    pickActive,
    onSurfacePick,
    onBodyError,
  }) => {
    return (
      <>
        {links.map((spec) => {
          const id = spec.id;
          const vis = resolveLinkVisibility(
            spec,
            frameDisplayModeOverride,
            machineCategory,
            showAopdLaserVolume,
            runtimeOptions,
          );
          if (vis.hardwareDisabled) {
            return null;
          }

          const isSafetyGuard =
            spec.visibility_group === "SAFETY_GUARD" ||
            spec.feature_flag === "AOPD_ENABLED";
          const aopdBeamAppearance = isSafetyGuard
            ? getAopdBeamAppearance(true, aopdBlocked, showAopdLaserVolume)
            : null;
          const meshRev =
            typeof spec.geometry?.mesh_revision === "number"
              ? spec.geometry.mesh_revision
              : 0;
          const linkToolId = id === targetToolLinkId ? activeToolId : null;

          return (
            <BodyErrorBoundary
              key={`${machineId}-${id}`}
              bodyId={id}
              resetKey={`${meshRev}:${linkToolId ?? ""}`}
              onError={onBodyError}
            >
              <React.Suspense fallback={null}>
                <BodyMesh
                  machineId={machineId}
                  bodyId={id}
                  meshRevision={meshRev}
                  toolId={linkToolId}
                  matrixArray={linkMatrices?.[id]}
                  scaleVec={linkScales?.[id]}
                  visibilityMode={vis.mode}
                  xrayAlpha={vis.alpha}
                  highlightLevel={highlightMap.get(id) ?? null}
                  showCollisionHighlights={showCollisionHighlights}
                  aopdBeamAppearance={aopdBeamAppearance}
                  aopdBlocked={aopdBlocked}
                  pickActive={pickActive}
                  onSurfacePick={onSurfacePick}
                />
              </React.Suspense>
            </BodyErrorBoundary>
          );
        })}
      </>
    );
  },
);
StaticLinkBodies.displayName = "StaticLinkBodies";

// ---------------------------------------------------------------------------
// M4 Visual Machine Builder 3D Joint Origin Gizmo (TransformControls)
// ---------------------------------------------------------------------------

interface JointOriginGizmoProps {
  joint: JointInfoDTO;
  parentMatrix16: number[];
  gizmoMode: GizmoMode;
  machineCategory?: MachineCategory;
  keepWorldPose?: boolean;
  gizmoEnabled?: boolean;
  onJointOriginChange?: (
    jointId: string,
    originXyz: Vec3,
    originRpy: Vec3,
  ) => void;
  onJointPivotCommit?: (
    jointId: string,
    originXyz: Vec3,
    originRpy: Vec3,
  ) => void;
  onDraggingChange?: (dragging: boolean) => void;
}

const JointOriginGizmo: React.FC<JointOriginGizmoProps> = React.memo(
  ({
    joint,
    parentMatrix16,
    gizmoMode,
    machineCategory,
    keepWorldPose = false,
    gizmoEnabled = true,
    onJointOriginChange,
    onJointPivotCommit,
    onDraggingChange,
  }) => {
    const [anchorObj, setAnchorObj] = useState<THREE.Group | null>(null);
    const isDraggingRef = useRef(false);
    const parentMatrixRef = useRef(parentMatrix16);
    const jointIdRef = useRef(joint.id);
    const keepWorldPoseRef = useRef(keepWorldPose);
    const onOriginChangeRef = useRef(onJointOriginChange);
    const onPivotCommitRef = useRef(onJointPivotCommit);

    parentMatrixRef.current = parentMatrix16;
    jointIdRef.current = joint.id;
    keepWorldPoseRef.current = keepWorldPose;
    onOriginChangeRef.current = onJointOriginChange;
    onPivotCommitRef.current = onJointPivotCommit;

    // Ensure OrbitControls is cleanly re-enabled if Gizmo unmounts mid-drag
    useEffect(() => {
      return () => {
        isDraggingRef.current = false;
        onDraggingChange?.(false);
      };
    }, [onDraggingChange]);

    // Sync anchor <group> world pose from parent FK matrix + joint origin when not actively dragging
    useLayoutEffect(() => {
      if (!anchorObj || isDraggingRef.current) return;
      const originXyz: Vec3 = joint.origin_xyz ?? [0, 0, 0];
      const originRpy: Vec3 = joint.origin_rpy ?? [0, 0, 0];
      const worldPose = localOriginToWorldTransform(
        parentMatrix16,
        originXyz,
        originRpy,
      );
      anchorObj.position.set(
        worldPose.position[0],
        worldPose.position[1],
        worldPose.position[2],
      );
      const [qx, qy, qz, qw] = rotationMatrixToQuaternion(
        worldPose.rotation3x3,
      );
      anchorObj.quaternion.set(qx, qy, qz, qw);
      anchorObj.scale.set(1, 1, 1);
      anchorObj.updateMatrixWorld(true);
    }, [
      anchorObj,
      joint.id,
      joint.origin_xyz,
      joint.origin_rpy,
      parentMatrix16,
    ]);

    const computeCurrentAnchorLocalOrigin = useCallback(() => {
      if (!anchorObj) return null;
      const p = anchorObj.position;
      const q = anchorObj.quaternion;
      const worldRot = quaternionToRotationMatrix([q.x, q.y, q.z, q.w]);
      const localOrigin = worldTransformToLocalOrigin(
        parentMatrixRef.current,
        [p.x, p.y, p.z],
        worldRot,
      );
      return {
        originXyz: roundVec3(localOrigin.origin_xyz, 3),
        originRpy: roundVec3(localOrigin.origin_rpy, 2),
      };
    }, [anchorObj]);

    const handleMouseDown = useCallback(() => {
      isDraggingRef.current = true;
      onDraggingChange?.(true);
    }, [onDraggingChange]);

    const handleMouseUp = useCallback(() => {
      const next = computeCurrentAnchorLocalOrigin();
      isDraggingRef.current = false;
      onDraggingChange?.(false);
      if (!next) return;
      if (keepWorldPoseRef.current && onPivotCommitRef.current) {
        onPivotCommitRef.current(
          jointIdRef.current,
          next.originXyz,
          next.originRpy,
        );
      } else {
        onOriginChangeRef.current?.(
          jointIdRef.current,
          next.originXyz,
          next.originRpy,
        );
      }
    }, [computeCurrentAnchorLocalOrigin, onDraggingChange]);

    const handleObjectChange = useCallback(() => {
      if (!isDraggingRef.current) return;
      // In Pivot-Only mode, wait for mouseUp to commit atomic STL re-centering without WS jumping
      if (keepWorldPoseRef.current) return;
      const next = computeCurrentAnchorLocalOrigin();
      if (!next) return;
      onOriginChangeRef.current?.(
        jointIdRef.current,
        next.originXyz,
        next.originRpy,
      );
    }, [computeCurrentAnchorLocalOrigin]);

    const markerRadius = machineCategory === "pressbrake" ? 22 : 5.5;
    const triadSize = machineCategory === "pressbrake" ? 180 : 48;

    return (
      <>
        <group ref={setAnchorObj} name={`gizmo-anchor-${joint.id}`}>
          <mesh>
            <sphereGeometry args={[markerRadius, 16, 16]} />
            <meshBasicMaterial
              color="#38bdf8"
              transparent
              opacity={0.85}
              depthTest={false}
            />
          </mesh>
          <axesHelper args={[triadSize]} />
        </group>
        {anchorObj && gizmoEnabled && (
          <TransformControls
            object={anchorObj}
            mode={gizmoMode}
            space="local"
            size={0.85}
            onMouseDown={handleMouseDown}
            onMouseUp={handleMouseUp}
            onObjectChange={handleObjectChange}
          />
        )}
      </>
    );
  },
);
JointOriginGizmo.displayName = "JointOriginGizmo";

// ---------------------------------------------------------------------------
// Dynamic world_up & Smooth Camera Preset Controller
// ---------------------------------------------------------------------------

interface CameraRigProps {
  machineId: string;
  worldUp: WorldUp;
  machineCategory?: MachineCategory;
  cameraPreset: CameraPreset;
  cameraTriggerNonce: number;
  orbitEnabled?: boolean;
}

const CameraRig: React.FC<CameraRigProps> = React.memo(
  ({
    machineId,
    worldUp,
    machineCategory,
    cameraPreset,
    cameraTriggerNonce,
    orbitEnabled = true,
  }) => {
  const camera = useThree((state) => state.camera);
  const controlsRef = useRef<React.ElementRef<typeof OrbitControls>>(null);

  const isTransitioningRef = useRef(false);
  const goalPosRef = useRef(new THREE.Vector3());
  const goalTargetRef = useRef(new THREE.Vector3());
  const goalFovRef = useRef(42);
  const initializedRef = useRef(false);
  const prevWorldUpRef = useRef<WorldUp>(worldUp);
  const prevMachineIdRef = useRef<string>(machineId);

  useEffect(() => {
    const pose = getCameraPresetPose(cameraPreset, worldUp, machineCategory, machineId);
    camera.up.set(pose.up[0], pose.up[1], pose.up[2]);

    if (camera instanceof THREE.PerspectiveCamera) {
      camera.near = pose.near;
      camera.far = pose.far;
      camera.updateProjectionMatrix();
    }

    goalPosRef.current.set(pose.position[0], pose.position[1], pose.position[2]);
    goalTargetRef.current.set(pose.target[0], pose.target[1], pose.target[2]);
    goalFovRef.current = pose.fov;

    const worldUpChanged = prevWorldUpRef.current !== worldUp;
    const machineChanged = prevMachineIdRef.current !== machineId;
    prevWorldUpRef.current = worldUp;
    prevMachineIdRef.current = machineId;

    // Snap immediately on first mount, world_up change, or machine switch; smooth-lerp between presets.
    if (!initializedRef.current || worldUpChanged || machineChanged) {
      initializedRef.current = true;
      camera.position.copy(goalPosRef.current);
      if (camera instanceof THREE.PerspectiveCamera) {
        camera.fov = pose.fov;
        camera.updateProjectionMatrix();
      }
      if (controlsRef.current) {
        controlsRef.current.target.copy(goalTargetRef.current);
        controlsRef.current.update();
      } else {
        camera.lookAt(goalTargetRef.current);
      }
      isTransitioningRef.current = false;
    } else {
      isTransitioningRef.current = true;
    }
  }, [camera, machineId, worldUp, machineCategory, cameraPreset, cameraTriggerNonce]);

  useFrame((_state, delta) => {
    if (!isTransitioningRef.current) return;
    const alpha = Math.min(1, 1 - Math.exp(-delta * 10));

    camera.position.lerp(goalPosRef.current, alpha);

    if (controlsRef.current) {
      controlsRef.current.target.lerp(goalTargetRef.current, alpha);
      controlsRef.current.update();
    } else {
      camera.lookAt(goalTargetRef.current);
    }

    if (camera instanceof THREE.PerspectiveCamera) {
      const fovDiff = Math.abs(camera.fov - goalFovRef.current);
      if (fovDiff > 0.05) {
        camera.fov = THREE.MathUtils.lerp(camera.fov, goalFovRef.current, alpha);
        camera.updateProjectionMatrix();
      } else if (fovDiff > 0) {
        camera.fov = goalFovRef.current;
        camera.updateProjectionMatrix();
      }
    }

    const posDone = camera.position.distanceToSquared(goalPosRef.current) < 0.25;
    const targetDone = controlsRef.current
      ? controlsRef.current.target.distanceToSquared(goalTargetRef.current) < 0.25
      : true;

    if (posDone && targetDone) {
      camera.position.copy(goalPosRef.current);
      if (controlsRef.current) {
        controlsRef.current.target.copy(goalTargetRef.current);
        controlsRef.current.update();
      }
      isTransitioningRef.current = false;
    }
  });

  // Remount OrbitControls when worldUp flips so internal spherical up-quaternion resets cleanly.
  return (
    <OrbitControls
      key={`orbit-${worldUp}`}
      ref={controlsRef}
      makeDefault
      enabled={orbitEnabled}
      enableDamping
      dampingFactor={0.08}
      onStart={() => {
        isTransitioningRef.current = false;
      }}
    />
  );
  },
);
CameraRig.displayName = "CameraRig";

// ---------------------------------------------------------------------------
// Main 3D Viewport Component
// ---------------------------------------------------------------------------

export interface MachineViewport3DProps {
  machineId: string;
  worldUp: WorldUp;
  machineCategory?: MachineCategory;
  links: LinkSpecDTO[];
  mounts?: Record<string, MountSpecDTO>;
  hasWorkpiece: boolean;
  dynamicWorkpieceMesh?: DecodedWorkpieceMesh | null;
  runtimeOptions?: RuntimeOptionsDTO;
  advisoryThresholdMm?: number;
  simState: SimStateFrame | null;
  cameraPreset: CameraPreset;
  cameraTriggerNonce: number;
  frameDisplayModeOverride: ShellVisibilityMode | null;
  showAopdLaserVolume: boolean;
  showCollisionHighlights: boolean;
  builderMode?: boolean;
  selectedJoint?: JointInfoDTO | null;
  gizmoMode?: GizmoMode;
  builderPickMode?: BuilderPickMode;
  keepWorldPose?: boolean;
  measureP1?: Vec3 | null;
  measureP2?: Vec3 | null;
  onJointOriginChange?: (
    jointId: string,
    originXyz: Vec3,
    originRpy: Vec3,
  ) => void;
  onJointPivotCommit?: (
    jointId: string,
    originXyz: Vec3,
    originRpy: Vec3,
  ) => void;
  onSurfacePick?: (hit: SurfacePickHitDTO) => void;
  onViewportError?: (code: string, message: string) => void;
}

export const MachineViewport3D: React.FC<MachineViewport3DProps> = ({
  machineId,
  worldUp,
  machineCategory,
  links,
  mounts,
  hasWorkpiece,
  dynamicWorkpieceMesh = null,
  runtimeOptions,
  advisoryThresholdMm = 5.0,
  simState,
  cameraPreset,
  cameraTriggerNonce,
  frameDisplayModeOverride,
  showAopdLaserVolume,
  showCollisionHighlights,
  builderMode = false,
  selectedJoint = null,
  gizmoMode = "translate",
  builderPickMode = "none",
  keepWorldPose = false,
  measureP1 = null,
  measureP2 = null,
  onJointOriginChange,
  onJointPivotCommit,
  onSurfacePick,
  onViewportError,
}) => {
  const [gizmoDragging, setGizmoDragging] = useState(false);
  const pickActive = builderMode && builderPickMode !== "none";

  useEffect(() => {
    if (!builderMode || !selectedJoint) {
      setGizmoDragging(false);
    }
  }, [builderMode, selectedJoint]);

  const selectedParentMatrix16 = useMemo(() => {
    if (!builderMode || !selectedJoint || !selectedJoint.parent) return null;
    const mat = simState?.link_matrices[selectedJoint.parent];
    return Array.isArray(mat) && mat.length === 16 ? mat : null;
  }, [builderMode, selectedJoint, simState?.link_matrices]);
  const effectiveWorldUp: WorldUp = simState?.world_up ?? worldUp;

  const initialPose = useMemo(
    () => getCameraPresetPose(cameraPreset, effectiveWorldUp, machineCategory, machineId),
    // Initial camera mount configuration only; CameraRig updates dynamically thereafter.
    // eslint-disable-next-line react-hooks/exhaustive-deps
    [],
  );

  const gridConfig = useMemo(
    () => getFloorGridTransform(effectiveWorldUp, machineCategory),
    [effectiveWorldUp, machineCategory],
  );

  const highlightMap = useMemo(
    () => buildBodyHighlightMap(simState?.events),
    [simState?.events],
  );

  const staticLinks = useMemo(
    () =>
      links.filter((link) => {
        if (link.id === "WORKPIECE_STOCK") return false;
        if (
          dynamicWorkpieceMesh !== null &&
          (link.visibility_group === "WORKPIECE" || link.id === "E22_sheet_metal")
        ) {
          return false;
        }
        return true;
      }),
    [links, dynamicWorkpieceMesh],
  );

  const targetToolLinkId = useMemo(() => {
    const mountLink =
      mounts?.active_tool?.parent_link ?? mounts?.tool?.parent_link ?? null;
    if (mountLink && links.some((l) => l.id === mountLink)) {
      return mountLink;
    }
    const gw = links.find((l) => l.id === "grinding_wheel");
    if (gw) return gw.id;
    const toolVis = links.find((l) => l.visibility_group === "TOOLING");
    return toolVis?.id ?? null;
  }, [links, mounts]);

  const workpieceLinkSpec = useMemo(
    () =>
      links.find(
        (link) =>
          link.id === "WORKPIECE_STOCK" ||
          link.id === "E22_sheet_metal" ||
          link.visibility_group === "WORKPIECE",
      ),
    [links],
  );

  const workpieceHighlightLevel = useMemo((): CollisionLevel | null => {
    const candidates = [
      highlightMap.get("WORKPIECE_STOCK"),
      highlightMap.get("E22_sheet_metal"),
      workpieceLinkSpec ? highlightMap.get(workpieceLinkSpec.id) : undefined,
    ];
    let best: CollisionLevel | null = null;
    let bestPrio = 0;
    for (const lvl of candidates) {
      if (!lvl) continue;
      const prio = COLLISION_LEVEL_STYLES[lvl].priority;
      if (prio > bestPrio) {
        best = lvl;
        bestPrio = prio;
      }
    }
    return best;
  }, [highlightMap, workpieceLinkSpec]);

  const aopdBlocked = Boolean(simState?.pressbrake_state?.aopd_blocked);

  const workpieceVisibility = useMemo(
    () =>
      resolveLinkVisibility(
        workpieceLinkSpec,
        frameDisplayModeOverride,
        machineCategory,
        showAopdLaserVolume,
        runtimeOptions,
      ),
    [
      workpieceLinkSpec,
      frameDisplayModeOverride,
      machineCategory,
      showAopdLaserVolume,
      runtimeOptions,
    ],
  );

  const handleCanvasError = useCallback(
    (err: Error) => {
      onViewportError?.(
        "WEBGL_VIEWPORT_ERROR",
        err.message || "WebGL render error",
      );
    },
    [onViewportError],
  );

  const handleBodyError = useCallback(
    (bid: string, err: Error) => {
      onViewportError?.(
        "MESH_LOAD_FAILED",
        `Failed to load mesh '${bid}.glb' for machine '${machineId}': ${err.message}`,
      );
    },
    [machineId, onViewportError],
  );

  const isM6Category = isM6MachineCategory(machineCategory);

  const workpieceMatrix16 =
    simState?.link_matrices["WORKPIECE_STOCK"] ??
    (workpieceLinkSpec
      ? simState?.link_matrices[workpieceLinkSpec.id]
      : undefined);

  const workpieceScaleVec =
    simState?.link_scales?.["WORKPIECE_STOCK"] ??
    (workpieceLinkSpec
      ? simState?.link_scales?.[workpieceLinkSpec.id]
      : undefined);

  const collisionPoints = useMemo(() => {
    if (!showCollisionHighlights || !simState?.events?.length) return [];
    const pts: Array<{ key: string; point: Vec3; color: string; radius: number }> = [];
    simState.events.forEach((ev, idx) => {
      if (!isValidVec3(ev.point)) return;
      const lvl = normalizeEventLevel(ev);
      const style = COLLISION_LEVEL_STYLES[lvl];
      pts.push({
        key: `${ev.a}-${ev.b}-${lvl}-${idx}`,
        point: ev.point,
        color: style.hex,
        radius:
          machineCategory === "pressbrake"
            ? 18
            : isM6Category
              ? 12
              : 4.5,
      });
    });
    return pts;
  }, [showCollisionHighlights, simState?.events, machineCategory, isM6Category]);

  const lightPositions = useMemo((): {
    key: Vec3;
    fill: Vec3;
    rim: Vec3;
  } => {
    if (effectiveWorldUp === "+Y") {
      if (machineCategory === "pressbrake") {
        return {
          key: [-2400, 2800, 2800],
          fill: [2000, 1600, -400],
          rim: [0, 2200, 1250],
        };
      }
      return {
        key: [-400, 620, 420],
        fill: [380, 320, -340],
        rim: [0, 500, 0],
      };
    }
    if (machineCategory === "laser_tube") {
      return {
        key: [2000, -1800, 2600],
        fill: [-1800, 2000, 1400],
        rim: [0, -600, 2400],
      };
    }
    if (machineCategory === "welder_3p2r") {
      return {
        key: [1800, -1200, 2200],
        fill: [-1000, 1800, 1400],
        rim: [500, 500, 2200],
      };
    }
    if (machineCategory === "painter_3p2r") {
      return {
        key: [3200, -1800, 2800],
        fill: [-1200, 2400, 1800],
        rim: [1250, 600, 2600],
      };
    }
    if (machineId === "mr_ae20_dualwheel_grinder") {
      return {
        key: [-420, 460, 580],
        fill: [340, 260, 380],
        rim: [120, -320, 560],
      };
    }
    return {
      key: [420, -340, 620],
      fill: [-340, 420, 340],
      rim: [0, -180, 580],
    };
  }, [effectiveWorldUp, machineCategory, machineId]);

  const axesSize =
    machineCategory === "pressbrake" ? 320 : isM6Category ? 260 : 110;

  return (
    <CanvasErrorBoundary onError={handleCanvasError}>
      <Canvas
        dpr={[1, 2]}
        camera={{
          position: initialPose.position,
          up: initialPose.up,
          fov: initialPose.fov,
          near: initialPose.near,
          far: initialPose.far,
        }}
        style={{
          width: "100%",
          height: "100%",
          display: "block",
          cursor: pickActive ? "crosshair" : "auto",
        }}
      >
        <color attach="background" args={["#0b1120"]} />
        <ambientLight intensity={0.62} />
        <hemisphereLight args={["#cbd5e1", "#0f172a", 0.35]} />
        <directionalLight position={lightPositions.key} intensity={1.25} />
        <directionalLight position={lightPositions.fill} intensity={0.65} />
        <directionalLight position={lightPositions.rim} intensity={0.3} />

        <Grid
          position={gridConfig.position}
          rotation={gridConfig.rotation}
          args={gridConfig.size}
          cellSize={gridConfig.cellSize}
          sectionSize={gridConfig.sectionSize}
          cellColor="#1e293b"
          sectionColor="#334155"
          fadeDistance={
            machineCategory === "pressbrake"
              ? 16000
              : isM6Category
                ? 12000
                : 3200
          }
          fadeStrength={1.2}
        />
        <axesHelper args={[axesSize]} />

        <StaticLinkBodies
          machineId={machineId}
          links={staticLinks}
          targetToolLinkId={targetToolLinkId}
          activeToolId={simState?.active_tool_id ?? null}
          linkMatrices={simState?.link_matrices}
          linkScales={simState?.link_scales}
          frameDisplayModeOverride={frameDisplayModeOverride}
          machineCategory={machineCategory}
          showAopdLaserVolume={showAopdLaserVolume}
          aopdBlocked={aopdBlocked}
          runtimeOptions={runtimeOptions}
          highlightMap={highlightMap}
          showCollisionHighlights={showCollisionHighlights}
          pickActive={pickActive}
          onSurfacePick={onSurfacePick}
          onBodyError={handleBodyError}
        />

        {/* Workpiece Stock: live binary 0x01 mesh when available, else static .glb fallback */}
        {hasWorkpiece &&
          !workpieceVisibility.hardwareDisabled &&
          (dynamicWorkpieceMesh !== null ? (
            <DynamicWorkpieceMesh
              mesh={dynamicWorkpieceMesh}
              matrixArray={workpieceMatrix16}
              scaleVec={workpieceScaleVec}
              visibilityMode={workpieceVisibility.mode}
              xrayAlpha={workpieceVisibility.alpha}
              highlightLevel={workpieceHighlightLevel}
              showCollisionHighlights={showCollisionHighlights}
              pickActive={pickActive}
              onSurfacePick={onSurfacePick}
            />
          ) : (
            <BodyErrorBoundary
              key={`${machineId}-WORKPIECE_STOCK`}
              bodyId="WORKPIECE_STOCK"
              onError={handleBodyError}
            >
              <React.Suspense fallback={null}>
                <BodyMesh
                  machineId={machineId}
                  bodyId="WORKPIECE_STOCK"
                  matrixArray={workpieceMatrix16}
                  scaleVec={workpieceScaleVec}
                  visibilityMode={workpieceVisibility.mode}
                  xrayAlpha={workpieceVisibility.alpha}
                  highlightLevel={workpieceHighlightLevel}
                  showCollisionHighlights={showCollisionHighlights}
                  pickActive={pickActive}
                  onSurfacePick={onSurfacePick}
                />
              </React.Suspense>
            </BodyErrorBoundary>
          ))}

        {/* M6 Process Visual Overlays (Laser Beam/Kerf, Weld Arc/Tilt Cone/Bead, Spray Fan/Heatmap) */}
        {simState?.process_overlay && (
          <ProcessOverlay3D
            processOverlay={simState.process_overlay}
            workpieceMatrix16={workpieceMatrix16}
            workpieceScaleVec={workpieceScaleVec}
          />
        )}

        {/* 3D Watchlist Clearance Dashed Lines */}
        {simState?.clearances.map((c, idx) => {
          if (!isValidVec3(c.point_a) || !isValidVec3(c.point_b)) {
            return null;
          }
          const lineColor =
            c.distance_mm < advisoryThresholdMm
              ? "#ef4444"
              : c.distance_mm < advisoryThresholdMm * 2
                ? "#f59e0b"
                : "#facc15";
          return (
            <Line
              key={`${c.a}-${c.b}-${idx}`}
              points={[c.point_a, c.point_b]}
              color={lineColor}
              lineWidth={2}
              dashed
              dashSize={
                machineCategory === "pressbrake" ? 18 : isM6Category ? 12 : 4
              }
              gapSize={
                machineCategory === "pressbrake" ? 12 : isM6Category ? 8 : 3
              }
            />
          );
        })}

        {/* 3D Collision Contact Point Markers (visible even if colliding shell is HIDDEN) */}
        {collisionPoints.map((cp) => (
          <mesh key={cp.key} position={cp.point}>
            <sphereGeometry args={[cp.radius, 16, 16]} />
            <meshBasicMaterial color={cp.color} transparent opacity={0.9} />
          </mesh>
        ))}

        {/* M4 Visual Machine Builder 3D TransformControls Gizmo (inactive in Simulation & ?embed=true) */}
        {builderMode && selectedJoint && selectedParentMatrix16 && (
          <JointOriginGizmo
            joint={selectedJoint}
            parentMatrix16={selectedParentMatrix16}
            gizmoMode={gizmoMode}
            machineCategory={machineCategory}
            keepWorldPose={keepWorldPose}
            gizmoEnabled={!pickActive}
            onJointOriginChange={onJointOriginChange}
            onJointPivotCommit={onJointPivotCommit}
            onDraggingChange={setGizmoDragging}
          />
        )}

        {/* M7 3D Builder Visual Aids (Joint Axis Arrow + Revolute Ring, Tool/Workpiece Triads, 2-Point Ruler) */}
        {builderMode && (
          <BuilderViewportAids3D
            selectedJoint={selectedJoint}
            selectedParentMatrix16={selectedParentMatrix16}
            mounts={mounts}
            linkMatrices={simState?.link_matrices}
            machineCategory={machineCategory}
            measureP1={measureP1}
            measureP2={measureP2}
          />
        )}

        <CameraRig
          machineId={machineId}
          worldUp={effectiveWorldUp}
          machineCategory={machineCategory}
          cameraPreset={cameraPreset}
          cameraTriggerNonce={cameraTriggerNonce}
          orbitEnabled={!gizmoDragging}
        />
      </Canvas>
    </CanvasErrorBoundary>
  );
};
