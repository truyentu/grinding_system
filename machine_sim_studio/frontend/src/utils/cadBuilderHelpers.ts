/**
 * Pure TypeScript math, identifier sanitization, snap calculators, and REST URL builders
 * for the M7 CAM-Grade CAD Machine Builder.
 *
 * Zero Three.js runtime dependency so native Node 22 `node --test` executes directly.
 */

import type {
  CadBoundsDTO,
  CadSourceUnit,
  DistanceMeasurement3DDTO,
  JointInfoDTO,
  LinkSpecDTO,
  Vec3,
} from "../types/sim.ts";
import {
  fixedRpyDegToRotationMatrix,
  localOriginToWorldTransform,
  worldTransformToLocalOrigin,
} from "./builderTransforms.ts";

export type SnapTargetMode =
  | "centroid"
  | "bottom_center"
  | "top_center"
  | "bbox_min"
  | "bbox_max";

export interface CadUploadUrlParams {
  filename: string;
  linkId?: string;
  parentLinkId?: string;
  jointType?: string;
  axisName?: string;
  sourceUnit?: CadSourceUnit;
  colorHex?: string;
  visibilityGroup?: string;
  defaultVisibility?: string;
  attachToTree?: boolean;
  replaceExisting?: boolean;
  persist?: boolean;
}

export const IDENTITY_COL_MAJOR_16: readonly number[] = [
  1, 0, 0, 0,
  0, 1, 0, 0,
  0, 0, 1, 0,
  0, 0, 0, 1,
];

const CAD_FILE_EXT_RE =
  /\.(step|stp|stl|glb|gltf|obj|ply|iges|igs|urdf|msim|zip|json|xml)$/i;

function cleanZero(val: number): number {
  return Math.abs(val) < 1e-12 ? 0 : val;
}

function assertFiniteVec3(vec: readonly number[], label: string): void {
  if (!Array.isArray(vec) || vec.length !== 3) {
    throw new Error(`${label} must be a 3-element vector`);
  }
  for (let i = 0; i < 3; i += 1) {
    if (typeof vec[i] !== "number" || !Number.isFinite(vec[i])) {
      throw new Error(`${label}[${i}] must be a finite number`);
    }
  }
}

function normalizeIdentifierCore(raw: string): string {
  const stem = raw.trim().replace(CAD_FILE_EXT_RE, "").toLowerCase();
  const replaced = stem
    .replace(/[^a-z0-9-]+/g, "_")
    .replace(/_*-_*/g, "-")
    .replace(/_+/g, "_")
    .replace(/-+/g, "-");
  return replaced.replace(/^[0-9_-]+/, "").replace(/[_-]+$/, "");
}

/**
 * Convert an arbitrary CAD filename or user label into a backend-safe identifier
 * matching `^[A-Za-z0-9_-]+$` with no leading digit.
 */
export function sanitizeIdentifier(raw: string, fallback = "part"): string {
  const cleaned = normalizeIdentifierCore(raw);
  if (cleaned.length > 0) {
    return cleaned;
  }
  const cleanFallback = normalizeIdentifierCore(fallback);
  return cleanFallback.length > 0 ? cleanFallback : "part";
}

/**
 * Compute 3D Euclidean distance and signed `(ΔX, ΔY, ΔZ)` vector from `p1` to `p2` in mm.
 */
export function computeDistanceMeasurement3D(
  p1: Vec3,
  p2: Vec3,
): DistanceMeasurement3DDTO {
  assertFiniteVec3(p1, "p1");
  assertFiniteVec3(p2, "p2");

  const dx = cleanZero(p2[0] - p1[0]);
  const dy = cleanZero(p2[1] - p1[1]);
  const dz = cleanZero(p2[2] - p1[2]);
  const distanceMm = cleanZero(Math.hypot(dx, dy, dz));

  return {
    p1: [cleanZero(p1[0]), cleanZero(p1[1]), cleanZero(p1[2])],
    p2: [cleanZero(p2[0]), cleanZero(p2[1]), cleanZero(p2[2])],
    distanceMm,
    deltaXyzMm: [dx, dy, dz],
  };
}

/**
 * Transform a link's local CAD bounding point (`centroid`, `bottom_center`, `top_center`,
 * `bbox_min`, `bbox_max`) into World Space via its 16-float column-major FK matrix.
 */
export function computeSnapTargetWorldPoint(
  linkWorldMatrixColMajor: readonly number[],
  bounds: CadBoundsDTO,
  mode: SnapTargetMode,
): Vec3 {
  let localPoint: Vec3;
  switch (mode) {
    case "centroid":
      localPoint = bounds.centroid_mm;
      break;
    case "bottom_center":
      localPoint = bounds.bottom_center_mm;
      break;
    case "top_center":
      localPoint = bounds.top_center_mm;
      break;
    case "bbox_min":
      localPoint = bounds.bbox_min_mm;
      break;
    case "bbox_max":
      localPoint = bounds.bbox_max_mm;
      break;
  }
  assertFiniteVec3(localPoint, `bounds.${mode}`);
  return localOriginToWorldTransform(
    linkWorldMatrixColMajor,
    localPoint,
    [0, 0, 0],
  ).position;
}

/**
 * Convert a target World Space point into parent-local `origin_xyz` (mm) while
 * preserving `keepRotationRpy` (deg, defaults to `[0, 0, 0]`).
 */
export function worldPointToParentLocalOrigin(
  parentWorldMatrixColMajor: readonly number[] | undefined,
  targetWorldPoint: Vec3,
  keepRotationRpy: Vec3 = [0, 0, 0],
): { originXyz: Vec3; originRpy: Vec3 } {
  assertFiniteVec3(targetWorldPoint, "targetWorldPoint");
  assertFiniteVec3(keepRotationRpy, "keepRotationRpy");

  const parentMat = parentWorldMatrixColMajor ?? IDENTITY_COL_MAJOR_16;
  const local = worldTransformToLocalOrigin(
    parentMat,
    targetWorldPoint,
    fixedRpyDegToRotationMatrix([0, 0, 0]),
  );

  return {
    originXyz: local.origin_xyz,
    originRpy: [
      cleanZero(keepRotationRpy[0]),
      cleanZero(keepRotationRpy[1]),
      cleanZero(keepRotationRpy[2]),
    ],
  };
}

/**
 * Compute world-space joint pivot and unit positive-motion axis direction vector
 * (`T_world = T_parent @ T_origin`, `axisDirWorld = R_world * (normalize(axis) * sign)`).
 */
export function computeJointAxisVisualWorld(
  parentWorldMatrixColMajor: readonly number[] | undefined,
  joint: JointInfoDTO,
): {
  pivotWorld: Vec3;
  axisDirWorld: Vec3;
  isRevolute: boolean;
  isPrismatic: boolean;
} {
  const parentMat = parentWorldMatrixColMajor ?? IDENTITY_COL_MAJOR_16;
  const originXyz: Vec3 = joint.origin_xyz ?? [0, 0, 0];
  const originRpy: Vec3 = joint.origin_rpy ?? [0, 0, 0];

  const worldJointPose = localOriginToWorldTransform(
    parentMat,
    originXyz,
    originRpy,
  );

  const rawAxis: Vec3 = joint.axis ?? [0, 0, 1];
  assertFiniteVec3(rawAxis, "joint.axis");
  const norm = Math.hypot(rawAxis[0], rawAxis[1], rawAxis[2]);
  const unitLocal: Vec3 =
    norm > 1e-12
      ? [rawAxis[0] / norm, rawAxis[1] / norm, rawAxis[2] / norm]
      : [0, 0, 1];

  const sign = joint.sign === -1 ? -1 : 1;
  const signedLocal: Vec3 = [
    unitLocal[0] * sign,
    unitLocal[1] * sign,
    unitLocal[2] * sign,
  ];

  const r = worldJointPose.rotation3x3;
  const wx = r[0][0] * signedLocal[0] + r[0][1] * signedLocal[1] + r[0][2] * signedLocal[2];
  const wy = r[1][0] * signedLocal[0] + r[1][1] * signedLocal[1] + r[1][2] * signedLocal[2];
  const wz = r[2][0] * signedLocal[0] + r[2][1] * signedLocal[1] + r[2][2] * signedLocal[2];
  const wNorm = Math.hypot(wx, wy, wz) || 1;

  return {
    pivotWorld: worldJointPose.position,
    axisDirWorld: [
      cleanZero(wx / wNorm),
      cleanZero(wy / wNorm),
      cleanZero(wz / wNorm),
    ],
    isRevolute: joint.type === "revolute",
    isPrismatic: joint.type === "prismatic",
  };
}

/**
 * Build the exact M7 §2.2 CAD asset upload URL `/api/machines/{id}/cad-assets?...`.
 */
export function buildCadUploadUrl(
  machineId: string,
  params: CadUploadUrlParams,
): string {
  const qs = new URLSearchParams();
  qs.set("filename", params.filename);

  const setIfNonEmpty = (key: string, val: string | undefined) => {
    if (typeof val === "string") {
      const trimmed = val.trim();
      if (trimmed.length > 0) {
        qs.set(key, trimmed);
      }
    }
  };

  setIfNonEmpty("link_id", params.linkId);
  setIfNonEmpty("parent_link_id", params.parentLinkId);
  setIfNonEmpty("joint_type", params.jointType);
  setIfNonEmpty("axis_name", params.axisName);
  setIfNonEmpty("source_unit", params.sourceUnit);
  setIfNonEmpty("color_hex", params.colorHex);
  setIfNonEmpty("visibility_group", params.visibilityGroup);
  setIfNonEmpty("default_visibility", params.defaultVisibility);

  if (typeof params.attachToTree === "boolean") {
    qs.set("attach_to_tree", String(params.attachToTree));
  }
  if (typeof params.replaceExisting === "boolean") {
    qs.set("replace_existing", String(params.replaceExisting));
  }
  if (typeof params.persist === "boolean") {
    qs.set("persist", String(params.persist));
  }

  return `/api/machines/${encodeURIComponent(machineId)}/cad-assets?${qs.toString()}`;
}

/**
 * Build the `.glb` mesh asset URL with optional `?rev=` cache-buster after Pivot-Only re-centering
 * and optional per-session `?tool_id=` override during multi-tool `M6` playback.
 */
export function buildBodyMeshUrl(
  machineId: string,
  bodyId: string,
  meshRevision?: unknown,
  toolId?: string | null,
): string {
  const base = `/api/machines/${encodeURIComponent(machineId)}/meshes/${encodeURIComponent(bodyId)}.glb`;
  const rev =
    typeof meshRevision === "number" && Number.isFinite(meshRevision)
      ? Math.trunc(meshRevision)
      : 0;
  const cleanToolId = typeof toolId === "string" ? toolId.trim() : "";
  const qs = new URLSearchParams();
  if (rev > 0) {
    qs.set("rev", String(rev));
  }
  if (cleanToolId.length > 0) {
    qs.set("tool_id", cleanToolId);
  }
  const query = qs.toString();
  return query.length > 0 ? `${base}?${query}` : base;
}

function isCadBoundsLike(raw: unknown): raw is CadBoundsDTO {
  if (!raw || typeof raw !== "object") return false;
  const b = raw as Partial<CadBoundsDTO>;
  return (
    Array.isArray(b.bbox_min_mm) &&
    b.bbox_min_mm.length === 3 &&
    Array.isArray(b.bbox_max_mm) &&
    b.bbox_max_mm.length === 3 &&
    Array.isArray(b.centroid_mm) &&
    b.centroid_mm.length === 3 &&
    Array.isArray(b.bottom_center_mm) &&
    b.bottom_center_mm.length === 3 &&
    Array.isArray(b.top_center_mm) &&
    b.top_center_mm.length === 3
  );
}

/**
 * Return `link.cad_bounds` when available, or derive exact local bounds for `box` / `cylinder` primitives.
 */
export function inferLinkCadBounds(link: LinkSpecDTO | undefined): CadBoundsDTO | null {
  if (!link) return null;
  if (isCadBoundsLike(link.cad_bounds)) {
    return link.cad_bounds;
  }

  const geom = link.geometry;
  if (!geom) return null;

  if (
    geom.type === "box" &&
    Array.isArray(geom.size) &&
    geom.size.length === 3 &&
    geom.size.every((v) => typeof v === "number" && Number.isFinite(v) && v > 0)
  ) {
    const [sx, sy, sz] = geom.size as Vec3;
    const hx = sx * 0.5;
    const hy = sy * 0.5;
    const hz = sz * 0.5;
    return {
      bbox_min_mm: [-hx, -hy, -hz],
      bbox_max_mm: [hx, hy, hz],
      bbox_extents_mm: [sx, sy, sz],
      centroid_mm: [0, 0, 0],
      bottom_center_mm: [0, 0, -hz],
      top_center_mm: [0, 0, hz],
      vertex_count: 8,
      face_count: 12,
      is_watertight: true,
    };
  }

  if (
    geom.type === "cylinder" &&
    typeof geom.radius === "number" &&
    Number.isFinite(geom.radius) &&
    geom.radius > 0 &&
    typeof geom.length === "number" &&
    Number.isFinite(geom.length) &&
    geom.length > 0
  ) {
    const r = geom.radius;
    const hz = geom.length * 0.5;
    return {
      bbox_min_mm: [-r, -r, -hz],
      bbox_max_mm: [r, r, hz],
      bbox_extents_mm: [r * 2, r * 2, geom.length],
      centroid_mm: [0, 0, 0],
      bottom_center_mm: [0, 0, -hz],
      top_center_mm: [0, 0, hz],
      vertex_count: 0,
      face_count: 0,
      is_watertight: true,
    };
  }

  return null;
}

/**
 * Resolve mount `(parentLink, originXyz, originRpy)` from a 3D viewport surface pick hit.
 */
export function resolveMountOriginFromWorldPick(
  links: readonly LinkSpecDTO[],
  linkMatrices: Record<string, number[]> | undefined,
  hitBodyId: string,
  fallbackParentLink: string,
  pointWorld: Vec3,
  keepRotationRpy: Vec3 = [0, 0, 0],
): { parentLink: string; originXyz: Vec3; originRpy: Vec3 } {
  const hasHitLink = links.some((l) => l.id === hitBodyId);
  const parentLink = hasHitLink ? hitBodyId : fallbackParentLink;
  const mat = linkMatrices?.[parentLink];
  const parentMat =
    Array.isArray(mat) && mat.length === 16 ? mat : undefined;
  const local = worldPointToParentLocalOrigin(
    parentMat,
    pointWorld,
    keepRotationRpy,
  );
  return {
    parentLink,
    originXyz: local.originXyz,
    originRpy: local.originRpy,
  };
}

/**
 * Find the single kinematic root link ID (not referenced as `joint.child`).
 */
export function getRootLinkId(
  links: readonly LinkSpecDTO[],
  joints: readonly JointInfoDTO[],
): string | null {
  const childIds = new Set<string>();
  for (const j of joints) {
    if (j.child) childIds.add(j.child);
  }
  const root = links.find((l) => !childIds.has(l.id));
  return root ? root.id : (links[0]?.id ?? null);
}

/**
 * Collect `rootId` and all descendant link IDs in the kinematic tree (for cycle-free reparenting).
 */
export function getDescendantLinkIds(
  rootId: string,
  joints: readonly JointInfoDTO[],
): Set<string> {
  const visited = new Set<string>([rootId]);
  const queue: string[] = [rootId];
  while (queue.length > 0) {
    const curr = queue.shift()!;
    for (const j of joints) {
      if (j.parent === curr && j.child && !visited.has(j.child)) {
        visited.add(j.child);
        queue.push(j.child);
      }
    }
  }
  return visited;
}
