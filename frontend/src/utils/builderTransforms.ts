/**
 * Pure TypeScript SE(3) rigid-transform and fixed-axis RPY math helpers for the
 * M4 Visual Machine Builder 3D Gizmo.
 *
 * Strictly aligned with `docs/contracts/kinematics-and-frames.v1.1.md` §1 & §3:
 * - Right-handed Cartesian frames (`det(R) = +1`), length in `mm`, angles in `deg`.
 * - Fixed-axis RPY `[roll, pitch, yaw]` in `deg`:
 *     `R_origin = Rz(yaw) @ Ry(pitch) @ Rx(roll)`
 * - Joint origin world pose:
 *     `T_origin_world = T_parent @ T_origin`
 * - Inverse mapping from dragged world pose back to parent-local origin:
 *     `T_origin = T_parent^-1 @ T_origin_world`
 *
 * Zero Three.js runtime dependency so native Node 22 `node --test` executes directly.
 */

import type { Vec3 } from "../types/sim.ts";

export type Mat3RowMajor = [Vec3, Vec3, Vec3];
export type QuatXYZW = [number, number, number, number];

export interface RigidPose {
  position: Vec3;
  rotation3x3: Mat3RowMajor;
}

export interface LocalJointOrigin {
  origin_xyz: Vec3;
  origin_rpy: Vec3;
}

const DEG_TO_RAD = Math.PI / 180;
const RAD_TO_DEG = 180 / Math.PI;
const GIMBAL_LOCK_EPS = 1e-7;

function cleanZero(val: number): number {
  return Math.abs(val) < 1e-12 ? 0 : val;
}

function assertFiniteVec3(vec: readonly number[], label: string): void {
  if (!Array.isArray(vec) || vec.length !== 3) {
    throw new Error(`${label} must be a 3-element vector`);
  }
  for (let i = 0; i < 3; i++) {
    if (typeof vec[i] !== "number" || !Number.isFinite(vec[i])) {
      throw new Error(`${label}[${i}] must be a finite number`);
    }
  }
}

function assertFiniteMat3(rot: Mat3RowMajor, label: string): void {
  if (!Array.isArray(rot) || rot.length !== 3) {
    throw new Error(`${label} must be a 3x3 row-major matrix`);
  }
  for (let r = 0; r < 3; r++) {
    assertFiniteVec3(rot[r], `${label}[${r}]`);
  }
}

function assertFiniteColMajor16(m16: readonly number[], label: string): void {
  if (!Array.isArray(m16) || m16.length !== 16) {
    throw new Error(`${label} must be a 16-element column-major 4x4 matrix`);
  }
  for (let i = 0; i < 16; i++) {
    if (typeof m16[i] !== "number" || !Number.isFinite(m16[i])) {
      throw new Error(`${label}[${i}] must be a finite number`);
    }
  }
}

function matMul3(a: Mat3RowMajor, b: Mat3RowMajor): Mat3RowMajor {
  return [
    [
      a[0][0] * b[0][0] + a[0][1] * b[1][0] + a[0][2] * b[2][0],
      a[0][0] * b[0][1] + a[0][1] * b[1][1] + a[0][2] * b[2][1],
      a[0][0] * b[0][2] + a[0][1] * b[1][2] + a[0][2] * b[2][2],
    ],
    [
      a[1][0] * b[0][0] + a[1][1] * b[1][0] + a[1][2] * b[2][0],
      a[1][0] * b[0][1] + a[1][1] * b[1][1] + a[1][2] * b[2][1],
      a[1][0] * b[0][2] + a[1][1] * b[1][2] + a[1][2] * b[2][2],
    ],
    [
      a[2][0] * b[0][0] + a[2][1] * b[1][0] + a[2][2] * b[2][0],
      a[2][0] * b[0][1] + a[2][1] * b[1][1] + a[2][2] * b[2][1],
      a[2][0] * b[0][2] + a[2][1] * b[1][2] + a[2][2] * b[2][2],
    ],
  ];
}

function transpose3(m: Mat3RowMajor): Mat3RowMajor {
  return [
    [m[0][0], m[1][0], m[2][0]],
    [m[0][1], m[1][1], m[2][1]],
    [m[0][2], m[1][2], m[2][2]],
  ];
}

function matVecMul3(m: Mat3RowMajor, v: Vec3): Vec3 {
  return [
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
  ];
}

/**
 * Convert fixed-axis roll-pitch-yaw `[roll, pitch, yaw]` (deg) to a 3x3 row-major
 * right-handed rotation matrix `Rz(yaw) @ Ry(pitch) @ Rx(roll)`.
 */
export function fixedRpyDegToRotationMatrix(rpyDeg: Vec3): Mat3RowMajor {
  assertFiniteVec3(rpyDeg, "rpyDeg");

  const roll = rpyDeg[0] * DEG_TO_RAD;
  const pitch = rpyDeg[1] * DEG_TO_RAD;
  const yaw = rpyDeg[2] * DEG_TO_RAD;

  const cr = Math.cos(roll);
  const sr = Math.sin(roll);
  const cp = Math.cos(pitch);
  const sp = Math.sin(pitch);
  const cy = Math.cos(yaw);
  const sy = Math.sin(yaw);

  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

/**
 * Extract fixed-axis `[roll, pitch, yaw]` (deg) from a 3x3 row-major rotation matrix
 * matching `R = Rz(yaw) @ Ry(pitch) @ Rx(roll)`, with singularity-safe handling at
 * pitch = ±90 deg gimbal lock.
 */
export function rotationMatrixToFixedRpyDeg(rot3x3: Mat3RowMajor): Vec3 {
  assertFiniteMat3(rot3x3, "rot3x3");

  const r00 = rot3x3[0][0];
  const r01 = rot3x3[0][1];
  const r10 = rot3x3[1][0];
  const r11 = rot3x3[1][1];
  const r20 = rot3x3[2][0];
  const r21 = rot3x3[2][1];
  const r22 = rot3x3[2][2];

  const cosPitch = Math.hypot(r00, r10);
  const pitchRad = Math.atan2(-r20, cosPitch);

  let rollRad: number;
  let yawRad: number;

  if (cosPitch > GIMBAL_LOCK_EPS) {
    rollRad = Math.atan2(r21, r22);
    yawRad = Math.atan2(r10, r00);
  } else if (-r20 >= 0) {
    // Pitch = +90 deg: R01 = sin(roll - yaw), R11 = cos(roll - yaw); fix yaw = 0
    rollRad = Math.atan2(r01, r11);
    yawRad = 0;
  } else {
    // Pitch = -90 deg: R01 = -sin(roll + yaw), R11 = cos(roll + yaw); fix yaw = 0
    rollRad = Math.atan2(-r01, r11);
    yawRad = 0;
  }

  return [
    cleanZero(rollRad * RAD_TO_DEG),
    cleanZero(pitchRad * RAD_TO_DEG),
    cleanZero(yawRad * RAD_TO_DEG),
  ];
}

/**
 * Unpack a 16-element column-major 4x4 rigid transform (Three.js / SimStateFrame
 * `link_matrices` layout) into `{ position, rotation3x3 }`.
 */
export function colMajor16ToRigidTransform(m16: readonly number[]): RigidPose {
  assertFiniteColMajor16(m16, "parentColMajor16");
  return {
    position: [m16[12], m16[13], m16[14]],
    rotation3x3: [
      [m16[0], m16[4], m16[8]],
      [m16[1], m16[5], m16[9]],
      [m16[2], m16[6], m16[10]],
    ],
  };
}

/**
 * Pack `{ position, rotation3x3 }` into a 16-element column-major 4x4 rigid matrix.
 */
export function rigidTransformToColMajor16(
  position: Vec3,
  rotation3x3: Mat3RowMajor,
): number[] {
  assertFiniteVec3(position, "position");
  assertFiniteMat3(rotation3x3, "rotation3x3");
  return [
    rotation3x3[0][0],
    rotation3x3[1][0],
    rotation3x3[2][0],
    0,
    rotation3x3[0][1],
    rotation3x3[1][1],
    rotation3x3[2][1],
    0,
    rotation3x3[0][2],
    rotation3x3[1][2],
    rotation3x3[2][2],
    0,
    position[0],
    position[1],
    position[2],
    1,
  ];
}

/**
 * Compute world-frame pose of a joint's origin frame (`T_world = T_parent @ T_origin`)
 * so the 3D TransformControls Gizmo anchors directly at the joint origin.
 */
export function localOriginToWorldTransform(
  parentColMajor16: readonly number[],
  originXyz: Vec3,
  originRpyDeg: Vec3,
): RigidPose {
  const parent = colMajor16ToRigidTransform(parentColMajor16);
  assertFiniteVec3(originXyz, "originXyz");
  const rLocal = fixedRpyDegToRotationMatrix(originRpyDeg);

  const rotatedOffset = matVecMul3(parent.rotation3x3, originXyz);
  const position: Vec3 = [
    cleanZero(parent.position[0] + rotatedOffset[0]),
    cleanZero(parent.position[1] + rotatedOffset[1]),
    cleanZero(parent.position[2] + rotatedOffset[2]),
  ];
  const rotation3x3 = matMul3(parent.rotation3x3, rLocal);

  return { position, rotation3x3 };
}

/**
 * Convert a dragged world-frame pose back into parent-local `origin_xyz` (mm) and
 * fixed-axis `origin_rpy` (deg) via exact rigid inverse `T_local = T_parent^-1 @ T_world`.
 */
export function worldTransformToLocalOrigin(
  parentColMajor16: readonly number[],
  targetWorldPos: Vec3,
  targetWorldRot3x3: Mat3RowMajor,
): LocalJointOrigin {
  const parent = colMajor16ToRigidTransform(parentColMajor16);
  assertFiniteVec3(targetWorldPos, "targetWorldPos");
  assertFiniteMat3(targetWorldRot3x3, "targetWorldRot3x3");

  const rParentT = transpose3(parent.rotation3x3);
  const deltaWorld: Vec3 = [
    targetWorldPos[0] - parent.position[0],
    targetWorldPos[1] - parent.position[1],
    targetWorldPos[2] - parent.position[2],
  ];
  const localPosRaw = matVecMul3(rParentT, deltaWorld);
  const localRot = matMul3(rParentT, targetWorldRot3x3);

  return {
    origin_xyz: [
      cleanZero(localPosRaw[0]),
      cleanZero(localPosRaw[1]),
      cleanZero(localPosRaw[2]),
    ],
    origin_rpy: rotationMatrixToFixedRpyDeg(localRot),
  };
}

/**
 * Convert a 3x3 row-major right-handed rotation matrix to unit Hamilton quaternion `[x, y, z, w]`
 * (matching `THREE.Quaternion`) using Shepperd's branch-stable method.
 */
export function rotationMatrixToQuaternion(rot3x3: Mat3RowMajor): QuatXYZW {
  assertFiniteMat3(rot3x3, "rot3x3");

  const r00 = rot3x3[0][0];
  const r01 = rot3x3[0][1];
  const r02 = rot3x3[0][2];
  const r10 = rot3x3[1][0];
  const r11 = rot3x3[1][1];
  const r12 = rot3x3[1][2];
  const r20 = rot3x3[2][0];
  const r21 = rot3x3[2][1];
  const r22 = rot3x3[2][2];

  const trace = r00 + r11 + r22;
  let x: number;
  let y: number;
  let z: number;
  let w: number;

  if (trace > 0) {
    const s = 2 * Math.sqrt(Math.max(0, trace + 1));
    w = 0.25 * s;
    x = (r21 - r12) / s;
    y = (r02 - r20) / s;
    z = (r10 - r01) / s;
  } else if (r00 > r11 && r00 > r22) {
    const s = 2 * Math.sqrt(Math.max(0, 1 + r00 - r11 - r22));
    w = (r21 - r12) / s;
    x = 0.25 * s;
    y = (r01 + r10) / s;
    z = (r02 + r20) / s;
  } else if (r11 > r22) {
    const s = 2 * Math.sqrt(Math.max(0, 1 + r11 - r00 - r22));
    w = (r02 - r20) / s;
    x = (r01 + r10) / s;
    y = 0.25 * s;
    z = (r12 + r21) / s;
  } else {
    const s = 2 * Math.sqrt(Math.max(0, 1 + r22 - r00 - r11));
    w = (r10 - r01) / s;
    x = (r02 + r20) / s;
    y = (r12 + r21) / s;
    z = 0.25 * s;
  }

  const invNorm = 1 / (Math.hypot(x, y, z, w) || 1);
  return [
    cleanZero(x * invNorm),
    cleanZero(y * invNorm),
    cleanZero(z * invNorm),
    cleanZero(w * invNorm),
  ];
}

/**
 * Convert Hamilton quaternion `[x, y, z, w]` (matching `THREE.Quaternion`) to a
 * 3x3 row-major right-handed rotation matrix.
 */
export function quaternionToRotationMatrix(quat: QuatXYZW): Mat3RowMajor {
  if (!Array.isArray(quat) || quat.length !== 4) {
    throw new Error("quat must be a 4-element [x, y, z, w] tuple");
  }
  for (let i = 0; i < 4; i++) {
    if (typeof quat[i] !== "number" || !Number.isFinite(quat[i])) {
      throw new Error(`quat[${i}] must be a finite number`);
    }
  }
  const norm = Math.hypot(quat[0], quat[1], quat[2], quat[3]);
  if (norm <= 1e-12) {
    throw new Error("quat must be non-zero");
  }
  const x = quat[0] / norm;
  const y = quat[1] / norm;
  const z = quat[2] / norm;
  const w = quat[3] / norm;

  const xx = x * x;
  const yy = y * y;
  const zz = z * z;
  const xy = x * y;
  const xz = x * z;
  const yz = y * z;
  const wx = w * x;
  const wy = w * y;
  const wz = w * z;

  return [
    [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
    [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
    [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
  ];
}

/**
 * Round a Vec3 cleanly to fixed decimal places for UI inputs and WS payloads.
 */
export function roundVec3(vec: Vec3, decimals = 3): Vec3 {
  const factor = 10 ** decimals;
  return [
    cleanZero(Math.round(vec[0] * factor) / factor),
    cleanZero(Math.round(vec[1] * factor) / factor),
    cleanZero(Math.round(vec[2] * factor) / factor),
  ];
}
