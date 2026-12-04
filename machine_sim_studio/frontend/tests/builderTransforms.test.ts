import assert from "node:assert/strict";
import test from "node:test";

import type { Vec3 } from "../src/types/sim.ts";
import {
  fixedRpyDegToRotationMatrix,
  localOriginToWorldTransform,
  quaternionToRotationMatrix,
  rigidTransformToColMajor16,
  rotationMatrixToFixedRpyDeg,
  rotationMatrixToQuaternion,
  worldTransformToLocalOrigin,
} from "../src/utils/builderTransforms.ts";
import type { Mat3RowMajor } from "../src/utils/builderTransforms.ts";

function matMul3(a: Mat3RowMajor, b: Mat3RowMajor): Mat3RowMajor {
  const out: Mat3RowMajor = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
    }
  }
  return out;
}

function matDet3(m: Mat3RowMajor): number {
  return (
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
    m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
  );
}

function assertMat3Close(
  actual: Mat3RowMajor,
  expected: Mat3RowMajor,
  tol = 1e-10,
  label = "Mat3",
): void {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const diff = Math.abs(actual[r][c] - expected[r][c]);
      assert.ok(
        diff <= tol,
        `${label}[${r}][${c}] mismatch: actual=${actual[r][c]}, expected=${expected[r][c]}, diff=${diff}`,
      );
    }
  }
}

function assertVec3Close(
  actual: Vec3,
  expected: Vec3,
  tol = 1e-9,
  label = "Vec3",
): void {
  for (let i = 0; i < 3; i++) {
    const diff = Math.abs(actual[i] - expected[i]);
    assert.ok(
      diff <= tol,
      `${label}[${i}] mismatch: actual=${actual[i]}, expected=${expected[i]}, diff=${diff}`,
    );
  }
}

function assertOrthonormalRightHanded(r: Mat3RowMajor, label = "R"): void {
  const rt: Mat3RowMajor = [
    [r[0][0], r[1][0], r[2][0]],
    [r[0][1], r[1][1], r[2][1]],
    [r[0][2], r[1][2], r[2][2]],
  ];
  const prod = matMul3(rt, r);
  assertMat3Close(
    prod,
    [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ],
    1e-10,
    `${label}^T * ${label}`,
  );
  assert.ok(
    Math.abs(matDet3(r) - 1.0) < 1e-10,
    `${label} determinant must be +1, got ${matDet3(r)}`,
  );
}

test("fixedRpyDegToRotationMatrix follows strict Rz(yaw) @ Ry(pitch) @ Rx(roll) right-handed convention", () => {
  // Identity
  assertMat3Close(fixedRpyDegToRotationMatrix([0, 0, 0]), [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ]);

  // Pure +90 deg Roll (Rx(+90))
  assertMat3Close(fixedRpyDegToRotationMatrix([90, 0, 0]), [
    [1, 0, 0],
    [0, 0, -1],
    [0, 1, 0],
  ]);

  // Pure +90 deg Pitch (Ry(+90))
  assertMat3Close(fixedRpyDegToRotationMatrix([0, 90, 0]), [
    [0, 0, 1],
    [0, 1, 0],
    [-1, 0, 0],
  ]);

  // Pure +90 deg Yaw (Rz(+90))
  assertMat3Close(fixedRpyDegToRotationMatrix([0, 0, 90]), [
    [0, -1, 0],
    [1, 0, 0],
    [0, 0, 1],
  ]);

  // Explicit order check: Rz(yaw) @ Ry(pitch) @ Rx(roll) vs independent single-axis multiplication
  const roll = 27.5;
  const pitch = -41.25;
  const yaw = 118.0;
  const rx = fixedRpyDegToRotationMatrix([roll, 0, 0]);
  const ry = fixedRpyDegToRotationMatrix([0, pitch, 0]);
  const rz = fixedRpyDegToRotationMatrix([0, 0, yaw]);
  const expected = matMul3(rz, matMul3(ry, rx));
  const actual = fixedRpyDegToRotationMatrix([roll, pitch, yaw]);
  assertOrthonormalRightHanded(actual, "R_combined");
  assertMat3Close(actual, expected, 1e-12, "Rz@Ry@Rx");
});

test("fixedRpyDegToRotationMatrix <-> rotationMatrixToFixedRpyDeg round-trip across general 3D orientations", () => {
  const cases: Vec3[] = [
    [0, 0, 0],
    [90, 0, 0],
    [0, -8, 0],
    [0, 0, -90],
    [30, 45, 60],
    [-35.5, 22.75, -142.25],
    [179, -85, -179],
    [-120, 72.5, 135],
    [15, -89.9, -45],
    [-75, 89.9, 110],
  ];

  for (const rpy of cases) {
    const r = fixedRpyDegToRotationMatrix(rpy);
    assertOrthonormalRightHanded(r, `R(${rpy.join(",")})`);
    const recovered = rotationMatrixToFixedRpyDeg(r);
    for (const angle of recovered) {
      assert.ok(Number.isFinite(angle), `Non-finite angle recovered for ${rpy}`);
    }
    assertVec3Close(recovered, rpy, 1e-8, `round-trip RPY ${rpy.join(",")}`);
    const rRebuilt = fixedRpyDegToRotationMatrix(recovered);
    assertMat3Close(rRebuilt, r, 1e-10, `rebuilt R(${rpy.join(",")})`);
  }
});

test("rotationMatrixToFixedRpyDeg handles +/-90 deg pitch gimbal lock cleanly", () => {
  const gimbalCases: Vec3[] = [
    [0, 90, 0],
    [35, 90, 0],
    [35, 90, -20],
    [-110, 90, 145],
    [0, -90, 0],
    [-45, -90, 0],
    [-45, -90, 60],
    [130, -90, -140],
  ];

  for (const rpy of gimbalCases) {
    const rOrig = fixedRpyDegToRotationMatrix(rpy);
    const extracted = rotationMatrixToFixedRpyDeg(rOrig);

    assert.equal(extracted.length, 3);
    for (const v of extracted) {
      assert.ok(Number.isFinite(v), `Gimbal lock angle not finite for ${rpy}`);
    }
    assert.ok(
      Math.abs(extracted[1] - rpy[1]) < 1e-7,
      `Expected pitch ${rpy[1]}, got ${extracted[1]}`,
    );

    const rRebuilt = fixedRpyDegToRotationMatrix(extracted);
    assertMat3Close(
      rRebuilt,
      rOrig,
      1e-10,
      `gimbal lock matrix rebuild (${rpy.join(",")})`,
    );
  }
});

test("localOriginToWorldTransform <-> worldTransformToLocalOrigin round-trip under arbitrary rotated parent frames", () => {
  const parentPoses: Array<{ pos: Vec3; rpy: Vec3 }> = [
    { pos: [0, 0, 0], rpy: [0, 0, 0] },
    { pos: [185, -72.5, 255], rpy: [15, -32, 127] },
    { pos: [-90, 44.2, 118.5], rpy: [0, 90, 0] }, // parent itself at +90 pitch!
    { pos: [1250, -940, 350], rpy: [-90, -8, 180] },
  ];

  const localOrigins: Array<{ xyz: Vec3; rpy: Vec3 }> = [
    { xyz: [0, 0, 82], rpy: [0, 90, 0] }, // MR-AE20 J_Workhead_Mount
    { xyz: [-95, 0, -10], rpy: [0, -90, 0] }, // MR-AE20 J_Wheel_Mount
    { xyz: [-110, 0, -25], rpy: [0, -8, 0] }, // MR-AE20 J_Z
    { xyz: [12.345, -67.89, 234.56], rpy: [24.5, -51.2, 138.75] },
  ];

  for (const parent of parentPoses) {
    const parentRot = fixedRpyDegToRotationMatrix(parent.rpy);
    const parentColMajor16 = rigidTransformToColMajor16(parent.pos, parentRot);

    for (const local of localOrigins) {
      const world = localOriginToWorldTransform(
        parentColMajor16,
        local.xyz,
        local.rpy,
      );
      assertOrthonormalRightHanded(world.rotation3x3, "world.rotation3x3");

      const recovered = worldTransformToLocalOrigin(
        parentColMajor16,
        world.position,
        world.rotation3x3,
      );

      assertVec3Close(
        recovered.origin_xyz,
        local.xyz,
        1e-8,
        `origin_xyz round-trip parent=${parent.rpy.join(",")}`,
      );

      // Compare via rotation matrix so +/-90 deg pitch gimbal-lock equivalents also verify strictly
      const expectedLocalRot = fixedRpyDegToRotationMatrix(local.rpy);
      const recoveredLocalRot = fixedRpyDegToRotationMatrix(recovered.origin_rpy);
      assertMat3Close(
        recoveredLocalRot,
        expectedLocalRot,
        1e-10,
        `origin_rpy rotation round-trip local=${local.rpy.join(",")}`,
      );
    }
  }
});

test("worldTransformToLocalOrigin maps world Gizmo drag into rotated parent frame accurately", () => {
  // Parent link at world (100, 200, 50) rotated +90 deg around +Z:
  //   parent +X = world +Y, parent +Y = world -X, parent +Z = world +Z
  const parentColMajor16 = rigidTransformToColMajor16(
    [100, 200, 50],
    fixedRpyDegToRotationMatrix([0, 0, 90]),
  );

  // Joint starts at local origin_xyz = [10, 0, 5], origin_rpy = [0, 0, 0]
  // World position is (100, 200 + 10, 50 + 5) = (100, 210, 55)
  const initialWorld = localOriginToWorldTransform(
    parentColMajor16,
    [10, 0, 5],
    [0, 0, 0],
  );
  assertVec3Close(initialWorld.position, [100, 210, 55], 1e-9);

  // User drags Gizmo +25 mm along World +X -> target world pos = (125, 210, 55)
  // Since parent +Y = world -X, +25 mm in World +X must be -25 mm along parent Y!
  const dragged = worldTransformToLocalOrigin(
    parentColMajor16,
    [125, 210, 55],
    initialWorld.rotation3x3,
  );
  assertVec3Close(dragged.origin_xyz, [10, -25, 5], 1e-9);
  assertVec3Close(dragged.origin_rpy, [0, 0, 0], 1e-8);
});

test("rotationMatrixToQuaternion <-> quaternionToRotationMatrix round-trip including 180 deg rotations", () => {
  const cases: Vec3[] = [
    [0, 0, 0],
    [180, 0, 0],
    [0, 180, 0],
    [0, 0, 180],
    [90, -90, 45],
    [-33.3, 61.8, -147.2],
  ];

  for (const rpy of cases) {
    const rOrig = fixedRpyDegToRotationMatrix(rpy);
    const q = rotationMatrixToQuaternion(rOrig);
    const norm = Math.hypot(q[0], q[1], q[2], q[3]);
    assert.ok(Math.abs(norm - 1.0) < 1e-10, `Quaternion norm must be 1, got ${norm}`);

    const rRebuilt = quaternionToRotationMatrix(q);
    assertMat3Close(rRebuilt, rOrig, 1e-10, `quat round-trip (${rpy.join(",")})`);
  }
});

test("builderTransforms rejects invalid matrix dimensions and non-finite inputs", () => {
  assert.throws(
    () => localOriginToWorldTransform([1, 0, 0], [0, 0, 0], [0, 0, 0]),
    /16/,
  );
  assert.throws(
    () =>
      worldTransformToLocalOrigin(
        new Array(16).fill(Number.NaN),
        [0, 0, 0],
        fixedRpyDegToRotationMatrix([0, 0, 0]),
      ),
    /finite/i,
  );
  assert.throws(
    () => fixedRpyDegToRotationMatrix([Number.NaN, 0, 0]),
    /finite/i,
  );
});
