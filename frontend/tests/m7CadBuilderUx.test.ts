import assert from "node:assert/strict";
import test from "node:test";

import type {
  CadBoundsDTO,
  JointInfoDTO,
  LinkSpecDTO,
  Vec3,
} from "../src/types/sim.ts";
import {
  fixedRpyDegToRotationMatrix,
  localOriginToWorldTransform,
  rigidTransformToColMajor16,
} from "../src/utils/builderTransforms.ts";
import {
  buildBodyMeshUrl,
  buildCadUploadUrl,
  computeDistanceMeasurement3D,
  computeJointAxisVisualWorld,
  computeSnapTargetWorldPoint,
  inferLinkCadBounds,
  resolveMountOriginFromWorldPick,
  sanitizeIdentifier,
  worldPointToParentLocalOrigin,
} from "../src/utils/cadBuilderHelpers.ts";

function assertVec3Close(
  actual: Vec3,
  expected: Vec3,
  tol = 1e-9,
  label = "Vec3",
): void {
  for (let i = 0; i < 3; i += 1) {
    const diff = Math.abs(actual[i] - expected[i]);
    assert.ok(
      diff <= tol,
      `${label}[${i}] mismatch: actual=${actual[i]}, expected=${expected[i]}, diff=${diff}`,
    );
  }
}

test("sanitizeIdentifier converts messy CAD filenames into safe backend identifiers", () => {
  const cases: Array<{ raw: string; fallback?: string; expected: string }> = [
    { raw: "01 Spindle Head (V2).STEP", expected: "spindle_head_v2" },
    { raw: "01-Spindle Head (Rev.B).STEP", expected: "spindle_head_rev_b" },
    { raw: "   42__Upper Ram / Housing [Final].stp  ", expected: "upper_ram_housing_final" },
    { raw: "table.stl", expected: "table" },
    { raw: "Workpiece_Chuck-02.glb", expected: "workpiece_chuck-02" },
    { raw: "my_part.obj", expected: "my_part" },
    { raw: "12345.ply", expected: "part" },
    { raw: "   !@#$%^&*()  ", fallback: "custom_link", expected: "custom_link" },
    { raw: "", fallback: "09-Bad Fallback!", expected: "bad_fallback" },
  ];

  const safeIdRe = /^[A-Za-z0-9_-]+$/;
  for (const c of cases) {
    const out = sanitizeIdentifier(c.raw, c.fallback);
    assert.equal(out, c.expected, `Failed for raw="${c.raw}"`);
    assert.match(out, safeIdRe, `Must match safe identifier regex: ${out}`);
    assert.ok(!/^[0-9]/.test(out), `Must not start with leading digit: ${out}`);
  }
});

test("computeDistanceMeasurement3D computes 3-4-5 hypotenuse and signed deltaXyzMm", () => {
  const m1 = computeDistanceMeasurement3D([0, 0, 0], [3, 4, 0]);
  assert.ok(Math.abs(m1.distanceMm - 5.0) < 1e-12);
  assertVec3Close(m1.deltaXyzMm, [3, 4, 0], 1e-12);

  const m2 = computeDistanceMeasurement3D([10, 20, -5], [7, 24, -17]);
  assertVec3Close(m2.deltaXyzMm, [-3, 4, -12], 1e-12);
  assert.ok(Math.abs(m2.distanceMm - 13.0) < 1e-12);

  const mZero = computeDistanceMeasurement3D([12.5, -3.25, 8], [12.5, -3.25, 8]);
  assert.equal(mZero.distanceMm, 0);
  assertVec3Close(mZero.deltaXyzMm, [0, 0, 0], 1e-12);

  assert.throws(() => computeDistanceMeasurement3D([Number.NaN, 0, 0], [1, 2, 3]), /finite/i);
});

test("computeSnapTargetWorldPoint & worldPointToParentLocalOrigin round-trip under rotated + translated FK frames (< 1e-9 mm)", () => {
  const parentPos: Vec3 = [185, -72.5, 255];
  const parentRpy: Vec3 = [15, -32, 127];
  const parentMat16 = rigidTransformToColMajor16(
    parentPos,
    fixedRpyDegToRotationMatrix(parentRpy),
  );

  // Child link sits at a non-trivial rotated pose in world space
  const childWorldPose = localOriginToWorldTransform(
    parentMat16,
    [-110, 42.5, -25],
    [12.5, -8, 45],
  );
  const childMat16 = rigidTransformToColMajor16(
    childWorldPose.position,
    childWorldPose.rotation3x3,
  );

  const bounds: CadBoundsDTO = {
    bbox_min_mm: [-50, -40, 0],
    bbox_max_mm: [50, 40, 120],
    bbox_extents_mm: [100, 80, 120],
    centroid_mm: [0, 0, 60],
    bottom_center_mm: [0, 0, 0],
    top_center_mm: [0, 0, 120],
    vertex_count: 420,
    face_count: 836,
    is_watertight: true,
  };

  const modes: Array<{
    mode: "centroid" | "bottom_center" | "top_center" | "bbox_min" | "bbox_max";
    localPt: Vec3;
  }> = [
    { mode: "centroid", localPt: bounds.centroid_mm },
    { mode: "bottom_center", localPt: bounds.bottom_center_mm },
    { mode: "top_center", localPt: bounds.top_center_mm },
    { mode: "bbox_min", localPt: bounds.bbox_min_mm },
    { mode: "bbox_max", localPt: bounds.bbox_max_mm },
  ];

  const keepRpy: Vec3 = [10, -25, 75];

  for (const item of modes) {
    const snappedWorld = computeSnapTargetWorldPoint(childMat16, bounds, item.mode);
    const expectedWorld = localOriginToWorldTransform(
      childMat16,
      item.localPt,
      [0, 0, 0],
    ).position;
    assertVec3Close(snappedWorld, expectedWorld, 1e-10, `snap ${item.mode}`);

    const localOrigin = worldPointToParentLocalOrigin(
      parentMat16,
      snappedWorld,
      keepRpy,
    );
    assertVec3Close(localOrigin.originRpy, keepRpy, 1e-12, "keepRotationRpy");

    const rebuiltWorld = localOriginToWorldTransform(
      parentMat16,
      localOrigin.originXyz,
      localOrigin.originRpy,
    );
    assertVec3Close(
      rebuiltWorld.position,
      snappedWorld,
      1e-9,
      `round-trip world snap (${item.mode})`,
    );
  }

  // Undefined parent matrix defaults cleanly to world identity
  const rootLocal = worldPointToParentLocalOrigin(undefined, [120, -45, 310]);
  assertVec3Close(rootLocal.originXyz, [120, -45, 310], 1e-12);
  assertVec3Close(rootLocal.originRpy, [0, 0, 0], 1e-12);
});

test("computeJointAxisVisualWorld resolves rotated world pivot & unit axis direction including sign=-1", () => {
  // Parent rotated +90 deg yaw around +Z: parent +X -> world +Y, parent +Y -> world -X
  const parentMat16 = rigidTransformToColMajor16(
    [100, 200, 50],
    fixedRpyDegToRotationMatrix([0, 0, 90]),
  );

  const prismaticPos: JointInfoDTO = {
    id: "J_X",
    type: "prismatic",
    parent: "base",
    child: "x_saddle",
    origin_xyz: [10, 0, 5],
    origin_rpy: [0, 0, 0],
    axis: [1, 0, 0],
    sign: 1,
    limits: [-100, 100],
    continuous: false,
    home: 0,
  };
  const visPrisPos = computeJointAxisVisualWorld(parentMat16, prismaticPos);
  assert.equal(visPrisPos.isPrismatic, true);
  assert.equal(visPrisPos.isRevolute, false);
  assertVec3Close(visPrisPos.pivotWorld, [100, 210, 55], 1e-9);
  assertVec3Close(visPrisPos.axisDirWorld, [0, 1, 0], 1e-9);

  // Flipping sign to -1 reverses axisDirWorld
  const prismaticNeg: JointInfoDTO = { ...prismaticPos, sign: -1 };
  const visPrisNeg = computeJointAxisVisualWorld(parentMat16, prismaticNeg);
  assertVec3Close(visPrisNeg.axisDirWorld, [0, -1, 0], 1e-9);

  // Revolute joint with tilted origin_rpy and rotated parent + non-unit axis
  const revoluteTilted: JointInfoDTO = {
    id: "J_C",
    type: "revolute",
    parent: "c_workhead",
    child: "c_spindle",
    origin_xyz: [0, -25, 82.5],
    origin_rpy: [0, -90, 0],
    axis: [0, 0, 4],
    sign: -1,
    limits: [-360, 360],
    continuous: true,
    home: 0,
  };
  const parent2 = rigidTransformToColMajor16(
    [50, -30, 120],
    fixedRpyDegToRotationMatrix([0, 0, 90]),
  );
  const visRev = computeJointAxisVisualWorld(parent2, revoluteTilted);
  assert.equal(visRev.isRevolute, true);
  assert.equal(visRev.isPrismatic, false);

  const expectedWorldJoint = localOriginToWorldTransform(
    parent2,
    [0, -25, 82.5],
    [0, -90, 0],
  );
  assertVec3Close(visRev.pivotWorld, expectedWorldJoint.position, 1e-9);
  // Local [0,0,1] rotated by Ry(-90) -> [-1,0,0]; rotated by Rz(+90) -> [0,-1,0]; sign=-1 -> [0, +1, 0]
  assertVec3Close(visRev.axisDirWorld, [0, 1, 0], 1e-9);
  const axisNorm = Math.hypot(...visRev.axisDirWorld);
  assert.ok(Math.abs(axisNorm - 1.0) < 1e-12);
});

test("buildCadUploadUrl encodes machineId and all §2.2 query parameters cleanly", () => {
  const url = buildCadUploadUrl("my custom/grinder", {
    filename: "01 Spindle Head (V2).STEP",
    linkId: "spindle_head",
    parentLinkId: "z_slide",
    jointType: "revolute",
    axisName: "C",
    sourceUnit: "mm",
    colorHex: "#38bdf8",
    visibilityGroup: "TOOLING",
    persist: true,
  });

  assert.ok(url.startsWith("/api/machines/my%20custom%2Fgrinder/cad-assets?"));
  const query = url.slice(url.indexOf("?") + 1);
  const params = new URLSearchParams(query);
  assert.equal(params.get("filename"), "01 Spindle Head (V2).STEP");
  assert.equal(params.get("link_id"), "spindle_head");
  assert.equal(params.get("parent_link_id"), "z_slide");
  assert.equal(params.get("joint_type"), "revolute");
  assert.equal(params.get("axis_name"), "C");
  assert.equal(params.get("source_unit"), "mm");
  assert.equal(params.get("color_hex"), "#38bdf8");
  assert.equal(params.get("visibility_group"), "TOOLING");
  assert.equal(params.get("persist"), "true");

  const minimalUrl = buildCadUploadUrl("grinder_1", {
    filename: "base.stl",
  });
  assert.equal(minimalUrl, "/api/machines/grinder_1/cad-assets?filename=base.stl");
});

test("buildBodyMeshUrl appends cache-busting ?rev= only when mesh_revision > 0", () => {
  assert.equal(
    buildBodyMeshUrl("my_grinder", "c_spindle", undefined),
    "/api/machines/my_grinder/meshes/c_spindle.glb",
  );
  assert.equal(
    buildBodyMeshUrl("my_grinder", "c_spindle", 0),
    "/api/machines/my_grinder/meshes/c_spindle.glb",
  );
  assert.equal(
    buildBodyMeshUrl("my_grinder", "c_spindle", 3),
    "/api/machines/my_grinder/meshes/c_spindle.glb?rev=3",
  );
  assert.equal(
    buildBodyMeshUrl("my_grinder", "grinding_wheel", 0, "wheel_12v9_d125_rim10"),
    "/api/machines/my_grinder/meshes/grinding_wheel.glb?tool_id=wheel_12v9_d125_rim10",
  );
  assert.equal(
    buildBodyMeshUrl("my_grinder", "grinding_wheel", 4, "wheel_1a1_d150_w16"),
    "/api/machines/my_grinder/meshes/grinding_wheel.glb?rev=4&tool_id=wheel_1a1_d150_w16",
  );
  assert.equal(
    buildBodyMeshUrl("my_grinder", "grinding_wheel", 2, null),
    "/api/machines/my_grinder/meshes/grinding_wheel.glb?rev=2",
  );
});

test("inferLinkCadBounds and resolveMountOriginFromWorldPick handle primitives and 3D picks", () => {
  const boxLink: LinkSpecDTO = {
    id: "table_box",
    geometry: { type: "box", size: [200, 100, 40] },
  };
  const boxBounds = inferLinkCadBounds(boxLink);
  assert.ok(boxBounds !== null);
  assertVec3Close(boxBounds.bbox_min_mm, [-100, -50, -20], 1e-12);
  assertVec3Close(boxBounds.bbox_max_mm, [100, 50, 20], 1e-12);
  assertVec3Close(boxBounds.bottom_center_mm, [0, 0, -20], 1e-12);
  assertVec3Close(boxBounds.top_center_mm, [0, 0, 20], 1e-12);

  const linkMat = rigidTransformToColMajor16(
    [100, 50, 25],
    fixedRpyDegToRotationMatrix([0, 0, 90]),
  );
  const picked = resolveMountOriginFromWorldPick(
    [boxLink],
    { table_box: linkMat },
    "table_box",
    "base",
    [100, 80, 45],
    [0, 0, 0],
  );
  assert.equal(picked.parentLink, "table_box");
  // World delta = [0, 30, 20]; parent rotated +90 deg Z -> local = [30, 0, 20]
  assertVec3Close(picked.originXyz, [30, 0, 20], 1e-9);
});
