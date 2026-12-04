import assert from "node:assert/strict";
import test from "node:test";

import { CAMERA_PRESETS } from "../src/types/sim.ts";
import type { M6MachineCategory, SprayHeatmapGridDTO, Vec3 } from "../src/types/sim.ts";
import {
  buildSprayHeatmapGeometryBuffers,
  classifyCableTwistLevel,
  classifyLaserStandoff,
  classifySprayThicknessZone,
  getM6CameraPresetPose,
  sprayThicknessToRgb,
} from "../src/utils/m6ProcessHelpers.ts";
import { getCameraPresetPose } from "../src/utils/viewportHelpers.ts";

function subVec3(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function crossVec3(a: Vec3, b: Vec3): Vec3 {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function assertRgbInUnitRange(rgb: Vec3, label: string): void {
  for (let i = 0; i < 3; i += 1) {
    assert.ok(
      Number.isFinite(rgb[i]) && rgb[i] >= 0 && rgb[i] <= 1,
      `${label}: channel ${i} (${rgb[i]}) out of [0, 1]`,
    );
  }
}

test("classifySprayThicknessZone & sprayThicknessToRgb cover 0, 20, 40, 70, 120, 160 um accurately", () => {
  // Zone classifications at standard 40 / 120 um bounds
  assert.equal(classifySprayThicknessZone(0), "UNCOATED");
  assert.equal(classifySprayThicknessZone(-5), "UNCOATED");
  assert.equal(classifySprayThicknessZone(Number.NaN), "UNCOATED");
  assert.equal(classifySprayThicknessZone(20), "UNDER_SPRAY");
  assert.equal(classifySprayThicknessZone(39.99), "UNDER_SPRAY");
  assert.equal(classifySprayThicknessZone(40), "NOMINAL");
  assert.equal(classifySprayThicknessZone(70), "NOMINAL");
  assert.equal(classifySprayThicknessZone(120), "NOMINAL");
  assert.equal(classifySprayThicknessZone(120.01), "RUN_SAG");
  assert.equal(classifySprayThicknessZone(160), "RUN_SAG");

  // Custom thresholds
  assert.equal(classifySprayThicknessZone(25, 30, 100), "UNDER_SPRAY");
  assert.equal(classifySprayThicknessZone(30, 30, 100), "NOMINAL");
  assert.equal(classifySprayThicknessZone(105, 30, 100), "RUN_SAG");

  // RGB mapping across 0, 20, 40, 70, 120, 160 um
  const c0 = sprayThicknessToRgb(0);
  const c20 = sprayThicknessToRgb(20);
  const c40 = sprayThicknessToRgb(40);
  const c70 = sprayThicknessToRgb(70);
  const c120 = sprayThicknessToRgb(120);
  const c160 = sprayThicknessToRgb(160);

  for (const [label, rgb] of [
    ["0um", c0],
    ["20um", c20],
    ["40um", c40],
    ["70um", c70],
    ["120um", c120],
    ["160um", c160],
  ] as const) {
    assertRgbInUnitRange(rgb, label);
  }

  // 0 um -> slate gray [0.28, 0.33, 0.41]
  assert.deepEqual(c0, [0.28, 0.33, 0.41]);

  // 20 um (under-spray) -> deep blue to cyan (blue dominant, B ~ 0.95)
  assert.ok(c20[2] >= 0.9 && c20[2] > c20[1] && c20[1] > c20[0], `20um should be blue-cyan: ${c20}`);

  // 40..70 um (nominal) -> vibrant emerald green, peaking around 70 um
  assert.ok(c40[1] > c40[0] && c40[1] > c40[2], `40um should be green-dominant: ${c40}`);
  assert.ok(c70[1] >= c40[1] && c70[1] > 0.8 && c70[1] > c70[0] && c70[1] > c70[2], `70um should peak vibrant emerald: ${c70}`);

  // 120 um (nominal upper boundary) -> yellow-amber (high R and high G, low B)
  assert.ok(c120[0] > 0.85 && c120[1] > 0.6 && c120[2] < 0.25, `120um should be yellow-amber: ${c120}`);

  // 160 um (run-sag) -> bright orange -> crimson red (high R, low G, low B)
  assert.ok(c160[0] > 0.9 && c160[1] < 0.3 && c160[2] < 0.25, `160um should be crimson red: ${c160}`);
  // Green drops monotonically from 70 um -> 120 um -> 160 um
  assert.ok(c70[1] > c120[1] && c120[1] > c160[1], "Green should drop monotonically from 70 -> 120 -> 160 um");
});

test("buildSprayHeatmapGeometryBuffers builds valid vertex/index buffers, normal offset, and monotonic color channels", () => {
  const rows = 4;
  const cols = 6;
  const thicknessRow = [0, 20, 40, 70, 120, 160];
  const thicknessUm: number[] = [];
  for (let r = 0; r < rows; r += 1) {
    thicknessUm.push(...thicknessRow);
  }

  const grid: SprayHeatmapGridDTO = {
    rows,
    cols,
    origin_local: [-300, -200, 18.0],
    u_axis_local: [1, 0, 0],
    v_axis_local: [0, 1, 0],
    width_mm: 600.0,
    height_mm: 400.0,
    thickness_um: thicknessUm,
  };

  const buffers = buildSprayHeatmapGeometryBuffers(grid, 40, 70, 120);
  const expectedVertices = rows * cols;
  const expectedIndices = (rows - 1) * (cols - 1) * 6;

  assert.equal(buffers.positions.length, expectedVertices * 3);
  assert.equal(buffers.colors.length, expectedVertices * 3);
  assert.equal(buffers.indices.length, expectedIndices);

  // Every position and color value must be finite; Z must be lifted by +0.35 mm along u x v = +Z
  for (let i = 0; i < expectedVertices; i += 1) {
    const px = buffers.positions[i * 3];
    const py = buffers.positions[i * 3 + 1];
    const pz = buffers.positions[i * 3 + 2];
    assert.ok(Number.isFinite(px) && Number.isFinite(py) && Number.isFinite(pz));
    assert.ok(Math.abs(pz - 18.35) < 1e-4, `Expected z=18.35 (+0.35mm offset), got ${pz}`);

    const cr = buffers.colors[i * 3];
    const cg = buffers.colors[i * 3 + 1];
    const cb = buffers.colors[i * 3 + 2];
    assertRgbInUnitRange([cr, cg, cb], `vertex ${i}`);
  }

  // Corner coordinates check
  assert.ok(Math.abs(buffers.positions[0] - -300) < 1e-4);
  assert.ok(Math.abs(buffers.positions[1] - -200) < 1e-4);
  const lastIdx = (expectedVertices - 1) * 3;
  assert.ok(Math.abs(buffers.positions[lastIdx] - 300) < 1e-4);
  assert.ok(Math.abs(buffers.positions[lastIdx + 1] - 200) < 1e-4);

  // All indices must be valid vertex indices
  for (let i = 0; i < buffers.indices.length; i += 1) {
    assert.ok(buffers.indices[i] < expectedVertices);
  }

  // Channel monotonicity along row 0:
  // cols 1(20um) -> 2(40um) -> 3(70um): green increases monotonically while blue decreases
  const g20 = buffers.colors[1 * 3 + 1];
  const g40 = buffers.colors[2 * 3 + 1];
  const g70 = buffers.colors[3 * 3 + 1];
  const b20 = buffers.colors[1 * 3 + 2];
  const b40 = buffers.colors[2 * 3 + 2];
  const b70 = buffers.colors[3 * 3 + 2];
  assert.ok(g20 < g40 && g40 <= g70, `Expected green rise 20->40->70: ${g20}, ${g40}, ${g70}`);
  assert.ok(b20 > b40 && b40 > b70, `Expected blue drop 20->40->70: ${b20}, ${b40}, ${b70}`);

  // cols 3(70um) -> 4(120um) -> 5(160um): green drops monotonically while red stays high
  const r70 = buffers.colors[3 * 3];
  const r120 = buffers.colors[4 * 3];
  const r160 = buffers.colors[5 * 3];
  const g120 = buffers.colors[4 * 3 + 1];
  const g160 = buffers.colors[5 * 3 + 1];
  assert.ok(r70 < r120 && r160 > 0.9, `Expected red rise to crimson: ${r70}, ${r120}, ${r160}`);
  assert.ok(g70 > g120 && g120 > g160, `Expected green drop 70->120->160: ${g70}, ${g120}, ${g160}`);

  // Invalid/empty grids must return empty buffers gracefully without throwing
  const emptyBuffers = buildSprayHeatmapGeometryBuffers({
    ...grid,
    rows: 1,
    cols: 0,
    thickness_um: [],
  });
  assert.equal(emptyBuffers.positions.length, 0);
  assert.equal(emptyBuffers.colors.length, 0);
  assert.equal(emptyBuffers.indices.length, 0);

  // Degenerate parallel u/v axes return empty buffers gracefully
  const degenerateBuffers = buildSprayHeatmapGeometryBuffers({
    ...grid,
    u_axis_local: [1, 0, 0],
    v_axis_local: [2, 0, 0],
  });
  assert.equal(degenerateBuffers.positions.length, 0);
  assert.equal(degenerateBuffers.indices.length, 0);
});

test("classifyCableTwistLevel enforces ±240° ADVISORY and ±270° CRITICAL thresholds", () => {
  assert.equal(classifyCableTwistLevel(0), "NORMAL");
  assert.equal(classifyCableTwistLevel(239.9), "NORMAL");
  assert.equal(classifyCableTwistLevel(-239.9), "NORMAL");

  assert.equal(classifyCableTwistLevel(240), "ADVISORY");
  assert.equal(classifyCableTwistLevel(-240), "ADVISORY");
  assert.equal(classifyCableTwistLevel(270), "ADVISORY");
  assert.equal(classifyCableTwistLevel(-270), "ADVISORY");

  assert.equal(classifyCableTwistLevel(270.1), "CRITICAL");
  assert.equal(classifyCableTwistLevel(-275), "CRITICAL");

  assert.equal(classifyCableTwistLevel(Number.NaN), "NORMAL");
});

test("classifyLaserStandoff prioritizes CRITICAL (tip crash / chuck sync) > ADVISORY (perforation) > FREEZE_Z > OK", () => {
  // Normal 1.000 mm standoff
  const ok = classifyLaserStandoff(1.0, 0.25, false, false, 0.0);
  assert.equal(ok.status, "OK");
  assert.ok(ok.label.length > 0 && ok.colorHex.startsWith("#"));

  // bFreezeZ corner-roll gate
  const frozen = classifyLaserStandoff(1.0, 0.25, true, false, 0.05);
  assert.equal(frozen.status, "FREEZE_Z");

  // Opposite-wall perforation warning
  const perf = classifyLaserStandoff(1.0, 0.25, false, true, 0.05);
  assert.equal(perf.status, "ADVISORY");

  // Tip crash (< 0.25 mm) -> CRITICAL (overrides freezeZ & perforation)
  const crash = classifyLaserStandoff(0.24, 0.25, true, true, 0.0);
  assert.equal(crash.status, "CRITICAL");

  // Chuck sync error (> 0.3 deg) -> CRITICAL
  const chuckFault = classifyLaserStandoff(1.0, 0.25, false, false, 0.35);
  assert.equal(chuckFault.status, "CRITICAL");

  const chuckFaultNeg = classifyLaserStandoff(1.0, 0.25, false, false, -0.42);
  assert.equal(chuckFaultNeg.status, "CRITICAL");

  // Boundary 0.30 deg stays OK
  const chuckBoundary = classifyLaserStandoff(1.0, 0.25, false, false, 0.3);
  assert.equal(chuckBoundary.status, "OK");
});

test("getCameraPresetPose frames laser_tube, welder_3p2r, painter_3p2r in +Z up with zero Grinder/Pressbrake regression", () => {
  const m6Categories: readonly M6MachineCategory[] = [
    "laser_tube",
    "welder_3p2r",
    "painter_3p2r",
  ];

  for (const cat of m6Categories) {
    for (const preset of CAMERA_PRESETS) {
      const direct = getM6CameraPresetPose(cat, preset);
      const viaRouter = getCameraPresetPose(preset, "+Z", cat);
      assert.deepEqual(viaRouter, direct, `${cat}/${preset} router mismatch`);
      assert.deepEqual(viaRouter.up, [0, 0, 1], `${cat}/${preset} must use +Z up`);
      assert.ok(viaRouter.near > 0 && viaRouter.far > viaRouter.near);
      assert.ok(viaRouter.fov >= 20 && viaRouter.fov <= 60);

      const view = subVec3(viaRouter.target, viaRouter.position);
      const dist = Math.hypot(view[0], view[1], view[2]);
      assert.ok(dist > 800, `${cat}/${preset} viewing distance too close (${dist.toFixed(1)} mm)`);

      const forward: Vec3 = [view[0] / dist, view[1] / dist, view[2] / dist];
      const rightRaw = crossVec3(forward, viaRouter.up);
      const rightLen = Math.hypot(rightRaw[0], rightRaw[1], rightRaw[2]);
      assert.ok(
        rightLen > 0.18,
        `${cat}/${preset} view direction collinear with +Z up (|cross|=${rightLen.toFixed(3)})`,
      );
    }
  }

  // Zero regression on Grinder (+Z) exact poses
  assert.deepEqual(getCameraPresetPose("ISO_FRONT_RIGHT", "+Z", "grinder"), {
    position: [430, -490, 380],
    target: [0, 0, 120],
    up: [0, 0, 1],
    fov: 42,
    near: 1,
    far: 8000,
  });
  assert.deepEqual(getCameraPresetPose("FRONT_OPERATOR", "+Z", "grinder"), {
    position: [0, -560, 185],
    target: [0, 0, 120],
    up: [0, 0, 1],
    fov: 38,
    near: 1,
    far: 8000,
  });
  assert.deepEqual(getCameraPresetPose("TOP_DRIVETRAIN", "+Z", "generic"), {
    position: [0, -85, 760],
    target: [0, 0, 120],
    up: [0, 0, 1],
    fov: 38,
    near: 1,
    far: 8000,
  });

  // Zero regression on Pressbrake (+Y) exact poses
  assert.deepEqual(getCameraPresetPose("ISO_FRONT_RIGHT", "+Y", "pressbrake"), {
    position: [-3700, 1550, 4450],
    target: [150, 280, 1250],
    up: [0, 1, 0],
    fov: 42,
    near: 5,
    far: 25000,
  });
  assert.deepEqual(getCameraPresetPose("SIDE_THROAT_CUTAWAY", "+Y", "pressbrake"), {
    position: [150, 280, 8800],
    target: [150, 280, 1250],
    up: [0, 1, 0],
    fov: 24,
    near: 5,
    far: 25000,
  });
});
