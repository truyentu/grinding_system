import assert from "node:assert/strict";
import test from "node:test";

import {
  CAMERA_PRESETS,
  COLLISION_LEVELS,
  CYCLE_PHASES,
  EMBED_CHANNEL,
  PEDAL_STATES,
  SHELL_VISIBILITY_MODES,
  SUB_PHASES,
  TELEMETRY_AXIS_IDS,
  TRIGGER_MODES,
} from "../src/types/sim.ts";
import type {
  PressbrakeEnvelope,
  TelemetryFrame,
  Vec3,
} from "../src/types/sim.ts";
import {
  isValidTelemetryFrame,
  parseInboundEmbedMessage,
} from "../src/utils/embedBridge.ts";
import {
  getCameraPresetPose,
  getFloorGridTransform,
} from "../src/utils/viewportHelpers.ts";

function subVec3(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function dotVec3(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function crossVec3(a: Vec3, b: Vec3): Vec3 {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function normalizeVec3(v: Vec3): Vec3 {
  const len = Math.hypot(v[0], v[1], v[2]);
  assert.ok(len > 1e-9, "Zero-length vector");
  return [v[0] / len, v[1] / len, v[2] / len];
}

const CANONICAL_16_SLOTS = [
  "Y1",
  "Y2",
  "X",
  "R",
  "Z1",
  "Z2",
  "CROWN",
  "X2",
  "R2",
  "SF1",
  "SF2",
  "Y3",
  "Y4",
  "AUX1",
  "AUX2",
  "AUX3",
] as const;

const CANONICAL_13_SUB_PHASES = [
  "None",
  "WaitLoadAndTrigger",
  "FastApproach",
  "MuteTransition",
  "PinchPointClamp",
  "BendingPress",
  "Dwell",
  "AngleCheckReHit",
  "WaitUnloadHold",
  "Decompression",
  "FastReturn",
  "Homing",
  "Jogging",
] as const;

test("v1.3.0 exposes 16 canonical slots, 13 SubPhases, Faulted/Unknown phases, Unknown pedal, and keeps 5 locked constants", () => {
  assert.deepEqual([...TELEMETRY_AXIS_IDS], [...CANONICAL_16_SLOTS]);
  assert.deepEqual([...SUB_PHASES], [...CANONICAL_13_SUB_PHASES]);
  assert.deepEqual([...TRIGGER_MODES], ["OperatorPedal", "RobotAutoCell"]);

  assert.ok(CYCLE_PHASES.includes("Faulted"));
  assert.ok(CYCLE_PHASES.includes("Unknown"));
  assert.ok(PEDAL_STATES.includes("Unknown"));

  // Verify locked v1.1 constants remain unchanged
  assert.deepEqual([...COLLISION_LEVELS], ["CRITICAL", "ADVISORY", "PROCESS", "GUARD_TRIP"]);
  assert.deepEqual([...SHELL_VISIBILITY_MODES], ["SOLID", "XRAY_GHOST", "HIDDEN"]);
  assert.deepEqual([...CAMERA_PRESETS], [
    "ISO_FRONT_RIGHT",
    "FRONT_OPERATOR",
    "SIDE_THROAT_CUTAWAY",
    "REAR_BACKGAUGE",
    "TOP_DRIVETRAIN",
  ]);
  assert.equal(EMBED_CHANNEL, "machine_sim_studio");
});

test("v1.3.0 embedBridge accepts 16-slot nullable TelemetryFrame and rejects null on VALID/GOOD qualities", () => {
  const frame16: TelemetryFrame = {
    bootCounter: 2,
    sequence: 500,
    sourceMonoMs: 12000,
    receiveMonoMs: 12005,
    clockQuality: "VALID_SIM",
    cyclePhase: "Bending",
    subPhase: "PinchPointClamp",
    triggerMode: "RobotAutoCell",
    stoppedEvidence: false,
    pedal: null,
    safetyStoLatched: false,
    y1Y2SkewMm: null,
    automationHandshake: {
      readyToLoad: false,
      partSeatedOnFingers: true,
      atPinchPointClamped: true,
      atBdcWaitRobotGrip: false,
      robotPermitMotion: true,
    },
    activeFaultCodes: null,
    axes: [
      { axisId: "Y1", commandMm: 145.0, encoderMm: 145.0, quality: "VALID_SIM" },
      { axisId: "Y2", commandMm: 145.0, encoderMm: 145.0, quality: "VALID_SIM" },
      { axisId: "X", commandMm: 100.0, encoderMm: 100.0, quality: "VALID_SIM" },
      { axisId: "R", commandMm: 20.0, encoderMm: 20.0, quality: "VALID_SIM" },
      { axisId: "Z1", commandMm: 500.0, encoderMm: 500.0, quality: "VALID_SIM" },
      { axisId: "Z2", commandMm: 2000.0, encoderMm: 2000.0, quality: "VALID_SIM" },
      { axisId: "CROWN", commandMm: 0.1, encoderMm: 0.1, quality: "VALID_SIM" },
      { axisId: "X2", commandMm: 115.0, encoderMm: 115.0, quality: "VALID_SIM" },
      { axisId: "R2", commandMm: 25.0, encoderMm: 25.0, quality: "VALID_SIM" },
      { axisId: "SF1", commandMm: 30.0, encoderMm: 30.0, quality: "VALID_SIM" },
      { axisId: "SF2", commandMm: 30.0, encoderMm: 30.0, quality: "VALID_SIM" },
      { axisId: "Y3", commandMm: null, encoderMm: null, quality: "UNMAPPED" },
      { axisId: "Y4", commandMm: null, encoderMm: null, quality: "NOT_INSTALLED" },
      { axisId: "AUX1", commandMm: null, encoderMm: null, quality: "STALE" },
      { axisId: "AUX2", commandMm: null, encoderMm: null, quality: "FAULT" },
      { axisId: "AUX3", commandMm: null, encoderMm: null, quality: "UNMAPPED" },
    ],
  };

  assert.equal(isValidTelemetryFrame(frame16), true);

  const inboundOk = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:push_telemetry",
    payload: frame16,
  });
  assert.equal(inboundOk.status, "ok");

  // CyclePhase Faulted & Unknown and PedalState Unknown must parse cleanly
  for (const phase of ["Faulted", "Unknown"] as const) {
    const res = parseInboundEmbedMessage({
      channel: EMBED_CHANNEL,
      type: "sim:push_telemetry",
      payload: { ...frame16, cyclePhase: phase, pedal: "Unknown" },
    });
    assert.equal(res.status, "ok", `Expected phase '${phase}' + pedal 'Unknown' to pass`);
  }

  // Reject null coordinates when quality is GOOD or VALID_LIVE or VALID_SIM
  for (const goodQuality of ["GOOD", "VALID_SIM", "VALID_LIVE"]) {
    const badFrame = {
      ...frame16,
      axes: [{ axisId: "Y1", commandMm: null, encoderMm: 100.0, quality: goodQuality }],
    };
    assert.equal(
      isValidTelemetryFrame(badFrame),
      false,
      `Null commandMm must be rejected for quality='${goodQuality}'`,
    );
  }

  // Reject > 16 axes
  const tooManyAxes = {
    ...frame16,
    axes: [
      ...frame16.axes,
      { axisId: "Y1", commandMm: 0, encoderMm: 0, quality: "VALID_SIM" },
    ],
  };
  assert.equal(isValidTelemetryFrame(tooManyAxes), false);
});

test("viewportHelpers 5th optional envelope parameter frames L=1250, 2500, 4000 mm cleanly and preserves 4th param machineId", () => {
  // 4-param machineId signature for MR-AE20 dualwheel grinder remains 100% intact
  const mrAe20Pose = getCameraPresetPose(
    "FRONT_OPERATOR",
    "+Z",
    "grinder",
    "mr_ae20_dualwheel_grinder",
  );
  assert.deepEqual(mrAe20Pose.position, [-145, 520, 195]);

  // Legacy pressbrake 2500 mm without envelope matches exact default coordinates
  const legacyFront = getCameraPresetPose("FRONT_OPERATOR", "+Y", "pressbrake");
  assert.deepEqual(legacyFront.position, [-4600, 300, 1250]);
  assert.deepEqual(legacyFront.target, [150, 280, 1250]);

  const aspect = 1280 / 800;
  for (const bedLength of [1250, 2500, 4000]) {
    const envelope: PressbrakeEnvelope = {
      bendingLengthMm: bedLength,
      maxDaylightMm: 420,
      throatDepthMm: 350,
    };
    const grid = getFloorGridTransform("+Y", "pressbrake", envelope);
    assert.equal(grid.position[2], bedLength / 2);

    const corners: Vec3[] = [];
    for (const x of [-400, 700]) {
      for (const y of [-940, 1500]) {
        for (const z of [0, bedLength]) {
          corners.push([x, y, z]);
        }
      }
    }

    for (const preset of CAMERA_PRESETS) {
      const pose = getCameraPresetPose(
        preset,
        "+Y",
        "pressbrake",
        `pressbrake_${bedLength}`,
        envelope,
      );
      assert.deepEqual(pose.up, [0, 1, 0]);
      assert.equal(pose.target[2], bedLength / 2);

      const forward = normalizeVec3(subVec3(pose.target, pose.position));
      const right = normalizeVec3(crossVec3(forward, pose.up));
      const camUp = crossVec3(right, forward);
      const tanHalfFov = Math.tan(((pose.fov * Math.PI) / 180) / 2);

      for (const corner of corners) {
        const rel = subVec3(corner, pose.position);
        const zCam = dotVec3(rel, forward);
        const xCam = dotVec3(rel, right);
        const yCam = dotVec3(rel, camUp);
        assert.ok(
          zCam > pose.near && zCam < pose.far,
          `L=${bedLength} ${preset}: corner outside clip depth`,
        );
        const ndcX = Math.abs(xCam) / (zCam * tanHalfFov * aspect);
        const ndcY = Math.abs(yCam) / (zCam * tanHalfFov);
        assert.ok(
          ndcX <= 1.0 && ndcY <= 1.0,
          `L=${bedLength} ${preset}: corner [${corner.join(",")}] clipped (ndcX=${ndcX.toFixed(2)}, ndcY=${ndcY.toFixed(2)})`,
        );
      }
    }
  }
});
