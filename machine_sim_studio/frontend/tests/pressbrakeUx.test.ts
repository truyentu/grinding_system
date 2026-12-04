import assert from "node:assert/strict";
import test from "node:test";

import {
  CAMERA_PRESETS,
  CYCLE_PHASES,
  DEFAULT_XRAY_ALPHA,
  EMBED_CHANNEL,
  PEDAL_STATES,
} from "../src/types/sim.ts";
import type {
  LinkSpecDTO,
  TelemetryFrame,
  Vec3,
} from "../src/types/sim.ts";
import {
  parseEmbedQueryParams,
  parseInboundEmbedMessage,
} from "../src/utils/embedBridge.ts";
import {
  classifySkewLevel,
  getAopdBeamAppearance,
  getCameraPresetPose,
  getFloorGridTransform,
  resolveLinkVisibility,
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
  assert.ok(len > 1e-9, "Cannot normalize zero-length vector");
  return [v[0] / len, v[1] / len, v[2] / len];
}

const PRESSBRAKE_ENVELOPE_CORNERS: readonly Vec3[] = (() => {
  const corners: Vec3[] = [];
  for (const x of [-400, 700]) {
    for (const y of [-940, 1500]) {
      for (const z of [0, 2500]) {
        corners.push([x, y, z]);
      }
    }
  }
  return corners;
})();

const BASE_PRESSBRAKE_TELEMETRY: TelemetryFrame = {
  bootCounter: 3,
  sequence: 108,
  sourceMonoMs: 45890,
  clockQuality: "SYNCED",
  cyclePhase: "Bending",
  stoppedEvidence: false,
  pedal: "DownBend",
  safetyStoLatched: false,
  y1Y2SkewMm: 0.12,
  activeFaultCodes: [],
  axes: [
    { axisId: "Y1", commandMm: 45.2, encoderMm: 45.14, quality: "GOOD" },
    { axisId: "Y2", commandMm: 45.2, encoderMm: 45.26, quality: "GOOD" },
    { axisId: "X", commandMm: 120.0, encoderMm: 120.01, quality: "GOOD" },
    { axisId: "R", commandMm: 20.0, encoderMm: 19.99, quality: "GOOD" },
    { axisId: "Z1", commandMm: 550.0, encoderMm: 550.0, quality: "GOOD" },
    { axisId: "Z2", commandMm: 1950.0, encoderMm: 1950.0, quality: "GOOD" },
    { axisId: "CROWN", commandMm: 0.18, encoderMm: 0.18, quality: "GOOD" },
  ],
};

test("all 5 Pressbrake +Y camera presets cleanly frame the 2500 mm envelope at 1280x800", () => {
  const aspect = 1280 / 800; // Pressbrake.Hmi.Avalonia 16:10 touch viewport
  const grid = getFloorGridTransform("+Y", "pressbrake");
  assert.deepEqual(grid.position, [0, -940, 1250]);
  assert.deepEqual(grid.rotation, [0, 0, 0]);

  for (const preset of CAMERA_PRESETS) {
    const pose = getCameraPresetPose(preset, "+Y", "pressbrake");
    assert.deepEqual(pose.up, [0, 1, 0], `${preset}: expected +Y up vector`);
    assert.ok(pose.near > 0 && pose.far > pose.near, `${preset}: valid clip planes`);

    const forward = normalizeVec3(subVec3(pose.target, pose.position));
    const rawRight = crossVec3(forward, pose.up);
    const rightLen = Math.hypot(rawRight[0], rawRight[1], rawRight[2]);
    assert.ok(
      rightLen > 0.2,
      `${preset}: view direction must be non-collinear with +Y up (|cross|=${rightLen.toFixed(3)})`,
    );

    const right = normalizeVec3(rawRight);
    const camUp = crossVec3(right, forward);
    const tanHalfFov = Math.tan(((pose.fov * Math.PI) / 180) / 2);

    for (const corner of PRESSBRAKE_ENVELOPE_CORNERS) {
      const rel = subVec3(corner, pose.position);
      const zCam = dotVec3(rel, forward);
      const xCam = dotVec3(rel, right);
      const yCam = dotVec3(rel, camUp);

      assert.ok(
        zCam > pose.near && zCam < pose.far,
        `${preset}: corner [${corner.join(",")}] outside clip depth (zCam=${zCam.toFixed(1)})`,
      );

      const ndcX = Math.abs(xCam) / (zCam * tanHalfFov * aspect);
      const ndcY = Math.abs(yCam) / (zCam * tanHalfFov);
      assert.ok(
        ndcX <= 1.0 && ndcY <= 1.0,
        `${preset}: corner [${corner.join(",")}] clipped outside 1280x800 frustum (ndcX=${ndcX.toFixed(2)}, ndcY=${ndcY.toFixed(2)})`,
      );
    }
  }

  // Semantic viewpoint checks per embed-mode.v1.1.md §3
  const iso = getCameraPresetPose("ISO_FRONT_RIGHT", "+Y", "pressbrake");
  assert.ok(iso.position[0] < -400 && iso.position[1] > iso.target[1] && iso.position[2] > 1250);

  const front = getCameraPresetPose("FRONT_OPERATOR", "+Y", "pressbrake");
  assert.ok(front.position[0] < -400 && front.position[2] === 1250);

  const side = getCameraPresetPose("SIDE_THROAT_CUTAWAY", "+Y", "pressbrake");
  assert.ok(side.position[2] > 2500 && side.fov <= 28);

  const rear = getCameraPresetPose("REAR_BACKGAUGE", "+Y", "pressbrake");
  assert.ok(rear.position[0] > 700 && rear.position[1] > rear.target[1] && rear.position[2] > 1250);

  const top = getCameraPresetPose("TOP_DRIVETRAIN", "+Y", "pressbrake");
  assert.ok(top.position[1] > 1500 && top.position[2] === 1250);
});

test("E24 SHELL_HOOD defaults to XRAY_GHOST (alpha=0.18) and switches cleanly to SOLID and HIDDEN", () => {
  const e24Hood: LinkSpecDTO = {
    id: "E24_top_hood",
    visibility_group: "SHELL_HOOD",
    default_visibility: "XRAY_GHOST",
    xray_alpha: 0.18,
  };
  const e24HoodImplicitDefault: LinkSpecDTO = {
    id: "E24_top_hood",
    visibility_group: "SHELL_HOOD",
  };
  const e14Punch: LinkSpecDTO = {
    id: "E14_upper_punch",
    visibility_group: "TOOLING",
    default_visibility: "SOLID",
  };

  // Auto default -> XRAY_GHOST with alpha = 0.18
  assert.deepEqual(
    resolveLinkVisibility(e24Hood, null, "pressbrake", true),
    { mode: "XRAY_GHOST", alpha: DEFAULT_XRAY_ALPHA, hardwareDisabled: false },
  );
  assert.deepEqual(
    resolveLinkVisibility(e24HoodImplicitDefault, null, "pressbrake", true),
    { mode: "XRAY_GHOST", alpha: 0.18, hardwareDisabled: false },
  );

  // Explicit overrides -> SOLID and HIDDEN
  assert.deepEqual(
    resolveLinkVisibility(e24Hood, "SOLID", "pressbrake", true),
    { mode: "SOLID", alpha: 1.0, hardwareDisabled: false },
  );
  assert.deepEqual(
    resolveLinkVisibility(e24Hood, "HIDDEN", "pressbrake", true),
    { mode: "HIDDEN", alpha: 1.0, hardwareDisabled: false },
  );

  // Tooling remains SOLID regardless of shell display mode
  assert.deepEqual(
    resolveLinkVisibility(e14Punch, "HIDDEN", "pressbrake", true),
    { mode: "SOLID", alpha: 1.0, hardwareDisabled: false },
  );
});

test("WithoutLinearScaleServoOaOb disables E05/E11 linear scales; WithLinearScale enables them", () => {
  const scaleLinks: LinkSpecDTO[] = [
    {
      id: "E05_linear_scale_L",
      visibility_group: "SENSOR",
      feature_flag: "LINEAR_SCALE_ENABLED",
    },
    {
      id: "E05_linear_scale_R",
      visibility_group: "SENSOR",
      feature_flag: "LINEAR_SCALE_ENABLED",
    },
    {
      id: "E11_scale_reader_L",
      visibility_group: "SENSOR",
      feature_flag: "LINEAR_SCALE_ENABLED",
    },
    {
      id: "E11_scale_reader_R",
      visibility_group: "SENSOR",
      feature_flag: "LINEAR_SCALE_ENABLED",
    },
  ];

  for (const link of scaleLinks) {
    const disabled = resolveLinkVisibility(link, "SOLID", "pressbrake", true, {
      y_feedback_mode: "WithoutLinearScaleServoOaOb",
    });
    assert.equal(disabled.hardwareDisabled, true, `${link.id} should be hardwareDisabled`);
    assert.equal(disabled.mode, "HIDDEN");

    const enabled = resolveLinkVisibility(link, "SOLID", "pressbrake", true, {
      y_feedback_mode: "WithLinearScale",
    });
    assert.equal(enabled.hardwareDisabled, false, `${link.id} should be enabled`);
    assert.equal(enabled.mode, "SOLID");
  }
});

test("E12 AOPD hardware flag and getAopdBeamAppearance green/red/hidden transitions", () => {
  const e12Aopd: LinkSpecDTO = {
    id: "E12_aopd_laser_guard",
    visibility_group: "SAFETY_GUARD",
    feature_flag: "AOPD_ENABLED",
  };

  // Hardware not installed -> hardwareDisabled: true
  const notInstalled = resolveLinkVisibility(e12Aopd, "SOLID", "pressbrake", true, {
    aopd_laser_guard_installed: false,
  });
  assert.equal(notInstalled.hardwareDisabled, true);
  assert.equal(notInstalled.mode, "HIDDEN");

  // Installed + visible -> enabled
  const installedVisible = resolveLinkVisibility(e12Aopd, "SOLID", "pressbrake", true, {
    aopd_laser_guard_installed: true,
  });
  assert.equal(installedVisible.hardwareDisabled, false);
  assert.equal(installedVisible.mode, "SOLID");

  // Installed + render-only toggle OFF -> hidden visually, NOT hardwareDisabled
  const installedHidden = resolveLinkVisibility(e12Aopd, "SOLID", "pressbrake", false, {
    aopd_laser_guard_installed: true,
  });
  assert.equal(installedHidden.hardwareDisabled, false);
  assert.equal(installedHidden.mode, "HIDDEN");

  // getAopdBeamAppearance pure state machine
  assert.deepEqual(getAopdBeamAppearance(true, false, true), {
    visible: true,
    colorHex: "#22c55e",
    opacity: 0.3,
  });
  assert.deepEqual(getAopdBeamAppearance(true, true, true), {
    visible: true,
    colorHex: "#ef4444",
    opacity: 0.55,
  });

  const hiddenClear = getAopdBeamAppearance(true, false, false);
  assert.equal(hiddenClear.visible, false);
  assert.equal(hiddenClear.opacity, 0);

  const hiddenBlocked = getAopdBeamAppearance(true, true, false);
  assert.equal(hiddenBlocked.visible, false);
  assert.equal(hiddenBlocked.opacity, 0);

  const nonGuard = getAopdBeamAppearance(false, true, true);
  assert.equal(nonGuard.visible, false);
  assert.equal(nonGuard.opacity, 0);
});

test("classifySkewLevel enforces 0.30 mm ADVISORY and 1.00 mm CRITICAL thresholds", () => {
  assert.equal(classifySkewLevel(0.0), "NORMAL");
  assert.equal(classifySkewLevel(0.29), "NORMAL");
  assert.equal(classifySkewLevel(-0.3), "NORMAL");
  assert.equal(classifySkewLevel(0.3), "NORMAL");

  assert.equal(classifySkewLevel(0.31), "ADVISORY");
  assert.equal(classifySkewLevel(-0.55), "ADVISORY");
  assert.equal(classifySkewLevel(1.0), "ADVISORY");
  assert.equal(classifySkewLevel(-1.0), "ADVISORY");

  assert.equal(classifySkewLevel(1.01), "CRITICAL");
  assert.equal(classifySkewLevel(-1.35), "CRITICAL");

  // Custom thresholds & non-finite safety
  assert.equal(classifySkewLevel(0.25, 0.2, 0.8), "ADVISORY");
  assert.equal(classifySkewLevel(0.85, 0.2, 0.8), "CRITICAL");
  assert.equal(classifySkewLevel(Number.NaN), "NORMAL");
  assert.equal(classifySkewLevel(Number.POSITIVE_INFINITY), "NORMAL");
});

test("Pressbrake ?embed=true query and sim:push_telemetry TelemetryFrame v1.1 parsing", () => {
  const query = parseEmbedQueryParams(
    "?embed=true&machine=electric_servo_pressbrake_7axis&camera=SIDE_THROAT_CUTAWAY&frameMode=XRAY_GHOST&hud=minimal",
  );
  assert.deepEqual(query, {
    embed: true,
    machine: "electric_servo_pressbrake_7axis",
    camera: "SIDE_THROAT_CUTAWAY",
    cameraSpecified: true,
    frameMode: "XRAY_GHOST",
    hud: "minimal",
  });

  // Validate all 14 CyclePhase values and all 4 PedalState values in TelemetryFrame v1.1
  for (const cyclePhase of CYCLE_PHASES) {
    const parsed = parseInboundEmbedMessage({
      channel: EMBED_CHANNEL,
      type: "sim:push_telemetry",
      payload: {
        ...BASE_PRESSBRAKE_TELEMETRY,
        cyclePhase,
      },
    });
    assert.equal(parsed.status, "ok", `CyclePhase '${cyclePhase}' must parse cleanly`);
  }

  for (const pedal of PEDAL_STATES) {
    const isEstop = pedal === "EmergencyStop";
    const parsed = parseInboundEmbedMessage({
      channel: EMBED_CHANNEL,
      type: "sim:push_telemetry",
      payload: {
        ...BASE_PRESSBRAKE_TELEMETRY,
        cyclePhase: isEstop ? "FaultStopped" : "Bending",
        pedal,
        safetyStoLatched: isEstop,
        y1Y2SkewMm: isEstop ? 1.25 : 0.15,
        activeFaultCodes: isEstop ? ["SMC606_Y1_Y2_SKEW_FAULT"] : [],
      },
    });
    assert.equal(parsed.status, "ok", `PedalState '${pedal}' must parse cleanly`);
  }

  // AOPD visibility toggle via postMessage
  const aopdToggle = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:set_visibility",
    payload: { showAopdLaserVolume: false },
  });
  assert.equal(aopdToggle.status, "ok");

  // Reject invalid CyclePhase / axisId
  const invalidPhase = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:push_telemetry",
    payload: {
      ...BASE_PRESSBRAKE_TELEMETRY,
      cyclePhase: "UnknownPhase",
    },
  });
  assert.equal(invalidPhase.status, "invalid");
});
