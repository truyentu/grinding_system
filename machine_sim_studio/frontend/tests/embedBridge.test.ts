import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";

import {
  CAMERA_PRESETS,
  COLLISION_LEVELS,
  DEFAULT_XRAY_ALPHA,
  EMBED_CHANNEL,
  SHELL_VISIBILITY_MODES,
} from "../src/types/sim.ts";
import type { CollisionEventDto, TelemetryFrame } from "../src/types/sim.ts";
import {
  buildCollisionAlertMessage,
  buildErrorMessage,
  buildReadyMessage,
  computeCollisionAlertSignature,
  getCategoryDefaultFrameMode,
  parseEmbedQueryParams,
  parseInboundEmbedMessage,
  postToEmbedHost,
} from "../src/utils/embedBridge.ts";
import {
  buildBodyHighlightMap,
  getCameraPresetPose,
  getFloorGridTransform,
  getHighestCollisionLevel,
  getWorldUpVector,
  resolveLinkVisibility,
} from "../src/utils/viewportHelpers.ts";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const WIRE_SCHEMA_PATH = path.resolve(
  __dirname,
  "../../docs/contracts/wire-protocol.v1.1.schema.json",
);

const VALID_TELEMETRY_FRAME: TelemetryFrame = {
  bootCounter: 1,
  sequence: 42,
  sourceMonoMs: 123456,
  clockQuality: "LOCKED",
  cyclePhase: "Bending",
  stoppedEvidence: false,
  pedal: "DownBend",
  safetyStoLatched: false,
  y1Y2SkewMm: 0.04,
  activeFaultCodes: [],
  axes: [
    { axisId: "Y1", commandMm: 120.0, encoderMm: 119.98, quality: "GOOD" },
    { axisId: "Y2", commandMm: 120.0, encoderMm: 120.02, quality: "GOOD" },
  ],
};

test("wire-protocol.v1.1.schema.json enum parity with frontend types", () => {
  const raw = fs.readFileSync(WIRE_SCHEMA_PATH, "utf-8");
  const schema = JSON.parse(raw) as {
    $defs: {
      CollisionLevel: { enum: string[] };
      ShellVisibilityMode: { enum: string[] };
      CameraPreset: { enum: string[] };
      EmbedPostMessage: {
        properties: {
          channel: { const: string };
          type: { enum: string[] };
        };
      };
    };
  };

  assert.deepEqual([...COLLISION_LEVELS], schema.$defs.CollisionLevel.enum);
  assert.deepEqual(
    [...SHELL_VISIBILITY_MODES],
    schema.$defs.ShellVisibilityMode.enum,
  );
  assert.deepEqual([...CAMERA_PRESETS], schema.$defs.CameraPreset.enum);
  assert.equal(EMBED_CHANNEL, schema.$defs.EmbedPostMessage.properties.channel.const);
  assert.deepEqual(schema.$defs.EmbedPostMessage.properties.type.enum, [
    "sim:set_camera",
    "sim:set_visibility",
    "sim:select_machine",
    "sim:push_telemetry",
    "sim:ready",
    "sim:collision_alert",
    "sim:error",
  ]);
});

test("parseEmbedQueryParams defaults and full valid embed URL", () => {
  const defaults = parseEmbedQueryParams("");
  assert.deepEqual(defaults, {
    embed: false,
    machine: null,
    camera: "ISO_FRONT_RIGHT",
    cameraSpecified: false,
    frameMode: null,
    hud: "minimal",
  });

  const full = parseEmbedQueryParams(
    "?embed=true&machine=mr_ae20_4axis_grinder&camera=SIDE_THROAT_CUTAWAY&frameMode=XRAY_GHOST&hud=none",
  );
  assert.deepEqual(full, {
    embed: true,
    machine: "mr_ae20_4axis_grinder",
    camera: "SIDE_THROAT_CUTAWAY",
    cameraSpecified: true,
    frameMode: "XRAY_GHOST",
    hud: "none",
  });
});

test("parseEmbedQueryParams rejects invalid enums and path-traversal machine ids", () => {
  const parsed = parseEmbedQueryParams(
    "?embed=false&machine=../etc/passwd&camera=INVALID_VIEW&frameMode=GLASS&hud=full",
  );
  assert.equal(parsed.embed, false);
  assert.equal(parsed.machine, null);
  assert.equal(parsed.camera, "ISO_FRONT_RIGHT");
  assert.equal(parsed.cameraSpecified, false);
  assert.equal(parsed.frameMode, null);
  assert.equal(parsed.hud, "minimal");
});

test("parseInboundEmbedMessage ignores non-studio traffic and echoed outbound messages", () => {
  assert.deepEqual(parseInboundEmbedMessage(null), { status: "ignored" });
  assert.deepEqual(parseInboundEmbedMessage("hello"), { status: "ignored" });
  assert.deepEqual(parseInboundEmbedMessage({ channel: "vite_hmr", type: "ping" }), {
    status: "ignored",
  });
  assert.deepEqual(
    parseInboundEmbedMessage(buildReadyMessage("mr_ae20_4axis_grinder", "+Z")),
    { status: "ignored" },
  );
});

test("parseInboundEmbedMessage enforces strict EmbedPostMessage schema", () => {
  // Extra top-level property rejected (additionalProperties: false)
  const extraProp = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:set_camera",
    payload: { preset: "FRONT_OPERATOR" },
    rogue: 123,
  });
  assert.equal(extraProp.status, "invalid");
  if (extraProp.status === "invalid") {
    assert.equal(extraProp.code, "INVALID_ENVELOPE");
  }

  // Valid sim:set_camera for all 5 presets
  for (const preset of CAMERA_PRESETS) {
    const res = parseInboundEmbedMessage({
      channel: EMBED_CHANNEL,
      type: "sim:set_camera",
      payload: { preset },
    });
    assert.equal(res.status, "ok");
    if (res.status === "ok" && res.message.type === "sim:set_camera") {
      assert.equal(res.message.payload.preset, preset);
    }
  }

  // Invalid camera preset
  const badCam = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:set_camera",
    payload: { preset: "BOTTOM_UP" },
  });
  assert.equal(badCam.status, "invalid");

  // Valid sim:set_visibility
  const visOk = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:set_visibility",
    payload: {
      frameDisplayMode: "HIDDEN",
      showAopdLaserVolume: false,
      showCollisionHighlights: true,
    },
  });
  assert.equal(visOk.status, "ok");

  // Empty sim:set_visibility rejected
  const visEmpty = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:set_visibility",
    payload: {},
  });
  assert.equal(visEmpty.status, "invalid");

  // Valid & invalid sim:select_machine
  const selOk = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:select_machine",
    payload: { machine_id: "custom_5axis_xyzbc_grinder" },
  });
  assert.equal(selOk.status, "ok");

  const selTraversal = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:select_machine",
    payload: { machine_id: "../../secret" },
  });
  assert.equal(selTraversal.status, "invalid");

  // Valid & invalid sim:push_telemetry
  const telOk = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:push_telemetry",
    payload: VALID_TELEMETRY_FRAME,
  });
  assert.equal(telOk.status, "ok");

  const telBad = parseInboundEmbedMessage({
    channel: EMBED_CHANNEL,
    type: "sim:push_telemetry",
    payload: { ...VALID_TELEMETRY_FRAME, axes: [] },
  });
  assert.equal(telBad.status, "invalid");
});

test("outbound message builders, deduplication signature, and postToEmbedHost delivery", () => {
  const sent: unknown[] = [];
  const mockTarget = {
    postMessage(msg: unknown) {
      sent.push(msg);
    },
  };

  const ready = buildReadyMessage("mr_ae20_4axis_grinder", "+Z");
  assert.deepEqual(Object.keys(ready).sort(), ["channel", "payload", "type"]);
  assert.equal(postToEmbedHost(ready, "*", mockTarget), true);

  const ev1: CollisionEventDto = {
    a: "grinding_wheel",
    b: "WORKPIECE_STOCK",
    level: "CRITICAL",
    overlap_volume_mm3: 12.5,
  };
  const ev2: CollisionEventDto = {
    a: "tool_setter",
    b: "WORKPIECE_STOCK",
    level: "GUARD_TRIP",
  };

  const alert = buildCollisionAlertMessage(true, [ev1, ev2]);
  assert.equal(postToEmbedHost(alert, "*", mockTarget), true);

  // Signature order-independent across identical event set
  const sigA = computeCollisionAlertSignature(true, [ev1, ev2]);
  const sigB = computeCollisionAlertSignature(true, [ev2, ev1]);
  assert.equal(sigA, sigB);

  const errMsg = buildErrorMessage("MESH_LOAD_FAILED", "404 Not Found");
  assert.equal(postToEmbedHost(errMsg, "*", mockTarget), true);
  assert.equal(sent.length, 3);
});

test("world_up (+Z vs +Y), 5 camera presets, shell visibility, and 4-tier highlights", () => {
  assert.deepEqual(getWorldUpVector("+Z"), [0, 0, 1]);
  assert.deepEqual(getWorldUpVector("+Y"), [0, 1, 0]);
  assert.deepEqual(getFloorGridTransform("+Z", "grinder").rotation, [
    Math.PI / 2,
    0,
    0,
  ]);
  assert.deepEqual(getFloorGridTransform("+Y", "pressbrake").rotation, [0, 0, 0]);
  assert.equal(getCategoryDefaultFrameMode("pressbrake"), "XRAY_GHOST");
  assert.equal(getCategoryDefaultFrameMode("grinder"), "SOLID");

  // Verify all 5 presets have finite, non-collinear view directions in both +Z and +Y
  for (const [worldUp, cat] of [
    ["+Z", "grinder"],
    ["+Y", "pressbrake"],
  ] as const) {
    for (const preset of CAMERA_PRESETS) {
      const pose = getCameraPresetPose(preset, worldUp, cat);
      const dx = pose.position[0] - pose.target[0];
      const dy = pose.position[1] - pose.target[1];
      const dz = pose.position[2] - pose.target[2];
      const len = Math.hypot(dx, dy, dz);
      assert.ok(len > 50, `${worldUp}/${preset} camera too close`);
      // Cross product with up vector must be non-zero (not gimbal-collinear)
      const cx = dy * pose.up[2] - dz * pose.up[1];
      const cy = dz * pose.up[0] - dx * pose.up[2];
      const cz = dx * pose.up[1] - dy * pose.up[0];
      assert.ok(
        Math.hypot(cx, cy, cz) > 1e-3,
        `${worldUp}/${preset} view vector collinear with up`,
      );
    }
  }

  // Visibility resolution: respects per-link default_visibility when no override, and overrides shell groups only
  const hoodLink = {
    id: "splash_hood",
    visibility_group: "SHELL_HOOD" as const,
    default_visibility: "XRAY_GHOST" as const,
    xray_alpha: 0.18,
  };
  const wheelLink = {
    id: "grinding_wheel",
    visibility_group: "TOOLING" as const,
    default_visibility: "SOLID" as const,
  };
  const aopdLink = {
    id: "e12_aopd_volume",
    visibility_group: "SAFETY_GUARD" as const,
    feature_flag: "AOPD_ENABLED" as const,
  };

  assert.deepEqual(resolveLinkVisibility(hoodLink, null, "grinder", true), {
    mode: "XRAY_GHOST",
    alpha: DEFAULT_XRAY_ALPHA,
    hardwareDisabled: false,
  });
  assert.deepEqual(resolveLinkVisibility(hoodLink, "HIDDEN", "grinder", true), {
    mode: "HIDDEN",
    alpha: 1.0,
    hardwareDisabled: false,
  });
  // Tooling link stays SOLID even when frameDisplayModeOverride is HIDDEN
  assert.deepEqual(resolveLinkVisibility(wheelLink, "HIDDEN", "grinder", true), {
    mode: "SOLID",
    alpha: 1.0,
    hardwareDisabled: false,
  });
  // AOPD laser volume hidden when showAopdLaserVolume is false
  assert.equal(resolveLinkVisibility(aopdLink, "SOLID", "pressbrake", false).mode, "HIDDEN");
  // Hardware disabled flag when aopd_laser_guard_installed === false
  assert.equal(
    resolveLinkVisibility(aopdLink, "SOLID", "pressbrake", true, {
      aopd_laser_guard_installed: false,
    }).hardwareDisabled,
    true,
  );

  // 4-tier highlight priority: CRITICAL > GUARD_TRIP > ADVISORY > PROCESS
  const highlights = buildBodyHighlightMap([
    { a: "grinding_wheel", b: "WORKPIECE_STOCK", level: "PROCESS" },
    { a: "grinding_wheel", b: "c_spindle_er32", level: "ADVISORY" },
    { a: "tool_setter", b: "WORKPIECE_STOCK", level: "GUARD_TRIP" },
    { a: "grinding_wheel", b: "z_column", level: "CRITICAL" },
  ]);
  assert.equal(highlights.get("grinding_wheel"), "CRITICAL");
  assert.equal(highlights.get("WORKPIECE_STOCK"), "GUARD_TRIP");
  assert.equal(highlights.get("c_spindle_er32"), "ADVISORY");
  assert.equal(getHighestCollisionLevel(false, [{ a: "a", b: "b", level: "PROCESS" }]), "PROCESS");
  assert.equal(getHighestCollisionLevel(true, []), "CRITICAL");
});
