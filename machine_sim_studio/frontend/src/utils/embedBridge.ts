/**
 * Embedded Viewport Query Parser & window.postMessage Host-Embed Bridge (v1.1).
 *
 * Strictly implements docs/contracts/embed-mode.v1.1.md and
 * EmbedPostMessage in docs/contracts/wire-protocol.v1.1.schema.json.
 */

import {
  CAMERA_PRESETS,
  CYCLE_PHASES,
  EMBED_CHANNEL,
  HUD_MODES,
  OUTBOUND_EMBED_MESSAGE_TYPES,
  PEDAL_STATES,
  SHELL_VISIBILITY_MODES,
  SUB_PHASES,
  TELEMETRY_AXIS_IDS,
  TRIGGER_MODES,
} from "../types/sim.ts";
import type {
  AutomationHandshakeDto,
  CameraPreset,
  CollisionEventDto,
  CyclePhase,
  EmbedQueryConfig,
  HudMode,
  InboundEmbedPostMessage,
  MachineCategory,
  OutboundEmbedPostMessage,
  PedalState,
  ShellVisibilityMode,
  SimCollisionAlertMessage,
  SimErrorMessage,
  SimReadyMessage,
  SubPhase,
  TelemetryAxisId,
  TelemetryAxisSample,
  TelemetryFrame,
  TriggerMode,
  WorldUp,
} from "../types/sim.ts";

const CAMERA_PRESET_SET: ReadonlySet<string> = new Set(CAMERA_PRESETS);
const SHELL_VISIBILITY_SET: ReadonlySet<string> = new Set(SHELL_VISIBILITY_MODES);
const HUD_MODE_SET: ReadonlySet<string> = new Set(HUD_MODES);
const CYCLE_PHASE_SET: ReadonlySet<string> = new Set(CYCLE_PHASES);
const SUB_PHASE_SET: ReadonlySet<string> = new Set(SUB_PHASES);
const TRIGGER_MODE_SET: ReadonlySet<string> = new Set(TRIGGER_MODES);
const PEDAL_STATE_SET: ReadonlySet<string> = new Set(PEDAL_STATES);
const TELEMETRY_AXIS_SET: ReadonlySet<string> = new Set(TELEMETRY_AXIS_IDS);
const NULLABLE_AXIS_QUALITIES: ReadonlySet<string> = new Set([
  "UNMAPPED",
  "FAULT",
  "STALE",
  "NOT_INSTALLED",
]);
const OUTBOUND_TYPE_SET: ReadonlySet<string> = new Set(OUTBOUND_EMBED_MESSAGE_TYPES);
const ALLOWED_ENVELOPE_KEYS: ReadonlySet<string> = new Set([
  "channel",
  "type",
  "payload",
]);

const SAFE_MACHINE_ID_RE = /^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$/;

export function isCameraPreset(value: unknown): value is CameraPreset {
  return typeof value === "string" && CAMERA_PRESET_SET.has(value);
}

export function isShellVisibilityMode(value: unknown): value is ShellVisibilityMode {
  return typeof value === "string" && SHELL_VISIBILITY_SET.has(value);
}

export function isHudMode(value: unknown): value is HudMode {
  return typeof value === "string" && HUD_MODE_SET.has(value);
}

export function isSafeMachineId(value: unknown): value is string {
  if (typeof value !== "string") return false;
  const trimmed = value.trim();
  if (!trimmed || trimmed !== value) return false;
  if (trimmed.includes("..") || trimmed.includes("/") || trimmed.includes("\\")) {
    return false;
  }
  return SAFE_MACHINE_ID_RE.test(trimmed);
}

function isPlainObject(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null && !Array.isArray(value);
}

function isFiniteNumber(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

function isNonNegativeInteger(value: unknown): value is number {
  return typeof value === "number" && Number.isInteger(value) && value >= 0;
}

/**
 * Parse URL query parameters per embed-mode.v1.1.md:
 * - embed=true|false (default: false)
 * - machine=<machine_id> (default: null)
 * - camera=<CameraPreset> (default: ISO_FRONT_RIGHT)
 * - frameMode=SOLID|XRAY_GHOST|HIDDEN (default: null -> category/link default)
 * - hud=minimal|none (default: minimal)
 */
export function parseEmbedQueryParams(search: string): EmbedQueryConfig {
  const normalizedSearch = search.startsWith("?") ? search.slice(1) : search;
  const params = new URLSearchParams(normalizedSearch);

  const rawEmbed = params.get("embed");
  const embed = rawEmbed !== null && rawEmbed.trim().toLowerCase() === "true";

  const rawMachine = params.get("machine");
  const trimmedMachine = rawMachine ? rawMachine.trim() : null;
  const machine =
    trimmedMachine && isSafeMachineId(trimmedMachine) ? trimmedMachine : null;

  const rawCamera = params.get("camera");
  const cameraSpecified = rawCamera !== null && isCameraPreset(rawCamera);
  const camera: CameraPreset = cameraSpecified
    ? rawCamera
    : "ISO_FRONT_RIGHT";

  const rawFrameMode = params.get("frameMode");
  const frameMode: ShellVisibilityMode | null =
    rawFrameMode !== null && isShellVisibilityMode(rawFrameMode)
      ? rawFrameMode
      : null;

  const rawHud = params.get("hud");
  const hud: HudMode = rawHud !== null && isHudMode(rawHud) ? rawHud : "minimal";

  return {
    embed,
    machine,
    camera,
    cameraSpecified,
    frameMode,
    hud,
  };
}

/**
 * Resolve contract default ShellVisibilityMode by machine category when no
 * explicit URL/host/user override is active:
 * - pressbrake -> XRAY_GHOST
 * - grinder / others -> SOLID
 */
export function getCategoryDefaultFrameMode(
  category: MachineCategory | undefined,
): ShellVisibilityMode {
  return category === "pressbrake" ? "XRAY_GHOST" : "SOLID";
}

function isValidAutomationHandshake(
  value: unknown,
): value is AutomationHandshakeDto {
  if (!isPlainObject(value)) return false;
  return (
    typeof value.readyToLoad === "boolean" &&
    typeof value.partSeatedOnFingers === "boolean" &&
    typeof value.atPinchPointClamped === "boolean" &&
    typeof value.atBdcWaitRobotGrip === "boolean" &&
    typeof value.robotPermitMotion === "boolean"
  );
}

function isValidTelemetryAxisSample(value: unknown): value is TelemetryAxisSample {
  if (!isPlainObject(value)) return false;
  if (
    typeof value.axisId !== "string" ||
    !TELEMETRY_AXIS_SET.has(value.axisId as TelemetryAxisId)
  ) {
    return false;
  }
  if (typeof value.quality !== "string") return false;
  const allowNull = NULLABLE_AXIS_QUALITIES.has(value.quality.toUpperCase());
  const cmdValid =
    isFiniteNumber(value.commandMm) || (allowNull && value.commandMm === null);
  const encValid =
    isFiniteNumber(value.encoderMm) || (allowNull && value.encoderMm === null);
  return cmdValid && encValid;
}

export function isValidTelemetryFrame(value: unknown): value is TelemetryFrame {
  if (!isPlainObject(value)) return false;
  if (!isNonNegativeInteger(value.bootCounter)) return false;
  if (!isNonNegativeInteger(value.sequence)) return false;
  if (!isNonNegativeInteger(value.sourceMonoMs)) return false;
  if (
    value.receiveMonoMs !== undefined &&
    value.receiveMonoMs !== null &&
    !isNonNegativeInteger(value.receiveMonoMs)
  ) {
    return false;
  }
  if (typeof value.clockQuality !== "string") return false;
  if (
    typeof value.cyclePhase !== "string" ||
    !CYCLE_PHASE_SET.has(value.cyclePhase as CyclePhase)
  ) {
    return false;
  }
  if (
    value.subPhase !== undefined &&
    value.subPhase !== null &&
    (typeof value.subPhase !== "string" ||
      !SUB_PHASE_SET.has(value.subPhase as SubPhase))
  ) {
    return false;
  }
  if (
    value.triggerMode !== undefined &&
    (typeof value.triggerMode !== "string" ||
      !TRIGGER_MODE_SET.has(value.triggerMode as TriggerMode))
  ) {
    return false;
  }
  if (typeof value.stoppedEvidence !== "boolean") return false;
  if (
    value.pedal !== undefined &&
    value.pedal !== null &&
    (typeof value.pedal !== "string" ||
      !PEDAL_STATE_SET.has(value.pedal as PedalState))
  ) {
    return false;
  }
  if (typeof value.safetyStoLatched !== "boolean") return false;
  if (
    value.y1Y2SkewMm !== undefined &&
    value.y1Y2SkewMm !== null &&
    !isFiniteNumber(value.y1Y2SkewMm)
  ) {
    return false;
  }
  if (
    value.automationHandshake !== undefined &&
    value.automationHandshake !== null &&
    !isValidAutomationHandshake(value.automationHandshake)
  ) {
    return false;
  }
  if (
    value.activeFaultCodes !== undefined &&
    value.activeFaultCodes !== null &&
    (!Array.isArray(value.activeFaultCodes) ||
      !value.activeFaultCodes.every((item) => typeof item === "string"))
  ) {
    return false;
  }
  if (
    !Array.isArray(value.axes) ||
    value.axes.length < 1 ||
    value.axes.length > 16 ||
    !value.axes.every(isValidTelemetryAxisSample)
  ) {
    return false;
  }
  return true;
}

export type InboundEmbedParseResult =
  | { status: "ignored" }
  | { status: "ok"; message: InboundEmbedPostMessage }
  | { status: "invalid"; code: string; message: string };

/**
 * Strictly validate an inbound window.postMessage payload against
 * EmbedPostMessage in wire-protocol.v1.1.schema.json (additionalProperties: false).
 */
export function parseInboundEmbedMessage(data: unknown): InboundEmbedParseResult {
  if (!isPlainObject(data)) {
    return { status: "ignored" };
  }
  if (data.channel !== EMBED_CHANNEL) {
    return { status: "ignored" };
  }

  for (const key of Object.keys(data)) {
    if (!ALLOWED_ENVELOPE_KEYS.has(key)) {
      return {
        status: "invalid",
        code: "INVALID_ENVELOPE",
        message: `Unexpected top-level property '${key}' on EmbedPostMessage envelope.`,
      };
    }
  }

  const msgType = data.type;
  if (typeof msgType !== "string") {
    return {
      status: "invalid",
      code: "INVALID_TYPE",
      message: "EmbedPostMessage.type must be a string.",
    };
  }

  // Ignore echoed outbound messages on the same window cleanly.
  if (OUTBOUND_TYPE_SET.has(msgType)) {
    return { status: "ignored" };
  }

  const payload = data.payload;
  if (!isPlainObject(payload)) {
    return {
      status: "invalid",
      code: "INVALID_PAYLOAD",
      message: `EmbedPostMessage '${msgType}' requires an object payload.`,
    };
  }

  switch (msgType) {
    case "sim:set_camera": {
      if (!isCameraPreset(payload.preset)) {
        return {
          status: "invalid",
          code: "INVALID_CAMERA_PRESET",
          message: `Invalid CameraPreset '${String(payload.preset)}'. Expected one of: ${CAMERA_PRESETS.join(", ")}.`,
        };
      }
      return {
        status: "ok",
        message: {
          channel: EMBED_CHANNEL,
          type: "sim:set_camera",
          payload: { preset: payload.preset },
        },
      };
    }

    case "sim:set_visibility": {
      const normalized: {
        frameDisplayMode?: ShellVisibilityMode;
        showAopdLaserVolume?: boolean;
        showCollisionHighlights?: boolean;
      } = {};

      if (payload.frameDisplayMode !== undefined) {
        if (!isShellVisibilityMode(payload.frameDisplayMode)) {
          return {
            status: "invalid",
            code: "INVALID_VISIBILITY_MODE",
            message: `Invalid frameDisplayMode '${String(payload.frameDisplayMode)}'. Expected one of: ${SHELL_VISIBILITY_MODES.join(", ")}.`,
          };
        }
        normalized.frameDisplayMode = payload.frameDisplayMode;
      }

      if (payload.showAopdLaserVolume !== undefined) {
        if (typeof payload.showAopdLaserVolume !== "boolean") {
          return {
            status: "invalid",
            code: "INVALID_VISIBILITY_FLAG",
            message: "showAopdLaserVolume must be a boolean.",
          };
        }
        normalized.showAopdLaserVolume = payload.showAopdLaserVolume;
      }

      if (payload.showCollisionHighlights !== undefined) {
        if (typeof payload.showCollisionHighlights !== "boolean") {
          return {
            status: "invalid",
            code: "INVALID_VISIBILITY_FLAG",
            message: "showCollisionHighlights must be a boolean.",
          };
        }
        normalized.showCollisionHighlights = payload.showCollisionHighlights;
      }

      if (
        normalized.frameDisplayMode === undefined &&
        normalized.showAopdLaserVolume === undefined &&
        normalized.showCollisionHighlights === undefined
      ) {
        return {
          status: "invalid",
          code: "EMPTY_VISIBILITY_PAYLOAD",
          message:
            "sim:set_visibility requires at least one of frameDisplayMode, showAopdLaserVolume, or showCollisionHighlights.",
        };
      }

      return {
        status: "ok",
        message: {
          channel: EMBED_CHANNEL,
          type: "sim:set_visibility",
          payload: normalized,
        },
      };
    }

    case "sim:select_machine": {
      if (!isSafeMachineId(payload.machine_id)) {
        return {
          status: "invalid",
          code: "INVALID_MACHINE_ID",
          message: `Invalid machine_id '${String(payload.machine_id)}'.`,
        };
      }
      return {
        status: "ok",
        message: {
          channel: EMBED_CHANNEL,
          type: "sim:select_machine",
          payload: { machine_id: payload.machine_id },
        },
      };
    }

    case "sim:push_telemetry": {
      if (!isValidTelemetryFrame(payload)) {
        return {
          status: "invalid",
          code: "INVALID_TELEMETRY_FRAME",
          message:
            "sim:push_telemetry payload does not satisfy TelemetryFrame v1.1 schema.",
        };
      }
      return {
        status: "ok",
        message: {
          channel: EMBED_CHANNEL,
          type: "sim:push_telemetry",
          payload,
        },
      };
    }

    default:
      return {
        status: "invalid",
        code: "UNKNOWN_MESSAGE_TYPE",
        message: `Unsupported EmbedPostMessage type '${msgType}'.`,
      };
  }
}

export function buildReadyMessage(
  machineId: string,
  worldUp: WorldUp,
): SimReadyMessage {
  return {
    channel: EMBED_CHANNEL,
    type: "sim:ready",
    payload: {
      machine_id: machineId,
      world_up: worldUp,
    },
  };
}

export function buildCollisionAlertMessage(
  hasFatalCrash: boolean,
  events: CollisionEventDto[],
): SimCollisionAlertMessage {
  return {
    channel: EMBED_CHANNEL,
    type: "sim:collision_alert",
    payload: {
      has_fatal_crash: hasFatalCrash,
      events,
    },
  };
}

export function buildErrorMessage(
  code: string,
  message: string,
): SimErrorMessage {
  return {
    channel: EMBED_CHANNEL,
    type: "sim:error",
    payload: {
      code,
      message,
    },
  };
}

export function computeCollisionAlertSignature(
  hasFatalCrash: boolean,
  events: CollisionEventDto[],
): string {
  const normalized = events
    .map((ev) => ({
      a: ev.a,
      b: ev.b,
      level: ev.level,
      severity: ev.severity ?? "",
      message: ev.message ?? "",
    }))
    .sort((x, y) =>
      `${x.level}:${x.a}:${x.b}:${x.message}`.localeCompare(
        `${y.level}:${y.a}:${y.b}:${y.message}`,
      ),
    );
  return JSON.stringify({ hasFatalCrash, events: normalized });
}

interface PostMessageTarget {
  postMessage(message: unknown, targetOrigin?: string): void;
}

interface WebView2HostWindow {
  chrome?: {
    webview?: {
      postMessage(message: unknown): void;
    };
  };
}

/**
 * Emit a schema-conformant OutboundEmbedPostMessage to the host frame or WebView2 bridge.
 */
export function postToEmbedHost(
  message: OutboundEmbedPostMessage,
  targetOrigin = "*",
  overrideTarget?: PostMessageTarget | null,
): boolean {
  if (overrideTarget) {
    overrideTarget.postMessage(message, targetOrigin);
    return true;
  }
  if (typeof window === "undefined") {
    return false;
  }

  let delivered = false;
  try {
    if (window.parent && window.parent !== window) {
      window.parent.postMessage(message, targetOrigin);
      delivered = true;
    }
  } catch {
    // Ignore cross-origin postMessage restrictions cleanly.
  }

  try {
    const wv = (window as unknown as WebView2HostWindow).chrome?.webview;
    if (wv && typeof wv.postMessage === "function") {
      wv.postMessage(message);
      delivered = true;
    }
  } catch {
    // Ignore absent or disconnected WebView2 bridge.
  }

  return delivered;
}
