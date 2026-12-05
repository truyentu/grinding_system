/**
 * Pure, framework-agnostic 3D viewport helpers for:
 * - World-up (+Z vs +Y) orientation & floor grid placement
 * - 5 standardized CameraPreset poses (embed-mode.v1.1.md)
 * - Shell visibility resolution (SOLID / XRAY_GHOST / HIDDEN + feature flags)
 * - 4-tier CollisionLevel severity priority & emissive color tokens
 */

import {
  DEFAULT_XRAY_ALPHA,
  SHELL_AFFECTED_GROUPS,
} from "../types/sim.ts";
import type {
  CameraPreset,
  CollisionEventDto,
  CollisionLevel,
  LinkSpecDTO,
  MachineCategory,
  PressbrakeEnvelope,
  RuntimeOptionsDTO,
  ShellVisibilityMode,
  Vec3,
  WorldUp,
} from "../types/sim.ts";
import { getCategoryDefaultFrameMode } from "./embedBridge.ts";
import {
  getM6CameraPresetPose,
  isM6MachineCategory,
} from "./m6ProcessHelpers.ts";

export interface CameraPresetPose {
  position: Vec3;
  target: Vec3;
  up: Vec3;
  fov: number;
  near: number;
  far: number;
}

export interface CameraPresetMeta {
  preset: CameraPreset;
  label: string;
  shortLabel: string;
  description: string;
}

export const CAMERA_PRESET_METADATA: readonly CameraPresetMeta[] = [
  {
    preset: "ISO_FRONT_RIGHT",
    label: "ISO Front-Right",
    shortLabel: "ISO",
    description: "3/4 front-right overview of full frame, drivetrain, and workzone",
  },
  {
    preset: "FRONT_OPERATOR",
    label: "Front Operator",
    shortLabel: "Front",
    description: "Straight-on operator view verifying alignment and spacing",
  },
  {
    preset: "SIDE_THROAT_CUTAWAY",
    label: "Side Cutaway",
    shortLabel: "Side",
    description: "Narrow-FOV side profile inspecting throat and tool-workpiece gap",
  },
  {
    preset: "REAR_BACKGAUGE",
    label: "Rear / Backgauge",
    shortLabel: "Rear",
    description: "Rear 3/4 view inspecting backgauge stops or rear spindle/column",
  },
  {
    preset: "TOP_DRIVETRAIN",
    label: "Top Drivetrain",
    shortLabel: "Top",
    description: "Overhead close-up of top drivetrain, slides, and axes",
  },
] as const;

export function getWorldUpVector(worldUp: WorldUp): Vec3 {
  return worldUp === "+Y" ? [0, 1, 0] : [0, 0, 1];
}

export function getFloorGridTransform(
  worldUp: WorldUp,
  machineCategory?: MachineCategory,
  envelope?: PressbrakeEnvelope,
): {
  position: Vec3;
  rotation: Vec3;
  size: [number, number];
  cellSize: number;
  sectionSize: number;
} {
  if (worldUp === "+Y") {
    const isPressbrake = machineCategory === "pressbrake";
    if (isPressbrake && envelope && Number.isFinite(envelope.bendingLengthMm)) {
      const bedL = Math.max(300, envelope.bendingLengthMm);
      const zMid = bedL / 2;
      const floorY =
        typeof envelope.floorY === "number" && Number.isFinite(envelope.floorY)
          ? envelope.floorY
          : -940;
      const gridSpan = Math.max(3000, Math.ceil((bedL * 2) / 500) * 500);
      return {
        position: [0, floorY, zMid],
        rotation: [0, 0, 0],
        size: [gridSpan, gridSpan],
        cellSize: 100,
        sectionSize: 500,
      };
    }
    return {
      position: isPressbrake ? [0, -940, 1250] : [0, 0, 0],
      rotation: [0, 0, 0],
      size: isPressbrake ? [5000, 5000] : [1600, 1600],
      cellSize: isPressbrake ? 100 : 25,
      sectionSize: isPressbrake ? 500 : 100,
    };
  }
  if (machineCategory === "laser_tube") {
    return {
      position: [0, 0, 0],
      rotation: [Math.PI / 2, 0, 0],
      size: [4200, 4200],
      cellSize: 100,
      sectionSize: 500,
    };
  }
  if (machineCategory === "welder_3p2r") {
    return {
      position: [500, 500, 0],
      rotation: [Math.PI / 2, 0, 0],
      size: [3200, 3200],
      cellSize: 100,
      sectionSize: 500,
    };
  }
  if (machineCategory === "painter_3p2r") {
    return {
      position: [1250, 600, 0],
      rotation: [Math.PI / 2, 0, 0],
      size: [5200, 5200],
      cellSize: 100,
      sectionSize: 500,
    };
  }
  return {
    position: [0, 0, 0],
    rotation: [Math.PI / 2, 0, 0],
    size: [1400, 1400],
    cellSize: 20,
    sectionSize: 100,
  };
}

export function getCameraPresetPose(
  preset: CameraPreset,
  worldUp: WorldUp,
  machineCategory?: MachineCategory,
  machineId?: string,
  envelope?: PressbrakeEnvelope,
): CameraPresetPose {
  const up = getWorldUpVector(worldUp);

  if (worldUp === "+Z" && machineId === "mr_ae20_dualwheel_grinder") {
    // Real MR-AE20 operator stands on (-X, +Y, +Z) front side:
    // Left-to-right: Outer Wheel #1 (+Y) -> Inner Wheel #2 -> Motor-top 2-Probe Box (ltc1 -> ltc0) -> ER32 Workhead (-X)
    switch (preset) {
      case "FRONT_OPERATOR":
        return {
          position: [-145, 520, 195],
          target: [20, -25, 165],
          up,
          fov: 38,
          near: 2,
          far: 8000,
        };
      case "SIDE_THROAT_CUTAWAY":
        return {
          position: [-520, -15, 185],
          target: [40, -15, 165],
          up,
          fov: 35,
          near: 2,
          far: 8000,
        };
      case "REAR_BACKGAUGE":
        return {
          position: [460, -420, 340],
          target: [20, -25, 165],
          up,
          fov: 42,
          near: 2,
          far: 8000,
        };
      case "TOP_DRIVETRAIN":
        return {
          position: [-40, 65, 760],
          target: [20, -25, 160],
          up,
          fov: 40,
          near: 2,
          far: 8000,
        };
      case "ISO_FRONT_RIGHT":
      default:
        return {
          position: [-380, 440, 330],
          target: [20, -25, 165],
          up,
          fov: 40,
          near: 2,
          far: 8000,
        };
    }
  }

  if (worldUp === "+Y") {
    const isPressbrake = machineCategory === "pressbrake";
    if (isPressbrake) {
      // Pressbrake frame: X in [-400, +700], Y in [-940, +1500], Z in [0, L] (default L=2500, mid 1250)
      const bedL =
        envelope && Number.isFinite(envelope.bendingLengthMm)
          ? Math.max(300, envelope.bendingLengthMm)
          : 2500;
      const zMid = bedL / 2;
      const s = Math.max(1.0, bedL / 2500);
      const farPlane = Math.max(25000, Math.round(25000 * s));
      switch (preset) {
        case "FRONT_OPERATOR":
          return {
            position: [150 - 4750 * s, 300, zMid],
            target: [150, 280, zMid],
            up,
            fov: 38,
            near: 5,
            far: farPlane,
          };
        case "SIDE_THROAT_CUTAWAY":
          return {
            position: [150, 280, bedL + 6300],
            target: [150, 280, zMid],
            up,
            fov: 24,
            near: 5,
            far: farPlane,
          };
        case "REAR_BACKGAUGE":
          return {
            position: [180 + 3870 * s, 260 + 1190 * s, zMid + 3050 * s],
            target: [180, 260, zMid],
            up,
            fov: 42,
            near: 5,
            far: farPlane,
          };
        case "TOP_DRIVETRAIN":
          return {
            position: [150 - 1100 * s, 500 + 4000 * s, zMid],
            target: [150, 500, zMid],
            up,
            fov: 40,
            near: 5,
            far: farPlane,
          };
        case "ISO_FRONT_RIGHT":
        default:
          return {
            position: [150 - 3850 * s, 280 + 1270 * s, zMid + 3200 * s],
            target: [150, 280, zMid],
            up,
            fov: 42,
            near: 5,
            far: farPlane,
          };
      }
    }

    // Generic +Y-up machine
    switch (preset) {
      case "FRONT_OPERATOR":
        return {
          position: [-600, 180, 0],
          target: [0, 120, 0],
          up,
          fov: 38,
          near: 1,
          far: 8000,
        };
      case "SIDE_THROAT_CUTAWAY":
        return {
          position: [0, 160, 620],
          target: [0, 120, 0],
          up,
          fov: 26,
          near: 1,
          far: 8000,
        };
      case "REAR_BACKGAUGE":
        return {
          position: [480, 320, 360],
          target: [0, 120, 0],
          up,
          fov: 42,
          near: 1,
          far: 8000,
        };
      case "TOP_DRIVETRAIN":
        return {
          position: [-80, 740, 0],
          target: [0, 120, 0],
          up,
          fov: 38,
          near: 1,
          far: 8000,
        };
      case "ISO_FRONT_RIGHT":
      default:
        return {
          position: [-460, 380, 440],
          target: [0, 120, 0],
          up,
          fov: 42,
          near: 1,
          far: 8000,
        };
    }
  }

  // +Z-up M6 multi-machine envelopes (Laser Tube, 5-DOF 3P2R Welder & Spray Painter)
  if (isM6MachineCategory(machineCategory)) {
    return getM6CameraPresetPose(machineCategory, preset);
  }

  // +Z-up machines (Grinders MR-AE20, 5-Axis XYZBC, generic)
  switch (preset) {
    case "FRONT_OPERATOR":
      return {
        position: [0, -560, 185],
        target: [0, 0, 120],
        up,
        fov: 38,
        near: 1,
        far: 8000,
      };
    case "SIDE_THROAT_CUTAWAY":
      return {
        position: [580, 0, 150],
        target: [0, 0, 120],
        up,
        fov: 26,
        near: 1,
        far: 8000,
      };
    case "REAR_BACKGAUGE":
      return {
        position: [-380, 500, 340],
        target: [0, 0, 120],
        up,
        fov: 42,
        near: 1,
        far: 8000,
      };
    case "TOP_DRIVETRAIN":
      return {
        position: [0, -85, 760],
        target: [0, 0, 120],
        up,
        fov: 38,
        near: 1,
        far: 8000,
      };
    case "ISO_FRONT_RIGHT":
    default:
      return {
        position: [430, -490, 380],
        target: [0, 0, 120],
        up,
        fov: 42,
        near: 1,
        far: 8000,
      };
  }
}

export interface ResolvedLinkVisibility {
  mode: ShellVisibilityMode;
  alpha: number;
  hardwareDisabled: boolean;
}

/**
 * Determine effective visual mode for a link/body.
 * Safety Invariant: Rendering visibility NEVER disables backend collision checks.
 */
export function resolveLinkVisibility(
  link: LinkSpecDTO | undefined,
  frameDisplayModeOverride: ShellVisibilityMode | null,
  machineCategory: MachineCategory | undefined,
  showAopdLaserVolume: boolean,
  runtimeOptions?: RuntimeOptionsDTO,
): ResolvedLinkVisibility {
  if (!link) {
    // e.g. WORKPIECE_STOCK
    return { mode: "SOLID", alpha: 1.0, hardwareDisabled: false };
  }

  // Hardware feature-flagged exclusions (collision-and-safety.v1.1.md §2)
  if (
    link.feature_flag === "LINEAR_SCALE_ENABLED" &&
    runtimeOptions?.y_feedback_mode === "WithoutLinearScaleServoOaOb"
  ) {
    return { mode: "HIDDEN", alpha: 0.0, hardwareDisabled: true };
  }
  if (
    link.feature_flag === "AOPD_ENABLED" &&
    runtimeOptions?.aopd_laser_guard_installed === false
  ) {
    return { mode: "HIDDEN", alpha: 0.0, hardwareDisabled: true };
  }

  // User/host AOPD laser volume visibility toggle
  const isAopdLink =
    link.feature_flag === "AOPD_ENABLED" ||
    (link.visibility_group === "SAFETY_GUARD" &&
      link.id.toLowerCase().includes("aopd"));
  if (isAopdLink && !showAopdLaserVolume) {
    return { mode: "HIDDEN", alpha: 0.0, hardwareDisabled: false };
  }

  const isShellLink =
    link.visibility_group !== null &&
    link.visibility_group !== undefined &&
    SHELL_AFFECTED_GROUPS.has(link.visibility_group);

  let mode: ShellVisibilityMode;
  if (isShellLink) {
    if (frameDisplayModeOverride !== null) {
      mode = frameDisplayModeOverride;
    } else if (link.default_visibility) {
      mode = link.default_visibility;
    } else {
      mode = getCategoryDefaultFrameMode(machineCategory);
    }
  } else {
    mode = link.default_visibility ?? "SOLID";
  }

  const rawAlpha =
    typeof link.xray_alpha === "number" && Number.isFinite(link.xray_alpha)
      ? Math.min(1, Math.max(0.02, link.xray_alpha))
      : DEFAULT_XRAY_ALPHA;

  return {
    mode,
    alpha: mode === "XRAY_GHOST" ? rawAlpha : 1.0,
    hardwareDisabled: false,
  };
}

export interface AopdBeamAppearance {
  visible: boolean;
  colorHex: string;
  opacity: number;
}

/**
 * Resolve translucent AOPD laser curtain appearance for E12 / SAFETY_GUARD links.
 * Safety Invariant: showAopdLaserVolume is rendering-only and NEVER disables backend guard checks.
 */
export function getAopdBeamAppearance(
  isSafetyGuard: boolean,
  aopdBlocked: boolean,
  showAopdLaserVolume: boolean,
): AopdBeamAppearance {
  const colorHex = aopdBlocked ? "#ef4444" : "#22c55e";
  if (!isSafetyGuard || !showAopdLaserVolume) {
    return {
      visible: false,
      colorHex,
      opacity: 0,
    };
  }
  return {
    visible: true,
    colorHex,
    opacity: aopdBlocked ? 0.55 : 0.3,
  };
}

export type SkewLevel = "NORMAL" | "ADVISORY" | "CRITICAL";

/**
 * Classify dual-gantry |Y1 - Y2| skew against frozen v1.1 thresholds:
 * - > warningMm (default 0.30 mm) -> ADVISORY
 * - > tripMm    (default 1.00 mm) -> CRITICAL (SMC606_Y1_Y2_SKEW_FAULT)
 */
export function classifySkewLevel(
  skewMm: number,
  warningMm = 0.3,
  tripMm = 1.0,
): SkewLevel {
  if (!Number.isFinite(skewMm)) return "NORMAL";
  const absSkew = Math.abs(skewMm);
  if (absSkew > tripMm) return "CRITICAL";
  if (absSkew > warningMm) return "ADVISORY";
  return "NORMAL";
}

export interface CollisionLevelStyle {
  level: CollisionLevel;
  priority: number;
  hex: string;
  emissiveIntensity: number;
  bgHex: string;
  borderHex: string;
  textHex: string;
  label: string;
}

export const COLLISION_LEVEL_STYLES: Readonly<Record<CollisionLevel, CollisionLevelStyle>> = {
  CRITICAL: {
    level: "CRITICAL",
    priority: 4,
    hex: "#dc2626",
    emissiveIntensity: 0.85,
    bgHex: "rgba(127, 29, 29, 0.85)",
    borderHex: "#ef4444",
    textHex: "#fecaca",
    label: "CRITICAL",
  },
  GUARD_TRIP: {
    level: "GUARD_TRIP",
    priority: 3,
    hex: "#a855f7",
    emissiveIntensity: 0.78,
    bgHex: "rgba(76, 29, 149, 0.82)",
    borderHex: "#c084fc",
    textHex: "#f3e8ff",
    label: "GUARD TRIP",
  },
  ADVISORY: {
    level: "ADVISORY",
    priority: 2,
    hex: "#f59e0b",
    emissiveIntensity: 0.65,
    bgHex: "rgba(120, 53, 15, 0.82)",
    borderHex: "#fbbf24",
    textHex: "#fef3c7",
    label: "ADVISORY",
  },
  PROCESS: {
    level: "PROCESS",
    priority: 1,
    hex: "#06b6d4",
    emissiveIntensity: 0.55,
    bgHex: "rgba(22, 78, 99, 0.82)",
    borderHex: "#22d3ee",
    textHex: "#cffafe",
    label: "PROCESS",
  },
};

export function normalizeEventLevel(ev: CollisionEventDto): CollisionLevel {
  if (
    ev.level === "CRITICAL" ||
    ev.level === "ADVISORY" ||
    ev.level === "PROCESS" ||
    ev.level === "GUARD_TRIP"
  ) {
    return ev.level;
  }
  // Backward compatibility fallback for legacy severity strings
  if (ev.severity === "FATAL_CRASH") return "CRITICAL";
  if (ev.severity === "PROBE_CONTACT_WHEN_ARMED") return "GUARD_TRIP";
  if (ev.severity === "PROCESS_CONTACT_WHEN_SPINDLE_ON") return "PROCESS";
  return "ADVISORY";
}

/**
 * Compute highest-priority collision highlight per body ID.
 * Priority: CRITICAL (4) > GUARD_TRIP (3) > ADVISORY (2) > PROCESS (1).
 */
export function buildBodyHighlightMap(
  events: readonly CollisionEventDto[] | undefined,
): Map<string, CollisionLevel> {
  const map = new Map<string, CollisionLevel>();
  if (!events || events.length === 0) return map;

  for (const ev of events) {
    const lvl = normalizeEventLevel(ev);
    const prio = COLLISION_LEVEL_STYLES[lvl].priority;
    for (const bodyId of [ev.a, ev.b]) {
      if (!bodyId) continue;
      const prev = map.get(bodyId);
      if (!prev || prio > COLLISION_LEVEL_STYLES[prev].priority) {
        map.set(bodyId, lvl);
      }
    }
  }
  return map;
}

export function getHighestCollisionLevel(
  hasFatalCrash: boolean,
  events: readonly CollisionEventDto[] | undefined,
): CollisionLevel | null {
  if (hasFatalCrash) return "CRITICAL";
  if (!events || events.length === 0) return null;

  let highest: CollisionLevel | null = null;
  let highestPrio = 0;
  for (const ev of events) {
    const lvl = normalizeEventLevel(ev);
    const prio = COLLISION_LEVEL_STYLES[lvl].priority;
    if (prio > highestPrio) {
      highest = lvl;
      highestPrio = prio;
    }
  }
  return highest;
}
