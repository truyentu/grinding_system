/**
 * Pure, framework-agnostic M6 process visualization & telemetry helpers for:
 * - Fiber Laser Tube (`laser_tube`): ENC5 standoff / bFreezeZ / perforation / chuck sync badge
 * - 5-DOF 3P2R Arc Welding (`welder_3p2r`): ±270° cable-twist classifier
 * - 5-DOF 3P2R Spray Painting (`painter_3p2r`): thickness zone classifier, smooth RGB vertex
 *   color ramp, and non-Z-fighting Three.js heatmap geometry buffer builder
 * - Category-aware +Z-up camera framing for all 3 M6 machines
 */

import type {
  CableTwistLevel,
  CameraPreset,
  M6MachineCategory,
  MachineCategory,
  SprayHeatmapGridDTO,
  Vec3,
} from "../types/sim.ts";

export type SprayThicknessZone =
  | "UNCOATED"
  | "UNDER_SPRAY"
  | "NOMINAL"
  | "RUN_SAG";

export type LaserStandoffStatus = "OK" | "FREEZE_Z" | "ADVISORY" | "CRITICAL";

export interface LaserStandoffBadge {
  status: LaserStandoffStatus;
  label: string;
  colorHex: string;
}

export interface SprayHeatmapBuffers {
  positions: Float32Array;
  normals: Float32Array;
  colors: Float32Array;
  indices: Uint32Array;
}

export interface M6CameraPresetPose {
  position: Vec3;
  target: Vec3;
  up: Vec3;
  fov: number;
  near: number;
  far: number;
}

const SLATE_UNCOATED_RGB: Vec3 = [0.28, 0.33, 0.41];
const UNDER_BLUE_RGB: Vec3 = [0.12, 0.4, 0.95];
const UNDER_CYAN_RGB: Vec3 = [0.06, 0.78, 0.95];
const NOMINAL_LOW_RGB: Vec3 = [0.06, 0.8, 0.56];
const NOMINAL_PEAK_RGB: Vec3 = [0.13, 0.85, 0.36];
const NOMINAL_HIGH_AMBER_RGB: Vec3 = [0.96, 0.72, 0.1];
const RUN_SAG_CRIMSON_RGB: Vec3 = [0.94, 0.15, 0.15];

function clamp01(value: number): number {
  if (!Number.isFinite(value)) return 0;
  return Math.min(1, Math.max(0, value));
}

function lerpRgb(a: Vec3, b: Vec3, t: number): Vec3 {
  const k = clamp01(t);
  return [
    a[0] + (b[0] - a[0]) * k,
    a[1] + (b[1] - a[1]) * k,
    a[2] + (b[2] - a[2]) * k,
  ];
}

function isFiniteVec3(v: unknown): v is Vec3 {
  return (
    Array.isArray(v) &&
    v.length === 3 &&
    typeof v[0] === "number" &&
    typeof v[1] === "number" &&
    typeof v[2] === "number" &&
    Number.isFinite(v[0]) &&
    Number.isFinite(v[1]) &&
    Number.isFinite(v[2])
  );
}

function normalizeVec3Safe(v: Vec3): Vec3 | null {
  const len = Math.hypot(v[0], v[1], v[2]);
  if (!Number.isFinite(len) || len < 1e-9) return null;
  return [v[0] / len, v[1] / len, v[2] / len];
}

function crossVec3(a: Vec3, b: Vec3): Vec3 {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

export function isM6MachineCategory(
  category: MachineCategory | undefined,
): category is M6MachineCategory {
  return (
    category === "laser_tube" ||
    category === "welder_3p2r" ||
    category === "painter_3p2r"
  );
}

/**
 * Classify per-vertex paint deposition thickness Δh_v (um) into quality zones:
 * - <= 0 um                  -> UNCOATED
 * - (0, minTargetUm)         -> UNDER_SPRAY (default < 40 um)
 * - [minTargetUm, runSagUm]  -> NOMINAL     (default 40..120 um)
 * - > runSagUm               -> RUN_SAG     (default > 120 um)
 */
export function classifySprayThicknessZone(
  thicknessUm: number,
  minTargetUm = 40,
  runSagUm = 120,
): SprayThicknessZone {
  if (!Number.isFinite(thicknessUm) || thicknessUm <= 0) {
    return "UNCOATED";
  }
  const safeMin = Number.isFinite(minTargetUm) && minTargetUm > 0 ? minTargetUm : 40;
  const safeSag =
    Number.isFinite(runSagUm) && runSagUm >= safeMin ? runSagUm : Math.max(120, safeMin);

  if (thicknessUm < safeMin) {
    return "UNDER_SPRAY";
  }
  if (thicknessUm <= safeSag) {
    return "NOMINAL";
  }
  return "RUN_SAG";
}

/**
 * Map paint thickness (um) to smooth linear RGB in [0, 1] for Three.js vertex colors:
 * - 0 um                       -> slate gray [0.28, 0.33, 0.41]
 * - (0, minTargetUm)           -> deep blue -> cyan [0.12..0.06, 0.40..0.78, 0.95]
 * - [minTargetUm, runSagUm]    -> emerald green (peak at nominalTargetUm) -> yellow-amber
 * - > runSagUm                 -> bright orange -> crimson red [0.94, 0.15, 0.15]
 */
export function sprayThicknessToRgb(
  thicknessUm: number,
  minTargetUm = 40,
  nominalTargetUm = 70,
  runSagUm = 120,
): Vec3 {
  if (!Number.isFinite(thicknessUm) || thicknessUm <= 0) {
    return [...SLATE_UNCOATED_RGB];
  }

  const safeMin =
    Number.isFinite(minTargetUm) && minTargetUm > 0 ? minTargetUm : 40;
  const safeSag =
    Number.isFinite(runSagUm) && runSagUm > safeMin
      ? runSagUm
      : Math.max(120, safeMin + 20);
  const safeNominal =
    Number.isFinite(nominalTargetUm) &&
    nominalTargetUm > safeMin &&
    nominalTargetUm < safeSag
      ? nominalTargetUm
      : safeMin + (safeSag - safeMin) * 0.375;

  if (thicknessUm < safeMin) {
    const t = clamp01(thicknessUm / safeMin);
    return lerpRgb(UNDER_BLUE_RGB, UNDER_CYAN_RGB, t);
  }

  if (thicknessUm <= safeNominal) {
    const t = clamp01((thicknessUm - safeMin) / (safeNominal - safeMin));
    return lerpRgb(NOMINAL_LOW_RGB, NOMINAL_PEAK_RGB, t);
  }

  if (thicknessUm <= safeSag) {
    const t = clamp01((thicknessUm - safeNominal) / (safeSag - safeNominal));
    return lerpRgb(NOMINAL_PEAK_RGB, NOMINAL_HIGH_AMBER_RGB, t);
  }

  // Run-sag (> runSagUm): rapid bright-orange -> crimson red transition over 40 um span
  const sagSpan = Math.max(40, (safeSag - safeNominal) * 0.8);
  const t = clamp01((thicknessUm - safeSag) / sagSpan);
  return lerpRgb(NOMINAL_HIGH_AMBER_RGB, RUN_SAG_CRIMSON_RGB, t);
}

/**
 * Build flat TypedArray geometry buffers for a rows × cols spray-painting heatmap surface grid,
 * offset slightly (+0.35 mm by default) along surface normal (u × v) to prevent Z-fighting.
 */
export function buildSprayHeatmapGeometryBuffers(
  grid: SprayHeatmapGridDTO | null | undefined,
  minTargetUm = 40,
  nominalTargetUm = 70,
  runSagUm = 120,
  normalOffsetMm = 0.35,
): SprayHeatmapBuffers {
  const empty = (): SprayHeatmapBuffers => ({
    positions: new Float32Array(0),
    normals: new Float32Array(0),
    colors: new Float32Array(0),
    indices: new Uint32Array(0),
  });

  if (!grid || typeof grid !== "object") {
    return empty();
  }

  const { rows, cols, origin_local, u_axis_local, v_axis_local, width_mm, height_mm, thickness_um } =
    grid;

  if (
    !Number.isInteger(rows) ||
    !Number.isInteger(cols) ||
    rows < 2 ||
    cols < 2 ||
    !Number.isFinite(width_mm) ||
    !Number.isFinite(height_mm) ||
    width_mm <= 0 ||
    height_mm <= 0 ||
    !isFiniteVec3(origin_local) ||
    !isFiniteVec3(u_axis_local) ||
    !isFiniteVec3(v_axis_local)
  ) {
    return empty();
  }

  const u = normalizeVec3Safe(u_axis_local);
  const v = normalizeVec3Safe(v_axis_local);
  if (!u || !v) {
    return empty();
  }

  const n = normalizeVec3Safe(crossVec3(u, v));
  if (!n) {
    return empty();
  }

  const safeOffset = Number.isFinite(normalOffsetMm) ? normalOffsetMm : 0.35;
  const vertexCount = rows * cols;
  const indexCount = (rows - 1) * (cols - 1) * 6;

  const positions = new Float32Array(vertexCount * 3);
  const normals = new Float32Array(vertexCount * 3);
  const colors = new Float32Array(vertexCount * 3);
  const indices = new Uint32Array(indexCount);

  const ox = origin_local[0] + n[0] * safeOffset;
  const oy = origin_local[1] + n[1] * safeOffset;
  const oz = origin_local[2] + n[2] * safeOffset;

  const rowDenom = rows - 1;
  const colDenom = cols - 1;
  const hasThickness = Array.isArray(thickness_um);

  for (let r = 0; r < rows; r += 1) {
    const vDist = (r / rowDenom) * height_mm;
    const vx = v[0] * vDist;
    const vy = v[1] * vDist;
    const vz = v[2] * vDist;

    for (let c = 0; c < cols; c += 1) {
      const idx = r * cols + c;
      const uDist = (c / colDenom) * width_mm;
      const base = idx * 3;

      positions[base] = ox + u[0] * uDist + vx;
      positions[base + 1] = oy + u[1] * uDist + vy;
      positions[base + 2] = oz + u[2] * uDist + vz;

      normals[base] = n[0];
      normals[base + 1] = n[1];
      normals[base + 2] = n[2];

      const rawThickness =
        hasThickness && idx < thickness_um.length ? thickness_um[idx] : 0;
      const [cr, cg, cb] = sprayThicknessToRgb(
        rawThickness,
        minTargetUm,
        nominalTargetUm,
        runSagUm,
      );
      colors[base] = cr;
      colors[base + 1] = cg;
      colors[base + 2] = cb;
    }
  }

  let ptr = 0;
  for (let r = 0; r < rows - 1; r += 1) {
    for (let c = 0; c < cols - 1; c += 1) {
      const i00 = r * cols + c;
      const i10 = i00 + 1;
      const i01 = (r + 1) * cols + c;
      const i11 = i01 + 1;

      indices[ptr++] = i00;
      indices[ptr++] = i10;
      indices[ptr++] = i11;

      indices[ptr++] = i00;
      indices[ptr++] = i11;
      indices[ptr++] = i01;
    }
  }

  return { positions, normals, colors, indices };
}

/**
 * Classify 5-DOF 3P2R wrist R cable-twist risk against ±240° ADVISORY and ±270° CRITICAL limits.
 */
export function classifyCableTwistLevel(
  wristRDeg: number,
  warningDeg = 240,
  limitDeg = 270,
): CableTwistLevel {
  if (!Number.isFinite(wristRDeg)) {
    return "NORMAL";
  }
  const absR = Math.abs(wristRDeg);
  if (absR > limitDeg) {
    return "CRITICAL";
  }
  if (absR >= warningDeg) {
    return "ADVISORY";
  }
  return "NORMAL";
}

/**
 * Classify Fiber Laser Tube capacitive height standoff, bFreezeZ corner-roll gate,
 * opposite-wall perforation warning, and dual-chuck |A1-A2| synchronization fault.
 */
export function classifyLaserStandoff(
  heightMm: number,
  tipCrashMm = 0.25,
  freezeZ = false,
  oppositeWallPerforation = false,
  chuckSyncErrDeg = 0,
  chuckSyncLimitDeg = 0.3,
): LaserStandoffBadge {
  if (Number.isFinite(heightMm) && heightMm < tipCrashMm) {
    return {
      status: "CRITICAL",
      label: "TIP CRASH TRIP",
      colorHex: "#ef4444",
    };
  }
  if (
    Number.isFinite(chuckSyncErrDeg) &&
    Math.abs(chuckSyncErrDeg) > chuckSyncLimitDeg
  ) {
    return {
      status: "CRITICAL",
      label: "CHUCK SYNC FAULT",
      colorHex: "#ef4444",
    };
  }
  if (oppositeWallPerforation) {
    return {
      status: "ADVISORY",
      label: "OPPOSITE-WALL PERFORATION",
      colorHex: "#f59e0b",
    };
  }
  if (freezeZ) {
    return {
      status: "FREEZE_Z",
      label: "FREEZE Z (CORNER ROLL)",
      colorHex: "#38bdf8",
    };
  }
  return {
    status: "OK",
    label: "STANDOFF OK",
    colorHex: "#10b981",
  };
}

/**
 * Standardized +Z-up camera framing for M6 machine envelopes:
 * - laser_tube:   2200 mm dual-chuck rotary tube bed
 * - welder_3p2r:  1000 × 1000 × 800 mm 5-DOF 3P2R welding gantry
 * - painter_3p2r: 2500 × 1200 × 1000 mm 5-DOF 3P2R purged-plenum booth
 */
export function getM6CameraPresetPose(
  category: M6MachineCategory,
  preset: CameraPreset,
): M6CameraPresetPose {
  const up: Vec3 = [0, 0, 1];

  switch (category) {
    case "laser_tube": {
      const target: Vec3 = [0, 0, 260];
      switch (preset) {
        case "FRONT_OPERATOR":
          return {
            position: [0, -3100, 520],
            target,
            up,
            fov: 38,
            near: 2,
            far: 18000,
          };
        case "SIDE_THROAT_CUTAWAY":
          return {
            position: [3600, 0, 420],
            target,
            up,
            fov: 28,
            near: 2,
            far: 18000,
          };
        case "REAR_BACKGAUGE":
          return {
            position: [-2100, 2400, 1450],
            target,
            up,
            fov: 42,
            near: 2,
            far: 18000,
          };
        case "TOP_DRIVETRAIN":
          return {
            position: [0, -700, 3400],
            target,
            up,
            fov: 40,
            near: 2,
            far: 18000,
          };
        case "ISO_FRONT_RIGHT":
        default:
          return {
            position: [2200, -2400, 1550],
            target,
            up,
            fov: 42,
            near: 2,
            far: 18000,
          };
      }
    }

    case "welder_3p2r": {
      const target: Vec3 = [500, 500, 420];
      switch (preset) {
        case "FRONT_OPERATOR":
          return {
            position: [500, -1850, 620],
            target,
            up,
            fov: 38,
            near: 2,
            far: 16000,
          };
        case "SIDE_THROAT_CUTAWAY":
          return {
            position: [2850, 500, 520],
            target,
            up,
            fov: 28,
            near: 2,
            far: 16000,
          };
        case "REAR_BACKGAUGE":
          return {
            position: [-1050, 2250, 1450],
            target,
            up,
            fov: 42,
            near: 2,
            far: 16000,
          };
        case "TOP_DRIVETRAIN":
          return {
            position: [500, -120, 2750],
            target,
            up,
            fov: 40,
            near: 2,
            far: 16000,
          };
        case "ISO_FRONT_RIGHT":
        default:
          return {
            position: [1950, -1350, 1450],
            target,
            up,
            fov: 42,
            near: 2,
            far: 16000,
          };
      }
    }

    case "painter_3p2r": {
      const target: Vec3 = [1250, 600, 550];
      switch (preset) {
        case "FRONT_OPERATOR":
          return {
            position: [1250, -3450, 750],
            target,
            up,
            fov: 38,
            near: 5,
            far: 25000,
          };
        case "SIDE_THROAT_CUTAWAY":
          return {
            position: [5600, 600, 650],
            target,
            up,
            fov: 26,
            near: 5,
            far: 25000,
          };
        case "REAR_BACKGAUGE":
          return {
            position: [-1250, 3550, 1950],
            target,
            up,
            fov: 42,
            near: 5,
            far: 25000,
          };
        case "TOP_DRIVETRAIN":
          return {
            position: [1250, -350, 4450],
            target,
            up,
            fov: 40,
            near: 5,
            far: 25000,
          };
        case "ISO_FRONT_RIGHT":
        default:
          return {
            position: [3650, -2450, 1950],
            target,
            up,
            fov: 42,
            near: 5,
            far: 25000,
          };
      }
    }
  }
}
