import type {
  CamSynthesisArtifactKind,
  CertificationArtifactKind,
  CertificationTargetsDTO,
  CertificationVerdict,
  EndfaceCamParamsDTO,
  FluteCertificationResultDTO,
  GrinderToolRecipeDTO,
  MachineCategory,
  MetrologyReportDTO,
  MetrologySlicePlaneDTO,
  PitchMode,
  Smc600PackageArtifactKind,
  Smc600PackageSummaryDTO,
  SubtractiveSummaryDTO,
} from "../types/sim.ts";

export interface ParsedFluteAnglesResult {
  valid: boolean;
  angles: number[];
  error: string | null;
}

export function circularAngleDiffDeg(a: number, b: number): number {
  const raw = (((a - b + 180) % 360) + 360) % 360 - 180;
  return Math.abs(raw);
}

export function detectPitchMode(angles: readonly number[]): PitchMode {
  if (angles.length <= 1) return "equal";
  const step = 360 / angles.length;
  const base = angles[0];
  for (let i = 0; i < angles.length; i++) {
    if (circularAngleDiffDeg(angles[i] - base, i * step) > 0.01) {
      return "unequal";
    }
  }
  return "equal";
}

export function parseFluteAnglesCsv(raw: string): ParsedFluteAnglesResult {
  const trimmed = raw.trim();
  if (!trimmed) {
    return { valid: true, angles: [], error: null };
  }

  const tokens = trimmed
    .split(/[,;\s]+/)
    .map((t) => t.trim())
    .filter((t) => t.length > 0);

  if (tokens.length === 0) {
    return { valid: true, angles: [], error: null };
  }
  if (tokens.length > 24) {
    return {
      valid: false,
      angles: [],
      error: `Too many flutes (${tokens.length}); maximum supported is 24.`,
    };
  }

  const parsed: number[] = [];
  for (const tok of tokens) {
    const val = Number(tok);
    if (!Number.isFinite(val)) {
      return {
        valid: false,
        angles: [],
        error: `Invalid flute C angle '${tok}': expected finite degrees.`,
      };
    }
    const rounded = Math.round(val * 1e6) / 1e6;
    parsed.push(Object.is(rounded, -0) ? 0 : rounded);
  }

  for (let i = 0; i < parsed.length; i++) {
    for (let j = i + 1; j < parsed.length; j++) {
      if (circularAngleDiffDeg(parsed[i], parsed[j]) < 1e-3) {
        return {
          valid: false,
          angles: [],
          error: `Duplicate flute C angles modulo 360° (${parsed[i]}° and ${parsed[j]}°).`,
        };
      }
    }
  }

  return { valid: true, angles: parsed, error: null };
}

export function formatFluteAnglesCsv(angles: readonly number[]): string {
  return angles
    .map((a) => {
      const r = Math.round(a * 1000) / 1000;
      return String(Object.is(r, -0) ? 0 : r);
    })
    .join(", ");
}

export function computeCommandedFluteAngles(
  angles: readonly number[],
  c0DatumDeg: number,
): number[] {
  const c0 = Number.isFinite(c0DatumDeg) ? c0DatumDeg : 0;
  return angles.map((a) => {
    const r = Math.round((c0 + a) * 1e6) / 1e6;
    return Object.is(r, -0) ? 0 : r;
  });
}

export function buildTargetsFromRecipe(
  recipe: Pick<
    GrinderToolRecipeDTO,
    | "diameter_mm"
    | "measured_diameter_mm"
    | "primary_clearance_deg"
    | "secondary_clearance_deg"
    | "primary_land_width_mm"
  >,
  overrides?: Partial<CertificationTargetsDTO>,
): CertificationTargetsDTO {
  const effDiameter =
    typeof recipe.measured_diameter_mm === "number" &&
    Number.isFinite(recipe.measured_diameter_mm) &&
    recipe.measured_diameter_mm > 0
      ? recipe.measured_diameter_mm
      : recipe.diameter_mm;

  const base: CertificationTargetsDTO = {
    target_primary_clearance_deg: recipe.primary_clearance_deg,
    primary_tol_deg: 0.5,
    target_secondary_clearance_deg:
      typeof recipe.secondary_clearance_deg === "number" &&
      Number.isFinite(recipe.secondary_clearance_deg)
        ? recipe.secondary_clearance_deg
        : null,
    secondary_tol_deg: 0.8,
    target_land_width_mm: recipe.primary_land_width_mm,
    land_tol_mm: 0.15,
    min_land_width_mm:
      Math.round(Math.min(0.3, 0.5 * recipe.primary_land_width_mm) * 1e4) / 1e4,
    max_apex_drop_mm: 0.25,
    slice_radius_mm: Math.round(0.375 * effDiameter * 1e5) / 1e5,
  };

  if (!overrides) return base;
  return {
    ...base,
    ...overrides,
  };
}

export function formatSignedDelta(
  delta: number | null | undefined,
  unit: string,
  digits = 2,
): string {
  if (typeof delta !== "number" || !Number.isFinite(delta)) {
    return "—";
  }
  const factor = Math.pow(10, digits);
  const rounded = Math.round(delta * factor) / factor;
  const clean = Object.is(rounded, -0) || Math.abs(rounded) < 0.5 / factor ? 0 : rounded;
  const sign = clean >= 0 ? "+" : "";
  return `${sign}${clean.toFixed(digits)}${unit}`;
}

const DEFAULT_SLICE_PLANE: MetrologySlicePlaneDTO = {
  origin: [0, 3.75, 0],
  normal: [0, 1, 0],
  u_axis: [-1, 0, 0],
  v_axis: [0, 0, 1],
};

export function fluteResultToMetrologyReport(
  flute: FluteCertificationResultDTO,
  subtractive: SubtractiveSummaryDTO,
): MetrologyReportDTO {
  const sp = flute.slice_plane;
  const validSlicePlane: MetrologySlicePlaneDTO =
    sp &&
    Array.isArray(sp.origin) &&
    Array.isArray(sp.normal) &&
    Array.isArray(sp.u_axis) &&
    Array.isArray(sp.v_axis)
      ? sp
      : DEFAULT_SLICE_PLANE;

  return {
    primary_clearance_deg: flute.measured_primary_deg,
    secondary_clearance_deg: flute.measured_secondary_deg,
    land_width_mm: flute.measured_land_width_mm,
    undercut_detected: flute.undercut_detected,
    undercut_reasons: flute.undercut_reasons ?? [],
    removed_volume_mm3: subtractive.removed_volume_mm3,
    remaining_volume_mm3: subtractive.remaining_volume_mm3,
    slice_plane: validSlicePlane,
    profile_2d: flute.profile_2d ?? [],
    facets: flute.facets ?? [],
  };
}

export function buildCertificationArtifactUrl(
  machineId: string,
  kind:
    | CertificationArtifactKind
    | CamSynthesisArtifactKind
    | Smc600PackageArtifactKind,
): string {
  return `/api/machines/${encodeURIComponent(machineId)}/certification/latest/${kind}`;
}

export function buildCamSynthesisArtifactUrl(
  machineId: string,
  kind: CamSynthesisArtifactKind | Smc600PackageArtifactKind,
): string {
  return `/api/machines/${encodeURIComponent(machineId)}/cam/latest/${kind}`;
}

export function buildSmc600PackageArtifactUrl(
  machineId: string,
  kind: Smc600PackageArtifactKind,
): string {
  return `/api/machines/${encodeURIComponent(machineId)}/cam/latest/${kind}`;
}

export function isSmc600PackageReadyForExport(
  machineCategory?: MachineCategory,
  verdict?: CertificationVerdict | null,
  pkg?: Smc600PackageSummaryDTO | null,
): boolean {
  if (machineCategory !== "grinder" || verdict !== "PASS" || !pkg) {
    return false;
  }
  return (
    pkg.review_only === 1 &&
    pkg.allow_live_hardware === false &&
    pkg.static_audit_pass === true &&
    pkg.bench_sil_status === "SIL_SIMULATED_PASS" &&
    pkg.bench_sil_passed_cases === pkg.bench_sil_total_cases &&
    pkg.bench_sil_total_cases > 0
  );
}

export function formatSmc600PackageBadge(pkg: Smc600PackageSummaryDTO): string {
  return `SMC600 BASIC (ReviewOnly=${pkg.review_only}) + ${pkg.bench_sil_passed_cases}/${pkg.bench_sil_total_cases} SIL Bench Cases`;
}

export interface RawEndfaceSynthesisInputs {
  roughPassesRaw: string;
  finishPassesRaw: string;
  cutFeedRaw: string;
  sparkOutPassesRaw?: string;
  roughStockRaw?: string;
  safeRetractRaw?: string;
}

export function normalizeEndfaceSynthesisInputs(
  raw: RawEndfaceSynthesisInputs,
): EndfaceCamParamsDTO {
  const rp = Number.parseInt(raw.roughPassesRaw, 10);
  const rough_passes = Number.isFinite(rp)
    ? Math.max(0, Math.min(25, rp))
    : 2;

  const fp = Number.parseInt(raw.finishPassesRaw, 10);
  const finish_passes = Number.isFinite(fp)
    ? Math.max(1, Math.min(15, fp))
    : 1;

  const sp =
    raw.sparkOutPassesRaw !== undefined
      ? Number.parseInt(raw.sparkOutPassesRaw, 10)
      : 1;
  const spark_out_passes = Number.isFinite(sp)
    ? Math.max(0, Math.min(10, sp))
    : 1;

  const rs =
    raw.roughStockRaw !== undefined ? Number.parseFloat(raw.roughStockRaw) : 0.1;
  const rough_stock_mm =
    Number.isFinite(rs) && rs >= 0 ? Math.min(2.0, rs) : 0.1;

  const cf = Number.parseFloat(raw.cutFeedRaw);
  const cut_feed_mm_min =
    Number.isFinite(cf) && cf > 1.0 ? Math.min(10000, cf) : 240.0;
  const plunge_feed_mm_min = Math.max(
    25.0,
    Math.round(0.5 * cut_feed_mm_min * 100) / 100,
  );

  const sr =
    raw.safeRetractRaw !== undefined
      ? Number.parseFloat(raw.safeRetractRaw)
      : 12.0;
  const safe_retract_mm =
    Number.isFinite(sr) && sr >= 2.0 ? Math.min(80.0, sr) : 12.0;

  return {
    rough_stock_mm,
    rough_passes,
    finish_passes,
    spark_out_passes,
    cut_feed_mm_min,
    plunge_feed_mm_min,
    safe_retract_mm,
    include_setter_probe: true,
  };
}
