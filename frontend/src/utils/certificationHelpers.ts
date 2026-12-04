import type {
  BallNoseCamParamsDTO,
  BallNoseCycleMode,
  BallNoseFluteCertificationResultDTO,
  CamSynthesisArtifactKind,
  CertificationArtifactKind,
  CertificationTargetsDTO,
  CertificationVerdict,
  EndfaceCamParamsDTO,
  FluteCertificationResultDTO,
  FlutingEndGeometryMode,
  FlutingFromSolidCycleMode,
  FlutingFromSolidParamsDTO,
  GrinderToolRecipeDTO,
  HelicalCycleMode,
  HelicalRegrindParamsDTO,
  MachineCategory,
  MetrologyReportDTO,
  MetrologySliceMode,
  MetrologySlicePlaneDTO,
  MrAe20DualWheelCycleMode,
  MrAe20DualWheelParamsDTO,
  MrAe20DualWheelSummaryDTO,
  MrAe20ProbingSummaryDTO,
  MrAe20RegrindSubMode,
  PitchMode,
  RadialFluteSliceResultDTO,
  RadialSliceCertificationSummaryDTO,
  Smc600PackageArtifactKind,
  Smc600PackageSummaryDTO,
  Smc600PvtArtifactKind,
  Smc600PvtPackageSummaryDTO,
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

export function radialFluteResultToMetrologyReport(
  radialSlice: RadialSliceCertificationSummaryDTO,
  flute: RadialFluteSliceResultDTO,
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
      : {
          origin: [0, 0, radialSlice.z_slice_mm],
          normal: [0, 0, -1],
          u_axis: [0, 1, 0],
          v_axis: [1, 0, 0],
        };

  return {
    slice_mode: "radial_od",
    z_slice_mm: flute.z_slice_mm ?? radialSlice.z_slice_mm,
    measured_outer_diameter_mm:
      flute.measured_outer_diameter_mm ?? radialSlice.measured_outer_diameter_mm,
    core_diameter_mm:
      flute.measured_core_diameter_mm ?? radialSlice.measured_core_diameter_mm,
    od_primary_clearance_deg: flute.measured_od_primary_deg,
    od_secondary_clearance_deg: flute.measured_od_secondary_deg,
    od_land_width_mm: flute.measured_od_land_width_mm,
    overcut_detected: flute.overcut_detected ?? false,
    overcut_reasons: flute.overcut_reasons ?? [],
    primary_clearance_deg: flute.measured_od_primary_deg,
    secondary_clearance_deg: flute.measured_od_secondary_deg,
    land_width_mm: flute.measured_od_land_width_mm,
    undercut_detected: flute.undercut_detected || flute.overcut_detected,
    undercut_reasons: Array.from(
      new Set([
        ...(flute.undercut_reasons ?? []),
        ...(flute.overcut_reasons ?? []),
      ]),
    ),
    removed_volume_mm3: subtractive.removed_volume_mm3,
    remaining_volume_mm3: subtractive.remaining_volume_mm3,
    slice_plane: validSlicePlane,
    profile_2d: flute.profile_2d ?? [],
    facets: flute.facets ?? [],
  };
}

export function fluteGulletResultToMetrologyReport(
  radialSlice: RadialSliceCertificationSummaryDTO,
  flute: RadialFluteSliceResultDTO,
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
      : {
          origin: [0, 0, radialSlice.z_slice_mm],
          normal: [0, 0, -1],
          u_axis: [0, 1, 0],
          v_axis: [1, 0, 0],
        };

  const openCore = Boolean(flute.open_core_defect);
  const hookOvercut = Boolean(flute.rake_hook_overcut);
  const adjGouged = Boolean(flute.adjacent_flank_gouged);
  const combinedReasons = Array.from(
    new Set([
      ...(flute.undercut_reasons ?? []),
      ...(flute.overcut_reasons ?? []),
    ]),
  );

  return {
    slice_mode: "flute_gullet",
    z_slice_mm: flute.z_slice_mm ?? radialSlice.z_slice_mm,
    measured_outer_diameter_mm:
      flute.measured_outer_diameter_mm ?? radialSlice.measured_outer_diameter_mm,
    core_diameter_mm:
      flute.measured_core_diameter_mm ?? radialSlice.measured_core_diameter_mm,
    measured_radial_rake_deg: flute.measured_radial_rake_deg ?? null,
    web_thickness_ratio:
      flute.web_thickness_ratio ?? radialSlice.web_thickness_ratio ?? null,
    gullet_area_mm2: flute.gullet_area_mm2 ?? null,
    total_chip_space_area_mm2:
      radialSlice.total_chip_space_area_mm2 ?? null,
    open_core_defect: openCore,
    rake_hook_overcut: hookOvercut,
    adjacent_flank_gouged: adjGouged,
    rake_profile_2d: flute.rake_profile_2d ?? [],
    od_primary_clearance_deg: flute.measured_od_primary_deg,
    od_secondary_clearance_deg: flute.measured_od_secondary_deg,
    od_land_width_mm: flute.measured_od_land_width_mm,
    overcut_detected:
      Boolean(flute.overcut_detected) || openCore || hookOvercut || adjGouged,
    overcut_reasons: flute.overcut_reasons ?? [],
    primary_clearance_deg: flute.measured_od_primary_deg,
    secondary_clearance_deg: flute.measured_od_secondary_deg,
    land_width_mm: flute.measured_od_land_width_mm,
    undercut_detected:
      Boolean(flute.undercut_detected) ||
      Boolean(flute.overcut_detected) ||
      openCore ||
      hookOvercut ||
      adjGouged,
    undercut_reasons: combinedReasons,
    removed_volume_mm3: subtractive.removed_volume_mm3,
    remaining_volume_mm3: subtractive.remaining_volume_mm3,
    slice_plane: validSlicePlane,
    profile_2d: flute.profile_2d ?? [],
    facets: flute.facets ?? [],
  };
}

export function ballFluteResultToMetrologyReport(
  flute: BallNoseFluteCertificationResultDTO,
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

  const combinedReasons = Array.from(
    new Set([
      ...(flute.undercut_reasons ?? []),
      ...(flute.center_gouge_reasons ?? []),
      ...(flute.blend_gouge_reasons ?? []),
    ]),
  );

  return {
    slice_mode: "ball_meridional",
    nose_kind: flute.nose_kind,
    meridian_angle_deg: flute.meridian_angle_deg,
    nominal_nose_radius_mm: flute.nominal_nose_radius_mm,
    measured_nose_radius_mm: flute.measured_nose_radius_mm,
    nose_profile_max_dev_mm: flute.nose_profile_max_dev_mm,
    ball_primary_clearance_deg: flute.measured_ball_primary_deg,
    ball_secondary_clearance_deg: flute.measured_ball_secondary_deg,
    ball_land_width_mm: flute.measured_ball_land_width_mm,
    center_gouge_detected: flute.center_gouge_detected ?? false,
    center_gouge_reasons: flute.center_gouge_reasons ?? [],
    blend_gouge_detected: flute.blend_gouge_detected ?? false,
    blend_gouge_reasons: flute.blend_gouge_reasons ?? [],
    cutting_edge_3d: flute.cutting_edge_3d ?? [],
    meridional_profile_2d: flute.meridional_profile_2d ?? [],
    primary_clearance_deg: flute.measured_ball_primary_deg,
    secondary_clearance_deg: flute.measured_ball_secondary_deg,
    land_width_mm: flute.measured_ball_land_width_mm,
    undercut_detected:
      flute.undercut_detected ||
      flute.center_gouge_detected ||
      flute.blend_gouge_detected,
    undercut_reasons: combinedReasons,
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
    | Smc600PackageArtifactKind
    | Smc600PvtArtifactKind,
): string {
  return `/api/machines/${encodeURIComponent(machineId)}/certification/latest/${kind}`;
}

export function buildCamSynthesisArtifactUrl(
  machineId: string,
  kind:
    | CamSynthesisArtifactKind
    | Smc600PackageArtifactKind
    | Smc600PvtArtifactKind,
): string {
  return `/api/machines/${encodeURIComponent(machineId)}/cam/latest/${kind}`;
}

export function buildSmc600PackageArtifactUrl(
  machineId: string,
  kind: Smc600PackageArtifactKind,
): string {
  return `/api/machines/${encodeURIComponent(machineId)}/cam/latest/${kind}`;
}

export function buildSmc600PvtArtifactUrl(
  machineId: string,
  kind: Smc600PvtArtifactKind,
): string {
  return `/api/machines/${encodeURIComponent(machineId)}/cam/latest/${kind}`;
}

export function isSmc600PvtReadyForExport(
  machineCategory?: MachineCategory,
  verdict?: CertificationVerdict | null,
  pvt?: Smc600PvtPackageSummaryDTO | null,
): boolean {
  if (machineCategory !== "grinder" || verdict !== "PASS" || !pvt) {
    return false;
  }
  return (
    pvt.review_only === 1 &&
    pvt.allow_live_hardware === false &&
    pvt.static_audit_pass === true &&
    pvt.kinematic_audit_pass === true &&
    pvt.feed_metric_invariant === true &&
    (pvt.tool_change_retract_safe ?? true) === true &&
    Math.abs(pvt.max_overshoot) <= 1e-9 &&
    pvt.total_pvt_tables > 0
  );
}

export function formatSmc600PvtBadge(pvt: Smc600PvtPackageSummaryDTO): string {
  const dualSuffix = pvt.dual_station_latch ? " · Dual-Latch X+C" : "";
  const tcSuffix =
    typeof pvt.tool_change_count === "number" && pvt.tool_change_count > 0
      ? ` · ${pvt.tool_change_count} M6`
      : "";
  return `${pvt.controller_family} PVT (ReviewOnly=${pvt.review_only})${dualSuffix} · ${pvt.total_pvt_tables} tables / ${pvt.total_pvt_knots} knots${tcSuffix}`;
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
  const dualSuffix = pkg.dual_station_latch ? " · Dual-Latch X+C" : "";
  return `SMC600 BASIC (ReviewOnly=${pkg.review_only})${dualSuffix} + ${pkg.bench_sil_passed_cases}/${pkg.bench_sil_total_cases} SIL Bench Cases`;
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

export interface RawHelicalSynthesisInputs extends RawEndfaceSynthesisInputs {
  cycleModeRaw?: string;
  includeEndGash?: boolean;
  helixAngleRaw?: string;
}

export function normalizeHelicalSynthesisInputs(
  raw: RawHelicalSynthesisInputs,
): HelicalRegrindParamsDTO {
  const base = normalizeEndfaceSynthesisInputs(raw);
  const cycle_mode: HelicalCycleMode =
    raw.cycleModeRaw === "complete_regrind"
      ? "complete_regrind"
      : "helical_od_gash";
  let helix_angle_deg: number | null = null;
  if (raw.helixAngleRaw !== undefined && raw.helixAngleRaw.trim() !== "") {
    const parsedHelix = Number.parseFloat(raw.helixAngleRaw);
    if (Number.isFinite(parsedHelix)) {
      helix_angle_deg = Math.max(-80.0, Math.min(80.0, parsedHelix));
    }
  }
  return {
    ...base,
    cycle_mode,
    include_end_gash: raw.includeEndGash ?? true,
    include_gullet_pass: true,
    ...(helix_angle_deg !== null ? { helix_angle_deg } : {}),
  };
}

export function isBallNoseSynthesisMode(
  mode: string,
): mode is BallNoseCycleMode {
  return (
    mode === "ball_nose" ||
    mode === "corner_radius" ||
    mode === "corner_chamfer"
  );
}

export interface RawBallNoseSynthesisInputs extends RawEndfaceSynthesisInputs {
  cycleModeRaw?: string;
  cornerRadiusRaw?: string;
  chamferWidthRaw?: string;
  chamferAngleRaw?: string;
  includeBallGash?: boolean;
  helixAngleRaw?: string;
}

export function normalizeBallNoseSynthesisInputs(
  raw: RawBallNoseSynthesisInputs,
): BallNoseCamParamsDTO {
  const base = normalizeEndfaceSynthesisInputs(raw);
  const cycle_mode: BallNoseCycleMode = isBallNoseSynthesisMode(
    raw.cycleModeRaw ?? "",
  )
    ? (raw.cycleModeRaw as BallNoseCycleMode)
    : "ball_nose";

  let corner_radius_mm: number | null = null;
  if (cycle_mode === "corner_radius") {
    const parsedCr =
      raw.cornerRadiusRaw !== undefined
        ? Number.parseFloat(raw.cornerRadiusRaw)
        : 1.5;
    corner_radius_mm = Number.isFinite(parsedCr)
      ? Math.round(Math.max(0.5, Math.min(4.0, parsedCr)) * 1000) / 1000
      : 1.5;
  }

  let chamfer_width_mm: number | undefined = undefined;
  let chamfer_angle_deg: number | undefined = undefined;
  if (cycle_mode === "corner_chamfer") {
    const parsedCw =
      raw.chamferWidthRaw !== undefined
        ? Number.parseFloat(raw.chamferWidthRaw)
        : 0.75;
    chamfer_width_mm = Number.isFinite(parsedCw)
      ? Math.round(Math.max(0.15, Math.min(3.5, parsedCw)) * 1000) / 1000
      : 0.75;
    const parsedCa =
      raw.chamferAngleRaw !== undefined
        ? Number.parseFloat(raw.chamferAngleRaw)
        : 45.0;
    chamfer_angle_deg = Number.isFinite(parsedCa)
      ? Math.round(Math.max(15.0, Math.min(75.0, parsedCa)) * 100) / 100
      : 45.0;
  }

  let helix_angle_deg: number | null = null;
  if (raw.helixAngleRaw !== undefined && raw.helixAngleRaw.trim() !== "") {
    const parsedHelix = Number.parseFloat(raw.helixAngleRaw);
    if (Number.isFinite(parsedHelix)) {
      helix_angle_deg = Math.max(-80.0, Math.min(80.0, parsedHelix));
    }
  }

  return {
    ...base,
    cycle_mode,
    corner_radius_mm,
    ...(chamfer_width_mm !== undefined ? { chamfer_width_mm } : {}),
    ...(chamfer_angle_deg !== undefined ? { chamfer_angle_deg } : {}),
    include_ball_gash: raw.includeBallGash ?? true,
    ...(helix_angle_deg !== null ? { helix_angle_deg } : {}),
  };
}

export function isFlutingFromSolidSynthesisMode(
  mode: string,
): mode is FlutingFromSolidCycleMode {
  return (
    mode === "fluting_from_solid" || mode === "complete_tool_multiwheel"
  );
}

export interface RawFlutingFromSolidInputs extends RawEndfaceSynthesisInputs {
  cycleModeRaw?: string;
  endGeometryModeRaw?: string;
  targetRadialRakeRaw?: string;
  coreTaperDegRaw?: string;
  coreDiameterStartRaw?: string;
  coreDiameterEndRaw?: string;
  cornerRadiusRaw?: string;
  chamferWidthRaw?: string;
  chamferAngleRaw?: string;
  reliefWheelRecipeIdRaw?: string;
  allow4AxisManualSwivel?: boolean;
  helixAngleRaw?: string;
}

export function normalizeFlutingFromSolidInputs(
  raw: RawFlutingFromSolidInputs,
): FlutingFromSolidParamsDTO {
  const base = normalizeEndfaceSynthesisInputs(raw);
  const cycle_mode: FlutingFromSolidCycleMode =
    raw.cycleModeRaw === "complete_tool_multiwheel"
      ? "complete_tool_multiwheel"
      : "fluting_from_solid";

  const endModeCand = raw.endGeometryModeRaw ?? "flat_end";
  const end_geometry_mode: FlutingEndGeometryMode =
    endModeCand === "corner_radius" ||
    endModeCand === "ball_nose" ||
    endModeCand === "corner_chamfer"
      ? endModeCand
      : "flat_end";

  const parsedRake =
    raw.targetRadialRakeRaw !== undefined
      ? Number.parseFloat(raw.targetRadialRakeRaw)
      : 10.0;
  const target_radial_rake_deg = Number.isFinite(parsedRake)
    ? Math.round(Math.max(-5.0, Math.min(18.0, parsedRake)) * 100) / 100
    : 10.0;

  const parsedTaper =
    raw.coreTaperDegRaw !== undefined
      ? Number.parseFloat(raw.coreTaperDegRaw)
      : 0.6;
  const core_taper_deg = Number.isFinite(parsedTaper)
    ? Math.round(Math.max(-3.0, Math.min(5.0, parsedTaper)) * 1000) / 1000
    : 0.6;

  const parseOptPositive = (s?: string): number | null => {
    if (s === undefined || s.trim() === "") return null;
    const v = Number.parseFloat(s);
    return Number.isFinite(v) && v > 0.2 ? Math.round(v * 1000) / 1000 : null;
  };
  const core_diameter_start_mm = parseOptPositive(raw.coreDiameterStartRaw);
  const core_diameter_end_mm = parseOptPositive(raw.coreDiameterEndRaw);

  let corner_radius_mm: number | null = null;
  if (end_geometry_mode === "corner_radius") {
    const parsedCr =
      raw.cornerRadiusRaw !== undefined
        ? Number.parseFloat(raw.cornerRadiusRaw)
        : 1.5;
    corner_radius_mm = Number.isFinite(parsedCr)
      ? Math.round(Math.max(0.5, Math.min(4.0, parsedCr)) * 1000) / 1000
      : 1.5;
  }

  let chamfer_width_mm: number | undefined = undefined;
  let chamfer_angle_deg: number | undefined = undefined;
  if (end_geometry_mode === "corner_chamfer") {
    const parsedCw =
      raw.chamferWidthRaw !== undefined
        ? Number.parseFloat(raw.chamferWidthRaw)
        : 0.75;
    chamfer_width_mm = Number.isFinite(parsedCw)
      ? Math.round(Math.max(0.15, Math.min(3.5, parsedCw)) * 1000) / 1000
      : 0.75;
    const parsedCa =
      raw.chamferAngleRaw !== undefined
        ? Number.parseFloat(raw.chamferAngleRaw)
        : 45.0;
    chamfer_angle_deg = Number.isFinite(parsedCa)
      ? Math.round(Math.max(15.0, Math.min(75.0, parsedCa)) * 100) / 100
      : 45.0;
  }

  let helix_angle_deg: number | null = null;
  if (raw.helixAngleRaw !== undefined && raw.helixAngleRaw.trim() !== "") {
    const parsedHelix = Number.parseFloat(raw.helixAngleRaw);
    if (Number.isFinite(parsedHelix)) {
      helix_angle_deg = Math.max(-80.0, Math.min(80.0, parsedHelix));
    }
  }

  const reliefWheelTrimmed = (raw.reliefWheelRecipeIdRaw ?? "").trim();

  return {
    ...base,
    cycle_mode,
    end_geometry_mode,
    target_radial_rake_deg,
    core_diameter_start_mm,
    core_diameter_end_mm,
    core_taper_deg,
    corner_radius_mm,
    ...(chamfer_width_mm !== undefined ? { chamfer_width_mm } : {}),
    ...(chamfer_angle_deg !== undefined ? { chamfer_angle_deg } : {}),
    relief_wheel_recipe_id:
      cycle_mode === "complete_tool_multiwheel" && reliefWheelTrimmed.length > 0
        ? reliefWheelTrimmed
        : null,
    allow_4axis_manual_swivel_setup: raw.allow4AxisManualSwivel ?? true,
    ...(helix_angle_deg !== null ? { helix_angle_deg } : {}),
  };
}

export interface SliceModeKpiDeltaView {
  primaryErrorDeg: number | null;
  primaryPass: boolean;
  showPrimary: boolean;
  secondaryErrorDeg: number | null;
  secondaryPass: boolean;
  showSecondary: boolean;
  landErrorMm: number | null;
  landPass: boolean;
  showLand: boolean;
}

export function resolveSliceModeKpiDeltas(
  sliceMode: MetrologySliceMode,
  targets: CertificationTargetsDTO | null | undefined,
  endfaceFlute: FluteCertificationResultDTO | null | undefined,
  radialFlute: RadialFluteSliceResultDTO | null | undefined,
  ballFlute: BallNoseFluteCertificationResultDTO | null | undefined,
): SliceModeKpiDeltaView {
  if (sliceMode === "ball_meridional") {
    const hasSecTarget =
      (targets?.target_ball_secondary_clearance_deg ??
        targets?.target_secondary_clearance_deg ??
        null) !== null;
    return {
      primaryErrorDeg: ballFlute?.ball_primary_error_deg ?? null,
      primaryPass: ballFlute?.ball_primary_pass ?? false,
      showPrimary: Boolean(ballFlute),
      secondaryErrorDeg: ballFlute?.ball_secondary_error_deg ?? null,
      secondaryPass: ballFlute?.ball_secondary_pass ?? false,
      showSecondary: Boolean(ballFlute) && hasSecTarget,
      landErrorMm: ballFlute?.ball_land_error_mm ?? null,
      landPass: ballFlute?.ball_land_pass ?? false,
      showLand: Boolean(ballFlute),
    };
  }

  if (sliceMode === "flute_gullet") {
    return {
      primaryErrorDeg: radialFlute?.radial_rake_error_deg ?? null,
      primaryPass: radialFlute?.radial_rake_pass ?? false,
      showPrimary: Boolean(radialFlute),
      secondaryErrorDeg: radialFlute?.od_secondary_error_deg ?? null,
      secondaryPass: radialFlute?.od_secondary_pass ?? true,
      showSecondary:
        Boolean(radialFlute) &&
        radialFlute?.od_secondary_error_deg !== null &&
        radialFlute?.od_secondary_error_deg !== undefined,
      landErrorMm:
        radialFlute?.core_error_mm ??
        radialFlute?.core_diameter_error_mm ??
        null,
      landPass:
        radialFlute?.core_pass ?? radialFlute?.core_diameter_pass ?? false,
      showLand: Boolean(radialFlute),
    };
  }

  if (sliceMode === "radial_od") {
    const hasSecTarget =
      (targets?.target_od_secondary_clearance_deg ??
        targets?.target_secondary_clearance_deg ??
        null) !== null;
    return {
      primaryErrorDeg: radialFlute?.od_primary_error_deg ?? null,
      primaryPass: radialFlute?.od_primary_pass ?? false,
      showPrimary: Boolean(radialFlute),
      secondaryErrorDeg: radialFlute?.od_secondary_error_deg ?? null,
      secondaryPass: radialFlute?.od_secondary_pass ?? false,
      showSecondary: Boolean(radialFlute) && hasSecTarget,
      landErrorMm: radialFlute?.od_land_error_mm ?? null,
      landPass: radialFlute?.od_land_pass ?? false,
      showLand: Boolean(radialFlute),
    };
  }

  const hasSecTarget = (targets?.target_secondary_clearance_deg ?? null) !== null;
  return {
    primaryErrorDeg: endfaceFlute?.primary_error_deg ?? null,
    primaryPass: endfaceFlute?.primary_pass ?? false,
    showPrimary: Boolean(endfaceFlute),
    secondaryErrorDeg: endfaceFlute?.secondary_error_deg ?? null,
    secondaryPass: endfaceFlute?.secondary_pass ?? false,
    showSecondary: Boolean(endfaceFlute) && hasSecTarget,
    landErrorMm: endfaceFlute?.land_error_mm ?? null,
    landPass: endfaceFlute?.land_pass ?? false,
    showLand: Boolean(endfaceFlute),
  };
}

export function isMrAe20DualWheelMachine(
  machineId?: string | null,
): boolean {
  if (!machineId) return false;
  return (
    machineId === "mr_ae20_dualwheel_grinder" ||
    machineId.startsWith("mr_ae20_dualwheel")
  );
}

export function isMrAe20DualWheelSynthesisMode(
  mode: string,
): mode is MrAe20DualWheelCycleMode {
  return mode === "mr_ae20_dualwheel_m16";
}

export function isMrAe20RegrindSubMode(
  mode: string,
): mode is MrAe20RegrindSubMode {
  return (
    mode === "endface_only" ||
    mode === "helical_od_only" ||
    mode === "complete_single_setup_regrind"
  );
}

export interface RawMrAe20DualWheelInputs extends RawEndfaceSynthesisInputs {
  regrindSubModeRaw?: string;
  verifyAllFlutesIntegrity?: boolean;
  includeCornerChamfer?: boolean;
  chamferWidthRaw?: string;
  chamferAngleRaw?: string;
  stickoutOffsetRaw?: string;
  actualC0Raw?: string;
  wheel1WearRaw?: string;
  wheel2WearRaw?: string;
  wheel2WidthRaw?: string;
  helixAngleRaw?: string;
}

export function normalizeMrAe20DualWheelInputs(
  raw: RawMrAe20DualWheelInputs,
): MrAe20DualWheelParamsDTO {
  const base = normalizeEndfaceSynthesisInputs({
    ...raw,
    safeRetractRaw: raw.safeRetractRaw ?? "8.0",
    roughStockRaw: raw.roughStockRaw ?? "0.08",
  });

  const cycle_mode: MrAe20RegrindSubMode = isMrAe20RegrindSubMode(
    raw.regrindSubModeRaw ?? "",
  )
    ? (raw.regrindSubModeRaw as MrAe20RegrindSubMode)
    : "endface_only";

  const verify_all_flutes_integrity = Boolean(raw.verifyAllFlutesIntegrity);
  const include_corner_chamfer =
    cycle_mode === "complete_single_setup_regrind" &&
    Boolean(raw.includeCornerChamfer);

  let chamfer_width_mm: number | undefined = undefined;
  let chamfer_angle_deg: number | undefined = undefined;
  if (include_corner_chamfer) {
    const parsedCw =
      raw.chamferWidthRaw !== undefined
        ? Number.parseFloat(raw.chamferWidthRaw)
        : 0.35;
    chamfer_width_mm = Number.isFinite(parsedCw)
      ? Math.round(Math.max(0.1, Math.min(3.5, parsedCw)) * 1000) / 1000
      : 0.35;
    const parsedCa =
      raw.chamferAngleRaw !== undefined
        ? Number.parseFloat(raw.chamferAngleRaw)
        : 45.0;
    chamfer_angle_deg = Number.isFinite(parsedCa)
      ? Math.round(Math.max(15.0, Math.min(75.0, parsedCa)) * 100) / 100
      : 45.0;
  }

  const parsedStick =
    raw.stickoutOffsetRaw !== undefined
      ? Number.parseFloat(raw.stickoutOffsetRaw)
      : 0.0;
  const stickout_offset_mm = Number.isFinite(parsedStick)
    ? Math.round(Math.max(-1.5, Math.min(1.5, parsedStick)) * 1000) / 1000
    : 0.0;

  const parsedC0 =
    raw.actualC0Raw !== undefined ? Number.parseFloat(raw.actualC0Raw) : 0.0;
  const actual_c0_deg = Number.isFinite(parsedC0)
    ? Math.round(Math.max(-720.0, Math.min(720.0, parsedC0)) * 1000) / 1000
    : 0.0;

  const parsedW1 =
    raw.wheel1WearRaw !== undefined
      ? Number.parseFloat(raw.wheel1WearRaw)
      : 0.0;
  const wheel1_wear_mm = Number.isFinite(parsedW1)
    ? Math.round(Math.max(0.0, Math.min(12.0, parsedW1)) * 1000) / 1000
    : 0.0;

  const parsedW2 =
    raw.wheel2WearRaw !== undefined
      ? Number.parseFloat(raw.wheel2WearRaw)
      : 0.0;
  const wheel2_wear_mm = Number.isFinite(parsedW2)
    ? Math.round(Math.max(0.0, Math.min(12.0, parsedW2)) * 1000) / 1000
    : 0.0;

  const parsedW2Width =
    raw.wheel2WidthRaw !== undefined
      ? Number.parseFloat(raw.wheel2WidthRaw)
      : 10.0;
  const wheel2_width_mm = Number.isFinite(parsedW2Width)
    ? Math.round(Math.max(3.5, Math.min(25.0, parsedW2Width)) * 100) / 100
    : 10.0;

  let helix_angle_deg: number | null = null;
  if (raw.helixAngleRaw !== undefined && raw.helixAngleRaw.trim() !== "") {
    const parsedHelix = Number.parseFloat(raw.helixAngleRaw);
    if (Number.isFinite(parsedHelix)) {
      helix_angle_deg = Math.max(-80.0, Math.min(80.0, parsedHelix));
    }
  }

  return {
    ...base,
    cycle_mode,
    verify_all_flutes_integrity,
    include_corner_chamfer,
    ...(chamfer_width_mm !== undefined ? { chamfer_width_mm } : {}),
    ...(chamfer_angle_deg !== undefined ? { chamfer_angle_deg } : {}),
    stickout_offset_mm,
    actual_c0_deg,
    wheel1_wear_mm,
    wheel2_wear_mm,
    wheel2_width_mm,
    ...(helix_angle_deg !== null ? { helix_angle_deg } : {}),
  };
}

export interface FormattedMrAe20ProbingView {
  latchedX0Label: string;
  recoveredFlutesLabel: string;
  accuracyBadge: string;
  integrityLabel?: string;
}

export function formatMrAe20ProbingSummary(
  probing: MrAe20ProbingSummaryDTO,
): FormattedMrAe20ProbingView {
  const latchedX0Label = `Latched X0: ${probing.latched_x0_mm.toFixed(3)} mm (L=${probing.measured_stickout_mm.toFixed(3)} mm · Δ=${probing.stickout_error_um.toFixed(2)} µm)`;
  const cList = (probing.recovered_commanded_c_deg ?? [])
    .map((v) => `${v.toFixed(2)}°`)
    .join(", ");
  const recoveredFlutesLabel = `Recovered C1..CZ: ${cList || "—"} (C0=${probing.c0_datum_deg.toFixed(2)}° · Δ=${probing.c0_error_deg.toFixed(3)}°)`;
  const accuracyBadge = probing.safe_z_lift_verified
    ? "IN20 + IN21 · +Z Lift Verified ✓"
    : "IN20 + IN21 · Z-Lift Check FAILED ✕";
  const integrityLabel = probing.all_flutes_integrity_verified
    ? `${probing.detected_flute_count ?? probing.recovered_commanded_c_deg.length}F Integrity Verified · TIR=${(probing.radial_runout_est_mm ?? 0).toFixed(3)} mm · ΔPitch=${(probing.max_flute_pitch_residual_deg ?? 0).toFixed(3)}°`
    : undefined;
  return {
    latchedX0Label,
    recoveredFlutesLabel,
    accuracyBadge,
    ...(integrityLabel ? { integrityLabel } : {}),
  };
}

export interface FormattedMrAe20DualWheelView {
  gashLabel: string;
  secondaryPrimaryZLabel: string;
  wheelRadiiLabel: string;
  odChamferLabel?: string;
}

export function formatMrAe20DualWheelMetrics(
  dw: MrAe20DualWheelSummaryDTO,
): FormattedMrAe20DualWheelView {
  const gashLabel = `Gash Vol: ${dw.gash_removed_volume_mm3.toFixed(2)} mm³ · ${
    dw.used_y_step_traverse ? "Coordinated Y-Step" : "Pure +X Plunge"
  } (y_in=${dw.min_y_inner_edge_mm.toFixed(2)} mm)`;
  const secondaryPrimaryZLabel = `Z_sec (Low-Z): ${dw.z_axis_secondary_mm.toFixed(2)} mm → Z_prim (Mid-Z): ${dw.z_axis_primary_mm.toFixed(2)} mm`;
  const wheelRadiiLabel = `R_eff1: ${dw.wheel1_effective_radius_mm.toFixed(2)} mm · R_eff2: ${dw.wheel2_effective_radius_mm.toFixed(2)} mm (W2=${dw.wheel2_width_mm.toFixed(1)} mm)`;
  const odVol = dw.od_removed_volume_mm3 ?? 0;
  const chVol = dw.chamfer_removed_volume_mm3 ?? 0;
  const spClr = dw.wheel1_spacer_clearance_mm;
  const odChamferLabel =
    odVol > 0 || chVol > 0
      ? `OD Vol: ${odVol.toFixed(2)} mm³${
          chVol > 0 ? ` · Chamfer: ${chVol.toFixed(2)} mm³` : ""
        }${typeof spClr === "number" ? ` · Spacer Clr: ${spClr.toFixed(2)} mm` : ""}`
      : undefined;
  return {
    gashLabel,
    secondaryPrimaryZLabel,
    wheelRadiiLabel,
    ...(odChamferLabel ? { odChamferLabel } : {}),
  };
}

export interface RecommendedFluteTargets {
  targetLandWidthMm: number;
  targetSecondaryClearanceDeg: number;
}

/**
 * Compute physically feasible default primary land width & secondary clearance angle
 * when overriding flute count (2..6 flutes) in Studio, matching `operatorHmiHelpers.ts`.
 */
export function computeRecommendedTargetsForFluteCount(
  diameterMm: number,
  fluteCount: number,
): RecommendedFluteTargets {
  const diam = Math.max(
    2,
    Math.min(32, Number.isFinite(diameterMm) && diameterMm > 0 ? diameterMm : 10),
  );
  const count = Math.max(
    1,
    Math.trunc(Number.isFinite(fluteCount) && fluteCount > 0 ? fluteCount : 4),
  );
  const landRatio = count >= 5 ? 0.082 : 0.095;
  const landCap = count >= 5 ? 0.95 : 1.15;
  const targetLandWidthMm =
    Math.round(Math.max(0.42, Math.min(landCap, landRatio * diam)) * 10000) /
    10000;
  const targetSecondaryClearanceDeg = diam >= 16.0 && count >= 4 ? 18.0 : 20.0;
  return {
    targetLandWidthMm,
    targetSecondaryClearanceDeg,
  };
}
