import assert from "node:assert/strict";
import test from "node:test";

import {
  BALL_NOSE_CYCLE_MODES,
  CAM_SYNTHESIS_ARTIFACT_KINDS,
  FLUTING_END_GEOMETRY_MODES,
  FLUTING_FROM_SOLID_CYCLE_MODES,
  HELICAL_CYCLE_MODES,
  METROLOGY_SLICE_MODES,
  SMC600_PACKAGE_ARTIFACT_KINDS,
  SMC600_PVT_ARTIFACT_KINDS,
} from "../src/types/sim.ts";
import {
  fluteGulletResultToMetrologyReport,
  formatSmc600PvtBadge,
  isFlutingFromSolidSynthesisMode,
  isSmc600PvtReadyForExport,
  normalizeFlutingFromSolidInputs,
  resolveSliceModeKpiDeltas,
} from "../src/utils/certificationHelpers.ts";
import { parseEmbedQueryParams } from "../src/utils/embedBridge.ts";

test("M15 exposes FLUTING_FROM_SOLID_CYCLE_MODES while keeping frozen M11..M14 constant arrays 100% intact", () => {
  assert.deepEqual(FLUTING_FROM_SOLID_CYCLE_MODES, [
    "fluting_from_solid",
    "complete_tool_multiwheel",
  ]);
  assert.deepEqual(FLUTING_END_GEOMETRY_MODES, [
    "flat_end",
    "corner_radius",
    "ball_nose",
    "corner_chamfer",
  ]);
  assert.deepEqual(BALL_NOSE_CYCLE_MODES, [
    "ball_nose",
    "corner_radius",
    "corner_chamfer",
  ]);
  assert.deepEqual(HELICAL_CYCLE_MODES, [
    "helical_od_gash",
    "complete_regrind",
  ]);
  assert.deepEqual(CAM_SYNTHESIS_ARTIFACT_KINDS, [
    "nc",
    "smc606",
    "json",
    "markdown",
    "stl",
  ]);
  assert.deepEqual(SMC600_PACKAGE_ARTIFACT_KINDS, [
    "bas",
    "hmi_recipe",
    "bench_sil_json",
    "bench_sil_md",
  ]);
  assert.deepEqual(SMC600_PVT_ARTIFACT_KINDS, ["pvt", "bas"]);
  assert.deepEqual(METROLOGY_SLICE_MODES, ["endface", "radial_od"]);

  assert.equal(isFlutingFromSolidSynthesisMode("fluting_from_solid"), true);
  assert.equal(
    isFlutingFromSolidSynthesisMode("complete_tool_multiwheel"),
    true,
  );
  assert.equal(isFlutingFromSolidSynthesisMode("helical_od_gash"), false);
  assert.equal(isFlutingFromSolidSynthesisMode("ball_nose"), false);
  assert.equal(isFlutingFromSolidSynthesisMode("endface_m11"), false);
});

test("normalizeFlutingFromSolidInputs clamps radial rake [-5, +18] deg, core taper, and multi-wheel options", () => {
  const mw = normalizeFlutingFromSolidInputs({
    cycleModeRaw: "complete_tool_multiwheel",
    endGeometryModeRaw: "corner_radius",
    targetRadialRakeRaw: "12.5",
    coreTaperDegRaw: "0.85",
    coreDiameterStartRaw: "5.8",
    coreDiameterEndRaw: "6.4",
    cornerRadiusRaw: "1.5",
    reliefWheelRecipeIdRaw: "11V9_Cup_Diamond_100x8_D220",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "220",
    helixAngleRaw: "35",
  });
  assert.equal(mw.cycle_mode, "complete_tool_multiwheel");
  assert.equal(mw.end_geometry_mode, "corner_radius");
  assert.equal(mw.target_radial_rake_deg, 12.5);
  assert.equal(mw.core_taper_deg, 0.85);
  assert.equal(mw.core_diameter_start_mm, 5.8);
  assert.equal(mw.core_diameter_end_mm, 6.4);
  assert.equal(mw.corner_radius_mm, 1.5);
  assert.equal(mw.chamfer_width_mm, undefined);
  assert.equal(mw.relief_wheel_recipe_id, "11V9_Cup_Diamond_100x8_D220");
  assert.equal(mw.helix_angle_deg, 35);

  const mwChamfer = normalizeFlutingFromSolidInputs({
    cycleModeRaw: "complete_tool_multiwheel",
    endGeometryModeRaw: "corner_chamfer",
    targetRadialRakeRaw: "18.0",
    coreTaperDegRaw: "0.5",
    chamferWidthRaw: "0.55",
    chamferAngleRaw: "45",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "220",
  });
  assert.equal(mwChamfer.end_geometry_mode, "corner_chamfer");
  assert.equal(mwChamfer.target_radial_rake_deg, 18.0);
  assert.equal(mwChamfer.corner_radius_mm, null);
  assert.equal(mwChamfer.chamfer_width_mm, 0.55);
  assert.equal(mwChamfer.chamfer_angle_deg, 45);

  const clampedLow = normalizeFlutingFromSolidInputs({
    cycleModeRaw: "fluting_from_solid",
    targetRadialRakeRaw: "-12.0",
    coreTaperDegRaw: "-9.0",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "200",
  });
  assert.equal(clampedLow.cycle_mode, "fluting_from_solid");
  assert.equal(clampedLow.target_radial_rake_deg, -5.0);
  assert.equal(clampedLow.core_taper_deg, -3.0);
  assert.equal(clampedLow.core_diameter_start_mm, null);
  assert.equal(clampedLow.core_diameter_end_mm, null);

  const clampedHigh = normalizeFlutingFromSolidInputs({
    cycleModeRaw: "invalid_mode",
    targetRadialRakeRaw: "28.0",
    coreTaperDegRaw: "9.5",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "240",
  });
  assert.equal(clampedHigh.cycle_mode, "fluting_from_solid");
  assert.equal(clampedHigh.end_geometry_mode, "flat_end");
  assert.equal(clampedHigh.target_radial_rake_deg, 18.0);
  assert.equal(clampedHigh.core_taper_deg, 5.0);
});

test("fluteGulletResultToMetrologyReport maps radial rake, core Ø / web %, gullet area & defect flags cleanly", () => {
  const radialSlice = {
    z_slice_mm: 42.5,
    slice_pass: true,
    expected_core_diameter_mm: 6.2,
    measured_outer_diameter_mm: 9.998,
    measured_core_diameter_mm: 6.185,
    web_thickness_ratio: 0.6185,
    total_chip_space_area_mm2: 24.6,
    flute_results: [],
  };
  const flute = {
    flute_index: 2,
    z_slice_mm: 42.5,
    slice_azimuth_deg: 85.0,
    measured_outer_diameter_mm: 9.998,
    measured_core_diameter_mm: 6.185,
    expected_core_diameter_mm: 6.2,
    core_error_mm: -0.015,
    core_pass: true,
    measured_radial_rake_deg: 11.88,
    radial_rake_error_deg: -0.12,
    radial_rake_pass: true,
    web_thickness_ratio: 0.6185,
    web_ratio_pass: true,
    gullet_area_mm2: 5.82,
    gullet_area_pass: true,
    open_core_defect: false,
    rake_hook_overcut: false,
    measured_od_primary_deg: 8.05,
    od_primary_error_deg: 0.05,
    od_primary_pass: true,
    measured_od_secondary_deg: 19.9,
    od_secondary_error_deg: -0.1,
    od_secondary_pass: true,
    measured_od_land_width_mm: 0.89,
    od_land_error_mm: -0.01,
    od_land_pass: true,
    undercut_detected: false,
    undercut_reasons: [],
    overcut_detected: false,
    overcut_reasons: [],
    facets: [],
    profile_2d: [
      [0, 5.0] as [number, number],
      [-1.2, 3.1] as [number, number],
    ],
    rake_profile_2d: [
      [0, 5.0] as [number, number],
      [-0.25, 3.8] as [number, number],
    ],
    slice_plane: {
      origin: [0, 0, 42.5] as [number, number, number],
      normal: [0, 0, -1] as [number, number, number],
      u_axis: [0, 1, 0] as [number, number, number],
      v_axis: [1, 0, 0] as [number, number, number],
    },
    flute_pass: true,
  };
  const subtractive = {
    initial_volume_mm3: 3500.0,
    removed_volume_mm3: 890.5,
    remaining_volume_mm3: 2609.5,
    is_watertight_stl: true,
  };

  const rep = fluteGulletResultToMetrologyReport(
    radialSlice,
    flute,
    subtractive,
  );
  assert.equal(rep.slice_mode, "flute_gullet");
  assert.equal(rep.measured_radial_rake_deg, 11.88);
  assert.equal(rep.core_diameter_mm, 6.185);
  assert.equal(rep.web_thickness_ratio, 0.6185);
  assert.equal(rep.gullet_area_mm2, 5.82);
  assert.equal(rep.total_chip_space_area_mm2, 24.6);
  assert.equal(rep.open_core_defect, false);
  assert.equal(rep.rake_hook_overcut, false);
  assert.equal(rep.undercut_detected, false);

  const defectRep = fluteGulletResultToMetrologyReport(
    radialSlice,
    {
      ...flute,
      open_core_defect: true,
      rake_hook_overcut: true,
      adjacent_flank_gouged: true,
      overcut_detected: true,
      overcut_reasons: ["open_core_web_too_thin", "excessive_rake_hook_angle"],
      flute_pass: false,
    },
    subtractive,
  );
  assert.equal(defectRep.open_core_defect, true);
  assert.equal(defectRep.rake_hook_overcut, true);
  assert.equal(defectRep.adjacent_flank_gouged, true);
  assert.equal(defectRep.undercut_detected, true);
  assert.deepEqual(defectRep.undercut_reasons, [
    "open_core_web_too_thin",
    "excessive_rake_hook_angle",
  ]);
});

test("resolveSliceModeKpiDeltas, multi-wheel PVT badge, and ?embed=true contract stay sound", () => {
  const deltas = resolveSliceModeKpiDeltas(
    "flute_gullet",
    {
      target_primary_clearance_deg: 8.0,
      primary_tol_deg: 0.5,
      target_secondary_clearance_deg: 20.0,
      secondary_tol_deg: 0.8,
      target_land_width_mm: 0.9,
      land_tol_mm: 0.15,
      min_land_width_mm: 0.3,
      max_apex_drop_mm: 0.25,
      target_radial_rake_deg: 12.0,
    },
    null,
    {
      flute_index: 1,
      z_slice_mm: 40.0,
      slice_azimuth_deg: 0.0,
      measured_outer_diameter_mm: 10.0,
      measured_core_diameter_mm: 6.15,
      core_error_mm: -0.05,
      core_pass: true,
      measured_radial_rake_deg: 11.85,
      radial_rake_error_deg: -0.15,
      radial_rake_pass: true,
      measured_od_primary_deg: null,
      od_primary_error_deg: null,
      od_primary_pass: true,
      measured_od_secondary_deg: null,
      od_secondary_error_deg: null,
      od_secondary_pass: true,
      measured_od_land_width_mm: 0.0,
      od_land_error_mm: null,
      od_land_pass: true,
      undercut_detected: false,
      undercut_reasons: [],
      overcut_detected: false,
      overcut_reasons: [],
      facets: [],
      profile_2d: [],
      slice_plane: {
        origin: [0, 0, 40],
        normal: [0, 0, -1],
        u_axis: [0, 1, 0],
        v_axis: [1, 0, 0],
      },
      flute_pass: true,
    },
    null,
  );
  assert.equal(deltas.primaryErrorDeg, -0.15);
  assert.equal(deltas.primaryPass, true);
  assert.equal(deltas.landErrorMm, -0.05);
  assert.equal(deltas.landPass, true);

  const pvtMultiWheel = {
    controller_family: "SMC606-BAS" as const,
    review_only: 1 as const,
    allow_live_hardware: false as const,
    total_pvt_tables: 24,
    total_pvt_knots: 96,
    tool_change_count: 1,
    tool_change_retract_safe: true,
    static_audit_pass: true,
    sdk_export_count: 1014,
    kinematic_audit_pass: true,
    feed_metric_invariant: true,
    max_overshoot: 0.0,
    max_helical_sync_error_deg: 0.0,
    basic_sha256: "abc123",
    pvt_json_sha256: "def456",
  };
  assert.equal(
    isSmc600PvtReadyForExport("grinder", "PASS", pvtMultiWheel),
    true,
  );
  assert.equal(
    isSmc600PvtReadyForExport("grinder", "PASS", {
      ...pvtMultiWheel,
      tool_change_retract_safe: false,
    }),
    false,
  );
  assert.match(formatSmc600PvtBadge(pvtMultiWheel), /1 M6/);

  const embedCfg = parseEmbedQueryParams(
    "?embed=true&machine=custom_5axis_xyzbc_grinder&camera=ISO_FRONT_RIGHT&hud=minimal",
  );
  assert.equal(embedCfg.embed, true);
  assert.equal(embedCfg.machine, "custom_5axis_xyzbc_grinder");
  assert.equal(embedCfg.camera, "ISO_FRONT_RIGHT");
  assert.equal(embedCfg.hud, "minimal");
});
