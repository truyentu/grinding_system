import assert from "node:assert/strict";
import test from "node:test";

import {
  BALL_NOSE_CYCLE_MODES,
  CAM_SYNTHESIS_ARTIFACT_KINDS,
  HELICAL_CYCLE_MODES,
  METROLOGY_SLICE_MODES,
  SMC600_PACKAGE_ARTIFACT_KINDS,
  SMC600_PVT_ARTIFACT_KINDS,
} from "../src/types/sim.ts";
import {
  ballFluteResultToMetrologyReport,
  isBallNoseSynthesisMode,
  normalizeBallNoseSynthesisInputs,
  resolveSliceModeKpiDeltas,
} from "../src/utils/certificationHelpers.ts";
import { parseEmbedQueryParams } from "../src/utils/embedBridge.ts";

test("M14 exposes BALL_NOSE_CYCLE_MODES while keeping frozen M11/M12/M13 constant arrays 100% intact", () => {
  assert.deepEqual(BALL_NOSE_CYCLE_MODES, [
    "ball_nose",
    "corner_radius",
    "corner_chamfer",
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
  assert.deepEqual(HELICAL_CYCLE_MODES, [
    "helical_od_gash",
    "complete_regrind",
  ]);
  assert.deepEqual(METROLOGY_SLICE_MODES, ["endface", "radial_od"]);

  assert.equal(isBallNoseSynthesisMode("ball_nose"), true);
  assert.equal(isBallNoseSynthesisMode("corner_radius"), true);
  assert.equal(isBallNoseSynthesisMode("corner_chamfer"), true);
  assert.equal(isBallNoseSynthesisMode("helical_od_gash"), false);
  assert.equal(isBallNoseSynthesisMode("endface_m11"), false);
});

test("ballFluteResultToMetrologyReport maps M14 ball/toroidal normal-plane & meridional metrics cleanly", () => {
  const ballFlute = {
    flute_index: 1,
    nose_kind: "ball_nose" as const,
    meridian_angle_deg: 45.0,
    commanded_c_at_blend_deg: 424.5,
    slice_azimuth_deg: 295.5,
    nominal_nose_radius_mm: 5.0,
    measured_nose_radius_mm: 4.996,
    nose_radius_error_mm: -0.004,
    nose_radius_pass: true,
    nose_profile_max_dev_mm: 0.014,
    nose_profile_pass: true,
    measured_ball_primary_deg: 9.02,
    ball_primary_error_deg: 0.02,
    ball_primary_pass: true,
    measured_ball_secondary_deg: 19.95,
    ball_secondary_error_deg: -0.05,
    ball_secondary_pass: true,
    measured_ball_land_width_mm: 0.81,
    ball_land_error_mm: 0.01,
    ball_land_pass: true,
    center_gouge_detected: false,
    center_gouge_reasons: [],
    blend_gouge_detected: false,
    blend_gouge_reasons: [],
    undercut_detected: false,
    undercut_reasons: [],
    cutting_edge_3d: [
      [5.0, 0.0, 35.0] as [number, number, number],
      [3.535, 0.25, 38.535] as [number, number, number],
    ],
    meridional_profile_2d: [
      [5.0, 35.0] as [number, number],
      [3.544, 38.535] as [number, number],
    ],
    facets: [
      {
        kind: "primary",
        angle_deg: 9.02,
        width_mm: 0.81,
        p_start: [0, 4.996] as [number, number],
        p_end: [0.81, 4.867] as [number, number],
      },
    ],
    profile_2d: [
      [0, 4.996] as [number, number],
      [0.81, 4.867] as [number, number],
    ],
    slice_plane: {
      origin: [0, 0, 35.0] as [number, number, number],
      normal: [0.7071, 0, -0.7071] as [number, number, number],
      u_axis: [0, 1, 0] as [number, number, number],
      v_axis: [0.7071, 0, 0.7071] as [number, number, number],
    },
    flute_pass: true,
  };
  const subtractive = {
    initial_volume_mm3: 3141.59,
    removed_volume_mm3: 520.4,
    remaining_volume_mm3: 2621.19,
    is_watertight_stl: true,
  };

  const rep = ballFluteResultToMetrologyReport(ballFlute, subtractive);
  assert.equal(rep.slice_mode, "ball_meridional");
  assert.equal(rep.nose_kind, "ball_nose");
  assert.equal(rep.measured_nose_radius_mm, 4.996);
  assert.equal(rep.nose_profile_max_dev_mm, 0.014);
  assert.equal(rep.primary_clearance_deg, 9.02);
  assert.equal(rep.secondary_clearance_deg, 19.95);
  assert.equal(rep.land_width_mm, 0.81);
  assert.equal(rep.center_gouge_detected, false);
  assert.equal(rep.blend_gouge_detected, false);
  assert.equal(rep.undercut_detected, false);
  assert.equal(rep.cutting_edge_3d?.length, 2);

  const gougedRep = ballFluteResultToMetrologyReport(
    {
      ...ballFlute,
      center_gouge_detected: true,
      center_gouge_reasons: ["chisel_center_apex_gouged"],
      blend_gouge_detected: true,
      blend_gouge_reasons: ["blend_step_discontinuity"],
      undercut_detected: true,
      undercut_reasons: ["chisel_center_apex_gouged"],
      flute_pass: false,
    },
    subtractive,
  );
  assert.equal(gougedRep.center_gouge_detected, true);
  assert.equal(gougedRep.blend_gouge_detected, true);
  assert.equal(gougedRep.undercut_detected, true);
  assert.deepEqual(gougedRep.undercut_reasons, [
    "chisel_center_apex_gouged",
    "blend_step_discontinuity",
  ]);
});

test("normalizeBallNoseSynthesisInputs clamps R_corner in [0.5, 4.0] mm and validates cycle_mode", () => {
  const toroid = normalizeBallNoseSynthesisInputs({
    cycleModeRaw: "corner_radius",
    cornerRadiusRaw: "2.25",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "250",
    helixAngleRaw: "30",
    includeBallGash: true,
  });
  assert.equal(toroid.cycle_mode, "corner_radius");
  assert.equal(toroid.corner_radius_mm, 2.25);
  assert.equal(toroid.helix_angle_deg, 30);
  assert.equal(toroid.include_ball_gash, true);

  const toroidClampedLow = normalizeBallNoseSynthesisInputs({
    cycleModeRaw: "corner_radius",
    cornerRadiusRaw: "0.10",
    roughPassesRaw: "0",
    finishPassesRaw: "1",
    cutFeedRaw: "240",
  });
  assert.equal(toroidClampedLow.corner_radius_mm, 0.5);

  const toroidClampedHigh = normalizeBallNoseSynthesisInputs({
    cycleModeRaw: "corner_radius",
    cornerRadiusRaw: "9.5",
    roughPassesRaw: "0",
    finishPassesRaw: "1",
    cutFeedRaw: "240",
  });
  assert.equal(toroidClampedHigh.corner_radius_mm, 4.0);

  const ballFallback = normalizeBallNoseSynthesisInputs({
    cycleModeRaw: "invalid_mode",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "240",
  });
  assert.equal(ballFallback.cycle_mode, "ball_nose");
  assert.equal(ballFallback.corner_radius_mm, null);
  assert.equal("chamfer_width_mm" in ballFallback, false);

  const chamfer = normalizeBallNoseSynthesisInputs({
    cycleModeRaw: "corner_chamfer",
    chamferWidthRaw: "1.15",
    chamferAngleRaw: "30",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "220",
    helixAngleRaw: "35",
  });
  assert.equal(chamfer.cycle_mode, "corner_chamfer");
  assert.equal(chamfer.corner_radius_mm, null);
  assert.equal(chamfer.chamfer_width_mm, 1.15);
  assert.equal(chamfer.chamfer_angle_deg, 30);

  const chamferClamped = normalizeBallNoseSynthesisInputs({
    cycleModeRaw: "corner_chamfer",
    chamferWidthRaw: "9.9",
    chamferAngleRaw: "5",
    roughPassesRaw: "0",
    finishPassesRaw: "1",
    cutFeedRaw: "240",
  });
  assert.equal(chamferClamped.chamfer_width_mm, 3.5);
  assert.equal(chamferClamped.chamfer_angle_deg, 15);
});

test("resolveSliceModeKpiDeltas binds KPI deltas to ballFlute in ball_meridional mode without leaking endface deltas", () => {
  const targets = {
    target_primary_clearance_deg: 8.5,
    primary_tol_deg: 0.5,
    target_secondary_clearance_deg: 19.5,
    secondary_tol_deg: 0.8,
    target_land_width_mm: 0.85,
    land_tol_mm: 0.15,
    min_land_width_mm: 0.3,
    max_apex_drop_mm: 0.25,
    target_ball_secondary_clearance_deg: 19.5,
  };
  const endfaceFlute = {
    flute_index: 1,
    commanded_c_deg: 0,
    slice_azimuth_deg: 0,
    measured_primary_deg: 8.1,
    primary_error_deg: -0.4,
    primary_pass: true,
    measured_secondary_deg: 18.9,
    secondary_error_deg: -0.6,
    secondary_pass: true,
    measured_land_width_mm: 0.79,
    land_error_mm: -0.06,
    land_pass: true,
    undercut_detected: false,
    undercut_reasons: [],
    facets: [],
    profile_2d: [],
    slice_plane: { origin: [0, 0, 0] as [number, number, number], normal: [1, 0, 0] as [number, number, number], u_axis: [0, 1, 0] as [number, number, number], v_axis: [0, 0, 1] as [number, number, number] },
    flute_pass: true,
  };
  const ballFlute = {
    flute_index: 1,
    nose_kind: "corner_radius" as const,
    meridian_angle_deg: 45,
    commanded_c_at_blend_deg: 0,
    slice_azimuth_deg: 0,
    nominal_nose_radius_mm: 2.0,
    measured_nose_radius_mm: 2.002,
    nose_radius_error_mm: 0.002,
    nose_radius_pass: true,
    nose_profile_max_dev_mm: 0.011,
    nose_profile_pass: true,
    measured_ball_primary_deg: 8.53,
    ball_primary_error_deg: 0.03,
    ball_primary_pass: true,
    measured_ball_secondary_deg: 19.62,
    ball_secondary_error_deg: 0.12,
    ball_secondary_pass: true,
    measured_ball_land_width_mm: 0.87,
    ball_land_error_mm: 0.02,
    ball_land_pass: true,
    center_gouge_detected: false,
    center_gouge_reasons: [],
    blend_gouge_detected: false,
    blend_gouge_reasons: [],
    undercut_detected: false,
    undercut_reasons: [],
    cutting_edge_3d: [],
    meridional_profile_2d: [],
    facets: [],
    profile_2d: [],
    slice_plane: { origin: [0, 0, 0] as [number, number, number], normal: [1, 0, 0] as [number, number, number], u_axis: [0, 1, 0] as [number, number, number], v_axis: [0, 0, 1] as [number, number, number] },
    flute_pass: true,
  };

  const ballView = resolveSliceModeKpiDeltas(
    "ball_meridional",
    targets,
    endfaceFlute,
    null,
    ballFlute,
  );
  assert.equal(ballView.showPrimary, true);
  assert.equal(ballView.primaryErrorDeg, 0.03);
  assert.equal(ballView.secondaryErrorDeg, 0.12);
  assert.equal(ballView.landErrorMm, 0.02);

  const efView = resolveSliceModeKpiDeltas(
    "endface",
    targets,
    endfaceFlute,
    null,
    ballFlute,
  );
  assert.equal(efView.primaryErrorDeg, -0.4);
  assert.equal(efView.secondaryErrorDeg, -0.6);
  assert.equal(efView.landErrorMm, -0.06);
});

test("?embed=true chrome-less mode remains 100% invariant with M14 5-axis Ball/Corner UX", () => {
  const embed = parseEmbedQueryParams(
    "?embed=true&machine=custom_5axis_xyzbc_grinder&camera=ISO_FRONT_RIGHT&hud=minimal",
  );
  assert.equal(embed.embed, true);
  assert.equal(embed.machine, "custom_5axis_xyzbc_grinder");
  assert.equal(embed.camera, "ISO_FRONT_RIGHT");
  assert.equal(embed.hud, "minimal");
});
