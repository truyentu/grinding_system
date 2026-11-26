import assert from "node:assert/strict";
import test from "node:test";

import type {
  FluteCertificationResultDTO,
  GrinderToolRecipeDTO,
  SubtractiveSummaryDTO,
} from "../src/types/sim.ts";
import {
  CERTIFICATION_ARTIFACT_KINDS,
  CERTIFICATION_DATUM_MODES,
  CERTIFICATION_VERDICTS,
  PITCH_MODES,
} from "../src/types/sim.ts";
import {
  buildCertificationArtifactUrl,
  buildTargetsFromRecipe,
  circularAngleDiffDeg,
  computeCommandedFluteAngles,
  detectPitchMode,
  fluteResultToMetrologyReport,
  formatFluteAnglesCsv,
  formatSignedDelta,
  parseFluteAnglesCsv,
} from "../src/utils/certificationHelpers.ts";

test("M10 DTO enums expose datum modes, pitch modes, verdicts, and artifact kinds", () => {
  assert.deepEqual(CERTIFICATION_DATUM_MODES, [
    "auto_probe_and_touch_off",
    "touch_off_only",
    "raw_wcs",
  ]);
  assert.deepEqual(PITCH_MODES, ["equal", "unequal"]);
  assert.deepEqual(CERTIFICATION_VERDICTS, ["PASS", "FAIL"]);
  assert.deepEqual(CERTIFICATION_ARTIFACT_KINDS, ["json", "markdown", "stl"]);
});

test("parseFluteAnglesCsv & detectPitchMode handle 2/3/4 equal pitch, unequal pitch, and reject invalid/duplicate angles", () => {
  // Blank uses recipe default
  assert.deepEqual(parseFluteAnglesCsv("   "), {
    valid: true,
    angles: [],
    error: null,
  });

  // 2-flute, 3-flute, 4-flute equal pitch
  const p2 = parseFluteAnglesCsv("0, 180");
  assert.equal(p2.valid, true);
  assert.deepEqual(p2.angles, [0, 180]);
  assert.equal(detectPitchMode(p2.angles), "equal");

  const p3 = parseFluteAnglesCsv("0, 120, 240");
  assert.equal(p3.valid, true);
  assert.deepEqual(p3.angles, [0, 120, 240]);
  assert.equal(detectPitchMode(p3.angles), "equal");

  const p4Eq = parseFluteAnglesCsv("0; 90; 180; 270");
  assert.equal(p4Eq.valid, true);
  assert.equal(detectPitchMode(p4Eq.angles), "equal");

  // 4-flute unequal pitch (85/95 deg alternating)
  const p4Uneq = parseFluteAnglesCsv("0, 85, 180, 265");
  assert.equal(p4Uneq.valid, true);
  assert.deepEqual(p4Uneq.angles, [0, 85, 180, 265]);
  assert.equal(detectPitchMode(p4Uneq.angles), "unequal");
  assert.equal(formatFluteAnglesCsv(p4Uneq.angles), "0, 85, 180, 265");
  assert.deepEqual(computeCommandedFluteAngles(p4Uneq.angles, 12.5), [
    12.5,
    97.5,
    192.5,
    277.5,
  ]);

  // Duplicate modulo 360 rejected
  const dup = parseFluteAnglesCsv("15, 105, 375, 285");
  assert.equal(dup.valid, false);
  assert.match(dup.error ?? "", /modulo 360/);

  // Non-numeric token rejected
  const bad = parseFluteAnglesCsv("0, abc, 180");
  assert.equal(bad.valid, false);
  assert.match(bad.error ?? "", /abc/);

  assert.ok(Math.abs(circularAngleDiffDeg(359.5, 0.5) - 1.0) < 1e-9);
});

test("buildTargetsFromRecipe derives analytical slice_radius_mm & tolerances from nominal or measured diameter", () => {
  const recipe: GrinderToolRecipeDTO = {
    recipe_id: "10mm_4flute_standard",
    name: "10mm 4-Flute Standard",
    diameter_mm: 10.0,
    num_flutes: 4,
    flute_length_mm: 25.0,
    overall_length_mm: 75.0,
    shank_diameter_mm: 10.0,
    helix_angle_deg: 30.0,
    primary_clearance_deg: 8.0,
    secondary_clearance_deg: 20.0,
    primary_land_width_mm: 1.0,
    measured_diameter_mm: 9.96,
    c0_datum_deg: 0.0,
    flute_c_angles_deg: [0, 90, 180, 270],
    pitch_mode: "equal",
  };

  const t = buildTargetsFromRecipe(recipe);
  assert.equal(t.target_primary_clearance_deg, 8.0);
  assert.equal(t.target_secondary_clearance_deg, 20.0);
  assert.equal(t.target_land_width_mm, 1.0);
  assert.equal(t.min_land_width_mm, 0.3);
  assert.ok(Math.abs((t.slice_radius_mm ?? 0) - 0.375 * 9.96) < 1e-6);

  const singleFacet = buildTargetsFromRecipe(recipe, {
    target_secondary_clearance_deg: null,
    primary_tol_deg: 0.35,
  });
  assert.equal(singleFacet.target_secondary_clearance_deg, null);
  assert.equal(singleFacet.primary_tol_deg, 0.35);
});

test("formatSignedDelta formats positive, negative, zero, and null tolerance errors cleanly", () => {
  assert.equal(formatSignedDelta(0.126, "°", 2), "+0.13°");
  assert.equal(formatSignedDelta(-0.048, " mm", 3), "-0.048 mm");
  assert.equal(formatSignedDelta(-0.0001, "°", 2), "+0.00°");
  assert.equal(formatSignedDelta(null, "°"), "—");
  assert.equal(formatSignedDelta(undefined, " mm"), "—");
  assert.equal(formatSignedDelta(Number.NaN, "°"), "—");
});

test("fluteResultToMetrologyReport & buildCertificationArtifactUrl map per-flute slice to CrossSectionView DTO", () => {
  const flute: FluteCertificationResultDTO = {
    flute_index: 2,
    commanded_c_deg: 97.5,
    slice_azimuth_deg: 82.5,
    measured_primary_deg: 8.02,
    primary_error_deg: 0.02,
    primary_pass: true,
    measured_secondary_deg: 19.95,
    secondary_error_deg: -0.05,
    secondary_pass: true,
    measured_land_width_mm: 0.998,
    land_error_mm: -0.002,
    land_pass: true,
    undercut_detected: false,
    undercut_reasons: [],
    facets: [
      {
        kind: "primary",
        angle_deg: 8.02,
        width_mm: 0.998,
        p_start: [0, 35],
        p_end: [-0.998, 34.86],
      },
    ],
    profile_2d: [
      [0, 35],
      [-0.998, 34.86],
      [-2.5, 34.31],
    ],
    slice_plane: {
      origin: [3.71, 0.5, 0],
      normal: [0.99, 0.13, 0],
      u_axis: [-0.13, 0.99, 0],
      v_axis: [0, 0, 1],
    },
    flute_pass: true,
  };
  const sub: SubtractiveSummaryDTO = {
    initial_volume_mm3: 2748.89,
    removed_volume_mm3: 42.15,
    remaining_volume_mm3: 2706.74,
    is_watertight_stl: true,
  };

  const mapped = fluteResultToMetrologyReport(flute, sub);
  assert.equal(mapped.primary_clearance_deg, 8.02);
  assert.equal(mapped.secondary_clearance_deg, 19.95);
  assert.equal(mapped.land_width_mm, 0.998);
  assert.equal(mapped.removed_volume_mm3, 42.15);
  assert.equal(mapped.remaining_volume_mm3, 2706.74);
  assert.equal(mapped.facets.length, 1);

  assert.equal(
    buildCertificationArtifactUrl("custom_5axis_xyzbc_grinder", "stl"),
    "/api/machines/custom_5axis_xyzbc_grinder/certification/latest/stl",
  );
});
