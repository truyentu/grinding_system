import assert from "node:assert/strict";
import test from "node:test";

import {
  CAM_SYNTHESIS_ARTIFACT_KINDS,
  HELICAL_CYCLE_MODES,
  METROLOGY_SLICE_MODES,
  SMC600_PACKAGE_ARTIFACT_KINDS,
  SMC600_PVT_ARTIFACT_KINDS,
} from "../src/types/sim.ts";
import {
  buildSmc600PvtArtifactUrl,
  formatSmc600PvtBadge,
  isSmc600PvtReadyForExport,
  normalizeHelicalSynthesisInputs,
  radialFluteResultToMetrologyReport,
} from "../src/utils/certificationHelpers.ts";
import { parseEmbedQueryParams } from "../src/utils/embedBridge.ts";

test("M13 exposes SMC600_PVT_ARTIFACT_KINDS, HELICAL_CYCLE_MODES, and METROLOGY_SLICE_MODES without mutating M11/M12 arrays", () => {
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

  assert.equal(
    buildSmc600PvtArtifactUrl("mr_ae20_4axis_grinder", "pvt"),
    "/api/machines/mr_ae20_4axis_grinder/cam/latest/pvt",
  );
  assert.equal(
    buildSmc600PvtArtifactUrl("custom_5axis_xyzbc_grinder", "bas"),
    "/api/machines/custom_5axis_xyzbc_grinder/cam/latest/bas",
  );
});

test("isSmc600PvtReadyForExport and formatSmc600PvtBadge enforce grinder + PASS + ReviewOnly=1 + zero overshoot", () => {
  const pvtOk = {
    controller_family: "SMC604-BAS" as const,
    review_only: 1 as const,
    allow_live_hardware: false as const,
    total_pvt_tables: 24,
    total_pvt_knots: 96,
    static_audit_pass: true,
    sdk_export_count: 1014,
    kinematic_audit_pass: true,
    feed_metric_invariant: true,
    max_overshoot: 0.0,
    max_helical_sync_error_deg: 0.0,
    basic_sha256: "deadbeef",
    pvt_json_sha256: "cafebabe",
  };

  assert.equal(isSmc600PvtReadyForExport("grinder", "PASS", pvtOk), true);
  assert.equal(isSmc600PvtReadyForExport("grinder", "FAIL", pvtOk), false);
  assert.equal(isSmc600PvtReadyForExport("pressbrake", "PASS", pvtOk), false);
  assert.equal(
    isSmc600PvtReadyForExport("grinder", "PASS", {
      ...pvtOk,
      max_overshoot: 0.02,
    }),
    false,
  );

  const badge = formatSmc600PvtBadge(pvtOk);
  assert.match(badge, /PVT.*ReviewOnly=1.*24 tables/i);
});

test("radialFluteResultToMetrologyReport maps radial OD slice DTO into MetrologyReportDTO cleanly", () => {
  const radialSlice = {
    z_slice_mm: 18.5,
    slice_pass: true,
    measured_outer_diameter_mm: 9.998,
    measured_core_diameter_mm: 6.12,
    flute_results: [],
  };
  const radialFlute = {
    flute_index: 2,
    z_slice_mm: 18.5,
    commanded_c_at_slice_deg: 247.6,
    slice_azimuth_deg: 112.4,
    measured_outer_diameter_mm: 9.998,
    outer_diameter_error_mm: -0.002,
    outer_diameter_pass: true,
    measured_core_diameter_mm: 6.12,
    core_diameter_error_mm: 0.02,
    core_diameter_pass: true,
    measured_od_primary_deg: 9.04,
    od_primary_error_deg: 0.04,
    od_primary_pass: true,
    measured_od_secondary_deg: 20.92,
    od_secondary_error_deg: -0.08,
    od_secondary_pass: true,
    measured_od_land_width_mm: 0.86,
    od_land_error_mm: 0.01,
    od_land_pass: true,
    undercut_detected: false,
    undercut_reasons: [],
    overcut_detected: false,
    overcut_reasons: [],
    facets: [
      {
        kind: "primary",
        angle_deg: 9.04,
        width_mm: 0.86,
        p_start: [0, 4.999] as [number, number],
        p_end: [0.86, 4.862] as [number, number],
      },
    ],
    profile_2d: [
      [0, 4.999] as [number, number],
      [0.86, 4.862] as [number, number],
    ],
    slice_plane: {
      origin: [0, 0, 18.5] as [number, number, number],
      normal: [0, 0, 1] as [number, number, number],
      u_axis: [0, 1, 0] as [number, number, number],
      v_axis: [-1, 0, 0] as [number, number, number],
    },
    flute_pass: true,
  };
  const subtractive = {
    initial_volume_mm3: 2356.19,
    removed_volume_mm3: 412.5,
    remaining_volume_mm3: 1943.69,
    is_watertight_stl: true,
  };

  const report = radialFluteResultToMetrologyReport(
    radialSlice,
    radialFlute,
    subtractive,
  );
  assert.equal(report.slice_mode, "radial_od");
  assert.equal(report.z_slice_mm, 18.5);
  assert.equal(report.measured_outer_diameter_mm, 9.998);
  assert.equal(report.core_diameter_mm, 6.12);
  assert.equal(report.primary_clearance_deg, 9.04);
  assert.equal(report.secondary_clearance_deg, 20.92);
  assert.equal(report.land_width_mm, 0.86);
  assert.equal(report.overcut_detected, false);
});

test("normalizeHelicalSynthesisInputs validates cycle_mode and clamps multi-pass feeds safely", () => {
  const norm = normalizeHelicalSynthesisInputs({
    cycleModeRaw: "complete_regrind",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "260",
    includeEndGash: true,
  });
  assert.equal(norm.cycle_mode, "complete_regrind");
  assert.equal(norm.rough_passes, 1);
  assert.equal(norm.finish_passes, 1);
  assert.equal(norm.cut_feed_mm_min, 260);
  assert.equal(norm.include_end_gash, true);

  const fallback = normalizeHelicalSynthesisInputs({
    cycleModeRaw: "unknown_mode",
    roughPassesRaw: "-3",
    finishPassesRaw: "0",
    cutFeedRaw: "NaN",
  });
  assert.equal(fallback.cycle_mode, "helical_od_gash");
  assert.equal(fallback.rough_passes, 0);
  assert.equal(fallback.finish_passes, 1);
  assert.equal(fallback.cut_feed_mm_min, 240);
});

test("?embed=true chrome-less behavior remains 100% intact with M13 Helical PVT & Radial Metrology UX", () => {
  const embed = parseEmbedQueryParams(
    "?embed=true&machine=mr_ae20_4axis_grinder&camera=FRONT_OPERATOR&hud=none",
  );
  assert.equal(embed.embed, true);
  assert.equal(embed.machine, "mr_ae20_4axis_grinder");
  assert.equal(embed.camera, "FRONT_OPERATOR");
  assert.equal(embed.hud, "none");
});

test("M13 DTO helpers deduplicate overcut/undercut reasons and clamp helix_angle_deg cleanly", () => {
  const radialSlice = {
    z_slice_mm: 15.0,
    slice_pass: false,
    measured_outer_diameter_mm: 9.65,
    measured_core_diameter_mm: 5.98,
    flute_results: [],
  };
  const chippedFlute = {
    flute_index: 3,
    z_slice_mm: 15.0,
    commanded_c_at_slice_deg: 210.0,
    slice_azimuth_deg: 150.0,
    measured_outer_diameter_mm: 9.65,
    od_error_mm: -0.35,
    od_pass: false,
    measured_core_diameter_mm: 5.98,
    core_error_mm: -0.02,
    core_pass: true,
    measured_od_primary_deg: 9.0,
    od_primary_error_deg: 0.0,
    od_primary_pass: true,
    measured_od_secondary_deg: 21.0,
    od_secondary_error_deg: 0.0,
    od_secondary_pass: true,
    measured_od_land_width_mm: 0.85,
    od_land_error_mm: 0.0,
    od_land_pass: true,
    undercut_detected: true,
    undercut_reasons: ["cutting_edge_overcut: edge chipped"],
    overcut_detected: true,
    overcut_reasons: ["cutting_edge_overcut: edge chipped"],
    facets: [],
    profile_2d: [],
    slice_plane: {
      origin: [0, 0, 15.0] as [number, number, number],
      normal: [0, 0, -1] as [number, number, number],
      u_axis: [0, 1, 0] as [number, number, number],
      v_axis: [1, 0, 0] as [number, number, number],
    },
    flute_pass: false,
  };
  const subtractive = {
    initial_volume_mm3: 2356.19,
    removed_volume_mm3: 412.5,
    remaining_volume_mm3: 1943.69,
    is_watertight_stl: true,
  };

  const rep = radialFluteResultToMetrologyReport(
    radialSlice,
    chippedFlute,
    subtractive,
  );
  assert.equal(rep.overcut_detected, true);
  assert.deepEqual(rep.undercut_reasons, [
    "cutting_edge_overcut: edge chipped",
  ]);

  const hel = normalizeHelicalSynthesisInputs({
    cycleModeRaw: "helical_od_gash",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "240",
    helixAngleRaw: "38.5",
  });
  assert.equal(hel.helix_angle_deg, 38.5);

  const helClamped = normalizeHelicalSynthesisInputs({
    cycleModeRaw: "complete_regrind",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "240",
    helixAngleRaw: "95",
  });
  assert.equal(helClamped.helix_angle_deg, 80.0);
});
