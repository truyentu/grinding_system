import assert from "node:assert/strict";
import test from "node:test";

import {
  MR_AE20_DUALWHEEL_CYCLE_MODES,
  MR_AE20_REGRIND_SUBMODES,
  SMC600_PVT_ARTIFACT_KINDS,
} from "../src/types/sim.ts";
import {
  buildSmc600PvtArtifactUrl,
  formatMrAe20DualWheelMetrics,
  formatMrAe20ProbingSummary,
  formatSmc600PvtBadge,
  isMrAe20RegrindSubMode,
  isSmc600PvtReadyForExport,
  normalizeMrAe20DualWheelInputs,
  resolveSliceModeKpiDeltas,
} from "../src/utils/certificationHelpers.ts";
import { parseEmbedQueryParams } from "../src/utils/embedBridge.ts";

test("M17 exposes MR_AE20_REGRIND_SUBMODES while keeping MR_AE20_DUALWHEEL_CYCLE_MODES frozen", () => {
  assert.deepEqual(MR_AE20_DUALWHEEL_CYCLE_MODES, ["mr_ae20_dualwheel_m16"]);
  assert.deepEqual(MR_AE20_REGRIND_SUBMODES, [
    "endface_only",
    "helical_od_only",
    "complete_single_setup_regrind",
  ]);
  assert.deepEqual(SMC600_PVT_ARTIFACT_KINDS, ["pvt", "bas"]);

  assert.equal(isMrAe20RegrindSubMode("endface_only"), true);
  assert.equal(isMrAe20RegrindSubMode("helical_od_only"), true);
  assert.equal(isMrAe20RegrindSubMode("complete_single_setup_regrind"), true);
  assert.equal(isMrAe20RegrindSubMode("unknown_mode"), false);
});

test("normalizeMrAe20DualWheelInputs supports M17 complete regrind, chamfer & all-flute integrity while preserving M16 defaults", () => {
  const m16Default = normalizeMrAe20DualWheelInputs({
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "220",
  });
  assert.equal(m16Default.cycle_mode, "endface_only");
  assert.equal(m16Default.verify_all_flutes_integrity, false);
  assert.equal(m16Default.include_corner_chamfer, false);

  const m17Complete = normalizeMrAe20DualWheelInputs({
    regrindSubModeRaw: "complete_single_setup_regrind",
    verifyAllFlutesIntegrity: true,
    includeCornerChamfer: true,
    chamferWidthRaw: "0.35",
    chamferAngleRaw: "45",
    stickoutOffsetRaw: "-0.4",
    actualC0Raw: "146.0",
    wheel1WearRaw: "0.25",
    wheel2WearRaw: "0.5",
    wheel2WidthRaw: "10.0",
    roughPassesRaw: "0",
    finishPassesRaw: "1",
    cutFeedRaw: "220",
    helixAngleRaw: "-35.0",
  });
  assert.equal(m17Complete.cycle_mode, "complete_single_setup_regrind");
  assert.equal(m17Complete.verify_all_flutes_integrity, true);
  assert.equal(m17Complete.include_corner_chamfer, true);
  assert.equal(m17Complete.chamfer_width_mm, 0.35);
  assert.equal(m17Complete.chamfer_angle_deg, 45.0);
  assert.equal(m17Complete.helix_angle_deg, -35.0);
});

test("M17 dual-latch PVT badge, artifact URLs, all-flute integrity telemetry, End-Face <-> Radial OD switching & ?embed=true", () => {
  const pvtSummary = {
    controller_family: "SMC604-BAS" as const,
    review_only: 1 as const,
    allow_live_hardware: false as const,
    dual_station_latch: true,
    total_pvt_tables: 12,
    total_pvt_knots: 48,
    static_audit_pass: true,
    sdk_export_count: 1014,
    kinematic_audit_pass: true,
    feed_metric_invariant: true,
    max_overshoot: 0.0,
    max_helical_sync_error_deg: 0.0,
    basic_sha256: "sha_bas",
    pvt_json_sha256: "sha_pvt",
  };
  assert.equal(isSmc600PvtReadyForExport("grinder", "PASS", pvtSummary), true);
  assert.equal(isSmc600PvtReadyForExport("grinder", "FAIL", pvtSummary), false);
  const badge = formatSmc600PvtBadge(pvtSummary);
  assert.match(badge, /SMC604-BAS PVT \(ReviewOnly=1\)/);
  assert.match(badge, /Dual-Latch X\+C/);
  assert.match(badge, /12 tables \/ 48 knots/);

  assert.equal(
    buildSmc600PvtArtifactUrl("mr_ae20_dualwheel_grinder", "pvt"),
    "/api/machines/mr_ae20_dualwheel_grinder/cam/latest/pvt",
  );
  assert.equal(
    buildSmc600PvtArtifactUrl("mr_ae20_dualwheel_grinder", "bas"),
    "/api/machines/mr_ae20_dualwheel_grinder/cam/latest/bas",
  );

  const probFmt = formatMrAe20ProbingSummary({
    latched_x0_mm: -58.4,
    measured_stickout_mm: 57.6,
    nominal_stickout_mm: 58.0,
    stickout_error_um: 0.1,
    c0_datum_deg: 146.0,
    c0_error_deg: 0.003,
    latched_c_raw_deg: [181.2, 266.2, 1.2, 86.2],
    flute_c_angles_deg: [0, 85, 180, 265],
    recovered_commanded_c_deg: [146.0, 231.0, 326.0, 51.0],
    helix_twist_comp_deg: -12.4,
    elevation_comp_deg: 24.0,
    axial_overtravel_mm: 0.25,
    rotary_overtravel_mm: 0.22,
    safe_z_lift_verified: true,
    all_flutes_integrity_verified: true,
    detected_flute_count: 4,
    radial_runout_est_mm: 0.012,
    max_flute_pitch_residual_deg: 0.015,
  });
  assert.ok(probFmt.integrityLabel);
  assert.match(probFmt.integrityLabel!, /4F Integrity Verified/);
  assert.match(probFmt.integrityLabel!, /TIR=0\.012\s*mm/);

  const dwFmt = formatMrAe20DualWheelMetrics({
    cycle_mode: "complete_single_setup_regrind",
    wheel1_wear_mm: 0.25,
    wheel2_wear_mm: 0.45,
    wheel1_effective_radius_mm: 59.75,
    wheel2_effective_radius_mm: 62.05,
    wheel2_width_mm: 10.0,
    wheel1_spacer_clearance_mm: 1.85,
    z_wheel_primary_world_mm: -64.2,
    z_wheel_secondary_world_mm: -77.8,
    z_axis_primary_mm: -11.4,
    z_axis_secondary_mm: -25.0,
    x_axis_primary_finish_mm: -21.0,
    x_axis_secondary_finish_mm: -18.5,
    min_y_inner_edge_mm: 1.5,
    used_y_step_traverse: false,
    gash_removed_volume_mm3: 11.2,
    od_removed_volume_mm3: 8.64,
    chamfer_removed_volume_mm3: 0.42,
    secondary_land_span_mm: 1.3,
  });
  assert.ok(dwFmt.odChamferLabel);
  assert.match(dwFmt.odChamferLabel!, /OD Vol:\s*8\.64\s*mm³/);
  assert.match(dwFmt.odChamferLabel!, /Chamfer:\s*0\.42\s*mm³/);

  const targets = {
    target_primary_clearance_deg: 8.0,
    primary_tol_deg: 0.8,
    target_secondary_clearance_deg: 20.0,
    secondary_tol_deg: 1.2,
    target_land_width_mm: 0.95,
    land_tol_mm: 0.18,
    min_land_width_mm: 0.3,
    max_apex_drop_mm: 0.25,
    target_od_secondary_clearance_deg: 20.0,
  };
  const efKpi = resolveSliceModeKpiDeltas(
    "endface",
    targets as never,
    {
      flute_index: 1,
      commanded_c_deg: 146,
      slice_azimuth_deg: 304,
      measured_primary_deg: 8.05,
      primary_error_deg: 0.05,
      primary_pass: true,
      measured_secondary_deg: 19.95,
      secondary_error_deg: -0.05,
      secondary_pass: true,
      measured_land_width_mm: 0.96,
      land_error_mm: 0.01,
      land_pass: true,
      undercut_detected: false,
      undercut_reasons: [],
      facets: [],
      profile_2d: [],
      slice_plane: {},
      flute_pass: true,
    },
    null,
    null,
  );
  const radKpi = resolveSliceModeKpiDeltas(
    "radial_od",
    targets as never,
    null,
    {
      flute_index: 1,
      commanded_c_at_slice_deg: 162,
      slice_azimuth_deg: 18,
      measured_od_mm: 9.997,
      od_error_mm: -0.003,
      od_pass: true,
      measured_core_diameter_mm: 5.2,
      core_pass: true,
      measured_web_ratio: 0.52,
      web_pass: true,
      measured_od_primary_deg: 7.92,
      od_primary_error_deg: -0.08,
      od_primary_pass: true,
      measured_od_secondary_deg: 19.8,
      od_secondary_error_deg: -0.2,
      od_secondary_pass: true,
      measured_od_land_width_mm: 0.94,
      od_land_error_mm: -0.01,
      od_land_pass: true,
      open_core_defect: false,
      rake_hook_overcut: false,
      adjacent_flank_gouged: false,
      undercut_detected: false,
      overcut_detected: false,
      undercut_reasons: [],
      overcut_reasons: [],
      facets: [],
      profile_2d: [],
      slice_plane: {},
      flute_pass: true,
    } as never,
    null,
  );
  assert.equal(efKpi.primaryErrorDeg, 0.05);
  assert.equal(radKpi.primaryErrorDeg, -0.08);
  assert.equal(radKpi.secondaryErrorDeg, -0.2);

  const embedCfg = parseEmbedQueryParams(
    "?embed=true&machine=mr_ae20_dualwheel_grinder",
  );
  assert.equal(embedCfg.embed, true);
  assert.equal(embedCfg.machine, "mr_ae20_dualwheel_grinder");
});
