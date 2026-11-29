import assert from "node:assert/strict";
import test from "node:test";

import {
  BALL_NOSE_CYCLE_MODES,
  CAM_SYNTHESIS_ARTIFACT_KINDS,
  FLUTING_FROM_SOLID_CYCLE_MODES,
  HELICAL_CYCLE_MODES,
  MR_AE20_DUALWHEEL_CYCLE_MODES,
  SMC600_PACKAGE_ARTIFACT_KINDS,
} from "../src/types/sim.ts";
import {
  formatMrAe20DualWheelMetrics,
  formatMrAe20ProbingSummary,
  formatSmc600PackageBadge,
  isMrAe20DualWheelMachine,
  isMrAe20DualWheelSynthesisMode,
  normalizeMrAe20DualWheelInputs,
} from "../src/utils/certificationHelpers.ts";
import { parseEmbedQueryParams } from "../src/utils/embedBridge.ts";

test("M16 exposes MR_AE20_DUALWHEEL_CYCLE_MODES and machine detection while preserving frozen M11..M15 constants", () => {
  assert.deepEqual(MR_AE20_DUALWHEEL_CYCLE_MODES, ["mr_ae20_dualwheel_m16"]);
  assert.deepEqual(FLUTING_FROM_SOLID_CYCLE_MODES, [
    "fluting_from_solid",
    "complete_tool_multiwheel",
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

  assert.equal(isMrAe20DualWheelMachine("mr_ae20_dualwheel_grinder"), true);
  assert.equal(isMrAe20DualWheelMachine("mr_ae20_4axis_grinder"), false);
  assert.equal(isMrAe20DualWheelMachine(null), false);

  assert.equal(isMrAe20DualWheelSynthesisMode("mr_ae20_dualwheel_m16"), true);
  assert.equal(isMrAe20DualWheelSynthesisMode("endface_m11"), false);
});

test("normalizeMrAe20DualWheelInputs clamps stickout ΔX [-1.5, +1.5], random C0, and independent Wheel #1 / Wheel #2 wear", () => {
  const norm = normalizeMrAe20DualWheelInputs({
    stickoutOffsetRaw: "0.85",
    actualC0Raw: "214.5",
    wheel1WearRaw: "0.5",
    wheel2WearRaw: "0.9",
    wheel2WidthRaw: "10.0",
    roughPassesRaw: "1",
    finishPassesRaw: "1",
    cutFeedRaw: "220",
    helixAngleRaw: "35.0",
  });
  assert.equal(norm.stickout_offset_mm, 0.85);
  assert.equal(norm.actual_c0_deg, 214.5);
  assert.equal(norm.wheel1_wear_mm, 0.5);
  assert.equal(norm.wheel2_wear_mm, 0.9);
  assert.equal(norm.wheel2_width_mm, 10.0);
  assert.equal(norm.rough_passes, 1);
  assert.equal(norm.finish_passes, 1);
  assert.equal(norm.cut_feed_mm_min, 220);
  assert.equal(norm.helix_angle_deg, 35.0);

  const clamped = normalizeMrAe20DualWheelInputs({
    stickoutOffsetRaw: "-4.2",
    actualC0Raw: "950.0",
    wheel1WearRaw: "-1.0",
    wheel2WearRaw: "19.5",
    wheel2WidthRaw: "1.2",
    roughPassesRaw: "20",
    finishPassesRaw: "12",
    safeRetractRaw: "70",
    cutFeedRaw: "200",
  });
  assert.equal(clamped.stickout_offset_mm, -1.5);
  assert.equal(clamped.actual_c0_deg, 720.0);
  assert.equal(clamped.wheel1_wear_mm, 0.0);
  assert.equal(clamped.wheel2_wear_mm, 12.0);
  assert.equal(clamped.wheel2_width_mm, 3.5);
  assert.equal(clamped.rough_passes, 20);
  assert.equal(clamped.finish_passes, 12);
  assert.equal(clamped.safe_retract_mm, 70);
});

test("formatMrAe20ProbingSummary, formatMrAe20DualWheelMetrics, dual-latch SMC600 badge & ?embed=true contract", () => {
  const probFmt = formatMrAe20ProbingSummary({
    latched_x0_mm: -59.9,
    measured_stickout_mm: 35.9,
    nominal_stickout_mm: 35.0,
    stickout_error_um: 0.12,
    c0_datum_deg: 214.5,
    c0_error_deg: 0.004,
    latched_c_raw_deg: [248.2],
    flute_c_angles_deg: [0, 85, 180, 265],
    recovered_commanded_c_deg: [214.5, 299.5, 34.5, 119.5],
    helix_twist_comp_deg: 11.4,
    elevation_comp_deg: 22.3,
    axial_overtravel_mm: 0.32,
    rotary_overtravel_mm: 0.28,
    safe_z_lift_verified: true,
  });
  assert.match(probFmt.latchedX0Label, /-59\.900\s*mm/);
  assert.match(probFmt.latchedX0Label, /35\.900\s*mm/);
  assert.match(
    probFmt.recoveredFlutesLabel,
    /214\.50°,\s*299\.50°,\s*34\.50°,\s*119\.50°/,
  );
  assert.match(probFmt.accuracyBadge, /\+Z Lift Verified/);

  const dwFmt = formatMrAe20DualWheelMetrics({
    wheel1_wear_mm: 0.5,
    wheel2_wear_mm: 0.8,
    wheel1_effective_radius_mm: 59.5,
    wheel2_effective_radius_mm: 61.7,
    wheel2_width_mm: 10.0,
    z_wheel_primary_world_mm: -65.12,
    z_wheel_secondary_world_mm: -78.44,
    z_axis_primary_mm: -12.35,
    z_axis_secondary_mm: -25.67,
    x_axis_primary_finish_mm: -18.2,
    x_axis_secondary_finish_mm: -15.9,
    min_y_inner_edge_mm: 1.45,
    used_y_step_traverse: false,
    gash_removed_volume_mm3: 14.82,
    secondary_land_span_mm: 1.35,
  });
  assert.match(dwFmt.gashLabel, /14\.82\s*mm³/);
  assert.match(dwFmt.secondaryPrimaryZLabel, /-25\.67/);
  assert.match(dwFmt.secondaryPrimaryZLabel, /-12\.35/);
  assert.match(dwFmt.wheelRadiiLabel, /59\.50/);
  assert.match(dwFmt.wheelRadiiLabel, /61\.70/);

  const badgeDual = formatSmc600PackageBadge({
    controller_family: "SMC604-BAS",
    review_only: 1,
    allow_live_hardware: false,
    hardware_connected: false,
    latch_family: "channel_20170308",
    dual_station_latch: true,
    basic_sha256: "abc123",
    static_audit_pass: true,
    sdk_export_count: 1014,
    verified_smc_symbol_count: 14,
    hmi_total_steps: 48,
    bench_sil_status: "SIL_SIMULATED_PASS",
    bench_sil_passed_cases: 9,
    bench_sil_total_cases: 9,
  });
  assert.match(badgeDual, /ReviewOnly=1/);
  assert.match(badgeDual, /Dual-Latch X\+C/);
  assert.match(badgeDual, /9\/9 SIL Bench Cases/);

  const embed = parseEmbedQueryParams(
    "?embed=true&machine=mr_ae20_dualwheel_grinder",
  );
  assert.equal(embed.embed, true);
  assert.equal(embed.machine, "mr_ae20_dualwheel_grinder");
});
