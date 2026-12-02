import assert from "node:assert/strict";
import test from "node:test";

import { CAMERA_PRESETS } from "../src/types/sim.ts";
import type { OperatorHmiProfileDTO, Vec3 } from "../src/types/sim.ts";
import { parseEmbedQueryParams } from "../src/utils/embedBridge.ts";
import {
  buildOperatorCamRequestForGrinder,
  extractInitialHmiValues,
  resolveRecommendedAirCutOffsets,
  validateOperatorHmiDraft,
} from "../src/utils/operatorHmiHelpers.ts";
import { getCameraPresetPose } from "../src/utils/viewportHelpers.ts";

function sub3(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function dot3(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function cross3(a: Vec3, b: Vec3): Vec3 {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function norm3(v: Vec3): Vec3 {
  const len = Math.hypot(v[0], v[1], v[2]) || 1;
  return [v[0] / len, v[1] / len, v[2] / len];
}

test("M19.1 mr_ae20_dualwheel_grinder camera presets stand at operator (-X, +Y, +Z) side with exact left->right order & zero regression", () => {
  const isoDual = getCameraPresetPose(
    "ISO_FRONT_RIGHT",
    "+Z",
    "grinder",
    "mr_ae20_dualwheel_grinder",
  );
  assert.deepEqual(isoDual.up, [0, 0, 1]);
  assert.ok(
    isoDual.position[0] < 0 && isoDual.position[1] > 200 && isoDual.position[2] > isoDual.target[2],
    `Expected operator (-X, +Y, +Z) camera for mr_ae20_dualwheel_grinder, got ${JSON.stringify(isoDual.position)}`,
  );

  // Screen-right projection from operator viewpoint:
  // Wheel #1 (80, +18, 160) < Wheel #2 (80, +5, 160) < ltc1 (50, -39, 205) < ltc0 (48, -68, 206) < c_spindle_er32 (-127, 0, 160)
  const fwd = norm3(sub3(isoDual.target, isoDual.position));
  const screenRight = norm3(cross3(fwd, isoDual.up));

  const xScreenWheel1 = dot3(sub3([80, 18, 160], isoDual.target), screenRight);
  const xScreenWheel2 = dot3(sub3([80, 5, 160], isoDual.target), screenRight);
  const xScreenLtc1 = dot3(sub3([50, -39, 205], isoDual.target), screenRight);
  const xScreenLtc0 = dot3(sub3([48, -68, 206], isoDual.target), screenRight);
  const xScreenSpindleHome = dot3(sub3([-127, 0, 160], isoDual.target), screenRight);

  assert.ok(
    xScreenWheel1 < xScreenWheel2 &&
      xScreenWheel2 < xScreenLtc1 &&
      xScreenLtc1 < xScreenLtc0 &&
      xScreenLtc0 < xScreenSpindleHome,
    `Screen left->right order mismatch: W1=${xScreenWheel1}, W2=${xScreenWheel2}, LTC1=${xScreenLtc1}, LTC0=${xScreenLtc0}, Spindle=${xScreenSpindleHome}`,
  );

  // Verify z_column (225, -85, 255) is strictly behind foreground assemblies along view ray (zero occlusion)
  const depthWheel2 = dot3(sub3([80, 5, 160], isoDual.position), fwd);
  const depthProbes = dot3(sub3([67, -55, 205], isoDual.position), fwd);
  const depthZColumn = dot3(sub3([225, -85, 255], isoDual.position), fwd);
  assert.ok(depthZColumn > depthWheel2 + 80 && depthZColumn > depthProbes + 80);

  for (const preset of CAMERA_PRESETS) {
    const p = getCameraPresetPose(preset, "+Z", "grinder", "mr_ae20_dualwheel_grinder");
    assert.deepEqual(p.up, [0, 0, 1]);
    assert.ok(p.near > 0 && p.far > p.near);
  }

  // Zero regression on 3-arg & other grinder calls
  assert.deepEqual(getCameraPresetPose("ISO_FRONT_RIGHT", "+Z", "grinder"), {
    position: [430, -490, 380],
    target: [0, 0, 120],
    up: [0, 0, 1],
    fov: 42,
    near: 1,
    far: 8000,
  });
  assert.deepEqual(
    getCameraPresetPose("ISO_FRONT_RIGHT", "+Z", "grinder", "mr_ae20_4axis_grinder"),
    getCameraPresetPose("ISO_FRONT_RIGHT", "+Z", "grinder"),
  );
});

test("M19.3 Operator HMI 2..6 equal/unequal flute modes, default endface_only, faceoff_stock_mm & Tab 3 probe calibration dispatch", () => {
  const fluteExpectations: Array<[string, number[]]> = [
    ["2_equal", [0, 180]],
    ["2_unequal", [0, 172]],
    ["3_equal", [0, 120, 240]],
    ["3_unequal", [0, 115, 235]],
    ["4_equal", [0, 90, 180, 270]],
    ["4_unequal_85_95", [0, 85, 180, 265]],
    ["5_equal", [0, 72, 144, 216, 288]],
    ["5_unequal", [0, 68, 140, 214, 286]],
    ["6_equal", [0, 60, 120, 180, 240, 300]],
    ["6_unequal", [0, 56, 120, 176, 240, 296]],
  ];

  for (const [fluteMode, expectedAngles] of fluteExpectations) {
    const spec = buildOperatorCamRequestForGrinder("mr_ae20_dualwheel_grinder", {
      diameter_mm: 12.0,
      flute_mode: fluteMode,
      faceoff_stock_mm: 0.12,
      setter_offset_x_mm: 0.08,
      setter_offset_y_mm: -0.05,
      setter_offset_z_mm: 0.04,
      pocket_x_approach_clearance_mm: 3.2,
      max_search_distance_mm: 7.5,
      probe_fast_feed_mm_min: 540.0,
      probe_latch_feed_mm_min: 55.0,
    });
    assert.equal(spec.endpointKind, "mr_ae20_dualwheel");
    // Default cycle_mode when omitted must now be endface_only (matching real 6-step video workflow)
    assert.equal(spec.request.cycle_mode, "endface_only");
    assert.deepEqual(spec.request.flute_c_angles_deg, expectedAngles);
    assert.equal(spec.request.tool_recipe?.num_flutes, expectedAngles.length);
    assert.equal(spec.request.faceoff_stock_mm, 0.12);
    assert.deepEqual(spec.request.setter_offset_xyz_mm, [0.08, -0.05, 0.04]);
    assert.equal(spec.request.pocket_x_approach_clearance_mm, 3.2);
    assert.equal(spec.request.max_search_distance_mm, 7.5);
    assert.equal(spec.request.probe_fast_feed_mm_min, 540.0);
    assert.equal(spec.request.probe_latch_feed_mm_min, 55.0);
  }

  // Draft Modbus validation on Tab 3 Probe Calibration IEEE436..448 + IEEE434 faceoff_stock_mm
  const sampleM19Profile: OperatorHmiProfileDTO = {
    schema_version: "operator_hmi.v1",
    machine_id: "mr_ae20_dualwheel_grinder",
    machine_category: "grinder",
    controller_dialect: "SMC604-BAS",
    default_language: "vi",
    lite_2d_default: false,
    title: { label_vi: "MR-AE20", label_en: "MR-AE20" },
    subtitle: { label_vi: "6 Bước", label_en: "6-Step" },
    engineer_pin_sha256: "0".repeat(64),
    default_air_cut_z_offset_mm: 15,
    default_air_cut_x_retract_mm: 20,
    quick_presets: [],
    parameter_groups: [
      {
        group_id: "recipe_cut",
        label: { label_vi: "Cắt", label_en: "Cut" },
        tab_target: "recipe",
        fields: [
          {
            field_id: "faceoff_stock_mm",
            label: { label_vi: "Lượng mài phẳng mặt đầu", label_en: "Face-Off Stock" },
            field_type: "number",
            default_value: 0.1,
            min_value: 0,
            max_value: 1,
            step: 0.01,
            unit: "mm",
            options: [],
            requires_pin: false,
            visible: true,
            modbus_register: {
              register_type: "IEEE_FLOAT32",
              address: 434,
              description: "faceoff_stock_mm",
            },
            cam_param_key: "faceoff_stock_mm",
          },
        ],
      },
      {
        group_id: "probe_cal",
        label: { label_vi: "Gốc 2 Probe", label_en: "2-Probe Origin" },
        tab_target: "calibration",
        fields: [
          "setter_offset_x_mm",
          "setter_offset_y_mm",
          "setter_offset_z_mm",
          "pocket_x_approach_clearance_mm",
          "max_search_distance_mm",
          "probe_fast_feed_mm_min",
          "probe_latch_feed_mm_min",
        ].map((fid, i) => ({
          field_id: fid,
          label: { label_vi: fid, label_en: fid },
          field_type: "number" as const,
          default_value: i === 3 ? 3.5 : i === 4 ? 8.0 : i === 5 ? 480 : i === 6 ? 60 : 0,
          min_value: -15,
          max_value: 3000,
          step: 0.01,
          unit: i >= 5 ? "mm/min" : "mm",
          options: [],
          requires_pin: true,
          visible: true,
          modbus_register: {
            register_type: "IEEE_FLOAT32" as const,
            address: 436 + 2 * i,
            description: fid,
          },
          cam_param_key: fid,
        })),
      },
    ],
    jog_config: {
      jog_steps_mm: [0.001, 0.01, 0.1, 1.0],
      jog_steps_deg: [0.01, 0.1, 1.0, 5.0],
      slow_feed_mm_min: 120,
      fast_feed_mm_min: 1800,
      rotary_slow_deg_min: 180,
      rotary_fast_deg_min: 1080,
    },
  };

  const vRes = validateOperatorHmiDraft(sampleM19Profile);
  assert.equal(vRes.valid, true, vRes.errors.join("; "));
  const initVals = extractInitialHmiValues(sampleM19Profile);
  assert.equal(initVals.faceoff_stock_mm, 0.1);
  assert.equal(initVals.probe_latch_feed_mm_min, 60);

  // Overlap guard around IEEE434..448 (449 overlaps [448..449], 450 is valid)
  const overlapDraft = structuredClone(sampleM19Profile);
  overlapDraft.parameter_groups[1].fields.push({
    field_id: "custom_overlap_449",
    label: { label_vi: "Trùng 449", label_en: "Overlap 449" },
    field_type: "number",
    default_value: 1.0,
    min_value: 0,
    max_value: 10,
    step: 0.1,
    unit: "mm",
    options: [],
    requires_pin: true,
    visible: true,
    modbus_register: {
      register_type: "IEEE_FLOAT32",
      address: 449,
      description: "overlaps 448..449",
    },
  });
  assert.equal(validateOperatorHmiDraft(overlapDraft).valid, false);

  const validCustomDraft = structuredClone(sampleM19Profile);
  validCustomDraft.parameter_groups[1].fields.push({
    field_id: "custom_dwell_450",
    label: { label_vi: "Dừng bóng", label_en: "Spark Dwell" },
    field_type: "number",
    default_value: 0.25,
    min_value: 0,
    max_value: 5,
    step: 0.05,
    unit: "s",
    options: [],
    requires_pin: true,
    visible: true,
    modbus_register: {
      register_type: "IEEE_FLOAT32",
      address: 450,
      description: "IEEE450 custom dwell",
    },
  });
  assert.equal(validateOperatorHmiDraft(validCustomDraft).valid, true);

  // Frozen ?embed=true contract preserved
  const embed = parseEmbedQueryParams("?embed=true&machine=mr_ae20_dualwheel_grinder");
  assert.equal(embed.embed, true);
});

test("M19.3 buildOperatorCamRequestForGrinder secondary_clearance_deg parity with default_profiles.py & Ø20 Air-Cut offsets", () => {
  // Ø16..20 mm with >= 4 flutes defaults secondary_clearance_deg to 18.0 (matching default_profiles.py)
  const spec20SixUnequal = buildOperatorCamRequestForGrinder(
    "mr_ae20_dualwheel_grinder",
    {
      diameter_mm: 20.0,
      flute_mode: "6_unequal",
      helix_angle_deg: 42.0,
      cycle_mode: "complete_single_setup_regrind",
      include_corner_chamfer: true,
    },
  );
  assert.equal(spec20SixUnequal.request.tool_recipe?.secondary_clearance_deg, 18.0);

  const spec16FourEqual = buildOperatorCamRequestForGrinder(
    "mr_ae20_dualwheel_grinder",
    {
      diameter_mm: 16.0,
      flute_mode: "4_equal",
    },
  );
  assert.equal(spec16FourEqual.request.tool_recipe?.secondary_clearance_deg, 18.0);

  // < 16 mm or < 4 flutes keeps secondary_clearance_deg at 20.0; explicit override is honored
  const spec12SixUnequal = buildOperatorCamRequestForGrinder(
    "mr_ae20_dualwheel_grinder",
    {
      diameter_mm: 12.0,
      flute_mode: "6_unequal",
    },
  );
  assert.equal(spec12SixUnequal.request.tool_recipe?.secondary_clearance_deg, 20.0);

  const spec20TwoEqual = buildOperatorCamRequestForGrinder(
    "mr_ae20_dualwheel_grinder",
    {
      diameter_mm: 20.0,
      flute_mode: "2_equal",
    },
  );
  assert.equal(spec20TwoEqual.request.tool_recipe?.secondary_clearance_deg, 20.0);

  const spec20Explicit20 = buildOperatorCamRequestForGrinder(
    "mr_ae20_dualwheel_grinder",
    {
      diameter_mm: 20.0,
      flute_mode: "6_unequal",
      secondary_clearance_deg: 20.0,
    },
  );
  assert.equal(spec20Explicit20.request.tool_recipe?.secondary_clearance_deg, 20.0);

  // Recommended Air-Cut offsets for complete_single_setup_regrind under J_Z.limits = [-65.0, +77.5]
  const recOffsets = resolveRecommendedAirCutOffsets(
    {
      machine_id: "mr_ae20_dualwheel_grinder",
      default_air_cut_z_offset_mm: 15.0,
      default_air_cut_x_retract_mm: 20.0,
    },
    "complete_single_setup_regrind",
  );
  assert.deepEqual(recOffsets, {
    airCutZOffsetMm: 0.0,
    airCutXRetractMm: 55.0,
  });
});

test("M19.3 buildOperatorCamRequestForGrinder stickout_mm cap & primary_land_width_mm parity with default_profiles.py", () => {
  const specExplicitOverrides = buildOperatorCamRequestForGrinder(
    "mr_ae20_dualwheel_grinder",
    {
      diameter_mm: 20.0,
      flute_mode: "6_unequal",
      helix_angle_deg: -42.0,
      secondary_clearance_deg: 20.0,
      primary_land_width_mm: 1.55,
      stickout_mm: 80.5,
    },
  );
  assert.equal(specExplicitOverrides.request.tool_recipe?.helix_angle_deg, -42.0);
  assert.equal(specExplicitOverrides.request.tool_recipe?.secondary_clearance_deg, 20.0);
  assert.equal(specExplicitOverrides.request.tool_recipe?.primary_land_width_mm, 1.55);
  assert.equal(specExplicitOverrides.request.tool_recipe?.stickout_mm, 80.5);

  // Large diameter complete_single_setup_regrind stickout_mm caps at 85.0 mm (matching default_profiles.py)
  const specCappedStickout = buildOperatorCamRequestForGrinder(
    "mr_ae20_dualwheel_grinder",
    {
      diameter_mm: 25.0,
      flute_mode: "6_unequal",
      cycle_mode: "complete_single_setup_regrind",
    },
  );
  assert.equal(specCappedStickout.request.tool_recipe?.stickout_mm, 85.0);

  // Default 6-flute vs 4-flute primary_land_width_mm scaling matches default_profiles.py
  const spec16SixFlute = buildOperatorCamRequestForGrinder(
    "mr_ae20_dualwheel_grinder",
    {
      diameter_mm: 16.0,
      flute_mode: "6_unequal",
    },
  );
  assert.equal(spec16SixFlute.request.tool_recipe?.primary_land_width_mm, 0.95);

  const spec10SixFlute = buildOperatorCamRequestForGrinder(
    "mr_ae20_dualwheel_grinder",
    {
      diameter_mm: 10.0,
      flute_mode: "6_unequal",
    },
  );
  assert.equal(spec10SixFlute.request.tool_recipe?.primary_land_width_mm, 0.82);
});
