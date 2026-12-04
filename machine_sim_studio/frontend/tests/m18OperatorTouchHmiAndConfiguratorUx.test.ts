import assert from "node:assert/strict";
import test from "node:test";

import {
  OPERATOR_HMI_TABS,
  STUDIO_MODES,
} from "../src/types/sim.ts";
import type {
  GenerateCommissioningResponseDTO,
  OperatorHmiProfileDTO,
} from "../src/types/sim.ts";
import { parseEmbedQueryParams } from "../src/utils/embedBridge.ts";
import {
  applyQuickPresetToValues,
  buildCommissioningArtifactUrl,
  buildOperatorCamRequestForGrinder,
  buildOperatorRegisterMapUrl,
  computeDualWheelMicrometerPreview,
  extractInitialHmiValues,
  formatMcgs1Based,
  formatWeintek1Based,
  isFieldEditableInOperatorHmi,
  listCommissioningDownloadArtifacts,
  parseAirCutOffsetOrFallback,
  parseOperatorLaunchParams,
  resolveLocalizedLabel,
  resolveOperatorLayoutMode,
  resolveRecommendedAirCutOffsets,
  shouldMountWebGl3DViewport,
  validateOperatorHmiDraft,
} from "../src/utils/operatorHmiHelpers.ts";

const SAMPLE_AE20_PROFILE: OperatorHmiProfileDTO = {
  schema_version: "operator_hmi.v1",
  machine_id: "mr_ae20_dualwheel_grinder",
  machine_category: "grinder",
  controller_dialect: "SMC604-BAS",
  default_language: "vi",
  lite_2d_default: false,
  title: {
    label_vi: "MR-AE20 Đá Kép Đồng Trục",
    label_en: "MR-AE20 Coaxial Dual-Wheel",
  },
  subtitle: {
    label_vi: "Bàn Vận Hành Cảm Ứng Xưởng",
    label_en: "Shop-Floor Touch HMI",
  },
  engineer_pin_sha256:
    "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
  default_air_cut_z_offset_mm: 15.0,
  default_air_cut_x_retract_mm: 20.0,
  quick_presets: [
    {
      preset_id: "ae20_d10",
      label: { label_vi: "Dao Ø10 mm", label_en: "Ø10 mm End Mill" },
      badge: "Ø10",
      visible: true,
      tool_recipe_id: "10mm_4flute_standard",
      parameter_overrides: { diameter_mm: 10.0, flute_mode: "4_equal" },
    },
    {
      preset_id: "ae20_d16",
      label: { label_vi: "Dao Ø16 mm", label_en: "Ø16 mm End Mill" },
      badge: "Ø16",
      visible: true,
      tool_recipe_id: "16mm_4flute_heavy",
      parameter_overrides: { diameter_mm: 16.0, flute_mode: "4_unequal_85_95" },
    },
  ],
  parameter_groups: [
    {
      group_id: "geom",
      label: { label_vi: "Thông số dao", label_en: "Tool Geometry" },
      tab_target: "recipe",
      fields: [
        {
          field_id: "diameter_mm",
          label: { label_vi: "Đường kính dao", label_en: "Tool Diameter" },
          field_type: "number",
          default_value: 10.0,
          min_value: 4.0,
          max_value: 20.0,
          step: 0.1,
          unit: "mm",
          options: [],
          requires_pin: false,
          visible: true,
          modbus_register: {
            register_type: "IEEE_FLOAT32",
            address: 400,
            description: "diameter_mm",
          },
          cam_param_key: "diameter_mm",
        },
        {
          field_id: "flute_mode",
          label: { label_vi: "Số me", label_en: "Flute Layout" },
          field_type: "select",
          default_value: "4_equal",
          options: [
            {
              value: "2_equal",
              label: { label_vi: "2 me đều", label_en: "2 Flutes Equal" },
            },
            {
              value: "4_equal",
              label: { label_vi: "4 me đều", label_en: "4 Flutes Equal" },
            },
            {
              value: "4_unequal_85_95",
              label: { label_vi: "4 me lệch", label_en: "4 Flutes Unequal" },
            },
          ],
          unit: "",
          requires_pin: false,
          visible: true,
          modbus_register: {
            register_type: "INT32",
            address: 402,
            description: "flute_mode",
          },
          cam_param_key: "flute_mode",
        },
        {
          field_id: "cycle_mode",
          label: { label_vi: "Chế độ mài", label_en: "Cycle Mode" },
          field_type: "select",
          default_value: "complete_single_setup_regrind",
          options: [
            {
              value: "endface_only",
              label: { label_vi: "Mài Mặt Đầu", label_en: "End-Face Only" },
            },
            {
              value: "helical_od_only",
              label: { label_vi: "Mài Thân Xoắn", label_en: "Helical OD" },
            },
            {
              value: "complete_single_setup_regrind",
              label: {
                label_vi: "Đại Tu Toàn Bộ + Vát Góc",
                label_en: "Complete Regrind + Chamfer",
              },
            },
          ],
          unit: "",
          requires_pin: false,
          visible: true,
          modbus_register: {
            register_type: "INT32",
            address: 404,
            description: "cycle_mode",
          },
          cam_param_key: "cycle_mode",
        },
        {
          field_id: "verify_all_flutes_integrity",
          label: {
            label_vi: "Kiểm tra mẻ lưỡi 1..Z",
            label_en: "All-Flute Integrity",
          },
          field_type: "boolean",
          default_value: true,
          options: [],
          unit: "",
          requires_pin: false,
          visible: true,
          modbus_register: {
            register_type: "COIL",
            address: 100,
            description: "verify_all_flutes_integrity",
          },
          cam_param_key: "verify_all_flutes_integrity",
        },
      ],
    },
    {
      group_id: "cal",
      label: { label_vi: "Bù đá panme", label_en: "Micrometer Calibration" },
      tab_target: "calibration",
      fields: [
        {
          field_id: "wheel1_measured_diameter_mm",
          label: { label_vi: "Đường kính Đá #1", label_en: "Wheel #1 Ø" },
          field_type: "number",
          default_value: 120.0,
          min_value: 80.0,
          max_value: 125.0,
          step: 0.01,
          unit: "mm",
          options: [],
          requires_pin: true,
          visible: true,
          modbus_register: {
            register_type: "IEEE_FLOAT32",
            address: 422,
            description: "wheel1_measured_diameter_mm",
          },
          cam_param_key: "wheel1_measured_diameter_mm",
        },
        {
          field_id: "wheel2_measured_diameter_mm",
          label: { label_vi: "Đường kính Đá #2", label_en: "Wheel #2 Ø" },
          field_type: "number",
          default_value: 125.0,
          min_value: 80.0,
          max_value: 130.0,
          step: 0.01,
          unit: "mm",
          options: [],
          requires_pin: true,
          visible: true,
          modbus_register: {
            register_type: "IEEE_FLOAT32",
            address: 424,
            description: "wheel2_measured_diameter_mm",
          },
          cam_param_key: "wheel2_measured_diameter_mm",
        },
      ],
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

test("M18 STUDIO_MODES, 4 touch tabs, ?mode=operator kiosk launch & ?embed=true preservation", () => {
  assert.deepEqual(STUDIO_MODES, ["operator", "simulation", "builder"]);
  assert.deepEqual(OPERATOR_HMI_TABS, [
    "recipe",
    "jog",
    "calibration",
    "commissioning",
  ]);

  const kiosk = parseOperatorLaunchParams(
    "?mode=operator&machine=mr_ae20_dualwheel_grinder&lang=en&lite2d=true",
  );
  assert.deepEqual(kiosk, {
    initialStudioMode: "operator",
    machine: "mr_ae20_dualwheel_grinder",
    language: "en",
    lite2d: true,
  });

  const std = parseOperatorLaunchParams("");
  assert.deepEqual(std, {
    initialStudioMode: "simulation",
    machine: null,
    language: null,
    lite2d: null,
  });

  const invalid = parseOperatorLaunchParams(
    "?mode=hacked&machine=../etc/passwd&lang=fr&lite2d=maybe",
  );
  assert.equal(invalid.initialStudioMode, "simulation");
  assert.equal(invalid.machine, null);
  assert.equal(invalid.language, null);
  assert.equal(invalid.lite2d, null);

  // Frozen ?embed=true contract must remain 100% unchanged
  const embed = parseEmbedQueryParams(
    "?embed=true&machine=electric_servo_pressbrake_7axis&hud=minimal",
  );
  assert.equal(embed.embed, true);
  assert.equal(embed.machine, "electric_servo_pressbrake_7axis");
});

test("M18 responsive layout (landscape vs 768x1366 portrait), VI<->EN, Lite 2D DRO & PIN gating", () => {
  assert.equal(resolveOperatorLayoutMode(1920, 1080), "landscape_split");
  assert.equal(resolveOperatorLayoutMode(1280, 800), "landscape_split");
  assert.equal(resolveOperatorLayoutMode(768, 1366), "portrait_stack");
  assert.equal(resolveOperatorLayoutMode(800, 1280), "portrait_stack");
  assert.equal(resolveOperatorLayoutMode(900, 700), "portrait_stack");

  assert.equal(
    resolveLocalizedLabel(SAMPLE_AE20_PROFILE.title, "vi"),
    "MR-AE20 Đá Kép Đồng Trục",
  );
  assert.equal(
    resolveLocalizedLabel(SAMPLE_AE20_PROFILE.title, "en"),
    "MR-AE20 Coaxial Dual-Wheel",
  );

  // Lite 2D DRO disables WebGL 3D viewport completely
  assert.equal(shouldMountWebGl3DViewport(false), true);
  assert.equal(shouldMountWebGl3DViewport(true), false);

  const openField = SAMPLE_AE20_PROFILE.parameter_groups[0].fields[0];
  const pinField = SAMPLE_AE20_PROFILE.parameter_groups[1].fields[0];
  assert.equal(isFieldEditableInOperatorHmi(openField, false), true);
  assert.equal(isFieldEditableInOperatorHmi(pinField, false), false);
  assert.equal(isFieldEditableInOperatorHmi(pinField, true), true);
});

test("M18 Weintek/MCGS Modbus address formatting & HMI Configurator overlap/bounds validation", () => {
  assert.equal(formatWeintek1Based("IEEE_FLOAT32", 400), "4x_401");
  assert.equal(formatWeintek1Based("INT32", 402), "4x_403");
  assert.equal(formatWeintek1Based("COIL", 100), "0x_101");
  assert.equal(formatMcgs1Based("IEEE_FLOAT32", 400), "400401");
  assert.equal(formatMcgs1Based("COIL", 100), "000101");

  const validCheck = validateOperatorHmiDraft(SAMPLE_AE20_PROFILE);
  assert.equal(validCheck.valid, true);
  assert.deepEqual(validCheck.errors, []);

  // Overlapping 2-word holding register: 400 ([400,401]) vs 401 ([401,402])
  const overlapDraft: OperatorHmiProfileDTO = structuredClone(SAMPLE_AE20_PROFILE);
  overlapDraft.parameter_groups[0].fields[1].modbus_register = {
    register_type: "INT32",
    address: 401,
    description: "overlap",
  };
  const overlapRes = validateOperatorHmiDraft(overlapDraft);
  assert.equal(overlapRes.valid, false);
  assert.ok(overlapRes.errors.some((e) => /overlap|trùng/i.test(e)));

  // Reserved system register (IEEE20)
  const reservedDraft: OperatorHmiProfileDTO = structuredClone(SAMPLE_AE20_PROFILE);
  reservedDraft.parameter_groups[0].fields[0].modbus_register = {
    register_type: "IEEE_FLOAT32",
    address: 20,
    description: "reserved",
  };
  const reservedRes = validateOperatorHmiDraft(reservedDraft);
  assert.equal(reservedRes.valid, false);

  // Invalid min > max
  const badBoundsDraft: OperatorHmiProfileDTO = structuredClone(SAMPLE_AE20_PROFILE);
  badBoundsDraft.parameter_groups[0].fields[0].min_value = 25.0;
  badBoundsDraft.parameter_groups[0].fields[0].max_value = 10.0;
  const boundsRes = validateOperatorHmiDraft(badBoundsDraft);
  assert.equal(boundsRes.valid, false);
});

test("M18 preset application, panme wear preview, CAM synthesis mapping, Air-Cut offsets & artifact URLs", () => {
  const initVals = extractInitialHmiValues(SAMPLE_AE20_PROFILE);
  assert.equal(initVals.diameter_mm, 10.0);
  assert.equal(initVals.wheel1_measured_diameter_mm, 120.0);

  const afterPreset = applyQuickPresetToValues(
    initVals,
    SAMPLE_AE20_PROFILE.quick_presets[1],
  );
  assert.equal(afterPreset.diameter_mm, 16.0);
  assert.equal(afterPreset.flute_mode, "4_unequal_85_95");
  assert.equal(afterPreset.wheel1_measured_diameter_mm, 120.0);

  const panme = computeDualWheelMicrometerPreview({
    wheel1MeasuredDiameterMm: 119.4,
    wheel2MeasuredDiameterMm: 124.2,
    wheel2MeasuredWidthMm: 10.0,
    spacerMeasuredWidthMm: 4.5,
  });
  assert.ok(Math.abs(panme.wheel1WearMm - 0.3) < 1e-6);
  assert.ok(Math.abs(panme.wheel2WearMm - 0.4) < 1e-6);
  assert.ok(Math.abs(panme.wheel1EffectiveRadiusMm - 59.7) < 1e-6);
  assert.ok(Math.abs(panme.wheel2EffectiveRadiusMm - 62.1) < 1e-6);

  const camDispatch = buildOperatorCamRequestForGrinder(
    "mr_ae20_dualwheel_grinder",
    {
      ...afterPreset,
      cycle_mode: "complete_single_setup_regrind",
      include_corner_chamfer: true,
      chamfer_width_mm: 0.4,
      chamfer_angle_deg: 45.0,
      wheel1_measured_diameter_mm: 119.4,
      wheel2_measured_diameter_mm: 124.2,
    },
    "16mm_4flute_heavy",
  );
  assert.equal(camDispatch.endpointKind, "mr_ae20_dualwheel");
  assert.equal(camDispatch.request.cycle_mode, "complete_single_setup_regrind");
  assert.equal(camDispatch.request.include_corner_chamfer, true);
  assert.deepEqual(camDispatch.request.flute_c_angles_deg, [0, 85, 180, 265]);

  // Soft-limit-aware Air-Cut defaults
  const efAir = resolveRecommendedAirCutOffsets(
    SAMPLE_AE20_PROFILE,
    "endface_only",
  );
  assert.equal(efAir.airCutZOffsetMm, 15.0);
  assert.equal(efAir.airCutXRetractMm, 20.0);

  const helAir = resolveRecommendedAirCutOffsets(
    SAMPLE_AE20_PROFILE,
    "complete_single_setup_regrind",
  );
  assert.equal(helAir.airCutZOffsetMm, 0.0);
  assert.equal(helAir.airCutXRetractMm, 55.0);

  assert.equal(
    buildOperatorRegisterMapUrl("mr_ae20_dualwheel_grinder", "csv"),
    "/api/machines/mr_ae20_dualwheel_grinder/operator-hmi/register-map/csv",
  );
  assert.equal(
    buildCommissioningArtifactUrl("mr_ae20_dualwheel_grinder", "bas"),
    "/api/machines/mr_ae20_dualwheel_grinder/commissioning/latest/bas",
  );
});

test("M18 4-axis & 5-axis grinder diameter/wheel CAM dispatch, zero-safe Air-Cut offset parser & React SSR DOM tree", () => {
  // 1. 4-axis grinder must propagate custom diameter_mm + calibrated wheel_recipe_id (never hardcode Ø10 or null wheel!)
  const dispatch4AxSmall = buildOperatorCamRequestForGrinder(
    "mr_ae20_4axis_grinder",
    {
      diameter_mm: 4.0,
      cycle_mode: "endface",
      primary_clearance_deg: 10.0,
      secondary_clearance_deg: 22.0,
      wheel_wear_mm: 0.25,
    },
    "6mm_2flute",
  );
  assert.equal(dispatch4AxSmall.endpointKind, "endface_4axis");
  assert.equal(dispatch4AxSmall.request.tool_recipe?.diameter_mm, 4.0);
  assert.equal(
    dispatch4AxSmall.request.wheel_recipe_id,
    "11V9_Cup_Diamond_100x8_D220",
  );

  const dispatch4AxStd = buildOperatorCamRequestForGrinder(
    "mr_ae20_4axis_grinder",
    {
      diameter_mm: 12.0,
      cycle_mode: "helical_od_gash",
      primary_clearance_deg: 8.5,
      secondary_clearance_deg: 20.0,
    },
    "12mm_4flute_long",
  );
  assert.equal(dispatch4AxStd.endpointKind, "helical_4axis");
  assert.equal(dispatch4AxStd.request.tool_recipe?.diameter_mm, 12.0);
  assert.equal(
    dispatch4AxStd.request.wheel_recipe_id,
    "12V9_Dish_Diamond_125x10_D150",
  );

  // 2. 5-axis grinder must propagate Ø6 Ball-Nose & Ø8 Corner-Radius tool_recipe diameters accurately
  const dispatch5AxBall6 = buildOperatorCamRequestForGrinder(
    "custom_5axis_xyzbc_grinder",
    {
      diameter_mm: 6.0,
      cycle_mode: "ball_nose",
      helix_angle_deg: 30.0,
    },
    "6mm_2flute",
  );
  assert.equal(dispatch5AxBall6.endpointKind, "ballnose_5axis");
  assert.equal(dispatch5AxBall6.request.tool_recipe?.diameter_mm, 6.0);

  const dispatch5AxMulti12 = buildOperatorCamRequestForGrinder(
    "custom_5axis_xyzbc_grinder",
    {
      diameter_mm: 12.0,
      cycle_mode: "complete_tool_multiwheel",
      helix_angle_deg: 35.0,
    },
    "12mm_4flute_long",
  );
  assert.equal(dispatch5AxMulti12.endpointKind, "fluting_5axis");
  assert.equal(dispatch5AxMulti12.request.tool_recipe?.diameter_mm, 12.0);

  // 3. Zero-preserving Air-Cut offset parser (0 must NEVER coerce to 20.0!)
  assert.equal(parseAirCutOffsetOrFallback("0", 20.0), 0.0);
  assert.equal(parseAirCutOffsetOrFallback("0.0", 20.0), 0.0);
  assert.equal(parseAirCutOffsetOrFallback("15.5", 20.0), 15.5);
  assert.equal(parseAirCutOffsetOrFallback("", 20.0), 20.0);

  // 4. Commissioning download artifact resolver must include air_cut_pvt when has_pvt_package=true
  const sampleCommResp: GenerateCommissioningResponseDTO = {
    machine_id: "mr_ae20_dualwheel_grinder",
    review_only: 1,
    allow_live_hardware: false,
    commissioning_pack: {
      machine_id: "mr_ae20_dualwheel_grinder",
      controller_family: "SMC604-BAS",
      program_name: "mr_ae20_dualwheel_grinder_commissioning_selftest",
      review_only: 1,
      allow_live_hardware: false,
      hardware_connected: false,
      tested_sensor_pins: ["IN20", "IN21"],
      tested_axes: ["X", "Y", "Z", "C"],
      static_audit_pass: true,
      sdk_export_count: 1014,
      basic_sha256: "abc",
      sil_qualification_status: "SIL_SIMULATED_PASS",
      sensor_idle_and_tap_pass: true,
      stuck_and_inverted_polarity_detected: true,
      axis_jog_and_return_pass: true,
      max_return_position_residual: 0,
    },
    air_cut_summary: {
      machine_id: "mr_ae20_dualwheel_grinder",
      program_name: "ae20_aircut",
      review_only: 1,
      allow_live_hardware: false,
      air_cut_z_offset_mm: 0,
      air_cut_x_retract_mm: 55,
      force_spindle_off: true,
      soft_limits_pass: true,
      critical_collision_count: 0,
      workpiece_contact_count: 0,
      collet_collision_count: 0,
      setter_collision_count: 0,
      min_clearance_mm: 18.5,
      total_frames: 40,
      has_basic_package: false,
      has_pvt_package: true,
    },
  };
  assert.deepEqual(listCommissioningDownloadArtifacts(sampleCommResp), [
    "bas",
    "checklist_md",
    "checklist_json",
    "air_cut_nc",
    "air_cut_bas",
    "air_cut_pvt",
  ]);
});
