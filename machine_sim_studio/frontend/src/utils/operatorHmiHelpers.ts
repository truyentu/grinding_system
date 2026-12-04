/**
 * Pure Helpers for M18 Configurable Multi-Machine Shop-Floor Operator Touch HMI:
 * - `?mode=operator&machine=...` kiosk URL launch parser (keeps `?embed=true` 100% separate & untouched)
 * - Responsive landscape split vs portrait stack (`768x1366`) layout resolver
 * - Bilingual `VI <-> EN` text resolution, `Lite 2D DRO` WebGL suppression & `PIN` gating
 * - Client-side `OperatorHmiProfile` configurator validation (non-overlapping Modbus/IEEE registers & bounds)
 * - Weintek (`4x_`/`0x_`) & MCGS (`4xxxxx`/`0xxxxx`) address formatters
 * - Micrometer (`panme`) Dual-Wheel wear calculator & M17 CAM / Air-Cut / Commissioning request builders
 */

import type {
  CommissioningArtifactKind,
  GenerateCommissioningResponseDTO,
  GrinderCamSynthesizeRequestDTO,
  HmiModbusRegisterType,
  HmiParameterFieldDTO,
  HmiQuickPresetDTO,
  HmiScalarValue,
  LocalizedLabelDTO,
  OperatorHmiLanguage,
  OperatorHmiProfileDTO,
  OperatorLayoutMode,
  OperatorRegisterMapFormat,
  SimStateFrame,
  StudioMode,
} from "../types/sim.ts";
import { isSafeMachineId } from "./embedBridge.ts";

export interface OperatorLaunchConfig {
  initialStudioMode: StudioMode;
  machine: string | null;
  language: OperatorHmiLanguage | null;
  lite2d: boolean | null;
}

const RESERVED_HOLDING_RANGES: ReadonlyArray<readonly [number, number, string]> = [
  [0, 60, "SMC604/606-BAS Protocol v1 (REG0..1, IEEE20..56) / SMC606-IEC DWS[0]"],
  [200, 220, "SMC604/606-BAS Protocol v1 Handshake (REG200..210)"],
  [30000, 30060, "SMC606-IEC Bridge DR[0..15] & ENC5 (30000..30060)"],
];

const RESERVED_COIL_RANGES: ReadonlyArray<readonly [number, number, string]> = [
  [0, 31, "SMC604/606-BAS BIT0 & SMC606-IEC Virtual Coils M0..M15 (0..31)"],
];

export function parseOperatorLaunchParams(search: string): OperatorLaunchConfig {
  const normalized = search.startsWith("?") ? search.slice(1) : search;
  const params = new URLSearchParams(normalized);

  const rawMode = (params.get("mode") ?? "").trim().toLowerCase();
  const initialStudioMode: StudioMode =
    rawMode === "operator"
      ? "operator"
      : rawMode === "builder"
        ? "builder"
        : "simulation";

  const rawMachine = params.get("machine");
  const trimmedMachine = rawMachine ? rawMachine.trim() : null;
  const machine =
    trimmedMachine && isSafeMachineId(trimmedMachine) ? trimmedMachine : null;

  const rawLang = (params.get("lang") ?? "").trim().toLowerCase();
  const language: OperatorHmiLanguage | null =
    rawLang === "vi" || rawLang === "en" ? rawLang : null;

  const rawLite = (params.get("lite2d") ?? "").trim().toLowerCase();
  const lite2d: boolean | null =
    rawLite === "true" || rawLite === "1"
      ? true
      : rawLite === "false" || rawLite === "0"
        ? false
        : null;

  return {
    initialStudioMode,
    machine,
    language,
    lite2d,
  };
}

export function resolveOperatorLayoutMode(
  widthPx: number,
  heightPx: number,
): OperatorLayoutMode {
  if (!Number.isFinite(widthPx) || !Number.isFinite(heightPx)) {
    return "landscape_split";
  }
  if (heightPx > widthPx || widthPx < 1024) {
    return "portrait_stack";
  }
  return "landscape_split";
}

export function resolveLocalizedLabel(
  label: LocalizedLabelDTO,
  lang: OperatorHmiLanguage,
): string {
  return lang === "en" ? label.label_en : label.label_vi;
}

export function shouldMountWebGl3DViewport(lite2dMode: boolean): boolean {
  return !lite2dMode;
}

export function isFieldEditableInOperatorHmi(
  field: Pick<HmiParameterFieldDTO, "requires_pin">,
  pinUnlocked: boolean,
): boolean {
  if (!field.requires_pin) return true;
  return Boolean(pinUnlocked);
}

export function modbusWordSpanForType(regType: HmiModbusRegisterType): number {
  return regType === "IEEE_FLOAT32" || regType === "INT32" ? 2 : 1;
}

export function formatWeintek1Based(
  regType: HmiModbusRegisterType,
  wireAddress0Based: number,
): string {
  const addr = Math.max(0, Math.trunc(wireAddress0Based)) + 1;
  return regType === "COIL" ? `0x_${addr}` : `4x_${addr}`;
}

export function formatMcgs1Based(
  regType: HmiModbusRegisterType,
  wireAddress0Based: number,
): string {
  const addr = Math.max(0, Math.trunc(wireAddress0Based)) + 1;
  const padded = String(addr).padStart(5, "0");
  return regType === "COIL" ? `0${padded}` : `4${padded}`;
}

export interface HmiDraftValidationResult {
  valid: boolean;
  errors: string[];
}

export function validateOperatorHmiDraft(
  profile: OperatorHmiProfileDTO,
): HmiDraftValidationResult {
  const errors: string[] = [];
  const fieldsById = new Map<string, HmiParameterFieldDTO>();
  const holdingIntervals: Array<{ lo: number; hi: number; fieldId: string }> = [];
  const coilMap = new Map<number, string>();

  for (const grp of profile.parameter_groups) {
    if (!grp.label.label_vi.trim() || !grp.label.label_en.trim()) {
      errors.push(`Group '${grp.group_id}' requires both VI and EN labels.`);
    }
    for (const fld of grp.fields) {
      if (fieldsById.has(fld.field_id)) {
        errors.push(`Duplicate field_id '${fld.field_id}'.`);
      }
      fieldsById.set(fld.field_id, fld);

      if (!fld.label.label_vi.trim() || !fld.label.label_en.trim()) {
        errors.push(`Field '${fld.field_id}' requires both VI and EN labels.`);
      }

      if (fld.field_type === "number") {
        const lo = fld.min_value;
        const hi = fld.max_value;
        const def = Number(fld.default_value);
        if (
          typeof lo !== "number" ||
          typeof hi !== "number" ||
          !Number.isFinite(lo) ||
          !Number.isFinite(hi) ||
          lo > hi
        ) {
          errors.push(
            `Field '${fld.field_id}' has invalid min/max bounds (${String(lo)} .. ${String(hi)}).`,
          );
        } else if (!Number.isFinite(def) || def < lo - 1e-9 || def > hi + 1e-9) {
          errors.push(
            `Field '${fld.field_id}' default value (${String(fld.default_value)}) is outside [${lo}, ${hi}].`,
          );
        }
        if (
          fld.step !== undefined &&
          fld.step !== null &&
          (!Number.isFinite(fld.step) || fld.step <= 0)
        ) {
          errors.push(`Field '${fld.field_id}' step must be > 0.`);
        }
      }

      const mb = fld.modbus_register;
      if (mb) {
        const addr = Math.trunc(mb.address);
        if (!Number.isFinite(mb.address) || addr < 0 || addr > 65535) {
          errors.push(
            `Field '${fld.field_id}' Modbus address ${String(mb.address)} out of [0..65535].`,
          );
        } else if (mb.register_type === "COIL") {
          for (const [rLo, rHi, reason] of RESERVED_COIL_RANGES) {
            if (addr >= rLo && addr <= rHi) {
              errors.push(
                `Field '${fld.field_id}' COIL ${addr} overlaps reserved range [${rLo}..${rHi}] (${reason}).`,
              );
            }
          }
          const prev = coilMap.get(addr);
          if (prev) {
            errors.push(
              `Modbus COIL address ${addr} overlap/trùng between '${prev}' and '${fld.field_id}'.`,
            );
          } else {
            coilMap.set(addr, fld.field_id);
          }
        } else {
          const span = modbusWordSpanForType(mb.register_type);
          const lo = addr;
          const hi = addr + span - 1;
          if (hi > 65535) {
            errors.push(
              `Field '${fld.field_id}' 2-word register at ${addr} exceeds 65534.`,
            );
          }
          for (const [rLo, rHi, reason] of RESERVED_HOLDING_RANGES) {
            if (!(hi < rLo || lo > rHi)) {
              errors.push(
                `Field '${fld.field_id}' [${lo}..${hi}] overlaps reserved range [${rLo}..${rHi}] (${reason}).`,
              );
            }
          }
          for (const prev of holdingIntervals) {
            if (!(hi < prev.lo || lo > prev.hi)) {
              errors.push(
                `Modbus holding register overlap/trùng: '${fld.field_id}' [${lo}..${hi}] vs '${prev.fieldId}' [${prev.lo}..${prev.hi}].`,
              );
            }
          }
          holdingIntervals.push({ lo, hi, fieldId: fld.field_id });
        }
      }
    }
  }

  for (const preset of profile.quick_presets) {
    if (!preset.label.label_vi.trim() || !preset.label.label_en.trim()) {
      errors.push(`Preset '${preset.preset_id}' requires both VI and EN labels.`);
    }
    for (const [fid, val] of Object.entries(preset.parameter_overrides)) {
      const target = fieldsById.get(fid);
      if (!target) {
        errors.push(`Preset '${preset.preset_id}' references unknown field '${fid}'.`);
        continue;
      }
      if (
        target.field_type === "number" &&
        typeof target.min_value === "number" &&
        typeof target.max_value === "number"
      ) {
        const num = Number(val);
        if (!Number.isFinite(num) || num < target.min_value - 1e-9 || num > target.max_value + 1e-9) {
          errors.push(
            `Preset '${preset.preset_id}' value ${String(val)} for '${fid}' outside [${target.min_value}, ${target.max_value}].`,
          );
        }
      }
    }
  }

  return { valid: errors.length === 0, errors };
}

export function extractInitialHmiValues(
  profile: OperatorHmiProfileDTO,
): Record<string, HmiScalarValue> {
  const out: Record<string, HmiScalarValue> = {};
  for (const grp of profile.parameter_groups) {
    for (const fld of grp.fields) {
      out[fld.field_id] = fld.default_value;
    }
  }
  return out;
}

export function applyQuickPresetToValues(
  currentValues: Record<string, HmiScalarValue>,
  preset: Pick<HmiQuickPresetDTO, "parameter_overrides">,
): Record<string, HmiScalarValue> {
  return {
    ...currentValues,
    ...preset.parameter_overrides,
  };
}

export interface DualWheelMicrometerPreview {
  wheel1WearMm: number;
  wheel2WearMm: number;
  wheel1EffectiveRadiusMm: number;
  wheel2EffectiveRadiusMm: number;
  wheel2WidthMm: number;
  spacerWidthMm: number;
}

export function computeDualWheelMicrometerPreview(input: {
  wheel1MeasuredDiameterMm: number;
  wheel2MeasuredDiameterMm: number;
  wheel2MeasuredWidthMm: number;
  spacerMeasuredWidthMm: number;
  wheel1NominalDiameterMm?: number;
  wheel2NominalDiameterMm?: number;
}): DualWheelMicrometerPreview {
  const w1Nom = Math.max(
    input.wheel1NominalDiameterMm ?? 120.0,
    input.wheel1MeasuredDiameterMm,
  );
  const w2Nom = Math.max(
    input.wheel2NominalDiameterMm ?? 125.0,
    input.wheel2MeasuredDiameterMm,
  );
  const wheel1WearMm =
    Math.round(Math.max(0, 0.5 * (w1Nom - input.wheel1MeasuredDiameterMm)) * 1e6) /
    1e6;
  const wheel2WearMm =
    Math.round(Math.max(0, 0.5 * (w2Nom - input.wheel2MeasuredDiameterMm)) * 1e6) /
    1e6;
  return {
    wheel1WearMm,
    wheel2WearMm,
    wheel1EffectiveRadiusMm: Math.round((0.5 * w1Nom - wheel1WearMm) * 1e6) / 1e6,
    wheel2EffectiveRadiusMm: Math.round((0.5 * w2Nom - wheel2WearMm) * 1e6) / 1e6,
    wheel2WidthMm: input.wheel2MeasuredWidthMm,
    spacerWidthMm: input.spacerMeasuredWidthMm,
  };
}

export type OperatorGrinderEndpointKind =
  | "mr_ae20_dualwheel"
  | "helical_4axis"
  | "endface_4axis"
  | "ballnose_5axis"
  | "fluting_5axis";

export interface OperatorCamDispatchSpec {
  endpointKind: OperatorGrinderEndpointKind;
  request: GrinderCamSynthesizeRequestDTO;
}

export function buildOperatorCamRequestForGrinder(
  machineId: string,
  values: Record<string, HmiScalarValue>,
  selectedToolRecipeId?: string | null,
): OperatorCamDispatchSpec {
  const diam = Math.max(2, Math.min(32, Number(values.diameter_mm ?? 10)));
  const roughStock = Math.max(0, Number(values.rough_stock_mm ?? 0.08));
  const roughPasses = Math.max(0, Math.trunc(Number(values.rough_passes ?? 1)));
  const finishPasses = Math.max(1, Math.trunc(Number(values.finish_passes ?? 1)));
  const sparkPasses = Math.max(0, Math.trunc(Number(values.spark_out_passes ?? 1)));
  const cutFeed = Math.max(20, Number(values.cut_feed_mm_min ?? 220));
  const helix = Number(values.helix_angle_deg ?? 35);

  const fluteMode = String(values.flute_mode ?? "4_equal");
  const fluteModeTable: Record<string, number[]> = {
    "2_equal": [0, 180],
    "2_unequal": [0, 172],
    "3_equal": [0, 120, 240],
    "3_unequal": [0, 115, 235],
    "4_equal": [0, 90, 180, 270],
    "4_unequal_85_95": [0, 85, 180, 265],
    "5_equal": [0, 72, 144, 216, 288],
    "5_unequal": [0, 68, 140, 214, 286],
    "6_equal": [0, 60, 120, 180, 240, 300],
    "6_unequal": [0, 56, 120, 176, 240, 296],
  };
  const fluteAngles = fluteModeTable[fluteMode] ?? [0, 90, 180, 270];

  if (machineId === "mr_ae20_dualwheel_grinder") {
    const rawSub = String(values.cycle_mode ?? "endface_only");
    const cycleMode =
      rawSub === "endface_only" ||
      rawSub === "helical_od_only" ||
      rawSub === "complete_single_setup_regrind"
        ? rawSub
        : "endface_only";

    const panme = computeDualWheelMicrometerPreview({
      wheel1MeasuredDiameterMm: Number(values.wheel1_measured_diameter_mm ?? 120.0),
      wheel2MeasuredDiameterMm: Number(values.wheel2_measured_diameter_mm ?? 125.0),
      wheel2MeasuredWidthMm: Number(values.wheel2_measured_width_mm ?? 10.0),
      spacerMeasuredWidthMm: Number(values.spacer_measured_width_mm ?? 4.5),
    });
    const minStickout = cycleMode === "endface_only" ? 38.0 : 58.0;
    const defaultStickout = Math.max(
      minStickout,
      Math.min(85.0, Math.round((34 + 2.4 * diam) * 100) / 100),
    );
    const stickout = Number(values.stickout_mm ?? defaultStickout);
    const landRatio = fluteAngles.length >= 5 ? 0.082 : 0.095;
    const landCap = fluteAngles.length >= 5 ? 0.95 : 1.15;
    const defaultLandWidthMm =
      Math.round(Math.max(0.42, Math.min(landCap, landRatio * diam)) * 10000) /
      10000;
    const defaultSecClearanceDeg =
      diam >= 16.0 && fluteAngles.length >= 4 ? 18.0 : 20.0;

    return {
      endpointKind: "mr_ae20_dualwheel",
      request: {
        tool_recipe_id: selectedToolRecipeId ?? "10mm_4flute_standard",
        tool_recipe: {
          recipe_id: `hmi_ae20_d${Math.round(diam * 10)}`,
          name: `HMI MR-AE20 Ø${diam}mm`,
          diameter_mm: diam,
          num_flutes: fluteAngles.length,
          flute_c_angles_deg: fluteAngles,
          helix_angle_deg: Number.isFinite(helix) ? helix : 35,
          stickout_mm: stickout,
          flute_length_mm: Math.min(22, Math.max(12, 1.6 * diam)),
          overall_length_mm: Math.max(75, stickout + 22),
          shank_diameter_mm: diam,
          primary_clearance_deg: Number(values.primary_clearance_deg ?? 8.0),
          secondary_clearance_deg: Number(
            values.secondary_clearance_deg ?? defaultSecClearanceDeg,
          ),
          primary_land_width_mm: Number(
            values.primary_land_width_mm ?? defaultLandWidthMm,
          ),
        },
        flute_c_angles_deg: fluteAngles,
        helix_angle_deg: Number.isFinite(helix) ? helix : 35,
        cycle_mode: cycleMode,
        faceoff_stock_mm: Math.max(0, Number(values.faceoff_stock_mm ?? 0.10)),
        verify_all_flutes_integrity: Boolean(
          values.verify_all_flutes_integrity ?? false,
        ),
        include_corner_chamfer:
          Boolean(values.include_corner_chamfer ?? false) &&
          cycleMode === "complete_single_setup_regrind",
        chamfer_width_mm: Number(values.chamfer_width_mm ?? 0.35),
        chamfer_angle_deg: Number(values.chamfer_angle_deg ?? 45.0),
        stickout_offset_mm: Number(values.stickout_offset_mm ?? 0.0),
        setter_offset_xyz_mm: [
          Number(values.setter_offset_x_mm ?? 0.0),
          Number(values.setter_offset_y_mm ?? 0.0),
          Number(values.setter_offset_z_mm ?? 0.0),
        ],
        pocket_x_approach_clearance_mm: Math.max(
          0.5,
          Number(values.pocket_x_approach_clearance_mm ?? 3.5),
        ),
        max_search_distance_mm: Math.max(
          0.5,
          Number(values.max_search_distance_mm ?? 8.0),
        ),
        probe_fast_feed_mm_min: Math.max(
          20.0,
          Number(values.probe_fast_feed_mm_min ?? 480.0),
        ),
        probe_latch_feed_mm_min: Math.max(
          5.0,
          Number(values.probe_latch_feed_mm_min ?? 60.0),
        ),
        wheel1_wear_mm: panme.wheel1WearMm,
        wheel2_wear_mm: panme.wheel2WearMm,
        wheel2_width_mm: panme.wheel2WidthMm,
        dressing_calibration: {
          wheel1_nominal_diameter_mm: Math.max(
            120.0,
            Number(values.wheel1_measured_diameter_mm ?? 120.0),
          ),
          wheel2_nominal_diameter_mm: Math.max(
            125.0,
            Number(values.wheel2_measured_diameter_mm ?? 125.0),
          ),
          wheel1_radial_dress_mm: panme.wheel1WearMm,
          wheel2_radial_dress_mm: panme.wheel2WearMm,
          wheel2_width_mm: panme.wheel2WidthMm,
          wheel1_bevel_angle_deg: Number(values.wheel1_bevel_angle_deg ?? 44.53),
          spacer_width_mm: panme.spacerWidthMm,
        },
        rough_stock_mm: roughStock,
        rough_passes: roughPasses,
        finish_passes: finishPasses,
        spark_out_passes: sparkPasses,
        cut_feed_mm_min: cutFeed,
        sync_to_session: true,
        include_pvt_package: cycleMode !== "endface_only",
        include_smc600_package: cycleMode === "endface_only",
        allow_live_hardware: false,
      },
    };
  }

  if (machineId === "custom_5axis_xyzbc_grinder") {
    const mode5 = String(values.cycle_mode ?? "ball_nose");
    const safeHelix5 = Number.isFinite(helix) ? helix : 35;
    const flutes5 = diam <= 6.5 ? [0, 120, 240] : [0, 90, 180, 270];
    const wheel5Ball =
      diam <= 6.5
        ? "11V9_Cup_Diamond_100x8_D220"
        : diam >= 18.0
          ? "1A1_Diamond_125x15_D150"
          : "12V9_Dish_Diamond_125x10_D150";
    const customTool5 = {
      recipe_id: `hmi_5ax_d${Math.round(diam * 10)}`,
      name: `HMI 5-Axis Ø${diam}mm`,
      diameter_mm: diam,
      num_flutes: flutes5.length,
      flute_c_angles_deg: flutes5,
      helix_angle_deg: safeHelix5,
      stickout_mm: Math.max(28, Math.round((20 + 2.0 * diam) * 100) / 100),
      flute_length_mm: Math.min(22, Math.max(9, 1.45 * diam)),
      overall_length_mm: Math.max(55, 42 + 2.5 * diam),
      shank_diameter_mm: diam,
      primary_clearance_deg: 9.0,
      secondary_clearance_deg: 20.0,
      primary_land_width_mm:
        Math.round(Math.max(0.42, Math.min(1.15, 0.085 * diam)) * 1000) / 1000,
    };
    if (mode5 === "fluting_from_solid" || mode5 === "complete_tool_multiwheel") {
      return {
        endpointKind: "fluting_5axis",
        request: {
          tool_recipe_id: selectedToolRecipeId ?? "10mm_4flute_standard",
          tool_recipe: customTool5,
          cycle_mode: mode5,
          helix_angle_deg: safeHelix5,
          target_radial_rake_deg: Number(values.target_radial_rake_deg ?? 10.0),
          wheel_recipe_id: "1A1_Diamond_125x15_D150",
          relief_wheel_recipe_id: "12V9_Dish_Diamond_125x10_D150",
          wheel_wear_mm: Number(values.wheel_wear_mm ?? 0.0),
          relief_wheel_wear_mm: Number(values.relief_wheel_wear_mm ?? 0.0),
          rough_passes: roughPasses,
          finish_passes: finishPasses,
          cut_feed_mm_min: cutFeed,
          sync_to_session: true,
          include_pvt_package: true,
          allow_live_hardware: false,
        },
      };
    }
    return {
      endpointKind: "ballnose_5axis",
      request: {
        tool_recipe_id: selectedToolRecipeId ?? "10mm_4flute_standard",
        tool_recipe: customTool5,
        cycle_mode: mode5 === "corner_radius" ? "corner_radius" : "ball_nose",
        corner_radius_mm:
          mode5 === "corner_radius"
            ? Number(values.corner_radius_mm ?? 1.5)
            : null,
        include_ball_gash: Boolean(values.include_ball_gash ?? true),
        helix_angle_deg: safeHelix5,
        wheel_recipe_id: wheel5Ball,
        wheel_wear_mm: Number(values.wheel_wear_mm ?? 0.0),
        rough_passes: roughPasses,
        finish_passes: finishPasses,
        cut_feed_mm_min: cutFeed,
        sync_to_session: true,
        include_pvt_package: true,
        allow_live_hardware: false,
      },
    };
  }

  // mr_ae20_4axis_grinder / generic 4-axis grinder
  const mode4 = String(values.cycle_mode ?? "endface");
  const prim4 = Number(
    values.primary_clearance_deg ?? (diam <= 5.5 ? 10.0 : 8.5),
  );
  const sec4 = Number(
    values.secondary_clearance_deg ?? (diam <= 5.5 ? 22.0 : 20.0),
  );
  const wheel4 =
    diam <= 5.5
      ? "11V9_Cup_Diamond_100x8_D220"
      : diam >= 18.0
        ? "1A1_Diamond_125x15_D150"
        : "12V9_Dish_Diamond_125x10_D150";
  const flutes4 = diam <= 5.5 ? [0, 120, 240] : [0, 90, 180, 270];
  const customTool4 = {
    recipe_id: `hmi_4ax_d${Math.round(diam * 10)}`,
    name: `HMI 4-Axis Ø${diam}mm`,
    diameter_mm: diam,
    num_flutes: flutes4.length,
    flute_c_angles_deg: flutes4,
    helix_angle_deg: diam <= 5.5 ? 25.0 : 35.0,
    stickout_mm: Math.max(28.5, Math.round((22 + 1.4 * diam) * 100) / 100),
    flute_length_mm: Math.min(22, Math.max(10, 1.5 * diam)),
    overall_length_mm: Math.max(55, 40 + 2.8 * diam),
    shank_diameter_mm: diam,
    primary_clearance_deg: prim4,
    secondary_clearance_deg: sec4,
    primary_land_width_mm:
      Math.round(Math.max(0.4, Math.min(1.2, 0.095 * diam)) * 1000) / 1000,
  };
  if (mode4 === "endface") {
    return {
      endpointKind: "endface_4axis",
      request: {
        tool_recipe_id: selectedToolRecipeId ?? "10mm_4flute_standard",
        tool_recipe: customTool4,
        wheel_recipe_id: wheel4,
        wheel_wear_mm: Number(values.wheel_wear_mm ?? 0.0),
        rough_stock_mm: roughStock,
        rough_passes: roughPasses,
        finish_passes: finishPasses,
        cut_feed_mm_min: cutFeed,
        include_setter_probe: Boolean(values.include_setter_probe ?? true),
        sync_to_session: true,
        include_smc600_package: true,
        allow_live_hardware: false,
      },
    };
  }
  return {
    endpointKind: "helical_4axis",
    request: {
      tool_recipe_id: selectedToolRecipeId ?? "10mm_4flute_standard",
      tool_recipe: customTool4,
      wheel_recipe_id: wheel4,
      cycle_mode: "helical_od_gash",
      wheel_wear_mm: Number(values.wheel_wear_mm ?? 0.0),
      rough_stock_mm: roughStock,
      rough_passes: roughPasses,
      finish_passes: finishPasses,
      cut_feed_mm_min: cutFeed,
      include_setter_probe: Boolean(values.include_setter_probe ?? true),
      sync_to_session: true,
      include_pvt_package: true,
      allow_live_hardware: false,
    },
  };
}

export function parseAirCutOffsetOrFallback(
  rawInput: string,
  fallbackMm: number,
): number {
  const trimmed = rawInput.trim();
  if (!trimmed) return fallbackMm;
  const parsed = Number(trimmed);
  return Number.isFinite(parsed) ? parsed : fallbackMm;
}

export function listCommissioningDownloadArtifacts(
  resp: GenerateCommissioningResponseDTO,
): CommissioningArtifactKind[] {
  const out: CommissioningArtifactKind[] = [
    "bas",
    "checklist_md",
    "checklist_json",
  ];
  if (resp.air_cut_summary) {
    out.push("air_cut_nc", "air_cut_bas");
    if (resp.air_cut_summary.has_pvt_package) {
      out.push("air_cut_pvt");
    }
  }
  return out;
}

export function resolveRecommendedAirCutOffsets(
  profile: Pick<
    OperatorHmiProfileDTO,
    "machine_id" | "default_air_cut_z_offset_mm" | "default_air_cut_x_retract_mm"
  >,
  activeCycleMode?: string,
): { airCutZOffsetMm: number; airCutXRetractMm: number } {
  // On mr_ae20_dualwheel_grinder helical OD modes, J_Z safe crown clearance sits near +74mm (J_Z max=+77.5mm)
  // and x_od_park sits within [-94.5mm, -75.5mm] (J_X min=-150mm), so safe Air-Cut uses pure -X axial retract (+55mm)!
  if (
    profile.machine_id === "mr_ae20_dualwheel_grinder" &&
    activeCycleMode &&
    activeCycleMode !== "endface_only"
  ) {
    return { airCutZOffsetMm: 0.0, airCutXRetractMm: 55.0 };
  }
  return {
    airCutZOffsetMm: profile.default_air_cut_z_offset_mm,
    airCutXRetractMm: profile.default_air_cut_x_retract_mm,
  };
}

export function buildOperatorRegisterMapUrl(
  machineId: string,
  format: OperatorRegisterMapFormat,
): string {
  return `/api/machines/${encodeURIComponent(machineId)}/operator-hmi/register-map/${format}`;
}

export function buildCommissioningArtifactUrl(
  machineId: string,
  kind: CommissioningArtifactKind,
): string {
  return `/api/machines/${encodeURIComponent(machineId)}/commissioning/latest/${kind}`;
}

/**
 * Render bullet mask for numeric Engineer PIN fields using `type="text"` instead of
 * `type="password"` so browser password managers never prompt "Save password?" for kiosk PINs.
 */
export function maskPinDisplay(pin: string): string {
  return "•".repeat(pin.length);
}

/**
 * Apply an edit from a masked PIN `<input type="text">` back to the underlying numeric PIN string.
 * Preserves digits only, handles typing, backspace, middle insertion, clear, and paste cleanly.
 */
export function applyMaskedPinInputChange(
  prevPin: string,
  nextDisplayValue: string,
  maxLength = 12,
): string {
  const limit = Math.max(1, Math.trunc(maxLength));
  if (nextDisplayValue.length === 0) {
    return "";
  }

  let leadBullets = 0;
  while (
    leadBullets < nextDisplayValue.length &&
    nextDisplayValue[leadBullets] === "•"
  ) {
    leadBullets += 1;
  }

  // Pure bullets (e.g. Backspace or partial delete without new characters)
  if (leadBullets === nextDisplayValue.length) {
    return prevPin.slice(0, Math.min(leadBullets, prevPin.length, limit));
  }

  let trailBullets = 0;
  while (
    trailBullets < nextDisplayValue.length - leadBullets &&
    nextDisplayValue[nextDisplayValue.length - 1 - trailBullets] === "•"
  ) {
    trailBullets += 1;
  }

  const middleSlice = nextDisplayValue.slice(
    leadBullets,
    nextDisplayValue.length - trailBullets,
  );
  const insertedDigits = middleSlice.replace(/[^0-9]/g, "");

  if (leadBullets === 0 && trailBullets === 0) {
    return insertedDigits.slice(0, limit);
  }

  const prefix = prevPin.slice(0, Math.min(leadBullets, prevPin.length));
  const suffix =
    trailBullets > 0
      ? prevPin.slice(Math.max(prefix.length, prevPin.length - trailBullets))
      : "";

  return `${prefix}${insertedDigits}${suffix}`.slice(0, limit);
}

/**
 * Detect whether the active simulation frame belongs to a Safe Air-Cut Dry-Run trajectory
 * (where axes are intentionally shifted away from the wheel and probes with spindle locked OFF).
 */
export function isAirCutActiveInFrame(
  simState: Pick<SimStateFrame, "label"> | null | undefined,
): boolean {
  if (!simState || typeof simState.label !== "string") {
    return false;
  }
  const normalized = simState.label.trim().toUpperCase();
  return normalized.startsWith("AIR-CUT:") || normalized.includes("SAFE AIR-CUT");
}

function hmiScalarsMatch(a: HmiScalarValue | undefined, b: HmiScalarValue): boolean {
  if (a === undefined) return false;
  if (typeof a === "boolean" || typeof b === "boolean") {
    return a === b;
  }
  const na = Number(a);
  const nb = Number(b);
  if (Number.isFinite(na) && Number.isFinite(nb) && String(a).trim() !== "" && String(b).trim() !== "") {
    return Math.abs(na - nb) <= 1e-6;
  }
  return String(a) === String(b);
}

/**
 * Find the visible quick preset whose `parameter_overrides` all match the current HMI values
 * (preferring the most specific preset when multiple match). Returns `null` when custom values diverge.
 */
export function resolveMatchingQuickPreset(
  presets: ReadonlyArray<HmiQuickPresetDTO>,
  values: Record<string, HmiScalarValue>,
): HmiQuickPresetDTO | null {
  let best: HmiQuickPresetDTO | null = null;
  let bestKeyCount = 0;
  for (const preset of presets) {
    if (!preset.visible) continue;
    const entries = Object.entries(preset.parameter_overrides ?? {});
    if (entries.length === 0) continue;
    const allMatch = entries.every(([k, v]) => hmiScalarsMatch(values[k], v));
    if (allMatch && entries.length > bestKeyCount) {
      best = preset;
      bestKeyCount = entries.length;
    }
  }
  return best;
}

/**
 * Resolve the appropriate workspace `tool_recipe_id` for the current HMI values:
 * 1. Exact matching quick preset's `tool_recipe_id`
 * 2. Visible preset with matching `diameter_mm`
 * 3. Diameter-tier fallback (`<=6mm` -> `6mm_2flute`, `<=10mm` -> `10mm_4flute_standard`, `>10mm` -> `12mm_4flute_long`)
 */
export function resolveToolRecipeIdForHmiValues(
  presets: ReadonlyArray<HmiQuickPresetDTO>,
  values: Record<string, HmiScalarValue>,
): string | null {
  const exact = resolveMatchingQuickPreset(presets, values);
  if (exact?.tool_recipe_id) {
    return exact.tool_recipe_id;
  }
  if (values.diameter_mm !== undefined) {
    for (const preset of presets) {
      if (!preset.visible || !preset.tool_recipe_id) continue;
      const pDiam = preset.parameter_overrides?.diameter_mm;
      if (pDiam !== undefined && hmiScalarsMatch(values.diameter_mm, pDiam)) {
        return preset.tool_recipe_id;
      }
    }
    const diam = Number(values.diameter_mm);
    if (Number.isFinite(diam) && diam > 0) {
      if (diam <= 6.0) return "6mm_2flute";
      if (diam <= 10.0) return "10mm_4flute_standard";
      return "12mm_4flute_long";
    }
  }
  return null;
}
