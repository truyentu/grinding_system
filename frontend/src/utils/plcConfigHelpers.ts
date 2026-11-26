import type {
  PlcBindingKind,
  PlcBindingRuleDTO,
  PlcDataType,
} from "../types/sim.ts";

export const STANDARD_PROCESS_IO_TARGETS = [
  "spindle_on",
  "arm_probe",
  "laser_on",
  "DO_ArcStart",
  "DO_Fluid_Needle",
  "DI_BoothFan_OK",
  "freeze_z",
] as const;

export const STANDARD_SIM_FEEDBACK_TARGETS = [
  "IN20_Probe",
  "GroupStopInterlock",
  "CriticalCrash",
  "SetterOvertravel",
  "ENC5_Counts",
] as const;

export interface PlcMappingValidationResult {
  valid: boolean;
  errors: string[];
  duplicateTargets: string[];
}

export function isPlcToSimKind(kind: PlcBindingKind): boolean {
  return kind !== "sim_feedback";
}

/**
 * Convert a 0-based Modbus wire address into SMC606-IEC + 1-based HMI notation.
 */
export function formatSmc606AddressHint(
  dataType: PlcDataType,
  wireAddress: number,
  bitIndex = 0,
): string {
  if (!Number.isInteger(wireAddress) || wireAddress < 0) {
    return "Invalid wire address";
  }
  const bit = Number.isInteger(bitIndex) ? bitIndex : Math.trunc(bitIndex || 0);
  const hmiAddr = wireAddress + 1;

  switch (dataType) {
    case "COIL":
      return `M${wireAddress} (HMI 0x_${hmiAddr})`;
    case "HOLDING_BITMASK":
      return `DWS[${wireAddress}].${bit} (HMI 4x_${hmiAddr} bit ${bit})`;
    case "HOLDING_FLOAT32_BE":
    case "HOLDING_FLOAT32_CDAB":
      if (wireAddress >= 30000 && (wireAddress - 30000) % 2 === 0) {
        return `DR[${(wireAddress - 30000) / 2}] (HMI 4x_${hmiAddr})`;
      }
      return `HMI 4x_${hmiAddr}..4x_${hmiAddr + 1}`;
    case "HOLDING_INT32_BE":
      if (wireAddress >= 10000 && (wireAddress - 10000) % 2 === 0) {
        return `DDS[${(wireAddress - 10000) / 2}] (HMI 4x_${hmiAddr})`;
      }
      return `HMI 4x_${hmiAddr}..4x_${hmiAddr + 1}`;
    case "HOLDING_INT16":
    case "HOLDING_UINT16":
      return `DWS[${wireAddress}] (HMI 4x_${hmiAddr})`;
  }
}

/**
 * Preview engineering value from a raw PLC sample using rule scaling or 2-position mapping.
 */
export function computeScaledEngineeringPreview(
  rawSample: number | boolean,
  rule: Pick<
    PlcBindingRuleDTO,
    "kind" | "scale" | "offset" | "pos_when_false" | "pos_when_true"
  >,
): number | boolean {
  switch (rule.kind) {
    case "axis_position": {
      const numeric =
        typeof rawSample === "boolean"
          ? rawSample
            ? 1
            : 0
          : Number(rawSample);
      if (
        !Number.isFinite(numeric) ||
        !Number.isFinite(rule.scale) ||
        !Number.isFinite(rule.offset)
      ) {
        return 0;
      }
      return numeric * rule.scale + rule.offset;
    }
    case "two_pos_link":
      return Boolean(rawSample) ? rule.pos_when_true : rule.pos_when_false;
    case "process_io":
    case "sim_feedback":
      return typeof rawSample === "boolean" ? rawSample : Number(rawSample);
  }
}

/**
 * Validate PLC mapping rules and detect duplicate enabled PLC->Sim targets.
 */
export function validatePlcMappingRules(
  rules: readonly PlcBindingRuleDTO[],
): PlcMappingValidationResult {
  const errors: string[] = [];
  const targetCounts = new Map<string, number>();

  for (let idx = 0; idx < rules.length; idx++) {
    const rule = rules[idx];
    const label = rule.rule_id?.trim() || `rule[${idx}]`;

    if (!rule.rule_id || !rule.rule_id.trim()) {
      errors.push(`Row ${idx + 1}: rule_id must be non-empty.`);
    }

    const targetId = rule.target_id?.trim() ?? "";
    if (!targetId) {
      errors.push(`Rule '${label}': target_id must be non-empty.`);
    }

    if (!Number.isInteger(rule.address) || rule.address < 0) {
      errors.push(
        `Rule '${label}': wire address must be a non-negative integer (got ${rule.address}).`,
      );
    }

    if (
      !Number.isInteger(rule.bit_index) ||
      rule.bit_index < 0 ||
      rule.bit_index > 15
    ) {
      errors.push(
        `Rule '${label}': bit_index must be an integer in 0..15 (got ${rule.bit_index}).`,
      );
    }

    if (!Number.isFinite(rule.scale) || !Number.isFinite(rule.offset)) {
      errors.push(
        `Rule '${label}': scale and offset must be finite numbers.`,
      );
    }

    if (
      rule.kind === "two_pos_link" &&
      (!Number.isFinite(rule.pos_when_false) ||
        !Number.isFinite(rule.pos_when_true))
    ) {
      errors.push(
        `Rule '${label}': two_pos_link positions must be finite numbers.`,
      );
    }

    if (rule.enabled && isPlcToSimKind(rule.kind) && targetId) {
      targetCounts.set(targetId, (targetCounts.get(targetId) ?? 0) + 1);
    }
  }

  const duplicateTargets: string[] = [];
  for (const [targetId, count] of targetCounts.entries()) {
    if (count > 1) {
      duplicateTargets.push(targetId);
      errors.push(
        `Duplicate enabled PLC->Sim bindings targeting '${targetId}' (${count} rules).`,
      );
    }
  }

  return {
    valid: errors.length === 0 && duplicateTargets.length === 0,
    errors,
    duplicateTargets,
  };
}

/**
 * Return true iff host strictly addresses the local loopback interface.
 */
export function isLoopbackPlcHost(host: string): boolean {
  let cleaned = host.trim().toLowerCase();
  if (!cleaned) return false;
  if (cleaned.startsWith("[") && cleaned.endsWith("]")) {
    cleaned = cleaned.slice(1, -1);
  }
  if (
    cleaned === "localhost" ||
    cleaned === "::1" ||
    cleaned === "0:0:0:0:0:0:0:1"
  ) {
    return true;
  }
  const match = /^127\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})$/.exec(cleaned);
  if (!match) return false;
  return match.slice(1).every((part) => {
    const octet = Number(part);
    return octet >= 0 && octet <= 255;
  });
}

/**
 * Construct a fresh unique binding rule for the interactive "+ Add Rule" workflow.
 */
export function createBlankPlcRule(
  existingRules: readonly PlcBindingRuleDTO[],
  defaultTargetId = "X",
): PlcBindingRuleDTO {
  const existingIds = new Set(existingRules.map((r) => r.rule_id));
  let seq = existingRules.length + 1;
  while (existingIds.has(`bind_custom_${seq}`)) {
    seq += 1;
  }

  let nextFloatAddr = 30000;
  const usedFloatAddrs = new Set(
    existingRules
      .filter(
        (r) =>
          r.data_type === "HOLDING_FLOAT32_BE" ||
          r.data_type === "HOLDING_FLOAT32_CDAB",
      )
      .map((r) => r.address),
  );
  while (usedFloatAddrs.has(nextFloatAddr)) {
    nextFloatAddr += 2;
  }

  return {
    rule_id: `bind_custom_${seq}`,
    enabled: true,
    kind: "axis_position",
    target_id: defaultTargetId,
    data_type: "HOLDING_FLOAT32_BE",
    address: nextFloatAddr,
    bit_index: 0,
    scale: 1.0,
    offset: 0.0,
    pos_when_false: 0.0,
    pos_when_true: 50.0,
    description: "",
  };
}
