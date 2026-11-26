import assert from "node:assert/strict";
import test from "node:test";

import type { PlcBindingRuleDTO } from "../src/types/sim.ts";
import { PLC_BINDING_KINDS, PLC_DATA_TYPES } from "../src/types/sim.ts";
import {
  computeScaledEngineeringPreview,
  formatSmc606AddressHint,
  isLoopbackPlcHost,
  validatePlcMappingRules,
} from "../src/utils/plcConfigHelpers.ts";

function makeRule(overrides: Partial<PlcBindingRuleDTO> = {}): PlcBindingRuleDTO {
  return {
    rule_id: "rule_1",
    enabled: true,
    kind: "axis_position",
    target_id: "X",
    data_type: "HOLDING_FLOAT32_BE",
    address: 30000,
    bit_index: 0,
    scale: 1.0,
    offset: 0.0,
    pos_when_false: 0.0,
    pos_when_true: 50.0,
    description: "Test rule",
    ...overrides,
  };
}

test("M9 PLC DTO enums expose exact locked data types and binding kinds", () => {
  assert.deepEqual(PLC_DATA_TYPES, [
    "COIL",
    "HOLDING_INT16",
    "HOLDING_UINT16",
    "HOLDING_INT32_BE",
    "HOLDING_FLOAT32_BE",
    "HOLDING_FLOAT32_CDAB",
    "HOLDING_BITMASK",
  ]);
  assert.deepEqual(PLC_BINDING_KINDS, [
    "axis_position",
    "two_pos_link",
    "process_io",
    "sim_feedback",
  ]);
});

test("formatSmc606AddressHint maps COIL, BITMASK, FLOAT32, INT32, and INT16/UINT16 to SMC606 + 1-based HMI notation", () => {
  assert.equal(formatSmc606AddressHint("COIL", 0), "M0 (HMI 0x_1)");
  assert.equal(formatSmc606AddressHint("COIL", 15), "M15 (HMI 0x_16)");

  assert.equal(
    formatSmc606AddressHint("HOLDING_BITMASK", 0, 2),
    "DWS[0].2 (HMI 4x_1 bit 2)",
  );
  assert.equal(
    formatSmc606AddressHint("HOLDING_BITMASK", 4, 15),
    "DWS[4].15 (HMI 4x_5 bit 15)",
  );

  assert.equal(
    formatSmc606AddressHint("HOLDING_FLOAT32_BE", 30000),
    "DR[0] (HMI 4x_30001)",
  );
  assert.equal(
    formatSmc606AddressHint("HOLDING_FLOAT32_BE", 30006),
    "DR[3] (HMI 4x_30007)",
  );
  assert.equal(
    formatSmc606AddressHint("HOLDING_FLOAT32_CDAB", 30002),
    "DR[1] (HMI 4x_30003)",
  );
  assert.match(
    formatSmc606AddressHint("HOLDING_FLOAT32_BE", 100),
    /4x_101\.\..*102/,
  );

  assert.equal(
    formatSmc606AddressHint("HOLDING_INT32_BE", 10000),
    "DDS[0] (HMI 4x_10001)",
  );
  assert.equal(
    formatSmc606AddressHint("HOLDING_INT32_BE", 10004),
    "DDS[2] (HMI 4x_10005)",
  );
  assert.match(
    formatSmc606AddressHint("HOLDING_INT32_BE", 200),
    /4x_201\.\..*202/,
  );

  assert.equal(
    formatSmc606AddressHint("HOLDING_INT16", 5),
    "DWS[5] (HMI 4x_6)",
  );
  assert.equal(
    formatSmc606AddressHint("HOLDING_UINT16", 5),
    "DWS[5] (HMI 4x_6)",
  );
});

test("computeScaledEngineeringPreview computes axis_position linear scaling, two_pos_link, and IO previews", () => {
  const pulseAxisRule = makeRule({
    kind: "axis_position",
    scale: 0.001,
    offset: -2.5,
  });
  const scaled = computeScaledEngineeringPreview(15000, pulseAxisRule);
  assert.equal(typeof scaled, "number");
  assert.ok(Math.abs(Number(scaled) - 12.5) < 1e-9);

  const twoPosRule = makeRule({
    kind: "two_pos_link",
    target_id: "Tailstock",
    data_type: "COIL",
    pos_when_false: 0,
    pos_when_true: 85,
  });
  assert.equal(computeScaledEngineeringPreview(false, twoPosRule), 0);
  assert.equal(computeScaledEngineeringPreview(true, twoPosRule), 85);
  assert.equal(computeScaledEngineeringPreview(0, twoPosRule), 0);
  assert.equal(computeScaledEngineeringPreview(1, twoPosRule), 85);

  const processRule = makeRule({
    kind: "process_io",
    target_id: "spindle_on",
    data_type: "HOLDING_BITMASK",
  });
  assert.equal(computeScaledEngineeringPreview(true, processRule), true);
  assert.equal(computeScaledEngineeringPreview(false, processRule), false);

  const feedbackRule = makeRule({
    kind: "sim_feedback",
    target_id: "ENC5_Counts",
    data_type: "HOLDING_INT32_BE",
  });
  assert.equal(computeScaledEngineeringPreview(4096, feedbackRule), 4096);
});

test("validatePlcMappingRules accepts valid mapping and rejects negative address, invalid bit_index, non-finite scale/offset, and duplicate enabled plc_to_sim targets", () => {
  const validRules: PlcBindingRuleDTO[] = [
    makeRule({
      rule_id: "bind_x",
      kind: "axis_position",
      target_id: "X",
      address: 30000,
    }),
    makeRule({
      rule_id: "bind_z",
      kind: "axis_position",
      target_id: "Z",
      address: 30002,
    }),
    makeRule({
      rule_id: "bind_spindle",
      kind: "process_io",
      target_id: "spindle_on",
      data_type: "HOLDING_BITMASK",
      address: 0,
      bit_index: 0,
    }),
    makeRule({
      rule_id: "fb_probe",
      kind: "sim_feedback",
      target_id: "IN20_Probe",
      data_type: "COIL",
      address: 0,
    }),
    // Disabled rule sharing target X must NOT fail validation
    makeRule({
      rule_id: "bind_x_alt",
      enabled: false,
      kind: "axis_position",
      target_id: "X",
      address: 30010,
    }),
  ];
  const okResult = validatePlcMappingRules(validRules);
  assert.equal(okResult.valid, true);
  assert.deepEqual(okResult.errors, []);
  assert.deepEqual(okResult.duplicateTargets, []);

  // Negative address
  const negAddrResult = validatePlcMappingRules([
    makeRule({ rule_id: "neg", address: -1 }),
  ]);
  assert.equal(negAddrResult.valid, false);
  assert.ok(negAddrResult.errors.length > 0);

  // Bit index out of range 0..15
  const badBitResult = validatePlcMappingRules([
    makeRule({
      rule_id: "bad_bit",
      kind: "process_io",
      target_id: "spindle_on",
      data_type: "HOLDING_BITMASK",
      address: 0,
      bit_index: 16,
    }),
  ]);
  assert.equal(badBitResult.valid, false);
  assert.ok(badBitResult.errors.length > 0);

  // Non-finite scale / offset
  const badScaleResult = validatePlcMappingRules([
    makeRule({ rule_id: "bad_scale", scale: Number.NaN }),
    makeRule({ rule_id: "bad_offset", target_id: "Z", offset: Number.POSITIVE_INFINITY }),
  ]);
  assert.equal(badScaleResult.valid, false);
  assert.ok(badScaleResult.errors.length >= 2);

  // Duplicate enabled plc_to_sim target "X"
  const dupTargetResult = validatePlcMappingRules([
    makeRule({ rule_id: "x_1", enabled: true, kind: "axis_position", target_id: "X", address: 30000 }),
    makeRule({ rule_id: "x_2", enabled: true, kind: "axis_position", target_id: "X", address: 30002 }),
  ]);
  assert.equal(dupTargetResult.valid, false);
  assert.deepEqual(dupTargetResult.duplicateTargets, ["X"]);
  assert.ok(dupTargetResult.errors.some((msg) => msg.includes("X")));
});

test("isLoopbackPlcHost allows loopback hosts and rejects remote hardware hosts", () => {
  assert.equal(isLoopbackPlcHost("127.0.0.1"), true);
  assert.equal(isLoopbackPlcHost("localhost"), true);
  assert.equal(isLoopbackPlcHost("LOCALHOST"), true);
  assert.equal(isLoopbackPlcHost("::1"), true);
  assert.equal(isLoopbackPlcHost("[::1]"), true);
  assert.equal(isLoopbackPlcHost(" 127.0.0.1 "), true);

  assert.equal(isLoopbackPlcHost("192.168.1.3"), false);
  assert.equal(isLoopbackPlcHost("10.0.0.25"), false);
  assert.equal(isLoopbackPlcHost(""), false);
  assert.equal(isLoopbackPlcHost("0.0.0.0"), false);
});
