import assert from "node:assert/strict";
import test from "node:test";

import type { GcodeLineMapDTO } from "../src/types/sim.ts";
import { computeRecommendedTargetsForFluteCount } from "../src/utils/certificationHelpers.ts";
import {
  buildLineToFrameMap,
  computeScrollTopForLineIndex,
  computeVisibleLineWindow,
  findFrameForGcodeLine,
} from "../src/utils/gcodeHelpers.ts";
import {
  applyMaskedPinInputChange,
  isAirCutActiveInFrame,
  maskPinDisplay,
  resolveMatchingQuickPreset,
  resolveToolRecipeIdForHmiValues,
} from "../src/utils/operatorHmiHelpers.ts";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import type { HmiQuickPresetDTO } from "../src/types/sim.ts";

test("Fix 2: computeRecommendedTargetsForFluteCount scales land width & secondary clearance across 2..6 flutes", () => {
  // Ø10 6-flute override matches Operator HMI landRatio=0.082 => 0.82 mm
  const d10f6 = computeRecommendedTargetsForFluteCount(10.0, 6);
  assert.equal(d10f6.targetLandWidthMm, 0.82);
  assert.equal(d10f6.targetSecondaryClearanceDeg, 20.0);

  // Ø10 4-flute standard => 0.095 * 10 = 0.95 mm
  const d10f4 = computeRecommendedTargetsForFluteCount(10.0, 4);
  assert.equal(d10f4.targetLandWidthMm, 0.95);
  assert.equal(d10f4.targetSecondaryClearanceDeg, 20.0);

  // Ø12 6-flute => capped at 0.95 mm
  const d12f6 = computeRecommendedTargetsForFluteCount(12.0, 6);
  assert.equal(d12f6.targetLandWidthMm, 0.95);
  assert.equal(d12f6.targetSecondaryClearanceDeg, 20.0);

  // Ø16 4-flute => capped at 1.15 mm, secondary=18.0°
  const d16f4 = computeRecommendedTargetsForFluteCount(16.0, 4);
  assert.equal(d16f4.targetLandWidthMm, 1.15);
  assert.equal(d16f4.targetSecondaryClearanceDeg, 18.0);

  // Ø4 5-flute => floor at 0.42 mm
  const d4f5 = computeRecommendedTargetsForFluteCount(4.0, 5);
  assert.equal(d4f5.targetLandWidthMm, 0.42);
  assert.equal(d4f5.targetSecondaryClearanceDeg, 20.0);
});

test("Fix 3: buildLineToFrameMap matches findFrameForGcodeLine exactly in O(N) over 6,000 lines", () => {
  const lines: GcodeLineMapDTO[] = [];
  let frame = 0;
  for (let i = 1; i <= 6000; i += 1) {
    const isComment = i % 10 === 1 || i === 6000;
    const isNonMotionMapped = i % 50 === 2;
    if (isComment) {
      lines.push({
        line_number: i,
        text: `; comment ${i}`,
        first_frame_index: null,
        last_frame_index: null,
        is_motion: false,
      });
    } else if (isNonMotionMapped) {
      lines.push({
        line_number: i,
        text: `M3 S3000`,
        first_frame_index: frame,
        last_frame_index: frame,
        is_motion: false,
      });
      frame += 1;
    } else {
      lines.push({
        line_number: i,
        text: `G1 X${i.toFixed(3)}`,
        first_frame_index: frame,
        last_frame_index: frame + 1,
        is_motion: true,
      });
      frame += 2;
    }
  }

  const t0 = performance.now();
  const map = buildLineToFrameMap(lines);
  const elapsedMs = performance.now() - t0;

  assert.equal(map.size, 6000);
  assert.ok(elapsedMs < 150, `Expected O(N) map build < 150ms, took ${elapsedMs.toFixed(1)}ms`);

  // Verify exact parity with reference findFrameForGcodeLine across key boundary indices
  for (const probeLine of [1, 2, 3, 11, 51, 52, 53, 1000, 3001, 5998, 5999, 6000]) {
    assert.equal(
      map.get(probeLine),
      findFrameForGcodeLine(probeLine, lines),
      `Mismatch at line ${probeLine}`,
    );
  }
  assert.equal(map.get(6000), null);
});

test("Fix 3: computeVisibleLineWindow virtualizes 5,606 G-code rows with exact height invariant and scroll targeting", () => {
  const rowHeight = 22;
  const viewportHeight = 230;
  const totalCount = 5606;

  const topWin = computeVisibleLineWindow({
    totalCount,
    scrollTop: 0,
    viewportHeight,
    rowHeight,
    overscan: 6,
  });
  assert.equal(topWin.startIndex, 0);
  assert.ok(topWin.endIndex <= 25, `Expected bounded visible slice, got ${topWin.endIndex}`);
  assert.equal(topWin.topSpacerPx, 0);
  assert.equal(
    topWin.topSpacerPx + (topWin.endIndex - topWin.startIndex) * rowHeight + topWin.bottomSpacerPx,
    totalCount * rowHeight,
  );

  const midWin = computeVisibleLineWindow({
    totalCount,
    scrollTop: 2500 * rowHeight,
    viewportHeight,
    rowHeight,
    overscan: 6,
  });
  assert.equal(midWin.startIndex, 2494);
  assert.ok(midWin.endIndex - midWin.startIndex <= 30);
  assert.equal(
    midWin.topSpacerPx + (midWin.endIndex - midWin.startIndex) * rowHeight + midWin.bottomSpacerPx,
    totalCount * rowHeight,
  );

  const emptyWin = computeVisibleLineWindow({
    totalCount: 0,
    scrollTop: 100,
    viewportHeight,
    rowHeight,
  });
  assert.deepEqual(emptyWin, {
    startIndex: 0,
    endIndex: 0,
    topSpacerPx: 0,
    bottomSpacerPx: 0,
    totalHeightPx: 0,
  });

  // Auto-scroll target only moves when active row is outside viewport
  assert.equal(computeScrollTopForLineIndex(2, 0, viewportHeight, rowHeight), null);
  const jumpDown = computeScrollTopForLineIndex(500, 0, viewportHeight, rowHeight);
  assert.ok(jumpDown !== null && jumpDown > 500 * rowHeight - viewportHeight);
  const jumpUp = computeScrollTopForLineIndex(10, 5000, viewportHeight, rowHeight);
  assert.equal(jumpUp, 10 * rowHeight);
});

test("Fix 4: applyMaskedPinInputChange & maskPinDisplay support masked PIN entry without password input type", () => {
  assert.equal(maskPinDisplay(""), "");
  assert.equal(maskPinDisplay("2026"), "••••");

  // Incremental digit typing
  let pin = "";
  pin = applyMaskedPinInputChange(pin, "2", 12);
  assert.equal(pin, "2");
  pin = applyMaskedPinInputChange(pin, "•0", 12);
  assert.equal(pin, "20");
  pin = applyMaskedPinInputChange(pin, "••2", 12);
  assert.equal(pin, "202");
  pin = applyMaskedPinInputChange(pin, "•••6", 12);
  assert.equal(pin, "2026");

  // Non-digit ignored
  assert.equal(applyMaskedPinInputChange("2026", "••••x", 12), "2026");

  // Backspace
  assert.equal(applyMaskedPinInputChange("2026", "•••", 12), "202");

  // Middle insert
  assert.equal(applyMaskedPinInputChange("206", "••2•", 12), "2026");

  // Full paste / select-all replacement
  assert.equal(applyMaskedPinInputChange("9999", "2026", 12), "2026");
  assert.equal(applyMaskedPinInputChange("2026", "", 12), "");

  // Respects maxLength (8 for rotation, 12 for modal)
  assert.equal(applyMaskedPinInputChange("12345678", "••••••••9", 8), "12345678");
  assert.equal(applyMaskedPinInputChange("", "1234567890", 8), "12345678");
});

test("Fix 5: isAirCutActiveInFrame detects Air-Cut dry-run frames and ignores normal grind/probe frames", () => {
  assert.equal(isAirCutActiveInFrame({ label: "AIR-CUT:retract" }), true);
  assert.equal(isAirCutActiveInFrame({ label: "AIR-CUT:probe_approach" }), true);
  assert.equal(isAirCutActiveInFrame({ label: "Safe Air-Cut Loaded" }), true);
  assert.equal(isAirCutActiveInFrame({ label: "L18: G1 X-60.4000 Y1.0000 Z0.0000" }), false);
  assert.equal(isAirCutActiveInFrame({ label: "Certified PASS: m16_dualwheel.nc" }), false);
  assert.equal(isAirCutActiveInFrame({ label: "Idle" }), false);
  assert.equal(isAirCutActiveInFrame(null), false);
  assert.equal(isAirCutActiveInFrame(undefined), false);
});

test("Fix 6: resolveMatchingQuickPreset & resolveToolRecipeIdForHmiValues match Ø10 default instead of Ø4", () => {
  const presets: HmiQuickPresetDTO[] = [
    {
      preset_id: "ae20_d04",
      label: { label_vi: "Dao Phay Ø4 mm", label_en: "Ø4 mm End Mill" },
      badge: "Ø4",
      visible: true,
      tool_recipe_id: "6mm_2flute",
      parameter_overrides: { diameter_mm: 4, flute_mode: "2_equal", rough_stock_mm: 0.05 },
    },
    {
      preset_id: "ae20_d10",
      label: { label_vi: "Dao Phay Ø10 mm", label_en: "Ø10 mm End Mill" },
      badge: "Ø10",
      visible: true,
      tool_recipe_id: "10mm_4flute_standard",
      parameter_overrides: { diameter_mm: 10, flute_mode: "4_equal", rough_stock_mm: 0.08 },
    },
    {
      preset_id: "ae20_d12",
      label: { label_vi: "Dao Phay Ø12 mm", label_en: "Ø12 mm End Mill" },
      badge: "Ø12",
      visible: true,
      tool_recipe_id: "12mm_4flute_long",
      parameter_overrides: { diameter_mm: 12, flute_mode: "4_equal", rough_stock_mm: 0.08 },
    },
  ];

  // Initial MR-AE20 HMI load (Ø10, 4_equal, 0.08) must select ae20_d10, NOT ae20_d04!
  const initMatch = resolveMatchingQuickPreset(presets, {
    diameter_mm: 10,
    flute_mode: "4_equal",
    rough_stock_mm: 0.08,
  });
  assert.equal(initMatch?.preset_id, "ae20_d10");
  assert.equal(
    resolveToolRecipeIdForHmiValues(presets, {
      diameter_mm: 10,
      flute_mode: "4_equal",
      rough_stock_mm: 0.08,
    }),
    "10mm_4flute_standard",
  );

  // Customizing flute_mode to 6_unequal clears preset highlight, while keeping Ø12 tool_recipe_id
  const custom12 = { diameter_mm: 12, flute_mode: "6_unequal", rough_stock_mm: 0.08 };
  assert.equal(resolveMatchingQuickPreset(presets, custom12), null);
  assert.equal(resolveToolRecipeIdForHmiValues(presets, custom12), "12mm_4flute_long");

  // Non-preset diameter Ø11 resolves sensible base recipe without highlighting a preset
  const custom11 = { diameter_mm: 11, flute_mode: "4_equal", rough_stock_mm: 0.08 };
  assert.equal(resolveMatchingQuickPreset(presets, custom11), null);
  assert.equal(resolveToolRecipeIdForHmiValues(presets, custom11), "12mm_4flute_long");
});

test("Fix 7: MetrologyPanel slice form allows decimal values (4.5, 45.0, 63.33, 56.08) without HTML5 step rejection", () => {
  const __dirname = path.dirname(fileURLToPath(import.meta.url));
  const metrologySrc = fs.readFileSync(
    path.join(__dirname, "../src/components/MetrologyPanel.tsx"),
    "utf-8",
  );
  assert.ok(
    metrologySrc.includes("noValidate"),
    "MetrologyPanel inspect form must include noValidate",
  );
  assert.ok(
    !metrologySrc.includes("step={0.25}") && !metrologySrc.includes("step={15}"),
    "MetrologyPanel must not lock Radius/Flute Angle inputs to coarse HTML5 steps",
  );
});
