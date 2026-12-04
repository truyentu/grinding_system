import assert from "node:assert/strict";
import test from "node:test";

import type {
  AssemblyOpRequestDTO,
  GcodeCompileRequestDTO,
  GcodeLineMapDTO,
  SoftLimitWarningDTO,
  WsSimCommand,
} from "../src/types/sim.ts";
import {
  buildPreviewLinesFromGcodeText,
  decodeGcodeBytes,
  findAdjacentMotionBlockFrame,
  findFrameForGcodeLine,
  formatFeedBadge,
  resolveActiveGcodeLine,
  shouldTriggerBreakpointPause,
  summarizeSoftLimitWarnings,
} from "../src/utils/gcodeHelpers.ts";

const SAMPLE_LINES: readonly GcodeLineMapDTO[] = [
  {
    line_number: 1,
    text: "; Header comment (endface grinding)",
    first_frame_index: null,
    last_frame_index: null,
    is_motion: false,
  },
  {
    line_number: 2,
    text: "G21 G90 G93",
    first_frame_index: null,
    last_frame_index: null,
    is_motion: false,
  },
  {
    line_number: 17,
    text: "G0 X100.000 Y0.000 Z50.000 A0.000",
    first_frame_index: 0,
    last_frame_index: 19,
    is_motion: true,
  },
  {
    line_number: 18,
    text: "; Approach flute #1",
    first_frame_index: null,
    last_frame_index: null,
    is_motion: false,
  },
  {
    line_number: 19,
    text: "G1 X120.500 Z48.744 F12.500",
    first_frame_index: 20,
    last_frame_index: 49,
    is_motion: true,
  },
  {
    line_number: 20,
    text: "M30",
    first_frame_index: null,
    last_frame_index: null,
    is_motion: false,
  },
  {
    line_number: 21,
    text: "G0 X0.000 Z100.000",
    first_frame_index: 50,
    last_frame_index: 50,
    is_motion: true,
  },
  {
    line_number: 22,
    text: "; End of program",
    first_frame_index: null,
    last_frame_index: null,
    is_motion: false,
  },
];

test("resolveActiveGcodeLine prioritizes explicit simState.gcode_line and falls back to frame-range search", () => {
  // Explicit gcode_line takes priority even when frameIndex falls in another block
  assert.equal(resolveActiveGcodeLine(19, 0, SAMPLE_LINES), 19);
  assert.equal(resolveActiveGcodeLine(42, 0, []), 42);

  // Fallback to [first_frame_index, last_frame_index] when gcode_line is null/undefined/non-positive
  assert.equal(resolveActiveGcodeLine(null, 0, SAMPLE_LINES), 17);
  assert.equal(resolveActiveGcodeLine(undefined, 19, SAMPLE_LINES), 17);
  assert.equal(resolveActiveGcodeLine(0, 35, SAMPLE_LINES), 19);
  assert.equal(resolveActiveGcodeLine(-1, 50, SAMPLE_LINES), 21);

  // Out-of-range or empty returns null
  assert.equal(resolveActiveGcodeLine(null, 99, SAMPLE_LINES), null);
  assert.equal(resolveActiveGcodeLine(null, 0, []), null);
});

test("findFrameForGcodeLine returns exact motion block frame or snaps forward past comments", () => {
  // Exact motion lines
  assert.equal(findFrameForGcodeLine(17, SAMPLE_LINES), 0);
  assert.equal(findFrameForGcodeLine(19, SAMPLE_LINES), 20);
  assert.equal(findFrameForGcodeLine(21, SAMPLE_LINES), 50);

  // Comment / modal-setup lines snap forward to nearest motion line at/after lineNumber
  assert.equal(findFrameForGcodeLine(1, SAMPLE_LINES), 0);
  assert.equal(findFrameForGcodeLine(2, SAMPLE_LINES), 0);
  assert.equal(findFrameForGcodeLine(18, SAMPLE_LINES), 20);
  assert.equal(findFrameForGcodeLine(20, SAMPLE_LINES), 50);

  // Line after final motion line returns null
  assert.equal(findFrameForGcodeLine(22, SAMPLE_LINES), null);
  assert.equal(findFrameForGcodeLine(999, SAMPLE_LINES), null);
  assert.equal(findFrameForGcodeLine(1, []), null);

  // Handles unsorted input arrays cleanly
  const unsorted = [SAMPLE_LINES[4], SAMPLE_LINES[2], SAMPLE_LINES[0]];
  assert.equal(findFrameForGcodeLine(5, unsorted), 0);
});

test("findAdjacentMotionBlockFrame steps Single-Block next and prev across multi-frame blocks and comments", () => {
  // Inside first multi-frame block [0..19]
  assert.deepEqual(findAdjacentMotionBlockFrame(0, SAMPLE_LINES, "next"), {
    lineNumber: 19,
    frameIndex: 20,
  });
  assert.deepEqual(findAdjacentMotionBlockFrame(10, SAMPLE_LINES, "next"), {
    lineNumber: 19,
    frameIndex: 20,
  });
  assert.equal(findAdjacentMotionBlockFrame(0, SAMPLE_LINES, "prev"), null);
  assert.equal(findAdjacentMotionBlockFrame(15, SAMPLE_LINES, "prev"), null);

  // Inside second multi-frame block [20..49] -> prev skips line 18 comment back to line 17 frame 0
  assert.deepEqual(findAdjacentMotionBlockFrame(20, SAMPLE_LINES, "prev"), {
    lineNumber: 17,
    frameIndex: 0,
  });
  assert.deepEqual(findAdjacentMotionBlockFrame(37, SAMPLE_LINES, "prev"), {
    lineNumber: 17,
    frameIndex: 0,
  });
  // Next skips line 20 (M30 non-motion) to line 21 frame 50
  assert.deepEqual(findAdjacentMotionBlockFrame(37, SAMPLE_LINES, "next"), {
    lineNumber: 21,
    frameIndex: 50,
  });

  // At final single-frame block [50..50]
  assert.deepEqual(findAdjacentMotionBlockFrame(50, SAMPLE_LINES, "prev"), {
    lineNumber: 19,
    frameIndex: 20,
  });
  assert.equal(findAdjacentMotionBlockFrame(50, SAMPLE_LINES, "next"), null);

  // Empty / beyond end
  assert.equal(findAdjacentMotionBlockFrame(0, [], "next"), null);
  assert.deepEqual(findAdjacentMotionBlockFrame(80, SAMPLE_LINES, "prev"), {
    lineNumber: 21,
    frameIndex: 50,
  });
});

test("shouldTriggerBreakpointPause triggers ONLY on rising transition into armed breakpoint while playing", () => {
  const breakpoints = new Set<number>([19, 25]);

  // Rising transitions into armed breakpoint while playing -> true
  assert.equal(shouldTriggerBreakpointPause(17, 19, breakpoints, true), true);
  assert.equal(shouldTriggerBreakpointPause(null, 19, breakpoints, true), true);
  assert.equal(shouldTriggerBreakpointPause(24, 25, breakpoints, true), true);

  // Same line (resuming Play from an already-hit breakpoint) -> MUST NOT re-pause!
  assert.equal(shouldTriggerBreakpointPause(19, 19, breakpoints, true), false);
  assert.equal(shouldTriggerBreakpointPause(25, 25, breakpoints, true), false);

  // Not playing -> false
  assert.equal(shouldTriggerBreakpointPause(17, 19, breakpoints, false), false);

  // Unarmed line or null current line -> false
  assert.equal(shouldTriggerBreakpointPause(17, 18, breakpoints, true), false);
  assert.equal(shouldTriggerBreakpointPause(19, null, breakpoints, true), false);
});

test("summarizeSoftLimitWarnings aggregates totalCount and per-axis min/max bounds", () => {
  assert.deepEqual(summarizeSoftLimitWarnings([]), {
    totalCount: 0,
    byAxis: {},
  });

  const warnings: SoftLimitWarningDTO[] = [
    {
      line_number: 17,
      axis: "X",
      value: 185.0,
      limit_min: -160.0,
      limit_max: 160.0,
      message: "X=185.000 exceeds [-160, 160]",
    },
    {
      line_number: 20,
      axis: "X",
      value: 253.864,
      limit_min: -160.0,
      limit_max: 160.0,
      message: "X=253.864 exceeds [-160, 160]",
    },
    {
      line_number: 22,
      axis: "X",
      value: -172.5,
      limit_min: -160.0,
      limit_max: 160.0,
      message: "X=-172.500 below [-160, 160]",
    },
    {
      line_number: 24,
      axis: "Z",
      value: -210.25,
      limit_min: -150.0,
      limit_max: 150.0,
      message: "Z=-210.250 below [-150, 150]",
    },
  ];

  const summary = summarizeSoftLimitWarnings(warnings);
  assert.equal(summary.totalCount, 4);
  assert.deepEqual(summary.byAxis.X, {
    count: 3,
    minVal: -172.5,
    maxVal: 253.864,
    limitMin: -160.0,
    limitMax: 160.0,
  });
  assert.deepEqual(summary.byAxis.Z, {
    count: 1,
    minVal: -210.25,
    maxVal: -210.25,
    limitMin: -150.0,
    limitMax: 150.0,
  });
});

test("formatFeedBadge renders G93/G94/G95 badges cleanly", () => {
  assert.equal(formatFeedBadge("G93"), "G93 1/min");
  assert.equal(formatFeedBadge("G94"), "G94 mm/min");
  assert.equal(formatFeedBadge("G95"), "G95 mm/rev");
  assert.equal(formatFeedBadge(null), "—");
  assert.equal(formatFeedBadge(undefined), "—");
});

test("decodeGcodeBytes decodes UTF-8, Windows-1252 0xb0 degree byte, and UTF-16 LE BOM cleanly", () => {
  // Windows-1252 byte 0xb0 ('°') inside a G-code header comment
  const cp1252 = new Uint8Array([
    0x3b, 0x20, 0x39, 0x30, 0xb0, 0x0a, 0x47, 0x30, 0x20, 0x58, 0x31, 0x30,
  ]);
  assert.equal(decodeGcodeBytes(cp1252.buffer), "; 90°\nG0 X10");

  // UTF-8 valid text
  const utf8 = new TextEncoder().encode("; Angle 45°\nG1 X5");
  assert.equal(decodeGcodeBytes(utf8.buffer), "; Angle 45°\nG1 X5");

  // UTF-16 LE with BOM (FF FE)
  const utf16 = new Uint8Array([0xff, 0xfe, 0x47, 0x00, 0x30, 0x00]);
  assert.equal(decodeGcodeBytes(utf16.buffer), "G0");
});

test("buildPreviewLinesFromGcodeText produces 1-based unmapped preview rows", () => {
  assert.deepEqual(buildPreviewLinesFromGcodeText(""), []);
  const preview = buildPreviewLinesFromGcodeText("G21\r\nG0 X10\nM30");
  assert.equal(preview.length, 3);
  assert.deepEqual(preview[0], {
    line_number: 1,
    text: "G21",
    first_frame_index: null,
    last_frame_index: null,
    is_motion: false,
  });
  assert.equal(preview[2].line_number, 3);
  assert.equal(preview[2].text, "M30");
});

test("Post-M9 DTO parity supports touch_off_workpiece_tip, reference_axes, and select_machine axes", () => {
  const compileReq: GcodeCompileRequestDTO = {
    gcode_text: "G90\nG1 X10 F300",
    touch_off_workpiece_tip: true,
  };
  assert.equal(compileReq.touch_off_workpiece_tip, true);

  const opReq: AssemblyOpRequestDTO = {
    op: "update_joint",
    joint_id: "J_X",
    patch: { origin_xyz: [10, 0, 0] },
    keep_world_pose: true,
    reference_axes: { X: 42.5, C: 90.0 },
  };
  assert.deepEqual(opReq.reference_axes, { X: 42.5, C: 90.0 });

  const wsCmd: WsSimCommand = {
    cmd: "select_machine",
    machine_id: "mr_ae20_4axis_grinder",
    axes: { X: 42.5, Y: -10.0, Z: 5.0, C: 90.0 },
  };
  assert.equal(wsCmd.cmd, "select_machine");
  assert.equal(wsCmd.axes?.X, 42.5);
});
