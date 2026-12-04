/**
 * Pure TypeScript G-code debugging, single-block stepping, breakpoint pause,
 * and soft-limit summary helpers for MachineSim Studio (M8).
 *
 * Zero DOM / Three.js dependencies so native Node `node --test` runs directly.
 */

import type {
  FeedMode,
  GcodeLineMapDTO,
  SoftLimitWarningDTO,
} from "../types/sim.ts";

export interface MotionBlockTarget {
  lineNumber: number;
  frameIndex: number;
}

export interface SoftLimitAxisSummary {
  count: number;
  minVal: number;
  maxVal: number;
  limitMin: number;
  limitMax: number;
}

export interface SoftLimitSummary {
  totalCount: number;
  byAxis: Record<string, SoftLimitAxisSummary>;
}

/**
 * Resolve the currently active 1-based G-code source line number.
 * Prefers `simState.gcode_line` when present and positive, falling back to
 * scanning `[first_frame_index, last_frame_index]` intervals in `lines`.
 */
export function resolveActiveGcodeLine(
  simStateGcodeLine: number | null | undefined,
  frameIndex: number,
  lines: readonly GcodeLineMapDTO[],
): number | null {
  if (
    typeof simStateGcodeLine === "number" &&
    Number.isFinite(simStateGcodeLine) &&
    simStateGcodeLine > 0
  ) {
    return Math.trunc(simStateGcodeLine);
  }

  if (
    typeof frameIndex !== "number" ||
    !Number.isFinite(frameIndex) ||
    frameIndex < 0 ||
    lines.length === 0
  ) {
    return null;
  }

  let fallbackLine: number | null = null;
  for (const line of lines) {
    if (
      typeof line.first_frame_index !== "number" ||
      !Number.isFinite(line.first_frame_index)
    ) {
      continue;
    }
    const first = line.first_frame_index;
    const last =
      typeof line.last_frame_index === "number" &&
      Number.isFinite(line.last_frame_index)
        ? Math.max(first, line.last_frame_index)
        : first;

    if (frameIndex >= first && frameIndex <= last) {
      if (line.is_motion) {
        return line.line_number;
      }
      if (fallbackLine === null) {
        fallbackLine = line.line_number;
      }
    }
  }

  return fallbackLine;
}

/**
 * Find the trajectory frame index to jump to when clicking a G-code line.
 * Returns `first_frame_index` for `lineNumber` if mapped, or snaps forward
 * to the nearest motion line at/after `lineNumber`.
 */
export function findFrameForGcodeLine(
  lineNumber: number,
  lines: readonly GcodeLineMapDTO[],
): number | null {
  if (!Number.isFinite(lineNumber) || lines.length === 0) {
    return null;
  }

  const exact = lines.find((l) => l.line_number === lineNumber);
  if (
    exact &&
    typeof exact.first_frame_index === "number" &&
    Number.isFinite(exact.first_frame_index)
  ) {
    return exact.first_frame_index;
  }

  let bestMotion: GcodeLineMapDTO | null = null;
  let bestAny: GcodeLineMapDTO | null = null;

  for (const line of lines) {
    if (line.line_number < lineNumber) continue;
    if (
      typeof line.first_frame_index !== "number" ||
      !Number.isFinite(line.first_frame_index)
    ) {
      continue;
    }
    if (
      line.is_motion &&
      (!bestMotion || line.line_number < bestMotion.line_number)
    ) {
      bestMotion = line;
    }
    if (!bestAny || line.line_number < bestAny.line_number) {
      bestAny = line;
    }
  }

  if (bestMotion && bestMotion.first_frame_index !== null) {
    return bestMotion.first_frame_index;
  }
  if (bestAny && bestAny.first_frame_index !== null) {
    return bestAny.first_frame_index;
  }
  return null;
}

/**
 * Compute the target `{ lineNumber, frameIndex }` for Single-Block `Prev Block`
 * or `Next Block` stepping across multi-frame blocks and non-motion comment lines.
 */
export function findAdjacentMotionBlockFrame(
  currentFrameIndex: number,
  lines: readonly GcodeLineMapDTO[],
  direction: "next" | "prev",
): MotionBlockTarget | null {
  if (!Number.isFinite(currentFrameIndex) || lines.length === 0) {
    return null;
  }

  const blocks: Array<{ lineNumber: number; first: number; last: number }> = [];
  for (const line of lines) {
    if (
      !line.is_motion ||
      typeof line.first_frame_index !== "number" ||
      !Number.isFinite(line.first_frame_index)
    ) {
      continue;
    }
    const first = line.first_frame_index;
    const last =
      typeof line.last_frame_index === "number" &&
      Number.isFinite(line.last_frame_index)
        ? Math.max(first, line.last_frame_index)
        : first;
    blocks.push({ lineNumber: line.line_number, first, last });
  }

  if (blocks.length === 0) {
    return null;
  }

  blocks.sort((a, b) => a.first - b.first || a.lineNumber - b.lineNumber);

  const activeIdx = blocks.findIndex(
    (b) => currentFrameIndex >= b.first && currentFrameIndex <= b.last,
  );

  if (activeIdx !== -1) {
    const targetIdx = direction === "next" ? activeIdx + 1 : activeIdx - 1;
    if (targetIdx < 0 || targetIdx >= blocks.length) {
      return null;
    }
    const target = blocks[targetIdx];
    return { lineNumber: target.lineNumber, frameIndex: target.first };
  }

  if (direction === "next") {
    const nextBlock = blocks.find((b) => b.first > currentFrameIndex);
    return nextBlock
      ? { lineNumber: nextBlock.lineNumber, frameIndex: nextBlock.first }
      : null;
  }

  for (let i = blocks.length - 1; i >= 0; i -= 1) {
    if (blocks[i].first < currentFrameIndex) {
      return { lineNumber: blocks[i].lineNumber, frameIndex: blocks[i].first };
    }
  }
  return null;
}

/**
 * Determine whether playback should auto-pause for a breakpoint.
 * Returns `true` ONLY on a rising transition `prevLine !== currLine` while
 * `isPlaying && currLine !== null && breakpoints.has(currLine)` so resuming
 * Play from an already-paused breakpoint steps cleanly past it.
 */
export function shouldTriggerBreakpointPause(
  prevLine: number | null,
  currLine: number | null,
  breakpoints: ReadonlySet<number>,
  isPlaying: boolean,
): boolean {
  if (!isPlaying) return false;
  if (currLine === null || !Number.isFinite(currLine)) return false;
  if (!breakpoints.has(currLine)) return false;
  return prevLine !== currLine;
}

/**
 * Aggregate soft-limit warnings into total count and per-axis min/max bounds.
 */
export function summarizeSoftLimitWarnings(
  warnings: readonly SoftLimitWarningDTO[],
): SoftLimitSummary {
  const byAxis: Record<string, SoftLimitAxisSummary> = {};
  for (const w of warnings) {
    const existing = byAxis[w.axis];
    if (!existing) {
      byAxis[w.axis] = {
        count: 1,
        minVal: w.value,
        maxVal: w.value,
        limitMin: w.limit_min,
        limitMax: w.limit_max,
      };
    } else {
      existing.count += 1;
      existing.minVal = Math.min(existing.minVal, w.value);
      existing.maxVal = Math.max(existing.maxVal, w.value);
      existing.limitMin = Math.min(existing.limitMin, w.limit_min);
      existing.limitMax = Math.max(existing.limitMax, w.limit_max);
    }
  }
  return {
    totalCount: warnings.length,
    byAxis,
  };
}

/**
 * Format active G-code feed mode badge text.
 */
export function formatFeedBadge(feedMode: FeedMode | null | undefined): string {
  switch (feedMode) {
    case "G93":
      return "G93 1/min";
    case "G94":
      return "G94 mm/min";
    case "G95":
      return "G95 mm/rev";
    default:
      return "—";
  }
}

/**
 * Decode raw G-code file bytes safely (UTF-16 BOM -> strict UTF-8 -> Windows-1252).
 */
export function decodeGcodeBytes(buffer: ArrayBuffer): string {
  const bytes = new Uint8Array(buffer);
  if (bytes.length >= 2) {
    if (bytes[0] === 0xff && bytes[1] === 0xfe) {
      return new TextDecoder("utf-16le").decode(bytes);
    }
    if (bytes[0] === 0xfe && bytes[1] === 0xff) {
      return new TextDecoder("utf-16be").decode(bytes);
    }
  }
  try {
    return new TextDecoder("utf-8", { fatal: true }).decode(bytes);
  } catch {
    return new TextDecoder("windows-1252").decode(bytes);
  }
}

/**
 * Build uncompiled line preview rows from raw G-code editor text.
 */
export function buildPreviewLinesFromGcodeText(
  gcodeText: string,
): GcodeLineMapDTO[] {
  if (!gcodeText) return [];
  const rawLines = gcodeText.split(/\r?\n/);
  return rawLines.map((text, idx) => ({
    line_number: idx + 1,
    text,
    first_frame_index: null,
    last_frame_index: null,
    is_motion: false,
  }));
}

export interface VisibleLineWindow {
  startIndex: number;
  endIndex: number;
  topSpacerPx: number;
  bottomSpacerPx: number;
  totalHeightPx: number;
}

/**
 * Precompute line_number -> target trajectory frame index in O(N) (or O(N log N) if unsorted),
 * matching `findFrameForGcodeLine(line.line_number, lines)` identically for every line without
 * O(N^2) scans during render of multi-thousand-line helical G-code files.
 */
export function buildLineToFrameMap(
  lines: readonly GcodeLineMapDTO[],
): Map<number, number | null> {
  const result = new Map<number, number | null>();
  if (lines.length === 0) return result;

  let isSorted = true;
  for (let i = 1; i < lines.length; i += 1) {
    if (lines[i].line_number < lines[i - 1].line_number) {
      isSorted = false;
      break;
    }
  }
  const ordered = isSorted
    ? lines
    : [...lines].sort((a, b) => a.line_number - b.line_number);

  let nextMotionFrame: number | null = null;
  let nextAnyFrame: number | null = null;

  for (let i = ordered.length - 1; i >= 0; i -= 1) {
    const line = ordered[i];
    const hasFrame =
      typeof line.first_frame_index === "number" &&
      Number.isFinite(line.first_frame_index);
    if (hasFrame) {
      const fIdx = line.first_frame_index as number;
      result.set(line.line_number, fIdx);
      nextAnyFrame = fIdx;
      if (line.is_motion) {
        nextMotionFrame = fIdx;
      }
    } else {
      result.set(line.line_number, nextMotionFrame ?? nextAnyFrame);
    }
  }

  return result;
}

/**
 * Compute bounded virtualized slice `[startIndex, endIndex)` and exact top/bottom spacer heights
 * for fixed-height G-code debugger rows so 5,000+ line programs render ~20 DOM rows smoothly.
 */
export function computeVisibleLineWindow(opts: {
  totalCount: number;
  scrollTop: number;
  viewportHeight: number;
  rowHeight: number;
  overscan?: number;
}): VisibleLineWindow {
  const totalCount = Math.max(0, Math.trunc(opts.totalCount));
  if (totalCount === 0) {
    return {
      startIndex: 0,
      endIndex: 0,
      topSpacerPx: 0,
      bottomSpacerPx: 0,
      totalHeightPx: 0,
    };
  }
  const safeRow = Math.max(1, Number.isFinite(opts.rowHeight) ? opts.rowHeight : 22);
  const safeViewport = Math.max(
    safeRow,
    Number.isFinite(opts.viewportHeight) ? opts.viewportHeight : 230,
  );
  const safeOverscan = Math.max(
    0,
    Math.trunc(Number.isFinite(opts.overscan ?? 8) ? (opts.overscan ?? 8) : 8),
  );
  const totalHeightPx = totalCount * safeRow;
  const maxScroll = Math.max(0, totalHeightPx - safeViewport);
  const clampedScroll = Math.max(
    0,
    Math.min(Number.isFinite(opts.scrollTop) ? opts.scrollTop : 0, maxScroll),
  );

  const rawStart = Math.floor(clampedScroll / safeRow);
  const visibleCount = Math.ceil(safeViewport / safeRow);
  const startIndex = Math.max(0, rawStart - safeOverscan);
  const endIndex = Math.min(totalCount, rawStart + visibleCount + safeOverscan);

  const topSpacerPx = startIndex * safeRow;
  const bottomSpacerPx = Math.max(0, (totalCount - endIndex) * safeRow);
  return {
    startIndex,
    endIndex,
    topSpacerPx,
    bottomSpacerPx,
    totalHeightPx,
  };
}

/**
 * Return updated `scrollTop` to bring `lineIndex` into view when virtualized, or `null` if already visible.
 */
export function computeScrollTopForLineIndex(
  lineIndex: number,
  currentScrollTop: number,
  viewportHeight: number,
  rowHeight: number,
): number | null {
  if (!Number.isFinite(lineIndex) || lineIndex < 0) return null;
  const safeRow = Math.max(1, rowHeight);
  const safeViewport = Math.max(safeRow, viewportHeight);
  const rowTop = Math.trunc(lineIndex) * safeRow;
  const rowBottom = rowTop + safeRow;
  if (rowTop < currentScrollTop) {
    return rowTop;
  }
  if (rowBottom > currentScrollTop + safeViewport) {
    return Math.max(0, rowBottom - safeViewport);
  }
  return null;
}
