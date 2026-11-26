import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type {
  FeedMode,
  GcodeCompileRequestDTO,
  GcodeCompileResponseDTO,
  GcodeDialect,
  GcodeLineMapDTO,
  MachineCategory,
  SimStateFrame,
  WorkspaceGcodeSampleContentDTO,
  WorkspaceGcodeSampleDTO,
} from "../types/sim.ts";
import { GCODE_DIALECTS } from "../types/sim.ts";
import {
  buildPreviewLinesFromGcodeText,
  decodeGcodeBytes,
  findAdjacentMotionBlockFrame,
  findFrameForGcodeLine,
  formatFeedBadge,
  resolveActiveGcodeLine,
  summarizeSoftLimitWarnings,
} from "../utils/gcodeHelpers.ts";
import { isM6MachineCategory } from "../utils/m6ProcessHelpers.ts";

export interface GcodeDebuggerPanelProps {
  machineId: string;
  machineCategory?: MachineCategory;
  simState: SimStateFrame | null;
  wsConnected: boolean;
  breakpoints: ReadonlySet<number>;
  onToggleBreakpoint: (lineNumber: number) => void;
  onClearBreakpoints: () => void;
  onStepFrame: (frameIndex: number) => void;
  onProgramLoaded?: () => void;
}

const DIALECT_LABELS: Record<GcodeDialect, string> = {
  auto: "auto (detect)",
  grinder_4axis: "grinder_4axis (A→C)",
  iso_standard: "iso_standard",
  smc606_iec: "smc606_iec",
};

const COMPACT_INPUT_STYLE: React.CSSProperties = {
  width: "100%",
  boxSizing: "border-box",
  padding: "4px 6px",
  borderRadius: 5,
  border: "1px solid #334155",
  background: "#0f172a",
  color: "#f1f5f9",
  fontSize: 11,
  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
};

async function extractApiError(res: Response): Promise<string> {
  try {
    const text = await res.text();
    if (!text) return `HTTP ${res.status}`;
    try {
      const parsed = JSON.parse(text) as { detail?: unknown };
      if (typeof parsed.detail === "string") return parsed.detail;
      if (parsed.detail !== undefined) return JSON.stringify(parsed.detail);
    } catch {
      // plain text fallback
    }
    return text.slice(0, 260);
  } catch {
    return `HTTP ${res.status}`;
  }
}

function parseFiniteOrZero(raw: string): number {
  const n = parseFloat(raw);
  return Number.isFinite(n) ? n : 0;
}

function formatOffsetNumber(val: number | undefined): string {
  if (typeof val !== "number" || !Number.isFinite(val)) return "0";
  const rounded = Math.round(val * 1000) / 1000;
  return Object.is(rounded, -0) ? "0" : String(rounded);
}

function inferFeedModeFromMsteps(
  mstepsDoc: Record<string, unknown> | undefined,
  activeLine: number | null,
): FeedMode | null {
  if (!mstepsDoc || !Array.isArray(mstepsDoc.steps)) return null;
  const steps = mstepsDoc.steps as Array<Record<string, unknown>>;
  if (steps.length === 0) return null;
  if (activeLine !== null) {
    const matched = steps.find((s) => s?.source_line === activeLine);
    const fm = matched?.feed_mode;
    if (fm === "G93" || fm === "G94" || fm === "G95") return fm;
  }
  const firstFm = steps[0]?.feed_mode;
  return firstFm === "G93" || firstFm === "G94" || firstFm === "G95"
    ? firstFm
    : null;
}

function synthesizeLinesFromMstepsDoc(
  doc: Record<string, unknown>,
  totalFrames: number,
): GcodeLineMapDTO[] {
  if (!Array.isArray(doc.steps)) return [];
  const steps = doc.steps as Array<Record<string, unknown>>;
  const byLine = new Map<number, GcodeLineMapDTO>();
  let cursor = 0;
  const safeStepCount = Math.max(steps.length, 1);
  const estPerStep = Math.max(1, Math.floor(totalFrames / safeStepCount));

  for (const s of steps) {
    const lineNum =
      typeof s.source_line === "number" && Number.isFinite(s.source_line)
        ? s.source_line
        : byLine.size + 1;
    const text =
      typeof s.source_text === "string" ? s.source_text : `STEP ${String(s.step_id ?? lineNum)}`;
    if (!byLine.has(lineNum)) {
      const start = Math.min(cursor, Math.max(0, totalFrames - 1));
      const end = Math.min(start + estPerStep - 1, Math.max(0, totalFrames - 1));
      byLine.set(lineNum, {
        line_number: lineNum,
        text,
        first_frame_index: totalFrames > 0 ? start : null,
        last_frame_index: totalFrames > 0 ? end : null,
        is_motion: totalFrames > 0,
      });
      cursor = end + 1;
    }
  }
  return Array.from(byLine.values()).sort((a, b) => a.line_number - b.line_number);
}

export const GcodeDebuggerPanel: React.FC<GcodeDebuggerPanelProps> = ({
  machineId,
  machineCategory,
  simState,
  wsConnected,
  breakpoints,
  onToggleBreakpoint,
  onClearBreakpoints,
  onStepFrame,
  onProgramLoaded,
}) => {
  const defaultExpanded =
    machineCategory !== "pressbrake" && !isM6MachineCategory(machineCategory);
  const [expanded, setExpanded] = useState<boolean>(defaultExpanded);
  const [samples, setSamples] = useState<WorkspaceGcodeSampleDTO[]>([]);
  const [selectedSample, setSelectedSample] = useState<string>("");
  const [samplesLoading, setSamplesLoading] = useState<boolean>(false);

  const [programName, setProgramName] = useState<string>("custom_program.nc");
  const [gcodeText, setGcodeText] = useState<string>("");
  const [dialect, setDialect] = useState<GcodeDialect>("auto");
  const [g54X, setG54X] = useState<string>("0");
  const [g54Y, setG54Y] = useState<string>("0");
  const [g54Z, setG54Z] = useState<string>("0");

  const [compileResult, setCompileResult] =
    useState<GcodeCompileResponseDTO | null>(null);
  const [viewMode, setViewMode] = useState<"debugger" | "editor">("debugger");
  const [busy, setBusy] = useState<boolean>(false);
  const [errorText, setErrorText] = useState<string | null>(null);
  const [statusMessage, setStatusMessage] = useState<string | null>(null);

  const fileInputRef = useRef<HTMLInputElement | null>(null);
  const activeLineRef = useRef<HTMLDivElement | null>(null);

  // Reset compiled map when switching machines so stale frames never linger.
  useEffect(() => {
    setExpanded(defaultExpanded);
    setCompileResult(null);
    setErrorText(null);
    setStatusMessage(null);
    setG54X("0");
    setG54Y("0");
    setG54Z("0");
  }, [machineId, defaultExpanded]);

  const fetchSamples = useCallback(async (signal?: AbortSignal) => {
    setSamplesLoading(true);
    try {
      const res = await fetch("/api/gcode/workspace-samples", { signal });
      if (!res.ok) return;
      const list = (await res.json()) as WorkspaceGcodeSampleDTO[];
      if (Array.isArray(list)) {
        setSamples(list);
        setSelectedSample((prev) =>
          prev && list.some((s) => s.filename === prev)
            ? prev
            : (list[0]?.filename ?? ""),
        );
      }
    } catch (err) {
      if (err instanceof DOMException && err.name === "AbortError") return;
    } finally {
      setSamplesLoading(false);
    }
  }, []);

  useEffect(() => {
    const controller = new AbortController();
    void fetchSamples(controller.signal);
    return () => controller.abort();
  }, [fetchSamples]);

  const compileGcode = useCallback(
    async (opts?: {
      text?: string;
      name?: string;
      g54?: { X: number; Y: number; Z: number };
      autoFit?: boolean;
      touchOffTip?: boolean;
    }) => {
      const targetText = opts?.text ?? gcodeText;
      const targetName = (opts?.name ?? programName).trim() || "program.nc";
      if (!targetText.trim()) {
        setErrorText("Enter, paste, or load a G-code program first.");
        return;
      }

      const g54Offset = opts?.g54 ?? {
        X: parseFiniteOrZero(g54X),
        Y: parseFiniteOrZero(g54Y),
        Z: parseFiniteOrZero(g54Z),
      };
      const autoFit = Boolean(opts?.autoFit);
      const touchOffTip = Boolean(opts?.touchOffTip);

      setBusy(true);
      setErrorText(null);
      setStatusMessage(null);
      try {
        const payload: GcodeCompileRequestDTO = {
          gcode_text: targetText,
          program_name: targetName,
          dialect,
          wcs_offsets: { G54: g54Offset },
          axis_alias_map: {},
          auto_fit_wcs: autoFit,
          touch_off_workpiece_tip: touchOffTip,
          max_steps_per_block: 30,
          load_into_player: true,
        };

        const res = await fetch(
          `/api/machines/${encodeURIComponent(machineId)}/gcode/compile`,
          {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(payload),
          },
        );
        if (!res.ok) {
          const detail = await extractApiError(res);
          setErrorText(`Compile failed (${res.status}): ${detail}`);
          return;
        }

        const data = (await res.json()) as GcodeCompileResponseDTO;
        setCompileResult(data);
        setViewMode("debugger");

        const appliedG54 =
          data.applied_wcs_offsets?.G54 ??
          (touchOffTip
            ? data.suggested_touch_off_g54
            : autoFit
              ? data.suggested_auto_fit_g54
              : undefined);
        if (appliedG54) {
          setG54X(formatOffsetNumber(appliedG54.X));
          setG54Y(formatOffsetNumber(appliedG54.Y));
          setG54Z(formatOffsetNumber(appliedG54.Z));
        }

        setStatusMessage(
          `Loaded ${data.total_steps} steps (${data.total_frames} frames) onto ${machineId}.`,
        );
        onProgramLoaded?.();
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        setErrorText(`Compile request error: ${msg}`);
      } finally {
        setBusy(false);
      }
    },
    [dialect, g54X, g54Y, g54Z, gcodeText, machineId, onProgramLoaded, programName],
  );

  const handleLoadWorkspaceSample = useCallback(async () => {
    if (!selectedSample) return;
    setBusy(true);
    setErrorText(null);
    setStatusMessage(null);
    try {
      const res = await fetch(
        `/api/gcode/workspace-samples/${encodeURIComponent(selectedSample)}`,
      );
      if (!res.ok) {
        const detail = await extractApiError(res);
        setErrorText(`Sample load failed (${res.status}): ${detail}`);
        setBusy(false);
        return;
      }
      const data = (await res.json()) as WorkspaceGcodeSampleContentDTO;
      setProgramName(data.filename);
      setGcodeText(data.gcode_text);
      setG54X("0");
      setG54Y("0");
      setG54Z("0");
      await compileGcode({
        text: data.gcode_text,
        name: data.filename,
        g54: { X: 0, Y: 0, Z: 0 },
        autoFit: false,
      });
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setErrorText(`Failed to load sample: ${msg}`);
      setBusy(false);
    }
  }, [compileGcode, selectedSample]);

  const handleLoadMstepsDocument = useCallback(
    async (filename: string, rawDoc: Record<string, unknown>) => {
      setBusy(true);
      setErrorText(null);
      setStatusMessage(null);
      try {
        const endpoint = `/api/machines/${encodeURIComponent(machineId)}/msteps/load`;
        const docPayload =
          typeof rawDoc.msteps_doc === "object" && rawDoc.msteps_doc !== null
            ? (rawDoc.msteps_doc as Record<string, unknown>)
            : rawDoc;

        let res = await fetch(endpoint, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(docPayload),
        });
        if (res.status === 422) {
          res = await fetch(endpoint, {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ msteps_doc: docPayload }),
          });
        }
        if (!res.ok) {
          const detail = await extractApiError(res);
          setErrorText(`Load .msteps failed (${res.status}): ${detail}`);
          return;
        }

        const resp = (await res.json()) as Partial<GcodeCompileResponseDTO>;
        const totalFrames =
          typeof resp.total_frames === "number" ? resp.total_frames : 0;
        const lines =
          Array.isArray(resp.lines) && resp.lines.length > 0
            ? resp.lines
            : synthesizeLinesFromMstepsDoc(docPayload, totalFrames);

        setProgramName(filename);
        setGcodeText(lines.map((l) => l.text).join("\n"));
        setCompileResult({
          machine_id: resp.machine_id ?? machineId,
          program_name: resp.program_name ?? filename,
          resolved_dialect: resp.resolved_dialect ?? "msteps_json",
          applied_axis_aliases: resp.applied_axis_aliases ?? {},
          applied_wcs_offsets: resp.applied_wcs_offsets ?? {},
          suggested_auto_fit_g54: resp.suggested_auto_fit_g54 ?? {},
          program_bbox: resp.program_bbox ?? { min_axes: {}, max_axes: {} },
          total_lines: resp.total_lines ?? lines.length,
          total_steps:
            resp.total_steps ??
            (Array.isArray(docPayload.steps) ? docPayload.steps.length : lines.length),
          total_frames: totalFrames,
          estimated_duration_s:
            typeof resp.estimated_duration_s === "number"
              ? resp.estimated_duration_s
              : 0,
          soft_limit_warnings: Array.isArray(resp.soft_limit_warnings)
            ? resp.soft_limit_warnings
            : [],
          lines,
          msteps_doc: resp.msteps_doc ?? docPayload,
        });
        setViewMode("debugger");
        setStatusMessage(`Loaded .msteps (${totalFrames} frames) onto ${machineId}.`);
        onProgramLoaded?.();
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        setErrorText(`Failed to load .msteps: ${msg}`);
      } finally {
        setBusy(false);
      }
    },
    [machineId, onProgramLoaded],
  );

  const handleUploadFile = useCallback(
    async (e: React.ChangeEvent<HTMLInputElement>) => {
      const file = e.target.files?.[0];
      e.target.value = "";
      if (!file) return;

      try {
        const buf = await file.arrayBuffer();
        const decoded = decodeGcodeBytes(buf);
        const lower = file.name.toLowerCase();
        if (lower.endsWith(".msteps.json") || lower.endsWith(".json")) {
          const parsed = JSON.parse(decoded) as unknown;
          if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) {
            setErrorText("Invalid .msteps.json file: expected a JSON object.");
            return;
          }
          await handleLoadMstepsDocument(
            file.name,
            parsed as Record<string, unknown>,
          );
          return;
        }

        setProgramName(file.name);
        setGcodeText(decoded);
        setG54X("0");
        setG54Y("0");
        setG54Z("0");
        await compileGcode({
          text: decoded,
          name: file.name,
          g54: { X: 0, Y: 0, Z: 0 },
          autoFit: false,
        });
      } catch (err) {
        const msg = err instanceof Error ? err.message : String(err);
        setErrorText(`File import error: ${msg}`);
      }
    },
    [compileGcode, handleLoadMstepsDocument],
  );

  const handleExportMsteps = useCallback(() => {
    if (!compileResult?.msteps_doc) return;
    const stem = programName.replace(/\.[^.]+$/, "") || "program";
    const json = JSON.stringify(compileResult.msteps_doc, null, 2);
    const blob = new Blob([json], { type: "application/json" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `${stem}.msteps.json`;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    URL.revokeObjectURL(url);
  }, [compileResult?.msteps_doc, programName]);

  const handleAutoFitG54 = useCallback(() => {
    const suggested = compileResult?.suggested_auto_fit_g54;
    if (suggested && Object.keys(suggested).length > 0) {
      const nextG54 = {
        X: suggested.X ?? 0,
        Y: suggested.Y ?? 0,
        Z: suggested.Z ?? 0,
      };
      setG54X(formatOffsetNumber(nextG54.X));
      setG54Y(formatOffsetNumber(nextG54.Y));
      setG54Z(formatOffsetNumber(nextG54.Z));
      void compileGcode({ g54: nextG54, autoFit: false });
      return;
    }
    void compileGcode({ autoFit: true });
  }, [compileGcode, compileResult?.suggested_auto_fit_g54]);

  const handleTouchOffG54 = useCallback(() => {
    const suggested = compileResult?.suggested_touch_off_g54;
    if (suggested && Object.keys(suggested).length > 0) {
      const nextG54 = {
        X: suggested.X ?? 0,
        Y: suggested.Y ?? 0,
        Z: suggested.Z ?? 0,
      };
      setG54X(formatOffsetNumber(nextG54.X));
      setG54Y(formatOffsetNumber(nextG54.Y));
      setG54Z(formatOffsetNumber(nextG54.Z));
      void compileGcode({ g54: nextG54, autoFit: false, touchOffTip: false });
      return;
    }
    void compileGcode({ touchOffTip: true });
  }, [compileGcode, compileResult?.suggested_touch_off_g54]);

  const displayedLines = useMemo<GcodeLineMapDTO[]>(
    () =>
      compileResult
        ? compileResult.lines
        : buildPreviewLinesFromGcodeText(gcodeText),
    [compileResult, gcodeText],
  );

  const currentFrameIndex = simState?.frame_index ?? 0;

  const activeLine = useMemo(
    () =>
      resolveActiveGcodeLine(
        simState?.gcode_line,
        currentFrameIndex,
        compileResult?.lines ?? [],
      ),
    [simState?.gcode_line, currentFrameIndex, compileResult?.lines],
  );

  useEffect(() => {
    if (viewMode !== "debugger" || activeLine === null) return;
    activeLineRef.current?.scrollIntoView?.({ block: "nearest" });
  }, [activeLine, viewMode]);

  const prevBlockTarget = useMemo(
    () =>
      compileResult
        ? findAdjacentMotionBlockFrame(
            currentFrameIndex,
            compileResult.lines,
            "prev",
          )
        : null,
    [compileResult, currentFrameIndex],
  );

  const nextBlockTarget = useMemo(
    () =>
      compileResult
        ? findAdjacentMotionBlockFrame(
            currentFrameIndex,
            compileResult.lines,
            "next",
          )
        : null,
    [compileResult, currentFrameIndex],
  );

  const softLimitSummary = useMemo(
    () => summarizeSoftLimitWarnings(compileResult?.soft_limit_warnings ?? []),
    [compileResult?.soft_limit_warnings],
  );

  const activeFeedMode = useMemo(
    () =>
      simState?.feed_mode ??
      inferFeedModeFromMsteps(compileResult?.msteps_doc, activeLine),
    [simState?.feed_mode, compileResult?.msteps_doc, activeLine],
  );

  const aliasEntries = useMemo(
    () => Object.entries(compileResult?.applied_axis_aliases ?? {}),
    [compileResult?.applied_axis_aliases],
  );

  return (
    <section style={{ display: "flex", flexDirection: "column", gap: 8 }}>
      {/* Collapsible Header */}
      <button
        type="button"
        onClick={() => setExpanded((prev) => !prev)}
        style={{
          display: "flex",
          justifyContent: "space-between",
          alignItems: "center",
          gap: 6,
          width: "100%",
          padding: 0,
          background: "transparent",
          border: "none",
          cursor: "pointer",
          textAlign: "left",
        }}
      >
        <span
          style={{
            fontSize: 11,
            fontWeight: 600,
            textTransform: "uppercase",
            letterSpacing: "0.05em",
            color: "#94a3b8",
          }}
        >
          {expanded ? "▼" : "▶"} G-Code / CAM Debugger
        </span>
        <span
          style={{
            fontSize: 10,
            fontWeight: 700,
            fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
            padding: "2px 6px",
            borderRadius: 4,
            background: compileResult
              ? "rgba(16, 185, 129, 0.16)"
              : "#1e293b",
            border: `1px solid ${compileResult ? "#10b981" : "#334155"}`,
            color: compileResult ? "#6ee7b7" : "#94a3b8",
          }}
        >
          {compileResult
            ? activeLine !== null
              ? `L${activeLine} · ${compileResult.total_steps} steps`
              : `${compileResult.total_steps} steps`
            : "IDLE"}
        </span>
      </button>

      {expanded && (
        <div
          style={{
            padding: 10,
            background: "#1e293b",
            border: "1px solid #334155",
            borderRadius: 8,
            display: "flex",
            flexDirection: "column",
            gap: 8,
          }}
        >
          {/* Quick Source Bar: Workspace .nc Samples + Upload + Export */}
          <div style={{ display: "flex", flexDirection: "column", gap: 6 }}>
            <div style={{ display: "flex", gap: 6 }}>
              <select
                aria-label="Workspace G-code Sample"
                value={selectedSample}
                disabled={busy || samplesLoading || samples.length === 0}
                onChange={(e) => setSelectedSample(e.target.value)}
                style={{
                  flex: 1,
                  minWidth: 0,
                  padding: "5px 6px",
                  borderRadius: 5,
                  border: "1px solid #334155",
                  background: "#0f172a",
                  color: "#f1f5f9",
                  fontSize: 11,
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                {samples.length === 0 ? (
                  <option value="">
                    {samplesLoading ? "Scanning .nc samples..." : "No .nc samples"}
                  </option>
                ) : (
                  samples.map((s) => (
                    <option key={s.filename} value={s.filename}>
                      {s.filename} ({s.line_count}L)
                    </option>
                  ))
                )}
              </select>
              <button
                type="button"
                disabled={busy || !selectedSample}
                onClick={() => void handleLoadWorkspaceSample()}
                style={{
                  padding: "5px 9px",
                  borderRadius: 5,
                  border: "1px solid #0ea5e9",
                  background: busy || !selectedSample ? "#334155" : "#0284c7",
                  color: "#ffffff",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: busy || !selectedSample ? "not-allowed" : "pointer",
                  whiteSpace: "nowrap",
                }}
              >
                Load Sample
              </button>
            </div>

            <div style={{ display: "flex", gap: 6 }}>
              <input
                ref={fileInputRef}
                type="file"
                accept=".nc,.iso,.gcode,.txt,.json,.msteps,.msteps.json"
                onChange={(e) => void handleUploadFile(e)}
                style={{ display: "none" }}
              />
              <button
                type="button"
                disabled={busy}
                onClick={() => fileInputRef.current?.click()}
                style={{
                  flex: 1,
                  padding: "5px 8px",
                  borderRadius: 5,
                  border: "1px solid #475569",
                  background: "#0f172a",
                  color: "#e2e8f0",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: busy ? "wait" : "pointer",
                }}
              >
                Upload .nc/.iso/.msteps
              </button>
              <button
                type="button"
                disabled={!compileResult?.msteps_doc}
                onClick={handleExportMsteps}
                style={{
                  flex: 1,
                  padding: "5px 8px",
                  borderRadius: 5,
                  border: "1px solid #475569",
                  background: "#0f172a",
                  color: compileResult?.msteps_doc ? "#7dd3fc" : "#64748b",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: compileResult?.msteps_doc ? "pointer" : "not-allowed",
                }}
              >
                Export .msteps.json
              </button>
            </div>
          </div>

          {/* Dialect & G54 Work Offset Row */}
          <div style={{ display: "flex", flexDirection: "column", gap: 6 }}>
            <div
              style={{
                display: "grid",
                gridTemplateColumns: "1fr auto",
                gap: 6,
                alignItems: "end",
              }}
            >
              <label
                style={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 2,
                  fontSize: 10,
                  color: "#94a3b8",
                }}
              >
                <span>Dialect</span>
                <select
                  value={dialect}
                  disabled={busy}
                  onChange={(e) => setDialect(e.target.value as GcodeDialect)}
                  style={COMPACT_INPUT_STYLE}
                >
                  {GCODE_DIALECTS.map((d) => (
                    <option key={d} value={d}>
                      {DIALECT_LABELS[d]}
                    </option>
                  ))}
                </select>
              </label>

              <button
                type="button"
                disabled={busy || !gcodeText.trim()}
                onClick={handleAutoFitG54}
                title="Fill G54 from suggested_auto_fit_g54 and recompile into machine travel"
                style={{
                  padding: "5px 9px",
                  borderRadius: 5,
                  border: "1px solid #f59e0b",
                  background: "rgba(180, 83, 9, 0.35)",
                  color: !gcodeText.trim() ? "#94a3b8" : "#fde68a",
                  fontSize: 10.5,
                  fontWeight: 600,
                  cursor: busy || !gcodeText.trim() ? "not-allowed" : "pointer",
                  whiteSpace: "nowrap",
                }}
              >
                Auto-Fit G54
              </button>
            </div>

            <button
              type="button"
              disabled={busy || !gcodeText.trim()}
              onClick={handleTouchOffG54}
              title="Align G54 work datum (0,0,0) directly to workpiece stickout tip and wheel rim"
              style={{
                width: "100%",
                padding: "5px 9px",
                borderRadius: 5,
                border: "1px solid #06b6d4",
                background: "rgba(8, 145, 178, 0.25)",
                color: !gcodeText.trim() ? "#94a3b8" : "#a5f3fc",
                fontSize: 10.5,
                fontWeight: 600,
                cursor: busy || !gcodeText.trim() ? "not-allowed" : "pointer",
              }}
            >
              Touch-Off G54 to Workpiece Tip
            </button>

            <div
              style={{
                display: "grid",
                gridTemplateColumns: "repeat(3, 1fr)",
                gap: 6,
              }}
            >
              <label
                style={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 2,
                  fontSize: 10,
                  color: "#94a3b8",
                }}
              >
                <span>G54 X (mm)</span>
                <input
                  type="number"
                  step="any"
                  value={g54X}
                  disabled={busy}
                  onChange={(e) => setG54X(e.target.value)}
                  style={COMPACT_INPUT_STYLE}
                />
              </label>
              <label
                style={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 2,
                  fontSize: 10,
                  color: "#94a3b8",
                }}
              >
                <span>G54 Y (mm)</span>
                <input
                  type="number"
                  step="any"
                  value={g54Y}
                  disabled={busy}
                  onChange={(e) => setG54Y(e.target.value)}
                  style={COMPACT_INPUT_STYLE}
                />
              </label>
              <label
                style={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 2,
                  fontSize: 10,
                  color: "#94a3b8",
                }}
              >
                <span>G54 Z (mm)</span>
                <input
                  type="number"
                  step="any"
                  value={g54Z}
                  disabled={busy}
                  onChange={(e) => setG54Z(e.target.value)}
                  style={COMPACT_INPUT_STYLE}
                />
              </label>
            </div>

            <button
              type="button"
              disabled={busy || !gcodeText.trim()}
              onClick={() => void compileGcode()}
              style={{
                width: "100%",
                padding: "7px 10px",
                borderRadius: 6,
                border: "none",
                background: busy || !gcodeText.trim() ? "#334155" : "#0284c7",
                color: busy || !gcodeText.trim() ? "#94a3b8" : "#ffffff",
                fontSize: 11.5,
                fontWeight: 700,
                cursor: busy
                  ? "wait"
                  : !gcodeText.trim()
                    ? "not-allowed"
                    : "pointer",
              }}
            >
              {busy ? "Compiling & Loading..." : "Compile & Load to Machine"}
            </button>
          </div>

          {errorText && (
            <div
              style={{
                padding: "6px 8px",
                borderRadius: 5,
                background: "rgba(127, 29, 29, 0.65)",
                border: "1px solid #ef4444",
                color: "#fecaca",
                fontSize: 10.5,
                wordBreak: "break-word",
              }}
            >
              {errorText}
            </div>
          )}

          {statusMessage && !errorText && (
            <div
              style={{
                padding: "5px 8px",
                borderRadius: 5,
                background: "rgba(6, 78, 59, 0.45)",
                border: "1px solid #10b981",
                color: "#a7f3d0",
                fontSize: 10.5,
              }}
            >
              {statusMessage}
            </div>
          )}

          {/* Status & Telemetry Badges */}
          {compileResult && (
            <div
              style={{
                display: "flex",
                flexDirection: "column",
                gap: 5,
                padding: "6px 8px",
                borderRadius: 6,
                background: "#0f172a",
                border: "1px solid #334155",
                fontSize: 10.5,
              }}
            >
              <div style={{ display: "flex", gap: 5, flexWrap: "wrap" }}>
                <span
                  style={{
                    padding: "2px 6px",
                    borderRadius: 4,
                    background: "rgba(2, 132, 199, 0.22)",
                    border: "1px solid #0284c7",
                    color: "#7dd3fc",
                    fontWeight: 600,
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  {compileResult.resolved_dialect}
                </span>
                {aliasEntries.map(([src, dst]) => (
                  <span
                    key={`${src}-${dst}`}
                    style={{
                      padding: "2px 6px",
                      borderRadius: 4,
                      background: "rgba(168, 85, 247, 0.22)",
                      border: "1px solid #a855f7",
                      color: "#e9d5ff",
                      fontWeight: 600,
                      fontFamily:
                        "ui-monospace, SFMono-Regular, Menlo, monospace",
                    }}
                  >
                    Alias: {src} → {dst}
                  </span>
                ))}
                <span
                  style={{
                    padding: "2px 6px",
                    borderRadius: 4,
                    background: "rgba(16, 185, 129, 0.16)",
                    border: "1px solid #10b981",
                    color: "#6ee7b7",
                    fontWeight: 600,
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  {formatFeedBadge(activeFeedMode)}
                </span>
              </div>

              <div
                style={{
                  display: "flex",
                  justifyContent: "space-between",
                  color: "#cbd5e1",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  fontSize: 10,
                }}
              >
                <span>
                  {compileResult.total_steps} steps · {compileResult.total_frames}{" "}
                  frames
                </span>
                <span>{compileResult.estimated_duration_s.toFixed(1)} s</span>
              </div>
            </div>
          )}

          {/* Soft-Limit Warnings Banner */}
          {softLimitSummary.totalCount > 0 && (
            <div
              style={{
                padding: "7px 9px",
                borderRadius: 6,
                background: "rgba(120, 53, 15, 0.55)",
                border: "1px solid #f59e0b",
                color: "#fde68a",
                fontSize: 10.5,
                display: "flex",
                flexDirection: "column",
                gap: 4,
              }}
            >
              <div
                style={{
                  display: "flex",
                  justifyContent: "space-between",
                  alignItems: "center",
                  fontWeight: 700,
                  color: "#fcd34d",
                }}
              >
                <span>
                  ⚠ {softLimitSummary.totalCount} Soft-Limit Warning
                  {softLimitSummary.totalCount > 1 ? "s" : ""}
                </span>
              </div>
              <div
                style={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 2,
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  fontSize: 10,
                }}
              >
                {Object.entries(softLimitSummary.byAxis).map(([axis, info]) => (
                  <div key={axis}>
                    {axis}: {info.count}× [{info.minVal.toFixed(2)}..
                    {info.maxVal.toFixed(2)}] outside [{info.limitMin.toFixed(1)}
                    , {info.limitMax.toFixed(1)}]
                  </div>
                ))}
              </div>
              <button
                type="button"
                disabled={busy}
                onClick={handleAutoFitG54}
                style={{
                  marginTop: 2,
                  padding: "5px 8px",
                  borderRadius: 5,
                  border: "1px solid #fbbf24",
                  background: "#b45309",
                  color: "#ffffff",
                  fontSize: 10.5,
                  fontWeight: 700,
                  cursor: busy ? "wait" : "pointer",
                }}
              >
                Auto-Fit G54 into Travel
              </button>
            </div>
          )}

          {/* Debugger View vs Edit Raw G-Code Toggle */}
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "1fr 1fr",
              gap: 4,
              padding: 3,
              borderRadius: 6,
              background: "#0f172a",
              border: "1px solid #334155",
            }}
          >
            {(
              [
                { id: "debugger", label: "Debugger View" },
                { id: "editor", label: "Edit Raw G-Code" },
              ] as const
            ).map((tab) => {
              const active = viewMode === tab.id;
              return (
                <button
                  key={tab.id}
                  type="button"
                  onClick={() => setViewMode(tab.id)}
                  style={{
                    padding: "5px 6px",
                    borderRadius: 4,
                    border: active
                      ? "1px solid #38bdf8"
                      : "1px solid transparent",
                    background: active ? "#0284c7" : "transparent",
                    color: active ? "#ffffff" : "#94a3b8",
                    fontSize: 10.5,
                    fontWeight: 600,
                    cursor: "pointer",
                  }}
                >
                  {tab.label}
                </button>
              );
            })}
          </div>

          {viewMode === "editor" ? (
            <div style={{ display: "flex", flexDirection: "column", gap: 4 }}>
              <div
                style={{
                  display: "flex",
                  justifyContent: "space-between",
                  fontSize: 10,
                  color: "#94a3b8",
                }}
              >
                <span
                  style={{
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  {programName}
                </span>
                <span>
                  {gcodeText ? gcodeText.split(/\r?\n/).length : 0} lines
                </span>
              </div>
              <textarea
                aria-label="Raw G-code Editor"
                value={gcodeText}
                onChange={(e) => setGcodeText(e.target.value)}
                placeholder="; Load sample, upload .nc/.iso, or paste G-code here..."
                rows={10}
                spellCheck={false}
                style={{
                  width: "100%",
                  boxSizing: "border-box",
                  padding: 8,
                  borderRadius: 6,
                  border: "1px solid #334155",
                  background: "#0b1120",
                  color: "#e2e8f0",
                  fontSize: 10.5,
                  lineHeight: 1.45,
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  resize: "vertical",
                }}
              />
            </div>
          ) : (
            <div style={{ display: "flex", flexDirection: "column", gap: 6 }}>
              {/* Single-Block Step & Breakpoint Controls */}
              <div style={{ display: "flex", gap: 5 }}>
                <button
                  type="button"
                  disabled={!wsConnected || !prevBlockTarget}
                  onClick={() => {
                    if (prevBlockTarget) onStepFrame(prevBlockTarget.frameIndex);
                  }}
                  title={
                    prevBlockTarget
                      ? `Step to Line ${prevBlockTarget.lineNumber} (frame ${prevBlockTarget.frameIndex})`
                      : "No previous motion block"
                  }
                  style={{
                    flex: 1,
                    padding: "5px 6px",
                    borderRadius: 5,
                    border: "1px solid #334155",
                    background:
                      wsConnected && prevBlockTarget ? "#0f172a" : "#1e293b",
                    color:
                      wsConnected && prevBlockTarget ? "#e2e8f0" : "#64748b",
                    fontSize: 10.5,
                    fontWeight: 600,
                    cursor:
                      wsConnected && prevBlockTarget
                        ? "pointer"
                        : "not-allowed",
                  }}
                >
                  ⏮ Prev Block
                </button>
                <button
                  type="button"
                  disabled={!wsConnected || !nextBlockTarget}
                  onClick={() => {
                    if (nextBlockTarget) onStepFrame(nextBlockTarget.frameIndex);
                  }}
                  title={
                    nextBlockTarget
                      ? `Step to Line ${nextBlockTarget.lineNumber} (frame ${nextBlockTarget.frameIndex})`
                      : "No next motion block"
                  }
                  style={{
                    flex: 1,
                    padding: "5px 6px",
                    borderRadius: 5,
                    border: "1px solid #334155",
                    background:
                      wsConnected && nextBlockTarget ? "#0f172a" : "#1e293b",
                    color:
                      wsConnected && nextBlockTarget ? "#e2e8f0" : "#64748b",
                    fontSize: 10.5,
                    fontWeight: 600,
                    cursor:
                      wsConnected && nextBlockTarget
                        ? "pointer"
                        : "not-allowed",
                  }}
                >
                  ⏭ Next Block
                </button>
                <button
                  type="button"
                  disabled={breakpoints.size === 0}
                  onClick={onClearBreakpoints}
                  style={{
                    padding: "5px 8px",
                    borderRadius: 5,
                    border: "1px solid #334155",
                    background: "#0f172a",
                    color: breakpoints.size > 0 ? "#fca5a5" : "#64748b",
                    fontSize: 10.5,
                    fontWeight: 600,
                    cursor: breakpoints.size > 0 ? "pointer" : "not-allowed",
                  }}
                >
                  Clear Breakpoints
                  {breakpoints.size > 0 ? ` (${breakpoints.size})` : ""}
                </button>
              </div>

              {/* Synchronized Line Table */}
              <div
                style={{
                  maxHeight: 230,
                  overflowY: "auto",
                  borderRadius: 6,
                  border: "1px solid #334155",
                  background: "#0b1120",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  fontSize: 10.5,
                }}
              >
                {displayedLines.length === 0 ? (
                  <div
                    style={{
                      padding: 12,
                      color: "#64748b",
                      textAlign: "center",
                    }}
                  >
                    Load a workspace sample, upload .nc/.iso, or switch to Edit
                    Raw G-Code.
                  </div>
                ) : (
                  displayedLines.map((line) => {
                    const isActive = activeLine === line.line_number;
                    const isCrash = Boolean(simState?.has_fatal_crash);
                    const hasBp = breakpoints.has(line.line_number);
                    const targetFrame = compileResult
                      ? findFrameForGcodeLine(
                          line.line_number,
                          compileResult.lines,
                        )
                      : null;
                    const clickable = wsConnected && targetFrame !== null;

                    const rowBg = isActive
                      ? isCrash
                        ? "rgba(239, 68, 68, 0.28)"
                        : "rgba(16, 185, 129, 0.22)"
                      : "transparent";
                    const borderLeftColor = isActive
                      ? isCrash
                        ? "#ef4444"
                        : "#10b981"
                      : "transparent";
                    const textColor = isActive
                      ? isCrash
                        ? "#fecaca"
                        : "#6ee7b7"
                      : line.is_motion
                        ? "#e2e8f0"
                        : "#64748b";

                    return (
                      <div
                        key={line.line_number}
                        ref={isActive ? activeLineRef : undefined}
                        style={{
                          display: "grid",
                          gridTemplateColumns: "20px 30px 1fr",
                          alignItems: "center",
                          gap: 4,
                          padding: "2px 6px 2px 3px",
                          background: rowBg,
                          borderLeft: `3px solid ${borderLeftColor}`,
                          borderBottom: "1px solid rgba(30, 41, 59, 0.55)",
                        }}
                      >
                        <button
                          type="button"
                          onClick={() => onToggleBreakpoint(line.line_number)}
                          title={
                            hasBp
                              ? `Remove breakpoint on line ${line.line_number}`
                              : `Set breakpoint on line ${line.line_number}`
                          }
                          aria-label={`Toggle breakpoint line ${line.line_number}`}
                          style={{
                            padding: 0,
                            background: "transparent",
                            border: "none",
                            cursor: "pointer",
                            fontSize: 11,
                            lineHeight: 1,
                            color: hasBp ? "#ef4444" : "#334155",
                            textAlign: "center",
                          }}
                        >
                          {hasBp ? "●" : "○"}
                        </button>
                        <span
                          style={{
                            textAlign: "right",
                            color: isActive ? textColor : "#64748b",
                            userSelect: "none",
                            fontSize: 10,
                          }}
                        >
                          {line.line_number}
                        </span>
                        <button
                          type="button"
                          disabled={!clickable}
                          onClick={() => {
                            if (targetFrame !== null) {
                              onStepFrame(targetFrame);
                            }
                          }}
                          title={
                            targetFrame !== null
                              ? `Jump to frame ${targetFrame}`
                              : undefined
                          }
                          style={{
                            padding: "1px 2px",
                            background: "transparent",
                            border: "none",
                            textAlign: "left",
                            color: textColor,
                            fontFamily: "inherit",
                            fontSize: "inherit",
                            fontWeight: isActive ? 700 : 400,
                            cursor: clickable ? "pointer" : "default",
                            overflow: "hidden",
                            textOverflow: "ellipsis",
                            whiteSpace: "pre",
                          }}
                        >
                          {line.text || " "}
                        </button>
                      </div>
                    );
                  })
                )}
              </div>
            </div>
          )}
        </div>
      )}
    </section>
  );
};
