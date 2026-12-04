import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type {
  CamSynthesisMode,
  CertificationDatumMode,
  FeedMode,
  FlutingEndGeometryMode,
  GcodeCompileRequestDTO,
  GcodeCompileResponseDTO,
  GcodeDialect,
  GcodeLineMapDTO,
  GrinderCamSynthesizeRequestDTO,
  GrinderCamSynthesizeResponseDTO,
  GrinderCertificationReportDTO,
  GrinderCertificationRunRequestDTO,
  GrinderToolRecipeDTO,
  GrinderWheelRecipeDTO,
  MachineCategory,
  MrAe20DualWheelSummaryDTO,
  MrAe20ProbingSummaryDTO,
  MrAe20RegrindSubMode,
  SimStateFrame,
  Smc600PackageSummaryDTO,
  Smc600PvtPackageSummaryDTO,
  WorkspaceGcodeSampleContentDTO,
  WorkspaceGcodeSampleDTO,
  WorkspaceGrinderLibraryDTO,
} from "../types/sim.ts";
import { CERTIFICATION_DATUM_MODES, GCODE_DIALECTS } from "../types/sim.ts";
import {
  buildSmc600PackageArtifactUrl,
  buildSmc600PvtArtifactUrl,
  buildTargetsFromRecipe,
  computeRecommendedTargetsForFluteCount,
  detectPitchMode,
  formatFluteAnglesCsv,
  formatMrAe20DualWheelMetrics,
  formatMrAe20ProbingSummary,
  formatSmc600PackageBadge,
  formatSmc600PvtBadge,
  isBallNoseSynthesisMode,
  isFlutingFromSolidSynthesisMode,
  isMrAe20DualWheelMachine,
  isMrAe20DualWheelSynthesisMode,
  isSmc600PackageReadyForExport,
  isSmc600PvtReadyForExport,
  normalizeBallNoseSynthesisInputs,
  normalizeEndfaceSynthesisInputs,
  normalizeFlutingFromSolidInputs,
  normalizeHelicalSynthesisInputs,
  normalizeMrAe20DualWheelInputs,
  parseFluteAnglesCsv,
} from "../utils/certificationHelpers.ts";
import {
  buildLineToFrameMap,
  buildPreviewLinesFromGcodeText,
  computeScrollTopForLineIndex,
  computeVisibleLineWindow,
  decodeGcodeBytes,
  findAdjacentMotionBlockFrame,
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
  certifying?: boolean;
  synthesizing?: boolean;
  onRunCertification?: (
    req: GrinderCertificationRunRequestDTO,
  ) => Promise<GrinderCertificationReportDTO | null>;
  onSynthesizeCam?: (
    req: GrinderCamSynthesizeRequestDTO,
  ) => Promise<GrinderCamSynthesizeResponseDTO | null>;
  onSynthesizeHelicalCam?: (
    req: GrinderCamSynthesizeRequestDTO,
  ) => Promise<GrinderCamSynthesizeResponseDTO | null>;
  onSynthesizeBallNoseCam?: (
    req: GrinderCamSynthesizeRequestDTO,
  ) => Promise<GrinderCamSynthesizeResponseDTO | null>;
  onSynthesizeFlutingFromSolidCam?: (
    req: GrinderCamSynthesizeRequestDTO,
  ) => Promise<GrinderCamSynthesizeResponseDTO | null>;
  onSynthesizeMrAe20DualWheelCam?: (
    req: GrinderCamSynthesizeRequestDTO,
  ) => Promise<GrinderCamSynthesizeResponseDTO | null>;
  onRegisterQuickCertify?: (trigger: (() => Promise<void>) | null) => void;
}

const DATUM_MODE_LABELS: Record<CertificationDatumMode, string> = {
  auto_probe_and_touch_off: "Auto Probe LTC0 (<0.1µm) + Touch-Off G54",
  touch_off_only: "Touch-Off G54 Only (No Probe)",
  raw_wcs: "Raw WCS (As-Programmed G54)",
};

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
  certifying = false,
  synthesizing = false,
  onRunCertification,
  onSynthesizeCam,
  onSynthesizeHelicalCam,
  onSynthesizeBallNoseCam,
  onSynthesizeFlutingFromSolidCam,
  onSynthesizeMrAe20DualWheelCam,
  onRegisterQuickCertify,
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

  // M10.5 Grinder CAM Certification Quick-Run Config
  const [wsTools, setWsTools] = useState<GrinderToolRecipeDTO[]>([]);
  const [wsWheels, setWsWheels] = useState<GrinderWheelRecipeDTO[]>([]);
  const [selectedToolRecipeId, setSelectedToolRecipeId] = useState<string>(
    "10mm_4flute_standard",
  );
  const [selectedWheelRecipeId, setSelectedWheelRecipeId] =
    useState<string>("");
  const [fluteAnglesCsv, setFluteAnglesCsv] = useState<string>(
    "0, 90, 180, 270",
  );
  const [c0DatumInput, setC0DatumInput] = useState<string>("0");
  const [targetPrimaryInput, setTargetPrimaryInput] = useState<string>("8.0");
  const [targetSecondaryInput, setTargetSecondaryInput] =
    useState<string>("20.0");
  const [targetLandInput, setTargetLandInput] = useState<string>("1.0");
  const [certDatumMode, setCertDatumMode] = useState<CertificationDatumMode>(
    "auto_probe_and_touch_off",
  );
  const [roughPassesInput, setRoughPassesInput] = useState<string>("2");
  const [finishPassesInput, setFinishPassesInput] = useState<string>("1");
  const [cutFeedInput, setCutFeedInput] = useState<string>("240");
  const [helixAngleInput, setHelixAngleInput] = useState<string>("35.0");
  const [cornerRadiusInput, setCornerRadiusInput] = useState<string>("1.5");
  const [chamferWidthInput, setChamferWidthInput] = useState<string>("0.75");
  const [chamferAngleInput, setChamferAngleInput] = useState<string>("45.0");
  const [radialRakeInput, setRadialRakeInput] = useState<string>("10.0");
  const [coreTaperInput, setCoreTaperInput] = useState<string>("0.6");
  const [endGeometryMode, setEndGeometryMode] =
    useState<FlutingEndGeometryMode>("flat_end");
  const [reliefWheelRecipeId, setReliefWheelRecipeId] = useState<string>("");
  const [stickoutOffsetInput, setStickoutOffsetInput] = useState<string>("0.0");
  const [actualC0Input, setActualC0Input] = useState<string>("0.0");
  const [wheel1WearInput, setWheel1WearInput] = useState<string>("0.0");
  const [wheel2WearInput, setWheel2WearInput] = useState<string>("0.0");
  const [wheel2WidthInput, setWheel2WidthInput] = useState<string>("10.0");
  const [mrAe20SubMode, setMrAe20SubMode] = useState<MrAe20RegrindSubMode>(
    "complete_single_setup_regrind",
  );
  const [verifyAllFlutesIntegrity, setVerifyAllFlutesIntegrity] =
    useState<boolean>(true);
  const [includeDualWheelChamfer, setIncludeDualWheelChamfer] =
    useState<boolean>(false);
  const [camSynthesisMode, setCamSynthesisMode] = useState<CamSynthesisMode>(
    isMrAe20DualWheelMachine(machineId) ? "mr_ae20_dualwheel_m16" : "endface_m11",
  );
  const [latestSmc600Pkg, setLatestSmc600Pkg] = useState<{
    verdict: "PASS" | "FAIL";
    pkg: Smc600PackageSummaryDTO | null;
  } | null>(null);
  const [latestPvtPkg, setLatestPvtPkg] = useState<{
    verdict: "PASS" | "FAIL";
    pvt: Smc600PvtPackageSummaryDTO | null;
  } | null>(null);
  const [latestDualWheelTelemetry, setLatestDualWheelTelemetry] = useState<{
    probing: MrAe20ProbingSummaryDTO | null;
    dualwheel: MrAe20DualWheelSummaryDTO | null;
  } | null>(null);

  const [compileResult, setCompileResult] =
    useState<GcodeCompileResponseDTO | null>(null);
  const [viewMode, setViewMode] = useState<"debugger" | "editor">("debugger");
  const [busy, setBusy] = useState<boolean>(false);
  const [errorText, setErrorText] = useState<string | null>(null);
  const [statusMessage, setStatusMessage] = useState<string | null>(null);

  const fileInputRef = useRef<HTMLInputElement | null>(null);
  const debuggerScrollRef = useRef<HTMLDivElement | null>(null);
  const [debuggerScrollTop, setDebuggerScrollTop] = useState<number>(0);
  const manualTargetLandRef = useRef<boolean>(false);
  const manualTargetSecRef = useRef<boolean>(false);
  const lastAppliedFluteCountRef = useRef<number>(4);

  const applyToolRecipeDefaults = useCallback((recipe: GrinderToolRecipeDTO) => {
    manualTargetLandRef.current = false;
    manualTargetSecRef.current = false;
    lastAppliedFluteCountRef.current = recipe.flute_c_angles_deg.length;
    setFluteAnglesCsv(formatFluteAnglesCsv(recipe.flute_c_angles_deg));
    setC0DatumInput(String(recipe.c0_datum_deg ?? 0));
    setTargetPrimaryInput(String(recipe.primary_clearance_deg));
    setTargetSecondaryInput(
      recipe.secondary_clearance_deg !== null &&
        recipe.secondary_clearance_deg !== undefined
        ? String(recipe.secondary_clearance_deg)
        : "",
    );
    setTargetLandInput(String(recipe.primary_land_width_mm));
    setHelixAngleInput(String(recipe.helix_angle_deg ?? 35.0));
  }, []);

  useEffect(() => {
    if (machineCategory !== "grinder") return;
    const controller = new AbortController();
    void fetch("/api/grinder/workspace-library", { signal: controller.signal })
      .then(async (res) => {
        if (!res.ok) return;
        const data = (await res.json()) as WorkspaceGrinderLibraryDTO;
        const tools = Array.isArray(data.tools) ? data.tools : [];
        const wheels = Array.isArray(data.wheels) ? data.wheels : [];
        setWsTools(tools);
        setWsWheels(wheels);
        if (tools.length > 0) {
          const preferred =
            tools.find((t) => t.recipe_id === "10mm_4flute_standard") ??
            tools[0];
          setSelectedToolRecipeId(preferred.recipe_id);
          applyToolRecipeDefaults(preferred);
        }
      })
      .catch(() => {
        // Ignore transient fetch cancellations
      });
    return () => controller.abort();
  }, [machineCategory, applyToolRecipeDefaults]);

  // Reset compiled map when switching machines so stale frames never linger.
  useEffect(() => {
    setExpanded(defaultExpanded);
    setCompileResult(null);
    setLatestSmc600Pkg(null);
    setLatestPvtPkg(null);
    setLatestDualWheelTelemetry(null);
    setCamSynthesisMode((prev) => {
      if (isMrAe20DualWheelMachine(machineId)) return "mr_ae20_dualwheel_m16";
      return prev === "mr_ae20_dualwheel_m16" ? "endface_m11" : prev;
    });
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

  const parsedFluteAngles = useMemo(
    () => parseFluteAnglesCsv(fluteAnglesCsv),
    [fluteAnglesCsv],
  );

  const activePitchMode = useMemo(() => {
    if (!parsedFluteAngles.valid || parsedFluteAngles.angles.length === 0) {
      const matched = wsTools.find((t) => t.recipe_id === selectedToolRecipeId);
      return matched?.pitch_mode ?? "equal";
    }
    return detectPitchMode(parsedFluteAngles.angles);
  }, [parsedFluteAngles, selectedToolRecipeId, wsTools]);

  const handleSelectToolRecipe = useCallback(
    (nextRecipeId: string) => {
      setSelectedToolRecipeId(nextRecipeId);
      const matched = wsTools.find((t) => t.recipe_id === nextRecipeId);
      if (matched) {
        applyToolRecipeDefaults(matched);
      }
    },
    [applyToolRecipeDefaults, wsTools],
  );

  const handleCertifyCam = useCallback(async () => {
    if (!onRunCertification) return;
    if (!parsedFluteAngles.valid) {
      setErrorText(parsedFluteAngles.error ?? "Invalid flute C angles.");
      return;
    }
    const hasInlineGcode = gcodeText.trim().length > 0;
    if (!hasInlineGcode && !selectedSample) {
      setErrorText(
        "Select a workspace .nc sample or enter G-code before certifying CAM.",
      );
      return;
    }

    const matchedRecipe = wsTools.find(
      (t) => t.recipe_id === selectedToolRecipeId,
    );
    const primVal = parseFloat(targetPrimaryInput);
    const secTrimmed = targetSecondaryInput.trim();
    const secVal = secTrimmed.length > 0 ? parseFloat(secTrimmed) : null;
    const landVal = parseFloat(targetLandInput);

    const baseTargets = matchedRecipe
      ? buildTargetsFromRecipe(matchedRecipe)
      : {
          target_primary_clearance_deg: 8.0,
          primary_tol_deg: 0.5,
          target_secondary_clearance_deg: 20.0,
          secondary_tol_deg: 0.8,
          target_land_width_mm: 1.0,
          land_tol_mm: 0.15,
          min_land_width_mm: 0.3,
          max_apex_drop_mm: 0.25,
        };

    const targetsPayload = {
      ...baseTargets,
      target_primary_clearance_deg:
        Number.isFinite(primVal) && primVal > 0
          ? primVal
          : baseTargets.target_primary_clearance_deg,
      target_secondary_clearance_deg:
        secVal === null
          ? null
          : Number.isFinite(secVal) && secVal > 0
            ? secVal
            : baseTargets.target_secondary_clearance_deg,
      target_land_width_mm:
        Number.isFinite(landVal) && landVal > 0
          ? landVal
          : baseTargets.target_land_width_mm,
    };

    const reqPayload: GrinderCertificationRunRequestDTO = {
      gcode_text: hasInlineGcode ? gcodeText : null,
      workspace_sample_filename: hasInlineGcode ? null : selectedSample,
      program_name: hasInlineGcode
        ? programName.trim() || "program.nc"
        : selectedSample,
      tool_recipe_id: selectedToolRecipeId || "10mm_4flute_standard",
      flute_c_angles_deg:
        parsedFluteAngles.angles.length > 0 ? parsedFluteAngles.angles : null,
      c0_datum_deg: parseFiniteOrZero(c0DatumInput),
      wheel_recipe_id: selectedWheelRecipeId || null,
      targets: targetsPayload,
      datum_mode: certDatumMode,
      wcs_offsets:
        certDatumMode === "raw_wcs"
          ? {
              G54: {
                X: parseFiniteOrZero(g54X),
                Y: parseFiniteOrZero(g54Y),
                Z: parseFiniteOrZero(g54Z),
              },
            }
          : null,
      max_steps_per_block: 4,
      sync_to_session: true,
      allow_live_hardware: false,
    };

    setErrorText(null);
    setStatusMessage(null);
    const report = await onRunCertification(reqPayload);
    if (!report) return;
    setLatestSmc600Pkg({
      verdict: report.verdict,
      pkg: report.smc600_package ?? null,
    });
    setLatestPvtPkg({
      verdict: report.verdict,
      pvt: report.pvt_package ?? null,
    });

    if (report.compile_result) {
      setCompileResult(report.compile_result);
      setViewMode("debugger");
      if (!hasInlineGcode && report.compile_result.lines.length > 0) {
        setProgramName(report.program_name);
        setGcodeText(report.compile_result.lines.map((l) => l.text).join("\n"));
      }
    }
    const appliedG54 = report.datum_summary?.applied_g54;
    if (appliedG54) {
      setG54X(formatOffsetNumber(appliedG54.X));
      setG54Y(formatOffsetNumber(appliedG54.Y));
      setG54Z(formatOffsetNumber(appliedG54.Z));
    }
    setStatusMessage(
      `[${report.verdict}] ${report.program_name} · ${report.flute_results.filter((f) => f.flute_pass).length}/${report.flute_results.length} flutes OK (${report.elapsed_wall_s.toFixed(2)}s)`,
    );
  }, [
    c0DatumInput,
    certDatumMode,
    g54X,
    g54Y,
    g54Z,
    gcodeText,
    onRunCertification,
    parsedFluteAngles,
    programName,
    selectedSample,
    selectedToolRecipeId,
    selectedWheelRecipeId,
    targetLandInput,
    targetPrimaryInput,
    targetSecondaryInput,
    wsTools,
  ]);

  const handleSynthesizeAndCertifyCam = useCallback(async () => {
    const isDualWheel = isMrAe20DualWheelSynthesisMode(camSynthesisMode);
    const isFluting = isFlutingFromSolidSynthesisMode(camSynthesisMode);
    const isBallNose = isBallNoseSynthesisMode(camSynthesisMode);
    const isHelical =
      camSynthesisMode === "helical_od_gash" ||
      camSynthesisMode === "complete_regrind";
    if (isDualWheel) {
      if (!onSynthesizeMrAe20DualWheelCam && !onSynthesizeCam) return;
    } else if (isFluting) {
      if (!onSynthesizeFlutingFromSolidCam && !onSynthesizeCam) return;
    } else if (isBallNose) {
      if (!onSynthesizeBallNoseCam && !onSynthesizeCam) return;
    } else if (isHelical) {
      if (!onSynthesizeHelicalCam && !onSynthesizeCam) return;
    } else if (!onSynthesizeCam) {
      return;
    }
    if (!parsedFluteAngles.valid) {
      setErrorText(parsedFluteAngles.error ?? "Invalid flute C angles.");
      return;
    }

    const matchedRecipe = wsTools.find(
      (t) => t.recipe_id === selectedToolRecipeId,
    );
    const primVal = parseFloat(targetPrimaryInput);
    const secTrimmed = targetSecondaryInput.trim();
    const secVal = secTrimmed.length > 0 ? parseFloat(secTrimmed) : null;
    const landVal = parseFloat(targetLandInput);

    const baseTargets = matchedRecipe
      ? buildTargetsFromRecipe(matchedRecipe)
      : {
          target_primary_clearance_deg: 8.0,
          primary_tol_deg: 0.5,
          target_secondary_clearance_deg: 20.0,
          secondary_tol_deg: 0.8,
          target_land_width_mm: 1.0,
          land_tol_mm: 0.15,
          min_land_width_mm: 0.3,
          max_apex_drop_mm: 0.25,
        };

    const targetsPayload = {
      ...baseTargets,
      target_primary_clearance_deg:
        Number.isFinite(primVal) && primVal > 0
          ? primVal
          : baseTargets.target_primary_clearance_deg,
      target_secondary_clearance_deg:
        secVal === null
          ? null
          : Number.isFinite(secVal) && secVal > 0
            ? secVal
            : baseTargets.target_secondary_clearance_deg,
      target_land_width_mm:
        Number.isFinite(landVal) && landVal > 0
          ? landVal
          : baseTargets.target_land_width_mm,
    };

    const dualWheelTech = isDualWheel
      ? normalizeMrAe20DualWheelInputs({
          regrindSubModeRaw: mrAe20SubMode,
          verifyAllFlutesIntegrity,
          includeCornerChamfer: includeDualWheelChamfer,
          chamferWidthRaw: chamferWidthInput,
          chamferAngleRaw: chamferAngleInput,
          stickoutOffsetRaw: stickoutOffsetInput,
          actualC0Raw: actualC0Input,
          wheel1WearRaw: wheel1WearInput,
          wheel2WearRaw: wheel2WearInput,
          wheel2WidthRaw: wheel2WidthInput,
          roughPassesRaw: roughPassesInput,
          finishPassesRaw: finishPassesInput,
          cutFeedRaw: cutFeedInput,
          helixAngleRaw: helixAngleInput,
        })
      : null;
    const fluteTech = isFluting
      ? normalizeFlutingFromSolidInputs({
          cycleModeRaw: camSynthesisMode,
          endGeometryModeRaw: endGeometryMode,
          targetRadialRakeRaw: radialRakeInput,
          coreTaperDegRaw: coreTaperInput,
          cornerRadiusRaw: cornerRadiusInput,
          chamferWidthRaw: chamferWidthInput,
          chamferAngleRaw: chamferAngleInput,
          reliefWheelRecipeIdRaw: reliefWheelRecipeId,
          roughPassesRaw: roughPassesInput,
          finishPassesRaw: finishPassesInput,
          cutFeedRaw: cutFeedInput,
          helixAngleRaw: helixAngleInput,
        })
      : null;
    const ballTech = isBallNose
      ? normalizeBallNoseSynthesisInputs({
          cycleModeRaw: camSynthesisMode,
          cornerRadiusRaw: cornerRadiusInput,
          chamferWidthRaw: chamferWidthInput,
          chamferAngleRaw: chamferAngleInput,
          roughPassesRaw: roughPassesInput,
          finishPassesRaw: finishPassesInput,
          cutFeedRaw: cutFeedInput,
          helixAngleRaw: helixAngleInput,
          includeBallGash: true,
        })
      : null;
    const helTech = isHelical
      ? normalizeHelicalSynthesisInputs({
          cycleModeRaw: camSynthesisMode,
          roughPassesRaw: roughPassesInput,
          finishPassesRaw: finishPassesInput,
          cutFeedRaw: cutFeedInput,
          helixAngleRaw: helixAngleInput,
          includeEndGash: true,
        })
      : null;
    const tech =
      dualWheelTech ??
      fluteTech ??
      ballTech ??
      helTech ??
      normalizeEndfaceSynthesisInputs({
        roughPassesRaw: roughPassesInput,
        finishPassesRaw: finishPassesInput,
        cutFeedRaw: cutFeedInput,
      });

    const reqPayload: GrinderCamSynthesizeRequestDTO = {
      program_name: isDualWheel
        ? `m16_dualwheel_${machineId}_${selectedToolRecipeId || "endmill"}.nc`
        : isFluting
          ? `m15_${camSynthesisMode}_${machineId}_${selectedToolRecipeId || "endmill"}.nc`
          : isBallNose
            ? `m14_${camSynthesisMode}_${machineId}_${selectedToolRecipeId || "endmill"}.nc`
            : isHelical
              ? `m13_${camSynthesisMode}_${machineId}_${selectedToolRecipeId || "endmill"}.nc`
              : `m11_${machineId}_${selectedToolRecipeId || "endmill"}.nc`,
      tool_recipe_id: selectedToolRecipeId || "10mm_4flute_standard",
      flute_c_angles_deg:
        parsedFluteAngles.angles.length > 0 ? parsedFluteAngles.angles : null,
      c0_datum_deg: parseFiniteOrZero(c0DatumInput),
      wheel_recipe_id: selectedWheelRecipeId || null,
      ...(dualWheelTech
        ? {
            cycle_mode: dualWheelTech.cycle_mode,
            verify_all_flutes_integrity:
              dualWheelTech.verify_all_flutes_integrity,
            include_corner_chamfer: dualWheelTech.include_corner_chamfer,
            ...(typeof dualWheelTech.chamfer_width_mm === "number"
              ? { chamfer_width_mm: dualWheelTech.chamfer_width_mm }
              : {}),
            ...(typeof dualWheelTech.chamfer_angle_deg === "number"
              ? { chamfer_angle_deg: dualWheelTech.chamfer_angle_deg }
              : {}),
            helix_angle_deg:
              typeof dualWheelTech.helix_angle_deg === "number"
                ? dualWheelTech.helix_angle_deg
                : null,
            stickout_offset_mm: dualWheelTech.stickout_offset_mm,
            actual_c0_deg: dualWheelTech.actual_c0_deg,
            wheel1_wear_mm: dualWheelTech.wheel1_wear_mm,
            wheel2_wear_mm: dualWheelTech.wheel2_wear_mm,
            wheel2_width_mm: dualWheelTech.wheel2_width_mm,
            include_pvt_package: dualWheelTech.cycle_mode !== "endface_only",
          }
        : fluteTech
        ? {
            helix_angle_deg:
              typeof fluteTech.helix_angle_deg === "number"
                ? fluteTech.helix_angle_deg
                : null,
            cycle_mode: fluteTech.cycle_mode,
            end_geometry_mode: fluteTech.end_geometry_mode,
            target_radial_rake_deg: fluteTech.target_radial_rake_deg,
            core_taper_deg: fluteTech.core_taper_deg,
            corner_radius_mm: fluteTech.corner_radius_mm,
            ...(typeof fluteTech.chamfer_width_mm === "number"
              ? { chamfer_width_mm: fluteTech.chamfer_width_mm }
              : {}),
            ...(typeof fluteTech.chamfer_angle_deg === "number"
              ? { chamfer_angle_deg: fluteTech.chamfer_angle_deg }
              : {}),
            relief_wheel_recipe_id: fluteTech.relief_wheel_recipe_id ?? null,
            allow_4axis_manual_swivel_setup: true,
            include_pvt_package: true,
          }
        : ballTech
          ? {
              helix_angle_deg:
                typeof ballTech.helix_angle_deg === "number"
                  ? ballTech.helix_angle_deg
                  : null,
              cycle_mode: ballTech.cycle_mode,
              corner_radius_mm: ballTech.corner_radius_mm,
              ...(typeof ballTech.chamfer_width_mm === "number"
                ? { chamfer_width_mm: ballTech.chamfer_width_mm }
                : {}),
              ...(typeof ballTech.chamfer_angle_deg === "number"
                ? { chamfer_angle_deg: ballTech.chamfer_angle_deg }
                : {}),
              include_ball_gash: ballTech.include_ball_gash,
              include_pvt_package: true,
            }
          : helTech
            ? {
                helix_angle_deg:
                  typeof helTech.helix_angle_deg === "number"
                    ? helTech.helix_angle_deg
                    : null,
                cycle_mode: helTech.cycle_mode,
                include_end_gash: true,
                include_gullet_pass: true,
                include_pvt_package: true,
              }
            : {}),
      rough_stock_mm: tech.rough_stock_mm,
      rough_passes: tech.rough_passes,
      finish_passes: tech.finish_passes,
      spark_out_passes: tech.spark_out_passes,
      cut_feed_mm_min: tech.cut_feed_mm_min,
      plunge_feed_mm_min: tech.plunge_feed_mm_min,
      safe_retract_mm: tech.safe_retract_mm,
      include_setter_probe: true,
      targets: targetsPayload,
      max_steps_per_block: 4,
      sync_to_session: true,
      include_smc600_package:
        !isHelical &&
        !isBallNose &&
        !isFluting &&
        (!dualWheelTech || dualWheelTech.cycle_mode === "endface_only"),
      allow_live_hardware: false,
    };

    setErrorText(null);
    setStatusMessage(null);
    const resp =
      isDualWheel && onSynthesizeMrAe20DualWheelCam
        ? await onSynthesizeMrAe20DualWheelCam(reqPayload)
        : isFluting && onSynthesizeFlutingFromSolidCam
          ? await onSynthesizeFlutingFromSolidCam(reqPayload)
          : isBallNose && onSynthesizeBallNoseCam
            ? await onSynthesizeBallNoseCam(reqPayload)
            : isHelical && onSynthesizeHelicalCam
              ? await onSynthesizeHelicalCam(reqPayload)
              : await onSynthesizeCam!(reqPayload);
    if (!resp) return;
    setLatestSmc600Pkg({
      verdict: resp.verdict,
      pkg: resp.smc600_package ?? null,
    });
    setLatestPvtPkg({
      verdict: resp.verdict,
      pvt: resp.pvt_package ?? null,
    });
    setLatestDualWheelTelemetry(
      resp.probing_summary || resp.dualwheel_summary
        ? {
            probing: resp.probing_summary ?? null,
            dualwheel: resp.dualwheel_summary ?? null,
          }
        : null,
    );

    setProgramName(resp.program_name);
    setGcodeText(resp.gcode_text);
    setCertDatumMode("raw_wcs");
    setG54X("0");
    setG54Y("0");
    setG54Z("0");
    if (resp.compile_result) {
      setCompileResult(resp.compile_result);
      setViewMode("debugger");
    }
    setStatusMessage(
      `[${resp.verdict}] Synthesized ${resp.program_name} · ${resp.smc606_plan.controller_family} (${resp.smc606_plan.total_segments} segs, ${resp.smc606_plan.total_cycle_time_s.toFixed(1)}s)`,
    );
  }, [
    actualC0Input,
    c0DatumInput,
    camSynthesisMode,
    chamferAngleInput,
    chamferWidthInput,
    coreTaperInput,
    cornerRadiusInput,
    cutFeedInput,
    endGeometryMode,
    finishPassesInput,
    helixAngleInput,
    includeDualWheelChamfer,
    machineId,
    mrAe20SubMode,
    onSynthesizeBallNoseCam,
    onSynthesizeCam,
    onSynthesizeFlutingFromSolidCam,
    onSynthesizeHelicalCam,
    onSynthesizeMrAe20DualWheelCam,
    parsedFluteAngles,
    radialRakeInput,
    reliefWheelRecipeId,
    roughPassesInput,
    selectedToolRecipeId,
    selectedWheelRecipeId,
    stickoutOffsetInput,
    targetLandInput,
    targetPrimaryInput,
    targetSecondaryInput,
    verifyAllFlutesIntegrity,
    wheel1WearInput,
    wheel2WearInput,
    wheel2WidthInput,
    wsTools,
  ]);

  useEffect(() => {
    if (!onRegisterQuickCertify) return;
    if (machineCategory !== "grinder") {
      onRegisterQuickCertify(null);
      return;
    }
    onRegisterQuickCertify(handleCertifyCam);
    return () => onRegisterQuickCertify(null);
  }, [handleCertifyCam, machineCategory, onRegisterQuickCertify]);

  const DEBUGGER_ROW_HEIGHT_PX = 22;
  const DEBUGGER_VIEWPORT_HEIGHT_PX = 230;

  const displayedLines = useMemo<GcodeLineMapDTO[]>(
    () =>
      compileResult
        ? compileResult.lines
        : buildPreviewLinesFromGcodeText(gcodeText),
    [compileResult, gcodeText],
  );

  const lineToFrameMap = useMemo(
    () => (compileResult ? buildLineToFrameMap(compileResult.lines) : null),
    [compileResult],
  );

  const visibleLineWindow = useMemo(
    () =>
      computeVisibleLineWindow({
        totalCount: displayedLines.length,
        scrollTop: debuggerScrollTop,
        viewportHeight: DEBUGGER_VIEWPORT_HEIGHT_PX,
        rowHeight: DEBUGGER_ROW_HEIGHT_PX,
        overscan: 8,
      }),
    [displayedLines.length, debuggerScrollTop],
  );

  const visibleLines = useMemo(
    () =>
      displayedLines.slice(
        visibleLineWindow.startIndex,
        visibleLineWindow.endIndex,
      ),
    [displayedLines, visibleLineWindow.startIndex, visibleLineWindow.endIndex],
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
    const scroller = debuggerScrollRef.current;
    if (!scroller) return;
    const activeIdx = displayedLines.findIndex(
      (line) => line.line_number === activeLine,
    );
    if (activeIdx < 0) return;
    const nextScrollTop = computeScrollTopForLineIndex(
      activeIdx,
      scroller.scrollTop,
      scroller.clientHeight || DEBUGGER_VIEWPORT_HEIGHT_PX,
      DEBUGGER_ROW_HEIGHT_PX,
    );
    if (nextScrollTop !== null) {
      scroller.scrollTop = nextScrollTop;
      setDebuggerScrollTop(nextScrollTop);
    }
  }, [activeLine, displayedLines, viewMode]);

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
              disabled={busy || certifying || !gcodeText.trim()}
              onClick={() => void compileGcode()}
              style={{
                width: "100%",
                padding: "7px 10px",
                borderRadius: 6,
                border: "none",
                background:
                  busy || certifying || !gcodeText.trim()
                    ? "#334155"
                    : "#0284c7",
                color:
                  busy || certifying || !gcodeText.trim()
                    ? "#94a3b8"
                    : "#ffffff",
                fontSize: 11.5,
                fontWeight: 700,
                cursor:
                  busy || certifying
                    ? "wait"
                    : !gcodeText.trim()
                      ? "not-allowed"
                      : "pointer",
              }}
            >
              {busy ? "Compiling & Loading..." : "Compile & Load to Machine"}
            </button>
          </div>

          {/* M10.5 Closed-Loop Grinder CAM Certification Quick-Run Config */}
          {machineCategory === "grinder" && onRunCertification && (
            <div
              style={{
                padding: "8px 9px",
                borderRadius: 7,
                background: "#0f172a",
                border: "1px solid #0e7490",
                display: "flex",
                flexDirection: "column",
                gap: 6,
              }}
            >
              <div
                style={{
                  display: "flex",
                  justifyContent: "space-between",
                  alignItems: "center",
                  gap: 6,
                }}
              >
                <span
                  style={{
                    fontSize: 10,
                    fontWeight: 700,
                    textTransform: "uppercase",
                    letterSpacing: "0.05em",
                    color: "#67e8f9",
                  }}
                >
                  SMC604/606 CAM Certification Gate
                </span>
                <span
                  style={{
                    fontSize: 9.5,
                    fontWeight: 700,
                    padding: "1px 5px",
                    borderRadius: 4,
                    background:
                      activePitchMode === "unequal"
                        ? "rgba(245, 158, 11, 0.22)"
                        : "rgba(16, 185, 129, 0.16)",
                    border: `1px solid ${activePitchMode === "unequal" ? "#f59e0b" : "#10b981"}`,
                    color:
                      activePitchMode === "unequal" ? "#fde68a" : "#6ee7b7",
                    fontFamily:
                      "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  {activePitchMode === "unequal"
                    ? "UNEQUAL PITCH"
                    : "EQUAL PITCH"}
                </span>
              </div>

              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "1fr 1fr",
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
                  <span>Workspace Tool Recipe</span>
                  <select
                    aria-label="Workspace Tool Recipe"
                    value={selectedToolRecipeId}
                    disabled={busy || certifying}
                    onChange={(e) => handleSelectToolRecipe(e.target.value)}
                    style={COMPACT_INPUT_STYLE}
                  >
                    {wsTools.length === 0 ? (
                      <option value="10mm_4flute_standard">
                        10mm_4flute_standard
                      </option>
                    ) : (
                      wsTools.map((t) => (
                        <option key={t.recipe_id} value={t.recipe_id}>
                          {t.name} (Ø{t.effective_diameter_mm ?? t.diameter_mm}
                          mm · {t.num_flutes}F)
                        </option>
                      ))
                    )}
                  </select>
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
                  <span>Grinding Wheel</span>
                  <select
                    aria-label="Workspace Grinding Wheel"
                    value={selectedWheelRecipeId}
                    disabled={busy || certifying}
                    onChange={(e) => setSelectedWheelRecipeId(e.target.value)}
                    style={COMPACT_INPUT_STYLE}
                  >
                    <option value="">Manifest Default Wheel</option>
                    {wsWheels.map((w) => (
                      <option key={w.recipe_id} value={w.recipe_id}>
                        {w.wheel_type} · Ø
                        {(w.effective_diameter_mm ?? w.diameter_mm).toFixed(1)}×
                        {w.width_mm} ({w.recipe_id})
                      </option>
                    ))}
                  </select>
                </label>
              </div>

              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "2fr 1fr",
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
                  <span>Flute C Angles (° CSV — Equal/Unequal)</span>
                  <input
                    type="text"
                    aria-label="Flute C Angles CSV"
                    value={fluteAnglesCsv}
                    disabled={busy || certifying}
                    placeholder="0, 85, 180, 265"
                    onChange={(e) => {
                      const nextCsv = e.target.value;
                      setFluteAnglesCsv(nextCsv);
                      const nextParsed = parseFluteAnglesCsv(nextCsv);
                      if (
                        nextParsed.valid &&
                        nextParsed.angles.length > 0 &&
                        nextParsed.angles.length !==
                          lastAppliedFluteCountRef.current
                      ) {
                        lastAppliedFluteCountRef.current =
                          nextParsed.angles.length;
                        const matched = wsTools.find(
                          (t) => t.recipe_id === selectedToolRecipeId,
                        );
                        const effDiam =
                          matched?.measured_diameter_mm ??
                          matched?.diameter_mm ??
                          10.0;
                        const rec = computeRecommendedTargetsForFluteCount(
                          effDiam,
                          nextParsed.angles.length,
                        );
                        if (!manualTargetLandRef.current) {
                          setTargetLandInput(String(rec.targetLandWidthMm));
                        }
                        if (
                          !manualTargetSecRef.current &&
                          targetSecondaryInput.trim().length > 0
                        ) {
                          setTargetSecondaryInput(
                            String(rec.targetSecondaryClearanceDeg),
                          );
                        }
                      }
                    }}
                    style={{
                      ...COMPACT_INPUT_STYLE,
                      borderColor: parsedFluteAngles.valid
                        ? "#334155"
                        : "#ef4444",
                    }}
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
                  <span>C0 Datum (°)</span>
                  <input
                    type="number"
                    step="0.5"
                    aria-label="C0 Datum Offset"
                    value={c0DatumInput}
                    disabled={busy || certifying}
                    onChange={(e) => setC0DatumInput(e.target.value)}
                    style={COMPACT_INPUT_STYLE}
                  />
                </label>
              </div>

              {!parsedFluteAngles.valid && parsedFluteAngles.error && (
                <div style={{ fontSize: 9.5, color: "#fca5a5" }}>
                  {parsedFluteAngles.error}
                </div>
              )}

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
                  <span>Primary (°)</span>
                  <input
                    type="number"
                    step="0.5"
                    min="0.5"
                    max="59"
                    aria-label="Primary Clearance (deg)"
                    value={targetPrimaryInput}
                    disabled={busy || certifying}
                    onChange={(e) => setTargetPrimaryInput(e.target.value)}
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
                  <span>Secondary (°)</span>
                  <input
                    type="number"
                    step="0.5"
                    min="1"
                    max="74"
                    aria-label="Secondary Clearance (deg)"
                    placeholder="None (1-facet)"
                    value={targetSecondaryInput}
                    disabled={busy || certifying}
                    onChange={(e) => {
                      manualTargetSecRef.current = true;
                      setTargetSecondaryInput(e.target.value);
                    }}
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
                  <span>Land (mm)</span>
                  <input
                    type="number"
                    step="0.05"
                    min="0.1"
                    max="10"
                    aria-label="Primary Land Width (mm)"
                    value={targetLandInput}
                    disabled={busy || certifying}
                    onChange={(e) => {
                      manualTargetLandRef.current = true;
                      setTargetLandInput(e.target.value);
                    }}
                    style={COMPACT_INPUT_STYLE}
                  />
                </label>
              </div>

              {onSynthesizeCam && (
                <div
                  style={{
                    display: "flex",
                    flexDirection: "column",
                    gap: 5,
                    paddingTop: 4,
                    borderTop: "1px solid #1e293b",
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
                    <span>CAM Cycle Mode</span>
                    <select
                      aria-label="CAM Cycle Mode"
                      value={camSynthesisMode}
                      disabled={busy || certifying || synthesizing}
                      onChange={(e) =>
                        setCamSynthesisMode(e.target.value as CamSynthesisMode)
                      }
                      style={COMPACT_INPUT_STYLE}
                    >
                      <option value="endface_m11">
                        End-Face Relief (M11 · BASIC ReviewOnly=1)
                      </option>
                      <option value="helical_od_gash">
                        Helical OD Relief + End-Gash (M13 · XYZ+C PVT)
                      </option>
                      <option value="complete_regrind">
                        Complete Regrind: Helical OD + Gash + End-Face (M13 · PVT)
                      </option>
                      <option value="ball_nose">
                        5-Axis Ball-Nose Relief + Gash (M14 · XYZ+B+C PVT)
                      </option>
                      <option value="corner_radius">
                        5-Axis Corner-Radius Toroidal Regrind (M14 · XYZ+B+C PVT)
                      </option>
                      <option value="corner_chamfer">
                        4-Axis Safe Corner-Chamfer Regrind (M14 · XYZ+C PVT)
                      </option>
                      <option value="fluting_from_solid">
                        Fluting-from-Solid + Core Taper (M15 · Rake/Gullet PVT)
                      </option>
                      <option value="complete_tool_multiwheel">
                        5-Axis Complete Tool from Solid: Multi-Wheel T1/T2 M6 (M15 · XYZ+B+C PVT)
                      </option>
                      <option value="mr_ae20_dualwheel_m16">
                        MR-AE20 Real Dual-Wheel: 2-Station Probe + Complete Regrind / Helical OD / End-Face (M16–M17 · SMC604-BAS)
                      </option>
                    </select>
                  </label>

                  {isMrAe20DualWheelSynthesisMode(camSynthesisMode) && (
                    <div
                      style={{
                        display: "flex",
                        flexDirection: "column",
                        gap: 5,
                        padding: "5px 6px",
                        borderRadius: 5,
                        background: "rgba(15, 23, 42, 0.72)",
                        border: "1px solid #0284c7",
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
                        <span>MR-AE20 Cycle Mode (M16–M17)</span>
                        <select
                          aria-label="MR-AE20 Dual-Wheel Cycle Mode"
                          value={mrAe20SubMode}
                          disabled={busy || certifying || synthesizing}
                          onChange={(e) =>
                            setMrAe20SubMode(
                              e.target.value as MrAe20RegrindSubMode,
                            )
                          }
                          style={COMPACT_INPUT_STYLE}
                        >
                          <option value="endface_only">
                            End-Face Only (Gash → Sec → Prim · SMC604 BASIC)
                          </option>
                          <option value="helical_od_only">
                            Helical OD (Wheel #2 1A1 Sec → Prim · XYZ+C PVT)
                          </option>
                          <option value="complete_single_setup_regrind">
                            Complete Regrind + Corner-Chamfer (1-Setup · Dual-Latch + XYZ+C PVT)
                          </option>
                        </select>
                      </label>
                      <div
                        style={{
                          display: "flex",
                          gap: 10,
                          flexWrap: "wrap",
                          fontSize: 10,
                          color: "#cbd5e1",
                        }}
                      >
                        <label
                          style={{
                            display: "flex",
                            alignItems: "center",
                            gap: 4,
                            cursor: "pointer",
                          }}
                        >
                          <input
                            type="checkbox"
                            checked={verifyAllFlutesIntegrity}
                            disabled={busy || certifying || synthesizing}
                            onChange={(e) =>
                              setVerifyAllFlutesIntegrity(e.target.checked)
                            }
                          />
                          <span>All-Flute Integrity (1..Z TIR &amp; Pitch)</span>
                        </label>
                        {mrAe20SubMode === "complete_single_setup_regrind" && (
                          <label
                            style={{
                              display: "flex",
                              alignItems: "center",
                              gap: 4,
                              cursor: "pointer",
                            }}
                          >
                            <input
                              type="checkbox"
                              checked={includeDualWheelChamfer}
                              disabled={busy || certifying || synthesizing}
                              onChange={(e) =>
                                setIncludeDualWheelChamfer(e.target.checked)
                              }
                            />
                            <span>4-Axis Corner-Chamfer</span>
                          </label>
                        )}
                      </div>
                      <div
                        style={{
                          display: "grid",
                          gridTemplateColumns: "1fr 1fr",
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
                          <span>ΔX Stickout (-1.5..+1.5 mm)</span>
                          <input
                            type="number"
                            step="0.05"
                            min="-1.5"
                            max="1.5"
                            aria-label="Mounting Stickout Offset mm"
                            value={stickoutOffsetInput}
                            disabled={busy || certifying || synthesizing}
                            onChange={(e) =>
                              setStickoutOffsetInput(e.target.value)
                            }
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
                          <span>Random C0 (°)</span>
                          <input
                            type="number"
                            step="1"
                            min="-360"
                            max="360"
                            aria-label="Random Initial C0 deg"
                            value={actualC0Input}
                            disabled={busy || certifying || synthesizing}
                            onChange={(e) => setActualC0Input(e.target.value)}
                            style={COMPACT_INPUT_STYLE}
                          />
                        </label>
                      </div>
                      <div
                        style={{
                          display: "grid",
                          gridTemplateColumns: "1fr 1fr 1fr",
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
                          <span>Wheel #1 Wear (mm)</span>
                          <input
                            type="number"
                            step="0.05"
                            min="0"
                            max="12"
                            aria-label="Wheel 1 Wear mm"
                            value={wheel1WearInput}
                            disabled={busy || certifying || synthesizing}
                            onChange={(e) => setWheel1WearInput(e.target.value)}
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
                          <span>Wheel #2 Wear (mm)</span>
                          <input
                            type="number"
                            step="0.05"
                            min="0"
                            max="12"
                            aria-label="Wheel 2 Wear mm"
                            value={wheel2WearInput}
                            disabled={busy || certifying || synthesizing}
                            onChange={(e) => setWheel2WearInput(e.target.value)}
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
                          <span>W2 Width (mm)</span>
                          <input
                            type="number"
                            step="0.5"
                            min="3.5"
                            max="25"
                            aria-label="Wheel 2 Width mm"
                            value={wheel2WidthInput}
                            disabled={busy || certifying || synthesizing}
                            onChange={(e) =>
                              setWheel2WidthInput(e.target.value)
                            }
                            style={COMPACT_INPUT_STYLE}
                          />
                        </label>
                      </div>
                    </div>
                  )}

                  {isFlutingFromSolidSynthesisMode(camSynthesisMode) && (
                    <div
                      style={{
                        display: "grid",
                        gridTemplateColumns:
                          camSynthesisMode === "complete_tool_multiwheel"
                            ? "1fr 1fr"
                            : "1fr 1fr",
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
                        <span>Radial Rake (° -5..+18)</span>
                        <input
                          type="number"
                          step="0.5"
                          min="-5"
                          max="18"
                          aria-label="Target Radial Rake deg"
                          value={radialRakeInput}
                          disabled={busy || certifying || synthesizing}
                          onChange={(e) => setRadialRakeInput(e.target.value)}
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
                        <span>Core Taper (°)</span>
                        <input
                          type="number"
                          step="0.1"
                          min="-3"
                          max="5"
                          aria-label="Core Taper deg"
                          value={coreTaperInput}
                          disabled={busy || certifying || synthesizing}
                          onChange={(e) => setCoreTaperInput(e.target.value)}
                          style={COMPACT_INPUT_STYLE}
                        />
                      </label>
                      {camSynthesisMode === "complete_tool_multiwheel" && (
                        <>
                          <label
                            style={{
                              display: "flex",
                              flexDirection: "column",
                              gap: 2,
                              fontSize: 10,
                              color: "#94a3b8",
                            }}
                          >
                            <span>End Geometry</span>
                            <select
                              aria-label="Complete Tool End Geometry"
                              value={endGeometryMode}
                              disabled={busy || certifying || synthesizing}
                              onChange={(e) =>
                                setEndGeometryMode(
                                  e.target.value as FlutingEndGeometryMode,
                                )
                              }
                              style={COMPACT_INPUT_STYLE}
                            >
                              <option value="flat_end">Flat End</option>
                              <option value="corner_radius">Corner Radius</option>
                              <option value="ball_nose">Ball-Nose</option>
                              <option value="corner_chamfer">Corner Chamfer</option>
                            </select>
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
                            <span>Relief Wheel (T2)</span>
                            <select
                              aria-label="Relief Wheel T2"
                              value={reliefWheelRecipeId}
                              disabled={busy || certifying || synthesizing}
                              onChange={(e) =>
                                setReliefWheelRecipeId(e.target.value)
                              }
                              style={COMPACT_INPUT_STYLE}
                            >
                              <option value="">Auto Select T2</option>
                              {wsWheels.map((w) => (
                                <option key={`t2-${w.recipe_id}`} value={w.recipe_id}>
                                  {w.wheel_type} · {w.recipe_id}
                                </option>
                              ))}
                            </select>
                          </label>
                        </>
                      )}
                    </div>
                  )}

                  {(camSynthesisMode === "corner_radius" ||
                    (camSynthesisMode === "complete_tool_multiwheel" &&
                      endGeometryMode === "corner_radius")) && (
                    <label
                      style={{
                        display: "flex",
                        flexDirection: "column",
                        gap: 2,
                        fontSize: 10,
                        color: "#94a3b8",
                      }}
                    >
                      <span>Corner Radius R_corner (0.5–4.0 mm)</span>
                      <input
                        type="number"
                        step="0.25"
                        min="0.5"
                        max="4.0"
                        aria-label="Corner Radius mm"
                        value={cornerRadiusInput}
                        disabled={busy || certifying || synthesizing}
                        onChange={(e) => setCornerRadiusInput(e.target.value)}
                        style={COMPACT_INPUT_STYLE}
                      />
                    </label>
                  )}

                  {(camSynthesisMode === "corner_chamfer" ||
                    (camSynthesisMode === "complete_tool_multiwheel" &&
                      endGeometryMode === "corner_chamfer") ||
                    (isMrAe20DualWheelSynthesisMode(camSynthesisMode) &&
                      mrAe20SubMode === "complete_single_setup_regrind" &&
                      includeDualWheelChamfer)) && (
                    <div
                      style={{
                        display: "grid",
                        gridTemplateColumns: "1fr 1fr",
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
                        <span>Chamfer Width (0.15–3.5 mm)</span>
                        <input
                          type="number"
                          step="0.05"
                          min="0.15"
                          max="3.5"
                          aria-label="Chamfer Width mm"
                          value={chamferWidthInput}
                          disabled={busy || certifying || synthesizing}
                          onChange={(e) => setChamferWidthInput(e.target.value)}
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
                        <span>Chamfer Angle (15–75°)</span>
                        <input
                          type="number"
                          step="1"
                          min="15"
                          max="75"
                          aria-label="Chamfer Angle deg"
                          value={chamferAngleInput}
                          disabled={busy || certifying || synthesizing}
                          onChange={(e) => setChamferAngleInput(e.target.value)}
                          style={COMPACT_INPUT_STYLE}
                        />
                      </label>
                    </div>
                  )}

                  <div
                    style={{
                      display: "grid",
                      gridTemplateColumns:
                        camSynthesisMode !== "endface_m11"
                          ? "repeat(4, 1fr)"
                          : "repeat(3, 1fr)",
                      gap: 6,
                    }}
                  >
                    {camSynthesisMode !== "endface_m11" && (
                      <label
                        style={{
                          display: "flex",
                          flexDirection: "column",
                          gap: 2,
                          fontSize: 10,
                          color: "#94a3b8",
                        }}
                      >
                        <span>Helix (°)</span>
                        <input
                          type="number"
                          step="0.5"
                          min="-80"
                          max="80"
                          aria-label="Helix Angle deg"
                          value={helixAngleInput}
                          disabled={busy || certifying || synthesizing}
                          onChange={(e) => setHelixAngleInput(e.target.value)}
                          style={COMPACT_INPUT_STYLE}
                        />
                      </label>
                    )}
                    <label
                      style={{
                        display: "flex",
                        flexDirection: "column",
                        gap: 2,
                        fontSize: 10,
                        color: "#94a3b8",
                      }}
                    >
                      <span>Rough Passes</span>
                      <input
                        type="number"
                        step="1"
                        min="0"
                        max="25"
                        aria-label="Rough Passes"
                        value={roughPassesInput}
                        disabled={busy || certifying || synthesizing}
                        onChange={(e) => setRoughPassesInput(e.target.value)}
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
                      <span>Finish Passes</span>
                      <input
                        type="number"
                        step="1"
                        min="1"
                        max="15"
                        aria-label="Finish Passes"
                        value={finishPassesInput}
                        disabled={busy || certifying || synthesizing}
                        onChange={(e) => setFinishPassesInput(e.target.value)}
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
                      <span>Feed (mm/min)</span>
                      <input
                        type="number"
                        step="10"
                        min="10"
                        max="5000"
                        aria-label="Feed mm/min"
                        value={cutFeedInput}
                        disabled={busy || certifying || synthesizing}
                        onChange={(e) => setCutFeedInput(e.target.value)}
                        style={COMPACT_INPUT_STYLE}
                      />
                    </label>
                  </div>

                  <button
                    type="button"
                    disabled={
                      busy ||
                      certifying ||
                      synthesizing ||
                      !parsedFluteAngles.valid
                    }
                    onClick={() => void handleSynthesizeAndCertifyCam()}
                    style={{
                      width: "100%",
                      padding: "7px 10px",
                      borderRadius: 6,
                      border: "1px solid #38bdf8",
                      background:
                        busy ||
                        certifying ||
                        synthesizing ||
                        !parsedFluteAngles.valid
                          ? "#334155"
                          : "#0284c7",
                      color: "#ffffff",
                      fontSize: 11.5,
                      fontWeight: 700,
                      cursor:
                        busy || certifying || synthesizing
                          ? "wait"
                          : !parsedFluteAngles.valid
                            ? "not-allowed"
                            : "pointer",
                    }}
                  >
                    {synthesizing
                      ? "Synthesizing Multi-Pass CAM & SMC604/606..."
                      : "Synthesize & Certify CAM (PASS)"}
                  </button>

                  {latestDualWheelTelemetry &&
                    (latestDualWheelTelemetry.probing ||
                      latestDualWheelTelemetry.dualwheel) && (
                      <div
                        style={{
                          padding: "5px 7px",
                          borderRadius: 5,
                          background: "rgba(6, 78, 59, 0.48)",
                          border: "1px solid #10b981",
                          display: "flex",
                          flexDirection: "column",
                          gap: 3,
                          fontSize: 9.5,
                          fontFamily:
                            "ui-monospace, SFMono-Regular, Menlo, monospace",
                          color: "#d1fae5",
                        }}
                      >
                        {latestDualWheelTelemetry.probing && (() => {
                          const pView = formatMrAe20ProbingSummary(
                            latestDualWheelTelemetry.probing,
                          );
                          return (
                            <>
                              <strong style={{ color: "#6ee7b7" }}>
                                {pView.accuracyBadge}
                              </strong>
                              <div>{pView.latchedX0Label}</div>
                              <div>{pView.recoveredFlutesLabel}</div>
                              {pView.integrityLabel && (
                                <div style={{ color: "#86efac" }}>
                                  {pView.integrityLabel}
                                </div>
                              )}
                            </>
                          );
                        })()}
                        {latestDualWheelTelemetry.dualwheel && (() => {
                          const dView = formatMrAe20DualWheelMetrics(
                            latestDualWheelTelemetry.dualwheel,
                          );
                          return (
                            <>
                              <div style={{ color: "#a5f3fc" }}>
                                {dView.gashLabel}
                              </div>
                              {dView.odChamferLabel && (
                                <div style={{ color: "#c4b5fd" }}>
                                  {dView.odChamferLabel}
                                </div>
                              )}
                              <div>{dView.secondaryPrimaryZLabel}</div>
                              <div style={{ color: "#94a3b8" }}>
                                {dView.wheelRadiiLabel}
                              </div>
                            </>
                          );
                        })()}
                      </div>
                    )}

                  {latestSmc600Pkg?.pkg &&
                    isSmc600PackageReadyForExport(
                      machineCategory,
                      latestSmc600Pkg.verdict,
                      latestSmc600Pkg.pkg,
                    ) && (
                      <div
                        style={{
                          padding: "5px 7px",
                          borderRadius: 5,
                          background: "rgba(8, 47, 73, 0.65)",
                          border: "1px solid #0284c7",
                          display: "flex",
                          flexDirection: "column",
                          gap: 4,
                        }}
                      >
                        <span
                          style={{
                            fontSize: 9.5,
                            fontWeight: 700,
                            color: "#7dd3fc",
                            fontFamily:
                              "ui-monospace, SFMono-Regular, Menlo, monospace",
                          }}
                        >
                          {formatSmc600PackageBadge(latestSmc600Pkg.pkg)}
                        </span>
                        <div style={{ display: "flex", gap: 4, flexWrap: "wrap" }}>
                          <a
                            href={buildSmc600PackageArtifactUrl(machineId, "bas")}
                            download
                            style={{
                              flex: 1,
                              textAlign: "center",
                              textDecoration: "none",
                              padding: "3px 5px",
                              borderRadius: 4,
                              background: "#0f172a",
                              border: "1px solid #38bdf8",
                              color: "#38bdf8",
                              fontSize: 9.5,
                              fontWeight: 700,
                              fontFamily:
                                "ui-monospace, SFMono-Regular, Menlo, monospace",
                            }}
                          >
                            .bas
                          </a>
                          <a
                            href={buildSmc600PackageArtifactUrl(
                              machineId,
                              "hmi_recipe",
                            )}
                            download
                            style={{
                              flex: 1,
                              textAlign: "center",
                              textDecoration: "none",
                              padding: "3px 5px",
                              borderRadius: 4,
                              background: "#0f172a",
                              border: "1px solid #c084fc",
                              color: "#e9d5ff",
                              fontSize: 9.5,
                              fontWeight: 700,
                              fontFamily:
                                "ui-monospace, SFMono-Regular, Menlo, monospace",
                            }}
                          >
                            .hmi_recipe.json
                          </a>
                          <a
                            href={buildSmc600PackageArtifactUrl(
                              machineId,
                              "bench_sil_md",
                            )}
                            download
                            style={{
                              flex: 1,
                              textAlign: "center",
                              textDecoration: "none",
                              padding: "3px 5px",
                              borderRadius: 4,
                              background: "#0f172a",
                              border: "1px solid #10b981",
                              color: "#6ee7b7",
                              fontSize: 9.5,
                              fontWeight: 700,
                              fontFamily:
                                "ui-monospace, SFMono-Regular, Menlo, monospace",
                            }}
                          >
                            .bench_sil.md
                          </a>
                        </div>
                      </div>
                    )}

                  {latestPvtPkg?.pvt &&
                    isSmc600PvtReadyForExport(
                      machineCategory,
                      latestPvtPkg.verdict,
                      latestPvtPkg.pvt,
                    ) && (
                      <div
                        style={{
                          padding: "5px 7px",
                          borderRadius: 5,
                          background: "rgba(30, 27, 75, 0.72)",
                          border: "1px solid #a855f7",
                          display: "flex",
                          flexDirection: "column",
                          gap: 4,
                        }}
                      >
                        <span
                          style={{
                            fontSize: 9.5,
                            fontWeight: 700,
                            color: "#e9d5ff",
                            fontFamily:
                              "ui-monospace, SFMono-Regular, Menlo, monospace",
                          }}
                        >
                          {formatSmc600PvtBadge(latestPvtPkg.pvt)}
                        </span>
                        <div style={{ display: "flex", gap: 4, flexWrap: "wrap" }}>
                          <a
                            href={buildSmc600PvtArtifactUrl(machineId, "pvt")}
                            download
                            style={{
                              flex: 1,
                              textAlign: "center",
                              textDecoration: "none",
                              padding: "3px 5px",
                              borderRadius: 4,
                              background: "#0f172a",
                              border: "1px solid #c084fc",
                              color: "#f3e8ff",
                              fontSize: 9.5,
                              fontWeight: 700,
                              fontFamily:
                                "ui-monospace, SFMono-Regular, Menlo, monospace",
                            }}
                          >
                            .pvt.json
                          </a>
                          <a
                            href={buildSmc600PvtArtifactUrl(machineId, "bas")}
                            download
                            style={{
                              flex: 1,
                              textAlign: "center",
                              textDecoration: "none",
                              padding: "3px 5px",
                              borderRadius: 4,
                              background: "#0f172a",
                              border: "1px solid #38bdf8",
                              color: "#7dd3fc",
                              fontSize: 9.5,
                              fontWeight: 700,
                              fontFamily:
                                "ui-monospace, SFMono-Regular, Menlo, monospace",
                            }}
                          >
                            .bas (PVT ReviewOnly=1)
                          </a>
                        </div>
                      </div>
                    )}
                </div>
              )}

              <label
                style={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 2,
                  fontSize: 10,
                  color: "#94a3b8",
                }}
              >
                <span>Datum Calibration Mode</span>
                <select
                  aria-label="Datum Calibration Mode"
                  value={certDatumMode}
                  disabled={busy || certifying}
                  onChange={(e) =>
                    setCertDatumMode(e.target.value as CertificationDatumMode)
                  }
                  style={COMPACT_INPUT_STYLE}
                >
                  {CERTIFICATION_DATUM_MODES.map((dm) => (
                    <option key={dm} value={dm}>
                      {DATUM_MODE_LABELS[dm]}
                    </option>
                  ))}
                </select>
              </label>

              <button
                type="button"
                disabled={
                  busy ||
                  certifying ||
                  !parsedFluteAngles.valid ||
                  (!gcodeText.trim() && !selectedSample)
                }
                onClick={() => void handleCertifyCam()}
                style={{
                  width: "100%",
                  padding: "7px 10px",
                  borderRadius: 6,
                  border: "1px solid #10b981",
                  background:
                    busy ||
                    certifying ||
                    !parsedFluteAngles.valid ||
                    (!gcodeText.trim() && !selectedSample)
                      ? "#334155"
                      : "#059669",
                  color: "#ffffff",
                  fontSize: 11.5,
                  fontWeight: 700,
                  cursor:
                    busy || certifying
                      ? "wait"
                      : !parsedFluteAngles.valid ||
                          (!gcodeText.trim() && !selectedSample)
                        ? "not-allowed"
                        : "pointer",
                }}
              >
                {certifying
                  ? "Certifying CAM (Probe → 3D Boolean → Metrology)..."
                  : "Certify CAM (.nc → 3D + Metrology)"}
              </button>
            </div>
          )}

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

              {/* Synchronized Virtualized Line Table */}
              <div
                ref={debuggerScrollRef}
                onScroll={(e) => setDebuggerScrollTop(e.currentTarget.scrollTop)}
                style={{
                  maxHeight: DEBUGGER_VIEWPORT_HEIGHT_PX,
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
                  <div
                    style={{
                      paddingTop: visibleLineWindow.topSpacerPx,
                      paddingBottom: visibleLineWindow.bottomSpacerPx,
                    }}
                  >
                    {visibleLines.map((line) => {
                      const isActive = activeLine === line.line_number;
                      const isCrash = Boolean(simState?.has_fatal_crash);
                      const hasBp = breakpoints.has(line.line_number);
                      const targetFrame =
                        lineToFrameMap?.get(line.line_number) ?? null;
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
                          style={{
                            display: "grid",
                            gridTemplateColumns: "20px 34px 1fr",
                            alignItems: "center",
                            gap: 4,
                            height: DEBUGGER_ROW_HEIGHT_PX,
                            boxSizing: "border-box",
                            padding: "0 6px 0 3px",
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
                    })}
                  </div>
                )}
              </div>
            </div>
          )}
        </div>
      )}
    </section>
  );
};
