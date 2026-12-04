import React, { useCallback, useEffect, useMemo, useState } from "react";
import type {
  CameraPreset,
  DecodedWorkpieceMesh,
  DualWheelMicrometerCalibrationResponseDTO,
  GenerateCommissioningResponseDTO,
  GrinderCamSynthesizeRequestDTO,
  GrinderCamSynthesizeResponseDTO,
  GrinderCertificationReportDTO,
  HmiParameterFieldDTO,
  HmiParameterGroupDTO,
  HmiScalarValue,
  MachineManifestDTO,
  MachineSummary,
  MetrologyReportDTO,
  MetrologySliceMode,
  OperatorHmiLanguage,
  OperatorHmiProfileDTO,
  OperatorHmiTabId,
  ShellVisibilityMode,
  SimStateFrame,
  StudioMode,
  WsSimCommand,
} from "../types/sim.ts";
import {
  applyMaskedPinInputChange,
  applyQuickPresetToValues,
  buildOperatorCamRequestForGrinder,
  computeDualWheelMicrometerPreview,
  extractInitialHmiValues,
  formatWeintek1Based,
  isFieldEditableInOperatorHmi,
  maskPinDisplay,
  type OperatorGrinderEndpointKind,
  resolveLocalizedLabel,
  resolveMatchingQuickPreset,
  resolveOperatorLayoutMode,
  resolveRecommendedAirCutOffsets,
  resolveToolRecipeIdForHmiValues,
} from "../utils/operatorHmiHelpers.ts";
import { OperatorConfiguratorTab } from "./OperatorConfiguratorTab.tsx";
import { OperatorDroAndViewport } from "./OperatorDroAndViewport.tsx";

export interface OperatorHmiViewProps {
  machines: MachineSummary[];
  manifest: MachineManifestDTO | null;
  simState: SimStateFrame | null;
  dynamicWorkpieceMesh: DecodedWorkpieceMesh | null;
  metrologyReport: MetrologyReportDTO | null;
  certificationReport: GrinderCertificationReportDTO | null;
  hasSynthesizedCam: boolean;
  selectedSliceMode: MetrologySliceMode;
  selectedFluteIndex: number;
  wsStatus: "connecting" | "connected" | "disconnected" | "error";
  playing: boolean;
  synthesizingCam: boolean;
  cameraPreset: CameraPreset;
  cameraTriggerNonce: number;
  frameDisplayModeOverride: ShellVisibilityMode | null;
  showAopdLaserVolume: boolean;
  showCollisionHighlights: boolean;
  advisoryThresholdMm: number;
  initialLanguageOverride: OperatorHmiLanguage | null;
  initialLite2dOverride: boolean | null;
  onChangeStudioMode: (mode: StudioMode) => void;
  onSelectMachine: (machineId: string) => Promise<void>;
  onSelectCamera: (preset: CameraPreset) => void;
  onSelectShellMode: (mode: ShellVisibilityMode) => void;
  onSelectSliceMode: (mode: MetrologySliceMode) => void;
  onSelectFlute: (fluteIndex: number) => void;
  onSendWsCommand: (cmd: WsSimCommand) => boolean;
  onPlayCycle: () => void;
  onPauseCycle: () => void;
  onStepFrame: (frameIndex: number) => void;
  onRunGrinderCamSynthesis: (
    endpointKind: OperatorGrinderEndpointKind,
    req: GrinderCamSynthesizeRequestDTO,
  ) => Promise<GrinderCamSynthesizeResponseDTO | null>;
  onViewportError: (code: string, message: string) => void;
}

export const OperatorHmiView: React.FC<OperatorHmiViewProps> = ({
  machines,
  manifest,
  simState,
  dynamicWorkpieceMesh,
  metrologyReport,
  certificationReport,
  hasSynthesizedCam,
  selectedSliceMode,
  selectedFluteIndex,
  wsStatus,
  playing,
  synthesizingCam,
  cameraPreset,
  cameraTriggerNonce,
  frameDisplayModeOverride,
  showAopdLaserVolume,
  showCollisionHighlights,
  advisoryThresholdMm,
  initialLanguageOverride,
  initialLite2dOverride,
  onChangeStudioMode,
  onSelectMachine,
  onSelectCamera,
  onSelectShellMode,
  onSelectSliceMode,
  onSelectFlute,
  onSendWsCommand,
  onPlayCycle,
  onPauseCycle,
  onStepFrame,
  onRunGrinderCamSynthesis,
  onViewportError,
}) => {
  const [viewportDims, setViewportDims] = useState<{ w: number; h: number }>(() => ({
    w: typeof window !== "undefined" ? window.innerWidth : 1280,
    h: typeof window !== "undefined" ? window.innerHeight : 800,
  }));

  useEffect(() => {
    if (typeof window === "undefined") return;
    const onResize = () => {
      setViewportDims({ w: window.innerWidth, h: window.innerHeight });
    };
    window.addEventListener("resize", onResize);
    return () => window.removeEventListener("resize", onResize);
  }, []);

  const layoutMode = useMemo(
    () => resolveOperatorLayoutMode(viewportDims.w, viewportDims.h),
    [viewportDims.h, viewportDims.w],
  );

  const [profile, setProfile] = useState<OperatorHmiProfileDTO | null>(null);
  const [loadingProfile, setLoadingProfile] = useState<boolean>(false);
  const [language, setLanguage] = useState<OperatorHmiLanguage>(
    initialLanguageOverride ?? "vi",
  );
  const [userChoseLanguage, setUserChoseLanguage] = useState<boolean>(
    initialLanguageOverride !== null,
  );
  const [lite2dMode, setLite2dMode] = useState<boolean>(
    initialLite2dOverride ?? false,
  );
  const [userChoseLite2d, setUserChoseLite2d] = useState<boolean>(
    initialLite2dOverride !== null,
  );

  const [activeTab, setActiveTab] = useState<OperatorHmiTabId>("recipe");
  const [selectedPresetId, setSelectedPresetId] = useState<string | null>(null);
  const [selectedToolRecipeId, setSelectedToolRecipeId] = useState<string | null>(null);
  const [hmiValues, setHmiValues] = useState<Record<string, HmiScalarValue>>({});
  const [camRecipeDirty, setCamRecipeDirty] = useState<boolean>(true);

  // PIN Security State
  const [pinUnlocked, setPinUnlocked] = useState<boolean>(false);
  const [activePin, setActivePin] = useState<string>("");
  const [pinModalOpen, setPinModalOpen] = useState<boolean>(false);
  const [pinInput, setPinInput] = useState<string>("");
  const [pinError, setPinError] = useState<string | null>(null);
  const [verifyingPin, setVerifyingPin] = useState<boolean>(false);

  // Touch Jog State
  const [selectedStepIdx, setSelectedStepIdx] = useState<number>(2); // default 0.1 mm
  const [fastJog, setFastJog] = useState<boolean>(false);

  // Wheel Calibration & Air-Cut / Commissioning State
  const [wheelCalResult, setWheelCalResult] =
    useState<DualWheelMicrometerCalibrationResponseDTO | null>(null);
  const [calibratingWheels, setCalibratingWheels] = useState<boolean>(false);
  const [commissioningResult, setCommissioningResult] =
    useState<GenerateCommissioningResponseDTO | null>(null);
  const [generatingCommissioning, setGeneratingCommissioning] =
    useState<boolean>(false);
  const [runningAirCut, setRunningAirCut] = useState<boolean>(false);
  const [statusNotice, setStatusNotice] = useState<{
    tone: "ok" | "warn" | "err";
    text: string;
  } | null>(null);

  const isVi = language === "vi";
  const machineId = manifest?.machine_id ?? null;

  // Fetch OperatorHmiProfile when machine changes
  useEffect(() => {
    if (!machineId) return;
    let cancelled = false;
    setLoadingProfile(true);
    setPinUnlocked(false);
    setActivePin("");
    setWheelCalResult(null);
    setCommissioningResult(null);
    setStatusNotice(null);

    const load = async () => {
      try {
        const res = await fetch(
          `/api/machines/${encodeURIComponent(machineId)}/operator-hmi`,
        );
        if (!res.ok) {
          throw new Error(`GET operator-hmi HTTP ${res.status}`);
        }
        const dto = (await res.json()) as OperatorHmiProfileDTO;
        if (cancelled) return;
        const initialVals = extractInitialHmiValues(dto);
        setProfile(dto);
        setHmiValues(initialVals);
        setCamRecipeDirty(true);
        const matchedPreset = resolveMatchingQuickPreset(
          dto.quick_presets,
          initialVals,
        );
        setSelectedPresetId(matchedPreset?.preset_id ?? null);
        setSelectedToolRecipeId(
          resolveToolRecipeIdForHmiValues(dto.quick_presets, initialVals),
        );
        if (!userChoseLanguage) {
          setLanguage(dto.default_language);
        }
        if (!userChoseLite2d) {
          setLite2dMode(dto.lite_2d_default);
        }
      } catch (err) {
        if (!cancelled) {
          setStatusNotice({
            tone: "err",
            text: err instanceof Error ? err.message : String(err),
          });
        }
      } finally {
        if (!cancelled) {
          setLoadingProfile(false);
        }
      }
    };
    void load();
    return () => {
      cancelled = true;
    };
  }, [machineId, userChoseLanguage, userChoseLite2d]);

  const handleToggleLanguage = () => {
    setUserChoseLanguage(true);
    setLanguage((prev) => (prev === "vi" ? "en" : "vi"));
  };

  const handleToggleLite2d = () => {
    setUserChoseLite2d(true);
    setLite2dMode((prev) => !prev);
  };

  const handleOpenPinModal = () => {
    setPinInput("");
    setPinError(null);
    setPinModalOpen(true);
  };

  const handleVerifyPin = async () => {
    if (!machineId) return;
    setVerifyingPin(true);
    setPinError(null);
    try {
      const res = await fetch(
        `/api/machines/${encodeURIComponent(machineId)}/operator-hmi/verify-pin`,
        {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ pin: pinInput }),
        },
      );
      if (!res.ok) {
        throw new Error(`HTTP ${res.status}`);
      }
      const data = (await res.json()) as { valid: boolean };
      if (!data.valid) {
        setPinError(
          isVi
            ? "Mã PIN không đúng. Vui lòng thử lại."
            : "Incorrect Engineer PIN. Please try again.",
        );
        return;
      }
      setPinUnlocked(true);
      setActivePin(pinInput);
      setPinModalOpen(false);
      setPinInput("");
    } catch (err) {
      setPinError(err instanceof Error ? err.message : String(err));
    } finally {
      setVerifyingPin(false);
    }
  };

  const handleApplyPreset = (presetId: string) => {
    if (!profile) return;
    const found = profile.quick_presets.find((p) => p.preset_id === presetId);
    if (!found) return;
    setSelectedPresetId(found.preset_id);
    setSelectedToolRecipeId(found.tool_recipe_id ?? null);
    setHmiValues((prev) => applyQuickPresetToValues(prev, found));
    setCamRecipeDirty(true);
  };

  const handleFieldChange = (fieldId: string, val: HmiScalarValue) => {
    setHmiValues((prev) => {
      const next = { ...prev, [fieldId]: val };
      if (profile) {
        const matched = resolveMatchingQuickPreset(profile.quick_presets, next);
        setSelectedPresetId(matched?.preset_id ?? null);
        setSelectedToolRecipeId(
          resolveToolRecipeIdForHmiValues(profile.quick_presets, next),
        );
      }
      return next;
    });
    setCamRecipeDirty(true);
  };

  const handleSynthesizeAndRunCycle = async () => {
    if (!manifest) return;
    setStatusNotice(null);
    if (manifest.machine_category === "grinder") {
      const spec = buildOperatorCamRequestForGrinder(
        manifest.machine_id,
        hmiValues,
        selectedToolRecipeId,
      );
      const syn = await onRunGrinderCamSynthesis(spec.endpointKind, spec.request);
      if (!syn) {
        setStatusNotice({
          tone: "err",
          text: isVi
            ? "Tổng hợp chu trình CAM thất bại — kiểm tra thông báo lỗi an toàn."
            : "CAM cycle synthesis failed — check safety diagnostics.",
        });
        return;
      }
      setCamRecipeDirty(false);
      onPlayCycle();
      setStatusNotice({
        tone: syn.verdict === "PASS" ? "ok" : "warn",
        text: isVi
          ? `Đã tổng hợp & chạy chu trình (${syn.verdict}, ${syn.smc606_plan.segments.length} đoạn lệnh).`
          : `Synthesized & started cycle (${syn.verdict}, ${syn.smc606_plan.segments.length} segments).`,
      });
      return;
    }

    onPlayCycle();
    setStatusNotice({
      tone: "ok",
      text: isVi
        ? "Đang chạy chu trình công nghệ trên máy hiện hành."
        : "Running active machine cycle.",
    });
  };

  const handleRunSafeAirCut = async () => {
    if (!manifest || !profile) return;
    setStatusNotice(null);
    setRunningAirCut(true);
    try {
      // Synthesize whenever no CAM is cached OR the operator modified the recipe/preset since last synthesis!
      if (
        manifest.machine_category === "grinder" &&
        (!hasSynthesizedCam || camRecipeDirty)
      ) {
        const spec = buildOperatorCamRequestForGrinder(
          manifest.machine_id,
          hmiValues,
          selectedToolRecipeId,
        );
        const syn = await onRunGrinderCamSynthesis(spec.endpointKind, spec.request);
        if (!syn) {
          throw new Error(
            isVi
              ? "Không thể tạo chu trình gốc trước khi biên dịch Air-Cut."
              : "Failed to synthesize base cycle prior to Air-Cut transform.",
          );
        }
        setCamRecipeDirty(false);
      }

      const offsets = resolveRecommendedAirCutOffsets(
        profile,
        String(hmiValues.cycle_mode ?? ""),
      );
      const res = await fetch(
        `/api/machines/${encodeURIComponent(manifest.machine_id)}/commissioning/generate`,
        {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            air_cut_enabled: true,
            air_cut_z_offset_mm: offsets.airCutZOffsetMm,
            air_cut_x_retract_mm: offsets.airCutXRetractMm,
            force_spindle_off: true,
            sync_air_cut_to_session: true,
            allow_live_hardware: false,
          }),
        },
      );
      if (!res.ok) {
        const errText = await res.text();
        throw new Error(errText || `HTTP ${res.status}`);
      }
      const data = (await res.json()) as GenerateCommissioningResponseDTO;
      setCommissioningResult(data);
      onPlayCycle();
      const ac = data.air_cut_summary;
      setStatusNotice({
        tone: "ok",
        text: ac
          ? isVi
            ? `Đang chạy Chạy Khan An Toàn (Air-Cut ReviewOnly=1): dZ=${ac.air_cut_z_offset_mm >= 0 ? "+" : ""}${ac.air_cut_z_offset_mm}mm, -X=${ac.air_cut_x_retract_mm}mm · Trục đá OFF · Khe hở nhỏ nhất ${ac.min_clearance_mm.toFixed(2)}mm · 0 va chạm.`
            : `Running Safe Air-Cut (ReviewOnly=1): dZ=+${ac.air_cut_z_offset_mm}mm, -X=${ac.air_cut_x_retract_mm}mm · Spindle OFF · Min clearance ${ac.min_clearance_mm.toFixed(2)}mm · 0 collisions.`
          : isVi
            ? "Đã tạo gói nghiệm thu chạy khan an toàn."
            : "Generated safe Air-Cut commissioning pack.",
      });
    } catch (err) {
      setStatusNotice({
        tone: "err",
        text: err instanceof Error ? err.message : String(err),
      });
    } finally {
      setRunningAirCut(false);
    }
  };

  const handleGenerateCommissioningFromTab = useCallback(
    async (opts: {
      linearJogMm: number;
      rotaryJogDeg: number;
      polarity: "NC" | "NO";
      includeAirCut: boolean;
      airCutZMm: number;
      airCutXMm: number;
    }) => {
      if (!manifest) return;
      setGeneratingCommissioning(true);
      setStatusNotice(null);
      try {
        const res = await fetch(
          `/api/machines/${encodeURIComponent(manifest.machine_id)}/commissioning/generate`,
          {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({
              linear_jog_test_mm: opts.linearJogMm,
              rotary_jog_test_deg: opts.rotaryJogDeg,
              sensor_wiring_polarity: opts.polarity,
              air_cut_enabled: opts.includeAirCut,
              air_cut_z_offset_mm: opts.airCutZMm,
              air_cut_x_retract_mm: opts.airCutXMm,
              force_spindle_off: true,
              sync_air_cut_to_session: opts.includeAirCut,
              allow_live_hardware: false,
            }),
          },
        );
        if (!res.ok) {
          const txt = await res.text();
          throw new Error(txt || `HTTP ${res.status}`);
        }
        const data = (await res.json()) as GenerateCommissioningResponseDTO;
        setCommissioningResult(data);
        setStatusNotice({
          tone: "ok",
          text: isVi
            ? `Gói nghiệm thu ${data.commissioning_pack.controller_family} đạt ${data.commissioning_pack.sil_qualification_status} (ReviewOnly=1).`
            : `${data.commissioning_pack.controller_family} Commissioning Pack passed ${data.commissioning_pack.sil_qualification_status} (ReviewOnly=1).`,
        });
      } catch (err) {
        setStatusNotice({
          tone: "err",
          text: err instanceof Error ? err.message : String(err),
        });
      } finally {
        setGeneratingCommissioning(false);
      }
    },
    [isVi, manifest],
  );

  const handleCalibrateDualWheels = async () => {
    if (!manifest) return;
    if (!pinUnlocked) {
      handleOpenPinModal();
      return;
    }
    setCalibratingWheels(true);
    setStatusNotice(null);
    try {
      const res = await fetch(
        `/api/machines/${encodeURIComponent(manifest.machine_id)}/operator-hmi/calibrate-wheels`,
        {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            engineer_pin: activePin,
            wheel1_measured_diameter_mm: Number(
              hmiValues.wheel1_measured_diameter_mm ?? 120.0,
            ),
            wheel2_measured_diameter_mm: Number(
              hmiValues.wheel2_measured_diameter_mm ?? 125.0,
            ),
            wheel2_measured_width_mm: Number(
              hmiValues.wheel2_measured_width_mm ?? 10.0,
            ),
            spacer_measured_width_mm: Number(
              hmiValues.spacer_measured_width_mm ?? 4.5,
            ),
            wheel1_bevel_angle_deg: Number(
              hmiValues.wheel1_bevel_angle_deg ?? 44.53,
            ),
            check_helical_od_envelope:
              String(hmiValues.cycle_mode ?? "complete_single_setup_regrind") !==
              "endface_only",
            apply_to_profile: true,
            persist: false,
          }),
        },
      );
      if (!res.ok) {
        const txt = await res.text();
        throw new Error(txt || `HTTP ${res.status}`);
      }
      const dto = (await res.json()) as DualWheelMicrometerCalibrationResponseDTO;
      setWheelCalResult(dto);
      setStatusNotice({
        tone: "ok",
        text: isVi
          ? `Hiệu chuẩn Panme Đá Kép hợp lệ: Khe hở cổ ER32 = ${dto.min_measured_collet_clearance_mm.toFixed(2)} mm (PASS).`
          : `Dual-Wheel Micrometer Calibration PASS: ER32 Collet Clearance = ${dto.min_measured_collet_clearance_mm.toFixed(2)} mm.`,
      });
    } catch (err) {
      setWheelCalResult(null);
      setStatusNotice({
        tone: "err",
        text: err instanceof Error ? err.message : String(err),
      });
    } finally {
      setCalibratingWheels(false);
    }
  };

  const handleTouchJogAxis = (axisName: string, sign: -1 | 1) => {
    if (!manifest || !profile) return;
    const jointId = manifest.axis_mapping[axisName];
    const joint = manifest.joints.find((j) => j.id === jointId);
    const isRotary = joint?.type === "revolute";
    const stepsArr = isRotary
      ? profile.jog_config.jog_steps_deg
      : profile.jog_config.jog_steps_mm;
    const baseStep =
      stepsArr[Math.min(selectedStepIdx, Math.max(0, stepsArr.length - 1))] ?? 0.1;
    const mult = fastJog ? 2.0 : 1.0;
    const curAxes: Record<string, number> = {};
    for (const [ax, jId] of Object.entries(manifest.axis_mapping)) {
      const j = manifest.joints.find((item) => item.id === jId);
      curAxes[ax] = simState?.axes[ax] ?? j?.home ?? 0;
    }
    let nextVal = (curAxes[axisName] ?? 0) + sign * baseStep * mult;
    if (joint?.limits) {
      nextVal = Math.max(joint.limits[0], Math.min(joint.limits[1], nextVal));
    }
    curAxes[axisName] = Math.round(nextVal * 1e5) / 1e5;
    onSendWsCommand({
      cmd: "jog",
      axes: curAxes,
      spindle_on: simState?.spindle_on ?? false,
    });
  };

  const handleToggleManualSpindle = () => {
    if (!manifest) return;
    const curAxes: Record<string, number> = {};
    for (const [ax, jId] of Object.entries(manifest.axis_mapping)) {
      const j = manifest.joints.find((item) => item.id === jId);
      curAxes[ax] = simState?.axes[ax] ?? j?.home ?? 0;
    }
    onSendWsCommand({
      cmd: "jog",
      axes: curAxes,
      spindle_on: !(simState?.spindle_on ?? false),
    });
  };

  const renderFieldCard = (fld: HmiParameterFieldDTO) => {
    if (!fld.visible) return null;
    const editable = isFieldEditableInOperatorHmi(fld, pinUnlocked);
    const rawVal = hmiValues[fld.field_id] ?? fld.default_value;
    const mb = fld.modbus_register;

    return (
      <div
        key={fld.field_id}
        style={{
          padding: "10px 12px",
          borderRadius: 9,
          background: "#090f1d",
          border: editable ? "1px solid #1e293b" : "1px solid #334155",
          display: "flex",
          flexDirection: "column",
          gap: 6,
          minWidth: 0,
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
          <span style={{ fontSize: 12.5, fontWeight: 700, color: "#f1f5f9" }}>
            {resolveLocalizedLabel(fld.label, language)}
          </span>
          <div style={{ display: "flex", gap: 4, alignItems: "center" }}>
            {mb && (
              <span
                style={{
                  fontSize: 10,
                  padding: "2px 6px",
                  borderRadius: 4,
                  background: "#1e293b",
                  color: "#94a3b8",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                {formatWeintek1Based(mb.register_type, mb.address)}
              </span>
            )}
            {fld.requires_pin && (
              <button
                type="button"
                onClick={() => {
                  if (!pinUnlocked) handleOpenPinModal();
                }}
                style={{
                  padding: "2px 6px",
                  borderRadius: 4,
                  border: pinUnlocked ? "1px solid #10b981" : "1px solid #f59e0b",
                  background: pinUnlocked
                    ? "rgba(16, 185, 129, 0.18)"
                    : "rgba(245, 158, 11, 0.18)",
                  color: pinUnlocked ? "#6ee7b7" : "#fde68a",
                  fontSize: 10,
                  fontWeight: 800,
                  cursor: pinUnlocked ? "default" : "pointer",
                }}
              >
                {pinUnlocked ? "🔓 PIN" : "🔒 PIN"}
              </button>
            )}
          </div>
        </div>

        {fld.field_type === "number" && (
          <div style={{ display: "flex", alignItems: "center", gap: 6 }}>
            <input
              type="number"
              aria-label={`${resolveLocalizedLabel(fld.label, language)} (${fld.field_id})`}
              disabled={!editable}
              min={fld.min_value ?? undefined}
              max={fld.max_value ?? undefined}
              step={fld.step ?? 0.01}
              value={String(rawVal)}
              onChange={(e) => {
                const parsed = parseFloat(e.target.value);
                if (Number.isFinite(parsed)) {
                  handleFieldChange(fld.field_id, parsed);
                }
              }}
              style={{
                flex: 1,
                minHeight: 40,
                padding: "0 10px",
                borderRadius: 7,
                border: "1px solid #334155",
                background: editable ? "#0f172a" : "#1e293b",
                color: editable ? "#f8fafc" : "#64748b",
                fontSize: 15,
                fontWeight: 800,
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                minWidth: 0,
              }}
            />
            {fld.unit && (
              <span style={{ fontSize: 12, fontWeight: 700, color: "#94a3b8" }}>
                {fld.unit}
              </span>
            )}
          </div>
        )}

        {fld.field_type === "select" && (
          <select
            aria-label={`${resolveLocalizedLabel(fld.label, language)} (${fld.field_id})`}
            disabled={!editable}
            value={String(rawVal)}
            onChange={(e) => handleFieldChange(fld.field_id, e.target.value)}
            style={{
              minHeight: 40,
              padding: "0 10px",
              borderRadius: 7,
              border: "1px solid #334155",
              background: editable ? "#0f172a" : "#1e293b",
              color: editable ? "#f8fafc" : "#64748b",
              fontSize: 13.5,
              fontWeight: 700,
            }}
          >
            {fld.options.map((opt) => (
              <option key={opt.value} value={opt.value}>
                {resolveLocalizedLabel(opt.label, language)}
              </option>
            ))}
          </select>
        )}

        {fld.field_type === "boolean" && (
          <button
            type="button"
            aria-label={`${resolveLocalizedLabel(fld.label, language)} (${fld.field_id})`}
            disabled={!editable}
            onClick={() => handleFieldChange(fld.field_id, !Boolean(rawVal))}
            style={{
              minHeight: 40,
              borderRadius: 7,
              border: Boolean(rawVal) ? "1px solid #10b981" : "1px solid #475569",
              background: Boolean(rawVal)
                ? "rgba(5, 150, 105, 0.35)"
                : "rgba(30, 41, 59, 0.8)",
              color: Boolean(rawVal) ? "#d1fae5" : "#cbd5e1",
              fontWeight: 800,
              fontSize: 13,
              cursor: editable ? "pointer" : "not-allowed",
            }}
          >
            {Boolean(rawVal)
              ? isVi
                ? "✓ ĐANG BẬT (ON)"
                : "✓ ENABLED (ON)"
              : isVi
                ? "ĐANG TẮT (OFF)"
                : "DISABLED (OFF)"}
          </button>
        )}

        {fld.field_type === "number" &&
          typeof fld.min_value === "number" &&
          typeof fld.max_value === "number" && (
            <div style={{ fontSize: 10.5, color: "#64748b" }}>
              {isVi ? "Giới hạn:" : "Range:"} [{fld.min_value} .. {fld.max_value}]{" "}
              {fld.unit}
            </div>
          )}
      </div>
    );
  };

  const renderGroupList = (groups: HmiParameterGroupDTO[]) =>
    groups.map((grp) => {
      const visibleFields = grp.fields.filter((f) => f.visible);
      if (visibleFields.length === 0) return null;
      return (
        <section
          key={grp.group_id}
          style={{
            padding: 12,
            borderRadius: 10,
            background: "#0f172a",
            border: "1px solid #1e293b",
            display: "flex",
            flexDirection: "column",
            gap: 10,
          }}
        >
          <div style={{ fontSize: 13, fontWeight: 800, color: "#38bdf8" }}>
            {resolveLocalizedLabel(grp.label, language)}
          </div>
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "repeat(auto-fit, minmax(200px, 1fr))",
              gap: 8,
            }}
          >
            {visibleFields.map(renderFieldCard)}
          </div>
        </section>
      );
    });

  const recipeGroups = useMemo(
    () =>
      (profile?.parameter_groups ?? []).filter((g) => g.tab_target === "recipe"),
    [profile],
  );
  const calibrationGroups = useMemo(
    () =>
      (profile?.parameter_groups ?? []).filter(
        (g) => g.tab_target === "calibration",
      ),
    [profile],
  );
  const visiblePresets = useMemo(
    () => (profile?.quick_presets ?? []).filter((p) => p.visible),
    [profile],
  );

  const dualWheelPreview = useMemo(() => {
    if (machineId !== "mr_ae20_dualwheel_grinder") return null;
    return computeDualWheelMicrometerPreview({
      wheel1MeasuredDiameterMm: Number(
        hmiValues.wheel1_measured_diameter_mm ?? 120.0,
      ),
      wheel2MeasuredDiameterMm: Number(
        hmiValues.wheel2_measured_diameter_mm ?? 125.0,
      ),
      wheel2MeasuredWidthMm: Number(hmiValues.wheel2_measured_width_mm ?? 10.0),
      spacerMeasuredWidthMm: Number(hmiValues.spacer_measured_width_mm ?? 4.5),
    });
  }, [hmiValues, machineId]);

  const tabsMeta: ReadonlyArray<{
    id: OperatorHmiTabId;
    vi: string;
    en: string;
  }> = [
    { id: "recipe", vi: "1. Vận Hành / Recipe", en: "1. Operate / Recipe" },
    { id: "jog", vi: "2. Jog & Đối Dao", en: "2. Jog & Probing" },
    {
      id: "calibration",
      vi: "3. Bù Đá & Hiệu Chuẩn",
      en: "3. Wear & Calibration",
    },
    {
      id: "commissioning",
      vi: "4. Nghiệm Thu & HMI",
      en: "4. Commissioning & HMI",
    },
  ];

  const droViewportElement = (
    <OperatorDroAndViewport
      manifest={manifest}
      simState={simState}
      dynamicWorkpieceMesh={dynamicWorkpieceMesh}
      metrologyReport={metrologyReport}
      certificationReport={certificationReport}
      selectedSliceMode={selectedSliceMode}
      selectedFluteIndex={selectedFluteIndex}
      language={language}
      lite2dMode={lite2dMode}
      layoutMode={layoutMode}
      playing={playing}
      cameraPreset={cameraPreset}
      cameraTriggerNonce={cameraTriggerNonce}
      frameDisplayModeOverride={frameDisplayModeOverride}
      showAopdLaserVolume={showAopdLaserVolume}
      showCollisionHighlights={showCollisionHighlights}
      advisoryThresholdMm={advisoryThresholdMm}
      onSelectCamera={onSelectCamera}
      onSelectShellMode={onSelectShellMode}
      onSelectSliceMode={onSelectSliceMode}
      onSelectFlute={onSelectFlute}
      onTogglePlay={() => (playing ? onPauseCycle() : onPlayCycle())}
      onStepFrame={onStepFrame}
      onViewportError={onViewportError}
    />
  );

  const touchTabsPanelElement = (
    <div
      style={{
        display: "flex",
        flexDirection: "column",
        height: "100%",
        minHeight: 0,
        minWidth: 0,
        background: "#0b1220",
        borderRight:
          layoutMode === "landscape_split" ? "1px solid #1e293b" : "none",
        borderTop:
          layoutMode === "portrait_stack" ? "1px solid #1e293b" : "none",
        overflow: "hidden",
      }}
    >
      {/* 4 Big Shop-Floor Touch Tab Buttons */}
      <div
        style={{
          display: "grid",
          gridTemplateColumns: "repeat(4, minmax(0, 1fr))",
          gap: 4,
          padding: "8px 10px",
          background: "#0f172a",
          borderBottom: "1px solid #1e293b",
          minWidth: 0,
        }}
      >
        {tabsMeta.map((tb) => {
          const active = activeTab === tb.id;
          return (
            <button
              key={tb.id}
              type="button"
              onClick={() => setActiveTab(tb.id)}
              style={{
                minHeight: 46,
                padding: "4px 6px",
                borderRadius: 8,
                border: active ? "1px solid #38bdf8" : "1px solid #334155",
                background: active ? "#0284c7" : "#1e293b",
                color: active ? "#ffffff" : "#cbd5e1",
                fontWeight: 800,
                fontSize: layoutMode === "portrait_stack" ? 11.5 : 12.5,
                lineHeight: 1.2,
                cursor: "pointer",
                overflow: "hidden",
                textOverflow: "ellipsis",
              }}
            >
              {isVi ? tb.vi : tb.en}
            </button>
          );
        })}
      </div>

      {/* Scrollable Active Tab Body */}
      <div
        style={{
          flex: 1,
          minHeight: 0,
          minWidth: 0,
          overflowY: "auto",
          overflowX: "hidden",
          padding: "10px 12px",
          display: "flex",
          flexDirection: "column",
          gap: 12,
        }}
      >
        {statusNotice && (
          <div
            style={{
              padding: "9px 12px",
              borderRadius: 8,
              fontSize: 12.5,
              fontWeight: 700,
              background:
                statusNotice.tone === "ok"
                  ? "rgba(6, 78, 59, 0.55)"
                  : statusNotice.tone === "warn"
                    ? "rgba(120, 53, 15, 0.55)"
                    : "rgba(127, 29, 29, 0.65)",
              border:
                statusNotice.tone === "ok"
                  ? "1px solid #10b981"
                  : statusNotice.tone === "warn"
                    ? "1px solid #f59e0b"
                    : "1px solid #ef4444",
              color: "#f8fafc",
            }}
          >
            {statusNotice.text}
          </div>
        )}

        {loadingProfile || !profile ? (
          <div style={{ padding: 20, color: "#94a3b8", textAlign: "center" }}>
            {isVi
              ? "Đang tải cấu hình Operator HMI..."
              : "Loading Operator HMI profile..."}
          </div>
        ) : activeTab === "recipe" ? (
          <>
            {/* Quick Touch Preset Grid */}
            {visiblePresets.length > 0 && (
              <section
                style={{
                  padding: 12,
                  borderRadius: 10,
                  background: "#0f172a",
                  border: "1px solid #1e293b",
                }}
              >
                <div
                  style={{
                    fontSize: 12.5,
                    fontWeight: 800,
                    color: "#38bdf8",
                    marginBottom: 8,
                  }}
                >
                  {isVi
                    ? "Chọn Nhanh Cỡ Dao / Chế Độ Chuẩn (Quick Presets)"
                    : "Shop-Floor Quick Tool / Recipe Presets"}
                </div>
                <div
                  style={{
                    display: "grid",
                    gridTemplateColumns: "repeat(auto-fill, minmax(92px, 1fr))",
                    gap: 8,
                  }}
                >
                  {visiblePresets.map((preset) => {
                    const isSel = selectedPresetId === preset.preset_id;
                    return (
                      <button
                        key={preset.preset_id}
                        type="button"
                        onClick={() => handleApplyPreset(preset.preset_id)}
                        style={{
                          minHeight: 54,
                          padding: "6px 8px",
                          borderRadius: 9,
                          border: isSel
                            ? "2px solid #38bdf8"
                            : "1px solid #334155",
                          background: isSel
                            ? "rgba(2, 132, 199, 0.32)"
                            : "#090f1d",
                          color: "#f8fafc",
                          display: "flex",
                          flexDirection: "column",
                          alignItems: "center",
                          justifyContent: "center",
                          gap: 2,
                          cursor: "pointer",
                        }}
                      >
                        {preset.badge && (
                          <span
                            style={{
                              fontSize: 10,
                              fontWeight: 800,
                              color: isSel ? "#7dd3fc" : "#94a3b8",
                            }}
                          >
                            {preset.badge}
                          </span>
                        )}
                        <span style={{ fontSize: 13.5, fontWeight: 900 }}>
                          {resolveLocalizedLabel(preset.label, language)}
                        </span>
                      </button>
                    );
                  })}
                </div>
              </section>
            )}

            {/* Recipe Parameter Groups */}
            {renderGroupList(recipeGroups)}

            {/* Shop-Floor Cycle & Safe Air-Cut Launch Bar */}
            <section
              style={{
                padding: 12,
                borderRadius: 10,
                background: "#0f172a",
                border: "1px solid #1e293b",
                display: "grid",
                gridTemplateColumns: "repeat(auto-fit, minmax(175px, 1fr))",
                gap: 8,
              }}
            >
              <button
                type="button"
                disabled={synthesizingCam || runningAirCut}
                onClick={() => void handleSynthesizeAndRunCycle()}
                style={{
                  minHeight: 54,
                  padding: "0 14px",
                  borderRadius: 9,
                  border: "1px solid #10b981",
                  background: "#059669",
                  color: "#ffffff",
                  fontSize: 14,
                  fontWeight: 900,
                  cursor:
                    synthesizingCam || runningAirCut ? "wait" : "pointer",
                }}
              >
                {synthesizingCam
                  ? isVi
                    ? "Đang tổng hợp CAM..."
                    : "Synthesizing CAM..."
                  : isVi
                    ? "▶ Tạo & Chạy Chu Trình"
                    : "▶ Synthesize & Run Cycle"}
              </button>

              <button
                type="button"
                disabled={synthesizingCam || runningAirCut}
                onClick={() => void handleRunSafeAirCut()}
                style={{
                  minHeight: 54,
                  padding: "0 14px",
                  borderRadius: 9,
                  border: "1px solid #38bdf8",
                  background: "#0369a1",
                  color: "#ffffff",
                  fontSize: 13.5,
                  fontWeight: 900,
                  cursor:
                    synthesizingCam || runningAirCut ? "wait" : "pointer",
                }}
              >
                {runningAirCut
                  ? isVi
                    ? "Đang kiểm tra Air-Cut..."
                    : "Compiling Safe Air-Cut..."
                  : isVi
                    ? "🛡️ Chạy Khan An Toàn (Air-Cut)"
                    : "🛡️ Safe Air-Cut Dry-Run"}
              </button>

              <button
                type="button"
                onClick={onPauseCycle}
                style={{
                  minHeight: 54,
                  padding: "0 14px",
                  borderRadius: 9,
                  border: "1px solid #f59e0b",
                  background: "#b45309",
                  color: "#ffffff",
                  fontSize: 13.5,
                  fontWeight: 900,
                  cursor: "pointer",
                }}
              >
                {isVi ? "⏸ Tạm Dừng" : "⏸ Pause Cycle"}
              </button>

              <button
                type="button"
                onClick={() => {
                  onPauseCycle();
                  onSendWsCommand({ cmd: "home" });
                }}
                style={{
                  minHeight: 54,
                  padding: "0 14px",
                  borderRadius: 9,
                  border: "1px solid #475569",
                  background: "#1e293b",
                  color: "#f8fafc",
                  fontSize: 13.5,
                  fontWeight: 800,
                  cursor: "pointer",
                }}
              >
                {isVi ? "⌂ Về Gốc Máy (Home)" : "⌂ Home All Axes"}
              </button>
            </section>
          </>
        ) : activeTab === "jog" ? (
          <>
            {/* Touch Jog Step & Speed Bar */}
            <section
              style={{
                padding: 12,
                borderRadius: 10,
                background: "#0f172a",
                border: "1px solid #1e293b",
                display: "flex",
                flexDirection: "column",
                gap: 10,
              }}
            >
              <div
                style={{
                  display: "flex",
                  justifyContent: "space-between",
                  alignItems: "center",
                  flexWrap: "wrap",
                  gap: 8,
                }}
              >
                <span style={{ fontSize: 13, fontWeight: 800, color: "#38bdf8" }}>
                  {isVi
                    ? "Bước Nhích Cảm Ứng (mm / độ)"
                    : "Touch Jog Increment (mm / deg)"}
                </span>
                <button
                  type="button"
                  onClick={() => setFastJog((f) => !f)}
                  style={{
                    minHeight: 38,
                    padding: "0 12px",
                    borderRadius: 7,
                    border: fastJog ? "1px solid #f59e0b" : "1px solid #38bdf8",
                    background: fastJog ? "#b45309" : "#1e293b",
                    color: "#ffffff",
                    fontSize: 12,
                    fontWeight: 800,
                    cursor: "pointer",
                  }}
                >
                  {fastJog
                    ? isVi
                      ? `Tốc độ NHANH (${profile.jog_config.fast_feed_mm_min} mm/ph)`
                      : `FAST (${profile.jog_config.fast_feed_mm_min} mm/min)`
                    : isVi
                      ? `Tốc độ CHẬM (${profile.jog_config.slow_feed_mm_min} mm/ph)`
                      : `SLOW (${profile.jog_config.slow_feed_mm_min} mm/min)`}
                </button>
              </div>

              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: `repeat(${profile.jog_config.jog_steps_mm.length}, minmax(0, 1fr))`,
                  gap: 6,
                }}
              >
                {profile.jog_config.jog_steps_mm.map((stepMm, idx) => {
                  const rotStep =
                    profile.jog_config.jog_steps_deg[
                      Math.min(idx, profile.jog_config.jog_steps_deg.length - 1)
                    ] ?? stepMm;
                  const active = selectedStepIdx === idx;
                  return (
                    <button
                      key={stepMm}
                      type="button"
                      onClick={() => setSelectedStepIdx(idx)}
                      style={{
                        minHeight: 46,
                        borderRadius: 8,
                        border: active
                          ? "2px solid #38bdf8"
                          : "1px solid #334155",
                        background: active ? "#0284c7" : "#090f1d",
                        color: "#ffffff",
                        fontWeight: 900,
                        fontSize: 13,
                        cursor: "pointer",
                      }}
                    >
                      <div>{stepMm} mm</div>
                      <div style={{ fontSize: 10, color: "#cbd5e1" }}>
                        {rotStep}°
                      </div>
                    </button>
                  );
                })}
              </div>
            </section>

            {/* Per-Axis Big Touch - / + Jog Pad */}
            <section
              style={{
                padding: 12,
                borderRadius: 10,
                background: "#0f172a",
                border: "1px solid #1e293b",
                display: "flex",
                flexDirection: "column",
                gap: 8,
              }}
            >
              {manifest &&
                Object.entries(manifest.axis_mapping).map(([ax, jId]) => {
                  const j = manifest.joints.find((item) => item.id === jId);
                  const isRot = j?.type === "revolute";
                  const curVal = simState?.axes[ax] ?? j?.home ?? 0;
                  return (
                    <div
                      key={ax}
                      style={{
                        display: "grid",
                        gridTemplateColumns: "82px 1fr 1fr",
                        gap: 8,
                        alignItems: "center",
                      }}
                    >
                      <div
                        style={{
                          padding: "8px",
                          borderRadius: 8,
                          background: "#090f1d",
                          border: "1px solid #1e293b",
                          textAlign: "center",
                        }}
                      >
                        <div
                          style={{
                            fontSize: 16,
                            fontWeight: 900,
                            color: "#38bdf8",
                          }}
                        >
                          {ax}
                        </div>
                        <div
                          style={{
                            fontSize: 11,
                            color: "#cbd5e1",
                            fontFamily: "ui-monospace, monospace",
                          }}
                        >
                          {curVal.toFixed(3)}
                          {isRot ? "°" : ""}
                        </div>
                      </div>

                      <button
                        type="button"
                        onClick={() => handleTouchJogAxis(ax, -1)}
                        style={{
                          minHeight: 52,
                          borderRadius: 8,
                          border: "1px solid #475569",
                          background: "#1e293b",
                          color: "#f8fafc",
                          fontSize: 16,
                          fontWeight: 900,
                          cursor: "pointer",
                        }}
                      >
                        − {ax}
                      </button>

                      <button
                        type="button"
                        onClick={() => handleTouchJogAxis(ax, 1)}
                        style={{
                          minHeight: 52,
                          borderRadius: 8,
                          border: "1px solid #38bdf8",
                          background: "#0369a1",
                          color: "#ffffff",
                          fontSize: 16,
                          fontWeight: 900,
                          cursor: "pointer",
                        }}
                      >
                        + {ax}
                      </button>
                    </div>
                  );
                })}

              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "1fr 1fr",
                  gap: 8,
                  marginTop: 4,
                }}
              >
                <button
                  type="button"
                  onClick={handleToggleManualSpindle}
                  style={{
                    minHeight: 48,
                    borderRadius: 8,
                    border: simState?.spindle_on
                      ? "1px solid #ef4444"
                      : "1px solid #38bdf8",
                    background: simState?.spindle_on ? "#991b1b" : "#1e293b",
                    color: "#ffffff",
                    fontWeight: 800,
                    fontSize: 13,
                    cursor: "pointer",
                  }}
                >
                  {simState?.spindle_on
                    ? isVi
                      ? "Tắt Trục Đá (M5)"
                      : "Stop Spindle (M5)"
                    : isVi
                      ? "Bật Thử Trục Đá (M3)"
                      : "Manual Spindle ON (M3)"}
                </button>
                <button
                  type="button"
                  onClick={() => onSendWsCommand({ cmd: "home" })}
                  style={{
                    minHeight: 48,
                    borderRadius: 8,
                    border: "1px solid #10b981",
                    background: "#065f46",
                    color: "#ffffff",
                    fontWeight: 800,
                    fontSize: 13,
                    cursor: "pointer",
                  }}
                >
                  {isVi ? "⌂ Về Gốc Máy (G53 Home)" : "⌂ Return All to G53 Home"}
                </button>
              </div>
            </section>
          </>
        ) : activeTab === "calibration" ? (
          <>
            {/* PIN Banner */}
            <div
              style={{
                padding: "10px 12px",
                borderRadius: 9,
                background: pinUnlocked
                  ? "rgba(6, 78, 59, 0.38)"
                  : "rgba(120, 53, 15, 0.38)",
                border: pinUnlocked
                  ? "1px solid #10b981"
                  : "1px solid #f59e0b",
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
                gap: 8,
                flexWrap: "wrap",
              }}
            >
              <span style={{ fontSize: 12.5, fontWeight: 700, color: "#f8fafc" }}>
                {pinUnlocked
                  ? isVi
                    ? "🔓 Đã mở khóa PIN Kỹ thuật viên — cho phép nhập bù đá & hiệu chuẩn."
                    : "🔓 Engineer PIN unlocked — wear & calibration inputs enabled."
                  : isVi
                    ? "🔒 Các thông số bù đá & hiệu chuẩn đang khóa bảo vệ bằng PIN."
                    : "🔒 Wear & calibration fields are protected by Engineer PIN."}
              </span>
              <button
                type="button"
                onClick={() => {
                  if (pinUnlocked) {
                    setPinUnlocked(false);
                    setActivePin("");
                  } else {
                    handleOpenPinModal();
                  }
                }}
                style={{
                  minHeight: 38,
                  padding: "0 14px",
                  borderRadius: 7,
                  border: "1px solid #f59e0b",
                  background: pinUnlocked ? "#1e293b" : "#b45309",
                  color: "#ffffff",
                  fontSize: 12,
                  fontWeight: 800,
                  cursor: "pointer",
                }}
              >
                {pinUnlocked
                  ? isVi
                    ? "Khóa Lại PIN"
                    : "Lock PIN"
                  : isVi
                    ? "Mở Khóa PIN"
                    : "Unlock PIN"}
              </button>
            </div>

            {/* Calibration Parameter Groups */}
            {renderGroupList(calibrationGroups)}

            {/* Dedicated Panme Dual-Wheel #1/#2 + Spacer Verification Card for MR-AE20 Dual-Wheel */}
            {machineId === "mr_ae20_dualwheel_grinder" && dualWheelPreview && (
              <section
                style={{
                  padding: 12,
                  borderRadius: 10,
                  background: "#0f172a",
                  border: "1px solid #38bdf8",
                  display: "flex",
                  flexDirection: "column",
                  gap: 10,
                }}
              >
                <div style={{ fontSize: 13.5, fontWeight: 800, color: "#7dd3fc" }}>
                  {isVi
                    ? "Kiểm Chứng Cụm Đá Kép Đồng Trục (Panme Đá #1 / Đá #2 + Khe Spacer + Cổ Kẹp ER32)"
                    : "Coaxial Dual-Wheel Micrometer Audit (Wheel #1/#2 + Spacer + ER32 Collet Clearance)"}
                </div>

                <div
                  style={{
                    display: "grid",
                    gridTemplateColumns: "repeat(auto-fit, minmax(135px, 1fr))",
                    gap: 8,
                    fontSize: 12,
                  }}
                >
                  <div
                    style={{
                      padding: 8,
                      borderRadius: 7,
                      background: "#090f1d",
                      border: "1px solid #1e293b",
                    }}
                  >
                    <div style={{ color: "#94a3b8", fontSize: 10.5 }}>
                      {isVi ? "Bán kính thực R_eff1 (12V9)" : "Wheel #1 R_eff1"}
                    </div>
                    <strong style={{ color: "#f8fafc", fontSize: 14 }}>
                      {dualWheelPreview.wheel1EffectiveRadiusMm.toFixed(3)} mm
                    </strong>
                    <div style={{ color: "#38bdf8", fontSize: 10.5 }}>
                      ΔR1 = -{dualWheelPreview.wheel1WearMm.toFixed(3)} mm
                    </div>
                  </div>
                  <div
                    style={{
                      padding: 8,
                      borderRadius: 7,
                      background: "#090f1d",
                      border: "1px solid #1e293b",
                    }}
                  >
                    <div style={{ color: "#94a3b8", fontSize: 10.5 }}>
                      {isVi ? "Bán kính thực R_eff2 (1A1)" : "Wheel #2 R_eff2"}
                    </div>
                    <strong style={{ color: "#f8fafc", fontSize: 14 }}>
                      {dualWheelPreview.wheel2EffectiveRadiusMm.toFixed(3)} mm
                    </strong>
                    <div style={{ color: "#34d399", fontSize: 10.5 }}>
                      ΔR2 = -{dualWheelPreview.wheel2WearMm.toFixed(3)} mm
                    </div>
                  </div>
                  {wheelCalResult && (
                    <div
                      style={{
                        padding: 8,
                        borderRadius: 7,
                        background: "rgba(6, 78, 59, 0.4)",
                        border: "1px solid #10b981",
                      }}
                    >
                      <div style={{ color: "#a7f3d0", fontSize: 10.5 }}>
                        {isVi ? "Khe hở cổ c_spindle_er32" : "ER32 Collet Clearance"}
                      </div>
                      <strong style={{ color: "#4ade80", fontSize: 14 }}>
                        {wheelCalResult.min_measured_collet_clearance_mm.toFixed(2)} mm · PASS
                      </strong>
                    </div>
                  )}
                </div>

                <button
                  type="button"
                  disabled={calibratingWheels}
                  onClick={() => void handleCalibrateDualWheels()}
                  style={{
                    minHeight: 46,
                    padding: "0 16px",
                    borderRadius: 8,
                    border: "1px solid #38bdf8",
                    background: "#0284c7",
                    color: "#ffffff",
                    fontSize: 13,
                    fontWeight: 800,
                    cursor: calibratingWheels ? "wait" : "pointer",
                  }}
                >
                  {calibratingWheels
                    ? isVi
                      ? "Đang kiểm tra va chạm cổ kẹp ER32..."
                      : "Checking 3D ER32 collet clearance..."
                    : isVi
                      ? "Áp Dụng Số Đo Panme & Kiểm Tra Va Cổ ER32"
                      : "Apply Micrometer Diameters & Verify ER32 Clearance"}
                </button>
              </section>
            )}
          </>
        ) : (
          <OperatorConfiguratorTab
            machineId={profile.machine_id}
            profile={profile}
            language={language}
            pinUnlocked={pinUnlocked}
            activePin={activePin}
            onRequestUnlockPin={handleOpenPinModal}
            onProfileSaved={(updated, rotatedPin) => {
              setProfile(updated);
              setHmiValues((prev) => ({
                ...extractInitialHmiValues(updated),
                ...prev,
              }));
              if (rotatedPin) {
                setActivePin(rotatedPin);
              }
            }}
            commissioningResult={commissioningResult}
            generatingCommissioning={generatingCommissioning}
            onGenerateCommissioning={handleGenerateCommissioningFromTab}
          />
        )}
      </div>
    </div>
  );

  return (
    <div
      style={{
        width: "100%",
        maxWidth: "100vw",
        height: "100vh",
        display: "flex",
        flexDirection: "column",
        background: "#060b14",
        color: "#f8fafc",
        overflow: "hidden",
        boxSizing: "border-box",
      }}
    >
      {/* Top Shop-Floor Touch Header Bar */}
      <header
        style={{
          padding: "8px 12px",
          background: "#0f172a",
          borderBottom: "1px solid #1e293b",
          display: "flex",
          flexWrap: "wrap",
          justifyContent: "space-between",
          alignItems: "center",
          gap: 8,
          minWidth: 0,
        }}
      >
        {/* Left: 3-Way Mode Switcher + Machine Selector */}
        <div
          style={{
            display: "flex",
            flexWrap: "wrap",
            alignItems: "center",
            gap: 8,
            minWidth: 0,
          }}
        >
          <div
            style={{
              display: "inline-flex",
              borderRadius: 8,
              overflow: "hidden",
              border: "1px solid #334155",
            }}
          >
            <button
              type="button"
              onClick={() => onChangeStudioMode("operator")}
              style={{
                minHeight: 36,
                padding: "0 11px",
                border: "none",
                background: "#0284c7",
                color: "#ffffff",
                fontWeight: 900,
                fontSize: 12,
                cursor: "pointer",
              }}
            >
              Operator HMI
            </button>
            <button
              type="button"
              onClick={() => onChangeStudioMode("simulation")}
              style={{
                minHeight: 36,
                padding: "0 11px",
                border: "none",
                borderLeft: "1px solid #334155",
                background: "#1e293b",
                color: "#cbd5e1",
                fontWeight: 700,
                fontSize: 12,
                cursor: "pointer",
              }}
            >
              Simulation
            </button>
            <button
              type="button"
              onClick={() => onChangeStudioMode("builder")}
              style={{
                minHeight: 36,
                padding: "0 11px",
                border: "none",
                borderLeft: "1px solid #334155",
                background: "#1e293b",
                color: "#cbd5e1",
                fontWeight: 700,
                fontSize: 12,
                cursor: "pointer",
              }}
            >
              Machine Builder
            </button>
          </div>

          <select
            aria-label={isVi ? "Chọn máy gia công (machine_id)" : "Select Machine (machine_id)"}
            value={manifest?.machine_id ?? ""}
            onChange={(e) => void onSelectMachine(e.target.value)}
            style={{
              minHeight: 36,
              maxWidth: layoutMode === "portrait_stack" ? 220 : 290,
              padding: "0 10px",
              borderRadius: 7,
              border: "1px solid #334155",
              background: "#090f1d",
              color: "#f8fafc",
              fontSize: 12.5,
              fontWeight: 700,
            }}
          >
            {machines.map((m) => (
              <option key={m.machine_id} value={m.machine_id}>
                {m.display_name}
              </option>
            ))}
          </select>
        </div>

        {/* Right: VI<->EN + Lite 2D DRO + PIN + WS Status */}
        <div
          style={{
            display: "flex",
            flexWrap: "wrap",
            alignItems: "center",
            gap: 6,
          }}
        >
          <button
            type="button"
            onClick={handleToggleLanguage}
            style={{
              minHeight: 36,
              padding: "0 12px",
              borderRadius: 7,
              border: "1px solid #38bdf8",
              background: "#0c4a6e",
              color: "#e0f2fe",
              fontWeight: 900,
              fontSize: 12,
              cursor: "pointer",
            }}
          >
            {language === "vi" ? "🇻🇳 VI ⇄ EN" : "🇬🇧 EN ⇄ VI"}
          </button>

          <button
            type="button"
            onClick={handleToggleLite2d}
            style={{
              minHeight: 36,
              padding: "0 12px",
              borderRadius: 7,
              border: lite2dMode ? "1px solid #f59e0b" : "1px solid #475569",
              background: lite2dMode ? "#b45309" : "#1e293b",
              color: "#ffffff",
              fontWeight: 800,
              fontSize: 12,
              cursor: "pointer",
            }}
          >
            {lite2dMode ? "⚡ Lite 2D DRO: ON" : "Lite 2D DRO: OFF"}
          </button>

          <button
            type="button"
            onClick={() => {
              if (pinUnlocked) {
                setPinUnlocked(false);
                setActivePin("");
              } else {
                handleOpenPinModal();
              }
            }}
            style={{
              minHeight: 36,
              padding: "0 12px",
              borderRadius: 7,
              border: pinUnlocked ? "1px solid #10b981" : "1px solid #f59e0b",
              background: pinUnlocked
                ? "rgba(6, 78, 59, 0.7)"
                : "rgba(120, 53, 15, 0.6)",
              color: "#ffffff",
              fontWeight: 800,
              fontSize: 12,
              cursor: "pointer",
            }}
          >
            {pinUnlocked ? "🔓 PIN" : "🔒 PIN"}
          </button>

          <span
            style={{
              padding: "5px 9px",
              borderRadius: 999,
              fontSize: 11,
              fontWeight: 800,
              background:
                wsStatus === "connected"
                  ? "rgba(16, 185, 129, 0.18)"
                  : "rgba(245, 158, 11, 0.2)",
              color: wsStatus === "connected" ? "#6ee7b7" : "#fcd34d",
            }}
          >
            {wsStatus === "connected" ? "60Hz LIVE" : wsStatus.toUpperCase()}
          </span>
        </div>
      </header>

      {/* Responsive Split Body:
          - Landscape: Left Touch Tabs | Right 3D+2D+DRO
          - Portrait (e.g. 768x1366): Top 3D/2D+DRO | Bottom Touch Tabs (zero horizontal clip!) */}
      <main
        style={{
          flex: 1,
          minHeight: 0,
          minWidth: 0,
          width: "100%",
          display: "grid",
          gridTemplateColumns:
            layoutMode === "landscape_split"
              ? "minmax(410px, 48%) minmax(0, 1fr)"
              : "minmax(0, 1fr)",
          gridTemplateRows:
            layoutMode === "portrait_stack"
              ? "minmax(275px, 42%) minmax(0, 1fr)"
              : "minmax(0, 1fr)",
          overflow: "hidden",
        }}
      >
        {layoutMode === "portrait_stack" ? (
          <>
            {droViewportElement}
            {touchTabsPanelElement}
          </>
        ) : (
          <>
            {touchTabsPanelElement}
            {droViewportElement}
          </>
        )}
      </main>

      {/* Touch Numeric Engineer PIN Pad Modal */}
      {pinModalOpen && (
        <div
          style={{
            position: "fixed",
            inset: 0,
            zIndex: 90,
            background: "rgba(2, 6, 23, 0.78)",
            display: "flex",
            alignItems: "center",
            justifyContent: "center",
            padding: 16,
          }}
        >
          <div
            style={{
              width: "100%",
              maxWidth: 340,
              padding: 18,
              borderRadius: 14,
              background: "#0f172a",
              border: "1px solid #38bdf8",
              display: "flex",
              flexDirection: "column",
              gap: 12,
            }}
          >
            <div
              style={{
                display: "flex",
                justifyContent: "space-between",
                alignItems: "center",
              }}
            >
              <strong style={{ fontSize: 15, color: "#f8fafc" }}>
                {isVi ? "Nhập Mã PIN Kỹ Thuật Viên" : "Enter Engineer PIN"}
              </strong>
              <button
                type="button"
                aria-label={isVi ? "Đóng hộp thoại PIN" : "Close PIN Dialog"}
                onClick={() => setPinModalOpen(false)}
                style={{
                  border: "none",
                  background: "transparent",
                  color: "#94a3b8",
                  fontSize: 18,
                  cursor: "pointer",
                }}
              >
                ✕
              </button>
            </div>

            <input
              type="text"
              inputMode="numeric"
              autoComplete="off"
              autoCorrect="off"
              autoCapitalize="off"
              spellCheck={false}
              data-lpignore="true"
              data-1p-ignore="true"
              name="engineer_kiosk_pin_code"
              aria-label={isVi ? "Mã PIN Kỹ Thuật Viên" : "Engineer PIN Code"}
              value={maskPinDisplay(pinInput)}
              onChange={(e) =>
                setPinInput((prev) =>
                  applyMaskedPinInputChange(prev, e.target.value, 12),
                )
              }
              onKeyDown={(e) => {
                if (e.key === "Enter" && !verifyingPin && pinInput.length >= 4) {
                  e.preventDefault();
                  void handleVerifyPin();
                } else if (e.key === "Escape") {
                  e.preventDefault();
                  setPinModalOpen(false);
                }
              }}
              placeholder="••••"
              style={{
                minHeight: 46,
                borderRadius: 8,
                border: "1px solid #334155",
                background: "#090f1d",
                color: "#f8fafc",
                fontSize: 22,
                textAlign: "center",
                letterSpacing: 6,
                fontWeight: 900,
              }}
            />

            <div
              style={{
                display: "grid",
                gridTemplateColumns: "repeat(3, 1fr)",
                gap: 8,
              }}
            >
              {["1", "2", "3", "4", "5", "6", "7", "8", "9", "C", "0", "⌫"].map(
                (key) => (
                  <button
                    key={key}
                    type="button"
                    onClick={() => {
                      if (key === "C") setPinInput("");
                      else if (key === "⌫") setPinInput((p) => p.slice(0, -1));
                      else if (pinInput.length < 12) setPinInput((p) => p + key);
                    }}
                    style={{
                      minHeight: 50,
                      borderRadius: 9,
                      border: "1px solid #334155",
                      background: "#1e293b",
                      color: "#f8fafc",
                      fontSize: 18,
                      fontWeight: 900,
                      cursor: "pointer",
                    }}
                  >
                    {key}
                  </button>
                ),
              )}
            </div>

            {pinError && (
              <div style={{ fontSize: 12, color: "#f87171", textAlign: "center" }}>
                {pinError}
              </div>
            )}

            <button
              type="button"
              disabled={verifyingPin || pinInput.length < 4}
              onClick={() => void handleVerifyPin()}
              style={{
                minHeight: 48,
                borderRadius: 9,
                border: "1px solid #10b981",
                background: "#059669",
                color: "#ffffff",
                fontSize: 14,
                fontWeight: 900,
                cursor: verifyingPin ? "wait" : "pointer",
              }}
            >
              {verifyingPin
                ? isVi
                  ? "Đang xác thực..."
                  : "Verifying..."
                : isVi
                  ? "Mở Khóa Kỹ Thuật Viên"
                  : "Unlock Engineer Mode"}
            </button>
          </div>
        </div>
      )}
    </div>
  );
};
