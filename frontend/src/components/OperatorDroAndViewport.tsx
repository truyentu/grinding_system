import React from "react";
import type {
  CameraPreset,
  DecodedWorkpieceMesh,
  GrinderCertificationReportDTO,
  MachineManifestDTO,
  MetrologyReportDTO,
  MetrologySliceMode,
  OperatorHmiLanguage,
  OperatorLayoutMode,
  ShellVisibilityMode,
  SimStateFrame,
  Vec3,
} from "../types/sim.ts";
import { SHELL_VISIBILITY_MODES } from "../types/sim.ts";
import {
  isAirCutActiveInFrame,
  shouldMountWebGl3DViewport,
} from "../utils/operatorHmiHelpers.ts";
import {
  CAMERA_PRESET_METADATA,
  COLLISION_LEVEL_STYLES,
  getHighestCollisionLevel,
} from "../utils/viewportHelpers.ts";
import { CrossSectionView } from "./CrossSectionView.tsx";
import { MachineViewport3D } from "./MachineViewport3D.tsx";

export interface OperatorDroAndViewportProps {
  manifest: MachineManifestDTO | null;
  simState: SimStateFrame | null;
  dynamicWorkpieceMesh: DecodedWorkpieceMesh | null;
  metrologyReport: MetrologyReportDTO | null;
  certificationReport: GrinderCertificationReportDTO | null;
  selectedSliceMode: MetrologySliceMode;
  selectedFluteIndex: number;
  language: OperatorHmiLanguage;
  lite2dMode: boolean;
  layoutMode: OperatorLayoutMode;
  playing: boolean;
  cameraPreset: CameraPreset;
  cameraTriggerNonce: number;
  frameDisplayModeOverride: ShellVisibilityMode | null;
  showAopdLaserVolume: boolean;
  showCollisionHighlights: boolean;
  advisoryThresholdMm: number;
  onSelectCamera: (preset: CameraPreset) => void;
  onSelectShellMode: (mode: ShellVisibilityMode) => void;
  onSelectSliceMode: (mode: MetrologySliceMode) => void;
  onSelectFlute: (fluteIndex: number) => void;
  onTogglePlay: () => void;
  onStepFrame: (frameIndex: number) => void;
  onViewportError: (code: string, message: string) => void;
}

export const OperatorDroAndViewport: React.FC<OperatorDroAndViewportProps> = ({
  manifest,
  simState,
  dynamicWorkpieceMesh,
  metrologyReport,
  certificationReport,
  selectedSliceMode,
  selectedFluteIndex,
  language,
  lite2dMode,
  layoutMode,
  playing,
  cameraPreset,
  cameraTriggerNonce,
  frameDisplayModeOverride,
  showAopdLaserVolume,
  showCollisionHighlights,
  advisoryThresholdMm,
  onSelectCamera,
  onSelectShellMode,
  onSelectSliceMode,
  onSelectFlute,
  onTogglePlay,
  onStepFrame,
  onViewportError,
}) => {
  const isVi = language === "vi";
  const mount3D = shouldMountWebGl3DViewport(lite2dMode);
  const highestLevel = simState
    ? getHighestCollisionLevel(simState.has_fatal_crash, simState.events)
    : null;
  const isAirCutActive = isAirCutActiveInFrame(simState);
  const statusStyle = highestLevel ? COLLISION_LEVEL_STYLES[highestLevel] : null;
  const maxFrameIdx = Math.max(0, (simState?.total_frames ?? 1) - 1);

  const axisEntries = manifest
    ? Object.entries(manifest.axis_mapping)
    : [];

  const fluteCount = certificationReport?.flute_results.length ?? 0;
  const hasRadialSlices = (certificationReport?.radial_slice_results?.length ?? 0) > 0;

  return (
    <div
      style={{
        display: "flex",
        flexDirection: "column",
        height: "100%",
        minHeight: 0,
        minWidth: 0,
        background: "#070d19",
        overflow: "hidden",
      }}
    >
      {/* 1. Shop-Floor High-Contrast Digital Readout (DRO) + Safety & Sensor LEDs */}
      <div
        style={{
          padding: layoutMode === "portrait_stack" ? "8px 10px" : "10px 14px",
          background: "#0f172a",
          borderBottom: "1px solid #1e293b",
          display: "flex",
          flexDirection: "column",
          gap: 8,
          minWidth: 0,
        }}
      >
        <div
          style={{
            display: "flex",
            flexWrap: "wrap",
            justifyContent: "space-between",
            alignItems: "center",
            gap: 8,
          }}
        >
          {/* Safety Tier Pill */}
          <div
            style={{
              display: "inline-flex",
              alignItems: "center",
              gap: 8,
              padding: "5px 10px",
              borderRadius: 6,
              background: statusStyle
                ? statusStyle.bgHex
                : isAirCutActive
                  ? "rgba(3, 105, 161, 0.38)"
                  : "rgba(6, 78, 59, 0.8)",
              border: `1px solid ${
                statusStyle
                  ? statusStyle.borderHex
                  : isAirCutActive
                    ? "#38bdf8"
                    : "#10b981"
              }`,
              color: statusStyle
                ? statusStyle.textHex
                : isAirCutActive
                  ? "#e0f2fe"
                  : "#d1fae5",
              fontSize: 12,
              fontWeight: 800,
            }}
          >
            <span>
              {highestLevel === "CRITICAL"
                ? isVi
                  ? "VA CHẠM NGHIÊM TRỌNG — DỪNG MÁY"
                  : "CRITICAL CRASH — HALTED"
                : highestLevel === "GUARD_TRIP"
                  ? isVi
                    ? "CẢM BIẾN / ĐẦU DÒ TÁC ĐỘNG"
                    : "PROBE / GUARD TRIPPED"
                  : highestLevel === "PROCESS"
                    ? isVi
                      ? "ĐANG CẮT / MÀI HỢP LỆ"
                      : "ACTIVE PROCESS CUT"
                    : isAirCutActive
                      ? isVi
                        ? "🛡️ CHẠY KHAN AN TOÀN (AIR-CUT · LÙI KHÔNG CHẠM)"
                        : "🛡️ SAFE AIR-CUT DRY-RUN (OFFSET · NO CONTACT)"
                      : isVi
                        ? "AN TOÀN — SẴN SÀNG"
                        : "SAFE — READY"}
            </span>
          </div>

          {/* Spindle + IN20/IN21 Probe LEDs */}
          <div style={{ display: "flex", flexWrap: "wrap", gap: 6, alignItems: "center" }}>
            <span
              style={{
                padding: "4px 9px",
                borderRadius: 999,
                fontSize: 11,
                fontWeight: 700,
                background: simState?.spindle_on
                  ? "rgba(2, 132, 199, 0.35)"
                  : "rgba(51, 65, 85, 0.55)",
                border: `1px solid ${simState?.spindle_on ? "#38bdf8" : "#475569"}`,
                color: simState?.spindle_on ? "#e0f2fe" : "#94a3b8",
              }}
            >
              {isVi ? "TRỤC ĐÁ:" : "SPINDLE:"}{" "}
              {simState?.spindle_on ? "ON" : "OFF"}
            </span>

            <span
              style={{
                padding: "4px 9px",
                borderRadius: 999,
                fontSize: 11,
                fontWeight: 700,
                background: simState?.probe_latch
                  ? "rgba(168, 85, 247, 0.3)"
                  : "rgba(30, 41, 59, 0.8)",
                border: `1px solid ${simState?.probe_latch ? "#c084fc" : "#334155"}`,
                color: simState?.probe_latch ? "#f3e8ff" : "#94a3b8",
              }}
            >
              {simState?.probe_latch
                ? `${simState.probe_latch.plc_input} LATCH (${simState.probe_latch.overtravel_mm.toFixed(2)}mm)`
                : "IN20 / IN21: IDLE"}
            </span>

            {lite2dMode && (
              <span
                style={{
                  padding: "4px 9px",
                  borderRadius: 999,
                  fontSize: 11,
                  fontWeight: 800,
                  background: "rgba(245, 158, 11, 0.22)",
                  border: "1px solid #f59e0b",
                  color: "#fde68a",
                }}
              >
                LITE 2D DRO (0 WebGL)
              </span>
            )}
          </div>
        </div>

        {/* Big-Digit Axis Coordinates Grid */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "repeat(auto-fit, minmax(112px, 1fr))",
            gap: 6,
            minWidth: 0,
          }}
        >
          {axisEntries.map(([axisName, jointId]) => {
            const j = manifest?.joints.find((item) => item.id === jointId);
            const isRotary = j?.type === "revolute";
            const rawVal = simState?.axes[axisName] ?? j?.home ?? 0;
            const unit = isRotary ? "°" : "mm";
            return (
              <div
                key={axisName}
                style={{
                  padding: layoutMode === "portrait_stack" ? "6px 8px" : "8px 10px",
                  borderRadius: 8,
                  background: "#090f1d",
                  border: "1px solid #1e293b",
                  display: "flex",
                  justifyContent: "space-between",
                  alignItems: "baseline",
                  gap: 6,
                  minWidth: 0,
                }}
              >
                <span
                  style={{
                    fontSize: layoutMode === "portrait_stack" ? 15 : 18,
                    fontWeight: 900,
                    color: "#38bdf8",
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  {axisName}
                </span>
                <span
                  style={{
                    fontSize: layoutMode === "portrait_stack" ? 16 : 20,
                    fontWeight: 800,
                    color: "#f8fafc",
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                    whiteSpace: "nowrap",
                  }}
                >
                  {rawVal.toFixed(3)}
                  <span style={{ fontSize: 11, color: "#94a3b8", marginLeft: 3 }}>
                    {unit}
                  </span>
                </span>
              </div>
            );
          })}
        </div>
      </div>

      {/* 2. Main Visual Area: Either [3D Live + 2D Slice] OR [Zero-WebGL Lite 2D DRO + 2D Slice] */}
      <div
        style={{
          flex: 1,
          minHeight: 0,
          minWidth: 0,
          display: "grid",
          gridTemplateRows: mount3D
            ? layoutMode === "portrait_stack"
              ? "1fr"
              : "1fr 228px"
            : "1fr",
          overflow: "hidden",
        }}
      >
        {mount3D ? (
          <div style={{ position: "relative", width: "100%", height: "100%", minHeight: 0 }}>
            {manifest ? (
              <MachineViewport3D
                machineId={manifest.machine_id}
                worldUp={simState?.world_up ?? manifest.world_up}
                machineCategory={manifest.machine_category}
                links={manifest.links}
                mounts={manifest.mounts}
                hasWorkpiece={manifest.has_workpiece}
                dynamicWorkpieceMesh={dynamicWorkpieceMesh}
                runtimeOptions={manifest.runtime_options}
                advisoryThresholdMm={advisoryThresholdMm}
                simState={simState}
                cameraPreset={cameraPreset}
                cameraTriggerNonce={cameraTriggerNonce}
                frameDisplayModeOverride={frameDisplayModeOverride}
                showAopdLaserVolume={showAopdLaserVolume}
                showCollisionHighlights={showCollisionHighlights}
                builderMode={false}
                selectedJoint={null}
                gizmoMode="translate"
                builderPickMode="none"
                keepWorldPose={false}
                measureP1={null as Vec3 | null}
                measureP2={null as Vec3 | null}
                onViewportError={onViewportError}
              />
            ) : (
              <div
                style={{
                  display: "flex",
                  height: "100%",
                  alignItems: "center",
                  justifyContent: "center",
                  color: "#94a3b8",
                }}
              >
                {isVi ? "Đang tải mô hình máy 3D..." : "Loading 3D Digital Twin..."}
              </div>
            )}

            {/* Prominent 3D Overlay Banner when Safe Air-Cut Dry-Run is loaded/playing */}
            {isAirCutActive && (
              <div
                style={{
                  position: "absolute",
                  top: 8,
                  left: 8,
                  right: 8,
                  padding: "7px 12px",
                  borderRadius: 8,
                  background: "rgba(3, 105, 161, 0.88)",
                  border: "1px solid #38bdf8",
                  color: "#f0f9ff",
                  fontSize: 12,
                  fontWeight: 700,
                  lineHeight: 1.35,
                  pointerEvents: "none",
                  boxShadow: "0 4px 12px rgba(0, 0, 0, 0.45)",
                }}
              >
                {isVi
                  ? '🛡️ ĐANG PHÁT CHẠY KHAN (AIR-CUT): Quỹ đạo đã chủ động lùi xa Đá & Probe để kiểm tra an toàn. Bấm "▶ Tạo & Chạy Chu Trình" để chạy mài thật.'
                  : '🛡️ SAFE AIR-CUT ACTIVE: Trajectory is intentionally offset away from Wheel & Probe. Click "▶ Synthesize & Run Cycle" for real grinding contact.'}
              </div>
            )}

            {/* Quick Floating Camera & Shell Touch Pills */}
            <div
              style={{
                position: "absolute",
                bottom: 8,
                left: 8,
                right: 8,
                display: "flex",
                flexWrap: "wrap",
                justifyContent: "space-between",
                gap: 6,
                pointerEvents: "none",
              }}
            >
              <div style={{ display: "flex", gap: 4, flexWrap: "wrap", pointerEvents: "auto" }}>
                {CAMERA_PRESET_METADATA.slice(0, 3).map((cam) => (
                  <button
                    key={cam.preset}
                    type="button"
                    onClick={() => onSelectCamera(cam.preset)}
                    style={{
                      padding: "5px 8px",
                      borderRadius: 6,
                      border:
                        cameraPreset === cam.preset
                          ? "1px solid #38bdf8"
                          : "1px solid #334155",
                      background:
                        cameraPreset === cam.preset
                          ? "rgba(2, 132, 199, 0.9)"
                          : "rgba(15, 23, 42, 0.85)",
                      color: "#f8fafc",
                      fontSize: 11,
                      fontWeight: 700,
                      cursor: "pointer",
                    }}
                  >
                    {cam.shortLabel}
                  </button>
                ))}
              </div>
              <div style={{ display: "flex", gap: 4, pointerEvents: "auto" }}>
                {SHELL_VISIBILITY_MODES.map((m) => (
                  <button
                    key={m}
                    type="button"
                    onClick={() => onSelectShellMode(m)}
                    style={{
                      padding: "5px 8px",
                      borderRadius: 6,
                      border:
                        frameDisplayModeOverride === m
                          ? "1px solid #38bdf8"
                          : "1px solid #334155",
                      background:
                        frameDisplayModeOverride === m
                          ? "rgba(2, 132, 199, 0.9)"
                          : "rgba(15, 23, 42, 0.85)",
                      color: "#f8fafc",
                      fontSize: 11,
                      fontWeight: 700,
                      cursor: "pointer",
                    }}
                  >
                    {m === "XRAY_GHOST" ? "X-RAY" : m}
                  </button>
                ))}
              </div>
            </div>
          </div>
        ) : null}

        {/* 2D Cross-Section & Telemetry Strip (Always rendered in Lite 2D; rendered in Landscape Split for 3D) */}
        {(!mount3D || layoutMode === "landscape_split") && (
          <div
            style={{
              padding: "8px 12px",
              background: "#0b1220",
              borderTop: mount3D ? "1px solid #1e293b" : "none",
              display: "grid",
              gridTemplateColumns:
                layoutMode === "landscape_split" ? "minmax(260px, 340px) 1fr" : "1fr",
              gap: 10,
              alignItems: "center",
              overflowY: "auto",
              minHeight: 0,
              minWidth: 0,
            }}
          >
            <CrossSectionView report={metrologyReport} />
            <div style={{ display: "flex", flexDirection: "column", gap: 6, minWidth: 0 }}>
              <div style={{ display: "flex", gap: 6, flexWrap: "wrap", alignItems: "center" }}>
                <strong style={{ fontSize: 12, color: "#e2e8f0" }}>
                  {isVi ? "Mặt Cắt Kiểm Tra 2D:" : "2D Metrology Slice:"}
                </strong>
                {hasRadialSlices && (
                  <>
                    <button
                      type="button"
                      onClick={() => onSelectSliceMode("endface")}
                      style={{
                        padding: "4px 8px",
                        borderRadius: 5,
                        border: "1px solid #334155",
                        background: selectedSliceMode === "endface" ? "#0284c7" : "#1e293b",
                        color: "#ffffff",
                        fontSize: 11,
                        fontWeight: 700,
                        cursor: "pointer",
                      }}
                    >
                      {isVi ? "Mặt Đầu" : "End-Face"}
                    </button>
                    <button
                      type="button"
                      onClick={() => onSelectSliceMode("radial_od")}
                      style={{
                        padding: "4px 8px",
                        borderRadius: 5,
                        border: "1px solid #334155",
                        background: selectedSliceMode === "radial_od" ? "#0284c7" : "#1e293b",
                        color: "#ffffff",
                        fontSize: 11,
                        fontWeight: 700,
                        cursor: "pointer",
                      }}
                    >
                      {isVi ? "Thân Xoắn OD" : "Radial OD"}
                    </button>
                  </>
                )}
                {fluteCount > 1 &&
                  Array.from({ length: fluteCount }, (_, idx) => idx + 1).map((fl) => (
                    <button
                      key={fl}
                      type="button"
                      onClick={() => onSelectFlute(fl)}
                      style={{
                        padding: "4px 8px",
                        borderRadius: 5,
                        border: "1px solid #334155",
                        background: selectedFluteIndex === fl ? "#0f766e" : "#1e293b",
                        color: "#ffffff",
                        fontSize: 11,
                        fontWeight: 700,
                        cursor: "pointer",
                      }}
                    >
                      F{fl}
                    </button>
                  ))}
              </div>

              <div
                style={{
                  display: "grid",
                  gridTemplateColumns: "repeat(auto-fit, minmax(120px, 1fr))",
                  gap: 6,
                  fontSize: 12,
                }}
              >
                <div
                  style={{
                    padding: "6px 8px",
                    borderRadius: 6,
                    background: "#0f172a",
                    border: "1px solid #1e293b",
                  }}
                >
                  <div style={{ fontSize: 10, color: "#94a3b8" }}>
                    {isVi ? "Góc Sát Chính α1" : "Primary Relief α1"}
                  </div>
                  <strong style={{ color: "#38bdf8", fontSize: 14 }}>
                    {typeof metrologyReport?.primary_clearance_deg === "number"
                      ? `${metrologyReport.primary_clearance_deg.toFixed(2)}°`
                      : "—"}
                  </strong>
                </div>
                <div
                  style={{
                    padding: "6px 8px",
                    borderRadius: 6,
                    background: "#0f172a",
                    border: "1px solid #1e293b",
                  }}
                >
                  <div style={{ fontSize: 10, color: "#94a3b8" }}>
                    {isVi ? "Góc Sát Phụ α2" : "Secondary Relief α2"}
                  </div>
                  <strong style={{ color: "#34d399", fontSize: 14 }}>
                    {typeof metrologyReport?.secondary_clearance_deg === "number"
                      ? `${metrologyReport.secondary_clearance_deg.toFixed(2)}°`
                      : "—"}
                  </strong>
                </div>
                <div
                  style={{
                    padding: "6px 8px",
                    borderRadius: 6,
                    background: "#0f172a",
                    border: "1px solid #1e293b",
                  }}
                >
                  <div style={{ fontSize: 10, color: "#94a3b8" }}>
                    {isVi ? "Bề Rộng Cạnh Land" : "Primary Land Width"}
                  </div>
                  <strong style={{ color: "#f8fafc", fontSize: 14 }}>
                    {typeof metrologyReport?.land_width_mm === "number"
                      ? `${metrologyReport.land_width_mm.toFixed(3)} mm`
                      : "—"}
                  </strong>
                </div>
                <div
                  style={{
                    padding: "6px 8px",
                    borderRadius: 6,
                    background: "#0f172a",
                    border: "1px solid #1e293b",
                  }}
                >
                  <div style={{ fontSize: 10, color: "#94a3b8" }}>
                    {isVi ? "Chứng Nhận CAM" : "CAM Certification"}
                  </div>
                  <strong
                    style={{
                      color:
                        certificationReport?.verdict === "PASS"
                          ? "#4ade80"
                          : certificationReport?.verdict === "FAIL"
                            ? "#f87171"
                            : "#94a3b8",
                      fontSize: 14,
                    }}
                  >
                    {certificationReport?.verdict ?? "STANDBY"}
                  </strong>
                </div>
              </div>
            </div>
          </div>
        )}
      </div>

      {/* 3. Compact Touch Scrubber & Cycle Progress Bar */}
      <div
        style={{
          padding: "6px 12px",
          background: "#0f172a",
          borderTop: "1px solid #1e293b",
          display: "flex",
          alignItems: "center",
          gap: 10,
          minWidth: 0,
        }}
      >
        <button
          type="button"
          disabled={!simState || simState.total_frames === 0}
          onClick={onTogglePlay}
          style={{
            minHeight: 38,
            padding: "0 14px",
            borderRadius: 6,
            border: "none",
            background:
              !simState || simState.total_frames === 0
                ? "#334155"
                : playing
                  ? "#f59e0b"
                  : "#0ea5e9",
            color: "#ffffff",
            fontWeight: 700,
            fontSize: 12,
            cursor:
              !simState || simState.total_frames === 0 ? "not-allowed" : "pointer",
          }}
        >
          {playing ? (isVi ? "Tạm Dừng" : "Pause") : isVi ? "Chạy Mô Phỏng" : "Play"}
        </button>

        <input
          type="range"
          aria-label={
            isVi ? "Thanh tua khung hình mô phỏng" : "Simulation Cycle Frame Scrubber"
          }
          min={0}
          max={maxFrameIdx}
          disabled={!simState || simState.total_frames === 0}
          value={simState?.frame_index ?? 0}
          onChange={(e) => onStepFrame(parseInt(e.target.value, 10))}
          style={{ flex: 1, minWidth: 60 }}
        />

        <span
          style={{
            fontSize: 11,
            fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
            color: "#cbd5e1",
            whiteSpace: "nowrap",
          }}
        >
          {simState?.frame_index ?? 0}/{maxFrameIdx} · {simState?.label ?? "Idle"}
        </span>
      </div>
    </div>
  );
};
