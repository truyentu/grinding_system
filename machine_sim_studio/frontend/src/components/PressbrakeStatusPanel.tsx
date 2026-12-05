import React from "react";
import type {
  CyclePhase,
  PedalState,
  RuntimeOptionsDTO,
  SimStateFrame,
} from "../types/sim.ts";
import { classifySkewLevel } from "../utils/viewportHelpers.ts";
import type { SkewLevel } from "../utils/viewportHelpers.ts";

export interface PressbrakeStatusPanelProps {
  simState: SimStateFrame | null;
  runtimeOptions?: RuntimeOptionsDTO;
  showAopdLaserVolume?: boolean;
  warningSkewMm?: number;
  tripSkewMm?: number;
  maxTiltMm?: number;
}

interface PhaseStageMeta {
  phase: CyclePhase;
  shortLabel: string;
}

const CYCLE_STAGE_STRIP: readonly PhaseStageMeta[] = [
  { phase: "Preparing", shortLabel: "1 Prep" },
  { phase: "Positioning", shortLabel: "2 Pos" },
  { phase: "FastApproach", shortLabel: "3 Fast" },
  { phase: "MuteTransition", shortLabel: "4 Mute" },
  { phase: "Bending", shortLabel: "5 Bend" },
  { phase: "Dwell", shortLabel: "6 Dwell" },
  { phase: "Decompression", shortLabel: "7 Decomp" },
  { phase: "Returning", shortLabel: "8 Return" },
  { phase: "Completed", shortLabel: "✓ Done" },
] as const;

const ALERT_PHASE_META: Partial<
  Record<
    CyclePhase,
    { label: string; bg: string; border: string; text: string; pulse?: boolean }
  >
> = {
  StopRequested: {
    label: "STOP REQUESTED",
    bg: "rgba(120, 53, 15, 0.78)",
    border: "#f59e0b",
    text: "#fef3c7",
  },
  Stopped: {
    label: "STOPPED",
    bg: "rgba(71, 85, 105, 0.55)",
    border: "#f59e0b",
    text: "#fde68a",
  },
  FaultStopped: {
    label: "FAULT STOPPED",
    bg: "rgba(127, 29, 29, 0.85)",
    border: "#ef4444",
    text: "#fecaca",
    pulse: true,
  },
  Faulted: {
    label: "FAULTED",
    bg: "rgba(127, 29, 29, 0.85)",
    border: "#ef4444",
    text: "#fecaca",
    pulse: true,
  },
  Homing: {
    label: "HOMING",
    bg: "rgba(14, 116, 144, 0.65)",
    border: "#38bdf8",
    text: "#e0f2fe",
  },
  Unknown: {
    label: "UNKNOWN PHASE",
    bg: "rgba(71, 85, 105, 0.65)",
    border: "#94a3b8",
    text: "#e2e8f0",
  },
};

const PEDAL_STYLE: Record<
  PedalState,
  { dot: string; bg: string; border: string; text: string }
> = {
  Unknown: {
    dot: "#64748b",
    bg: "#0f172a",
    border: "#475569",
    text: "#94a3b8",
  },
  Released: {
    dot: "#94a3b8",
    bg: "#0f172a",
    border: "#334155",
    text: "#cbd5e1",
  },
  ReadyMid: {
    dot: "#38bdf8",
    bg: "rgba(2, 132, 199, 0.22)",
    border: "#38bdf8",
    text: "#e0f2fe",
  },
  DownBend: {
    dot: "#22c55e",
    bg: "rgba(22, 163, 74, 0.22)",
    border: "#22c55e",
    text: "#bbf7d0",
  },
  EmergencyStop: {
    dot: "#ef4444",
    bg: "rgba(127, 29, 29, 0.82)",
    border: "#ef4444",
    text: "#fecaca",
  },
};

const SKEW_STYLE: Record<
  SkewLevel,
  { bar: string; bg: string; border: string; text: string }
> = {
  NORMAL: {
    bar: "#22c55e",
    bg: "rgba(6, 78, 59, 0.65)",
    border: "#10b981",
    text: "#a7f3d0",
  },
  ADVISORY: {
    bar: "#f59e0b",
    bg: "rgba(120, 53, 15, 0.78)",
    border: "#f59e0b",
    text: "#fef3c7",
  },
  CRITICAL: {
    bar: "#ef4444",
    bg: "rgba(127, 29, 29, 0.85)",
    border: "#ef4444",
    text: "#fecaca",
  },
};

function formatNum(value: number | undefined | null, digits = 2, suffix = ""): string {
  if (typeof value !== "number" || !Number.isFinite(value)) {
    return "—";
  }
  return `${value.toFixed(digits)}${suffix}`;
}

function formatAngles(angles: number[] | undefined): string {
  if (!Array.isArray(angles) || angles.length === 0) {
    return "—";
  }
  const finite = angles.filter((a) => typeof a === "number" && Number.isFinite(a));
  if (finite.length === 0) return "—";
  return finite.map((a) => `${a.toFixed(1)}°`).join(" / ");
}

export const PressbrakeStatusPanel: React.FC<PressbrakeStatusPanelProps> = ({
  simState,
  runtimeOptions,
  showAopdLaserVolume = true,
  warningSkewMm = 0.3,
  tripSkewMm = 1.0,
  maxTiltMm = 1.5,
}) => {
  const pb = simState?.pressbrake_state;
  const deform = simState?.workpiece_deform;
  const cyclePhase: CyclePhase = simState?.cycle_phase ?? "Idle";

  const activeStageIndex = CYCLE_STAGE_STRIP.findIndex(
    (item) => item.phase === cyclePhase,
  );
  const alertMeta = ALERT_PHASE_META[cyclePhase];

  const pedal: PedalState | null = pb?.pedal ?? null;
  const pedalVisual = pedal ? PEDAL_STYLE[pedal] : PEDAL_STYLE.Released;
  const stoLatched = Boolean(pb?.safety_sto_latched);

  const aopdInstalled = runtimeOptions?.aopd_laser_guard_installed !== false;
  const aopdBlocked = aopdInstalled && Boolean(pb?.aopd_blocked);
  const aopdStatus: "CLEAR" | "BLOCKED" | "DISABLED" = !aopdInstalled
    ? "DISABLED"
    : aopdBlocked
      ? "BLOCKED"
      : "CLEAR";

  const rawSkewMm =
    typeof pb?.y1_y2_skew_mm === "number" && Number.isFinite(pb.y1_y2_skew_mm)
      ? pb.y1_y2_skew_mm
      : typeof simState?.axes?.Y1 === "number" &&
          typeof simState?.axes?.Y2 === "number" &&
          Number.isFinite(simState.axes.Y1) &&
          Number.isFinite(simState.axes.Y2)
        ? simState.axes.Y1 - simState.axes.Y2
        : 0;
  const absSkewMm = Math.abs(rawSkewMm);
  const skewLevel = classifySkewLevel(rawSkewMm, warningSkewMm, tripSkewMm);
  const skewVisual = SKEW_STYLE[skewLevel];

  const barScaleMax = Math.max(maxTiltMm, tripSkewMm * 1.25, 0.5);
  const barFillPct = Math.min(100, (absSkewMm / barScaleMax) * 100);
  const warnTickPct = Math.min(100, (warningSkewMm / barScaleMax) * 100);
  const tripTickPct = Math.min(100, (tripSkewMm / barScaleMax) * 100);

  const crowningMm =
    typeof pb?.crowning_mm === "number" && Number.isFinite(pb.crowning_mm)
      ? pb.crowning_mm
      : typeof simState?.axes?.CROWN === "number" &&
          Number.isFinite(simState.axes.CROWN)
        ? simState.axes.CROWN
        : undefined;

  const activeFaultCodes = Array.isArray(pb?.active_fault_codes)
    ? pb.active_fault_codes
    : [];

  const yFeedbackLabel =
    runtimeOptions?.y_feedback_mode === "WithoutLinearScaleServoOaOb"
      ? "No-Scale OA/OB"
      : runtimeOptions?.y_feedback_mode === "WithLinearScale"
        ? "Linear Scale"
        : null;

  return (
    <section style={{ display: "flex", flexDirection: "column", gap: 8 }}>
      {/* Header & Active CyclePhase Pill */}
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
            fontSize: 11,
            fontWeight: 600,
            textTransform: "uppercase",
            letterSpacing: "0.05em",
            color: "#94a3b8",
          }}
        >
          Pressbrake 7-Axis Status
        </span>
        <span
          style={{
            fontSize: 10,
            fontWeight: 700,
            padding: "2px 7px",
            borderRadius: 999,
            background: alertMeta
              ? alertMeta.bg
              : cyclePhase === "Completed"
                ? "rgba(6, 78, 59, 0.78)"
                : activeStageIndex >= 0
                  ? "rgba(2, 132, 199, 0.25)"
                  : "#1e293b",
            border: `1px solid ${
              alertMeta
                ? alertMeta.border
                : cyclePhase === "Completed"
                  ? "#10b981"
                  : activeStageIndex >= 0
                    ? "#38bdf8"
                    : "#334155"
            }`,
            color: alertMeta
              ? alertMeta.text
              : cyclePhase === "Completed"
                ? "#a7f3d0"
                : activeStageIndex >= 0
                  ? "#e0f2fe"
                  : "#94a3b8",
          }}
        >
          {cyclePhase}
        </span>
      </div>

      {/* Main Card */}
      <div
        style={{
          padding: 10,
          background: "#1e293b",
          border: `1px solid ${
            stoLatched || skewLevel === "CRITICAL" || aopdBlocked
              ? "#ef4444"
              : skewLevel === "ADVISORY"
                ? "#f59e0b"
                : "#334155"
          }`,
          borderRadius: 8,
          display: "flex",
          flexDirection: "column",
          gap: 9,
        }}
      >
        {/* Alert Banner for StopRequested / Stopped / FaultStopped / Homing */}
        {alertMeta && (
          <div
            className={alertMeta.pulse ? "mss-pulse-critical" : undefined}
            style={{
              padding: "5px 8px",
              borderRadius: 6,
              background: alertMeta.bg,
              border: `1px solid ${alertMeta.border}`,
              color: alertMeta.text,
              fontSize: 11,
              fontWeight: 700,
              display: "flex",
              justifyContent: "space-between",
              alignItems: "center",
            }}
          >
            <span>{alertMeta.label}</span>
            <span style={{ fontSize: 10, opacity: 0.85 }}>{cyclePhase}</span>
          </div>
        )}

        {/* 8-Phase + Completed CyclePhase Visual Progress Strip */}
        <div>
          <div
            style={{
              fontSize: 10,
              color: "#94a3b8",
              marginBottom: 4,
              display: "flex",
              justifyContent: "space-between",
            }}
          >
            <span>Cycle Sequence</span>
            {yFeedbackLabel && (
              <span style={{ color: "#64748b" }}>{yFeedbackLabel}</span>
            )}
          </div>
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "repeat(3, 1fr)",
              gap: 4,
            }}
          >
            {CYCLE_STAGE_STRIP.map((stage, idx) => {
              const isActive = idx === activeStageIndex;
              const isCompleted =
                activeStageIndex >= 0 && idx < activeStageIndex;
              const isDoneActive = isActive && stage.phase === "Completed";

              return (
                <div
                  key={stage.phase}
                  title={stage.phase}
                  style={{
                    padding: "4px 5px",
                    borderRadius: 5,
                    textAlign: "center",
                    fontSize: 10,
                    fontWeight: isActive ? 700 : 600,
                    background: isDoneActive
                      ? "rgba(16, 185, 129, 0.3)"
                      : isActive
                        ? "#0284c7"
                        : isCompleted
                          ? "rgba(16, 185, 129, 0.14)"
                          : "#0f172a",
                    border: `1px solid ${
                      isDoneActive
                        ? "#10b981"
                        : isActive
                          ? "#38bdf8"
                          : isCompleted
                            ? "rgba(16, 185, 129, 0.55)"
                            : "#334155"
                    }`,
                    color: isDoneActive
                      ? "#a7f3d0"
                      : isActive
                        ? "#ffffff"
                        : isCompleted
                          ? "#6ee7b7"
                          : "#64748b",
                    whiteSpace: "nowrap",
                    overflow: "hidden",
                    textOverflow: "ellipsis",
                  }}
                >
                  {stage.shortLabel}
                </div>
              );
            })}
          </div>
        </div>

        {/* Pedal, STO Latched, and AOPD Beam Status Strip */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1fr",
            gap: 6,
          }}
        >
          {/* PedalState */}
          <div
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: pedalVisual.bg,
              border: `1px solid ${pedalVisual.border}`,
              display: "flex",
              flexDirection: "column",
              gap: 2,
            }}
          >
            <span style={{ fontSize: 9.5, color: "#94a3b8", textTransform: "uppercase" }}>
              Pedal
            </span>
            <div
              style={{
                display: "flex",
                alignItems: "center",
                gap: 5,
                fontSize: 11,
                fontWeight: 700,
                color: pedalVisual.text,
              }}
            >
              <span
                style={{
                  width: 7,
                  height: 7,
                  borderRadius: "50%",
                  background: pedalVisual.dot,
                  flexShrink: 0,
                }}
              />
              <span>{pedal ?? "Released"}</span>
            </div>
          </div>

          {/* STO Latched Alarm Pill */}
          <div
            className={stoLatched ? "mss-pulse-critical" : undefined}
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: stoLatched
                ? "rgba(127, 29, 29, 0.85)"
                : "rgba(6, 78, 59, 0.5)",
              border: `1px solid ${stoLatched ? "#ef4444" : "#10b981"}`,
              display: "flex",
              flexDirection: "column",
              gap: 2,
            }}
          >
            <span style={{ fontSize: 9.5, color: "#94a3b8", textTransform: "uppercase" }}>
              Safety STO
            </span>
            <span
              style={{
                fontSize: 11,
                fontWeight: 700,
                color: stoLatched ? "#fecaca" : "#a7f3d0",
              }}
            >
              {stoLatched ? "STO LATCHED" : "STO CLEAR"}
            </span>
          </div>

          {/* AOPD Beam Status */}
          <div
            className={aopdBlocked ? "mss-pulse-critical" : undefined}
            title={
              !aopdInstalled
                ? "AOPD laser guard hardware disabled in machine config"
                : !showAopdLaserVolume
                  ? "AOPD beam visual overlay hidden (guard checks remain 100% active)"
                  : "AOPD Lazersafe TX/RX laser curtain status"
            }
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background:
                aopdStatus === "BLOCKED"
                  ? "rgba(127, 29, 29, 0.85)"
                  : aopdStatus === "CLEAR"
                    ? "rgba(6, 78, 59, 0.55)"
                    : "#0f172a",
              border: `1px solid ${
                aopdStatus === "BLOCKED"
                  ? "#ef4444"
                  : aopdStatus === "CLEAR"
                    ? "#22c55e"
                    : "#475569"
              }`,
              display: "flex",
              flexDirection: "column",
              gap: 2,
            }}
          >
            <span style={{ fontSize: 9.5, color: "#94a3b8", textTransform: "uppercase" }}>
              AOPD Beam
            </span>
            <div
              style={{
                display: "flex",
                alignItems: "center",
                justifyContent: "space-between",
                gap: 4,
              }}
            >
              <span
                style={{
                  fontSize: 11,
                  fontWeight: 700,
                  color:
                    aopdStatus === "BLOCKED"
                      ? "#fecaca"
                      : aopdStatus === "CLEAR"
                        ? "#86efac"
                        : "#94a3b8",
                }}
              >
                {aopdStatus}
              </span>
              {aopdInstalled && !showAopdLaserVolume && (
                <span style={{ fontSize: 9, color: "#64748b" }}>HID</span>
              )}
            </div>
          </div>

          {/* Crowning (mm) */}
          <div
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: "#0f172a",
              border: "1px solid #334155",
              display: "flex",
              flexDirection: "column",
              gap: 2,
            }}
          >
            <span style={{ fontSize: 9.5, color: "#94a3b8", textTransform: "uppercase" }}>
              Crowning
            </span>
            <span
              style={{
                fontSize: 11,
                fontWeight: 700,
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                color: "#38bdf8",
              }}
            >
              {formatNum(crowningMm, 3, " mm")}
            </span>
          </div>
        </div>

        {/* Y1/Y2 Skew Live Bar (0.30 mm amber / 1.00 mm red thresholds) */}
        <div
          style={{
            padding: "7px 8px",
            borderRadius: 6,
            background: "#0f172a",
            border: `1px solid ${
              skewLevel === "NORMAL" ? "#334155" : skewVisual.border
            }`,
            display: "flex",
            flexDirection: "column",
            gap: 5,
          }}
        >
          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              alignItems: "center",
              fontSize: 10.5,
            }}
          >
            <span style={{ color: "#cbd5e1", fontWeight: 600 }}>
              |Y1 − Y2| Skew
            </span>
            <div style={{ display: "flex", alignItems: "center", gap: 6 }}>
              <span
                style={{
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  fontWeight: 700,
                  color: skewVisual.bar,
                }}
              >
                {absSkewMm.toFixed(3)} mm
              </span>
              <span
                style={{
                  fontSize: 9.5,
                  fontWeight: 700,
                  padding: "1px 5px",
                  borderRadius: 4,
                  background: skewVisual.bg,
                  border: `1px solid ${skewVisual.border}`,
                  color: skewVisual.text,
                }}
              >
                {skewLevel}
              </span>
            </div>
          </div>

          {/* Thresholded Bar */}
          <div
            style={{
              position: "relative",
              height: 8,
              borderRadius: 4,
              background: "#1e293b",
              overflow: "hidden",
            }}
          >
            <div
              style={{
                width: `${barFillPct.toFixed(1)}%`,
                height: "100%",
                background: skewVisual.bar,
                transition: "width 90ms linear, background-color 120ms ease",
              }}
            />
            {/* Amber 0.30 mm Warning Threshold Marker */}
            <div
              title={`Advisory threshold: ${warningSkewMm.toFixed(2)} mm`}
              style={{
                position: "absolute",
                top: 0,
                bottom: 0,
                left: `${warnTickPct.toFixed(1)}%`,
                width: 2,
                background: "#fbbf24",
              }}
            />
            {/* Red 1.00 mm Critical Trip Threshold Marker */}
            <div
              title={`Critical trip threshold: ${tripSkewMm.toFixed(2)} mm`}
              style={{
                position: "absolute",
                top: 0,
                bottom: 0,
                left: `${tripTickPct.toFixed(1)}%`,
                width: 2,
                background: "#ef4444",
              }}
            />
          </div>

          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              fontSize: 9.5,
              fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
              color: "#64748b",
            }}
          >
            <span>0.00</span>
            <span style={{ color: "#fbbf24" }}>
              Warn {warningSkewMm.toFixed(2)}
            </span>
            <span style={{ color: "#f87171" }}>
              Trip {tripSkewMm.toFixed(2)}
            </span>
            <span>{barScaleMax.toFixed(2)} mm</span>
          </div>
        </div>

        {/* E22 Sheet Deform Readouts */}
        <div>
          <div
            style={{
              fontSize: 10,
              color: "#94a3b8",
              marginBottom: 4,
              textTransform: "uppercase",
              letterSpacing: "0.04em",
            }}
          >
            E22 Sheet Deform
          </div>
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "1fr 1fr",
              gap: 5,
            }}
          >
            {[
              { label: "Angle", value: formatAngles(deform?.hinge_angles_deg) },
              {
                label: "Penetration d",
                value: formatNum(deform?.penetration_depth_mm, 2, " mm"),
              },
              {
                label: "Bend Radius Ri",
                value: formatNum(deform?.bend_radius_mm, 2, " mm"),
              },
              {
                label: "Punch Tip Y",
                value: formatNum(deform?.punch_tip_y_mm, 2, " mm"),
              },
            ].map((kpi) => (
              <div
                key={kpi.label}
                style={{
                  padding: "5px 7px",
                  borderRadius: 5,
                  background: "#0f172a",
                  border: "1px solid #334155",
                  display: "flex",
                  flexDirection: "column",
                  gap: 1,
                }}
              >
                <span style={{ fontSize: 9.5, color: "#94a3b8" }}>
                  {kpi.label}
                </span>
                <span
                  style={{
                    fontSize: 11,
                    fontWeight: 700,
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                    color: "#e2e8f0",
                  }}
                >
                  {kpi.value}
                </span>
              </div>
            ))}
          </div>
        </div>

        {/* Active Fault Codes */}
        <div>
          <div
            style={{
              fontSize: 10,
              color: "#94a3b8",
              marginBottom: 4,
              textTransform: "uppercase",
              letterSpacing: "0.04em",
            }}
          >
            Active Fault Codes
          </div>
          {activeFaultCodes.length > 0 ? (
            <div style={{ display: "flex", flexWrap: "wrap", gap: 4 }}>
              {activeFaultCodes.map((code, idx) => (
                <span
                  key={`${code}-${idx}`}
                  style={{
                    padding: "2px 6px",
                    borderRadius: 4,
                    background: "rgba(127, 29, 29, 0.85)",
                    border: "1px solid #ef4444",
                    color: "#fecaca",
                    fontSize: 10,
                    fontWeight: 700,
                    fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  {code}
                </span>
              ))}
            </div>
          ) : (
            <div
              style={{
                padding: "5px 8px",
                borderRadius: 5,
                background: "#0f172a",
                border: "1px solid #334155",
                fontSize: 10.5,
                color: "#64748b",
              }}
            >
              No active faults
            </div>
          )}
        </div>
      </div>
    </section>
  );
};
