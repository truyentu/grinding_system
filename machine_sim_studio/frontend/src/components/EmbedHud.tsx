import React from "react";
import type {
  CameraPreset,
  CollisionLevel,
  CyclePhase,
  ShellVisibilityMode,
  SimStateFrame,
  WorldUp,
} from "../types/sim.ts";
import { SHELL_VISIBILITY_MODES } from "../types/sim.ts";
import {
  CAMERA_PRESET_METADATA,
  classifySkewLevel,
  COLLISION_LEVEL_STYLES,
  getHighestCollisionLevel,
} from "../utils/viewportHelpers.ts";
import type { SkewLevel } from "../utils/viewportHelpers.ts";

export interface EmbedHudProps {
  machineName: string;
  worldUp: WorldUp;
  wsStatus: "connecting" | "connected" | "disconnected" | "error";
  simState: SimStateFrame | null;
  cameraPreset: CameraPreset;
  activeShellMode: ShellVisibilityMode | null;
  showCollisionHighlights: boolean;
  showAopdLaserVolume: boolean;
  onSelectCamera: (preset: CameraPreset) => void;
  onSelectShellMode: (mode: ShellVisibilityMode) => void;
  onToggleHighlights: () => void;
  onToggleAopdVolume: () => void;
}

const WS_DOT_COLOR: Record<EmbedHudProps["wsStatus"], string> = {
  connected: "#10b981",
  connecting: "#f59e0b",
  disconnected: "#94a3b8",
  error: "#ef4444",
};

const VISIBILITY_SHORT_LABEL: Record<ShellVisibilityMode, string> = {
  SOLID: "SOLID",
  XRAY_GHOST: "X-RAY",
  HIDDEN: "HIDDEN",
};

const SKEW_BADGE_STYLE: Record<
  SkewLevel,
  { bg: string; border: string; text: string }
> = {
  NORMAL: {
    bg: "rgba(6, 78, 59, 0.72)",
    border: "#10b981",
    text: "#a7f3d0",
  },
  ADVISORY: {
    bg: "rgba(120, 53, 15, 0.85)",
    border: "#f59e0b",
    text: "#fef3c7",
  },
  CRITICAL: {
    bg: "rgba(127, 29, 29, 0.88)",
    border: "#ef4444",
    text: "#fecaca",
  },
};

function getCyclePhasePillStyle(phase: CyclePhase): {
  bg: string;
  border: string;
  text: string;
} {
  if (phase === "FaultStopped" || phase === "Faulted") {
    return {
      bg: "rgba(127, 29, 29, 0.85)",
      border: "#ef4444",
      text: "#fecaca",
    };
  }
  if (phase === "StopRequested" || phase === "Stopped" || phase === "Unknown") {
    return {
      bg: "rgba(120, 53, 15, 0.82)",
      border: "#f59e0b",
      text: "#fef3c7",
    };
  }
  if (phase === "Completed") {
    return {
      bg: "rgba(6, 78, 59, 0.78)",
      border: "#10b981",
      text: "#a7f3d0",
    };
  }
  if (
    phase === "Bending" ||
    phase === "MuteTransition" ||
    phase === "Dwell"
  ) {
    return {
      bg: "rgba(14, 116, 144, 0.78)",
      border: "#38bdf8",
      text: "#e0f2fe",
    };
  }
  return {
    bg: "#1e293b",
    border: "#475569",
    text: "#cbd5e1",
  };
}

export const EmbedHud: React.FC<EmbedHudProps> = ({
  machineName,
  worldUp,
  wsStatus,
  simState,
  cameraPreset,
  activeShellMode,
  showCollisionHighlights,
  showAopdLaserVolume,
  onSelectCamera,
  onSelectShellMode,
  onToggleHighlights,
  onToggleAopdVolume,
}) => {
  const highestLevel: CollisionLevel | null = getHighestCollisionLevel(
    Boolean(simState?.has_fatal_crash),
    simState?.events,
  );
  const levelStyle = highestLevel ? COLLISION_LEVEL_STYLES[highestLevel] : null;
  const eventCount = simState?.events.length ?? 0;

  const cyclePhase = simState?.cycle_phase;
  const phaseStyle = cyclePhase ? getCyclePhasePillStyle(cyclePhase) : null;

  const skewMm = simState?.pressbrake_state?.y1_y2_skew_mm;
  const hasSkew = typeof skewMm === "number" && Number.isFinite(skewMm);
  const skewLevel: SkewLevel | null = hasSkew ? classifySkewLevel(skewMm) : null;
  const skewStyle = skewLevel ? SKEW_BADGE_STYLE[skewLevel] : null;

  const stoLatched = Boolean(simState?.pressbrake_state?.safety_sto_latched);
  const aopdBlocked = Boolean(simState?.pressbrake_state?.aopd_blocked);

  return (
    <div
      style={{
        position: "fixed",
        inset: 0,
        pointerEvents: "none",
        zIndex: 20,
        display: "flex",
        flexDirection: "column",
        justifyContent: "space-between",
        padding: 12,
      }}
    >
      {/* Top Floating Strip */}
      <div
        style={{
          display: "flex",
          justifyContent: "space-between",
          alignItems: "flex-start",
          gap: 10,
          flexWrap: "wrap",
        }}
      >
        {/* Top-Left: Machine + 4-Tier Safety Pill */}
        <div
          style={{
            pointerEvents: "auto",
            display: "flex",
            alignItems: "center",
            gap: 8,
            padding: "6px 10px",
            borderRadius: 8,
            background: "rgba(15, 23, 42, 0.82)",
            backdropFilter: "blur(8px)",
            border: "1px solid rgba(51, 65, 85, 0.85)",
            fontSize: 12,
          }}
        >
          <span
            title={`WebSocket: ${wsStatus}`}
            style={{
              width: 8,
              height: 8,
              borderRadius: "50%",
              background: WS_DOT_COLOR[wsStatus],
              display: "inline-block",
              flexShrink: 0,
            }}
          />
          <strong style={{ color: "#f1f5f9", fontWeight: 600 }}>
            {machineName}
          </strong>
          <span
            style={{
              padding: "1px 6px",
              borderRadius: 4,
              background: "#1e293b",
              color: "#38bdf8",
              fontSize: 11,
              fontWeight: 600,
            }}
          >
            {worldUp}
          </span>
          <span
            className={highestLevel === "CRITICAL" ? "mss-pulse-critical" : undefined}
            style={{
              padding: "2px 8px",
              borderRadius: 4,
              fontSize: 11,
              fontWeight: 700,
              letterSpacing: "0.02em",
              background: levelStyle ? levelStyle.bgHex : "rgba(6, 78, 59, 0.85)",
              border: `1px solid ${levelStyle ? levelStyle.borderHex : "#10b981"}`,
              color: levelStyle ? levelStyle.textHex : "#a7f3d0",
            }}
          >
            {levelStyle
              ? `${levelStyle.label}${eventCount > 0 ? ` (${eventCount})` : ""}`
              : "SAFE"}
          </span>
          {cyclePhase && phaseStyle && (
            <span
              title={`Cycle Phase: ${cyclePhase}`}
              style={{
                padding: "2px 7px",
                borderRadius: 4,
                fontSize: 11,
                fontWeight: 600,
                background: phaseStyle.bg,
                border: `1px solid ${phaseStyle.border}`,
                color: phaseStyle.text,
              }}
            >
              {cyclePhase}
            </span>
          )}
          {hasSkew && skewStyle && skewLevel && (
            <span
              className={
                skewLevel === "CRITICAL" ? "mss-pulse-critical" : undefined
              }
              title={`|Y1 − Y2| Skew: ${skewMm.toFixed(3)} mm (${skewLevel})`}
              style={{
                padding: "2px 7px",
                borderRadius: 4,
                fontSize: 11,
                fontWeight: 700,
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                background: skewStyle.bg,
                border: `1px solid ${skewStyle.border}`,
                color: skewStyle.text,
              }}
            >
              Y1/Y2 {Math.abs(skewMm).toFixed(2)}mm
            </span>
          )}
          {stoLatched && (
            <span
              className="mss-pulse-critical"
              title="Safety STO Latched"
              style={{
                padding: "2px 7px",
                borderRadius: 4,
                fontSize: 11,
                fontWeight: 700,
                background: "rgba(127, 29, 29, 0.88)",
                border: "1px solid #ef4444",
                color: "#fecaca",
              }}
            >
              STO
            </span>
          )}
        </div>

        {/* Top-Right: Shell Visibility, AOPD Curtain & Highlight Toggles */}
        <div
          style={{
            pointerEvents: "auto",
            display: "flex",
            alignItems: "center",
            gap: 4,
            padding: 4,
            borderRadius: 8,
            background: "rgba(15, 23, 42, 0.82)",
            backdropFilter: "blur(8px)",
            border: "1px solid rgba(51, 65, 85, 0.85)",
          }}
        >
          {SHELL_VISIBILITY_MODES.map((mode) => {
            const selected = activeShellMode === mode;
            return (
              <button
                key={mode}
                type="button"
                onClick={() => onSelectShellMode(mode)}
                title={`Shell Visibility: ${mode}`}
                style={{
                  minHeight: 30,
                  padding: "4px 9px",
                  borderRadius: 6,
                  border: selected
                    ? "1px solid #38bdf8"
                    : "1px solid transparent",
                  background: selected ? "#0284c7" : "transparent",
                  color: selected ? "#ffffff" : "#cbd5e1",
                  fontSize: 11,
                  fontWeight: 600,
                  cursor: "pointer",
                }}
              >
                {VISIBILITY_SHORT_LABEL[mode]}
              </button>
            );
          })}
          <button
            type="button"
            onClick={onToggleAopdVolume}
            title={
              showAopdLaserVolume
                ? aopdBlocked
                  ? "AOPD Laser Curtain: BLOCKED (Render ON — click to hide overlay; guard checks stay active)"
                  : "AOPD Laser Curtain: ON (Render-only — guard checks stay active)"
                : "AOPD Laser Curtain: OFF (Render-only — guard checks stay active)"
            }
            style={{
              minHeight: 30,
              padding: "4px 8px",
              borderRadius: 6,
              border: showAopdLaserVolume
                ? aopdBlocked
                  ? "1px solid #ef4444"
                  : "1px solid #22c55e"
                : "1px solid #334155",
              background: showAopdLaserVolume
                ? aopdBlocked
                  ? "rgba(239, 68, 68, 0.24)"
                  : "rgba(34, 197, 94, 0.18)"
                : "transparent",
              color: showAopdLaserVolume
                ? aopdBlocked
                  ? "#fca5a5"
                  : "#86efac"
                : "#64748b",
              fontSize: 11,
              fontWeight: 600,
              cursor: "pointer",
            }}
          >
            AOPD
          </button>
          <button
            type="button"
            onClick={onToggleHighlights}
            title={`Collision Highlights: ${showCollisionHighlights ? "ON" : "OFF"}`}
            style={{
              minHeight: 30,
              padding: "4px 8px",
              borderRadius: 6,
              border: showCollisionHighlights
                ? "1px solid #f59e0b"
                : "1px solid #334155",
              background: showCollisionHighlights
                ? "rgba(245, 158, 11, 0.2)"
                : "transparent",
              color: showCollisionHighlights ? "#fcd34d" : "#64748b",
              fontSize: 11,
              fontWeight: 600,
              cursor: "pointer",
            }}
          >
            HL
          </button>
        </div>
      </div>

      {/* Bottom Floating Camera Preset Bar */}
      <div
        style={{
          display: "flex",
          justifyContent: "center",
          pointerEvents: "none",
        }}
      >
        <div
          style={{
            pointerEvents: "auto",
            display: "flex",
            alignItems: "center",
            gap: 4,
            padding: 4,
            borderRadius: 10,
            background: "rgba(15, 23, 42, 0.84)",
            backdropFilter: "blur(8px)",
            border: "1px solid rgba(51, 65, 85, 0.85)",
          }}
        >
          {CAMERA_PRESET_METADATA.map((item) => {
            const active = cameraPreset === item.preset;
            return (
              <button
                key={item.preset}
                type="button"
                onClick={() => onSelectCamera(item.preset)}
                title={`${item.label} (${item.preset}): ${item.description}`}
                style={{
                  minHeight: 32,
                  padding: "5px 11px",
                  borderRadius: 7,
                  border: active ? "1px solid #38bdf8" : "1px solid transparent",
                  background: active ? "#0284c7" : "transparent",
                  color: active ? "#ffffff" : "#cbd5e1",
                  fontSize: 12,
                  fontWeight: 600,
                  cursor: "pointer",
                }}
              >
                {item.shortLabel}
              </button>
            );
          })}
        </div>
      </div>
    </div>
  );
};
