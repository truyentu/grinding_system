import React from "react";
import type {
  ArcWeldingOverlayDTO,
  CableTwistLevel,
  LaserTubeOverlayDTO,
  M6MachineCategory,
  SimStateFrame,
  SprayPaintingOverlayDTO,
} from "../types/sim.ts";
import {
  classifyCableTwistLevel,
  classifyLaserStandoff,
  sprayThicknessToRgb,
} from "../utils/m6ProcessHelpers.ts";

export interface M6ProcessPanelProps {
  machineCategory: M6MachineCategory;
  simState: SimStateFrame | null;
  wsConnected: boolean;
  onResetStock: () => void;
}

const MONO_FONT = "ui-monospace, SFMono-Regular, Menlo, monospace";

function fmt(
  value: number | undefined | null,
  digits = 2,
  suffix = "",
): string {
  if (typeof value !== "number" || !Number.isFinite(value)) {
    return "—";
  }
  return `${value.toFixed(digits)}${suffix}`;
}

function rgbVecToCss(rgb: [number, number, number]): string {
  const r = Math.round(rgb[0] * 255);
  const g = Math.round(rgb[1] * 255);
  const b = Math.round(rgb[2] * 255);
  return `rgb(${r}, ${g}, ${b})`;
}

const TWIST_STYLE: Record<
  CableTwistLevel,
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

const ResetStockButton: React.FC<{
  wsConnected: boolean;
  onResetStock: () => void;
  title: string;
}> = ({ wsConnected, onResetStock, title }) => (
  <button
    type="button"
    disabled={!wsConnected}
    onClick={onResetStock}
    title={title}
    style={{
      width: "100%",
      padding: "7px 10px",
      borderRadius: 6,
      border: "1px solid #475569",
      background: "#0f172a",
      color: wsConnected ? "#e2e8f0" : "#64748b",
      fontSize: 11.5,
      fontWeight: 600,
      cursor: wsConnected ? "pointer" : "not-allowed",
    }}
  >
    Reset Stock
  </button>
);

// ---------------------------------------------------------------------------
// 1. Fiber Laser Tube Telemetry Card (`laser_tube`)
// ---------------------------------------------------------------------------

const LaserTubeView: React.FC<{
  data: LaserTubeOverlayDTO | null;
  wsConnected: boolean;
  onResetStock: () => void;
}> = ({ data, wsConnected, onResetStock }) => {
  const heightMm = data?.capacitive_height_mm;
  const enc5Counts = data?.enc5_counts;
  const freezeZ = Boolean(data?.freeze_z);
  const tipCrash =
    Boolean(data?.tip_crash) ||
    (typeof heightMm === "number" && Number.isFinite(heightMm) && heightMm < 0.25);
  const oppPerf = Boolean(data?.opposite_wall_perforation);
  const chuckErrDeg = data?.chuck_sync_error_deg ?? 0;
  const chuckFault = Math.abs(chuckErrDeg) > 0.3;
  const beamActive = Boolean(data?.beam_active);

  const badge = classifyLaserStandoff(
    typeof heightMm === "number" ? heightMm : 1.0,
    0.25,
    freezeZ,
    oppPerf,
    chuckErrDeg,
  );

  const cardBorder =
    badge.status === "CRITICAL"
      ? "#ef4444"
      : badge.status === "ADVISORY"
        ? "#f59e0b"
        : badge.status === "FREEZE_Z"
          ? "#38bdf8"
          : "#334155";

  return (
    <section style={{ display: "flex", flexDirection: "column", gap: 8 }}>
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
          Fiber Laser Tube Process
        </span>
        <span
          className={badge.status === "CRITICAL" ? "mss-pulse-critical" : undefined}
          style={{
            fontSize: 9.5,
            fontWeight: 700,
            padding: "2px 7px",
            borderRadius: 999,
            background:
              badge.status === "CRITICAL"
                ? "rgba(127, 29, 29, 0.85)"
                : badge.status === "ADVISORY"
                  ? "rgba(120, 53, 15, 0.8)"
                  : badge.status === "FREEZE_Z"
                    ? "rgba(2, 132, 199, 0.25)"
                    : "rgba(6, 78, 59, 0.72)",
            border: `1px solid ${badge.colorHex}`,
            color: "#f8fafc",
          }}
        >
          {badge.label}
        </span>
      </div>

      <div
        style={{
          padding: 10,
          background: "#1e293b",
          border: `1px solid ${cardBorder}`,
          borderRadius: 8,
          display: "flex",
          flexDirection: "column",
          gap: 8,
        }}
      >
        {/* ENC5 Capacitive Height Readout (0.001 mm / 1 um resolution) */}
        <div
          style={{
            padding: "7px 9px",
            borderRadius: 6,
            background: "#0f172a",
            border: `1px solid ${tipCrash ? "#ef4444" : freezeZ ? "#38bdf8" : "#334155"}`,
            display: "flex",
            justifyContent: "space-between",
            alignItems: "center",
            gap: 8,
          }}
        >
          <div style={{ display: "flex", flexDirection: "column", gap: 2 }}>
            <span
              style={{
                fontSize: 9.5,
                color: "#94a3b8",
                textTransform: "uppercase",
              }}
            >
              ENC5 Capacitive Height
            </span>
            <span
              style={{
                fontSize: 15,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: tipCrash ? "#f87171" : "#38bdf8",
              }}
            >
              {fmt(heightMm, 3, " mm")}
            </span>
            <span
              style={{
                fontSize: 10,
                fontFamily: MONO_FONT,
                color: "#64748b",
              }}
            >
              {typeof enc5Counts === "number" && Number.isFinite(enc5Counts)
                ? `${Math.round(enc5Counts)} µm cts`
                : "— µm cts"}
            </span>
          </div>

          {/* bFreezeZ Badge */}
          <div style={{ display: "flex", flexDirection: "column", alignItems: "flex-end", gap: 4 }}>
            <span
              style={{
                fontSize: 10,
                fontWeight: 700,
                padding: "2px 7px",
                borderRadius: 5,
                background: freezeZ ? "rgba(2, 132, 199, 0.3)" : "#1e293b",
                border: `1px solid ${freezeZ ? "#38bdf8" : "#475569"}`,
                color: freezeZ ? "#7dd3fc" : "#94a3b8",
              }}
            >
              bFreezeZ: {freezeZ ? "ON" : "OFF"}
            </span>
            <span
              style={{
                fontSize: 9.5,
                fontWeight: 700,
                padding: "1px 6px",
                borderRadius: 4,
                background: beamActive ? "rgba(239, 68, 68, 0.25)" : "#1e293b",
                border: `1px solid ${beamActive ? "#fb923c" : "#334155"}`,
                color: beamActive ? "#fdba74" : "#64748b",
              }}
            >
              {beamActive ? "BEAM ACTIVE" : "BEAM OFF"}
            </span>
          </div>
        </div>

        {/* Power % and |A1 - A2| Chuck Sync Error */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1fr",
            gap: 6,
          }}
        >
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
              Laser Power
            </span>
            <span
              style={{
                fontSize: 12.5,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: beamActive ? "#fb923c" : "#cbd5e1",
              }}
            >
              {fmt(data?.power_pct, 1, " %")}
            </span>
          </div>

          <div
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: chuckFault ? "rgba(127, 29, 29, 0.72)" : "#0f172a",
              border: `1px solid ${chuckFault ? "#ef4444" : "#334155"}`,
              display: "flex",
              flexDirection: "column",
              gap: 2,
            }}
          >
            <span style={{ fontSize: 9.5, color: "#94a3b8", textTransform: "uppercase" }}>
              |A1 − A2| Sync
            </span>
            <span
              style={{
                fontSize: 12.5,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: chuckFault ? "#fecaca" : "#4ade80",
              }}
            >
              {fmt(Math.abs(chuckErrDeg), 3, "°")}
            </span>
          </div>
        </div>

        {/* Safety Alert Pills: Tip Crash & Opposite-Wall Perforation */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1fr",
            gap: 6,
          }}
        >
          <div
            className={tipCrash ? "mss-pulse-critical" : undefined}
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: tipCrash
                ? "rgba(127, 29, 29, 0.85)"
                : "rgba(6, 78, 59, 0.5)",
              border: `1px solid ${tipCrash ? "#ef4444" : "#10b981"}`,
              display: "flex",
              flexDirection: "column",
              gap: 2,
            }}
          >
            <span style={{ fontSize: 9.5, color: "#94a3b8", textTransform: "uppercase" }}>
              Tip Crash (&lt;0.25mm)
            </span>
            <span
              style={{
                fontSize: 11,
                fontWeight: 700,
                color: tipCrash ? "#fecaca" : "#a7f3d0",
              }}
            >
              {tipCrash ? "TRIPPED" : "CLEAR"}
            </span>
          </div>

          <div
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: oppPerf
                ? "rgba(136, 19, 55, 0.8)"
                : "rgba(6, 78, 59, 0.5)",
              border: `1px solid ${oppPerf ? "#f43f5e" : "#10b981"}`,
              display: "flex",
              flexDirection: "column",
              gap: 2,
            }}
          >
            <span style={{ fontSize: 9.5, color: "#94a3b8", textTransform: "uppercase" }}>
              Opposite Wall
            </span>
            <span
              style={{
                fontSize: 11,
                fontWeight: 700,
                color: oppPerf ? "#fda4af" : "#a7f3d0",
              }}
            >
              {oppPerf ? "PERFORATION!" : "SAFE"}
            </span>
          </div>
        </div>

        <ResetStockButton
          wsConnected={wsConnected}
          onResetStock={onResetStock}
          title="Restore uncut hollow tube blank & clear kerf trace"
        />
      </div>
    </section>
  );
};

// ---------------------------------------------------------------------------
// 2. 5-DOF 3P2R Arc Welding Telemetry Card (`welder_3p2r`)
// ---------------------------------------------------------------------------

const ArcWeldingView: React.FC<{
  data: ArcWeldingOverlayDTO | null;
  wsConnected: boolean;
  onResetStock: () => void;
}> = ({ data, wsConnected, onResetStock }) => {
  const arcActive = Boolean(data?.arc_active);
  const wristRDeg = data?.wrist_r_deg ?? 0;
  const absR = Math.abs(wristRDeg);
  const twistLevel =
    data?.cable_twist_level ?? classifyCableTwistLevel(wristRDeg);
  const twistStyle = TWIST_STYLE[twistLevel];
  const tiltDeg = data?.torch_tilt_deg;
  const tiltHigh = typeof tiltDeg === "number" && Number.isFinite(tiltDeg) && tiltDeg > 45;

  const gaugeMaxDeg = 300;
  const fillPct = Math.min(100, (absR / gaugeMaxDeg) * 100);
  const warnTickPct = (240 / gaugeMaxDeg) * 100;
  const limitTickPct = (270 / gaugeMaxDeg) * 100;

  return (
    <section style={{ display: "flex", flexDirection: "column", gap: 8 }}>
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
          5-DOF 3P2R Arc Welding
        </span>
        <span
          style={{
            fontSize: 10,
            fontWeight: 700,
            padding: "2px 7px",
            borderRadius: 999,
            background: arcActive ? "rgba(234, 88, 12, 0.28)" : "#1e293b",
            border: `1px solid ${arcActive ? "#fb923c" : "#334155"}`,
            color: arcActive ? "#fed7aa" : "#94a3b8",
          }}
        >
          DO_ArcStart: {arcActive ? "ON" : "OFF"}
        </span>
      </div>

      <div
        style={{
          padding: 10,
          background: "#1e293b",
          border: `1px solid ${
            twistLevel === "CRITICAL"
              ? "#ef4444"
              : twistLevel === "ADVISORY"
                ? "#f59e0b"
                : "#334155"
          }`,
          borderRadius: 8,
          display: "flex",
          flexDirection: "column",
          gap: 8,
        }}
      >
        {/* Weld Process KPI Grid */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1fr",
            gap: 6,
          }}
        >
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
              Bead W / H
            </span>
            <span
              style={{
                fontSize: 11.5,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: "#fcd34d",
              }}
            >
              {data
                ? `${fmt(data.bead_width_mm, 1)} / ${fmt(data.bead_height_mm, 1)} mm`
                : "—"}
            </span>
          </div>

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
              Weave Amp
            </span>
            <span
              style={{
                fontSize: 11.5,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: "#38bdf8",
              }}
            >
              {fmt(data?.weave_amp_mm, 2, " mm")}
            </span>
          </div>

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
              Travel v_tcp
            </span>
            <span
              style={{
                fontSize: 11.5,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: "#e2e8f0",
              }}
            >
              {fmt(data?.v_tcp_mm_s, 1, " mm/s")}
            </span>
          </div>

          <div
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: tiltHigh ? "rgba(120, 53, 15, 0.55)" : "#0f172a",
              border: `1px solid ${tiltHigh ? "#f59e0b" : "#334155"}`,
              display: "flex",
              flexDirection: "column",
              gap: 2,
            }}
          >
            <span style={{ fontSize: 9.5, color: "#94a3b8", textTransform: "uppercase" }}>
              Torch Tilt
            </span>
            <span
              style={{
                fontSize: 11.5,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: tiltHigh ? "#fde68a" : "#38bdf8",
              }}
            >
              {fmt(tiltDeg, 1, "°")}
            </span>
          </div>
        </div>

        {/* Wrist R (±270°) Cable-Twist Gauge */}
        <div
          className={twistLevel === "CRITICAL" ? "mss-pulse-critical" : undefined}
          style={{
            padding: "7px 8px",
            borderRadius: 6,
            background: "#0f172a",
            border: `1px solid ${
              twistLevel === "NORMAL" ? "#334155" : twistStyle.border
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
              Wrist R Cable Twist
            </span>
            <div style={{ display: "flex", alignItems: "center", gap: 6 }}>
              <span
                style={{
                  fontFamily: MONO_FONT,
                  fontWeight: 700,
                  color: twistStyle.bar,
                }}
              >
                {data
                  ? `${wristRDeg >= 0 ? "+" : ""}${fmt(wristRDeg, 1, "°")}`
                  : "—"}
              </span>
              <span
                style={{
                  fontSize: 9.5,
                  fontWeight: 700,
                  padding: "1px 5px",
                  borderRadius: 4,
                  background: twistStyle.bg,
                  border: `1px solid ${twistStyle.border}`,
                  color: twistStyle.text,
                }}
              >
                {twistLevel}
              </span>
            </div>
          </div>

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
                width: `${fillPct.toFixed(1)}%`,
                height: "100%",
                background: twistStyle.bar,
                transition: "width 90ms linear, background-color 120ms ease",
              }}
            />
            <div
              title="Cable-Twist Advisory: ±240°"
              style={{
                position: "absolute",
                top: 0,
                bottom: 0,
                left: `${warnTickPct.toFixed(1)}%`,
                width: 2,
                background: "#fbbf24",
              }}
            />
            <div
              title="Cable-Twist Limit: ±270°"
              style={{
                position: "absolute",
                top: 0,
                bottom: 0,
                left: `${limitTickPct.toFixed(1)}%`,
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
              fontFamily: MONO_FONT,
              color: "#64748b",
            }}
          >
            <span>0°</span>
            <span style={{ color: "#fbbf24" }}>Adv ±240°</span>
            <span style={{ color: "#f87171" }}>Trip ±270°</span>
            <span>300°</span>
          </div>
        </div>

        <ResetStockButton
          wsConnected={wsConnected}
          onResetStock={onResetStock}
          title="Clear deposited weld bead & restore bare weldment stock"
        />
      </div>
    </section>
  );
};

// ---------------------------------------------------------------------------
// 3. 5-DOF 3P2R Spray Painting Telemetry Card (`painter_3p2r`)
// ---------------------------------------------------------------------------

const SprayPaintingView: React.FC<{
  data: SprayPaintingOverlayDTO | null;
  wsConnected: boolean;
  onResetStock: () => void;
}> = ({ data, wsConnected, onResetStock }) => {
  const sprayActive = Boolean(data?.spray_active);
  const atomizingAir = Boolean(data?.atomizing_air);
  const boothFanOk = data ? Boolean(data.booth_fan_ok) : true;
  const antiSpitWarn = sprayActive && !atomizingAir;

  const minTarget = data?.min_target_um ?? 40;
  const nominalTarget = data?.nominal_target_um ?? 70;
  const runSagLimit = data?.run_sag_um ?? 120;
  const runSagCount = data?.run_sag_count ?? 0;

  const legendGradient = `linear-gradient(90deg, ${rgbVecToCss(
    sprayThicknessToRgb(0, minTarget, nominalTarget, runSagLimit),
  )} 0%, ${rgbVecToCss(
    sprayThicknessToRgb(minTarget * 0.5, minTarget, nominalTarget, runSagLimit),
  )} 20%, ${rgbVecToCss(
    sprayThicknessToRgb(minTarget, minTarget, nominalTarget, runSagLimit),
  )} 36%, ${rgbVecToCss(
    sprayThicknessToRgb(nominalTarget, minTarget, nominalTarget, runSagLimit),
  )} 56%, ${rgbVecToCss(
    sprayThicknessToRgb(runSagLimit, minTarget, nominalTarget, runSagLimit),
  )} 80%, ${rgbVecToCss(
    sprayThicknessToRgb(runSagLimit + 45, minTarget, nominalTarget, runSagLimit),
  )} 100%)`;

  return (
    <section style={{ display: "flex", flexDirection: "column", gap: 8 }}>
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
          5-DOF 3P2R Spray Painting
        </span>
        <span
          style={{
            fontSize: 10,
            fontWeight: 700,
            fontFamily: MONO_FONT,
            padding: "2px 7px",
            borderRadius: 999,
            background: "rgba(6, 182, 212, 0.18)",
            border: "1px solid #06b6d4",
            color: "#67e8f9",
          }}
        >
          Cov: {fmt(data?.coverage_pct, 1, "%")}
        </span>
      </div>

      <div
        style={{
          padding: 10,
          background: "#1e293b",
          border: `1px solid ${
            !boothFanOk
              ? "#ef4444"
              : antiSpitWarn || runSagCount > 0
                ? "#f59e0b"
                : "#334155"
          }`,
          borderRadius: 8,
          display: "flex",
          flexDirection: "column",
          gap: 8,
        }}
      >
        {/* Interlock & Gun IO Pills */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "repeat(3, 1fr)",
            gap: 5,
          }}
        >
          <div
            style={{
              padding: "5px 6px",
              borderRadius: 5,
              background: sprayActive ? "rgba(2, 132, 199, 0.25)" : "#0f172a",
              border: `1px solid ${sprayActive ? "#38bdf8" : "#334155"}`,
              display: "flex",
              flexDirection: "column",
              gap: 1,
            }}
          >
            <span style={{ fontSize: 8.5, color: "#94a3b8" }}>DO_Fluid_Needle</span>
            <span
              style={{
                fontSize: 10.5,
                fontWeight: 700,
                color: sprayActive ? "#7dd3fc" : "#64748b",
              }}
            >
              {sprayActive ? "ON" : "OFF"}
            </span>
          </div>

          <div
            style={{
              padding: "5px 6px",
              borderRadius: 5,
              background: antiSpitWarn
                ? "rgba(120, 53, 15, 0.8)"
                : atomizingAir
                  ? "rgba(6, 78, 59, 0.55)"
                  : "#0f172a",
              border: `1px solid ${
                antiSpitWarn ? "#f59e0b" : atomizingAir ? "#10b981" : "#334155"
              }`,
              display: "flex",
              flexDirection: "column",
              gap: 1,
            }}
          >
            <span
              title="DO_Atomizing_Air"
              style={{
                fontSize: 8,
                color: "#94a3b8",
                whiteSpace: "nowrap",
                overflow: "hidden",
                textOverflow: "ellipsis",
              }}
            >
              DO_Atomizing_Air
            </span>
            <span
              style={{
                fontSize: 10.5,
                fontWeight: 700,
                color: antiSpitWarn
                  ? "#fde68a"
                  : atomizingAir
                    ? "#a7f3d0"
                    : "#64748b",
              }}
            >
              {atomizingAir ? "ON" : antiSpitWarn ? "NO AIR!" : "OFF"}
            </span>
          </div>

          <div
            className={!boothFanOk ? "mss-pulse-critical" : undefined}
            style={{
              padding: "5px 6px",
              borderRadius: 5,
              background: boothFanOk
                ? "rgba(6, 78, 59, 0.55)"
                : "rgba(127, 29, 29, 0.85)",
              border: `1px solid ${boothFanOk ? "#10b981" : "#ef4444"}`,
              display: "flex",
              flexDirection: "column",
              gap: 1,
            }}
          >
            <span
              title="DI_BoothFan_OK"
              style={{
                fontSize: 8,
                color: "#94a3b8",
                whiteSpace: "nowrap",
                overflow: "hidden",
                textOverflow: "ellipsis",
              }}
            >
              DI_BoothFan_OK
            </span>
            <span
              style={{
                fontSize: 10.5,
                fontWeight: 700,
                color: boothFanOk ? "#a7f3d0" : "#fecaca",
              }}
            >
              {boothFanOk ? "OK" : "TRIP"}
            </span>
          </div>
        </div>

        {/* Standoff & Min / Mean / Max Thickness (um) */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "1fr 1.6fr",
            gap: 6,
          }}
        >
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
              Standoff
            </span>
            <span
              style={{
                fontSize: 11.5,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: "#38bdf8",
              }}
            >
              {fmt(data?.standoff_mm, 1, " mm")}
            </span>
          </div>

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
              Min / Mean / Max (µm)
            </span>
            <span
              style={{
                fontSize: 11,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: "#e2e8f0",
              }}
            >
              {data
                ? `${fmt(data.min_um, 1)} / ${fmt(data.mean_um, 1)} / ${fmt(data.max_um, 1)}`
                : "—"}
            </span>
          </div>
        </div>

        {/* Vertex Quality Counts: Under-Spray / Nominal / Run-Sag */}
        <div
          style={{
            display: "grid",
            gridTemplateColumns: "repeat(3, 1fr)",
            gap: 5,
          }}
        >
          <div
            style={{
              padding: "5px 7px",
              borderRadius: 5,
              background: "#0f172a",
              borderLeft: "3px solid #0ea5e9",
              display: "flex",
              flexDirection: "column",
              gap: 1,
            }}
          >
            <span style={{ fontSize: 9, color: "#94a3b8" }}>Under-Spray</span>
            <span
              style={{
                fontSize: 12,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: "#38bdf8",
              }}
            >
              {data ? data.under_spray_count : "—"}
            </span>
          </div>

          <div
            style={{
              padding: "5px 7px",
              borderRadius: 5,
              background: "#0f172a",
              borderLeft: "3px solid #10b981",
              display: "flex",
              flexDirection: "column",
              gap: 1,
            }}
          >
            <span style={{ fontSize: 9, color: "#94a3b8" }}>Nominal</span>
            <span
              style={{
                fontSize: 12,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: "#4ade80",
              }}
            >
              {data ? data.nominal_count : "—"}
            </span>
          </div>

          <div
            style={{
              padding: "5px 7px",
              borderRadius: 5,
              background: runSagCount > 0 ? "rgba(127, 29, 29, 0.65)" : "#0f172a",
              borderLeft: "3px solid #ef4444",
              display: "flex",
              flexDirection: "column",
              gap: 1,
            }}
          >
            <span style={{ fontSize: 9, color: "#94a3b8" }}>Run-Sag</span>
            <span
              style={{
                fontSize: 12,
                fontWeight: 700,
                fontFamily: MONO_FONT,
                color: runSagCount > 0 ? "#fca5a5" : "#e2e8f0",
              }}
            >
              {data ? data.run_sag_count : "—"}
            </span>
          </div>
        </div>

        {/* Horizontal Thickness Color Legend (0 -> 40 -> 70 -> 120+ um) */}
        <div
          style={{
            padding: "6px 8px",
            borderRadius: 6,
            background: "#0f172a",
            border: "1px solid #334155",
            display: "flex",
            flexDirection: "column",
            gap: 4,
          }}
        >
          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              fontSize: 9.5,
              color: "#94a3b8",
            }}
          >
            <span>Film Thickness Legend (Δh_v)</span>
            <span style={{ fontFamily: MONO_FONT }}>µm</span>
          </div>
          <div
            style={{
              height: 10,
              borderRadius: 4,
              background: legendGradient,
              border: "1px solid #475569",
            }}
          />
          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              fontSize: 9.5,
              fontFamily: MONO_FONT,
              color: "#cbd5e1",
            }}
          >
            <span>0</span>
            <span style={{ color: "#38bdf8" }}>{Math.round(minTarget)}</span>
            <span style={{ color: "#4ade80" }}>{Math.round(nominalTarget)}</span>
            <span style={{ color: "#f87171" }}>{Math.round(runSagLimit)}+</span>
          </div>
        </div>

        <ResetStockButton
          wsConnected={wsConnected}
          onResetStock={onResetStock}
          title="Clear paint film thickness heatmap & reset panel stock"
        />
      </div>
    </section>
  );
};

// ---------------------------------------------------------------------------
// Conditional M6 Process Panel Router
// ---------------------------------------------------------------------------

export const M6ProcessPanel: React.FC<M6ProcessPanelProps> = ({
  machineCategory,
  simState,
  wsConnected,
  onResetStock,
}) => {
  const overlay = simState?.process_overlay;

  switch (machineCategory) {
    case "laser_tube":
      return (
        <LaserTubeView
          data={overlay?.laser_tube ?? null}
          wsConnected={wsConnected}
          onResetStock={onResetStock}
        />
      );
    case "welder_3p2r":
      return (
        <ArcWeldingView
          data={overlay?.welder_3p2r ?? overlay?.arc_welding ?? null}
          wsConnected={wsConnected}
          onResetStock={onResetStock}
        />
      );
    case "painter_3p2r":
      return (
        <SprayPaintingView
          data={overlay?.painter_3p2r ?? overlay?.spray_painting ?? null}
          wsConnected={wsConnected}
          onResetStock={onResetStock}
        />
      );
  }
};
