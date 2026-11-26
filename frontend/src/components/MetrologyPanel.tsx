import React, { useState } from "react";
import type {
  DecodedWorkpieceMesh,
  MetrologyQueryDTO,
  MetrologyReportDTO,
} from "../types/sim.ts";
import { CrossSectionView } from "./CrossSectionView.tsx";

export interface MetrologyPanelProps {
  wsConnected: boolean;
  removedVolumeMm3?: number;
  stockMeshVersion?: number;
  dynamicWorkpieceMesh: DecodedWorkpieceMesh | null;
  metrologyReport: MetrologyReportDTO | null;
  inspecting: boolean;
  onInspectMetrology: (query: MetrologyQueryDTO) => void;
  onResetStock: () => void;
}

function formatMetric(
  value: number | null | undefined,
  unit: string,
  digits = 2,
): string {
  if (typeof value !== "number" || !Number.isFinite(value)) {
    return "—";
  }
  return `${value.toFixed(digits)}${unit}`;
}

export const MetrologyPanel: React.FC<MetrologyPanelProps> = ({
  wsConnected,
  removedVolumeMm3,
  stockMeshVersion,
  dynamicWorkpieceMesh,
  metrologyReport,
  inspecting,
  onInspectMetrology,
  onResetStock,
}) => {
  const [radiusInput, setRadiusInput] = useState("4.5");
  const [fluteAngleInput, setFluteAngleInput] = useState("0.0");

  const effectiveRemovedVol =
    typeof removedVolumeMm3 === "number" && Number.isFinite(removedVolumeMm3)
      ? removedVolumeMm3
      : typeof metrologyReport?.removed_volume_mm3 === "number" &&
          Number.isFinite(metrologyReport.removed_volume_mm3)
        ? metrologyReport.removed_volume_mm3
        : 0.0;

  const meshVersion =
    typeof stockMeshVersion === "number" && Number.isFinite(stockMeshVersion)
      ? stockMeshVersion
      : 0;

  const liveTriCount = dynamicWorkpieceMesh
    ? Math.floor(dynamicWorkpieceMesh.indexCount / 3)
    : null;

  const handleSubmitInspect = (e: React.FormEvent) => {
    e.preventDefault();
    if (!wsConnected) return;
    const parsedRadius = parseFloat(radiusInput);
    const parsedAngle = parseFloat(fluteAngleInput);

    const radiusMm =
      Number.isFinite(parsedRadius) && parsedRadius > 0 ? parsedRadius : 4.5;
    const fluteAngleDeg = Number.isFinite(parsedAngle) ? parsedAngle : 0.0;

    onInspectMetrology({
      radius_mm: radiusMm,
      flute_angle_deg: fluteAngleDeg,
      min_land_width_mm: 0.3,
      plane_origin: null,
      plane_normal: null,
    });
  };

  const undercutDetected = metrologyReport?.undercut_detected ?? false;
  const undercutReasons = metrologyReport?.undercut_reasons ?? [];

  return (
    <section style={{ display: "flex", flexDirection: "column", gap: 8 }}>
      {/* Header + Mesh Version Badge */}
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
          Edge Metrology &amp; Stock
        </span>
        <span
          title={
            liveTriCount !== null
              ? `Live binary 0x01 mesh stream: ${liveTriCount} triangles`
              : "Static unground workpiece blank"
          }
          style={{
            fontSize: 10,
            fontWeight: 700,
            fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
            padding: "2px 6px",
            borderRadius: 4,
            background:
              liveTriCount !== null
                ? "rgba(6, 182, 212, 0.16)"
                : "#1e293b",
            border: `1px solid ${liveTriCount !== null ? "#06b6d4" : "#334155"}`,
            color: liveTriCount !== null ? "#67e8f9" : "#94a3b8",
          }}
        >
          {liveTriCount !== null
            ? `MESH v${meshVersion} · ${liveTriCount}△`
            : `MESH v${meshVersion}`}
        </span>
      </div>

      {/* Main Inspector Card */}
      <div
        style={{
          padding: 10,
          background: "#1e293b",
          border: `1px solid ${undercutDetected ? "#ef4444" : "#334155"}`,
          borderRadius: 8,
          display: "flex",
          flexDirection: "column",
          gap: 9,
        }}
      >
        {/* Live Removed Stock Volume Bar */}
        <div
          style={{
            display: "flex",
            justifyContent: "space-between",
            alignItems: "center",
            padding: "6px 8px",
            background: "#0f172a",
            borderRadius: 6,
            border: "1px solid #334155",
            fontSize: 11,
          }}
        >
          <span style={{ color: "#94a3b8", fontWeight: 600 }}>
            Removed Stock
          </span>
          <strong
            style={{
              fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
              color: effectiveRemovedVol > 0 ? "#38bdf8" : "#cbd5e1",
              fontSize: 12,
            }}
          >
            {effectiveRemovedVol.toFixed(2)} mm³
          </strong>
        </div>

        {/* Slice Query Controls */}
        <form
          onSubmit={handleSubmitInspect}
          style={{ display: "flex", flexDirection: "column", gap: 7 }}
        >
          <div
            style={{
              display: "grid",
              gridTemplateColumns: "1fr 1fr",
              gap: 8,
            }}
          >
            <label
              style={{
                display: "flex",
                flexDirection: "column",
                gap: 3,
                fontSize: 10.5,
                color: "#94a3b8",
              }}
            >
              <span>Radius (mm)</span>
              <input
                type="number"
                step={0.25}
                min={0.1}
                max={100}
                value={radiusInput}
                onChange={(e) => setRadiusInput(e.target.value)}
                style={{
                  width: "100%",
                  padding: "5px 7px",
                  borderRadius: 5,
                  border: "1px solid #334155",
                  background: "#0f172a",
                  color: "#f1f5f9",
                  fontSize: 12,
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              />
            </label>

            <label
              style={{
                display: "flex",
                flexDirection: "column",
                gap: 3,
                fontSize: 10.5,
                color: "#94a3b8",
              }}
            >
              <span>Flute Angle (°)</span>
              <input
                type="number"
                step={15}
                min={-360}
                max={360}
                value={fluteAngleInput}
                onChange={(e) => setFluteAngleInput(e.target.value)}
                style={{
                  width: "100%",
                  padding: "5px 7px",
                  borderRadius: 5,
                  border: "1px solid #334155",
                  background: "#0f172a",
                  color: "#f1f5f9",
                  fontSize: 12,
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              />
            </label>
          </div>

          <div style={{ display: "flex", gap: 6 }}>
            <button
              type="submit"
              disabled={!wsConnected}
              style={{
                flex: 1,
                padding: "7px 10px",
                borderRadius: 6,
                border: "none",
                background: wsConnected ? "#0284c7" : "#334155",
                color: wsConnected ? "#ffffff" : "#64748b",
                fontSize: 11.5,
                fontWeight: 600,
                cursor: wsConnected ? "pointer" : "not-allowed",
              }}
            >
              {inspecting ? "Inspecting..." : "Inspect Slice"}
            </button>
            <button
              type="button"
              disabled={!wsConnected}
              onClick={onResetStock}
              title="Re-initialize unground workpiece blank"
              style={{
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
          </div>
        </form>

        {/* KPI Readout Grid */}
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
              borderLeft: "3px solid #06b6d4",
            }}
          >
            <div style={{ fontSize: 10, color: "#94a3b8" }}>
              Primary Clearance
            </div>
            <div
              style={{
                fontSize: 13,
                fontWeight: 700,
                color: "#22d3ee",
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                marginTop: 2,
              }}
            >
              {formatMetric(metrologyReport?.primary_clearance_deg, "°")}
            </div>
          </div>

          <div
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: "#0f172a",
              borderLeft: "3px solid #10b981",
            }}
          >
            <div style={{ fontSize: 10, color: "#94a3b8" }}>
              Secondary Clearance
            </div>
            <div
              style={{
                fontSize: 13,
                fontWeight: 700,
                color: "#34d399",
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                marginTop: 2,
              }}
            >
              {formatMetric(metrologyReport?.secondary_clearance_deg, "°")}
            </div>
          </div>

          <div
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: "#0f172a",
              borderLeft: "3px solid #38bdf8",
            }}
          >
            <div style={{ fontSize: 10, color: "#94a3b8" }}>Land Width</div>
            <div
              style={{
                fontSize: 13,
                fontWeight: 700,
                color: "#7dd3fc",
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                marginTop: 2,
              }}
            >
              {formatMetric(metrologyReport?.land_width_mm, " mm")}
            </div>
          </div>

          <div
            style={{
              padding: "6px 8px",
              borderRadius: 6,
              background: !metrologyReport
                ? "#0f172a"
                : undercutDetected
                  ? "rgba(127, 29, 29, 0.72)"
                  : "rgba(6, 78, 59, 0.65)",
              borderLeft: `3px solid ${
                !metrologyReport
                  ? "#475569"
                  : undercutDetected
                    ? "#ef4444"
                    : "#10b981"
              }`,
            }}
          >
            <div style={{ fontSize: 10, color: "#94a3b8" }}>Undercut</div>
            <div
              style={{
                fontSize: 13,
                fontWeight: 700,
                color: !metrologyReport
                  ? "#64748b"
                  : undercutDetected
                    ? "#fecaca"
                    : "#6ee7b7",
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                marginTop: 2,
              }}
            >
              {!metrologyReport ? "—" : undercutDetected ? "FAIL" : "PASS"}
            </div>
          </div>
        </div>

        {/* Undercut Violation Reasons */}
        {undercutDetected && (
          <div
            style={{
              padding: "7px 9px",
              borderRadius: 6,
              background: "rgba(127, 29, 29, 0.55)",
              border: "1px solid #ef4444",
              fontSize: 11,
              color: "#fecaca",
              display: "flex",
              flexDirection: "column",
              gap: 3,
            }}
          >
            <strong style={{ fontSize: 11, color: "#fca5a5" }}>
              Undercut / Relief Defect Detected
            </strong>
            {undercutReasons.length > 0 ? (
              <ul
                style={{
                  margin: 0,
                  paddingLeft: 16,
                  display: "flex",
                  flexDirection: "column",
                  gap: 2,
                }}
              >
                {undercutReasons.map((reason, idx) => (
                  <li key={`${reason}-${idx}`}>{reason}</li>
                ))}
              </ul>
            ) : (
              <span>
                Geometric undercut or insufficient primary land detected on slice plane.
              </span>
            )}
          </div>
        )}

        {/* Remaining Volume Footnote (when report loaded) */}
        {metrologyReport && (
          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              fontSize: 10,
              color: "#94a3b8",
              fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
            }}
          >
            <span>
              Remaining: {metrologyReport.remaining_volume_mm3.toFixed(1)} mm³
            </span>
            <span>Facets: {metrologyReport.facets.length}</span>
          </div>
        )}

        {/* 2D Engineering Cross-Section SVG */}
        <CrossSectionView report={metrologyReport} />
      </div>
    </section>
  );
};
