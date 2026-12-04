import React, { useEffect, useMemo, useState } from "react";
import type {
  DecodedWorkpieceMesh,
  GrinderCertificationReportDTO,
  MachineCategory,
  MetrologyQueryDTO,
  MetrologyReportDTO,
  MetrologySliceMode,
} from "../types/sim.ts";
import {
  buildCamSynthesisArtifactUrl,
  buildCertificationArtifactUrl,
  buildSmc600PackageArtifactUrl,
  buildSmc600PvtArtifactUrl,
  formatMrAe20DualWheelMetrics,
  formatMrAe20ProbingSummary,
  formatSignedDelta,
  formatSmc600PackageBadge,
  formatSmc600PvtBadge,
  isMrAe20DualWheelMachine,
  isSmc600PackageReadyForExport,
  isSmc600PvtReadyForExport,
  resolveSliceModeKpiDeltas,
} from "../utils/certificationHelpers.ts";
import { CrossSectionView } from "./CrossSectionView.tsx";

export interface MetrologyPanelProps {
  machineId?: string;
  machineCategory?: MachineCategory;
  wsConnected: boolean;
  removedVolumeMm3?: number;
  stockMeshVersion?: number;
  dynamicWorkpieceMesh: DecodedWorkpieceMesh | null;
  metrologyReport: MetrologyReportDTO | null;
  inspecting: boolean;
  onInspectMetrology: (query: MetrologyQueryDTO) => void;
  onResetStock: () => void;
  certificationReport?: GrinderCertificationReportDTO | null;
  hasSynthesizedCam?: boolean;
  selectedFluteIndex?: number;
  selectedSliceMode?: MetrologySliceMode;
  selectedRadialZIndex?: number;
  certifying?: boolean;
  onCertifyActiveCam?: () => void;
  onSelectCertificationFlute?: (fluteIndex: number) => void;
  onSelectSliceMode?: (mode: MetrologySliceMode, radialZIndex?: number) => void;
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
  machineId,
  machineCategory,
  wsConnected,
  removedVolumeMm3,
  stockMeshVersion,
  dynamicWorkpieceMesh,
  metrologyReport,
  inspecting,
  onInspectMetrology,
  onResetStock,
  certificationReport = null,
  hasSynthesizedCam = false,
  selectedFluteIndex = 1,
  selectedSliceMode,
  selectedRadialZIndex = 0,
  certifying = false,
  onCertifyActiveCam,
  onSelectCertificationFlute,
  onSelectSliceMode,
}) => {
  const [localSliceMode, setLocalSliceMode] =
    useState<MetrologySliceMode>("endface");
  const [radiusInput, setRadiusInput] = useState("4.5");
  const [zSliceInput, setZSliceInput] = useState("18.0");
  const [meridianInput, setMeridianInput] = useState("45.0");
  const [fluteAngleInput, setFluteAngleInput] = useState("0.0");

  const effectiveSliceMode: MetrologySliceMode =
    selectedSliceMode ?? localSliceMode;

  const radialSlices = certificationReport?.radial_slice_results ?? [];
  const ballResults = certificationReport?.ball_nose_results ?? [];
  const activeRadialSlice =
    radialSlices[
      Math.max(0, Math.min(radialSlices.length - 1, selectedRadialZIndex))
    ] ?? null;

  useEffect(() => {
    if (
      activeRadialSlice &&
      (effectiveSliceMode === "radial_od" ||
        effectiveSliceMode === "flute_gullet")
    ) {
      setZSliceInput(String(activeRadialSlice.z_slice_mm));
    }
  }, [activeRadialSlice, effectiveSliceMode]);

  const activeCertFlute = useMemo(
    () =>
      certificationReport?.flute_results.find(
        (f) => f.flute_index === selectedFluteIndex,
      ) ??
      certificationReport?.flute_results[0] ??
      null,
    [certificationReport, selectedFluteIndex],
  );

  const activeRadialFlute = useMemo(
    () =>
      activeRadialSlice?.flute_results.find(
        (f) => f.flute_index === selectedFluteIndex,
      ) ??
      activeRadialSlice?.flute_results[0] ??
      null,
    [activeRadialSlice, selectedFluteIndex],
  );

  useEffect(() => {
    if (effectiveSliceMode === "endface") {
      if (activeCertFlute) {
        setFluteAngleInput(String(activeCertFlute.slice_azimuth_deg));
      } else if (isMrAe20DualWheelMachine(machineId)) {
        setFluteAngleInput("90.0");
      }
    } else if (
      (effectiveSliceMode === "radial_od" ||
        effectiveSliceMode === "flute_gullet") &&
      activeRadialFlute
    ) {
      setFluteAngleInput(String(activeRadialFlute.slice_azimuth_deg));
    }
  }, [activeCertFlute, activeRadialFlute, effectiveSliceMode, machineId]);

  const activeBallFlute = useMemo(
    () =>
      ballResults.find((f) => f.flute_index === selectedFluteIndex) ??
      ballResults[0] ??
      null,
    [ballResults, selectedFluteIndex],
  );

  const kpiDeltas = useMemo(
    () =>
      resolveSliceModeKpiDeltas(
        effectiveSliceMode,
        certificationReport?.targets,
        activeCertFlute,
        activeRadialFlute,
        activeBallFlute,
      ),
    [
      activeBallFlute,
      activeCertFlute,
      activeRadialFlute,
      certificationReport?.targets,
      effectiveSliceMode,
    ],
  );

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
    const parsedAngle = parseFloat(fluteAngleInput);
    const fluteAngleDeg = Number.isFinite(parsedAngle) ? parsedAngle : 0.0;

    if (effectiveSliceMode === "ball_meridional") {
      const parsedGam = parseFloat(meridianInput);
      const gamDeg =
        Number.isFinite(parsedGam) && parsedGam >= 10 && parsedGam <= 88
          ? parsedGam
          : 45.0;
      const targetNoseR =
        certificationReport?.targets.target_nose_radius_mm ??
        activeBallFlute?.nominal_nose_radius_mm ??
        null;
      const toolDiam = certificationReport?.tool_recipe.diameter_mm ?? null;
      const toolStickout = certificationReport?.tool_recipe.stickout_mm ?? null;
      const toolHelix = certificationReport?.tool_recipe.helix_angle_deg ?? null;
      const zRefMm =
        typeof toolStickout === "number" &&
        typeof targetNoseR === "number" &&
        targetNoseR > 0
          ? Math.round((toolStickout - targetNoseR) * 10000) / 10000
          : null;
      const minBallLand =
        certificationReport?.targets.min_ball_land_width_mm ?? 0.2;
      onInspectMetrology({
        slice_mode: "ball_meridional",
        meridian_angle_deg: gamDeg,
        flute_angle_deg: fluteAngleDeg,
        min_land_width_mm: minBallLand,
        ...(typeof toolDiam === "number"
          ? { nominal_diameter_mm: toolDiam }
          : {}),
        ...(typeof targetNoseR === "number"
          ? { nose_radius_mm: targetNoseR }
          : {}),
        ...(typeof toolHelix === "number"
          ? { helix_angle_deg: toolHelix }
          : {}),
        ...(typeof zRefMm === "number" ? { z_ref_mm: zRefMm } : {}),
      });
      return;
    }

    if (effectiveSliceMode === "flute_gullet") {
      const parsedZ = parseFloat(zSliceInput);
      const zSliceMm =
        Number.isFinite(parsedZ) && parsedZ > 0 ? parsedZ : 18.0;
      const toolDiam = certificationReport?.tool_recipe.diameter_mm ?? null;
      onInspectMetrology({
        slice_mode: "flute_gullet",
        z_slice_mm: zSliceMm,
        flute_angle_deg: fluteAngleDeg,
        ...(typeof toolDiam === "number"
          ? { nominal_diameter_mm: toolDiam }
          : {}),
      });
      return;
    }

    const useTransverseSign =
      certificationReport?.targets.trailing_relief_sign === -1 ||
      isMrAe20DualWheelMachine(machineId);

    if (effectiveSliceMode === "radial_od") {
      const parsedZ = parseFloat(zSliceInput);
      const zSliceMm =
        Number.isFinite(parsedZ) && parsedZ > 0 ? parsedZ : 18.0;
      const toolDiam = certificationReport?.tool_recipe.diameter_mm ?? null;
      onInspectMetrology({
        slice_mode: "radial_od",
        z_slice_mm: zSliceMm,
        flute_angle_deg: fluteAngleDeg,
        min_land_width_mm: 0.25,
        ...(typeof toolDiam === "number"
          ? { nominal_diameter_mm: toolDiam }
          : {}),
        ...(useTransverseSign ? { trailing_sign: -1 as const } : {}),
      });
      return;
    }

    const parsedRadius = parseFloat(radiusInput);
    const radiusMm =
      Number.isFinite(parsedRadius) && parsedRadius > 0 ? parsedRadius : 4.5;

    const efUMax = certificationReport?.targets.endface_u_max_mm ?? null;

    onInspectMetrology({
      slice_mode: "endface",
      radius_mm: radiusMm,
      flute_angle_deg: fluteAngleDeg,
      min_land_width_mm: 0.3,
      ...(useTransverseSign ? { trailing_sign: -1 as const } : {}),
      ...(typeof efUMax === "number" && efUMax > 0 ? { u_max: efUMax } : {}),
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
        {/* M10.5 Quick Certify Active CAM Trigger & SMC604/606 Verdict Card */}
        {machineCategory === "grinder" && onCertifyActiveCam && (
          <button
            type="button"
            disabled={certifying}
            onClick={onCertifyActiveCam}
            style={{
              width: "100%",
              padding: "7px 10px",
              borderRadius: 6,
              border: "1px solid #10b981",
              background: certifying ? "#334155" : "#059669",
              color: "#ffffff",
              fontSize: 11.5,
              fontWeight: 700,
              cursor: certifying ? "wait" : "pointer",
            }}
          >
            {certifying ? "Certifying Active CAM..." : "Certify Active CAM"}
          </button>
        )}

        {certificationReport && (
          <div
            style={{
              padding: "8px 9px",
              borderRadius: 6,
              background:
                certificationReport.verdict === "PASS"
                  ? "rgba(6, 78, 59, 0.55)"
                  : "rgba(127, 29, 29, 0.55)",
              border: `1px solid ${
                certificationReport.verdict === "PASS" ? "#10b981" : "#ef4444"
              }`,
              display: "flex",
              flexDirection: "column",
              gap: 7,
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
                  fontSize: 11,
                  fontWeight: 800,
                  color:
                    certificationReport.verdict === "PASS"
                      ? "#6ee7b7"
                      : "#fecaca",
                  fontFamily:
                    "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                {certificationReport.verdict === "PASS"
                  ? "PASS (SMC604/606 AUTHORIZED)"
                  : "FAIL (SMC604/606 BLOCKED)"}
              </span>
              <span
                style={{
                  fontSize: 9.5,
                  color: "#cbd5e1",
                  fontFamily:
                    "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                {certificationReport.elapsed_wall_s.toFixed(2)}s
              </span>
            </div>

            <div
              style={{
                fontSize: 10,
                color: "#e2e8f0",
                fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                display: "flex",
                justifyContent: "space-between",
                gap: 6,
                flexWrap: "wrap",
              }}
            >
              <span>{certificationReport.program_name}</span>
              <span>
                {certificationReport.tool_recipe.num_flutes}F ·{" "}
                {certificationReport.tool_recipe.pitch_mode.toUpperCase()}
              </span>
            </div>

            {(certificationReport.probing_summary ||
              certificationReport.dualwheel_summary) && (
              <div
                style={{
                  padding: "5px 7px",
                  borderRadius: 5,
                  background: "rgba(15, 23, 42, 0.72)",
                  border: "1px solid #0284c7",
                  display: "flex",
                  flexDirection: "column",
                  gap: 2.5,
                  fontSize: 9.5,
                  fontFamily:
                    "ui-monospace, SFMono-Regular, Menlo, monospace",
                  color: "#e2e8f0",
                }}
              >
                {certificationReport.probing_summary && (() => {
                  const pView = formatMrAe20ProbingSummary(
                    certificationReport.probing_summary,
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
                {certificationReport.dualwheel_summary && (() => {
                  const dView = formatMrAe20DualWheelMetrics(
                    certificationReport.dualwheel_summary,
                  );
                  return (
                    <>
                      <div style={{ color: "#7dd3fc" }}>{dView.gashLabel}</div>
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

            {/* M13.3 + M14.3 Slice Mode Switcher: End-Face vs Radial OD vs Ball/Corner Profile */}
            {(radialSlices.length > 0 || ballResults.length > 0) && (
              <div style={{ display: "flex", gap: 4, flexWrap: "wrap" }}>
                {certificationReport.flute_results.length > 0 && (
                  <button
                    type="button"
                    onClick={() => {
                      setLocalSliceMode("endface");
                      onSelectSliceMode?.("endface", 0);
                    }}
                    style={{
                      flex: 1,
                      minWidth: 92,
                      padding: "4px 6px",
                      borderRadius: 5,
                      border: `1px solid ${
                        effectiveSliceMode === "endface" ? "#38bdf8" : "#334155"
                      }`,
                      background:
                        effectiveSliceMode === "endface"
                          ? "#0369a1"
                          : "rgba(15, 23, 42, 0.85)",
                      color:
                        effectiveSliceMode === "endface" ? "#ffffff" : "#cbd5e1",
                      fontSize: 9.5,
                      fontWeight: 700,
                      fontFamily:
                        "ui-monospace, SFMono-Regular, Menlo, monospace",
                      cursor: "pointer",
                    }}
                  >
                    End-Face Slice
                  </button>
                )}
                {ballResults.length > 0 && (
                  <button
                    type="button"
                    onClick={() => {
                      setLocalSliceMode("ball_meridional");
                      onSelectSliceMode?.("ball_meridional", 0);
                    }}
                    style={{
                      flex: 1,
                      minWidth: 112,
                      padding: "4px 6px",
                      borderRadius: 5,
                      border: `1px solid ${
                        effectiveSliceMode === "ball_meridional"
                          ? "#38bdf8"
                          : ballResults.every((b) => b.flute_pass)
                            ? "#10b981"
                            : "#ef4444"
                      }`,
                      background:
                        effectiveSliceMode === "ball_meridional"
                          ? "#0369a1"
                          : "rgba(15, 23, 42, 0.85)",
                      color:
                        effectiveSliceMode === "ball_meridional"
                          ? "#ffffff"
                          : ballResults.every((b) => b.flute_pass)
                            ? "#a7f3d0"
                            : "#fecaca",
                      fontSize: 9.5,
                      fontWeight: 700,
                      fontFamily:
                        "ui-monospace, SFMono-Regular, Menlo, monospace",
                      cursor: "pointer",
                    }}
                  >
                    Ball/Corner Profile{" "}
                    {ballResults.every((b) => b.flute_pass) ? "✓" : "✕"}
                  </button>
                )}
                {radialSlices.map((rs, idx) => {
                  const isActiveRadial =
                    effectiveSliceMode === "radial_od" &&
                    (activeRadialSlice?.z_slice_mm ?? -1) === rs.z_slice_mm;
                  const hasGulletRake = Boolean(
                    certificationReport.targets.check_flute_gullet_metrology ||
                      rs.flute_results.some(
                        (f) => f.measured_radial_rake_deg != null,
                      ),
                  );
                  const isActiveGullet =
                    effectiveSliceMode === "flute_gullet" &&
                    (activeRadialSlice?.z_slice_mm ?? -1) === rs.z_slice_mm;
                  return (
                    <React.Fragment key={`rs-${rs.z_slice_mm}-${idx}`}>
                      {hasGulletRake && (
                        <button
                          type="button"
                          onClick={() => {
                            setLocalSliceMode("flute_gullet");
                            setZSliceInput(String(rs.z_slice_mm));
                            onSelectSliceMode?.("flute_gullet", idx);
                          }}
                          style={{
                            flex: 1,
                            minWidth: 112,
                            padding: "4px 6px",
                            borderRadius: 5,
                            border: `1px solid ${
                              isActiveGullet
                                ? "#38bdf8"
                                : rs.slice_pass
                                  ? "#10b981"
                                  : "#ef4444"
                            }`,
                            background: isActiveGullet
                              ? "#0369a1"
                              : "rgba(15, 23, 42, 0.85)",
                            color: isActiveGullet
                              ? "#ffffff"
                              : rs.slice_pass
                                ? "#a7f3d0"
                                : "#fecaca",
                            fontSize: 9.5,
                            fontWeight: 700,
                            fontFamily:
                              "ui-monospace, SFMono-Regular, Menlo, monospace",
                            cursor: "pointer",
                          }}
                        >
                          Gullet/Rake Z={rs.z_slice_mm.toFixed(1)}mm{" "}
                          {rs.slice_pass ? "✓" : "✕"}
                        </button>
                      )}
                      {certificationReport.targets.check_od_relief_on_radial_slice !==
                        false && (
                        <button
                          type="button"
                          onClick={() => {
                            setLocalSliceMode("radial_od");
                            setZSliceInput(String(rs.z_slice_mm));
                            onSelectSliceMode?.("radial_od", idx);
                          }}
                          style={{
                            flex: 1,
                            minWidth: 108,
                            padding: "4px 6px",
                            borderRadius: 5,
                            border: `1px solid ${
                              isActiveRadial
                                ? "#38bdf8"
                                : rs.slice_pass
                                  ? "#10b981"
                                  : "#ef4444"
                            }`,
                            background: isActiveRadial
                              ? "#0369a1"
                              : "rgba(15, 23, 42, 0.85)",
                            color: isActiveRadial
                              ? "#ffffff"
                              : rs.slice_pass
                                ? "#a7f3d0"
                                : "#fecaca",
                            fontSize: 9.5,
                            fontWeight: 700,
                            fontFamily:
                              "ui-monospace, SFMono-Regular, Menlo, monospace",
                            cursor: "pointer",
                          }}
                        >
                          Radial OD Z={rs.z_slice_mm.toFixed(1)}mm{" "}
                          {rs.slice_pass ? "✓" : "✕"}
                        </button>
                      )}
                    </React.Fragment>
                  );
                })}
              </div>
            )}

            {/* Interactive Flute 1..Z Selector Pills */}
            {effectiveSliceMode === "ball_meridional" &&
            ballResults.length > 0 ? (
              <div style={{ display: "flex", gap: 4, flexWrap: "wrap" }}>
                {ballResults.map((bfl) => {
                  const isSelected =
                    (activeBallFlute?.flute_index ?? 1) === bfl.flute_index;
                  return (
                    <button
                      key={`bfl-${bfl.flute_index}`}
                      type="button"
                      onClick={() => {
                        setFluteAngleInput(
                          String(Math.round(bfl.slice_azimuth_deg * 100) / 100),
                        );
                        setMeridianInput(String(bfl.meridian_angle_deg));
                        onSelectCertificationFlute?.(bfl.flute_index);
                      }}
                      title={`γ=${bfl.meridian_angle_deg.toFixed(1)}° · R=${bfl.measured_nose_radius_mm.toFixed(3)}mm`}
                      style={{
                        flex: 1,
                        minWidth: 66,
                        padding: "4px 6px",
                        borderRadius: 5,
                        border: `1px solid ${
                          isSelected
                            ? "#38bdf8"
                            : bfl.flute_pass
                              ? "#10b981"
                              : "#ef4444"
                        }`,
                        background: isSelected
                          ? "#0284c7"
                          : "rgba(15, 23, 42, 0.8)",
                        color: isSelected
                          ? "#ffffff"
                          : bfl.flute_pass
                            ? "#a7f3d0"
                            : "#fecaca",
                        fontSize: 10,
                        fontWeight: 700,
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                        cursor: "pointer",
                      }}
                    >
                      Flute {bfl.flute_index} {bfl.flute_pass ? "✓" : "✕"}
                      <div style={{ fontSize: 9, opacity: 0.85 }}>
                        R{bfl.measured_nose_radius_mm.toFixed(2)}mm
                      </div>
                    </button>
                  );
                })}
              </div>
            ) : (effectiveSliceMode === "radial_od" ||
                effectiveSliceMode === "flute_gullet") &&
              activeRadialSlice ? (
              <div style={{ display: "flex", gap: 4, flexWrap: "wrap" }}>
                {activeRadialSlice.flute_results.map((rfl) => {
                  const isSelected =
                    (activeRadialFlute?.flute_index ?? 1) === rfl.flute_index;
                  return (
                    <button
                      key={`rfl-${rfl.flute_index}`}
                      type="button"
                      onClick={() => {
                        const az =
                          rfl.slice_azimuth_deg ?? rfl.expected_azimuth_deg ?? 0;
                        setFluteAngleInput(
                          String(Math.round(az * 100) / 100),
                        );
                        setZSliceInput(String(rfl.z_slice_mm));
                        onSelectCertificationFlute?.(rfl.flute_index);
                      }}
                      title={`Radial Z=${rfl.z_slice_mm.toFixed(2)}mm · φ=${(rfl.slice_azimuth_deg ?? rfl.expected_azimuth_deg ?? 0).toFixed(1)}°`}
                      style={{
                        flex: 1,
                        minWidth: 66,
                        padding: "4px 6px",
                        borderRadius: 5,
                        border: `1px solid ${
                          isSelected
                            ? "#38bdf8"
                            : rfl.flute_pass
                              ? "#10b981"
                              : "#ef4444"
                        }`,
                        background: isSelected
                          ? "#0284c7"
                          : "rgba(15, 23, 42, 0.8)",
                        color: isSelected
                          ? "#ffffff"
                          : rfl.flute_pass
                            ? "#a7f3d0"
                            : "#fecaca",
                        fontSize: 10,
                        fontWeight: 700,
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                        cursor: "pointer",
                      }}
                    >
                      Flute {rfl.flute_index} {rfl.flute_pass ? "✓" : "✕"}
                      <div style={{ fontSize: 9, opacity: 0.85 }}>
                        φ
                        {(
                          rfl.slice_azimuth_deg ??
                          rfl.expected_azimuth_deg ??
                          0
                        ).toFixed(1)}
                        °
                      </div>
                    </button>
                  );
                })}
              </div>
            ) : (
              certificationReport.flute_results.length > 0 && (
                <div style={{ display: "flex", gap: 4, flexWrap: "wrap" }}>
                  {certificationReport.flute_results.map((fl) => {
                    const isSelected =
                      (activeCertFlute?.flute_index ?? 1) === fl.flute_index;
                    return (
                      <button
                        key={fl.flute_index}
                        type="button"
                        onClick={() => {
                          setFluteAngleInput(String(fl.slice_azimuth_deg));
                          if (
                            typeof certificationReport.targets
                              .slice_radius_mm === "number" &&
                            certificationReport.targets.slice_radius_mm > 0
                          ) {
                            setRadiusInput(
                              String(
                                certificationReport.targets.slice_radius_mm,
                              ),
                            );
                          }
                          onSelectCertificationFlute?.(fl.flute_index);
                        }}
                        title={`C=${fl.commanded_c_deg.toFixed(1)}° · Slice φ=${fl.slice_azimuth_deg.toFixed(1)}°`}
                        style={{
                          flex: 1,
                          minWidth: 66,
                          padding: "4px 6px",
                          borderRadius: 5,
                          border: `1px solid ${
                            isSelected
                              ? "#38bdf8"
                              : fl.flute_pass
                                ? "#10b981"
                                : "#ef4444"
                          }`,
                          background: isSelected
                            ? "#0284c7"
                            : "rgba(15, 23, 42, 0.8)",
                          color: isSelected
                            ? "#ffffff"
                            : fl.flute_pass
                              ? "#a7f3d0"
                              : "#fecaca",
                          fontSize: 10,
                          fontWeight: 700,
                          fontFamily:
                            "ui-monospace, SFMono-Regular, Menlo, monospace",
                          cursor: "pointer",
                        }}
                      >
                        Flute {fl.flute_index} {fl.flute_pass ? "✓" : "✕"}
                        <div style={{ fontSize: 9, opacity: 0.85 }}>
                          C{fl.commanded_c_deg.toFixed(1)}°
                        </div>
                      </button>
                    );
                  })}
                </div>
              )
            )}

            {/* Failure Reasons Diagnostics */}
            {certificationReport.failure_reasons.length > 0 && (
              <div
                style={{
                  padding: "6px 8px",
                  borderRadius: 5,
                  background: "rgba(15, 23, 42, 0.72)",
                  border: "1px solid rgba(239, 68, 68, 0.55)",
                  fontSize: 10,
                  color: "#fecaca",
                  display: "flex",
                  flexDirection: "column",
                  gap: 3,
                  maxHeight: 120,
                  overflowY: "auto",
                }}
              >
                <strong style={{ color: "#fca5a5" }}>
                  Rejection Diagnostics (
                  {certificationReport.failure_reasons.length}):
                </strong>
                <ul
                  style={{
                    margin: 0,
                    paddingLeft: 15,
                    display: "flex",
                    flexDirection: "column",
                    gap: 2,
                  }}
                >
                  {certificationReport.failure_reasons.map((reason, idx) => (
                    <li key={`${idx}-${reason.slice(0, 24)}`}>{reason}</li>
                  ))}
                </ul>
              </div>
            )}

            {/* 1-Click Artifact Downloads (.nc / .smc606.json / .cert.json / .cert.md / _ground.stl) */}
            {machineId && (
              <div style={{ display: "flex", gap: 4, flexWrap: "wrap" }}>
                <a
                  href={buildCamSynthesisArtifactUrl(machineId, "nc")}
                  download
                  style={{
                    flex: 1,
                    minWidth: 48,
                    textAlign: "center",
                    textDecoration: "none",
                    padding: "4px 5px",
                    borderRadius: 4,
                    background: "#0f172a",
                    border: "1px solid #334155",
                    color: "#38bdf8",
                    fontSize: 10,
                    fontWeight: 600,
                    fontFamily:
                      "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  .nc
                </a>
                {hasSynthesizedCam && (
                  <a
                    href={buildCamSynthesisArtifactUrl(machineId, "smc606")}
                    download
                    style={{
                      flex: 1,
                      minWidth: 74,
                      textAlign: "center",
                      textDecoration: "none",
                      padding: "4px 5px",
                      borderRadius: 4,
                      background: "#0f172a",
                      border: "1px solid #334155",
                      color: "#c084fc",
                      fontSize: 10,
                      fontWeight: 600,
                      fontFamily:
                        "ui-monospace, SFMono-Regular, Menlo, monospace",
                    }}
                  >
                    .smc606.json
                  </a>
                )}
                <a
                  href={buildCertificationArtifactUrl(machineId, "json")}
                  download
                  style={{
                    flex: 1,
                    textAlign: "center",
                    textDecoration: "none",
                    padding: "4px 6px",
                    borderRadius: 4,
                    background: "#0f172a",
                    border: "1px solid #334155",
                    color: "#7dd3fc",
                    fontSize: 10,
                    fontWeight: 600,
                    fontFamily:
                      "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  .cert.json
                </a>
                <a
                  href={buildCertificationArtifactUrl(machineId, "markdown")}
                  download
                  style={{
                    flex: 1,
                    textAlign: "center",
                    textDecoration: "none",
                    padding: "4px 6px",
                    borderRadius: 4,
                    background: "#0f172a",
                    border: "1px solid #334155",
                    color: "#a7f3d0",
                    fontSize: 10,
                    fontWeight: 600,
                    fontFamily:
                      "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  .cert.md
                </a>
                {certificationReport.stl_sha256 ? (
                  <a
                    href={buildCertificationArtifactUrl(machineId, "stl")}
                    download
                    style={{
                      flex: 1,
                      textAlign: "center",
                      textDecoration: "none",
                      padding: "4px 6px",
                      borderRadius: 4,
                      background: "#0f172a",
                      border: "1px solid #334155",
                      color: "#fde68a",
                      fontSize: 10,
                      fontWeight: 600,
                      fontFamily:
                        "ui-monospace, SFMono-Regular, Menlo, monospace",
                    }}
                  >
                    _ground.stl
                  </a>
                ) : (
                  <span
                    style={{
                      flex: 1,
                      textAlign: "center",
                      padding: "4px 6px",
                      borderRadius: 4,
                      background: "#0f172a",
                      border: "1px solid #1e293b",
                      color: "#475569",
                      fontSize: 10,
                      fontFamily:
                        "ui-monospace, SFMono-Regular, Menlo, monospace",
                    }}
                  >
                    No .stl
                  </span>
                )}
              </div>
            )}

            {/* M12.3 SMC600 Stand-Alone BASIC (ReviewOnly=1) + 9/9 SIL Bench Cases Export Bar */}
            {machineId &&
              certificationReport.smc600_package &&
              isSmc600PackageReadyForExport(
                machineCategory,
                certificationReport.verdict,
                certificationReport.smc600_package,
              ) && (
                <div
                  style={{
                    padding: "6px 8px",
                    borderRadius: 5,
                    background: "rgba(8, 47, 73, 0.72)",
                    border: "1px solid #38bdf8",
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
                      gap: 4,
                      flexWrap: "wrap",
                    }}
                  >
                    <span
                      style={{
                        fontSize: 9.8,
                        fontWeight: 800,
                        color: "#7dd3fc",
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                      }}
                    >
                      {formatSmc600PackageBadge(
                        certificationReport.smc600_package,
                      )}
                    </span>
                    <span
                      style={{
                        fontSize: 9,
                        color: "#a7f3d0",
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                      }}
                    >
                      {certificationReport.smc600_package.controller_family} ·{" "}
                      {certificationReport.smc600_package.sdk_export_count} SDK
                      OK · SIL_SIMULATED_PASS
                    </span>
                  </div>
                  <div style={{ display: "flex", gap: 4, flexWrap: "wrap" }}>
                    <a
                      href={buildSmc600PackageArtifactUrl(machineId, "bas")}
                      download
                      style={{
                        flex: 1,
                        minWidth: 52,
                        textAlign: "center",
                        textDecoration: "none",
                        padding: "4px 5px",
                        borderRadius: 4,
                        background: "#0f172a",
                        border: "1px solid #38bdf8",
                        color: "#38bdf8",
                        fontSize: 10,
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
                        minWidth: 88,
                        textAlign: "center",
                        textDecoration: "none",
                        padding: "4px 5px",
                        borderRadius: 4,
                        background: "#0f172a",
                        border: "1px solid #c084fc",
                        color: "#e9d5ff",
                        fontSize: 10,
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
                        minWidth: 80,
                        textAlign: "center",
                        textDecoration: "none",
                        padding: "4px 5px",
                        borderRadius: 4,
                        background: "#0f172a",
                        border: "1px solid #10b981",
                        color: "#6ee7b7",
                        fontSize: 10,
                        fontWeight: 700,
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                      }}
                    >
                      .bench_sil.md
                    </a>
                    <a
                      href={buildSmc600PackageArtifactUrl(
                        machineId,
                        "bench_sil_json",
                      )}
                      download
                      style={{
                        flex: 1,
                        minWidth: 84,
                        textAlign: "center",
                        textDecoration: "none",
                        padding: "4px 5px",
                        borderRadius: 4,
                        background: "#0f172a",
                        border: "1px solid #334155",
                        color: "#bae6fd",
                        fontSize: 10,
                        fontWeight: 600,
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                      }}
                    >
                      .bench_sil.json
                    </a>
                  </div>
                </div>
              )}

            {/* M13.3 Time-Explicit SMC604/606 PVT (ReviewOnly=1) Export Bar */}
            {machineId &&
              certificationReport.pvt_package &&
              isSmc600PvtReadyForExport(
                machineCategory,
                certificationReport.verdict,
                certificationReport.pvt_package,
              ) && (
                <div
                  style={{
                    padding: "6px 8px",
                    borderRadius: 5,
                    background: "rgba(30, 27, 75, 0.72)",
                    border: "1px solid #a855f7",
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
                      gap: 4,
                      flexWrap: "wrap",
                    }}
                  >
                    <span
                      style={{
                        fontSize: 9.8,
                        fontWeight: 800,
                        color: "#e9d5ff",
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                      }}
                    >
                      {formatSmc600PvtBadge(certificationReport.pvt_package)}
                    </span>
                    <span
                      style={{
                        fontSize: 9,
                        color: "#a7f3d0",
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                      }}
                    >
                      overshoot=0 · metric-invariant ·{" "}
                      {certificationReport.pvt_package.sdk_export_count} SDK OK
                    </span>
                  </div>
                  <div style={{ display: "flex", gap: 4, flexWrap: "wrap" }}>
                    <a
                      href={buildSmc600PvtArtifactUrl(machineId, "pvt")}
                      download
                      style={{
                        flex: 1,
                        minWidth: 72,
                        textAlign: "center",
                        textDecoration: "none",
                        padding: "4px 5px",
                        borderRadius: 4,
                        background: "#0f172a",
                        border: "1px solid #c084fc",
                        color: "#f3e8ff",
                        fontSize: 10,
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
                        minWidth: 72,
                        textAlign: "center",
                        textDecoration: "none",
                        padding: "4px 5px",
                        borderRadius: 4,
                        background: "#0f172a",
                        border: "1px solid #38bdf8",
                        color: "#7dd3fc",
                        fontSize: 10,
                        fontWeight: 700,
                        fontFamily:
                          "ui-monospace, SFMono-Regular, Menlo, monospace",
                      }}
                    >
                      .bas (PVT ReviewOnly=1)
                    </a>
                    {certificationReport.pvt_bench_sil && (
                      <>
                        <a
                          href={buildSmc600PackageArtifactUrl(
                            machineId,
                            "bench_sil_json",
                          )}
                          download
                          style={{
                            flex: 1,
                            minWidth: 78,
                            textAlign: "center",
                            textDecoration: "none",
                            padding: "4px 5px",
                            borderRadius: 4,
                            background: "#0f172a",
                            border: "1px solid #10b981",
                            color: "#6ee7b7",
                            fontSize: 10,
                            fontWeight: 700,
                            fontFamily:
                              "ui-monospace, SFMono-Regular, Menlo, monospace",
                          }}
                        >
                          .bench_sil.json
                        </a>
                        <a
                          href={buildSmc600PackageArtifactUrl(
                            machineId,
                            "bench_sil_md",
                          )}
                          download
                          style={{
                            flex: 1,
                            minWidth: 78,
                            textAlign: "center",
                            textDecoration: "none",
                            padding: "4px 5px",
                            borderRadius: 4,
                            background: "#0f172a",
                            border: "1px solid #10b981",
                            color: "#6ee7b7",
                            fontSize: 10,
                            fontWeight: 700,
                            fontFamily:
                              "ui-monospace, SFMono-Regular, Menlo, monospace",
                          }}
                        >
                          .bench_sil.md
                        </a>
                      </>
                    )}
                  </div>
                </div>
              )}
          </div>
        )}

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
          noValidate
          style={{ display: "flex", flexDirection: "column", gap: 7 }}
        >
          <div style={{ display: "flex", gap: 4 }}>
            <button
              type="button"
              onClick={() => {
                setLocalSliceMode("endface");
                onSelectSliceMode?.("endface", 0);
              }}
              style={{
                flex: 1,
                padding: "4px 6px",
                borderRadius: 5,
                border: `1px solid ${
                  effectiveSliceMode === "endface" ? "#38bdf8" : "#334155"
                }`,
                background:
                  effectiveSliceMode === "endface" ? "#0369a1" : "#0f172a",
                color: effectiveSliceMode === "endface" ? "#ffffff" : "#94a3b8",
                fontSize: 10,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              End-Face Slice
            </button>
            <button
              type="button"
              onClick={() => {
                setLocalSliceMode("radial_od");
                onSelectSliceMode?.("radial_od", selectedRadialZIndex);
              }}
              style={{
                flex: 1,
                padding: "4px 6px",
                borderRadius: 5,
                border: `1px solid ${
                  effectiveSliceMode === "radial_od" ? "#38bdf8" : "#334155"
                }`,
                background:
                  effectiveSliceMode === "radial_od" ? "#0369a1" : "#0f172a",
                color:
                  effectiveSliceMode === "radial_od" ? "#ffffff" : "#94a3b8",
                fontSize: 10,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              Radial OD
            </button>
            <button
              type="button"
              onClick={() => {
                setLocalSliceMode("flute_gullet");
                onSelectSliceMode?.("flute_gullet", selectedRadialZIndex);
              }}
              style={{
                flex: 1,
                padding: "4px 6px",
                borderRadius: 5,
                border: `1px solid ${
                  effectiveSliceMode === "flute_gullet" ? "#38bdf8" : "#334155"
                }`,
                background:
                  effectiveSliceMode === "flute_gullet" ? "#0369a1" : "#0f172a",
                color:
                  effectiveSliceMode === "flute_gullet" ? "#ffffff" : "#94a3b8",
                fontSize: 10,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              Gullet/Rake
            </button>
            <button
              type="button"
              onClick={() => {
                setLocalSliceMode("ball_meridional");
                onSelectSliceMode?.("ball_meridional", 0);
              }}
              style={{
                flex: 1,
                padding: "4px 6px",
                borderRadius: 5,
                border: `1px solid ${
                  effectiveSliceMode === "ball_meridional"
                    ? "#38bdf8"
                    : "#334155"
                }`,
                background:
                  effectiveSliceMode === "ball_meridional"
                    ? "#0369a1"
                    : "#0f172a",
                color:
                  effectiveSliceMode === "ball_meridional"
                    ? "#ffffff"
                    : "#94a3b8",
                fontSize: 10,
                fontWeight: 700,
                cursor: "pointer",
              }}
            >
              Ball/Corner
            </button>
          </div>

          <div
            style={{
              display: "grid",
              gridTemplateColumns: "1fr 1fr",
              gap: 8,
            }}
          >
            {effectiveSliceMode === "ball_meridional" ? (
              <label
                style={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 3,
                  fontSize: 10.5,
                  color: "#94a3b8",
                }}
              >
                <span>Meridian γ (°)</span>
                <input
                  type="number"
                  step="any"
                  min={10}
                  max={88}
                  value={meridianInput}
                  onChange={(e) => setMeridianInput(e.target.value)}
                  style={{
                    width: "100%",
                    padding: "5px 7px",
                    borderRadius: 5,
                    border: "1px solid #334155",
                    background: "#0f172a",
                    color: "#f1f5f9",
                    fontSize: 12,
                    fontFamily:
                      "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                />
              </label>
            ) : effectiveSliceMode === "radial_od" ||
              effectiveSliceMode === "flute_gullet" ? (
              <label
                style={{
                  display: "flex",
                  flexDirection: "column",
                  gap: 3,
                  fontSize: 10.5,
                  color: "#94a3b8",
                }}
              >
                <span>Z Slice (mm)</span>
                <input
                  type="number"
                  step="any"
                  min={0.1}
                  max={250}
                  value={zSliceInput}
                  onChange={(e) => setZSliceInput(e.target.value)}
                  style={{
                    width: "100%",
                    padding: "5px 7px",
                    borderRadius: 5,
                    border: "1px solid #334155",
                    background: "#0f172a",
                    color: "#f1f5f9",
                    fontSize: 12,
                    fontFamily:
                      "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                />
              </label>
            ) : (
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
                  step="any"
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
                    fontFamily:
                      "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                />
              </label>
            )}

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
                step="any"
                min={-720}
                max={720}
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

        {/* Ball-Nose / Toroidal Meridional & Gouge Readout (M14.2) */}
        {metrologyReport?.slice_mode === "ball_meridional" && (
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
                borderLeft: "3px solid #f59e0b",
              }}
            >
              <div style={{ fontSize: 10, color: "#94a3b8" }}>
                Nose Radius (R)
              </div>
              <div
                style={{
                  fontSize: 13,
                  fontWeight: 700,
                  color: "#fcd34d",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  marginTop: 2,
                }}
              >
                {formatMetric(metrologyReport.measured_nose_radius_mm, " mm", 3)}
              </div>
              {activeBallFlute && activeBallFlute.nose_radius_error_mm != null && (
                <div
                  style={{
                    fontSize: 9.5,
                    color: activeBallFlute.nose_radius_pass
                      ? "#6ee7b7"
                      : "#fca5a5",
                    fontFamily:
                      "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  Δ {formatSignedDelta(activeBallFlute.nose_radius_error_mm, " mm", 3)}
                </div>
              )}
            </div>
            <div
              style={{
                padding: "6px 8px",
                borderRadius: 6,
                background: "#0f172a",
                borderLeft: "3px solid #a855f7",
              }}
            >
              <div style={{ fontSize: 10, color: "#94a3b8" }}>
                Profile Max Dev
              </div>
              <div
                style={{
                  fontSize: 13,
                  fontWeight: 700,
                  color: "#d8b4fe",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  marginTop: 2,
                }}
              >
                {formatMetric(metrologyReport.nose_profile_max_dev_mm, " mm", 3)}
              </div>
              <div
                style={{
                  fontSize: 9.5,
                  color:
                    metrologyReport.center_gouge_detected ||
                    metrologyReport.blend_gouge_detected
                      ? "#fca5a5"
                      : "#6ee7b7",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                Center:{metrologyReport.center_gouge_detected ? "FAIL" : "OK"} ·
                Blend:{metrologyReport.blend_gouge_detected ? "FAIL" : "OK"}
              </div>
            </div>
          </div>
        )}

        {/* Flute Gullet Radial Rake, Core Ø / Taper & Chip-Space Area Readout (M15.2) */}
        {metrologyReport?.slice_mode === "flute_gullet" && (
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
                borderLeft: "3px solid #22d3ee",
              }}
            >
              <div style={{ fontSize: 10, color: "#94a3b8" }}>
                Radial Rake (°)
              </div>
              <div
                style={{
                  fontSize: 13,
                  fontWeight: 700,
                  color: "#67e8f9",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  marginTop: 2,
                }}
              >
                {formatMetric(metrologyReport.measured_radial_rake_deg, "°", 2)}
              </div>
              {activeRadialFlute &&
                activeRadialFlute.radial_rake_error_deg != null && (
                  <div
                    style={{
                      fontSize: 9.5,
                      color: activeRadialFlute.radial_rake_pass
                        ? "#6ee7b7"
                        : "#fca5a5",
                      fontFamily:
                        "ui-monospace, SFMono-Regular, Menlo, monospace",
                    }}
                  >
                    Δ{" "}
                    {formatSignedDelta(
                      activeRadialFlute.radial_rake_error_deg,
                      "°",
                    )}
                  </div>
                )}
            </div>

            <div
              style={{
                padding: "6px 8px",
                borderRadius: 6,
                background: "#0f172a",
                borderLeft: "3px solid #a855f7",
              }}
            >
              <div style={{ fontSize: 10, color: "#94a3b8" }}>
                Core Ø / Taper
              </div>
              <div
                style={{
                  fontSize: 13,
                  fontWeight: 700,
                  color: "#d8b4fe",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  marginTop: 2,
                }}
              >
                {formatMetric(metrologyReport.core_diameter_mm, " mm", 3)}
              </div>
              <div
                style={{
                  fontSize: 9.5,
                  color: "#cbd5e1",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                {typeof metrologyReport.web_thickness_ratio === "number"
                  ? `Web ${(metrologyReport.web_thickness_ratio * 100).toFixed(1)}%`
                  : "Web —"}
                {typeof certificationReport?.measured_core_taper_deg ===
                "number"
                  ? ` · ${certificationReport.measured_core_taper_deg.toFixed(2)}°`
                  : ""}
              </div>
            </div>

            <div
              style={{
                padding: "6px 8px",
                borderRadius: 6,
                background: "#0f172a",
                borderLeft: "3px solid #f59e0b",
              }}
            >
              <div style={{ fontSize: 10, color: "#94a3b8" }}>
                Gullet Area (mm²)
              </div>
              <div
                style={{
                  fontSize: 13,
                  fontWeight: 700,
                  color: "#fcd34d",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  marginTop: 2,
                }}
              >
                {formatMetric(metrologyReport.gullet_area_mm2, " mm²", 2)}
              </div>
              {typeof metrologyReport.total_chip_space_area_mm2 === "number" && (
                <div
                  style={{
                    fontSize: 9.5,
                    color: "#cbd5e1",
                    fontFamily:
                      "ui-monospace, SFMono-Regular, Menlo, monospace",
                  }}
                >
                  Σ {metrologyReport.total_chip_space_area_mm2.toFixed(2)} mm²
                </div>
              )}
            </div>

            <div
              style={{
                padding: "6px 8px",
                borderRadius: 6,
                background: "#0f172a",
                borderLeft: `3px solid ${
                  metrologyReport.open_core_defect ||
                  metrologyReport.rake_hook_overcut
                    ? "#ef4444"
                    : "#10b981"
                }`,
              }}
            >
              <div style={{ fontSize: 10, color: "#94a3b8" }}>
                Core / Hook Guard
              </div>
              <div
                style={{
                  fontSize: 11.5,
                  fontWeight: 700,
                  color:
                    metrologyReport.open_core_defect ||
                    metrologyReport.rake_hook_overcut
                      ? "#fca5a5"
                      : "#6ee7b7",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  marginTop: 3,
                }}
              >
                Core:{metrologyReport.open_core_defect ? "OPEN" : "OK"} · Hook:
                {metrologyReport.rake_hook_overcut ? "OVER" : "OK"}
              </div>
            </div>
          </div>
        )}

        {/* Radial OD & Core Diameter Readout (M13.2 Transverse Slice) */}
        {metrologyReport?.slice_mode === "radial_od" && (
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
                borderLeft: "3px solid #f59e0b",
              }}
            >
              <div style={{ fontSize: 10, color: "#94a3b8" }}>
                Outer Ø (OD)
              </div>
              <div
                style={{
                  fontSize: 13,
                  fontWeight: 700,
                  color: "#fcd34d",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  marginTop: 2,
                }}
              >
                {formatMetric(
                  metrologyReport.measured_outer_diameter_mm,
                  " mm",
                  3,
                )}
              </div>
              {effectiveSliceMode === "radial_od" &&
                activeRadialFlute &&
                (activeRadialFlute.od_error_mm ??
                  activeRadialFlute.outer_diameter_error_mm) != null && (
                  <div
                    style={{
                      fontSize: 9.5,
                      color:
                        (activeRadialFlute.od_pass ??
                          activeRadialFlute.outer_diameter_pass ??
                          true)
                          ? "#6ee7b7"
                          : "#fca5a5",
                      fontFamily:
                        "ui-monospace, SFMono-Regular, Menlo, monospace",
                    }}
                  >
                    Δ{" "}
                    {formatSignedDelta(
                      activeRadialFlute.od_error_mm ??
                        activeRadialFlute.outer_diameter_error_mm,
                      " mm",
                      3,
                    )}
                  </div>
                )}
            </div>
            <div
              style={{
                padding: "6px 8px",
                borderRadius: 6,
                background: "#0f172a",
                borderLeft: "3px solid #a855f7",
              }}
            >
              <div style={{ fontSize: 10, color: "#94a3b8" }}>Core Ø</div>
              <div
                style={{
                  fontSize: 13,
                  fontWeight: 700,
                  color: "#d8b4fe",
                  fontFamily: "ui-monospace, SFMono-Regular, Menlo, monospace",
                  marginTop: 2,
                }}
              >
                {formatMetric(metrologyReport.core_diameter_mm, " mm", 3)}
              </div>
              {effectiveSliceMode === "radial_od" &&
                activeRadialFlute &&
                (activeRadialFlute.core_error_mm ??
                  activeRadialFlute.core_diameter_error_mm) != null && (
                  <div
                    style={{
                      fontSize: 9.5,
                      color:
                        (activeRadialFlute.core_pass ??
                          activeRadialFlute.core_diameter_pass ??
                          true)
                          ? "#6ee7b7"
                          : "#fca5a5",
                      fontFamily:
                        "ui-monospace, SFMono-Regular, Menlo, monospace",
                    }}
                  >
                    Δ{" "}
                    {formatSignedDelta(
                      activeRadialFlute.core_error_mm ??
                        activeRadialFlute.core_diameter_error_mm,
                      " mm",
                      3,
                    )}
                  </div>
                )}
            </div>
          </div>
        )}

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
            {kpiDeltas.showPrimary && (
              <div
                style={{
                  fontSize: 9.5,
                  color: kpiDeltas.primaryPass ? "#6ee7b7" : "#fca5a5",
                  fontFamily:
                    "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                Δ {formatSignedDelta(kpiDeltas.primaryErrorDeg, "°")}
              </div>
            )}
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
            {kpiDeltas.showSecondary && (
              <div
                style={{
                  fontSize: 9.5,
                  color: kpiDeltas.secondaryPass ? "#6ee7b7" : "#fca5a5",
                  fontFamily:
                    "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                Δ {formatSignedDelta(kpiDeltas.secondaryErrorDeg, "°")}
              </div>
            )}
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
            {kpiDeltas.showLand && (
              <div
                style={{
                  fontSize: 9.5,
                  color: kpiDeltas.landPass ? "#6ee7b7" : "#fca5a5",
                  fontFamily:
                    "ui-monospace, SFMono-Regular, Menlo, monospace",
                }}
              >
                Δ {formatSignedDelta(kpiDeltas.landErrorMm, " mm", 3)}
              </div>
            )}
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
