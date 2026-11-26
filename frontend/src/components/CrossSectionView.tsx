import React, { useId, useMemo } from "react";
import type { MetrologyFacetDTO, MetrologyReportDTO, Vec2 } from "../types/sim.ts";

export interface CrossSectionViewProps {
  report: MetrologyReportDTO | null;
}

const SVG_W = 320;
const SVG_H = 212;
const PAD_LEFT = 46;
const PAD_RIGHT = 14;
const PAD_TOP = 26;
const PAD_BOTTOM = 32;
const PLOT_W = SVG_W - PAD_LEFT - PAD_RIGHT;
const PLOT_H = SVG_H - PAD_TOP - PAD_BOTTOM;

const COLOR_PRIMARY = "#06b6d4";
const COLOR_SECONDARY = "#10b981";
const COLOR_OTHER = "#94a3b8";
const COLOR_APEX = "#f59e0b";
const COLOR_UNDERCUT = "#ef4444";

function isFinitePoint(pt: unknown): pt is Vec2 {
  return (
    Array.isArray(pt) &&
    pt.length === 2 &&
    typeof pt[0] === "number" &&
    typeof pt[1] === "number" &&
    Number.isFinite(pt[0]) &&
    Number.isFinite(pt[1])
  );
}

function niceStep(range: number, targetTicks: number): number {
  if (!Number.isFinite(range) || range <= 0) return 1;
  const rough = range / Math.max(1, targetTicks);
  const exponent = Math.floor(Math.log10(rough));
  const base = Math.pow(10, exponent);
  const fraction = rough / base;
  let niceFraction: number;
  if (fraction <= 1.2) {
    niceFraction = 1;
  } else if (fraction <= 2.4) {
    niceFraction = 2;
  } else if (fraction <= 5.5) {
    niceFraction = 5;
  } else {
    niceFraction = 10;
  }
  return niceFraction * base;
}

function generateTicks(min: number, max: number, targetTicks: number): number[] {
  const step = niceStep(max - min, targetTicks);
  if (!Number.isFinite(step) || step <= 0) return [];
  const start = Math.ceil(min / step) * step;
  const ticks: number[] = [];
  const maxCount = 12;
  for (let i = 0; i < maxCount; i++) {
    const val = start + i * step;
    if (val > max + step * 1e-6) break;
    // Avoid -0.00 artifacts
    ticks.push(Math.abs(val) < step * 1e-9 ? 0 : val);
  }
  return ticks;
}

function formatTick(val: number, step: number): string {
  if (step < 0.1) return val.toFixed(2);
  if (step < 1) return val.toFixed(1);
  return val.toFixed(0);
}

function facetColor(kind: string): string {
  if (kind === "primary") return COLOR_PRIMARY;
  if (kind === "secondary") return COLOR_SECONDARY;
  return COLOR_OTHER;
}

function findApexPoint(
  profile: readonly Vec2[],
  primaryFacet: MetrologyFacetDTO | undefined,
): Vec2 | null {
  if (primaryFacet && isFinitePoint(primaryFacet.p_start)) {
    return primaryFacet.p_start;
  }
  if (profile.length === 0) return null;
  let best = profile[0];
  for (let i = 1; i < profile.length; i++) {
    const pt = profile[i];
    if (pt[1] > best[1] + 1e-6 || (Math.abs(pt[1] - best[1]) <= 1e-6 && pt[0] < best[0])) {
      best = pt;
    }
  }
  return best;
}

function clamp(val: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, val));
}

export const CrossSectionView: React.FC<CrossSectionViewProps> = React.memo(
  ({ report }) => {
    const clipId = useId();

    const layout = useMemo(() => {
      if (!report) return null;

      const profile = (report.profile_2d ?? []).filter(isFinitePoint);
      const facets = (report.facets ?? []).filter(
        (f) => isFinitePoint(f.p_start) && isFinitePoint(f.p_end),
      );

      const allPts: Vec2[] = [...profile];
      for (const f of facets) {
        allPts.push(f.p_start, f.p_end);
      }

      if (allPts.length === 0) {
        return {
          empty: true as const,
          undercut: Boolean(report.undercut_detected),
        };
      }

      let rawUMin = allPts[0][0];
      let rawUMax = allPts[0][0];
      let rawVMin = allPts[0][1];
      let rawVMax = allPts[0][1];

      for (let i = 1; i < allPts.length; i++) {
        const [u, v] = allPts[i];
        if (u < rawUMin) rawUMin = u;
        if (u > rawUMax) rawUMax = u;
        if (v < rawVMin) rawVMin = v;
        if (v > rawVMax) rawVMax = v;
      }

      const spanU = Math.max(rawUMax - rawUMin, 1.0);
      const spanV = Math.max(rawVMax - rawVMin, 0.5);
      const paddedU = spanU * 1.28;
      const paddedV = spanV * 1.5;

      // 1:1 isotropic engineering scale so relief angles render geometrically true
      const pxPerMm = Math.min(PLOT_W / paddedU, PLOT_H / paddedV);
      const viewSpanU = PLOT_W / pxPerMm;
      const viewSpanV = PLOT_H / pxPerMm;

      const centerU = 0.5 * (rawUMin + rawUMax);
      // Slight upward bias in view window gives extra headroom above apex for dimensioning
      const centerV = 0.5 * (rawVMin + rawVMax) + viewSpanV * 0.05;

      const viewUMin = centerU - 0.5 * viewSpanU;
      const viewUMax = centerU + 0.5 * viewSpanU;
      const viewVMin = centerV - 0.5 * viewSpanV;
      const viewVMax = centerV + 0.5 * viewSpanV;

      const toX = (u: number): number => PAD_LEFT + (u - viewUMin) * pxPerMm;
      const toY = (v: number): number => PAD_TOP + (viewVMax - v) * pxPerMm;

      const uTicks = generateTicks(viewUMin, viewUMax, 4);
      const vTicks = generateTicks(viewVMin, viewVMax, 4);
      const uStep = niceStep(viewUMax - viewUMin, 4);
      const vStep = niceStep(viewVMax - viewVMin, 4);

      const primaryFacet = facets.find((f) => f.kind === "primary");
      const apex = findApexPoint(profile, primaryFacet);

      const profilePointsAttr = profile
        .map(([u, v]) => `${toX(u).toFixed(2)},${toY(v).toFixed(2)}`)
        .join(" ");

      let fillPolygonAttr = "";
      if (profile.length >= 2) {
        const firstX = toX(profile[0][0]).toFixed(2);
        const lastX = toX(profile[profile.length - 1][0]).toFixed(2);
        const bottomY = (PAD_TOP + PLOT_H).toFixed(2);
        fillPolygonAttr = `${profilePointsAttr} ${lastX},${bottomY} ${firstX},${bottomY}`;
      }

      return {
        empty: false as const,
        undercut: Boolean(report.undercut_detected),
        profile,
        facets,
        primaryFacet,
        apex,
        toX,
        toY,
        uTicks,
        vTicks,
        uStep,
        vStep,
        profilePointsAttr,
        fillPolygonAttr,
      };
    }, [report]);

    const isUndercut = Boolean(report?.undercut_detected);

    if (!layout || layout.empty) {
      return (
        <div
          style={{
            background: "#0b1120",
            border: `1px solid ${isUndercut ? COLOR_UNDERCUT : "#334155"}`,
            borderRadius: 6,
            overflow: "hidden",
          }}
        >
          <svg
            viewBox={`0 0 ${SVG_W} ${SVG_H}`}
            width="100%"
            role="img"
            aria-label="2D Edge Cross-Section Viewer"
            style={{ display: "block" }}
          >
            <rect x={0} y={0} width={SVG_W} height={SVG_H} fill="#0b1120" />
            {/* Subtle engineering standby grid */}
            {[0.25, 0.5, 0.75].map((f) => (
              <React.Fragment key={f}>
                <line
                  x1={PAD_LEFT + PLOT_W * f}
                  y1={PAD_TOP}
                  x2={PAD_LEFT + PLOT_W * f}
                  y2={PAD_TOP + PLOT_H}
                  stroke="#1e293b"
                  strokeDasharray="3 3"
                  strokeWidth={1}
                />
                <line
                  x1={PAD_LEFT}
                  y1={PAD_TOP + PLOT_H * f}
                  x2={PAD_LEFT + PLOT_W}
                  y2={PAD_TOP + PLOT_H * f}
                  stroke="#1e293b"
                  strokeDasharray="3 3"
                  strokeWidth={1}
                />
              </React.Fragment>
            ))}
            <rect
              x={PAD_LEFT}
              y={PAD_TOP}
              width={PLOT_W}
              height={PLOT_H}
              fill={isUndercut ? "rgba(220, 38, 38, 0.08)" : "none"}
              stroke={isUndercut ? "rgba(239, 68, 68, 0.7)" : "#1e293b"}
              strokeWidth={1}
            />
            {isUndercut && (
              <g>
                <rect
                  x={SVG_W - 102}
                  y={5}
                  width={90}
                  height={16}
                  rx={3}
                  fill="rgba(127, 29, 29, 0.92)"
                  stroke={COLOR_UNDERCUT}
                  strokeWidth={1}
                />
                <text
                  x={SVG_W - 57}
                  y={16}
                  textAnchor="middle"
                  fill="#fecaca"
                  fontSize={8.5}
                  fontWeight={700}
                >
                  ! UNDERCUT
                </text>
              </g>
            )}
            <text
              x={PAD_LEFT + PLOT_W / 2}
              y={PAD_TOP + PLOT_H / 2 - 4}
              textAnchor="middle"
              fill="#64748b"
              fontSize={10.5}
              fontWeight={600}
            >
              {report
                ? "No section profile on slice plane"
                : "2D Cross-Section Standby"}
            </text>
            <text
              x={PAD_LEFT + PLOT_W / 2}
              y={PAD_TOP + PLOT_H / 2 + 12}
              textAnchor="middle"
              fill="#475569"
              fontSize={9}
            >
              {report
                ? "Adjust radius or flute angle and re-inspect"
                : "Click 'Inspect Slice' to measure relief facets"}
            </text>
            <text
              x={PAD_LEFT + PLOT_W / 2}
              y={SVG_H - 8}
              textAnchor="middle"
              fill="#475569"
              fontSize={8.5}
            >
              u (mm)
            </text>
            <text
              x={12}
              y={PAD_TOP + PLOT_H / 2}
              textAnchor="middle"
              fill="#475569"
              fontSize={8.5}
              transform={`rotate(-90 12 ${PAD_TOP + PLOT_H / 2})`}
            >
              v / Z (mm)
            </text>
          </svg>
        </div>
      );
    }

    const {
      facets,
      primaryFacet,
      apex,
      toX,
      toY,
      uTicks,
      vTicks,
      uStep,
      vStep,
      profilePointsAttr,
      fillPolygonAttr,
    } = layout;

    const landWidthVal =
      typeof report?.land_width_mm === "number" && Number.isFinite(report.land_width_mm)
        ? report.land_width_mm
        : primaryFacet && Number.isFinite(primaryFacet.width_mm)
          ? primaryFacet.width_mm
          : null;

    let landDim:
      | {
          x1: number;
          x2: number;
          yDim: number;
          yStart: number;
          yEnd: number;
          midX: number;
          label: string;
        }
      | null = null;

    if (primaryFacet && landWidthVal !== null && landWidthVal > 0) {
      const x1 = toX(primaryFacet.p_start[0]);
      const x2 = toX(primaryFacet.p_end[0]);
      const yStart = toY(primaryFacet.p_start[1]);
      const yEnd = toY(primaryFacet.p_end[1]);
      const topFacetY = Math.min(yStart, yEnd);
      const yDim = clamp(topFacetY - 18, PAD_TOP + 13, PAD_TOP + PLOT_H - 14);
      landDim = {
        x1,
        x2,
        yDim,
        yStart,
        yEnd,
        midX: 0.5 * (x1 + x2),
        label: `L=${landWidthVal.toFixed(2)} mm`,
      };
    }

    return (
      <div
        style={{
          background: "#0b1120",
          border: `1px solid ${isUndercut ? COLOR_UNDERCUT : "#334155"}`,
          borderRadius: 6,
          overflow: "hidden",
        }}
      >
        <svg
          viewBox={`0 0 ${SVG_W} ${SVG_H}`}
          width="100%"
          role="img"
          aria-label="2D Edge Cross-Section Viewer"
          style={{ display: "block" }}
        >
          <defs>
            <clipPath id={clipId}>
              <rect x={PAD_LEFT} y={PAD_TOP} width={PLOT_W} height={PLOT_H} />
            </clipPath>
          </defs>

          {/* Canvas background */}
          <rect x={0} y={0} width={SVG_W} height={SVG_H} fill="#0b1120" />

          {/* Top Legend Strip */}
          <g fontSize={8.5} fontWeight={600}>
            <circle cx={14} cy={13} r={3} fill={COLOR_PRIMARY} />
            <text x={20} y={16} fill="#cbd5e1">
              Primary
            </text>
            <circle cx={66} cy={13} r={3} fill={COLOR_SECONDARY} />
            <text x={72} y={16} fill="#cbd5e1">
              Secondary
            </text>
            <circle cx={130} cy={13} r={3} fill={COLOR_APEX} />
            <text x={136} y={16} fill="#cbd5e1">
              Apex
            </text>
            <text
              x={172}
              y={16}
              fill="#64748b"
              fontFamily="ui-monospace, SFMono-Regular, Menlo, monospace"
              fontSize={8}
            >
              1:1
            </text>

            {/* Status / Undercut Badge */}
            {isUndercut ? (
              <g>
                <rect
                  x={SVG_W - 102}
                  y={5}
                  width={90}
                  height={16}
                  rx={3}
                  fill="rgba(127, 29, 29, 0.92)"
                  stroke={COLOR_UNDERCUT}
                  strokeWidth={1}
                />
                <text
                  x={SVG_W - 57}
                  y={16}
                  textAnchor="middle"
                  fill="#fecaca"
                  fontSize={8.5}
                  fontWeight={700}
                >
                  ! UNDERCUT
                </text>
              </g>
            ) : (
              <g>
                <rect
                  x={SVG_W - 58}
                  y={5}
                  width={46}
                  height={16}
                  rx={3}
                  fill="rgba(6, 78, 59, 0.85)"
                  stroke={COLOR_SECONDARY}
                  strokeWidth={1}
                />
                <text
                  x={SVG_W - 35}
                  y={16}
                  textAnchor="middle"
                  fill="#a7f3d0"
                  fontSize={8.5}
                  fontWeight={700}
                >
                  PASS
                </text>
              </g>
            )}
          </g>

          {/* Clipped Plot Interior */}
          <g clipPath={`url(#${clipId})`}>
            {/* Red hazard wash when undercut detected */}
            {isUndercut && (
              <rect
                x={PAD_LEFT}
                y={PAD_TOP}
                width={PLOT_W}
                height={PLOT_H}
                fill="rgba(220, 38, 38, 0.08)"
              />
            )}

            {/* Coordinate Grid Lines */}
            {uTicks.map((u) => {
              const x = toX(u);
              return (
                <line
                  key={`ug-${u}`}
                  x1={x}
                  y1={PAD_TOP}
                  x2={x}
                  y2={PAD_TOP + PLOT_H}
                  stroke="#1e293b"
                  strokeDasharray="2 3"
                  strokeWidth={1}
                />
              );
            })}
            {vTicks.map((v) => {
              const y = toY(v);
              return (
                <line
                  key={`vg-${v}`}
                  x1={PAD_LEFT}
                  y1={y}
                  x2={PAD_LEFT + PLOT_W}
                  y2={y}
                  stroke="#1e293b"
                  strokeDasharray="2 3"
                  strokeWidth={1}
                />
              );
            })}

            {/* 0-deg Datum Reference Line through Cutting-Edge Apex */}
            {apex && (
              <line
                x1={PAD_LEFT}
                y1={toY(apex[1])}
                x2={PAD_LEFT + PLOT_W}
                y2={toY(apex[1])}
                stroke="#475569"
                strokeDasharray="4 3"
                strokeWidth={1}
              />
            )}

            {/* Shaded Material Body Fill */}
            {fillPolygonAttr && (
              <polygon
                points={fillPolygonAttr}
                fill={
                  isUndercut
                    ? "rgba(239, 68, 68, 0.10)"
                    : "rgba(148, 163, 184, 0.12)"
                }
              />
            )}

            {/* Base 2D Section Polyline */}
            {profilePointsAttr && (
              <polyline
                points={profilePointsAttr}
                fill="none"
                stroke="#cbd5e1"
                strokeWidth={1.6}
                strokeLinejoin="round"
                strokeLinecap="round"
              />
            )}

            {/* Color-Coded Ground Relief Facets */}
            {facets.map((facet, idx) => {
              const x1 = toX(facet.p_start[0]);
              const y1 = toY(facet.p_start[1]);
              const x2 = toX(facet.p_end[0]);
              const y2 = toY(facet.p_end[1]);
              const stroke = facetColor(facet.kind);
              const midX = clamp(0.5 * (x1 + x2), PAD_LEFT + 28, PAD_LEFT + PLOT_W - 28);
              const baseMidY = 0.5 * (y1 + y2) + 14;
              const prevFacet = idx > 0 ? facets[idx - 1] : null;
              const prevMidX = prevFacet
                ? clamp(
                    0.5 * (toX(prevFacet.p_start[0]) + toX(prevFacet.p_end[0])),
                    PAD_LEFT + 28,
                    PAD_LEFT + PLOT_W - 28,
                  )
                : null;
              const staggerY =
                prevMidX !== null && Math.abs(midX - prevMidX) < 46 ? 14 : 0;
              const midY = clamp(baseMidY + staggerY, PAD_TOP + 14, PAD_TOP + PLOT_H - 6);
              const prefix =
                facet.kind === "primary"
                  ? "1°"
                  : facet.kind === "secondary"
                    ? "2°"
                    : "F";
              const label = `${prefix} ${facet.angle_deg.toFixed(1)}°`;

              return (
                <g key={`${facet.kind}-${idx}`}>
                  <line
                    x1={x1}
                    y1={y1}
                    x2={x2}
                    y2={y2}
                    stroke={stroke}
                    strokeWidth={3.2}
                    strokeLinecap="round"
                  />
                  <circle cx={x1} cy={y1} r={2.2} fill={stroke} />
                  <circle cx={x2} cy={y2} r={2.2} fill={stroke} />
                  <rect
                    x={midX - 21}
                    y={midY - 8.5}
                    width={42}
                    height={12}
                    rx={3}
                    fill="rgba(15, 23, 42, 0.88)"
                    stroke={stroke}
                    strokeWidth={0.75}
                  />
                  <text
                    x={midX}
                    y={midY + 0.5}
                    textAnchor="middle"
                    fill={stroke}
                    fontSize={8}
                    fontWeight={700}
                    fontFamily="ui-monospace, SFMono-Regular, Menlo, monospace"
                  >
                    {label}
                  </text>
                </g>
              );
            })}

            {/* Land-Width Dimension Indicator Bar */}
            {landDim && (
              <g>
                {/* Witness extension lines */}
                <line
                  x1={landDim.x1}
                  y1={landDim.yStart - 3}
                  x2={landDim.x1}
                  y2={landDim.yDim - 3}
                  stroke={COLOR_PRIMARY}
                  strokeOpacity={0.55}
                  strokeWidth={0.85}
                  strokeDasharray="2 2"
                />
                <line
                  x1={landDim.x2}
                  y1={landDim.yEnd - 3}
                  x2={landDim.x2}
                  y2={landDim.yDim - 3}
                  stroke={COLOR_PRIMARY}
                  strokeOpacity={0.55}
                  strokeWidth={0.85}
                  strokeDasharray="2 2"
                />
                {/* Dimension bar + end ticks */}
                <line
                  x1={landDim.x1}
                  y1={landDim.yDim}
                  x2={landDim.x2}
                  y2={landDim.yDim}
                  stroke="#22d3ee"
                  strokeWidth={1.2}
                />
                <line
                  x1={landDim.x1}
                  y1={landDim.yDim - 3.5}
                  x2={landDim.x1}
                  y2={landDim.yDim + 3.5}
                  stroke="#22d3ee"
                  strokeWidth={1.2}
                />
                <line
                  x1={landDim.x2}
                  y1={landDim.yDim - 3.5}
                  x2={landDim.x2}
                  y2={landDim.yDim + 3.5}
                  stroke="#22d3ee"
                  strokeWidth={1.2}
                />
                <text
                  x={clamp(landDim.midX, PAD_LEFT + 34, PAD_LEFT + PLOT_W - 34)}
                  y={landDim.yDim - 4}
                  textAnchor="middle"
                  fill="#67e8f9"
                  fontSize={8}
                  fontWeight={700}
                  fontFamily="ui-monospace, SFMono-Regular, Menlo, monospace"
                >
                  {landDim.label}
                </text>
              </g>
            )}

            {/* Cutting-Edge Apex Marker */}
            {apex && (() => {
              const ax = toX(apex[0]);
              const ay = toY(apex[1]);
              const labelX = ax + 8 < PAD_LEFT + PLOT_W - 32 ? ax + 8 : ax - 36;
              const labelY = clamp(ay + 12, PAD_TOP + 12, PAD_TOP + PLOT_H - 6);
              return (
                <g>
                  <line
                    x1={ax - 6}
                    y1={ay}
                    x2={ax + 6}
                    y2={ay}
                    stroke={COLOR_APEX}
                    strokeWidth={1}
                  />
                  <line
                    x1={ax}
                    y1={ay - 6}
                    x2={ax}
                    y2={ay + 6}
                    stroke={COLOR_APEX}
                    strokeWidth={1}
                  />
                  <circle
                    cx={ax}
                    cy={ay}
                    r={4}
                    fill="none"
                    stroke={COLOR_APEX}
                    strokeWidth={1.4}
                  />
                  <circle cx={ax} cy={ay} r={1.8} fill="#ffffff" />
                  <text
                    x={labelX}
                    y={labelY}
                    fill="#fbbf24"
                    fontSize={7.5}
                    fontWeight={700}
                    fontFamily="ui-monospace, SFMono-Regular, Menlo, monospace"
                  >
                    APEX
                  </text>
                </g>
              );
            })()}
          </g>

          {/* Plot Frame */}
          <rect
            x={PAD_LEFT}
            y={PAD_TOP}
            width={PLOT_W}
            height={PLOT_H}
            fill="none"
            stroke={isUndercut ? "rgba(239, 68, 68, 0.7)" : "#334155"}
            strokeWidth={1}
          />

          {/* Bottom Axis Ticks (u mm) */}
          {uTicks.map((u) => {
            const x = toX(u);
            if (x < PAD_LEFT - 1 || x > PAD_LEFT + PLOT_W + 1) return null;
            return (
              <g key={`ut-${u}`}>
                <line
                  x1={x}
                  y1={PAD_TOP + PLOT_H}
                  x2={x}
                  y2={PAD_TOP + PLOT_H + 3.5}
                  stroke="#64748b"
                  strokeWidth={1}
                />
                <text
                  x={x}
                  y={PAD_TOP + PLOT_H + 12}
                  textAnchor="middle"
                  fill="#94a3b8"
                  fontSize={8}
                  fontFamily="ui-monospace, SFMono-Regular, Menlo, monospace"
                >
                  {formatTick(u, uStep)}
                </text>
              </g>
            );
          })}

          {/* Left Axis Ticks (v / Z mm) */}
          {vTicks.map((v) => {
            const y = toY(v);
            if (y < PAD_TOP - 1 || y > PAD_TOP + PLOT_H + 1) return null;
            return (
              <g key={`vt-${v}`}>
                <line
                  x1={PAD_LEFT - 3.5}
                  y1={y}
                  x2={PAD_LEFT}
                  y2={y}
                  stroke="#64748b"
                  strokeWidth={1}
                />
                <text
                  x={PAD_LEFT - 6}
                  y={y + 2.8}
                  textAnchor="end"
                  fill="#94a3b8"
                  fontSize={8}
                  fontFamily="ui-monospace, SFMono-Regular, Menlo, monospace"
                >
                  {formatTick(v, vStep)}
                </text>
              </g>
            );
          })}

          {/* Axis Titles */}
          <text
            x={PAD_LEFT + PLOT_W / 2}
            y={SVG_H - 6}
            textAnchor="middle"
            fill="#94a3b8"
            fontSize={8.5}
            fontWeight={600}
          >
            u (mm) — Trailing Tangent
          </text>
          <text
            x={11}
            y={PAD_TOP + PLOT_H / 2}
            textAnchor="middle"
            fill="#94a3b8"
            fontSize={8.5}
            fontWeight={600}
            transform={`rotate(-90 11 ${PAD_TOP + PLOT_H / 2})`}
          >
            v / Z (mm)
          </text>
        </svg>
      </div>
    );
  },
);
CrossSectionView.displayName = "CrossSectionView";
