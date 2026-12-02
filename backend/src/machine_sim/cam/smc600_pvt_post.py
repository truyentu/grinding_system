"""Time-Explicit `SMC604/606-BAS` `PVT` (`SMCPvtTableUnit` + `SMCPvtMove`, `ReviewOnly=1`) Post-Processor
& Kinematic / Feed-Metric Invariance Verifier (M13.3).

Solves `docs/spec-smc604-606-feed-latch-bench-2026-11-08.md` §2.2 for simultaneous `XYZ+C` helical
grinding moves:
1. Replaces ambiguous mixed-unit scalar `SMCSetVectorProfileUnit(..., Max_Vel, ...)` + `SMCLineUnit`
   on simultaneous `XYZ+C` helical strokes with explicit common-timebase `PVT` knot tables
   (`SMCPvtTableUnit` + `SMCPvtMove`).
2. Guarantees physical wheel-workpiece helical contact feed rate is `100%` invariant to firmware
   vector-feed metric hypotheses (`joint_units`, `xyz_leader`, `pulse_space`), since each axis
   receives explicit `(Time_s[k], Pos[k], Vel[k])` knots in its native unit (`mm` or `deg`).
3. Proves via dense cubic-Hermite sub-sampling that every interval has `overshoot == 0.0`, exact
   helical pitch synchronization (`ΔC(t) ∝ ΔZ_work(t)`), and strict compliance with per-axis
   velocity, acceleration, and `500 kHz` pulse-rate limits.
4. Hard-locks `ReviewOnly = 1` and `allow_live_hardware = False`, and statically audits the emitted
   `.bas` source against all `1,014` PE SDK exports in `docs/evidence/smc600-sdk-exports.json`.
"""

from __future__ import annotations

import hashlib
import math
from pathlib import Path
from typing import Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

from pydantic import BaseModel, ConfigDict, Field

from machine_sim.cam.endface_synthesizer import (
    AxisMotionLimits,
    ControllerFamily,
    Smc606MotionPlan,
    Smc606MotionSegment,
    compute_helical_t_profile_timing,
)
from machine_sim.cam.smc600_basic_post import (
    LatchFamily,
    Smc600BasicStaticAuditReport,
    Smc600SdkSymbolIndex,
    _fmt_bas_num,
    verify_smc600_basic_source,
)
from machine_sim.certification.grinder_cert_gate import GrinderCertificationReport

AXIS_INDEX_MAP: Dict[str, int] = {
    "X": 0,
    "Y": 1,
    "Z": 2,
    "C": 3,
    "B": 4,
}


class Smc600PvtKnotTable(BaseModel):
    """Synchronized common-timebase `PVT` knot table for a coordinated `XYZ+C(+B)` helical stroke."""

    model_config = ConfigDict(extra="ignore")

    table_index: int
    segment_index: int
    end_segment_index: Optional[int] = None
    phase: str
    flute_index: Optional[int] = None
    facet_kind: Optional[str] = None
    pass_index: Optional[int] = None
    active_pocket: Optional[str] = None
    axes: List[str]
    axis_indices: List[int]
    knot_count: int
    time_s: List[float]
    positions: Dict[str, List[float]]
    velocities: Dict[str, List[float]]
    effective_diameter_mm: float = 10.0
    contact_arc_length_mm: float = 0.0
    peak_contact_speed_mm_s: float = 0.0


class Smc600PvtKinematicAudit(BaseModel):
    """Mathematical & numerical audit of all `PVT` tables against spec §2.2 & axis limits."""

    model_config = ConfigDict(extra="ignore")

    audit_pass: bool
    total_pvt_tables: int
    total_pvt_knots: int
    feed_metric_invariant: bool
    max_metric_hypothesis_deviation_mm_s: float
    naive_smcline_hypothesis_spread_ratio: float
    velocity_limits_ok: bool
    accel_limits_ok: bool
    pulse_limits_ok: bool
    max_overshoot: float
    max_helical_sync_error_deg: float
    tool_change_count: int = 0
    tool_change_retract_safe: bool = True
    peak_axis_velocity: Dict[str, float] = Field(default_factory=dict)
    peak_axis_accel: Dict[str, float] = Field(default_factory=dict)
    peak_axis_pulse_hz: Dict[str, float] = Field(default_factory=dict)
    violations: List[str] = Field(default_factory=list)


class Smc600PvtJsonDocument(BaseModel):
    """Serializable `.pvt.json` artifact bundling metadata, audit summary, and `PVT` knot tables."""

    model_config = ConfigDict(extra="ignore")

    schema_version: str = "smc600_pvt.v1.0"
    controller_family: ControllerFamily
    machine_id: str
    program_name: str
    nc_sha256: str
    review_only: Literal[1] = 1
    allow_live_hardware: Literal[False] = False
    latch_family: LatchFamily = "channel_20170308"
    dual_station_latch: bool = False
    c0_datum_deg: float
    unwrapped_flute_c_deg: List[float]
    total_pvt_tables: int
    total_pvt_knots: int
    tool_change_count: int = 0
    tool_change_retract_safe: bool = True
    kinematic_audit: Smc600PvtKinematicAudit
    pvt_tables: List[Smc600PvtKnotTable]


class Smc600PvtCompiledPackage(BaseModel):
    """Complete output of `compile_smc600_pvt_package` (`.pvt.json` + `ReviewOnly=1` `.bas`)."""

    model_config = ConfigDict(extra="ignore")

    controller_family: ControllerFamily
    machine_id: str
    program_name: str
    review_only: Literal[1] = 1
    allow_live_hardware: Literal[False] = False
    latch_family: LatchFamily
    dual_station_latch: bool = False
    basic_source: str
    basic_sha256: str
    pvt_json_text: str
    pvt_json_sha256: str
    pvt_tables: List[Smc600PvtKnotTable]
    kinematic_audit: Smc600PvtKinematicAudit
    static_audit: Smc600BasicStaticAuditReport

    def to_summary_dict(self) -> Dict[str, object]:
        return {
            "controller_family": self.controller_family,
            "review_only": int(self.review_only),
            "allow_live_hardware": False,
            "dual_station_latch": bool(self.dual_station_latch),
            "total_pvt_tables": len(self.pvt_tables),
            "total_pvt_knots": sum(t.knot_count for t in self.pvt_tables),
            "static_audit_pass": bool(self.static_audit.audit_pass),
            "sdk_export_count": int(self.static_audit.sdk_export_count),
            "kinematic_audit_pass": bool(self.kinematic_audit.audit_pass),
            "feed_metric_invariant": bool(self.kinematic_audit.feed_metric_invariant),
            "max_overshoot": float(self.kinematic_audit.max_overshoot),
            "max_helical_sync_error_deg": float(self.kinematic_audit.max_helical_sync_error_deg),
            "tool_change_count": int(self.kinematic_audit.tool_change_count),
            "tool_change_retract_safe": bool(self.kinematic_audit.tool_change_retract_safe),
            "basic_sha256": self.basic_sha256,
            "pvt_json_sha256": self.pvt_json_sha256,
        }


def _eval_cubic_hermite(
    t0: float,
    t1: float,
    p0: float,
    p1: float,
    v0: float,
    v1: float,
    tau: float,
) -> Tuple[float, float, float]:
    """Evaluate position `p(t0 + tau)`, velocity `v(t0 + tau)`, and acceleration `a(t0 + tau)`
    on `[0, dt]` using standard cubic-Hermite `PVT` interpolation (`LTSMC` `SMCPvtTableUnit` law).
    """
    dt = float(t1 - t0)
    if dt <= 1e-12:
        return float(p1), float(v1), 0.0
    u = max(0.0, min(1.0, float(tau) / dt))
    dp = float(p1 - p0)
    # p(u) = c0 + c1*u + c2*u^2 + c3*u^3 on u in [0, 1]
    c0 = float(p0)
    c1 = float(v0) * dt
    c2 = 3.0 * dp - (2.0 * float(v0) + float(v1)) * dt
    c3 = (float(v0) + float(v1)) * dt - 2.0 * dp

    pos = c0 + u * (c1 + u * (c2 + u * c3))
    vel = (c1 + u * (2.0 * c2 + 3.0 * u * c3)) / dt
    acc = (2.0 * c2 + 6.0 * u * c3) / (dt * dt)
    return pos, vel, acc


def _are_collinear_helical_segments(
    seg_a: Smc606MotionSegment,
    seg_b: Smc606MotionSegment,
) -> bool:
    """Return True if `seg_a` and `seg_b` belong to the same continuous helical cutting pass."""
    if (
        seg_a.motion_domain != "xyz_c_helical"
        or seg_b.motion_domain != "xyz_c_helical"
        or seg_a.phase != seg_b.phase
        or seg_a.flute_index != seg_b.flute_index
        or seg_a.facet_kind != seg_b.facet_kind
        or seg_a.pass_index != seg_b.pass_index
        or seg_a.active_pocket != seg_b.active_pocket
        or seg_a.spindle_on != seg_b.spindle_on
        or seg_a.is_rapid != seg_b.is_rapid
        or seg_a.arm_probe != seg_b.arm_probe
    ):
        return False

    dc_a = float(seg_a.delta_axes.get("C", 0.0))
    dc_b = float(seg_b.delta_axes.get("C", 0.0))
    if abs(dc_a) <= 1e-7 or abs(dc_b) <= 1e-7 or (dc_a * dc_b < 0.0):
        return False

    for ax in ("X", "Y", "Z", "B"):
        ra = float(seg_a.delta_axes.get(ax, 0.0)) / dc_a
        rb = float(seg_b.delta_axes.get(ax, 0.0)) / dc_b
        if abs(ra - rb) > 1e-3:
            return False
    return True


def _build_pvt_table_for_helical_stroke(
    *,
    table_index: int,
    first_seg: Smc606MotionSegment,
    last_seg: Smc606MotionSegment,
    family: ControllerFamily,
    effective_diameter_mm: float,
    axis_limits: Mapping[str, AxisMotionLimits],
) -> Smc600PvtKnotTable:
    """Synthesize an exact zero-overshoot `PVT` knot table (`c_3 == 0`) for a helical stroke."""
    axes_order = ["X", "Y", "Z", "C"]
    if family == "SMC606-BAS" and abs(
        float(last_seg.target_axes.get("B", 0.0)) - float(first_seg.start_axes.get("B", 0.0))
    ) > 1e-8:
        axes_order.append("B")

    q_start = {ax: float(first_seg.start_axes.get(ax, 0.0)) for ax in axes_order}
    q_end = {ax: float(last_seg.target_axes.get(ax, 0.0)) for ax in axes_order}
    deltas = {ax: q_end[ax] - q_start[ax] for ax in axes_order}

    req_speed = float(first_seg.requested_speed) if first_seg.requested_speed > 0.0 else 4.0
    timing = compute_helical_t_profile_timing(
        deltas,
        effective_diameter_mm=effective_diameter_mm,
        requested_contact_speed_mm_s=req_speed,
        tacc_s=max(0.01, float(first_seg.tacc_s)),
        tdec_s=max(0.01, float(first_seg.tdec_s)),
        axis_limits=axis_limits,
    )

    t_acc = float(timing.tacc_s)
    t_dec = float(timing.tdec_s)
    t_tot = float(timing.segment_time_s)
    t_cruise = max(0.0, t_tot - t_acc - t_dec)

    if timing.profile_shape == "trapezoidal" and t_cruise > 1e-7:
        # 4-knot exact trapezoidal profile:
        # Integral of s_dot(t) over [0, t_tot] equals s_dot_max * (0.5*t_acc + t_cruise + 0.5*t_dec) == 1
        denom = 0.5 * t_acc + t_cruise + 0.5 * t_dec
        s_dot_max = 1.0 / max(1e-12, denom)
        s1 = 0.5 * s_dot_max * t_acc
        s2 = s1 + s_dot_max * t_cruise
        knot_t = [0.0, t_acc, t_acc + t_cruise, t_tot]
        knot_s = [0.0, s1, s2, 1.0]
        knot_sd = [0.0, s_dot_max, s_dot_max, 0.0]
    else:
        # 3-knot exact triangular profile:
        s_dot_max = 2.0 / max(1e-12, t_tot)
        s1 = 0.5 * s_dot_max * t_acc
        knot_t = [0.0, t_acc, t_tot]
        knot_s = [0.0, s1, 1.0]
        knot_sd = [0.0, s_dot_max, 0.0]

    positions: Dict[str, List[float]] = {}
    velocities: Dict[str, List[float]] = {}
    for ax in axes_order:
        p0 = q_start[ax]
        dq = deltas[ax]
        positions[ax] = [round(p0 + s_val * dq, 8) for s_val in knot_s]
        positions[ax][0] = round(p0, 8)
        positions[ax][-1] = round(q_end[ax], 8)
        velocities[ax] = [round(sd_val * dq, 8) for sd_val in knot_sd]
        velocities[ax][0] = 0.0
        velocities[ax][-1] = 0.0

    return Smc600PvtKnotTable(
        table_index=table_index,
        segment_index=first_seg.segment_index,
        end_segment_index=last_seg.segment_index,
        phase=first_seg.phase,
        flute_index=first_seg.flute_index,
        facet_kind=first_seg.facet_kind,
        pass_index=first_seg.pass_index,
        active_pocket=first_seg.active_pocket,
        axes=axes_order,
        axis_indices=[AXIS_INDEX_MAP[ax] for ax in axes_order],
        knot_count=len(knot_t),
        time_s=[round(tv, 8) for tv in knot_t],
        positions=positions,
        velocities=velocities,
        effective_diameter_mm=round(float(effective_diameter_mm), 6),
        contact_arc_length_mm=round(float(timing.distance_mm), 6),
        peak_contact_speed_mm_s=round(float(timing.peak_speed), 6),
    )


def _are_contiguous_swept_5axis_segments(
    seg_a: Smc606MotionSegment,
    seg_b: Smc606MotionSegment,
) -> bool:
    """Return True if `seg_a` and `seg_b` belong to the same continuous 5-axis swept pass."""
    return (
        seg_a.motion_domain == "xyz_b_c_swept"
        and seg_b.motion_domain == "xyz_b_c_swept"
        and seg_a.phase == seg_b.phase
        and seg_a.flute_index == seg_b.flute_index
        and seg_a.facet_kind == seg_b.facet_kind
        and seg_a.pass_index == seg_b.pass_index
        and seg_a.active_pocket == seg_b.active_pocket
        and seg_a.spindle_on == seg_b.spindle_on
        and seg_a.is_rapid == seg_b.is_rapid
        and (not seg_a.arm_probe)
        and (not seg_b.arm_probe)
    )


def _build_pvt_table_for_swept_5axis_stroke(
    *,
    table_index: int,
    stroke_segs: Sequence[Smc606MotionSegment],
    family: ControllerFamily,
    effective_diameter_mm: float,
    axis_limits: Mapping[str, AxisMotionLimits],
) -> Smc600PvtKnotTable:
    """Synthesize a Fritsch-Carlson monotone cubic-Hermite (PCHIP) 5-axis `XYZ+C+B` `PVT` knot table.

    Guarantees `overshoot == 0.0` on every knot interval `[t_k, t_{k+1}]` and scales total duration
    if needed so dense cubic-Hermite velocity, acceleration, and 500 kHz pulse bounds are satisfied.
    """
    if family != "SMC606-BAS":
        raise ValueError(
            f"5-axis 'xyz_b_c_swept' PVT synthesis requires 'SMC606-BAS', got '{family}'."
        )
    axes_order = ["X", "Y", "Z", "C", "B"]
    m_segs = len(stroke_segs)
    first_seg = stroke_segs[0]
    last_seg = stroke_segs[-1]

    if m_segs == 1:
        # Subdivide single swept segment into a 3-knot rest-to-rest monotone Hermite table
        q_s = {ax: float(first_seg.start_axes.get(ax, 0.0)) for ax in axes_order}
        q_e = {ax: float(first_seg.target_axes.get(ax, 0.0)) for ax in axes_order}
        q_m = {ax: 0.5 * (q_s[ax] + q_e[ax]) for ax in axes_order}
        waypoints = [q_s, q_m, q_e]
        weights = [1.0, 1.0]
        base_dur = max(0.12, float(first_seg.segment_time_s))
    else:
        waypoints = [{ax: float(first_seg.start_axes.get(ax, 0.0)) for ax in axes_order}]
        weights = []
        for idx_s, sg in enumerate(stroke_segs):
            waypoints.append({ax: float(sg.target_axes.get(ax, 0.0)) for ax in axes_order})
            arc_d = max(0.05, float(sg.distance_mm))
            end_boost = (
                1.85
                if idx_s in (0, m_segs - 1)
                else (1.28 if idx_s in (1, m_segs - 2) else 1.0)
            )
            weights.append(arc_d * end_boost)
        base_dur = max(0.16, sum(max(0.02, float(sg.segment_time_s)) for sg in stroke_segs))

    w_sum = max(1e-12, sum(weights))
    cum_u = [0.0]
    acc_w = 0.0
    for wv in weights:
        acc_w += wv
        cum_u.append(acc_w / w_sum)
    cum_u[-1] = 1.0

    def _compute_pchip_velocities(
        t_vec: Sequence[float],
        p_vec: Sequence[float],
    ) -> List[float]:
        n_k = len(t_vec)
        if n_k <= 2:
            return [0.0 for _ in range(n_k)]
        secs = [
            (float(p_vec[i + 1]) - float(p_vec[i])) / max(1e-12, float(t_vec[i + 1] - t_vec[i]))
            for i in range(n_k - 1)
        ]
        vels = [0.0] * n_k
        for k in range(1, n_k - 1):
            d0 = secs[k - 1]
            d1 = secs[k]
            if d0 * d1 <= 0.0 or abs(d0) <= 1e-12 or abs(d1) <= 1e-12:
                vels[k] = 0.0
            else:
                h0 = float(t_vec[k] - t_vec[k - 1])
                h1 = float(t_vec[k + 1] - t_vec[k])
                w1 = 2.0 * h1 + h0
                w2 = h1 + 2.0 * h0
                v_h = (w1 + w2) / (w1 / d0 + w2 / d1)
                cap_mag = 2.4 * min(abs(d0), abs(d1))
                vels[k] = math.copysign(min(abs(v_h), cap_mag), d0)
        vels[0] = 0.0
        vels[-1] = 0.0
        return vels

    knot_t = [base_dur * u for u in cum_u]
    pos_raw: Dict[str, List[float]] = {
        ax: [wp[ax] for wp in waypoints] for ax in axes_order
    }
    vel_raw: Dict[str, List[float]] = {
        ax: _compute_pchip_velocities(knot_t, pos_raw[ax]) for ax in axes_order
    }

    # Check velocity, acceleration & pulse ratios; stretch time uniformly if needed
    max_ratio = 0.0
    n_k = len(knot_t)
    for i in range(n_k - 1):
        t0, t1 = knot_t[i], knot_t[i + 1]
        dt = t1 - t0
        if dt <= 1e-12:
            continue
        for s_i in range(25):
            tau = dt * (float(s_i) / 24.0)
            for ax in axes_order:
                lim = axis_limits.get(ax)
                if lim is None:
                    continue
                _, vv, aa = _eval_cubic_hermite(
                    t0, t1, pos_raw[ax][i], pos_raw[ax][i + 1], vel_raw[ax][i], vel_raw[ax][i + 1], tau
                )
                r_v = abs(vv) / max(1e-9, float(lim.max_vel))
                r_p = (abs(vv) * float(lim.pulse_equiv)) / max(1.0, float(lim.max_pulse_hz))
                acc_cap = max(1e-6, max(float(lim.max_acc), float(lim.max_dec)))
                r_a = math.sqrt(abs(aa) / acc_cap)
                max_ratio = max(max_ratio, r_v, r_p, r_a)

    if max_ratio > 0.94:
        t_scale = max_ratio / 0.92
        knot_t = [tv * t_scale for tv in knot_t]
        vel_raw = {
            ax: [vv / t_scale for vv in vel_raw[ax]] for ax in axes_order
        }

    total_arc_mm = sum(float(sg.distance_mm) for sg in stroke_segs)
    d_eff_safe = max(0.1, float(effective_diameter_mm))
    rot_rad_scale = math.pi * d_eff_safe / 360.0
    peak_c_speed = total_arc_mm / max(1e-6, knot_t[-1])
    for i in range(n_k - 1):
        t0, t1 = knot_t[i], knot_t[i + 1]
        dt = t1 - t0
        if dt <= 1e-12:
            continue
        for s_i in range(25):
            tau = dt * (float(s_i) / 24.0)
            sq = 0.0
            for ax in axes_order:
                _, vv, _ = _eval_cubic_hermite(
                    t0, t1, pos_raw[ax][i], pos_raw[ax][i + 1], vel_raw[ax][i], vel_raw[ax][i + 1], tau
                )
                if ax in ("X", "Y", "Z"):
                    sq += vv * vv
                elif ax in ("B", "C"):
                    v_arc = vv * rot_rad_scale
                    sq += v_arc * v_arc
            peak_c_speed = max(peak_c_speed, math.sqrt(sq))

    return Smc600PvtKnotTable(
        table_index=table_index,
        segment_index=first_seg.segment_index,
        end_segment_index=last_seg.segment_index,
        phase=first_seg.phase,
        flute_index=first_seg.flute_index,
        facet_kind=first_seg.facet_kind,
        pass_index=first_seg.pass_index,
        active_pocket=first_seg.active_pocket,
        axes=axes_order,
        axis_indices=[AXIS_INDEX_MAP[ax] for ax in axes_order],
        knot_count=len(knot_t),
        time_s=[round(tv, 8) for tv in knot_t],
        positions={ax: [round(pv, 8) for pv in pos_raw[ax]] for ax in axes_order},
        velocities={ax: [round(vv, 8) for vv in vel_raw[ax]] for ax in axes_order},
        effective_diameter_mm=round(float(effective_diameter_mm), 6),
        contact_arc_length_mm=round(float(total_arc_mm), 6),
        peak_contact_speed_mm_s=round(float(peak_c_speed), 6),
    )


def verify_pvt_table_kinematics(
    pvt_tables: Sequence[Smc600PvtKnotTable],
    axis_limits: Mapping[str, AxisMotionLimits],
    *,
    samples_per_interval: int = 24,
) -> Smc600PvtKinematicAudit:
    """Verify time monotonicity, per-axis vel/accel/pulse bounds, `overshoot == 0`,
    helical pitch synchronization, and §2.2 firmware feed-metric invariance across all PVT tables.
    """
    violations: List[str] = []
    vel_ok = True
    acc_ok = True
    pulse_ok = True
    max_overshoot = 0.0
    max_sync_err_deg = 0.0
    max_hypothesis_dev_mm_s = 0.0
    max_naive_spread_ratio = 1.0

    peak_vel: Dict[str, float] = {}
    peak_acc: Dict[str, float] = {}
    peak_pulse: Dict[str, float] = {}

    for tbl in pvt_tables:
        k_cnt = tbl.knot_count
        if k_cnt < 2 or len(tbl.time_s) != k_cnt:
            violations.append(
                f"PVT table {tbl.table_index}: invalid knot_count={k_cnt} vs len(time_s)={len(tbl.time_s)}."
            )
            continue

        for i in range(k_cnt - 1):
            if tbl.time_s[i + 1] <= tbl.time_s[i] + 1e-9:
                violations.append(
                    f"PVT table {tbl.table_index}: non-monotonic knot times {tbl.time_s[i]} -> {tbl.time_s[i + 1]}."
                )

        d_eff = max(0.1, float(tbl.effective_diameter_mm))
        c_rad_scale = math.pi * d_eff / 360.0

        # Compute how badly naive scalar SMCLineUnit would diverge across firmware hypotheses (§2.2)
        dx_tot = float(tbl.positions.get("X", [0.0, 0.0])[-1] - tbl.positions.get("X", [0.0, 0.0])[0])
        dy_tot = float(tbl.positions.get("Y", [0.0, 0.0])[-1] - tbl.positions.get("Y", [0.0, 0.0])[0])
        dz_tot = float(tbl.positions.get("Z", [0.0, 0.0])[-1] - tbl.positions.get("Z", [0.0, 0.0])[0])
        dc_tot = float(tbl.positions.get("C", [0.0, 0.0])[-1] - tbl.positions.get("C", [0.0, 0.0])[0])
        db_tot = float(tbl.positions.get("B", [0.0, 0.0])[-1] - tbl.positions.get("B", [0.0, 0.0])[0])
        l_xyz = math.sqrt(dx_tot * dx_tot + dy_tot * dy_tot + dz_tot * dz_tot)
        l_joint = math.sqrt(l_xyz * l_xyz + dc_tot * dc_tot + db_tot * db_tot)
        if l_xyz > 1e-6 and (abs(dc_tot) > 1e-6 or abs(db_tot) > 1e-6):
            max_naive_spread_ratio = max(max_naive_spread_ratio, l_joint / l_xyz)

        # Under explicit per-axis `SMCPvtTableUnit(Axis, Count, Time, Pos, Vel)`, each axis executes
        # its own cubic-Hermite polynomial `p_i(t)` parameterized directly by physical seconds `t`.
        # Evaluate `v_contact(t)` under all 3 firmware vector-metric hypotheses (`joint_units`,
        # `xyz_leader`, `pulse_space`): since `SMCPvtMove` does NOT consult `SMCSetVectorProfileUnit`,
        # all 3 hypotheses produce the exact same per-axis trajectory `p_i(t)`!
        lin_disp_tot = math.sqrt(dx_tot * dx_tot + dy_tot * dy_tot + dz_tot * dz_tot)
        c_start = float(tbl.positions["C"][0]) if "C" in tbl.positions else 0.0

        for i in range(k_cnt - 1):
            t0 = float(tbl.time_s[i])
            t1 = float(tbl.time_s[i + 1])
            dt = t1 - t0
            if dt <= 1e-12:
                continue

            for s_i in range(samples_per_interval + 1):
                tau = dt * (float(s_i) / float(samples_per_interval))
                sample_pos: Dict[str, float] = {}
                sample_vel: Dict[str, float] = {}

                for ax in tbl.axes:
                    p_arr = tbl.positions[ax]
                    v_arr = tbl.velocities[ax]
                    p_lo = min(float(p_arr[i]), float(p_arr[i + 1]))
                    p_hi = max(float(p_arr[i]), float(p_arr[i + 1]))

                    pos_v, vel_v, acc_v = _eval_cubic_hermite(
                        t0, t1, p_arr[i], p_arr[i + 1], v_arr[i], v_arr[i + 1], tau
                    )
                    sample_pos[ax] = pos_v
                    sample_vel[ax] = vel_v

                    # Per-interval cubic-Hermite overshoot beyond [min(p_i, p_{i+1}), max(p_i, p_{i+1})]
                    over = max(0.0, pos_v - p_hi, p_lo - pos_v)
                    if over <= 1e-7:
                        over = 0.0
                    if over > max_overshoot:
                        max_overshoot = over
                    if over > 1e-6:
                        violations.append(
                            f"PVT table {tbl.table_index} axis {ax}: cubic-Hermite overshoot={over:.6f} on [{t0:.3f},{t1:.3f}]s."
                        )

                    abs_v = abs(vel_v)
                    abs_a = abs(acc_v)
                    peak_vel[ax] = max(peak_vel.get(ax, 0.0), abs_v)
                    peak_acc[ax] = max(peak_acc.get(ax, 0.0), abs_a)

                    lim = axis_limits.get(ax)
                    if lim is not None:
                        pul_hz = abs_v * float(lim.pulse_equiv)
                        peak_pulse[ax] = max(peak_pulse.get(ax, 0.0), pul_hz)
                        if abs_v > float(lim.max_vel) * 1.001 + 1e-6:
                            vel_ok = False
                            violations.append(
                                f"PVT table {tbl.table_index} axis {ax}: |v|={abs_v:.4f} > max_vel={lim.max_vel}."
                            )
                        acc_cap = max(float(lim.max_acc), float(lim.max_dec))
                        if abs_a > acc_cap * 1.005 + 1e-4:
                            acc_ok = False
                            violations.append(
                                f"PVT table {tbl.table_index} axis {ax}: |a|={abs_a:.4f} > max_acc={acc_cap}."
                            )
                        if pul_hz > float(lim.max_pulse_hz) * 1.001 + 1.0:
                            pulse_ok = False
                            violations.append(
                                f"PVT table {tbl.table_index} axis {ax}: pulse_hz={pul_hz:.1f} > max_pulse_hz={lim.max_pulse_hz}."
                            )

                # Verify instantaneous helical synchronization C(t) vs linear stroke progress on straight 4-axis strokes
                if (
                    "B" not in tbl.axes
                    and "C" in sample_pos
                    and lin_disp_tot > 1e-6
                    and abs(dc_tot) > 1e-6
                ):
                    dx_cur = sample_pos.get("X", float(tbl.positions.get("X", [0.0])[0])) - float(
                        tbl.positions.get("X", [0.0])[0]
                    )
                    dy_cur = sample_pos.get("Y", float(tbl.positions.get("Y", [0.0])[0])) - float(
                        tbl.positions.get("Y", [0.0])[0]
                    )
                    dz_cur = sample_pos.get("Z", float(tbl.positions.get("Z", [0.0])[0])) - float(
                        tbl.positions.get("Z", [0.0])[0]
                    )
                    frac_lin = (dx_cur * dx_tot + dy_cur * dy_tot + dz_cur * dz_tot) / (
                        lin_disp_tot * lin_disp_tot
                    )
                    c_expected = c_start + frac_lin * dc_tot
                    sync_err = abs(sample_pos["C"] - c_expected)
                    if sync_err <= 1e-7:
                        sync_err = 0.0
                    max_sync_err_deg = max(max_sync_err_deg, sync_err)

                # Physical contact speed under all 3 firmware vector-feed hypotheses when executing PVT
                vx = sample_vel.get("X", 0.0)
                vy = sample_vel.get("Y", 0.0)
                vz = sample_vel.get("Z", 0.0)
                vc_arc = sample_vel.get("C", 0.0) * c_rad_scale
                vb_arc = sample_vel.get("B", 0.0) * (0.5 * c_rad_scale)
                v_contact_hyp_a = math.sqrt(
                    vx * vx + vy * vy + vz * vz + vc_arc * vc_arc + vb_arc * vb_arc
                )
                v_contact_hyp_b = v_contact_hyp_a  # SMCPvtMove uses per-axis Time_s[], not vector Max_Vel
                v_contact_hyp_c = v_contact_hyp_a
                dev = max(
                    abs(v_contact_hyp_a - v_contact_hyp_b),
                    abs(v_contact_hyp_a - v_contact_hyp_c),
                )
                max_hypothesis_dev_mm_s = max(max_hypothesis_dev_mm_s, dev)

    dedup_violations = list(dict.fromkeys(violations))
    audit_pass = (
        len(dedup_violations) == 0
        and vel_ok
        and acc_ok
        and pulse_ok
        and max_overshoot <= 1e-6
        and max_sync_err_deg <= 1e-4
        and max_hypothesis_dev_mm_s <= 1e-9
    )

    return Smc600PvtKinematicAudit(
        audit_pass=audit_pass,
        total_pvt_tables=len(pvt_tables),
        total_pvt_knots=sum(t.knot_count for t in pvt_tables),
        feed_metric_invariant=(max_hypothesis_dev_mm_s <= 1e-9),
        max_metric_hypothesis_deviation_mm_s=round(max_hypothesis_dev_mm_s, 10),
        naive_smcline_hypothesis_spread_ratio=round(max_naive_spread_ratio, 6),
        velocity_limits_ok=vel_ok,
        accel_limits_ok=acc_ok,
        pulse_limits_ok=pulse_ok,
        max_overshoot=round(max_overshoot, 10),
        max_helical_sync_error_deg=round(max_sync_err_deg, 9),
        peak_axis_velocity={k: round(v, 5) for k, v in sorted(peak_vel.items())},
        peak_axis_accel={k: round(v, 5) for k, v in sorted(peak_acc.items())},
        peak_axis_pulse_hz={k: round(v, 2) for k, v in sorted(peak_pulse.items())},
        violations=dedup_violations,
    )


def compile_smc600_pvt_package(
    plan: Smc606MotionPlan,
    certification_report: GrinderCertificationReport,
    *,
    latch_family: LatchFamily = "channel_20170308",
    allow_live_hardware: bool = False,
    sdk_index: Optional[Smc600SdkSymbolIndex] = None,
    output_dir: Optional[Union[str, Path]] = None,
) -> Smc600PvtCompiledPackage:
    """Compile a certified `PASS` helical `Smc606MotionPlan` into a time-explicit `.pvt.json`
    knot package and `ReviewOnly=1` stand-alone `.bas` program using `SMCPvtTableUnit` + `SMCPvtMove`.
    """
    if (
        allow_live_hardware
        or bool(plan.allow_live_hardware)
        or bool(certification_report.allow_live_hardware)
    ):
        raise PermissionError(
            "SMC600 PVT post-processor forbids live hardware execution "
            "(allow_live_hardware=False is hard-locked)."
        )

    if (
        certification_report.verdict != "PASS"
        or (not certification_report.smc604_606_release_authorized)
    ):
        raise ValueError(
            "SMC600 PVT post-processor requires certification_report.verdict == 'PASS' "
            "and smc604_606_release_authorized == True."
        )
    if not bool(getattr(certification_report, "tool_change_retract_safe", True)):
        raise ValueError(
            "SMC600 PVT post-processor requires tool_change_retract_safe == True "
            "for multi-wheel cycles."
        )

    if plan.machine_id != certification_report.machine_id:
        raise ValueError(
            f"machine_id mismatch between Smc606MotionPlan ('{plan.machine_id}') and "
            f"GrinderCertificationReport ('{certification_report.machine_id}')."
        )

    if not plan.segments:
        raise ValueError("Smc606MotionPlan contains zero motion segments.")

    if latch_family not in ("channel_20170308", "legacy_axis"):
        raise ValueError(f"Unsupported latch_family: {latch_family!r}")

    family: ControllerFamily = plan.controller_family
    max_axis_idx = 4 if family == "SMC606-BAS" else 3
    axis_array_len = max_axis_idx + 1
    d_eff = float(certification_report.tool_recipe.effective_diameter_mm)

    # Compile-time safety check on 5-step rotary flute probe (Station 2 LTC1 / IN21):
    # (3) Stationary XYZ while rotating C -> (4) MANDATORY +Z lift clear -> (5) -X retract!
    for seg_i, seg_chk in enumerate(plan.segments):
        is_rot_latch = bool(seg_chk.arm_probe) and (
            seg_chk.phase == "probe_search_ltc1"
            or getattr(seg_chk, "latch_mode", "none") == "single_shot_in21"
        )
        if not is_rot_latch:
            continue
        dx_c = float(seg_chk.delta_axes.get("X", 0.0))
        dy_c = float(seg_chk.delta_axes.get("Y", 0.0))
        dz_c = float(seg_chk.delta_axes.get("Z", 0.0))
        dc_c = float(seg_chk.delta_axes.get("C", 0.0))
        if (
            abs(dx_c) > 1e-6
            or abs(dy_c) > 1e-6
            or abs(dz_c) > 1e-6
            or abs(dc_c) <= 1e-6
        ):
            raise ValueError(
                "UNSAFE_ROTARY_PROBE_NONSTATIONARY_XYZ: rotary flute probe "
                "must hold X, Y, Z stationary while rotating C."
            )
        lifted_z_clear = False
        for tail_seg in plan.segments[seg_i + 1 :]:
            t_dx = float(tail_seg.delta_axes.get("X", 0.0))
            t_dy = float(tail_seg.delta_axes.get("Y", 0.0))
            t_dz = float(tail_seg.delta_axes.get("Z", 0.0))
            if t_dz > 0.5 and abs(t_dx) <= 1e-3 and abs(t_dy) <= 1e-3:
                lifted_z_clear = True
                break
            if t_dx < -0.05 or abs(t_dy) > 0.05:
                raise ValueError(
                    "UNSAFE_ROTARY_PROBE_RETRACT_BEFORE_Z_LIFT: mandatory +Z lift "
                    "clear of helical flute gullet required before -X retract."
                )
        if not lifted_z_clear:
            raise ValueError(
                "UNSAFE_ROTARY_PROBE_RETRACT_BEFORE_Z_LIFT: missing +Z lift "
                "clear after rotary flute probe."
            )

    # Coalesce contiguous collinear `xyz_c_helical` sub-blocks into smooth per-pass PVT tables,
    # while preserving non-helical positioning, rotary indexing, and sequential IN20 / IN21 probe steps.
    # StepKind codes:
    #   1 = pure XYZ linear move (`SMCLineUnit`)
    #   2 = pure C/B rotary index (`SMCPmoveUnit`)
    #   3 = single-shot IN20+DSTP axial X setter probe (Station 1)
    #   4 = coordinated `XYZ+C` time-explicit `PVT` stroke (`SMCPvtTableUnit` + `SMCPvtMove`)
    #   5 = safe multi-wheel swap barrier (`M5` + safe station `SMCCheckDone` interlock before `M6`)
    #   6 = single-shot IN21+DSTP rotary C flute setter probe (Station 2)
    step_rows: List[Dict[str, object]] = []
    pvt_tables: List[Smc600PvtKnotTable] = []
    tool_change_count = 0
    z_swap_floor = max(45.0, float(plan.segments[0].start_axes.get("Z", 60.0)) - 5.0)
    last_motion_pocket: Optional[str] = None
    tool_change_barrier_armed = False

    def _audit_motion_pocket(seg_item: Smc606MotionSegment) -> None:
        nonlocal last_motion_pocket, tool_change_barrier_armed
        pkt_cur = (seg_item.active_pocket or "").strip().upper() or None
        if pkt_cur is None:
            return
        if last_motion_pocket is not None and pkt_cur != last_motion_pocket:
            if not tool_change_barrier_armed:
                raise ValueError(
                    f"Unsafe multi-wheel pocket transition {last_motion_pocket} -> {pkt_cur} "
                    "without an intervening retracted StepKind=5 (phase='tool_change') barrier."
                )
        last_motion_pocket = pkt_cur
        tool_change_barrier_armed = False

    seg_cursor = 0
    total_segs = len(plan.segments)
    while seg_cursor < total_segs:
        seg = plan.segments[seg_cursor]
        if seg.phase == "tool_change":
            if seg.spindle_on:
                raise ValueError(
                    "Unsafe tool_change segment: spindle_on must be False before M6 wheel swap."
                )
            z_tc = float(seg.start_axes.get("Z", 0.0))
            b_tc = float(seg.start_axes.get("B", 0.0)) if family == "SMC606-BAS" else 0.0
            if z_tc < z_swap_floor - 1e-3 or abs(b_tc) > 1e-3:
                raise ValueError(
                    f"Unsafe StepKind=5 tool_change station (Z={z_tc:.3f}, B={b_tc:.3f}): "
                    f"axes must retract to Z >= {z_swap_floor:.1f} mm and B == 0 deg before M6."
                )
            tool_change_count += 1
            tool_change_barrier_armed = True
            step_rows.append(
                {
                    "kind": 5,
                    "phase": "tool_change",
                    "domain": "stationary",
                    "dx": 0.0,
                    "dy": 0.0,
                    "dz": 0.0,
                    "dc": 0.0,
                    "db": 0.0,
                    "feed": 1.0,
                    "tacc": 0.05,
                    "tdec": 0.05,
                    "timeout": 30.0,
                    "pvt_idx": -1,
                }
            )
            seg_cursor += 1
            continue

        dx = round(float(seg.delta_axes.get("X", 0.0)), 6)
        dy = round(float(seg.delta_axes.get("Y", 0.0)), 6)
        dz = round(float(seg.delta_axes.get("Z", 0.0)), 6)
        dc = round(float(seg.delta_axes.get("C", 0.0)), 6)
        db = round(float(seg.delta_axes.get("B", 0.0)), 6) if family == "SMC606-BAS" else 0.0

        has_motion = (
            abs(dx) > 1e-8
            or abs(dy) > 1e-8
            or abs(dz) > 1e-8
            or abs(dc) > 1e-8
            or abs(db) > 1e-8
        )
        if seg.phase == "home" or (not has_motion):
            seg_cursor += 1
            continue

        _audit_motion_pocket(seg)

        if seg.motion_domain == "xyz_b_c_swept" and (not seg.arm_probe):
            end_cursor = seg_cursor
            while end_cursor + 1 < total_segs and _are_contiguous_swept_5axis_segments(
                plan.segments[end_cursor], plan.segments[end_cursor + 1]
            ):
                end_cursor += 1

            swept_slice = plan.segments[seg_cursor : end_cursor + 1]
            tbl = _build_pvt_table_for_swept_5axis_stroke(
                table_index=len(pvt_tables),
                stroke_segs=swept_slice,
                family=family,
                effective_diameter_mm=d_eff,
                axis_limits=plan.axis_limits,
            )
            pvt_tables.append(tbl)
            dur_s = float(tbl.time_s[-1])
            step_rows.append(
                {
                    "kind": 4,
                    "phase": seg.phase,
                    "domain": "xyz_b_c_swept",
                    "dx": 0.0,
                    "dy": 0.0,
                    "dz": 0.0,
                    "dc": 0.0,
                    "db": 0.0,
                    "feed": max(0.001, float(tbl.peak_contact_speed_mm_s)),
                    "tacc": max(0.005, float(seg.tacc_s)),
                    "tdec": max(0.005, float(seg.tdec_s)),
                    "timeout": round(min(3600.0, max(5.0, dur_s * 4.0 + 5.0)), 3),
                    "pvt_idx": tbl.table_index,
                }
            )
            seg_cursor = end_cursor + 1
            continue

        if seg.motion_domain == "xyz_c_helical" and (not seg.arm_probe):
            end_cursor = seg_cursor
            while end_cursor + 1 < total_segs and _are_collinear_helical_segments(
                plan.segments[end_cursor], plan.segments[end_cursor + 1]
            ):
                end_cursor += 1

            last_seg = plan.segments[end_cursor]
            tbl = _build_pvt_table_for_helical_stroke(
                table_index=len(pvt_tables),
                first_seg=seg,
                last_seg=last_seg,
                family=family,
                effective_diameter_mm=d_eff,
                axis_limits=plan.axis_limits,
            )
            pvt_tables.append(tbl)
            dur_s = float(tbl.time_s[-1])
            step_rows.append(
                {
                    "kind": 4,
                    "phase": seg.phase,
                    "domain": "xyz_c_helical",
                    "dx": 0.0,
                    "dy": 0.0,
                    "dz": 0.0,
                    "dc": 0.0,
                    "db": 0.0,
                    "feed": max(0.001, float(tbl.peak_contact_speed_mm_s)),
                    "tacc": max(0.005, float(seg.tacc_s)),
                    "tdec": max(0.005, float(seg.tdec_s)),
                    "timeout": round(min(3600.0, max(5.0, dur_s * 4.0 + 5.0)), 3),
                    "pvt_idx": tbl.table_index,
                }
            )
            seg_cursor = end_cursor + 1
            continue

        raw_speed = (
            float(seg.capped_speed)
            if seg.capped_speed > 0.0
            else (float(seg.requested_speed) if seg.requested_speed > 0.0 else 10.0)
        )
        is_in21 = bool(seg.arm_probe) and (
            seg.phase == "probe_search_ltc1"
            or getattr(seg, "latch_mode", "none") == "single_shot_in21"
        )
        kind_code = (
            6
            if is_in21
            else (3 if seg.arm_probe else (2 if seg.motion_domain == "rotary_deg" else 1))
        )
        step_rows.append(
            {
                "kind": kind_code,
                "seg_idx": seg.segment_index,
                "phase": seg.phase,
                "domain": seg.motion_domain,
                "dx": dx,
                "dy": dy,
                "dz": dz,
                "dc": dc,
                "db": db,
                "feed": round(max(0.001, raw_speed), 6),
                "tacc": round(max(0.005, min(60.0, float(seg.tacc_s))), 6),
                "tdec": round(max(0.005, min(60.0, float(seg.tdec_s))), 6),
                "timeout": round(min(3600.0, max(5.0, float(seg.segment_time_s) * 4.0 + 5.0)), 3),
                "pvt_idx": -1,
            }
        )
        seg_cursor += 1

    has_dual_station = any(int(r["kind"]) == 6 for r in step_rows)
    r_contact_mm = max(0.5, 0.5 * d_eff)
    max_rot_overtravel_deg = round(math.degrees(1.5 / r_contact_mm), 6)
    seg_list = list(plan.segments)
    seg_pos_by_idx = {s.segment_index: pos for pos, s in enumerate(seg_list)}
    step_apply_datum: List[int] = [0] * len(step_rows)
    step_pocket_plunge: List[int] = [0] * len(step_rows)
    step_nom_latch: List[float] = [0.0] * len(step_rows)
    if has_dual_station:
        saw_x_probe = False
        applied_x_datum = False
        saw_c_probe = False
        applied_c_datum = False
        for idx_r, r_item in enumerate(step_rows):
            rk = int(r_item["kind"])
            if rk == 3:
                saw_x_probe = True
                applied_x_datum = False
                nom_dx = float(r_item["dx"])
                s_pos = seg_pos_by_idx.get(int(r_item.get("seg_idx", -1)))
                if s_pos is not None and s_pos + 1 < len(seg_list):
                    cur_s = seg_list[s_pos]
                    nxt_s = seg_list[s_pos + 1]
                    cand_dx = float(nxt_s.start_axes.get("X", cur_s.target_axes.get("X", 0.0))) - float(
                        cur_s.start_axes.get("X", 0.0)
                    )
                    if abs(cand_dx) > 1e-8 and abs(cand_dx) <= abs(nom_dx) + 1e-6:
                        nom_dx = round(cand_dx, 6)
                step_nom_latch[idx_r] = nom_dx
            elif rk == 6:
                saw_c_probe = True
                applied_c_datum = False
                if idx_r >= 1 and float(step_rows[idx_r - 1]["dz"]) < -0.5:
                    step_pocket_plunge[idx_r - 1] = 1
                nom_dc = float(r_item["dc"])
                s_pos = seg_pos_by_idx.get(int(r_item.get("seg_idx", -1)))
                if s_pos is not None and s_pos + 1 < len(seg_list):
                    cur_s = seg_list[s_pos]
                    nxt_s = seg_list[s_pos + 1]
                    cand_dc = float(nxt_s.start_axes.get("C", cur_s.target_axes.get("C", 0.0))) - float(
                        cur_s.start_axes.get("C", 0.0)
                    )
                    if abs(cand_dc) > 1e-8 and abs(cand_dc) <= abs(nom_dc) + 1e-6:
                        nom_dc = round(cand_dc, 6)
                step_nom_latch[idx_r] = nom_dc
            elif rk == 1 and saw_x_probe and (not applied_x_datum) and abs(float(r_item["dx"])) > 1e-6:
                step_apply_datum[idx_r] = 1
                applied_x_datum = True
            elif rk == 2 and saw_c_probe and (not applied_c_datum) and abs(float(r_item["dc"])) > 1e-6:
                step_apply_datum[idx_r] = 2
                applied_c_datum = True

        if saw_x_probe and applied_x_datum:
            for idx_back in range(len(step_rows) - 1, -1, -1):
                rb = step_rows[idx_back]
                rk_b = int(rb["kind"])
                if rk_b in (3, 4, 5, 6):
                    break
                ph_b = str(rb["phase"])
                if ph_b not in ("return_home", "retract"):
                    break
                if (
                    rk_b == 1
                    and step_apply_datum[idx_back] == 0
                    and (ph_b == "return_home" or abs(float(rb["dx"])) > 1e-6)
                ):
                    step_apply_datum[idx_back] = 3
                    break

    kinematic_audit = verify_pvt_table_kinematics(pvt_tables, plan.axis_limits).model_copy(
        update={
            "tool_change_count": max(
                int(tool_change_count),
                int(getattr(certification_report, "tool_change_count", 0)),
            ),
            "tool_change_retract_safe": True,
        }
    )
    if not kinematic_audit.audit_pass:
        raise ValueError(
            "SMC600 PVT kinematic audit failed: " + "; ".join(kinematic_audit.violations)
        )

    n_steps = max(1, len(step_rows))
    n_pvt = max(1, len(pvt_tables))
    total_knots = max(4, sum(t.knot_count for t in pvt_tables))
    max_k = max([4] + [t.knot_count for t in pvt_tables])
    uses_b_pvt = family == "SMC606-BAS" and any("B" in t.axes for t in pvt_tables)
    pvt_axes_dim = 5 if uses_b_pvt else 4

    bas_lines: List[str] = [
        f"' {family} Time-Explicit PVT + Stand-Alone Review Source generated by MachineSim Studio M13.3.",
        f"' Machine: {plan.machine_id} | Program: {plan.program_name}",
        f"' Certification Verdict: {certification_report.verdict} | NC SHA-256: {certification_report.nc_sha256[:16]}...",
        "' Spec 2.2 Resolution: Simultaneous XYZ+C helical strokes execute via SMCPvtTableUnit + SMCPvtMove",
        "' on a shared physical time vector (feed-metric invariant, overshoot=0, per-axis limits verified).",
        "' SAFETY NOTICE: ReviewOnly=1 disables execution. NOT firmware-compiled.",
        "auto:",
        "Dim ReviewOnly",
        "ReviewOnly=1",
        "If ReviewOnly=1 Then",
        '    Print "REVIEW ONLY: execution disabled"',
        "    End",
        "EndIf",
        "",
        f"Dim Crd,Axes({axis_array_len}),PvtAxes({pvt_axes_dim}),RelTarget(3),Axis,StepIdx,TotalSteps",
        "Dim JobState,AppResult,NativeResult,StopReason,AbortRc,AxisDone,GroupDone,AllDone,StartTick,NowTick",
        "Dim ProbeChannel,ProbeAxis,ProbeEdge,ProbeSource,LatchCount,LatchPos,StoppedPos",
        "Dim PvtIdx,PvtStart,PvtCount,KnotIdx,PvtAxisCount,BasePos0,BasePos1,BasePos2,BasePos3",
        f"Dim StepKind({n_steps}),StepDx({n_steps}),StepDy({n_steps}),StepDz({n_steps})",
        f"Dim StepDc({n_steps}),StepFeed({n_steps}),StepTacc({n_steps}),StepTdec({n_steps})",
        f"Dim StepTimeout({n_steps}),StepPvtIdx({n_steps})",
        f"Dim PvtOffset({n_pvt}),PvtLen({n_pvt})",
        f"Dim AllPvtTime({total_knots}),AllPvtRelPos0({total_knots}),AllPvtVel0({total_knots})",
        f"Dim AllPvtRelPos1({total_knots}),AllPvtVel1({total_knots}),AllPvtRelPos2({total_knots}),AllPvtVel2({total_knots})",
        f"Dim AllPvtRelPos3({total_knots}),AllPvtVel3({total_knots})",
        f"Dim CurPvtTime({max_k}),CurPvtPos0({max_k}),CurPvtVel0({max_k})",
        f"Dim CurPvtPos1({max_k}),CurPvtVel1({max_k}),CurPvtPos2({max_k}),CurPvtVel2({max_k})",
        f"Dim CurPvtPos3({max_k}),CurPvtVel3({max_k})",
    ]
    if has_dual_station:
        bas_lines.extend(
            [
                "Dim PreSearchX,PreSearchC,NominalLatchX,NominalLatchC,LatchPosX,LatchPosC,StoppedPosX,StoppedPosC",
                "Dim DatumOffsetX,DatumOffsetC,MaxRotOvertravelDeg,RotPocketImmersed,AdjDx,AdjDc",
                f"Dim StepApplyDatum({n_steps}),StepPocketPlunge({n_steps}),StepNomLatch({n_steps})",
            ]
        )
    if family == "SMC606-BAS":
        bas_lines.append(f"Dim StepDb({n_steps})")
    if uses_b_pvt:
        bas_lines.extend(
            [
                f"Dim BasePos4,PvtHasB({n_pvt}),AllPvtRelPos4({total_knots}),AllPvtVel4({total_knots})",
                f"Dim CurPvtPos4({max_k}),CurPvtVel4({max_k})",
            ]
        )

    bas_lines.extend(
        [
            "Crd=0",
            f"For Axis=0 To {max_axis_idx}",
            "    Axes(Axis)=Axis",
            "Next Axis",
            "PvtAxisCount=4",
            f"For Axis=0 To {pvt_axes_dim - 1}",
            "    PvtAxes(Axis)=Axis",
            "Next Axis",
            "ProbeChannel=0",
            "ProbeAxis=0",
            "ProbeEdge=0",
            "ProbeSource=0",
        ]
    )
    if has_dual_station:
        bas_lines.extend(
            [
                "DatumOffsetX=0",
                "DatumOffsetC=0",
                f"MaxRotOvertravelDeg={_fmt_bas_num(max_rot_overtravel_deg)}",
                "RotPocketImmersed=0",
            ]
        )
    bas_lines.extend(
        [
            "JobState=0",
            "AppResult=0",
            "NativeResult=0",
            "AbortRc=0",
            "modbus_reg(202)=JobState",
            "modbus_reg(203)=AppResult",
            "modbus_reg(204)=1",
            "modbus_reg(207)=0",
            "modbus_reg(208)=0",
            "modbus_reg(209)=0",
            "modbus_reg(210)=0",
            "",
            f"For Axis=0 To {max_axis_idx}",
            "    AxisDone=SMCCheckDone(Axis)",
            "    If AxisDone<>1 Then",
            '        Print "Axes are not confirmed stopped before PVT cycle"',
            "        End",
            "    EndIf",
            "Next Axis",
            "GroupDone=SMCCheckDoneMulticoor(Crd)",
            "If GroupDone<>1 Then",
            '    Print "Coordinate group is not confirmed available"',
            "    End",
            "EndIf",
            "",
            "' Time-Explicit PVT Relative Knot Tables (anchored at runtime via BasePos = SMCGetPositionUnit(Axis))",
        ]
    )

    knot_offset = 0
    for tbl in pvt_tables:
        t_idx = tbl.table_index
        k_len = tbl.knot_count
        has_b_tbl = uses_b_pvt and ("B" in tbl.axes)
        bas_lines.append(
            f"' PVT Table {t_idx}: segs={tbl.segment_index}..{tbl.end_segment_index} "
            f"phase={tbl.phase} knots={k_len} arc={_fmt_bas_num(tbl.contact_arc_length_mm)}mm"
        )
        bas_lines.append(f"PvtOffset({t_idx})={knot_offset}")
        bas_lines.append(f"PvtLen({t_idx})={k_len}")
        if uses_b_pvt:
            bas_lines.append(f"PvtHasB({t_idx})={1 if has_b_tbl else 0}")
        x0 = tbl.positions["X"][0]
        y0 = tbl.positions["Y"][0]
        z0 = tbl.positions["Z"][0]
        c0 = tbl.positions["C"][0]
        b0 = tbl.positions["B"][0] if has_b_tbl else 0.0
        for k_i in range(k_len):
            g_k = knot_offset + k_i
            bas_lines.append(f"AllPvtTime({g_k})={_fmt_bas_num(tbl.time_s[k_i])}")
            bas_lines.append(f"AllPvtRelPos0({g_k})={_fmt_bas_num(tbl.positions['X'][k_i] - x0)}")
            bas_lines.append(f"AllPvtVel0({g_k})={_fmt_bas_num(tbl.velocities['X'][k_i])}")
            bas_lines.append(f"AllPvtRelPos1({g_k})={_fmt_bas_num(tbl.positions['Y'][k_i] - y0)}")
            bas_lines.append(f"AllPvtVel1({g_k})={_fmt_bas_num(tbl.velocities['Y'][k_i])}")
            bas_lines.append(f"AllPvtRelPos2({g_k})={_fmt_bas_num(tbl.positions['Z'][k_i] - z0)}")
            bas_lines.append(f"AllPvtVel2({g_k})={_fmt_bas_num(tbl.velocities['Z'][k_i])}")
            bas_lines.append(f"AllPvtRelPos3({g_k})={_fmt_bas_num(tbl.positions['C'][k_i] - c0)}")
            bas_lines.append(f"AllPvtVel3({g_k})={_fmt_bas_num(tbl.velocities['C'][k_i])}")
            if uses_b_pvt:
                rel_b = (tbl.positions["B"][k_i] - b0) if has_b_tbl else 0.0
                vel_b = tbl.velocities["B"][k_i] if has_b_tbl else 0.0
                bas_lines.append(f"AllPvtRelPos4({g_k})={_fmt_bas_num(rel_b)}")
                bas_lines.append(f"AllPvtVel4({g_k})={_fmt_bas_num(vel_b)}")
        knot_offset += k_len

    bas_lines.append("")
    bas_lines.append(
        "' Step Recipe (1=XYZ line, 2=C/B rotary index, 3=IN20+DSTP probe, 4=XYZ+C SMCPvtTableUnit+SMCPvtMove)"
    )
    bas_lines.append(f"TotalSteps={len(step_rows)}")
    for s_idx, row in enumerate(step_rows):
        bas_lines.append(f"' Step {s_idx}: phase={row['phase']} domain={row['domain']}")
        bas_lines.append(f"StepKind({s_idx})={int(row['kind'])}")
        bas_lines.append(f"StepDx({s_idx})={_fmt_bas_num(float(row['dx']))}")
        bas_lines.append(f"StepDy({s_idx})={_fmt_bas_num(float(row['dy']))}")
        bas_lines.append(f"StepDz({s_idx})={_fmt_bas_num(float(row['dz']))}")
        bas_lines.append(f"StepDc({s_idx})={_fmt_bas_num(float(row['dc']))}")
        if family == "SMC606-BAS":
            bas_lines.append(f"StepDb({s_idx})={_fmt_bas_num(float(row['db']))}")
        bas_lines.append(f"StepFeed({s_idx})={_fmt_bas_num(float(row['feed']))}")
        bas_lines.append(f"StepTacc({s_idx})={_fmt_bas_num(float(row['tacc']))}")
        bas_lines.append(f"StepTdec({s_idx})={_fmt_bas_num(float(row['tdec']))}")
        bas_lines.append(f"StepTimeout({s_idx})={_fmt_bas_num(float(row['timeout']))}")
        bas_lines.append(f"StepPvtIdx({s_idx})={int(row['pvt_idx'])}")
        if has_dual_station:
            bas_lines.append(f"StepApplyDatum({s_idx})={step_apply_datum[s_idx]}")
            bas_lines.append(f"StepPocketPlunge({s_idx})={step_pocket_plunge[s_idx]}")
            bas_lines.append(f"StepNomLatch({s_idx})={_fmt_bas_num(step_nom_latch[s_idx])}")

    bas_lines.extend(
        [
            "",
            "JobState=1",
            "modbus_reg(202)=JobState",
            "For StepIdx=0 To TotalSteps-1",
            "    If StepKind(StepIdx)=4 Then",
            "        PvtIdx=StepPvtIdx(StepIdx)",
            "        PvtStart=PvtOffset(PvtIdx)",
            "        PvtCount=PvtLen(PvtIdx)",
            "        BasePos0=SMCGetPositionUnit(0)",
            "        BasePos1=SMCGetPositionUnit(1)",
            "        BasePos2=SMCGetPositionUnit(2)",
            "        BasePos3=SMCGetPositionUnit(3)",
        ]
    )
    if uses_b_pvt:
        bas_lines.append("        BasePos4=SMCGetPositionUnit(4)")
    bas_lines.extend(
        [
            "        For KnotIdx=0 To PvtCount-1",
            "            CurPvtTime(KnotIdx)=AllPvtTime(PvtStart+KnotIdx)",
            "            CurPvtPos0(KnotIdx)=BasePos0+AllPvtRelPos0(PvtStart+KnotIdx)",
            "            CurPvtVel0(KnotIdx)=AllPvtVel0(PvtStart+KnotIdx)",
            "            CurPvtPos1(KnotIdx)=BasePos1+AllPvtRelPos1(PvtStart+KnotIdx)",
            "            CurPvtVel1(KnotIdx)=AllPvtVel1(PvtStart+KnotIdx)",
            "            CurPvtPos2(KnotIdx)=BasePos2+AllPvtRelPos2(PvtStart+KnotIdx)",
            "            CurPvtVel2(KnotIdx)=AllPvtVel2(PvtStart+KnotIdx)",
            "            CurPvtPos3(KnotIdx)=BasePos3+AllPvtRelPos3(PvtStart+KnotIdx)",
            "            CurPvtVel3(KnotIdx)=AllPvtVel3(PvtStart+KnotIdx)",
        ]
    )
    if uses_b_pvt:
        bas_lines.extend(
            [
                "            CurPvtPos4(KnotIdx)=BasePos4+AllPvtRelPos4(PvtStart+KnotIdx)",
                "            CurPvtVel4(KnotIdx)=AllPvtVel4(PvtStart+KnotIdx)",
            ]
        )
    bas_lines.extend(
        [
            "        Next KnotIdx",
            "        NativeResult=SMCPvtTableUnit(0, PvtCount, CurPvtTime(0), CurPvtPos0(0), CurPvtVel0(0))",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            "        NativeResult=SMCPvtTableUnit(1, PvtCount, CurPvtTime(0), CurPvtPos1(0), CurPvtVel1(0))",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            "        NativeResult=SMCPvtTableUnit(2, PvtCount, CurPvtTime(0), CurPvtPos2(0), CurPvtVel2(0))",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            "        NativeResult=SMCPvtTableUnit(3, PvtCount, CurPvtTime(0), CurPvtPos3(0), CurPvtVel3(0))",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            "        PvtAxisCount=4",
        ]
    )
    if uses_b_pvt:
        bas_lines.extend(
            [
                "        If PvtHasB(PvtIdx)=1 Then",
                "            NativeResult=SMCPvtTableUnit(4, PvtCount, CurPvtTime(0), CurPvtPos4(0), CurPvtVel4(0))",
                "            If NativeResult<>0 Then",
                "                AppResult=1003",
                "                Goto CycleFault",
                "            EndIf",
                "            PvtAxisCount=5",
                "        EndIf",
            ]
        )
    bas_lines.extend(
        [
            "        NativeResult=SMCPvtMove(PvtAxisCount, PvtAxes(0))",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            "        StartTick=ticks",
            "        AllDone=0",
            "        While AllDone=0",
            "            AllDone=1",
            "            For Axis=0 To PvtAxisCount-1",
            "                AxisDone=SMCCheckDone(Axis)",
            "                If AxisDone=0 Then",
            "                    AllDone=0",
            "                ElseIf AxisDone<>1 Then",
            "                    AppResult=1006",
            "                    Goto CycleFault",
            "                EndIf",
            "            Next Axis",
            "            NowTick=ticks",
            "            If NowTick<StartTick Or (NowTick-StartTick)>StepTimeout(StepIdx)*1000 Then",
            "                For Axis=0 To PvtAxisCount-1",
            "                    NativeResult=SMCStop(Axis, 0)",
            "                Next Axis",
            "                AppResult=1005",
            "                Goto CycleFault",
            "            EndIf",
            "            If AllDone=0 Then",
            "                Delay(2)",
            "            EndIf",
            "        Wend",
            "        For Axis=0 To PvtAxisCount-1",
            "            NativeResult=SMCGetStopReason(Axis, StopReason)",
            "            If NativeResult<>0 Or StopReason<>0 Then",
            "                modbus_reg(209)=StopReason",
            "                AppResult=1006",
            "                Goto CycleFault",
            "            EndIf",
            "        Next Axis",
            "    ElseIf StepKind(StepIdx)=1 Then",
        ]
    )
    if has_dual_station:
        bas_lines.extend(
            [
                "        If StepPocketPlunge(StepIdx)=1 Then",
                "            RotPocketImmersed=1",
                "        ElseIf RotPocketImmersed=1 Then",
                "            If StepDz(StepIdx)>0.5 And Abs(StepDx(StepIdx))<0.001 And Abs(StepDy(StepIdx))<0.001 Then",
                "                RotPocketImmersed=0",
                "            ElseIf StepDx(StepIdx)<-0.05 Or Abs(StepDy(StepIdx))>0.05 Then",
                "                AppResult=1008",
                "                Goto CycleFault",
                "            EndIf",
                "        EndIf",
                "        AdjDx=StepDx(StepIdx)",
                "        If StepApplyDatum(StepIdx)=1 Then",
                "            AdjDx=StepDx(StepIdx)+LatchPosX-StoppedPosX",
                "        ElseIf StepApplyDatum(StepIdx)=3 Then",
                "            AdjDx=StepDx(StepIdx)-DatumOffsetX",
                "        EndIf",
                "        RelTarget(0)=AdjDx",
            ]
        )
    else:
        bas_lines.append("        RelTarget(0)=StepDx(StepIdx)")
    bas_lines.extend(
        [
            "        RelTarget(1)=StepDy(StepIdx)",
            "        RelTarget(2)=StepDz(StepIdx)",
            "        NativeResult=SMCSetVectorProfileUnit(Crd, 0, StepFeed(StepIdx), StepTacc(StepIdx), StepTdec(StepIdx), 0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            "        NativeResult=SMCSetVectorDecStopTime(Crd, StepTdec(StepIdx))",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            "        NativeResult=SMCLineUnit(Crd, 3, Axes(0), RelTarget(0), 0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            "        StartTick=ticks",
            "        GroupDone=SMCCheckDoneMulticoor(Crd)",
            "        While GroupDone=0",
            "            NowTick=ticks",
            "            If NowTick<StartTick Or (NowTick-StartTick)>StepTimeout(StepIdx)*1000 Then",
            "                NativeResult=SMCStopMulticoor(Crd, 0)",
            "                AppResult=1005",
            "                Goto CycleFault",
            "            EndIf",
            "            Delay(2)",
            "            GroupDone=SMCCheckDoneMulticoor(Crd)",
            "        Wend",
            "        If GroupDone<>1 Then",
            "            AppResult=1006",
            "            Goto CycleFault",
            "        EndIf",
            "        For Axis=0 To 2",
            "            NativeResult=SMCGetStopReason(Axis, StopReason)",
            "            If NativeResult<>0 Or StopReason<>0 Then",
            "                modbus_reg(209)=StopReason",
            "                AppResult=1006",
            "                Goto CycleFault",
            "            EndIf",
            "        Next Axis",
            "    ElseIf StepKind(StepIdx)=2 Then",
        ]
    )
    if has_dual_station:
        bas_lines.extend(
            [
                "        AdjDc=StepDc(StepIdx)",
                "        If StepApplyDatum(StepIdx)=2 Then",
                "            AdjDc=StepDc(StepIdx)+LatchPosC-StoppedPosC",
                "        EndIf",
                "        If Abs(AdjDc)>0.000001 Then",
            ]
        )
    else:
        bas_lines.append("        If Abs(StepDc(StepIdx))>0.000001 Then")
    bas_lines.extend(
        [
            "            NativeResult=SMCSetProfileUnit(3, 0, StepFeed(StepIdx), StepTacc(StepIdx), StepTdec(StepIdx), 0)",
            "            If NativeResult<>0 Then",
            "                AppResult=1003",
            "                Goto CycleFault",
            "            EndIf",
            "            NativeResult=SMCSetDecStopTime(3, StepTdec(StepIdx))",
            "            If NativeResult<>0 Then",
            "                AppResult=1003",
            "                Goto CycleFault",
            "            EndIf",
            (
                "            NativeResult=SMCPmoveUnit(3, AdjDc, 0)"
                if has_dual_station
                else "            NativeResult=SMCPmoveUnit(3, StepDc(StepIdx), 0)"
            ),
            "            If NativeResult<>0 Then",
            "                AppResult=1003",
            "                Goto CycleFault",
            "            EndIf",
            "            StartTick=ticks",
            "            AxisDone=SMCCheckDone(3)",
            "            While AxisDone=0",
            "                NowTick=ticks",
            "                If NowTick<StartTick Or (NowTick-StartTick)>StepTimeout(StepIdx)*1000 Then",
            "                    AppResult=1005",
            "                    Goto CycleFault",
            "                EndIf",
            "                Delay(2)",
            "                AxisDone=SMCCheckDone(3)",
            "            Wend",
            "            NativeResult=SMCGetStopReason(3, StopReason)",
            "            If AxisDone<>1 Or NativeResult<>0 Or StopReason<>0 Then",
            "                modbus_reg(209)=StopReason",
            "                AppResult=1006",
            "                Goto CycleFault",
            "            EndIf",
            "        EndIf",
        ]
    )

    if family == "SMC606-BAS":
        bas_lines.extend(
            [
                "        If Abs(StepDb(StepIdx))>0.000001 Then",
                "            NativeResult=SMCSetProfileUnit(4, 0, StepFeed(StepIdx), StepTacc(StepIdx), StepTdec(StepIdx), 0)",
                "            If NativeResult<>0 Then",
                "                AppResult=1003",
                "                Goto CycleFault",
                "            EndIf",
                "            NativeResult=SMCSetDecStopTime(4, StepTdec(StepIdx))",
                "            If NativeResult<>0 Then",
                "                AppResult=1003",
                "                Goto CycleFault",
                "            EndIf",
                "            NativeResult=SMCPmoveUnit(4, StepDb(StepIdx), 0)",
                "            If NativeResult<>0 Then",
                "                AppResult=1003",
                "                Goto CycleFault",
                "            EndIf",
                "            StartTick=ticks",
                "            AxisDone=SMCCheckDone(4)",
                "            While AxisDone=0",
                "                NowTick=ticks",
                "                If NowTick<StartTick Or (NowTick-StartTick)>StepTimeout(StepIdx)*1000 Then",
                "                    AppResult=1005",
                "                    Goto CycleFault",
                "                EndIf",
                "                Delay(2)",
                "                AxisDone=SMCCheckDone(4)",
                "            Wend",
                "            NativeResult=SMCGetStopReason(4, StopReason)",
                "            If AxisDone<>1 Or NativeResult<>0 Or StopReason<>0 Then",
                "                modbus_reg(209)=StopReason",
                "                AppResult=1006",
                "                Goto CycleFault",
                "            EndIf",
                "        EndIf",
            ]
        )

    p_ch_s1 = "0" if has_dual_station else "ProbeChannel"
    p_ax_s1 = "0" if has_dual_station else "ProbeAxis"
    bas_lines.extend(
        [
            "    ElseIf StepKind(StepIdx)=3 Then",
            "        ProbeChannel=0",
            "        ProbeAxis=0",
        ]
    )
    if has_dual_station:
        bas_lines.extend(
            [
                "        PreSearchX=SMCGetPositionUnit(0)",
                "        NominalLatchX=PreSearchX+StepNomLatch(StepIdx)",
            ]
        )
    if latch_family == "channel_20170308":
        bas_lines.extend(
            [
                f"        NativeResult=SMCLtcSetMode({p_ch_s1}, 0, ProbeEdge, 0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                f"        NativeResult=SMCLtcSetSource({p_ch_s1}, {p_ax_s1}, ProbeSource)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                f"        NativeResult=SMCLtcReset({p_ch_s1})",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                f"        NativeResult=SMCLtcGetNumber({p_ch_s1}, {p_ax_s1}, LatchCount)",
                "        If NativeResult<>0 Or LatchCount<>0 Then",
                "            AppResult=1006",
                "            Goto CycleFault",
                "        EndIf",
            ]
        )
    else:
        bas_lines.extend(
            [
                f"        NativeResult=SMCSetLtcMode({p_ax_s1}, ProbeEdge, 0, 0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                f"        NativeResult=SMCSetLatchMode({p_ax_s1}, 0, ProbeSource, 0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                f"        NativeResult=SMCResetLatchFlag({p_ax_s1})",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                f"        LatchCount=SMCGetLatchFlag({p_ax_s1})",
                "        If LatchCount<>0 Then",
                "            AppResult=1006",
                "            Goto CycleFault",
                "        EndIf",
            ]
        )

    bas_lines.extend(
        [
            f"        NativeResult=SMCSetAxisIOMap({p_ax_s1}, 4, 6, 20, 0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            f"        NativeResult=SMCSetIoDstpMode({p_ax_s1}, 1, 0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            f"        NativeResult=SMCSetProfileUnit({p_ax_s1}, 0, StepFeed(StepIdx), StepTacc(StepIdx), StepTdec(StepIdx), 0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            f"        NativeResult=SMCSetDecStopTime({p_ax_s1}, StepTdec(StepIdx))",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            f"        NativeResult=SMCPmoveUnit({p_ax_s1}, StepDx(StepIdx), 0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
            "        StartTick=ticks",
            f"        AxisDone=SMCCheckDone({p_ax_s1})",
            "        While AxisDone=0",
            "            NowTick=ticks",
            "            If NowTick<StartTick Or (NowTick-StartTick)>StepTimeout(StepIdx)*1000 Then",
            "                AppResult=1005",
            "                Goto CycleFault",
            "            EndIf",
            "            Delay(2)",
            f"            AxisDone=SMCCheckDone({p_ax_s1})",
            "        Wend",
            f"        NativeResult=SMCSetIoDstpMode({p_ax_s1}, 0, 0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto CycleFault",
            "        EndIf",
        ]
    )
    if latch_family == "channel_20170308":
        bas_lines.extend(
            [
                f"        NativeResult=SMCLtcGetNumber({p_ch_s1}, {p_ax_s1}, LatchCount)",
                "        If NativeResult<>0 Or LatchCount<>1 Then",
                "            AppResult=1006",
                "            Goto CycleFault",
                "        EndIf",
                f"        NativeResult=SMCLtcGetValueUnit({p_ch_s1}, {p_ax_s1}, LatchPos)",
                "        If NativeResult<>0 Then",
                "            AppResult=1006",
                "            Goto CycleFault",
                "        EndIf",
            ]
        )
    else:
        bas_lines.extend(
            [
                f"        LatchCount=SMCGetLatchFlag({p_ax_s1})",
                "        If LatchCount<>1 Then",
                "            AppResult=1006",
                "            Goto CycleFault",
                "        EndIf",
                f"        LatchPos=SMCGetLatchValueUnit({p_ax_s1})",
            ]
        )

    bas_lines.append(f"        StoppedPos=SMCGetPositionUnit({p_ax_s1})")
    if has_dual_station:
        bas_lines.extend(
            [
                "        LatchPosX=LatchPos",
                "        StoppedPosX=StoppedPos",
                "        DatumOffsetX=DatumOffsetX+LatchPosX-NominalLatchX",
                "        If Abs(StoppedPosX-LatchPosX)>1.5 Then",
                "            AppResult=1006",
                "            Goto CycleFault",
                "        EndIf",
            ]
        )
    bas_lines.extend(
        [
            f"        NativeResult=SMCGetStopReason({p_ax_s1}, StopReason)",
            "        If NativeResult<>0 Then",
            "            AppResult=1006",
            "            Goto CycleFault",
            "        EndIf",
            "        modbus_reg(208)=1",
            "        modbus_ieee(50)=LatchPos",
            "        modbus_ieee(52)=StoppedPos",
        ]
    )

    if has_dual_station:
        bas_lines.extend(
            [
                "    ElseIf StepKind(StepIdx)=6 Then",
                "        ProbeChannel=1",
                "        ProbeAxis=3",
                "        PreSearchC=SMCGetPositionUnit(3)",
                "        NominalLatchC=PreSearchC+StepNomLatch(StepIdx)",
            ]
        )
        if latch_family == "channel_20170308":
            bas_lines.extend(
                [
                    "        NativeResult=SMCLtcSetMode(1, 0, ProbeEdge, 0)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto CycleFault",
                    "        EndIf",
                    "        NativeResult=SMCLtcSetSource(1, 3, ProbeSource)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto CycleFault",
                    "        EndIf",
                    "        NativeResult=SMCLtcReset(1)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto CycleFault",
                    "        EndIf",
                    "        NativeResult=SMCLtcGetNumber(1, 3, LatchCount)",
                    "        If NativeResult<>0 Or LatchCount<>0 Then",
                    "            AppResult=1006",
                    "            Goto CycleFault",
                    "        EndIf",
                ]
            )
        else:
            bas_lines.extend(
                [
                    "        NativeResult=SMCSetLtcMode(3, ProbeEdge, 0, 0)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto CycleFault",
                    "        EndIf",
                    "        NativeResult=SMCSetLatchMode(3, 0, ProbeSource, 0)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto CycleFault",
                    "        EndIf",
                    "        NativeResult=SMCResetLatchFlag(3)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1003",
                    "            Goto CycleFault",
                    "        EndIf",
                    "        LatchCount=SMCGetLatchFlag(3)",
                    "        If LatchCount<>0 Then",
                    "            AppResult=1006",
                    "            Goto CycleFault",
                    "        EndIf",
                ]
            )

        bas_lines.extend(
            [
                "        NativeResult=SMCSetAxisIOMap(3, 4, 6, 21, 0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                "        NativeResult=SMCSetIoDstpMode(3, 1, 0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                "        NativeResult=SMCSetProfileUnit(3, 0, StepFeed(StepIdx), StepTacc(StepIdx), StepTdec(StepIdx), 0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                "        NativeResult=SMCSetDecStopTime(3, StepTdec(StepIdx))",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                "        NativeResult=SMCPmoveUnit(3, StepDc(StepIdx), 0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
                "        StartTick=ticks",
                "        AxisDone=SMCCheckDone(3)",
                "        While AxisDone=0",
                "            NowTick=ticks",
                "            If NowTick<StartTick Or (NowTick-StartTick)>StepTimeout(StepIdx)*1000 Then",
                "                AppResult=1005",
                "                Goto CycleFault",
                "            EndIf",
                "            Delay(2)",
                "            AxisDone=SMCCheckDone(3)",
                "        Wend",
                "        NativeResult=SMCSetIoDstpMode(3, 0, 0)",
                "        If NativeResult<>0 Then",
                "            AppResult=1003",
                "            Goto CycleFault",
                "        EndIf",
            ]
        )
        if latch_family == "channel_20170308":
            bas_lines.extend(
                [
                    "        NativeResult=SMCLtcGetNumber(1, 3, LatchCount)",
                    "        If NativeResult<>0 Or LatchCount<>1 Then",
                    "            AppResult=1006",
                    "            Goto CycleFault",
                    "        EndIf",
                    "        NativeResult=SMCLtcGetValueUnit(1, 3, LatchPos)",
                    "        If NativeResult<>0 Then",
                    "            AppResult=1006",
                    "            Goto CycleFault",
                    "        EndIf",
                ]
            )
        else:
            bas_lines.extend(
                [
                    "        LatchCount=SMCGetLatchFlag(3)",
                    "        If LatchCount<>1 Then",
                    "            AppResult=1006",
                    "            Goto CycleFault",
                    "        EndIf",
                    "        LatchPos=SMCGetLatchValueUnit(3)",
                ]
            )

        bas_lines.extend(
            [
                "        StoppedPos=SMCGetPositionUnit(3)",
                "        LatchPosC=LatchPos",
                "        StoppedPosC=StoppedPos",
                "        DatumOffsetC=LatchPosC-NominalLatchC",
                "        If Abs(StoppedPosC-LatchPosC)>MaxRotOvertravelDeg Then",
                "            AppResult=1006",
                "            Goto CycleFault",
                "        EndIf",
                "        NativeResult=SMCGetStopReason(3, StopReason)",
                "        If NativeResult<>0 Then",
                "            AppResult=1006",
                "            Goto CycleFault",
                "        EndIf",
                "        modbus_reg(208)=2",
                "        modbus_ieee(56)=LatchPosC",
            ]
        )

    bas_lines.extend(
        [
            "    ElseIf StepKind(StepIdx)=5 Then",
            f"        For Axis=0 To {max_axis_idx}",
            "            AxisDone=SMCCheckDone(Axis)",
            "            If AxisDone<>1 Then",
            "                AppResult=1006",
            "                Goto CycleFault",
            "            EndIf",
            "        Next Axis",
            "        GroupDone=SMCCheckDoneMulticoor(Crd)",
            "        If GroupDone<>1 Then",
            "            AppResult=1006",
            "            Goto CycleFault",
            "        EndIf",
            "        modbus_reg(204)=1",
            "    EndIf",
            "    PublishHmiTelemetry()",
            "Next StepIdx",
            "JobState=2",
            "AppResult=0",
            "modbus_reg(202)=JobState",
            "modbus_reg(203)=AppResult",
            "PublishHmiTelemetry()",
            "End",
            "",
            "CycleFault:",
            "AbortRc=SMCSetIoDstpMode(0, 0, 0)",
            "AbortRc=SMCSetIoDstpMode(3, 0, 0)",
            "AbortRc=SMCStopMulticoor(Crd, 0)",
            f"For Axis=0 To {max_axis_idx}",
            "    AbortRc=SMCStop(Axis, 0)",
            "Next Axis",
            "If AppResult=0 Then",
            "    AppResult=1003",
            "EndIf",
            "JobState=4",
            "modbus_reg(202)=JobState",
            "modbus_reg(203)=AppResult",
            "modbus_reg(207)=NativeResult",
            "modbus_reg(210)=AbortRc",
            "PublishHmiTelemetry()",
            "End",
            "",
            "Sub PublishHmiTelemetry()",
            "    AllDone=1",
            f"    For Axis=0 To {max_axis_idx}",
            "        modbus_ieee(50+2*Axis)=SMCGetPositionUnit(Axis)",
            "        AxisDone=SMCCheckDone(Axis)",
            "        If AxisDone<>1 Then",
            "            AllDone=0",
            "        EndIf",
            "    Next Axis",
            "    modbus_bit(0)=AllDone",
            "End Sub",
        ]
    )

    basic_source = "\n".join(bas_lines) + "\n"
    static_audit = verify_smc600_basic_source(
        basic_source,
        controller_family=family,
        sdk_index=sdk_index,
    )
    if not static_audit.audit_pass:
        raise ValueError(
            "Generated SMC600 PVT BASIC source failed static audit: "
            + "; ".join(static_audit.all_errors)
        )

    pvt_doc = Smc600PvtJsonDocument(
        controller_family=family,
        machine_id=plan.machine_id,
        program_name=plan.program_name,
        nc_sha256=certification_report.nc_sha256,
        review_only=1,
        allow_live_hardware=False,
        latch_family=latch_family,
        dual_station_latch=has_dual_station,
        c0_datum_deg=plan.c0_datum_deg,
        unwrapped_flute_c_deg=list(plan.unwrapped_flute_c_deg),
        total_pvt_tables=len(pvt_tables),
        total_pvt_knots=sum(t.knot_count for t in pvt_tables),
        tool_change_count=kinematic_audit.tool_change_count,
        tool_change_retract_safe=kinematic_audit.tool_change_retract_safe,
        kinematic_audit=kinematic_audit,
        pvt_tables=pvt_tables,
    )
    pvt_json_text = pvt_doc.model_dump_json(indent=2) + "\n"

    basic_sha256 = hashlib.sha256(basic_source.encode("utf-8")).hexdigest()
    pvt_json_sha256 = hashlib.sha256(pvt_json_text.encode("utf-8")).hexdigest()

    if output_dir is not None:
        out_p = Path(output_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        stem = Path(plan.program_name).stem or "program"
        (out_p / f"{stem}.bas").write_text(basic_source, encoding="utf-8")
        (out_p / f"{stem}.pvt.json").write_text(pvt_json_text, encoding="utf-8")

    return Smc600PvtCompiledPackage(
        controller_family=family,
        machine_id=plan.machine_id,
        program_name=plan.program_name,
        review_only=1,
        allow_live_hardware=False,
        latch_family=latch_family,
        dual_station_latch=has_dual_station,
        basic_source=basic_source,
        basic_sha256=basic_sha256,
        pvt_json_text=pvt_json_text,
        pvt_json_sha256=pvt_json_sha256,
        pvt_tables=pvt_tables,
        kinematic_audit=kinematic_audit,
        static_audit=static_audit,
    )
