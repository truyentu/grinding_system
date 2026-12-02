"""Parametric Multi-Pass End-Face Grinder CAM Synthesizer & SMC604/606 Motion Generator (M11.1).

Synthesizes collision-free, nicking-free, industrial end-face relief grinding cycles for:
- `mr_ae20_4axis_grinder` (4-axis `XY+C / Z`, fixed `-8 deg` tilted wheelhead)
- `custom_5axis_xyzbc_grinder` (5-axis `XY+B+C / Z`)
- Any compatible `v1.1` grinder `MachineManifest`

Supports:
- `Ø4–20 mm` end mills with `2/3/4+` equal or unequal `flute_c_angles_deg` + `c0_datum_deg`
  monotonically unwrapped along `C` (never wrapping `+358°` into `-2°`).
- Workspace `12V9`, `11V9`, `1A1` wheels with radial wear compensation (`effective_diameter_mm`).
- Multi-pass `Rough -> Finish -> Spark-Out` schedule per facet (`Primary` + optional `Secondary`
  behind exact `primary_land_width_mm`).
- Simultaneous emission of standard ISO `.nc` G-code, `SMC604/606` segment table (`T-profile`
  adhering to per-axis velocity/acceleration/deceleration/pulse caps, zero mixed `mm/deg` norm,
  `latch_mode="single_shot_in20"`), and closed-loop `run_grinder_cam_certification` verification.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from machine_sim.certification.grinder_cert_gate import (
    CertificationTargets,
    GrinderCertificationReport,
    run_grinder_cam_certification,
)
from machine_sim.certification.workspace_catalog import (
    DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
    GrinderToolRecipe,
    GrinderWheelRecipe,
    wheel_recipe_to_tool_definition,
)
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import (
    LinkSolid,
    build_link_solid,
    build_workpiece_blank_solid,
)
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.virtual_sensors import VirtualSensorEngine
from machine_sim.drivers.trajectory_player import (
    WORKPIECE_ID,
    FrameRecord,
    home_axes_for_manifest,
)
from machine_sim.plugins.grinding_subtractive import (
    GrindingSubtractivePlugin,
    _slice_manifold_to_ccw_segments_2d,
)
from machine_sim.tooling.tool_library import build_tool_link_solid

MotionDomain = Literal[
    "stationary",
    "xyz_linear_mm",
    "rotary_deg",
    "xyz_c_helical",
    "xyz_b_c_swept",
]
ProfileShape = Literal["stationary", "trapezoidal", "triangular"]
SegmentPhase = Literal[
    "home",
    "probe_approach",
    "probe_search_ltc0",
    "probe_search_ltc1",
    "probe_retract",
    "tool_change",
    "rotary_index",
    "pre_approach",
    "plunge_approach",
    "rough_pass",
    "finish_pass",
    "spark_out_pass",
    "faceoff_pass",
    "gullet_pass",
    "gash_pass",
    "helical_od_pass",
    "relief_pass",
    "corner_chamfer_pass",
    "retract",
    "return_home",
]
ControllerFamily = Literal["SMC604-BAS", "SMC606-BAS"]

_LINEAR_AXES = ("X", "Y", "Z")
_ROTARY_AXES = ("C", "B", "A")


class AxisMotionLimits(BaseModel):
    """Per-axis physical velocity, acceleration, deceleration, and pulse-rate limits."""

    model_config = ConfigDict(extra="ignore")

    max_vel: float = Field(gt=0.0)
    max_acc: float = Field(gt=0.0)
    max_dec: float = Field(gt=0.0)
    pulse_equiv: float = Field(default=1000.0, gt=0.0)
    max_pulse_hz: float = Field(default=400000.0, gt=0.0)


class EndfaceCamParams(BaseModel):
    """Process & cutting technology parameters for multi-pass end-face relief grinding."""

    model_config = ConfigDict(extra="ignore")

    rough_stock_mm: float = Field(default=0.10, ge=0.0, le=2.0)
    rough_passes: int = Field(default=2, ge=0, le=25)
    finish_passes: int = Field(default=1, ge=1, le=15)
    spark_out_passes: int = Field(default=1, ge=0, le=10)
    cut_feed_mm_min: float = Field(default=240.0, gt=1.0, le=10000.0)
    plunge_feed_mm_min: float = Field(default=120.0, gt=1.0, le=5000.0)
    rapid_linear_mm_min: float = Field(default=3000.0, gt=10.0, le=30000.0)
    rotary_index_deg_s: float = Field(default=90.0, gt=1.0, le=720.0)
    probe_feed_mm_min: float = Field(default=60.0, gt=1.0, le=600.0)
    safe_retract_mm: float = Field(default=12.0, ge=2.0, le=80.0)
    tacc_s: float = Field(default=0.08, gt=0.0, le=5.0)
    tdec_s: float = Field(default=0.08, gt=0.0, le=5.0)
    include_setter_probe: bool = True


class TProfileTiming(BaseModel):
    """Exact rest-to-rest T-profile evaluation result without mixed `mm/deg` norms."""

    motion_domain: MotionDomain
    distance_mm: float
    rotary_span_deg: float
    requested_speed: float
    capped_speed: float
    peak_speed: float
    profile_shape: ProfileShape
    tacc_s: float
    tdec_s: float
    segment_time_s: float


class Smc606MotionSegment(BaseModel):
    """Single bench-safe `SMC604/606` motion/probe segment (`XYZ` mm + unwrapped `C` deg)."""

    model_config = ConfigDict(extra="ignore")

    segment_index: int
    phase: SegmentPhase
    motion_domain: MotionDomain
    flute_index: Optional[int] = None
    facet_kind: Optional[
        Literal["primary", "secondary", "gullet", "gash", "faceoff", "rake_flute", "corner_chamfer"]
    ] = None
    pass_index: Optional[int] = None
    active_pocket: Optional[str] = None
    active_wheel_id: Optional[str] = None
    start_axes: Dict[str, float]
    target_axes: Dict[str, float]
    delta_axes: Dict[str, float]
    distance_mm: float
    rotary_span_deg: float
    requested_speed: float
    capped_speed: float
    peak_speed: float
    profile_shape: ProfileShape
    tacc_s: float
    tdec_s: float
    segment_time_s: float
    spindle_on: bool
    is_rapid: bool
    arm_probe: bool
    latch_mode: Optional[
        Literal["single_shot_in20", "single_shot_in21", "dual_station_in20_in21"]
    ] = None
    gcode_line: Optional[int] = None


class Smc606MotionPlan(BaseModel):
    """Complete `SMC604/606` motion & probe segment table (`allow_live_hardware=False`)."""

    model_config = ConfigDict(extra="ignore")

    schema_version: Literal["smc606_motion_plan.v1"] = "smc606_motion_plan.v1"
    controller_family: ControllerFamily
    machine_id: str
    program_name: str
    allow_live_hardware: Literal[False] = False
    latch_mode: Literal[
        "single_shot_in20", "single_shot_in21", "dual_station_in20_in21"
    ] = "single_shot_in20"
    feed_metric_policy: Literal[
        "per_domain_no_mixed_mm_deg",
        "helical_contact_arc_mm_pvt",
        "swept_5axis_contact_arc_mm_pvt",
        "pvt_common_timebase_contact_arc_mm",
    ] = "per_domain_no_mixed_mm_deg"
    c0_datum_deg: float
    unwrapped_flute_c_deg: List[float]
    wheel_pockets: Dict[str, str] = Field(default_factory=dict)
    manual_wheelhead_swivel_deg: Optional[float] = None
    axis_limits: Dict[str, AxisMotionLimits]
    total_segments: int
    total_cycle_time_s: float
    segments: List[Smc606MotionSegment]


@dataclass
class EndfaceCamSynthesisResult:
    """Bundled output of `synthesize_endface_cam`."""

    gcode_text: str
    smc606_plan: Smc606MotionPlan
    params: EndfaceCamParams
    certification_report: GrinderCertificationReport
    stl_bytes: bytes
    markdown_report: str
    frames: List[FrameRecord]
    plugin: GrindingSubtractivePlugin


def unwrap_flute_c_angles_deg(
    flute_angles_deg: Sequence[float],
    c0_datum_deg: float = 0.0,
) -> List[float]:
    """Monotonically unwrap logical flute C angles after adding manual `C0` datum.

    Preserves exact signed `C0` datum (never converting `+358°` into `-2°`) and ensures
    each subsequent flute angle advances monotonically (`next >= prev`) without wrapping
    across `360° -> 0°`.
    """
    if not flute_angles_deg:
        return []
    c0 = float(c0_datum_deg)
    unwrapped: List[float] = []
    for raw_a in flute_angles_deg:
        cand = c0 + float(raw_a)
        if unwrapped:
            prev = unwrapped[-1]
            while cand < prev - 1e-6:
                cand += 360.0
        unwrapped.append(round(cand, 6))
    return unwrapped


def default_axis_limits_for_manifest(manifest: MachineManifest) -> Dict[str, AxisMotionLimits]:
    """Return conservative industrial velocity/accel/pulse limits per configured axis."""
    limits: Dict[str, AxisMotionLimits] = {}
    for ax in manifest.axis_mapping:
        if ax in _LINEAR_AXES:
            limits[ax] = AxisMotionLimits(
                max_vel=60.0,
                max_acc=400.0,
                max_dec=400.0,
                pulse_equiv=1000.0,
                max_pulse_hz=400000.0,
            )
        else:
            limits[ax] = AxisMotionLimits(
                max_vel=180.0,
                max_acc=1200.0,
                max_dec=1200.0,
                pulse_equiv=200.0,
                max_pulse_hz=400000.0,
            )
    return limits


def _eval_scalar_t_profile(
    length: float,
    capped_speed: float,
    tacc_s: float,
    tdec_s: float,
) -> Tuple[float, float, ProfileShape]:
    """Evaluate exact rest-to-rest T-profile matching `tools/smc600/validation.mjs`."""
    if length <= 1e-12:
        return 0.0, 0.0, "stationary"
    d_crit = 0.5 * capped_speed * (tacc_s + tdec_s)
    if length >= d_crit - 1e-15:
        dur = (length / capped_speed) + 0.5 * (tacc_s + tdec_s)
        return dur, capped_speed, "trapezoidal"
    v_peak = math.sqrt(2.0 * length * capped_speed / (tacc_s + tdec_s))
    dur = v_peak * (tacc_s + tdec_s) / capped_speed
    return dur, v_peak, "triangular"


def _cap_domain_vector_speed(
    deltas: Mapping[str, float],
    domain_length: float,
    requested_speed: float,
    axis_limits: Mapping[str, AxisMotionLimits],
    tacc_s: float,
    tdec_s: float,
) -> float:
    """Clamp vector speed against per-axis `max_vel`, `max_acc*Ta`, `max_dec*Td`, and `pulse_hz/equiv`."""
    if domain_length <= 1e-12:
        return 0.0
    cap = float(requested_speed)
    for ax, d_val in deltas.items():
        deriv = abs(float(d_val)) / domain_length
        if deriv <= 1e-12:
            continue
        lim = axis_limits.get(ax)
        if lim is None:
            continue
        cap = min(
            cap,
            float(lim.max_vel) / deriv,
            (float(lim.max_acc) * tacc_s) / deriv,
            (float(lim.max_dec) * tdec_s) / deriv,
            float(lim.max_pulse_hz) / (float(lim.pulse_equiv) * deriv),
        )
    return max(1e-9, cap)


def compute_t_profile_timing(
    delta_axes: Mapping[str, float],
    *,
    requested_linear_speed_mm_s: float,
    requested_rotary_speed_deg_s: float,
    axis_limits: Mapping[str, AxisMotionLimits],
    tacc_s: float = 0.08,
    tdec_s: float = 0.08,
) -> TProfileTiming:
    """Compute rest-to-rest T-profile segment timing WITHOUT ever mixing `mm` and `deg` norms."""
    if requested_linear_speed_mm_s <= 0.0 or requested_rotary_speed_deg_s <= 0.0:
        raise ValueError("Requested linear and rotary speeds must be strictly positive")
    if tacc_s <= 0.0 or tdec_s <= 0.0:
        raise ValueError("tacc_s and tdec_s must be strictly positive")

    lin_deltas = {ax: float(delta_axes.get(ax, 0.0)) for ax in _LINEAR_AXES if ax in delta_axes}
    rot_deltas = {
        ax: float(delta_axes.get(ax, 0.0))
        for ax in delta_axes
        if ax not in _LINEAR_AXES
    }

    dist_mm = math.hypot(
        lin_deltas.get("X", 0.0),
        lin_deltas.get("Y", 0.0),
        lin_deltas.get("Z", 0.0),
    )
    rot_span_deg = max((abs(v) for v in rot_deltas.values()), default=0.0)

    has_lin = dist_mm > 1e-9
    has_rot = rot_span_deg > 1e-9

    if (not has_lin) and (not has_rot):
        return TProfileTiming(
            motion_domain="stationary",
            distance_mm=0.0,
            rotary_span_deg=0.0,
            requested_speed=0.0,
            capped_speed=0.0,
            peak_speed=0.0,
            profile_shape="stationary",
            tacc_s=float(tacc_s),
            tdec_s=float(tdec_s),
            segment_time_s=0.0,
        )

    if has_lin and (not has_rot):
        v_cap = _cap_domain_vector_speed(
            lin_deltas,
            dist_mm,
            requested_linear_speed_mm_s,
            axis_limits,
            tacc_s,
            tdec_s,
        )
        dur, v_peak, shape = _eval_scalar_t_profile(dist_mm, v_cap, tacc_s, tdec_s)
        return TProfileTiming(
            motion_domain="xyz_linear_mm",
            distance_mm=round(dist_mm, 12),
            rotary_span_deg=0.0,
            requested_speed=round(float(requested_linear_speed_mm_s), 12),
            capped_speed=round(v_cap, 12),
            peak_speed=round(v_peak, 12),
            profile_shape=shape,
            tacc_s=float(tacc_s),
            tdec_s=float(tdec_s),
            segment_time_s=round(dur, 12),
        )

    if has_rot and (not has_lin):
        w_cap = _cap_domain_vector_speed(
            rot_deltas,
            rot_span_deg,
            requested_rotary_speed_deg_s,
            axis_limits,
            tacc_s,
            tdec_s,
        )
        dur, w_peak, shape = _eval_scalar_t_profile(rot_span_deg, w_cap, tacc_s, tdec_s)
        return TProfileTiming(
            motion_domain="rotary_deg",
            distance_mm=0.0,
            rotary_span_deg=round(rot_span_deg, 12),
            requested_speed=round(float(requested_rotary_speed_deg_s), 12),
            capped_speed=round(w_cap, 12),
            peak_speed=round(w_peak, 12),
            profile_shape=shape,
            tacc_s=float(tacc_s),
            tdec_s=float(tdec_s),
            segment_time_s=round(dur, 12),
        )

    # Fallback if a caller tests combined XYZ + rotary: evaluate strictly per-domain and take
    # the synchronized ceiling max(T_xyz, T_rot) — NEVER hypot(dx_mm, dy_mm, dz_mm, dc_deg)!
    v_cap = _cap_domain_vector_speed(
        lin_deltas, dist_mm, requested_linear_speed_mm_s, axis_limits, tacc_s, tdec_s
    )
    t_lin, vp_lin, sh_lin = _eval_scalar_t_profile(dist_mm, v_cap, tacc_s, tdec_s)

    w_cap = _cap_domain_vector_speed(
        rot_deltas, rot_span_deg, requested_rotary_speed_deg_s, axis_limits, tacc_s, tdec_s
    )
    t_rot, vp_rot, sh_rot = _eval_scalar_t_profile(rot_span_deg, w_cap, tacc_s, tdec_s)

    if t_rot >= t_lin:
        return TProfileTiming(
            motion_domain="rotary_deg",
            distance_mm=round(dist_mm, 12),
            rotary_span_deg=round(rot_span_deg, 12),
            requested_speed=round(float(requested_rotary_speed_deg_s), 12),
            capped_speed=round(w_cap, 12),
            peak_speed=round(vp_rot, 12),
            profile_shape=sh_rot,
            tacc_s=float(tacc_s),
            tdec_s=float(tdec_s),
            segment_time_s=round(t_rot, 12),
        )
    return TProfileTiming(
        motion_domain="xyz_linear_mm",
        distance_mm=round(dist_mm, 12),
        rotary_span_deg=round(rot_span_deg, 12),
        requested_speed=round(float(requested_linear_speed_mm_s), 12),
        capped_speed=round(v_cap, 12),
        peak_speed=round(vp_lin, 12),
        profile_shape=sh_lin,
        tacc_s=float(tacc_s),
        tdec_s=float(tdec_s),
        segment_time_s=round(t_lin, 12),
    )


def compute_helical_t_profile_timing(
    delta_axes: Mapping[str, float],
    *,
    effective_diameter_mm: float,
    requested_contact_speed_mm_s: float,
    axis_limits: Mapping[str, AxisMotionLimits],
    tacc_s: float = 0.08,
    tdec_s: float = 0.08,
) -> TProfileTiming:
    """Compute exact rest-to-rest T-profile timing for simultaneous `XYZ+C` helical segments.

    Measures physical 3D peripheral contact arc length in pure `mm`:
        L_contact_mm = sqrt(dX^2 + dY^2 + dZ^2 + (0.5 * D_eff * dC_rad)^2)
    and clamps contact speed against every active axis's velocity, acceleration, deceleration,
    and pulse-rate limit (`max_pulse_hz / pulse_equiv`) without ever mixing raw `mm` and `deg`.
    """
    if effective_diameter_mm <= 0.0:
        raise ValueError(f"effective_diameter_mm must be > 0, got {effective_diameter_mm}")
    if requested_contact_speed_mm_s <= 0.0:
        raise ValueError("requested_contact_speed_mm_s must be strictly positive")
    if tacc_s <= 0.0 or tdec_s <= 0.0:
        raise ValueError("tacc_s and tdec_s must be strictly positive")

    dx = float(delta_axes.get("X", 0.0))
    dy = float(delta_axes.get("Y", 0.0))
    dz = float(delta_axes.get("Z", 0.0))
    lin_dist_mm = math.hypot(dx, dy, dz)

    rot_deltas = {
        ax: float(delta_axes.get(ax, 0.0))
        for ax in delta_axes
        if ax not in _LINEAR_AXES
    }
    rot_span_deg = max((abs(v) for v in rot_deltas.values()), default=0.0)
    dc_deg = abs(float(delta_axes.get("C", 0.0)))
    arc_c_mm = 0.5 * float(effective_diameter_mm) * math.radians(dc_deg)
    contact_len_mm = math.hypot(lin_dist_mm, arc_c_mm)

    if contact_len_mm <= 1e-9 or lin_dist_mm <= 1e-9 or dc_deg <= 1e-9:
        return compute_t_profile_timing(
            delta_axes,
            requested_linear_speed_mm_s=requested_contact_speed_mm_s,
            requested_rotary_speed_deg_s=max(
                1.0,
                math.degrees(requested_contact_speed_mm_s / (0.5 * float(effective_diameter_mm))),
            ),
            axis_limits=axis_limits,
            tacc_s=tacc_s,
            tdec_s=tdec_s,
        )

    v_cap = _cap_domain_vector_speed(
        {ax: float(v) for ax, v in delta_axes.items()},
        contact_len_mm,
        requested_contact_speed_mm_s,
        axis_limits,
        tacc_s,
        tdec_s,
    )
    dur, v_peak, shape = _eval_scalar_t_profile(contact_len_mm, v_cap, tacc_s, tdec_s)
    return TProfileTiming(
        motion_domain="xyz_c_helical",
        distance_mm=round(contact_len_mm, 12),
        rotary_span_deg=round(rot_span_deg, 12),
        requested_speed=round(float(requested_contact_speed_mm_s), 12),
        capped_speed=round(v_cap, 12),
        peak_speed=round(v_peak, 12),
        profile_shape=shape,
        tacc_s=float(tacc_s),
        tdec_s=float(tdec_s),
        segment_time_s=round(dur, 12),
    )


def compute_swept_5axis_t_profile_timing(
    delta_axes: Mapping[str, float],
    *,
    effective_radius_mm: float,
    nose_radius_mm: float,
    requested_contact_speed_mm_s: float,
    axis_limits: Mapping[str, AxisMotionLimits],
    tacc_s: float = 0.08,
    tdec_s: float = 0.08,
) -> TProfileTiming:
    """Compute exact rest-to-rest T-profile timing for simultaneous 5-axis `XYZ+B+C` swept moves.

    Measures physical 3D wheel-workpiece contact arc length in pure `mm`:
        L_contact_mm = sqrt(dX^2 + dY^2 + dZ^2 + (r_eff * dC_rad)^2 + (R_nose * dB_rad)^2)
    and clamps contact speed against every active axis's velocity, acceleration, deceleration,
    and pulse-rate limit (`max_pulse_hz / pulse_equiv`) without mixing raw `mm` and `deg`.
    """
    if requested_contact_speed_mm_s <= 0.0:
        raise ValueError("requested_contact_speed_mm_s must be strictly positive")
    if tacc_s <= 0.0 or tdec_s <= 0.0:
        raise ValueError("tacc_s and tdec_s must be strictly positive")

    dx = float(delta_axes.get("X", 0.0))
    dy = float(delta_axes.get("Y", 0.0))
    dz = float(delta_axes.get("Z", 0.0))
    lin_dist_mm = math.hypot(dx, dy, dz)

    rot_deltas = {
        ax: float(delta_axes.get(ax, 0.0))
        for ax in delta_axes
        if ax not in _LINEAR_AXES
    }
    rot_span_deg = max((abs(v) for v in rot_deltas.values()), default=0.0)
    dc_deg = abs(float(delta_axes.get("C", 0.0)))
    db_deg = abs(float(delta_axes.get("B", 0.0)))

    r_eff = max(0.35, float(effective_radius_mm))
    r_nose = max(0.35, float(nose_radius_mm))
    arc_c_mm = r_eff * math.radians(dc_deg)
    arc_b_mm = r_nose * math.radians(db_deg)
    contact_len_mm = math.sqrt(lin_dist_mm * lin_dist_mm + arc_c_mm * arc_c_mm + arc_b_mm * arc_b_mm)

    if contact_len_mm <= 1e-9 or (db_deg <= 1e-6 and dc_deg <= 1e-6):
        return compute_t_profile_timing(
            delta_axes,
            requested_linear_speed_mm_s=requested_contact_speed_mm_s,
            requested_rotary_speed_deg_s=max(1.0, math.degrees(requested_contact_speed_mm_s / r_nose)),
            axis_limits=axis_limits,
            tacc_s=tacc_s,
            tdec_s=tdec_s,
        )

    v_cap = _cap_domain_vector_speed(
        {ax: float(v) for ax, v in delta_axes.items()},
        contact_len_mm,
        requested_contact_speed_mm_s,
        axis_limits,
        tacc_s,
        tdec_s,
    )
    dur, v_peak, shape = _eval_scalar_t_profile(contact_len_mm, v_cap, tacc_s, tdec_s)
    return TProfileTiming(
        motion_domain="xyz_b_c_swept",
        distance_mm=round(contact_len_mm, 12),
        rotary_span_deg=round(rot_span_deg, 12),
        requested_speed=round(float(requested_contact_speed_mm_s), 12),
        capped_speed=round(v_cap, 12),
        peak_speed=round(v_peak, 12),
        profile_shape=shape,
        tacc_s=float(tacc_s),
        tdec_s=float(tdec_s),
        segment_time_s=round(dur, 12),
    )


def _bounded_limits_map(manifest: MachineManifest) -> Dict[str, Tuple[float, float]]:
    out: Dict[str, Tuple[float, float]] = {}
    for ax, jid in manifest.axis_mapping.items():
        try:
            j = manifest.get_joint(jid)
        except KeyError:
            continue
        if (not j.continuous) and j.limits is not None:
            out[ax] = (float(j.limits[0]), float(j.limits[1]))
    return out


def _clamp_within_limits(
    val: float,
    bounds: Optional[Tuple[float, float]],
    margin: float = 1.0,
) -> float:
    if bounds is None:
        return val
    lo, hi = bounds
    if hi - lo <= 2.0 * margin:
        return 0.5 * (lo + hi)
    return max(lo + margin, min(hi - margin, val))


def _solve_xyz_for_contact(
    solver: KinematicTreeSolver,
    rotary_axes: Mapping[str, float],
    wheel_local_pt: np.ndarray,
    wp_local_pt: np.ndarray,
) -> Tuple[float, float, float]:
    """Solve exact `(X, Y, Z)` placing `wheel_local_pt` onto `wp_local_pt` in world SE(3)."""
    q_base: Dict[str, float] = {"X": 0.0, "Y": 0.0, "Z": 0.0}
    for k, v in rotary_axes.items():
        q_base[k] = float(v)

    def _gap(q_map: Mapping[str, float]) -> np.ndarray:
        st = solver.solve(q_map, enforce_limits=False)
        tg = st.link_poses["grinding_wheel"]
        tw = st.mount_poses["workpiece"]
        pw_wheel = tg[:3, :3] @ wheel_local_pt + tg[:3, 3]
        pw_wp = tw[:3, :3] @ wp_local_pt + tw[:3, 3]
        return pw_wheel - pw_wp

    g0 = _gap(q_base)
    jac = np.zeros((3, 3), dtype=np.float64)
    for col_i, ax in enumerate(("X", "Y", "Z")):
        qp = dict(q_base)
        qp[ax] = 1.0
        jac[:, col_i] = _gap(qp) - g0

    sol = np.linalg.solve(jac, -g0)
    return float(sol[0]), float(sol[1]), float(sol[2])


def _solve_collision_free_setter_probe(
    manifest: MachineManifest,
    solver: KinematicTreeSolver,
    collision: CollisionEngine,
    sensors: VirtualSensorEngine,
    setter_solid: LinkSolid,
    workpiece_solid: LinkSolid,
    c_probe_deg: float,
) -> Optional[Tuple[Dict[str, float], Dict[str, float]]]:
    """Compute collision-free `(q_approach, q_search)` for `LTC0_TOOL_SETTER` (`IN20`)."""
    if not manifest.virtual_sensors or "workpiece" not in manifest.mounts:
        return None
    if not all(ax in manifest.axis_mapping for ax in ("X", "Y", "Z")):
        return None

    sensor_spec = manifest.virtual_sensors[0]
    sensor_link = sensor_spec.sensor_link
    home = home_axes_for_manifest(manifest)
    q0: Dict[str, float] = {}
    for ax in manifest.axis_mapping:
        if ax in ("X", "Y", "Z", "B", "A"):
            q0[ax] = 0.0
        elif ax == "C":
            q0[ax] = float(c_probe_deg)
        else:
            q0[ax] = float(home.get(ax, 0.0))

    st0 = solver.solve(q0, enforce_limits=False)
    if sensor_link not in st0.link_poses or "workpiece" not in st0.mount_poses:
        return None

    z_tip = float(workpiece_solid.local_bounds[1][2])
    r_wp = max(0.5, float(workpiece_solid.local_bounds[1][0]))
    setter_center_local = np.asarray(setter_solid.local_center, dtype=np.float64)

    def _center_gap(q_map: Mapping[str, float]) -> np.ndarray:
        st = solver.solve(q_map, enforce_limits=False)
        p_wp = (
            st.mount_poses["workpiece"][:3, :3] @ np.array([0.0, 0.0, z_tip], dtype=np.float64)
            + st.mount_poses["workpiece"][:3, 3]
        )
        p_st = (
            st.link_poses[sensor_link][:3, :3] @ setter_center_local
            + st.link_poses[sensor_link][:3, 3]
        )
        return p_wp - p_st

    g0 = _center_gap(q0)
    jac = np.zeros((3, 3), dtype=np.float64)
    for col_i, ax in enumerate(("X", "Y", "Z")):
        qp = dict(q0)
        qp[ax] = 1.0
        jac[:, col_i] = _center_gap(qp) - g0

    q_center_sol, *_ = np.linalg.lstsq(jac, -g0, rcond=None)
    bounds_map = _bounded_limits_map(manifest)
    overtravel_budget = min(0.65, 0.45 * float(sensor_spec.overtravel_limit_mm))

    # Candidate radial offsets in (Y, Z) away from wheel center (0, 0) for large wheel clearance
    max_ecc = min(3.8, 3.0 + 0.5 * r_wp)
    candidates_yz = [
        (0.0, 0.0),
        (-0.75 * max_ecc, -0.35 * max_ecc),
        (-max_ecc, -0.45 * max_ecc),
    ]
    armed_set = {s.id for s in manifest.virtual_sensors}

    for dy_off, dz_off in candidates_yz:
        q_al = dict(q0)
        q_al["X"] = 0.0
        q_al["Y"] = float(q_center_sol[1]) + dy_off
        q_al["Z"] = float(q_center_sol[2]) + dz_off

        if any(
            ax in bounds_map and (q_al[ax] < bounds_map[ax][0] + 0.5 or q_al[ax] > bounds_map[ax][1] - 0.5)
            for ax in ("Y", "Z")
        ):
            continue

        st_al = solver.solve(q_al, enforce_limits=False)
        tw_al = st_al.mount_poses["workpiece"]
        ts_al = st_al.link_poses[sensor_link]
        work_z_w = tw_al[:3, :3] @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
        work_z_w = work_z_w / max(1e-12, float(np.linalg.norm(work_z_w)))

        wp_verts_w = workpiece_solid.trimesh.vertices @ tw_al[:3, :3].T + tw_al[:3, 3]
        st_verts_w = setter_solid.trimesh.vertices @ ts_al[:3, :3].T + ts_al[:3, 3]

        wp_front0 = float(np.max(wp_verts_w @ work_z_w))
        st_front0 = float(np.min(st_verts_w @ work_z_w))
        dx_dqx = float(np.dot(jac[:, 0], work_z_w))
        if abs(dx_dqx) <= 1e-6:
            continue

        q_x_touch = (st_front0 - wp_front0) / dx_dqx
        sign_x = 1.0 if dx_dqx > 0.0 else -1.0

        q_app = dict(q_al)
        q_app["X"] = round(q_x_touch - sign_x * 4.5, 5)
        q_srch = dict(q_al)
        q_srch["X"] = round(q_x_touch + sign_x * overtravel_budget, 5)

        if "X" in bounds_map:
            x_lo, x_hi = bounds_map["X"]
            if q_app["X"] < x_lo + 0.5 or q_app["X"] > x_hi - 0.5:
                continue
            if q_srch["X"] < x_lo + 0.5 or q_srch["X"] > x_hi - 0.5:
                continue

        col_app = collision.check(
            solver.solve(q_app, enforce_limits=False),
            ProcessIOState(spindle_on=False, is_rapid=True),
        )
        if col_app.has_fatal_crash:
            continue

        probe_io = ProcessIOState(
            spindle_on=False,
            is_rapid=False,
            armed_probes=set(armed_set),
        )
        col_srch = collision.check(solver.solve(q_srch, enforce_limits=False), probe_io)
        if col_srch.has_fatal_crash:
            continue

        ev = sensors.check_step(q_app, q_srch, probe_io, auto_disarm=False)
        if ev is not None and (not ev.overtravel_exceeded):
            return q_app, q_srch

    return None


def _build_multipass_schedule(
    params: EndfaceCamParams,
) -> List[Tuple[Literal["rough_pass", "finish_pass", "spark_out_pass"], float]]:
    """Build ordered `(pass_phase, axial_backoff_mm)` list ending at `0.0 mm` datum."""
    schedule: List[Tuple[Literal["rough_pass", "finish_pass", "spark_out_pass"], float]] = []
    stock = float(params.rough_stock_mm)
    n_rough = int(params.rough_passes)
    n_fin = int(params.finish_passes)
    n_spark = int(params.spark_out_passes)

    if stock <= 1e-9:
        for _ in range(n_rough):
            schedule.append(("rough_pass", 0.0))
        for _ in range(n_fin):
            schedule.append(("finish_pass", 0.0))
    elif n_rough == 0:
        for idx in range(1, n_fin + 1):
            rem = stock * float(n_fin - idx) / float(n_fin)
            schedule.append(("finish_pass", round(max(0.0, rem), 6)))
    else:
        fin_stock = min(0.025 * float(n_fin), 0.30 * stock)
        rough_span = max(0.0, stock - fin_stock)
        for idx in range(1, n_rough + 1):
            rem = fin_stock + rough_span * float(n_rough - idx) / float(n_rough)
            schedule.append(("rough_pass", round(max(0.0, rem), 6)))
        for idx in range(1, n_fin + 1):
            rem = fin_stock * float(n_fin - idx) / float(n_fin)
            schedule.append(("finish_pass", round(max(0.0, rem), 6)))

    for _ in range(n_spark):
        schedule.append(("spark_out_pass", 0.0))
    return schedule


def _extract_exact_4axis_wheel_contact_local(
    wheel_solid: LinkSolid,
    z_front: float,
    r_front_inner: float,
    r_front_outer: float,
    r_slice: float,
    sign_wheel_x_in_u: float,
    sign_wheel_y_in_n: float,
) -> np.ndarray:
    """Extract the exact tessellated leading rim vertex on the slice plane `y_w = ±r_y_contact`."""
    margin_y = min(0.45, max(0.18, 0.28 * r_slice))
    r_y_contact = max(r_front_inner + 0.35, r_front_outer - margin_y)
    y_target = -sign_wheel_y_in_n * r_y_contact

    segs = _slice_manifold_to_ccw_segments_2d(
        wheel_solid.manifold,
        origin=np.array([0.0, y_target, 0.0], dtype=np.float64),
        normal=np.array([0.0, 1.0, 0.0], dtype=np.float64),
        u_axis=np.array([1.0, 0.0, 0.0], dtype=np.float64),
        v_axis=np.array([0.0, 0.0, 1.0], dtype=np.float64),
    )
    if segs.shape[0] > 0:
        pts = segs.reshape(-1, 2)
        front_pts = pts[np.abs(pts[:, 1] - z_front) <= 0.05]
        if front_pts.shape[0] > 0:
            x_lead = (
                float(np.min(front_pts[:, 0]))
                if sign_wheel_x_in_u >= 0.0
                else float(np.max(front_pts[:, 0]))
            )
            return np.array([x_lead, y_target, z_front], dtype=np.float64)

    x_chord = math.sqrt(max(0.0, r_front_outer * r_front_outer - r_y_contact * r_y_contact))
    x_lead_fallback = -sign_wheel_x_in_u * x_chord
    return np.array([x_lead_fallback, y_target, z_front], dtype=np.float64)


def _infer_4axis_workhead_ref_azimuth_deg(
    manifest: MachineManifest,
    solver: KinematicTreeSolver,
) -> Tuple[float, float]:
    """Return `(phi_wh_ref_deg, c_joint_sign)` matching `grinder_cert_gate` slice convention."""
    c_joint_sign = 1.0
    if "C" in manifest.axis_mapping:
        try:
            c_joint_sign = float(manifest.get_joint(manifest.axis_mapping["C"]).sign)
        except KeyError:
            c_joint_sign = 1.0

    q_zero = {ax: 0.0 for ax in manifest.axis_mapping}
    kin_st = solver.solve(q_zero, enforce_limits=False)
    z_col = kin_st.work_to_tool[:3, 2]
    n_f = z_col if float(z_col[2]) >= 0.0 else -z_col
    horiz = math.hypot(float(n_f[0]), float(n_f[1]))
    if horiz <= 1e-4:
        return 90.0, c_joint_sign
    ux = float(n_f[0]) / horiz
    uy = float(n_f[1]) / horiz
    phi_wh = math.degrees(math.atan2(-ux, uy)) % 360.0
    return phi_wh, c_joint_sign


def synthesize_endface_cam(
    manifest: MachineManifest,
    tool_recipe: GrinderToolRecipe,
    *,
    wheel_recipe: Optional[GrinderWheelRecipe] = None,
    params: Optional[EndfaceCamParams] = None,
    targets: Optional[CertificationTargets] = None,
    machine_dir: Optional[Union[str, Path]] = None,
    program_name: Optional[str] = None,
    max_steps_per_block: int = 4,
    output_dir: Optional[Union[str, Path]] = None,
    wheel_library_dir: Path = DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
) -> EndfaceCamSynthesisResult:
    """Synthesize multi-pass `.nc` + `SMC604/606` motion plan and certify `verdict == 'PASS'`."""
    if manifest.machine_category != "grinder" or not any(
        lk.id == "grinding_wheel" for lk in manifest.links
    ):
        raise ValueError(f"Machine '{manifest.machine_id}' is not a valid grinder manifest")

    cfg = params if params is not None else EndfaceCamParams()
    base_dir = (
        Path(machine_dir)
        if machine_dir is not None
        else (Path(__file__).resolve().parents[4] / "machines" / manifest.machine_id)
    )
    resolved_prog_name = (
        (program_name or "").strip()
        or f"m11_{manifest.machine_id}_{tool_recipe.recipe_id}.nc"
    )

    # 1. Build solids with optional workspace wheel + radial wear compensation
    solids: Dict[str, LinkSolid] = {
        lk.id: build_link_solid(lk, base_dir=base_dir) for lk in manifest.links
    }
    if wheel_recipe is not None:
        w_def = wheel_recipe_to_tool_definition(wheel_recipe)
        solids["grinding_wheel"] = build_tool_link_solid(w_def)

    w_solid = solids["grinding_wheel"]
    wp_solid = build_workpiece_blank_solid(
        diameter_mm=tool_recipe.effective_diameter_mm,
        length_mm=tool_recipe.effective_length_mm,
        stickout_mm=tool_recipe.effective_stickout_mm,
    )

    solver = KinematicTreeSolver(manifest)
    collision = CollisionEngine(manifest, solids)
    sensors = VirtualSensorEngine(manifest, solver, solids)
    collision.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
    sensors.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")

    home = home_axes_for_manifest(manifest)
    bounds_map = _bounded_limits_map(manifest)
    axis_limits = default_axis_limits_for_manifest(manifest)
    has_b = "B" in manifest.axis_mapping
    controller_family: ControllerFamily = "SMC606-BAS" if has_b else "SMC604-BAS"

    # 2. Unwrap flute C angles monotonically with C0 datum
    unwrapped_c = unwrap_flute_c_angles_deg(
        tool_recipe.flute_c_angles_deg,
        c0_datum_deg=tool_recipe.c0_datum_deg,
    )
    effective_recipe = tool_recipe.model_copy(
        update={
            "c0_datum_deg": float(tool_recipe.c0_datum_deg),
            "flute_c_angles_deg": [
                round(c_val - float(tool_recipe.c0_datum_deg), 6) for c_val in unwrapped_c
            ],
        }
    )

    # 3. Inspect grinding wheel flat front abrasive annulus at z = z_front
    q_zero = {ax: 0.0 for ax in manifest.axis_mapping}
    st_zero = solver.solve(q_zero, enforce_limits=False)
    tw_zero = st_zero.mount_poses["workpiece"]
    tg_zero = st_zero.link_poses["grinding_wheel"]
    work_z_w = tw_zero[:3, :3] @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
    wheel_z_w = tg_zero[:3, 2]

    w_verts = w_solid.trimesh.vertices
    use_z_max = float(np.dot(wheel_z_w, -work_z_w)) >= 0.0
    z_front = float(np.max(w_verts[:, 2])) if use_z_max else float(np.min(w_verts[:, 2]))
    front_band = w_verts[np.abs(w_verts[:, 2] - z_front) <= 0.05]
    if len(front_band) == 0:
        front_band = w_verts
    radii_front = np.hypot(front_band[:, 0], front_band[:, 1])
    r_front_outer = float(np.max(radii_front))
    r_front_inner = float(np.min(radii_front))

    d_eff = float(effective_recipe.effective_diameter_mm)
    r_tool = 0.5 * d_eff
    r_slice = (
        float(targets.slice_radius_mm)
        if (targets is not None and targets.slice_radius_mm is not None)
        else 0.375 * d_eff
    )
    u_chord = math.sqrt(max(0.25, r_tool * r_tool - r_slice * r_slice))
    stickout = float(effective_recipe.effective_stickout_mm)
    z_apex_clean = stickout - 0.002

    p_deg = (
        float(targets.target_primary_clearance_deg)
        if targets is not None
        else float(effective_recipe.primary_clearance_deg)
    )
    s_deg: Optional[float]
    if targets is not None:
        s_deg = (
            float(targets.target_secondary_clearance_deg)
            if targets.target_secondary_clearance_deg is not None
            else None
        )
    else:
        s_deg = (
            float(effective_recipe.secondary_clearance_deg)
            if effective_recipe.secondary_clearance_deg is not None
            else None
        )
    land_w = (
        float(targets.target_land_width_mm)
        if targets is not None
        else float(effective_recipe.primary_land_width_mm)
    )

    pass_schedule = _build_multipass_schedule(cfg)

    # 4. Stateful G-code & SMC604/606 segment emitter (strictly pure-domain moves!)
    lines: List[str] = [
        f"(MachineSim Studio M11 Certified Parametric End-Face CAM - {manifest.machine_id})",
        (
            f"(Recipe: {effective_recipe.recipe_id} | D={d_eff:.3f}mm | Z={effective_recipe.num_flutes} "
            f"| Pitch={effective_recipe.pitch_mode} | Wheel={wheel_recipe.recipe_id if wheel_recipe else 'manifest_default'})"
        ),
        (
            f"(Passes: Rough={cfg.rough_passes} [Stock={cfg.rough_stock_mm:.3f}mm], "
            f"Finish={cfg.finish_passes}, SparkOut={cfg.spark_out_passes}, Feed={cfg.cut_feed_mm_min:.1f}mm/min)"
        ),
        "G21 G90 G94 G54",
    ]

    curr_axes: Dict[str, float] = {
        ax: round(float(home.get(ax, 0.0)), 6) for ax in manifest.axis_mapping
    }
    spindle_state = False
    segments: List[Smc606MotionSegment] = []

    def _emit_comment(text: str) -> None:
        lines.append(f"({text})")

    def _emit_spindle(on: bool, rpm: int = 3500) -> None:
        nonlocal spindle_state
        spindle_state = bool(on)
        if on:
            lines.append(f"M3 S{int(rpm)}")
        else:
            lines.append("M5")

    def _emit_move(
        *,
        gcode_cmd: Literal["G0", "G1", "G38.2"],
        target_updates: Mapping[str, float],
        phase: SegmentPhase,
        feed_mm_min: Optional[float] = None,
        flute_index: Optional[int] = None,
        facet_kind: Optional[Literal["primary", "secondary"]] = None,
        pass_index: Optional[int] = None,
    ) -> None:
        next_axes = dict(curr_axes)
        word_parts: List[str] = [gcode_cmd]
        for ax in manifest.axis_mapping:
            if ax in target_updates:
                val = round(float(target_updates[ax]), 5)
                next_axes[ax] = val
                word_parts.append(f"{ax}{val:.4f}")

        if gcode_cmd in ("G1", "G38.2") and feed_mm_min is not None:
            word_parts.append(f"F{float(feed_mm_min):.1f}")

        deltas = {ax: round(next_axes[ax] - curr_axes[ax], 6) for ax in manifest.axis_mapping}
        if gcode_cmd != "G0" or any(abs(v) > 1e-7 for v in deltas.values()) or phase == "home":
            lines.append(" ".join(word_parts))
            line_no = len(lines)
        else:
            return

        req_lin_mm_s = (
            float(cfg.rapid_linear_mm_min) / 60.0
            if gcode_cmd == "G0"
            else float(feed_mm_min or cfg.cut_feed_mm_min) / 60.0
        )
        req_rot_deg_s = float(cfg.rotary_index_deg_s)

        timing = compute_t_profile_timing(
            deltas,
            requested_linear_speed_mm_s=req_lin_mm_s,
            requested_rotary_speed_deg_s=req_rot_deg_s,
            axis_limits=axis_limits,
            tacc_s=cfg.tacc_s,
            tdec_s=cfg.tdec_s,
        )

        is_probe = gcode_cmd == "G38.2"
        seg = Smc606MotionSegment(
            segment_index=len(segments),
            phase=phase,
            motion_domain=timing.motion_domain,
            flute_index=flute_index,
            facet_kind=facet_kind,
            pass_index=pass_index,
            start_axes=dict(curr_axes),
            target_axes=dict(next_axes),
            delta_axes=deltas,
            distance_mm=timing.distance_mm,
            rotary_span_deg=timing.rotary_span_deg,
            requested_speed=timing.requested_speed,
            capped_speed=timing.capped_speed,
            peak_speed=timing.peak_speed,
            profile_shape=timing.profile_shape,
            tacc_s=timing.tacc_s,
            tdec_s=timing.tdec_s,
            segment_time_s=timing.segment_time_s,
            spindle_on=spindle_state,
            is_rapid=(gcode_cmd == "G0"),
            arm_probe=is_probe,
            latch_mode="single_shot_in20" if is_probe else None,
            gcode_line=line_no,
        )
        segments.append(seg)
        curr_axes.update(next_axes)

    x_home = float(home.get("X", -100.0))
    y_home = float(home.get("Y", 0.0))
    z_home = float(home.get("Z", 60.0))

    # Home reference pose (pure linear) + initial rotary zero check
    _emit_move(
        gcode_cmd="G0",
        target_updates={"X": x_home, "Y": y_home, "Z": z_home},
        phase="home",
    )
    if has_b and abs(curr_axes.get("B", 0.0)) > 1e-7:
        _emit_move(gcode_cmd="G0", target_updates={"B": 0.0}, phase="rotary_index")

    # 5. Closed-loop virtual setter touch-off (`LTC0_TOOL_SETTER` -> `IN20` single-shot)
    c_first = unwrapped_c[0] if unwrapped_c else 0.0
    if abs(curr_axes.get("C", 0.0) - c_first) > 1e-7:
        _emit_move(
            gcode_cmd="G0",
            target_updates={"C": c_first},
            phase="rotary_index",
            flute_index=1,
        )

    if cfg.include_setter_probe and "tool_setter" in solids:
        probe_pair = _solve_collision_free_setter_probe(
            manifest,
            solver,
            collision,
            sensors,
            solids["tool_setter"],
            wp_solid,
            c_probe_deg=c_first,
        )
        if probe_pair is not None:
            q_app, q_srch = probe_pair
            _emit_comment("--- Phase 1: Virtual Setter Probe LTC0 (single_shot_in20) ---")
            x_staging = _clamp_within_limits(min(x_home, q_app["X"]), bounds_map.get("X"), margin=1.0)
            _emit_move(
                gcode_cmd="G0",
                target_updates={"X": x_staging, "Y": q_app["Y"]},
                phase="probe_approach",
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"Z": q_app["Z"]},
                phase="probe_approach",
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"X": q_app["X"]},
                phase="probe_approach",
            )
            _emit_move(
                gcode_cmd="G38.2",
                target_updates={"X": q_srch["X"]},
                phase="probe_search_ltc0",
                feed_mm_min=cfg.probe_feed_mm_min,
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"X": q_app["X"]},
                phase="probe_retract",
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"Z": z_home},
                phase="probe_retract",
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"X": x_staging, "Y": y_home},
                phase="probe_retract",
            )

    # 6. Multi-Flute Multi-Pass Relief Grinding
    rpm_cmd = int(wheel_recipe.recommended_rpm) if wheel_recipe is not None else 3500
    _emit_comment("--- Phase 2: Multi-Pass End-Face Relief Grinding ---")
    _emit_spindle(True, rpm=rpm_cmd)

    if has_b:
        rim_margin = min(0.45, max(0.18, 0.28 * r_slice))
        r_rim_safe = max(r_front_inner + 0.35, r_front_outer - rim_margin)
        wheel_contact_local = np.array([-r_rim_safe, 0.0, z_front], dtype=np.float64)

        facet_defs_5ax: List[Tuple[Literal["primary", "secondary"], float, np.ndarray]] = [
            ("primary", p_deg, np.array([-r_slice, 0.0, z_apex_clean], dtype=np.float64)),
        ]
        if s_deg is not None and s_deg > p_deg + 0.2:
            facet_defs_5ax.append(
                (
                    "secondary",
                    s_deg,
                    np.array(
                        [-r_slice, -land_w, z_apex_clean - land_w * math.tan(math.radians(p_deg))],
                        dtype=np.float64,
                    ),
                )
            )

        y_sweep_span = max(2.5, u_chord + 0.8)

        for fl_idx, c_cmd in enumerate(unwrapped_c, start=1):
            _emit_comment(f"Flute {fl_idx}/{len(unwrapped_c)}: C={c_cmd:.4f} deg (unwrapped)")
            for f_idx, (facet_kind, b_val, p_wh_target) in enumerate(facet_defs_5ax):
                # Solve at C=0 with workhead-frame target (since p_wh_target is already in post-index frame)
                qx_cut, qy_cut, qz_cut = _solve_xyz_for_contact(
                    solver,
                    {"B": b_val, "C": 0.0},
                    wheel_contact_local,
                    p_wh_target,
                )
                qy_start = _clamp_within_limits(qy_cut - 0.5, bounds_map.get("Y"), margin=1.0)
                qy_end = _clamp_within_limits(qy_cut + y_sweep_span, bounds_map.get("Y"), margin=1.0)
                qz_safe = _clamp_within_limits(qz_cut, bounds_map.get("Z"), margin=1.0)

                qx_safe_index = _clamp_within_limits(
                    qx_cut - float(cfg.safe_retract_mm),
                    bounds_map.get("X"),
                    margin=1.0,
                )
                need_z_lift = (qx_cut - qx_safe_index) < min(4.0, 0.5 * float(cfg.safe_retract_mm))

                # Safe retract before ANY rotary index (B or C)
                if abs(curr_axes["X"] - qx_safe_index) > 1e-6 and curr_axes["X"] > qx_safe_index:
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"X": qx_safe_index},
                        phase="retract",
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                    )
                if need_z_lift and curr_axes["Z"] < z_home - 1.0:
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"Z": z_home},
                        phase="retract",
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                    )

                rot_updates: Dict[str, float] = {}
                if abs(curr_axes.get("B", 0.0) - b_val) > 1e-7:
                    rot_updates["B"] = b_val
                if abs(curr_axes.get("C", 0.0) - c_cmd) > 1e-7:
                    rot_updates["C"] = c_cmd
                if rot_updates:
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates=rot_updates,
                        phase="rotary_index",
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                    )

                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"X": qx_safe_index, "Y": qy_start, "Z": qz_safe},
                    phase="pre_approach",
                    flute_index=fl_idx,
                    facet_kind=facet_kind,
                )

                for p_idx, (p_phase, backoff_mm) in enumerate(pass_schedule, start=1):
                    qx_pass = _clamp_within_limits(qx_cut - backoff_mm, bounds_map.get("X"), margin=0.5)
                    qx_ready = _clamp_within_limits(qx_pass - 2.0, bounds_map.get("X"), margin=0.8)
                    qx_pass_retract = _clamp_within_limits(
                        qx_cut - max(3.5, 0.4 * float(cfg.safe_retract_mm)),
                        bounds_map.get("X"),
                        margin=1.0,
                    )

                    if p_idx > 1:
                        _emit_move(
                            gcode_cmd="G0",
                            target_updates={"Y": qy_start},
                            phase="pre_approach",
                            flute_index=fl_idx,
                            facet_kind=facet_kind,
                            pass_index=p_idx,
                        )
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"X": qx_ready},
                        phase="pre_approach",
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                        pass_index=p_idx,
                    )
                    _emit_move(
                        gcode_cmd="G1",
                        target_updates={"X": qx_pass},
                        phase="plunge_approach",
                        feed_mm_min=cfg.plunge_feed_mm_min,
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                        pass_index=p_idx,
                    )
                    _emit_move(
                        gcode_cmd="G1",
                        target_updates={"Y": qy_end},
                        phase=p_phase,
                        feed_mm_min=cfg.cut_feed_mm_min,
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                        pass_index=p_idx,
                    )
                    retract_x = qx_safe_index if (p_idx == len(pass_schedule) and f_idx == len(facet_defs_5ax) - 1) else qx_pass_retract
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"X": retract_x},
                        phase="retract",
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                        pass_index=p_idx,
                    )
    else:
        # 4-Axis (`XY+C / Z`): exact SE(3) coordinated linear sweep using `+Y` leading rim corner
        phi_wh_ref, c_joint_sign = _infer_4axis_workhead_ref_azimuth_deg(manifest, solver)
        phi_ref_rad = math.radians(phi_wh_ref)
        normal_wh = np.array([math.cos(phi_ref_rad), math.sin(phi_ref_rad), 0.0], dtype=np.float64)
        u_wh = np.array([-math.sin(phi_ref_rad), math.cos(phi_ref_rad), 0.0], dtype=np.float64)

        u_world = tw_zero[:3, :3] @ u_wh
        n_world = tw_zero[:3, :3] @ normal_wh
        sign_wx_u = 1.0 if float(np.dot(tg_zero[:3, 0], u_world)) >= 0.0 else -1.0
        sign_wy_n = 1.0 if float(np.dot(tg_zero[:3, 1], n_world)) >= 0.0 else -1.0

        wheel_contact_local = _extract_exact_4axis_wheel_contact_local(
            w_solid,
            z_front=z_front,
            r_front_inner=r_front_inner,
            r_front_outer=r_front_outer,
            r_slice=r_slice,
            sign_wheel_x_in_u=sign_wx_u,
            sign_wheel_y_in_n=sign_wy_n,
        )

        # Compute fixed head natural clearance angle along `u_world`
        n_face_w = (-tg_zero[:3, 2]) if use_z_max else tg_zero[:3, 2]
        head_alpha_deg = math.degrees(
            math.atan2(
                abs(float(np.dot(n_face_w, u_world))),
                max(1e-9, abs(float(np.dot(n_face_w, work_z_w)))),
            )
        )

        facet_defs_4ax: List[Tuple[Literal["primary", "secondary"], float, float, float]] = [
            ("primary", max(head_alpha_deg, p_deg), -0.35, z_apex_clean + 0.35 * math.tan(math.radians(max(head_alpha_deg, p_deg)))),
        ]
        if s_deg is not None and s_deg > p_deg + 0.2:
            eff_p_rad = math.radians(max(head_alpha_deg, p_deg))
            facet_defs_4ax.append(
                (
                    "secondary",
                    max(head_alpha_deg + 0.5, s_deg),
                    land_w,
                    z_apex_clean - land_w * math.tan(eff_p_rad),
                )
            )

        u_end_4ax = u_chord + 0.85

        for fl_idx, c_cmd in enumerate(unwrapped_c, start=1):
            phi_fl_deg = (phi_wh_ref - c_joint_sign * c_cmd) % 360.0
            phi_fl_rad = math.radians(phi_fl_deg)
            origin_fl = np.array(
                [r_slice * math.cos(phi_fl_rad), r_slice * math.sin(phi_fl_rad), stickout],
                dtype=np.float64,
            )
            u_fl = np.array([-math.sin(phi_fl_rad), math.cos(phi_fl_rad), 0.0], dtype=np.float64)
            v_fl = np.array([0.0, 0.0, 1.0], dtype=np.float64)

            _emit_comment(f"Flute {fl_idx}/{len(unwrapped_c)}: C={c_cmd:.4f} deg (slice={phi_fl_deg:.2f} deg)")

            for f_idx, (facet_kind, alpha_deg, u_start, v_start) in enumerate(facet_defs_4ax):
                alpha_rad = math.radians(alpha_deg)
                v_end = v_start - (u_end_4ax - u_start) * math.tan(alpha_rad)

                p_wp_start = origin_fl + u_start * u_fl + (v_start - stickout) * v_fl
                p_wp_end = origin_fl + u_end_4ax * u_fl + (v_end - stickout) * v_fl

                qx_s, qy_s, qz_s = _solve_xyz_for_contact(
                    solver, {"C": c_cmd}, wheel_contact_local, p_wp_start
                )
                qx_e, qy_e, qz_e = _solve_xyz_for_contact(
                    solver, {"C": c_cmd}, wheel_contact_local, p_wp_end
                )

                qx_min_cut = min(qx_s, qx_e)
                r_y_outer_skin = max(0.0, abs(float(wheel_contact_local[1])) - max(0.0, r_tool - r_slice))
                x_max_outer_skin = math.sqrt(
                    max(0.0, r_front_outer * r_front_outer - r_y_outer_skin * r_y_outer_skin)
                )
                dx_wheel_span = abs(float(wheel_contact_local[0])) + x_max_outer_skin
                plunge_clear_4ax = max(
                    3.0,
                    dx_wheel_span * math.tan(math.radians(head_alpha_deg)) + 1.5,
                )
                effective_retract_4ax = max(float(cfg.safe_retract_mm), plunge_clear_4ax + 2.0)
                qx_safe_index = _clamp_within_limits(
                    qx_min_cut - effective_retract_4ax,
                    bounds_map.get("X"),
                    margin=1.0,
                )
                need_z_lift = (qx_min_cut - qx_safe_index) < (plunge_clear_4ax + 1.0)

                # Always retract X to safe plane BEFORE lateral Y/Z pre-approach or C-axis index
                if curr_axes["X"] > qx_safe_index + 1e-6:
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"X": qx_safe_index},
                        phase="retract",
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                    )

                if f_idx == 0 and abs(curr_axes.get("C", 0.0) - c_cmd) > 1e-7:
                    if need_z_lift and curr_axes["Z"] < z_home - 1.0:
                        _emit_move(
                            gcode_cmd="G0",
                            target_updates={"Z": z_home},
                            phase="retract",
                            flute_index=fl_idx,
                            facet_kind=facet_kind,
                        )
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"C": c_cmd},
                        phase="rotary_index",
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                    )

                _emit_move(
                    gcode_cmd="G0",
                    target_updates={
                        "X": qx_safe_index,
                        "Y": _clamp_within_limits(qy_s, bounds_map.get("Y"), margin=0.8),
                        "Z": _clamp_within_limits(qz_s, bounds_map.get("Z"), margin=0.8),
                    },
                    phase="pre_approach",
                    flute_index=fl_idx,
                    facet_kind=facet_kind,
                )

                for p_idx, (p_phase, backoff_mm) in enumerate(pass_schedule, start=1):
                    qx_s_pass = _clamp_within_limits(qx_s - backoff_mm, bounds_map.get("X"), margin=0.5)
                    qx_e_pass = _clamp_within_limits(qx_e - backoff_mm, bounds_map.get("X"), margin=0.5)
                    qx_ready = _clamp_within_limits(
                        qx_s_pass - plunge_clear_4ax,
                        bounds_map.get("X"),
                        margin=0.8,
                    )
                    qx_pass_retract = _clamp_within_limits(
                        min(qx_s_pass, qx_e_pass) - max(plunge_clear_4ax + 1.0, 0.4 * float(cfg.safe_retract_mm)),
                        bounds_map.get("X"),
                        margin=1.0,
                    )

                    if p_idx > 1:
                        _emit_move(
                            gcode_cmd="G0",
                            target_updates={
                                "Y": _clamp_within_limits(qy_s, bounds_map.get("Y"), margin=0.8),
                                "Z": _clamp_within_limits(qz_s, bounds_map.get("Z"), margin=0.8),
                            },
                            phase="pre_approach",
                            flute_index=fl_idx,
                            facet_kind=facet_kind,
                            pass_index=p_idx,
                        )
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"X": qx_ready},
                        phase="pre_approach",
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                        pass_index=p_idx,
                    )
                    _emit_move(
                        gcode_cmd="G1",
                        target_updates={"X": qx_s_pass},
                        phase="plunge_approach",
                        feed_mm_min=cfg.plunge_feed_mm_min,
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                        pass_index=p_idx,
                    )
                    _emit_move(
                        gcode_cmd="G1",
                        target_updates={
                            "X": qx_e_pass,
                            "Y": _clamp_within_limits(qy_e, bounds_map.get("Y"), margin=0.8),
                            "Z": _clamp_within_limits(qz_e, bounds_map.get("Z"), margin=0.8),
                        },
                        phase=p_phase,
                        feed_mm_min=cfg.cut_feed_mm_min,
                        flute_index=fl_idx,
                        facet_kind=facet_kind,
                        pass_index=p_idx,
                    )
                    qx_pulloff = _clamp_within_limits(
                        qx_e_pass - min(3.5, 0.6 * plunge_clear_4ax),
                        bounds_map.get("X"),
                        margin=0.8,
                    )
                    retract_x = (
                        qx_safe_index
                        if (p_idx == len(pass_schedule) and f_idx == len(facet_defs_4ax) - 1)
                        else qx_pass_retract
                    )
                    if qx_pulloff < qx_e_pass - 1e-5:
                        _emit_move(
                            gcode_cmd="G1",
                            target_updates={"X": qx_pulloff},
                            phase="retract",
                            feed_mm_min=cfg.plunge_feed_mm_min,
                            flute_index=fl_idx,
                            facet_kind=facet_kind,
                            pass_index=p_idx,
                        )
                    if retract_x < qx_pulloff - 1e-5:
                        _emit_move(
                            gcode_cmd="G0",
                            target_updates={"X": retract_x},
                            phase="retract",
                            flute_index=fl_idx,
                            facet_kind=facet_kind,
                            pass_index=p_idx,
                        )

    # 7. Safe spindle stop & return home (pure-domain moves)
    _emit_spindle(False)
    if has_b and abs(curr_axes.get("B", 0.0)) > 1e-7:
        _emit_move(gcode_cmd="G0", target_updates={"B": 0.0}, phase="rotary_index")
    _emit_move(
        gcode_cmd="G0",
        target_updates={"X": x_home, "Y": y_home, "Z": z_home},
        phase="return_home",
    )
    lines.append("M30")
    gcode_text = "\n".join(lines) + "\n"

    total_time_s = round(sum(s.segment_time_s for s in segments), 6)
    smc606_plan = Smc606MotionPlan(
        controller_family=controller_family,
        machine_id=manifest.machine_id,
        program_name=resolved_prog_name,
        allow_live_hardware=False,
        latch_mode="single_shot_in20",
        feed_metric_policy="per_domain_no_mixed_mm_deg",
        c0_datum_deg=round(float(effective_recipe.c0_datum_deg), 6),
        unwrapped_flute_c_deg=unwrapped_c,
        axis_limits=axis_limits,
        total_segments=len(segments),
        total_cycle_time_s=total_time_s,
        segments=segments,
    )

    # 8. Automatic closed-loop M10 CAM Certification Gate verification
    cert_report, stl_bytes, md_text, cert_frames, cert_plugin = run_grinder_cam_certification(
        gcode_text,
        manifest,
        machine_dir=base_dir,
        program_name=resolved_prog_name,
        tool_recipe=effective_recipe,
        wheel_recipe=wheel_recipe,
        targets=targets,
        datum_mode="raw_wcs",
        max_steps_per_block=max_steps_per_block,
        output_dir=output_dir,
        wheel_library_dir=wheel_library_dir,
    )

    if output_dir is not None:
        out_p = Path(output_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        stem = Path(resolved_prog_name).stem or "program"
        (out_p / f"{stem}.nc").write_text(gcode_text, encoding="utf-8")
        (out_p / f"{stem}.smc606.json").write_text(
            smc606_plan.model_dump_json(indent=2),
            encoding="utf-8",
        )

    return EndfaceCamSynthesisResult(
        gcode_text=gcode_text,
        smc606_plan=smc606_plan,
        params=cfg,
        certification_report=cert_report,
        stl_bytes=stl_bytes,
        markdown_report=md_text,
        frames=cert_frames,
        plugin=cert_plugin,
    )
