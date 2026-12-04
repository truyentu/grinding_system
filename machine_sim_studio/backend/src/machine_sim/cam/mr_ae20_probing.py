"""Closed-Loop 2-Station Z-Mounted Probing (`LTC0_AXIAL_SETTER` + `LTC1_ROTARY_SETTER`) for Real `MR-AE20` (M16.1).

Implements hardware-faithful blind closed-loop probing on `mr_ae20_dualwheel_grinder`:
1. **Station 1 (`LTC0_AXIAL_SETTER` / `IN20`):**
   - Touches the flat `-X` carbide button along `+X` using `VirtualSensorEngine` (`< 0.1 µm`
     bisection, `overtravel < 1.5 mm`) to recover actual mounted tool stickout
     `measured_stickout_mm` within `<= 2 µm` under `±1.5 mm` mounting error and
     `setter_offset_xyz_mm` calibration offsets.
2. **Station 2 (`LTC1_ROTARY_SETTER` / `IN21`) — Mandatory 5-Step Helical Flute `C0` Protocol:**
   - `(1)` Enter `+X` pocket at safe high `Z` (`Z_pad_bottom > Z_tool_center + R_tool + margin`).
   - `(2)` Plunge `-Z` immersing horizontal ceiling probe pad into the helical flute gullet
           (with automatic safe `+Z` lift + gullet-seek `+C` advance if an arbitrary random
           initial `C0 ∈ [0°, 360°)` parks a solid tooth land beneath the pad).
   - `(3)` Hold `XYZ` stationary, rotate `+C` in bounded peripheral increments
           (`R_tool * |ΔC_rad| < 1.5 mm`) to latch the leading helical rake face on `IN21`.
   - `(4)` **MANDATORY `+Z` lift** completely clear of the helical flute FIRST.
   - `(5)` Retract `-X` clear of the setter housing.
3. **Exact Analytical Helix Twist & Ceiling Pad Elevation Compensation:**
   - `ΔC_helix = 360° * ΔX_depth * tan(β) / (π * D_eff)`
   - `ΔC_pad   = degrees(arcsin(ΔZ_pad / R_tool))`
   - Recovers `c0_datum_deg` and all `1..Z` physical flute angles (`<= 0.05°`) across
     `Ø4–20 mm`, `2/3/4` equal flutes, and unequal 4-flute patterns (`[0, 85, 180, 265]`, etc.).
"""

from __future__ import annotations

import copy
import math
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

import manifold3d as m3d
import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from machine_sim.certification.workspace_catalog import GrinderToolRecipe
from machine_sim.core.collision_engine import (
    CollisionEngine,
    ProcessIOState,
    _aabb_tuples_overlap,
    _compute_world_aabb_tuple,
)
from machine_sim.core.geometry_builder import LinkSolid, _make_link_solid, build_link_solid
from machine_sim.core.kinematic_tree import (
    KinematicState,
    KinematicTreeSolver,
    _invert_orthonormal,
)
from machine_sim.core.manifest_schema import MachineManifest, VirtualSensorSpec
from machine_sim.core.virtual_sensors import ProbeTriggerEvent, VirtualSensorEngine
from machine_sim.drivers.headless_batch import ConservativeCollisionEvaluator
from machine_sim.drivers.trajectory_player import WORKPIECE_ID, home_axes_for_manifest

_LINK_SOLID_CACHE: Dict[Tuple[str, str], LinkSolid] = {}


def get_cached_link_solid(link_spec: Any, base_dir: Optional[Union[str, Path]] = None) -> LinkSolid:
    """Build or retrieve a cached immutable `LinkSolid` keyed by serialized link spec & machine dir."""
    dir_key = str(Path(base_dir).resolve()) if base_dir is not None else ""
    spec_key = (
        link_spec.model_dump_json()
        if hasattr(link_spec, "model_dump_json")
        else repr(link_spec)
    )
    key = (spec_key, dir_key)
    cached = _LINK_SOLID_CACHE.get(key)
    if cached is not None:
        return cached
    built = build_link_solid(link_spec, base_dir=base_dir)
    if len(_LINK_SOLID_CACHE) > 256:
        _LINK_SOLID_CACHE.clear()
    _LINK_SOLID_CACHE[key] = built
    return built


class RotaryProbeSafetyViolationError(RuntimeError):
    """Raised when a rotary probing sequence attempts `-X` retract before lifting `+Z` clear of the flute."""


class MrAe20MountingUncertainty(BaseModel):
    """Physical unknown operator clamping offsets applied ONLY when building the test workpiece solid."""

    model_config = ConfigDict(extra="ignore")

    stickout_offset_mm: float = Field(default=0.0, ge=-5.0, le=5.0)
    actual_c0_deg: float = Field(default=0.0)


class MrAe20ProbingConfig(BaseModel):
    """Configuration for 2-station closed-loop `MR-AE20` probing."""

    model_config = ConfigDict(extra="ignore")

    probe_all_flutes: bool = False
    verify_all_flutes_integrity: bool = False
    target_pad_angle_deg: float = Field(default=35.0, ge=15.0, le=60.0)
    axial_probe_depth_mm: Optional[float] = Field(default=None, gt=0.4, le=20.0)
    setter_offset_xyz_mm: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    probe_linear_step_mm: float = Field(default=0.80, gt=0.05, le=1.2)
    max_peripheral_step_mm: float = Field(default=0.85, gt=0.05, le=1.2)
    safe_z_clearance_mm: float = Field(default=4.0, ge=1.5, le=20.0)
    pocket_x_approach_clearance_mm: float = Field(default=4.0, ge=0.5, le=40.0)
    max_search_distance_mm: float = Field(default=8.5, ge=0.5, le=40.0)
    probe_fast_feed_mm_min: float = Field(default=480.0, gt=5.0, le=5000.0)
    probe_latch_feed_mm_min: float = Field(default=60.0, gt=1.0, le=600.0)
    initial_c_deg: float = 0.0
    run_station2: bool = True
    max_pitch_mismatch_deg: float = Field(default=1.5, gt=0.05, le=15.0)
    max_radial_runout_mm: float = Field(default=0.06, gt=0.002, le=1.0)
    max_radial_chip_mm: float = Field(default=0.08, gt=0.002, le=1.5)


class DualWheelDressingCalibration(BaseModel):
    """Post-dressing coaxial dual-wheel calibration model (`Wheel #1 + Spacer + Wheel #2`)."""

    model_config = ConfigDict(extra="ignore")

    wheel1_nominal_diameter_mm: float = Field(default=120.0, gt=40.0, le=250.0)
    wheel2_nominal_diameter_mm: float = Field(default=125.0, gt=40.0, le=250.0)
    wheel1_radial_dress_mm: float = Field(default=0.0, ge=0.0, le=15.0)
    wheel2_radial_dress_mm: float = Field(default=0.0, ge=0.0, le=15.0)
    wheel2_width_mm: float = Field(default=10.0, gt=3.0, le=25.0)
    wheel1_bevel_angle_deg: float = Field(default=44.53, ge=15.0, le=75.0)
    spacer_width_mm: float = Field(default=4.5, ge=1.0, le=20.0)
    min_collet_clearance_mm: float = Field(default=2.0, gt=0.0, le=20.0)


class DualWheelCalibrationResult(BaseModel):
    """Calibrated dual-wheel dimensions, updated manifest, and `c_spindle_er32` clearance audit."""

    model_config = ConfigDict(extra="ignore")

    effective_manifest: MachineManifest
    wheel1_effective_diameter_mm: float
    wheel2_effective_diameter_mm: float
    wheel1_effective_radius_mm: float
    wheel2_effective_radius_mm: float
    wheel2_width_mm: float
    wheel1_bevel_angle_deg: float
    spacer_width_mm: float
    min_measured_collet_clearance_mm: float
    collet_clearance_pass: bool


class ProbeWaypointStep(BaseModel):
    """Executed closed-loop probing motion step suitable for `.nc` / `Smc606MotionPlan` replay."""

    model_config = ConfigDict(extra="ignore")

    step_tag: str
    station: Literal["station1_axial", "station2_rotary", "transit"]
    motion_mode: Literal["rapid", "feed", "probe_x", "probe_z", "probe_c"]
    start_axes: Dict[str, float]
    target_axes: Dict[str, float]
    armed_sensor_id: Optional[str] = None
    plc_input: Optional[str] = None
    latched: bool = False
    overtravel_mm: float = 0.0
    peripheral_sweep_mm: float = 0.0


class MrAe20ProbingResult(BaseModel):
    """Recovered geometric datums, telemetry, and replayable 5-step trace from 2-station probing."""

    model_config = ConfigDict(extra="ignore")

    nominal_stickout_mm: float
    measured_stickout_mm: float
    stickout_offset_measured_mm: float
    latched_x0_axis_mm: float
    raw_measured_stickout_mm: float = 0.0
    raw_latched_x0_axis_mm: float = 0.0
    latched_x0_squared_axis_mm: float = 0.0
    faceoff_stock_removed_mm: float = 0.0
    latched_c_raw_deg: List[float]
    c0_datum_deg: float
    flute_c_angles_deg: List[float]
    recovered_commanded_c_deg: List[float]
    symmetry_period_deg: float
    axial_probe_depth_mm: float
    pad_elevation_mm: float
    helix_twist_comp_deg: float
    pad_elevation_comp_deg: float
    max_overtravel_mm: float
    max_peripheral_sweep_mm: float
    z_lifted_before_x_retract: bool
    safe_z_floor_mm: float
    critical_collision_count: int
    gullet_seek_retries: int
    all_flutes_integrity_verified: bool = False
    detected_flute_count: int = 1
    flute_radii_mm: List[float] = Field(default_factory=list)
    flute_pitch_residuals_deg: List[float] = Field(default_factory=list)
    radial_runout_est_mm: float = 0.0
    max_radial_chip_mm: float = 0.0
    max_flute_pitch_residual_deg: float = 0.0
    steps: List[ProbeWaypointStep]


def _circular_diff_deg(a: float, b: float) -> float:
    return abs((float(a) - float(b) + 180.0) % 360.0 - 180.0)


def _signed_circular_diff_deg(a: float, b: float) -> float:
    """Return signed `(a - b)` wrapped into `[-180, +180)` deg."""
    return (float(a) - float(b) + 180.0) % 360.0 - 180.0


def compute_flute_pattern_symmetry_period_deg(flute_c_angles_deg: Sequence[float]) -> float:
    """Return the smallest positive rotational symmetry period `P <= 360` of `flute_c_angles_deg`."""
    angles = sorted(float(a) % 360.0 for a in flute_c_angles_deg)
    n = len(angles)
    if n <= 1:
        return 360.0
    base = angles[0]
    norm = [(a - base) % 360.0 for a in angles]
    for shift in range(1, n):
        period = norm[shift]
        if period <= 1e-4:
            continue
        is_sym = True
        for val in norm:
            shifted = (val + period) % 360.0
            if min(_circular_diff_deg(shifted, other) for other in norm) > 1e-2:
                is_sym = False
                break
        if is_sym:
            return round(float(period), 6)
    return 360.0


def compute_helix_twist_compensation_deg(
    axial_depth_mm: float,
    helix_angle_deg: float,
    effective_diameter_mm: float,
) -> float:
    """Compute exact helical twist angle `ΔC_helix = 360° * ΔX_depth * tan(β) / (π * D_eff)`."""
    if effective_diameter_mm <= 0.0:
        raise ValueError(f"effective_diameter_mm must be > 0, got {effective_diameter_mm}")
    return (
        360.0
        * float(axial_depth_mm)
        * math.tan(math.radians(float(helix_angle_deg)))
        / (math.pi * float(effective_diameter_mm))
    )


def compute_pad_elevation_compensation_deg(
    pad_elevation_mm: float,
    tool_radius_mm: float,
) -> float:
    """Compute exact horizontal ceiling-pad elevation angle `degrees(arcsin(ΔZ_pad / R_tool))`."""
    if tool_radius_mm <= 0.0:
        raise ValueError(f"tool_radius_mm must be > 0, got {tool_radius_mm}")
    ratio = float(pad_elevation_mm) / float(tool_radius_mm)
    if abs(ratio) > 1.0:
        raise ValueError(
            f"|pad_elevation_mm / tool_radius_mm| must be <= 1.0, got {pad_elevation_mm}/{tool_radius_mm}"
        )
    return math.degrees(math.asin(ratio))


def _effective_gullet_span_deg(min_pitch_deg: float) -> float:
    """Compute helical gullet angular span (`deg`) across `2..6` equal & unequal flutes."""
    mp = float(min_pitch_deg)
    if mp >= 65.0:
        return min(56.0, max(32.0, 0.46 * mp))
    return min(32.0, max(21.0, 0.44 * mp))


def compute_rotary_pad_left_offset_ratio(
    pad_angle_deg: float,
    min_recipe_pitch_deg: float,
) -> float:
    """Compute adaptive horizontal pad `-Y` entry ratio `Y_left / R_tool` for `pad_angle_deg ∈ [15°, 60°]`.

    Places the top `-Z` plunge entry polar angle at `pad_angle_deg + corridor_span_deg` with
    `corridor_span_deg = min(18°, 0.36 * gullet_span_deg)` so:
    1. `Y_left = R_tool * cos(pad_angle + corridor) < R_tool * cos(pad_angle)` (always intersects
       outer cutting edge `r = R_tool` at `Z_immerse = R_tool * sin(pad_angle)` even up to `60°`),
    2. Vertical `-Z` plunge arc `arccos(Y_left / R_tool) - pad_angle = corridor_span_deg < 0.4 * gullet_span`
       (never wedges between adjacent tooth lands even at `15°`),
    3. Inner corner radius `sqrt(Y_left^2 + Z_immerse^2) >= 0.85 * R_tool >> R_core` (never touches flute web).
    """
    gullet_span_deg = _effective_gullet_span_deg(min_recipe_pitch_deg)
    corridor_span_deg = min(18.0, 0.36 * gullet_span_deg)
    theta_top_deg = min(82.0, max(20.0, float(pad_angle_deg) + corridor_span_deg))
    return math.cos(math.radians(theta_top_deg))


def apply_setter_offset_to_manifest(
    manifest: MachineManifest,
    setter_offset_xyz_mm: Tuple[float, float, float],
) -> MachineManifest:
    """Return an in-memory manifest copy with `(dx, dy, dz)` calibration applied to Z-mounted setter links."""
    dx, dy, dz = (
        float(setter_offset_xyz_mm[0]),
        float(setter_offset_xyz_mm[1]),
        float(setter_offset_xyz_mm[2]),
    )
    if abs(dx) <= 1e-12 and abs(dy) <= 1e-12 and abs(dz) <= 1e-12:
        return manifest

    setter_links = {"setter_housing", "ltc0_axial_setter", "ltc1_rotary_setter", "tool_setter"}
    raw = manifest.model_dump(mode="python")
    for j_dict in raw.get("joints", []):
        if j_dict.get("child") in setter_links:
            ox, oy, oz = j_dict.get("origin_xyz", [0.0, 0.0, 0.0])
            j_dict["origin_xyz"] = [float(ox) + dx, float(oy) + dy, float(oz) + dz]
    return MachineManifest.model_validate(raw)


def validate_five_step_rotary_probe_sequence(
    steps: Sequence[Mapping[str, Any]],
    *,
    safe_z_floor_mm: float,
    x_retract_tol_mm: float = 0.05,
) -> None:
    """Enforce mandatory safety invariant: NEVER retract `-X` while `Z < safe_z_floor_mm` inside flute gullet."""
    if not steps:
        return
    immersed = False
    prev_axes = dict(steps[0].get("axes") or steps[0].get("target_axes") or {})
    if float(prev_axes.get("Z", safe_z_floor_mm)) < float(safe_z_floor_mm) - 1e-6:
        immersed = True

    for idx, entry in enumerate(steps[1:], start=1):
        curr_axes = dict(entry.get("axes") or entry.get("target_axes") or {})
        prev_x = float(prev_axes.get("X", 0.0))
        curr_x = float(curr_axes.get("X", prev_x))
        prev_z = float(prev_axes.get("Z", safe_z_floor_mm))
        curr_z = float(curr_axes.get("Z", prev_z))

        if prev_z < float(safe_z_floor_mm) - 1e-6:
            immersed = True
        if immersed and (curr_x - prev_x) < -float(x_retract_tol_mm):
            raise RotaryProbeSafetyViolationError(
                f"UNSAFE_ROTARY_PROBE_RETRACT_BEFORE_Z_LIFT at step {idx} "
                f"('{entry.get('step') or entry.get('step_tag')}'): attempted -X retract "
                f"({prev_x:.3f} -> {curr_x:.3f} mm) while Z={prev_z:.3f} mm < safe_z_floor_mm={safe_z_floor_mm:.3f} mm!"
            )
        if curr_z >= float(safe_z_floor_mm) - 1e-6:
            immersed = False
        prev_axes = curr_axes


def calibrate_dualwheel_pack(
    manifest: MachineManifest,
    calibration: DualWheelDressingCalibration,
    *,
    tool_recipe: Optional[GrinderToolRecipe] = None,
    check_helical_od_envelope: bool = False,
    min_helical_stroke_mm: float = 8.0,
    machine_dir: Optional[Union[str, Path]] = None,
) -> DualWheelCalibrationResult:
    """Synchronously update coaxial dual-wheel pack geometry after dressing and verify `c_spindle_er32` clearance."""
    d_eff1 = float(calibration.wheel1_nominal_diameter_mm) - 2.0 * float(
        calibration.wheel1_radial_dress_mm
    )
    d_eff2 = float(calibration.wheel2_nominal_diameter_mm) - 2.0 * float(
        calibration.wheel2_radial_dress_mm
    )
    r_eff1 = 0.5 * d_eff1
    r_eff2 = 0.5 * d_eff2
    w2 = float(calibration.wheel2_width_mm)
    spacer_w = float(calibration.spacer_width_mm)
    bevel_deg = float(calibration.wheel1_bevel_angle_deg)
    min_req_clr = float(calibration.min_collet_clearance_mm)

    if r_eff1 <= 26.0 or r_eff2 <= 26.0:
        raise ValueError(
            f"Dressed dual-wheel effective radii ({r_eff1:.2f}, {r_eff2:.2f} mm) must exceed hub radius 26.0 mm"
        )

    raw = manifest.model_dump(mode="python")
    for lk in raw.get("links", []):
        if lk.get("id") == "grinding_wheel":
            geom = lk.get("geometry", {})
            if geom.get("type") == "revolved_profile":
                pts = geom.get("profile_rz", [])
                r_bore = float(pts[0][0]) if len(pts) >= 1 else 16.0
                r_spacer = float(pts[3][0]) if len(pts) >= 4 else 24.0
                bevel_radial_span = min(6.0, max(2.5, r_eff1 - r_spacer - 2.0))
                r_base1 = r_eff1 - bevel_radial_span
                dz_bevel = bevel_radial_span / max(0.15, math.tan(math.radians(bevel_deg)))
                z_sp_end = w2 + spacer_w
                z_apex1 = round(z_sp_end + dz_bevel, 5)
                z_end1 = round(z_apex1 + 1.2, 5)
                r_back1 = max(r_bore + 2.0, r_eff1 - 1.5)
                geom["profile_rz"] = [
                    [r_bore, 0.0],
                    [round(r_eff2, 5), 0.0],
                    [round(r_eff2, 5), round(w2, 5)],
                    [r_spacer, round(w2, 5)],
                    [r_spacer, round(z_sp_end, 5)],
                    [round(r_base1, 5), round(z_sp_end, 5)],
                    [round(r_eff1, 5), z_apex1],
                    [round(r_back1, 5), z_end1],
                    [r_bore, z_end1],
                ]
    eff_manifest = MachineManifest.model_validate(raw)

    # Compute exact 3D minimum clearance between dual-wheel pack and `c_spindle_er32`
    solver = KinematicTreeSolver(eff_manifest)
    q_zero = {ax: 0.0 for ax in eff_manifest.axis_mapping}
    st_zero = solver.solve(q_zero, enforce_limits=False)
    x_collet_0 = float(st_zero.mount_poses["workpiece"][0, 3])
    y_wp_0 = float(st_zero.mount_poses["workpiece"][1, 3])
    z_wp_center = float(st_zero.mount_poses["workpiece"][2, 3])
    x_w0 = float(st_zero.link_poses["grinding_wheel"][0, 3])
    y_w0 = float(st_zero.link_poses["grinding_wheel"][1, 3])
    z_w0 = float(st_zero.link_poses["grinding_wheel"][2, 3])

    r_collet = 25.0
    for lk_c in eff_manifest.links:
        if lk_c.id == "c_spindle_er32" and getattr(lk_c.geometry, "radius", None) is not None:
            r_collet = float(lk_c.geometry.radius)  # type: ignore[union-attr]

    def _wheel_pack_collet_clearance_mm(q_x: float, q_y: float, q_z: float) -> float:
        x_col = x_collet_0 + q_x
        y_col = y_wp_0 + q_y
        z_wc = z_w0 + q_z
        # Evaluate both Wheel #2 (`[0, w2]`, radius `r_eff2`) and Wheel #1 (`[w2+spacer, z_end]`, radius `r_eff1`)
        min_clr = float("inf")
        for y_lo_rel, y_hi_rel, r_wh in (
            (0.0, w2, r_eff2),
            (w2 + spacer_w, w2 + spacer_w + 8.0, r_eff1),
        ):
            wy_lo = y_w0 + y_lo_rel
            wy_hi = y_w0 + y_hi_rel
            ov_lo = max(wy_lo, y_col - r_collet)
            ov_hi = min(wy_hi, y_col + r_collet)
            if ov_lo > ov_hi:
                # Separated laterally in Y
                dy_lat = max(wy_lo - (y_col + r_collet), (y_col - r_collet) - wy_hi)
                dx_ax = max(0.0, (x_w0 - r_wh) - x_col)
                min_clr = min(min_clr, math.hypot(dy_lat, dx_ax))
                continue
            dy_closest = 0.0 if (ov_lo <= y_col <= ov_hi) else min(abs(ov_lo - y_col), abs(ov_hi - y_col))
            hz = math.sqrt(max(0.0, r_collet * r_collet - dy_closest * dy_closest))
            z_c_lo = z_wp_center - hz
            z_c_hi = z_wp_center + hz
            dx_c = max(0.0, x_w0 - x_col)
            dz_c = 0.0 if (z_c_lo <= z_wc <= z_c_hi) else min(abs(z_wc - z_c_lo), abs(z_wc - z_c_hi))
            clr_xz = math.hypot(dx_c, dz_c) - r_wh
            min_clr = min(min_clr, clr_xz)
        return min_clr

    if tool_recipe is not None:
        d_tool = float(tool_recipe.effective_diameter_mm)
        r_tool = 0.5 * d_tool
        stickout = float(tool_recipe.effective_stickout_mm)
        alpha1 = math.radians(float(tool_recipe.primary_clearance_deg))
        # 1. End-face Primary & Gash poses (`X_tip` near `-X` wheel rim)
        x_ef_contact = x_w0 - r_eff2 * math.cos(alpha1)
        q_x_ef = (x_ef_contact - stickout) - x_collet_0
        q_z_ef = -r_eff2 * math.sin(alpha1)
        min_meas_clr = _wheel_pack_collet_clearance_mm(q_x_ef, 0.0, q_z_ef)

        # 2. Helical peripheral OD envelope (`12 o'clock` crown of Wheel #2 at `z_hel_start`)
        if check_helical_od_envelope:
            beta_rad = math.radians(float(tool_recipe.helix_angle_deg))
            for alpha_deg in (
                float(tool_recipe.primary_clearance_deg),
                float(tool_recipe.secondary_clearance_deg or 20.0),
            ):
                a_rad = math.radians(alpha_deg)
                m_slope = -math.sin(a_rad) * math.tan(beta_rad)
                x0_od = x_w0 + r_eff2 * m_slope / math.sqrt(1.0 + m_slope * m_slope)
                z_c_od = (z_wp_center + r_tool * math.cos(a_rad)) + r_eff2 / math.sqrt(
                    1.0 + m_slope * m_slope
                )
                q_z_od = z_c_od - z_w0
                q_y_od = r_tool * math.sin(a_rad)
                z_hel_start = max(2.0, stickout - float(min_helical_stroke_mm))
                q_x_od = (x0_od - z_hel_start) - x_collet_0
                min_meas_clr = min(min_meas_clr, _wheel_pack_collet_clearance_mm(q_x_od, q_y_od, q_z_od))
    else:
        # Default reference end-face check (`stickout = 35 mm`)
        q_x_def = (x_w0 - r_eff2 - 35.0) - x_collet_0
        min_meas_clr = _wheel_pack_collet_clearance_mm(q_x_def, 0.0, 0.0)

    # Also cross-check with CollisionEngine if solids can be built
    if tool_recipe is not None and check_helical_od_envelope and min_meas_clr < min_req_clr:
        raise ValueError(
            f"DUALWHEEL_COLLET_CLEARANCE_VIOLATION: measured clearance {min_meas_clr:.3f} mm "
            f"between dressed dual-wheel pack and c_spindle_er32 is below minimum {min_req_clr:.3f} mm "
            f"(stickout={tool_recipe.effective_stickout_mm:.2f} mm, D_eff2={d_eff2:.2f} mm, spacer={spacer_w:.2f} mm)."
        )
    if min_meas_clr < min_req_clr:
        raise ValueError(
            f"DUALWHEEL_COLLET_CLEARANCE_VIOLATION: measured clearance {min_meas_clr:.3f} mm "
            f"< min_collet_clearance_mm={min_req_clr:.3f} mm."
        )

    if machine_dir is not None and tool_recipe is not None:
        base_dir = Path(machine_dir)
        solids_chk = {
            lk.id: get_cached_link_solid(lk, base_dir=base_dir) for lk in eff_manifest.links
        }
        col_chk = CollisionEngine(eff_manifest, solids_chk)
        pio_chk = ProcessIOState(spindle_on=True, is_rapid=False)
        stickout = float(tool_recipe.effective_stickout_mm)
        q_chk = {"X": (x_w0 - r_eff2 - stickout) - x_collet_0, "Y": 0.0, "Z": 0.0, "C": 0.0}
        if col_chk.check(solver.solve(q_chk, enforce_limits=False), pio_chk).has_fatal_crash:
            raise ValueError(
                "DUALWHEEL_COLLET_CLEARANCE_VIOLATION: 3D CollisionEngine detected fatal collet interference."
            )

    return DualWheelCalibrationResult(
        effective_manifest=eff_manifest,
        wheel1_effective_diameter_mm=round(d_eff1, 6),
        wheel2_effective_diameter_mm=round(d_eff2, 6),
        wheel1_effective_radius_mm=round(r_eff1, 6),
        wheel2_effective_radius_mm=round(r_eff2, 6),
        wheel2_width_mm=round(w2, 6),
        wheel1_bevel_angle_deg=round(bevel_deg, 6),
        spacer_width_mm=round(spacer_w, 6),
        min_measured_collet_clearance_mm=round(min_meas_clr, 6),
        collet_clearance_pass=True,
    )


def build_prefluted_endmill_solid(
    tool_recipe: GrinderToolRecipe,
    *,
    actual_stickout_mm: Optional[float] = None,
    actual_c0_deg: Optional[float] = None,
    flute_radial_offsets_mm: Optional[Sequence[float]] = None,
    sections: int = 128,
    core_ratio: float = 0.52,
) -> LinkSolid:
    """Build a watertight 2-manifold right-hand helical pre-fluted end-mill `LinkSolid` in `workpiece` frame.

    Workpiece frame convention:
    - Collet face at `z_wp = 0.0`, shank extending to `-(L_eff - stickout)`, tool tip at `+stickout`.
    - At `C = c_cmd_k`, flute `k`'s cutting edge aligns with `+Y_world` (`phi = 90°`), so at tip `z_wp = stickout`:
      `phi_tip_k = (90.0 - c_cmd_k) % 360.0`.
    - Empty helical chip gullet lies ahead of the leading rake face in `+phi`: `[phi_tip_k, phi_tip_k + gullet_span]`,
      twisting by `ΔC_helix = 360° * ΔX_depth * tan(β) / (π * D_eff)` with axial depth behind the tip.
    """
    d_eff = float(tool_recipe.effective_diameter_mm)
    r_tool = 0.5 * d_eff
    l_eff = float(tool_recipe.effective_length_mm)
    stickout = (
        float(actual_stickout_mm)
        if actual_stickout_mm is not None
        else float(tool_recipe.effective_stickout_mm)
    )
    c0_val = (
        float(actual_c0_deg)
        if actual_c0_deg is not None
        else float(tool_recipe.c0_datum_deg)
    )
    flute_len = min(float(tool_recipe.flute_length_mm), max(4.0, stickout - 3.0))
    helix_deg = float(tool_recipe.helix_angle_deg)

    rel_angles = list(tool_recipe.flute_c_angles_deg)
    n_flutes = len(rel_angles)
    rad_offsets: List[float] = [0.0] * n_flutes
    if flute_radial_offsets_mm is not None:
        if len(flute_radial_offsets_mm) != n_flutes:
            raise ValueError(
                f"flute_radial_offsets_mm length ({len(flute_radial_offsets_mm)}) must equal num_flutes ({n_flutes})"
            )
        rad_offsets = [float(x) for x in flute_radial_offsets_mm]

    max_pos_dr = max([0.0] + rad_offsets)
    r_flute_blank = r_tool + max_pos_dr

    # Base cylindrical blank from z_min = -(l_eff - stickout) to z_max = +stickout
    z_min_blank = -(l_eff - stickout)
    z_bottom = stickout - flute_len
    if max_pos_dr > 1e-7:
        shank_h = max(0.5, z_bottom - z_min_blank + 0.2)
        shank_mf = m3d.Manifold.cylinder(shank_h, r_tool, r_tool, int(sections)).translate(
            [0.0, 0.0, z_min_blank]
        )
        head_mf = m3d.Manifold.cylinder(
            flute_len, r_flute_blank, r_flute_blank, int(sections)
        ).translate([0.0, 0.0, z_bottom])
        cyl = shank_mf + head_mf
    else:
        cyl = m3d.Manifold.cylinder(l_eff, r_tool, r_tool, int(sections)).translate(
            [0.0, 0.0, z_min_blank]
        )

    sorted_rel = sorted(float(a) % 360.0 for a in rel_angles)
    if n_flutes <= 1:
        min_pitch = 360.0
    else:
        pitches = [
            (sorted_rel[(i + 1) % n_flutes] - sorted_rel[i]) % 360.0
            for i in range(n_flutes)
        ]
        min_pitch = min(p for p in pitches if p > 1e-3)

    gullet_span_deg = _effective_gullet_span_deg(min_pitch)
    eff_core_ratio = (
        max(float(core_ratio), 0.56 if n_flutes == 5 else 0.60)
        if n_flutes >= 5
        else float(core_ratio)
    )
    r_core = max(0.35 * r_tool, min(0.70 * r_tool, eff_core_ratio * r_tool))
    r_outer_cut = 1.22 * r_flute_blank

    eps_top = 0.25
    ext_height = flute_len + eps_top
    dc_flute_len = compute_helix_twist_compensation_deg(flute_len, helix_deg, d_eff)
    dc_ext_total = compute_helix_twist_compensation_deg(ext_height, helix_deg, d_eff)

    # Build 2D gullet sector polygons at z_bottom with radial subdivision right across r_tool
    # so twisted helicoid quads have zero bilinear diagonal bowing at the outer cutting edge r = r_tool.
    gullet_polys: List[List[Tuple[float, float]]] = []
    arc_steps = 16
    flute_bot_info: List[Tuple[float, float, float]] = []
    for idx_k, rel_a in enumerate(rel_angles):
        r_edge_k = max(r_core + 0.08, r_tool + rad_offsets[idx_k])
        radial_stops = [
            r_core,
            0.82 * r_edge_k,
            0.985 * r_edge_k,
            1.000 * r_edge_k,
            1.015 * r_flute_blank,
            r_outer_cut,
        ]
        c_cmd_k = c0_val + float(rel_a)
        phi_tip_k = (90.0 - c_cmd_k) % 360.0
        phi_bot_start = math.radians(phi_tip_k - dc_flute_len)
        span_rad = math.radians(gullet_span_deg)
        phi_bot_end = phi_bot_start + span_rad
        flute_bot_info.append((phi_bot_start, phi_bot_end, r_edge_k))

        poly: List[Tuple[float, float]] = [
            (rr * math.cos(phi_bot_start), rr * math.sin(phi_bot_start))
            for rr in radial_stops
        ]
        for s_idx in range(1, arc_steps + 1):
            ang = phi_bot_start + span_rad * (float(s_idx) / float(arc_steps))
            poly.append((r_outer_cut * math.cos(ang), r_outer_cut * math.sin(ang)))
        for rr in reversed(radial_stops[1:-1]):
            poly.append((rr * math.cos(phi_bot_end), rr * math.sin(phi_bot_end)))
        for s_idx in range(arc_steps, 0, -1):
            ang = phi_bot_start + span_rad * (float(s_idx) / float(arc_steps))
            poly.append((r_core * math.cos(ang), r_core * math.sin(ang)))
        gullet_polys.append(poly)

    cs_gullets = m3d.CrossSection(gullet_polys)
    n_divs = max(28, int(round(1.2 * ext_height)))
    gullet_3d = m3d.Manifold.extrude(
        cs_gullets,
        height=ext_height,
        n_divisions=n_divs,
        twist_degrees=dc_ext_total,
    ).translate([0.0, 0.0, z_bottom])

    fluted_mf = cyl - gullet_3d

    # Trim per-flute outer tooth lands when radial offsets / chipped edges are present
    if any(abs(dr) > 1e-7 for dr in rad_offsets) and n_flutes >= 1:
        # Sort flutes by CCW polar angle at z_bottom so each tooth k spans [prev_gullet_end, cur_gullet_start]
        ordered_bot = sorted(
            flute_bot_info,
            key=lambda item: (math.degrees(item[0]) % 360.0),
        )
        trim_polys: List[List[Tuple[float, float]]] = []
        for idx_b, (p_start, _p_end, r_edge_k) in enumerate(ordered_bot):
            if r_edge_k >= r_flute_blank - 1e-7:
                continue
            prev_end = ordered_bot[(idx_b - 1) % len(ordered_bot)][1]
            ang_lo_deg = math.degrees(prev_end) % 360.0
            ang_hi_deg = math.degrees(p_start) % 360.0
            tooth_span_deg = (ang_hi_deg - ang_lo_deg) % 360.0
            if tooth_span_deg <= 0.5:
                tooth_span_deg = 30.0
            pad_deg = min(4.0, 0.25 * gullet_span_deg)
            a0 = math.radians(ang_lo_deg - pad_deg)
            span_t = math.radians(tooth_span_deg + 2.0 * pad_deg)
            t_steps = max(12, int(round(math.degrees(span_t) / 2.5)))
            t_poly: List[Tuple[float, float]] = [
                (
                    r_outer_cut * math.cos(a0 + span_t * (k_t / float(t_steps))),
                    r_outer_cut * math.sin(a0 + span_t * (k_t / float(t_steps))),
                )
                for k_t in range(t_steps + 1)
            ]
            for k_t in range(t_steps, -1, -1):
                ang_t = a0 + span_t * (k_t / float(t_steps))
                t_poly.append((r_edge_k * math.cos(ang_t), r_edge_k * math.sin(ang_t)))
            trim_polys.append(t_poly)
        if trim_polys:
            cs_trim = m3d.CrossSection(trim_polys, m3d.FillRule.Positive)
            trim_3d = m3d.Manifold.extrude(
                cs_trim,
                height=ext_height,
                n_divisions=n_divs,
                twist_degrees=dc_ext_total,
            ).translate([0.0, 0.0, z_bottom])
            fluted_mf = fluted_mf - trim_3d

    return _make_link_solid(fluted_mf, color_hex="#b4c0d0")


def _match_recovered_flutes_to_recipe(
    raw_c_cmds_deg: Sequence[float],
    nominal_flute_angles_deg: Sequence[float],
    *,
    max_pitch_mismatch_deg: Optional[float] = None,
) -> Tuple[float, List[float], List[float], List[float]]:
    """Match blind-measured flute `C` angles against recipe pitch pattern without knowing `actual_c0_deg`."""
    nom = [float(a) % 360.0 for a in nominal_flute_angles_deg]
    n_flutes = len(nom)
    if len(raw_c_cmds_deg) == 1:
        c0_est = (float(raw_c_cmds_deg[0]) - nom[0]) % 360.0
        rec_cmds = [round((c0_est + a) % 360.0, 6) for a in nom]
        return round(c0_est, 6), [round(a, 6) for a in nom], rec_cmds, [0.0]

    if len(raw_c_cmds_deg) != n_flutes:
        raise ValueError(
            f"WRONG_FLUTE_COUNT_MOUNTED: physical tool has {len(raw_c_cmds_deg)} detected flutes "
            f"around 360 deg, but recipe expects {n_flutes} flutes."
        )

    meas_sorted = sorted(float(c) % 360.0 for c in raw_c_cmds_deg)
    best_cost = float("inf")
    best_c0 = 0.0
    best_ordered_cmds: List[float] = []

    # Try cyclic starting flute offsets on measured sorted flutes
    for shift in range(len(meas_sorted)):
        cyc = [meas_sorted[(shift + i) % len(meas_sorted)] for i in range(n_flutes)]
        # Circular mean of (cyc[i] - nom[i])
        sin_sum = sum(math.sin(math.radians(cyc[i] - nom[i])) for i in range(n_flutes))
        cos_sum = sum(math.cos(math.radians(cyc[i] - nom[i])) for i in range(n_flutes))
        c0_cand = math.degrees(math.atan2(sin_sum, cos_sum)) % 360.0
        cost = sum(
            _circular_diff_deg(cyc[i], (c0_cand + nom[i]) % 360.0) ** 2
            for i in range(n_flutes)
        )
        if cost < best_cost:
            best_cost = cost
            best_c0 = c0_cand
            best_ordered_cmds = cyc

    residuals = [
        round(_circular_diff_deg(best_ordered_cmds[i], (best_c0 + nom[i]) % 360.0), 6)
        for i in range(n_flutes)
    ]
    if max_pitch_mismatch_deg is not None and residuals:
        max_flute_residual = max(residuals)
        if max_flute_residual > float(max_pitch_mismatch_deg):
            raise ValueError(
                "FLUTE_PITCH_MISMATCH_OR_CHIPPED_EDGE: measured multi-flute pitch residual "
                f"{max_flute_residual:.4f} deg exceeds limit {float(max_pitch_mismatch_deg):.4f} deg "
                "(wrong tool pitch pattern or chipped cutting edge at probe section)."
            )

    rec_rel = [
        round((nom[0] + _signed_circular_diff_deg(best_ordered_cmds[i], best_ordered_cmds[0])) % 360.0, 6)
        for i in range(n_flutes)
    ]
    return round(best_c0, 6), rec_rel, [round(v, 6) for v in best_ordered_cmds], residuals


class _LocalFrameVirtualSensorEngine(VirtualSensorEngine):
    """Rigid-motion-invariant local-frame contact detector extending `VirtualSensorEngine`.

    Preserves 100% of `VirtualSensorEngine` rising-edge, adaptive `< 0.1 um` bisection,
    and overtravel logic from frozen `core/virtual_sensors.py`, while transforming only the
    smaller mesh (the low-triangle probe pad) into the larger mesh's fixed local frame
    (`Vol((T_target^-1 @ T_sensor * S) ^ W) == Vol((T_sensor * S) ^ (T_target * W))`).
    """

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._solid_meta: Dict[int, Tuple[int, Tuple[float, float, float, float, float, float]]] = {}

    def _meta_for_solid(
        self, solid: LinkSolid
    ) -> Tuple[int, Tuple[float, float, float, float, float, float]]:
        key = id(solid)
        cached = self._solid_meta.get(key)
        if cached is not None:
            return cached
        c = solid.local_center
        h = solid.local_half_extents
        local_aabb = (
            float(c[0] - h[0]),
            float(c[1] - h[1]),
            float(c[2] - h[2]),
            float(c[0] + h[0]),
            float(c[1] + h[1]),
            float(c[2] + h[2]),
        )
        meta = (int(solid.manifold.num_tri()), local_aabb)
        self._solid_meta[key] = meta
        return meta

    def _detect_contact(
        self,
        sensor: VirtualSensorSpec,
        state: KinematicState,
        extra_poses: Mapping[str, np.ndarray],
    ) -> Optional[str]:
        sensor_pair = self._body_solid_and_pose(sensor.sensor_link, state, extra_poses)
        if sensor_pair is None:
            return None
        sensor_solid, sensor_pose = sensor_pair
        sensor_aabb = _compute_world_aabb_tuple(
            sensor_solid.local_center, sensor_solid.local_half_extents, sensor_pose
        )
        s_tris, s_local_aabb = self._meta_for_solid(sensor_solid)

        for target_id in self._resolve_target_ids(sensor):
            target_pair = self._body_solid_and_pose(target_id, state, extra_poses)
            if target_pair is None:
                continue
            target_solid, target_pose = target_pair
            target_aabb = _compute_world_aabb_tuple(
                target_solid.local_center, target_solid.local_half_extents, target_pose
            )
            if not _aabb_tuples_overlap(sensor_aabb, target_aabb):
                continue

            t_tris, t_local_aabb = self._meta_for_solid(target_solid)
            if t_tris >= s_tris:
                t_s_in_t = _invert_orthonormal(target_pose) @ sensor_pose
                s_in_t_aabb = _compute_world_aabb_tuple(
                    sensor_solid.local_center, sensor_solid.local_half_extents, t_s_in_t
                )
                if not _aabb_tuples_overlap(s_in_t_aabb, t_local_aabb):
                    continue
                sensor_in_target = sensor_solid.manifold.transform(t_s_in_t[:3, :])
                inter = sensor_in_target ^ target_solid.manifold
            else:
                t_t_in_s = _invert_orthonormal(sensor_pose) @ target_pose
                t_in_s_aabb = _compute_world_aabb_tuple(
                    target_solid.local_center, target_solid.local_half_extents, t_t_in_s
                )
                if not _aabb_tuples_overlap(t_in_s_aabb, s_local_aabb):
                    continue
                target_in_sensor = target_solid.manifold.transform(t_t_in_s[:3, :])
                inter = sensor_solid.manifold ^ target_in_sensor

            if not inter.is_empty() and float(inter.volume()) > 0.0:
                return target_id
        return None


def _execute_blind_two_station_probe(
    manifest: MachineManifest,
    solids: Mapping[str, LinkSolid],
    wp_solid: LinkSolid,
    tool_recipe: GrinderToolRecipe,
    config: MrAe20ProbingConfig,
) -> MrAe20ProbingResult:
    """Execute zero-cheating blind 2-station closed-loop probing against `wp_solid` ONLY."""
    solver = KinematicTreeSolver(manifest)
    col_engine = CollisionEngine(manifest, solids)
    col_engine.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
    col_eval = ConservativeCollisionEvaluator(col_engine, evaluate_watchlist=False)
    sensor_engine = _LocalFrameVirtualSensorEngine(manifest, solver, solids)
    sensor_engine.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")

    d_eff = float(tool_recipe.effective_diameter_mm)
    r_tool = 0.5 * d_eff
    nominal_stickout = float(tool_recipe.effective_stickout_mm)
    helix_deg = float(tool_recipe.helix_angle_deg)

    # Calibrated world geometry of workpiece mount & both stations at reference q_zero
    q_zero = {ax: 0.0 for ax in manifest.axis_mapping}
    st_zero = solver.solve(q_zero, enforce_limits=False)
    wp_zero_pos = st_zero.mount_poses["workpiece"][:3, 3]
    x_collet_at_zero = float(wp_zero_pos[0])
    y_wp_at_zero = float(wp_zero_pos[1])
    z_wp_center = float(wp_zero_pos[2])

    # Station 1 (`LTC0_AXIAL_SETTER` / `ltc0_axial_setter`) world pose at Z=0
    s1_spec = next(s for s in manifest.virtual_sensors if s.plc_input == "IN20" or "AXIAL" in s.id)
    s2_spec = next(s for s in manifest.virtual_sensors if s.plc_input == "IN21" or "ROTARY" in s.id)

    s1_pose_z0 = st_zero.link_poses[s1_spec.sensor_link]
    s1_solid = solids[s1_spec.sensor_link]
    # Transform local AABB corners of s1_solid into world at Z=0 to locate -X anvil face & (Y,Z) center
    s1_c = s1_solid.local_center
    s1_he = s1_solid.local_half_extents
    s1_world_center_z0 = (s1_pose_z0[:3, :3] @ s1_c) + s1_pose_z0[:3, 3]
    s1_world_he = np.abs(s1_pose_z0[:3, :3]) @ s1_he
    x_s1_face = float(s1_world_center_z0[0] - s1_world_he[0])
    y_s1_center = float(s1_world_center_z0[1])
    z_s1_axis_align = float(z_wp_center - s1_world_center_z0[2])
    y_s1_axis_align = float(y_s1_center - y_wp_at_zero)

    # Station 2 (`LTC1_ROTARY_SETTER` / `ltc1_rotary_setter`) world pose at Z=0
    s2_pose_z0 = st_zero.link_poses[s2_spec.sensor_link]
    s2_solid = solids[s2_spec.sensor_link]
    s2_world_center_z0 = (s2_pose_z0[:3, :3] @ s2_solid.local_center) + s2_pose_z0[:3, 3]
    s2_world_he = np.abs(s2_pose_z0[:3, :3]) @ s2_solid.local_half_extents
    x_s2_center = float(s2_world_center_z0[0])
    y_s2_left = float(s2_world_center_z0[1] - s2_world_he[1])
    z_s2_bottom_at_z0 = float(s2_world_center_z0[2] - s2_world_he[2])

    steps: List[ProbeWaypointStep] = []
    critical_crashes = 0
    max_overtravel = 0.0
    max_periph_sweep = 0.0

    def _record_and_check_step(
        step_tag: str,
        station: Literal["station1_axial", "station2_rotary", "transit"],
        motion_mode: Literal["rapid", "feed", "probe_x", "probe_z", "probe_c"],
        q_a: Dict[str, float],
        q_b: Dict[str, float],
        armed_sensor: Optional[str] = None,
    ) -> Tuple[Dict[str, float], Optional[ProbeTriggerEvent]]:
        nonlocal critical_crashes, max_overtravel, max_periph_sweep
        armed_set = {armed_sensor} if armed_sensor is not None else set()
        pio = ProcessIOState(
            spindle_on=False,
            is_rapid=(motion_mode == "rapid"),
            armed_probes=armed_set,
        )
        ev: Optional[ProbeTriggerEvent] = None
        if armed_sensor is not None:
            ev = sensor_engine.check_step(q_a, q_b, pio, auto_disarm=False)

        q_end = dict(ev.latched_axes) if ev is not None else dict(q_b)
        xy_moved = (
            abs(float(q_end.get("X", 0.0)) - float(q_a.get("X", 0.0))) > 1e-6
            or abs(float(q_end.get("Y", 0.0)) - float(q_a.get("Y", 0.0))) > 1e-6
        )
        if (
            ev is not None
            or xy_moved
            or motion_mode in ("rapid", "feed", "probe_x")
            or (len(steps) % 5 == 0)
        ):
            rep = col_eval.check(solver.solve(q_end, enforce_limits=False), pio)
            if rep.has_fatal_crash:
                critical_crashes += 1

        ot_mm = float(ev.overtravel_mm) if ev is not None else 0.0
        periph_mm = 0.0
        if motion_mode == "probe_c":
            dc_rem_deg = (
                abs(float(q_b["C"]) - float(ev.latched_axes["C"]))
                if ev is not None
                else abs(float(q_b["C"]) - float(q_a["C"]))
            )
            periph_mm = r_tool * math.radians(dc_rem_deg)
            max_periph_sweep = max(max_periph_sweep, periph_mm)
        if ev is not None:
            max_overtravel = max(max_overtravel, ot_mm)

        steps.append(
            ProbeWaypointStep(
                step_tag=step_tag,
                station=station,
                motion_mode=motion_mode,
                start_axes={k: round(float(v), 6) for k, v in q_a.items()},
                target_axes={k: round(float(v), 6) for k, v in q_end.items()},
                armed_sensor_id=armed_sensor,
                plc_input=(ev.plc_input if ev is not None else None),
                latched=(ev is not None),
                overtravel_mm=round(ot_mm, 6),
                peripheral_sweep_mm=round(periph_mm, 6),
            )
        )
        return q_end, ev

    curr_q = home_axes_for_manifest(manifest)
    curr_q["C"] = float(config.initial_c_deg)

    # ------------------------------------------------------------------
    # STATION 1: Axial Stickout Touch-Off (`LTC0_AXIAL_SETTER` / `IN20`)
    # ------------------------------------------------------------------
    approach_clr = float(config.pocket_x_approach_clearance_mm)
    max_srch = float(config.max_search_distance_mm)
    x_expected_touch = x_s1_face - x_collet_at_zero - nominal_stickout
    x_s1_approach = x_expected_touch - approach_clr
    x_s1_max_search = x_s1_approach + max_srch

    # Safety Guard 1: Reject premature rapid G0 contact along +X approach before slow search starts!
    q_s1_far_safe = {
        "X": min(float(curr_q["X"]), x_s1_approach - 15.0),
        "Y": y_s1_axis_align,
        "Z": z_s1_axis_align,
        "C": float(config.initial_c_deg),
    }
    q_s1_align = {
        "X": x_s1_approach,
        "Y": y_s1_axis_align,
        "Z": z_s1_axis_align,
        "C": float(config.initial_c_deg),
    }
    early_rapid_hit = sensor_engine.check_step(
        q_s1_far_safe,
        q_s1_align,
        ProcessIOState(spindle_on=False, is_rapid=True, armed_probes={s1_spec.id}),
        auto_disarm=False,
    )
    if early_rapid_hit is not None:
        raise ValueError(
            "STATION1_RAPID_APPROACH_PREMATURE_CONTACT: workpiece contacted LTC0_AXIAL_SETTER "
            f"during rapid G0 approach at X={float(early_rapid_hit.latched_axes['X']):.4f} mm "
            f"before reaching approach stop X={x_s1_approach:.4f} mm "
            f"(increase pocket_x_approach_clearance_mm={approach_clr:.2f} mm or check tool stickout)."
        )

    curr_q, _ = _record_and_check_step("s1_rapid_align", "station1_axial", "rapid", curr_q, q_s1_align)

    latched_s1_ev: Optional[ProbeTriggerEvent] = None
    step_dx = float(config.probe_linear_step_mm)
    while float(curr_q["X"]) < x_s1_max_search - 1e-9:
        nxt_x = min(x_s1_max_search, float(curr_q["X"]) + step_dx)
        q_try = {**curr_q, "X": nxt_x}
        curr_q, ev1 = _record_and_check_step(
            "s1_probe_x", "station1_axial", "probe_x", curr_q, q_try, armed_sensor=s1_spec.id
        )
        if ev1 is not None:
            latched_s1_ev = ev1
            break

    if latched_s1_ev is None:
        raise ValueError(
            "STATION1_MAX_SEARCH_DISTANCE_EXCEEDED: Station 1 (LTC0_AXIAL_SETTER) failed to latch "
            f"workpiece tip within max_search_distance_mm={max_srch:.3f} mm from approach X={x_s1_approach:.4f} mm."
        )

    latched_x0_axis = float(latched_s1_ev.latched_axes["X"])
    measured_stickout_mm = x_s1_face - (x_collet_at_zero + latched_x0_axis)

    # Retract -X from Station 1
    q_s1_retract = {**curr_q, "X": min(x_s1_approach, latched_x0_axis) - 4.0}
    curr_q, _ = _record_and_check_step("s1_retract_x", "station1_axial", "rapid", curr_q, q_s1_retract)

    if not config.run_station2:
        sym_p_s1 = compute_flute_pattern_symmetry_period_deg(tool_recipe.flute_c_angles_deg)
        nom_fl = [round(float(a) % 360.0, 6) for a in tool_recipe.flute_c_angles_deg]
        return MrAe20ProbingResult(
            nominal_stickout_mm=round(nominal_stickout, 6),
            measured_stickout_mm=round(measured_stickout_mm, 6),
            stickout_offset_measured_mm=round(measured_stickout_mm - nominal_stickout, 6),
            latched_x0_axis_mm=round(latched_x0_axis, 6),
            raw_measured_stickout_mm=round(measured_stickout_mm, 6),
            raw_latched_x0_axis_mm=round(latched_x0_axis, 6),
            latched_x0_squared_axis_mm=round(latched_x0_axis, 6),
            faceoff_stock_removed_mm=0.0,
            latched_c_raw_deg=[],
            c0_datum_deg=0.0,
            flute_c_angles_deg=nom_fl,
            recovered_commanded_c_deg=nom_fl,
            symmetry_period_deg=sym_p_s1,
            axial_probe_depth_mm=0.0,
            pad_elevation_mm=0.0,
            helix_twist_comp_deg=0.0,
            pad_elevation_comp_deg=0.0,
            max_overtravel_mm=round(max_overtravel, 6),
            max_peripheral_sweep_mm=0.0,
            z_lifted_before_x_retract=True,
            safe_z_floor_mm=round((z_wp_center + r_tool + 1.0) - z_s2_bottom_at_z0, 6),
            critical_collision_count=critical_crashes,
            gullet_seek_retries=0,
            all_flutes_integrity_verified=False,
            detected_flute_count=len(nom_fl),
            steps=steps,
        )

    # ------------------------------------------------------------------
    # STATION 2: 5-Step Helical Flute `C0` Latch (`LTC1_ROTARY_SETTER` / `IN21`)
    # ------------------------------------------------------------------
    axial_depth_mm = (
        float(config.axial_probe_depth_mm)
        if config.axial_probe_depth_mm is not None
        else min(5.5, max(1.8, 0.25 * float(tool_recipe.flute_length_mm)))
    )

    sorted_nom = sorted(float(a) % 360.0 for a in tool_recipe.flute_c_angles_deg)
    if len(sorted_nom) <= 1:
        min_recipe_pitch = 360.0
        max_recipe_pitch = 360.0
    else:
        pitches_nom = [
            (sorted_nom[(i + 1) % len(sorted_nom)] - sorted_nom[i]) % 360.0
            for i in range(len(sorted_nom))
        ]
        min_recipe_pitch = min(pitches_nom)
        max_recipe_pitch = max(pitches_nom)

    pad_angle_deg = float(config.target_pad_angle_deg)
    if "target_pad_angle_deg" not in config.model_fields_set and min_recipe_pitch < 75.0:
        pad_angle_deg = max(pad_angle_deg, 44.0 if min_recipe_pitch < 64.0 else 40.0)
    pad_elevation_mm = r_tool * math.sin(math.radians(pad_angle_deg))

    effective_corridor_pitch = (
        min(min_recipe_pitch, 85.0) if config.verify_all_flutes_integrity else min_recipe_pitch
    )
    pad_y_left_ratio = compute_rotary_pad_left_offset_ratio(pad_angle_deg, effective_corridor_pitch)

    # Position tool center so:
    # - X_tip_world = x_s2_center + axial_depth_mm  => sensor center is at exact ΔX_depth behind measured tip
    # - Y_tool_world = y_s2_left - pad_y_left_ratio * r_tool => adaptive gullet corridor across [15°, 60°]
    x_s2_pocket = (x_s2_center + axial_depth_mm) - x_collet_at_zero - measured_stickout_mm
    x_s2_outside = (
        (x_s2_center - 12.0 - float(config.pocket_x_approach_clearance_mm))
        - x_collet_at_zero
        - measured_stickout_mm
    )
    y_s2_align = (y_s2_left - pad_y_left_ratio * r_tool) - y_wp_at_zero
    y_s2_center_align = float(s2_world_center_z0[1]) - y_wp_at_zero
    z_s2_safe_high = (z_wp_center + r_tool + float(config.safe_z_clearance_mm)) - z_s2_bottom_at_z0
    z_s2_immerse = (z_wp_center + pad_elevation_mm) - z_s2_bottom_at_z0
    safe_z_floor_mm = (z_wp_center + r_tool + 1.0) - z_s2_bottom_at_z0

    # Transit outside pocket at safe high Z first
    q_s2_pre = {"X": x_s2_outside, "Y": y_s2_align, "Z": z_s2_safe_high, "C": float(curr_q["C"])}
    curr_q, _ = _record_and_check_step("s2_pre_align_high_z", "transit", "rapid", curr_q, q_s2_pre)

    # STEP (1): Enter +X into rectangular pocket at safe high Z
    q_s2_enter = {**curr_q, "X": x_s2_pocket, "Z": z_s2_safe_high}
    curr_q, _ = _record_and_check_step("s2_step1_enter_x_high_z", "station2_rotary", "feed", curr_q, q_s2_enter)

    full_integrity = bool(config.verify_all_flutes_integrity)
    n_flutes_target = (
        max(12, int(tool_recipe.num_flutes) + 4)
        if full_integrity
        else (int(tool_recipe.num_flutes) if config.probe_all_flutes else 1)
    )
    gullet_span_s2 = _effective_gullet_span_deg(min_recipe_pitch)
    if full_integrity:
        gullet_seek_step_deg = (
            5.5 if min_recipe_pitch >= 75.0 else min(3.8, max(2.8, 0.14 * gullet_span_s2))
        )
    else:
        gullet_seek_step_deg = min(
            6.5,
            max(3.2 if min_recipe_pitch < 75.0 else 4.5, 0.08 * min_recipe_pitch),
        )
    r_sensor_origin = math.hypot(
        pad_y_left_ratio * r_tool + float(s2_world_he[1]),
        pad_elevation_mm + float(s2_world_he[2]),
    )
    dc_step_deg = min(
        5.5,
        math.degrees(float(config.max_peripheral_step_mm) / max(r_tool, r_sensor_origin, 0.5)),
    )

    latched_c_raw: List[float] = []
    gullet_seek_retries = 0
    s2_trace_for_guard: List[Dict[str, Any]] = [
        {"step": "s2_step1_enter_x_high_z", "axes": dict(curr_q)}
    ]

    for flute_probe_idx in range(n_flutes_target):
        # STEP (2): Plunge -Z immersing horizontal ceiling pad into flute gullet (armed for land protection!)
        immersed_cleanly = False
        max_seek_tries = 115 if min_recipe_pitch < 75.0 else (78 if full_integrity else 60)
        for _seek_try in range(max_seek_tries):
            land_hit = False
            while float(curr_q["Z"]) > z_s2_immerse + 1e-9:
                nxt_z = max(z_s2_immerse, float(curr_q["Z"]) - step_dx)
                q_z_try = {**curr_q, "Z": nxt_z}
                curr_q, ev_z = _record_and_check_step(
                    f"s2_step2_plunge_z_f{flute_probe_idx + 1}",
                    "station2_rotary",
                    "probe_z",
                    curr_q,
                    q_z_try,
                    armed_sensor=s2_spec.id,
                )
                s2_trace_for_guard.append({"step": "plunge_z", "axes": dict(curr_q)})
                if ev_z is not None:
                    land_hit = True
                    break

            if not land_hit:
                immersed_cleanly = True
                break

            # Tooth land was parked beneath the pad -> lift +Z clear FIRST, seek gullet in +C, retry!
            gullet_seek_retries += 1
            q_lift_retry = {**curr_q, "Z": z_s2_safe_high}
            curr_q, _ = _record_and_check_step(
                "s2_gullet_seek_lift_z", "station2_rotary", "rapid", curr_q, q_lift_retry
            )
            s2_trace_for_guard.append({"step": "gullet_seek_lift_z", "axes": dict(curr_q)})
            q_rot_retry = {**curr_q, "C": float(curr_q["C"]) + gullet_seek_step_deg}
            curr_q, _ = _record_and_check_step(
                "s2_gullet_seek_index_c", "station2_rotary", "rapid", curr_q, q_rot_retry
            )
            s2_trace_for_guard.append({"step": "gullet_seek_index_c", "axes": dict(curr_q)})

        if not immersed_cleanly:
            raise RuntimeError("Station 2 failed to immerse probe pad into flute gullet after retries")

        # STEP (3): Hold XYZ stationary, rotate +C to latch leading helical rake face (`IN21`)
        c_search_limit = float(curr_q["C"]) + (365.0 if full_integrity else (max_recipe_pitch + 35.0))
        ev_c_latched: Optional[ProbeTriggerEvent] = None
        while float(curr_q["C"]) < c_search_limit - 1e-9:
            nxt_c = min(c_search_limit, float(curr_q["C"]) + dc_step_deg)
            q_c_try = {**curr_q, "C": nxt_c}
            curr_q, ev_c = _record_and_check_step(
                f"s2_step3_latch_c_f{flute_probe_idx + 1}",
                "station2_rotary",
                "probe_c",
                curr_q,
                q_c_try,
                armed_sensor=s2_spec.id,
            )
            s2_trace_for_guard.append({"step": "latch_c", "axes": dict(curr_q)})
            if ev_c is not None:
                ev_c_latched = ev_c
                break

        if ev_c_latched is None:
            raise RuntimeError(
                f"Station 2 (LTC1_ROTARY_SETTER) failed to latch flute {flute_probe_idx + 1} rake face"
            )

        latched_c_val = float(ev_c_latched.latched_axes["C"])

        # STEP (4): MANDATORY +Z lift completely clear of helical flute FIRST!
        q_lift_clear = {**curr_q, "Z": z_s2_safe_high}
        curr_q, _ = _record_and_check_step(
            f"s2_step4_lift_z_clear_f{flute_probe_idx + 1}",
            "station2_rotary",
            "rapid",
            curr_q,
            q_lift_clear,
        )
        s2_trace_for_guard.append({"step": "lift_z_clear", "axes": dict(curr_q)})

        rev_complete_deg = (
            342.0 if min_recipe_pitch >= 65.0 else (360.0 - 0.35 * min_recipe_pitch)
        )
        if full_integrity and latched_c_raw and (latched_c_val - latched_c_raw[0]) >= rev_complete_deg:
            # Completed full 360-deg revolution and re-latched Flute 1
            break

        latched_c_raw.append(round(latched_c_val, 6))

        # Advance past current rake edge at safe high Z if probing additional flutes
        if full_integrity or (flute_probe_idx + 1 < n_flutes_target):
            min_next_step = (
                (18.0 if min_recipe_pitch >= 70.0 else max(11.0, 0.26 * min_recipe_pitch))
                if full_integrity
                else max(
                    8.0,
                    min(
                        max(32.0 if min_recipe_pitch >= 75.0 else 18.0, min_recipe_pitch - 20.0),
                        0.72 * min_recipe_pitch,
                    ),
                )
            )
            q_next_gullet = {**curr_q, "C": latched_c_val + min_next_step}
            curr_q, _ = _record_and_check_step(
                f"s2_index_next_gullet_f{flute_probe_idx + 2}",
                "station2_rotary",
                "rapid",
                curr_q,
                q_next_gullet,
            )
            s2_trace_for_guard.append({"step": "index_next_gullet", "axes": dict(curr_q)})

    detected_flute_count = len(latched_c_raw)
    blade_half_x = float(s2_world_he[0])
    effective_contact_depth_mm = (
        axial_depth_mm - blade_half_x if helix_deg >= 0.0 else axial_depth_mm + blade_half_x
    )
    dc_helix = compute_helix_twist_compensation_deg(effective_contact_depth_mm, helix_deg, d_eff)
    dc_pad_nom = compute_pad_elevation_compensation_deg(pad_elevation_mm, r_tool)

    flute_radii_mm: List[float] = []
    radial_runout_est_mm = 0.0
    max_radial_chip_mm = 0.0

    if full_integrity:
        if detected_flute_count != int(tool_recipe.num_flutes):
            # Lift clear (already at z_s2_safe_high) and retract -X safely before raising
            q_s2_abort_ret = {**curr_q, "X": x_s2_outside, "Z": z_s2_safe_high}
            curr_q, _ = _record_and_check_step(
                "s2_step5_retract_x", "station2_rotary", "rapid", curr_q, q_s2_abort_ret
            )
            s2_trace_for_guard.append({"step": "retract_x", "axes": dict(curr_q)})
            validate_five_step_rotary_probe_sequence(
                s2_trace_for_guard, safe_z_floor_mm=safe_z_floor_mm
            )
            expected_n = int(tool_recipe.num_flutes)
            if 0 < detected_flute_count < expected_n and expected_n >= 2:
                import itertools

                raw_partial = sorted(
                    ((c_lat - dc_helix - dc_pad_nom) % 360.0) for c_lat in latched_c_raw
                )
                is_equal_mounted_tool = False
                if detected_flute_count >= 2:
                    eq_pitch = 360.0 / float(detected_flute_count)
                    gaps = [
                        (raw_partial[(k + 1) % detected_flute_count] - raw_partial[k]) % 360.0
                        for k in range(detected_flute_count)
                    ]
                    is_equal_mounted_tool = max(abs(g - eq_pitch) for g in gaps) <= max(
                        2.5, float(config.max_pitch_mismatch_deg)
                    )
                matches_partial_recipe_slots = detected_flute_count == 1
                if not is_equal_mounted_tool and detected_flute_count >= 2:
                    nom_slots = [float(a) % 360.0 for a in tool_recipe.flute_c_angles_deg]
                    tol_slot = max(2.5, float(config.max_pitch_mismatch_deg))
                    for sub_nom in itertools.combinations(nom_slots, detected_flute_count):
                        for shift_k in range(detected_flute_count):
                            cyc_p = [
                                raw_partial[(shift_k + k) % detected_flute_count]
                                for k in range(detected_flute_count)
                            ]
                            s_sum = sum(
                                math.sin(math.radians(cyc_p[k] - sub_nom[k]))
                                for k in range(detected_flute_count)
                            )
                            c_sum = sum(
                                math.cos(math.radians(cyc_p[k] - sub_nom[k]))
                                for k in range(detected_flute_count)
                            )
                            c0_sub = math.degrees(math.atan2(s_sum, c_sum)) % 360.0
                            max_res_sub = max(
                                _circular_diff_deg(cyc_p[k], (c0_sub + sub_nom[k]) % 360.0)
                                for k in range(detected_flute_count)
                            )
                            if max_res_sub <= tol_slot:
                                matches_partial_recipe_slots = True
                                break
                        if matches_partial_recipe_slots:
                            break
                if not is_equal_mounted_tool and matches_partial_recipe_slots:
                    missing_cnt = expected_n - detected_flute_count
                    raise ValueError(
                        f"RADIAL_RUNOUT_OR_CHIPPED_FLUTE_EXCEEDED: {missing_cnt} of {expected_n} "
                        f"flute(s) missed rotary pad at elevation {pad_elevation_mm:.3f} mm "
                        f"(deep radial chip > {max(0.0, r_tool - pad_elevation_mm):.3f} mm on Station 2)."
                    )
            raise ValueError(
                f"WRONG_FLUTE_COUNT_MOUNTED: physical tool has {detected_flute_count} flutes "
                f"detected over 360 deg on Station 2, but recipe '{tool_recipe.recipe_id}' "
                f"expects {expected_n} flutes."
            )

        # Measure per-flute 12-o'clock top-apex radius via vertical -Z touch on `LTC1_ROTARY_SETTER`
        q_y_center = {**curr_q, "Y": y_s2_center_align, "Z": z_s2_safe_high}
        curr_q, _ = _record_and_check_step(
            "s2_apex_align_y", "station2_rotary", "rapid", curr_q, q_y_center
        )
        s2_trace_for_guard.append({"step": "apex_align_y", "axes": dict(curr_q)})

        dc_helix_center = compute_helix_twist_compensation_deg(axial_depth_mm, helix_deg, d_eff)
        z_s2_apex_min = (z_wp_center + max(0.38 * r_tool, r_tool - 1.8)) - z_s2_bottom_at_z0

        for idx_r, c_lat_j in enumerate(latched_c_raw):
            c_tip_est_j = c_lat_j - dc_helix - dc_pad_nom
            c_apex_nom = c_tip_est_j + dc_helix_center + 90.0
            k_wrap = math.ceil((float(curr_q["C"]) - c_apex_nom - 1e-6) / 360.0)
            c_apex_cmd = c_apex_nom + 360.0 * k_wrap

            q_c_apex = {**curr_q, "C": c_apex_cmd, "Z": z_s2_safe_high}
            curr_q, _ = _record_and_check_step(
                f"s2_apex_index_c_f{idx_r + 1}",
                "station2_rotary",
                "rapid",
                curr_q,
                q_c_apex,
            )
            s2_trace_for_guard.append({"step": "apex_index_c", "axes": dict(curr_q)})

            z_s2_apex_pre = min(
                z_s2_safe_high,
                max(z_s2_apex_min + 1.2, (z_wp_center + r_tool + 1.2) - z_s2_bottom_at_z0),
            )
            if z_s2_apex_pre < float(curr_q["Z"]) - 1e-6:
                curr_q, ev_pre = _record_and_check_step(
                    f"s2_apex_pre_z_f{idx_r + 1}",
                    "station2_rotary",
                    "probe_z",
                    curr_q,
                    {**curr_q, "Z": z_s2_apex_pre},
                    armed_sensor=s2_spec.id,
                )
                s2_trace_for_guard.append({"step": "apex_pre_z", "axes": dict(curr_q)})
            else:
                ev_pre = None

            ev_apex: Optional[ProbeTriggerEvent] = ev_pre
            while ev_apex is None and float(curr_q["Z"]) > z_s2_apex_min + 1e-9:
                nxt_z_ap = max(z_s2_apex_min, float(curr_q["Z"]) - step_dx)
                q_z_ap = {**curr_q, "Z": nxt_z_ap}
                curr_q, ev_ap = _record_and_check_step(
                    f"s2_apex_probe_z_f{idx_r + 1}",
                    "station2_rotary",
                    "probe_z",
                    curr_q,
                    q_z_ap,
                    armed_sensor=s2_spec.id,
                )
                s2_trace_for_guard.append({"step": "apex_probe_z", "axes": dict(curr_q)})
                if ev_ap is not None:
                    ev_apex = ev_ap
                    break

            q_lift_ap = {**curr_q, "Z": z_s2_safe_high}
            curr_q, _ = _record_and_check_step(
                f"s2_apex_lift_z_f{idx_r + 1}",
                "station2_rotary",
                "rapid",
                curr_q,
                q_lift_ap,
            )
            s2_trace_for_guard.append({"step": "apex_lift_z", "axes": dict(curr_q)})

            if ev_apex is None:
                raise ValueError(
                    f"RADIAL_RUNOUT_OR_CHIPPED_FLUTE_EXCEEDED: flute {idx_r + 1} deeply chipped "
                    "beyond radial search floor on Station 2."
                )
            r_meas_j = (z_s2_bottom_at_z0 + float(ev_apex.latched_axes["Z"])) - z_wp_center
            flute_radii_mm.append(round(r_meas_j, 6))

        q_y_restore = {**curr_q, "Y": y_s2_align, "Z": z_s2_safe_high}
        curr_q, _ = _record_and_check_step(
            "s2_apex_restore_y", "station2_rotary", "rapid", curr_q, q_y_restore
        )
        s2_trace_for_guard.append({"step": "apex_restore_y", "axes": dict(curr_q)})

        if flute_radii_mm:
            radial_runout_est_mm = round(max(flute_radii_mm) - min(flute_radii_mm), 6)
            max_radial_chip_mm = round(
                max(0.0, max(r_tool - rv for rv in flute_radii_mm)),
                6,
            )

    # STEP (5): Safe -X retract out of rectangular pocket AFTER +Z is verified clear
    q_s2_retract = {**curr_q, "X": x_s2_outside, "Z": z_s2_safe_high}
    curr_q, _ = _record_and_check_step(
        "s2_step5_retract_x", "station2_rotary", "rapid", curr_q, q_s2_retract
    )
    s2_trace_for_guard.append({"step": "retract_x", "axes": dict(curr_q)})

    validate_five_step_rotary_probe_sequence(s2_trace_for_guard, safe_z_floor_mm=safe_z_floor_mm)

    if full_integrity and (
        radial_runout_est_mm > float(config.max_radial_runout_mm)
        or max_radial_chip_mm > float(config.max_radial_chip_mm)
    ):
        raise ValueError(
            f"RADIAL_RUNOUT_OR_CHIPPED_FLUTE_EXCEEDED: measured TIR={radial_runout_est_mm:.4f} mm "
            f"(limit {float(config.max_radial_runout_mm):.4f} mm), "
            f"max_radial_chip={max_radial_chip_mm:.4f} mm "
            f"(limit {float(config.max_radial_chip_mm):.4f} mm)."
        )

    if full_integrity and len(flute_radii_mm) == len(latched_c_raw):
        raw_c_cmds = []
        for c_lat, r_j in zip(latched_c_raw, flute_radii_mm):
            eff_r_j = max(r_j, pad_elevation_mm + 1e-5)
            dc_pad_j = compute_pad_elevation_compensation_deg(pad_elevation_mm, eff_r_j)
            raw_c_cmds.append((c_lat - dc_helix - dc_pad_j) % 360.0)
    else:
        raw_c_cmds = [(c_lat - dc_helix - dc_pad_nom) % 360.0 for c_lat in latched_c_raw]

    c0_rec, flute_rel_rec, flute_cmd_rec, pitch_residuals = _match_recovered_flutes_to_recipe(
        raw_c_cmds,
        tool_recipe.flute_c_angles_deg,
        max_pitch_mismatch_deg=float(config.max_pitch_mismatch_deg),
    )
    sym_period = compute_flute_pattern_symmetry_period_deg(tool_recipe.flute_c_angles_deg)

    return MrAe20ProbingResult(
        nominal_stickout_mm=round(nominal_stickout, 6),
        measured_stickout_mm=round(measured_stickout_mm, 6),
        stickout_offset_measured_mm=round(measured_stickout_mm - nominal_stickout, 6),
        latched_x0_axis_mm=round(latched_x0_axis, 6),
        raw_measured_stickout_mm=round(measured_stickout_mm, 6),
        raw_latched_x0_axis_mm=round(latched_x0_axis, 6),
        latched_x0_squared_axis_mm=round(latched_x0_axis, 6),
        faceoff_stock_removed_mm=0.0,
        latched_c_raw_deg=latched_c_raw,
        c0_datum_deg=c0_rec,
        flute_c_angles_deg=flute_rel_rec,
        recovered_commanded_c_deg=flute_cmd_rec,
        symmetry_period_deg=sym_period,
        axial_probe_depth_mm=round(effective_contact_depth_mm, 6),
        pad_elevation_mm=round(pad_elevation_mm, 6),
        helix_twist_comp_deg=round(dc_helix, 6),
        pad_elevation_comp_deg=round(dc_pad_nom, 6),
        max_overtravel_mm=round(max_overtravel, 6),
        max_peripheral_sweep_mm=round(max_periph_sweep, 6),
        z_lifted_before_x_retract=True,
        safe_z_floor_mm=round(safe_z_floor_mm, 6),
        critical_collision_count=critical_crashes,
        gullet_seek_retries=gullet_seek_retries,
        all_flutes_integrity_verified=full_integrity,
        detected_flute_count=detected_flute_count,
        flute_radii_mm=flute_radii_mm,
        flute_pitch_residuals_deg=pitch_residuals,
        radial_runout_est_mm=radial_runout_est_mm,
        max_radial_chip_mm=max_radial_chip_mm,
        max_flute_pitch_residual_deg=round(max(pitch_residuals) if pitch_residuals else 0.0, 6),
        steps=steps,
    )


def run_mr_ae20_two_station_probing(
    manifest: MachineManifest,
    tool_recipe: GrinderToolRecipe,
    *,
    mounting: Optional[MrAe20MountingUncertainty] = None,
    config: Optional[MrAe20ProbingConfig] = None,
    machine_dir: Optional[Union[str, Path]] = None,
    workpiece_solid: Optional[LinkSolid] = None,
) -> MrAe20ProbingResult:
    """Construct physical pre-fluted workpiece (with unknown mounting offset/C0) and run blind 2-station probing."""
    cfg = config if config is not None else MrAe20ProbingConfig()
    mnt = mounting if mounting is not None else MrAe20MountingUncertainty()
    eff_manifest = apply_setter_offset_to_manifest(manifest, cfg.setter_offset_xyz_mm)

    base_dir = (
        Path(machine_dir)
        if machine_dir is not None
        else (Path(__file__).resolve().parents[4] / "machines" / eff_manifest.machine_id)
    )
    solids: Dict[str, LinkSolid] = {
        lk.id: get_cached_link_solid(lk, base_dir=base_dir) for lk in eff_manifest.links
    }

    if workpiece_solid is not None:
        wp_solid = workpiece_solid
    else:
        actual_stickout = float(tool_recipe.effective_stickout_mm) + float(mnt.stickout_offset_mm)
        wp_solid = build_prefluted_endmill_solid(
            tool_recipe,
            actual_stickout_mm=actual_stickout,
            actual_c0_deg=float(mnt.actual_c0_deg),
        )

    return _execute_blind_two_station_probe(eff_manifest, solids, wp_solid, tool_recipe, cfg)
