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
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import LinkSolid, _make_link_solid, build_link_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.virtual_sensors import ProbeTriggerEvent, VirtualSensorEngine
from machine_sim.drivers.trajectory_player import WORKPIECE_ID, home_axes_for_manifest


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
    target_pad_angle_deg: float = Field(default=35.0, ge=15.0, le=60.0)
    axial_probe_depth_mm: Optional[float] = Field(default=None, gt=0.4, le=20.0)
    setter_offset_xyz_mm: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    probe_linear_step_mm: float = Field(default=0.80, gt=0.05, le=1.2)
    max_peripheral_step_mm: float = Field(default=0.85, gt=0.05, le=1.2)
    safe_z_clearance_mm: float = Field(default=4.0, ge=1.5, le=20.0)
    pocket_x_approach_clearance_mm: float = Field(default=8.0, ge=2.0, le=40.0)
    max_pitch_mismatch_deg: float = Field(default=1.5, gt=0.05, le=15.0)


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
    gullet_span_deg = min(56.0, max(32.0, 0.46 * float(min_recipe_pitch_deg)))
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


def build_prefluted_endmill_solid(
    tool_recipe: GrinderToolRecipe,
    *,
    actual_stickout_mm: Optional[float] = None,
    actual_c0_deg: Optional[float] = None,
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

    # Base cylindrical blank from z_min = -(l_eff - stickout) to z_max = +stickout
    z_min_blank = -(l_eff - stickout)
    cyl = m3d.Manifold.cylinder(l_eff, r_tool, r_tool, int(sections)).translate(
        [0.0, 0.0, z_min_blank]
    )

    rel_angles = list(tool_recipe.flute_c_angles_deg)
    n_flutes = len(rel_angles)
    sorted_rel = sorted(float(a) % 360.0 for a in rel_angles)
    if n_flutes <= 1:
        min_pitch = 360.0
    else:
        pitches = [
            (sorted_rel[(i + 1) % n_flutes] - sorted_rel[i]) % 360.0
            for i in range(n_flutes)
        ]
        min_pitch = min(p for p in pitches if p > 1e-3)

    gullet_span_deg = min(56.0, max(32.0, 0.46 * min_pitch))
    r_core = max(0.35 * r_tool, min(0.70 * r_tool, float(core_ratio) * r_tool))
    r_outer_cut = 1.18 * r_tool

    eps_top = 0.25
    ext_height = flute_len + eps_top
    z_bottom = stickout - flute_len
    dc_flute_len = compute_helix_twist_compensation_deg(flute_len, helix_deg, d_eff)
    dc_ext_total = compute_helix_twist_compensation_deg(ext_height, helix_deg, d_eff)

    # Build 2D gullet sector polygons at z_bottom with radial subdivision right across r_tool
    # so twisted helicoid quads have zero bilinear diagonal bowing at the outer cutting edge r = r_tool.
    gullet_polys: List[List[Tuple[float, float]]] = []
    arc_steps = 16
    radial_stops = [
        r_core,
        0.82 * r_tool,
        0.985 * r_tool,
        1.000 * r_tool,
        1.015 * r_tool,
        r_outer_cut,
    ]
    for rel_a in rel_angles:
        c_cmd_k = c0_val + float(rel_a)
        phi_tip_k = (90.0 - c_cmd_k) % 360.0
        phi_bot_start = math.radians(phi_tip_k - dc_flute_len)
        span_rad = math.radians(gullet_span_deg)
        phi_bot_end = phi_bot_start + span_rad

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
    return _make_link_solid(fluted_mf, color_hex="#b4c0d0")


def _match_recovered_flutes_to_recipe(
    raw_c_cmds_deg: Sequence[float],
    nominal_flute_angles_deg: Sequence[float],
    *,
    max_pitch_mismatch_deg: Optional[float] = None,
) -> Tuple[float, List[float], List[float]]:
    """Match blind-measured flute `C` angles against recipe pitch pattern without knowing `actual_c0_deg`."""
    nom = [float(a) % 360.0 for a in nominal_flute_angles_deg]
    n_flutes = len(nom)
    if len(raw_c_cmds_deg) == 1:
        c0_est = (float(raw_c_cmds_deg[0]) - nom[0]) % 360.0
        rec_cmds = [round((c0_est + a) % 360.0, 6) for a in nom]
        return round(c0_est, 6), [round(a, 6) for a in nom], rec_cmds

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

    if max_pitch_mismatch_deg is not None and best_ordered_cmds:
        max_flute_residual = max(
            _circular_diff_deg(best_ordered_cmds[i], (best_c0 + nom[i]) % 360.0)
            for i in range(n_flutes)
        )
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
    return round(best_c0, 6), rec_rel, [round(v, 6) for v in best_ordered_cmds]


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
    sensor_engine = VirtualSensorEngine(manifest, solver, solids)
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
        rep = col_engine.check(solver.solve(q_end, enforce_limits=False), pio)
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
    curr_q["C"] = 0.0

    # ------------------------------------------------------------------
    # STATION 1: Axial Stickout Touch-Off (`LTC0_AXIAL_SETTER` / `IN20`)
    # ------------------------------------------------------------------
    x_expected_touch = x_s1_face - x_collet_at_zero - nominal_stickout
    x_s1_approach = x_expected_touch - 4.0  # safely separated even at +3.5 mm stickout error
    x_s1_max_search = x_expected_touch + 4.5

    q_s1_align = {
        "X": x_s1_approach,
        "Y": y_s1_axis_align,
        "Z": z_s1_axis_align,
        "C": 0.0,
    }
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
        raise RuntimeError("Station 1 (LTC0_AXIAL_SETTER) failed to latch workpiece tip within search window")

    latched_x0_axis = float(latched_s1_ev.latched_axes["X"])
    measured_stickout_mm = x_s1_face - (x_collet_at_zero + latched_x0_axis)

    # Retract -X from Station 1
    q_s1_retract = {**curr_q, "X": x_s1_approach - 4.0}
    curr_q, _ = _record_and_check_step("s1_retract_x", "station1_axial", "rapid", curr_q, q_s1_retract)

    # ------------------------------------------------------------------
    # STATION 2: 5-Step Helical Flute `C0` Latch (`LTC1_ROTARY_SETTER` / `IN21`)
    # ------------------------------------------------------------------
    axial_depth_mm = (
        float(config.axial_probe_depth_mm)
        if config.axial_probe_depth_mm is not None
        else min(5.5, max(1.8, 0.25 * float(tool_recipe.flute_length_mm)))
    )
    pad_angle_deg = float(config.target_pad_angle_deg)
    pad_elevation_mm = r_tool * math.sin(math.radians(pad_angle_deg))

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

    pad_y_left_ratio = compute_rotary_pad_left_offset_ratio(pad_angle_deg, min_recipe_pitch)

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
    z_s2_safe_high = (z_wp_center + r_tool + float(config.safe_z_clearance_mm)) - z_s2_bottom_at_z0
    z_s2_immerse = (z_wp_center + pad_elevation_mm) - z_s2_bottom_at_z0
    safe_z_floor_mm = (z_wp_center + r_tool + 1.0) - z_s2_bottom_at_z0

    # Transit outside pocket at safe high Z first
    q_s2_pre = {"X": x_s2_outside, "Y": y_s2_align, "Z": z_s2_safe_high, "C": float(curr_q["C"])}
    curr_q, _ = _record_and_check_step("s2_pre_align_high_z", "transit", "rapid", curr_q, q_s2_pre)

    # STEP (1): Enter +X into rectangular pocket at safe high Z
    q_s2_enter = {**curr_q, "X": x_s2_pocket, "Z": z_s2_safe_high}
    curr_q, _ = _record_and_check_step("s2_step1_enter_x_high_z", "station2_rotary", "feed", curr_q, q_s2_enter)

    n_flutes_target = int(tool_recipe.num_flutes) if config.probe_all_flutes else 1
    gullet_seek_step_deg = min(6.5, max(4.5, 0.08 * min_recipe_pitch))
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
        for _seek_try in range(60):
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
        c_search_limit = float(curr_q["C"]) + max_recipe_pitch + 35.0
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
        latched_c_raw.append(round(latched_c_val, 6))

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

        # Advance into next flute's gullet at safe high Z if probing multiple flutes
        if flute_probe_idx + 1 < n_flutes_target:
            min_next_step = max(8.0, min(max(32.0, min_recipe_pitch - 20.0), 0.72 * min_recipe_pitch))
            q_next_gullet = {**curr_q, "C": latched_c_val + min_next_step}
            curr_q, _ = _record_and_check_step(
                f"s2_index_next_gullet_f{flute_probe_idx + 2}",
                "station2_rotary",
                "rapid",
                curr_q,
                q_next_gullet,
            )
            s2_trace_for_guard.append({"step": "index_next_gullet", "axes": dict(curr_q)})

    # STEP (5): Safe -X retract out of rectangular pocket AFTER +Z is verified clear
    q_s2_retract = {**curr_q, "X": x_s2_outside, "Z": z_s2_safe_high}
    curr_q, _ = _record_and_check_step(
        "s2_step5_retract_x", "station2_rotary", "rapid", curr_q, q_s2_retract
    )
    s2_trace_for_guard.append({"step": "retract_x", "axes": dict(curr_q)})

    validate_five_step_rotary_probe_sequence(s2_trace_for_guard, safe_z_floor_mm=safe_z_floor_mm)

    # Exact analytical compensation for axial probe depth twist + horizontal ceiling pad elevation
    # Note: the 1.2 mm wide pad blade contacts the helical flute at its trailing/leading X edge
    # depending on helix hand; compensate exact blade half-width contact edge!
    blade_half_x = float(s2_world_he[0])
    # For β >= 0, phi_probe(ΔX) = phi_tip - k*ΔX => C_latch(ΔX) = c_cmd + k*ΔX + ΔC_pad.
    # Across the sensor X thickness [ΔX - half_x, ΔX + half_x], earliest +C contact occurs at SMALLEST C_latch,
    # i.e. smallest ΔX = axial_depth_mm - blade_half_x (for β >= 0) or + blade_half_x (for β < 0)!
    effective_contact_depth_mm = (
        axial_depth_mm - blade_half_x if helix_deg >= 0.0 else axial_depth_mm + blade_half_x
    )
    dc_helix = compute_helix_twist_compensation_deg(effective_contact_depth_mm, helix_deg, d_eff)
    dc_pad = compute_pad_elevation_compensation_deg(pad_elevation_mm, r_tool)

    raw_c_cmds = [(c_lat - dc_helix - dc_pad) % 360.0 for c_lat in latched_c_raw]
    c0_rec, flute_rel_rec, flute_cmd_rec = _match_recovered_flutes_to_recipe(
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
        latched_c_raw_deg=latched_c_raw,
        c0_datum_deg=c0_rec,
        flute_c_angles_deg=flute_rel_rec,
        recovered_commanded_c_deg=flute_cmd_rec,
        symmetry_period_deg=sym_period,
        axial_probe_depth_mm=round(effective_contact_depth_mm, 6),
        pad_elevation_mm=round(pad_elevation_mm, 6),
        helix_twist_comp_deg=round(dc_helix, 6),
        pad_elevation_comp_deg=round(dc_pad, 6),
        max_overtravel_mm=round(max_overtravel, 6),
        max_peripheral_sweep_mm=round(max_periph_sweep, 6),
        z_lifted_before_x_retract=True,
        safe_z_floor_mm=round(safe_z_floor_mm, 6),
        critical_collision_count=critical_crashes,
        gullet_seek_retries=gullet_seek_retries,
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
        lk.id: build_link_solid(lk, base_dir=base_dir) for lk in eff_manifest.links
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
