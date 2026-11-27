"""Closed-Loop Grinder CAM (.nc) -> 3D Simulation & Multi-Flute 2D Metrology Certification Gate (M10).

Executes the complete automated pre-release certification pipeline before authorizing
any G-code program for an `SMC604/606` controller (`allow_live_hardware=False` always):
1. Datum Calibration (`LTC0_TOOL_SETTER` -> `IN20` `< 0.1 um` bisection latch + 3D FK Touch-Off `G54`)
2. Full Non-Stopping Trajectory Safety Audit (soft/hard limits, 4-tier collisions, watchlist clearance,
   probe overtravel, and C-axis index retract safety)
3. Workpiece-Local-Frame (`ADR-006`) Swept 3D `manifold3d` Boolean Grinding
4. Multi-Flute (`2 / 3 / 4+` equal or unequal `C` pitch) 2D Planar Cross-Section Metrology
   (Primary clearance, Secondary clearance, Primary land width, Heel-drag / Apex-drop / Overhang checks)
5. Artifact Generation (`.cert.json`, `.cert.md`, and watertight post-grind `_ground.stl`).
"""

from __future__ import annotations

import hashlib
import math
import time
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from machine_sim.certification.workspace_catalog import (
    DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
    GrinderToolRecipe,
    GrinderWheelRecipe,
    load_workspace_wheel_recipes,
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
from machine_sim.core.virtual_sensors import ProbeTriggerEvent, VirtualSensorEngine
from machine_sim.drivers.headless_batch import HeadlessBatchRunner
from machine_sim.drivers.trajectory_player import (
    WORKPIECE_ID,
    FrameRecord,
    home_axes_for_manifest,
)
from machine_sim.gcode.iso_compiler import compile_gcode_to_frames, decode_gcode_bytes
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin
from machine_sim.tooling.tool_library import build_tool_link_solid, tool_to_geometry_spec

DatumMode = Literal["auto_probe_and_touch_off", "touch_off_only", "raw_wcs"]


def _circular_diff_deg(a: float, b: float) -> float:
    return abs((float(a) - float(b) + 180.0) % 360.0 - 180.0)


def _serialize_probe_event(ev: ProbeTriggerEvent) -> Dict[str, Any]:
    return {
        "sensor_id": ev.sensor_id,
        "plc_input": ev.plc_input,
        "fraction_t": round(float(ev.fraction_t), 8),
        "latched_axes": {k: round(float(v), 6) for k, v in ev.latched_axes.items()},
        "overtravel_mm": round(float(ev.overtravel_mm), 6),
        "overtravel_exceeded": bool(ev.overtravel_exceeded),
        "fault_code": ev.fault_code,
        "bisection_iterations": int(ev.bisection_iterations),
    }


class CertificationTargets(BaseModel):
    """Engineering design targets and pass/fail tolerances for end-mill CAM certification."""

    model_config = ConfigDict(extra="ignore")

    check_endface_metrology: bool = True
    endface_flute_c_deg: Optional[List[float]] = None
    target_primary_clearance_deg: float = Field(default=8.0, gt=0.0, lt=60.0)
    primary_tol_deg: float = Field(default=0.5, gt=0.0)
    target_secondary_clearance_deg: Optional[float] = Field(default=20.0, gt=0.0, lt=75.0)
    secondary_tol_deg: float = Field(default=0.8, gt=0.0)
    target_land_width_mm: float = Field(default=1.0, gt=0.0)
    land_tol_mm: float = Field(default=0.15, gt=0.0)
    min_land_width_mm: float = Field(default=0.30, gt=0.0)
    max_apex_drop_mm: float = Field(default=0.25, gt=0.0)
    slice_radius_mm: Optional[float] = Field(default=None, gt=0.0)

    # M13.2 Transverse Radial 2D Cross-Section Metrology Targets (`Z_work = z_slice`)
    check_radial_metrology: bool = False
    radial_z_slices_mm: List[float] = Field(default_factory=list)
    radial_flute_c_at_z_start_deg: List[float] = Field(default_factory=list)
    radial_z_start_mm: float = Field(default=7.0, ge=0.0)
    radial_helix_angle_deg: Optional[float] = Field(default=None, gt=-85.0, lt=85.0)
    radial_workhead_top_azimuth_deg: float = Field(default=180.0)
    target_outer_diameter_mm: Optional[float] = Field(default=None, gt=0.0)
    od_tol_mm: float = Field(default=0.08, gt=0.0)
    target_core_diameter_mm: Optional[float] = Field(default=None, gt=0.0)
    core_diameter_tol_mm: float = Field(default=0.35, gt=0.0)
    target_od_primary_clearance_deg: Optional[float] = Field(default=None, gt=0.0, lt=60.0)
    od_primary_tol_deg: float = Field(default=0.8, gt=0.0)
    target_od_secondary_clearance_deg: Optional[float] = Field(default=None, gt=0.0, lt=75.0)
    od_secondary_tol_deg: float = Field(default=1.2, gt=0.0)
    target_od_land_width_mm: Optional[float] = Field(default=None, gt=0.0)
    od_land_tol_mm: float = Field(default=0.18, gt=0.0)
    min_od_land_width_mm: float = Field(default=0.18, gt=0.0)

    # M14.2 Meridional & Normal-Plane Ball-Nose / Corner-Radius Metrology Targets
    check_ball_nose_metrology: bool = False
    nose_kind: Literal["ball_nose", "corner_radius"] = "ball_nose"
    target_nose_radius_mm: Optional[float] = Field(default=None, gt=0.0)
    nose_radius_tol_mm: float = Field(default=0.08, gt=0.0)
    max_nose_profile_dev_mm: float = Field(default=0.08, gt=0.0)
    ball_meridian_angle_deg: float = Field(default=45.0, ge=16.0, le=86.0)
    ball_flute_c_at_blend_deg: List[float] = Field(default_factory=list)
    ball_blend_z_mm: Optional[float] = Field(default=None, ge=0.0)
    ball_helix_angle_deg: Optional[float] = Field(default=None, gt=-85.0, lt=85.0)
    ball_workhead_top_azimuth_deg: float = Field(default=180.0)
    target_ball_primary_clearance_deg: Optional[float] = Field(default=None, gt=0.0, lt=60.0)
    ball_primary_tol_deg: float = Field(default=0.90, gt=0.0)
    target_ball_secondary_clearance_deg: Optional[float] = Field(default=None, gt=0.0, lt=75.0)
    ball_secondary_tol_deg: float = Field(default=1.30, gt=0.0)
    target_ball_land_width_mm: Optional[float] = Field(default=None, gt=0.0)
    ball_land_tol_mm: float = Field(default=0.18, gt=0.0)
    min_ball_land_width_mm: float = Field(default=0.18, gt=0.0)
    max_center_gouge_mm: float = Field(default=0.22, gt=0.0)
    max_blend_step_mm: float = Field(default=0.075, gt=0.0)

    @classmethod
    def from_tool_recipe(
        cls,
        recipe: GrinderToolRecipe,
        **overrides: Any,
    ) -> "CertificationTargets":
        base: Dict[str, Any] = {
            "target_primary_clearance_deg": float(recipe.primary_clearance_deg),
            "target_secondary_clearance_deg": (
                float(recipe.secondary_clearance_deg)
                if recipe.secondary_clearance_deg is not None
                else None
            ),
            "target_land_width_mm": float(recipe.primary_land_width_mm),
            "min_land_width_mm": round(min(0.30, 0.5 * float(recipe.primary_land_width_mm)), 4),
            "slice_radius_mm": round(0.375 * float(recipe.effective_diameter_mm), 5),
        }
        base.update(overrides)
        return cls(**base)


class DatumCertificationSummary(BaseModel):
    """Summary of virtual setter probing (`LTC0_TOOL_SETTER`) and WCS `G54` calibration."""

    datum_mode: DatumMode
    applied_g54: Dict[str, float]
    probe_latched: bool
    probe_overtravel_ok: bool
    probe_events: List[Dict[str, Any]] = Field(default_factory=list)


class TrajectorySafetySummary(BaseModel):
    """Complete non-stopping trajectory safety & collision audit summary."""

    total_lines: int
    total_steps: int
    total_frames: int
    soft_limit_warning_count: int
    soft_limit_warnings: List[Dict[str, Any]] = Field(default_factory=list)
    hard_limit_violation_count: int
    critical_crash_count: int
    guard_trip_count: int
    advisory_count: int
    min_clearance_mm: Optional[float] = None
    index_retract_safe: bool
    violations: List[Dict[str, Any]] = Field(default_factory=list)


class SubtractiveSummary(BaseModel):
    """3D manifold Boolean stock removal & STL watertightness metrics."""

    initial_volume_mm3: float
    removed_volume_mm3: float
    remaining_volume_mm3: float
    is_watertight_stl: bool


class FluteCertificationResult(BaseModel):
    """2D planar slice metrology & tolerance verification for an individual flute."""

    flute_index: int
    commanded_c_deg: float
    slice_azimuth_deg: float
    measured_primary_deg: Optional[float] = None
    primary_error_deg: Optional[float] = None
    primary_pass: bool
    measured_secondary_deg: Optional[float] = None
    secondary_error_deg: Optional[float] = None
    secondary_pass: bool
    measured_land_width_mm: float
    land_error_mm: Optional[float] = None
    land_pass: bool
    undercut_detected: bool
    undercut_reasons: List[str] = Field(default_factory=list)
    facets: List[Dict[str, Any]] = Field(default_factory=list)
    profile_2d: List[List[float]] = Field(default_factory=list)
    slice_plane: Dict[str, Any] = Field(default_factory=dict)
    flute_pass: bool


class RadialFluteSliceResult(BaseModel):
    """Transverse radial 2D cross-section (`Z_work = z_slice`) metrology for a single flute (M13.2)."""

    flute_index: int
    z_slice_mm: float
    commanded_c_at_slice_deg: float
    slice_azimuth_deg: float
    measured_outer_diameter_mm: float
    od_error_mm: Optional[float] = None
    od_pass: bool
    measured_core_diameter_mm: float
    core_error_mm: Optional[float] = None
    core_pass: bool
    measured_od_primary_deg: Optional[float] = None
    od_primary_error_deg: Optional[float] = None
    od_primary_pass: bool
    measured_od_secondary_deg: Optional[float] = None
    od_secondary_error_deg: Optional[float] = None
    od_secondary_pass: bool
    measured_od_land_width_mm: float
    od_land_error_mm: Optional[float] = None
    od_land_pass: bool
    undercut_detected: bool
    overcut_detected: bool = False
    undercut_reasons: List[str] = Field(default_factory=list)
    overcut_reasons: List[str] = Field(default_factory=list)
    facets: List[Dict[str, Any]] = Field(default_factory=list)
    profile_2d: List[List[float]] = Field(default_factory=list)
    slice_plane: Dict[str, Any] = Field(default_factory=dict)
    flute_pass: bool


class RadialSliceCertificationSummary(BaseModel):
    """Multi-flute transverse radial 2D slice certification summary at axial height `z_slice_mm`."""

    z_slice_mm: float
    measured_outer_diameter_mm: float
    measured_core_diameter_mm: float
    od_pass: bool
    core_pass: bool
    flute_results: List[RadialFluteSliceResult] = Field(default_factory=list)
    slice_pass: bool


class BallNoseFluteCertificationResult(BaseModel):
    """Meridional & normal-plane ball/corner-radius metrology certification for a single flute (M14.2)."""

    flute_index: int
    commanded_c_at_blend_deg: float
    slice_azimuth_deg: float
    meridian_angle_deg: float
    nose_kind: Literal["ball_nose", "corner_radius"]
    nominal_nose_radius_mm: float
    measured_nose_radius_mm: float
    nose_radius_error_mm: float
    nose_radius_pass: bool
    nose_profile_max_dev_mm: float
    nose_profile_pass: bool
    measured_ball_primary_deg: Optional[float] = None
    ball_primary_error_deg: Optional[float] = None
    ball_primary_pass: bool
    measured_ball_secondary_deg: Optional[float] = None
    ball_secondary_error_deg: Optional[float] = None
    ball_secondary_pass: bool
    measured_ball_land_width_mm: float
    ball_land_error_mm: Optional[float] = None
    ball_land_pass: bool
    center_gouge_detected: bool
    center_gouge_reasons: List[str] = Field(default_factory=list)
    blend_gouge_detected: bool
    blend_gouge_reasons: List[str] = Field(default_factory=list)
    undercut_detected: bool
    undercut_reasons: List[str] = Field(default_factory=list)
    cutting_edge_3d: List[List[float]] = Field(default_factory=list)
    meridional_profile_2d: List[List[float]] = Field(default_factory=list)
    facets: List[Dict[str, Any]] = Field(default_factory=list)
    profile_2d: List[List[float]] = Field(default_factory=list)
    slice_plane: Dict[str, Any] = Field(default_factory=dict)
    flute_pass: bool


class GrinderCertificationReport(BaseModel):
    """Authoritative closed-loop CAM certification report (`PASS` / `FAIL`)."""

    verdict: Literal["PASS", "FAIL"]
    smc604_606_release_authorized: bool
    allow_live_hardware: Literal[False] = False
    machine_id: str
    program_name: str
    nc_sha256: str
    stl_sha256: str
    tool_recipe: GrinderToolRecipe
    wheel_recipe_id: Optional[str] = None
    active_wheel_tool_id: Optional[str] = None
    targets: CertificationTargets
    datum_summary: DatumCertificationSummary
    trajectory_safety: TrajectorySafetySummary
    subtractive_summary: SubtractiveSummary
    flute_results: List[FluteCertificationResult]
    radial_slice_results: List[RadialSliceCertificationSummary] = Field(default_factory=list)
    ball_nose_results: List[BallNoseFluteCertificationResult] = Field(default_factory=list)
    gate_checks: Dict[str, bool]
    failure_reasons: List[str]
    elapsed_wall_s: float


def _solve_setter_probe_axes(
    manifest: MachineManifest,
    solver: KinematicTreeSolver,
    setter_solid: LinkSolid,
    workpiece_solid: LinkSolid,
) -> Optional[Tuple[Dict[str, float], Dict[str, float]]]:
    """Compute collision-free `(q_approach, q_search)` for `LTC0_TOOL_SETTER` (`< 1.5 mm` overtravel)."""
    if not manifest.virtual_sensors or "workpiece" not in manifest.mounts:
        return None
    lin_axes = [ax for ax in ("X", "Y", "Z") if ax in manifest.axis_mapping]
    if len(lin_axes) < 3:
        return None

    sensor_spec = manifest.virtual_sensors[0]
    sensor_link = sensor_spec.sensor_link
    home = home_axes_for_manifest(manifest)
    q0: Dict[str, float] = {}
    for ax in manifest.axis_mapping:
        q0[ax] = 0.0 if ax in ("X", "Y", "Z", "B", "C", "A") else float(home.get(ax, 0.0))

    st0 = solver.solve(q0, enforce_limits=False)
    if sensor_link not in st0.link_poses or "workpiece" not in st0.mount_poses:
        return None

    z_tip = float(workpiece_solid.local_bounds[1][2])
    tip_local = np.array([0.0, 0.0, z_tip], dtype=np.float64)
    setter_center_local = np.asarray(setter_solid.local_center, dtype=np.float64)

    def _gap(q_map: Mapping[str, float]) -> np.ndarray:
        st = solver.solve(q_map, enforce_limits=False)
        p_wp = st.mount_poses["workpiece"][:3, :3] @ tip_local + st.mount_poses["workpiece"][:3, 3]
        p_st = st.link_poses[sensor_link][:3, :3] @ setter_center_local + st.link_poses[sensor_link][:3, 3]
        return p_wp - p_st

    g0 = _gap(q0)
    jac = np.zeros((3, 3), dtype=np.float64)
    for col_i, ax in enumerate(("X", "Y", "Z")):
        qp = dict(q0)
        qp[ax] = 1.0
        jac[:, col_i] = _gap(qp) - g0

    # Align workpiece tip centerline with setter centerline in world Y/Z first
    q_center_sol, *_ = np.linalg.lstsq(jac, -g0, rcond=None)
    q_aligned = dict(q0)
    q_aligned["X"] = 0.0
    q_aligned["Y"] = float(q_center_sol[1])
    q_aligned["Z"] = float(q_center_sol[2])

    st_al = solver.solve(q_aligned, enforce_limits=False)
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
        return None

    q_x_touch = (st_front0 - wp_front0) / dx_dqx
    overtravel_budget = min(0.70, 0.5 * float(sensor_spec.overtravel_limit_mm))
    sign_x = 1.0 if dx_dqx > 0.0 else -1.0

    q_approach = dict(q_aligned)
    q_approach["X"] = round(q_x_touch - sign_x * 5.0, 5)

    q_search = dict(q_aligned)
    q_search["X"] = round(q_x_touch + sign_x * overtravel_budget, 5)
    return q_approach, q_search


def _infer_workhead_reference_azimuth_deg(
    frames: Sequence[FrameRecord],
    solver: KinematicTreeSolver,
    manifest: MachineManifest,
    commanded_c1_deg: float,
) -> float:
    """Infer the Workhead (`C=0`) slice azimuth `phi_wh` from actual cutting kinematics."""
    c_joint_sign = 1.0
    if "C" in manifest.axis_mapping:
        try:
            c_joint_sign = float(manifest.get_joint(manifest.axis_mapping["C"]).sign)
        except KeyError:
            c_joint_sign = 1.0

    cutting_frames = [f for f in frames if f.spindle_on and (not f.is_rapid)]
    if not cutting_frames:
        return 180.0 if "B" in manifest.axis_mapping else 90.0

    # Prefer stationary-C end-face cutting frames over simultaneous XYZ+C helical frames
    stationary_c_frames: List[FrameRecord] = []
    for i_cf, cf in enumerate(cutting_frames):
        if i_cf > 0 and cutting_frames[i_cf - 1].segment_index == cf.segment_index:
            dc_step = abs(
                float(cf.axes.get("C", 0.0)) - float(cutting_frames[i_cf - 1].axes.get("C", 0.0))
            )
            if dc_step <= 1e-4:
                stationary_c_frames.append(cf)
    candidate_pool = stationary_c_frames if stationary_c_frames else cutting_frames

    best_f = min(
        candidate_pool,
        key=lambda f: _circular_diff_deg(float(f.axes.get("C", 0.0)), commanded_c1_deg),
    )
    kin_st = (
        best_f.kin_state
        if best_f.kin_state is not None
        else solver.solve(best_f.axes, enforce_limits=False)
    )
    z_col = kin_st.work_to_tool[:3, 2]
    n_f = z_col if float(z_col[2]) >= 0.0 else -z_col
    horiz = math.hypot(float(n_f[0]), float(n_f[1]))
    if horiz <= 1e-4:
        return 180.0 if "B" in manifest.axis_mapping else 90.0

    ux = float(n_f[0]) / horiz
    uy = float(n_f[1]) / horiz
    phi_frame = math.degrees(math.atan2(-ux, uy)) % 360.0
    c_actual = float(best_f.axes.get("C", commanded_c1_deg))
    return (phi_frame + c_joint_sign * c_actual) % 360.0


def generate_reference_endface_gcode(
    manifest: MachineManifest,
    tool_recipe: GrinderToolRecipe,
    *,
    machine_dir: Optional[Union[str, Path]] = None,
    wheel_solid: Optional[LinkSolid] = None,
    include_probe: bool = True,
) -> str:
    """Generate a closed-loop collision-free ISO G-code program for `2/3/4+` equal or unequal flutes.

    Uses exact `KinematicTreeSolver` FK so both 5-axis (`XY+B+C/Z` two-facet primary + secondary)
    and 4-axis (`XY+C/Z` fixed-head primary facet) grinders hit target relief angles and land widths
    without touching adjacent flutes or violating travel/retract safety rules.
    """
    solver = KinematicTreeSolver(manifest)
    home = home_axes_for_manifest(manifest)
    base_dir = Path(machine_dir) if machine_dir is not None else None

    w_solid = wheel_solid
    if w_solid is None:
        w_solid = build_link_solid(manifest.get_link("grinding_wheel"), base_dir=base_dir)
    wp_solid = build_workpiece_blank_solid(
        diameter_mm=tool_recipe.effective_diameter_mm,
        length_mm=tool_recipe.effective_length_mm,
        stickout_mm=tool_recipe.effective_stickout_mm,
    )

    stickout = float(tool_recipe.effective_stickout_mm)
    r_slice = 0.375 * float(tool_recipe.effective_diameter_mm)
    p_deg = float(tool_recipe.primary_clearance_deg)
    s_deg = (
        float(tool_recipe.secondary_clearance_deg)
        if tool_recipe.secondary_clearance_deg is not None
        else None
    )
    land_w = float(tool_recipe.primary_land_width_mm)
    c_angles = tool_recipe.commanded_flute_c_angles_deg

    # Identify the flat front wheel cutting plane facing `-work_z_world`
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
    r_rim_safe = max(r_front_inner + 0.5, r_front_outer - 0.5)

    lines: List[str] = [
        f"(MachineSim Studio M10 Certified Reference End-Face CAM - {manifest.machine_id})",
        f"(Tool Recipe: {tool_recipe.recipe_id} | D={tool_recipe.effective_diameter_mm:.3f}mm | Z={tool_recipe.num_flutes} | Pitch={tool_recipe.pitch_mode})",
        "G21 G90 G94 G54",
    ]

    has_b = "B" in manifest.axis_mapping
    x_home = float(home.get("X", -100.0))
    y_home = float(home.get("Y", 0.0))
    z_home = float(home.get("Z", 60.0))

    if has_b:
        lines.append(f"G0 X{x_home:.4f} Y{y_home:.4f} Z{z_home:.4f} B0.0000 C0.0000")
    else:
        lines.append(f"G0 X{x_home:.4f} Y{y_home:.4f} Z{z_home:.4f} C0.0000")

    # 1. Optional closed-loop LTC0_TOOL_SETTER touch-off sequence (`G38.2`)
    if include_probe and any(l.id == "tool_setter" for l in manifest.links):
        setter_solid = build_link_solid(manifest.get_link("tool_setter"), base_dir=base_dir)
        probe_pair = _solve_setter_probe_axes(manifest, solver, setter_solid, wp_solid)
        if probe_pair is not None:
            q_app, q_srch = probe_pair
            lines.append("(--- Step 1: Virtual Setter Probe LTC0 -> IN20 ---)")
            lines.append(f"G0 X{q_app['X']:.4f} Y{q_app['Y']:.4f}")
            lines.append(f"G0 Z{q_app['Z']:.4f}")
            lines.append(f"G38.2 X{q_srch['X']:.4f} F60.0")
            lines.append(f"G0 X{q_app['X']:.4f}")
            lines.append(f"G0 Z{z_home:.4f}")
            lines.append(f"G0 Y{y_home:.4f}")

    lines.append("(--- Step 2: Multi-Flute End-Face Relief Grinding ---)")
    lines.append("M3 S3500")

    if has_b:
        # 5-axis XY+B+C/Z: cut primary & optional secondary facet per flute at top bevel-relieved rim
        wheel_contact_local = np.array([-r_rim_safe, 0.0, z_front], dtype=np.float64)
        z_apex_clean = stickout - 0.002
        facet_passes: List[Tuple[str, float, np.ndarray]] = [
            ("Primary", p_deg, np.array([-r_slice, 0.0, z_apex_clean], dtype=np.float64)),
        ]
        if s_deg is not None and s_deg > p_deg + 0.2:
            facet_passes.append(
                (
                    "Secondary",
                    s_deg,
                    np.array(
                        [-r_slice, -land_w, z_apex_clean - land_w * math.tan(math.radians(p_deg))],
                        dtype=np.float64,
                    ),
                )
            )

        for fl_idx, c_cmd in enumerate(c_angles, start=1):
            lines.append(f"(Flute {fl_idx}/{len(c_angles)}: C={c_cmd:.4f} deg)")
            for pass_label, b_val, p_wh_target in facet_passes:
                st_b = solver.solve(
                    {"X": 0.0, "Y": 0.0, "Z": 0.0, "B": b_val, "C": 0.0},
                    enforce_limits=False,
                )
                p_wheel0 = (
                    st_b.link_poses["grinding_wheel"][:3, :3] @ wheel_contact_local
                    + st_b.link_poses["grinding_wheel"][:3, 3]
                )
                p_wp0 = (
                    st_b.mount_poses["workpiece"][:3, :3] @ p_wh_target
                    + st_b.mount_poses["workpiece"][:3, 3]
                )
                q_x_cut = float(p_wheel0[0] - p_wp0[0])
                q_y_cut = float(p_wheel0[1] - p_wp0[1])
                q_z_cut = float(p_wp0[2] - p_wheel0[2])
                q_x_retract = q_x_cut - 10.0
                q_x_ready = q_x_cut - 3.0

                lines.append(f"({pass_label} facet B={b_val:.3f} deg)")
                lines.append(
                    f"G0 X{q_x_retract:.4f} Y{q_y_cut - 0.5:.4f} Z{q_z_cut:.4f} B{b_val:.4f} C{c_cmd:.4f}"
                )
                lines.append(f"G0 X{q_x_ready:.4f}")
                lines.append(f"G1 X{q_x_cut:.4f} F180.0")
                lines.append(f"G1 Y{q_y_cut + 2.5:.4f} F240.0")
                lines.append(f"G0 X{q_x_retract:.4f}")
    else:
        # 4-axis XY+C/Z (e.g. MR-AE20 with fixed -8 deg tilted spindle head)
        wheel_contact_local = np.array([0.0, -r_rim_safe, z_front], dtype=np.float64)
        st0 = solver.solve({"X": 0.0, "Y": 0.0, "Z": 0.0, "C": 0.0}, enforce_limits=False)
        st_z1 = solver.solve({"X": 0.0, "Y": 0.0, "Z": 1.0, "C": 0.0}, enforce_limits=False)
        p_rim0 = (
            st0.link_poses["grinding_wheel"][:3, :3] @ wheel_contact_local
            + st0.link_poses["grinding_wheel"][:3, 3]
        )
        p_rim1 = (
            st_z1.link_poses["grinding_wheel"][:3, :3] @ wheel_contact_local
            + st_z1.link_poses["grinding_wheel"][:3, 3]
        )
        dz_dqz = float(p_rim1[2] - p_rim0[2])
        p_edge_wh = np.array([0.0, r_slice, stickout - 0.002], dtype=np.float64)
        p_edge_w0 = (
            st0.mount_poses["workpiece"][:3, :3] @ p_edge_wh
            + st0.mount_poses["workpiece"][:3, 3]
        )

        q_y_cut = float(p_rim0[1] - p_edge_w0[1])
        q_z_mid = float((p_edge_w0[2] + 1.0 - p_rim0[2]) / dz_dqz) if abs(dz_dqz) > 1e-6 else 0.0

        st_ref = solver.solve({"X": 0.0, "Y": q_y_cut, "Z": q_z_mid, "C": 0.0}, enforce_limits=False)
        tg_ref = st_ref.link_poses["grinding_wheel"]
        n_face_w = -tg_ref[:3, 2] if use_z_max else tg_ref[:3, 2]
        p_face_w = tg_ref[:3, :3] @ wheel_contact_local + tg_ref[:3, 3]
        p_edge_ref = (
            st_ref.mount_poses["workpiece"][:3, :3] @ p_edge_wh
            + st_ref.mount_poses["workpiece"][:3, 3]
        )
        q_x_cut = float(np.dot(p_face_w - p_edge_ref, n_face_w) / n_face_w[0])
        q_x_retract = q_x_cut - 10.0
        q_x_ready = q_x_cut - 3.0
        lines.append(f"G0 X{q_x_retract:.4f}")

        for fl_idx, c_cmd in enumerate(c_angles, start=1):
            lines.append(f"(Flute {fl_idx}/{len(c_angles)}: C={c_cmd:.4f} deg)")
            lines.append(
                f"G0 X{q_x_retract:.4f} Y{q_y_cut:.4f} Z{q_z_mid - 1.5:.4f} C{c_cmd:.4f}"
            )
            lines.append(f"G0 X{q_x_ready:.4f}")
            lines.append(f"G1 X{q_x_cut:.4f} F180.0")
            lines.append(f"G1 Z{q_z_mid + 1.5:.4f} F240.0")
            lines.append(f"G0 X{q_x_retract:.4f}")

    lines.append("M5")
    if has_b:
        lines.append(f"G0 X{x_home:.4f} Y{y_home:.4f} Z{z_home:.4f} B0.0000")
    else:
        lines.append(f"G0 X{x_home:.4f} Y{y_home:.4f} Z{z_home:.4f}")
    lines.append("M30")
    return "\n".join(lines) + "\n"


def render_certification_markdown(report: GrinderCertificationReport) -> str:
    """Render a human-readable engineering Markdown certification report."""
    badge = "PASS — AUTHORIZED FOR SMC604/606 RELEASE" if report.verdict == "PASS" else "FAIL — REJECTED (BLOCKED FROM SMC604/606)"
    sec_target_str = (
        f"{report.targets.target_secondary_clearance_deg:.2f} ± {report.targets.secondary_tol_deg:.2f} deg"
        if report.targets.target_secondary_clearance_deg is not None
        else "N/A (Single-facet mode)"
    )
    lines: List[str] = [
        f"# CAM Certification Report — `{report.program_name}`",
        "",
        f"- **Verdict:** **{badge}**",
        f"- **Machine ID:** `{report.machine_id}`",
        f"- **Live Hardware Interlock (`allow_live_hardware`):** `{report.allow_live_hardware}`",
        f"- **NC SHA-256:** `{report.nc_sha256}`",
        f"- **Post-Grind STL SHA-256:** `{report.stl_sha256 or 'N/A (empty stock)'}`",
        f"- **Tool Recipe:** `{report.tool_recipe.recipe_id}` (`Ø{report.tool_recipe.effective_diameter_mm:.3f} mm`, `{report.tool_recipe.num_flutes}` flutes, `{report.tool_recipe.pitch_mode}` pitch, C=`{report.tool_recipe.commanded_flute_c_angles_deg}`)",
        f"- **Wheel Recipe / Tool ID:** `{report.wheel_recipe_id or 'manifest_default'}` / `{report.active_wheel_tool_id or 'grinding_wheel'}`",
        f"- **Wall Time:** `{report.elapsed_wall_s:.3f} s`",
        "",
        "## 1. Datum Calibration & Virtual Probe (`LTC0_TOOL_SETTER` -> `IN20`)",
        f"- **Datum Mode:** `{report.datum_summary.datum_mode}`",
        f"- **Applied `G54` Offsets:** `{report.datum_summary.applied_g54}`",
        f"- **Probe Latched (`< 0.1 um`):** `{report.datum_summary.probe_latched}`",
        f"- **Probe Overtravel Safe (`<= 1.5 mm`):** `{report.datum_summary.probe_overtravel_ok}`",
        "",
        "## 2. Trajectory & Collision Safety Summary",
        f"- **Compiled Lines / Steps / Frames:** `{report.trajectory_safety.total_lines}` / `{report.trajectory_safety.total_steps}` / `{report.trajectory_safety.total_frames}`",
        f"- **Soft Travel Limit Warnings:** `{report.trajectory_safety.soft_limit_warning_count}`",
        f"- **Hard Limit Violations:** `{report.trajectory_safety.hard_limit_violation_count}`",
        f"- **Critical Collisions:** `{report.trajectory_safety.critical_crash_count}`",
        f"- **Guard Trips:** `{report.trajectory_safety.guard_trip_count}`",
        f"- **Global Min Watchlist Clearance:** `{report.trajectory_safety.min_clearance_mm if report.trajectory_safety.min_clearance_mm is not None else 'N/A'} mm`",
        f"- **Rotary Index Retract Safe:** `{report.trajectory_safety.index_retract_safe}`",
        "",
        "## 3. 3D Subtractive Volume & STL Integrity",
        f"- **Initial Blank Volume:** `{report.subtractive_summary.initial_volume_mm3:.3f} mm³`",
        f"- **Removed Stock Volume:** `{report.subtractive_summary.removed_volume_mm3:.3f} mm³`",
        f"- **Remaining Tool Volume:** `{report.subtractive_summary.remaining_volume_mm3:.3f} mm³`",
        f"- **Watertight Post-Grind STL:** `{report.subtractive_summary.is_watertight_stl}`",
        "",
        "## 4. Multi-Flute 2D Planar Slice Metrology",
        f"- **Target Primary Clearance:** `{report.targets.target_primary_clearance_deg:.2f} ± {report.targets.primary_tol_deg:.2f} deg`",
        f"- **Target Secondary Clearance:** `{sec_target_str}`",
        f"- **Target Primary Land Width:** `{report.targets.target_land_width_mm:.3f} ± {report.targets.land_tol_mm:.3f} mm` (`min >= {report.targets.min_land_width_mm:.3f} mm`)",
        "",
        "| Flute | Cmd `C` (°) | Slice `φ` (°) | Primary (°) | Sec (°) | Land (mm) | Undercut | Status |",
        "|---:|---:|---:|---:|---:|---:|:---:|:---:|",
    ]
    for fl in report.flute_results:
        p_txt = f"{fl.measured_primary_deg:.2f}" if fl.measured_primary_deg is not None else "N/A"
        s_txt = f"{fl.measured_secondary_deg:.2f}" if fl.measured_secondary_deg is not None else "N/A"
        st_txt = "PASS" if fl.flute_pass else "FAIL"
        lines.append(
            f"| {fl.flute_index} | {fl.commanded_c_deg:.2f} | {fl.slice_azimuth_deg:.2f} | {p_txt} | {s_txt} | {fl.measured_land_width_mm:.3f} | {fl.undercut_detected} | **{st_txt}** |"
        )

    if report.radial_slice_results:
        lines.append("")
        lines.append("## 4B. Transverse Radial 2D Cross-Section Metrology (`Z_work = z_slice`)")
        lines.append(
            "| `z_slice` (mm) | Flute | Slice `θ` (°) | OD (mm) | Core (mm) | OD Prim (°) | OD Sec (°) | OD Land (mm) | Status |"
        )
        lines.append("|---:|---:|---:|---:|---:|---:|---:|---:|:---:|")
        for sl in report.radial_slice_results:
            for rf in sl.flute_results:
                op_txt = (
                    f"{rf.measured_od_primary_deg:.2f}"
                    if rf.measured_od_primary_deg is not None
                    else "N/A"
                )
                os_txt = (
                    f"{rf.measured_od_secondary_deg:.2f}"
                    if rf.measured_od_secondary_deg is not None
                    else "N/A"
                )
                rst_txt = "PASS" if rf.flute_pass else "FAIL"
                lines.append(
                    f"| {sl.z_slice_mm:.2f} | {rf.flute_index} | {rf.slice_azimuth_deg:.2f} "
                    f"| {rf.measured_outer_diameter_mm:.3f} | {rf.measured_core_diameter_mm:.3f} "
                    f"| {op_txt} | {os_txt} | {rf.measured_od_land_width_mm:.3f} | **{rst_txt}** |"
                )

    if report.ball_nose_results:
        lines.append("")
        lines.append("## 4C. Meridional & Normal-Plane Ball/Corner Metrology (`slice_mode=ball_meridional`)")
        lines.append(
            "| Flute | `R_nose` (mm) | `MaxDev` (mm) | Prim (°) | Sec (°) | Land (mm) | CenterGouge | BlendGouge | Status |"
        )
        lines.append("|---:|---:|---:|---:|---:|---:|:---:|:---:|:---:|")
        for bf in report.ball_nose_results:
            bp_txt = (
                f"{bf.measured_ball_primary_deg:.2f}"
                if bf.measured_ball_primary_deg is not None
                else "N/A"
            )
            bs_txt = (
                f"{bf.measured_ball_secondary_deg:.2f}"
                if bf.measured_ball_secondary_deg is not None
                else "N/A"
            )
            bst_txt = "PASS" if bf.flute_pass else "FAIL"
            lines.append(
                f"| {bf.flute_index} | {bf.measured_nose_radius_mm:.3f} "
                f"| {bf.nose_profile_max_dev_mm:.4f} | {bp_txt} | {bs_txt} "
                f"| {bf.measured_ball_land_width_mm:.3f} | {bf.center_gouge_detected} "
                f"| {bf.blend_gouge_detected} | **{bst_txt}** |"
            )

    lines.append("")
    lines.append("## 5. Gate Checks & Failure Diagnostics")
    for k, ok_val in report.gate_checks.items():
        lines.append(f"- `{'PASS' if ok_val else 'FAIL'}` `{k}`")
    if report.failure_reasons:
        lines.append("")
        lines.append("### Rejection Reasons")
        for reason in report.failure_reasons:
            lines.append(f"1. {reason}")
    return "\n".join(lines) + "\n"


def evaluate_radial_slices_for_plugin(
    plugin: GrindingSubtractivePlugin,
    manifest: MachineManifest,
    tool_recipe: GrinderToolRecipe,
    resolved_targets: CertificationTargets,
) -> List[RadialSliceCertificationSummary]:
    """Evaluate multi-height transverse radial 2D cross-sections (`Z_work = z_slice`) across `1..Z` flutes."""
    if not resolved_targets.check_radial_metrology:
        return []

    d_eff = float(tool_recipe.effective_diameter_mm)
    stickout = float(tool_recipe.effective_stickout_mm)
    z_start = float(resolved_targets.radial_z_start_mm)
    z_slices = (
        [float(z) for z in resolved_targets.radial_z_slices_mm]
        if resolved_targets.radial_z_slices_mm
        else [
            round(z_start + 0.35 * max(2.0, stickout - 1.0 - z_start), 4),
            round(z_start + 0.68 * max(2.0, stickout - 1.0 - z_start), 4),
        ]
    )
    c_start_list = (
        [float(c) for c in resolved_targets.radial_flute_c_at_z_start_deg]
        if resolved_targets.radial_flute_c_at_z_start_deg
        else list(tool_recipe.commanded_flute_c_angles_deg)
    )
    helix_deg = (
        float(resolved_targets.radial_helix_angle_deg)
        if resolved_targets.radial_helix_angle_deg is not None
        else float(tool_recipe.helix_angle_deg)
    )
    phi_top = float(resolved_targets.radial_workhead_top_azimuth_deg)

    c_joint_sign = 1.0
    if "C" in manifest.axis_mapping:
        try:
            c_joint_sign = float(manifest.get_joint(manifest.axis_mapping["C"]).sign)
        except KeyError:
            c_joint_sign = 1.0

    tgt_od = (
        float(resolved_targets.target_outer_diameter_mm)
        if resolved_targets.target_outer_diameter_mm is not None
        else d_eff
    )
    tgt_core = resolved_targets.target_core_diameter_mm
    tgt_prim = (
        float(resolved_targets.target_od_primary_clearance_deg)
        if resolved_targets.target_od_primary_clearance_deg is not None
        else float(resolved_targets.target_primary_clearance_deg)
    )
    tgt_sec = (
        resolved_targets.target_od_secondary_clearance_deg
        if resolved_targets.target_od_secondary_clearance_deg is not None
        else resolved_targets.target_secondary_clearance_deg
    )
    tgt_land = (
        float(resolved_targets.target_od_land_width_mm)
        if resolved_targets.target_od_land_width_mm is not None
        else float(resolved_targets.target_land_width_mm)
    )

    if len(c_start_list) <= 1:
        min_pitch_deg = 180.0
    else:
        rems_p = sorted((float(c) % 360.0) for c in c_start_list)
        gaps_p = [rems_p[i + 1] - rems_p[i] for i in range(len(rems_p) - 1)]
        gaps_p.append(360.0 - rems_p[-1] + rems_p[0])
        min_pitch_deg = max(25.0, min(gaps_p))

    out_slices: List[RadialSliceCertificationSummary] = []
    for z_sl in z_slices:
        dc_slice = (
            360.0 * (z_sl - z_start) * math.tan(math.radians(helix_deg)) / (math.pi * d_eff)
        )
        fl_list: List[RadialFluteSliceResult] = []
        measured_ods: List[float] = []
        measured_cores: List[float] = []

        for idx_f, c_s in enumerate(c_start_list, start=1):
            c_at_z = c_s + dc_slice
            theta_deg = round((phi_top - c_joint_sign * c_at_z) % 360.0, 5)
            met = plugin.inspect_radial_cross_section(
                {
                    "z_slice_mm": z_sl,
                    "flute_angle_deg": theta_deg,
                    "nominal_diameter_mm": tgt_od,
                    "min_land_width_mm": resolved_targets.min_od_land_width_mm,
                    "max_od_overcut_mm": resolved_targets.od_tol_mm,
                    "pitch_span_deg": min_pitch_deg,
                }
            )
            m_od = float(met.get("measured_outer_diameter_mm", 0.0))
            m_core = float(met.get("core_diameter_mm", 0.0))
            m_p = met.get("od_primary_clearance_deg")
            m_s = met.get("od_secondary_clearance_deg")
            m_l = float(met.get("od_land_width_mm", 0.0))
            undercut = bool(met.get("undercut_detected", False))
            overcut = bool(met.get("overcut_detected", False))
            u_reasons = [str(r) for r in met.get("undercut_reasons", [])]
            o_reasons = [str(r) for r in met.get("overcut_reasons", [])]

            measured_ods.append(m_od)
            measured_cores.append(m_core)

            od_err = round(m_od - tgt_od, 5)
            od_ok = abs(od_err) <= float(resolved_targets.od_tol_mm)

            if tgt_core is not None:
                core_err = round(m_core - float(tgt_core), 5)
                core_ok = abs(core_err) <= float(resolved_targets.core_diameter_tol_mm)
            else:
                core_err = None
                core_ok = 0.15 * tgt_od <= m_core <= 0.995 * tgt_od

            p_err = round(float(m_p) - tgt_prim, 4) if m_p is not None else None
            p_ok = p_err is not None and abs(p_err) <= float(resolved_targets.od_primary_tol_deg)

            if tgt_sec is None:
                s_err = None
                s_ok = True
                l_err = round(m_l - tgt_land, 5)
                l_ok = m_l >= float(resolved_targets.min_od_land_width_mm)
            else:
                s_err = round(float(m_s) - float(tgt_sec), 4) if m_s is not None else None
                s_ok = (
                    s_err is not None
                    and abs(s_err) <= float(resolved_targets.od_secondary_tol_deg)
                )
                l_err = round(m_l - tgt_land, 5)
                l_ok = abs(l_err) <= float(resolved_targets.od_land_tol_mm)

            fl_ok = bool(
                od_ok
                and core_ok
                and p_ok
                and s_ok
                and l_ok
                and (not undercut)
                and (not overcut)
            )
            fl_list.append(
                RadialFluteSliceResult(
                    flute_index=idx_f,
                    z_slice_mm=round(z_sl, 5),
                    commanded_c_at_slice_deg=round(c_at_z, 5),
                    slice_azimuth_deg=theta_deg,
                    measured_outer_diameter_mm=round(m_od, 5),
                    od_error_mm=od_err,
                    od_pass=od_ok,
                    measured_core_diameter_mm=round(m_core, 5),
                    core_error_mm=core_err,
                    core_pass=core_ok,
                    measured_od_primary_deg=round(float(m_p), 4) if m_p is not None else None,
                    od_primary_error_deg=p_err,
                    od_primary_pass=p_ok,
                    measured_od_secondary_deg=round(float(m_s), 4) if m_s is not None else None,
                    od_secondary_error_deg=s_err,
                    od_secondary_pass=s_ok,
                    measured_od_land_width_mm=round(m_l, 5),
                    od_land_error_mm=l_err,
                    od_land_pass=l_ok,
                    undercut_detected=undercut,
                    overcut_detected=overcut,
                    undercut_reasons=u_reasons,
                    overcut_reasons=o_reasons,
                    facets=list(met.get("facets", [])),
                    profile_2d=list(met.get("profile_2d", [])),
                    slice_plane=dict(met.get("slice_plane", {})),
                    flute_pass=fl_ok,
                )
            )

        agg_od = max(measured_ods) if measured_ods else 0.0
        agg_core = min(measured_cores) if measured_cores else 0.0
        sl_od_ok = all(f.od_pass for f in fl_list)
        sl_core_ok = all(f.core_pass for f in fl_list)
        sl_pass = len(fl_list) == tool_recipe.num_flutes and all(f.flute_pass for f in fl_list)
        out_slices.append(
            RadialSliceCertificationSummary(
                z_slice_mm=round(z_sl, 5),
                measured_outer_diameter_mm=round(agg_od, 5),
                measured_core_diameter_mm=round(agg_core, 5),
                od_pass=sl_od_ok,
                core_pass=sl_core_ok,
                flute_results=fl_list,
                slice_pass=sl_pass,
            )
        )
    return out_slices


def evaluate_ball_nose_for_plugin(
    plugin: GrindingSubtractivePlugin,
    manifest: MachineManifest,
    tool_recipe: GrinderToolRecipe,
    resolved_targets: CertificationTargets,
) -> List[BallNoseFluteCertificationResult]:
    """Evaluate 3D cutting-edge, meridional radius/profile & normal-plane facets across `1..Z` flutes."""
    if not resolved_targets.check_ball_nose_metrology:
        return []

    d_eff = float(tool_recipe.effective_diameter_mm)
    stickout = float(tool_recipe.effective_stickout_mm)
    r_tool = 0.5 * d_eff
    tgt_r_nose = (
        float(resolved_targets.target_nose_radius_mm)
        if resolved_targets.target_nose_radius_mm is not None
        else r_tool
    )
    z_blend = (
        float(resolved_targets.ball_blend_z_mm)
        if resolved_targets.ball_blend_z_mm is not None
        else (stickout - tgt_r_nose)
    )
    c_blend_list = (
        [float(c) for c in resolved_targets.ball_flute_c_at_blend_deg]
        if resolved_targets.ball_flute_c_at_blend_deg
        else list(tool_recipe.commanded_flute_c_angles_deg)
    )
    helix_deg = (
        float(resolved_targets.ball_helix_angle_deg)
        if resolved_targets.ball_helix_angle_deg is not None
        else float(tool_recipe.helix_angle_deg)
    )
    phi_top = float(resolved_targets.ball_workhead_top_azimuth_deg)
    gamma_deg = float(resolved_targets.ball_meridian_angle_deg)

    c_joint_sign = 1.0
    if "C" in manifest.axis_mapping:
        try:
            c_joint_sign = float(manifest.get_joint(manifest.axis_mapping["C"]).sign)
        except KeyError:
            c_joint_sign = 1.0

    tgt_prim = (
        float(resolved_targets.target_ball_primary_clearance_deg)
        if resolved_targets.target_ball_primary_clearance_deg is not None
        else float(resolved_targets.target_primary_clearance_deg)
    )
    tgt_sec = (
        resolved_targets.target_ball_secondary_clearance_deg
        if resolved_targets.target_ball_secondary_clearance_deg is not None
        else resolved_targets.target_secondary_clearance_deg
    )
    tgt_land = (
        float(resolved_targets.target_ball_land_width_mm)
        if resolved_targets.target_ball_land_width_mm is not None
        else float(resolved_targets.target_land_width_mm)
    )

    if len(c_blend_list) <= 1:
        min_pitch_deg = 180.0
    else:
        rems_b = sorted((float(c) % 360.0) for c in c_blend_list)
        gaps_b = [rems_b[i + 1] - rems_b[i] for i in range(len(rems_b) - 1)]
        gaps_b.append(360.0 - rems_b[-1] + rems_b[0])
        min_pitch_deg = max(25.0, min(gaps_b))

    plugin.set_workpiece_metrology_context(
        nose_radius_mm=tgt_r_nose,
        helix_angle_deg=helix_deg,
        z_ref_mm=z_blend,
        c_joint_sign=c_joint_sign,
        pitch_span_deg=min_pitch_deg,
    )

    results: List[BallNoseFluteCertificationResult] = []
    for idx_f, c_bl in enumerate(c_blend_list, start=1):
        phi_blend_deg = round((phi_top - c_joint_sign * c_bl) % 360.0, 5)
        met = plugin.inspect_ball_nose_metrology(
            {
                "flute_angle_deg": phi_blend_deg,
                "z_ref_mm": z_blend,
                "helix_angle_deg": helix_deg,
                "c_joint_sign": c_joint_sign,
                "nominal_diameter_mm": d_eff,
                "nose_radius_mm": tgt_r_nose,
                "reference_tip_z_mm": stickout,
                "meridian_angle_deg": gamma_deg,
                "min_land_width_mm": resolved_targets.min_ball_land_width_mm,
                "max_center_gouge_mm": resolved_targets.max_center_gouge_mm,
                "max_blend_step_mm": resolved_targets.max_blend_step_mm,
                "pitch_span_deg": min_pitch_deg,
            }
        )

        m_r = float(met.get("measured_nose_radius_mm", 0.0))
        m_dev = float(met.get("nose_profile_max_dev_mm", 999.0))
        m_p = met.get("ball_primary_clearance_deg")
        m_s = met.get("ball_secondary_clearance_deg")
        m_l = float(met.get("ball_land_width_mm", 0.0))
        c_gouge = bool(met.get("center_gouge_detected", False))
        b_gouge = bool(met.get("blend_gouge_detected", False))
        undercut = bool(met.get("undercut_detected", False))

        r_err = round(m_r - tgt_r_nose, 5)
        r_ok = abs(r_err) <= float(resolved_targets.nose_radius_tol_mm)
        prof_ok = m_dev <= float(resolved_targets.max_nose_profile_dev_mm)

        p_err = round(float(m_p) - tgt_prim, 4) if m_p is not None else None
        p_ok = p_err is not None and abs(p_err) <= float(resolved_targets.ball_primary_tol_deg)

        if tgt_sec is None:
            s_err = None
            s_ok = True
            l_err = round(m_l - tgt_land, 5)
            l_ok = m_l >= float(resolved_targets.min_ball_land_width_mm)
        else:
            s_err = round(float(m_s) - float(tgt_sec), 4) if m_s is not None else None
            s_ok = (
                s_err is not None
                and abs(s_err) <= float(resolved_targets.ball_secondary_tol_deg)
            )
            l_err = round(m_l - tgt_land, 5)
            l_ok = abs(l_err) <= float(resolved_targets.ball_land_tol_mm)

        fl_ok = bool(
            r_ok
            and prof_ok
            and p_ok
            and s_ok
            and l_ok
            and (not c_gouge)
            and (not b_gouge)
            and (not undercut)
        )
        nose_k: Literal["ball_nose", "corner_radius"] = (
            "corner_radius" if str(met.get("nose_kind")) == "corner_radius" else "ball_nose"
        )
        results.append(
            BallNoseFluteCertificationResult(
                flute_index=idx_f,
                commanded_c_at_blend_deg=round(c_bl, 5),
                slice_azimuth_deg=phi_blend_deg,
                meridian_angle_deg=round(gamma_deg, 4),
                nose_kind=nose_k,
                nominal_nose_radius_mm=round(tgt_r_nose, 5),
                measured_nose_radius_mm=round(m_r, 5),
                nose_radius_error_mm=r_err,
                nose_radius_pass=r_ok,
                nose_profile_max_dev_mm=round(m_dev, 5),
                nose_profile_pass=prof_ok,
                measured_ball_primary_deg=round(float(m_p), 4) if m_p is not None else None,
                ball_primary_error_deg=p_err,
                ball_primary_pass=p_ok,
                measured_ball_secondary_deg=round(float(m_s), 4) if m_s is not None else None,
                ball_secondary_error_deg=s_err,
                ball_secondary_pass=s_ok,
                measured_ball_land_width_mm=round(m_l, 5),
                ball_land_error_mm=l_err,
                ball_land_pass=l_ok,
                center_gouge_detected=c_gouge,
                center_gouge_reasons=[str(x) for x in met.get("center_gouge_reasons", [])],
                blend_gouge_detected=b_gouge,
                blend_gouge_reasons=[str(x) for x in met.get("blend_gouge_reasons", [])],
                undercut_detected=undercut,
                undercut_reasons=[str(x) for x in met.get("undercut_reasons", [])],
                cutting_edge_3d=list(met.get("cutting_edge_3d", [])),
                meridional_profile_2d=list(met.get("meridional_profile_2d", [])),
                facets=list(met.get("facets", [])),
                profile_2d=list(met.get("profile_2d", [])),
                slice_plane=dict(met.get("slice_plane", {})),
                flute_pass=fl_ok,
            )
        )
    return results


def run_grinder_cam_certification(
    gcode_source: Union[str, bytes],
    manifest: MachineManifest,
    *,
    machine_dir: Union[str, Path],
    program_name: str = "program.nc",
    tool_recipe: GrinderToolRecipe,
    wheel_recipe: Optional[GrinderWheelRecipe] = None,
    targets: Optional[CertificationTargets] = None,
    datum_mode: DatumMode = "auto_probe_and_touch_off",
    wcs_offsets: Optional[Mapping[str, Mapping[str, float]]] = None,
    max_steps_per_block: int = 4,
    output_dir: Optional[Union[str, Path]] = None,
    wheel_library_dir: Path = DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
) -> Tuple[GrinderCertificationReport, bytes, str, List[FrameRecord], GrindingSubtractivePlugin]:
    """Execute the complete closed-loop Grinder CAM Certification Gate (`allow_live_hardware=False`)."""
    t_start = time.perf_counter()
    raw_bytes = (
        bytes(gcode_source)
        if isinstance(gcode_source, (bytes, bytearray))
        else str(gcode_source).encode("utf-8")
    )
    nc_sha256 = hashlib.sha256(raw_bytes).hexdigest()
    gcode_text = decode_gcode_bytes(raw_bytes)
    m_dir = Path(machine_dir)

    resolved_targets = (
        targets if targets is not None else CertificationTargets.from_tool_recipe(tool_recipe)
    )

    # 1. Build link solids & optionally swap workspace grinding wheel solid read-only
    solids: Dict[str, LinkSolid] = {
        link.id: build_link_solid(link, base_dir=m_dir) for link in manifest.links
    }
    active_wheel_tool_id: Optional[str] = None
    resolved_wheel_recipe = wheel_recipe
    wheel_spec = manifest.get_link("grinding_wheel").geometry if any(
        l.id == "grinding_wheel" for l in manifest.links
    ) else None

    if resolved_wheel_recipe is not None and "grinding_wheel" in solids:
        w_def = wheel_recipe_to_tool_definition(resolved_wheel_recipe)
        wheel_spec = tool_to_geometry_spec(w_def)
        solids["grinding_wheel"] = build_tool_link_solid(w_def)
        active_wheel_tool_id = w_def.tool_id

    workpiece_solid = build_workpiece_blank_solid(
        diameter_mm=tool_recipe.effective_diameter_mm,
        length_mm=tool_recipe.effective_length_mm,
        stickout_mm=tool_recipe.effective_stickout_mm,
    )

    solver = KinematicTreeSolver(manifest)
    collision = CollisionEngine(manifest, solids)
    sensors = VirtualSensorEngine(manifest, solver, solids)
    collision.set_dynamic_solid(WORKPIECE_ID, workpiece_solid, mount_name="workpiece")
    sensors.set_dynamic_solid(WORKPIECE_ID, workpiece_solid, mount_name="workpiece")

    # 2. Pre-cycle virtual setter probe if `auto_probe_and_touch_off` is selected
    pre_probe_events: List[ProbeTriggerEvent] = []
    if datum_mode == "auto_probe_and_touch_off" and "tool_setter" in solids:
        probe_pair = _solve_setter_probe_axes(
            manifest, solver, solids["tool_setter"], workpiece_solid
        )
        if probe_pair is not None:
            q_app, q_srch = probe_pair
            probe_io = ProcessIOState(
                spindle_on=False,
                is_rapid=False,
                armed_probes={s.id for s in manifest.virtual_sensors},
            )
            ev = sensors.check_step(q_app, q_srch, probe_io, auto_disarm=True)
            if ev is not None:
                pre_probe_events.append(ev)

    # 3. Compile G-code with requested datum / WCS mode
    use_touch_off = datum_mode in ("auto_probe_and_touch_off", "touch_off_only")
    compile_res, frames = compile_gcode_to_frames(
        gcode_text,
        manifest,
        program_name=program_name,
        wcs_offsets=wcs_offsets,
        touch_off_workpiece_tip=use_touch_off,
        max_steps_per_block=max(1, int(max_steps_per_block)),
        tool_solid=solids.get("grinding_wheel"),
        workpiece_solid=workpiece_solid,
    )

    # 4. Initialize Workpiece-Local-Frame 3D Boolean Grinding Plugin (`ADR-006`)
    wheel_solid_active = solids["grinding_wheel"]
    plugin = GrindingSubtractivePlugin(
        wheel_solid_active.manifold,
        wheel_spec=wheel_spec,
    )
    plugin.initialize_workpiece(
        {
            "diameter_mm": tool_recipe.effective_diameter_mm,
            "length_mm": tool_recipe.effective_length_mm,
            "stickout_mm": tool_recipe.effective_stickout_mm,
        }
    )

    start_axes = compile_res.msteps_doc.initial_axes or home_axes_for_manifest(manifest)
    runner = HeadlessBatchRunner(
        manifest=manifest,
        solver=solver,
        collision=collision,
        sensors=sensors,
        frames=frames,
        solids=solids,
        workpiece_solid=workpiece_solid,
        cycle_name=program_name,
        start_axes=start_axes,
        process_plugin=plugin,
    )

    # 5. Vectorized non-stopping batch execution (>= 100x realtime)
    batch_report = runner.run()
    in_program_probes = list(batch_report.probe_events)

    bounded_limits: Dict[str, Tuple[float, float]] = {}
    for ax_name, jid in manifest.axis_mapping.items():
        try:
            j_spec = manifest.get_joint(jid)
            if (not j_spec.continuous) and j_spec.limits is not None:
                bounded_limits[ax_name] = (float(j_spec.limits[0]), float(j_spec.limits[1]))
        except KeyError:
            continue

    hard_limit_count = 0
    critical_crash_count = int(batch_report.critical_crash_count)
    guard_trip_count = int(batch_report.guard_trip_count)
    advisory_count = int(batch_report.advisory_count)
    min_clearance_mm = batch_report.min_clearance_mm
    index_retract_safe = True
    violations: List[Dict[str, Any]] = []

    for v in batch_report.violations:
        if v.level in ("CRITICAL", "GUARD_TRIP") and len(violations) < 100:
            src_line = frames[v.frame_index].source_line if v.frame_index < len(frames) else None
            violations.append(
                {
                    "frame_index": v.frame_index,
                    "source_line": src_line,
                    "level": v.level,
                    "a": v.a,
                    "b": v.b,
                    "overlap_volume_mm3": round(float(v.overlap_volume_mm3), 5),
                    "message": v.message,
                }
            )

    for idx, r_frame in enumerate(runner.frames):
        orig_f = frames[idx]
        prev_c = float(runner.frames[idx - 1].axes.get("C", 0.0)) if idx > 0 else float(start_axes.get("C", 0.0))
        curr_c = float(r_frame.axes.get("C", 0.0))
        delta_c = abs(curr_c - prev_c)

        orig_f.axes = dict(r_frame.axes)
        orig_f.probe_event = r_frame.probe_event
        orig_f.collision_report = r_frame.collision_report
        orig_f.process_output = r_frame.process_output

        if (
            r_frame.collision_report is not None
            and r_frame.collision_report.has_fatal_crash
            and delta_c > 5.0
            and (r_frame.is_rapid or not r_frame.spindle_on)
        ):
            index_retract_safe = False

        for ax_name, (lo, hi) in bounded_limits.items():
            val = float(r_frame.axes.get(ax_name, 0.0))
            if val < lo - 1e-6 or val > hi + 1e-6:
                hard_limit_count += 1
                critical_crash_count += 1
                if len(violations) < 100:
                    violations.append(
                        {
                            "frame_index": idx,
                            "source_line": orig_f.source_line,
                            "level": "CRITICAL",
                            "a": "AXIS_LIMIT",
                            "b": "HARD_TRAVEL_STOP",
                            "overlap_volume_mm3": 0.0,
                            "message": f"AXIS_HARD_LIMIT_EXCEEDED: {ax_name}={val:.3f} outside [{lo:.1f}, {hi:.1f}]",
                        }
                    )

    all_probes = in_program_probes if in_program_probes else pre_probe_events
    probe_latched = len(all_probes) > 0
    probe_overtravel_ok = all(not p.overtravel_exceeded for p in all_probes)

    # 6. Multi-Flute 2D Slice Metrology (`2 / 3 / 4+` equal or unequal C flute angles)
    c_cmd_list = (
        list(resolved_targets.endface_flute_c_deg)
        if resolved_targets.endface_flute_c_deg
        else tool_recipe.commanded_flute_c_angles_deg
    )
    c_joint_sign = 1.0
    if "C" in manifest.axis_mapping:
        try:
            c_joint_sign = float(manifest.get_joint(manifest.axis_mapping["C"]).sign)
        except KeyError:
            c_joint_sign = 1.0

    phi_wh_ref = _infer_workhead_reference_azimuth_deg(
        frames, solver, manifest, c_cmd_list[0] if c_cmd_list else 0.0
    )
    slice_r = (
        float(resolved_targets.slice_radius_mm)
        if resolved_targets.slice_radius_mm is not None
        else round(0.375 * float(tool_recipe.effective_diameter_mm), 5)
    )

    flute_results: List[FluteCertificationResult] = []
    if resolved_targets.check_endface_metrology:
        ef_u_max = (
            round(2.15 * float(resolved_targets.target_land_width_mm), 4)
            if resolved_targets.check_radial_metrology
            else None
        )
        for idx_f, c_cmd in enumerate(c_cmd_list, start=1):
            phi_deg = round((phi_wh_ref - c_joint_sign * float(c_cmd)) % 360.0, 5)
            ef_q: Dict[str, Any] = {
                "radius_mm": slice_r,
                "flute_angle_deg": phi_deg,
                "min_land_width_mm": resolved_targets.min_land_width_mm,
                "max_apex_drop_mm": resolved_targets.max_apex_drop_mm,
            }
            if ef_u_max is not None:
                ef_q["u_max"] = ef_u_max
            met = plugin.inspect_result(ef_q)
            m_prim = met.get("primary_clearance_deg")
            m_sec = met.get("secondary_clearance_deg")
            m_land = float(met.get("land_width_mm", 0.0))
            undercut = bool(met.get("undercut_detected", False))
            u_reasons = [str(r) for r in met.get("undercut_reasons", [])]

            prim_err = (
                round(float(m_prim) - float(resolved_targets.target_primary_clearance_deg), 4)
                if m_prim is not None
                else None
            )
            prim_ok = (
                prim_err is not None and abs(prim_err) <= float(resolved_targets.primary_tol_deg)
            )

            if resolved_targets.target_secondary_clearance_deg is None:
                sec_err = None
                sec_ok = True
                land_err = round(m_land - float(resolved_targets.target_land_width_mm), 5)
                land_ok = m_land >= max(
                    float(resolved_targets.min_land_width_mm),
                    float(resolved_targets.target_land_width_mm)
                    - float(resolved_targets.land_tol_mm),
                )
            else:
                sec_err = (
                    round(float(m_sec) - float(resolved_targets.target_secondary_clearance_deg), 4)
                    if m_sec is not None
                    else None
                )
                sec_ok = (
                    sec_err is not None
                    and abs(sec_err) <= float(resolved_targets.secondary_tol_deg)
                )
                land_err = round(m_land - float(resolved_targets.target_land_width_mm), 5)
                land_ok = abs(land_err) <= float(resolved_targets.land_tol_mm)

            fl_pass = bool(prim_ok and sec_ok and land_ok and (not undercut))
            flute_results.append(
                FluteCertificationResult(
                    flute_index=idx_f,
                    commanded_c_deg=round(float(c_cmd), 5),
                    slice_azimuth_deg=phi_deg,
                    measured_primary_deg=round(float(m_prim), 4) if m_prim is not None else None,
                    primary_error_deg=prim_err,
                    primary_pass=prim_ok,
                    measured_secondary_deg=round(float(m_sec), 4) if m_sec is not None else None,
                    secondary_error_deg=sec_err,
                    secondary_pass=sec_ok,
                    measured_land_width_mm=round(m_land, 5),
                    land_error_mm=land_err,
                    land_pass=land_ok,
                    undercut_detected=undercut,
                    undercut_reasons=u_reasons,
                    facets=list(met.get("facets", [])),
                    profile_2d=list(met.get("profile_2d", [])),
                    slice_plane=dict(met.get("slice_plane", {})),
                    flute_pass=fl_pass,
                )
            )

    radial_slice_results: List[RadialSliceCertificationSummary] = []
    if resolved_targets.check_radial_metrology:
        radial_slice_results = evaluate_radial_slices_for_plugin(
            plugin,
            manifest,
            tool_recipe,
            resolved_targets,
        )

    ball_nose_results: List[BallNoseFluteCertificationResult] = []
    if resolved_targets.check_ball_nose_metrology:
        ball_nose_results = evaluate_ball_nose_for_plugin(
            plugin,
            manifest,
            tool_recipe,
            resolved_targets,
        )

    # 7. Export watertight post-grind STL bytes (graceful empty handling if stock wiped out)
    import trimesh

    stl_bytes = b""
    is_watertight_stl = False
    if (not plugin.stock_manifold.is_empty()) and plugin.remaining_volume_mm3 > 1e-6:
        stl_bytes = plugin.export_stl_bytes()
        if len(stl_bytes) > 84:
            tm_stl = trimesh.load_mesh(trimesh.util.wrap_as_stream(stl_bytes), file_type="stl")
            is_watertight_stl = bool(tm_stl.is_watertight)
    stl_sha256 = hashlib.sha256(stl_bytes).hexdigest() if stl_bytes else ""

    # 8. Authoritative Gate Checks & Failure Reasons
    soft_warn_count = len(compile_res.soft_limit_warnings)
    endface_flutes_ok = (
        (
            len(flute_results) == tool_recipe.num_flutes
            and all(f.flute_pass for f in flute_results)
        )
        if resolved_targets.check_endface_metrology
        else True
    )
    gate_checks: Dict[str, bool] = {
        "datum_probe_ok": bool(
            probe_overtravel_ok
            and (probe_latched if datum_mode == "auto_probe_and_touch_off" else True)
        ),
        "travel_limits_ok": soft_warn_count == 0 and hard_limit_count == 0,
        "collision_free": critical_crash_count == 0 and guard_trip_count == 0,
        "index_retract_safe": bool(index_retract_safe),
        "material_removed_ok": (
            plugin.removed_volume_mm3 > 1e-3 and plugin.remaining_volume_mm3 > 1.0
        ),
        "stl_watertight": bool(is_watertight_stl),
        "all_flutes_in_tolerance": bool(endface_flutes_ok),
    }
    if resolved_targets.check_radial_metrology:
        gate_checks["all_radial_slices_in_tolerance"] = (
            len(radial_slice_results) > 0
            and all(rs.slice_pass for rs in radial_slice_results)
        )
    if resolved_targets.check_ball_nose_metrology:
        gate_checks["all_ball_flutes_in_tolerance"] = (
            len(ball_nose_results) == tool_recipe.num_flutes
            and all(bf.flute_pass for bf in ball_nose_results)
        )

    failure_reasons: List[str] = []
    if not gate_checks["datum_probe_ok"]:
        failure_reasons.append(
            f"Datum / setter probe check failed (latched={probe_latched}, overtravel_ok={probe_overtravel_ok})."
        )
    if not gate_checks["travel_limits_ok"]:
        failure_reasons.append(
            f"Axis travel limits exceeded (soft_warnings={soft_warn_count}, hard_violations={hard_limit_count})."
        )
    if not gate_checks["collision_free"]:
        failure_reasons.append(
            f"Collision / guard violation detected (critical_crashes={critical_crash_count}, guard_trips={guard_trip_count})."
        )
    if not gate_checks["index_retract_safe"]:
        failure_reasons.append("Unsafe rotary C-axis index move while engaged with workpiece/machine.")
    if not gate_checks["material_removed_ok"]:
        if plugin.removed_volume_mm3 <= 1e-3:
            failure_reasons.append(
                f"Zero material removed (air-cut: removed_volume={plugin.removed_volume_mm3:.4f} mm³)."
            )
        else:
            failure_reasons.append(
                f"Catastrophic blank wipeout (remaining_volume={plugin.remaining_volume_mm3:.4f} mm³)."
            )
    if not gate_checks["stl_watertight"]:
        failure_reasons.append("Post-grind 3D mesh is empty or not a watertight 2-manifold STL.")

    for fl in flute_results:
        if not fl.flute_pass:
            reasons_fl: List[str] = []
            if not fl.primary_pass:
                reasons_fl.append(
                    f"primary={fl.measured_primary_deg}° (target {resolved_targets.target_primary_clearance_deg}±{resolved_targets.primary_tol_deg}°)"
                )
            if not fl.secondary_pass:
                reasons_fl.append(
                    f"secondary={fl.measured_secondary_deg}° (target {resolved_targets.target_secondary_clearance_deg}±{resolved_targets.secondary_tol_deg}°)"
                )
            if not fl.land_pass:
                reasons_fl.append(
                    f"land={fl.measured_land_width_mm:.3f}mm (target {resolved_targets.target_land_width_mm:.3f}±{resolved_targets.land_tol_mm:.3f}mm)"
                )
            if fl.undercut_detected:
                reasons_fl.extend(fl.undercut_reasons)
            failure_reasons.append(
                f"Flute {fl.flute_index} (C={fl.commanded_c_deg:.2f}°, slice={fl.slice_azimuth_deg:.2f}°) FAILED: "
                + "; ".join(reasons_fl)
            )

    if resolved_targets.check_radial_metrology and not radial_slice_results:
        failure_reasons.append(
            "Radial 2D cross-section metrology enabled but no radial_z_slices_mm were evaluated."
        )
    for rs in radial_slice_results:
        for rfl in rs.flute_results:
            if not rfl.flute_pass:
                reasons_rfl: List[str] = []
                if not rfl.od_pass:
                    reasons_rfl.append(
                        f"OD={rfl.measured_outer_diameter_mm:.3f}mm (target {resolved_targets.target_outer_diameter_mm}±{resolved_targets.od_tol_mm}mm)"
                    )
                if not rfl.core_pass:
                    reasons_rfl.append(
                        f"core={rfl.measured_core_diameter_mm:.3f}mm (target {resolved_targets.target_core_diameter_mm}±{resolved_targets.core_diameter_tol_mm}mm)"
                    )
                if not rfl.od_primary_pass:
                    reasons_rfl.append(
                        f"od_primary={rfl.measured_od_primary_deg}° (target {resolved_targets.target_od_primary_clearance_deg}±{resolved_targets.od_primary_tol_deg}°)"
                    )
                if not rfl.od_secondary_pass:
                    reasons_rfl.append(
                        f"od_secondary={rfl.measured_od_secondary_deg}° (target {resolved_targets.target_od_secondary_clearance_deg}±{resolved_targets.od_secondary_tol_deg}°)"
                    )
                if not rfl.od_land_pass:
                    reasons_rfl.append(
                        f"od_land={rfl.measured_od_land_width_mm:.3f}mm (target {resolved_targets.target_od_land_width_mm}±{resolved_targets.od_land_tol_mm}mm)"
                    )
                if rfl.undercut_detected:
                    reasons_rfl.extend(rfl.undercut_reasons)
                failure_reasons.append(
                    f"Radial Slice z={rs.z_slice_mm:.2f}mm Flute {rfl.flute_index} (slice={rfl.slice_azimuth_deg:.2f}°) FAILED: "
                    + "; ".join(reasons_rfl)
                )

    for bfl in ball_nose_results:
        if not bfl.flute_pass:
            reasons_bfl: List[str] = []
            if not bfl.nose_radius_pass:
                reasons_bfl.append(
                    f"nose_R={bfl.measured_nose_radius_mm:.3f}mm (target {bfl.nominal_nose_radius_mm:.3f}±{resolved_targets.nose_radius_tol_mm:.3f}mm)"
                )
            if not bfl.nose_profile_pass:
                reasons_bfl.append(
                    f"nose_dev={bfl.nose_profile_max_dev_mm:.4f}mm > {resolved_targets.max_nose_profile_dev_mm:.4f}mm"
                )
            if not bfl.ball_primary_pass:
                reasons_bfl.append(
                    f"ball_primary={bfl.measured_ball_primary_deg}°"
                )
            if not bfl.ball_secondary_pass:
                reasons_bfl.append(
                    f"ball_secondary={bfl.measured_ball_secondary_deg}°"
                )
            if not bfl.ball_land_pass:
                reasons_bfl.append(
                    f"ball_land={bfl.measured_ball_land_width_mm:.3f}mm"
                )
            if bfl.undercut_detected:
                reasons_bfl.extend(bfl.undercut_reasons)
            failure_reasons.append(
                f"Ball/Corner Flute {bfl.flute_index} (γ={bfl.meridian_angle_deg:.1f}°) FAILED: "
                + "; ".join(reasons_bfl)
            )

    all_passed = all(gate_checks.values()) and len(failure_reasons) == 0
    verdict: Literal["PASS", "FAIL"] = "PASS" if all_passed else "FAIL"
    elapsed = round(time.perf_counter() - t_start, 4)

    applied_g54 = {
        k: round(float(v), 5)
        for k, v in compile_res.applied_wcs_offsets.get("G54", {}).items()
    }

    report = GrinderCertificationReport(
        verdict=verdict,
        smc604_606_release_authorized=all_passed,
        allow_live_hardware=False,
        machine_id=manifest.machine_id,
        program_name=program_name,
        nc_sha256=nc_sha256,
        stl_sha256=stl_sha256,
        tool_recipe=tool_recipe,
        wheel_recipe_id=resolved_wheel_recipe.recipe_id if resolved_wheel_recipe else None,
        active_wheel_tool_id=active_wheel_tool_id,
        targets=resolved_targets,
        datum_summary=DatumCertificationSummary(
            datum_mode=datum_mode,
            applied_g54=applied_g54,
            probe_latched=probe_latched,
            probe_overtravel_ok=probe_overtravel_ok,
            probe_events=[_serialize_probe_event(ev) for ev in all_probes],
        ),
        trajectory_safety=TrajectorySafetySummary(
            total_lines=compile_res.total_lines,
            total_steps=compile_res.total_steps,
            total_frames=compile_res.total_frames,
            soft_limit_warning_count=soft_warn_count,
            soft_limit_warnings=[w.model_dump() for w in compile_res.soft_limit_warnings[:50]],
            hard_limit_violation_count=hard_limit_count,
            critical_crash_count=critical_crash_count,
            guard_trip_count=guard_trip_count,
            advisory_count=advisory_count,
            min_clearance_mm=round(min_clearance_mm, 5) if min_clearance_mm is not None else None,
            index_retract_safe=index_retract_safe,
            violations=violations,
        ),
        subtractive_summary=SubtractiveSummary(
            initial_volume_mm3=round(plugin.initial_volume_mm3, 5),
            removed_volume_mm3=round(plugin.removed_volume_mm3, 5),
            remaining_volume_mm3=round(plugin.remaining_volume_mm3, 5),
            is_watertight_stl=is_watertight_stl,
        ),
        flute_results=flute_results,
        radial_slice_results=radial_slice_results,
        ball_nose_results=ball_nose_results,
        gate_checks=gate_checks,
        failure_reasons=failure_reasons,
        elapsed_wall_s=elapsed,
    )

    md_text = render_certification_markdown(report)

    if output_dir is not None:
        out_p = Path(output_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        stem = Path(program_name).stem or "program"
        (out_p / f"{stem}.cert.json").write_text(
            report.model_dump_json(indent=2),
            encoding="utf-8",
        )
        (out_p / f"{stem}.cert.md").write_text(md_text, encoding="utf-8")
        if stl_bytes:
            (out_p / f"{stem}_ground.stl").write_bytes(stl_bytes)

    return report, stl_bytes, md_text, frames, plugin
