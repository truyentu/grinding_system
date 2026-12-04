"""Multi-dialect ISO / G-code compiler producing `MachineStepsDocument` & `FrameRecord`s (M8)."""

from __future__ import annotations

import math
import re
from typing import Any, Dict, List, Literal, Mapping, Optional, Set, Tuple, Union

import numpy as np
from pydantic import BaseModel, Field

from machine_sim.core.geometry_builder import LinkSolid, build_link_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.trajectory_player import FrameRecord, home_axes_for_manifest
from machine_sim.gcode.machine_steps import (
    ArcDirection,
    ArcPlane,
    FeedMode,
    GcodeLineMapEntry,
    MachineStep,
    MachineStepsDocument,
    StepAction,
    compile_msteps_to_frames,
    resolve_arc_geometry,
)

GcodeDialect = Literal["auto", "iso_standard", "grinder_4axis", "smc606_iec"]
ResolvedDialect = Literal["iso_standard", "grinder_4axis", "smc606_iec"]

_WORD_RE = re.compile(r"([A-Za-z])\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))")
_PAREN_COMMENT_RE = re.compile(r"\(([^)]*)\)")
_LINEAR_AXES = frozenset({"X", "Y", "Z", "U", "V", "W"})
_ROTARY_AXES = frozenset({"A", "B", "C", "R", "T"})
_ALL_COORD_LETTERS = _LINEAR_AXES | _ROTARY_AXES
_M6_PROCESS_CATEGORIES = frozenset({"laser_tube", "welder_3p2r", "painter_3p2r"})


class SoftLimitWarning(BaseModel):
    """Per-line soft travel limit exceedance report."""

    line_number: int
    axis: str
    value: float
    limit_min: float
    limit_max: float
    message: str


class ProgramBBox(BaseModel):
    """Bounding box of programmed G-code axis coordinates (mm / deg)."""

    min_axes: Dict[str, float] = Field(default_factory=dict)
    max_axes: Dict[str, float] = Field(default_factory=dict)


class GcodeCompileResult(BaseModel):
    """Structured G-code compilation DTO returned by compiler & REST API."""

    machine_id: str
    program_name: str
    resolved_dialect: ResolvedDialect
    applied_axis_aliases: Dict[str, str]
    applied_wcs_offsets: Dict[str, Dict[str, float]]
    suggested_auto_fit_g54: Dict[str, float]
    suggested_touch_off_g54: Dict[str, float] = Field(default_factory=dict)
    program_bbox: ProgramBBox
    total_lines: int
    total_steps: int
    total_frames: int
    estimated_duration_s: float
    soft_limit_warnings: List[SoftLimitWarning]
    lines: List[GcodeLineMapEntry]
    msteps_doc: MachineStepsDocument


def decode_gcode_bytes(raw: bytes) -> str:
    """Resiliently decode NC bytes (UTF-16 BOM -> strict UTF-8-SIG -> cp1252 -> latin-1)."""
    if raw.startswith((b"\xff\xfe", b"\xfe\xff")):
        try:
            return raw.decode("utf-16")
        except UnicodeDecodeError:
            pass
    for enc in ("utf-8-sig", "cp1252", "latin-1"):
        try:
            return raw.decode(enc)
        except UnicodeDecodeError:
            continue
    return raw.decode("latin-1", errors="replace")


def _resolve_dialect_and_aliases(
    manifest: MachineManifest,
    dialect: GcodeDialect,
    axis_alias_map: Optional[Mapping[str, str]] = None,
) -> Tuple[ResolvedDialect, Dict[str, str]]:
    if dialect == "auto":
        if manifest.machine_category == "grinder":
            resolved: ResolvedDialect = "grinder_4axis"
        elif manifest.machine_category in _M6_PROCESS_CATEGORIES:
            resolved = "smc606_iec"
        else:
            resolved = "iso_standard"
    else:
        resolved = dialect

    aliases: Dict[str, str] = {}
    if resolved == "grinder_4axis":
        if "A" not in manifest.axis_mapping and "C" in manifest.axis_mapping:
            aliases["A"] = "C"
    elif resolved == "smc606_iec":
        if "A" not in manifest.axis_mapping:
            if "A1" in manifest.axis_mapping:
                aliases["A"] = "A1"
            elif "C" in manifest.axis_mapping:
                aliases["A"] = "C"

    if axis_alias_map:
        for src, dst in axis_alias_map.items():
            src_u = str(src).strip().upper()
            dst_s = str(dst).strip()
            if src_u and dst_s:
                aliases[src_u] = dst_s

    return resolved, aliases


def _strip_comments_and_extract_tags(line: str) -> Tuple[str, List[str]]:
    """Strip `( ... )` and `; ...` comments while capturing comment texts."""
    comments: List[str] = []

    def _capture_paren(m: re.Match[str]) -> str:
        comments.append(m.group(1).strip())
        return " "

    no_paren = _PAREN_COMMENT_RE.sub(_capture_paren, line)
    semi_idx = no_paren.find(";")
    if semi_idx >= 0:
        comments.append(no_paren[semi_idx + 1 :].strip())
        code_part = no_paren[:semi_idx]
    else:
        code_part = no_paren
    return code_part.strip(), [c for c in comments if c]


def _parse_comment_process_tags(comments: List[str]) -> Tuple[Dict[str, Any], Optional[Tuple[str, str]]]:
    """Parse optional inline `(LASER_ON)`, `(DO_ArcStart=1)`, `(TWO_POS_CLAMP=max)` tags."""
    flags: Dict[str, Any] = {}
    two_pos: Optional[Tuple[str, str]] = None
    for raw in comments:
        upper = raw.upper()
        if "LASER_ON" in upper:
            flags["laser_on"] = True
        elif "LASER_OFF" in upper:
            flags["laser_on"] = False
        if "ARC_ON" in upper or "DO_ARCSTART=1" in upper or "DO_ARCSTART=TRUE" in upper:
            flags["DO_ArcStart"] = True
        elif "ARC_OFF" in upper or "DO_ARCSTART=0" in upper or "DO_ARCSTART=FALSE" in upper:
            flags["DO_ArcStart"] = False
        if "SPRAY_ON" in upper or "DO_FLUID_NEEDLE=1" in upper or "DO_FLUID_NEEDLE=TRUE" in upper:
            flags["DO_Fluid_Needle"] = True
            flags["DO_Atomizing_Air"] = True
        elif "SPRAY_OFF" in upper or "DO_FLUID_NEEDLE=0" in upper or "DO_FLUID_NEEDLE=FALSE" in upper:
            flags["DO_Fluid_Needle"] = False

        for kv in re.finditer(r"([A-Za-z0-9_]+)\s*=\s*([A-Za-z0-9_.-]+)", raw):
            key, val = kv.group(1), kv.group(2)
            val_l = val.lower()
            if key.upper().startswith("TWO_POS_"):
                target_name = key[8:] or "clamp"
                state = "min" if val_l in ("min", "retracted", "0", "false", "open") else "max"
                two_pos = (target_name, state)
            elif key.startswith(("DO_", "DI_")) or key in ("laser_on", "gas_ok", "piercing", "freeze_z"):
                if val_l in ("true", "1", "on"):
                    flags[key] = True
                elif val_l in ("false", "0", "off"):
                    flags[key] = False
                else:
                    try:
                        flags[key] = float(val)
                    except ValueError:
                        flags[key] = val
    return flags, two_pos


def _apply_category_m_process(
    category: str,
    m_code: int,
    p_val: Optional[float],
    io_state: Dict[str, Any],
) -> None:
    """Map standard M3/M4/M5 and M62/M63 digital outputs for M6 categories."""
    if m_code in (7,):
        io_state["coolant"] = True
        io_state["coolant_mist"] = True
    elif m_code in (8,):
        io_state["coolant"] = True
        io_state["coolant_flood"] = True
    elif m_code in (9,):
        io_state["coolant"] = False
        io_state["coolant_mist"] = False
        io_state["coolant_flood"] = False
    elif m_code in (62, 10, 21):
        if p_val is not None:
            io_state[f"DO_{int(round(p_val))}"] = True
        if category == "laser_tube":
            io_state["laser_on"] = True
            io_state.setdefault("gas_ok", True)
        elif category == "welder_3p2r":
            io_state["DO_ArcStart"] = True
            io_state.setdefault("DI_TorchCrash_OK", True)
            io_state.setdefault("DI_GasFlow_OK", True)
        elif category == "painter_3p2r":
            io_state["DO_Fluid_Needle"] = True
            io_state["DO_Atomizing_Air"] = True
            io_state.setdefault("DI_BoothFan_OK", True)
        else:
            io_state["output_on"] = True
    elif m_code in (63, 11, 22):
        if p_val is not None:
            io_state[f"DO_{int(round(p_val))}"] = False
        if category == "laser_tube":
            io_state["laser_on"] = False
        elif category == "welder_3p2r":
            io_state["DO_ArcStart"] = False
        elif category == "painter_3p2r":
            io_state["DO_Fluid_Needle"] = False
        else:
            io_state["output_on"] = False
    elif m_code in (3, 4):
        if category == "laser_tube":
            io_state["laser_on"] = True
            io_state.setdefault("gas_ok", True)
        elif category == "welder_3p2r":
            io_state["DO_ArcStart"] = True
            io_state.setdefault("DI_TorchCrash_OK", True)
            io_state.setdefault("DI_GasFlow_OK", True)
        elif category == "painter_3p2r":
            io_state["DO_Fluid_Needle"] = True
            io_state["DO_Atomizing_Air"] = True
            io_state.setdefault("DI_BoothFan_OK", True)
    elif m_code == 5:
        if category == "laser_tube":
            io_state["laser_on"] = False
        elif category == "welder_3p2r":
            io_state["DO_ArcStart"] = False
        elif category == "painter_3p2r":
            io_state["DO_Fluid_Needle"] = False


def _bounded_axis_limits(manifest: MachineManifest) -> Dict[str, Tuple[float, float]]:
    limits: Dict[str, Tuple[float, float]] = {}
    for ax, jid in manifest.axis_mapping.items():
        try:
            joint = manifest.get_joint(jid)
        except KeyError:
            continue
        if (not joint.continuous) and joint.limits is not None:
            limits[ax] = (float(joint.limits[0]), float(joint.limits[1]))
    return limits


def compute_auto_fit_g54(
    program_bbox: ProgramBBox,
    manifest: MachineManifest,
) -> Dict[str, float]:
    """Compute a clean G54 offset centering overflowing programmed axes inside manifest limits."""
    axis_limits = _bounded_axis_limits(manifest)
    suggested: Dict[str, float] = {}
    for ax in sorted(set(program_bbox.min_axes.keys()) & set(axis_limits.keys())):
        lo, hi = axis_limits[ax]
        p_min = float(program_bbox.min_axes[ax])
        p_max = float(program_bbox.max_axes[ax])
        if p_min < lo - 1e-6 or p_max > hi + 1e-6:
            lim_mid = 0.5 * (lo + hi)
            prog_mid = 0.5 * (p_min + p_max)
            suggested[ax] = round(lim_mid - prog_mid, 6)
        else:
            suggested[ax] = 0.0
    return suggested


def compute_touch_off_g54(
    doc: MachineStepsDocument,
    program_bbox: ProgramBBox,
    manifest: MachineManifest,
    *,
    tool_solid: Optional[LinkSolid] = None,
    workpiece_solid: Optional[LinkSolid] = None,
    workpiece_stickout_mm: float = 35.0,
) -> Dict[str, float]:
    """Compute exact 3D FK G54 offset aligning active cutting passes with the workpiece tip."""
    lin_axes = [ax for ax in ("X", "Y", "Z") if ax in manifest.axis_mapping]
    if not lin_axes or "workpiece" not in manifest.mounts:
        return compute_auto_fit_g54(program_bbox, manifest)

    # 1. Extract raw program cutting envelope vs G0 rapid clearance envelope
    active_g54 = doc.wcs_offsets.get("G54", {})
    cut_min: Dict[str, float] = {}
    cut_max: Dict[str, float] = {}
    rapid_vals: Dict[str, List[float]] = {ax: [] for ax in lin_axes}
    cut_vals: Dict[str, List[float]] = {ax: [] for ax in lin_axes}
    for step in doc.steps:
        for act in step.actions:
            if act.type == "linear_rapid" and act.target_axes:
                for ax in lin_axes:
                    if ax in act.target_axes:
                        rapid_vals[ax].append(
                            float(act.target_axes[ax]) - float(active_g54.get(ax, 0.0))
                        )
            elif step.spindle_on and act.type in ("linear_cut", "arc_cut"):
                if act.target_axes:
                    for ax in lin_axes:
                        if ax not in act.target_axes:
                            continue
                        raw_val = float(act.target_axes[ax]) - float(active_g54.get(ax, 0.0))
                        cut_min[ax] = min(cut_min.get(ax, raw_val), raw_val)
                        cut_max[ax] = max(cut_max.get(ax, raw_val), raw_val)
                        cut_vals[ax].append(raw_val)

    if not cut_min:
        cut_min = dict(program_bbox.min_axes)
        cut_max = dict(program_bbox.max_axes)
    if not cut_min:
        return {ax: 0.0 for ax in lin_axes}

    # 2. Resolve FK Jacobian d(p_tool - p_work)/dq and identify primary plunge direction
    solver = KinematicTreeSolver(manifest)
    home = home_axes_for_manifest(manifest)
    q0 = {ax: (0.0 if ax in lin_axes else float(home.get(ax, 0.0))) for ax in manifest.axis_mapping}
    st0 = solver.solve(q0, enforce_limits=False)

    t_work0 = st0.mount_poses.get("workpiece")
    if t_work0 is None:
        return compute_auto_fit_g54(program_bbox, manifest)

    z_tip_local = (
        float(workpiece_solid.local_bounds[1][2])
        if workpiece_solid is not None
        else float(workpiece_stickout_mm)
    )
    tip_local = np.array([0.0, 0.0, z_tip_local], dtype=np.float64)
    work_z_world = t_work0[:3, :3] @ np.array([0.0, 0.0, 1.0], dtype=np.float64)

    tool_link_id: Optional[str] = None
    if manifest.machine_category == "grinder" and any(l.id == "grinding_wheel" for l in manifest.links):
        tool_link_id = "grinding_wheel"
    else:
        for mk in ("active_tool", "tool"):
            if mk in manifest.mounts:
                tool_link_id = manifest.mounts[mk].parent_link
                break

    t_tool0: Optional[np.ndarray] = None
    if tool_link_id is not None and tool_link_id in st0.link_poses:
        t_tool0 = st0.link_poses[tool_link_id]
    elif "active_tool" in st0.mount_poses:
        t_tool0 = st0.mount_poses["active_tool"]
    if t_tool0 is None:
        return compute_auto_fit_g54(program_bbox, manifest)

    def _origin_gap_at(q_axes: Mapping[str, float]) -> np.ndarray:
        st = solver.solve(q_axes, enforce_limits=False)
        tw = st.mount_poses["workpiece"]
        tt = (
            st.link_poses[tool_link_id]
            if (tool_link_id and tool_link_id in st.link_poses)
            else st.mount_poses["active_tool"]
        )
        return tt[:3, 3] - tw[:3, 3]

    og0 = _origin_gap_at(q0)
    jac = np.zeros((3, len(lin_axes)), dtype=np.float64)
    for col_i, ax in enumerate(lin_axes):
        q_pert = dict(q0)
        q_pert[ax] = float(q0[ax]) + 1.0
        jac[:, col_i] = _origin_gap_at(q_pert) - og0

    up_vec = (
        np.array([0.0, 1.0, 0.0], dtype=np.float64)
        if manifest.world_up == "+Y"
        else np.array([0.0, 0.0, 1.0], dtype=np.float64)
    )
    home_st = solver.solve(home, enforce_limits=False)
    home_t_work = home_st.mount_poses.get("workpiece", t_work0)
    home_t_tool = (
        home_st.link_poses[tool_link_id]
        if (tool_link_id is not None and tool_link_id in home_st.link_poses)
        else home_st.mount_poses.get("active_tool", t_tool0)
    )
    overhead_spindle = float(np.dot(home_t_tool[:3, 3] - home_t_work[:3, 3], up_vec)) > 25.0

    # Detect dedicated G0 safe-clearance -> G1 plunge axis (where G0 rapid plane lies outside cut range)
    plunge_col: Optional[int] = None
    plunge_sign: float = 0.0
    plunge_safe_prog: float = 0.0
    for col_i, ax in enumerate(lin_axes):
        r_list = rapid_vals.get(ax, [])
        c_lo = float(cut_min.get(ax, 0.0))
        c_hi = float(cut_max.get(ax, c_lo))
        if not r_list:
            continue
        r_med = float(np.median(r_list))
        cand_sign = 0.0
        cand_safe = 0.0
        if r_med < c_lo - 1.0 and max(r_list) <= c_lo + 1e-3:
            cand_sign = 1.0  # q increases from G0 safe -> G1 cut
            cand_safe = max(r_list)
        elif r_med > c_hi + 1.0 and min(r_list) >= c_hi - 1e-3:
            cand_sign = -1.0  # q decreases from G0 safe -> G1 cut
            cand_safe = min(r_list)
        if cand_sign == 0.0:
            continue
        cand_vec = cand_sign * jac[:, col_i]
        cand_norm = float(np.linalg.norm(cand_vec))
        if cand_norm <= 1e-9:
            continue
        # Never place an overhead spindle head underneath the workpiece/table to plunge upward (+up_vec)
        if overhead_spindle and float(np.dot(cand_vec / cand_norm, up_vec)) > 0.5:
            continue
        plunge_col = col_i
        plunge_sign = cand_sign
        plunge_safe_prog = cand_safe
        break

    if plunge_col is not None:
        v_plunge_world = plunge_sign * jac[:, plunge_col]
    else:
        v_plunge_world = -work_z_world
    vn = float(np.linalg.norm(v_plunge_world))
    dir_pref = (v_plunge_world / vn) if vn > 1e-9 else -work_z_world

    # Supporting-hyperplane contact point on the tool along `dir_pref`
    # (bias slightly toward `-up_vec` and `-work_z_world` to pick the active lower-front rim edge on flat wheels)
    rim_search_dir = dir_pref - 0.05 * work_z_world - (0.12 * up_vec if overhead_spindle else 0.0)
    rim_local = np.zeros(3, dtype=np.float64)
    resolved_tool = tool_solid
    if resolved_tool is None and tool_link_id is not None:
        try:
            link_spec = manifest.get_link(tool_link_id)
            if link_spec.geometry.type != "mesh":
                resolved_tool = build_link_solid(link_spec)
        except Exception:
            resolved_tool = None
    if resolved_tool is not None and len(resolved_tool.trimesh.vertices) > 0:
        verts_w = resolved_tool.trimesh.vertices @ t_tool0[:3, :3].T + t_tool0[:3, 3]
        best_v = int(np.argmax(verts_w @ rim_search_dir))
        rim_local = np.asarray(resolved_tool.trimesh.vertices[best_v], dtype=np.float64)

    # Matching tip surface point on the workpiece facing `-dir_pref`
    wp_target_local = tip_local.copy()
    if workpiece_solid is not None and len(workpiece_solid.trimesh.vertices) > 0:
        wp_v = workpiece_solid.trimesh.vertices
        tip_band = wp_v[wp_v[:, 2] >= z_tip_local - 2.0]
        if len(tip_band) > 0:
            tip_w = tip_band @ t_work0[:3, :3].T + t_work0[:3, 3]
            best_wp = int(np.argmin(tip_w @ dir_pref))
            wp_target_local = np.asarray(tip_band[best_wp], dtype=np.float64)

    p_rim0 = t_tool0[:3, :3] @ rim_local + t_tool0[:3, 3]
    p_wp0 = t_work0[:3, :3] @ wp_target_local + t_work0[:3, 3]
    gap0 = p_rim0 - p_wp0

    # At cut extremum: rim penetrates 1.2 mm along dir_pref (unless plunge_col sets safe clearance directly)
    desired_gap = 1.2 * dir_pref
    q_sol, *_ = np.linalg.lstsq(jac, desired_gap - gap0, rcond=None)

    out_g54: Dict[str, float] = {}
    for col_i, ax in enumerate(lin_axes):
        q_touch = float(q_sol[col_i])
        c_lo = float(cut_min.get(ax, 0.0))
        c_hi = float(cut_max.get(ax, c_lo))
        if col_i == plunge_col:
            # Set G0 safe plane 2.0 mm clear outside workpiece surface so all G0 rapids are collision-free,
            # while G1 plunge advances cleanly into the workpiece!
            q_safe = q_touch - plunge_sign * 3.2
            off = q_safe - plunge_safe_prog
        else:
            axial_coupling = float(np.dot(jac[:, col_i], -work_z_world))
            if abs(axial_coupling) > 0.6:
                prog_ref = c_hi if axial_coupling > 0.0 else c_lo
            else:
                prog_ref = 0.5 * (c_lo + c_hi)
            off = q_touch - prog_ref
        out_g54[ax] = round(float(off), 4)
    return out_g54


def _normalize_wcs_offsets(
    wcs_offsets: Optional[Mapping[str, Mapping[str, float]]],
) -> Dict[str, Dict[str, float]]:
    out: Dict[str, Dict[str, float]] = {
        "G54": {"X": 0.0, "Y": 0.0, "Z": 0.0},
    }
    if wcs_offsets:
        for wcs_name, axes_map in wcs_offsets.items():
            key = str(wcs_name).strip().upper()
            out[key] = {str(ax): float(val) for ax, val in axes_map.items()}
    return out


def _arc_axis_extrema_check(
    start_axes: Mapping[str, float],
    target_axes: Mapping[str, float],
    plane: ArcPlane,
    direction: ArcDirection,
    center_offset: Optional[Mapping[str, float]],
    radius_mm: Optional[float],
) -> Dict[str, Tuple[float, float]]:
    """Return min/max bounds `(min_val, max_val)` along arc plane axes across the arc."""
    u_ax, v_ax, _w_ax, cu, cv, r_start, r_end, theta0, dtheta = resolve_arc_geometry(
        start_axes,
        target_axes,
        plane=plane,
        direction=direction,
        center_offset=center_offset,
        radius_mm=radius_mm,
    )
    n_samples = max(16, int(math.ceil(math.degrees(abs(dtheta)) / 5.0)))
    u_vals: List[float] = []
    v_vals: List[float] = []
    for k in range(n_samples + 1):
        frac = k / n_samples
        th = theta0 + frac * dtheta
        r = r_start + frac * (r_end - r_start)
        u_vals.append(cu + r * math.cos(th))
        v_vals.append(cv + r * math.sin(th))
    return {
        u_ax: (min(u_vals), max(u_vals)),
        v_ax: (min(v_vals), max(v_vals)),
    }


def _parse_gcode_core(
    text: str,
    manifest: MachineManifest,
    *,
    program_name: str,
    resolved_dialect: ResolvedDialect,
    aliases: Dict[str, str],
    wcs_offsets: Dict[str, Dict[str, float]],
    tooling_pockets: Optional[Mapping[str, str]],
    initial_pocket: Optional[str],
) -> Tuple[MachineStepsDocument, ProgramBBox, List[SoftLimitWarning]]:
    raw_lines = text.splitlines()
    machine_home = home_axes_for_manifest(manifest)
    axis_limits = _bounded_axis_limits(manifest)
    rotary_axes = {"A", "B", "C", "R", "T"}
    for ax, jid in manifest.axis_mapping.items():
        try:
            if manifest.get_joint(jid).type == "revolute":
                rotary_axes.add(ax)
        except KeyError:
            pass

    prog_axes: Dict[str, float] = dict(machine_home)
    machine_axes: Dict[str, float] = dict(machine_home)
    bbox_min: Dict[str, float] = {}
    bbox_max: Dict[str, float] = {}

    def _record_bbox_point(ax_name: str, val: float) -> None:
        if abs(val) < 1e-12:
            val = 0.0
        if ax_name not in bbox_min or val < bbox_min[ax_name]:
            bbox_min[ax_name] = val
        if ax_name not in bbox_max or val > bbox_max[ax_name]:
            bbox_max[ax_name] = val

    units_mode: Literal["G20", "G21"] = "G21"
    distance_mode: Literal["G90", "G91"] = "G90"
    feed_mode: FeedMode = "G94"
    feed_value: float = 0.0
    plane: ArcPlane = "G17"
    active_wcs: str = "G54"
    motion_mode: str = "G0"
    spindle_on: bool = False
    spindle_rpm: float = 0.0
    active_pocket: Optional[str] = initial_pocket
    pending_pocket: Optional[str] = initial_pocket
    active_tool_id: Optional[str] = (
        tooling_pockets.get(initial_pocket) if (tooling_pockets and initial_pocket) else None
    )
    io_state: Dict[str, Any] = {}

    steps: List[MachineStep] = []
    warnings: List[SoftLimitWarning] = []
    seen_warnings: Set[Tuple[int, str]] = set()
    step_counter = 1

    def _check_limits(line_no: int, target_machine: Mapping[str, float], touched_axes: Set[str]) -> None:
        for ax in sorted(touched_axes):
            if ax not in axis_limits:
                continue
            lo, hi = axis_limits[ax]
            val = float(target_machine[ax])
            if val < lo - 1e-6 or val > hi + 1e-6:
                if (line_no, ax) not in seen_warnings:
                    seen_warnings.add((line_no, ax))
                    warnings.append(
                        SoftLimitWarning(
                            line_number=line_no,
                            axis=ax,
                            value=round(val, 4),
                            limit_min=lo,
                            limit_max=hi,
                            message=(
                                f"Line {line_no}: axis '{ax}'={val:.3f} exceeds limits [{lo:.1f}, {hi:.1f}]"
                            ),
                        )
                    )

    for line_no, raw_line in enumerate(raw_lines, start=1):
        code_part, comments = _strip_comments_and_extract_tags(raw_line)
        tag_flags, tag_two_pos = _parse_comment_process_tags(comments)

        if not code_part or code_part in ("%", "/") or code_part.startswith(("O", "o")):
            if not tag_flags and tag_two_pos is None:
                continue

        raw_words = _WORD_RE.findall(code_part)
        # Strip leading N<int> block number while keeping 1-based line_no and raw_line
        words: List[Tuple[str, float, str]] = []
        for idx_w, (letter_raw, num_str) in enumerate(raw_words):
            letter = letter_raw.upper()
            if idx_w == 0 and letter == "N":
                continue
            words.append((letter, float(num_str), num_str))

        if not words and not tag_flags and tag_two_pos is None:
            continue

        actions: List[StepAction] = []
        g_codes: List[float] = []
        m_codes: List[int] = []
        coord_words: Dict[str, float] = {}
        ijk_words: Dict[str, float] = {}
        r_word: Optional[float] = None
        p_word: Optional[float] = None
        p_raw: Optional[str] = None
        f_word: Optional[float] = None
        s_word: Optional[float] = None
        t_word: Optional[int] = None
        non_modal_g53 = False

        # Pre-scan M6 / G-motion words so T and R are disambiguated cleanly
        has_m6 = any(
            letter.upper() == "M" and int(round(float(num_str))) == 6
            for idx_w, (letter, num_str) in enumerate(raw_words)
            if not (idx_w == 0 and letter.upper() == "N")
        )
        line_g_vals = [
            round(float(num_str), 2)
            for idx_w, (letter, num_str) in enumerate(raw_words)
            if not (idx_w == 0 and letter.upper() == "N") and letter.upper() == "G"
        ]
        line_is_arc = any(g in (2.0, 3.0) for g in line_g_vals) or (
            not any(g in (0.0, 1.0, 4.0, 28.0, 31.0, 38.2, 38.3) for g in line_g_vals)
            and motion_mode in ("G2", "G3")
        )

        for letter, val, raw_num in words:
            if letter == "G":
                g_codes.append(val)
            elif letter == "M":
                m_codes.append(int(round(val)))
            elif letter == "I" or letter == "J" or letter == "K":
                ijk_words[letter] = val
            elif letter == "R" and (line_is_arc or "R" not in manifest.axis_mapping):
                r_word = val
            elif letter == "T" and (has_m6 or "T" not in manifest.axis_mapping):
                t_word = int(round(val))
            elif letter in _ALL_COORD_LETTERS:
                mapped = aliases.get(letter, letter)
                coord_words[mapped] = val
            elif letter == "P":
                p_word = val
                p_raw = raw_num
            elif letter == "F":
                f_word = val
            elif letter == "S":
                s_word = val
            elif letter == "T":
                t_word = int(round(val))

        # 1. Modal G-codes
        explicit_motion: Optional[str] = None
        for g in g_codes:
            g_round = round(g, 2)
            if abs(g_round - 20.0) < 1e-4:
                units_mode = "G20"
            elif abs(g_round - 21.0) < 1e-4:
                units_mode = "G21"
            elif abs(g_round - 90.0) < 1e-4:
                distance_mode = "G90"
            elif abs(g_round - 91.0) < 1e-4:
                distance_mode = "G91"
            elif abs(g_round - 93.0) < 1e-4:
                feed_mode = "G93"
            elif abs(g_round - 94.0) < 1e-4:
                feed_mode = "G94"
            elif abs(g_round - 95.0) < 1e-4:
                feed_mode = "G95"
            elif abs(g_round - 17.0) < 1e-4:
                plane = "G17"
            elif abs(g_round - 18.0) < 1e-4:
                plane = "G18"
            elif abs(g_round - 19.0) < 1e-4:
                plane = "G19"
            elif 54 <= round(g_round) <= 59 and abs(g_round - round(g_round)) < 1e-4:
                active_wcs = f"G{int(round(g_round))}"
            elif abs(g_round - 53.0) < 1e-4:
                non_modal_g53 = True
            elif abs(g_round - 140.0) < 1e-4:
                io_state["gantry_sync_locked"] = True
                actions.append(StepAction(type="gantry_sync", locked=True, mode="G140"))
            elif abs(g_round - 141.0) < 1e-4:
                io_state["gantry_sync_locked"] = False
                actions.append(StepAction(type="gantry_sync", locked=False, mode="G141"))
            elif abs(g_round - 0.0) < 1e-4:
                motion_mode = "G0"
                explicit_motion = "G0"
            elif abs(g_round - 1.0) < 1e-4:
                motion_mode = "G1"
                explicit_motion = "G1"
            elif abs(g_round - 2.0) < 1e-4:
                motion_mode = "G2"
                explicit_motion = "G2"
            elif abs(g_round - 3.0) < 1e-4:
                motion_mode = "G3"
                explicit_motion = "G3"
            elif abs(g_round - 4.0) < 1e-4:
                explicit_motion = "G4"
            elif abs(g_round - 28.0) < 1e-4:
                explicit_motion = "G28"
            elif abs(g_round - 38.2) < 1e-4 or abs(g_round - 38.3) < 1e-4 or abs(g_round - 31.0) < 1e-4:
                explicit_motion = "G38.2"

        unit_scale = 25.4 if units_mode == "G20" else 1.0

        # 2. Spindle speed / Feed updates
        if s_word is not None:
            spindle_rpm = float(s_word)
        if f_word is not None:
            feed_value = float(f_word)

        # 3. Tool selection & M-codes
        if t_word is not None:
            pending_pocket = f"T{t_word}"
        for m in m_codes:
            if m == 6:
                active_pocket = pending_pocket or active_pocket or "T1"
                active_tool_id = (
                    tooling_pockets.get(active_pocket) if tooling_pockets else None
                )
                actions.append(
                    StepAction(
                        type="load_tool",
                        pocket_id=active_pocket,
                        tool_id=active_tool_id,
                    )
                )
            elif m in (3, 4):
                spindle_on = True
                spindle_dir: Literal["CW", "CCW"] = "CW" if m == 3 else "CCW"
                actions.append(
                    StepAction(
                        type="spindle_state",
                        spindle_on=True,
                        spindle_dir=spindle_dir,
                        spindle_rpm=spindle_rpm,
                    )
                )
                _apply_category_m_process(manifest.machine_category, m, p_word, io_state)
                if manifest.machine_category in _M6_PROCESS_CATEGORIES:
                    actions.append(StepAction(type="process_io", io_flags=dict(io_state)))
            elif m == 5:
                spindle_on = False
                actions.append(
                    StepAction(
                        type="spindle_state",
                        spindle_on=False,
                        spindle_dir="OFF",
                        spindle_rpm=0.0,
                    )
                )
                _apply_category_m_process(manifest.machine_category, m, p_word, io_state)
                if manifest.machine_category in _M6_PROCESS_CATEGORIES:
                    actions.append(StepAction(type="process_io", io_flags=dict(io_state)))
            elif m in (7, 8, 9, 10, 11, 21, 22, 62, 63):
                _apply_category_m_process(manifest.machine_category, m, p_word, io_state)
                actions.append(StepAction(type="process_io", io_flags=dict(io_state)))
            elif m in (2, 30):
                spindle_on = False

        if tag_flags:
            io_state.update(tag_flags)
            actions.append(StepAction(type="process_io", io_flags=dict(tag_flags)))
        if tag_two_pos is not None:
            actions.append(
                StepAction(
                    type="two_pos_link",
                    link_id=tag_two_pos[0],
                    state=tag_two_pos[1],  # type: ignore[arg-type]
                )
            )

        # 4. Motion / Dwell / Probe action
        duration_s = 0.0
        has_motion_coords = bool(coord_words)
        has_arc_spec = bool(ijk_words) or (r_word is not None)
        active_motion = explicit_motion
        if active_motion is None:
            if has_motion_coords or (motion_mode in ("G2", "G3") and bool(ijk_words)):
                active_motion = motion_mode

        if active_motion == "G4":
            dwell_s = 0.0
            if "X" in coord_words:
                dwell_s = max(0.0, float(coord_words["X"]))
            elif p_word is not None:
                # Fanuc ms convention for large integer P>=50 vs LinuxCNC seconds
                if p_raw is not None and "." not in p_raw and p_word >= 50.0:
                    dwell_s = float(p_word) / 1000.0
                else:
                    dwell_s = max(0.0, float(p_word))
            duration_s = dwell_s
            actions.append(StepAction(type="dwell", dwell_s=dwell_s))

        elif active_motion == "G28":
            start_machine = dict(machine_axes)
            target_machine = dict(machine_home)
            touched = set(target_machine.keys())
            for ax, val in target_machine.items():
                _record_bbox_point(ax, val)
            actions.append(
                StepAction(
                    type="linear_rapid",
                    start_axes=start_machine,
                    target_axes=target_machine,
                )
            )
            _check_limits(line_no, target_machine, touched)
            machine_axes = target_machine
            prog_axes = dict(target_machine)

        elif active_motion in ("G0", "G1", "G2", "G3", "G38.2") and (
            has_motion_coords or (active_motion in ("G2", "G3") and has_arc_spec)
        ):
            wcs = {} if non_modal_g53 else wcs_offsets.get(active_wcs, {})
            start_machine = dict(machine_axes)
            target_prog = dict(prog_axes)
            target_machine = dict(machine_axes)
            touched: Set[str] = set()

            for ax, raw_val in coord_words.items():
                scaled = raw_val if ax in rotary_axes else raw_val * unit_scale
                if distance_mode == "G90":
                    target_prog[ax] = scaled
                    target_machine[ax] = scaled + (0.0 if non_modal_g53 else float(wcs.get(ax, 0.0)))
                else:
                    target_prog[ax] = target_prog.get(ax, 0.0) + scaled
                    target_machine[ax] = target_machine.get(ax, 0.0) + scaled
                if not non_modal_g53:
                    _record_bbox_point(ax, target_prog[ax])
                else:
                    _record_bbox_point(ax, target_machine[ax])
                touched.add(ax)

            # Compute linear & angular travel for physical duration
            lin_sq = 0.0
            rot_max = 0.0
            for ax in set(start_machine.keys()) | set(target_machine.keys()):
                delta = float(target_machine.get(ax, 0.0)) - float(start_machine.get(ax, 0.0))
                if ax in rotary_axes:
                    rot_max = max(rot_max, abs(delta))
                else:
                    lin_sq += delta * delta
            lin_dist = math.sqrt(lin_sq)

            if active_motion in ("G2", "G3"):
                direction: ArcDirection = "CW" if active_motion == "G2" else "CCW"
                scaled_ijk = {k: v * unit_scale for k, v in ijk_words.items()} if ijk_words else None
                scaled_r = (r_word * unit_scale) if r_word is not None else None
                u_ax, v_ax, w_ax, cu, cv, r_s, r_e, _th0, dtheta = resolve_arc_geometry(
                    start_machine,
                    target_machine,
                    plane=plane,
                    direction=direction,
                    center_offset=scaled_ijk,
                    radius_mm=scaled_r,
                )
                dw = float(target_machine.get(w_ax, 0.0)) - float(start_machine.get(w_ax, 0.0))
                arc_dist = math.hypot(0.5 * (r_s + r_e) * abs(dtheta), dw)
                if feed_mode == "G93":
                    duration_s = 60.0 / max(feed_value, 1e-6) if feed_value > 0.0 else 0.0
                elif feed_mode == "G95":
                    v_mm_min = max(feed_value * unit_scale, 1e-6) * max(abs(spindle_rpm), 1.0)
                    duration_s = 60.0 * arc_dist / v_mm_min
                else:
                    f_mm_min = max(feed_value * unit_scale, 1e-6) if feed_value > 0.0 else 200.0
                    duration_s = 60.0 * arc_dist / f_mm_min

                extrema = _arc_axis_extrema_check(
                    start_machine,
                    target_machine,
                    plane,
                    direction,
                    scaled_ijk,
                    scaled_r,
                )
                for ex_ax, (ex_min, ex_max) in extrema.items():
                    w_off = 0.0 if non_modal_g53 else float(wcs.get(ex_ax, 0.0))
                    _record_bbox_point(ex_ax, ex_min - w_off)
                    _record_bbox_point(ex_ax, ex_max - w_off)
                    if ex_ax in axis_limits:
                        lo, hi = axis_limits[ex_ax]
                        if ex_min < lo - 1e-6:
                            _check_limits(line_no, {ex_ax: ex_min}, {ex_ax})
                        if ex_max > hi + 1e-6:
                            _check_limits(line_no, {ex_ax: ex_max}, {ex_ax})

                actions.append(
                    StepAction(
                        type="arc_cut",
                        start_axes=start_machine,
                        target_axes=target_machine,
                        plane=plane,
                        direction=direction,
                        center_offset=scaled_ijk,
                        radius_mm=scaled_r,
                    )
                )
                _check_limits(line_no, target_machine, touched)
            else:
                if active_motion == "G0":
                    action_type: Literal["linear_rapid", "linear_cut", "probe_latch"] = "linear_rapid"
                    if lin_dist > 1e-9:
                        duration_s = max(0.05, 60.0 * lin_dist / 6000.0)
                    elif rot_max > 1e-9:
                        duration_s = max(0.05, 60.0 * rot_max / 7200.0)
                elif active_motion == "G38.2":
                    action_type = "probe_latch"
                    if lin_dist > 1e-9:
                        f_mm_min = max(feed_value * unit_scale, 1e-6) if feed_value > 0.0 else 50.0
                        duration_s = 60.0 * lin_dist / f_mm_min
                    elif rot_max > 1e-9:
                        f_deg_min = max(feed_value, 1e-6) if feed_value > 0.0 else 180.0
                        duration_s = 60.0 * rot_max / f_deg_min
                    else:
                        duration_s = 0.0
                else:
                    action_type = "linear_cut"
                    if feed_mode == "G93":
                        duration_s = 60.0 / max(feed_value, 1e-6) if feed_value > 0.0 else 0.0
                    elif feed_mode == "G95":
                        v_mm_min = max(feed_value * unit_scale, 1e-6) * max(abs(spindle_rpm), 1.0)
                        ds = lin_dist if lin_dist > 1e-9 else rot_max
                        duration_s = 60.0 * ds / v_mm_min if ds > 1e-9 else 0.0
                    else:
                        if lin_dist > 1e-9:
                            f_mm_min = max(feed_value * unit_scale, 1e-6) if feed_value > 0.0 else 200.0
                            duration_s = 60.0 * lin_dist / f_mm_min
                        elif rot_max > 1e-9:
                            f_deg_min = max(feed_value, 1e-6) if feed_value > 0.0 else 360.0
                            duration_s = 60.0 * rot_max / f_deg_min

                actions.append(
                    StepAction(
                        type=action_type,
                        start_axes=start_machine,
                        target_axes=target_machine,
                    )
                )
                _check_limits(line_no, target_machine, touched)

            prog_axes = target_prog
            machine_axes = target_machine

        if actions:
            steps.append(
                MachineStep(
                    step_id=step_counter,
                    source_line=line_no,
                    source_text=raw_line,
                    feed_mode=feed_mode,
                    feed_value=float(feed_value),
                    duration_s=float(duration_s),
                    spindle_on=spindle_on,
                    spindle_rpm=float(spindle_rpm),
                    active_pocket=active_pocket,
                    active_tool_id=active_tool_id,
                    process_io=dict(io_state),
                    actions=actions,
                )
            )
            step_counter += 1

    bbox = ProgramBBox(
        min_axes={k: round(v, 6) for k, v in sorted(bbox_min.items())},
        max_axes={k: round(v, 6) for k, v in sorted(bbox_max.items())},
    )
    doc = MachineStepsDocument(
        machine_id=manifest.machine_id,
        program_name=program_name,
        dialect=resolved_dialect,
        units="inch" if units_mode == "G20" else "mm",
        initial_axes=machine_home,
        wcs_offsets=wcs_offsets,
        applied_axis_aliases=aliases,
        source_lines=raw_lines,
        steps=steps,
    )
    return doc, bbox, warnings


def compile_gcode_to_frames(
    gcode_text: Union[str, bytes],
    manifest: MachineManifest,
    *,
    program_name: str = "program.nc",
    dialect: GcodeDialect = "auto",
    wcs_offsets: Optional[Mapping[str, Mapping[str, float]]] = None,
    axis_alias_map: Optional[Mapping[str, str]] = None,
    auto_fit_wcs: bool = False,
    touch_off_workpiece_tip: bool = False,
    max_steps_per_block: int = 30,
    tooling_pockets: Optional[Mapping[str, str]] = None,
    initial_pocket: Optional[str] = None,
    tool_solid: Optional[LinkSolid] = None,
    workpiece_solid: Optional[LinkSolid] = None,
) -> Tuple[GcodeCompileResult, List[FrameRecord]]:
    """Compile ISO/G-code into `GcodeCompileResult` + discretized `FrameRecord` list."""
    text = decode_gcode_bytes(gcode_text) if isinstance(gcode_text, (bytes, bytearray)) else str(gcode_text)
    resolved_dialect, aliases = _resolve_dialect_and_aliases(manifest, dialect, axis_alias_map)
    normalized_wcs = _normalize_wcs_offsets(wcs_offsets)

    doc, bbox, warnings = _parse_gcode_core(
        text,
        manifest,
        program_name=program_name,
        resolved_dialect=resolved_dialect,
        aliases=aliases,
        wcs_offsets=normalized_wcs,
        tooling_pockets=tooling_pockets,
        initial_pocket=initial_pocket,
    )
    suggested_g54 = compute_auto_fit_g54(bbox, manifest)
    suggested_touch_off = compute_touch_off_g54(
        doc,
        bbox,
        manifest,
        tool_solid=tool_solid,
        workpiece_solid=workpiece_solid,
    )

    if touch_off_workpiece_tip or auto_fit_wcs:
        chosen_offsets = suggested_touch_off if touch_off_workpiece_tip else suggested_g54
        normalized_wcs = dict(normalized_wcs)
        merged_g54 = dict(normalized_wcs.get("G54", {}))
        for ax, offset_val in chosen_offsets.items():
            merged_g54[ax] = float(offset_val)
        normalized_wcs["G54"] = merged_g54
        doc, bbox, warnings = _parse_gcode_core(
            text,
            manifest,
            program_name=program_name,
            resolved_dialect=resolved_dialect,
            aliases=aliases,
            wcs_offsets=normalized_wcs,
            tooling_pockets=tooling_pockets,
            initial_pocket=initial_pocket,
        )

    frames, line_entries = compile_msteps_to_frames(
        doc,
        manifest,
        max_steps_per_block=max_steps_per_block,
    )
    est_duration = sum(float(step.duration_s) for step in doc.steps)

    result = GcodeCompileResult(
        machine_id=manifest.machine_id,
        program_name=program_name,
        resolved_dialect=resolved_dialect,
        applied_axis_aliases=aliases,
        applied_wcs_offsets=normalized_wcs,
        suggested_auto_fit_g54=suggested_g54,
        suggested_touch_off_g54=suggested_touch_off,
        program_bbox=bbox,
        total_lines=len(doc.source_lines or ()),
        total_steps=len(doc.steps),
        total_frames=len(frames),
        estimated_duration_s=round(est_duration, 4),
        soft_limit_warnings=warnings,
        lines=line_entries,
        msteps_doc=doc,
    )
    return result, frames


def compile_gcode_to_msteps(
    gcode_text: Union[str, bytes],
    manifest: MachineManifest,
    *,
    program_name: str = "program.nc",
    dialect: GcodeDialect = "auto",
    wcs_offsets: Optional[Mapping[str, Mapping[str, float]]] = None,
    axis_alias_map: Optional[Mapping[str, str]] = None,
    auto_fit_wcs: bool = False,
    touch_off_workpiece_tip: bool = False,
    max_steps_per_block: int = 30,
    tooling_pockets: Optional[Mapping[str, str]] = None,
    initial_pocket: Optional[str] = None,
    tool_solid: Optional[LinkSolid] = None,
    workpiece_solid: Optional[LinkSolid] = None,
) -> GcodeCompileResult:
    """Compile ISO/G-code into `GcodeCompileResult` (with `MachineStepsDocument` & line map)."""
    result, _frames = compile_gcode_to_frames(
        gcode_text,
        manifest,
        program_name=program_name,
        dialect=dialect,
        wcs_offsets=wcs_offsets,
        axis_alias_map=axis_alias_map,
        auto_fit_wcs=auto_fit_wcs,
        touch_off_workpiece_tip=touch_off_workpiece_tip,
        max_steps_per_block=max_steps_per_block,
        tooling_pockets=tooling_pockets,
        initial_pocket=initial_pocket,
        tool_solid=tool_solid,
        workpiece_solid=workpiece_solid,
    )
    return result
