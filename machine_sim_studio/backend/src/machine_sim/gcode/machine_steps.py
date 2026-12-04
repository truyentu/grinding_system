"""Neutral `MachineSteps` intermediate representation and frame discretizer (M8)."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Literal, Mapping, Optional, Tuple

from pydantic import BaseModel, ConfigDict, Field

from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.virtual_sensors import _interpolate_axes
from machine_sim.drivers.trajectory_player import FrameRecord, home_axes_for_manifest

StepActionType = Literal[
    "linear_rapid",
    "linear_cut",
    "arc_cut",
    "dwell",
    "probe_latch",
    "load_tool",
    "spindle_state",
    "process_io",
    "two_pos_link",
    "gantry_sync",
]
FeedMode = Literal["G93", "G94", "G95"]
ArcPlane = Literal["G17", "G18", "G19"]
ArcDirection = Literal["CW", "CCW"]

_PLANE_SPEC: Dict[str, Tuple[str, str, str, str, str]] = {
    # plane -> (u_axis, v_axis, helical_axis, offset_u_key, offset_v_key)
    "G17": ("X", "Y", "Z", "I", "J"),
    "G18": ("Z", "X", "Y", "K", "I"),
    "G19": ("Y", "Z", "X", "J", "K"),
}


class StepAction(BaseModel):
    """Single atomic operation inside a `MachineStep`."""

    model_config = ConfigDict(extra="allow")

    type: StepActionType
    start_axes: Optional[Dict[str, float]] = None
    target_axes: Optional[Dict[str, float]] = None
    plane: Optional[ArcPlane] = None
    direction: Optional[ArcDirection] = None
    center_offset: Optional[Dict[str, float]] = None
    radius_mm: Optional[float] = None
    dwell_s: Optional[float] = None
    sensor_id: Optional[str] = None
    pocket_id: Optional[str] = None
    tool_id: Optional[str] = None
    spindle_on: Optional[bool] = None
    spindle_dir: Optional[Literal["CW", "CCW", "OFF"]] = None
    spindle_rpm: Optional[float] = None
    io_flags: Optional[Dict[str, Any]] = None
    link_id: Optional[str] = None
    joint_id: Optional[str] = None
    axis_name: Optional[str] = None
    state: Optional[Literal["min", "max", "retracted", "extended"]] = None
    target_value: Optional[float] = None
    locked: Optional[bool] = None
    mode: Optional[str] = None


class MachineStep(BaseModel):
    """Neutral multi-dialect NC step corresponding to one source block."""

    model_config = ConfigDict(extra="allow")

    step_id: int
    source_line: int
    source_text: str
    feed_mode: FeedMode = "G94"
    feed_value: float = 0.0
    duration_s: float = 0.0
    spindle_on: bool = False
    spindle_rpm: float = 0.0
    active_pocket: Optional[str] = None
    active_tool_id: Optional[str] = None
    process_io: Dict[str, Any] = Field(default_factory=dict)
    actions: List[StepAction] = Field(default_factory=list)


class GcodeLineMapEntry(BaseModel):
    """Mapping from 1-based G-code source line to compiled `TrajectoryPlayer` frame range."""

    line_number: int
    text: str
    first_frame_index: Optional[int] = None
    last_frame_index: Optional[int] = None
    is_motion: bool = False


class MachineStepsDocument(BaseModel):
    """JSON-serializable `.msteps.json` program representation."""

    model_config = ConfigDict(extra="allow")

    schema_version: str = "1.0"
    machine_id: str
    program_name: str = "program.nc"
    dialect: str = "auto"
    units: Literal["mm", "inch"] = "mm"
    initial_axes: Dict[str, float] = Field(default_factory=dict)
    wcs_offsets: Dict[str, Dict[str, float]] = Field(default_factory=dict)
    applied_axis_aliases: Dict[str, str] = Field(default_factory=dict)
    source_lines: Optional[List[str]] = None
    steps: List[MachineStep] = Field(default_factory=list)


def resolve_arc_geometry(
    start_axes: Mapping[str, float],
    target_axes: Mapping[str, float],
    *,
    plane: ArcPlane,
    direction: ArcDirection,
    center_offset: Optional[Mapping[str, float]] = None,
    radius_mm: Optional[float] = None,
) -> Tuple[str, str, str, float, float, float, float, float, float]:
    """Resolve arc center `(cu, cv)`, radii `(r_start, r_end)`, `theta0`, and signed `dtheta`.

    Returns `(u_ax, v_ax, w_ax, cu, cv, r_start, r_end, theta0, dtheta)`.
    """
    u_ax, v_ax, w_ax, off_u_key, off_v_key = _PLANE_SPEC[plane]
    u0 = float(start_axes.get(u_ax, 0.0))
    v0 = float(start_axes.get(v_ax, 0.0))
    u1 = float(target_axes.get(u_ax, u0))
    v1 = float(target_axes.get(v_ax, v0))

    if radius_mm is not None and abs(float(radius_mm)) > 1e-9:
        r_signed = float(radius_mm)
        r = abs(r_signed)
        du = u1 - u0
        dv = v1 - v0
        chord = math.hypot(du, dv)
        if chord <= 1e-9:
            raise ValueError("R-format arc cannot have identical start and end points")
        if chord > 2.0 * r:
            if chord - 2.0 * r <= 1e-3:
                r = 0.5 * chord
            else:
                raise ValueError(
                    f"Arc chord ({chord:.4f} mm) exceeds diameter (2*R = {2.0 * r:.4f} mm)"
                )
        mx = 0.5 * (u0 + u1)
        my = 0.5 * (v0 + v1)
        nx = -dv / chord
        ny = du / chord
        h = math.sqrt(max(0.0, r * r - 0.25 * chord * chord))
        # Minor arc (R>0): CCW center is left (+1), CW center is right (-1)
        # Major arc (R<0): signs flip
        is_ccw = direction == "CCW"
        if r_signed > 0.0:
            sign = 1.0 if is_ccw else -1.0
        else:
            sign = -1.0 if is_ccw else 1.0
        cu = mx + sign * h * nx
        cv = my + sign * h * ny
        r_start = r
        r_end = r
    else:
        offsets = center_offset or {}
        off_u = float(offsets.get(off_u_key, 0.0))
        off_v = float(offsets.get(off_v_key, 0.0))
        cu = u0 + off_u
        cv = v0 + off_v
        r_start = math.hypot(u0 - cu, v0 - cv)
        r_end = math.hypot(u1 - cu, v1 - cv)
        if r_start <= 1e-9 and r_end <= 1e-9:
            raise ValueError("I/J/K arc has zero radius")
        if abs(r_end - r_start) > 0.02:
            raise ValueError(
                f"I/J/K arc endpoint radius mismatch: |r_end ({r_end:.4f} mm) - "
                f"r_start ({r_start:.4f} mm)| = {abs(r_end - r_start):.4f} mm > 0.0200 mm"
            )

    theta0 = math.atan2(v0 - cv, u0 - cu)
    theta1 = math.atan2(v1 - cv, u1 - cu)
    is_full_circle = math.hypot(u1 - u0, v1 - v0) <= 1e-6 and r_start > 1e-6

    if direction == "CCW":
        if is_full_circle:
            dtheta = 2.0 * math.pi
        else:
            dtheta = theta1 - theta0
            while dtheta <= 1e-9:
                dtheta += 2.0 * math.pi
    else:
        if is_full_circle:
            dtheta = -2.0 * math.pi
        else:
            dtheta = theta1 - theta0
            while dtheta >= -1e-9:
                dtheta -= 2.0 * math.pi

    return u_ax, v_ax, w_ax, cu, cv, r_start, r_end, theta0, dtheta


def _resolve_two_pos_target(
    action: StepAction,
    manifest: MachineManifest,
    current_axes: Mapping[str, float],
) -> Tuple[Optional[str], float]:
    axis_name = action.axis_name
    joint_id = action.joint_id

    if axis_name is None and joint_id is not None:
        for ax, jid in manifest.axis_mapping.items():
            if jid == joint_id:
                axis_name = ax
                break
    if axis_name is None and action.link_id is not None:
        for j in manifest.joints:
            if j.child == action.link_id:
                joint_id = j.id
                for ax, jid in manifest.axis_mapping.items():
                    if jid == j.id:
                        axis_name = ax
                        break
                break

    if axis_name is None:
        return None, 0.0

    if action.target_value is not None:
        return axis_name, float(action.target_value)

    target_jid = manifest.axis_mapping.get(axis_name, joint_id)
    if target_jid is not None:
        try:
            joint = manifest.get_joint(target_jid)
            if joint.limits is not None:
                lo, hi = joint.limits
                if action.state in ("min", "retracted"):
                    return axis_name, float(lo)
                return axis_name, float(hi)
        except KeyError:
            pass
    return axis_name, float(current_axes.get(axis_name, 0.0))


def _motion_distances(
    start_axes: Mapping[str, float],
    target_axes: Mapping[str, float],
    rotary_axes: set[str],
) -> Tuple[float, float]:
    lin_sq = 0.0
    rot_max = 0.0
    for ax in set(start_axes.keys()) | set(target_axes.keys()):
        delta = float(target_axes.get(ax, 0.0)) - float(start_axes.get(ax, 0.0))
        if ax in rotary_axes:
            rot_max = max(rot_max, abs(delta))
        else:
            lin_sq += delta * delta
    return math.sqrt(lin_sq), rot_max


def _rotary_axes_for_manifest(manifest: MachineManifest) -> set[str]:
    rotary: set[str] = {"A", "B", "C"}
    for ax, jid in manifest.axis_mapping.items():
        try:
            if manifest.get_joint(jid).type == "revolute":
                rotary.add(ax)
        except KeyError:
            pass
    return rotary


def _init_line_map(doc: MachineStepsDocument) -> Dict[int, GcodeLineMapEntry]:
    line_map: Dict[int, GcodeLineMapEntry] = {}
    if doc.source_lines is not None:
        for idx, text in enumerate(doc.source_lines, start=1):
            line_map[idx] = GcodeLineMapEntry(line_number=idx, text=text)
    for step in doc.steps:
        if step.source_line not in line_map:
            line_map[step.source_line] = GcodeLineMapEntry(
                line_number=step.source_line,
                text=step.source_text,
            )
    return line_map


def _record_line_frames(
    line_map: Dict[int, GcodeLineMapEntry],
    line_no: int,
    first_idx: int,
    last_idx: int,
    *,
    is_motion: bool,
) -> None:
    entry = line_map.get(line_no)
    if entry is None:
        return
    if entry.first_frame_index is None:
        entry.first_frame_index = first_idx
    entry.last_frame_index = last_idx
    if is_motion:
        entry.is_motion = True


def compile_msteps_to_frames(
    doc: MachineStepsDocument,
    manifest: MachineManifest,
    *,
    max_steps_per_block: int = 30,
    max_chord_mm: float = 5.0,
    max_rot_step_deg: float = 5.0,
) -> Tuple[List[FrameRecord], List[GcodeLineMapEntry]]:
    """Compile a `MachineStepsDocument` into discrete `FrameRecord`s + 1-based line mappings."""
    max_block_steps = max(1, int(max_steps_per_block))
    safe_chord_mm = max(0.25, float(max_chord_mm))
    safe_rot_deg = max(0.5, float(max_rot_step_deg))
    current_axes = home_axes_for_manifest(manifest)
    for k, v in doc.initial_axes.items():
        current_axes[k] = float(v)

    rotary_axes = _rotary_axes_for_manifest(manifest)
    line_map = _init_line_map(doc)

    frames: List[FrameRecord] = []
    seg_idx = 0
    spindle_on = False
    active_pocket: Optional[str] = None
    active_tool_id: Optional[str] = None
    process_io: Dict[str, Any] = {}

    def _emit_frame(
        *,
        axes: Dict[str, float],
        label: str,
        is_rapid: bool,
        arm_probe: bool,
        step: MachineStep,
        cur_seg: int,
    ) -> int:
        idx = len(frames)
        frames.append(
            FrameRecord(
                frame_index=idx,
                segment_index=cur_seg,
                label=label,
                axes=axes,
                spindle_on=spindle_on,
                is_rapid=is_rapid,
                arm_probe=arm_probe,
                source_line=step.source_line,
                source_text=step.source_text,
                step_id=step.step_id,
                active_pocket=active_pocket,
                active_tool_id=active_tool_id,
                feed_mode=step.feed_mode,
                process_io=dict(process_io) if process_io else None,
            )
        )
        return idx

    for step in doc.steps:
        if step.active_pocket is not None:
            active_pocket = step.active_pocket
        if step.active_tool_id is not None:
            active_tool_id = step.active_tool_id
        spindle_on = bool(step.spindle_on)
        if step.process_io:
            process_io.update(step.process_io)

        for action in step.actions:
            if action.type == "spindle_state":
                if action.spindle_on is not None:
                    spindle_on = bool(action.spindle_on)
            elif action.type == "process_io":
                if action.io_flags:
                    process_io.update(action.io_flags)
            elif action.type == "gantry_sync":
                process_io["gantry_sync_locked"] = bool(
                    True if action.locked is None else action.locked
                )
            elif action.type == "load_tool":
                if action.pocket_id is not None:
                    active_pocket = action.pocket_id
                if action.tool_id is not None:
                    active_tool_id = action.tool_id
                f_idx = _emit_frame(
                    axes=dict(current_axes),
                    label=f"L{step.source_line}: Load {active_pocket or 'Tool'}",
                    is_rapid=True,
                    arm_probe=False,
                    step=step,
                    cur_seg=seg_idx,
                )
                _record_line_frames(line_map, step.source_line, f_idx, f_idx, is_motion=False)
                seg_idx += 1

            elif action.type == "dwell":
                dwell_s = max(0.0, float(action.dwell_s if action.dwell_s is not None else step.duration_s))
                n_steps = max(1, min(max_block_steps, int(math.ceil(dwell_s * 12.0)) if dwell_s > 0.0 else 1))
                first_idx = len(frames)
                for _ in range(n_steps):
                    _emit_frame(
                        axes=dict(current_axes),
                        label=f"L{step.source_line}: Dwell {dwell_s:.2f}s",
                        is_rapid=False,
                        arm_probe=False,
                        step=step,
                        cur_seg=seg_idx,
                    )
                _record_line_frames(
                    line_map, step.source_line, first_idx, len(frames) - 1, is_motion=False
                )
                seg_idx += 1

            elif action.type == "two_pos_link":
                ax_name, t_val = _resolve_two_pos_target(action, manifest, current_axes)
                if ax_name is None:
                    continue
                start = dict(current_axes)
                target = dict(start)
                target[ax_name] = t_val
                n_steps = max(2, min(max_block_steps, 8))
                first_idx = len(frames)
                for k in range(1, n_steps + 1):
                    _emit_frame(
                        axes=_interpolate_axes(start, target, k / n_steps),
                        label=f"L{step.source_line}: Actuate {ax_name}",
                        is_rapid=True,
                        arm_probe=False,
                        step=step,
                        cur_seg=seg_idx,
                    )
                _record_line_frames(
                    line_map, step.source_line, first_idx, len(frames) - 1, is_motion=True
                )
                current_axes = target
                seg_idx += 1

            elif action.type in ("linear_rapid", "linear_cut", "probe_latch"):
                start = dict(current_axes)
                if action.start_axes:
                    for ax, val in action.start_axes.items():
                        start[ax] = float(val)
                target = dict(start)
                if action.target_axes:
                    for ax, val in action.target_axes.items():
                        target[ax] = float(val)

                lin_dist, rot_dist = _motion_distances(start, target, rotary_axes)
                is_probe = action.type == "probe_latch"
                is_rapid = action.type == "linear_rapid"
                if lin_dist <= 1e-9 and rot_dist <= 1e-9:
                    n_steps = 1
                else:
                    steps_dist = max(1, int(math.ceil(max(lin_dist / 1.5, rot_dist / 10.0))))
                    steps_time = (
                        max(1, int(math.ceil(step.duration_s * 12.0)))
                        if step.duration_s > 0.0
                        else 1
                    )
                    # Hard anti-tunneling chord ceiling (`max_chord_mm <= 5.0 mm`) overrides block cap
                    min_safety_steps = max(
                        1,
                        int(math.ceil(max(lin_dist / safe_chord_mm, rot_dist / safe_rot_deg))),
                    )
                    n_steps = max(
                        min_safety_steps,
                        min(max_block_steps, max(steps_dist, steps_time)),
                    )
                    if is_probe:
                        n_steps = max(min(max_block_steps, 5), n_steps)

                first_idx = len(frames)
                for k in range(1, n_steps + 1):
                    axes_k = target.copy() if k == n_steps else _interpolate_axes(start, target, k / n_steps)
                    _emit_frame(
                        axes=axes_k,
                        label=f"L{step.source_line}: {step.source_text.strip()[:48]}",
                        is_rapid=is_rapid,
                        arm_probe=is_probe,
                        step=step,
                        cur_seg=seg_idx,
                    )
                _record_line_frames(
                    line_map, step.source_line, first_idx, len(frames) - 1, is_motion=True
                )
                current_axes = target
                seg_idx += 1

            elif action.type == "arc_cut":
                start = dict(current_axes)
                if action.start_axes:
                    for ax, val in action.start_axes.items():
                        start[ax] = float(val)
                target = dict(start)
                if action.target_axes:
                    for ax, val in action.target_axes.items():
                        target[ax] = float(val)

                plane: ArcPlane = action.plane or "G17"
                direction: ArcDirection = action.direction or "CW"
                u_ax, v_ax, w_ax, cu, cv, r_start, r_end, theta0, dtheta = resolve_arc_geometry(
                    start,
                    target,
                    plane=plane,
                    direction=direction,
                    center_offset=action.center_offset,
                    radius_mm=action.radius_mm,
                )
                abs_deg = math.degrees(abs(dtheta))
                # Strictly < 5 deg angular chord accuracy AND <= safe_chord_mm linear arc chord
                n_ang = max(1, int(math.ceil(abs_deg / 4.9)))
                dw = abs(float(target.get(w_ax, 0.0)) - float(start.get(w_ax, 0.0)))
                arc_len = math.hypot(0.5 * (r_start + r_end) * abs(dtheta), dw)
                n_len = max(1, int(math.ceil(arc_len / 1.0)))
                min_arc_safety = max(n_ang, int(math.ceil(arc_len / safe_chord_mm)))
                n_steps = max(min_arc_safety, min(n_len, max(n_ang, max_block_steps)))

                first_idx = len(frames)
                for k in range(1, n_steps + 1):
                    frac = k / n_steps
                    axes_k = _interpolate_axes(start, target, frac)
                    if k == n_steps:
                        axes_k[u_ax] = float(target.get(u_ax, cu + r_end * math.cos(theta0 + dtheta)))
                        axes_k[v_ax] = float(target.get(v_ax, cv + r_end * math.sin(theta0 + dtheta)))
                    else:
                        theta = theta0 + frac * dtheta
                        r_k = r_start + frac * (r_end - r_start)
                        axes_k[u_ax] = cu + r_k * math.cos(theta)
                        axes_k[v_ax] = cv + r_k * math.sin(theta)
                    _emit_frame(
                        axes=axes_k,
                        label=f"L{step.source_line}: {step.source_text.strip()[:48]}",
                        is_rapid=False,
                        arm_probe=False,
                        step=step,
                        cur_seg=seg_idx,
                    )
                _record_line_frames(
                    line_map, step.source_line, first_idx, len(frames) - 1, is_motion=True
                )
                current_axes = target
                seg_idx += 1

    ordered_lines = [line_map[k] for k in sorted(line_map.keys())]
    return frames, ordered_lines
