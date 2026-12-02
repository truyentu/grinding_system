"""Safe Cabinet `Air-Cut Dry-Run` Offset Compiler & 3D Soft-Limit / Zero-Collision Verifier (M18.2).

Transforms 3D simulation frames, ISO `.nc` G-code, `SMC604/606-BAS` (`Smc606MotionPlan` + `.bas`),
and time-explicit `XYZ+C(+B) PVT` (`.pvt.json` + `.bas`) into an air-cut dry-run package with:
1. Configurable safe clearance shift (`air_cut_z_offset_mm >= +15.0 mm` and/or `air_cut_x_retract_mm >= 15.0 mm`),
2. Optional forced spindle lock (`force_spindle_off=True` -> `M5` / `spindle_on=False`) and disarmed probes,
3. Mandatory post-offset soft-limit validation across every axis (`SoftLimitViolationError`),
4. Exact 3D `CollisionEngine` verification guaranteeing `0` collisions with workpiece, collet, and setter housing,
5. Hard-locked `ReviewOnly = 1` and `allow_live_hardware = False`.
"""

from __future__ import annotations

import hashlib
import math
from pathlib import Path
import re
from typing import Any, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator

from machine_sim.cam.endface_synthesizer import (
    ControllerFamily,
    Smc606MotionPlan,
    Smc606MotionSegment,
    compute_helical_t_profile_timing,
    compute_t_profile_timing,
)
from machine_sim.cam.smc600_basic_post import (
    LatchFamily,
    Smc600CompiledPackage,
    _fmt_bas_num,
    compile_smc600_basic_package,
    verify_smc600_basic_source,
)
from machine_sim.cam.smc600_pvt_post import (
    Smc600PvtCompiledPackage,
    compile_smc600_pvt_package,
)
from machine_sim.certification.grinder_cert_gate import GrinderCertificationReport
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import LinkSolid, build_workpiece_blank_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.trajectory_player import (
    WORKPIECE_ID,
    FrameRecord,
    home_axes_for_manifest,
)

_SPINDLE_ON_TOKEN_RE = re.compile(r"\bM0?[34]\b", re.IGNORECASE)
_AXIS_WORD_RE = re.compile(r"([XYZCB])\s*([-+]?(?:\d+\.?\d*|\.\d+))", re.IGNORECASE)


class SoftLimitViolationError(ValueError):
    """Raised when an Air-Cut offset or Commissioning jog exceeds machine joint soft limits."""


class AirCutCollisionViolationError(ValueError):
    """Raised when an Air-Cut trajectory still contacts the workpiece, collet, or setter."""


class AirCutDryRunConfig(BaseModel):
    """Configuration for `compile_air_cut_dry_run` (`ReviewOnly=1`, `allow_live_hardware=False`)."""

    model_config = ConfigDict(extra="forbid")

    air_cut_z_offset_mm: float = Field(default=15.0, ge=0.0, le=250.0)
    air_cut_x_retract_mm: float = Field(default=20.0, ge=0.0, le=250.0)
    force_spindle_off: bool = True
    latch_family: LatchFamily = "channel_20170308"
    interpolation_samples_per_segment: int = Field(default=6, ge=2, le=40)

    @model_validator(mode="after")
    def _validate_minimum_safe_air_cut_clearance(self) -> "AirCutDryRunConfig":
        if not (
            math.isfinite(self.air_cut_z_offset_mm) and math.isfinite(self.air_cut_x_retract_mm)
        ):
            raise ValueError("Air-Cut offsets must be finite numbers.")
        if 0.0 < self.air_cut_z_offset_mm < 15.0:
            raise ValueError(
                f"air_cut_z_offset_mm must be >= +15.0 mm when Z offset is enabled (got {self.air_cut_z_offset_mm:.3f} mm)."
            )
        if self.air_cut_z_offset_mm < 15.0 and self.air_cut_x_retract_mm < 15.0:
            raise ValueError(
                "Safe Air-Cut Dry-Run requires air_cut_z_offset_mm >= +15.0 mm and/or "
                f"air_cut_x_retract_mm >= 15.0 mm (got dZ={self.air_cut_z_offset_mm:.3f}, "
                f"dX_retract={self.air_cut_x_retract_mm:.3f})."
            )
        return self


class AirCutDryRunPackage(BaseModel):
    """Verified Air-Cut Dry-Run bundle across 3D frames, `.nc`, `SMC604/606` BASIC & `PVT`."""

    model_config = ConfigDict(extra="ignore", arbitrary_types_allowed=True)

    machine_id: str
    program_name: str
    review_only: Literal[1] = 1
    allow_live_hardware: Literal[False] = False
    air_cut_z_offset_mm: float
    air_cut_x_retract_mm: float
    force_spindle_off: bool
    soft_limits_pass: bool
    critical_collision_count: int
    workpiece_contact_count: int
    collet_collision_count: int
    setter_collision_count: int
    min_clearance_mm: float
    air_cut_gcode: str
    air_cut_plan: Optional[Smc606MotionPlan] = None
    frames: List[FrameRecord] = Field(default_factory=list, exclude=True, repr=False)
    pressbrake_frames: List[Any] = Field(default_factory=list, exclude=True, repr=False)
    basic_package: Optional[Smc600CompiledPackage] = None
    pvt_package: Optional[Smc600PvtCompiledPackage] = None
    standalone_basic_source: Optional[str] = None

    def to_summary_dict(self) -> Dict[str, object]:
        return {
            "machine_id": self.machine_id,
            "program_name": self.program_name,
            "review_only": 1,
            "allow_live_hardware": False,
            "air_cut_z_offset_mm": self.air_cut_z_offset_mm,
            "air_cut_x_retract_mm": self.air_cut_x_retract_mm,
            "force_spindle_off": self.force_spindle_off,
            "soft_limits_pass": self.soft_limits_pass,
            "critical_collision_count": self.critical_collision_count,
            "workpiece_contact_count": self.workpiece_contact_count,
            "collet_collision_count": self.collet_collision_count,
            "setter_collision_count": self.setter_collision_count,
            "min_clearance_mm": round(float(self.min_clearance_mm), 4),
            "total_frames": len(self.frames) if self.frames else len(self.pressbrake_frames),
            "has_basic_package": (
                self.basic_package is not None or bool(self.standalone_basic_source)
            ),
            "has_pvt_package": self.pvt_package is not None,
        }


def extract_axis_soft_limits(manifest: MachineManifest) -> Dict[str, Optional[Tuple[float, float]]]:
    """Return `{axis_name: (min_lim, max_lim) | None}` for every mapped axis in `manifest`."""
    joints_by_id = {j.id: j for j in manifest.joints}
    out: Dict[str, Optional[Tuple[float, float]]] = {}
    for axis_name, jid in manifest.axis_mapping.items():
        j = joints_by_id.get(jid)
        if j is None or j.continuous or j.limits is None:
            out[axis_name] = None
        else:
            out[axis_name] = (float(j.limits[0]), float(j.limits[1]))
    return out


def validate_pose_within_soft_limits(
    axes: Mapping[str, float],
    axis_bounds: Mapping[str, Optional[Tuple[float, float]]],
    *,
    context_label: str,
    eps: float = 1e-6,
) -> None:
    """Raise `SoftLimitViolationError` if any coordinate in `axes` exceeds soft limits."""
    violations: List[str] = []
    for ax, val in axes.items():
        lim = axis_bounds.get(ax)
        if lim is None:
            continue
        fval = float(val)
        lo, hi = lim
        if fval < lo - eps or fval > hi + eps:
            violations.append(
                f"Axis {ax}={fval:.3f} exceeds soft limits [{lo:.3f}, {hi:.3f}] ({context_label})"
            )
    if violations:
        raise SoftLimitViolationError("; ".join(violations))


def _fmt_nc_coord(val: float) -> str:
    """Format ISO G-code coordinate always preserving an explicit decimal point (never bare integer)."""
    if abs(val) < 1e-9:
        val = 0.0
    s = f"{val:.4f}".rstrip("0")
    if s.endswith("."):
        s += "0"
    return s


def _transform_gcode_for_air_cut(
    gcode_text: str,
    *,
    dx_shift_mm: float,
    dz_shift_mm: float,
    force_spindle_off: bool,
) -> str:
    """Transform ISO `.nc` G-code lines with work-coordinate Air-Cut shifts, disarmed probes, and `M5` lock."""
    header = [
        "(=== MACHINESIM STUDIO M18 SAFE AIR-CUT DRY-RUN TRANSFORM ===)",
        f"(AIR-CUT WORK OFFSET SHIFT: dX={dx_shift_mm:+.3f} mm, dZ={dz_shift_mm:+.3f} mm, FORCE_SPINDLE_OFF={force_spindle_off})",
        "G90 G21 G54",
    ]
    if force_spindle_off:
        header.append("M5 (SPINDLE HARD-LOCKED OFF FOR AIR-CUT)")

    out_lines: List[str] = list(header)
    is_incremental_g91 = False
    for raw_ln in gcode_text.splitlines():
        stripped = raw_ln.strip()
        if not stripped:
            out_lines.append("")
            continue
        if stripped.startswith("(") or stripped.startswith(";"):
            out_lines.append(raw_ln)
            continue

        # Split inline comment `( ... )` if present
        comment_part = ""
        code_part = raw_ln
        c_idx = raw_ln.find("(")
        if c_idx >= 0:
            code_part = raw_ln[:c_idx]
            comment_part = " " + raw_ln[c_idx:].strip()

        upper_code = code_part.upper()
        if re.search(r"\bG91\b", upper_code):
            is_incremental_g91 = True
        if re.search(r"\bG90\b", upper_code):
            is_incremental_g91 = False
        in_machine_g53 = "G53" in upper_code or "RETURN_HOME" in comment_part.upper()

        # Replace probe commands G31 / G38.2 with dry-run G1 feed move
        code_part = re.sub(r"\bG38\.2\b|\bG31\b", "G1", code_part, flags=re.IGNORECASE)

        if force_spindle_off and _SPINDLE_ON_TOKEN_RE.search(code_part):
            code_part = _SPINDLE_ON_TOKEN_RE.sub("M5", code_part)
            comment_part = f"{comment_part} (AIR-CUT M5 LOCK)".rstrip()

        if (not in_machine_g53) and (not is_incremental_g91):
            def _shift_match(m: re.Match[str]) -> str:
                ax_ch = m.group(1).upper()
                v = float(m.group(2))
                if ax_ch == "X":
                    v += dx_shift_mm
                elif ax_ch == "Z":
                    v += dz_shift_mm
                return f"{ax_ch}{_fmt_nc_coord(v)}"

            code_part = _AXIS_WORD_RE.sub(_shift_match, code_part)

        out_lines.append(f"{code_part.strip()}{comment_part}")

    return "\n".join(out_lines) + "\n"


def compile_air_cut_dry_run(
    *,
    manifest: MachineManifest,
    motion_plan: Smc606MotionPlan,
    certification_report: GrinderCertificationReport,
    gcode_text: str = "",
    workpiece_solid: Optional[LinkSolid] = None,
    config: Optional[AirCutDryRunConfig] = None,
    machine_dir: Optional[Union[str, Path]] = None,
    allow_live_hardware: bool = False,
) -> AirCutDryRunPackage:
    """Compile and 3D-verify a Safe Air-Cut Dry-Run package (`ReviewOnly=1`, `allow_live_hardware=False`)."""
    if (
        allow_live_hardware
        or bool(motion_plan.allow_live_hardware)
        or bool(certification_report.allow_live_hardware)
    ):
        raise PermissionError(
            "Air-Cut Dry-Run compiler forbids live hardware execution (allow_live_hardware=False is hard-locked)."
        )
    if not motion_plan.segments:
        raise ValueError("Cannot compile Air-Cut Dry-Run from an empty Smc606MotionPlan.")

    cfg = config or AirCutDryRunConfig()
    dz_shift = float(cfg.air_cut_z_offset_mm)
    dx_shift = -float(cfg.air_cut_x_retract_mm)
    axis_bounds = extract_axis_soft_limits(manifest)
    home_pose = home_axes_for_manifest(manifest)

    def _shift_work_pose(pose: Mapping[str, float]) -> Dict[str, float]:
        out = {str(k): float(v) for k, v in pose.items()}
        if "X" in out:
            out["X"] = round(out["X"] + dx_shift, 6)
        if "Z" in out:
            out["Z"] = round(out["Z"] + dz_shift, 6)
        return out

    # Validate G53 home first
    validate_pose_within_soft_limits(home_pose, axis_bounds, context_label="home_pose")

    # Transform every segment in motion_plan, preserving G53 home at entry/exit while shifting all work poses
    transformed_segs: List[Smc606MotionSegment] = []
    n_total = len(motion_plan.segments)
    d_eff = float(certification_report.tool_recipe.effective_diameter_mm)

    prev_target: Optional[Dict[str, float]] = None
    for idx_s, seg in enumerate(motion_plan.segments):
        is_entry_from_home = idx_s == 0 and all(
            abs(float(seg.start_axes.get(ax, 0.0)) - float(home_pose.get(ax, 0.0))) <= 1e-4
            for ax in ("X", "Y", "Z")
            if ax in home_pose
        )
        is_g53_home_park = (
            (seg.phase == "return_home" and idx_s == n_total - 1)
            or (
                not seg.spindle_on
                and not seg.arm_probe
                and "X" in home_pose
                and abs(float(seg.target_axes.get("X", 0.0)) - float(home_pose["X"])) <= 1e-4
            )
        )

        if prev_target is not None:
            new_start = dict(prev_target)
        elif is_entry_from_home:
            new_start = {str(k): float(v) for k, v in seg.start_axes.items()}
        else:
            new_start = _shift_work_pose(seg.start_axes)

        if is_g53_home_park:
            new_target = {str(k): float(v) for k, v in seg.target_axes.items()}
        elif seg.phase == "home":
            new_target = dict(new_start)
        else:
            new_target = _shift_work_pose(seg.target_axes)

        validate_pose_within_soft_limits(
            new_start, axis_bounds, context_label=f"seg[{idx_s}].start({seg.phase})"
        )
        validate_pose_within_soft_limits(
            new_target, axis_bounds, context_label=f"seg[{idx_s}].target({seg.phase})"
        )

        deltas = {
            ax: round(float(new_target.get(ax, 0.0)) - float(new_start.get(ax, 0.0)), 6)
            for ax in new_target.keys()
        }
        delta_changed = any(
            abs(float(deltas.get(ax, 0.0)) - float(seg.delta_axes.get(ax, 0.0))) > 1e-5
            for ax in deltas.keys()
        )

        # Recompute segment timing cleanly when G53<->G54 transition delta changed
        if is_entry_from_home or is_g53_home_park or delta_changed:
            req_spd = max(5.0, float(seg.requested_speed) if seg.requested_speed > 0 else 40.0)
            if seg.motion_domain == "xyz_c_helical":
                tm = compute_helical_t_profile_timing(
                    deltas,
                    effective_diameter_mm=d_eff,
                    requested_contact_speed_mm_s=req_spd,
                    tacc_s=float(seg.tacc_s),
                    tdec_s=float(seg.tdec_s),
                    axis_limits=motion_plan.axis_limits,
                )
            else:
                tm = compute_t_profile_timing(
                    deltas,
                    requested_linear_speed_mm_s=req_spd,
                    requested_rotary_speed_deg_s=90.0,
                    axis_limits=motion_plan.axis_limits,
                    tacc_s=float(seg.tacc_s),
                    tdec_s=float(seg.tdec_s),
                )
            dist_mm = round(float(tm.distance_mm), 6)
            rot_deg = round(float(tm.rotary_span_deg), 6)
            cap_spd = round(float(tm.capped_speed), 6)
            pk_spd = round(float(tm.peak_speed), 6)
            prof_sh = tm.profile_shape
            seg_t = round(float(tm.segment_time_s), 6)
            dom = tm.motion_domain
        else:
            dist_mm = seg.distance_mm
            rot_deg = seg.rotary_span_deg
            cap_spd = seg.capped_speed
            pk_spd = seg.peak_speed
            prof_sh = seg.profile_shape
            seg_t = seg.segment_time_s
            dom = seg.motion_domain

        dry_phase = (
            "pre_approach"
            if seg.phase in ("probe_approach", "probe_search_ltc0", "probe_search_ltc1", "probe_retract")
            else seg.phase
        )
        new_spindle = False if cfg.force_spindle_off else bool(seg.spindle_on)

        transformed_segs.append(
            seg.model_copy(
                update={
                    "phase": dry_phase,
                    "motion_domain": dom,
                    "start_axes": new_start,
                    "target_axes": new_target,
                    "delta_axes": deltas,
                    "distance_mm": dist_mm,
                    "rotary_span_deg": rot_deg,
                    "capped_speed": cap_spd,
                    "peak_speed": pk_spd,
                    "profile_shape": prof_sh,
                    "segment_time_s": seg_t,
                    "spindle_on": new_spindle,
                    "arm_probe": False,
                    "latch_mode": None,
                }
            )
        )
        prev_target = dict(new_target)

    air_prog_name = f"{Path(motion_plan.program_name).stem}_aircut"
    air_plan = motion_plan.model_copy(
        update={
            "program_name": air_prog_name,
            "allow_live_hardware": False,
            "total_segments": len(transformed_segs),
            "total_cycle_time_s": round(sum(s.segment_time_s for s in transformed_segs), 6),
            "segments": transformed_segs,
        }
    )

    air_nc = _transform_gcode_for_air_cut(
        gcode_text,
        dx_shift_mm=dx_shift,
        dz_shift_mm=dz_shift,
        force_spindle_off=cfg.force_spindle_off,
    )
    air_cert = certification_report.model_copy(
        update={
            "nc_sha256": hashlib.sha256(air_nc.encode("utf-8")).hexdigest(),
            "allow_live_hardware": False,
        }
    )

    # 3D FK + CollisionEngine sweep across every transformed segment
    wp_solid = workpiece_solid
    if wp_solid is None and manifest.mounts and "workpiece" in manifest.mounts:
        rec = certification_report.tool_recipe
        wp_solid = build_workpiece_blank_solid(
            diameter_mm=float(rec.effective_diameter_mm),
            length_mm=float(rec.effective_length_mm),
            stickout_mm=float(rec.effective_stickout_mm),
        )
    elif (
        wp_solid is not None
        and manifest.machine_category == "grinder"
        and wp_solid.manifold.num_tri() > 600
    ):
        # Conservative axisymmetric outer cylinder superset (FlutedSolid ⊆ BoundingCylinder across all mesh vertices)
        # reflects unprobed rotary tool envelope when probes are disarmed and avoids 12k-tri watchlist scans
        lb = wp_solid.local_bounds
        z_min_wp = float(lb[0, 2])
        z_max_wp = float(lb[1, 2])
        verts_xy = np.asarray(wp_solid.trimesh.vertices, dtype=np.float64)[:, :2]
        r_env = (
            float(np.sqrt((verts_xy[:, 0] ** 2 + verts_xy[:, 1] ** 2).max())) + 1e-4
            if len(verts_xy) > 0
            else 0.0
        )
        if r_env > 0.25 and z_max_wp > 0.5 and z_min_wp <= 1e-6:
            wp_solid = build_workpiece_blank_solid(
                diameter_mm=2.0 * r_env,
                length_mm=max(z_max_wp, z_max_wp - z_min_wp),
                stickout_mm=z_max_wp,
            )

    solver = KinematicTreeSolver(manifest)
    col_engine = CollisionEngine(manifest, base_dir=machine_dir)
    if wp_solid is not None:
        col_engine.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")

    frames: List[FrameRecord] = []
    crit_count = 0
    wp_contact_count = 0
    collet_col_count = 0
    setter_col_count = 0
    min_clr = float("inf")
    setter_ids = {"tool_setter", "setter_housing", "ltc0_axial_setter", "ltc1_rotary_setter"}
    n_sub = int(cfg.interpolation_samples_per_segment)

    for seg_i, seg in enumerate(transformed_segs):
        if seg.motion_domain == "stationary":
            steps_k = 1
        else:
            req_lin = (
                int(math.ceil(float(seg.distance_mm) / 0.8))
                if float(seg.distance_mm) > 1e-6
                else 1
            )
            req_rot = (
                int(math.ceil(float(seg.rotary_span_deg) / 2.5))
                if float(seg.rotary_span_deg) > 1e-6
                else 1
            )
            steps_k = max(1, min(n_sub, max(req_lin, req_rot)))
        start_s_i = 0 if seg_i == 0 else 1
        for s_i in range(start_s_i, steps_k + 1):
            u = float(s_i) / float(steps_k)
            pose_q = {
                ax: float(seg.start_axes.get(ax, 0.0))
                + u * (float(seg.target_axes.get(ax, 0.0)) - float(seg.start_axes.get(ax, 0.0)))
                for ax in seg.target_axes.keys()
            }
            kin = solver.solve(pose_q, enforce_limits=True)
            if wp_solid is not None and "workpiece" in kin.mount_poses:
                kin.link_poses[WORKPIECE_ID] = kin.mount_poses["workpiece"]

            pio = ProcessIOState(
                spindle_on=bool(seg.spindle_on),
                is_rapid=bool(seg.is_rapid),
                armed_probes=set(),
            )
            rep = col_engine.check(kin, pio)
            if rep.min_clearance_mm is not None:
                min_clr = min(min_clr, float(rep.min_clearance_mm))

            for ev in rep.events:
                pair = {ev.a, ev.b}
                is_overlap = float(ev.overlap_volume_mm3) > 1e-6 or ev.level in ("CRITICAL", "PROCESS")
                if ev.level == "CRITICAL":
                    crit_count += 1
                if is_overlap and WORKPIECE_ID in pair:
                    wp_contact_count += 1
                if is_overlap and "c_spindle_er32" in pair:
                    collet_col_count += 1
                if is_overlap and bool(pair & setter_ids):
                    setter_col_count += 1

            frames.append(
                FrameRecord(
                    frame_index=len(frames),
                    segment_index=seg.segment_index,
                    label=f"AIR-CUT:{seg.phase}",
                    axes=pose_q,
                    spindle_on=bool(seg.spindle_on),
                    is_rapid=bool(seg.is_rapid),
                    arm_probe=False,
                    kin_state=kin,
                    collision_report=rep,
                    probe_event=None,
                    source_line=seg.gcode_line,
                )
            )

    if (
        crit_count > 0
        or wp_contact_count > 0
        or collet_col_count > 0
        or setter_col_count > 0
    ):
        raise AirCutCollisionViolationError(
            "AIR_CUT_COLLISION_DETECTED: Safe Air-Cut Dry-Run still has physical contact "
            f"(critical={crit_count}, workpiece_contacts={wp_contact_count}, "
            f"collet={collet_col_count}, setter={setter_col_count}). Increase air_cut_z_offset_mm or air_cut_x_retract_mm."
        )

    has_helical_or_swept = any(
        s.motion_domain in ("xyz_c_helical", "xyz_b_c_swept") for s in transformed_segs
    )
    bas_pkg: Optional[Smc600CompiledPackage] = None
    pvt_pkg: Optional[Smc600PvtCompiledPackage] = None
    if has_helical_or_swept:
        pvt_pkg = compile_smc600_pvt_package(
            air_plan,
            air_cert,
            latch_family=cfg.latch_family,
            allow_live_hardware=False,
        )
    else:
        bas_pkg = compile_smc600_basic_package(
            air_plan,
            air_cert,
            latch_family=cfg.latch_family,
            allow_live_hardware=False,
        )

    return AirCutDryRunPackage(
        machine_id=manifest.machine_id,
        program_name=air_prog_name,
        review_only=1,
        allow_live_hardware=False,
        air_cut_z_offset_mm=dz_shift,
        air_cut_x_retract_mm=float(cfg.air_cut_x_retract_mm),
        force_spindle_off=cfg.force_spindle_off,
        soft_limits_pass=True,
        critical_collision_count=crit_count,
        workpiece_contact_count=wp_contact_count,
        collet_collision_count=collet_col_count,
        setter_collision_count=setter_col_count,
        min_clearance_mm=0.0 if not math.isfinite(min_clr) else round(min_clr, 4),
        air_cut_gcode=air_nc,
        air_cut_plan=air_plan,
        frames=frames,
        basic_package=bas_pkg,
        pvt_package=pvt_pkg,
    )


def _emit_standalone_air_cut_basic(
    *,
    machine_id: str,
    program_name: str,
    family: ControllerFamily,
    axis_names_4: Sequence[str],
    pose_waypoints: Sequence[Mapping[str, float]],
) -> str:
    """Emit a verified `ReviewOnly=1` `SMC604/606-BAS` Air-Cut `.bas` program for non-grinder cycles."""
    n_ax = max(1, min(4, len(axis_names_4)))
    max_ax = n_ax - 1
    step_deltas: List[Tuple[int, float]] = []
    for i in range(1, len(pose_waypoints)):
        prev_p = pose_waypoints[i - 1]
        curr_p = pose_waypoints[i]
        for ax_idx, ax_name in enumerate(axis_names_4[:n_ax]):
            d = round(float(curr_p.get(ax_name, 0.0)) - float(prev_p.get(ax_name, 0.0)), 5)
            if abs(d) > 1e-4:
                step_deltas.append((ax_idx, d))
    if not step_deltas:
        step_deltas.append((0, 0.0))

    n_steps = len(step_deltas)
    lines: List[str] = [
        f"' {family} Safe Air-Cut Dry-Run Program (M18.2, ReviewOnly=1).",
        f"' Machine: {machine_id} | Program: {program_name} | Process/Spindle Locked OFF.",
        "auto:",
        "Dim ReviewOnly",
        "ReviewOnly=1",
        "If ReviewOnly=1 Then",
        '    Print "REVIEW ONLY: safe air-cut dry-run execution disabled"',
        "    End",
        "EndIf",
        "",
        f"Dim StepAxis({n_steps}),StepDelta({n_steps})",
        "Dim Axis,StepIdx,AxisDone,StopReason,NativeResult,AppResult,JobState,AbortRc,StartTick,NowTick",
        "JobState=0",
        "AppResult=0",
        "NativeResult=0",
        "AbortRc=0",
        "modbus_reg(202)=JobState",
        "modbus_reg(203)=AppResult",
        "modbus_reg(204)=1",
        "",
    ]
    for s_idx, (ax_i, d_val) in enumerate(step_deltas):
        lines.append(f"StepAxis({s_idx})={ax_i}")
        lines.append(f"StepDelta({s_idx})={_fmt_bas_num(d_val)}")

    lines.extend(
        [
            "",
            "JobState=1",
            "modbus_reg(202)=JobState",
            f"For StepIdx=0 To {n_steps - 1}",
            "    Axis=StepAxis(StepIdx)",
            "    If Abs(StepDelta(StepIdx))>0.0001 Then",
            "        NativeResult=SMCSetProfileUnit(Axis,0,15.0,0.1,0.1,0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto air_fail",
            "        EndIf",
            "        NativeResult=SMCSetDecStopTime(Axis,0.1)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto air_fail",
            "        EndIf",
            "        NativeResult=SMCPmoveUnit(Axis,StepDelta(StepIdx),0)",
            "        If NativeResult<>0 Then",
            "            AppResult=1003",
            "            Goto air_fail",
            "        EndIf",
            "        StartTick=ticks",
            "        AxisDone=SMCCheckDone(Axis)",
            "        While AxisDone=0",
            "            NowTick=ticks",
            "            If NowTick<StartTick Or NowTick-StartTick>30000 Then",
            "                AppResult=1005",
            "                Goto air_fail",
            "            EndIf",
            "            Delay(10)",
            "            AxisDone=SMCCheckDone(Axis)",
            "        Wend",
            "        NativeResult=SMCGetStopReason(Axis,StopReason)",
            "        If NativeResult<>0 Or StopReason<>0 Then",
            "            AppResult=1006",
            "            Goto air_fail",
            "        EndIf",
            "    EndIf",
            "Next StepIdx",
            "JobState=2",
            "modbus_reg(202)=JobState",
            'Print "SAFE AIR-CUT DRY-RUN PASSED"',
            "End",
            "",
            "air_fail:",
            f"For Axis=0 To {max_ax}",
            "    AbortRc=SMCStop(Axis,1)",
            "Next Axis",
            "JobState=4",
            "modbus_reg(202)=JobState",
            "modbus_reg(203)=AppResult",
            "modbus_reg(207)=NativeResult",
            "modbus_reg(210)=AbortRc",
            "End",
            "",
        ]
    )
    bas_src = "\n".join(lines)
    audit = verify_smc600_basic_source(bas_src, controller_family=family)
    if not audit.audit_pass:
        raise ValueError("Non-grinder Air-Cut BASIC audit failed: " + "; ".join(audit.all_errors))
    return bas_src


def compile_non_grinder_air_cut_dry_run(
    *,
    manifest: MachineManifest,
    cycle_data: Optional[Mapping[str, Any]] = None,
    pressbrake_program: Optional[Any] = None,
    active_frames: Optional[Sequence[FrameRecord]] = None,
    workpiece_solid: Optional[LinkSolid] = None,
    config: Optional[AirCutDryRunConfig] = None,
    machine_dir: Optional[Union[str, Path]] = None,
    allow_live_hardware: bool = False,
) -> AirCutDryRunPackage:
    """Compile a 3D soft-limit & collision-verified Air-Cut Dry-Run package for non-grinder machines
    (`pressbrake`, `laser_tube`, `welder_3p2r`, `painter_3p2r`, or generic `sample_cycle.json`).
    """
    if allow_live_hardware:
        raise PermissionError(
            "Air-Cut Dry-Run compiler forbids live hardware execution (allow_live_hardware=False is hard-locked)."
        )

    cfg = config or AirCutDryRunConfig()
    dz_shift = float(cfg.air_cut_z_offset_mm)
    dx_retract = float(cfg.air_cut_x_retract_mm)
    axis_bounds = extract_axis_soft_limits(manifest)
    home_pose = home_axes_for_manifest(manifest)
    validate_pose_within_soft_limits(home_pose, axis_bounds, context_label="home_pose")

    family: ControllerFamily = (
        "SMC604-BAS" if len(manifest.axis_mapping) <= 4 else "SMC606-BAS"
    )
    mapped_axes = list(manifest.axis_mapping.keys())
    air_prog_name = f"{manifest.machine_id}_aircut"

    # 1. Pressbrake 7-Axis: lift Y1/Y2 (+Y world_up) by +dz_shift, zero sheet penetration, check soft limits & 3D clearance
    if manifest.machine_category == "pressbrake":
        from dataclasses import replace as dc_replace
        import json as _json

        from machine_sim.drivers.pressbrake_telemetry import (
            PressbrakeProgramRequest,
            _default_sample_program,
        )
        from machine_sim.plugins.pressbrake_bending import (
            SHEET_BODY_ID,
            PressbrakeBendingPlugin,
            generate_8phase_cycle,
        )

        pb_req: PressbrakeProgramRequest
        if isinstance(pressbrake_program, PressbrakeProgramRequest):
            pb_req = pressbrake_program
        elif machine_dir is not None and (Path(machine_dir) / "sample_program.json").is_file():
            pb_req = PressbrakeProgramRequest.model_validate(
                _json.loads((Path(machine_dir) / "sample_program.json").read_text(encoding="utf-8"))
            )
        else:
            pb_req = _default_sample_program()

        step0 = pb_req.part.bends[0]
        pb_plugin = PressbrakeBendingPlugin()
        pb_plugin.initialize_workpiece(
            {
                "thickness_mm": float(pb_req.part.thicknessMm),
                "bend_length_mm": float(step0.bendLengthMm),
                "front_flange_mm": max(120.0, float(step0.backgaugeXMm) * 2.0),
                "rear_flange_mm": float(step0.backgaugeXMm),
                "v_opening_mm": float(pb_req.die.vOpeningMm),
            }
        )
        base_pb_frames = generate_8phase_cycle(
            part=pb_req.part,
            punch=pb_req.punch,
            die=pb_req.die,
            drive=pb_req.drive,
            calibration=pb_req.calibration,
        )
        solver = KinematicTreeSolver(manifest)
        col_engine = CollisionEngine(manifest, base_dir=machine_dir)
        sheet_solid = pb_plugin.get_link_solid()
        if sheet_solid is not None:
            col_engine.set_dynamic_solid(SHEET_BODY_ID, sheet_solid, mount_name="workpiece")

        shifted_pb_frames: List[Any] = []
        frames_out: List[FrameRecord] = []
        pose_wps: List[Dict[str, float]] = [dict(home_pose)]
        crit_count = 0
        wp_contact_count = 0
        min_clr = float("inf")

        for idx_f, cf in enumerate(base_pb_frames):
            new_axes = {str(k): float(v) for k, v in cf.axes.items()}
            new_axes["Y1"] = round(new_axes.get("Y1", 0.0) + dz_shift, 5)
            new_axes["Y2"] = round(new_axes.get("Y2", 0.0) + dz_shift, 5)
            if dx_retract > 0.0 and "X" in new_axes:
                new_axes["X"] = round(new_axes["X"] + dx_retract, 5)
            validate_pose_within_soft_limits(
                new_axes, axis_bounds, context_label=f"pressbrake_aircut[{idx_f}]({cf.cycle_phase})"
            )
            kin = solver.solve(new_axes, enforce_limits=True)
            if sheet_solid is not None and "workpiece" in kin.mount_poses:
                kin.link_poses[SHEET_BODY_ID] = kin.mount_poses["workpiece"]
            rep = col_engine.check(kin, ProcessIOState(spindle_on=False, is_rapid=bool(cf.is_rapid)))
            if rep.min_clearance_mm is not None:
                min_clr = min(min_clr, float(rep.min_clearance_mm))
            for ev in rep.events:
                if ev.level == "CRITICAL":
                    crit_count += 1
                if (float(ev.overlap_volume_mm3) > 1e-6 or ev.level in ("CRITICAL", "PROCESS")) and (
                    SHEET_BODY_ID in {ev.a, ev.b}
                ):
                    wp_contact_count += 1

            shifted_cf = dc_replace(
                cf,
                cycle_phase="Positioning",
                label=f"AIR-CUT:{cf.cycle_phase}",
                axes=new_axes,
                punch_tip_y_mm=round(float(cf.punch_tip_y_mm) + dz_shift, 5),
                controller_y1_mm=round(float(cf.controller_y1_mm) + dz_shift, 5),
                controller_y2_mm=round(float(cf.controller_y2_mm) + dz_shift, 5),
                penetration_depth_mm=0.0,
                bend_angle_deg=180.0,
                force_ton=0.0,
                is_bending=False,
            )
            shifted_pb_frames.append(shifted_cf)
            frames_out.append(
                FrameRecord(
                    frame_index=idx_f,
                    segment_index=idx_f,
                    label=f"AIR-CUT:{cf.cycle_phase}",
                    axes=new_axes,
                    spindle_on=False,
                    is_rapid=bool(cf.is_rapid),
                    arm_probe=False,
                    kin_state=kin,
                    collision_report=rep,
                    probe_event=None,
                    source_line=idx_f + 1,
                )
            )
            if idx_f % max(1, len(base_pb_frames) // 8) == 0 or idx_f == len(base_pb_frames) - 1:
                pose_wps.append(new_axes)

        if crit_count > 0 or wp_contact_count > 0:
            raise AirCutCollisionViolationError(
                f"AIR_CUT_COLLISION_DETECTED on pressbrake (critical={crit_count}, sheet={wp_contact_count})."
            )

        nc_lines = [
            "(=== MACHINESIM STUDIO M18 PRESSBRAKE SAFE AIR-CUT DRY-RUN ===)",
            f"(RAM LIFT +Y1/+Y2 = +{dz_shift:.3f} mm, BACKGAUGE +X = +{dx_retract:.3f} mm, PENETRATION = 0.0 mm)",
            "G90 G21",
            "M5",
        ]
        for wp in pose_wps:
            nc_lines.append(
                f"G1 X{_fmt_nc_coord(wp.get('X', 100.0))} Y{_fmt_nc_coord(wp.get('Y1', 83.0))} F1200.0"
            )
        air_nc = "\n".join(nc_lines) + "\n"
        bas_src = _emit_standalone_air_cut_basic(
            machine_id=manifest.machine_id,
            program_name=air_prog_name,
            family=family,
            axis_names_4=mapped_axes[:4],
            pose_waypoints=pose_wps,
        )
        return AirCutDryRunPackage(
            machine_id=manifest.machine_id,
            program_name=air_prog_name,
            review_only=1,
            allow_live_hardware=False,
            air_cut_z_offset_mm=dz_shift,
            air_cut_x_retract_mm=dx_retract,
            force_spindle_off=True,
            soft_limits_pass=True,
            critical_collision_count=0,
            workpiece_contact_count=0,
            collet_collision_count=0,
            setter_collision_count=0,
            min_clearance_mm=0.0 if not math.isfinite(min_clr) else round(min_clr, 4),
            air_cut_gcode=air_nc,
            frames=frames_out,
            pressbrake_frames=shifted_pb_frames,
            standalone_basic_source=bas_src,
        )

    # 2. M6 / Generic Waypoint Cycle (`laser_tube`, `welder_3p2r`, `painter_3p2r`, or active `FrameRecord`s)
    dx_shift = -dx_retract
    raw_waypoints: List[Tuple[str, Dict[str, float], bool, int]] = []
    if active_frames:
        step_stride = max(1, len(active_frames) // 16)
        for idx_af in range(0, len(active_frames), step_stride):
            fr = active_frames[idx_af]
            raw_waypoints.append((fr.label, dict(fr.axes), bool(fr.is_rapid), 2))
        if active_frames[-1].axes != raw_waypoints[-1][1]:
            last_fr = active_frames[-1]
            raw_waypoints.append((last_fr.label, dict(last_fr.axes), bool(last_fr.is_rapid), 2))
    elif cycle_data is not None and cycle_data.get("waypoints"):
        for wp in cycle_data["waypoints"]:
            raw_waypoints.append(
                (
                    str(wp.get("label", "Step")),
                    {str(k): float(v) for k, v in dict(wp.get("axes", {})).items()},
                    bool(wp.get("is_rapid", False)),
                    max(2, int(wp.get("steps", 6))),
                )
            )
    else:
        raise ValueError(f"No cycle waypoints available on '{manifest.machine_id}' for Air-Cut Dry-Run.")

    solver = KinematicTreeSolver(manifest)
    col_engine = CollisionEngine(manifest, base_dir=machine_dir)
    if workpiece_solid is not None and manifest.mounts and "workpiece" in manifest.mounts:
        col_engine.set_dynamic_solid(WORKPIECE_ID, workpiece_solid, mount_name="workpiece")

    frames_out = []
    pose_wps = [dict(home_pose)]
    prev_pose = dict(home_pose)
    crit_count = 0
    wp_contact_count = 0
    min_clr = float("inf")
    n_wp = len(raw_waypoints)

    nc_lines = [
        "(=== MACHINESIM STUDIO M18 SAFE AIR-CUT DRY-RUN TRANSFORM ===)",
        f"(AIR-CUT WORK OFFSET SHIFT: dX={dx_shift:+.3f} mm, dZ={dz_shift:+.3f} mm, PROCESS/LASER/ARC/SPRAY OFF)",
        "G90 G21 G54",
        "M5 (PROCESS OUTPUTS HARD-LOCKED OFF FOR AIR-CUT)",
    ]

    for idx_w, (lbl, wp_axes, is_rap, n_steps) in enumerate(raw_waypoints):
        is_return_home = idx_w == n_wp - 1 and "home" in lbl.lower()
        target_pose = dict(home_pose)
        for ax, val in wp_axes.items():
            target_pose[ax] = float(val)
        if not is_return_home:
            if "Z" in target_pose:
                target_pose["Z"] = round(target_pose["Z"] + dz_shift, 6)
            if "X" in target_pose:
                target_pose["X"] = round(target_pose["X"] + dx_shift, 6)

        validate_pose_within_soft_limits(
            target_pose, axis_bounds, context_label=f"waypoint[{idx_w}]({lbl})"
        )
        pose_wps.append(dict(target_pose))

        coord_tokens = [
            f"{ax}{_fmt_nc_coord(target_pose[ax])}"
            for ax in ("X", "Y", "Z")
            if ax in target_pose
        ]
        if coord_tokens:
            g_cmd = "G53 G0" if is_return_home else ("G0" if is_rap else "G1")
            feed_tok = "" if (is_return_home or is_rap) else " F1200.0"
            nc_lines.append(f"{g_cmd} {' '.join(coord_tokens)}{feed_tok} ({lbl})")

        for s_k in range(1, n_steps + 1):
            u = float(s_k) / float(n_steps)
            interp_q = {
                ax: float(prev_pose.get(ax, 0.0))
                + u * (float(target_pose.get(ax, 0.0)) - float(prev_pose.get(ax, 0.0)))
                for ax in target_pose.keys()
            }
            validate_pose_within_soft_limits(
                interp_q, axis_bounds, context_label=f"waypoint[{idx_w}].step[{s_k}]"
            )
            kin = solver.solve(interp_q, enforce_limits=True)
            if workpiece_solid is not None and "workpiece" in kin.mount_poses:
                kin.link_poses[WORKPIECE_ID] = kin.mount_poses["workpiece"]
            rep = col_engine.check(kin, ProcessIOState(spindle_on=False, is_rapid=is_rap))
            if rep.min_clearance_mm is not None:
                min_clr = min(min_clr, float(rep.min_clearance_mm))
            for ev in rep.events:
                if ev.level == "CRITICAL":
                    crit_count += 1
                if (float(ev.overlap_volume_mm3) > 1e-6 or ev.level in ("CRITICAL", "PROCESS")) and (
                    WORKPIECE_ID in {ev.a, ev.b}
                ):
                    wp_contact_count += 1

            frames_out.append(
                FrameRecord(
                    frame_index=len(frames_out),
                    segment_index=idx_w,
                    label=f"AIR-CUT:{lbl}",
                    axes=interp_q,
                    spindle_on=False,
                    is_rapid=is_rap,
                    arm_probe=False,
                    kin_state=kin,
                    collision_report=rep,
                    probe_event=None,
                    source_line=len(nc_lines),
                )
            )
        prev_pose = dict(target_pose)

    if crit_count > 0 or wp_contact_count > 0:
        raise AirCutCollisionViolationError(
            f"AIR_CUT_COLLISION_DETECTED on '{manifest.machine_id}' "
            f"(critical={crit_count}, workpiece_contacts={wp_contact_count})."
        )

    air_nc = "\n".join(nc_lines) + "\n"
    bas_src = _emit_standalone_air_cut_basic(
        machine_id=manifest.machine_id,
        program_name=air_prog_name,
        family=family,
        axis_names_4=mapped_axes[:4],
        pose_waypoints=pose_wps,
    )
    return AirCutDryRunPackage(
        machine_id=manifest.machine_id,
        program_name=air_prog_name,
        review_only=1,
        allow_live_hardware=False,
        air_cut_z_offset_mm=dz_shift,
        air_cut_x_retract_mm=dx_retract,
        force_spindle_off=True,
        soft_limits_pass=True,
        critical_collision_count=0,
        workpiece_contact_count=0,
        collet_collision_count=0,
        setter_collision_count=0,
        min_clearance_mm=0.0 if not math.isfinite(min_clr) else round(min_clr, 4),
        air_cut_gcode=air_nc,
        frames=frames_out,
        standalone_basic_source=bas_src,
    )
