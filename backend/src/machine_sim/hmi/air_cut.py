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
from typing import Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

from pydantic import BaseModel, ConfigDict, Field, model_validator

from machine_sim.cam.endface_synthesizer import (
    Smc606MotionPlan,
    Smc606MotionSegment,
    compute_helical_t_profile_timing,
    compute_t_profile_timing,
)
from machine_sim.cam.smc600_basic_post import (
    LatchFamily,
    Smc600CompiledPackage,
    compile_smc600_basic_package,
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
    air_cut_plan: Smc606MotionPlan
    frames: List[FrameRecord] = Field(default_factory=list, exclude=True, repr=False)
    basic_package: Optional[Smc600CompiledPackage] = None
    pvt_package: Optional[Smc600PvtCompiledPackage] = None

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
            "total_frames": len(self.frames),
            "has_basic_package": self.basic_package is not None,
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
    in_machine_g53 = False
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
        in_machine_g53 = "G53" in upper_code or "RETURN_HOME" in comment_part.upper()

        # Replace probe commands G31 / G38.2 with dry-run G1 feed move
        code_part = re.sub(r"\bG38\.2\b|\bG31\b", "G1", code_part, flags=re.IGNORECASE)

        if force_spindle_off and _SPINDLE_ON_TOKEN_RE.search(code_part):
            code_part = _SPINDLE_ON_TOKEN_RE.sub("M5", code_part)
            comment_part = f"{comment_part} (AIR-CUT M5 LOCK)".rstrip()

        if not in_machine_g53:
            def _shift_match(m: re.Match[str]) -> str:
                ax_ch = m.group(1).upper()
                v = float(m.group(2))
                if ax_ch == "X":
                    v += dx_shift_mm
                elif ax_ch == "Z":
                    v += dz_shift_mm
                return f"{ax_ch}{v:.4f}".rstrip("0").rstrip(".") if "." in f"{v:.4f}" else f"{ax_ch}{v:.1f}"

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
            WORKPIECE_ID,
            diameter_mm=float(rec.effective_diameter_mm),
            length_mm=float(rec.effective_stickout_mm),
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

    for seg in transformed_segs:
        steps_k = 1 if seg.motion_domain == "stationary" else n_sub
        for s_i in range(1, steps_k + 1):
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
