"""7-Axis Electric Servo Pressbrake Bending Plugin, 8-Phase S-Curve Cycle & Safety Matrix (M5).

Implements:
- Exact kinematic air-bending & Y_punch_tip equations (`wire-protocol.v1.1.md` §4 & Spec 01 §5.1):
  - Open: Y_punch_tip = t + OpeningMm
  - Pinch (d = 0): Y_punch_tip = +t
  - Bending (d > 0): Y_sheet_outer_apex = -d, Y_punch_tip = -d + t / max(0.15, cos(theta_wing))
  - Air-bending inner hinge radius: Ri = 0.16 * V
- WithoutLinearScaleServoOaOb elastic compliance compensation (`Spec 01` §5.3).
- 8-phase S-curve cycle generator (`Preparing -> Positioning (with safe X retract) ->
  FastApproach (<= 100 mm/s) -> MuteTransition (4.0 mm above sheet) -> Bending (<= 10 mm/s) ->
  Dwell (I2t <= 1500 ms) -> Decompression (0.60 mm @ 4.0 mm/s with springback) ->
  Returning (<= 110 mm/s) -> Completed`) + pedal interrupts (`Released` / `EmergencyStop`).
- Articulated multi-flange `E22_sheet_metal` watertight `manifold3d.Manifold` & `0x01` binary mesh
  codec (`PressbrakeBendingPlugin` implementing `IProcessPlugin`), conserving sheet volume during
  folding and supporting prior flanges / box ears / self-intersection detection.
- All 12 mandatory `E01..E26` collision & `AOPD` guard matrix rules (`collision-and-safety.v1.1.md` §4).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import manifold3d as m3d
import numpy as np

from machine_sim.core.collision_engine import (
    OVERLAP_VOLUME_EPS_MM3,
    CollisionEngine,
    CollisionEvent,
    CollisionReport,
    ProcessIOState,
    compute_manifold_overlap,
)
from machine_sim.core.geometry_builder import (
    LinkSolid,
    manifold_to_trimesh,
    sample_surface_points,
)
from machine_sim.core.kinematic_tree import KinematicState
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.plugins.base_plugin import (
    IProcessPlugin,
    MeshData,
    ProcessStepOutput,
    encode_workpiece_mesh_binary,
    manifold_to_mesh_data,
)
from machine_sim.plugins.pressbrake_plasticity import (
    SheetMetalPlasticMemory,
    are_adjacent_sheet_components,
    build_multistep_sheet_manifolds,
)

SHEET_BODY_ID = "E22_sheet_metal"
SHEET_COLOR_HEX = "#EBC448"
MIN_FINGER_CENTER_DIST_MM = 85.0
MAX_DWELL_I2T_MS = 1500.0
PUNCH_TIP_PROCESS_TOLERANCE_MM = 0.05
DEFAULT_SPRINGBACK_DEG = 2.0
DEFAULT_PINCH_Y_MM = 150.0


# ---------------------------------------------------------------------------
# Exact Kinematic & Air-Bending Equations
# ---------------------------------------------------------------------------


def compute_inner_bend_radius_mm(v_opening_mm: float) -> float:
    """Air-bending inner hinge radius Ri = 0.16 * V (`wire-protocol.v1.1.md` §4)."""
    if v_opening_mm <= 0.0:
        raise ValueError(f"v_opening_mm must be > 0, got {v_opening_mm}")
    return 0.16 * float(v_opening_mm)


def compute_punch_tip_y_mm(
    thickness_mm: float,
    penetration_depth_mm: float,
    bend_angle_deg: float,
    *,
    opening_mm: float = 0.0,
) -> float:
    """Exact World-Y punch-tip height equation (`wire-protocol.v1.1.md` §4 & Spec 01 §5.1).

    - Open (d <= 0, opening_mm > 0): Y_punch_tip = t + opening_mm
    - Pinch (d == 0, opening_mm == 0): Y_punch_tip = +t
    - Bending (d > 0): Y_punch_tip = -d + t / max(0.15, cos(theta_wing))
      where theta_wing = (180 - alpha) / 2.
    """
    t = float(thickness_mm)
    d = float(penetration_depth_mm)
    if d <= 0.0:
        return t + max(0.0, float(opening_mm))
    alpha = max(15.0, min(180.0, float(bend_angle_deg)))
    theta_wing_rad = math.radians(0.5 * (180.0 - alpha))
    return -d + t / max(0.15, math.cos(theta_wing_rad))


def compute_bend_angle_from_penetration(
    penetration_depth_mm: float,
    max_penetration_mm: float,
    loaded_target_angle_deg: float,
) -> float:
    """Smooth air-bending inside angle alpha(d) in (15, 180] deg from penetration depth d."""
    d = max(0.0, float(penetration_depth_mm))
    if d <= 1e-9 or max_penetration_mm <= 1e-9:
        return 180.0
    loaded_alpha = max(15.0, min(179.9, float(loaded_target_angle_deg)))
    theta_max_rad = math.radians(0.5 * (180.0 - loaded_alpha))
    k_cal = math.tan(theta_max_rad) / float(max_penetration_mm)
    theta_rad = math.atan(k_cal * d)
    alpha = 180.0 - 2.0 * math.degrees(theta_rad)
    return max(15.0, min(180.0, alpha))


def estimate_bending_force_ton(
    thickness_mm: float,
    bend_length_mm: float,
    v_opening_mm: float,
    *,
    tensile_mpa: float = 400.0,
    max_machine_tonnage_ton: float = 32.0,
) -> float:
    """Estimate air-bending tonnage F_ton = 1.33 * sigma_u * L * t^2 / (1000 * V * g)."""
    if v_opening_mm <= 0.0 or thickness_mm <= 0.0 or bend_length_mm <= 0.0:
        return 0.0
    force_kn = 1.33 * float(tensile_mpa) * float(bend_length_mm) * (float(thickness_mm) ** 2) / (
        1000.0 * float(v_opening_mm)
    )
    force_ton = force_kn / 9.80665
    return min(float(max_machine_tonnage_ton), max(0.0, force_ton))


def compute_no_scale_compliance_mm(
    force_ton: float,
    compliance_mm_per_ton: float = 0.014,
    max_compensation_cap_mm: float = 2.0,
    y_feedback_mode: str = "WithLinearScale",
) -> float:
    """Elastic belt/C-frame compliance deflection compensation (`Spec 01` §5.3).

    Returns 0.0 in `WithLinearScale` mode, and `min(max_cap, compliance_mm_per_ton * force_ton)`
    in `WithoutLinearScaleServoOaOb` mode.
    """
    if y_feedback_mode != "WithoutLinearScaleServoOaOb":
        return 0.0
    raw = max(0.0, float(compliance_mm_per_ton) * max(0.0, float(force_ton)))
    return min(max(0.0, float(max_compensation_cap_mm)), raw)


# ---------------------------------------------------------------------------
# 8-Phase S-Curve Cycle Generator
# ---------------------------------------------------------------------------


@dataclass
class PressbrakeCycleFrame:
    """Single discrete simulation frame produced by the 8-phase S-curve cycle generator."""

    frame_index: int
    time_s: float
    bend_index: int
    cycle_phase: str
    label: str
    axes: Dict[str, float]
    controller_y1_mm: float
    controller_y2_mm: float
    ram_velocity_mm_s: float
    penetration_depth_mm: float
    bend_angle_deg: float
    punch_tip_y_mm: float
    bend_radius_mm: float
    pedal: str = "DownBend"
    safety_sto_latched: bool = False
    aopd_active: bool = False
    is_bending: bool = False
    is_rapid: bool = False
    compliance_comp_mm: float = 0.0
    force_ton: float = 0.0
    i2t_load_pct: float = 0.0
    active_fault_codes: List[str] = field(default_factory=list)
    sub_phase: str = "None"
    trigger_mode: str = "OperatorPedal"
    automation_handshake: Optional[Dict[str, bool]] = None
    sf1_angle_deg: float = 0.0
    sf2_angle_deg: float = 0.0
    commit_bend_after_frame: bool = False
    flip_part_after_commit: bool = False
    rehit_pass: int = 0


def _quintic_scurve(u: float) -> Tuple[float, float]:
    """Minimum-jerk quintic S-curve s(u) in [0, 1] and derivative s'(u) (peak 1.875 at u=0.5)."""
    u_c = max(0.0, min(1.0, float(u)))
    u2 = u_c * u_c
    u3 = u2 * u_c
    s = u3 * (10.0 + u_c * (-15.0 + 6.0 * u_c))
    ds = 30.0 * u2 * ((1.0 - u_c) ** 2)
    return s, ds


def _scurve_duration(
    distance_mm: float,
    v_limit_mm_s: float,
    acc_mm_s2: float,
    jerk_ms: float,
    min_duration_s: float = 0.04,
) -> float:
    """Compute S-curve segment duration guaranteeing peak velocity <= v_limit and peak accel <= acc."""
    dist = abs(float(distance_mm))
    if dist <= 1e-9:
        return min_duration_s
    v_lim = max(0.1, float(v_limit_mm_s))
    a_lim = max(10.0, float(acc_mm_s2))
    # For quintic s(u): max(s') = 1.875, max(s'') = 5.7735
    t_vel = 1.875 * dist / v_lim
    t_acc = math.sqrt(5.7735 * dist / a_lim)
    t_jerk = max(0.0, float(jerk_ms) / 1000.0) * 1.5
    return max(min_duration_s, t_vel, t_acc, t_jerk)


def _attr_or_key(obj: Any, name: str, default: Any = None) -> Any:
    if obj is None:
        return default
    if isinstance(obj, Mapping):
        return obj.get(name, default)
    return getattr(obj, name, default)


def generate_8phase_cycle(
    *,
    part: Any,
    punch: Any,
    die: Any,
    drive: Optional[Any] = None,
    calibration: Optional[Any] = None,
    pinch_y_mm: float = DEFAULT_PINCH_Y_MM,
    pedal_interrupt: Optional[Mapping[str, Any]] = None,
) -> List[PressbrakeCycleFrame]:
    """Generate the canonical 8-phase S-curve pressbrake cycle per Spec 01 §4.

    Phases per bend step:
      Preparing -> Positioning (with safe X retract when required) ->
      FastApproach (<= fastApproachSpeedMmS) -> MuteTransition (at t + defaultMuteOffsetMm) ->
      Bending (<= min(step.speedMmPerSec, maxWorkingSpeedMmS)) ->
      Dwell (I2t <= 1500 ms) -> Decompression (0.60 mm @ 4.0 mm/s with springback) ->
      Returning (<= fastReturnSpeedMmS) -> Completed.
    """
    thickness = float(_attr_or_key(part, "thicknessMm", 3.0))
    v_opening = float(_attr_or_key(die, "vOpeningMm", 24.0))
    bend_radius = compute_inner_bend_radius_mm(v_opening)
    bends = list(_attr_or_key(part, "bends", ()))
    if not bends:
        raise ValueError("PartProgramDto must contain at least one bend step")

    y_feedback_mode = str(_attr_or_key(drive, "yFeedbackMode", "WithLinearScale"))
    aopd_installed = bool(_attr_or_key(drive, "aopdLaserGuardInstalled", True))

    fast_approach_v = float(_attr_or_key(calibration, "fastApproachSpeedMmS", 100.0))
    mute_offset = float(_attr_or_key(calibration, "defaultMuteOffsetMm", 4.0))
    max_working_v = float(_attr_or_key(calibration, "maxWorkingSpeedMmS", 10.0))
    decomp_dist = float(_attr_or_key(calibration, "decompressionDistanceMm", 0.6))
    decomp_v = float(_attr_or_key(calibration, "decompressionSpeedMmS", 4.0))
    fast_return_v = float(_attr_or_key(calibration, "fastReturnSpeedMmS", 110.0))
    ram_acc = float(_attr_or_key(calibration, "ramAccMmS2", 800.0))
    ram_dec = float(_attr_or_key(calibration, "ramDecMmS2", 800.0))
    estop_dec = float(_attr_or_key(calibration, "eStopDecMmS2", 2000.0))
    jerk_ms = float(_attr_or_key(calibration, "sCurveJerkMs", 60.0))
    max_tonnage = float(_attr_or_key(calibration, "maxMachineTonnageTon", 32.0))
    compliance_mm_per_ton = float(_attr_or_key(calibration, "noScaleComplianceMmPerTon", 0.014))
    max_comp_cap = float(_attr_or_key(calibration, "maxCompensationCapMm", 2.0))

    interrupt_phase = str(pedal_interrupt.get("phase")) if pedal_interrupt else None
    interrupt_progress = float(pedal_interrupt.get("progress", 0.5)) if pedal_interrupt else 0.5
    interrupt_state = str(pedal_interrupt.get("state", "Released")) if pedal_interrupt else None
    interrupt_triggered = False

    frames: List[PressbrakeCycleFrame] = []
    time_s = 0.0

    # Track previous backgauge pose for safe X retract logic
    first_step = bends[0]
    curr_x = float(_attr_or_key(first_step, "backgaugeXMm", 100.0))
    curr_r = float(_attr_or_key(first_step, "backgaugeRMm", 20.0))
    curr_z1 = float(_attr_or_key(first_step, "fingerZ1Mm", 550.0))
    curr_z2 = float(_attr_or_key(first_step, "fingerZ2Mm", 1950.0))
    curr_crown = 0.0

    phase_to_sub_phase = {
        "Preparing": "WaitLoadAndTrigger",
        "Positioning": "WaitLoadAndTrigger",
        "FastApproach": "FastApproach",
        "MuteTransition": "MuteTransition",
        "Bending": "BendingPress",
        "Dwell": "Dwell",
        "Decompression": "Decompression",
        "Returning": "FastReturn",
        "Completed": "WaitUnloadHold",
    }

    def _append_frame(
        *,
        bend_idx: int,
        phase: str,
        label: str,
        y_tip: float,
        y1_corr: float,
        y2_corr: float,
        x_val: float,
        r_val: float,
        z1_val: float,
        z2_val: float,
        crown_val: float,
        ctrl_y1: float,
        ctrl_y2: float,
        ram_vel: float,
        pen_d: float,
        angle_deg: float,
        pedal: str,
        sto: bool,
        aopd_active: bool,
        is_bending: bool,
        is_rapid: bool,
        comp_mm: float,
        force_ton: float,
        i2t_pct: float,
        faults: Optional[List[str]] = None,
        commit_after: bool = False,
        flip_after: bool = False,
    ) -> None:
        frames.append(
            PressbrakeCycleFrame(
                frame_index=len(frames),
                time_s=round(time_s, 6),
                bend_index=bend_idx,
                cycle_phase=phase,
                label=label,
                axes={
                    "Y1": float(y_tip + y1_corr),
                    "Y2": float(y_tip + y2_corr),
                    "X": float(x_val),
                    "R": float(r_val),
                    "Z1": float(z1_val),
                    "Z2": float(z2_val),
                    "CROWN": float(crown_val),
                },
                controller_y1_mm=float(ctrl_y1),
                controller_y2_mm=float(ctrl_y2),
                ram_velocity_mm_s=float(ram_vel),
                penetration_depth_mm=float(pen_d),
                bend_angle_deg=float(angle_deg),
                punch_tip_y_mm=float(y_tip),
                bend_radius_mm=bend_radius,
                pedal=pedal,
                safety_sto_latched=sto,
                aopd_active=aopd_active,
                is_bending=is_bending,
                is_rapid=is_rapid,
                compliance_comp_mm=float(comp_mm),
                force_ton=float(force_ton),
                i2t_load_pct=float(i2t_pct),
                active_fault_codes=list(faults) if faults else [],
                sub_phase=phase_to_sub_phase.get(phase, "None"),
                commit_bend_after_frame=commit_after,
                flip_part_after_commit=flip_after,
            )
        )

    def _emit_interrupt(
        *,
        bend_idx: int,
        y_tip: float,
        y1_corr: float,
        y2_corr: float,
        x_val: float,
        r_val: float,
        z1_val: float,
        z2_val: float,
        crown_val: float,
        ctrl_y1: float,
        ctrl_y2: float,
        ram_vel: float,
        pen_d: float,
        angle_deg: float,
        comp_mm: float,
        force_ton: float,
    ) -> None:
        nonlocal time_s
        if interrupt_state == "EmergencyStop":
            dec = max(500.0, estop_dec)
            t_stop = max(0.02, abs(ram_vel) / dec)
            stop_dist = 0.5 * abs(ram_vel) * t_stop
            y_final = y_tip - math.copysign(stop_dist, -ram_vel) if ram_vel != 0.0 else y_tip
            ctrl_shift = y_final - y_tip
            time_s += t_stop
            _append_frame(
                bend_idx=bend_idx,
                phase="FaultStopped",
                label=f"Bend {bend_idx}: EmergencyStop -> STO Latched",
                y_tip=y_final,
                y1_corr=y1_corr,
                y2_corr=y2_corr,
                x_val=x_val,
                r_val=r_val,
                z1_val=z1_val,
                z2_val=z2_val,
                crown_val=crown_val,
                ctrl_y1=ctrl_y1 + ctrl_shift,
                ctrl_y2=ctrl_y2 + ctrl_shift,
                ram_vel=0.0,
                pen_d=pen_d,
                angle_deg=angle_deg,
                pedal="EmergencyStop",
                sto=True,
                aopd_active=False,
                is_bending=False,
                is_rapid=False,
                comp_mm=comp_mm,
                force_ton=0.0,
                i2t_pct=0.0,
                faults=["SAFETY_STO_LATCHED", "PEDAL_EMERGENCY_STOP"],
            )
        else:
            # Hold-to-run Released -> StopRequested (MC_Halt @ RamDec) -> Stopped
            dec = max(200.0, ram_dec)
            t_stop = max(0.04, abs(ram_vel) / dec)
            for k in (1, 2):
                frac = k / 2.0
                time_s += 0.5 * t_stop
                v_curr = ram_vel * (1.0 - frac)
                _append_frame(
                    bend_idx=bend_idx,
                    phase="StopRequested" if k == 1 else "Stopped",
                    label=f"Bend {bend_idx}: {'StopRequested' if k == 1 else 'Stopped (Pedal Released)'}",
                    y_tip=y_tip,
                    y1_corr=y1_corr,
                    y2_corr=y2_corr,
                    x_val=x_val,
                    r_val=r_val,
                    z1_val=z1_val,
                    z2_val=z2_val,
                    crown_val=crown_val,
                    ctrl_y1=ctrl_y1,
                    ctrl_y2=ctrl_y2,
                    ram_vel=v_curr,
                    pen_d=pen_d,
                    angle_deg=angle_deg,
                    pedal="Released",
                    sto=False,
                    aopd_active=False,
                    is_bending=False,
                    is_rapid=False,
                    comp_mm=comp_mm,
                    force_ton=force_ton * (1.0 - frac),
                    i2t_pct=0.0,
                )

    for step in bends:
        bend_idx = int(_attr_or_key(step, "bendIndex", 1))
        target_angle = float(_attr_or_key(step, "targetAngleDeg", 90.0))
        bend_len = float(_attr_or_key(step, "bendLengthMm", 1600.0))
        target_x = float(_attr_or_key(step, "backgaugeXMm", 100.0))
        target_r = float(_attr_or_key(step, "backgaugeRMm", 20.0))
        target_z1 = float(_attr_or_key(step, "fingerZ1Mm", 550.0))
        target_z2 = float(_attr_or_key(step, "fingerZ2Mm", 1950.0))
        opening_mm = float(_attr_or_key(step, "openingMm", 80.0))
        step_speed = float(_attr_or_key(step, "speedMmPerSec", 10.0))
        dwell_ms = min(MAX_DWELL_I2T_MS, max(0.0, float(_attr_or_key(step, "dwellMs", 250.0))))
        y1_corr = float(_attr_or_key(step, "y1IndepCorrMm", 0.0))
        y2_corr = float(_attr_or_key(step, "y2IndepCorrMm", 0.0))

        calc = _attr_or_key(step, "calculation", None)
        unloaded_angle = float(_attr_or_key(calc, "unloadedAngleDeg", target_angle))
        loaded_angle = max(15.0, unloaded_angle - DEFAULT_SPRINGBACK_DEG)
        d_target = float(_attr_or_key(calc, "penetrationDepthMm", 0.0))
        if d_target <= 0.0:
            # Analytical V-die air-bending depth approximation when calculation omitted
            theta_t = math.radians(0.5 * (180.0 - unloaded_angle))
            d_target = max(0.5, 0.5 * v_opening * math.tan(theta_t) * 0.45)
        target_crown = float(_attr_or_key(calc, "crowningMm", 0.12))

        step_pinch_y = pinch_y_mm
        calc_y_left = _attr_or_key(calc, "targetYLeftMm", None)
        if calc_y_left is not None:
            step_pinch_y = float(calc_y_left) + d_target

        working_v = min(max(0.5, step_speed), max_working_v)
        peak_force_ton = estimate_bending_force_ton(
            thickness, bend_len, v_opening, max_machine_tonnage_ton=max_tonnage
        )
        peak_comp_mm = compute_no_scale_compliance_mm(
            peak_force_ton,
            compliance_mm_per_ton,
            max_comp_cap,
            y_feedback_mode,
        )

        y_open = compute_punch_tip_y_mm(thickness, 0.0, 180.0, opening_mm=opening_mm)
        y_mute = thickness + mute_offset
        y_pinch = compute_punch_tip_y_mm(thickness, 0.0, 180.0, opening_mm=0.0)
        y_bdc = compute_punch_tip_y_mm(thickness, d_target, loaded_angle)

        ctrl_y_open = step_pinch_y + opening_mm
        ctrl_y_mute = step_pinch_y + mute_offset
        ctrl_y_pinch = step_pinch_y

        # --- Phase 1: Preparing (20 ms) ---
        for k in range(2):
            if k > 0:
                time_s += 0.02
            _append_frame(
                bend_idx=bend_idx,
                phase="Preparing",
                label=f"Bend {bend_idx}: Preparing Recipe",
                y_tip=y_open,
                y1_corr=0.0,
                y2_corr=0.0,
                x_val=curr_x,
                r_val=curr_r,
                z1_val=curr_z1,
                z2_val=curr_z2,
                crown_val=curr_crown,
                ctrl_y1=ctrl_y_open,
                ctrl_y2=ctrl_y_open,
                ram_vel=0.0,
                pen_d=0.0,
                angle_deg=180.0,
                pedal="ReadyMid",
                sto=False,
                aopd_active=False,
                is_bending=False,
                is_rapid=False,
                comp_mm=0.0,
                force_ton=0.0,
                i2t_pct=5.0,
            )

        # --- Phase 2: Positioning (with Safe Backgauge X Retract if needed) ---
        needs_safe_retract = (
            abs(target_r - curr_r) > 30.0
            or abs(target_z1 - curr_z1) > 50.0
            or abs(target_z2 - curr_z2) > 50.0
        ) and min(curr_x, target_x) < 120.0

        pos_subsegments: List[Tuple[str, float, float, float, float, float, int]] = []
        if needs_safe_retract:
            safe_x = max(curr_x, target_x, 180.0)
            pos_subsegments.append(("Safe X Retract", safe_x, curr_r, curr_z1, curr_z2, curr_crown, 4))
            pos_subsegments.append(("Move R/Z1/Z2", safe_x, target_r, target_z1, target_z2, target_crown, 4))
            pos_subsegments.append(("Advance X", target_x, target_r, target_z1, target_z2, target_crown, 4))
        else:
            pos_subsegments.append(("Position Backgauge", target_x, target_r, target_z1, target_z2, target_crown, 6))

        for sub_label, gx, gr, gz1, gz2, gcrown, n_sub in pos_subsegments:
            x0, r0, z10, z20, c0 = curr_x, curr_r, curr_z1, curr_z2, curr_crown
            seg_dt = 0.04
            for step_k in range(1, n_sub + 1):
                s, _ = _quintic_scurve(step_k / n_sub)
                time_s += seg_dt
                curr_x = x0 + (gx - x0) * s
                curr_r = r0 + (gr - r0) * s
                curr_z1 = z10 + (gz1 - z10) * s
                curr_z2 = z20 + (gz2 - z20) * s
                curr_crown = c0 + (gcrown - c0) * s
                _append_frame(
                    bend_idx=bend_idx,
                    phase="Positioning",
                    label=f"Bend {bend_idx}: Positioning ({sub_label})",
                    y_tip=y_open,
                    y1_corr=0.0,
                    y2_corr=0.0,
                    x_val=curr_x,
                    r_val=curr_r,
                    z1_val=curr_z1,
                    z2_val=curr_z2,
                    crown_val=curr_crown,
                    ctrl_y1=ctrl_y_open,
                    ctrl_y2=ctrl_y_open,
                    ram_vel=0.0,
                    pen_d=0.0,
                    angle_deg=180.0,
                    pedal="ReadyMid",
                    sto=False,
                    aopd_active=False,
                    is_bending=False,
                    is_rapid=False,
                    comp_mm=0.0,
                    force_ton=0.0,
                    i2t_pct=10.0,
                )

        # --- Phase 3: FastApproach (Y_open -> Y_mute @ <= fastApproachSpeedMmS) ---
        dist_fast = max(0.0, y_open - y_mute)
        dur_fast = _scurve_duration(dist_fast, fast_approach_v, ram_acc, jerk_ms, min_duration_s=0.10)
        n_fast = 12
        for k in range(1, n_fast + 1):
            u = k / n_fast
            s, ds = _quintic_scurve(u)
            time_s += dur_fast / n_fast
            y_curr = y_open - dist_fast * s
            ctrl_y = ctrl_y_open - dist_fast * s
            vel_curr = -dist_fast * ds / dur_fast
            _append_frame(
                bend_idx=bend_idx,
                phase="FastApproach",
                label=f"Bend {bend_idx}: FastApproach",
                y_tip=y_curr,
                y1_corr=0.0,
                y2_corr=0.0,
                x_val=curr_x,
                r_val=curr_r,
                z1_val=curr_z1,
                z2_val=curr_z2,
                crown_val=curr_crown,
                ctrl_y1=ctrl_y,
                ctrl_y2=ctrl_y,
                ram_vel=vel_curr,
                pen_d=0.0,
                angle_deg=180.0,
                pedal="DownBend",
                sto=False,
                aopd_active=aopd_installed,
                is_bending=False,
                is_rapid=True,
                comp_mm=0.0,
                force_ton=0.0,
                i2t_pct=20.0,
            )
            if interrupt_phase == "FastApproach" and u >= interrupt_progress:
                _emit_interrupt(
                    bend_idx=bend_idx,
                    y_tip=y_curr,
                    y1_corr=0.0,
                    y2_corr=0.0,
                    x_val=curr_x,
                    r_val=curr_r,
                    z1_val=curr_z1,
                    z2_val=curr_z2,
                    crown_val=curr_crown,
                    ctrl_y1=ctrl_y,
                    ctrl_y2=ctrl_y,
                    ram_vel=vel_curr,
                    pen_d=0.0,
                    angle_deg=180.0,
                    comp_mm=0.0,
                    force_ton=0.0,
                )
                interrupt_triggered = True
                break
        if interrupt_triggered:
            break

        # --- Phase 4: MuteTransition (Y_mute = t + 4.0 -> Y_pinch = +t) ---
        dist_mute = max(0.0, y_mute - y_pinch)
        dur_mute = _scurve_duration(dist_mute, working_v, ram_dec, jerk_ms, min_duration_s=0.08)
        n_mute = 5
        for k in range(1, n_mute + 1):
            u = k / n_mute
            s, ds = _quintic_scurve(u)
            time_s += dur_mute / n_mute
            y_curr = y_mute - dist_mute * s
            ctrl_y = ctrl_y_mute - dist_mute * s
            vel_curr = -dist_mute * ds / dur_mute
            # AOPD stays active at top of MuteTransition and mutes cleanly once below Mute Point
            is_pre_mute = y_curr > (y_mute - 0.5)
            _append_frame(
                bend_idx=bend_idx,
                phase="MuteTransition",
                label=f"Bend {bend_idx}: MuteTransition",
                y_tip=y_curr,
                y1_corr=0.0,
                y2_corr=0.0,
                x_val=curr_x,
                r_val=curr_r,
                z1_val=curr_z1,
                z2_val=curr_z2,
                crown_val=curr_crown,
                ctrl_y1=ctrl_y,
                ctrl_y2=ctrl_y,
                ram_vel=vel_curr,
                pen_d=0.0,
                angle_deg=180.0,
                pedal="DownBend",
                sto=False,
                aopd_active=(aopd_installed and is_pre_mute),
                is_bending=False,
                is_rapid=False,
                comp_mm=0.0,
                force_ton=0.0,
                i2t_pct=25.0,
            )
            if interrupt_phase == "MuteTransition" and u >= interrupt_progress:
                _emit_interrupt(
                    bend_idx=bend_idx,
                    y_tip=y_curr,
                    y1_corr=0.0,
                    y2_corr=0.0,
                    x_val=curr_x,
                    r_val=curr_r,
                    z1_val=curr_z1,
                    z2_val=curr_z2,
                    crown_val=curr_crown,
                    ctrl_y1=ctrl_y,
                    ctrl_y2=ctrl_y,
                    ram_vel=vel_curr,
                    pen_d=0.0,
                    angle_deg=180.0,
                    comp_mm=0.0,
                    force_ton=0.0,
                )
                interrupt_triggered = True
                break
        if interrupt_triggered:
            break

        # --- Phase 5: Bending (d: 0 -> d_target @ <= working_v, exact Y_punch_tip equation) ---
        # Account for non-linear Y_punch_tip(d) so max |dY/dt| <= working_v strictly
        tip_travel_bend = abs(y_pinch - y_bdc)
        dur_bend = max(
            _scurve_duration(d_target, working_v, ram_acc, jerk_ms, min_duration_s=0.12),
            _scurve_duration(tip_travel_bend, working_v, ram_acc, jerk_ms, min_duration_s=0.12),
        )
        n_bend = 16
        prev_y_tip = y_pinch
        dt_bend = dur_bend / n_bend
        for k in range(1, n_bend + 1):
            u = k / n_bend
            s, _ = _quintic_scurve(u)
            time_s += dt_bend
            d_curr = d_target * s
            alpha_curr = compute_bend_angle_from_penetration(d_curr, d_target, loaded_angle)
            y_curr = compute_punch_tip_y_mm(thickness, d_curr, alpha_curr)
            vel_curr = (y_curr - prev_y_tip) / dt_bend
            # Clamp numerical differentiation edge spikes strictly inside working_v
            if abs(vel_curr) > working_v:
                vel_curr = math.copysign(working_v, vel_curr)
            prev_y_tip = y_curr

            force_curr = peak_force_ton * math.sin(0.5 * math.pi * s)
            comp_curr = compute_no_scale_compliance_mm(
                force_curr, compliance_mm_per_ton, max_comp_cap, y_feedback_mode
            )
            # In WithoutLinearScaleServoOaOb, motor commands deeper by comp_curr so sheet hits d_curr
            ctrl_y1 = ctrl_y_pinch - d_curr - comp_curr + y1_corr * s
            ctrl_y2 = ctrl_y_pinch - d_curr - comp_curr + y2_corr * s
            _append_frame(
                bend_idx=bend_idx,
                phase="Bending",
                label=f"Bend {bend_idx}: Bending ({alpha_curr:.1f} deg)",
                y_tip=y_curr,
                y1_corr=y1_corr * s,
                y2_corr=y2_corr * s,
                x_val=curr_x,
                r_val=curr_r,
                z1_val=curr_z1,
                z2_val=curr_z2,
                crown_val=curr_crown,
                ctrl_y1=ctrl_y1,
                ctrl_y2=ctrl_y2,
                ram_vel=vel_curr,
                pen_d=d_curr,
                angle_deg=alpha_curr,
                pedal="DownBend",
                sto=False,
                aopd_active=False,  # Muted below Mute Point!
                is_bending=True,
                is_rapid=False,
                comp_mm=comp_curr,
                force_ton=force_curr,
                i2t_pct=40.0 + 55.0 * s,
            )
            if interrupt_phase == "Bending" and u >= interrupt_progress:
                _emit_interrupt(
                    bend_idx=bend_idx,
                    y_tip=y_curr,
                    y1_corr=y1_corr * s,
                    y2_corr=y2_corr * s,
                    x_val=curr_x,
                    r_val=curr_r,
                    z1_val=curr_z1,
                    z2_val=curr_z2,
                    crown_val=curr_crown,
                    ctrl_y1=ctrl_y1,
                    ctrl_y2=ctrl_y2,
                    ram_vel=vel_curr,
                    pen_d=d_curr,
                    angle_deg=alpha_curr,
                    comp_mm=comp_curr,
                    force_ton=force_curr,
                )
                interrupt_triggered = True
                break
        if interrupt_triggered:
            break

        # --- Phase 6: Dwell (Hold at BDC, I2t ceiling <= 1500 ms) ---
        dur_dwell = max(0.05, dwell_ms / 1000.0)
        n_dwell = 4
        ctrl_y1_bdc = ctrl_y_pinch - d_target - peak_comp_mm + y1_corr
        ctrl_y2_bdc = ctrl_y_pinch - d_target - peak_comp_mm + y2_corr
        for k in range(1, n_dwell + 1):
            frac = k / n_dwell
            if k > 1:
                time_s += dur_dwell / (n_dwell - 1)
            _append_frame(
                bend_idx=bend_idx,
                phase="Dwell",
                label=f"Bend {bend_idx}: Dwell BDC ({int(dwell_ms)} ms)",
                y_tip=y_bdc,
                y1_corr=y1_corr,
                y2_corr=y2_corr,
                x_val=curr_x,
                r_val=curr_r,
                z1_val=curr_z1,
                z2_val=curr_z2,
                crown_val=curr_crown,
                ctrl_y1=ctrl_y1_bdc,
                ctrl_y2=ctrl_y2_bdc,
                ram_vel=0.0,
                pen_d=d_target,
                angle_deg=loaded_angle,
                pedal="DownBend",
                sto=False,
                aopd_active=False,
                is_bending=True,
                is_rapid=False,
                comp_mm=peak_comp_mm,
                force_ton=peak_force_ton,
                i2t_pct=min(130.0, 95.0 + 30.0 * frac * (dur_dwell / 1.5)),
            )

        # --- Phase 7: Decompression (0.60 mm @ 4.0 mm/s with springback release) ---
        dur_decomp = _scurve_duration(decomp_dist, decomp_v, ram_acc, jerk_ms, min_duration_s=0.10)
        n_decomp = 6
        y_decomp_end = y_bdc + decomp_dist
        for k in range(1, n_decomp + 1):
            u = k / n_decomp
            s, ds = _quintic_scurve(u)
            time_s += dur_decomp / n_decomp
            y_curr = y_bdc + decomp_dist * s
            vel_curr = decomp_dist * ds / dur_decomp
            # Springback relaxation from loaded_angle -> unloaded_angle
            alpha_curr = loaded_angle + (unloaded_angle - loaded_angle) * s
            force_curr = peak_force_ton * (1.0 - s)
            comp_curr = peak_comp_mm * (1.0 - s)
            ctrl_y1 = ctrl_y1_bdc + (decomp_dist + peak_comp_mm) * s
            ctrl_y2 = ctrl_y2_bdc + (decomp_dist + peak_comp_mm) * s
            _append_frame(
                bend_idx=bend_idx,
                phase="Decompression",
                label=f"Bend {bend_idx}: Decompression (Springback -> {alpha_curr:.1f} deg)",
                y_tip=y_curr,
                y1_corr=y1_corr * (1.0 - s),
                y2_corr=y2_corr * (1.0 - s),
                x_val=curr_x,
                r_val=curr_r,
                z1_val=curr_z1,
                z2_val=curr_z2,
                crown_val=curr_crown,
                ctrl_y1=ctrl_y1,
                ctrl_y2=ctrl_y2,
                ram_vel=vel_curr,
                pen_d=max(0.0, d_target - decomp_dist * s),
                angle_deg=alpha_curr,
                pedal="DownBend",
                sto=False,
                aopd_active=False,
                is_bending=True,
                is_rapid=False,
                comp_mm=comp_curr,
                force_ton=force_curr,
                i2t_pct=95.0 * (1.0 - s),
            )

        # --- Phase 8: Returning (Y_decomp_end -> Y_open @ <= fastReturnSpeedMmS) ---
        dist_ret = max(0.0, y_open - y_decomp_end)
        dur_ret = _scurve_duration(dist_ret, fast_return_v, ram_acc, jerk_ms, min_duration_s=0.10)
        n_ret = 10
        ctrl_y_ret_start = ctrl_y_pinch - d_target + decomp_dist
        for k in range(1, n_ret + 1):
            u = k / n_ret
            s, ds = _quintic_scurve(u)
            time_s += dur_ret / n_ret
            y_curr = y_decomp_end + dist_ret * s
            ctrl_y = ctrl_y_ret_start + (ctrl_y_open - ctrl_y_ret_start) * s
            vel_curr = dist_ret * ds / dur_ret
            _append_frame(
                bend_idx=bend_idx,
                phase="Returning",
                label=f"Bend {bend_idx}: Returning",
                y_tip=y_curr,
                y1_corr=0.0,
                y2_corr=0.0,
                x_val=curr_x,
                r_val=curr_r,
                z1_val=curr_z1,
                z2_val=curr_z2,
                crown_val=curr_crown,
                ctrl_y1=ctrl_y,
                ctrl_y2=ctrl_y,
                ram_vel=vel_curr,
                pen_d=max(0.0, d_target - decomp_dist),
                angle_deg=unloaded_angle,
                pedal="DownBend",
                sto=False,
                aopd_active=False,
                is_bending=False,
                is_rapid=True,
                comp_mm=0.0,
                force_ton=0.0,
                i2t_pct=15.0 * (1.0 - s),
            )

        # --- Completed ---
        time_s += 0.02
        _append_frame(
            bend_idx=bend_idx,
            phase="Completed",
            label=f"Bend {bend_idx}: Completed ({unloaded_angle:.1f} deg)",
            y_tip=y_open,
            y1_corr=0.0,
            y2_corr=0.0,
            x_val=curr_x,
            r_val=curr_r,
            z1_val=curr_z1,
            z2_val=curr_z2,
            crown_val=curr_crown,
            ctrl_y1=ctrl_y_open,
            ctrl_y2=ctrl_y_open,
            ram_vel=0.0,
            pen_d=0.0,
            angle_deg=unloaded_angle,
            pedal="ReadyMid",
            sto=False,
            aopd_active=False,
            is_bending=False,
            is_rapid=False,
            comp_mm=0.0,
            force_ton=0.0,
            i2t_pct=0.0,
            commit_after=True,
            flip_after=bool(_attr_or_key(step, "flipPart", False)),
        )

    return frames


def _normalize_recipe_steps(
    *,
    part: Optional[Any],
    punch: Optional[Any],
    die: Optional[Any],
    step_recipes: Optional[Sequence[Any]],
    pinch_y_mm: float,
) -> Tuple[float, float, List[Dict[str, Any]]]:
    """Normalize either `(part, punch, die)` or `Smc606StepRecipeDto[]` into step dicts."""
    if step_recipes:
        steps: List[Dict[str, Any]] = []
        thickness = 3.0
        v_opening = 24.0
        for idx, rec in enumerate(step_recipes, start=1):
            t_um = float(_attr_or_key(rec, "sheetThicknessUm", 3000) or 3000)
            v_um = float(_attr_or_key(rec, "dieVOpeningUm", 24000) or 24000)
            if idx == 1:
                thickness = max(0.5, t_um / 1000.0)
                v_opening = max(4.0, v_um / 1000.0)
            slots = list(_attr_or_key(rec, "slotTargetPosUm", ()) or ())
            while len(slots) < 16:
                slots.append(0)
            y1_target_mm = float(slots[0]) / 1000.0
            y2_target_mm = float(slots[1]) / 1000.0 if slots[1] != 0 else y1_target_mm
            x_mm = float(slots[2]) / 1000.0
            r_mm = float(slots[3]) / 1000.0
            z1_mm = float(slots[4]) / 1000.0 if slots[4] != 0 else 550.0
            z2_mm = float(slots[5]) / 1000.0 if slots[5] != 0 else 1950.0
            crown_mm = float(slots[6]) / 1000.0
            x2_mm = float(slots[7]) / 1000.0 if slots[7] != 0 else None
            r2_mm = float(slots[8]) / 1000.0 if slots[8] != 0 else None
            pinch_y = float(_attr_or_key(rec, "pinchPointYUm", int(pinch_y_mm * 1000)) or int(pinch_y_mm * 1000)) / 1000.0
            mute_y = float(_attr_or_key(rec, "muteYUm", int((pinch_y + 4.0) * 1000)) or int((pinch_y + 4.0) * 1000)) / 1000.0
            ret_y = float(_attr_or_key(rec, "returnYUm", int((pinch_y + 80.0) * 1000)) or int((pinch_y + 80.0) * 1000)) / 1000.0
            d_target = max(0.5, pinch_y - 0.5 * (y1_target_mm + y2_target_mm))
            retract_x_mm = max(0.0, float(_attr_or_key(rec, "backgaugeRetractXUm", 0) or 0) / 1000.0)
            press_speed = max(0.5, float(_attr_or_key(rec, "pressSpeedUmS", 10000) or 10000) / 1000.0)
            dwell_ms = min(MAX_DWELL_I2T_MS, max(0.0, float(_attr_or_key(rec, "dwellMs", 200) or 200)))
            decomp_dist = max(0.1, float(_attr_or_key(rec, "decompDistUm", 600) or 600) / 1000.0)
            decomp_speed = max(0.5, float(_attr_or_key(rec, "decompSpeedUmS", 4000) or 4000) / 1000.0)
            trig_mode = str(_attr_or_key(rec, "triggerMode", "OperatorPedal") or "OperatorPedal")
            pinch_pause = bool(_attr_or_key(rec, "pinchPauseEnable", False))
            steps.append(
                {
                    "bendIndex": int(_attr_or_key(rec, "recipeSeqId", idx) or idx),
                    "targetAngleDeg": 90.0,
                    "unloadedAngleDeg": 90.0,
                    "bendLengthMm": 1600.0,
                    "backgaugeXMm": x_mm,
                    "backgaugeX2Mm": x2_mm,
                    "backgaugeRMm": r_mm,
                    "backgaugeR2Mm": r2_mm,
                    "fingerZ1Mm": z1_mm,
                    "fingerZ2Mm": z2_mm,
                    "openingMm": max(10.0, ret_y - pinch_y),
                    "muteOffsetMm": max(1.0, mute_y - pinch_y),
                    "speedMmPerSec": press_speed,
                    "dwellMs": dwell_ms,
                    "decompDistMm": decomp_dist,
                    "decompSpeedMmS": decomp_speed,
                    "y1IndepCorrMm": 0.0,
                    "y2IndepCorrMm": y2_target_mm - y1_target_mm,
                    "penetrationDepthMm": d_target,
                    "crowningMm": crown_mm,
                    "stepPinchY": pinch_y,
                    "backgaugeRetractXMm": retract_x_mm,
                    "pinchPauseEnable": pinch_pause,
                    "angleCheckReHitEnable": bool(_attr_or_key(rec, "angleCheckReHitEnable", False)),
                    "sheetFollowerEnable": bool(_attr_or_key(rec, "sheetFollowerEnable", False)),
                    "triggerMode": trig_mode,
                    "flipPart": bool(_attr_or_key(rec, "flipPart", False)),
                }
            )
        return thickness, v_opening, steps

    if part is None:
        raise ValueError("Either `part` or `step_recipes` must be provided")
    thickness = float(_attr_or_key(part, "thicknessMm", 3.0))
    v_opening = float(_attr_or_key(die, "vOpeningMm", 24.0))
    raw_bends = list(_attr_or_key(part, "bends", ()))
    if not raw_bends:
        raise ValueError("PartProgramDto must contain at least one bend step")

    steps = []
    for step in raw_bends:
        bend_idx = int(_attr_or_key(step, "bendIndex", 1))
        target_angle = float(_attr_or_key(step, "targetAngleDeg", 90.0))
        calc = _attr_or_key(step, "calculation", None)
        unloaded_angle = float(_attr_or_key(calc, "unloadedAngleDeg", target_angle) or target_angle)
        d_target = float(_attr_or_key(calc, "penetrationDepthMm", 0.0) or 0.0)
        if d_target <= 0.0:
            theta_t = math.radians(0.5 * (180.0 - unloaded_angle))
            d_target = max(0.5, 0.5 * v_opening * math.tan(theta_t) * 0.45)
        step_pinch_y = pinch_y_mm
        calc_y_left = _attr_or_key(calc, "targetYLeftMm", None)
        if calc_y_left is not None:
            step_pinch_y = float(calc_y_left) + d_target
        steps.append(
            {
                "bendIndex": bend_idx,
                "targetAngleDeg": target_angle,
                "unloadedAngleDeg": unloaded_angle,
                "bendLengthMm": float(_attr_or_key(step, "bendLengthMm", 1600.0)),
                "backgaugeXMm": float(_attr_or_key(step, "backgaugeXMm", 100.0)),
                "backgaugeX2Mm": _attr_or_key(step, "backgaugeX2Mm", None),
                "backgaugeRMm": float(_attr_or_key(step, "backgaugeRMm", 20.0)),
                "backgaugeR2Mm": _attr_or_key(step, "backgaugeR2Mm", None),
                "fingerZ1Mm": float(_attr_or_key(step, "fingerZ1Mm", 550.0)),
                "fingerZ2Mm": float(_attr_or_key(step, "fingerZ2Mm", 1950.0)),
                "openingMm": float(_attr_or_key(step, "openingMm", 80.0)),
                "muteOffsetMm": None,
                "speedMmPerSec": float(_attr_or_key(step, "speedMmPerSec", 10.0)),
                "dwellMs": min(MAX_DWELL_I2T_MS, max(0.0, float(_attr_or_key(step, "dwellMs", 250.0)))),
                "decompDistMm": None,
                "decompSpeedMmS": None,
                "y1IndepCorrMm": float(_attr_or_key(step, "y1IndepCorrMm", 0.0) or 0.0),
                "y2IndepCorrMm": float(_attr_or_key(step, "y2IndepCorrMm", 0.0) or 0.0),
                "penetrationDepthMm": d_target,
                "crowningMm": float(_attr_or_key(calc, "crowningMm", 0.12) or 0.12),
                "stepPinchY": step_pinch_y,
                "backgaugeRetractXMm": max(0.0, float(_attr_or_key(step, "backgaugeRetractXMm", 0.0) or 0.0)),
                "pinchPauseEnable": bool(_attr_or_key(step, "pinchPauseEnable", False)),
                "angleCheckReHitEnable": bool(_attr_or_key(step, "angleCheckReHitEnable", False)),
                "sheetFollowerEnable": bool(_attr_or_key(step, "sheetFollowerEnable", False)),
                "triggerMode": str(_attr_or_key(step, "triggerMode", "OperatorPedal") or "OperatorPedal"),
                "flipPart": bool(_attr_or_key(step, "flipPart", False)),
            }
        )
    return thickness, v_opening, steps


def generate_10phase_multistep_cycle(
    *,
    part: Optional[Any] = None,
    punch: Optional[Any] = None,
    die: Optional[Any] = None,
    drive: Optional[Any] = None,
    calibration: Optional[Any] = None,
    step_recipes: Optional[Sequence[Any]] = None,
    pinch_y_mm: float = DEFAULT_PINCH_Y_MM,
    pedal_interrupt: Optional[Mapping[str, Any]] = None,
) -> List[PressbrakeCycleFrame]:
    """Generate the v1.3.0 10-phase multi-step S-curve cycle (`M4-U3` §2.1 & §3.1).

    Supports both `PressbrakeProgramRequest` (`part/punch/die`) and `Smc606StepRecipeDto[]`,
    covering all 13 `SubPhase` states, `BackgaugeRetractX` at `PinchPointClamp`,
    `AngleCheckReHit` with `SheetMetalPlasticMemory`, synchronized `SF1/SF2` front sheet
    followers, `H1-H3` automation cell handshake flags, and multi-step bend commit markers.
    """
    thickness, v_opening, steps = _normalize_recipe_steps(
        part=part,
        punch=punch,
        die=die,
        step_recipes=step_recipes,
        pinch_y_mm=pinch_y_mm,
    )
    bend_radius = compute_inner_bend_radius_mm(v_opening)

    y_feedback_mode = str(_attr_or_key(drive, "yFeedbackMode", "WithLinearScale"))
    aopd_installed = bool(_attr_or_key(drive, "aopdLaserGuardInstalled", True))

    fast_approach_v = float(_attr_or_key(calibration, "fastApproachSpeedMmS", 100.0))
    default_mute_offset = float(_attr_or_key(calibration, "defaultMuteOffsetMm", 4.0))
    max_working_v = float(_attr_or_key(calibration, "maxWorkingSpeedMmS", 10.0))
    default_decomp_dist = float(_attr_or_key(calibration, "decompressionDistanceMm", 0.6))
    default_decomp_v = float(_attr_or_key(calibration, "decompressionSpeedMmS", 4.0))
    fast_return_v = float(_attr_or_key(calibration, "fastReturnSpeedMmS", 110.0))
    ram_acc = float(_attr_or_key(calibration, "ramAccMmS2", 800.0))
    ram_dec = float(_attr_or_key(calibration, "ramDecMmS2", 800.0))
    jerk_ms = float(_attr_or_key(calibration, "sCurveJerkMs", 60.0))
    max_tonnage = float(_attr_or_key(calibration, "maxMachineTonnageTon", 32.0))
    compliance_mm_per_ton = float(_attr_or_key(calibration, "noScaleComplianceMmPerTon", 0.014))
    max_comp_cap = float(_attr_or_key(calibration, "maxCompensationCapMm", 2.0))

    frames: List[PressbrakeCycleFrame] = []
    time_s = 0.0

    first = steps[0]
    curr_x = float(first["backgaugeXMm"])
    curr_r = float(first["backgaugeRMm"])
    curr_z1 = float(first["fingerZ1Mm"])
    curr_z2 = float(first["fingerZ2Mm"])
    curr_crown = float(first["crowningMm"])
    curr_x2 = float(first["backgaugeX2Mm"]) if first["backgaugeX2Mm"] is not None else None
    curr_r2 = float(first["backgaugeR2Mm"]) if first["backgaugeR2Mm"] is not None else None

    def _make_hs(
        *,
        ready_to_load: bool = False,
        part_seated: bool = False,
        at_pinch: bool = False,
        at_bdc: bool = False,
        robot_permit: bool = False,
    ) -> Dict[str, bool]:
        return {
            "readyToLoad": ready_to_load,
            "partSeatedOnFingers": part_seated,
            "atPinchPointClamped": at_pinch,
            "atBdcWaitRobotGrip": at_bdc,
            "robotPermitMotion": robot_permit,
        }

    def _emit(
        *,
        bend_idx: int,
        phase: str,
        sub_phase: str,
        trigger_mode: str,
        label: str,
        y_tip: float,
        y1_corr: float,
        y2_corr: float,
        x_val: float,
        r_val: float,
        z1_val: float,
        z2_val: float,
        crown_val: float,
        ctrl_y1: float,
        ctrl_y2: float,
        ram_vel: float,
        pen_d: float,
        angle_deg: float,
        pedal: str,
        sto: bool,
        aopd_active: bool,
        is_bending: bool,
        is_rapid: bool,
        comp_mm: float,
        force_ton: float,
        i2t_pct: float,
        sf_enabled: bool,
        sf_angle_deg: float,
        handshake: Optional[Dict[str, bool]] = None,
        commit_after: bool = False,
        flip_after: bool = False,
        rehit_pass: int = 0,
        faults: Optional[List[str]] = None,
    ) -> None:
        ax_map: Dict[str, float] = {
            "Y1": float(y_tip + y1_corr),
            "Y2": float(y_tip + y2_corr),
            "X": float(x_val),
            "R": float(r_val),
            "Z1": float(z1_val),
            "Z2": float(z2_val),
            "CROWN": float(crown_val),
        }
        if curr_x2 is not None:
            ax_map["X2"] = float(curr_x2)
        if curr_r2 is not None:
            ax_map["R2"] = float(curr_r2)
        if sf_enabled:
            ax_map["SF1"] = float(sf_angle_deg)
            ax_map["SF2"] = float(sf_angle_deg)
        frames.append(
            PressbrakeCycleFrame(
                frame_index=len(frames),
                time_s=round(time_s, 6),
                bend_index=bend_idx,
                cycle_phase=phase,
                label=label,
                axes=ax_map,
                controller_y1_mm=float(ctrl_y1),
                controller_y2_mm=float(ctrl_y2),
                ram_velocity_mm_s=float(ram_vel),
                penetration_depth_mm=float(pen_d),
                bend_angle_deg=float(angle_deg),
                punch_tip_y_mm=float(y_tip),
                bend_radius_mm=bend_radius,
                pedal=pedal,
                safety_sto_latched=sto,
                aopd_active=aopd_active,
                is_bending=is_bending,
                is_rapid=is_rapid,
                compliance_comp_mm=float(comp_mm),
                force_ton=float(force_ton),
                i2t_load_pct=float(i2t_pct),
                active_fault_codes=list(faults) if faults else [],
                sub_phase=sub_phase,
                trigger_mode=trigger_mode,
                automation_handshake=handshake,
                sf1_angle_deg=float(sf_angle_deg) if sf_enabled else 0.0,
                sf2_angle_deg=float(sf_angle_deg) if sf_enabled else 0.0,
                commit_bend_after_frame=commit_after,
                flip_part_after_commit=flip_after,
                rehit_pass=rehit_pass,
            )
        )

    mem = SheetMetalPlasticMemory()

    for step in steps:
        bend_idx = int(step["bendIndex"])
        unloaded_angle = float(step["unloadedAngleDeg"])
        loaded_angle = max(15.0, unloaded_angle - DEFAULT_SPRINGBACK_DEG)
        d_target = float(step["penetrationDepthMm"])
        bend_len = float(step["bendLengthMm"])
        target_x = float(step["backgaugeXMm"])
        target_r = float(step["backgaugeRMm"])
        target_z1 = float(step["fingerZ1Mm"])
        target_z2 = float(step["fingerZ2Mm"])
        target_crown = float(step["crowningMm"])
        opening_mm = float(step["openingMm"])
        mute_offset = float(step["muteOffsetMm"]) if step["muteOffsetMm"] is not None else default_mute_offset
        decomp_dist = float(step["decompDistMm"]) if step["decompDistMm"] is not None else default_decomp_dist
        decomp_v = float(step["decompSpeedMmS"]) if step["decompSpeedMmS"] is not None else default_decomp_v
        dwell_ms = float(step["dwellMs"])
        y1_corr = float(step["y1IndepCorrMm"])
        y2_corr = float(step["y2IndepCorrMm"])
        step_pinch_y = float(step["stepPinchY"])
        retract_x = float(step["backgaugeRetractXMm"])
        rehit_enabled = bool(step["angleCheckReHitEnable"])
        sf_enabled = bool(step["sheetFollowerEnable"])
        trigger_mode = str(step["triggerMode"])
        flip_part = bool(step["flipPart"])
        is_robot = trigger_mode == "RobotAutoCell"

        working_v = min(max(0.5, float(step["speedMmPerSec"])), max_working_v)
        peak_force_ton = estimate_bending_force_ton(
            thickness, bend_len, v_opening, max_machine_tonnage_ton=max_tonnage
        )
        peak_comp_mm = compute_no_scale_compliance_mm(
            peak_force_ton, compliance_mm_per_ton, max_comp_cap, y_feedback_mode
        )

        mem.configure_step(
            bend_index=bend_idx,
            d_max_mm=d_target,
            target_unloaded_angle_deg=unloaded_angle,
            springback_deg=DEFAULT_SPRINGBACK_DEG,
            decomp_dist_mm=decomp_dist,
        )

        y_open = compute_punch_tip_y_mm(thickness, 0.0, 180.0, opening_mm=opening_mm)
        y_mute = thickness + mute_offset
        y_pinch = compute_punch_tip_y_mm(thickness, 0.0, 180.0, opening_mm=0.0)
        y_bdc = compute_punch_tip_y_mm(thickness, d_target, loaded_angle)

        ctrl_y_open = step_pinch_y + opening_mm
        ctrl_y_mute = step_pinch_y + mute_offset
        ctrl_y_pinch = step_pinch_y

        # 1. Preparing + Positioning / WaitLoadAndTrigger (H1 readyToLoad -> partSeatedOnFingers)
        time_s += 0.02
        _emit(
            bend_idx=bend_idx, phase="Preparing", sub_phase="None", trigger_mode=trigger_mode,
            label=f"Bend {bend_idx}: Preparing",
            y_tip=y_open, y1_corr=0.0, y2_corr=0.0,
            x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
            ctrl_y1=ctrl_y_open, ctrl_y2=ctrl_y_open, ram_vel=0.0, pen_d=0.0, angle_deg=180.0,
            pedal="ReadyMid", sto=False, aopd_active=False, is_bending=False, is_rapid=False,
            comp_mm=0.0, force_ton=0.0, i2t_pct=5.0, sf_enabled=sf_enabled, sf_angle_deg=0.0,
            handshake=_make_hs(ready_to_load=True, robot_permit=is_robot),
        )

        x0, r0, z10, z20, c0 = curr_x, curr_r, curr_z1, curr_z2, curr_crown
        for k in range(1, 5):
            s, _ = _quintic_scurve(k / 4.0)
            time_s += 0.04
            curr_x = x0 + (target_x - x0) * s
            curr_r = r0 + (target_r - r0) * s
            curr_z1 = z10 + (target_z1 - z10) * s
            curr_z2 = z20 + (target_z2 - z20) * s
            curr_crown = c0 + (target_crown - c0) * s
            _emit(
                bend_idx=bend_idx, phase="Positioning", sub_phase="WaitLoadAndTrigger",
                trigger_mode=trigger_mode,
                label=f"Bend {bend_idx}: WaitLoadAndTrigger",
                y_tip=y_open, y1_corr=0.0, y2_corr=0.0,
                x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
                ctrl_y1=ctrl_y_open, ctrl_y2=ctrl_y_open, ram_vel=0.0, pen_d=0.0, angle_deg=180.0,
                pedal="ReadyMid", sto=False, aopd_active=False, is_bending=False, is_rapid=False,
                comp_mm=0.0, force_ton=0.0, i2t_pct=10.0, sf_enabled=sf_enabled, sf_angle_deg=0.0,
                handshake=_make_hs(ready_to_load=(k < 4), part_seated=(k == 4), robot_permit=is_robot),
            )

        # 2. FastApproach (Y_open -> Y_mute)
        dist_fast = max(0.0, y_open - y_mute)
        dur_fast = _scurve_duration(dist_fast, fast_approach_v, ram_acc, jerk_ms, min_duration_s=0.10)
        for k in range(1, 7):
            s, ds = _quintic_scurve(k / 6.0)
            time_s += dur_fast / 6.0
            y_curr = y_open - dist_fast * s
            ctrl_y = ctrl_y_open - dist_fast * s
            vel_curr = -dist_fast * ds / dur_fast
            _emit(
                bend_idx=bend_idx, phase="FastApproach", sub_phase="FastApproach",
                trigger_mode=trigger_mode,
                label=f"Bend {bend_idx}: FastApproach",
                y_tip=y_curr, y1_corr=0.0, y2_corr=0.0,
                x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
                ctrl_y1=ctrl_y, ctrl_y2=ctrl_y, ram_vel=vel_curr, pen_d=0.0, angle_deg=180.0,
                pedal="DownBend", sto=False, aopd_active=aopd_installed, is_bending=False, is_rapid=True,
                comp_mm=0.0, force_ton=0.0, i2t_pct=20.0, sf_enabled=sf_enabled, sf_angle_deg=0.0,
                handshake=_make_hs(part_seated=True, robot_permit=False),
            )

        # 3. MuteTransition (Y_mute -> Y_pinch)
        dist_mute = max(0.0, y_mute - y_pinch)
        dur_mute = _scurve_duration(dist_mute, working_v, ram_dec, jerk_ms, min_duration_s=0.06)
        for k in range(1, 4):
            s, ds = _quintic_scurve(k / 3.0)
            time_s += dur_mute / 3.0
            y_curr = y_mute - dist_mute * s
            ctrl_y = ctrl_y_mute - dist_mute * s
            vel_curr = -dist_mute * ds / dur_mute
            _emit(
                bend_idx=bend_idx, phase="MuteTransition", sub_phase="MuteTransition",
                trigger_mode=trigger_mode,
                label=f"Bend {bend_idx}: MuteTransition",
                y_tip=y_curr, y1_corr=0.0, y2_corr=0.0,
                x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
                ctrl_y1=ctrl_y, ctrl_y2=ctrl_y, ram_vel=vel_curr, pen_d=0.0, angle_deg=180.0,
                pedal="DownBend", sto=False, aopd_active=(aopd_installed and k == 1),
                is_bending=False, is_rapid=False, comp_mm=0.0, force_ton=0.0, i2t_pct=25.0,
                sf_enabled=sf_enabled, sf_angle_deg=0.0,
                handshake=_make_hs(part_seated=True, robot_permit=False),
            )

        # 4. PinchPointClamp (H2 atPinchPointClamped + BackgaugeRetractX)
        x_pinch_start = curr_x
        x_retracted = target_x + retract_x
        for k in range(1, 4):
            s, _ = _quintic_scurve(k / 3.0)
            time_s += 0.03
            curr_x = x_pinch_start + (x_retracted - x_pinch_start) * s
            _emit(
                bend_idx=bend_idx, phase="Bending", sub_phase="PinchPointClamp",
                trigger_mode=trigger_mode,
                label=f"Bend {bend_idx}: PinchPointClamp (Retract X +{retract_x:.1f} mm)",
                y_tip=y_pinch, y1_corr=0.0, y2_corr=0.0,
                x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
                ctrl_y1=ctrl_y_pinch, ctrl_y2=ctrl_y_pinch, ram_vel=0.0, pen_d=0.0, angle_deg=180.0,
                pedal="DownBend", sto=False, aopd_active=False, is_bending=True, is_rapid=False,
                comp_mm=0.0, force_ton=0.0, i2t_pct=30.0, sf_enabled=sf_enabled, sf_angle_deg=0.0,
                handshake=_make_hs(part_seated=True, at_pinch=True, robot_permit=is_robot),
            )

        # 5. BendingPress (+ optional AngleCheckReHit pass)
        d_first_pass = (0.92 * d_target) if rehit_enabled else d_target
        dur_bend = max(
            _scurve_duration(d_first_pass, working_v, ram_acc, jerk_ms, min_duration_s=0.10),
            0.12,
        )
        n_bend = 10
        prev_y = y_pinch
        dt_b = dur_bend / n_bend
        for k in range(1, n_bend + 1):
            s, _ = _quintic_scurve(k / n_bend)
            time_s += dt_b
            d_curr = d_first_pass * s
            alpha_curr, d_sheet = mem.update(d_curr)
            y_curr = compute_punch_tip_y_mm(thickness, d_curr, alpha_curr)
            vel_curr = max(-working_v, min(working_v, (y_curr - prev_y) / dt_b))
            prev_y = y_curr
            force_curr = peak_force_ton * math.sin(0.5 * math.pi * (d_curr / max(0.1, d_target)))
            comp_curr = compute_no_scale_compliance_mm(
                force_curr, compliance_mm_per_ton, max_comp_cap, y_feedback_mode
            )
            wing_deg = 0.5 * (180.0 - alpha_curr)
            _emit(
                bend_idx=bend_idx, phase="Bending", sub_phase="BendingPress",
                trigger_mode=trigger_mode,
                label=f"Bend {bend_idx}: BendingPress ({alpha_curr:.1f} deg)",
                y_tip=y_curr, y1_corr=y1_corr * s, y2_corr=y2_corr * s,
                x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
                ctrl_y1=ctrl_y_pinch - d_curr - comp_curr + y1_corr * s,
                ctrl_y2=ctrl_y_pinch - d_curr - comp_curr + y2_corr * s,
                ram_vel=vel_curr, pen_d=d_sheet, angle_deg=alpha_curr,
                pedal="DownBend", sto=False, aopd_active=False, is_bending=True, is_rapid=False,
                comp_mm=comp_curr, force_ton=force_curr, i2t_pct=40.0 + 50.0 * s,
                sf_enabled=sf_enabled, sf_angle_deg=wing_deg,
                handshake=_make_hs(at_pinch=False, robot_permit=False),
            )

        # Optional 5b: AngleCheckReHit (measure springback via plastic memory + re-hit to d_target)
        if rehit_enabled:
            d_meas = max(0.0, d_first_pass - decomp_dist)
            for lift_d, r_label in (
                (d_meas, "AngleCheckReHit (Measure Springback)"),
                (d_target, "AngleCheckReHit (Re-Hit Compensation)"),
            ):
                time_s += 0.08
                alpha_r, d_sheet_r = mem.update(lift_d)
                y_r = compute_punch_tip_y_mm(thickness, lift_d, alpha_r)
                wing_r = 0.5 * (180.0 - alpha_r)
                force_r = peak_force_ton if lift_d >= d_target - 1e-3 else 0.0
                comp_r = compute_no_scale_compliance_mm(
                    force_r, compliance_mm_per_ton, max_comp_cap, y_feedback_mode
                )
                _emit(
                    bend_idx=bend_idx, phase="Bending", sub_phase="AngleCheckReHit",
                    trigger_mode=trigger_mode,
                    label=f"Bend {bend_idx}: {r_label}",
                    y_tip=y_r, y1_corr=y1_corr, y2_corr=y2_corr,
                    x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
                    ctrl_y1=ctrl_y_pinch - lift_d - comp_r + y1_corr,
                    ctrl_y2=ctrl_y_pinch - lift_d - comp_r + y2_corr,
                    ram_vel=0.0, pen_d=d_sheet_r, angle_deg=alpha_r,
                    pedal="DownBend", sto=False, aopd_active=False, is_bending=True, is_rapid=False,
                    comp_mm=comp_r, force_ton=force_r, i2t_pct=85.0,
                    sf_enabled=sf_enabled, sf_angle_deg=wing_r,
                    handshake=_make_hs(robot_permit=False),
                    rehit_pass=1,
                )

        # 6. Dwell
        dur_dwell = max(0.04, dwell_ms / 1000.0)
        ctrl_y1_bdc = ctrl_y_pinch - d_target - peak_comp_mm + y1_corr
        ctrl_y2_bdc = ctrl_y_pinch - d_target - peak_comp_mm + y2_corr
        wing_bdc = 0.5 * (180.0 - loaded_angle)
        for k in range(1, 4):
            time_s += dur_dwell / 3.0
            _emit(
                bend_idx=bend_idx, phase="Dwell", sub_phase="Dwell",
                trigger_mode=trigger_mode,
                label=f"Bend {bend_idx}: Dwell ({int(dwell_ms)} ms)",
                y_tip=y_bdc, y1_corr=y1_corr, y2_corr=y2_corr,
                x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
                ctrl_y1=ctrl_y1_bdc, ctrl_y2=ctrl_y2_bdc, ram_vel=0.0,
                pen_d=d_target, angle_deg=loaded_angle,
                pedal="DownBend", sto=False, aopd_active=False, is_bending=True, is_rapid=False,
                comp_mm=peak_comp_mm, force_ton=peak_force_ton, i2t_pct=95.0,
                sf_enabled=sf_enabled, sf_angle_deg=wing_bdc,
                handshake=_make_hs(at_bdc=is_robot, robot_permit=False),
            )

        # 7. WaitUnloadHold (H3 atBdcWaitRobotGrip when RobotAutoCell)
        if is_robot:
            time_s += 0.05
            _emit(
                bend_idx=bend_idx, phase="Dwell", sub_phase="WaitUnloadHold",
                trigger_mode=trigger_mode,
                label=f"Bend {bend_idx}: WaitUnloadHold (H3 Robot Grip)",
                y_tip=y_bdc, y1_corr=y1_corr, y2_corr=y2_corr,
                x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
                ctrl_y1=ctrl_y1_bdc, ctrl_y2=ctrl_y2_bdc, ram_vel=0.0,
                pen_d=d_target, angle_deg=loaded_angle,
                pedal="DownBend", sto=False, aopd_active=False, is_bending=True, is_rapid=False,
                comp_mm=peak_comp_mm, force_ton=peak_force_ton, i2t_pct=95.0,
                sf_enabled=sf_enabled, sf_angle_deg=wing_bdc,
                handshake=_make_hs(at_bdc=True, robot_permit=True),
            )

        # 8. Decompression (Plastic memory hysteresis release -> unloaded_angle)
        dur_decomp = _scurve_duration(decomp_dist, decomp_v, ram_acc, jerk_ms, min_duration_s=0.08)
        y_decomp_end = y_bdc + decomp_dist
        for k in range(1, 5):
            s, ds = _quintic_scurve(k / 4.0)
            time_s += dur_decomp / 4.0
            d_dec = max(0.0, d_target - decomp_dist * s)
            alpha_dec, d_sheet_dec = mem.update(d_dec)
            y_curr = y_bdc + decomp_dist * s
            vel_curr = decomp_dist * ds / dur_decomp
            wing_dec = 0.5 * (180.0 - alpha_dec)
            _emit(
                bend_idx=bend_idx, phase="Decompression", sub_phase="Decompression",
                trigger_mode=trigger_mode,
                label=f"Bend {bend_idx}: Decompression ({alpha_dec:.1f} deg)",
                y_tip=y_curr, y1_corr=y1_corr * (1.0 - s), y2_corr=y2_corr * (1.0 - s),
                x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
                ctrl_y1=ctrl_y1_bdc + (decomp_dist + peak_comp_mm) * s,
                ctrl_y2=ctrl_y2_bdc + (decomp_dist + peak_comp_mm) * s,
                ram_vel=vel_curr, pen_d=d_sheet_dec, angle_deg=alpha_dec,
                pedal="DownBend", sto=False, aopd_active=False, is_bending=True, is_rapid=False,
                comp_mm=peak_comp_mm * (1.0 - s), force_ton=peak_force_ton * (1.0 - s),
                i2t_pct=90.0 * (1.0 - s), sf_enabled=sf_enabled, sf_angle_deg=wing_dec,
                handshake=_make_hs(at_bdc=False, robot_permit=is_robot),
            )

        # 9. FastReturn
        dist_ret = max(0.0, y_open - y_decomp_end)
        dur_ret = _scurve_duration(dist_ret, fast_return_v, ram_acc, jerk_ms, min_duration_s=0.08)
        ctrl_y_ret_start = ctrl_y_pinch - d_target + decomp_dist
        wing_unloaded = 0.5 * (180.0 - unloaded_angle)
        for k in range(1, 6):
            s, ds = _quintic_scurve(k / 5.0)
            time_s += dur_ret / 5.0
            y_curr = y_decomp_end + dist_ret * s
            ctrl_y = ctrl_y_ret_start + (ctrl_y_open - ctrl_y_ret_start) * s
            vel_curr = dist_ret * ds / dur_ret
            _emit(
                bend_idx=bend_idx, phase="Returning", sub_phase="FastReturn",
                trigger_mode=trigger_mode,
                label=f"Bend {bend_idx}: FastReturn",
                y_tip=y_curr, y1_corr=0.0, y2_corr=0.0,
                x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
                ctrl_y1=ctrl_y, ctrl_y2=ctrl_y, ram_vel=vel_curr,
                pen_d=0.0, angle_deg=unloaded_angle,
                pedal="DownBend", sto=False, aopd_active=False, is_bending=False, is_rapid=True,
                comp_mm=0.0, force_ton=0.0, i2t_pct=15.0 * (1.0 - s),
                sf_enabled=sf_enabled, sf_angle_deg=wing_unloaded * (1.0 - s),
                handshake=_make_hs(robot_permit=is_robot),
            )

        # 10. Completed + Multi-Step Commit marker
        time_s += 0.02
        _emit(
            bend_idx=bend_idx, phase="Completed", sub_phase="WaitUnloadHold",
            trigger_mode=trigger_mode,
            label=f"Bend {bend_idx}: Completed ({unloaded_angle:.1f} deg)",
            y_tip=y_open, y1_corr=0.0, y2_corr=0.0,
            x_val=curr_x, r_val=curr_r, z1_val=curr_z1, z2_val=curr_z2, crown_val=curr_crown,
            ctrl_y1=ctrl_y_open, ctrl_y2=ctrl_y_open, ram_vel=0.0,
            pen_d=0.0, angle_deg=unloaded_angle,
            pedal="ReadyMid", sto=False, aopd_active=False, is_bending=False, is_rapid=False,
            comp_mm=0.0, force_ton=0.0, i2t_pct=0.0, sf_enabled=sf_enabled, sf_angle_deg=0.0,
            handshake=_make_hs(ready_to_load=True, robot_permit=is_robot),
            commit_after=True,
            flip_after=flip_part,
        )

    return frames


# ---------------------------------------------------------------------------
# Articulated E22 Sheet-Metal Geometry Plugin (`IProcessPlugin`)
# ---------------------------------------------------------------------------


def _extrude_2d_ccw(
    poly_xy: Sequence[Tuple[float, float]],
    depth_z: float,
    z_center: float = 0.0,
) -> m3d.Manifold:
    """Build a watertight manifold3d.Manifold by extruding a 2D polygon along Z."""
    pts = [(float(x), float(y)) for x, y in poly_xy]
    area2 = 0.0
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        area2 += x0 * y1 - x1 * y0
    if area2 < 0.0:
        pts.reverse()
    cs = m3d.CrossSection([pts])
    mf = m3d.Manifold.extrude(cs, height=float(depth_z))
    return mf.translate([0.0, 0.0, float(z_center) - 0.5 * float(depth_z)])


def _build_ribbon_rect(
    p0: Tuple[float, float],
    direction: Tuple[float, float],
    normal: Tuple[float, float],
    length: float,
    thickness: float,
    depth_z: float,
    z_center: float = 0.0,
) -> m3d.Manifold:
    """Build a watertight rectangular plate slab in XY extruded along Z."""
    dx, dy = direction
    nx, ny = normal
    q0 = (p0[0], p0[1])
    q1 = (p0[0] + dx * length, p0[1] + dy * length)
    q2 = (q1[0] + nx * thickness, q1[1] + ny * thickness)
    q3 = (q0[0] + nx * thickness, q0[1] + ny * thickness)
    return _extrude_2d_ccw([q0, q1, q2, q3], depth_z, z_center=z_center)


def _build_articulated_sheet_manifolds(
    *,
    thickness_mm: float,
    bend_length_mm: float,
    front_flange_mm: float,
    rear_flange_mm: float,
    v_opening_mm: float,
    penetration_depth_mm: float,
    bend_angle_deg: float,
    prior_flanges: Sequence[Mapping[str, Any]] = (),
    box_ears: Sequence[Mapping[str, Any]] = (),
    arc_segments: int = 16,
) -> Tuple[m3d.Manifold, List[Tuple[str, m3d.Manifold]]]:
    """Construct watertight articulated E22 manifold + named component manifolds for self-intersection."""
    t = float(thickness_mm)
    l_z = float(bend_length_mm)
    l_front = float(front_flange_mm)
    l_rear = float(rear_flange_mm)
    r_i = compute_inner_bend_radius_mm(v_opening_mm)
    r_o = r_i + t
    d = max(0.0, float(penetration_depth_mm))
    alpha = max(15.0, min(180.0, float(bend_angle_deg)))
    theta = math.radians(0.5 * (180.0 - alpha))

    component_manifolds: List[Tuple[str, m3d.Manifold]] = []

    if theta < 1e-4:
        # Flat sheet resting cleanly on Die Shoulder Top plane Y in [0, t]
        poly = [
            (-l_front, 0.0),
            (l_rear, 0.0),
            (l_rear, t),
            (-l_front, t),
        ]
        base_mf = _extrude_2d_ccw(poly, l_z)
        front_tip = (-l_front, 0.0)
        front_dir = (-1.0, 0.0)
        front_norm = (0.0, 1.0)
        rear_tip = (l_rear, 0.0)
        rear_dir = (1.0, 0.0)
        rear_norm = (0.0, 1.0)
        component_manifolds.append(
            ("front_wing", _extrude_2d_ccw([(-l_front, 0.0), (-1.0, 0.0), (-1.0, t), (-l_front, t)], l_z))
        )
        component_manifolds.append(
            ("rear_wing", _extrude_2d_ccw([(1.0, 0.0), (l_rear, 0.0), (l_rear, t), (1.0, t)], l_z))
        )
    else:
        # Volume-conserving cylindrical hinge (Ri = 0.16 * V) + articulated wings
        y_c = -d + r_o
        s_arc = 2.0 * theta * (r_i + 0.5 * t)
        l_f_eff = max(0.5, l_front - 0.5 * s_arc)
        l_r_eff = max(0.5, l_rear - 0.5 * s_arc)

        sin_t = math.sin(theta)
        cos_t = math.cos(theta)

        p_out_f = (-r_o * sin_t, y_c - r_o * cos_t)
        p_out_r = (r_o * sin_t, y_c - r_o * cos_t)
        front_dir = (-cos_t, sin_t)
        front_norm = (sin_t, cos_t)
        rear_dir = (cos_t, sin_t)
        rear_norm = (-sin_t, cos_t)

        tip_out_f = (p_out_f[0] + l_f_eff * front_dir[0], p_out_f[1] + l_f_eff * front_dir[1])
        tip_in_f = (tip_out_f[0] + t * front_norm[0], tip_out_f[1] + t * front_norm[1])
        tip_out_r = (p_out_r[0] + l_r_eff * rear_dir[0], p_out_r[1] + l_r_eff * rear_dir[1])
        tip_in_r = (tip_out_r[0] + t * rear_norm[0], tip_out_r[1] + t * rear_norm[1])

        outer_arc: List[Tuple[float, float]] = []
        inner_arc: List[Tuple[float, float]] = []
        n_seg = max(8, int(arc_segments))
        for i in range(n_seg + 1):
            phi = -theta + (2.0 * theta * i) / n_seg
            outer_arc.append((r_o * math.sin(phi), y_c - r_o * math.cos(phi)))
        for i in range(n_seg, -1, -1):
            phi = -theta + (2.0 * theta * i) / n_seg
            inner_arc.append((r_i * math.sin(phi), y_c - r_i * math.cos(phi)))

        contour: List[Tuple[float, float]] = [tip_out_f]
        contour.extend(outer_arc)
        contour.append(tip_out_r)
        contour.append(tip_in_r)
        contour.extend(inner_arc)
        contour.append(tip_in_f)

        base_mf = _extrude_2d_ccw(contour, l_z)
        front_tip = tip_out_f
        rear_tip = tip_out_r

        # Keep trimmed wing sub-solids (1 mm past hinge) for pairwise self-intersection checks
        if l_f_eff > 1.5:
            f_start = (p_out_f[0] + 1.0 * front_dir[0], p_out_f[1] + 1.0 * front_dir[1])
            component_manifolds.append(
                ("front_wing", _build_ribbon_rect(f_start, front_dir, front_norm, max(0.5, l_f_eff - 1.0), t, l_z))
            )
        if l_r_eff > 1.5:
            r_start = (p_out_r[0] + 1.0 * rear_dir[0], p_out_r[1] + 1.0 * rear_dir[1])
            component_manifolds.append(
                ("rear_wing", _build_ribbon_rect(r_start, rear_dir, rear_norm, max(0.5, l_r_eff - 1.0), t, l_z))
            )

    combined = base_mf

    # Attach optional pre-bent prior flanges (box / U-channel / closed profiles)
    for idx, pf in enumerate(prior_flanges):
        side = str(pf.get("side", "front"))
        pf_len = max(5.0, float(pf.get("length_mm", 80.0)))
        pf_angle = max(15.0, min(175.0, float(pf.get("angle_deg", 90.0))))
        pf_dir_mode = str(pf.get("direction", "up"))
        turn_rad = math.pi - math.radians(pf_angle)
        dir_sign = 1.0 if pf_dir_mode == "up" else -1.0

        if side == "front":
            base_tip, base_t, base_n = front_tip, front_dir, front_norm
            parent_tag = "front_wing"
        else:
            base_tip, base_t, base_n = rear_tip, rear_dir, rear_norm
            parent_tag = "rear_wing"

        c_turn = math.cos(turn_rad)
        s_turn = math.sin(turn_rad) * dir_sign
        new_dir = (
            c_turn * base_t[0] + s_turn * base_n[0],
            c_turn * base_t[1] + s_turn * base_n[1],
        )
        # Rotate normal consistently so thickness faces inward cleanly
        new_norm = (-new_dir[1], new_dir[0]) if side == "front" else (new_dir[1], -new_dir[0])
        if new_norm[0] * base_n[0] + new_norm[1] * base_n[1] < 0.0:
            new_norm = (-new_norm[0], -new_norm[1])

        # Offset anchor slightly inward at bend corner for watertight union
        anchor = (
            base_tip[0] - 0.5 * t * base_t[0] + (0.5 * t if pf_dir_mode == "up" else 0.0) * base_n[0],
            base_tip[1] - 0.5 * t * base_t[1] + (0.5 * t if pf_dir_mode == "up" else 0.0) * base_n[1],
        )
        pf_mf = _build_ribbon_rect(anchor, new_dir, new_norm, pf_len, t, l_z)
        combined = combined + pf_mf

        # Trimmed copy starting 5 mm from bend joint for non-adjacent self-intersection checks
        trim_anchor = (
            anchor[0] + 5.0 * new_dir[0],
            anchor[1] + 5.0 * new_dir[1],
        )
        if pf_len > 6.0:
            pf_trim = _build_ribbon_rect(trim_anchor, new_dir, new_norm, pf_len - 5.0, t, l_z)
            component_manifolds.append((f"prior_{idx}_{parent_tag}", pf_trim))

    # Attach optional box side-wall ears (at Z = ±L_z/2) for E22 <-> E14 horn crash checks.
    # Uses Cavalieri vertical-shear profile above inner sheet surface y_in(x) so ear volume
    # (2 * ear_x_span * ear_h * ear_t) is conserved across all bend angles without hanging below V-die.
    def _sheet_inner_y(x_q: float) -> float:
        if theta < 1e-4:
            return t
        ax = abs(x_q)
        x_hinge_in = r_i * math.sin(theta)
        y_c_loc = -d + r_o
        if ax <= x_hinge_in:
            return y_c_loc - math.sqrt(max(0.0, r_i * r_i - ax * ax))
        y_hinge_in = y_c_loc - r_i * math.cos(theta)
        slope = math.tan(theta)
        return y_hinge_in + (ax - x_hinge_in) * slope

    for ear in box_ears:
        side = str(ear.get("side", "left"))
        ear_h = max(10.0, float(ear.get("height_mm", 80.0)))
        ear_t = max(1.0, float(ear.get("thickness_mm", t)))
        ear_x_span = max(2.0, float(ear.get("x_span_mm", min(l_front, l_rear, 80.0))))
        z_pos = (-0.5 * l_z + 0.5 * ear_t) if side == "left" else (0.5 * l_z - 0.5 * ear_t)
        weld_eps = 0.02
        xs_ear = np.linspace(-ear_x_span, ear_x_span, 25)
        bot_pts = [(float(xv), _sheet_inner_y(float(xv)) - weld_eps) for xv in xs_ear]
        top_pts = [(float(xv), _sheet_inner_y(float(xv)) + ear_h) for xv in reversed(xs_ear)]
        ear_poly = bot_pts + top_pts
        ear_mf = _extrude_2d_ccw(ear_poly, ear_t, z_center=z_pos)
        combined = combined + ear_mf

    return combined, component_manifolds


class PressbrakeBendingPlugin(IProcessPlugin):
    """Articulated E22 sheet-metal bending process plugin implementing `IProcessPlugin`."""

    def __init__(self) -> None:
        self.thickness_mm: float = 3.0
        self.bend_length_mm: float = 1600.0
        self.front_flange_mm: float = 200.0
        self.rear_flange_mm: float = 100.0
        self.v_opening_mm: float = 24.0
        self.front_chain: List[Dict[str, Any]] = []
        self.rear_chain: List[Dict[str, Any]] = []
        self.prior_flanges: List[Dict[str, Any]] = []
        self.box_ears: List[Dict[str, Any]] = []

        self.penetration_depth_mm: float = 0.0
        self.bend_angle_deg: float = 180.0
        self.punch_tip_y_mm: float = 3.0
        self.mesh_version: int = 0
        self.removed_volume_mm3: float = 0.0
        self._initial_volume_mm3: float = 0.0

        self._manifold: m3d.Manifold = m3d.Manifold()
        self._components: List[Tuple[str, m3d.Manifold]] = []
        self._link_solid: Optional[LinkSolid] = None
        self._mesh_cache: Optional[MeshData] = None
        self._binary_cache: Optional[bytes] = None
        self._self_intersect_cache: Optional[Tuple[bool, float, Optional[Tuple[float, float, float]]]] = None

        self.initialize_workpiece({})

    @property
    def bend_radius_mm(self) -> float:
        return compute_inner_bend_radius_mm(self.v_opening_mm)

    @property
    def workpiece_deform(self) -> Dict[str, Any]:
        return {
            "hinge_angles_deg": [round(float(self.bend_angle_deg), 4)],
            "bend_radius_mm": round(float(self.bend_radius_mm), 4),
            "penetration_depth_mm": round(float(self.penetration_depth_mm), 4),
            "punch_tip_y_mm": round(float(self.punch_tip_y_mm), 4),
        }

    def initialize_workpiece(self, stock_params: Mapping[str, Any]) -> None:
        """Initialize or reset the flat E22 sheet metal blank in Workpiece Local Frame."""
        self.thickness_mm = float(stock_params.get("thickness_mm", self.thickness_mm))
        self.bend_length_mm = float(stock_params.get("bend_length_mm", self.bend_length_mm))
        self.front_flange_mm = float(stock_params.get("front_flange_mm", self.front_flange_mm))
        self.rear_flange_mm = float(stock_params.get("rear_flange_mm", self.rear_flange_mm))
        self.v_opening_mm = float(stock_params.get("v_opening_mm", self.v_opening_mm))
        self.front_chain = [dict(seg) for seg in stock_params.get("front_chain", ())]
        self.rear_chain = [dict(seg) for seg in stock_params.get("rear_chain", ())]
        self.prior_flanges = [dict(pf) for pf in stock_params.get("prior_flanges", ())]
        self.box_ears = [dict(e) for e in stock_params.get("box_ears", ())]

        self.penetration_depth_mm = 0.0
        self.bend_angle_deg = 180.0
        self.punch_tip_y_mm = float(self.thickness_mm)
        self.mesh_version = 0
        self.removed_volume_mm3 = 0.0
        self._rebuild_geometry()
        self._initial_volume_mm3 = float(self._manifold.volume())

    def reset(self) -> None:
        """Restore the workpiece blank to flat unbent state (`d=0, alpha=180 deg`)."""
        self.penetration_depth_mm = 0.0
        self.bend_angle_deg = 180.0
        self.punch_tip_y_mm = float(self.thickness_mm)
        self.mesh_version = 0
        self._rebuild_geometry()

    def capture_checkpoint(self) -> Dict[str, Any]:
        """Capture an O(1) immutable snapshot of current E22 fold state for timeline scrubbing."""
        return {
            "penetration_depth_mm": self.penetration_depth_mm,
            "bend_angle_deg": self.bend_angle_deg,
            "punch_tip_y_mm": self.punch_tip_y_mm,
            "mesh_version": self.mesh_version,
            "manifold": self._manifold,
            "components": list(self._components),
        }

    def restore_checkpoint(self, state: Mapping[str, Any]) -> None:
        """Restore E22 fold state from a previously captured checkpoint."""
        self.penetration_depth_mm = float(state["penetration_depth_mm"])
        self.bend_angle_deg = float(state["bend_angle_deg"])
        self.punch_tip_y_mm = float(state["punch_tip_y_mm"])
        self.mesh_version = int(state["mesh_version"])
        self._manifold = state["manifold"]
        self._components = list(state["components"])
        self._link_solid = None
        self._mesh_cache = None
        self._binary_cache = None
        self._self_intersect_cache = None

    def apply_committed_chains(
        self,
        *,
        front_chain: Sequence[Mapping[str, Any]],
        rear_chain: Sequence[Mapping[str, Any]],
        front_flange_mm: Optional[float] = None,
        rear_flange_mm: Optional[float] = None,
    ) -> None:
        """Apply permanently committed multi-step flange chains and reset active hinge to 180 deg."""
        self.front_chain = [dict(seg) for seg in front_chain]
        self.rear_chain = [dict(seg) for seg in rear_chain]
        if front_flange_mm is not None:
            self.front_flange_mm = max(10.0, float(front_flange_mm))
        if rear_flange_mm is not None:
            self.rear_flange_mm = max(10.0, float(rear_flange_mm))
        self.penetration_depth_mm = 0.0
        self.bend_angle_deg = 180.0
        self.punch_tip_y_mm = float(self.thickness_mm)
        self.mesh_version += 1
        self._rebuild_geometry()
        self._initial_volume_mm3 = float(self._manifold.volume())

    def _rebuild_geometry(self) -> None:
        if self.front_chain or self.rear_chain:
            self._manifold, self._components = build_multistep_sheet_manifolds(
                thickness_mm=self.thickness_mm,
                bend_length_mm=self.bend_length_mm,
                front_flange_mm=self.front_flange_mm,
                rear_flange_mm=self.rear_flange_mm,
                v_opening_mm=self.v_opening_mm,
                penetration_depth_mm=self.penetration_depth_mm,
                bend_angle_deg=self.bend_angle_deg,
                front_chain=self.front_chain,
                rear_chain=self.rear_chain,
                prior_flanges=self.prior_flanges,
                box_ears=self.box_ears,
            )
        else:
            self._manifold, self._components = _build_articulated_sheet_manifolds(
                thickness_mm=self.thickness_mm,
                bend_length_mm=self.bend_length_mm,
                front_flange_mm=self.front_flange_mm,
                rear_flange_mm=self.rear_flange_mm,
                v_opening_mm=self.v_opening_mm,
                penetration_depth_mm=self.penetration_depth_mm,
                bend_angle_deg=self.bend_angle_deg,
                prior_flanges=self.prior_flanges,
                box_ears=self.box_ears,
            )
        self._link_solid = None
        self._mesh_cache = None
        self._binary_cache = None
        self._self_intersect_cache = None

    def set_bend_state(
        self,
        *,
        penetration_depth_mm: float,
        bend_angle_deg: float,
        punch_tip_y_mm: Optional[float] = None,
    ) -> bool:
        """Directly update the articulated fold state; returns True if mesh rebuilt."""
        new_d = max(0.0, float(penetration_depth_mm))
        new_alpha = max(15.0, min(180.0, float(bend_angle_deg)))
        new_tip = (
            float(punch_tip_y_mm)
            if punch_tip_y_mm is not None
            else compute_punch_tip_y_mm(self.thickness_mm, new_d, new_alpha)
        )
        changed = (
            abs(new_d - self.penetration_depth_mm) > 1e-4
            or abs(new_alpha - self.bend_angle_deg) > 1e-3
        )
        self.punch_tip_y_mm = new_tip
        if not changed:
            return False
        self.penetration_depth_mm = new_d
        self.bend_angle_deg = new_alpha
        self.mesh_version += 1
        self._rebuild_geometry()
        return True

    def step_process(
        self,
        t_work_tool_prev: np.ndarray,
        t_work_tool_curr: np.ndarray,
        process_io: Mapping[str, Any],
    ) -> ProcessStepOutput:
        """Advance articulated sheet deformation from process_io or punch tip transform."""
        if "penetration_depth_mm" in process_io or "bend_angle_deg" in process_io:
            d = float(process_io.get("penetration_depth_mm", self.penetration_depth_mm))
            alpha = float(process_io.get("bend_angle_deg", self.bend_angle_deg))
            tip_y = process_io.get("punch_tip_y_mm")
            modified = self.set_bend_state(
                penetration_depth_mm=d,
                bend_angle_deg=alpha,
                punch_tip_y_mm=float(tip_y) if tip_y is not None else None,
            )
        else:
            # Infer from tool Y position in Workpiece Local Frame (`^Work T_Tool`)
            y_tip = float(t_work_tool_curr[1, 3])
            self.punch_tip_y_mm = y_tip
            if y_tip < self.thickness_mm and bool(process_io.get("is_bending", True)):
                d_est = max(0.0, self.thickness_mm - y_tip)
                alpha_est = compute_bend_angle_from_penetration(d_est, 5.42, 90.0)
                modified = self.set_bend_state(
                    penetration_depth_mm=d_est,
                    bend_angle_deg=alpha_est,
                    punch_tip_y_mm=y_tip,
                )
            else:
                modified = False

        vol = float(self._manifold.volume())
        return ProcessStepOutput(
            modified=modified,
            removed_volume_mm3=0.0,
            remaining_volume_mm3=vol,
            mesh_version=self.mesh_version,
            mesh_data=self.get_mesh_data() if modified else None,
            metrics={"workpiece_deform": self.workpiece_deform},
        )

    def get_link_solid(self) -> LinkSolid:
        """Return watertight `LinkSolid` of current E22 sheet in Workpiece Local Frame."""
        if self._link_solid is None:
            tm = manifold_to_trimesh(self._manifold, color_hex=SHEET_COLOR_HEX)
            pts = sample_surface_points(tm, n_samples=192)
            self._link_solid = LinkSolid(
                manifold=self._manifold,
                trimesh=tm,
                surface_points=pts,
                color_hex=SHEET_COLOR_HEX,
            )
        return self._link_solid

    def get_mesh_data(self) -> MeshData:
        if self._mesh_cache is None:
            self._mesh_cache = manifold_to_mesh_data(self._manifold, version=self.mesh_version)
        return self._mesh_cache

    def get_mesh_binary(self) -> bytes:
        if self._binary_cache is None:
            self._binary_cache = encode_workpiece_mesh_binary(self.get_mesh_data())
        return self._binary_cache

    def check_self_intersection(
        self,
    ) -> Tuple[bool, float, Optional[Tuple[float, float, float]]]:
        """Detect true 3D self-intersection between non-adjacent flange solids of E22."""
        if self._self_intersect_cache is not None:
            return self._self_intersect_cache

        n = len(self._components)
        for i in range(n):
            name_a, mf_a = self._components[i]
            for j in range(i + 1, n):
                name_b, mf_b = self._components[j]
                # Skip parent wing <-> its directly attached prior flange or chain neighbor
                if are_adjacent_sheet_components(name_a, name_b):
                    continue
                hit, vol, pt = compute_manifold_overlap(mf_a, mf_b)
                if hit:
                    self._self_intersect_cache = (True, vol, pt)
                    return self._self_intersect_cache

        self._self_intersect_cache = (False, 0.0, None)
        return self._self_intersect_cache

    def inspect_result(self, query: Mapping[str, Any]) -> Dict[str, Any]:
        solid = self.get_link_solid()
        vol = solid.volume_mm3
        ratio = vol / self._initial_volume_mm3 if self._initial_volume_mm3 > 1e-9 else 1.0
        self_hit, self_vol, _ = self.check_self_intersection()
        return {
            **self.workpiece_deform,
            "volume_mm3": round(vol, 4),
            "initial_volume_mm3": round(self._initial_volume_mm3, 4),
            "volume_conservation_ratio": round(ratio, 6),
            "is_watertight": solid.is_watertight,
            "self_intersecting": self_hit,
            "self_intersection_volume_mm3": round(self_vol, 6),
            "mesh_version": self.mesh_version,
        }


# ---------------------------------------------------------------------------
# Mandatory E01..E26 12-Rule Collision & Guard Evaluator
# ---------------------------------------------------------------------------


def _normalize_world_point(
    pt_local: Optional[Tuple[float, float, float]],
    pose: np.ndarray,
) -> Optional[Tuple[float, float, float]]:
    if pt_local is None:
        return None
    v = pose[:3, :3] @ np.asarray(pt_local, dtype=np.float64) + pose[:3, 3]
    return (float(v[0]), float(v[1]), float(v[2]))


def evaluate_pressbrake_safety(
    *,
    manifest: MachineManifest,
    collision_engine: CollisionEngine,
    kin_state: KinematicState,
    plugin: PressbrakeBendingPlugin,
    cycle_phase: str = "Idle",
    sub_phase: Optional[str] = None,
    punch: Optional[Any] = None,
    die: Optional[Any] = None,
    calibration: Optional[Any] = None,
    aopd_obstructed: bool = False,
    extra_obstructions: Optional[Mapping[str, Tuple[LinkSolid, np.ndarray]]] = None,
    min_finger_spacing_mm: float = MIN_FINGER_CENTER_DIST_MM,
    t_work_override: Optional[np.ndarray] = None,
    sf_angles_deg: Optional[Mapping[str, Optional[float]]] = None,
    sf_drift_threshold_deg: float = 3.0,
) -> CollisionReport:
    """Evaluate all 12 mandatory pressbrake collision & guard rules (`collision-and-safety.v1.1.md` §4).

    Preserves the Non-Negotiable Shell Visibility Safety Invariant: hidden or X-rayed shells
    (e.g., `E24_top_hood`, `E01_side_frame_L/R`, `E02_lower_bed`) are NEVER excluded.
    """
    mute_offset = float(_attr_or_key(calibration, "defaultMuteOffsetMm", 4.0))
    punch_radius = float(_attr_or_key(punch, "radiusMm", 1.0))
    aopd_installed = bool(manifest.runtime_options.aopd_laser_guard_installed)

    # Determine punch tip Y in World Frame
    t_tool = kin_state.mount_poses.get("active_tool")
    if t_tool is not None:
        y_punch_tip = float(t_tool[1, 3])
    else:
        y1 = float(kin_state.axis_values.get("Y1", 83.0))
        y2 = float(kin_state.axis_values.get("Y2", 83.0))
        y_punch_tip = 0.5 * (y1 + y2)

    y_mute = plugin.thickness_mm + mute_offset
    sp = sub_phase if (sub_phase is not None and sub_phase != "None") else None

    if sp is not None:
        is_rapid_phase = sp in ("FastApproach", "FastReturn")
        # Prioritize explicit v1.3 SubPhase for AOPD muting & bending contact!
        aopd_active = (
            aopd_installed
            and sp in ("FastApproach", "MuteTransition")
            and (sp == "FastApproach" or y_punch_tip > y_mute - 1e-6)
        )
        is_bending_contact = sp in (
            "PinchPointClamp",
            "BendingPress",
            "Dwell",
            "AngleCheckReHit",
            "WaitUnloadHold",
            "Decompression",
        )
    else:
        is_bending_phase = cycle_phase in ("Bending", "Dwell", "Decompression")
        is_rapid_phase = cycle_phase in ("FastApproach", "Returning")
        # AOPD active strictly BEFORE Mute Point when installed & descending; muted at/below Mute!
        aopd_active = (
            aopd_installed
            and (y_punch_tip > y_mute - 1e-6)
            and (cycle_phase in ("FastApproach", "MuteTransition", "Bending"))
        )
        # In 9-value Smc606FakeTransport baseline, "Bending" begins above Mute; treat below Mute as active bend
        is_bending_contact = is_bending_phase and (y_punch_tip <= y_mute + 1e-6)

    sheet_solid = plugin.get_link_solid()
    extra_poses: Dict[str, np.ndarray] = {}
    if t_work_override is not None:
        t_work = np.asarray(t_work_override, dtype=np.float64)
        sheet_mount_name: Optional[str] = None
        extra_poses[SHEET_BODY_ID] = t_work
    else:
        t_work = kin_state.mount_poses.get("workpiece", np.eye(4, dtype=np.float64))
        sheet_mount_name = "workpiece"

    # Register dynamic E22 solid & any temporary obstruction solids cleanly on CollisionEngine
    # Note: remove WORKPIECE_STOCK alias if present during check to prevent duplicate sheet events
    had_wp_stock = "WORKPIECE_STOCK" in getattr(collision_engine, "_dynamic_solids", {})
    saved_wp_stock = (
        collision_engine._dynamic_solids.get("WORKPIECE_STOCK") if had_wp_stock else None
    )
    if had_wp_stock:
        collision_engine.remove_dynamic_solid("WORKPIECE_STOCK")

    collision_engine.set_dynamic_solid(SHEET_BODY_ID, sheet_solid, mount_name=sheet_mount_name)

    temp_extra_ids: List[str] = []
    if extra_obstructions:
        for obs_id, (obs_solid, obs_pose) in extra_obstructions.items():
            collision_engine.set_dynamic_solid(obs_id, obs_solid, mount_name=None)
            extra_poses[obs_id] = np.asarray(obs_pose, dtype=np.float64)
            temp_extra_ids.append(obs_id)

    try:
        io_state = ProcessIOState(
            spindle_on=False,
            is_rapid=is_rapid_phase,
            is_bending=is_bending_contact,
            aopd_active=aopd_active,
        )
        base_report = collision_engine.check(
            kin_state,
            io_state,
            extra_poses=extra_poses if extra_poses else None,
        )
    finally:
        for obs_id in temp_extra_ids:
            collision_engine.remove_dynamic_solid(obs_id)
        if saved_wp_stock is not None:
            wp_sol, wp_mnt = saved_wp_stock
            collision_engine.set_dynamic_solid("WORKPIECE_STOCK", wp_sol, mount_name=wp_mnt)

    events: List[CollisionEvent] = list(base_report.events)

    # --- Rule 2 Refinement: E22 <-> E14 Punch-Tip ±0.05 mm Exemption vs Punch Body/Horn CRITICAL ---
    punch_pose = kin_state.link_poses.get("E14_upper_punch")
    punch_solid = collision_engine._static_solids.get("E14_upper_punch")
    if punch_pose is not None and punch_solid is not None:
        mf_punch_w = punch_solid.manifold.transform(punch_pose[:3, :])
        mf_sheet_w = sheet_solid.manifold.transform(t_work[:3, :])
        hit_pe, vol_pe, pt_pe = compute_manifold_overlap(mf_punch_w, mf_sheet_w)
        # Filter out generic base E14<->E22 event so our exact ±0.05 mm classifier owns it
        events = [
            ev
            for ev in events
            if {ev.a, ev.b} != {"E14_upper_punch", SHEET_BODY_ID}
        ]
        if hit_pe:
            # Valid ±0.05 mm contact band strictly around the punch tip along bend_length_mm
            z_center = float(t_work[2, 3])
            tip_zone = m3d.Manifold.cube(
                [
                    2.0 * (punch_radius + PUNCH_TIP_PROCESS_TOLERANCE_MM) + 0.10,
                    2.0 * PUNCH_TIP_PROCESS_TOLERANCE_MM,
                    plugin.bend_length_mm + 0.10,
                ],
                center=True,
            ).translate([0.0, y_punch_tip, z_center])
            inter_pe = mf_punch_w ^ mf_sheet_w
            outside_tip = inter_pe - tip_zone
            outside_vol = 0.0 if outside_tip.is_empty() else float(outside_tip.volume())

            if is_bending_contact and outside_vol <= OVERLAP_VOLUME_EPS_MM3:
                events.append(
                    CollisionEvent(
                        a="E14_upper_punch",
                        b=SHEET_BODY_ID,
                        level="PROCESS",
                        severity="PROCESS",
                        overlap_volume_mm3=vol_pe,
                        message="Valid punch-tip bending contact within ±0.05 mm tolerance",
                        point=pt_pe,
                    )
                )
            else:
                bb = outside_tip.bounding_box() if outside_vol > OVERLAP_VOLUME_EPS_MM3 else None
                crit_pt = (
                    (
                        0.5 * (float(bb[0]) + float(bb[3])),
                        0.5 * (float(bb[1]) + float(bb[4])),
                        0.5 * (float(bb[2]) + float(bb[5])),
                    )
                    if bb is not None
                    else pt_pe
                )
                reason = (
                    "outside ±0.05 mm punch-tip zone (body/horn interference)"
                    if is_bending_contact
                    else f"during non-bending phase '{cycle_phase}'"
                )
                events.append(
                    CollisionEvent(
                        a="E14_upper_punch",
                        b=SHEET_BODY_ID,
                        level="CRITICAL",
                        severity="CRITICAL",
                        overlap_volume_mm3=outside_vol if outside_vol > OVERLAP_VOLUME_EPS_MM3 else vol_pe,
                        message=f"Sheet collided with E14_upper_punch {reason}",
                        point=crit_pt,
                    )
                )
        elif is_bending_contact and plugin.penetration_depth_mm > 0.0:
            # Active bending with tangential punch-tip contact on inner hinge -> PROCESS
            events.append(
                CollisionEvent(
                    a="E14_upper_punch",
                    b=SHEET_BODY_ID,
                    level="PROCESS",
                    severity="PROCESS",
                    overlap_volume_mm3=0.0,
                    message="Active air-bending punch-tip contact (±0.05 mm)",
                    point=(0.0, y_punch_tip, float(t_work[2, 3])),
                )
            )

    # --- Rule 7: E20 (Z1) <-> E21 (Z2) Minimum Finger Center Distance (< 85 mm -> CRITICAL) ---
    z1_val = float(kin_state.axis_values.get("Z1", 550.0))
    z2_val = float(kin_state.axis_values.get("Z2", 1950.0))
    finger_spacing = z2_val - z1_val
    if finger_spacing < float(min_finger_spacing_mm) - 1e-9:
        already_has_z_crit = any(
            ev.level == "CRITICAL"
            and {ev.a, ev.b} == {"E20_bg_z1_finger", "E21_bg_z2_finger"}
            for ev in events
        )
        if not already_has_z_crit:
            x_val = float(kin_state.axis_values.get("X", 100.0))
            r_val = float(kin_state.axis_values.get("R", 20.0))
            events.append(
                CollisionEvent(
                    a="E20_bg_z1_finger",
                    b="E21_bg_z2_finger",
                    level="CRITICAL",
                    severity="CRITICAL",
                    overlap_volume_mm3=0.0,
                    message=(
                        f"Backgauge finger collision: Z2 - Z1 = {finger_spacing:.2f} mm "
                        f"< MinFingerCenterDistMm ({min_finger_spacing_mm:.1f} mm)"
                    ),
                    point=(x_val, r_val, 0.5 * (z1_val + z2_val)),
                )
            )

    # --- Rule 8: E22 <-> E22 Sheet Self-Intersection -> CRITICAL ---
    self_hit, self_vol, self_pt_local = plugin.check_self_intersection()
    if self_hit:
        events.append(
            CollisionEvent(
                a=SHEET_BODY_ID,
                b=SHEET_BODY_ID,
                level="CRITICAL",
                severity="CRITICAL",
                overlap_volume_mm3=self_vol,
                message="Sheet metal self-intersection detected between closed flanges",
                point=_normalize_world_point(self_pt_local, t_work),
            )
        )

    # --- Rule 9: E22 Upward Rear Wing <-> E20, E21 (Fingers) Proximity ADVISORY during Bending ---
    advisory_thresh = float(manifest.collision_rules.advisory_threshold_mm)
    if is_bending_contact and plugin.penetration_depth_mm > 0.0:
        for finger_id in ("E20_bg_z1_finger", "E21_bg_z2_finger"):
            already_adv = any(
                ev.level == "ADVISORY" and {ev.a, ev.b} == {SHEET_BODY_ID, finger_id}
                for ev in events
            )
            if already_adv:
                continue
            finger_solid = collision_engine._static_solids.get(finger_id)
            finger_pose = kin_state.link_poses.get(finger_id)
            if finger_solid is not None and finger_pose is not None:
                cm = collision_engine._compute_watchlist_clearance(
                    SHEET_BODY_ID,
                    finger_id,
                    sheet_solid,
                    t_work,
                    finger_solid,
                    finger_pose,
                    None,
                )
                if cm.distance_mm < advisory_thresh:
                    midpoint = (
                        0.5 * (cm.point_a[0] + cm.point_b[0]),
                        0.5 * (cm.point_a[1] + cm.point_b[1]),
                        0.5 * (cm.point_a[2] + cm.point_b[2]),
                    )
                    events.append(
                        CollisionEvent(
                            a=SHEET_BODY_ID,
                            b=finger_id,
                            level="ADVISORY",
                            severity="ADVISORY",
                            overlap_volume_mm3=0.0,
                            message=(
                                f"Upward rear wing approaches {finger_id} "
                                f"({cm.distance_mm:.2f} mm < {advisory_thresh:.1f} mm) — "
                                "enable Backgauge Retract at Pinch Point"
                            ),
                            point=midpoint,
                        )
                    )

    # --- Rule 11: Explicit External AOPD Obstruction Flag before Mute -> GUARD_TRIP ---
    if aopd_obstructed and aopd_active:
        already_aopd = any(
            ev.level == "GUARD_TRIP" and "E12_aopd_laser_guard" in {ev.a, ev.b}
            for ev in events
        )
        if not already_aopd:
            events.append(
                CollisionEvent(
                    a="E12_aopd_laser_guard",
                    b="AOPD_OBSTRUCTION",
                    level="GUARD_TRIP",
                    severity="GUARD_TRIP",
                    overlap_volume_mm3=0.0,
                    message="AOPD laser curtain obstructed prior to Mute Point",
                    point=(0.0, y_punch_tip - 2.5, float(t_work[2, 3])),
                )
            )

    # --- Sheet Follower Cam Tracking Drift Advisory (> 3.0 deg) ---
    if sf_angles_deg and is_bending_contact and plugin.bend_angle_deg < 179.9:
        wing_deg = 0.5 * (180.0 - float(plugin.bend_angle_deg))
        for sf_id, sf_ang in sf_angles_deg.items():
            if sf_ang is None or not math.isfinite(float(sf_ang)):
                continue
            drift = abs(float(sf_ang) - wing_deg)
            if drift > float(sf_drift_threshold_deg):
                events.append(
                    CollisionEvent(
                        a=str(sf_id),
                        b=SHEET_BODY_ID,
                        level="ADVISORY",
                        severity="ADVISORY",
                        overlap_volume_mm3=0.0,
                        message=(
                            f"SF_CAM_TRACKING_DRIFT: {sf_id} ({float(sf_ang):.2f} deg) "
                            f"drifts {drift:.2f} deg from sheet wing ({wing_deg:.2f} deg > "
                            f"{float(sf_drift_threshold_deg):.1f} deg)"
                        ),
                        point=(0.0, float(t_work[1, 3]), float(t_work[2, 3])),
                    )
                )

    has_fatal = any(ev.level == "CRITICAL" for ev in events)
    has_guard = any(ev.level == "GUARD_TRIP" for ev in events)
    min_clr = base_report.min_clearance_mm
    return CollisionReport(
        events=events,
        clearances=base_report.clearances,
        has_fatal_crash=has_fatal,
        has_guard_trip=has_guard,
        min_clearance_mm=min_clr,
    )
