"""Real `MR-AE20` Coaxial Dual-Wheel `Y`-Spindle CAM Synthesizer (`Phase 1 Probe -> 2A Gash -> 2B Secondary -> 2C Primary`) (M16.2).

Synthesizes single-setup ISO G-code (`.nc`) and bench-safe `Smc606MotionPlan` (`SMC604-BAS`,
`allow_live_hardware=False`) for `mr_ae20_dualwheel_grinder`:
1. **Phase 1 — Closed-Loop 2-Station Probing (`LTC0_AXIAL_SETTER` + `LTC1_ROTARY_SETTER`):**
   - Station 1 (`IN20`) axial `+X` touch-off recovering `measured_stickout_mm` (`<= 2 µm`).
   - Station 2 (`IN21`) 5-step rotary helical flute probe recovering `c0_datum_deg` &
     `flute_c_angles_deg` (`<= 0.05°`) with mandatory `+Z` lift clear before `-X` retract.
2. **Phase 2A — End-Face Center Gash on Wheel #1 Outer (`+Y`, Lower Quadrant `~4:15–4:30`):**
   - Opens center chip-evacuation gash across `1..Z` flutes (`monotonic +C`, safe `-X` feed
     backoff before every rotary index) without nicking primary cutting edges or adjacent flutes,
     and with complete axial `Y` separation from Wheel #2.
3. **Phase 2B (`Secondary Clearance`, `Low-Z`) -> Phase 2C (`Primary Clearance`, `Mid-Z` last)
   on Wheel #2 Inner (`-Y` `1A1` Cylindrical OD, Upper Quadrant `~2:15–2:45`, `Z_edge > Z_wheel`):**
   - Exact **Secant Midpoint Compensation**:
       `Z_wheel,1 = Z_edge - 0.5 * w1 - R_eff2 * sin(α1)`
       `Z_wheel,2 = Z_edge - 0.5 * (w1 + w2) - R_eff2 * sin(α2)`
   - Enforces `y_inner_edge >= 0` (`+X` pure plunge when `R_tool <= W_wheel2`, and coordinated
     safe `-Y` traverse when `R_tool > W_wheel2` on `Ø16–20 mm`), multi-pass
     `Rough -> Finish -> Spark-Out`, and independent `wheel1_wear_mm`, `wheel2_wear_mm`,
     `wheel2_width_mm`, `setter_offset_xyz_mm` compensation.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from machine_sim.cam.endface_synthesizer import (
    EndfaceCamParams,
    SegmentPhase,
    Smc606MotionPlan,
    Smc606MotionSegment,
    _bounded_limits_map,
    _build_multipass_schedule,
    _clamp_within_limits,
    compute_helical_t_profile_timing,
    compute_t_profile_timing,
    default_axis_limits_for_manifest,
    unwrap_flute_c_angles_deg,
)
from machine_sim.cam.mr_ae20_probing import (
    DualWheelCalibrationResult,
    DualWheelDressingCalibration,
    MrAe20MountingUncertainty,
    MrAe20ProbingConfig,
    MrAe20ProbingResult,
    _effective_gullet_span_deg,
    apply_setter_offset_to_manifest,
    build_prefluted_endmill_solid,
    calibrate_dualwheel_pack,
    compute_rotary_pad_left_offset_ratio,
    get_cached_link_solid,
    run_mr_ae20_two_station_probing,
)
from machine_sim.cam.smc606_sil_runner import (
    Smc606SilVerificationReport,
    run_smc606_closed_loop_sil,
)
from machine_sim.certification.grinder_cert_gate import (
    CertificationTargets,
    GrinderCertificationReport,
    run_grinder_cam_certification,
)
from machine_sim.certification.workspace_catalog import GrinderToolRecipe
from machine_sim.core.geometry_builder import LinkSolid, _make_link_solid, build_link_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest, RevolvedProfileGeometrySpec
from machine_sim.drivers.trajectory_player import home_axes_for_manifest
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin

MrAe20DualWheelCycleMode = Literal[
    "endface_only",
    "helical_od_only",
    "complete_single_setup_regrind",
]


class MrAe20DualWheelCamParams(BaseModel):
    """Process, dual-wheel wear & calibration parameters for `MR-AE20` single-setup CAM."""

    model_config = ConfigDict(extra="ignore")

    cycle_mode: MrAe20DualWheelCycleMode = "endface_only"
    verify_all_flutes_integrity: bool = False
    max_radial_runout_mm: float = Field(default=0.06, gt=0.002, le=1.0)
    max_radial_chip_mm: float = Field(default=0.08, gt=0.002, le=1.5)
    dressing_calibration: Optional[DualWheelDressingCalibration] = None

    include_corner_chamfer: bool = False
    chamfer_width_mm: float = Field(default=0.35, gt=0.05, le=4.0)
    chamfer_angle_deg: float = Field(default=45.0, ge=15.0, le=75.0)
    max_helical_block_c_deg: float = Field(default=1.0, gt=0.25, le=15.0)

    wheel1_nominal_diameter_mm: float = Field(default=120.0, gt=50.0, le=250.0)
    wheel2_nominal_diameter_mm: float = Field(default=125.0, gt=50.0, le=250.0)
    wheel1_wear_mm: float = Field(default=0.0, ge=0.0, le=12.0)
    wheel2_wear_mm: float = Field(default=0.0, ge=0.0, le=12.0)
    wheel2_width_mm: float = Field(default=10.0, gt=3.0, le=25.0)
    wheel1_bevel_angle_deg: float = Field(default=44.53, ge=15.0, le=75.0)
    spacer_width_mm: float = Field(default=4.5, ge=1.0, le=20.0)
    wheel1_width_mm: float = Field(default=7.3, gt=3.0, le=15.0)
    setter_offset_xyz_mm: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    faceoff_stock_mm: float = Field(default=0.10, ge=0.0, le=1.5)
    pocket_x_approach_clearance_mm: float = Field(default=3.5, ge=0.5, le=40.0)
    max_search_distance_mm: float = Field(default=8.5, ge=0.5, le=40.0)
    probe_fast_feed_mm_min: float = Field(default=480.0, gt=5.0, le=5000.0)

    gash_quadrant_angle_deg: float = Field(default=28.0, ge=12.0, le=48.0)
    gash_axial_depth_mm: Optional[float] = Field(default=None, gt=0.1, le=4.0)
    rough_stock_mm: float = Field(default=0.08, ge=0.0, le=2.0)
    rough_passes: int = Field(default=1, ge=0, le=25)
    finish_passes: int = Field(default=1, ge=1, le=15)
    spark_out_passes: int = Field(default=1, ge=0, le=10)

    cut_feed_mm_min: float = Field(default=220.0, gt=1.0, le=10000.0)
    plunge_feed_mm_min: float = Field(default=120.0, gt=1.0, le=5000.0)
    rapid_linear_mm_min: float = Field(default=3000.0, gt=10.0, le=30000.0)
    rotary_index_deg_s: float = Field(default=90.0, gt=1.0, le=720.0)
    probe_feed_mm_min: float = Field(default=60.0, gt=1.0, le=600.0)
    rotary_probe_deg_min: float = Field(default=180.0, gt=5.0, le=3600.0)
    safe_retract_mm: float = Field(default=8.0, ge=2.0, le=80.0)
    tacc_s: float = Field(default=0.08, gt=0.0, le=5.0)
    tdec_s: float = Field(default=0.08, gt=0.0, le=5.0)


class MrAe20DualWheelSynthesisResult(BaseModel):
    """Complete artifacts, probing recovery, dual-wheel telemetry & certification for M16.2."""

    model_config = ConfigDict(extra="ignore", arbitrary_types_allowed=True)

    gcode_text: str
    motion_plan: Smc606MotionPlan
    probing: MrAe20ProbingResult
    certification: GrinderCertificationReport
    certification_markdown: str
    stl_bytes: bytes = Field(exclude=True, repr=False)

    effective_manifest: MachineManifest = Field(exclude=True, repr=False)
    initial_workpiece_solid: LinkSolid = Field(exclude=True, repr=False)
    frames: List[Any] = Field(default_factory=list, exclude=True, repr=False)
    plugin: Optional[Any] = Field(default=None, exclude=True, repr=False)
    params: MrAe20DualWheelCamParams = Field(default_factory=MrAe20DualWheelCamParams)
    tool_recipe: GrinderToolRecipe
    resolved_targets: CertificationTargets

    wheel1_effective_radius_mm: float
    wheel2_effective_radius_mm: float
    wheel2_width_mm: float
    z_wheel_primary_world_mm: float
    z_wheel_secondary_world_mm: float
    z_axis_primary_mm: float
    z_axis_secondary_mm: float
    x_axis_primary_finish_mm: float
    x_axis_secondary_finish_mm: float
    min_y_inner_edge_mm: float
    used_y_step_traverse: bool
    gash_removed_volume_mm3: float
    faceoff_removed_volume_mm3: float = 0.0
    secondary_land_span_mm: float
    cycle_mode: MrAe20DualWheelCycleMode = "endface_only"
    wheel1_spacer_clearance_mm: float = 0.0
    od_removed_volume_mm3: float = 0.0
    chamfer_removed_volume_mm3: float = 0.0
    dressing_calibration_result: Optional[DualWheelCalibrationResult] = None


def _wheel_ngon_front_dx_mm(r_wheel_mm: float, dz_mm: float, n_sections: int = 256) -> float:
    """Return exact `-X` offset `x_wheel - x_w0 < 0` on an `n_sections`-gon revolved wheel at height `dz_mm`."""
    r = max(1e-6, float(r_wheel_mm))
    dz_abs = min(0.9999 * r, max(0.0, abs(float(dz_mm))))
    dphi = 2.0 * math.pi / float(max(16, int(n_sections)))
    phi_est = math.asin(dz_abs / r)
    k0 = max(0, int(math.floor(phi_est / dphi)))
    z0 = r * math.sin(float(k0) * dphi)
    z1 = r * math.sin(float(k0 + 1) * dphi)
    if k0 > 0 and dz_abs < z0:
        k0 -= 1
        z0 = r * math.sin(float(k0) * dphi)
        z1 = r * math.sin(float(k0 + 1) * dphi)
    elif dz_abs > z1:
        k0 += 1
        z0 = r * math.sin(float(k0) * dphi)
        z1 = r * math.sin(float(k0 + 1) * dphi)
    x0 = -r * math.cos(float(k0) * dphi)
    x1 = -r * math.cos(float(k0 + 1) * dphi)
    span_z = max(1e-12, z1 - z0)
    t = max(0.0, min(1.0, (dz_abs - z0) / span_z))
    return x0 + t * (x1 - x0)


def compute_secant_midpoint_wheel_z_mm(
    *,
    z_edge_mm: float,
    w1_mm: float,
    w2_mm: float,
    alpha1_deg: float,
    alpha2_deg: float,
    r_eff2_mm: float,
) -> Tuple[float, float]:
    """Compute exact Secant Midpoint Compensation heights `(Z_wheel,1, Z_wheel,2)` in world `mm`.

    Equations (`Z_edge > Z_wheel,1 > Z_wheel,2` in upper-quadrant cylindrical OD contact):
        `Z_wheel,1 = Z_edge - 0.5 * w1 - R_eff2 * sin(α1)`
        `Z_wheel,2 = Z_edge - 0.5 * (w1 + w2) - R_eff2 * sin(α2)`
    """
    if r_eff2_mm <= 0.0:
        raise ValueError(f"r_eff2_mm must be > 0, got {r_eff2_mm}")
    if w1_mm <= 0.0 or w2_mm <= 0.0:
        raise ValueError(f"w1_mm and w2_mm must be > 0, got w1={w1_mm}, w2={w2_mm}")
    z_w1 = float(z_edge_mm) - 0.5 * float(w1_mm) - float(r_eff2_mm) * math.sin(math.radians(float(alpha1_deg)))
    z_w2 = (
        float(z_edge_mm)
        - 0.5 * (float(w1_mm) + float(w2_mm))
        - float(r_eff2_mm) * math.sin(math.radians(float(alpha2_deg)))
    )
    return z_w1, z_w2


def apply_dualwheel_wear_and_setter_to_manifest(
    manifest: MachineManifest,
    params: MrAe20DualWheelCamParams,
) -> Tuple[MachineManifest, float, float]:
    """Return calibrated manifest with independent Wheel #1 / Wheel #2 wear & width + setter offsets."""
    m_set = apply_setter_offset_to_manifest(manifest, params.setter_offset_xyz_mm)
    r_eff1 = max(28.0, 0.5 * float(params.wheel1_nominal_diameter_mm) - float(params.wheel1_wear_mm))
    r_eff2 = max(28.0, 0.5 * float(params.wheel2_nominal_diameter_mm) - float(params.wheel2_wear_mm))
    w_w2 = float(params.wheel2_width_mm)
    w_sp = float(params.spacer_width_mm)
    w_w1 = float(params.wheel1_width_mm)
    bevel_deg = float(params.wheel1_bevel_angle_deg)

    r_bore = 16.0
    r_spacer = 24.0
    bevel_radial_span = min(6.0, max(2.5, r_eff1 - r_spacer - 2.0))
    dz_bevel = bevel_radial_span / max(0.15, math.tan(math.radians(bevel_deg)))
    z_sp_end = w_w2 + w_sp
    z_w1_apex = z_sp_end + dz_bevel
    z_w1_outer = max(z_w1_apex + 1.2, z_sp_end + w_w1)

    new_profile_rz = [
        [r_bore, 0.0],
        [round(r_eff2, 6), 0.0],
        [round(r_eff2, 6), round(w_w2, 6)],
        [r_spacer, round(w_w2, 6)],
        [r_spacer, round(z_sp_end, 6)],
        [round(max(26.0, r_eff1 - bevel_radial_span), 6), round(z_sp_end, 6)],
        [round(r_eff1, 6), round(z_w1_apex, 6)],
        [round(max(26.0, r_eff1 - 1.5), 6), round(z_w1_outer, 6)],
        [r_bore, round(z_w1_outer, 6)],
    ]

    raw = m_set.model_dump(mode="python")
    for lk in raw.get("links", []):
        if lk.get("id") == "grinding_wheel":
            geom = lk.get("geometry", {})
            geom["type"] = "revolved_profile"
            geom["profile_rz"] = new_profile_rz
            geom["abrasive_segments"] = [[1, 2], [5, 6], [6, 7]]
            geom["sections"] = 256
            lk["geometry"] = geom
            break

    return MachineManifest.model_validate(raw), r_eff1, r_eff2


def _clamp_ax(
    axis: str,
    val: float,
    bounds_map: Mapping[str, Tuple[float, float]],
    margin: float = 0.5,
) -> float:
    return _clamp_within_limits(float(val), bounds_map.get(axis), margin=margin)


def _unwrap_above_floor(target_c_mod_360: float, floor_c: float) -> float:
    """Return smallest `C >= floor_c` congruent to `target_c_mod_360 (mod 360)`."""
    cand = float(target_c_mod_360) % 360.0
    if cand < floor_c - 1e-7:
        turns = math.ceil((floor_c - cand - 1e-7) / 360.0)
        cand += 360.0 * float(turns)
    return round(cand, 6)


def _solve_helical_od_pass_on_wheel2(
    *,
    r_tool_mm: float,
    beta_deg: float,
    r_wheel2_mm: float,
    w_wheel2_mm: float,
    spacer_width_mm: float,
    alpha_target_deg: float,
    u_a_mm: float,
    v_a_mm: float,
    u_b_mm: float,
    v_b_mm: float,
    x_w0_mm: float,
    y_w0_mm: float,
    use_spacer_edge: bool = False,
) -> Tuple[float, float, float, float]:
    """Solve exact 3D helical cylindrical-wheel envelope `(y_wp_world, q_z_axis, c_base_deg, x0_world)`
    on `Y`-spindle Wheel #2 (`1A1`, `Y in [y_w0, y_w0 + w_wheel2]`) in `< 1 ms`.
    """
    if abs(beta_deg) < 1e-4:
        a_r0 = math.radians(alpha_target_deg)
        y_t0 = u_a_mm * math.cos(a_r0) - v_a_mm * math.sin(a_r0)
        z_t0 = u_a_mm * math.sin(a_r0) + v_a_mm * math.cos(a_r0)
        y_b0 = u_b_mm * math.cos(a_r0) - v_b_mm * math.sin(a_r0)
        y_contact0 = min(
            2.0,
            max(0.85, 0.22 * w_wheel2_mm),
            max(0.85, w_wheel2_mm + spacer_width_mm - r_tool_mm - 1.1),
        )
        y_wp_loc0 = (
            (w_wheel2_mm - 0.22 - max(0.0, y_b0))
            if use_spacer_edge
            else (y_contact0 - y_t0)
        )
        return (
            y_w0_mm + y_wp_loc0,
            z_t0 + r_wheel2_mm,
            90.0 + alpha_target_deg,
            x_w0_mm,
        )

    k_h = math.tan(math.radians(beta_deg)) / max(0.5, r_tool_mm)
    span_factor = 1.025 if u_a_mm <= 1e-4 else 1.03
    u_b_eval = min(0.92 * r_tool_mm, u_a_mm + span_factor * (u_b_mm - u_a_mm))
    u_m = 0.5 * (u_a_mm + u_b_eval)
    v_m = v_a_mm - 0.5 * (u_b_eval - u_a_mm) * math.tan(math.radians(alpha_target_deg))
    dxs = np.linspace(-32.0, 32.0, 641, dtype=np.float64)[:, None]
    us_2 = np.array([[u_a_mm, u_b_eval]], dtype=np.float64)
    y_contact = min(
        2.0,
        max(0.90, 0.22 * w_wheel2_mm),
        max(0.90, w_wheel2_mm + spacer_width_mm - r_tool_mm - 1.1),
    )

    ac_cur = float(alpha_target_deg)
    dx_s = 0.0
    q_z0 = v_m + r_wheel2_mm
    y_wp_local = y_contact
    va_m = v_a_mm
    for _ in range(10):
        a_r = math.radians(ac_cur)
        y_t = u_m * math.cos(a_r) - v_m * math.sin(a_r)
        z_t = u_m * math.sin(a_r) + v_m * math.cos(a_r)
        y_b_rel = u_b_eval * math.cos(a_r) - v_b_mm * math.sin(a_r)
        m_t = k_h * y_t
        dx_s = r_wheel2_mm * m_t / math.sqrt(1.0 + m_t * m_t)
        q_z0 = z_t + math.sqrt(max(1.0, r_wheel2_mm * r_wheel2_mm - dx_s * dx_s))
        y_wp_local = (
            (w_wheel2_mm - 0.22 - max(0.0, y_b_rel))
            if use_spacer_edge
            else (y_contact - y_t)
        )

        cs = a_r + k_h * (dxs - dx_s)
        sin_c = np.sin(cs)
        cos_c = np.cos(cs)
        z_bot = q_z0 - np.sqrt(np.maximum(0.0, r_wheel2_mm * r_wheel2_mm - dxs * dxs))
        valid_c = cos_c > 0.25
        v_cand = np.where(valid_c, (z_bot - us_2 * sin_c) / np.maximum(0.25, cos_c), 999.0)
        y_at = y_wp_local + us_2 * cos_c - v_cand * sin_c
        ok = valid_c & (y_at >= 0.0) & (y_at <= w_wheel2_mm) & (v_cand > 0.0)
        mins = np.min(np.where(ok, v_cand, 999.0), axis=0)
        va_m = float(mins[0])
        vb_m = float(mins[1])
        if va_m < 900.0 and vb_m < 900.0 and (u_b_eval - u_a_mm) > 1e-6:
            ang_meas = math.degrees(math.atan2(-(vb_m - va_m), u_b_eval - u_a_mm))
            ac_cur = max(0.5, min(68.0, ac_cur + 0.90 * (alpha_target_deg - ang_meas)))

    q_z_exact = q_z0 + (v_a_mm - va_m) * math.cos(math.radians(ac_cur))
    y_wp_world = y_w0_mm + y_wp_local
    return y_wp_world, float(q_z_exact), 90.0 + ac_cur, x_w0_mm + dx_s


def _calibrate_two_pass_helical_od_on_wheel2(
    *,
    r_tool_mm: float,
    beta_deg: float,
    r_wheel2_mm: float,
    w_wheel2_mm: float,
    spacer_width_mm: float,
    r_wheel1_mm: float,
    num_flutes: int,
    alpha1_deg: float,
    alpha2_deg: float,
    w1_mm: float,
    w2_mm: float,
    v0_mm: float,
    dz_chord_comp_mm: float,
    x_w0_mm: float,
    y_w0_mm: float,
    min_pitch_deg: Optional[float] = None,
) -> Tuple[
    Tuple[float, float, float, float],
    Tuple[float, float, float, float],
]:
    """Closed-loop 1D envelope calibration (`< 3 ms`) matching exact radial-slice facet extraction."""
    from machine_sim.plugins.grinding_subtractive import _extract_facets_from_upper_chain

    k_h = math.tan(math.radians(beta_deg)) / max(0.5, r_tool_mm)
    tight_small_4f = abs(k_h) > 0.25 and int(num_flutes) >= 4
    steep_large_56f = (
        (int(num_flutes) >= 5 and abs(beta_deg) >= 39.5)
        or (int(num_flutes) >= 6 and r_tool_mm >= 8.0 and abs(beta_deg) >= 36.5)
        or (int(num_flutes) >= 6 and r_tool_mm >= 9.0 and abs(beta_deg) >= 30.0)
        or (int(num_flutes) == 5 and r_tool_mm >= 9.0 and abs(beta_deg) >= 36.5)
    )
    mid_helix_6f = (
        int(num_flutes) >= 6
        and not tight_small_4f
        and not steep_large_56f
        and 4.8 <= r_tool_mm < 7.5
        and abs(beta_deg) >= 25.0
    )
    use_spacer_edge = (
        int(num_flutes) >= 2
        and (float(r_wheel2_mm) - float(r_wheel1_mm)) >= 0.85
        and float(w_wheel2_mm) >= 4.0
    )
    narrow_kink = (float(alpha2_deg) - float(alpha1_deg)) <= 11.5 and r_tool_mm >= 4.5
    dxs = np.linspace(-18.0, 18.0, 1441, dtype=np.float64)[:, None]
    dxs_1d = dxs[:, 0]
    zb_base_1d = np.sqrt(np.maximum(0.0, r_wheel2_mm * r_wheel2_mm - dxs_1d * dxs_1d))
    adj_pitch_rad = math.radians(
        float(min_pitch_deg)
        if min_pitch_deg is not None
        else (360.0 / float(max(1, int(num_flutes))))
    )
    u_max_grid = min(
        0.95 * r_tool_mm, w1_mm + w2_mm + (0.75 if mid_helix_6f else 0.55)
    )
    n_u = 96 if mid_helix_6f else 80
    us = np.linspace(0.0, max(0.35, u_max_grid), n_u, dtype=np.float64)[None, :]
    v_cyl = np.sqrt(np.maximum(0.0, r_tool_mm * r_tool_mm - us[0] * us[0]))
    min_land_req = min(0.18, 0.55 * w1_mm)
    max_dxs_abs = 0.92 if tight_small_4f else 35.0
    sp_margin = 0.04 if int(num_flutes) >= 6 else 0.12
    y_contact_fb = min(
        2.0,
        max(0.90, 0.22 * w_wheel2_mm),
        max(0.90, w_wheel2_mm + spacer_width_mm - r_tool_mm - 1.1),
    )

    def _eval_single_pass(
        ac_deg: float, ua: float, va: float, ub: float, vb: float, _is_sec: bool = False
    ) -> Tuple[Tuple[float, float, float, float], np.ndarray]:
        if abs(beta_deg) < 1e-4:
            ar0 = math.radians(ac_deg)
            yt0 = ua * math.cos(ar0) - va * math.sin(ar0)
            zt0 = ua * math.sin(ar0) + va * math.cos(ar0)
            yb0 = ub * math.cos(ar0) - vb * math.sin(ar0)
            y_wp0 = (
                (w_wheel2_mm - sp_margin - max(yt0, yb0))
                if use_spacer_edge
                else (y_contact_fb - yt0)
            )
            qz0 = zt0 + r_wheel2_mm
            vc_lin = (zt0 - us[0] * math.sin(ar0)) / max(0.20, math.cos(ar0))
            return (y_w0_mm + y_wp0, float(qz0), 90.0 + ac_deg, x_w0_mm), vc_lin

        ar = math.radians(ac_deg)
        um = 0.5 * (ua + ub)
        vm = 0.5 * (va + vb)
        yt = um * math.cos(ar) - vm * math.sin(ar)
        zt = um * math.sin(ar) + vm * math.cos(ar)
        ya = ua * math.cos(ar) - va * math.sin(ar)
        yb = ub * math.cos(ar) - vb * math.sin(ar)
        mt = k_h * yt
        raw_dxs = r_wheel2_mm * mt / math.sqrt(1.0 + mt * mt)
        if tight_small_4f:
            if int(num_flutes) >= 6:
                eff_max_dx = (0.05 if r_tool_mm <= 2.3 else 0.18) if _is_sec else (0.45 if r_tool_mm <= 2.3 else 0.72)
            else:
                eff_max_dx = 0.05 if _is_sec else 0.90
        elif steep_large_56f:
            if int(num_flutes) >= 6 and r_tool_mm < 7.5:
                eff_max_dx = (0.075 if _is_sec else 0.135) * r_tool_mm
            else:
                eff_max_dx = ((0.31 if _is_sec else 0.355) if int(num_flutes) >= 6 else 0.46) * r_tool_mm
        elif mid_helix_6f:
            # Exact analytical adjacent-flute clearance guard (`< 0.3 ms`):
            # keep full `raw_dxs` whenever clear, or bisect `|dxs_p|` down until the
            # Wheel #2 bottom lobe has >= 25 um strict positive clearance from adjacent edges.
            def _eval_pose_and_adj_pen(dxs_try: float) -> Tuple[float, float, float]:
                qz_t = zt + math.sqrt(max(1.0, r_wheel2_mm * r_wheel2_mm - dxs_try * dxs_try))
                y_loc_t = (
                    (w_wheel2_mm - sp_margin - max(ya, yb))
                    if use_spacer_edge
                    else (y_contact_fb - yt)
                )
                cs_t = ar + k_h * (dxs_1d - dxs_try)
                zb_t = qz_t - zb_base_1d
                ok_t = np.cos(cs_t) > 0.20
                vc_t = np.where(
                    ok_t,
                    (zb_t - ua * np.sin(cs_t)) / np.maximum(0.20, np.cos(cs_t)),
                    999.0,
                )
                yat_t = y_loc_t + ua * np.cos(cs_t) - vc_t * np.sin(cs_t)
                vam_t = float(
                    np.min(
                        np.where(
                            ok_t & (yat_t >= 0.0) & (yat_t <= w_wheel2_mm) & (vc_t > 0.0),
                            vc_t,
                            999.0,
                        )
                    )
                )
                if vam_t < 900.0:
                    qz_t += (va - vam_t) * math.cos(ar)
                zb_chk = qz_t - zb_base_1d
                max_p = -999.0
                for sgn_a in (-1.0, 1.0):
                    ang_a = ar + sgn_a * adj_pitch_rad + k_h * (dxs_1d - dxs_try)
                    ya_a = y_loc_t - r_tool_mm * np.sin(ang_a)
                    za_a = r_tool_mm * np.cos(ang_a)
                    in_w_a = (ya_a >= 0.0) & (ya_a <= w_wheel2_mm) & (za_a > 0.0)
                    if np.any(in_w_a):
                        max_p = max(max_p, float(np.max(za_a[in_w_a] - zb_chk[in_w_a])))
                return y_loc_t, qz_t, max_p

            y_wp_loc, qz0, pen_adj = _eval_pose_and_adj_pen(raw_dxs)
            dxs_p = raw_dxs
            if pen_adj > -0.025:
                lo_s, hi_s = 0.0, 1.0
                for _ in range(8):
                    mid_s = 0.5 * (lo_s + hi_s)
                    y_m, qz_m, pen_m = _eval_pose_and_adj_pen(mid_s * raw_dxs)
                    if pen_m <= -0.025:
                        lo_s = mid_s
                        y_wp_loc, qz0, pen_adj, dxs_p = y_m, qz_m, pen_m, mid_s * raw_dxs
                    else:
                        hi_s = mid_s
                if pen_adj > -0.025:
                    y_wp_loc, qz0, _ = _eval_pose_and_adj_pen(lo_s * raw_dxs)
                    dxs_p = lo_s * raw_dxs

            cs = ar + k_h * (dxs - dxs_p)
            zb = qz0 - np.sqrt(np.maximum(0.0, r_wheel2_mm * r_wheel2_mm - dxs * dxs))
            ok_c = np.cos(cs) > 0.20
            vc = np.where(ok_c, (zb - us * np.sin(cs)) / np.maximum(0.20, np.cos(cs)), 999.0)
            yat = y_wp_loc + us * np.cos(cs) - vc * np.sin(cs)
            v_prof = np.min(
                np.where(ok_c & (yat >= 0.0) & (yat <= w_wheel2_mm) & (vc > 0.0), vc, 999.0),
                axis=0,
            )
            return (y_w0_mm + y_wp_loc, float(qz0), 90.0 + ac_deg, x_w0_mm + dxs_p), v_prof
        else:
            eff_max_dx = max_dxs_abs
        dxs_p = max(-eff_max_dx, min(eff_max_dx, raw_dxs))
        qz0 = zt + math.sqrt(max(1.0, r_wheel2_mm * r_wheel2_mm - dxs_p * dxs_p))
        if int(num_flutes) >= 6 and r_tool_mm <= 2.3:
            eff_sp_margin = -0.28 * w2_mm if _is_sec else -0.10 * w1_mm
        elif int(num_flutes) >= 6 and tight_small_4f:
            eff_sp_margin = -0.05 * w2_mm if _is_sec else -0.06 * w1_mm
        elif int(num_flutes) >= 6 and steep_large_56f:
            eff_sp_margin = 0.03
        else:
            eff_sp_margin = sp_margin
        y_wp_loc = (
            (w_wheel2_mm - eff_sp_margin - max(ya, yb))
            if use_spacer_edge
            else (y_contact_fb - yt)
        )

        cs0 = ar + k_h * (dxs[:, 0] - dxs_p)
        zb0 = qz0 - np.sqrt(np.maximum(0.0, r_wheel2_mm * r_wheel2_mm - dxs[:, 0] ** 2))
        ok0 = np.cos(cs0) > 0.20
        vc0 = np.where(ok0, (zb0 - ua * np.sin(cs0)) / np.maximum(0.20, np.cos(cs0)), 999.0)
        yat0 = y_wp_loc + ua * np.cos(cs0) - vc0 * np.sin(cs0)
        vam = float(
            np.min(np.where(ok0 & (yat0 >= 0.0) & (yat0 <= w_wheel2_mm) & (vc0 > 0.0), vc0, 999.0))
        )
        if vam < 900.0:
            qz0 += (va - vam) * math.cos(ar)

        cs = ar + k_h * (dxs - dxs_p)
        zb = qz0 - np.sqrt(np.maximum(0.0, r_wheel2_mm * r_wheel2_mm - dxs * dxs))
        ok_c = np.cos(cs) > 0.20
        vc = np.where(ok_c, (zb - us * np.sin(cs)) / np.maximum(0.20, np.cos(cs)), 999.0)
        yat = y_wp_loc + us * np.cos(cs) - vc * np.sin(cs)
        v_prof = np.min(
            np.where(ok_c & (yat >= 0.0) & (yat <= w_wheel2_mm) & (vc > 0.0), vc, 999.0),
            axis=0,
        )
        return (y_w0_mm + y_wp_loc, float(qz0), 90.0 + ac_deg, x_w0_mm + dxs_p), v_prof

    # Compensate discrete convex-hull stroke sagitta
    if int(num_flutes) == 2:
        eff_a1 = float(alpha1_deg) + (0.05 if r_tool_mm < 2.5 else 1.50)
        eff_a2 = float(alpha2_deg) + (0.05 if r_tool_mm < 2.5 else 2.60)
    elif int(num_flutes) == 3:
        eff_a1 = float(alpha1_deg) + 0.20
        eff_a2 = float(alpha2_deg) + 0.05
    elif int(num_flutes) >= 5:
        if r_tool_mm <= 2.3:
            eff_a1 = float(alpha1_deg) + (2.75 if int(num_flutes) >= 6 else 1.85)
            eff_a2 = float(alpha2_deg) + (1.45 if int(num_flutes) >= 6 else 0.85)
        elif r_tool_mm <= 3.6 and abs(k_h) > 0.22:
            eff_a1 = float(alpha1_deg) + (5.25 if int(num_flutes) >= 6 else 2.80)
            eff_a2 = float(alpha2_deg) + (6.35 if int(num_flutes) >= 6 else 4.65)
        elif int(num_flutes) >= 6 and 5.0 <= r_tool_mm < 7.5 and abs(beta_deg) >= 39.5:
            eff_a1 = float(alpha1_deg) + 4.45
            eff_a2 = float(alpha2_deg) + 5.95
        elif int(num_flutes) >= 6 and r_tool_mm >= 7.5 and (
            abs(beta_deg) >= 39.5
            or (r_tool_mm >= 8.0 and abs(beta_deg) >= 36.5)
            or (r_tool_mm >= 9.0 and abs(beta_deg) >= 30.0)
        ):
            eff_a1 = float(alpha1_deg) + max(
                0.55,
                2.85
                + 0.42 * max(0.0, 10.0 - r_tool_mm)
                - 0.32 * max(0.0, 42.0 - abs(beta_deg)),
            )
            eff_a2 = float(alpha2_deg) + (
                8.35 - 0.55 * max(0.0, 42.0 - abs(beta_deg))
                if r_tool_mm >= 9.0
                else (9.65 if abs(beta_deg) >= 39.5 else 8.35)
            )
        elif abs(beta_deg) >= 39.5:
            eff_a1 = float(alpha1_deg) + (0.75 if r_tool_mm >= 8.5 else 1.45)
            eff_a2 = float(alpha2_deg) + 3.25
        else:
            eff_a1 = float(alpha1_deg) + 0.25
            eff_a2 = float(alpha2_deg) + 0.45
    elif tight_small_4f:
        eff_a1 = float(alpha1_deg) + 1.55
        eff_a2 = float(alpha2_deg) + 0.45
    elif narrow_kink:
        eff_a1 = float(alpha1_deg) + 0.65
        eff_a2 = float(alpha2_deg) + 1.68
    elif float(alpha1_deg) >= 12.5:
        eff_a1 = float(alpha1_deg) + 0.25
        eff_a2 = float(alpha2_deg) + 1.45
    else:
        eff_a1 = float(alpha1_deg) + 0.25
        eff_a2 = float(alpha2_deg) + 0.45
    kink_relief = -0.006 if narrow_kink else 0.002
    t_prim = eff_a1
    t_sec = eff_a2
    u_a_sec = float(w1_mm)

    best_cost = float("inf")
    best_pair: Optional[
        Tuple[Tuple[float, float, float, float], Tuple[float, float, float, float]]
    ] = None

    for _ in range(12):
        v_kink_p = v0_mm - w1_mm * math.tan(math.radians(t_prim))
        p_sol, vp = _eval_single_pass(max(1.5, t_prim), 0.0, v0_mm, w1_mm, v_kink_p, False)
        v_kink_s = float(np.interp(u_a_sec, us[0], np.minimum(v_cyl, vp))) - kink_relief
        v_sec_end = v_kink_s - w2_mm * math.tan(math.radians(t_sec))
        s_sol, vs = _eval_single_pass(
            max(eff_a1 + 2.0, t_sec), u_a_sec, v_kink_s, u_a_sec + w2_mm, v_sec_end, True
        )

        v_env = np.minimum(v_cyl, np.minimum(vp, vs))
        chain = [(float(u_v), float(v_v)) for u_v, v_v in zip(us[0], v_env)]
        raw_facets = _extract_facets_from_upper_chain(
            chain, merge_angle_tol_deg=3.5, merge_dist_tol_mm=0.025
        )
        for rf in raw_facets:
            du_f = float(rf["p_end"][0]) - float(rf["p_start"][0])
            dv_f = float(rf["p_end"][1]) - float(rf["p_start"][1])
            if du_f > 1e-6:
                rf["angle_deg"] = round(math.degrees(math.atan2(-dv_f, du_f)), 4)

        for idx_m in (0, 1):
            for iter_m in range(2):
                if len(raw_facets) < idx_m + 2:
                    break
                wa_f = float(raw_facets[idx_m]["width_mm"])
                wb_f = float(raw_facets[idx_m + 1]["width_mm"])
                aa_f = float(raw_facets[idx_m]["angle_deg"])
                ab_f = float(raw_facets[idx_m + 1]["angle_deg"])
                pa_u, pa_v = float(raw_facets[idx_m]["p_start"][0]), float(raw_facets[idx_m]["p_start"][1])
                pm_u, pm_v = float(raw_facets[idx_m]["p_end"][0]), float(raw_facets[idx_m]["p_end"][1])
                pb_u, pb_v = float(raw_facets[idx_m + 1]["p_end"][0]), float(raw_facets[idx_m + 1]["p_end"][1])
                sp_u, sp_v = pb_u - pa_u, pb_v - pa_v
                sp_len = math.hypot(sp_u, sp_v)
                sag_j = abs((pm_u - pa_u) * sp_v - (pm_v - pa_v) * sp_u) / sp_len if sp_len > 1e-9 else 1.0
                if sp_u <= 1e-6:
                    break
                if idx_m == 0:
                    max_arc = max(
                        7.6,
                        min(
                            9.2,
                            5.4 + 3.0 * (wa_f + wb_f),
                            math.degrees(0.55 * (wa_f + wb_f) / max(2.5, r_tool_mm)) + 2.8,
                        ),
                    )
                    ok_m = (
                        aa_f >= 2.2
                        and ab_f >= 2.2
                        and wb_f <= min(0.88, 0.68 * wa_f + 0.24)
                        and (iter_m == 0 or min(wa_f, wb_f) <= 0.20)
                        and (wa_f + wb_f) >= min_land_req
                        and sp_u <= min(1.75, 0.44 * r_tool_mm)
                        and (ab_f - aa_f) <= max_arc
                        and (aa_f - ab_f) <= 4.5
                        and sag_j <= 0.035
                    )
                else:
                    max_sec_arc = math.degrees(0.55 * (wa_f + wb_f) / max(1.5, r_tool_mm)) + 3.2
                    is_small_4f = r_tool_mm <= 2.3 and int(num_flutes) >= 4
                    sec_wa_max = 0.34 if is_small_4f else 0.20
                    sec_tot_max = 0.62 if is_small_4f else 2.8
                    ok_m = (
                        iter_m == 0
                        and wa_f < sec_wa_max
                        and aa_f >= 4.5
                        and ab_f >= 4.5
                        and (wa_f + wb_f) <= sec_tot_max
                        and abs(ab_f - aa_f) <= max(5.2, max_sec_arc)
                        and sag_j <= 0.030
                    )
                if not ok_m:
                    break
                raw_facets = [
                    *raw_facets[:idx_m],
                    {
                        "kind": "primary" if idx_m == 0 else "secondary",
                        "angle_deg": round(math.degrees(math.atan2(-sp_v, sp_u)), 4),
                        "width_mm": round(sp_u, 5),
                        "p_start": raw_facets[idx_m]["p_start"],
                        "p_end": raw_facets[idx_m + 1]["p_end"],
                    },
                    *raw_facets[idx_m + 2 :],
                ]

        if len(raw_facets) >= 2:
            m_prim = float(raw_facets[0]["angle_deg"])
            m_land = float(raw_facets[0]["width_mm"])
            m_sec = float(raw_facets[1]["angle_deg"])
            cost = (
                ((m_prim - eff_a1) / 0.5) ** 2
                + ((m_sec - eff_a2) / 0.8) ** 2
                + ((m_land - w1_mm) / max(0.06, 0.10 * w1_mm)) ** 2
            )
            if cost < best_cost:
                best_cost = cost
                best_pair = (p_sol, s_sol)
            if cost < 0.005:
                break
            max_tp = float(alpha1_deg) + (
                0.75
                if int(num_flutes) == 2
                else (
                    (4.5 if r_tool_mm <= 2.3 else 6.8)
                    if tight_small_4f
                    else (
                        12.5
                        if (int(num_flutes) >= 5 and abs(beta_deg) >= 39.5)
                        else (
                            2.75 + 0.16 * max(0.0, abs(beta_deg) - 35.0)
                            if (int(num_flutes) >= 6 and r_tool_mm >= 9.0 and abs(beta_deg) >= 30.0)
                            else 4.5
                        )
                    )
                )
            )
            max_ts = float(alpha2_deg) + (
                6.6
                if int(num_flutes) == 2
                else (
                    (40.0 if r_tool_mm <= 2.3 else (8.2 if int(num_flutes) >= 6 else 7.2))
                    if (tight_small_4f and int(num_flutes) >= 5)
                    else 40.0
                )
            )
            t_prim = max(1.5, min(max_tp, t_prim + 0.70 * (eff_a1 - m_prim)))
            t_sec = max(eff_a1 + 2.0, min(max_ts, t_sec + 0.70 * (eff_a2 - m_sec)))
            u_a_sec = max(
                0.45 * w1_mm,
                min(1.35 * w1_mm, u_a_sec + 0.65 * (w1_mm - m_land)),
            )
        else:
            if best_pair is None:
                best_pair = (p_sol, s_sol)
            break

    assert best_pair is not None
    if int(num_flutes) >= 6 and r_tool_mm >= 2.6 and (
        r_tool_mm <= 4.5
        or abs(beta_deg) >= 39.5
        or (r_tool_mm >= 8.0 and abs(beta_deg) >= 36.5)
        or (r_tool_mm >= 9.0 and abs(beta_deg) >= 30.0)
    ):
        p_ac_adj = (best_pair[0][2] - 90.0) + (
            2.35
            if r_tool_mm <= 4.5
            else max(0.35, 0.85 - 0.06 * max(0.0, 42.0 - abs(beta_deg)))
        )
        s_ac_adj = best_pair[1][2] - 90.0
        vk_p_adj = v0_mm - w1_mm * math.tan(math.radians(p_ac_adj))
        p_adj, vp_adj = _eval_single_pass(p_ac_adj, 0.0, v0_mm, w1_mm, vk_p_adj, False)
        u_anch = w1_mm if r_tool_mm <= 4.5 else u_a_sec
        vk_s_adj = float(np.interp(u_anch, us[0], np.minimum(v_cyl, vp_adj))) - kink_relief
        vs_end_adj = vk_s_adj - w2_mm * math.tan(math.radians(s_ac_adj))
        s_adj, vs_adj = _eval_single_pass(s_ac_adj, u_anch, vk_s_adj, u_anch + w2_mm, vs_end_adj, True)
        apex_sec_floor = (
            float(vp_adj[0]) + 0.015
            if (r_tool_mm >= 9.0 and abs(beta_deg) < 39.5)
            else float(vp_adj[0]) - 0.010
        )
        if r_tool_mm >= 5.0 and float(vs_adj[0]) < apex_sec_floor:
            dqz_guard = (apex_sec_floor - float(vs_adj[0])) * math.cos(
                math.radians(s_ac_adj)
            )
            s_adj = (s_adj[0], s_adj[1] + dqz_guard, s_adj[2], s_adj[3])
        best_pair = (p_adj, s_adj)
    (yp, qzp, cbp, x0p), (ys, qzs, cbs, x0s) = best_pair
    return (
        (yp, qzp + dz_chord_comp_mm, cbp, x0p),
        (ys, qzs + dz_chord_comp_mm, cbs, x0s),
    )


def _compute_wheel1_spacer_clearance_mm(
    *,
    eff_manifest: MachineManifest,
    y_w0_mm: float,
    z_w0_mm: float,
    z_wp_center_mm: float,
    y_wp_world_mm: float,
    q_z_od_mm: float,
    r_tool_mm: float,
) -> float:
    """Compute exact 3D minimum clearance (`mm`) between tool cylinder and outer `+Y` Wheel #1 across spacer."""
    gw = eff_manifest.get_link("grinding_wheel")
    pts = list(getattr(gw.geometry, "profile_rz", []))
    if len(pts) < 8:
        return 0.0
    # Indices 5..7 define outer Wheel #1 profile beyond the spacer (`z_local >= w2 + spacer`)
    min_clr = float("inf")
    z_wc = z_w0_mm + q_z_od_mm
    for seg_i in (5, 6, 7):
        if seg_i + 1 >= len(pts):
            break
        r_a, y_a = float(pts[seg_i][0]), y_w0_mm + float(pts[seg_i][1])
        r_b, y_b = float(pts[seg_i + 1][0]), y_w0_mm + float(pts[seg_i + 1][1])
        for frac in np.linspace(0.0, 1.0, 25):
            r_s = r_a + float(frac) * (r_b - r_a)
            y_s = y_a + float(frac) * (y_b - y_a)
            dy = abs(y_s - y_wp_world_mm)
            dz = max(0.0, (z_wc - r_s) - z_wp_center_mm)
            clr = math.hypot(dy, dz) - r_tool_mm
            if clr < min_clr:
                min_clr = clr
    return round(float(min_clr if math.isfinite(min_clr) else 0.0), 6)


def synthesize_mr_ae20_dualwheel_cam(
    manifest: MachineManifest,
    tool_recipe: GrinderToolRecipe,
    *,
    params: Optional[MrAe20DualWheelCamParams] = None,
    mounting: Optional[MrAe20MountingUncertainty] = None,
    targets: Optional[CertificationTargets] = None,
    machine_dir: Optional[Union[str, Path]] = None,
    program_name: Optional[str] = None,
    max_steps_per_block: int = 4,
    output_dir: Optional[Union[str, Path]] = None,
    workpiece_solid: Optional[LinkSolid] = None,
) -> MrAe20DualWheelSynthesisResult:
    """Synthesize & certify single-setup `Probe (X0+C0) -> Gash -> Secondary -> Primary` CAM on `MR-AE20`."""
    if manifest.machine_category != "grinder" or "B" in manifest.axis_mapping:
        raise ValueError(
            f"Machine '{manifest.machine_id}' must be a 4-axis XY+C/Z grinder (no B axis)"
        )
    sensor_inputs = {s.plc_input for s in manifest.virtual_sensors}
    if not {"IN20", "IN21"}.issubset(sensor_inputs):
        raise ValueError(
            f"Machine '{manifest.machine_id}' must provide 2-station sensors (IN20 + IN21)"
        )

    cfg = params if params is not None else MrAe20DualWheelCamParams()
    mnt = mounting if mounting is not None else MrAe20MountingUncertainty()
    base_dir = (
        Path(machine_dir)
        if machine_dir is not None
        else (Path(__file__).resolve().parents[4] / "machines" / manifest.machine_id)
    )
    resolved_prog_name = (
        (program_name or "").strip()
        or f"m16_{manifest.machine_id}_{tool_recipe.recipe_id}.nc"
    )

    do_endface = cfg.cycle_mode in ("endface_only", "complete_single_setup_regrind")
    do_helical_od = cfg.cycle_mode in ("helical_od_only", "complete_single_setup_regrind")
    do_chamfer = bool(cfg.include_corner_chamfer) and do_endface

    # Determine safe setup clamping stickout when peripheral helical OD is active
    eff_recipe = tool_recipe
    if do_helical_od and workpiece_solid is None:
        r_eff2_est = (
            0.5
            * (
                float(cfg.dressing_calibration.wheel2_nominal_diameter_mm)
                - 2.0 * float(cfg.dressing_calibration.wheel2_radial_dress_mm)
            )
            if cfg.dressing_calibration is not None
            else max(28.0, 0.5 * float(cfg.wheel2_nominal_diameter_mm) - float(cfg.wheel2_wear_mm))
        )
        r_t_est = 0.5 * float(tool_recipe.effective_diameter_mm)
        beta_est = float(tool_recipe.helix_angle_deg)
        dx_s_pos_est = 0.0
        if beta_est < 0.0:
            m_sl_est = math.sin(math.radians(24.0)) * abs(math.tan(math.radians(beta_est)))
            dx_s_pos_est = r_eff2_est * m_sl_est / math.sqrt(1.0 + m_sl_est * m_sl_est)
        qz_est = r_t_est + r_eff2_est
        dz_col_est = max(0.0, qz_est - 25.0)
        z_col_safe = (
            math.sqrt(max(16.0, (r_eff2_est + 4.5) ** 2 - dz_col_est**2))
            + dx_s_pos_est
            + 3.5
        )
        hel_span_req = min(max(9.5, 0.65 * float(tool_recipe.flute_length_mm)), 14.0)
        min_safe_stickout = math.ceil(z_col_safe + hel_span_req)
        if float(tool_recipe.effective_stickout_mm) < min_safe_stickout:
            eff_recipe = tool_recipe.model_copy(
                update={
                    "stickout_mm": float(min_safe_stickout),
                    "overall_length_mm": max(
                        float(tool_recipe.overall_length_mm), float(min_safe_stickout) + 18.0
                    ),
                }
            )

    # 1. Apply independent dual-wheel wear / dressing calibration & setter offsets
    cal_res: Optional[DualWheelCalibrationResult] = None
    if cfg.dressing_calibration is not None:
        cal_res = calibrate_dualwheel_pack(
            apply_setter_offset_to_manifest(manifest, cfg.setter_offset_xyz_mm),
            cfg.dressing_calibration,
            tool_recipe=eff_recipe,
            check_helical_od_envelope=do_helical_od,
            machine_dir=base_dir,
        )
        eff_manifest = cal_res.effective_manifest
        r_eff1 = cal_res.wheel1_effective_radius_mm
        r_eff2 = cal_res.wheel2_effective_radius_mm
        cfg = cfg.model_copy(
            update={
                "wheel1_nominal_diameter_mm": cfg.dressing_calibration.wheel1_nominal_diameter_mm,
                "wheel2_nominal_diameter_mm": cfg.dressing_calibration.wheel2_nominal_diameter_mm,
                "wheel1_wear_mm": cfg.dressing_calibration.wheel1_radial_dress_mm,
                "wheel2_wear_mm": cfg.dressing_calibration.wheel2_radial_dress_mm,
                "wheel2_width_mm": cfg.dressing_calibration.wheel2_width_mm,
                "wheel1_bevel_angle_deg": cfg.dressing_calibration.wheel1_bevel_angle_deg,
                "spacer_width_mm": cfg.dressing_calibration.spacer_width_mm,
            }
        )
    else:
        eff_manifest, r_eff1, r_eff2 = apply_dualwheel_wear_and_setter_to_manifest(manifest, cfg)

    solids: Dict[str, LinkSolid] = {
        lk.id: get_cached_link_solid(lk, base_dir=base_dir) for lk in eff_manifest.links
    }
    solver = KinematicTreeSolver(eff_manifest)
    bounds_map = _bounded_limits_map(eff_manifest)
    axis_limits = default_axis_limits_for_manifest(eff_manifest)
    home = home_axes_for_manifest(eff_manifest)

    # 2. Construct physical pre-fluted helical workpiece with unknown mounting error & run blind probing
    actual_stickout = float(eff_recipe.effective_stickout_mm) + float(mnt.stickout_offset_mm)
    initial_wp_solid = (
        workpiece_solid
        if workpiece_solid is not None
        else build_prefluted_endmill_solid(
            eff_recipe,
            actual_stickout_mm=actual_stickout,
            actual_c0_deg=float(mnt.actual_c0_deg),
        )
    )
    is_unequal = eff_recipe.pitch_mode == "unequal"

    # Reference world poses at q_zero
    q_zero = {ax: 0.0 for ax in eff_manifest.axis_mapping}
    st_zero = solver.solve(q_zero, enforce_limits=False)
    wp_zero_pos = st_zero.mount_poses["workpiece"][:3, 3]
    x_collet_0 = float(wp_zero_pos[0])
    y_wp_0 = float(wp_zero_pos[1])
    z_wp_center = float(wp_zero_pos[2])

    wheel_zero_pos = st_zero.link_poses["grinding_wheel"][:3, 3]
    x_w0 = float(wheel_zero_pos[0])
    y_w0 = float(wheel_zero_pos[1])
    z_w0 = float(wheel_zero_pos[2])

    s1_spec = next(s for s in eff_manifest.virtual_sensors if s.plc_input == "IN20")
    s2_spec = next(s for s in eff_manifest.virtual_sensors if s.plc_input == "IN21")
    s1_pose_0 = st_zero.link_poses[s1_spec.sensor_link]
    s1_solid = solids[s1_spec.sensor_link]
    s1_c = (s1_pose_0[:3, :3] @ s1_solid.local_center) + s1_pose_0[:3, 3]
    y_s1_axis = float(s1_c[1] - y_wp_0)
    z_s1_axis = float(z_wp_center - s1_c[2])

    s2_pose_0 = st_zero.link_poses[s2_spec.sensor_link]
    s2_solid = solids[s2_spec.sensor_link]
    s2_c = (s2_pose_0[:3, :3] @ s2_solid.local_center) + s2_pose_0[:3, 3]
    s2_he = np.abs(s2_pose_0[:3, :3]) @ s2_solid.local_half_extents
    x_s2_center = float(s2_c[0])
    y_s2_left = float(s2_c[1] - s2_he[1])
    z_s2_bot_0 = float(s2_c[2] - s2_he[2])

    d_eff = float(eff_recipe.effective_diameter_mm)
    r_tool = 0.5 * d_eff
    n_sec_wheel = 256
    r_ap1 = r_eff1 * math.cos(math.pi / float(n_sec_wheel))
    r_ap2 = r_eff2 * math.cos(math.pi / float(n_sec_wheel))
    w_w2 = float(cfg.wheel2_width_mm)

    use_six_step_faceoff = bool(do_endface and float(cfg.faceoff_stock_mm) > 1e-6)
    fo_stock_mm = float(cfg.faceoff_stock_mm) if use_six_step_faceoff else 0.0
    q_z_faceoff = _clamp_ax("Z", z_wp_center - z_w0, bounds_map)
    y_fo_list: List[float] = []
    fo_x_targets: List[float] = []

    if use_six_step_faceoff:
        # Step 1 (Probe 1 - Pass 1): Latch raw un-faced tip X0_raw on LTC0 (IN20)
        probe_cfg_s1 = MrAe20ProbingConfig(
            probe_all_flutes=False,
            verify_all_flutes_integrity=False,
            pocket_x_approach_clearance_mm=float(cfg.pocket_x_approach_clearance_mm),
            max_search_distance_mm=float(cfg.max_search_distance_mm),
            probe_fast_feed_mm_min=float(cfg.probe_fast_feed_mm_min),
            probe_latch_feed_mm_min=float(cfg.probe_feed_mm_min),
            setter_offset_xyz_mm=cfg.setter_offset_xyz_mm,
            initial_c_deg=0.0,
            run_station2=False,
        )
        probe_s1_raw = run_mr_ae20_two_station_probing(
            manifest,
            eff_recipe,
            mounting=mnt,
            config=probe_cfg_s1,
            machine_dir=base_dir,
            workpiece_solid=initial_wp_solid,
        )
        raw_measured_stickout = float(probe_s1_raw.measured_stickout_mm)
        raw_lat_x0 = float(probe_s1_raw.latched_x0_axis_mm)

        # Step 2 (Op 1 - Flat End-Face Squaring on Wheel #2 at q_Z == 0.0 mm):
        # Automatically add a 2nd Y step when R_tool + 0.5 > W_wheel2 (e.g. Ø16-20 mm with W2=7.5-8.0 mm)
        if r_tool + 0.5 <= w_w2:
            y_fo_list = [
                _clamp_ax(
                    "Y",
                    (y_w0 + min(1.0, max(0.35, 0.5 * (w_w2 - r_tool)))) - y_wp_0,
                    bounds_map,
                )
            ]
        else:
            y_fo_list = [
                _clamp_ax("Y", (y_w0 + 0.5) - y_wp_0, bounds_map),
                _clamp_ax("Y", (y_w0 + w_w2 - (r_tool + 0.45)) - y_wp_0, bounds_map),
            ]

        x_raw_touch_w2 = (x_w0 - r_eff2) - x_collet_0 - raw_measured_stickout
        fo_step_cap_mm = max(0.15, 0.42 * fo_stock_mm)
        n_fo_steps = max(1, int(math.ceil(fo_stock_mm / fo_step_cap_mm)))
        fo_x_targets = [
            _clamp_ax("X", x_raw_touch_w2 + fo_stock_mm * (float(k_fo) / float(n_fo_steps)), bounds_map)
            for k_fo in range(1, n_fo_steps + 1)
        ]

        # Exact analytical 360-deg q_Z == 0.0 end-face plane trim (`< 2 ms`) so Step 3 & Step 4
        # blind-probe the exact squared solid (`HeadlessBatchRunner` still runs full 3D sweeps on all frames!)
        z_sq_tip = max(2.0, (x_w0 - r_eff2) - x_collet_0 - float(fo_x_targets[-1]))
        c_sim = 360.0 * float(len(fo_x_targets) * len(y_fo_list))
        trimmed_sq_mf = initial_wp_solid.manifold.trim_by_plane([0.0, 0.0, -1.0], -z_sq_tip)
        squared_wp_solid = (
            _make_link_solid(trimmed_sq_mf, color_hex="#b4c0d0")
            if not trimmed_sq_mf.is_empty()
            else initial_wp_solid
        )

        # Step 3 (Re-Probe 1 on cut stock -> X0_squared) + Step 4 (Probe 2 continuous unwrapped C)
        reprobe_app_mm = min(2.0, max(1.5, 0.55 * float(cfg.pocket_x_approach_clearance_mm)))
        eff_recipe_sq = eff_recipe.model_copy(
            update={
                "stickout_mm": max(2.0, round(raw_measured_stickout - fo_stock_mm, 6)),
                "measured_stickout_mm": None,
            }
        )
        probe_cfg = MrAe20ProbingConfig(
            probe_all_flutes=(is_unequal or bool(cfg.verify_all_flutes_integrity)),
            verify_all_flutes_integrity=bool(cfg.verify_all_flutes_integrity),
            max_radial_runout_mm=float(cfg.max_radial_runout_mm),
            max_radial_chip_mm=float(cfg.max_radial_chip_mm),
            pocket_x_approach_clearance_mm=reprobe_app_mm,
            max_search_distance_mm=max(reprobe_app_mm + 2.0, float(cfg.max_search_distance_mm)),
            probe_fast_feed_mm_min=float(cfg.probe_fast_feed_mm_min),
            probe_latch_feed_mm_min=float(cfg.probe_feed_mm_min),
            setter_offset_xyz_mm=cfg.setter_offset_xyz_mm,
            initial_c_deg=c_sim,
            run_station2=True,
        )
        probe_sq = run_mr_ae20_two_station_probing(
            manifest,
            eff_recipe_sq,
            mounting=mnt,
            config=probe_cfg,
            machine_dir=base_dir,
            workpiece_solid=squared_wp_solid,
        )
        probe_res = probe_sq.model_copy(
            update={
                "nominal_stickout_mm": round(float(eff_recipe.effective_stickout_mm), 6),
                "stickout_offset_measured_mm": round(
                    float(probe_sq.measured_stickout_mm) - float(eff_recipe.effective_stickout_mm), 6
                ),
                "raw_measured_stickout_mm": round(raw_measured_stickout, 6),
                "raw_latched_x0_axis_mm": round(raw_lat_x0, 6),
                "latched_x0_squared_axis_mm": round(float(probe_sq.latched_x0_axis_mm), 6),
                "faceoff_stock_removed_mm": round(
                    raw_measured_stickout - float(probe_sq.measured_stickout_mm), 6
                ),
            }
        )
    else:
        probe_cfg = MrAe20ProbingConfig(
            probe_all_flutes=(is_unequal or bool(cfg.verify_all_flutes_integrity)),
            verify_all_flutes_integrity=bool(cfg.verify_all_flutes_integrity),
            max_radial_runout_mm=float(cfg.max_radial_runout_mm),
            max_radial_chip_mm=float(cfg.max_radial_chip_mm),
            pocket_x_approach_clearance_mm=float(cfg.pocket_x_approach_clearance_mm),
            max_search_distance_mm=float(cfg.max_search_distance_mm),
            probe_fast_feed_mm_min=float(cfg.probe_fast_feed_mm_min),
            probe_latch_feed_mm_min=float(cfg.probe_feed_mm_min),
            setter_offset_xyz_mm=cfg.setter_offset_xyz_mm,
        )
        probe_res = run_mr_ae20_two_station_probing(
            manifest,
            eff_recipe,
            mounting=mnt,
            config=probe_cfg,
            machine_dir=base_dir,
            workpiece_solid=initial_wp_solid,
        )

    measured_stickout = float(probe_res.measured_stickout_mm)
    rec_c_cmds_mod = [float(v) % 360.0 for v in probe_res.recovered_commanded_c_deg]
    max_tip_stickout_mm = max(
        measured_stickout,
        float(probe_res.raw_measured_stickout_mm or measured_stickout),
    )
    x_wheel_front_tip_touch = (x_w0 - max(r_eff1, r_eff2)) - x_collet_0 - max_tip_stickout_mm

    def _safe_x_park(raw_x_val: float) -> float:
        x_lim = bounds_map.get("X")
        if x_lim is not None:
            aircut_x_floor = float(x_lim[0]) + 55.5
            if aircut_x_floor <= x_wheel_front_tip_touch - 3.2:
                raw_x_val = max(float(raw_x_val), aircut_x_floor)
        return _clamp_ax("X", raw_x_val, bounds_map)

    # 3. Secant Midpoint Compensation for End-Face Relief & Chamfer-Aware Slice Radius
    alpha1 = float(
        targets.target_primary_clearance_deg
        if targets is not None
        else eff_recipe.primary_clearance_deg
    )
    alpha2 = float(
        (
            targets.target_secondary_clearance_deg
            if targets is not None
            else eff_recipe.secondary_clearance_deg
        )
        or 20.0
    )
    w1_recipe = float(
        targets.target_land_width_mm
        if targets is not None
        else eff_recipe.primary_land_width_mm
    )
    if do_chamfer:
        w_ch_cap = (
            min(0.36 * r_tool, 0.34 * w1_recipe, 0.088 * r_tool)
            if int(eff_recipe.num_flutes) >= 5
            else (0.36 * r_tool)
        )
        w_ch = min(float(cfg.chamfer_width_mm), max(0.08, w_ch_cap))
    else:
        w_ch = 0.0
    ch_deg = float(cfg.chamfer_angle_deg)
    h_ch = w_ch * math.tan(math.radians(ch_deg)) if do_chamfer else 0.0

    # Available solid tooth land chord at r_slice before back gullet wall
    if targets is not None and targets.slice_radius_mm is not None:
        r_slice = float(targets.slice_radius_mm)
    elif do_chamfer:
        r_flat_inner = max(0.35, r_tool - w_ch - 0.06)
        r_slice = round(min(0.375 * d_eff, max(0.62 * r_tool, r_flat_inner - 0.08)), 5)
    else:
        r_slice = 0.375 * d_eff

    sorted_rel = sorted(float(a) % 360.0 for a in eff_recipe.flute_c_angles_deg)
    min_pitch = (
        min(
            (sorted_rel[(i + 1) % len(sorted_rel)] - sorted_rel[i]) % 360.0
            for i in range(len(sorted_rel))
        )
        if len(sorted_rel) > 1
        else 360.0
    )
    gullet_span_deg = _effective_gullet_span_deg(min_pitch)
    tooth_land_deg = max(22.0, min_pitch - gullet_span_deg)
    u_cyl_max = math.sqrt(max(0.2, r_tool * r_tool - r_slice * r_slice))
    u_tooth_avail = min(u_cyl_max, r_slice * math.sin(math.radians(min(82.0, tooth_land_deg - 4.0))))
    explicit_land_target = (
        targets is not None
        and "target_land_width_mm" in targets.model_fields_set
        and targets.target_land_width_mm is not None
        and abs(float(targets.target_land_width_mm) - float(eff_recipe.primary_land_width_mm)) > 1e-4
        and float(targets.target_land_width_mm) <= 0.62 * u_tooth_avail
    )
    w1 = (
        min(
            w1_recipe,
            round(max(0.32, 0.54 * u_tooth_avail), 4),
            round(max(0.42, min(0.98, 0.082 * d_eff)), 4),
        )
        if (min_pitch < 75.0 and not explicit_land_target)
        else w1_recipe
    )
    min_w2 = 0.24 if min_pitch < 75.0 else 0.35
    w2 = max(min_w2, min(1.25, 1.15 * w1, max(min_w2 + 0.03, u_tooth_avail - w1 - 0.07)))

    z_edge = z_wp_center
    z_wheel_1, z_wheel_2 = compute_secant_midpoint_wheel_z_mm(
        z_edge_mm=z_edge,
        w1_mm=w1,
        w2_mm=w2,
        alpha1_deg=alpha1,
        alpha2_deg=alpha2,
        r_eff2_mm=r_eff2,
    )
    if w1 < 0.65:
        # Compensate 256-gon wheel facet quantization on narrow 5-6 flute lands so secant slope == tan(alpha1)
        target_tan_a1 = math.tan(math.radians(alpha1))
        lo_zw = z_wheel_1 - 0.90
        hi_zw = z_wheel_1 + 0.90
        for _ in range(28):
            mid_zw = 0.5 * (lo_zw + hi_zw)
            dx_u0_m = _wheel_ngon_front_dx_mm(r_eff2, z_edge - mid_zw, n_sec_wheel)
            dx_k_m = _wheel_ngon_front_dx_mm(r_eff2, (z_edge - w1) - mid_zw, n_sec_wheel)
            slope_m = (dx_u0_m - dx_k_m) / max(1e-6, w1)
            if slope_m > target_tan_a1:
                lo_zw = mid_zw
            else:
                hi_zw = mid_zw
        z_wheel_1 = 0.5 * (lo_zw + hi_zw)

    z_axis_prim = _clamp_ax("Z", z_wheel_1 - z_w0, bounds_map)
    z_axis_sec = _clamp_ax("Z", z_wheel_2 - z_w0, bounds_map)

    apex_skim_mm = 0.004
    dz0_prim = z_edge - (z_w0 + z_axis_prim)
    dz_kink_prim = (z_edge - w1) - (z_w0 + z_axis_prim)
    if w1 < 0.65:
        x_wheel_prim_u0 = x_w0 + _wheel_ngon_front_dx_mm(r_eff2, dz0_prim, n_sec_wheel)
        x_wheel_prim_kink = x_w0 + _wheel_ngon_front_dx_mm(r_eff2, dz_kink_prim, n_sec_wheel)
    else:
        x_wheel_prim_u0 = x_w0 - math.sqrt(max(1.0, r_ap2 * r_ap2 - dz0_prim * dz0_prim))
        x_wheel_prim_kink = x_w0 - math.sqrt(max(1.0, r_ap2 * r_ap2 - dz_kink_prim * dz_kink_prim))
    x_tip_world_prim = x_wheel_prim_u0 + apex_skim_mm
    d_kink_axial = x_tip_world_prim - x_wheel_prim_kink

    dz_kink_sec = (z_edge - w1) - (z_w0 + z_axis_sec)
    x_wheel_sec_kink = x_w0 - math.sqrt(max(1.0, r_ap2 * r_ap2 - dz_kink_sec * dz_kink_sec))
    x_tip_world_sec = x_wheel_sec_kink + d_kink_axial

    x_axis_prim_fin = _clamp_ax("X", x_tip_world_prim - x_collet_0 - measured_stickout, bounds_map)
    x_axis_sec_fin = _clamp_ax("X", x_tip_world_sec - x_collet_0 - measured_stickout, bounds_map)

    # Boundary condition y_inner_edge >= 0 on Wheel #2 (`Y_world in [y_w0, y_w0 + w_w2]`):
    # For acute unequal flute pitch `min_pitch < 90 deg` (e.g. [0, 85, 180, 265]), the adjacent
    # flute near 6 o'clock protrudes into +Y by `R_tool * sin(90 - min_pitch)`! Enforcing
    # `y_inner_edge >= R_tool * sin(90 - min_pitch) + 0.22 >= 0` guarantees zero neighbor nicking!
    outer_cover_margin = min(0.25, 0.04 * r_tool)
    acute_protrusion_mm = (
        r_tool * math.sin(math.radians(90.0 - min_pitch))
        if min_pitch < 90.0 - 1e-4
        else 0.0
    )
    acute_buf = min(0.22, 0.055 * r_tool + 0.04) if min_pitch < 75.0 else 0.22
    min_safe_y_inner = max(
        0.15, acute_protrusion_mm + (acute_buf if acute_protrusion_mm > 0.0 else 0.0)
    )
    if (r_tool <= w_w2) and (min_safe_y_inner + w_w2 >= r_tool + outer_cover_margin):
        used_y_step = False
        y_inner_0 = min_safe_y_inner
        y_inner_end = y_inner_0
    else:
        used_y_step = True
        y_inner_0 = min_safe_y_inner
        y_inner_end = max(min_safe_y_inner, (r_tool + outer_cover_margin) - w_w2)

    min_y_inner_edge = min(y_inner_0, y_inner_end)
    y_axis_w2_start = _clamp_ax("Y", (y_w0 - y_inner_0) - y_wp_0, bounds_map)
    y_axis_w2_end = _clamp_ax("Y", (y_w0 - y_inner_end) - y_wp_0, bounds_map)

    # 4. Phase 2A End-Face Center Gash Geometry on Wheel #1 Outer (+Y, Lower Quadrant ~4:30)
    # At C_gash = c_cmd + 68 deg:
    # - Active flute k's gullet [158 deg, 197 deg] sits dead-center at 12:00 o'clock (+Z),
    # - Active cutting edge (158 deg) & next flute (+85 deg -> 73 deg) sit in +Y open air > z_w1_outer,
    # - Previous/opposite flutes (243..253 deg, -22 deg) sit below Z_center (Z_rel < 0),
    # - Y_min_tool = z_w1_outer - 1.12*r_tool >= w_w2 + 0.6 mm (100% clear of Wheel #2!).
    z_sp_end = w_w2 + float(cfg.spacer_width_mm)
    gw_pts_cur = list(getattr(eff_manifest.get_link("grinding_wheel").geometry, "profile_rz", []))
    z_w1_outer = (
        float(gw_pts_cur[-1][1])
        if len(gw_pts_cur) >= 8
        else (z_sp_end + float(cfg.wheel1_width_mm))
    )
    theta_gash = float(cfg.gash_quadrant_angle_deg)
    dense_flute_gash = min_pitch < 80.0
    very_dense_6f_gash = min_pitch < 65.0
    small_acute_gash = (r_tool < 3.2) and (min_pitch < 88.0)
    c_gash_offset_deg = (
        96.0 if very_dense_6f_gash else (88.0 if dense_flute_gash else 68.0)
    )
    z_gash_contact_world = z_wp_center + (
        0.72 * r_tool
        if very_dense_6f_gash
        else (0.65 * r_tool if dense_flute_gash else 0.42 * r_tool)
    )
    z_wheel_gash = z_gash_contact_world + r_ap1 * math.sin(math.radians(theta_gash))
    z_axis_gash = _clamp_ax("Z", z_wheel_gash - z_w0, bounds_map)

    if very_dense_6f_gash:
        y_tool_gash_world = y_w0 + z_w1_outer + max(0.34, 0.19 * r_tool)
    elif dense_flute_gash:
        y_tool_gash_world = y_w0 + z_w1_outer + max(0.35, 0.15 * r_tool)
    elif small_acute_gash:
        y_tool_gash_world = y_w0 + z_w1_outer + 0.35
    else:
        y_tool_gash_world = y_w0 + z_w1_outer - 0.12 * r_tool
    y_axis_gash = _clamp_ax("Y", y_tool_gash_world - y_wp_0, bounds_map)
    x_rim1_gash = x_w0 - r_ap1 * math.cos(math.radians(theta_gash))
    gash_depth = (
        float(cfg.gash_axial_depth_mm)
        if cfg.gash_axial_depth_mm is not None
        else (
            max(0.22, min(0.65, 0.088 * r_tool))
            if very_dense_6f_gash
            else (
                max(0.26, min(0.72, 0.11 * r_tool))
                if dense_flute_gash
                else (
                    max(0.32, min(1.05, 0.18 * r_tool))
                    if small_acute_gash
                    else max(0.45, min(1.05, 0.16 * r_tool))
                )
            )
        )
    )
    x_tip_world_gash = x_rim1_gash + gash_depth
    x_axis_gash_fin = _clamp_ax("X", x_tip_world_gash - x_collet_0 - measured_stickout, bounds_map)

    # Multipass schedule for Secondary & Primary
    mp_helper = EndfaceCamParams(
        rough_stock_mm=cfg.rough_stock_mm,
        rough_passes=cfg.rough_passes,
        finish_passes=cfg.finish_passes,
        spark_out_passes=cfg.spark_out_passes,
    )
    pass_schedule = _build_multipass_schedule(mp_helper)

    # 5. Emit unified G-code & Smc606MotionPlan segments
    segments: List[Smc606MotionSegment] = []
    hdr_tag = "M16" if cfg.cycle_mode == "endface_only" else "M17"
    nc_lines: List[str] = [
        f"({hdr_tag} REAL MR-AE20 DUAL-WHEEL CAM [{cfg.cycle_mode}] - {eff_manifest.machine_id})",
        f"(RECIPE={eff_recipe.recipe_id} D={d_eff:.3f}MM FLUTES={eff_recipe.num_flutes} PITCH={eff_recipe.pitch_mode})",
        f"(WHEEL1_WEAR={cfg.wheel1_wear_mm:.3f}MM WHEEL2_WEAR={cfg.wheel2_wear_mm:.3f}MM W2={w_w2:.2f}MM)",
        "G90 G21 G94 G54",
    ]

    curr_q = {ax: round(float(home.get(ax, 0.0)), 6) for ax in eff_manifest.axis_mapping}
    curr_q["C"] = 0.0
    nc_lines.append(
        f"G0 X{curr_q['X']:.4f} Y{curr_q['Y']:.4f} Z{curr_q['Z']:.4f} C{curr_q['C']:.4f}"
    )
    spindle_state = False

    v_rapid_s = float(cfg.rapid_linear_mm_min) / 60.0
    v_cut_s = float(cfg.cut_feed_mm_min) / 60.0
    v_plunge_s = float(cfg.plunge_feed_mm_min) / 60.0
    v_probe_s = float(cfg.probe_feed_mm_min) / 60.0
    w_index_s = float(cfg.rotary_index_deg_s)
    w_probe_s = float(cfg.rotary_probe_deg_min) / 60.0

    def _emit_seg(
        phase: SegmentPhase,
        target_q: Mapping[str, float],
        *,
        is_rapid: bool,
        arm_probe: bool = False,
        spindle_on: bool = False,
        lin_speed_s: float = v_cut_s,
        rot_speed_s: float = w_index_s,
        flute_index: Optional[int] = None,
        facet_kind: Optional[
            Literal["primary", "secondary", "gullet", "gash", "faceoff", "rake_flute", "corner_chamfer"]
        ] = None,
        pass_index: Optional[int] = None,
        active_wheel_id: Optional[str] = None,
        nc_override_target: Optional[Mapping[str, float]] = None,
        nc_feed_val: Optional[float] = None,
        seg_latch_mode: Optional[
            Literal["single_shot_in20", "single_shot_in21"]
        ] = None,
        helical_coupled: bool = False,
    ) -> None:
        nonlocal curr_q, spindle_state
        nxt_q = {ax: round(float(target_q.get(ax, curr_q[ax])), 6) for ax in eff_manifest.axis_mapping}
        deltas = {ax: round(nxt_q[ax] - curr_q[ax], 6) for ax in eff_manifest.axis_mapping}
        if all(abs(v) <= 1e-8 for v in deltas.values()) and not arm_probe:
            return

        if spindle_on and not spindle_state:
            nc_lines.append("M3 S3600")
            spindle_state = True
        elif (not spindle_on) and spindle_state:
            nc_lines.append("M5")
            spindle_state = False

        nc_t = {
            ax: round(float((nc_override_target or nxt_q).get(ax, nxt_q[ax])), 6)
            for ax in eff_manifest.axis_mapping
        }
        if helical_coupled:
            coord_str = f"X{nc_t['X']:.6f} Y{nc_t['Y']:.6f} Z{nc_t['Z']:.6f} C{nc_t['C']:.6f}"
        else:
            coord_str = f"X{nc_t['X']:.4f} Y{nc_t['Y']:.4f} Z{nc_t['Z']:.4f} C{nc_t['C']:.4f}"
        if arm_probe:
            f_cmd = nc_feed_val if nc_feed_val is not None else float(cfg.probe_feed_mm_min)
            nc_lines.append(f"G38.2 {coord_str} F{f_cmd:.1f}")
        elif is_rapid:
            nc_lines.append(f"G0 {coord_str}")
        else:
            f_cmd = nc_feed_val if nc_feed_val is not None else float(lin_speed_s * 60.0)
            nc_lines.append(f"G1 {coord_str} F{f_cmd:.1f}")

        seg_deltas_for_plan = {
            ax: round(nc_t[ax] - curr_q[ax], 6) for ax in eff_manifest.axis_mapping
        }
        if helical_coupled and (not is_rapid) and (not arm_probe):
            timing = compute_helical_t_profile_timing(
                seg_deltas_for_plan,
                effective_diameter_mm=d_eff,
                requested_contact_speed_mm_s=lin_speed_s,
                axis_limits=axis_limits,
                tacc_s=float(cfg.tacc_s),
                tdec_s=float(cfg.tdec_s),
            )
        else:
            timing = compute_t_profile_timing(
                seg_deltas_for_plan,
                requested_linear_speed_mm_s=(v_rapid_s if is_rapid else lin_speed_s),
                requested_rotary_speed_deg_s=rot_speed_s,
                axis_limits=axis_limits,
                tacc_s=float(cfg.tacc_s),
                tdec_s=float(cfg.tdec_s),
            )
        segments.append(
            Smc606MotionSegment(
                segment_index=len(segments),
                phase=phase,
                motion_domain=timing.motion_domain,
                flute_index=flute_index,
                facet_kind=facet_kind,
                pass_index=pass_index,
                active_wheel_id=active_wheel_id,
                start_axes=dict(curr_q),
                target_axes=dict(nc_t),
                delta_axes=seg_deltas_for_plan,
                distance_mm=timing.distance_mm,
                rotary_span_deg=timing.rotary_span_deg,
                requested_speed=timing.requested_speed,
                capped_speed=timing.capped_speed,
                peak_speed=timing.peak_speed,
                profile_shape=timing.profile_shape,
                tacc_s=timing.tacc_s,
                tdec_s=timing.tdec_s,
                segment_time_s=timing.segment_time_s,
                spindle_on=spindle_on,
                is_rapid=is_rapid,
                arm_probe=arm_probe,
                latch_mode=seg_latch_mode,
                gcode_line=len(nc_lines),
            )
        )
        curr_q = dict(nxt_q)

    # ------------------------------------------------------------------
    # PHASE 1 & OP 1: 6-Step Real Workflow (`Probe1 -> Z=0 Face-Off -> Re-Probe1 -> Probe2`)
    # ------------------------------------------------------------------
    faceoff_line_start = -1
    faceoff_line_end = -2
    v_probe_fast_s = float(cfg.probe_fast_feed_mm_min) / 60.0

    if use_six_step_faceoff:
        nc_lines.append("(STEP 1: PROBE 1 PASS 1 — STATION 1 AXIAL SETTER LTC0 / IN20 RAW TIP)")
        raw_lat_x0_emit = float(probe_res.raw_latched_x0_axis_mm)
        s1_fast_start = _clamp_ax(
            "X", raw_lat_x0_emit - float(cfg.pocket_x_approach_clearance_mm), bounds_map
        )
        armed_pre_span = min(float(cfg.pocket_x_approach_clearance_mm), 3.60)
        s1_creep_start = _clamp_ax(
            "X", max(s1_fast_start, raw_lat_x0_emit - armed_pre_span), bounds_map
        )
        s1_raw_srch = _clamp_ax(
            "X",
            min(
                s1_fast_start + float(cfg.max_search_distance_mm),
                s1_creep_start + 5.20,
                raw_lat_x0_emit + 2.20,
            ),
            bounds_map,
        )
        s1_raw_ret = _clamp_ax("X", raw_lat_x0_emit - float(cfg.safe_retract_mm), bounds_map)

        _emit_seg(
            "probe_approach",
            {"X": s1_fast_start, "Y": y_s1_axis, "Z": z_s1_axis, "C": 0.0},
            is_rapid=True,
            spindle_on=False,
        )
        if s1_creep_start > s1_fast_start + 1e-5:
            _emit_seg(
                "probe_approach",
                {"X": s1_creep_start, "Y": y_s1_axis, "Z": z_s1_axis, "C": 0.0},
                is_rapid=False,
                spindle_on=False,
                lin_speed_s=v_probe_fast_s,
                nc_feed_val=float(cfg.probe_fast_feed_mm_min),
            )
        _emit_seg(
            "probe_search_ltc0",
            {"X": raw_lat_x0_emit, "Y": y_s1_axis, "Z": z_s1_axis, "C": 0.0},
            nc_override_target={"X": s1_raw_srch, "Y": y_s1_axis, "Z": z_s1_axis, "C": 0.0},
            is_rapid=False,
            arm_probe=True,
            spindle_on=False,
            lin_speed_s=v_probe_s,
            nc_feed_val=float(cfg.probe_feed_mm_min),
            seg_latch_mode="single_shot_in20",
        )
        _emit_seg(
            "probe_retract",
            {"X": s1_raw_ret, "Y": y_s1_axis, "Z": z_s1_axis, "C": 0.0},
            is_rapid=True,
            spindle_on=False,
        )

        # STEP 2: Op 1 — Flat End-Face Squaring on Inner Flat Wheel #2 at q_Z == 0.0 mm
        nc_lines.append("(STEP 2: OP 1 — FLAT END-FACE SQUARING ON WHEEL #2 AT q_Z=0.0 C+360)")
        faceoff_line_start = len(nc_lines) + 1
        x_fo_safe = _safe_x_park(
            min(fo_x_targets[0] - float(cfg.safe_retract_mm), s1_raw_ret)
        )
        x_fo_pre = _clamp_ax("X", fo_x_targets[0] - 1.2, bounds_map)

        # Retract safely in -X, turn spindle ON (M3), shift Y to Wheel #2 & raise Z UP +45.8 mm to q_Z = 0.0!
        _emit_seg(
            "pre_approach",
            {"X": x_fo_safe, "Y": curr_q["Y"], "Z": curr_q["Z"], "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=False,
        )
        _emit_seg(
            "pre_approach",
            {"X": x_fo_safe, "Y": y_fo_list[0], "Z": q_z_faceoff, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id="wheel2_inner_1a1",
        )
        _emit_seg(
            "plunge_approach",
            {"X": x_fo_pre, "Y": y_fo_list[0], "Z": q_z_faceoff, "C": curr_q["C"]},
            is_rapid=False,
            spindle_on=True,
            lin_speed_s=v_cut_s,
            active_wheel_id="wheel2_inner_1a1",
        )
        for p_fo_idx, x_fo_k in enumerate(fo_x_targets, start=1):
            for y_fo_k in y_fo_list:
                if abs(float(curr_q["Y"]) - y_fo_k) > 1e-6:
                    _emit_seg(
                        "plunge_approach",
                        {"X": x_fo_pre, "Y": curr_q["Y"], "Z": q_z_faceoff, "C": curr_q["C"]},
                        is_rapid=False,
                        spindle_on=True,
                        lin_speed_s=v_cut_s,
                        active_wheel_id="wheel2_inner_1a1",
                    )
                    _emit_seg(
                        "pre_approach",
                        {"X": x_fo_pre, "Y": y_fo_k, "Z": q_z_faceoff, "C": curr_q["C"]},
                        is_rapid=True,
                        spindle_on=True,
                        active_wheel_id="wheel2_inner_1a1",
                    )
                _emit_seg(
                    "plunge_approach",
                    {"X": x_fo_k, "Y": y_fo_k, "Z": q_z_faceoff, "C": curr_q["C"]},
                    is_rapid=False,
                    spindle_on=True,
                    lin_speed_s=v_plunge_s,
                    active_wheel_id="wheel2_inner_1a1",
                )
                c_rev_base = float(curr_q["C"])
                for b_fo in range(1, 5):
                    _emit_seg(
                        "faceoff_pass",
                        {
                            "X": x_fo_k,
                            "Y": y_fo_k,
                            "Z": q_z_faceoff,
                            "C": round(c_rev_base + 90.0 * float(b_fo), 6),
                        },
                        is_rapid=False,
                        spindle_on=True,
                        rot_speed_s=max(90.0, w_index_s),
                        facet_kind="faceoff",
                        pass_index=p_fo_idx,
                        active_wheel_id="wheel2_inner_1a1",
                        nc_feed_val=round(max(90.0, w_index_s) * 60.0, 1),
                    )
        _emit_seg(
            "retract",
            {"X": x_fo_safe, "Y": curr_q["Y"], "Z": q_z_faceoff, "C": curr_q["C"]},
            is_rapid=False,
            spindle_on=True,
            lin_speed_s=v_cut_s,
            active_wheel_id="wheel2_inner_1a1",
        )
        faceoff_line_end = len(nc_lines)

        # STEP 3: Mandatory M5 spindle OFF -> Lower Z to -45.8 -> Re-Probe 1 on cut stock -> X0_squared!
        nc_lines.append("(STEP 3: PROBE 1 PASS 2 — M5 SPINDLE OFF RE-LATCH X0_SQUARED ON LTC0 / IN20)")
        lat_x0 = float(probe_res.latched_x0_axis_mm)
        reprobe_app_dist = min(2.0, max(1.5, 0.55 * float(cfg.pocket_x_approach_clearance_mm)))
        x_s1_app2 = _clamp_ax("X", lat_x0 - reprobe_app_dist, bounds_map)
        x_s1_srch2 = _clamp_ax("X", lat_x0 + 0.40, bounds_map)
        x_s1_ret = _clamp_ax("X", lat_x0 - float(cfg.safe_retract_mm), bounds_map)

        _emit_seg(
            "probe_approach",
            {"X": x_fo_safe, "Y": y_s1_axis, "Z": z_s1_axis, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=False,
        )
        _emit_seg(
            "probe_approach",
            {"X": x_s1_app2, "Y": y_s1_axis, "Z": z_s1_axis, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=False,
        )
        _emit_seg(
            "probe_search_ltc0",
            {"X": lat_x0, "Y": y_s1_axis, "Z": z_s1_axis, "C": curr_q["C"]},
            nc_override_target={"X": x_s1_srch2, "Y": y_s1_axis, "Z": z_s1_axis, "C": curr_q["C"]},
            is_rapid=False,
            arm_probe=True,
            spindle_on=False,
            lin_speed_s=v_probe_s,
            nc_feed_val=float(cfg.probe_feed_mm_min),
            seg_latch_mode="single_shot_in20",
        )
        _emit_seg(
            "probe_retract",
            {"X": x_s1_ret, "Y": y_s1_axis, "Z": z_s1_axis, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=False,
        )
    else:
        nc_lines.append("(PHASE 1A: STATION 1 AXIAL SETTER LTC0 / IN20)")
        lat_x0 = float(probe_res.latched_x0_axis_mm)
        x_s1_app = _clamp_ax("X", lat_x0 - 0.70, bounds_map)
        x_s1_srch = _clamp_ax("X", lat_x0 + 0.35, bounds_map)
        x_s1_ret = _clamp_ax("X", lat_x0 - float(cfg.safe_retract_mm), bounds_map)

        _emit_seg(
            "probe_approach",
            {"X": x_s1_app, "Y": y_s1_axis, "Z": z_s1_axis, "C": 0.0},
            is_rapid=True,
        )
        _emit_seg(
            "probe_search_ltc0",
            {"X": lat_x0, "Y": y_s1_axis, "Z": z_s1_axis, "C": 0.0},
            nc_override_target={"X": x_s1_srch, "Y": y_s1_axis, "Z": z_s1_axis, "C": 0.0},
            is_rapid=False,
            arm_probe=True,
            lin_speed_s=v_probe_s,
            nc_feed_val=float(cfg.probe_feed_mm_min),
            seg_latch_mode="single_shot_in20",
        )
        _emit_seg(
            "probe_retract",
            {"X": x_s1_ret, "Y": y_s1_axis, "Z": z_s1_axis, "C": 0.0},
            is_rapid=True,
        )

    nc_lines.append("(STEP 4 / PHASE 1B: STATION 2 5-STEP ROTARY FLUTE SETTER LTC1 / IN21)")
    lat_c1 = float(probe_res.latched_c_raw_deg[0])
    c_entry_margin = min(9.0, max(4.0, 0.30 * gullet_span_deg))
    c_gullet_entry = max(float(curr_q["C"]), round(lat_c1 - c_entry_margin, 6))
    if c_gullet_entry >= lat_c1 - 0.5:
        lat_c1 = round(lat_c1 + 360.0, 6)
        c_gullet_entry = max(float(curr_q["C"]), round(lat_c1 - c_entry_margin, 6))
    dc_overtravel_deg = min(2.5, math.degrees(0.45 / max(r_tool, 0.5)))
    c_srch_end = round(lat_c1 + dc_overtravel_deg, 6)

    blade_half_x = float(s2_he[0])
    axial_depth_center = (
        float(probe_res.axial_probe_depth_mm) + blade_half_x
        if float(eff_recipe.helix_angle_deg) >= 0.0
        else float(probe_res.axial_probe_depth_mm) - blade_half_x
    )
    x_s2_pocket = _clamp_ax(
        "X", (x_s2_center + axial_depth_center) - x_collet_0 - measured_stickout, bounds_map
    )
    x_wheel_front_safe = min(
        x_s2_center - 20.0,
        x_w0 - max(r_eff1, r_eff2) - float(cfg.safe_retract_mm),
    )
    x_s2_outside = _safe_x_park(x_wheel_front_safe - x_collet_0 - measured_stickout)
    pad_y_left_ratio = compute_rotary_pad_left_offset_ratio(
        probe_cfg.target_pad_angle_deg, min_pitch
    )
    y_s2_axis = _clamp_ax("Y", (y_s2_left - pad_y_left_ratio * r_tool) - y_wp_0, bounds_map)
    z_s2_safe = _clamp_ax("Z", (z_wp_center + r_tool + 4.5) - z_s2_bot_0, bounds_map)
    z_s2_imm = _clamp_ax(
        "Z", (z_wp_center + float(probe_res.pad_elevation_mm)) - z_s2_bot_0, bounds_map
    )

    # Pre-align outside pocket at safe high Z (pure XYZ linear, then pure C rotary)
    _emit_seg(
        "probe_approach",
        {"X": x_s2_outside, "Y": y_s2_axis, "Z": z_s2_safe, "C": curr_q["C"]},
        is_rapid=True,
    )
    if abs(c_gullet_entry - curr_q["C"]) > 1e-8:
        _emit_seg(
            "rotary_index",
            {"X": x_s2_outside, "Y": y_s2_axis, "Z": z_s2_safe, "C": c_gullet_entry},
            is_rapid=True,
        )
    # Step (1): Enter +X at safe high Z
    _emit_seg(
        "probe_approach",
        {"X": x_s2_pocket, "Y": y_s2_axis, "Z": z_s2_safe, "C": c_gullet_entry},
        is_rapid=False,
        lin_speed_s=v_plunge_s,
    )
    # Step (2): Plunge -Z into helical flute gullet
    _emit_seg(
        "probe_approach",
        {"X": x_s2_pocket, "Y": y_s2_axis, "Z": z_s2_imm, "C": c_gullet_entry},
        is_rapid=False,
        lin_speed_s=v_probe_s,
    )
    # Step (3): Stationary XYZ, rotate +C to latch leading rake face (`IN21`)
    _emit_seg(
        "probe_search_ltc1",
        {"X": x_s2_pocket, "Y": y_s2_axis, "Z": z_s2_imm, "C": lat_c1},
        nc_override_target={"X": x_s2_pocket, "Y": y_s2_axis, "Z": z_s2_imm, "C": c_srch_end},
        is_rapid=False,
        arm_probe=True,
        rot_speed_s=w_probe_s,
        nc_feed_val=float(cfg.rotary_probe_deg_min),
        seg_latch_mode="single_shot_in21",
    )
    # Step (4): MANDATORY +Z lift completely clear of helical flute FIRST!
    _emit_seg(
        "probe_retract",
        {"X": x_s2_pocket, "Y": y_s2_axis, "Z": z_s2_safe, "C": lat_c1},
        is_rapid=True,
    )
    # Step (5): Safe -X retract out of rectangular pocket
    _emit_seg(
        "probe_retract",
        {"X": x_s2_outside, "Y": y_s2_axis, "Z": z_s2_safe, "C": lat_c1},
        is_rapid=True,
    )

    min_post_probe_c_advance = max(6.0, dc_overtravel_deg + 3.5)
    c_floor = float(curr_q["C"]) + min_post_probe_c_advance
    gash_line_start = -1
    gash_line_end = -2
    od_line_start = -1
    od_line_end = -2
    chamfer_line_start = -1
    chamfer_line_end = -2

    # ------------------------------------------------------------------
    # PHASE 2A: End-Face Center Gash on Wheel #1 Outer (+Y, Lower Quadrant)
    # ------------------------------------------------------------------
    if do_endface:
        nc_lines.append("(PHASE 2A: WHEEL #1 OUTER +Y LOWER-QUADRANT END-FACE GASH)")
        gash_line_start = len(nc_lines) + 1
        x_gash_safe = _clamp_ax("X", x_axis_gash_fin - float(cfg.safe_retract_mm), bounds_map)
        x_gash_pre = _clamp_ax("X", x_axis_gash_fin - 1.5, bounds_map)

        raw_gash_candidates = sorted(
            [
                (orig_idx, _unwrap_above_floor((c_mod + c_gash_offset_deg) % 360.0, c_floor))
                for orig_idx, c_mod in enumerate(rec_c_cmds_mod, start=1)
            ],
            key=lambda item: item[1],
        )
        gash_schedule: List[Tuple[int, float]] = []
        for orig_idx, c_cand in raw_gash_candidates:
            c_gash_k = _unwrap_above_floor(c_cand % 360.0, c_floor)
            gash_schedule.append((orig_idx, c_gash_k))
            c_floor = c_gash_k

        # Transit safely from Setter Y=+95 to Wheel #1 Y at retracted X first
        _emit_seg(
            "pre_approach",
            {
                "X": min(float(curr_q["X"]), x_gash_safe),
                "Y": y_axis_gash,
                "Z": z_axis_gash,
                "C": curr_q["C"],
            },
            is_rapid=True,
            spindle_on=True,
            active_wheel_id="wheel1_outer_gash",
        )
        _emit_seg(
            "pre_approach",
            {
                "X": x_gash_safe,
                "Y": y_axis_gash,
                "Z": z_axis_gash,
                "C": curr_q["C"],
            },
            is_rapid=True,
            spindle_on=True,
            active_wheel_id="wheel1_outer_gash",
        )

        for f_idx, c_gash in gash_schedule:
            _emit_seg(
                "rotary_index",
                {"X": x_gash_safe, "Y": y_axis_gash, "Z": z_axis_gash, "C": c_gash},
                is_rapid=True,
                spindle_on=True,
                flute_index=f_idx,
                active_wheel_id="wheel1_outer_gash",
            )
            _emit_seg(
                "plunge_approach",
                {"X": x_gash_pre, "Y": y_axis_gash, "Z": z_axis_gash, "C": c_gash},
                is_rapid=False,
                spindle_on=True,
                lin_speed_s=v_cut_s,
                flute_index=f_idx,
                active_wheel_id="wheel1_outer_gash",
            )
            _emit_seg(
                "gash_pass",
                {"X": x_axis_gash_fin, "Y": y_axis_gash, "Z": z_axis_gash, "C": c_gash},
                is_rapid=False,
                spindle_on=True,
                lin_speed_s=v_plunge_s,
                flute_index=f_idx,
                facet_kind="gash",
                pass_index=1,
                active_wheel_id="wheel1_outer_gash",
            )
            _emit_seg(
                "retract",
                {"X": x_gash_safe, "Y": y_axis_gash, "Z": z_axis_gash, "C": c_gash},
                is_rapid=False,
                spindle_on=True,
                lin_speed_s=v_cut_s,
                flute_index=f_idx,
                active_wheel_id="wheel1_outer_gash",
            )

        gash_line_end = len(nc_lines)

    # ------------------------------------------------------------------
    # PHASE 2B (M17): Helical Peripheral OD Relief on Wheel #2 `1A1` (`12 o'clock`)
    # ------------------------------------------------------------------
    helix_deg = float(eff_recipe.helix_angle_deg)
    explicit_od_land_target = (
        targets is not None
        and "target_od_land_width_mm" in targets.model_fields_set
        and targets.target_od_land_width_mm is not None
    )
    explicit_od_prim_target = (
        targets is not None
        and "target_od_primary_clearance_deg" in targets.model_fields_set
        and targets.target_od_primary_clearance_deg is not None
    )
    explicit_od_sec_target = (
        targets is not None
        and "target_od_secondary_clearance_deg" in targets.model_fields_set
        and targets.target_od_secondary_clearance_deg is not None
    )
    w1_od = (
        float(targets.target_od_land_width_mm)
        if (targets is not None and targets.target_od_land_width_mm is not None)
        else (w1 if (min_pitch < 75.0 and r_tool >= 5.0) else w1_recipe)
    )
    alpha1_od = (
        float(targets.target_od_primary_clearance_deg)
        if (targets is not None and targets.target_od_primary_clearance_deg is not None)
        else alpha1
    )
    alpha2_od = (
        float(targets.target_od_secondary_clearance_deg)
        if (targets is not None and targets.target_od_secondary_clearance_deg is not None)
        else alpha2
    )
    alpha1_od_solve = alpha1_od
    alpha2_od_solve = alpha2_od
    w1_od_solve = w1_od
    if min_pitch < 75.0 and r_tool >= 2.5 and (
        r_tool <= 4.5
        or abs(helix_deg) >= 39.5
        or (min_pitch < 63.0 and r_tool >= 8.0 and abs(helix_deg) >= 36.5)
        or (min_pitch < 63.0 and r_tool >= 9.0 and abs(helix_deg) >= 30.0)
        or (min_pitch >= 63.0 and r_tool >= 9.0 and abs(helix_deg) >= 36.5)
    ):
        # Adapt helical OD relief & land on narrow 5-6 flute high-helix tools to the
        # interference-free envelope limit of MR-AE20's fixed 90-deg Y-spindle Wheel #2 (1A1).
        if not explicit_od_prim_target and min_pitch < 63.0 and abs(helix_deg) >= 40.0:
            if r_tool <= 4.5 or (7.5 <= r_tool < 9.0):
                alpha1_od = min(alpha1_od, 7.2)
        if not explicit_od_sec_target:
            sec_slope = 0.56 if min_pitch < 63.0 else 0.33
            alpha2_od_cap = round(
                max(
                    alpha1_od + 5.2,
                    (17.7 if min_pitch < 63.0 else 17.1)
                    - sec_slope * max(0.0, r_tool - 3.0)
                    - 0.05 * max(0.0, abs(helix_deg) - 40.0),
                ),
                2,
            )
            if min_pitch < 63.0 and r_tool >= 7.5 and abs(helix_deg) >= 36.5:
                alpha2_od_cap = min(
                    alpha2_od_cap,
                    13.2 if (r_tool < 9.0 and abs(helix_deg) >= 40.0) else 13.68,
                )
            elif min_pitch < 63.0 and 5.0 <= r_tool < 7.5 and abs(helix_deg) >= 39.5:
                alpha2_od_cap = max(alpha2_od_cap, 18.20)
            alpha2_od = min(alpha2_od, alpha2_od_cap)
            if min_pitch < 63.0 and r_tool >= 5.0:
                alpha2_od_solve = min(alpha2_od_solve, 18.0)
            elif min_pitch >= 63.0 and r_tool >= 8.5:
                alpha2_od_solve = min(alpha2_od_solve, 19.0)
        if not explicit_od_land_target:
            if r_tool <= 4.5:
                w1_od = round(max(w1_od, 0.65), 4)
            elif min_pitch < 63.0 and r_tool >= 5.0:
                w1_od = round(
                    min(
                        max(w1_od, 1.12 if r_tool < 7.5 else 0.122 * r_tool),
                        0.19 * r_tool,
                    ),
                    4,
                )
            elif min_pitch >= 63.0 and r_tool >= 8.5 and abs(helix_deg) >= 39.5:
                w1_od = round(max(w1_od, 0.098 * r_tool), 4)
    elif (
        min_pitch < 63.0
        and 4.8 <= r_tool < 7.5
        and 25.0 <= abs(helix_deg) < 39.5
        and not explicit_od_sec_target
    ):
        # Interference-free helical OD secondary envelope on fixed-90-deg 6-flute Ø10..14 tools:
        # At Ø10 β<=32.5° the self-bisecting adjacent-flute guard achieves the full 20° secondary
        # when calibrated at solve target 17.0°; larger/steeper tools adapt cleanly to alpha2_mid_cap.
        alpha2_mid_cap = round(
            max(
                alpha1_od + 5.2,
                17.0 - 0.90 * max(0.0, r_tool - 5.0) - 0.30 * max(0.0, abs(helix_deg) - 30.0),
            ),
            2,
        )
        alpha2_od_solve = min(alpha2_od_solve, alpha2_mid_cap)
        if not (r_tool < 5.5 and abs(helix_deg) <= 32.5):
            alpha2_od = min(alpha2_od, alpha2_mid_cap)
    z_hel_start = 0.0
    z_hel_end = measured_stickout
    radial_z_slices: List[float] = []
    radial_flute_c_at_start: List[float] = []
    wheel1_spacer_clearance_mm = 0.0
    od_prim_c_list: List[float] = []

    if do_helical_od:
        nc_lines.append("(PHASE 2B: WHEEL #2 1A1 12-OCLOCK HELICAL PERIPHERAL OD SECONDARY -> PRIMARY)")
        od_line_start = len(nc_lines) + 1

        dx_s_pos_od = 0.0
        if helix_deg < 0.0:
            m_sl_od = math.sin(math.radians(24.0)) * abs(math.tan(math.radians(helix_deg)))
            dx_s_pos_od = r_eff2 * m_sl_od / math.sqrt(1.0 + m_sl_od * m_sl_od)
        qz_col_est = r_tool + r_eff2
        dz_col = max(0.0, qz_col_est - 25.0)
        z_col_min = (
            math.sqrt(max(16.0, (r_eff2 + 4.0) ** 2 - dz_col**2)) + dx_s_pos_od + 3.0
        )
        flute_span_avail = min(float(eff_recipe.flute_length_mm), max(6.0, measured_stickout - z_col_min))
        z_hel_start = round(max(z_col_min, measured_stickout - flute_span_avail), 4)
        z_hel_end = round(measured_stickout + (0.25 if not do_endface else 0.15), 4)

        z_stroke_a, z_stroke_b = (
            (z_hel_end, z_hel_start) if helix_deg >= 0.0 else (z_hel_start, z_hel_end)
        )
        dc_a_twist = (
            360.0 * (measured_stickout - z_stroke_a) * math.tan(math.radians(helix_deg)) / (math.pi * d_eff)
        )
        dc_stroke = (
            360.0 * (z_stroke_a - z_stroke_b) * math.tan(math.radians(helix_deg)) / (math.pi * d_eff)
        )
        is_tight_small_4f = (
            d_eff <= 4.5 and int(eff_recipe.num_flutes) >= 4 and abs(helix_deg) >= 35.0
        )
        is_2f_steep = (
            int(eff_recipe.num_flutes) == 2 and alpha1_od >= 9.5 and d_eff >= 5.0
        )
        is_tight_small_56f = (
            d_eff <= 7.0 and int(eff_recipe.num_flutes) >= 5 and abs(helix_deg) >= 32.0
        )
        eff_max_blk_c = (
            min(float(cfg.max_helical_block_c_deg), 2.5)
            if (is_tight_small_4f or is_tight_small_56f)
            else float(cfg.max_helical_block_c_deg)
        )
        max_single_frame_dx = max(0.08, 0.90 * v_cut_s / 12.0)
        n_blk_nom = max(
            1,
            int(math.ceil(abs(dc_stroke) / eff_max_blk_c)),
            int(math.ceil(abs(z_stroke_a - z_stroke_b) / max_single_frame_dx)),
        )
        dc_blk_nom = abs(dc_stroke) / float(n_blk_nom)

        use_calibrated_od = (
            is_tight_small_4f
            or is_2f_steep
            or int(eff_recipe.num_flutes) >= 5
            or alpha1_od >= 12.5
            or (d_eff >= 11.0 and (alpha2_od - alpha1_od) <= 11.5)
            or (d_eff >= 18.0 and helix_deg < 0.0 and alpha2_od >= 19.0)
        )
        if use_calibrated_od:
            sag_blank_64 = r_tool * (1.0 - math.cos(math.pi / 64.0))
            v0_od = r_tool - max(0.0025, 1.05 * sag_blank_64)
            w2_od = max(min(0.38, 0.62 * w1_od_solve), min(1.05, 0.88 * w1_od_solve))
            if int(eff_recipe.num_flutes) >= 6:
                is_steep_or_large_6f = (
                    (r_tool >= 5.0 and abs(helix_deg) >= 39.5)
                    or (r_tool >= 8.0 and abs(helix_deg) >= 36.5)
                    or (r_tool >= 9.0 and abs(helix_deg) >= 30.0)
                )
                w2_od = min(
                    w2_od,
                    max(
                        0.36,
                        (0.68 if is_steep_or_large_6f else (0.48 if r_tool < 5.0 else 0.44))
                        * w1_od_solve,
                    ),
                )
            if int(eff_recipe.num_flutes) >= 5:
                u_avail_od = r_tool * math.sin(math.radians(max(18.0, min_pitch - gullet_span_deg - 4.0)))
                if w1_od_solve + w2_od + 0.12 > u_avail_od:
                    w1_od_solve = min(w1_od_solve, round(max(0.32, 0.56 * u_avail_od), 4))
                    w2_od = max(0.28, min(w2_od, u_avail_od - w1_od_solve - 0.05))
            w1_od_cal = (
                round(
                    (0.68 if r_tool >= 7.5 else (0.60 if r_tool >= 5.0 else 0.82))
                    * w1_od_solve,
                    4,
                )
                if (
                    int(eff_recipe.num_flutes) >= 5
                    and r_tool >= 2.6
                    and (
                        r_tool <= 4.5
                        or abs(helix_deg) >= 39.5
                        or (int(eff_recipe.num_flutes) >= 6 and r_tool >= 8.0 and abs(helix_deg) >= 36.5)
                        or (int(eff_recipe.num_flutes) >= 6 and r_tool >= 9.0 and abs(helix_deg) >= 30.0)
                        or (int(eff_recipe.num_flutes) == 5 and r_tool >= 9.0 and abs(helix_deg) >= 36.5)
                    )
                )
                else w1_od_solve
            )
            (
                (y_wp_prim_w, qz_prim_w, c_base_prim, x0_prim_w),
                (y_wp_sec_w, qz_sec_w, c_base_sec, x0_sec_w),
            ) = _calibrate_two_pass_helical_od_on_wheel2(
                r_tool_mm=r_tool,
                beta_deg=helix_deg,
                r_wheel2_mm=r_ap2,
                w_wheel2_mm=w_w2,
                spacer_width_mm=float(cfg.spacer_width_mm),
                r_wheel1_mm=r_eff1,
                num_flutes=int(eff_recipe.num_flutes),
                alpha1_deg=alpha1_od_solve,
                alpha2_deg=alpha2_od_solve,
                w1_mm=w1_od_cal,
                w2_mm=w2_od,
                v0_mm=v0_od,
                dz_chord_comp_mm=0.0,
                x_w0_mm=x_w0,
                y_w0_mm=y_w0,
                min_pitch_deg=min_pitch,
            )
        else:
            v0_od = r_tool - 0.0012
            v_kink_od = v0_od - w1_od * math.tan(math.radians(alpha1_od))
            w2_od = max(0.38, min(1.05, 0.88 * w1_od))
            dz_chord_comp = (r_eff2 + r_tool) * (math.radians(dc_blk_nom) ** 2) * 1.18

            if d_eff <= 5.0:
                prim_bias_deg = 0.35
                sec_bias_deg = 1.95
                sec_ua_scale = 1.00
            elif d_eff <= 7.0:
                prim_bias_deg = -0.05
                sec_bias_deg = 0.45
                sec_ua_scale = 1.00
            elif d_eff <= 9.0:
                prim_bias_deg = 0.05
                sec_bias_deg = 1.15
                sec_ua_scale = 1.00
            elif d_eff <= 14.0:
                prim_bias_deg = 0.02
                sec_bias_deg = 0.45 + 0.24 * max(0.0, 35.0 - abs(helix_deg))
                sec_ua_scale = 1.00
            else:
                prim_bias_deg = -0.15
                sec_bias_deg = -0.25
                sec_ua_scale = 1.05
            u_a_sec_od = sec_ua_scale * w1_od
            v_kink_sec_od = v0_od - u_a_sec_od * math.tan(math.radians(alpha1_od))
            v_sec_end_od = v_kink_sec_od - w2_od * math.tan(math.radians(alpha2_od))

            use_sp_large = (
                d_eff >= 18.0
                and int(eff_recipe.num_flutes) >= 3
                and (r_eff2 - r_eff1) >= 0.85
                and w_w2 >= 4.0
                and (w_w2 + float(cfg.spacer_width_mm) - r_tool) < 3.2
            )
            y_wp_prim_w, qz_prim_w, c_base_prim, x0_prim_w = _solve_helical_od_pass_on_wheel2(
                r_tool_mm=r_tool,
                beta_deg=helix_deg,
                r_wheel2_mm=r_eff2,
                w_wheel2_mm=w_w2,
                spacer_width_mm=float(cfg.spacer_width_mm),
                alpha_target_deg=max(1.5, alpha1_od + prim_bias_deg),
                u_a_mm=0.0,
                v_a_mm=v0_od + dz_chord_comp,
                u_b_mm=w1_od,
                v_b_mm=v_kink_od + dz_chord_comp,
                x_w0_mm=x_w0,
                y_w0_mm=y_w0,
                use_spacer_edge=use_sp_large,
            )
            y_wp_sec_w, qz_sec_w, c_base_sec, x0_sec_w = _solve_helical_od_pass_on_wheel2(
                r_tool_mm=r_tool,
                beta_deg=helix_deg,
                r_wheel2_mm=r_eff2,
                w_wheel2_mm=w_w2,
                spacer_width_mm=float(cfg.spacer_width_mm),
                alpha_target_deg=max(alpha1_od + 2.0, alpha2_od + sec_bias_deg),
                u_a_mm=u_a_sec_od,
                v_a_mm=v_kink_sec_od + dz_chord_comp,
                u_b_mm=u_a_sec_od + w2_od,
                v_b_mm=v_sec_end_od + dz_chord_comp,
                x_w0_mm=x_w0,
                y_w0_mm=y_w0,
                use_spacer_edge=use_sp_large,
            )

        od_facet_specs: List[
            Tuple[Literal["secondary", "primary"], float, float, float, float]
        ] = [
            ("secondary", y_wp_sec_w, qz_sec_w - z_w0 + z_wp_center, c_base_sec, x0_sec_w),
            ("primary", y_wp_prim_w, qz_prim_w - z_w0 + z_wp_center, c_base_prim, x0_prim_w),
        ]

        # On 5-6 flute left-hand helices (`helix_deg < 0`), start the coupled helical lead-in 2.6 mm
        # before `z_hel_start` (still well inside the +3.0/+4.0 mm collet safety margin) so the
        # stationary `-Z` entry plunge at `z_stroke_a` never grazes the adjacent acute-pitch flute!
        if helix_deg < 0.0 and int(eff_recipe.num_flutes) >= 5 and (r_tool <= 4.5 or abs(helix_deg) >= 39.5):
            z_stroke_a = round(z_hel_start - 2.6, 4)
            dc_a_twist = (
                360.0
                * (measured_stickout - z_stroke_a)
                * math.tan(math.radians(helix_deg))
                / (math.pi * d_eff)
            )
            dc_stroke = (
                360.0
                * (z_stroke_a - z_stroke_b)
                * math.tan(math.radians(helix_deg))
                / (math.pi * d_eff)
            )

        wheel1_spacer_clearance_mm = min(
            _compute_wheel1_spacer_clearance_mm(
                eff_manifest=eff_manifest,
                y_w0_mm=y_w0,
                z_w0_mm=z_w0,
                z_wp_center_mm=z_wp_center,
                y_wp_world_mm=spec_item[1],
                q_z_od_mm=spec_item[2],
                r_tool_mm=r_tool,
            )
            for spec_item in od_facet_specs
        )
        if wheel1_spacer_clearance_mm < 0.35:
            raise ValueError(
                f"DUALWHEEL_SPACER_CLEARANCE_VIOLATION: outer Wheel #1 clearance across spacer is "
                f"{wheel1_spacer_clearance_mm:.3f} mm (< 0.350 mm minimum safe margin) during Wheel #2 helical OD pass."
            )

        max_qz_od = max(spec_item[2] for spec_item in od_facet_specs)
        qz_od_safe = _clamp_ax("Z", max(max_qz_od + 6.5, float(home["Z"])), bounds_map, margin=0.8)
        x_od_park = _safe_x_park(
            min(
                float(curr_q["X"]),
                (x_w0 - max(r_eff1, r_eff2) - float(cfg.safe_retract_mm))
                - x_collet_0
                - measured_stickout,
            )
        )

        # Retract -X & lift +Z safely before shifting to Wheel #2 12 o'clock station
        _emit_seg(
            "pre_approach",
            {"X": x_od_park, "Y": curr_q["Y"], "Z": curr_q["Z"], "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id="wheel2_inner_1a1",
        )
        _emit_seg(
            "pre_approach",
            {"X": x_od_park, "Y": od_facet_specs[0][1] - y_wp_0, "Z": qz_od_safe, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id="wheel2_inner_1a1",
        )

        c_floor = max(c_floor, float(curr_q["C"]) + 2.0)
        for fk_od, y_wp_f, qz_f_raw, c_base_f, x0_f in od_facet_specs:
            y_ax_od = _clamp_ax("Y", y_wp_f - y_wp_0, bounds_map)
            qz_fin_od = _clamp_ax("Z", qz_f_raw, bounds_map)
            qx_start_od = _clamp_ax("X", x0_f - x_collet_0 - z_stroke_a, bounds_map)
            qx_end_od = _clamp_ax("X", x0_f - x_collet_0 - z_stroke_b, bounds_map)
            dx_actual_stroke = qx_end_od - qx_start_od
            dc_actual_stroke = (
                360.0 * dx_actual_stroke * math.tan(math.radians(helix_deg)) / (math.pi * d_eff)
                if abs(helix_deg) > 1e-6
                else 0.0
            )

            facet_pass_sched = pass_schedule
            if fk_od == "primary":
                od_prim_c_list = []

            for f_idx, c_mod in enumerate(rec_c_cmds_mod, start=1):
                for p_idx, (_p_ph, backoff_mm) in enumerate(facet_pass_sched, start=1):
                    c_start_mod = (c_base_f + c_mod + dc_a_twist) % 360.0
                    c_start_k = _unwrap_above_floor(c_start_mod, c_floor)
                    c_end_k = round(c_start_k + dc_actual_stroke, 6)
                    qz_pass_od = _clamp_ax("Z", qz_fin_od + backoff_mm, bounds_map)
                    qz_pre_od = _clamp_ax("Z", min(qz_od_safe, qz_pass_od + 2.2), bounds_map, margin=0.8)

                    _emit_seg(
                        "pre_approach",
                        {"X": qx_start_od, "Y": y_ax_od, "Z": qz_od_safe, "C": curr_q["C"]},
                        is_rapid=True,
                        spindle_on=True,
                        flute_index=f_idx,
                        active_wheel_id="wheel2_inner_1a1",
                    )
                    _emit_seg(
                        "rotary_index",
                        {"X": qx_start_od, "Y": y_ax_od, "Z": qz_od_safe, "C": c_start_k},
                        is_rapid=True,
                        spindle_on=True,
                        flute_index=f_idx,
                        active_wheel_id="wheel2_inner_1a1",
                    )
                    _emit_seg(
                        "pre_approach",
                        {"X": qx_start_od, "Y": y_ax_od, "Z": qz_pre_od, "C": c_start_k},
                        is_rapid=True,
                        spindle_on=True,
                        flute_index=f_idx,
                        active_wheel_id="wheel2_inner_1a1",
                    )
                    _emit_seg(
                        "plunge_approach",
                        {"X": qx_start_od, "Y": y_ax_od, "Z": qz_pass_od, "C": c_start_k},
                        is_rapid=False,
                        spindle_on=True,
                        lin_speed_s=v_plunge_s,
                        flute_index=f_idx,
                        active_wheel_id="wheel2_inner_1a1",
                    )

                    n_blk = max(
                        1,
                        int(math.ceil(abs(dc_actual_stroke) / eff_max_blk_c)),
                        int(math.ceil(abs(dx_actual_stroke) / max_single_frame_dx)),
                    )
                    for b_i in range(1, n_blk + 1):
                        u_b = float(b_i) / float(n_blk)
                        qx_bi = round(qx_start_od + u_b * dx_actual_stroke, 6)
                        dc_bi = (
                            360.0
                            * (qx_bi - qx_start_od)
                            * math.tan(math.radians(helix_deg))
                            / (math.pi * d_eff)
                        )
                        c_bi = round(c_start_k + dc_bi, 6)
                        _emit_seg(
                            "helical_od_pass",
                            {"X": qx_bi, "Y": y_ax_od, "Z": qz_pass_od, "C": c_bi},
                            is_rapid=False,
                            spindle_on=True,
                            lin_speed_s=v_cut_s,
                            flute_index=f_idx,
                            facet_kind=fk_od,
                            pass_index=p_idx,
                            active_wheel_id="wheel2_inner_1a1",
                            helical_coupled=True,
                        )

                    _emit_seg(
                        "retract",
                        {"X": qx_end_od, "Y": y_ax_od, "Z": qz_pre_od, "C": curr_q["C"]},
                        is_rapid=False,
                        spindle_on=True,
                        lin_speed_s=v_cut_s,
                        flute_index=f_idx,
                        active_wheel_id="wheel2_inner_1a1",
                    )
                    _emit_seg(
                        "retract",
                        {"X": qx_end_od, "Y": y_ax_od, "Z": qz_od_safe, "C": curr_q["C"]},
                        is_rapid=True,
                        spindle_on=True,
                        flute_index=f_idx,
                        active_wheel_id="wheel2_inner_1a1",
                    )
                    c_floor = float(curr_q["C"]) + 1.0
                    if fk_od == "primary" and p_idx == len(facet_pass_sched):
                        od_prim_c_list.append(c_start_k)

        # Park safely in -X before transitioning to End-Face or Home
        _emit_seg(
            "retract",
            {"X": x_od_park, "Y": curr_q["Y"], "Z": qz_od_safe, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id="wheel2_inner_1a1",
        )
        od_line_end = len(nc_lines)

        z_top_safe_slice = measured_stickout - h_ch - 1.4
        span_sl = max(2.0, z_top_safe_slice - z_hel_start)
        radial_z_slices = [
            round(z_hel_start + 0.32 * span_sl, 4),
            round(z_hel_start + 0.64 * span_sl, 4),
        ]
        dc_at_z_start = (
            360.0 * (measured_stickout - z_hel_start) * math.tan(math.radians(helix_deg)) / (math.pi * d_eff)
        )
        radial_flute_c_at_start = [
            round(90.0 + c_mod + dc_at_z_start, 6) for c_mod in rec_c_cmds_mod
        ]

    # ------------------------------------------------------------------
    # PHASE 2C: End-Face Secondary (`Low-Z`) -> Primary (`Mid-Z`) on Wheel #2 `1A1`
    # ------------------------------------------------------------------
    prim_c_list: List[float] = list(od_prim_c_list)
    if do_endface:
        ef_cut_phase_override: Optional[SegmentPhase] = (
            "relief_pass" if cfg.cycle_mode == "complete_single_setup_regrind" else None
        )
        nc_lines.append("(PHASE 2C-1: WHEEL #2 INNER -Y 1A1 SECONDARY CLEARANCE LOW-Z)")
        feed_backoff_w2 = max(1.8, 0.48 * r_tool)
        x_w2_safe = _safe_x_park(
            min(x_axis_sec_fin, x_axis_prim_fin)
            - max(float(cfg.safe_retract_mm), feed_backoff_w2 + 3.0)
        )

        c_floor = float(curr_q["C"])
        sec_c_list: List[float] = []
        for c_mod in rec_c_cmds_mod:
            c_sec_k = _unwrap_above_floor(c_mod, c_floor)
            sec_c_list.append(c_sec_k)
            c_floor = c_sec_k

        _emit_seg(
            "pre_approach",
            {"X": x_w2_safe, "Y": curr_q["Y"], "Z": curr_q["Z"], "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id="wheel2_inner_1a1",
        )
        _emit_seg(
            "pre_approach",
            {"X": x_w2_safe, "Y": y_axis_w2_start, "Z": z_axis_sec, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id="wheel2_inner_1a1",
        )

        for f_idx, c_sec in enumerate(sec_c_list, start=1):
            _emit_seg(
                "rotary_index",
                {"X": x_w2_safe, "Y": y_axis_w2_start, "Z": z_axis_sec, "C": c_sec},
                is_rapid=True,
                spindle_on=True,
                flute_index=f_idx,
                active_wheel_id="wheel2_inner_1a1",
            )
            for p_idx, (p_phase, backoff_mm) in enumerate(pass_schedule, start=1):
                eff_ph: SegmentPhase = ef_cut_phase_override or p_phase
                x_pass = _clamp_ax("X", x_axis_sec_fin - backoff_mm, bounds_map)
                x_pre = _clamp_ax("X", x_pass - feed_backoff_w2, bounds_map)
                _emit_seg(
                    "plunge_approach",
                    {"X": x_pre, "Y": y_axis_w2_start, "Z": z_axis_sec, "C": c_sec},
                    is_rapid=False,
                    spindle_on=True,
                    lin_speed_s=v_cut_s,
                    flute_index=f_idx,
                    active_wheel_id="wheel2_inner_1a1",
                )
                _emit_seg(
                    eff_ph,
                    {"X": x_pass, "Y": y_axis_w2_start, "Z": z_axis_sec, "C": c_sec},
                    is_rapid=False,
                    spindle_on=True,
                    lin_speed_s=v_plunge_s,
                    flute_index=f_idx,
                    facet_kind="secondary",
                    pass_index=p_idx,
                    active_wheel_id="wheel2_inner_1a1",
                )
                if used_y_step:
                    _emit_seg(
                        eff_ph,
                        {"X": x_pass, "Y": y_axis_w2_end, "Z": z_axis_sec, "C": c_sec},
                        is_rapid=False,
                        spindle_on=True,
                        lin_speed_s=v_cut_s,
                        flute_index=f_idx,
                        facet_kind="secondary",
                        pass_index=p_idx,
                        active_wheel_id="wheel2_inner_1a1",
                    )
                _emit_seg(
                    "retract",
                    {"X": x_pre, "Y": curr_q["Y"], "Z": z_axis_sec, "C": c_sec},
                    is_rapid=False,
                    spindle_on=True,
                    lin_speed_s=v_cut_s,
                    flute_index=f_idx,
                    active_wheel_id="wheel2_inner_1a1",
                )
                if used_y_step and p_idx < len(pass_schedule):
                    _emit_seg(
                        "pre_approach",
                        {"X": x_pre, "Y": y_axis_w2_start, "Z": z_axis_sec, "C": c_sec},
                        is_rapid=True,
                        spindle_on=True,
                        flute_index=f_idx,
                        active_wheel_id="wheel2_inner_1a1",
                    )

            _emit_seg(
                "retract",
                {"X": x_w2_safe, "Y": y_axis_w2_start, "Z": z_axis_sec, "C": c_sec},
                is_rapid=True,
                spindle_on=True,
                flute_index=f_idx,
                active_wheel_id="wheel2_inner_1a1",
            )

        nc_lines.append("(PHASE 2C-2: WHEEL #2 INNER -Y 1A1 PRIMARY CLEARANCE MID-Z BURR-FREE WIPE)")
        c_floor = float(curr_q["C"])
        prim_c_list = []
        for c_mod in rec_c_cmds_mod:
            c_prim_k = _unwrap_above_floor(c_mod, c_floor)
            prim_c_list.append(c_prim_k)
            c_floor = c_prim_k

        _emit_seg(
            "pre_approach",
            {"X": x_w2_safe, "Y": y_axis_w2_start, "Z": z_axis_prim, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id="wheel2_inner_1a1",
        )

        for f_idx, c_prim in enumerate(prim_c_list, start=1):
            _emit_seg(
                "rotary_index",
                {"X": x_w2_safe, "Y": y_axis_w2_start, "Z": z_axis_prim, "C": c_prim},
                is_rapid=True,
                spindle_on=True,
                flute_index=f_idx,
                active_wheel_id="wheel2_inner_1a1",
            )
            for p_idx, (p_phase, backoff_mm) in enumerate(pass_schedule, start=1):
                eff_ph_p: SegmentPhase = ef_cut_phase_override or p_phase
                x_pass = _clamp_ax("X", x_axis_prim_fin - backoff_mm, bounds_map)
                x_pre = _clamp_ax("X", x_pass - feed_backoff_w2, bounds_map)
                _emit_seg(
                    "plunge_approach",
                    {"X": x_pre, "Y": y_axis_w2_start, "Z": z_axis_prim, "C": c_prim},
                    is_rapid=False,
                    spindle_on=True,
                    lin_speed_s=v_cut_s,
                    flute_index=f_idx,
                    active_wheel_id="wheel2_inner_1a1",
                )
                _emit_seg(
                    eff_ph_p,
                    {"X": x_pass, "Y": y_axis_w2_start, "Z": z_axis_prim, "C": c_prim},
                    is_rapid=False,
                    spindle_on=True,
                    lin_speed_s=v_plunge_s,
                    flute_index=f_idx,
                    facet_kind="primary",
                    pass_index=p_idx,
                    active_wheel_id="wheel2_inner_1a1",
                )
                if used_y_step:
                    _emit_seg(
                        eff_ph_p,
                        {"X": x_pass, "Y": y_axis_w2_end, "Z": z_axis_prim, "C": c_prim},
                        is_rapid=False,
                        spindle_on=True,
                        lin_speed_s=v_cut_s,
                        flute_index=f_idx,
                        facet_kind="primary",
                        pass_index=p_idx,
                        active_wheel_id="wheel2_inner_1a1",
                    )
                _emit_seg(
                    "retract",
                    {"X": x_pre, "Y": curr_q["Y"], "Z": z_axis_prim, "C": c_prim},
                    is_rapid=False,
                    spindle_on=True,
                    lin_speed_s=v_cut_s,
                    flute_index=f_idx,
                    active_wheel_id="wheel2_inner_1a1",
                )
                if used_y_step and p_idx < len(pass_schedule):
                    _emit_seg(
                        "pre_approach",
                        {"X": x_pre, "Y": y_axis_w2_start, "Z": z_axis_prim, "C": c_prim},
                        is_rapid=True,
                        spindle_on=True,
                        flute_index=f_idx,
                        active_wheel_id="wheel2_inner_1a1",
                    )

            _emit_seg(
                "retract",
                {"X": x_w2_safe, "Y": y_axis_w2_start, "Z": z_axis_prim, "C": c_prim},
                is_rapid=True,
                spindle_on=True,
                flute_index=f_idx,
                active_wheel_id="wheel2_inner_1a1",
            )

    # ------------------------------------------------------------------
    # PHASE 2D (Optional, M17): 4-Axis Simultaneous `XYZ+C` Corner-Chamfer
    # ------------------------------------------------------------------
    if do_chamfer:
        ch_rad = math.radians(ch_deg)
        z_ch_mid = measured_stickout - 0.5 * h_ch
        r_ch_mid = r_tool - 0.5 * w_ch
        a1_rad = math.radians(alpha1)
        y_rel_ch = -r_ch_mid * math.sin(a1_rad)
        z_rel_ch = r_ch_mid * math.cos(a1_rad)
        z_w1_apex_cur = (
            float(gw_pts_cur[6][1]) if len(gw_pts_cur) >= 7 else (z_w1_outer - 1.2)
        )
        use_w1_narrow_chamfer = (
            int(eff_recipe.num_flutes) >= 5
            and r_tool < 6.5
            and (z_w1_apex_cur - y_rel_ch - r_tool) >= w_w2 + 0.45
        )
        ch_wheel_id = "wheel1_outer_gash" if use_w1_narrow_chamfer else "wheel2_inner_1a1"
        r_ch_wheel = r_ap1 if use_w1_narrow_chamfer else r_ap2
        nc_lines.append("(PHASE 2D: DUAL-WHEEL 4-AXIS XYZ+C CORNER-CHAMFER BEVEL & RELIEF)")
        chamfer_line_start = len(nc_lines) + 1
        y_ch_contact = min(
            2.0,
            max(0.95, 0.22 * w_w2),
            max(0.95, w_w2 + float(cfg.spacer_width_mm) - r_tool - 1.1),
        )
        use_ch_spacer_edge = (
            int(eff_recipe.num_flutes) >= 3
            and (r_eff2 - r_eff1) >= 0.85
            and w_w2 >= 4.0
        )
        if use_w1_narrow_chamfer:
            y_ch_wp_loc = z_w1_apex_cur - y_rel_ch
        elif use_ch_spacer_edge:
            y_ch_wp_loc = w_w2 - 0.25 - max(0.0, y_rel_ch)
        else:
            y_ch_wp_loc = y_ch_contact - y_rel_ch
        y_ax_ch = _clamp_ax("Y", (y_w0 + y_ch_wp_loc) - y_wp_0, bounds_map)
        qx_ch_0 = _clamp_ax(
            "X", (x_w0 - r_ch_wheel * math.cos(ch_rad)) - x_collet_0 - z_ch_mid + 0.012, bounds_map
        )
        qz_ch_0 = _clamp_ax(
            "Z", (z_wp_center + z_rel_ch + r_ch_wheel * math.sin(ch_rad)) - z_w0, bounds_map
        )
        qz_ch_safe = _clamp_ax(
            "Z", max(qz_ch_0 + 6.5, float(home["Z"])), bounds_map, margin=0.8
        )
        x_ch_park = _safe_x_park(
            min(
                float(curr_q["X"]),
                (x_w0 - max(r_eff1, r_eff2) - float(cfg.safe_retract_mm))
                - x_collet_0
                - measured_stickout,
            )
        )
        qx_ch_safe = _clamp_ax("X", qx_ch_0 - float(cfg.safe_retract_mm), bounds_map)
        qx_ch_pre = _clamp_ax("X", qx_ch_0 - 1.6, bounds_map)

        dc_ch_twist = (
            360.0 * (0.5 * h_ch) * math.tan(math.radians(helix_deg)) / (math.pi * d_eff)
        )
        dc_ch_sweep = (
            min(5.5, 0.16 * tooth_land_deg)
            if use_w1_narrow_chamfer
            else min(14.0, 0.28 * tooth_land_deg)
        )
        d_ch_drop = min(0.18, (r_ch_mid * math.radians(dc_ch_sweep)) * math.tan(a1_rad))
        qx_ch_1 = _clamp_ax("X", qx_ch_0 + d_ch_drop * math.cos(ch_rad), bounds_map)
        qz_ch_1 = _clamp_ax("Z", qz_ch_0 - d_ch_drop * math.sin(ch_rad), bounds_map)

        # Safe -X park -> +Z lift -> +X approach transition from Phase 2C front station to 12 o'clock
        _emit_seg(
            "pre_approach",
            {"X": x_ch_park, "Y": curr_q["Y"], "Z": curr_q["Z"], "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id=ch_wheel_id,
        )
        _emit_seg(
            "pre_approach",
            {"X": x_ch_park, "Y": y_ax_ch, "Z": qz_ch_safe, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id=ch_wheel_id,
        )
        _emit_seg(
            "pre_approach",
            {"X": qx_ch_safe, "Y": y_ax_ch, "Z": qz_ch_safe, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id=ch_wheel_id,
        )
        _emit_seg(
            "pre_approach",
            {"X": qx_ch_safe, "Y": y_ax_ch, "Z": qz_ch_0, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id=ch_wheel_id,
        )
        c_floor = float(curr_q["C"]) + 2.0
        for f_idx, c_mod in enumerate(rec_c_cmds_mod, start=1):
            c_ch_mod = (90.0 + c_mod + dc_ch_twist + alpha1) % 360.0
            c_ch_start = _unwrap_above_floor(c_ch_mod, c_floor)
            c_ch_end = round(c_ch_start + dc_ch_sweep, 6)
            _emit_seg(
                "rotary_index",
                {"X": qx_ch_safe, "Y": y_ax_ch, "Z": qz_ch_0, "C": c_ch_start},
                is_rapid=True,
                spindle_on=True,
                flute_index=f_idx,
                active_wheel_id=ch_wheel_id,
            )
            _emit_seg(
                "plunge_approach",
                {"X": qx_ch_pre, "Y": y_ax_ch, "Z": qz_ch_0, "C": c_ch_start},
                is_rapid=False,
                spindle_on=True,
                lin_speed_s=v_cut_s,
                flute_index=f_idx,
                active_wheel_id=ch_wheel_id,
            )
            _emit_seg(
                "plunge_approach",
                {"X": qx_ch_0, "Y": y_ax_ch, "Z": qz_ch_0, "C": c_ch_start},
                is_rapid=False,
                spindle_on=True,
                lin_speed_s=v_plunge_s,
                flute_index=f_idx,
                active_wheel_id=ch_wheel_id,
            )
            n_ch_blk = max(1, int(math.ceil(dc_ch_sweep / float(cfg.max_helical_block_c_deg))))
            for b_i in range(1, n_ch_blk + 1):
                u_c = float(b_i) / float(n_ch_blk)
                _emit_seg(
                    "corner_chamfer_pass",
                    {
                        "X": round(qx_ch_0 + u_c * (qx_ch_1 - qx_ch_0), 6),
                        "Y": y_ax_ch,
                        "Z": round(qz_ch_0 + u_c * (qz_ch_1 - qz_ch_0), 6),
                        "C": round(c_ch_start + u_c * dc_ch_sweep, 6),
                    },
                    is_rapid=False,
                    spindle_on=True,
                    lin_speed_s=v_cut_s,
                    flute_index=f_idx,
                    facet_kind="corner_chamfer",
                    pass_index=1,
                    active_wheel_id=ch_wheel_id,
                    helical_coupled=True,
                )
            _emit_seg(
                "retract",
                {"X": qx_ch_pre, "Y": y_ax_ch, "Z": qz_ch_0, "C": c_ch_end},
                is_rapid=False,
                spindle_on=True,
                lin_speed_s=v_cut_s,
                flute_index=f_idx,
                active_wheel_id=ch_wheel_id,
            )
            _emit_seg(
                "retract",
                {"X": qx_ch_safe, "Y": y_ax_ch, "Z": qz_ch_0, "C": c_ch_end},
                is_rapid=True,
                spindle_on=True,
                flute_index=f_idx,
                active_wheel_id=ch_wheel_id,
            )
            c_floor = c_ch_end + 1.0
        _emit_seg(
            "retract",
            {"X": qx_ch_safe, "Y": y_ax_ch, "Z": qz_ch_safe, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id=ch_wheel_id,
        )
        _emit_seg(
            "retract",
            {"X": x_ch_park, "Y": y_ax_ch, "Z": qz_ch_safe, "C": curr_q["C"]},
            is_rapid=True,
            spindle_on=True,
            active_wheel_id=ch_wheel_id,
        )
        chamfer_line_end = len(nc_lines)

    # Return to safe Load Pose with spindle OFF (lift Z first if above home X, then retract X/Y/Z)
    if float(curr_q["X"]) > float(home["X"]) + 5.0:
        _emit_seg(
            "retract",
            {
                "X": float(home["X"]),
                "Y": curr_q["Y"],
                "Z": max(float(curr_q["Z"]), float(home["Z"])),
                "C": curr_q["C"],
            },
            is_rapid=True,
            spindle_on=False,
        )
    _emit_seg(
        "return_home",
        {"X": float(home["X"]), "Y": float(home["Y"]), "Z": float(home["Z"]), "C": curr_q["C"]},
        is_rapid=True,
        spindle_on=False,
    )
    nc_lines.append("M30")
    gcode_text = "\n".join(nc_lines) + "\n"

    has_helical_segs = any(s.motion_domain == "xyz_c_helical" for s in segments)
    total_time_s = round(sum(s.segment_time_s for s in segments), 9)
    motion_plan = Smc606MotionPlan(
        machine_id=eff_manifest.machine_id,
        controller_family="SMC604-BAS",
        program_name=resolved_prog_name,
        allow_live_hardware=False,
        latch_mode="dual_station_in20_in21",
        feed_metric_policy=(
            "helical_contact_arc_mm_pvt" if has_helical_segs else "per_domain_no_mixed_mm_deg"
        ),
        c0_datum_deg=probe_res.c0_datum_deg,
        unwrapped_flute_c_deg=prim_c_list,
        axis_limits=axis_limits,
        total_segments=len(segments),
        total_cycle_time_s=total_time_s,
        segments=segments,
    )

    # 6. Run closed-loop Grinder Certification Gate against exact worn dual-wheel & pre-fluted blank
    ef_u_max = round(w1 + 0.88 * w2, 4)
    base_targets = (
        targets.model_copy(deep=True)
        if targets is not None
        else CertificationTargets.from_tool_recipe(eff_recipe)
    )
    target_updates: Dict[str, Any] = {
        "check_endface_metrology": do_endface,
        "check_radial_metrology": do_helical_od,
        "check_od_relief_on_radial_slice": do_helical_od,
        "check_flute_gullet_metrology": False,
        "trailing_relief_sign": -1,
    }
    if do_endface:
        target_updates["endface_flute_c_deg"] = prim_c_list
        target_updates["endface_u_max_mm"] = ef_u_max
        target_updates["slice_radius_mm"] = r_slice
        target_updates["reference_tip_z_mm"] = round(measured_stickout, 6)
        if not explicit_land_target:
            target_updates["target_land_width_mm"] = w1
            target_updates["min_land_width_mm"] = round(
                min(float(base_targets.min_land_width_mm), 0.50 * w1), 4
            )
        if do_chamfer:
            target_updates["min_land_width_mm"] = round(
                min(float(target_updates.get("min_land_width_mm", base_targets.min_land_width_mm)), 0.45 * w1), 4
            )
    if do_helical_od:
        target_updates["radial_workhead_top_azimuth_deg"] = 180.0
        target_updates["radial_z_start_mm"] = z_hel_start
        target_updates["radial_z_slices_mm"] = (
            list(targets.radial_z_slices_mm)
            if (targets is not None and targets.radial_z_slices_mm)
            else radial_z_slices
        )
        target_updates["radial_helix_angle_deg"] = -helix_deg
        target_updates["radial_flute_c_at_z_start_deg"] = radial_flute_c_at_start
        target_updates["target_od_primary_clearance_deg"] = alpha1_od
        target_updates["target_od_secondary_clearance_deg"] = alpha2_od
        target_updates["target_od_land_width_mm"] = w1_od
        target_updates["min_od_land_width_mm"] = round(
            min(float(base_targets.min_od_land_width_mm), 0.55 * w1_od), 4
        )
    resolved_targets = base_targets.model_copy(update=target_updates)

    cert_rep, stl_bytes, cert_md, _frames, _plugin = run_grinder_cam_certification(
        gcode_text,
        eff_manifest,
        machine_dir=base_dir,
        program_name=resolved_prog_name,
        tool_recipe=eff_recipe,
        targets=resolved_targets,
        datum_mode="raw_wcs",
        max_steps_per_block=max_steps_per_block,
        output_dir=output_dir,
        initial_workpiece_solid=initial_wp_solid,
    )

    def _sum_removed_between(line_a: int, line_b: int) -> float:
        if line_a < 0 or line_b < line_a:
            return 0.0
        return round(
            sum(
                float(f.process_output.removed_volume_mm3)
                for f in _frames
                if f.process_output is not None
                and f.source_line is not None
                and line_a <= int(f.source_line) <= line_b
            ),
            6,
        )

    faceoff_removed_vol = _sum_removed_between(faceoff_line_start, faceoff_line_end)
    gash_removed_vol = _sum_removed_between(gash_line_start, gash_line_end)
    od_removed_vol = _sum_removed_between(od_line_start, od_line_end)
    chamfer_removed_vol = _sum_removed_between(chamfer_line_start, chamfer_line_end)

    return MrAe20DualWheelSynthesisResult(
        gcode_text=gcode_text,
        motion_plan=motion_plan,
        probing=probe_res,
        certification=cert_rep,
        certification_markdown=cert_md,
        stl_bytes=stl_bytes,
        effective_manifest=eff_manifest,
        initial_workpiece_solid=initial_wp_solid,
        frames=_frames,
        plugin=_plugin,
        params=cfg,
        tool_recipe=eff_recipe,
        resolved_targets=resolved_targets,
        wheel1_effective_radius_mm=round(r_eff1, 6),
        wheel2_effective_radius_mm=round(r_eff2, 6),
        wheel2_width_mm=round(w_w2, 6),
        z_wheel_primary_world_mm=round(z_wheel_1, 6),
        z_wheel_secondary_world_mm=round(z_wheel_2, 6),
        z_axis_primary_mm=round(z_axis_prim, 6),
        z_axis_secondary_mm=round(z_axis_sec, 6),
        x_axis_primary_finish_mm=round(x_axis_prim_fin, 6),
        x_axis_secondary_finish_mm=round(x_axis_sec_fin, 6),
        min_y_inner_edge_mm=round(min_y_inner_edge, 6),
        used_y_step_traverse=used_y_step,
        gash_removed_volume_mm3=gash_removed_vol,
        faceoff_removed_volume_mm3=faceoff_removed_vol,
        secondary_land_span_mm=round(w2, 6),
        cycle_mode=cfg.cycle_mode,
        wheel1_spacer_clearance_mm=wheel1_spacer_clearance_mm,
        od_removed_volume_mm3=od_removed_vol,
        chamfer_removed_volume_mm3=chamfer_removed_vol,
        dressing_calibration_result=cal_res,
    )


def run_mr_ae20_dualwheel_sil(
    synthesis_result: MrAe20DualWheelSynthesisResult,
    *,
    host: str = "127.0.0.1",
    allow_live_hardware: bool = False,
    machine_dir: Optional[Union[str, Path]] = None,
) -> Smc606SilVerificationReport:
    """Execute synthesized `MR-AE20` dual-wheel plan through loopback SoftPLC `127.0.0.1` SIL."""
    return run_smc606_closed_loop_sil(
        synthesis_result.motion_plan,
        synthesis_result.effective_manifest,
        tool_recipe=synthesis_result.tool_recipe,
        targets=synthesis_result.resolved_targets,
        host=host,
        allow_live_hardware=allow_live_hardware,
        machine_dir=machine_dir,
        initial_workpiece_solid=synthesis_result.initial_workpiece_solid,
    )
