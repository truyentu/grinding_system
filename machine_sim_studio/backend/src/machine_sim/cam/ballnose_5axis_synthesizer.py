"""Parametric 5-Axis Ball-Nose & Corner-Radius (`Toroidal`) Swept-Envelope CAM Synthesizer (M14.1).

Synthesizes collision-free, gouge-free, simultaneous 5-axis `XYZ+B+C` grinding cycles for:
- **Ball-Nose (`ball_nose`):** Primary/Secondary Relief + 5-axis Ball Gash + `C1`-joined Peripheral
  Helical OD (`R_ball = D_eff / 2 = 2..10 mm`, `Ø4–20 mm`).
- **Corner-Radius / Toroidal (`corner_radius`):** Complete Regrind joining Flat End-Face +
  Toroidal Corner Arc (`R_corner = 0.5..4.0 mm`) + `C1`-joined Peripheral Helical OD.
- **Safe 4-Axis Degenerate Corner-Chamfer (`corner_chamfer`):** Bevel corner chamfer + End-Face +
  Helical OD on 4-axis grinders (`mr_ae20_4axis_grinder`), while explicitly rejecting full spherical
  or toroidal interpolation on machines lacking rotary axis `B`.

Core Industrial Guarantees:
1. Constant-lead monotonic unwrapped `C(z)` law (`+358°` stays `+358°`, never `-2°`) with exact
   `C1` tangent & joint-derivative continuity across `z = z_center` (`blend gouge = 0`).
2. Non-nicking 5-axis ball/corner gash (`tan(theta_gash) <= 0.55 * tan(min_pitch/2) * sin(gamma)`)
   clearing the cylindrical blank corner while protecting adjacent flutes and center chisel (`center gouge = 0`).
3. Closed-loop 3D `manifold3d` calibration on both helical cylinder and `γ = 45°` normal plane across
   wear-compensated `1A1`, `11V9`, `12V9` wheels (`allow_live_hardware=False` hard-locked).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator

from machine_sim.cam.endface_synthesizer import (
    ControllerFamily,
    EndfaceCamParams,
    SegmentPhase,
    Smc606MotionPlan,
    Smc606MotionSegment,
    _bounded_limits_map,
    _build_multipass_schedule,
    _clamp_within_limits,
    _extract_exact_4axis_wheel_contact_local,
    _infer_4axis_workhead_ref_azimuth_deg,
    _solve_collision_free_setter_probe,
    _solve_xyz_for_contact,
    compute_helical_t_profile_timing,
    compute_swept_5axis_t_profile_timing,
    compute_t_profile_timing,
    default_axis_limits_for_manifest,
    unwrap_flute_c_angles_deg,
)
from machine_sim.cam.helical_flute_synthesizer import (
    HelicalRegrindParams,
    _calibrate_helical_od_facets,
    _min_adjacent_flute_pitch_deg,
    _outer_rim_point_on_polygon,
    compute_helical_delta_c_deg,
    synthesize_helical_regrind_cam,
)
from machine_sim.certification.grinder_cert_gate import (
    CertificationTargets,
    GrinderCertificationReport,
    run_grinder_cam_certification,
)
from machine_sim.certification.workspace_catalog import (
    DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
    GrinderToolRecipe,
    GrinderWheelRecipe,
    load_workspace_wheel_recipes,
    wheel_recipe_to_tool_definition,
)
from machine_sim.core.collision_engine import CollisionEngine
from machine_sim.core.geometry_builder import (
    LinkSolid,
    build_link_solid,
    build_workpiece_blank_solid,
)
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import GeometrySpec, MachineManifest
from machine_sim.core.virtual_sensors import VirtualSensorEngine
from machine_sim.drivers.trajectory_player import (
    WORKPIECE_ID,
    FrameRecord,
    home_axes_for_manifest,
)
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin
from machine_sim.tooling.tool_library import build_tool_link_solid, tool_to_geometry_spec

BallNoseCycleMode = Literal["ball_nose", "corner_radius", "corner_chamfer"]


class BallNoseCamParams(BaseModel):
    """Process & geometric parameters for 5-axis Ball-Nose, Toroidal & 4-axis Corner-Chamfer CAM."""

    model_config = ConfigDict(extra="ignore")

    cycle_mode: BallNoseCycleMode = "ball_nose"
    corner_radius_mm: Optional[float] = Field(default=None)
    chamfer_width_mm: float = Field(default=0.75, ge=0.15, le=3.5)
    chamfer_angle_deg: float = Field(default=45.0, ge=15.0, le=75.0)
    flute_length_mm: Optional[float] = Field(default=None, gt=2.0, le=80.0)
    rough_stock_mm: float = Field(default=0.08, ge=0.0, le=2.0)
    rough_passes: int = Field(default=1, ge=0, le=25)
    finish_passes: int = Field(default=1, ge=1, le=15)
    spark_out_passes: int = Field(default=1, ge=0, le=10)
    cut_feed_mm_min: float = Field(default=240.0, gt=1.0, le=10000.0)
    plunge_feed_mm_min: float = Field(default=120.0, gt=1.0, le=5000.0)
    rapid_linear_mm_min: float = Field(default=3000.0, gt=10.0, le=30000.0)
    rotary_index_deg_s: float = Field(default=90.0, gt=1.0, le=720.0)
    probe_feed_mm_min: float = Field(default=60.0, gt=1.0, le=600.0)
    safe_retract_mm: float = Field(default=14.0, ge=2.0, le=80.0)
    tacc_s: float = Field(default=0.08, gt=0.0, le=5.0)
    tdec_s: float = Field(default=0.08, gt=0.0, le=5.0)
    include_ball_gash: bool = True
    include_setter_probe: bool = True
    nose_arc_segments: int = Field(default=12, ge=6, le=32)
    max_helical_block_c_deg: float = Field(default=7.5, ge=1.5, le=20.0)

    @model_validator(mode="after")
    def _validate_corner_radius_bounds(self) -> "BallNoseCamParams":
        if self.corner_radius_mm is not None:
            r_c = float(self.corner_radius_mm)
            if not math.isfinite(r_c) or r_c < 0.5 or r_c > 4.0:
                raise ValueError(
                    f"corner_radius_mm must lie in [0.5, 4.0] mm, got {self.corner_radius_mm}"
                )
        elif self.cycle_mode == "corner_radius":
            self.corner_radius_mm = 1.5
        return self


@dataclass
class BallNoseCamSynthesisResult:
    """Bundled output of `synthesize_ballnose_5axis_cam`."""

    gcode_text: str
    smc606_plan: Smc606MotionPlan
    params: BallNoseCamParams
    certification_report: GrinderCertificationReport
    stl_bytes: bytes
    markdown_report: str
    frames: List[FrameRecord]
    plugin: GrindingSubtractivePlugin


@dataclass(frozen=True)
class _NoseFacetLaw:
    facet_kind: Literal["primary", "secondary", "gash"]
    alpha_od_deg: float
    alpha_tip_deg: float
    u_od_mm: float
    d_od_mm: float
    d_tip_mm: float
    b_od_deg: float
    b_tip_deg: float
    gamma_end_deg: float
    gamma_start_deg: float = 90.0


def _solve_5axis_station_pose(
    solver: KinematicTreeSolver,
    wheel_solid: LinkSolid,
    *,
    z_front: float,
    r_front_outer: float,
    e_r_top: np.ndarray,
    e_th_top: np.ndarray,
    e_z_wh: np.ndarray,
    r_tool: float,
    r_cur: float,
    z_cur: float,
    gamma_rad: float,
    alpha_signed_deg: float,
    u_mm: float,
    d_mm: float,
    b_deg: float,
    c_deg: float,
    helix_deg: float,
    c_joint_sign: float,
    bounds_map: Mapping[str, Tuple[float, float]],
) -> Dict[str, float]:
    """Solve exact 5-axis `(X, Y, Z, B, C)` contact pose on cylindrical/spherical/toroidal edge."""
    sg = math.sin(gamma_rad)
    cg = math.cos(gamma_rad)
    v_wh = sg * e_r_top + cg * e_z_wh
    t_merid_wh = -cg * e_r_top + sg * e_z_wh

    a_rad = math.radians(alpha_signed_deg)
    b_hel_rad = math.radians(helix_deg)
    kappa = (
        float(c_joint_sign)
        * (r_cur / max(0.25, r_tool))
        * math.tan(a_rad)
        * math.tan(b_hel_rad)
        * sg
    )
    n_flank_wh = v_wh + math.tan(a_rad) * e_th_top + kappa * t_merid_wh

    st_b = solver.solve(
        {"X": 0.0, "Y": 0.0, "Z": 0.0, "B": float(b_deg), "C": 0.0},
        enforce_limits=False,
    )
    r_wh = st_b.mount_poses["workpiece"][:3, :3]
    r_wl = st_b.link_poses["grinding_wheel"][:3, :3]
    mat_wh_wl = r_wh.T @ r_wl
    n_wl = mat_wh_wl.T @ n_flank_wh
    psi = math.atan2(-float(n_wl[1]), -float(n_wl[0]))
    vs_local = _outer_rim_point_on_polygon(wheel_solid, z_front, r_front_outer, psi)

    p_edge_wh = r_cur * e_r_top + z_cur * e_z_wh
    p_target_wh = p_edge_wh + float(u_mm) * e_th_top - float(d_mm) * v_wh

    qx, qy, qz = _solve_xyz_for_contact(
        solver,
        {"B": float(b_deg), "C": 0.0},
        vs_local,
        p_target_wh,
    )
    return {
        "X": _clamp_within_limits(qx, bounds_map.get("X"), margin=0.5),
        "Y": _clamp_within_limits(qy, bounds_map.get("Y"), margin=0.5),
        "Z": _clamp_within_limits(qz, bounds_map.get("Z"), margin=0.5),
        "B": _clamp_within_limits(float(b_deg), bounds_map.get("B"), margin=0.5),
        "C": round(float(c_deg), 5),
    }


def _calibrate_nose_facet_laws(
    solver: KinematicTreeSolver,
    wheel_solid: LinkSolid,
    wheel_spec: Optional[GeometrySpec],
    *,
    z_front: float,
    r_front_outer: float,
    phi_top_deg: float,
    e_r_top: np.ndarray,
    e_th_top: np.ndarray,
    e_z_wh: np.ndarray,
    d_eff: float,
    stickout_mm: float,
    r_nose: float,
    z_hel_start: float,
    z_center: float,
    helix_deg: float,
    c_joint_sign: float,
    min_pitch_deg: float,
    a1_od: float,
    a2_od: float,
    d1_od: float,
    d2_od: float,
    b_od_deg: float,
    target_primary_deg: float,
    target_secondary_deg: Optional[float],
    target_land_mm: float,
    include_ball_gash: bool,
    nose_arc_segments: int,
    bounds_map: Mapping[str, Tuple[float, float]],
) -> List[_NoseFacetLaw]:
    """Calibrate 5-axis nose primary & secondary facet laws on a 3D nose+helix reference blank."""
    r_tool = 0.5 * d_eff
    r_flat = max(0.0, r_tool - r_nose)
    has_sec = target_secondary_deg is not None and float(target_secondary_deg) > target_primary_deg + 0.3
    s_tgt = float(target_secondary_deg) if has_sec and target_secondary_deg is not None else target_primary_deg

    a1_tip = float(target_primary_deg)
    a2_tip = float(s_tgt)
    d1_tip = float(d1_od)
    d2_tip = float(d1_tip + target_land_mm * math.tan(math.radians(target_primary_deg)))

    is_lh_ball = r_flat <= 1e-4 and helix_deg < -1e-4
    is_tight_pitch_ball = r_flat <= 1e-4 and min_pitch_deg < 76.0
    gam_prim_end = (
        6.0
        if r_flat > 1e-4
        else (11.5 if is_lh_ball else (14.5 if is_tight_pitch_ball else 8.0))
    )
    gam_sec_end = (
        6.0
        if r_flat > 1e-4
        else (17.5 if is_lh_ball else (22.0 if is_tight_pitch_ball else 14.0))
    )
    gam_gash_end = (
        15.0
        if r_flat > 1e-4
        else (22.0 if is_lh_ball else (29.0 if is_tight_pitch_ball else 16.0))
    )
    gam_gash_start = 78.0 if is_lh_ball else 90.0

    z_cal_start = max(z_hel_start, z_center - min(4.0, max(2.0, 0.6 * (z_center - z_hel_start))))
    n_cyl_cal = 3
    n_arc_cal = max(8, int(nose_arc_segments))

    def _tip_b_pair(a1_t_val: float, a2_t_val: float) -> Tuple[float, float]:
        if r_flat > 1e-4:
            b1_v = max(b_od_deg + 2.5, min(14.0, float(a1_t_val)))
            b2_v = max(b1_v + 2.0, min(19.5, float(a2_t_val)))
            if helix_deg < -1e-4 and b_od_deg >= 1.0:
                b1_v = max(14.0, b1_v)
                b2_v = max(20.0, b2_v)
        elif d_eff <= 6.5:
            b1_v = max(b_od_deg + 3.2, 3.5)
            b2_v = max(b_od_deg + 5.0, 5.4)
        elif b_od_deg < 1.0:
            if is_lh_ball:
                b1_v = 8.0
                b2_v = 13.5
            else:
                b1_v = max(b_od_deg + 3.2, 3.5)
                b2_v = max(b_od_deg + 5.0, 5.4)
        elif is_lh_ball:
            b1_v = max(17.5, min(20.5, float(a1_t_val) + 8.5))
            b2_v = max(b1_v + 5.5, min(26.5, float(a2_t_val) + 5.0))
        else:
            b1_v = max(b_od_deg + 1.5, min(11.5, float(a1_t_val)))
            b2_v = max(b_od_deg + 3.0, min(14.5, 0.68 * float(a2_t_val)))
        return b1_v, b2_v

    def _build_gash_law(a1_t_val: float, a2_t_val: float, d2_t_val: float) -> _NoseFacetLaw:
        _, b2_v = _tip_b_pair(a1_t_val, a2_t_val)
        if min_pitch_deg >= 135.0:
            u_g = max(target_land_mm + 0.95, 2.25 * target_land_mm)
            a_g = min(34.0, max(28.0, s_tgt + 9.0))
        elif d_eff <= 6.5:
            u_g = max(target_land_mm + 0.58, 2.15 * target_land_mm)
            a_g = min(24.0, max(16.0, s_tgt + 0.3))
        elif is_lh_ball:
            u_g = max(target_land_mm + 0.90, 2.25 * target_land_mm)
            a_g = min(27.0, max(21.0, s_tgt + 5.0))
        else:
            u_g = max(target_land_mm + 0.40, 1.75 * target_land_mm)
            a_g = min(27.0, max(21.0, s_tgt + 5.0))
        safe_chord_coef = (
            0.30
            if is_tight_pitch_ball
            else (0.50 if (d_eff <= 6.5 or is_lh_ball) else 0.46)
        )
        max_safe_u = safe_chord_coef * r_tool * math.sin(
            math.radians(min(90.0, min_pitch_deg))
        )
        u_g = min(max(target_land_mm + (0.22 if is_tight_pitch_ball else 0.32), max_safe_u), u_g)
        ref_a2_od = max(s_tgt, a2_od) if d_eff <= 6.5 else a2_od
        ref_a2_tip = max(s_tgt, a2_t_val) if d_eff <= 6.5 else a2_t_val
        d_g_od = d2_od + (u_g - target_land_mm) * math.tan(math.radians(ref_a2_od))
        d_g_tip = d2_t_val + (u_g - target_land_mm) * math.tan(math.radians(ref_a2_tip))
        if r_flat > 1e-4:
            bg_tip = max(b2_v + 1.0, min(21.5, a_g))
        elif d_eff <= 6.5:
            bg_tip = max(b2_v + 0.8, 6.2)
        elif b_od_deg < 1.0:
            bg_tip = 15.0 if is_lh_ball else max(b2_v + 0.8, 6.2)
        elif is_lh_ball:
            bg_tip = max(b2_v + 2.5, min(29.0, a_g + 3.0))
        else:
            bg_tip = max(11.0, min(15.0, 0.62 * a_g))
        return _NoseFacetLaw(
            facet_kind="gash",
            alpha_od_deg=a_g,
            alpha_tip_deg=a_g,
            u_od_mm=u_g,
            d_od_mm=d_g_od,
            d_tip_mm=d_g_tip,
            b_od_deg=b_od_deg,
            b_tip_deg=bg_tip,
            gamma_end_deg=gam_gash_end,
            gamma_start_deg=gam_gash_start,
        )

    def _eval_nose_trial(
        a1_t: float,
        a2_t: float,
        d2_t: float,
    ) -> Dict[str, object]:
        plug = GrindingSubtractivePlugin(wheel_solid.manifold, wheel_spec=wheel_spec)
        plug.initialize_workpiece(
            {
                "diameter_mm": d_eff,
                "length_mm": stickout_mm,
                "stickout_mm": stickout_mm,
            }
        )

        def _append_q_interp(poses: List[np.ndarray], qa: Mapping[str, float], qb: Mapping[str, float]) -> None:
            lin_d = math.hypot(
                float(qb["X"]) - float(qa["X"]),
                float(qb["Y"]) - float(qa["Y"]),
                float(qb["Z"]) - float(qa["Z"]),
            )
            rot_d = max(abs(float(qb["B"]) - float(qa["B"])), abs(float(qb["C"]) - float(qa["C"])))
            n_sub = max(1, min(4, int(math.ceil(max(lin_d / 1.2, rot_d / 4.0)))))
            if not poses:
                poses.append(solver.solve(qa, enforce_limits=False).work_to_tool)
            for si in range(1, n_sub + 1):
                tf = float(si) / float(n_sub)
                qm = {k: float(qa[k]) + tf * (float(qb[k]) - float(qa[k])) for k in qa}
                poses.append(solver.solve(qm, enforce_limits=False).work_to_tool)

        # Simulate adjacent preceding flute (-min_pitch_deg) + active flute (0 deg) so blank corner is realistically cleared!
        b1_cur, b2_cur = _tip_b_pair(a1_t, a2_t)
        laws_try: List[_NoseFacetLaw] = [
            _NoseFacetLaw(
                facet_kind="primary",
                alpha_od_deg=a1_od,
                alpha_tip_deg=a1_t,
                u_od_mm=0.0,
                d_od_mm=d1_od,
                d_tip_mm=d1_tip,
                b_od_deg=b_od_deg,
                b_tip_deg=b1_cur,
                gamma_end_deg=gam_prim_end,
            )
        ]
        if has_sec:
            laws_try.append(
                _NoseFacetLaw(
                    facet_kind="secondary",
                    alpha_od_deg=a2_od,
                    alpha_tip_deg=a2_t,
                    u_od_mm=target_land_mm,
                    d_od_mm=d2_od,
                    d_tip_mm=d2_t,
                    b_od_deg=b_od_deg,
                    b_tip_deg=b2_cur,
                    gamma_end_deg=gam_sec_end,
                )
            )
        if include_ball_gash:
            laws_try.append(_build_gash_law(a1_t, a2_t, d2_t))

        c_offsets = (
            [-min_pitch_deg, 0.0, min_pitch_deg] if min_pitch_deg < 350.0 else [0.0]
        )
        for c_base_off in c_offsets:
            for law in laws_try:
                if abs(c_base_off) > 1e-6 and law.facet_kind == "primary" and (not is_lh_ball):
                    continue
                f_poses: List[np.ndarray] = []
                q_prev_f: Optional[Dict[str, float]] = None
                if law.facet_kind != "gash":
                    for i_c in range(n_cyl_cal + 1):
                        zv = z_cal_start + (z_center - z_cal_start) * (float(i_c) / float(n_cyl_cal))
                        cv = c_base_off + compute_helical_delta_c_deg(zv - z_hel_start, helix_deg, d_eff)
                        qf = _solve_5axis_station_pose(
                            solver,
                            wheel_solid,
                            z_front=z_front,
                            r_front_outer=r_front_outer,
                            e_r_top=e_r_top,
                            e_th_top=e_th_top,
                            e_z_wh=e_z_wh,
                            r_tool=r_tool,
                            r_cur=r_tool,
                            z_cur=zv,
                            gamma_rad=0.5 * math.pi,
                            alpha_signed_deg=law.alpha_od_deg,
                            u_mm=law.u_od_mm,
                            d_mm=law.d_od_mm,
                            b_deg=law.b_od_deg,
                            c_deg=cv,
                            helix_deg=helix_deg,
                            c_joint_sign=c_joint_sign,
                            bounds_map=bounds_map,
                        )
                        if q_prev_f is not None:
                            _append_q_interp(f_poses, q_prev_f, qf)
                        q_prev_f = qf

                start_a = 0 if law.facet_kind == "gash" else 1
                g_start = float(law.gamma_start_deg)
                for i_a in range(start_a, n_arc_cal + 1):
                    gam_d = g_start - (g_start - law.gamma_end_deg) * (float(i_a) / float(n_arc_cal))
                    gam_r = math.radians(gam_d)
                    rv = r_flat + r_nose * math.sin(gam_r)
                    zv = z_center + r_nose * math.cos(gam_r)
                    cv = c_base_off + compute_helical_delta_c_deg(zv - z_hel_start, helix_deg, d_eff)
                    sb = math.cos(gam_r) ** 2
                    ac_cur = law.alpha_od_deg + (law.alpha_tip_deg - law.alpha_od_deg) * sb
                    bv_cur = law.b_od_deg + (law.b_tip_deg - law.b_od_deg) * sb
                    u_cur = law.u_od_mm
                    d_cur = law.d_od_mm + (law.d_tip_mm - law.d_od_mm) * sb
                    if law.facet_kind in ("secondary", "gash") and u_cur > 1e-6:
                        if is_lh_ball:
                            cap_frac = 0.28 if law.facet_kind == "secondary" else 0.38
                        elif is_tight_pitch_ball:
                            cap_frac = 0.22 if law.facet_kind == "secondary" else 0.28
                        else:
                            cap_frac = 0.36 if law.facet_kind == "secondary" else 0.52
                        max_u_cap = cap_frac * rv * math.radians(min_pitch_deg)
                        if max_u_cap < u_cur:
                            scale_u = max(0.22 if is_lh_ball else 0.25, max_u_cap / u_cur)
                            u_cur = u_cur * scale_u
                            d_cur = d1_tip + (d_cur - d1_tip) * scale_u
                    qf = _solve_5axis_station_pose(
                        solver,
                        wheel_solid,
                        z_front=z_front,
                        r_front_outer=r_front_outer,
                        e_r_top=e_r_top,
                        e_th_top=e_th_top,
                        e_z_wh=e_z_wh,
                        r_tool=r_tool,
                        r_cur=rv,
                        z_cur=zv,
                        gamma_rad=gam_r,
                        alpha_signed_deg=ac_cur,
                        u_mm=u_cur,
                        d_mm=d_cur,
                        b_deg=bv_cur,
                        c_deg=cv,
                        helix_deg=helix_deg,
                        c_joint_sign=c_joint_sign,
                        bounds_map=bounds_map,
                    )
                    if q_prev_f is not None:
                        _append_q_interp(f_poses, q_prev_f, qf)
                    q_prev_f = qf

                plug.step_process_sequence(
                    f_poses,
                    {"spindle_on": True, "is_rapid": False, "defer_mesh_data": True},
                )

        c_blend_0 = compute_helical_delta_c_deg(z_center - z_hel_start, helix_deg, d_eff)
        phi_blend_0 = (phi_top_deg - c_joint_sign * c_blend_0) % 360.0
        return plug.inspect_ball_nose_metrology(
            {
                "flute_angle_deg": phi_blend_0,
                "z_ref_mm": z_center,
                "helix_angle_deg": helix_deg,
                "c_joint_sign": c_joint_sign,
                "nominal_diameter_mm": d_eff,
                "nose_radius_mm": r_nose,
                "reference_tip_z_mm": stickout_mm,
                "meridian_angle_deg": 45.0,
                "min_land_width_mm": min(0.18, 0.45 * target_land_mm),
                "pitch_span_deg": min_pitch_deg,
            }
        )

    best_params = (a1_tip, a2_tip, d2_tip)
    best_cost = float("inf")
    for _ in range(7):
        met = _eval_nose_trial(a1_tip, a2_tip, d2_tip)
        mp = met.get("ball_primary_clearance_deg")
        ms = met.get("ball_secondary_clearance_deg")
        mw = float(met.get("ball_land_width_mm") or 0.0)
        ep = abs(float(mp) - target_primary_deg) if isinstance(mp, (int, float)) else 20.0
        es = (
            abs(float(ms) - s_tgt)
            if (has_sec and isinstance(ms, (int, float)))
            else (0.0 if not has_sec else 20.0)
        )
        ew = abs(mw - target_land_mm) * 5.0 if has_sec else 0.0
        cost = ep + es + ew + (40.0 if bool(met.get("undercut_detected", False)) else 0.0)
        if cost < best_cost:
            best_cost = cost
            best_params = (a1_tip, a2_tip, d2_tip)
        if ep <= 0.18 and es <= 0.28 and (not has_sec or abs(mw - target_land_mm) <= 0.03):
            break

        # Since s_blend(45 deg) == cos^2(45 deg) == 0.5, tip parameter sensitivity at gamma=45 deg is 0.5
        gain_tip = 1.60
        if isinstance(mp, (int, float)):
            a1_tip = max(2.5, min(48.0, a1_tip + gain_tip * (target_primary_deg - float(mp))))
        if has_sec and isinstance(ms, (int, float)):
            a2_tip = max(a1_tip + 3.0, min(64.0, a2_tip + gain_tip * (s_tgt - float(ms))))
        if has_sec and mw > 0.05:
            tan_diff = max(
                0.08,
                math.tan(math.radians(s_tgt)) - math.tan(math.radians(target_primary_deg)),
            )
            d2_tip = max(d1_tip + 0.015, d2_tip + gain_tip * (mw - target_land_mm) * tan_diff)

    a1_tip, a2_tip, d2_tip = best_params
    b1_final, b2_final = _tip_b_pair(a1_tip, a2_tip)
    out_laws = [
        _NoseFacetLaw(
            facet_kind="primary",
            alpha_od_deg=a1_od,
            alpha_tip_deg=a1_tip,
            u_od_mm=0.0,
            d_od_mm=d1_od,
            d_tip_mm=d1_tip,
            b_od_deg=b_od_deg,
            b_tip_deg=b1_final,
            gamma_end_deg=gam_prim_end,
        )
    ]
    if has_sec:
        out_laws.append(
            _NoseFacetLaw(
                facet_kind="secondary",
                alpha_od_deg=a2_od,
                alpha_tip_deg=a2_tip,
                u_od_mm=target_land_mm,
                d_od_mm=d2_od,
                d_tip_mm=d2_tip,
                b_od_deg=b_od_deg,
                b_tip_deg=b2_final,
                gamma_end_deg=gam_sec_end,
            )
        )
    if include_ball_gash:
        out_laws.append(_build_gash_law(a1_tip, a2_tip, d2_tip))
    return out_laws


def _synthesize_4axis_corner_chamfer_cam(
    manifest: MachineManifest,
    tool_recipe: GrinderToolRecipe,
    *,
    wheel_recipe: Optional[GrinderWheelRecipe],
    cfg: BallNoseCamParams,
    targets: Optional[CertificationTargets],
    base_dir: Path,
    resolved_prog_name: str,
    max_steps_per_block: int,
    output_dir: Optional[Union[str, Path]],
    wheel_library_dir: Path,
) -> BallNoseCamSynthesisResult:
    """Synthesize genuine parametric 4-axis/5-axis `XYZ+C` Corner-Chamfer + Complete Regrind CAM."""
    d_eff_raw = float(tool_recipe.effective_diameter_mm)
    if d_eff_raw < 4.0 - 1e-6 or d_eff_raw > 20.0 + 1e-6:
        raise ValueError(
            f"M14 corner_chamfer synthesizer supports tool diameters Ø4..20 mm, got Ø{d_eff_raw:.3f} mm"
        )
    r_tool = 0.5 * d_eff_raw
    w_ch = float(cfg.chamfer_width_mm)
    if w_ch >= r_tool - 0.35:
        raise ValueError(
            f"chamfer_width_mm ({w_ch:.3f} mm) must be < tool radius ({r_tool:.3f} mm) - 0.35 mm"
        )
    ch_deg = float(cfg.chamfer_angle_deg)
    ch_rad = math.radians(ch_deg)
    h_ch = w_ch * math.tan(ch_rad)

    eff_recipe = tool_recipe
    if cfg.flute_length_mm is not None:
        eff_recipe = eff_recipe.model_copy(update={"flute_length_mm": float(cfg.flute_length_mm)})

    stickout = float(eff_recipe.effective_stickout_mm)
    z_ch_start = stickout - h_ch
    z_hel_start_est = max(7.0, stickout - float(eff_recipe.flute_length_mm))
    if z_ch_start - z_hel_start_est < 4.0:
        z_hel_start_est = max(6.2, z_ch_start - 5.5)

    # 1. Generate base Complete Regrind (Probe + Helical OD + End-Face) with slice_radius inside flat inner land
    r_flat_inner = max(0.35, r_tool - w_ch)
    safe_slice_r = round(min(0.375 * d_eff_raw, max(0.28, 0.65 * r_flat_inner)), 5)
    hel_span_safe = max(2.0, z_ch_start - 0.4 - z_hel_start_est)
    safe_radial_z_slices = [
        round(z_hel_start_est + 0.30 * hel_span_safe, 4),
        round(z_hel_start_est + 0.52 * hel_span_safe, 4),
    ]
    base_t = (
        targets
        if targets is not None
        else CertificationTargets.from_tool_recipe(eff_recipe)
    )
    adj_targets = base_t.model_copy(
        update={
            "slice_radius_mm": safe_slice_r,
            "min_land_width_mm": round(
                min(float(base_t.min_land_width_mm), 0.42 * float(eff_recipe.primary_land_width_mm)),
                4,
            ),
            "radial_z_slices_mm": (
                list(targets.radial_z_slices_mm)
                if (targets is not None and targets.radial_z_slices_mm)
                else safe_radial_z_slices
            ),
        }
    )

    hel_params = HelicalRegrindParams(
        cycle_mode="complete_regrind",
        rough_stock_mm=cfg.rough_stock_mm,
        rough_passes=cfg.rough_passes,
        finish_passes=cfg.finish_passes,
        spark_out_passes=cfg.spark_out_passes,
        cut_feed_mm_min=cfg.cut_feed_mm_min,
        plunge_feed_mm_min=cfg.plunge_feed_mm_min,
        rapid_linear_mm_min=cfg.rapid_linear_mm_min,
        rotary_index_deg_s=cfg.rotary_index_deg_s,
        probe_feed_mm_min=cfg.probe_feed_mm_min,
        safe_retract_mm=cfg.safe_retract_mm,
        tacc_s=cfg.tacc_s,
        tdec_s=cfg.tdec_s,
        include_end_gash=cfg.include_ball_gash,
        include_gullet_pass=True,
        include_setter_probe=cfg.include_setter_probe,
        max_helical_block_c_deg=cfg.max_helical_block_c_deg,
    )

    hel_res = synthesize_helical_regrind_cam(
        manifest,
        eff_recipe,
        wheel_recipe=wheel_recipe,
        params=hel_params,
        targets=adj_targets,
        machine_dir=base_dir,
        program_name=resolved_prog_name,
        max_steps_per_block=max_steps_per_block,
        output_dir=None,
        wheel_library_dir=wheel_library_dir,
    )

    # 2. Synthesize & splice coordinated `XYZ+C` Corner-Chamfer Bevel Passes (`chamfer_width_mm` x `chamfer_angle_deg`)
    solids: Dict[str, LinkSolid] = {
        lk.id: build_link_solid(lk, base_dir=base_dir) for lk in manifest.links
    }
    if wheel_recipe is not None:
        w_def = wheel_recipe_to_tool_definition(wheel_recipe)
        solids["grinding_wheel"] = build_tool_link_solid(w_def)
    w_solid = solids["grinding_wheel"]

    solver = KinematicTreeSolver(manifest)
    bounds_map = _bounded_limits_map(manifest)
    axis_limits = default_axis_limits_for_manifest(manifest)
    has_b = "B" in manifest.axis_mapping
    b_ch_deg = 0.0
    q_ch_base = {ax: 0.0 for ax in manifest.axis_mapping}
    if has_b:
        q_ch_base["B"] = b_ch_deg

    st_ch0 = solver.solve(q_ch_base, enforce_limits=False)
    r_wh = st_ch0.mount_poses["workpiece"][:3, :3]
    t_wh = st_ch0.mount_poses["workpiece"][:3, 3]
    r_wl = st_ch0.link_poses["grinding_wheel"][:3, :3]
    t_wl = st_ch0.link_poses["grinding_wheel"][:3, 3]
    mat_wh_wl = r_wh.T @ r_wl

    jac_ch = np.zeros((3, 3), dtype=np.float64)
    g_ch0 = t_wl - t_wh
    for col_i, ax in enumerate(("X", "Y", "Z")):
        qp = dict(q_ch_base)
        qp[ax] = 1.0
        stp = solver.solve(qp, enforce_limits=False)
        jac_ch[:, col_i] = (
            stp.link_poses["grinding_wheel"][:3, 3] - stp.mount_poses["workpiece"][:3, 3]
        ) - g_ch0

    work_z_w = r_wh @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
    wheel_z_w = st_ch0.link_poses["grinding_wheel"][:3, 2]
    w_verts = w_solid.trimesh.vertices
    use_z_max = float(np.dot(wheel_z_w, -work_z_w)) >= 0.0
    z_front = float(np.max(w_verts[:, 2])) if use_z_max else float(np.min(w_verts[:, 2]))
    fb = w_verts[np.abs(w_verts[:, 2] - z_front) <= 0.05]
    if len(fb) == 0:
        fb = w_verts
    r_front_outer = float(np.max(np.hypot(fb[:, 0], fb[:, 1])))

    c_joint_sign = 1.0
    if "C" in manifest.axis_mapping:
        try:
            c_joint_sign = float(manifest.get_joint(manifest.axis_mapping["C"]).sign)
        except KeyError:
            c_joint_sign = 1.0

    phi_top_deg = float(hel_res.certification_report.targets.radial_workhead_top_azimuth_deg)
    # Contact at `phi_top_deg` (top of workpiece) using exact top-apex rim point `vs_apex`: along the
    # wheel chord (`e_th`) axial Z droop is identically 0, and radially inward (`dx_wl > 0`) the wheel
    # clears at cot(8 deg) = 7.11 > cot(15 deg) = 3.73, cutting exact 15..75 deg bevels with 0 crashes.
    phi_ch_deg = phi_top_deg
    pr_ch = math.radians(phi_ch_deg)
    e_r_top = np.array([math.cos(pr_ch), math.sin(pr_ch), 0.0], dtype=np.float64)
    e_th_top = np.array([-math.sin(pr_ch), math.cos(pr_ch), 0.0], dtype=np.float64)
    e_z_wh = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    delta_c_az_deg = 0.0

    z_hel_start = float(hel_res.certification_report.targets.radial_z_start_mm)
    c_hel_starts = list(hel_res.certification_report.targets.radial_flute_c_at_z_start_deg)
    helix_deg = float(eff_recipe.helix_angle_deg)
    min_pitch_deg = _min_adjacent_flute_pitch_deg(c_hel_starts)

    p_deg = float(adj_targets.target_primary_clearance_deg)
    s_deg_opt = adj_targets.target_secondary_clearance_deg
    s_deg_val = float(s_deg_opt) if s_deg_opt is not None else min(24.0, p_deg + 11.0)
    land_w = float(adj_targets.target_land_width_mm)

    n_wl_apex = mat_wh_wl.T @ e_r_top
    psi_apex = math.atan2(-float(n_wl_apex[1]), -float(n_wl_apex[0]))
    vs_apex = _outer_rim_point_on_polygon(w_solid, z_front, r_front_outer, psi_apex)

    def _solve_ch_xyz(vs_pt: np.ndarray, r_v: float, z_v: float, u_v: float, d_v: float) -> Tuple[float, float, float]:
        p_wh = (r_v - d_v) * e_r_top + u_v * e_th_top + z_v * e_z_wh
        sol = np.linalg.solve(jac_ch, (r_wh @ p_wh + t_wh) - (r_wl @ vs_pt + t_wl))
        return (
            _clamp_within_limits(float(sol[0]), bounds_map.get("X"), margin=0.5),
            _clamp_within_limits(float(sol[1]), bounds_map.get("Y"), margin=0.5),
            _clamp_within_limits(float(sol[2]), bounds_map.get("Z"), margin=0.5),
        )

    # Build primary + secondary + circumferential gullet chamfer passes using the exact side-apex rim point
    # (`u_v = 0` with rotary C relief indexing so fixed spindle vertical tilt causes zero axial Z droop).
    r_mid_ch = max(0.5, r_tool - 0.5 * w_ch)
    arc_pitch_mm = r_mid_ch * math.radians(min_pitch_deg)
    d2_ch = land_w * math.tan(math.radians(p_deg))
    ch_facets: List[Tuple[Literal["primary", "secondary", "gullet"], float, float, float, np.ndarray]] = [
        ("primary", p_deg, 0.0, 0.004, vs_apex),
    ]
    for fk_cand, frac_p in (("secondary", 0.20), ("gullet", 0.42), ("gullet", 0.62)):
        deg_u = frac_p * min_pitch_deg
        u_h = r_mid_ch * math.radians(deg_u)
        deg_clear = max(0.0, min(deg_u, min_pitch_deg - deg_u))
        d_chord_safe = 0.80 * r_mid_ch * (1.0 - math.cos(math.radians(deg_clear)))
        d_nom = 0.004 + min(u_h, land_w) * math.tan(math.radians(p_deg)) + max(0.0, u_h - land_w) * math.tan(math.radians(min(20.0, s_deg_val)))
        d_h = max(0.006, min(d_nom, d_chord_safe))
        ch_facets.append((fk_cand, s_deg_val, u_h, d_h, vs_apex))

    # Splice Phase 2C Corner-Chamfer G-code & motion segments cleanly right before spindle stop (`M5`)
    base_lines = hel_res.gcode_text.splitlines()
    m5_line_idx = next(
        (idx for idx in range(len(base_lines) - 1, -1, -1) if base_lines[idx].strip() == "M5"),
        len(base_lines) - 1,
    )
    prefix_lines = list(base_lines[:m5_line_idx])
    home = home_axes_for_manifest(manifest)
    x_home = float(home.get("X", -100.0))
    y_home = float(home.get("Y", 0.0))
    z_home = float(home.get("Z", 60.0))
    z_lift = _clamp_within_limits(max(z_home, 50.0), bounds_map.get("Z"), margin=1.0)

    # Identify segments prior to final return_home (where spindle turned off)
    kept_segs: List[Smc606MotionSegment] = []
    for sg in hel_res.smc606_plan.segments:
        if sg.phase == "return_home" or (not sg.spindle_on and sg.segment_index > 12):
            break
        kept_segs.append(sg)

    curr_axes: Dict[str, float] = (
        dict(kept_segs[-1].target_axes)
        if kept_segs
        else {ax: float(home.get(ax, 0.0)) for ax in manifest.axis_mapping}
    )
    new_lines: List[str] = list(prefix_lines)
    new_segs: List[Smc606MotionSegment] = list(kept_segs)
    spindle_state = True

    def _emit_ch_move(
        *,
        gcode_cmd: Literal["G0", "G1"],
        target_updates: Mapping[str, float],
        phase: SegmentPhase,
        feed_mm_min: Optional[float] = None,
        flute_index: Optional[int] = None,
        facet_kind: Optional[Literal["primary", "secondary", "gullet", "gash"]] = None,
        pass_index: Optional[int] = None,
        helical_coupled: bool = False,
    ) -> None:
        next_axes = dict(curr_axes)
        words = [gcode_cmd]
        for ax in manifest.axis_mapping:
            if ax in target_updates:
                val = round(float(target_updates[ax]), 5)
                next_axes[ax] = val
                words.append(f"{ax}{val:.4f}")
        if gcode_cmd == "G1" and feed_mm_min is not None:
            words.append(f"F{float(feed_mm_min):.1f}")
        deltas = {ax: round(next_axes[ax] - curr_axes[ax], 6) for ax in manifest.axis_mapping}
        if gcode_cmd == "G0" and not any(abs(v) > 1e-7 for v in deltas.values()):
            return
        new_lines.append(" ".join(words))
        line_no = len(new_lines)
        req_spd = (
            float(cfg.rapid_linear_mm_min) / 60.0
            if gcode_cmd == "G0"
            else float(feed_mm_min or cfg.cut_feed_mm_min) / 60.0
        )
        if helical_coupled and gcode_cmd == "G1":
            timing = compute_helical_t_profile_timing(
                deltas,
                effective_diameter_mm=d_eff_raw,
                requested_contact_speed_mm_s=req_spd,
                axis_limits=axis_limits,
                tacc_s=cfg.tacc_s,
                tdec_s=cfg.tdec_s,
            )
        else:
            timing = compute_t_profile_timing(
                deltas,
                requested_linear_speed_mm_s=req_spd,
                requested_rotary_speed_deg_s=float(cfg.rotary_index_deg_s),
                axis_limits=axis_limits,
                tacc_s=cfg.tacc_s,
                tdec_s=cfg.tdec_s,
            )
        new_segs.append(
            Smc606MotionSegment(
                segment_index=len(new_segs),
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
                arm_probe=False,
                latch_mode=None,
                gcode_line=line_no,
            )
        )
        curr_axes.update(next_axes)

    new_lines.append(
        f"(--- Phase 2C: Coordinated XYZ+C Corner-Chamfer Bevel w={w_ch:.3f}mm x {ch_deg:.1f}deg ---)"
    )
    if curr_axes["Z"] < z_lift - 1e-4:
        _emit_ch_move(gcode_cmd="G0", target_updates={"Z": z_lift}, phase="retract")
    if curr_axes["X"] > x_home + 5.0:
        _emit_ch_move(gcode_cmd="G0", target_updates={"X": x_home}, phase="retract")
    if has_b and abs(curr_axes.get("B", 0.0) - b_ch_deg) > 1e-7:
        _emit_ch_move(gcode_cmd="G0", target_updates={"B": b_ch_deg}, phase="rotary_index")

    ef_params_ch = EndfaceCamParams(
        rough_stock_mm=cfg.rough_stock_mm,
        rough_passes=cfg.rough_passes,
        finish_passes=cfg.finish_passes,
        spark_out_passes=cfg.spark_out_passes,
    )
    ch_pass_sched = _build_multipass_schedule(ef_params_ch)
    c_floor_ch = float(curr_axes.get("C", 0.0))
    c_ch_flutes: List[float] = []
    for c_s0 in c_hel_starts:
        cand_c = (
            c_s0
            + delta_c_az_deg
            + compute_helical_delta_c_deg(z_ch_start - z_hel_start, helix_deg, d_eff_raw)
        )
        prev_c = c_ch_flutes[-1] if c_ch_flutes else c_floor_ch
        while cand_c < prev_c - 1e-6:
            cand_c += 360.0
        c_ch_flutes.append(round(cand_c, 6))

    n_ch_steps = 6
    s_over = min(0.06, 0.12 * w_ch)
    for fl_idx, c_ch0 in enumerate(c_ch_flutes, start=1):
        for fk_ch, _a_ch, u_ch, d_ch, vs_ch in ch_facets:
            c_pass_0 = round(
                c_ch0 + c_joint_sign * math.degrees(u_ch / max(0.5, r_mid_ch)),
                6,
            )
            sub_sched_ch: Sequence[Tuple[SegmentPhase, float]] = (
                [("gullet_pass", 0.0)] if fk_ch == "gullet" else ch_pass_sched
            )
            for p_idx, (p_phase, backoff_mm) in enumerate(sub_sched_ch, start=1):
                d_eff_ch = d_ch - backoff_mm
                qx_r, qy_r, qz_r = _solve_ch_xyz(vs_ch, r_tool, z_ch_start, 0.0, -8.0)
                qx_0, qy_0, qz_0 = _solve_ch_xyz(vs_ch, r_tool, z_ch_start, 0.0, d_eff_ch)
                s_end = w_ch + s_over
                qx_out, qy_out, qz_out = _solve_ch_xyz(
                    vs_ch,
                    max(0.25, r_tool - s_end),
                    z_ch_start + s_end * math.tan(ch_rad),
                    0.0,
                    -10.0,
                )
                qz_ret = _clamp_within_limits(
                    max(z_lift, qz_r + float(cfg.safe_retract_mm)),
                    bounds_map.get("Z"),
                    margin=1.0,
                )
                if curr_axes["Z"] < qz_ret - 1e-4:
                    _emit_ch_move(
                        gcode_cmd="G0",
                        target_updates={"Z": qz_ret},
                        phase="retract",
                        flute_index=fl_idx,
                        facet_kind=fk_ch,
                        pass_index=p_idx,
                    )
                if abs(curr_axes.get("C", 0.0) - c_pass_0) > 1e-7:
                    _emit_ch_move(
                        gcode_cmd="G0",
                        target_updates={"C": c_pass_0},
                        phase="rotary_index",
                        flute_index=fl_idx,
                        facet_kind=fk_ch,
                        pass_index=p_idx,
                    )
                _emit_ch_move(
                    gcode_cmd="G0",
                    target_updates={"X": qx_r, "Y": qy_r},
                    phase="pre_approach",
                    flute_index=fl_idx,
                    facet_kind=fk_ch,
                    pass_index=p_idx,
                )
                _emit_ch_move(
                    gcode_cmd="G0",
                    target_updates={"Z": qz_r},
                    phase="pre_approach",
                    flute_index=fl_idx,
                    facet_kind=fk_ch,
                    pass_index=p_idx,
                )
                _emit_ch_move(
                    gcode_cmd="G1",
                    target_updates={"X": qx_0, "Y": qy_0, "Z": qz_0},
                    phase="plunge_approach",
                    feed_mm_min=cfg.plunge_feed_mm_min,
                    flute_index=fl_idx,
                    facet_kind=fk_ch,
                    pass_index=p_idx,
                )
                for st_i in range(1, n_ch_steps + 1):
                    s_cur = s_end * (float(st_i) / float(n_ch_steps))
                    r_cur = max(0.25, r_tool - s_cur)
                    z_cur = z_ch_start + s_cur * math.tan(ch_rad)
                    c_cur = c_pass_0 + compute_helical_delta_c_deg(
                        z_cur - z_ch_start, helix_deg, d_eff_raw
                    )
                    qx_k, qy_k, qz_k = _solve_ch_xyz(vs_ch, r_cur, z_cur, 0.0, d_eff_ch)
                    _emit_ch_move(
                        gcode_cmd="G1",
                        target_updates={"X": qx_k, "Y": qy_k, "Z": qz_k, "C": c_cur},
                        phase=p_phase,
                        feed_mm_min=cfg.cut_feed_mm_min,
                        flute_index=fl_idx,
                        facet_kind=fk_ch,
                        pass_index=p_idx,
                        helical_coupled=True,
                    )
                _emit_ch_move(
                    gcode_cmd="G0",
                    target_updates={"X": qx_out, "Y": qy_out, "Z": qz_out},
                    phase="retract",
                    flute_index=fl_idx,
                    facet_kind=fk_ch,
                    pass_index=p_idx,
                )
                _emit_ch_move(
                    gcode_cmd="G0",
                    target_updates={"Z": qz_ret},
                    phase="retract",
                    flute_index=fl_idx,
                    facet_kind=fk_ch,
                    pass_index=p_idx,
                )

    spindle_state = False
    new_lines.append("M5")
    if curr_axes["Z"] < z_home - 1e-6:
        _emit_ch_move(gcode_cmd="G0", target_updates={"Z": z_home}, phase="return_home")
    _emit_ch_move(
        gcode_cmd="G0",
        target_updates={"X": x_home, "Y": y_home, "Z": z_home},
        phase="return_home",
    )
    if has_b and abs(curr_axes.get("B", 0.0)) > 1e-7:
        _emit_ch_move(gcode_cmd="G0", target_updates={"B": 0.0}, phase="rotary_index")
    new_lines.append("M30")
    final_gcode = "\n".join(new_lines) + "\n"

    total_time_s = round(sum(s.segment_time_s for s in new_segs), 6)
    final_plan = hel_res.smc606_plan.model_copy(
        update={
            "total_segments": len(new_segs),
            "total_cycle_time_s": total_time_s,
            "segments": new_segs,
        }
    )

    cert_report, stl_bytes, md_text, cert_frames, cert_plugin = run_grinder_cam_certification(
        final_gcode,
        manifest,
        machine_dir=base_dir,
        program_name=resolved_prog_name,
        tool_recipe=hel_res.certification_report.tool_recipe,
        wheel_recipe=wheel_recipe,
        targets=hel_res.certification_report.targets,
        datum_mode="raw_wcs",
        max_steps_per_block=max_steps_per_block,
        output_dir=output_dir,
        wheel_library_dir=wheel_library_dir,
    )
    if output_dir is not None:
        out_p = Path(output_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        stem = Path(resolved_prog_name).stem or "program"
        (out_p / f"{stem}.nc").write_text(final_gcode, encoding="utf-8")
        (out_p / f"{stem}.smc606.json").write_text(
            final_plan.model_dump_json(indent=2),
            encoding="utf-8",
        )

    return BallNoseCamSynthesisResult(
        gcode_text=final_gcode,
        smc606_plan=final_plan,
        params=cfg,
        certification_report=cert_report,
        stl_bytes=stl_bytes,
        markdown_report=md_text,
        frames=cert_frames,
        plugin=cert_plugin,
    )


def synthesize_ballnose_5axis_cam(
    manifest: MachineManifest,
    tool_recipe: GrinderToolRecipe,
    *,
    wheel_recipe: Optional[GrinderWheelRecipe] = None,
    params: Optional[BallNoseCamParams] = None,
    targets: Optional[CertificationTargets] = None,
    machine_dir: Optional[Union[str, Path]] = None,
    program_name: Optional[str] = None,
    max_steps_per_block: int = 4,
    output_dir: Optional[Union[str, Path]] = None,
    wheel_library_dir: Path = DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
) -> BallNoseCamSynthesisResult:
    """Synthesize simultaneous 5-axis `XYZ+B+C` Ball-Nose / Toroidal CAM (or safe 4-axis Corner-Chamfer)."""
    if manifest.machine_category != "grinder" or not any(
        lk.id == "grinding_wheel" for lk in manifest.links
    ):
        raise ValueError(f"Machine '{manifest.machine_id}' is not a valid grinder manifest")

    cfg = params if params is not None else BallNoseCamParams()
    has_b = "B" in manifest.axis_mapping
    if (not has_b) and cfg.cycle_mode in ("ball_nose", "corner_radius"):
        raise ValueError(
            f"Machine '{manifest.machine_id}' lacks rotary axis 'B' required for 5-axis "
            f"'{cfg.cycle_mode}' swept-envelope interpolation; use a 5-axis XYZ+B+C grinder "
            f"or select cycle_mode='corner_chamfer'."
        )

    base_dir = (
        Path(machine_dir)
        if machine_dir is not None
        else (Path(__file__).resolve().parents[4] / "machines" / manifest.machine_id)
    )
    resolved_prog_name = (
        (program_name or "").strip()
        or f"m14_{cfg.cycle_mode}_{manifest.machine_id}_{tool_recipe.recipe_id}.nc"
    )

    if cfg.cycle_mode == "corner_chamfer":
        return _synthesize_4axis_corner_chamfer_cam(
            manifest,
            tool_recipe,
            wheel_recipe=wheel_recipe,
            cfg=cfg,
            targets=targets,
            base_dir=base_dir,
            resolved_prog_name=resolved_prog_name,
            max_steps_per_block=max_steps_per_block,
            output_dir=output_dir,
            wheel_library_dir=wheel_library_dir,
        )

    d_eff_raw = float(tool_recipe.effective_diameter_mm)
    if d_eff_raw < 4.0 - 1e-6 or d_eff_raw > 20.0 + 1e-6:
        raise ValueError(
            f"M14 5-axis ball/corner synthesizer supports tool diameters Ø4..20 mm, got Ø{d_eff_raw:.3f} mm"
        )

    r_tool = 0.5 * d_eff_raw
    if cfg.cycle_mode == "ball_nose":
        r_nose = r_tool
        r_flat = 0.0
    else:
        r_nose = float(cfg.corner_radius_mm if cfg.corner_radius_mm is not None else 1.5)
        if r_nose >= r_tool - 0.35:
            raise ValueError(
                f"corner_radius_mm ({r_nose:.3f} mm) must be < tool radius ({r_tool:.3f} mm) - 0.35 mm "
                f"for toroidal mode; use cycle_mode='ball_nose' for full R = D/2."
            )
        r_flat = r_tool - r_nose

    # 1. Build link solids & wear-compensated workspace wheel
    solids: Dict[str, LinkSolid] = {
        lk.id: build_link_solid(lk, base_dir=base_dir) for lk in manifest.links
    }
    effective_wheel_recipe = wheel_recipe
    if effective_wheel_recipe is None and Path(wheel_library_dir).is_dir():
        def_wv = solids["grinding_wheel"].trimesh.vertices
        def_r_all = float(np.max(np.hypot(def_wv[:, 0], def_wv[:, 1])))
        def_zf_hi = float(np.max(def_wv[:, 2]))
        def_zf_lo = float(np.min(def_wv[:, 2]))
        def_r_f_hi = float(
            np.max(np.hypot(def_wv[np.abs(def_wv[:, 2] - def_zf_hi) <= 0.05][:, 0], def_wv[np.abs(def_wv[:, 2] - def_zf_hi) <= 0.05][:, 1]))
        )
        def_r_f_lo = float(
            np.max(np.hypot(def_wv[np.abs(def_wv[:, 2] - def_zf_lo) <= 0.05][:, 0], def_wv[np.abs(def_wv[:, 2] - def_zf_lo) <= 0.05][:, 1]))
        )
        if min(def_r_f_hi, def_r_f_lo) < def_r_all - 0.5:
            ws_wheels = load_workspace_wheel_recipes(Path(wheel_library_dir))
            if ws_wheels:
                effective_wheel_recipe = next(
                    (w for w in ws_wheels if w.wheel_type.upper() == "12V9"),
                    ws_wheels[0],
                )

    wheel_spec: Optional[GeometrySpec] = manifest.get_link("grinding_wheel").geometry
    if effective_wheel_recipe is not None:
        w_def = wheel_recipe_to_tool_definition(effective_wheel_recipe)
        wheel_spec = tool_to_geometry_spec(w_def)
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
    controller_family: ControllerFamily = "SMC606-BAS"

    c_joint_sign = 1.0
    if "C" in manifest.axis_mapping:
        try:
            c_joint_sign = float(manifest.get_joint(manifest.axis_mapping["C"]).sign)
        except KeyError:
            c_joint_sign = 1.0

    # 2. Monotonic unwrapped flute C angles (`+358 deg` stays `+358 deg`, never `-2 deg`)
    unwrapped_c = unwrap_flute_c_angles_deg(
        tool_recipe.flute_c_angles_deg,
        c0_datum_deg=tool_recipe.c0_datum_deg,
    )
    eff_flute_len = (
        float(cfg.flute_length_mm)
        if cfg.flute_length_mm is not None
        else float(tool_recipe.flute_length_mm)
    )
    effective_recipe = tool_recipe.model_copy(
        update={
            "c0_datum_deg": float(tool_recipe.c0_datum_deg),
            "flute_length_mm": eff_flute_len,
            "flute_c_angles_deg": [
                round(c_val - float(tool_recipe.c0_datum_deg), 6) for c_val in unwrapped_c
            ],
        }
    )

    # 3. Wheel front abrasive annulus inspection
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

    # Identify outer peripheral abrasive rim `(z_periph_rim, r_periph_outer)` so beveled wheels
    # (such as manifest default `[62.5, 4.0] -> [52.0, 12.0]`) contact cleanly at their true OD rim.
    radii_all = np.hypot(w_verts[:, 0], w_verts[:, 1])
    r_periph_outer = float(np.max(radii_all))
    outer_band = w_verts[radii_all >= r_periph_outer - 0.05]
    if len(outer_band) == 0:
        outer_band = front_band
    z_periph_rim = (
        float(np.max(outer_band[:, 2])) if use_z_max else float(np.min(outer_band[:, 2]))
    )
    rim_front_overhang_mm = abs(z_front - z_periph_rim)

    d_eff = float(effective_recipe.effective_diameter_mm)
    helix_deg = float(effective_recipe.helix_angle_deg)
    stickout = float(effective_recipe.effective_stickout_mm)
    z_center = stickout - r_nose

    min_collet_z = 7.0 + (
        rim_front_overhang_mm + 2.5 if rim_front_overhang_mm > 0.1 else 0.0
    )
    max_safe_head_span = stickout - min_collet_z
    if "z_slide_head" in st_zero.link_poses and "z_slide_head" in solids:
        th_zero = st_zero.link_poses["z_slide_head"]
        head_verts_w = (
            solids["z_slide_head"].trimesh.vertices @ th_zero[:3, :3].T + th_zero[:3, 3]
        )
        rim_verts_w = outer_band @ tg_zero[:3, :3].T + tg_zero[:3, 3]
        head_reach_mm = float(np.min(head_verts_w @ work_z_w)) - float(
            np.min(rim_verts_w @ work_z_w)
        )
        if head_reach_mm > 6.0:
            max_safe_head_span = min(
                max_safe_head_span, head_reach_mm - 0.30 * r_tool - 4.0
            )

    capped_flute_len = min(eff_flute_len, max_safe_head_span)
    if cfg.flute_length_mm is None:
        capped_flute_len = min(capped_flute_len, r_nose + max(9.0, 1.10 * d_eff))

    z_hel_start = max(min_collet_z, stickout - capped_flute_len)
    if z_center - z_hel_start < 8.0:
        z_hel_start = max(
            min_collet_z,
            stickout - max_safe_head_span,
            z_center - 8.5,
        )
    if z_center <= z_hel_start + 1.5:
        raise ValueError(
            f"Insufficient stickout ({stickout:.2f} mm) for nose radius {r_nose:.2f} mm and collet clearance"
        )

    p_deg = (
        float(targets.target_ball_primary_clearance_deg or targets.target_primary_clearance_deg)
        if targets is not None
        else float(effective_recipe.primary_clearance_deg)
    )
    s_deg: Optional[float]
    if targets is not None:
        s_deg = (
            targets.target_ball_secondary_clearance_deg
            if targets.target_ball_secondary_clearance_deg is not None
            else targets.target_secondary_clearance_deg
        )
    else:
        s_deg = effective_recipe.secondary_clearance_deg
    land_w = (
        float(targets.target_ball_land_width_mm or targets.target_land_width_mm)
        if targets is not None
        else float(effective_recipe.primary_land_width_mm)
    )

    is_deep_cup = (
        effective_wheel_recipe is not None
        and effective_wheel_recipe.wheel_type.upper() == "11V9"
    )
    b_helical_deg = 0.0 if (d_eff <= 6.5 or is_deep_cup) else 3.5
    q_hel_base = dict(q_zero)
    q_hel_base["B"] = b_helical_deg
    min_pitch_deg = _min_adjacent_flute_pitch_deg(unwrapped_c)
    cal_pitch_deg = min(min_pitch_deg, 110.0)

    is_sharp_dish = (
        effective_wheel_recipe is not None
        and effective_wheel_recipe.wheel_type.upper() in ("12V9", "4A2")
    )
    eff_max_block_c = (
        min(float(cfg.max_helical_block_c_deg), 3.5)
        if (d_eff < 7.0 or is_sharp_dish)
        else float(cfg.max_helical_block_c_deg)
    )

    # 4A. Calibrate cylindrical helical OD facets on `[z_hel_start, z_center]`
    helical_specs, phi_top_deg, cal_core_mm = _calibrate_helical_od_facets(
        solver,
        q_hel_base,
        w_solid,
        wheel_spec,
        z_front=z_periph_rim,
        r_front_outer=r_periph_outer,
        d_eff=d_eff,
        stickout_mm=stickout,
        z_hel_start=z_hel_start,
        z_hel_end=z_center,
        helix_deg=helix_deg,
        c_joint_sign=c_joint_sign,
        target_primary_deg=p_deg,
        target_secondary_deg=s_deg,
        target_land_mm=land_w,
        min_pitch_deg=cal_pitch_deg,
        include_gullet=False,
        max_block_c_deg=eff_max_block_c,
        cut_feed_mm_min=float(cfg.cut_feed_mm_min),
        max_steps_per_block=int(max_steps_per_block),
    )

    pr_top = math.radians(phi_top_deg)
    e_r_top = np.array([math.cos(pr_top), math.sin(pr_top), 0.0], dtype=np.float64)
    e_th_top = np.array([-math.sin(pr_top), math.cos(pr_top), 0.0], dtype=np.float64)
    e_z_wh = np.array([0.0, 0.0, 1.0], dtype=np.float64)

    prim_od_spec = helical_specs[0]
    sec_od_spec = helical_specs[1] if len(helical_specs) >= 2 else helical_specs[0]

    # 4A-bis. Minimax L-inf trim at actual `unwrapped_c[0]` datum phase on the 64-gon blank
    a1_od_cmd = float(prim_od_spec.alpha_cmd_deg)
    a2_od_cmd = float(sec_od_spec.alpha_cmd_deg)
    d1_od_cmd = float(prim_od_spec.d_anchor_mm)
    d2_od_cmd = float(sec_od_spec.d_anchor_mm)
    has_sec_od = s_deg is not None and float(s_deg) > p_deg + 0.3
    s_tgt_od = float(s_deg) if has_sec_od and s_deg is not None else p_deg
    c0_trim = float(unwrapped_c[0]) if unwrapped_c else 0.0
    dc_trim_span = compute_helical_delta_c_deg(z_center - z_hel_start, helix_deg, d_eff)
    n_trim_blocks = max(4, int(math.ceil(abs(dc_trim_span) / eff_max_block_c)))
    z_trim_slices = (
        list(targets.radial_z_slices_mm)
        if (targets is not None and targets.radial_z_slices_mm)
        else [
            round(z_hel_start + 0.30 * (z_center - z_hel_start), 4),
            round(z_hel_start + 0.48 * (z_center - z_hel_start), 4),
        ]
    )
    best_od_cmd = (a1_od_cmd, a2_od_cmd, d2_od_cmd)
    best_od_linf = float("inf")
    for _ in range(3):
        plug_trim = GrindingSubtractivePlugin(w_solid.manifold, wheel_spec=wheel_spec)
        plug_trim.initialize_workpiece(
            {"diameter_mm": d_eff, "length_mm": stickout, "stickout_mm": stickout}
        )
        od_trials = (
            [(a1_od_cmd, 0.0, d1_od_cmd), (a2_od_cmd, land_w, d2_od_cmd)]
            if has_sec_od
            else [(a1_od_cmd, 0.0, d1_od_cmd)]
        )
        for ac_tr, u_tr, d_tr in od_trials:
            tr_poses: List[np.ndarray] = []
            q_tr_prev = _solve_5axis_station_pose(
                solver,
                w_solid,
                z_front=z_periph_rim,
                r_front_outer=r_periph_outer,
                e_r_top=e_r_top,
                e_th_top=e_th_top,
                e_z_wh=e_z_wh,
                r_tool=r_tool,
                r_cur=r_tool,
                z_cur=z_hel_start,
                gamma_rad=0.5 * math.pi,
                alpha_signed_deg=ac_tr,
                u_mm=u_tr,
                d_mm=d_tr,
                b_deg=b_helical_deg,
                c_deg=c0_trim,
                helix_deg=helix_deg,
                c_joint_sign=c_joint_sign,
                bounds_map=bounds_map,
            )
            tr_poses.append(solver.solve(q_tr_prev, enforce_limits=False).work_to_tool)
            for b_tr in range(1, n_trim_blocks + 1):
                z_tr = z_hel_start + (float(b_tr) / float(n_trim_blocks)) * (z_center - z_hel_start)
                c_tr = c0_trim + compute_helical_delta_c_deg(z_tr - z_hel_start, helix_deg, d_eff)
                q_tr_nxt = _solve_5axis_station_pose(
                    solver,
                    w_solid,
                    z_front=z_periph_rim,
                    r_front_outer=r_periph_outer,
                    e_r_top=e_r_top,
                    e_th_top=e_th_top,
                    e_z_wh=e_z_wh,
                    r_tool=r_tool,
                    r_cur=r_tool,
                    z_cur=z_tr,
                    gamma_rad=0.5 * math.pi,
                    alpha_signed_deg=ac_tr,
                    u_mm=u_tr,
                    d_mm=d_tr,
                    b_deg=b_helical_deg,
                    c_deg=c_tr,
                    helix_deg=helix_deg,
                    c_joint_sign=c_joint_sign,
                    bounds_map=bounds_map,
                )
                lin_tr = math.hypot(
                    q_tr_nxt["X"] - q_tr_prev["X"],
                    q_tr_nxt["Y"] - q_tr_prev["Y"],
                    q_tr_nxt["Z"] - q_tr_prev["Z"],
                )
                rot_tr = abs(q_tr_nxt["C"] - q_tr_prev["C"])
                st_d_tr = max(1, int(math.ceil(max(lin_tr / 1.5, rot_tr / 10.0))))
                st_t_tr = (
                    max(1, int(math.ceil(60.0 * lin_tr / max(1.0, float(cfg.cut_feed_mm_min)) * 12.0)))
                    if lin_tr > 1e-9
                    else 1
                )
                n_sub_tr = max(1, min(int(max_steps_per_block), max(st_d_tr, st_t_tr)))
                for s_tr in range(1, n_sub_tr + 1):
                    tf_tr = float(s_tr) / float(n_sub_tr)
                    qm_tr = {
                        k: q_tr_prev[k] + tf_tr * (q_tr_nxt[k] - q_tr_prev[k])
                        for k in q_tr_prev
                    }
                    tr_poses.append(solver.solve(qm_tr, enforce_limits=False).work_to_tool)
                q_tr_prev = q_tr_nxt
            plug_trim.step_process_sequence(
                tr_poses, {"spindle_on": True, "is_rapid": False, "defer_mesh_data": True}
            )

        p_tr_vals: List[float] = []
        s_tr_vals: List[float] = []
        w_tr_vals: List[float] = []
        uc_tr = False
        for zm_tr in z_trim_slices:
            dc_zm = compute_helical_delta_c_deg(zm_tr - z_hel_start, helix_deg, d_eff)
            th_zm = (phi_top_deg - c_joint_sign * (c0_trim + dc_zm)) % 360.0
            rep_tr = plug_trim.inspect_radial_cross_section(
                {
                    "z_slice_mm": zm_tr,
                    "flute_angle_deg": th_zm,
                    "nominal_diameter_mm": d_eff,
                    "min_land_width_mm": min(0.18, 0.45 * land_w),
                    "pitch_span_deg": min_pitch_deg,
                }
            )
            if isinstance(rep_tr.get("od_primary_clearance_deg"), (int, float)):
                p_tr_vals.append(float(rep_tr["od_primary_clearance_deg"]))
            if isinstance(rep_tr.get("od_secondary_clearance_deg"), (int, float)):
                s_tr_vals.append(float(rep_tr["od_secondary_clearance_deg"]))
            if isinstance(rep_tr.get("od_land_width_mm"), (int, float)):
                w_tr_vals.append(float(rep_tr["od_land_width_mm"]))
            if bool(rep_tr.get("undercut_detected", False)):
                uc_tr = True

        ep_max = max((abs(v - p_deg) for v in p_tr_vals), default=20.0)
        es_max = (
            max((abs(v - s_tgt_od) for v in s_tr_vals), default=20.0)
            if has_sec_od
            else 0.0
        )
        ew_max = max((abs(v - land_w) for v in w_tr_vals), default=1.0) if has_sec_od else 0.0
        linf_cost = max(ep_max / 0.8, es_max / 1.2, ew_max / 0.18) + (20.0 if uc_tr else 0.0)
        if linf_cost < best_od_linf:
            best_od_linf = linf_cost
            best_od_cmd = (a1_od_cmd, a2_od_cmd, d2_od_cmd)
        if ep_max <= 0.40 and es_max <= 0.65 and ew_max <= 0.08 and not uc_tr:
            break

        if p_tr_vals:
            p_mid = 0.5 * (min(p_tr_vals) + max(p_tr_vals))
            a1_od_cmd = max(2.0, min(48.0, a1_od_cmd + 0.72 * (p_deg - p_mid)))
        if has_sec_od and s_tr_vals:
            s_mid = 0.5 * (min(s_tr_vals) + max(s_tr_vals))
            a2_od_cmd = max(a1_od_cmd + 2.5, min(62.0, a2_od_cmd + 0.75 * (s_tgt_od - s_mid)))
        if has_sec_od and w_tr_vals:
            w_mid = 0.5 * (min(w_tr_vals) + max(w_tr_vals))
            if w_mid > 0.05:
                td_tr = max(0.08, math.tan(math.radians(s_tgt_od)) - math.tan(math.radians(p_deg)))
                d2_od_cmd = max(d1_od_cmd + 0.01, d2_od_cmd + 0.65 * (w_mid - land_w) * td_tr)

    a1_od_cmd, a2_od_cmd, d2_od_cmd = best_od_cmd

    # 4B. Calibrate `C1`-joined 5-axis nose primary & secondary facet laws at `gamma = 45 deg`
    nose_laws = _calibrate_nose_facet_laws(
        solver,
        w_solid,
        wheel_spec,
        z_front=z_periph_rim,
        r_front_outer=r_periph_outer,
        phi_top_deg=phi_top_deg,
        e_r_top=e_r_top,
        e_th_top=e_th_top,
        e_z_wh=e_z_wh,
        d_eff=d_eff,
        stickout_mm=stickout,
        r_nose=r_nose,
        z_hel_start=z_hel_start,
        z_center=z_center,
        helix_deg=helix_deg,
        c_joint_sign=c_joint_sign,
        min_pitch_deg=min_pitch_deg,
        a1_od=a1_od_cmd,
        a2_od=a2_od_cmd,
        d1_od=d1_od_cmd,
        d2_od=d2_od_cmd,
        b_od_deg=b_helical_deg,
        target_primary_deg=p_deg,
        target_secondary_deg=s_deg,
        target_land_mm=land_w,
        include_ball_gash=cfg.include_ball_gash,
        nose_arc_segments=cfg.nose_arc_segments,
        bounds_map=bounds_map,
    )

    ef_params = EndfaceCamParams(
        rough_stock_mm=cfg.rough_stock_mm,
        rough_passes=cfg.rough_passes,
        finish_passes=cfg.finish_passes,
        spark_out_passes=cfg.spark_out_passes,
        cut_feed_mm_min=cfg.cut_feed_mm_min,
        plunge_feed_mm_min=cfg.plunge_feed_mm_min,
        rapid_linear_mm_min=cfg.rapid_linear_mm_min,
        rotary_index_deg_s=cfg.rotary_index_deg_s,
        probe_feed_mm_min=cfg.probe_feed_mm_min,
        safe_retract_mm=cfg.safe_retract_mm,
        tacc_s=cfg.tacc_s,
        tdec_s=cfg.tdec_s,
        include_setter_probe=cfg.include_setter_probe,
    )
    pass_schedule = _build_multipass_schedule(ef_params)

    # 5. Stateful G-code & SMC606 5-axis PVT-ready segment emitter
    lines: List[str] = [
        f"(MachineSim Studio M14 Certified 5-Axis Ball-Nose / Toroidal CAM - {manifest.machine_id})",
        (
            f"(Mode: {cfg.cycle_mode} | Recipe: {effective_recipe.recipe_id} | D={d_eff:.3f}mm "
            f"| R_nose={r_nose:.3f}mm | Helix={helix_deg:.2f}deg | Z={effective_recipe.num_flutes})"
        ),
        (
            f"(Wheel: {effective_wheel_recipe.recipe_id if effective_wheel_recipe else 'manifest_default'} "
            f"| C_unwrapped={unwrapped_c})"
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
        lines.append(f"M3 S{int(rpm)}" if on else "M5")

    def _emit_move(
        *,
        gcode_cmd: Literal["G0", "G1", "G38.2"],
        target_updates: Mapping[str, float],
        phase: SegmentPhase,
        feed_mm_min: Optional[float] = None,
        flute_index: Optional[int] = None,
        facet_kind: Optional[Literal["primary", "secondary", "gullet", "gash"]] = None,
        pass_index: Optional[int] = None,
        helical_coupled: bool = False,
        swept_5axis: bool = False,
        local_radius_mm: Optional[float] = None,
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
        if swept_5axis and gcode_cmd == "G1":
            timing = compute_swept_5axis_t_profile_timing(
                deltas,
                effective_radius_mm=(local_radius_mm if local_radius_mm is not None else r_tool),
                nose_radius_mm=r_nose,
                requested_contact_speed_mm_s=req_lin_mm_s,
                axis_limits=axis_limits,
                tacc_s=cfg.tacc_s,
                tdec_s=cfg.tdec_s,
            )
        elif helical_coupled and gcode_cmd == "G1":
            timing = compute_helical_t_profile_timing(
                deltas,
                effective_diameter_mm=d_eff,
                requested_contact_speed_mm_s=req_lin_mm_s,
                axis_limits=axis_limits,
                tacc_s=cfg.tacc_s,
                tdec_s=cfg.tdec_s,
            )
        else:
            timing = compute_t_profile_timing(
                deltas,
                requested_linear_speed_mm_s=req_lin_mm_s,
                requested_rotary_speed_deg_s=float(cfg.rotary_index_deg_s),
                axis_limits=axis_limits,
                tacc_s=cfg.tacc_s,
                tdec_s=cfg.tdec_s,
            )

        is_probe = gcode_cmd == "G38.2"
        segments.append(
            Smc606MotionSegment(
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
        )
        curr_axes.update(next_axes)

    x_home = float(home.get("X", -60.0))
    y_home = float(home.get("Y", 0.0))
    z_home = float(home.get("Z", 60.0))

    _emit_move(
        gcode_cmd="G0",
        target_updates={"X": x_home, "Y": y_home, "Z": z_home},
        phase="home",
    )
    if abs(curr_axes.get("B", 0.0)) > 1e-7:
        _emit_move(gcode_cmd="G0", target_updates={"B": 0.0}, phase="rotary_index")

    c_first = unwrapped_c[0] if unwrapped_c else 0.0
    if abs(curr_axes.get("C", 0.0) - c_first) > 1e-7:
        _emit_move(
            gcode_cmd="G0",
            target_updates={"C": c_first},
            phase="rotary_index",
            flute_index=1,
        )

    # 6. Closed-loop virtual setter probe (`LTC0_TOOL_SETTER` -> `IN20` single-shot)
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
            x_staging = _clamp_within_limits(
                min(x_home, q_app["X"]), bounds_map.get("X"), margin=1.0
            )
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

    rpm_cmd = (
        int(effective_wheel_recipe.recommended_rpm)
        if effective_wheel_recipe is not None
        else 3500
    )
    _emit_spindle(True, rpm=rpm_cmd)

    # 7. Simultaneous 5-Axis `XYZ+B+C` Ball-Gash + C1-Joined Helical -> Nose Relief
    _emit_comment("--- Phase 2A: Simultaneous 5-Axis XYZ+B+C Gash & C1 Helical-to-Nose Relief ---")
    c_hel_starts = list(unwrapped_c)
    c_blend_list: List[float] = []
    dc_hel_span = compute_helical_delta_c_deg(z_center - z_hel_start, helix_deg, d_eff)
    n_hel_blocks = max(4, int(math.ceil(abs(dc_hel_span) / eff_max_block_c)))
    n_arc_blocks = max(8, int(cfg.nose_arc_segments))
    z_lift_clear = _clamp_within_limits(max(z_home, 50.0), bounds_map.get("Z"), margin=1.0)

    def _retract_safe_for_index(fl_i: int, f_kind: Literal["primary", "secondary", "gullet", "gash"], p_i: Optional[int] = None) -> None:
        if curr_axes["Z"] < z_lift_clear - 1e-4:
            _emit_move(
                gcode_cmd="G0",
                target_updates={"Z": z_lift_clear},
                phase="retract",
                flute_index=fl_i,
                facet_kind=f_kind,
                pass_index=p_i,
            )
        if curr_axes["X"] > x_home + 5.0:
            _emit_move(
                gcode_cmd="G0",
                target_updates={"X": x_home},
                phase="retract",
                flute_index=fl_i,
                facet_kind=f_kind,
                pass_index=p_i,
            )

    for fl_idx, c_fl_start in enumerate(c_hel_starts, start=1):
        c_fl_blend = round(c_fl_start + dc_hel_span, 6)
        c_blend_list.append(c_fl_blend)
        _emit_comment(
            f"Flute {fl_idx}/{len(c_hel_starts)}: C_start={c_fl_start:.4f} -> C_blend={c_fl_blend:.4f} deg"
        )

        # Multi-Pass C1-Continuous Helical -> 5-Axis Nose Primary, Secondary & Ball-Gash
        for law in nose_laws:
            law_sched: Sequence[Tuple[SegmentPhase, float]] = (
                [("gash_pass", 0.0)] if law.facet_kind == "gash" else pass_schedule
            )
            for p_idx, (p_phase, backoff_mm) in enumerate(law_sched, start=1):
                d_od_pass = law.d_od_mm - backoff_mm
                d_tip_pass = law.d_tip_mm - backoff_mm
                is_nose_only_gash = law.facet_kind == "gash"
                gam_entry_deg = float(law.gamma_start_deg) if is_nose_only_gash else 90.0
                gam_entry_rad = math.radians(gam_entry_deg)
                r_entry = (
                    (r_flat + r_nose * math.sin(gam_entry_rad))
                    if is_nose_only_gash
                    else r_tool
                )
                z_entry = (
                    (z_center + r_nose * math.cos(gam_entry_rad))
                    if is_nose_only_gash
                    else z_hel_start
                )
                c_entry = (
                    round(
                        c_fl_start
                        + compute_helical_delta_c_deg(
                            z_entry - z_hel_start, helix_deg, d_eff
                        ),
                        6,
                    )
                    if is_nose_only_gash
                    else c_fl_start
                )
                sb_entry = (math.cos(gam_entry_rad) ** 2) if is_nose_only_gash else 0.0
                b_entry = law.b_od_deg + (law.b_tip_deg - law.b_od_deg) * sb_entry
                a_entry = law.alpha_od_deg + (law.alpha_tip_deg - law.alpha_od_deg) * sb_entry
                d_entry = d_od_pass + (d_tip_pass - d_od_pass) * sb_entry

                q_rdy = _solve_5axis_station_pose(
                    solver,
                    w_solid,
                    z_front=z_periph_rim,
                    r_front_outer=r_periph_outer,
                    e_r_top=e_r_top,
                    e_th_top=e_th_top,
                    e_z_wh=e_z_wh,
                    r_tool=r_tool,
                    r_cur=r_entry,
                    z_cur=z_entry,
                    gamma_rad=gam_entry_rad,
                    alpha_signed_deg=a_entry,
                    u_mm=law.u_od_mm,
                    d_mm=-3.5,
                    b_deg=b_entry,
                    c_deg=c_entry,
                    helix_deg=helix_deg,
                    c_joint_sign=c_joint_sign,
                    bounds_map=bounds_map,
                )
                q_s = _solve_5axis_station_pose(
                    solver,
                    w_solid,
                    z_front=z_periph_rim,
                    r_front_outer=r_periph_outer,
                    e_r_top=e_r_top,
                    e_th_top=e_th_top,
                    e_z_wh=e_z_wh,
                    r_tool=r_tool,
                    r_cur=r_entry,
                    z_cur=z_entry,
                    gamma_rad=gam_entry_rad,
                    alpha_signed_deg=a_entry,
                    u_mm=law.u_od_mm,
                    d_mm=d_entry,
                    b_deg=b_entry,
                    c_deg=c_entry,
                    helix_deg=helix_deg,
                    c_joint_sign=c_joint_sign,
                    bounds_map=bounds_map,
                )

                _retract_safe_for_index(fl_idx, law.facet_kind, p_idx)
                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"B": b_entry, "C": c_entry},
                    phase="rotary_index",
                    flute_index=fl_idx,
                    facet_kind=law.facet_kind,
                    pass_index=p_idx,
                )
                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"X": q_rdy["X"], "Y": q_rdy["Y"]},
                    phase="pre_approach",
                    flute_index=fl_idx,
                    facet_kind=law.facet_kind,
                    pass_index=p_idx,
                )
                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"Z": q_rdy["Z"]},
                    phase="pre_approach",
                    flute_index=fl_idx,
                    facet_kind=law.facet_kind,
                    pass_index=p_idx,
                )
                _emit_move(
                    gcode_cmd="G1",
                    target_updates={"X": q_s["X"], "Y": q_s["Y"], "Z": q_s["Z"]},
                    phase="plunge_approach",
                    feed_mm_min=cfg.plunge_feed_mm_min,
                    flute_index=fl_idx,
                    facet_kind=law.facet_kind,
                    pass_index=p_idx,
                )

                if not is_nose_only_gash:
                    n_h_cur = max(3, n_hel_blocks // 2) if p_phase == "rough_pass" else n_hel_blocks
                    for b_i in range(1, n_h_cur + 1):
                        frac_h = float(b_i) / float(n_h_cur)
                        z_cur = z_hel_start + frac_h * (z_center - z_hel_start)
                        c_cur = c_fl_start + compute_helical_delta_c_deg(
                            z_cur - z_hel_start, helix_deg, d_eff
                        )
                        q_h = _solve_5axis_station_pose(
                            solver,
                            w_solid,
                            z_front=z_periph_rim,
                            r_front_outer=r_periph_outer,
                            e_r_top=e_r_top,
                            e_th_top=e_th_top,
                            e_z_wh=e_z_wh,
                            r_tool=r_tool,
                            r_cur=r_tool,
                            z_cur=z_cur,
                            gamma_rad=0.5 * math.pi,
                            alpha_signed_deg=law.alpha_od_deg,
                            u_mm=law.u_od_mm,
                            d_mm=d_od_pass,
                            b_deg=law.b_od_deg,
                            c_deg=c_cur,
                            helix_deg=helix_deg,
                            c_joint_sign=c_joint_sign,
                            bounds_map=bounds_map,
                        )
                        _emit_move(
                            gcode_cmd="G1",
                            target_updates={"X": q_h["X"], "Y": q_h["Y"], "Z": q_h["Z"], "C": q_h["C"]},
                            phase=p_phase,
                            feed_mm_min=cfg.cut_feed_mm_min,
                            flute_index=fl_idx,
                            facet_kind=law.facet_kind,
                            pass_index=p_idx,
                            helical_coupled=True,
                        )

                n_a_cur = max(6, n_arc_blocks // 2) if p_phase == "rough_pass" else n_arc_blocks
                gam_s_law = float(law.gamma_start_deg)
                is_lh_emit = r_flat <= 1e-4 and helix_deg < -1e-4
                for a_i in range(1, n_a_cur + 1):
                    gam_d = gam_s_law - (gam_s_law - law.gamma_end_deg) * (float(a_i) / float(n_a_cur))
                    gam_r = math.radians(gam_d)
                    r_cur = r_flat + r_nose * math.sin(gam_r)
                    z_cur = z_center + r_nose * math.cos(gam_r)
                    c_cur = c_fl_start + compute_helical_delta_c_deg(
                        z_cur - z_hel_start, helix_deg, d_eff
                    )
                    sb = math.cos(gam_r) ** 2
                    ac_cur = law.alpha_od_deg + (law.alpha_tip_deg - law.alpha_od_deg) * sb
                    bv_cur = law.b_od_deg + (law.b_tip_deg - law.b_od_deg) * sb
                    u_cur = law.u_od_mm
                    d_cur = d_od_pass + (d_tip_pass - d_od_pass) * sb
                    if law.facet_kind in ("secondary", "gash") and u_cur > 1e-6:
                        if is_lh_emit:
                            cap_frac = 0.28 if law.facet_kind == "secondary" else 0.38
                        else:
                            cap_frac = 0.36 if law.facet_kind == "secondary" else 0.52
                        max_u_cap = cap_frac * r_cur * math.radians(min_pitch_deg)
                        if max_u_cap < u_cur:
                            scale_u = max(0.22 if is_lh_emit else 0.25, max_u_cap / u_cur)
                            u_cur = u_cur * scale_u
                            d1_ref = nose_laws[0].d_tip_mm - backoff_mm
                            d_cur = d1_ref + (d_cur - d1_ref) * scale_u

                    q_n = _solve_5axis_station_pose(
                        solver,
                        w_solid,
                        z_front=z_periph_rim,
                        r_front_outer=r_periph_outer,
                        e_r_top=e_r_top,
                        e_th_top=e_th_top,
                        e_z_wh=e_z_wh,
                        r_tool=r_tool,
                        r_cur=r_cur,
                        z_cur=z_cur,
                        gamma_rad=gam_r,
                        alpha_signed_deg=ac_cur,
                        u_mm=u_cur,
                        d_mm=d_cur,
                        b_deg=bv_cur,
                        c_deg=c_cur,
                        helix_deg=helix_deg,
                        c_joint_sign=c_joint_sign,
                        bounds_map=bounds_map,
                    )
                    _emit_move(
                        gcode_cmd="G1",
                        target_updates={
                            "X": q_n["X"],
                            "Y": q_n["Y"],
                            "Z": q_n["Z"],
                            "B": q_n["B"],
                            "C": q_n["C"],
                        },
                        phase=p_phase,
                        feed_mm_min=cfg.cut_feed_mm_min,
                        flute_index=fl_idx,
                        facet_kind=law.facet_kind,
                        pass_index=p_idx,
                        swept_5axis=True,
                        local_radius_mm=r_cur,
                    )

                gam_end_r = math.radians(law.gamma_end_deg)
                q_pullout = _solve_5axis_station_pose(
                    solver,
                    w_solid,
                    z_front=z_periph_rim,
                    r_front_outer=r_periph_outer,
                    e_r_top=e_r_top,
                    e_th_top=e_th_top,
                    e_z_wh=e_z_wh,
                    r_tool=r_tool,
                    r_cur=r_flat + r_nose * math.sin(gam_end_r),
                    z_cur=z_center + r_nose * math.cos(gam_end_r),
                    gamma_rad=gam_end_r,
                    alpha_signed_deg=law.alpha_tip_deg,
                    u_mm=law.u_od_mm,
                    d_mm=-4.0,
                    b_deg=curr_axes["B"],
                    c_deg=curr_axes["C"],
                    helix_deg=helix_deg,
                    c_joint_sign=c_joint_sign,
                    bounds_map=bounds_map,
                )
                _emit_move(
                    gcode_cmd="G1",
                    target_updates={
                        "X": q_pullout["X"],
                        "Y": q_pullout["Y"],
                        "Z": q_pullout["Z"],
                    },
                    phase="retract",
                    feed_mm_min=min(1200.0, cfg.cut_feed_mm_min * 2.5),
                    flute_index=fl_idx,
                    facet_kind=law.facet_kind,
                    pass_index=p_idx,
                )
                _retract_safe_for_index(fl_idx, law.facet_kind, p_idx)

    # 8. Phase 2B: Inner Flat End-Face Relief Passes on `corner_radius` (`r_flat > 0`)
    # Uses exact 5-axis front-face bevel-relieved rim contact (`ef_wheel_local = [-r_rim_safe, 0, z_front]`)
    # at `B = ef_p_deg` (primary) and `B = ef_s_deg` (secondary). Because every toroidal cutting-edge
    # station `gamma in (0, 90 deg]` drops faster in `-z_wh` than the end-face relief plane at its
    # helically lagged `u(gamma) > 0`, both the inner flat end-face (`r <= r_flat`) and the ground
    # toroidal corner (`r in [r_flat, r_tool]`) remain `C1`-joined and 100% gouge-free.
    endface_flute_c_list = list(unwrapped_c)
    check_ef = cfg.cycle_mode == "corner_radius" and r_flat >= 0.65
    r_slice_inner = round(max(0.28, 0.55 * r_flat), 5)
    ef_slice_r = r_slice_inner if cfg.cycle_mode == "corner_radius" else round(0.375 * d_eff, 5)

    if cfg.cycle_mode == "corner_radius":
        _emit_comment("--- Phase 2B: Toroidal Inner Flat End-Face Relief Passes ---")
        _retract_safe_for_index(1, "primary")

        dc_to_tip = compute_helical_delta_c_deg(stickout - z_hel_start, helix_deg, d_eff)
        align_shift = (180.0 - phi_top_deg) / c_joint_sign
        ef_c_aligned: List[float] = []
        min_c_floor = float(curr_axes.get("C", 0.0))
        for c_fl_s in c_hel_starts:
            cand = c_fl_s + dc_to_tip + align_shift
            prev = ef_c_aligned[-1] if ef_c_aligned else min_c_floor
            while cand < prev - 1e-6:
                cand += 360.0
            ef_c_aligned.append(round(cand, 6))
        endface_flute_c_list = ef_c_aligned

        r_slice = r_slice_inner
        u_chord = math.sqrt(max(0.25, r_tool * r_tool - r_slice * r_slice))
        z_apex_clean = stickout - 0.002
        ef_p_deg = (
            float(targets.target_primary_clearance_deg)
            if targets is not None
            else float(effective_recipe.primary_clearance_deg)
        )
        ef_s_deg = (
            targets.target_secondary_clearance_deg
            if targets is not None
            else effective_recipe.secondary_clearance_deg
        )
        ef_land_w = (
            float(targets.target_land_width_mm)
            if targets is not None
            else float(effective_recipe.primary_land_width_mm)
        )

        rim_margin = min(0.35, max(0.15, 0.25 * r_slice))
        r_rim_safe = max(r_front_inner + 0.35, r_front_outer - rim_margin)
        ef_wheel_local = np.array([-r_rim_safe, 0.0, z_front], dtype=np.float64)

        facet_defs_5ax: List[Tuple[Literal["primary", "secondary"], float, np.ndarray]] = [
            ("primary", ef_p_deg, np.array([-r_slice, 0.0, z_apex_clean], dtype=np.float64)),
        ]
        if ef_s_deg is not None and float(ef_s_deg) > ef_p_deg + 0.2:
            s_val_ef = float(ef_s_deg)
            z_kink_ef = z_apex_clean - ef_land_w * math.tan(math.radians(ef_p_deg))
            facet_defs_5ax.append(
                (
                    "secondary",
                    s_val_ef,
                    np.array([-r_slice, -ef_land_w, z_kink_ef], dtype=np.float64),
                )
            )
        y_sweep_span = max(2.5, u_chord + 0.8)

        for fl_idx, c_cmd in enumerate(endface_flute_c_list, start=1):
            _emit_comment(
                f"Toroidal End-Face Flute {fl_idx}/{len(endface_flute_c_list)}: C={c_cmd:.4f} deg"
            )
            for f_idx, (f_kind, b_val, p_wh_target) in enumerate(facet_defs_5ax):
                qx_cut, qy_cut, qz_cut = _solve_xyz_for_contact(
                    solver, {"B": b_val, "C": 0.0}, ef_wheel_local, p_wh_target
                )
                st_b_ov = solver.solve(
                    {"X": 0.0, "Y": 0.0, "Z": 0.0, "B": b_val, "C": 0.0},
                    enforce_limits=False,
                )
                tw_ov = st_b_ov.mount_poses["workpiece"]
                tg_ov = st_b_ov.link_poses["grinding_wheel"]
                n_out_w = tg_ov[:3, 2] if use_z_max else (-tg_ov[:3, 2])
                wp_verts_ov = wp_solid.trimesh.vertices @ tw_ov[:3, :3].T + tw_ov[:3, 3]
                p_tgt_ov = tw_ov[:3, :3] @ p_wh_target + tw_ov[:3, 3]
                overhang_mm = max(
                    0.0,
                    float(np.max((p_tgt_ov - wp_verts_ov) @ n_out_w)),
                )

                qy_start = _clamp_within_limits(qy_cut - 0.5, bounds_map.get("Y"), margin=1.0)
                qy_end = _clamp_within_limits(
                    qy_cut + y_sweep_span, bounds_map.get("Y"), margin=1.0
                )
                qz_safe = _clamp_within_limits(qz_cut, bounds_map.get("Z"), margin=1.0)
                qx_safe_idx = _clamp_within_limits(
                    qx_cut - overhang_mm - max(10.0, float(cfg.safe_retract_mm)),
                    bounds_map.get("X"),
                    margin=1.0,
                )

                if curr_axes["X"] > qx_safe_idx + 1e-6:
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"X": qx_safe_idx},
                        phase="retract",
                        flute_index=fl_idx,
                        facet_kind=f_kind,
                    )
                rot_upd: Dict[str, float] = {}
                if abs(curr_axes.get("B", 0.0) - b_val) > 1e-7:
                    rot_upd["B"] = b_val
                if abs(curr_axes.get("C", 0.0) - c_cmd) > 1e-7:
                    rot_upd["C"] = c_cmd
                if rot_upd:
                    if (
                        "B" in rot_upd
                        and abs(curr_axes.get("B", 0.0) - b_val) > 2.0
                        and curr_axes["Z"] < z_home - 1.0
                    ):
                        _emit_move(
                            gcode_cmd="G0",
                            target_updates={"Z": z_home},
                            phase="retract",
                            flute_index=fl_idx,
                            facet_kind=f_kind,
                        )
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates=rot_upd,
                        phase="rotary_index",
                        flute_index=fl_idx,
                        facet_kind=f_kind,
                    )
                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"X": qx_safe_idx, "Y": qy_start, "Z": qz_safe},
                    phase="pre_approach",
                    flute_index=fl_idx,
                    facet_kind=f_kind,
                )

                for p_idx, (p_phase, backoff_mm) in enumerate(pass_schedule, start=1):
                    qx_pass = _clamp_within_limits(
                        qx_cut - backoff_mm, bounds_map.get("X"), margin=0.5
                    )
                    qx_ready = _clamp_within_limits(
                        qx_pass - overhang_mm - 2.5, bounds_map.get("X"), margin=0.8
                    )
                    if p_idx > 1:
                        _emit_move(
                            gcode_cmd="G0",
                            target_updates={"Y": qy_start},
                            phase="pre_approach",
                            flute_index=fl_idx,
                            facet_kind=f_kind,
                            pass_index=p_idx,
                        )
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"X": qx_ready},
                        phase="pre_approach",
                        flute_index=fl_idx,
                        facet_kind=f_kind,
                        pass_index=p_idx,
                    )
                    _emit_move(
                        gcode_cmd="G1",
                        target_updates={"X": qx_pass},
                        phase="plunge_approach",
                        feed_mm_min=cfg.plunge_feed_mm_min,
                        flute_index=fl_idx,
                        facet_kind=f_kind,
                        pass_index=p_idx,
                    )
                    _emit_move(
                        gcode_cmd="G1",
                        target_updates={"Y": qy_end},
                        phase=p_phase,
                        feed_mm_min=cfg.cut_feed_mm_min,
                        flute_index=fl_idx,
                        facet_kind=f_kind,
                        pass_index=p_idx,
                    )
                    _emit_move(
                        gcode_cmd="G1",
                        target_updates={"X": qx_ready},
                        phase="retract",
                        feed_mm_min=min(1200.0, cfg.cut_feed_mm_min * 2.5),
                        flute_index=fl_idx,
                        facet_kind=f_kind,
                        pass_index=p_idx,
                    )
                    if p_idx == len(pass_schedule) and f_idx == len(facet_defs_5ax) - 1:
                        _emit_move(
                            gcode_cmd="G0",
                            target_updates={"X": qx_safe_idx},
                            phase="retract",
                            flute_index=fl_idx,
                            facet_kind=f_kind,
                            pass_index=p_idx,
                        )
            _retract_safe_for_index(fl_idx, "primary")

    # 9. Safe spindle stop & return home (retract XYZ BEFORE resetting B=0)
    _emit_spindle(False)
    if curr_axes["Z"] < z_home - 1e-6:
        _emit_move(gcode_cmd="G0", target_updates={"Z": z_home}, phase="return_home")
    _emit_move(
        gcode_cmd="G0",
        target_updates={"X": x_home, "Y": y_home, "Z": z_home},
        phase="return_home",
    )
    if abs(curr_axes.get("B", 0.0)) > 1e-7:
        _emit_move(gcode_cmd="G0", target_updates={"B": 0.0}, phase="rotary_index")
    lines.append("M30")
    gcode_text = "\n".join(lines) + "\n"

    total_time_s = round(sum(s.segment_time_s for s in segments), 6)
    smc606_plan = Smc606MotionPlan(
        controller_family=controller_family,
        machine_id=manifest.machine_id,
        program_name=resolved_prog_name,
        allow_live_hardware=False,
        latch_mode="single_shot_in20",
        feed_metric_policy="swept_5axis_contact_arc_mm_pvt",
        c0_datum_deg=round(float(effective_recipe.c0_datum_deg), 6),
        unwrapped_flute_c_deg=unwrapped_c,
        axis_limits=axis_limits,
        total_segments=len(segments),
        total_cycle_time_s=total_time_s,
        segments=segments,
    )

    # 10. Build certification targets (`ball_nose_results` + `radial_slice_results` + optional `endface`)
    hel_span = z_center - z_hel_start
    default_z_slices = [
        round(z_hel_start + 0.30 * hel_span, 4),
        round(z_hel_start + 0.48 * hel_span, 4),
    ]
    base_targets = (
        targets
        if targets is not None
        else CertificationTargets.from_tool_recipe(effective_recipe)
    )
    resolved_cert_targets = base_targets.model_copy(
        update={
            "check_endface_metrology": check_ef,
            "endface_flute_c_deg": list(endface_flute_c_list),
            "slice_radius_mm": ef_slice_r,
            "check_radial_metrology": True,
            "radial_z_slices_mm": (
                list(base_targets.radial_z_slices_mm)
                if base_targets.radial_z_slices_mm
                else default_z_slices
            ),
            "radial_flute_c_at_z_start_deg": list(c_hel_starts),
            "radial_z_start_mm": round(z_hel_start, 6),
            "radial_helix_angle_deg": helix_deg,
            "radial_workhead_top_azimuth_deg": round(phi_top_deg, 6),
            "target_outer_diameter_mm": (
                base_targets.target_outer_diameter_mm
                if base_targets.target_outer_diameter_mm is not None
                else d_eff
            ),
            "target_core_diameter_mm": None,
            "target_od_primary_clearance_deg": (
                base_targets.target_od_primary_clearance_deg
                if base_targets.target_od_primary_clearance_deg is not None
                else p_deg
            ),
            "target_od_secondary_clearance_deg": (
                base_targets.target_od_secondary_clearance_deg
                if base_targets.target_od_secondary_clearance_deg is not None
                else s_deg
            ),
            "target_od_land_width_mm": (
                base_targets.target_od_land_width_mm
                if base_targets.target_od_land_width_mm is not None
                else land_w
            ),
            "min_od_land_width_mm": round(min(0.18, 0.45 * land_w), 4),
            "check_ball_nose_metrology": True,
            "nose_kind": "corner_radius" if r_flat > 1e-4 else "ball_nose",
            "target_nose_radius_mm": round(r_nose, 5),
            "ball_meridian_angle_deg": 45.0,
            "ball_flute_c_at_blend_deg": list(c_blend_list),
            "ball_blend_z_mm": round(z_center, 6),
            "ball_helix_angle_deg": helix_deg,
            "ball_workhead_top_azimuth_deg": round(phi_top_deg, 6),
            "target_ball_primary_clearance_deg": p_deg,
            "target_ball_secondary_clearance_deg": s_deg,
            "target_ball_land_width_mm": land_w,
            "min_ball_land_width_mm": round(min(0.18, 0.45 * land_w), 4),
        }
    )

    cert_report, stl_bytes, md_text, cert_frames, cert_plugin = run_grinder_cam_certification(
        gcode_text,
        manifest,
        machine_dir=base_dir,
        program_name=resolved_prog_name,
        tool_recipe=effective_recipe,
        wheel_recipe=effective_wheel_recipe,
        targets=resolved_cert_targets,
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

    return BallNoseCamSynthesisResult(
        gcode_text=gcode_text,
        smc606_plan=smc606_plan,
        params=cfg,
        certification_report=cert_report,
        stl_bytes=stl_bytes,
        markdown_report=md_text,
        frames=cert_frames,
        plugin=cert_plugin,
    )
