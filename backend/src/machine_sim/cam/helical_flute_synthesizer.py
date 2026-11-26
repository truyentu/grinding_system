"""Parametric Helical Peripheral OD Relief, Gullet & End-Gash CAM Synthesizer (M13.1).

Synthesizes collision-free, gouge-free, coordinated `XYZ+C` helical peripheral grinding cycles
(and optional unified `End-Face + Helical OD + End-Gash` Complete Regrind Cycles) for:
- `mr_ae20_4axis_grinder` (4-axis `XY+C / Z`, fixed `-8 deg` tilted wheelhead)
- `custom_5axis_xyzbc_grinder` (5-axis `XY+B+C / Z`)
- Any compatible `v1.1` grinder `MachineManifest`

Core Industrial Guarantees:
1. Exact Helical Pitch Law:
       `delta_c_deg = 360.0 * delta_z_mm * tan(helix_angle_deg) / (pi * effective_diameter_mm)`
   with strictly monotonic positive `C` unwrap (`+358.0 deg` stays `+358.0 deg`, never `-2.0 deg`).
2. Supports `Ø4–20 mm` end mills, `helix_angle_deg = 25..45 deg`, `2/3/4+` equal or unequal
   flute pitches (`[0, 85, 180, 265]` + `C0`), radial wear compensation on `1A1` / `11V9` / `12V9`
   wheels, multi-pass `Rough -> Finish -> Spark-Out`, and `LTC0/IN20` (`single_shot_in20`) probe.
3. Closed-loop 3D Boolean manifold slab calibration aligns the tessellated wheel rim contact
   envelope so transverse radial 2D cross-sections (`Z_work = z_slice`) hit target `OD`,
   `od_primary_clearance_deg`, `od_secondary_clearance_deg`, `od_land_width_mm`, and `core_diameter_mm`
   with zero adjacent-flute gouging and a watertight 2-manifold post-grind STL.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from machine_sim.cam.endface_synthesizer import (
    AxisMotionLimits,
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
    compute_t_profile_timing,
    default_axis_limits_for_manifest,
    unwrap_flute_c_angles_deg,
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

HelicalCycleMode = Literal["helical_od_gash", "complete_regrind"]


def compute_helical_delta_c_deg(
    delta_z_mm: float,
    helix_angle_deg: float,
    diameter_mm: float,
) -> float:
    """Compute exact rotary C advance (deg) coupled to axial stroke `delta_z_mm`.

    Formula:
        `ΔC = 360 * ΔZ_tool * tan(helix_angle) / (π * D_eff)`
    """
    d_eff = float(diameter_mm)
    if d_eff <= 0.0 or not math.isfinite(d_eff):
        raise ValueError(f"diameter_mm must be strictly positive, got {diameter_mm}")
    beta = float(helix_angle_deg)
    if not math.isfinite(beta) or abs(beta) >= 85.0:
        raise ValueError(f"helix_angle_deg must lie in (-85, 85) deg, got {helix_angle_deg}")
    dz = float(delta_z_mm)
    if not math.isfinite(dz):
        raise ValueError(f"delta_z_mm must be finite, got {delta_z_mm}")
    return 360.0 * dz * math.tan(math.radians(beta)) / (math.pi * d_eff)


class HelicalRegrindParams(BaseModel):
    """Process & cutting technology parameters for helical OD + end-gash / complete regrinding."""

    model_config = ConfigDict(extra="ignore")

    cycle_mode: HelicalCycleMode = "helical_od_gash"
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
    include_end_gash: bool = True
    include_gullet_pass: bool = True
    include_setter_probe: bool = True
    max_helical_block_c_deg: float = Field(default=8.0, ge=1.5, le=20.0)


@dataclass
class HelicalRegrindSynthesisResult:
    """Bundled output of `synthesize_helical_regrind_cam`."""

    gcode_text: str
    smc606_plan: Smc606MotionPlan
    params: HelicalRegrindParams
    certification_report: GrinderCertificationReport
    stl_bytes: bytes
    markdown_report: str
    frames: List[FrameRecord]
    plugin: GrindingSubtractivePlugin


@dataclass(frozen=True)
class _HelicalFacetPassSpec:
    facet_kind: Literal["primary", "secondary", "gullet"]
    alpha_cmd_deg: float
    u_anchor_mm: float
    d_anchor_mm: float
    wheel_contact_local: np.ndarray


def _outer_rim_point_on_polygon(
    wheel_solid: LinkSolid,
    z_front: float,
    r_front_outer: float,
    psi_rad: float,
) -> np.ndarray:
    """Return exact point on the tessellated outer front polygon rim at polar angle `psi_rad`."""
    verts = wheel_solid.trimesh.vertices
    fb = verts[np.abs(verts[:, 2] - z_front) <= 0.05]
    if len(fb) == 0:
        return np.array(
            [r_front_outer * math.cos(psi_rad), r_front_outer * math.sin(psi_rad), z_front],
            dtype=np.float64,
        )
    outer_fb = fb[np.hypot(fb[:, 0], fb[:, 1]) >= r_front_outer - 0.08]
    if len(outer_fb) < 3:
        return np.array(
            [r_front_outer * math.cos(psi_rad), r_front_outer * math.sin(psi_rad), z_front],
            dtype=np.float64,
        )
    angs = np.arctan2(outer_fb[:, 1], outer_fb[:, 0]) % (2.0 * math.pi)
    order = np.argsort(angs)
    pts2 = outer_fb[order, :2]
    angs = angs[order]
    uniq = np.concatenate([[0], np.where(np.diff(angs) > 1e-5)[0] + 1])
    pts2 = pts2[uniq]
    angs = angs[uniq]
    if len(pts2) < 3:
        return np.array(
            [r_front_outer * math.cos(psi_rad), r_front_outer * math.sin(psi_rad), z_front],
            dtype=np.float64,
        )

    target = psi_rad % (2.0 * math.pi)
    idx = int(np.searchsorted(angs, target))
    p0 = pts2[(idx - 1) % len(pts2)]
    p1 = pts2[idx % len(pts2)]
    d_ray = np.array([math.cos(target), math.sin(target)], dtype=np.float64)
    s_vec = p1 - p0
    denom = float(d_ray[0] * s_vec[1] - d_ray[1] * s_vec[0])
    if abs(denom) > 1e-9:
        t_hit = float(p0[0] * s_vec[1] - p0[1] * s_vec[0]) / denom
        if t_hit > 0.5 * r_front_outer:
            return np.array(
                [float(t_hit * d_ray[0]), float(t_hit * d_ray[1]), z_front],
                dtype=np.float64,
            )
    return np.array(
        [float(r_front_outer * d_ray[0]), float(r_front_outer * d_ray[1]), z_front],
        dtype=np.float64,
    )


def _min_adjacent_flute_pitch_deg(unwrapped_c: Sequence[float]) -> float:
    if len(unwrapped_c) <= 1:
        return 180.0
    rems = sorted((float(c) % 360.0) for c in unwrapped_c)
    gaps = [rems[i + 1] - rems[i] for i in range(len(rems) - 1)]
    gaps.append(360.0 - rems[-1] + rems[0])
    return max(15.0, min(gaps))


def _calibrate_helical_od_facets(
    solver: KinematicTreeSolver,
    q_helical_base: Mapping[str, float],
    wheel_solid: LinkSolid,
    wheel_spec: Optional[GeometrySpec],
    *,
    z_front: float,
    r_front_outer: float,
    d_eff: float,
    stickout_mm: float,
    z_hel_start: float,
    z_hel_end: float,
    helix_deg: float,
    c_joint_sign: float,
    target_primary_deg: float,
    target_secondary_deg: Optional[float],
    target_land_mm: float,
    min_pitch_deg: float,
    include_gullet: bool,
    max_block_c_deg: float = 5.5,
    cut_feed_mm_min: float = 240.0,
    max_steps_per_block: int = 4,
) -> Tuple[List[_HelicalFacetPassSpec], float, float]:
    """Calibrate helical peripheral facet setups on a fast 3D Boolean reference slab.

    Returns `(facet_specs, phi_top_deg, calibrated_core_diameter_mm)`.
    """
    st0 = solver.solve(q_helical_base, enforce_limits=False)
    r_wh = st0.mount_poses["workpiece"][:3, :3]
    t_wh0 = st0.mount_poses["workpiece"][:3, 3]
    r_wl = st0.link_poses["grinding_wheel"][:3, :3]
    t_wl0 = st0.link_poses["grinding_wheel"][:3, 3]
    mat_wh_wl = r_wh.T @ r_wl

    jac = np.zeros((3, 3), dtype=np.float64)
    g_ref = t_wl0 - t_wh0
    for col_i, ax in enumerate(("X", "Y", "Z")):
        qp = dict(q_helical_base)
        qp[ax] = 1.0
        stp = solver.solve(qp, enforce_limits=False)
        jac[:, col_i] = (
            stp.link_poses["grinding_wheel"][:3, 3] - stp.mount_poses["workpiece"][:3, 3]
        ) - g_ref

    up_wh = r_wh.T @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
    phi_top_deg = math.degrees(math.atan2(float(up_wh[1]), float(up_wh[0]))) % 360.0
    pr_top = math.radians(phi_top_deg)
    e_r = np.array([math.cos(pr_top), math.sin(pr_top), 0.0], dtype=np.float64)
    e_th = np.array([-math.sin(pr_top), math.cos(pr_top), 0.0], dtype=np.float64)
    e_z = np.array([0.0, 0.0, 1.0], dtype=np.float64)

    r_t = 0.5 * d_eff
    b_rad = math.radians(helix_deg)

    def _vs_for_alpha(alpha_cmd: float) -> np.ndarray:
        a_rad = math.radians(alpha_cmd)
        n_wh = (
            e_r
            + math.tan(a_rad) * e_th
            + float(c_joint_sign) * math.tan(a_rad) * math.tan(b_rad) * e_z
        )
        n_wl = mat_wh_wl.T @ n_wh
        psi = math.atan2(-float(n_wl[1]), -float(n_wl[0]))
        return _outer_rim_point_on_polygon(wheel_solid, z_front, r_front_outer, psi)

    def _ray_min_radius(loop_xy: Sequence[Sequence[float]], ang_deg: float) -> float:
        if len(loop_xy) < 3:
            return r_t
        ar = math.radians(ang_deg)
        dx_r = math.cos(ar)
        dy_r = math.sin(ar)
        hits: List[float] = []
        n_l = len(loop_xy)
        for i_l in range(n_l):
            x0, y0 = float(loop_xy[i_l][0]), float(loop_xy[i_l][1])
            x1, y1 = float(loop_xy[(i_l + 1) % n_l][0]), float(loop_xy[(i_l + 1) % n_l][1])
            sx = x1 - x0
            sy = y1 - y0
            det = dx_r * sy - dy_r * sx
            if abs(det) <= 1e-12:
                continue
            t_r = (x0 * sy - y0 * sx) / det
            u_s = (x0 * dy_r - y0 * dx_r) / det
            if t_r > 0.0 and -1e-6 <= u_s <= 1.0 + 1e-6:
                hits.append(t_r)
        return max(hits) if hits else r_t

    sagitta_64_mm = r_t * (1.0 - math.cos(math.pi / 64.0))

    def _run_slab(raw_passes: Sequence[Tuple[float, float, float]]) -> Dict[str, object]:
        slab_h = max(9.0, float(stickout_mm))
        z_s = float(z_hel_start)
        z_e = float(z_hel_end)
        plug = GrindingSubtractivePlugin(wheel_solid.manifold, wheel_spec=wheel_spec)
        plug.initialize_workpiece(
            {
                "diameter_mm": d_eff,
                "length_mm": slab_h,
                "stickout_mm": slab_h,
            }
        )
        dc_tot = compute_helical_delta_c_deg(z_e - z_s, helix_deg, d_eff)
        n_blk_cal = max(4, int(math.ceil(abs(dc_tot) / max(1.5, float(max_block_c_deg)))))

        def _q_at(vs_pt: np.ndarray, u_v: float, d_v: float, z_v: float, c_v: float) -> Dict[str, float]:
            p_wh_v = (r_t - d_v) * e_r + u_v * e_th + z_v * e_z
            p_wl_v = r_wl @ vs_pt + t_wl0
            p_wp_v = r_wh @ p_wh_v + t_wh0
            xyz_v = np.linalg.solve(jac, p_wp_v - p_wl_v)
            q_out = {k: round(float(v), 4) for k, v in q_helical_base.items()}
            q_out["X"] = round(float(xyz_v[0]), 4)
            q_out["Y"] = round(float(xyz_v[1]), 4)
            q_out["Z"] = round(float(xyz_v[2]), 4)
            q_out["C"] = round(float(c_v), 4)
            return q_out

        def _append_interp(
            pose_list: List[np.ndarray],
            q_a: Mapping[str, float],
            q_b: Mapping[str, float],
            feed_val: float,
        ) -> None:
            lin_d = math.sqrt(
                sum((float(q_b[ax]) - float(q_a[ax])) ** 2 for ax in ("X", "Y", "Z") if ax in q_a)
            )
            rot_d = max(
                [abs(float(q_b[ax]) - float(q_a[ax])) for ax in ("B", "C") if ax in q_a] or [0.0]
            )
            dur_s = 60.0 * lin_d / max(1.0, float(feed_val)) if lin_d > 1e-9 else 0.0
            st_d = max(1, int(math.ceil(max(lin_d / 1.5, rot_d / 10.0))))
            st_t = max(1, int(math.ceil(dur_s * 12.0))) if dur_s > 0.0 else 1
            min_safe = max(1, int(math.ceil(max(lin_d / 5.0, rot_d / 15.0))))
            n_sub = max(min_safe, min(max(1, int(max_steps_per_block)), max(st_d, st_t)))
            if not pose_list:
                pose_list.append(solver.solve(q_a, enforce_limits=False).work_to_tool)
            for s_i in range(1, n_sub + 1):
                t_f = float(s_i) / float(n_sub)
                q_m = {
                    ax: float(q_a[ax]) + t_f * (float(q_b[ax]) - float(q_a[ax]))
                    for ax in q_a
                }
                pose_list.append(solver.solve(q_m, enforce_limits=False).work_to_tool)

        for acmd, u0, d0 in raw_passes:
            vs = _vs_for_alpha(acmd)
            poses: List[np.ndarray] = []
            q_rdy = _q_at(vs, u0, -3.5, z_s, 0.0)
            q_prev = _q_at(vs, u0, d0, z_s, 0.0)
            _append_interp(poses, q_rdy, q_prev, 0.5 * float(cut_feed_mm_min))
            for b_idx in range(1, n_blk_cal + 1):
                frac_b = float(b_idx) / float(n_blk_cal)
                zc = z_s + (z_e - z_s) * frac_b
                dc = compute_helical_delta_c_deg(zc - z_s, helix_deg, d_eff)
                q_nxt = _q_at(vs, u0, d0, zc, dc)
                _append_interp(poses, q_prev, q_nxt, float(cut_feed_mm_min))
                q_prev = q_nxt
            plug.step_process_sequence(
                poses,
                {"spindle_on": True, "is_rapid": False, "defer_mesh_data": True},
            )
        z_1 = z_s + 0.30 * (z_e - z_s)
        z_2 = z_s + 0.48 * (z_e - z_s)
        reps: List[Dict[str, object]] = []
        neighbor_gouged = False
        for zm in (z_1, z_2):
            dc_m = compute_helical_delta_c_deg(zm - z_s, helix_deg, d_eff)
            th_m = (phi_top_deg - c_joint_sign * dc_m) % 360.0
            rep_m = plug.inspect_radial_cross_section(
                {
                    "z_slice_mm": zm,
                    "flute_angle_deg": th_m,
                    "nominal_diameter_mm": d_eff,
                    "min_land_width_mm": min(0.18, 0.45 * target_land_mm),
                    "pitch_span_deg": min_pitch_deg,
                }
            )
            loop_xy = rep_m.get("transverse_loop_2d")
            if isinstance(loop_xy, list) and len(loop_xy) >= 3 and min_pitch_deg < 350.0:
                for adj_deg in (th_m + min_pitch_deg, th_m - min_pitch_deg):
                    if _ray_min_radius(loop_xy, adj_deg) < r_t - sagitta_64_mm - 0.008:
                        neighbor_gouged = True
            reps.append(rep_m)
        out = dict(reps[0])
        p_vals = [float(r["od_primary_clearance_deg"]) for r in reps if isinstance(r.get("od_primary_clearance_deg"), (int, float))]
        s_vals = [float(r["od_secondary_clearance_deg"]) for r in reps if isinstance(r.get("od_secondary_clearance_deg"), (int, float))]
        w_vals = [float(r["od_land_width_mm"]) for r in reps if isinstance(r.get("od_land_width_mm"), (int, float))]
        c_vals = [float(r["core_diameter_mm"]) for r in reps if isinstance(r.get("core_diameter_mm"), (int, float))]
        if p_vals:
            out["od_primary_clearance_deg"] = sum(p_vals) / len(p_vals)
            out["max_primary_err_deg"] = max(abs(v - target_primary_deg) for v in p_vals)
        if s_vals:
            s_ref = float(target_secondary_deg) if target_secondary_deg is not None else target_primary_deg
            out["od_secondary_clearance_deg"] = sum(s_vals) / len(s_vals)
            out["max_secondary_err_deg"] = max(abs(v - s_ref) for v in s_vals)
        if w_vals:
            out["od_land_width_mm"] = sum(w_vals) / len(w_vals)
        if c_vals:
            out["core_diameter_mm"] = sum(c_vals) / len(c_vals)
        out["undercut_detected"] = any(bool(r.get("undercut_detected", False)) for r in reps)
        out["neighbor_gouged"] = neighbor_gouged
        return out

    has_b = "B" in q_helical_base and abs(float(q_helical_base.get("B", 0.0))) > 0.5
    a1 = float(target_primary_deg)
    has_sec = target_secondary_deg is not None and float(target_secondary_deg) > a1 + 0.3
    s_tgt = float(target_secondary_deg) if has_sec and target_secondary_deg is not None else a1
    a2 = s_tgt
    w1 = float(target_land_mm)
    u1_lead = 0.0
    # Shave past 64-gon blank chord sagitta (~10-16 um, << od_tol_mm=80 um) so every axial slice
    # has a crisp ground cutting edge at u=0 with zero unground polygon chord flat.
    d1_lead = round(min(0.012, sagitta_64_mm + 0.002), 6) if has_b else 0.0
    d2 = d1_lead + w1 * math.tan(math.radians(a1))

    best_tuple = (a1, a2, d2)
    best_cost = float("inf")
    for _ in range(6):
        trial = (
            [(a1, u1_lead, d1_lead), (a2, w1, d2)]
            if has_sec
            else [(a1, u1_lead, d1_lead)]
        )
        rk = _run_slab(trial)
        mp = rk.get("od_primary_clearance_deg")
        ms = rk.get("od_secondary_clearance_deg")
        mw = float(rk.get("od_land_width_mm") or 0.0)
        ep = (
            float(rk["max_primary_err_deg"])
            if isinstance(rk.get("max_primary_err_deg"), (int, float))
            else 25.0
        )
        es = (
            float(rk["max_secondary_err_deg"])
            if (has_sec and isinstance(rk.get("max_secondary_err_deg"), (int, float)))
            else (0.0 if not has_sec else 25.0)
        )
        ew = abs(mw - w1) * 5.0 if has_sec else 0.0
        cost = ep + es + ew + (50.0 if bool(rk.get("undercut_detected", False)) else 0.0)
        if cost < best_cost:
            best_cost = cost
            best_tuple = (a1, a2, d2)
        if ep <= 0.15 and es <= 0.22 and (not has_sec or abs(mw - w1) <= 0.025):
            break

        gain = 0.68 if has_b else 0.90
        if isinstance(mp, (int, float)):
            a1 = max(2.0, min(48.0, a1 + gain * (target_primary_deg - float(mp))))
        if has_sec and isinstance(ms, (int, float)):
            a2 = max(a1 + 2.5, min(62.0, a2 + gain * (s_tgt - float(ms))))
        if has_sec and mw > 0.05:
            tan_diff = max(
                0.08,
                math.tan(math.radians(s_tgt)) - math.tan(math.radians(target_primary_deg)),
            )
            d2 = max(d1_lead + 0.01, d2 + gain * (mw - w1) * tan_diff)

    a1, a2, d2 = best_tuple

    final_raw: List[Tuple[Literal["primary", "secondary", "gullet"], float, float, float]] = [
        ("primary", a1, u1_lead, d1_lead),
    ]
    if has_sec:
        final_raw.append(("secondary", a2, w1, d2))

    # Bound gullet pass safely inside chord clearance before adjacent flute cutting edge
    max_safe_u = max(w1 + 0.35, 0.56 * r_t * math.sin(math.radians(min(90.0, min_pitch_deg))))
    sec_span = max(1.15, 1.05 * w1)
    u3 = min(max_safe_u, w1 + sec_span)
    rep_2 = _run_slab([(ac, u0, d0) for _, ac, u0, d0 in final_raw])
    rep_check = rep_2

    if include_gullet and d_eff > 6.5 and u3 > w1 + 0.70:
        max_drop = min(0.24 * d_eff, r_t * (1.0 - math.cos(math.radians(0.44 * min_pitch_deg))))
        for boost_deg, drop_scale in ((13.0, 1.0), (8.5, 0.72)):
            a3 = min(45.0, max(s_tgt + 5.0, s_tgt + boost_deg))
            d3_plane = d2 + (u3 - w1) * math.tan(math.radians(s_tgt))
            d3 = min(d3_plane, max(d2 + 0.03, drop_scale * max_drop))
            cand_raw = list(final_raw) + [("gullet", a3, u3, d3)]
            rep_cand = _run_slab([(ac, u0, d0) for _, ac, u0, d0 in cand_raw])
            mp_c = rep_cand.get("od_primary_clearance_deg")
            ms_c = rep_cand.get("od_secondary_clearance_deg")
            mw_c = float(rep_cand.get("od_land_width_mm") or 0.0)
            p_ok = isinstance(mp_c, (int, float)) and abs(float(mp_c) - target_primary_deg) <= 0.60
            s_ok = (not has_sec) or (
                isinstance(ms_c, (int, float)) and abs(float(ms_c) - s_tgt) <= 0.90
            )
            w_ok = (not has_sec) or abs(mw_c - w1) <= 0.15
            if (
                (not bool(rep_cand.get("undercut_detected", False)))
                and (not bool(rep_cand.get("neighbor_gouged", False)))
                and p_ok
                and s_ok
                and w_ok
            ):
                final_raw = cand_raw
                rep_check = rep_cand
                break

    cal_core = float(rep_check.get("core_diameter_mm") or (0.85 * d_eff))
    specs = [
        _HelicalFacetPassSpec(
            facet_kind=fk,
            alpha_cmd_deg=ac,
            u_anchor_mm=u0,
            d_anchor_mm=d0,
            wheel_contact_local=_vs_for_alpha(ac),
        )
        for fk, ac, u0, d0 in final_raw
    ]
    return specs, phi_top_deg, cal_core


def synthesize_helical_regrind_cam(
    manifest: MachineManifest,
    tool_recipe: GrinderToolRecipe,
    *,
    wheel_recipe: Optional[GrinderWheelRecipe] = None,
    params: Optional[HelicalRegrindParams] = None,
    targets: Optional[CertificationTargets] = None,
    machine_dir: Optional[Union[str, Path]] = None,
    program_name: Optional[str] = None,
    max_steps_per_block: int = 4,
    output_dir: Optional[Union[str, Path]] = None,
    wheel_library_dir: Path = DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
) -> HelicalRegrindSynthesisResult:
    """Synthesize coordinated `XYZ+C` helical OD + end-gash (and optional end-face) CAM & certify `PASS`."""
    if manifest.machine_category != "grinder" or not any(
        lk.id == "grinding_wheel" for lk in manifest.links
    ):
        raise ValueError(f"Machine '{manifest.machine_id}' is not a valid grinder manifest")

    cfg = params if params is not None else HelicalRegrindParams()
    base_dir = (
        Path(machine_dir)
        if machine_dir is not None
        else (Path(__file__).resolve().parents[4] / "machines" / manifest.machine_id)
    )
    resolved_prog_name = (
        (program_name or "").strip()
        or f"m13_{cfg.cycle_mode}_{manifest.machine_id}_{tool_recipe.recipe_id}.nc"
    )

    # 1. Build solids with optional workspace wheel + radial wear compensation
    solids: Dict[str, LinkSolid] = {
        lk.id: build_link_solid(lk, base_dir=base_dir) for lk in manifest.links
    }
    wheel_spec: Optional[GeometrySpec] = manifest.get_link("grinding_wheel").geometry
    if wheel_recipe is not None:
        w_def = wheel_recipe_to_tool_definition(wheel_recipe)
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
    has_b = "B" in manifest.axis_mapping
    controller_family: ControllerFamily = "SMC606-BAS" if has_b else "SMC604-BAS"

    c_joint_sign = 1.0
    if "C" in manifest.axis_mapping:
        try:
            c_joint_sign = float(manifest.get_joint(manifest.axis_mapping["C"]).sign)
        except KeyError:
            c_joint_sign = 1.0

    # 2. Monotonically unwrap flute C angles with C0 datum (NEVER wrapping +358 deg to -2 deg!)
    unwrapped_c = unwrap_flute_c_angles_deg(
        tool_recipe.flute_c_angles_deg,
        c0_datum_deg=tool_recipe.c0_datum_deg,
    )
    effective_recipe = tool_recipe.model_copy(
        update={
            "c0_datum_deg": float(tool_recipe.c0_datum_deg),
            "flute_c_angles_deg": [
                round(c_val - float(tool_recipe.c0_datum_deg), 6) for c_val in unwrapped_c
            ],
        }
    )

    # 3. Inspect grinding wheel front abrasive annulus at z = z_front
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

    d_eff = float(effective_recipe.effective_diameter_mm)
    r_tool = 0.5 * d_eff
    helix_deg = float(effective_recipe.helix_angle_deg)
    stickout = float(effective_recipe.effective_stickout_mm)

    # Keep collet clearance >= 7.0 mm above `c_spindle_er32` (`Z_work = 0`, advisory = 5.0 mm)
    z_hel_end = (
        stickout - max(0.85, 0.08 * d_eff)
        if cfg.cycle_mode == "complete_regrind"
        else stickout + 0.25
    )
    z_hel_start = max(7.0, stickout - float(effective_recipe.flute_length_mm))
    if z_hel_end - z_hel_start < 5.0:
        z_hel_start = max(6.2, z_hel_end - 6.0)

    p_deg = (
        float(targets.target_od_primary_clearance_deg or targets.target_primary_clearance_deg)
        if targets is not None
        else float(effective_recipe.primary_clearance_deg)
    )
    s_deg: Optional[float]
    if targets is not None:
        s_deg = (
            targets.target_od_secondary_clearance_deg
            if targets.target_od_secondary_clearance_deg is not None
            else targets.target_secondary_clearance_deg
        )
    else:
        s_deg = effective_recipe.secondary_clearance_deg
    land_w = (
        float(targets.target_od_land_width_mm or targets.target_land_width_mm)
        if targets is not None
        else float(effective_recipe.primary_land_width_mm)
    )

    # On 5-axis horizontal-B workhead, `B = +3.5 deg` provides clean axial back-relief on Primary &
    # Secondary facets while keeping the 15 mm wide straight 1A1 back corner strictly clear of adjacent flutes.
    b_helical_deg = 3.5 if has_b else 0.0
    q_hel_base = dict(q_zero)
    if has_b:
        q_hel_base["B"] = b_helical_deg

    is_sharp_dish = (
        wheel_recipe is not None and wheel_recipe.wheel_type.upper() in ("12V9", "4A2")
    )
    eff_max_block_c = (
        min(float(cfg.max_helical_block_c_deg), 4.5 if is_sharp_dish else 5.5)
        if (d_eff < 7.0 or is_sharp_dish)
        else float(cfg.max_helical_block_c_deg)
    )
    min_pitch_deg = _min_adjacent_flute_pitch_deg(unwrapped_c)
    helical_specs, phi_top_deg, cal_core_mm = _calibrate_helical_od_facets(
        solver,
        q_hel_base,
        w_solid,
        wheel_spec,
        z_front=z_front,
        r_front_outer=r_front_outer,
        d_eff=d_eff,
        stickout_mm=stickout,
        z_hel_start=z_hel_start,
        z_hel_end=z_hel_end,
        helix_deg=helix_deg,
        c_joint_sign=c_joint_sign,
        target_primary_deg=p_deg,
        target_secondary_deg=s_deg,
        target_land_mm=land_w,
        min_pitch_deg=min_pitch_deg,
        include_gullet=(cfg.include_gullet_pass and (not has_b)),
        max_block_c_deg=eff_max_block_c,
        cut_feed_mm_min=float(cfg.cut_feed_mm_min),
        max_steps_per_block=int(max_steps_per_block),
    )

    st_hel0 = solver.solve(q_hel_base, enforce_limits=False)
    r_wh_hel = st_hel0.mount_poses["workpiece"][:3, :3]
    t_wh_hel = st_hel0.mount_poses["workpiece"][:3, 3]
    r_wl_hel = st_hel0.link_poses["grinding_wheel"][:3, :3]
    t_wl_hel = st_hel0.link_poses["grinding_wheel"][:3, 3]

    jac_hel = np.zeros((3, 3), dtype=np.float64)
    g_hel0 = t_wl_hel - t_wh_hel
    for col_i, ax in enumerate(("X", "Y", "Z")):
        qp = dict(q_hel_base)
        qp[ax] = 1.0
        stp = solver.solve(qp, enforce_limits=False)
        jac_hel[:, col_i] = (
            stp.link_poses["grinding_wheel"][:3, 3] - stp.mount_poses["workpiece"][:3, 3]
        ) - g_hel0

    pr_top = math.radians(phi_top_deg)
    e_r_top = np.array([math.cos(pr_top), math.sin(pr_top), 0.0], dtype=np.float64)
    e_th_top = np.array([-math.sin(pr_top), math.cos(pr_top), 0.0], dtype=np.float64)
    e_z_wh = np.array([0.0, 0.0, 1.0], dtype=np.float64)

    def _solve_helical_xyz(
        vs_local: np.ndarray,
        u_mm: float,
        d_mm: float,
        z_work_mm: float,
    ) -> Tuple[float, float, float]:
        p_wh = (r_tool - d_mm) * e_r_top + u_mm * e_th_top + z_work_mm * e_z_wh
        p_wl0 = r_wl_hel @ vs_local + t_wl_hel
        p_wp0 = r_wh_hel @ p_wh + t_wh_hel
        sol = np.linalg.solve(jac_hel, p_wp0 - p_wl0)
        return (
            _clamp_within_limits(float(sol[0]), bounds_map.get("X"), margin=0.5),
            _clamp_within_limits(float(sol[1]), bounds_map.get("Y"), margin=0.5),
            _clamp_within_limits(float(sol[2]), bounds_map.get("Z"), margin=0.5),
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

    # 4. Stateful G-code & SMC604/606 PVT-ready segment emitter
    lines: List[str] = [
        f"(MachineSim Studio M13 Certified Helical OD & End-Gash CAM - {manifest.machine_id})",
        (
            f"(Mode: {cfg.cycle_mode} | Recipe: {effective_recipe.recipe_id} | D={d_eff:.3f}mm "
            f"| Helix={helix_deg:.2f}deg | Z={effective_recipe.num_flutes} | Pitch={effective_recipe.pitch_mode})"
        ),
        (
            f"(Wheel: {wheel_recipe.recipe_id if wheel_recipe else 'manifest_default'} "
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
        if helical_coupled and gcode_cmd == "G1":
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

    x_home = float(home.get("X", -100.0))
    y_home = float(home.get("Y", 0.0))
    z_home = float(home.get("Z", 60.0))

    _emit_move(
        gcode_cmd="G0",
        target_updates={"X": x_home, "Y": y_home, "Z": z_home},
        phase="home",
    )
    if has_b and abs(curr_axes.get("B", 0.0)) > 1e-7:
        _emit_move(gcode_cmd="G0", target_updates={"B": 0.0}, phase="rotary_index")

    c_first = unwrapped_c[0] if unwrapped_c else 0.0
    if abs(curr_axes.get("C", 0.0) - c_first) > 1e-7:
        _emit_move(
            gcode_cmd="G0",
            target_updates={"C": c_first},
            phase="rotary_index",
            flute_index=1,
        )

    # 5. Closed-loop virtual setter touch-off (`LTC0_TOOL_SETTER` -> `IN20` single-shot)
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

    rpm_cmd = int(wheel_recipe.recommended_rpm) if wheel_recipe is not None else 3500
    _emit_spindle(True, rpm=rpm_cmd)

    # 6A. Phase 2A: Coordinated `XYZ+C` Helical Peripheral OD Relief, Gullet & Tip End-Gash
    _emit_comment("--- Phase 2A: Coordinated XYZ+C Helical Peripheral OD & End-Gash ---")
    c_hel_starts = list(unwrapped_c)

    if has_b and abs(curr_axes.get("B", 0.0) - b_helical_deg) > 1e-7:
        if curr_axes["Z"] < z_home - 1.0:
            _emit_move(gcode_cmd="G0", target_updates={"Z": z_home}, phase="retract")
        _emit_move(
            gcode_cmd="G0",
            target_updates={"B": b_helical_deg},
            phase="rotary_index",
        )

    dc_stroke_total = compute_helical_delta_c_deg(z_hel_end - z_hel_start, helix_deg, d_eff)
    n_hel_blocks = max(
        4,
        int(math.ceil(abs(dc_stroke_total) / eff_max_block_c)),
    )
    z_lift_clear = _clamp_within_limits(
        max(z_home, 45.0), bounds_map.get("Z"), margin=1.0
    )
    gash_bottom_rim = _outer_rim_point_on_polygon(w_solid, z_front, r_front_outer, math.pi)

    for fl_idx, c_fl_start in enumerate(c_hel_starts, start=1):
        _emit_comment(
            f"Helical Flute {fl_idx}/{len(c_hel_starts)}: C_start={c_fl_start:.4f} -> "
            f"C_end={c_fl_start + dc_stroke_total:.4f} deg"
        )
        for spec in helical_specs:
            sub_sched = (
                [("gullet_pass", 0.0)]
                if spec.facet_kind == "gullet"
                else list(pass_schedule)
            )
            for p_idx, (p_phase, radial_backoff_mm) in enumerate(sub_sched, start=1):
                d_eff_pass = spec.d_anchor_mm - radial_backoff_mm
                qx_s, qy_s, qz_s = _solve_helical_xyz(
                    spec.wheel_contact_local, spec.u_anchor_mm, d_eff_pass, z_hel_start
                )
                qx_rdy, qy_rdy, qz_rdy = _solve_helical_xyz(
                    spec.wheel_contact_local, spec.u_anchor_mm, -3.5, z_hel_start
                )
                qz_retract = _clamp_within_limits(
                    max(z_lift_clear, qz_rdy + float(cfg.safe_retract_mm)),
                    bounds_map.get("Z"),
                    margin=1.0,
                )

                # Retract UP in +Z clear of workpiece OD before ANY C rewind or flute index
                if curr_axes["Z"] < qz_retract - 1e-5:
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"Z": qz_retract},
                        phase="retract",
                        flute_index=fl_idx,
                        facet_kind=spec.facet_kind,
                        pass_index=p_idx,
                    )
                if abs(curr_axes.get("C", 0.0) - c_fl_start) > 1e-7:
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"C": c_fl_start},
                        phase="rotary_index",
                        flute_index=fl_idx,
                        facet_kind=spec.facet_kind,
                        pass_index=p_idx,
                    )

                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"X": qx_rdy, "Y": qy_rdy},
                    phase="pre_approach",
                    flute_index=fl_idx,
                    facet_kind=spec.facet_kind,
                    pass_index=p_idx,
                )
                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"Z": qz_rdy},
                    phase="pre_approach",
                    flute_index=fl_idx,
                    facet_kind=spec.facet_kind,
                    pass_index=p_idx,
                )
                _emit_move(
                    gcode_cmd="G1",
                    target_updates={"X": qx_s, "Y": qy_s, "Z": qz_s},
                    phase="plunge_approach",
                    feed_mm_min=cfg.plunge_feed_mm_min,
                    flute_index=fl_idx,
                    facet_kind=spec.facet_kind,
                    pass_index=p_idx,
                )

                n_blk = (
                    max(3, n_hel_blocks // 2)
                    if p_phase == "rough_pass"
                    else n_hel_blocks
                )
                for b_i in range(1, n_blk + 1):
                    frac = float(b_i) / float(n_blk)
                    z_cur = z_hel_start + frac * (z_hel_end - z_hel_start)
                    c_cur = c_fl_start + compute_helical_delta_c_deg(
                        z_cur - z_hel_start, helix_deg, d_eff
                    )
                    qx_c, qy_c, qz_c = _solve_helical_xyz(
                        spec.wheel_contact_local, spec.u_anchor_mm, d_eff_pass, z_cur
                    )
                    _emit_move(
                        gcode_cmd="G1",
                        target_updates={"X": qx_c, "Y": qy_c, "Z": qz_c, "C": c_cur},
                        phase=p_phase,
                        feed_mm_min=cfg.cut_feed_mm_min,
                        flute_index=fl_idx,
                        facet_kind=spec.facet_kind,
                        pass_index=p_idx,
                        helical_coupled=True,
                    )

                if has_b:
                    qx_po, qy_po, qz_po = _solve_helical_xyz(
                        spec.wheel_contact_local, spec.u_anchor_mm, -2.5, z_hel_end
                    )
                    _emit_move(
                        gcode_cmd="G1",
                        target_updates={"X": qx_po, "Y": qy_po, "Z": qz_po},
                        phase="retract",
                        feed_mm_min=min(1200.0, cfg.cut_feed_mm_min * 2.5),
                        flute_index=fl_idx,
                        facet_kind=spec.facet_kind,
                        pass_index=p_idx,
                    )
                qz_end_lift = _clamp_within_limits(
                    max(z_lift_clear, curr_axes["Z"] + float(cfg.safe_retract_mm)),
                    bounds_map.get("Z"),
                    margin=1.0,
                )
                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"Z": qz_end_lift},
                    phase="retract",
                    flute_index=fl_idx,
                    facet_kind=spec.facet_kind,
                    pass_index=p_idx,
                )

        # Optional coordinated `XYZ+C` End-Gash pass localized at tip gullet valley (`z >= stickout - 0.70`)
        if cfg.include_end_gash:
            z_gash_start = stickout - 0.65
            z_gash_end = stickout - 0.10 if cfg.cycle_mode == "complete_regrind" else stickout + 0.30
            gash_offset_deg = min(42.0, 0.46 * min_pitch_deg)
            c_gash_start = round(
                c_fl_start
                + compute_helical_delta_c_deg(z_gash_start - z_hel_start, helix_deg, d_eff)
                - gash_offset_deg / c_joint_sign,
                5,
            )
            c_gash_end = round(
                c_gash_start + compute_helical_delta_c_deg(z_gash_end - z_gash_start, helix_deg, d_eff),
                5,
            )
            d_gash = 0.18 * r_tool
            gash_rim = _outer_rim_point_on_polygon(
                w_solid,
                z_front,
                r_front_outer,
                math.atan2(
                    -float(((r_wh_hel.T @ r_wl_hel).T @ e_r_top)[1]),
                    -float(((r_wh_hel.T @ r_wl_hel).T @ e_r_top)[0]),
                ),
            )
            qx_gs, qy_gs, qz_gs = _solve_helical_xyz(gash_rim, 0.0, d_gash, z_gash_start)
            qx_ge, qy_ge, qz_ge = _solve_helical_xyz(gash_rim, 0.0, d_gash, z_gash_end)
            qx_gr, qy_gr, qz_gr = _solve_helical_xyz(gash_rim, 0.0, -3.5, z_gash_start)

            if abs(curr_axes.get("C", 0.0) - c_gash_start) > 1e-7:
                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"C": c_gash_start},
                    phase="rotary_index",
                    flute_index=fl_idx,
                    facet_kind="gash",
                )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"X": qx_gr, "Y": qy_gr},
                phase="pre_approach",
                flute_index=fl_idx,
                facet_kind="gash",
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"Z": qz_gr},
                phase="pre_approach",
                flute_index=fl_idx,
                facet_kind="gash",
            )
            _emit_move(
                gcode_cmd="G1",
                target_updates={"X": qx_gs, "Y": qy_gs, "Z": qz_gs},
                phase="plunge_approach",
                feed_mm_min=cfg.plunge_feed_mm_min,
                flute_index=fl_idx,
                facet_kind="gash",
            )
            _emit_move(
                gcode_cmd="G1",
                target_updates={"X": qx_ge, "Y": qy_ge, "Z": qz_ge, "C": c_gash_end},
                phase="gash_pass",
                feed_mm_min=cfg.cut_feed_mm_min,
                flute_index=fl_idx,
                facet_kind="gash",
                helical_coupled=True,
            )
            if has_b:
                qx_gp, qy_gp, qz_gp = _solve_helical_xyz(gash_rim, 0.0, -2.5, z_gash_end)
                _emit_move(
                    gcode_cmd="G1",
                    target_updates={"X": qx_gp, "Y": qy_gp, "Z": qz_gp},
                    phase="retract",
                    feed_mm_min=min(1200.0, cfg.cut_feed_mm_min * 2.5),
                    flute_index=fl_idx,
                    facet_kind="gash",
                )
            qz_g_lift = _clamp_within_limits(
                max(z_lift_clear, curr_axes["Z"] + float(cfg.safe_retract_mm)),
                bounds_map.get("Z"),
                margin=1.0,
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"Z": qz_g_lift},
                phase="retract",
                flute_index=fl_idx,
                facet_kind="gash",
            )

    # 6B. Optional Phase 2B: End-Face Primary & Secondary Relief (`Complete Regrind Cycle`)
    endface_flute_c_list = list(unwrapped_c)
    if cfg.cycle_mode == "complete_regrind":
        _emit_comment("--- Phase 2B: Complete Regrind End-Face Relief Passes ---")
        _emit_move(
            gcode_cmd="G0",
            target_updates={"Z": z_home},
            phase="retract",
        )
        _emit_move(
            gcode_cmd="G0",
            target_updates={"X": x_home, "Y": y_home},
            phase="retract",
        )

        # Align End-Face C angles monotonically above current C so cutting edges meet at z = stickout!
        dc_to_tip = compute_helical_delta_c_deg(stickout - z_hel_start, helix_deg, d_eff)
        phi_ef_align = 180.0 if has_b else _infer_4axis_workhead_ref_azimuth_deg(manifest, solver)[0]
        align_shift = (phi_ef_align - phi_top_deg) / c_joint_sign
        ef_c_aligned: List[float] = []
        min_c_floor = float(curr_axes.get("C", 0.0))
        for c_fl_s in c_hel_starts:
            cand = c_fl_s + dc_to_tip + align_shift
            prev = ef_c_aligned[-1] if ef_c_aligned else min_c_floor
            while cand < prev - 1e-6:
                cand += 360.0
            ef_c_aligned.append(round(cand, 6))
        endface_flute_c_list = ef_c_aligned

        r_slice = (
            float(targets.slice_radius_mm)
            if (targets is not None and targets.slice_radius_mm is not None)
            else 0.375 * d_eff
        )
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

        if has_b:
            rim_margin = min(0.45, max(0.18, 0.28 * r_slice))
            r_rim_safe = max(r_front_inner + 0.35, r_front_outer - rim_margin)
            ef_wheel_local = np.array([-r_rim_safe, 0.0, z_front], dtype=np.float64)
            facet_defs_5ax: List[Tuple[Literal["primary", "secondary", "gullet"], float, np.ndarray]] = [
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
                u_tert_ef = 2.25 * ef_land_w
                b_tert_ef = min(48.0, max(38.0, helix_deg + 3.0, s_val_ef + 14.0))
                z_tert_ef = z_kink_ef - (u_tert_ef - ef_land_w) * math.tan(math.radians(s_val_ef))
                facet_defs_5ax.append(
                    (
                        "gullet",
                        b_tert_ef,
                        np.array([-r_slice, -u_tert_ef, z_tert_ef], dtype=np.float64),
                    )
                )
            y_sweep_span = max(2.5, u_chord + 0.8)

            for fl_idx, c_cmd in enumerate(endface_flute_c_list, start=1):
                _emit_comment(f"End-Face Flute {fl_idx}/{len(endface_flute_c_list)}: C={c_cmd:.4f} deg")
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
                    ef_sub_sched = (
                        [("gullet_pass", 0.0)]
                        if f_kind == "gullet"
                        else list(pass_schedule)
                    )
                    for p_idx, (p_phase, backoff_mm) in enumerate(ef_sub_sched, start=1):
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
                        # Feed-retract strictly outside the tilted workpiece envelope before any G0 rapid!
                        _emit_move(
                            gcode_cmd="G1",
                            target_updates={"X": qx_ready},
                            phase="retract",
                            feed_mm_min=min(1200.0, cfg.cut_feed_mm_min * 2.5),
                            flute_index=fl_idx,
                            facet_kind=f_kind,
                            pass_index=p_idx,
                        )
                        if p_idx == len(ef_sub_sched) and f_idx == len(facet_defs_5ax) - 1:
                            _emit_move(
                                gcode_cmd="G0",
                                target_updates={"X": qx_safe_idx},
                                phase="retract",
                                flute_index=fl_idx,
                                facet_kind=f_kind,
                                pass_index=p_idx,
                            )
        else:
            phi_wh_ef, c_sign_ef = _infer_4axis_workhead_ref_azimuth_deg(manifest, solver)
            phi_ef_rad = math.radians(phi_wh_ef)
            n_wh_ef = np.array([math.cos(phi_ef_rad), math.sin(phi_ef_rad), 0.0], dtype=np.float64)
            u_wh_ef = np.array([-math.sin(phi_ef_rad), math.cos(phi_ef_rad), 0.0], dtype=np.float64)
            u_w_ef = tw_zero[:3, :3] @ u_wh_ef
            n_w_ef = tw_zero[:3, :3] @ n_wh_ef
            sign_wx_u = 1.0 if float(np.dot(tg_zero[:3, 0], u_w_ef)) >= 0.0 else -1.0
            sign_wy_n = 1.0 if float(np.dot(tg_zero[:3, 1], n_w_ef)) >= 0.0 else -1.0
            ef_wheel_4ax = _extract_exact_4axis_wheel_contact_local(
                w_solid,
                z_front=z_front,
                r_front_inner=r_front_inner,
                r_front_outer=r_front_outer,
                r_slice=r_slice,
                sign_wheel_x_in_u=sign_wx_u,
                sign_wheel_y_in_n=sign_wy_n,
            )
            n_face_w = (-tg_zero[:3, 2]) if use_z_max else tg_zero[:3, 2]
            head_alpha_deg = math.degrees(
                math.atan2(
                    abs(float(np.dot(n_face_w, u_w_ef))),
                    max(1e-9, abs(float(np.dot(n_face_w, work_z_w)))),
                )
            )
            p_eff_4 = max(head_alpha_deg, ef_p_deg)
            facet_defs_4ax: List[Tuple[Literal["primary", "secondary", "gullet"], float, float, float]] = [
                ("primary", p_eff_4, -0.35, z_apex_clean + 0.35 * math.tan(math.radians(p_eff_4))),
            ]
            if ef_s_deg is not None and float(ef_s_deg) > ef_p_deg + 0.2:
                s_val_4 = max(head_alpha_deg + 0.5, float(ef_s_deg))
                z_kink_4 = z_apex_clean - ef_land_w * math.tan(math.radians(p_eff_4))
                facet_defs_4ax.append(("secondary", s_val_4, ef_land_w, z_kink_4))
                u_tert_4 = 2.25 * ef_land_w
                a_tert_4 = min(48.0, max(38.0, helix_deg + 3.0, s_val_4 + 14.0))
                z_tert_4 = z_kink_4 - (u_tert_4 - ef_land_w) * math.tan(math.radians(s_val_4))
                facet_defs_4ax.append(("gullet", a_tert_4, u_tert_4, z_tert_4))
            u_end_4ax = u_chord + 0.85
            for fl_idx, c_cmd in enumerate(endface_flute_c_list, start=1):
                phi_fl_deg = (phi_wh_ef - c_sign_ef * c_cmd) % 360.0
                phi_fl_rad = math.radians(phi_fl_deg)
                origin_fl = np.array(
                    [r_slice * math.cos(phi_fl_rad), r_slice * math.sin(phi_fl_rad), stickout],
                    dtype=np.float64,
                )
                u_fl = np.array([-math.sin(phi_fl_rad), math.cos(phi_fl_rad), 0.0], dtype=np.float64)
                v_fl = np.array([0.0, 0.0, 1.0], dtype=np.float64)
                for f_idx, (f_kind, a_deg, u_s, v_s) in enumerate(facet_defs_4ax):
                    v_e = v_s - (u_end_4ax - u_s) * math.tan(math.radians(a_deg))
                    qx_s, qy_s, qz_s = _solve_xyz_for_contact(
                        solver, {"C": c_cmd}, ef_wheel_4ax, origin_fl + u_s * u_fl + (v_s - stickout) * v_fl
                    )
                    qx_e, qy_e, qz_e = _solve_xyz_for_contact(
                        solver, {"C": c_cmd}, ef_wheel_4ax, origin_fl + u_end_4ax * u_fl + (v_e - stickout) * v_fl
                    )
                    qx_safe_idx = _clamp_within_limits(
                        min(qx_s, qx_e) - float(cfg.safe_retract_mm), bounds_map.get("X"), margin=1.0
                    )
                    if curr_axes["X"] > qx_safe_idx + 1e-6:
                        _emit_move(
                            gcode_cmd="G0",
                            target_updates={"X": qx_safe_idx},
                            phase="retract",
                            flute_index=fl_idx,
                            facet_kind=f_kind,
                        )
                    if f_idx == 0 and abs(curr_axes.get("C", 0.0) - c_cmd) > 1e-7:
                        _emit_move(
                            gcode_cmd="G0",
                            target_updates={"C": c_cmd},
                            phase="rotary_index",
                            flute_index=fl_idx,
                            facet_kind=f_kind,
                        )
                    _emit_move(
                        gcode_cmd="G0",
                        target_updates={"X": qx_safe_idx, "Y": qy_s, "Z": qz_s},
                        phase="pre_approach",
                        flute_index=fl_idx,
                        facet_kind=f_kind,
                    )
                    ef_sub_4 = (
                        [("gullet_pass", 0.0)]
                        if f_kind == "gullet"
                        else list(pass_schedule)
                    )
                    for p_idx, (p_phase, backoff_mm) in enumerate(ef_sub_4, start=1):
                        if p_idx > 1:
                            _emit_move(
                                gcode_cmd="G0",
                                target_updates={"Y": qy_s, "Z": qz_s},
                                phase="pre_approach",
                                flute_index=fl_idx,
                                facet_kind=f_kind,
                                pass_index=p_idx,
                            )
                        _emit_move(
                            gcode_cmd="G1",
                            target_updates={"X": qx_s - backoff_mm},
                            phase="plunge_approach",
                            feed_mm_min=cfg.plunge_feed_mm_min,
                            flute_index=fl_idx,
                            facet_kind=f_kind,
                            pass_index=p_idx,
                        )
                        _emit_move(
                            gcode_cmd="G1",
                            target_updates={"X": qx_e - backoff_mm, "Y": qy_e, "Z": qz_e},
                            phase=p_phase,
                            feed_mm_min=cfg.cut_feed_mm_min,
                            flute_index=fl_idx,
                            facet_kind=f_kind,
                            pass_index=p_idx,
                        )
                        _emit_move(
                            gcode_cmd="G0",
                            target_updates={"X": qx_safe_idx},
                            phase="retract",
                            flute_index=fl_idx,
                            facet_kind=f_kind,
                            pass_index=p_idx,
                        )

    # 7. Safe spindle stop & return home (retract XYZ to home BEFORE resetting B=0!)
    _emit_spindle(False)
    if curr_axes["Z"] < z_home - 1e-6:
        _emit_move(gcode_cmd="G0", target_updates={"Z": z_home}, phase="return_home")
    _emit_move(
        gcode_cmd="G0",
        target_updates={"X": x_home, "Y": y_home, "Z": z_home},
        phase="return_home",
    )
    if has_b and abs(curr_axes.get("B", 0.0)) > 1e-7:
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
        feed_metric_policy="helical_contact_arc_mm_pvt",
        c0_datum_deg=round(float(effective_recipe.c0_datum_deg), 6),
        unwrapped_flute_c_deg=unwrapped_c,
        axis_limits=axis_limits,
        total_segments=len(segments),
        total_cycle_time_s=total_time_s,
        segments=segments,
    )

    # 8. Build multi-height radial (+ optional end-face) certification targets & run gate
    hel_span = z_hel_end - z_hel_start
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
            "check_endface_metrology": (cfg.cycle_mode == "complete_regrind"),
            "endface_flute_c_deg": list(endface_flute_c_list),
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
            "target_core_diameter_mm": (
                base_targets.target_core_diameter_mm
                if base_targets.target_core_diameter_mm is not None
                else round(cal_core_mm, 5)
            ),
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
        }
    )

    cert_report, stl_bytes, md_text, cert_frames, cert_plugin = run_grinder_cam_certification(
        gcode_text,
        manifest,
        machine_dir=base_dir,
        program_name=resolved_prog_name,
        tool_recipe=effective_recipe,
        wheel_recipe=wheel_recipe,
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

    return HelicalRegrindSynthesisResult(
        gcode_text=gcode_text,
        smc606_plan=smc606_plan,
        params=cfg,
        certification_report=cert_report,
        stl_bytes=stl_bytes,
        markdown_report=md_text,
        frames=cert_frames,
        plugin=cert_plugin,
    )
