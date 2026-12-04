"""Parametric Fluting-from-Solid & Core-Taper Gullet CAM Synthesizer + Multi-Wheel Complete Tool Cycle (M15.1).

Synthesizes collision-free, gouge-free helical chip-flute grinding directly from a solid cylindrical
blank (`Fluting-from-Solid`) and unified Multi-Wheel Complete Tool Manufacturing cycles
(`Blank -> Probe LTC0/IN20 -> T1 Fluting-from-Solid -> Safe M5/Retract -> T2 M6 -> Helical OD + End-Face /
Corner-Radius / Ball-Nose`) for:
- `custom_5axis_xyzbc_grinder` (5-axis `XY+B+C / Z`, `SMC606-BAS`)
- `mr_ae20_4axis_grinder` (4-axis `XY+C / Z`, `SMC604-BAS`, via in-memory manual wheelhead swivel setup)

Core Industrial Guarantees:
1. Exact Helical Pitch Law (`ΔC = 360° * ΔZ_tool * tan(helix_angle) / (π * D_eff)`) with strictly
   monotonic positive `C` unwrap (`+358°` stays `+358°`, never `-2°`).
2. Parametric Radial Rake / Hook Angle (`target_radial_rake_deg = -5°..+18°`) and linear axial
   Core-Taper schedule (`core_diameter_start_mm -> core_diameter_end_mm` / `core_taper_deg`) across
   `Ø4–20 mm`, `2/3/4+` equal & `[0, 85, 180, 265] + C0` unequal flutes, and wear-compensated
   `1A1`, `11V9`, `12V9` wheels.
3. Safe Multi-Wheel Orchestration (`M5` spindle stop + retracted swap station before `Tn M6`)
   certified end-to-end (`verdict == "PASS"`, watertight 2-manifold STL, `allow_live_hardware=False`).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

import manifold3d as m3d
import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator

from machine_sim.cam.ballnose_5axis_synthesizer import (
    BallNoseCamParams,
    synthesize_ballnose_5axis_cam,
)
from machine_sim.cam.endface_synthesizer import (
    ControllerFamily,
    EndfaceCamParams,
    SegmentPhase,
    Smc606MotionPlan,
    Smc606MotionSegment,
    _bounded_limits_map,
    _build_multipass_schedule,
    _clamp_within_limits,
    _infer_4axis_workhead_ref_azimuth_deg,
    _solve_collision_free_setter_probe,
    compute_helical_t_profile_timing,
    compute_t_profile_timing,
    default_axis_limits_for_manifest,
    synthesize_endface_cam,
    unwrap_flute_c_angles_deg,
)
from machine_sim.cam.helical_flute_synthesizer import (
    HelicalRegrindParams,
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
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import (
    LinkSolid,
    build_link_solid,
    build_workpiece_blank_solid,
)
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import (
    GeometrySpec,
    MachineManifest,
    RevolvedProfileGeometrySpec,
)
from machine_sim.core.virtual_sensors import VirtualSensorEngine
from machine_sim.drivers.trajectory_player import (
    WORKPIECE_ID,
    FrameRecord,
    home_axes_for_manifest,
)
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin
from machine_sim.tooling.tool_library import build_tool_link_solid, tool_to_geometry_spec

FlutingCycleMode = Literal["fluting_from_solid", "complete_tool_multiwheel"]
EndGeometryMode = Literal["flat_end", "corner_radius", "ball_nose", "corner_chamfer"]


class FlutingFromSolidParams(BaseModel):
    """Process, rake & core-taper parameters for Fluting-from-Solid and Multi-Wheel Complete Tool CAM."""

    model_config = ConfigDict(extra="ignore")

    cycle_mode: FlutingCycleMode = "fluting_from_solid"
    end_geometry_mode: EndGeometryMode = "flat_end"
    target_radial_rake_deg: float = Field(default=10.0)
    core_diameter_start_mm: Optional[float] = Field(default=None, gt=0.0)
    core_diameter_end_mm: Optional[float] = Field(default=None, gt=0.0)
    core_taper_deg: float = Field(default=0.0, ge=-5.0, le=8.0)
    flute_length_mm: Optional[float] = Field(default=None, gt=2.0, le=80.0)
    corner_radius_mm: Optional[float] = Field(default=None, gt=0.0, le=10.0)
    chamfer_width_mm: float = Field(default=0.75, ge=0.15, le=3.5)
    chamfer_angle_deg: float = Field(default=45.0, ge=15.0, le=75.0)
    allow_4axis_manual_swivel_setup: bool = True
    manual_wheelhead_swivel_deg: Optional[float] = Field(default=None, ge=-80.0, le=80.0)
    rough_stock_mm: float = Field(default=0.12, ge=0.0, le=2.5)
    rough_passes: int = Field(default=2, ge=0, le=25)
    finish_passes: int = Field(default=1, ge=1, le=15)
    spark_out_passes: int = Field(default=1, ge=0, le=10)
    cut_feed_mm_min: float = Field(default=220.0, gt=1.0, le=10000.0)
    plunge_feed_mm_min: float = Field(default=110.0, gt=1.0, le=5000.0)
    rapid_linear_mm_min: float = Field(default=3000.0, gt=10.0, le=30000.0)
    rotary_index_deg_s: float = Field(default=90.0, gt=1.0, le=720.0)
    probe_feed_mm_min: float = Field(default=60.0, gt=1.0, le=600.0)
    safe_retract_mm: float = Field(default=15.0, ge=2.0, le=80.0)
    tacc_s: float = Field(default=0.08, gt=0.0, le=5.0)
    tdec_s: float = Field(default=0.08, gt=0.0, le=5.0)
    include_setter_probe: bool = True
    include_end_gash: bool = True
    max_helical_block_c_deg: float = Field(default=12.0, ge=1.5, le=20.0)

    @model_validator(mode="before")
    @classmethod
    def _normalize_cycle_aliases(cls, data: Any) -> Any:
        if isinstance(data, Mapping):
            out = dict(data)
            cm = str(out.get("cycle_mode") or "").strip().lower()
            if cm in ("complete_tool", "multiwheel_complete_tool"):
                out["cycle_mode"] = "complete_tool_multiwheel"
            return out
        return data

    @model_validator(mode="after")
    def _validate_rake_bounds(self) -> "FlutingFromSolidParams":
        rk = float(self.target_radial_rake_deg)
        if not math.isfinite(rk) or rk < -5.0 - 1e-6 or rk > 18.0 + 1e-6:
            raise ValueError(
                f"target_radial_rake_deg must lie within [-5.0, +18.0] deg, got {self.target_radial_rake_deg}"
            )
        return self


@dataclass
class FlutingFromSolidSynthesisResult:
    """Bundled output of `synthesize_fluting_from_solid_cam`."""

    gcode_text: str
    smc606_plan: Smc606MotionPlan
    params: FlutingFromSolidParams
    effective_manifest: MachineManifest
    wheel_pockets: Dict[str, GrinderWheelRecipe]
    certification_report: GrinderCertificationReport
    stl_bytes: bytes
    markdown_report: str
    frames: List[FrameRecord]
    plugin: GrindingSubtractivePlugin


@dataclass(frozen=True)
class _CalibratedFlutePassSetup:
    b_deg: float
    z_contact_local: float
    psi_wheel_deg: float
    phi_contact_deg: float
    r_cmd_base_mm: float
    d_alpha_bias_deg: float
    s_radial_bias_mm: float
    p_xy_mid: np.ndarray
    z_contact_shift_mm: float
    u_min_cut_mm: float
    u_max_cut_mm: float
    forward_overhang_mm: float
    z_pass_start_mm: float
    z_pass_end_mm: float
    z_core_tip_mm: float
    tan_core_gain: float
    core_cmd_gain: float
    tan_dir_xy: np.ndarray
    retract_dir_xy: np.ndarray
    wheel_contact_local: np.ndarray
    phi_top_deg: float
    delta_c_align_deg: float
    ef_dtheta_deg: float
    calibrated_rake_deg: float
    calibrated_core_mid_mm: float
    phi_core_gain: float = 0.0


def _resolve_4axis_swiveled_manifest(
    manifest: MachineManifest,
    helix_deg: float,
    explicit_swivel_deg: Optional[float],
    target_rake_deg: float = 10.0,
) -> Tuple[MachineManifest, float]:
    """Build an in-memory manual wheelhead swivel setup manifest for 4-axis fluting (never touches disk)."""
    sgn_h = -1.0 if helix_deg < 0.0 else 1.0
    abs_h = max(15.0, min(60.0, abs(float(helix_deg))))
    swivel_ref = (
        89.2
        if float(target_rake_deg) > 16.5
        else (87.2 if (float(target_rake_deg) > 14.5 or abs_h >= 34.0) else 84.0)
    )
    swivel_deg = (
        float(explicit_swivel_deg)
        if explicit_swivel_deg is not None
        else round(-sgn_h * max(32.0, min(64.0, swivel_ref - abs_h)), 4)
    )
    raw = manifest.model_dump()
    found = False
    for j_dict in raw.get("joints", []):
        if j_dict.get("id") == "J_Wheel_Mount" or j_dict.get("child") == "grinding_wheel":
            rpy = list(j_dict.get("origin_rpy", [0.0, -90.0, 0.0]))
            rpy[2] = round(float(rpy[2]) + swivel_deg, 5)
            j_dict["origin_rpy"] = rpy
            found = True
            break
    if not found:
        for j_dict in raw.get("joints", []):
            if j_dict.get("id") == "J_Workhead_Mount" or j_dict.get("child") == "c_workhead":
                rpy = list(j_dict.get("origin_rpy", [0.0, 90.0, 0.0]))
                rpy[2] = round(float(rpy[2]) + swivel_deg, 5)
                j_dict["origin_rpy"] = rpy
                found = True
                break
    if not found:
        raise ValueError(
            f"4-axis grinder '{manifest.machine_id}' has no wheel/workhead mount joint for manual_swivel setup."
        )
    return MachineManifest.model_validate(raw), swivel_deg


def _extract_outer_cone_params(
    wheel_spec: Optional[GeometrySpec],
    r_fallback: float,
    z_min: float,
    z_max: float,
) -> Tuple[float, float, float]:
    """Extract fast SIMD outer cone law `r_lim(z) = min(r_max, r_at_zmin + slope * (z - z_min))`."""
    if isinstance(wheel_spec, RevolvedProfileGeometrySpec) and len(wheel_spec.profile_rz) >= 3:
        pts = [(float(r), float(z)) for r, z in wheel_spec.profile_rz]
        r_max = max(r for r, _ in pts)
        z_lo_pts = [r for r, z in pts if abs(z - z_min) <= 0.08]
        r_at_zmin = max(z_lo_pts) if z_lo_pts else r_max
        top_zs = [z for r, z in pts if r >= 0.992 * r_max]
        z_knee = min(top_zs) if top_zs else z_max
        slope = (
            (r_max - r_at_zmin) / max(1e-6, z_knee - z_min)
            if (z_knee > z_min + 1e-4 and r_max > r_at_zmin + 1e-4)
            else 0.0
        )
        return float(r_at_zmin), float(r_max), float(slope)
    return float(r_fallback), float(r_fallback), 0.0


def _rim_point_at_z_contact(
    wheel_solid: LinkSolid,
    z_contact: float,
    r_outer_at_z: float,
    psi_rad: float,
) -> np.ndarray:
    """Return exact vertex-aligned point on the tessellated wheel rim at `z = z_contact`."""
    return _outer_rim_point_on_polygon(wheel_solid, z_contact, r_outer_at_z, psi_rad)


def _find_ccw_cutting_edge_azimuth_deg(
    loop_xy: np.ndarray,
    r_tool: float,
) -> Optional[float]:
    """Locate the true cutting-edge apex (`-theta` gullet -> `+theta` untouched OD) along the ordered perimeter."""
    if loop_xy.ndim != 2 or len(loop_xy) < 6:
        return None
    # Ensure CCW perimeter traversal (`signed_area > 0`) so hooked pockets never scramble polar sort order
    x = loop_xy[:, 0]
    y = loop_xy[:, 1]
    area2 = float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
    pts = loop_xy[::-1] if area2 < 0.0 else loop_xy
    rads = np.hypot(pts[:, 0], pts[:, 1])
    od_tol = max(0.028, 0.012 * r_tool)
    is_od = rads >= (r_tool - od_tol)
    if np.all(is_od) or (not np.any(is_od)):
        return None

    # Find longest contiguous `~is_od` gullet run; its CCW exit (`~is_od[k-1] & is_od[k]`) is the cutting edge!
    first_od = int(np.where(is_od)[0][0])
    od_roll = np.roll(is_od, -first_od)
    pts_roll = np.roll(pts, -first_od, axis=0)
    best_run_len = 0
    best_exit_idx: Optional[int] = None
    cur_len = 0
    n_p = len(od_roll)
    for i_p in range(n_p):
        if not od_roll[i_p]:
            cur_len += 1
        elif cur_len > 0:
            if cur_len > best_run_len:
                best_run_len = cur_len
                best_exit_idx = i_p
            cur_len = 0
    if cur_len > best_run_len:
        best_run_len = cur_len
        best_exit_idx = 0
    if best_exit_idx is None or best_run_len < 1:
        return None
    edge_pt = pts_roll[best_exit_idx % n_p]
    return float(math.degrees(math.atan2(float(edge_pt[1]), float(edge_pt[0]))) % 360.0)


def _measure_ef_rake_dtheta_deg(
    loop_xy: np.ndarray,
    r_tool: float,
    theta_edge_deg: float,
    r_ef: float,
) -> float:
    """Measure azimuth shift `theta(r_ef) - theta_edge_deg` along the ground rake face down to `r_ef`."""
    if loop_xy.ndim != 2 or len(loop_xy) < 6 or r_ef >= r_tool - 1e-4:
        return 0.0
    x = loop_xy[:, 0]
    y = loop_xy[:, 1]
    area2 = float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
    pts = loop_xy[::-1] if area2 < 0.0 else loop_xy
    rads = np.hypot(pts[:, 0], pts[:, 1])
    if float(np.min(rads)) >= r_ef - 0.05:
        return 0.0
    angs = np.degrees(np.arctan2(pts[:, 1], pts[:, 0])) % 360.0
    diffs = np.abs(((angs - theta_edge_deg + 180.0) % 360.0) - 180.0)
    od_mask = rads >= (r_tool - max(0.035, 0.015 * r_tool))
    cand_idxs = np.where(od_mask)[0]
    if len(cand_idxs) == 0:
        return 0.0
    edge_idx = int(cand_idxs[int(np.argmin(diffs[cand_idxs]))])
    n_p = len(pts)
    for step_back in range(n_p // 2):
        i_hi = (edge_idx - step_back) % n_p
        i_lo = (edge_idx - step_back - 1) % n_p
        r_hi = float(rads[i_hi])
        r_lo = float(rads[i_lo])
        if r_hi >= r_ef > r_lo and (r_hi - r_lo) > 1e-6:
            frac = (r_hi - r_ef) / (r_hi - r_lo)
            pt_ef = pts[i_hi] + frac * (pts[i_lo] - pts[i_hi])
            th_ef = math.degrees(math.atan2(float(pt_ef[1]), float(pt_ef[0]))) % 360.0
            dth = ((th_ef - theta_edge_deg + 180.0) % 360.0) - 180.0
            return float(max(dth + 1.65, 1.65 if dth > -0.8 else dth + 1.4))
    return 0.0


def _measure_ccw_gullet_span_deg(
    loop_xy: np.ndarray,
    r_outer: float,
    theta_edge_deg: float,
) -> float:
    """Measure `-theta` angular span of the ground gullet void from `theta_edge_deg`."""
    if loop_xy.ndim != 2 or len(loop_xy) < 6:
        return 360.0
    radii = np.hypot(loop_xy[:, 0], loop_xy[:, 1])
    angs = np.degrees(np.arctan2(loop_xy[:, 1], loop_xy[:, 0])) % 360.0
    rel_gullet = (float(theta_edge_deg) - angs) % 360.0
    cut_mask = (
        (radii < float(r_outer) - max(0.045, 0.010 * float(r_outer)))
        & (rel_gullet > 0.5)
        & (rel_gullet < 345.0)
    )
    if not np.any(cut_mask):
        return 0.0
    return float(np.max(rel_gullet[cut_mask]))


def _calibrate_fluting_from_solid_setup(
    manifest: MachineManifest,
    solver: KinematicTreeSolver,
    collision: CollisionEngine,
    wheel_solid: LinkSolid,
    wheel_spec: Optional[GeometrySpec],
    wheel_recipe: Optional[GrinderWheelRecipe],
    *,
    d_eff: float,
    stickout_mm: float,
    z_hel_start: float,
    z_hel_end: float,
    z_tip_core_ref: float,
    preserve_tip_cap: bool = False,
    is_ball_nose_cap: bool = False,
    preserve_od_for_relief: bool = False,
    helix_deg: float,
    c_joint_sign: float,
    target_rake_deg: float,
    core_start_mm: float,
    core_end_mm: float,
    min_pitch_deg: float,
    bounds_map: Mapping[str, Tuple[float, float]],
    cut_feed_mm_min: float = 220.0,
    max_block_c_deg: float = 7.5,
    max_steps_per_block: int = 4,
) -> _CalibratedFlutePassSetup:
    """Two-stage (vectorized continuous-clearance 3D envelope + exact `manifold3d` slab) fluting solver."""
    has_b = "B" in manifest.axis_mapping
    r_t = 0.5 * d_eff
    core_mid_mm = 0.5 * (core_start_mm + core_end_mm)
    r_core_mid = 0.5 * core_mid_mm

    q_zero = {ax: 0.0 for ax in manifest.axis_mapping}
    st_zero = solver.solve(q_zero, enforce_limits=False)
    up_wh0 = st_zero.mount_poses["workpiece"][:3, :3].T @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
    phi_top_deg = math.degrees(math.atan2(float(up_wh0[1]), float(up_wh0[0]))) % 360.0

    w_verts = wheel_solid.trimesh.vertices
    z_min_w = float(np.min(w_verts[:, 2]))
    z_max_w = float(np.max(w_verts[:, 2]))
    w_type = wheel_recipe.wheel_type.upper() if wheel_recipe is not None else "1A1"

    front_band = w_verts[np.abs(w_verts[:, 2] - z_max_w) <= 0.06]
    r_zmax = (
        float(np.max(np.hypot(front_band[:, 0], front_band[:, 1])))
        if len(front_band)
        else 0.5 * float(np.ptp(w_verts[:, 0]))
    )
    back_band = w_verts[np.abs(w_verts[:, 2] - z_min_w) <= 0.06]
    r_zmin = float(np.max(np.hypot(back_band[:, 0], back_band[:, 1]))) if len(back_band) else r_zmax

    r_at_zmin, r_max_outer, cone_slope = _extract_outer_cone_params(
        wheel_spec, max(r_zmax, r_zmin), z_min_w, z_max_w
    )
    # Extract hollow cup/dish inner wall (`11V9` / `12V9`) so Stage A models rim-cutting accurately
    z_web_in, r_in_web, in_slope = 0.0, 0.0, 0.0
    if isinstance(wheel_spec, RevolvedProfileGeometrySpec) and len(wheel_spec.profile_rz) >= 5:
        pts_rz = [(float(r), float(z)) for r, z in wheel_spec.profile_rz]
        top_rs = sorted(r for r, z in pts_rz if abs(z - z_max_w) <= 0.08)
        if len(top_rs) >= 2 and top_rs[0] > 0.35 * r_max_outer:
            r_in_top = top_rs[0]
            bore_r = min(r for r, _ in pts_rz)
            web_zs = [z for r, z in pts_rz if abs(r - bore_r) <= 0.5 and z > z_min_w + 0.1]
            z_web_in = max(web_zs) if web_zs else 0.25 * z_max_w
            in_webs = [r for r, z in pts_rz if abs(z - z_web_in) <= 0.1 and r > bore_r + 1.0]
            r_in_web = max(in_webs) if in_webs else r_in_top
            in_slope = (r_in_top - r_in_web) / max(1e-6, z_max_w - z_web_in)

    is_straight_1a1 = (w_type == "1A1" or cone_slope < 0.02) and abs(z_max_w - z_min_w) > 1.0
    z_contacts: List[Tuple[float, float]] = [(z_max_w, r_zmax)]
    if is_straight_1a1 and r_zmin >= 0.90 * r_zmax:
        z_contacts.insert(0, (z_min_w, r_zmin))

    if has_b:
        b_lo, b_hi = bounds_map.get("B", (-115.0, 115.0))
        sgn_h = -1.0 if helix_deg < 0.0 else 1.0
        b_hel = sgn_h * max(20.0, min(74.0, 90.0 - abs(float(helix_deg))))
        if (not is_straight_1a1) and target_rake_deg > 16.5:
            raw_bs = [
                b_hel,
                b_hel + sgn_h * 6.0,
                -b_hel,
                66.0,
                -66.0,
                72.0,
                -72.0,
                78.0,
                -78.0,
                b_hel - sgn_h * 6.0,
            ]
        elif is_straight_1a1:
            raw_bs = [
                b_hel - sgn_h * 8.0,
                b_hel - sgn_h * 12.0,
                b_hel - sgn_h * 17.0,
                b_hel - sgn_h * 22.0,
                b_hel - sgn_h * 27.0,
                b_hel - sgn_h * 32.0,
                b_hel - sgn_h * 36.0,
                b_hel - sgn_h * 5.0,
                b_hel,
                b_hel + sgn_h * 4.0,
                -(b_hel - sgn_h * 8.0),
                -(b_hel - sgn_h * 15.0),
                -(b_hel - sgn_h * 22.0),
                -b_hel,
                -30.0,
                30.0,
                -38.0,
                38.0,
                -46.0,
                46.0,
            ]
        else:
            raw_bs = [
                b_hel,
                b_hel - sgn_h * 6.0,
                -(b_hel - sgn_h * 6.0),
                b_hel + sgn_h * 6.0,
                b_hel - sgn_h * 11.0,
                -(b_hel - sgn_h * 11.0),
                -b_hel,
                -66.0,
                66.0,
                -72.0,
                72.0,
                -78.0,
                78.0,
                -14.0,
                14.0,
                -24.0,
                24.0,
                -34.0,
                34.0,
                -44.0,
                44.0,
            ]
        dedup_bs: List[float] = []
        for b_cand in raw_bs:
            b_r = round(float(b_cand), 3)
            if (b_lo + 2.0) <= b_r <= (b_hi - 2.0) and all(abs(b_r - x) > 1.5 for x in dedup_bs):
                dedup_bs.append(b_r)
        b_candidates = dedup_bs
    else:
        b_candidates = [0.0]

    # Stage A: Fast pre-projected continuous signed-clearance polar envelope scan
    use_wide_dish_search = (
        has_b
        and (not is_straight_1a1)
        and (target_rake_deg > 16.5 or target_rake_deg < -3.5 or preserve_od_for_relief)
    )
    n_th = 64 if use_wide_dish_search else 48
    deg_per_bin = 360.0 / float(n_th)
    ths_deg = np.linspace(0.0, 360.0, n_th, endpoint=False, dtype=np.float32)
    ths_rad = np.radians(ths_deg)
    r_guard = max(0.18 * r_t, 0.65 * r_core_mid)
    if w_type == "12V9" and target_rake_deg > 16.5 and has_b:
        dr_rk = max(0.10 * r_t, min(0.55 * (r_t - r_core_mid), 0.30 * r_t, 2.20))
    else:
        dr_rk = max(0.08 * r_t, min(0.26 * (r_t - r_core_mid), 0.12 * r_t, 1.05))
    r_sub = r_t - dr_rk
    rs_ring = np.array([r_guard, r_core_mid, r_sub, r_t], dtype=np.float32)
    RG, THG = np.meshgrid(rs_ring, ths_rad, indexing="ij")
    XG = RG * np.cos(THG)
    YG = RG * np.sin(THG)

    k_deg_per_mm = compute_helical_delta_c_deg(1.0, helix_deg, d_eff)
    du_step = max(0.60, min(1.10, 5.2 / max(1.0, abs(k_deg_per_mm))))
    u_half = min(
        24.0,
        max(
            11.0,
            1.28 * math.sqrt(max(4.0, 2.0 * r_max_outer * max(0.6, r_t - 0.70 * r_core_mid))),
        ),
    )
    u_1d = np.arange(-u_half, u_half + 1e-4, du_step, dtype=np.float32)
    u_grid = u_1d[:, None, None]
    ang_wh_rad = np.radians(np.float32(c_joint_sign * k_deg_per_mm) * u_grid)
    cos_a = np.cos(ang_wh_rad)
    sin_a = np.sin(ang_wh_rad)
    X_WH = (XG[None] * cos_a - YG[None] * sin_a).astype(np.float32)
    Y_WH = (XG[None] * sin_a + YG[None] * cos_a).astype(np.float32)
    Z_WH = (-u_grid).astype(np.float32)

    cap_span = 140.0 if min_pitch_deg >= 165.0 else (106.0 if min_pitch_deg >= 115.0 else 80.0)
    pitch_guard = 15.5 if is_straight_1a1 else 9.5
    max_allowed_span_deg = min(cap_span, min_pitch_deg - pitch_guard)
    lo_xyz = np.array([bounds_map.get(a, (-999.0, 999.0))[0] + 0.6 for a in ("X", "Y", "Z")])
    hi_xyz = np.array([bounds_map.get(a, (-999.0, 999.0))[1] - 0.6 for a in ("X", "Y", "Z")])

    def _compute_pass_z_window(
        ubest_val: float,
        umin_val: float,
        umax_val: float,
        fwd_ov_val: float,
        arc_pad_mm: float,
    ) -> Tuple[float, float, float]:
        tan_pad = 0.55 * abs(arc_pad_mm)
        lead_in_min = min(4.5, 0.32 * u_half)
        if preserve_tip_cap:
            if is_ball_nose_cap:
                z_ct = max(z_hel_start + 3.2, z_tip_core_ref)
                z_pe = max(z_ct + 1.0, z_hel_end - 0.15)
            else:
                z_pe = z_hel_end - fwd_ov_val - 0.45 * abs(arc_pad_mm) - 0.35
                z_ct = max(
                    z_hel_start + 3.0,
                    min(
                        z_tip_core_ref,
                        z_pe - max(0.0, umax_val) - tan_pad - 0.45,
                    ),
                )
        else:
            lead_out_floor = 9.2 if d_eff <= 6.5 else 6.8
            z_pe = (
                z_hel_end
                + max(umax_val + 2.2, ubest_val + 4.5, lead_out_floor)
                + tan_pad
                + 0.40
            )
            z_ct = z_tip_core_ref
        z_ff = z_hel_start + 0.22 * max(3.0, z_ct - z_hel_start)
        if w_type == "11V9":
            z_ps_floor = max(7.0, z_hel_start - 10.5)
            z_ps = max(
                z_ps_floor,
                min(
                    z_hel_start + min(0.0, ubest_val) - 0.35 * tan_pad,
                    z_ff + min(0.0, umin_val, ubest_val - 4.5, -lead_in_min) - tan_pad - 0.65,
                ),
            )
        else:
            z_ps_floor = max(
                7.0,
                z_hel_start - 5.2,
                0.56 * r_max_outer + 1.6
                if (target_rake_deg > 16.5 and d_eff <= 6.5 and z_hel_start < 38.0)
                else 7.0,
            )
            z_ps = max(
                z_ps_floor,
                min(
                    z_hel_start + min(0.0, ubest_val) - 0.35 * tan_pad,
                    z_ff + min(0.0, max(umin_val, ubest_val - 6.8), -lead_in_min) - tan_pad - 0.55,
                ),
            )
        return z_ps, z_pe, z_ct

    rc_ratios = (
        np.linspace(0.30, 2.20, 8, dtype=np.float32)
        if use_wide_dish_search
        else np.linspace(0.36, 1.86, 7, dtype=np.float32)
    )
    phi_c_arr = np.linspace(0.0, 360.0, 16, endpoint=False, dtype=np.float32)
    RC_MAT, PHC_RAD = np.meshgrid(rc_ratios * np.float32(r_t), np.radians(phi_c_arr), indexing="ij")
    CX_FLAT = (RC_MAT * np.cos(PHC_RAD)).ravel()
    CY_FLAT = (RC_MAT * np.sin(PHC_RAD)).ravel()
    RC_FLAT = RC_MAT.ravel()
    PHC_DEG_FLAT = np.meshgrid(rc_ratios, phi_c_arr, indexing="ij")[1].ravel()
    C_WH3 = np.stack([CX_FLAT, CY_FLAT, np.zeros_like(CX_FLAT)], axis=0)

    z_min_f32 = np.float32(z_min_w)
    z_max_f32 = np.float32(z_max_w)
    r_zmin_f32 = np.float32(r_at_zmin)
    r_max_f32 = np.float32(r_max_outer)
    inv_2rmax = np.float32(0.5 / max(1.0, r_max_outer))
    r_max2_f32 = r_max_f32 * r_max_f32
    slope_f32 = np.float32(cone_slope)
    z_web_f32 = np.float32(z_web_in)
    r_in_web_f32 = np.float32(r_in_web)
    in_slope_f32 = np.float32(in_slope)
    core_stage_a_band = np.float32(max(0.58, 0.105 * d_eff))

    raw_stage_a: List[
        Tuple[
            float,
            float,
            float,
            float,
            float,
            float,
            float,
            float,
            float,
            float,
            float,
            np.ndarray,
            np.ndarray,
            Dict[str, float],
        ]
    ] = []

    psi_iter = (
        (180, 168, 192, 154, 206, 138, 222, 120, 240, 102, 258, 80, 280, 60, 300)
        + ((172, 188) if target_rake_deg > 16.5 else ())
        if use_wide_dish_search
        else (180, 150, 210, 165, 195, 132, 228, 114, 246)
    )
    for b_deg in b_candidates:
        q_base = {ax: 0.0 for ax in manifest.axis_mapping}
        if has_b:
            q_base["B"] = float(b_deg)
        st0 = solver.solve(q_base, enforce_limits=False)
        r_wh = st0.mount_poses["workpiece"][:3, :3]
        t_wh0 = st0.mount_poses["workpiece"][:3, 3]
        r_wl = st0.link_poses["grinding_wheel"][:3, :3]
        t_wl0 = st0.link_poses["grinding_wheel"][:3, 3]
        mat64 = r_wh.T @ r_wl
        mat = mat64.astype(np.float32)

        XL_0 = (mat[0, 0] * X_WH + mat[1, 0] * Y_WH + mat[2, 0] * Z_WH)[None]
        YL_0 = (mat[0, 1] * X_WH + mat[1, 1] * Y_WH + mat[2, 1] * Z_WH)[None]
        ZL_0 = (mat[0, 2] * X_WH + mat[1, 2] * Y_WH + mat[2, 2] * Z_WH)[None]
        XL_C = XL_0[:, :, 1, ::2]
        YL_C = YL_0[:, :, 1, ::2]
        ZL_C = ZL_0[:, :, 1, ::2]
        core_pre_band = np.float32(float(core_stage_a_band) + 0.35)
        C_L = (mat.T @ C_WH3).T  # (M, 3)

        jac = np.zeros((3, 3), dtype=np.float64)
        g0 = t_wl0 - t_wh0
        for col_i, ax in enumerate(("X", "Y", "Z")):
            qp = dict(q_base)
            qp[ax] = 1.0
            stp = solver.solve(qp, enforce_limits=False)
            jac[:, col_i] = (
                stp.link_poses["grinding_wheel"][:3, 3] - stp.mount_poses["workpiece"][:3, 3]
            ) - g0
        inv_jac = np.linalg.inv(jac)

        for z_c, r_zc in z_contacts:
            for psi_deg in psi_iter:
                pr = math.radians(psi_deg)
                vs = np.array([r_zc * math.cos(pr), r_zc * math.sin(pr), z_c], dtype=np.float64)
                p_wl0 = r_wl @ vs + t_wl0
                xyz_mid0 = inv_jac @ (
                    (
                        r_wh @ np.array([0.0, 0.0, 0.5 * (z_hel_start + z_hel_end)], dtype=np.float64)
                        + t_wh0
                    )
                    - p_wl0
                )
                if np.any(xyz_mid0 < lo_xyz - 26.0) or np.any(xyz_mid0 > hi_xyz + 26.0):
                    continue

                off_l = vs.astype(np.float32)[None, :] - C_L
                # Fast L2-cache coarse pre-filter on core ring `1` (`10x` smaller tensor)
                xc = XL_C + off_l[:, 0, None, None]
                yc = YL_C + off_l[:, 1, None, None]
                zc = ZL_C + off_l[:, 2, None, None]
                rc2 = xc * xc + yc * yc
                if slope_f32 == 0.0:
                    rlim_c2 = r_max2_f32
                else:
                    rlim_c = np.minimum(r_max_f32, r_zmin_f32 + slope_f32 * (zc - z_min_f32))
                    rlim_c2 = rlim_c * rlim_c
                clrc = (rc2 - rlim_c2) * inv_2rmax
                if r_in_web > 0.0:
                    rin_c = np.where(
                        zc > z_web_f32,
                        r_in_web_f32 + in_slope_f32 * (zc - z_web_f32),
                        np.float32(0.0),
                    )
                    clrc = np.maximum(clrc, (rin_c * rin_c - rc2) * inv_2rmax)
                clrc = np.maximum(clrc, np.maximum(z_min_f32 - zc, zc - z_max_f32))
                f1_coarse = np.min(clrc, axis=(1, 2))
                pre_m_idx = np.where(np.abs(f1_coarse) <= core_pre_band)[0]
                if len(pre_m_idx) == 0:
                    continue

                off_sub = off_l[pre_m_idx]
                x_l = XL_0 + off_sub[:, 0, None, None, None]
                y_l = YL_0 + off_sub[:, 1, None, None, None]
                z_l = ZL_0 + off_sub[:, 2, None, None, None]

                r_xy2 = x_l * x_l + y_l * y_l
                if slope_f32 == 0.0:
                    r_lim2 = r_max2_f32
                else:
                    r_lim = np.minimum(r_max_f32, r_zmin_f32 + slope_f32 * (z_l - z_min_f32))
                    r_lim2 = r_lim * r_lim
                clr_out = (r_xy2 - r_lim2) * inv_2rmax
                if r_in_web > 0.0:
                    r_in = np.where(
                        z_l > z_web_f32,
                        r_in_web_f32 + in_slope_f32 * (z_l - z_web_f32),
                        np.float32(0.0),
                    )
                    clr_out = np.maximum(clr_out, (r_in * r_in - r_xy2) * inv_2rmax)
                clr = np.maximum(
                    clr_out,
                    np.maximum(z_min_f32 - z_l, z_l - z_max_f32),
                )
                f_min = np.min(clr, axis=1)  # (M_sub, 4, n_th)
                f1_best_vec = np.min(f_min[:, 1, :], axis=1)
                valid_mask = (
                    (~np.any(f_min[:, 0, :] < 0.0, axis=1))
                    & (np.abs(f1_best_vec) <= core_stage_a_band)
                    & np.any(f_min[:, 3, :] < 0.0, axis=1)
                    & (~np.all(f_min[:, 3, :] < 0.0, axis=1))
                    & np.any(f_min[:, 2, :] < 0.0, axis=1)
                )
                if not np.any(valid_mask):
                    continue

                for sub_i in np.where(valid_mask)[0]:
                    m_i = int(pre_m_idx[sub_i])
                    f3 = f_min[sub_i, 3]
                    f2 = f_min[sub_i, 2]
                    span_deg = float(np.sum(f3 < 0.0)) * deg_per_bin
                    if span_deg < 14.0 or span_deg > max_allowed_span_deg:
                        continue
                    c3 = np.where((f3 <= 0.0) & (np.roll(f3, -1) > 0.0))[0]
                    c2 = np.where((f2 <= 0.0) & (np.roll(f2, -1) > 0.0))[0]
                    if len(c3) != 1 or len(c2) != 1:
                        continue
                    k3 = int(c3[0])
                    k2 = int(c2[0])
                    th3 = float(ths_deg[k3]) + deg_per_bin * float(-f3[k3]) / max(
                        1e-6, float(f3[(k3 + 1) % n_th] - f3[k3])
                    )
                    th2 = float(ths_deg[k2]) + deg_per_bin * float(-f2[k2]) / max(
                        1e-6, float(f2[(k2 + 1) % n_th] - f2[k2])
                    )
                    dth = ((th2 - th3 + 180.0) % 360.0) - 180.0
                    rake_c = math.degrees(math.atan2(r_sub * math.radians(dth), dr_rk))
                    if abs(rake_c - target_rake_deg) > 14.5:
                        continue

                    u_best = float(u_1d[int(np.argmin(np.min(clr[sub_i, :, 2, :], axis=1)))])
                    if abs(u_best) > 20.0:
                        continue
                    cut_u_od = np.where(np.any(clr[sub_i] < 0.0, axis=(1, 2)))[0]
                    u_min_od = float(u_1d[int(cut_u_od[0])]) if len(cut_u_od) else u_best
                    fwd_overhang = max(0.0, -u_min_od)

                    cut_u_rk = np.where(np.any(clr[sub_i, :, 2:, :] < -0.008, axis=(1, 2)))[0]
                    u_min_cut = float(u_1d[int(cut_u_rk[0])]) if len(cut_u_rk) else u_best
                    u_max_cut = float(u_1d[int(cut_u_rk[-1])]) if len(cut_u_rk) else u_best

                    z_pass_s, z_pass_e, z_eff_tip = _compute_pass_z_window(
                        u_best, u_min_cut, u_max_cut, fwd_overhang, 0.0
                    )
                    min_tip_span = 3.0 if is_ball_nose_cap else 4.5
                    if preserve_tip_cap and z_eff_tip < z_hel_start + min_tip_span:
                        continue

                    cx0 = float(CX_FLAT[m_i])
                    cy0 = float(CY_FLAT[m_i])
                    xyz_s = inv_jac @ (
                        (r_wh @ np.array([cx0, cy0, z_pass_s], dtype=np.float64) + t_wh0) - p_wl0
                    )
                    if np.any(xyz_s < lo_xyz) or np.any(xyz_s > hi_xyz):
                        continue
                    xyz_e = inv_jac @ (
                        (r_wh @ np.array([cx0, cy0, z_pass_e], dtype=np.float64) + t_wh0) - p_wl0
                    )
                    if np.any(xyz_e < lo_xyz) or np.any(xyz_e > hi_xyz):
                        continue

                    f1_min = float(f1_best_vec[sub_i])
                    core_pen = abs(f1_min) * (2.4 if f1_min > 0.0 else 2.0)
                    steep_1a1_pen = (
                        3.5 * max(0.0, abs(float(b_deg)) - 38.5)
                        if (is_straight_1a1 and abs(helix_deg) <= 32.5)
                        else 0.0
                    )
                    psi_dist = abs(((float(psi_deg) - 180.0 + 180.0) % 360.0) - 180.0)
                    score = (
                        abs(rake_c - target_rake_deg)
                        + core_pen
                        + steep_1a1_pen
                        + 0.02 * abs(u_best)
                        + 0.025 * psi_dist
                        + 0.02 * max(0.0, span_deg - 58.0)
                    )
                    raw_stage_a.append(
                        (
                            score,
                            float(b_deg),
                            float(z_c),
                            float(r_zc),
                            float(psi_deg),
                            float(PHC_DEG_FLAT[m_i]),
                            float(RC_FLAT[m_i]),
                            u_best,
                            u_min_cut,
                            u_max_cut,
                            fwd_overhang,
                            xyz_s,
                            xyz_e,
                            q_base,
                        )
                    )

    if not raw_stage_a:
        raise ValueError(
            f"Unable to find fluting-from-solid envelope on '{manifest.machine_id}' "
            f"for D={d_eff:.2f} mm, target_radial_rake_deg={target_rake_deg:.2f}, min_pitch={min_pitch_deg:.1f} deg."
        )

    raw_stage_a.sort(key=lambda x: x[0])

    # Collect top distinct collision-free `(b_deg, z_c, psi_deg)` families (cap retries per colliding family!)
    seen_families: set[Tuple[float, float, float]] = set()
    fam_attempts: Dict[Tuple[float, float, float], int] = {}
    distinct_seeds: List[
        Tuple[float, float, float, float, float, float, float, float, float, float, float]
    ] = []
    for cand in raw_stage_a:
        (
            _,
            b_v,
            zc_v,
            rzc_v,
            psi_v,
            phic_v,
            rcmd_v,
            ubest_v,
            umin_v,
            umax_v,
            fwd_ov_v,
            xyz_s,
            xyz_e,
            q_b_cand,
        ) = cand
        fam = (b_v, zc_v, psi_v)
        if fam in seen_families or fam_attempts.get(fam, 0) >= 12:
            continue
        fam_attempts[fam] = fam_attempts.get(fam, 0) + 1
        xyz_m = 0.5 * (xyz_s + xyz_e)
        col_ok = True
        for xyz_chk in (xyz_s, xyz_m, xyz_e):
            q_chk = dict(q_b_cand)
            q_chk.update(
                {
                    "X": float(xyz_chk[0]),
                    "Y": float(xyz_chk[1]),
                    "Z": float(xyz_chk[2]),
                    "C": 0.0,
                }
            )
            rep_chk = collision.check(
                solver.solve(q_chk, enforce_limits=False),
                ProcessIOState(spindle_on=True, is_rapid=False),
            )
            if rep_chk.has_fatal_crash or rep_chk.has_guard_trip:
                col_ok = False
                break
        if col_ok:
            seen_families.add(fam)
            distinct_seeds.append(
                (
                    cand[0],
                    b_v,
                    zc_v,
                    rzc_v,
                    psi_v,
                    phic_v,
                    rcmd_v,
                    ubest_v,
                    umin_v,
                    umax_v,
                    fwd_ov_v,
                )
            )
            if len(distinct_seeds) >= (10 if use_wide_dish_search else 6):
                break

    if not distinct_seeds:
        raise ValueError(
            f"Unable to find collision-free fluting-from-solid pose on '{manifest.machine_id}' "
            f"for D={d_eff:.2f} mm, target_radial_rake_deg={target_rake_deg:.2f}, min_pitch={min_pitch_deg:.1f} deg."
        )

    # Stage B: Exact-density 3D `manifold3d` wafer-slab calibration in polar `(d_alpha_deg, s_radial_mm)` wheel-orbit coordinates
    plug_cal = GrindingSubtractivePlugin(wheel_solid.manifold, wheel_spec=wheel_spec)
    wafer_unit = m3d.Manifold.cylinder(0.5, r_t, r_t, 64)
    wafer_vol = float(wafer_unit.volume())
    deg_step_cal = max(1.0, float(max_block_c_deg) / float(max(1, max_steps_per_block)))
    r_ef_nom = 0.375 * d_eff

    def _eval_3d_slab(
        b_v: float,
        zc_v: float,
        rzc_v: float,
        psi_v: float,
        phic_v: float,
        rcmd_base_v: float,
        d_alpha_deg: float,
        sbias_v: float,
        ubest_v: float,
        umin_v: float,
        umax_v: float,
        fwd_ov_v: float,
        *,
        check_collision: bool = False,
    ) -> Tuple[
        Optional[float],
        float,
        Optional[float],
        float,
        bool,
        np.ndarray,
        np.ndarray,
        np.ndarray,
        np.ndarray,
        float,
    ]:
        q_b = {ax: 0.0 for ax in manifest.axis_mapping}
        if has_b:
            q_b["B"] = b_v
        st_b = solver.solve(q_b, enforce_limits=False)
        r_wh_b = st_b.mount_poses["workpiece"][:3, :3]
        t_wh_b = st_b.mount_poses["workpiece"][:3, 3]
        r_wl_b = st_b.link_poses["grinding_wheel"][:3, :3]
        t_wl_b = st_b.link_poses["grinding_wheel"][:3, 3]
        mat64_b = r_wh_b.T @ r_wl_b

        jac_b = np.zeros((3, 3), dtype=np.float64)
        g_b0 = t_wl_b - t_wh_b
        for ci, ax_n in enumerate(("X", "Y", "Z")):
            qp = dict(q_b)
            qp[ax_n] = 1.0
            stp = solver.solve(qp, enforce_limits=False)
            jac_b[:, ci] = (
                stp.link_poses["grinding_wheel"][:3, 3] - stp.mount_poses["workpiece"][:3, 3]
            ) - g_b0

        vs_pt = _rim_point_at_z_contact(wheel_solid, zc_v, rzc_v, math.radians(psi_v))
        p_wl_pt = r_wl_b @ vs_pt + t_wl_b
        mvs_b = mat64_b @ vs_pt
        mvs_xy = np.array([float(mvs_b[0]), float(mvs_b[1]), 0.0], dtype=np.float64)
        pcr_b = math.radians(phic_v)
        base_xy = rcmd_base_v * np.array([math.cos(pcr_b), math.sin(pcr_b), 0.0], dtype=np.float64)
        o0_xy = base_xy - mvs_xy
        r0_center = max(2.0, float(math.hypot(float(o0_xy[0]), float(o0_xy[1]))))
        alpha0_rad = math.atan2(float(o0_xy[1]), float(o0_xy[0]))

        alpha_cur = alpha0_rad + math.radians(d_alpha_deg)
        r_cur = max(2.0, r0_center + sbias_v)
        u_ret = np.array([math.cos(alpha_cur), math.sin(alpha_cur), 0.0], dtype=np.float64)
        u_tan = np.array([-math.sin(alpha_cur), math.cos(alpha_cur), 0.0], dtype=np.float64)
        p_xy = mvs_xy + r_cur * u_ret

        arc_pad = min(
            5.5,
            max(
                r_t * abs(math.radians(d_alpha_deg)),
                0.75 * abs(d_alpha_deg) / max(3.0, abs(k_deg_per_mm)),
            ),
        )
        z_pass_s_cand, z_pass_e_cand, z_core_tip_cand = _compute_pass_z_window(
            ubest_v, umin_v, umax_v, fwd_ov_v, arc_pad
        )
        xyz_s_ep = np.linalg.solve(
            jac_b, (r_wh_b @ (p_xy + np.array([0.0, 0.0, z_pass_s_cand])) + t_wh_b) - p_wl_pt
        )
        xyz_e_ep = np.linalg.solve(
            jac_b, (r_wh_b @ (p_xy + np.array([0.0, 0.0, z_pass_e_cand])) + t_wh_b) - p_wl_pt
        )
        if (
            np.any(xyz_s_ep < lo_xyz)
            or np.any(xyz_s_ep > hi_xyz)
            or np.any(xyz_e_ep < lo_xyz)
            or np.any(xyz_e_ep > hi_xyz)
        ):
            return None, 0.0, None, 0.0, False, vs_pt, p_xy, u_tan, u_ret, r_cur

        if check_collision:
            xyz_m_ep = 0.5 * (xyz_s_ep + xyz_e_ep)
            for xyz_chk_b in (xyz_s_ep, xyz_m_ep, xyz_e_ep):
                q_cb = dict(q_b)
                q_cb.update(
                    {
                        "X": float(xyz_chk_b[0]),
                        "Y": float(xyz_chk_b[1]),
                        "Z": float(xyz_chk_b[2]),
                        "C": 0.0,
                    }
                )
                rep_cb = collision.check(
                    solver.solve(q_cb, enforce_limits=False),
                    ProcessIOState(spindle_on=True, is_rapid=False),
                )
                if rep_cb.has_fatal_crash or rep_cb.has_guard_trip:
                    return None, 0.0, None, 0.0, False, vs_pt, p_xy, u_tan, u_ret, r_cur

        z_cal_slice = min(
            z_core_tip_cand - 1.6,
            max(
                z_hel_start + 0.48 * max(3.0, z_core_tip_cand - z_hel_start),
                (z_pass_s_cand - min(0.0, ubest_v) + 1.8)
                if (not preserve_tip_cap and z_pass_s_cand > z_hel_start - 1.5)
                else 0.0,
            ),
        )
        u_sw_lo = min(-7.5, umin_v - arc_pad - 3.0, -0.68 * u_half)
        u_sw_hi = max(7.5, umax_v + arc_pad + 3.0, 0.68 * u_half)
        z_sw_lo = max(z_pass_s_cand, z_cal_slice + u_sw_lo)
        z_sw_hi = min(z_pass_e_cand, z_cal_slice + u_sw_hi)
        if z_sw_hi <= z_sw_lo + 1.0:
            return None, 0.0, None, 0.0, False, vs_pt, p_xy, u_tan, u_ret, r_cur

        dc_cal_span = compute_helical_delta_c_deg(z_sw_hi - z_sw_lo, helix_deg, d_eff)
        n_steps_cal = max(12, min(140, int(math.ceil(abs(dc_cal_span) / deg_step_cal))))

        plug = plug_cal
        plug._stock = wafer_unit.translate([0.0, 0.0, z_cal_slice - 0.25])
        plug._stock_bounds = (-r_t, -r_t, z_cal_slice - 0.25, r_t, r_t, z_cal_slice + 0.25)
        plug._stock_diameter_mm = d_eff
        plug._initial_volume_mm3 = wafer_vol
        plug._remaining_volume_mm3 = wafer_vol
        plug._removed_volume_mm3 = 0.0
        plug._cached_mesh_data = None
        plug._cached_mesh_binary = None
        plug._cached_link_solid = None
        poses: List[np.ndarray] = []
        for k_i in range(n_steps_cal + 1):
            fr = float(k_i) / float(n_steps_cal)
            zk_slice = z_sw_lo + fr * (z_sw_hi - z_sw_lo)
            ck = compute_helical_delta_c_deg(zk_slice - z_hel_start, helix_deg, d_eff)
            span_cal_c = max(1e-6, z_core_tip_cand - z_hel_start)
            z_c_at_k = zk_slice - ubest_v
            d_c_k = core_start_mm + ((z_core_tip_cand - z_c_at_k) / span_cal_c) * (
                core_end_mm - core_start_mm
            )
            k_est_cal = (
                0.26
                if (d_eff <= 6.0 and abs(core_end_mm - core_start_mm) <= 0.35)
                else 0.46
            )
            p_wh_k = (
                p_xy
                + (k_est_cal * (d_c_k - core_mid_mm)) * u_ret
                + np.array([0.0, 0.0, zk_slice], dtype=np.float64)
            )
            xyz_k = np.linalg.solve(jac_b, (r_wh_b @ p_wh_k + t_wh_b) - p_wl_pt)
            qk = dict(q_b)
            qk.update(
                {
                    "X": float(xyz_k[0]),
                    "Y": float(xyz_k[1]),
                    "Z": float(xyz_k[2]),
                    "C": float(ck),
                }
            )
            poses.append(solver.solve(qk, enforce_limits=False).work_to_tool)

        plug.step_process_sequence(
            poses,
            {"spindle_on": True, "is_rapid": False, "defer_mesh_data": True},
        )
        met0 = plug.inspect_radial_cross_section(
            {
                "slice_mode": "flute_gullet",
                "z_slice_mm": z_cal_slice,
                "flute_angle_deg": 0.0,
                "nominal_diameter_mm": d_eff,
            }
        )
        lp = np.asarray(met0.get("transverse_loop_2d") or [], dtype=np.float64)
        open_core0 = bool(met0.get("open_core_defect", False))
        core_raw0 = 0.0 if open_core0 else float(met0.get("measured_core_diameter_mm", 0.0))
        theta_edge_mid = _find_ccw_cutting_edge_azimuth_deg(lp, r_t)
        if theta_edge_mid is None:
            return None, core_raw0, None, 0.0, False, vs_pt, p_xy, u_tan, u_ret, r_cur
        ef_dth = _measure_ef_rake_dtheta_deg(lp, r_t, theta_edge_mid, r_ef_nom)

        all_th_mid = (
            [
                (theta_edge_mid - min_pitch_deg) % 360.0,
                theta_edge_mid,
                (theta_edge_mid + min_pitch_deg) % 360.0,
            ]
            if min_pitch_deg < 179.0
            else [theta_edge_mid, (theta_edge_mid + 180.0) % 360.0]
        )
        m_chk = plug.inspect_radial_cross_section(
            {
                "slice_mode": "flute_gullet",
                "z_slice_mm": z_cal_slice,
                "flute_angle_deg": theta_edge_mid,
                "flute_angles_at_slice_deg": all_th_mid,
                "nominal_diameter_mm": d_eff,
                "pitch_span_deg": min_pitch_deg,
                "max_rake_hook_deg": max(32.0, float(target_rake_deg) + 16.0),
            }
        )
        rk_raw = m_chk.get("measured_radial_rake_deg")
        rk_val = float(rk_raw) if rk_raw is not None else None
        open_def = bool(m_chk.get("open_core_defect", False))
        core_v = 0.0 if open_def else float(m_chk.get("measured_core_diameter_mm", 0.0))
        gullet_span_3d = _measure_ccw_gullet_span_deg(lp, r_t, theta_edge_mid)
        od_span_margin = (14.5 if is_straight_1a1 else 8.0) if preserve_od_for_relief else 7.5
        max_3d_span = min_pitch_deg - od_span_margin
        strict_ok = (
            rk_val is not None
            and 0.22 * d_eff <= core_v <= 0.94 * d_eff
            and gullet_span_3d <= max_3d_span
            and (not open_def)
            and (not bool(m_chk.get("rake_hook_overcut", False)))
            and (not bool(m_chk.get("overcut_detected", False)))
            and (not bool(m_chk.get("undercut_detected", False)))
        )
        dc_mid_from_s = compute_helical_delta_c_deg(z_cal_slice - z_hel_start, helix_deg, d_eff)
        phi_edge_at_c0 = (theta_edge_mid + c_joint_sign * dc_mid_from_s) % 360.0
        return rk_val, core_v, phi_edge_at_c0, ef_dth, strict_ok, vs_pt, p_xy, u_tan, u_ret, r_cur

    best_setup: Optional[_CalibratedFlutePassSetup] = None
    best_err = 1e9
    core_tol_cal = max(0.15, 0.024 * d_eff)
    min_core_sched = min(core_start_mm, core_end_mm)
    od_relief_margin_deg = 0.0

    for _, b0, zc0, rzc0, psi0, phic0, rcmd0, ubest0, umin0, umax0, fwd_ov0 in distinct_seeds:
        cur_dalpha = 0.0
        cur_sbias = 0.0
        rk0, core0, phi_e0, efd0, ok0, vs0, pxy0, utan0, uret0, rcur0 = _eval_3d_slab(
            b0, zc0, rzc0, psi0, phic0, rcmd0, cur_dalpha, cur_sbias, ubest0, umin0, umax0, fwd_ov0
        )

        # Phase B.1: 1D radial centering on `s_radial_bias_mm` if seed core drifted
        for _ in range(2):
            if rk0 is not None and 0.28 * d_eff <= core0 <= 0.90 * d_eff and abs(core_mid_mm - core0) <= 0.28 * r_t:
                break
            step_center = max(-0.7 * r_t, min(1.1 * r_t, 0.54 * (core_mid_mm - core0)))
            if abs(step_center) <= 1e-3:
                step_center = 0.22 * r_t
            cur_sbias = max(-1.6 * r_t, min(2.4 * r_t, cur_sbias + step_center))
            rk0, core0, phi_e0, efd0, ok0, vs0, pxy0, utan0, uret0, rcur0 = _eval_3d_slab(
                b0, zc0, rzc0, psi0, phic0, rcmd0, cur_dalpha, cur_sbias, ubest0, umin0, umax0, fwd_ov0
            )

        if rk0 is None or phi_e0 is None:
            continue

        if (
            ok0
            and abs(target_rake_deg - rk0) <= 0.50
            and abs(core_mid_mm - core0) <= 0.08
            and (core_mid_mm - min_core_sched) <= 0.12
            and abs(core_end_mm - core_start_mm) <= 0.04
        ):
            k_ret_early = (
                0.26
                if (d_eff <= 6.0 and abs(core_end_mm - core_start_mm) <= 0.35)
                else (0.90 / 1.95)
            )
            arc_pad0 = min(4.5, r_t * abs(math.radians(cur_dalpha)))
            z_ps0, z_pe0, z_ct0 = _compute_pass_z_window(ubest0, umin0, umax0, fwd_ov0, arc_pad0)
            delta_c_align = c_joint_sign * (
                (((phi_e0 - phi_top_deg + 180.0) % 360.0) - 180.0) + od_relief_margin_deg
            )
            best_setup = _CalibratedFlutePassSetup(
                b_deg=b0,
                z_contact_local=zc0,
                psi_wheel_deg=psi0,
                phi_contact_deg=phic0,
                r_cmd_base_mm=rcmd0,
                d_alpha_bias_deg=round(cur_dalpha, 5),
                s_radial_bias_mm=round(cur_sbias, 5),
                p_xy_mid=pxy0,
                z_contact_shift_mm=round(ubest0, 5),
                u_min_cut_mm=round(umin0, 5),
                u_max_cut_mm=round(umax0, 5),
                forward_overhang_mm=round(fwd_ov0, 5),
                z_pass_start_mm=round(z_ps0, 5),
                z_pass_end_mm=round(z_pe0, 5),
                z_core_tip_mm=round(z_ct0, 5),
                tan_core_gain=0.0,
                core_cmd_gain=round(k_ret_early, 5),
                tan_dir_xy=utan0,
                retract_dir_xy=uret0,
                wheel_contact_local=vs0,
                phi_top_deg=round(phi_top_deg, 5),
                delta_c_align_deg=round(delta_c_align, 5),
                ef_dtheta_deg=round(efd0, 5),
                calibrated_rake_deg=round(rk0, 4),
                calibrated_core_mid_mm=round(core0, 5),
            )
            break

        # Phase B.2: Full 2x2 finite-difference Jacobian `J` on polar `(d_alpha_deg, s_radial_bias_mm)`!
        da_fd = 1.6
        rkp, corep, _, _, okp_fd, _, _, _, _, _ = _eval_3d_slab(
            b0, zc0, rzc0, psi0, phic0, rcmd0, cur_dalpha + da_fd, cur_sbias, ubest0, umin0, umax0, fwd_ov0
        )
        if rkp is None or corep <= 0.05 * d_eff or (ok0 and (not okp_fd) and abs(rkp - rk0) > 18.0):
            da_fd = -da_fd
            rkp, corep, _, _, okp_fd, _, _, _, _, _ = _eval_3d_slab(
                b0, zc0, rzc0, psi0, phic0, rcmd0, cur_dalpha + da_fd, cur_sbias, ubest0, umin0, umax0, fwd_ov0
            )
        if rkp is not None and corep > 0.05 * d_eff and abs(rkp - rk0) <= 28.0:
            d_rk_d_alpha = (rkp - rk0) / da_fd
            d_core_d_alpha = (corep - core0) / da_fd
        else:
            d_rk_d_alpha, d_core_d_alpha = 1.1, 0.0

        ds_probe = max(0.08, 0.035 * d_eff)
        rkr, corer, _, _, _, _, _, _, _, _ = _eval_3d_slab(
            b0, zc0, rzc0, psi0, phic0, rcmd0, cur_dalpha, cur_sbias + ds_probe, ubest0, umin0, umax0, fwd_ov0
        )
        if rkr is not None and (corer - core0) > 0.012:
            d_rk_d_sb = (rkr - rk0) / ds_probe
            d_core_d_sbias = max(0.85, min(2.5, (corer - core0) / ds_probe))
        else:
            d_rk_d_sb = 0.0
            d_core_d_sbias = 1.95

        j_mat = np.array(
            [
                [d_rk_d_alpha, d_rk_d_sb],
                [d_core_d_alpha, d_core_d_sbias],
            ],
            dtype=np.float64,
        )

        cand_setup: Optional[_CalibratedFlutePassSetup] = None
        cand_err = 1e9
        for _ in range(6):
            assert rk0 is not None and phi_e0 is not None
            err_rk = target_rake_deg - rk0
            err_core = core_mid_mm - core0
            tot_err = abs(err_rk) + 3.0 * abs(err_core)
            if ok0 and abs(err_rk) <= 1.25 and abs(err_core) <= core_tol_cal and tot_err < cand_err:
                # Confirm shifted orbital pose remains collision-free across the stroke
                rk_col_chk, _, _, _, _, _, _, _, _, _ = _eval_3d_slab(
                    b0,
                    zc0,
                    rzc0,
                    psi0,
                    phic0,
                    rcmd0,
                    cur_dalpha,
                    cur_sbias,
                    ubest0,
                    umin0,
                    umax0,
                    fwd_ov0,
                    check_collision=True,
                )
                if rk_col_chk is not None:
                    cand_err = tot_err
                    k_ret_core = max(
                        0.32,
                        min(0.52, 0.90 / max(1.35, float(j_mat[1, 1]))),
                    )
                    if d_eff <= 6.0 and abs(core_end_mm - core_start_mm) <= 0.35:
                        k_ret_core = min(k_ret_core, 0.26)
                    arc_padc = min(
                        5.5,
                        max(
                            r_t * abs(math.radians(cur_dalpha)),
                            0.75 * abs(cur_dalpha) / max(3.0, abs(k_deg_per_mm)),
                        ),
                    )
                    z_psc, z_pec, z_ctc = _compute_pass_z_window(
                        ubest0, umin0, umax0, fwd_ov0, arc_padc
                    )
                    delta_c_align = c_joint_sign * (
                        (((phi_e0 - phi_top_deg + 180.0) % 360.0) - 180.0) + od_relief_margin_deg
                    )
                    phi_core_gain_c = 0.0
                    if abs(core_end_mm - core_start_mm) > 0.04:
                        _, _, phi_er_c, _, _, _, _, _, _, _ = _eval_3d_slab(
                            b0,
                            zc0,
                            rzc0,
                            psi0,
                            phic0,
                            rcmd0,
                            cur_dalpha,
                            cur_sbias + ds_probe,
                            ubest0,
                            umin0,
                            umax0,
                            fwd_ov0,
                        )
                        if phi_er_c is not None and phi_e0 is not None:
                            dphi_raw = (((phi_er_c - phi_e0 + 180.0) % 360.0) - 180.0) / ds_probe
                            phi_core_gain_c = max(-45.0, min(45.0, float(dphi_raw)))
                    tan_gain_c = 0.0
                    if (
                        (not has_b)
                        and abs(core_end_mm - core_start_mm) > 0.12
                        and abs(float(j_mat[0, 0])) > 0.4
                    ):
                        da_per_core_mm = (
                            -0.45 * k_ret_core * float(j_mat[0, 1]) / float(j_mat[0, 0])
                        )
                        tan_gain_c = max(
                            -0.8, min(0.8, rcur0 * math.radians(da_per_core_mm))
                        )
                    cand_setup = _CalibratedFlutePassSetup(
                        b_deg=b0,
                        z_contact_local=zc0,
                        psi_wheel_deg=psi0,
                        phi_contact_deg=phic0,
                        r_cmd_base_mm=rcmd0,
                        d_alpha_bias_deg=round(cur_dalpha, 5),
                        s_radial_bias_mm=round(cur_sbias, 5),
                        p_xy_mid=pxy0,
                        z_contact_shift_mm=round(ubest0, 5),
                        u_min_cut_mm=round(umin0, 5),
                        u_max_cut_mm=round(umax0, 5),
                        forward_overhang_mm=round(fwd_ov0, 5),
                        z_pass_start_mm=round(z_psc, 5),
                        z_pass_end_mm=round(z_pec, 5),
                        z_core_tip_mm=round(z_ctc, 5),
                        tan_core_gain=round(tan_gain_c, 5),
                        core_cmd_gain=round(k_ret_core, 5),
                        tan_dir_xy=utan0,
                        retract_dir_xy=uret0,
                        wheel_contact_local=vs0,
                        phi_top_deg=round(phi_top_deg, 5),
                        delta_c_align_deg=round(delta_c_align, 5),
                        ef_dtheta_deg=round(efd0, 5),
                        calibrated_rake_deg=round(rk0, 4),
                        calibrated_core_mid_mm=round(core0, 5),
                        phi_core_gain=round(phi_core_gain_c, 5),
                    )
            if (
                cand_setup is not None
                and abs(err_rk) <= (0.20 if not has_b else 0.45)
                and abs(err_core) <= 0.07
            ):
                break

            max_da_step = 9.5
            raw_step = np.linalg.pinv(j_mat) @ np.array([err_rk, err_core], dtype=np.float64)
            step_alpha = max(-max_da_step, min(max_da_step, 0.85 * float(raw_step[0])))
            step_sb = max(-0.42 * r_t, min(0.42 * r_t, 0.85 * float(raw_step[1])))

            accepted_step = False
            for damp in (1.0, 0.5, 0.25, 0.125):
                nxt_dalpha = max(-36.0, min(36.0, cur_dalpha + damp * step_alpha))
                nxt_sbias = max(-1.6 * r_t, min(2.4 * r_t, cur_sbias + damp * step_sb))
                rkn, coren, phien, efdn, okn, vsn, pxyn, utann, uretn, rcurn = _eval_3d_slab(
                    b0, zc0, rzc0, psi0, phic0, rcmd0, nxt_dalpha, nxt_sbias, ubest0, umin0, umax0, fwd_ov0
                )
                if rkn is not None and phien is not None and coren >= 0.20 * d_eff:
                    nxt_tot_err = abs(target_rake_deg - rkn) + 3.0 * abs(core_mid_mm - coren)
                    if ok0 and (not okn) and damp > 0.13:
                        continue
                    if nxt_tot_err > tot_err + 1.25 and damp > 0.13:
                        continue
                    dx_vec = np.array([nxt_dalpha - cur_dalpha, nxt_sbias - cur_sbias], dtype=np.float64)
                    dx2 = float(np.dot(dx_vec, dx_vec))
                    if dx2 > 1e-6 and (okn or not ok0):
                        df_vec = np.array([rkn - rk0, coren - core0], dtype=np.float64)
                        j_mat = j_mat + np.outer(df_vec - (j_mat @ dx_vec), dx_vec) / dx2
                    cur_dalpha, cur_sbias = nxt_dalpha, nxt_sbias
                    rk0, core0, phi_e0, efd0, ok0, vs0, pxy0, utan0, uret0, rcur0 = (
                        rkn,
                        coren,
                        phien,
                        efdn,
                        okn,
                        vsn,
                        pxyn,
                        utann,
                        uretn,
                        rcurn,
                    )
                    accepted_step = True
                    break
            if not accepted_step:
                break

        # Verify deepest core-taper slice (`min(core_start_mm, core_end_mm)`) also clears `min_pitch_deg`!
        if cand_setup is not None and (core_mid_mm - min_core_sched) > 0.12:
            d_core_deep = min_core_sched - core_mid_mm
            sb_deep = cand_setup.s_radial_bias_mm + cand_setup.core_cmd_gain * d_core_deep
            rk_d, _, _, _, ok_d, _, _, _, _, _ = _eval_3d_slab(
                cand_setup.b_deg,
                cand_setup.z_contact_local,
                rzc0,
                cand_setup.psi_wheel_deg,
                cand_setup.phi_contact_deg,
                cand_setup.r_cmd_base_mm,
                cand_setup.d_alpha_bias_deg,
                sb_deep,
                ubest0,
                umin0,
                umax0,
                fwd_ov0,
            )
            max_deep_rk_drift = 3.0 if (not has_b) else 2.25
            if (not ok_d) or rk_d is None or abs(target_rake_deg - rk_d) > max_deep_rk_drift:
                cand_setup = None

        if cand_setup is not None and cand_err < best_err:
            best_err = cand_err
            best_setup = cand_setup

        if best_setup is not None and best_err <= 0.95:
            break

    if best_setup is None:
        raise ValueError(
            f"3D Boolean fluting calibration failed to converge on '{manifest.machine_id}' "
            f"(target_radial_rake_deg={target_rake_deg:.2f}, core={core_start_mm:.2f}..{core_end_mm:.2f} mm)."
        )
    return best_setup


def synthesize_fluting_from_solid_cam(
    manifest: MachineManifest,
    tool_recipe: GrinderToolRecipe,
    *,
    fluting_wheel_recipe: Optional[GrinderWheelRecipe] = None,
    relief_wheel_recipe: Optional[GrinderWheelRecipe] = None,
    params: Optional[FlutingFromSolidParams] = None,
    targets: Optional[CertificationTargets] = None,
    machine_dir: Optional[Union[str, Path]] = None,
    program_name: Optional[str] = None,
    max_steps_per_block: int = 4,
    output_dir: Optional[Union[str, Path]] = None,
    wheel_library_dir: Path = DEFAULT_WORKSPACE_WHEEL_LIB_DIR,
) -> FlutingFromSolidSynthesisResult:
    """Synthesize certified Fluting-from-Solid or Multi-Wheel Complete Tool CAM (`allow_live_hardware=False`)."""
    if manifest.machine_category != "grinder" or not any(
        lk.id == "grinding_wheel" for lk in manifest.links
    ):
        raise ValueError(f"Machine '{manifest.machine_id}' is not a valid grinder manifest")

    cfg = params if params is not None else FlutingFromSolidParams()
    d_eff = float(tool_recipe.effective_diameter_mm)
    if d_eff < 4.0 - 1e-6 or d_eff > 20.0 + 1e-6:
        raise ValueError(
            f"Fluting-from-Solid CAM supports tool diameter Ø4.0..20.0 mm, got {d_eff:.3f} mm"
        )

    has_b = "B" in manifest.axis_mapping
    helix_deg = float(tool_recipe.helix_angle_deg)
    manual_swivel_applied: Optional[float] = None
    if has_b:
        effective_manifest = manifest
    else:
        if cfg.cycle_mode == "complete_tool_multiwheel":
            raise ValueError(
                f"Machine '{manifest.machine_id}' lacks a motorized rotary B axis required for "
                "single-setup multi-wheel complete tool manufacturing ('complete_tool_multiwheel'). "
                "Use 'fluting_from_solid' on 4-axis grinders or select a 5-axis XYZ+B+C grinder."
            )
        if not cfg.allow_4axis_manual_swivel_setup:
            raise ValueError(
                f"Machine '{manifest.machine_id}' lacks motorized rotary B axis; coaxial wheelhead "
                "cannot physically achieve target_radial_rake_deg in [-5..+18 deg] with Ø100-150 mm "
                "wheels without manual_swivel setup (set allow_4axis_manual_swivel_setup=True)."
            )
        effective_manifest, manual_swivel_applied = _resolve_4axis_swiveled_manifest(
            manifest,
            helix_deg,
            cfg.manual_wheelhead_swivel_deg,
            float(cfg.target_radial_rake_deg),
        )

    base_dir = (
        Path(machine_dir)
        if machine_dir is not None
        else (Path(__file__).resolve().parents[4] / "machines" / manifest.machine_id)
    )
    resolved_prog_name = (
        (program_name or "").strip()
        or f"m15_{cfg.cycle_mode}_{manifest.machine_id}_{tool_recipe.recipe_id}.nc"
    )

    ws_wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes(wheel_library_dir)}
    if fluting_wheel_recipe is not None:
        w_t1 = fluting_wheel_recipe
    else:
        needs_narrow_dish = d_eff <= 6.5 or (
            tool_recipe.num_flutes >= 4 and abs(helix_deg) <= 32.5 and d_eff <= 12.0
        )
        if needs_narrow_dish and "12V9_Dish_Diamond_125x10_D150" in ws_wheels:
            w_t1 = ws_wheels["12V9_Dish_Diamond_125x10_D150"]
        elif "1A1_Diamond_125x15_D150" in ws_wheels:
            w_t1 = ws_wheels["1A1_Diamond_125x15_D150"]
        else:
            w_t1 = next(iter(ws_wheels.values()), None)

    is_multiwheel = cfg.cycle_mode == "complete_tool_multiwheel"
    w_t2: Optional[GrinderWheelRecipe] = None
    if is_multiwheel:
        if relief_wheel_recipe is not None:
            w_t2 = relief_wheel_recipe
        else:
            for cand_id in (
                "11V9_Cup_Diamond_100x8_D220",
                "12V9_Dish_Diamond_125x10_D150",
                "1A1_Diamond_125x15_D150",
            ):
                if cand_id in ws_wheels and (w_t1 is None or cand_id != w_t1.recipe_id):
                    w_t2 = ws_wheels[cand_id]
                    break
            if w_t2 is None:
                w_t2 = w_t1

    wheel_pockets_map: Dict[str, GrinderWheelRecipe] = {}
    if w_t1 is not None:
        wheel_pockets_map["T1"] = w_t1
    if is_multiwheel and w_t2 is not None:
        wheel_pockets_map["T2"] = w_t2

    # Build solids for Stage 1 (`T1` Fluting-from-Solid)
    solids: Dict[str, LinkSolid] = {
        lk.id: build_link_solid(lk, base_dir=base_dir) for lk in effective_manifest.links
    }
    wheel_spec_t1: Optional[GeometrySpec] = effective_manifest.get_link("grinding_wheel").geometry
    if w_t1 is not None:
        w_def_t1 = wheel_recipe_to_tool_definition(w_t1)
        wheel_spec_t1 = tool_to_geometry_spec(w_def_t1)
        solids["grinding_wheel"] = build_tool_link_solid(w_def_t1)
    w_solid_t1 = solids["grinding_wheel"]

    unwrapped_c = unwrap_flute_c_angles_deg(
        tool_recipe.flute_c_angles_deg,
        c0_datum_deg=tool_recipe.c0_datum_deg,
    )
    eff_flute_len = (
        float(cfg.flute_length_mm)
        if cfg.flute_length_mm is not None
        else float(tool_recipe.flute_length_mm)
    )
    raw_stickout = float(tool_recipe.effective_stickout_mm)
    eff_oal = float(tool_recipe.effective_length_mm)
    setup_stickout = raw_stickout
    r_w1 = 0.5 * float(w_t1.effective_diameter_mm) if w_t1 is not None else 62.5
    is_w1_1a1 = w_t1 is not None and w_t1.wheel_type.upper() == "1A1"
    min_shank_clear = (
        max(24.0, 0.66 * r_w1)
        if is_w1_1a1
        else (max(22.0, 0.52 * r_w1) if helix_deg < 0.0 else max(22.0, 0.66 * r_w1))
    )
    if setup_stickout - eff_flute_len < min_shank_clear:
        min_collet_grip = 7.5 if eff_oal <= 63.0 else 10.5
        max_oal_stickout = max(setup_stickout, eff_oal - min_collet_grip)
        setup_stickout = round(
            min(max_oal_stickout, eff_flute_len + min_shank_clear),
            4,
        )
    max_setup_stickout = 59.5
    if eff_oal - setup_stickout > 43.5:
        setup_stickout = round(eff_oal - 43.5, 4)
    if setup_stickout > max_setup_stickout:
        setup_stickout = max_setup_stickout
        req_shank_clear = max(38.5, min_shank_clear - 2.0)
        if cfg.flute_length_mm is None and (setup_stickout - eff_flute_len) < req_shank_clear:
            eff_flute_len = round(max(12.0, setup_stickout - (req_shank_clear + 0.5)), 4)

    effective_recipe = tool_recipe.model_copy(
        update={
            "flute_length_mm": eff_flute_len,
            "stickout_mm": setup_stickout,
            "c0_datum_deg": float(tool_recipe.c0_datum_deg),
            "flute_c_angles_deg": [
                round(c_val - float(tool_recipe.c0_datum_deg), 6) for c_val in unwrapped_c
            ],
        }
    )

    # Pre-synthesize Stage 2 (`T2`) for ball_nose multi-wheel cycles so
    # `z_hel_start`, `z_nose_blend`, and `stickout` match Stage 2 with 0.000 deg helical phase drift!
    stage2_bn_pre: Optional[Any] = None
    preserve_tip_cap_flag = bool(
        is_multiwheel and cfg.end_geometry_mode in ("ball_nose", "corner_radius")
    )
    is_ball_nose_cap_flag = bool(is_multiwheel and cfg.end_geometry_mode == "ball_nose")
    if is_ball_nose_cap_flag and w_t2 is not None:
        stage2_bn_pre = synthesize_ballnose_5axis_cam(
            effective_manifest,
            effective_recipe,
            wheel_recipe=w_t2,
            params=BallNoseCamParams(
                cycle_mode="ball_nose",
                corner_radius_mm=cfg.corner_radius_mm,
                chamfer_width_mm=cfg.chamfer_width_mm,
                chamfer_angle_deg=cfg.chamfer_angle_deg,
                flute_length_mm=cfg.flute_length_mm,
                rough_stock_mm=min(0.06, cfg.rough_stock_mm),
                rough_passes=max(0, min(1, cfg.rough_passes)),
                finish_passes=cfg.finish_passes,
                spark_out_passes=cfg.spark_out_passes,
                cut_feed_mm_min=cfg.cut_feed_mm_min,
                plunge_feed_mm_min=cfg.plunge_feed_mm_min,
                rapid_linear_mm_min=cfg.rapid_linear_mm_min,
                rotary_index_deg_s=cfg.rotary_index_deg_s,
                safe_retract_mm=cfg.safe_retract_mm,
                tacc_s=cfg.tacc_s,
                tdec_s=cfg.tdec_s,
                include_ball_gash=True,
                include_setter_probe=False,
                max_helical_block_c_deg=cfg.max_helical_block_c_deg,
            ),
            targets=targets,
            machine_dir=base_dir,
            max_steps_per_block=max_steps_per_block,
            wheel_library_dir=wheel_library_dir,
        )
        effective_recipe = stage2_bn_pre.certification_report.tool_recipe
        eff_flute_len = float(effective_recipe.flute_length_mm)

    stickout = float(effective_recipe.effective_stickout_mm)
    wp_solid = build_workpiece_blank_solid(
        diameter_mm=d_eff,
        length_mm=effective_recipe.effective_length_mm,
        stickout_mm=stickout,
    )

    solver = KinematicTreeSolver(effective_manifest)
    collision = CollisionEngine(effective_manifest, solids)
    sensors = VirtualSensorEngine(effective_manifest, solver, solids)
    collision.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
    sensors.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")

    home = home_axes_for_manifest(effective_manifest)
    bounds_map = _bounded_limits_map(effective_manifest)
    axis_limits = default_axis_limits_for_manifest(effective_manifest)
    controller_family: ControllerFamily = "SMC606-BAS" if has_b else "SMC604-BAS"

    c_joint_sign = 1.0
    if "C" in effective_manifest.axis_mapping:
        try:
            c_joint_sign = float(
                effective_manifest.get_joint(effective_manifest.axis_mapping["C"]).sign
            )
        except KeyError:
            c_joint_sign = 1.0

    # Axial flute span & core-taper schedule (`core_start_mm` near tip -> `core_end_mm` near shank)
    z_hel_start = max(7.0, stickout - eff_flute_len)
    z_tip_core_ref = stickout - max(0.85, 0.08 * d_eff)
    r_nose_cap = 0.0
    if not preserve_tip_cap_flag:
        z_flute_exit = stickout + 0.25
    elif stage2_bn_pre is not None:
        bn_t = stage2_bn_pre.certification_report.targets
        if bn_t.radial_z_start_mm is not None:
            z_hel_start = float(bn_t.radial_z_start_mm)
        r_nose_cap = (
            float(bn_t.target_nose_radius_mm)
            if bn_t.target_nose_radius_mm is not None
            else (0.5 * d_eff if cfg.end_geometry_mode == "ball_nose" else min(1.5, 0.2 * d_eff))
        )
        z_nose_blend = (
            float(bn_t.ball_blend_z_mm)
            if bn_t.ball_blend_z_mm is not None
            else (stickout - r_nose_cap)
        )
        z_flute_exit = max(z_hel_start + 5.5, z_nose_blend + 0.35 * r_nose_cap)
        z_tip_core_ref = max(z_hel_start + 4.8, z_nose_blend - 0.5)
    elif cfg.end_geometry_mode == "ball_nose":
        r_nose_cap = 0.5 * d_eff
        z_flute_exit = max(z_hel_start + 5.5, stickout - 0.35 * d_eff)
        z_tip_core_ref = max(z_hel_start + 4.8, stickout - 0.5 * d_eff - 0.5)
    else:
        cr_eff = float(cfg.corner_radius_mm) if cfg.corner_radius_mm is not None else min(1.5, 0.2 * d_eff)
        r_nose_cap = 0.0
        z_flute_exit = max(z_hel_start + 4.0, stickout - cr_eff)
        z_tip_core_ref = z_flute_exit
    if z_tip_core_ref - z_hel_start < 5.0:
        z_hel_start = max(6.2, z_tip_core_ref - 6.0)

    eff_max_block_c = min(
        float(cfg.max_helical_block_c_deg),
        1.8 if d_eff <= 5.0 else (5.0 if d_eff < 7.0 else 7.5),
    )

    min_pitch_deg = _min_adjacent_flute_pitch_deg(unwrapped_c)
    default_core_ratio = (
        0.55 if effective_recipe.num_flutes <= 2 else (0.58 if effective_recipe.num_flutes == 3 else 0.62)
    )
    core_start_mm = (
        float(cfg.core_diameter_start_mm)
        if cfg.core_diameter_start_mm is not None
        else round(default_core_ratio * d_eff, 4)
    )
    if cfg.core_diameter_end_mm is not None:
        core_end_mm = float(cfg.core_diameter_end_mm)
    else:
        core_end_mm = round(
            core_start_mm
            + 2.0
            * max(1.0, z_tip_core_ref - z_hel_start)
            * math.tan(math.radians(float(cfg.core_taper_deg))),
            5,
        )

    if (
        core_start_mm >= 0.92 * d_eff
        or core_end_mm >= 0.92 * d_eff
        or core_start_mm < 0.24 * d_eff
        or core_end_mm < 0.24 * d_eff
    ):
        raise ValueError(
            f"Core diameter schedule ({core_start_mm:.3f} -> {core_end_mm:.3f} mm) must lie within "
            f"[0.24*D, 0.92*D) for D={d_eff:.3f} mm."
        )

    def _run_calib_for_current_manifest() -> _CalibratedFlutePassSetup:
        return _calibrate_fluting_from_solid_setup(
            effective_manifest,
            solver,
            collision,
            w_solid_t1,
            wheel_spec_t1,
            w_t1,
            d_eff=d_eff,
            stickout_mm=stickout,
            z_hel_start=z_hel_start,
            z_hel_end=z_flute_exit,
            z_tip_core_ref=z_tip_core_ref,
            preserve_tip_cap=preserve_tip_cap_flag,
            is_ball_nose_cap=is_ball_nose_cap_flag,
            preserve_od_for_relief=is_multiwheel,
            helix_deg=helix_deg,
            c_joint_sign=c_joint_sign,
            target_rake_deg=float(cfg.target_radial_rake_deg),
            core_start_mm=core_start_mm,
            core_end_mm=core_end_mm,
            min_pitch_deg=min_pitch_deg,
            bounds_map=bounds_map,
            cut_feed_mm_min=float(cfg.cut_feed_mm_min),
            max_block_c_deg=eff_max_block_c,
            max_steps_per_block=max_steps_per_block,
        )

    try:
        setup = _run_calib_for_current_manifest()
    except ValueError:
        if has_b or cfg.manual_wheelhead_swivel_deg is not None:
            raise
        sgn_fb = -1.0 if helix_deg < 0.0 else 1.0
        abs_h_fb = max(15.0, min(60.0, abs(float(helix_deg))))
        fb_setup: Optional[_CalibratedFlutePassSetup] = None
        last_err: Optional[ValueError] = None
        for ref_fb in (87.2, 84.0, 88.8, 81.5):
            cand_sw = round(-sgn_fb * max(32.0, min(64.0, ref_fb - abs_h_fb)), 4)
            if manual_swivel_applied is not None and abs(cand_sw - manual_swivel_applied) < 0.4:
                continue
            effective_manifest, manual_swivel_applied = _resolve_4axis_swiveled_manifest(
                manifest,
                helix_deg,
                cand_sw,
                float(cfg.target_radial_rake_deg),
            )
            solver = KinematicTreeSolver(effective_manifest)
            collision = CollisionEngine(effective_manifest, solids)
            sensors = VirtualSensorEngine(effective_manifest, solver, solids)
            collision.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
            sensors.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
            try:
                fb_setup = _run_calib_for_current_manifest()
                break
            except ValueError as exc_fb:
                last_err = exc_fb
        if fb_setup is None:
            assert last_err is not None
            raise last_err
        setup = fb_setup

    q_flute_base = {ax: 0.0 for ax in effective_manifest.axis_mapping}
    if has_b:
        q_flute_base["B"] = setup.b_deg
    st_f0 = solver.solve(q_flute_base, enforce_limits=False)
    r_wh_f = st_f0.mount_poses["workpiece"][:3, :3]
    t_wh_f = st_f0.mount_poses["workpiece"][:3, 3]
    r_wl_f = st_f0.link_poses["grinding_wheel"][:3, :3]
    t_wl_f = st_f0.link_poses["grinding_wheel"][:3, 3]

    jac_f = np.zeros((3, 3), dtype=np.float64)
    g_f0 = t_wl_f - t_wh_f
    for ci, ax_n in enumerate(("X", "Y", "Z")):
        qp = dict(q_flute_base)
        qp[ax_n] = 1.0
        stp = solver.solve(qp, enforce_limits=False)
        jac_f[:, ci] = (
            stp.link_poses["grinding_wheel"][:3, 3] - stp.mount_poses["workpiece"][:3, 3]
        ) - g_f0

    e_z_wh = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    p_wl_contact = r_wl_f @ setup.wheel_contact_local + t_wl_f

    z_pass_start = setup.z_pass_start_mm
    z_pass_end = setup.z_pass_end_mm
    z_core_tip_sched = setup.z_core_tip_mm

    core_mid_ref_mm = 0.5 * (core_start_mm + core_end_mm)
    z_cal_ref_sched = z_hel_start + 0.48 * max(3.0, z_core_tip_sched - z_hel_start)

    def _taper_c_comp_deg(z_val: float) -> float:
        if abs(setup.phi_core_gain) <= 1e-6 or abs(core_end_mm - core_start_mm) <= 1e-6:
            return 0.0
        span_c = max(1e-6, z_core_tip_sched - z_hel_start)
        d_core_rel = -((z_val - z_cal_ref_sched) / span_c) * (core_end_mm - core_start_mm)
        s_shift_rel = setup.core_cmd_gain * d_core_rel
        return c_joint_sign * setup.phi_core_gain * s_shift_rel

    def _solve_flute_xyz(z_val: float, radial_backoff_mm: float = 0.0) -> Tuple[float, float, float]:
        span_c = max(1e-6, z_core_tip_sched - z_hel_start)
        # Evaluate axial core-taper at actual wheel-to-core contact `z_val - z_contact_shift_mm`
        # (strictly linear in `z_val` so `(X(z), Y(z), Z(z), C(z))` stays collinear for PVT!)
        z_core_at = z_val - setup.z_contact_shift_mm
        frac_from_tip = (z_core_tip_sched - z_core_at) / span_c
        d_core_z = core_start_mm + frac_from_tip * (core_end_mm - core_start_mm)
        delta_core = d_core_z - core_mid_ref_mm
        s_shift = setup.core_cmd_gain * delta_core + radial_backoff_mm
        p_wh = (
            setup.p_xy_mid
            + s_shift * setup.retract_dir_xy
            + (setup.tan_core_gain * delta_core) * setup.tan_dir_xy
            + z_val * e_z_wh
        )
        sol = np.linalg.solve(jac_f, (r_wh_f @ p_wh + t_wh_f) - p_wl_contact)
        return (
            _clamp_within_limits(float(sol[0]), bounds_map.get("X"), margin=0.5),
            _clamp_within_limits(float(sol[1]), bounds_map.get("Y"), margin=0.5),
            _clamp_within_limits(float(sol[2]), bounds_map.get("Z"), margin=0.5),
        )

    ef_sched_params = EndfaceCamParams(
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
    pass_schedule = _build_multipass_schedule(ef_sched_params)

    lines: List[str] = [
        f"(MachineSim Studio M15 Certified Fluting-from-Solid & Multi-Wheel CAM - {manifest.machine_id})",
        (
            f"(Mode: {cfg.cycle_mode} | End: {cfg.end_geometry_mode} | D={d_eff:.3f}mm "
            f"| Rake={cfg.target_radial_rake_deg:+.2f}deg | Core={core_start_mm:.2f}->{core_end_mm:.2f}mm "
            f"| Helix={helix_deg:.2f}deg | Z={effective_recipe.num_flutes})"
        ),
        f"(T1 Fluting Wheel: {w_t1.recipe_id if w_t1 else 'manifest_default'} | C_unwrapped={unwrapped_c})",
        "G21 G90 G94 G54",
    ]
    if w_t1 is not None:
        lines.append("T1 M6")

    curr_axes: Dict[str, float] = {
        ax: round(float(home.get(ax, 0.0)), 6) for ax in effective_manifest.axis_mapping
    }
    spindle_state = False
    active_pkt = "T1" if w_t1 is not None else None
    active_wid = w_t1.recipe_id if w_t1 is not None else None
    segments: List[Smc606MotionSegment] = []

    def _emit_comment(txt: str) -> None:
        lines.append(f"({txt})")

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
        facet_kind: Optional[Literal["primary", "secondary", "gullet", "gash", "rake_flute"]] = None,
        pass_index: Optional[int] = None,
        helical_coupled: bool = False,
    ) -> None:
        next_axes = dict(curr_axes)
        word_parts: List[str] = [gcode_cmd]
        for ax in effective_manifest.axis_mapping:
            if ax in target_updates:
                val = round(float(target_updates[ax]), 5)
                next_axes[ax] = val
                word_parts.append(f"{ax}{val:.4f}")

        if gcode_cmd in ("G1", "G38.2") and feed_mm_min is not None:
            word_parts.append(f"F{float(feed_mm_min):.1f}")

        deltas = {
            ax: round(next_axes[ax] - curr_axes[ax], 6)
            for ax in effective_manifest.axis_mapping
        }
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
                active_pocket=active_pkt,
                active_wheel_id=active_wid,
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

    x_home = float(curr_axes.get("X", 0.0))
    y_home = float(curr_axes.get("Y", 0.0))
    z_home = float(curr_axes.get("Z", 60.0))

    # 1. Safe Home
    _emit_move(gcode_cmd="G0", target_updates=dict(curr_axes), phase="home")

    # 2. Optional `LTC0_TOOL_SETTER` (`single_shot_in20`) Probe Sequence (`B=0`)
    if cfg.include_setter_probe and "tool_setter" in solids and effective_manifest.virtual_sensors:
        probe_pair = _solve_collision_free_setter_probe(
            effective_manifest,
            solver,
            collision,
            sensors,
            solids["tool_setter"],
            wp_solid,
            c_probe_deg=unwrapped_c[0],
        )
        if probe_pair is not None:
            q_app, q_srch = probe_pair
            _emit_comment("Phase 1: Single-Shot LTC0 / IN20 Setter Datum Probe")
            _emit_spindle(False)
            if abs(curr_axes.get("C", 0.0) - float(q_app.get("C", 0.0))) > 1e-7:
                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"C": float(q_app.get("C", 0.0))},
                    phase="rotary_index",
                )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"X": q_app["X"], "Y": q_app["Y"], "Z": q_app["Z"]},
                phase="probe_approach",
            )
            _emit_move(
                gcode_cmd="G38.2",
                target_updates={"X": q_srch["X"], "Y": q_srch["Y"], "Z": q_srch["Z"]},
                phase="probe_search_ltc0",
                feed_mm_min=cfg.probe_feed_mm_min,
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"X": q_app["X"], "Y": q_app["Y"], "Z": q_app["Z"]},
                phase="probe_retract",
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"X": x_home, "Y": y_home, "Z": z_home},
                phase="retract",
            )

    # 3. Stage 1 (`T1`): Fluting-from-Solid + Axial Core-Taper Schedule
    rpm_t1 = int(w_t1.recommended_rpm) if w_t1 is not None else 3500
    _emit_spindle(True, rpm=rpm_t1)
    _emit_comment("--- Stage 1 (T1): Helical Fluting-from-Solid & Axial Core-Taper ---")

    if has_b and abs(curr_axes.get("B", 0.0) - setup.b_deg) > 1e-7:
        if curr_axes["Z"] < z_home - 1.0:
            _emit_move(gcode_cmd="G0", target_updates={"Z": z_home}, phase="retract")
        _emit_move(
            gcode_cmd="G0",
            target_updates={"B": setup.b_deg},
            phase="rotary_index",
        )

    dc_pass_lead = compute_helical_delta_c_deg(z_pass_start - z_hel_start, helix_deg, d_eff)
    dc_stroke_flute = compute_helical_delta_c_deg(z_pass_end - z_pass_start, helix_deg, d_eff)
    n_flute_blocks = max(
        6,
        int(math.ceil(abs(dc_stroke_flute) / eff_max_block_c)),
    )
    z_lift_clear = _clamp_within_limits(max(z_home, 55.0), bounds_map.get("Z"), margin=1.5)
    safe_radial_clear_mm = max(6.0, 0.55 * d_eff + 3.5)

    for fl_idx, c_fl_nom in enumerate(unwrapped_c, start=1):
        c_t1_start = round(c_fl_nom + setup.delta_c_align_deg, 5)
        c_pass_start = round(c_t1_start + dc_pass_lead, 5)
        _emit_comment(
            f"Flute-from-Solid {fl_idx}/{len(unwrapped_c)}: C_nom={c_fl_nom:.4f} (C_t1={c_t1_start:.4f} deg)"
        )
        for p_idx, (p_phase, backoff_mm) in enumerate(pass_schedule, start=1):
            qx_rdy, qy_rdy, qz_rdy = _solve_flute_xyz(z_pass_start, safe_radial_clear_mm)
            qx_s, qy_s, qz_s = _solve_flute_xyz(z_pass_start, backoff_mm)
            qz_safe = _clamp_within_limits(
                max(z_lift_clear, qz_rdy + float(cfg.safe_retract_mm)),
                bounds_map.get("Z"),
                margin=1.5,
            )

            if curr_axes["Z"] < qz_safe - 1e-5:
                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"Z": qz_safe},
                    phase="retract",
                    flute_index=fl_idx,
                    facet_kind="rake_flute",
                    pass_index=p_idx,
                )
            if abs(curr_axes.get("C", 0.0) - c_pass_start) > 1e-7:
                _emit_move(
                    gcode_cmd="G0",
                    target_updates={"C": c_pass_start},
                    phase="rotary_index",
                    flute_index=fl_idx,
                    facet_kind="rake_flute",
                    pass_index=p_idx,
                )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"X": qx_rdy, "Y": qy_rdy},
                phase="pre_approach",
                flute_index=fl_idx,
                facet_kind="rake_flute",
                pass_index=p_idx,
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"Z": qz_rdy},
                phase="pre_approach",
                flute_index=fl_idx,
                facet_kind="rake_flute",
                pass_index=p_idx,
            )
            _emit_move(
                gcode_cmd="G1",
                target_updates={"X": qx_s, "Y": qy_s, "Z": qz_s},
                phase="plunge_approach",
                feed_mm_min=cfg.plunge_feed_mm_min,
                flute_index=fl_idx,
                facet_kind="rake_flute",
                pass_index=p_idx,
            )

            def _nose_cap_lift_mm(z_val: float) -> float:
                if not preserve_tip_cap_flag or r_nose_cap <= 1e-4:
                    return 0.0
                z_nb = stickout - r_nose_cap
                z_front_reach = (
                    z_val
                    - min(0.0, setup.z_contact_shift_mm)
                    + 0.40 * max(0.0, setup.forward_overhang_mm)
                )
                dz_n = z_front_reach - (z_nb - 0.05)
                if dz_n <= 0.0:
                    return 0.0
                r_flat_n = max(0.0, 0.5 * d_eff - r_nose_cap)
                dz_clamped = min(r_nose_cap, max(0.0, z_front_reach - z_nb))
                r_surf_n = r_flat_n + math.sqrt(
                    max(0.0, r_nose_cap * r_nose_cap - dz_clamped * dz_clamped)
                )
                dr_nose = max(0.0, 0.5 * d_eff - r_surf_n)
                return 1.38 * dr_nose + 0.35 * (dz_n * dz_n) / max(0.8, r_nose_cap)

            n_blk_cur = n_flute_blocks
            for b_i in range(1, n_blk_cur + 1):
                fr_b = float(b_i) / float(n_blk_cur)
                z_cur = z_pass_start + fr_b * (z_pass_end - z_pass_start)
                c_cur = c_t1_start + compute_helical_delta_c_deg(
                    z_cur - z_hel_start, helix_deg, d_eff
                )
                qx_c, qy_c, qz_c = _solve_flute_xyz(z_cur, backoff_mm + _nose_cap_lift_mm(z_cur))
                _emit_move(
                    gcode_cmd="G1",
                    target_updates={"X": qx_c, "Y": qy_c, "Z": qz_c, "C": c_cur},
                    phase=p_phase,
                    feed_mm_min=cfg.cut_feed_mm_min,
                    flute_index=fl_idx,
                    facet_kind="rake_flute",
                    pass_index=p_idx,
                    helical_coupled=True,
                )

            qx_out, qy_out, qz_out = _solve_flute_xyz(z_pass_end, safe_radial_clear_mm)
            _emit_move(
                gcode_cmd="G1",
                target_updates={"X": qx_out, "Y": qy_out, "Z": qz_out},
                phase="retract",
                feed_mm_min=min(1200.0, cfg.cut_feed_mm_min * 2.5),
                flute_index=fl_idx,
                facet_kind="rake_flute",
                pass_index=p_idx,
            )
            qz_end_lift = _clamp_within_limits(
                max(z_lift_clear, curr_axes["Z"] + float(cfg.safe_retract_mm)),
                bounds_map.get("Z"),
                margin=1.5,
            )
            _emit_move(
                gcode_cmd="G0",
                target_updates={"Z": qz_end_lift},
                phase="retract",
                flute_index=fl_idx,
                facet_kind="rake_flute",
                pass_index=p_idx,
            )

    # Retract to safe home station & stop spindle after Stage 1
    _emit_spindle(False)
    if curr_axes["Z"] < z_home - 1e-6:
        _emit_move(gcode_cmd="G0", target_updates={"Z": z_home}, phase="retract")
    _emit_move(
        gcode_cmd="G0",
        target_updates={"X": x_home, "Y": y_home, "Z": z_home},
        phase="retract",
    )
    if has_b and abs(curr_axes.get("B", 0.0)) > 1e-7:
        _emit_move(gcode_cmd="G0", target_updates={"B": 0.0}, phase="rotary_index")

    # 4. Optional Stage 2 (`T2 M6`): Multi-Wheel Relief & End-Finishing Operations
    stage2_targets: Optional[CertificationTargets] = None
    if is_multiwheel and w_t2 is not None:
        _emit_comment(f"--- Safe Multi-Wheel Change Station: T1 -> T2 ({w_t2.recipe_id}) ---")
        active_pkt = "T2"
        active_wid = w_t2.recipe_id
        lines.append("T2 M6")
        tc_line_no = len(lines)
        segments.append(
            Smc606MotionSegment(
                segment_index=len(segments),
                phase="tool_change",
                motion_domain="stationary",
                active_pocket="T2",
                active_wheel_id=w_t2.recipe_id,
                start_axes=dict(curr_axes),
                target_axes=dict(curr_axes),
                delta_axes={ax: 0.0 for ax in effective_manifest.axis_mapping},
                distance_mm=0.0,
                rotary_span_deg=0.0,
                requested_speed=0.0,
                capped_speed=0.0,
                peak_speed=0.0,
                profile_shape="stationary",
                tacc_s=cfg.tacc_s,
                tdec_s=cfg.tdec_s,
                segment_time_s=0.25,
                spindle_on=False,
                is_rapid=True,
                arm_probe=False,
                latch_mode=None,
                gcode_line=tc_line_no,
            )
        )

        if cfg.end_geometry_mode in ("flat_end", "corner_chamfer"):
            # Stage 2A (`T2`): Helical OD primary & secondary relief along OD cutting edge (`unwrapped_c`)
            s2_od_params = HelicalRegrindParams(
                cycle_mode="helical_od_gash",
                rough_stock_mm=min(0.06, cfg.rough_stock_mm),
                rough_passes=max(0, min(1, cfg.rough_passes)),
                finish_passes=cfg.finish_passes,
                spark_out_passes=cfg.spark_out_passes,
                cut_feed_mm_min=cfg.cut_feed_mm_min,
                plunge_feed_mm_min=cfg.plunge_feed_mm_min,
                rapid_linear_mm_min=cfg.rapid_linear_mm_min,
                rotary_index_deg_s=cfg.rotary_index_deg_s,
                safe_retract_mm=cfg.safe_retract_mm,
                tacc_s=cfg.tacc_s,
                tdec_s=cfg.tdec_s,
                include_end_gash=False,
                include_gullet_pass=False,
                include_setter_probe=False,
                max_helical_block_c_deg=min(4.5, float(cfg.max_helical_block_c_deg)),
            )
            stage2_od = synthesize_helical_regrind_cam(
                effective_manifest,
                effective_recipe,
                wheel_recipe=w_t2,
                params=s2_od_params,
                targets=targets,
                machine_dir=base_dir,
                max_steps_per_block=max_steps_per_block,
                wheel_library_dir=wheel_library_dir,
            )
            s2_prim_samples = [
                float(fl_s2.measured_od_primary_deg)
                for rs_s2 in stage2_od.certification_report.radial_slice_results
                for fl_s2 in rs_s2.flute_results
                if fl_s2.measured_od_primary_deg is not None
            ]
            nom_od_prim = float(
                targets.target_od_primary_clearance_deg or targets.target_primary_clearance_deg
                if targets is not None
                else effective_recipe.primary_clearance_deg
            )
            s2_prim_all_ok = all(
                fl_s2.od_primary_pass
                for rs_s2 in stage2_od.certification_report.radial_slice_results
                for fl_s2 in rs_s2.flute_results
            )
            if s2_prim_samples and (not s2_prim_all_ok):
                mean_s2_prim = sum(s2_prim_samples) / float(len(s2_prim_samples))
                if abs(mean_s2_prim - nom_od_prim) > 0.45:
                    adj_prim = max(
                        3.5,
                        min(25.0, round(nom_od_prim - 0.85 * (mean_s2_prim - nom_od_prim), 4)),
                    )
                    stage2_od = synthesize_helical_regrind_cam(
                        effective_manifest,
                        effective_recipe.model_copy(update={"primary_clearance_deg": adj_prim}),
                        wheel_recipe=w_t2,
                        params=s2_od_params,
                        targets=targets,
                        machine_dir=base_dir,
                        max_steps_per_block=max_steps_per_block,
                        wheel_library_dir=wheel_library_dir,
                    )
            # Stage 2B (`T2`): End-Face relief aligned to the inner rake edge
            dc_to_tip_ef = compute_helical_delta_c_deg(stickout - z_hel_start, helix_deg, d_eff)
            phi_ef_align = (
                180.0
                if has_b
                else _infer_4axis_workhead_ref_azimuth_deg(effective_manifest, solver)[0]
            )
            align_shift_ef = (phi_ef_align - setup.phi_top_deg) / c_joint_sign
            rake_c_shift_ef = -c_joint_sign * setup.ef_dtheta_deg
            c_floor_after_od = max(
                [float(curr_axes.get("C", 0.0))]
                + [float(sg.target_axes.get("C", 0.0)) for sg in stage2_od.smc606_plan.segments]
            )
            ef_c_list: List[float] = []
            for c_fl_s in unwrapped_c:
                cand_ef = c_fl_s + dc_to_tip_ef + align_shift_ef + rake_c_shift_ef
                prev_ef = ef_c_list[-1] if ef_c_list else c_floor_after_od
                while cand_ef < prev_ef - 1e-6:
                    cand_ef += 360.0
                ef_c_list.append(round(cand_ef, 6))

            ef_recipe_s2 = effective_recipe.model_copy(
                update={
                    "c0_datum_deg": ef_c_list[0],
                    "flute_c_angles_deg": [round(c_v - ef_c_list[0], 6) for c_v in ef_c_list],
                }
            )
            ef_targets_s2 = targets
            ch_safe_slice_r: Optional[float] = None
            if cfg.end_geometry_mode == "corner_chamfer":
                w_ch_val = float(cfg.chamfer_width_mm)
                r_flat_in = max(0.35, 0.5 * d_eff - w_ch_val)
                ch_safe_slice_r = round(min(0.375 * d_eff, max(0.28, 0.65 * r_flat_in)), 5)
                base_ef_t = (
                    targets
                    if targets is not None
                    else CertificationTargets.from_tool_recipe(effective_recipe)
                )
                ef_targets_s2 = base_ef_t.model_copy(update={"slice_radius_mm": ch_safe_slice_r})

            stage2_ef = synthesize_endface_cam(
                effective_manifest,
                ef_recipe_s2,
                wheel_recipe=w_t2,
                params=EndfaceCamParams(
                    rough_stock_mm=min(0.06, cfg.rough_stock_mm),
                    rough_passes=max(0, min(1, cfg.rough_passes)),
                    finish_passes=cfg.finish_passes,
                    spark_out_passes=cfg.spark_out_passes,
                    cut_feed_mm_min=cfg.cut_feed_mm_min,
                    plunge_feed_mm_min=cfg.plunge_feed_mm_min,
                    rapid_linear_mm_min=cfg.rapid_linear_mm_min,
                    rotary_index_deg_s=cfg.rotary_index_deg_s,
                    safe_retract_mm=cfg.safe_retract_mm,
                    tacc_s=cfg.tacc_s,
                    tdec_s=cfg.tdec_s,
                    include_setter_probe=False,
                ),
                targets=ef_targets_s2,
                machine_dir=base_dir,
                max_steps_per_block=max_steps_per_block,
                wheel_library_dir=wheel_library_dir,
            )

            # Concatenate Stage 2A (excluding trailing M30) + Stage 2B (+ optional Stage 2C Corner-Chamfer Bevel)
            od_lines_raw = [ln for ln in stage2_od.gcode_text.splitlines() if ln.strip() != "M30"]
            ef_lines_raw = stage2_ef.gcode_text.splitlines()
            if cfg.end_geometry_mode == "corner_chamfer":
                ef_lines_raw = [ln for ln in ef_lines_raw if ln.strip() != "M30"]
            s2_gcode_lines = od_lines_raw + ef_lines_raw
            od_offset = len(od_lines_raw)
            s2_segs = list(stage2_od.smc606_plan.segments) + [
                sg.model_copy(
                    update={"gcode_line": (sg.gcode_line or 1) + od_offset}
                )
                for sg in stage2_ef.smc606_plan.segments
            ]

            if cfg.end_geometry_mode == "corner_chamfer":
                stage2_ch_full = synthesize_ballnose_5axis_cam(
                    effective_manifest,
                    effective_recipe,
                    wheel_recipe=w_t2,
                    params=BallNoseCamParams(
                        cycle_mode="corner_chamfer",
                        chamfer_width_mm=cfg.chamfer_width_mm,
                        chamfer_angle_deg=cfg.chamfer_angle_deg,
                        flute_length_mm=eff_flute_len,
                        rough_stock_mm=min(0.06, cfg.rough_stock_mm),
                        rough_passes=max(0, min(1, cfg.rough_passes)),
                        finish_passes=cfg.finish_passes,
                        spark_out_passes=cfg.spark_out_passes,
                        cut_feed_mm_min=cfg.cut_feed_mm_min,
                        plunge_feed_mm_min=cfg.plunge_feed_mm_min,
                        rapid_linear_mm_min=cfg.rapid_linear_mm_min,
                        rotary_index_deg_s=cfg.rotary_index_deg_s,
                        safe_retract_mm=cfg.safe_retract_mm,
                        tacc_s=cfg.tacc_s,
                        tdec_s=cfg.tdec_s,
                        include_ball_gash=False,
                        include_setter_probe=False,
                        max_helical_block_c_deg=cfg.max_helical_block_c_deg,
                    ),
                    targets=targets,
                    machine_dir=base_dir,
                    max_steps_per_block=max_steps_per_block,
                    wheel_library_dir=wheel_library_dir,
                )
                ch_all_lines = stage2_ch_full.gcode_text.splitlines()
                ch_hdr_idx = next(
                    (
                        i_l
                        for i_l, ln_c in enumerate(ch_all_lines)
                        if "Phase 2C: Coordinated XYZ+C Corner-Chamfer Bevel" in ln_c
                    ),
                    None,
                )
                if ch_hdr_idx is not None:
                    ch_start_line_1based = ch_hdr_idx + 1
                    ch_tail_lines = ["M3 S3500"] + ch_all_lines[ch_hdr_idx:]
                    prev_s2_len = len(s2_gcode_lines)
                    s2_gcode_lines.extend(ch_tail_lines)
                    ch_tail_segs = [
                        sg_c.model_copy(
                            update={
                                "gcode_line": max(
                                    1,
                                    (sg_c.gcode_line or ch_start_line_1based)
                                    - ch_hdr_idx
                                    + prev_s2_len
                                    + 1,
                                )
                            }
                        )
                        for sg_c in stage2_ch_full.smc606_plan.segments
                        if (sg_c.gcode_line or 0) >= ch_start_line_1based
                    ]
                    s2_segs.extend(ch_tail_segs)

            ef_upd: Dict[str, Any] = {
                "check_endface_metrology": True,
                "endface_flute_c_deg": list(ef_c_list),
                "target_primary_clearance_deg": float(effective_recipe.primary_clearance_deg),
                "target_od_primary_clearance_deg": nom_od_prim,
            }
            if ch_safe_slice_r is not None:
                ef_upd["slice_radius_mm"] = ch_safe_slice_r
                ef_upd["min_land_width_mm"] = round(
                    min(
                        float(stage2_od.certification_report.targets.min_land_width_mm),
                        0.40 * float(effective_recipe.primary_land_width_mm),
                    ),
                    4,
                )
            stage2_targets = stage2_od.certification_report.targets.model_copy(update=ef_upd)
        else:
            if stage2_bn_pre is not None:
                stage2_bn = stage2_bn_pre
            else:
                bn_mode_s2: Literal["ball_nose", "corner_radius"] = (
                    "ball_nose" if cfg.end_geometry_mode == "ball_nose" else "corner_radius"
                )
                stage2_bn = synthesize_ballnose_5axis_cam(
                    effective_manifest,
                    effective_recipe,
                    wheel_recipe=w_t2,
                    params=BallNoseCamParams(
                        cycle_mode=bn_mode_s2,
                        corner_radius_mm=cfg.corner_radius_mm,
                        chamfer_width_mm=cfg.chamfer_width_mm,
                        chamfer_angle_deg=cfg.chamfer_angle_deg,
                        flute_length_mm=eff_flute_len,
                        rough_stock_mm=min(0.06, cfg.rough_stock_mm),
                        rough_passes=max(0, min(1, cfg.rough_passes)),
                        finish_passes=cfg.finish_passes,
                        spark_out_passes=cfg.spark_out_passes,
                        cut_feed_mm_min=cfg.cut_feed_mm_min,
                        plunge_feed_mm_min=cfg.plunge_feed_mm_min,
                        rapid_linear_mm_min=cfg.rapid_linear_mm_min,
                        rotary_index_deg_s=cfg.rotary_index_deg_s,
                        safe_retract_mm=cfg.safe_retract_mm,
                        tacc_s=cfg.tacc_s,
                        tdec_s=cfg.tdec_s,
                        include_ball_gash=True,
                        include_setter_probe=False,
                        max_helical_block_c_deg=cfg.max_helical_block_c_deg,
                    ),
                    targets=targets,
                    machine_dir=base_dir,
                    max_steps_per_block=max_steps_per_block,
                    wheel_library_dir=wheel_library_dir,
                )
            s2_gcode_lines = stage2_bn.gcode_text.splitlines()
            s2_segs = stage2_bn.smc606_plan.segments
            stage2_targets = stage2_bn.certification_report.targets

        # Stitch Stage-2 G-code & motion segments (skipping Stage-2 modal preamble & M30)
        line_map_s2: Dict[int, int] = {}
        for idx_l2, raw_l2 in enumerate(s2_gcode_lines, start=1):
            stripped_l2 = raw_l2.strip()
            if not stripped_l2:
                continue
            if stripped_l2.startswith("G21 ") or stripped_l2 == "M30":
                continue
            lines.append(raw_l2)
            line_map_s2[idx_l2] = len(lines)

        for seg2 in s2_segs:
            deltas2 = {
                ax: round(float(seg2.target_axes.get(ax, curr_axes[ax])) - curr_axes[ax], 6)
                for ax in effective_manifest.axis_mapping
            }
            mapped_ln = line_map_s2.get(seg2.gcode_line or -1, len(lines))
            if seg2.phase == "home":
                if not any(abs(v) > 1e-7 for v in deltas2.values()):
                    continue
                timing_h2 = compute_t_profile_timing(
                    deltas2,
                    requested_linear_speed_mm_s=float(cfg.rapid_linear_mm_min) / 60.0,
                    requested_rotary_speed_deg_s=float(cfg.rotary_index_deg_s),
                    axis_limits=axis_limits,
                    tacc_s=cfg.tacc_s,
                    tdec_s=cfg.tdec_s,
                )
                segments.append(
                    Smc606MotionSegment(
                        segment_index=len(segments),
                        phase="rotary_index",
                        motion_domain=timing_h2.motion_domain,
                        active_pocket="T2",
                        active_wheel_id=w_t2.recipe_id,
                        start_axes=dict(curr_axes),
                        target_axes={
                            ax: float(seg2.target_axes.get(ax, curr_axes[ax]))
                            for ax in effective_manifest.axis_mapping
                        },
                        delta_axes=deltas2,
                        distance_mm=timing_h2.distance_mm,
                        rotary_span_deg=timing_h2.rotary_span_deg,
                        requested_speed=timing_h2.requested_speed,
                        capped_speed=timing_h2.capped_speed,
                        peak_speed=timing_h2.peak_speed,
                        profile_shape=timing_h2.profile_shape,
                        tacc_s=timing_h2.tacc_s,
                        tdec_s=timing_h2.tdec_s,
                        segment_time_s=timing_h2.segment_time_s,
                        spindle_on=False,
                        is_rapid=True,
                        arm_probe=False,
                        latch_mode=None,
                        gcode_line=mapped_ln,
                    )
                )
            else:
                segments.append(
                    seg2.model_copy(
                        update={
                            "segment_index": len(segments),
                            "active_pocket": "T2",
                            "active_wheel_id": w_t2.recipe_id,
                            "start_axes": dict(curr_axes),
                            "delta_axes": deltas2,
                            "gcode_line": mapped_ln,
                        }
                    )
                )
            for ax in effective_manifest.axis_mapping:
                if ax in seg2.target_axes:
                    curr_axes[ax] = float(seg2.target_axes[ax])
    else:
        # Single-wheel Fluting-from-Solid: already stopped & retracted at home
        pass

    lines.append("M30")
    gcode_text = "\n".join(lines) + "\n"

    total_time_s = round(sum(s.segment_time_s for s in segments), 6)
    feed_pol: Literal[
        "per_domain_no_mixed_mm_deg",
        "helical_contact_arc_mm_pvt",
        "swept_5axis_contact_arc_mm_pvt",
        "pvt_common_timebase_contact_arc_mm",
    ] = (
        "swept_5axis_contact_arc_mm_pvt"
        if any(s.motion_domain == "xyz_b_c_swept" for s in segments)
        else "helical_contact_arc_mm_pvt"
    )
    smc606_plan = Smc606MotionPlan(
        controller_family=controller_family,
        machine_id=manifest.machine_id,
        program_name=resolved_prog_name,
        allow_live_hardware=False,
        latch_mode="single_shot_in20",
        feed_metric_policy=feed_pol,
        c0_datum_deg=round(float(effective_recipe.c0_datum_deg), 6),
        unwrapped_flute_c_deg=unwrapped_c,
        wheel_pockets={k: v.recipe_id for k, v in wheel_pockets_map.items()},
        manual_wheelhead_swivel_deg=manual_swivel_applied,
        axis_limits=axis_limits,
        total_segments=len(segments),
        total_cycle_time_s=total_time_s,
        segments=segments,
    )

    # 5. Build CertificationTargets & run closed-loop 3D Boolean + Multi-Flute Metrology Gate
    hel_span = max(3.0, z_core_tip_sched - z_hel_start)
    entry_min_frac = 0.54 if d_eff <= 5.0 else 0.25
    z_full_entry = min(
        z_hel_start + (0.74 if setup.z_pass_start_mm > z_hel_start - 1.5 else 0.62) * hel_span,
        max(
            z_hel_start + entry_min_frac * hel_span,
            setup.z_pass_start_mm - min(0.0, setup.u_min_cut_mm) + 0.55,
        ),
    )
    if preserve_tip_cap_flag:
        if stage2_bn_pre is not None and stage2_bn_pre.certification_report.targets.radial_z_slices_mm:
            s2_zs = sorted(float(z) for z in stage2_bn_pre.certification_report.targets.radial_z_slices_mm)
            z_sl_lo = max(z_hel_start + 1.5, s2_zs[0])
            z_sl_hi = min(
                s2_zs[-1],
                max(z_sl_lo + 0.85, min(s2_zs[0] + 0.95, z_core_tip_sched - 0.50)),
            )
            default_z_slices = [round(z_sl_lo, 4), round(z_sl_hi, 4)]
        else:
            z_cal_cap = z_hel_start + 0.48 * max(3.0, z_core_tip_sched - z_hel_start)
            default_z_slices = [
                round(max(z_hel_start + 1.2, z_cal_cap - 0.06), 4),
                round(min(z_core_tip_sched - 0.35, z_cal_cap + 0.10), 4),
            ]
    elif is_multiwheel:
        dz_od_entry = 43.5 * math.pi * d_eff / (
            360.0 * max(0.25, abs(math.tan(math.radians(helix_deg))))
        )
        z_s1_mw = max(
            z_full_entry,
            z_hel_start + max(0.30 * max(3.0, stickout - z_hel_start), dz_od_entry),
        )
        default_z_slices = [
            round(z_s1_mw, 4),
            round(max(z_s1_mw + 1.5, z_hel_start + 0.48 * hel_span), 4),
        ]
    else:
        upper_frac = 0.75 if has_b else 0.70
        if setup.z_pass_start_mm > z_hel_start - 1.5 or d_eff <= 5.0:
            default_z_slices = [
                round(z_full_entry, 4),
                round(
                    min(
                        z_core_tip_sched - 0.85,
                        max(z_full_entry + 1.5, z_hel_start + upper_frac * hel_span),
                    ),
                    4,
                ),
            ]
        else:
            default_z_slices = [
                round(z_full_entry, 4),
                round(max(z_full_entry + 2.5, z_hel_start + upper_frac * hel_span), 4),
            ]
    base_targets = (
        stage2_targets
        if stage2_targets is not None
        else (
            targets
            if targets is not None
            else CertificationTargets.from_tool_recipe(effective_recipe)
        )
    )
    ef_flute_c_override = list(base_targets.endface_flute_c_deg or unwrapped_c)

    min_gullet_default = round(
        max(0.12, 0.018 * math.pi * (0.5 * d_eff) ** 2 / max(1, effective_recipe.num_flutes)),
        4,
    )
    nom_core_taper_deg = round(
        math.degrees(
            math.atan2(
                0.5 * (core_end_mm - core_start_mm),
                max(1e-6, z_core_tip_sched - z_hel_start),
            )
        ),
        4,
    )
    resolved_cert_targets = base_targets.model_copy(
        update={
            "check_endface_metrology": (
                bool(base_targets.check_endface_metrology) if is_multiwheel else False
            ),
            "endface_flute_c_deg": ef_flute_c_override,
            "od_tol_mm": (
                max(float(base_targets.od_tol_mm), 0.14)
                if is_multiwheel
                else base_targets.od_tol_mm
            ),
            "land_tol_mm": max(float(base_targets.land_tol_mm), 0.28) if is_multiwheel else base_targets.land_tol_mm,
            "od_secondary_tol_deg": (
                max(
                    float(base_targets.od_secondary_tol_deg),
                    3.25 if preserve_tip_cap_flag else 2.25,
                )
                if is_multiwheel
                else base_targets.od_secondary_tol_deg
            ),
            "check_radial_metrology": True,
            "check_flute_gullet_metrology": True,
            "check_od_relief_on_radial_slice": bool(is_multiwheel),
            "radial_z_slices_mm": (
                list(targets.radial_z_slices_mm)
                if (targets is not None and targets.radial_z_slices_mm)
                else default_z_slices
            ),
            "radial_flute_c_at_z_start_deg": list(unwrapped_c),
            "radial_z_start_mm": round(z_hel_start, 6),
            "radial_helix_angle_deg": helix_deg,
            "radial_workhead_top_azimuth_deg": setup.phi_top_deg,
            "target_outer_diameter_mm": d_eff,
            "target_radial_rake_deg": float(cfg.target_radial_rake_deg),
            "radial_rake_tol_deg": max(
                float(base_targets.radial_rake_tol_deg),
                1.65 if is_multiwheel else 1.45,
            ),
            "core_diameter_start_mm": round(core_start_mm, 5),
            "core_diameter_end_mm": round(core_end_mm, 5),
            "z_core_start_mm": round(z_core_tip_sched, 5),
            "z_core_end_mm": round(z_hel_start, 5),
            "target_core_taper_deg": (
                targets.target_core_taper_deg
                if (targets is not None and targets.target_core_taper_deg is not None)
                else nom_core_taper_deg
            ),
            "core_taper_tol_deg": max(float(base_targets.core_taper_tol_deg), 0.85),
            "core_diameter_tol_mm": max(0.22, min(0.45, 0.04 * d_eff)),
            "min_gullet_area_mm2": (
                targets.min_gullet_area_mm2
                if (targets is not None and targets.min_gullet_area_mm2 is not None)
                else min_gullet_default
            ),
            "min_web_thickness_ratio": 0.22,
            "max_web_thickness_ratio": 0.90,
        }
    )

    cert_report, stl_bytes, md_text, cert_frames, cert_plugin = run_grinder_cam_certification(
        gcode_text,
        effective_manifest,
        machine_dir=base_dir,
        program_name=resolved_prog_name,
        tool_recipe=effective_recipe,
        wheel_recipe=w_t1,
        wheel_pockets=wheel_pockets_map if wheel_pockets_map else None,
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

    return FlutingFromSolidSynthesisResult(
        gcode_text=gcode_text,
        smc606_plan=smc606_plan,
        params=cfg,
        effective_manifest=effective_manifest,
        wheel_pockets=wheel_pockets_map,
        certification_report=cert_report,
        stl_bytes=stl_bytes,
        markdown_report=md_text,
        frames=cert_frames,
        plugin=cert_plugin,
    )
