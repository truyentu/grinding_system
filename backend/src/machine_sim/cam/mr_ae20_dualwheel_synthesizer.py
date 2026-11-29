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
    compute_t_profile_timing,
    default_axis_limits_for_manifest,
    unwrap_flute_c_angles_deg,
)
from machine_sim.cam.mr_ae20_probing import (
    MrAe20MountingUncertainty,
    MrAe20ProbingConfig,
    MrAe20ProbingResult,
    apply_setter_offset_to_manifest,
    build_prefluted_endmill_solid,
    compute_rotary_pad_left_offset_ratio,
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
from machine_sim.core.geometry_builder import LinkSolid, build_link_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest, RevolvedProfileGeometrySpec
from machine_sim.drivers.trajectory_player import home_axes_for_manifest
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin


class MrAe20DualWheelCamParams(BaseModel):
    """Process, dual-wheel wear & calibration parameters for `MR-AE20` single-setup CAM."""

    model_config = ConfigDict(extra="ignore")

    wheel1_nominal_diameter_mm: float = Field(default=120.0, gt=50.0, le=250.0)
    wheel2_nominal_diameter_mm: float = Field(default=125.0, gt=50.0, le=250.0)
    wheel1_wear_mm: float = Field(default=0.0, ge=0.0, le=12.0)
    wheel2_wear_mm: float = Field(default=0.0, ge=0.0, le=12.0)
    wheel2_width_mm: float = Field(default=10.0, gt=3.0, le=25.0)
    spacer_width_mm: float = Field(default=4.5, ge=2.0, le=15.0)
    wheel1_width_mm: float = Field(default=7.3, gt=3.0, le=15.0)
    setter_offset_xyz_mm: Tuple[float, float, float] = (0.0, 0.0, 0.0)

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
    secondary_land_span_mm: float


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

    z_sp_end = w_w2 + w_sp
    z_w1_apex = z_sp_end + max(1.5, w_w1 - 1.2)
    z_w1_outer = z_sp_end + w_w1
    r_bore = 16.0
    r_spacer = 24.0

    new_profile_rz = [
        [r_bore, 0.0],
        [round(r_eff2, 6), 0.0],
        [round(r_eff2, 6), round(w_w2, 6)],
        [r_spacer, round(w_w2, 6)],
        [r_spacer, round(z_sp_end, 6)],
        [round(max(26.0, r_eff1 - 6.0), 6), round(z_sp_end, 6)],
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

    # 1. Apply independent dual-wheel wear / dressing width & setter offsets
    eff_manifest, r_eff1, r_eff2 = apply_dualwheel_wear_and_setter_to_manifest(manifest, cfg)
    solids: Dict[str, LinkSolid] = {
        lk.id: build_link_solid(lk, base_dir=base_dir) for lk in eff_manifest.links
    }
    solver = KinematicTreeSolver(eff_manifest)
    bounds_map = _bounded_limits_map(eff_manifest)
    axis_limits = default_axis_limits_for_manifest(eff_manifest)
    home = home_axes_for_manifest(eff_manifest)

    # 2. Construct physical pre-fluted helical workpiece with unknown mounting error & run blind probing
    actual_stickout = float(tool_recipe.effective_stickout_mm) + float(mnt.stickout_offset_mm)
    initial_wp_solid = build_prefluted_endmill_solid(
        tool_recipe,
        actual_stickout_mm=actual_stickout,
        actual_c0_deg=float(mnt.actual_c0_deg),
    )
    is_unequal = tool_recipe.pitch_mode == "unequal"
    probe_cfg = MrAe20ProbingConfig(
        probe_all_flutes=is_unequal,
        setter_offset_xyz_mm=cfg.setter_offset_xyz_mm,
    )
    probe_res = run_mr_ae20_two_station_probing(
        manifest,
        tool_recipe,
        mounting=mnt,
        config=probe_cfg,
        machine_dir=base_dir,
        workpiece_solid=initial_wp_solid,
    )

    measured_stickout = float(probe_res.measured_stickout_mm)
    rec_c_cmds_mod = [float(v) % 360.0 for v in probe_res.recovered_commanded_c_deg]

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

    d_eff = float(tool_recipe.effective_diameter_mm)
    r_tool = 0.5 * d_eff
    n_sec_wheel = 256
    r_ap1 = r_eff1 * math.cos(math.pi / float(n_sec_wheel))
    r_ap2 = r_eff2 * math.cos(math.pi / float(n_sec_wheel))

    # 3. Secant Midpoint Compensation for Phase 2B (Secondary) & Phase 2C (Primary)
    alpha1 = float(
        targets.target_primary_clearance_deg
        if targets is not None
        else tool_recipe.primary_clearance_deg
    )
    alpha2 = float(
        (targets.target_secondary_clearance_deg if targets is not None else tool_recipe.secondary_clearance_deg)
        or 20.0
    )
    w1 = float(
        targets.target_land_width_mm
        if targets is not None
        else tool_recipe.primary_land_width_mm
    )

    # Available solid tooth land chord at r_slice = 0.375 * D_eff before back gullet wall
    r_slice = (
        float(targets.slice_radius_mm)
        if (targets is not None and targets.slice_radius_mm is not None)
        else 0.375 * d_eff
    )
    sorted_rel = sorted(float(a) % 360.0 for a in tool_recipe.flute_c_angles_deg)
    min_pitch = (
        min(
            (sorted_rel[(i + 1) % len(sorted_rel)] - sorted_rel[i]) % 360.0
            for i in range(len(sorted_rel))
        )
        if len(sorted_rel) > 1
        else 360.0
    )
    gullet_span_deg = min(56.0, max(32.0, 0.46 * min_pitch))
    tooth_land_deg = max(25.0, min_pitch - gullet_span_deg)
    u_cyl_max = math.sqrt(max(0.2, r_tool * r_tool - r_slice * r_slice))
    u_tooth_avail = min(u_cyl_max, r_slice * math.sin(math.radians(min(82.0, tooth_land_deg - 4.0))))
    w2 = max(0.35, min(1.25, 1.15 * w1, max(0.38, u_tooth_avail - w1 - 0.08)))

    z_edge = z_wp_center
    z_wheel_1, z_wheel_2 = compute_secant_midpoint_wheel_z_mm(
        z_edge_mm=z_edge,
        w1_mm=w1,
        w2_mm=w2,
        alpha1_deg=alpha1,
        alpha2_deg=alpha2,
        r_eff2_mm=r_eff2,
    )
    z_axis_prim = _clamp_ax("Z", z_wheel_1 - z_w0, bounds_map)
    z_axis_sec = _clamp_ax("Z", z_wheel_2 - z_w0, bounds_map)

    apex_skim_mm = 0.004
    dz0_prim = z_edge - (z_w0 + z_axis_prim)
    dz_kink_prim = (z_edge - w1) - (z_w0 + z_axis_prim)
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
    w_w2 = float(cfg.wheel2_width_mm)
    outer_cover_margin = min(0.25, 0.04 * r_tool)
    acute_protrusion_mm = (
        r_tool * math.sin(math.radians(90.0 - min_pitch))
        if min_pitch < 90.0 - 1e-4
        else 0.0
    )
    min_safe_y_inner = max(0.15, acute_protrusion_mm + (0.22 if acute_protrusion_mm > 0.0 else 0.0))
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
    z_w1_outer = z_sp_end + float(cfg.wheel1_width_mm)
    theta_gash = float(cfg.gash_quadrant_angle_deg)
    z_gash_contact_world = z_wp_center + 0.42 * r_tool
    z_wheel_gash = z_gash_contact_world + r_ap1 * math.sin(math.radians(theta_gash))
    z_axis_gash = _clamp_ax("Z", z_wheel_gash - z_w0, bounds_map)

    y_tool_gash_world = y_w0 + z_w1_outer - 0.12 * r_tool
    y_axis_gash = _clamp_ax("Y", y_tool_gash_world - y_wp_0, bounds_map)
    x_rim1_gash = x_w0 - r_ap1 * math.cos(math.radians(theta_gash))
    gash_depth = (
        float(cfg.gash_axial_depth_mm)
        if cfg.gash_axial_depth_mm is not None
        else max(0.45, min(1.05, 0.16 * r_tool))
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
    nc_lines: List[str] = [
        f"(M16 REAL MR-AE20 DUAL-WHEEL CAM - {eff_manifest.machine_id})",
        f"(RECIPE={tool_recipe.recipe_id} D={d_eff:.3f}MM FLUTES={tool_recipe.num_flutes} PITCH={tool_recipe.pitch_mode})",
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
        facet_kind: Optional[Literal["primary", "secondary", "gullet", "gash", "rake_flute"]] = None,
        pass_index: Optional[int] = None,
        active_wheel_id: Optional[str] = None,
        nc_override_target: Optional[Mapping[str, float]] = None,
        nc_feed_val: Optional[float] = None,
        seg_latch_mode: Optional[
            Literal["single_shot_in20", "single_shot_in21"]
        ] = None,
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
    # PHASE 1: Station 1 (`X0` / `IN20`) + Station 2 (`5-Step C0` / `IN21`)
    # ------------------------------------------------------------------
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

    nc_lines.append("(PHASE 1B: STATION 2 5-STEP ROTARY FLUTE SETTER LTC1 / IN21)")
    lat_c1 = float(probe_res.latched_c_raw_deg[0])
    c_gullet_entry = round(lat_c1 - 9.0, 6)
    dc_overtravel_deg = min(2.5, math.degrees(0.45 / max(r_tool, 0.5)))
    c_srch_end = round(lat_c1 + dc_overtravel_deg, 6)

    blade_half_x = float(s2_he[0])
    axial_depth_center = (
        float(probe_res.axial_probe_depth_mm) + blade_half_x
        if float(tool_recipe.helix_angle_deg) >= 0.0
        else float(probe_res.axial_probe_depth_mm) - blade_half_x
    )
    x_s2_pocket = _clamp_ax(
        "X", (x_s2_center + axial_depth_center) - x_collet_0 - measured_stickout, bounds_map
    )
    x_s2_outside = _clamp_ax(
        "X", (x_s2_center - 20.0) - x_collet_0 - measured_stickout, bounds_map
    )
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

    # ------------------------------------------------------------------
    # PHASE 2A: End-Face Center Gash on Wheel #1 Outer (+Y, Lower Quadrant)
    # ------------------------------------------------------------------
    nc_lines.append("(PHASE 2A: WHEEL #1 OUTER +Y LOWER-QUADRANT END-FACE GASH)")
    gash_line_start = len(nc_lines) + 1
    x_gash_safe = _clamp_ax("X", x_axis_gash_fin - float(cfg.safe_retract_mm), bounds_map)
    x_gash_pre = _clamp_ax("X", x_axis_gash_fin - 1.5, bounds_map)

    min_post_probe_c_advance = max(6.0, dc_overtravel_deg + 3.5)
    c_floor = float(curr_q["C"]) + min_post_probe_c_advance
    raw_gash_candidates = sorted(
        [
            (orig_idx, _unwrap_above_floor((c_mod + 68.0) % 360.0, c_floor))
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
        {"X": min(float(curr_q["X"]), x_gash_safe), "Y": y_axis_gash, "Z": z_axis_gash, "C": curr_q["C"]},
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
        # Feed backoff clear of Wheel #1 BEFORE rapid index!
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
    # PHASE 2B: Secondary Clearance on Wheel #2 Inner 1A1 (`Low-Z = z_axis_sec`)
    # ------------------------------------------------------------------
    nc_lines.append("(PHASE 2B: WHEEL #2 INNER -Y 1A1 SECONDARY CLEARANCE LOW-Z)")
    feed_backoff_w2 = max(1.8, 0.48 * r_tool)
    x_w2_safe = _clamp_ax(
        "X",
        min(x_axis_sec_fin, x_axis_prim_fin) - max(float(cfg.safe_retract_mm), feed_backoff_w2 + 3.0),
        bounds_map,
    )

    c_floor = float(curr_q["C"])
    sec_c_list: List[float] = []
    for c_mod in rec_c_cmds_mod:
        c_sec_k = _unwrap_above_floor(c_mod, c_floor)
        sec_c_list.append(c_sec_k)
        c_floor = c_sec_k

    # Safe retracted shift from Wheel #1 (+Y) to Wheel #2 (-Y, Low-Z)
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
                p_phase,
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
                    p_phase,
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

    # ------------------------------------------------------------------
    # PHASE 2C: Primary Clearance on Wheel #2 Inner 1A1 (`Mid-Z = z_axis_prim`, LAST!)
    # ------------------------------------------------------------------
    nc_lines.append("(PHASE 2C: WHEEL #2 INNER -Y 1A1 PRIMARY CLEARANCE MID-Z BURR-FREE WIPE)")
    c_floor = float(curr_q["C"])
    prim_c_list: List[float] = []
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
                p_phase,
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
                    p_phase,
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

    # Return to safe Load Pose with spindle OFF
    _emit_seg(
        "return_home",
        {"X": float(home["X"]), "Y": float(home["Y"]), "Z": float(home["Z"]), "C": curr_q["C"]},
        is_rapid=True,
        spindle_on=False,
    )
    nc_lines.append("M30")
    gcode_text = "\n".join(nc_lines) + "\n"

    total_time_s = round(sum(s.segment_time_s for s in segments), 9)
    motion_plan = Smc606MotionPlan(
        machine_id=eff_manifest.machine_id,
        controller_family="SMC604-BAS",
        program_name=resolved_prog_name,
        allow_live_hardware=False,
        latch_mode="dual_station_in20_in21",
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
        else CertificationTargets.from_tool_recipe(tool_recipe)
    )
    resolved_targets = base_targets.model_copy(
        update={
            "endface_flute_c_deg": prim_c_list,
            "endface_u_max_mm": ef_u_max,
            "trailing_relief_sign": -1,
        }
    )

    cert_rep, stl_bytes, cert_md, _frames, _plugin = run_grinder_cam_certification(
        gcode_text,
        eff_manifest,
        machine_dir=base_dir,
        program_name=resolved_prog_name,
        tool_recipe=tool_recipe,
        targets=resolved_targets,
        datum_mode="raw_wcs",
        max_steps_per_block=max_steps_per_block,
        output_dir=output_dir,
        initial_workpiece_solid=initial_wp_solid,
    )
    gash_removed_vol = round(
        sum(
            float(f.process_output.removed_volume_mm3)
            for f in _frames
            if f.process_output is not None
            and f.source_line is not None
            and gash_line_start <= int(f.source_line) <= gash_line_end
        ),
        6,
    )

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
        tool_recipe=tool_recipe,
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
        secondary_land_span_mm=round(w2, 6),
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
