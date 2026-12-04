"""TDD test suite for Milestone M16:
- M16.1: Real `mr_ae20_dualwheel_grinder` v1.1 manifest (`XY+C / Z`, Y-spindle coaxial
  dual-wheel `revolved_profile`, Z-mounted 2-station tool setter `LTC0_AXIAL_SETTER` +
  `LTC1_ROTARY_SETTER`) & closed-loop 2-station probing (`mr_ae20_probing.py`).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import List

import numpy as np
import pytest

from machine_sim.certification.workspace_catalog import GrinderToolRecipe
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import build_link_solid, export_solid_to_glb
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest, RevolvedProfileGeometrySpec
from machine_sim.drivers.trajectory_player import TrajectoryPlayer, home_axes_for_manifest
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MACHINES_ROOT = STUDIO_ROOT / "machines"
DUALWHEEL_DIR = MACHINES_ROOT / "mr_ae20_dualwheel_grinder"
LEGACY_MR_DIR = MACHINES_ROOT / "mr_ae20_4axis_grinder"
MANIFEST_SCHEMA_PATH = STUDIO_ROOT / "docs" / "contracts" / "machine-manifest.v1.1.schema.json"


def _circular_diff_deg(a: float, b: float) -> float:
    return abs((float(a) - float(b) + 180.0) % 360.0 - 180.0)


def test_m16_1_mr_ae20_dualwheel_manifest_v11_kinematics_dualwheel_pack_and_sample_cycle() -> None:
    """Verify `mr_ae20_dualwheel_grinder` v1.1 contract, kinematics, coaxial dual-wheel pack, and 2-station setter."""
    assert LEGACY_MR_DIR.joinpath("machine.json").is_file()
    manifest_path = DUALWHEEL_DIR / "machine.json"
    cycle_path = DUALWHEEL_DIR / "sample_cycle.json"
    assert manifest_path.is_file(), "Missing machines/mr_ae20_dualwheel_grinder/machine.json"
    assert cycle_path.is_file(), "Missing machines/mr_ae20_dualwheel_grinder/sample_cycle.json"

    raw_manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    schema = json.loads(MANIFEST_SCHEMA_PATH.read_text(encoding="utf-8"))
    for req_key in schema["required"]:
        assert req_key in raw_manifest, f"Missing required v1.1 schema key: {req_key}"
    assert set(raw_manifest.keys()).issubset(set(schema["properties"].keys()))

    manifest = MachineManifest.load_file(manifest_path)
    assert manifest.schema_version == "1.1"
    assert manifest.machine_id == "mr_ae20_dualwheel_grinder"
    assert manifest.machine_category == "grinder"
    assert manifest.world_up == "+Z"
    assert set(manifest.axis_mapping.keys()) == {"X", "Y", "Z", "C"}
    assert "B" not in manifest.axis_mapping

    # 1. Exact branched kinematic chain: base -> J_Y -> J_X -> c_workhead -> J_C
    j_y = manifest.get_joint(manifest.axis_mapping["Y"])
    j_x = manifest.get_joint(manifest.axis_mapping["X"])
    j_z = manifest.get_joint(manifest.axis_mapping["Z"])
    j_c = manifest.get_joint(manifest.axis_mapping["C"])

    assert j_y.parent == "base" and j_y.child == "y_saddle"
    assert j_x.parent == "y_saddle" and j_x.child == "x_table"
    j_wh = next(j for j in manifest.joints if j.child == "c_workhead")
    assert j_wh.parent == "x_table"
    assert j_c.parent == "c_workhead" and j_c.child == "c_spindle_er32"
    assert j_z.parent == "z_column" and j_z.child == "z_slide_head"

    solver = KinematicTreeSolver(manifest)
    home_q = home_axes_for_manifest(manifest)
    st_home = solver.solve(home_q)

    # Workpiece +Z axis points along world +X, and +C obeys right-hand rule around world +X
    wp_z_world = st_home.mount_poses["workpiece"][:3, 2]
    np.testing.assert_allclose(wp_z_world, [1.0, 0.0, 0.0], atol=1e-6)
    st_c90 = solver.solve({**home_q, "C": 90.0})
    wp_y_at_c0 = st_home.mount_poses["workpiece"][:3, 1]
    wp_y_at_c90 = st_c90.mount_poses["workpiece"][:3, 1]
    np.testing.assert_allclose(wp_y_at_c0, [0.0, 1.0, 0.0], atol=1e-6)
    np.testing.assert_allclose(wp_y_at_c90, [0.0, 0.0, 1.0], atol=1e-6)

    # Wheel spindle axis is parallel to world +Y (perpendicular 90 deg to tool X)
    wheel_z_world = st_home.link_poses["grinding_wheel"][:3, 2]
    np.testing.assert_allclose(wheel_z_world, [0.0, 1.0, 0.0], atol=1e-6)

    # 2. Coaxial Dual-Wheel Pack revolved_profile (Wheel #2 1A1 -Y + ~4.5mm spacer + Wheel #1 bevel +Y)
    wheel_link = manifest.get_link("grinding_wheel")
    assert isinstance(wheel_link.geometry, RevolvedProfileGeometrySpec)
    rz = np.asarray(wheel_link.geometry.profile_rz, dtype=np.float64)
    # Check recessed spacer around z_w in [10.0, 14.5] between two large-diameter wheels
    r_max = float(np.max(rz[:, 0]))
    assert r_max >= 55.0
    low_z_rim = rz[(rz[:, 1] <= 10.1) & (rz[:, 0] >= r_max - 1.0)]
    high_z_rim = rz[(rz[:, 1] >= 14.4) & (rz[:, 0] >= 50.0)]
    spacer_pts = rz[(rz[:, 1] >= 10.0) & (rz[:, 1] <= 14.5) & (rz[:, 0] < 35.0) & (rz[:, 0] > 18.0)]
    assert len(low_z_rim) >= 2, "Wheel #2 (inner -Y 1A1 flat OD rim) missing"
    assert len(high_z_rim) >= 1, "Wheel #1 (outer +Y gashing bevel rim) missing"
    assert len(spacer_pts) >= 2, "~4.5 mm coaxial spacer recess missing"

    # 3. Dual-Station Tool Setter mounted on z_slide_head (moves with Z!)
    sensor_ids = {s.id: s for s in manifest.virtual_sensors}
    assert "LTC0_AXIAL_SETTER" in sensor_ids
    assert "LTC1_ROTARY_SETTER" in sensor_ids
    assert sensor_ids["LTC0_AXIAL_SETTER"].plc_input == "IN20"
    assert sensor_ids["LTC1_ROTARY_SETTER"].plc_input == "IN21"

    st_z_shift = solver.solve({**home_q, "Z": float(home_q["Z"]) - 15.0})
    for s_spec in manifest.virtual_sensors:
        dz_world = (
            st_z_shift.link_poses[s_spec.sensor_link][2, 3]
            - st_home.link_poses[s_spec.sensor_link][2, 3]
        )
        assert dz_world == pytest.approx(-15.0, abs=1e-6)

    # 4. Watertight 2-manifold GLBs + zero-crash Home + non-convex wheel decomposition in plugin
    solids = {}
    for link in manifest.links:
        assert link.visibility_group is not None
        solid = build_link_solid(link, base_dir=DUALWHEEL_DIR)
        assert solid.is_watertight, f"{link.id} is not watertight"
        assert solid.volume_mm3 > 0.0
        glb = export_solid_to_glb(solid)
        assert glb[:4] == b"glTF"
        solids[link.id] = solid

    hood = manifest.get_link("splash_hood")
    assert hood.visibility_group == "SHELL_HOOD"
    assert hood.default_visibility == "XRAY_GHOST"
    assert hood.xray_alpha == pytest.approx(0.18)

    col = CollisionEngine(manifest, solids)
    rep_home = col.check(st_home, ProcessIOState(spindle_on=False, is_rapid=True))
    assert rep_home.has_fatal_crash is False

    plugin = GrindingSubtractivePlugin()
    plugin.initialize_workpiece({"diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0})
    plugin.set_wheel_manifold(solids["grinding_wheel"].manifold, wheel_spec=wheel_link.geometry)
    assert plugin._wedge_verts is not None, "Dual-wheel pack must use convex sector wedge decomposition"

    # 5. Sample cycle executes cleanly with zero crashes and triggers both IN20 and IN21
    cycle_data = json.loads(cycle_path.read_text(encoding="utf-8"))
    player = TrajectoryPlayer.from_manifest_and_cycle(manifest, DUALWHEEL_DIR, cycle_data)
    summary = player.run_all(stop_on_crash=True)
    assert summary.crashed is False
    latched_inputs = {ev.plc_input for ev in summary.probe_events}
    assert {"IN20", "IN21"}.issubset(latched_inputs)


@pytest.mark.parametrize(
    ("diameter_mm", "num_flutes", "flute_angles", "helix_deg", "stickout_offset_mm", "c0_actual_deg"),
    [
        (4.0, 2, [0.0, 180.0], 30.0, -1.5, 37.4),
        (6.0, 3, [0.0, 120.0, 240.0], 35.0, 0.85, 142.8),
        (10.0, 4, [0.0, 90.0, 180.0, 270.0], 30.0, -0.65, 251.2),
        (12.0, 4, [0.0, 85.0, 180.0, 265.0], 38.0, 1.5, 19.6),
        (12.0, 4, [0.0, 83.0, 175.0, 268.0], 34.0, -0.9, 213.7),
        (16.0, 4, [0.0, 90.0, 180.0, 270.0], 35.0, -1.1, 318.9),
        (20.0, 4, [0.0, 85.0, 180.0, 265.0], 32.0, 1.25, 89.5),
        (8.0, 4, [0.0, 65.0, 165.0, 230.0], 0.0, -1.5, 0.0),
        (14.0, 4, [0.0, 85.0, 180.0, 265.0], -32.0, 1.5, 359.995),
    ],
)
def test_m16_1_closed_loop_two_station_probing_recovers_stickout_and_c0_across_4_to_20mm(
    diameter_mm: float,
    num_flutes: int,
    flute_angles: List[float],
    helix_deg: float,
    stickout_offset_mm: float,
    c0_actual_deg: float,
) -> None:
    """Verify closed-loop 2-station probing recovers stickout <= 2 um and C0/flute angles <= 0.05 deg."""
    from machine_sim.cam.mr_ae20_probing import (
        MrAe20MountingUncertainty,
        MrAe20ProbingConfig,
        run_mr_ae20_two_station_probing,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    nominal_stickout = 35.0
    recipe = GrinderToolRecipe(
        recipe_id=f"probe_d{int(diameter_mm)}_z{num_flutes}",
        name=f"D{diameter_mm} Z{num_flutes}",
        diameter_mm=diameter_mm,
        num_flutes=num_flutes,
        flute_length_mm=24.0,
        overall_length_mm=75.0,
        shank_diameter_mm=diameter_mm,
        stickout_mm=nominal_stickout,
        helix_angle_deg=helix_deg,
        c0_datum_deg=0.0,
        flute_c_angles_deg=flute_angles,
    )
    is_unequal = recipe.pitch_mode == "unequal"
    mounting = MrAe20MountingUncertainty(
        stickout_offset_mm=stickout_offset_mm,
        actual_c0_deg=c0_actual_deg,
    )
    cfg = MrAe20ProbingConfig(
        probe_all_flutes=is_unequal,
        setter_offset_xyz_mm=(0.12, -0.08, 0.05),
    )

    res = run_mr_ae20_two_station_probing(
        manifest,
        recipe,
        mounting=mounting,
        config=cfg,
        machine_dir=DUALWHEEL_DIR,
    )

    expected_stickout = nominal_stickout + stickout_offset_mm
    assert abs(res.measured_stickout_mm - expected_stickout) <= 0.002, (
        f"Stickout error {abs(res.measured_stickout_mm - expected_stickout):.6f} mm > 0.002 mm"
    )
    sym_p = res.symmetry_period_deg
    c0_mod_err = abs((res.c0_datum_deg - c0_actual_deg + 0.5 * sym_p) % sym_p - 0.5 * sym_p)
    assert c0_mod_err <= 0.05, (
        f"C0 error {c0_mod_err:.4f} deg (mod {sym_p} deg) > 0.05 deg"
    )
    assert len(res.recovered_commanded_c_deg) == num_flutes
    exp_cmds_sorted = sorted((c0_actual_deg + rel) % 360.0 for rel in flute_angles)
    rec_cmds_sorted = sorted(c % 360.0 for c in res.recovered_commanded_c_deg)
    # Handle 0/360 wraparound when matching sorted angle sets
    best_set_err = min(
        max(
            _circular_diff_deg(rec_cmds_sorted[(idx + s) % num_flutes], exp_cmds_sorted[idx])
            for idx in range(num_flutes)
        )
        for s in range(num_flutes)
    )
    assert best_set_err <= 0.05, f"Recovered flute angle set max error {best_set_err:.4f} deg > 0.05 deg"

    assert res.max_overtravel_mm < 1.5
    assert res.max_peripheral_sweep_mm < 1.5
    assert res.z_lifted_before_x_retract is True
    assert res.critical_collision_count == 0

    # Verify analytical compensation terms match spec formulas
    expected_dc_helix = (
        360.0
        * res.axial_probe_depth_mm
        * math.tan(math.radians(helix_deg))
        / (math.pi * diameter_mm)
    )
    expected_dc_pad = math.degrees(math.asin(res.pad_elevation_mm / (0.5 * diameter_mm)))
    assert res.helix_twist_comp_deg == pytest.approx(expected_dc_helix, abs=1e-4)
    assert res.pad_elevation_comp_deg == pytest.approx(expected_dc_pad, abs=1e-4)


def test_m16_1_rotary_probe_safety_invariant_rejects_x_retract_before_z_lift() -> None:
    """Verify mandatory safety invariant: -X retract while probe pad is still immersed in flute gullet is rejected."""
    from machine_sim.cam.mr_ae20_probing import (
        RotaryProbeSafetyViolationError,
        validate_five_step_rotary_probe_sequence,
    )

    safe_steps = [
        {"step": "enter_x_high_z", "axes": {"X": 6.0, "Y": 92.0, "Z": 8.0, "C": 15.0}},
        {"step": "plunge_z_gullet", "axes": {"X": 6.0, "Y": 92.0, "Z": -2.5, "C": 15.0}},
        {"step": "latch_c_rake", "axes": {"X": 6.0, "Y": 92.0, "Z": -2.5, "C": 42.0}},
        {"step": "lift_z_clear", "axes": {"X": 6.0, "Y": 92.0, "Z": 8.0, "C": 42.0}},
        {"step": "retract_x", "axes": {"X": -35.0, "Y": 92.0, "Z": 8.0, "C": 42.0}},
    ]
    validate_five_step_rotary_probe_sequence(safe_steps, safe_z_floor_mm=4.0)

    unsafe_steps = [
        {"step": "enter_x_high_z", "axes": {"X": 6.0, "Y": 92.0, "Z": 8.0, "C": 15.0}},
        {"step": "plunge_z_gullet", "axes": {"X": 6.0, "Y": 92.0, "Z": -2.5, "C": 15.0}},
        {"step": "latch_c_rake", "axes": {"X": 6.0, "Y": 92.0, "Z": -2.5, "C": 42.0}},
        # VIOLATION: retracting -X while Z=-2.5 is still immersed inside helical flute!
        {"step": "retract_x_premature", "axes": {"X": -35.0, "Y": 92.0, "Z": -2.5, "C": 42.0}},
    ]
    with pytest.raises(RotaryProbeSafetyViolationError, match="Z"):
        validate_five_step_rotary_probe_sequence(unsafe_steps, safe_z_floor_mm=4.0)


# ---------------------------------------------------------------------------
# M16.2: Dual-Wheel CAM Synthesizer (Gash -> Secondary -> Primary), Wear Comp & SIL
# ---------------------------------------------------------------------------


def test_m16_2_secant_midpoint_compensation_and_y_boundary_formulas() -> None:
    """Verify exact Secant Midpoint Compensation equations and nonlinear wear shift."""
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        compute_secant_midpoint_wheel_z_mm,
    )

    z_edge = 160.0
    w1 = 1.0
    w2 = 1.2
    alpha1 = 8.0
    alpha2 = 20.0
    r_unworn = 62.5
    r_worn = 60.5  # 2.0 mm radial wear on Wheel #2

    z1_unworn, z2_unworn = compute_secant_midpoint_wheel_z_mm(
        z_edge_mm=z_edge,
        w1_mm=w1,
        w2_mm=w2,
        alpha1_deg=alpha1,
        alpha2_deg=alpha2,
        r_eff2_mm=r_unworn,
    )
    assert z1_unworn == pytest.approx(z_edge - 0.5 * w1 - r_unworn * math.sin(math.radians(alpha1)), abs=1e-9)
    assert z2_unworn == pytest.approx(
        z_edge - 0.5 * (w1 + w2) - r_unworn * math.sin(math.radians(alpha2)), abs=1e-9
    )
    assert z_edge > z1_unworn > z2_unworn

    z1_worn, z2_worn = compute_secant_midpoint_wheel_z_mm(
        z_edge_mm=z_edge,
        w1_mm=w1,
        w2_mm=w2,
        alpha1_deg=alpha1,
        alpha2_deg=alpha2,
        r_eff2_mm=r_worn,
    )
    # Worn wheel has smaller R_eff2 -> Z_wheel rises closer to Z_edge!
    assert z1_worn > z1_unworn
    assert z2_worn > z2_unworn


@pytest.mark.parametrize(
    (
        "diameter_mm",
        "num_flutes",
        "flute_angles",
        "wheel1_wear_mm",
        "wheel2_wear_mm",
        "wheel2_width_mm",
        "stickout_offset_mm",
        "c0_actual_deg",
    ),
    [
        (4.0, 2, [0.0, 180.0], 0.0, 0.0, 10.0, -1.2, 42.0),
        (6.0, 3, [0.0, 120.0, 240.0], 0.6, 0.8, 10.0, 0.9, 131.5),
        (10.0, 4, [0.0, 90.0, 180.0, 270.0], 0.0, 0.0, 10.0, -0.5, 215.0),
        (12.0, 4, [0.0, 85.0, 180.0, 265.0], 1.1, 1.4, 10.0, 1.35, 18.4),
        # R_tool > W_wheel2 on Ø16-20 mm -> automatic safe Y step while keeping y_inner_edge >= 0!
        (16.0, 4, [0.0, 90.0, 180.0, 270.0], 0.5, 0.9, 7.5, -0.8, 304.0),
        (20.0, 4, [0.0, 85.0, 180.0, 265.0], 0.8, 1.2, 8.0, 1.1, 76.2),
    ],
)
def test_m16_2_dualwheel_cam_synthesis_certifies_pass_across_4_to_20mm_and_wear_matrix(
    diameter_mm: float,
    num_flutes: int,
    flute_angles: List[float],
    wheel1_wear_mm: float,
    wheel2_wear_mm: float,
    wheel2_width_mm: float,
    stickout_offset_mm: float,
    c0_actual_deg: float,
) -> None:
    """Verify full single-setup cycle: Phase 1 (X0+C0) -> Phase 2A (Gash) -> Phase 2B (Secondary) -> Phase 2C (Primary)."""
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    land_w = round(max(0.45, min(1.15, 0.095 * diameter_mm)), 3)
    recipe = GrinderToolRecipe(
        recipe_id=f"m16_d{int(diameter_mm)}_z{num_flutes}",
        name=f"M16 D{diameter_mm} Z{num_flutes}",
        diameter_mm=diameter_mm,
        num_flutes=num_flutes,
        flute_length_mm=22.0,
        overall_length_mm=75.0,
        shank_diameter_mm=diameter_mm,
        stickout_mm=35.0,
        helix_angle_deg=32.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=land_w,
        c0_datum_deg=0.0,
        flute_c_angles_deg=flute_angles,
    )
    params = MrAe20DualWheelCamParams(
        wheel1_wear_mm=wheel1_wear_mm,
        wheel2_wear_mm=wheel2_wear_mm,
        wheel2_width_mm=wheel2_width_mm,
        setter_offset_xyz_mm=(0.05, -0.04, 0.03),
        rough_stock_mm=0.08,
        rough_passes=1,
        finish_passes=1,
        spark_out_passes=1,
    )
    mounting = MrAe20MountingUncertainty(
        stickout_offset_mm=stickout_offset_mm,
        actual_c0_deg=c0_actual_deg,
    )

    res = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=params,
        mounting=mounting,
        machine_dir=DUALWHEEL_DIR,
    )

    assert res.certification.verdict == "PASS", (
        f"Expected PASS on D{diameter_mm} Z{num_flutes}, got {res.certification.failure_reasons}"
    )
    assert res.certification.trajectory_safety.critical_crash_count == 0
    assert res.certification.subtractive_summary.is_watertight_stl is True
    assert len(res.stl_bytes) > 200
    assert res.gash_removed_volume_mm3 > 0.0
    assert res.min_y_inner_edge_mm >= -1e-6

    r_tool = 0.5 * diameter_mm
    if r_tool <= wheel2_width_mm - 0.5:
        assert res.used_y_step_traverse is False
    elif r_tool > wheel2_width_mm:
        assert res.used_y_step_traverse is True

    # Verify strict phase execution order: Phase 1 Probe -> Phase 2A Gash -> Phase 2B Secondary -> Phase 2C Primary
    facet_order = [
        seg.facet_kind
        for seg in res.motion_plan.segments
        if seg.spindle_on and (not seg.is_rapid) and seg.facet_kind is not None
    ]
    assert "gash" in facet_order
    assert "secondary" in facet_order
    assert "primary" in facet_order
    first_gash = facet_order.index("gash")
    last_gash = len(facet_order) - 1 - facet_order[::-1].index("gash")
    first_sec = facet_order.index("secondary")
    last_sec = len(facet_order) - 1 - facet_order[::-1].index("secondary")
    first_prim = facet_order.index("primary")
    assert first_gash <= last_gash < first_sec <= last_sec < first_prim


def test_m16_2_dualwheel_smc606_loopback_sil_passes_with_live_hardware_locked() -> None:
    """Verify closed-loop 127.0.0.1 SoftPLC SIL passes on `mr_ae20_dualwheel_grinder` and blocks non-loopback."""
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        run_mr_ae20_dualwheel_sil,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = GrinderToolRecipe(
        recipe_id="m16_sil_d12_unequal",
        name="M16 SIL D12 Unequal",
        diameter_mm=12.0,
        num_flutes=4,
        flute_length_mm=22.0,
        overall_length_mm=75.0,
        shank_diameter_mm=12.0,
        stickout_mm=35.0,
        helix_angle_deg=35.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=1.0,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    params = MrAe20DualWheelCamParams(
        wheel1_wear_mm=0.4,
        wheel2_wear_mm=0.7,
        rough_passes=0,
        finish_passes=1,
        spark_out_passes=0,
    )
    mounting = MrAe20MountingUncertainty(stickout_offset_mm=0.75, actual_c0_deg=53.2)

    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=params,
        mounting=mounting,
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn.certification.verdict == "PASS"

    with pytest.raises(PermissionError):
        run_mr_ae20_dualwheel_sil(syn, allow_live_hardware=True)
    with pytest.raises(PermissionError):
        run_mr_ae20_dualwheel_sil(syn, host="192.168.1.100")

    sil_rep = run_mr_ae20_dualwheel_sil(syn, host="127.0.0.1", allow_live_hardware=False)
    assert sil_rep.allow_live_hardware is False
    assert sil_rep.sil_pass is True, f"SIL failed: {sil_rep.failure_reasons}"
    assert sil_rep.probe_in20_latched is True
    assert sil_rep.probe_in21_latched is True
    assert sil_rep.critical_crash_count == 0
    assert sil_rep.is_watertight_stock is True

    # Negative SIL check: if Station 2 (probe_search_ltc1) fails to latch IN21, SIL must fail
    from machine_sim.cam.smc606_sil_runner import run_smc606_closed_loop_sil

    miss_in21_plan = syn.motion_plan.model_copy(deep=True)
    for seg_m in miss_in21_plan.segments:
        if seg_m.phase == "probe_search_ltc1":
            seg_m.target_axes["C"] = float(seg_m.start_axes["C"]) + 0.05
            seg_m.delta_axes["C"] = 0.05
    sil_miss_rep = run_smc606_closed_loop_sil(
        miss_in21_plan,
        syn.effective_manifest,
        tool_recipe=syn.tool_recipe,
        targets=syn.resolved_targets,
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=DUALWHEEL_DIR,
        initial_workpiece_solid=syn.initial_workpiece_solid,
    )
    assert sil_miss_rep.probe_in20_latched is True
    assert sil_miss_rep.probe_in21_latched is False
    assert sil_miss_rep.sil_pass is False
    assert any("IN21" in r or "ltc1" in r for r in sil_miss_rep.failure_reasons)


# ===========================================================================
# M16.3 — SMC604-BAS Dual-Station X+C Latch Post, Bench SIL & FastAPI
# ===========================================================================


def test_m16_3_smc604_basic_dual_latch_post_sdk_arities_and_bench_sil() -> None:
    """Verify SMC604-BAS ReviewOnly=1 dual-latch X+C post, mixed-family guard, +Z lift guard & Bench SIL."""
    import hashlib

    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty
    from machine_sim.cam.smc600_basic_post import (
        compile_smc600_basic_package,
        verify_smc600_basic_source,
    )
    from machine_sim.cam.smc600_bench_sil import (
        DEFAULT_WORKSPACE_BENCH_STATUS_JSON,
        run_smc600_bench_sil_qualification,
    )

    bench_ledger_before = hashlib.sha256(
        DEFAULT_WORKSPACE_BENCH_STATUS_JSON.read_bytes()
    ).hexdigest()

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = GrinderToolRecipe(
        recipe_id="m16_3_post_d10_unequal",
        name="M16.3 Post D10 Unequal",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=22.0,
        overall_length_mm=72.0,
        shank_diameter_mm=10.0,
        stickout_mm=35.0,
        helix_angle_deg=35.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.9,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=MrAe20DualWheelCamParams(
            wheel1_wear_mm=0.5,
            wheel2_wear_mm=0.8,
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=-0.85, actual_c0_deg=128.4),
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn.certification.verdict == "PASS"

    with pytest.raises(PermissionError):
        compile_smc600_basic_package(
            syn.motion_plan, syn.certification, allow_live_hardware=True
        )

    for latch_fam in ("channel_20170308", "legacy_axis"):
        pkg = compile_smc600_basic_package(
            syn.motion_plan,
            syn.certification,
            latch_family=latch_fam,
            allow_live_hardware=False,
        )
        assert pkg.controller_family == "SMC604-BAS"
        assert pkg.review_only == 1
        assert pkg.allow_live_hardware is False
        assert pkg.static_audit.audit_pass is True, pkg.static_audit.all_errors
        assert pkg.static_audit.review_only_locked is True
        assert pkg.static_audit.sdk_export_count == 1014
        assert len(pkg.static_audit.unresolved_smc_symbols) == 0
        assert len(pkg.static_audit.forbidden_violations) == 0

        in20_steps = [s for s in pkg.hmi_recipe.steps if s.arm_probe_in20]
        in21_steps = [s for s in pkg.hmi_recipe.steps if s.arm_probe_in21]
        assert len(in20_steps) == 2
        assert len(in21_steps) == 1
        assert all(s.probe_axis_index == 0 and s.probe_input_no == 20 for s in in20_steps)
        assert in21_steps[0].probe_axis_index == 3
        assert in21_steps[0].probe_input_no == 21
        assert in20_steps[0].step_index < in20_steps[1].step_index < in21_steps[0].step_index

        assert "ElseIf StepKind(StepIdx)=3 Then" in pkg.basic_source
        assert "ElseIf StepKind(StepIdx)=4 Then" in pkg.basic_source
        assert "SMCSetAxisIOMap(0,4,6,20,0)" in pkg.basic_source
        assert "SMCSetAxisIOMap(3,4,6,21,0)" in pkg.basic_source
        assert "SMCSetIoDstpMode(0,1,0)" in pkg.basic_source
        assert "SMCSetIoDstpMode(0,0,0)" in pkg.basic_source
        assert "SMCSetIoDstpMode(3,1,0)" in pkg.basic_source
        assert "SMCSetIoDstpMode(3,0,0)" in pkg.basic_source
        assert "DatumOffsetX=" in pkg.basic_source
        assert "DatumOffsetC=" in pkg.basic_source
        assert "NominalLatchX=PreSearchX+StepNomLatch(StepIdx)" in pkg.basic_source
        assert "NominalLatchC=PreSearchC+StepNomLatch(StepIdx)" in pkg.basic_source
        assert "RotPocketImmersed=" in pkg.basic_source

        if latch_fam == "channel_20170308":
            assert "SMCLtcSetSource(" in pkg.basic_source
            assert "SMCSetLatchMode(" not in pkg.basic_source
            # Tamper test: mixing legacy_axis symbol into channel_20170308 program must fail audit
            tampered = pkg.basic_source.replace(
                "PublishHmiTelemetry()\nNext StepIdx",
                "LatchCount=SMCGetLatchFlag(0)\n    PublishHmiTelemetry()\nNext StepIdx",
            )
            tampered_audit = verify_smc600_basic_source(
                tampered, controller_family="SMC604-BAS"
            )
            assert tampered_audit.audit_pass is False
            assert any("Mixed latch" in err for err in tampered_audit.forbidden_violations)
        else:
            assert "SMCSetLatchMode(" in pkg.basic_source
            assert "SMCLtcSetSource(" not in pkg.basic_source

    # Compile-time safety check: swapping -X retract BEFORE +Z lift after probe_search_ltc1 MUST fail!
    bad_plan = syn.motion_plan.model_copy(deep=True)
    idx_ltc1 = next(
        i for i, s in enumerate(bad_plan.segments) if s.phase == "probe_search_ltc1"
    )
    # Swap Step (4) (+Z lift) and Step (5) (-X retract)
    bad_plan.segments[idx_ltc1 + 1], bad_plan.segments[idx_ltc1 + 2] = (
        bad_plan.segments[idx_ltc1 + 2],
        bad_plan.segments[idx_ltc1 + 1],
    )
    with pytest.raises(ValueError, match="UNSAFE_ROTARY_PROBE_RETRACT_BEFORE_Z_LIFT"):
        compile_smc600_basic_package(
            bad_plan, syn.certification, allow_live_hardware=False
        )

    # Loopback 127.0.0.1 Bench SIL qualification (9/9 SIL_SIMULATED_PASS)
    bench_rep = run_smc600_bench_sil_qualification(
        plan=syn.motion_plan,
        manifest=syn.effective_manifest,
        tool_recipe=syn.tool_recipe,
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=DUALWHEEL_DIR,
    )
    assert bench_rep.qualification_status == "SIL_SIMULATED_PASS", [
        (c.id, c.status, c.observations) for c in bench_rep.cases if c.status != "SIL_SIMULATED_PASS"
    ]
    assert bench_rep.passed_cases == 9
    assert bench_rep.total_cases == 9
    assert bench_rep.hardware_connected is False
    assert bench_rep.allow_live_hardware is False
    l02_case = next(c for c in bench_rep.cases if c.id == "L02")
    assert l02_case.metrics.get("dual_station_x_c_latch_verified") is True
    assert l02_case.metrics.get("mandatory_z_lift_before_x_retract_verified") is True

    bench_ledger_after = hashlib.sha256(
        DEFAULT_WORKSPACE_BENCH_STATUS_JSON.read_bytes()
    ).hexdigest()
    assert bench_ledger_after == bench_ledger_before


def test_m16_3_cam_package_exports_and_fastapi_dualwheel_endpoints() -> None:
    """Verify cam/__init__.py exports, FastAPI synthesize-mr-ae20-dualwheel, artifacts & metrology slice."""
    from fastapi.testclient import TestClient

    import machine_sim.cam as cam_mod
    from machine_sim.server.app import create_app

    for expected_sym in (
        "MrAe20DualWheelCamParams",
        "MrAe20DualWheelSynthesisResult",
        "MrAe20MountingUncertainty",
        "MrAe20ProbingConfig",
        "MrAe20ProbingResult",
        "compute_secant_midpoint_wheel_z_mm",
        "run_mr_ae20_two_station_probing",
        "synthesize_mr_ae20_dualwheel_cam",
        "run_mr_ae20_dualwheel_sil",
    ):
        assert hasattr(cam_mod, expected_sym), f"Missing export {expected_sym} in machine_sim.cam"

    app = create_app()
    with TestClient(app) as client:
        # 1. Live hardware lock must reject with 403
        r_forbid = client.post(
            "/api/machines/mr_ae20_dualwheel_grinder/cam/synthesize-mr-ae20-dualwheel",
            json={"allow_live_hardware": True},
        )
        assert r_forbid.status_code == 403

        # 2. Single-station or non-grinder machines must reject with 400
        r_wrong = client.post(
            "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-mr-ae20-dualwheel",
            json={"allow_live_hardware": False},
        )
        assert r_wrong.status_code == 400

        # 3. Full synthesis + SMC604-BAS + SIL on mr_ae20_dualwheel_grinder
        r_ok = client.post(
            "/api/machines/mr_ae20_dualwheel_grinder/cam/synthesize-mr-ae20-dualwheel",
            json={
                "tool_recipe_id": "10mm_4flute_standard",
                "flute_c_angles_deg": [0.0, 85.0, 180.0, 265.0],
                "stickout_offset_mm": 0.90,
                "actual_c0_deg": 214.5,
                "wheel1_wear_mm": 0.5,
                "wheel2_wear_mm": 0.8,
                "wheel2_width_mm": 10.0,
                "rough_passes": 0,
                "finish_passes": 1,
                "spark_out_passes": 0,
                "include_smc600_package": True,
                "run_sil_verification": True,
                "sync_to_session": True,
                "allow_live_hardware": False,
            },
        )
        assert r_ok.status_code == 200, r_ok.text
        data = r_ok.json()
        assert data["verdict"] == "PASS"
        assert data["smc604_606_release_authorized"] is True
        assert data["probing_summary"]["stickout_error_um"] <= 2.0
        assert data["probing_summary"]["c0_error_deg"] <= 0.05
        assert len(data["probing_summary"]["recovered_commanded_c_deg"]) == 4
        assert data["probing_summary"]["safe_z_lift_verified"] is True
        assert data["dualwheel_summary"]["gash_removed_volume_mm3"] > 0.0
        assert data["dualwheel_summary"]["min_y_inner_edge_mm"] >= 0.0
        assert data["smc600_package"]["review_only"] == 1
        assert data["smc600_package"]["bench_sil_status"] == "SIL_SIMULATED_PASS"
        assert data["sil_report"]["sil_pass"] is True

        # 4. Cached downloadable artifacts
        for kind in ("nc", "smc606", "bas", "hmi_recipe", "bench_sil_json", "stl"):
            r_art = client.get(
                f"/api/machines/mr_ae20_dualwheel_grinder/cam/latest/{kind}"
            )
            assert r_art.status_code == 200, f"Artifact {kind} failed: {r_art.text}"
            assert len(r_art.content) > 40

        # 5. Metrology slice on mr_ae20_dualwheel_grinder (after synthesis & default cycle)
        r_slice = client.post(
            "/api/machines/mr_ae20_dualwheel_grinder/metrology/slice",
            json={"run_default_cycle": False},
        )
        assert r_slice.status_code == 200, r_slice.text
        rep = r_slice.json()["report"]
        assert rep["undercut_detected"] is False, rep["undercut_reasons"]
        assert rep["primary_clearance_deg"] is not None and rep["primary_clearance_deg"] > 4.0
        assert (
            rep["secondary_clearance_deg"] is not None
            and rep["secondary_clearance_deg"] > rep["primary_clearance_deg"]
        )


# ===========================================================================
# M16.4 — Adversarial Hardening Regression Tests
# ===========================================================================


@pytest.mark.parametrize("pad_angle_deg", [15.0, 22.0, 48.0, 57.0, 60.0])
def test_m16_4_adversarial_pad_elevation_boundary_range_15_to_60_deg(
    pad_angle_deg: float,
) -> None:
    """Station 2 adaptive Y-corridor must immerse and latch cleanly across full [15, 60] deg pad range."""
    from machine_sim.cam.mr_ae20_probing import (
        MrAe20MountingUncertainty,
        MrAe20ProbingConfig,
        run_mr_ae20_two_station_probing,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = GrinderToolRecipe(
        recipe_id=f"pad_bound_{int(pad_angle_deg)}",
        name=f"Pad Bound {pad_angle_deg}",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=22.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        stickout_mm=35.0,
        helix_angle_deg=35.0,
        flute_c_angles_deg=[0.0, 90.0, 180.0, 270.0],
    )
    res = run_mr_ae20_two_station_probing(
        manifest,
        recipe,
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.45, actual_c0_deg=33.2),
        config=MrAe20ProbingConfig(target_pad_angle_deg=pad_angle_deg),
        machine_dir=DUALWHEEL_DIR,
    )
    sym_p = res.symmetry_period_deg
    c0_err = abs((res.c0_datum_deg - 33.2 + 0.5 * sym_p) % sym_p - 0.5 * sym_p)
    assert c0_err <= 0.05, f"pad_angle={pad_angle_deg}: c0_err={c0_err:.5f} deg > 0.05 deg"
    assert res.max_overtravel_mm < 1.5
    assert res.max_peripheral_sweep_mm < 1.5
    assert res.critical_collision_count == 0


def test_m16_4_adversarial_chipped_or_mismatched_flute_pitch_rejected_safely() -> None:
    """Multi-flute probing must reject mismatched pitch / chipped flute instead of returning silent corrupted C0."""
    from machine_sim.cam.mr_ae20_probing import (
        MrAe20MountingUncertainty,
        MrAe20ProbingConfig,
        build_prefluted_endmill_solid,
        run_mr_ae20_two_station_probing,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    # Operator clamps an equal-pitch [0, 90, 180, 270] tool (or chipped flute at 91 deg)
    physical_tool = GrinderToolRecipe(
        recipe_id="phys_chipped",
        name="Physical Mismatched/Chipped Tool",
        diameter_mm=12.0,
        num_flutes=4,
        flute_length_mm=22.0,
        overall_length_mm=75.0,
        shank_diameter_mm=12.0,
        stickout_mm=35.0,
        helix_angle_deg=35.0,
        flute_c_angles_deg=[0.0, 91.0, 180.0, 265.0],
    )
    wp_damaged = build_prefluted_endmill_solid(
        physical_tool,
        actual_stickout_mm=35.4,
        actual_c0_deg=48.0,
    )
    nominal_recipe = physical_tool.model_copy(
        update={"flute_c_angles_deg": [0.0, 85.0, 180.0, 265.0]}
    )
    with pytest.raises(ValueError, match="FLUTE_PITCH_MISMATCH_OR_CHIPPED_EDGE"):
        run_mr_ae20_two_station_probing(
            manifest,
            nominal_recipe,
            mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.4, actual_c0_deg=48.0),
            config=MrAe20ProbingConfig(probe_all_flutes=True),
            machine_dir=DUALWHEEL_DIR,
            workpiece_solid=wp_damaged,
        )


def test_m16_4_adversarial_gash_c_floor_monotonic_after_dstp_and_rotary_overtravel_guard() -> None:
    """Verify Flute-1 gash rotary_index stays strictly monotonic +C after DSTP overtravel and StepKind=4 guards rotary overtravel."""
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty
    from machine_sim.cam.smc600_basic_post import compile_smc600_basic_package

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    # Helix angle ~28.5048..28.5178 previously placed (c_cmd_1 + 68) right on top of lat_c1!
    recipe = GrinderToolRecipe(
        recipe_id="m16_4_c_coincide",
        name="M16.4 C Coincide",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=22.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        stickout_mm=35.0,
        helix_angle_deg=28.5048,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.9,
        flute_c_angles_deg=[0.0, 90.0, 180.0, 270.0],
    )
    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=MrAe20DualWheelCamParams(
            safe_retract_mm=30.0,
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.0, actual_c0_deg=10.0),
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn.certification.verdict == "PASS"

    pkg = compile_smc600_basic_package(syn.motion_plan, syn.certification)
    assert pkg.static_audit.audit_pass is True
    # Station 2 (StepKind=4) must enforce peripheral-arc rotary overtravel <= 1.5 mm!
    assert "MaxRotOvertravelDeg=" in pkg.basic_source
    assert "Abs(StoppedPosC-LatchPosC)>MaxRotOvertravelDeg" in pkg.basic_source

    # First rotary_index after probe_search_ltc1 MUST occur BEFORE first gash_pass,
    # with forward clearance >= 5.0 deg (never ~0.018 deg or ~360 deg)!
    ltc1_step = next(s for s in pkg.hmi_recipe.steps if s.arm_probe_in21)
    first_gash_step = next(s for s in pkg.hmi_recipe.steps if s.phase == "gash_pass")
    between_rot_steps = [
        s
        for s in pkg.hmi_recipe.steps
        if ltc1_step.step_index < s.step_index < first_gash_step.step_index
        and s.motion_domain == "rotary_deg"
    ]
    assert len(between_rot_steps) == 1
    assert 5.0 <= between_rot_steps[0].ieee26_dc_deg <= 355.0


def test_m16_4_adversarial_sil_wrong_probe_station_and_ui_high_pass_bounds() -> None:
    """Verify SIL rejects wrong sensor input on Station 2 and FastAPI accepts UI upper bounds (rough<=25, finish<=15, retract<=80)."""
    from fastapi.testclient import TestClient

    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty
    from machine_sim.cam.smc606_sil_runner import run_smc606_closed_loop_sil
    from machine_sim.server.app import MrAe20DualWheelSynthesizeRequest, create_app

    # 1. Parameter schema parity with Studio UI upper bounds (rough_passes=20, finish_passes=12, safe_retract_mm=70)
    req_model = MrAe20DualWheelSynthesizeRequest(
        rough_passes=20,
        finish_passes=12,
        safe_retract_mm=70.0,
    )
    cam_model = MrAe20DualWheelCamParams(
        rough_passes=req_model.rough_passes,
        finish_passes=req_model.finish_passes,
        safe_retract_mm=req_model.safe_retract_mm,
    )
    assert cam_model.rough_passes == 20
    assert cam_model.finish_passes == 12
    assert cam_model.safe_retract_mm == 70.0

    # 2. SIL station identity check: feeding Station 1 (IN20) coordinates during probe_search_ltc1 MUST NOT satisfy IN21!
    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = GrinderToolRecipe(
        recipe_id="m16_4_sil_station_swap",
        name="M16.4 SIL Station Swap",
        diameter_mm=10.0,
        num_flutes=2,
        flute_length_mm=20.0,
        overall_length_mm=70.0,
        shank_diameter_mm=10.0,
        stickout_mm=35.0,
        helix_angle_deg=30.0,
        flute_c_angles_deg=[0.0, 180.0],
    )
    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=MrAe20DualWheelCamParams(rough_passes=0, finish_passes=1, spark_out_passes=0),
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.2, actual_c0_deg=20.0),
        machine_dir=DUALWHEEL_DIR,
    )
    spoof_plan = syn.motion_plan.model_copy(deep=True)
    ltc0_seg = next(s for s in spoof_plan.segments if s.phase == "probe_search_ltc0")
    for i_s, seg_s in enumerate(spoof_plan.segments):
        if seg_s.phase == "probe_search_ltc1":
            # Spoof probe_search_ltc1 to touch Station 1 (IN20) instead of Station 2 (IN21)!
            spoof_plan.segments[i_s - 1].target_axes = dict(ltc0_seg.start_axes)
            seg_s.start_axes = dict(ltc0_seg.start_axes)
            seg_s.target_axes = dict(ltc0_seg.target_axes)
            seg_s.delta_axes = dict(ltc0_seg.delta_axes)
            break

    sil_spoof = run_smc606_closed_loop_sil(
        spoof_plan,
        syn.effective_manifest,
        tool_recipe=syn.tool_recipe,
        targets=syn.resolved_targets,
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=DUALWHEEL_DIR,
        initial_workpiece_solid=syn.initial_workpiece_solid,
    )
    assert sil_spoof.probe_in21_latched is False
    assert sil_spoof.sil_pass is False

    # 3. Verify FastAPI rejects allow_live_hardware and accepts UI-bound request cleanly
    app = create_app()
    with TestClient(app) as client:
        r_ui = client.post(
            "/api/machines/mr_ae20_dualwheel_grinder/cam/synthesize-mr-ae20-dualwheel",
            json={
                "tool_recipe_id": "10mm_4flute_standard",
                "rough_passes": 16,
                "finish_passes": 11,
                "spark_out_passes": 0,
                "safe_retract_mm": 65.0,
                "include_smc600_package": False,
                "run_sil_verification": False,
                "sync_to_session": False,
                "allow_live_hardware": False,
            },
        )
        assert r_ui.status_code == 200, r_ui.text
        assert r_ui.json()["verdict"] == "PASS"


