"""TDD tests for machine_sim.core.kinematic_tree (v1.1 FK, dual_gantry, drivetrain, stretch)."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import pytest

from machine_sim.core.kinematic_tree import (
    JointLimitError,
    KinematicState,
    KinematicTreeSolver,
    invert_rigid_transform,
    matrix_to_column_major_list,
)
from machine_sim.core.manifest_schema import MachineManifest


def _mr_ae20_dual_branch_manifest() -> MachineManifest:
    """Dual-branch MR-AE20 4-axis grinder (+Z up) with mimic joint."""
    data: dict[str, Any] = {
        "schema_version": "1.0",
        "machine_id": "mr_ae20_test",
        "display_name": "MR-AE20 Dual Branch Test",
        "machine_category": "grinder",
        "units": {"length": "mm", "angle": "deg"},
        "links": [
            {"id": "base", "geometry": {"type": "box", "size": [400, 300, 50]}},
            {"id": "x_slide", "geometry": {"type": "box", "size": [120, 120, 30]}},
            {"id": "y_slide", "geometry": {"type": "box", "size": [100, 100, 30]}},
            {"id": "c_spindle", "geometry": {"type": "cylinder", "radius": 20, "length": 60}},
            {"id": "z_head", "geometry": {"type": "box", "size": [100, 100, 80]}},
            {"id": "wheel", "geometry": {"type": "cylinder", "radius": 62.5, "length": 10}},
            {"id": "tool_setter", "geometry": {"type": "box", "size": [20, 20, 20]}},
            {"id": "mimic_guard", "geometry": {"type": "box", "size": [30, 30, 30]}},
            {"id": "mimic_guard_2", "geometry": {"type": "box", "size": [20, 20, 20]}},
        ],
        "joints": [
            # Intentionally place chained mimic joints BEFORE their targets to test topological mimic ordering
            {
                "id": "j_mimic_2",
                "type": "prismatic",
                "parent": "mimic_guard",
                "child": "mimic_guard_2",
                "axis": [1.0, 0.0, 0.0],
                "mimic": {"joint": "j_mimic_1", "multiplier": 2.0, "offset": 5.0},
            },
            {
                "id": "j_mimic_1",
                "type": "prismatic",
                "parent": "base",
                "child": "mimic_guard",
                "axis": [1.0, 0.0, 0.0],
                "mimic": {"joint": "j_x", "multiplier": 0.5, "offset": 10.0},
            },
            {
                "id": "j_x",
                "type": "prismatic",
                "parent": "base",
                "child": "x_slide",
                "origin_xyz": [0.0, 0.0, 25.0],
                "axis": [1.0, 0.0, 0.0],
                "limits": [-100.0, 100.0],
            },
            {
                "id": "j_y",
                "type": "prismatic",
                "parent": "x_slide",
                "child": "y_slide",
                "origin_xyz": [0.0, 0.0, 15.0],
                "axis": [0.0, 1.0, 0.0],
                "limits": [-80.0, 80.0],
            },
            {
                "id": "j_c",
                "type": "revolute",
                "parent": "y_slide",
                "child": "c_spindle",
                "origin_xyz": [0.0, 0.0, 20.0],
                "axis": [0.0, 0.0, 1.0],
                "continuous": True,
            },
            {
                "id": "j_z",
                "type": "prismatic",
                "parent": "base",
                "child": "z_head",
                "origin_xyz": [0.0, 0.0, 100.0],
                "axis": [0.0, 0.0, 1.0],
                "limits": [0.0, 200.0],
            },
            {
                "id": "j_wheel",
                "type": "fixed",
                "parent": "z_head",
                "child": "wheel",
                "origin_xyz": [30.0, 0.0, -20.0],
                "origin_rpy": [90.0, 0.0, 0.0],
            },
            {
                "id": "j_setter",
                "type": "fixed",
                "parent": "z_head",
                "child": "tool_setter",
                "origin_xyz": [-40.0, 0.0, -10.0],
            },
        ],
        "axis_mapping": {"X": "j_x", "Y": "j_y", "Z": "j_z", "C": "j_c"},
        "mounts": {
            "workpiece": {"parent_link": "c_spindle", "origin_xyz": [0.0, 0.0, 30.0]},
            "active_tool": {"parent_link": "wheel", "origin_xyz": [0.0, 0.0, 0.0]},
        },
        "collision_rules": {"default": "FATAL_CRASH"},
    }
    return MachineManifest.model_validate(data)


def _pressbrake_manifest() -> MachineManifest:
    """Pressbrake (+Y up) with dual_gantry_coupled, drivetrain_ratio, and linear_stretch."""
    data: dict[str, Any] = {
        "schema_version": "1.1",
        "machine_id": "pb_test",
        "display_name": "Pressbrake Kinematics Test",
        "machine_category": "pressbrake",
        "world_up": "+Y",
        "units": {"length": "mm", "angle": "deg"},
        "links": [
            {"id": "E03_bridge", "geometry": {"type": "box", "size": [200, 100, 2500]}},
            {"id": "E09_ram", "geometry": {"type": "box", "size": [120, 400, 2500]}},
            {"id": "E07_L_screw", "geometry": {"type": "cylinder", "radius": 25, "length": 400}},
            {"id": "E07_L_driver", "geometry": {"type": "cylinder", "radius": 30, "length": 40}},
            {"id": "E08_L_motor", "geometry": {"type": "cylinder", "radius": 40, "length": 80}},
            {"id": "E08_L_motor_inv", "geometry": {"type": "cylinder", "radius": 40, "length": 80}},
            {"id": "E08_L_belt", "geometry": {"type": "box", "size": [20, 200, 15]}},
            {"id": "E10_L_bellows", "geometry": {"type": "box", "size": [80, 350, 80]}},
            {"id": "E10_R_bellows", "geometry": {"type": "box", "size": [80, 350, 80]}},
        ],
        "joints": [
            {
                "id": "j_ram_dual",
                "type": "dual_gantry_coupled",
                "parent": "E03_bridge",
                "child": "E09_ram",
                "dual_gantry": {
                    "primary_axis": "Y1",
                    "secondary_axis": "Y2",
                    "span_mm": 2150.0,
                    "pivot_offset_xyz": [0.0, 0.0, 1250.0],
                    "translate_axis": [0.0, 1.0, 0.0],
                    "tilt_axis": [1.0, 0.0, 0.0],
                    "tilt_sign": -1,
                    "skew_warning_mm": 0.30,
                    "skew_trip_mm": 1.00,
                    "max_tilt_mm": 1.50,
                    "reference_mm": 350.0,
                },
            },
            {
                "id": "j_screw_l",
                "type": "revolute",
                "parent": "E03_bridge",
                "child": "E07_L_screw",
                "axis": [0.0, 1.0, 0.0],
                "continuous": True,
                "drivetrain_ratio": {
                    "master_axis": "Y1",
                    "gearbox_num": 5.0,
                    "gearbox_denom": 1.0,
                    "pulley_teeth_motor": 24.0,
                    "pulley_teeth_screw": 48.0,
                    "screw_lead_mm": 16.0,
                    "stage": "screw",
                    "invert_dir": False,
                },
            },
            {
                "id": "j_driver_l",
                "type": "revolute",
                "parent": "E03_bridge",
                "child": "E07_L_driver",
                "axis": [0.0, 1.0, 0.0],
                "continuous": True,
                "drivetrain_ratio": {
                    "master_axis": "Y1",
                    "gearbox_num": 5.0,
                    "gearbox_denom": 1.0,
                    "pulley_teeth_motor": 24.0,
                    "pulley_teeth_screw": 48.0,
                    "screw_lead_mm": 16.0,
                    "stage": "driver_pulley",
                    "invert_dir": False,
                },
            },
            {
                "id": "j_motor_l",
                "type": "revolute",
                "parent": "E03_bridge",
                "child": "E08_L_motor",
                "axis": [0.0, 1.0, 0.0],
                "continuous": True,
                "drivetrain_ratio": {
                    "master_axis": "Y1",
                    "gearbox_num": 5.0,
                    "gearbox_denom": 1.0,
                    "pulley_teeth_motor": 24.0,
                    "pulley_teeth_screw": 48.0,
                    "screw_lead_mm": 16.0,
                    "stage": "motor_rotor",
                    "invert_dir": False,
                },
            },
            {
                "id": "j_motor_l_inv",
                "type": "revolute",
                "parent": "E03_bridge",
                "child": "E08_L_motor_inv",
                "axis": [0.0, 1.0, 0.0],
                "continuous": True,
                "drivetrain_ratio": {
                    "master_axis": "Y1",
                    "gearbox_num": 5.0,
                    "gearbox_denom": 1.0,
                    "pulley_teeth_motor": 24.0,
                    "pulley_teeth_screw": 48.0,
                    "screw_lead_mm": 16.0,
                    "stage": "motor_rotor",
                    "invert_dir": True,
                },
            },
            {
                "id": "j_belt_l",
                "type": "fixed",
                "parent": "E03_bridge",
                "child": "E08_L_belt",
                "drivetrain_ratio": {
                    "master_axis": "Y1",
                    "gearbox_num": 5.0,
                    "gearbox_denom": 1.0,
                    "pulley_teeth_motor": 24.0,
                    "pulley_teeth_screw": 48.0,
                    "screw_lead_mm": 16.0,
                    "pulley_pitch_radius_mm": 38.2,
                    "stage": "belt_uv",
                    "invert_dir": False,
                },
            },
            {
                "id": "j_bellows_l",
                "type": "linear_stretch",
                "parent": "E03_bridge",
                "child": "E10_L_bellows",
                "origin_xyz": [0.0, 425.0, 175.0],
                "linear_stretch": {
                    "anchor_parent_link": "E03_bridge",
                    "anchor_parent_xyz": [0.0, 600.0, 175.0],
                    "anchor_target_link": "E09_ram",
                    "anchor_target_xyz": [0.0, 250.0, 175.0],
                    "stretch_axis": [0.0, 1.0, 0.0],
                    "rest_length_mm": 350.0,
                    "min_length_mm": 80.0,
                    "max_length_mm": 450.0,
                },
            },
            {
                "id": "j_bellows_r",
                "type": "linear_stretch",
                "parent": "E03_bridge",
                "child": "E10_R_bellows",
                "origin_xyz": [0.0, 425.0, 2325.0],
                "linear_stretch": {
                    "anchor_parent_link": "E03_bridge",
                    "anchor_parent_xyz": [0.0, 600.0, 2325.0],
                    "anchor_target_link": "E09_ram",
                    "anchor_target_xyz": [0.0, 250.0, 2325.0],
                    "stretch_axis": [0.0, 1.0, 0.0],
                    "rest_length_mm": 350.0,
                    "min_length_mm": 80.0,
                    "max_length_mm": 450.0,
                },
            },
        ],
        "axis_mapping": {"Y1": "j_ram_dual", "Y2": "j_ram_dual"},
        "mounts": {
            "workpiece": {"parent_link": "E03_bridge"},
            "active_tool": {"parent_link": "E09_ram"},
        },
        "collision_rules": {"default": "CRITICAL"},
    }
    return MachineManifest.model_validate(data)


def test_mr_ae20_dual_branch_fk_work_to_tool_and_mimic() -> None:
    manifest = _mr_ae20_dual_branch_manifest()
    solver = KinematicTreeSolver(manifest)

    state = solver.solve({"X": 20.0, "Y": -15.0, "Z": 40.0, "C": 90.0})
    assert isinstance(state, KinematicState)

    # Workpiece mount world pos: (20, -15, 25+15+20+30=90), rotated +90 deg about Z
    t_work = state.mount_poses["workpiece"]
    np.testing.assert_allclose(t_work[:3, 3], [20.0, -15.0, 90.0], atol=1e-9)

    # Active tool (wheel) world pos: (30, 0, 100+40-20=120), rotated +90 deg about X
    t_tool = state.mount_poses["active_tool"]
    np.testing.assert_allclose(t_tool[:3, 3], [30.0, 0.0, 120.0], atol=1e-9)

    # Tool setter rides on Z head: (-40, 0, 100+40-10=130)
    t_setter = state.link_poses["tool_setter"]
    np.testing.assert_allclose(t_setter[:3, 3], [-40.0, 0.0, 130.0], atol=1e-9)

    # Analytical ^Work T_Tool = (^World T_Work)^-1 @ ^World T_Tool
    # Delta in world = (30-20, 0-(-15), 120-90) = (10, 15, 30)
    # R_work = Rz(90 deg) -> R_work^T = Rz(-90 deg): (dx, dy, dz) -> (dy, -dx, dz) = (15, -10, 30)
    expected_work_to_tool = invert_rigid_transform(t_work) @ t_tool
    np.testing.assert_allclose(state.work_to_tool, expected_work_to_tool, atol=1e-12)
    np.testing.assert_allclose(state.work_to_tool[:3, 3], [15.0, -10.0, 30.0], atol=1e-9)

    # Multi-hop mimic chain:
    # j_mimic_1 = 0.5 * X + 10 = 0.5*20 + 10 = 20
    # j_mimic_2 = 2.0 * j_mimic_1 + 5 = 45
    assert state.joint_values["j_mimic_1"] == pytest.approx(20.0)
    assert state.joint_values["j_mimic_2"] == pytest.approx(45.0)
    np.testing.assert_allclose(state.link_poses["mimic_guard"][:3, 3], [20.0, 0.0, 0.0], atol=1e-9)
    np.testing.assert_allclose(state.link_poses["mimic_guard_2"][:3, 3], [65.0, 0.0, 0.0], atol=1e-9)

    # Column-major serialization check
    col_major = matrix_to_column_major_list(t_tool)
    assert len(col_major) == 16
    assert col_major[12:15] == pytest.approx([30.0, 0.0, 120.0])


def test_joint_limit_error_and_non_enforced_mode() -> None:
    solver = KinematicTreeSolver(_mr_ae20_dual_branch_manifest())

    with pytest.raises(JointLimitError):
        solver.solve({"X": 150.0, "Y": 0.0, "Z": 10.0, "C": 0.0}, enforce_limits=True)

    state = solver.solve({"X": 150.0, "Y": 0.0, "Z": 10.0, "C": 0.0}, enforce_limits=False)
    assert len(state.limit_violations) == 1
    assert "j_x" in state.limit_violations[0]


def test_pressbrake_dual_gantry_tilt_sign_and_skew_thresholds() -> None:
    solver = KinematicTreeSolver(_pressbrake_manifest())

    # 1. Level ram (Y1 == Y2 == 100)
    s_level = solver.solve({"Y1": 100.0, "Y2": 100.0})
    assert s_level.y1_y2_skew_mm == pytest.approx(0.0)
    assert not s_level.skew_warnings
    assert not s_level.skew_faults
    t_ram_level = s_level.link_poses["E09_ram"]
    p_left = (t_ram_level @ np.array([0.0, 0.0, 175.0, 1.0]))[:3]
    p_right = (t_ram_level @ np.array([0.0, 0.0, 2325.0, 1.0]))[:3]
    assert p_left[1] == pytest.approx(100.0, abs=1e-9)
    assert p_right[1] == pytest.approx(100.0, abs=1e-9)

    # 2. Y2 > Y1 (100.0 vs 100.8 -> skew = 0.8 mm > 0.30 warning, <= 1.00 trip)
    # ADR-004: tilt_sign = -1 MUST raise the +Z right end higher in +Y than left end!
    s_warn = solver.solve({"Y1": 100.0, "Y2": 100.8})
    assert s_warn.y1_y2_skew_mm == pytest.approx(0.8)
    assert len(s_warn.skew_warnings) == 1
    assert not s_warn.skew_faults

    t_ram = s_warn.link_poses["E09_ram"]
    p_pivot = (t_ram @ np.array([0.0, 0.0, 1250.0, 1.0]))[:3]
    p_l = (t_ram @ np.array([0.0, 0.0, 175.0, 1.0]))[:3]
    p_r = (t_ram @ np.array([0.0, 0.0, 2325.0, 1.0]))[:3]
    assert p_pivot[1] == pytest.approx(100.4, abs=1e-9)
    assert p_r[1] > p_l[1]
    theta = math.atan2(0.8, 2150.0)
    assert p_r[1] - p_l[1] == pytest.approx(2150.0 * math.sin(theta), abs=1e-9)

    # 3. Skew > 1.00 mm (but <= max_tilt_mm 1.50 mm) -> SMC606_Y1_Y2_SKEW_FAULT
    s_trip = solver.solve({"Y1": 100.0, "Y2": 101.2})
    assert len(s_trip.skew_warnings) == 1
    assert "SMC606_Y1_Y2_SKEW_FAULT" in s_trip.skew_faults

    # 4. Skew > max_tilt_mm (1.50 mm) -> JointLimitError when enforced
    with pytest.raises(JointLimitError):
        solver.solve({"Y1": 100.0, "Y2": 102.0}, enforce_limits=True)


def test_drivetrain_ratio_all_stages_and_invert_dir() -> None:
    solver = KinematicTreeSolver(_pressbrake_manifest())

    # Move Y1 by exactly one ballscrew lead = 16.0 mm
    state = solver.solve({"Y1": 16.0, "Y2": 16.0})

    # screw: 360 deg per 16 mm
    assert state.joint_values["j_screw_l"] == pytest.approx(360.0, abs=1e-9)
    # driver_pulley: 48T/24T = 2x -> 720 deg
    assert state.joint_values["j_driver_l"] == pytest.approx(720.0, abs=1e-9)
    # motor_rotor: 2x * (5/1) = 10x -> 3600 deg
    assert state.joint_values["j_motor_l"] == pytest.approx(3600.0, abs=1e-9)
    # invert_dir = True -> -3600 deg
    assert state.joint_values["j_motor_l_inv"] == pytest.approx(-3600.0, abs=1e-9)
    # belt_uv: theta_screw (2*pi rad) * pitch_radius (38.2 mm)
    expected_belt_mm = 2.0 * math.pi * 38.2
    assert state.belt_uv_travel_mm["j_belt_l"] == pytest.approx(expected_belt_mm, abs=1e-9)

    # Verify rotary link_pose at half-lead (8 mm -> screw rotates 180 deg about +Y)
    state_half = solver.solve({"Y1": 8.0, "Y2": 8.0})
    r_screw = state_half.link_poses["E07_L_screw"][:3, :3]
    expected_r = np.array([[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]])
    np.testing.assert_allclose(r_screw, expected_r, atol=1e-9)


def test_linear_stretch_post_fk_scaling_and_rigid_orthonormality() -> None:
    solver = KinematicTreeSolver(_pressbrake_manifest())

    # At Y1 = Y2 = 0: anchor_parent Y=600, anchor_target Y=250 -> L = 350 = rest_length -> scale = 1.0
    s0 = solver.solve({"Y1": 0.0, "Y2": 0.0})
    assert s0.link_scales["E10_L_bellows"] == pytest.approx((1.0, 1.0, 1.0), abs=1e-9)
    assert s0.link_scales["E10_R_bellows"] == pytest.approx((1.0, 1.0, 1.0), abs=1e-9)

    # Move ram UP by Y1=100.0, Y2=100.8 (tilted: right side rises slightly more, compressing right bellows more)
    s1 = solver.solve({"Y1": 100.0, "Y2": 100.8})
    scale_l = s1.link_scales["E10_L_bellows"]
    scale_r = s1.link_scales["E10_R_bellows"]
    assert scale_l[0] == pytest.approx(1.0)
    assert scale_l[2] == pytest.approx(1.0)
    # Left anchor moves up ~100 mm -> L_curr ~ 250 mm -> sy ~ 250/350
    assert scale_l[1] == pytest.approx(250.0 / 350.0, abs=1e-4)
    # Right anchor moves up ~100.8 mm -> L_curr ~ 249.2 mm -> sy < scale_l[1]
    assert scale_r[1] < scale_l[1]
    assert scale_r[1] == pytest.approx(249.2 / 350.0, abs=1e-4)

    # Test clamping to min_length_mm = 80.0 and max_length_mm = 450.0
    s_compressed = solver.solve({"Y1": 320.0, "Y2": 320.0})  # raw L = 30 -> clamped to 80
    assert s_compressed.link_scales["E10_L_bellows"][1] == pytest.approx(80.0 / 350.0, abs=1e-9)

    s_extended = solver.solve({"Y1": -200.0, "Y2": -200.0})  # raw L = 550 -> clamped to 450
    assert s_extended.link_scales["E10_L_bellows"][1] == pytest.approx(450.0 / 350.0, abs=1e-9)

    # STRICT INVARIANT: EVERY link_pose in link_poses MUST remain strictly orthonormal rigid (det == +1)
    for link_id, mat in s1.link_poses.items():
        rot = mat[:3, :3]
        np.testing.assert_allclose(rot.T @ rot, np.eye(3), atol=1e-12, err_msg=f"Non-orthonormal {link_id}")
        assert np.linalg.det(rot) == pytest.approx(1.0, abs=1e-12), f"det != +1 for {link_id}"


def test_invert_rigid_transform_rejects_scaled_matrix_and_joint_sign_inverts_motion() -> None:
    scaled = np.diag([1.0, 2.0, 1.0, 1.0])
    with pytest.raises(ValueError, match="rigid"):
        invert_rigid_transform(scaled)

    data = _mr_ae20_dual_branch_manifest().model_dump()
    for j in data["joints"]:
        if j["id"] == "j_x":
            j["sign"] = -1
    solver = KinematicTreeSolver(MachineManifest.model_validate(data))
    state = solver.solve({"X": 25.0, "Y": 0.0, "Z": 0.0, "C": 0.0})
    assert state.link_poses["x_slide"][0, 3] == pytest.approx(-25.0, abs=1e-9)
