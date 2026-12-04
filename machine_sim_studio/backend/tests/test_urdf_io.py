"""Strict TDD tests for machine_sim.core.urdf_io (Milestone M4.1).

Verifies:
- Bidirectional `manifest_to_urdf` <-> `urdf_to_manifest` unit conversions (`mm <-> m`, `deg <-> rad`).
- Lossless round-trip of v1.1 manifests:
  1. `mr_ae20_4axis_grinder/machine.json`
  2. `custom_5axis_xyzbc_grinder/machine.json`
  3. v1.1 Pressbrake manifest (`+Y`, `dual_gantry_coupled`, `drivetrain_ratio`, `linear_stretch`,
     `extruded_profile`, `mimic`, `virtual_sensors`, `collision_rules`, `runtime_options`, `sign`, `home`)
- Identical FK transforms (`link_poses`, `mount_poses`, `work_to_tool`, `link_scales`,
  `belt_uv_travel_mm`, `y1_y2_skew_mm`) before & after URDF round-trip (< 1e-6 mm).
- Clean import of a plain third-party standard ROS URDF (meters & radians, zero `<machine_sim>` block)
  producing a valid `MachineManifest` that solves cleanly in `KinematicTreeSolver`.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import (
    BoxGeometrySpec,
    CylinderGeometrySpec,
    MachineManifest,
    MeshGeometrySpec,
)
from machine_sim.core.urdf_io import manifest_to_urdf, urdf_to_manifest

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MACHINES_ROOT = STUDIO_ROOT / "machines"


def _build_v11_pressbrake_manifest() -> MachineManifest:
    """Rich v1.1 Pressbrake manifest exercising every v1.1 schema extension."""
    data: dict[str, Any] = {
        "schema_version": "1.1",
        "machine_id": "pb_urdf_roundtrip_test",
        "display_name": "7-Axis Electric Servo Pressbrake URDF Test",
        "machine_category": "pressbrake",
        "world_up": "+Y",
        "units": {"length": "mm", "angle": "deg"},
        "links": [
            {
                "id": "E01_c_frame",
                "geometry": {
                    "type": "extruded_profile",
                    "profile_xy": [
                        [-300.0, -940.0],
                        [650.0, -940.0],
                        [650.0, 1200.0],
                        [-100.0, 1200.0],
                        [-100.0, 450.0],
                        [250.0, 450.0],
                        [250.0, 0.0],
                        [-300.0, 0.0],
                    ],
                    "extrude_depth": 2500.0,
                    "color_hex": "#334155",
                },
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "XRAY_GHOST",
                "xray_alpha": 0.18,
                "feature_flag": "ALWAYS",
            },
            {
                "id": "E03_bridge",
                "geometry": {"type": "box", "size": [200.0, 100.0, 2500.0], "color_hex": "#475569"},
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            },
            {
                "id": "E09_ram",
                "geometry": {"type": "box", "size": [120.0, 400.0, 2500.0], "color_hex": "#1d4ed8"},
                "visibility_group": "ACTUATOR",
                "default_visibility": "SOLID",
            },
            {
                "id": "E07_L_screw",
                "geometry": {
                    "type": "cylinder",
                    "radius": 25.0,
                    "length": 400.0,
                    "sections": 48,
                    "color_hex": "#cbd5e1",
                },
                "visibility_group": "ACTUATOR",
                "default_visibility": "SOLID",
            },
            {
                "id": "E08_L_belt",
                "geometry": {"type": "box", "size": [20.0, 200.0, 15.0], "color_hex": "#111827"},
                "visibility_group": "ACTUATOR",
                "default_visibility": "SOLID",
            },
            {
                "id": "E10_L_bellows",
                "geometry": {"type": "box", "size": [80.0, 350.0, 80.0], "color_hex": "#1e293b"},
                "visibility_group": "SAFETY_GUARD",
                "default_visibility": "SOLID",
            },
            {
                "id": "E14_backgauge_x",
                "geometry": {"type": "box", "size": [120.0, 80.0, 1800.0], "color_hex": "#64748b"},
                "visibility_group": "ACTUATOR",
                "default_visibility": "SOLID",
            },
            {
                "id": "E14_backgauge_x_mirror",
                "geometry": {"type": "box", "size": [40.0, 40.0, 80.0], "color_hex": "#94a3b8"},
                "visibility_group": "ACTUATOR",
                "default_visibility": "SOLID",
            },
            {
                "id": "E18_aopd_curtain",
                "geometry": {"type": "box", "size": [12.0, 60.0, 2500.0], "color_hex": "#ef4444"},
                "visibility_group": "SENSOR",
                "default_visibility": "XRAY_GHOST",
                "xray_alpha": 0.25,
                "feature_flag": "AOPD_ENABLED",
            },
        ],
        "joints": [
            {
                "id": "J_Bridge_Mount",
                "type": "fixed",
                "parent": "E01_c_frame",
                "child": "E03_bridge",
                "origin_xyz": [0.0, 700.0, 1250.0],
                "origin_rpy": [0.0, 0.0, 0.0],
            },
            {
                "id": "J_Ram_Dual",
                "type": "dual_gantry_coupled",
                "parent": "E03_bridge",
                "child": "E09_ram",
                "origin_xyz": [0.0, -250.0, -1250.0],
                "origin_rpy": [0.0, 0.0, 0.0],
                "limits": [-20.0, 350.0],
                "home": 180.0,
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
                    "pinch_y_mm": 12.0,
                },
            },
            {
                "id": "J_Screw_L",
                "type": "revolute",
                "parent": "E03_bridge",
                "child": "E07_L_screw",
                "origin_xyz": [0.0, 150.0, -1075.0],
                "origin_rpy": [90.0, 0.0, 0.0],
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
                "id": "J_Belt_L",
                "type": "fixed",
                "parent": "E03_bridge",
                "child": "E08_L_belt",
                "origin_xyz": [50.0, 210.0, -1075.0],
                "drivetrain_ratio": {
                    "master_axis": "Y1",
                    "gearbox_num": 5.0,
                    "gearbox_denom": 1.0,
                    "pulley_teeth_motor": 24.0,
                    "pulley_teeth_screw": 48.0,
                    "screw_lead_mm": 16.0,
                    "pulley_pitch_radius_mm": 38.2,
                    "stage": "belt_uv",
                    "invert_dir": True,
                },
            },
            {
                "id": "J_Bellows_L",
                "type": "linear_stretch",
                "parent": "E03_bridge",
                "child": "E10_L_bellows",
                "origin_xyz": [0.0, -175.0, -1075.0],
                "linear_stretch": {
                    "anchor_parent_link": "E03_bridge",
                    "anchor_parent_xyz": [0.0, 0.0, -1075.0],
                    "anchor_target_link": "E09_ram",
                    "anchor_target_xyz": [0.0, 200.0, 175.0],
                    "stretch_axis": [0.0, 1.0, 0.0],
                    "rest_length_mm": 350.0,
                    "min_length_mm": 80.0,
                    "max_length_mm": 480.0,
                },
            },
            {
                "id": "J_Backgauge_X",
                "type": "prismatic",
                "parent": "E01_c_frame",
                "child": "E14_backgauge_x",
                "origin_xyz": [200.0, 60.0, 1250.0],
                "origin_rpy": [0.0, 0.0, 0.0],
                "axis": [1.0, 0.0, 0.0],
                "sign": -1,
                "limits": [0.0, 600.0],
                "home": 120.0,
            },
            {
                "id": "J_Backgauge_X_Mimic",
                "type": "prismatic",
                "parent": "E01_c_frame",
                "child": "E14_backgauge_x_mirror",
                "origin_xyz": [200.0, 120.0, 1250.0],
                "axis": [1.0, 0.0, 0.0],
                "limits": [-100.0, 700.0],
                "mimic": {
                    "joint": "J_Backgauge_X",
                    "multiplier": 0.5,
                    "offset": 25.0,
                },
            },
            {
                "id": "J_AOPD_Mount",
                "type": "fixed",
                "parent": "E09_ram",
                "child": "E18_aopd_curtain",
                "origin_xyz": [-90.0, -210.0, 1250.0],
                "origin_rpy": [0.0, 0.0, 0.0],
            },
        ],
        "axis_mapping": {
            "Y1": "J_Ram_Dual",
            "Y2": "J_Ram_Dual",
            "X": "J_Backgauge_X",
        },
        "mounts": {
            "workpiece": {
                "parent_link": "E01_c_frame",
                "origin_xyz": [0.0, 0.0, 1250.0],
                "origin_rpy": [0.0, 0.0, 0.0],
            },
            "active_tool": {
                "parent_link": "E09_ram",
                "origin_xyz": [0.0, -200.0, 1250.0],
                "origin_rpy": [0.0, 0.0, 0.0],
            },
        },
        "virtual_sensors": [
            {
                "id": "AOPD_LASER",
                "type": "aopd_laser_curtain",
                "sensor_link": "E18_aopd_curtain",
                "target_group": "WORKPIECE",
                "plc_input": "IN21",
                "overtravel_limit_mm": 0.5,
            }
        ],
        "collision_rules": {
            "default": "CRITICAL",
            "ignore_adjacent": True,
            "advisory_threshold_mm": 8.0,
            "watchlist": [["E09_ram", "E14_backgauge_x"]],
            "pairs": [
                {"a": "E18_aopd_curtain", "b": "WORKPIECE_STOCK", "policy": "GUARD_TRIP_WHEN_AOPD_ACTIVE"},
                {"a": "E09_ram", "b": "WORKPIECE_STOCK", "policy": "PROCESS_WHEN_BENDING"},
            ],
        },
        "runtime_options": {
            "y_feedback_mode": "WithLinearScale",
            "aopd_laser_guard_installed": True,
            "default_camera_preset": "SIDE_THROAT_CUTAWAY",
        },
    }
    return MachineManifest.model_validate(data)


def _assert_manifests_and_fk_equivalent(
    original: MachineManifest,
    restored: MachineManifest,
    test_poses: list[dict[str, float]],
) -> float:
    """Assert full schema & FK parity; return max absolute transform translation error (mm)."""
    assert restored.schema_version == original.schema_version
    assert restored.machine_id == original.machine_id
    assert restored.display_name == original.display_name
    assert restored.machine_category == original.machine_category
    assert restored.world_up == original.world_up
    assert restored.axis_mapping == original.axis_mapping
    assert len(restored.links) == len(original.links)
    assert len(restored.joints) == len(original.joints)
    assert set(restored.mounts.keys()) == set(original.mounts.keys())
    assert len(restored.virtual_sensors) == len(original.virtual_sensors)
    assert restored.collision_rules == original.collision_rules
    assert restored.runtime_options == original.runtime_options

    for orig_link in original.links:
        rest_link = restored.get_link(orig_link.id)
        assert rest_link.visibility_group == orig_link.visibility_group
        assert rest_link.default_visibility == orig_link.default_visibility
        assert rest_link.xray_alpha == pytest.approx(orig_link.xray_alpha, abs=1e-9)
        assert rest_link.feature_flag == orig_link.feature_flag
        assert rest_link.geometry.type == orig_link.geometry.type
        if isinstance(orig_link.geometry, BoxGeometrySpec):
            assert isinstance(rest_link.geometry, BoxGeometrySpec)
            assert rest_link.geometry.size == pytest.approx(orig_link.geometry.size, abs=1e-6)
        elif isinstance(orig_link.geometry, CylinderGeometrySpec):
            assert isinstance(rest_link.geometry, CylinderGeometrySpec)
            assert rest_link.geometry.radius == pytest.approx(orig_link.geometry.radius, abs=1e-6)
            assert rest_link.geometry.length == pytest.approx(orig_link.geometry.length, abs=1e-6)
            assert rest_link.geometry.sections == orig_link.geometry.sections
        else:
            assert rest_link.geometry.model_dump() == orig_link.geometry.model_dump()

    for orig_j in original.joints:
        rest_j = restored.get_joint(orig_j.id)
        assert rest_j.type == orig_j.type
        assert rest_j.parent == orig_j.parent
        assert rest_j.child == orig_j.child
        assert rest_j.origin_xyz == pytest.approx(orig_j.origin_xyz, abs=1e-6)
        assert rest_j.origin_rpy == pytest.approx(orig_j.origin_rpy, abs=1e-6)
        assert rest_j.sign == orig_j.sign
        assert rest_j.continuous == orig_j.continuous
        assert rest_j.home == pytest.approx(orig_j.home, abs=1e-6)
        if orig_j.axis is not None:
            assert rest_j.axis is not None
            assert rest_j.axis == pytest.approx(orig_j.axis, abs=1e-9)
        if orig_j.limits is not None:
            assert rest_j.limits is not None
            assert rest_j.limits == pytest.approx(orig_j.limits, abs=1e-6)
        else:
            assert rest_j.limits is None
        if orig_j.mimic is not None:
            assert rest_j.mimic is not None
            assert rest_j.mimic.joint == orig_j.mimic.joint
            assert rest_j.mimic.multiplier == pytest.approx(orig_j.mimic.multiplier, abs=1e-9)
            assert rest_j.mimic.offset == pytest.approx(orig_j.mimic.offset, abs=1e-6)
        assert rest_j.dual_gantry == orig_j.dual_gantry
        assert rest_j.drivetrain_ratio == orig_j.drivetrain_ratio
        assert rest_j.linear_stretch == orig_j.linear_stretch

    for m_name, orig_m in original.mounts.items():
        rest_m = restored.mounts[m_name]
        assert rest_m.parent_link == orig_m.parent_link
        assert rest_m.origin_xyz == pytest.approx(orig_m.origin_xyz, abs=1e-6)
        assert rest_m.origin_rpy == pytest.approx(orig_m.origin_rpy, abs=1e-6)

    for s_orig, s_rest in zip(original.virtual_sensors, restored.virtual_sensors):
        assert s_rest == s_orig

    # FK equivalence across non-trivial axis poses
    solver_orig = KinematicTreeSolver(original)
    solver_rest = KinematicTreeSolver(restored)
    max_err_mm = 0.0
    for pose in test_poses:
        st_a = solver_orig.solve(pose, enforce_limits=False)
        st_b = solver_rest.solve(pose, enforce_limits=False)
        assert set(st_a.link_poses.keys()) == set(st_b.link_poses.keys())
        for lid in st_a.link_poses:
            diff = np.abs(st_a.link_poses[lid] - st_b.link_poses[lid])
            max_err_mm = max(max_err_mm, float(np.max(diff[:3, 3])))
            np.testing.assert_allclose(st_a.link_poses[lid], st_b.link_poses[lid], atol=1e-6)
        for m_name in st_a.mount_poses:
            np.testing.assert_allclose(st_a.mount_poses[m_name], st_b.mount_poses[m_name], atol=1e-6)
        np.testing.assert_allclose(st_a.work_to_tool, st_b.work_to_tool, atol=1e-6)
        assert set(st_a.link_scales.keys()) == set(st_b.link_scales.keys())
        for lid in st_a.link_scales:
            assert st_b.link_scales[lid] == pytest.approx(st_a.link_scales[lid], abs=1e-6)
        for jid in st_a.belt_uv_travel_mm:
            assert st_b.belt_uv_travel_mm[jid] == pytest.approx(
                st_a.belt_uv_travel_mm[jid], abs=1e-6
            )
        if st_a.y1_y2_skew_mm is not None:
            assert st_b.y1_y2_skew_mm == pytest.approx(st_a.y1_y2_skew_mm, abs=1e-6)

    assert max_err_mm < 1e-6
    return max_err_mm


def test_urdf_roundtrip_mr_ae20_and_unit_conversions_mm_to_m_deg_to_rad() -> None:
    original = MachineManifest.load_file(MACHINES_ROOT / "mr_ae20_4axis_grinder" / "machine.json")
    urdf_xml = manifest_to_urdf(original)

    # Verify exported URDF XML conforms to standard meters/radians units
    root = ET.fromstring(urdf_xml)
    assert root.tag == "robot"
    assert root.attrib["name"] == "mr_ae20_4axis_grinder"

    # Base box [520, 440, 50] mm -> [0.52, 0.44, 0.05] m
    base_link = next(el for el in root.findall("link") if el.attrib["name"] == "base")
    box_el = base_link.find("./visual/geometry/box")
    assert box_el is not None
    box_size_m = [float(v) for v in box_el.attrib["size"].split()]
    assert box_size_m == pytest.approx([0.52, 0.44, 0.05], abs=1e-9)

    # Tool setter cylinder r=5mm, l=24mm -> r=0.005m, l=0.024m
    setter_link = next(el for el in root.findall("link") if el.attrib["name"] == "tool_setter")
    cyl_el = setter_link.find("./visual/geometry/cylinder")
    assert cyl_el is not None
    assert float(cyl_el.attrib["radius"]) == pytest.approx(0.005, abs=1e-9)
    assert float(cyl_el.attrib["length"]) == pytest.approx(0.024, abs=1e-9)

    # Joint J_Workhead_Mount: origin_xyz=[0, 0, 82] mm -> [0, 0, 0.082] m; rpy=[0, 90, 0] deg -> [0, pi/2, 0] rad
    j_wh = next(el for el in root.findall("joint") if el.attrib["name"] == "J_Workhead_Mount")
    orig_el = j_wh.find("origin")
    assert orig_el is not None
    assert [float(v) for v in orig_el.attrib["xyz"].split()] == pytest.approx([0.0, 0.0, 0.082], abs=1e-9)
    assert [float(v) for v in orig_el.attrib["rpy"].split()] == pytest.approx([0.0, math.pi / 2.0, 0.0], abs=1e-9)

    # Joint J_X limits [-140, 140] mm -> [-0.14, 0.14] m
    j_x = next(el for el in root.findall("joint") if el.attrib["name"] == "J_X")
    lim_x = j_x.find("limit")
    assert lim_x is not None
    assert float(lim_x.attrib["lower"]) == pytest.approx(-0.14, abs=1e-9)
    assert float(lim_x.attrib["upper"]) == pytest.approx(0.14, abs=1e-9)

    # Joint J_C continuous=True -> URDF type="continuous"
    j_c = next(el for el in root.findall("joint") if el.attrib["name"] == "J_C")
    assert j_c.attrib["type"] == "continuous"

    # Full lossless round-trip + FK equivalence
    restored = urdf_to_manifest(urdf_xml)
    _assert_manifests_and_fk_equivalent(
        original,
        restored,
        [
            {"X": -120.0, "Y": 0.0, "Z": 60.0, "C": 0.0},
            {"X": -75.8, "Y": 20.0, "Z": 0.0, "C": 90.0},
            {"X": -54.0, "Y": -90.0, "Z": -40.0, "C": 215.5},
        ],
    )


def test_urdf_roundtrip_5axis_xyzbc_grinder() -> None:
    original = MachineManifest.load_file(
        MACHINES_ROOT / "custom_5axis_xyzbc_grinder" / "machine.json"
    )
    urdf_xml = manifest_to_urdf(original)

    # Verify revolute B limits [-120, 120] deg exported in radians
    root = ET.fromstring(urdf_xml)
    j_b = next(el for el in root.findall("joint") if el.attrib["name"] == "J_B")
    assert j_b.attrib["type"] == "revolute"
    lim_b = j_b.find("limit")
    assert lim_b is not None
    assert float(lim_b.attrib["lower"]) == pytest.approx(math.radians(-120.0), abs=1e-9)
    assert float(lim_b.attrib["upper"]) == pytest.approx(math.radians(120.0), abs=1e-9)

    restored = urdf_to_manifest(urdf_xml)
    _assert_manifests_and_fk_equivalent(
        original,
        restored,
        [
            {"X": -60.0, "Y": 0.0, "Z": 60.0, "B": 0.0, "C": 0.0},
            {"X": -25.0, "Y": 35.0, "Z": 15.0, "B": 42.5, "C": 135.0},
            {"X": 10.0, "Y": -40.0, "Z": -20.0, "B": -65.0, "C": 270.0},
        ],
    )


def test_urdf_roundtrip_v11_pressbrake_extensions_and_mimic_units() -> None:
    original = _build_v11_pressbrake_manifest()
    urdf_xml = manifest_to_urdf(original)

    # Verify prismatic mimic offset 25.0 mm exported as 0.025 m in standard <mimic> tag
    root = ET.fromstring(urdf_xml)
    j_mimic = next(el for el in root.findall("joint") if el.attrib["name"] == "J_Backgauge_X_Mimic")
    mimic_el = j_mimic.find("mimic")
    assert mimic_el is not None
    assert mimic_el.attrib["joint"] == "J_Backgauge_X"
    assert float(mimic_el.attrib["multiplier"]) == pytest.approx(0.5, abs=1e-9)
    assert float(mimic_el.attrib["offset"]) == pytest.approx(0.025, abs=1e-9)

    restored = urdf_to_manifest(urdf_xml)
    _assert_manifests_and_fk_equivalent(
        original,
        restored,
        [
            {"Y1": 180.0, "Y2": 180.0, "X": 120.0},
            {"Y1": 100.0, "Y2": 100.8, "X": 250.0},
            {"Y1": 45.0, "Y2": 44.6, "X": 420.0},
        ],
    )


def test_urdf_external_edit_in_standard_tags_takes_effect_on_import() -> None:
    """Editing standard URDF <origin> / <box> tags outside <machine_sim> must take effect."""
    original = MachineManifest.load_file(MACHINES_ROOT / "mr_ae20_4axis_grinder" / "machine.json")
    urdf_xml = manifest_to_urdf(original)

    root = ET.fromstring(urdf_xml)
    j_wh = next(el for el in root.findall("joint") if el.attrib["name"] == "J_Workhead_Mount")
    orig_el = j_wh.find("origin")
    assert orig_el is not None
    orig_el.attrib["xyz"] = "0.015 -0.025 0.1"
    orig_el.attrib["rpy"] = f"0 {math.radians(45.0):.12f} 0"

    edited_xml = ET.tostring(root, encoding="unicode")
    imported = urdf_to_manifest(edited_xml)
    restored_j = imported.get_joint("J_Workhead_Mount")
    assert restored_j.origin_xyz == pytest.approx((15.0, -25.0, 100.0), abs=1e-6)
    assert restored_j.origin_rpy == pytest.approx((0.0, 45.0, 0.0), abs=1e-6)


def test_import_plain_third_party_ros_urdf_without_machine_sim_block() -> None:
    """Plain ROS URDF in meters & radians with zero <machine_sim> metadata."""
    plain_ros_urdf = f"""<?xml version="1.0"?>
<robot name="ros_3dof_arm">
  <material name="steel_blue">
    <color rgba="0.2 0.4 0.8 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <geometry>
        <box size="0.4 0.3 0.05"/>
      </geometry>
      <material name="steel_blue"/>
    </visual>
  </link>

  <link name="rail_carriage">
    <visual>
      <geometry>
        <box size="0.12 0.12 0.08"/>
      </geometry>
      <material name="carriage_gray">
        <color rgba="0.5 0.5 0.5 1.0"/>
      </material>
    </visual>
  </link>

  <link name="turret_link">
    <visual>
      <geometry>
        <cylinder radius="0.04" length="0.15"/>
      </geometry>
    </visual>
  </link>

  <link name="spindle_tip">
    <visual>
      <geometry>
        <mesh filename="meshes/spindle.stl" scale="1.0 1.0 1.0"/>
      </geometry>
    </visual>
  </link>

  <link name="mirror_carriage">
    <visual>
      <geometry>
        <box size="0.06 0.06 0.04"/>
      </geometry>
    </visual>
  </link>

  <joint name="slide_x" type="prismatic">
    <parent link="base_link"/>
    <child link="rail_carriage"/>
    <origin xyz="0.1 0.0 0.065" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.2" upper="0.25" effort="500" velocity="2.0"/>
  </joint>

  <joint name="pan_z" type="revolute">
    <parent link="rail_carriage"/>
    <child link="turret_link"/>
    <origin xyz="0 0 0.115" rpy="0 {math.pi / 2.0:.12f} 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="{-math.pi / 2.0:.12f}" upper="{math.pi:.12f}" effort="200" velocity="3.0"/>
  </joint>

  <joint name="roll_cont" type="continuous">
    <parent link="turret_link"/>
    <child link="spindle_tip"/>
    <origin xyz="0 0 0.075" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
  </joint>

  <joint name="slide_mirror" type="prismatic">
    <parent link="base_link"/>
    <child link="mirror_carriage"/>
    <origin xyz="0 0.15 0.045" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.3" upper="0.3" effort="100" velocity="2.0"/>
    <mimic joint="slide_x" multiplier="-0.5" offset="0.02"/>
  </joint>
</robot>
"""
    manifest = urdf_to_manifest(plain_ros_urdf, machine_id="custom_ros_arm")

    assert manifest.machine_id == "custom_ros_arm"
    assert manifest.display_name == "ros_3dof_arm"
    assert manifest.world_up == "+Z"
    assert manifest.units.length == "mm"
    assert manifest.units.angle == "deg"
    assert manifest.collision_rules.default == "CRITICAL"
    assert manifest.collision_rules.ignore_adjacent is True

    # Box & cylinder m -> mm conversion + material color resolution
    base = manifest.get_link("base_link")
    assert isinstance(base.geometry, BoxGeometrySpec)
    assert base.geometry.size == pytest.approx((400.0, 300.0, 50.0), abs=1e-6)
    assert base.geometry.color_hex.lower() == "#3366cc"

    turret = manifest.get_link("turret_link")
    assert isinstance(turret.geometry, CylinderGeometrySpec)
    assert turret.geometry.radius == pytest.approx(40.0, abs=1e-6)
    assert turret.geometry.length == pytest.approx(150.0, abs=1e-6)

    tip = manifest.get_link("spindle_tip")
    assert isinstance(tip.geometry, MeshGeometrySpec)
    assert tip.geometry.uri == "meshes/spindle.stl"

    # Joint origins, limits, continuous, mimic conversions
    j_slide = manifest.get_joint("slide_x")
    assert j_slide.origin_xyz == pytest.approx((100.0, 0.0, 65.0), abs=1e-6)
    assert j_slide.limits == pytest.approx((-200.0, 250.0), abs=1e-6)

    j_pan = manifest.get_joint("pan_z")
    assert j_pan.origin_xyz == pytest.approx((0.0, 0.0, 115.0), abs=1e-6)
    assert j_pan.origin_rpy == pytest.approx((0.0, 90.0, 0.0), abs=1e-6)
    assert j_pan.limits == pytest.approx((-90.0, 180.0), abs=1e-6)

    j_roll = manifest.get_joint("roll_cont")
    assert j_roll.type == "revolute"
    assert j_roll.continuous is True
    assert j_roll.limits is None

    j_mirror = manifest.get_joint("slide_mirror")
    assert j_mirror.mimic is not None
    assert j_mirror.mimic.joint == "slide_x"
    assert j_mirror.mimic.multiplier == pytest.approx(-0.5, abs=1e-9)
    assert j_mirror.mimic.offset == pytest.approx(20.0, abs=1e-6)

    # Auto-inferred axis_mapping contains non-mimic movable joints only
    assert set(manifest.axis_mapping.values()) == {"slide_x", "pan_z", "roll_cont"}

    # Solves cleanly in KinematicTreeSolver
    solver = KinematicTreeSolver(manifest)
    state = solver.solve({"slide_x": 50.0, "pan_z": 90.0, "roll_cont": 45.0})
    np.testing.assert_allclose(state.link_poses["rail_carriage"][:3, 3], [150.0, 0.0, 65.0], atol=1e-6)
    # Mirror carriage x = -0.5 * 50 + 20 = -5.0 mm
    np.testing.assert_allclose(state.link_poses["mirror_carriage"][:3, 3], [-5.0, 150.0, 45.0], atol=1e-6)


def test_urdf_import_rejects_malformed_xml() -> None:
    with pytest.raises(ValueError, match="URDF"):
        urdf_to_manifest("<robot><unclosed></robot>")
    with pytest.raises(ValueError, match="robot"):
        urdf_to_manifest("<not_a_robot/>")
