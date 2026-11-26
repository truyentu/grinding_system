"""TDD tests for machine_sim.core.manifest_schema (Contract v1.1 + v1.0 backward compat)."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest
from pydantic import ValidationError

from machine_sim.core.manifest_schema import (
    BoxGeometrySpec,
    CollisionLevel,
    CollisionPairRule,
    CollisionRulesSpec,
    CylinderGeometrySpec,
    DrivetrainRatioSpec,
    DualGantryCoupledSpec,
    ExtrudedProfileGeometrySpec,
    JointSpec,
    LinearStretchSpec,
    LinkSpec,
    MachineManifest,
    MeshGeometrySpec,
    MimicSpec,
    MountSpec,
    RevolvedProfileGeometrySpec,
    VirtualSensorSpec,
)


def _minimal_v10_manifest_dict() -> dict[str, Any]:
    """Minimal valid v1.0 grinder manifest without v1.1 fields."""
    return {
        "schema_version": "1.0",
        "machine_id": "mr_ae20_4axis",
        "display_name": "MR-AE20 4-Axis Grinder",
        "units": {"length": "mm", "angle": "deg"},
        "links": [
            {
                "id": "base",
                "geometry": {"type": "box", "size": [400.0, 300.0, 100.0]},
            },
            {
                "id": "x_carriage",
                "geometry": {"type": "box", "size": [120.0, 100.0, 40.0]},
            },
            {
                "id": "wheel",
                "geometry": {
                    "type": "revolved_profile",
                    "profile_rz": [
                        [16.0, -5.0],
                        [62.5, -5.0],
                        [62.5, 5.0],
                        [16.0, 5.0],
                    ],
                    "abrasive_segments": [[1, 2]],
                },
            },
        ],
        "joints": [
            {
                "id": "j_x",
                "type": "prismatic",
                "parent": "base",
                "child": "x_carriage",
                "axis": [1.0, 0.0, 0.0],
                "limits": [-100.0, 100.0],
            },
            {
                "id": "j_wheel",
                "type": "fixed",
                "parent": "x_carriage",
                "child": "wheel",
                "origin_xyz": [0.0, 0.0, 50.0],
            },
        ],
        "axis_mapping": {"X": "j_x"},
        "mounts": {
            "workpiece": {"parent_link": "base", "origin_xyz": [10.0, 0.0, 60.0]},
            "active_tool": {"parent_link": "wheel"},
        },
        "virtual_sensors": [
            {
                "id": "setter_1",
                "type": "contact_probe",
                "sensor_link": "base",
                "target_group": "wheel",
                "plc_input": "IN20",
            }
        ],
        "collision_rules": {
            "default": "FATAL_CRASH",
            "pairs": [
                {
                    "a": "wheel",
                    "b": "WORKPIECE_STOCK",
                    "policy": "PROCESS_CONTACT_WHEN_SPINDLE_ON",
                },
                {
                    "a": "base",
                    "b": "wheel",
                    "policy": "PROBE_CONTACT_WHEN_ARMED",
                },
            ],
        },
    }


def _pressbrake_v11_manifest_dict() -> dict[str, Any]:
    """Representative v1.1 Pressbrake manifest exercising all v1.1 features."""
    return {
        "schema_version": "1.1",
        "machine_id": "electric_servo_pressbrake_7axis",
        "display_name": "7-Axis Electric Servo Pressbrake",
        "machine_category": "pressbrake",
        "world_up": "+Y",
        "units": {"length": "mm", "angle": "deg"},
        "links": [
            {
                "id": "E01_c_frame",
                "geometry": {
                    "type": "extruded_profile",
                    "profile_xy": [
                        [0.0, -940.0],
                        [600.0, -940.0],
                        [600.0, 900.0],
                        [0.0, 900.0],
                        [0.0, 350.0],
                        [350.0, 350.0],
                        [350.0, 0.0],
                        [0.0, 0.0],
                    ],
                    "extrude_depth": 60.0,
                    "color_hex": "#334455",
                },
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
                "xray_alpha": 0.2,
                "feature_flag": "ALWAYS",
            },
            {
                "id": "E24_top_hood",
                "geometry": {"type": "box", "size": [500.0, 300.0, 2500.0]},
                "visibility_group": "SHELL_HOOD",
                "default_visibility": "XRAY_GHOST",
            },
            {
                "id": "E09_moving_ram",
                "geometry": {"type": "box", "size": [120.0, 400.0, 2500.0]},
                "visibility_group": "ACTUATOR",
                "default_visibility": "SOLID",
            },
            {
                "id": "E07_L_ballscrew",
                "geometry": {"type": "cylinder", "radius": 25.0, "length": 500.0},
                "visibility_group": "ACTUATOR",
            },
            {
                "id": "E08_L_motor_rotor",
                "geometry": {"type": "cylinder", "radius": 40.0, "length": 80.0},
                "visibility_group": "ACTUATOR",
            },
            {
                "id": "E08_L_belt",
                "geometry": {"type": "box", "size": [30.0, 200.0, 20.0]},
                "visibility_group": "ACTUATOR",
            },
            {
                "id": "E10_L_bellows",
                "geometry": {"type": "box", "size": [80.0, 350.0, 80.0]},
                "visibility_group": "SAFETY_GUARD",
            },
            {
                "id": "E05_L_linear_scale",
                "geometry": {"type": "box", "size": [20.0, 400.0, 20.0]},
                "visibility_group": "SENSOR",
                "feature_flag": "LINEAR_SCALE_ENABLED",
            },
            {
                "id": "E12_aopd_laser",
                "geometry": {"type": "mesh", "uri": "meshes/aopd.stl", "scale": 1.0},
                "visibility_group": "SAFETY_GUARD",
                "feature_flag": "AOPD_ENABLED",
            },
        ],
        "joints": [
            {
                "id": "j_hood",
                "type": "fixed",
                "parent": "E01_c_frame",
                "child": "E24_top_hood",
                "origin_xyz": [0.0, 800.0, 1250.0],
            },
            {
                "id": "j_ram_dual",
                "type": "dual_gantry_coupled",
                "parent": "E01_c_frame",
                "child": "E09_moving_ram",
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
                    "pinch_y_mm": 2.0,
                },
            },
            {
                "id": "j_screw_l",
                "type": "revolute",
                "parent": "E01_c_frame",
                "child": "E07_L_ballscrew",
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
                "id": "j_motor_l",
                "type": "revolute",
                "parent": "E01_c_frame",
                "child": "E08_L_motor_rotor",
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
                "parent": "E01_c_frame",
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
                },
            },
            {
                "id": "j_bellows_l",
                "type": "linear_stretch",
                "parent": "E01_c_frame",
                "child": "E10_L_bellows",
                "linear_stretch": {
                    "anchor_parent_link": "E01_c_frame",
                    "anchor_parent_xyz": [0.0, 600.0, 175.0],
                    "anchor_target_link": "E09_moving_ram",
                    "anchor_target_xyz": [0.0, 250.0, 175.0],
                    "stretch_axis": [0.0, 1.0, 0.0],
                    "rest_length_mm": 350.0,
                    "min_length_mm": 60.0,
                    "max_length_mm": 500.0,
                },
            },
            {
                "id": "j_scale_l",
                "type": "fixed",
                "parent": "E01_c_frame",
                "child": "E05_L_linear_scale",
            },
            {
                "id": "j_aopd",
                "type": "fixed",
                "parent": "E09_moving_ram",
                "child": "E12_aopd_laser",
            },
        ],
        "axis_mapping": {"Y1": "j_ram_dual", "Y2": "j_ram_dual"},
        "mounts": {
            "workpiece": {"parent_link": "E01_c_frame"},
            "active_tool": {"parent_link": "E09_moving_ram"},
        },
        "virtual_sensors": [
            {
                "id": "aopd_curtain",
                "type": "aopd_laser_curtain",
                "sensor_link": "E12_aopd_laser",
                "target_group": "WORKPIECE",
                "plc_input": "IN_AOPD",
                "overtravel_limit_mm": 0.0,
            }
        ],
        "collision_rules": {
            "default": "CRITICAL",
            "ignore_adjacent": True,
            "advisory_threshold_mm": 5.0,
            "watchlist": [["E09_moving_ram", "E01_c_frame"]],
            "pairs": [
                {"a": "E09_moving_ram", "b": "E01_c_frame", "policy": "CRITICAL"},
                {"a": "E24_top_hood", "b": "E09_moving_ram", "policy": "ADVISORY"},
                {"a": "E09_moving_ram", "b": "WORKPIECE_STOCK", "policy": "PROCESS_WHEN_BENDING", "tolerance_mm": 0.05},
                {"a": "E12_aopd_laser", "b": "*", "policy": "GUARD_TRIP_WHEN_AOPD_ACTIVE"},
                {"a": "E07_L_ballscrew", "b": "E08_L_belt", "policy": "IGNORE"},
            ],
        },
        "runtime_options": {
            "y_feedback_mode": "WithLinearScale",
            "aopd_laser_guard_installed": True,
            "default_camera_preset": "ISO_FRONT_RIGHT",
        },
    }


def test_v10_backward_compatible_defaults() -> None:
    manifest = MachineManifest.model_validate(_minimal_v10_manifest_dict())
    assert manifest.schema_version == "1.0"
    assert manifest.world_up == "+Z"
    assert manifest.machine_category == "generic"
    assert manifest.root_link_id == "base"

    base_link = manifest.get_link("base")
    assert isinstance(base_link.geometry, BoxGeometrySpec)
    assert base_link.default_visibility == "SOLID"
    assert base_link.xray_alpha == pytest.approx(0.18)
    assert base_link.feature_flag == "ALWAYS"

    wheel_link = manifest.get_link("wheel")
    assert isinstance(wheel_link.geometry, RevolvedProfileGeometrySpec)
    assert wheel_link.geometry.sections == 64
    assert wheel_link.geometry.abrasive_segments == [(1, 2)]

    jx = manifest.get_joint("j_x")
    assert jx.sign == 1
    assert jx.drivetrain_ratio is None
    assert manifest.collision_rules.advisory_threshold_mm == pytest.approx(5.0)
    assert manifest.virtual_sensors[0].overtravel_limit_mm == pytest.approx(1.5)


def test_v11_pressbrake_manifest_validates_all_extensions() -> None:
    manifest = MachineManifest.model_validate(_pressbrake_v11_manifest_dict())
    assert manifest.schema_version == "1.1"
    assert manifest.world_up == "+Y"
    assert manifest.machine_category == "pressbrake"
    assert manifest.root_link_id == "E01_c_frame"

    frame = manifest.get_link("E01_c_frame")
    assert isinstance(frame.geometry, ExtrudedProfileGeometrySpec)
    assert frame.geometry.extrude_depth == pytest.approx(60.0)

    hood = manifest.get_link("E24_top_hood")
    assert hood.default_visibility == "XRAY_GHOST"
    assert hood.xray_alpha == pytest.approx(0.18)

    aopd = manifest.get_link("E12_aopd_laser")
    assert isinstance(aopd.geometry, MeshGeometrySpec)
    assert aopd.feature_flag == "AOPD_ENABLED"

    ram_joint = manifest.get_joint("j_ram_dual")
    assert ram_joint.dual_gantry is not None
    assert ram_joint.dual_gantry.tilt_sign == -1
    assert ram_joint.dual_gantry.span_mm == pytest.approx(2150.0)
    assert ram_joint.dual_gantry.skew_warning_mm == pytest.approx(0.30)
    assert ram_joint.dual_gantry.skew_trip_mm == pytest.approx(1.00)

    belt_joint = manifest.get_joint("j_belt_l")
    assert belt_joint.drivetrain_ratio is not None
    assert belt_joint.drivetrain_ratio.stage == "belt_uv"
    assert belt_joint.drivetrain_ratio.pulley_pitch_radius_mm == pytest.approx(38.2)

    bellows = manifest.get_joint("j_bellows_l")
    assert bellows.linear_stretch is not None
    assert bellows.linear_stretch.rest_length_mm == pytest.approx(350.0)


def test_load_file_reads_json_manifest(tmp_path: Path) -> None:
    path = tmp_path / "machine.json"
    path.write_text(json.dumps(_pressbrake_v11_manifest_dict()), encoding="utf-8")
    loaded = MachineManifest.load_file(path)
    assert loaded.machine_id == "electric_servo_pressbrake_7axis"
    assert loaded.world_up == "+Y"


def test_all_ten_collision_pair_policies_accepted() -> None:
    all_policies = [
        "IGNORE",
        "CRITICAL",
        "ADVISORY",
        "PROCESS_WHEN_SPINDLE_ON",
        "PROCESS_WHEN_PROBE_ARMED",
        "PROCESS_WHEN_BENDING",
        "GUARD_TRIP_WHEN_AOPD_ACTIVE",
        "FATAL_CRASH",
        "PROCESS_CONTACT_WHEN_SPINDLE_ON",
        "PROBE_CONTACT_WHEN_ARMED",
    ]
    data = _minimal_v10_manifest_dict()
    data["collision_rules"]["pairs"] = [
        {"a": "base", "b": "wheel", "policy": policy} for policy in all_policies
    ]
    manifest = MachineManifest.model_validate(data)
    assert [p.policy for p in manifest.collision_rules.pairs] == all_policies


def test_rejects_zero_axis_on_prismatic_and_revolute() -> None:
    data = _minimal_v10_manifest_dict()
    data["joints"][0]["axis"] = [0.0, 0.0, 0.0]
    with pytest.raises(ValidationError, match="axis"):
        MachineManifest.model_validate(data)


def test_rejects_inverted_joint_limits() -> None:
    data = _minimal_v10_manifest_dict()
    data["joints"][0]["limits"] = [50.0, -50.0]
    with pytest.raises(ValidationError, match="limits"):
        MachineManifest.model_validate(data)


def test_rejects_kinematic_cycle() -> None:
    data = _minimal_v10_manifest_dict()
    data["joints"].append(
        {
            "id": "j_cycle",
            "type": "fixed",
            "parent": "wheel",
            "child": "base",
        }
    )
    with pytest.raises(ValidationError, match="(?i)(root|cycle)"):
        MachineManifest.model_validate(data)


def test_rejects_disconnected_links() -> None:
    data = _minimal_v10_manifest_dict()
    data["links"].append(
        {"id": "orphan_link", "geometry": {"type": "box", "size": [10.0, 10.0, 10.0]}}
    )
    with pytest.raises(ValidationError, match="(?i)(root|disconnect|tree)"):
        MachineManifest.model_validate(data)


def test_rejects_unknown_and_cyclic_mimic_targets() -> None:
    # Unknown mimic target
    data = _minimal_v10_manifest_dict()
    data["joints"][0]["mimic"] = {"joint": "nonexistent_joint", "multiplier": 1.0}
    with pytest.raises(ValidationError, match="mimic"):
        MachineManifest.model_validate(data)

    # Self-mimic
    data2 = _minimal_v10_manifest_dict()
    data2["joints"][0]["mimic"] = {"joint": "j_x"}
    with pytest.raises(ValidationError, match="mimic"):
        MachineManifest.model_validate(data2)

    # 2-joint mimic cycle
    data3 = _minimal_v10_manifest_dict()
    data3["joints"][1] = {
        "id": "j_y",
        "type": "prismatic",
        "parent": "x_carriage",
        "child": "wheel",
        "axis": [0.0, 1.0, 0.0],
        "mimic": {"joint": "j_x"},
    }
    data3["joints"][0]["mimic"] = {"joint": "j_y"}
    with pytest.raises(ValidationError, match="(?i)mimic.*cycle"):
        MachineManifest.model_validate(data3)


def test_rejects_unknown_linear_stretch_anchor_links() -> None:
    data = _pressbrake_v11_manifest_dict()
    bellows = next(j for j in data["joints"] if j["id"] == "j_bellows_l")
    bellows["linear_stretch"]["anchor_target_link"] = "missing_ram"
    with pytest.raises(ValidationError, match="anchor_target_link"):
        MachineManifest.model_validate(data)


def test_rejects_belt_uv_without_pitch_radius() -> None:
    data = _pressbrake_v11_manifest_dict()
    belt = next(j for j in data["joints"] if j["id"] == "j_belt_l")
    del belt["drivetrain_ratio"]["pulley_pitch_radius_mm"]
    with pytest.raises(ValidationError, match="pulley_pitch_radius_mm"):
        MachineManifest.model_validate(data)


def test_rejects_invalid_tilt_sign_and_units() -> None:
    data = _pressbrake_v11_manifest_dict()
    ram = next(j for j in data["joints"] if j["id"] == "j_ram_dual")
    ram["dual_gantry"]["tilt_sign"] = 0
    with pytest.raises(ValidationError):
        MachineManifest.model_validate(data)

    data2 = _minimal_v10_manifest_dict()
    data2["units"] = {"length": "inch", "angle": "deg"}
    with pytest.raises(ValidationError):
        MachineManifest.model_validate(data2)


def test_rejects_negative_revolved_radius_and_nonpositive_box() -> None:
    data = _minimal_v10_manifest_dict()
    data["links"][2]["geometry"]["profile_rz"][0] = [-1.0, -5.0]
    with pytest.raises(ValidationError):
        MachineManifest.model_validate(data)

    data2 = _minimal_v10_manifest_dict()
    data2["links"][0]["geometry"]["size"] = [100.0, 0.0, 50.0]
    with pytest.raises(ValidationError):
        MachineManifest.model_validate(data2)


def test_rejects_invalid_axis_mapping_and_mount_and_sensor_refs() -> None:
    data = _minimal_v10_manifest_dict()
    data["axis_mapping"]["Z"] = "missing_joint"
    with pytest.raises(ValidationError, match="axis_mapping"):
        MachineManifest.model_validate(data)

    data2 = _minimal_v10_manifest_dict()
    data2["mounts"]["workpiece"]["parent_link"] = "missing_link"
    with pytest.raises(ValidationError, match="mount"):
        MachineManifest.model_validate(data2)

    data3 = _minimal_v10_manifest_dict()
    data3["virtual_sensors"][0]["sensor_link"] = "missing_sensor_link"
    with pytest.raises(ValidationError, match="sensor_link"):
        MachineManifest.model_validate(data3)


def test_rejects_missing_v11_subspecs_and_invalid_stretch_bounds() -> None:
    data = _pressbrake_v11_manifest_dict()
    ram = next(j for j in data["joints"] if j["id"] == "j_ram_dual")
    del ram["dual_gantry"]
    with pytest.raises(ValidationError, match="dual_gantry"):
        MachineManifest.model_validate(data)

    data2 = _pressbrake_v11_manifest_dict()
    bellows = next(j for j in data2["joints"] if j["id"] == "j_bellows_l")
    del bellows["linear_stretch"]
    with pytest.raises(ValidationError, match="linear_stretch"):
        MachineManifest.model_validate(data2)

    data3 = _pressbrake_v11_manifest_dict()
    bellows3 = next(j for j in data3["joints"] if j["id"] == "j_bellows_l")
    bellows3["linear_stretch"]["min_length_mm"] = 600.0
    bellows3["linear_stretch"]["max_length_mm"] = 400.0
    with pytest.raises(ValidationError, match="min_length_mm"):
        MachineManifest.model_validate(data3)
