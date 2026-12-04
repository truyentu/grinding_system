"""TDD tests for machine_sim.core.virtual_sensors (< 0.1 um bisection, Input-Stop, overtravel)."""

from __future__ import annotations

from typing import Any

import pytest

from machine_sim.core.collision_engine import ProcessIOState
from machine_sim.core.geometry_builder import build_link_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import BoxGeometrySpec, MachineManifest
from machine_sim.core.virtual_sensors import (
    ProbeSegmentResult,
    ProbeTriggerEvent,
    VirtualSensorEngine,
)


def _probe_test_manifest() -> MachineManifest:
    """Grinder manifest where Z-head setter descends onto stationary tool datum.

    Geometry setup (analytical contact at exact Z = 90.00000 mm):
    - `datum_block`: 20x20x20 box centered at z = 0 -> top face at z = +10.0 mm
    - `setter_stylus`: 20x20x20 box mounted on `j_z` with origin_xyz = [0, 0, -70.0]
      -> At axis Z, stylus center is at z = Z - 70.0, bottom face is at z = Z - 80.0.
      -> Exact analytical contact (bottom face meets top face z = +10.0):
         Z - 80.0 = 10.0  ==>  Z* = 90.00000 mm!
    """
    data: dict[str, Any] = {
        "schema_version": "1.1",
        "machine_id": "probe_bisection_test",
        "display_name": "Probe Bisection Test Rig",
        "machine_category": "grinder",
        "world_up": "+Z",
        "units": {"length": "mm", "angle": "deg"},
        "links": [
            {
                "id": "base",
                "geometry": {"type": "box", "size": [200.0, 200.0, 20.0]},
                "visibility_group": "SHELL_FRAME",
            },
            {
                "id": "datum_block",
                "geometry": {"type": "box", "size": [20.0, 20.0, 20.0]},
                "visibility_group": "TOOLING",
            },
            {
                "id": "z_carriage",
                "geometry": {"type": "box", "size": [40.0, 40.0, 20.0]},
                "visibility_group": "ACTUATOR",
            },
            {
                "id": "setter_stylus",
                "geometry": {"type": "box", "size": [20.0, 20.0, 20.0]},
                "visibility_group": "SENSOR",
            },
        ],
        "joints": [
            {
                "id": "j_datum",
                "type": "fixed",
                "parent": "base",
                "child": "datum_block",
                "origin_xyz": [0.0, 0.0, 0.0],
            },
            {
                "id": "j_x",
                "type": "prismatic",
                "parent": "base",
                "child": "z_carriage",
                "origin_xyz": [0.0, 0.0, 200.0],
                "axis": [1.0, 0.0, 0.0],
                "limits": [-100.0, 100.0],
            },
            {
                "id": "j_z",
                "type": "prismatic",
                "parent": "z_carriage",
                "child": "setter_stylus",
                "origin_xyz": [0.0, 0.0, -270.0],
                "axis": [0.0, 0.0, 1.0],
                "limits": [0.0, 200.0],
            },
        ],
        "axis_mapping": {"X": "j_x", "Z": "j_z"},
        "mounts": {
            "workpiece": {"parent_link": "base", "origin_xyz": [50.0, 0.0, 0.0]},
        },
        "virtual_sensors": [
            {
                "id": "ltc0_setter",
                "type": "contact_probe",
                "sensor_link": "setter_stylus",
                "target_group": "TOOLING",
                "plc_input": "IN20",
                "overtravel_limit_mm": 1.5,
            }
        ],
        "collision_rules": {"default": "CRITICAL"},
    }
    return MachineManifest.model_validate(data)


def test_coarse_approach_bisection_sub_0_1_micron_precision() -> None:
    manifest = _probe_test_manifest()
    solver = KinematicTreeSolver(manifest)
    engine = VirtualSensorEngine(manifest, solver)

    # Coarse 3.3 mm approach step: Z: 92.5 -> 89.2, analytical contact at Z = 90.00000 mm
    io = ProcessIOState(armed_probes={"ltc0_setter"})
    event = engine.check_step({"X": 0.0, "Z": 92.5}, {"X": 0.0, "Z": 89.2}, io)

    assert isinstance(event, ProbeTriggerEvent)
    assert event.sensor_id == "ltc0_setter"
    assert event.plc_input == "IN20"
    assert event.level == "GUARD_TRIP"
    assert event.bisection_iterations >= 12

    # STRICT CONTRACT: < 0.1 um (< 0.0001 mm) precision!
    error_mm = abs(event.latched_axes["Z"] - 90.0)
    assert error_mm < 1e-4, f"Bisection error {error_mm * 1000.0:.4f} um >= 0.1 um"

    expected_t = (92.5 - 90.0) / (92.5 - 89.2)
    assert event.fraction_t == pytest.approx(expected_t, abs=1e-4)
    assert event.overtravel_mm == pytest.approx(0.8, abs=1e-4)
    assert event.overtravel_exceeded is False
    assert event.fault_code is None


def test_unarmed_probe_and_already_contacting_do_not_trigger() -> None:
    manifest = _probe_test_manifest()
    solver = KinematicTreeSolver(manifest)
    engine = VirtualSensorEngine(manifest, solver)

    # Unarmed -> None
    assert engine.check_step({"Z": 92.5}, {"Z": 89.2}, ProcessIOState()) is None

    # Already contacting at t=0 (Z=89.5 < 90.0) -> no rising edge -> None
    io = ProcessIOState(armed_probes={"ltc0_setter"})
    assert engine.check_step({"Z": 89.5}, {"Z": 88.0}, io) is None


def test_hardware_faithful_input_stop_freezes_segment_and_disarms() -> None:
    manifest = _probe_test_manifest()
    solver = KinematicTreeSolver(manifest)
    engine = VirtualSensorEngine(manifest, solver)

    segment = [
        {"X": 0.0, "Z": 95.0},
        {"X": 0.0, "Z": 92.5},
        {"X": 0.0, "Z": 89.2},  # crosses Z* = 90.0 here!
        {"X": 0.0, "Z": 86.0},
        {"X": 0.0, "Z": 83.0},
    ]
    io = ProcessIOState(armed_probes={"ltc0_setter"})
    result = engine.latch_and_freeze_segment(segment, io)

    assert isinstance(result, ProbeSegmentResult)
    assert result.trigger_event is not None
    assert result.trigger_index == 2
    assert len(result.frames) == len(segment)

    latched_z = result.trigger_event.latched_axes["Z"]
    # Latched q(t*) MUST differ from post-stop overshoot axes_curr (89.2)
    assert abs(latched_z - 89.2) > 0.79
    assert abs(latched_z - 90.0) < 1e-4

    # Pre-contact frames preserved
    assert result.frames[0]["Z"] == pytest.approx(95.0)
    assert result.frames[1]["Z"] == pytest.approx(92.5)

    # Trigger frame and all remaining frames frozen strictly at q(t*)
    for idx in (2, 3, 4):
        assert result.frames[idx]["Z"] == pytest.approx(latched_z, abs=1e-12)

    # Probe MUST be disarmed after Input-Stop latch
    assert "ltc0_setter" not in io.armed_probes


def test_overtravel_exceeding_limit_emits_setter_overtravel_broken() -> None:
    manifest = _probe_test_manifest()
    solver = KinematicTreeSolver(manifest)
    engine = VirtualSensorEngine(manifest, solver)

    # Z: 91.0 -> 88.0, contact at 90.0 -> overtravel = 2.0 mm > 1.5 mm limit!
    io = ProcessIOState(armed_probes={"ltc0_setter"})
    event = engine.check_step({"X": 0.0, "Z": 91.0}, {"X": 0.0, "Z": 88.0}, io)

    assert event is not None
    assert abs(event.latched_axes["Z"] - 90.0) < 1e-4
    assert event.overtravel_mm == pytest.approx(2.0, abs=1e-4)
    assert event.overtravel_exceeded is True
    assert event.fault_code == "SETTER_OVERTRAVEL_BROKEN"
    assert event.level == "GUARD_TRIP"


def test_dynamic_workpiece_probe_and_diagonal_approach() -> None:
    # Probe targeting dynamic WORKPIECE_STOCK mounted at x=50, z=0 (20x20x20 -> top at z=+10)
    data = _probe_test_manifest().model_dump()
    data["virtual_sensors"][0]["target_group"] = "WORKPIECE_STOCK"
    manifest = MachineManifest.model_validate(data)
    solver = KinematicTreeSolver(manifest)
    engine = VirtualSensorEngine(manifest, solver)

    stock = build_link_solid(BoxGeometrySpec(type="box", size=(20.0, 20.0, 20.0)))
    engine.set_dynamic_solid("WORKPIECE_STOCK", stock, mount_name="workpiece")

    # Diagonal approach over X in [48 -> 52] and Z in [92 -> 88]:
    # At t = 0.5: X = 50.0 (centered directly over stock), Z = 90.0 (exact top contact!)
    io = ProcessIOState(armed_probes={"ltc0_setter"})
    event = engine.check_step({"X": 48.0, "Z": 92.0}, {"X": 52.0, "Z": 88.0}, io)

    assert event is not None
    assert abs(event.latched_axes["Z"] - 90.0) < 1e-4
    assert abs(event.latched_axes["X"] - 50.0) < 1e-4
    # Diagonal overtravel from (50, 90) to (52, 88) = sqrt(2^2 + 2^2) = 2.8284 mm > 1.5 mm
    assert event.overtravel_mm == pytest.approx(2.0 * (2.0**0.5), abs=1e-3)
    assert event.overtravel_exceeded is True
    assert event.fault_code == "SETTER_OVERTRAVEL_BROKEN"


def test_lowercase_v10_target_group_workpiece_matches_dynamic_workpiece_stock() -> None:
    # v1.0 MR-AE20 manifests use lowercase target_group="workpiece" while the dynamic
    # solid is registered as body_id="WORKPIECE_STOCK" on mount_name="workpiece".
    data = _probe_test_manifest().model_dump()
    data["schema_version"] = "1.0"
    data["virtual_sensors"][0]["target_group"] = "workpiece"
    manifest = MachineManifest.model_validate(data)
    solver = KinematicTreeSolver(manifest)
    engine = VirtualSensorEngine(manifest, solver)

    stock = build_link_solid(BoxGeometrySpec(type="box", size=(20.0, 20.0, 20.0)))
    engine.set_dynamic_solid("WORKPIECE_STOCK", stock, mount_name="workpiece")

    # Coarse 3.3 mm approach over X=50 (stock center), Z: 92.5 -> 89.2, contact at Z = 90.00000 mm
    io = ProcessIOState(armed_probes={"ltc0_setter"})
    event = engine.check_step({"X": 50.0, "Z": 92.5}, {"X": 50.0, "Z": 89.2}, io)

    assert isinstance(event, ProbeTriggerEvent)
    assert event.sensor_id == "ltc0_setter"
    assert event.level == "GUARD_TRIP"
    assert event.bisection_iterations >= 12
    error_mm = abs(event.latched_axes["Z"] - 90.0)
    assert error_mm < 1e-4, f"Bisection error {error_mm * 1000.0:.4f} um >= 0.1 um"
    assert event.overtravel_mm == pytest.approx(0.8, abs=1e-4)
    assert event.overtravel_exceeded is False
    assert event.fault_code is None

    # Also verify case-insensitive mount_name matching for arbitrary dynamic body IDs
    engine.remove_dynamic_solid("WORKPIECE_STOCK")
    engine.set_dynamic_solid("custom_blank_bar", stock, mount_name="workpiece")
    event_mount = engine.check_step({"X": 50.0, "Z": 92.5}, {"X": 50.0, "Z": 89.2}, io)
    assert event_mount is not None
    assert abs(event_mount.latched_axes["Z"] - 90.0) < 1e-4
