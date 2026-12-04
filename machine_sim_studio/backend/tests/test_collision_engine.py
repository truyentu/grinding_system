"""TDD tests for machine_sim.core.collision_engine (4-tier safety, cKDTree, shell invariant)."""

from __future__ import annotations

from typing import Any

import pytest

from machine_sim.core.collision_engine import (
    ClearanceMeasurement,
    CollisionEngine,
    CollisionEvent,
    CollisionReport,
    ProcessIOState,
)
from machine_sim.core.geometry_builder import build_link_solid, build_workpiece_blank_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import BoxGeometrySpec, MachineManifest


def _grinder_collision_manifest() -> MachineManifest:
    """Grinder test manifest with v1.0 legacy policies, watchlist, probe, and hidden shell."""
    data: dict[str, Any] = {
        "schema_version": "1.0",
        "machine_id": "grinder_col_test",
        "display_name": "Grinder Collision Test",
        "machine_category": "grinder",
        "units": {"length": "mm", "angle": "deg"},
        "links": [
            {
                "id": "base",
                "geometry": {"type": "box", "size": [200.0, 200.0, 20.0]},
                "visibility_group": "SHELL_FRAME",
                "default_visibility": "SOLID",
            },
            {
                "id": "wheel",
                "geometry": {"type": "box", "size": [20.0, 20.0, 20.0]},
                "visibility_group": "TOOLING",
                "default_visibility": "SOLID",
            },
            {
                "id": "setter",
                "geometry": {"type": "box", "size": [20.0, 20.0, 20.0]},
                "visibility_group": "SENSOR",
                "default_visibility": "SOLID",
            },
            {
                "id": "hidden_guard",
                "geometry": {"type": "box", "size": [20.0, 20.0, 20.0]},
                "visibility_group": "SHELL_HOOD",
                "default_visibility": "HIDDEN",
            },
            {
                "id": "xray_hood",
                "geometry": {"type": "box", "size": [20.0, 20.0, 20.0]},
                "visibility_group": "SHELL_HOOD",
                "default_visibility": "XRAY_GHOST",
                "xray_alpha": 0.18,
            },
        ],
        "joints": [
            {
                "id": "j_z",
                "type": "prismatic",
                "parent": "base",
                "child": "wheel",
                "origin_xyz": [0.0, 0.0, 50.0],
                "axis": [0.0, 0.0, 1.0],
                "limits": [-100.0, 200.0],
            },
            {
                "id": "j_setter",
                "type": "fixed",
                "parent": "base",
                "child": "setter",
                "origin_xyz": [100.0, 0.0, 50.0],
            },
            {
                "id": "j_hidden",
                "type": "fixed",
                "parent": "base",
                "child": "hidden_guard",
                "origin_xyz": [0.0, 0.0, 120.0],
            },
            {
                "id": "j_xray",
                "type": "fixed",
                "parent": "base",
                "child": "xray_hood",
                "origin_xyz": [0.0, 0.0, 160.0],
            },
        ],
        "axis_mapping": {"Z": "j_z"},
        "mounts": {
            "workpiece": {"parent_link": "base", "origin_xyz": [0.0, 0.0, 10.0]},
            "active_tool": {"parent_link": "wheel"},
        },
        "virtual_sensors": [
            {
                "id": "probe_1",
                "type": "contact_probe",
                "sensor_link": "setter",
                "target_group": "wheel",
                "plc_input": "IN20",
            }
        ],
        "collision_rules": {
            "default": "FATAL_CRASH",
            "ignore_adjacent": True,
            "advisory_threshold_mm": 5.0,
            "watchlist": [["wheel", "hidden_guard"]],
            "pairs": [
                {
                    "a": "wheel",
                    "b": "WORKPIECE_STOCK",
                    "policy": "PROCESS_CONTACT_WHEN_SPINDLE_ON",
                },
                {
                    "a": "wheel",
                    "b": "setter",
                    "policy": "PROBE_CONTACT_WHEN_ARMED",
                },
            ],
        },
    }
    return MachineManifest.model_validate(data)


def _pressbrake_collision_manifest(
    *,
    y_feedback_mode: str = "WithLinearScale",
    aopd_installed: bool = True,
) -> MachineManifest:
    """Pressbrake manifest testing AOPD, feature flags, linear_stretch skip, bending, and skew."""
    data: dict[str, Any] = {
        "schema_version": "1.1",
        "machine_id": "pb_col_test",
        "display_name": "Pressbrake Collision Test",
        "machine_category": "pressbrake",
        "world_up": "+Y",
        "units": {"length": "mm", "angle": "deg"},
        "links": [
            {
                "id": "E01_frame",
                "geometry": {"type": "box", "size": [100.0, 20.0, 2500.0]},
                "visibility_group": "SHELL_FRAME",
            },
            {
                "id": "E09_ram",
                "geometry": {"type": "box", "size": [40.0, 40.0, 2500.0]},
                "visibility_group": "ACTUATOR",
            },
            {
                "id": "E10_bellows",
                "geometry": {"type": "box", "size": [40.0, 40.0, 40.0]},
                "visibility_group": "SAFETY_GUARD",
            },
            {
                "id": "E05_scale",
                "geometry": {"type": "box", "size": [40.0, 40.0, 40.0]},
                "visibility_group": "SENSOR",
                "feature_flag": "LINEAR_SCALE_ENABLED",
            },
            {
                "id": "E12_aopd",
                "geometry": {"type": "box", "size": [40.0, 40.0, 40.0]},
                "visibility_group": "SAFETY_GUARD",
                "feature_flag": "AOPD_ENABLED",
            },
            {
                "id": "E22_sheet",
                "geometry": {"type": "box", "size": [40.0, 10.0, 200.0]},
                "visibility_group": "WORKPIECE",
            },
        ],
        "joints": [
            {
                "id": "j_ram",
                "type": "dual_gantry_coupled",
                "parent": "E01_frame",
                "child": "E09_ram",
                "origin_xyz": [0.0, 100.0, 0.0],
                "dual_gantry": {
                    "primary_axis": "Y1",
                    "secondary_axis": "Y2",
                    "span_mm": 2150.0,
                    "pivot_offset_xyz": [0.0, 0.0, 0.0],
                    "translate_axis": [0.0, 1.0, 0.0],
                    "tilt_axis": [1.0, 0.0, 0.0],
                    "tilt_sign": -1,
                    "skew_warning_mm": 0.30,
                    "skew_trip_mm": 1.00,
                    "max_tilt_mm": 1.50,
                },
            },
            {
                "id": "j_bellows",
                "type": "linear_stretch",
                "parent": "E01_frame",
                "child": "E10_bellows",
                # Intentionally positioned right where ram sits at Y=0 to prove stretch links are skipped
                "origin_xyz": [0.0, 100.0, 0.0],
                "linear_stretch": {
                    "anchor_parent_link": "E01_frame",
                    "anchor_parent_xyz": [0.0, 200.0, 0.0],
                    "anchor_target_link": "E09_ram",
                    "anchor_target_xyz": [0.0, 0.0, 0.0],
                    "stretch_axis": [0.0, 1.0, 0.0],
                    "rest_length_mm": 100.0,
                },
            },
            {
                "id": "j_scale",
                "type": "fixed",
                "parent": "E01_frame",
                "child": "E05_scale",
                "origin_xyz": [0.0, 200.0, 0.0],
            },
            {
                "id": "j_aopd",
                "type": "fixed",
                "parent": "E01_frame",
                "child": "E12_aopd",
                "origin_xyz": [0.0, 300.0, 0.0],
            },
            {
                "id": "j_sheet",
                "type": "fixed",
                "parent": "E01_frame",
                "child": "E22_sheet",
                "origin_xyz": [0.0, 50.0, 0.0],
            },
        ],
        "axis_mapping": {"Y1": "j_ram", "Y2": "j_ram"},
        "collision_rules": {
            "default": "CRITICAL",
            "ignore_adjacent": True,
            "advisory_threshold_mm": 5.0,
            "pairs": [
                {"a": "E09_ram", "b": "E22_sheet", "policy": "PROCESS_WHEN_BENDING"},
                {"a": "E12_aopd", "b": "E09_ram", "policy": "GUARD_TRIP_WHEN_AOPD_ACTIVE"},
                {"a": "E01_frame", "b": "E22_sheet", "policy": "IGNORE"},
            ],
        },
        "runtime_options": {
            "y_feedback_mode": y_feedback_mode,
            "aopd_laser_guard_installed": aopd_installed,
        },
    }
    return MachineManifest.model_validate(data)


def test_spindle_on_off_and_rapid_crash_on_workpiece_stock() -> None:
    manifest = _grinder_collision_manifest()
    solver = KinematicTreeSolver(manifest)
    engine = CollisionEngine(manifest)
    # Place 20x20x20 stock centered at mount (0, 0, 10) -> z in [0, 20]
    stock = build_link_solid(BoxGeometrySpec(type="box", size=(20.0, 20.0, 20.0)))
    engine.set_dynamic_solid("WORKPIECE_STOCK", stock, mount_name="workpiece")

    # Wheel origin is z=50; at Z=-25 -> wheel center z=25 -> z in [15, 35], overlap z in [15, 20] = 5 mm
    # Overlap volume = 20 * 20 * 5 = 2000 mm^3
    state = solver.solve({"Z": -25.0})

    # 1. Spindle ON + feed move -> PROCESS (valid grinding cut, NOT fatal crash)
    rep_cut = engine.check(state, ProcessIOState(spindle_on=True, is_rapid=False))
    assert not rep_cut.has_fatal_crash
    proc_events = [e for e in rep_cut.events if e.level == "PROCESS"]
    assert len(proc_events) == 1
    assert proc_events[0].overlap_volume_mm3 == pytest.approx(2000.0, rel=1e-4)

    # 2. Spindle OFF -> CRITICAL crash!
    rep_off = engine.check(state, ProcessIOState(spindle_on=False, is_rapid=False))
    assert rep_off.has_fatal_crash
    assert any(e.level == "CRITICAL" for e in rep_off.events)

    # 3. Spindle ON + RAPID move -> CRITICAL crash!
    rep_rapid = engine.check(state, ProcessIOState(spindle_on=True, is_rapid=True))
    assert rep_rapid.has_fatal_crash
    assert any(e.level == "CRITICAL" for e in rep_rapid.events)


def test_watchlist_clearance_and_proximity_advisory() -> None:
    manifest = _grinder_collision_manifest()
    solver = KinematicTreeSolver(manifest)
    engine = CollisionEngine(manifest)

    # hidden_guard is at z=120 (z in [110, 130]). Wheel origin at z=50.
    # At Z=42 -> wheel center z=92 (z in [82, 102]) -> exact gap to hidden_guard = 110 - 102 = 8.0 mm (> 5.0)
    rep_far = engine.check(solver.solve({"Z": 42.0}), ProcessIOState())
    assert not rep_far.has_fatal_crash
    assert rep_far.min_clearance_mm == pytest.approx(8.0, abs=1e-2)
    assert not any(e.level == "ADVISORY" for e in rep_far.events)

    # At Z=47.5 -> wheel center z=97.5 (z in [87.5, 107.5]) -> exact gap = 110 - 107.5 = 2.5 mm (< 5.0)
    rep_near = engine.check(solver.solve({"Z": 47.5}), ProcessIOState())
    assert not rep_near.has_fatal_crash
    assert rep_near.min_clearance_mm == pytest.approx(2.5, abs=1e-2)
    adv = [e for e in rep_near.events if e.level == "ADVISORY"]
    assert len(adv) == 1
    assert {adv[0].a, adv[0].b} == {"wheel", "hidden_guard"}


def test_shell_visibility_safety_invariant_hidden_and_xray_still_crash() -> None:
    manifest = _grinder_collision_manifest()
    solver = KinematicTreeSolver(manifest)
    engine = CollisionEngine(manifest)

    # Collide wheel with HIDDEN link (hidden_guard at z=120 -> wheel at Z=70 puts center at z=120)
    rep_hidden = engine.check(solver.solve({"Z": 70.0}), ProcessIOState())
    assert rep_hidden.has_fatal_crash
    assert any(
        e.level == "CRITICAL" and {e.a, e.b} == {"wheel", "hidden_guard"}
        for e in rep_hidden.events
    )

    # Collide wheel with XRAY_GHOST link (xray_hood at z=160 -> wheel at Z=110 puts center at z=160)
    rep_xray = engine.check(solver.solve({"Z": 110.0}), ProcessIOState())
    assert rep_xray.has_fatal_crash
    assert any(
        e.level == "CRITICAL" and {e.a, e.b} == {"wheel", "xray_hood"}
        for e in rep_xray.events
    )


def test_probe_contact_when_armed_vs_unarmed() -> None:
    # Build small manifest where wheel can move along X to touch setter
    data = _grinder_collision_manifest().model_dump()
    data["joints"][0]["axis"] = [1.0, 0.0, 0.0]
    manifest = MachineManifest.model_validate(data)
    solver = KinematicTreeSolver(manifest)
    engine = CollisionEngine(manifest)

    # Setter at x=100, z=50; wheel at x=100, z=50 -> full overlap
    state = solver.solve({"Z": 100.0})

    # Armed -> GUARD_TRIP (NOT fatal crash)
    rep_armed = engine.check(state, ProcessIOState(armed_probes={"probe_1"}))
    assert rep_armed.has_guard_trip
    assert not rep_armed.has_fatal_crash
    assert any(e.level == "GUARD_TRIP" for e in rep_armed.events)

    # Unarmed -> CRITICAL crash
    rep_unarmed = engine.check(state, ProcessIOState(armed_probes=set()))
    assert rep_unarmed.has_fatal_crash
    assert any(e.level == "CRITICAL" for e in rep_unarmed.events)


def test_pressbrake_feature_flags_linear_stretch_skip_aopd_bending_and_skew() -> None:
    # 1. With LinearScale & AOPD enabled
    m_on = _pressbrake_collision_manifest(
        y_feedback_mode="WithLinearScale", aopd_installed=True
    )
    solver_on = KinematicTreeSolver(m_on)
    engine_on = CollisionEngine(m_on)

    # At Y1=Y2=0: ram is at y=100, overlapping E10_bellows (y=100) -> bellows MUST be skipped!
    rep_idle = engine_on.check(solver_on.solve({"Y1": 0.0, "Y2": 0.0}), ProcessIOState())
    assert not rep_idle.has_fatal_crash
    assert len(rep_idle.events) == 0

    # At Y1=Y2=100: ram at y=200 -> collides with E05_scale (LINEAR_SCALE_ENABLED -> ACTIVE -> CRITICAL!)
    rep_scale_hit = engine_on.check(solver_on.solve({"Y1": 100.0, "Y2": 100.0}), ProcessIOState())
    assert rep_scale_hit.has_fatal_crash
    assert any(
        e.level == "CRITICAL" and {e.a, e.b} == {"E09_ram", "E05_scale"}
        for e in rep_scale_hit.events
    )

    # At Y1=Y2=200: ram at y=300 -> overlaps E12_aopd
    # aopd_active=True -> GUARD_TRIP
    rep_aopd_trip = engine_on.check(
        solver_on.solve({"Y1": 200.0, "Y2": 200.0}),
        ProcessIOState(aopd_active=True),
    )
    assert rep_aopd_trip.has_guard_trip
    assert not rep_aopd_trip.has_fatal_crash
    assert any(e.level == "GUARD_TRIP" for e in rep_aopd_trip.events)

    # aopd_active=False (muted) -> ignored
    rep_aopd_muted = engine_on.check(
        solver_on.solve({"Y1": 200.0, "Y2": 200.0}),
        ProcessIOState(aopd_active=False),
    )
    assert not rep_aopd_muted.has_guard_trip
    assert not rep_aopd_muted.has_fatal_crash

    # At Y1=Y2=-50: ram at y=50 -> overlaps E22_sheet
    rep_bend = engine_on.check(
        solver_on.solve({"Y1": -50.0, "Y2": -50.0}),
        ProcessIOState(is_bending=True),
    )
    assert not rep_bend.has_fatal_crash
    assert any(e.level == "PROCESS" for e in rep_bend.events)

    rep_nobend = engine_on.check(
        solver_on.solve({"Y1": -50.0, "Y2": -50.0}),
        ProcessIOState(is_bending=False),
    )
    assert rep_nobend.has_fatal_crash

    # Skew ADVISORY (0.50 mm) and CRITICAL (1.20 mm -> SMC606_Y1_Y2_SKEW_FAULT)
    rep_skew_warn = engine_on.check(solver_on.solve({"Y1": 0.0, "Y2": 0.50}), ProcessIOState())
    assert not rep_skew_warn.has_fatal_crash
    assert any(e.level == "ADVISORY" for e in rep_skew_warn.events)

    rep_skew_trip = engine_on.check(solver_on.solve({"Y1": 0.0, "Y2": 1.20}), ProcessIOState())
    assert rep_skew_trip.has_fatal_crash
    assert any(
        e.level == "CRITICAL" and "SMC606_Y1_Y2_SKEW_FAULT" in e.message
        for e in rep_skew_trip.events
    )

    # 2. Feature flags disabled: WithoutLinearScaleServoOaOb & aopd_installed=False
    m_off = _pressbrake_collision_manifest(
        y_feedback_mode="WithoutLinearScaleServoOaOb", aopd_installed=False
    )
    solver_off = KinematicTreeSolver(m_off)
    engine_off = CollisionEngine(m_off)

    # Ram at y=200 (where disabled E05_scale would be) -> NO crash!
    rep_no_scale = engine_off.check(solver_off.solve({"Y1": 100.0, "Y2": 100.0}), ProcessIOState())
    assert not rep_no_scale.has_fatal_crash
    assert len(rep_no_scale.events) == 0

    # Ram at y=300 (where disabled E12_aopd would be) -> NO guard trip!
    rep_no_aopd = engine_off.check(
        solver_off.solve({"Y1": 200.0, "Y2": 200.0}),
        ProcessIOState(aopd_active=True),
    )
    assert not rep_no_aopd.has_guard_trip
    assert len(rep_no_aopd.events) == 0


def test_v11_canonical_pair_policies_spindle_probe_and_advisory() -> None:
    data = _grinder_collision_manifest().model_dump()
    data["schema_version"] = "1.1"
    data["collision_rules"]["default"] = "CRITICAL"
    data["collision_rules"]["pairs"] = [
        {"a": "wheel", "b": "WORKPIECE_STOCK", "policy": "PROCESS_WHEN_SPINDLE_ON"},
        {"a": "wheel", "b": "hidden_guard", "policy": "ADVISORY"},
        {"a": "wheel", "b": "xray_hood", "policy": "PROCESS_WHEN_PROBE_ARMED"},
    ]
    data["virtual_sensors"].append(
        {
            "id": "hood_probe",
            "type": "contact_probe",
            "sensor_link": "xray_hood",
            "target_group": "wheel",
            "plc_input": "IN21",
        }
    )
    manifest = MachineManifest.model_validate(data)
    solver = KinematicTreeSolver(manifest)
    engine = CollisionEngine(manifest)
    stock = build_link_solid(BoxGeometrySpec(type="box", size=(20.0, 20.0, 20.0)))
    engine.set_dynamic_solid("WORKPIECE_STOCK", stock, mount_name="workpiece")

    # PROCESS_WHEN_SPINDLE_ON
    rep_proc = engine.check(
        solver.solve({"Z": -25.0}), ProcessIOState(spindle_on=True, is_rapid=False)
    )
    assert not rep_proc.has_fatal_crash
    assert any(e.level == "PROCESS" for e in rep_proc.events)

    # ADVISORY direct overlap rule
    rep_adv = engine.check(solver.solve({"Z": 70.0}), ProcessIOState())
    assert not rep_adv.has_fatal_crash
    assert any(
        e.level == "ADVISORY" and {e.a, e.b} == {"wheel", "hidden_guard"}
        for e in rep_adv.events
    )

    # PROCESS_WHEN_PROBE_ARMED -> GUARD_TRIP when armed, CRITICAL when unarmed
    rep_probe = engine.check(
        solver.solve({"Z": 110.0}), ProcessIOState(armed_probes={"hood_probe"})
    )
    assert rep_probe.has_guard_trip
    assert not rep_probe.has_fatal_crash

    rep_probe_unarmed = engine.check(solver.solve({"Z": 110.0}), ProcessIOState())
    assert rep_probe_unarmed.has_fatal_crash
