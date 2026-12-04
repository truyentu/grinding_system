"""TDD tests for v1.1 grinder machine packages and TrajectoryPlayer (Milestone M2)."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import numpy as np
import pytest

from machine_sim.core.collision_engine import CollisionEngine
from machine_sim.core.geometry_builder import build_link_solid, export_solid_to_glb
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.trajectory_player import (
    WORKPIECE_ID,
    FrameRecord,
    RunSummary,
    TrajectoryPlayer,
)

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MACHINES_ROOT = STUDIO_ROOT / "machines"


def test_both_4axis_and_5axis_manifests_validate_v11_and_build_clean_glbs() -> None:
    expected_axes = {
        "mr_ae20_4axis_grinder": {"X", "Y", "Z", "C"},
        "custom_5axis_xyzbc_grinder": {"X", "Y", "Z", "B", "C"},
    }
    for folder, axes_set in expected_axes.items():
        m_dir = MACHINES_ROOT / folder
        manifest = MachineManifest.load_file(m_dir / "machine.json")
        assert manifest.schema_version == "1.1"
        assert manifest.world_up == "+Z"
        assert manifest.machine_category == "grinder"
        assert set(manifest.axis_mapping.keys()) == axes_set

        solids = {}
        for link in manifest.links:
            assert link.visibility_group is not None, f"{folder}.{link.id} missing visibility_group"
            solid = build_link_solid(link, base_dir=m_dir)
            assert solid.is_watertight, f"{folder}.{link.id} is not watertight"
            assert solid.volume_mm3 > 0.0
            glb = export_solid_to_glb(solid)
            assert glb[:4] == b"glTF"
            assert len(glb) > 100
            solids[link.id] = solid

        hood = manifest.get_link("splash_hood")
        assert hood.visibility_group == "SHELL_HOOD"
        assert hood.default_visibility == "XRAY_GHOST"
        assert hood.xray_alpha == pytest.approx(0.18)

        # Shell Visibility Safety Invariant: XRAY_GHOST splash_hood stays active in CollisionEngine
        col = CollisionEngine(manifest, solids)
        assert "splash_hood" in col.active_link_ids


def test_mr_ae20_sample_cycle_latches_probe_sub_0_1_um_freezes_and_grinds_without_crash() -> None:
    m_dir = MACHINES_ROOT / "mr_ae20_4axis_grinder"
    manifest = MachineManifest.load_file(m_dir / "machine.json")
    cycle_data = json.loads((m_dir / "sample_cycle.json").read_text(encoding="utf-8"))
    assert len(cycle_data["waypoints"]) == 10

    player = TrajectoryPlayer.from_manifest_and_cycle(manifest, m_dir, cycle_data)
    summary = player.run_all(stop_on_crash=True)

    assert isinstance(summary, RunSummary)
    assert summary.crashed is False
    assert summary.crash_frame_index is None
    assert summary.total_frames_executed == len(player.frames)

    # 1. Exact hardware-faithful probe latch on Waypoint 3 (LTC0_TOOL_SETTER / IN20)
    assert len(summary.probe_events) == 1
    ev = summary.probe_events[0]
    assert ev.sensor_id == "LTC0_TOOL_SETTER"
    assert ev.plc_input == "IN20"
    assert ev.level == "GUARD_TRIP"
    assert ev.overtravel_exceeded is False
    assert ev.fault_code is None
    assert ev.bisection_iterations >= 12

    # Verify < 0.1 um (< 1e-4 mm) latch precision directly against exact manifold3d contact boundary
    setter_solid = player.solids["tool_setter"]
    wp_solid = player.workpiece_solid
    assert wp_solid is not None

    q_before = dict(ev.latched_axes)
    q_before["X"] -= 1e-4
    q_after = dict(ev.latched_axes)
    q_after["X"] += 1e-4

    st_before = player.solver.solve(q_before)
    st_after = player.solver.solve(q_after)

    inter_before = setter_solid.manifold.transform(
        st_before.link_poses["tool_setter"][:3, :]
    ) ^ wp_solid.manifold.transform(st_before.mount_poses["workpiece"][:3, :])
    inter_after = setter_solid.manifold.transform(
        st_after.link_poses["tool_setter"][:3, :]
    ) ^ wp_solid.manifold.transform(st_after.mount_poses["workpiece"][:3, :])

    assert inter_before.is_empty() or float(inter_before.volume()) == 0.0, (
        "Latched X* - 0.1 um must be strictly separated from tool_setter"
    )
    assert (not inter_after.is_empty()) and float(inter_after.volume()) > 0.0, (
        "Latched X* + 0.1 um must strictly contact tool_setter"
    )

    # Verify Input-Stop froze remaining frames of Waypoint 3 (segment_index == 2) at q(t*)
    wp3_frames = [f for f in player.frames if f.segment_index == 2]
    trig_positions = [idx for idx, f in enumerate(wp3_frames) if f.probe_event is not None]
    assert len(trig_positions) == 1
    trig_local = trig_positions[0]
    assert trig_local < len(wp3_frames) - 1, "Expected remaining frames in Waypoint 3 after latch"
    for frozen_frame in wp3_frames[trig_local:]:
        for axis_name, val in ev.latched_axes.items():
            assert frozen_frame.axes[axis_name] == pytest.approx(val, abs=1e-12)
    for post_frame in wp3_frames[trig_local + 1 :]:
        assert post_frame.arm_probe is False

    # 2. Genuine PROCESS wheel-workpiece contact on BOTH Flute 1 (wp 6 -> seg 5) and Flute 2 (wp 9 -> seg 8)
    assert summary.process_contact_frames > 0
    flute1_process = [
        f
        for f in player.frames
        if f.segment_index == 5
        and f.collision_report is not None
        and any(
            e.level == "PROCESS" and {e.a, e.b} == {"grinding_wheel", WORKPIECE_ID}
            for e in f.collision_report.events
        )
    ]
    flute2_process = [
        f
        for f in player.frames
        if f.segment_index == 8
        and f.collision_report is not None
        and any(
            e.level == "PROCESS" and {e.a, e.b} == {"grinding_wheel", WORKPIECE_ID}
            for e in f.collision_report.events
        )
    ]
    assert len(flute1_process) > 0, "Waypoint 6 (Flute 1) must produce genuine PROCESS contact"
    assert len(flute2_process) > 0, "Waypoint 9 (Flute 2) must produce genuine PROCESS contact"


def test_mr_ae20_spindle_off_during_grinding_pass_halts_on_critical_crash() -> None:
    m_dir = MACHINES_ROOT / "mr_ae20_4axis_grinder"
    manifest = MachineManifest.load_file(m_dir / "machine.json")
    cycle_data = copy.deepcopy(json.loads((m_dir / "sample_cycle.json").read_text(encoding="utf-8")))

    # Mutate Flute 1 End-Face Pass (waypoint index 5) to spindle_on = False
    cycle_data["waypoints"][5]["spindle_on"] = False

    player = TrajectoryPlayer.from_manifest_and_cycle(manifest, m_dir, cycle_data)
    summary = player.run_all(stop_on_crash=True)

    assert summary.crashed is True
    assert summary.crash_frame_index is not None
    assert summary.total_frames_executed == summary.crash_frame_index + 1
    assert summary.total_frames_executed < len(player.frames)

    crash_frame = player.frames[summary.crash_frame_index]
    assert crash_frame.segment_index == 5
    assert crash_frame.collision_report is not None
    assert crash_frame.collision_report.has_fatal_crash is True
    assert any(
        e.level == "CRITICAL" and {e.a, e.b} == {"grinding_wheel", WORKPIECE_ID}
        for e in crash_frame.collision_report.events
    )


def test_player_reset_and_rewind_rearms_probe_deterministically() -> None:
    m_dir = MACHINES_ROOT / "mr_ae20_4axis_grinder"
    manifest = MachineManifest.load_file(m_dir / "machine.json")
    cycle_data = json.loads((m_dir / "sample_cycle.json").read_text(encoding="utf-8"))

    player = TrajectoryPlayer.from_manifest_and_cycle(manifest, m_dir, cycle_data)
    first = player.run_all(stop_on_crash=True)
    assert len(first.probe_events) == 1
    x_first = first.probe_events[0].latched_axes["X"]

    # Explicit reset clears latch and restores arm_probe on Waypoint 3
    player.reset()
    assert player.last_latch is None
    assert player.cursor == 0
    assert all(f.arm_probe is True for f in player.frames if f.segment_index == 2)

    second = player.run_all(stop_on_crash=True)
    assert second.crashed is False
    assert len(second.probe_events) == 1
    assert second.probe_events[0].latched_axes["X"] == pytest.approx(x_first, abs=1e-12)
    assert second.process_contact_frames == first.process_contact_frames

    # Seeking back to frame 0 before trigger re-arms probe segment automatically
    rec0 = player.evaluate_frame(0)
    assert isinstance(rec0, FrameRecord)
    assert player.last_latch is None
    assert all(f.arm_probe is True for f in player.frames if f.segment_index == 2)


def test_5axis_xyzbc_b_axis_updates_work_to_tool_and_runs_with_zero_core_edits() -> None:
    m_dir = MACHINES_ROOT / "custom_5axis_xyzbc_grinder"
    manifest = MachineManifest.load_file(m_dir / "machine.json")

    j_b = manifest.get_joint("J_B")
    assert j_b.type == "revolute"
    assert j_b.child == "b_rotary_table"
    assert j_b.limits == (-120.0, 120.0)

    solver = KinematicTreeSolver(manifest)
    st_b0 = solver.solve({"X": -60.0, "Y": 0.0, "Z": 60.0, "B": 0.0, "C": 0.0})
    st_b45 = solver.solve({"X": -60.0, "Y": 0.0, "Z": 60.0, "B": 45.0, "C": 0.0})
    st_bm30 = solver.solve({"X": -60.0, "Y": 0.0, "Z": 60.0, "B": -30.0, "C": 0.0})

    assert not np.allclose(st_b0.work_to_tool, st_b45.work_to_tool, atol=1e-3)
    assert not np.allclose(st_b0.work_to_tool, st_bm30.work_to_tool, atol=1e-3)
    # Rotating B by +45 deg around +Z rotates workpiece relative to tool by 45 deg
    rel_rot = st_b0.work_to_tool[:3, :3].T @ st_b45.work_to_tool[:3, :3]
    trace_val = float(np.trace(rel_rot))
    angle_deg = float(np.degrees(np.arccos(np.clip((trace_val - 1.0) * 0.5, -1.0, 1.0))))
    assert angle_deg == pytest.approx(45.0, abs=1e-4)

    # Run a clean 5-axis B+C articulated cycle through TrajectoryPlayer
    cycle_5axis = {
        "cycle_name": "5-Axis XYZBC Helical Relief Demo",
        "workpiece": {"diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0},
        "waypoints": [
            {
                "label": "1. Home Safe",
                "axes": {"X": -60.0, "Y": 0.0, "Z": 60.0, "B": 0.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": True,
                "arm_probe": False,
                "steps": 6,
            },
            {
                "label": "2. Swivel B +35 deg & Index C 45 deg",
                "axes": {"X": -60.0, "Y": 10.0, "Z": 40.0, "B": 35.0, "C": 45.0},
                "spindle_on": True,
                "is_rapid": False,
                "arm_probe": False,
                "steps": 8,
            },
            {
                "label": "3. Swivel B -35 deg & Return",
                "axes": {"X": -60.0, "Y": 0.0, "Z": 60.0, "B": -35.0, "C": 90.0},
                "spindle_on": False,
                "is_rapid": True,
                "arm_probe": False,
                "steps": 8,
            },
        ],
    }
    player = TrajectoryPlayer.from_manifest_and_cycle(manifest, m_dir, cycle_5axis)
    summary = player.run_all(stop_on_crash=True)
    assert summary.crashed is False
    assert summary.total_frames_executed == len(player.frames)
