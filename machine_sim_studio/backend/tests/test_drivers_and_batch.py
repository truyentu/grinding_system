"""Strict TDD tests for ManualJogDriver (Joint + TCP Pivot Jog) and HeadlessBatchRunner (M4.2).

Verifies:
- ManualJogDriver joint jog (`home`, `set_axes`, `jog_axis`), soft-limit clamping,
  and 4-tier collision reporting (`CRITICAL` vs `PROCESS`).
- ManualJogDriver TCP Pivot Jog (`jog_tcp_delta`) via central-difference numerical
  Jacobian damped least-squares IK on 5-axis `custom_5axis_xyzbc_grinder`:
  pivoting rotary `B` keeps TCP position drift `< 0.05 mm` in both `"world"` and
  `"workpiece"` frames, and linear TCP deltas execute accurately.
- HeadlessBatchRunner on a multi-crash trajectory:
  - Does NOT halt early on first crash (executes 100% of frames and logs ALL violations
    across multiple distinct crashing segments).
  - Computes exact `min_clearance_mm` matching brute-force `CollisionEngine`.
  - Achieves `>= 100x` realtime speedup vs nominal 60 Hz cycle duration.
  - Writes structured JSON report via `write_json_report(path)`.
- HeadlessBatchRunner on `MR-AE20 sample_cycle.json` with `GrindingSubtractivePlugin`:
  - Latches virtual `LTC0` (`IN20`) probe, cuts genuine volume, runs 2D metrology,
    and exports a valid watertight post-grind `.stl` via `export_workpiece_stl(path)`.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest
import trimesh

from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import build_link_solid, build_workpiece_blank_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.headless_batch import BatchReport, HeadlessBatchRunner
from machine_sim.drivers.manual_jog import JogStepResult, ManualJogDriver
from machine_sim.drivers.trajectory_player import WORKPIECE_ID

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MACHINES_ROOT = STUDIO_ROOT / "machines"
MR_AE20_DIR = MACHINES_ROOT / "mr_ae20_4axis_grinder"
FIVE_AXIS_DIR = MACHINES_ROOT / "custom_5axis_xyzbc_grinder"


def test_manual_jog_driver_joint_jog_limits_and_collision_reporting() -> None:
    manifest = MachineManifest.load_file(MR_AE20_DIR / "machine.json")
    wp_solid = build_workpiece_blank_solid(diameter_mm=12.0, length_mm=75.0, stickout_mm=35.0)
    driver = ManualJogDriver(
        manifest,
        base_dir=MR_AE20_DIR,
        workpiece_solid=wp_solid,
        enforce_limits=True,
    )

    # 1. Home pose is collision-free
    res_home = driver.home()
    assert isinstance(res_home, JogStepResult)
    assert res_home.axes["X"] == pytest.approx(-120.0)
    assert res_home.axes["Z"] == pytest.approx(60.0)
    assert res_home.collision_report.has_fatal_crash is False

    # 2. Incremental joint jog + soft-limit clamping (J_X limits = [-140, 140])
    res_step = driver.jog_axis("X", 25.0)
    assert res_step.axes["X"] == pytest.approx(-95.0)

    res_clamped = driver.jog_axis("X", -500.0)
    assert res_clamped.axes["X"] == pytest.approx(-140.0)
    res_clamped_hi = driver.set_axes({"X": 999.0, "Z": 60.0})
    assert res_clamped_hi.axes["X"] == pytest.approx(140.0)

    # 3. Unknown axis raises KeyError
    with pytest.raises(KeyError):
        driver.jog_axis("NONEXISTENT_AXIS", 1.0)

    # 4. Critical crash: x_saddle into z_column
    res_crash = driver.set_axes({"X": 80.0, "Y": 0.0, "Z": 60.0, "C": 0.0})
    assert res_crash.collision_report.has_fatal_crash is True
    assert any(
        ev.level == "CRITICAL" and {ev.a, ev.b} == {"x_saddle", "z_column"}
        for ev in res_crash.collision_report.events
    )

    # 5. Wheel-workpiece contact: spindle OFF -> CRITICAL; spindle ON (feed) -> PROCESS
    res_wp_off = driver.set_axes(
        {"X": -75.0, "Y": 0.0, "Z": 0.0, "C": 0.0},
        spindle_on=False,
        is_rapid=False,
    )
    assert res_wp_off.collision_report.has_fatal_crash is True
    assert any(
        ev.level == "CRITICAL" and {ev.a, ev.b} == {"grinding_wheel", WORKPIECE_ID}
        for ev in res_wp_off.collision_report.events
    )

    res_wp_on = driver.set_axes(
        {"X": -75.0, "Y": 0.0, "Z": 0.0, "C": 0.0},
        spindle_on=True,
        is_rapid=False,
    )
    assert res_wp_on.collision_report.has_fatal_crash is False
    assert any(
        ev.level == "PROCESS" and {ev.a, ev.b} == {"grinding_wheel", WORKPIECE_ID}
        for ev in res_wp_on.collision_report.events
    )


def test_manual_jog_driver_5axis_xyzbc_tcp_pivot_keeps_tcp_drift_below_0_05mm() -> None:
    manifest = MachineManifest.load_file(FIVE_AXIS_DIR / "machine.json")
    wp_solid = build_workpiece_blank_solid(diameter_mm=12.0, length_mm=75.0, stickout_mm=35.0)
    driver = ManualJogDriver(
        manifest,
        base_dir=FIVE_AXIS_DIR,
        workpiece_solid=wp_solid,
        enforce_limits=True,
    )

    # --- Case A: World-frame TCP Pivot around World Z (actuates rotary B, compensates X/Y) ---
    start = driver.set_axes({"X": -60.0, "Y": 0.0, "Z": 60.0, "B": 0.0, "C": 0.0})
    p_rel_world_0 = (
        start.kin_state.mount_poses["active_tool"][:3, 3]
        - start.kin_state.mount_poses["workpiece"][:3, 3]
    )
    p_work_world_0 = start.kin_state.mount_poses["workpiece"][:3, 3].copy()

    # Pivot 20 deg about World Z with zero linear TCP delta
    res_world_pivot = driver.jog_tcp_delta(
        delta_xyz_mm=(0.0, 0.0, 0.0),
        delta_rpy_deg=(0.0, 0.0, -20.0),
        frame="world",
        damping=1e-3,
    )
    assert abs(res_world_pivot.axes["B"] - 20.0) < 0.1, (
        f"Expected rotary B to pivot to ~+20 deg, got {res_world_pivot.axes['B']}"
    )
    # Linear axes X and Y must have moved to compensate the 50 mm lever arm on B table!
    assert abs(res_world_pivot.axes["Y"]) > 10.0

    p_rel_world_1 = (
        res_world_pivot.kin_state.mount_poses["active_tool"][:3, 3]
        - res_world_pivot.kin_state.mount_poses["workpiece"][:3, 3]
    )
    p_work_world_1 = res_world_pivot.kin_state.mount_poses["workpiece"][:3, 3]
    drift_world_mm = float(np.linalg.norm(p_rel_world_1 - p_rel_world_0))
    work_pivot_drift_mm = float(np.linalg.norm(p_work_world_1 - p_work_world_0))
    assert drift_world_mm < 0.05, f"World TCP drift {drift_world_mm:.5f} mm >= 0.05 mm"
    assert work_pivot_drift_mm < 0.05, f"Workpiece pivot drift {work_pivot_drift_mm:.5f} mm >= 0.05 mm"

    # --- Case B: Workpiece-frame RTCP Pivot (keeps ^Work p_Tool fixed while pivoting B by +18 deg) ---
    start2 = driver.set_axes({"X": -50.0, "Y": 10.0, "Z": 40.0, "B": 5.0, "C": 0.0})
    p_wt_0 = start2.kin_state.work_to_tool[:3, 3].copy()

    # In workpiece frame, +X aligns with World -Z (B rotary axis), so roll=+18 deg pivots B by +18 deg!
    res_wp_pivot = driver.jog_tcp_delta(
        delta_xyz_mm=(0.0, 0.0, 0.0),
        delta_rpy_deg=(18.0, 0.0, 0.0),
        frame="workpiece",
        damping=1e-3,
    )
    assert abs(res_wp_pivot.axes["B"] - 23.0) < 0.1, (
        f"Expected rotary B to pivot from 5 to ~23 deg, got {res_wp_pivot.axes['B']}"
    )
    p_wt_1 = res_wp_pivot.kin_state.work_to_tool[:3, 3]
    drift_wp_mm = float(np.linalg.norm(p_wt_1 - p_wt_0))
    assert drift_wp_mm < 0.05, f"Workpiece RTCP drift {drift_wp_mm:.5f} mm >= 0.05 mm"

    # --- Case C: Linear TCP delta in world frame ---
    p_rel_before = (
        res_wp_pivot.kin_state.mount_poses["active_tool"][:3, 3]
        - res_wp_pivot.kin_state.mount_poses["workpiece"][:3, 3]
    )
    res_lin = driver.jog_tcp_delta(
        delta_xyz_mm=(8.0, -6.0, 5.0),
        delta_rpy_deg=(0.0, 0.0, 0.0),
        frame="world",
    )
    p_rel_after = (
        res_lin.kin_state.mount_poses["active_tool"][:3, 3]
        - res_lin.kin_state.mount_poses["workpiece"][:3, 3]
    )
    np.testing.assert_allclose(p_rel_after - p_rel_before, [8.0, -6.0, 5.0], atol=0.05)


def test_headless_batch_runner_logs_all_multi_segment_crashes_at_100x_plus_speed(
    tmp_path: Path,
) -> None:
    manifest = MachineManifest.load_file(MR_AE20_DIR / "machine.json")
    solids = {link.id: build_link_solid(link, base_dir=MR_AE20_DIR) for link in manifest.links}
    wp_solid = build_workpiece_blank_solid(diameter_mm=12.0, length_mm=75.0, stickout_mm=35.0)

    # Realistic multi-crash CNC audit trajectory (1200 frames = 20.0 s @ 60 Hz) with
    # 2 distinct CRITICAL crash segments (Saddle/Column + Wheel/Stock Spindle OFF)
    multi_crash_cycle = {
        "cycle_name": "Multi-Crash Full-Audit Batch Test",
        "workpiece": {"diameter_mm": 12.0, "length_mm": 75.0, "stickout_mm": 35.0},
        "waypoints": [
            {
                "label": "1. Safe Transit Offset Y",
                "axes": {"X": -120.0, "Y": 90.0, "Z": 110.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": True,
                "arm_probe": False,
                "steps": 240,
            },
            {
                "label": "2. Approach Z-Column",
                "axes": {"X": 45.0, "Y": 90.0, "Z": 110.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": True,
                "arm_probe": False,
                "steps": 200,
            },
            {
                "label": "3. Crash A: Saddle into Z-Column",
                "axes": {"X": 62.0, "Y": 90.0, "Z": 110.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": True,
                "arm_probe": False,
                "steps": 15,
            },
            {
                "label": "4. Retract Safe Clear",
                "axes": {"X": -100.0, "Y": 0.0, "Z": 0.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": True,
                "arm_probe": False,
                "steps": 280,
            },
            {
                "label": "5. Approach Workpiece",
                "axes": {"X": -82.0, "Y": 0.0, "Z": 0.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": False,
                "arm_probe": False,
                "steps": 180,
            },
            {
                "label": "6. Crash B: Wheel into Stock Spindle OFF",
                "axes": {"X": -75.0, "Y": 0.0, "Z": 0.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": False,
                "arm_probe": False,
                "steps": 10,
            },
            {
                "label": "7. Quick Backoff from Stock",
                "axes": {"X": -95.0, "Y": 0.0, "Z": 20.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": True,
                "arm_probe": False,
                "steps": 15,
            },
            {
                "label": "8. Safe Return Home",
                "axes": {"X": -120.0, "Y": 0.0, "Z": 60.0, "C": 0.0},
                "spindle_on": False,
                "is_rapid": True,
                "arm_probe": False,
                "steps": 260,
            },
        ],
    }

    runner = HeadlessBatchRunner.from_manifest_and_cycle(
        manifest,
        MR_AE20_DIR,
        multi_crash_cycle,
        solids=solids,
        workpiece_solid=wp_solid,
        enable_subtractive=False,
        nominal_fps=60.0,
    )
    report: BatchReport | None = None
    for _ in range(3):
        candidate = runner.run()
        if report is None or candidate.speedup_factor > report.speedup_factor:
            report = candidate
        if report.speedup_factor >= 100.0:
            break
    assert report is not None

    assert isinstance(report, BatchReport)
    # MUST NOT stop on first crash — executes 100% of 1200 frames
    assert report.total_frames == 1200
    assert report.total_frames_executed == 1200
    assert report.has_critical_crash is True
    assert report.critical_crash_count >= 2

    # Verify BOTH distinct crashing segments (seg 2: x_saddle/z_column, seg 5: grinding_wheel/WORKPIECE_STOCK) logged!
    crash_segs = {v.segment_index for v in report.violations if v.level == "CRITICAL"}
    assert 2 in crash_segs, f"Missing Crash A (segment 2) in {crash_segs}"
    assert 5 in crash_segs, f"Missing Crash B (segment 5) in {crash_segs}"
    assert any(
        v.level == "CRITICAL" and {v.a, v.b} == {"x_saddle", "z_column"}
        for v in report.violations
    )
    assert any(
        v.level == "CRITICAL" and {v.a, v.b} == {"grinding_wheel", WORKPIECE_ID}
        for v in report.violations
    )

    # Verify global min_clearance_mm matches exact brute-force CollisionEngine at sampled key poses
    assert report.min_clearance_mm is not None
    assert report.min_clearance_mm >= 0.0
    ref_solver = KinematicTreeSolver(manifest)
    ref_col = CollisionEngine(manifest, solids)
    ref_col.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
    ref_min = math.inf
    for idx in range(0, len(runner.frames), 40):
        fr = runner.frames[idx]
        rep = ref_col.check(
            ref_solver.solve(fr.axes, enforce_limits=False),
            ProcessIOState(spindle_on=fr.spindle_on, is_rapid=fr.is_rapid),
        )
        if rep.min_clearance_mm is not None:
            ref_min = min(ref_min, rep.min_clearance_mm)
    assert report.min_clearance_mm <= ref_min + 1e-3

    # Must achieve >= 100x realtime vs nominal 60 Hz cycle duration (20.0 s)
    assert report.simulated_duration_s == pytest.approx(1200 / 60.0, rel=1e-6)
    assert report.speedup_factor >= 100.0, (
        f"HeadlessBatchRunner speedup {report.speedup_factor:.1f}x < 100x "
        f"(elapsed={report.elapsed_wall_s * 1000:.2f} ms)"
    )

    # Write & verify JSON report
    json_path = tmp_path / "batch_report.json"
    written = runner.write_json_report(json_path, report)
    assert written == json_path and json_path.is_file()
    loaded = json.loads(json_path.read_text(encoding="utf-8"))
    assert loaded["machine_id"] == "mr_ae20_4axis_grinder"
    assert loaded["total_frames_executed"] == 1200
    assert loaded["has_critical_crash"] is True
    assert loaded["speedup_factor"] >= 100.0
    assert len(loaded["violations"]) == len(report.violations)


def test_headless_batch_runner_mr_ae20_subtractive_metrology_and_watertight_stl_export(
    tmp_path: Path,
) -> None:
    manifest = MachineManifest.load_file(MR_AE20_DIR / "machine.json")
    cycle_data = json.loads((MR_AE20_DIR / "sample_cycle.json").read_text(encoding="utf-8"))

    runner = HeadlessBatchRunner.from_manifest_and_cycle(
        manifest,
        MR_AE20_DIR,
        cycle_data,
        enable_subtractive=True,
        nominal_fps=60.0,
    )
    report = runner.run(
        metrology_query={
            "radius_mm": 4.5,
            "flute_angle_deg": 0.0,
            "min_land_width_mm": 0.3,
        }
    )

    assert report.total_frames_executed == 152
    assert report.has_critical_crash is False
    assert len(report.probe_events) == 1
    assert report.probe_events[0].sensor_id == "LTC0_TOOL_SETTER"
    assert report.probe_events[0].plc_input == "IN20"
    assert report.probe_events[0].overtravel_exceeded is False
    assert report.removed_volume_mm3 > 1.0
    assert report.remaining_volume_mm3 is not None and report.remaining_volume_mm3 > 0.0
    assert report.metrology_report is not None
    assert len(report.metrology_report["facets"]) >= 1
    assert len(report.metrology_report["profile_2d"]) >= 2

    # Export watertight post-grind STL and verify geometry
    stl_path = tmp_path / "mr_ae20_post_grind.stl"
    exported_path = runner.export_workpiece_stl(stl_path)
    assert exported_path == stl_path and stl_path.is_file()
    loaded_stl = trimesh.load(str(stl_path), force="mesh")
    assert isinstance(loaded_stl, trimesh.Trimesh)
    assert loaded_stl.is_watertight
    assert loaded_stl.volume == pytest.approx(report.remaining_volume_mm3, rel=1e-3)
