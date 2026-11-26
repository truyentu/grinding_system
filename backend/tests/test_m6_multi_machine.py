"""Comprehensive TDD test suite for M6 Multi-Machine Expansion:
- Fiber Laser Tube (`laser_tube` + `LaserTubePlugin`)
- 5-DOF 3P2R Arc Welding Robot (`welder_3p2r` + `ArcWelding3P2RPlugin`)
- 5-DOF 3P2R Spray Painting Robot (`painter_3p2r` + `SprayPainting3P2RPlugin`)

Verifies all M6 Exit Gate Criteria on the UNMODIFIED M1 Headless Core.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, List

import numpy as np
import pytest

from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.geometry_builder import build_link_solid, export_solid_to_glb
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.trajectory_player import TrajectoryPlayer, home_axes_for_manifest
from machine_sim.plugins.arc_welding_3p2r import (
    ArcWelding3P2RPlugin,
    Robot3P2RCalib,
    calc_trapezoidal_weave,
    fk_3p2r,
    ik_3p2r,
)
from machine_sim.plugins.base_plugin import IProcessPlugin, decode_workpiece_mesh_binary
from machine_sim.plugins.laser_tube import LaserTubePlugin
from machine_sim.plugins.spray_painting_3p2r import (
    SprayPainting3P2RPlugin,
    compress_trajectory_rdp_iterative,
    smooth_zero_phase_binomial,
)

STUDIO_ROOT = Path(__file__).resolve().parents[2]
MACHINES_DIR = STUDIO_ROOT / "machines"
MANIFEST_SCHEMA_PATH = STUDIO_ROOT / "docs" / "contracts" / "machine-manifest.v1.1.schema.json"


def _make_pose(pos: tuple[float, float, float], rot: np.ndarray | None = None) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    if rot is not None:
        mat[:3, :3] = rot
    mat[:3, 3] = np.asarray(pos, dtype=np.float64)
    return mat


def _expand_waypoint_process_io(cycle_data: Dict[str, Any]) -> List[Dict[str, Any]]:
    expanded: List[Dict[str, Any]] = []
    for wp in cycle_data.get("waypoints", ()):
        steps = max(1, int(wp.get("steps", 10)))
        pio = dict(wp.get("process_io", {}))
        if "dt_s" in wp and "dt_s" not in pio:
            pio["dt_s"] = float(wp["dt_s"])
        for _ in range(steps):
            expanded.append(dict(pio))
    return expanded


# ---------------------------------------------------------------------------
# 1. Machine Package Manifests, Schema Parity, Watertight GLBs & Zero-Crash Home
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("machine_id", "expected_category", "expected_axes", "required_links"),
    [
        (
            "laser_tube",
            "laser_tube",
            {"X", "Y", "Z", "A1", "U"},
            {
                "laser_bed",
                "laser_safety_enclosure",
                "x_gantry",
                "z_cutting_head",
                "laser_nozzle",
                "y_feed_carriage",
                "chuck_a1_spindle",
                "chuck_a2_front",
                "u_support_rest",
            },
        ),
        (
            "welder_3p2r",
            "welder_3p2r",
            {"X", "Y", "Z", "R", "T", "P1"},
            {"weld_torch", "positioner_table"},
        ),
        (
            "painter_3p2r",
            "painter_3p2r",
            {"X", "Y", "Z", "R", "T", "P1"},
            {"booth_frame", "booth_glass_hood", "spray_gun"},
        ),
    ],
)
def test_m6_manifests_validate_and_export_watertight_glbs(
    machine_id: str,
    expected_category: str,
    expected_axes: set[str],
    required_links: set[str],
) -> None:
    m_dir = MACHINES_DIR / machine_id
    manifest_path = m_dir / "machine.json"
    cycle_path = m_dir / "sample_cycle.json"
    assert manifest_path.is_file(), f"Missing {manifest_path}"
    assert cycle_path.is_file(), f"Missing {cycle_path}"

    raw_manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    schema = json.loads(MANIFEST_SCHEMA_PATH.read_text(encoding="utf-8"))
    assert raw_manifest["schema_version"] in schema["properties"]["schema_version"]["enum"]
    assert raw_manifest["machine_category"] in schema["properties"]["machine_category"]["enum"]
    assert raw_manifest["world_up"] in schema["properties"]["world_up"]["enum"]

    manifest = MachineManifest.load_file(manifest_path)
    assert manifest.machine_id == machine_id
    assert manifest.machine_category == expected_category
    assert manifest.world_up == "+Z"
    assert expected_axes.issubset(set(manifest.axis_mapping.keys()))

    link_ids = {link.id for link in manifest.links}
    assert required_links.issubset(link_ids)
    assert "workpiece" in manifest.mounts
    assert "tool" in manifest.mounts
    assert "active_tool" in manifest.mounts

    solids = {}
    for link in manifest.links:
        solid = build_link_solid(link, base_dir=m_dir)
        assert solid.is_watertight, f"Link '{link.id}' on '{machine_id}' is not watertight"
        assert solid.volume_mm3 > 0.0
        glb = export_solid_to_glb(solid)
        assert glb[:4] == b"glTF"
        solids[link.id] = solid

    # Verify translucent XRAY_GHOST hoods where required
    if machine_id == "laser_tube":
        hood = manifest.get_link("laser_safety_enclosure")
        assert hood.visibility_group == "SHELL_HOOD"
        assert hood.default_visibility == "XRAY_GHOST"
        assert hood.xray_alpha == pytest.approx(0.18, abs=1e-6)
        sensor_map = {s.id: s for s in manifest.virtual_sensors}
        assert "capacitive_height_sensor" in sensor_map
        assert sensor_map["capacitive_height_sensor"].type == "capacitive_height"
        assert sensor_map["capacitive_height_sensor"].plc_input == "ENC5"
        assert "tip_touch_latch" in sensor_map
        assert sensor_map["tip_touch_latch"].type == "contact_probe"
        assert sensor_map["tip_touch_latch"].plc_input == "IN20"
    elif machine_id == "welder_3p2r":
        sensor_map = {s.id: s for s in manifest.virtual_sensors}
        assert "wire_touch_sensor" in sensor_map
        assert sensor_map["wire_touch_sensor"].type == "contact_probe"
        assert sensor_map["wire_touch_sensor"].plc_input == "IN20"
        assert sensor_map["wire_touch_sensor"].overtravel_limit_mm == pytest.approx(2.0, abs=1e-6)
    elif machine_id == "painter_3p2r":
        hood = manifest.get_link("booth_glass_hood")
        assert hood.visibility_group == "SHELL_HOOD"
        assert hood.default_visibility == "XRAY_GHOST"
        assert hood.xray_alpha == pytest.approx(0.18, abs=1e-6)

    # Zero collisions at home pose on unmodified Headless Core!
    solver = KinematicTreeSolver(manifest)
    collision = CollisionEngine(manifest, solids)
    home_axes = home_axes_for_manifest(manifest)
    kin = solver.solve(home_axes, enforce_limits=True)
    report = collision.check(kin, ProcessIOState())
    assert report.has_fatal_crash is False, (
        f"Unexpected home collision on {machine_id}: {report.events}"
    )


# ---------------------------------------------------------------------------
# 2. Fiber Laser Tube Tests (Core Mimic + Plugin)
# ---------------------------------------------------------------------------


def test_laser_tube_a2_mimics_a1_1_to_1_in_unmodified_core() -> None:
    manifest = MachineManifest.load_file(MACHINES_DIR / "laser_tube" / "machine.json")
    j_a2 = manifest.get_joint("J_A2")
    assert j_a2.mimic is not None
    assert j_a2.mimic.joint == "J_A1"
    assert j_a2.mimic.multiplier == pytest.approx(1.0)
    assert j_a2.mimic.offset == pytest.approx(0.0)

    solver = KinematicTreeSolver(manifest)
    for angle_deg in (0.0, 45.0, 90.0, 450.0, -180.0):
        state = solver.solve({"A1": angle_deg}, enforce_limits=True)
        assert state.joint_values["J_A1"] == pytest.approx(angle_deg, abs=1e-9)
        assert state.joint_values["J_A2"] == pytest.approx(angle_deg, abs=1e-9)
        r_a1 = state.link_poses["chuck_a1_spindle"][:3, :3]
        r_a2 = state.link_poses["chuck_a2_front"][:3, :3]
        assert np.allclose(r_a1, r_a2, atol=1e-9)


def test_laser_tube_capacitive_enc5_1um_freeze_z_and_tip_crash() -> None:
    plugin = LaserTubePlugin()
    assert isinstance(plugin, IProcessPlugin)
    plugin.initialize_workpiece(
        {
            "profile": "rect",
            "width_mm": 60.0,
            "height_mm": 60.0,
            "wall_thickness_mm": 3.0,
            "length_mm": 400.0,
            "corner_radius_mm": 6.0,
        }
    )

    # Top face of 60x60 tube sits at z_local = +30.0 mm
    t1 = _make_pose((0.0, 200.0, 31.2344))
    out1 = plugin.step_process(t1, t1, {"laser_on": False, "freeze_z": False})
    assert out1.modified is False
    ov1 = plugin.last_overlay["laser_tube"]
    assert ov1["enc5_counts"] == 1234
    assert ov1["capacitive_height_mm"] == pytest.approx(1.234, abs=1e-9)
    assert ov1["tip_crash"] is False

    # Freeze Z holds last valid ENC5 value even as nozzle rises to +45 mm
    t2 = _make_pose((0.0, 200.0, 45.0))
    plugin.step_process(t1, t2, {"laser_on": False, "freeze_z": True})
    ov2 = plugin.last_overlay["laser_tube"]
    assert ov2["freeze_z"] is True
    assert ov2["enc5_counts"] == 1234
    assert ov2["capacitive_height_mm"] == pytest.approx(1.234, abs=1e-9)
    assert ov2["tip_crash"] is False

    # Tip Crash Trip when standoff < 0.25 mm (e.g. z = 30.18 -> 0.180 mm)
    t_crash = _make_pose((0.0, 200.0, 30.18))
    plugin.step_process(t2, t_crash, {"laser_on": True, "piercing": True, "freeze_z": False})
    ov_crash = plugin.last_overlay["laser_tube"]
    assert ov_crash["tip_crash"] is True
    assert ov_crash["beam_active"] is False
    assert ov_crash["enc5_counts"] == 180
    assert any(
        ev["level"] == "CRITICAL" and "TIP_CRASH_TRIP" in ev["message"]
        for ev in plugin.last_events
    )

    # Also verify round hollow tube support (OD=60 -> top surface at z = +30.0)
    round_plugin = LaserTubePlugin()
    round_plugin.initialize_workpiece(
        {
            "profile": "round",
            "outer_diameter_mm": 60.0,
            "wall_thickness_mm": 2.5,
            "length_mm": 300.0,
        }
    )
    t_r = _make_pose((0.0, 150.0, 31.0))
    round_plugin.step_process(t_r, t_r, {"laser_on": False})
    assert round_plugin.last_overlay["laser_tube"]["enc5_counts"] == pytest.approx(1000, abs=2)


def test_laser_tube_zero_speed_gate_kerf_subtraction_and_binary_0x01() -> None:
    plugin = LaserTubePlugin()
    plugin.initialize_workpiece(
        {
            "profile": "rect",
            "width_mm": 60.0,
            "height_mm": 60.0,
            "wall_thickness_mm": 3.0,
            "length_mm": 400.0,
            "corner_radius_mm": 5.0,
        }
    )
    vol_initial = plugin.remaining_volume_mm3
    assert vol_initial > 100000.0

    # Zero-Speed Laser Gate: laser_on=True, piercing=False, v_tcp=0 -> beam suppressed!
    p0 = _make_pose((0.0, 150.0, 31.0))
    out_zero = plugin.step_process(
        p0, p0, {"laser_on": True, "piercing": False, "gas_ok": True, "power_pct": 80.0, "dt_s": 0.05}
    )
    assert out_zero.modified is False
    assert plugin.last_overlay["laser_tube"]["beam_active"] is False

    # Gas pressure NOT OK -> suppressed even while moving
    p1 = _make_pose((0.0, 170.0, 31.0))
    out_nogas = plugin.step_process(
        p0, p1, {"laser_on": True, "piercing": False, "gas_ok": False, "power_pct": 80.0, "dt_s": 0.2}
    )
    assert out_nogas.modified is False
    assert plugin.last_overlay["laser_tube"]["beam_active"] is False

    # Active cutting move along +Y (20 mm in 0.2 s -> 100 mm/s) cuts front wall cleanly
    out_cut = plugin.step_process(
        p0,
        p1,
        {
            "laser_on": True,
            "piercing": False,
            "gas_ok": True,
            "power_pct": 75.0,
            "kerf_width_mm": 0.4,
            "dt_s": 0.2,
        },
    )
    assert out_cut.modified is True
    assert out_cut.removed_volume_mm3 > 10.0  # ~20 * 0.4 * 3.0 = 24 mm^3
    assert out_cut.removed_volume_mm3 < 40.0  # front wall only — did NOT slice far wall!
    assert plugin.remaining_volume_mm3 < vol_initial
    assert plugin.mesh_version >= 1
    assert plugin.last_overlay["laser_tube"]["beam_active"] is True

    # Binary 0x01 mesh encodes and decodes cleanly
    raw_bin = plugin.get_mesh_binary()
    decoded = decode_workpiece_mesh_binary(raw_bin)
    assert decoded.vertices.shape[0] > 0
    assert decoded.indices.shape[0] > 0
    assert decoded.indices.shape[0] % 3 == 0


def test_laser_tube_opposite_wall_perforation_and_chuck_sync_error() -> None:
    plugin = LaserTubePlugin()
    plugin.initialize_workpiece(
        {
            "profile": "rect",
            "width_mm": 60.0,
            "height_mm": 60.0,
            "wall_thickness_mm": 3.0,
            "length_mm": 400.0,
            "corner_radius_mm": 5.0,
        }
    )

    p0 = _make_pose((0.0, 180.0, 31.0))
    p1 = _make_pose((0.0, 195.0, 31.0))

    # High power (90%) -> ADVISORY opposite-wall perforation warning with far-wall coordinates
    plugin.step_process(
        p0,
        p1,
        {"laser_on": True, "piercing": False, "gas_ok": True, "power_pct": 90.0, "dt_s": 0.2},
    )
    ov = plugin.last_overlay["laser_tube"]
    assert ov["opposite_wall_perforation"] is True
    assert ov["opposite_wall_hit_world"] is not None
    assert ov["opposite_wall_hit_world"][2] == pytest.approx(-27.0, abs=0.2)
    assert any(
        ev["level"] == "ADVISORY" and "OPPOSITE_WALL_PERFORATION" in ev["message"]
        for ev in plugin.last_events
    )

    # Extreme overpower (98%) -> CRITICAL opposite-wall perforation
    p2 = _make_pose((0.0, 210.0, 31.0))
    plugin.step_process(
        p1,
        p2,
        {"laser_on": True, "piercing": False, "gas_ok": True, "power_pct": 98.0, "dt_s": 0.2},
    )
    assert any(
        ev["level"] == "CRITICAL" and "OPPOSITE_WALL_PERFORATION" in ev["message"]
        for ev in plugin.last_events
    )

    # Chuck sync monitoring: <= 0.3 deg OK, > 0.3 deg -> CRITICAL CHUCK_SYNC_ERROR
    err_ok, ev_ok = plugin.check_chuck_sync(90.0, 90.2)
    assert err_ok == pytest.approx(0.2, abs=1e-9)
    assert ev_ok is None

    err_bad, ev_bad = plugin.check_chuck_sync(90.0, 90.45)
    assert err_bad == pytest.approx(0.45, abs=1e-9)
    assert ev_bad is not None
    assert ev_bad["level"] == "CRITICAL"
    assert "CHUCK_SYNC_ERROR" in ev_bad["message"]


def test_laser_tube_sample_cycle_runs_cleanly() -> None:
    m_dir = MACHINES_DIR / "laser_tube"
    manifest = MachineManifest.load_file(m_dir / "machine.json")
    cycle = json.loads((m_dir / "sample_cycle.json").read_text(encoding="utf-8"))

    plugin = LaserTubePlugin()
    plugin.initialize_workpiece(cycle["workpiece"])
    player = TrajectoryPlayer.from_manifest_and_cycle(
        manifest, m_dir, cycle, workpiece_solid=plugin.get_link_solid()
    )
    frame_ios = _expand_waypoint_process_io(cycle)
    assert len(frame_ios) == len(player.frames)

    t_prev = player.solver.solve(home_axes_for_manifest(manifest)).work_to_tool
    saw_freeze = False
    for idx in range(len(player.frames)):
        rec = player.evaluate_frame(idx, run_plugin=False)
        assert rec.kin_state is not None and rec.collision_report is not None
        assert rec.collision_report.has_fatal_crash is False, (
            f"Laser cycle frame {idx} ({rec.label}) crashed: {rec.collision_report.events}"
        )
        pio = dict(frame_ios[idx])
        pio["spindle_on"] = rec.spindle_on
        pio["is_rapid"] = rec.is_rapid
        pio["t_world_work"] = rec.kin_state.mount_poses["workpiece"]
        pio["t_world_tool"] = rec.kin_state.mount_poses["active_tool"]
        pio["a1_deg"] = rec.kin_state.joint_values["J_A1"]
        pio["a2_deg"] = rec.kin_state.joint_values["J_A2"]
        plugin.step_process(t_prev, rec.kin_state.work_to_tool, pio)
        if plugin.last_overlay["laser_tube"]["freeze_z"]:
            saw_freeze = True
        assert not any(ev["level"] == "CRITICAL" for ev in plugin.last_events), (
            f"Unexpected CRITICAL laser plugin event at frame {idx}: {plugin.last_events}"
        )
        t_prev = rec.kin_state.work_to_tool

    assert saw_freeze is True
    assert plugin.removed_volume_mm3 > 5.0
    rep = plugin.inspect_result({})
    assert rep["removed_volume_mm3"] > 5.0
    assert rep["kerf_segment_count"] >= 1


# ---------------------------------------------------------------------------
# 3. 5-DOF 3P2R Arc Welding Robot Tests
# ---------------------------------------------------------------------------


def test_welder_3p2r_closed_form_fk_ik_sub_1e12_and_matches_core_solver() -> None:
    manifest = MachineManifest.load_file(MACHINES_DIR / "welder_3p2r" / "machine.json")
    solver = KinematicTreeSolver(manifest)
    calib = Robot3P2RCalib(d_x=0.0, d_y=0.0, d_z=600.0, L_r=0.0, L_y=85.0, L_t=220.0)

    test_poses = [
        (400.0, 450.0, 150.0, 0.0, 0.0),
        (350.0, 520.0, 120.0, 45.0, 30.0),
        (600.0, 380.0, 200.0, -135.0, 60.0),
        (500.0, 500.0, 180.0, 250.0, -45.0),
        (450.0, 600.0, 100.0, -240.0, 20.0),
    ]

    for qx, qy, qz, r_deg, t_deg in test_poses:
        p_fk, u_fk = fk_3p2r(qx, qy, qz, r_deg, t_deg, calib=calib)

        # 1. Exact agreement with unmodified KinematicTreeSolver
        kin = solver.solve({"X": qx, "Y": qy, "Z": qz, "R": r_deg, "T": t_deg, "P1": 0.0})
        t_tool_world = kin.mount_poses["active_tool"]
        p_core = t_tool_world[:3, 3]
        u_core = t_tool_world[:3, :3] @ np.array([0.0, 0.0, -1.0])
        assert float(np.linalg.norm(p_fk - p_core)) < 1e-9
        assert float(np.linalg.norm(u_fk - u_core)) < 1e-12

        # 2. Case A round-trip: FK(IK(P, R, T)) < 1e-12 mm
        ik_a = ik_3p2r(p_fk, r_deg=r_deg, t_deg=t_deg, calib=calib)
        p_rt_a, u_rt_a = fk_3p2r(
            ik_a["q_x"], ik_a["q_y"], ik_a["q_z"], ik_a["r_deg"], ik_a["t_deg"], calib=calib
        )
        assert float(np.linalg.norm(p_rt_a - p_fk)) < 1e-12
        assert float(np.linalg.norm(u_rt_a - u_fk)) < 1e-12

        # 3. Case B round-trip: FK(IK(P, u_axis)) < 1e-12 mm
        branch = 1 if t_deg >= 0.0 else -1
        ik_b = ik_3p2r(p_fk, u_axis=u_fk, prev_r_deg=r_deg, branch_sign=branch, calib=calib)
        p_rt_b, u_rt_b = fk_3p2r(
            ik_b["q_x"], ik_b["q_y"], ik_b["q_z"], ik_b["r_deg"], ik_b["t_deg"], calib=calib
        )
        assert float(np.linalg.norm(p_rt_b - p_fk)) < 1e-12
        assert float(np.linalg.norm(u_rt_b - u_fk)) < 1e-12


def test_welder_3p2r_trapezoidal_weave_symmetry_and_dwell() -> None:
    amp = 3.0
    dwell = 0.25
    phases = np.linspace(0.0, 1.0, 400, endpoint=False)
    vals = np.array([calc_trapezoidal_weave(float(p), amp, dwell) for p in phases])
    assert float(np.max(vals)) == pytest.approx(amp, abs=1e-9)
    assert float(np.min(vals)) == pytest.approx(-amp, abs=1e-9)
    assert abs(float(np.mean(vals))) < 1e-3
    # Dwell plateaus occupy ~25% at +amp and ~25% at -amp
    pos_dwell_frac = float(np.mean(np.isclose(vals, amp, atol=1e-9)))
    neg_dwell_frac = float(np.mean(np.isclose(vals, -amp, atol=1e-9)))
    assert pos_dwell_frac == pytest.approx(dwell, abs=0.02)
    assert neg_dwell_frac == pytest.approx(dwell, abs=0.02)


def test_welder_3p2r_swept_bead_scales_with_weave_and_inverse_vtcp_and_0x01() -> None:
    plugin = ArcWelding3P2RPlugin()
    assert isinstance(plugin, IProcessPlugin)
    plugin.initialize_workpiece({"width_mm": 400.0, "length_mm": 300.0, "thickness_mm": 20.0})
    vol0 = plugin.remaining_volume_mm3

    # Slow pass (5 mm/s), no weave
    p0 = _make_pose((-80.0, -40.0, 21.5))
    p1 = _make_pose((-60.0, -40.0, 21.5))
    out_slow = plugin.step_process(
        p0, p1, {"DO_ArcStart": True, "weave_amp_mm": 0.0, "dt_s": 4.0}
    )
    assert out_slow.modified is True
    w_slow = plugin.last_overlay["welder_3p2r"]["bead_width_mm"]
    h_slow = plugin.last_overlay["welder_3p2r"]["bead_height_mm"]

    # Fast pass (25 mm/s), no weave -> narrower & shallower bead!
    p2 = _make_pose((-80.0, 0.0, 21.5))
    p3 = _make_pose((-60.0, 0.0, 21.5))
    out_fast = plugin.step_process(
        p2, p3, {"DO_ArcStart": True, "weave_amp_mm": 0.0, "dt_s": 0.8}
    )
    assert out_fast.modified is True
    w_fast = plugin.last_overlay["welder_3p2r"]["bead_width_mm"]
    h_fast = plugin.last_overlay["welder_3p2r"]["bead_height_mm"]
    assert w_slow > w_fast
    assert h_slow > h_fast

    # Fast pass with weave_amp_mm = 3.0 -> significantly wider than fast no-weave!
    p4 = _make_pose((-80.0, 40.0, 21.5))
    p5 = _make_pose((-60.0, 40.0, 21.5))
    plugin.step_process(p4, p5, {"DO_ArcStart": True, "weave_amp_mm": 3.0, "dt_s": 0.8})
    w_weave = plugin.last_overlay["welder_3p2r"]["bead_width_mm"]
    assert w_weave > w_fast + 4.0

    # Solid grew with deposited metal & exports clean binary 0x01
    assert plugin.remaining_volume_mm3 > vol0 + 50.0
    assert plugin.mesh_version >= 3
    assert len(plugin.last_overlay["welder_3p2r"]["bead_segments_local"]) == 3
    decoded = decode_workpiece_mesh_binary(plugin.get_mesh_binary())
    assert decoded.vertices.shape[0] > 0
    assert decoded.indices.shape[0] % 3 == 0


def test_welder_3p2r_torch_tilt_cable_twist_and_safety_interlocks() -> None:
    plugin = ArcWelding3P2RPlugin()
    plugin.initialize_workpiece({"width_mm": 400.0, "length_mm": 300.0, "thickness_mm": 20.0})

    # Tilted 55 deg around Y -> tilt_deg == 55 > 45 -> ADVISORY
    ang = math.radians(55.0)
    rot_tilt = np.array(
        [[math.cos(ang), 0.0, math.sin(ang)], [0.0, 1.0, 0.0], [-math.sin(ang), 0.0, math.cos(ang)]]
    )
    p0 = _make_pose((0.0, 0.0, 21.5), rot_tilt)
    p1 = _make_pose((10.0, 0.0, 21.5), rot_tilt)
    plugin.step_process(p0, p1, {"DO_ArcStart": False, "wrist_r_deg": 120.0, "dt_s": 0.5})
    ov = plugin.last_overlay["welder_3p2r"]
    assert ov["torch_tilt_deg"] == pytest.approx(55.0, abs=1e-4)
    assert ov["cable_twist_level"] == "NORMAL"
    assert any(ev["level"] == "ADVISORY" for ev in plugin.last_events)

    # Cable twist ADVISORY (240 <= |R| <= 270)
    plugin.step_process(p0, p1, {"DO_ArcStart": False, "wrist_r_deg": 255.0, "dt_s": 0.5})
    assert plugin.last_overlay["welder_3p2r"]["cable_twist_level"] == "ADVISORY"
    assert any(
        ev["level"] == "ADVISORY" and "WELD_CABLE_TWIST_WARNING" in ev["message"]
        for ev in plugin.last_events
    )

    # Cable twist CRITICAL (|R| > 270)
    plugin.step_process(p0, p1, {"DO_ArcStart": True, "wrist_r_deg": -275.0, "dt_s": 0.5})
    assert plugin.last_overlay["welder_3p2r"]["cable_twist_level"] == "CRITICAL"
    assert plugin.last_overlay["welder_3p2r"]["arc_active"] is False
    assert any(
        ev["level"] == "CRITICAL" and "WELD_CABLE_TWIST_LIMIT_EXCEEDED" in ev["message"]
        for ev in plugin.last_events
    )

    # Mutual exclusion: DO_ArcStart + DO_TouchSenseRelay -> CRITICAL TOUCH_SENSE_ARC_INTERLOCK
    plugin.step_process(
        p0,
        p1,
        {"DO_ArcStart": True, "DO_TouchSenseRelay": True, "wrist_r_deg": 0.0, "dt_s": 0.5},
    )
    assert plugin.last_overlay["welder_3p2r"]["arc_active"] is False
    assert any(
        ev["level"] == "CRITICAL" and "TOUCH_SENSE_ARC_INTERLOCK" in ev["message"]
        for ev in plugin.last_events
    )

    # Torch crash clutch trip: DI_TorchCrash_OK == False -> CRITICAL TORCH_CRASH_CLUTCH_TRIP
    plugin.step_process(
        p0,
        p1,
        {"DO_ArcStart": True, "DI_TorchCrash_OK": False, "wrist_r_deg": 0.0, "dt_s": 0.5},
    )
    assert plugin.last_overlay["welder_3p2r"]["arc_active"] is False
    assert any(
        ev["level"] == "CRITICAL" and "TORCH_CRASH_CLUTCH_TRIP" in ev["message"]
        for ev in plugin.last_events
    )


def test_welder_3p2r_sample_cycle_runs_cleanly() -> None:
    m_dir = MACHINES_DIR / "welder_3p2r"
    manifest = MachineManifest.load_file(m_dir / "machine.json")
    cycle = json.loads((m_dir / "sample_cycle.json").read_text(encoding="utf-8"))

    plugin = ArcWelding3P2RPlugin()
    plugin.initialize_workpiece(cycle["workpiece"])
    player = TrajectoryPlayer.from_manifest_and_cycle(
        manifest, m_dir, cycle, workpiece_solid=plugin.get_link_solid()
    )
    frame_ios = _expand_waypoint_process_io(cycle)
    assert len(frame_ios) == len(player.frames)

    t_prev = player.solver.solve(home_axes_for_manifest(manifest)).work_to_tool
    for idx in range(len(player.frames)):
        rec = player.evaluate_frame(idx, run_plugin=False)
        assert rec.kin_state is not None and rec.collision_report is not None
        assert rec.collision_report.has_fatal_crash is False, (
            f"Welder cycle frame {idx} ({rec.label}) crashed: {rec.collision_report.events}"
        )
        pio = dict(frame_ios[idx])
        pio["spindle_on"] = rec.spindle_on
        pio["is_rapid"] = rec.is_rapid
        pio["wrist_r_deg"] = rec.axes.get("R", 0.0)
        pio["t_world_work"] = rec.kin_state.mount_poses["workpiece"]
        pio["t_world_tool"] = rec.kin_state.mount_poses["active_tool"]
        plugin.step_process(t_prev, rec.kin_state.work_to_tool, pio)
        assert not any(ev["level"] == "CRITICAL" for ev in plugin.last_events), (
            f"Unexpected CRITICAL welder plugin event at frame {idx}: {plugin.last_events}"
        )
        t_prev = rec.kin_state.work_to_tool

    rep = plugin.inspect_result({})
    assert rep["deposited_volume_mm3"] > 50.0
    assert rep["bead_segment_count"] >= 5


# ---------------------------------------------------------------------------
# 4. 5-DOF 3P2R Spray Painting Robot Tests
# ---------------------------------------------------------------------------


def test_painter_3p2r_elliptical_cone_inverse_square_cosine_and_occlusion() -> None:
    # A) Elliptical footprint wider along fan_major (+Y) than fan_minor (+X)
    p_ellip = SprayPainting3P2RPlugin()
    p_ellip.initialize_workpiece({"width_mm": 600.0, "height_mm": 400.0, "thickness_mm": 18.0})
    pose_200 = _make_pose((0.0, 0.0, 218.0))  # 200 mm standoff above z=18
    io_on = {
        "DO_Fluid_Needle": True,
        "DO_Atomizing_Air": True,
        "DI_BoothFan_OK": True,
        "dt_s": 0.05,
    }
    p_ellip.step_process(pose_200, pose_200, io_on)
    grid = np.asarray(
        p_ellip.last_overlay["painter_3p2r"]["heatmap_grid"]["thickness_um"], dtype=np.float64
    ).reshape(21, 31)
    center_val = float(grid[10, 15])
    assert center_val > 20.0
    # 40 mm along major axis (+Y, row 12) vs 40 mm along minor axis (+X, col 17)
    val_major_40 = float(grid[12, 15])
    val_minor_40 = float(grid[10, 17])
    assert val_major_40 > val_minor_40 * 3.0

    # B) Inverse-square law: 400 mm standoff deposits 1/4th of 200 mm standoff at center
    p_far = SprayPainting3P2RPlugin()
    p_far.initialize_workpiece({"width_mm": 600.0, "height_mm": 400.0, "thickness_mm": 18.0})
    pose_400 = _make_pose((0.0, 0.0, 418.0))  # 400 mm standoff
    p_far.step_process(pose_400, pose_400, io_on)
    grid_far = np.asarray(
        p_far.last_overlay["painter_3p2r"]["heatmap_grid"]["thickness_um"], dtype=np.float64
    ).reshape(21, 31)
    assert float(grid_far[10, 15]) == pytest.approx(center_val * 0.25, rel=0.03)

    # C) Incidence cosine: tilting gun 45 deg at 200 mm ray distance scales center by cos(45 deg)
    p_tilt = SprayPainting3P2RPlugin()
    p_tilt.initialize_workpiece({"width_mm": 600.0, "height_mm": 400.0, "thickness_mm": 18.0})
    ang = math.radians(45.0)
    # Rotate tool around Y by -45 deg so gun axis -Z points (+sin45, 0, -cos45) toward origin (0,0,18)
    rot_y = np.array(
        [[math.cos(-ang), 0.0, math.sin(-ang)], [0.0, 1.0, 0.0], [-math.sin(-ang), 0.0, math.cos(-ang)]]
    )
    gun_pos = (-200.0 * math.sin(ang), 0.0, 18.0 + 200.0 * math.cos(ang))
    pose_tilt = _make_pose(gun_pos, rot_y)
    p_tilt.step_process(pose_tilt, pose_tilt, io_on)
    grid_tilt = np.asarray(
        p_tilt.last_overlay["painter_3p2r"]["heatmap_grid"]["thickness_um"], dtype=np.float64
    ).reshape(21, 31)
    assert float(grid_tilt[10, 15]) == pytest.approx(center_val * math.cos(ang), rel=0.05)

    # D) Raycast occlusion: blocker plate above center casts shadow (0 um at center, >0 outside!)
    p_occ = SprayPainting3P2RPlugin()
    p_occ.initialize_workpiece({"width_mm": 600.0, "height_mm": 400.0, "thickness_mm": 18.0})
    # Small square baffle at z=118 covering x in [-15, 15], y in [-15, 15]
    baffle = np.array(
        [
            [[-15.0, -15.0, 118.0], [15.0, -15.0, 118.0], [15.0, 15.0, 118.0]],
            [[-15.0, -15.0, 118.0], [15.0, 15.0, 118.0], [-15.0, 15.0, 118.0]],
        ],
        dtype=np.float64,
    )
    p_occ.set_obstacles(baffle)
    p_occ.step_process(pose_200, pose_200, io_on)
    grid_occ = np.asarray(
        p_occ.last_overlay["painter_3p2r"]["heatmap_grid"]["thickness_um"], dtype=np.float64
    ).reshape(21, 31)
    assert float(grid_occ[10, 15]) == pytest.approx(0.0, abs=1e-9)
    assert float(grid_occ[13, 15]) > 5.0  # unoccluded outer fan still receives paint


def test_painter_3p2r_under_spray_nominal_run_sag_and_interlocks() -> None:
    plugin = SprayPainting3P2RPlugin()
    assert isinstance(plugin, IProcessPlugin)
    plugin.initialize_workpiece({"width_mm": 600.0, "height_mm": 400.0, "thickness_mm": 18.0})

    pose = _make_pose((0.0, 0.0, 218.0))

    # 1. Anti-spit advisory: needle ON without atomizing air
    plugin.step_process(
        pose,
        pose,
        {"DO_Fluid_Needle": True, "DO_Atomizing_Air": False, "DI_BoothFan_OK": True, "dt_s": 0.05},
    )
    assert plugin.last_overlay["painter_3p2r"]["spray_active"] is False
    assert any(
        ev["level"] == "ADVISORY" and "ANTI_SPIT_AIR_NOT_READY" in ev["message"]
        for ev in plugin.last_events
    )

    # 2. Booth fan interlock CRITICAL
    plugin.step_process(
        pose,
        pose,
        {"DO_Fluid_Needle": True, "DO_Atomizing_Air": True, "DI_BoothFan_OK": False, "dt_s": 0.05},
    )
    assert plugin.last_overlay["painter_3p2r"]["spray_active"] is False
    assert any(
        ev["level"] == "CRITICAL" and "BOOTH_FAN_INTERLOCK_TRIP" in ev["message"]
        for ev in plugin.last_events
    )

    # 3. Short burst -> under-spray (< 40 um)
    plugin.step_process(
        pose,
        pose,
        {"DO_Fluid_Needle": True, "DO_Atomizing_Air": True, "DI_BoothFan_OK": True, "dt_s": 0.015},
    )
    ov_short = plugin.last_overlay["painter_3p2r"]
    assert ov_short["max_um"] > 5.0
    assert ov_short["max_um"] < 40.0
    assert ov_short["under_spray_count"] == 651
    assert ov_short["run_sag_count"] == 0

    # 4. Add nominal coat (40..120 um)
    plugin.step_process(
        pose,
        pose,
        {"DO_Fluid_Needle": True, "DO_Atomizing_Air": True, "DI_BoothFan_OK": True, "dt_s": 0.045},
    )
    ov_nom = plugin.last_overlay["painter_3p2r"]
    assert ov_nom["nominal_count"] > 0
    assert ov_nom["run_sag_count"] == 0

    # 5. Prolonged dwell -> run-sag (> 120 um) + ADVISORY SPRAY_RUN_SAG_DETECTED
    plugin.step_process(
        pose,
        pose,
        {"DO_Fluid_Needle": True, "DO_Atomizing_Air": True, "DI_BoothFan_OK": True, "dt_s": 0.15},
    )
    ov_sag = plugin.last_overlay["painter_3p2r"]
    assert ov_sag["max_um"] > 120.0
    assert ov_sag["run_sag_count"] > 0
    assert any(
        ev["level"] == "ADVISORY" and "SPRAY_RUN_SAG_DETECTED" in ev["message"]
        for ev in plugin.last_events
    )

    # Watertight panel 0x01 binary mesh decodes cleanly
    decoded = decode_workpiece_mesh_binary(plugin.get_mesh_binary())
    assert decoded.vertices.shape[0] > 0
    assert decoded.indices.shape[0] % 3 == 0


def test_painter_3p2r_zero_phase_binomial_and_iterative_rdp() -> None:
    # 1. Zero-phase forward-backward binomial filter (Spec §4.4)
    n = 101
    impulse = np.zeros(n, dtype=np.float64)
    impulse[50] = 10.0
    smoothed_imp = smooth_zero_phase_binomial(impulse, passes=2)
    # Exact zero phase lag: peak remains strictly at index 50 and symmetric!
    assert int(np.argmax(smoothed_imp)) == 50
    assert np.allclose(smoothed_imp[40:50], smoothed_imp[60:50:-1], atol=1e-12)
    assert smoothed_imp[0] == impulse[0] and smoothed_imp[-1] == impulse[-1]

    # Alternating high-frequency tremor attenuated > 95%
    tremor = np.array([1.0 if i % 2 == 0 else -1.0 for i in range(60)], dtype=np.float64)
    smoothed_tremor = smooth_zero_phase_binomial(tremor, passes=2)
    assert float(np.max(np.abs(smoothed_tremor[8:-8]))) < 0.05

    # 2. Iterative Stack RDP on 2500-point path (no recursion!) with mandatory trigger anchors
    t = np.linspace(0.0, 1.0, 2500)
    x = 600.0 * t
    y = 100.0 * np.sin(2.0 * math.pi * t) + 0.15 * np.sin(80.0 * math.pi * t)
    z = np.full_like(t, 200.0)
    pts = np.column_stack([x, y, z])
    anchors = [400, 1250, 2100]

    compressed, kept_indices = compress_trajectory_rdp_iterative(
        pts, epsilon=1.5, anchor_indices=anchors, return_indices=True
    )
    assert len(kept_indices) < 200
    assert kept_indices[0] == 0 and kept_indices[-1] == 2499
    for a in anchors:
        assert a in kept_indices
    assert compressed.shape == (len(kept_indices), 3)


def test_painter_3p2r_sample_cycle_runs_cleanly() -> None:
    m_dir = MACHINES_DIR / "painter_3p2r"
    manifest = MachineManifest.load_file(m_dir / "machine.json")
    cycle = json.loads((m_dir / "sample_cycle.json").read_text(encoding="utf-8"))

    plugin = SprayPainting3P2RPlugin()
    plugin.initialize_workpiece(cycle["workpiece"])
    player = TrajectoryPlayer.from_manifest_and_cycle(
        manifest, m_dir, cycle, workpiece_solid=plugin.get_link_solid()
    )
    frame_ios = _expand_waypoint_process_io(cycle)
    assert len(frame_ios) == len(player.frames)

    t_prev = player.solver.solve(home_axes_for_manifest(manifest)).work_to_tool
    for idx in range(len(player.frames)):
        rec = player.evaluate_frame(idx, run_plugin=False)
        assert rec.kin_state is not None and rec.collision_report is not None
        assert rec.collision_report.has_fatal_crash is False, (
            f"Painter cycle frame {idx} ({rec.label}) crashed: {rec.collision_report.events}"
        )
        pio = dict(frame_ios[idx])
        pio["spindle_on"] = rec.spindle_on
        pio["is_rapid"] = rec.is_rapid
        pio["t_world_work"] = rec.kin_state.mount_poses["workpiece"]
        pio["t_world_tool"] = rec.kin_state.mount_poses["active_tool"]
        plugin.step_process(t_prev, rec.kin_state.work_to_tool, pio)
        assert not any(ev["level"] == "CRITICAL" for ev in plugin.last_events), (
            f"Unexpected CRITICAL painter plugin event at frame {idx}: {plugin.last_events}"
        )
        t_prev = rec.kin_state.work_to_tool

    rep = plugin.inspect_result({})
    assert rep["nominal_count"] > 100
    assert rep["mean_um"] > 25.0
    assert rep["run_sag_count"] == 0
    assert len(rep["heatmap_grid"]["thickness_um"]) == 651
