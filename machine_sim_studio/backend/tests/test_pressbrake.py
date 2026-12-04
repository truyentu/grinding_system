"""Comprehensive TDD test suite for M5 7-Axis Electric Servo Pressbrake (E01..E26).

Covers:
1. Machine manifest v1.1 + JSON Schema validation, all 26 elements E01..E26 across GRP_01..GRP_06,
   all 7 axes (Y1, Y2, X, R, Z1, Z2, CROWN), and watertight .glb mesh export for every link.
2. 8-phase S-curve cycle generator (Preparing -> Positioning with safe X retract -> FastApproach
   -> MuteTransition -> Bending -> Dwell I2t <= 1500ms -> Decompression 0.60mm @ 4.0mm/s with
   springback -> Returning -> Completed), exact Y_punch_tip equations (< 1e-4 mm), pedal
   interrupts (Released -> StopRequested -> Stopped; EmergencyStop -> SafetyStoLatched -> FaultStopped),
   and WithoutLinearScaleServoOaOb elastic compliance compensation.
3. Dual-gantry Y1/Y2 tilt sign (-1), skew warning (> 0.30 mm) & critical fault (> 1.00 mm
   SMC606_Y1_Y2_SKEW_FAULT), drivetrain pulley/screw/belt ratios (5:1, 24:48, 16 mm), and E10
   bellows linear_stretch post-FK scaling.
4. Articulated E22 sheet-metal folding (Ri = 0.16 * V, watertight manifold, positive volume
   conservation during folding, valid 0x01 binary encode/decode).
5. ALL 12 mandatory E01..E26 collision & AOPD guard rules from collision-and-safety.v1.1.md §4,
   including ±0.05 mm punch-tip PROCESS exemption vs box-horn CRITICAL, E24 HIDDEN safety invariant,
   and feature-flagged hardware disablement (WithoutLinearScaleServoOaOb, aopdLaserGuardInstalled=False).
6. PressbrakeTelemetryDriver live replay of both 9-value Smc606FakeTransport baseline and 14-value
   extended CyclePhase frames.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from machine_sim.core.collision_engine import CollisionEngine
from machine_sim.core.geometry_builder import (
    build_link_solid,
    export_solid_to_glb,
)
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import BoxGeometrySpec, MachineManifest
from machine_sim.drivers.pressbrake_telemetry import (
    BASELINE_SMC606_CYCLE_PHASES,
    EXTENDED_CYCLE_PHASES,
    DieDto,
    MachineCalibrationLimitsDto,
    MachineDriveConfigDto,
    PartProgramDto,
    PressbrakeProgramRequest,
    PressbrakeTelemetryDriver,
    PunchDto,
    TelemetryFrame,
)
from machine_sim.plugins.base_plugin import (
    WORKPIECE_MESH_FRAME_TYPE,
    decode_workpiece_mesh_binary,
)
from machine_sim.plugins.pressbrake_bending import (
    PressbrakeBendingPlugin,
    compute_inner_bend_radius_mm,
    compute_no_scale_compliance_mm,
    compute_punch_tip_y_mm,
    evaluate_pressbrake_safety,
    generate_8phase_cycle,
)

STUDIO_ROOT = Path(__file__).resolve().parents[2]
PRESSBRAKE_DIR = STUDIO_ROOT / "machines" / "electric_servo_pressbrake_7axis"
MANIFEST_PATH = PRESSBRAKE_DIR / "machine.json"
SAMPLE_PROGRAM_PATH = PRESSBRAKE_DIR / "sample_program.json"
MANIFEST_SCHEMA_PATH = (
    STUDIO_ROOT / "docs" / "contracts" / "machine-manifest.v1.1.schema.json"
)
WIRE_SCHEMA_PATH = (
    STUDIO_ROOT / "docs" / "contracts" / "wire-protocol.v1.1.schema.json"
)


def _load_sample_program() -> PressbrakeProgramRequest:
    raw = json.loads(SAMPLE_PROGRAM_PATH.read_text(encoding="utf-8"))
    return PressbrakeProgramRequest.model_validate(raw)


def test_pressbrake_manifest_v11_all_26_elements_7_axes_and_watertight_glbs() -> None:
    """Validate electric_servo_pressbrake_7axis/machine.json against MachineManifest v1.1 & schema."""
    assert MANIFEST_PATH.is_file(), f"Missing {MANIFEST_PATH}"
    assert SAMPLE_PROGRAM_PATH.is_file(), f"Missing {SAMPLE_PROGRAM_PATH}"

    raw_manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    schema = json.loads(MANIFEST_SCHEMA_PATH.read_text(encoding="utf-8"))

    # Schema top-level required properties & enum parity
    for req_key in schema["required"]:
        assert req_key in raw_manifest, f"machine.json missing required schema key '{req_key}'"
    assert raw_manifest["schema_version"] == "1.1"
    assert raw_manifest["machine_category"] == "pressbrake"
    assert raw_manifest["world_up"] == "+Y"
    assert raw_manifest["units"] == {"length": "mm", "angle": "deg"}

    # Pydantic MachineManifest strict topology validation (zero core/ edits!)
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    assert manifest.machine_id == "electric_servo_pressbrake_7axis"
    assert manifest.world_up == "+Y"
    assert manifest.machine_category == "pressbrake"
    assert manifest.runtime_options.y_feedback_mode == "WithLinearScale"
    assert manifest.runtime_options.aopd_laser_guard_installed is True
    assert manifest.runtime_options.default_camera_preset == "ISO_FRONT_RIGHT"

    # All 7 axes mapped
    assert set(manifest.axis_mapping.keys()) == {"Y1", "Y2", "X", "R", "Z1", "Z2", "CROWN"}

    # All 26 scene graph elements E01..E26 present (E01..E21, E23..E26 as links; E22 as dynamic solid)
    link_ids = {link.id for link in manifest.links}
    expected_codes = {f"E{i:02d}" for i in range(1, 27)}
    found_codes: set[str] = set()
    for link in manifest.links:
        code = getattr(link, "element_code", None)
        if isinstance(code, str):
            found_codes.add(code)
        # Prefix check E01..E26 as well
        prefix = link.id.split("_", 1)[0]
        if prefix in expected_codes:
            found_codes.add(prefix)

    # E22 dynamic workpiece declaration
    assert "workpiece" in manifest.mounts
    assert tuple(manifest.mounts["workpiece"].origin_xyz) == (0.0, 0.0, 1250.0)
    scene_map = raw_manifest.get("scene_graph_elements", {})
    assert "E22" in scene_map
    found_codes.add("E22")
    assert found_codes == expected_codes, f"Missing element codes: {sorted(expected_codes - found_codes)}"

    # Key required links & visibility/feature flags
    for required_link in (
        "E01_side_frame_L",
        "E01_side_frame_R",
        "E02_lower_bed",
        "E03_top_drive_bridge",
        "E04_vertical_rails_L",
        "E04_vertical_rails_R",
        "E05_linear_scale_L",
        "E05_linear_scale_R",
        "E06_L_servo_gearbox",
        "E06_R_servo_gearbox",
        "E07_L_driver_pulley_24T",
        "E07_R_driver_pulley_24T",
        "E07_L_timing_belt",
        "E07_R_timing_belt",
        "E08_L_ballscrew_48T",
        "E08_R_ballscrew_48T",
        "E09_upper_ram",
        "E10_L_bellows",
        "E10_R_bellows",
        "E11_scale_reader_L",
        "E11_scale_reader_R",
        "E12_aopd_laser_guard",
        "E13_punch_clamps",
        "E14_upper_punch",
        "E15_crowning_table",
        "E16_lower_vdie",
        "E17_bg_fixed_frame",
        "E18_bg_x_carriage",
        "E19_bg_r_beam",
        "E20_bg_z1_finger",
        "E21_bg_z2_finger",
        "E23_front_support_arms",
        "E24_top_hood",
        "E25_side_guards",
        "E26_hmi_pendant_pedal",
    ):
        assert required_link in link_ids, f"Missing link '{required_link}'"

    e24 = manifest.get_link("E24_top_hood")
    assert e24.visibility_group == "SHELL_HOOD"
    assert e24.default_visibility == "XRAY_GHOST"
    assert e24.xray_alpha == pytest.approx(0.18)

    for scale_id in ("E05_linear_scale_L", "E05_linear_scale_R", "E11_scale_reader_L", "E11_scale_reader_R"):
        assert manifest.get_link(scale_id).feature_flag == "LINEAR_SCALE_ENABLED"
    assert manifest.get_link("E12_aopd_laser_guard").feature_flag == "AOPD_ENABLED"
    assert manifest.get_link("E12_aopd_laser_guard").visibility_group == "SAFETY_GUARD"

    # Dual gantry joint parameters
    j_ram = manifest.get_joint("J_RAM_Y1Y2")
    assert j_ram.type == "dual_gantry_coupled"
    assert j_ram.dual_gantry is not None
    assert j_ram.dual_gantry.span_mm == pytest.approx(2150.0)
    assert tuple(j_ram.dual_gantry.pivot_offset_xyz) == (0.0, 0.0, 1250.0)
    assert j_ram.dual_gantry.tilt_sign == -1
    assert j_ram.dual_gantry.skew_warning_mm == pytest.approx(0.30)
    assert j_ram.dual_gantry.skew_trip_mm == pytest.approx(1.00)
    assert j_ram.dual_gantry.max_tilt_mm == pytest.approx(1.50)

    # Every single link builds a watertight solid & valid glTF 2.0 .glb!
    solids = {}
    for link in manifest.links:
        solid = build_link_solid(link, base_dir=PRESSBRAKE_DIR)
        assert solid.is_watertight, f"Link '{link.id}' solid is not watertight"
        assert solid.volume_mm3 > 0.0
        glb = export_solid_to_glb(solid)
        assert glb[:4] == b"glTF" and len(glb) > 100
        solids[link.id] = solid

    # Home pose must have ZERO unintended machine self-collisions!
    solver = KinematicTreeSolver(manifest)
    collision = CollisionEngine(manifest, solids)
    home_state = solver.solve(enforce_limits=True)
    home_report = collision.check(home_state)
    assert not home_report.has_fatal_crash, f"Unexpected home crash: {home_report.events}"
    assert not home_report.has_guard_trip, f"Unexpected home guard trip: {home_report.events}"

    # Verify sample_program.json validates cleanly against Pressbrake.Contracts v1.2.0 DTOs
    prog = _load_sample_program()
    assert prog.part.name == "TRAY-S235-3MM"
    assert prog.punch.punchId == "BIU-013"
    assert prog.die.dieId == "OZU-013"
    assert prog.drive is not None and len(prog.drive.axes) == 7
    assert prog.calibration is not None and prog.calibration.defaultMuteOffsetMm == pytest.approx(4.0)


def test_pressbrake_kinematics_skew_drivetrain_ratios_and_bellows_linear_stretch() -> None:
    """Verify dual_gantry skew warning/trip, 5:1 & 24:48 & 16mm drivetrain ratios, and E10 stretch."""
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    solver = KinematicTreeSolver(manifest)
    collision = CollisionEngine(manifest)

    # 1. Punch tip at home Y1=Y2=83.0 sits at World (0, 83.0, 1250.0)
    s_home = solver.solve({"Y1": 83.0, "Y2": 83.0})
    t_tool = s_home.mount_poses["active_tool"]
    np.testing.assert_allclose(t_tool[:3, 3], [0.0, 83.0, 1250.0], atol=1e-6)
    assert s_home.link_scales["E10_L_bellows"] == pytest.approx((1.0, 1.0, 1.0), abs=1e-6)
    assert s_home.link_scales["E10_R_bellows"] == pytest.approx((1.0, 1.0, 1.0), abs=1e-6)

    # 2. Skew > 0.30 mm -> ADVISORY; tilt_sign = -1 raises right (+Z) higher than left
    s_warn = solver.solve({"Y1": 83.0, "Y2": 83.5})
    assert s_warn.y1_y2_skew_mm == pytest.approx(0.5, abs=1e-9)
    assert len(s_warn.skew_warnings) == 1
    assert not s_warn.skew_faults
    rep_warn = collision.check(s_warn)
    assert not rep_warn.has_fatal_crash
    assert any(ev.level == "ADVISORY" and {ev.a, ev.b} == {"Y1", "Y2"} for ev in rep_warn.events)

    # Tilted bellows: right side rose 0.5 mm higher -> right bellows compressed slightly more than left
    sy_l = s_warn.link_scales["E10_L_bellows"][1]
    sy_r = s_warn.link_scales["E10_R_bellows"][1]
    assert sy_r < sy_l

    # 3. Skew > 1.00 mm -> CRITICAL SMC606_Y1_Y2_SKEW_FAULT
    s_trip = solver.solve({"Y1": 83.0, "Y2": 84.2})
    assert "SMC606_Y1_Y2_SKEW_FAULT" in s_trip.skew_faults
    rep_trip = collision.check(s_trip)
    assert rep_trip.has_fatal_crash
    assert any(
        ev.level == "CRITICAL" and "SMC606_Y1_Y2_SKEW_FAULT" in ev.message
        for ev in rep_trip.events
    )

    # 4. Drivetrain ratios at exactly 1 ballscrew lead (Y1 = 16.0 mm, Y2 = 32.0 mm):
    s_drv = solver.solve({"Y1": 16.0, "Y2": 16.0})
    # Screw: 360 deg per 16 mm
    assert s_drv.joint_values["J_E08_L_SCREW"] == pytest.approx(360.0, abs=1e-6)
    assert s_drv.joint_values["J_E08_R_SCREW"] == pytest.approx(360.0, abs=1e-6)
    # Driver pulley 24T driven by 48T ratio (2:1) -> 720 deg per 16 mm
    assert s_drv.joint_values["J_E07_L_DRIVER"] == pytest.approx(720.0, abs=1e-6)
    assert s_drv.joint_values["J_E07_R_DRIVER"] == pytest.approx(720.0, abs=1e-6)
    # Timing belt UV linear travel = 2 * pi * 61.1 mm
    assert s_drv.belt_uv_travel_mm["J_E07_L_BELT"] == pytest.approx(2.0 * math.pi * 61.1, abs=1e-6)
    assert s_drv.belt_uv_travel_mm["J_E07_R_BELT"] == pytest.approx(2.0 * math.pi * 61.1, abs=1e-6)


def test_8phase_scurve_cycle_exact_punch_tip_equations_pedal_interrupts_and_no_scale_compliance() -> None:
    """Verify 8-phase S-curve cycle order, speed/dwell/decompression limits, exact Y_punch_tip,
    safe X retract, pedal interrupts, and WithoutLinearScaleServoOaOb compliance.
    """
    prog = _load_sample_program()
    assert prog.calibration is not None and prog.drive is not None

    # Exact kinematic equation unit checks (< 1e-4 mm)
    assert compute_inner_bend_radius_mm(24.0) == pytest.approx(3.84, abs=1e-9)
    assert compute_punch_tip_y_mm(3.0, 0.0, 180.0, opening_mm=80.0) == pytest.approx(83.0, abs=1e-9)
    assert compute_punch_tip_y_mm(3.0, 0.0, 180.0, opening_mm=0.0) == pytest.approx(3.0, abs=1e-9)
    expected_90_tip = -5.42 + 3.0 / math.cos(math.radians(45.0))
    assert compute_punch_tip_y_mm(3.0, 5.42, 90.0) == pytest.approx(expected_90_tip, abs=1e-9)

    # Full 8-phase cycle generation
    frames = generate_8phase_cycle(
        part=prog.part,
        punch=prog.punch,
        die=prog.die,
        drive=prog.drive,
        calibration=prog.calibration,
    )
    assert len(frames) >= 40

    # Verify all 8 phases + Completed appear in exact sequence
    seen_order: list[str] = []
    for f in frames:
        if not seen_order or seen_order[-1] != f.cycle_phase:
            seen_order.append(f.cycle_phase)
    expected_phases = [
        "Preparing",
        "Positioning",
        "FastApproach",
        "MuteTransition",
        "Bending",
        "Dwell",
        "Decompression",
        "Returning",
        "Completed",
    ]
    assert seen_order == expected_phases

    # Phase-specific kinematics & safety checks
    fast_frames = [f for f in frames if f.cycle_phase == "FastApproach"]
    mute_frames = [f for f in frames if f.cycle_phase == "MuteTransition"]
    bend_frames = [f for f in frames if f.cycle_phase == "Bending"]
    dwell_frames = [f for f in frames if f.cycle_phase == "Dwell"]
    decomp_frames = [f for f in frames if f.cycle_phase == "Decompression"]
    return_frames = [f for f in frames if f.cycle_phase == "Returning"]

    # FastApproach <= 100 mm/s, stops at Mute Point = t + 4.0 = 7.0 mm
    assert max(abs(f.ram_velocity_mm_s) for f in fast_frames) <= 100.0 + 1e-3
    assert fast_frames[-1].punch_tip_y_mm == pytest.approx(3.0 + 4.0, abs=1e-3)
    assert all(f.aopd_active for f in fast_frames)

    # MuteTransition crosses from t + 4.0 = 7.0 mm down to Pinch Point +t = 3.0 mm
    assert mute_frames[0].punch_tip_y_mm <= 7.0 + 1e-3
    assert mute_frames[-1].punch_tip_y_mm == pytest.approx(3.0, abs=1e-3)

    # Bending speed <= 10.0 mm/s, AOPD muted, exact Y_punch_tip equation (< 1e-4 mm)
    assert max(abs(f.ram_velocity_mm_s) for f in bend_frames) <= 10.0 + 1e-3
    assert all(not f.aopd_active for f in bend_frames)
    for bf in bend_frames:
        if bf.penetration_depth_mm > 0.0:
            theta_wing = math.radians((180.0 - bf.bend_angle_deg) / 2.0)
            expected_y = -bf.penetration_depth_mm + 3.0 / max(0.15, math.cos(theta_wing))
            assert bf.punch_tip_y_mm == pytest.approx(expected_y, abs=1e-4)

    # Dwell respects I2t ceiling <= 1500 ms even if program requests 2500 ms
    dwell_duration_s = dwell_frames[-1].time_s - dwell_frames[0].time_s
    assert dwell_duration_s <= 1.5 + 1e-3
    long_part = prog.part.model_copy(deep=True)
    long_part.bends[0].dwellMs = 3000.0
    frames_long_dwell = generate_8phase_cycle(
        part=long_part, punch=prog.punch, die=prog.die, drive=prog.drive, calibration=prog.calibration
    )
    long_dwell = [f for f in frames_long_dwell if f.cycle_phase == "Dwell"]
    assert (long_dwell[-1].time_s - long_dwell[0].time_s) <= 1.5 + 1e-3

    # Decompression lifts by 0.60 mm at <= 4.0 mm/s with springback relaxation
    decomp_lift = decomp_frames[-1].punch_tip_y_mm - dwell_frames[-1].punch_tip_y_mm
    assert decomp_lift == pytest.approx(0.60, abs=0.05)
    assert max(abs(f.ram_velocity_mm_s) for f in decomp_frames) <= 4.0 + 1e-3
    assert decomp_frames[-1].bend_angle_deg == pytest.approx(90.0, abs=0.1)
    assert decomp_frames[-1].bend_angle_deg > dwell_frames[-1].bend_angle_deg  # springback opened angle

    # Returning <= 110 mm/s back to opening t + OpeningMm = 83.0 mm
    assert max(abs(f.ram_velocity_mm_s) for f in return_frames) <= 110.0 + 1e-3
    assert frames[-1].punch_tip_y_mm == pytest.approx(83.0, abs=1e-3)

    # Safe Backgauge X Retract when R changes significantly near die
    two_bend_part = prog.part.model_copy(deep=True)
    step2 = two_bend_part.bends[0].model_copy(deep=True)
    step2.bendIndex = 2
    step2.backgaugeXMm = 45.0
    step2.backgaugeRMm = 110.0  # large R change from 20 -> 110 mm
    two_bend_part.bends.append(step2)
    frames_2b = generate_8phase_cycle(
        part=two_bend_part, punch=prog.punch, die=prog.die, drive=prog.drive, calibration=prog.calibration
    )
    pos2 = [f for f in frames_2b if f.bend_index == 2 and f.cycle_phase == "Positioning"]
    assert max(f.axes["X"] for f in pos2) >= 150.0, "Expected safe X retract during large R transition"
    assert pos2[-1].axes["X"] == pytest.approx(45.0, abs=1e-3)

    # Pedal Interrupt 1: Released during Bending -> StopRequested -> Stopped
    frames_rel = generate_8phase_cycle(
        part=prog.part,
        punch=prog.punch,
        die=prog.die,
        drive=prog.drive,
        calibration=prog.calibration,
        pedal_interrupt={"phase": "Bending", "progress": 0.5, "state": "Released"},
    )
    rel_phases = [f.cycle_phase for f in frames_rel]
    assert "StopRequested" in rel_phases
    assert frames_rel[-1].cycle_phase == "Stopped"
    assert frames_rel[-1].pedal == "Released"
    assert frames_rel[-1].safety_sto_latched is False

    # Pedal Interrupt 2: EmergencyStop during FastApproach -> SafetyStoLatched -> FaultStopped
    frames_estop = generate_8phase_cycle(
        part=prog.part,
        punch=prog.punch,
        die=prog.die,
        drive=prog.drive,
        calibration=prog.calibration,
        pedal_interrupt={"phase": "FastApproach", "progress": 0.4, "state": "EmergencyStop"},
    )
    assert frames_estop[-1].cycle_phase == "FaultStopped"
    assert frames_estop[-1].pedal == "EmergencyStop"
    assert frames_estop[-1].safety_sto_latched is True
    assert len(frames_estop[-1].active_fault_codes) >= 1

    # WithoutLinearScaleServoOaOb elastic compliance compensation
    assert compute_no_scale_compliance_mm(30.0, 0.014, 2.0, "WithLinearScale") == pytest.approx(0.0)
    assert compute_no_scale_compliance_mm(30.0, 0.014, 2.0, "WithoutLinearScaleServoOaOb") == pytest.approx(0.42, abs=1e-6)
    assert compute_no_scale_compliance_mm(200.0, 0.014, 2.0, "WithoutLinearScaleServoOaOb") == pytest.approx(2.0, abs=1e-6)

    no_scale_drive = prog.drive.model_copy(deep=True)
    no_scale_drive.yFeedbackMode = "WithoutLinearScaleServoOaOb"
    frames_noscale = generate_8phase_cycle(
        part=prog.part,
        punch=prog.punch,
        die=prog.die,
        drive=no_scale_drive,
        calibration=prog.calibration,
    )
    dwell_noscale = [f for f in frames_noscale if f.cycle_phase == "Dwell"][0]
    dwell_scale = dwell_frames[0]
    assert dwell_noscale.compliance_comp_mm > 0.0
    assert dwell_noscale.compliance_comp_mm <= prog.calibration.maxCompensationCapMm + 1e-9
    # Controller motor travels deeper by compliance_comp_mm to achieve the same actual sheet angle!
    assert dwell_noscale.controller_y1_mm < dwell_scale.controller_y1_mm


def test_e22_articulated_sheet_folding_volume_conservation_and_0x01_binary_codec() -> None:
    """Verify E22 watertight manifold, Ri = 0.16*V, volume conservation during folding, and 0x01 binary encode."""
    plugin = PressbrakeBendingPlugin()
    plugin.initialize_workpiece(
        {
            "thickness_mm": 3.0,
            "bend_length_mm": 1600.0,
            "front_flange_mm": 200.0,
            "rear_flange_mm": 100.0,
            "v_opening_mm": 24.0,
        }
    )

    flat_solid = plugin.get_link_solid()
    assert flat_solid.is_watertight
    expected_vol = 3.0 * 1600.0 * (200.0 + 100.0)
    assert flat_solid.volume_mm3 == pytest.approx(expected_vol, rel=1e-4)

    # Fold smoothly through 150 -> 120 -> 90 degrees
    for d_mm, angle_deg in ((1.8, 150.0), (3.6, 120.0), (5.42, 90.0)):
        out = plugin.step_process(
            np.eye(4),
            np.eye(4),
            {
                "penetration_depth_mm": d_mm,
                "bend_angle_deg": angle_deg,
                "is_bending": True,
            },
        )
        assert out.modified is True
        folded_solid = plugin.get_link_solid()
        assert folded_solid.is_watertight
        # Positive volume conservation within 1.5% across full fold
        assert folded_solid.volume_mm3 == pytest.approx(expected_vol, rel=0.015)

        deform = out.metrics["workpiece_deform"]
        assert deform["bend_radius_mm"] == pytest.approx(0.16 * 24.0, abs=1e-6)
        assert deform["hinge_angles_deg"] == [pytest.approx(angle_deg, abs=1e-6)]
        assert deform["penetration_depth_mm"] == pytest.approx(d_mm, abs=1e-6)

        # Binary 0x01 codec round-trip
        payload = plugin.get_mesh_binary()
        assert payload[0] == WORKPIECE_MESH_FRAME_TYPE
        decoded = decode_workpiece_mesh_binary(payload)
        assert decoded.vertices.shape[0] > 0
        assert decoded.indices.shape[0] > 0 and decoded.indices.shape[0] % 3 == 0

    rep = plugin.inspect_result({})
    assert rep["is_watertight"] is True
    assert rep["self_intersecting"] is False
    assert rep["bend_radius_mm"] == pytest.approx(3.84, abs=1e-6)
    assert rep["volume_conservation_ratio"] == pytest.approx(1.0, abs=0.015)


def test_all_12_mandatory_pressbrake_collision_and_aopd_guard_matrix_cases() -> None:
    """Verify ALL 12 mandatory E01..E26 collision & AOPD guard rules + E24 HIDDEN invariant."""
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    solids = {link.id: build_link_solid(link, base_dir=PRESSBRAKE_DIR) for link in manifest.links}
    solver = KinematicTreeSolver(manifest)
    engine = CollisionEngine(manifest, solids)
    prog = _load_sample_program()

    def _make_plugin(**overrides: Any) -> PressbrakeBendingPlugin:
        params: dict[str, Any] = {
            "thickness_mm": 3.0,
            "bend_length_mm": 1600.0,
            "front_flange_mm": 200.0,
            "rear_flange_mm": 100.0,
            "v_opening_mm": 24.0,
        }
        params.update(overrides)
        p = PressbrakeBendingPlugin()
        p.initialize_workpiece(params)
        return p

    # --- Case 1: E22 <-> E13 (Clamps) / E09 (Ram) -> CRITICAL ---
    # Deep prior upward flange folded onto front wing swings up into clamps/ram during 90 deg bend!
    p_clamp = _make_plugin(
        front_flange_mm=110.0,
        prior_flanges=[{"side": "front", "length_mm": 260.0, "angle_deg": 90.0, "direction": "up"}],
    )
    p_clamp.set_bend_state(penetration_depth_mm=5.42, bend_angle_deg=90.0)
    y_90 = compute_punch_tip_y_mm(3.0, 5.42, 90.0)
    st_90 = solver.solve({"Y1": y_90, "Y2": y_90, "X": 200.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0, "CROWN": 0.12})
    rep_1 = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_90,
        plugin=p_clamp,
        cycle_phase="Bending",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert rep_1.has_fatal_crash
    assert any(
        ev.level == "CRITICAL"
        and "E22_sheet_metal" in {ev.a, ev.b}
        and ({ev.a, ev.b} & {"E13_punch_clamps", "E09_upper_ram"})
        for ev in rep_1.events
    )

    # --- Case 2a: E22 <-> E14 Punch Tip ±0.05 mm valid Bending -> PROCESS (NO crash!) ---
    p_clean = _make_plugin()
    p_clean.set_bend_state(penetration_depth_mm=5.42, bend_angle_deg=90.0)
    rep_2a = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_90,
        plugin=p_clean,
        cycle_phase="Bending",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert not rep_2a.has_fatal_crash, f"Clean bending must not crash: {rep_2a.events}"
    assert any(
        ev.level == "PROCESS" and {ev.a, ev.b} == {"E14_upper_punch", "E22_sheet_metal"}
        for ev in rep_2a.events
    )

    # --- Case 2b: E22 <-> E14 Box Horn / Punch Body interference outside ±0.05 mm -> CRITICAL! ---
    p_horn = _make_plugin(
        box_ears=[{"side": "left", "height_mm": 90.0, "thickness_mm": 3.0}],
    )
    p_horn.set_bend_state(penetration_depth_mm=5.42, bend_angle_deg=90.0)
    rep_2b = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_90,
        plugin=p_horn,
        cycle_phase="Bending",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert rep_2b.has_fatal_crash
    assert any(
        ev.level == "CRITICAL" and {ev.a, ev.b} == {"E14_upper_punch", "E22_sheet_metal"}
        for ev in rep_2b.events
    )

    # --- Case 3: E22 <-> E01 C-Frame 350 mm Throat -> CRITICAL ---
    # Wide sheet (2850 mm > 2500 mm bed) with rear flange 450 mm > 350 mm C-throat!
    p_throat = _make_plugin(bend_length_mm=2850.0, rear_flange_mm=450.0)
    st_open = solver.solve({"Y1": 83.0, "Y2": 83.0, "X": 450.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0})
    rep_3 = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_open,
        plugin=p_throat,
        cycle_phase="Positioning",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert rep_3.has_fatal_crash
    assert any(
        ev.level == "CRITICAL"
        and "E22_sheet_metal" in {ev.a, ev.b}
        and ({ev.a, ev.b} & {"E01_side_frame_L", "E01_side_frame_R"})
        for ev in rep_3.events
    )

    # --- Case 4: E22 <-> E15 (Crowning) / E02 (Bed) -> CRITICAL ---
    # Downward prior front flange swings into front of crowning table / lower bed!
    p_bed = _make_plugin(
        front_flange_mm=40.0,
        prior_flanges=[{"side": "front", "length_mm": 220.0, "angle_deg": 60.0, "direction": "down"}],
    )
    p_bed.set_bend_state(penetration_depth_mm=2.0, bend_angle_deg=140.0)
    y_140 = compute_punch_tip_y_mm(3.0, 2.0, 140.0)
    st_140 = solver.solve({"Y1": y_140, "Y2": y_140, "X": 200.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0})
    rep_4 = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_140,
        plugin=p_bed,
        cycle_phase="Bending",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert rep_4.has_fatal_crash
    assert any(
        ev.level == "CRITICAL"
        and "E22_sheet_metal" in {ev.a, ev.b}
        and ({ev.a, ev.b} & {"E15_crowning_table", "E02_lower_bed"})
        for ev in rep_4.events
    )

    # --- Case 5: E14 (Punch) <-> E20, E21 (Backgauge Fingers) -> CRITICAL ---
    st_punch_bg = solver.solve({"Y1": 5.0, "Y2": 5.0, "X": 10.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0})
    rep_5 = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_punch_bg,
        plugin=p_clean,
        cycle_phase="FastApproach",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert rep_5.has_fatal_crash
    assert any(
        ev.level == "CRITICAL"
        and "E14_upper_punch" in {ev.a, ev.b}
        and ({ev.a, ev.b} & {"E20_bg_z1_finger", "E21_bg_z2_finger"})
        for ev in rep_5.events
    )

    # --- Case 6: E18..E21 (Backgauge) <-> E16 (Die) / E15 (Table) -> CRITICAL ---
    st_bg_die = solver.solve({"Y1": 83.0, "Y2": 83.0, "X": 12.0, "R": 0.0, "Z1": 550.0, "Z2": 1950.0})
    rep_6 = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_bg_die,
        plugin=_make_plugin(),
        cycle_phase="Positioning",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert rep_6.has_fatal_crash
    assert any(
        ev.level == "CRITICAL"
        and ({ev.a, ev.b} & {"E18_bg_x_carriage", "E19_bg_r_beam", "E20_bg_z1_finger", "E21_bg_z2_finger"})
        and ({ev.a, ev.b} & {"E16_lower_vdie", "E15_crowning_table"})
        for ev in rep_6.events
    )

    # --- Case 7: E20 (Z1) <-> E21 (Z2) spacing < 85 mm -> CRITICAL ---
    st_z_close = solver.solve(
        {"Y1": 83.0, "Y2": 83.0, "X": 150.0, "R": 20.0, "Z1": 1200.0, "Z2": 1260.0},
        enforce_limits=False,
    )
    rep_7 = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_z_close,
        plugin=_make_plugin(),
        cycle_phase="Positioning",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert rep_7.has_fatal_crash
    assert any(
        ev.level == "CRITICAL" and {ev.a, ev.b} == {"E20_bg_z1_finger", "E21_bg_z2_finger"}
        for ev in rep_7.events
    )

    # --- Case 8: E22 <-> E22 Self-Intersection -> CRITICAL ---
    p_self = _make_plugin(
        front_flange_mm=50.0,
        rear_flange_mm=50.0,
        prior_flanges=[
            {"side": "front", "length_mm": 120.0, "angle_deg": 60.0, "direction": "up"},
            {"side": "rear", "length_mm": 120.0, "angle_deg": 60.0, "direction": "up"},
        ],
    )
    p_self.set_bend_state(penetration_depth_mm=5.42, bend_angle_deg=90.0)
    assert p_self.check_self_intersection()[0] is True
    rep_8 = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_90,
        plugin=p_self,
        cycle_phase="Bending",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert rep_8.has_fatal_crash
    assert any(
        ev.level == "CRITICAL" and ev.a == "E22_sheet_metal" and ev.b == "E22_sheet_metal"
        for ev in rep_8.events
    )

    # --- Case 9: E22 Upward Rear Wing <-> E20, E21 (Fingers) -> ADVISORY ---
    # 9a. Close sweeping clearance (< 5 mm) at X=50, R=20 -> ADVISORY (no CRITICAL)
    st_wing_bg = solver.solve({"Y1": y_90, "Y2": y_90, "X": 50.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0})
    rep_9 = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_wing_bg,
        plugin=p_clean,
        cycle_phase="Bending",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert not rep_9.has_fatal_crash
    assert any(
        ev.level == "ADVISORY"
        and "E22_sheet_metal" in {ev.a, ev.b}
        and ({ev.a, ev.b} & {"E20_bg_z1_finger", "E21_bg_z2_finger"})
        for ev in rep_9.events
    )
    # 9b. Direct physical upward wing impact at X=50, R=30 -> ADVISORY (non-blocking retract alert)
    st_wing_hit = solver.solve({"Y1": y_90, "Y2": y_90, "X": 50.0, "R": 30.0, "Z1": 550.0, "Z2": 1950.0})
    rep_9b = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_wing_hit,
        plugin=p_clean,
        cycle_phase="Bending",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert not rep_9b.has_fatal_crash
    assert any(
        ev.level == "ADVISORY"
        and ev.overlap_volume_mm3 > 0.0
        and "E22_sheet_metal" in {ev.a, ev.b}
        and ({ev.a, ev.b} & {"E20_bg_z1_finger", "E21_bg_z2_finger"})
        for ev in rep_9b.events
    )

    # --- Case 10: E23 (Front Support) <-> E22 -> ADVISORY ---
    p_front_down = _make_plugin(
        front_flange_mm=150.0,
        prior_flanges=[{"side": "front", "length_mm": 60.0, "angle_deg": 90.0, "direction": "down"}],
    )
    rep_10 = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_open,
        plugin=p_front_down,
        cycle_phase="Positioning",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert any(
        ev.level == "ADVISORY" and {ev.a, ev.b} == {"E23_front_support_arms", "E22_sheet_metal"}
        for ev in rep_10.events
    )

    # --- Case 11: E12 AOPD GUARD_TRIP before Mute; muted after Mute; disabled when installed=False ---
    st_pre_mute = solver.solve({"Y1": 25.0, "Y2": 25.0, "X": 150.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0})
    obstacle_solid = build_link_solid(BoxGeometrySpec(type="box", size=(40.0, 20.0, 80.0)))
    obstacle_pose = np.eye(4, dtype=np.float64)
    obstacle_pose[:3, 3] = [0.0, 22.5, 1250.0]  # Directly in E12 laser beam at Y_tip - 2.5 = 22.5!

    rep_11_trip = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_pre_mute,
        plugin=_make_plugin(),
        cycle_phase="FastApproach",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
        extra_obstructions={"OPERATOR_HAND": (obstacle_solid, obstacle_pose)},
    )
    assert rep_11_trip.has_guard_trip
    assert any(ev.level == "GUARD_TRIP" and "E12_aopd_laser_guard" in {ev.a, ev.b} for ev in rep_11_trip.events)

    # Muted after Mute Point (during Bending) -> NO GUARD_TRIP!
    obstacle_pose_bend = np.eye(4, dtype=np.float64)
    obstacle_pose_bend[:3, 3] = [0.0, y_90 - 2.5, 1250.0]
    rep_11_muted = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_90,
        plugin=p_clean,
        cycle_phase="Bending",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
        extra_obstructions={"OPERATOR_HAND": (obstacle_solid, obstacle_pose_bend)},
    )
    assert not rep_11_muted.has_guard_trip

    # Disabled when aopd_laser_guard_installed == False -> NO GUARD_TRIP even pre-Mute!
    m_no_aopd_dict = manifest.model_dump()
    m_no_aopd_dict["runtime_options"]["aopd_laser_guard_installed"] = False
    m_no_aopd = MachineManifest.model_validate(m_no_aopd_dict)
    eng_no_aopd = CollisionEngine(m_no_aopd, solids)
    rep_11_off = evaluate_pressbrake_safety(
        manifest=m_no_aopd,
        collision_engine=eng_no_aopd,
        kin_state=st_pre_mute,
        plugin=_make_plugin(),
        cycle_phase="FastApproach",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
        extra_obstructions={"OPERATOR_HAND": (obstacle_solid, obstacle_pose)},
    )
    assert not rep_11_off.has_guard_trip

    # --- Case 12: Y1/Y2 Skew > 0.30 ADVISORY / > 1.00 CRITICAL SMC606_Y1_Y2_SKEW_FAULT ---
    st_skew_warn = solver.solve({"Y1": 83.0, "Y2": 83.45, "X": 150.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0})
    rep_12_w = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_skew_warn,
        plugin=_make_plugin(),
        cycle_phase="FastApproach",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert not rep_12_w.has_fatal_crash
    assert any(ev.level == "ADVISORY" and {ev.a, ev.b} == {"Y1", "Y2"} for ev in rep_12_w.events)

    st_skew_crit = solver.solve({"Y1": 83.0, "Y2": 84.15, "X": 150.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0})
    rep_12_c = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_skew_crit,
        plugin=_make_plugin(),
        cycle_phase="FastApproach",
        punch=prog.punch,
        die=prog.die,
        calibration=prog.calibration,
    )
    assert rep_12_c.has_fatal_crash
    assert any(
        ev.level == "CRITICAL" and "SMC606_Y1_Y2_SKEW_FAULT" in ev.message
        for ev in rep_12_c.events
    )

    # --- Bonus Safety Invariant: E24_top_hood set to HIDDEN still enforces CRITICAL collision! ---
    m_e24_hidden_dict = manifest.model_dump()
    for link in m_e24_hidden_dict["links"]:
        if link["id"] == "E24_top_hood":
            link["default_visibility"] = "HIDDEN"
    m_e24_hidden = MachineManifest.model_validate(m_e24_hidden_dict)
    eng_e24_hidden = CollisionEngine(m_e24_hidden, solids)
    # Place dynamic solid intersecting E24 top hood roof (Y=2053, X=100, Z=1250)
    probe_box = build_link_solid(BoxGeometrySpec(type="box", size=(60.0, 60.0, 60.0)))
    probe_pose = np.eye(4, dtype=np.float64)
    probe_pose[:3, 3] = [100.0, 2053.0, 1250.0]
    eng_e24_hidden.set_dynamic_solid("TEST_CRANE_HOOK", probe_box, mount_name=None)
    rep_e24 = eng_e24_hidden.check(st_open, extra_poses={"TEST_CRANE_HOOK": probe_pose})
    assert rep_e24.has_fatal_crash
    assert any(
        ev.level == "CRITICAL" and {ev.a, ev.b} == {"E24_top_hood", "TEST_CRANE_HOOK"}
        for ev in rep_e24.events
    )


def test_pressbrake_telemetry_driver_baseline_9_and_extended_14_phases_and_estop() -> None:
    """Verify PressbrakeTelemetryDriver replays 9-value Smc606FakeTransport & 14-value extended frames."""
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    prog = _load_sample_program()
    driver = PressbrakeTelemetryDriver(manifest, base_dir=PRESSBRAKE_DIR)
    summary = driver.configure_program(prog)
    assert summary["part_id"] == "P-BOX-01"
    assert summary["total_frames"] >= 40
    assert summary["max_penetration_mm"] == pytest.approx(5.42, abs=1e-4)

    assert len(BASELINE_SMC606_CYCLE_PHASES) == 9
    assert len(EXTENDED_CYCLE_PHASES) == 14

    # Validate wire-protocol schema parity on CyclePhase enum
    wire_schema = json.loads(WIRE_SCHEMA_PATH.read_text(encoding="utf-8"))
    assert set(EXTENDED_CYCLE_PHASES) == set(wire_schema["$defs"]["CyclePhase"]["enum"])

    def _make_telemetry(
        seq: int,
        phase: str,
        y1: float,
        y2: float,
        pedal: str = "DownBend",
        sto: bool = False,
        faults: list[str] | None = None,
    ) -> TelemetryFrame:
        return TelemetryFrame.model_validate(
            {
                "bootCounter": 1,
                "sequence": seq,
                "sourceMonoMs": seq * 40,
                "clockQuality": "VALID_SIM",
                "cyclePhase": phase,
                "stoppedEvidence": phase in ("Idle", "Stopped", "FaultStopped"),
                "pedal": pedal,
                "safetyStoLatched": sto,
                "y1Y2SkewMm": round(y2 - y1, 6),
                "activeFaultCodes": faults or [],
                "axes": [
                    {"axisId": "Y1", "commandMm": y1, "encoderMm": y1, "quality": "VALID_SIM"},
                    {"axisId": "Y2", "commandMm": y2, "encoderMm": y2, "quality": "VALID_SIM"},
                    {"axisId": "X", "commandMm": 100.0, "encoderMm": 100.0, "quality": "VALID_SIM"},
                    {"axisId": "R", "commandMm": 20.0, "encoderMm": 20.0, "quality": "VALID_SIM"},
                    {"axisId": "Z1", "commandMm": 550.0, "encoderMm": 550.0, "quality": "VALID_SIM"},
                    {"axisId": "Z2", "commandMm": 1950.0, "encoderMm": 1950.0, "quality": "VALID_SIM"},
                    {"axisId": "CROWN", "commandMm": 0.12, "encoderMm": 0.12, "quality": "VALID_SIM"},
                ],
            }
        )

    # 1. Replay 9-value Smc606FakeTransport sequence (Spec 01 §4.4 & §6.2)
    f_idle, _ = driver.ingest_telemetry(_make_telemetry(1, "Idle", 230.0, 230.0, pedal="Released"))
    assert f_idle["world_up"] == "+Y"
    assert f_idle["cycle_phase"] == "Idle"
    assert f_idle["workpiece_deform"]["penetration_depth_mm"] == pytest.approx(0.0, abs=1e-6)
    assert f_idle["workpiece_deform"]["punch_tip_y_mm"] == pytest.approx(83.0, abs=1e-4)

    f_bend, mesh_bin = driver.ingest_telemetry(_make_telemetry(2, "Bending", 148.252, 148.248))
    assert f_bend["cycle_phase"] == "Bending"
    assert f_bend["pressbrake_state"]["pedal"] == "DownBend"
    assert f_bend["pressbrake_state"]["y1_y2_skew_mm"] == pytest.approx(-0.004, abs=1e-5)
    assert f_bend["pressbrake_state"]["crowning_mm"] == pytest.approx(0.12, abs=1e-6)
    assert f_bend["workpiece_deform"]["penetration_depth_mm"] == pytest.approx(1.75, abs=1e-3)
    assert f_bend["workpiece_deform"]["bend_radius_mm"] == pytest.approx(3.84, abs=1e-4)
    assert "E10_L_bellows" in f_bend["link_scales"]
    assert "E10_R_bellows" in f_bend["link_scales"]
    assert mesh_bin is not None and mesh_bin[0] == WORKPIECE_MESH_FRAME_TYPE

    # 2. Replay all 14 extended CyclePhase values cleanly
    for idx, phase in enumerate(EXTENDED_CYCLE_PHASES, start=10):
        y_val = 144.58 if phase in ("Bending", "Dwell") else 230.0
        sim_f, _ = driver.ingest_telemetry(_make_telemetry(idx, phase, y_val, y_val))
        assert sim_f["cycle_phase"] == phase

    # 3. EmergencyStop pedal -> safety_sto_latched == True + fault code
    f_estop, _ = driver.ingest_telemetry(
        _make_telemetry(100, "FaultStopped", 160.0, 160.0, pedal="EmergencyStop", sto=False)
    )
    assert f_estop["pressbrake_state"]["safety_sto_latched"] is True
    assert f_estop["pressbrake_state"]["pedal"] == "EmergencyStop"
    assert len(f_estop["pressbrake_state"]["active_fault_codes"]) >= 1

    # 4. WithoutLinearScaleServoOaOb compliance compensation reduces raw encoder depth to true depth
    prog_no_scale = prog.model_copy(deep=True)
    assert prog_no_scale.drive is not None
    prog_no_scale.drive.yFeedbackMode = "WithoutLinearScaleServoOaOb"
    driver.configure_program(prog_no_scale)
    assert "E05_linear_scale_L" not in driver.collision.active_link_ids
    f_ns, _ = driver.ingest_telemetry(_make_telemetry(200, "Bending", 144.58, 144.58))
    # True sheet penetration is slightly less than raw 5.42 mm by elastic compliance deflection
    assert 0.0 < f_ns["workpiece_deform"]["penetration_depth_mm"] < 5.42


def test_default_sample_program_runs_full_8phase_cycle_with_zero_fatal_crashes_and_valid_process_contact() -> None:
    """End-to-end verification: full TRAY-S235-3MM 8-phase cycle runs with 0 CRITICAL crashes,
    0 false AOPD trips, genuine PROCESS contact during Bending, and permanent 90 deg bend at Completed.
    """
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    driver = PressbrakeTelemetryDriver(manifest, base_dir=PRESSBRAKE_DIR)
    total = len(driver.cycle_frames)
    assert total >= 40

    seen_phases: list[str] = []
    process_frames = 0
    for idx in range(total):
        frame, _ = driver.evaluate_cycle_frame(idx)
        assert frame["has_fatal_crash"] is False, (
            f"Unexpected CRITICAL crash at frame {idx} ({frame['cycle_phase']}): {frame['events']}"
        )
        assert not any(ev["level"] == "GUARD_TRIP" for ev in frame["events"]), (
            f"Unexpected GUARD_TRIP at frame {idx} ({frame['cycle_phase']}): {frame['events']}"
        )
        if not seen_phases or seen_phases[-1] != frame["cycle_phase"]:
            seen_phases.append(frame["cycle_phase"])
        if any(ev["level"] == "PROCESS" for ev in frame["events"]):
            process_frames += 1

    assert seen_phases == [
        "Preparing",
        "Positioning",
        "FastApproach",
        "MuteTransition",
        "Bending",
        "Dwell",
        "Decompression",
        "Returning",
        "Completed",
    ]
    assert process_frames >= 10
    assert driver.plugin.bend_angle_deg == pytest.approx(90.0, abs=0.1)

