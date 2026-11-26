"""TDD tests for M8: Multi-Dialect G-Code/ISO -> MachineSteps & Decoupled ToolSet/Tooling."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Dict, List

import numpy as np
import pytest

from machine_sim.core.geometry_builder import build_workpiece_blank_solid
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.trajectory_player import TrajectoryPlayer
from machine_sim.gcode.iso_compiler import (
    compile_gcode_to_frames,
    compile_gcode_to_msteps,
    decode_gcode_bytes,
)
from machine_sim.gcode.machine_steps import (
    MachineStep,
    MachineStepsDocument,
    StepAction,
    compile_msteps_to_frames,
)
from machine_sim.tooling.tool_library import (
    ToolDefinition,
    ToolLibraryStore,
    build_tool_link_solid,
    default_tooling_config_for_manifest,
    resolve_target_tool_link_id,
)

STUDIO_ROOT = Path(__file__).resolve().parents[2]
WORKSPACE_ROOT = STUDIO_ROOT.parent
OUTPUT_DIR = WORKSPACE_ROOT / "output"
MR_AE20_DIR = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
LASER_DIR = STUDIO_ROOT / "machines" / "laser_tube"
WELDER_DIR = STUDIO_ROOT / "machines" / "welder_3p2r"
PAINTER_DIR = STUDIO_ROOT / "machines" / "painter_3p2r"


def _load_manifest(machine_dir: Path) -> MachineManifest:
    return MachineManifest.load_file(machine_dir / "machine.json")


def test_decode_gcode_bytes_handles_utf16_utf8_and_cp1252_0xb0() -> None:
    # 1. Real endface_grinding_10mm_4flute.nc containing 0xb0 byte
    raw_nc = (OUTPUT_DIR / "endface_grinding_10mm_4flute.nc").read_bytes()
    assert b"\xb0" in raw_nc
    decoded = decode_gcode_bytes(raw_nc)
    assert "8.0°" in decoded
    assert "G93" in decoded

    # 2. UTF-16 LE / BE BOM
    sample = "G21\nG90\nG0 X10.0\n"
    assert decode_gcode_bytes(sample.encode("utf-16-le").rjust(len(sample) * 2 + 2, b"\x00")) != ""
    assert decode_gcode_bytes(b"\xff\xfe" + sample.encode("utf-16-le")) == sample
    assert decode_gcode_bytes(b"\xfe\xff" + sample.encode("utf-16-be")) == sample

    # 3. UTF-8 BOM
    assert decode_gcode_bytes(b"\xef\xbb\xbf" + sample.encode("utf-8")) == sample

    # 4. Arbitrary latin-1 bytes fallback never raises UnicodeDecodeError
    raw_latin = b"; byte \x81 \x8d \xb0 \xff\nG0 X1.0\n"
    out_latin = decode_gcode_bytes(raw_latin)
    assert "G0 X1.0" in out_latin


def test_compile_all_three_real_workspace_nc_files_and_auto_fit_wcs() -> None:
    manifest = _load_manifest(MR_AE20_DIR)

    # --- 1. endface_grinding_10mm_4flute.nc (0xb0 byte + G93 + A->C + X>140 soft limit) ---
    nc_endface = decode_gcode_bytes((OUTPUT_DIR / "endface_grinding_10mm_4flute.nc").read_bytes())
    res_raw = compile_gcode_to_msteps(
        nc_endface,
        manifest,
        program_name="endface_grinding_10mm_4flute.nc",
        dialect="auto",
        auto_fit_wcs=False,
    )
    assert res_raw.resolved_dialect == "grinder_4axis"
    assert res_raw.applied_axis_aliases == {"A": "C"}
    assert res_raw.total_lines == 93
    assert res_raw.program_bbox.min_axes["X"] == pytest.approx(0.0, abs=1e-6)
    assert res_raw.program_bbox.max_axes["X"] == pytest.approx(253.864, abs=1e-6)
    assert res_raw.program_bbox.min_axes["Z"] == pytest.approx(48.744, abs=1e-6)
    assert res_raw.program_bbox.max_axes["Z"] == pytest.approx(61.892, abs=1e-6)
    assert res_raw.program_bbox.max_axes["C"] == pytest.approx(270.0, abs=1e-6)
    assert len(res_raw.soft_limit_warnings) > 0
    assert any(w.axis == "X" and w.value > 140.0 for w in res_raw.soft_limit_warnings)

    # Line 19: G1 X253.864 Y0.000 Z55.820 A0.000 F1.297 -> exact G93 duration 60/1.297
    step_19 = next(s for s in res_raw.msteps_doc.steps if s.source_line == 19)
    assert step_19.feed_mode == "G93"
    assert step_19.duration_s == pytest.approx(60.0 / 1.297, rel=1e-5)
    assert res_raw.estimated_duration_s > 300.0

    # Auto-fit WCS centers X inside [-140, 140] -> zero soft-limit warnings!
    res_fit, frames_fit = compile_gcode_to_frames(
        nc_endface,
        manifest,
        program_name="endface_grinding_10mm_4flute.nc",
        dialect="auto",
        auto_fit_wcs=True,
    )
    assert res_fit.soft_limit_warnings == []
    assert res_fit.applied_wcs_offsets["G54"]["X"] == pytest.approx(-126.932, abs=1e-3)
    assert len(frames_fit) == res_fit.total_frames > 100
    assert all(-140.0 - 1e-6 <= f.axes["X"] <= 140.0 + 1e-6 for f in frames_fit)

    # Execute through TrajectoryPlayer on mr_ae20_4axis_grinder
    player = TrajectoryPlayer.from_manifest_and_msteps(manifest, MR_AE20_DIR, res_fit.msteps_doc)
    assert len(player.frames) == len(frames_fit)
    first_rec = player.evaluate_frame(0)
    assert first_rec.source_line is not None
    assert first_rec.feed_mode in ("G93", "G94")

    # --- 2. planner_legacy_mode.nc (N-numbers + G94) ---
    nc_legacy = decode_gcode_bytes((OUTPUT_DIR / "planner_legacy_mode.nc").read_bytes())
    res_legacy, frames_legacy = compile_gcode_to_frames(
        nc_legacy,
        manifest,
        program_name="planner_legacy_mode.nc",
        dialect="auto",
        auto_fit_wcs=False,
    )
    assert res_legacy.resolved_dialect == "grinder_4axis"
    assert res_legacy.applied_axis_aliases == {"A": "C"}
    assert res_legacy.soft_limit_warnings == []
    assert res_legacy.total_lines == 93
    step_24 = next(s for s in res_legacy.msteps_doc.steps if s.source_line == 24)
    assert "N110" in step_24.source_text
    assert step_24.feed_mode == "G94"
    assert step_24.duration_s > 0.1
    assert len(frames_legacy) > 50

    # --- 3. planner_research_mode.nc (N-numbers + G93) ---
    nc_research = decode_gcode_bytes((OUTPUT_DIR / "planner_research_mode.nc").read_bytes())
    res_res_raw = compile_gcode_to_msteps(
        nc_research,
        manifest,
        program_name="planner_research_mode.nc",
        auto_fit_wcs=False,
    )
    assert len(res_res_raw.soft_limit_warnings) > 0
    res_res_fit, frames_res_fit = compile_gcode_to_frames(
        nc_research,
        manifest,
        program_name="planner_research_mode.nc",
        auto_fit_wcs=True,
    )
    assert res_res_fit.soft_limit_warnings == []
    assert res_res_fit.total_lines == 90
    assert len(frames_res_fit) > 100


def test_g2_g3_arcs_ijk_and_r_planes_g17_g18_g19_and_helical_accuracy() -> None:
    manifest = _load_manifest(MR_AE20_DIR)

    # G17 XY CCW quarter circle (G3) + CW semicircle (G2 with R) + helical Z + G18 ZX + G19 YZ
    gcode = """
    G21 G90 G94
    G17
    G0 X10.0 Y0.0 Z0.0
    G3 X0.0 Y10.0 Z4.0 I-10.0 J0.0 F300.0
    G2 X10.0 Y0.0 R10.0 F300.0
    G3 X10.0 Y0.0 I-10.0 J0.0 F300.0
    G18
    G0 X10.0 Y0.0 Z0.0
    G3 X0.0 Z10.0 I-10.0 K0.0 F300.0
    G19
    G0 X0.0 Y10.0 Z0.0
    G3 Y0.0 Z10.0 J-10.0 K0.0 F300.0
    """
    res, frames = compile_gcode_to_frames(gcode, manifest, max_steps_per_block=20)

    # Check G17 helical CCW arc (line 5)
    line5_entry = next(e for e in res.lines if e.line_number == 5)
    assert line5_entry.is_motion is True
    arc1 = frames[line5_entry.first_frame_index : line5_entry.last_frame_index + 1]
    assert len(arc1) >= 18  # 90 deg / <5 deg => >= 19 steps!
    prev_ang = 0.0
    for f in arc1:
        r = math.hypot(f.axes["X"], f.axes["Y"])
        assert abs(r - 10.0) < 1e-3
        ang = math.degrees(math.atan2(f.axes["Y"], f.axes["X"]))
        if ang < -1e-6:
            ang += 360.0
        assert ang - prev_ang <= 5.0 + 1e-6
        prev_ang = ang
    assert arc1[-1].axes["X"] == pytest.approx(0.0, abs=1e-3)
    assert arc1[-1].axes["Y"] == pytest.approx(10.0, abs=1e-3)
    assert arc1[-1].axes["Z"] == pytest.approx(4.0, abs=1e-3)

    # Check G2 CW minor arc with R=10.0 (line 6): from (0, 10) back to (10, 0) in 1st quadrant (X>=0, Y>=0)
    line6_entry = next(e for e in res.lines if e.line_number == 6)
    arc_r = frames[line6_entry.first_frame_index : line6_entry.last_frame_index + 1]
    assert len(arc_r) >= 18
    for f in arc_r:
        assert abs(math.hypot(f.axes["X"], f.axes["Y"]) - 10.0) < 1e-3
        assert f.axes["X"] >= -1e-6 and f.axes["Y"] >= -1e-6
    assert arc_r[-1].axes["X"] == pytest.approx(10.0, abs=1e-3)
    assert arc_r[-1].axes["Y"] == pytest.approx(0.0, abs=1e-3)

    # Check G2 CW major arc (R < 0, 270 deg) from (10, 0) to (0, 10) -> centered at (0, 0), passes (0, -10) and (-10, 0)
    gcode_major = "G21 G90 G94\nG0 X10.0 Y0.0\nG2 X0.0 Y10.0 R-10.0 F300.0\n"
    res_maj, frames_maj = compile_gcode_to_frames(gcode_major, manifest)
    maj_entry = next(e for e in res_maj.lines if e.line_number == 3)
    maj_arc = frames_maj[maj_entry.first_frame_index : maj_entry.last_frame_index + 1]
    assert len(maj_arc) >= 54  # 270 deg / <5 deg => >= 55 steps
    assert any(f.axes["X"] < -9.5 for f in maj_arc)
    assert any(f.axes["Y"] < -9.5 for f in maj_arc)
    for f in maj_arc:
        assert abs(math.hypot(f.axes["X"], f.axes["Y"]) - 10.0) < 1e-3
    assert maj_arc[-1].axes["X"] == pytest.approx(0.0, abs=1e-3)
    assert maj_arc[-1].axes["Y"] == pytest.approx(10.0, abs=1e-3)

    # Check G3 CCW major arc (R < 0, 270 deg) from (10, 0) to (0, 10) -> centered at (10, 10), passes (20, 10) and (10, 20)
    gcode_major_ccw = "G21 G90 G94\nG0 X10.0 Y0.0\nG3 X0.0 Y10.0 R-10.0 F300.0\n"
    res_maj2, frames_maj2 = compile_gcode_to_frames(gcode_major_ccw, manifest)
    maj2_entry = next(e for e in res_maj2.lines if e.line_number == 3)
    maj2_arc = frames_maj2[maj2_entry.first_frame_index : maj2_entry.last_frame_index + 1]
    assert len(maj2_arc) >= 54
    assert any(f.axes["X"] > 19.5 for f in maj2_arc)
    assert any(f.axes["Y"] > 19.5 for f in maj2_arc)
    for f in maj2_arc:
        assert abs(math.hypot(f.axes["X"] - 10.0, f.axes["Y"] - 10.0) - 10.0) < 1e-3
    assert maj2_arc[-1].axes["X"] == pytest.approx(0.0, abs=1e-3)
    assert maj2_arc[-1].axes["Y"] == pytest.approx(10.0, abs=1e-3)

    # Check full 360 circle (line 7) -> >= 72 frames for <5 deg chord accuracy
    line7_entry = next(e for e in res.lines if e.line_number == 7)
    full_circle = frames[line7_entry.first_frame_index : line7_entry.last_frame_index + 1]
    assert len(full_circle) >= 73
    for f in full_circle:
        assert abs(math.hypot(f.axes["X"], f.axes["Y"]) - 10.0) < 1e-3
    assert full_circle[-1].axes["X"] == pytest.approx(10.0, abs=1e-3)
    assert full_circle[-1].axes["Y"] == pytest.approx(0.0, abs=1e-3)

    # Check G18 ZX arc (line 10): X^2 + Z^2 == 10^2
    line10_entry = next(e for e in res.lines if e.line_number == 10)
    g18_arc = frames[line10_entry.first_frame_index : line10_entry.last_frame_index + 1]
    assert len(g18_arc) >= 18
    for f in g18_arc:
        assert abs(math.hypot(f.axes["X"], f.axes["Z"]) - 10.0) < 1e-3
    assert g18_arc[-1].axes["X"] == pytest.approx(0.0, abs=1e-3)
    assert g18_arc[-1].axes["Z"] == pytest.approx(10.0, abs=1e-3)

    # Check G19 YZ arc (line 13): Y^2 + Z^2 == 10^2
    line13_entry = next(e for e in res.lines if e.line_number == 13)
    g19_arc = frames[line13_entry.first_frame_index : line13_entry.last_frame_index + 1]
    assert len(g19_arc) >= 18
    for f in g19_arc:
        assert abs(math.hypot(f.axes["Y"], f.axes["Z"]) - 10.0) < 1e-3
    assert g19_arc[-1].axes["Y"] == pytest.approx(0.0, abs=1e-3)
    assert g19_arc[-1].axes["Z"] == pytest.approx(10.0, abs=1e-3)


def test_g20_inches_g90_g91_g95_g4_dwell_and_g55_wcs() -> None:
    manifest = _load_manifest(MR_AE20_DIR)
    gcode = """
    G20 G90 G95
    M3 S1000
    G55
    G0 X1.0 Y0.0 Z0.0
    G91
    G1 X1.0 F0.1
    G4 P0.5
    """
    res, frames = compile_gcode_to_frames(
        gcode,
        manifest,
        wcs_offsets={"G54": {"X": 0.0}, "G55": {"X": -50.0}},
    )
    # 1.0 inch = 25.4 mm, plus G55 X=-50.0 => X = -24.6
    line5 = next(e for e in res.lines if e.line_number == 5)
    assert frames[line5.last_frame_index].axes["X"] == pytest.approx(-24.6, abs=1e-4)

    # Incremental +1.0 inch (+25.4 mm) => X = +0.8
    line7 = next(e for e in res.lines if e.line_number == 7)
    assert frames[line7.last_frame_index].axes["X"] == pytest.approx(0.8, abs=1e-4)

    # G95: F=0.1 in/rev * 25.4 = 2.54 mm/rev; S=1000 rpm -> 2540 mm/min; 25.4mm takes 0.6s
    step_g95 = next(s for s in res.msteps_doc.steps if s.source_line == 7)
    assert step_g95.feed_mode == "G95"
    assert step_g95.duration_s == pytest.approx(0.6, rel=1e-4)

    # Dwell 0.5s
    step_dwell = next(s for s in res.msteps_doc.steps if s.source_line == 8)
    assert step_dwell.duration_s == pytest.approx(0.5, abs=1e-6)


def test_g38_2_probe_latch_sub_0_1_um_via_trajectory_player() -> None:
    manifest = _load_manifest(MR_AE20_DIR)
    wp = build_workpiece_blank_solid(diameter_mm=12.0, length_mm=75.0, stickout_mm=35.0)
    gcode = """
    G21 G90 G94
    G0 X-75.0 Y-90.0 Z-40.0 C0.0
    G38.2 X-54.0 F50.0
    G0 X-115.0 Y-45.0 Z30.0
    """
    res = compile_gcode_to_msteps(gcode, manifest)
    player = TrajectoryPlayer.from_manifest_and_msteps(
        manifest,
        MR_AE20_DIR,
        res.msteps_doc,
        workpiece_solid=wp,
    )
    summary = player.run_all(stop_on_crash=True)
    assert summary.crashed is False
    assert len(summary.probe_events) == 1
    ev = summary.probe_events[0]
    assert ev.sensor_id == "LTC0_TOOL_SETTER"
    assert ev.plc_input == "IN20"
    assert ev.bisection_iterations >= 12
    assert ev.overtravel_exceeded is False
    assert ev.fault_code is None


def test_smc606_iec_process_io_and_msteps_json_roundtrip() -> None:
    laser_manifest = _load_manifest(LASER_DIR)
    laser_gcode = """
    G21 G90 G94
    G0 X0.0 Y150.0 Z114.0 A0.0
    M62
    G1 X0.0 Y250.0 Z114.0 F1200.0
    M63
    """
    res_l, frames_l = compile_gcode_to_frames(laser_gcode, laser_manifest, dialect="smc606_iec")
    assert res_l.resolved_dialect == "smc606_iec"
    cut_frames = [f for f in frames_l if not f.is_rapid]
    assert len(cut_frames) > 0
    assert all(f.process_io and f.process_io.get("laser_on") is True for f in cut_frames)

    welder_manifest = _load_manifest(WELDER_DIR)
    welder_gcode = "G21 G90 G94\nM3\nG1 X400 Y500 Z100 F600\nM5\n"
    _, frames_w = compile_gcode_to_frames(welder_gcode, welder_manifest, dialect="auto")
    assert any(f.process_io and f.process_io.get("DO_ArcStart") is True for f in frames_w)

    painter_manifest = _load_manifest(PAINTER_DIR)
    painter_gcode = "G21 G90 G94\nM3\nG1 X1250 Y600 Z183 F1200\nM5\n"
    _, frames_p = compile_gcode_to_frames(painter_gcode, painter_manifest, dialect="auto")
    assert any(f.process_io and f.process_io.get("DO_Fluid_Needle") is True for f in frames_p)

    # MachineStepsDocument JSON export/import with two_pos_link & gantry_sync
    doc = MachineStepsDocument(
        machine_id=laser_manifest.machine_id,
        program_name="roundtrip.msteps.json",
        steps=[
            MachineStep(
                step_id=1,
                source_line=1,
                source_text="G140",
                actions=[StepAction(type="gantry_sync", locked=True, mode="G140")],
            ),
            MachineStep(
                step_id=2,
                source_line=2,
                source_text="CLAMP_CLOSE",
                actions=[StepAction(type="two_pos_link", axis_name="U", state="max", target_value=20.0)],
            ),
            MachineStep(
                step_id=3,
                source_line=3,
                source_text="T2 M6",
                active_pocket="T2",
                active_tool_id="wheel_12v9_d125_rim10",
                actions=[StepAction(type="load_tool", pocket_id="T2", tool_id="wheel_12v9_d125_rim10")],
            ),
        ],
    )
    raw_json = doc.model_dump_json()
    reloaded = MachineStepsDocument.model_validate_json(raw_json)
    frames_rt, _ = compile_msteps_to_frames(reloaded, laser_manifest)
    assert any(f.axes.get("U") == pytest.approx(20.0) for f in frames_rt)
    assert frames_rt[-1].active_pocket == "T2"
    assert frames_rt[-1].active_tool_id == "wheel_12v9_d125_rim10"


def test_tool_library_builds_watertight_solids_for_all_8_kinds() -> None:
    store = ToolLibraryStore()
    tools = store.list_tools()
    expected_ids = {
        "wheel_1a1_d150_w16",
        "wheel_12v9_d125_rim10",
        "wheel_11v9_d100_rim8",
        "endmill_flat_d10_l75",
        "endmill_ball_d8_l65",
        "chamfer_90deg_d12",
        "disk_cutter_d80_w4",
        "drill_118deg_d6",
    }
    assert expected_ids.issubset({t.tool_id for t in tools})

    for tool in tools:
        solid = build_tool_link_solid(tool)
        assert solid.is_watertight is True, f"{tool.tool_id} not watertight"
        assert solid.volume_mm3 > 0.0
        extents = solid.local_bounds[1] - solid.local_bounds[0]
        expected_od = max(tool.diameter_mm, tool.shank_diameter_mm)
        assert extents[0] == pytest.approx(expected_od, rel=0.02)
        assert extents[1] == pytest.approx(expected_od, rel=0.02)
        assert extents[2] == pytest.approx(tool.length_mm, abs=0.2)
        if tool.kind in ("grinding_wheel_1a1", "cup_wheel_12v9", "flaring_cup_11v9"):
            assert len(solid.abrasive_segments) >= 1

    # Custom tool upsert
    custom = ToolDefinition(
        tool_id="custom_cup_d90",
        name="Custom 12V9 D90",
        kind="cup_wheel_12v9",
        diameter_mm=90.0,
        length_mm=18.0,
        flute_or_rim_length_mm=8.0,
        shank_diameter_mm=20.0,
        bore_or_hub_diameter_mm=20.0,
    )
    store.upsert_tool(custom)
    assert store.get_tool("custom_cup_d90").diameter_mm == 90.0

    # Target link resolution
    grinder_m = _load_manifest(MR_AE20_DIR)
    assert resolve_target_tool_link_id(grinder_m) == "grinding_wheel"
    assert resolve_target_tool_link_id(_load_manifest(LASER_DIR)) == "laser_nozzle"
    assert resolve_target_tool_link_id(_load_manifest(WELDER_DIR)) == "weld_torch"
    assert resolve_target_tool_link_id(_load_manifest(PAINTER_DIR)) == "spray_gun"
    cfg = default_tooling_config_for_manifest(grinder_m)
    assert cfg.target_tool_link_id == "grinding_wheel"
    assert "T1" in cfg.pockets and "T2" in cfg.pockets
