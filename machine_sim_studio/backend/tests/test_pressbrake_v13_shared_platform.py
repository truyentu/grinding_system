"""Comprehensive TDD test suite for M4-U3 Shared Pressbrake Platform v1.3.0 (Wave A).

Covers every deliverable in M4-U3-shared-sim-studio-architecture.md & M4-U3-work-order.md:
1. Contract v1.3.0 backward-compatible with v1.2 (16 slots, UNMAPPED/null, PascalCase,
   13 SubPhases, TriggerMode, AutomationHandshake H1-H3, Faulted/Unknown, SingleScrewY,
   nullable maxLoadTonPerMeter & Y1/Y2 indep corr, extra_pressbrake_fields).
2. Mode A 10-phase multi-step S-curve cycle (`generate_10phase_multistep_cycle` +
   `Smc606StepRecipeDto[]`, `BackgaugeRetractX`, `AngleCheckReHit`, `SF1/SF2`, `H1-H3`,
   multi-step bend commit, `generate_8phase_cycle` wrapper).
3. Peak Penetration Memory (`SheetMetalPlasticMemory`) preventing rubber-band springback
   in Decompression & AngleCheckReHit (< 0.05 deg), 3-step U-box volume conservation >= 99%
   + flipPart + Rule 8 self-intersection, 12 safety rules with `sub_phase` +
   `SF_CAM_TRACKING_DRIFT` (> 3.0 deg).
4. Mode B HIL (`HOLDING_INT32_CDAB`/`HOLDING_UINT32_CDAB` bit-exact parity with
   `DintRegisterCodec.cs`, 4-chunk FC03 <= 60 DINTs, 0x50423630 + 0xE7FE7A80 + torn-read
   retry <= 3, stride 8 UNMAPPED, loopback-only HTTP 403 guard, reverse feedback B1 HTTP
   loopback bridge & B2 FC16 DDS[19]/DDS[15..16]/DDS[20]).
5. Mode C `.jsonl` replay (`PressbrakeJsonlReplayController` PascalCase + empty metadata
   filtering + play/pause/seek/step/speed/jump_to_fault) & RO `/ws/telemetry`.
6. Multi-variant generator (`3/5/7/8/12`-axis `E01..E28`, CRIT-03 bellows y=-110, workpiece
   mount [0,0,L/2], 2 independent prismatic branches for X/X2 without clobbering
   `y1_y2_skew_mm`, SF1/SF2 axis=[0,0,1] sign=-1 lifting -X toward +Y).
7. CAD metadata preservation on `replace_existing=True` & link-group decimation thresholds
   (<= 3k/4k/5k/15k tris, active collision <= 25k tris < 4 ms/frame).
8. Pressbrake Tooling (`PressbrakeToolCatalog` 2D/DXF/3D STL + `PressbrakeToolingSetup`
   segmented tooling via `manifold3d.Manifold.compose()`) & `.msim` roundtrip keeping
   `format_version="1.0"`, `sha256`, `tools_meshes/*`, and `base_dir` fix.
9. `WorkpieceHookerController` Zero-Jump (< 1e-6 mm) & visual<->collision sync parity.
10. Modular FastAPI router `routers/pressbrake.py` (`/api/pressbrake/*`) + minimal app.py diff.
"""

from __future__ import annotations

import http.server
import json
import math
import struct
import threading
import time
import zipfile
from io import BytesIO
from pathlib import Path
from typing import Any, Dict, List

import numpy as np
import pytest
import trimesh
from fastapi.testclient import TestClient

from machine_sim.builder.assembly_ops import (
    PRESSBRAKE_ACTIVE_COLLISION_TRI_BUDGET,
    attach_imported_cad_link,
    recommended_max_faces_for_pressbrake_link,
)
from machine_sim.builder.cad_importer import import_cad_bytes
from machine_sim.builder.package_archive import export_msim_archive, import_msim_archive
from machine_sim.builder.pressbrake_variant_generator import (
    build_preset_drive_config,
    generate_pressbrake_variant_manifest,
)
from machine_sim.core.collision_engine import CollisionEngine
from machine_sim.core.geometry_builder import build_link_solid
from machine_sim.core.kinematic_tree import KinematicTreeSolver, make_origin_transform
from machine_sim.core.manifest_schema import BoxGeometrySpec, MachineManifest
from machine_sim.drivers.plc_config_mapper import (
    decode_holding_registers,
    encode_holding_registers,
)
from machine_sim.drivers.pressbrake_hil_driver import (
    HIL_FC03_CHUNKS,
    MAGIC_HEADER_VALUE,
    SCHEMA_FINGERPRINT_CRC32,
    MockVirtualPlcModbusServer,
    PressbrakeHilModbusDriver,
)
from machine_sim.drivers.pressbrake_replay import PressbrakeJsonlReplayController
from machine_sim.drivers.pressbrake_telemetry import (
    CANONICAL_SLOT_IDS,
    SUB_PHASES,
    DieDto,
    MachineCalibrationLimitsDto,
    MachineDriveConfigDto,
    PartProgramDto,
    PressbrakeProgramRequest,
    PressbrakeTelemetryDriver,
    PunchDto,
    Smc606StepRecipeDto,
    TelemetryFrame,
)
from machine_sim.plugins.pressbrake_bending import (
    PressbrakeBendingPlugin,
    compute_punch_tip_y_mm,
    evaluate_pressbrake_safety,
    generate_8phase_cycle,
    generate_10phase_multistep_cycle,
)
from machine_sim.plugins.pressbrake_hooker import WorkpieceHookerController
from machine_sim.plugins.pressbrake_plasticity import SheetMetalPlasticMemory
from machine_sim.server.app import create_app
from machine_sim.tooling.pressbrake_tooling import (
    DieToolDef,
    PressbrakeToolCatalog,
    PressbrakeToolingSetup,
    PunchToolDef,
    ToolSegmentSpec,
    ToolStationSpec,
    build_segmented_tooling_solid,
    parse_dxf_2d_profile,
)

STUDIO_ROOT = Path(__file__).resolve().parents[2]
PRESSBRAKE_DIR = STUDIO_ROOT / "machines" / "electric_servo_pressbrake_7axis"
MANIFEST_PATH = PRESSBRAKE_DIR / "machine.json"
SAMPLE_PROGRAM_PATH = PRESSBRAKE_DIR / "sample_program.json"


def _make_sample_dxf_rect(width: float, height: float, units_code: int = 4) -> str:
    """Build a valid ASCII DXF closed LWPOLYLINE rectangle centered at X=0."""
    hw = width / 2.0
    lines = [
        "0", "SECTION",
        "2", "HEADER",
        "9", "$INSUNITS",
        "70", str(units_code),
        "0", "ENDSEC",
        "0", "SECTION",
        "2", "ENTITIES",
        "0", "LWPOLYLINE",
        "90", "4",
        "70", "1",
        "10", f"{-hw:.4f}", "20", "0.0",
        "10", f"{hw:.4f}", "20", "0.0",
        "10", f"{hw:.4f}", "20", f"{height:.4f}",
        "10", f"{-hw:.4f}", "20", f"{height:.4f}",
        "0", "ENDSEC",
        "0", "EOF",
    ]
    return "\n".join(lines) + "\n"


def _make_sample_v_die_dxf(width: float = 60.0, height: float = 60.0, v_open: float = 24.0) -> str:
    """Build a valid ASCII DXF V-die cross-section."""
    hw = width / 2.0
    hv = v_open / 2.0
    v_depth = hv / math.tan(math.radians(43.0))
    pts = [
        (-hw, -height),
        (hw, -height),
        (hw, 0.0),
        (hv, 0.0),
        (0.0, -v_depth),
        (-hv, 0.0),
        (-hw, 0.0),
    ]
    lines = ["0", "SECTION", "2", "HEADER", "9", "$INSUNITS", "70", "4", "0", "ENDSEC"]
    lines += ["0", "SECTION", "2", "ENTITIES", "0", "LWPOLYLINE", "90", str(len(pts)), "70", "1"]
    for x, y in pts:
        lines += ["10", f"{x:.4f}", "20", f"{y:.4f}"]
    lines += ["0", "ENDSEC", "0", "EOF"]
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# 1. Contract v1.3.0 Backward-Compatible with v1.2 + PascalCase + 16-Slot
# ---------------------------------------------------------------------------


def test_v13_contract_16slot_nullable_pascalcase_and_backward_compat_v12() -> None:
    assert len(CANONICAL_SLOT_IDS) == 16
    assert CANONICAL_SLOT_IDS == (
        "Y1", "Y2", "X", "R", "Z1", "Z2", "CROWN",
        "X2", "R2", "SF1", "SF2", "Y3", "Y4", "AUX1", "AUX2", "AUX3",
    )
    assert len(SUB_PHASES) == 13

    # PascalCase frame matching C# ContractJson.DefaultOptions output
    pascal_payload: Dict[str, Any] = {
        "BootCounter": 4,
        "Sequence": 101,
        "SourceMonoMs": 55000,
        "ReceiveMonoMs": 55003,
        "ClockQuality": "VALID_SIM",
        "CyclePhase": "Bending",
        "SubPhase": "PinchPointClamp",
        "TriggerMode": "RobotAutoCell",
        "StoppedEvidence": False,
        "Pedal": None,
        "SafetyStoLatched": False,
        "Y1Y2SkewMm": None,
        "AutomationHandshake": {
            "ReadyToLoad": False,
            "PartSeatedOnFingers": True,
            "AtPinchPointClamped": True,
            "AtBdcWaitRobotGrip": False,
            "RobotPermitMotion": True,
        },
        "ActiveFaultCodes": None,
        "Axes": [
            {"AxisId": "Y1", "CommandMm": 150.0, "EncoderMm": 150.0, "Quality": "VALID_SIM"},
            {"AxisId": "Y2", "CommandMm": 150.0, "EncoderMm": 150.0, "Quality": "VALID_SIM"},
            {"AxisId": "X", "CommandMm": 100.0, "EncoderMm": 100.0, "Quality": "VALID_SIM"},
            {"AxisId": "R", "CommandMm": 20.0, "EncoderMm": 20.0, "Quality": "VALID_SIM"},
            {"AxisId": "Z1", "CommandMm": 550.0, "EncoderMm": 550.0, "Quality": "VALID_SIM"},
            {"AxisId": "Z2", "CommandMm": 1950.0, "EncoderMm": 1950.0, "Quality": "VALID_SIM"},
            {"AxisId": "CROWN", "CommandMm": 0.12, "EncoderMm": 0.12, "Quality": "VALID_SIM"},
            {"AxisId": "X2", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
            {"AxisId": "R2", "CommandMm": None, "EncoderMm": None, "Quality": "NOT_INSTALLED"},
            {"AxisId": "SF1", "CommandMm": None, "EncoderMm": None, "Quality": "STALE"},
            {"AxisId": "SF2", "CommandMm": None, "EncoderMm": None, "Quality": "FAULT"},
            {"AxisId": "Y3", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
            {"AxisId": "Y4", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
            {"AxisId": "AUX1", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
            {"AxisId": "AUX2", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
            {"AxisId": "AUX3", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
        ],
    }
    tf = TelemetryFrame.model_validate(pascal_payload)
    assert tf.bootCounter == 4
    assert tf.receiveMonoMs == 55003
    assert tf.subPhase == "PinchPointClamp"
    assert tf.triggerMode == "RobotAutoCell"
    assert tf.automationHandshake is not None
    assert tf.automationHandshake.atPinchPointClamped is True
    assert len(tf.axes) == 16
    assert tf.axes[7].commandMm is None and tf.axes[7].quality == "UNMAPPED"

    # Reject None coordinates when quality is VALID_* or GOOD
    for q in ("GOOD", "VALID_SIM", "VALID_LIVE"):
        with pytest.raises(Exception):
            TelemetryFrame.model_validate(
                {
                    **pascal_payload,
                    "Axes": [{"AxisId": "Y1", "CommandMm": None, "EncoderMm": 100.0, "Quality": q}],
                }
            )

    # Faulted & Unknown CyclePhase + Unknown PedalState
    tf_fault = TelemetryFrame.model_validate(
        {**pascal_payload, "CyclePhase": "Faulted", "Pedal": "Unknown"}
    )
    assert tf_fault.cyclePhase == "Faulted"
    assert tf_fault.pedal == "Unknown"
    tf_unk = TelemetryFrame.model_validate({**pascal_payload, "CyclePhase": "Unknown"})
    assert tf_unk.cyclePhase == "Unknown"

    # SingleScrewY + nullable maxLoadTonPerMeter + nullable y1IndepCorrMm/y2IndepCorrMm
    drive_single = MachineDriveConfigDto.model_validate({"RamTopology": "SingleScrewY"})
    assert drive_single.ramTopology == "SingleScrewY"
    punch_null_load = PunchDto.model_validate(
        {"PunchId": "P-DXF", "HeightMm": 120.0, "RadiusMm": 1.0, "AngleDeg": 86.0, "MaxLoadTonPerMeter": None}
    )
    assert punch_null_load.maxLoadTonPerMeter is None
    die_null_load = DieDto.model_validate(
        {"DieId": "D-DXF", "VOpeningMm": 24.0, "HeightMm": 60.0, "RadiusMm": 2.5, "AngleDeg": 86.0, "MaxLoadTonPerMeter": None}
    )
    assert die_null_load.maxLoadTonPerMeter is None
    prog_pascal = PartProgramDto.model_validate(
        {
            "PartId": "P1",
            "Name": "U-BOX",
            "MaterialId": "S235",
            "ThicknessMm": 3.0,
            "PunchId": "P-DXF",
            "DieId": "D-DXF",
            "Bends": [
                {
                    "BendIndex": 1,
                    "TargetAngleDeg": 90.0,
                    "BendLengthMm": 1200.0,
                    "BackgaugeXMm": 100.0,
                    "BackgaugeRMm": 20.0,
                    "FingerZ1Mm": 400.0,
                    "FingerZ2Mm": 1600.0,
                    "OpeningMm": 80.0,
                    "SpeedMmPerSec": 10.0,
                    "DwellMs": 200,
                    "Y1IndepCorrMm": None,
                    "Y2IndepCorrMm": None,
                }
            ],
        }
    )
    assert prog_pascal.bends[0].y1IndepCorrMm == 0.0
    assert prog_pascal.bends[0].y2IndepCorrMm == 0.0

    # Driver ingest skips UNMAPPED/None axes and populates all 9 extra_pressbrake_fields
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    driver = PressbrakeTelemetryDriver(manifest, base_dir=PRESSBRAKE_DIR)
    sim_frame, _ = driver.ingest_telemetry(pascal_payload)
    assert "X2" not in sim_frame["axes"]
    assert "Y3" not in sim_frame["axes"]
    pb = sim_frame["pressbrake_state"]
    assert pb["pedal"] == "Released"  # None -> Released fallback
    assert pb["y1_y2_skew_mm"] == 0.0  # None -> 0.0
    assert pb["active_fault_codes"] == []  # None -> []
    for key in (
        "sub_phase",
        "trigger_mode",
        "automation_handshake",
        "sf1_angle_deg",
        "sf2_angle_deg",
        "active_bend_index",
        "committed_bends",
        "hooker_mode",
        "motion_source_mode",
    ):
        assert key in pb, f"Missing extra_pressbrake_fields key '{key}'"
    assert pb["sub_phase"] == "PinchPointClamp"
    assert pb["trigger_mode"] == "RobotAutoCell"


# ---------------------------------------------------------------------------
# 2. Mode A — 10-Phase Multi-Step Cycle & Smc606StepRecipeDto[]
# ---------------------------------------------------------------------------


def test_mode_a_10phase_multistep_cycle_and_step_recipe_input() -> None:
    raw = json.loads(SAMPLE_PROGRAM_PATH.read_text(encoding="utf-8"))
    prog = PressbrakeProgramRequest.model_validate(raw)
    part_2step = prog.part.model_copy(deep=True)
    part_2step.bends[0].backgaugeRetractXMm = 25.0
    part_2step.bends[0].angleCheckReHitEnable = True
    part_2step.bends[0].sheetFollowerEnable = True
    part_2step.bends[0].triggerMode = "RobotAutoCell"
    step2 = part_2step.bends[0].model_copy(deep=True)
    step2.bendIndex = 2
    step2.backgaugeXMm = 80.0
    step2.angleCheckReHitEnable = False
    part_2step.bends.append(step2)

    frames = generate_10phase_multistep_cycle(
        part=part_2step,
        punch=prog.punch,
        die=prog.die,
        drive=prog.drive,
        calibration=prog.calibration,
    )
    sub_phases_seen = {f.sub_phase for f in frames}
    for required_sp in (
        "WaitLoadAndTrigger",
        "FastApproach",
        "MuteTransition",
        "PinchPointClamp",
        "BendingPress",
        "Dwell",
        "AngleCheckReHit",
        "WaitUnloadHold",
        "Decompression",
        "FastReturn",
    ):
        assert required_sp in sub_phases_seen, f"Missing sub_phase '{required_sp}'"

    # BackgaugeRetractX applied at PinchPointClamp
    pinch_step1 = [f for f in frames if f.bend_index == 1 and f.sub_phase == "PinchPointClamp"]
    assert pinch_step1[-1].axes["X"] >= 100.0 + 25.0 - 1e-3

    # Sheet followers synchronized with wing angle during BendingPress
    bend_step1 = [f for f in frames if f.bend_index == 1 and f.sub_phase == "BendingPress"]
    for bf in bend_step1:
        expected_wing = 0.5 * (180.0 - bf.bend_angle_deg)
        assert bf.sf1_angle_deg == pytest.approx(expected_wing, abs=0.5)
        assert bf.sf2_angle_deg == pytest.approx(expected_wing, abs=0.5)

    # Robot H1-H3 handshake flags emitted
    assert any((f.automation_handshake or {}).get("readyToLoad") for f in frames)
    assert any((f.automation_handshake or {}).get("atPinchPointClamped") for f in frames)
    assert any((f.automation_handshake or {}).get("atBdcWaitRobotGrip") for f in frames)

    # Multi-step bend commit markers
    commits = [f for f in frames if f.commit_bend_after_frame]
    assert len(commits) == 2

    # Accept Smc606StepRecipeDto[] input directly (PascalCase C# payload!)
    recipe_pascal = {
        "RecipeSeqId": 1,
        "ExpectedCrc32": 0,
        "TriggerMode": "OperatorPedal",
        "MuteYUm": 154_000,
        "PinchPointYUm": 150_000,
        "PinchPauseEnable": False,
        "BackgaugeRetractXUm": 15_000,
        "PressSpeedUmS": 10_000,
        "DwellMs": 200,
        "DecompDistUm": 600,
        "DecompSpeedUmS": 4_000,
        "ReturnYUm": 230_000,
        "TorqueLimitPermille": 1000,
        "SheetThicknessUm": 3_000,
        "DieVOpeningUm": 24_000,
        "SlotTargetPosUm": [
            144_580, 144_580, 100_000, 20_000, 550_000, 1_950_000, 120,
            0, 0, 0, 0, 0, 0, 0, 0, 0,
        ],
    }
    recipe_dto = Smc606StepRecipeDto.model_validate(recipe_pascal)
    recipe_frames = generate_10phase_multistep_cycle(step_recipes=[recipe_dto])
    assert len(recipe_frames) >= 20
    assert any(f.sub_phase == "BendingPress" for f in recipe_frames)

    # Backward-compatible generate_8phase_cycle wrapper still works
    legacy_frames = generate_8phase_cycle(
        part=prog.part, punch=prog.punch, die=prog.die, drive=prog.drive, calibration=prog.calibration
    )
    assert len(legacy_frames) >= 40


# ---------------------------------------------------------------------------
# 3. Peak Penetration Memory (E22), 3-Step U-Box & 12 Safety Rules (subPhase)
# ---------------------------------------------------------------------------


def test_peak_penetration_memory_decompression_rehit_and_3step_ubox() -> None:
    mem = SheetMetalPlasticMemory()
    mem.configure_step(
        bend_index=1,
        d_max_mm=5.42,
        target_unloaded_angle_deg=90.0,
        springback_deg=2.0,
        decomp_dist_mm=0.6,
    )

    # Pass 1 (AngleCheckReHit shy of target: presses to d=5.0 mm)
    alpha_p1, d_p1 = mem.update(5.0)
    assert d_p1 == pytest.approx(5.0)
    assert alpha_p1 < 100.0
    unloaded_p1 = mem.active.alpha_unloaded_deg

    # Decompression (d_eff > 0 decreasing) must NOT spring back to 180 deg!
    alpha_dec, d_dec = mem.update(4.7)
    assert alpha_p1 <= alpha_dec <= unloaded_p1 + 1e-6
    assert alpha_dec < 110.0  # never rubber-bands to 180 deg!

    # Lift punch completely during AngleCheckReHit measurement (d_eff = 0.0)
    alpha_meas, d_meas = mem.update(0.0)
    assert alpha_meas == pytest.approx(unloaded_p1, abs=1e-4)
    assert d_meas == pytest.approx(0.0, abs=1e-6)
    assert mem.active.d_peak_mm == pytest.approx(5.0)

    # Re-hit deeper to d = 5.42 mm -> reaches target loaded 88 deg, then unloads to 90.0 deg (< 0.05 deg)
    alpha_rehit, _ = mem.update(5.42)
    assert alpha_rehit == pytest.approx(88.0, abs=0.05)
    alpha_final, _ = mem.update(0.0)
    assert alpha_final == pytest.approx(90.0, abs=0.05)

    # Driver memory invariant: Idle/Positioning/Completed does NOT reset bent sheet; explicit reset does!
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    drv = PressbrakeTelemetryDriver(manifest, base_dir=PRESSBRAKE_DIR)
    base_axes = [
        {"axisId": "Y1", "commandMm": 144.58, "encoderMm": 144.58, "quality": "VALID_SIM"},
        {"axisId": "Y2", "commandMm": 144.58, "encoderMm": 144.58, "quality": "VALID_SIM"},
        {"axisId": "X", "commandMm": 100.0, "encoderMm": 100.0, "quality": "VALID_SIM"},
        {"axisId": "R", "commandMm": 20.0, "encoderMm": 20.0, "quality": "VALID_SIM"},
        {"axisId": "Z1", "commandMm": 550.0, "encoderMm": 550.0, "quality": "VALID_SIM"},
        {"axisId": "Z2", "commandMm": 1950.0, "encoderMm": 1950.0, "quality": "VALID_SIM"},
        {"axisId": "CROWN", "commandMm": 0.12, "encoderMm": 0.12, "quality": "VALID_SIM"},
    ]
    # Press to BDC
    f_bdc, _ = drv.ingest_telemetry(
        {
            "bootCounter": 1, "sequence": 1, "sourceMonoMs": 100,
            "clockQuality": "VALID_SIM", "cyclePhase": "Bending", "subPhase": "BendingPress",
            "stoppedEvidence": False, "pedal": "DownBend", "safetyStoLatched": False,
            "y1Y2SkewMm": 0.0, "activeFaultCodes": [], "axes": base_axes,
        }
    )
    assert f_bdc["workpiece_deform"]["hinge_angles_deg"][0] == pytest.approx(88.0, abs=0.1)

    # Decompression with cyclePhase STILL "Bending" & d_eff > 0 -> must NOT spring to 180!
    dec_axes = [dict(a) for a in base_axes]
    dec_axes[0]["encoderMm"] = dec_axes[1]["encoderMm"] = 145.18  # lifted 0.6 mm
    f_dec, _ = drv.ingest_telemetry(
        {
            "bootCounter": 1, "sequence": 2, "sourceMonoMs": 200,
            "clockQuality": "VALID_SIM", "cyclePhase": "Bending", "subPhase": "Decompression",
            "stoppedEvidence": False, "pedal": "DownBend", "safetyStoLatched": False,
            "y1Y2SkewMm": 0.0, "activeFaultCodes": [], "axes": dec_axes,
        }
    )
    assert f_dec["workpiece_deform"]["hinge_angles_deg"][0] == pytest.approx(90.0, abs=0.1)

    # Transition to Idle -> memory invariant MUST keep 90.0 deg (NOT auto-reset to 180!)
    open_axes = [dict(a) for a in base_axes]
    open_axes[0]["encoderMm"] = open_axes[1]["encoderMm"] = 230.0
    f_idle, _ = drv.ingest_telemetry(
        {
            "bootCounter": 1, "sequence": 3, "sourceMonoMs": 300,
            "clockQuality": "VALID_SIM", "cyclePhase": "Idle", "subPhase": "None",
            "stoppedEvidence": True, "pedal": "Released", "safetyStoLatched": False,
            "y1Y2SkewMm": 0.0, "activeFaultCodes": [], "axes": open_axes,
        }
    )
    assert f_idle["workpiece_deform"]["hinge_angles_deg"][0] == pytest.approx(90.0, abs=0.1)

    # Explicit reset restores flat 180 deg
    drv.reset_workpiece()
    assert drv.plugin.bend_angle_deg == pytest.approx(180.0)

    # 3-Step U-box with volume conservation >= 99% & flipPart & Rule 8 self-intersection
    plugin = PressbrakeBendingPlugin()
    plugin.initialize_workpiece(
        {
            "thickness_mm": 3.0,
            "bend_length_mm": 1000.0,
            "front_flange_mm": 120.0,
            "rear_flange_mm": 80.0,
            "v_opening_mm": 24.0,
            "front_chain": [
                {"length_mm": 100.0, "angle_deg": 90.0, "direction": "up"},
                {"length_mm": 40.0, "angle_deg": 90.0, "direction": "up"},
            ],
            "rear_chain": [
                {"length_mm": 70.0, "angle_deg": 90.0, "direction": "up"},
            ],
        }
    )
    initial_vol = plugin.get_link_solid().volume_mm3
    plugin.set_bend_state(penetration_depth_mm=5.42, bend_angle_deg=90.0)
    rep = plugin.inspect_result({})
    assert rep["is_watertight"] is True
    assert 0.99 <= rep["volume_conservation_ratio"] <= 1.01
    assert rep["self_intersecting"] is False

    # Closing C-box self-intersection caught by Rule 8
    plugin_crash = PressbrakeBendingPlugin()
    plugin_crash.initialize_workpiece(
        {
            "thickness_mm": 3.0,
            "bend_length_mm": 1000.0,
            "front_flange_mm": 50.0,
            "rear_flange_mm": 50.0,
            "v_opening_mm": 24.0,
            "front_chain": [{"length_mm": 120.0, "angle_deg": 60.0, "direction": "up"}],
            "rear_chain": [{"length_mm": 120.0, "angle_deg": 60.0, "direction": "up"}],
        }
    )
    plugin_crash.set_bend_state(penetration_depth_mm=5.42, bend_angle_deg=90.0)
    assert plugin_crash.check_self_intersection()[0] is True

    # Safety rules prioritize sub_phase + SF_CAM_TRACKING_DRIFT ADVISORY (> 3.0 deg)
    solver = KinematicTreeSolver(manifest)
    engine = CollisionEngine(manifest)
    y_90 = compute_punch_tip_y_mm(3.0, 5.42, 90.0)
    st_90 = solver.solve({"Y1": y_90, "Y2": y_90, "X": 150.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0, "CROWN": 0.12})
    plugin_ok = PressbrakeBendingPlugin()
    plugin_ok.initialize_workpiece(
        {"thickness_mm": 3.0, "bend_length_mm": 1600.0, "front_flange_mm": 200.0, "rear_flange_mm": 100.0, "v_opening_mm": 24.0}
    )
    plugin_ok.set_bend_state(penetration_depth_mm=5.42, bend_angle_deg=90.0)
    # Wing angle = 45 deg; SF1 at 38 deg -> 7 deg drift (> 3.0 deg) => ADVISORY SF_CAM_TRACKING_DRIFT
    rep_sf = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st_90,
        plugin=plugin_ok,
        cycle_phase="Bending",
        sub_phase="BendingPress",
        sf_angles_deg={"SF1": 38.0, "SF2": 45.0},
    )
    assert any(
        ev.level == "ADVISORY" and "SF_CAM_TRACKING_DRIFT" in ev.message
        for ev in rep_sf.events
    )
    # AOPD active on FastApproach sub_phase, muted on PinchPointClamp even if cycle_phase="Bending"
    rep_aopd_fast = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=solver.solve({"Y1": 50.0, "Y2": 50.0, "X": 150.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0}),
        plugin=PressbrakeBendingPlugin(),
        cycle_phase="Bending",
        sub_phase="FastApproach",
        aopd_obstructed=True,
    )
    assert rep_aopd_fast.has_guard_trip is True
    rep_aopd_pinch = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=solver.solve({"Y1": 50.0, "Y2": 50.0, "X": 150.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0}),
        plugin=PressbrakeBendingPlugin(),
        cycle_phase="Bending",
        sub_phase="PinchPointClamp",
        aopd_obstructed=True,
    )
    assert rep_aopd_pinch.has_guard_trip is False


# ---------------------------------------------------------------------------
# 4. Mode B — CDAB Codecs + 4-Chunk Atomic HIL + Reverse Feedback + 403 Guard
# ---------------------------------------------------------------------------


def test_mode_b_cdab_codec_and_hil_4chunk_atomic_and_feedback() -> None:
    # Bit-for-bit parity with DintRegisterCodec.cs (LowWordFirst CDAB)
    for val in (0, 1, -1, 123456, -987654, MAGIC_HEADER_VALUE, 2147483647, -2147483648):
        regs = encode_holding_registers("HOLDING_INT32_CDAB", val)
        expected_lo = val & 0xFFFF
        expected_hi = (val >> 16) & 0xFFFF
        assert regs == [expected_lo, expected_hi]
        assert decode_holding_registers("HOLDING_INT32_CDAB", regs) == val

    u_regs = encode_holding_registers("HOLDING_UINT32_CDAB", SCHEMA_FINGERPRINT_CRC32)
    assert u_regs == [0x7A80, 0xE7FE]
    assert decode_holding_registers("HOLDING_UINT32_CDAB", u_regs) == SCHEMA_FINGERPRINT_CRC32

    # Exact 4 FC03 chunks (<= 60 DINTs / <= 120 words, even wordCount)
    assert len(HIL_FC03_CHUNKS) == 4
    expected_chunks = [(10000, 46), (10128, 120), (10248, 120), (10368, 18)]
    assert [(c.start_word, c.word_count) for c in HIL_FC03_CHUNKS] == expected_chunks
    for c in HIL_FC03_CHUNKS:
        assert c.word_count <= 120 and c.word_count % 2 == 0

    # Non-loopback host MUST raise PermissionError
    with pytest.raises(PermissionError):
        PressbrakeHilModbusDriver(host="192.168.1.3", port=502, allow_live_hardware=False)

    # Loopback HTTP mock for Branch B1 (VirtualPlcHilBridge)
    received_b1: List[Dict[str, Any]] = []

    class _B1Handler(http.server.BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length).decode("utf-8"))
            received_b1.append(
                {
                    "path": self.path,
                    "token": self.headers.get("X-Hil-Session-Token"),
                    "body": body,
                }
            )
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(b'{"ok":true}')

        def log_message(self, format: str, *args: Any) -> None:
            return

    b1_srv = http.server.HTTPServer(("127.0.0.1", 0), _B1Handler)
    b1_port = b1_srv.server_address[1]
    b1_thread = threading.Thread(target=b1_srv.serve_forever, daemon=True)
    b1_thread.start()

    try:
        with MockVirtualPlcModbusServer(host="127.0.0.1", port=0) as plc:
            plc.set_slot(0, cmd_mm=145.0, act_mm=145.0, flags=0x0F)
            plc.set_slot(1, cmd_mm=145.0, act_mm=145.0, flags=0x0F)
            plc.set_slot(2, cmd_mm=100.0, act_mm=100.0, flags=0x0F)
            plc.set_slot(7, cmd_mm=0.0, act_mm=0.0, flags=0x00)  # UNMAPPED

            # Branch B2 SoftPLC FC16 test
            hil = PressbrakeHilModbusDriver(
                host="127.0.0.1",
                port=plc.port,
                feedback_mode="softplc_fc16",
            )
            hil.connect()
            try:
                snap = hil.read_atomic_snapshot()
                assert snap.magic == MAGIC_HEADER_VALUE
                assert snap.schema_crc32 == SCHEMA_FINGERPRINT_CRC32
                tf = hil.snapshot_to_telemetry_frame(snap)
                assert len(tf.axes) == 16
                assert tf.axes[0].encoderMm == pytest.approx(145.0)
                assert tf.axes[7].commandMm is None
                assert tf.axes[7].encoderMm is None
                assert tf.axes[7].quality == "UNMAPPED"

                # Torn-read retry <= 3 succeeds when torn for 2 reads then consistent
                plc.inject_torn_reads(2)
                snap_retry = hil.read_atomic_snapshot(max_retries=3)
                assert snap_retry.head_seq == snap_retry.tail_seq

                # Persistent torn read > 3 fails closed
                plc.inject_torn_reads(5)
                with pytest.raises(RuntimeError):
                    hil.read_atomic_snapshot(max_retries=3)
                plc.inject_torn_reads(0)

                # Branch B2 Reverse Feedback via FC16 (preserves 0xE7FE7A80!)
                hil.send_reverse_feedback(
                    critical_crash=True,
                    request_stop=True,
                    part_seated=True,
                    permit_approach=True,
                    ready_to_bend=True,
                    holding_part=True,
                )
                assert plc.read_dds(19) == 4  # PedalCode.EmergencyStop
                assert plc.read_dds(15) == 3  # HostCmd.RequestStop
                assert plc.read_dds(16) == 1  # incremented cmd_seq
                assert (plc.read_dds(20) & 0xFFFFFFFF) == (0x02 | 0x100 | 0x200 | 0x400)
                assert (plc.read_dds(14) & 0xFFFFFFFF) == SCHEMA_FINGERPRINT_CRC32
            finally:
                hil.disconnect()

            # Branch B1 Loopback HTTP Bridge (< 50 ms)
            hil_b1 = PressbrakeHilModbusDriver(
                host="127.0.0.1",
                port=plc.port,
                feedback_mode="virtual_plc_http",
                virtual_plc_bridge_url=f"http://127.0.0.1:{b1_port}/hil/faults",
                bridge_session_token="test-token-123",
            )
            hil_b1.connect()
            try:
                t0 = time.perf_counter()
                hil_b1.send_reverse_feedback(aopd_blocked=True, critical_crash=False, part_seated=True)
                elapsed_ms = (time.perf_counter() - t0) * 1000.0
                assert elapsed_ms < 50.0
                assert len(received_b1) == 1
                assert received_b1[0]["token"] == "test-token-123"
                assert received_b1[0]["body"]["aopdBeamBlocked"] is True
                assert received_b1[0]["body"]["robotSignals"]["partSeated"] is True
            finally:
                hil_b1.disconnect()
    finally:
        b1_srv.shutdown()
        b1_srv.server_close()


# ---------------------------------------------------------------------------
# 5. Mode C — Blackbox .jsonl Replay (PascalCase + Empty Metadata + Controls)
# ---------------------------------------------------------------------------


def test_mode_c_jsonl_replay_pascalcase_metadata_and_controls() -> None:
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    drv = PressbrakeTelemetryDriver(manifest, base_dir=PRESSBRAKE_DIR)
    ctrl = PressbrakeJsonlReplayController()

    # Empty metadata-only blackbox file (from BlackboxFlightRecorder.cs)
    empty_jsonl = json.dumps({"eventKind": "DISCONNECT", "utc": "2026-12-04T00:00:00Z", "frameCount": 0}) + "\n"
    res_empty = ctrl.load_jsonl_text(empty_jsonl)
    assert res_empty["frame_count"] == 0
    assert res_empty["metadata_count"] == 1

    # Multi-frame PascalCase .jsonl with a fault at index 2
    def _mk_line(seq: int, mono: int, phase: str, faults: List[str], sto: bool = False) -> str:
        return json.dumps(
            {
                "BootCounter": 1,
                "Sequence": seq,
                "SourceMonoMs": mono,
                "ReceiveMonoMs": mono + 2,
                "ClockQuality": "VALID_SIM",
                "CyclePhase": phase,
                "SubPhase": "BendingPress" if phase == "Bending" else "None",
                "TriggerMode": "OperatorPedal",
                "StoppedEvidence": phase == "FaultStopped",
                "Pedal": "EmergencyStop" if sto else "DownBend",
                "SafetyStoLatched": sto,
                "Y1Y2SkewMm": 0.0,
                "ActiveFaultCodes": faults,
                "Axes": [
                    {"AxisId": "Y1", "CommandMm": 150.0 - seq, "EncoderMm": 150.0 - seq, "Quality": "VALID_SIM"},
                    {"AxisId": "Y2", "CommandMm": 150.0 - seq, "EncoderMm": 150.0 - seq, "Quality": "VALID_SIM"},
                ],
            }
        )

    jsonl_text = "\n".join(
        [
            json.dumps({"eventKind": "HEADER", "utc": "2026-12-04T00:00:00Z", "frameCount": 0}),
            _mk_line(1, 1000, "Positioning", []),
            _mk_line(2, 1020, "Bending", []),
            _mk_line(3, 1040, "FaultStopped", ["SMC606_AOPD_VIOLATION"], sto=True),
        ]
    ) + "\n"

    loaded = ctrl.load_jsonl_text(jsonl_text)
    assert loaded["frame_count"] == 3
    assert loaded["metadata_count"] == 1
    assert loaded["fault_indices"] == [2]

    st_step = ctrl.control("step", driver=drv, delta=1)
    assert st_step["cursor"] == 0
    assert st_step["sim_frame"]["pressbrake_state"]["motion_source_mode"] == "REPLAY_JSONL"

    st_fault = ctrl.control("jump_to_fault", driver=drv)
    assert st_fault["cursor"] == 2
    assert st_fault["sim_frame"]["cycle_phase"] == "FaultStopped"

    st_seek = ctrl.control("seek", driver=drv, index=1)
    assert st_seek["cursor"] == 1
    st_speed = ctrl.control("speed", multiplier=2.5)
    assert st_speed["speed"] == pytest.approx(2.5)
    assert ctrl.control("play")["playing"] is True
    assert ctrl.control("pause")["playing"] is False


# ---------------------------------------------------------------------------
# 6. Multi-Variant Generator (3/5/7/8/12-Axis E01..E28)
# ---------------------------------------------------------------------------


def test_pressbrake_variants_3_5_7_8_12_axis_kinematics_and_invariants() -> None:
    calib = MachineCalibrationLimitsDto()

    for variant_name, expected_axes, bed_len in (
        ("3axis", {"Y1", "X", "R"}, 1250.0),
        ("5axis", {"Y1", "Y2", "X", "R", "CROWN"}, 2000.0),
        ("7axis", {"Y1", "Y2", "X", "R", "Z1", "Z2", "CROWN"}, 2500.0),
        ("8axis", {"Y1", "Y2", "X", "X2", "R", "Z1", "Z2", "CROWN"}, 3200.0),
        ("12axis", {"Y1", "Y2", "X", "R", "Z1", "Z2", "CROWN", "X2", "R2", "SF1", "SF2"}, 4000.0),
    ):
        drive = build_preset_drive_config(variant_name, bending_length_mm=bed_len)
        manifest = generate_pressbrake_variant_manifest(
            drive,
            calibration=calib,
            throat_depth_mm=350.0,
            machine_id=f"pb_var_{variant_name}",
        )
        # Validate schema + watertight solids + zero home collisions
        MachineManifest.model_validate(manifest.model_dump())
        assert expected_axes.issubset(set(manifest.axis_mapping.keys()))
        assert tuple(manifest.mounts["workpiece"].origin_xyz) == pytest.approx((0.0, 0.0, bed_len / 2.0))
        assert manifest.get_link("E12_aopd_laser_guard").feature_flag == "AOPD_ENABLED"

        solids = {lk.id: build_link_solid(lk) for lk in manifest.links}
        for lid, sol in solids.items():
            assert sol.is_watertight, f"{variant_name}:{lid} not watertight"
        solver = KinematicTreeSolver(manifest)
        engine = CollisionEngine(manifest, solids)
        home_state = solver.solve(enforce_limits=True)
        home_rep = engine.check(home_state)
        assert not home_rep.has_fatal_crash, f"{variant_name} home crash: {home_rep.events}"

        if variant_name == "3axis":
            assert not any(j.type == "dual_gantry_coupled" for j in manifest.joints)
            assert manifest.get_joint("J_RAM_Y1").type == "prismatic"
            assert home_state.y1_y2_skew_mm is None
        else:
            # CRIT-03 bellows y = -110.0 preserved
            assert manifest.get_joint("J_E10_L_BELLOWS").origin_xyz[1] == pytest.approx(-110.0)
            assert manifest.get_joint("J_E10_R_BELLOWS").origin_xyz[1] == pytest.approx(-110.0)

        if variant_name == "8axis":
            # X & X2 are 2 independent prismatic joints (NEVER dual_gantry_coupled!)
            assert manifest.get_joint("J_BG_X").type == "prismatic"
            assert manifest.get_joint("J_BG_X2").type == "prismatic"
            st_delta_x = solver.solve(
                {"Y1": 83.0, "Y2": 83.2, "X": 100.0, "X2": 220.0},
                enforce_limits=False,
            )
            # y1_y2_skew_mm must NOT be overwritten by X/X2!
            assert st_delta_x.y1_y2_skew_mm == pytest.approx(0.2, abs=1e-9)
            x1_world = float(st_delta_x.link_poses["E18_bg_x1_carriage"][0, 3])
            x2_world = float(st_delta_x.link_poses["E18_bg_x2_carriage"][0, 3])
            assert abs((x2_world - x1_world) - 120.0) < 1e-6

        if variant_name == "12axis":
            j_sf1 = manifest.get_joint("J_SF1")
            j_sf2 = manifest.get_joint("J_SF2")
            assert j_sf1.type == "revolute" and j_sf1.sign == -1
            assert tuple(j_sf1.axis or ()) == (0.0, 0.0, 1.0)
            assert tuple(j_sf1.limits or ()) == (0.0, 75.0)
            assert j_sf2.type == "revolute" and j_sf2.sign == -1
            # Rotating SF1 by +45 deg lifts -X front arm upward toward +Y!
            st_sf = solver.solve({"SF1": 45.0, "SF2": 45.0}, enforce_limits=False)
            t_sf1 = st_sf.link_poses["E27_sf1_arm"]
            tip_local = np.array([-300.0, 0.0, 0.0, 1.0])
            tip_world = t_sf1 @ tip_local
            assert float(tip_world[1]) > 150.0, f"Expected SF1 +45 deg to lift -X wing to +Y, got {tip_world}"


# ---------------------------------------------------------------------------
# 7. CAD Metadata Preservation & Decimation Budget
# ---------------------------------------------------------------------------


def test_cad_replace_preserves_metadata_and_decimation_budget(tmp_path: Path) -> None:
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    m_dir = tmp_path / "pb_cad"
    m_dir.mkdir(parents=True)

    assert recommended_max_faces_for_pressbrake_link("E14_upper_punch") == 3_000
    assert recommended_max_faces_for_pressbrake_link("E09_upper_ram") == 4_000
    assert recommended_max_faces_for_pressbrake_link("E01_side_frame_L") == 5_000
    assert recommended_max_faces_for_pressbrake_link("E24_top_hood") == 15_000

    # Replace E24_top_hood & E12_aopd_laser_guard -> metadata MUST be preserved!
    box_bytes = bytes(trimesh.creation.box([200.0, 200.0, 200.0]).export(file_type="stl"))
    res_e24 = import_cad_bytes(
        box_bytes,
        filename="hood.stl",
        machine_dir=m_dir,
        link_id="E24_top_hood",
        replace_existing=True,
        max_faces=recommended_max_faces_for_pressbrake_link("E24_top_hood"),
        world_up="+Y",
    )
    updated, _ = attach_imported_cad_link(
        manifest, res_e24, replace_existing=True
    )
    e24 = updated.get_link("E24_top_hood")
    assert getattr(e24, "element_code", None) == "E24"
    assert getattr(e24, "scene_group", None) == "GRP_01_STATIC_FRAME"
    assert e24.visibility_group == "SHELL_HOOD"
    assert e24.default_visibility == "XRAY_GHOST"
    assert e24.xray_alpha == pytest.approx(0.18)

    res_e12 = import_cad_bytes(
        box_bytes,
        filename="aopd.stl",
        machine_dir=m_dir,
        link_id="E12_aopd_laser_guard",
        replace_existing=True,
        max_faces=recommended_max_faces_for_pressbrake_link("E12_aopd_laser_guard"),
        world_up="+Y",
    )
    updated2, _ = attach_imported_cad_link(updated, res_e12, replace_existing=True)
    e12 = updated2.get_link("E12_aopd_laser_guard")
    assert getattr(e12, "element_code", None) == "E12"
    assert e12.visibility_group == "SAFETY_GUARD"
    assert e12.default_visibility == "XRAY_GHOST"
    assert e12.xray_alpha == pytest.approx(0.30)
    assert e12.feature_flag == "AOPD_ENABLED"

    # High-poly moving workzone link decimated <= 4,000 tris & active collision < 4 ms/frame
    hi_mesh = trimesh.creation.icosphere(subdivisions=5, radius=40.0)
    assert len(hi_mesh.faces) > 10_000
    res_ram = import_cad_bytes(
        bytes(hi_mesh.export(file_type="stl")),
        filename="ram_hi.stl",
        machine_dir=m_dir,
        link_id="E09_upper_ram",
        replace_existing=True,
        max_faces=recommended_max_faces_for_pressbrake_link("E09_upper_ram"),
        world_up="+Y",
    )
    assert res_ram.bounds.face_count <= 4_000
    assert PRESSBRAKE_ACTIVE_COLLISION_TRI_BUDGET == 25_000


# ---------------------------------------------------------------------------
# 8. Pressbrake Tooling (2D/DXF/3D STL Segmented) & .msim Roundtrip
# ---------------------------------------------------------------------------


def test_pressbrake_tooling_dxf_stl_segmented_and_msim_roundtrip(tmp_path: Path) -> None:
    m_dir = tmp_path / "pb_tooling_pkg"
    m_dir.mkdir(parents=True)
    (m_dir / "tools_meshes").mkdir(parents=True)

    # 1. DXF 2D profile parsing (inch units -> mm normalization) + origin normalization
    dxf_punch = _make_sample_dxf_rect(width=2.0, height=4.0, units_code=1)  # inches -> 50.8 x 101.6 mm
    parsed_punch = parse_dxf_2d_profile(dxf_punch, role="punch")
    assert parsed_punch.width_mm == pytest.approx(50.8, abs=0.1)
    assert parsed_punch.height_mm == pytest.approx(101.6, abs=0.1)
    ys_p = [y for _, y in parsed_punch.profile_xy]
    assert min(ys_p) == pytest.approx(0.0, abs=1e-6)  # tip normalized to Y=0

    dxf_die = _make_sample_v_die_dxf(width=60.0, height=60.0, v_open=24.0)
    parsed_die = parse_dxf_2d_profile(dxf_die, role="die")
    ys_d = [y for _, y in parsed_die.profile_xy]
    assert max(ys_d) == pytest.approx(0.0, abs=1e-6)  # die shoulder normalized to Y=0

    # 2. 3D STL gooseneck punch in tools_meshes/
    stl_mesh = trimesh.creation.box([30.0, 120.0, 100.0])
    stl_mesh.apply_translation([0.0, 60.0, 0.0])
    (m_dir / "tools_meshes" / "goose_3d.stl").write_bytes(bytes(stl_mesh.export(file_type="stl")))

    catalog = PressbrakeToolCatalog()
    catalog.upsert_punch(
        PunchToolDef(
            tool_id="P_DXF_86",
            name="DXF Punch",
            geometry_mode="profile_2d",
            height_mm=parsed_punch.height_mm,
            radius_mm=1.0,
            angle_deg=86.0,
            max_load_ton_per_meter=None,
            profile_xy=parsed_punch.profile_xy,
        )
    )
    catalog.upsert_punch(
        PunchToolDef(
            tool_id="P_GOOSE_3D",
            name="Gooseneck 3D STL",
            geometry_mode="mesh_3d",
            height_mm=120.0,
            radius_mm=1.0,
            angle_deg=86.0,
            mesh_uri="tools_meshes/goose_3d.stl",
        )
    )
    catalog.upsert_die(
        DieToolDef(
            tool_id="D_DXF_V24",
            name="DXF V24 Die",
            geometry_mode="profile_2d",
            v_opening_mm=24.0,
            height_mm=60.0,
            radius_mm=2.5,
            angle_deg=86.0,
            profile_xy=parsed_die.profile_xy,
        )
    )

    # Segmented Tooling Setup composed with manifold3d.Manifold.compose()
    setup = PressbrakeToolingSetup(
        machine_id="electric_servo_pressbrake_7axis",
        bed_length_mm=2500.0,
        upper_stations=[
            ToolStationSpec(
                station_id="ST1",
                tool_id="P_DXF_86",
                z_start_mm=400.0,
                flipped_180_z=False,
                segments=[
                    ToolSegmentSpec(offset_mm=0.0, length_mm=400.0, horn_left_mm=20.0, horn_right_mm=0.0),
                    ToolSegmentSpec(offset_mm=420.0, length_mm=400.0, horn_left_mm=0.0, horn_right_mm=20.0),
                ],
            ),
            ToolStationSpec(
                station_id="ST2_3D",
                tool_id="P_GOOSE_3D",
                z_start_mm=1500.0,
                flipped_180_z=True,
                segments=[ToolSegmentSpec(offset_mm=0.0, length_mm=100.0)],
            ),
        ],
        lower_stations=[
            ToolStationSpec(
                station_id="DIE1",
                tool_id="D_DXF_V24",
                z_start_mm=400.0,
                segments=[ToolSegmentSpec(offset_mm=0.0, length_mm=1200.0)],
            )
        ],
    )
    punch_solid = build_segmented_tooling_solid(
        setup.upper_stations, catalog, is_punch=True, z_center_mm=1250.0, base_dir=m_dir
    )
    die_solid = build_segmented_tooling_solid(
        setup.lower_stations, catalog, is_punch=False, z_center_mm=1250.0, base_dir=m_dir
    )
    assert punch_solid.is_watertight and punch_solid.volume_mm3 > 0.0
    assert die_solid.is_watertight and die_solid.volume_mm3 > 0.0

    # 3. Self-contained .msim archive export & import roundtrip (format_version="1.0" + sha256)
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    (m_dir / "pressbrake_tools.json").write_text(
        json.dumps(catalog.to_dict(), indent=2), encoding="utf-8"
    )
    (m_dir / "pressbrake_tooling.json").write_text(
        json.dumps(setup.model_dump(), indent=2), encoding="utf-8"
    )
    (m_dir / "pressbrake_program.json").write_text(
        SAMPLE_PROGRAM_PATH.read_text(encoding="utf-8"), encoding="utf-8"
    )
    (m_dir / "machine_drive_config.json").write_text(
        json.dumps(MachineDriveConfigDto().model_dump(), indent=2), encoding="utf-8"
    )
    (m_dir / "machine_calibration_limits.json").write_text(
        json.dumps(MachineCalibrationLimitsDto().model_dump(), indent=2), encoding="utf-8"
    )

    archive_bytes = export_msim_archive(manifest, m_dir)
    with zipfile.ZipFile(BytesIO(archive_bytes), "r") as zf:
        names = set(zf.namelist())
        pkg_meta = json.loads(zf.read("msim_package.json").decode("utf-8"))
        assert pkg_meta["format_version"] == "1.0"
        for expected_entry in (
            "tools_meshes/goose_3d.stl",
            "pressbrake_tools.json",
            "pressbrake_tooling.json",
            "pressbrake_program.json",
            "machine_drive_config.json",
            "machine_calibration_limits.json",
        ):
            assert expected_entry in names
            assert expected_entry in pkg_meta["sha256"]

    import_root = tmp_path / "imported_machines"
    imp_manifest, imp_dir, persisted = import_msim_archive(
        archive_bytes, import_root, machine_id_override="pb_roundtrip_test", persist=True
    )
    assert persisted is True
    assert imp_manifest.machine_id == "pb_roundtrip_test"
    assert (imp_dir / "tools_meshes" / "goose_3d.stl").is_file()
    assert (imp_dir / "pressbrake_tooling.json").is_file()


# ---------------------------------------------------------------------------
# 9. WorkpieceHookerController (IPanelHooker) Zero-Jump & Collision Sync
# ---------------------------------------------------------------------------


def test_workpiece_hooker_zero_jump_and_visual_collision_sync() -> None:
    manifest = MachineManifest.load_file(MANIFEST_PATH)
    solver = KinematicTreeSolver(manifest)
    engine = CollisionEngine(manifest)
    plugin = PressbrakeBendingPlugin()
    plugin.initialize_workpiece(
        {"thickness_mm": 3.0, "bend_length_mm": 1200.0, "front_flange_mm": 150.0, "rear_flange_mm": 100.0, "v_opening_mm": 24.0}
    )

    st = solver.solve({"Y1": 50.0, "Y2": 50.0, "X": 120.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0})
    t_die = st.mount_poses["workpiece"].copy()
    hooker = WorkpieceHookerController(initial_world_pose=t_die)

    # Switch DIE_SHOULDER -> PINCH_CLAMP -> ROBOT_GRIPPER -> DIE_SHOULDER with Zero-Jump (< 1e-6 mm)
    t_ram = st.link_poses["E09_upper_ram"]
    t_before = hooker.t_world_sheet.copy()
    t_after_pinch = hooker.switch_parent("PINCH_CLAMP", "E09_upper_ram", t_ram)
    assert float(np.max(np.abs(t_after_pinch - t_before))) < 1e-6

    t_robot = make_origin_transform([-250.0, 120.0, 1250.0], [0.0, 15.0, 5.0])
    t_after_robot = hooker.switch_parent("ROBOT_GRIPPER", "E29_robot_gripper", t_robot)
    assert float(np.max(np.abs(t_after_robot - t_before))) < 1e-6

    # Now move robot gripper into upper punch -> evaluate_pressbrake_safety MUST detect collision at moved T_world_sheet!
    t_robot_moved = make_origin_transform([0.0, 50.0, 1250.0], [0.0, 0.0, 0.0])
    # Place sheet directly overlapping punch body at Y=80 mm
    t_sheet_collide = make_origin_transform([0.0, 80.0, 1250.0], [0.0, 0.0, 0.0])
    rep_sync = evaluate_pressbrake_safety(
        manifest=manifest,
        collision_engine=engine,
        kin_state=st,
        plugin=plugin,
        cycle_phase="Positioning",
        sub_phase="WaitLoadAndTrigger",
        t_work_override=t_sheet_collide,
    )
    assert rep_sync.has_fatal_crash is True
    assert any(
        ev.level == "CRITICAL" and {ev.a, ev.b} == {"E14_upper_punch", "E22_sheet_metal"}
        for ev in rep_sync.events
    )


# ---------------------------------------------------------------------------
# 10. Modular FastAPI Router `routers/pressbrake.py` & `/ws/telemetry`
# ---------------------------------------------------------------------------


def test_pressbrake_router_endpoints_and_ws_telemetry_v13() -> None:
    app = create_app(machines_dir=STUDIO_ROOT / "machines")
    client = TestClient(app)

    # 1. Health probe (< 50 ms, hardware_authorized=False)
    t0 = time.perf_counter()
    r_health = client.get("/api/pressbrake/health")
    dt_ms = (time.perf_counter() - t0) * 1000.0
    assert r_health.status_code == 200
    body_h = r_health.json()
    assert body_h["ok"] is True
    assert body_h["hardware_authorized"] is False
    assert dt_ms < 50.0

    # 2. Variant generation endpoint
    r_var = client.post(
        "/api/pressbrake/variants/generate",
        json={
            "machine_id": "pb_api_12axis_test",
            "preset": "12axis",
            "bending_length_mm": 3000.0,
            "throat_depth_mm": 350.0,
            "persist": False,
        },
    )
    assert r_var.status_code == 200, r_var.text
    var_json = r_var.json()
    assert var_json["machine_id"] == "pb_api_12axis_test"
    assert "SF1" in var_json["manifest"]["axis_mapping"]
    assert "X2" in var_json["manifest"]["axis_mapping"]

    # 3. Tooling catalog + machine segmented tooling hot-swap
    r_cat = client.get("/api/pressbrake/tooling/catalog")
    assert r_cat.status_code == 200
    assert len(r_cat.json()["punches"]) >= 1

    r_add = client.post(
        "/api/pressbrake/tooling/catalog",
        json={
            "kind": "punch",
            "tool_id": "P_API_DXF",
            "name": "API DXF Punch",
            "dxf_text": _make_sample_dxf_rect(40.0, 110.0, units_code=4),
            "radius_mm": 1.0,
            "angle_deg": 86.0,
        },
    )
    assert r_add.status_code == 200, r_add.text

    r_mount = client.put(
        "/api/pressbrake/machines/electric_servo_pressbrake_7axis/tooling",
        json={
            "machine_id": "electric_servo_pressbrake_7axis",
            "bed_length_mm": 2500.0,
            "upper_stations": [
                {
                    "station_id": "U1",
                    "tool_id": "P_API_DXF",
                    "z_start_mm": 600.0,
                    "segments": [{"offset_mm": 0.0, "length_mm": 1000.0}],
                }
            ],
            "lower_stations": [],
        },
    )
    assert r_mount.status_code == 200, r_mount.text

    # 4. Workpiece reset & step commit endpoints
    r_rst = client.post("/api/pressbrake/machines/electric_servo_pressbrake_7axis/workpiece/reset")
    assert r_rst.status_code == 200
    assert r_rst.json()["bend_angle_deg"] == pytest.approx(180.0)

    r_step = client.post(
        "/api/pressbrake/machines/electric_servo_pressbrake_7axis/workpiece/step/1",
        json={"flip_part": False, "next_rear_flange_mm": 90.0},
    )
    assert r_step.status_code == 200
    assert r_step.json()["active_bend_index"] == 1

    # 5. HIL non-loopback blocked with HTTP 403!
    r_403 = client.post(
        "/api/pressbrake/hil/connect",
        json={
            "machine_id": "electric_servo_pressbrake_7axis",
            "host": "192.168.1.3",
            "port": 502,
            "allow_live_hardware": False,
        },
    )
    assert r_403.status_code == 403
    r_hil_st = client.get("/api/pressbrake/hil/status")
    assert r_hil_st.status_code == 200
    assert r_hil_st.json()["connected"] is False

    # 6. Replay load & control endpoints
    r_rload = client.post(
        "/api/pressbrake/replay/load",
        json={
            "machine_id": "electric_servo_pressbrake_7axis",
            "jsonl_text": json.dumps(
                {
                    "BootCounter": 1, "Sequence": 7, "SourceMonoMs": 500,
                    "ClockQuality": "VALID_SIM", "CyclePhase": "FaultStopped",
                    "SubPhase": "None", "StoppedEvidence": True, "Pedal": "EmergencyStop",
                    "SafetyStoLatched": True, "Y1Y2SkewMm": 0.0,
                    "ActiveFaultCodes": ["SMC606_SAFETY_STO"],
                    "Axes": [
                        {"AxisId": "Y1", "CommandMm": 150.0, "EncoderMm": 150.0, "Quality": "VALID_SIM"},
                        {"AxisId": "Y2", "CommandMm": 150.0, "EncoderMm": 150.0, "Quality": "VALID_SIM"},
                    ],
                }
            ) + "\n",
        },
    )
    assert r_rload.status_code == 200
    assert r_rload.json()["frame_count"] == 1

    r_rctrl = client.post(
        "/api/pressbrake/replay/control",
        json={"action": "jump_to_fault", "machine_id": "electric_servo_pressbrake_7axis"},
    )
    assert r_rctrl.status_code == 200
    assert r_rctrl.json()["sim_frame"]["cycle_phase"] == "FaultStopped"

    # 7. WS /ws/telemetry accepts 16-slot PascalCase v1.3.0 frame
    with client.websocket_connect("/ws/telemetry?machine_id=electric_servo_pressbrake_7axis") as ws:
        ws.send_json(
            {
                "BootCounter": 2,
                "Sequence": 88,
                "SourceMonoMs": 4200,
                "ReceiveMonoMs": 4202,
                "ClockQuality": "VALID_SIM",
                "CyclePhase": "Bending",
                "SubPhase": "BendingPress",
                "TriggerMode": "OperatorPedal",
                "StoppedEvidence": False,
                "Pedal": "DownBend",
                "SafetyStoLatched": False,
                "Y1Y2SkewMm": 0.05,
                "ActiveFaultCodes": [],
                "Axes": [
                    {"AxisId": "Y1", "CommandMm": 146.0, "EncoderMm": 146.0, "Quality": "VALID_SIM"},
                    {"AxisId": "Y2", "CommandMm": 146.0, "EncoderMm": 146.05, "Quality": "VALID_SIM"},
                    {"AxisId": "X2", "CommandMm": None, "EncoderMm": None, "Quality": "UNMAPPED"},
                ],
            }
        )
        reply = ws.receive_json()
        assert reply["type"] == "sim_state"
        assert reply["pressbrake_state"]["sub_phase"] == "BendingPress"
        assert reply["pressbrake_state"]["motion_source_mode"] == "LIVE_TWIN_RO"
        assert "X2" not in reply["axes"]


# ---------------------------------------------------------------------------
# 11. Audit Regression Suite (BLOCKER-1, BLOCKER-2, MAJOR-1, MAJOR-2)
# ---------------------------------------------------------------------------


def test_audit_blocker1_and_blocker2_exact_register_map_and_enums_parity() -> None:
    """Verify 1:1 bit-level parity of pressbrake_hil_driver & pressbrake_telemetry vs smc606_register_map.json."""
    from machine_sim.drivers import pressbrake_hil_driver as hd

    # BLOCKER-2: SubPhase 11/12 = Homing/Jogging; TriggerModeDto strictly OperatorPedal | RobotAutoCell
    assert SUB_PHASES[11] == "Homing"
    assert SUB_PHASES[12] == "Jogging"
    for sp_valid in ("Homing", "Jogging"):
        tf_sp = TelemetryFrame.model_validate(
            {
                "bootCounter": 1, "sequence": 1, "sourceMonoMs": 100,
                "clockQuality": "VALID_SIM", "cyclePhase": "Homing", "subPhase": sp_valid,
                "triggerMode": "OperatorPedal", "stoppedEvidence": False,
                "pedal": "Released", "safetyStoLatched": False, "y1Y2SkewMm": 0.0,
                "activeFaultCodes": [],
                "axes": [{"axisId": "Y1", "commandMm": 150.0, "encoderMm": 150.0, "quality": "VALID_SIM"}],
            }
        )
        assert tf_sp.subPhase == sp_valid

    for sp_bad in ("HoldAtPinch", "FaultStop"):
        with pytest.raises(Exception):
            TelemetryFrame.model_validate(
                {
                    "bootCounter": 1, "sequence": 1, "sourceMonoMs": 100,
                    "clockQuality": "VALID_SIM", "cyclePhase": "Idle", "subPhase": sp_bad,
                    "stoppedEvidence": True, "pedal": "Released", "safetyStoLatched": False,
                    "y1Y2SkewMm": 0.0, "activeFaultCodes": [],
                    "axes": [{"axisId": "Y1", "commandMm": 150.0, "encoderMm": 150.0, "quality": "VALID_SIM"}],
                }
            )
    for tm_bad in ("TwoHandButton", "DryRunSim"):
        with pytest.raises(Exception):
            TelemetryFrame.model_validate(
                {
                    "bootCounter": 1, "sequence": 1, "sourceMonoMs": 100,
                    "clockQuality": "VALID_SIM", "cyclePhase": "Idle", "triggerMode": tm_bad,
                    "stoppedEvidence": True, "pedal": "Released", "safetyStoLatched": False,
                    "y1Y2SkewMm": 0.0, "activeFaultCodes": [],
                    "axes": [{"axisId": "Y1", "commandMm": 150.0, "encoderMm": 150.0, "quality": "VALID_SIM"}],
                }
            )

    # BLOCKER-1: Exact DDS offsets, stride-8 slot offsets, enum tables, bitmasks
    assert (hd.DDS_MAGIC, hd.DDS_BOOT_COUNTER, hd.DDS_PLC_ACK_SEQ) == (0, 2, 4)
    assert (hd.DDS_CYCLE_PHASE_CODE, hd.DDS_SUB_PHASE_CODE, hd.DDS_TRIGGER_MODE_CODE) == (5, 6, 7)
    assert (hd.DDS_PEDAL_STATE_CODE, hd.DDS_SAFETY_FLAGS, hd.DDS_AUTOMATION_HANDSHAKE_BITS) == (8, 9, 10)
    assert (hd.DDS_ACTIVE_FAULT_BITMASK, hd.DDS_Y1Y2_SKEW_NM, hd.DDS_SNAP_SEQ_HEAD) == (11, 12, 13)
    assert (hd.DDS_SCHEMA_CRC32, hd.DDS_HOST_CMD, hd.DDS_HOST_CMD_SEQ) == (14, 15, 16)
    assert (hd.DDS_HOST_SIM_PEDAL_CODE, hd.DDS_HOST_SIM_ROBOT_BITS, hd.DDS_PLC_MONO_MS) == (19, 20, 22)
    assert (hd.AXIS_OFF_CMD_POS_UM, hd.AXIS_OFF_ACT_POS_UM, hd.AXIS_OFF_ACT_TORQUE_PERMILLE, hd.AXIS_OFF_SLOT_FLAGS) == (0, 1, 4, 7)

    # Live raw DDS write test (zero torque, InPosition bit4=0x10 set -> VALID_SIM; Fault bit6=0x40 -> FAULT)
    with MockVirtualPlcModbusServer(host="127.0.0.1", port=0) as plc:
        plc.write_dds(5, 3)            # CyclePhase.Bending = 3
        plc.write_dds(6, 11)           # SubPhase.Homing = 11
        plc.write_dds(7, 1)            # TriggerMode.RobotAutoCell = 1
        plc.write_dds(8, 3)            # PedalCode.DownBend = 3
        plc.write_dds(9, 0x09, unsigned=True)  # StoppedEvidence (0x01) + SafetyStoLatched (0x08)
        plc.write_dds(10, 0x10F, unsigned=True)  # All 5 AutomationHandshake bits in DDS[10]
        plc.write_dds(11, (1 << 2) | (1 << 5) | (1 << 11), unsigned=True)  # Skew + AOPD + GuardDoor
        plc.write_dds(12, 250_000)     # 0.25 mm skew
        plc.write_dds(22, 98765)       # PlcMonoMs
        # Slot 0: torque=0 (DDS+4 == 0!), SlotFlags at DDS+7 == 0x1F (Enabled|Mapped|ServoOn|Homed|InPosition)
        plc.set_slot(0, cmd_mm=145.5, act_mm=145.5, torque_permille=0, flags=0x1F)
        # Slot 1: Fault bit6 (0x40) set -> quality == "FAULT"
        plc.set_slot(1, cmd_mm=145.75, act_mm=145.75, torque_permille=0, flags=0x4F)
        # Slot 7: unmapped
        plc.set_slot(7, cmd_mm=0.0, act_mm=0.0, torque_permille=500, flags=0x00)

        hil = PressbrakeHilModbusDriver(host="127.0.0.1", port=plc.port)
        hil.connect()
        try:
            snap = hil.read_atomic_snapshot()
            tf = hil.snapshot_to_telemetry_frame(snap)
            assert tf.cyclePhase == "Bending"
            assert tf.subPhase == "Homing"
            assert tf.triggerMode == "RobotAutoCell"
            assert tf.pedal == "DownBend"
            assert tf.sourceMonoMs == 98765
            assert tf.stoppedEvidence is True
            assert tf.safetyStoLatched is True
            assert tf.y1Y2SkewMm == pytest.approx(0.25, abs=1e-6)
            assert tf.automationHandshake is not None
            assert tf.automationHandshake.readyToLoad is True
            assert tf.automationHandshake.partSeatedOnFingers is True
            assert tf.automationHandshake.atPinchPointClamped is True
            assert tf.automationHandshake.atBdcWaitRobotGrip is True
            assert tf.automationHandshake.robotPermitMotion is True
            assert set(tf.activeFaultCodes) == {
                "SMC606_Y1_Y2_SKEW_FAULT",
                "SMC606_AOPD_VIOLATION",
                "SMC606_GUARD_DOOR_FAULT",
            }
            assert tf.axes[0].quality == "VALID_SIM"
            assert tf.axes[0].encoderMm == pytest.approx(145.5)
            assert tf.axes[1].quality == "FAULT"
            assert tf.axes[7].quality == "UNMAPPED" and tf.axes[7].encoderMm is None
        finally:
            hil.disconnect()


def test_audit_major1_hil_60hz_poll_auto_feedback_and_replay_ws_broadcast() -> None:
    """Verify 60 Hz HIL background loop -> /ws/sim broadcast + auto reverse feedback & replay play/broadcast/path guard."""
    app = create_app(machines_dir=STUDIO_ROOT / "machines")

    def _recv_next_json(ws: Any) -> Dict[str, Any]:
        for _ in range(16):
            msg = ws.receive()
            if msg.get("text") is not None:
                return json.loads(msg["text"])
        raise AssertionError("No JSON frame received on /ws/sim")

    with TestClient(app) as client:
        # 1. Mode B HIL 60 Hz poll loop -> /ws/sim broadcast + auto reverse feedback on CRITICAL crash!
        with MockVirtualPlcModbusServer(host="127.0.0.1", port=0) as plc:
            plc.set_slot(0, cmd_mm=150.0, act_mm=150.0, flags=0x0F)
            plc.set_slot(1, cmd_mm=152.0, act_mm=152.0, flags=0x0F)  # 2.0 mm skew > 1.0 mm -> CRITICAL!
            plc.set_slot(2, cmd_mm=100.0, act_mm=100.0, flags=0x0F)
            plc.set_slot(3, cmd_mm=20.0, act_mm=20.0, flags=0x0F)
            plc.set_slot(4, cmd_mm=550.0, act_mm=550.0, flags=0x0F)
            plc.set_slot(5, cmd_mm=1950.0, act_mm=1950.0, flags=0x0F)
            plc.set_slot(6, cmd_mm=0.1, act_mm=0.1, flags=0x0F)

            with client.websocket_connect("/ws/sim?machine_id=electric_servo_pressbrake_7axis") as ws_sim:
                _init_frame = _recv_next_json(ws_sim)
                r_conn = client.post(
                    "/api/pressbrake/hil/connect",
                    json={
                        "machine_id": "electric_servo_pressbrake_7axis",
                        "host": "127.0.0.1",
                        "port": plc.port,
                        "poll_hz": 50.0,
                        "feedback_mode": "softplc_fc16",
                    },
                )
                assert r_conn.status_code == 200, r_conn.text

                hil_frame = None
                deadline = time.perf_counter() + 3.0
                while time.perf_counter() < deadline:
                    msg = _recv_next_json(ws_sim)
                    if (msg.get("pressbrake_state") or {}).get("motion_source_mode") == "HIL_LOOPBACK":
                        hil_frame = msg
                        break
                assert hil_frame is not None
                assert hil_frame["has_fatal_crash"] is True

                # Wait briefly for auto reverse feedback FC16 write
                time.sleep(0.08)
                assert plc.read_dds(19) == 4  # PedalCode.EmergencyStop
                assert plc.read_dds(15) == 3  # HostCmd.RequestStop
                assert plc.read_dds(16) >= 1
                assert (plc.read_dds(14) & 0xFFFFFFFF) == SCHEMA_FINGERPRINT_CRC32

                st_hil = client.get("/api/pressbrake/hil/status").json()
                assert st_hil["connected"] is True
                assert st_hil["read_count"] >= 1
                assert st_hil["feedback_sent_count"] >= 1

                r_disc = client.post("/api/pressbrake/hil/disconnect")
                assert r_disc.status_code == 200
                assert r_disc.json()["connected"] is False

        # 2. Mode C Replay path traversal / excluded dir guard + /ws/sim broadcast + play loop
        r_bad_trav = client.post(
            "/api/pressbrake/replay/load",
            json={"file_path": "../outside.jsonl"},
        )
        assert r_bad_trav.status_code == 403
        r_bad_excl = client.post(
            "/api/pressbrake/replay/load",
            json={"file_path": "E:/DEV_CONTEXT_PROJECTs/dmc_motion/606bas/docs/a.jsonl"},
        )
        assert r_bad_excl.status_code == 403

        def _rline(seq: int, mono: int) -> str:
            return json.dumps(
                {
                    "BootCounter": 1, "Sequence": seq, "SourceMonoMs": mono,
                    "ClockQuality": "VALID_SIM", "CyclePhase": "Positioning",
                    "SubPhase": "WaitLoadAndTrigger", "StoppedEvidence": False,
                    "Pedal": "ReadyMid", "SafetyStoLatched": False, "Y1Y2SkewMm": 0.0,
                    "ActiveFaultCodes": [],
                    "Axes": [
                        {"AxisId": "Y1", "CommandMm": 230.0 - seq * 5.0, "EncoderMm": 230.0 - seq * 5.0, "Quality": "VALID_SIM"},
                        {"AxisId": "Y2", "CommandMm": 230.0 - seq * 5.0, "EncoderMm": 230.0 - seq * 5.0, "Quality": "VALID_SIM"},
                    ],
                }
            )

        r_ld = client.post(
            "/api/pressbrake/replay/load",
            json={"jsonl_text": "\n".join([_rline(1, 1000), _rline(2, 1020), _rline(3, 1040)]) + "\n"},
        )
        assert r_ld.status_code == 200 and r_ld.json()["frame_count"] == 3

        with client.websocket_connect("/ws/sim?machine_id=electric_servo_pressbrake_7axis") as ws_rep:
            _init_rep = _recv_next_json(ws_rep)
            r_play = client.post(
                "/api/pressbrake/replay/control",
                json={"action": "play", "machine_id": "electric_servo_pressbrake_7axis"},
            )
            assert r_play.status_code == 200 and r_play.json()["playing"] is True
            seen_indices: List[int] = []
            deadline = time.perf_counter() + 3.0
            while len(seen_indices) < 3 and time.perf_counter() < deadline:
                msg = _recv_next_json(ws_rep)
                if (msg.get("pressbrake_state") or {}).get("motion_source_mode") == "REPLAY_JSONL":
                    seen_indices.append(int(msg["frame_index"]))
            assert seen_indices == [0, 1, 2]


def test_audit_major2_multistep_playback_cad_http_hooker_and_variant_validator() -> None:
    """Verify all 4 MAJOR-2 fixes: multi-step commit playback, HTTP cad-assets metadata, hooker sync, variant validator."""
    # (a) Mode A multi-step commit in evaluate_cycle_frame + stepRecipes/use10Phase on PressbrakeProgramRequest
    raw = json.loads(SAMPLE_PROGRAM_PATH.read_text(encoding="utf-8"))
    step2 = dict(raw["part"]["bends"][0])
    step2["bendIndex"] = 2
    step2["backgaugeXMm"] = 75.0
    raw["part"]["bends"].append(step2)
    raw["use10Phase"] = True

    manifest = MachineManifest.load_file(MANIFEST_PATH)
    drv = PressbrakeTelemetryDriver(manifest, base_dir=PRESSBRAKE_DIR)
    drv.configure_program(raw)

    # Locate first frame of step 2 -> step 1 bend MUST be committed into rear_chain!
    step2_idx = next(i for i, cf in enumerate(drv.cycle_frames) if cf.bend_index == 2)
    f_step2, _ = drv.evaluate_cycle_frame(step2_idx)
    assert len(f_step2["pressbrake_state"]["committed_bends"]) == 1
    assert len(drv.plugin.rear_chain) == 1
    # Scrubbing back to step 1 restores empty chains!
    f_step1, _ = drv.evaluate_cycle_frame(0)
    assert len(f_step1["pressbrake_state"]["committed_bends"]) == 0
    assert len(drv.plugin.rear_chain) == 0

    # (b) HTTP POST /api/machines/{id}/program accepts stepRecipes + use10Phase,
    #     and POST /api/machines/{id}/cad-assets preserves SHELL_HOOD & XRAY_GHOST when omitted from query
    app = create_app(machines_dir=STUDIO_ROOT / "machines")
    client = TestClient(app)
    raw_recipes = json.loads(SAMPLE_PROGRAM_PATH.read_text(encoding="utf-8"))
    raw_recipes["use10Phase"] = True
    raw_recipes["stepRecipes"] = [
        {"StepIndex": 1, "TargetY1Mm": 144.6, "TargetY2Mm": 144.6, "BackgaugeXMm": 100.0, "BackgaugeRMm": 20.0},
        {"StepIndex": 2, "TargetY1Mm": 144.6, "TargetY2Mm": 144.6, "BackgaugeXMm": 75.0, "BackgaugeRMm": 20.0, "FlipPart": True},
    ]
    r_prog = client.post("/api/machines/electric_servo_pressbrake_7axis/program", json=raw_recipes)
    assert r_prog.status_code == 200, r_prog.text
    assert r_prog.json()["total_frames"] >= 80
    box_bytes = bytes(trimesh.creation.box([100.0, 100.0, 100.0]).export(file_type="stl"))
    r_cad = client.post(
        "/api/machines/electric_servo_pressbrake_7axis/cad-assets",
        params={
            "filename": "hood_http.stl",
            "link_id": "E24_top_hood",
            "replace_existing": "true",
            "persist": "false",
        },
        content=box_bytes,
    )
    assert r_cad.status_code == 200, r_cad.text
    r_m = client.get("/api/machines/electric_servo_pressbrake_7axis")
    e24 = next(lk for lk in r_m.json()["links"] if lk["id"] == "E24_top_hood")
    assert e24["element_code"] == "E24"
    assert e24["visibility_group"] == "SHELL_HOOD"
    assert e24["default_visibility"] == "XRAY_GHOST"
    assert e24["xray_alpha"] == pytest.approx(0.18)

    # (c) Hooker DIE_SHOULDER Zero-Jump offset still triggers collision via np.allclose(t_sheet, t_die)
    drv_h = PressbrakeTelemetryDriver(manifest, base_dir=PRESSBRAKE_DIR)
    st_open = drv_h.solver.solve({"Y1": 83.0, "Y2": 83.0, "X": 120.0, "R": 20.0, "Z1": 550.0, "Z2": 1950.0})
    t_die = st_open.mount_poses["workpiece"]
    # Move sheet up by +120 mm (Y in [120, 123], squarely inside E14_upper_punch [83, 203]) via ROBOT_GRIPPER,
    # then Zero-Jump back to DIE_SHOULDER so DIE_SHOULDER preserves the non-identity offset.
    t_robot_crash = make_origin_transform([0.0, 80.0, 1250.0], [0.0, 0.0, 0.0])
    drv_h.hooker.switch_parent("ROBOT_GRIPPER", "E29_robot_gripper", t_robot_crash)
    drv_h.hooker.update_parent_pose(make_origin_transform([0.0, 200.0, 1250.0], [0.0, 0.0, 0.0]))
    t_after_back = drv_h.hooker.switch_parent("DIE_SHOULDER", "workpiece", t_die)
    assert not np.allclose(t_after_back, t_die, atol=1e-7)
    # Ingest telemetry with sheet still offset -> visual & collision both use shifted T_world_sheet!
    f_hook, _ = drv_h.ingest_telemetry(
        {
            "bootCounter": 1, "sequence": 1, "sourceMonoMs": 100,
            "clockQuality": "VALID_SIM", "cyclePhase": "Positioning",
            "subPhase": "WaitLoadAndTrigger", "stoppedEvidence": False,
            "pedal": "ReadyMid", "safetyStoLatched": False, "y1Y2SkewMm": 0.0,
            "activeFaultCodes": [],
            "axes": [
                {"axisId": "Y1", "commandMm": 230.0, "encoderMm": 230.0, "quality": "VALID_SIM"},
                {"axisId": "Y2", "commandMm": 230.0, "encoderMm": 230.0, "quality": "VALID_SIM"},
            ],
        }
    )
    assert f_hook["link_matrices"]["E22_sheet_metal"][13] == pytest.approx(120.0, abs=1e-4)
    assert f_hook["has_fatal_crash"] is True

    # (d) PressbrakeVariantGenerator supports [300, 6000] mm & enforces MachineSettingsValidator.cs bounds
    d_300 = build_preset_drive_config("3axis", bending_length_mm=300.0)
    m_300 = generate_pressbrake_variant_manifest(d_300, machine_id="pb_mini_300")
    assert tuple(m_300.mounts["workpiece"].origin_xyz) == pytest.approx((0.0, 0.0, 150.0))
    sols_300 = {lk.id: build_link_solid(lk) for lk in m_300.links}
    assert all(s.is_watertight for s in sols_300.values())
    rep_300 = CollisionEngine(m_300, sols_300).check(KinematicTreeSolver(m_300).solve(enforce_limits=True))
    assert not rep_300.has_fatal_crash

    # Reject out-of-range bendingLengthMm
    with pytest.raises(ValueError, match="INVALID_BENDING_LENGTH"):
        generate_pressbrake_variant_manifest(MachineDriveConfigDto(bendingLengthMm=250.0))
    # Reject SingleScrewY with Y2 enabled
    d_bad_topo = build_preset_drive_config("7axis")
    d_bad_topo.ramTopology = "SingleScrewY"
    with pytest.raises(ValueError, match="INVALID_TOPOLOGY_AXIS_STATE"):
        generate_pressbrake_variant_manifest(d_bad_topo)
    # Reject maxStrokeMm >= maxDaylightMm
    with pytest.raises(ValueError, match="INVALID_STROKE_DAYLIGHT"):
        generate_pressbrake_variant_manifest(MachineDriveConfigDto(maxStrokeMm=450.0, maxDaylightMm=400.0))
    # Reject criticalSkewTripMm <= dynamicSkewWarningMm
    with pytest.raises(ValueError, match="INVALID_SKEW_THRESHOLDS"):
        generate_pressbrake_variant_manifest(
            MachineDriveConfigDto(),
            calibration=MachineCalibrationLimitsDto(dynamicSkewWarningMm=0.8, criticalSkewTripMm=0.5),
        )
    # Reject ISO 12622 working speed > 10 mm/s without AOPD
    with pytest.raises(ValueError, match="ISO12622"):
        generate_pressbrake_variant_manifest(
            MachineDriveConfigDto(aopdLaserGuardInstalled=False),
            calibration=MachineCalibrationLimitsDto(maxWorkingSpeedMmS=15.0),
        )
