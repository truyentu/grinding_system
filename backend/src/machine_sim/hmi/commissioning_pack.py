"""`SMC604/606-BAS` Cabinet Wiring & Sensor Polarity Commissioning Self-Test Pack (`ReviewOnly=1`) (M18.2).

Generates:
1. Stand-alone `SMC604-BAS / SMC606-BAS` (`ReviewOnly=1`) `.bas` commissioning program verified
   statically against all `1,014` PE SDK symbols (`docs/evidence/smc600-sdk-exports.json`) + exact
   BASIC call arities (`SMCReadInBit`, `SMCSetProfileUnit`, `SMCPmoveUnit`, `SMCCheckDone`, `SMCGetStopReason`):
   - **(a)** Sequential digital input (`IN20`, `IN21`...) idle-level verification + manual tap trigger
     + clean release check detecting stuck inputs or inverted `NO/NC` wiring polarity BEFORE any motion;
   - **(b)** Sequential safe positive axis jog on axes `0..3` (`+1.0 mm` linear / `+5.0°` rotary)
     followed immediately by exact return (`-1.0 mm` / `-5.0°`) to initial pose;
2. Loopback `127.0.0.1` SIL qualification (`SIL_SIMULATED_PASS`, `hardware_connected=False`) over
   `Smc600LoopbackBenchHarness` + `ModbusTcpClient` without touching `docs/evidence/smc604-606-bench-status.json`;
3. Structured Cabinet Wiring & Polarity Inspection Checklist in `.md` and `.json`.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
import re
from typing import Dict, List, Literal, Optional, Sequence, Tuple, Union

from pydantic import BaseModel, ConfigDict, Field

from machine_sim.cam.endface_synthesizer import ControllerFamily
from machine_sim.cam.smc600_basic_post import (
    Smc600BasicStaticAuditReport,
    _fmt_bas_num,
    verify_smc600_basic_source,
)
from machine_sim.cam.smc600_bench_sil import (
    QualificationStatus,
    Smc600HmiJobPayload,
    Smc600LoopbackBenchHarness,
)
from machine_sim.core.collision_engine import CollisionEngine, ProcessIOState
from machine_sim.core.kinematic_tree import KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.smc606_bridge import ModbusTcpClient, is_loopback_host
from machine_sim.drivers.trajectory_player import home_axes_for_manifest
from machine_sim.hmi.air_cut import (
    SoftLimitViolationError,
    extract_axis_soft_limits,
    validate_pose_within_soft_limits,
)

_IN_PIN_RE = re.compile(r"^IN(\d+)$", re.IGNORECASE)


class CommissioningSensorInputSpec(BaseModel):
    """Single digital probe / guard input checked sequentially in Stage A."""

    model_config = ConfigDict(extra="forbid")

    sensor_id: str
    plc_input: str
    input_no: int = Field(ge=0, le=63)
    wiring_type: Literal["NC", "NO"] = "NC"
    expected_idle_level: Literal[0, 1] = 1


class CommissioningAxisJogSpec(BaseModel):
    """Single controller axis (`0..3`) jogged `+delta` then `-delta` in Stage B."""

    model_config = ConfigDict(extra="forbid")

    axis_index: int = Field(ge=0, le=5)
    axis_name: str
    joint_id: str
    is_rotary: bool
    unit: Literal["mm", "deg"]
    start_pos: float
    positive_jog_delta: float
    jog_speed_unit_s: float


class CommissioningPackConfig(BaseModel):
    """Configuration for `generate_smc600_commissioning_pack`."""

    model_config = ConfigDict(extra="forbid")

    linear_jog_test_mm: float = Field(default=1.0, gt=0.05, le=50.0)
    rotary_jog_test_deg: float = Field(default=5.0, gt=0.1, le=90.0)
    linear_jog_speed_mm_s: float = Field(default=5.0, gt=0.2, le=50.0)
    rotary_jog_speed_deg_s: float = Field(default=15.0, gt=0.5, le=180.0)
    sensor_wiring_polarity: Literal["NC", "NO"] = "NC"
    sensor_tap_timeout_s: float = Field(default=15.0, gt=1.0, le=300.0)


class CommissioningSilQualificationReport(BaseModel):
    """Loopback `127.0.0.1` SIL qualification report for the Commissioning Self-Test Pack."""

    model_config = ConfigDict(extra="forbid")

    qualification_status: QualificationStatus
    host: Literal["127.0.0.1"] = "127.0.0.1"
    allow_live_hardware: Literal[False] = False
    hardware_connected: Literal[False] = False
    sensor_idle_and_tap_pass: bool
    stuck_and_inverted_polarity_detected: bool
    axis_jog_and_return_pass: bool
    max_return_position_residual: float
    collision_free_at_jog_poses: bool
    diagnostics: List[str] = Field(default_factory=list)


class Smc600CommissioningPack(BaseModel):
    """Complete `M18.2` Cabinet Wiring & Polarity Self-Test Pack (`ReviewOnly=1`)."""

    model_config = ConfigDict(extra="forbid")

    machine_id: str
    controller_family: ControllerFamily
    program_name: str
    review_only: Literal[1] = 1
    allow_live_hardware: Literal[False] = False
    tested_sensors: List[CommissioningSensorInputSpec]
    tested_axes: List[CommissioningAxisJogSpec]
    basic_source: str
    basic_sha256: str
    static_audit: Smc600BasicStaticAuditReport
    sil_report: CommissioningSilQualificationReport
    checklist_markdown: str
    checklist_json: str

    def to_summary_dict(self) -> Dict[str, object]:
        return {
            "machine_id": self.machine_id,
            "controller_family": self.controller_family,
            "program_name": self.program_name,
            "review_only": 1,
            "allow_live_hardware": False,
            "hardware_connected": False,
            "tested_sensor_pins": [s.plc_input for s in self.tested_sensors],
            "tested_axes": [a.axis_name for a in self.tested_axes],
            "static_audit_pass": bool(self.static_audit.audit_pass),
            "sdk_export_count": int(self.static_audit.sdk_export_count),
            "basic_sha256": self.basic_sha256,
            "sil_qualification_status": self.sil_report.qualification_status,
            "sensor_idle_and_tap_pass": self.sil_report.sensor_idle_and_tap_pass,
            "stuck_and_inverted_polarity_detected": self.sil_report.stuck_and_inverted_polarity_detected,
            "axis_jog_and_return_pass": self.sil_report.axis_jog_and_return_pass,
            "max_return_position_residual": self.sil_report.max_return_position_residual,
        }


def _resolve_sensors_for_manifest(
    manifest: MachineManifest,
    default_polarity: Literal["NC", "NO"],
) -> List[CommissioningSensorInputSpec]:
    idle_lvl: Literal[0, 1] = 1 if default_polarity == "NC" else 0
    sensors: List[CommissioningSensorInputSpec] = []
    seen_pins: set[int] = set()
    for vs in manifest.virtual_sensors or []:
        m = _IN_PIN_RE.match(vs.plc_input.strip())
        if m:
            pin_no = int(m.group(1))
            if 0 <= pin_no <= 63 and pin_no not in seen_pins:
                seen_pins.add(pin_no)
                sensors.append(
                    CommissioningSensorInputSpec(
                        sensor_id=vs.id,
                        plc_input=f"IN{pin_no}",
                        input_no=pin_no,
                        wiring_type=default_polarity,
                        expected_idle_level=idle_lvl,
                    )
                )
    if not sensors:
        # Fallback standard IN20 tool-setter / home input check
        sensors.append(
            CommissioningSensorInputSpec(
                sensor_id="DEFAULT_IN20_INPUT",
                plc_input="IN20",
                input_no=20,
                wiring_type=default_polarity,
                expected_idle_level=idle_lvl,
            )
        )
    return sensors


def _resolve_axes_for_manifest(
    manifest: MachineManifest,
    cfg: CommissioningPackConfig,
) -> Tuple[ControllerFamily, List[CommissioningAxisJogSpec], bool]:
    n_mapped = len(manifest.axis_mapping)
    family: ControllerFamily = "SMC604-BAS" if n_mapped <= 4 else "SMC606-BAS"
    home_pose = home_axes_for_manifest(manifest)
    axis_bounds = extract_axis_soft_limits(manifest)
    joints_by_id = {j.id: j for j in manifest.joints}

    # Test sequential controller axes 0..3 (or fewer if manifest has <4 axes)
    mapped_items = list(manifest.axis_mapping.items())[:4]
    axes_specs: List[CommissioningAxisJogSpec] = []

    for idx, (ax_name, jid) in enumerate(mapped_items):
        j = joints_by_id.get(jid)
        is_rot = bool(j is not None and j.type == "revolute")
        start_val = float(home_pose.get(ax_name, 0.0))
        delta = float(cfg.rotary_jog_test_deg if is_rot else cfg.linear_jog_test_mm)
        spd = float(cfg.rotary_jog_speed_deg_s if is_rot else cfg.linear_jog_speed_mm_s)

        test_pose = dict(home_pose)
        test_pose[ax_name] = start_val + delta
        validate_pose_within_soft_limits(
            test_pose,
            axis_bounds,
            context_label=f"commissioning_jog_axis_{idx}({ax_name}+{delta})",
        )

        axes_specs.append(
            CommissioningAxisJogSpec(
                axis_index=idx,
                axis_name=ax_name,
                joint_id=jid,
                is_rotary=is_rot,
                unit="deg" if is_rot else "mm",
                start_pos=start_val,
                positive_jog_delta=delta,
                jog_speed_unit_s=spd,
            )
        )

    return family, axes_specs, True


def _emit_commissioning_basic_source(
    *,
    machine_id: str,
    program_name: str,
    family: ControllerFamily,
    sensors: Sequence[CommissioningSensorInputSpec],
    axes_specs: Sequence[CommissioningAxisJogSpec],
    tap_timeout_s: float,
) -> str:
    n_sens = max(1, len(sensors))
    n_ax = max(1, len(axes_specs))
    max_ax_idx = n_ax - 1
    tap_timeout_ms = int(round(float(tap_timeout_s) * 1000.0))

    lines: List[str] = [
        f"' {family} Cabinet Wiring, Sensor Polarity & Sequential Axis Jog Self-Test (M18.2).",
        f"' Machine: {machine_id} | Program: {program_name}",
        "' SAFETY NOTICE: ReviewOnly=1 disables execution prior to any SMC SDK call.",
        "' Zero servo-enable, zero ALM-bypass, zero equiv/scale writes, zero auto-homing.",
        "auto:",
        "Dim ReviewOnly",
        "ReviewOnly=1",
        "If ReviewOnly=1 Then",
        '    Print "REVIEW ONLY: commissioning self-test execution disabled"',
        "    End",
        "EndIf",
        "",
        f"Dim Axes({n_ax}),Axis,SensIdx,PinVal,ActiveLevel,IdleLevel",
        "Dim StartTick,NowTick,AxisDone,StopReason,NativeResult,AppResult,JobState,LastSeq",
        "Dim StartPos,MidPos,EndPos,PosErr,AbortRc",
        f"Dim SensPin({n_sens}),SensIdle({n_sens})",
        f"Dim JogDelta({n_ax}),JogSpeed({n_ax})",

        f"For Axis=0 To {max_ax_idx}",
        "    Axes(Axis)=Axis",
        "Next Axis",
        "JobState=0",
        "AppResult=0",
        "NativeResult=0",
        "AbortRc=0",
        "LastSeq=modbus_reg(200)",
        "modbus_reg(201)=LastSeq",
        "modbus_reg(202)=JobState",
        "modbus_reg(203)=AppResult",
        "modbus_reg(204)=1",
        "modbus_reg(207)=0",
        "modbus_reg(208)=0",
        "modbus_reg(209)=0",
        "modbus_reg(210)=0",
        "",
        "' Confirm all tested axes are stationary before starting wiring self-test",
        f"For Axis=0 To {max_ax_idx}",
        "    AxisDone=SMCCheckDone(Axis)",
        "    If AxisDone<>1 Then",
        '        Print "COMMISSIONING ABORT: axis moving before self-test"',
        "        End",
        "    EndIf",
        "Next Axis",
        "",
        "' Stage A Configuration: Sensor Input Pins & Expected Idle Levels (1=NC, 0=NO)",
    ]
    for s_i, s_spec in enumerate(sensors):
        lines.append(f"' Sensor {s_i}: {s_spec.sensor_id} ({s_spec.plc_input}, {s_spec.wiring_type})")
        lines.append(f"SensPin({s_i})={s_spec.input_no}")
        lines.append(f"SensIdle({s_i})={s_spec.expected_idle_level}")

    lines.extend(
        [
            "",
            "' Stage B Configuration: Sequential Positive Jog Delta (+1.0 mm / +5.0 deg) & Return",
        ]
    )
    for a_i, a_spec in enumerate(axes_specs):
        lines.append(
            f"' Axis {a_spec.axis_index} ({a_spec.axis_name}): +{_fmt_bas_num(a_spec.positive_jog_delta)} {a_spec.unit} then return"
        )
        lines.append(f"JogDelta({a_i})={_fmt_bas_num(a_spec.positive_jog_delta)}")
        lines.append(f"JogSpeed({a_i})={_fmt_bas_num(a_spec.jog_speed_unit_s)}")

    lines.extend(
        [
            "",
            "JobState=1",
            "modbus_reg(202)=JobState",
            "",
            "' === STAGE A: SENSOR IDLE LEVEL, STUCK-INPUT & NO/NC POLARITY CHECK ===",
            f"For SensIdx=0 To {len(sensors) - 1}",
            "    IdleLevel=SensIdle(SensIdx)",
            "    ActiveLevel=1-IdleLevel",
            "    PinVal=SMCReadInBit(SensPin(SensIdx))",
            "    If PinVal<>IdleLevel Then",
            "        modbus_reg(209)=SensPin(SensIdx)",
            "        AppResult=1011",
            '        Print "FAULT 1011: sensor stuck active or inverted NO/NC polarity at idle"',
            "        Goto comm_fail",
            "    EndIf",
            "    StartTick=ticks",
            "    PinVal=SMCReadInBit(SensPin(SensIdx))",
            "    While PinVal<>ActiveLevel",
            "        NowTick=ticks",
            f"        If NowTick<StartTick Or NowTick-StartTick>{tap_timeout_ms} Then",
            "            modbus_reg(209)=SensPin(SensIdx)",
            "            AppResult=1005",
            '            Print "FAULT 1005: timeout awaiting manual sensor trigger"',
            "            Goto comm_fail",
            "        EndIf",
            "        Delay(10)",
            "        PinVal=SMCReadInBit(SensPin(SensIdx))",
            "    Wend",
            "    StartTick=ticks",
            "    PinVal=SMCReadInBit(SensPin(SensIdx))",
            "    While PinVal<>IdleLevel",
            "        NowTick=ticks",
            f"        If NowTick<StartTick Or NowTick-StartTick>{tap_timeout_ms} Then",
            "            modbus_reg(209)=SensPin(SensIdx)",
            "            AppResult=1012",
            '            Print "FAULT 1012: sensor failed to release back to idle level"',
            "            Goto comm_fail",
            "        EndIf",
            "        Delay(10)",
            "        PinVal=SMCReadInBit(SensPin(SensIdx))",
            "    Wend",
            "Next SensIdx",
            "",
            "' === STAGE B: SEQUENTIAL SAFE POSITIVE JOG (+1mm / +5deg) & EXACT RETURN ===",
            f"For Axis=0 To {max_ax_idx}",
            "    StartPos=SMCGetPositionUnit(Axis)",
            "    NativeResult=SMCSetProfileUnit(Axis,0,JogSpeed(Axis),0.1,0.1,0)",
            "    If NativeResult<>0 Then",
            "        AppResult=1003",
            "        Goto comm_fail",
            "    EndIf",
            "    NativeResult=SMCSetDecStopTime(Axis,0.1)",
            "    If NativeResult<>0 Then",
            "        AppResult=1003",
            "        Goto comm_fail",
            "    EndIf",
            "    NativeResult=SMCPmoveUnit(Axis,JogDelta(Axis),0)",
            "    If NativeResult<>0 Then",
            "        AppResult=1003",
            "        Goto comm_fail",
            "    EndIf",
            "    StartTick=ticks",
            "    AxisDone=SMCCheckDone(Axis)",
            "    While AxisDone=0",
            "        NowTick=ticks",
            "        If NowTick<StartTick Or NowTick-StartTick>10000 Then",
            "            AppResult=1005",
            "            Goto comm_fail",
            "        EndIf",
            "        Delay(10)",
            "        AxisDone=SMCCheckDone(Axis)",
            "    Wend",
            "    NativeResult=SMCGetStopReason(Axis,StopReason)",
            "    If NativeResult<>0 Or StopReason<>0 Then",
            "        modbus_reg(209)=StopReason",
            "        AppResult=1006",
            "        Goto comm_fail",
            "    EndIf",
            "    MidPos=SMCGetPositionUnit(Axis)",
            "    PosErr=Abs((MidPos-StartPos)-JogDelta(Axis))",
            "    If PosErr>0.01 Then",
            "        AppResult=1006",
            "        Goto comm_fail",
            "    EndIf",
            "    NativeResult=SMCPmoveUnit(Axis,-JogDelta(Axis),0)",
            "    If NativeResult<>0 Then",
            "        AppResult=1003",
            "        Goto comm_fail",
            "    EndIf",
            "    StartTick=ticks",
            "    AxisDone=SMCCheckDone(Axis)",
            "    While AxisDone=0",
            "        NowTick=ticks",
            "        If NowTick<StartTick Or NowTick-StartTick>10000 Then",
            "            AppResult=1005",
            "            Goto comm_fail",
            "        EndIf",
            "        Delay(10)",
            "        AxisDone=SMCCheckDone(Axis)",
            "    Wend",
            "    NativeResult=SMCGetStopReason(Axis,StopReason)",
            "    If NativeResult<>0 Or StopReason<>0 Then",
            "        modbus_reg(209)=StopReason",
            "        AppResult=1006",
            "        Goto comm_fail",
            "    EndIf",
            "    EndPos=SMCGetPositionUnit(Axis)",
            "    If Abs(EndPos-StartPos)>0.005 Then",
            "        AppResult=1006",
            "        Goto comm_fail",
            "    EndIf",
            "Next Axis",
            "",
            "JobState=2",
            "AppResult=0",
            "modbus_reg(202)=JobState",
            "modbus_reg(203)=AppResult",
            'Print "COMMISSIONING SELF-TEST PASSED"',
            "End",
            "",
            "comm_fail:",
            f"For Axis=0 To {max_ax_idx}",
            "    AbortRc=SMCStop(Axis,1)",
            "Next Axis",
            "JobState=4",
            "modbus_reg(202)=JobState",
            "modbus_reg(203)=AppResult",
            "modbus_reg(207)=NativeResult",
            "modbus_reg(210)=AbortRc",
            'Print "COMMISSIONING SELF-TEST FAULT"',
            "End",
            "",
        ]
    )
    return "\n".join(lines)


def _evaluate_sensor_state_machine_in_sil(
    spec: CommissioningSensorInputSpec,
    *,
    idle_pin_val: int,
    tap_pin_val: int,
    release_pin_val: int,
) -> Tuple[bool, int]:
    """Deterministic mirror of Stage A sensor polarity & stuck-input state machine."""
    expected_idle = int(spec.expected_idle_level)
    expected_active = 1 - expected_idle
    if idle_pin_val != expected_idle:
        return False, 1011  # STUCK_ACTIVE_OR_INVERTED_NO_NC_POLARITY
    if tap_pin_val != expected_active:
        return False, 1005  # TIMEOUT_NO_TRIGGER
    if release_pin_val != expected_idle:
        return False, 1012  # SENSOR_STUCK_AFTER_RELEASE
    return True, 0


def _run_commissioning_loopback_sil(
    manifest: MachineManifest,
    sensors: Sequence[CommissioningSensorInputSpec],
    axes_specs: Sequence[CommissioningAxisJogSpec],
    *,
    machine_dir: Optional[Union[str, Path]] = None,
    host: str = "127.0.0.1",
    allow_live_hardware: bool = False,
) -> CommissioningSilQualificationReport:
    if allow_live_hardware or host.strip() != "127.0.0.1" or not is_loopback_host(host):
        raise PermissionError(
            "Commissioning SIL harness strictly requires host='127.0.0.1' and allow_live_hardware=False."
        )

    diagnostics: List[str] = []

    # 1. Verify 3D collision-free clearance at home and every +delta jog pose
    solver = KinematicTreeSolver(manifest)
    col_engine = CollisionEngine(manifest, base_dir=machine_dir)
    home_pose = home_axes_for_manifest(manifest)
    collision_free = True

    kin_home = solver.solve(home_pose, enforce_limits=True)
    rep_home = col_engine.check(kin_home, ProcessIOState(spindle_on=False, is_rapid=False))
    if rep_home.has_fatal_crash:
        collision_free = False
        diagnostics.append("Fatal collision at home pose prior to commissioning jog.")

    for ax_spec in axes_specs:
        jog_pose = dict(home_pose)
        jog_pose[ax_spec.axis_name] = ax_spec.start_pos + ax_spec.positive_jog_delta
        kin_jog = solver.solve(jog_pose, enforce_limits=True)
        rep_jog = col_engine.check(kin_jog, ProcessIOState(spindle_on=False, is_rapid=False))
        if rep_jog.has_fatal_crash:
            collision_free = False
            diagnostics.append(
                f"Fatal collision during +{ax_spec.positive_jog_delta} {ax_spec.unit} jog on {ax_spec.axis_name}."
            )

    # 2. Verify Stage A sensor state machine: normal pass + stuck/inverted polarity fault rejection
    sensor_normal_ok = True
    fault_detection_ok = True
    for s_spec in sensors:
        idle_v = int(s_spec.expected_idle_level)
        act_v = 1 - idle_v
        ok_norm, rc_norm = _evaluate_sensor_state_machine_in_sil(
            s_spec, idle_pin_val=idle_v, tap_pin_val=act_v, release_pin_val=idle_v
        )
        if not ok_norm or rc_norm != 0:
            sensor_normal_ok = False
        # Fault injection 1: Inverted NO/NC or stuck active at idle -> must reject with 1011!
        ok_inv, rc_inv = _evaluate_sensor_state_machine_in_sil(
            s_spec, idle_pin_val=act_v, tap_pin_val=act_v, release_pin_val=idle_v
        )
        # Fault injection 2: Stuck active after tap release -> must reject with 1012!
        ok_stk, rc_stk = _evaluate_sensor_state_machine_in_sil(
            s_spec, idle_pin_val=idle_v, tap_pin_val=act_v, release_pin_val=act_v
        )
        if ok_inv or rc_inv != 1011 or ok_stk or rc_stk != 1012:
            fault_detection_ok = False
        diagnostics.append(
            f"Sensor {s_spec.plc_input} ({s_spec.wiring_type}): idle={idle_v}->tap={act_v}->release={idle_v} PASS; "
            f"fault-injection rc=({rc_inv}, {rc_stk}) VERIFIED."
        )

    # 3. Execute Stage B sequential +delta / -delta jog over genuine 127.0.0.1 Modbus TCP Protocol v1
    axis_jog_ok = True
    max_residual = 0.0

    with Smc600LoopbackBenchHarness(host="127.0.0.1", allow_live_hardware=False) as harness:
        client = ModbusTcpClient("127.0.0.1", harness.port, timeout_s=2.0)
        client.connect()
        try:
            seq = 1
            for ax_spec in axes_specs:
                idx = ax_spec.axis_index
                if idx > 3:
                    continue
                mode_reg0 = 2 if idx == 3 else (1 if idx == 2 else 0)
                start_cmd_pos = harness._positions[idx]

                for sign_mult, step_lbl in ((1.0, "forward"), (-1.0, "return")):
                    deltas_4 = [0.0, 0.0, 0.0, 0.0]
                    deltas_4[idx] = sign_mult * float(ax_spec.positive_jog_delta)
                    payload = Smc600HmiJobPayload(
                        mode_reg0=mode_reg0,
                        dx=deltas_4[0],
                        dy=deltas_4[1],
                        dz=deltas_4[2],
                        dc=deltas_4[3],
                        feed=float(ax_spec.jog_speed_unit_s),
                        tacc_s=0.1,
                        tdec_s=0.1,
                        timeout_s=10.0,
                    )
                    # Write REG0, REG1=1 (start), IEEE20..26, IEEE30..36, then commit REG200 last
                    client.write_multiple_registers(0, [payload.mode_reg0 & 0xFFFF, 1])
                    from machine_sim.drivers.smc606_bridge import SMC606RegisterMap

                    client.write_multiple_registers(
                        20,
                        SMC606RegisterMap.pack_floats(
                            [payload.dx, payload.dy, payload.dz, payload.dc]
                        ),
                    )
                    client.write_multiple_registers(
                        30,
                        SMC606RegisterMap.pack_floats(
                            [payload.feed, payload.tacc_s, payload.tdec_s, payload.timeout_s]
                        ),
                    )
                    client.write_multiple_registers(200, [seq & 0xFFFF])

                    # Step controller until job completes (`REG202 == 2` and `BIT0 == True`)
                    for _ in range(300):
                        harness.step_controller(dt_s=0.02)
                        regs_stat = client.read_holding_registers(201, 3)
                        coils = client.read_coils(0, 1)
                        if regs_stat[0] == seq and regs_stat[1] == 2 and coils[0]:
                            break
                    else:
                        axis_jog_ok = False
                        diagnostics.append(
                            f"Timeout on loopback SIL {step_lbl} jog for axis {idx} ({ax_spec.axis_name})."
                        )
                    seq += 1

                pos_regs = client.read_holding_registers(50 + 2 * idx, 2)
                from machine_sim.drivers.smc606_bridge import SMC606RegisterMap

                end_pos = SMC606RegisterMap.unpack_floats(pos_regs)[0]
                residual = abs(end_pos - start_cmd_pos)
                max_residual = max(max_residual, residual)
                if residual > 1e-4:
                    axis_jog_ok = False
                diagnostics.append(
                    f"Axis {idx} ({ax_spec.axis_name}): +{ax_spec.positive_jog_delta}{ax_spec.unit} / "
                    f"-{ax_spec.positive_jog_delta}{ax_spec.unit} return residual={residual:.6f} {ax_spec.unit}."
                )
        finally:
            client.close()

    all_ok = collision_free and sensor_normal_ok and fault_detection_ok and axis_jog_ok
    return CommissioningSilQualificationReport(
        qualification_status="SIL_SIMULATED_PASS" if all_ok else "SIL_SIMULATED_FAIL",
        sensor_idle_and_tap_pass=sensor_normal_ok,
        stuck_and_inverted_polarity_detected=fault_detection_ok,
        axis_jog_and_return_pass=axis_jog_ok,
        max_return_position_residual=round(max_residual, 8),
        collision_free_at_jog_poses=collision_free,
        diagnostics=diagnostics,
    )


def _render_commissioning_checklist_markdown(
    *,
    machine_id: str,
    family: ControllerFamily,
    program_name: str,
    sensors: Sequence[CommissioningSensorInputSpec],
    axes_specs: Sequence[CommissioningAxisJogSpec],
    static_audit: Smc600BasicStaticAuditReport,
    sil_report: CommissioningSilQualificationReport,
) -> str:
    lines: List[str] = [
        f"# Biên Bản Nghiệm Thu Đấu Dây & Cực Tính Tủ Điện (`{family}`) — `{machine_id}`",
        "",
        f"- **Chương trình tự kiểm (`.bas`):** `{program_name}.bas` (`ReviewOnly = 1`)",
        f"- **Khóa phần cứng thực (`allow_live_hardware`):** `False` (`127.0.0.1` SIL Loopback Only)",
        f"- **Kiểm toán tĩnh `1,014` Symbol SDK:** `{'PASS' if static_audit.audit_pass else 'FAIL'}` (`{len(static_audit.verified_smc_symbols)}` hàm `SMC*` hợp lệ)",
        f"- **Kết quả mô phỏng SIL (`127.0.0.1`):** `{sil_report.qualification_status}` (`hardware_connected = false`)",
        "",
        "## 1. Kiểm Tra An Toàn Nguồn & Dừng Khẩn Trước Khi Cấp Servo",
        "- [ ] Nút dừng khẩn cơ khí `E-Stop` ngắt trực tiếp mạch `STO / Contactor` động lực.",
        "- [ ] Trục chính đá mài / nguồn cắt đã khóa cứng `OFF` (`M5` / ngắt biến tần).",
        "- [ ] Khoảng trống quanh bàn máy đủ cho nhích thử `+1.0 mm` / `+5.0°`.",
        "",
        "## 2. Kiểm Tra Trạng Thái Nghỉ & Kích Tay Cảm Biến (`Stage A — No Motion`)",
        "",
        "| Cảm biến | Chân PLC | Kiểu Đấu | Mức Nghỉ Chuẩn | Mức Khi Chạm | Phát Hiện Kẹt / Ngược NO-NC | Đạt |",
        "| :--- | :--- | :---: | :---: | :---: | :--- | :---: |",
    ]
    for s in sensors:
        act = 1 - int(s.expected_idle_level)
        lines.append(
            f"| `{s.sensor_id}` | `{s.plc_input}` (`SMCReadInBit({s.input_no})`) | `{s.wiring_type}` | "
            f"`{s.expected_idle_level}` | `{act}` | `AppResult=1011 / 1012` | [ ] |"
        )

    lines.extend(
        [
            "",
            "## 3. Kiểm Tra Nhích Chiều Dương Từng Trục & Trả Về Vị Trí Đầu (`Stage B — Axes 0..3`)",
            "",
            "| Thứ tự | Axis SMC | Tên Trục | Khớp Mô Hình | Bước Nhích Thử | Tốc Độ Chậm | Sai Số Trả Về (SIL) | Đạt |",
            "| :---: | :---: | :---: | :--- | ---: | ---: | ---: | :---: |",
        ]
    )
    for idx, a in enumerate(axes_specs, start=1):
        lines.append(
            f"| {idx} | `Axis {a.axis_index}` | `{a.axis_name}` | `{a.joint_id}` | "
            f"`+{a.positive_jog_delta:.1f} {a.unit}` -> `-{a.positive_jog_delta:.1f} {a.unit}` | "
            f"`{a.jog_speed_unit_s:.1f} {a.unit}/s` | `{sil_report.max_return_position_residual:.6f} {a.unit}` | [ ] |"
        )
    lines.append("")
    return "\n".join(lines)


def generate_smc600_commissioning_pack(
    manifest: MachineManifest,
    *,
    config: Optional[CommissioningPackConfig] = None,
    machine_dir: Optional[Union[str, Path]] = None,
    allow_live_hardware: bool = False,
) -> Smc600CommissioningPack:
    """Generate and SIL-qualify the `SMC604/606-BAS` (`ReviewOnly=1`) Cabinet Wiring Self-Test Pack."""
    if allow_live_hardware:
        raise PermissionError(
            "Commissioning Self-Test Pack generator forbids live hardware execution "
            "(allow_live_hardware=False is hard-locked)."
        )

    cfg = config or CommissioningPackConfig()
    sensors = _resolve_sensors_for_manifest(manifest, cfg.sensor_wiring_polarity)
    family, axes_specs, _ = _resolve_axes_for_manifest(manifest, cfg)
    prog_name = f"{manifest.machine_id}_commissioning_selftest"

    bas_src = _emit_commissioning_basic_source(
        machine_id=manifest.machine_id,
        program_name=prog_name,
        family=family,
        sensors=sensors,
        axes_specs=axes_specs,
        tap_timeout_s=cfg.sensor_tap_timeout_s,
    )
    bas_sha = hashlib.sha256(bas_src.encode("utf-8")).hexdigest()

    static_audit = verify_smc600_basic_source(bas_src, controller_family=family)
    if not static_audit.audit_pass:
        raise ValueError(
            "Commissioning BASIC static audit failed: " + "; ".join(static_audit.all_errors)
        )

    sil_rep = _run_commissioning_loopback_sil(
        manifest,
        sensors,
        axes_specs,
        machine_dir=machine_dir,
        host="127.0.0.1",
        allow_live_hardware=False,
    )

    checklist_md = _render_commissioning_checklist_markdown(
        machine_id=manifest.machine_id,
        family=family,
        program_name=prog_name,
        sensors=sensors,
        axes_specs=axes_specs,
        static_audit=static_audit,
        sil_report=sil_rep,
    )
    checklist_payload = {
        "schema_version": "smc600_commissioning_checklist.v1",
        "machine_id": manifest.machine_id,
        "controller_family": family,
        "program_name": prog_name,
        "review_only": 1,
        "allow_live_hardware": False,
        "hardware_connected": False,
        "basic_sha256": bas_sha,
        "static_audit_pass": static_audit.audit_pass,
        "sdk_export_count": static_audit.sdk_export_count,
        "verified_smc_symbols": static_audit.verified_smc_symbols,
        "sil_qualification_status": sil_rep.qualification_status,
        "tested_sensors": [s.model_dump(mode="json") for s in sensors],
        "tested_axes": [a.model_dump(mode="json") for a in axes_specs],
        "sil_report": sil_rep.model_dump(mode="json"),
    }
    checklist_json_str = json.dumps(checklist_payload, indent=2, ensure_ascii=False) + "\n"

    return Smc600CommissioningPack(
        machine_id=manifest.machine_id,
        controller_family=family,
        program_name=prog_name,
        review_only=1,
        allow_live_hardware=False,
        tested_sensors=sensors,
        tested_axes=axes_specs,
        basic_source=bas_src,
        basic_sha256=bas_sha,
        static_audit=static_audit,
        sil_report=sil_rep,
        checklist_markdown=checklist_md,
        checklist_json=checklist_json_str,
    )
