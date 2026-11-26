"""Pressbrake.Contracts v1.2.0 camelCase DTOs & Live TelemetryFrame Driver (M5).

Implements frozen `wire-protocol.v1.1.schema.json` & Spec 01 §6:
- Complete Pydantic v2 camelCase DTOs:
  `TelemetryFrame`, `TelemetryAxisSample`, `MachineDriveConfigDto`, `MachineDriveAxisDto`,
  `MachineCalibrationLimitsDto`, `PartProgramDto`, `BendStepDto`, `PunchDto`, `DieDto`,
  `CyclePhase` (all 14 values + 9-value Smc606FakeTransport baseline), `PedalState` (all 4 values).
- `PressbrakeTelemetryDriver`:
  - Dual-mode Digital Twin engine supporting both:
    (1) Standalone 8-phase S-curve cycle playback (`configure_program` -> `evaluate_cycle_frame`)
    (2) Live `TelemetryFrame` ingestion (`25-60 Hz` from `.NET Pressbrake.Core` / `SMC606-IEC`)
  - Drives `KinematicTreeSolver`, `PressbrakeBendingPlugin` (`E22`), and `evaluate_pressbrake_safety`
    (all 12 mandatory `E01..E26` collision & `AOPD` guard rules), emitting exact `SimStateFrame` v1.1
    and `0x01` binary `E22` mesh payloads.
"""

from __future__ import annotations

import json
import threading
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional, Tuple, Union

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

from machine_sim.core.collision_engine import CollisionEngine, CollisionReport
from machine_sim.core.geometry_builder import LinkSolid, build_link_solid
from machine_sim.core.kinematic_tree import (
    KinematicState,
    KinematicTreeSolver,
    matrix_to_column_major_list,
)
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.plugins.pressbrake_bending import (
    DEFAULT_PINCH_Y_MM,
    DEFAULT_SPRINGBACK_DEG,
    SHEET_BODY_ID,
    PressbrakeBendingPlugin,
    PressbrakeCycleFrame,
    compute_bend_angle_from_penetration,
    compute_no_scale_compliance_mm,
    compute_punch_tip_y_mm,
    estimate_bending_force_ton,
    evaluate_pressbrake_safety,
    generate_8phase_cycle,
)

WORKPIECE_STOCK_ID = "WORKPIECE_STOCK"

CyclePhase = Literal[
    "Idle",
    "Preparing",
    "Positioning",
    "FastApproach",
    "MuteTransition",
    "Bending",
    "Dwell",
    "Decompression",
    "Returning",
    "Completed",
    "StopRequested",
    "Stopped",
    "FaultStopped",
    "Homing",
]

BASELINE_SMC606_CYCLE_PHASES: Tuple[str, ...] = (
    "Idle",
    "Preparing",
    "Positioning",
    "Bending",
    "Returning",
    "Completed",
    "StopRequested",
    "Stopped",
    "FaultStopped",
)

EXTENDED_CYCLE_PHASES: Tuple[str, ...] = (
    "Idle",
    "Preparing",
    "Positioning",
    "FastApproach",
    "MuteTransition",
    "Bending",
    "Dwell",
    "Decompression",
    "Returning",
    "Completed",
    "StopRequested",
    "Stopped",
    "FaultStopped",
    "Homing",
)

PedalState = Literal["Released", "ReadyMid", "DownBend", "EmergencyStop"]
TelemetryAxisId = Literal["Y1", "Y2", "X", "R", "Z1", "Z2", "CROWN"]
YFeedbackModeDto = Literal["WithLinearScale", "WithoutLinearScaleServoOaOb"]


# ---------------------------------------------------------------------------
# Pressbrake.Contracts v1.2.0 Canonical camelCase Pydantic v2 DTOs
# ---------------------------------------------------------------------------


class TelemetryAxisSample(BaseModel):
    model_config = ConfigDict(extra="allow")

    axisId: TelemetryAxisId
    commandMm: float
    encoderMm: float
    quality: str


class TelemetryFrame(BaseModel):
    model_config = ConfigDict(extra="allow")

    bootCounter: int = Field(ge=0)
    sequence: int = Field(ge=0)
    sourceMonoMs: int = Field(ge=0)
    clockQuality: str
    cyclePhase: CyclePhase
    stoppedEvidence: bool
    pedal: PedalState
    safetyStoLatched: bool
    y1Y2SkewMm: float
    activeFaultCodes: List[str] = Field(default_factory=list)
    axes: List[TelemetryAxisSample] = Field(min_length=1)


class MachineDriveAxisDto(BaseModel):
    model_config = ConfigDict(extra="allow")

    axisId: str
    enabled: bool
    channel: str
    motorPulsesPerRev: int = Field(ge=1)
    gearboxNum: float = Field(gt=0.0)
    gearboxDenom: float = Field(gt=0.0)
    pulleyTeethMotor: float = Field(gt=0.0)
    pulleyTeethScrew: float = Field(gt=0.0)
    screwLeadUm: float = Field(gt=0.0)
    invertPulseDir: bool


class MachineDriveConfigDto(BaseModel):
    model_config = ConfigDict(extra="allow")

    schemaId: Literal["MACHINE_DRIVE/1"] = "MACHINE_DRIVE/1"
    revision: int = Field(default=1, ge=1)
    ramTopology: Literal["DualScrewY1Y2"] = "DualScrewY1Y2"
    bendingLengthMm: float = 2500.0
    screwCenterDistanceMm: float = 2150.0
    scaleCenterDistanceMm: float = 2050.0
    maxDaylightMm: float = 420.0
    maxStrokeMm: float = 200.0
    yFeedbackMode: YFeedbackModeDto = "WithLinearScale"
    yScaleResolutionUm: Optional[float] = 1.0
    aopdLaserGuardInstalled: bool = True
    forceTier: Optional[str] = "Tier2Rs485Modbus"
    servoRatedRpm: Optional[float] = 2000.0
    servoMaxRpm: Optional[float] = 3000.0
    servoRatedTorqueNm: Optional[float] = 19.1
    servoMaxPeakTorquePercent: Optional[float] = 250.0
    axes: List[MachineDriveAxisDto] = Field(default_factory=list)


class MachineCalibrationLimitsDto(BaseModel):
    model_config = ConfigDict(extra="allow")

    schemaId: Literal["MACHINE_CALIB/1"] = "MACHINE_CALIB/1"
    revision: int = Field(default=1, ge=1)
    noScaleComplianceMmPerTon: float = 0.014
    maxCompensationCapMm: float = 2.0
    maxMotorToScaleSlipMm: float = 1.5
    fastApproachSpeedMmS: float = 100.0
    defaultMuteOffsetMm: float = 4.0
    maxWorkingSpeedMmS: float = 10.0
    decompressionDistanceMm: float = 0.6
    decompressionSpeedMmS: float = 4.0
    fastReturnSpeedMmS: float = 110.0
    ramAccMmS2: float = 800.0
    ramDecMmS2: float = 800.0
    eStopDecMmS2: float = 2000.0
    sCurveJerkMs: float = 60.0
    maxMachineTonnageTon: float = 32.0
    maxAllowedTiltMm: float = 1.5
    dynamicSkewWarningMm: float = 0.3
    criticalSkewTripMm: float = 1.0


class BendCalculationDto(BaseModel):
    model_config = ConfigDict(extra="allow")

    status: Optional[str] = "CalculatedSim"
    unloadedAngleDeg: Optional[float] = None
    penetrationDepthMm: Optional[float] = None
    targetYLeftMm: Optional[float] = None
    targetYRightMm: Optional[float] = None
    crowningMm: Optional[float] = None


class BendStepDto(BaseModel):
    model_config = ConfigDict(extra="allow")

    bendIndex: int = Field(ge=1)
    targetAngleDeg: float
    bendLengthMm: float
    backgaugeXMm: float
    backgaugeRMm: float
    fingerZ1Mm: float
    fingerZ2Mm: float
    openingMm: float
    speedMmPerSec: float
    dwellMs: float
    y1IndepCorrMm: float = 0.0
    y2IndepCorrMm: float = 0.0
    calculation: Optional[BendCalculationDto] = None


class PartProgramDto(BaseModel):
    model_config = ConfigDict(extra="allow")

    partId: str
    name: str
    materialId: str
    thicknessMm: float = Field(gt=0.0)
    punchId: str
    dieId: str
    bends: List[BendStepDto] = Field(min_length=1)


class PunchDto(BaseModel):
    model_config = ConfigDict(extra="allow")

    punchId: str
    heightMm: float = Field(gt=0.0)
    radiusMm: float = Field(ge=0.0)
    angleDeg: float = Field(gt=0.0)
    maxLoadTonPerMeter: float = Field(gt=0.0)


class DieDto(BaseModel):
    model_config = ConfigDict(extra="allow")

    dieId: str
    vOpeningMm: float = Field(gt=0.0)
    heightMm: float = Field(gt=0.0)
    radiusMm: float = Field(ge=0.0)
    angleDeg: float = Field(gt=0.0)
    maxLoadTonPerMeter: float = Field(gt=0.0)


class PressbrakeProgramRequest(BaseModel):
    """Canonical payload for `POST /api/machines/{machine_id}/program` & `sample_program.json`."""

    model_config = ConfigDict(extra="allow")

    part: PartProgramDto
    punch: PunchDto
    die: DieDto
    drive: Optional[MachineDriveConfigDto] = None
    calibration: Optional[MachineCalibrationLimitsDto] = None


# ---------------------------------------------------------------------------
# SimStateFrame v1.1 Builder for Pressbrake
# ---------------------------------------------------------------------------


def build_pressbrake_sim_state_frame(
    *,
    manifest: MachineManifest,
    label: str,
    axes: Mapping[str, float],
    kin_state: KinematicState,
    collision_report: CollisionReport,
    total_frames: int,
    frame_index: int,
    cycle_phase: str,
    pedal: str,
    safety_sto_latched: bool,
    y1_y2_skew_mm: float,
    crowning_mm: float,
    active_fault_codes: List[str],
    workpiece_deform: Dict[str, Any],
    mesh_version: int = 0,
    extra_pressbrake_fields: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Assemble an exact `wire-protocol.v1.1.schema.json` compliant `SimStateFrame`."""
    link_matrices: Dict[str, List[float]] = {
        lid: matrix_to_column_major_list(mat)
        for lid, mat in kin_state.link_poses.items()
    }
    if "workpiece" in kin_state.mount_poses:
        wp_mat = matrix_to_column_major_list(kin_state.mount_poses["workpiece"])
        link_matrices[WORKPIECE_STOCK_ID] = wp_mat
        link_matrices[SHEET_BODY_ID] = wp_mat

    events = [
        {
            "a": ev.a,
            "b": ev.b,
            "level": ev.level,
            "severity": ev.severity,
            "overlap_volume_mm3": round(float(ev.overlap_volume_mm3), 6),
            "point": (
                [float(ev.point[0]), float(ev.point[1]), float(ev.point[2])]
                if ev.point is not None
                else [0.0, 0.0, 0.0]
            ),
            "message": ev.message,
        }
        for ev in collision_report.events
    ]

    clearances = [
        {
            "a": clr.a,
            "b": clr.b,
            "distance_mm": round(float(clr.distance_mm), 4),
            "point_a": [float(clr.point_a[0]), float(clr.point_a[1]), float(clr.point_a[2])],
            "point_b": [float(clr.point_b[0]), float(clr.point_b[1]), float(clr.point_b[2])],
        }
        for clr in collision_report.clearances
    ]

    aopd_blocked = any(
        ev.level == "GUARD_TRIP" and "E12_aopd_laser_guard" in {ev.a, ev.b}
        for ev in collision_report.events
    )

    merged_faults = list(dict.fromkeys(active_fault_codes))
    for sf in kin_state.skew_faults:
        if sf not in merged_faults:
            merged_faults.append(sf)

    pressbrake_state: Dict[str, Any] = {
        "pedal": pedal,
        "safety_sto_latched": bool(safety_sto_latched),
        "y1_y2_skew_mm": round(float(y1_y2_skew_mm), 6),
        "aopd_blocked": bool(aopd_blocked),
        "crowning_mm": round(float(crowning_mm), 6),
        "active_fault_codes": merged_faults,
    }
    if extra_pressbrake_fields:
        pressbrake_state.update(extra_pressbrake_fields)

    frame: Dict[str, Any] = {
        "schema_version": "1.1",
        "type": "sim_state",
        "machine_id": manifest.machine_id,
        "world_up": manifest.world_up,
        "label": label,
        "axes": {k: float(v) for k, v in axes.items()},
        "spindle_on": False,
        "has_fatal_crash": bool(collision_report.has_fatal_crash),
        "events": events,
        "clearances": clearances,
        "probe_latch": None,
        "total_frames": int(total_frames),
        "frame_index": int(frame_index),
        "link_matrices": link_matrices,
        "cycle_phase": cycle_phase,
        "pressbrake_state": pressbrake_state,
        "workpiece_deform": workpiece_deform,
        "stock_removed_volume_mm3": 0.0,
        "stock_mesh_version": int(mesh_version),
    }
    if kin_state.link_scales:
        frame["link_scales"] = {
            lid: [float(sx), float(sy), float(sz)]
            for lid, (sx, sy, sz) in kin_state.link_scales.items()
        }
    return frame


# ---------------------------------------------------------------------------
# PressbrakeTelemetryDriver (Live 25-60 Hz Telemetry + 8-Phase Cycle)
# ---------------------------------------------------------------------------


def _default_sample_program() -> PressbrakeProgramRequest:
    return PressbrakeProgramRequest(
        part=PartProgramDto(
            partId="P-BOX-01",
            name="TRAY-S235-3MM",
            materialId="MAT-S235",
            thicknessMm=3.0,
            punchId="BIU-013",
            dieId="OZU-013",
            bends=[
                BendStepDto(
                    bendIndex=1,
                    targetAngleDeg=90.0,
                    bendLengthMm=1600.0,
                    backgaugeXMm=100.0,
                    backgaugeRMm=20.0,
                    fingerZ1Mm=550.0,
                    fingerZ2Mm=1950.0,
                    openingMm=80.0,
                    speedMmPerSec=10.0,
                    dwellMs=250.0,
                    calculation=BendCalculationDto(
                        status="CalculatedSim",
                        unloadedAngleDeg=90.0,
                        penetrationDepthMm=5.42,
                        targetYLeftMm=144.58,
                        targetYRightMm=144.58,
                        crowningMm=0.12,
                    ),
                )
            ],
        ),
        punch=PunchDto(
            punchId="BIU-013",
            heightMm=120.0,
            radiusMm=1.0,
            angleDeg=86.0,
            maxLoadTonPerMeter=100.0,
        ),
        die=DieDto(
            dieId="OZU-013",
            vOpeningMm=24.0,
            heightMm=60.0,
            radiusMm=2.5,
            angleDeg=86.0,
            maxLoadTonPerMeter=100.0,
        ),
        drive=MachineDriveConfigDto(),
        calibration=MachineCalibrationLimitsDto(),
    )


class PressbrakeTelemetryDriver:
    """Thread-safe 7-Axis Pressbrake Digital Twin driver for Live Telemetry & 8-Phase Cycle."""

    def __init__(
        self,
        manifest: MachineManifest,
        *,
        solids: Optional[Mapping[str, LinkSolid]] = None,
        base_dir: Optional[Union[str, Path]] = None,
        initial_program: Optional[PressbrakeProgramRequest] = None,
    ) -> None:
        self._lock = threading.Lock()
        self.base_dir = Path(base_dir) if base_dir is not None else None
        self.manifest = manifest
        self.solids: Dict[str, LinkSolid] = (
            dict(solids)
            if solids is not None
            else {link.id: build_link_solid(link, base_dir=self.base_dir) for link in manifest.links}
        )
        self.solver = KinematicTreeSolver(self.manifest)
        self.collision = CollisionEngine(self.manifest, self.solids)
        self.plugin = PressbrakeBendingPlugin()

        self.program: PressbrakeProgramRequest = _default_sample_program()
        self.cycle_frames: List[PressbrakeCycleFrame] = []
        self.pinch_y_mm: float = self._extract_manifest_pinch_y(manifest)
        self.last_sequence: int = 0
        self.telemetry_frame_count: int = 0
        self._last_peak_bend_angle_deg: float = 180.0

        # Auto-load sample_program.json if present and no explicit initial_program passed
        prog_to_load = initial_program
        if prog_to_load is None and self.base_dir is not None:
            sample_file = self.base_dir / "sample_program.json"
            if sample_file.is_file():
                prog_to_load = PressbrakeProgramRequest.model_validate(
                    json.loads(sample_file.read_text(encoding="utf-8"))
                )
        self.configure_program(prog_to_load or self.program)

    @staticmethod
    def _extract_manifest_pinch_y(manifest: MachineManifest) -> float:
        for joint in manifest.joints:
            if joint.type == "dual_gantry_coupled" and joint.dual_gantry is not None:
                if joint.dual_gantry.pinch_y_mm is not None:
                    return float(joint.dual_gantry.pinch_y_mm)
        return DEFAULT_PINCH_Y_MM

    def configure_program(
        self,
        program_req: Union[PressbrakeProgramRequest, Mapping[str, Any]],
    ) -> Dict[str, Any]:
        """Validate Pressbrake program DTOs, rebuild E22 blank & 8-phase cycle, and return summary."""
        req = (
            program_req
            if isinstance(program_req, PressbrakeProgramRequest)
            else PressbrakeProgramRequest.model_validate(program_req)
        )
        with self._lock:
            self.program = req
            drive = req.drive or MachineDriveConfigDto()
            calib = req.calibration or MachineCalibrationLimitsDto()

            # Sync feature-flagged hardware options (LinearScale, AOPD) onto manifest & CollisionEngine
            manifest_data = self.manifest.model_dump()
            manifest_data.setdefault("runtime_options", {})
            manifest_data["runtime_options"]["y_feedback_mode"] = drive.yFeedbackMode
            manifest_data["runtime_options"]["aopd_laser_guard_installed"] = bool(
                drive.aopdLaserGuardInstalled
            )
            self.manifest = MachineManifest.model_validate(manifest_data)
            self.solver = KinematicTreeSolver(self.manifest)
            self.collision = CollisionEngine(self.manifest, self.solids)

            step0 = req.part.bends[0]
            if (
                step0.calculation is not None
                and step0.calculation.targetYLeftMm is not None
                and step0.calculation.penetrationDepthMm is not None
            ):
                self.pinch_y_mm = float(step0.calculation.targetYLeftMm) + float(
                    step0.calculation.penetrationDepthMm
                )
            else:
                self.pinch_y_mm = self._extract_manifest_pinch_y(self.manifest)

            self.plugin.initialize_workpiece(
                {
                    "thickness_mm": float(req.part.thicknessMm),
                    "bend_length_mm": float(step0.bendLengthMm),
                    "front_flange_mm": max(120.0, float(step0.backgaugeXMm) * 2.0),
                    "rear_flange_mm": float(step0.backgaugeXMm),
                    "v_opening_mm": float(req.die.vOpeningMm),
                }
            )
            self._last_peak_bend_angle_deg = 180.0

            self.cycle_frames = generate_8phase_cycle(
                part=req.part,
                punch=req.punch,
                die=req.die,
                drive=drive,
                calibration=calib,
                pinch_y_mm=self.pinch_y_mm,
            )

            phases_ordered: List[str] = []
            for cf in self.cycle_frames:
                if cf.cycle_phase not in phases_ordered:
                    phases_ordered.append(cf.cycle_phase)

            max_pen = max((cf.penetration_depth_mm for cf in self.cycle_frames), default=0.0)
            est_s = self.cycle_frames[-1].time_s if self.cycle_frames else 0.0

            return {
                "machine_id": self.manifest.machine_id,
                "part_id": req.part.partId,
                "part_name": req.part.name,
                "total_frames": len(self.cycle_frames),
                "phases": phases_ordered,
                "estimated_cycle_s": round(float(est_s), 4),
                "max_penetration_mm": round(float(max_pen), 4),
            }

    def evaluate_cycle_frame(
        self,
        frame_index: int,
    ) -> Tuple[Dict[str, Any], bool]:
        """Evaluate a discrete frame from the active 8-phase cycle; returns `(SimStateFrame, mesh_modified)`."""
        with self._lock:
            if not self.cycle_frames:
                raise IndexError("No pressbrake cycle frames generated")
            idx = max(0, min(len(self.cycle_frames) - 1, int(frame_index)))
            cf = self.cycle_frames[idx]

            modified = self.plugin.set_bend_state(
                penetration_depth_mm=cf.penetration_depth_mm,
                bend_angle_deg=cf.bend_angle_deg,
                punch_tip_y_mm=cf.punch_tip_y_mm,
            )
            kin_state = self.solver.solve(cf.axes, enforce_limits=False)
            calib = self.program.calibration or MachineCalibrationLimitsDto()
            report = evaluate_pressbrake_safety(
                manifest=self.manifest,
                collision_engine=self.collision,
                kin_state=kin_state,
                plugin=self.plugin,
                cycle_phase=cf.cycle_phase,
                punch=self.program.punch,
                die=self.program.die,
                calibration=calib,
            )

            skew_val = (
                float(kin_state.y1_y2_skew_mm)
                if kin_state.y1_y2_skew_mm is not None
                else float(cf.axes["Y2"] - cf.axes["Y1"])
            )
            frame = build_pressbrake_sim_state_frame(
                manifest=self.manifest,
                label=cf.label,
                axes=cf.axes,
                kin_state=kin_state,
                collision_report=report,
                total_frames=len(self.cycle_frames),
                frame_index=idx,
                cycle_phase=cf.cycle_phase,
                pedal=cf.pedal,
                safety_sto_latched=cf.safety_sto_latched,
                y1_y2_skew_mm=skew_val,
                crowning_mm=cf.axes.get("CROWN", 0.0),
                active_fault_codes=list(cf.active_fault_codes),
                workpiece_deform=self.plugin.workpiece_deform,
                mesh_version=self.plugin.mesh_version,
                extra_pressbrake_fields={
                    "controller_y1_mm": round(cf.controller_y1_mm, 4),
                    "controller_y2_mm": round(cf.controller_y2_mm, 4),
                    "ram_velocity_mm_s": round(cf.ram_velocity_mm_s, 3),
                    "force_ton": round(cf.force_ton, 3),
                    "i2t_load_pct": round(cf.i2t_load_pct, 2),
                    "compliance_comp_mm": round(cf.compliance_comp_mm, 4),
                },
            )
            return frame, modified

    def ingest_telemetry(
        self,
        frame_input: Union[TelemetryFrame, Mapping[str, Any]],
        *,
        aopd_obstructed: bool = False,
        extra_obstructions: Optional[Mapping[str, Tuple[LinkSolid, np.ndarray]]] = None,
    ) -> Tuple[Dict[str, Any], Optional[bytes]]:
        """Ingest a live `.NET Pressbrake.Core` `TelemetryFrame` (25-60 Hz) and return `(SimStateFrame, bin_mesh)`."""
        tf = (
            frame_input
            if isinstance(frame_input, TelemetryFrame)
            else TelemetryFrame.model_validate(frame_input)
        )
        with self._lock:
            self.last_sequence = tf.sequence
            self.telemetry_frame_count += 1

            drive = self.program.drive or MachineDriveConfigDto()
            calib = self.program.calibration or MachineCalibrationLimitsDto()
            step0 = self.program.part.bends[0]
            thickness = float(self.program.part.thicknessMm)
            v_opening = float(self.program.die.vOpeningMm)
            d_max = (
                float(step0.calculation.penetrationDepthMm)
                if (step0.calculation and step0.calculation.penetrationDepthMm)
                else 5.42
            )
            unloaded_target = (
                float(step0.calculation.unloadedAngleDeg)
                if (step0.calculation and step0.calculation.unloadedAngleDeg)
                else float(step0.targetAngleDeg)
            )
            loaded_target = max(15.0, unloaded_target - DEFAULT_SPRINGBACK_DEG)

            axis_by_id: Dict[str, float] = {
                sample.axisId: float(sample.encoderMm) for sample in tf.axes
            }
            y1_enc = axis_by_id.get("Y1", self.pinch_y_mm + float(step0.openingMm))
            y2_enc = axis_by_id.get("Y2", y1_enc)
            x_enc = axis_by_id.get("X", float(step0.backgaugeXMm))
            r_enc = axis_by_id.get("R", float(step0.backgaugeRMm))
            z1_enc = axis_by_id.get("Z1", float(step0.fingerZ1Mm))
            z2_enc = axis_by_id.get("Z2", float(step0.fingerZ2Mm))
            crown_enc = axis_by_id.get(
                "CROWN",
                float(step0.calculation.crowningMm)
                if (step0.calculation and step0.calculation.crowningMm is not None)
                else 0.0,
            )

            # Determine signed skew (Y2 - Y1)
            skew_signed = y2_enc - y1_enc
            if abs(skew_signed) < 1e-9 and abs(tf.y1Y2SkewMm) > 1e-9:
                skew_signed = float(tf.y1Y2SkewMm)

            y_enc_center = 0.5 * (y1_enc + y2_enc)

            # Convert controller datum -> penetration depth d & bend angle alpha(t)
            raw_d = max(0.0, self.pinch_y_mm - y_enc_center)
            compliance_mm = 0.0
            if raw_d > 0.0 and drive.yFeedbackMode == "WithoutLinearScaleServoOaOb":
                force_est = estimate_bending_force_ton(
                    thickness,
                    float(step0.bendLengthMm),
                    v_opening,
                    max_machine_tonnage_ton=calib.maxMachineTonnageTon,
                )
                load_frac = min(1.0, raw_d / max(0.5, d_max))
                compliance_mm = compute_no_scale_compliance_mm(
                    force_est * load_frac,
                    calib.noScaleComplianceMmPerTon,
                    calib.maxCompensationCapMm,
                    drive.yFeedbackMode,
                )
            d_eff = max(0.0, raw_d - compliance_mm)

            if tf.cyclePhase in ("Idle", "Preparing", "Positioning", "Homing"):
                self._last_peak_bend_angle_deg = 180.0
                alpha_curr = 180.0
                d_sheet = 0.0
            elif d_eff > 0.0:
                alpha_curr = compute_bend_angle_from_penetration(d_eff, d_max, loaded_target)
                self._last_peak_bend_angle_deg = min(self._last_peak_bend_angle_deg, alpha_curr)
                d_sheet = d_eff
            elif tf.cyclePhase in ("Decompression", "Returning", "Completed"):
                # Sheet retains permanent unloaded bend angle after punch lifts
                alpha_curr = (
                    unloaded_target
                    if self._last_peak_bend_angle_deg < 179.5
                    else 180.0
                )
                d_sheet = 0.0
            else:
                alpha_curr = 180.0
                d_sheet = 0.0

            if d_eff > 0.0:
                y_tip_world = compute_punch_tip_y_mm(thickness, d_eff, alpha_curr)
            else:
                opening_above_sheet = max(0.0, y_enc_center - self.pinch_y_mm)
                y_tip_world = compute_punch_tip_y_mm(
                    thickness, 0.0, 180.0, opening_mm=opening_above_sheet
                )

            world_axes = {
                "Y1": float(y_tip_world - 0.5 * skew_signed),
                "Y2": float(y_tip_world + 0.5 * skew_signed),
                "X": float(x_enc),
                "R": float(r_enc),
                "Z1": float(z1_enc),
                "Z2": float(z2_enc),
                "CROWN": float(crown_enc),
            }

            mesh_modified = self.plugin.set_bend_state(
                penetration_depth_mm=d_sheet,
                bend_angle_deg=alpha_curr,
                punch_tip_y_mm=y_tip_world,
            )
            kin_state = self.solver.solve(world_axes, enforce_limits=False)
            report = evaluate_pressbrake_safety(
                manifest=self.manifest,
                collision_engine=self.collision,
                kin_state=kin_state,
                plugin=self.plugin,
                cycle_phase=tf.cyclePhase,
                punch=self.program.punch,
                die=self.program.die,
                calibration=calib,
                aopd_obstructed=aopd_obstructed,
                extra_obstructions=extra_obstructions,
            )

            # Latch STO & fault codes when EmergencyStop pedal is depressed
            effective_sto = bool(tf.safetyStoLatched or tf.pedal == "EmergencyStop")
            fault_codes = list(tf.activeFaultCodes)
            if tf.pedal == "EmergencyStop":
                if "SAFETY_STO_LATCHED" not in fault_codes:
                    fault_codes.append("SAFETY_STO_LATCHED")
                if "PEDAL_EMERGENCY_STOP" not in fault_codes:
                    fault_codes.append("PEDAL_EMERGENCY_STOP")

            sim_frame = build_pressbrake_sim_state_frame(
                manifest=self.manifest,
                label=f"Telemetry: {tf.cyclePhase} (#{tf.sequence})",
                axes=world_axes,
                kin_state=kin_state,
                collision_report=report,
                total_frames=len(self.cycle_frames),
                frame_index=0,
                cycle_phase=tf.cyclePhase,
                pedal=tf.pedal,
                safety_sto_latched=effective_sto,
                y1_y2_skew_mm=skew_signed,
                crowning_mm=crown_enc,
                active_fault_codes=fault_codes,
                workpiece_deform=self.plugin.workpiece_deform,
                mesh_version=self.plugin.mesh_version,
                extra_pressbrake_fields={
                    "sequence": int(tf.sequence),
                    "source_mono_ms": int(tf.sourceMonoMs),
                    "stopped_evidence": bool(tf.stoppedEvidence),
                    "compliance_comp_mm": round(compliance_mm, 4),
                },
            )
            mesh_bytes = self.plugin.get_mesh_binary() if mesh_modified else None
            return sim_frame, mesh_bytes
