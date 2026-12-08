"""Pressbrake.Contracts v1.3.0 (Backward-Compatible v1.2) DTOs & Shared Twin Driver (M5 + M4-U3).

Implements `M4-U3-shared-sim-studio-architecture.md` §2-§3 & frozen `wire-protocol.v1.1.schema.json`:
- Complete Pydantic v2 camelCase + PascalCase-tolerant DTOs:
  `TelemetryFrame`, `TelemetryAxisSample` (16 canonical slots, nullable coords for UNMAPPED/FAULT/STALE/NOT_INSTALLED),
  `AutomationHandshakeDto`, `Smc606StepRecipeDto`, `MachineDriveConfigDto` (`SingleScrewY | DualScrewY1Y2`),
  `MachineDriveAxisDto`, `MachineCalibrationLimitsDto`, `PartProgramDto`, `BendStepDto`, `PunchDto`, `DieDto`,
  `CyclePhase` (all 14 M5 values + `Faulted`, `Unknown`), `SubPhase` (13 values), `PedalState` (+ `Unknown`).
- `PressbrakeTelemetryDriver`:
  - Shared Digital Twin engine for Mode A (standalone 8/10-phase cycle), Mode B (HIL Modbus TCP),
    and Mode C (RO live telemetry / blackbox `.jsonl` replay).
  - Integrates `SheetMetalPlasticMemory` (Peak Penetration Memory — no rubber-band rebound on
    `Decompression`/`AngleCheckReHit`, no auto-reset on `Idle`/`Positioning`/`Completed`) and
    `WorkpieceHookerController` (Zero-Jump parent transfer syncing visual `E22` & CollisionEngine).
  - Emits exact `SimStateFrame` v1.1 + 9 v1.3 `extra_pressbrake_fields` + `0x01` binary `E22` mesh.
"""

from __future__ import annotations

import json
import math
import threading
from pathlib import Path
from typing import Any, Dict, List, Literal, Mapping, Optional, Sequence, Tuple, Union

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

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
    compute_no_scale_compliance_mm,
    compute_punch_tip_y_mm,
    estimate_bending_force_ton,
    evaluate_pressbrake_safety,
    generate_8phase_cycle,
    generate_10phase_multistep_cycle,
)
from machine_sim.plugins.pressbrake_hooker import WorkpieceHookerController
from machine_sim.plugins.pressbrake_plasticity import SheetMetalPlasticMemory

WORKPIECE_STOCK_ID = "WORKPIECE_STOCK"

CANONICAL_SLOT_IDS: Tuple[str, ...] = (
    "Y1",
    "Y2",
    "X",
    "R",
    "Z1",
    "Z2",
    "CROWN",
    "X2",
    "R2",
    "SF1",
    "SF2",
    "Y3",
    "Y4",
    "AUX1",
    "AUX2",
    "AUX3",
)

SUB_PHASES: Tuple[str, ...] = (
    "None",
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
    "Homing",
    "Jogging",
)

NULLABLE_AXIS_QUALITIES = frozenset({"UNMAPPED", "FAULT", "STALE", "NOT_INSTALLED"})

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
    "Faulted",
    "Unknown",
]

SubPhase = Literal[
    "None",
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
    "Homing",
    "Jogging",
]

TriggerModeDto = Literal[
    "OperatorPedal",
    "RobotAutoCell",
]

RamTopologyDto = Literal["SingleScrewY", "DualScrewY1Y2"]

MotionSourceMode = Literal[
    "SIM_INTERNAL",
    "LIVE_TWIN_RO",
    "HIL_LOOPBACK",
    "REPLAY_JSONL",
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

V13_CYCLE_PHASES: Tuple[str, ...] = EXTENDED_CYCLE_PHASES + ("Faulted", "Unknown")

PedalState = Literal["Released", "ReadyMid", "DownBend", "EmergencyStop", "Unknown"]
TelemetryAxisId = Literal[
    "Y1",
    "Y2",
    "X",
    "R",
    "Z1",
    "Z2",
    "CROWN",
    "X2",
    "R2",
    "SF1",
    "SF2",
    "Y3",
    "Y4",
    "AUX1",
    "AUX2",
    "AUX3",
]
YFeedbackModeDto = Literal["WithLinearScale", "WithoutLinearScaleServoOaOb"]


# ---------------------------------------------------------------------------
# Recursive PascalCase -> camelCase Normalizer (C# ContractJson Parity)
# ---------------------------------------------------------------------------


def _pascal_to_camel_key(key: str) -> str:
    if len(key) > 1 and key[0].isupper() and not key.isupper():
        return key[0].lower() + key[1:]
    return key


def _normalize_keys_to_camel(value: Any) -> Any:
    """Recursively normalize PascalCase JSON keys from C# into canonical camelCase."""
    if isinstance(value, Mapping):
        out: Dict[str, Any] = {}
        for k, v in value.items():
            nk = _pascal_to_camel_key(k) if isinstance(k, str) else k
            out[nk] = _normalize_keys_to_camel(v)
        return out
    if isinstance(value, list):
        return [_normalize_keys_to_camel(item) for item in value]
    return value


class _CamelCasePressbrakeModel(BaseModel):
    """Base Pydantic v2 model transparently accepting camelCase and C# PascalCase keys."""

    model_config = ConfigDict(extra="allow")

    @model_validator(mode="before")
    @classmethod
    def _accept_pascal_case(cls, data: Any) -> Any:
        if isinstance(data, Mapping):
            return _normalize_keys_to_camel(data)
        return data


# ---------------------------------------------------------------------------
# Pressbrake.Contracts v1.3.0 Canonical camelCase Pydantic v2 DTOs
# ---------------------------------------------------------------------------


class AutomationHandshakeDto(_CamelCasePressbrakeModel):
    readyToLoad: bool = False
    partSeatedOnFingers: bool = False
    atPinchPointClamped: bool = False
    atBdcWaitRobotGrip: bool = False
    robotPermitMotion: bool = False


class TelemetryAxisSample(_CamelCasePressbrakeModel):
    axisId: TelemetryAxisId
    commandMm: Optional[float] = None
    encoderMm: Optional[float] = None
    quality: str

    @model_validator(mode="after")
    def _validate_nullable_coordinates(self) -> "TelemetryAxisSample":
        q_norm = self.quality.strip().upper()
        for field_name, val in (("commandMm", self.commandMm), ("encoderMm", self.encoderMm)):
            if val is None:
                if q_norm not in NULLABLE_AXIS_QUALITIES:
                    raise ValueError(
                        f"Axis '{self.axisId}' cannot have {field_name}=None with quality='{self.quality}' "
                        f"(nullable only for {sorted(NULLABLE_AXIS_QUALITIES)})"
                    )
            else:
                if not math.isfinite(float(val)):
                    raise ValueError(f"Axis '{self.axisId}' {field_name} must be finite, got {val!r}")
        return self


class TelemetryFrame(_CamelCasePressbrakeModel):
    bootCounter: int = Field(ge=0)
    sequence: int = Field(ge=0)
    sourceMonoMs: int = Field(ge=0)
    receiveMonoMs: Optional[int] = Field(default=None, ge=0)
    clockQuality: str
    cyclePhase: CyclePhase
    subPhase: Optional[SubPhase] = None
    triggerMode: Optional[TriggerModeDto] = None
    stoppedEvidence: bool
    pedal: Optional[PedalState] = None
    safetyStoLatched: bool
    y1Y2SkewMm: Optional[float] = None
    automationHandshake: Optional[AutomationHandshakeDto] = None
    activeFaultCodes: List[str] = Field(default_factory=list)
    axes: List[TelemetryAxisSample] = Field(min_length=1, max_length=16)

    @field_validator("activeFaultCodes", mode="before")
    @classmethod
    def _coerce_null_fault_codes(cls, v: Any) -> Any:
        return [] if v is None else v

    @field_validator("y1Y2SkewMm")
    @classmethod
    def _validate_skew_finite(cls, v: Optional[float]) -> Optional[float]:
        if v is not None and not math.isfinite(float(v)):
            raise ValueError(f"y1Y2SkewMm must be finite, got {v!r}")
        return v


class Smc606StepRecipeDto(_CamelCasePressbrakeModel):
    """Exact parity with `Smc606StepRecipeDtos.cs` for Mode A & Mode B HIL."""

    recipeSeqId: int = Field(default=1, ge=1)
    expectedCrc32: int = Field(default=0, ge=0)
    triggerMode: TriggerModeDto = "OperatorPedal"
    muteYUm: int = 154_000
    pinchPointYUm: int = 150_000
    pinchPauseEnable: bool = False
    backgaugeRetractXUm: int = 0
    pressSpeedUmS: int = 10_000
    dwellMs: int = 200
    decompDistUm: int = 600
    decompSpeedUmS: int = 4_000
    returnYUm: int = 230_000
    torqueLimitPermille: int = 1000
    sheetThicknessUm: int = 3_000
    dieVOpeningUm: int = 24_000
    slotTargetPosUm: List[int] = Field(default_factory=lambda: [0] * 16, min_length=1, max_length=16)
    angleCheckReHitEnable: bool = False
    sheetFollowerEnable: bool = False
    flipPart: bool = False


class MachineDriveAxisDto(_CamelCasePressbrakeModel):
    axisId: str
    enabled: bool = True
    channel: str = "CH0"
    motorPulsesPerRev: int = Field(default=10000, ge=1)
    gearboxNum: float = Field(default=5.0, gt=0.0)
    gearboxDenom: float = Field(default=1.0, gt=0.0)
    pulleyTeethMotor: float = Field(default=24.0, gt=0.0)
    pulleyTeethScrew: float = Field(default=48.0, gt=0.0)
    screwLeadUm: float = Field(default=16000.0, gt=0.0)
    invertPulseDir: bool = False


class MachineDriveConfigDto(_CamelCasePressbrakeModel):
    schemaId: Literal["MACHINE_DRIVE/1"] = "MACHINE_DRIVE/1"
    revision: int = Field(default=1, ge=1)
    ramTopology: RamTopologyDto = "DualScrewY1Y2"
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


class MachineCalibrationLimitsDto(_CamelCasePressbrakeModel):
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


class BendCalculationDto(_CamelCasePressbrakeModel):
    status: Optional[str] = "CalculatedSim"
    unloadedAngleDeg: Optional[float] = None
    penetrationDepthMm: Optional[float] = None
    targetYLeftMm: Optional[float] = None
    targetYRightMm: Optional[float] = None
    crowningMm: Optional[float] = None


class BendStepDto(_CamelCasePressbrakeModel):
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
    backgaugeRetractXMm: float = 0.0
    pinchPauseEnable: bool = False
    angleCheckReHitEnable: bool = False
    sheetFollowerEnable: bool = False
    triggerMode: TriggerModeDto = "OperatorPedal"
    flipPart: bool = False
    backgaugeX2Mm: Optional[float] = None
    backgaugeR2Mm: Optional[float] = None
    calculation: Optional[BendCalculationDto] = None

    @field_validator("y1IndepCorrMm", "y2IndepCorrMm", "backgaugeRetractXMm", mode="before")
    @classmethod
    def _coerce_null_corr(cls, v: Any) -> Any:
        return 0.0 if v is None else v


class PartProgramDto(_CamelCasePressbrakeModel):
    partId: str
    name: str
    materialId: str
    thicknessMm: float = Field(gt=0.0)
    punchId: str
    dieId: str
    bends: List[BendStepDto] = Field(min_length=1)


class PunchDto(_CamelCasePressbrakeModel):
    punchId: str
    heightMm: float = Field(gt=0.0)
    radiusMm: float = Field(ge=0.0)
    angleDeg: float = Field(gt=0.0)
    maxLoadTonPerMeter: Optional[float] = Field(default=None, gt=0.0)


class DieDto(_CamelCasePressbrakeModel):
    dieId: str
    vOpeningMm: float = Field(gt=0.0)
    heightMm: float = Field(gt=0.0)
    radiusMm: float = Field(ge=0.0)
    angleDeg: float = Field(gt=0.0)
    maxLoadTonPerMeter: Optional[float] = Field(default=None, gt=0.0)


class PressbrakeProgramRequest(_CamelCasePressbrakeModel):
    """Canonical payload for `POST /api/machines/{machine_id}/program` & `sample_program.json`."""

    part: PartProgramDto
    punch: PunchDto
    die: DieDto
    drive: Optional[MachineDriveConfigDto] = None
    calibration: Optional[MachineCalibrationLimitsDto] = None
    stepRecipes: Optional[List[Smc606StepRecipeDto]] = None
    use10Phase: bool = False


# ---------------------------------------------------------------------------
# SimStateFrame v1.1 Builder for Pressbrake (v1.3.0 Extended Fields)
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
    sheet_world_pose: Optional[np.ndarray] = None,
    extra_pressbrake_fields: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Assemble an exact `wire-protocol.v1.1.schema.json` compliant `SimStateFrame`."""
    link_matrices: Dict[str, List[float]] = {
        lid: matrix_to_column_major_list(mat)
        for lid, mat in kin_state.link_poses.items()
    }
    if sheet_world_pose is not None:
        wp_mat = matrix_to_column_major_list(sheet_world_pose)
        link_matrices[WORKPIECE_STOCK_ID] = wp_mat
        link_matrices[SHEET_BODY_ID] = wp_mat
    elif "workpiece" in kin_state.mount_poses:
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
# PressbrakeTelemetryDriver (Mode A / Mode B HIL / Mode C Replay & Live Twin)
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
    """Thread-safe Pressbrake Digital Twin driver for Mode A, Mode B HIL & Mode C Live/Replay."""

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
        self.plastic_memory = SheetMetalPlasticMemory()

        home_state = self.solver.solve(enforce_limits=False)
        t_die = home_state.mount_poses.get("workpiece", np.eye(4, dtype=np.float64))
        self.hooker = WorkpieceHookerController(initial_world_pose=t_die)

        self.program: PressbrakeProgramRequest = _default_sample_program()
        self.cycle_frames: List[PressbrakeCycleFrame] = []
        self._frame_chains: List[Tuple[List[Dict[str, Any]], List[Dict[str, Any]], List[Dict[str, Any]]]] = []
        self.pinch_y_mm: float = self._extract_manifest_pinch_y(manifest)
        self.last_sequence: int = 0
        self.telemetry_frame_count: int = 0
        self.motion_source_mode: str = "SIM_INTERNAL"
        self._last_peak_bend_angle_deg: float = 180.0
        self._cycle_committed_override: Optional[List[Dict[str, Any]]] = None
        self.ghost_upper_tool: bool = False
        self.crease_highlight: bool = False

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

    def _current_step(self) -> BendStepDto:
        bends = self.program.part.bends
        active_idx = self.plastic_memory.active.bend_index
        for step in bends:
            if step.bendIndex == active_idx:
                return step
        return bends[min(max(0, active_idx - 1), len(bends) - 1)]

    def _step_params(self, step: BendStepDto) -> Tuple[float, float, float]:
        calib = self.program.calibration or MachineCalibrationLimitsDto()
        d_max = (
            float(step.calculation.penetrationDepthMm)
            if (step.calculation and step.calculation.penetrationDepthMm)
            else 5.42
        )
        unloaded_target = (
            float(step.calculation.unloadedAngleDeg)
            if (step.calculation and step.calculation.unloadedAngleDeg)
            else float(step.targetAngleDeg)
        )
        decomp_dist = float(calib.decompressionDistanceMm)
        return d_max, unloaded_target, decomp_dist

    def reset_workpiece(self) -> Dict[str, Any]:
        """Explicitly reset sheet plastic memory & E22 geometry to flat unbent blank (180 deg)."""
        with self._lock:
            step0 = self.program.part.bends[0]
            d_max, unloaded_target, decomp_dist = self._step_params(step0)
            self.plastic_memory.reset(
                bend_index=step0.bendIndex,
                d_max_mm=d_max,
                target_unloaded_angle_deg=unloaded_target,
            )
            self.plastic_memory.active.decomp_dist_mm = decomp_dist
            self._last_peak_bend_angle_deg = 180.0
            self._cycle_committed_override = None
            self.plugin.initialize_workpiece(
                {
                    "thickness_mm": float(self.program.part.thicknessMm),
                    "bend_length_mm": float(step0.bendLengthMm),
                    "front_flange_mm": max(120.0, float(step0.backgaugeXMm) * 2.0),
                    "rear_flange_mm": float(step0.backgaugeXMm),
                    "v_opening_mm": float(self.program.die.vOpeningMm),
                }
            )
            home_state = self.solver.solve(enforce_limits=False)
            t_die = home_state.mount_poses.get("workpiece", np.eye(4, dtype=np.float64))
            self.hooker.reset_to_die_shoulder(t_die)
            return {
                "ok": True,
                "bend_angle_deg": float(self.plugin.bend_angle_deg),
                "active_bend_index": self.plastic_memory.active.bend_index,
                "committed_bends": [],
                "mesh_version": self.plugin.mesh_version,
            }

    def commit_step(
        self,
        bend_index: int,
        *,
        side: str = "rear",
        flip_part: bool = False,
        next_rear_flange_mm: Optional[float] = None,
        next_front_flange_mm: Optional[float] = None,
        direction: str = "up",
    ) -> Dict[str, Any]:
        """Commit active bend into multi-step chains and advance active hinge for `bend_index`."""
        with self._lock:
            step = self._current_step()
            flange_len = float(step.backgaugeXMm) if side == "rear" else float(self.plugin.front_flange_mm)
            # Determine next step index (if caller passes bend_index explicitly, honor it)
            next_idx = int(bend_index)
            if next_idx == self.plastic_memory.active.bend_index:
                # Commit current bend and remain/advance cleanly
                seg = self.plastic_memory.commit_active_bend(
                    side=side,
                    flange_length_mm=flange_len,
                    direction=direction,
                    flip_part=flip_part,
                    next_bend_index=next_idx,
                )
            else:
                seg = self.plastic_memory.commit_active_bend(
                    side=side,
                    flange_length_mm=flange_len,
                    direction=direction,
                    flip_part=flip_part,
                    next_bend_index=next_idx,
                )
            self.plugin.apply_committed_chains(
                front_chain=self.plastic_memory.front_chain,
                rear_chain=self.plastic_memory.rear_chain,
                front_flange_mm=next_front_flange_mm,
                rear_flange_mm=next_rear_flange_mm,
            )
            return {
                "ok": True,
                "committed": seg.to_dict(),
                "active_bend_index": self.plastic_memory.active.bend_index,
                "committed_bends": [cb.to_dict() for cb in self.plastic_memory.committed_bends],
                "bend_angle_deg": float(self.plugin.bend_angle_deg),
                "mesh_version": self.plugin.mesh_version,
            }

    def update_tooling_solids(
        self,
        *,
        upper_punch_solid: Optional[LinkSolid] = None,
        lower_die_solid: Optional[LinkSolid] = None,
    ) -> None:
        """Hot-swap `E14_upper_punch` and/or `E16_lower_vdie` LinkSolids on CollisionEngine."""
        with self._lock:
            if upper_punch_solid is not None:
                self.solids["E14_upper_punch"] = upper_punch_solid
            if lower_die_solid is not None:
                self.solids["E16_lower_vdie"] = lower_die_solid
            self.collision = CollisionEngine(self.manifest, self.solids)

    def configure_program(
        self,
        program_req: Union[PressbrakeProgramRequest, Mapping[str, Any]],
        *,
        use_10phase: bool = False,
        step_recipes: Optional[Sequence[Any]] = None,
    ) -> Dict[str, Any]:
        """Validate Pressbrake program DTOs, reset plastic memory & E22 blank, and generate cycle."""
        req = (
            program_req
            if isinstance(program_req, PressbrakeProgramRequest)
            else PressbrakeProgramRequest.model_validate(program_req)
        )
        with self._lock:
            self.program = req
            drive = req.drive or MachineDriveConfigDto()
            calib = req.calibration or MachineCalibrationLimitsDto()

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

            d_max, unloaded_target, decomp_dist = self._step_params(step0)
            self.plastic_memory.reset(
                bend_index=step0.bendIndex,
                d_max_mm=d_max,
                target_unloaded_angle_deg=unloaded_target,
            )
            self.plastic_memory.active.decomp_dist_mm = decomp_dist
            self._last_peak_bend_angle_deg = 180.0
            self._cycle_committed_override = None

            self.plugin.initialize_workpiece(
                {
                    "thickness_mm": float(req.part.thicknessMm),
                    "bend_length_mm": float(step0.bendLengthMm),
                    "front_flange_mm": max(120.0, float(step0.backgaugeXMm) * 2.0),
                    "rear_flange_mm": float(step0.backgaugeXMm),
                    "v_opening_mm": float(req.die.vOpeningMm),
                }
            )
            home_state = self.solver.solve(enforce_limits=False)
            self.hooker.reset_to_die_shoulder(
                home_state.mount_poses.get("workpiece", np.eye(4, dtype=np.float64))
            )

            effective_recipes = step_recipes if step_recipes is not None else req.stepRecipes
            if use_10phase or req.use10Phase or effective_recipes:
                self.cycle_frames = generate_10phase_multistep_cycle(
                    part=req.part if not effective_recipes else None,
                    punch=req.punch,
                    die=req.die,
                    drive=drive,
                    calibration=calib,
                    step_recipes=effective_recipes,
                    pinch_y_mm=self.pinch_y_mm,
                )
            else:
                self.cycle_frames = generate_8phase_cycle(
                    part=req.part,
                    punch=req.punch,
                    die=req.die,
                    drive=drive,
                    calibration=calib,
                    pinch_y_mm=self.pinch_y_mm,
                )

            # Precompute per-frame committed flange chains for multi-step playback & timeline scrub
            self._frame_chains = []
            self._cycle_committed_override = None
            sim_mem = SheetMetalPlasticMemory()
            for cf in self.cycle_frames:
                pre_front = [dict(s) for s in sim_mem.front_chain]
                pre_rear = [dict(s) for s in sim_mem.rear_chain]
                if cf.commit_bend_after_frame:
                    sim_mem.active.bend_index = int(cf.bend_index)
                    sim_mem.active.d_peak_mm = max(1.0, float(cf.penetration_depth_mm))
                    sim_mem.active.alpha_unloaded_deg = float(cf.bend_angle_deg)
                    flange_len = max(20.0, float(cf.axes.get("X", step0.backgaugeXMm)))
                    sim_mem.commit_active_bend(
                        side="rear",
                        flange_length_mm=flange_len,
                        direction="up",
                        flip_part=bool(cf.flip_part_after_commit),
                        next_bend_index=int(cf.bend_index) + 1,
                    )
                post_committed = [cb.to_dict() for cb in sim_mem.committed_bends]
                self._frame_chains.append((pre_front, pre_rear, post_committed))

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
        """Evaluate a discrete frame from the active cycle; returns `(SimStateFrame, mesh_modified)`."""
        with self._lock:
            if not self.cycle_frames:
                raise IndexError("No pressbrake cycle frames generated")
            idx = max(0, min(len(self.cycle_frames) - 1, int(frame_index)))
            cf = self.cycle_frames[idx]

            # Apply multi-step committed flange chains for this frame index (supports forward/backward scrub!)
            chain_modified = False
            committed_bends_at_frame: List[Dict[str, Any]] = [
                cb.to_dict() for cb in self.plastic_memory.committed_bends
            ]
            if idx < len(self._frame_chains):
                f_chain, r_chain, c_bends = self._frame_chains[idx]
                committed_bends_at_frame = list(c_bends)
                self._cycle_committed_override = list(c_bends)
                self.plastic_memory.active.bend_index = int(cf.bend_index)
                if f_chain != self.plugin.front_chain or r_chain != self.plugin.rear_chain:
                    self.plugin.apply_committed_chains(
                        front_chain=f_chain,
                        rear_chain=r_chain,
                    )
                    chain_modified = True

            modified = (
                self.plugin.set_bend_state(
                    penetration_depth_mm=cf.penetration_depth_mm,
                    bend_angle_deg=cf.bend_angle_deg,
                    punch_tip_y_mm=cf.punch_tip_y_mm,
                )
                or chain_modified
            )
            kin_state = self.solver.solve(cf.axes, enforce_limits=False)
            t_die = kin_state.mount_poses.get("workpiece", np.eye(4, dtype=np.float64))
            t_sheet = self.hooker.sync_for_sub_phase(
                sub_phase=cf.sub_phase,
                kin_link_poses=kin_state.link_poses,
                t_world_die_mount=t_die,
                sf_enabled=("SF1" in cf.axes or "SF2" in cf.axes),
                automation_handshake=cf.automation_handshake,
            )
            sf_map = (
                {"SF1": cf.sf1_angle_deg, "SF2": cf.sf2_angle_deg}
                if ("SF1" in cf.axes or "SF2" in cf.axes)
                else None
            )
            calib = self.program.calibration or MachineCalibrationLimitsDto()
            t_work_override = (
                t_sheet if not np.allclose(t_sheet, t_die, atol=1e-7) else None
            )
            report = evaluate_pressbrake_safety(
                manifest=self.manifest,
                collision_engine=self.collision,
                kin_state=kin_state,
                plugin=self.plugin,
                cycle_phase=cf.cycle_phase,
                sub_phase=cf.sub_phase if cf.sub_phase != "None" else None,
                punch=self.program.punch,
                die=self.program.die,
                calibration=calib,
                t_work_override=t_work_override,
                sf_angles_deg=sf_map,
            )

            skew_val = (
                float(kin_state.y1_y2_skew_mm)
                if kin_state.y1_y2_skew_mm is not None
                else float(cf.axes.get("Y2", cf.axes["Y1"]) - cf.axes["Y1"])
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
                sheet_world_pose=t_sheet,
                extra_pressbrake_fields={
                    "controller_y1_mm": round(cf.controller_y1_mm, 4),
                    "controller_y2_mm": round(cf.controller_y2_mm, 4),
                    "ram_velocity_mm_s": round(cf.ram_velocity_mm_s, 3),
                    "force_ton": round(cf.force_ton, 3),
                    "i2t_load_pct": round(cf.i2t_load_pct, 2),
                    "compliance_comp_mm": round(cf.compliance_comp_mm, 4),
                    "sub_phase": cf.sub_phase,
                    "trigger_mode": cf.trigger_mode,
                    "automation_handshake": cf.automation_handshake,
                    "sf1_angle_deg": round(cf.sf1_angle_deg, 3),
                    "sf2_angle_deg": round(cf.sf2_angle_deg, 3),
                    "active_bend_index": int(cf.bend_index),
                    "committed_bends": committed_bends_at_frame,
                    "hooker_mode": self.hooker.mode,
                    "motion_source_mode": self.motion_source_mode,
                    "ghost_upper_tool": bool(self.ghost_upper_tool),
                    "crease_highlight": bool(self.crease_highlight),
                    "active_crease_hex": "#FF6D00",
                    "completed_crease_hex": "#00BFA5",
                },
            )
            return frame, modified

    def ingest_telemetry(
        self,
        frame_input: Union[TelemetryFrame, Mapping[str, Any]],
        *,
        aopd_obstructed: bool = False,
        extra_obstructions: Optional[Mapping[str, Tuple[LinkSolid, np.ndarray]]] = None,
        motion_source_mode: Optional[str] = None,
    ) -> Tuple[Dict[str, Any], Optional[bytes]]:
        """Ingest a v1.2/v1.3 `TelemetryFrame` (camelCase or PascalCase) and return `(SimStateFrame, bin_mesh)`."""
        tf = (
            frame_input
            if isinstance(frame_input, TelemetryFrame)
            else TelemetryFrame.model_validate(frame_input)
        )
        with self._lock:
            self.last_sequence = tf.sequence
            self.telemetry_frame_count += 1
            if motion_source_mode is not None:
                self.motion_source_mode = str(motion_source_mode)

            drive = self.program.drive or MachineDriveConfigDto()
            calib = self.program.calibration or MachineCalibrationLimitsDto()
            step0 = self._current_step()
            thickness = float(self.program.part.thicknessMm)
            v_opening = float(self.program.die.vOpeningMm)
            d_max, unloaded_target, decomp_dist = self._step_params(step0)
            self.plastic_memory.configure_step(
                bend_index=step0.bendIndex,
                d_max_mm=d_max,
                target_unloaded_angle_deg=unloaded_target,
                springback_deg=DEFAULT_SPRINGBACK_DEG,
                decomp_dist_mm=decomp_dist,
                preserve_peak=True,
            )

            # Skip UNMAPPED / FAULT / STALE / NOT_INSTALLED or None/non-finite axis coordinates!
            valid_axes: Dict[str, float] = {}
            explicitly_invalid: set[str] = set()
            for sample in tf.axes:
                q_upper = sample.quality.strip().upper()
                if (
                    sample.encoderMm is None
                    or q_upper in NULLABLE_AXIS_QUALITIES
                    or not math.isfinite(float(sample.encoderMm))
                ):
                    explicitly_invalid.add(sample.axisId)
                    continue
                valid_axes[sample.axisId] = float(sample.encoderMm)

            y1_enc = valid_axes.get("Y1", self.pinch_y_mm + float(step0.openingMm))
            y2_enc = valid_axes.get("Y2", y1_enc)
            x_enc = valid_axes.get("X", float(step0.backgaugeXMm))
            r_enc = valid_axes.get("R", float(step0.backgaugeRMm))
            z1_enc = valid_axes.get("Z1", float(step0.fingerZ1Mm))
            z2_enc = valid_axes.get("Z2", float(step0.fingerZ2Mm))
            crown_enc = valid_axes.get(
                "CROWN",
                float(step0.calculation.crowningMm)
                if (step0.calculation and step0.calculation.crowningMm is not None)
                else 0.0,
            )

            tf_skew = float(tf.y1Y2SkewMm) if tf.y1Y2SkewMm is not None else 0.0
            skew_signed = y2_enc - y1_enc
            if abs(skew_signed) < 1e-9 and abs(tf_skew) > 1e-9:
                skew_signed = tf_skew

            y_enc_center = 0.5 * (y1_enc + y2_enc)

            # Controller datum -> effective penetration d_eff -> Peak Penetration Memory!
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

            # Plastic Memory Invariant: NEVER auto-reset on Idle/Positioning/Completed!
            alpha_curr, d_sheet = self.plastic_memory.update(d_eff)
            self._last_peak_bend_angle_deg = self.plastic_memory.active.alpha_loaded_min_deg

            if d_eff > 0.0:
                y_tip_world = compute_punch_tip_y_mm(thickness, d_eff, alpha_curr)
            else:
                opening_above_sheet = max(0.0, y_enc_center - self.pinch_y_mm)
                y_tip_world = compute_punch_tip_y_mm(
                    thickness, 0.0, 180.0, opening_mm=opening_above_sheet
                )

            manifest_axes = set(self.manifest.axis_mapping.keys())
            world_axes: Dict[str, float] = {}
            if "Y1" not in explicitly_invalid:
                world_axes["Y1"] = float(y_tip_world - 0.5 * skew_signed)
            if "Y2" in manifest_axes and "Y2" not in explicitly_invalid:
                world_axes["Y2"] = float(y_tip_world + 0.5 * skew_signed)
            if "X" in manifest_axes and "X" not in explicitly_invalid:
                world_axes["X"] = float(x_enc)
            if "R" in manifest_axes and "R" not in explicitly_invalid:
                world_axes["R"] = float(r_enc)
            if "Z1" in manifest_axes and "Z1" not in explicitly_invalid:
                world_axes["Z1"] = float(z1_enc)
            if "Z2" in manifest_axes and "Z2" not in explicitly_invalid:
                world_axes["Z2"] = float(z2_enc)
            if "CROWN" in manifest_axes and "CROWN" not in explicitly_invalid:
                world_axes["CROWN"] = float(crown_enc)

            # Extended canonical axes (X2, R2, SF1, SF2, Y3, Y4, AUX1..3) ONLY when valid!
            for ext_ax in ("X2", "R2", "SF1", "SF2", "Y3", "Y4", "AUX1", "AUX2", "AUX3"):
                if ext_ax in valid_axes and ext_ax not in explicitly_invalid:
                    world_axes[ext_ax] = float(valid_axes[ext_ax])

            mesh_modified = self.plugin.set_bend_state(
                penetration_depth_mm=d_sheet,
                bend_angle_deg=alpha_curr,
                punch_tip_y_mm=y_tip_world,
            )
            kin_state = self.solver.solve(world_axes, enforce_limits=False)

            t_die = kin_state.mount_poses.get("workpiece", np.eye(4, dtype=np.float64))
            sf1_val = valid_axes.get("SF1")
            sf2_val = valid_axes.get("SF2")
            hs_dict = (
                tf.automationHandshake.model_dump()
                if tf.automationHandshake is not None
                else None
            )
            t_sheet = self.hooker.sync_for_sub_phase(
                sub_phase=tf.subPhase,
                kin_link_poses=kin_state.link_poses,
                t_world_die_mount=t_die,
                sf_enabled=(sf1_val is not None or sf2_val is not None),
                automation_handshake=hs_dict,
            )

            sf_angles_arg: Optional[Dict[str, Optional[float]]] = None
            if sf1_val is not None or sf2_val is not None:
                sf_angles_arg = {"SF1": sf1_val, "SF2": sf2_val}

            t_work_override = (
                t_sheet if not np.allclose(t_sheet, t_die, atol=1e-7) else None
            )
            report = evaluate_pressbrake_safety(
                manifest=self.manifest,
                collision_engine=self.collision,
                kin_state=kin_state,
                plugin=self.plugin,
                cycle_phase=tf.cyclePhase,
                sub_phase=tf.subPhase,
                punch=self.program.punch,
                die=self.program.die,
                calibration=calib,
                aopd_obstructed=aopd_obstructed,
                extra_obstructions=extra_obstructions,
                t_work_override=t_work_override,
                sf_angles_deg=sf_angles_arg,
            )

            effective_pedal = tf.pedal if tf.pedal is not None else "Released"
            effective_sto = bool(tf.safetyStoLatched or effective_pedal == "EmergencyStop")
            fault_codes = list(tf.activeFaultCodes or [])
            if effective_pedal == "EmergencyStop":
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
                pedal=effective_pedal,
                safety_sto_latched=effective_sto,
                y1_y2_skew_mm=skew_signed,
                crowning_mm=crown_enc,
                active_fault_codes=fault_codes,
                workpiece_deform=self.plugin.workpiece_deform,
                mesh_version=self.plugin.mesh_version,
                sheet_world_pose=t_sheet,
                extra_pressbrake_fields={
                    "sequence": int(tf.sequence),
                    "source_mono_ms": int(tf.sourceMonoMs),
                    "receive_mono_ms": int(tf.receiveMonoMs) if tf.receiveMonoMs is not None else None,
                    "stopped_evidence": bool(tf.stoppedEvidence),
                    "compliance_comp_mm": round(compliance_mm, 4),
                    "sub_phase": tf.subPhase or "None",
                    "trigger_mode": tf.triggerMode or "OperatorPedal",
                    "automation_handshake": hs_dict,
                    "sf1_angle_deg": round(float(sf1_val), 3) if sf1_val is not None else 0.0,
                    "sf2_angle_deg": round(float(sf2_val), 3) if sf2_val is not None else 0.0,
                    "active_bend_index": int(self.plastic_memory.active.bend_index),
                    "committed_bends": [cb.to_dict() for cb in self.plastic_memory.committed_bends],
                    "hooker_mode": self.hooker.mode,
                    "motion_source_mode": self.motion_source_mode,
                    "ghost_upper_tool": bool(self.ghost_upper_tool),
                    "crease_highlight": bool(self.crease_highlight),
                    "active_crease_hex": "#FF6D00",
                    "completed_crease_hex": "#00BFA5",
                },
            )
            mesh_bytes = self.plugin.get_mesh_binary() if mesh_modified else None
            return sim_frame, mesh_bytes
