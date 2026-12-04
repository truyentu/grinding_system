"""Multi-dialect G-code / ISO parser and MachineSteps IR package (M8)."""

from machine_sim.gcode.iso_compiler import (
    GcodeCompileResult,
    GcodeDialect,
    ProgramBBox,
    SoftLimitWarning,
    compile_gcode_to_frames,
    compile_gcode_to_msteps,
    compute_auto_fit_g54,
    decode_gcode_bytes,
)
from machine_sim.gcode.machine_steps import (
    ArcDirection,
    ArcPlane,
    FeedMode,
    GcodeLineMapEntry,
    MachineStep,
    MachineStepsDocument,
    StepAction,
    StepActionType,
    compile_msteps_to_frames,
)

__all__ = [
    "ArcDirection",
    "ArcPlane",
    "FeedMode",
    "GcodeCompileResult",
    "GcodeDialect",
    "GcodeLineMapEntry",
    "MachineStep",
    "MachineStepsDocument",
    "ProgramBBox",
    "SoftLimitWarning",
    "StepAction",
    "StepActionType",
    "compile_gcode_to_frames",
    "compile_gcode_to_msteps",
    "compile_msteps_to_frames",
    "compute_auto_fit_g54",
    "decode_gcode_bytes",
]
