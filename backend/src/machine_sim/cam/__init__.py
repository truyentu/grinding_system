"""Parametric End-Face Grinder CAM Synthesizer & SMC604/606 Closed-Loop SIL Runner (M11)."""

from machine_sim.cam.endface_synthesizer import (
    AxisMotionLimits,
    EndfaceCamParams,
    EndfaceCamSynthesisResult,
    Smc606MotionPlan,
    Smc606MotionSegment,
    TProfileTiming,
    compute_t_profile_timing,
    default_axis_limits_for_manifest,
    synthesize_endface_cam,
    unwrap_flute_c_angles_deg,
)
from machine_sim.cam.smc606_sil_runner import (
    Smc606SilVerificationReport,
    run_smc606_closed_loop_sil,
)

__all__ = [
    "AxisMotionLimits",
    "EndfaceCamParams",
    "EndfaceCamSynthesisResult",
    "Smc606MotionPlan",
    "Smc606MotionSegment",
    "Smc606SilVerificationReport",
    "TProfileTiming",
    "compute_t_profile_timing",
    "default_axis_limits_for_manifest",
    "run_smc606_closed_loop_sil",
    "synthesize_endface_cam",
    "unwrap_flute_c_angles_deg",
]
