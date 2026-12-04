"""Strict TDD & empirical verification suite for Milestone M11:
- M11.1: Parametric Multi-Pass End-Face Grinder CAM Synthesizer (`endface_synthesizer.py`)
  for `mr_ae20_4axis_grinder` (4-axis) & `custom_5axis_xyzbc_grinder` (5-axis), `Ø4–20 mm`
  `2/3/4+` equal & unequal flutes (`[0, 85, 180, 265]` + `C0` unwrap), `12V9`/`11V9`/`1A1`
  wear-compensated wheels, T-profile `SMC604/606` segment generation (zero mixed `mm/deg`
  norm, `single_shot_in20`), and automatic `PASS` certification.
"""

from __future__ import annotations

import hashlib
import math
from pathlib import Path
from typing import Dict

import pytest

from machine_sim.cam.endface_synthesizer import (
    AxisMotionLimits,
    EndfaceCamParams,
    compute_t_profile_timing,
    synthesize_endface_cam,
    unwrap_flute_c_angles_deg,
)
from machine_sim.certification.workspace_catalog import (
    GrinderToolRecipe,
    load_workspace_tool_recipes,
    load_workspace_wheel_recipes,
)
from machine_sim.core.manifest_schema import MachineManifest

STUDIO_ROOT = Path(__file__).resolve().parents[2]
WORKSPACE_ROOT = STUDIO_ROOT.parent
TOOL_LIB_DIR = WORKSPACE_ROOT / "resources" / "tool_library"
WHEEL_LIB_DIR = WORKSPACE_ROOT / "resources" / "wheel_library"
OUTPUT_DIR = WORKSPACE_ROOT / "output"


def _sha256_dir_files(directory: Path) -> Dict[str, str]:
    out: Dict[str, str] = {}
    if not directory.is_dir():
        return out
    for p in sorted(directory.iterdir(), key=lambda x: x.name):
        if p.is_file():
            out[p.name] = hashlib.sha256(p.read_bytes()).hexdigest()
    return out


def test_m11_1_c_angle_unwrap_and_t_profile_no_mixed_norm() -> None:
    """Verify monotonic C unwrap (never wrapping +358 deg to -2 deg) and rest-to-rest T-profile
    adhering to per-axis velocity/accel/pulse limits without ever mixing mm and deg norms.
    """
    # 1. C unwrap across 360 deg boundary and +358 deg preservation
    unwrapped_cross = unwrap_flute_c_angles_deg([0.0, 85.0, 180.0, 265.0], c0_datum_deg=110.0)
    assert unwrapped_cross == pytest.approx([110.0, 195.0, 290.0, 375.0])

    unwrapped_358 = unwrap_flute_c_angles_deg([0.0, 90.0, 180.0, 270.0], c0_datum_deg=358.0)
    assert unwrapped_358[0] == pytest.approx(358.0)
    assert unwrapped_358 == pytest.approx([358.0, 448.0, 538.0, 628.0])

    # 2. Pure XYZ trapezoidal & triangular T-profile matches tools/smc600/validation.mjs
    limits = {
        "X": AxisMotionLimits(max_vel=50.0, max_acc=500.0, max_dec=500.0, pulse_equiv=1000.0, max_pulse_hz=200000.0),
        "Y": AxisMotionLimits(max_vel=50.0, max_acc=500.0, max_dec=500.0, pulse_equiv=1000.0, max_pulse_hz=200000.0),
        "Z": AxisMotionLimits(max_vel=40.0, max_acc=400.0, max_dec=400.0, pulse_equiv=1000.0, max_pulse_hz=200000.0),
        "C": AxisMotionLimits(max_vel=180.0, max_acc=1800.0, max_dec=1800.0, pulse_equiv=100.0, max_pulse_hz=200000.0),
    }

    # Known-answer F01 from spec-smc604-606-feed-latch-bench: delta=[3,4,0,0], V=1 mm/s, Ta=Td=0.1 s -> L=5 mm, T=5.1 s
    t_f01 = compute_t_profile_timing(
        {"X": 3.0, "Y": 4.0, "Z": 0.0, "C": 0.0},
        requested_linear_speed_mm_s=1.0,
        requested_rotary_speed_deg_s=90.0,
        axis_limits=limits,
        tacc_s=0.1,
        tdec_s=0.1,
    )
    assert t_f01.motion_domain == "xyz_linear_mm"
    assert t_f01.distance_mm == pytest.approx(5.0)
    assert t_f01.rotary_span_deg == pytest.approx(0.0)
    assert t_f01.profile_shape == "trapezoidal"
    assert t_f01.segment_time_s == pytest.approx(5.1, abs=1e-9)

    # Short triangular move: L = 0.02 mm, V = 1.0 mm/s, Ta = Td = 0.1 s -> Dcrit = 0.1 mm > L
    # Vpeak = sqrt(2 * 0.02 * 1.0 / 0.2) = sqrt(0.2), T = Vpeak * 0.2 / 1.0
    t_tri = compute_t_profile_timing(
        {"X": 0.02, "Y": 0.0, "Z": 0.0, "C": 0.0},
        requested_linear_speed_mm_s=1.0,
        requested_rotary_speed_deg_s=90.0,
        axis_limits=limits,
        tacc_s=0.1,
        tdec_s=0.1,
    )
    assert t_tri.profile_shape == "triangular"
    expected_vpeak = math.sqrt(0.2)
    assert t_tri.peak_speed == pytest.approx(expected_vpeak, abs=1e-9)
    assert t_tri.segment_time_s == pytest.approx(expected_vpeak * 0.2, abs=1e-9)

    # Pure rotary C-only move (F03): delta=[0,0,0,12], omega=1 deg/s, Ta=Td=0.1 s -> T = 12.1 s (NOT 0, NOT undefined!)
    t_f03 = compute_t_profile_timing(
        {"X": 0.0, "Y": 0.0, "Z": 0.0, "C": 12.0},
        requested_linear_speed_mm_s=10.0,
        requested_rotary_speed_deg_s=1.0,
        axis_limits=limits,
        tacc_s=0.1,
        tdec_s=0.1,
    )
    assert t_f03.motion_domain == "rotary_deg"
    assert t_f03.distance_mm == pytest.approx(0.0)
    assert t_f03.rotary_span_deg == pytest.approx(12.0)
    assert t_f03.segment_time_s == pytest.approx(12.1, abs=1e-9)

    # Axis velocity & acceleration clamping check: request 500 mm/s on Z (max_vel=40, max_acc=400, Ta=0.05 -> acc_cap=20 mm/s!)
    t_clamped = compute_t_profile_timing(
        {"X": 0.0, "Y": 0.0, "Z": 10.0, "C": 0.0},
        requested_linear_speed_mm_s=500.0,
        requested_rotary_speed_deg_s=90.0,
        axis_limits=limits,
        tacc_s=0.05,
        tdec_s=0.05,
    )
    assert t_clamped.capped_speed == pytest.approx(20.0, abs=1e-9)
    assert t_clamped.segment_time_s == pytest.approx(10.0 / 20.0 + 0.05, abs=1e-9)

    # Guard against mixed mm/deg norm: combined [3,4,0,12] @ 1 mm/s & 1 deg/s MUST NOT return 13.1 s (mixed hypot=13)!
    t_sep = compute_t_profile_timing(
        {"X": 3.0, "Y": 4.0, "Z": 0.0, "C": 12.0},
        requested_linear_speed_mm_s=1.0,
        requested_rotary_speed_deg_s=1.0,
        axis_limits=limits,
        tacc_s=0.1,
        tdec_s=0.1,
    )
    assert t_sep.segment_time_s != pytest.approx(13.1, abs=0.05)
    assert t_sep.segment_time_s == pytest.approx(12.1, abs=1e-9)


def test_m11_1_four_axis_mr_ae20_multipass_unequal_flutes_and_4_to_20mm_wheels() -> None:
    """Verify M11.1 synthesizer on 4-axis `mr_ae20_4axis_grinder`:
    - Unequal 4-flute `[0, 85, 180, 265]` + `C0=110.0` (unwrapped C > 360 deg) with worn `12V9` wheel
      and multi-pass rough/finish/spark-out schedule achieves `PASS` on BOTH primary & secondary facets!
    - Extreme diameters `Ø4 mm` (3-flute + worn `11V9`) and `Ø20 mm` (4-flute + worn `1A1`) achieve `PASS`!
    """
    before_tools = _sha256_dir_files(TOOL_LIB_DIR)
    before_wheels = _sha256_dir_files(WHEEL_LIB_DIR)
    before_out = _sha256_dir_files(OUTPUT_DIR)

    mr_dir = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
    manifest_mr = MachineManifest.load_file(mr_dir / "machine.json")
    wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes(WHEEL_LIB_DIR)}

    # 1. 4-axis unequal 4-flute `[0, 85, 180, 265]` + `C0=110 deg` + worn 12V9 + multi-pass
    worn_12v9 = wheels["12V9_Dish_Diamond_125x10_D150"].model_copy(update={"current_wear_mm": 0.35})
    assert worn_12v9.effective_diameter_mm == pytest.approx(124.3)

    t4_unequal = GrinderToolRecipe(
        recipe_id="10mm_4f_unequal_m11",
        name="10mm 4-Flute Unequal (0/85/180/265 + C0=110)",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=25.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=1.0,
        c0_datum_deg=110.0,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    params = EndfaceCamParams(
        rough_stock_mm=0.12,
        rough_passes=2,
        finish_passes=1,
        spark_out_passes=1,
        cut_feed_mm_min=240.0,
        plunge_feed_mm_min=120.0,
        safe_retract_mm=12.0,
        include_setter_probe=True,
    )

    syn_mr = synthesize_endface_cam(
        manifest_mr,
        t4_unequal,
        wheel_recipe=worn_12v9,
        params=params,
        machine_dir=mr_dir,
        program_name="m11_mr_ae20_10mm_unequal.nc",
    )
    assert syn_mr.certification_report.verdict == "PASS", syn_mr.certification_report.failure_reasons
    assert syn_mr.certification_report.smc604_606_release_authorized is True
    assert syn_mr.certification_report.allow_live_hardware is False
    assert syn_mr.certification_report.datum_summary.probe_latched is True
    assert syn_mr.certification_report.datum_summary.probe_overtravel_ok is True
    assert syn_mr.certification_report.subtractive_summary.is_watertight_stl is True
    assert len(syn_mr.stl_bytes) > 84
    assert "G38.2" in syn_mr.gcode_text

    # Verify SMC604/606 motion plan invariants
    plan = syn_mr.smc606_plan
    assert plan.allow_live_hardware is False
    assert plan.controller_family == "SMC604-BAS"
    assert plan.latch_mode == "single_shot_in20"
    assert plan.unwrapped_flute_c_deg == pytest.approx([110.0, 195.0, 290.0, 375.0])
    assert plan.total_cycle_time_s > 1.0
    probe_segs = [s for s in plan.segments if s.phase == "probe_search_ltc0"]
    assert len(probe_segs) == 1
    assert probe_segs[0].arm_probe is True
    assert probe_segs[0].latch_mode == "single_shot_in20"

    # Zero mixed mm/deg norm: every segment is strictly pure linear OR pure rotary OR stationary!
    for seg in plan.segments:
        assert seg.motion_domain in ("stationary", "xyz_linear_mm", "rotary_deg")
        if seg.motion_domain == "xyz_linear_mm":
            assert seg.rotary_span_deg == pytest.approx(0.0, abs=1e-9)
            assert seg.distance_mm > 0.0
            assert seg.segment_time_s > 0.0
        elif seg.motion_domain == "rotary_deg":
            assert seg.distance_mm == pytest.approx(0.0, abs=1e-9)
            assert seg.rotary_span_deg > 0.0
            assert seg.segment_time_s > 0.0
            assert seg.spindle_on is False or seg.is_rapid is True

    # Verify multi-pass count: 4 flutes * 2 facets * (2 rough + 1 finish + 1 spark-out)
    assert len([s for s in plan.segments if s.phase == "rough_pass"]) == 4 * 2 * 2
    assert len([s for s in plan.segments if s.phase == "finish_pass"]) == 4 * 2 * 1
    assert len([s for s in plan.segments if s.phase == "spark_out_pass"]) == 4 * 2 * 1

    # Verify all 4 unequal flutes hit BOTH primary (8 deg) and secondary (20 deg) and land (1.0 mm)
    for fl in syn_mr.certification_report.flute_results:
        assert fl.flute_pass is True
        assert fl.undercut_detected is False
        assert fl.measured_primary_deg == pytest.approx(8.0, abs=0.45)
        assert fl.measured_secondary_deg == pytest.approx(20.0, abs=0.7)
        assert fl.measured_land_width_mm == pytest.approx(1.0, abs=0.12)

    # 2. Extreme small Ø4.0 mm 3-flute end mill + worn 11V9 flaring cup wheel -> PASS
    worn_11v9 = wheels["11V9_Cup_Diamond_100x8_D220"].model_copy(update={"current_wear_mm": 0.25})
    t_4mm_3f = GrinderToolRecipe(
        recipe_id="4mm_3flute_micro",
        name="4mm 3-Flute End Mill",
        diameter_mm=4.0,
        num_flutes=3,
        flute_length_mm=12.0,
        overall_length_mm=50.0,
        shank_diameter_mm=4.0,
        primary_clearance_deg=9.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.55,
    )
    syn_4mm = synthesize_endface_cam(
        manifest_mr,
        t_4mm_3f,
        wheel_recipe=worn_11v9,
        params=EndfaceCamParams(rough_stock_mm=0.06, rough_passes=1, finish_passes=1, spark_out_passes=0),
        machine_dir=mr_dir,
    )
    assert syn_4mm.certification_report.verdict == "PASS", syn_4mm.certification_report.failure_reasons

    # 3. Extreme large Ø20.0 mm 4-flute end mill + worn 1A1 150x20 CBN wheel -> PASS
    worn_1a1_150 = wheels["1A1_CBN_150x20_B150"].model_copy(update={"current_wear_mm": 0.40})
    t_20mm_4f = GrinderToolRecipe(
        recipe_id="20mm_4flute_heavy",
        name="20mm 4-Flute Heavy End Mill",
        diameter_mm=20.0,
        num_flutes=4,
        flute_length_mm=38.0,
        overall_length_mm=100.0,
        shank_diameter_mm=20.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=18.0,
        primary_land_width_mm=1.4,
    )
    syn_20mm = synthesize_endface_cam(
        manifest_mr,
        t_20mm_4f,
        wheel_recipe=worn_1a1_150,
        params=EndfaceCamParams(rough_stock_mm=0.10, rough_passes=1, finish_passes=1, spark_out_passes=1),
        machine_dir=mr_dir,
    )
    assert syn_20mm.certification_report.verdict == "PASS", syn_20mm.certification_report.failure_reasons

    assert _sha256_dir_files(TOOL_LIB_DIR) == before_tools
    assert _sha256_dir_files(WHEEL_LIB_DIR) == before_wheels
    assert _sha256_dir_files(OUTPUT_DIR) == before_out


def test_m11_1_five_axis_xyzbc_multipass_equal_and_unequal_pass() -> None:
    """Verify M11.1 synthesizer on 5-axis `custom_5axis_xyzbc_grinder` with workspace recipes & wheels."""
    five_dir = STUDIO_ROOT / "machines" / "custom_5axis_xyzbc_grinder"
    manifest_5ax = MachineManifest.load_file(five_dir / "machine.json")
    tools = {t.recipe_id: t for t in load_workspace_tool_recipes(TOOL_LIB_DIR)}
    wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes(WHEEL_LIB_DIR)}

    # 1. 6mm_2flute + worn 1A1_Diamond_125x15_D150
    worn_1a1_125 = wheels["1A1_Diamond_125x15_D150"].model_copy(update={"current_wear_mm": 0.30})
    syn_6mm = synthesize_endface_cam(
        manifest_5ax,
        tools["6mm_2flute"],
        wheel_recipe=worn_1a1_125,
        params=EndfaceCamParams(
            rough_stock_mm=0.10,
            rough_passes=2,
            finish_passes=1,
            spark_out_passes=1,
            cut_feed_mm_min=220.0,
            plunge_feed_mm_min=110.0,
            safe_retract_mm=10.0,
            include_setter_probe=True,
        ),
        machine_dir=five_dir,
    )
    assert syn_6mm.certification_report.verdict == "PASS", syn_6mm.certification_report.failure_reasons
    assert syn_6mm.smc606_plan.controller_family == "SMC606-BAS"
    assert syn_6mm.certification_report.smc604_606_release_authorized is True

    # 2. 4-flute unequal [0, 85, 180, 265] + C0=12.5 on 5-axis + 12V9 wheel
    t4_unequal = tools["10mm_4flute_standard"].model_copy(
        update={"flute_c_angles_deg": [0.0, 85.0, 180.0, 265.0], "c0_datum_deg": 12.5, "pitch_mode": "unequal"}
    )
    syn_5ax_u = synthesize_endface_cam(
        manifest_5ax,
        t4_unequal,
        wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
        params=EndfaceCamParams(rough_stock_mm=0.08, rough_passes=1, finish_passes=1, spark_out_passes=1),
        machine_dir=five_dir,
    )
    assert syn_5ax_u.certification_report.verdict == "PASS", syn_5ax_u.certification_report.failure_reasons
    assert [f.commanded_c_deg for f in syn_5ax_u.certification_report.flute_results] == pytest.approx(
        [12.5, 97.5, 192.5, 277.5]
    )


def test_m11_2_smc606_closed_loop_sil_blocks_non_loopback_and_live_hardware() -> None:
    """Verify M11.2 SIL runner hard-locks `allow_live_hardware=False` and `127.0.0.1` loopback."""
    from machine_sim.cam.smc606_sil_runner import run_smc606_closed_loop_sil

    mr_dir = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
    manifest_mr = MachineManifest.load_file(mr_dir / "machine.json")
    tools = {t.recipe_id: t for t in load_workspace_tool_recipes(TOOL_LIB_DIR)}
    syn = synthesize_endface_cam(
        manifest_mr,
        tools["10mm_4flute_standard"],
        params=EndfaceCamParams(rough_stock_mm=0.06, rough_passes=1, finish_passes=1, spark_out_passes=0),
        machine_dir=mr_dir,
    )

    with pytest.raises(PermissionError, match="allow_live_hardware"):
        run_smc606_closed_loop_sil(
            syn.smc606_plan,
            manifest_mr,
            tool_recipe=tools["10mm_4flute_standard"],
            host="127.0.0.1",
            allow_live_hardware=True,
        )

    with pytest.raises(PermissionError, match="127.0.0.1|loopback"):
        run_smc606_closed_loop_sil(
            syn.smc606_plan,
            manifest_mr,
            tool_recipe=tools["10mm_4flute_standard"],
            host="192.168.1.3",
            allow_live_hardware=False,
        )


def test_m11_2_smc606_closed_loop_sil_probe_latch_multiflute_grind_and_retract() -> None:
    """Execute synthesized `SMC604/606` segment tables end-to-end through loopback `PlcSandboxManager`
    and `SimSession.apply_plc_step` on both 4-axis (unequal pitch) and 5-axis grinders.
    """
    from machine_sim.cam.smc606_sil_runner import run_smc606_closed_loop_sil

    wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes(WHEEL_LIB_DIR)}
    worn_12v9 = wheels["12V9_Dish_Diamond_125x10_D150"].model_copy(update={"current_wear_mm": 0.25})

    # 1. 4-Axis MR-AE20 unequal 4-flute [0, 85, 180, 265] + C0=15.0 deg closed-loop SIL
    mr_dir = STUDIO_ROOT / "machines" / "mr_ae20_4axis_grinder"
    manifest_mr = MachineManifest.load_file(mr_dir / "machine.json")
    t4_unequal = GrinderToolRecipe(
        recipe_id="10mm_4f_sil_unequal",
        name="10mm 4-Flute SIL Unequal",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=25.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=1.0,
        c0_datum_deg=15.0,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    syn_mr = synthesize_endface_cam(
        manifest_mr,
        t4_unequal,
        wheel_recipe=worn_12v9,
        params=EndfaceCamParams(
            rough_stock_mm=0.08,
            rough_passes=1,
            finish_passes=1,
            spark_out_passes=1,
            include_setter_probe=True,
        ),
        machine_dir=mr_dir,
    )
    assert syn_mr.certification_report.verdict == "PASS"

    sil_mr = run_smc606_closed_loop_sil(
        syn_mr.smc606_plan,
        manifest_mr,
        tool_recipe=t4_unequal,
        wheel_recipe=worn_12v9,
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=mr_dir,
    )
    assert sil_mr.sil_pass is True, sil_mr.failure_reasons
    assert sil_mr.allow_live_hardware is False
    assert sil_mr.host == "127.0.0.1"
    assert sil_mr.controller_family == "SMC604-BAS"
    assert sil_mr.probe_in20_latched is True
    assert sil_mr.probe_input_released_after_retract is True
    assert sil_mr.probe_overtravel_ok is True
    assert 0.0 < sil_mr.probe_overtravel_mm <= 1.5
    assert sil_mr.critical_crash_count == 0
    assert sil_mr.group_stop_interlock_triggered is False
    assert sil_mr.max_kinematic_tracking_error_mm < 1e-3
    assert sil_mr.max_rotary_tracking_error_deg < 1e-3
    assert sil_mr.is_watertight_stock is True
    assert sil_mr.returned_to_home is True
    assert sil_mr.removed_volume_mm3 == pytest.approx(
        syn_mr.certification_report.subtractive_summary.removed_volume_mm3,
        rel=0.03,
    )
    assert sil_mr.all_flutes_pass is True

    # 2. 5-Axis XYZBC grinder closed-loop SIL (6mm 2-flute)
    five_dir = STUDIO_ROOT / "machines" / "custom_5axis_xyzbc_grinder"
    manifest_5ax = MachineManifest.load_file(five_dir / "machine.json")
    tools = {t.recipe_id: t for t in load_workspace_tool_recipes(TOOL_LIB_DIR)}
    syn_5ax = synthesize_endface_cam(
        manifest_5ax,
        tools["6mm_2flute"],
        params=EndfaceCamParams(rough_stock_mm=0.06, rough_passes=1, finish_passes=1, spark_out_passes=0),
        machine_dir=five_dir,
    )
    sil_5ax = run_smc606_closed_loop_sil(
        syn_5ax.smc606_plan,
        manifest_5ax,
        tool_recipe=tools["6mm_2flute"],
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=five_dir,
    )
    assert sil_5ax.sil_pass is True, sil_5ax.failure_reasons
    assert sil_5ax.controller_family == "SMC606-BAS"
    assert sil_5ax.probe_in20_latched is True
    assert sil_5ax.probe_input_released_after_retract is True
    assert sil_5ax.critical_crash_count == 0
    assert sil_5ax.all_flutes_pass is True


def test_m11_3_fastapi_synthesize_endface_ws_sync_and_artifact_downloads() -> None:
    """Verify M11.3 `POST /api/machines/{machine_id}/cam/synthesize-endface`:
    - Rejects `allow_live_hardware=True` with HTTP 403 and non-grinder machines with HTTP 400.
    - Synthesizes multi-pass `.nc` + `.smc606.json`, certifies `PASS`, syncs `SimStateFrame` +
      binary `0x01` post-grind mesh to `/ws/sim`, and serves `.nc`, `.smc606.json`, `.cert.json`,
      `.cert.md`, and `_ground.stl` downloads.
    """
    import json
    import struct
    import trimesh
    from fastapi.testclient import TestClient

    from machine_sim.server.app import create_app

    before_tools = _sha256_dir_files(TOOL_LIB_DIR)
    before_wheels = _sha256_dir_files(WHEEL_LIB_DIR)
    before_out = _sha256_dir_files(OUTPUT_DIR)

    app = create_app()
    client = TestClient(app)

    # 1. Hardware safety lock: allow_live_hardware=True -> HTTP 403
    r_403 = client.post(
        "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-endface",
        json={"tool_recipe_id": "10mm_4flute_standard", "allow_live_hardware": True},
    )
    assert r_403.status_code == 403

    # 2. Non-grinder machine -> HTTP 400
    r_400 = client.post(
        "/api/machines/electric_servo_pressbrake_7axis/cam/synthesize-endface",
        json={"tool_recipe_id": "10mm_4flute_standard", "allow_live_hardware": False},
    )
    assert r_400.status_code == 400

    # 3. Full closed-loop 1-click synthesize + certify + /ws/sim sync on MR-AE20 (unequal 4-flute + 12V9)
    with client.websocket_connect("/ws/sim") as ws:
        _init_f = ws.receive_json()
        ws.send_json({"cmd": "select_machine", "machine_id": "mr_ae20_4axis_grinder"})
        sel_f = ws.receive_json()
        assert sel_f["machine_id"] == "mr_ae20_4axis_grinder"

        r_syn = client.post(
            "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-endface",
            json={
                "program_name": "studio_1click_unequal_4f.nc",
                "tool_recipe_id": "10mm_4flute_standard",
                "flute_c_angles_deg": [0.0, 85.0, 180.0, 265.0],
                "c0_datum_deg": 22.5,
                "wheel_recipe_id": "12V9_Dish_Diamond_125x10_D150",
                "wheel_wear_mm": 0.20,
                "rough_stock_mm": 0.10,
                "rough_passes": 2,
                "finish_passes": 1,
                "spark_out_passes": 1,
                "cut_feed_mm_min": 240.0,
                "safe_retract_mm": 12.0,
                "include_setter_probe": True,
                "sync_to_session": True,
                "allow_live_hardware": False,
            },
        )
        assert r_syn.status_code == 200, r_syn.text
        data = r_syn.json()
        assert data["verdict"] == "PASS", data["failure_reasons"]
        assert data["smc604_606_release_authorized"] is True
        assert data["allow_live_hardware"] is False
        assert "G38.2" in data["gcode_text"]
        assert data["smc606_plan"]["controller_family"] == "SMC604-BAS"
        assert data["smc606_plan"]["latch_mode"] == "single_shot_in20"
        assert data["smc606_plan"]["unwrapped_flute_c_deg"] == pytest.approx(
            [22.5, 107.5, 202.5, 287.5]
        )
        assert data["compile_result"]["total_frames"] > 20

        # Drain WS broadcast: SimStateFrame + binary 0x01 cut workpiece mesh
        got_sim = None
        got_mesh = None
        for _ in range(4):
            msg = ws.receive()
            if msg.get("text") is not None:
                parsed = json.loads(msg["text"])
                if parsed.get("type") == "sim_state":
                    got_sim = parsed
            elif msg.get("bytes") is not None:
                got_mesh = msg["bytes"]
            if got_sim is not None and got_mesh is not None:
                break

        assert got_sim is not None
        assert got_sim["machine_id"] == "mr_ae20_4axis_grinder"
        assert got_sim["stock_removed_volume_mm3"] == pytest.approx(
            data["subtractive_summary"]["removed_volume_mm3"], abs=1e-2
        )
        assert got_mesh is not None and got_mesh[0] == 0x01
        v_cnt, i_cnt = struct.unpack_from("<II", got_mesh, 1)
        assert v_cnt > 20 and i_cnt > 60

    # 4. Download all synthesized & certified artifacts (.nc, .smc606.json, .cert.json, .cert.md, _ground.stl)
    r_nc = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/nc")
    assert r_nc.status_code == 200
    assert "G38.2" in r_nc.text and "M30" in r_nc.text

    r_smc = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/smc606")
    assert r_smc.status_code == 200
    assert r_smc.json()["latch_mode"] == "single_shot_in20"

    r_cert_json = client.get("/api/machines/mr_ae20_4axis_grinder/certification/latest/json")
    assert r_cert_json.status_code == 200
    assert r_cert_json.json()["verdict"] == "PASS"

    r_stl = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/stl")
    assert r_stl.status_code == 200
    tm = trimesh.load_mesh(trimesh.util.wrap_as_stream(r_stl.content), file_type="stl")
    assert tm.is_watertight

    assert _sha256_dir_files(TOOL_LIB_DIR) == before_tools
    assert _sha256_dir_files(WHEEL_LIB_DIR) == before_wheels
    assert _sha256_dir_files(OUTPUT_DIR) == before_out
