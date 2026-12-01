"""Milestone M17 TDD Test Suite — Real `MR-AE20` Complete Regrind, Helical OD, All-Flute Integrity & Unified Dual-Latch `XYZ+C PVT`.

Covers:
- M17.1: All-flute (`1..Z`) pitch & radial runout integrity gate (`verify_all_flutes_integrity=True`),
  deeply chipped cutting-edge & wrong mounted flute-count (`2/3/4`) safe rejection, and
  post-dressing coaxial dual-wheel calibration (`DualWheelDressingCalibration`) with `c_spindle_er32` clearance guard.
- M17.2: 3-mode CAM synthesis (`endface_only`, `helical_od_only`, `complete_single_setup_regrind` + optional 4-axis corner-chamfer)
  on `mr_ae20_dualwheel_grinder`, passing End-Face + Multi-Height Radial 2D Slice Metrology & `127.0.0.1` SIL.
- M17.3: Unified `SMC604-BAS` (`ReviewOnly=1`, axes `0..3`) Dual-Station `X+C` Latch + `XYZ+C PVT`, Bench SIL & FastAPI.
"""

from __future__ import annotations

from pathlib import Path
from typing import List

import pytest

from machine_sim.certification.grinder_cert_gate import GrinderToolRecipe
from machine_sim.core.manifest_schema import MachineManifest

STUDIO_ROOT = Path(__file__).resolve().parents[2]
DUALWHEEL_DIR = STUDIO_ROOT / "machines" / "mr_ae20_dualwheel_grinder"


# ===========================================================================
# M17.1 — All-Flute Pitch & Runout Integrity Gate + DualWheelDressingCalibration
# ===========================================================================


@pytest.mark.parametrize(
    "diameter_mm,num_flutes,flute_angles,helix_deg,actual_c0_deg",
    [
        (4.0, 2, [0.0, 180.0], 30.0, 41.5),
        (8.0, 3, [0.0, 120.0, 240.0], -32.0, 113.2),
        (12.0, 4, [0.0, 90.0, 180.0, 270.0], 35.0, 227.8),
        (20.0, 4, [0.0, 85.0, 180.0, 265.0], -38.0, 312.4),
    ],
)
def test_m17_1_all_flute_integrity_equal_and_unequal_runout_and_pitch(
    diameter_mm: float,
    num_flutes: int,
    flute_angles: List[float],
    helix_deg: float,
    actual_c0_deg: float,
) -> None:
    """Verify full `1..Z` all-flute integrity probing measures runout & pitch residual accurately."""
    from machine_sim.cam.mr_ae20_probing import (
        MrAe20MountingUncertainty,
        MrAe20ProbingConfig,
        build_prefluted_endmill_solid,
        run_mr_ae20_two_station_probing,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = GrinderToolRecipe(
        recipe_id=f"m17_1_d{int(diameter_mm)}_z{num_flutes}",
        name=f"M17.1 D{diameter_mm} Z{num_flutes}",
        diameter_mm=diameter_mm,
        num_flutes=num_flutes,
        flute_length_mm=min(22.0, 2.0 * diameter_mm + 8.0),
        overall_length_mm=75.0,
        shank_diameter_mm=diameter_mm,
        stickout_mm=35.0,
        helix_angle_deg=helix_deg,
        flute_c_angles_deg=flute_angles,
    )
    res = run_mr_ae20_two_station_probing(
        manifest,
        recipe,
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=-0.45, actual_c0_deg=actual_c0_deg),
        config=MrAe20ProbingConfig(verify_all_flutes_integrity=True),
        machine_dir=DUALWHEEL_DIR,
    )
    assert res.all_flutes_integrity_verified is True
    assert res.detected_flute_count == num_flutes
    assert len(res.flute_radii_mm) == num_flutes
    assert len(res.flute_pitch_residuals_deg) == num_flutes
    assert res.radial_runout_est_mm <= 0.006
    assert res.max_flute_pitch_residual_deg <= 0.05
    assert res.z_lifted_before_x_retract is True
    assert res.critical_collision_count == 0
    assert res.max_overtravel_mm < 1.5
    assert res.max_peripheral_sweep_mm < 1.5

    sym_p = res.symmetry_period_deg
    c0_err = abs((res.c0_datum_deg - actual_c0_deg + 0.5 * sym_p) % sym_p - 0.5 * sym_p)
    assert c0_err <= 0.05

    # Controlled eccentric radial runout check on 4-flute unequal tool (TIR = 0.028 mm <= 0.045 mm limit)
    if num_flutes == 4 and diameter_mm == 12.0:
        wp_ecc = build_prefluted_endmill_solid(
            recipe,
            actual_stickout_mm=35.3,
            actual_c0_deg=actual_c0_deg,
            flute_radial_offsets_mm=[0.014, -0.004, -0.014, 0.004],
        )
        res_ecc = run_mr_ae20_two_station_probing(
            manifest,
            recipe,
            mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.3, actual_c0_deg=actual_c0_deg),
            config=MrAe20ProbingConfig(
                verify_all_flutes_integrity=True,
                max_radial_runout_mm=0.045,
            ),
            machine_dir=DUALWHEEL_DIR,
            workpiece_solid=wp_ecc,
        )
        assert abs(res_ecc.radial_runout_est_mm - 0.028) <= 0.006
        assert res_ecc.max_flute_pitch_residual_deg <= 0.08


def test_m17_1_rejects_deeply_chipped_edge_and_excessive_runout_before_grinding() -> None:
    """Verify deeply chipped cutting edge (pure radial chip at exact C angle) and excessive TIR are rejected safely."""
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import (
        MrAe20MountingUncertainty,
        MrAe20ProbingConfig,
        build_prefluted_endmill_solid,
        run_mr_ae20_two_station_probing,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = GrinderToolRecipe(
        recipe_id="m17_1_chip_d10",
        name="M17.1 Chipped Flute D10",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=22.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        stickout_mm=35.0,
        helix_angle_deg=35.0,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    # Flute 3 has a -0.14 mm radial chip at the probe section without changing nominal pitch angles
    wp_chipped = build_prefluted_endmill_solid(
        recipe,
        actual_stickout_mm=35.2,
        actual_c0_deg=64.0,
        flute_radial_offsets_mm=[0.0, 0.0, -0.14, 0.0],
    )
    with pytest.raises(ValueError, match="RADIAL_RUNOUT_OR_CHIPPED_FLUTE_EXCEEDED"):
        run_mr_ae20_two_station_probing(
            manifest,
            recipe,
            mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.2, actual_c0_deg=64.0),
            config=MrAe20ProbingConfig(
                verify_all_flutes_integrity=True,
                max_radial_runout_mm=0.05,
                max_radial_chip_mm=0.06,
            ),
            machine_dir=DUALWHEEL_DIR,
            workpiece_solid=wp_chipped,
        )

    # Synthesizer must also reject before generating grinding passes when verify_all_flutes_integrity=True
    with pytest.raises(ValueError, match="RADIAL_RUNOUT_OR_CHIPPED_FLUTE_EXCEEDED"):
        synthesize_mr_ae20_dualwheel_cam(
            manifest,
            recipe,
            params=MrAe20DualWheelCamParams(verify_all_flutes_integrity=True),
            mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.2, actual_c0_deg=64.0),
            machine_dir=DUALWHEEL_DIR,
            workpiece_solid=wp_chipped,
        )


@pytest.mark.parametrize(
    "physical_flutes,recipe_flutes",
    [
        ([0.0, 90.0, 180.0, 270.0], [0.0, 180.0]),          # 4-flute mounted under 2-flute recipe!
        ([0.0, 180.0], [0.0, 90.0, 180.0, 270.0]),          # 2-flute mounted under 4-flute recipe!
        ([0.0, 120.0, 240.0], [0.0, 85.0, 180.0, 265.0]),   # 3-flute mounted under 4-flute unequal recipe!
        ([0.0, 90.0, 180.0, 270.0], [0.0, 120.0, 240.0]),   # 4-flute mounted under 3-flute recipe!
    ],
)
def test_m17_1_rejects_wrong_mounted_flute_count_before_grinding(
    physical_flutes: List[float],
    recipe_flutes: List[float],
) -> None:
    """Verify mounting a 2/3/4-flute tool under a different flute-count recipe is caught and rejected early."""
    from machine_sim.cam.mr_ae20_probing import (
        MrAe20MountingUncertainty,
        MrAe20ProbingConfig,
        build_prefluted_endmill_solid,
        run_mr_ae20_two_station_probing,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    phys_recipe = GrinderToolRecipe(
        recipe_id="phys_wrong_z",
        name="Physical Wrong Z",
        diameter_mm=10.0,
        num_flutes=len(physical_flutes),
        flute_length_mm=20.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        stickout_mm=35.0,
        helix_angle_deg=35.0,
        flute_c_angles_deg=physical_flutes,
    )
    wp_wrong = build_prefluted_endmill_solid(
        phys_recipe,
        actual_stickout_mm=35.0,
        actual_c0_deg=37.0,
    )
    nom_recipe = GrinderToolRecipe(
        recipe_id="nom_recipe_z",
        name="Nominal Recipe Z",
        diameter_mm=10.0,
        num_flutes=len(recipe_flutes),
        flute_length_mm=20.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        stickout_mm=35.0,
        helix_angle_deg=35.0,
        flute_c_angles_deg=recipe_flutes,
    )
    with pytest.raises(ValueError, match="WRONG_FLUTE_COUNT_MOUNTED"):
        run_mr_ae20_two_station_probing(
            manifest,
            nom_recipe,
            mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.0, actual_c0_deg=37.0),
            config=MrAe20ProbingConfig(verify_all_flutes_integrity=True),
            machine_dir=DUALWHEEL_DIR,
            workpiece_solid=wp_wrong,
        )


def test_m17_1_dualwheel_dressing_calibration_and_collet_clearance_guard() -> None:
    """Verify `DualWheelDressingCalibration` synchronously updates Wheel #1/#2/spacer/bevel and checks `c_spindle_er32`."""
    from machine_sim.cam.mr_ae20_probing import (
        DualWheelDressingCalibration,
        calibrate_dualwheel_pack,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe_safe = GrinderToolRecipe(
        recipe_id="m17_dress_safe",
        name="M17 Dress Safe",
        diameter_mm=12.0,
        num_flutes=4,
        flute_length_mm=16.0,
        overall_length_mm=85.0,
        shank_diameter_mm=12.0,
        stickout_mm=58.0,
        helix_angle_deg=35.0,
    )
    cal = DualWheelDressingCalibration(
        wheel1_nominal_diameter_mm=120.0,
        wheel2_nominal_diameter_mm=125.0,
        wheel1_radial_dress_mm=1.25,
        wheel2_radial_dress_mm=1.50,
        wheel2_width_mm=9.2,
        wheel1_bevel_angle_deg=40.0,
        spacer_width_mm=4.8,
        min_collet_clearance_mm=2.0,
    )
    res_cal = calibrate_dualwheel_pack(
        manifest,
        cal,
        tool_recipe=recipe_safe,
        check_helical_od_envelope=True,
        machine_dir=DUALWHEEL_DIR,
    )
    assert abs(res_cal.wheel1_effective_diameter_mm - 117.5) < 1e-6
    assert abs(res_cal.wheel2_effective_diameter_mm - 122.0) < 1e-6
    assert abs(res_cal.wheel1_effective_radius_mm - 58.75) < 1e-6
    assert abs(res_cal.wheel2_effective_radius_mm - 61.0) < 1e-6
    assert abs(res_cal.wheel2_width_mm - 9.2) < 1e-6
    assert abs(res_cal.spacer_width_mm - 4.8) < 1e-6
    assert abs(res_cal.wheel1_bevel_angle_deg - 40.0) < 1e-6
    assert res_cal.collet_clearance_pass is True
    assert res_cal.min_measured_collet_clearance_mm >= 2.0

    gw_link = res_cal.effective_manifest.get_link("grinding_wheel")
    pts = list(gw_link.geometry.profile_rz)
    assert abs(float(pts[1][0]) - 61.0) < 1e-6
    assert abs(float(pts[2][1]) - 9.2) < 1e-6
    assert abs(float(pts[4][1]) - 14.0) < 1e-6  # 9.2 + 4.8 spacer
    assert abs(float(pts[6][0]) - 58.75) < 1e-6

    # Short stickout (25 mm) under helical OD envelope MUST fail collet clearance against c_spindle_er32!
    recipe_short = recipe_safe.model_copy(update={"stickout_mm": 25.0})
    with pytest.raises(ValueError, match="DUALWHEEL_COLLET_CLEARANCE_VIOLATION"):
        calibrate_dualwheel_pack(
            manifest,
            cal,
            tool_recipe=recipe_short,
            check_helical_od_envelope=True,
            machine_dir=DUALWHEEL_DIR,
        )


# ===========================================================================
# M17.2 — 3-Mode Real MR-AE20 CAM (End-Face / Helical OD / Complete Regrind + Chamfer)
# ===========================================================================


@pytest.mark.parametrize(
    "diameter_mm,num_flutes,flute_angles,helix_deg,wheel2_wear_mm,stickout_offset_mm,actual_c0_deg",
    [
        (4.0, 2, [0.0, 180.0], 28.0, 0.3, 0.45, 34.0),
        (6.0, 3, [0.0, 120.0, 240.0], -35.0, 0.6, -0.50, 142.5),
        (10.0, 4, [0.0, 85.0, 180.0, 265.0], 35.0, 0.8, 0.70, 218.0),
        (20.0, 4, [0.0, 90.0, 180.0, 270.0], -42.0, 0.5, -0.35, 305.2),
    ],
)
def test_m17_2_helical_od_only_right_and_left_helix_and_wheel1_spacer_safety(
    diameter_mm: float,
    num_flutes: int,
    flute_angles: List[float],
    helix_deg: float,
    wheel2_wear_mm: float,
    stickout_offset_mm: float,
    actual_c0_deg: float,
) -> None:
    """Verify `helical_od_only` on Wheel #2 `1A1` passes Multi-Height Radial Metrology across +-beta & D4-D20."""
    import math

    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    land_w = round(max(0.45, min(1.15, 0.095 * diameter_mm)), 3)
    recipe = GrinderToolRecipe(
        recipe_id=f"m17_2_od_d{int(diameter_mm)}_z{num_flutes}",
        name=f"M17.2 OD D{diameter_mm} Z{num_flutes}",
        diameter_mm=diameter_mm,
        num_flutes=num_flutes,
        flute_length_mm=16.0,
        overall_length_mm=85.0,
        shank_diameter_mm=diameter_mm,
        stickout_mm=58.0,
        helix_angle_deg=helix_deg,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=land_w,
        flute_c_angles_deg=flute_angles,
    )
    params = MrAe20DualWheelCamParams(
        cycle_mode="helical_od_only",
        wheel1_wear_mm=0.2,
        wheel2_wear_mm=wheel2_wear_mm,
        rough_passes=0,
        finish_passes=1,
        spark_out_passes=0,
    )
    res = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=params,
        mounting=MrAe20MountingUncertainty(
            stickout_offset_mm=stickout_offset_mm,
            actual_c0_deg=actual_c0_deg,
        ),
        machine_dir=DUALWHEEL_DIR,
    )
    assert res.certification.verdict == "PASS", (
        f"Expected PASS on helical_od_only D{diameter_mm} beta={helix_deg}: {res.certification.failure_reasons}"
    )
    assert res.certification.gate_checks.get("all_radial_slices_in_tolerance") is True
    assert len(res.certification.radial_slice_results) >= 2
    assert res.certification.trajectory_safety.critical_crash_count == 0
    assert res.certification.subtractive_summary.is_watertight_stl is True
    assert res.wheel1_spacer_clearance_mm > 0.5

    # Verify exact helix law `ΔC = 360 * ΔX_stroke * tan(β) / (π * D_eff)` & strictly monotonic +C
    hel_segs = [
        s for s in res.motion_plan.segments if s.motion_domain == "xyz_c_helical" and s.spindle_on
    ]
    assert len(hel_segs) >= 2 * num_flutes
    for seg in hel_segs:
        dx_s = float(seg.delta_axes.get("X", 0.0))
        dc_s = float(seg.delta_axes.get("C", 0.0))
        exp_dc = 360.0 * dx_s * math.tan(math.radians(helix_deg)) / (math.pi * diameter_mm)
        assert dc_s > 0.0
        assert abs(dc_s - exp_dc) <= 1e-3


@pytest.mark.parametrize(
    "diameter_mm,num_flutes,flute_angles,helix_deg,include_chamfer,chamfer_w,chamfer_ang",
    [
        (4.0, 2, [0.0, 180.0], 25.0, False, 0.25, 45.0),
        (8.0, 3, [0.0, 120.0, 240.0], -30.0, True, 0.35, 45.0),
        (12.0, 4, [0.0, 85.0, 180.0, 265.0], 35.0, True, 0.45, 45.0),
        (20.0, 4, [0.0, 85.0, 180.0, 265.0], 42.0, False, 0.50, 45.0),
    ],
)
def test_m17_2_complete_single_setup_regrind_dual_slice_pass_and_corner_chamfer(
    diameter_mm: float,
    num_flutes: int,
    flute_angles: List[float],
    helix_deg: float,
    include_chamfer: bool,
    chamfer_w: float,
    chamfer_ang: float,
) -> None:
    """Verify 1-setup `Probe -> Gash -> Helical OD -> End-Face -> (opt) Corner-Chamfer` passes BOTH Slice Gates."""
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        DualWheelDressingCalibration,
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    land_w = round(max(0.45, min(1.15, 0.095 * diameter_mm)), 3)
    # Note: also test default 35mm stickout auto-setup on D=12 to verify seamless handling of workspace recipes
    stickout_in = 35.0 if diameter_mm == 12.0 else 58.0
    recipe = GrinderToolRecipe(
        recipe_id=f"m17_2_comp_d{int(diameter_mm)}_z{num_flutes}",
        name=f"M17.2 Complete D{diameter_mm} Z{num_flutes}",
        diameter_mm=diameter_mm,
        num_flutes=num_flutes,
        flute_length_mm=16.0,
        overall_length_mm=85.0,
        shank_diameter_mm=diameter_mm,
        stickout_mm=stickout_in,
        helix_angle_deg=helix_deg,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=land_w,
        flute_c_angles_deg=flute_angles,
    )
    params = MrAe20DualWheelCamParams(
        cycle_mode="complete_single_setup_regrind",
        verify_all_flutes_integrity=True,
        dressing_calibration=DualWheelDressingCalibration(
            wheel1_radial_dress_mm=0.35,
            wheel2_radial_dress_mm=0.55,
            wheel2_width_mm=10.0,
            spacer_width_mm=4.5,
        ),
        include_corner_chamfer=include_chamfer,
        chamfer_width_mm=chamfer_w,
        chamfer_angle_deg=chamfer_ang,
        rough_passes=0,
        finish_passes=1,
        spark_out_passes=0,
    )
    res = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=params,
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.35, actual_c0_deg=77.5),
        machine_dir=DUALWHEEL_DIR,
    )
    assert res.certification.verdict == "PASS", (
        f"Expected PASS on complete_single_setup_regrind D{diameter_mm} beta={helix_deg}: {res.certification.failure_reasons}"
    )
    assert res.certification.gate_checks["all_flutes_in_tolerance"] is True
    assert res.certification.gate_checks["all_radial_slices_in_tolerance"] is True
    assert len(res.certification.flute_results) == num_flutes
    assert len(res.certification.radial_slice_results) >= 2
    assert res.certification.trajectory_safety.critical_crash_count == 0
    assert res.certification.subtractive_summary.is_watertight_stl is True
    assert res.gash_removed_volume_mm3 > 0.0
    assert res.od_removed_volume_mm3 > 0.0

    # Verify strict single-setup phase order:
    # Phase 2A Gash -> Phase 2B Helical OD -> Phase 2C End-Face -> Phase 2D Chamfer (if enabled)
    cut_phases = [
        seg.phase for seg in res.motion_plan.segments if seg.spindle_on and (not seg.is_rapid)
    ]
    assert "gash_pass" in cut_phases
    assert "helical_od_pass" in cut_phases
    assert "relief_pass" in cut_phases
    last_gash = len(cut_phases) - 1 - cut_phases[::-1].index("gash_pass")
    first_od = cut_phases.index("helical_od_pass")
    last_od = len(cut_phases) - 1 - cut_phases[::-1].index("helical_od_pass")
    first_ef = cut_phases.index("relief_pass")
    last_ef = len(cut_phases) - 1 - cut_phases[::-1].index("relief_pass")
    assert last_gash < first_od <= last_od < first_ef <= last_ef
    if include_chamfer:
        assert "corner_chamfer_pass" in cut_phases
        first_ch = cut_phases.index("corner_chamfer_pass")
        assert last_ef < first_ch
        assert res.chamfer_removed_volume_mm3 > 0.0


def test_m17_2_complete_regrind_smc606_loopback_sil_passes_dual_slice() -> None:
    """Verify `127.0.0.1` closed-loop SoftPLC SIL passes both End-Face & Radial slices on complete regrind."""
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        run_mr_ae20_dualwheel_sil,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = GrinderToolRecipe(
        recipe_id="m17_2_sil_d10_unequal",
        name="M17.2 SIL D10 Unequal",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=16.0,
        overall_length_mm=85.0,
        shank_diameter_mm=10.0,
        stickout_mm=58.0,
        helix_angle_deg=-35.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.95,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=MrAe20DualWheelCamParams(
            cycle_mode="complete_single_setup_regrind",
            include_corner_chamfer=True,
            chamfer_width_mm=0.35,
            chamfer_angle_deg=45.0,
            wheel1_wear_mm=0.3,
            wheel2_wear_mm=0.6,
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=-0.40, actual_c0_deg=164.2),
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn.certification.verdict == "PASS"

    with pytest.raises(PermissionError):
        run_mr_ae20_dualwheel_sil(syn, allow_live_hardware=True)
    with pytest.raises(PermissionError):
        run_mr_ae20_dualwheel_sil(syn, host="10.0.0.5")

    sil_rep = run_mr_ae20_dualwheel_sil(syn, host="127.0.0.1", allow_live_hardware=False)
    assert sil_rep.allow_live_hardware is False
    assert sil_rep.sil_pass is True, f"SIL failed: {sil_rep.failure_reasons}"
    assert sil_rep.probe_in20_latched is True
    assert sil_rep.probe_in21_latched is True
    assert sil_rep.critical_crash_count == 0
    assert sil_rep.is_watertight_stock is True
    assert sil_rep.all_flutes_pass is True
    assert sil_rep.all_radial_slices_pass is True
    assert len(sil_rep.radial_slice_results) >= 2



# ===========================================================================
# M17.3 — Unified `SMC604-BAS` Dual-Station `X+C` Latch + `4-Axis XYZ+C PVT`,
#         Bench SIL & FastAPI Endpoints
# ===========================================================================


def test_m17_3_unified_dual_latch_and_4axis_pvt_post_and_safety_guards() -> None:
    """Verify `compile_smc600_pvt_package` compiles dual-wheel complete regrind to unified SMC604-BAS."""
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty
    from machine_sim.cam.smc600_pvt_post import (
        Smc600PvtJsonDocument,
        compile_smc600_pvt_package,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = GrinderToolRecipe(
        recipe_id="m17_3_pvt_d10",
        name="M17.3 PVT D10",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=16.0,
        overall_length_mm=85.0,
        shank_diameter_mm=10.0,
        stickout_mm=58.0,
        helix_angle_deg=35.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.95,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=MrAe20DualWheelCamParams(
            cycle_mode="complete_single_setup_regrind",
            include_corner_chamfer=True,
            chamfer_width_mm=0.35,
            chamfer_angle_deg=45.0,
            wheel1_wear_mm=0.25,
            wheel2_wear_mm=0.50,
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.40, actual_c0_deg=118.5),
        machine_dir=DUALWHEEL_DIR,
    )
    assert syn.certification.verdict == "PASS"

    with pytest.raises(PermissionError):
        compile_smc600_pvt_package(
            syn.motion_plan,
            syn.certification,
            allow_live_hardware=True,
        )

    for fam in ("channel_20170308", "legacy_axis"):
        pkg = compile_smc600_pvt_package(
            syn.motion_plan,
            syn.certification,
            latch_family=fam,
            allow_live_hardware=False,
        )
        assert pkg.controller_family == "SMC604-BAS"
        assert pkg.review_only == 1
        assert pkg.allow_live_hardware is False
        assert pkg.dual_station_latch is True
        assert pkg.to_summary_dict()["dual_station_latch"] is True
        assert len(pkg.pvt_tables) == 12  # 4 sec OD + 4 prim OD + 4 corner chamfer
        assert all(all(ai in (0, 1, 2, 3) for ai in t.axis_indices) for t in pkg.pvt_tables)
        assert all("B" not in t.axes for t in pkg.pvt_tables)
        assert pkg.kinematic_audit.audit_pass is True
        assert pkg.kinematic_audit.max_overshoot == 0.0
        assert pkg.kinematic_audit.feed_metric_invariant is True
        assert pkg.static_audit.audit_pass is True
        assert pkg.static_audit.sdk_export_count == 1014

        bas = pkg.basic_source
        assert "ReviewOnly=1" in bas
        assert "SMCPvtTableUnit(" in bas
        assert "SMCPvtMove(" in bas
        assert "SMCPvtTableUnit(4" not in bas
        assert "BasePos4" not in bas
        assert "SMCSetAxisIOMap(0, 4, 6, 20, 0)" in bas or "SMCSetAxisIOMap(0,4,6,20,0)" in bas
        assert "SMCSetAxisIOMap(3, 4, 6, 21, 0)" in bas or "SMCSetAxisIOMap(3,4,6,21,0)" in bas
        assert "RotPocketImmersed" in bas
        assert "MaxRotOvertravelDeg" in bas
        assert "DatumOffsetX" in bas
        assert "DatumOffsetC" in bas

        if fam == "channel_20170308":
            assert "SMCLtcSetMode" in bas
            assert "SMCLtcGetValueUnit" in bas
            assert "SMCSetLatchMode" not in bas
            assert "SMCGetLatchValueUnit" not in bas
        else:
            assert "SMCSetLatchMode" in bas
            assert "SMCGetLatchValueUnit" in bas
            assert "SMCLtcSetMode" not in bas
            assert "SMCLtcGetValueUnit" not in bas

        doc = Smc600PvtJsonDocument.model_validate_json(pkg.pvt_json_text)
        assert doc.dual_station_latch is True
        assert doc.review_only == 1
        assert doc.allow_live_hardware is False

    # Tamper rotary probe post-lift to retract -X BEFORE +Z lift -> must reject at compile time
    rot_idx = next(
        i for i, s in enumerate(syn.motion_plan.segments) if s.phase == "probe_search_ltc1"
    )
    bad_lift = syn.motion_plan.segments[rot_idx + 1].model_copy(
        update={"delta_axes": {"X": -8.0, "Y": 0.0, "Z": 0.0, "C": 0.0}}
    )
    tampered_segs = list(syn.motion_plan.segments)
    tampered_segs[rot_idx + 1] = bad_lift
    tampered_plan = syn.motion_plan.model_copy(update={"segments": tampered_segs})
    with pytest.raises(ValueError, match="UNSAFE_ROTARY_PROBE_RETRACT_BEFORE_Z_LIFT"):
        compile_smc600_pvt_package(tampered_plan, syn.certification, allow_live_hardware=False)

    bad_rot = syn.motion_plan.segments[rot_idx].model_copy(
        update={"delta_axes": {"X": -0.5, "Y": 0.0, "Z": 0.0, "C": 12.0}}
    )
    tampered_segs2 = list(syn.motion_plan.segments)
    tampered_segs2[rot_idx] = bad_rot
    tampered_plan2 = syn.motion_plan.model_copy(update={"segments": tampered_segs2})
    with pytest.raises(ValueError, match="UNSAFE_ROTARY_PROBE_NONSTATIONARY_XYZ"):
        compile_smc600_pvt_package(tampered_plan2, syn.certification, allow_live_hardware=False)


def test_m17_3_pvt_bench_sil_loopback_qualification_preserves_evidence_file() -> None:
    """Verify 11-case `run_smc600_pvt_bench_sil` passes on `127.0.0.1` without touching outer evidence."""
    import hashlib

    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty
    from machine_sim.cam.smc600_bench_sil import run_smc600_pvt_bench_sil
    from machine_sim.cam.smc600_pvt_post import compile_smc600_pvt_package

    evidence_file = STUDIO_ROOT.parent / "docs" / "evidence" / "smc604-606-bench-status.json"
    sha_before = hashlib.sha256(evidence_file.read_bytes()).hexdigest()

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipe = GrinderToolRecipe(
        recipe_id="m17_3_bench_d10",
        name="M17.3 Bench D10",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=16.0,
        overall_length_mm=85.0,
        shank_diameter_mm=10.0,
        stickout_mm=58.0,
        helix_angle_deg=-35.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.95,
        flute_c_angles_deg=[0.0, 90.0, 180.0, 270.0],
    )
    syn = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        recipe,
        params=MrAe20DualWheelCamParams(
            cycle_mode="complete_single_setup_regrind",
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=-0.30, actual_c0_deg=88.0),
        machine_dir=DUALWHEEL_DIR,
    )
    pkg = compile_smc600_pvt_package(syn.motion_plan, syn.certification, allow_live_hardware=False)

    with pytest.raises(PermissionError):
        run_smc600_pvt_bench_sil(pkg, plan=syn.motion_plan, allow_live_hardware=True)
    with pytest.raises(PermissionError):
        run_smc600_pvt_bench_sil(pkg, plan=syn.motion_plan, host="192.168.1.50")

    bench_rep = run_smc600_pvt_bench_sil(
        pkg,
        plan=syn.motion_plan,
        manifest=syn.effective_manifest,
        tool_recipe=syn.tool_recipe,
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=DUALWHEEL_DIR,
    )
    assert bench_rep.qualification_status == "SIL_SIMULATED_PASS"
    assert bench_rep.hardware_connected is False
    assert bench_rep.allow_live_hardware is False
    assert bench_rep.host == "127.0.0.1"
    assert bench_rep.max_active_pvt_axes == 4
    assert bench_rep.total_cases == 11
    assert bench_rep.passed_cases == 11

    sha_after = hashlib.sha256(evidence_file.read_bytes()).hexdigest()
    assert sha_after == sha_before


def test_m17_3_fastapi_dualwheel_complete_regrind_and_pvt_artifact_endpoints() -> None:
    """Verify FastAPI `POST /synthesize-mr-ae20-dualwheel` M17 modes + `.pvt.json` / `.bas` downloads."""
    from fastapi.testclient import TestClient

    from machine_sim.server.app import create_app

    app = create_app()
    client = TestClient(app)

    r_403 = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/cam/synthesize-mr-ae20-dualwheel",
        json={"allow_live_hardware": True},
    )
    assert r_403.status_code == 403

    r_ok = client.post(
        "/api/machines/mr_ae20_dualwheel_grinder/cam/synthesize-mr-ae20-dualwheel",
        json={
            "tool_recipe_id": "10mm_4flute_standard",
            "flute_c_angles_deg": [0.0, 85.0, 180.0, 265.0],
            "cycle_mode": "complete_single_setup_regrind",
            "verify_all_flutes_integrity": True,
            "include_corner_chamfer": True,
            "chamfer_width_mm": 0.35,
            "chamfer_angle_deg": 45.0,
            "stickout_offset_mm": -0.35,
            "actual_c0_deg": 146.0,
            "wheel1_wear_mm": 0.25,
            "wheel2_wear_mm": 0.45,
            "rough_passes": 0,
            "finish_passes": 1,
            "spark_out_passes": 0,
            "include_pvt_package": True,
            "sync_to_session": True,
            "allow_live_hardware": False,
        },
    )
    assert r_ok.status_code == 200, r_ok.text
    data = r_ok.json()
    assert data["verdict"] == "PASS", data.get("failure_reasons")
    assert len(data["flute_results"]) == 4
    assert len(data["radial_slice_results"]) >= 2
    assert data["probing_summary"]["all_flutes_integrity_verified"] is True
    assert data["dualwheel_summary"]["cycle_mode"] == "complete_single_setup_regrind"
    assert data["dualwheel_summary"]["od_removed_volume_mm3"] > 0.0
    assert data["dualwheel_summary"]["chamfer_removed_volume_mm3"] > 0.0
    assert data["pvt_package"] is not None
    assert data["pvt_package"]["controller_family"] == "SMC604-BAS"
    assert data["pvt_package"]["review_only"] == 1
    assert data["pvt_package"]["dual_station_latch"] is True
    assert data["pvt_bench_sil"]["qualification_status"] == "SIL_SIMULATED_PASS"

    r_pvt = client.get("/api/machines/mr_ae20_dualwheel_grinder/cam/latest/pvt")
    assert r_pvt.status_code == 200
    pvt_doc = r_pvt.json()
    assert pvt_doc["review_only"] == 1
    assert pvt_doc["dual_station_latch"] is True

    r_bas = client.get("/api/machines/mr_ae20_dualwheel_grinder/cam/latest/bas")
    assert r_bas.status_code == 200
    assert "ReviewOnly=1" in r_bas.text
    assert "SMCPvtMove(" in r_bas.text
    assert "21, 0)" in r_bas.text or "21,0)" in r_bas.text


# ===========================================================================
# M17 Adversarial Hardening Regression Suite
# ===========================================================================


def test_m17_hardening_deep_chip_below_pad_elevation_and_d4_high_pad_runout() -> None:
    """Verify deep radial chip below rotary pad elevation raises `RADIAL_RUNOUT_OR_CHIPPED_FLUTE_EXCEEDED`
    (never misdiagnosed as `WRONG_FLUTE_COUNT_MOUNTED`), and D4 eccentric runout at 50° pad angle passes.
    """
    from machine_sim.cam.mr_ae20_probing import (
        MrAe20MountingUncertainty,
        MrAe20ProbingConfig,
        build_prefluted_endmill_solid,
        run_mr_ae20_two_station_probing,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    r4 = GrinderToolRecipe(
        recipe_id="m17_hard_r4u",
        name="M17 Hard D4 Unequal",
        diameter_mm=4.0,
        num_flutes=4,
        flute_length_mm=14.0,
        overall_length_mm=65.0,
        shank_diameter_mm=4.0,
        stickout_mm=35.0,
        helix_angle_deg=-42.0,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    wp_ecc = build_prefluted_endmill_solid(
        r4,
        actual_stickout_mm=35.3,
        actual_c0_deg=173.4,
        flute_radial_offsets_mm=[0.015, -0.012, -0.015, 0.012],
    )
    res_ecc = run_mr_ae20_two_station_probing(
        manifest,
        r4,
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.3, actual_c0_deg=173.4),
        config=MrAe20ProbingConfig(
            verify_all_flutes_integrity=True,
            target_pad_angle_deg=50.0,
            max_radial_runout_mm=0.045,
        ),
        machine_dir=DUALWHEEL_DIR,
        workpiece_solid=wp_ecc,
    )
    assert abs(res_ecc.radial_runout_est_mm - 0.030) <= 0.006
    assert res_ecc.max_flute_pitch_residual_deg <= 0.08
    assert res_ecc.critical_collision_count == 0

    # Deep -0.95 mm radial chip on Flute 2 drops below pad_elevation_mm (1.147 mm)
    wp_deep_chip = build_prefluted_endmill_solid(
        r4,
        actual_stickout_mm=35.0,
        actual_c0_deg=50.0,
        flute_radial_offsets_mm=[0.0, -0.95, 0.0, 0.0],
    )
    with pytest.raises(ValueError, match="RADIAL_RUNOUT_OR_CHIPPED_FLUTE_EXCEEDED"):
        run_mr_ae20_two_station_probing(
            manifest,
            r4,
            mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.0, actual_c0_deg=50.0),
            config=MrAe20ProbingConfig(verify_all_flutes_integrity=True),
            machine_dir=DUALWHEEL_DIR,
            workpiece_solid=wp_deep_chip,
        )


def test_m17_hardening_all_workspace_library_recipes_pass_complete_regrind_and_chamfer() -> None:
    """Verify all 3 workspace library recipes (`6mm_2flute`, `10mm_4flute_standard`, `12mm_4flute_long`)
    pass `complete_single_setup_regrind` + `include_corner_chamfer=True` with zero crashes.
    """
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.certification.workspace_catalog import load_workspace_tool_recipes

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    recipes = load_workspace_tool_recipes()
    assert len(recipes) >= 3
    for rec in recipes:
        res = synthesize_mr_ae20_dualwheel_cam(
            manifest,
            rec,
            params=MrAe20DualWheelCamParams(
                cycle_mode="complete_single_setup_regrind",
                verify_all_flutes_integrity=True,
                include_corner_chamfer=True,
                chamfer_width_mm=min(0.35, 0.10 * rec.effective_diameter_mm),
                chamfer_angle_deg=45.0,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
            ),
            machine_dir=DUALWHEEL_DIR,
        )
        assert res.certification.verdict == "PASS", (
            f"Workspace recipe {rec.recipe_id} failed: {res.certification.failure_reasons}"
        )
        assert res.certification.trajectory_safety.critical_crash_count == 0
        assert res.certification.gate_checks["all_flutes_in_tolerance"] is True
        assert res.certification.gate_checks["all_radial_slices_in_tolerance"] is True


@pytest.mark.parametrize(
    "d_mm,flutes,beta_deg,prim_deg,sec_deg,land_mm,inc_ch,ch_w,ch_ang",
    [
        (4.0, [0.0, 85.0, 180.0, 265.0], 42.0, 8.0, 20.0, 0.45, True, 0.25, 30.0),
        (20.0, [0.0, 85.0, 180.0, 265.0], -42.0, 8.0, 20.0, 1.15, True, 0.60, 60.0),
        (12.0, [0.0, 90.0, 180.0, 270.0], 35.0, 14.0, 24.0, 1.00, False, 0.35, 45.0),
    ],
)
def test_m17_hardening_extreme_d4_d20_unequal_helix_chamfer_and_high_clearances(
    d_mm: float,
    flutes: List[float],
    beta_deg: float,
    prim_deg: float,
    sec_deg: float,
    land_mm: float,
    inc_ch: bool,
    ch_w: float,
    ch_ang: float,
) -> None:
    """Verify extreme D4/D20 4-flute unequal `+-42°` + 30°/60° chamfer and 14°/24° high clearance pass."""
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    rec = GrinderToolRecipe(
        recipe_id=f"m17_ext_d{int(d_mm)}",
        name=f"M17 Extreme D{d_mm}",
        diameter_mm=d_mm,
        num_flutes=len(flutes),
        flute_length_mm=16.0,
        overall_length_mm=85.0,
        shank_diameter_mm=d_mm,
        stickout_mm=58.0,
        helix_angle_deg=beta_deg,
        primary_clearance_deg=prim_deg,
        secondary_clearance_deg=sec_deg,
        primary_land_width_mm=land_mm,
        flute_c_angles_deg=flutes,
    )
    mode = "complete_single_setup_regrind" if inc_ch else "helical_od_only"
    res = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        rec,
        params=MrAe20DualWheelCamParams(
            cycle_mode=mode,
            include_corner_chamfer=inc_ch,
            chamfer_width_mm=ch_w,
            chamfer_angle_deg=ch_ang,
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        machine_dir=DUALWHEEL_DIR,
    )
    assert res.certification.verdict == "PASS", (
        f"Extreme case D={d_mm} beta={beta_deg} ({prim_deg}/{sec_deg}) failed: "
        f"{res.certification.failure_reasons}"
    )
    assert res.certification.trajectory_safety.critical_crash_count == 0
    assert res.certification.subtractive_summary.is_watertight_stl is True


def test_m17_hardening_spacer_clearance_guard_and_bevel_sync_under_heavy_wheel2_wear() -> None:
    """Verify heavy Wheel #2 wear (`R_eff2 < R_eff1`) adapts `y_contact` safely or rejects impossible spacer geometry."""
    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        apply_dualwheel_wear_and_setter_to_manifest,
        synthesize_mr_ae20_dualwheel_cam,
    )

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    eff_m, _, _ = apply_dualwheel_wear_and_setter_to_manifest(
        manifest,
        MrAe20DualWheelCamParams(wheel1_bevel_angle_deg=35.0, spacer_width_mm=4.5, wheel2_width_mm=10.0),
    )
    pts = list(eff_m.get_link("grinding_wheel").geometry.profile_rz)
    dr = float(pts[6][0]) - float(pts[5][0])
    dz = float(pts[6][1]) - float(pts[5][1])
    import math
    assert abs(math.degrees(math.atan2(dr, dz)) - 35.0) <= 0.25

    # Unsafe narrow Wheel #2 + minimal spacer where R_eff1 > R_eff2 encroaches into D=20 mm tool body
    r20 = GrinderToolRecipe(
        recipe_id="m17_sp_d20",
        name="M17 Spacer D20",
        diameter_mm=20.0,
        num_flutes=4,
        flute_length_mm=16.0,
        overall_length_mm=85.0,
        shank_diameter_mm=20.0,
        stickout_mm=58.0,
        helix_angle_deg=35.0,
        primary_land_width_mm=1.15,
    )
    with pytest.raises(ValueError, match="DUALWHEEL_SPACER_CLEARANCE_VIOLATION"):
        synthesize_mr_ae20_dualwheel_cam(
            manifest,
            r20,
            params=MrAe20DualWheelCamParams(
                cycle_mode="helical_od_only",
                wheel1_wear_mm=0.0,
                wheel2_wear_mm=6.5,
                wheel2_width_mm=5.5,
                wheel1_bevel_angle_deg=68.0,
                spacer_width_mm=2.0,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
            ),
            machine_dir=DUALWHEEL_DIR,
        )


def test_m17_hardening_datum_offset_home_restoration_and_dual_latch_pvt_bench_sil() -> None:
    """Verify `StepApplyDatum=3` restores X home (`0.0` drift) and `P02` executes `IN20+IN21` + `DatumOffsetX/C` + `PVT`."""
    import re

    from machine_sim.cam.mr_ae20_dualwheel_synthesizer import (
        MrAe20DualWheelCamParams,
        synthesize_mr_ae20_dualwheel_cam,
    )
    from machine_sim.cam.mr_ae20_probing import MrAe20MountingUncertainty
    from machine_sim.cam.smc600_basic_post import compile_smc600_basic_package
    from machine_sim.cam.smc600_bench_sil import run_smc600_pvt_bench_sil
    from machine_sim.cam.smc600_pvt_post import compile_smc600_pvt_package

    manifest = MachineManifest.load_file(DUALWHEEL_DIR / "machine.json")
    rec = GrinderToolRecipe(
        recipe_id="m17_hard_datum_d10",
        name="M17 Hard Datum D10",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=16.0,
        overall_length_mm=85.0,
        shank_diameter_mm=10.0,
        stickout_mm=58.0,
        helix_angle_deg=35.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.95,
    )
    syn_pvt = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        rec,
        params=MrAe20DualWheelCamParams(
            cycle_mode="complete_single_setup_regrind",
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.35, actual_c0_deg=92.0),
        machine_dir=DUALWHEEL_DIR,
    )
    pkg_pvt = compile_smc600_pvt_package(syn_pvt.motion_plan, syn_pvt.certification)
    apply_3_pvt = re.findall(r"^StepApplyDatum\(\d+\)=3$", pkg_pvt.basic_source, flags=re.MULTILINE)
    assert len(apply_3_pvt) == 1, f"Expected exactly 1 StepApplyDatum(k)=3 in PVT .bas, got {apply_3_pvt}"

    syn_bas = synthesize_mr_ae20_dualwheel_cam(
        manifest,
        rec,
        params=MrAe20DualWheelCamParams(
            cycle_mode="endface_only",
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
        ),
        mounting=MrAe20MountingUncertainty(stickout_offset_mm=0.35, actual_c0_deg=92.0),
        machine_dir=DUALWHEEL_DIR,
    )
    pkg_bas = compile_smc600_basic_package(syn_bas.motion_plan, syn_bas.certification)
    apply_3_bas = re.findall(r"^StepApplyDatum\(\d+\)=3$", pkg_bas.basic_source, flags=re.MULTILINE)
    assert len(apply_3_bas) == 1, f"Expected exactly 1 StepApplyDatum(k)=3 in BASIC .bas, got {apply_3_bas}"

    bench_rep = run_smc600_pvt_bench_sil(
        pkg_pvt,
        plan=syn_pvt.motion_plan,
        manifest=syn_pvt.effective_manifest,
        tool_recipe=syn_pvt.tool_recipe,
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=DUALWHEEL_DIR,
    )
    assert bench_rep.qualification_status == "SIL_SIMULATED_PASS"
    p02_case = next(c for c in bench_rep.cases if c.id == "P02")
    assert p02_case.metrics.get("dual_latch_pvt_runtime_verified") is True
    assert p02_case.metrics.get("rotary_z_lift_guard_1008_verified") is True
    assert p02_case.metrics.get("rotary_overtravel_guard_1006_verified") is True
    assert p02_case.metrics.get("home_x_datum_restored") is True

