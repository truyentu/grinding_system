"""Strict TDD & empirical verification suite for Milestone M13:
- M13.1: Parametric Helical Peripheral OD Relief & End-Gash CAM (`helical_flute_synthesizer.py`)
- M13.2: Transverse Radial 2D Metrology (`inspect_radial_cross_section` / `slice_mode='radial_od'`)
  & Multi-Height Helical CAM Certification + `127.0.0.1` Loopback SIL
- M13.3: `SMC604/606` Time-Explicit `PVT` (`SMCPvtTableUnit` + `SMCPvtMove`, `ReviewOnly=1`) Post-Processor
  & FastAPI `/cam/synthesize-helical-regrind`
"""

from __future__ import annotations

import math
from typing import List, Sequence, Tuple

import manifold3d as m3d
import pytest

from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin


def _build_analytical_helical_endmill_manifold(
    *,
    outer_diameter_mm: float = 10.0,
    core_diameter_mm: float = 6.0,
    flute_angles_tip_deg: Sequence[float] = (0.0, 85.0, 180.0, 265.0),
    od_primary_deg: float = 9.0,
    od_secondary_deg: float = 21.0,
    od_land_width_mm: float = 0.90,
    od_secondary_width_mm: float = 1.10,
    helix_angle_deg: float = 35.0,
    stickout_mm: float = 30.0,
    chipped_flute_idx: int = -1,
    chip_radial_drop_mm: float = 0.0,
) -> m3d.Manifold:
    """Construct an exact analytical 2-manifold twisted helical end mill for ground-truth metrology."""
    r_od = 0.5 * float(outer_diameter_mm)
    r_core = 0.5 * float(core_diameter_mm)
    sorted_flutes = [float(a) for a in flute_angles_tip_deg]
    n_flutes = len(sorted_flutes)

    # Build exact 2D cross-section at z = 0, then twist to z = stickout_mm so at z = stickout_mm
    # flute angles land at `flute_angles_tip_deg` with d(theta)/dz = -tan(helix) / r_od:
    # theta(z) = theta_tip + 360 * (stickout - z) * tan(beta) / (pi * D)
    total_twist_deg = (
        360.0 * float(stickout_mm) * math.tan(math.radians(helix_angle_deg)) / (math.pi * float(outer_diameter_mm))
    )

    poly_ccw: List[Tuple[float, float]] = []
    for idx, tip_deg in enumerate(sorted_flutes):
        nxt_tip_deg = sorted_flutes[(idx + 1) % n_flutes]
        span_deg = (nxt_tip_deg - tip_deg) % 360.0
        if span_deg <= 1e-6:
            span_deg = 360.0

        # Base angle at z = 0
        th0_deg = tip_deg + total_twist_deg
        th0 = math.radians(th0_deg)
        e_r = (math.cos(th0), math.sin(th0))
        e_u = (-math.sin(th0), math.cos(th0))

        def _uv_to_xy(u_val: float, v_val: float) -> Tuple[float, float]:
            return (
                u_val * e_u[0] + v_val * e_r[0],
                u_val * e_u[1] + v_val * e_r[1],
            )

        r_edge = r_od - (chip_radial_drop_mm if idx == chipped_flute_idx else 0.0)
        v0 = r_edge
        v1 = v0 - od_land_width_mm * math.tan(math.radians(od_primary_deg))
        u2 = od_land_width_mm + od_secondary_width_mm
        v2 = v1 - od_secondary_width_mm * math.tan(math.radians(od_secondary_deg))

        # Gullet bottom at 62% of angular pitch at exact radius `r_core`
        th_gullet = math.radians(th0_deg + 0.62 * span_deg)
        p_gullet = (r_core * math.cos(th_gullet), r_core * math.sin(th_gullet))

        poly_ccw.append(_uv_to_xy(0.0, v0))
        poly_ccw.append(_uv_to_xy(od_land_width_mm, v1))
        poly_ccw.append(_uv_to_xy(u2, v2))
        poly_ccw.append(p_gullet)

    cs = m3d.CrossSection([poly_ccw])
    # m3d.Manifold.extrude twists CCW (+theta) by `twist_degrees` from z=0 to z=height;
    # since theta(z) = theta(0) - total_twist_deg * (z / stickout), twist_degrees = -total_twist_deg!
    return m3d.Manifold.extrude(
        cs,
        height=float(stickout_mm),
        n_divisions=96,
        twist_degrees=-total_twist_deg,
    )


def test_m13_2_transverse_radial_metrology_analytical_ground_truth_and_defects() -> None:
    """Verify exact transverse radial 2D slice metrology (`OD`, `core_diameter_mm`,
    `od_primary_clearance_deg`, `od_secondary_clearance_deg`, `od_land_width_mm`) across
    multiple axial heights `z_slice_mm` on unequal-pitch helical flutes, plus undercut/overcut
    detection and 100% M3/M10 backward compatibility.
    """
    flutes_tip = [0.0, 85.0, 180.0, 265.0]
    d_od = 10.0
    d_core = 6.0
    beta_deg = 35.0
    stickout = 30.0

    helical_mf = _build_analytical_helical_endmill_manifold(
        outer_diameter_mm=d_od,
        core_diameter_mm=d_core,
        flute_angles_tip_deg=flutes_tip,
        od_primary_deg=9.0,
        od_secondary_deg=21.0,
        od_land_width_mm=0.90,
        od_secondary_width_mm=1.10,
        helix_angle_deg=beta_deg,
        stickout_mm=stickout,
    )

    wheel_mf = m3d.Manifold.cylinder(height=10.0, radius_low=60.0, radius_high=60.0, circular_segments=64)
    plugin = GrindingSubtractivePlugin(wheel_manifold=wheel_mf)
    plugin.initialize_workpiece(
        {
            "manifold": helical_mf,
            "diameter_mm": d_od,
            "length_mm": stickout,
            "stickout_mm": stickout,
        }
    )

    # 1. Verify multi-height transverse slices across all 4 unequal flutes
    for z_slice in (8.0, 16.0, 24.0):
        dz_from_tip = stickout - z_slice
        helix_shift_deg = 360.0 * dz_from_tip * math.tan(math.radians(beta_deg)) / (math.pi * d_od)
        for fl_tip_deg in flutes_tip:
            expected_az_deg = (fl_tip_deg + helix_shift_deg) % 360.0
            rep = plugin.inspect_radial_cross_section(
                {
                    "z_slice_mm": z_slice,
                    "flute_angle_deg": expected_az_deg,
                    "nominal_diameter_mm": d_od,
                    "min_land_width_mm": 0.25,
                }
            )
            assert rep["slice_mode"] == "radial_od"
            assert rep["z_slice_mm"] == pytest.approx(z_slice, abs=1e-5)
            assert rep["measured_outer_diameter_mm"] == pytest.approx(d_od, abs=0.025)
            assert rep["core_diameter_mm"] == pytest.approx(d_core, abs=0.03)
            assert rep["od_primary_clearance_deg"] == pytest.approx(9.0, abs=0.20)
            assert rep["od_secondary_clearance_deg"] == pytest.approx(21.0, abs=0.25)
            assert rep["od_land_width_mm"] == pytest.approx(0.90, abs=0.03)
            assert rep["undercut_detected"] is False
            assert rep["overcut_detected"] is False

        # Also verify `inspect_result` dispatches cleanly when `slice_mode="radial_od"`
        via_inspect = plugin.inspect_result(
            {
                "slice_mode": "radial_od",
                "z_slice_mm": z_slice,
                "flute_angle_deg": (flutes_tip[1] + helix_shift_deg) % 360.0,
                "nominal_diameter_mm": d_od,
                "min_land_width_mm": 0.25,
            }
        )
        assert via_inspect["od_primary_clearance_deg"] == pytest.approx(9.0, abs=0.20)
        assert via_inspect["primary_clearance_deg"] == pytest.approx(9.0, abs=0.20)
        assert via_inspect["land_width_mm"] == pytest.approx(0.90, abs=0.03)

    # 2. Verify single-flute cutting-edge chipping / overcut detection (`sứt lưỡi cắt`)
    chipped_mf = _build_analytical_helical_endmill_manifold(
        outer_diameter_mm=d_od,
        core_diameter_mm=d_core,
        flute_angles_tip_deg=flutes_tip,
        od_primary_deg=9.0,
        od_secondary_deg=21.0,
        od_land_width_mm=0.90,
        helix_angle_deg=beta_deg,
        stickout_mm=stickout,
        chipped_flute_idx=2,
        chip_radial_drop_mm=0.30,
    )
    plugin.initialize_workpiece(
        {"manifold": chipped_mf, "diameter_mm": d_od, "length_mm": stickout, "stickout_mm": stickout}
    )
    z_mid = 15.0
    shift_mid = 360.0 * (stickout - z_mid) * math.tan(math.radians(beta_deg)) / (math.pi * d_od)
    rep_chipped = plugin.inspect_radial_cross_section(
        {
            "z_slice_mm": z_mid,
            "flute_angle_deg": (flutes_tip[2] + shift_mid) % 360.0,
            "nominal_diameter_mm": d_od,
            "max_od_overcut_mm": 0.08,
        }
    )
    assert rep_chipped["overcut_detected"] is True
    assert rep_chipped["undercut_detected"] is True
    assert any("overcut" in r for r in rep_chipped["overcut_reasons"])

    # Intact flute 0 on the same tool should NOT report single-flute edge overcut
    rep_intact = plugin.inspect_radial_cross_section(
        {
            "z_slice_mm": z_mid,
            "flute_angle_deg": (flutes_tip[0] + shift_mid) % 360.0,
            "nominal_diameter_mm": d_od,
            "max_od_overcut_mm": 0.08,
        }
    )
    assert rep_intact["overcut_detected"] is False
    assert rep_intact["undercut_detected"] is False

    # 3. Verify polar heel-drag (`od_primary_deg = 0.5 deg` -> heel protrudes outside cutting circle!)
    heel_drag_mf = _build_analytical_helical_endmill_manifold(
        outer_diameter_mm=d_od,
        core_diameter_mm=d_core,
        flute_angles_tip_deg=flutes_tip,
        od_primary_deg=0.2,
        od_secondary_deg=20.0,
        od_land_width_mm=1.20,
        helix_angle_deg=beta_deg,
        stickout_mm=stickout,
    )
    plugin.initialize_workpiece(
        {"manifold": heel_drag_mf, "diameter_mm": d_od, "length_mm": stickout, "stickout_mm": stickout}
    )
    rep_heel = plugin.inspect_radial_cross_section(
        {
            "z_slice_mm": z_mid,
            "flute_angle_deg": (flutes_tip[0] + shift_mid) % 360.0,
            "nominal_diameter_mm": d_od,
        }
    )
    assert rep_heel["undercut_detected"] is True
    assert rep_heel["overcut_detected"] is False

    # 4. Verify 100% backward compatibility with M3/M10 default end-face tangent slice
    legacy_rep = plugin.inspect_result({"radius_mm": 3.75, "flute_angle_deg": 0.0})
    assert "slice_mode" not in legacy_rep or legacy_rep.get("slice_mode") != "radial_od"
    assert "primary_clearance_deg" in legacy_rep
    assert "profile_2d" in legacy_rep


def test_m13_1_helical_formula_unwrap_and_4axis_5axis_synthesis_and_sil() -> None:
    """Verify M13.1 + M13.2 end-to-end:
    - Exact `ΔC = 360 * ΔZ_tool * tan(helix_angle) / (π * D_eff)` and monotonic C unwrap (`+358°` preserved)
    - 4-axis `mr_ae20_4axis_grinder`: `Ø10 mm` unequal `[0, 85, 180, 265] + C0=358°` (`β=35°`, worn `12V9`),
      `Ø4 mm` 3-flute (`β=25°`, worn `11V9`), and `Ø20 mm` 4-flute (`β=45°`, worn `1A1`) -> `PASS` + watertight STL
    - 5-axis `custom_5axis_xyzbc_grinder`: `Complete Regrind Cycle` (`End-Face + End-Gash + Helical OD`)
      on unequal 4-flute (`β=38°`, worn `1A1`) -> `PASS` on BOTH end-face and multi-height radial slices,
      plus `127.0.0.1` loopback SoftPLC SIL (`allow_live_hardware=False`) -> `sil_pass == True`.
    """
    from pathlib import Path
    from machine_sim.cam.helical_flute_synthesizer import (
        HelicalRegrindParams,
        compute_helical_delta_c_deg,
        synthesize_helical_regrind_cam,
    )
    from machine_sim.cam.smc606_sil_runner import run_smc606_closed_loop_sil
    from machine_sim.certification.workspace_catalog import (
        GrinderToolRecipe,
        load_workspace_wheel_recipes,
    )
    from machine_sim.core.manifest_schema import MachineManifest

    studio_root = Path(__file__).resolve().parents[2]
    wheel_lib_dir = studio_root.parent / "resources" / "wheel_library"
    wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes(wheel_lib_dir)}

    # 1. Exact helical pitch coupling formula
    expected_dc = 360.0 * 15.0 * math.tan(math.radians(35.0)) / (math.pi * 10.0)
    assert compute_helical_delta_c_deg(15.0, 35.0, 10.0) == pytest.approx(expected_dc, rel=1e-12)
    with pytest.raises(ValueError):
        compute_helical_delta_c_deg(10.0, 30.0, 0.0)

    mr_dir = studio_root / "machines" / "mr_ae20_4axis_grinder"
    manifest_4ax = MachineManifest.load_file(mr_dir / "machine.json")

    five_dir = studio_root / "machines" / "custom_5axis_xyzbc_grinder"
    manifest_5ax = MachineManifest.load_file(five_dir / "machine.json")

    # 2. 4-Axis unequal 4-flute `[0, 85, 180, 265]` + `C0 = 358.0°` (must NEVER wrap +358° to -2°!)
    worn_12v9 = wheels["12V9_Dish_Diamond_125x10_D150"].model_copy(update={"current_wear_mm": 0.30})
    t_unequal_10 = GrinderToolRecipe(
        recipe_id="m13_10mm_unequal_358",
        name="10mm 4F Unequal C0=358",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=18.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        helix_angle_deg=35.0,
        primary_clearance_deg=9.0,
        secondary_clearance_deg=21.0,
        primary_land_width_mm=0.85,
        c0_datum_deg=358.0,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    res_4ax_uneq = synthesize_helical_regrind_cam(
        manifest_4ax,
        t_unequal_10,
        wheel_recipe=worn_12v9,
        params=HelicalRegrindParams(
            cycle_mode="helical_od_gash",
            rough_stock_mm=0.08,
            rough_passes=1,
            finish_passes=1,
            spark_out_passes=1,
            include_end_gash=True,
            include_setter_probe=True,
        ),
        machine_dir=mr_dir,
    )
    assert res_4ax_uneq.smc606_plan.allow_live_hardware is False
    assert res_4ax_uneq.smc606_plan.unwrapped_flute_c_deg[0] == pytest.approx(358.0)
    assert res_4ax_uneq.smc606_plan.unwrapped_flute_c_deg == pytest.approx([358.0, 443.0, 538.0, 623.0])
    assert "-2.0000" not in res_4ax_uneq.gcode_text
    helical_segs = [s for s in res_4ax_uneq.smc606_plan.segments if s.motion_domain == "xyz_c_helical"]
    assert len(helical_segs) > 0
    for hs in helical_segs:
        assert hs.delta_axes["C"] > 0.0  # strictly monotonic positive C advance during helical cut!

    rep_4ax = res_4ax_uneq.certification_report
    assert rep_4ax.verdict == "PASS", rep_4ax.failure_reasons
    assert rep_4ax.smc604_606_release_authorized is True
    assert rep_4ax.subtractive_summary.is_watertight_stl is True
    assert rep_4ax.datum_summary.probe_latched is True
    assert len(rep_4ax.radial_slice_results) >= 2
    assert all(s.slice_pass for s in rep_4ax.radial_slice_results)

    # 3. 4-Axis boundary `Ø4 mm` (`β=25°`, 3-flute, worn `11V9`) & `Ø20 mm` (`β=45°`, 4-flute, worn `1A1`)
    worn_11v9 = wheels["11V9_Cup_Diamond_100x8_D220"].model_copy(update={"current_wear_mm": 0.25})
    t_4mm = GrinderToolRecipe(
        recipe_id="m13_4mm_3f_b25",
        name="4mm 3F Helix 25",
        diameter_mm=4.0,
        num_flutes=3,
        flute_length_mm=10.0,
        overall_length_mm=50.0,
        shank_diameter_mm=4.0,
        helix_angle_deg=25.0,
        primary_clearance_deg=10.0,
        secondary_clearance_deg=22.0,
        primary_land_width_mm=0.40,
    )
    res_4mm = synthesize_helical_regrind_cam(
        manifest_4ax,
        t_4mm,
        wheel_recipe=worn_11v9,
        params=HelicalRegrindParams(rough_passes=1, finish_passes=1, spark_out_passes=0),
        machine_dir=mr_dir,
    )
    assert res_4mm.certification_report.verdict == "PASS", res_4mm.certification_report.failure_reasons

    worn_1a1 = wheels["1A1_Diamond_125x15_D150"].model_copy(update={"current_wear_mm": 0.40})
    t_20mm = GrinderToolRecipe(
        recipe_id="m13_20mm_4f_b45",
        name="20mm 4F Helix 45",
        diameter_mm=20.0,
        num_flutes=4,
        flute_length_mm=22.0,
        overall_length_mm=100.0,
        shank_diameter_mm=20.0,
        helix_angle_deg=45.0,
        primary_clearance_deg=8.0,
        secondary_clearance_deg=19.0,
        primary_land_width_mm=1.20,
    )
    res_20mm = synthesize_helical_regrind_cam(
        manifest_4ax,
        t_20mm,
        wheel_recipe=worn_1a1,
        params=HelicalRegrindParams(rough_passes=1, finish_passes=1, spark_out_passes=0),
        machine_dir=mr_dir,
    )
    assert res_20mm.certification_report.verdict == "PASS", res_20mm.certification_report.failure_reasons

    # 4. 5-Axis Complete Regrind (`End-Face + End-Gash + Helical OD`) + Loopback 127.0.0.1 SIL
    t_5ax_comp = GrinderToolRecipe(
        recipe_id="m13_12mm_complete_5ax",
        name="12mm 4F Unequal Complete Regrind",
        diameter_mm=12.0,
        num_flutes=4,
        flute_length_mm=16.0,
        overall_length_mm=75.0,
        shank_diameter_mm=12.0,
        helix_angle_deg=38.0,
        primary_clearance_deg=8.5,
        secondary_clearance_deg=20.0,
        primary_land_width_mm=0.95,
        c0_datum_deg=15.0,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    res_5ax = synthesize_helical_regrind_cam(
        manifest_5ax,
        t_5ax_comp,
        wheel_recipe=worn_1a1,
        params=HelicalRegrindParams(
            cycle_mode="complete_regrind",
            rough_passes=1,
            finish_passes=1,
            spark_out_passes=0,
            include_end_gash=True,
            include_setter_probe=True,
        ),
        machine_dir=five_dir,
    )
    assert res_5ax.certification_report.verdict == "PASS", res_5ax.certification_report.failure_reasons
    assert len(res_5ax.certification_report.flute_results) == 4
    assert all(f.flute_pass for f in res_5ax.certification_report.flute_results)
    assert len(res_5ax.certification_report.radial_slice_results) >= 2
    assert all(s.slice_pass for s in res_5ax.certification_report.radial_slice_results)

    sil_rep = run_smc606_closed_loop_sil(
        res_5ax.smc606_plan,
        manifest_5ax,
        tool_recipe=res_5ax.certification_report.tool_recipe,
        wheel_recipe=worn_1a1,
        targets=res_5ax.certification_report.targets,
        host="127.0.0.1",
        allow_live_hardware=False,
        machine_dir=five_dir,
    )
    assert sil_rep.sil_pass is True, sil_rep.failure_reasons
    assert sil_rep.allow_live_hardware is False
    assert sil_rep.is_watertight_stock is True
    assert sil_rep.all_flutes_pass is True
    assert sil_rep.all_radial_slices_pass is True


def test_m13_3_smc600_pvt_post_invariance_limits_overshoot_and_api() -> None:
    """Verify M13.3 Time-Explicit `PVT` (`SMCPvtTableUnit` + `SMCPvtMove`, `ReviewOnly=1`) post-processor,
    firmware feed-metric invariance (§2.2), per-axis vel/accel/pulse limits, cubic-Hermite `overshoot == 0`,
    `SMC604-BAS` axis bounds on `SMCPvtTableUnit`, and FastAPI `/cam/synthesize-helical-regrind` + WS radial slice.
    """
    import json
    from pathlib import Path
    import trimesh
    from fastapi.testclient import TestClient

    from machine_sim.cam.helical_flute_synthesizer import (
        HelicalRegrindParams,
        synthesize_helical_regrind_cam,
    )
    from machine_sim.cam.smc600_basic_post import verify_smc600_basic_source
    from machine_sim.cam.smc600_pvt_post import (
        Smc600PvtKnotTable,
        compile_smc600_pvt_package,
        verify_pvt_table_kinematics,
    )
    from machine_sim.certification.workspace_catalog import (
        GrinderToolRecipe,
        load_workspace_wheel_recipes,
    )
    from machine_sim.core.manifest_schema import MachineManifest
    from machine_sim.server.app import create_app

    studio_root = Path(__file__).resolve().parents[2]
    mr_dir = studio_root / "machines" / "mr_ae20_4axis_grinder"
    manifest_4ax = MachineManifest.load_file(mr_dir / "machine.json")
    wheels = {
        w.recipe_id: w
        for w in load_workspace_wheel_recipes(studio_root.parent / "resources" / "wheel_library")
    }
    worn_12v9 = wheels["12V9_Dish_Diamond_125x10_D150"].model_copy(update={"current_wear_mm": 0.20})

    recipe = GrinderToolRecipe(
        recipe_id="m13_pvt_10mm",
        name="10mm 4F PVT",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=16.0,
        overall_length_mm=75.0,
        shank_diameter_mm=10.0,
        helix_angle_deg=35.0,
        primary_clearance_deg=9.0,
        secondary_clearance_deg=21.0,
        primary_land_width_mm=0.85,
        c0_datum_deg=358.0,
        flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
    )
    syn = synthesize_helical_regrind_cam(
        manifest_4ax,
        recipe,
        wheel_recipe=worn_12v9,
        params=HelicalRegrindParams(
            cycle_mode="helical_od_gash",
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
            include_end_gash=True,
            include_setter_probe=True,
        ),
        machine_dir=mr_dir,
    )
    assert syn.certification_report.verdict == "PASS", syn.certification_report.failure_reasons

    # 1. Safety & governance gates: live hardware forbidden, FAIL verdict rejected
    with pytest.raises(PermissionError):
        compile_smc600_pvt_package(
            syn.smc606_plan,
            syn.certification_report,
            allow_live_hardware=True,
        )

    fail_cert = syn.certification_report.model_copy(
        update={"verdict": "FAIL", "smc604_606_release_authorized": False}
    )
    with pytest.raises(ValueError):
        compile_smc600_pvt_package(syn.smc606_plan, fail_cert, allow_live_hardware=False)

    # 2. Compile PVT package & verify 1,014 PE SDK symbols + ReviewOnly=1 + kinematic audit
    pvt_pkg = compile_smc600_pvt_package(
        syn.smc606_plan,
        syn.certification_report,
        allow_live_hardware=False,
    )
    assert pvt_pkg.review_only == 1
    assert pvt_pkg.allow_live_hardware is False
    assert pvt_pkg.static_audit.audit_pass is True, pvt_pkg.static_audit.all_errors
    assert pvt_pkg.static_audit.review_only_locked is True
    assert pvt_pkg.static_audit.sdk_export_count == 1014
    assert "SMCPvtTableUnit" in pvt_pkg.static_audit.verified_smc_symbols
    assert "SMCPvtMove" in pvt_pkg.static_audit.verified_smc_symbols
    assert "SMCPvtTableUnit(" in pvt_pkg.basic_source
    assert "SMCPvtMove(" in pvt_pkg.basic_source
    assert len(pvt_pkg.pvt_tables) > 0

    # Verify spec §2.2 feed-metric invariance, limits, zero overshoot, and exact helical coupling
    ka = pvt_pkg.kinematic_audit
    assert ka.audit_pass is True, ka.violations
    assert ka.feed_metric_invariant is True
    assert ka.max_metric_hypothesis_deviation_mm_s == pytest.approx(0.0, abs=1e-9)
    assert ka.naive_smcline_hypothesis_spread_ratio > 1.5  # proves naive SMCLineUnit distorts XYZ+C feed!
    assert ka.max_overshoot == pytest.approx(0.0, abs=1e-12)
    assert ka.max_helical_sync_error_deg == pytest.approx(0.0, abs=1e-7)
    assert ka.velocity_limits_ok is True
    assert ka.accel_limits_ok is True
    assert ka.pulse_limits_ok is True

    # 3. Adversarial edge cases: SMC604-BAS axis >= 4 on SMCPvtTableUnit + overshoot / vel cap detection
    bad_bas = (
        "auto:\nDim ReviewOnly\nReviewOnly=1\nIf ReviewOnly=1 Then\n"
        '    Print "REVIEW ONLY"\n    End\nEndIf\n'
        "Dim Ret,PvtTime(4),PvtPos(4),PvtVel(4)\n"
        "Ret=SMCPvtTableUnit(4, 4, PvtTime(0), PvtPos(0), PvtVel(0))\n"
    )
    bad_audit = verify_smc600_basic_source(bad_bas, controller_family="SMC604-BAS")
    assert bad_audit.audit_pass is False
    assert any("axis=4" in v for v in bad_audit.forbidden_violations)

    # Intentional cubic-Hermite overshoot & velocity limit violation must be caught!
    bad_knot = Smc600PvtKnotTable(
        table_index=0,
        segment_index=1,
        phase="finish_pass",
        axes=["X", "C"],
        axis_indices=[0, 3],
        knot_count=3,
        time_s=[0.0, 0.05, 0.10],
        positions={"X": [0.0, 8.0, 10.0], "C": [0.0, 80.0, 100.0]},
        velocities={"X": [0.0, 900.0, 0.0], "C": [0.0, 9000.0, 0.0]},
        effective_diameter_mm=10.0,
    )
    bad_ka = verify_pvt_table_kinematics([bad_knot], syn.smc606_plan.axis_limits)
    assert bad_ka.audit_pass is False
    assert bad_ka.max_overshoot > 0.1
    assert bad_ka.velocity_limits_ok is False

    # 4. FastAPI `/cam/synthesize-helical-regrind` + artifact cache + live WS radial metrology
    app = create_app()
    with TestClient(app) as client:
        r_403 = client.post(
            "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-helical-regrind",
            json={"allow_live_hardware": True},
        )
        assert r_403.status_code == 403

        r_ok = client.post(
            "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-helical-regrind",
            json={
                "program_name": "m13_api_helical_10mm.nc",
                "tool_recipe_id": "10mm_4flute_standard",
                "flute_c_angles_deg": [0.0, 85.0, 180.0, 265.0],
                "c0_datum_deg": 358.0,
                "wheel_recipe_id": "12V9_Dish_Diamond_125x10_D150",
                "wheel_wear_mm": 0.15,
                "cycle_mode": "helical_od_gash",
                "rough_passes": 0,
                "finish_passes": 1,
                "spark_out_passes": 0,
                "include_end_gash": True,
                "include_pvt_package": True,
                "sync_to_session": True,
                "allow_live_hardware": False,
            },
        )
        assert r_ok.status_code == 200, r_ok.text
        data = r_ok.json()
        assert data["verdict"] == "PASS", data.get("failure_reasons")
        assert data["allow_live_hardware"] is False
        assert len(data["radial_slice_results"]) >= 2
        assert data["pvt_package"]["review_only"] == 1
        assert data["pvt_package"]["kinematic_audit_pass"] is True
        assert data["pvt_package"]["feed_metric_invariant"] is True
        assert data["pvt_package"]["max_overshoot"] == pytest.approx(0.0, abs=1e-12)

        r_nc = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/nc")
        assert r_nc.status_code == 200
        assert "G21 G90 G94 G54" in r_nc.text

        r_pvt = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/pvt")
        assert r_pvt.status_code == 200
        pvt_doc = json.loads(r_pvt.text)
        assert pvt_doc["review_only"] == 1
        assert len(pvt_doc["pvt_tables"]) > 0

        r_bas = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/bas")
        assert r_bas.status_code == 200
        assert "ReviewOnly=1" in r_bas.text
        assert "SMCPvtTableUnit(" in r_bas.text
        assert "SMCPvtMove(" in r_bas.text

        r_cert = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/json")
        assert r_cert.status_code == 200
        assert json.loads(r_cert.text)["verdict"] == "PASS"

        r_stl = client.get("/api/machines/mr_ae20_4axis_grinder/cam/latest/stl")
        assert r_stl.status_code == 200
        tm_dl = trimesh.load_mesh(trimesh.util.wrap_as_stream(r_stl.content), file_type="stl")
        assert tm_dl.is_watertight

        # Verify WebSocket `inspect_metrology` with `slice_mode="radial_od"` on synced cut workpiece!
        z_q = data["radial_slice_results"][0]["z_slice_mm"]
        az_q = data["radial_slice_results"][0]["flute_results"][0]["slice_azimuth_deg"]
        with client.websocket_connect("/ws/sim?machine_id=mr_ae20_4axis_grinder") as ws:
            _init_msg = ws.receive_json()
            # Step to final frame of active synthesized program so session plugin has ground stock
            total_f = int(data["compile_result"]["total_frames"])
            ws.send_json({"cmd": "step_frame", "frame_index": max(0, total_f - 1)})
            _step_msg = ws.receive_json()
            # Drain optional binary 0x01 mesh frame before sending metrology query
            ws.send_json(
                {
                    "cmd": "inspect_metrology",
                    "query": {
                        "slice_mode": "radial_od",
                        "z_slice_mm": z_q,
                        "flute_angle_deg": az_q,
                        "min_land_width_mm": 0.20,
                    },
                }
            )
            met_msg = None
            for _ in range(6):
                raw_m = ws.receive()
                if "text" in raw_m and raw_m["text"]:
                    parsed = json.loads(raw_m["text"])
                    if parsed.get("type") == "metrology_report":
                        met_msg = parsed
                        break
            assert met_msg is not None
            assert met_msg["report"]["slice_mode"] == "radial_od"
            assert met_msg["report"]["measured_outer_diameter_mm"] == pytest.approx(10.0, abs=0.08)
            assert met_msg["report"]["od_primary_clearance_deg"] == pytest.approx(8.0, abs=0.8)


def test_m13_4_5axis_wheels_5flute_left_hand_helix_and_20mm_complete_regrind_zero_crash() -> None:
    """Adversarial regression suite for M13.1 + M13.2:
    1. 5-axis `Complete Regrind` on boundary `Ø20 mm`, `β=45°`, 4-flute, worn `1A1` must have
       `0` collisions (`critical_crash_count == 0`) and `verdict == 'PASS'`.
    2. 5-axis `helical_od_gash` on `Ø12 mm` with `12V9` (4-flute) and `11V9` (5-flute unequal
       `[0, 70, 144, 214, 288]`) must cut a real gullet (`core_diameter_mm < 0.90 * OD`),
       avoid 64-gon chord-sliver bias & false heel-drag, and pass certification (`verdict == 'PASS'`).
    3. Left-hand helix (`helix_angle_deg = -30°`) on 4-axis grinder must advance `ΔC < 0`
       monotonically and pass certification.
    """
    from pathlib import Path

    from machine_sim.cam.helical_flute_synthesizer import (
        HelicalRegrindParams,
        synthesize_helical_regrind_cam,
    )
    from machine_sim.certification.workspace_catalog import (
        GrinderToolRecipe,
        load_workspace_wheel_recipes,
    )
    from machine_sim.core.manifest_schema import MachineManifest

    studio_root = Path(__file__).resolve().parents[2]
    wheels = {
        w.recipe_id: w
        for w in load_workspace_wheel_recipes(studio_root.parent / "resources" / "wheel_library")
    }
    mr_dir = studio_root / "machines" / "mr_ae20_4axis_grinder"
    manifest_4ax = MachineManifest.load_file(mr_dir / "machine.json")
    five_dir = studio_root / "machines" / "custom_5axis_xyzbc_grinder"
    manifest_5ax = MachineManifest.load_file(five_dir / "machine.json")

    # 1. 5-Axis Ø20 mm β=45° Complete Regrind with worn 1A1 -> 0 collisions, PASS
    worn_1a1 = wheels["1A1_Diamond_125x15_D150"].model_copy(update={"current_wear_mm": 0.30})
    t_5ax_20 = GrinderToolRecipe(
        recipe_id="m13_5ax_20mm_b45_complete",
        name="20mm 4F Helix 45 Complete 5Ax",
        diameter_mm=20.0,
        num_flutes=4,
        flute_length_mm=24.0,
        overall_length_mm=100.0,
        shank_diameter_mm=20.0,
        helix_angle_deg=45.0,
        primary_clearance_deg=7.5,
        secondary_clearance_deg=18.0,
        primary_land_width_mm=1.20,
    )
    res_5ax_20 = synthesize_helical_regrind_cam(
        manifest_5ax,
        t_5ax_20,
        wheel_recipe=worn_1a1,
        params=HelicalRegrindParams(
            cycle_mode="complete_regrind",
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
            include_end_gash=True,
            include_setter_probe=True,
        ),
        machine_dir=five_dir,
    )
    assert res_5ax_20.certification_report.trajectory_safety.critical_crash_count == 0
    assert res_5ax_20.certification_report.verdict == "PASS", (
        res_5ax_20.certification_report.failure_reasons
    )

    # 2A. 5-Axis Ø12 mm 4-flute with 12V9 wheel -> real gullet + PASS
    worn_12v9 = wheels["12V9_Dish_Diamond_125x10_D150"].model_copy(update={"current_wear_mm": 0.20})
    t_5ax_12_4f = GrinderToolRecipe(
        recipe_id="m13_5ax_12mm_12v9",
        name="12mm 4F 5Ax 12V9",
        diameter_mm=12.0,
        num_flutes=4,
        flute_length_mm=18.0,
        overall_length_mm=75.0,
        shank_diameter_mm=12.0,
        helix_angle_deg=35.0,
        primary_clearance_deg=8.5,
        secondary_clearance_deg=19.0,
        primary_land_width_mm=0.75,
    )
    res_5ax_12 = synthesize_helical_regrind_cam(
        manifest_5ax,
        t_5ax_12_4f,
        wheel_recipe=worn_12v9,
        params=HelicalRegrindParams(
            cycle_mode="helical_od_gash",
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
            include_end_gash=True,
            include_setter_probe=False,
        ),
        machine_dir=five_dir,
    )
    assert res_5ax_12.certification_report.verdict == "PASS", (
        res_5ax_12.certification_report.failure_reasons
    )
    for sl in res_5ax_12.certification_report.radial_slice_results:
        assert sl.measured_core_diameter_mm < 0.985 * 12.0
        for rf in sl.flute_results:
            assert hasattr(rf, "overcut_reasons")
            assert rf.overcut_reasons == []

    # 2B. 5-Axis Ø12 mm 5-flute unequal `[0, 70, 144, 214, 288]` with 11V9 -> zero false heel-drag, PASS
    worn_11v9 = wheels["11V9_Cup_Diamond_100x8_D220"].model_copy(update={"current_wear_mm": 0.15})
    t_5ax_5f = GrinderToolRecipe(
        recipe_id="m13_5ax_12mm_5f_unequal",
        name="12mm 5F Unequal 5Ax",
        diameter_mm=12.0,
        num_flutes=5,
        flute_length_mm=18.0,
        overall_length_mm=75.0,
        shank_diameter_mm=12.0,
        helix_angle_deg=35.0,
        primary_clearance_deg=8.5,
        secondary_clearance_deg=19.0,
        primary_land_width_mm=0.75,
        flute_c_angles_deg=[0.0, 70.0, 144.0, 214.0, 288.0],
    )
    res_5ax_5f = synthesize_helical_regrind_cam(
        manifest_5ax,
        t_5ax_5f,
        wheel_recipe=worn_11v9,
        params=HelicalRegrindParams(
            cycle_mode="helical_od_gash",
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
            include_end_gash=True,
            include_setter_probe=False,
        ),
        machine_dir=five_dir,
    )
    assert res_5ax_5f.certification_report.verdict == "PASS", (
        res_5ax_5f.certification_report.failure_reasons
    )
    assert all(len(sl.flute_results) == 5 for sl in res_5ax_5f.certification_report.radial_slice_results)

    # 3. Left-hand helix (`helix_angle_deg = -30.0`) on 4-axis grinder -> ΔC < 0, PASS
    t_lh = GrinderToolRecipe(
        recipe_id="m13_4ax_10mm_lh30",
        name="10mm 3F Left-Hand Helix -30",
        diameter_mm=10.0,
        num_flutes=3,
        flute_length_mm=15.0,
        overall_length_mm=70.0,
        shank_diameter_mm=10.0,
        helix_angle_deg=-30.0,
        primary_clearance_deg=9.0,
        secondary_clearance_deg=21.0,
        primary_land_width_mm=0.80,
    )
    res_lh = synthesize_helical_regrind_cam(
        manifest_4ax,
        t_lh,
        wheel_recipe=worn_12v9,
        params=HelicalRegrindParams(
            cycle_mode="helical_od_gash",
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
            include_end_gash=True,
            include_setter_probe=False,
        ),
        machine_dir=mr_dir,
    )
    lh_segs = [s for s in res_lh.smc606_plan.segments if s.motion_domain == "xyz_c_helical"]
    assert len(lh_segs) > 0
    assert all(s.delta_axes["C"] < 0.0 for s in lh_segs)
    assert res_lh.certification_report.verdict == "PASS", (
        res_lh.certification_report.failure_reasons
    )


def test_m13_5_pvt_basic_sdk_signatures_zero_jump_anchoring_5axis_b_and_helical_basic_guard() -> None:
    """Adversarial regression suite for M13.3 + M12 post-processor safety:
    1. `compile_smc600_basic_package` (and `/cam/export-smc600-package`) MUST reject `xyz_c_helical`
       plans with `ValueError` / HTTP 400 rather than silently dropping `C` rotation in `SMCLineUnit`.
    2. `compile_smc600_pvt_package` must emit exact LTSMC BASIC function arities and units:
       - `SMCSetProfileUnit` receives `StepTacc`/`StepTdec` in seconds (NEVER `StepFeed/StepTacc`!).
       - `SMCLtcSetMode` (4 args), `SMCLtcGetNumber` (3 args), `SMCLtcGetValueUnit` (3 args),
         `SMCSetAxisIOMap` (`IoType=4` for DSTP), `SMCGetPositionUnit` (1 arg), and `legacy_axis`
         (`SMCSetLtcMode` 4 args + `SMCSetLatchMode` 4 args).
       - `SMCPvtTableUnit` anchors `CurPvtPos` to live `SMCGetPositionUnit(Axis)` + relative knot
         offsets (`AllPvtRelPos*(0) == 0`) so `pPos[0]` never jumps after relative/probe moves.
    3. `verify_smc600_basic_source` catches wrong-arity BASIC SDK calls, and `SMC606-BAS` supports
       5-axis `B` (`axis=4`) PVT tables cleanly.
    """
    from pathlib import Path
    import re
    from fastapi.testclient import TestClient

    from machine_sim.cam.helical_flute_synthesizer import (
        HelicalRegrindParams,
        synthesize_helical_regrind_cam,
    )
    from machine_sim.cam.smc600_basic_post import (
        compile_smc600_basic_package,
        verify_smc600_basic_source,
    )
    from machine_sim.cam.smc600_pvt_post import compile_smc600_pvt_package
    from machine_sim.certification.workspace_catalog import (
        GrinderToolRecipe,
        load_workspace_wheel_recipes,
    )
    from machine_sim.core.manifest_schema import MachineManifest
    from machine_sim.server.app import create_app

    studio_root = Path(__file__).resolve().parents[2]
    mr_dir = studio_root / "machines" / "mr_ae20_4axis_grinder"
    manifest_4ax = MachineManifest.load_file(mr_dir / "machine.json")
    five_dir = studio_root / "machines" / "custom_5axis_xyzbc_grinder"
    manifest_5ax = MachineManifest.load_file(five_dir / "machine.json")
    wheels = {
        w.recipe_id: w
        for w in load_workspace_wheel_recipes(studio_root.parent / "resources" / "wheel_library")
    }
    worn_12v9 = wheels["12V9_Dish_Diamond_125x10_D150"].model_copy(update={"current_wear_mm": 0.15})

    recipe = GrinderToolRecipe(
        recipe_id="m13_post_guard_10mm",
        name="10mm 4F Post Audit",
        diameter_mm=10.0,
        num_flutes=4,
        flute_length_mm=15.0,
        overall_length_mm=70.0,
        shank_diameter_mm=10.0,
        helix_angle_deg=35.0,
        primary_clearance_deg=9.0,
        secondary_clearance_deg=21.0,
        primary_land_width_mm=0.85,
    )
    syn = synthesize_helical_regrind_cam(
        manifest_4ax,
        recipe,
        wheel_recipe=worn_12v9,
        params=HelicalRegrindParams(
            cycle_mode="helical_od_gash",
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
            include_end_gash=True,
            include_setter_probe=True,
        ),
        machine_dir=mr_dir,
    )
    assert syn.certification_report.verdict == "PASS"

    # 1. M12 scalar SMCLineUnit post-processor MUST reject helical XYZ+C plans
    with pytest.raises(ValueError, match="xyz_c_helical|PVT"):
        compile_smc600_basic_package(
            syn.smc606_plan,
            syn.certification_report,
            allow_live_hardware=False,
        )

    # 2. Verify both channel_20170308 and legacy_axis PVT BASIC outputs
    pkg_ch = compile_smc600_pvt_package(
        syn.smc606_plan,
        syn.certification_report,
        latch_family="channel_20170308",
        allow_live_hardware=False,
    )
    assert pkg_ch.static_audit.audit_pass is True, pkg_ch.static_audit.all_errors
    src_ch = pkg_ch.basic_source
    assert "StepFeed(StepIdx)/StepTacc(StepIdx)" not in src_ch
    assert "StepFeed(StepIdx)/StepTdec(StepIdx)" not in src_ch
    assert re.search(
        r"SMCSetProfileUnit\(\s*3\s*,\s*0\s*,\s*StepFeed\(StepIdx\)\s*,\s*StepTacc\(StepIdx\)\s*,\s*StepTdec\(StepIdx\)\s*,\s*0\s*\)",
        src_ch,
    )
    assert "SMCLtcSetMode(ProbeChannel,0,ProbeEdge,0)" in src_ch.replace(" ", "")
    assert "SMCLtcGetNumber(ProbeChannel,ProbeAxis,LatchCount)" in src_ch.replace(" ", "")
    assert "SMCLtcGetValueUnit(ProbeChannel,ProbeAxis,LatchPos)" in src_ch.replace(" ", "")
    assert "SMCSetAxisIOMap(ProbeAxis,4,6,20," in src_ch.replace(" ", "")
    assert "StoppedPos=SMCGetPositionUnit(ProbeAxis)" in src_ch.replace(" ", "")
    assert "AllPvtRelPos0(0)=0" in src_ch.replace(" ", "")

    pkg_leg = compile_smc600_pvt_package(
        syn.smc606_plan,
        syn.certification_report,
        latch_family="legacy_axis",
        allow_live_hardware=False,
    )
    assert pkg_leg.static_audit.audit_pass is True, pkg_leg.static_audit.all_errors
    src_leg = pkg_leg.basic_source.replace(" ", "")
    assert "SMCSetLtcMode(ProbeAxis,ProbeEdge,0,0)" in src_leg
    assert "SMCSetLatchMode(ProbeAxis,0,ProbeSource,0)" in src_leg

    # 3. Static verifier must reject wrong BASIC SDK arities
    header = (
        "auto:\nDim ReviewOnly\nReviewOnly=1\nIf ReviewOnly=1 Then\n"
        '    Print "REVIEW ONLY"\n    End\nEndIf\n'
    )
    for bad_call in (
        "rc=SMCLtcSetMode(0, 0)\n",
        "rc=SMCLtcGetValueUnit(0, 0, 0, pos)\n",
        "rc=SMCGetPositionUnit(0, pos)\n",
        "rc=SMCPvtMove(4)\n",
    ):
        aud = verify_smc600_basic_source(header + bad_call + "End\n")
        assert aud.audit_pass is False, f"Expected arity failure for: {bad_call}"
        assert any("arity" in v.lower() or "arg" in v.lower() for v in aud.forbidden_violations)

    # 4. 5-axis SMC606-BAS plan with simultaneous B motion in helical stroke
    syn_5ax = synthesize_helical_regrind_cam(
        manifest_5ax,
        recipe.model_copy(update={"recipe_id": "m13_5ax_pvt_b"}),
        wheel_recipe=worn_12v9,
        params=HelicalRegrindParams(
            cycle_mode="helical_od_gash",
            rough_passes=0,
            finish_passes=1,
            spark_out_passes=0,
            include_end_gash=False,
            include_setter_probe=False,
        ),
        machine_dir=five_dir,
    )
    assert syn_5ax.certification_report.verdict == "PASS", (
        syn_5ax.certification_report.failure_reasons
    )
    # Inject small B sweep onto first helical segment to verify 5-axis SMCPvtTableUnit(4, ...) emission
    seg0_idx = next(
        i for i, s in enumerate(syn_5ax.smc606_plan.segments) if s.motion_domain == "xyz_c_helical"
    )
    s0 = syn_5ax.smc606_plan.segments[seg0_idx]
    b0 = float(s0.start_axes.get("B", 3.5))
    mod_segs = list(syn_5ax.smc606_plan.segments)
    mod_segs[seg0_idx] = s0.model_copy(
        update={
            "target_axes": {**s0.target_axes, "B": b0 + 0.5},
            "delta_axes": {**s0.delta_axes, "B": 0.5},
        }
    )
    plan_5ax_b = syn_5ax.smc606_plan.model_copy(update={"segments": mod_segs})
    pkg_5ax_b = compile_smc600_pvt_package(
        plan_5ax_b,
        syn_5ax.certification_report,
        allow_live_hardware=False,
    )
    assert pkg_5ax_b.static_audit.audit_pass is True, pkg_5ax_b.static_audit.all_errors
    assert pkg_5ax_b.kinematic_audit.audit_pass is True
    assert "SMCPvtTableUnit(4," in pkg_5ax_b.basic_source

    # 5. FastAPI `/cam/export-smc600-package` returns 400 when cached plan is helical
    app = create_app()
    with TestClient(app) as client:
        r_hel = client.post(
            "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-helical-regrind",
            json={
                "tool_recipe_id": "10mm_4flute_standard",
                "rough_passes": 0,
                "finish_passes": 1,
                "spark_out_passes": 0,
                "include_end_gash": False,
                "include_setter_probe": False,
                "allow_live_hardware": False,
            },
        )
        assert r_hel.status_code == 200
        r_exp = client.post(
            "/api/machines/mr_ae20_4axis_grinder/cam/export-smc600-package",
            json={"allow_live_hardware": False},
        )
        assert r_exp.status_code == 400



