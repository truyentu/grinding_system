"""M15 TDD Suite — Fluting-from-Solid & Core-Taper CAM, Radial Rake / Gullet Metrology & Multi-Wheel Manufacturing."""

from __future__ import annotations

import math
from typing import List, Sequence, Tuple

import manifold3d as m3d
import numpy as np
import pytest

from machine_sim.certification.grinder_cert_gate import (
    CertificationTargets,
    evaluate_radial_slices_for_plugin,
)
from machine_sim.certification.workspace_catalog import GrinderToolRecipe
from machine_sim.core.manifest_schema import CylinderGeometrySpec, MachineManifest
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin


def _build_analytical_fluted_manifold(
    *,
    diameter_mm: float = 10.0,
    length_mm: float = 30.0,
    flute_angles_deg: Sequence[float] = (0.0, 90.0, 180.0, 270.0),
    radial_rake_deg: float = 10.0,
    core_start_mm: float = 5.6,
    core_end_mm: float = 5.6,
    z_start_mm: float = 6.0,
    z_end_mm: float = 28.0,
    od_primary_deg: float = 8.0,
    od_land_mm: float = 0.85,
    hook_pocket_undercut_mm: float = 0.0,
    breach_center: bool = False,
    n_z_layers: int = 24,
) -> m3d.Manifold:
    """Construct an exact analytical 3D extruded/lofted fluted end-mill manifold for ground-truth metrology tests."""
    r_od = 0.5 * diameter_mm
    blank = m3d.Manifold.cylinder(length_mm, r_od, r_od, 128)

    # Subtract precise prism wedges per axial slab & per flute
    flutes_sorted = [float(a) % 360.0 for a in flute_angles_deg]
    n_flutes = len(flutes_sorted)
    order = sorted(range(n_flutes), key=lambda idx: flutes_sorted[idx])
    sorted_angs = [flutes_sorted[i] for i in order]

    sub_parts: List[m3d.Manifold] = []
    dz = (z_end_mm - z_start_mm) / float(n_z_layers)
    gamma_rad = math.radians(radial_rake_deg)

    for k in range(n_z_layers):
        za = z_start_mm + k * dz
        zb = za + dz + 1e-3
        z_mid = 0.5 * (za + zb)
        # core_start_mm at z_end_mm (tip), core_end_mm at z_start_mm (shank)
        frac_from_tip = max(0.0, min(1.0, (z_end_mm - z_mid) / max(1e-6, z_end_mm - z_start_mm)))
        r_core = 0.5 * (core_start_mm + frac_from_tip * (core_end_mm - core_start_mm))
        if breach_center:
            r_core = -0.6

        for pos_i, th_deg in enumerate(sorted_angs):
            prev_deg = sorted_angs[(pos_i - 1) % n_flutes]
            pitch_prev = (th_deg - prev_deg) % 360.0
            if pitch_prev <= 1e-6:
                pitch_prev = 360.0

            phi = math.radians(th_deg)
            e_v = np.array([math.cos(phi), math.sin(phi)], dtype=np.float64)
            e_u = np.array([-math.sin(phi), math.cos(phi)], dtype=np.float64)

            # In local (u, v): cutting edge apex is (0, r_od).
            # Rake face plunges inward to v_floor = r_core along u = (r_od - v) * tan(gamma_rad):
            #   +gamma_rad -> u > 0 (hooks into +u tooth wedge!)
            #   -gamma_rad -> u < 0 (slopes into -u gullet!)
            depth = r_od - max(0.2, r_core)
            u_floor = depth * math.tan(gamma_rad)
            v_floor = r_core

            # Exact non-convex 2D gullet polygon extruded via m3d.CrossSection (no convex-hull bridging):
            # 1. Start in air along rake ray extension `(u_air_rk, v_air_rk)` -> `(0, r_od)` -> `(u_floor, v_floor)`
            # 2. Trace circular core floor arc at exact radius `r_core` across gullet
            # 3. Exit to outer air before preceding flute's OD land
            heel_ang_rad = math.radians(
                max(22.0, pitch_prev - math.degrees(od_land_mm / r_od) - 10.0)
            )
            pts_uv: List[Tuple[float, float]] = [
                (-0.9 * math.tan(gamma_rad), r_od + 0.9),
                (0.0, r_od),
            ]
            if hook_pocket_undercut_mm > 1e-6:
                pts_uv.append((hook_pocket_undercut_mm, r_od - 0.35))

            if breach_center:
                pts_uv.extend(
                    [
                        (0.4, -0.7),
                        (-1.2, -0.7),
                    ]
                )
            else:
                r_c_pos = max(0.35, r_core)
                v_floor_exact = math.sqrt(max(0.05, r_c_pos * r_c_pos - u_floor * u_floor))
                # Keep exact rake angle line from (0, r_od) until hitting circle r = r_c_pos:
                # Solve |(s*sin(gamma), r_od - s*cos(gamma))|^2 = r_c_pos^2:
                b_q = -2.0 * r_od * math.cos(gamma_rad)
                c_q = r_od * r_od - r_c_pos * r_c_pos
                disc_q = max(0.0, b_q * b_q - 4.0 * c_q)
                s_hit = 0.5 * (-b_q - math.sqrt(disc_q))
                u_rk_end = s_hit * math.sin(gamma_rad)
                v_rk_end = r_od - s_hit * math.cos(gamma_rad)
                psi_rk_end = math.atan2(u_rk_end, v_rk_end)
                psi_heel_in = -0.72 * heel_ang_rad
                for k_arc in range(9):
                    t_a = k_arc / 8.0
                    ang_a = psi_rk_end + t_a * (psi_heel_in - psi_rk_end)
                    pts_uv.append((r_c_pos * math.sin(ang_a), r_c_pos * math.cos(ang_a)))

            u_exit_od = -(r_od + 1.2) * math.sin(heel_ang_rad)
            v_exit_od = (r_od + 1.2) * math.cos(heel_ang_rad)
            u_mid_air = -(r_od + 1.8) * math.sin(0.45 * heel_ang_rad)
            v_mid_air = (r_od + 1.8) * math.cos(0.45 * heel_ang_rad)
            pts_uv.extend([(u_exit_od, v_exit_od), (u_mid_air, v_mid_air)])

            pts_xy = [
                (float(u * e_u[0] + v * e_v[0]), float(u * e_u[1] + v * e_v[1]))
                for (u, v) in pts_uv
            ]
            # Ensure positive CCW area for m3d.CrossSection
            area2 = sum(
                pts_xy[i][0] * pts_xy[(i + 1) % len(pts_xy)][1]
                - pts_xy[(i + 1) % len(pts_xy)][0] * pts_xy[i][1]
                for i in range(len(pts_xy))
            )
            if area2 < 0.0:
                pts_xy.reverse()
            cs_gul = m3d.CrossSection([pts_xy])
            sub_parts.append(cs_gul.extrude(zb - za).translate([0.0, 0.0, za]))

            # Also cut primary OD relief facet on `+u` side of cutting edge `(0, r_od) -> (od_land_mm, v_land)`
            if od_primary_deg > 0.0:
                dv_land = od_land_mm * math.tan(math.radians(od_primary_deg))
                rel_uv = [
                    (0.0, r_od),
                    (od_land_mm * 1.4, r_od - dv_land * 1.4),
                    (od_land_mm * 1.4, r_od + 0.9),
                    (0.0, r_od + 0.9),
                ]
                rel_xy = [u * e_u + v * e_v for (u, v) in rel_uv]
                r_verts3 = np.vstack(
                    [
                        np.column_stack([rel_xy, np.full(len(rel_xy), za)]),
                        np.column_stack([rel_xy, np.full(len(rel_xy), zb)]),
                    ]
                )
                sub_parts.append(
                    m3d.Manifold.hull_points(np.ascontiguousarray(r_verts3, dtype=np.float64))
                )

    return m3d.Manifold.batch_boolean([blank, *sub_parts], m3d.OpType.Subtract)


def _make_plugin_with_stock(
    stock_mf: m3d.Manifold,
    *,
    diameter_mm: float = 10.0,
    length_mm: float = 30.0,
) -> GrindingSubtractivePlugin:
    dummy_wheel = m3d.Manifold.cylinder(10.0, 50.0, 50.0, 64)
    wheel_spec = CylinderGeometrySpec(type="cylinder", radius=50.0, length=10.0)
    plug = GrindingSubtractivePlugin(dummy_wheel, wheel_spec=wheel_spec)
    plug.initialize_workpiece(
        {
            "diameter_mm": diameter_mm,
            "length_mm": length_mm,
            "stickout_mm": length_mm,
        }
    )
    plug._stock = stock_mf
    plug._remaining_volume_mm3 = float(stock_mf.volume())
    plug._removed_volume_mm3 = max(0.0, plug._initial_volume_mm3 - plug._remaining_volume_mm3)
    return plug


class TestM15Cycle1RakeCoreTaperAndGulletMetrology:
    """M15.2 analytical ground-truth verification of radial rake, core taper, gullet area & defect gates."""

    @pytest.mark.parametrize("target_rake_deg", [-5.0, 0.0, 10.0, 16.0])
    def test_analytical_radial_rake_angle_positive_zero_and_negative(
        self,
        target_rake_deg: float,
    ) -> None:
        stock = _build_analytical_fluted_manifold(
            diameter_mm=10.0,
            flute_angles_deg=[0.0, 90.0, 180.0, 270.0],
            radial_rake_deg=target_rake_deg,
            core_start_mm=5.6,
            core_end_mm=5.6,
        )
        plug = _make_plugin_with_stock(stock, diameter_mm=10.0)

        met = plug.inspect_result(
            {
                "slice_mode": "flute_gullet",
                "z_slice_mm": 17.0,
                "flute_angle_deg": 90.0,
                "nominal_diameter_mm": 10.0,
                "pitch_span_deg": 90.0,
            }
        )
        assert met["slice_mode"] == "flute_gullet"
        assert met["measured_radial_rake_deg"] == pytest.approx(target_rake_deg, abs=0.45)
        assert met["measured_core_diameter_mm"] == pytest.approx(5.6, abs=0.15)
        assert met["web_thickness_ratio"] == pytest.approx(0.56, abs=0.02)
        assert met["gullet_area_mm2"] > 3.5
        assert met["open_core_defect"] is False
        assert met["rake_hook_overcut"] is False
        assert len(met["rake_profile_2d"]) >= 2

    def test_axial_core_taper_schedule_and_unequal_pitch_gullet_area_conservation(
        self,
    ) -> None:
        unequal_flutes = [0.0, 85.0, 180.0, 265.0]
        stock = _build_analytical_fluted_manifold(
            diameter_mm=12.0,
            length_mm=32.0,
            flute_angles_deg=unequal_flutes,
            radial_rake_deg=8.0,
            core_start_mm=6.0,  # near tip z=28
            core_end_mm=8.4,    # near shank z=6
            z_start_mm=6.0,
            z_end_mm=28.0,
        )
        plug = _make_plugin_with_stock(stock, diameter_mm=12.0, length_mm=32.0)

        # Near shank (z = 9.0 mm): larger core -> smaller gullet area
        met_shank = plug.inspect_radial_cross_section(
            {
                "z_slice_mm": 9.0,
                "flute_angle_deg": 0.0,
                "nominal_diameter_mm": 12.0,
                "flute_angles_at_slice_deg": unequal_flutes,
            }
        )
        # Near tip (z = 25.0 mm): smaller core -> larger gullet area
        met_tip = plug.inspect_radial_cross_section(
            {
                "z_slice_mm": 25.0,
                "flute_angle_deg": 0.0,
                "nominal_diameter_mm": 12.0,
                "flute_angles_at_slice_deg": unequal_flutes,
            }
        )
        assert met_shank["measured_core_diameter_mm"] > met_tip["measured_core_diameter_mm"] + 1.2
        assert met_tip["gullet_area_mm2"] > met_shank["gullet_area_mm2"] + 1.0
        assert met_shank["web_thickness_ratio"] > met_tip["web_thickness_ratio"] + 0.10

        # Sum of per-flute gullet areas across unequal flutes equals total_chip_space_area_mm2
        per_flute_areas = []
        for fl_ang in unequal_flutes:
            m_fl = plug.inspect_radial_cross_section(
                {
                    "z_slice_mm": 17.0,
                    "flute_angle_deg": fl_ang,
                    "nominal_diameter_mm": 12.0,
                    "flute_angles_at_slice_deg": unequal_flutes,
                }
            )
            per_flute_areas.append(float(m_fl["gullet_area_mm2"]))

        # Narrow 85-deg sectors (flute 85 deg and 265 deg) have smaller gullet area than 95-deg sectors (180 deg and 0 deg)
        assert per_flute_areas[1] < per_flute_areas[2]
        assert per_flute_areas[3] < per_flute_areas[0]
        assert sum(per_flute_areas) == pytest.approx(
            float(m_fl["total_chip_space_area_mm2"]), abs=0.25
        )

    def test_open_core_and_rake_hook_overcut_defects_detected(self) -> None:
        # 1. Breached center web -> open_core_defect
        open_core_mf = _build_analytical_fluted_manifold(
            diameter_mm=10.0,
            flute_angles_deg=[0.0, 180.0],
            radial_rake_deg=8.0,
            breach_center=True,
        )
        plug_open = _make_plugin_with_stock(open_core_mf, diameter_mm=10.0)
        met_open = plug_open.inspect_result(
            {
                "slice_mode": "flute_gullet",
                "z_slice_mm": 17.0,
                "flute_angle_deg": 0.0,
                "nominal_diameter_mm": 10.0,
            }
        )
        assert met_open["open_core_defect"] is True
        assert met_open["overcut_detected"] is True
        assert met_open["undercut_detected"] is True

        # 2. Severe hook pocket undercut beneath cutting edge -> rake_hook_overcut
        hook_overcut_mf = _build_analytical_fluted_manifold(
            diameter_mm=10.0,
            flute_angles_deg=[0.0, 90.0, 180.0, 270.0],
            radial_rake_deg=12.0,
            hook_pocket_undercut_mm=0.55,
        )
        plug_hook = _make_plugin_with_stock(hook_overcut_mf, diameter_mm=10.0)
        met_hook = plug_hook.inspect_result(
            {
                "slice_mode": "flute_gullet",
                "z_slice_mm": 17.0,
                "flute_angle_deg": 0.0,
                "nominal_diameter_mm": 10.0,
                "max_rake_hook_deg": 22.0,
            }
        )
        assert met_hook["rake_hook_overcut"] is True
        assert met_hook["overcut_detected"] is True

    def test_certification_radial_slices_evaluate_rake_and_core_taper_schedule(
        self,
    ) -> None:
        from pathlib import Path

        studio_root = Path(__file__).resolve().parents[2]
        manifest = MachineManifest.model_validate_json(
            (studio_root / "machines/custom_5axis_xyzbc_grinder/machine.json").read_text(
                encoding="utf-8"
            )
        )
        recipe = GrinderToolRecipe(
            recipe_id="test_10mm_taper",
            name="10mm 4F Core Taper",
            diameter_mm=10.0,
            num_flutes=4,
            flute_length_mm=22.0,
            overall_length_mm=75.0,
            stickout_mm=30.0,
            helix_angle_deg=0.0,
            flute_c_angles_deg=[0.0, 90.0, 180.0, 270.0],
        )
        stock = _build_analytical_fluted_manifold(
            diameter_mm=10.0,
            length_mm=30.0,
            flute_angles_deg=[0.0, 90.0, 180.0, 270.0],
            radial_rake_deg=11.0,
            core_start_mm=5.4,
            core_end_mm=6.6,
            z_start_mm=6.0,
            z_end_mm=28.0,
        )
        plug = _make_plugin_with_stock(stock, diameter_mm=10.0, length_mm=30.0)

        targets = CertificationTargets(
            check_endface_metrology=False,
            check_radial_metrology=True,
            check_flute_gullet_metrology=True,
            check_od_relief_on_radial_slice=False,
            radial_z_slices_mm=[10.0, 24.0],
            radial_flute_c_at_z_start_deg=[0.0, 90.0, 180.0, 270.0],
            radial_z_start_mm=6.0,
            radial_helix_angle_deg=0.0,
            radial_workhead_top_azimuth_deg=180.0,
            target_outer_diameter_mm=10.0,
            target_radial_rake_deg=11.0,
            radial_rake_tol_deg=1.0,
            core_diameter_start_mm=5.4,
            core_diameter_end_mm=6.6,
            z_core_start_mm=28.0,
            z_core_end_mm=6.0,
            core_diameter_tol_mm=0.25,
            min_gullet_area_mm2=2.5,
        )
        slices = evaluate_radial_slices_for_plugin(plug, manifest, recipe, targets)
        assert len(slices) == 2
        assert all(s.slice_pass for s in slices)
        assert slices[0].expected_core_diameter_mm == pytest.approx(
            5.4 + (28.0 - 10.0) / 22.0 * (6.6 - 5.4), abs=0.02
        )
        assert slices[1].expected_core_diameter_mm == pytest.approx(
            5.4 + (28.0 - 24.0) / 22.0 * (6.6 - 5.4), abs=0.02
        )
        assert all(
            f.radial_rake_pass and f.gullet_area_pass and (not f.open_core_defect)
            for s in slices
            for f in s.flute_results
        )


class TestM15Cycle2FlutingFromSolidAndMultiWheelCam:
    """M15.1 + M15.2 TDD verification of Fluting-from-Solid CAM, Multi-Wheel Complete Tool & 127.0.0.1 SIL."""

    def test_5axis_fluting_from_solid_rake_range_core_taper_unequal_flutes_and_wear(
        self,
    ) -> None:
        from pathlib import Path

        from machine_sim.cam.fluting_from_solid_synthesizer import (
            FlutingFromSolidParams,
            synthesize_fluting_from_solid_cam,
        )
        from machine_sim.certification.workspace_catalog import load_workspace_wheel_recipes

        studio_root = Path(__file__).resolve().parents[2]
        m5 = MachineManifest.model_validate_json(
            (studio_root / "machines/custom_5axis_xyzbc_grinder/machine.json").read_text(
                encoding="utf-8"
            )
        )
        wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes()}
        worn_1a1 = wheels["1A1_Diamond_125x15_D150"].model_copy(
            update={"current_wear_mm": 0.65}
        )

        # Unequal 4-flute [0, 85, 180, 265] + C0=358.0 deg (monotonic positive unwrap!), +12 deg rake, core taper
        recipe = GrinderToolRecipe(
            recipe_id="m15_10mm_unequal_taper",
            name="10mm 4F Unequal Fluting-from-Solid",
            diameter_mm=10.0,
            num_flutes=4,
            flute_length_mm=18.0,
            overall_length_mm=72.0,
            stickout_mm=28.0,
            helix_angle_deg=35.0,
            c0_datum_deg=358.0,
            flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
        )
        params = FlutingFromSolidParams(
            cycle_mode="fluting_from_solid",
            target_radial_rake_deg=12.0,
            core_diameter_start_mm=5.8,
            core_diameter_end_mm=6.6,
            rough_passes=1,
            finish_passes=1,
            spark_out_passes=1,
            include_setter_probe=True,
        )
        res = synthesize_fluting_from_solid_cam(
            m5,
            recipe,
            fluting_wheel_recipe=worn_1a1,
            params=params,
        )
        assert res.certification_report.verdict == "PASS"
        assert res.certification_report.allow_live_hardware is False
        assert res.certification_report.subtractive_summary.is_watertight_stl is True
        assert res.smc606_plan.unwrapped_flute_c_deg == [358.0, 443.0, 538.0, 623.0]
        assert "-2." not in res.gcode_text
        slices = res.certification_report.radial_slice_results
        assert len(slices) >= 2
        # Core near shank (lower z_slice) is thicker than core near tip (higher z_slice)
        s_sorted = sorted(slices, key=lambda s: s.z_slice_mm)
        assert s_sorted[0].measured_core_diameter_mm > s_sorted[-1].measured_core_diameter_mm + 0.25
        for sl in slices:
            assert sl.slice_pass is True
            for fl in sl.flute_results:
                assert fl.measured_radial_rake_deg == pytest.approx(12.0, abs=1.35)
                assert fl.open_core_defect is False
                assert fl.rake_hook_overcut is False

    @pytest.mark.parametrize(
        "diam_mm,num_flutes,rake_deg,wheel_id",
        [
            (4.0, 2, -5.0, "12V9_Dish_Diamond_125x10_D150"),
            (20.0, 4, 18.0, "11V9_Cup_Diamond_100x8_D220"),
        ],
    )
    def test_boundary_diameters_4mm_to_20mm_and_negative_to_high_positive_rake(
        self,
        diam_mm: float,
        num_flutes: int,
        rake_deg: float,
        wheel_id: str,
    ) -> None:
        from pathlib import Path

        from machine_sim.cam.fluting_from_solid_synthesizer import (
            FlutingFromSolidParams,
            synthesize_fluting_from_solid_cam,
        )
        from machine_sim.certification.workspace_catalog import load_workspace_wheel_recipes

        studio_root = Path(__file__).resolve().parents[2]
        m5 = MachineManifest.model_validate_json(
            (studio_root / "machines/custom_5axis_xyzbc_grinder/machine.json").read_text(
                encoding="utf-8"
            )
        )
        wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes()}
        fl_len = max(8.0, min(22.0, 1.4 * diam_mm))
        stickout = fl_len + 9.0
        recipe = GrinderToolRecipe(
            recipe_id=f"m15_d{int(diam_mm)}_{num_flutes}f",
            name=f"D{int(diam_mm)} {num_flutes}F Blank",
            diameter_mm=diam_mm,
            shank_diameter_mm=diam_mm,
            num_flutes=num_flutes,
            flute_length_mm=fl_len,
            overall_length_mm=max(50.0, stickout + 30.0),
            stickout_mm=stickout,
            helix_angle_deg=32.0,
        )
        res = synthesize_fluting_from_solid_cam(
            m5,
            recipe,
            fluting_wheel_recipe=wheels[wheel_id],
            params=FlutingFromSolidParams(
                cycle_mode="fluting_from_solid",
                target_radial_rake_deg=rake_deg,
                core_taper_deg=0.8,
                rough_passes=1,
                finish_passes=1,
                spark_out_passes=0,
            ),
        )
        assert res.certification_report.verdict == "PASS"
        for sl in res.certification_report.radial_slice_results:
            for fl in sl.flute_results:
                assert fl.measured_radial_rake_deg == pytest.approx(rake_deg, abs=1.5)

    def test_4axis_mr_ae20_fluting_from_solid_and_coaxial_guard(self) -> None:
        from pathlib import Path

        from machine_sim.cam.fluting_from_solid_synthesizer import (
            FlutingFromSolidParams,
            synthesize_fluting_from_solid_cam,
        )
        from machine_sim.certification.workspace_catalog import load_workspace_wheel_recipes

        studio_root = Path(__file__).resolve().parents[2]
        m4_path = studio_root / "machines/mr_ae20_4axis_grinder/machine.json"
        raw_before = m4_path.read_text(encoding="utf-8")
        m4 = MachineManifest.model_validate_json(raw_before)
        wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes()}

        recipe = GrinderToolRecipe(
            recipe_id="m15_4ax_8mm_3f",
            name="8mm 3F 4-Axis Fluting",
            diameter_mm=8.0,
            shank_diameter_mm=8.0,
            num_flutes=3,
            flute_length_mm=15.0,
            overall_length_mm=65.0,
            stickout_mm=24.0,
            helix_angle_deg=30.0,
        )
        # Without manual wheelhead swivel setup, coaxial Ø125 wheel cannot physically achieve +10 deg rake
        with pytest.raises(ValueError, match="manual_swivel|swivel|B"):
            synthesize_fluting_from_solid_cam(
                m4,
                recipe,
                fluting_wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
                params=FlutingFromSolidParams(
                    cycle_mode="fluting_from_solid",
                    target_radial_rake_deg=10.0,
                    allow_4axis_manual_swivel_setup=False,
                ),
            )

        # With in-memory manual wheelhead swivel setup, 4-axis SMC604-BAS synthesizes & certifies PASS!
        res4 = synthesize_fluting_from_solid_cam(
            m4,
            recipe,
            fluting_wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
            params=FlutingFromSolidParams(
                cycle_mode="fluting_from_solid",
                target_radial_rake_deg=10.0,
                core_diameter_start_mm=4.6,
                core_diameter_end_mm=5.2,
                allow_4axis_manual_swivel_setup=True,
                rough_passes=1,
                finish_passes=1,
                spark_out_passes=0,
            ),
        )
        assert res4.certification_report.verdict == "PASS"
        assert res4.smc606_plan.controller_family == "SMC604-BAS"
        assert all("B" not in seg.target_axes for seg in res4.smc606_plan.segments)
        # Disk machine.json must remain 100% untouched
        assert m4_path.read_text(encoding="utf-8") == raw_before

    def test_multiwheel_complete_tool_manufacturing_cert_and_loopback_sil(self) -> None:
        from pathlib import Path

        from machine_sim.cam.fluting_from_solid_synthesizer import (
            FlutingFromSolidParams,
            synthesize_fluting_from_solid_cam,
        )
        from machine_sim.cam.smc606_sil_runner import run_smc606_closed_loop_sil
        from machine_sim.certification.workspace_catalog import load_workspace_wheel_recipes

        studio_root = Path(__file__).resolve().parents[2]
        m5 = MachineManifest.model_validate_json(
            (studio_root / "machines/custom_5axis_xyzbc_grinder/machine.json").read_text(
                encoding="utf-8"
            )
        )
        wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes()}
        w_flute = wheels["1A1_Diamond_125x15_D150"]
        w_relief = wheels["11V9_Cup_Diamond_100x8_D220"]

        recipe = GrinderToolRecipe(
            recipe_id="m15_complete_10mm_4f",
            name="10mm 4F Complete End Mill from Solid",
            diameter_mm=10.0,
            shank_diameter_mm=10.0,
            num_flutes=4,
            flute_length_mm=18.0,
            overall_length_mm=72.0,
            stickout_mm=28.0,
            helix_angle_deg=35.0,
            primary_clearance_deg=8.0,
            secondary_clearance_deg=20.0,
            primary_land_width_mm=0.9,
            flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
            c0_datum_deg=12.0,
        )
        res = synthesize_fluting_from_solid_cam(
            m5,
            recipe,
            fluting_wheel_recipe=w_flute,
            relief_wheel_recipe=w_relief,
            params=FlutingFromSolidParams(
                cycle_mode="complete_tool_multiwheel",
                end_geometry_mode="flat_end",
                target_radial_rake_deg=10.0,
                core_diameter_start_mm=6.0,
                core_diameter_end_mm=6.6,
                rough_passes=1,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=True,
            ),
        )
        rep = res.certification_report
        assert rep.verdict == "PASS"
        assert rep.tool_change_count >= 1
        assert rep.tool_change_retract_safe is True
        assert "T1" in rep.wheel_pockets_used and "T2" in rep.wheel_pockets_used
        assert "M6" in res.gcode_text
        assert len(rep.flute_results) == 4 and all(f.flute_pass for f in rep.flute_results)
        assert len(rep.radial_slice_results) >= 2 and all(
            s.slice_pass for s in rep.radial_slice_results
        )

        # Closed-loop 127.0.0.1 SIL execution with dynamic multi-wheel swap
        sil_rep = run_smc606_closed_loop_sil(
            res.smc606_plan,
            res.effective_manifest,
            tool_recipe=rep.tool_recipe,
            wheel_recipe=w_flute,
            wheel_pockets={"T1": w_flute, "T2": w_relief},
            targets=rep.targets,
            host="127.0.0.1",
            allow_live_hardware=False,
        )
        assert sil_rep.sil_pass is True
        assert sil_rep.probe_in20_latched is True
        assert sil_rep.critical_crash_count == 0
        assert sil_rep.is_watertight_stock is True
        assert sil_rep.all_flutes_pass is True
        assert sil_rep.all_radial_slices_pass is True

    def test_unsafe_tool_change_with_spindle_on_fails_certification_gate(self) -> None:
        from pathlib import Path

        from machine_sim.certification.grinder_cert_gate import run_grinder_cam_certification
        from machine_sim.certification.workspace_catalog import load_workspace_wheel_recipes

        studio_root = Path(__file__).resolve().parents[2]
        m_dir = studio_root / "machines/custom_5axis_xyzbc_grinder"
        m5 = MachineManifest.model_validate_json((m_dir / "machine.json").read_text(encoding="utf-8"))
        wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes()}

        recipe = GrinderToolRecipe(
            recipe_id="unsafe_m6_test",
            name="Unsafe M6 Test",
            diameter_mm=10.0,
            num_flutes=2,
            flute_length_mm=16.0,
            overall_length_mm=70.0,
            stickout_mm=26.0,
        )
        # Deliberately omit M5 before T2 M6 while spindle is spinning M3!
        unsafe_nc = "\n".join(
            [
                "G90 G21 G54",
                "T1 M6",
                "G0 X-60.0 Y0.0 Z60.0 B0.0 C0.0",
                "M3 S3500",
                "T2 M6",
                "M5",
                "M30",
            ]
        )
        rep, _, _, _, _ = run_grinder_cam_certification(
            unsafe_nc,
            m5,
            machine_dir=m_dir,
            program_name="unsafe_m6.nc",
            tool_recipe=recipe,
            wheel_pockets={
                "T1": wheels["1A1_Diamond_125x15_D150"],
                "T2": wheels["11V9_Cup_Diamond_100x8_D220"],
            },
            targets=CertificationTargets(
                check_endface_metrology=False,
                check_radial_metrology=False,
            ),
            datum_mode="raw_wcs",
        )
        assert rep.tool_change_retract_safe is False
        assert rep.verdict == "FAIL"
        assert any("tool_change" in r.lower() or "m6" in r.lower() for r in rep.failure_reasons)

    def test_boundary_guards_left_hand_helix_and_multiwheel_corner_radius(self) -> None:
        from pathlib import Path
        from pydantic import ValidationError

        from machine_sim.cam.fluting_from_solid_synthesizer import (
            FlutingFromSolidParams,
            synthesize_fluting_from_solid_cam,
        )
        from machine_sim.certification.workspace_catalog import load_workspace_wheel_recipes

        studio_root = Path(__file__).resolve().parents[2]
        m5 = MachineManifest.model_validate_json(
            (studio_root / "machines/custom_5axis_xyzbc_grinder/machine.json").read_text(
                encoding="utf-8"
            )
        )
        wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes()}

        # Out-of-range radial rake rejected at parameter validation (-5..+18 deg contract)
        with pytest.raises((ValueError, ValidationError)):
            FlutingFromSolidParams(target_radial_rake_deg=-8.0)
        with pytest.raises((ValueError, ValidationError)):
            FlutingFromSolidParams(target_radial_rake_deg=22.0)

        # Out-of-range tool diameters (<4 mm or >20 mm) rejected cleanly
        for bad_d in (3.5, 22.0):
            bad_rec = GrinderToolRecipe(
                recipe_id=f"bad_d_{bad_d}",
                name="Out of range D",
                diameter_mm=bad_d,
                shank_diameter_mm=max(6.0, bad_d),
                num_flutes=3,
                flute_length_mm=12.0,
                overall_length_mm=65.0,
                stickout_mm=24.0,
            )
            with pytest.raises(ValueError, match="4.0..20.0"):
                synthesize_fluting_from_solid_cam(
                    m5,
                    bad_rec,
                    fluting_wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
                )

        # Left-hand helix (-30 deg) Ø8 mm 3-flute fluting-from-solid
        lh_recipe = GrinderToolRecipe(
            recipe_id="m15_8mm_3f_lh",
            name="8mm 3F Left-Hand Helix",
            diameter_mm=8.0,
            shank_diameter_mm=8.0,
            num_flutes=3,
            flute_length_mm=15.0,
            overall_length_mm=65.0,
            stickout_mm=25.0,
            helix_angle_deg=-30.0,
            flute_c_angles_deg=[0.0, 120.0, 240.0],
        )
        res_lh = synthesize_fluting_from_solid_cam(
            m5,
            lh_recipe,
            fluting_wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
            params=FlutingFromSolidParams(
                cycle_mode="fluting_from_solid",
                target_radial_rake_deg=8.0,
                core_diameter_start_mm=4.6,
                core_diameter_end_mm=5.0,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=False,
            ),
        )
        assert res_lh.certification_report.verdict == "PASS"

        # Multi-wheel complete tool with corner_radius (R=1.5 mm)
        cr_recipe = GrinderToolRecipe(
            recipe_id="m15_10mm_4f_cr15",
            name="10mm 4F Corner Radius Complete from Solid",
            diameter_mm=10.0,
            shank_diameter_mm=10.0,
            num_flutes=4,
            flute_length_mm=16.0,
            overall_length_mm=70.0,
            stickout_mm=26.0,
            helix_angle_deg=35.0,
            primary_clearance_deg=8.0,
            secondary_clearance_deg=20.0,
            primary_land_width_mm=0.9,
            flute_c_angles_deg=[0.0, 90.0, 180.0, 270.0],
        )
        res_cr = synthesize_fluting_from_solid_cam(
            m5,
            cr_recipe,
            fluting_wheel_recipe=wheels["1A1_Diamond_125x15_D150"],
            relief_wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
            params=FlutingFromSolidParams(
                cycle_mode="complete_tool_multiwheel",
                end_geometry_mode="corner_radius",
                corner_radius_mm=1.5,
                target_radial_rake_deg=10.0,
                core_diameter_start_mm=5.8,
                core_diameter_end_mm=6.2,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=False,
            ),
        )
        assert res_cr.certification_report.verdict == "PASS", (
            res_cr.certification_report.failure_reasons
        )
        assert len(res_cr.certification_report.ball_nose_results) == 4
        assert all(b.flute_pass for b in res_cr.certification_report.ball_nose_results)


class TestM15Cycle3MultiWheelPvtBenchSilAndFastApi:
    """M15.3 TDD verification of Multi-Wheel SMC600 PVT Post, 127.0.0.1 Bench SIL, FastAPI & WS Metrology."""

    def test_multiwheel_pvt_post_safe_retract_barrier_sdk_audit_and_bench_sil(self) -> None:
        import hashlib
        from pathlib import Path

        from machine_sim.cam.fluting_from_solid_synthesizer import (
            FlutingFromSolidParams,
            synthesize_fluting_from_solid_cam,
        )
        from machine_sim.cam.smc600_bench_sil import run_smc600_pvt_bench_sil
        from machine_sim.cam.smc600_pvt_post import compile_smc600_pvt_package
        from machine_sim.certification.workspace_catalog import load_workspace_wheel_recipes

        studio_root = Path(__file__).resolve().parents[2]
        bench_ledger = studio_root.parent / "docs/evidence/smc604-606-bench-status.json"
        ledger_sha_before = hashlib.sha256(bench_ledger.read_bytes()).hexdigest()

        m5_dir = studio_root / "machines/custom_5axis_xyzbc_grinder"
        m5 = MachineManifest.model_validate_json((m5_dir / "machine.json").read_text(encoding="utf-8"))
        wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes()}
        w_t1 = wheels["1A1_Diamond_125x15_D150"]
        w_t2 = wheels["11V9_Cup_Diamond_100x8_D220"]

        recipe = GrinderToolRecipe(
            recipe_id="m15_pvt_10mm_4f",
            name="10mm 4F Multi-Wheel PVT",
            diameter_mm=10.0,
            shank_diameter_mm=10.0,
            num_flutes=4,
            flute_length_mm=16.0,
            overall_length_mm=70.0,
            stickout_mm=26.0,
            helix_angle_deg=35.0,
            primary_clearance_deg=8.0,
            secondary_clearance_deg=20.0,
            primary_land_width_mm=0.9,
            flute_c_angles_deg=[0.0, 90.0, 180.0, 270.0],
        )
        syn = synthesize_fluting_from_solid_cam(
            m5,
            recipe,
            fluting_wheel_recipe=w_t1,
            relief_wheel_recipe=w_t2,
            params=FlutingFromSolidParams(
                cycle_mode="complete_tool_multiwheel",
                end_geometry_mode="flat_end",
                target_radial_rake_deg=10.0,
                core_diameter_start_mm=5.8,
                core_diameter_end_mm=6.2,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=True,
            ),
        )
        assert syn.certification_report.verdict == "PASS"

        # Live hardware execution must be hard-locked out
        with pytest.raises(PermissionError):
            compile_smc600_pvt_package(
                syn.smc606_plan,
                syn.certification_report,
                allow_live_hardware=True,
            )

        # Unsafe tool change report must be rejected even if caller mutates report
        unsafe_rep = syn.certification_report.model_copy(
            update={"tool_change_retract_safe": False}
        )
        with pytest.raises(ValueError, match="tool_change_retract_safe"):
            compile_smc600_pvt_package(
                syn.smc606_plan,
                unsafe_rep,
                allow_live_hardware=False,
            )

        pvt_pkg = compile_smc600_pvt_package(
            syn.smc606_plan,
            syn.certification_report,
            allow_live_hardware=False,
        )
        summary = pvt_pkg.to_summary_dict()
        assert pvt_pkg.review_only == 1
        assert pvt_pkg.allow_live_hardware is False
        assert pvt_pkg.static_audit.audit_pass is True
        assert pvt_pkg.static_audit.sdk_export_count == 1014
        assert pvt_pkg.kinematic_audit.audit_pass is True
        assert pvt_pkg.kinematic_audit.max_overshoot == 0.0
        assert pvt_pkg.kinematic_audit.tool_change_count >= 1
        assert pvt_pkg.kinematic_audit.tool_change_retract_safe is True
        assert summary["tool_change_count"] >= 1
        assert summary["tool_change_retract_safe"] is True
        assert "ReviewOnly=1" in pvt_pkg.basic_source
        assert "ElseIf StepKind(StepIdx)=5 Then" in pvt_pkg.basic_source
        pockets_in_pvt = {t.active_pocket for t in pvt_pkg.pvt_tables if t.active_pocket}
        assert "T1" in pockets_in_pvt and "T2" in pockets_in_pvt

        bench_rep = run_smc600_pvt_bench_sil(
            pvt_pkg,
            plan=syn.smc606_plan,
            manifest=syn.effective_manifest,
            tool_recipe=syn.certification_report.tool_recipe,
            wheel_recipe=w_t1,
            host="127.0.0.1",
            allow_live_hardware=False,
            machine_dir=m5_dir,
        )
        assert bench_rep.qualification_status == "SIL_SIMULATED_PASS"
        assert bench_rep.hardware_connected is False
        assert bench_rep.allow_live_hardware is False
        assert bench_rep.review_only == 1
        assert hashlib.sha256(bench_ledger.read_bytes()).hexdigest() == ledger_sha_before

    def test_fastapi_synthesize_fluting_from_solid_multiwheel_session_and_ws_metrology(
        self,
    ) -> None:
        from pathlib import Path
        from fastapi.testclient import TestClient
        from machine_sim.server.app import create_app

        studio_root = Path(__file__).resolve().parents[2]
        m4_json_path = studio_root / "machines/mr_ae20_4axis_grinder/machine.json"
        m4_before = m4_json_path.read_text(encoding="utf-8")

        app = create_app()
        with TestClient(app) as client:
            # 1. Hardware interlock returns 403
            r_forbid = client.post(
                "/api/machines/custom_5axis_xyzbc_grinder/cam/synthesize-fluting-from-solid",
                json={"allow_live_hardware": True},
            )
            assert r_forbid.status_code == 403

            # 2. Multi-wheel complete tool synthesis + PVT + Bench SIL + Session Sync
            r_mw = client.post(
                "/api/machines/custom_5axis_xyzbc_grinder/cam/synthesize-fluting-from-solid",
                json={
                    "tool_recipe_id": "10mm_4flute_standard",
                    "wheel_recipe_id": "12V9_Dish_Diamond_125x10_D150",
                    "relief_wheel_recipe_id": "11V9_Cup_Diamond_100x8_D220",
                    "cycle_mode": "complete_tool_multiwheel",
                    "end_geometry_mode": "flat_end",
                    "target_radial_rake_deg": 10.0,
                    "core_diameter_start_mm": 5.8,
                    "core_diameter_end_mm": 6.2,
                    "rough_passes": 0,
                    "finish_passes": 1,
                    "spark_out_passes": 0,
                    "include_setter_probe": True,
                    "include_pvt_package": True,
                    "sync_to_session": True,
                    "allow_live_hardware": False,
                },
            )
            assert r_mw.status_code == 200, r_mw.text
            body = r_mw.json()
            assert body["verdict"] == "PASS", body.get("failure_reasons")
            assert body["tool_change_count"] >= 1
            assert body["tool_change_retract_safe"] is True
            assert body["pvt_package"]["tool_change_retract_safe"] is True
            assert body["pvt_bench_sil"]["qualification_status"] == "SIL_SIMULATED_PASS"

            for kind in ("nc", "smc606", "pvt", "bas", "stl", "bench_sil_json"):
                r_art = client.get(
                    f"/api/machines/custom_5axis_xyzbc_grinder/cam/latest/{kind}"
                )
                assert r_art.status_code == 200
                assert len(r_art.content) > 32

            # 3. WebSocket session dynamic multi-wheel pocket swap & live flute_gullet metrology
            rs0 = body["radial_slice_results"][0]
            rf0 = rs0["flute_results"][0]
            import json as _json

            def _recv_ws_json_of_type(ws_conn: object, expected_type: str) -> dict:
                for _ in range(24):
                    raw_ev = ws_conn.receive()  # type: ignore[attr-defined]
                    if "bytes" in raw_ev and raw_ev["bytes"] is not None:
                        assert raw_ev["bytes"][0] == 0x01
                        continue
                    if "text" in raw_ev and raw_ev["text"] is not None:
                        parsed = _json.loads(raw_ev["text"])
                        if parsed.get("type") == expected_type:
                            return parsed
                raise AssertionError(f"Did not receive WS message of type '{expected_type}'")

            with client.websocket_connect(
                "/ws/sim?machine_id=custom_5axis_xyzbc_grinder"
            ) as ws:
                init_msg = _recv_ws_json_of_type(ws, "sim_state")
                assert init_msg["type"] == "sim_state"
                assert init_msg["machine_id"] == "custom_5axis_xyzbc_grinder"

                # Step to early T1 frame and terminal T2 frame
                ws.send_json({"cmd": "step_frame", "frame_index": 2})
                early_msg = _recv_ws_json_of_type(ws, "sim_state")
                assert early_msg["active_pocket"] == "T1"

                total_f = int(early_msg["total_frames"])
                ws.send_json({"cmd": "step_frame", "frame_index": total_f - 1})
                last_msg = _recv_ws_json_of_type(ws, "sim_state")
                assert last_msg["active_pocket"] == "T2"

                ws.send_json(
                    {
                        "cmd": "inspect_metrology",
                        "query": {
                            "slice_mode": "flute_gullet",
                            "z_slice_mm": rs0["z_slice_mm"],
                            "flute_angle_deg": rf0["slice_azimuth_deg"],
                            "nominal_diameter_mm": body["tool_recipe"]["diameter_mm"],
                        },
                    }
                )
                met_msg = _recv_ws_json_of_type(ws, "metrology_report")
                rep_ws = met_msg["report"]
                assert rep_ws["slice_mode"] == "flute_gullet"
                assert rep_ws["measured_radial_rake_deg"] is not None
                assert rep_ws["core_diameter_mm"] > 4.0
                assert rep_ws["gullet_area_mm2"] > 1.0
                assert rep_ws["open_core_defect"] is False

            # 4. 4-axis mr_ae20_4axis_grinder synthesis preserves disk machine.json untouched
            r_4ax = client.post(
                "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-fluting-from-solid",
                json={
                    "tool_recipe": {
                        "recipe_id": "m15_4ax_api_8mm",
                        "name": "8mm 3F 4Axis API",
                        "diameter_mm": 8.0,
                        "shank_diameter_mm": 8.0,
                        "num_flutes": 3,
                        "flute_length_mm": 15.0,
                        "overall_length_mm": 65.0,
                        "stickout_mm": 25.0,
                        "helix_angle_deg": 30.0,
                        "flute_c_angles_deg": [0.0, 120.0, 240.0],
                    },
                    "wheel_recipe_id": "12V9_Dish_Diamond_125x10_D150",
                    "cycle_mode": "fluting_from_solid",
                    "target_radial_rake_deg": 10.0,
                    "core_diameter_start_mm": 4.6,
                    "core_diameter_end_mm": 5.0,
                    "rough_passes": 0,
                    "finish_passes": 1,
                    "spark_out_passes": 0,
                    "include_setter_probe": False,
                    "include_pvt_package": True,
                    "sync_to_session": True,
                    "allow_live_hardware": False,
                },
            )
            assert r_4ax.status_code == 200, r_4ax.text
            assert r_4ax.json()["verdict"] == "PASS"
            assert r_4ax.json()["smc606_plan"]["controller_family"] == "SMC604-BAS"
            assert m4_json_path.read_text(encoding="utf-8") == m4_before


class TestM15AdversarialRegressionSuite:
    """Adversarial regression suite covering workspace catalog recipes, true [-5, +18] deg boundaries,
    multi-wheel ball-nose/chamfer & 5F unequal 42-deg helix, 4-axis WS replay swivel persistence/reset,
    multi-wheel backward scrub, DTO completeness, and StepKind=5 PVT/Bench-SIL barriers."""

    def test_workspace_catalog_recipes_true_boundary_rakes_and_dto_completeness(self) -> None:
        from pathlib import Path

        from machine_sim.cam.fluting_from_solid_synthesizer import (
            FlutingFromSolidParams,
            synthesize_fluting_from_solid_cam,
        )
        from machine_sim.cam.smc606_sil_runner import run_smc606_closed_loop_sil
        from machine_sim.certification.workspace_catalog import (
            load_workspace_tool_recipes,
            load_workspace_wheel_recipes,
        )

        studio_root = Path(__file__).resolve().parents[2]
        m4 = MachineManifest.model_validate_json(
            (studio_root / "machines/mr_ae20_4axis_grinder/machine.json").read_text(encoding="utf-8")
        )
        m5 = MachineManifest.model_validate_json(
            (studio_root / "machines/custom_5axis_xyzbc_grinder/machine.json").read_text(encoding="utf-8")
        )
        tools = {t.recipe_id: t for t in load_workspace_tool_recipes()}
        wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes()}

        tool_4mm = GrinderToolRecipe(
            recipe_id="m15_adv_4mm_3f",
            name="4mm 3F -5deg",
            diameter_mm=4.0,
            shank_diameter_mm=4.0,
            num_flutes=3,
            flute_length_mm=10.0,
            overall_length_mm=50.0,
            stickout_mm=18.0,
            helix_angle_deg=30.0,
        )
        tool_20mm = GrinderToolRecipe(
            recipe_id="m15_adv_20mm_4f",
            name="20mm 4F 1A1_150",
            diameter_mm=20.0,
            shank_diameter_mm=20.0,
            num_flutes=4,
            flute_length_mm=30.0,
            overall_length_mm=100.0,
            stickout_mm=45.0,
            helix_angle_deg=35.0,
        )

        matrix = [
            (m5, tools["12mm_4flute_long"], wheels["1A1_Diamond_125x15_D150"], 10.0, 0.5),
            (m4, tools["12mm_4flute_long"], wheels["12V9_Dish_Diamond_125x10_D150"], 10.0, 0.5),
            (m5, tools["6mm_2flute"], wheels["12V9_Dish_Diamond_125x10_D150"], 18.0, 0.4),
            (m4, tools["6mm_2flute"], wheels["12V9_Dish_Diamond_125x10_D150"], 18.0, 0.4),
            (m5, tool_4mm, wheels["12V9_Dish_Diamond_125x10_D150"], -5.0, 0.3),
            (m5, tool_20mm, wheels["1A1_CBN_150x20_B150"], 12.0, 0.8),
        ]
        for idx, (mf, t_rec, w_rec, rk_deg, ct_deg) in enumerate(matrix):
            res = synthesize_fluting_from_solid_cam(
                mf,
                t_rec,
                fluting_wheel_recipe=w_rec,
                params=FlutingFromSolidParams(
                    cycle_mode="fluting_from_solid",
                    target_radial_rake_deg=rk_deg,
                    core_taper_deg=ct_deg,
                    rough_passes=0,
                    finish_passes=1,
                    spark_out_passes=0,
                    include_setter_probe=(idx == 0),
                ),
            )
            rep = res.certification_report
            assert rep.verdict == "PASS", f"{t_rec.recipe_id}@{mf.machine_id}: {rep.failure_reasons}"
            assert rep.targets.target_core_taper_deg is not None
            assert rep.core_taper_error_deg is not None
            assert rep.core_taper_pass is True
            assert "Radial Rake" in res.markdown_report
            assert "Gullet" in res.markdown_report
            for sl in rep.radial_slice_results:
                assert sl.total_chip_space_area_mm2 > 0.2
                for fl in sl.flute_results:
                    assert fl.measured_radial_rake_deg == pytest.approx(rk_deg, abs=1.55)
                    assert len(fl.rake_profile_2d) >= 2
                    assert fl.adjacent_flank_gouged is False

            if idx == 0:
                sil_rep = run_smc606_closed_loop_sil(
                    res.smc606_plan,
                    res.effective_manifest,
                    tool_recipe=rep.tool_recipe,
                    wheel_recipe=w_rec,
                    targets=rep.targets,
                    host="127.0.0.1",
                    allow_live_hardware=False,
                    machine_dir=studio_root / f"machines/{mf.machine_id}",
                )
                assert sil_rep.sil_pass is True, sil_rep.failure_reasons
                assert sil_rep.core_taper_pass is True

    def test_multiwheel_ball_nose_chamfer_5flute_edge_and_4axis_guard(self) -> None:
        from pathlib import Path

        from machine_sim.cam.fluting_from_solid_synthesizer import (
            FlutingFromSolidParams,
            synthesize_fluting_from_solid_cam,
        )
        from machine_sim.certification.workspace_catalog import (
            load_workspace_tool_recipes,
            load_workspace_wheel_recipes,
        )

        studio_root = Path(__file__).resolve().parents[2]
        m4 = MachineManifest.model_validate_json(
            (studio_root / "machines/mr_ae20_4axis_grinder/machine.json").read_text(encoding="utf-8")
        )
        m5 = MachineManifest.model_validate_json(
            (studio_root / "machines/custom_5axis_xyzbc_grinder/machine.json").read_text(encoding="utf-8")
        )
        tools = {t.recipe_id: t for t in load_workspace_tool_recipes()}
        wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes()}

        # 1. 4-axis machine lacks motorized rotary B for single-setup multi-wheel complete tool -> explicit ValueError
        with pytest.raises(ValueError, match="motorized rotary B"):
            synthesize_fluting_from_solid_cam(
                m4,
                tools["10mm_4flute_standard"],
                fluting_wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
                relief_wheel_recipe=wheels["11V9_Cup_Diamond_100x8_D220"],
                params=FlutingFromSolidParams(
                    cycle_mode="complete_tool_multiwheel",
                    end_geometry_mode="flat_end",
                    rough_passes=0,
                    finish_passes=1,
                    spark_out_passes=0,
                ),
            )

        # 2. 5-axis complete_tool_multiwheel + corner_chamfer (10mm 4F, T1=12V9 -> T2=11V9)
        res_ch = synthesize_fluting_from_solid_cam(
            m5,
            tools["10mm_4flute_standard"],
            fluting_wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
            relief_wheel_recipe=wheels["11V9_Cup_Diamond_100x8_D220"],
            params=FlutingFromSolidParams(
                cycle_mode="complete_tool_multiwheel",
                end_geometry_mode="corner_chamfer",
                chamfer_width_mm=0.5,
                target_radial_rake_deg=8.0,
                core_taper_deg=0.5,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=False,
            ),
        )
        assert res_ch.certification_report.verdict == "PASS", res_ch.certification_report.failure_reasons
        assert res_ch.certification_report.tool_change_count >= 1

        # 3. 5-axis complete_tool_multiwheel + ball_nose (10mm 4F, T1=12V9 -> T2=11V9)
        res_bn10 = synthesize_fluting_from_solid_cam(
            m5,
            tools["10mm_4flute_standard"],
            fluting_wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
            relief_wheel_recipe=wheels["11V9_Cup_Diamond_100x8_D220"],
            params=FlutingFromSolidParams(
                cycle_mode="complete_tool_multiwheel",
                end_geometry_mode="ball_nose",
                target_radial_rake_deg=10.0,
                core_taper_deg=0.6,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=False,
            ),
        )
        rep_bn10 = res_bn10.certification_report
        assert rep_bn10.verdict == "PASS", rep_bn10.failure_reasons
        z_sl_10 = [s.z_slice_mm for s in rep_bn10.radial_slice_results]
        assert max(z_sl_10) - min(z_sl_10) >= 0.8
        assert rep_bn10.core_taper_pass is True

        # 4. Prior author's Untested Edge Case #1: 12mm 5F unequal [0, 68, 142, 214, 288], helix=42, rake=-5, ball_nose
        t_12_5f = GrinderToolRecipe(
            recipe_id="m15_12mm_5f_unequal_42_bn",
            name="12mm 5F Unequal 42deg Ball",
            diameter_mm=12.0,
            shank_diameter_mm=12.0,
            num_flutes=5,
            flute_length_mm=22.0,
            overall_length_mm=75.0,
            stickout_mm=32.0,
            helix_angle_deg=42.0,
            flute_c_angles_deg=[0.0, 68.0, 142.0, 214.0, 288.0],
        )
        res_5f = synthesize_fluting_from_solid_cam(
            m5,
            t_12_5f,
            fluting_wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
            relief_wheel_recipe=wheels["11V9_Cup_Diamond_100x8_D220"],
            params=FlutingFromSolidParams(
                cycle_mode="complete_tool_multiwheel",
                end_geometry_mode="ball_nose",
                target_radial_rake_deg=-5.0,
                core_taper_deg=0.5,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=False,
            ),
        )
        assert res_5f.certification_report.verdict == "PASS", res_5f.certification_report.failure_reasons

    def test_pvt_missing_stepkind5_guard_and_bench_sil_wheel_swap_barrier(self) -> None:
        from pathlib import Path

        from machine_sim.cam.fluting_from_solid_synthesizer import (
            FlutingFromSolidParams,
            synthesize_fluting_from_solid_cam,
        )
        from machine_sim.cam.smc600_bench_sil import run_smc600_pvt_bench_sil
        from machine_sim.cam.smc600_pvt_post import compile_smc600_pvt_package
        from machine_sim.certification.workspace_catalog import (
            load_workspace_tool_recipes,
            load_workspace_wheel_recipes,
        )

        studio_root = Path(__file__).resolve().parents[2]
        m5 = MachineManifest.model_validate_json(
            (studio_root / "machines/custom_5axis_xyzbc_grinder/machine.json").read_text(encoding="utf-8")
        )
        tools = {t.recipe_id: t for t in load_workspace_tool_recipes()}
        wheels = {w.recipe_id: w for w in load_workspace_wheel_recipes()}

        res = synthesize_fluting_from_solid_cam(
            m5,
            tools["10mm_4flute_standard"],
            fluting_wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
            relief_wheel_recipe=wheels["11V9_Cup_Diamond_100x8_D220"],
            params=FlutingFromSolidParams(
                cycle_mode="complete_tool_multiwheel",
                end_geometry_mode="flat_end",
                target_radial_rake_deg=10.0,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=False,
            ),
        )
        assert res.certification_report.verdict == "PASS"

        # Tamper plan by stripping the explicit `phase="tool_change"` segment while keeping T1->T2 pocket transition
        stripped_segs = [
            s.model_copy(update={"segment_index": i})
            for i, s in enumerate(s for s in res.smc606_plan.segments if s.phase != "tool_change")
        ]
        tampered_plan = res.smc606_plan.model_copy(
            update={"segments": stripped_segs, "total_segments": len(stripped_segs)}
        )
        with pytest.raises(ValueError, match="StepKind=5|tool_change"):
            compile_smc600_pvt_package(
                tampered_plan,
                res.certification_report,
                allow_live_hardware=False,
            )

        # Valid multi-wheel package executes StepKind=5 (`mode_reg0=5`) barrier over 127.0.0.1 loopback in P02
        pkg = compile_smc600_pvt_package(
            res.smc606_plan,
            res.certification_report,
            allow_live_hardware=False,
        )
        bench = run_smc600_pvt_bench_sil(
            pkg,
            plan=res.smc606_plan,
            manifest=res.effective_manifest,
            tool_recipe=res.certification_report.tool_recipe,
            wheel_recipe=wheels["12V9_Dish_Diamond_125x10_D150"],
            host="127.0.0.1",
            allow_live_hardware=False,
            machine_dir=studio_root / "machines/custom_5axis_xyzbc_grinder",
        )
        assert bench.qualification_status == "SIL_SIMULATED_PASS"
        p02 = next(c for c in bench.cases if c.id == "P02")
        assert int(p02.metrics.get("executed_tool_changes", 0)) >= 1

    def test_4axis_ws_replay_swivel_persistence_reset_and_multiwheel_backward_scrub(self) -> None:
        import json as _json
        import numpy as _np
        from fastapi.testclient import TestClient

        from machine_sim.server.app import create_app

        def _recv_ws_json(ws_conn: object, expected_type: str) -> dict:
            for _ in range(32):
                raw_ev = ws_conn.receive()  # type: ignore[attr-defined]
                if "text" in raw_ev and raw_ev["text"] is not None:
                    parsed = _json.loads(raw_ev["text"])
                    if parsed.get("type") == expected_type:
                        return parsed
            raise AssertionError(f"Missing WS message '{expected_type}'")

        app = create_app()
        with TestClient(app) as client:
            # Capture native unswiveled -8 deg wheel rotation on mr_ae20_4axis_grinder
            with client.websocket_connect("/ws/sim?machine_id=mr_ae20_4axis_grinder") as ws0:
                init0 = _recv_ws_json(ws0, "sim_state")
                native_wheel_mat = _np.asarray(init0["link_matrices"]["grinding_wheel"]).reshape(4, 4, order="F")

            # Run 4-axis M15 synthesis BEFORE opening new WS session (tests GcodeProgramManager swivel persistence!)
            r_m15 = client.post(
                "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-fluting-from-solid",
                json={
                    "tool_recipe": {
                        "recipe_id": "m15_ws_4ax_8mm",
                        "name": "8mm 3F WS",
                        "diameter_mm": 8.0,
                        "shank_diameter_mm": 8.0,
                        "num_flutes": 3,
                        "flute_length_mm": 15.0,
                        "overall_length_mm": 65.0,
                        "stickout_mm": 25.0,
                        "helix_angle_deg": 30.0,
                        "flute_c_angles_deg": [0.0, 120.0, 240.0],
                    },
                    "wheel_recipe_id": "12V9_Dish_Diamond_125x10_D150",
                    "cycle_mode": "fluting_from_solid",
                    "target_radial_rake_deg": 10.0,
                    "core_diameter_start_mm": 4.6,
                    "core_diameter_end_mm": 5.0,
                    "rough_passes": 0,
                    "finish_passes": 1,
                    "spark_out_passes": 0,
                    "include_setter_probe": False,
                    "include_pvt_package": False,
                    "sync_to_session": True,
                    "allow_live_hardware": False,
                },
            )
            assert r_m15.status_code == 200, r_m15.text
            b_m15 = r_m15.json()
            cert_rem_vol = float(b_m15["subtractive_summary"]["removed_volume_mm3"])
            rs0 = b_m15["radial_slice_results"][0]
            rf0 = rs0["flute_results"][0]

            with client.websocket_connect("/ws/sim?machine_id=mr_ae20_4axis_grinder") as ws4:
                init4 = _recv_ws_json(ws4, "sim_state")
                tot4 = int(init4["total_frames"])
                # Step to `tot4 - 2` (forces full live replay from cp[-1] rather than terminal shortcut!)
                ws4.send_json({"cmd": "step_frame", "frame_index": tot4 - 2})
                st_replay = _recv_ws_json(ws4, "sim_state")
                assert float(st_replay["stock_removed_volume_mm3"]) == pytest.approx(cert_rem_vol, rel=0.05)

                ws4.send_json(
                    {
                        "cmd": "inspect_metrology",
                        "query": {
                            "slice_mode": "flute_gullet",
                            "z_slice_mm": rs0["z_slice_mm"],
                            "flute_angle_deg": rf0["slice_azimuth_deg"],
                            "nominal_diameter_mm": 8.0,
                        },
                    }
                )
                met_replay = _recv_ws_json(ws4, "metrology_report")["report"]
                assert met_replay["measured_radial_rake_deg"] == pytest.approx(10.0, abs=1.5)
                assert met_replay["core_diameter_mm"] == pytest.approx(
                    float(rs0["measured_core_diameter_mm"]), abs=0.15
                )

                # Now run M11 End-Face synthesis while ws4 stays connected -> swivel override MUST clear!
                r_m11 = client.post(
                    "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-endface",
                    json={
                        "tool_recipe_id": "10mm_4flute_standard",
                        "rough_passes": 0,
                        "finish_passes": 1,
                        "spark_out_passes": 0,
                        "include_setter_probe": False,
                        "sync_to_session": True,
                        "allow_live_hardware": False,
                    },
                )
                assert r_m11.status_code == 200, r_m11.text
                _ = _recv_ws_json(ws4, "sim_state")
                ws4.send_json({"cmd": "home"})
                st_home_after = _recv_ws_json(ws4, "sim_state")
                after_wheel_mat = _np.asarray(st_home_after["link_matrices"]["grinding_wheel"]).reshape(
                    4, 4, order="F"
                )
                rot_diff = float(_np.linalg.norm(native_wheel_mat[:3, :3] - after_wheel_mat[:3, :3]))
                assert rot_diff < 1e-5

            # Multi-wheel backward scrub across cp[-1] on 5-axis keeps T1 active and wheel manifold synced
            r_mw5 = client.post(
                "/api/machines/custom_5axis_xyzbc_grinder/cam/synthesize-fluting-from-solid",
                json={
                    "tool_recipe_id": "10mm_4flute_standard",
                    "wheel_recipe_id": "12V9_Dish_Diamond_125x10_D150",
                    "relief_wheel_recipe_id": "11V9_Cup_Diamond_100x8_D220",
                    "cycle_mode": "complete_tool_multiwheel",
                    "end_geometry_mode": "flat_end",
                    "target_radial_rake_deg": 10.0,
                    "rough_passes": 0,
                    "finish_passes": 1,
                    "spark_out_passes": 0,
                    "include_setter_probe": False,
                    "include_pvt_package": False,
                    "sync_to_session": True,
                    "allow_live_hardware": False,
                },
            )
            assert r_mw5.status_code == 200
            mw_body = r_mw5.json()
            mw_tot = int(mw_body["compile_result"]["total_frames"])
            # Find last T1 frame before T2 M6
            msteps = mw_body["compile_result"]["msteps_doc"]["steps"]
            tc_step_idx = next(
                i
                for i, stp in enumerate(msteps)
                if any(a.get("type") == "load_tool" and a.get("pocket_id") == "T2" for a in stp.get("actions", []))
            )
            with client.websocket_connect("/ws/sim?machine_id=custom_5axis_xyzbc_grinder") as ws5:
                _ = _recv_ws_json(ws5, "sim_state")
                ws5.send_json({"cmd": "step_frame", "frame_index": 2})
                f2 = _recv_ws_json(ws5, "sim_state")
                assert f2["active_pocket"] == "T1"
                # Backward scrub 2 -> 1 restores cp[-1] and replays with T1 (NOT T2!)
                ws5.send_json({"cmd": "step_frame", "frame_index": 1})
                f1 = _recv_ws_json(ws5, "sim_state")
                assert f1["active_pocket"] == "T1"
                # Step into T1 cutting region after backward scrub and verify T1 cutting matches non-scrubbed volume
                t1_probe_idx = max(3, min(mw_tot - 3, tc_step_idx - 1))
                ws5.send_json({"cmd": "step_frame", "frame_index": t1_probe_idx})
                f_t1_after_scrub = _recv_ws_json(ws5, "sim_state")
                assert f_t1_after_scrub["active_pocket"] == "T1"
                assert float(f_t1_after_scrub["stock_removed_volume_mm3"]) > 5.0



