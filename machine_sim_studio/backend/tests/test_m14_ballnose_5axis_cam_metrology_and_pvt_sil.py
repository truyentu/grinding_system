"""M14 TDD Suite — 5-Axis Ball-Nose & Corner-Radius CAM, Meridional Metrology & PVT Bench SIL.

Covers:
- M14.2: `GrindingSubtractivePlugin.inspect_ball_nose_metrology` & `inspect_result(slice_mode="ball_meridional")`
  on analytical 3D Ball-Nose (`R_ball = 5.0 mm`) and Corner-Radius (`Toroidal`, `R_corner = 2.0 mm`)
  helical solids, including `measured_nose_radius_mm`, `nose_profile_max_dev_mm`,
  `ball_primary_clearance_deg`, `ball_secondary_clearance_deg`, `ball_land_width_mm`,
  `cutting_edge_3d`, `center_gouge_detected`, `blend_gouge_detected`, and M3/M10/M13 compatibility.
"""

from __future__ import annotations

import math
from typing import List, Tuple

import manifold3d as m3d
import numpy as np
import pytest

from machine_sim.core.geometry_builder import build_workpiece_blank_solid
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin


def _build_analytical_ball_or_toroidal_solid(
    *,
    diameter_mm: float = 10.0,
    stickout_mm: float = 40.0,
    nose_radius_mm: float = 5.0,
    helix_angle_deg: float = 30.0,
    primary_deg: float = 9.0,
    secondary_deg: float = 20.0,
    land_width_mm: float = 0.85,
    num_flutes: int = 2,
    z_hel_start_mm: float = 22.0,
) -> m3d.Manifold:
    """Build an exact analytical 3D manifold3d helical ball-nose or corner-radius end-mill solid."""
    r_tool = 0.5 * diameter_mm
    r_nose = min(r_tool, nose_radius_mm)
    r_flat = max(0.0, r_tool - r_nose)
    z_center = stickout_mm - r_nose

    # Construct revolved blank with exact spherical/toroidal envelope first so outer revolution is exact,
    # then carve helical rake face, primary relief facet, and secondary relief facet along the 3D edge!
    n_arc = 48
    rz_pts: List[Tuple[float, float]] = [(0.0, 0.0), (r_tool, 0.0), (r_tool, z_center)]
    for i in range(1, n_arc + 1):
        gam = 0.5 * math.pi * (1.0 - float(i) / float(n_arc))
        rr = r_flat + r_nose * math.sin(gam)
        zz = z_center + r_nose * math.cos(gam)
        rz_pts.append((rr, zz))
    if r_flat > 1e-6:
        rz_pts.append((0.0, stickout_mm))
    else:
        rz_pts[-1] = (0.0, stickout_mm)

    cs = m3d.CrossSection([rz_pts])
    solid = m3d.Manifold.revolve(cs, circular_segments=128, revolve_degrees=360.0)

    # Sample stations from z_hel_start_mm through z_center up to gamma = 4 deg
    stations: List[Tuple[float, float, float, float]] = []  # (r, z, gamma_rad, phi_rad)
    n_cyl = 24
    for i in range(n_cyl):
        z_v = z_hel_start_mm + (z_center - z_hel_start_mm) * (float(i) / float(n_cyl))
        dc_deg = 360.0 * (z_v - z_center) * math.tan(math.radians(helix_angle_deg)) / (
            math.pi * diameter_mm
        )
        phi_v = math.radians(-dc_deg)
        stations.append((r_tool, z_v, 0.5 * math.pi, phi_v))

    n_nose_steps = 36
    gam_end = math.radians(3.0)
    for i in range(n_nose_steps + 1):
        gam = 0.5 * math.pi - (0.5 * math.pi - gam_end) * (float(i) / float(n_nose_steps))
        r_v = r_flat + r_nose * math.sin(gam)
        z_v = z_center + r_nose * math.cos(gam)
        dc_deg = 360.0 * (z_v - z_center) * math.tan(math.radians(helix_angle_deg)) / (
            math.pi * diameter_mm
        )
        phi_v = math.radians(-dc_deg)
        stations.append((r_v, z_v, gam, phi_v))

    a1 = math.radians(primary_deg)
    a2 = math.radians(secondary_deg)
    hulls: List[m3d.Manifold] = []

    for fl_idx in range(num_flutes):
        phi_off = 2.0 * math.pi * float(fl_idx) / float(num_flutes)

        def _frame_pts(st: Tuple[float, float, float, float]) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
            r_v, z_v, gam, phi_base = st
            phi = phi_base + phi_off
            cp, sp = math.cos(phi), math.sin(phi)
            sg, cg = math.sin(gam), math.cos(gam)
            p_edge = np.array([r_v * cp, r_v * sp, z_v], dtype=np.float64)
            u_ax = np.array([-sp, cp, 0.0], dtype=np.float64)
            v_ax = np.array([sg * cp, sg * sp, cg], dtype=np.float64)
            return p_edge, u_ax, v_ax

        for i in range(len(stations) - 1):
            p0, u0, v0 = _frame_pts(stations[i])
            p1, u1, v1 = _frame_pts(stations[i + 1])

            # 1. Rake / gash wedge on u <= 0 (removes material in front of cutting edge)
            rake_uv = [
                (0.0, 0.35),
                (-2.8, 0.55),
                (-2.8, -1.65),
                (-0.45, -1.35),
                (0.0, 0.0),
            ]
            pts_rake = np.array(
                [p0 + uu * u0 + vv * v0 for uu, vv in rake_uv]
                + [p1 + uu * u1 + vv * v1 for uu, vv in rake_uv],
                dtype=np.float64,
            )
            hulls.append(m3d.Manifold.hull_points(pts_rake))

            # 2. Primary relief wedge (removes everything outside v <= -u * tan(a1) for u >= 0)
            u_far = 3.2
            prim_uv = [
                (0.0, 0.0),
                (0.0, 1.8),
                (u_far, 1.8),
                (u_far, -u_far * math.tan(a1)),
            ]
            pts_prim = np.array(
                [p0 + uu * u0 + vv * v0 for uu, vv in prim_uv]
                + [p1 + uu * u1 + vv * v1 for uu, vv in prim_uv],
                dtype=np.float64,
            )
            hulls.append(m3d.Manifold.hull_points(pts_prim))

            # 3. Secondary relief wedge starting at u = land_width_mm
            v_join = -land_width_mm * math.tan(a1)
            sec_uv = [
                (land_width_mm, v_join),
                (land_width_mm, 1.8),
                (u_far, 1.8),
                (u_far, v_join - (u_far - land_width_mm) * math.tan(a2)),
            ]
            pts_sec = np.array(
                [p0 + uu * u0 + vv * v0 for uu, vv in sec_uv]
                + [p1 + uu * u1 + vv * v1 for uu, vv in sec_uv],
                dtype=np.float64,
            )
            hulls.append(m3d.Manifold.hull_points(pts_sec))

    return m3d.Manifold.batch_boolean([solid, *hulls], m3d.OpType.Subtract)


class TestM14MeridionalAndNormalPlaneMetrology:
    """Cycle 1 (`M14.2`): Analytical 3D ground-truth verification of ball & toroidal metrology."""

    def test_analytical_ball_nose_3d_metrology_measures_radius_profile_and_facets(self) -> None:
        solid = _build_analytical_ball_or_toroidal_solid(
            diameter_mm=10.0,
            stickout_mm=40.0,
            nose_radius_mm=5.0,
            helix_angle_deg=30.0,
            primary_deg=9.0,
            secondary_deg=20.0,
            land_width_mm=0.85,
            num_flutes=2,
        )
        plugin = GrindingSubtractivePlugin()
        plugin.initialize_workpiece(
            {
                "manifold": solid,
                "diameter_mm": 10.0,
                "length_mm": 40.0,
                "stickout_mm": 40.0,
            }
        )

        res = plugin.inspect_result(
            {
                "slice_mode": "ball_meridional",
                "flute_angle_deg": 0.0,
                "z_ref_mm": 35.0,
                "helix_angle_deg": 30.0,
                "nominal_diameter_mm": 10.0,
                "nose_radius_mm": 5.0,
                "meridian_angle_deg": 45.0,
                "min_land_width_mm": 0.25,
            }
        )

        assert res["slice_mode"] == "ball_meridional"
        assert res["nose_kind"] == "ball_nose"
        assert res["measured_nose_radius_mm"] == pytest.approx(5.0, abs=0.06)
        assert res["nose_profile_max_dev_mm"] <= 0.06
        assert res["ball_primary_clearance_deg"] == pytest.approx(9.0, abs=0.6)
        assert res["ball_secondary_clearance_deg"] == pytest.approx(20.0, abs=0.9)
        assert res["ball_land_width_mm"] == pytest.approx(0.85, abs=0.10)
        assert res["center_gouge_detected"] is False
        assert res["blend_gouge_detected"] is False
        assert res["undercut_detected"] is False
        assert len(res["cutting_edge_3d"]) >= 8
        assert len(res["meridional_profile_2d"]) >= 8

    def test_analytical_corner_radius_toroidal_3d_metrology(self) -> None:
        solid = _build_analytical_ball_or_toroidal_solid(
            diameter_mm=12.0,
            stickout_mm=40.0,
            nose_radius_mm=2.0,
            helix_angle_deg=30.0,
            primary_deg=8.5,
            secondary_deg=19.0,
            land_width_mm=0.80,
            num_flutes=2,
            z_hel_start_mm=26.0,
        )
        plugin = GrindingSubtractivePlugin()
        plugin.initialize_workpiece(
            {
                "manifold": solid,
                "diameter_mm": 12.0,
                "length_mm": 40.0,
                "stickout_mm": 40.0,
            }
        )

        res = plugin.inspect_ball_nose_metrology(
            {
                "flute_angle_deg": 0.0,
                "z_ref_mm": 38.0,
                "helix_angle_deg": 30.0,
                "nominal_diameter_mm": 12.0,
                "nose_radius_mm": 2.0,
                "meridian_angle_deg": 45.0,
                "min_land_width_mm": 0.25,
            }
        )

        assert res["slice_mode"] == "ball_meridional"
        assert res["nose_kind"] == "corner_radius"
        assert res["measured_nose_radius_mm"] == pytest.approx(2.0, abs=0.06)
        assert res["nose_profile_max_dev_mm"] <= 0.06
        assert res["ball_primary_clearance_deg"] == pytest.approx(8.5, abs=0.6)
        assert res["ball_secondary_clearance_deg"] == pytest.approx(19.0, abs=0.9)
        assert res["ball_land_width_mm"] == pytest.approx(0.80, abs=0.10)
        assert res["center_gouge_detected"] is False
        assert res["blend_gouge_detected"] is False
        assert res["undercut_detected"] is False

    def test_detects_center_chisel_gouge_and_nose_helix_blend_step_gouge(self) -> None:
        base_solid = _build_analytical_ball_or_toroidal_solid(
            diameter_mm=10.0,
            stickout_mm=40.0,
            nose_radius_mm=5.0,
            helix_angle_deg=30.0,
            primary_deg=9.0,
            secondary_deg=20.0,
            land_width_mm=0.85,
            num_flutes=2,
        )

        # 1. Inject center chisel gouge at ball apex (0, 0, 40.0)
        scoop = m3d.Manifold.sphere(1.15, circular_segments=48).translate([0.0, 0.0, 40.35])
        gouged_center = base_solid - scoop
        p_center = GrindingSubtractivePlugin()
        p_center.initialize_workpiece(
            {"manifold": gouged_center, "diameter_mm": 10.0, "length_mm": 40.0, "stickout_mm": 40.0}
        )
        r_center = p_center.inspect_ball_nose_metrology(
            {
                "flute_angle_deg": 0.0,
                "z_ref_mm": 35.0,
                "helix_angle_deg": 30.0,
                "nominal_diameter_mm": 10.0,
                "nose_radius_mm": 5.0,
            }
        )
        assert r_center["center_gouge_detected"] is True
        assert r_center["undercut_detected"] is True
        assert any("center" in reason or "chisel" in reason for reason in r_center["center_gouge_reasons"])

        # 2. Inject radial blend step gouge right at nose-to-helix equator z_center = 35.0 mm
        notch_box = m3d.Manifold.cube([1.5, 2.0, 0.8], center=True).translate([4.65, 0.0, 35.0])
        gouged_blend = base_solid - notch_box
        p_blend = GrindingSubtractivePlugin()
        p_blend.initialize_workpiece(
            {"manifold": gouged_blend, "diameter_mm": 10.0, "length_mm": 40.0, "stickout_mm": 40.0}
        )
        r_blend = p_blend.inspect_ball_nose_metrology(
            {
                "flute_angle_deg": 0.0,
                "z_ref_mm": 35.0,
                "helix_angle_deg": 30.0,
                "nominal_diameter_mm": 10.0,
                "nose_radius_mm": 5.0,
            }
        )
        assert r_blend["blend_gouge_detected"] is True
        assert r_blend["undercut_detected"] is True
        assert len(r_blend["blend_gouge_reasons"]) >= 1

    def test_backward_compatibility_with_endface_and_radial_od_queries(self) -> None:
        blank = build_workpiece_blank_solid(diameter_mm=10.0, length_mm=40.0, stickout_mm=40.0)
        plugin = GrindingSubtractivePlugin()
        plugin.initialize_workpiece(
            {"workpiece_solid": blank, "diameter_mm": 10.0, "length_mm": 40.0, "stickout_mm": 40.0}
        )

        ef = plugin.inspect_result({"flute_angle_deg": 0.0, "radius_mm": 3.75})
        assert "slice_mode" not in ef
        assert ef["is_unmodified_blank"] is True

        rad = plugin.inspect_result({"slice_mode": "radial_od", "z_slice_mm": 20.0, "flute_angle_deg": 0.0})
        assert rad["slice_mode"] == "radial_od"
        assert rad["measured_outer_diameter_mm"] == pytest.approx(10.0, abs=0.05)


class TestM14BallNose5AxisSynthesizerAndSil:
    """Cycle 2 (`M14.1 + M14.2`): 5-axis `XYZ+B+C` Ball-Nose & Toroidal CAM, Cert Gate & Loopback SIL."""

    @staticmethod
    def _load_machine(machine_id: str):
        from pathlib import Path
        from machine_sim.core.manifest_schema import MachineManifest

        m_dir = Path(__file__).resolve().parents[2] / "machines" / machine_id
        manifest = MachineManifest.model_validate_json(
            (m_dir / "machine.json").read_text(encoding="utf-8")
        )
        return manifest, m_dir

    @staticmethod
    def _load_wheels():
        from pathlib import Path
        from machine_sim.certification.workspace_catalog import load_workspace_wheel_recipes

        wheel_lib_dir = Path(__file__).resolve().parents[3] / "resources" / "wheel_library"
        return {w.wheel_type.upper(): w for w in load_workspace_wheel_recipes(wheel_lib_dir)}

    def test_5axis_ball_nose_d10_unequal_4flute_worn_12v9_cert_pass_and_c1_continuity(self) -> None:
        from machine_sim.cam.ballnose_5axis_synthesizer import (
            BallNoseCamParams,
            synthesize_ballnose_5axis_cam,
        )
        from machine_sim.certification.workspace_catalog import GrinderToolRecipe

        manifest, m_dir = self._load_machine("custom_5axis_xyzbc_grinder")
        wheels = self._load_wheels()
        worn_12v9 = wheels["12V9"].model_copy(update={"current_wear_mm": 0.25})

        recipe = GrinderToolRecipe(
            recipe_id="m14_ball_d10_z4_unequal",
            name="M14 D10 Unequal 4F Ball-Nose",
            diameter_mm=10.0,
            flute_length_mm=14.0,
            overall_length_mm=70.0,
            shank_diameter_mm=10.0,
            stickout_mm=40.0,
            helix_angle_deg=30.0,
            num_flutes=4,
            flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
            c0_datum_deg=358.0,
            primary_clearance_deg=9.0,
            secondary_clearance_deg=20.0,
            primary_land_width_mm=0.80,
        )
        params = BallNoseCamParams(
            cycle_mode="ball_nose",
            flute_length_mm=14.0,
            rough_passes=1,
            finish_passes=1,
            spark_out_passes=1,
            include_setter_probe=True,
        )
        res = synthesize_ballnose_5axis_cam(
            manifest,
            recipe,
            wheel_recipe=worn_12v9,
            params=params,
            machine_dir=m_dir,
        )

        assert res.smc606_plan.allow_live_hardware is False
        assert res.smc606_plan.latch_mode == "single_shot_in20"
        assert res.smc606_plan.unwrapped_flute_c_deg == [358.0, 443.0, 538.0, 623.0]

        swept_segs = [s for s in res.smc606_plan.segments if s.motion_domain == "xyz_b_c_swept"]
        assert len(swept_segs) >= 12
        assert any(
            abs(s.delta_axes.get("B", 0.0)) > 0.25 and abs(s.delta_axes.get("C", 0.0)) > 0.25
            for s in swept_segs
        )

        cert = res.certification_report
        assert cert.verdict == "PASS", cert.failure_reasons
        assert cert.trajectory_safety.critical_crash_count == 0
        assert cert.subtractive_summary.is_watertight_stl is True
        assert cert.gate_checks["all_ball_flutes_in_tolerance"] is True
        assert cert.gate_checks["all_radial_slices_in_tolerance"] is True
        assert len(cert.ball_nose_results) == 4
        for bf in cert.ball_nose_results:
            assert bf.flute_pass is True
            assert bf.center_gouge_detected is False
            assert bf.blend_gouge_detected is False
            assert bf.measured_nose_radius_mm == pytest.approx(5.0, abs=0.08)
            assert bf.nose_profile_max_dev_mm <= 0.08

    def test_5axis_ball_nose_d4_11v9_and_d20_1a1_and_loopback_sil(self) -> None:
        from machine_sim.cam.ballnose_5axis_synthesizer import (
            BallNoseCamParams,
            synthesize_ballnose_5axis_cam,
        )
        from machine_sim.cam.smc606_sil_runner import run_smc606_closed_loop_sil
        from machine_sim.certification.workspace_catalog import GrinderToolRecipe

        manifest, m_dir = self._load_machine("custom_5axis_xyzbc_grinder")
        wheels = self._load_wheels()
        worn_11v9 = wheels["11V9"].model_copy(update={"current_wear_mm": 0.20})
        worn_1a1 = wheels["1A1"].model_copy(update={"current_wear_mm": 0.30})

        # 1. Ø4 mm (`R_ball = 2.0 mm`), 3 flutes, worn 11V9 + closed-loop 127.0.0.1 SIL
        r_d4 = GrinderToolRecipe(
            recipe_id="m14_ball_d4_z3",
            name="M14 D4 3F Ball-Nose",
            diameter_mm=4.0,
            flute_length_mm=9.0,
            overall_length_mm=50.0,
            shank_diameter_mm=4.0,
            stickout_mm=28.0,
            helix_angle_deg=30.0,
            num_flutes=3,
            flute_c_angles_deg=[0.0, 120.0, 240.0],
            c0_datum_deg=15.0,
            primary_clearance_deg=9.0,
            secondary_clearance_deg=20.0,
            primary_land_width_mm=0.42,
        )
        res_d4 = synthesize_ballnose_5axis_cam(
            manifest,
            r_d4,
            wheel_recipe=worn_11v9,
            params=BallNoseCamParams(
                cycle_mode="ball_nose",
                flute_length_mm=9.0,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=True,
            ),
            machine_dir=m_dir,
        )
        assert res_d4.certification_report.verdict == "PASS", res_d4.certification_report.failure_reasons
        assert res_d4.certification_report.ball_nose_results[0].measured_nose_radius_mm == pytest.approx(
            2.0, abs=0.08
        )

        sil_rep = run_smc606_closed_loop_sil(
            res_d4.smc606_plan,
            manifest,
            tool_recipe=r_d4,
            wheel_recipe=worn_11v9,
            targets=res_d4.certification_report.targets,
            host="127.0.0.1",
            allow_live_hardware=False,
            machine_dir=m_dir,
            steps_per_cut_segment=1,
            steps_per_rapid_segment=1,
        )
        assert sil_rep.sil_pass is True, sil_rep.failure_reasons
        assert sil_rep.allow_live_hardware is False
        assert sil_rep.probe_in20_latched is True
        assert sil_rep.all_ball_flutes_pass is True
        assert sil_rep.is_watertight_stock is True

        # 2. Ø20 mm (`R_ball = 10.0 mm`), 2 flutes, worn 1A1
        r_d20 = GrinderToolRecipe(
            recipe_id="m14_ball_d20_z2",
            name="M14 D20 2F Ball-Nose",
            diameter_mm=20.0,
            flute_length_mm=20.0,
            overall_length_mm=90.0,
            shank_diameter_mm=20.0,
            stickout_mm=48.0,
            helix_angle_deg=30.0,
            num_flutes=2,
            flute_c_angles_deg=[0.0, 180.0],
            c0_datum_deg=0.0,
            primary_clearance_deg=8.5,
            secondary_clearance_deg=19.0,
            primary_land_width_mm=1.10,
        )
        res_d20 = synthesize_ballnose_5axis_cam(
            manifest,
            r_d20,
            wheel_recipe=worn_1a1,
            params=BallNoseCamParams(
                cycle_mode="ball_nose",
                flute_length_mm=20.0,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=True,
            ),
            machine_dir=m_dir,
        )
        assert res_d20.certification_report.verdict == "PASS", res_d20.certification_report.failure_reasons
        assert res_d20.certification_report.ball_nose_results[0].measured_nose_radius_mm == pytest.approx(
            10.0, abs=0.08
        )

    def test_5axis_corner_radius_toroidal_complete_regrind_pass_and_bounds(self) -> None:
        from machine_sim.cam.ballnose_5axis_synthesizer import (
            BallNoseCamParams,
            synthesize_ballnose_5axis_cam,
        )
        from machine_sim.certification.workspace_catalog import GrinderToolRecipe

        manifest, m_dir = self._load_machine("custom_5axis_xyzbc_grinder")
        wheels = self._load_wheels()
        worn_12v9 = wheels["12V9"].model_copy(update={"current_wear_mm": 0.15})

        recipe = GrinderToolRecipe(
            recipe_id="m14_toroid_d12_r2_z4",
            name="M14 D12 R2 Toroidal 4F",
            diameter_mm=12.0,
            flute_length_mm=14.0,
            overall_length_mm=75.0,
            shank_diameter_mm=12.0,
            stickout_mm=42.0,
            helix_angle_deg=30.0,
            num_flutes=4,
            flute_c_angles_deg=[0.0, 90.0, 180.0, 270.0],
            c0_datum_deg=10.0,
            primary_clearance_deg=8.5,
            secondary_clearance_deg=19.5,
            primary_land_width_mm=0.85,
        )

        res = synthesize_ballnose_5axis_cam(
            manifest,
            recipe,
            wheel_recipe=worn_12v9,
            params=BallNoseCamParams(
                cycle_mode="corner_radius",
                corner_radius_mm=2.0,
                flute_length_mm=14.0,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=1,
                include_setter_probe=True,
            ),
            machine_dir=m_dir,
        )
        cert = res.certification_report
        assert cert.verdict == "PASS", cert.failure_reasons
        assert cert.gate_checks["all_flutes_in_tolerance"] is True
        assert cert.gate_checks["all_ball_flutes_in_tolerance"] is True
        assert cert.gate_checks["all_radial_slices_in_tolerance"] is True
        for bf in cert.ball_nose_results:
            assert bf.nose_kind == "corner_radius"
            assert bf.measured_nose_radius_mm == pytest.approx(2.0, abs=0.08)
            assert bf.blend_gouge_detected is False
            assert bf.center_gouge_detected is False

        # Reject out-of-range R_corner (< 0.5 mm or > 4.0 mm) and accept exact 0.5 / 4.0 mm bounds
        assert BallNoseCamParams(cycle_mode="corner_radius", corner_radius_mm=0.5).corner_radius_mm == 0.5
        assert BallNoseCamParams(cycle_mode="corner_radius", corner_radius_mm=4.0).corner_radius_mm == 4.0
        with pytest.raises(ValueError, match="corner_radius_mm"):
            BallNoseCamParams(cycle_mode="corner_radius", corner_radius_mm=0.25)
        with pytest.raises(ValueError, match="corner_radius_mm"):
            BallNoseCamParams(cycle_mode="corner_radius", corner_radius_mm=4.5)

        # Reject out-of-range tool diameter (< Ø4 mm or > Ø20 mm) and R_corner >= D/2 - 0.35 mm
        with pytest.raises(ValueError, match="4..20"):
            synthesize_ballnose_5axis_cam(
                manifest,
                recipe.model_copy(update={"diameter_mm": 3.0}),
                wheel_recipe=worn_12v9,
                params=BallNoseCamParams(cycle_mode="ball_nose"),
                machine_dir=m_dir,
            )
        with pytest.raises(ValueError, match="4..20"):
            synthesize_ballnose_5axis_cam(
                manifest,
                recipe.model_copy(update={"diameter_mm": 22.0}),
                wheel_recipe=worn_12v9,
                params=BallNoseCamParams(cycle_mode="ball_nose"),
                machine_dir=m_dir,
            )
        with pytest.raises(ValueError, match="corner_radius_mm"):
            synthesize_ballnose_5axis_cam(
                manifest,
                recipe.model_copy(update={"diameter_mm": 5.0}),
                wheel_recipe=worn_12v9,
                params=BallNoseCamParams(cycle_mode="corner_radius", corner_radius_mm=2.5),
                machine_dir=m_dir,
            )

    def test_4axis_grinder_rejects_spherical_interpolation_and_passes_corner_chamfer(self) -> None:
        from machine_sim.cam.ballnose_5axis_synthesizer import (
            BallNoseCamParams,
            synthesize_ballnose_5axis_cam,
        )
        from machine_sim.certification.workspace_catalog import GrinderToolRecipe

        manifest_4ax, m_dir_4ax = self._load_machine("mr_ae20_4axis_grinder")
        wheels = self._load_wheels()
        wheel_12v9 = wheels["12V9"]

        recipe_4ax = GrinderToolRecipe(
            recipe_id="m14_4ax_chamfer_d10",
            name="M14 4-Axis Corner Chamfer D10",
            diameter_mm=10.0,
            flute_length_mm=12.0,
            overall_length_mm=70.0,
            shank_diameter_mm=10.0,
            stickout_mm=38.0,
            helix_angle_deg=30.0,
            num_flutes=4,
            flute_c_angles_deg=[0.0, 90.0, 180.0, 270.0],
            c0_datum_deg=0.0,
            primary_clearance_deg=8.0,
            secondary_clearance_deg=None,
            primary_land_width_mm=0.80,
        )

        with pytest.raises(ValueError, match="axis.*B|5-axis"):
            synthesize_ballnose_5axis_cam(
                manifest_4ax,
                recipe_4ax,
                wheel_recipe=wheel_12v9,
                params=BallNoseCamParams(cycle_mode="ball_nose"),
                machine_dir=m_dir_4ax,
            )

        with pytest.raises(ValueError, match="axis.*B|5-axis"):
            synthesize_ballnose_5axis_cam(
                manifest_4ax,
                recipe_4ax,
                wheel_recipe=wheel_12v9,
                params=BallNoseCamParams(cycle_mode="corner_radius", corner_radius_mm=1.5),
                machine_dir=m_dir_4ax,
            )

        for cw, ca in ((0.75, 45.0), (1.20, 30.0)):
            res_chamfer = synthesize_ballnose_5axis_cam(
                manifest_4ax,
                recipe_4ax,
                wheel_recipe=wheel_12v9,
                params=BallNoseCamParams(
                    cycle_mode="corner_chamfer",
                    chamfer_width_mm=cw,
                    chamfer_angle_deg=ca,
                    flute_length_mm=12.0,
                    rough_passes=0,
                    finish_passes=1,
                    spark_out_passes=0,
                    include_setter_probe=True,
                ),
                machine_dir=m_dir_4ax,
            )
            assert res_chamfer.certification_report.verdict == "PASS", (
                res_chamfer.certification_report.failure_reasons
            )
            assert res_chamfer.certification_report.trajectory_safety.critical_crash_count == 0
            assert res_chamfer.certification_report.subtractive_summary.is_watertight_stl is True

            # Verify genuine 3D conical chamfer OD reduction at midpoint height vs cylindrical body
            h_ch = cw * math.tan(math.radians(ca))
            z_mid = 38.0 - 0.5 * h_ch
            polys_mid = res_chamfer.plugin._stock.slice(z_mid).to_polygons()
            mid_od = max(2.0 * float(np.max(np.hypot(pl[:, 0], pl[:, 1]))) for pl in polys_mid)
            polys_body = res_chamfer.plugin._stock.slice(30.0).to_polygons()
            body_od = max(2.0 * float(np.max(np.hypot(pl[:, 0], pl[:, 1]))) for pl in polys_body)
            assert mid_od == pytest.approx(10.0 - cw, abs=0.08)
            assert body_od == pytest.approx(10.0, abs=0.05)

    def test_5axis_left_hand_helix_unequal_flutes_worn_wheels_and_extreme_toroids(self) -> None:
        from machine_sim.cam.ballnose_5axis_synthesizer import (
            BallNoseCamParams,
            synthesize_ballnose_5axis_cam,
        )
        from machine_sim.certification.workspace_catalog import GrinderToolRecipe

        manifest, m_dir = self._load_machine("custom_5axis_xyzbc_grinder")
        wheels = self._load_wheels()

        # 1. Left-hand helix (-30 deg) + unequal 4 flutes + heavy 0.50 mm wheel wear on 11V9 & 12V9
        lh_recipe = GrinderToolRecipe(
            recipe_id="m14_lh_ball_d10_z4_unequal",
            name="M14 LH -30 D10 Unequal 4F Ball-Nose",
            diameter_mm=10.0,
            flute_length_mm=14.0,
            overall_length_mm=70.0,
            shank_diameter_mm=10.0,
            stickout_mm=38.0,
            helix_angle_deg=-30.0,
            num_flutes=4,
            flute_c_angles_deg=[0.0, 85.0, 180.0, 265.0],
            c0_datum_deg=358.0,
            primary_clearance_deg=9.0,
            secondary_clearance_deg=20.0,
            primary_land_width_mm=0.80,
        )
        for ws_key in ("11V9", "12V9"):
            worn_w = wheels[ws_key].model_copy(update={"current_wear_mm": 0.50})
            res_lh = synthesize_ballnose_5axis_cam(
                manifest,
                lh_recipe,
                wheel_recipe=worn_w,
                params=BallNoseCamParams(
                    cycle_mode="ball_nose",
                    flute_length_mm=14.0,
                    rough_passes=0,
                    finish_passes=1,
                    spark_out_passes=0,
                ),
                machine_dir=m_dir,
            )
            cert_lh = res_lh.certification_report
            assert cert_lh.verdict == "PASS", (ws_key, cert_lh.failure_reasons)
            assert len(cert_lh.ball_nose_results) == 4
            for bf in cert_lh.ball_nose_results:
                assert bf.flute_pass is True
                assert bf.nose_profile_max_dev_mm <= 0.08
                assert bf.center_gouge_detected is False
                assert bf.blend_gouge_detected is False

        # 2. Small Toroidal Ø4 mm / R_corner = 0.5 mm & Large-corner Ø10 mm / R_corner = 4.0 mm (r_flat = 1.0 mm)
        for d_val, r_c, stick_v, fl_len, land_v in (
            (4.0, 0.5, 30.0, 12.0, 0.35),
            (10.0, 4.0, 38.0, 16.0, 0.80),
        ):
            rec_tor = GrinderToolRecipe(
                recipe_id=f"m14_tor_d{int(d_val)}_r{r_c}",
                name=f"M14 Toroid D{d_val} R{r_c}",
                diameter_mm=d_val,
                flute_length_mm=fl_len,
                overall_length_mm=50.0 if d_val == 4.0 else 70.0,
                shank_diameter_mm=d_val,
                stickout_mm=stick_v,
                helix_angle_deg=30.0,
                num_flutes=2,
                flute_c_angles_deg=[0.0, 180.0],
                c0_datum_deg=0.0,
                primary_clearance_deg=9.0,
                secondary_clearance_deg=20.0,
                primary_land_width_mm=land_v,
            )
            res_tor = synthesize_ballnose_5axis_cam(
                manifest,
                rec_tor,
                wheel_recipe=wheels["11V9"].model_copy(update={"current_wear_mm": 0.20}),
                params=BallNoseCamParams(
                    cycle_mode="corner_radius",
                    corner_radius_mm=r_c,
                    flute_length_mm=fl_len,
                    rough_passes=0,
                    finish_passes=1,
                    spark_out_passes=0,
                ),
                machine_dir=m_dir,
            )
            cert_tor = res_tor.certification_report
            assert cert_tor.verdict == "PASS", (d_val, r_c, cert_tor.failure_reasons)
            assert cert_tor.targets.check_endface_metrology is True
            assert len(cert_tor.flute_results) == 2
            for bf in cert_tor.ball_nose_results:
                assert bf.measured_nose_radius_mm == pytest.approx(r_c, abs=0.08)


class TestM14Smc606PvtPostBenchSilAndFastApi:
    """Cycle 3 (`M14.3`): 5-Axis `SMC606-BAS` `PVT` Post, Loopback `PVT` Bench SIL & FastAPI."""

    def test_5axis_smc606_pvt_post_and_4axis_5axis_loopback_pvt_bench_sil(self) -> None:
        import hashlib
        from pathlib import Path

        from machine_sim.cam.ballnose_5axis_synthesizer import (
            BallNoseCamParams,
            synthesize_ballnose_5axis_cam,
        )
        from machine_sim.cam.helical_flute_synthesizer import (
            HelicalRegrindParams,
            synthesize_helical_regrind_cam,
        )
        from machine_sim.cam.smc600_basic_post import compile_smc600_basic_package
        from machine_sim.cam.smc600_bench_sil import run_smc600_pvt_bench_sil
        from machine_sim.cam.smc600_pvt_post import compile_smc600_pvt_package
        from machine_sim.certification.workspace_catalog import (
            GrinderToolRecipe,
            load_workspace_wheel_recipes,
        )
        from machine_sim.core.manifest_schema import MachineManifest

        studio_root = Path(__file__).resolve().parents[2]
        evidence_path = studio_root.parent / "docs" / "evidence" / "smc604-606-bench-status.json"
        sha_before = hashlib.sha256(evidence_path.read_bytes()).hexdigest()

        wheels = {
            w.wheel_type.upper(): w
            for w in load_workspace_wheel_recipes(studio_root.parent / "resources" / "wheel_library")
        }

        # 1. 5-Axis `XYZ+B+C` Ball-Nose -> `SMC606-BAS` 5-Axis PVT Package (`ReviewOnly=1`)
        m5_dir = studio_root / "machines" / "custom_5axis_xyzbc_grinder"
        manifest_5ax = MachineManifest.model_validate_json(
            (m5_dir / "machine.json").read_text(encoding="utf-8")
        )
        recipe_5ax = GrinderToolRecipe(
            recipe_id="m14_pvt_ball_d10",
            name="M14 PVT D10 2F Ball-Nose",
            diameter_mm=10.0,
            flute_length_mm=14.0,
            overall_length_mm=70.0,
            shank_diameter_mm=10.0,
            stickout_mm=40.0,
            helix_angle_deg=30.0,
            num_flutes=2,
            flute_c_angles_deg=[0.0, 180.0],
            c0_datum_deg=358.0,
            primary_clearance_deg=9.0,
            secondary_clearance_deg=20.0,
            primary_land_width_mm=0.80,
        )
        syn_5ax = synthesize_ballnose_5axis_cam(
            manifest_5ax,
            recipe_5ax,
            wheel_recipe=wheels["12V9"],
            params=BallNoseCamParams(
                cycle_mode="ball_nose",
                flute_length_mm=14.0,
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_setter_probe=True,
            ),
            machine_dir=m5_dir,
        )
        assert syn_5ax.certification_report.verdict == "PASS", (
            syn_5ax.certification_report.failure_reasons
        )

        # Scalar SMCLineUnit post MUST reject simultaneous 5-axis `xyz_b_c_swept` plans
        with pytest.raises(ValueError, match="xyz_b_c_swept|PVT"):
            compile_smc600_basic_package(
                syn_5ax.smc606_plan,
                syn_5ax.certification_report,
                allow_live_hardware=False,
            )

        with pytest.raises(PermissionError):
            compile_smc600_pvt_package(
                syn_5ax.smc606_plan,
                syn_5ax.certification_report,
                allow_live_hardware=True,
            )

        pvt_5ax = compile_smc600_pvt_package(
            syn_5ax.smc606_plan,
            syn_5ax.certification_report,
            allow_live_hardware=False,
        )
        assert pvt_5ax.controller_family == "SMC606-BAS"
        assert pvt_5ax.review_only == 1
        assert pvt_5ax.allow_live_hardware is False
        assert pvt_5ax.static_audit.audit_pass is True
        assert pvt_5ax.static_audit.sdk_export_count == 1014
        assert pvt_5ax.kinematic_audit.audit_pass is True
        assert pvt_5ax.kinematic_audit.feed_metric_invariant is True
        assert pvt_5ax.kinematic_audit.max_overshoot == 0.0
        assert "SMCPvtTableUnit(4," in pvt_5ax.basic_source
        assert "PvtAxisCount=5" in pvt_5ax.basic_source
        assert "SMCPvtMove(PvtAxisCount, PvtAxes(0))" in pvt_5ax.basic_source
        assert any(t.axes == ["X", "Y", "Z", "C", "B"] and t.axis_indices == [0, 1, 2, 3, 4] for t in pvt_5ax.pvt_tables)
        assert pvt_5ax.kinematic_audit.naive_smcline_hypothesis_spread_ratio > 1.05
        for tbl in pvt_5ax.pvt_tables:
            avg_spd = tbl.contact_arc_length_mm / max(1e-6, tbl.time_s[-1])
            assert tbl.peak_contact_speed_mm_s >= avg_spd - 1e-5
            assert tbl.peak_contact_speed_mm_s <= 6.0 * avg_spd + 0.5

        # Loopback `127.0.0.1` Protocol v1 PVT Bench SIL on 5-axis `XYZ+B+C`
        with pytest.raises(PermissionError):
            run_smc600_pvt_bench_sil(pvt_5ax, allow_live_hardware=True)
        with pytest.raises(PermissionError):
            run_smc600_pvt_bench_sil(pvt_5ax, host="192.168.1.100", allow_live_hardware=False)

        bench_5ax = run_smc600_pvt_bench_sil(
            pvt_5ax,
            plan=syn_5ax.smc606_plan,
            manifest=manifest_5ax,
            tool_recipe=syn_5ax.certification_report.tool_recipe,
            wheel_recipe=wheels["12V9"],
            host="127.0.0.1",
            allow_live_hardware=False,
            machine_dir=m5_dir,
        )
        assert bench_5ax.qualification_status == "SIL_SIMULATED_PASS"
        assert bench_5ax.hardware_connected is False
        assert bench_5ax.allow_live_hardware is False
        assert bench_5ax.max_active_pvt_axes == 5
        assert bench_5ax.executed_pvt_tables == len(pvt_5ax.pvt_tables)
        assert bench_5ax.passed_cases == bench_5ax.total_cases

        # 2. Loopback `127.0.0.1` Protocol v1 PVT Bench SIL on 4-axis `XYZ+C` (`SMC604-BAS`)
        m4_dir = studio_root / "machines" / "mr_ae20_4axis_grinder"
        manifest_4ax = MachineManifest.model_validate_json(
            (m4_dir / "machine.json").read_text(encoding="utf-8")
        )
        syn_4ax = synthesize_helical_regrind_cam(
            manifest_4ax,
            GrinderToolRecipe(
                recipe_id="m14_pvt_4ax_d10",
                name="M14 PVT 4Ax D10",
                diameter_mm=10.0,
                flute_length_mm=14.0,
                overall_length_mm=70.0,
                shank_diameter_mm=10.0,
                stickout_mm=38.0,
                helix_angle_deg=30.0,
                num_flutes=2,
                flute_c_angles_deg=[0.0, 180.0],
                c0_datum_deg=0.0,
                primary_clearance_deg=8.5,
                secondary_clearance_deg=20.0,
                primary_land_width_mm=0.80,
            ),
            wheel_recipe=wheels["12V9"],
            params=HelicalRegrindParams(
                cycle_mode="helical_od_gash",
                rough_passes=0,
                finish_passes=1,
                spark_out_passes=0,
                include_end_gash=False,
                include_setter_probe=True,
            ),
            machine_dir=m4_dir,
        )
        pvt_4ax = compile_smc600_pvt_package(
            syn_4ax.smc606_plan,
            syn_4ax.certification_report,
            allow_live_hardware=False,
        )
        bench_4ax = run_smc600_pvt_bench_sil(
            pvt_4ax,
            plan=syn_4ax.smc606_plan,
            manifest=manifest_4ax,
            tool_recipe=syn_4ax.certification_report.tool_recipe,
            wheel_recipe=wheels["12V9"],
            host="127.0.0.1",
            allow_live_hardware=False,
            machine_dir=m4_dir,
        )
        assert bench_4ax.qualification_status == "SIL_SIMULATED_PASS"
        assert bench_4ax.controller_family == "SMC604-BAS"
        assert bench_4ax.max_active_pvt_axes == 4
        assert bench_4ax.executed_pvt_tables == len(pvt_4ax.pvt_tables)

        sha_after = hashlib.sha256(evidence_path.read_bytes()).hexdigest()
        assert sha_after == sha_before

    def test_fastapi_synthesize_ballnose_5axis_endpoint_artifacts_and_ws_metrology(self) -> None:
        from fastapi.testclient import TestClient
        from machine_sim.server.app import create_app

        client = TestClient(create_app())

        # 1. Hard-locked `allow_live_hardware=True` -> HTTP 403
        r_403 = client.post(
            "/api/machines/custom_5axis_xyzbc_grinder/cam/synthesize-ballnose-5axis",
            json={"cycle_mode": "ball_nose", "allow_live_hardware": True},
        )
        assert r_403.status_code == 403

        # 2. Requesting full spherical interpolation on 4-axis machine -> HTTP 400
        r_400 = client.post(
            "/api/machines/mr_ae20_4axis_grinder/cam/synthesize-ballnose-5axis",
            json={"cycle_mode": "ball_nose", "allow_live_hardware": False},
        )
        assert r_400.status_code == 400

        # 3. 5-axis Ball-Nose synthesis + cached `.pvt.json`, `.bas`, `.bench_sil.json`, `_ground.stl`
        r_ok = client.post(
            "/api/machines/custom_5axis_xyzbc_grinder/cam/synthesize-ballnose-5axis",
            json={
                "tool_recipe_id": "10mm_4flute_standard",
                "flute_c_angles_deg": [0.0, 180.0],
                "c0_datum_deg": 358.0,
                "cycle_mode": "ball_nose",
                "rough_passes": 0,
                "finish_passes": 1,
                "spark_out_passes": 0,
                "include_ball_gash": True,
                "include_pvt_package": True,
                "sync_to_session": True,
                "allow_live_hardware": False,
            },
        )
        assert r_ok.status_code == 200, r_ok.text
        data = r_ok.json()
        assert data["verdict"] == "PASS", data.get("failure_reasons")
        assert len(data["ball_nose_results"]) == 2
        assert data["pvt_package"]["controller_family"] == "SMC606-BAS"
        assert data["pvt_package"]["review_only"] == 1
        assert data["pvt_bench_sil"]["qualification_status"] == "SIL_SIMULATED_PASS"
        assert data["pvt_bench_sil"]["max_active_pvt_axes"] == 5

        for kind in ("nc", "smc606", "pvt", "bas", "bench_sil_json", "bench_sil_md", "stl"):
            r_art = client.get(
                f"/api/machines/custom_5axis_xyzbc_grinder/cam/latest/{kind}"
            )
            assert r_art.status_code == 200, (kind, r_art.text)
            assert len(r_art.content) > 32

        # 4. WebSocket `inspect_metrology` (`slice_mode="ball_meridional"`) on actual ground Toroidal stock
        with client.websocket_connect("/ws/sim") as ws:
            _ = ws.receive_json()  # Initial Pose
            ws.send_json({"cmd": "select_machine", "machine_id": "custom_5axis_xyzbc_grinder"})
            _ = ws.receive_json()  # Machine Loaded

            r_tor_ws = client.post(
                "/api/machines/custom_5axis_xyzbc_grinder/cam/synthesize-ballnose-5axis",
                json={
                    "tool_recipe_id": "10mm_4flute_standard",
                    "flute_c_angles_deg": [0.0, 180.0],
                    "c0_datum_deg": 10.0,
                    "cycle_mode": "corner_radius",
                    "corner_radius_mm": 2.0,
                    "rough_passes": 0,
                    "finish_passes": 1,
                    "spark_out_passes": 0,
                    "include_ball_gash": True,
                    "include_pvt_package": False,
                    "sync_to_session": True,
                    "allow_live_hardware": False,
                },
            )
            assert r_tor_ws.status_code == 200, r_tor_ws.text
            tor_data = r_tor_ws.json()
            assert tor_data["verdict"] == "PASS", tor_data.get("failure_reasons")
            slice_az = float(tor_data["ball_nose_results"][0]["slice_azimuth_deg"])

            ws.send_json(
                {
                    "cmd": "inspect_metrology",
                    "query": {
                        "slice_mode": "ball_meridional",
                        "meridian_angle_deg": 45.0,
                        "flute_angle_deg": slice_az,
                        "min_land_width_mm": 0.2,
                    },
                }
            )
            import json as _json

            saw_binary_mesh = False
            msg = None
            for _ in range(16):
                raw_ws = ws.receive()
                if "bytes" in raw_ws and raw_ws["bytes"] is not None:
                    assert raw_ws["bytes"][0] == 0x01
                    saw_binary_mesh = True
                    continue
                if "text" in raw_ws and raw_ws["text"] is not None:
                    cand = _json.loads(raw_ws["text"])
                    if cand.get("type") == "metrology_report":
                        msg = cand
                        break
            assert saw_binary_mesh is True
            assert msg is not None
            ws_rep = msg["report"]
            assert ws_rep["slice_mode"] == "ball_meridional"
            assert ws_rep["nose_kind"] == "corner_radius"
            assert ws_rep["measured_nose_radius_mm"] == pytest.approx(2.0, abs=0.08)
            assert ws_rep["undercut_detected"] is False


