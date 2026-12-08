"""Regression tests for STEP edge cases: pure sharp R_i=0, outer-skin CSK, notch Foil gap, hole radius trap & units."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import manifold3d as m3d
import numpy as np
import pytest

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from generate_golden_parts_l1_l2 import extrude_open_spine, make_plate_box
from machine_sim.builder.step_sheet_unfolder import unfold_step_sheet_metal
from step_writer import manifold_to_step


def test_pure_sharp_virtual_bend_without_any_cylinder_entities() -> None:
    """Sharp CAD corner with ZERO CYLINDRICAL_SURFACE entities must be classified VIRTUAL_SHARP (R_i=0, K=0.25)."""
    solid = extrude_open_spine([(0.0, 0.0), (80.0, 0.0), (80.0, 60.0)], 2.0, 200.0)
    raw = manifold_to_step(solid, "PureSharp_Ri0", cyl_radii_hint=()).encode("utf-8")
    r = unfold_step_sheet_metal(raw, filename="PureSharp_Ri0.step", use_din6935=True)
    assert r["ok"] is True and len(r["bends"]) == 1
    b = r["bends"][0]
    assert b["isVirtualBend"] is True
    assert b["bendKind"] == "VIRTUAL_SHARP"
    assert b["innerRadiusMm"] == pytest.approx(0.0, abs=1e-4)
    assert b["effectiveKFactor"] == pytest.approx(0.25, abs=1e-4)


def test_countersink_on_outer_larger_skin_filters_to_smallest_through_hole() -> None:
    """When countersink bevel sits on the larger-area outer skin, 2D flat cutout must still be 6.6mm (NOT 12.6mm)."""
    t3 = 3.0
    s_cs = make_plate_box(0.0, 120.0, 0.0, 200.0, 0.0, t3) + make_plate_box(120.0 - t3, 120.0, 0.0, 200.0, 0.0, 70.0)
    thru = m3d.Manifold.cylinder(10.0, 3.3, 3.3, 24).translate([55.0, 100.0, -3.0])
    cone_bot = m3d.Manifold.cylinder(2.8, 6.3, 3.3, 24).translate([55.0, 100.0, 0.0])
    s_cs = s_cs - thru - cone_bot
    cs_extra = [
        ("CONE", np.array([55.0, 100.0, 0.0]), np.array([0.0, 0.0, -1.0]), 6.3, math.radians(45.0)),
        ("CYL", np.array([55.0, 100.0, 0.0]), np.array([0.0, 0.0, 1.0]), 3.3, 0.0),
    ]
    raw = manifold_to_step(s_cs, "CSK_OuterSkin", cyl_radii_hint=(3.0, 6.0), extra_entities=cs_extra).encode("utf-8")
    r = unfold_step_sheet_metal(raw, filename="CSK_OuterSkin.step")
    assert r["ok"] is True
    holes = r["flat_pattern_2d"]["innerHoleLoops2D"]
    assert len(holes) == 1
    pts = np.array([[p["xMm"], p["yMm"]] for p in holes[0]], dtype=np.float64)
    assert float(np.ptp(pts[:, 0])) == pytest.approx(6.6, abs=0.15)
    assert float(np.ptp(pts[:, 1])) == pytest.approx(6.6, abs=0.15)


def test_through_hole_cylinders_do_not_poison_bend_inner_radius() -> None:
    """Two perpendicular through-hole cylinders (r=2, r=4) must NOT falsely pair to override R_i=5.0 bend fillet."""
    solid = extrude_open_spine([(0.0, 0.0), (80.0, 0.0), (80.0, 60.0)], 2.0, 200.0)
    raw = manifold_to_step(
        solid,
        "HoleRadiusTrap",
        cyl_radii_hint=(5.0, 7.0),
        extra_entities=[
            ("CYL", np.array([30.0, 0.0, 50.0]), np.array([0.0, 1.0, 0.0]), 2.0, 0.0),
            ("CYL", np.array([30.0, 0.0, 120.0]), np.array([0.0, 1.0, 0.0]), 4.0, 0.0),
        ],
    ).replace("through_hole", "").replace("bend_fillet", "").encode("utf-8")  # 100% unnamed real CAD cylinders
    r = unfold_step_sheet_metal(raw, filename="HoleRadiusTrap.step")
    assert r["ok"] is True and len(r["bends"]) == 1
    assert r["bends"][0]["innerRadiusMm"] == pytest.approx(5.0, abs=0.05)


def test_cutout_across_bend_foil_mesh_closes_solid_tabs_without_air_gap() -> None:
    """L3_03 solid metal tabs on both sides of the central 60mm notch must meet seamlessly at the hinge centerline."""
    p = _THIS_DIR / "parts" / "L3_03_Cutout_Across_Bend_2mm.step"
    r = unfold_step_sheet_metal(p.read_bytes(), filename=p.name)
    assert r["ok"] is True
    flanges = r["foil_hinge_tree"]["flanges"]
    assert len(flanges) == 2
    f0 = np.array([[v["x"], v["y"]] for v in flanges[0]["flatVertices"]])
    f1 = np.array([[v["x"], v["y"]] for v in flanges[1]["flatVertices"]])
    # On solid tab y in [0..65], F0 and F1 X-extents must touch/overlap slightly at hinge (zero 4.5mm gap)
    f0_tab = f0[f0[:, 1] < 65.0]
    f1_tab = f1[f1[:, 1] < 65.0]
    gap = max(f0_tab[:, 0].min() - f1_tab[:, 0].max(), f1_tab[:, 0].min() - f0_tab[:, 0].max())
    assert gap <= 0.1, f"Expected seamless solid tabs across notched bend, got gap={gap:.3f} mm"


def test_inch_and_metre_units_and_round_closed_pipe_rejection() -> None:
    """INCH & METRE STEP files scale accurately to mm; round closed pipe is rejected as CLOSED_TUBE."""
    s_in = extrude_open_spine([(0.0, 0.0), (80.0, 0.0), (80.0, 60.0)], 2.0, 200.0)
    r_in = unfold_step_sheet_metal(
        manifold_to_step(s_in, "Inch_L90", unit="inch", cyl_radii_hint=(2.0, 4.0)).encode("utf-8"),
        filename="Inch_L90.step",
    )
    assert r_in["ok"] is True and r_in["detected_unit"] == "inch"
    assert r_in["thickness_mm"] == pytest.approx(2.0, abs=0.05)
    assert r_in["bends"][0]["innerRadiusMm"] == pytest.approx(2.0, abs=0.05)

    s_m = extrude_open_spine([(0.0, 0.0), (0.08, 0.0), (0.08, 0.06)], 0.002, 0.2)
    st_m = manifold_to_step(s_m, "Metre_L90", unit="mm", cyl_radii_hint=(0.002, 0.004)).replace(
        "SI_UNIT(.MILLI.,.METRE.)", "SI_UNIT($,.METRE.)"
    )
    r_m = unfold_step_sheet_metal(st_m.encode("utf-8"), filename="Metre_L90.step")
    assert r_m["ok"] is True and r_m["detected_unit"] == "m"
    assert r_m["thickness_mm"] == pytest.approx(2.0, abs=0.05)

    pipe = m3d.Manifold.cylinder(200.0, 30.0, 30.0, 36) - m3d.Manifold.cylinder(220.0, 28.0, 28.0, 36).translate([0, 0, -10])
    r_pipe = unfold_step_sheet_metal(
        manifold_to_step(pipe, "RoundPipe", cyl_radii_hint=(28.0, 30.0)).encode("utf-8"),
        filename="RoundPipe.step",
    )
    assert r_pipe["ok"] is False and r_pipe["error_code"] == "ERR_NON_SHEET_METAL"
    assert r_pipe["classification"] == "CLOSED_TUBE"
