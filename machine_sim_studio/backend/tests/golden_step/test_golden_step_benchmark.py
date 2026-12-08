"""Golden STEP Benchmark Suite (`>= 20` real `.STEP` parts across L1..L4, `STEP-3D-U1..U3`)."""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any, Dict

import pytest

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from generate_golden_parts_l1_l2 import write_all_l1_l2
from generate_golden_parts_l3_l4 import write_all_l3_l4
from machine_sim.builder.step_sheet_unfolder import unfold_step_sheet_metal
from machine_sim.builder.step_unfold_math import din6935_k_iso, hem_ba_bd

PARTS_DIR = _THIS_DIR / "parts"


def ensure_golden_step_files() -> Dict[str, Path]:
    """Ensure all 23 deterministic ISO-10303-21 `.step` fixtures exist on disk."""
    if len(list(PARTS_DIR.glob("*.step"))) < 23:
        write_all_l1_l2(PARTS_DIR)
        write_all_l3_l4(PARTS_DIR)
    return {p.name: p for p in sorted(PARTS_DIR.glob("*.step"))}


@pytest.fixture(scope="module")
def golden_files() -> Dict[str, Path]:
    files = ensure_golden_step_files()
    assert len(files) >= 20
    return files


def _run(files: Dict[str, Path], name: str, k: float = 0.44, din: bool = False) -> Dict[str, Any]:
    raw = files[name].read_bytes()
    res = unfold_step_sheet_metal(raw, filename=name, k_factor=k, use_din6935=din)
    assert res.get("unfold_elapsed_ms", 0.0) < 1000.0, f"{name} exceeded 1s budget: {res.get('unfold_elapsed_ms')} ms"
    return res


# --- L1: Basic 45 / 90 / 135 deg straight parallel profiles (6 parts) ---

def test_l1_01_l_bracket_90deg(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L1_01_L_Bracket_90deg_2mm.step")
    assert r["ok"] and r["thickness_mm"] == pytest.approx(2.0, abs=0.05)
    assert len(r["bends"]) == 1 and r["bends"][0]["bendAngleDeg"] == pytest.approx(90.0, abs=0.1)
    assert r["foil_hinge_tree"]["allBendsParallel"] is True
    assert len(r["flat_pattern_2d"]["outerContour2D"]) >= 4


def test_l1_02_l_bracket_acute_45deg(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L1_02_L_Bracket_Acute_45deg_2mm.step")
    assert r["ok"] and len(r["bends"]) == 1
    assert r["bends"][0]["bendAngleDeg"] == pytest.approx(45.0, abs=0.1)
    assert r["bends"][0]["bendDeductionMm"] > 10.0  # non-linear tan(67.5 deg) OSSB


def test_l1_03_l_bracket_obtuse_135deg(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L1_03_L_Bracket_Obtuse_135deg_2mm.step")
    assert r["ok"] and len(r["bends"]) == 1
    assert r["bends"][0]["bendAngleDeg"] == pytest.approx(135.0, abs=0.1)


def test_l1_04_u_channel_90deg_3mm(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L1_04_U_Channel_90deg_3mm.step")
    assert r["ok"] and r["thickness_mm"] == pytest.approx(3.0, abs=0.05)
    assert len(r["bends"]) == 2
    expected_flat = 180.0 + 2.0 * (0.5 * math.pi) * (2.0 + 0.44 * 3.0)
    assert r["flat_length_mm"] == pytest.approx(expected_flat, abs=0.15)


def test_l1_05_z_profile_up_and_down(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L1_05_Z_Profile_90deg_2mm.step")
    assert r["ok"] and len(r["bends"]) == 2
    dirs = {b["direction"] for b in r["bends"]}
    assert dirs == {"UP", "DOWN"}


def test_l1_06_hat_channel_4bends(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L1_06_Hat_Channel_4Bends_2mm.step")
    assert r["ok"] and len(r["bends"]) == 4
    assert {b["direction"] for b in r["bends"]} == {"UP", "DOWN"}
    assert len(r["foil_hinge_tree"]["flanges"]) == 5


# --- L2: Multi-axis 4-wall boxes & tapered non-parallel hopper (4 parts) ---

def test_l2_01_open_box_4walls_orthogonal(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L2_01_Open_Box_4Walls_90deg_2mm.step")
    assert r["ok"] and len(r["bends"]) == 4
    assert r["foil_hinge_tree"]["allBendsParallel"] is False
    assert r["flat_pattern_2d"]["hasSelfOverlap"] is False
    assert len(r["flat_pattern_2d"]["outerContour2D"]) >= 8  # cross-shaped blank, not rectangle


def test_l2_02_closed_seam_box_4walls_cycle_break(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L2_02_Closed_Seam_Box_4Walls_2mm.step")
    assert r["ok"] and len(r["bends"]) == 4
    assert r["foil_hinge_tree"]["allBendsParallel"] is False
    assert r["flat_pattern_2d"]["hasSelfOverlap"] is False


def test_l2_03_tapered_hopper_non_parallel_skew_bends(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L2_03_Tapered_Hopper_NonParallel_2mm.step")
    assert r["ok"] and len(r["bends"]) == 3
    assert r["foil_hinge_tree"]["allBendsParallel"] is False
    assert r["flat_pattern_2d"]["hasSelfOverlap"] is False
    # Verify non-orthogonal oblique hinge axes exist in Foil Hinge Tree
    hinges = r["foil_hinge_tree"]["hinges"]
    dots = [
        abs(hinges[i]["hingeAxisFlat"]["x"] * hinges[j]["hingeAxisFlat"]["x"]
            + hinges[i]["hingeAxisFlat"]["y"] * hinges[j]["hingeAxisFlat"]["y"])
        for i in range(len(hinges)) for j in range(i + 1, len(hinges))
    ]
    assert any(0.05 < d < 0.99 for d in dots), f"Expected skew non-orthogonal bend axes, got dots={dots}"


def test_l2_04_return_flange_enclosure_6bends(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L2_04_Return_Flange_Enclosure_6Bends_2mm.step")
    assert r["ok"] and len(r["bends"]) == 6
    assert r["foil_hinge_tree"]["allBendsParallel"] is False
    assert r["flat_pattern_2d"]["hasSelfOverlap"] is False


# --- L3: Hard industrial features (8 parts) ---

def test_l3_01_virtual_bend_sharp_ri_zero_and_din6935_clamp(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L3_01_Virtual_Bend_Sharp_Ri0_2mm.step", din=True)
    assert r["ok"] and len(r["bends"]) == 1
    b = r["bends"][0]
    assert b["isVirtualBend"] is True and b["innerRadiusMm"] == pytest.approx(0.0, abs=1e-4)
    assert b["bendKind"] == "VIRTUAL_SHARP"
    assert b["effectiveKFactor"] == pytest.approx(din6935_k_iso(0.0, 2.0), abs=1e-4) == pytest.approx(0.25, abs=1e-4)


def test_l3_02_holes_and_slots_in_flat_pattern(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L3_02_Holes_And_Slots_Bracket_2mm.step")
    assert r["ok"] and len(r["bends"]) == 1
    holes = r["flat_pattern_2d"]["innerHoleLoops2D"]
    assert len(holes) >= 3, f"Expected 2 circular holes + 1 slot in flat pattern, got {len(holes)}"


def test_l3_03_cutout_across_bend_merged_and_notched(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L3_03_Cutout_Across_Bend_2mm.step")
    assert r["ok"] and len(r["bends"]) == 1
    assert "COLLINEAR_SPLIT_BEND_MERGED" in r["diagnostics"]
    assert 125.0 <= r["bends"][0]["bendLengthMm"] <= 155.0  # 200mm - 60mm central notch = ~140mm


def test_l3_04_countersink_filtered_to_through_hole(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L3_04_Countersink_Holes_Bracket_3mm.step")
    assert r["ok"] and r["thickness_mm"] == pytest.approx(3.0, abs=0.05)
    assert len(r["bends"]) == 1 and r["bends"][0]["innerRadiusMm"] == pytest.approx(3.0, abs=0.1)
    assert r["bends"][0]["isVirtualBend"] is False
    cs_list = r["flat_pattern_2d"]["countersinks"]
    assert len(cs_list) == 2
    assert all(cs["throughDiameterMm"] == pytest.approx(6.6, abs=0.1) for cs in cs_list)
    assert "COUNTERSINK_FILTERED_TO_THROUGH_HOLE" in r["diagnostics"]


def test_l3_05_joggle_step_offset(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L3_05_Joggle_Step_Offset_2mm.step")
    assert r["ok"] and len(r["bends"]) == 2
    assert all(b["bendKind"] == "JOGGLE" for b in r["bends"])
    assert "JOGGLE_STEP_DETECTED" in r["diagnostics"]


def test_l3_06_hem_180deg_closed(golden_files: Dict[str, Path]) -> None:
    rc = _run(golden_files, "L3_06_Hem_180deg_Closed_2mm.step", k=0.38)
    assert rc["ok"] and len(rc["bends"]) == 1 and rc["bends"][0]["bendKind"] == "HEM_CLOSED"
    ba_c, _, bd_c = hem_ba_bd(2.0, gap_mm=0.10, k_hem=0.38)
    assert rc["bends"][0]["bendAllowanceMm"] == pytest.approx(ba_c, abs=0.25)
    assert math.isfinite(rc["bends"][0]["bendDeductionMm"]) and math.isfinite(bd_c)


def test_l3_07_hem_180deg_open_gap2mm_continuity(golden_files: Dict[str, Path]) -> None:
    ro = _run(golden_files, "L3_07_Hem_180deg_Open_Gap2mm_2mm.step", k=0.38)
    assert ro["ok"] and len(ro["bends"]) == 1 and ro["bends"][0]["bendKind"] == "HEM_OPEN"
    ba_o, _, bd_o = hem_ba_bd(2.0, gap_mm=2.0, k_hem=0.38)
    assert ro["bends"][0]["bendAllowanceMm"] == pytest.approx(ba_o, abs=0.25)
    assert math.isfinite(ro["bends"][0]["bendDeductionMm"]) and math.isfinite(bd_o)
    ba_0, _, bd_0 = hem_ba_bd(2.0, gap_mm=0.0, k_hem=0.38)
    ba_eps, _, bd_eps = hem_ba_bd(2.0, gap_mm=1e-6, k_hem=0.38)
    assert ba_eps == pytest.approx(ba_0, abs=1e-4) and bd_eps == pytest.approx(bd_0, abs=1e-4)


def test_l3_08_bump_large_radius_arc_r60(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L3_08_Bump_LargeRadius_Arc_R60_2mm.step")
    assert r["ok"] and len(r["bends"]) == 1
    b = r["bends"][0]
    assert b["bendKind"] == "BUMP_ARC" and b["innerRadiusMm"] == pytest.approx(60.0, abs=1.5)
    expected_ba = 0.5 * math.pi * (60.0 + 0.44 * 2.0)
    assert b["bendAllowanceMm"] == pytest.approx(expected_ba, abs=2.0)


# --- L4: Mandatory Traps (5 parts) ---

def test_l4_01_trap_closed_tube_rejected(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L4_01_Trap_Closed_Tube_Square_2mm.step")
    assert r["ok"] is False and r["error_code"] == "ERR_NON_SHEET_METAL"
    assert r["classification"] == "CLOSED_TUBE"


def test_l4_02_trap_solid_block_rejected(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L4_02_Trap_Solid_Block_50mm.step")
    assert r["ok"] is False and r["error_code"] == "ERR_NON_SHEET_METAL"


def test_l4_03_trap_2d_self_overlap_detected(golden_files: Dict[str, Path]) -> None:
    r = _run(golden_files, "L4_03_Trap_2D_SelfOverlap_Flanges_2mm.step")
    assert r["ok"] is True
    assert r["flat_pattern_2d"]["hasSelfOverlap"] is True
    assert len(r["flat_pattern_2d"]["overlapPairs"]) >= 1
    assert "FLAT_SELF_OVERLAP" in r["diagnostics"]


def test_l4_04_trap_locked_extraction_box(golden_files: Dict[str, Path]) -> None:
    rlk = _run(golden_files, "L4_04_Trap_Locked_Extraction_Box_2mm.step")
    assert rlk["ok"] and len(rlk["bends"]) == 6 and len(rlk["foil_hinge_tree"]["flanges"]) == 7
    assert all(len(fl["cadEdgeSegments"]) >= 6 for fl in rlk["foil_hinge_tree"]["flanges"])


def test_l4_05_trap_midstroke_punchback_collision(golden_files: Dict[str, Path]) -> None:
    rms = _run(golden_files, "L4_05_Trap_MidStroke_PunchBack_Collision_2mm.step")
    assert rms["ok"] and len(rms["bends"]) == 3 and len(rms["foil_hinge_tree"]["flanges"]) == 4
    assert all(len(fl["cadEdgeSegments"]) >= 6 for fl in rms["foil_hinge_tree"]["flanges"])


def test_edge_cases_din6935_bounds_and_invalid_step_inputs() -> None:
    assert 0.25 <= din6935_k_iso(0.0, 2.0) <= 0.50
    assert 0.25 <= din6935_k_iso(1e-6, 2.0) <= 0.50
    assert din6935_k_iso(20.0, 2.0) == pytest.approx(0.50, abs=1e-6)
    r_empty = unfold_step_sheet_metal(b"", filename="empty.step")
    assert r_empty["ok"] is False and r_empty["error_code"] == "ERR_INVALID_STEP_GEOMETRY"
    r_bad_ext = unfold_step_sheet_metal(b"ISO-10303-21;" + b" " * 64, filename="part.dxf")
    assert r_bad_ext["ok"] is False and r_bad_ext["error_code"] == "ERR_INVALID_STEP_GEOMETRY"
