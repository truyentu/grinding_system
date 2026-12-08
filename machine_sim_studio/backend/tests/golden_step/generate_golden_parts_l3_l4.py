"""Generate L3 (8 industrial hard features) & L4 (5 mandatory traps) Golden `.STEP` files."""

from __future__ import annotations

import math
from pathlib import Path
from typing import List, Tuple

import manifold3d as m3d
import numpy as np

from generate_golden_parts_l1_l2 import extrude_open_spine, make_plate_box
from step_writer import manifold_to_step


def _hem_profile_solid(base_len: float, tab_len: float, t: float, gap: float, width_z: float) -> m3d.Manifold:
    """Build continuous 180-deg hem solid with inner gap `gap >= 0.08` and semicircular end fold."""
    r_in = max(0.04, 0.5 * gap)
    r_out = r_in + t
    cx, cy = base_len - r_out, r_out
    pts: List[Tuple[float, float]] = [(0.0, 0.0)]
    for k in range(13):
        a = -0.5 * math.pi + math.pi * (k / 12.0)
        pts.append((cx + r_out * math.cos(a), cy + r_out * math.sin(a)))
    pts.append((base_len - tab_len, 2.0 * r_out))
    pts.append((base_len - tab_len, 2.0 * r_out - t))
    for k in range(13):
        a = 0.5 * math.pi - math.pi * (k / 12.0)
        pts.append((cx + r_in * math.cos(a), cy + r_in * math.sin(a)))
    pts.append((0.0, t))
    return m3d.CrossSection([pts]).extrude(width_z)


def _bump_arc_solid(l1: float, l2: float, r_in: float, t: float, width_z: float, segs: int = 24) -> m3d.Manifold:
    """Build large-radius 90-deg curved arc (`Bump Bending`, R_i >> t)."""
    r_out = r_in + t
    cx, cy = l1, r_out
    pts: List[Tuple[float, float]] = [(0.0, 0.0)]
    for k in range(segs + 1):
        a = -0.5 * math.pi + 0.5 * math.pi * (k / segs)
        pts.append((cx + r_out * math.cos(a), cy + r_out * math.sin(a)))
    pts.append((cx + r_out, cy + l2))
    pts.append((cx + r_in, cy + l2))
    for k in range(segs + 1):
        a = -0.5 * math.pi * (k / segs)
        pts.append((cx + r_in * math.cos(a), cy + r_in * math.sin(a)))
    pts.append((0.0, t))
    return m3d.CrossSection([pts]).extrude(width_z)


def build_l3_and_l4_parts() -> List[Tuple[str, str]]:
    """Return list of `(filename, step_text)` for L3 (8 hard features) + L4 (5 mandatory traps)."""
    parts: List[Tuple[str, str]] = []
    t2 = 2.0

    # L3-01: Sharp Virtual Bend (R_i = 0, single outer cylinder hint R_o = t = 2.0 only)
    s11 = extrude_open_spine([(0.0, 0.0), (80.0, 0.0), (80.0, 60.0)], t2, 200.0)
    parts.append(("L3_01_Virtual_Bend_Sharp_Ri0_2mm.step", manifold_to_step(s11, "L3_01_Virtual_Bend_Sharp_Ri0_2mm", cyl_radii_hint=(2.0,))))

    # L3-02: L-Bracket with 2 circular through-holes + 1 rectangular slot
    l_base = make_plate_box(0.0, 120.0, 0.0, 200.0, 0.0, t2)
    l_wall = make_plate_box(120.0 - t2, 120.0, 0.0, 200.0, 0.0, 70.0)
    s12 = l_base + l_wall
    hole1 = m3d.Manifold.cylinder(10.0, 8.0, 8.0, 24).translate([45.0, 55.0, -4.0])
    hole2 = m3d.Manifold.cylinder(10.0, 8.0, 8.0, 24).translate([45.0, 145.0, -4.0])
    slot = make_plate_box(112.0, 126.0, 85.0, 115.0, 30.0, 44.0)
    s12 = s12 - hole1 - hole2 - slot
    parts.append(("L3_02_Holes_And_Slots_Bracket_2mm.step", manifold_to_step(s12, "L3_02_Holes_And_Slots_Bracket_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L3-03: Cutout Across Bend (60 mm central notch spanning through the bend line!)
    s13 = make_plate_box(0.0, 100.0, 0.0, 200.0, 0.0, t2) + make_plate_box(100.0 - t2, 100.0, 0.0, 200.0, 0.0, 60.0)
    notch = make_plate_box(82.0, 105.0, 70.0, 130.0, -5.0, 24.0)
    s13 = s13 - notch
    parts.append(("L3_03_Cutout_Across_Bend_2mm.step", manifold_to_step(s13, "L3_03_Cutout_Across_Bend_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L3-04: Countersink Holes Bracket (t=3mm, 2x M6 90-deg countersinks: cone outer dia 12.6, through dia 6.6)
    t3 = 3.0
    s14 = make_plate_box(0.0, 120.0, 0.0, 200.0, 0.0, t3) + make_plate_box(120.0 - t3, 120.0, 0.0, 200.0, 0.0, 70.0)
    cs_extra = []
    for cy_h in (60.0, 140.0):
        thru = m3d.Manifold.cylinder(10.0, 3.3, 3.3, 24).translate([55.0, cy_h, -3.0])
        cone = m3d.Manifold.cylinder(3.0, 3.3, 6.3, 24).translate([55.0, cy_h, 0.2])
        s14 = s14 - thru - cone
        cs_extra.append(("CONE", np.array([55.0, cy_h, t3]), np.array([0.0, 0.0, 1.0]), 6.3, math.radians(45.0)))
        cs_extra.append(("CYL", np.array([55.0, cy_h, 0.0]), np.array([0.0, 0.0, 1.0]), 3.3, 0.0))
    parts.append(("L3_04_Countersink_Holes_Bracket_3mm.step", manifold_to_step(s14, "L3_04_Countersink_Holes_Bracket_3mm", cyl_radii_hint=(3.0, 6.0), extra_entities=cs_extra)))

    # L3-05: Joggle Step Offset (offset = 10 mm, 2 opposing 90-deg bends with short connect wall)
    s15 = extrude_open_spine([(0.0, 0.0), (70.0, 0.0), (70.0, 10.0), (140.0, 10.0)], t2, 200.0)
    parts.append(("L3_05_Joggle_Step_Offset_2mm.step", manifold_to_step(s15, "L3_05_Joggle_Step_Offset_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L3-06: Closed 180-deg Hem (gap = 0.10 mm closed seam, t = 2.0 mm)
    s16 = _hem_profile_solid(100.0, 24.0, t2, gap=0.10, width_z=200.0)
    parts.append(("L3_06_Hem_180deg_Closed_2mm.step", manifold_to_step(s16, "L3_06_Hem_180deg_Closed_2mm", cyl_radii_hint=(0.05, 2.05))))

    # L3-07: Open 180-deg Hem (gap = 2.0 mm, t = 2.0 mm)
    s17 = _hem_profile_solid(100.0, 24.0, t2, gap=2.0, width_z=200.0)
    parts.append(("L3_07_Hem_180deg_Open_Gap2mm_2mm.step", manifold_to_step(s17, "L3_07_Hem_180deg_Open_Gap2mm_2mm", cyl_radii_hint=(1.0, 3.0))))

    # L3-08: Bump Large-Radius Arc (R_i = 60 mm, 90 deg, t = 2.0 mm, W = 200 mm)
    s18 = _bump_arc_solid(60.0, 60.0, r_in=60.0, t=t2, width_z=200.0, segs=24)
    parts.append(("L3_08_Bump_LargeRadius_Arc_R60_2mm.step", manifold_to_step(s18, "L3_08_Bump_LargeRadius_Arc_R60_2mm", cyl_radii_hint=(60.0, 62.0))))

    # L4-01: TRAP — Closed Rectangular Hollow Tube (60x60x200, t=2, NO open seam -> ERR_NON_SHEET_METAL)
    outer_sq = [(0.0, 0.0), (60.0, 0.0), (60.0, 60.0), (0.0, 60.0)]
    inner_sq = [(2.0, 2.0), (2.0, 58.0), (58.0, 58.0), (58.0, 2.0)]
    s19 = m3d.CrossSection([outer_sq, inner_sq]).extrude(200.0)
    parts.append(("L4_01_Trap_Closed_Tube_Square_2mm.step", manifold_to_step(s19, "L4_01_Trap_Closed_Tube_Square_2mm")))

    # L4-02: TRAP — Solid Machined Block 50x50x50 mm (-> ERR_NON_SHEET_METAL)
    s20 = m3d.Manifold.cube([50.0, 50.0, 50.0], False)
    parts.append(("L4_02_Trap_Solid_Block_50mm.step", manifold_to_step(s20, "L4_02_Trap_Solid_Block_50mm")))

    # L4-03: TRAP — Valid 3D folded part whose 2 orthogonal ear flanges OVERLAP in 2D when unfolded!
    b_ov = make_plate_box(0.0, 100.0, 0.0, 100.0, 0.0, t2)
    # Flange A along y=0 extends to x=-40 (at z=0..50); Flange B along x=0 extends to y=-40 (at z=0..50)
    # In 3D they only kiss at the corner (relief notch avoids 3D collision), but unfolded flat BOTH occupy [-40..0] x [-40..0]!
    ear_a = m3d.CrossSection([[(0.0, 0.0), (95.0, 0.0), (95.0, 45.0), (-35.0, 45.0), (-35.0, 12.0), (0.0, 12.0)]]).extrude(t2)
    # Place ear_a upright in XZ plane at y = 0..t2
    mat_a = [[1, 0, 0, 0], [0, 0, -1, t2], [0, 1, 0, 0]]
    ear_b = m3d.CrossSection([[(0.0, 0.0), (95.0, 0.0), (95.0, 45.0), (-35.0, 45.0), (-35.0, 12.0), (0.0, 12.0)]]).extrude(t2)
    # Place ear_b upright in YZ plane at x = 0..t2
    mat_b = [[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]]
    s21 = m3d.Manifold.batch_boolean([b_ov, ear_a.transform(mat_a), ear_b.transform(mat_b)], m3d.OpType.Add)
    parts.append(("L4_03_Trap_2D_SelfOverlap_Flanges_2mm.step", manifold_to_step(s21, "L4_03_Trap_2D_SelfOverlap_Flanges_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L4-04: TRAP — Locked Part Extraction Wrapped Channel (narrow 18mm mouth around 28mm punch + closed ends)
    b_lk = make_plate_box(0.0, 60.0, 0.0, 180.0, 0.0, t2)
    s22 = m3d.Manifold.batch_boolean([
        b_lk,
        make_plate_box(0.0, t2, 6.0, 174.0, 0.0, 62.0),
        make_plate_box(0.0, 21.0, 6.0, 174.0, 62.0 - t2, 62.0),
        make_plate_box(60.0 - t2, 60.0, 6.0, 174.0, 0.0, 62.0),
        make_plate_box(60.0 - 21.0, 60.0, 6.0, 174.0, 62.0 - t2, 62.0),
        make_plate_box(6.0, 54.0, 0.0, t2, 0.0, 56.0),
        make_plate_box(6.0, 54.0, 180.0 - t2, 180.0, 0.0, 56.0),
    ], m3d.OpType.Add)
    parts.append(("L4_04_Trap_Locked_Extraction_Box_2mm.step", manifold_to_step(s22, "L4_04_Trap_Locked_Extraction_Box_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L4-05: TRAP — Mid-Stroke Punch-Back Collision Deep Return Channel (web=65, side=65, return lip=45)
    s23 = extrude_open_spine([(0.0, 65.0), (0.0, 0.0), (65.0, 0.0), (65.0, 65.0), (20.0, 65.0)], t2, 240.0)
    parts.append(("L4_05_Trap_MidStroke_PunchBack_Collision_2mm.step", manifold_to_step(s23, "L4_05_Trap_MidStroke_PunchBack_Collision_2mm", cyl_radii_hint=(2.0, 4.0))))

    return parts


def write_all_l3_l4(out_dir: Path) -> List[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    written: List[Path] = []
    for fname, txt in build_l3_and_l4_parts():
        p = out_dir / fname
        p.write_text(txt, encoding="utf-8")
        written.append(p)
    return written
