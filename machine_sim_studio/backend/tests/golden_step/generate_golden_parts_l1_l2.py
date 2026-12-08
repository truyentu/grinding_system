"""Generate L1 (6 basic 45/90/135 deg) & L2 (4 multi-axis boxes/tapered hopper) Golden `.STEP` files."""

from __future__ import annotations

import math
from pathlib import Path
from typing import List, Sequence, Tuple

import manifold3d as m3d
import numpy as np

from step_writer import manifold_to_step


def extrude_open_spine(
    spine_xy: Sequence[Tuple[float, float]],
    thickness_mm: float,
    extrude_z_mm: float,
) -> m3d.Manifold:
    """Build a watertight thickened sheet-metal profile from an open 2D spine polyline."""
    pts = [np.array(p, dtype=np.float64) for p in spine_xy]
    m = len(pts)
    left, right = [], []
    for i in range(m):
        nsum = np.zeros(2, dtype=np.float64)
        if i > 0:
            d0 = pts[i] - pts[i - 1]
            d0 /= max(1e-9, float(np.linalg.norm(d0)))
            nsum += np.array([-d0[1], d0[0]])
        if i + 1 < m:
            d1 = pts[i + 1] - pts[i]
            d1 /= max(1e-9, float(np.linalg.norm(d1)))
            nsum += np.array([-d1[1], d1[0]])
        if i == 0 or i == m - 1:
            off = (nsum / max(1e-9, float(np.linalg.norm(nsum)))) * (0.5 * thickness_mm)
        else:
            denom = max(0.20, 0.5 * float(np.dot(nsum, nsum)))
            off = (nsum / denom) * (0.5 * thickness_mm)
        left.append((float(pts[i][0] + off[0]), float(pts[i][1] + off[1])))
        right.append((float(pts[i][0] - off[0]), float(pts[i][1] - off[1])))
    poly = left + list(reversed(right))
    arr = np.asarray(poly, dtype=np.float64)
    area = 0.5 * float(np.sum(arr[:, 0] * np.roll(arr[:, 1], -1) - np.roll(arr[:, 0], -1) * arr[:, 1]))
    if area < 0:
        poly.reverse()
    return m3d.CrossSection([poly]).extrude(extrude_z_mm)


def make_plate_box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> m3d.Manifold:
    return m3d.Manifold.cube([x1 - x0, y1 - y0, z1 - z0], False).translate([x0, y0, z0])


def make_angled_flange_on_edge(
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    flange_height: float,
    fold_angle_deg: float,
    thickness_mm: float,
    outward_sign: float = 1.0,
) -> m3d.Manifold:
    """Create a 3D thickened flange attached along XY edge `p0 -> p1` folded up by `fold_angle_deg`."""
    a = np.array([p0[0], p0[1], 0.0], dtype=np.float64)
    b = np.array([p1[0], p1[1], 0.0], dtype=np.float64)
    ex = b - a
    edge_len = float(np.linalg.norm(ex))
    ex /= edge_len
    ez_base = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    ey_out = np.cross(ex, ez_base) * outward_sign
    ey_out /= float(np.linalg.norm(ey_out))
    # Rotate outward direction up around ex by fold_angle_deg
    rad = math.radians(fold_angle_deg)
    flange_dir = math.cos(rad) * ey_out + math.sin(rad) * ez_base
    flange_norm = -math.sin(rad) * ey_out + math.cos(rad) * ez_base
    if float(np.dot(np.cross(ex, flange_dir), flange_norm)) < 0:
        flange_norm = -flange_norm

    # Build local cube: x in [0, edge_len], y in [-0.5*t, flange_height], z in [0, thickness_mm]
    local = m3d.Manifold.cube([edge_len, flange_height, thickness_mm], False)
    # 3x4 affine matrix mapping local (ex, flange_dir, flange_norm) -> world at origin a
    mat = np.zeros((3, 4), dtype=np.float64)
    mat[:, 0] = ex
    mat[:, 1] = flange_dir
    mat[:, 2] = flange_norm
    mat[:, 3] = a
    return local.transform(mat.tolist())


def build_l1_and_l2_parts() -> List[Tuple[str, str]]:
    """Return list of `(filename, step_text)` for L1 (6 parts) + L2 (4 parts)."""
    parts: List[Tuple[str, str]] = []

    # L1-01: L-Bracket 90 deg (L1=80, L2=60, t=2, Ri=2, W=200)
    s01 = extrude_open_spine([(0.0, 0.0), (80.0, 0.0), (80.0, 60.0)], 2.0, 200.0)
    parts.append(("L1_01_L_Bracket_90deg_2mm.step", manifold_to_step(s01, "L1_01_L_Bracket_90deg_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L1-02: Acute 45 deg (beta=45, theta=135, L1=80, L2=60, t=2, Ri=2, W=150)
    ang = math.radians(135.0)
    s02 = extrude_open_spine([(0.0, 0.0), (80.0, 0.0), (80.0 + 60.0 * math.cos(ang), 60.0 * math.sin(ang))], 2.0, 150.0)
    parts.append(("L1_02_L_Bracket_Acute_45deg_2mm.step", manifold_to_step(s02, "L1_02_L_Bracket_Acute_45deg_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L1-03: Obtuse 135 deg (beta=135, theta=45, L1=80, L2=60, t=2, Ri=2.5, W=180)
    ang3 = math.radians(45.0)
    s03 = extrude_open_spine([(0.0, 0.0), (80.0, 0.0), (80.0 + 60.0 * math.cos(ang3), 60.0 * math.sin(ang3))], 2.0, 180.0)
    parts.append(("L1_03_L_Bracket_Obtuse_135deg_2mm.step", manifold_to_step(s03, "L1_03_L_Bracket_Obtuse_135deg_2mm", cyl_radii_hint=(2.5, 4.5))))

    # L1-04: Filleted U-Channel 100x50x3mm (canonical GB-02)
    u_pts: List[Tuple[float, float]] = [(-50.0, 50.0)]
    for k in range(9):
        a = math.pi + 0.5 * math.pi * (k / 8.0)
        u_pts.append((-45.0 + 5.0 * math.cos(a), 5.0 + 5.0 * math.sin(a)))
    for k in range(9):
        a = 1.5 * math.pi + 0.5 * math.pi * (k / 8.0)
        u_pts.append((45.0 + 5.0 * math.cos(a), 5.0 + 5.0 * math.sin(a)))
    u_pts.extend([(50.0, 50.0), (47.0, 50.0)])
    for k in range(9):
        a = 2.0 * math.pi - 0.5 * math.pi * (k / 8.0)
        u_pts.append((45.0 + 2.0 * math.cos(a), 5.0 + 2.0 * math.sin(a)))
    for k in range(9):
        a = 1.5 * math.pi - 0.5 * math.pi * (k / 8.0)
        u_pts.append((-45.0 + 2.0 * math.cos(a), 5.0 + 2.0 * math.sin(a)))
    u_pts.append((-47.0, 50.0))
    s04 = m3d.CrossSection([u_pts]).extrude(200.0)
    parts.append(("L1_04_U_Channel_90deg_3mm.step", manifold_to_step(s04, "L1_04_U_Channel_90deg_3mm", cyl_radii_hint=(2.0, 5.0))))

    # L1-05: Z-Profile (1 UP + 1 DOWN, 50x100x50, t=2, Ri=2, W=220)
    s05 = extrude_open_spine([(0.0, 50.0), (0.0, 0.0), (100.0, 0.0), (100.0, -50.0)], 2.0, 220.0)
    parts.append(("L1_05_Z_Profile_90deg_2mm.step", manifold_to_step(s05, "L1_05_Z_Profile_90deg_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L1-06: Hat Channel 4 Bends (DOWN, UP, UP, DOWN, t=2, Ri=2, W=240)
    s06 = extrude_open_spine([(0.0, 0.0), (30.0, 0.0), (30.0, 50.0), (130.0, 50.0), (130.0, 0.0), (160.0, 0.0)], 2.0, 240.0)
    parts.append(("L1_06_Hat_Channel_4Bends_2mm.step", manifold_to_step(s06, "L1_06_Hat_Channel_4Bends_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L2-01: Open 4-Wall Sheet-Metal Box with corner reliefs (2 orthogonal bend axes)
    t2 = 2.0
    base = make_plate_box(0.0, 160.0, 0.0, 120.0, 0.0, t2)
    w_front = make_plate_box(6.0, 154.0, 0.0, t2, 0.0, 45.0)
    w_back = make_plate_box(6.0, 154.0, 120.0 - t2, 120.0, 0.0, 45.0)
    w_left = make_plate_box(0.0, t2, 6.0, 114.0, 0.0, 45.0)
    w_right = make_plate_box(160.0 - t2, 160.0, 6.0, 114.0, 0.0, 45.0)
    s07 = m3d.Manifold.batch_boolean([base, w_front, w_back, w_left, w_right], m3d.OpType.Add)
    parts.append(("L2_01_Open_Box_4Walls_90deg_2mm.step", manifold_to_step(s07, "L2_01_Open_Box_4Walls_90deg_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L2-02: Closed-Seam 4-Wall Box (walls touch at corners -> cyclic graph requiring P10 cycle-breaking)
    b2 = make_plate_box(0.0, 140.0, 0.0, 100.0, 0.0, t2)
    s08 = m3d.Manifold.batch_boolean([
        b2,
        make_plate_box(0.0, 140.0, 0.0, t2, 0.0, 40.0),
        make_plate_box(0.0, 140.0, 100.0 - t2, 100.0, 0.0, 40.0),
        make_plate_box(0.0, t2, 0.0, 100.0, 0.0, 40.0),
        make_plate_box(140.0 - t2, 140.0, 0.0, 100.0, 0.0, 40.0),
    ], m3d.OpType.Add)
    parts.append(("L2_02_Closed_Seam_Box_4Walls_2mm.step", manifold_to_step(s08, "L2_02_Closed_Seam_Box_4Walls_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L2-03: Tapered Hopper with NON-PARALLEL skew bend lines (±11.8 deg plan angle!)
    trap_poly = [(0.0, 0.0), (160.0, 0.0), (135.0, 120.0), (25.0, 120.0)]
    trap_base = m3d.CrossSection([trap_poly]).extrude(t2)
    f_front = make_angled_flange_on_edge((8.0, 0.0), (152.0, 0.0), 42.0, 80.0, t2, outward_sign=1.0)
    f_right = make_angled_flange_on_edge((158.0, 10.0), (137.0, 110.0), 42.0, 75.0, t2, outward_sign=1.0)
    f_left = make_angled_flange_on_edge((23.0, 110.0), (2.0, 10.0), 42.0, 75.0, t2, outward_sign=1.0)
    s09 = m3d.Manifold.batch_boolean([trap_base, f_front, f_right, f_left], m3d.OpType.Add)
    parts.append(("L2_03_Tapered_Hopper_NonParallel_2mm.step", manifold_to_step(s09, "L2_03_Tapered_Hopper_NonParallel_2mm", cyl_radii_hint=(2.0, 4.0))))

    # L2-04: Return-Flange Enclosure (6 bends across 2 orthogonal axes)
    b4 = make_plate_box(0.0, 180.0, 0.0, 120.0, 0.0, t2)
    s10 = m3d.Manifold.batch_boolean([
        b4,
        make_plate_box(6.0, 174.0, 0.0, t2, 0.0, 50.0),
        make_plate_box(6.0, 174.0, 0.0, 24.0, 50.0 - t2, 50.0),
        make_plate_box(6.0, 174.0, 120.0 - t2, 120.0, 0.0, 50.0),
        make_plate_box(6.0, 174.0, 120.0 - 24.0, 120.0, 50.0 - t2, 50.0),
        make_plate_box(0.0, t2, 6.0, 114.0, 0.0, 44.0),
        make_plate_box(180.0 - t2, 180.0, 6.0, 114.0, 0.0, 44.0),
    ], m3d.OpType.Add)
    parts.append(("L2_04_Return_Flange_Enclosure_6Bends_2mm.step", manifold_to_step(s10, "L2_04_Return_Flange_Enclosure_6Bends_2mm", cyl_radii_hint=(2.0, 4.0))))

    return parts


def write_all_l1_l2(out_dir: Path) -> List[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    written: List[Path] = []
    for fname, txt in build_l1_and_l2_parts():
        p = out_dir / fname
        p.write_text(txt, encoding="utf-8")
        written.append(p)
    return written
