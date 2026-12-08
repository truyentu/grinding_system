"""Foil Hinge Tree 3D mesh & CAD outline edge builder from unfolded flat flanges (`kb/03`)."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Tuple

import manifold3d as m3d
import numpy as np

from machine_sim.builder.step_flat_pattern_2d import FlatPatternBuildResult, UnfoldedBend


def _signed_area(poly: np.ndarray) -> float:
    if len(poly) < 3:
        return 0.0
    x, y = poly[:, 0], poly[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def _half_strips_cs(b: UnfoldedBend, side: str) -> List[m3d.CrossSection]:
    """Half bend-allowance strips along solid segments (preserving any cutout notch across bend)."""
    segs = b.solid_segments_2d if b.solid_segments_2d else [(b.p1_2d, b.p2_2d)]
    out = np.asarray(b.parent_outward_2d, dtype=np.float64)
    half_ba = 0.5 * b.ba_mm + 0.08
    strips: List[m3d.CrossSection] = []
    for sp1, sp2 in segs:
        p1, p2 = np.asarray(sp1, dtype=np.float64), np.asarray(sp2, dtype=np.float64)
        if side == "parent":
            q0, q1, q2, q3 = p1 - half_ba * out, p2 - half_ba * out, p2 + 0.02 * out, p1 + 0.02 * out
        else:
            q0, q1, q2, q3 = p1 - 0.02 * out, p2 - 0.02 * out, p2 + half_ba * out, p1 + half_ba * out
        poly = np.array([q0, q1, q2, q3], dtype=np.float64)
        if _signed_area(poly) < 0:
            poly = poly[::-1]
        strips.append(m3d.CrossSection([poly.tolist()]))
    return strips


def _triangulate_cs_with_edges(
    cs: m3d.CrossSection,
) -> Tuple[List[List[float]], List[int], List[List[float]]]:
    """Triangulate a 2D `CrossSection` (with holes) into flat 3D vertices, indices & CAD edges."""
    polys = cs.to_polygons()
    if not polys:
        return [], [], []

    # Simplify tiny collinear slivers while preserving holes and notches
    clean_polys: List[List[List[float]]] = []
    for p in polys:
        if len(p) >= 3:
            clean_polys.append([[float(pt[0]), float(pt[1])] for pt in p])
    if not clean_polys:
        return [], [], []

    verts_2d: List[Tuple[float, float]] = []
    cad_edges: List[List[float]] = []
    for poly in clean_polys:
        n = len(poly)
        for pt in poly:
            verts_2d.append((pt[0], pt[1]))
        for i in range(n):
            p0 = poly[i]
            p1 = poly[(i + 1) % n]
            if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) >= 0.15:
                cad_edges.append([round(p0[0], 4), round(p0[1], 4), 0.0])
                cad_edges.append([round(p1[0], 4), round(p1[1], 4), 0.0])

    try:
        tris = m3d.triangulate(clean_polys)
        tri_indices: List[int] = []
        for t in tris:
            i0, i1, i2 = int(t[0]), int(t[1]), int(t[2])
            if 0 <= i0 < len(verts_2d) and 0 <= i1 < len(verts_2d) and 0 <= i2 < len(verts_2d):
                tri_indices.extend([i0, i1, i2])
    except Exception:
        # Safe fan fallback on outer contour
        n0 = len(clean_polys[0])
        tri_indices = []
        for i in range(1, n0 - 1):
            tri_indices.extend([0, i, i + 1])

    flat_verts = [[round(x, 4), round(y, 4), 0.0] for x, y in verts_2d]
    return flat_verts, tri_indices, cad_edges


def build_foil_hinge_tree(
    part_name: str,
    thickness_mm: float,
    flat: FlatPatternBuildResult,
) -> Dict[str, Any]:
    """Build JSON-serializable `FoilHingeTreeDto` payload for `.NET 10` BVH & OpenGL 3D."""
    # Map bends attached to each flange so foil panels meet seamlessly at hinge lines
    parent_strips: Dict[int, List[m3d.CrossSection]] = {}
    child_strips: Dict[int, List[m3d.CrossSection]] = {}
    for b in flat.bends:
        parent_strips.setdefault(b.parent_id, []).extend(_half_strips_cs(b, "parent"))
        child_strips.setdefault(b.child_id, []).extend(_half_strips_cs(b, "child"))

    flanges_json: List[Dict[str, Any]] = []
    for fl in flat.flanges:
        f_cs = fl.flat_cs
        extras = parent_strips.get(fl.flange_id, []) + child_strips.get(fl.flange_id, [])
        if extras and not f_cs.is_empty():
            f_cs = m3d.CrossSection.batch_boolean([f_cs] + extras, m3d.OpType.Add)
        verts, indices, cad_edges = _triangulate_cs_with_edges(f_cs)
        flanges_json.append({
            "flangeId": fl.flange_id,
            "parentFlangeId": fl.parent_id,
            "connectingBendId": fl.connecting_bend_id,
            "isBaseWeb": fl.is_base_web,
            "flatVertices": [{"x": v[0], "y": v[1], "z": v[2]} for v in verts],
            "triangleIndices": indices,
            "cadEdgeSegments": [{"x": e[0], "y": e[1], "z": e[2]} for e in cad_edges],
            "flatNormal": {"x": 0.0, "y": 0.0, "z": 1.0},
        })

    hinges_json: List[Dict[str, Any]] = []
    axes: List[np.ndarray] = []
    for b in flat.bends:
        ax = np.array([b.hinge_axis_2d[0], b.hinge_axis_2d[1], 0.0], dtype=np.float64)
        ax /= max(1e-9, float(np.linalg.norm(ax)))
        axes.append(ax)
        hinges_json.append({
            "bendId": b.bend_id,
            "bendOrder": b.bend_order,
            "parentFlangeId": b.parent_id,
            "childFlangeId": b.child_id,
            "hingeOriginFlat": {"x": b.hinge_origin_2d[0], "y": b.hinge_origin_2d[1], "z": 0.0},
            "hingeAxisFlat": {"x": round(float(ax[0]), 6), "y": round(float(ax[1]), 6), "z": 0.0},
            "parentOutwardDirFlat": {
                "x": round(float(b.parent_outward_2d[0]), 6),
                "y": round(float(b.parent_outward_2d[1]), 6),
                "z": 0.0,
            },
            "includedAngleBetaDeg": b.included_beta_deg,
            "targetDeflectionThetaDeg": b.theta_deg,
            "directionSign": b.direction_sign,
            "innerRadiusMm": b.inner_radius_mm,
            "bendAllowanceMm": b.ba_mm,
            "bendLengthMm": b.bend_length_mm,
            "bendKind": b.bend_kind,
            "isVirtualBend": b.is_virtual_bend,
        })

    all_parallel = True
    for i in range(len(axes)):
        for j in range(i + 1, len(axes)):
            if abs(float(np.dot(axes[i], axes[j]))) < 0.9985:
                all_parallel = False
                break

    return {
        "partName": part_name,
        "thicknessMm": round(float(thickness_mm), 4),
        "rootFlangeId": flat.root_flange_id,
        "allBendsParallel": all_parallel,
        "flanges": flanges_json,
        "hinges": hinges_json,
    }
