"""Spanning tree & `manifold3d.CrossSection` 2D projection helpers for sheet unfolding (`kb/02`)."""

from __future__ import annotations

from typing import Any, Dict, List, Tuple

import manifold3d as m3d
import numpy as np

from machine_sim.builder.step_aag_classifier import BendEdgeInfo
from machine_sim.builder.step_unfold_math import transform_points_3d


def signed_area_2d(poly: np.ndarray) -> float:
    if len(poly) < 3:
        return 0.0
    x, y = poly[:, 0], poly[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def mesh_skin_to_cross_section_2d(skin: Dict[str, Any], mat_4x4: np.ndarray) -> m3d.CrossSection:
    """Project planar skin triangles into 2D XY and union cleanly into a `CrossSection`."""
    tris = skin.get("tri_coords")
    if tris is None or len(tris) == 0:
        pts_2d = transform_points_3d(skin["pts"], mat_4x4)[:, :2]
        if len(pts_2d) < 3:
            return m3d.CrossSection([])
        return m3d.CrossSection([pts_2d.tolist()]).hull()

    flat_tris = transform_points_3d(tris.reshape(-1, 3), mat_4x4)[:, :2].reshape(-1, 3, 2)
    cs_list: List[m3d.CrossSection] = []
    for tri in flat_tris:
        a = signed_area_2d(tri)
        if abs(a) < 1e-4:
            continue
        poly = tri if a > 0 else tri[::-1]
        cs_list.append(m3d.CrossSection([poly.tolist()]))
    if not cs_list:
        return m3d.CrossSection([])
    return m3d.CrossSection.batch_boolean(cs_list, m3d.OpType.Add) if len(cs_list) > 1 else cs_list[0]


def clip_cross_section_halfplane(
    cs: m3d.CrossSection, origin_2d: np.ndarray, keep_dir_2d: np.ndarray
) -> m3d.CrossSection:
    """Intersect `cs` with half-plane `dot(p - origin_2d, keep_dir_2d) >= 0`."""
    if cs.is_empty():
        return cs
    k = keep_dir_2d / max(1e-9, float(np.linalg.norm(keep_dir_2d)))
    t = np.array([-k[1], k[0]], dtype=np.float64)
    big = 1e5
    poly = np.array([
        origin_2d - big * t,
        origin_2d + big * t,
        origin_2d + big * t + big * k,
        origin_2d - big * t + big * k,
    ], dtype=np.float64)
    if signed_area_2d(poly) < 0:
        poly = poly[::-1]
    return cs ^ m3d.CrossSection([poly.tolist()])


def build_unfolding_spanning_tree(
    webs: List[Dict[str, Any]], bend_edges: List[BendEdgeInfo]
) -> Tuple[int, List[Tuple[int, int, BendEdgeInfo]]]:
    """Select Base Web root & build cycle-breaking spanning tree (`P10_LiuTai2007`)."""
    n = len(webs)
    if n <= 1 or not bend_edges:
        return 0, []

    base_web = max(range(n), key=lambda k: webs[k]["area"])
    has_cycle = len(bend_edges) >= n
    ordered = sorted(
        bend_edges,
        key=lambda e: (1 if (has_cycle and (e.u == base_web or e.v == base_web)) else 0, e.score),
        reverse=True,
    )
    parent_uf = list(range(n))

    def find_uf(x: int) -> int:
        while parent_uf[x] != x:
            parent_uf[x] = parent_uf[parent_uf[x]]
            x = parent_uf[x]
        return x

    adj: Dict[int, List[Tuple[int, BendEdgeInfo]]] = {k: [] for k in range(n)}
    for e in ordered:
        ru, rv = find_uf(e.u), find_uf(e.v)
        if ru != rv:
            parent_uf[ru] = rv
            adj[e.u].append((e.v, e))
            adj[e.v].append((e.u, e))

    max_deg = max((len(v) for v in adj.values()), default=0)
    if not has_cycle and max_deg <= 2 and n >= 2:
        leaves = [k for k, v in adj.items() if len(v) == 1]
        start = min(leaves, key=lambda k: tuple(np.round(webs[k]["centroid"], 2))) if leaves else base_web
    else:
        start = base_web

    visited = {start}
    queue = [start]
    bfs: List[Tuple[int, int, BendEdgeInfo]] = []
    while queue:
        u = queue.pop(0)
        for v, e in adj[u]:
            if v not in visited:
                visited.add(v)
                bfs.append((u, v, e))
                queue.append(v)
    return start, bfs


def build_bend_strip_segments(
    p_org_2d: np.ndarray,
    vx_2d: np.ndarray,
    out_2d: np.ndarray,
    ba_mm: float,
    s_lo: float,
    s_hi: float,
    notch_spans: List[Tuple[float, float]],
    origin_s_3d: float,
    s_sign: float,
) -> Tuple[List[m3d.CrossSection], float]:
    """Build 2D bend-zone CrossSections split around any cutout notch across the bend."""
    segs: List[Tuple[float, float]] = [(s_lo, s_hi)]
    if notch_spans:
        raw_n = sorted(
            (min(s_sign * a - origin_s_3d, s_sign * b - origin_s_3d), max(s_sign * a - origin_s_3d, s_sign * b - origin_s_3d))
            for a, b in notch_spans
        )
        segs = []
        cur = s_lo
        for na, nb in raw_n:
            if na > cur + 1.0:
                segs.append((cur, min(na, s_hi)))
            cur = max(cur, nb)
        if s_hi > cur + 1.0:
            segs.append((cur, s_hi))

    strips: List[m3d.CrossSection] = []
    for sa, sb in segs:
        poly = np.array([
            p_org_2d + sa * vx_2d - 0.08 * out_2d,
            p_org_2d + sb * vx_2d - 0.08 * out_2d,
            p_org_2d + sb * vx_2d + (ba_mm + 0.08) * out_2d,
            p_org_2d + sa * vx_2d + (ba_mm + 0.08) * out_2d,
        ], dtype=np.float64)
        if signed_area_2d(poly) < 0:
            poly = poly[::-1]
        strips.append(m3d.CrossSection([poly.tolist()]))
    eff_len = round(sum(max(0.0, b - a) for a, b in segs), 3) or round(max(1.0, s_hi - s_lo), 3)
    return strips, eff_len, segs


def make_circle_cs_2d(center_2d: np.ndarray, radius_mm: float, n: int = 24) -> m3d.CrossSection:
    """Create a CCW 2D circular CrossSection centered at `center_2d`."""
    ang = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    pts = [[float(center_2d[0] + radius_mm * np.cos(a)), float(center_2d[1] + radius_mm * np.sin(a))] for a in ang]
    return m3d.CrossSection([pts])
