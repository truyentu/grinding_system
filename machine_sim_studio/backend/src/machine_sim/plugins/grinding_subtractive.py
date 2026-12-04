"""GrindingSubtractivePlugin: Workpiece Local Frame manifold3d Boolean & 2D Edge Metrology.

Implements ADR-006 and `M3-GRINDING-SUBTRACTIVE-METROLOGY-PLAN.md` Task M3.2:
- All Boolean cutting operations execute strictly in Workpiece Local Frame using
  `^Work T_Tool` (`t_work_tool_prev` -> `t_work_tool_curr`), eliminating world-frame
  rotary drift during C-axis indexing.
- Fast local-frame Arvo AABB broadphase reject before calling `manifold3d`.
- Adaptive sub-step swept volume (linear translation + scipy SLERP rotation), using
  exact pairwise `batch_hull` only when the wheel is verified convex and dense
  `batch_boolean(..., OpType.Add)` for hollow / revolved wheels so bores & recesses
  are never falsely filled.
- Exact pure-NumPy triangle-plane 2D cross-section slicing with Simulation-of-Simplicity
  degeneracy handling, closed loop chaining, continuous L2 facet fitting, and undercut
  detection (heel drag, narrow/wiped-out primary land, apex drop, re-entrant overhang).
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import manifold3d as m3d
import numpy as np
from pydantic import BaseModel, TypeAdapter
from scipy.spatial.transform import Rotation, Slerp

from machine_sim.core.geometry_builder import (
    LinkSolid,
    build_link_solid,
    build_workpiece_blank_solid,
    manifold_to_trimesh,
    sample_surface_points,
)
from machine_sim.core.manifest_schema import (
    GeometrySpec,
    MeshGeometrySpec,
    RevolvedProfileGeometrySpec,
)
from machine_sim.plugins.base_plugin import (
    MeshData,
    ProcessStepOutput,
    encode_workpiece_mesh_binary,
    manifold_to_mesh_data,
)

_GEOMETRY_SPEC_ADAPTER = TypeAdapter(GeometrySpec)


def _aabb_from_manifold(manifold: m3d.Manifold) -> Optional[Tuple[float, float, float, float, float, float]]:
    if manifold.is_empty():
        return None
    bb = manifold.bounding_box()
    return (
        float(bb[0]),
        float(bb[1]),
        float(bb[2]),
        float(bb[3]),
        float(bb[4]),
        float(bb[5]),
    )


def _arvo_aabb_tuple(
    center: np.ndarray,
    half: np.ndarray,
    pose: np.ndarray,
) -> Tuple[float, float, float, float, float, float]:
    cx, cy, cz = float(center[0]), float(center[1]), float(center[2])
    hx, hy, hz = float(half[0]), float(half[1]), float(half[2])

    r00, r01, r02 = float(pose[0, 0]), float(pose[0, 1]), float(pose[0, 2])
    r10, r11, r12 = float(pose[1, 0]), float(pose[1, 1]), float(pose[1, 2])
    r20, r21, r22 = float(pose[2, 0]), float(pose[2, 1]), float(pose[2, 2])

    wcx = r00 * cx + r01 * cy + r02 * cz + float(pose[0, 3])
    wcy = r10 * cx + r11 * cy + r12 * cz + float(pose[1, 3])
    wcz = r20 * cx + r21 * cy + r22 * cz + float(pose[2, 3])

    whx = abs(r00) * hx + abs(r01) * hy + abs(r02) * hz
    why = abs(r10) * hx + abs(r11) * hy + abs(r12) * hz
    whz = abs(r20) * hx + abs(r21) * hy + abs(r22) * hz

    return (
        wcx - whx,
        wcy - why,
        wcz - whz,
        wcx + whx,
        wcy + why,
        wcz + whz,
    )


def _aabb_union(
    a: Tuple[float, float, float, float, float, float],
    b: Tuple[float, float, float, float, float, float],
) -> Tuple[float, float, float, float, float, float]:
    return (
        min(a[0], b[0]),
        min(a[1], b[1]),
        min(a[2], b[2]),
        max(a[3], b[3]),
        max(a[4], b[4]),
        max(a[5], b[5]),
    )


def _aabbs_overlap(
    a: Tuple[float, float, float, float, float, float],
    b: Tuple[float, float, float, float, float, float],
    eps: float = 1e-6,
) -> bool:
    return (
        a[0] <= b[3] + eps
        and b[0] <= a[3] + eps
        and a[1] <= b[4] + eps
        and b[1] <= a[4] + eps
        and a[2] <= b[5] + eps
        and b[2] <= a[5] + eps
    )


def _detect_convex_manifold(manifold: m3d.Manifold) -> bool:
    """Return True iff manifold volume matches its convex hull volume within 0.01%."""
    if manifold.is_empty():
        return False
    vol = float(manifold.volume())
    if vol <= 1e-9:
        return False
    hull_vol = float(manifold.hull().volume())
    if hull_vol <= 1e-9:
        return False
    return (vol / hull_vol) >= 0.9999


def _normalize_vec3(vec: Sequence[float], label: str) -> np.ndarray:
    arr = np.asarray(vec, dtype=np.float64).reshape(3)
    norm = float(np.linalg.norm(arr))
    if not math.isfinite(norm) or norm <= 1e-12:
        raise ValueError(f"{label} must be a finite non-zero 3D vector, got {vec}")
    return arr / norm


def _slice_manifold_to_ccw_segments_2d(
    manifold: m3d.Manifold,
    origin: np.ndarray,
    normal: np.ndarray,
    u_axis: np.ndarray,
    v_axis: np.ndarray,
) -> np.ndarray:
    """Exact pure-NumPy triangle-plane intersection returning CCW 2D segments `(K, 2, 2)`.

    Uses Simulation-of-Simplicity (+1e-11 perturbation on vertices with |d| < 1e-11)
    so every crossing triangle of a watertight 2-manifold yields exactly one directed
    segment, guaranteeing closed manifold 2D boundary loops without coplanar degeneracies.
    """
    if manifold.is_empty():
        return np.zeros((0, 2, 2), dtype=np.float64)

    mesh64 = manifold.to_mesh64()
    verts = np.asarray(mesh64.vert_properties[:, :3], dtype=np.float64)
    tris = np.asarray(mesh64.tri_verts, dtype=np.int64)
    if verts.size == 0 or tris.size == 0:
        return np.zeros((0, 2, 2), dtype=np.float64)

    d = (verts - origin) @ normal
    d = np.where(np.abs(d) < 1e-11, 1e-11, d)

    d_tri = d[tris]  # (M, 3)
    pos = d_tri > 0.0
    pos_count = np.sum(pos, axis=1)
    cross_mask = (pos_count == 1) | (pos_count == 2)
    if not np.any(cross_mask):
        return np.zeros((0, 2, 2), dtype=np.float64)

    c_tris = tris[cross_mask]
    c_d = d_tri[cross_mask]
    c_pos = pos[cross_mask]
    c_cnt = pos_count[cross_mask]

    # Lone vertex has the minority sign; cyclic (lone, o1, o2) preserves triangle winding
    lone_mask = np.where(c_cnt[:, None] == 1, c_pos, ~c_pos)
    lone_col = np.argmax(lone_mask, axis=1)
    o1_col = (lone_col + 1) % 3
    o2_col = (lone_col + 2) % 3

    rows = np.arange(c_tris.shape[0])
    v_lone = verts[c_tris[rows, lone_col]]
    v_o1 = verts[c_tris[rows, o1_col]]
    v_o2 = verts[c_tris[rows, o2_col]]

    d_lone = c_d[rows, lone_col]
    d_o1 = c_d[rows, o1_col]
    d_o2 = c_d[rows, o2_col]

    t1 = d_lone / (d_lone - d_o1)
    t2 = d_lone / (d_lone - d_o2)

    p1 = v_lone + t1[:, None] * (v_o1 - v_lone)
    p2 = v_lone + t2[:, None] * (v_o2 - v_lone)

    # Orient each segment CCW around the solid cross-section: tangent ~ (normal x face_normal)
    face_normal = np.cross(v_o1 - v_lone, v_o2 - v_lone)
    desired_tangent = np.cross(normal[None, :], face_normal)
    seg_vec = p2 - p1
    align = np.sum(desired_tangent * seg_vec, axis=1)
    flip = align < 0.0

    p_start = np.where(flip[:, None], p2, p1)
    p_end = np.where(flip[:, None], p1, p2)

    u0 = (p_start - origin) @ u_axis
    v0 = p_start @ v_axis
    u1 = (p_end - origin) @ u_axis
    v1 = p_end @ v_axis

    seg_len = np.hypot(u1 - u0, v1 - v0)
    keep = seg_len > 1e-10
    if not np.any(keep):
        return np.zeros((0, 2, 2), dtype=np.float64)

    segs = np.empty((int(np.sum(keep)), 2, 2), dtype=np.float64)
    segs[:, 0, 0] = u0[keep]
    segs[:, 0, 1] = v0[keep]
    segs[:, 1, 0] = u1[keep]
    segs[:, 1, 1] = v1[keep]
    return segs


def _polygon_signed_area_2d(pts: Sequence[Tuple[float, float]]) -> float:
    n = len(pts)
    if n < 3:
        return 0.0
    area2 = 0.0
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        area2 += x0 * y1 - x1 * y0
    return 0.5 * area2


def _chain_directed_segments(segs: np.ndarray) -> List[List[Tuple[float, float]]]:
    """Chain oriented 2D segments `(K, 2, 2)` into closed polygon loops."""
    k_count = int(segs.shape[0])
    if k_count == 0:
        return []

    scale = 1e6  # 1 nm quantization grid for exact vertex matching

    def key_of(u: float, v: float) -> Tuple[int, int]:
        return (int(round(u * scale)), int(round(v * scale)))

    outgoing: Dict[Tuple[int, int], List[int]] = {}
    starts = segs[:, 0, :]
    ends = segs[:, 1, :]
    for idx in range(k_count):
        k = key_of(float(starts[idx, 0]), float(starts[idx, 1]))
        outgoing.setdefault(k, []).append(idx)

    used = np.zeros(k_count, dtype=bool)
    loops: List[List[Tuple[float, float]]] = []

    def find_next_edge(curr_u: float, curr_v: float) -> Optional[int]:
        ck = key_of(curr_u, curr_v)
        cands = outgoing.get(ck)
        if cands:
            for c_idx in cands:
                if not used[c_idx]:
                    return c_idx
        # Tiny tolerance fallback if quantized vertex landed across a grid cell boundary
        unused_idxs = np.flatnonzero(~used)
        if unused_idxs.size == 0:
            return None
        du = starts[unused_idxs, 0] - curr_u
        dv = starts[unused_idxs, 1] - curr_v
        dist2 = du * du + dv * dv
        best_pos = int(np.argmin(dist2))
        if float(dist2[best_pos]) <= 1e-10:  # <= 1e-5 mm
            return int(unused_idxs[best_pos])
        return None

    for start_idx in range(k_count):
        if used[start_idx]:
            continue
        used[start_idx] = True
        loop: List[Tuple[float, float]] = [
            (float(starts[start_idx, 0]), float(starts[start_idx, 1]))
        ]
        curr_u = float(ends[start_idx, 0])
        curr_v = float(ends[start_idx, 1])
        first_u, first_v = loop[0]

        for _ in range(k_count + 1):
            if math.hypot(curr_u - first_u, curr_v - first_v) <= 1e-5 and len(loop) >= 3:
                break
            loop.append((curr_u, curr_v))
            nxt = find_next_edge(curr_u, curr_v)
            if nxt is None:
                break
            used[nxt] = True
            curr_u = float(ends[nxt, 0])
            curr_v = float(ends[nxt, 1])

        if len(loop) >= 3:
            loops.append(loop)

    return loops


def _loop_max_v_in_u_band(
    lp: Sequence[Tuple[float, float]],
    u_lo: float,
    u_hi: float,
) -> Optional[float]:
    """Return exact interpolated max `v` of closed polygon `lp` within `u in [u_lo, u_hi]`."""
    n_lp = len(lp)
    if n_lp < 2:
        return None
    best_v: Optional[float] = None
    for idx_e in range(n_lp):
        u0_e, v0_e = lp[idx_e]
        u1_e, v1_e = lp[(idx_e + 1) % n_lp]
        if max(u0_e, u1_e) < u_lo - 1e-6 or min(u0_e, u1_e) > u_hi + 1e-6:
            continue
        du_e = u1_e - u0_e
        if abs(du_e) <= 1e-12:
            v_cand = max(v0_e, v1_e)
        else:
            t_a = max(0.0, min(1.0, (u_lo - u0_e) / du_e))
            t_b = max(0.0, min(1.0, (u_hi - u0_e) / du_e))
            v_cand = max(v0_e + t_a * (v1_e - v0_e), v0_e + t_b * (v1_e - v0_e))
            if u_lo - 1e-6 <= u0_e <= u_hi + 1e-6:
                v_cand = max(v_cand, v0_e)
            if u_lo - 1e-6 <= u1_e <= u_hi + 1e-6:
                v_cand = max(v_cand, v1_e)
        if best_v is None or v_cand > best_v:
            best_v = v_cand
    return best_v


def _extract_cw_upper_chain(cw_loop: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
    """Extract the top end-face boundary walking forward along a CW closed loop."""
    n = len(cw_loop)
    if n < 3:
        return list(cw_loop)

    u_vals = [p[0] for p in cw_loop]
    u_min = min(u_vals)
    u_max = max(u_vals)
    tol = 1e-3

    left_candidates = [i for i, p in enumerate(cw_loop) if p[0] <= u_min + tol]
    right_candidates = [i for i, p in enumerate(cw_loop) if p[0] >= u_max - tol]
    idx_left = max(left_candidates, key=lambda i: cw_loop[i][1])
    idx_right = max(right_candidates, key=lambda i: cw_loop[i][1])

    chain: List[Tuple[float, float]] = []
    idx = idx_left
    for _ in range(n + 1):
        chain.append(cw_loop[idx])
        if idx == idx_right:
            break
        idx = (idx + 1) % n
    return chain


def _clip_polyline_u_max(
    chain: Sequence[Tuple[float, float]],
    u_max: float,
) -> List[Tuple[float, float]]:
    """Clip an ordered 2D polyline to `u <= u_max` with exact linear boundary interpolation."""
    if len(chain) < 2:
        return [p for p in chain if p[0] <= u_max + 1e-9]

    eps = 1e-9
    out: List[Tuple[float, float]] = []

    def append_pt(pt: Tuple[float, float]) -> None:
        if not out or math.hypot(pt[0] - out[-1][0], pt[1] - out[-1][1]) > 1e-9:
            out.append(pt)

    for i in range(len(chain) - 1):
        u0, v0 = chain[i]
        u1, v1 = chain[i + 1]
        in0 = u0 <= u_max + eps
        in1 = u1 <= u_max + eps
        if in0 and in1:
            append_pt((u0, v0))
            append_pt((u1, v1))
        elif in0 and (not in1):
            du = u1 - u0
            t = (u_max - u0) / du if abs(du) > 1e-15 else 0.0
            t = max(0.0, min(1.0, t))
            vc = v0 + t * (v1 - v0)
            append_pt((u0, v0))
            append_pt((u_max, vc))
            break
    return out


def _clip_polyline_u_min(
    chain: Sequence[Tuple[float, float]],
    u_min: float,
) -> List[Tuple[float, float]]:
    """Clip an ordered 2D polyline to `u >= u_min` with exact linear boundary interpolation."""
    if len(chain) < 2:
        return [p for p in chain if p[0] >= u_min - 1e-9]

    eps = 1e-9
    out: List[Tuple[float, float]] = []

    def append_pt(pt: Tuple[float, float]) -> None:
        if not out or math.hypot(pt[0] - out[-1][0], pt[1] - out[-1][1]) > 1e-9:
            out.append(pt)

    for i in range(len(chain) - 1):
        u0, v0 = chain[i]
        u1, v1 = chain[i + 1]
        in0 = u0 >= u_min - eps
        in1 = u1 >= u_min - eps
        if in0 and in1:
            append_pt((u0, v0))
            append_pt((u1, v1))
        elif (not in0) and in1:
            du = u1 - u0
            t = (u_min - u0) / du if abs(du) > 1e-15 else 0.0
            t = max(0.0, min(1.0, t))
            vc = v0 + t * (v1 - v0)
            append_pt((u_min, vc))
            append_pt((u1, v1))
        elif in0 and (not in1):
            du = u1 - u0
            t = (u_min - u0) / du if abs(du) > 1e-15 else 0.0
            t = max(0.0, min(1.0, t))
            vc = v0 + t * (v1 - v0)
            append_pt((u0, v0))
            append_pt((u_min, vc))

    return out


def _fit_segments_l2_line(
    segs: Sequence[Tuple[Tuple[float, float], Tuple[float, float]]],
) -> Tuple[float, float, float, float, float]:
    """Exact continuous L2 principal-line fit over piecewise-linear 2D segments.

    Returns `(mean_u, mean_v, dir_u, dir_v, clearance_angle_deg)` where `(dir_u, dir_v)`
    is a unit vector oriented toward `+u` and `clearance_angle_deg = atan2(-dir_v, dir_u)`.
    """
    total_len = 0.0
    sum_u = 0.0
    sum_v = 0.0
    seg_info: List[Tuple[float, float, float, float, float]] = []

    for (u0, v0), (u1, v1) in segs:
        du = u1 - u0
        dv = v1 - v0
        length = math.hypot(du, dv)
        if length <= 1e-12:
            continue
        mu = 0.5 * (u0 + u1)
        mv = 0.5 * (v0 + v1)
        hu = 0.5 * du
        hv = 0.5 * dv
        seg_info.append((length, mu, mv, hu, hv))
        total_len += length
        sum_u += length * mu
        sum_v += length * mv

    if total_len <= 1e-12:
        return (0.0, 0.0, 1.0, 0.0, 0.0)

    mean_u = sum_u / total_len
    mean_v = sum_v / total_len

    c_uu = 0.0
    c_uv = 0.0
    c_vv = 0.0
    for length, mu, mv, hu, hv in seg_info:
        du_m = mu - mean_u
        dv_m = mv - mean_v
        c_uu += length * (du_m * du_m + (hu * hu) / 3.0)
        c_uv += length * (du_m * dv_m + (hu * hv) / 3.0)
        c_vv += length * (dv_m * dv_m + (hv * hv) / 3.0)

    # Analytic principal eigenvector of symmetric 2x2 covariance matrix [[c_uu, c_uv], [c_uv, c_vv]]
    diff = c_uu - c_vv
    hyp = math.hypot(diff, 2.0 * c_uv)
    if hyp <= 1e-18:
        dir_u, dir_v = 1.0, 0.0
    else:
        lam1 = 0.5 * (c_uu + c_vv + hyp)
        if abs(c_uv) > 1e-18:
            vx = lam1 - c_vv
            vy = c_uv
        elif c_uu >= c_vv:
            vx, vy = 1.0, 0.0
        else:
            vx, vy = 0.0, 1.0
        norm = math.hypot(vx, vy)
        dir_u = vx / norm
        dir_v = vy / norm

    if dir_u < 0.0:
        dir_u = -dir_u
        dir_v = -dir_v

    angle_deg = math.degrees(math.atan2(-dir_v, dir_u))
    return (mean_u, mean_v, dir_u, dir_v, angle_deg)


def _point_to_line_dist_2d(
    pt: Tuple[float, float],
    mean_u: float,
    mean_v: float,
    dir_u: float,
    dir_v: float,
) -> float:
    return abs((pt[0] - mean_u) * (-dir_v) + (pt[1] - mean_v) * dir_u)


def _simplify_collinear_profile(
    chain: Sequence[Tuple[float, float]],
    tol_mm: float = 1e-4,
) -> List[List[float]]:
    """Remove strictly collinear interior points while preserving corners and overhangs."""
    if len(chain) <= 2:
        return [[round(p[0], 6), round(p[1], 6)] for p in chain]

    kept: List[Tuple[float, float]] = [chain[0]]
    for i in range(1, len(chain) - 1):
        p_prev = kept[-1]
        p_curr = chain[i]
        p_next = chain[i + 1]
        du1 = p_curr[0] - p_prev[0]
        dv1 = p_curr[1] - p_prev[1]
        du2 = p_next[0] - p_curr[0]
        dv2 = p_next[1] - p_curr[1]
        # Preserve any direction reversal (overhang or step)
        if du1 * du2 < 0.0:
            kept.append(p_curr)
            continue
        span_u = p_next[0] - p_prev[0]
        span_v = p_next[1] - p_prev[1]
        span_len = math.hypot(span_u, span_v)
        if span_len <= 1e-12:
            continue
        perp = abs((p_curr[0] - p_prev[0]) * span_v - (p_curr[1] - p_prev[1]) * span_u) / span_len
        if perp > tol_mm:
            kept.append(p_curr)
    kept.append(chain[-1])
    return [[round(p[0], 6), round(p[1], 6)] for p in kept]


def _extract_facets_from_upper_chain(
    chain: Sequence[Tuple[float, float]],
    *,
    merge_angle_tol_deg: float = 1.5,
    merge_dist_tol_mm: float = 0.015,
    min_facet_width_mm: float = 0.01,
) -> List[Dict[str, Any]]:
    """Segment an upper 2D profile chain into contiguous planar clearance facets."""
    forward_segs: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
    for i in range(len(chain) - 1):
        a = chain[i]
        b = chain[i + 1]
        if (b[0] - a[0]) > 1e-6:
            forward_segs.append((a, b))

    if not forward_segs:
        return []

    groups: List[List[Tuple[Tuple[float, float], Tuple[float, float]]]] = [[forward_segs[0]]]
    for seg in forward_segs[1:]:
        curr_grp = groups[-1]
        prev_end = curr_grp[-1][1]
        seg_start, seg_end = seg
        gap = math.hypot(seg_start[0] - prev_end[0], seg_start[1] - prev_end[1])
        mean_u, mean_v, dir_u, dir_v, grp_angle = _fit_segments_l2_line(curr_grp)
        seg_angle = math.degrees(math.atan2(-(seg_end[1] - seg_start[1]), seg_end[0] - seg_start[0]))
        perp_end = _point_to_line_dist_2d(seg_end, mean_u, mean_v, dir_u, dir_v)

        if (
            gap < 5e-3
            and abs(seg_angle - grp_angle) <= merge_angle_tol_deg
            and perp_end <= merge_dist_tol_mm
        ):
            curr_grp.append(seg)
        else:
            groups.append([seg])

    # Drop sub-10-micron triangulation slivers
    filtered: List[List[Tuple[Tuple[float, float], Tuple[float, float]]]] = []
    for grp in groups:
        width = grp[-1][1][0] - grp[0][0][0]
        if width >= min_facet_width_mm:
            filtered.append(grp)

    if not filtered:
        # Keep the widest group if all segments were tiny
        filtered = [max(groups, key=lambda g: g[-1][1][0] - g[0][0][0])]

    # Re-merge adjacent facets if a tiny corner sliver previously separated identical slopes
    merged: List[List[Tuple[Tuple[float, float], Tuple[float, float]]]] = [filtered[0]]
    for grp in filtered[1:]:
        prev_grp = merged[-1]
        prev_end = prev_grp[-1][1]
        next_start = grp[0][0]
        gap = math.hypot(next_start[0] - prev_end[0], next_start[1] - prev_end[1])
        _, _, _, _, a_prev = _fit_segments_l2_line(prev_grp)
        _, _, _, _, a_curr = _fit_segments_l2_line(grp)
        if gap < 0.02 and abs(a_curr - a_prev) <= merge_angle_tol_deg:
            prev_grp.extend(grp)
        else:
            merged.append(grp)

    facets: List[Dict[str, Any]] = []
    for idx, grp in enumerate(merged):
        _, _, _, _, angle_deg = _fit_segments_l2_line(grp)
        p_start = grp[0][0]
        p_end = grp[-1][1]
        width_mm = max(0.0, p_end[0] - p_start[0])
        if idx == 0:
            kind = "primary"
        elif idx == 1:
            kind = "secondary"
        else:
            kind = "other"
        facets.append(
            {
                "kind": kind,
                "angle_deg": round(float(angle_deg), 4),
                "width_mm": round(float(width_mm), 5),
                "p_start": [round(float(p_start[0]), 5), round(float(p_start[1]), 5)],
                "p_end": [round(float(p_end[0]), 5), round(float(p_end[1]), 5)],
            }
        )
    return facets


def _earclip_ccw_polygon_2d(
    poly: Sequence[Tuple[float, float]],
) -> List[Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float]]]:
    """Triangulate a simple 2D polygon into exact CCW triangles via deterministic ear-clipping."""
    pts = [(float(p[0]), float(p[1])) for p in poly]
    if len(pts) > 3 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < 1e-9:
        pts = pts[:-1]
    # Remove near-duplicate consecutive vertices
    cleaned: List[Tuple[float, float]] = []
    for p in pts:
        if not cleaned or math.hypot(p[0] - cleaned[-1][0], p[1] - cleaned[-1][1]) > 1e-7:
            cleaned.append(p)
    if len(cleaned) > 2 and math.hypot(cleaned[0][0] - cleaned[-1][0], cleaned[0][1] - cleaned[-1][1]) <= 1e-7:
        cleaned.pop()
    if len(cleaned) < 3:
        return []
    if _polygon_signed_area_2d(cleaned) < 0.0:
        cleaned.reverse()

    idxs = list(range(len(cleaned)))
    tris: List[Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float]]] = []

    def _cross(a: Tuple[float, float], b: Tuple[float, float], c: Tuple[float, float]) -> float:
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def _pt_in_tri(
        p: Tuple[float, float],
        a: Tuple[float, float],
        b: Tuple[float, float],
        c: Tuple[float, float],
    ) -> bool:
        c1 = _cross(a, b, p)
        c2 = _cross(b, c, p)
        c3 = _cross(c, a, p)
        return c1 >= -1e-10 and c2 >= -1e-10 and c3 >= -1e-10

    guard = 0
    max_iters = len(idxs) * len(idxs) + 16
    while len(idxs) > 3 and guard < max_iters:
        guard += 1
        ear_found = False
        m = len(idxs)
        for k in range(m):
            ia, ib, ic = idxs[(k - 1) % m], idxs[k], idxs[(k + 1) % m]
            pa, pb, pc = cleaned[ia], cleaned[ib], cleaned[ic]
            area2 = _cross(pa, pb, pc)
            if area2 <= 1e-10:
                if abs(area2) <= 1e-10:
                    idxs.pop(k)
                    ear_found = True
                    break
                continue
            has_inside = False
            for j_idx in idxs:
                if j_idx in (ia, ib, ic):
                    continue
                if _pt_in_tri(cleaned[j_idx], pa, pb, pc):
                    has_inside = True
                    break
            if not has_inside:
                tris.append((pa, pb, pc))
                idxs.pop(k)
                ear_found = True
                break
        if not ear_found:
            break

    if len(idxs) == 3:
        pa, pb, pc = cleaned[idxs[0]], cleaned[idxs[1]], cleaned[idxs[2]]
        if abs(_cross(pa, pb, pc)) > 1e-10:
            tris.append((pa, pb, pc))
    return tris


def _clip_convex_poly_halfplane_2d(
    poly: Sequence[Tuple[float, float]],
    nx: float,
    ny: float,
) -> List[Tuple[float, float]]:
    """Clip a 2D polygon against half-plane `nx * x + ny * y >= 0` through origin."""
    if not poly:
        return []
    out: List[Tuple[float, float]] = []
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        da = nx * ax + ny * ay
        db = nx * bx + ny * by
        a_in = da >= -1e-12
        b_in = db >= -1e-12
        if a_in and b_in:
            out.append((bx, by))
        elif a_in and (not b_in):
            denom = da - db
            if abs(denom) > 1e-18:
                t = max(0.0, min(1.0, da / denom))
                out.append((ax + t * (bx - ax), ay + t * (by - ay)))
        elif (not a_in) and b_in:
            denom = da - db
            if abs(denom) > 1e-18:
                t = max(0.0, min(1.0, da / denom))
                out.append((ax + t * (bx - ax), ay + t * (by - ay)))
            out.append((bx, by))
    return out


def _compute_sector_loops_area_2d(
    loops_xy: Sequence[Sequence[Tuple[float, float]]],
    alpha_start_rad: float,
    alpha_span_rad: float,
) -> float:
    """Compute exact 2D area of solid loops inside polar sector `[alpha_start, alpha_start + span]`
    in O(N) time via Green's Theorem (`0.5 * (x dy - y dx)` vanishes identically along origin rays).
    """
    span = float(alpha_span_rad)
    if span <= 1e-12 or not loops_xy:
        return 0.0
    if span >= 2.0 * math.pi - 1e-9:
        return sum(abs(_polygon_signed_area_2d(lp)) for lp in loops_xy if len(lp) >= 3)
    if span > math.pi - 1e-7:
        half = 0.5 * span
        return _compute_sector_loops_area_2d(
            loops_xy, alpha_start_rad, half
        ) + _compute_sector_loops_area_2d(loops_xy, alpha_start_rad + half, span - half)

    a0 = float(alpha_start_rad)
    a1 = a0 + span
    n0x, n0y = -math.sin(a0), math.cos(a0)
    n1x, n1y = math.sin(a1), -math.cos(a1)
    total_area = 0.0
    for raw_lp in loops_xy:
        n_v = len(raw_lp)
        if n_v < 3:
            continue
        lp = list(raw_lp) if _polygon_signed_area_2d(raw_lp) >= 0.0 else list(reversed(raw_lp))
        loop_area2 = 0.0
        for i in range(n_v):
            ax, ay = lp[i]
            bx, by = lp[(i + 1) % n_v]
            t_lo = 0.0
            t_hi = 1.0

            da0 = n0x * ax + n0y * ay
            db0 = n0x * bx + n0y * by
            if da0 < -1e-12 and db0 < -1e-12:
                continue
            if da0 < -1e-12:
                t_lo = max(t_lo, da0 / (da0 - db0))
            elif db0 < -1e-12:
                t_hi = min(t_hi, da0 / (da0 - db0))
            if t_lo >= t_hi - 1e-12:
                continue

            da1 = n1x * ax + n1y * ay
            db1 = n1x * bx + n1y * by
            if da1 < -1e-12 and db1 < -1e-12:
                continue
            if da1 < -1e-12:
                t_lo = max(t_lo, da1 / (da1 - db1))
            elif db1 < -1e-12:
                t_hi = min(t_hi, da1 / (da1 - db1))
            if t_lo >= t_hi - 1e-12:
                continue

            dx = bx - ax
            dy = by - ay
            p0x = ax + t_lo * dx
            p0y = ay + t_lo * dy
            p1x = ax + t_hi * dx
            p1y = ay + t_hi * dy
            loop_area2 += p0x * p1y - p0y * p1x
        if loop_area2 > 0.0:
            total_area += 0.5 * loop_area2
    return total_area


def _simplify_closed_rz_loop(
    loop: Sequence[Tuple[float, float]],
    tol: float = 1e-4,
) -> List[Tuple[float, float]]:
    pts = [(max(0.0, float(r)), float(z)) for r, z in loop]
    if len(pts) < 3:
        return pts
    changed = True
    while changed and len(pts) > 3:
        changed = False
        n = len(pts)
        for i in range(n):
            p_prev = pts[(i - 1) % n]
            p_curr = pts[i]
            p_next = pts[(i + 1) % n]
            dx = p_next[0] - p_prev[0]
            dz = p_next[1] - p_prev[1]
            seg_len = math.hypot(dx, dz)
            if seg_len <= 1e-7:
                pts.pop(i)
                changed = True
                break
            dist = abs(dx * (p_prev[1] - p_curr[1]) - (p_prev[0] - p_curr[0]) * dz) / seg_len
            if dist <= tol:
                pts.pop(i)
                changed = True
                break
    return pts


def _decompose_convex_polygons_2d(
    loop: Sequence[Tuple[float, float]],
) -> List[List[Tuple[float, float]]]:
    """Hertel-Mehlhorn convex decomposition: merge ear-clipped CCW triangles into minimal convex 2D polygons."""
    tris = _earclip_ccw_polygon_2d(loop)
    polys: List[List[Tuple[float, float]]] = [list(t) for t in tris]
    if len(polys) <= 1:
        return polys

    def _is_convex_ccw(pts: Sequence[Tuple[float, float]]) -> bool:
        n = len(pts)
        for i in range(n):
            a, b, c = pts[(i - 1) % n], pts[i], pts[(i + 1) % n]
            cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
            if cross < -1e-9:
                return False
        return True

    def _pt_eq(p: Tuple[float, float], q: Tuple[float, float]) -> bool:
        return abs(p[0] - q[0]) <= 1e-8 and abs(p[1] - q[1]) <= 1e-8

    merged_any = True
    while merged_any:
        merged_any = False
        for i in range(len(polys)):
            if merged_any:
                break
            pa = polys[i]
            na = len(pa)
            for j in range(i + 1, len(polys)):
                pb = polys[j]
                nb = len(pb)
                found_merge: Optional[List[Tuple[float, float]]] = None
                for ea in range(na):
                    u0, u1 = pa[ea], pa[(ea + 1) % na]
                    for eb in range(nb):
                        v0, v1 = pb[eb], pb[(eb + 1) % nb]
                        if _pt_eq(u0, v1) and _pt_eq(u1, v0):
                            cand = [pa[(ea + k) % na] for k in range(1, na)] + [
                                pb[(eb + k) % nb] for k in range(1, nb)
                            ]
                            if _is_convex_ccw(cand):
                                found_merge = cand
                                break
                    if found_merge is not None:
                        break
                if found_merge is not None:
                    polys[i] = found_merge
                    polys.pop(j)
                    merged_any = True
                    break
    return polys


def _build_convex_sector_wedge_table(
    wheel_manifold: m3d.Manifold,
    wheel_spec: Optional[GeometrySpec] = None,
) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Decompose a revolved wheel into minimal convex prism wedges `(verts, centers, halves)`.

    Preserves 100% of center bores and 12V9/11V9 hollow dish recesses without ever running
    `batch_hull` across the whole wheel, while merging coplanar radial triangles via Hertel-Mehlhorn.
    """
    loops_rz: List[List[Tuple[float, float]]] = []
    n_sec = 64

    if isinstance(wheel_spec, RevolvedProfileGeometrySpec):
        loops_rz = [list(wheel_spec.profile_rz)]
        n_sec = int(wheel_spec.sections)
    else:
        # Auto-detect Z-axisymmetric revolved wheel manifold via meridian half-plane slices
        bb = wheel_manifold.bounding_box()
        rx = 0.5 * (float(bb[3]) - float(bb[0]))
        ry = 0.5 * (float(bb[4]) - float(bb[1]))
        cx = 0.5 * (float(bb[0]) + float(bb[3]))
        cy = 0.5 * (float(bb[1]) + float(bb[4]))
        if abs(cx) > 1e-2 or abs(cy) > 1e-2 or abs(rx - ry) > max(0.05, 0.01 * max(rx, ry)):
            return None

        segs0 = _slice_manifold_to_ccw_segments_2d(
            wheel_manifold,
            origin=np.zeros(3, dtype=np.float64),
            normal=np.array([0.0, -1.0, 0.0], dtype=np.float64),
            u_axis=np.array([1.0, 0.0, 0.0], dtype=np.float64),
            v_axis=np.array([0.0, 0.0, 1.0], dtype=np.float64),
        )
        raw_loops = _chain_directed_segments(segs0)
        pos_loops: List[List[Tuple[float, float]]] = []
        for lp in raw_loops:
            if all(p[0] >= 1e-4 for p in lp):
                simp = _simplify_closed_rz_loop(lp)
                if len(simp) >= 3 and abs(_polygon_signed_area_2d(simp)) > 1e-4:
                    if _polygon_signed_area_2d(simp) < 0.0:
                        simp.reverse()
                    pos_loops.append(simp)
        if not pos_loops:
            return None

        # Infer circular segment count from outer rim vertices
        mesh64 = wheel_manifold.to_mesh64()
        verts = np.asarray(mesh64.vert_properties[:, :3], dtype=np.float64)
        radii = np.hypot(verts[:, 0], verts[:, 1])
        r_max = float(np.max(radii)) if radii.size else 0.0
        if r_max > 1e-3:
            rim_pts = verts[radii >= r_max - 1e-3]
            if rim_pts.shape[0] >= 16:
                angs = np.round(np.mod(np.degrees(np.arctan2(rim_pts[:, 1], rim_pts[:, 0])), 360.0), 3)
                uniq_n = int(np.unique(angs).size)
                if 16 <= uniq_n <= 256:
                    n_sec = uniq_n

        # Verify axisymmetric volume agreement (both at 0 deg and 45 deg meridian)
        try:
            cs_test = m3d.CrossSection(pos_loops)
            rev_test = m3d.Manifold.revolve(cs_test, circular_segments=n_sec, revolve_degrees=360.0)
            vol_orig = float(wheel_manifold.volume())
            vol_rev = float(rev_test.volume())
            if vol_orig <= 1e-6 or abs(vol_rev - vol_orig) > 0.01 * vol_orig:
                return None
            # Check 45 deg slice area matches 0 deg slice area to reject square frames with bores
            s45 = math.sqrt(0.5)
            segs45 = _slice_manifold_to_ccw_segments_2d(
                wheel_manifold,
                origin=np.zeros(3, dtype=np.float64),
                normal=np.array([-s45, s45, 0.0], dtype=np.float64),
                u_axis=np.array([s45, s45, 0.0], dtype=np.float64),
                v_axis=np.array([0.0, 0.0, 1.0], dtype=np.float64),
            )
            loops45 = [lp for lp in _chain_directed_segments(segs45) if all(p[0] >= 1e-4 for p in lp)]
            area0 = sum(abs(_polygon_signed_area_2d(lp)) for lp in pos_loops)
            area45 = sum(abs(_polygon_signed_area_2d(lp)) for lp in loops45)
            if area0 <= 1e-6 or abs(area45 - area0) > 0.02 * area0:
                return None
        except Exception:
            return None

        loops_rz = pos_loops

    all_polys_2d: List[List[Tuple[float, float]]] = []
    for lp in loops_rz:
        polys_lp = _decompose_convex_polygons_2d(lp)
        if not polys_lp:
            return None
        all_polys_2d.extend(polys_lp)

    if not all_polys_2d:
        return None

    max_k = max(len(p) for p in all_polys_2d)
    padded_polys = [p + [p[-1]] * (max_k - len(p)) for p in all_polys_2d]
    polys_arr = np.asarray(padded_polys, dtype=np.float64)  # (P, K, 2) -> [r, z]
    r_vals = polys_arr[:, :, 0]  # (P, K)
    z_vals = polys_arr[:, :, 1]  # (P, K)

    angles = np.linspace(0.0, 2.0 * math.pi, n_sec + 1, dtype=np.float64)
    c0 = np.cos(angles[:-1])  # (S,)
    s0 = np.sin(angles[:-1])
    c1 = np.cos(angles[1:])
    s1 = np.sin(angles[1:])

    # Build (P, S, 2*K, 3) exact planar-faced convex prism vertices in pure vectorized NumPy
    p_cnt = polys_arr.shape[0]
    wedges = np.empty((p_cnt, n_sec, 2 * max_k, 3), dtype=np.float64)
    wedges[:, :, :max_k, 0] = r_vals[:, None, :] * c0[None, :, None]
    wedges[:, :, :max_k, 1] = r_vals[:, None, :] * s0[None, :, None]
    wedges[:, :, :max_k, 2] = np.broadcast_to(z_vals[:, None, :], (p_cnt, n_sec, max_k))

    wedges[:, :, max_k:, 0] = r_vals[:, None, :] * c1[None, :, None]
    wedges[:, :, max_k:, 1] = r_vals[:, None, :] * s1[None, :, None]
    wedges[:, :, max_k:, 2] = np.broadcast_to(z_vals[:, None, :], (p_cnt, n_sec, max_k))

    flat_verts = wedges.reshape(-1, 2 * max_k, 3)
    w_min = flat_verts.min(axis=1)
    w_max = flat_verts.max(axis=1)
    centers = np.ascontiguousarray(0.5 * (w_min + w_max), dtype=np.float64)
    halves = np.ascontiguousarray(0.5 * (w_max - w_min), dtype=np.float64)
    return np.ascontiguousarray(flat_verts, dtype=np.float64), centers, halves


def _filter_overlapping_wedges_segment(
    centers: np.ndarray,
    halves: np.ndarray,
    pose_a: np.ndarray,
    pose_b: np.ndarray,
    stock_bb: Tuple[float, float, float, float, float, float],
    eps: float = 1e-6,
) -> np.ndarray:
    """Vectorized Arvo AABB filter returning indices of wedges overlapping `stock_bb` over `pose_a -> pose_b`."""
    ra = pose_a[:3, :3]
    ta = pose_a[:3, 3]
    ca = centers @ ra.T + ta
    ha = halves @ np.abs(ra).T

    rb = pose_b[:3, :3]
    tb = pose_b[:3, 3]
    cb = centers @ rb.T + tb
    hb = halves @ np.abs(rb).T

    u_min = np.minimum(ca - ha, cb - hb)
    u_max = np.maximum(ca + ha, cb + hb)

    mask = (
        (u_min[:, 0] <= stock_bb[3] + eps)
        & (stock_bb[0] <= u_max[:, 0] + eps)
        & (u_min[:, 1] <= stock_bb[4] + eps)
        & (stock_bb[1] <= u_max[:, 1] + eps)
        & (u_min[:, 2] <= stock_bb[5] + eps)
        & (stock_bb[2] <= u_max[:, 2] + eps)
    )
    return np.flatnonzero(mask)


def _filter_transformed_wedge_pairs(
    pts_pair: np.ndarray,
    stock_bb: Tuple[float, float, float, float, float, float],
    cyl_radius_mm: Optional[float] = None,
    eps: float = 1e-5,
) -> np.ndarray:
    """Exact separating-hyperplane filter on transformed `(K, 2*V, 3)` wedge vertex pairs.

    Eliminates double-Arvo OBB->AABB inflation false positives without ever dropping a touching hull.
    """
    if pts_pair.shape[0] == 0:
        return pts_pair
    p_min = pts_pair.min(axis=1)
    p_max = pts_pair.max(axis=1)
    keep = (
        (p_min[:, 0] <= stock_bb[3] + eps)
        & (stock_bb[0] <= p_max[:, 0] + eps)
        & (p_min[:, 1] <= stock_bb[4] + eps)
        & (stock_bb[1] <= p_max[:, 1] + eps)
        & (p_min[:, 2] <= stock_bb[5] + eps)
        & (stock_bb[2] <= p_max[:, 2] + eps)
    )
    if not np.any(keep):
        return pts_pair[:0]
    sub = pts_pair[keep]
    if (
        cyl_radius_mm is not None
        and cyl_radius_mm > 0.0
        and max(abs(stock_bb[0]), abs(stock_bb[3]), abs(stock_bb[1]), abs(stock_bb[4]))
        <= cyl_radius_mm + 5e-3
    ):
        mean_xy = sub[:, :, :2].mean(axis=1)
        norms = np.hypot(mean_xy[:, 0], mean_xy[:, 1])
        valid_n = norms > 1e-6
        if np.any(valid_n):
            ux = np.where(valid_n, mean_xy[:, 0] / np.maximum(norms, 1e-9), 1.0)
            uy = np.where(valid_n, mean_xy[:, 1] / np.maximum(norms, 1e-9), 0.0)
            proj_min = np.min(
                sub[:, :, 0] * ux[:, None] + sub[:, :, 1] * uy[:, None],
                axis=1,
            )
            sub = sub[(~valid_n) | (proj_min <= cyl_radius_mm + 2e-3)]
    return np.ascontiguousarray(sub, dtype=np.float64)


def _is_pure_workpiece_z_rotation(
    t_prev: np.ndarray,
    t_curr: np.ndarray,
) -> Tuple[bool, float]:
    """Return `(is_pure_z_rot, rot_deg)` when `t_curr` is a pure rotation around workpiece `+Z`.

    During stationary end-face squaring (`X, Y, Z` constant, only `C` rotating),
    `T_work_tool(C_curr) = Rz(-dC) @ T_work_tool(C_prev)` has zero residual translation
    in Workpiece Local Frame and rotation axis strictly aligned with `[0, 0, ±1]`.
    """
    r0 = t_prev[:3, :3]
    r1 = t_curr[:3, :3]
    r_rel = r1 @ r0.T
    tr_val = max(-1.0, min(3.0, float(np.trace(r_rel))))
    rot_deg = math.degrees(math.acos(max(-1.0, min(1.0, 0.5 * (tr_val - 1.0)))))
    if rot_deg <= 0.25:
        return False, rot_deg
    if (
        abs(float(r_rel[2, 2]) - 1.0) > 1e-5
        or abs(float(r_rel[0, 2])) > 1e-5
        or abs(float(r_rel[1, 2])) > 1e-5
    ):
        return False, rot_deg
    p_rot = r_rel @ t_prev[:3, 3]
    resid = float(np.linalg.norm(t_curr[:3, 3] - p_rot))
    return resid <= 1e-4, rot_deg


def _subtract_batches_with_spatial_z_sectioning(
    stock: m3d.Manifold,
    stock_bb: Tuple[float, float, float, float, float, float],
    cutter_batches: Sequence[Sequence[m3d.Manifold]],
    z_cut_bounds: Tuple[float, float],
    *,
    simplify_tol: float = 1e-5,
) -> m3d.Manifold:
    """Subtract cutter batches on a shank-isolated workpiece slab (`DEF-05` preserved)."""
    if not cutter_batches or stock.is_empty():
        return stock

    z_stock_span = float(stock_bb[5] - stock_bb[2])
    z_lo = max(float(stock_bb[2]), float(z_cut_bounds[0])) - 0.5
    z_hi = min(float(stock_bb[5]), float(z_cut_bounds[1])) + 0.5

    parts: List[m3d.Manifold] = []
    active = stock
    # Isolate deep collet/shank cylinder below cut zone (deterministic non-repeating split plane)
    if (
        z_stock_span > 20.0
        and (z_hi - z_lo) < 0.65 * z_stock_span
        and z_lo > float(stock_bb[2]) + 4.0
    ):
        z_split = math.floor(z_lo) - 0.137
        if z_split > float(stock_bb[2]) + 1.0:
            bot = active.trim_by_plane([0.0, 0.0, -1.0], -(z_split + 1e-3))
            active = active.trim_by_plane([0.0, 0.0, 1.0], z_split)
            if not bot.is_empty():
                parts.append(bot)

    flat_cutters = [h for batch in cutter_batches for h in batch if not h.is_empty()]
    if not active.is_empty() and flat_cutters:
        if len(flat_cutters) == 1:
            active = active - flat_cutters[0]
        else:
            active = m3d.Manifold.batch_boolean([active, *flat_cutters], m3d.OpType.Subtract)
        if not active.is_empty() and simplify_tol > 1e-5:
            simp_active = active.as_original().simplify(simplify_tol)
            if not simp_active.is_empty():
                active = simp_active

    if not active.is_empty():
        parts.append(active)
    if not parts:
        return m3d.Manifold()
    if len(parts) == 1:
        return parts[0]
    return m3d.Manifold.batch_boolean(parts, m3d.OpType.Add)


class GrindingSubtractivePlugin:
    """Workpiece-Local-Frame manifold3d Boolean grinding plugin + 2D Edge Metrology."""

    def __init__(
        self,
        wheel_manifold: Optional[m3d.Manifold] = None,
        *,
        wheel_spec: Optional[GeometrySpec] = None,
        convex_wheel: Optional[bool] = None,
        max_trans_step_mm: float = 0.5,
        max_rot_step_deg: float = 2.0,
        volume_eps_mm3: float = 1e-6,
    ) -> None:
        self.max_trans_step_mm = float(max_trans_step_mm)
        self.max_rot_step_deg = float(max_rot_step_deg)
        self.volume_eps_mm3 = float(volume_eps_mm3)
        self._convex_wheel_override: Optional[bool] = convex_wheel
        self._wheel_manifold: Optional[m3d.Manifold] = None
        self._wheel_spec: Optional[GeometrySpec] = wheel_spec
        self._is_convex_wheel: bool = False
        self._wheel_local_center: Optional[np.ndarray] = None
        self._wheel_local_half: Optional[np.ndarray] = None
        self._wedge_verts: Optional[np.ndarray] = None
        self._wedge_centers: Optional[np.ndarray] = None
        self._wedge_halves: Optional[np.ndarray] = None
        self._wedge_mf_cache: Dict[int, m3d.Manifold] = {}

        self._initial_stock: Optional[m3d.Manifold] = None
        self._stock: Optional[m3d.Manifold] = None
        self._stock_bounds: Optional[Tuple[float, float, float, float, float, float]] = None
        self._initial_volume_mm3: float = 0.0
        self._remaining_volume_mm3: float = 0.0
        self._removed_volume_mm3: float = 0.0
        self._mesh_version: int = 0
        self._stock_diameter_mm: Optional[float] = None
        self._stock_length_mm: Optional[float] = None
        self._stock_stickout_mm: Optional[float] = None
        self._stock_nose_radius_mm: Optional[float] = None
        self._stock_helix_angle_deg: Optional[float] = None
        self._stock_z_ref_mm: Optional[float] = None
        self._stock_c_joint_sign: float = 1.0
        self._stock_pitch_span_deg: Optional[float] = None
        self._initial_z_max: float = 0.0
        self._cached_mesh_data: Optional[MeshData] = None
        self._cached_mesh_binary: Optional[bytes] = None
        self._cached_link_solid: Optional[Tuple[int, LinkSolid]] = None
        # Persistent Z-slab cache avoids O(N_shank) boolean re-union on every live cutting frame
        self._slab_z_split: Optional[float] = None
        self._slab_bot_union: Optional[m3d.Manifold] = None
        self._slab_bot_exact: Optional[m3d.Manifold] = None
        self._slab_bot_bb: Optional[Tuple[float, float, float, float, float, float]] = None
        self._slab_bot_vol: float = 0.0
        self._slab_top: Optional[m3d.Manifold] = None

        if wheel_manifold is not None:
            self.set_wheel_manifold(wheel_manifold, wheel_spec=wheel_spec)

    def set_wheel_manifold(
        self,
        wheel_manifold: m3d.Manifold,
        *,
        wheel_spec: Optional[GeometrySpec] = None,
        convex_wheel: Optional[bool] = None,
    ) -> None:
        """Assign or replace the active grinding wheel manifold and refresh AABB / wedge cache."""
        if wheel_manifold.is_empty():
            raise ValueError("wheel_manifold cannot be empty")
        self._wheel_manifold = wheel_manifold
        self._wheel_spec = wheel_spec
        if convex_wheel is not None:
            self._convex_wheel_override = convex_wheel
        self._update_wheel_cache()

    def _update_wheel_cache(self) -> None:
        self._wedge_verts = None
        self._wedge_centers = None
        self._wedge_halves = None
        self._wedge_mf_cache = {}
        if self._wheel_manifold is None or self._wheel_manifold.is_empty():
            self._wheel_local_center = None
            self._wheel_local_half = None
            self._is_convex_wheel = False
            return
        bb = self._wheel_manifold.bounding_box()
        bmin = np.array([float(bb[0]), float(bb[1]), float(bb[2])], dtype=np.float64)
        bmax = np.array([float(bb[3]), float(bb[4]), float(bb[5])], dtype=np.float64)
        self._wheel_local_center = 0.5 * (bmin + bmax)
        self._wheel_local_half = 0.5 * (bmax - bmin)
        if self._convex_wheel_override is not None:
            self._is_convex_wheel = bool(self._convex_wheel_override)
        else:
            self._is_convex_wheel = _detect_convex_manifold(self._wheel_manifold)

        if not self._is_convex_wheel:
            wedge_table = _build_convex_sector_wedge_table(
                self._wheel_manifold, self._wheel_spec
            )
            if wedge_table is not None:
                self._wedge_verts, self._wedge_centers, self._wedge_halves = wedge_table

    def _get_wedge_manifold(self, wedge_idx: int) -> m3d.Manifold:
        mf = self._wedge_mf_cache.get(wedge_idx)
        if mf is None:
            assert self._wedge_verts is not None
            mf = m3d.Manifold.hull_points(self._wedge_verts[wedge_idx])
            self._wedge_mf_cache[wedge_idx] = mf
        return mf

    def _clear_slab(self) -> None:
        self._slab_z_split = None
        self._slab_bot_union = None
        self._slab_bot_exact = None
        self._slab_bot_bb = None
        self._slab_bot_vol = 0.0
        self._slab_top = None

    def _materialize_stock(self) -> None:
        """Fuse any active persistent Z-slab back into a single watertight `self._stock`."""
        if self._slab_z_split is None:
            return
        bot_union = self._slab_bot_union
        bot_exact = self._slab_bot_exact
        top = self._slab_top
        self._clear_slab()

        if top is None or top.is_empty():
            merged = bot_exact if (bot_exact is not None and not bot_exact.is_empty()) else m3d.Manifold()
        elif bot_union is None or bot_union.is_empty():
            merged = top
        else:
            merged = m3d.Manifold.batch_boolean([bot_union, top], m3d.OpType.Add)
            if not merged.is_empty():
                simplified = merged.as_original().simplify(1e-5)
                if not simplified.is_empty():
                    merged = simplified

        self._stock = merged
        self._stock_bounds = _aabb_from_manifold(merged)
        vol = 0.0 if merged.is_empty() else float(merged.volume())
        self._remaining_volume_mm3 = vol
        self._removed_volume_mm3 = max(0.0, self._initial_volume_mm3 - vol)
        self._cached_link_solid = None

    @property
    def stock_state_token(self) -> Tuple[int, int]:
        """Lightweight immutable state token without forcing slab materialization."""
        active_obj = self._slab_top if self._slab_z_split is not None else self._stock
        return (id(active_obj), self._mesh_version)

    @property
    def stock_manifold(self) -> m3d.Manifold:
        self._materialize_stock()
        if self._stock is None:
            raise RuntimeError("Workpiece stock has not been initialized")
        return self._stock

    @property
    def initial_volume_mm3(self) -> float:
        return self._initial_volume_mm3

    @property
    def remaining_volume_mm3(self) -> float:
        return self._remaining_volume_mm3

    @property
    def removed_volume_mm3(self) -> float:
        return self._removed_volume_mm3

    @property
    def mesh_version(self) -> int:
        return self._mesh_version

    def initialize_workpiece(self, stock_params: Mapping[str, Any]) -> None:
        """Initialize the workpiece blank and optional wheel in Workpiece Local Frame (ADR-006)."""
        # Optional wheel configuration inside stock_params
        if "wheel_manifold" in stock_params and stock_params["wheel_manifold"] is not None:
            raw_ws = stock_params.get("wheel_spec")
            parsed_ws = (
                raw_ws
                if (raw_ws is None or isinstance(raw_ws, BaseModel))
                else _GEOMETRY_SPEC_ADAPTER.validate_python(raw_ws)
            )
            self.set_wheel_manifold(
                stock_params["wheel_manifold"],
                wheel_spec=parsed_ws,  # type: ignore[arg-type]
                convex_wheel=stock_params.get("convex_wheel"),
            )
        elif "wheel_solid" in stock_params and stock_params["wheel_solid"] is not None:
            ws: LinkSolid = stock_params["wheel_solid"]
            self.set_wheel_manifold(ws.manifold, convex_wheel=stock_params.get("convex_wheel"))
        elif "wheel_spec" in stock_params and stock_params["wheel_spec"] is not None:
            raw_spec = stock_params["wheel_spec"]
            spec = (
                raw_spec
                if isinstance(raw_spec, BaseModel)
                else _GEOMETRY_SPEC_ADAPTER.validate_python(raw_spec)
            )
            ws = build_link_solid(spec)
            self.set_wheel_manifold(
                ws.manifold,
                wheel_spec=spec,  # type: ignore[arg-type]
                convex_wheel=stock_params.get("convex_wheel"),
            )

        # Build or attach workpiece blank manifold
        stock_mf: m3d.Manifold
        if "manifold" in stock_params and stock_params["manifold"] is not None:
            stock_mf = stock_params["manifold"]
        elif "workpiece_solid" in stock_params and stock_params["workpiece_solid"] is not None:
            stock_mf = stock_params["workpiece_solid"].manifold
        elif "stock_solid" in stock_params and stock_params["stock_solid"] is not None:
            stock_mf = stock_params["stock_solid"].manifold
        elif "stl_path" in stock_params and stock_params["stl_path"] is not None:
            stl_solid = build_link_solid(
                MeshGeometrySpec(type="mesh", uri=str(stock_params["stl_path"]))
            )
            stock_mf = stl_solid.manifold
        else:
            diameter_mm = float(stock_params.get("diameter_mm", 12.0))
            length_mm = float(stock_params.get("length_mm", 75.0))
            stickout_mm = float(stock_params.get("stickout_mm", length_mm))
            sections = int(stock_params.get("sections", 96))
            blank_solid = build_workpiece_blank_solid(
                diameter_mm=diameter_mm,
                length_mm=length_mm,
                stickout_mm=stickout_mm,
                sections=sections,
            )
            stock_mf = blank_solid.manifold

        if stock_mf.is_empty() or float(stock_mf.volume()) <= 1e-9:
            raise ValueError("Initialized workpiece stock manifold is empty or zero-volume")

        self._clear_slab()
        self._initial_stock = stock_mf
        self._stock = stock_mf
        self._stock_bounds = _aabb_from_manifold(stock_mf)
        assert self._stock_bounds is not None

        self._initial_volume_mm3 = float(stock_mf.volume())
        self._remaining_volume_mm3 = self._initial_volume_mm3
        self._removed_volume_mm3 = 0.0
        self._mesh_version = 0
        self._cached_mesh_data = None
        self._cached_mesh_binary = None
        self._cached_link_solid = None

        # Record nominal blank geometry for default metrology plane construction
        self._initial_z_max = float(self._stock_bounds[5])
        span_x = float(self._stock_bounds[3] - self._stock_bounds[0])
        span_y = float(self._stock_bounds[4] - self._stock_bounds[1])
        span_z = float(self._stock_bounds[5] - self._stock_bounds[2])
        self._stock_diameter_mm = float(
            stock_params.get("diameter_mm", 0.5 * (span_x + span_y))
        )
        self._stock_length_mm = float(stock_params.get("length_mm", span_z))
        self._stock_stickout_mm = float(
            stock_params.get("stickout_mm", self._initial_z_max)
        )
        self._stock_nose_radius_mm = (
            float(stock_params["nose_radius_mm"])
            if stock_params.get("nose_radius_mm") is not None
            else None
        )
        self._stock_helix_angle_deg = (
            float(stock_params["helix_angle_deg"])
            if stock_params.get("helix_angle_deg") is not None
            else None
        )
        self._stock_z_ref_mm = (
            float(stock_params["z_ref_mm"])
            if stock_params.get("z_ref_mm") is not None
            else None
        )
        self._stock_c_joint_sign = float(stock_params.get("c_joint_sign", 1.0))
        self._stock_pitch_span_deg = (
            float(stock_params["pitch_span_deg"])
            if stock_params.get("pitch_span_deg") is not None
            else None
        )

    def set_workpiece_metrology_context(
        self,
        *,
        nose_radius_mm: Optional[float] = None,
        helix_angle_deg: Optional[float] = None,
        z_ref_mm: Optional[float] = None,
        c_joint_sign: Optional[float] = None,
        pitch_span_deg: Optional[float] = None,
    ) -> None:
        """Persist active tool nose/helix defaults for live WebSocket `inspect_metrology` queries."""
        if nose_radius_mm is not None:
            self._stock_nose_radius_mm = float(nose_radius_mm)
        if helix_angle_deg is not None:
            self._stock_helix_angle_deg = float(helix_angle_deg)
        if z_ref_mm is not None:
            self._stock_z_ref_mm = float(z_ref_mm)
        if c_joint_sign is not None:
            self._stock_c_joint_sign = float(c_joint_sign)
        if pitch_span_deg is not None:
            self._stock_pitch_span_deg = float(pitch_span_deg)

    def reset(self) -> MeshData:
        """Restore the workpiece stock to its unground blank and return fresh MeshData."""
        if self._initial_stock is None:
            raise RuntimeError("Cannot reset GrindingSubtractivePlugin before initialize_workpiece")
        self._clear_slab()
        self._stock = self._initial_stock
        self._stock_bounds = _aabb_from_manifold(self._stock)
        self._remaining_volume_mm3 = self._initial_volume_mm3
        self._removed_volume_mm3 = 0.0
        self._mesh_version = 0
        self._cached_mesh_data = None
        self._cached_mesh_binary = None
        self._cached_link_solid = None
        return self.get_mesh_data()

    def capture_checkpoint(self) -> Dict[str, Any]:
        """Capture an O(1) immutable snapshot of current stock & wheel state for timeline scrubbing."""
        return {
            "stock": self._stock,
            "stock_bounds": self._stock_bounds,
            "remaining_volume_mm3": self._remaining_volume_mm3,
            "removed_volume_mm3": self._removed_volume_mm3,
            "mesh_version": self._mesh_version,
            "wheel_manifold": self._wheel_manifold,
            "wheel_spec": self._wheel_spec,
            "is_convex_wheel": self._is_convex_wheel,
            "wheel_local_center": self._wheel_local_center,
            "wheel_local_half": self._wheel_local_half,
            "wedge_verts": self._wedge_verts,
            "wedge_centers": self._wedge_centers,
            "wedge_halves": self._wedge_halves,
            "wedge_mf_cache": self._wedge_mf_cache,
            "stock_nose_radius_mm": self._stock_nose_radius_mm,
            "stock_helix_angle_deg": self._stock_helix_angle_deg,
            "stock_z_ref_mm": self._stock_z_ref_mm,
            "stock_c_joint_sign": self._stock_c_joint_sign,
            "stock_pitch_span_deg": self._stock_pitch_span_deg,
            "slab_state": (
                (
                    self._slab_z_split,
                    self._slab_bot_union,
                    self._slab_bot_exact,
                    self._slab_bot_bb,
                    self._slab_bot_vol,
                    self._slab_top,
                )
                if self._slab_z_split is not None
                else None
            ),
        }

    def restore_checkpoint(self, state: Mapping[str, Any]) -> None:
        """Restore stock & wheel state from a previously captured checkpoint."""
        self._clear_slab()
        self._stock = state["stock"]
        self._stock_bounds = state["stock_bounds"]
        self._remaining_volume_mm3 = float(state["remaining_volume_mm3"])
        self._removed_volume_mm3 = float(state["removed_volume_mm3"])
        self._mesh_version = int(state["mesh_version"])
        slab_state = state.get("slab_state")
        if slab_state is not None:
            (
                self._slab_z_split,
                self._slab_bot_union,
                self._slab_bot_exact,
                self._slab_bot_bb,
                self._slab_bot_vol,
                self._slab_top,
            ) = slab_state
        if state.get("wheel_manifold") is not None:
            self._wheel_manifold = state["wheel_manifold"]
            self._wheel_spec = state.get("wheel_spec")
            self._is_convex_wheel = bool(state["is_convex_wheel"])
            self._wheel_local_center = state["wheel_local_center"]
            self._wheel_local_half = state["wheel_local_half"]
            self._wedge_verts = state.get("wedge_verts")
            self._wedge_centers = state.get("wedge_centers")
            self._wedge_halves = state.get("wedge_halves")
            self._wedge_mf_cache = state.get("wedge_mf_cache") or {}
        if "stock_nose_radius_mm" in state:
            self._stock_nose_radius_mm = state.get("stock_nose_radius_mm")
        if "stock_helix_angle_deg" in state:
            self._stock_helix_angle_deg = state.get("stock_helix_angle_deg")
        if "stock_z_ref_mm" in state:
            self._stock_z_ref_mm = state.get("stock_z_ref_mm")
        if "stock_c_joint_sign" in state and state.get("stock_c_joint_sign") is not None:
            self._stock_c_joint_sign = float(state["stock_c_joint_sign"])
        if "stock_pitch_span_deg" in state:
            self._stock_pitch_span_deg = state.get("stock_pitch_span_deg")
        self._cached_mesh_data = None
        self._cached_mesh_binary = None
        self._cached_link_solid = None

    def get_link_solid(self, color_hex: str = "#b8c4d0") -> Optional[LinkSolid]:
        """Return cached watertight `LinkSolid` of the current cut stock for CollisionEngine sync."""
        self._materialize_stock()
        if self._stock is None or self._stock.is_empty() or float(self._stock.volume()) <= 1e-9:
            return None
        stock_id = id(self._stock)
        if self._cached_link_solid is not None and self._cached_link_solid[0] == stock_id:
            return self._cached_link_solid[1]
        tm = manifold_to_trimesh(self._stock, color_hex=color_hex)
        pts = sample_surface_points(tm, n_samples=256)
        solid = LinkSolid(
            manifold=self._stock,
            trimesh=tm,
            surface_points=pts,
            color_hex=color_hex,
        )
        self._cached_link_solid = (stock_id, solid)
        return solid

    def get_mesh_data(self) -> MeshData:
        """Return cached flat-shaded `MeshData` for the current stock manifold."""
        if self._stock is None:
            raise RuntimeError("Workpiece stock has not been initialized")
        if self._cached_mesh_data is None or self._cached_mesh_data.version != self._mesh_version:
            if self._slab_z_split is not None and self._slab_bot_exact is not None:
                if self._slab_top is None or self._slab_top.is_empty():
                    render_mf = self._slab_bot_exact
                elif self._slab_bot_exact.is_empty():
                    render_mf = self._slab_top
                else:
                    render_mf = m3d.Manifold.compose([self._slab_bot_exact, self._slab_top])
                self._cached_mesh_data = manifold_to_mesh_data(render_mf, version=self._mesh_version)
            else:
                self._cached_mesh_data = manifold_to_mesh_data(self._stock, version=self._mesh_version)
        return self._cached_mesh_data

    def get_mesh_binary(self) -> bytes:
        """Return cached locked-format `0x01` binary WebSocket payload for current stock."""
        if self._cached_mesh_binary is None or (
            self._cached_mesh_data is not None
            and self._cached_mesh_data.version != self._mesh_version
        ):
            self._cached_mesh_binary = encode_workpiece_mesh_binary(self.get_mesh_data())
        return self._cached_mesh_binary

    def export_stl_bytes(self) -> bytes:
        """Export the current cut workpiece stock as a watertight binary STL byte stream."""
        import trimesh

        self._materialize_stock()
        if self._stock is None or self._stock.is_empty():
            raise RuntimeError("Cannot export STL from uninitialized or empty workpiece stock")

        base_mf = self._stock
        parts = [p for p in base_mf.decompose() if float(p.volume()) > 1e-3]
        if parts and len(parts) < 64:
            base_mf = parts[0] if len(parts) == 1 else m3d.Manifold.compose(parts)

        best_bytes = b""
        for tol in (1e-3, 5e-3, 1e-2, 2e-2, 3.5e-2, 5e-2, 8e-2, 1.2e-1, 1.6e-1, 2.2e-1):
            export_mf = base_mf.as_original().simplify(tol)
            if export_mf.is_empty():
                export_mf = base_mf
            mesh_f32 = export_mf.to_mesh()
            mesh_f32.merge()
            mf_f32 = m3d.Manifold(mesh_f32)
            if mf_f32.status() == m3d.Error.NoError and not mf_f32.is_empty():
                mesh_out = mf_f32.to_mesh()
                verts = np.asarray(mesh_out.vert_properties[:, :3], dtype=np.float64)
                faces = np.asarray(mesh_out.tri_verts, dtype=np.int64)
                tm = trimesh.Trimesh(
                    vertices=verts.astype(np.float32),
                    faces=faces,
                    process=False,
                )
            else:
                tm = manifold_to_trimesh(export_mf)
            exported = tm.export(file_type="stl")
            cand = exported if isinstance(exported, bytes) else bytes(exported)
            if not best_bytes:
                best_bytes = cand
            if len(cand) > 84:
                tm_chk = trimesh.load_mesh(trimesh.util.wrap_as_stream(cand), file_type="stl")
                if tm_chk.is_watertight:
                    return cand
        return best_bytes

    def _build_interpolated_poses(
        self,
        t_prev: np.ndarray,
        t_curr: np.ndarray,
    ) -> Tuple[List[np.ndarray], bool]:
        """Generate adaptive sub-step poses using linear translation + scipy SLERP rotation."""
        p0 = t_prev[:3, 3]
        p1 = t_curr[:3, 3]
        r0 = t_prev[:3, :3]
        r1 = t_curr[:3, :3]

        trans_dist = float(np.linalg.norm(p1 - p0))
        rel_rot = r0.T @ r1
        cos_val = max(-1.0, min(1.0, 0.5 * (float(np.trace(rel_rot)) - 1.0)))
        rot_deg = math.degrees(math.acos(cos_val))

        if trans_dist <= 1e-9 and rot_deg <= 1e-6:
            return [t_curr], False

        # Exact Minkowski hull sweep per sub-step for verified-convex wheels or wheels decomposed
        # into strictly convex sector wedges (preserves bores & 12V9 cup recesses!).
        # Since linear sweep within each sub-step is exact, only rotation requires sub-stepping!
        uses_hull_sweep = self._is_convex_wheel or (self._wedge_verts is not None)
        if uses_hull_sweep and rot_deg <= 1e-6:
            return [t_prev, t_curr], True

        n_trans = (
            1
            if uses_hull_sweep
            else (
                max(1, int(math.ceil(trans_dist / self.max_trans_step_mm)))
                if trans_dist > 1e-9
                else 1
            )
        )
        n_rot = (
            max(1, int(math.ceil(rot_deg / self.max_rot_step_deg)))
            if rot_deg > 1e-6
            else 1
        )
        n_steps = max(1, n_trans, n_rot)

        fracs = np.linspace(0.0, 1.0, n_steps + 1)
        if rot_deg > 1e-6:
            key_rots = Rotation.from_matrix(np.stack([r0, r1], axis=0))
            slerp = Slerp([0.0, 1.0], key_rots)
            rot_mats = slerp(fracs).as_matrix()
        else:
            rot_mats = np.broadcast_to(r0, (n_steps + 1, 3, 3))

        poses: List[np.ndarray] = []
        dp = p1 - p0
        for i, frac in enumerate(fracs):
            mat = np.eye(4, dtype=np.float64)
            mat[:3, :3] = rot_mats[i]
            mat[:3, 3] = p0 + float(frac) * dp
            poses.append(mat)
        return poses, True

    def step_process(
        self,
        t_work_tool_prev: np.ndarray,
        t_work_tool_curr: np.ndarray,
        process_io: Mapping[str, Any],
    ) -> ProcessStepOutput:
        """Execute swept Boolean subtraction in Workpiece Local Frame (ADR-006)."""
        if self._stock is None:
            raise RuntimeError("Workpiece stock has not been initialized")
        if self._wheel_manifold is None or self._wheel_local_center is None or self._wheel_local_half is None:
            raise RuntimeError("Grinding wheel manifold has not been configured")

        spindle_on = bool(process_io.get("spindle_on", False))
        is_rapid = bool(process_io.get("is_rapid", False))

        # Safety / process rule: zero material removal when spindle OFF or rapid move
        if (not spindle_on) or is_rapid or self._stock_bounds is None or self._stock.is_empty():
            return ProcessStepOutput(
                modified=False,
                removed_volume_mm3=0.0,
                remaining_volume_mm3=self._remaining_volume_mm3,
                mesh_version=self._mesh_version,
                mesh_data=None,
                metrics={"skipped": True},
            )

        t_prev = np.asarray(t_work_tool_prev, dtype=np.float64)
        t_curr = np.asarray(t_work_tool_curr, dtype=np.float64)
        is_pure_z_rot, pure_z_rot_deg = _is_pure_workpiece_z_rotation(t_prev, t_curr)
        saved_trans = self.max_trans_step_mm
        saved_rot = self.max_rot_step_deg
        try:
            if is_pure_z_rot and pure_z_rot_deg <= 6.0:
                # Pure stationary C-axis end-face rotation: a single swept step per <= 6 deg frame
                # preserves 0.000 mm axial face accuracy while avoiding 3x overlapping wedge ridges.
                self.max_rot_step_deg = max(saved_rot, 6.0)
            elif bool(process_io.get("defer_mesh_data", False)):
                r_rel = t_prev[:3, :3].T @ t_curr[:3, :3]
                tr_val = max(-1.0, min(3.0, float(np.trace(r_rel))))
                rot_span = math.degrees(math.acos(max(-1.0, min(1.0, 0.5 * (tr_val - 1.0)))))
                if rot_span > 0.25:
                    self.max_trans_step_mm = max(saved_trans, 0.85)
                    self.max_rot_step_deg = saved_rot
            poses, is_sweep = self._build_interpolated_poses(t_prev, t_curr)
        finally:
            self.max_trans_step_mm = saved_trans
            self.max_rot_step_deg = saved_rot

        # Fast local-frame Arvo AABB broadphase reject (per pose / per segment)
        wheel_c = self._wheel_local_center
        wheel_h = self._wheel_local_half
        stock_bb = self._stock_bounds

        pose_aabbs = [_arvo_aabb_tuple(wheel_c, wheel_h, pose) for pose in poses]

        cutter_batches: List[List[m3d.Manifold]] = []
        z_cut_bounds: Tuple[float, float] = (float(stock_bb[2]), float(stock_bb[5]))

        if not is_sweep:
            if not _aabbs_overlap(pose_aabbs[0], stock_bb):
                return ProcessStepOutput(
                    modified=False,
                    removed_volume_mm3=0.0,
                    remaining_volume_mm3=self._remaining_volume_mm3,
                    mesh_version=self._mesh_version,
                    mesh_data=None,
                    metrics={"aabb_rejected": True},
                )
            placed_one = self._wheel_manifold.transform(poses[0][:3, :])
            cbb = placed_one.bounding_box()
            z_cut_bounds = (float(cbb[2]), float(cbb[5]))
            cutter_batches = [[placed_one]]
        elif self._is_convex_wheel:
            # Convex wheel: exact pairwise convex hull only on segments overlapping stock AABB
            overlapping_seg_indices = [
                i
                for i in range(len(poses) - 1)
                if _aabbs_overlap(_aabb_union(pose_aabbs[i], pose_aabbs[i + 1]), stock_bb)
            ]
            if not overlapping_seg_indices:
                return ProcessStepOutput(
                    modified=False,
                    removed_volume_mm3=0.0,
                    remaining_volume_mm3=self._remaining_volume_mm3,
                    mesh_version=self._mesh_version,
                    mesh_data=None,
                    metrics={"aabb_rejected": True},
                )
            transformed_cache: Dict[int, m3d.Manifold] = {}

            def get_placed(idx: int) -> m3d.Manifold:
                mf = transformed_cache.get(idx)
                if mf is None:
                    assert self._wheel_manifold is not None
                    mf = self._wheel_manifold.transform(poses[idx][:3, :])
                    transformed_cache[idx] = mf
                return mf

            seg_hulls = [
                m3d.Manifold.batch_hull([get_placed(i), get_placed(i + 1)])
                for i in overlapping_seg_indices
            ]
            z_lo_c = min(min(pose_aabbs[i][2], pose_aabbs[i + 1][2]) for i in overlapping_seg_indices)
            z_hi_c = max(max(pose_aabbs[i][5], pose_aabbs[i + 1][5]) for i in overlapping_seg_indices)
            z_cut_bounds = (float(z_lo_c), float(z_hi_c))
            cutter_batches = [[h] for h in seg_hulls]
        elif (
            self._wedge_verts is not None
            and self._wedge_centers is not None
            and self._wedge_halves is not None
        ):
            # Revolved wheel decomposed into minimal convex sector wedges (Hertel-Mehlhorn):
            # 100% preserves hollow center bores and 12V9/11V9 dish recesses while subtracting
            # per-segment overlapping sector hulls directly on a Z-sectioned workpiece slab!
            overlapping_seg_indices = [
                i
                for i in range(len(poses) - 1)
                if _aabbs_overlap(_aabb_union(pose_aabbs[i], pose_aabbs[i + 1]), stock_bb)
            ]
            if not overlapping_seg_indices:
                return ProcessStepOutput(
                    modified=False,
                    removed_volume_mm3=0.0,
                    remaining_volume_mm3=self._remaining_volume_mm3,
                    mesh_version=self._mesh_version,
                    mesh_data=None,
                    metrics={"aabb_rejected": True},
                )

            z_min_w = float("inf")
            z_max_w = float("-inf")
            for seg_i in overlapping_seg_indices:
                hit_wedges = _filter_overlapping_wedges_segment(
                    self._wedge_centers,
                    self._wedge_halves,
                    poses[seg_i],
                    poses[seg_i + 1],
                    stock_bb,
                )
                if len(hit_wedges) == 0:
                    continue
                vs = self._wedge_verts[hit_wedges]
                va = vs @ poses[seg_i][:3, :3].T + poses[seg_i][:3, 3]
                vb = vs @ poses[seg_i + 1][:3, :3].T + poses[seg_i + 1][:3, 3]
                pts_pair = _filter_transformed_wedge_pairs(
                    np.concatenate([va, vb], axis=1),
                    stock_bb,
                    0.5 * self._stock_diameter_mm if self._stock_diameter_mm else None,
                )
                if pts_pair.shape[0] == 0:
                    continue
                z_min_w = min(z_min_w, float(pts_pair[:, :, 2].min()))
                z_max_w = max(z_max_w, float(pts_pair[:, :, 2].max()))
                cutter_batches.append(
                    [m3d.Manifold.hull_points(pts_pair[k]) for k in range(pts_pair.shape[0])]
                )

            if not cutter_batches:
                return ProcessStepOutput(
                    modified=False,
                    removed_volume_mm3=0.0,
                    remaining_volume_mm3=self._remaining_volume_mm3,
                    mesh_version=self._mesh_version,
                    mesh_data=None,
                    metrics={"aabb_rejected": True},
                )
            z_cut_bounds = (z_min_w, z_max_w)
        else:
            # General non-axisymmetric non-convex mesh fallback: dense batch_boolean OpType.Add
            overlapping_pose_indices = [
                i for i, bb in enumerate(pose_aabbs) if _aabbs_overlap(bb, stock_bb)
            ]
            if not overlapping_pose_indices:
                return ProcessStepOutput(
                    modified=False,
                    removed_volume_mm3=0.0,
                    remaining_volume_mm3=self._remaining_volume_mm3,
                    mesh_version=self._mesh_version,
                    mesh_data=None,
                    metrics={"aabb_rejected": True},
                )
            placed = [
                self._wheel_manifold.transform(poses[i][:3, :])
                for i in overlapping_pose_indices
            ]
            swept_wheel = (
                placed[0]
                if len(placed) == 1
                else m3d.Manifold.batch_boolean(placed, m3d.OpType.Add)
            )
            z_lo_p = min(pose_aabbs[i][2] for i in overlapping_pose_indices)
            z_hi_p = max(pose_aabbs[i][5] for i in overlapping_pose_indices)
            z_cut_bounds = (float(z_lo_p), float(z_hi_p))
            cutter_batches = [[swept_wheel]]

        vol_before = self._remaining_volume_mm3
        cut_simp_tol = 1e-3 if is_pure_z_rot else 1e-5
        z_lo_cut = max(float(stock_bb[2]), float(z_cut_bounds[0])) - 0.25
        z_hi_cut = min(float(stock_bb[5]), float(z_cut_bounds[1])) + 0.25

        # Maintain a persistent shank-isolated Z-slab across consecutive end-zone cutting frames
        # so live playback never re-runs O(N_shank) boolean union on every 5 deg frame.
        if self._slab_z_split is not None:
            if (
                z_lo_cut < self._slab_z_split + 0.05
                or self._slab_top is None
                or self._slab_top.is_empty()
            ):
                self._materialize_stock()
                stock_bb = self._stock_bounds
                if stock_bb is None or self._stock is None or self._stock.is_empty():
                    return ProcessStepOutput(
                        modified=False,
                        removed_volume_mm3=0.0,
                        remaining_volume_mm3=self._remaining_volume_mm3,
                        mesh_version=self._mesh_version,
                        mesh_data=None,
                        metrics={"sub_steps": len(poses)},
                    )

        if self._slab_z_split is None and stock_bb is not None and self._stock is not None:
            z_stock_span = float(stock_bb[5] - stock_bb[2])
            if (
                z_stock_span > 20.0
                and (z_hi_cut - z_lo_cut) < 0.65 * z_stock_span
                and z_lo_cut > float(stock_bb[2]) + 4.0
            ):
                z_split = z_lo_cut - 0.137
                if z_split > float(stock_bb[2]) + 1.0:
                    bot_union = self._stock.trim_by_plane([0.0, 0.0, -1.0], -(z_split + 1e-3))
                    bot_exact = self._stock.trim_by_plane([0.0, 0.0, -1.0], -z_split)
                    top_slab = self._stock.trim_by_plane([0.0, 0.0, 1.0], z_split)
                    if not bot_exact.is_empty() and not top_slab.is_empty():
                        self._slab_z_split = z_split
                        self._slab_bot_union = bot_union
                        self._slab_bot_exact = bot_exact
                        self._slab_bot_bb = _aabb_from_manifold(bot_exact)
                        self._slab_bot_vol = float(bot_exact.volume())
                        self._slab_top = top_slab

        if self._slab_z_split is not None and self._slab_top is not None:
            flat_cutters = [h for batch in cutter_batches for h in batch if not h.is_empty()]
            if not flat_cutters:
                return ProcessStepOutput(
                    modified=False,
                    removed_volume_mm3=0.0,
                    remaining_volume_mm3=self._remaining_volume_mm3,
                    mesh_version=self._mesh_version,
                    mesh_data=None,
                    metrics={"sub_steps": len(poses)},
                )
            new_top = (
                self._slab_top - flat_cutters[0]
                if len(flat_cutters) == 1
                else m3d.Manifold.batch_boolean([self._slab_top, *flat_cutters], m3d.OpType.Subtract)
            )
            if not new_top.is_empty():
                simplified_top = new_top.as_original().simplify(cut_simp_tol)
                if not simplified_top.is_empty():
                    new_top = simplified_top
            top_vol = 0.0 if new_top.is_empty() else float(new_top.volume())
            vol_after = self._slab_bot_vol + top_vol
            delta_vol = max(0.0, vol_before - vol_after)
            if delta_vol <= self.volume_eps_mm3:
                return ProcessStepOutput(
                    modified=False,
                    removed_volume_mm3=0.0,
                    remaining_volume_mm3=self._remaining_volume_mm3,
                    mesh_version=self._mesh_version,
                    mesh_data=None,
                    metrics={"sub_steps": len(poses)},
                )
            self._slab_top = new_top
            top_bb = _aabb_from_manifold(new_top)
            if top_bb is not None and self._slab_bot_bb is not None:
                self._stock_bounds = _aabb_union(self._slab_bot_bb, top_bb)
            elif self._slab_bot_bb is not None:
                self._stock_bounds = self._slab_bot_bb
            else:
                self._stock_bounds = top_bb
            self._remaining_volume_mm3 = vol_after
            self._removed_volume_mm3 = max(0.0, self._initial_volume_mm3 - vol_after)
            self._mesh_version += 1
            self._cached_mesh_data = None
            self._cached_mesh_binary = None
            self._cached_link_solid = None
        else:
            assert self._stock is not None and stock_bb is not None
            new_stock = _subtract_batches_with_spatial_z_sectioning(
                self._stock,
                stock_bb,
                cutter_batches,
                z_cut_bounds,
                simplify_tol=cut_simp_tol,
            )
            if not new_stock.is_empty():
                # Dissolve coplanar radial-wedge face IDs & 10 nm slivers to prevent 2^k CSG blowup
                simplified = new_stock.as_original().simplify(cut_simp_tol)
                if not simplified.is_empty():
                    new_stock = simplified
            vol_after = 0.0 if new_stock.is_empty() else float(new_stock.volume())
            delta_vol = max(0.0, vol_before - vol_after)

            if delta_vol <= self.volume_eps_mm3:
                return ProcessStepOutput(
                    modified=False,
                    removed_volume_mm3=0.0,
                    remaining_volume_mm3=self._remaining_volume_mm3,
                    mesh_version=self._mesh_version,
                    mesh_data=None,
                    metrics={"sub_steps": len(poses)},
                )

            self._stock = new_stock
            self._stock_bounds = _aabb_from_manifold(new_stock)
            self._remaining_volume_mm3 = vol_after
            self._removed_volume_mm3 = max(0.0, self._initial_volume_mm3 - vol_after)
            self._mesh_version += 1
            self._cached_mesh_data = None
            self._cached_mesh_binary = None
            self._cached_link_solid = None

        mesh_data = None if bool(process_io.get("defer_mesh_data", False)) else self.get_mesh_data()
        return ProcessStepOutput(
            modified=True,
            removed_volume_mm3=delta_vol,
            remaining_volume_mm3=self._remaining_volume_mm3,
            mesh_version=self._mesh_version,
            mesh_data=mesh_data,
            metrics={
                "sub_steps": len(poses),
                "total_removed_volume_mm3": self._removed_volume_mm3,
            },
        )

    def step_process_sequence(
        self,
        poses_seq: Sequence[np.ndarray],
        process_io: Mapping[str, Any],
    ) -> ProcessStepOutput:
        """Batch-subtract an entire contiguous cutting stroke (`[T_0, T_1, ..., T_K]`) in one BVH pass."""
        if len(poses_seq) < 2:
            if not poses_seq:
                return ProcessStepOutput(
                    modified=False,
                    removed_volume_mm3=0.0,
                    remaining_volume_mm3=self._remaining_volume_mm3,
                    mesh_version=self._mesh_version,
                    mesh_data=None,
                    metrics={"skipped": True},
                )
            return self.step_process(poses_seq[0], poses_seq[0], process_io)

        self._materialize_stock()
        if self._stock is None:
            raise RuntimeError("Workpiece stock has not been initialized")
        if (
            self._wheel_manifold is None
            or self._wheel_local_center is None
            or self._wheel_local_half is None
        ):
            raise RuntimeError("Grinding wheel manifold has not been configured")

        if (
            (not bool(process_io.get("spindle_on", False)))
            or bool(process_io.get("is_rapid", False))
            or self._stock_bounds is None
            or self._stock.is_empty()
        ):
            return ProcessStepOutput(
                modified=False,
                removed_volume_mm3=0.0,
                remaining_volume_mm3=self._remaining_volume_mm3,
                mesh_version=self._mesh_version,
                mesh_data=None,
                metrics={"skipped": True},
            )

        dense_poses: List[np.ndarray] = []
        saved_trans = self.max_trans_step_mm
        saved_rot = self.max_rot_step_deg
        try:
            for idx in range(len(poses_seq) - 1):
                pa = np.asarray(poses_seq[idx], dtype=np.float64)
                pb = np.asarray(poses_seq[idx + 1], dtype=np.float64)
                # For coordinated rotary/helical sweeps, bound sub-stepping by rotary angle (2.5 deg -> <16 um sagitta)
                # rather than 0.5 mm axial subdivisions that oversample long helical strokes 4x.
                r_rel = pa[:3, :3].T @ pb[:3, :3]
                tr_val = max(-1.0, min(3.0, float(np.trace(r_rel))))
                rot_span = math.degrees(math.acos(max(-1.0, min(1.0, 0.5 * (tr_val - 1.0)))))
                if rot_span > 0.25:
                    self.max_trans_step_mm = max(saved_trans, 0.85)
                    self.max_rot_step_deg = saved_rot
                else:
                    self.max_trans_step_mm = saved_trans
                    self.max_rot_step_deg = saved_rot
                sub_p, _ = self._build_interpolated_poses(pa, pb)
                if idx == 0:
                    dense_poses.extend(sub_p)
                else:
                    dense_poses.extend(sub_p[1:])
        finally:
            self.max_trans_step_mm = saved_trans
            self.max_rot_step_deg = saved_rot

        if len(dense_poses) < 2 or (
            self._wedge_verts is None and (not self._is_convex_wheel)
        ):
            # Fallback to sequential steps for arbitrary custom non-convex meshes
            last_out: Optional[ProcessStepOutput] = None
            for idx in range(len(poses_seq) - 1):
                last_out = self.step_process(poses_seq[idx], poses_seq[idx + 1], process_io)
            assert last_out is not None
            return last_out

        wheel_c = self._wheel_local_center
        wheel_h = self._wheel_local_half
        stock_bb = self._stock_bounds
        pose_aabbs = [_arvo_aabb_tuple(wheel_c, wheel_h, p) for p in dense_poses]
        overlapping_segs = [
            i
            for i in range(len(dense_poses) - 1)
            if _aabbs_overlap(_aabb_union(pose_aabbs[i], pose_aabbs[i + 1]), stock_bb)
        ]
        if not overlapping_segs:
            return ProcessStepOutput(
                modified=False,
                removed_volume_mm3=0.0,
                remaining_volume_mm3=self._remaining_volume_mm3,
                mesh_version=self._mesh_version,
                mesh_data=None,
                metrics={"aabb_rejected": True},
            )

        all_hulls: List[m3d.Manifold] = []
        if self._is_convex_wheel:
            t_cache: Dict[int, m3d.Manifold] = {}

            def _get_pl(i_p: int) -> m3d.Manifold:
                mf = t_cache.get(i_p)
                if mf is None:
                    assert self._wheel_manifold is not None
                    mf = self._wheel_manifold.transform(dense_poses[i_p][:3, :])
                    t_cache[i_p] = mf
                return mf

            all_hulls = [
                m3d.Manifold.batch_hull([_get_pl(i), _get_pl(i + 1)])
                for i in overlapping_segs
            ]
        else:
            assert (
                self._wedge_verts is not None
                and self._wedge_centers is not None
                and self._wedge_halves is not None
            )
            for seg_i in overlapping_segs:
                hit_w = _filter_overlapping_wedges_segment(
                    self._wedge_centers,
                    self._wedge_halves,
                    dense_poses[seg_i],
                    dense_poses[seg_i + 1],
                    stock_bb,
                )
                if len(hit_w) == 0:
                    continue
                vs = self._wedge_verts[hit_w]
                va = vs @ dense_poses[seg_i][:3, :3].T + dense_poses[seg_i][:3, 3]
                vb = vs @ dense_poses[seg_i + 1][:3, :3].T + dense_poses[seg_i + 1][:3, 3]
                pts_pair = _filter_transformed_wedge_pairs(
                    np.concatenate([va, vb], axis=1),
                    stock_bb,
                    0.5 * self._stock_diameter_mm if self._stock_diameter_mm else None,
                )
                if pts_pair.shape[0] == 0:
                    continue
                all_hulls.extend(
                    m3d.Manifold.hull_points(pts_pair[k]) for k in range(pts_pair.shape[0])
                )

        if not all_hulls:
            return ProcessStepOutput(
                modified=False,
                removed_volume_mm3=0.0,
                remaining_volume_mm3=self._remaining_volume_mm3,
                mesh_version=self._mesh_version,
                mesh_data=None,
                metrics={"aabb_rejected": True},
            )

        vol_before = self._remaining_volume_mm3
        new_stock = (
            self._stock - all_hulls[0]
            if len(all_hulls) == 1
            else m3d.Manifold.batch_boolean([self._stock, *all_hulls], m3d.OpType.Subtract)
        )
        if not new_stock.is_empty():
            simplified = new_stock.as_original().simplify(1e-5)
            if not simplified.is_empty():
                new_stock = simplified
        vol_after = 0.0 if new_stock.is_empty() else float(new_stock.volume())
        delta_vol = max(0.0, vol_before - vol_after)
        if delta_vol <= self.volume_eps_mm3:
            return ProcessStepOutput(
                modified=False,
                removed_volume_mm3=0.0,
                remaining_volume_mm3=self._remaining_volume_mm3,
                mesh_version=self._mesh_version,
                mesh_data=None,
                metrics={"sub_steps": len(dense_poses)},
            )

        self._stock = new_stock
        self._stock_bounds = _aabb_from_manifold(new_stock)
        self._remaining_volume_mm3 = vol_after
        self._removed_volume_mm3 = max(0.0, self._initial_volume_mm3 - vol_after)
        self._mesh_version += 1
        self._cached_mesh_data = None
        self._cached_mesh_binary = None
        self._cached_link_solid = None

        mesh_data = None if bool(process_io.get("defer_mesh_data", False)) else self.get_mesh_data()
        return ProcessStepOutput(
            modified=True,
            removed_volume_mm3=delta_vol,
            remaining_volume_mm3=self._remaining_volume_mm3,
            mesh_version=self._mesh_version,
            mesh_data=mesh_data,
            metrics={
                "sub_steps": len(dense_poses),
                "total_removed_volume_mm3": self._removed_volume_mm3,
            },
        )

    def _resolve_slice_frame(
        self,
        query: Mapping[str, Any],
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Construct right-handed orthonormal slice frame `(origin, normal, u_axis, v_axis)`."""
        plane_origin_raw = query.get("plane_origin")
        plane_normal_raw = query.get("plane_normal")

        if plane_origin_raw is not None and plane_normal_raw is not None:
            origin = np.asarray(plane_origin_raw, dtype=np.float64).reshape(3)
            normal = _normalize_vec3(plane_normal_raw, "plane_normal")

            if query.get("v_axis") is not None:
                v_raw = _normalize_vec3(query["v_axis"], "v_axis")
                v_proj = v_raw - float(np.dot(v_raw, normal)) * normal
                v_axis = _normalize_vec3(v_proj, "v_axis orthogonal to plane_normal")
            else:
                v_ref = (
                    np.array([0.0, 0.0, 1.0], dtype=np.float64)
                    if abs(float(normal[2])) < 0.99
                    else np.array([0.0, 1.0, 0.0], dtype=np.float64)
                )
                v_axis = _normalize_vec3(v_ref - float(np.dot(v_ref, normal)) * normal, "v_axis")

            if query.get("u_axis") is not None:
                u_raw = _normalize_vec3(query["u_axis"], "u_axis")
                u_proj = u_raw - float(np.dot(u_raw, normal)) * normal
                u_axis = _normalize_vec3(u_proj, "u_axis orthogonal to plane_normal")
            else:
                # Right-handed basis: u x v = normal  <=>  u = v x normal
                u_axis = _normalize_vec3(np.cross(v_axis, normal), "u_axis")
            return origin, normal, u_axis, v_axis

        # Convenience cylindrical end-mill tangent plane: (radius_mm, flute_angle_deg)
        default_r = (
            0.375 * self._stock_diameter_mm
            if self._stock_diameter_mm is not None and self._stock_diameter_mm > 0.0
            else 4.5
        )
        radius_mm = float(query["radius_mm"]) if query.get("radius_mm") is not None else default_r
        flute_deg = float(query.get("flute_angle_deg", 0.0))
        phi = math.radians(flute_deg)
        c_phi = math.cos(phi)
        s_phi = math.sin(phi)

        z_tip = float(
            self._stock_stickout_mm
            if self._stock_stickout_mm is not None
            else self._initial_z_max
        )
        origin = np.array([radius_mm * c_phi, radius_mm * s_phi, z_tip], dtype=np.float64)
        trailing_sign = -1.0 if int(query.get("trailing_sign", 1)) < 0 else 1.0
        if trailing_sign < 0.0:
            u_axis = np.array([s_phi, -c_phi, 0.0], dtype=np.float64)
            normal = np.array([-c_phi, -s_phi, 0.0], dtype=np.float64)
        else:
            normal = np.array([c_phi, s_phi, 0.0], dtype=np.float64)
            u_axis = np.array([-s_phi, c_phi, 0.0], dtype=np.float64)
        v_axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        return origin, normal, u_axis, v_axis

    def inspect_radial_cross_section(self, query: Mapping[str, Any]) -> Dict[str, Any]:
        """Compute exact transverse radial 2D cross-section (`Z_work = z_slice_mm`) metrology (M13.2).

        Measures:
        - `measured_outer_diameter_mm` (`OD`) and `flute_edge_diameter_mm`
        - `core_diameter_mm` (exact point-to-segment distance from tool centerline `(0, 0)`)
        - `od_primary_clearance_deg`, `od_secondary_clearance_deg`, `od_land_width_mm`
        - `undercut_detected` (negative/zero clearance, polar heel drag beyond cutting circle,
          narrow OD land, re-entrant overhang / step-up) and `overcut_detected` (chipped/gouged
          cutting edge or severed center web).
        """
        self._materialize_stock()
        if self._stock is None:
            raise RuntimeError("Workpiece stock has not been initialized")

        stickout_ref = float(
            self._stock_stickout_mm
            if self._stock_stickout_mm is not None
            else self._initial_z_max
        )
        z_slice_raw = query.get("z_slice_mm")
        z_slice_mm = (
            float(z_slice_raw)
            if z_slice_raw is not None
            else round(max(1.0, 0.5 * stickout_ref), 6)
        )

        nominal_d = float(
            query["nominal_diameter_mm"]
            if query.get("nominal_diameter_mm") is not None
            else (self._stock_diameter_mm if self._stock_diameter_mm is not None else 0.0)
        )
        is_flute_gullet_mode = (
            str(query.get("slice_mode") or "").strip().lower() == "flute_gullet"
        )
        out_slice_mode = "flute_gullet" if is_flute_gullet_mode else "radial_od"
        check_flute_gullet = is_flute_gullet_mode or bool(
            query.get("check_flute_gullet", False)
        )
        check_od_relief_in_gullet = (not is_flute_gullet_mode) or bool(
            query.get("check_od_relief", False)
        )

        min_land_width_mm = float(query.get("min_land_width_mm", 0.25))
        max_od_overcut_mm = float(query.get("max_od_overcut_mm", 0.08))
        max_rake_hook_deg = float(query.get("max_rake_hook_deg", 32.0))
        min_core_d_mm = float(
            query.get(
                "min_core_diameter_mm",
                max(0.40, 0.22 * nominal_d) if nominal_d > 1e-6 else 0.40,
            )
        )
        pitch_span_deg = max(25.0, min(360.0, float(query.get("pitch_span_deg", 85.0))))

        flute_deg = float(query.get("flute_angle_deg", 0.0))
        if query.get("helix_angle_deg") is not None and query.get("z_ref_mm") is not None and nominal_d > 1e-6:
            dz_ref = float(query["z_ref_mm"]) - z_slice_mm
            flute_deg = flute_deg + (
                360.0 * dz_ref * math.tan(math.radians(float(query["helix_angle_deg"])))
                / (math.pi * nominal_d)
            )

        t_sgn = -1 if int(query.get("trailing_sign", 1)) < 0 else 1
        phi = math.radians(flute_deg)
        c_phi = math.cos(phi)
        s_phi = math.sin(phi)

        # Right-handed transverse basis `(u_axis, v_axis, normal)`:
        # - `v_axis`: outward radial along expected cutting edge `[cos(phi), sin(phi), 0]`
        # - `u_axis`: trailing relief tangent `t_sgn * [-sin(phi), cos(phi), 0]`
        # - `normal`: `u_axis x v_axis = [0, 0, -t_sgn]`
        origin = np.array([0.0, 0.0, z_slice_mm], dtype=np.float64)
        u_axis = np.array([-float(t_sgn) * s_phi, float(t_sgn) * c_phi, 0.0], dtype=np.float64)
        v_axis = np.array([c_phi, s_phi, 0.0], dtype=np.float64)
        normal = np.array([0.0, 0.0, -float(t_sgn)], dtype=np.float64)

        slice_plane_dto = {
            "origin": [round(float(x), 6) for x in origin],
            "normal": [round(float(x), 6) for x in normal],
            "u_axis": [round(float(x), 6) for x in u_axis],
            "v_axis": [round(float(x), 6) for x in v_axis],
        }

        segs = _slice_manifold_to_ccw_segments_2d(
            self._stock, origin, normal, u_axis, v_axis
        )
        loops = _chain_directed_segments(segs)

        if not loops:
            return {
                "slice_mode": out_slice_mode,
                "z_slice_mm": round(z_slice_mm, 6),
                "measured_outer_diameter_mm": 0.0,
                "flute_edge_diameter_mm": 0.0,
                "core_diameter_mm": 0.0,
                "measured_core_diameter_mm": 0.0,
                "measured_radial_rake_deg": None,
                "web_thickness_ratio": 0.0,
                "gullet_area_mm2": 0.0,
                "total_chip_space_area_mm2": 0.0,
                "open_core_defect": True,
                "rake_hook_overcut": False,
                "adjacent_flank_gouged": False,
                "od_primary_clearance_deg": None,
                "od_secondary_clearance_deg": None,
                "od_land_width_mm": 0.0,
                "primary_clearance_deg": None,
                "secondary_clearance_deg": None,
                "land_width_mm": 0.0,
                "overcut_detected": True,
                "overcut_reasons": ["empty_radial_cross_section"],
                "undercut_detected": True,
                "undercut_reasons": ["empty_radial_cross_section"],
                "removed_volume_mm3": round(float(self._removed_volume_mm3), 6),
                "remaining_volume_mm3": round(float(self._remaining_volume_mm3), 6),
                "is_unmodified_blank": bool(self._removed_volume_mm3 <= self.volume_eps_mm3),
                "slice_plane": slice_plane_dto,
                "profile_2d": [],
                "rake_profile_2d": [],
                "transverse_loop_2d": [],
                "facets": [],
            }

        main_loop = max(loops, key=lambda lp: abs(_polygon_signed_area_2d(lp)))
        if _polygon_signed_area_2d(main_loop) > 0.0:
            cw_loop = list(reversed(main_loop))
        else:
            cw_loop = list(main_loop)

        n_pts = len(cw_loop)
        radii_all = [math.hypot(pt[0], pt[1]) for pt in cw_loop]
        max_r = max(radii_all) if radii_all else 0.0
        measured_od_mm = 2.0 * max_r

        # Point-in-polygon & exact origin-to-segment distance for core_diameter_mm
        origin_inside = False
        j_prev = n_pts - 1
        for i_cur in range(n_pts):
            ui, vi = cw_loop[i_cur]
            uj, vj = cw_loop[j_prev]
            if (vi > 0.0) != (vj > 0.0):
                u_cross = (uj - ui) * (-vi) / (vj - vi) + ui
                if 0.0 < u_cross:
                    origin_inside = not origin_inside
            j_prev = i_cur

        overcut_reasons: List[str] = []
        undercut_reasons: List[str] = []

        if not origin_inside:
            core_diameter_mm = 0.0
            overcut_reasons.append(
                f"center_core_severed: tool axis (0,0) lies outside transverse section at z={z_slice_mm:.3f} mm"
            )
        else:
            min_seg_r = max_r
            for i_cur in range(n_pts):
                u0, v0 = cw_loop[i_cur]
                u1, v1 = cw_loop[(i_cur + 1) % n_pts]
                du = u1 - u0
                dv = v1 - v0
                len2 = du * du + dv * dv
                if len2 <= 1e-18:
                    d_pt = math.hypot(u0, v0)
                else:
                    t_proj = max(0.0, min(1.0, -(u0 * du + v0 * dv) / len2))
                    d_pt = math.hypot(u0 + t_proj * du, v0 + t_proj * dv)
                if d_pt < min_seg_r:
                    min_seg_r = d_pt
            core_diameter_mm = 2.0 * min_seg_r

        transverse_xy = _simplify_collinear_profile(
            [
                (
                    pt[0] * float(u_axis[0]) + pt[1] * c_phi,
                    pt[0] * float(u_axis[1]) + pt[1] * s_phi,
                )
                for pt in cw_loop
            ],
            tol_mm=2e-4,
        )

        # Locate cutting-edge apex near psi = atan2(u, v) == 0 deg
        search_half_deg = min(28.0, 0.36 * pitch_span_deg)
        cand_indices: List[int] = []
        for idx_p, (u_p, v_p) in enumerate(cw_loop):
            if v_p <= 0.0:
                continue
            psi_p = math.degrees(math.atan2(u_p, v_p))
            if abs(psi_p) <= search_half_deg:
                cand_indices.append(idx_p)

        if not cand_indices:
            cand_indices = list(range(n_pts))

        idx_apex = max(
            cand_indices,
            key=lambda idx_p: cw_loop[idx_p][1] - 0.15 * abs(cw_loop[idx_p][0]),
        )
        u_apex, v_apex = cw_loop[idx_apex]
        r_apex = math.hypot(u_apex, v_apex)
        flute_edge_od_mm = 2.0 * r_apex

        if nominal_d > 1e-6:
            if (nominal_d - flute_edge_od_mm) > max_od_overcut_mm:
                overcut_reasons.append(
                    f"cutting_edge_overcut: flute_edge_od={flute_edge_od_mm:.4f} mm < "
                    f"nominal_od={nominal_d:.4f} mm - tol={max_od_overcut_mm:.4f} mm"
                )
            elif (nominal_d - measured_od_mm) > max_od_overcut_mm:
                overcut_reasons.append(
                    f"outer_diameter_overcut: measured_od={measured_od_mm:.4f} mm < "
                    f"nominal_od={nominal_d:.4f} mm - tol={max_od_overcut_mm:.4f} mm"
                )

        # Walk CW (`+u` / `+theta`) from `idx_apex` across primary & secondary flank up to gullet valley
        psi_apex = math.degrees(math.atan2(u_apex, v_apex))
        max_flank_psi_deg = min(75.0, 0.72 * pitch_span_deg)
        flank_chain: List[Tuple[float, float]] = [(u_apex, v_apex)]
        curr_idx = idx_apex
        min_seen_r = r_apex
        sagitta_64 = r_apex * (1.0 - math.cos(math.pi / 64.0))
        for _ in range(n_pts - 1):
            nxt_idx = (curr_idx + 1) % n_pts
            u_n, v_n = cw_loop[nxt_idx]
            psi_n = math.degrees(math.atan2(u_n, v_n))
            if psi_n < min(-2.0, psi_apex - 1.0) or psi_n > max_flank_psi_deg:
                break
            r_n = math.hypot(u_n, v_n)
            u_p, v_p = flank_chain[-1]
            r_p = math.hypot(u_p, v_p)
            # 1. If previous flank already completed primary+secondary relief (deep radial dip)
            #    and a finite cup-wheel rim exits back UP above cutting circle onto unground blank OD,
            #    stop before walking onto unground 64-gon OD segments.
            if t_sgn < 0:
                if (
                    (u_n - u_apex) > max(min(1.65, 0.55 * r_apex), 2.2 * min_land_width_mm)
                    and min_seen_r < r_apex - max(min(0.16, 0.015 * r_apex), 3.0 * sagitta_64)
                    and r_n >= r_apex - 1.5 * sagitta_64
                    and r_n > r_p + 0.008
                ):
                    break
            else:
                if (
                    (u_n - u_apex) > max(1.65, 2.4 * min_land_width_mm)
                    and min_seen_r < r_apex - max(0.16, 0.04 * r_apex)
                    and r_n >= r_apex - 0.5 * sagitta_64
                    and r_n > r_p + 0.01
                ):
                    break
            if (
                (u_p - u_apex) > max(0.35, min_land_width_mm)
                and min_seen_r < r_apex - max(0.025, 3.0 * sagitta_64)
                and r_p >= r_apex - 2.5 * sagitta_64
                and r_n >= r_apex - 2.5 * sagitta_64
            ):
                break
            # 2. Stop at gullet valley minimum or deep (>72 deg) gullet-core drop wall before climbing
            #    wheel exit arc / adjacent rake face
            if t_sgn < 0:
                valley_u_stop = (
                    0.34 * r_apex if pitch_span_deg < 65.0 else min(1.15, 0.48 * r_apex)
                )
                if (
                    (u_n - u_apex) > max(valley_u_stop, 2.2 * min_land_width_mm)
                    and min_seen_r < r_apex - max(0.068, 0.016 * r_apex)
                    and r_n > min_seen_r + 0.015
                ):
                    break
                tooth_u_stop = (
                    0.38 * r_apex if pitch_span_deg < 65.0 else min(1.45, 0.58 * r_apex)
                )
                land_u_stop = (
                    1.35 * min_land_width_mm
                    if pitch_span_deg < 65.0
                    else 1.75 * min_land_width_mm
                )
                if (
                    (u_n - u_apex) > max(tooth_u_stop, land_u_stop)
                    and (
                        (u_n - u_p) <= 0.0
                        or (
                            (v_n - v_p) < -1.5e-3
                            and math.degrees(math.atan2(-(v_n - v_p), u_n - u_p)) > 74.0
                        )
                    )
                ):
                    break
            else:
                if (
                    (u_n - u_apex) > max(1.15, 2.2 * min_land_width_mm)
                    and min_seen_r < r_apex - max(0.068, 0.016 * r_apex)
                    and r_n > min_seen_r + 0.015
                ):
                    break
                if (
                    (u_n - u_apex) > max(1.45, 1.75 * min_land_width_mm)
                    and (v_n - v_p) < -4e-3
                    and math.degrees(math.atan2(-(v_n - v_p), u_n - u_p)) > 74.0
                ):
                    break
            du_s = u_n - u_p
            dv_s = v_n - v_p
            len2_s = du_s * du_s + dv_s * dv_s
            if len2_s > 1e-18:
                t_s = max(0.0, min(1.0, -(u_p * du_s + v_p * dv_s) / len2_s))
                r_seg_min = math.hypot(u_p + t_s * du_s, v_p + t_s * dv_s)
            else:
                r_seg_min = r_n
            flank_chain.append((u_n, v_n))
            min_seen_r = min(min_seen_r, r_n, r_seg_min)
            curr_idx = nxt_idx

        # Collapse sub-5um Boolean triangle-intersection jitter before checking overhang/step defects
        deslivered_flank: List[Tuple[float, float]] = []
        for pt_uv in flank_chain:
            if not deslivered_flank or math.hypot(
                pt_uv[0] - deslivered_flank[-1][0],
                pt_uv[1] - deslivered_flank[-1][1],
            ) > 5e-3:
                deslivered_flank.append(pt_uv)
        if flank_chain and deslivered_flank[-1] != flank_chain[-1]:
            if math.hypot(
                flank_chain[-1][0] - deslivered_flank[-1][0],
                flank_chain[-1][1] - deslivered_flank[-1][1],
            ) > 2e-3:
                deslivered_flank.append(flank_chain[-1])

        # Geometric overhang, step-up, and polar cutting-circle heel-drag checks
        for i in range(len(deslivered_flank) - 1):
            u0, v0 = deslivered_flank[i]
            u1, v1 = deslivered_flank[i + 1]
            du = u1 - u0
            dv = v1 - v0
            if du < -4e-3:
                undercut_reasons.append(
                    f"reentrant_overhang_undercut: du={du:.4f} mm < -4.0e-3 mm at u={u0:.3f} mm"
                )
                break

        for i in range(len(deslivered_flank) - 1):
            u0, v0 = deslivered_flank[i]
            u1, v1 = deslivered_flank[i + 1]
            du = u1 - u0
            dv = v1 - v0
            if -1.5e-3 <= du <= 1e-2 and dv > 1e-2:
                undercut_reasons.append(
                    f"heel_step_up_undercut: dv=+{dv:.4f} mm at u={u0:.3f} mm"
                )
                break

        heel_drag_tol_mm = max(5e-3, 1.8 * sagitta_64)
        for u_pt, v_pt in flank_chain[1:]:
            if (u_pt - u_apex) > 0.02:
                r_pt = math.hypot(u_pt, v_pt)
                if r_pt > r_apex + heel_drag_tol_mm:
                    undercut_reasons.append(
                        f"radial_heel_drag_exceeds_cutting_circle: r={r_pt:.4f} mm > "
                        f"r_apex={r_apex:.4f} mm at u={u_pt:.3f} mm"
                    )
                    break

        raw_facets = _extract_facets_from_upper_chain(
            flank_chain,
            merge_angle_tol_deg=3.5,
            merge_dist_tol_mm=0.025,
        )
        for rf in raw_facets:
            du_f = float(rf["p_end"][0]) - float(rf["p_start"][0])
            dv_f = float(rf["p_end"][1]) - float(rf["p_start"][1])
            if du_f > 1e-6:
                rf["angle_deg"] = round(math.degrees(math.atan2(-dv_f, du_f)), 4)
        raw_f0_w = float(raw_facets[0]["width_mm"]) if raw_facets else 0.0
        raw_f0_ang = float(raw_facets[0]["angle_deg"]) if raw_facets else 0.0
        raw_f0_dv = (
            float(raw_facets[0]["p_end"][1]) - float(raw_facets[0]["p_start"][1])
            if raw_facets
            else 0.0
        )
        is_apex_64gon_sliver = (
            len(raw_facets) >= 2
            and not undercut_reasons
            and (
                (
                    raw_f0_w < min(0.12, 0.55 * max(0.15, min_land_width_mm))
                    and abs(raw_f0_ang) < 3.5
                )
                or (
                    raw_f0_w <= 0.045
                    and abs(raw_f0_ang) < 6.5
                    and raw_f0_dv <= max(4e-3, 1.2 * sagitta_64)
                )
            )
            and float(raw_facets[1]["angle_deg"]) >= 4.0
            and float(raw_facets[1]["width_mm"]) >= min_land_width_mm
        )
        if is_apex_64gon_sliver:
            raw_facets = raw_facets[1:]
            for idx_rf, rf in enumerate(raw_facets):
                rf["kind"] = (
                    "primary" if idx_rf == 0 else ("secondary" if idx_rf == 1 else "other")
                )

        # Merge 96-gon wheel-sector sub-facets (`360/96 = 3.75 deg`) or smooth cylindrical-envelope sub-chords
        for idx_m in (0, 1):
            for iter_m in range(2):
                if len(raw_facets) < idx_m + 2:
                    break
                wa_f = float(raw_facets[idx_m]["width_mm"])
                wb_f = float(raw_facets[idx_m + 1]["width_mm"])
                aa_f = float(raw_facets[idx_m]["angle_deg"])
                ab_f = float(raw_facets[idx_m + 1]["angle_deg"])
                pa_u, pa_v = (
                    float(raw_facets[idx_m]["p_start"][0]),
                    float(raw_facets[idx_m]["p_start"][1]),
                )
                pm_u, pm_v = (
                    float(raw_facets[idx_m]["p_end"][0]),
                    float(raw_facets[idx_m]["p_end"][1]),
                )
                pb_u, pb_v = (
                    float(raw_facets[idx_m + 1]["p_end"][0]),
                    float(raw_facets[idx_m + 1]["p_end"][1]),
                )
                sp_u = pb_u - pa_u
                sp_v = pb_v - pa_v
                sp_len = math.hypot(sp_u, sp_v)
                sag_join = (
                    abs((pm_u - pa_u) * sp_v - (pm_v - pa_v) * sp_u) / sp_len
                    if sp_len > 1e-9
                    else 1.0
                )
                if sp_u <= 1e-6:
                    break

                if t_sgn < 0:
                    n_fl_est = int(
                        query.get("num_flutes")
                        or len(query.get("flute_angles_at_slice_deg") or ())
                    )
                    is_small_4f = r_apex <= 2.3 and n_fl_est >= 4
                    sec_min_sub_w = 0.65
                    width_ok = (
                        (
                            (wa_f + wb_f) >= min_land_width_mm
                            and (wa_f + wb_f) <= 2.8
                            and (wb_f <= 0.55 or abs(aa_f - ab_f) <= 6.2)
                            and (iter_m == 0 or min(wa_f, wb_f) <= 0.28)
                        )
                        if idx_m == 0
                        else (min(wa_f, wb_f) <= sec_min_sub_w and (wa_f + wb_f) <= 2.8)
                    )
                    min_sub_ang = 2.2 if (idx_m == 0 and iter_m == 0) else 4.5
                    max_sec_upper = 27.5 if aa_f < 18.8 else 22.8
                    max_upper_ang = 20.5 if idx_m == 0 else max_sec_upper
                    max_subfacet_diff = (
                        (8.8 if iter_m == 0 else 6.5)
                        if idx_m == 0
                        else (7.4 if is_small_4f else 5.2)
                    )
                    if not (
                        aa_f >= min_sub_ang
                        and ab_f >= min_sub_ang
                        and ab_f <= max_upper_ang
                        and abs(aa_f - ab_f) <= max_subfacet_diff
                        and width_ok
                        and sag_join <= (0.035 if idx_m == 0 else 0.030)
                    ):
                        break
                else:
                    width_ok = (
                        (wa_f + wb_f) >= min_land_width_mm and (wa_f + wb_f) <= 2.8
                        if idx_m == 0
                        else (min(wa_f, wb_f) <= 0.50 and (wa_f + wb_f) <= 2.8)
                    )
                    max_subfacet_diff = (
                        5.8 if (idx_m == 0 and wb_f <= 0.30 and ab_f < aa_f) else 4.5
                    )
                    max_sag = 0.022 if idx_m == 0 else 0.020
                    if not (
                        aa_f >= 4.5
                        and ab_f >= 4.5
                        and ab_f <= 89.0
                        and abs(aa_f - ab_f) <= max_subfacet_diff
                        and width_ok
                        and sag_join <= max_sag
                    ):
                        break

                merged_fm = {
                    "kind": "primary" if idx_m == 0 else "secondary",
                    "angle_deg": round(math.degrees(math.atan2(-sp_v, sp_u)), 4),
                    "width_mm": round(sp_u, 5),
                    "p_start": raw_facets[idx_m]["p_start"],
                    "p_end": raw_facets[idx_m + 1]["p_end"],
                }
                raw_facets = [
                    *raw_facets[:idx_m],
                    merged_fm,
                    *raw_facets[idx_m + 2 :],
                ]
                for idx_rf, rf in enumerate(raw_facets):
                    rf["kind"] = (
                        "primary" if idx_rf == 0 else ("secondary" if idx_rf == 1 else "other")
                    )
        profile_2d = _simplify_collinear_profile(flank_chain, tol_mm=1e-4)

        primary_deg: Optional[float] = None
        secondary_deg: Optional[float] = None
        land_width_mm: float = 0.0

        if not raw_facets:
            undercut_reasons.append("no_valid_od_clearance_facets")
        else:
            primary_deg = float(raw_facets[0]["angle_deg"])
            land_width_mm = float(raw_facets[0]["width_mm"])
            if len(raw_facets) >= 2:
                secondary_deg = float(raw_facets[1]["angle_deg"])

            if primary_deg <= 1e-4:
                undercut_reasons.append(
                    f"negative_or_zero_od_primary_clearance: {primary_deg:.2f} deg <= 0.00 deg (heel drag)"
                )
            for facet in raw_facets[1:]:
                f_ang = float(facet["angle_deg"])
                if f_ang <= 1e-4:
                    undercut_reasons.append(
                        f"negative_or_zero_od_trailing_clearance ({facet['kind']}): {f_ang:.2f} deg <= 0.00 deg"
                    )
                    break

            if land_width_mm < min_land_width_mm:
                undercut_reasons.append(
                    f"od_primary_land_too_narrow: {land_width_mm:.3f} mm < min_land_width_mm ({min_land_width_mm:.3f} mm)"
                )

        # --- M15.2 Radial Rake / Hook Angle, Web Ratio & Per-Flute Gullet Chip-Space Metrology ---
        web_thickness_ratio = (
            round(core_diameter_mm / nominal_d, 6) if nominal_d > 1e-6 else 0.0
        )
        r_blank_ref = 0.5 * nominal_d if nominal_d > 1e-6 else max_r
        a_solid_total = sum(abs(_polygon_signed_area_2d(lp)) for lp in loops)
        total_chip_space_area_mm2 = max(
            0.0, math.pi * r_blank_ref * r_blank_ref - a_solid_total
        )

        flutes_at_slice_raw = query.get("flute_angles_at_slice_deg")
        sorted_flutes: List[float] = []
        if isinstance(flutes_at_slice_raw, (list, tuple)) and len(flutes_at_slice_raw) >= 2:
            sorted_flutes = sorted({round(float(a) % 360.0, 6) for a in flutes_at_slice_raw})

        flute_mod = flute_deg % 360.0
        if len(sorted_flutes) >= 2:
            idx_cur_fl = min(
                range(len(sorted_flutes)),
                key=lambda k_fl: abs(
                    ((sorted_flutes[k_fl] - flute_mod + 180.0) % 360.0) - 180.0
                ),
            )
            cur_fl_deg = sorted_flutes[idx_cur_fl]
            prev_fl_deg = sorted_flutes[(idx_cur_fl - 1) % len(sorted_flutes)]
            sector_span_deg = (cur_fl_deg - prev_fl_deg) % 360.0
            if sector_span_deg <= 1e-6:
                sector_span_deg = 360.0
            min_flute_pitch_deg = min(
                ((sorted_flutes[(k_fl + 1) % len(sorted_flutes)] - sorted_flutes[k_fl]) % 360.0)
                or 360.0
                for k_fl in range(len(sorted_flutes))
            )
        elif query.get("num_flutes") is not None and int(query["num_flutes"]) >= 2:
            n_fl_q = int(query["num_flutes"])
            cur_fl_deg = flute_mod
            sector_span_deg = 360.0 / float(n_fl_q)
            prev_fl_deg = (cur_fl_deg - sector_span_deg) % 360.0
            min_flute_pitch_deg = sector_span_deg
        else:
            cur_fl_deg = flute_mod
            sector_span_deg = max(25.0, min(360.0, float(query.get("sector_span_deg", pitch_span_deg))))
            prev_fl_deg = (cur_fl_deg - sector_span_deg) % 360.0
            min_flute_pitch_deg = min(pitch_span_deg, sector_span_deg)

        loops_xy_rot: List[List[Tuple[float, float]]] = [
            [
                (
                    pt[0] * float(u_axis[0]) + pt[1] * c_phi,
                    pt[0] * float(u_axis[1]) + pt[1] * s_phi,
                )
                for pt in lp_item
            ]
            for lp_item in loops
        ]

        delta_shift_rad = min(
            math.radians(20.0), 0.24 * math.radians(max(20.0, min_flute_pitch_deg))
        )
        if t_sgn < 0:
            if len(sorted_flutes) >= 2:
                next_fl_deg = sorted_flutes[(idx_cur_fl + 1) % len(sorted_flutes)]
                gul_span_deg = (next_fl_deg - cur_fl_deg) % 360.0
                if gul_span_deg <= 1e-6:
                    gul_span_deg = 360.0
            else:
                gul_span_deg = sector_span_deg
            alpha_span_rad = math.radians(gul_span_deg)
            alpha_start_rad = math.radians(cur_fl_deg) - delta_shift_rad
        else:
            alpha_span_rad = math.radians(sector_span_deg)
            alpha_end_rad = math.radians(cur_fl_deg) + delta_shift_rad
            alpha_start_rad = alpha_end_rad - alpha_span_rad
        solid_in_sector = _compute_sector_loops_area_2d(
            loops_xy_rot, alpha_start_rad, alpha_span_rad
        )
        gullet_area_mm2 = max(
            0.0, 0.5 * r_blank_ref * r_blank_ref * alpha_span_rad - solid_in_sector
        )

        # Locate cutting-edge rake corner (`idx_rake_apex`) and walk CCW (`-u` / gullet) down rake face
        idx_rake_apex = idx_apex
        od_ring_tol = max(0.035, 2.6 * sagitta_64)
        for _ in range(min(14, n_pts - 1)):
            prv_cand = (idx_rake_apex - 1) % n_pts
            u_pc, v_pc = cw_loop[prv_cand]
            if v_pc <= 0.0:
                break
            psi_pc = math.degrees(math.atan2(u_pc, v_pc))
            r_pc = math.hypot(u_pc, v_pc)
            if psi_pc < -search_half_deg or r_pc < r_apex - od_ring_tol:
                break
            idx_rake_apex = prv_cand

        u_rk0, v_rk0 = cw_loop[idx_rake_apex]
        r_rk0 = math.hypot(u_rk0, v_rk0)
        if r_rk0 > 1e-9:
            er_u, er_v = u_rk0 / r_rk0, v_rk0 / r_rk0
        else:
            er_u, er_v = 0.0, 1.0
        et_u, et_v = er_v, -er_u  # points into solid tooth (`+u`)

        rake_chain: List[Tuple[float, float]] = [(u_rk0, v_rk0)]
        cur_rk_idx = idx_rake_apex
        min_rk_r = r_rk0
        max_gullet_walk_deg = min(135.0, 0.85 * sector_span_deg)
        for _ in range(n_pts - 1):
            prv_idx = (cur_rk_idx - 1) % n_pts
            u_q, v_q = cw_loop[prv_idx]
            r_q = math.hypot(u_q, v_q)
            proj_r = u_q * er_u + v_q * er_v
            proj_t = u_q * et_u + v_q * et_v
            psi_from_rk0 = math.degrees(math.atan2(proj_t, proj_r))
            if psi_from_rk0 < -max_gullet_walk_deg:
                break
            if (
                min_rk_r < r_rk0 - max(0.12, 0.06 * r_rk0)
                and r_q > min_rk_r + max(0.03, 0.015 * r_rk0)
            ):
                break
            u_prev_rk, v_prev_rk = rake_chain[-1]
            du_seg = u_q - u_prev_rk
            dv_seg = v_q - v_prev_rk
            seg_l2 = du_seg * du_seg + dv_seg * dv_seg
            if seg_l2 > 1e-18:
                t_seg_min = max(
                    0.0, min(1.0, -(u_prev_rk * du_seg + v_prev_rk * dv_seg) / seg_l2)
                )
                r_seg_floor = math.hypot(
                    u_prev_rk + t_seg_min * du_seg, v_prev_rk + t_seg_min * dv_seg
                )
            else:
                r_seg_floor = r_q
            rake_chain.append((u_q, v_q))
            min_rk_r = min(min_rk_r, r_q, r_seg_floor)
            cur_rk_idx = prv_idx

        flute_depth_meas = max(0.0, r_rk0 - min_rk_r)
        measured_radial_rake_deg: Optional[float] = None
        rk_dr_du: List[Tuple[float, float]] = [
            (
                (u_rk0 - pt_r[0]) * er_u + (v_rk0 - pt_r[1]) * er_v,
                (pt_r[0] - u_rk0) * et_u + (pt_r[1] - v_rk0) * et_v,
            )
            for pt_r in rake_chain
        ]
        if len(rk_dr_du) >= 2 and flute_depth_meas >= max(0.16, 0.05 * r_rk0):
            dr_lo = max(0.03, min(0.035 * r_rk0, 0.10 * flute_depth_meas))
            dr_hi = max(
                dr_lo + 0.04,
                min(0.28 * flute_depth_meas, 0.14 * r_rk0, 1.10),
            )
            sample_drs = [dr_lo + (dr_hi - dr_lo) * (k_s / 7.0) for k_s in range(8)]
            sum_dr2 = 0.0
            sum_dr_du = 0.0
            for dr_s in sample_drs:
                du_hit: Optional[float] = None
                for i_rk in range(len(rk_dr_du) - 1):
                    dra, dua = rk_dr_du[i_rk]
                    drb, dub = rk_dr_du[i_rk + 1]
                    if (dra <= dr_s <= drb + 1e-9) or (drb <= dr_s <= dra + 1e-9):
                        denom_dr = drb - dra
                        if abs(denom_dr) <= 1e-12:
                            du_hit = 0.5 * (dua + dub)
                        else:
                            frac_dr = max(0.0, min(1.0, (dr_s - dra) / denom_dr))
                            du_hit = dua + frac_dr * (dub - dua)
                        break
                if du_hit is not None:
                    sum_dr2 += dr_s * dr_s
                    sum_dr_du += dr_s * du_hit
            if sum_dr2 > 1e-12:
                measured_radial_rake_deg = round(
                    math.degrees(math.atan2(sum_dr_du, sum_dr2)), 4
                )

        # Open-core & rake-hook / adjacent-flank defect checks
        open_core_reasons: List[str] = []
        sig_area_thresh = max(0.05, 0.005 * r_blank_ref * r_blank_ref)
        sig_loops = [
            lp_c for lp_c in loops if abs(_polygon_signed_area_2d(lp_c)) > sig_area_thresh
        ]
        if not origin_inside:
            open_core_reasons.append(
                f"open_core_center_severed: tool axis (0,0) breached at z={z_slice_mm:.3f} mm"
            )
        elif core_diameter_mm < min_core_d_mm:
            open_core_reasons.append(
                f"open_core_web_too_thin: core_diameter={core_diameter_mm:.4f} mm < "
                f"min_core_diameter={min_core_d_mm:.4f} mm"
            )
        if len(sig_loops) > 1:
            open_core_reasons.append(
                f"open_core_split_islands: {len(sig_loops)} disconnected cross-section islands"
            )
        open_core_defect = len(open_core_reasons) > 0

        rake_hook_reasons: List[str] = []
        max_du_seen = 0.0
        max_hook_seen = -90.0
        min_hook_dr = max(0.08, 0.03 * r_rk0)
        upper_rake_dr_limit = 0.45 * max(0.25, flute_depth_meas)
        for dr_v, du_v in rk_dr_du[1:]:
            if dr_v < min_hook_dr:
                continue
            loc_hook_deg = math.degrees(math.atan2(du_v, dr_v))
            if dr_v <= upper_rake_dr_limit:
                if loc_hook_deg > max_rake_hook_deg:
                    rake_hook_reasons.append(
                        f"excessive_rake_hook_angle: local_hook={loc_hook_deg:.2f} deg > "
                        f"max_rake_hook_deg={max_rake_hook_deg:.2f} deg"
                    )
                    break
                if du_v > max_du_seen:
                    max_du_seen = du_v
                    max_hook_seen = max(max_hook_seen, loc_hook_deg)
                elif (
                    max_du_seen > max(0.18, 0.045 * r_rk0)
                    and max_hook_seen > max(26.0, max_rake_hook_deg)
                    and du_v < max_du_seen - max(0.12, 0.03 * r_rk0)
                ):
                    rake_hook_reasons.append(
                        f"concave_rake_hook_pocket_undercut: peak_du={max_du_seen:.3f} mm reversed to {du_v:.3f} mm"
                    )
                    break

        adjacent_flank_gouged = False
        if len(sorted_flutes) >= 2 and nominal_d > 1e-6:
            prev_rel_deg = -sector_span_deg
            prev_cands = [
                pt_c
                for pt_c in cw_loop
                if abs(
                    ((math.degrees(math.atan2(pt_c[0], pt_c[1])) - prev_rel_deg + 180.0) % 360.0)
                    - 180.0
                )
                <= min(16.0, 0.25 * sector_span_deg)
            ]
            if prev_cands:
                r_prev_max = max(math.hypot(pt_c[0], pt_c[1]) for pt_c in prev_cands)
                if (0.5 * nominal_d - r_prev_max) > (0.5 * max_od_overcut_mm + 0.02):
                    adjacent_flank_gouged = True
                    rake_hook_reasons.append(
                        f"adjacent_flute_edge_gouged: preceding_edge_r={r_prev_max:.4f} mm < "
                        f"nominal_r={0.5 * nominal_d:.4f} mm"
                    )
        rake_hook_overcut = len(rake_hook_reasons) > 0

        if check_flute_gullet:
            for r_oc in (*open_core_reasons, *rake_hook_reasons):
                if r_oc not in overcut_reasons:
                    overcut_reasons.append(r_oc)

        effective_undercut_reasons = (
            list(undercut_reasons) if check_od_relief_in_gullet else []
        )
        combined_reasons = list(effective_undercut_reasons) + [
            r for r in overcut_reasons if r not in effective_undercut_reasons
        ]
        rake_profile_2d = _simplify_collinear_profile(rake_chain, tol_mm=1e-4)
        out_profile_2d = (
            _simplify_collinear_profile(
                list(reversed(rake_chain[1:])) + flank_chain, tol_mm=1e-4
            )
            if is_flute_gullet_mode
            else profile_2d
        )

        return {
            "slice_mode": out_slice_mode,
            "z_slice_mm": round(z_slice_mm, 6),
            "measured_outer_diameter_mm": round(measured_od_mm, 5),
            "flute_edge_diameter_mm": round(flute_edge_od_mm, 5),
            "core_diameter_mm": round(core_diameter_mm, 5),
            "measured_core_diameter_mm": round(core_diameter_mm, 5),
            "measured_radial_rake_deg": measured_radial_rake_deg,
            "web_thickness_ratio": web_thickness_ratio,
            "gullet_area_mm2": round(gullet_area_mm2, 5),
            "total_chip_space_area_mm2": round(total_chip_space_area_mm2, 5),
            "open_core_defect": open_core_defect,
            "rake_hook_overcut": rake_hook_overcut,
            "adjacent_flank_gouged": adjacent_flank_gouged,
            "od_primary_clearance_deg": primary_deg,
            "od_secondary_clearance_deg": secondary_deg,
            "od_land_width_mm": round(float(land_width_mm), 5),
            "primary_clearance_deg": primary_deg,
            "secondary_clearance_deg": secondary_deg,
            "land_width_mm": round(float(land_width_mm), 5),
            "overcut_detected": len(overcut_reasons) > 0,
            "overcut_reasons": overcut_reasons,
            "undercut_detected": len(combined_reasons) > 0,
            "undercut_reasons": combined_reasons,
            "removed_volume_mm3": round(float(self._removed_volume_mm3), 6),
            "remaining_volume_mm3": round(float(self._remaining_volume_mm3), 6),
            "is_unmodified_blank": bool(self._removed_volume_mm3 <= self.volume_eps_mm3),
            "slice_plane": slice_plane_dto,
            "profile_2d": out_profile_2d,
            "rake_profile_2d": rake_profile_2d,
            "transverse_loop_2d": transverse_xy,
            "facets": raw_facets,
        }

    def inspect_ball_nose_metrology(self, query: Mapping[str, Any]) -> Dict[str, Any]:
        """Compute 3D cutting-edge, meridional profile & normal-plane metrology on ball/toroidal noses (M14.2).

        Extracts:
        - `cutting_edge_3d` (`[[x, y, z], ...]`) and `meridional_profile_2d` (`[[r, z], ...]`)
        - `measured_nose_radius_mm` and `nose_profile_max_dev_mm`
        - `ball_primary_clearance_deg`, `ball_secondary_clearance_deg`, `ball_land_width_mm`
          in the exact normal plane `(u_axis=e_theta, v_axis=N_surf(gamma), normal=-t_merid(gamma))`
        - `center_gouge_detected` (chisel/apex gouge near tool centerline) and
          `blend_gouge_detected` (radial step/notch or tangent kink across `z = z_center`).
        """
        self._materialize_stock()
        if self._stock is None:
            raise RuntimeError("Workpiece stock has not been initialized")

        stickout_ref = float(
            query["reference_tip_z_mm"]
            if query.get("reference_tip_z_mm") is not None
            else (
                self._stock_stickout_mm
                if self._stock_stickout_mm is not None
                else self._initial_z_max
            )
        )
        nominal_d = float(
            query["nominal_diameter_mm"]
            if query.get("nominal_diameter_mm") is not None
            else (self._stock_diameter_mm if self._stock_diameter_mm is not None else 10.0)
        )
        r_tool = max(0.5, 0.5 * nominal_d)

        raw_nose_r = (
            query["nose_radius_mm"]
            if query.get("nose_radius_mm") is not None
            else (
                query["nominal_nose_radius_mm"]
                if query.get("nominal_nose_radius_mm") is not None
                else self._stock_nose_radius_mm
            )
        )
        r_nose_nom = (
            min(r_tool, max(0.20, float(raw_nose_r)))
            if raw_nose_r is not None
            else r_tool
        )
        r_flat = max(0.0, r_tool - r_nose_nom)
        nose_kind = "corner_radius" if r_flat > 1e-4 else "ball_nose"
        z_center = stickout_ref - r_nose_nom

        min_land_width_mm = float(query.get("min_land_width_mm", 0.20))
        max_center_gouge_mm = float(query.get("max_center_gouge_mm", 0.22))
        max_blend_step_mm = float(query.get("max_blend_step_mm", 0.075))
        default_pitch = self._stock_pitch_span_deg if self._stock_pitch_span_deg is not None else 85.0
        pitch_span_deg = max(25.0, min(360.0, float(query.get("pitch_span_deg", default_pitch))))
        gamma_slice_deg = min(86.0, max(16.0, float(query.get("meridian_angle_deg", 45.0))))

        flute_ref_deg = float(query.get("flute_angle_deg", 0.0))
        z_ref_mm = (
            float(query["z_ref_mm"])
            if query.get("z_ref_mm") is not None
            else (self._stock_z_ref_mm if self._stock_z_ref_mm is not None else z_center)
        )
        helix_deg_opt = (
            float(query["helix_angle_deg"])
            if query.get("helix_angle_deg") is not None
            else self._stock_helix_angle_deg
        )
        c_joint_sign = float(query.get("c_joint_sign", self._stock_c_joint_sign))

        def _expected_phi_deg(z_val: float, fallback_deg: float) -> float:
            if helix_deg_opt is not None and nominal_d > 1e-6:
                dz_r = z_ref_mm - z_val
                return flute_ref_deg + c_joint_sign * (
                    360.0 * dz_r * math.tan(math.radians(helix_deg_opt)) / (math.pi * nominal_d)
                )
            return fallback_deg

        search_half_deg = min(30.0, 0.38 * pitch_span_deg)

        def _slice_normal_station(
            gamma_deg: float,
            phi_deg: float,
        ) -> Tuple[
            np.ndarray,
            np.ndarray,
            np.ndarray,
            np.ndarray,
            List[Tuple[float, float]],
            Optional[int],
        ]:
            gam = math.radians(gamma_deg)
            phi = math.radians(phi_deg)
            cp, sp = math.cos(phi), math.sin(phi)
            sg, cg = math.sin(gam), math.cos(gam)
            orig = np.array([r_flat * cp, r_flat * sp, z_center], dtype=np.float64)
            u_ax = np.array([-sp, cp, 0.0], dtype=np.float64)
            v_ax = np.array([sg * cp, sg * sp, cg], dtype=np.float64)
            norm = np.array([cg * cp, cg * sp, -sg], dtype=np.float64)

            segs_st = _slice_manifold_to_ccw_segments_2d(self._stock, orig, norm, u_ax, v_ax)
            if segs_st.shape[0] > 0:
                v_off = float(np.dot(orig, v_ax))
                segs_st = segs_st.copy()
                segs_st[:, :, 1] -= v_off
            loops_st = _chain_directed_segments(segs_st)
            if not loops_st:
                return orig, norm, u_ax, v_ax, [], None

            best_cw: List[Tuple[float, float]] = []
            best_score = -1e18
            best_idx: Optional[int] = None

            if helix_deg_opt is not None:
                for lp in loops_st:
                    cw_cand = (
                        list(reversed(lp)) if _polygon_signed_area_2d(lp) > 0.0 else list(lp)
                    )
                    n_c = len(cw_cand)
                    best_cross_v = -1e18
                    best_cross_edge: Optional[Tuple[int, float]] = None
                    for i_e in range(n_c):
                        ua, va = cw_cand[i_e]
                        ub, vb = cw_cand[(i_e + 1) % n_c]
                        if ua <= 1e-5 and ub >= -1e-5 and (ub - ua) > -1e-6:
                            if abs(ub - ua) <= 1e-9:
                                v0 = max(va, vb)
                            else:
                                t0 = max(0.0, min(1.0, (0.0 - ua) / (ub - ua)))
                                v0 = va + t0 * (vb - va)
                            if v0 > 0.12 * r_nose_nom and v0 > best_cross_v:
                                best_cross_v = v0
                                best_cross_edge = (i_e, v0)
                    if best_cross_edge is not None and best_cross_v > best_score:
                        i_e, v0 = best_cross_edge
                        ua, va = cw_cand[i_e]
                        ub, vb = cw_cand[(i_e + 1) % n_c]
                        best_score = best_cross_v
                        if abs(ua) <= 1e-5:
                            best_cw = cw_cand
                            best_idx = i_e
                        elif abs(ub) <= 1e-5:
                            best_cw = cw_cand
                            best_idx = (i_e + 1) % n_c
                        else:
                            best_cw = (
                                cw_cand[: i_e + 1]
                                + [(0.0, v0)]
                                + cw_cand[i_e + 1 :]
                            )
                            best_idx = i_e + 1

            if best_idx is None:
                apex_half_deg = 14.0 if helix_deg_opt is not None else search_half_deg
                u_min_apex = -max(0.28, 0.14 * r_nose_nom) if helix_deg_opt is not None else -1e9
                for lp in loops_st:
                    cw_cand = (
                        list(reversed(lp)) if _polygon_signed_area_2d(lp) > 0.0 else list(lp)
                    )
                    local_cands: List[int] = []
                    for idx_p, (u_p, v_p) in enumerate(cw_cand):
                        if v_p <= 0.12 * r_nose_nom or u_p < u_min_apex:
                            continue
                        psi_p = math.degrees(math.atan2(u_p, v_p))
                        if abs(psi_p) <= apex_half_deg:
                            local_cands.append(idx_p)
                    if not local_cands:
                        continue
                    idx_loc = max(
                        local_cands,
                        key=lambda idx_p: cw_cand[idx_p][1] - 0.24 * abs(cw_cand[idx_p][0]),
                    )
                    sc = cw_cand[idx_loc][1] - 0.24 * abs(cw_cand[idx_loc][0])
                    if sc > best_score:
                        best_score = sc
                        best_cw = cw_cand
                        best_idx = idx_loc

            if best_idx is None:
                main_lp = max(loops_st, key=lambda lp: abs(_polygon_signed_area_2d(lp)))
                best_cw = (
                    list(reversed(main_lp))
                    if _polygon_signed_area_2d(main_lp) > 0.0
                    else list(main_lp)
                )
                if best_cw:
                    best_idx = max(
                        range(len(best_cw)),
                        key=lambda idx_p: best_cw[idx_p][1] - 0.18 * abs(best_cw[idx_p][0]),
                    )
            return orig, norm, u_ax, v_ax, best_cw, best_idx

        def _slice_cyl_station(z_val: float, phi_deg: float) -> Optional[np.ndarray]:
            phi = math.radians(phi_deg)
            cp, sp = math.cos(phi), math.sin(phi)
            orig = np.array([0.0, 0.0, z_val], dtype=np.float64)
            u_ax = np.array([-sp, cp, 0.0], dtype=np.float64)
            v_ax = np.array([cp, sp, 0.0], dtype=np.float64)
            norm = np.array([0.0, 0.0, -1.0], dtype=np.float64)
            segs_c = _slice_manifold_to_ccw_segments_2d(self._stock, orig, norm, u_ax, v_ax)
            loops_c = _chain_directed_segments(segs_c)
            if not loops_c:
                return None
            main_lp = max(loops_c, key=lambda lp: abs(_polygon_signed_area_2d(lp)))
            cw_c = (
                list(reversed(main_lp))
                if _polygon_signed_area_2d(main_lp) > 0.0
                else list(main_lp)
            )
            if helix_deg_opt is not None:
                n_cc = len(cw_c)
                best_vc = -1e18
                for i_c in range(n_cc):
                    ua, va = cw_c[i_c]
                    ub, vb = cw_c[(i_c + 1) % n_cc]
                    if ua <= 1e-5 and ub >= -1e-5 and (ub - ua) > -1e-6:
                        if abs(ub - ua) <= 1e-9:
                            v0 = max(va, vb)
                        else:
                            t0 = max(0.0, min(1.0, (0.0 - ua) / (ub - ua)))
                            v0 = va + t0 * (vb - va)
                        if v0 > 0.15 * r_tool and v0 > best_vc:
                            best_vc = v0
                if best_vc > 0.0:
                    return orig + best_vc * v_ax
            cands_c = [
                i
                for i, (u_p, v_p) in enumerate(cw_c)
                if v_p > 0.15 * r_tool
                and abs(math.degrees(math.atan2(u_p, v_p))) <= search_half_deg
            ]
            if not cands_c:
                return None
            idx_c = max(cands_c, key=lambda i: cw_c[i][1] - 0.15 * abs(cw_c[i][0]))
            u_ap, v_ap = cw_c[idx_c]
            return orig + u_ap * u_ax + v_ap * v_ax

        # 1. Sample 3D cutting-edge stations from cylindrical blend up to near-apex
        z_min_stock = float(self._stock_bounds[2]) if self._stock_bounds is not None else 0.0
        cyl_offsets = [1.10, 0.55, 0.15]
        z_cyl_stations = [
            z_center - off
            for off in cyl_offsets
            if (z_center - off) > max(1.0, z_min_stock + 1.5)
        ]

        cyl_edge_pts: List[np.ndarray] = []
        running_phi_deg = flute_ref_deg
        for z_c_st in reversed(z_cyl_stations):
            phi_st = _expected_phi_deg(z_c_st, running_phi_deg)
            pt_c = _slice_cyl_station(z_c_st, phi_st)
            if pt_c is not None:
                cyl_edge_pts.append(pt_c)
                if helix_deg_opt is None:
                    running_phi_deg = math.degrees(math.atan2(float(pt_c[1]), float(pt_c[0])))
        cyl_edge_pts.reverse()

        gamma_arc_samples = [88.0, 82.0, 75.0, 67.0, 58.0, 50.0, 42.0, 34.0, 26.0, 18.0]
        if r_nose_nom < 1.2:
            gamma_arc_samples = [86.0, 76.0, 65.0, 54.0, 43.0, 32.0, 22.0]

        nose_edge_pts: List[np.ndarray] = []
        nose_edge_gammas: List[float] = []
        running_phi_deg = _expected_phi_deg(z_center, flute_ref_deg)
        for gam_s in gamma_arc_samples:
            z_nom_s = z_center + r_nose_nom * math.cos(math.radians(gam_s))
            phi_s = _expected_phi_deg(z_nom_s, running_phi_deg)
            orig_s, _, u_ax_s, v_ax_s, cw_s, idx_s = _slice_normal_station(gam_s, phi_s)
            if cw_s and idx_s is not None:
                u_ap_s, v_ap_s = cw_s[idx_s]
                if v_ap_s > 0.12 * r_nose_nom:
                    p3d_s = orig_s + u_ap_s * u_ax_s + v_ap_s * v_ax_s
                    nose_edge_pts.append(p3d_s)
                    nose_edge_gammas.append(gam_s)
                    if helix_deg_opt is None and math.hypot(float(p3d_s[0]), float(p3d_s[1])) > 0.25:
                        running_phi_deg = math.degrees(
                            math.atan2(float(p3d_s[1]), float(p3d_s[0]))
                        )

        all_edge_pts = cyl_edge_pts + nose_edge_pts
        cutting_edge_3d = [
            [round(float(p[0]), 5), round(float(p[1]), 5), round(float(p[2]), 5)]
            for p in all_edge_pts
        ]
        meridional_profile_2d = [
            [round(math.hypot(float(p[0]), float(p[1])), 5), round(float(p[2]), 5)]
            for p in all_edge_pts
        ]

        # 2. Fit nose arc radius `(r_i, z_i)` & compute `nose_profile_max_dev_mm`
        nose_rz = [
            (math.hypot(float(p[0]), float(p[1])), float(p[2]))
            for p in nose_edge_pts
        ]
        if len(nose_rz) >= 3:
            rz_arr = np.asarray(nose_rz, dtype=np.float64)
            r_vals = rz_arr[:, 0]
            z_vals = rz_arr[:, 1]
            rho_nom = np.hypot(np.maximum(0.0, r_vals - r_flat), z_vals - z_center)
            max_profile_dev_mm = float(np.max(np.abs(rho_nom - r_nose_nom)))

            if nose_kind == "ball_nose":
                z_grid = np.linspace(
                    z_center - 0.35 * r_nose_nom,
                    z_center + 0.35 * r_nose_nom,
                    141,
                    dtype=np.float64,
                )
                dists = np.hypot(r_vals[None, :], z_vals[None, :] - z_grid[:, None])
                means = np.mean(dists, axis=1)
                errs = np.sum((dists - means[:, None]) ** 2, axis=1)
                best_k = int(np.argmin(errs))
                z_c_best = float(z_grid[best_k])
                z_fine = np.linspace(z_c_best - 0.02 * r_nose_nom, z_c_best + 0.02 * r_nose_nom, 41)
                d_fine = np.hypot(r_vals[None, :], z_vals[None, :] - z_fine[:, None])
                m_fine = np.mean(d_fine, axis=1)
                e_fine = np.sum((d_fine - m_fine[:, None]) ** 2, axis=1)
                idx_f = int(np.argmin(e_fine))
                measured_nose_r = float(m_fine[idx_f])
                form_err_mm = float(np.max(np.abs(d_fine[idx_f] - measured_nose_r)))
            else:
                r_cyl_meas = (
                    max(math.hypot(float(p[0]), float(p[1])) for p in cyl_edge_pts)
                    if cyl_edge_pts
                    else r_tool
                )
                r_cyl_ref = max(r_cyl_meas, float(np.max(r_vals)))
                if abs(r_tool - r_cyl_ref) <= max(
                    0.03, r_tool * (1.0 - math.cos(math.pi / 64.0)) + 0.018
                ):
                    r_cyl_ref = r_tool
                r_cand = np.linspace(
                    max(0.15, 0.65 * r_nose_nom),
                    min(r_cyl_ref, 1.35 * r_nose_nom),
                    81,
                    dtype=np.float64,
                )
                z_cand = np.linspace(
                    z_center - 0.30 * r_nose_nom,
                    z_center + 0.30 * r_nose_nom,
                    81,
                    dtype=np.float64,
                )
                best_obj = 1e18
                measured_nose_r = r_nose_nom
                form_err_mm = max_profile_dev_mm
                for rc_try in r_cand:
                    r_off_base = max(0.0, r_cyl_ref - float(rc_try))
                    for dr_off in (-0.015, 0.0, 0.015):
                        r_off = max(0.0, r_off_base + dr_off)
                        dr = np.maximum(0.0, r_vals - r_off)[None, :]
                        dz = z_vals[None, :] - z_cand[:, None]
                        d_mat = np.hypot(dr, dz)
                        res_mat = np.sum((d_mat - float(rc_try)) ** 2, axis=1)
                        j_min = int(np.argmin(res_mat))
                        if float(res_mat[j_min]) < best_obj:
                            best_obj = float(res_mat[j_min])
                            measured_nose_r = float(rc_try)
                            form_err_mm = float(np.max(np.abs(d_mat[j_min] - float(rc_try))))
        else:
            measured_nose_r = 0.0
            max_profile_dev_mm = r_nose_nom
            form_err_mm = r_nose_nom

        # 3. Chisel / Center Gouge Inspection near tool apex
        center_gouge_reasons: List[str] = []
        z_tip_nom = stickout_ref
        phi_tip_deg = _expected_phi_deg(z_tip_nom, running_phi_deg)
        if nose_kind == "ball_nose":
            z_peaks_center: List[float] = []
            z_axis_vals: List[float] = []
            r_win = max(0.28, 0.14 * r_nose_nom)
            center_orig = np.array([2.3e-4, -1.7e-4, 0.0], dtype=np.float64)
            for ang_off in (0.0, 90.0):
                ph_m = math.radians(phi_tip_deg + ang_off)
                u_m = np.array([math.cos(ph_m), math.sin(ph_m), 0.0], dtype=np.float64)
                v_m = np.array([0.0, 0.0, 1.0], dtype=np.float64)
                n_m = np.array([math.sin(ph_m), -math.cos(ph_m), 0.0], dtype=np.float64)
                segs_m = _slice_manifold_to_ccw_segments_2d(
                    self._stock,
                    center_orig,
                    n_m,
                    u_m,
                    v_m,
                )
                for (ua, va), (ub, vb) in segs_m:
                    if max(va, vb) < z_center:
                        continue
                    if abs(ua) <= r_win and va >= z_center:
                        z_peaks_center.append(va)
                    if abs(ub) <= r_win and vb >= z_center:
                        z_peaks_center.append(vb)
                    if (ua <= 0.0 <= ub or ub <= 0.0 <= ua) and abs(ub - ua) > 1e-9:
                        t0 = (0.0 - ua) / (ub - ua)
                        if 0.0 <= t0 <= 1.0:
                            z_int = va + t0 * (vb - va)
                            if z_int >= z_center:
                                z_axis_vals.append(z_int)

            if not z_peaks_center:
                center_gouge_reasons.append(
                    "chisel_center_missing: no stock material found near ball center apex"
                )
            else:
                z_peak_c = max(z_peaks_center)
                if (z_tip_nom - z_peak_c) > max_center_gouge_mm:
                    center_gouge_reasons.append(
                        f"chisel_center_apex_gouged: peak_z={z_peak_c:.4f} mm < "
                        f"nominal_tip={z_tip_nom:.4f} mm - tol={max_center_gouge_mm:.4f} mm"
                    )
                elif not z_axis_vals or (z_tip_nom - max(z_axis_vals)) > max(
                    max_center_gouge_mm, 0.26
                ):
                    z_ax_max = max(z_axis_vals) if z_axis_vals else 0.0
                    center_gouge_reasons.append(
                        f"centerline_chisel_scooped: z_axis={z_ax_max:.4f} mm < "
                        f"nominal_tip={z_tip_nom:.4f} mm"
                    )
        else:
            ph_m = math.radians(phi_tip_deg)
            u_m = np.array([math.cos(ph_m), math.sin(ph_m), 0.0], dtype=np.float64)
            v_m = np.array([0.0, 0.0, 1.0], dtype=np.float64)
            n_m = np.array([math.sin(ph_m), -math.cos(ph_m), 0.0], dtype=np.float64)
            segs_m = _slice_manifold_to_ccw_segments_2d(
                self._stock,
                np.zeros(3, dtype=np.float64),
                n_m,
                u_m,
                v_m,
            )
            flat_z_vals: List[float] = []
            r_lo_f = 0.25 * r_flat
            r_hi_f = 0.92 * r_flat
            for (ua, va), (ub, vb) in segs_m:
                if r_lo_f <= ua <= r_hi_f:
                    flat_z_vals.append(va)
                if r_lo_f <= ub <= r_hi_f:
                    flat_z_vals.append(vb)
            if flat_z_vals and (z_tip_nom - max(flat_z_vals)) > max_center_gouge_mm:
                center_gouge_reasons.append(
                    f"endface_flat_gouged: max_flat_z={max(flat_z_vals):.4f} mm < "
                    f"nominal_tip={z_tip_nom:.4f} mm - tol={max_center_gouge_mm:.4f} mm"
                )

        # 4. Nose-to-Helix Blend Gouge / Step-Kink Inspection across `z = z_center`
        blend_gouge_reasons: List[str] = []
        blend_pts: List[np.ndarray] = []
        for pt_c in cyl_edge_pts:
            if abs(float(pt_c[2]) - z_center) <= 1.25:
                blend_pts.append(pt_c)
        for pt_n, gam_n in zip(nose_edge_pts, nose_edge_gammas):
            if gam_n >= 72.0:
                blend_pts.append(pt_n)

        if len(blend_pts) >= 2:
            blend_pts.sort(key=lambda p: float(p[2]))
            blend_errs: List[Tuple[float, float]] = []
            for p_b in blend_pts:
                zb = float(p_b[2])
                rb = math.hypot(float(p_b[0]), float(p_b[1]))
                if zb <= z_center:
                    r_id = r_tool
                else:
                    dz_b = min(r_nose_nom, zb - z_center)
                    r_id = r_flat + math.sqrt(max(0.0, r_nose_nom * r_nose_nom - dz_b * dz_b))
                blend_errs.append((zb, rb - r_id))

            for zb, er in blend_errs:
                if abs(zb - z_center) <= max(0.45, 0.22 * r_nose_nom) and er < -max_blend_step_mm:
                    blend_gouge_reasons.append(
                        f"blend_notch_gouge_at_equator: dr={er:.4f} mm < -{max_blend_step_mm:.4f} mm at z={zb:.3f} mm"
                    )
                    break

            for idx_b in range(len(blend_errs) - 1):
                z0_b, e0_b = blend_errs[idx_b]
                z1_b, e1_b = blend_errs[idx_b + 1]
                if abs(e1_b - e0_b) > max_blend_step_mm:
                    blend_gouge_reasons.append(
                        f"blend_step_discontinuity: |de_r|={abs(e1_b - e0_b):.4f} mm > "
                        f"{max_blend_step_mm:.4f} mm between z={z0_b:.3f}..{z1_b:.3f} mm"
                    )
                    break

        if cyl_edge_pts and nose_edge_pts and helix_deg_opt is not None:
            p_below = cyl_edge_pts[-1]
            p_above = nose_edge_pts[0]
            dz_ba = float(p_above[2]) - float(p_below[2])
            if 0.02 <= abs(dz_ba) <= 1.2:
                ph_below = math.degrees(math.atan2(float(p_below[1]), float(p_below[0])))
                ph_above = math.degrees(math.atan2(float(p_above[1]), float(p_above[0])))
                dphi_exp = -c_joint_sign * (
                    360.0 * dz_ba * math.tan(math.radians(helix_deg_opt)) / (math.pi * nominal_d)
                )
                dphi_meas = ((ph_above - ph_below + 180.0) % 360.0) - 180.0
                arc_step = r_tool * math.radians(abs(dphi_meas - dphi_exp))
                if arc_step > max(0.11, 1.6 * max_blend_step_mm):
                    blend_gouge_reasons.append(
                        f"blend_azimuth_tangent_kink: circumferential_step={arc_step:.4f} mm "
                        f"across z={float(p_below[2]):.3f}..{float(p_above[2]):.3f} mm"
                    )

        # 5. Normal-Plane Flank Metrology at `gamma_slice_deg` (default 45.0 deg)
        z_slice_nom = z_center + r_nose_nom * math.cos(math.radians(gamma_slice_deg))
        phi_slice_deg = _expected_phi_deg(z_slice_nom, flute_ref_deg)
        origin, normal, u_axis, v_axis, cw_loop, idx_apex = _slice_normal_station(
            gamma_slice_deg, phi_slice_deg
        )
        slice_plane_dto = {
            "origin": [round(float(x), 6) for x in origin],
            "normal": [round(float(x), 6) for x in normal],
            "u_axis": [round(float(x), 6) for x in u_axis],
            "v_axis": [round(float(x), 6) for x in v_axis],
        }

        if not cw_loop or idx_apex is None:
            combined_empty = (
                ["empty_ball_normal_cross_section"]
                + center_gouge_reasons
                + blend_gouge_reasons
            )
            return {
                "slice_mode": "ball_meridional",
                "nose_kind": nose_kind,
                "meridian_angle_deg": round(gamma_slice_deg, 4),
                "nominal_nose_radius_mm": round(r_nose_nom, 5),
                "measured_nose_radius_mm": round(measured_nose_r, 5),
                "nose_profile_max_dev_mm": round(max_profile_dev_mm, 5),
                "nose_form_error_mm": round(form_err_mm, 5),
                "ball_primary_clearance_deg": None,
                "ball_secondary_clearance_deg": None,
                "ball_land_width_mm": 0.0,
                "primary_clearance_deg": None,
                "secondary_clearance_deg": None,
                "land_width_mm": 0.0,
                "center_gouge_detected": len(center_gouge_reasons) > 0,
                "center_gouge_reasons": center_gouge_reasons,
                "blend_gouge_detected": len(blend_gouge_reasons) > 0,
                "blend_gouge_reasons": blend_gouge_reasons,
                "undercut_detected": True,
                "undercut_reasons": combined_empty,
                "cutting_edge_3d": cutting_edge_3d,
                "meridional_profile_2d": meridional_profile_2d,
                "removed_volume_mm3": round(float(self._removed_volume_mm3), 6),
                "remaining_volume_mm3": round(float(self._remaining_volume_mm3), 6),
                "is_unmodified_blank": bool(self._removed_volume_mm3 <= self.volume_eps_mm3),
                "slice_plane": slice_plane_dto,
                "profile_2d": [],
                "facets": [],
            }

        n_pts = len(cw_loop)
        u_apex, v_apex = cw_loop[idx_apex]
        p_apex_3d = origin + u_apex * u_axis + v_apex * v_axis
        r_apex_xy = math.hypot(float(p_apex_3d[0]), float(p_apex_3d[1]))
        rho_apex = math.hypot(max(0.0, r_apex_xy - r_flat), float(p_apex_3d[2]) - z_center)
        r_rot_local = max(0.30, r_apex_xy)
        sagitta_96 = max(r_nose_nom, r_rot_local) * (1.0 - math.cos(math.pi / 64.0))

        psi_apex = math.degrees(math.atan2(u_apex, max(0.25, v_apex)))
        max_flank_psi_deg = min(75.0, 0.72 * pitch_span_deg)
        flank_chain: List[Tuple[float, float]] = [(u_apex, v_apex)]
        curr_idx = idx_apex
        min_seen_rho = rho_apex

        for _ in range(n_pts - 1):
            nxt_idx = (curr_idx + 1) % n_pts
            u_n, v_n = cw_loop[nxt_idx]
            psi_z_n = math.degrees(math.atan2(u_n - u_apex, r_rot_local))
            psi_v_n = math.degrees(math.atan2(u_n, max(0.20, abs(v_n))))
            if psi_v_n < min(-2.5, psi_apex - 1.5) or psi_z_n > max_flank_psi_deg:
                break

            p_n_3d = origin + u_n * u_axis + v_n * v_axis
            r_n_xy = math.hypot(float(p_n_3d[0]), float(p_n_3d[1]))
            rho_n = math.hypot(max(0.0, r_n_xy - r_flat), float(p_n_3d[2]) - z_center)

            u_p, v_p = flank_chain[-1]
            p_p_3d = origin + u_p * u_axis + v_p * v_axis
            r_p_xy = math.hypot(float(p_p_3d[0]), float(p_p_3d[1]))
            rho_p = math.hypot(max(0.0, r_p_xy - r_flat), float(p_p_3d[2]) - z_center)

            if (
                (u_p - u_apex) > max(0.30, min_land_width_mm)
                and min_seen_rho < rho_apex - max(0.025, 3.0 * sagitta_96)
                and rho_p >= rho_apex - 2.5 * sagitta_96
                and rho_n >= rho_apex - 2.5 * sagitta_96
            ):
                break
            if (
                (u_n - u_apex) > max(0.95, 2.1 * min_land_width_mm)
                and min_seen_rho < rho_apex - max(0.06, 0.025 * r_nose_nom)
                and rho_n > min_seen_rho + 0.015
            ):
                break

            flank_chain.append((u_n, v_n))
            min_seen_rho = min(min_seen_rho, rho_n)
            curr_idx = nxt_idx

        if query.get("u_max") is not None:
            flank_chain = _clip_polyline_u_max(flank_chain, u_apex + float(query["u_max"]))

        # Collapse sub-2um Boolean triangle-intersection jitter before checking overhang/step defects
        deslivered_chain: List[Tuple[float, float]] = []
        for pt_uv in flank_chain:
            if not deslivered_chain or math.hypot(
                pt_uv[0] - deslivered_chain[-1][0],
                pt_uv[1] - deslivered_chain[-1][1],
            ) > 2e-3:
                deslivered_chain.append(pt_uv)
        if flank_chain and deslivered_chain[-1] != flank_chain[-1]:
            if math.hypot(
                flank_chain[-1][0] - deslivered_chain[-1][0],
                flank_chain[-1][1] - deslivered_chain[-1][1],
            ) > 5e-4:
                deslivered_chain.append(flank_chain[-1])

        undercut_reasons: List[str] = []
        for i in range(len(deslivered_chain) - 1):
            u0, v0 = deslivered_chain[i]
            u1, v1 = deslivered_chain[i + 1]
            du = u1 - u0
            dv = v1 - v0
            if du < -1.5e-3:
                undercut_reasons.append(
                    f"reentrant_overhang_undercut: du={du:.4f} mm < -1.5e-3 mm at u={u0:.3f} mm"
                )
                break

        for i in range(len(deslivered_chain) - 1):
            u0, v0 = deslivered_chain[i]
            u1, v1 = deslivered_chain[i + 1]
            du = u1 - u0
            dv = v1 - v0
            if -1.5e-3 <= du <= 1e-2 and dv > 1e-2:
                undercut_reasons.append(
                    f"heel_step_up_undercut: dv=+{dv:.4f} mm at u={u0:.3f} mm"
                )
                break

        heel_drag_tol_mm = max(6e-3, 2.0 * sagitta_96)
        for u_pt, v_pt in flank_chain[1:]:
            if (u_pt - u_apex) > 0.025:
                p_pt_3d = origin + u_pt * u_axis + v_pt * v_axis
                r_pt_xy = math.hypot(float(p_pt_3d[0]), float(p_pt_3d[1]))
                rho_pt = math.hypot(
                    max(0.0, r_pt_xy - r_flat),
                    float(p_pt_3d[2]) - z_center,
                )
                if rho_pt > rho_apex + heel_drag_tol_mm:
                    undercut_reasons.append(
                        f"ball_heel_drag_exceeds_swept_envelope: rho={rho_pt:.4f} mm > "
                        f"rho_apex={rho_apex:.4f} mm at u={u_pt:.3f} mm"
                    )
                    break

        raw_facets = _extract_facets_from_upper_chain(
            flank_chain,
            merge_angle_tol_deg=3.8,
            merge_dist_tol_mm=0.028,
        )
        for rf in raw_facets:
            du_f = float(rf["p_end"][0]) - float(rf["p_start"][0])
            dv_f = float(rf["p_end"][1]) - float(rf["p_start"][1])
            if du_f > 1e-6:
                rf["angle_deg"] = round(math.degrees(math.atan2(-dv_f, du_f)), 4)

        if (
            len(raw_facets) >= 2
            and float(raw_facets[0]["width_mm"]) < min(0.12, 0.55 * max(0.15, min_land_width_mm))
            and abs(float(raw_facets[0]["angle_deg"])) < 3.5
            and float(raw_facets[1]["angle_deg"]) >= 4.0
            and float(raw_facets[1]["width_mm"]) >= min_land_width_mm
        ):
            raw_facets = raw_facets[1:]
            for idx_rf, rf in enumerate(raw_facets):
                rf["kind"] = (
                    "primary" if idx_rf == 0 else ("secondary" if idx_rf == 1 else "other")
                )

        for idx_m in (0, 1):
            for _ in range(2):
                if len(raw_facets) < idx_m + 2:
                    break
                wa_f = float(raw_facets[idx_m]["width_mm"])
                wb_f = float(raw_facets[idx_m + 1]["width_mm"])
                aa_f = float(raw_facets[idx_m]["angle_deg"])
                ab_f = float(raw_facets[idx_m + 1]["angle_deg"])
                width_ok = (
                    (wa_f + wb_f) >= min_land_width_mm and (wa_f + wb_f) <= 2.8
                    if idx_m == 0
                    else (min(wa_f, wb_f) <= 0.55 and (wa_f + wb_f) <= 2.8)
                )
                if not (
                    aa_f >= 3.5
                    and ab_f >= 3.5
                    and abs(aa_f - ab_f) <= 4.8
                    and width_ok
                ):
                    break
                pa_u, pa_v = (
                    float(raw_facets[idx_m]["p_start"][0]),
                    float(raw_facets[idx_m]["p_start"][1]),
                )
                pm_u, pm_v = (
                    float(raw_facets[idx_m]["p_end"][0]),
                    float(raw_facets[idx_m]["p_end"][1]),
                )
                pb_u, pb_v = (
                    float(raw_facets[idx_m + 1]["p_end"][0]),
                    float(raw_facets[idx_m + 1]["p_end"][1]),
                )
                sp_u = pb_u - pa_u
                sp_v = pb_v - pa_v
                sp_len = math.hypot(sp_u, sp_v)
                sag_join = (
                    abs((pm_u - pa_u) * sp_v - (pm_v - pa_v) * sp_u) / sp_len
                    if sp_len > 1e-9
                    else 1.0
                )
                max_sag = 0.025 if idx_m == 0 else 0.022
                if sag_join > max_sag or sp_u <= 1e-6:
                    break
                merged_fm = {
                    "kind": "primary" if idx_m == 0 else "secondary",
                    "angle_deg": round(math.degrees(math.atan2(-sp_v, sp_u)), 4),
                    "width_mm": round(sp_u, 5),
                    "p_start": raw_facets[idx_m]["p_start"],
                    "p_end": raw_facets[idx_m + 1]["p_end"],
                }
                raw_facets = [
                    *raw_facets[:idx_m],
                    merged_fm,
                    *raw_facets[idx_m + 2 :],
                ]
                for idx_rf, rf in enumerate(raw_facets):
                    rf["kind"] = (
                        "primary" if idx_rf == 0 else ("secondary" if idx_rf == 1 else "other")
                    )

        profile_2d = _simplify_collinear_profile(flank_chain, tol_mm=1e-4)
        primary_deg: Optional[float] = None
        secondary_deg: Optional[float] = None
        land_width_mm: float = 0.0

        if not raw_facets:
            undercut_reasons.append("no_valid_ball_clearance_facets")
        else:
            primary_deg = float(raw_facets[0]["angle_deg"])
            land_width_mm = float(raw_facets[0]["width_mm"])
            if len(raw_facets) >= 2:
                secondary_deg = float(raw_facets[1]["angle_deg"])

            if primary_deg <= 1e-4:
                undercut_reasons.append(
                    f"negative_or_zero_ball_primary_clearance: {primary_deg:.2f} deg <= 0.00 deg (heel drag)"
                )
            for facet in raw_facets[1:]:
                f_ang = float(facet["angle_deg"])
                if f_ang <= 1e-4:
                    undercut_reasons.append(
                        f"negative_or_zero_ball_trailing_clearance ({facet['kind']}): {f_ang:.2f} deg <= 0.00 deg"
                    )
                    break

            if land_width_mm < min_land_width_mm:
                undercut_reasons.append(
                    f"ball_primary_land_too_narrow: {land_width_mm:.3f} mm < min_land_width_mm ({min_land_width_mm:.3f} mm)"
                )

        combined_reasons = list(undercut_reasons)
        for extra_r in (*center_gouge_reasons, *blend_gouge_reasons):
            if extra_r not in combined_reasons:
                combined_reasons.append(extra_r)

        return {
            "slice_mode": "ball_meridional",
            "nose_kind": nose_kind,
            "meridian_angle_deg": round(gamma_slice_deg, 4),
            "nominal_nose_radius_mm": round(r_nose_nom, 5),
            "measured_nose_radius_mm": round(measured_nose_r, 5),
            "nose_profile_max_dev_mm": round(max_profile_dev_mm, 5),
            "nose_form_error_mm": round(form_err_mm, 5),
            "ball_primary_clearance_deg": primary_deg,
            "ball_secondary_clearance_deg": secondary_deg,
            "ball_land_width_mm": round(float(land_width_mm), 5),
            "primary_clearance_deg": primary_deg,
            "secondary_clearance_deg": secondary_deg,
            "land_width_mm": round(float(land_width_mm), 5),
            "center_gouge_detected": len(center_gouge_reasons) > 0,
            "center_gouge_reasons": center_gouge_reasons,
            "blend_gouge_detected": len(blend_gouge_reasons) > 0,
            "blend_gouge_reasons": blend_gouge_reasons,
            "undercut_detected": len(combined_reasons) > 0,
            "undercut_reasons": combined_reasons,
            "cutting_edge_3d": cutting_edge_3d,
            "meridional_profile_2d": meridional_profile_2d,
            "removed_volume_mm3": round(float(self._removed_volume_mm3), 6),
            "remaining_volume_mm3": round(float(self._remaining_volume_mm3), 6),
            "is_unmodified_blank": bool(self._removed_volume_mm3 <= self.volume_eps_mm3),
            "slice_plane": slice_plane_dto,
            "profile_2d": profile_2d,
            "facets": raw_facets,
        }

    def inspect_result(self, query: Mapping[str, Any]) -> Dict[str, Any]:
        """Compute exact 2D planar cross-section and end-face, radial OD, or ball-nose metrology."""
        self._materialize_stock()
        if self._stock is None:
            raise RuntimeError("Workpiece stock has not been initialized")

        slice_mode_raw = str(query.get("slice_mode") or "").strip().lower()
        if slice_mode_raw == "ball_meridional":
            return self.inspect_ball_nose_metrology(query)
        if slice_mode_raw == "flute_gullet":
            return self.inspect_radial_cross_section({**query, "slice_mode": "flute_gullet"})
        if slice_mode_raw == "radial_od" or (
            query.get("z_slice_mm") is not None
            and query.get("plane_origin") is None
            and slice_mode_raw in ("", "radial_od")
        ):
            return self.inspect_radial_cross_section(query)

        origin, normal, u_axis, v_axis = self._resolve_slice_frame(query)
        min_land_width_mm = float(query.get("min_land_width_mm", 0.3))
        max_apex_drop_mm = float(query.get("max_apex_drop_mm", 0.25))
        u_min_explicit = query.get("u_min")
        u_min = float(u_min_explicit) if u_min_explicit is not None else 0.0

        slice_plane_dto = {
            "origin": [round(float(x), 6) for x in origin],
            "normal": [round(float(x), 6) for x in normal],
            "u_axis": [round(float(x), 6) for x in u_axis],
            "v_axis": [round(float(x), 6) for x in v_axis],
        }

        segs = _slice_manifold_to_ccw_segments_2d(
            self._stock, origin, normal, u_axis, v_axis
        )
        loops = _chain_directed_segments(segs)

        if not loops:
            return {
                "primary_clearance_deg": None,
                "secondary_clearance_deg": None,
                "land_width_mm": 0.0,
                "undercut_detected": True,
                "undercut_reasons": ["empty_cross_section"],
                "removed_volume_mm3": round(float(self._removed_volume_mm3), 6),
                "remaining_volume_mm3": round(float(self._remaining_volume_mm3), 6),
                "slice_plane": slice_plane_dto,
                "profile_2d": [],
                "facets": [],
            }

        # Pick the tip end-face cross-section loop (when deep helical flutes from solid sever the
        # r_slice secant plane between the lower shank and upper tip tooth, select the loop with
        # highest upper surface right on the active primary-land window u >= max(u_min, 0.0)!)
        if len(loops) == 1:
            main_loop = loops[0]
        else:
            u0_band = max(u_min, 0.0)
            u_band_lo = u0_band + 0.01
            u_band_hi = u0_band + max(0.45, min_land_width_mm)
            scored_loops: List[Tuple[float, float, List[Tuple[float, float]]]] = []
            for lp in loops:
                v_band = _loop_max_v_in_u_band(lp, u_band_lo, u_band_hi)
                if v_band is not None:
                    scored_loops.append((v_band, abs(_polygon_signed_area_2d(lp)), lp))
            if scored_loops:
                best_v_band = max(item[0] for item in scored_loops)
                top_band_loops = [
                    item for item in scored_loops if item[0] >= best_v_band - 0.25
                ]
                main_loop = max(top_band_loops, key=lambda item: item[1])[2]
            else:
                main_loop = max(loops, key=lambda lp: abs(_polygon_signed_area_2d(lp)))
        if _polygon_signed_area_2d(main_loop) > 0.0:
            cw_loop = list(reversed(main_loop))
        else:
            cw_loop = list(main_loop)

        raw_upper = _extract_cw_upper_chain(cw_loop)
        clipped_upper = _clip_polyline_u_min(raw_upper, u_min)
        if len(clipped_upper) < 2 and u_min_explicit is None:
            clipped_upper = raw_upper
        u_max_explicit = query.get("u_max")
        if u_max_explicit is not None:
            clipped_upper = _clip_polyline_u_max(clipped_upper, float(u_max_explicit))

        undercut_reasons: List[str] = []

        if int(query.get("trailing_sign", 1)) < 0:
            # Collapse sub-2um Boolean triangle-intersection duplicate vertices before overhang check
            deslivered_upper: List[Tuple[float, float]] = []
            for pt_uv in clipped_upper:
                if not deslivered_upper or math.hypot(
                    pt_uv[0] - deslivered_upper[-1][0],
                    pt_uv[1] - deslivered_upper[-1][1],
                ) > 2e-3:
                    deslivered_upper.append(pt_uv)

            # 1. Re-entrant geometric overhang & heel step-up checks on deslivered upper boundary
            for i in range(len(deslivered_upper) - 1):
                u0, v0 = deslivered_upper[i]
                u1, v1 = deslivered_upper[i + 1]
                du = u1 - u0
                dv = v1 - v0
                if du < -4e-3:
                    undercut_reasons.append(
                        f"reentrant_overhang_undercut: du={du:.4f} mm < -4.0e-3 mm at u={u0:.3f} mm"
                    )
                    break

            for i in range(len(deslivered_upper) - 1):
                u0, v0 = deslivered_upper[i]
                u1, v1 = deslivered_upper[i + 1]
                du = u1 - u0
                dv = v1 - v0
                if -1e-4 <= du <= 1e-2 and dv > 1e-2:
                    undercut_reasons.append(
                        f"heel_step_up_undercut: dv=+{dv:.4f} mm at u={u0:.3f} mm"
                    )
                    break
        else:
            # 1. Re-entrant geometric overhang & heel step-up checks on unsimplified upper boundary
            for i in range(len(clipped_upper) - 1):
                u0, v0 = clipped_upper[i]
                u1, v1 = clipped_upper[i + 1]
                du = u1 - u0
                dv = v1 - v0
                if du < -1e-4:
                    undercut_reasons.append(
                        f"reentrant_overhang_undercut: du={du:.4f} mm < -1e-4 mm at u={u0:.3f} mm"
                    )
                    break

            for i in range(len(clipped_upper) - 1):
                u0, v0 = clipped_upper[i]
                u1, v1 = clipped_upper[i + 1]
                du = u1 - u0
                dv = v1 - v0
                if -1e-4 <= du <= 1e-2 and dv > 1e-2:
                    undercut_reasons.append(
                        f"heel_step_up_undercut: dv=+{dv:.4f} mm at u={u0:.3f} mm"
                    )
                    break

        # 2. Extract contiguous planar relief facets
        facets = _extract_facets_from_upper_chain(clipped_upper)
        profile_2d = _simplify_collinear_profile(clipped_upper, tol_mm=1e-4)

        primary_deg: Optional[float] = None
        secondary_deg: Optional[float] = None
        land_width_mm: float = 0.0

        if not facets:
            undercut_reasons.append("no_valid_clearance_facets")
        else:
            primary_deg = float(facets[0]["angle_deg"])
            land_width_mm = float(facets[0]["width_mm"])
            if len(facets) >= 2:
                secondary_deg = float(facets[1]["angle_deg"])

            # 3. Heel drag (negative or zero primary/trailing clearance)
            if primary_deg <= 1e-4:
                undercut_reasons.append(
                    f"negative_or_zero_primary_clearance: {primary_deg:.2f} deg <= 0.00 deg (heel drag)"
                )
            for facet in facets[1:]:
                f_ang = float(facet["angle_deg"])
                if f_ang <= 1e-4:
                    undercut_reasons.append(
                        f"negative_or_zero_trailing_clearance ({facet['kind']}): {f_ang:.2f} deg <= 0.00 deg"
                    )
                    break

            # 4. Wiped-out / narrow primary land
            if land_width_mm < min_land_width_mm:
                undercut_reasons.append(
                    f"primary_land_too_narrow: {land_width_mm:.3f} mm < min_land_width_mm ({min_land_width_mm:.3f} mm)"
                )

            # 5. Excessive axial apex drop (secondary gouging cutting edge)
            if abs(float(v_axis[2])) > 0.99 and profile_2d:
                ref_tip_z = float(query.get("reference_tip_z_mm", self._initial_z_max))
                apex_v = float(profile_2d[0][1])
                apex_drop = ref_tip_z - apex_v
                if apex_drop > max_apex_drop_mm:
                    undercut_reasons.append(
                        f"excessive_apex_drop: {apex_drop:.3f} mm > max_apex_drop_mm ({max_apex_drop_mm:.3f} mm)"
                    )

        return {
            "primary_clearance_deg": primary_deg,
            "secondary_clearance_deg": secondary_deg,
            "land_width_mm": round(float(land_width_mm), 5),
            "undercut_detected": len(undercut_reasons) > 0,
            "undercut_reasons": undercut_reasons,
            "removed_volume_mm3": round(float(self._removed_volume_mm3), 6),
            "remaining_volume_mm3": round(float(self._remaining_volume_mm3), 6),
            "is_unmodified_blank": bool(self._removed_volume_mm3 <= self.volume_eps_mm3),
            "slice_plane": slice_plane_dto,
            "profile_2d": profile_2d,
            "facets": facets,
        }
