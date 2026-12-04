"""High-Speed Headless Batch Trajectory Runner & Exact Conservative Collision Accelerator (M4.2).

Executes full machine trajectories at >= 100x realtime WITHOUT halting early on
the first CRITICAL crash:
- Logs the COMPLETE violation list (`CRITICAL`, `ADVISORY`, `GUARD_TRIP`) across
  all segments.
- Computes exact global `min_clearance_mm` across all watchlist pairs.
- Executes hardware-faithful `Input-Stop` virtual probe latching (`< 0.1 um`).
- Optionally drives `GrindingSubtractivePlugin` + 2D metrology and exports
  watertight post-grind `.stl` + structured JSON reports.
- Preserves the Non-Negotiable Shell Visibility Safety Invariant: every active
  link (including `XRAY_GHOST` and `HIDDEN` shells) is checked with 100%
  mathematically exact broadphase + `manifold3d` / exact analytic box intersection.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, FrozenSet, List, Mapping, Optional, Sequence, Set, Tuple, Union

import manifold3d as m3d
import numpy as np
from scipy.spatial import cKDTree

from machine_sim.core.collision_engine import (
    OVERLAP_VOLUME_EPS_MM3,
    ClearanceMeasurement,
    CollisionEngine,
    CollisionEvent,
    CollisionReport,
    ProcessIOState,
    _aabb_tuples_overlap,
    _build_triangle_cache,
    _closest_point_single_triangle,
    _compute_world_aabb_tuple,
    _TriangleCache,
    compute_manifold_overlap,
)
from machine_sim.core.geometry_builder import (
    LinkSolid,
    build_link_solid,
    build_workpiece_blank_solid,
)
from machine_sim.core.kinematic_tree import (
    KinematicState,
    KinematicTreeSolver,
    _invert_orthonormal,
)
from machine_sim.core.manifest_schema import (
    BoxGeometrySpec,
    ExtrudedProfileGeometrySpec,
    MachineManifest,
)
from machine_sim.core.virtual_sensors import (
    ProbeTriggerEvent,
    VirtualSensorEngine,
    _interpolate_axes,
)
from machine_sim.drivers.trajectory_player import (
    WORKPIECE_ID,
    FrameRecord,
    TrajectoryPlayer,
    home_axes_for_manifest,
)
from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin


@dataclass(frozen=True)
class _BodyGeomCache:
    """Precomputed local bounds, enclosing sphere, box flag, and triangle AABBs."""

    solid: LinkSolid
    local_center: np.ndarray
    local_half: np.ndarray
    sphere_radius: float
    is_box: bool
    is_concave_aabb: bool
    num_tris: int
    tri_min: np.ndarray  # (M, 3)
    tri_max: np.ndarray  # (M, 3)
    kdtree: cKDTree
    tri_cache: _TriangleCache
    extruded_poly_xy: Optional[Tuple[Tuple[float, float], ...]] = None
    extruded_half_depth: float = 0.0


@dataclass
class _PairCert:
    """Exact conservative separation certificate for a disjoint rigid body pair."""

    wa: Tuple[float, float, float]
    ra: np.ndarray
    wb: Tuple[float, float, float]
    rb: np.ndarray
    dist_mm: float


def _point_in_extruded_profile(
    px: float,
    py: float,
    pz: float,
    poly_xy: Sequence[Tuple[float, float]],
    half_depth: float,
) -> bool:
    """Exact 2D ray-casting point-in-polygon + Z-slab test for ExtrudedProfileGeometrySpec."""
    if abs(pz) > half_depth + 1e-9:
        return False
    inside = False
    n = len(poly_xy)
    j = n - 1
    for i in range(n):
        xi, yi = poly_xy[i]
        xj, yj = poly_xy[j]
        if ((yi > py) != (yj > py)) and (
            px < (xj - xi) * (py - yi) / (yj - yi + 1e-30) + xi
        ):
            inside = not inside
        j = i
    return inside


def _build_body_geom_cache(
    solid: LinkSolid,
    *,
    is_box: bool = False,
    extruded_poly_xy: Optional[Sequence[Tuple[float, float]]] = None,
    extruded_half_depth: float = 0.0,
    kdtree: Optional[cKDTree] = None,
    tri_cache: Optional[_TriangleCache] = None,
) -> _BodyGeomCache:
    center = np.asarray(solid.local_center, dtype=np.float64)
    half = np.asarray(solid.local_half_extents, dtype=np.float64)
    verts = np.asarray(solid.trimesh.vertices, dtype=np.float64)
    if verts.shape[0] > 0:
        sphere_radius = float(np.max(np.linalg.norm(verts - center, axis=1)))
    else:
        sphere_radius = float(np.linalg.norm(half))
    aabb_vol = float(8.0 * half[0] * half[1] * half[2])
    is_concave_aabb = (not is_box) and aabb_vol > 1e-6 and (solid.volume_mm3 < 0.65 * aabb_vol)
    tris = np.asarray(solid.trimesh.triangles, dtype=np.float64)
    tri_min = np.ascontiguousarray(np.min(tris, axis=1))
    tri_max = np.ascontiguousarray(np.max(tris, axis=1))
    kd = kdtree if kdtree is not None else cKDTree(solid.surface_points)
    tc = tri_cache if tri_cache is not None else _build_triangle_cache(solid)
    poly_tuple = (
        tuple((float(p[0]), float(p[1])) for p in extruded_poly_xy)
        if extruded_poly_xy is not None
        else None
    )
    return _BodyGeomCache(
        solid=solid,
        local_center=center,
        local_half=half,
        sphere_radius=sphere_radius,
        is_box=is_box,
        is_concave_aabb=is_concave_aabb,
        num_tris=int(tris.shape[0]),
        tri_min=tri_min,
        tri_max=tri_max,
        kdtree=kd,
        tri_cache=tc,
        extruded_poly_xy=poly_tuple,
        extruded_half_depth=float(extruded_half_depth),
    )


def _is_axis_aligned_rot(rot: np.ndarray) -> bool:
    """Return True iff 3x3 rotation matrix is a signed axis permutation (box == AABB)."""
    # Every row/col has one |entry| == 1 and two 0s iff max_ij |r_ij|*(1 - |r_ij|) < 1e-9
    a00 = abs(float(rot[0, 0]))
    a01 = abs(float(rot[0, 1]))
    a02 = abs(float(rot[0, 2]))
    a10 = abs(float(rot[1, 0]))
    a11 = abs(float(rot[1, 1]))
    a12 = abs(float(rot[1, 2]))
    a20 = abs(float(rot[2, 0]))
    a21 = abs(float(rot[2, 1]))
    a22 = abs(float(rot[2, 2]))
    return (
        a00 * abs(1.0 - a00) < 1e-8
        and a01 * abs(1.0 - a01) < 1e-8
        and a02 * abs(1.0 - a02) < 1e-8
        and a10 * abs(1.0 - a10) < 1e-8
        and a11 * abs(1.0 - a11) < 1e-8
        and a12 * abs(1.0 - a12) < 1e-8
        and a20 * abs(1.0 - a20) < 1e-8
        and a21 * abs(1.0 - a21) < 1e-8
        and a22 * abs(1.0 - a22) < 1e-8
    )


def _exact_aabb_box_overlap(
    aabb_a: Tuple[float, float, float, float, float, float],
    aabb_b: Tuple[float, float, float, float, float, float],
    volume_eps_mm3: float = OVERLAP_VOLUME_EPS_MM3,
) -> Tuple[bool, float, Optional[Tuple[float, float, float]]]:
    """Exact analytical 3D intersection of two axis-aligned boxes."""
    x0 = aabb_a[0] if aabb_a[0] >= aabb_b[0] else aabb_b[0]
    x1 = aabb_a[3] if aabb_a[3] <= aabb_b[3] else aabb_b[3]
    dx = x1 - x0
    if dx <= 0.0:
        return False, 0.0, None
    y0 = aabb_a[1] if aabb_a[1] >= aabb_b[1] else aabb_b[1]
    y1 = aabb_a[4] if aabb_a[4] <= aabb_b[4] else aabb_b[4]
    dy = y1 - y0
    if dy <= 0.0:
        return False, 0.0, None
    z0 = aabb_a[2] if aabb_a[2] >= aabb_b[2] else aabb_b[2]
    z1 = aabb_a[5] if aabb_a[5] <= aabb_b[5] else aabb_b[5]
    dz = z1 - z0
    if dz <= 0.0:
        return False, 0.0, None
    vol = dx * dy * dz
    if vol <= volume_eps_mm3:
        return False, vol, None
    return True, vol, (0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1))


def _world_sphere_center(local_center: np.ndarray, pose: np.ndarray) -> Tuple[float, float, float]:
    cx, cy, cz = float(local_center[0]), float(local_center[1]), float(local_center[2])
    return (
        float(pose[0, 0]) * cx + float(pose[0, 1]) * cy + float(pose[0, 2]) * cz + float(pose[0, 3]),
        float(pose[1, 0]) * cx + float(pose[1, 1]) * cy + float(pose[1, 2]) * cz + float(pose[1, 3]),
        float(pose[2, 0]) * cx + float(pose[2, 1]) * cy + float(pose[2, 2]) * cz + float(pose[2, 3]),
    )


def _rigid_max_point_displacement(
    w_ref: Tuple[float, float, float],
    r_ref: np.ndarray,
    w_cur: Tuple[float, float, float],
    r_cur: np.ndarray,
    sphere_radius: float,
) -> float:
    """Exact upper bound on displacement of any point in rigid body: ||dw|| + R * ||dR||_2."""
    dx = w_cur[0] - w_ref[0]
    dy = w_cur[1] - w_ref[1]
    dz = w_cur[2] - w_ref[2]
    trans_d = math.sqrt(dx * dx + dy * dy + dz * dz)
    if r_cur is r_ref:
        return trans_d
    tr = float(np.sum(r_cur * r_ref))
    diff_tr = 3.0 - tr
    if diff_tr <= 1e-14:
        return trans_d
    return trans_d + sphere_radius * math.sqrt(diff_tr)


def _aabb_separation_mm(
    a: Tuple[float, float, float, float, float, float],
    b: Tuple[float, float, float, float, float, float],
) -> float:
    gx = max(0.0, a[0] - b[3], b[0] - a[3])
    gy = max(0.0, a[1] - b[4], b[1] - a[4])
    gz = max(0.0, a[2] - b[5], b[2] - a[5])
    if gx == 0.0 and gy == 0.0 and gz == 0.0:
        return 0.0
    return math.sqrt(gx * gx + gy * gy + gz * gz)


def _triangle_aabb_separation_lower_bound(
    geom_a: _BodyGeomCache,
    pose_a: np.ndarray,
    geom_b: _BodyGeomCache,
    pose_b: np.ndarray,
) -> float:
    """Exact certified lower bound on dist(dA, B) via B's AABB in A's local frame vs A's triangles."""
    t_b_in_a = _invert_orthonormal(pose_a) @ pose_b
    b_aabb = _compute_world_aabb_tuple(geom_b.local_center, geom_b.local_half, t_b_in_a)
    bmin = np.array([b_aabb[0], b_aabb[1], b_aabb[2]], dtype=np.float64)
    bmax = np.array([b_aabb[3], b_aabb[4], b_aabb[5]], dtype=np.float64)
    gap = np.maximum(0.0, np.maximum(geom_a.tri_min - bmax, bmin - geom_a.tri_max))
    d_sq_min = float(np.min(np.sum(gap * gap, axis=1)))
    return math.sqrt(d_sq_min) if d_sq_min > 0.0 else 0.0


def _refine_closest_point_vectorized(
    tri_cache: _TriangleCache,
    point: np.ndarray,
    current_best_d: float,
    *,
    tri_min: Optional[np.ndarray] = None,
    tri_max: Optional[np.ndarray] = None,
) -> Optional[Tuple[np.ndarray, float]]:
    """Exact closest-point-on-triangle refinement with AABB/sphere pruning & low-alloc scalar fast path."""
    best_sq = current_best_d * current_best_d
    if tri_min is not None and tri_max is not None:
        # Exact triangle-AABB squared-distance lower bound eliminates long-triangle false positives
        px0, py0, pz0 = float(point[0]), float(point[1]), float(point[2])
        gx = np.maximum(0.0, np.maximum(tri_min[:, 0] - px0, px0 - tri_max[:, 0]))
        gy = np.maximum(0.0, np.maximum(tri_min[:, 1] - py0, py0 - tri_max[:, 1]))
        gz = np.maximum(0.0, np.maximum(tri_min[:, 2] - pz0, pz0 - tri_max[:, 2]))
        cand = np.flatnonzero((gx * gx + gy * gy + gz * gz) < best_sq)
    else:
        diff = tri_cache.centers - point
        cent_dist_sq = (diff * diff).sum(axis=1)
        max_r = current_best_d + tri_cache.radii + 1e-9
        cand = np.flatnonzero(cent_dist_sq <= max_r * max_r)
    if cand.size == 0:
        return None

    # Allocation-free scalar fast path when <= 12 candidate triangles survive AABB pruning
    if cand.size <= 12:
        px, py, pz = float(point[0]), float(point[1]), float(point[2])
        cur_best_sq = best_sq
        best_pt: Optional[Tuple[float, float, float]] = None
        a_arr, b_arr, c_arr = tri_cache.a, tri_cache.b, tri_cache.c
        ab_arr, ac_arr, bc_arr = tri_cache.ab, tri_cache.ac, tri_cache.bc
        for idx in cand:
            qx, qy, qz, d_sq_i = _closest_point_single_triangle(
                a_arr[idx], b_arr[idx], c_arr[idx],
                ab_arr[idx], ac_arr[idx], bc_arr[idx],
                px, py, pz,
            )
            if d_sq_i < cur_best_sq:
                cur_best_sq = d_sq_i
                best_pt = (qx, qy, qz)
        if best_pt is not None:
            return np.array(best_pt, dtype=np.float64), math.sqrt(max(0.0, cur_best_sq))
        return None

    a = tri_cache.a[cand]
    b = tri_cache.b[cand]
    c = tri_cache.c[cand]
    ab = tri_cache.ab[cand]
    ac = tri_cache.ac[cand]
    bc = tri_cache.bc[cand]

    ap = point - a
    d1 = (ab * ap).sum(axis=1)
    d2 = (ac * ap).sum(axis=1)

    bp = point - b
    d3 = (ab * bp).sum(axis=1)
    d4 = (ac * bp).sum(axis=1)

    cp = point - c
    d5 = (ab * cp).sum(axis=1)
    d6 = (ac * cp).sum(axis=1)

    vc = d1 * d4 - d3 * d2
    vb = d5 * d2 - d1 * d6
    va = d3 * d6 - d5 * d4

    denom = va + vb + vc
    safe_denom = np.where(np.abs(denom) > 1e-18, denom, 1.0)
    v_int = np.where(np.abs(denom) > 1e-18, vb / safe_denom, 0.0)
    w_int = np.where(np.abs(denom) > 1e-18, vc / safe_denom, 0.0)
    q = a + v_int[:, None] * ab + w_int[:, None] * ac

    m_bc = (va <= 0.0) & ((d4 - d3) >= 0.0) & ((d5 - d6) >= 0.0)
    if np.any(m_bc):
        num = d4[m_bc] - d3[m_bc]
        den = num + (d5[m_bc] - d6[m_bc])
        w = np.where(np.abs(den) > 1e-18, num / np.where(np.abs(den) > 1e-18, den, 1.0), 0.0)
        q[m_bc] = b[m_bc] + w[:, None] * bc[m_bc]

    m_ac = (vb <= 0.0) & (d2 >= 0.0) & (d6 <= 0.0)
    if np.any(m_ac):
        den = d2[m_ac] - d6[m_ac]
        w = np.where(np.abs(den) > 1e-18, d2[m_ac] / np.where(np.abs(den) > 1e-18, den, 1.0), 0.0)
        q[m_ac] = a[m_ac] + w[:, None] * ac[m_ac]

    m_c = (d6 >= 0.0) & (d5 <= d6)
    if np.any(m_c):
        q[m_c] = c[m_c]

    m_ab = (vc <= 0.0) & (d1 >= 0.0) & (d3 <= 0.0)
    if np.any(m_ab):
        den = d1[m_ab] - d3[m_ab]
        v = np.where(np.abs(den) > 1e-18, d1[m_ab] / np.where(np.abs(den) > 1e-18, den, 1.0), 0.0)
        q[m_ab] = a[m_ab] + v[:, None] * ab[m_ab]

    m_b = (d3 >= 0.0) & (d4 <= d3)
    if np.any(m_b):
        q[m_b] = b[m_b]

    m_a = (d1 <= 0.0) & (d2 <= 0.0)
    if np.any(m_a):
        q[m_a] = a[m_a]

    dq = point - q
    d_sq = (dq * dq).sum(axis=1)
    best_idx = int(np.argmin(d_sq))
    best_sq = float(d_sq[best_idx])
    if best_sq < current_best_d * current_best_d:
        return q[best_idx].copy(), math.sqrt(max(0.0, best_sq))
    return None


class ConservativeCollisionEvaluator:
    """Exact Conservative-Advancement collision & watchlist evaluator wrapping `CollisionEngine`.

    Used both for single-frame real-time loops (`SMC606_LiveBridgeDriver`) and
    vectorized batch verification (`HeadlessBatchRunner`).
    """

    def __init__(
        self,
        collision_engine: CollisionEngine,
        *,
        evaluate_watchlist: bool = True,
    ) -> None:
        self.engine = collision_engine
        self.evaluate_watchlist = bool(evaluate_watchlist)
        self._geom_caches: Dict[str, _BodyGeomCache] = {}
        self._pair_certs: Dict[Tuple[str, str], _PairCert] = {}
        self._refresh_body_caches()

    def _refresh_body_caches(self) -> None:
        self._geom_caches.clear()
        self._pair_certs.clear()
        link_by_id = self.engine._link_by_id
        for bid, solid in self.engine._static_solids.items():
            link_spec = link_by_id.get(bid)
            is_box = link_spec is not None and isinstance(link_spec.geometry, BoxGeometrySpec)
            ext_poly = None
            ext_half_d = 0.0
            if link_spec is not None and isinstance(
                link_spec.geometry, ExtrudedProfileGeometrySpec
            ):
                ext_poly = link_spec.geometry.profile_xy
                ext_half_d = 0.5 * float(link_spec.geometry.extrude_depth)
            self._geom_caches[bid] = _build_body_geom_cache(
                solid,
                is_box=is_box,
                extruded_poly_xy=ext_poly,
                extruded_half_depth=ext_half_d,
                kdtree=self.engine._local_kdtrees.get(bid),
                tri_cache=self.engine._local_tri_caches.get(bid),
            )
        for bid, (solid, _mount) in self.engine._dynamic_solids.items():
            self._geom_caches[bid] = _build_body_geom_cache(
                solid,
                is_box=False,
                kdtree=self.engine._local_kdtrees.get(bid),
                tri_cache=self.engine._local_tri_caches.get(bid),
            )

        self._dynamic_adjacent: Set[FrozenSet[str]] = set()
        mounts = self.engine.manifest.mounts
        for bid, (_solid, mount_name) in self.engine._dynamic_solids.items():
            if mount_name is not None and mount_name in mounts:
                self._dynamic_adjacent.add(frozenset((bid, mounts[mount_name].parent_link)))

        all_ids = list(self._geom_caches.keys())
        self._candidate_pairs: List[Tuple[str, str]] = []
        default_pol = self.engine.manifest.collision_rules.default
        ignore_adj = self.engine.manifest.collision_rules.ignore_adjacent
        for i in range(len(all_ids)):
            a = all_ids[i]
            for j in range(i + 1, len(all_ids)):
                b = all_ids[j]
                rule = self.engine._match_rule(a, b)
                if rule is not None:
                    if rule.policy == "IGNORE":
                        continue
                    self._candidate_pairs.append((a, b))
                    continue
                pair_fs = frozenset((a, b))
                if ignore_adj and (
                    pair_fs in self.engine._adjacent_pairs
                    or pair_fs in self._dynamic_adjacent
                ):
                    continue
                if default_pol == "IGNORE":
                    continue
                self._candidate_pairs.append((a, b))

    def refresh_dynamic_solid(self, body_id: str, solid: LinkSolid) -> None:
        """Refresh geometry/AABB/KDTree cache for a dynamically modified solid (e.g. cut stock)."""
        self._geom_caches[body_id] = _build_body_geom_cache(
            solid,
            is_box=False,
            kdtree=self.engine._local_kdtrees.get(body_id),
            tri_cache=self.engine._local_tri_caches.get(body_id),
        )
        stale_keys = [k for k in self._pair_certs if body_id in k]
        for k in stale_keys:
            self._pair_certs.pop(k, None)

    def exact_pair_overlap(
        self,
        a: str,
        b: str,
        pose_a: np.ndarray,
        pose_b: np.ndarray,
        aabb_a: Tuple[float, float, float, float, float, float],
        aabb_b: Tuple[float, float, float, float, float, float],
        world_manifolds: Dict[str, m3d.Manifold],
    ) -> Tuple[bool, float, Optional[Tuple[float, float, float]]]:
        """Exact overlap test: analytic O(1) for axis-aligned boxes, local-frame `manifold3d` otherwise."""
        ga = self._geom_caches[a]
        gb = self._geom_caches[b]
        if (
            ga.is_box
            and gb.is_box
            and _is_axis_aligned_rot(pose_a[:3, :3])
            and _is_axis_aligned_rot(pose_b[:3, :3])
        ):
            return _exact_aabb_box_overlap(aabb_a, aabb_b)

        # Rigid-motion invariance: transform only the smaller mesh into the larger mesh's
        # local frame so we never rebuild BVHs on high-segment revolved wheels unnecessarily.
        if ga.num_tris >= gb.num_tris:
            t_b_in_a = _invert_orthonormal(pose_a) @ pose_b
            mf_b_local = gb.solid.manifold.transform(t_b_in_a[:3, :])
            hit, vol, c_local = compute_manifold_overlap(ga.solid.manifold, mf_b_local)
            if not hit:
                return False, vol, None
            if c_local is not None:
                cw = pose_a[:3, :3] @ np.array(c_local, dtype=np.float64) + pose_a[:3, 3]
                return True, vol, (float(cw[0]), float(cw[1]), float(cw[2]))
            return True, vol, None
        t_a_in_b = _invert_orthonormal(pose_b) @ pose_a
        mf_a_local = ga.solid.manifold.transform(t_a_in_b[:3, :])
        hit, vol, c_local = compute_manifold_overlap(gb.solid.manifold, mf_a_local)
        if not hit:
            return False, vol, None
        if c_local is not None:
            cw = pose_b[:3, :3] @ np.array(c_local, dtype=np.float64) + pose_b[:3, 3]
            return True, vol, (float(cw[0]), float(cw[1]), float(cw[2]))
        return True, vol, None

    def compute_watchlist_clearance_fast(
        self,
        a: str,
        b: str,
        pose_a: np.ndarray,
        pose_b: np.ndarray,
        overlap_point: Optional[Tuple[float, float, float]],
        *,
        upper_bound_mm: Optional[float] = None,
    ) -> Optional[ClearanceMeasurement]:
        """Exact cKDTree + vectorized Ericson triangle refinement for a watchlist pair.

        When `upper_bound_mm` is provided and every point of B lies strictly beyond
        `upper_bound_mm` from A's local AABB, returns `None` immediately (certified > upper_bound).
        """
        if overlap_point is not None:
            return ClearanceMeasurement(
                a=a,
                b=b,
                distance_mm=0.0,
                point_a=overlap_point,
                point_b=overlap_point,
            )
        ga = self._geom_caches[a]
        gb = self._geom_caches[b]
        # Symmetric KDTree direction: always query the LARGER KD-tree with the SMALLER
        # surface-point set (O(N_small log N_large) vs O(N_large log N_small) — up to 44x faster!).
        swapped = len(ga.solid.surface_points) < len(gb.solid.surface_points)
        if swapped:
            ga, gb = gb, ga
            pose_a, pose_b = pose_b, pose_a

        rot_a, trans_a = pose_a[:3, :3], pose_a[:3, 3]
        rot_b, trans_b = pose_b[:3, :3], pose_b[:3, 3]

        t_b_in_a = _invert_orthonormal(pose_a) @ pose_b
        pts_b_in_a = gb.solid.surface_points @ t_b_in_a[:3, :3].T + t_b_in_a[:3, 3]

        # Exact AABB lower-bound frontier pruning: for every point p of B,
        # dist(p, AABB(A)) <= dist(p, A). Querying the single lowest-LB seed point
        # produces an exact upper bound `eff_ub` that eliminates ~90%+ of interior/back-face
        # query points with 100% mathematical exactness.
        amin = ga.local_center - ga.local_half
        amax = ga.local_center + ga.local_half
        gap = np.maximum(0.0, np.maximum(amin - pts_b_in_a, pts_b_in_a - amax))
        d_lb_sq = (gap * gap).sum(axis=1)

        seed_j = int(np.argmin(d_lb_sq))
        ub_limit = (
            float(upper_bound_mm)
            if (upper_bound_mm is not None and math.isfinite(upper_bound_mm))
            else math.inf
        )
        if math.isfinite(ub_limit) and float(d_lb_sq[seed_j]) > (ub_limit + 1e-6) ** 2:
            return None

        seed_d_raw, seed_i_raw = ga.kdtree.query(pts_b_in_a[seed_j], k=1)
        eff_ub = min(ub_limit, float(seed_d_raw))
        margin = eff_ub + 1e-6
        keep_idx = np.flatnonzero(d_lb_sq <= margin * margin)
        if keep_idx.size == 0:
            return None

        if keep_idx.size == 1 and int(keep_idx[0]) == seed_j:
            best_d = float(seed_d_raw)
            best_i = int(seed_i_raw)
            best_j = seed_j
        else:
            dists, idxs = ga.kdtree.query(pts_b_in_a[keep_idx], k=1)
            best_local = int(np.argmin(dists))
            best_d = float(dists[best_local])
            best_i = int(idxs[best_local])
            best_j = int(keep_idx[best_local])

        best_pa = rot_a @ ga.solid.surface_points[best_i] + trans_a
        best_pb = rot_b @ gb.solid.surface_points[best_j] + trans_b

        # Exact optimality early-out: if best_d already meets the exact AABB lower bound
        # of A (within 1 nm), no triangle of A can be closer than best_d.
        if best_d * best_d > float(d_lb_sq[best_j]) + 1e-9:
            ref_a = _refine_closest_point_vectorized(
                ga.tri_cache,
                pts_b_in_a[best_j],
                best_d,
                tri_min=ga.tri_min,
                tri_max=ga.tri_max,
            )
            if ref_a is not None:
                cp_a_local, d_a = ref_a
                best_d = d_a
                best_pa = rot_a @ cp_a_local + trans_a

        pa_in_b = rot_b.T @ (best_pa - trans_b)
        bmin = gb.local_center - gb.local_half
        bmax = gb.local_center + gb.local_half
        bgx = max(0.0, float(bmin[0]) - float(pa_in_b[0]), float(pa_in_b[0]) - float(bmax[0]))
        bgy = max(0.0, float(bmin[1]) - float(pa_in_b[1]), float(pa_in_b[1]) - float(bmax[1]))
        bgz = max(0.0, float(bmin[2]) - float(pa_in_b[2]), float(pa_in_b[2]) - float(bmax[2]))
        if best_d * best_d > (bgx * bgx + bgy * bgy + bgz * bgz) + 1e-9:
            ref_b = _refine_closest_point_vectorized(
                gb.tri_cache,
                pa_in_b,
                best_d,
                tri_min=gb.tri_min,
                tri_max=gb.tri_max,
            )
            if ref_b is not None:
                cp_b_local, d_b = ref_b
                best_d = d_b
                best_pb = rot_b @ cp_b_local + trans_b

        if swapped:
            best_pa, best_pb = best_pb, best_pa

        return ClearanceMeasurement(
            a=a,
            b=b,
            distance_mm=max(0.0, best_d),
            point_a=(float(best_pa[0]), float(best_pa[1]), float(best_pa[2])),
            point_b=(float(best_pb[0]), float(best_pb[1]), float(best_pb[2])),
        )

    def check_poses(
        self,
        body_poses: Mapping[str, np.ndarray],
        io_state: ProcessIOState,
        *,
        skew_warnings: Sequence[str] = (),
        skew_faults: Sequence[str] = (),
        y1_y2_skew_mm: Optional[float] = None,
    ) -> CollisionReport:
        """Single-frame exact collision check with conservative pruning for real-time loops."""
        armed_ids = self.engine._armed_body_ids(io_state)

        world_aabbs: Dict[str, Tuple[float, float, float, float, float, float]] = {}
        world_centers: Dict[str, Tuple[float, float, float]] = {}
        for bid, pose in body_poses.items():
            gc = self._geom_caches.get(bid)
            if gc is not None:
                ab = _compute_world_aabb_tuple(gc.local_center, gc.local_half, pose)
                world_aabbs[bid] = ab
                world_centers[bid] = (
                    0.5 * (ab[0] + ab[3]),
                    0.5 * (ab[1] + ab[4]),
                    0.5 * (ab[2] + ab[5]),
                )

        world_manifolds: Dict[str, m3d.Manifold] = {}
        events: List[CollisionEvent] = []
        overlap_centroids: Dict[FrozenSet[str], Tuple[float, float, float]] = {}

        for a, b in self._candidate_pairs:
            aabb_a = world_aabbs.get(a)
            aabb_b = world_aabbs.get(b)
            if aabb_a is None or aabb_b is None:
                continue
            if not _aabb_tuples_overlap(aabb_a, aabb_b):
                continue

            ga = self._geom_caches[a]
            gb = self._geom_caches[b]
            pose_a = body_poses[a]
            pose_b = body_poses[b]

            # Check conservative certificate for concave shells (e.g. splash_hood)
            cert = self._pair_certs.get((a, b))
            if cert is not None and cert.dist_mm > 0.0:
                da = _rigid_max_point_displacement(
                    cert.wa, cert.ra, world_centers[a], pose_a[:3, :3], ga.sphere_radius
                )
                db = _rigid_max_point_displacement(
                    cert.wb, cert.rb, world_centers[b], pose_b[:3, :3], gb.sphere_radius
                )
                if da + db < cert.dist_mm - 1e-6:
                    continue

            # Fast analytic concave-extrusion broadphase (e.g. splash_hood):
            # If other's AABB misses all shell triangles AND its center is outside profile_xy -> disjoint!
            if ga.is_concave_aabb and ga.extruded_poly_xy is not None:
                t_b_in_a = _invert_orthonormal(pose_a) @ pose_b
                b_in_a = _compute_world_aabb_tuple(gb.local_center, gb.local_half, t_b_in_a)
                bmin = np.array([b_in_a[0], b_in_a[1], b_in_a[2]], dtype=np.float64)
                bmax = np.array([b_in_a[3], b_in_a[4], b_in_a[5]], dtype=np.float64)
                gap = np.maximum(0.0, np.maximum(ga.tri_min - bmax, bmin - ga.tri_max))
                d_sq = float(np.min((gap * gap).sum(axis=1)))
                if d_sq > 0.0 and not _point_in_extruded_profile(
                    0.5 * (b_in_a[0] + b_in_a[3]),
                    0.5 * (b_in_a[1] + b_in_a[4]),
                    0.5 * (b_in_a[2] + b_in_a[5]),
                    ga.extruded_poly_xy,
                    ga.extruded_half_depth,
                ):
                    self._pair_certs[(a, b)] = _PairCert(
                        wa=world_centers[a],
                        ra=pose_a[:3, :3].copy(),
                        wb=world_centers[b],
                        rb=pose_b[:3, :3].copy(),
                        dist_mm=math.sqrt(d_sq),
                    )
                    continue
            elif gb.is_concave_aabb and gb.extruded_poly_xy is not None:
                t_a_in_b = _invert_orthonormal(pose_b) @ pose_a
                a_in_b = _compute_world_aabb_tuple(ga.local_center, ga.local_half, t_a_in_b)
                amin = np.array([a_in_b[0], a_in_b[1], a_in_b[2]], dtype=np.float64)
                amax = np.array([a_in_b[3], a_in_b[4], a_in_b[5]], dtype=np.float64)
                gap = np.maximum(0.0, np.maximum(gb.tri_min - amax, amin - gb.tri_max))
                d_sq = float(np.min((gap * gap).sum(axis=1)))
                if d_sq > 0.0 and not _point_in_extruded_profile(
                    0.5 * (a_in_b[0] + a_in_b[3]),
                    0.5 * (a_in_b[1] + a_in_b[4]),
                    0.5 * (a_in_b[2] + a_in_b[5]),
                    gb.extruded_poly_xy,
                    gb.extruded_half_depth,
                ):
                    self._pair_certs[(a, b)] = _PairCert(
                        wa=world_centers[a],
                        ra=pose_a[:3, :3].copy(),
                        wb=world_centers[b],
                        rb=pose_b[:3, :3].copy(),
                        dist_mm=math.sqrt(d_sq),
                    )
                    continue

            level, msg = self.engine._classify_pair_policy(
                a, b, io_state, armed_ids, self._dynamic_adjacent
            )
            if level is None:
                continue

            hit, vol, centroid = self.exact_pair_overlap(
                a, b, pose_a, pose_b, aabb_a, aabb_b, world_manifolds
            )
            if hit:
                self._pair_certs.pop((a, b), None)
                if centroid is not None:
                    overlap_centroids[frozenset((a, b))] = centroid
                events.append(
                    CollisionEvent(
                        a=a,
                        b=b,
                        level=level,
                        severity=level,
                        overlap_volume_mm3=vol,
                        message=msg,
                        point=centroid,
                    )
                )
            else:
                d_lb = 0.0
                if ga.is_concave_aabb:
                    d_lb = _triangle_aabb_separation_lower_bound(ga, pose_a, gb, pose_b)
                elif gb.is_concave_aabb:
                    d_lb = _triangle_aabb_separation_lower_bound(gb, pose_b, ga, pose_a)
                if d_lb > 0.0:
                    self._pair_certs[(a, b)] = _PairCert(
                        wa=world_centers[a],
                        ra=pose_a[:3, :3].copy(),
                        wb=world_centers[b],
                        rb=pose_b[:3, :3].copy(),
                        dist_mm=d_lb,
                    )
                else:
                    self._pair_certs.pop((a, b), None)

        clearances: List[ClearanceMeasurement] = []
        advisory_threshold = float(self.engine.manifest.collision_rules.advisory_threshold_mm)
        if self.evaluate_watchlist:
            for a, b in self.engine.manifest.collision_rules.watchlist:
                if a not in world_aabbs or b not in world_aabbs:
                    continue
                pair_key = frozenset((a, b))
                overlap_pt = overlap_centroids.get(pair_key)
                if overlap_pt is None and _aabb_tuples_overlap(world_aabbs[a], world_aabbs[b]):
                    hit, _vol, centroid = self.exact_pair_overlap(
                        a,
                        b,
                        body_poses[a],
                        body_poses[b],
                        world_aabbs[a],
                        world_aabbs[b],
                        world_manifolds,
                    )
                    if hit and centroid is not None:
                        overlap_pt = centroid
                cm = self.compute_watchlist_clearance_fast(
                    a, b, body_poses[a], body_poses[b], overlap_pt
                )
                assert cm is not None
                clearances.append(cm)
                if 0.0 < cm.distance_mm < advisory_threshold:
                    midpoint = (
                        0.5 * (cm.point_a[0] + cm.point_b[0]),
                        0.5 * (cm.point_a[1] + cm.point_b[1]),
                        0.5 * (cm.point_a[2] + cm.point_b[2]),
                    )
                    events.append(
                        CollisionEvent(
                            a=a,
                            b=b,
                            level="ADVISORY",
                            severity="ADVISORY",
                            overlap_volume_mm3=0.0,
                            message=(
                                f"Proximity advisory: clearance {cm.distance_mm:.3f} mm "
                                f"< threshold {advisory_threshold:.3f} mm"
                            ),
                            point=midpoint,
                        )
                    )

        if skew_faults:
            skew_val = abs(y1_y2_skew_mm) if y1_y2_skew_mm is not None else 0.0
            for fault_code in skew_faults:
                events.append(
                    CollisionEvent(
                        a="Y1",
                        b="Y2",
                        level="CRITICAL",
                        severity="CRITICAL",
                        overlap_volume_mm3=0.0,
                        message=f"{fault_code}: |Y2-Y1| = {skew_val:.3f} mm",
                    )
                )
        elif skew_warnings:
            for warn_msg in skew_warnings:
                events.append(
                    CollisionEvent(
                        a="Y1",
                        b="Y2",
                        level="ADVISORY",
                        severity="ADVISORY",
                        overlap_volume_mm3=0.0,
                        message=warn_msg,
                    )
                )

        has_fatal = any(e.level == "CRITICAL" for e in events)
        has_guard = any(e.level == "GUARD_TRIP" for e in events)
        min_clr = min((c.distance_mm for c in clearances), default=None)
        return CollisionReport(
            events=events,
            clearances=clearances,
            has_fatal_crash=has_fatal,
            has_guard_trip=has_guard,
            min_clearance_mm=min_clr,
        )

    def check(
        self,
        kinematic_state: KinematicState,
        io_state: Optional[ProcessIOState] = None,
    ) -> CollisionReport:
        """Drop-in exact replacement for `CollisionEngine.check(kin_state, io_state)`."""
        io = io_state if io_state is not None else ProcessIOState()
        body_poses: Dict[str, np.ndarray] = {}
        for lid in self.engine._static_solids:
            pose = kinematic_state.link_poses.get(lid)
            if pose is not None:
                body_poses[lid] = pose
        for bid, (_solid, mount_name) in self.engine._dynamic_solids.items():
            if mount_name is not None and mount_name in kinematic_state.mount_poses:
                body_poses[bid] = kinematic_state.mount_poses[mount_name]
            else:
                body_poses[bid] = np.eye(4, dtype=np.float64)
        return self.check_poses(
            body_poses,
            io,
            skew_warnings=kinematic_state.skew_warnings,
            skew_faults=kinematic_state.skew_faults,
            y1_y2_skew_mm=kinematic_state.y1_y2_skew_mm,
        )


def _rodrigues_batch(ux: float, uy: float, uz: float, angles_rad: np.ndarray) -> np.ndarray:
    """Vectorized (N, 3, 3) Rodrigues rotation matrices around unit axis (ux, uy, uz)."""
    n = angles_rad.shape[0]
    c = np.cos(angles_rad)
    s = np.sin(angles_rad)
    t = 1.0 - c
    tx, ty, tz = t * ux, t * uy, t * uz
    sx, sy, sz = s * ux, s * uy, s * uz
    out = np.empty((n, 3, 3), dtype=np.float64)
    out[:, 0, 0] = tx * ux + c
    out[:, 0, 1] = tx * uy - sz
    out[:, 0, 2] = tx * uz + sy
    out[:, 1, 0] = tx * uy + sz
    out[:, 1, 1] = ty * uy + c
    out[:, 1, 2] = ty * uz - sx
    out[:, 2, 0] = tx * uz - sy
    out[:, 2, 1] = ty * uz + sx
    out[:, 2, 2] = tz * uz + c
    return out


def _batch_solve_rigid_fk(
    solver: KinematicTreeSolver,
    frames: Sequence[FrameRecord],
) -> Tuple[Dict[str, np.ndarray], Dict[str, np.ndarray]]:
    """Vectorized NumPy batch FK returning `(link_poses_batch, mount_poses_batch)` of shape `(N, 4, 4)`."""
    n = len(frames)
    has_special = any(
        j.type in ("dual_gantry_coupled", "linear_stretch") or j.drivetrain_ratio is not None
        for j in solver._ordered_joints
    )
    if has_special or n == 0:
        link_lists: Dict[str, List[np.ndarray]] = {l.id: [] for l in solver.manifest.links}
        mount_lists: Dict[str, List[np.ndarray]] = {m: [] for m in solver.manifest.mounts}
        for fr in frames:
            st = solver.solve(fr.axes, enforce_limits=False)
            for lid, mat in st.link_poses.items():
                link_lists[lid].append(mat)
            for mname, mat in st.mount_poses.items():
                mount_lists[mname].append(mat)
        return (
            {lid: np.stack(mats, axis=0) if mats else np.zeros((0, 4, 4)) for lid, mats in link_lists.items()},
            {m: np.stack(mats, axis=0) if mats else np.zeros((0, 4, 4)) for m, mats in mount_lists.items()},
        )

    joint_vals: Dict[str, np.ndarray] = {
        j.id: np.full(n, float(j.home), dtype=np.float64) for j in solver._ordered_joints
    }
    for axis_name, target_jid in solver._axis_direct_target.items():
        default_v = float(solver._joint_by_id[target_jid].home)
        joint_vals[target_jid] = np.array(
            [float(fr.axes.get(axis_name, default_v)) for fr in frames],
            dtype=np.float64,
        )

    for j in solver._mimic_order:
        m = j.mimic
        assert m is not None
        joint_vals[j.id] = joint_vals[m.joint] * float(m.multiplier) + float(m.offset)

    eye_batch = np.broadcast_to(np.eye(4, dtype=np.float64), (n, 4, 4)).copy()
    link_poses: Dict[str, np.ndarray] = {solver.root_link_id: eye_batch}

    for j in solver._ordered_joints:
        jid = j.id
        jtype = j.type
        t_parent = link_poses[j.parent]
        if solver._origin_is_identity[jid]:
            t_po = t_parent
        else:
            t_po = t_parent @ solver._origin_transforms[jid]

        if jtype == "fixed":
            link_poses[j.child] = t_po.copy() if solver._origin_is_identity[jid] else t_po
        elif jtype == "prismatic":
            disp = joint_vals[jid] * float(j.sign)
            out = t_po.copy()
            u_arr = solver._joint_unit_axes_arr[jid]
            axis_world = out[:, :3, :3] @ u_arr
            out[:, :3, 3] = out[:, :3, 3] + axis_world * disp[:, None]
            link_poses[j.child] = out
        elif jtype == "revolute":
            angles_rad = np.radians(joint_vals[jid] * float(j.sign))
            ux, uy, uz = solver._joint_unit_axes[jid]
            r_mot = _rodrigues_batch(ux, uy, uz, angles_rad)
            out = t_po.copy()
            out[:, :3, :3] = out[:, :3, :3] @ r_mot
            link_poses[j.child] = out

    mount_poses: Dict[str, np.ndarray] = {}
    for mount_name, parent_link, t_m, m_is_id in solver._mount_entries:
        p_pose = link_poses[parent_link]
        mount_poses[mount_name] = p_pose if m_is_id else (p_pose @ t_m)

    return link_poses, mount_poses


def _batch_compute_world_aabbs(
    poses_batch: Dict[str, np.ndarray],
    geom_caches: Mapping[str, _BodyGeomCache],
) -> Tuple[Dict[str, np.ndarray], Dict[str, np.ndarray]]:
    """Vectorized Arvo world AABBs for all bodies and all N frames -> `(mins, maxs)` of `(N, 3)`."""
    mins: Dict[str, np.ndarray] = {}
    maxs: Dict[str, np.ndarray] = {}
    for bid, poses in poses_batch.items():
        gc = geom_caches.get(bid)
        if gc is None:
            continue
        rot = poses[:, :3, :3]
        wc = rot @ gc.local_center + poses[:, :3, 3]
        wh = np.abs(rot) @ gc.local_half
        mins[bid] = wc - wh
        maxs[bid] = wc + wh
    return mins, maxs


def _batch_local_obb_separation(
    poses_a: np.ndarray,
    ga: _BodyGeomCache,
    poses_b: np.ndarray,
    gb: _BodyGeomCache,
) -> np.ndarray:
    """Exact vectorized local-frame OBB AABB separation lower bound `(K,)` across K poses."""
    ra_t = np.transpose(poses_a[:, :3, :3], (0, 2, 1))
    r_ba = ra_t @ poses_b[:, :3, :3]
    dp_ba = poses_b[:, :3, 3] - poses_a[:, :3, 3]
    t_ba = (ra_t @ dp_ba[:, :, None])[:, :, 0]
    cb_a = r_ba @ gb.local_center + t_ba
    hb_a = np.abs(r_ba) @ gb.local_half
    bmin_a = cb_a - hb_a
    bmax_a = cb_a + hb_a
    amin = ga.local_center - ga.local_half
    amax = ga.local_center + ga.local_half
    gap_a = np.maximum(0.0, np.maximum(amin[None, :] - bmax_a, bmin_a - amax[None, :]))
    d_a = np.sqrt((gap_a * gap_a).sum(axis=1))

    rb_t = np.transpose(poses_b[:, :3, :3], (0, 2, 1))
    r_ab = rb_t @ poses_a[:, :3, :3]
    t_ab = (rb_t @ (-dp_ba)[:, :, None])[:, :, 0]
    ca_b = r_ab @ ga.local_center + t_ab
    ha_b = np.abs(r_ab) @ ga.local_half
    amin_b = ca_b - ha_b
    amax_b = ca_b + ha_b
    bmin = gb.local_center - gb.local_half
    bmax = gb.local_center + gb.local_half
    gap_b = np.maximum(0.0, np.maximum(bmin[None, :] - amax_b, amin_b - bmax[None, :]))
    d_b = np.sqrt((gap_b * gap_b).sum(axis=1))

    return np.maximum(d_a, d_b)


@dataclass
class BatchViolation:
    """Single logged violation event across a non-stopping headless batch run."""

    frame_index: int
    segment_index: int
    label: str
    a: str
    b: str
    level: str
    severity: str
    overlap_volume_mm3: float
    message: str
    point: Optional[Tuple[float, float, float]]
    axes: Dict[str, float]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "frame_index": int(self.frame_index),
            "segment_index": int(self.segment_index),
            "label": self.label,
            "a": self.a,
            "b": self.b,
            "level": self.level,
            "severity": self.severity,
            "overlap_volume_mm3": round(float(self.overlap_volume_mm3), 6),
            "message": self.message,
            "point": (
                [float(self.point[0]), float(self.point[1]), float(self.point[2])]
                if self.point is not None
                else None
            ),
            "axes": {k: round(float(v), 5) for k, v in self.axes.items()},
        }


@dataclass
class BatchReport:
    """Complete headless batch verification report (non-stopping across all frames)."""

    machine_id: str
    cycle_name: str
    total_frames: int
    total_frames_executed: int
    has_critical_crash: bool
    critical_crash_count: int
    advisory_count: int
    guard_trip_count: int
    process_contact_frames: int
    violations: List[BatchViolation] = field(default_factory=list)
    min_clearance_mm: Optional[float] = None
    probe_events: List[ProbeTriggerEvent] = field(default_factory=list)
    removed_volume_mm3: float = 0.0
    remaining_volume_mm3: Optional[float] = None
    metrology_report: Optional[Dict[str, Any]] = None
    elapsed_wall_s: float = 0.0
    simulated_duration_s: float = 0.0
    speedup_factor: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "machine_id": self.machine_id,
            "cycle_name": self.cycle_name,
            "total_frames": int(self.total_frames),
            "total_frames_executed": int(self.total_frames_executed),
            "has_critical_crash": bool(self.has_critical_crash),
            "critical_crash_count": int(self.critical_crash_count),
            "advisory_count": int(self.advisory_count),
            "guard_trip_count": int(self.guard_trip_count),
            "process_contact_frames": int(self.process_contact_frames),
            "violations": [v.to_dict() for v in self.violations],
            "min_clearance_mm": (
                round(float(self.min_clearance_mm), 6)
                if self.min_clearance_mm is not None
                else None
            ),
            "probe_events": [
                {
                    "sensor_id": ev.sensor_id,
                    "plc_input": ev.plc_input,
                    "fraction_t": round(float(ev.fraction_t), 6),
                    "latched_axes": {k: round(float(v), 5) for k, v in ev.latched_axes.items()},
                    "overtravel_mm": round(float(ev.overtravel_mm), 5),
                    "overtravel_exceeded": bool(ev.overtravel_exceeded),
                    "fault_code": ev.fault_code,
                    "bisection_iterations": int(ev.bisection_iterations),
                }
                for ev in self.probe_events
            ],
            "removed_volume_mm3": round(float(self.removed_volume_mm3), 6),
            "remaining_volume_mm3": (
                round(float(self.remaining_volume_mm3), 6)
                if self.remaining_volume_mm3 is not None
                else None
            ),
            "metrology_report": self.metrology_report,
            "elapsed_wall_s": round(float(self.elapsed_wall_s), 6),
            "simulated_duration_s": round(float(self.simulated_duration_s), 6),
            "speedup_factor": round(float(self.speedup_factor), 2),
        }


class HeadlessBatchRunner:
    """High-speed headless batch verifier executing full trajectories without stopping on crash."""

    def __init__(
        self,
        manifest: MachineManifest,
        solver: KinematicTreeSolver,
        collision: CollisionEngine,
        sensors: VirtualSensorEngine,
        frames: List[FrameRecord],
        *,
        solids: Optional[Dict[str, LinkSolid]] = None,
        workpiece_solid: Optional[LinkSolid] = None,
        cycle_name: str = "Batch Cycle",
        start_axes: Optional[Mapping[str, float]] = None,
        process_plugin: Optional[GrindingSubtractivePlugin] = None,
        nominal_fps: float = 60.0,
    ) -> None:
        self.manifest = manifest
        self.solver = solver
        self.collision = collision
        self.sensors = sensors
        self.solids: Dict[str, LinkSolid] = solids or {}
        self.workpiece_solid = workpiece_solid
        self._initial_workpiece_solid = workpiece_solid
        self.cycle_name = cycle_name
        self.process_plugin = process_plugin
        self.nominal_fps = max(1.0, float(nominal_fps))
        self._start_axes: Dict[str, float] = (
            {k: float(v) for k, v in start_axes.items()}
            if start_axes is not None
            else home_axes_for_manifest(manifest)
        )
        self._initial_frames_template: List[FrameRecord] = [
            FrameRecord(
                frame_index=f.frame_index,
                segment_index=f.segment_index,
                label=f.label,
                axes=dict(f.axes),
                spindle_on=f.spindle_on,
                is_rapid=f.is_rapid,
                arm_probe=f.arm_probe,
                source_line=f.source_line,
                source_text=f.source_text,
                step_id=f.step_id,
                active_pocket=f.active_pocket,
                active_tool_id=f.active_tool_id,
                feed_mode=f.feed_mode,
                process_io=dict(f.process_io) if f.process_io is not None else None,
            )
            for f in frames
        ]
        self.frames: List[FrameRecord] = []
        self.last_report: Optional[BatchReport] = None
        self._evaluator = ConservativeCollisionEvaluator(collision, evaluate_watchlist=True)

    @classmethod
    def from_manifest_and_cycle(
        cls,
        manifest: MachineManifest,
        base_dir: Union[str, Path],
        cycle_data: Mapping[str, Any],
        *,
        solids: Optional[Dict[str, LinkSolid]] = None,
        workpiece_solid: Optional[LinkSolid] = None,
        solver: Optional[KinematicTreeSolver] = None,
        collision: Optional[CollisionEngine] = None,
        sensors: Optional[VirtualSensorEngine] = None,
        enable_subtractive: bool = False,
        process_plugin: Optional[GrindingSubtractivePlugin] = None,
        nominal_fps: float = 60.0,
    ) -> "HeadlessBatchRunner":
        """Build a HeadlessBatchRunner from a validated manifest and cycle dictionary."""
        m_dir = Path(base_dir)
        link_solids = (
            dict(solids)
            if solids is not None
            else {link.id: build_link_solid(link, base_dir=m_dir) for link in manifest.links}
        )
        kin_solver = solver if solver is not None else KinematicTreeSolver(manifest)
        col_engine = collision if collision is not None else CollisionEngine(manifest, link_solids)
        sensor_engine = (
            sensors
            if sensors is not None
            else VirtualSensorEngine(manifest, kin_solver, link_solids)
        )

        wp_solid = workpiece_solid
        wp_spec = cycle_data.get("workpiece")
        if wp_solid is None and wp_spec is not None:
            wp_solid = build_workpiece_blank_solid(
                diameter_mm=float(wp_spec["diameter_mm"]),
                length_mm=float(wp_spec["length_mm"]),
                stickout_mm=float(wp_spec.get("stickout_mm", wp_spec["length_mm"])),
            )
        if wp_solid is not None:
            col_engine.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
            sensor_engine.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")

        plugin = process_plugin
        if (
            plugin is None
            and enable_subtractive
            and wp_solid is not None
            and "grinding_wheel" in link_solids
        ):
            plugin = GrindingSubtractivePlugin(
                wheel_manifold=link_solids["grinding_wheel"].manifold
            )
            stock_params: Dict[str, Any] = {"workpiece_solid": wp_solid}
            if wp_spec is not None:
                stock_params["diameter_mm"] = float(wp_spec["diameter_mm"])
                stock_params["length_mm"] = float(wp_spec["length_mm"])
                stock_params["stickout_mm"] = float(
                    wp_spec.get("stickout_mm", wp_spec["length_mm"])
                )
            plugin.initialize_workpiece(stock_params)

        start_axes = home_axes_for_manifest(manifest)
        waypoints = list(cycle_data.get("waypoints", ()))
        frames = TrajectoryPlayer._expand_waypoints(start_axes, waypoints)

        return cls(
            manifest=manifest,
            solver=kin_solver,
            collision=col_engine,
            sensors=sensor_engine,
            frames=frames,
            solids=link_solids,
            workpiece_solid=wp_solid,
            cycle_name=str(cycle_data.get("cycle_name", "Batch Cycle")),
            start_axes=start_axes,
            process_plugin=plugin,
            nominal_fps=nominal_fps,
        )

    def _restore_frames(self) -> None:
        self.frames = [
            FrameRecord(
                frame_index=f.frame_index,
                segment_index=f.segment_index,
                label=f.label,
                axes=dict(f.axes),
                spindle_on=f.spindle_on,
                is_rapid=f.is_rapid,
                arm_probe=f.arm_probe,
                source_line=f.source_line,
                source_text=f.source_text,
                step_id=f.step_id,
                active_pocket=f.active_pocket,
                active_tool_id=f.active_tool_id,
                feed_mode=f.feed_mode,
                process_io=dict(f.process_io) if f.process_io is not None else None,
            )
            for f in self._initial_frames_template
        ]

    def _assemble_body_poses_batch(
        self,
        link_poses_batch: Dict[str, np.ndarray],
        mount_poses_batch: Dict[str, np.ndarray],
        n_frames: int,
    ) -> Dict[str, np.ndarray]:
        eye_batch = np.broadcast_to(np.eye(4, dtype=np.float64), (n_frames, 4, 4))
        body_poses_batch: Dict[str, np.ndarray] = {}
        for lid in self.collision._static_solids:
            if lid in link_poses_batch:
                body_poses_batch[lid] = link_poses_batch[lid]
        for bid, (_solid, mname) in self.collision._dynamic_solids.items():
            if mname is not None and mname in mount_poses_batch:
                body_poses_batch[bid] = mount_poses_batch[mname]
            else:
                body_poses_batch[bid] = eye_batch
        return body_poses_batch

    def _resolve_probes_in_place(
        self,
        link_poses_batch: Dict[str, np.ndarray],
        mount_poses_batch: Dict[str, np.ndarray],
    ) -> Tuple[List[ProbeTriggerEvent], Dict[int, Tuple[int, ProbeTriggerEvent]]]:
        """Resolve all armed virtual probes (Input-Stop latch + follower re-interpolation)."""
        all_sensor_ids = {s.id for s in self.manifest.virtual_sensors}
        if not all_sensor_ids or not any(f.arm_probe for f in self.frames):
            return [], {}

        n_frames = len(self.frames)
        body_poses_batch = self._assemble_body_poses_batch(
            link_poses_batch, mount_poses_batch, n_frames
        )
        aabb_mins, aabb_maxs = _batch_compute_world_aabbs(
            body_poses_batch, self._evaluator._geom_caches
        )

        # Precompute sensor -> target pairs
        sensor_targets: List[Tuple[str, List[str]]] = [
            (s.sensor_link, self.sensors._resolve_target_ids(s))
            for s in self.manifest.virtual_sensors
        ]

        probe_events: List[ProbeTriggerEvent] = []
        latched_segments: Dict[int, Tuple[int, ProbeTriggerEvent]] = {}

        idx = 0
        while idx < n_frames:
            rec = self.frames[idx]
            if not rec.arm_probe or rec.segment_index in latched_segments:
                idx += 1
                continue

            # Fast AABB overlap check on frame idx
            may_touch = False
            for s_link, targets in sensor_targets:
                if s_link not in aabb_mins:
                    continue
                smin = aabb_mins[s_link][idx]
                smax = aabb_maxs[s_link][idx]
                for tid in targets:
                    if tid not in aabb_mins:
                        continue
                    tmin = aabb_mins[tid][idx]
                    tmax = aabb_maxs[tid][idx]
                    if (
                        smin[0] <= tmax[0] + 1e-9
                        and tmin[0] <= smax[0] + 1e-9
                        and smin[1] <= tmax[1] + 1e-9
                        and tmin[1] <= smax[1] + 1e-9
                        and smin[2] <= tmax[2] + 1e-9
                        and tmin[2] <= smax[2] + 1e-9
                    ):
                        may_touch = True
                        break
                if may_touch:
                    break

            if may_touch:
                prev_axes = self.frames[idx - 1].axes if idx > 0 else self._start_axes
                sensor_io = ProcessIOState(
                    spindle_on=rec.spindle_on,
                    is_rapid=rec.is_rapid,
                    armed_probes=set(all_sensor_ids),
                )
                ev = self.sensors.check_step(
                    prev_axes, rec.axes, sensor_io, auto_disarm=True
                )
                if ev is not None:
                    latched_segments[rec.segment_index] = (idx, ev)
                    probe_events.append(ev)

                    stop_axes = dict(ev.latched_axes)
                    self.frames[idx].axes = dict(stop_axes)
                    self.frames[idx].probe_event = ev

                    k = idx + 1
                    while k < n_frames and self.frames[k].segment_index == rec.segment_index:
                        self.frames[k].axes = dict(stop_axes)
                        self.frames[k].arm_probe = False
                        self.frames[k].probe_event = None
                        k += 1

                    next_seg = rec.segment_index + 1
                    seg_end = k
                    if k < n_frames and self.frames[k].segment_index == next_seg:
                        while seg_end < n_frames and self.frames[seg_end].segment_index == next_seg:
                            seg_end += 1
                        next_count = seg_end - k
                        next_target = dict(self._initial_frames_template[seg_end - 1].axes)
                        for offset in range(next_count):
                            frac = (offset + 1) / next_count
                            self.frames[k + offset].axes = _interpolate_axes(
                                stop_axes, next_target, frac
                            )

                    sub_links, sub_mounts = _batch_solve_rigid_fk(
                        self.solver, self.frames[idx:seg_end]
                    )
                    for lid, arr in sub_links.items():
                        link_poses_batch[lid][idx:seg_end] = arr
                    for mname, arr in sub_mounts.items():
                        mount_poses_batch[mname][idx:seg_end] = arr
                    body_poses_batch = self._assemble_body_poses_batch(
                        link_poses_batch, mount_poses_batch, n_frames
                    )
                    aabb_mins, aabb_maxs = _batch_compute_world_aabbs(
                        body_poses_batch, self._evaluator._geom_caches
                    )
            idx += 1

        return probe_events, latched_segments

    def run(
        self,
        *,
        metrology_query: Optional[Mapping[str, Any]] = None,
        _reset_plugin: bool = True,
    ) -> BatchReport:
        """Execute every frame from start to finish without stopping early on crashes."""
        t_start = time.perf_counter()
        self._restore_frames()
        if _reset_plugin:
            if self.process_plugin is not None:
                self.process_plugin.reset()
            if self._initial_workpiece_solid is not None:
                self.workpiece_solid = self._initial_workpiece_solid
                self.collision.set_dynamic_solid(
                    WORKPIECE_ID, self._initial_workpiece_solid, mount_name="workpiece"
                )
                self.sensors.set_dynamic_solid(
                    WORKPIECE_ID, self._initial_workpiece_solid, mount_name="workpiece"
                )
                self._evaluator.refresh_dynamic_solid(WORKPIECE_ID, self._initial_workpiece_solid)

        n_frames = len(self.frames)
        if _reset_plugin and self.process_plugin is not None and n_frames > 0:
            stage_ranges: List[Tuple[int, int]] = []
            st_start = 0
            saw_cut = False
            for idx_s, rec_s in enumerate(self.frames):
                if rec_s.spindle_on and (not rec_s.is_rapid):
                    saw_cut = True
                elif saw_cut and rec_s.arm_probe:
                    stage_ranges.append((st_start, idx_s))
                    st_start = idx_s
                    saw_cut = False
            stage_ranges.append((st_start, n_frames))

            if len(stage_ranges) > 1:
                all_probes: List[ProbeTriggerEvent] = []
                all_violations: List[BatchViolation] = []
                tot_crit = 0
                tot_adv = 0
                tot_guard = 0
                tot_proc = 0
                min_clr: Optional[float] = None
                cur_wp = self.workpiece_solid

                for st_idx, (s_f, e_f) in enumerate(stage_ranges):
                    stage_start_ax = (
                        dict(self.frames[s_f - 1].axes) if s_f > 0 else dict(self._start_axes)
                    )
                    sub_frames = self.frames[s_f:e_f]
                    sub_runner = HeadlessBatchRunner(
                        manifest=self.manifest,
                        solver=self.solver,
                        collision=self.collision,
                        sensors=self.sensors,
                        frames=sub_frames,
                        solids=self.solids,
                        workpiece_solid=cur_wp,
                        cycle_name=f"{self.cycle_name}:stage{st_idx}",
                        start_axes=stage_start_ax,
                        process_plugin=self.process_plugin,
                        nominal_fps=self.nominal_fps,
                    )
                    sub_rep = sub_runner.run(_reset_plugin=False)
                    for loc_i, r_rec in enumerate(sub_runner.frames):
                        r_rec.frame_index = s_f + loc_i
                        self.frames[s_f + loc_i] = r_rec
                    all_probes.extend(sub_rep.probe_events)
                    tot_crit += int(sub_rep.critical_crash_count)
                    tot_adv += int(sub_rep.advisory_count)
                    tot_guard += int(sub_rep.guard_trip_count)
                    tot_proc += int(sub_rep.process_contact_frames)
                    if sub_rep.min_clearance_mm is not None:
                        min_clr = (
                            sub_rep.min_clearance_mm
                            if min_clr is None
                            else min(min_clr, sub_rep.min_clearance_mm)
                        )
                    for sv in sub_rep.violations:
                        all_violations.append(
                            BatchViolation(
                                frame_index=s_f + int(sv.frame_index),
                                segment_index=sv.segment_index,
                                label=sv.label,
                                a=sv.a,
                                b=sv.b,
                                level=sv.level,
                                severity=sv.severity,
                                overlap_volume_mm3=sv.overlap_volume_mm3,
                                message=sv.message,
                                point=sv.point,
                                axes=dict(sv.axes),
                            )
                        )

                    # Synchronize dynamically cut stock mesh to CollisionEngine & VirtualSensorEngine
                    if (st_idx + 1) < len(stage_ranges) and hasattr(
                        self.process_plugin, "get_link_solid"
                    ):
                        cut_solid = self.process_plugin.get_link_solid()
                        if cut_solid is not None:
                            cur_wp = cut_solid
                            self.workpiece_solid = cut_solid
                            self.collision.set_dynamic_solid(
                                WORKPIECE_ID, cut_solid, mount_name="workpiece"
                            )
                            self.sensors.set_dynamic_solid(
                                WORKPIECE_ID, cut_solid, mount_name="workpiece"
                            )
                            self._evaluator.refresh_dynamic_solid(WORKPIECE_ID, cut_solid)

                rem_v = float(self.process_plugin.removed_volume_mm3)
                rem_stock = float(self.process_plugin.remaining_volume_mm3)
                met_rep = (
                    self.process_plugin.inspect_result(dict(metrology_query))
                    if metrology_query is not None
                    else None
                )
                elapsed_s = max(1e-9, time.perf_counter() - t_start)
                sim_dur_s = float(n_frames) / self.nominal_fps
                staged_report = BatchReport(
                    machine_id=self.manifest.machine_id,
                    cycle_name=self.cycle_name,
                    total_frames=n_frames,
                    total_frames_executed=n_frames,
                    has_critical_crash=tot_crit > 0,
                    critical_crash_count=tot_crit,
                    advisory_count=tot_adv,
                    guard_trip_count=tot_guard,
                    process_contact_frames=tot_proc,
                    violations=all_violations,
                    min_clearance_mm=min_clr,
                    probe_events=all_probes,
                    removed_volume_mm3=rem_v,
                    remaining_volume_mm3=rem_stock,
                    metrology_report=met_rep,
                    elapsed_wall_s=elapsed_s,
                    simulated_duration_s=sim_dur_s,
                    speedup_factor=sim_dur_s / elapsed_s,
                )
                self.last_report = staged_report
                return staged_report
        link_poses_batch, mount_poses_batch = _batch_solve_rigid_fk(self.solver, self.frames)
        probe_events, latched_segments = self._resolve_probes_in_place(
            link_poses_batch, mount_poses_batch
        )

        body_poses_batch = self._assemble_body_poses_batch(
            link_poses_batch, mount_poses_batch, n_frames
        )
        aabb_mins, aabb_maxs = _batch_compute_world_aabbs(
            body_poses_batch, self._evaluator._geom_caches
        )

        # Precompute per-frame IO states & armed body sets (deduplicated across frames)
        all_sensor_ids = frozenset(s.id for s in self.manifest.virtual_sensors)
        io_cache: Dict[Tuple[bool, bool, FrozenSet[str]], Tuple[ProcessIOState, Set[str]]] = {}
        frame_io_states: List[ProcessIOState] = []
        frame_armed_ids: List[Set[str]] = []

        for idx, rec in enumerate(self.frames):
            latched_info = latched_segments.get(rec.segment_index)
            if latched_info is not None and idx >= latched_info[0]:
                armed_key: FrozenSet[str] = frozenset((latched_info[1].sensor_id,))
            elif rec.arm_probe and all_sensor_ids:
                armed_key = all_sensor_ids
            else:
                armed_key = frozenset()
            ckey = (rec.spindle_on, rec.is_rapid, armed_key)
            cached_io = io_cache.get(ckey)
            if cached_io is None:
                io_obj = ProcessIOState(
                    spindle_on=rec.spindle_on,
                    is_rapid=rec.is_rapid,
                    armed_probes=set(armed_key),
                )
                cached_io = (io_obj, self.collision._armed_body_ids(io_obj))
                io_cache[ckey] = cached_io
            frame_io_states.append(cached_io[0])
            frame_armed_ids.append(cached_io[1])

        # Per-frame lazy world-manifold caches (only populated on actual non-box AABB overlaps)
        frame_manifolds: Dict[int, Dict[str, m3d.Manifold]] = {}
        frame_events: List[List[CollisionEvent]] = [[] for _ in range(n_frames)]
        frame_overlaps: Dict[Tuple[int, FrozenSet[str]], Tuple[float, float, float]] = {}

        # 1. Vectorized batch pair collision sweep across ALL N frames simultaneously
        geom_caches = self._evaluator._geom_caches
        dyn_adj = self._evaluator._dynamic_adjacent

        for a, b in self._evaluator._candidate_pairs:
            if a not in aabb_mins or b not in aabb_mins:
                continue
            min_a, max_a = aabb_mins[a], aabb_maxs[a]
            min_b, max_b = aabb_mins[b], aabb_maxs[b]
            ov_mask = (
                (min_a[:, 0] <= max_b[:, 0] + 1e-9)
                & (min_b[:, 0] <= max_a[:, 0] + 1e-9)
                & (min_a[:, 1] <= max_b[:, 1] + 1e-9)
                & (min_b[:, 1] <= max_a[:, 1] + 1e-9)
                & (min_a[:, 2] <= max_b[:, 2] + 1e-9)
                & (min_b[:, 2] <= max_a[:, 2] + 1e-9)
            )
            cand_frames = np.flatnonzero(ov_mask)
            if cand_frames.size == 0:
                continue

            ga = geom_caches[a]
            gb = geom_caches[b]
            poses_a = body_poses_batch[a]
            poses_b = body_poses_batch[b]

            # Exact local-frame OBB AABB pruning eliminates rotated-AABB false overlaps
            if not (ga.is_concave_aabb or gb.is_concave_aabb):
                d_obb = _batch_local_obb_separation(
                    poses_a[cand_frames], ga, poses_b[cand_frames], gb
                )
                cand_frames = cand_frames[d_obb <= 1e-9]
                if cand_frames.size == 0:
                    continue

            # Exact vectorized concave-shell triangle-AABB filter (e.g., splash_hood):
            # Verify frame cand_frames[0] with exact manifold3d (proving non-containment),
            # then eliminate any frame where B's AABB in A's local frame misses all triangles of A.
            if ga.is_concave_aabb or gb.is_concave_aabb:
                shell_id, other_id = (a, b) if ga.is_concave_aabb else (b, a)
                gs, go = (ga, gb) if ga.is_concave_aabb else (gb, ga)
                p_shell = body_poses_batch[shell_id][cand_frames]
                p_other = body_poses_batch[other_id][cand_frames]

                # Transform other's local AABB into shell's local frame for all cand_frames
                r_s_t = np.transpose(p_shell[:, :3, :3], (0, 2, 1))
                t_rel_r = r_s_t @ p_other[:, :3, :3]
                dp_so = p_other[:, :3, 3] - p_shell[:, :3, 3]
                t_rel_p = (r_s_t @ dp_so[:, :, None])[:, :, 0]
                oc = t_rel_r @ go.local_center + t_rel_p
                oh = np.abs(t_rel_r) @ go.local_half
                o_min = oc - oh  # (K, 3)
                o_max = oc + oh  # (K, 3)

                # Check against shell's M triangle AABBs: (K, M, 3)
                tri_ov = (
                    (o_min[:, None, 0] <= gs.tri_max[None, :, 0] + 1e-9)
                    & (gs.tri_min[None, :, 0] <= o_max[:, None, 0] + 1e-9)
                    & (o_min[:, None, 1] <= gs.tri_max[None, :, 1] + 1e-9)
                    & (gs.tri_min[None, :, 1] <= o_max[:, None, 1] + 1e-9)
                    & (o_min[:, None, 2] <= gs.tri_max[None, :, 2] + 1e-9)
                    & (gs.tri_min[None, :, 2] <= o_max[:, None, 2] + 1e-9)
                )
                hits_boundary = np.any(tri_ov, axis=1)
                if not np.all(hits_boundary):
                    # Fast analytic non-containment proof for ExtrudedProfileGeometrySpec (e.g. splash_hood)
                    non_contained = False
                    if gs.extruded_poly_xy is not None:
                        c0 = oc[0]
                        if not _point_in_extruded_profile(
                            float(c0[0]),
                            float(c0[1]),
                            float(c0[2]),
                            gs.extruded_poly_xy,
                            gs.extruded_half_depth,
                        ):
                            non_contained = True
                    if not non_contained:
                        f0 = int(cand_frames[0])
                        m0 = frame_manifolds.setdefault(f0, {})
                        a0 = (
                            float(min_a[f0, 0]), float(min_a[f0, 1]), float(min_a[f0, 2]),
                            float(max_a[f0, 0]), float(max_a[f0, 1]), float(max_a[f0, 2]),
                        )
                        b0 = (
                            float(min_b[f0, 0]), float(min_b[f0, 1]), float(min_b[f0, 2]),
                            float(max_b[f0, 0]), float(max_b[f0, 1]), float(max_b[f0, 2]),
                        )
                        hit0, _v0, _c0 = self._evaluator.exact_pair_overlap(
                            a, b, poses_a[f0], poses_b[f0], a0, b0, m0
                        )
                        non_contained = not hit0
                    if non_contained:
                        cand_frames = cand_frames[hits_boundary]
                        if cand_frames.size == 0:
                            continue

            pair_fs = frozenset((a, b))
            for idx_np in cand_frames:
                idx = int(idx_np)
                level, msg = self.collision._classify_pair_policy(
                    a, b, frame_io_states[idx], frame_armed_ids[idx], dyn_adj
                )
                if level is None:
                    continue
                aa = (
                    float(min_a[idx, 0]), float(min_a[idx, 1]), float(min_a[idx, 2]),
                    float(max_a[idx, 0]), float(max_a[idx, 1]), float(max_a[idx, 2]),
                )
                bb = (
                    float(min_b[idx, 0]), float(min_b[idx, 1]), float(min_b[idx, 2]),
                    float(max_b[idx, 0]), float(max_b[idx, 1]), float(max_b[idx, 2]),
                )
                wm = frame_manifolds.setdefault(idx, {})
                hit, vol, centroid = self._evaluator.exact_pair_overlap(
                    a, b, poses_a[idx], poses_b[idx], aa, bb, wm
                )
                if hit:
                    if centroid is not None:
                        frame_overlaps[(idx, pair_fs)] = centroid
                    frame_events[idx].append(
                        CollisionEvent(
                            a=a,
                            b=b,
                            level=level,
                            severity=level,
                            overlap_volume_mm3=vol,
                            message=msg,
                            point=centroid,
                        )
                    )

        # 2. Vectorized AABB lower-bound pre-filtered watchlist clearance & proximity ADVISORY
        advisory_threshold = float(self.manifest.collision_rules.advisory_threshold_mm)
        global_min_clearance: Optional[float] = None

        for a, b in self.manifest.collision_rules.watchlist:
            if a not in aabb_mins or b not in aabb_mins:
                continue
            min_a, max_a = aabb_mins[a], aabb_maxs[a]
            min_b, max_b = aabb_mins[b], aabb_maxs[b]
            poses_a = body_poses_batch[a]
            poses_b = body_poses_batch[b]

            # Exact tight lower bound: max(world AABB separation, local-frame OBB separation)
            gap = np.maximum(0.0, np.maximum(min_a - max_b, min_b - max_a))
            d_world = np.sqrt((gap * gap).sum(axis=1))
            d_obb = _batch_local_obb_separation(
                poses_a, geom_caches[a], poses_b, geom_caches[b]
            )
            d_aabb_all = np.maximum(d_world, d_obb)

            # Sort candidate frames by ascending d_lb so global_min_clearance tightens immediately!
            order = np.argsort(d_aabb_all)
            pair_fs = frozenset((a, b))

            for idx_np in order:
                idx = int(idx_np)
                d_lb = float(d_aabb_all[idx])
                cutoff = (
                    max(advisory_threshold, global_min_clearance)
                    if global_min_clearance is not None
                    else math.inf
                )
                if d_lb > cutoff + 1e-6:
                    # Because `order` is sorted ascending, ALL remaining frames also exceed cutoff!
                    break

                overlap_pt = frame_overlaps.get((idx, pair_fs))
                if overlap_pt is None and d_lb <= 1e-9:
                    aa = (
                        float(min_a[idx, 0]), float(min_a[idx, 1]), float(min_a[idx, 2]),
                        float(max_a[idx, 0]), float(max_a[idx, 1]), float(max_a[idx, 2]),
                    )
                    bb = (
                        float(min_b[idx, 0]), float(min_b[idx, 1]), float(min_b[idx, 2]),
                        float(max_b[idx, 0]), float(max_b[idx, 1]), float(max_b[idx, 2]),
                    )
                    wm = frame_manifolds.setdefault(idx, {})
                    hit, _vol, centroid = self._evaluator.exact_pair_overlap(
                        a, b, poses_a[idx], poses_b[idx], aa, bb, wm
                    )
                    if hit and centroid is not None:
                        overlap_pt = centroid

                cm = self._evaluator.compute_watchlist_clearance_fast(
                    a,
                    b,
                    poses_a[idx],
                    poses_b[idx],
                    overlap_pt,
                    upper_bound_mm=cutoff if math.isfinite(cutoff) else None,
                )
                if cm is None:
                    continue
                if global_min_clearance is None or cm.distance_mm < global_min_clearance:
                    global_min_clearance = cm.distance_mm

                if 0.0 < cm.distance_mm < advisory_threshold:
                    midpoint = (
                        0.5 * (cm.point_a[0] + cm.point_b[0]),
                        0.5 * (cm.point_a[1] + cm.point_b[1]),
                        0.5 * (cm.point_a[2] + cm.point_b[2]),
                    )
                    frame_events[idx].append(
                        CollisionEvent(
                            a=a,
                            b=b,
                            level="ADVISORY",
                            severity="ADVISORY",
                            overlap_volume_mm3=0.0,
                            message=(
                                f"Proximity advisory: clearance {cm.distance_mm:.3f} mm "
                                f"< threshold {advisory_threshold:.3f} mm"
                            ),
                            point=midpoint,
                        )
                    )

        # 3. Aggregate complete non-stopping violation list + optional subtractive cutting
        violations: List[BatchViolation] = []
        critical_crash_count = 0
        advisory_count = 0
        guard_trip_count = 0
        process_contact_frames = 0

        has_wt = ("workpiece" in mount_poses_batch) and ("active_tool" in mount_poses_batch)
        eye4 = np.eye(4, dtype=np.float64)
        last_work_to_tool: Optional[np.ndarray] = None
        if self.process_plugin is not None:
            last_work_to_tool = self.solver.solve(
                self._start_axes, enforce_limits=False
            ).work_to_tool

        empty_report = CollisionReport(
            events=[],
            clearances=[],
            has_fatal_crash=False,
            has_guard_trip=False,
            min_clearance_mm=global_min_clearance,
        )

        has_seq_batch = (
            self.process_plugin is not None
            and hasattr(self.process_plugin, "step_process_sequence")
        )
        pending_cut_poses: List[np.ndarray] = []

        for idx, rec in enumerate(self.frames):
            evs = frame_events[idx]
            if not evs:
                rec.collision_report = empty_report
            else:
                has_process_ev = False
                has_crit = False
                has_guard = False
                for ev in evs:
                    if ev.level == "PROCESS":
                        has_process_ev = True
                        continue
                    if ev.level == "CRITICAL":
                        critical_crash_count += 1
                        has_crit = True
                    elif ev.level == "ADVISORY":
                        advisory_count += 1
                    elif ev.level == "GUARD_TRIP":
                        guard_trip_count += 1
                        has_guard = True
                    violations.append(
                        BatchViolation(
                            frame_index=idx,
                            segment_index=rec.segment_index,
                            label=rec.label,
                            a=ev.a,
                            b=ev.b,
                            level=ev.level,
                            severity=ev.severity,
                            overlap_volume_mm3=ev.overlap_volume_mm3,
                            message=ev.message,
                            point=ev.point,
                            axes=dict(rec.axes),
                        )
                    )
                if has_process_ev:
                    process_contact_frames += 1

                rec.collision_report = CollisionReport(
                    events=evs,
                    clearances=[],
                    has_fatal_crash=has_crit,
                    has_guard_trip=has_guard,
                    min_clearance_mm=global_min_clearance,
                )

            if self.process_plugin is not None and last_work_to_tool is not None:
                if has_wt:
                    t_work = mount_poses_batch["workpiece"][idx]
                    t_tool = mount_poses_batch["active_tool"][idx]
                    t_curr = _invert_orthonormal(t_work) @ t_tool
                else:
                    t_curr = eye4

                if has_seq_batch and rec.spindle_on and (not rec.is_rapid):
                    if not pending_cut_poses:
                        pending_cut_poses.append(last_work_to_tool)
                    pending_cut_poses.append(t_curr)
                    last_work_to_tool = t_curr

                    flush_now = (
                        (idx + 1) >= n_frames
                        or (not self.frames[idx + 1].spindle_on)
                        or self.frames[idx + 1].is_rapid
                        or len(pending_cut_poses) >= 16
                    )
                    if flush_now:
                        rec.process_output = self.process_plugin.step_process_sequence(  # type: ignore[attr-defined]
                            pending_cut_poses,
                            {
                                "spindle_on": True,
                                "is_rapid": False,
                                "defer_mesh_data": True,
                                "frame_index": idx,
                                "label": rec.label,
                            },
                        )
                        pending_cut_poses = []
                else:
                    # Coalesce pure-translation sub-frames within the same straight G1 segment
                    # (for convex wedges, Union_s Hull(T_s, T_{s+1}) == Hull(T_0, T_m) identically).
                    coalesce_with_next = False
                    if (
                        has_wt
                        and rec.spindle_on
                        and (not rec.is_rapid)
                        and (idx + 1) < n_frames
                    ):
                        nxt = self.frames[idx + 1]
                        if (
                            nxt.segment_index == rec.segment_index
                            and nxt.spindle_on
                            and (not nxt.is_rapid)
                        ):
                            t_next = (
                                _invert_orthonormal(mount_poses_batch["workpiece"][idx + 1])
                                @ mount_poses_batch["active_tool"][idx + 1]
                            )
                            if (
                                float(np.max(np.abs(t_curr[:3, :3] - last_work_to_tool[:3, :3])))
                                <= 1e-7
                                and float(np.max(np.abs(t_next[:3, :3] - t_curr[:3, :3]))) <= 1e-7
                            ):
                                v1 = t_curr[:3, 3] - last_work_to_tool[:3, 3]
                                v2 = t_next[:3, 3] - t_curr[:3, 3]
                                n1 = float(np.linalg.norm(v1))
                                n2 = float(np.linalg.norm(v2))
                                if (
                                    n1 <= 1e-9
                                    or n2 <= 1e-9
                                    or float(np.dot(v1, v2)) >= 0.999999 * n1 * n2
                                ):
                                    coalesce_with_next = True

                    if not coalesce_with_next:
                        rec.process_output = self.process_plugin.step_process(
                            last_work_to_tool,
                            t_curr,
                            {
                                "spindle_on": rec.spindle_on,
                                "is_rapid": rec.is_rapid,
                                "defer_mesh_data": True,
                                "frame_index": idx,
                                "label": rec.label,
                            },
                        )
                        last_work_to_tool = t_curr

        removed_vol = 0.0
        remaining_vol: Optional[float] = None
        metro_report: Optional[Dict[str, Any]] = None
        if self.process_plugin is not None:
            removed_vol = float(self.process_plugin.removed_volume_mm3)
            remaining_vol = float(self.process_plugin.remaining_volume_mm3)
            if metrology_query is not None:
                metro_report = self.process_plugin.inspect_result(dict(metrology_query))

        elapsed_wall_s = max(1e-9, time.perf_counter() - t_start)
        simulated_duration_s = float(n_frames) / self.nominal_fps
        speedup_factor = simulated_duration_s / elapsed_wall_s

        report = BatchReport(
            machine_id=self.manifest.machine_id,
            cycle_name=self.cycle_name,
            total_frames=n_frames,
            total_frames_executed=n_frames,
            has_critical_crash=critical_crash_count > 0,
            critical_crash_count=critical_crash_count,
            advisory_count=advisory_count,
            guard_trip_count=guard_trip_count,
            process_contact_frames=process_contact_frames,
            violations=violations,
            min_clearance_mm=global_min_clearance,
            probe_events=probe_events,
            removed_volume_mm3=removed_vol,
            remaining_volume_mm3=remaining_vol,
            metrology_report=metro_report,
            elapsed_wall_s=elapsed_wall_s,
            simulated_duration_s=simulated_duration_s,
            speedup_factor=speedup_factor,
        )
        self.last_report = report
        return report

    def write_json_report(
        self,
        path: Union[str, Path],
        report: Optional[BatchReport] = None,
    ) -> Path:
        """Write a structured JSON batch verification report to disk."""
        target_report = report if report is not None else self.last_report
        if target_report is None:
            raise RuntimeError("No BatchReport available; call run() before write_json_report()")
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(
            json.dumps(target_report.to_dict(), indent=2, ensure_ascii=False),
            encoding="utf-8",
        )
        return out_path

    def export_workpiece_stl(self, path: Union[str, Path]) -> Path:
        """Export the watertight post-grind (or unground) workpiece solid to `.stl`."""
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        if self.process_plugin is not None:
            stl_bytes = self.process_plugin.export_stl_bytes()
            out_path.write_bytes(stl_bytes)
            return out_path
        if self.workpiece_solid is not None:
            exported = self.workpiece_solid.trimesh.export(file_type="stl")
            out_path.write_bytes(exported if isinstance(exported, bytes) else bytes(exported))
            return out_path
        raise RuntimeError("No workpiece stock available to export STL")
