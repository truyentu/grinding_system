"""4-Tier Collision Detection & Watchlist Clearance Engine (v1.1).

Implements frozen contract `collision-and-safety.v1.1.md` and ADR-002 / ADR-003:
- Canonical 4-tier `CollisionLevel`: CRITICAL | ADVISORY | PROCESS | GUARD_TRIP
- Full v1.0 legacy policy alias mapping (FATAL_CRASH, PROCESS_CONTACT_WHEN_SPINDLE_ON,
  PROBE_CONTACT_WHEN_ARMED)
- Broadphase Arvo O(1) AABB -> exact `manifold3d` intersection volume (> 1e-6 mm^3)
- Cached local-frame `scipy.spatial.cKDTree` watchlist clearance (< 2 ms/frame)
  with exact sphere-pruned Ericson triangle refinement + proximity ADVISORY
- Pressbrake Y1/Y2 skew ADVISORY / CRITICAL (`SMC606_Y1_Y2_SKEW_FAULT`)
- Non-Negotiable Shell Visibility Safety Invariant: SOLID / XRAY_GHOST / HIDDEN
  visibility modes NEVER skip collision checks. Only disabled `feature_flag`
  hardware options or non-rigid `linear_stretch` links are excluded geometrically.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, FrozenSet, List, Mapping, Optional, Set, Tuple, Union

import manifold3d as m3d
import numpy as np
from scipy.spatial import cKDTree

from machine_sim.core.geometry_builder import LinkSolid, build_link_solid
from machine_sim.core.kinematic_tree import KinematicState, _invert_orthonormal
from machine_sim.core.manifest_schema import (
    CollisionLevel,
    CollisionPairRule,
    LinkSpec,
    MachineManifest,
)

OVERLAP_VOLUME_EPS_MM3 = 1e-6


@dataclass
class ProcessIOState:
    """Instantaneous machine process and safety I/O state for collision classification."""

    spindle_on: bool = False
    is_rapid: bool = False
    is_bending: bool = False
    aopd_active: bool = False
    armed_probes: Set[str] = field(default_factory=set)


@dataclass
class CollisionEvent:
    """Single collision, proximity advisory, process contact, or guard trip event."""

    a: str
    b: str
    level: CollisionLevel
    severity: str
    overlap_volume_mm3: float
    message: str = ""
    point: Optional[Tuple[float, float, float]] = None


@dataclass
class ClearanceMeasurement:
    """Minimum distance between a watchlist pair of bodies."""

    a: str
    b: str
    distance_mm: float
    point_a: Tuple[float, float, float]
    point_b: Tuple[float, float, float]


@dataclass
class CollisionReport:
    """Aggregated collision, guard, skew, and watchlist clearance report for one frame."""

    events: List[CollisionEvent] = field(default_factory=list)
    clearances: List[ClearanceMeasurement] = field(default_factory=list)
    has_fatal_crash: bool = False
    has_guard_trip: bool = False
    min_clearance_mm: Optional[float] = None


@dataclass(frozen=True)
class _TriangleCache:
    """Precomputed triangle geometry and bounding spheres for fast exact refinement."""

    a: np.ndarray
    b: np.ndarray
    c: np.ndarray
    ab: np.ndarray
    ac: np.ndarray
    bc: np.ndarray
    centers: np.ndarray
    radii: np.ndarray


def _build_triangle_cache(solid: LinkSolid) -> _TriangleCache:
    tris = np.asarray(solid.trimesh.triangles, dtype=np.float64)
    a = np.ascontiguousarray(tris[:, 0, :])
    b = np.ascontiguousarray(tris[:, 1, :])
    c = np.ascontiguousarray(tris[:, 2, :])
    ab = b - a
    ac = c - a
    bc = c - b
    centers = (a + b + c) * (1.0 / 3.0)
    r0 = np.linalg.norm(a - centers, axis=1)
    r1 = np.linalg.norm(b - centers, axis=1)
    r2 = np.linalg.norm(c - centers, axis=1)
    radii = np.maximum(np.maximum(r0, r1), r2)
    return _TriangleCache(
        a=a, b=b, c=c, ab=ab, ac=ac, bc=bc, centers=centers, radii=radii
    )


def compute_world_aabb(
    local_bounds: np.ndarray,
    pose: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """Transform a 3D local AABB (2, 3) into a world-space AABB via Arvo's O(1) method."""
    bmin, bmax = local_bounds[0], local_bounds[1]
    c = 0.5 * (bmin + bmax)
    h = 0.5 * (bmax - bmin)
    rot = pose[:3, :3]
    wc = rot @ c + pose[:3, 3]
    wh = np.abs(rot) @ h
    return wc - wh, wc + wh


def _compute_world_aabb_tuple(
    local_center: np.ndarray,
    local_half: np.ndarray,
    pose: np.ndarray,
) -> Tuple[float, float, float, float, float, float]:
    """Allocation-free Arvo world AABB returning (minx, miny, minz, maxx, maxy, maxz)."""
    cx = float(local_center[0])
    cy = float(local_center[1])
    cz = float(local_center[2])
    hx = float(local_half[0])
    hy = float(local_half[1])
    hz = float(local_half[2])

    r00 = float(pose[0, 0])
    r01 = float(pose[0, 1])
    r02 = float(pose[0, 2])
    r10 = float(pose[1, 0])
    r11 = float(pose[1, 1])
    r12 = float(pose[1, 2])
    r20 = float(pose[2, 0])
    r21 = float(pose[2, 1])
    r22 = float(pose[2, 2])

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


def aabbs_overlap(
    aabb_a: Tuple[np.ndarray, np.ndarray],
    aabb_b: Tuple[np.ndarray, np.ndarray],
    eps: float = 1e-9,
) -> bool:
    """Fast AABB broadphase overlap test."""
    min_a, max_a = aabb_a
    min_b, max_b = aabb_b
    return bool(
        min_a[0] <= max_b[0] + eps
        and min_b[0] <= max_a[0] + eps
        and min_a[1] <= max_b[1] + eps
        and min_b[1] <= max_a[1] + eps
        and min_a[2] <= max_b[2] + eps
        and min_b[2] <= max_a[2] + eps
    )


def _aabb_tuples_overlap(
    a: Tuple[float, float, float, float, float, float],
    b: Tuple[float, float, float, float, float, float],
    eps: float = 1e-9,
) -> bool:
    return (
        a[0] <= b[3] + eps
        and b[0] <= a[3] + eps
        and a[1] <= b[4] + eps
        and b[1] <= a[4] + eps
        and a[2] <= b[5] + eps
        and b[2] <= a[5] + eps
    )


def compute_manifold_overlap(
    mf_a: m3d.Manifold,
    mf_b: m3d.Manifold,
    volume_eps_mm3: float = OVERLAP_VOLUME_EPS_MM3,
) -> Tuple[bool, float, Optional[Tuple[float, float, float]]]:
    """Compute exact Boolean intersection volume between two world-space Manifolds."""
    inter = mf_a ^ mf_b
    if inter.is_empty():
        return False, 0.0, None
    vol = float(inter.volume())
    if vol <= volume_eps_mm3:
        return False, vol, None
    bb = inter.bounding_box()
    centroid = (
        0.5 * (float(bb[0]) + float(bb[3])),
        0.5 * (float(bb[1]) + float(bb[4])),
        0.5 * (float(bb[2]) + float(bb[5])),
    )
    return True, vol, centroid


def _closest_point_single_triangle(
    a: np.ndarray,
    b: np.ndarray,
    c: np.ndarray,
    ab: np.ndarray,
    ac: np.ndarray,
    bc: np.ndarray,
    px: float,
    py: float,
    pz: float,
) -> Tuple[float, float, float, float]:
    """Scalar Ericson closest-point-on-triangle returning (qx, qy, qz, dist_sq)."""
    ax, ay, az = float(a[0]), float(a[1]), float(a[2])
    abx, aby, abz = float(ab[0]), float(ab[1]), float(ab[2])
    acx, acy, acz = float(ac[0]), float(ac[1]), float(ac[2])

    apx, apy, apz = px - ax, py - ay, pz - az
    d1 = abx * apx + aby * apy + abz * apz
    d2 = acx * apx + acy * apy + acz * apz
    if d1 <= 0.0 and d2 <= 0.0:
        return ax, ay, az, apx * apx + apy * apy + apz * apz

    bx, by, bz = float(b[0]), float(b[1]), float(b[2])
    bpx, bpy, bpz = px - bx, py - by, pz - bz
    d3 = abx * bpx + aby * bpy + abz * bpz
    d4 = acx * bpx + acy * bpy + acz * bpz
    if d3 >= 0.0 and d4 <= d3:
        return bx, by, bz, bpx * bpx + bpy * bpy + bpz * bpz

    vc = d1 * d4 - d3 * d2
    if vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
        den = d1 - d3
        v = d1 / den if abs(den) > 1e-18 else 0.0
        qx, qy, qz = ax + v * abx, ay + v * aby, az + v * abz
        dx, dy, dz = px - qx, py - qy, pz - qz
        return qx, qy, qz, dx * dx + dy * dy + dz * dz

    cx, cy, cz = float(c[0]), float(c[1]), float(c[2])
    cpx, cpy, cpz = px - cx, py - cy, pz - cz
    d5 = abx * cpx + aby * cpy + abz * cpz
    d6 = acx * cpx + acy * cpy + acz * cpz
    if d6 >= 0.0 and d5 <= d6:
        return cx, cy, cz, cpx * cpx + cpy * cpy + cpz * cpz

    vb = d5 * d2 - d1 * d6
    if vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
        den = d2 - d6
        w = d2 / den if abs(den) > 1e-18 else 0.0
        qx, qy, qz = ax + w * acx, ay + w * acy, az + w * acz
        dx, dy, dz = px - qx, py - qy, pz - qz
        return qx, qy, qz, dx * dx + dy * dy + dz * dz

    va = d3 * d6 - d5 * d4
    if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0:
        num = d4 - d3
        den = num + (d5 - d6)
        w = num / den if abs(den) > 1e-18 else 0.0
        qx = bx + w * float(bc[0])
        qy = by + w * float(bc[1])
        qz = bz + w * float(bc[2])
        dx, dy, dz = px - qx, py - qy, pz - qz
        return qx, qy, qz, dx * dx + dy * dy + dz * dz

    denom = va + vb + vc
    inv_den = 1.0 / denom if abs(denom) > 1e-18 else 0.0
    v = vb * inv_den
    w = vc * inv_den
    qx = ax + v * abx + w * acx
    qy = ay + v * aby + w * acy
    qz = az + v * abz + w * acz
    dx, dy, dz = px - qx, py - qy, pz - qz
    return qx, qy, qz, dx * dx + dy * dy + dz * dz


def _refine_closest_point_pruned(
    tri_cache: _TriangleCache,
    point: np.ndarray,
    current_best_d: float,
) -> Optional[Tuple[np.ndarray, float]]:
    """Exact triangle-sphere-pruned refinement; returns (closest_local, d) only if < current_best_d."""
    diff = tri_cache.centers - point
    cent_dist_sq = (diff * diff).sum(axis=1)
    max_r = current_best_d + tri_cache.radii + 1e-9
    cand_indices = np.flatnonzero(cent_dist_sq <= max_r * max_r)
    if cand_indices.size == 0:
        return None

    px, py, pz = float(point[0]), float(point[1]), float(point[2])
    best_sq = current_best_d * current_best_d
    best_pt: Optional[Tuple[float, float, float]] = None

    a_arr, b_arr, c_arr = tri_cache.a, tri_cache.b, tri_cache.c
    ab_arr, ac_arr, bc_arr = tri_cache.ab, tri_cache.ac, tri_cache.bc

    for idx in cand_indices:
        i = int(idx)
        qx, qy, qz, d_sq = _closest_point_single_triangle(
            a_arr[i], b_arr[i], c_arr[i], ab_arr[i], ac_arr[i], bc_arr[i], px, py, pz
        )
        if d_sq < best_sq:
            best_sq = d_sq
            best_pt = (qx, qy, qz)

    if best_pt is None:
        return None
    return np.array(best_pt, dtype=np.float64), math.sqrt(max(0.0, best_sq))


def is_link_feature_enabled(link: LinkSpec, manifest: MachineManifest) -> bool:
    """Check whether a link's hardware feature_flag is enabled in runtime_options.

    NOTE (Shell Visibility Safety Invariant):
    `link.default_visibility` (SOLID / XRAY_GHOST / HIDDEN) is intentionally NOT
    inspected here. Hidden or X-rayed shells ALWAYS remain active for collisions.
    """
    flag = link.feature_flag
    opts = manifest.runtime_options
    if flag == "ALWAYS":
        return True
    if flag == "LINEAR_SCALE_ENABLED":
        return opts.y_feedback_mode != "WithoutLinearScaleServoOaOb"
    if flag == "AOPD_ENABLED":
        return bool(opts.aopd_laser_guard_installed)
    if flag == "CROWN_MOTORIZED":
        return bool(getattr(opts, "crown_motorized_installed", True))
    return True


class CollisionEngine:
    """Exact watertight collision checker and cKDTree watchlist clearance solver."""

    def __init__(
        self,
        manifest: MachineManifest,
        solids: Optional[Mapping[str, LinkSolid]] = None,
        *,
        base_dir: Optional[Union[str, Path]] = None,
    ) -> None:
        self.manifest = manifest
        self._stretch_links: FrozenSet[str] = frozenset(
            j.child for j in manifest.joints if j.type == "linear_stretch"
        )
        self._link_by_id: Dict[str, LinkSpec] = {link.id: link for link in manifest.links}
        self._adjacent_pairs: Set[FrozenSet[str]] = {
            frozenset((j.parent, j.child)) for j in manifest.joints
        }
        self._rule_cache: Dict[Tuple[str, str], Optional[CollisionPairRule]] = {}

        # Build or register active static link solids
        self._static_solids: Dict[str, LinkSolid] = {}
        for link in manifest.links:
            if link.id in self._stretch_links:
                continue
            if not is_link_feature_enabled(link, manifest):
                continue
            if solids is not None:
                if link.id in solids:
                    self._static_solids[link.id] = solids[link.id]
            else:
                self._static_solids[link.id] = build_link_solid(link, base_dir=base_dir)

        # Dynamic solids (e.g., WORKPIECE_STOCK or E22 deformed sheet)
        self._dynamic_solids: Dict[str, Tuple[LinkSolid, Optional[str]]] = {}
        # Cached local-frame cKDTree and triangle data per body ID
        self._local_kdtrees: Dict[str, cKDTree] = {
            lid: cKDTree(solid.surface_points)
            for lid, solid in self._static_solids.items()
        }
        self._local_tri_caches: Dict[str, _TriangleCache] = {
            lid: _build_triangle_cache(solid)
            for lid, solid in self._static_solids.items()
        }

    @property
    def active_link_ids(self) -> FrozenSet[str]:
        """IDs of all static machine links participating in geometric collision checks."""
        return frozenset(self._static_solids.keys())

    def set_dynamic_solid(
        self,
        body_id: str,
        solid: LinkSolid,
        *,
        mount_name: Optional[str] = "workpiece",
    ) -> None:
        """Register or update a dynamic solid (e.g., WORKPIECE_STOCK) attached to a mount."""
        self._dynamic_solids[body_id] = (solid, mount_name)
        self._local_kdtrees[body_id] = cKDTree(solid.surface_points)
        self._local_tri_caches[body_id] = _build_triangle_cache(solid)

    def remove_dynamic_solid(self, body_id: str) -> None:
        """Remove a previously registered dynamic solid."""
        self._dynamic_solids.pop(body_id, None)
        self._local_kdtrees.pop(body_id, None)
        self._local_tri_caches.pop(body_id, None)

    def _visibility_group_of(self, body_id: str) -> Optional[str]:
        link = self._link_by_id.get(body_id)
        if link is not None:
            return link.visibility_group
        if body_id == "WORKPIECE_STOCK":
            return "WORKPIECE"
        return None

    def _match_rule(self, a: str, b: str) -> Optional[CollisionPairRule]:
        """Find and cache highest-specificity CollisionPairRule for unordered pair (a, b)."""
        cache_key = (a, b) if a <= b else (b, a)
        if cache_key in self._rule_cache:
            return self._rule_cache[cache_key]

        grp_a = self._visibility_group_of(a)
        grp_b = self._visibility_group_of(b)

        best_rule: Optional[CollisionPairRule] = None
        best_score = -1

        for rule in self.manifest.collision_rules.pairs:
            for ra, rb in ((rule.a, rule.b), (rule.b, rule.a)):
                sa = self._token_match_score(ra, a, grp_a)
                sb = self._token_match_score(rb, b, grp_b)
                if sa >= 0 and sb >= 0:
                    score = sa + sb
                    if score > best_score:
                        best_score = score
                        best_rule = rule
        self._rule_cache[cache_key] = best_rule
        return best_rule

    @staticmethod
    def _token_match_score(token: str, body_id: str, group: Optional[str]) -> int:
        if token == body_id:
            return 3
        if group is not None and token == group:
            return 2
        if token == "*":
            return 1
        return -1

    def _armed_body_ids(self, io: ProcessIOState) -> Set[str]:
        if not io.armed_probes:
            return set()
        armed: Set[str] = set(io.armed_probes)
        for sensor in self.manifest.virtual_sensors:
            if sensor.id in io.armed_probes or sensor.sensor_link in io.armed_probes:
                armed.add(sensor.sensor_link)
                armed.add(sensor.id)
        return armed

    def _classify_pair_policy(
        self,
        a: str,
        b: str,
        io: ProcessIOState,
        armed_ids: Set[str],
        dynamic_adjacent: Set[FrozenSet[str]],
    ) -> Tuple[Optional[CollisionLevel], str]:
        """Determine effective canonical CollisionLevel for an overlapping pair (a, b).

        Returns (None, 'IGNORE') if the pair should not be checked or emitted.
        """
        rule = self._match_rule(a, b)
        if rule is not None:
            policy = rule.policy
            if policy == "IGNORE":
                return None, "IGNORE"
            if policy in ("CRITICAL", "FATAL_CRASH"):
                return "CRITICAL", f"Hard collision ({policy}) between {a} and {b}"
            if policy == "ADVISORY":
                return "ADVISORY", f"Advisory contact between {a} and {b}"
            if policy in ("PROCESS_WHEN_SPINDLE_ON", "PROCESS_CONTACT_WHEN_SPINDLE_ON"):
                if io.spindle_on and not io.is_rapid:
                    return "PROCESS", f"Valid spindle process contact between {a} and {b}"
                reason = "rapid move" if io.is_rapid else "spindle OFF"
                return "CRITICAL", f"Crash between {a} and {b} ({reason})"
            if policy in ("PROCESS_WHEN_PROBE_ARMED", "PROBE_CONTACT_WHEN_ARMED"):
                if a in armed_ids or b in armed_ids:
                    return "GUARD_TRIP", f"Armed probe contact between {a} and {b}"
                return "CRITICAL", f"Unarmed probe crash between {a} and {b}"
            if policy == "PROCESS_WHEN_BENDING":
                if io.is_bending and not io.is_rapid:
                    return "PROCESS", f"Valid bending contact between {a} and {b}"
                return "CRITICAL", f"Non-bending interference between {a} and {b}"
            if policy == "GUARD_TRIP_WHEN_AOPD_ACTIVE":
                if io.aopd_active:
                    return "GUARD_TRIP", f"AOPD laser curtain obstructed by {a}/{b}"
                return None, "IGNORE"

        # No explicit rule -> apply ignore_adjacent then default policy
        if self.manifest.collision_rules.ignore_adjacent:
            pair_key = frozenset((a, b))
            if pair_key in self._adjacent_pairs or pair_key in dynamic_adjacent:
                return None, "IGNORE"

        default_pol = self.manifest.collision_rules.default
        if default_pol == "IGNORE":
            return None, "IGNORE"
        if default_pol == "ADVISORY":
            return "ADVISORY", f"Default advisory contact between {a} and {b}"
        # CRITICAL or FATAL_CRASH
        return "CRITICAL", f"Collision between {a} and {b}"

    def _compute_watchlist_clearance(
        self,
        a: str,
        b: str,
        solid_a: LinkSolid,
        pose_a: np.ndarray,
        solid_b: LinkSolid,
        pose_b: np.ndarray,
        overlap_point: Optional[Tuple[float, float, float]],
    ) -> ClearanceMeasurement:
        """Compute minimum clearance via cached local cKDTree + exact pruned triangle refinement."""
        if overlap_point is not None:
            return ClearanceMeasurement(
                a=a,
                b=b,
                distance_mm=0.0,
                point_a=overlap_point,
                point_b=overlap_point,
            )

        rot_a, trans_a = pose_a[:3, :3], pose_a[:3, 3]
        rot_b, trans_b = pose_b[:3, :3], pose_b[:3, 3]

        # Exploit SE(3) rigid-motion distance invariance: query cached local cKDTree
        # of body A with body B's points transformed into A's local frame.
        tree_a = self._local_kdtrees.get(a)
        if tree_a is None:
            tree_a = cKDTree(solid_a.surface_points)
            self._local_kdtrees[a] = tree_a

        t_b_in_a = _invert_orthonormal(pose_a) @ pose_b
        pts_b_in_a = solid_b.surface_points @ t_b_in_a[:3, :3].T + t_b_in_a[:3, 3]

        dists, idxs = tree_a.query(pts_b_in_a, k=1)
        best_j = int(np.argmin(dists))
        best_i = int(idxs[best_j])

        best_d = float(dists[best_j])
        best_pa = rot_a @ solid_a.surface_points[best_i] + trans_a
        best_pb = rot_b @ solid_b.surface_points[best_j] + trans_b

        # Exact sphere-pruned Ericson triangle refinement for flat facing surfaces
        tc_a = self._local_tri_caches.get(a)
        if tc_a is None:
            tc_a = _build_triangle_cache(solid_a)
            self._local_tri_caches[a] = tc_a
        ref_a = _refine_closest_point_pruned(tc_a, pts_b_in_a[best_j], best_d)
        if ref_a is not None:
            cp_a_local, d_a = ref_a
            best_d = d_a
            best_pa = rot_a @ cp_a_local + trans_a

        tc_b = self._local_tri_caches.get(b)
        if tc_b is None:
            tc_b = _build_triangle_cache(solid_b)
            self._local_tri_caches[b] = tc_b
        pa_in_b = rot_b.T @ (best_pa - trans_b)
        ref_b = _refine_closest_point_pruned(tc_b, pa_in_b, best_d)
        if ref_b is not None:
            cp_b_local, d_b = ref_b
            best_d = d_b
            best_pb = rot_b @ cp_b_local + trans_b

        return ClearanceMeasurement(
            a=a,
            b=b,
            distance_mm=max(0.0, best_d),
            point_a=(float(best_pa[0]), float(best_pa[1]), float(best_pa[2])),
            point_b=(float(best_pb[0]), float(best_pb[1]), float(best_pb[2])),
        )

    def check(
        self,
        kinematic_state: KinematicState,
        io_state: Optional[ProcessIOState] = None,
        *,
        extra_poses: Optional[Mapping[str, np.ndarray]] = None,
    ) -> CollisionReport:
        """Run broadphase AABB, exact manifold3d overlaps, watchlist clearances, and skew checks."""
        io = io_state if io_state is not None else ProcessIOState()
        extra = extra_poses or {}
        armed_ids = self._armed_body_ids(io)

        # Assemble active bodies: (body_id -> (LinkSolid, world_pose))
        active_bodies: Dict[str, Tuple[LinkSolid, np.ndarray]] = {}
        link_poses = kinematic_state.link_poses
        for link_id, solid in self._static_solids.items():
            pose = link_poses.get(link_id)
            if pose is not None:
                active_bodies[link_id] = (solid, pose)

        dynamic_adjacent: Set[FrozenSet[str]] = set()
        if self._dynamic_solids:
            mount_poses = kinematic_state.mount_poses
            mounts = self.manifest.mounts
            for body_id, (solid, mount_name) in self._dynamic_solids.items():
                if body_id in extra:
                    pose = np.asarray(extra[body_id], dtype=np.float64)
                elif mount_name is not None and mount_name in mount_poses:
                    pose = mount_poses[mount_name]
                    mount_spec = mounts.get(mount_name)
                    if mount_spec is not None:
                        dynamic_adjacent.add(frozenset((body_id, mount_spec.parent_link)))
                else:
                    pose = np.eye(4, dtype=np.float64)
                active_bodies[body_id] = (solid, pose)

        # Precompute world AABBs via allocation-free Arvo transform
        world_aabbs: Dict[str, Tuple[float, float, float, float, float, float]] = {
            bid: _compute_world_aabb_tuple(solid.local_center, solid.local_half_extents, pose)
            for bid, (solid, pose) in active_bodies.items()
        }

        # Lazy cache of world-transformed manifold3d.Manifold per active body
        world_manifolds: Dict[str, m3d.Manifold] = {}

        def get_world_manifold(bid: str) -> m3d.Manifold:
            mf = world_manifolds.get(bid)
            if mf is None:
                solid, pose = active_bodies[bid]
                mf = solid.manifold.transform(pose[:3, :])
                world_manifolds[bid] = mf
            return mf

        events: List[CollisionEvent] = []
        overlap_centroids: Dict[FrozenSet[str], Tuple[float, float, float]] = {}

        # 1. Pairwise broadphase AABB -> exact manifold3d intersection volume
        body_ids = list(active_bodies.keys())
        n_bodies = len(body_ids)
        for i in range(n_bodies):
            a = body_ids[i]
            aabb_a = world_aabbs[a]
            for j in range(i + 1, n_bodies):
                b = body_ids[j]
                if not _aabb_tuples_overlap(aabb_a, world_aabbs[b]):
                    continue
                level, msg = self._classify_pair_policy(a, b, io, armed_ids, dynamic_adjacent)
                if level is None:
                    continue

                hit, vol, centroid = compute_manifold_overlap(
                    get_world_manifold(a),
                    get_world_manifold(b),
                )
                if hit:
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

        # 2. Watchlist minimum clearance (cKDTree) + proximity ADVISORY
        clearances: List[ClearanceMeasurement] = []
        advisory_threshold = float(self.manifest.collision_rules.advisory_threshold_mm)

        for a, b in self.manifest.collision_rules.watchlist:
            if a not in active_bodies or b not in active_bodies:
                continue
            pair_key = frozenset((a, b))
            overlap_pt = overlap_centroids.get(pair_key)
            if overlap_pt is None and _aabb_tuples_overlap(world_aabbs[a], world_aabbs[b]):
                hit, _vol, centroid = compute_manifold_overlap(
                    get_world_manifold(a),
                    get_world_manifold(b),
                )
                if hit and centroid is not None:
                    overlap_pt = centroid

            solid_a, pose_a = active_bodies[a]
            solid_b, pose_b = active_bodies[b]
            cm = self._compute_watchlist_clearance(
                a, b, solid_a, pose_a, solid_b, pose_b, overlap_pt
            )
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

        # 3. Dual-gantry Y1/Y2 skew warnings & critical faults from KinematicState
        if kinematic_state.skew_faults:
            for fault_code in kinematic_state.skew_faults:
                skew_val = (
                    abs(kinematic_state.y1_y2_skew_mm)
                    if kinematic_state.y1_y2_skew_mm is not None
                    else 0.0
                )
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
        elif kinematic_state.skew_warnings:
            for warn_msg in kinematic_state.skew_warnings:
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
