"""Watertight 3D solid builder (manifold3d + trimesh) and binary glTF exporter.

Implements ADR-002 and frozen v1.1 geometry primitives:
- box
- cylinder (centered along +Z)
- revolved_profile (auto-CCW 2D (r, z) polygon, preserving abrasive_segments)
- extruded_profile (auto-CCW 2D (x, y) polygon, centered along Z)
- mesh (.stl/.glb loader with convex-hull fallback for non-watertight inputs)
- workpiece blank solid with collet stickout
- glTF 2.0 binary (.glb) export
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple, Union

import manifold3d as m3d
import numpy as np
import trimesh

from machine_sim.core.kinematic_tree import make_origin_transform
from machine_sim.core.manifest_schema import (
    BoxGeometrySpec,
    CylinderGeometrySpec,
    ExtrudedProfileGeometrySpec,
    GeometrySpec,
    LinkSpec,
    MeshGeometrySpec,
    RevolvedProfileGeometrySpec,
)


@dataclass
class LinkSolid:
    """Watertight geometric representation of a machine link or workpiece."""

    manifold: m3d.Manifold
    trimesh: trimesh.Trimesh
    surface_points: np.ndarray
    color_hex: str = "#8899aa"
    abrasive_segments: List[Tuple[int, int]] = field(default_factory=list)
    visual_trimesh: Optional[trimesh.Trimesh] = field(default=None, repr=False)
    was_repaired_or_shelled: bool = False
    _cached_local_bounds: Optional[np.ndarray] = field(default=None, init=False, repr=False)
    _cached_local_center: Optional[np.ndarray] = field(default=None, init=False, repr=False)
    _cached_local_half_extents: Optional[np.ndarray] = field(default=None, init=False, repr=False)

    @property
    def volume_mm3(self) -> float:
        return float(self.manifold.volume())

    @property
    def is_watertight(self) -> bool:
        return bool(self.trimesh.is_watertight and not self.manifold.is_empty())

    def _ensure_bounds_cache(self) -> None:
        if self._cached_local_bounds is None:
            b = np.asarray(self.trimesh.bounds, dtype=np.float64)
            self._cached_local_bounds = b
            self._cached_local_center = 0.5 * (b[0] + b[1])
            self._cached_local_half_extents = 0.5 * (b[1] - b[0])

    @property
    def local_bounds(self) -> np.ndarray:
        """Axis-aligned local bounding box as shape (2, 3) float64 [min, max]."""
        self._ensure_bounds_cache()
        assert self._cached_local_bounds is not None
        return self._cached_local_bounds

    @property
    def local_center(self) -> np.ndarray:
        """Center point (3,) of local AABB for Arvo's O(1) world AABB transform."""
        self._ensure_bounds_cache()
        assert self._cached_local_center is not None
        return self._cached_local_center

    @property
    def local_half_extents(self) -> np.ndarray:
        """Half-extents (3,) of local AABB for Arvo's O(1) world AABB transform."""
        self._ensure_bounds_cache()
        assert self._cached_local_half_extents is not None
        return self._cached_local_half_extents


def _parse_hex_rgba_uint8(color_hex: str) -> np.ndarray:
    """Parse '#RRGGBB' or '#RRGGBBAA' into uint8 RGBA array."""
    raw = color_hex.strip().lstrip("#")
    if len(raw) == 6:
        r = int(raw[0:2], 16)
        g = int(raw[2:4], 16)
        b = int(raw[4:6], 16)
        a = 255
        return np.array([r, g, b, a], dtype=np.uint8)
    if len(raw) == 8:
        r = int(raw[0:2], 16)
        g = int(raw[2:4], 16)
        b = int(raw[4:6], 16)
        a = int(raw[6:8], 16)
        return np.array([r, g, b, a], dtype=np.uint8)
    return np.array([136, 153, 170, 255], dtype=np.uint8)


def _signed_area_2d(points: Sequence[Tuple[float, float]]) -> float:
    n = len(points)
    area2 = 0.0
    for i in range(n):
        x0, y0 = points[i]
        x1, y1 = points[(i + 1) % n]
        area2 += x0 * y1 - x1 * y0
    return 0.5 * area2


def _normalize_polygon_ccw(
    points: Sequence[Tuple[float, float]],
    label: str,
) -> List[Tuple[float, float]]:
    pts = [(float(p[0]), float(p[1])) for p in points]
    if len(pts) > 3 and abs(pts[0][0] - pts[-1][0]) < 1e-12 and abs(pts[0][1] - pts[-1][1]) < 1e-12:
        pts = pts[:-1]
    if len(pts) < 3:
        raise ValueError(f"{label} requires at least 3 distinct vertices")
    area = _signed_area_2d(pts)
    if abs(area) <= 1e-12:
        raise ValueError(f"{label} polygon is degenerate (signed area == 0)")
    if area < 0.0:
        pts.reverse()
    return pts


def manifold_to_trimesh(manifold: m3d.Manifold, color_hex: str = "#8899aa") -> trimesh.Trimesh:
    """Convert a manifold3d.Manifold into a watertight float64 trimesh.Trimesh."""
    if manifold.is_empty():
        raise ValueError("Cannot convert an empty manifold3d.Manifold to trimesh")
    m_mesh = manifold.to_mesh64()
    verts = np.asarray(m_mesh.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(m_mesh.tri_verts, dtype=np.int64)
    tm = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    if tm.volume < 0.0:
        tm.invert()
    rgba = _parse_hex_rgba_uint8(color_hex)
    tm.visual.face_colors = np.tile(rgba, (len(tm.faces), 1))
    return tm


def sample_surface_points(
    tm: trimesh.Trimesh,
    n_samples: int = 256,
    seed: int = 42,
) -> np.ndarray:
    """Deterministically sample dense surface points for fast cKDTree clearance queries."""
    parts: List[np.ndarray] = [
        np.asarray(tm.vertices, dtype=np.float64),
        np.asarray(tm.triangles_center, dtype=np.float64),
    ]
    areas = np.asarray(tm.area_faces, dtype=np.float64)
    total_area = float(np.sum(areas))
    if n_samples > 0 and total_area > 0.0 and len(areas) > 0:
        rng = np.random.default_rng(seed)
        probs = areas / total_area
        face_idx = rng.choice(len(areas), size=n_samples, p=probs)
        u = rng.random(n_samples)
        v = rng.random(n_samples)
        flip = (u + v) > 1.0
        u[flip] = 1.0 - u[flip]
        v[flip] = 1.0 - v[flip]
        w = 1.0 - u - v
        tris = np.asarray(tm.triangles[face_idx], dtype=np.float64)
        sampled = (
            w[:, None] * tris[:, 0, :]
            + u[:, None] * tris[:, 1, :]
            + v[:, None] * tris[:, 2, :]
        )
        parts.append(sampled)
    return np.vstack(parts).astype(np.float64, copy=False)


def _trimesh_to_manifold_strict(tm: trimesh.Trimesh) -> Optional[m3d.Manifold]:
    """Attempt direct watertight conversion from trimesh to manifold3d.Manifold."""
    copy_tm = tm.copy()
    copy_tm.merge_vertices()
    if not copy_tm.is_watertight:
        return None
    if copy_tm.volume < 0.0:
        copy_tm.invert()
    m_in = m3d.Mesh(
        vert_properties=np.ascontiguousarray(copy_tm.vertices, dtype=np.float32),
        tri_verts=np.ascontiguousarray(copy_tm.faces, dtype=np.uint32),
    )
    m_in.merge()
    mf = m3d.Manifold(m_in)
    if mf.status() == m3d.Error.NoError and not mf.is_empty() and mf.volume() > 1e-9:
        return mf
    return None


def _extract_simple_boundary_loops(faces: np.ndarray) -> Optional[List[List[int]]]:
    """Extract oriented hole-cap boundary loops if boundary vertices are 2-manifold simple."""
    if len(faces) == 0:
        return None
    edges_dir = np.vstack([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    undir = np.sort(edges_dir, axis=1)
    _, inv, counts = np.unique(undir, axis=0, return_inverse=True, return_counts=True)
    if np.any(counts > 2):
        return None
    b_mask = counts[inv] == 1
    if not np.any(b_mask):
        return []

    b_edges = edges_dir[b_mask]
    # Reverse directed half-edge (v -> u) closes open boundary edge (u -> v) consistently
    next_map: Dict[int, int] = {}
    in_deg: Dict[int, int] = {}
    for u_raw, v_raw in b_edges:
        src, dst = int(v_raw), int(u_raw)
        if src in next_map:
            return None  # Non-simple pinch vertex
        next_map[src] = dst
        in_deg[dst] = in_deg.get(dst, 0) + 1

    if any(deg != 1 for deg in in_deg.values()) or len(in_deg) != len(next_map):
        return None

    visited: set[int] = set()
    loops: List[List[int]] = []
    for start in list(next_map.keys()):
        if start in visited:
            continue
        loop: List[int] = []
        curr = start
        while curr not in visited:
            visited.add(curr)
            loop.append(curr)
            nxt = next_map.get(curr)
            if nxt is None:
                return None
            curr = nxt
        if curr != start or len(loop) < 3:
            return None
        loops.append(loop)
    return loops


def _repair_small_boundary_holes_to_manifold(tm: trimesh.Trimesh) -> Optional[m3d.Manifold]:
    """Stitch localized missing-triangle CAD holes without filling large interior cavities."""
    work = tm.copy()
    work.merge_vertices()
    if len(work.faces) == 0:
        return None

    bmin, bmax = work.bounds
    bbox_diag = float(np.linalg.norm(bmax - bmin))
    if bbox_diag <= 1e-9:
        return None

    loops = _extract_simple_boundary_loops(np.asarray(work.faces, dtype=np.int64))
    if loops:
        all_small = True
        for lp in loops:
            pts_lp = np.asarray(work.vertices[lp], dtype=np.float64)
            lp_diag = float(np.linalg.norm(pts_lp.max(axis=0) - pts_lp.min(axis=0)))
            # Guard against capping large open mouths (e.g. open U-hood or un-capped tube ends)
            if len(lp) > 24 or (len(lp) > 4 and lp_diag > 0.48 * bbox_diag):
                all_small = False
                break

        if all_small:
            verts_list = [np.asarray(work.vertices, dtype=np.float64)]
            faces_list = [np.asarray(work.faces, dtype=np.int64)]
            next_v_idx = int(len(work.vertices))

            for lp in loops:
                k = len(lp)
                if k == 3:
                    faces_list.append(np.array([[lp[0], lp[1], lp[2]]], dtype=np.int64))
                elif k == 4:
                    v = work.vertices
                    d02 = float(np.linalg.norm(v[lp[0]] - v[lp[2]]))
                    d13 = float(np.linalg.norm(v[lp[1]] - v[lp[3]]))
                    if d02 <= d13:
                        faces_list.append(
                            np.array([[lp[0], lp[1], lp[2]], [lp[0], lp[2], lp[3]]], dtype=np.int64)
                        )
                    else:
                        faces_list.append(
                            np.array([[lp[0], lp[1], lp[3]], [lp[1], lp[2], lp[3]]], dtype=np.int64)
                        )
                else:
                    centroid = np.mean(work.vertices[lp], axis=0, keepdims=True)
                    verts_list.append(centroid)
                    c_idx = next_v_idx
                    next_v_idx += 1
                    fan = [[c_idx, lp[i], lp[(i + 1) % k]] for i in range(k)]
                    faces_list.append(np.array(fan, dtype=np.int64))

            patched = trimesh.Trimesh(
                vertices=np.vstack(verts_list),
                faces=np.vstack(faces_list),
                process=True,
            )
            mf_patched = _trimesh_to_manifold_strict(patched)
            if mf_patched is not None:
                return mf_patched

    # Fallback trimesh hole repair only if optional networkx is present and volume doesn't bloat
    try:
        tr_copy = tm.copy()
        tr_copy.merge_vertices()
        trimesh.repair.fix_winding(tr_copy)
        trimesh.repair.fix_normals(tr_copy)
        trimesh.repair.fill_holes(tr_copy)
        if tr_copy.is_watertight:
            mf_tr = _trimesh_to_manifold_strict(tr_copy)
            if mf_tr is not None:
                try:
                    hull_vol = float(tm.convex_hull.volume)
                except Exception:
                    hull_vol = 0.0
                if hull_vol <= 1e-9 or float(mf_tr.volume()) < 0.92 * hull_vol or len(tm.faces) <= 24:
                    return mf_tr
    except Exception:
        pass
    return None


def _extrude_open_shell_to_manifold(tm: trimesh.Trimesh) -> Optional[m3d.Manifold]:
    """Thicken an open zero-thickness sheet-metal CAD mesh into a watertight thin shell."""
    work = tm.copy()
    work.merge_vertices()
    if len(work.faces) == 0:
        return None
    if len(work.faces) > 1200:
        try:
            work = work.simplify_quadric_decimation(face_count=1200)
        except Exception:
            step = max(1, len(work.faces) // 1200)
            work = trimesh.Trimesh(
                vertices=work.vertices.copy(),
                faces=work.faces[::step].copy(),
                process=False,
            )

    bmin, bmax = work.bounds
    bbox_diag = float(np.linalg.norm(bmax - bmin))
    half_t = max(0.05, min(0.25, 0.004 * max(bbox_diag, 1.0)))

    tris = np.asarray(work.triangles, dtype=np.float64)
    if len(tris) == 0:
        return None
    ab = tris[:, 1, :] - tris[:, 0, :]
    ac = tris[:, 2, :] - tris[:, 0, :]
    normals = np.cross(ab, ac)
    norms = np.linalg.norm(normals, axis=1)
    valid = norms > 1e-11
    if not np.any(valid):
        return None

    tris_v = tris[valid]
    unit_n = normals[valid] / norms[valid, None]
    offsets = unit_n * half_t

    slabs: List[m3d.Manifold] = []
    for idx in range(len(tris_v)):
        tri = tris_v[idx]
        off = offsets[idx]
        pts6 = np.vstack([tri - off[None, :], tri + off[None, :]])
        slab = m3d.Manifold.hull_points(np.ascontiguousarray(pts6, dtype=np.float64))
        if not slab.is_empty():
            slabs.append(slab)

    if not slabs:
        return None

    chunk_size = 64
    current = slabs
    while len(current) > 1:
        next_level: List[m3d.Manifold] = []
        for i in range(0, len(current), chunk_size):
            batch = current[i : i + chunk_size]
            if len(batch) == 1:
                next_level.append(batch[0])
            else:
                next_level.append(m3d.Manifold.batch_boolean(batch, m3d.OpType.Add))
        current = next_level

    mf_shell = current[0]
    if mf_shell.status() == m3d.Error.NoError and not mf_shell.is_empty() and mf_shell.volume() > 1e-9:
        return mf_shell
    return None


def _build_manifold_from_trimesh_with_hull_fallback(tm: trimesh.Trimesh) -> m3d.Manifold:
    """Convert trimesh to watertight Manifold via strict -> hole-stitch -> thin-shell -> convex-hull ladder."""
    mf, _used_shell = _build_manifold_from_trimesh_preserving_cavities(tm)
    return mf


def _build_manifold_from_trimesh_preserving_cavities(
    tm: trimesh.Trimesh,
) -> Tuple[m3d.Manifold, bool]:
    """Return `(watertight_manifold, keep_original_visual_mesh)` per ADR-002 & ADR-008 (`DEF-03`)."""
    mf = _trimesh_to_manifold_strict(tm)
    if mf is not None:
        return mf, False

    mf_stitched = _repair_small_boundary_holes_to_manifold(tm)
    if mf_stitched is not None:
        return mf_stitched, False

    mf_shell = _extrude_open_shell_to_manifold(tm)
    if mf_shell is not None:
        return mf_shell, True

    # Ultimate fallback (ADR-002): watertight convex hull for degenerate point clouds
    hull_tm = tm.convex_hull
    mf_hull = _trimesh_to_manifold_strict(hull_tm)
    if mf_hull is not None:
        return mf_hull, True

    mf_points = m3d.Manifold.hull_points(
        np.ascontiguousarray(tm.vertices, dtype=np.float64)
    )
    if mf_points.is_empty() or mf_points.volume() <= 1e-9:
        raise ValueError("Failed to construct watertight manifold or convex hull from mesh")
    return mf_points, True


def _optional_geometry_origin_transform(geom: GeometrySpec) -> Optional[np.ndarray]:
    """Return 4x4 SE(3) local offset transform when geometry carries URDF visual origin metadata."""
    extra = getattr(geom, "model_extra", None) or {}
    ox_raw = extra.get("origin_xyz")
    or_raw = extra.get("origin_rpy")
    if ox_raw is None and or_raw is None:
        return None
    xyz = tuple(float(v) for v in (ox_raw if ox_raw is not None else (0.0, 0.0, 0.0)))
    rpy = tuple(float(v) for v in (or_raw if or_raw is not None else (0.0, 0.0, 0.0)))
    if len(xyz) != 3 or len(rpy) != 3:
        return None
    if all(abs(v) <= 1e-12 for v in xyz) and all(abs(v) <= 1e-12 for v in rpy):
        return None
    return make_origin_transform(xyz, rpy)


def _make_link_solid(
    manifold: m3d.Manifold,
    color_hex: str,
    abrasive_segments: Optional[Sequence[Tuple[int, int]]] = None,
    *,
    local_transform: Optional[np.ndarray] = None,
    visual_trimesh: Optional[trimesh.Trimesh] = None,
    was_repaired_or_shelled: bool = False,
) -> LinkSolid:
    if local_transform is not None:
        manifold = manifold.transform(local_transform[:3, :])
        if visual_trimesh is not None:
            visual_trimesh = visual_trimesh.copy()
            visual_trimesh.apply_transform(local_transform)
    if manifold.is_empty() or manifold.volume() <= 1e-9:
        raise ValueError("Constructed geometry manifold is empty or zero-volume")
    tm = manifold_to_trimesh(manifold, color_hex=color_hex)
    pts = sample_surface_points(tm)
    segs = [(int(a), int(b)) for a, b in (abrasive_segments or ())]
    return LinkSolid(
        manifold=manifold,
        trimesh=tm,
        surface_points=pts,
        color_hex=color_hex,
        abrasive_segments=segs,
        visual_trimesh=visual_trimesh,
        was_repaired_or_shelled=was_repaired_or_shelled,
    )


def build_link_solid(
    spec: Union[GeometrySpec, LinkSpec],
    base_dir: Optional[Union[str, Path]] = None,
) -> LinkSolid:
    """Build a watertight LinkSolid from a v1.1 GeometrySpec (or LinkSpec)."""
    geom: GeometrySpec = spec.geometry if isinstance(spec, LinkSpec) else spec
    local_tf = _optional_geometry_origin_transform(geom)

    if isinstance(geom, BoxGeometrySpec):
        mf = m3d.Manifold.cube(list(geom.size), center=True)
        return _make_link_solid(mf, color_hex=geom.color_hex, local_transform=local_tf)

    if isinstance(geom, CylinderGeometrySpec):
        mf = m3d.Manifold.cylinder(
            height=float(geom.length),
            radius_low=float(geom.radius),
            radius_high=float(geom.radius),
            circular_segments=int(geom.sections),
            center=True,
        )
        return _make_link_solid(mf, color_hex=geom.color_hex, local_transform=local_tf)

    if isinstance(geom, RevolvedProfileGeometrySpec):
        poly_ccw = _normalize_polygon_ccw(geom.profile_rz, "revolved_profile")
        cs = m3d.CrossSection([poly_ccw])
        if cs.is_empty():
            raise ValueError("revolved_profile produced an empty 2D CrossSection")
        mf = m3d.Manifold.revolve(
            cs,
            circular_segments=int(geom.sections),
            revolve_degrees=360.0,
        )
        return _make_link_solid(
            mf,
            color_hex=geom.color_hex,
            abrasive_segments=geom.abrasive_segments,
            local_transform=local_tf,
        )

    if isinstance(geom, ExtrudedProfileGeometrySpec):
        poly_ccw = _normalize_polygon_ccw(geom.profile_xy, "extruded_profile")
        cs = m3d.CrossSection([poly_ccw])
        if cs.is_empty():
            raise ValueError("extruded_profile produced an empty 2D CrossSection")
        mf = m3d.Manifold.extrude(cs, height=float(geom.extrude_depth))
        mf = mf.translate([0.0, 0.0, -0.5 * float(geom.extrude_depth)])
        return _make_link_solid(mf, color_hex=geom.color_hex, local_transform=local_tf)

    if isinstance(geom, MeshGeometrySpec):
        raw_path = Path(geom.uri)
        mesh_path = (Path(base_dir) / raw_path) if (base_dir is not None and not raw_path.is_absolute()) else raw_path
        if not mesh_path.is_file():
            raise FileNotFoundError(f"Mesh asset not found: {mesh_path}")
        loaded = trimesh.load(str(mesh_path), force="mesh")
        if isinstance(loaded, trimesh.Scene):
            tm = loaded.to_geometry()
        else:
            tm = loaded
        if not isinstance(tm, trimesh.Trimesh) or len(tm.faces) == 0:
            raise ValueError(f"Mesh asset '{mesh_path}' contains no triangular faces")

        extra = geom.model_extra or {}
        scale_xyz = extra.get("scale_xyz")
        if isinstance(scale_xyz, (list, tuple)) and len(scale_xyz) == 3:
            sx, sy, sz = float(scale_xyz[0]), float(scale_xyz[1]), float(scale_xyz[2])
            tm = tm.copy()
            tm.vertices = np.asarray(tm.vertices, dtype=np.float64) * np.array(
                [sx, sy, sz], dtype=np.float64
            )
            if sx * sy * sz < 0.0:
                tm.invert()
        elif geom.scale != 1.0:
            tm = tm.copy()
            tm.apply_scale(float(geom.scale))

        was_non_watertight = not bool(tm.is_watertight)
        mf, keep_visual_tm = _build_manifold_from_trimesh_preserving_cavities(tm)
        vis_tm = tm.copy() if keep_visual_tm else None
        return _make_link_solid(
            mf,
            color_hex=geom.color_hex,
            local_transform=local_tf,
            visual_trimesh=vis_tm,
            was_repaired_or_shelled=was_non_watertight,
        )

    raise TypeError(f"Unsupported geometry specification: {type(geom)!r}")


def build_workpiece_blank_solid(
    diameter_mm: float,
    length_mm: float,
    stickout_mm: Optional[float] = None,
    sections: int = 64,
    color_hex: str = "#b8c4d0",
) -> LinkSolid:
    """Build a cylindrical workpiece blank solid along +Z with collet stickout offset.

    The collet face lies at Z = 0:
    - Exposed workpiece stickout extends from Z = 0 to Z = +stickout_mm.
    - Clamped shank extends from Z = -(length_mm - stickout_mm) to Z = 0.
    """
    if diameter_mm <= 0.0 or length_mm <= 0.0:
        raise ValueError(
            f"diameter_mm ({diameter_mm}) and length_mm ({length_mm}) must be > 0"
        )
    actual_stickout = float(length_mm) if stickout_mm is None else float(stickout_mm)
    if actual_stickout <= 0.0 or actual_stickout > float(length_mm) + 1e-9:
        raise ValueError(
            f"stickout_mm ({actual_stickout}) must satisfy 0 < stickout_mm <= length_mm ({length_mm})"
        )

    radius = 0.5 * float(diameter_mm)
    z_min = -(float(length_mm) - actual_stickout)
    # m3d.Manifold.cylinder(center=False) spans z in [0, length_mm]
    mf = m3d.Manifold.cylinder(
        height=float(length_mm),
        radius_low=radius,
        radius_high=radius,
        circular_segments=int(sections),
        center=False,
    ).translate([0.0, 0.0, z_min])
    return _make_link_solid(mf, color_hex=color_hex)


def export_solid_to_glb(solid: LinkSolid) -> bytes:
    """Export a LinkSolid's mesh with PBR color to a binary glTF 2.0 (.glb) byte stream."""
    export_mesh = (
        solid.visual_trimesh.copy()
        if solid.visual_trimesh is not None
        else solid.trimesh.copy()
    )
    rgba_u8 = _parse_hex_rgba_uint8(solid.color_hex)
    rgba_f = (rgba_u8.astype(np.float64) / 255.0).tolist()
    material = trimesh.visual.material.PBRMaterial(
        baseColorFactor=rgba_f,
        metallicFactor=0.25,
        roughnessFactor=0.55,
        doubleSided=bool(solid.visual_trimesh is not None),
    )
    export_mesh.visual = trimesh.visual.TextureVisuals(material=material)
    exported = export_mesh.export(file_type="glb")
    if isinstance(exported, bytes):
        return exported
    return bytes(exported)
