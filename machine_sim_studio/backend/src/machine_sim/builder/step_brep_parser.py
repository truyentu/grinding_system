"""ISO-10303-21 B-Rep & Attribute Adjacency Graph (AAG) parser (`kb/01`)."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

from machine_sim.builder.cad_importer import UNIT_TO_MM, detect_brep_unit

_ENTITY_RE = re.compile(r"#(\d+)\s*=\s*([^;]+);", re.DOTALL)
_REF_RE = re.compile(r"#(\d+)")
_NUM_RE = re.compile(r"[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[Ee][+-]?\d+)?")
_PROD_RE = re.compile(r"PRODUCT\s*\(\s*'([^']*)'\s*,\s*'([^']*)'", re.IGNORECASE)


@dataclass
class HoleLoop3D:
    pts_3d: np.ndarray
    center_3d: np.ndarray
    normal_3d: np.ndarray
    is_circle: bool
    diameter_mm: float
    is_countersink: bool = False
    outer_diameter_mm: float = 0.0
    cone_angle_deg: float = 90.0


@dataclass
class BrepFace:
    face_id: int
    surf_type: str
    normal: np.ndarray
    origin: np.ndarray
    radius_mm: float
    cone_half_angle_deg: float
    outer_pts: np.ndarray
    inner_loops: List[HoleLoop3D] = field(default_factory=list)
    edge_ids: List[int] = field(default_factory=list)
    area: float = 0.0
    centroid: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))


@dataclass
class AagEdge:
    f1: int
    f2: int
    edge_id: int
    dihedral_deg: float
    dihedral_type: str
    length_mm: float


@dataclass
class StepBrepModel:
    unit: str
    unit_scale_mm: float
    part_name: str
    solid_count: int
    faces: List[BrepFace]
    aag_edges: List[AagEdge]
    cylindrical_radii_mm: List[float]
    countersinks: List[HoleLoop3D]
    cyl_surfaces: List[Tuple[np.ndarray, np.ndarray, float, str]] = field(default_factory=list)


def _refs(body: str) -> List[int]:
    return [int(m.group(1)) for m in _REF_RE.finditer(body)]


def _parse_vec3(ents: Dict[int, str], prefix: str, scale: float) -> Dict[int, np.ndarray]:
    out: Dict[int, np.ndarray] = {}
    for eid, body in ents.items():
        if not body.upper().startswith(prefix):
            continue
        lp, rp = body.rfind("("), body.rfind(")")
        if lp < 0 or rp <= lp:
            continue
        nums = _NUM_RE.findall(body[lp + 1 : rp])
        if len(nums) >= 3:
            vec = np.array([float(nums[0]), float(nums[1]), float(nums[2])], dtype=np.float64)
            if np.all(np.isfinite(vec)):
                out[eid] = vec * scale
    return out


def _circle_pts(origin: np.ndarray, axis: np.ndarray, ref_x: np.ndarray, radius: float, n: int = 24) -> np.ndarray:
    z = axis / max(1e-9, float(np.linalg.norm(axis)))
    x = ref_x - float(np.dot(ref_x, z)) * z
    if float(np.linalg.norm(x)) < 1e-6:
        cand = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
        x = cand - float(np.dot(cand, z)) * z
    x /= max(1e-9, float(np.linalg.norm(x)))
    y = np.cross(z, x)
    ang = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    return origin[None, :] + radius * (np.cos(ang)[:, None] * x[None, :] + np.sin(ang)[:, None] * y[None, :])


def _poly_area_centroid(pts: np.ndarray) -> Tuple[float, np.ndarray]:
    if len(pts) < 3:
        return 0.0, (pts.mean(axis=0) if len(pts) > 0 else np.zeros(3, dtype=np.float64))
    cr = np.cross(pts[1:-1] - pts[0], pts[2:] - pts[0])
    return 0.5 * float(np.linalg.norm(cr.sum(axis=0))), pts.mean(axis=0)


def _detect_countersinks(cones: List[Tuple[np.ndarray, np.ndarray, float, float]], cyls: List[Tuple[np.ndarray, np.ndarray, float]]) -> List[HoleLoop3D]:
    out: List[HoleLoop3D] = []
    for co, cax, crad, chang in cones:
        best_r = None
        for yo, yax, yrad in cyls:
            if abs(float(np.dot(cax, yax))) > 0.995:
                d_perp = float(np.linalg.norm((yo - co) - float(np.dot(yo - co, cax)) * cax))
                if d_perp < 0.25 and 0.5 <= yrad <= max(crad + 12.0, 25.0):
                    best_r = yrad if best_r is None else min(best_r, yrad)
        if best_r is not None:
            outer_d = round(2.0 * max(crad, best_r + 1.5), 3)
            c_pts = _circle_pts(co, cax, np.array([1.0, 0.0, 0.0]), best_r)
            out.append(HoleLoop3D(c_pts, co, cax, True, round(2.0 * best_r, 3), True, outer_d, round(2.0 * chang, 2)))
    return out


def parse_step_brep(raw_bytes: bytes, fallback_name: str = "STEP_PART") -> StepBrepModel:
    """Parse ISO-10303-21 text into exact `StepBrepModel` with AAG & countersink holes."""
    text = raw_bytes.decode("latin-1", errors="ignore")
    unit = detect_brep_unit(raw_bytes, ".step")
    scale = float(UNIT_TO_MM.get(unit, 1.0))

    part_name = fallback_name
    pm = _PROD_RE.search(text)
    if pm and pm.group(2).strip() and pm.group(2).strip().lower() != "part":
        part_name = pm.group(2).strip()

    ents = {int(m.group(1)): " ".join(m.group(2).split()) for m in _ENTITY_RE.finditer(text)}
    pts, dirs = _parse_vec3(ents, "CARTESIAN_POINT", scale), _parse_vec3(ents, "DIRECTION", 1.0)
    verts = {k: r[0] for k, b in ents.items() if b.upper().startswith("VERTEX_POINT") and (r := _refs(b))}
    solid_count = sum(1 for b in ents.values() if b.upper().startswith("MANIFOLD_SOLID_BREP"))

    axes: Dict[int, Tuple[np.ndarray, np.ndarray, np.ndarray]] = {}
    for eid, b in ents.items():
        if b.upper().startswith("AXIS2_PLACEMENT_3D") and len(r := _refs(b)) >= 2 and r[0] in pts and r[1] in dirs:
            dn = float(np.linalg.norm(dirs[r[1]]))
            if dn > 1e-9:
                axes[eid] = (pts[r[0]], dirs[r[1]] / dn, dirs.get(r[2], np.array([1.0, 0.0, 0.0])) if len(r) >= 3 else np.array([1.0, 0.0, 0.0]))

    circles: Dict[int, Tuple[np.ndarray, np.ndarray, np.ndarray, float]] = {}
    for eid, b in ents.items():
        if b.upper().startswith("CIRCLE") and (r := _refs(b)) and r[0] in axes and (nums := _NUM_RE.findall(b.split(",")[-1])):
            o, ax, rx = axes[r[0]]
            circles[eid] = (o, ax, rx, float(nums[-1]) * scale)

    edges: Dict[int, Tuple[int, int, Optional[int]]] = {}
    for eid, b in ents.items():
        if b.upper().startswith("EDGE_CURVE") and len(r := _refs(b)) >= 2 and r[0] in verts and r[1] in verts:
            edges[eid] = (verts[r[0]], verts[r[1]], r[2] if len(r) >= 3 else None)

    oedges: Dict[int, Tuple[int, int, int, Optional[int]]] = {}
    for eid, b in ents.items():
        if b.upper().startswith("ORIENTED_EDGE") and (r := _refs(b)) and r[-1] in edges:
            p1, p2, geom = edges[r[-1]]
            oedges[eid] = (p2, p1, r[-1], geom) if b.upper().endswith(".F.)") else (p1, p2, r[-1], geom)

    loops = {k: _refs(b) for k, b in ents.items() if b.upper().startswith("EDGE_LOOP")}
    bounds: Dict[int, Tuple[bool, int]] = {}
    for eid, b in ents.items():
        up = b.upper()
        if (up.startswith("FACE_OUTER_BOUND") or up.startswith("FACE_BOUND")) and (r := _refs(b)):
            bounds[eid] = (up.startswith("FACE_OUTER_BOUND"), r[0])

    surfs: Dict[int, Tuple[str, np.ndarray, np.ndarray, float, float]] = {}
    cyl_radii: List[float] = []
    cones: List[Tuple[np.ndarray, np.ndarray, float, float]] = []
    cyls: List[Tuple[np.ndarray, np.ndarray, float]] = []
    cyl_meta: List[Tuple[np.ndarray, np.ndarray, float, str]] = []
    for eid, b in ents.items():
        up = b.upper()
        r = _refs(b)
        if not r or r[0] not in axes:
            continue
        o, ax, _ = axes[r[0]]
        if up.startswith("PLANE"):
            surfs[eid] = ("PLANE", ax, o, 0.0, 0.0)
        elif up.startswith("CYLINDRICAL_SURFACE") and (nums := _NUM_RE.findall(b.split(",")[-1])):
            rad = abs(float(nums[-1])) * scale
            surfs[eid] = ("CYLINDER", ax, o, rad, 0.0)
            tag = "hole" if ("HOLE" in up or "COUNTERSINK" in up) else ("fillet" if ("BEND" in up or "FILLET" in up) else "")
            if 0.05 <= rad <= 500.0 and tag != "hole":
                cyl_radii.append(round(rad, 5))
            cyls.append((o, ax, rad))
            cyl_meta.append((o, ax, rad, tag))
        elif up.startswith("CONICAL_SURFACE") and len(parts := b.split(",")) >= 4:
            n1, n2 = _NUM_RE.findall(parts[-2]), _NUM_RE.findall(parts[-1])
            if n1 and n2:
                rad, ang_d = abs(float(n1[-1])) * scale, math.degrees(abs(float(n2[-1])))
                surfs[eid] = ("CONE", ax, o, rad, ang_d)
                cones.append((o, ax, rad, ang_d))

    faces: List[BrepFace] = []
    edge_to_faces: Dict[int, List[int]] = {}
    for eid, b in ents.items():
        if not b.upper().startswith("ADVANCED_FACE") or len(refs := _refs(b)) < 2 or refs[-1] not in surfs:
            continue
        stype, ax, org, rad, cang = surfs[refs[-1]]
        normal = ax if (stype != "PLANE" or not b.upper().endswith(".F.)")) else -ax
        outer_pts_list: List[np.ndarray] = []
        inner_loops: List[HoleLoop3D] = []
        f_edges: List[int] = []

        for bid in refs[:-1]:
            if bid not in bounds:
                continue
            is_outer, lid = bounds[bid]
            oe_ids = loops.get(lid, [])
            l_pts: List[np.ndarray] = []
            c_hit = None
            for oe in oe_ids:
                if oe in oedges:
                    p1, _, ec_id, geom_id = oedges[oe]
                    f_edges.append(ec_id)
                    if geom_id in circles and len(oe_ids) <= 2:
                        c_hit = circles[geom_id]
                    elif p1 in pts:
                        l_pts.append(pts[p1])
            if c_hit is not None:
                arr = _circle_pts(*c_hit)
                if is_outer and not outer_pts_list:
                    outer_pts_list = list(arr)
                elif not is_outer:
                    inner_loops.append(HoleLoop3D(arr, c_hit[0], c_hit[1], True, round(2.0 * c_hit[3], 3)))
            elif len(l_pts) >= 3:
                arr = np.asarray(l_pts, dtype=np.float64)
                if is_outer and not outer_pts_list:
                    outer_pts_list = list(arr)
                elif not is_outer:
                    c_pt = arr.mean(axis=0)
                    inner_loops.append(HoleLoop3D(arr, c_pt, normal, False, round(float(np.max(np.linalg.norm(arr - c_pt, axis=1)) * 2.0), 3)))

        outer_arr = np.asarray(outer_pts_list, dtype=np.float64) if outer_pts_list else np.zeros((0, 3))
        area, cent = _poly_area_centroid(outer_arr)
        f_idx = len(faces)
        faces.append(BrepFace(f_idx, stype, normal, org, rad, cang, outer_arr, inner_loops, f_edges, area, cent))
        for ec_id in set(f_edges):
            edge_to_faces.setdefault(ec_id, []).append(f_idx)

    aag_edges: List[AagEdge] = []
    seen_pairs: set[Tuple[int, int]] = set()
    for ec_id, fids in edge_to_faces.items():
        if len(fids) != 2 or (pair := (min(fids), max(fids))) in seen_pairs:
            continue
        seen_pairs.add(pair)
        f1, f2 = pair
        n1, n2 = faces[f1].normal, faces[f2].normal
        ang = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(n1, n2))))))
        p1_id, p2_id, _ = edges.get(ec_id, (0, 0, None))
        elen = float(np.linalg.norm(pts[p1_id] - pts[p2_id])) if (p1_id in pts and p2_id in pts) else 0.0
        dtype = "SMOOTH_G1" if ang < 3.0 else ("CONVEX" if float(np.dot(n1, faces[f2].centroid - faces[f1].centroid)) < 0 else "CONCAVE")
        aag_edges.append(AagEdge(f1, f2, ec_id, round(ang, 3), dtype, round(elen, 4)))

    return StepBrepModel(
        unit, scale, part_name, max(1, solid_count), faces, aag_edges,
        sorted(set(cyl_radii)), _detect_countersinks(cones, cyls), cyl_meta,
    )
