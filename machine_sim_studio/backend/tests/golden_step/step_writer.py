"""Deterministic ISO-10303-21 AP214 `.STEP` B-Rep writer for the Golden STEP Benchmark Suite."""

from __future__ import annotations

import math
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import manifold3d as m3d
import numpy as np


class StepBuilder:
    """Low-level ISO-10303-21 AP214 entity emitter (mm or inch)."""

    def __init__(self, part_name: str, unit: str = "mm") -> None:
        self.part_name = part_name
        self.unit = unit
        self.eid = 30
        self.lines: List[str] = [
            "ISO-10303-21;",
            "HEADER;",
            f"FILE_DESCRIPTION(('Pressbrake Golden STEP Benchmark: {part_name}'),'2;1');",
            f"FILE_NAME('{part_name}.step','2026-12-07T00:00:00',('PB'),('PB'),'PB','PB','');",
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));",
            "ENDSEC;",
            "DATA;",
            "#1 = APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#2);",
            "#2 = APPLICATION_CONTEXT('core data for automotive mechanical design processes');",
            "#3 = SHAPE_DEFINITION_REPRESENTATION(#4,#10);",
            "#4 = PRODUCT_DEFINITION_SHAPE('','',#5);",
            "#5 = PRODUCT_DEFINITION('design','',#6,#9);",
            "#6 = PRODUCT_DEFINITION_FORMATION('','',#7);",
            f"#7 = PRODUCT('{part_name}','{part_name}','',(#8));",
            "#8 = PRODUCT_CONTEXT('',#2,'mechanical');",
            "#9 = PRODUCT_DEFINITION_CONTEXT('part definition',#2,'design');",
            "#10 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#20),#11);",
            "#11 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#15)) "
            "GLOBAL_UNIT_ASSIGNED_CONTEXT((#12,#13,#14)) REPRESENTATION_CONTEXT('Context3D','3D') );",
        ]
        if unit == "inch":
            self.lines.extend([
                "#12 = ( CONVERSION_BASED_UNIT('INCH',#16) LENGTH_UNIT() NAMED_UNIT(#17) );",
                "#16 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#18);",
                "#17 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);",
                "#18 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );",
            ])
        else:
            self.lines.append("#12 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );")
        self.lines.extend([
            "#13 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );",
            "#14 = ( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );",
            "#15 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-05),#12,'distance_accuracy_value','');",
        ])

    def add(self, expr: str) -> int:
        self.eid += 1
        self.lines.append(f"#{self.eid} = {expr};")
        return self.eid

    def finish(self, face_ids: Sequence[int]) -> str:
        sh = self.add(f"CLOSED_SHELL('',({','.join(f'#{f}' for f in face_ids)}))")
        self.lines.append(f"#20 = MANIFOLD_SOLID_BREP('{self.part_name}',#{sh});")
        self.lines.append("ENDSEC;")
        self.lines.append("END-ISO-10303-21;")
        return "\n".join(self.lines) + "\n"


def _make_line_edge(
    sb: StepBuilder,
    v_ids: Dict[int, int],
    pts: np.ndarray,
    edge_cache: Dict[Tuple[int, int], int],
    i0: int,
    i1: int,
) -> Tuple[int, bool]:
    key = (min(i0, i1), max(i0, i1))
    if key in edge_cache:
        return edge_cache[key], (i0 < i1)
    p0, p1 = pts[key[0]], pts[key[1]]
    dv = p1 - p0
    ln = max(1e-9, float(np.linalg.norm(dv)))
    u = dv / ln
    cp = sb.add(f"CARTESIAN_POINT('',({p0[0]:.6f},{p0[1]:.6f},{p0[2]:.6f}))")
    dr = sb.add(f"DIRECTION('',({u[0]:.6f},{u[1]:.6f},{u[2]:.6f}))")
    vc = sb.add(f"VECTOR('',#{dr},1.)")
    line_id = sb.add(f"LINE('',#{cp},#{vc})")
    ec = sb.add(f"EDGE_CURVE('',#{v_ids[key[0]]},#{v_ids[key[1]]},#{line_id},.T.)")
    edge_cache[key] = ec
    return ec, (i0 < i1)


def _extract_planar_loops(
    verts: np.ndarray, faces_idx: np.ndarray
) -> List[Tuple[np.ndarray, List[List[int]]]]:
    """Merge coplanar adjacent triangles into exact polygonal outer + inner hole boundary loops."""
    v0 = verts[faces_idx[:, 0]]
    v1 = verts[faces_idx[:, 1]]
    v2 = verts[faces_idx[:, 2]]
    cr = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(cr, axis=1)
    valid = norms > 1e-9
    faces_idx = faces_idx[valid]
    fn = cr[valid] / norms[valid, None]
    fc = (v0[valid] + v1[valid] + v2[valid]) / 3.0

    # Group triangles sharing a directed half-edge reverse pair with same plane normal/offset
    edge_tris: Dict[Tuple[int, int], List[int]] = {}
    for ti, tri in enumerate(faces_idx):
        for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
            edge_tris.setdefault((min(int(a), int(b)), max(int(a), int(b))), []).append(ti)

    n_f = len(faces_idx)
    visited = np.zeros(n_f, dtype=bool)
    out_planes: List[Tuple[np.ndarray, List[List[int]]]] = []

    for seed in range(n_f):
        if visited[seed]:
            continue
        n0 = fn[seed]
        d0 = float(np.dot(n0, fc[seed]))
        comp: List[int] = []
        stack = [seed]
        visited[seed] = True
        while stack:
            cur = stack.pop()
            comp.append(cur)
            tri = faces_idx[cur]
            for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
                for nb in edge_tris[(min(int(a), int(b)), max(int(a), int(b)))]:
                    if not visited[nb] and float(np.dot(fn[nb], n0)) > 0.9998:
                        if abs(float(np.dot(n0, fc[nb])) - d0) < 1e-3:
                            visited[nb] = True
                            stack.append(nb)

        # Boundary half-edges of this coplanar patch (not cancelled by opposite half-edge inside comp)
        dir_edges: Dict[Tuple[int, int], int] = {}
        for ti in comp:
            tri = faces_idx[ti]
            for a, b in ((int(tri[0]), int(tri[1])), (int(tri[1]), int(tri[2])), (int(tri[2]), int(tri[0]))):
                if (b, a) in dir_edges and dir_edges[(b, a)] > 0:
                    dir_edges[(b, a)] -= 1
                    if dir_edges[(b, a)] == 0:
                        del dir_edges[(b, a)]
                else:
                    dir_edges[(a, b)] = dir_edges.get((a, b), 0) + 1

        # Chain directed boundary half-edges into closed loops
        nxt_map: Dict[int, List[int]] = {}
        for a, b in dir_edges:
            nxt_map.setdefault(a, []).append(b)
        loops: List[List[int]] = []
        while nxt_map:
            start_v = next(iter(nxt_map))
            loop = [start_v]
            cur_v = start_v
            for _ in range(len(dir_edges) + 4):
                cands = nxt_map.get(cur_v)
                if not cands:
                    break
                nx = cands.pop()
                if not cands:
                    del nxt_map[cur_v]
                if nx == start_v:
                    break
                loop.append(nx)
                cur_v = nx
            if len(loop) >= 3:
                loops.append(loop)
        if loops:
            out_planes.append((n0, loops))
    return out_planes


def manifold_to_step(
    solid: m3d.Manifold,
    part_name: str,
    *,
    unit: str = "mm",
    cyl_radii_hint: Sequence[float] = (),
    extra_entities: Sequence[Tuple[str, np.ndarray, np.ndarray, float, float]] = (),
) -> str:
    """Convert any watertight `manifold3d.Manifold` into a valid ISO-10303-21 `.STEP` file."""
    mesh = solid.to_mesh64()
    scale = (1.0 / 25.4) if unit == "inch" else 1.0
    verts = np.asarray(mesh.vert_properties[:, :3], dtype=np.float64) * scale
    tris = np.asarray(mesh.tri_verts, dtype=np.int64)

    sb = StepBuilder(part_name, unit=unit)
    p_ids = {i: sb.add(f"CARTESIAN_POINT('',({p[0]:.6f},{p[1]:.6f},{p[2]:.6f}))") for i, p in enumerate(verts)}
    v_ids = {i: sb.add(f"VERTEX_POINT('',#{pid})") for i, pid in p_ids.items()}
    edge_cache: Dict[Tuple[int, int], int] = {}
    face_ids: List[int] = []

    for normal, loops in _extract_planar_loops(verts, tris):
        # Compute signed 2D area of each loop on the plane so largest positive loop is FACE_OUTER_BOUND
        ref = np.array([1.0, 0.0, 0.0]) if abs(normal[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
        ux = ref - float(np.dot(ref, normal)) * normal
        ux /= max(1e-9, float(np.linalg.norm(ux)))
        uy = np.cross(normal, ux)

        loop_areas: List[Tuple[float, List[int]]] = []
        for lp in loops:
            pts2 = np.column_stack([verts[lp] @ ux, verts[lp] @ uy])
            a = 0.5 * float(np.sum(pts2[:, 0] * np.roll(pts2[:, 1], -1) - np.roll(pts2[:, 0], -1) * pts2[:, 1]))
            loop_areas.append((a, lp))
        loop_areas.sort(key=lambda x: -x[0])

        bound_ids: List[int] = []
        for b_idx, (_, lp) in enumerate(loop_areas):
            oes: List[int] = []
            for k in range(len(lp)):
                ec, fwd = _make_line_edge(sb, v_ids, verts, edge_cache, lp[k], lp[(k + 1) % len(lp)])
                oes.append(sb.add(f"ORIENTED_EDGE('',*,*,#{ec},{'.T.' if fwd else '.F.'})"))
            el = sb.add(f"EDGE_LOOP('',({','.join(f'#{o}' for o in oes)}))")
            b_kind = "FACE_OUTER_BOUND" if b_idx == 0 else "FACE_BOUND"
            bound_ids.append(sb.add(f"{b_kind}('',#{el},.T.)"))

        p_org = p_ids[loop_areas[0][1][0]]
        dn = sb.add(f"DIRECTION('',({normal[0]:.6f},{normal[1]:.6f},{normal[2]:.6f}))")
        dx = sb.add(f"DIRECTION('',({ux[0]:.6f},{ux[1]:.6f},{ux[2]:.6f}))")
        ax = sb.add(f"AXIS2_PLACEMENT_3D('',#{p_org},#{dn},#{dx})")
        pl = sb.add(f"PLANE('',#{ax})")
        face_ids.append(sb.add(f"ADVANCED_FACE('',({','.join(f'#{b}' for b in bound_ids)}),#{pl},.T.)"))

    # Optional cylindrical / conical metadata annotations (for bend radii & countersinks)
    for r_val in cyl_radii_hint:
        r_u = float(r_val) * scale
        o0 = sb.add("CARTESIAN_POINT('',(0.,0.,0.))")
        dz = sb.add("DIRECTION('',(0.,0.,1.))")
        dx = sb.add("DIRECTION('',(1.,0.,0.))")
        ax = sb.add(f"AXIS2_PLACEMENT_3D('',#{o0},#{dz},#{dx})")
        sb.add(f"CYLINDRICAL_SURFACE('bend_fillet',#{ax},{r_u:.6f})")

    for kind, org, axis, rad_mm, half_ang_rad in extra_entities:
        o_u = org * scale
        p0 = sb.add(f"CARTESIAN_POINT('',({o_u[0]:.6f},{o_u[1]:.6f},{o_u[2]:.6f}))")
        da = sb.add(f"DIRECTION('',({axis[0]:.6f},{axis[1]:.6f},{axis[2]:.6f}))")
        rx = np.array([1.0, 0.0, 0.0]) if abs(axis[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
        rx = rx - float(np.dot(rx, axis)) * axis
        rx /= max(1e-9, float(np.linalg.norm(rx)))
        dx = sb.add(f"DIRECTION('',({rx[0]:.6f},{rx[1]:.6f},{rx[2]:.6f}))")
        ax = sb.add(f"AXIS2_PLACEMENT_3D('',#{p0},#{da},#{dx})")
        if kind == "CONE":
            sb.add(f"CONICAL_SURFACE('countersink',#{ax},{rad_mm * scale:.6f},{half_ang_rad:.6f})")
        else:
            sb.add(f"CYLINDRICAL_SURFACE('through_hole',#{ax},{rad_mm * scale:.6f})")

    return sb.finish(face_ids)
