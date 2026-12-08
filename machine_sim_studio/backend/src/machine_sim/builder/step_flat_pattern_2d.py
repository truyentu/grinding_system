"""Unfolding tree execution, `Border Trihedron` 2D flattening, boolean union & self-overlap (`kb/02`)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import manifold3d as m3d
import numpy as np

from machine_sim.builder.step_aag_classifier import AagSheetAnalysis
from machine_sim.builder.step_flat_tree_helpers import (
    build_bend_strip_segments,
    build_unfolding_spanning_tree,
    clip_cross_section_halfplane,
    make_circle_cs_2d,
    mesh_skin_to_cross_section_2d,
    signed_area_2d,
)
from machine_sim.builder.step_unfold_math import (
    BorderTrihedron,
    align_base_web_to_xy_4x4,
    compute_border_trihedron,
    compute_unfold_local_4x4,
    iso_bend_compensation,
    transform_points_3d,
    unit_vec,
)


@dataclass
class UnfoldedFlange:
    flange_id: int
    parent_id: Optional[int]
    connecting_bend_id: Optional[str]
    is_base_web: bool
    world_to_flat_4x4: np.ndarray
    flat_cs: m3d.CrossSection
    outer_poly_2d: List[Tuple[float, float]]
    hole_loops_2d: List[List[Tuple[float, float]]]


@dataclass
class UnfoldedBend:
    bend_id: str
    bend_order: int
    parent_id: int
    child_id: int
    p1_2d: Tuple[float, float]
    p2_2d: Tuple[float, float]
    hinge_origin_2d: Tuple[float, float]
    hinge_axis_2d: Tuple[float, float]
    parent_outward_2d: Tuple[float, float]
    included_beta_deg: float
    theta_deg: float
    direction: str
    direction_sign: int
    bend_kind: str
    is_virtual_bend: bool
    inner_radius_mm: float
    ba_mm: float
    ossb_mm: float
    bd_mm: float
    k_eff: float
    bend_length_mm: float
    notch_spans: List[Tuple[float, float]] = field(default_factory=list)
    solid_segments_2d: List[Tuple[Tuple[float, float], Tuple[float, float]]] = field(default_factory=list)


@dataclass
class FlatPatternBuildResult:
    root_flange_id: int
    flanges: List[UnfoldedFlange]
    bends: List[UnfoldedBend]
    outer_contour_2d: List[Tuple[float, float]]
    inner_hole_loops_2d: List[List[Tuple[float, float]]]
    countersinks: List[Dict[str, Any]]
    width_mm: float
    height_mm: float
    flat_area_mm2: float
    straight_legs_mm: List[float]
    has_self_overlap: bool
    overlap_pairs: List[str]
    diagnostics: List[str]


def build_flat_pattern_2d(
    analysis: AagSheetAnalysis,
    k_factor: Optional[float] = 0.44,
) -> FlatPatternBuildResult:
    """Unfold `AagSheetAnalysis` via `Border Trihedron` into true 2D flat contour + holes + bends."""
    webs = analysis.webs
    t_mm = analysis.thickness_mm
    diags = list(analysis.diagnostics)
    start, bfs = build_unfolding_spanning_tree(webs, analysis.bend_edges)

    ref_normals: Dict[int, np.ndarray] = {}
    if bfs:
        u0, v0, e0 = bfs[0]
        if e0.bend_kind in ("HEM_CLOSED", "HEM_OPEN"):
            ref_normals[u0] = webs[u0]["normal"]
        else:
            tv0 = unit_vec(np.cross(e0.axis, webs[v0]["normal"]))
            if float(np.dot(tv0, webs[v0]["centroid"] - e0.joint_pt)) < 0:
                tv0 = -tv0
            n0 = webs[u0]["normal"]
            ref_normals[u0] = n0 if float(np.dot(tv0, n0)) >= 0 else -n0
    else:
        ref_normals[start] = webs[start]["normal"]

    ref_x = bfs[0][2].axis if bfs else None
    rot_z90 = np.array([[0.0, 1.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
    t_flat: Dict[int, np.ndarray] = {start: rot_z90 @ align_base_web_to_xy_4x4(webs[start]["centroid"], ref_normals[start], ref_x)}

    flange_clips: Dict[int, List[Tuple[np.ndarray, np.ndarray]]] = {k: [] for k in range(len(webs))}
    strip_polys: List[m3d.CrossSection] = []
    bends_out: List[UnfoldedBend] = []
    leg_deduct: Dict[int, float] = {k: 0.0 for k in range(len(webs))}
    leg_axes: Dict[int, np.ndarray] = {}

    for idx, (u, v, e) in enumerate(bfs):
        nu = ref_normals.get(u, webs[u]["normal"])
        is_hem = e.bend_kind in ("HEM_CLOSED", "HEM_OPEN")
        k_in = None if e.is_virtual_bend else k_factor
        theta_deg, ba_mm, ossb_mm, bd_mm, k_eff, _ = iso_bend_compensation(
            e.inner_radius_mm, t_mm, e.included_beta_deg, k_iso=k_in, hem_gap_mm=e.hem_gap_mm
        )
        tri_u = compute_border_trihedron(nu, e.axis, e.joint_pt, webs[u]["centroid"])
        if is_hem:
            nv = -nu
            is_up = float(np.dot(webs[v]["centroid"] - webs[u]["centroid"], nu)) >= 0.0
            ref_normals[v] = nv
            tri_v = compute_border_trihedron(nv, e.axis, e.joint_pt, webs[v]["centroid"])
        else:
            tv = unit_vec(np.cross(e.axis, webs[v]["normal"]))
            if float(np.dot(tv, webs[v]["centroid"] - e.joint_pt)) < 0:
                tv = -tv
            is_up = float(np.dot(tv, nu)) >= -1e-6
            b_rot = np.cross(-tri_u.vy, tv)
            nv = unit_vec(np.cross(unit_vec(b_rot), tv) * (1.0 if is_up else -1.0)) if float(np.linalg.norm(b_rot)) > 1e-6 else nu
            ref_normals[v] = nv
            tri_v = compute_border_trihedron(nv, e.axis, e.joint_pt, webs[v]["centroid"])

        is_sharp = e.min_dist < 0.08 and not is_hem
        trim_d = ossb_mm if is_sharp else 0.0
        if is_sharp:
            leg_deduct[u] += ossb_mm
            leg_deduct[v] += ossb_mm

        tri_u_adj = BorderTrihedron(tri_u.origin + tri_u.vy * trim_d, tri_u.vx, tri_u.vy, tri_u.vz)
        tri_v_adj = BorderTrihedron(tri_v.origin + tri_v.vy * trim_d, tri_v.vx, tri_v.vy, tri_v.vz)
        t_flat[v] = t_flat[u] @ compute_unfold_local_4x4(tri_u_adj, tri_v_adj, ba_mm)
        leg_axes.setdefault(u, e.axis)
        leg_axes.setdefault(v, e.axis)

        p_org_2d = transform_points_3d(tri_u_adj.origin[None, :], t_flat[u])[0, :2]
        vx_2d = t_flat[u][:2, :3] @ tri_u_adj.vx
        vx_2d /= max(1e-9, float(np.linalg.norm(vx_2d)))
        vy_2d = t_flat[u][:2, :3] @ tri_u_adj.vy
        vy_2d /= max(1e-9, float(np.linalg.norm(vy_2d)))
        out_2d = -vy_2d
        if trim_d > 0.01:
            flange_clips[u].append((p_org_2d, vy_2d))
            flange_clips[v].append((p_org_2d + out_2d * ba_mm, out_2d))

        su = (transform_points_3d(webs[u]["pts"], t_flat[u])[:, :2] - p_org_2d) @ vx_2d
        sv = (transform_points_3d(webs[v]["pts"], t_flat[v])[:, :2] - p_org_2d) @ vx_2d
        s_lo, s_hi = max(float(su.min()), float(sv.min())), min(float(su.max()), float(sv.max()))
        if s_hi <= s_lo + 1.0:
            s_lo, s_hi = min(float(su.min()), float(sv.min())), max(float(su.max()), float(sv.max()))

        orig_s = float(np.dot(tri_u_adj.origin, tri_u_adj.vx))
        s_sign = 1.0 if float(np.dot(tri_u_adj.vx, e.axis)) >= 0 else -1.0
        strips, eff_len, seg_s = build_bend_strip_segments(p_org_2d, vx_2d, out_2d, ba_mm, s_lo, s_hi, e.notch_spans, orig_s, s_sign)
        strip_polys.extend(strips)

        mid_org = p_org_2d + 0.5 * ba_mm * out_2d
        p1, p2 = mid_org + s_lo * vx_2d, mid_org + s_hi * vx_2d
        hinge_mid = 0.5 * (p1 + p2)
        seg_pts = [((float((mid_org + sa * vx_2d)[0]), float((mid_org + sa * vx_2d)[1])), (float((mid_org + sb * vx_2d)[0]), float((mid_org + sb * vx_2d)[1]))) for sa, sb in seg_s]
        bends_out.append(UnfoldedBend(
            f"B{idx + 1}", idx + 1, u, v, (float(p1[0]), float(p1[1])), (float(p2[0]), float(p2[1])),
            (float(hinge_mid[0]), float(hinge_mid[1])), (float(vx_2d[0]), float(vx_2d[1])),
            (float(out_2d[0]), float(out_2d[1])), e.included_beta_deg, round(theta_deg, 3),
            "UP" if is_up else "DOWN", 1 if is_up else -1, e.bend_kind, e.is_virtual_bend,
            round(e.inner_radius_mm, 4), round(ba_mm, 4), round(ossb_mm, 4), round(bd_mm, 4),
            round(k_eff, 4), eff_len, list(e.notch_spans), seg_pts,
        ))

    ordered_ids = [start] + [e[1] for e in bfs]
    parent_map = {v: (u, f"B{idx + 1}") for idx, (u, v, _) in enumerate(bfs)}
    flange_cs_map: Dict[int, m3d.CrossSection] = {}
    hole_cs_list: List[m3d.CrossSection] = []
    countersinks_out: List[Dict[str, Any]] = []

    for fid in ordered_ids:
        w = webs[fid]
        skin = w["skin_a"] if w["skin_a"]["area"] >= w["skin_b"]["area"] else w["skin_b"]
        cs = mesh_skin_to_cross_section_2d(skin, t_flat[fid])
        for c_org, c_keep in flange_clips[fid]:
            cs = clip_cross_section_halfplane(cs, c_org, c_keep)
        for cs_f in w.get("countersinks", []):
            c2 = transform_points_3d(cs_f.center_3d[None, :], t_flat[fid])[0, :2]
            # Plug wide countersink cone bevel before re-cutting exact smallest through-hole diameter (`kb/02 §1.2`)
            cs = cs + make_circle_cs_2d(c2, 0.5 * cs_f.outer_diameter_mm + 0.35)
            countersinks_out.append({
                "center": [float(c2[0]), float(c2[1])], "throughDiameterMm": cs_f.diameter_mm,
                "outerDiameterMm": cs_f.outer_diameter_mm, "coneAngleDeg": cs_f.cone_angle_deg, "flangeId": fid,
            })
        for hl in w.get("holes", []):
            hp = transform_points_3d(hl.pts_3d, t_flat[fid])[:, :2]
            if len(hp) >= 3:
                hp = hp if signed_area_2d(hp) >= 0 else hp[::-1]
                h_cs = m3d.CrossSection([hp.tolist()])
                cs = cs - h_cs
                hole_cs_list.append(h_cs)
        flange_cs_map[fid] = cs

    shrunk = {fid: flange_cs_map[fid].offset(-0.20) for fid in ordered_ids}
    overlap_pairs = [
        f"F{ordered_ids[i]}-F{ordered_ids[j]}"
        for i in range(len(ordered_ids))
        for j in range(i + 1, len(ordered_ids))
        if (shrunk[ordered_ids[i]] ^ shrunk[ordered_ids[j]]).area() > 0.5
    ]
    if overlap_pairs:
        diags.append("FLAT_SELF_OVERLAP")

    parts = [flange_cs_map[fid] for fid in ordered_ids if not flange_cs_map[fid].is_empty()] + strip_polys
    union_cs = m3d.CrossSection.batch_boolean(parts, m3d.OpType.Add) if len(parts) > 1 else (parts[0] if parts else m3d.CrossSection([]))
    for h_cs in hole_cs_list:
        union_cs = union_cs - h_cs

    b_min_x, b_min_y, b_max_x, b_max_y = union_cs.bounds() if not union_cs.is_empty() else (0.0, 0.0, 0.0, 0.0)
    shift = np.array([-b_min_x, -b_min_y], dtype=np.float64)
    u_sh = union_cs.translate(shift.tolist()) if not union_cs.is_empty() else union_cs
    polys = u_sh.to_polygons()
    outers = [p for p in polys if signed_area_2d(np.asarray(p)) > 1e-2]
    inners = [p for p in polys if signed_area_2d(np.asarray(p)) < -1e-2]
    outer_contour = [(round(float(x), 4), round(float(y), 4)) for x, y in (max(outers, key=lambda p: signed_area_2d(np.asarray(p))) if outers else [])]
    inner_holes = [[(round(float(x), 4), round(float(y), 4)) for x, y in h] for h in inners]

    shift_4 = np.eye(4, dtype=np.float64)
    shift_4[0, 3], shift_4[1, 3] = shift[0], shift[1]
    flanges_out: List[UnfoldedFlange] = []
    for fid in ordered_ids:
        f_cs = flange_cs_map[fid].translate(shift.tolist())
        fp = f_cs.to_polygons()
        f_out = max((p for p in fp if signed_area_2d(np.asarray(p)) > 0), key=lambda p: signed_area_2d(np.asarray(p)), default=[])
        f_in = [p for p in fp if signed_area_2d(np.asarray(p)) < 0]
        p_id, b_id = parent_map.get(fid, (None, None))
        flanges_out.append(UnfoldedFlange(
            fid, p_id, b_id, fid == start, shift_4 @ t_flat[fid], f_cs,
            [(round(float(x), 4), round(float(y), 4)) for x, y in f_out],
            [[(round(float(x), 4), round(float(y), 4)) for x, y in h] for h in f_in],
        ))

    for b in bends_out:
        b.p1_2d = (round(b.p1_2d[0] + shift[0], 4), round(b.p1_2d[1] + shift[1], 4))
        b.p2_2d = (round(b.p2_2d[0] + shift[0], 4), round(b.p2_2d[1] + shift[1], 4))
        b.hinge_origin_2d = (round(b.hinge_origin_2d[0] + shift[0], 4), round(b.hinge_origin_2d[1] + shift[1], 4))
        b.solid_segments_2d = [((round(a[0] + shift[0], 4), round(a[1] + shift[1], 4)), (round(c[0] + shift[0], 4), round(c[1] + shift[1], 4))) for a, c in b.solid_segments_2d]
    for cs_item in countersinks_out:
        cs_item["center"] = [round(cs_item["center"][0] + shift[0], 4), round(cs_item["center"][1] + shift[1], 4)]

    dom_ax = bfs[0][2].axis if bfs else np.array([0.0, 0.0, 1.0])
    straight_legs = [
        round(max(0.5, float(np.ptp(webs[fid]["pts"] @ unit_vec(np.cross(leg_axes.get(fid, dom_ax), webs[fid]["normal"])))) - leg_deduct[fid]), 4)
        for fid in ordered_ids
    ]
    return FlatPatternBuildResult(
        start, flanges_out, bends_out, outer_contour, inner_holes, countersinks_out,
        round(float(b_max_x - b_min_x), 4), round(float(b_max_y - b_min_y), 4),
        round(float(u_sh.area()) if not u_sh.is_empty() else 0.0, 3),
        straight_legs, len(overlap_pairs) > 0, overlap_pairs, sorted(set(diags)),
    )
