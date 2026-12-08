"""AAG sheet-metal classifier: skin separation, closed-tube filter, virtual bends, joggles, hems & holes (`kb/01`)."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import trimesh

from machine_sim.builder.step_brep_parser import StepBrepModel
from machine_sim.builder.step_sheet_unfolder_clustering import (
    ERR_NON_SHEET_METAL,
    cluster_connected_planar_faces,
    filter_bend_cylinders,
    find_sheet_webs,
    pair_bend_candidates,
    pair_hem_candidates,
    resolve_inner_radius,
)
from machine_sim.builder.step_unfold_math import unit_vec


@dataclass
class BendEdgeInfo:
    u: int
    v: int
    min_dist: float
    axis: np.ndarray
    joint_pt: np.ndarray
    inner_radius_mm: float
    included_beta_deg: float
    bend_kind: str
    is_virtual_bend: bool = False
    hem_gap_mm: float = 0.0
    contact_intervals: List[Tuple[float, float]] = field(default_factory=list)
    notch_spans: List[Tuple[float, float]] = field(default_factory=list)
    collinear_group_id: Optional[str] = None
    score: float = 0.0


@dataclass
class AagSheetAnalysis:
    ok: bool
    error_code: Optional[str]
    detail: str
    classification: str
    thickness_mm: float
    webs: List[Dict[str, Any]]
    bend_edges: List[BendEdgeInfo]
    diagnostics: List[str] = field(default_factory=list)


def _is_closed_tube_graph(webs: List[Dict[str, Any]], cands: List[Tuple[float, int, int, float, np.ndarray, np.ndarray]]) -> bool:
    """Detect closed hollow tubes (`cc(G\\tau)!=2` / closed 360-deg wall loop with no capping web)."""
    if len(webs) < 3 or len(cands) < 3:
        return False
    groups: List[Tuple[np.ndarray, List[Tuple[int, int]]]] = []
    for _, i, j, _, ax, _ in cands:
        for g_ax, edges in groups:
            if abs(float(np.dot(ax, g_ax))) > 0.985:
                edges.append((i, j))
                break
        else:
            groups.append((ax, [(i, j)]))

    for g_ax, edges in groups:
        if len(edges) < 3:
            continue
        adj: Dict[int, List[int]] = {}
        for u, v in edges:
            adj.setdefault(u, []).append(v)
            adj.setdefault(v, []).append(u)
        deg = {k: len(vs) for k, vs in adj.items()}
        queue, alive = [k for k, d in deg.items() if d <= 1], set(adj.keys())
        while queue:
            cur = queue.pop()
            if cur not in alive:
                continue
            alive.remove(cur)
            for nb in adj[cur]:
                if nb in alive:
                    deg[nb] -= 1
                    if deg[nb] <= 1:
                        queue.append(nb)
        if len(alive) >= 3 and not any(abs(float(np.dot(w["normal"], g_ax))) > 0.90 for w in webs):
            u_ref = np.array([1.0, 0.0, 0.0]) if abs(g_ax[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
            u_ax = unit_vec(u_ref - float(np.dot(u_ref, g_ax)) * g_ax)
            v_ax, c_all = np.cross(g_ax, u_ax), np.mean([webs[k]["centroid"] for k in alive], axis=0)
            angs = sorted(
                math.atan2(float(np.dot(n, v_ax)), float(np.dot(n, u_ax)))
                for k in alive
                for n in (webs[k]["normal"] * (1.0 if float(np.dot(webs[k]["normal"], webs[k]["centroid"] - c_all)) >= 0 else -1.0),)
            )
            if max((angs[(i + 1) % len(angs)] - angs[i]) % (2.0 * math.pi) for i in range(len(angs))) < math.radians(175.0):
                return True
    return False


def _drop_curved_arc_facets(webs: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Filter narrow planar facets belonging to tessellated large-radius bump arcs."""
    if len(webs) <= 2:
        return webs
    max_a = max(w["area"] for w in webs)
    kept = [
        w for i, w in enumerate(webs)
        if w["area"] >= 0.25 * max_a or sum(
            1 for j, o in enumerate(webs) if j != i and 0.965 <= abs(float(np.dot(w["normal"], o["normal"]))) < 0.9999
        ) < 2
    ]
    return kept or webs


def _extract_contact_intervals(
    web_u: Dict[str, Any], web_v: Dict[str, Any], axis: np.ndarray, min_d: float, gap_limit: float
) -> Tuple[List[Tuple[float, float]], List[Tuple[float, float]]]:
    """Compute occupied solid contact intervals along `axis` and detect interior cutout notches."""
    pa, pb = web_u["pts"], web_v["pts"]
    tol = min_d + max(2.5, 0.55 * gap_limit)
    dists = np.linalg.norm(pa[:, None, :] - pb[None, :, :], axis=2)
    na, nb = np.where(dists <= tol)
    if len(na) == 0:
        sa, sb = pa @ axis, pb @ axis
        lo, hi = max(float(sa.min()), float(sb.min())), min(float(sa.max()), float(sb.max()))
        return ([(lo, hi)] if hi > lo else []), []

    s_vals = np.sort(np.concatenate([pa[na] @ axis, pb[nb] @ axis]))
    s_min, s_max = float(s_vals[0]), float(s_vals[-1])
    total_span = s_max - s_min
    if total_span < 10.0:
        return [(s_min, s_max)], []

    n_bins = max(8, min(200, int(round(total_span / 2.0))))
    bin_w = total_span / n_bins
    occupied = np.zeros(n_bins, dtype=bool)
    for web, other_pts in ((web_u, pb), (web_v, pa)):
        t_c = web.get("skin_a", {}).get("tri_coords")
        if t_c is None or len(t_c) == 0:
            continue
        v_near = np.min(np.linalg.norm(t_c[:, :, None, :] - other_pts[None, None, :, :], axis=3), axis=2) <= tol + 2.0
        for tri in t_c[np.sum(v_near, axis=1) >= 2]:
            ts = tri @ axis
            occupied[max(0, int((float(ts.min()) - s_min) / bin_w)) : min(n_bins - 1, int((float(ts.max()) - s_min) / bin_w)) + 1] = True
    if not np.any(occupied):
        return [(s_min, s_max)], []

    intervals, notches, i = [], [], 0
    while i < n_bins:
        j = i
        while j < n_bins and occupied[j] == occupied[i]:
            j += 1
        if occupied[i]:
            intervals.append((s_min + i * bin_w, s_min + j * bin_w))
        elif i > 0 and j < n_bins and (j - i) * bin_w >= 5.0:
            notches.append((s_min + i * bin_w, s_min + j * bin_w))
        i = j
    return (intervals, notches) if notches else ([(s_min, s_max)], [])


def _attach_holes_and_countersinks(webs: List[Dict[str, Any]], brep: StepBrepModel, t_mm: float) -> None:
    for w in webs:
        w["holes"], w["countersinks"] = [], []
    for f in brep.faces:
        if f.surf_type != "PLANE" or f.area < 10.0 or not f.inner_loops:
            continue
        best_w, best_d = None, 1e9
        for w in webs:
            if abs(float(np.dot(f.normal, w["normal"]))) < 0.985:
                continue
            d_pl = abs(float(np.dot(w["normal"], f.centroid - w["centroid"])))
            if d_pl <= 0.8 * t_mm + 0.3 and d_pl < best_d:
                tang = float(np.linalg.norm((f.centroid - w["centroid"]) - float(np.dot(f.centroid - w["centroid"], w["normal"])) * w["normal"]))
                if tang <= float(np.max(np.linalg.norm(w["pts"] - w["centroid"], axis=1))) + 5.0:
                    best_d, best_w = d_pl, w
        if best_w is not None:
            for hl in f.inner_loops:
                if not any(float(np.linalg.norm(hl.center_3d - ex.center_3d)) < 0.8 * t_mm + 1.0 for ex in best_w["holes"]):
                    best_w["holes"].append(hl)

    for cs in brep.countersinks:
        for w in webs:
            if abs(float(np.dot(cs.normal_3d, w["normal"]))) >= 0.985 and abs(float(np.dot(w["normal"], cs.center_3d - w["centroid"]))) <= 1.2 * t_mm + 1.0:
                w["countersinks"].append(cs)
                w["holes"] = [
                    h for h in w["holes"]
                    if float(np.linalg.norm((h.center_3d - cs.center_3d) - float(np.dot(h.center_3d - cs.center_3d, w["normal"])) * w["normal"])) > 1.0
                ]
                w["holes"].append(cs)
                break


def analyze_sheet_metal_aag(brep: StepBrepModel, tm: trimesh.Trimesh, v_opening_mm: float = 24.0) -> AagSheetAnalysis:
    """Run full `kb/01` AAG sheet classification, closed-tube rejection & bend feature typing."""
    diags: List[str] = []
    clusters = cluster_connected_planar_faces(tm)
    tris_all = np.asarray(tm.triangles, dtype=np.float64)
    for cl in clusters:
        cl["tri_coords"] = tris_all[cl["tri_indices"]]

    if len(clusters) == 0 and len(brep.cylindrical_radii_mm) >= 2:
        return AagSheetAnalysis(False, ERR_NON_SHEET_METAL, "Closed cylindrical tube rejected", "CLOSED_TUBE", 0.0, [], [], ["CLOSED_TUBE_CYLINDER"])

    try:
        t_mm, webs = find_sheet_webs(clusters, np.asarray(tm.extents, dtype=np.float64), is_watertight=bool(tm.is_watertight))
    except ValueError:
        return AagSheetAnalysis(False, ERR_NON_SHEET_METAL, "Solid or non-uniform wall thickness rejected", "NON_SHEET", 0.0, [], [], ["NO_UNIFORM_THICKNESS"])

    webs = _drop_curved_arc_facets(webs)
    if tm.is_watertight and abs(float(tm.volume)) > 0.5 * float(tm.area) * t_mm * 1.25:
        return AagSheetAnalysis(False, ERR_NON_SHEET_METAL, "Solid interior volume exceeds sheet-metal shell", "NON_SHEET", t_mm, [], [], ["EXCESS_SOLID_VOLUME"])

    non_hole_cyls = filter_bend_cylinders(brep.cyl_surfaces, webs)
    cyl_radii = sorted(set(round(r, 5) for _, _, r in non_hole_cyls))
    default_r = resolve_inner_radius(cyl_radii, t_mm, v_opening_mm)
    max_paired_r = max((ri for ri in cyl_radii for ro in cyl_radii if abs((ro - ri) - t_mm) <= 0.25), default=default_r)
    gap_limit = max(2.6 * (default_r + t_mm) + 2.5, 1.55 * (max_paired_r + t_mm) + 4.0)

    raw_cands = pair_bend_candidates(webs, gap_limit)
    if _is_closed_tube_graph(webs, raw_cands):
        return AagSheetAnalysis(False, ERR_NON_SHEET_METAL, "Closed hollow tube (cc(G\\tau)!=2 / 360-deg wall loop) rejected", "CLOSED_TUBE", t_mm, webs, [], ["CLOSED_TUBE_LOOP_2PI"])

    _attach_holes_and_countersinks(webs, brep, t_mm)
    if any(w["countersinks"] for w in webs):
        diags.append("COUNTERSINK_FILTERED_TO_THROUGH_HOLE")

    bend_edges: List[BendEdgeInfo] = []
    for score, i, j, min_d, ax, jp in raw_cands:
        tu = unit_vec(np.cross(ax, webs[i]["normal"]))
        if float(np.dot(tu, webs[i]["centroid"] - jp)) < 0:
            tu = -tu
        tv = unit_vec(np.cross(ax, webs[j]["normal"]))
        if float(np.dot(tv, webs[j]["centroid"] - jp)) < 0:
            tv = -tv
        beta_deg = round(math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(tu, tv)))))), 3)
        theta_rad = math.radians(max(1.0, 180.0 - beta_deg))
        chord_r = max(0.0, (min_d / max(1e-4, 2.0 * math.sin(0.5 * theta_rad))) - 0.5 * t_mm) if min_d > 0.35 else 0.0
        ax_radii = sorted(set(round(r, 5) for _, cax, r in non_hole_cyls if abs(float(np.dot(cax, ax))) > 0.96))
        edge_radii = ax_radii if ax_radii else cyl_radii
        edge_has_pair = any(abs((ro - ri) - t_mm) <= 0.18 for ri in edge_radii for ro in edge_radii)
        edge_r = resolve_inner_radius(edge_radii, t_mm, v_opening_mm) if edge_radii else 0.0
        is_virtual = min_d < 0.08 and not edge_has_pair
        if is_virtual:
            r_bend, b_kind = 0.0, "VIRTUAL_SHARP"
            diags.append("VIRTUAL_BEND_RI_ZERO")
        elif max_paired_r >= max(15.0, 5.0 * t_mm) and min_d >= 0.7 * max_paired_r:
            r_bend, b_kind = round(max_paired_r, 4), "BUMP_ARC"
            diags.append("BUMP_ARC_DETECTED")
        elif chord_r >= max(15.0, 5.0 * t_mm):
            r_bend, b_kind = round(chord_r, 3), "BUMP_ARC"
            diags.append("BUMP_ARC_DETECTED")
        else:
            r_bend, b_kind = (edge_r if edge_has_pair else default_r), "SIMPLE"

        intervals, notches = _extract_contact_intervals(webs[i], webs[j], ax, min_d, gap_limit)
        col_gid = f"COL_{len(bend_edges) + 1}" if notches else None
        if notches:
            diags.append("COLLINEAR_SPLIT_BEND_MERGED")
        bend_edges.append(BendEdgeInfo(i, j, min_d, ax, jp, r_bend, beta_deg, b_kind, is_virtual, 0.0, intervals, notches, col_gid, score))

    for i, j, gap_mm, ax, jp in pair_hem_candidates(webs, tm, t_mm):
        diags.append("HEM_CONTINUOUS_BA")
        bend_edges.append(BendEdgeInfo(i, j, gap_mm, ax, jp, round(0.5 * gap_mm, 4), 0.0, "HEM_CLOSED" if gap_mm <= 0.15 else "HEM_OPEN", False, gap_mm, [], [], None, 50.0))

    deg_map: Dict[int, List[int]] = {}
    for bi, be in enumerate(bend_edges):
        deg_map.setdefault(be.u, []).append(bi)
        deg_map.setdefault(be.v, []).append(bi)
    for w_idx, b_idxs in deg_map.items():
        if len(b_idxs) == 2:
            b0, b1 = bend_edges[b_idxs[0]], bend_edges[b_idxs[1]]
            if b0.bend_kind == b1.bend_kind == "SIMPLE" and abs(float(np.dot(b0.axis, b1.axis))) > 0.985 and abs(b0.included_beta_deg - b1.included_beta_deg) <= 6.0:
                if float(np.ptp(webs[w_idx]["pts"] @ unit_vec(np.cross(b0.axis, webs[w_idx]["normal"])))) <= max(18.0, 8.0 * t_mm):
                    b0.bend_kind = b1.bend_kind = "JOGGLE"
                    diags.append("JOGGLE_STEP_DETECTED")

    return AagSheetAnalysis(True, None, "OK", "FLAT_PLATE" if not bend_edges else "BENT_SHEET", t_mm, webs, bend_edges, sorted(set(diags)))
