"""Connected planar face clustering, outward-normal web pairing & bend candidate pairing (`kb/01`)."""

from __future__ import annotations

import math
import re
from typing import Any, Dict, List, Tuple

import numpy as np
import trimesh

ERR_NON_SHEET_METAL = "ERR_NON_SHEET_METAL"
ERR_INVALID_STEP = "ERR_INVALID_STEP_GEOMETRY"
ERR_FLAT_SELF_OVERLAP = "ERR_FLAT_SELF_OVERLAP"
_CYL_RADIUS_RE = re.compile(
    r"CYLINDRICAL_SURFACE\s*\(\s*'[^']*'\s*,\s*#\d+\s*,\s*([+-]?\d+(?:\.\d+)?(?:[Ee][+-]?\d+)?)\s*\)",
    re.IGNORECASE,
)


def extract_step_cylindrical_radii_mm(raw_bytes: bytes, scale_to_mm: float) -> List[float]:
    text = raw_bytes.decode("latin-1", errors="ignore")
    unit_scale = scale_to_mm / 1000.0
    radii = [
        round(float(m.group(1)) * unit_scale, 5)
        for m in _CYL_RADIUS_RE.finditer(text)
        if 0.05 <= float(m.group(1)) * unit_scale <= 500.0
    ]
    return sorted(set(radii))


def cluster_connected_planar_faces(tm: trimesh.Trimesh) -> List[Dict[str, Any]]:
    normals = np.asarray(tm.face_normals, dtype=np.float64)
    areas = np.asarray(tm.area_faces, dtype=np.float64)
    tris = np.asarray(tm.triangles, dtype=np.float64)
    centers = tris.mean(axis=1)
    n_faces = len(areas)

    adj: List[List[int]] = [[] for _ in range(n_faces)]
    if len(tm.face_adjacency) > 0:
        pairs = np.asarray(tm.face_adjacency, dtype=np.int64)
        dots = np.einsum("ij,ij->i", normals[pairs[:, 0]], normals[pairs[:, 1]])
        for f0, f1 in pairs[dots > 0.996]:
            adj[int(f0)].append(int(f1))
            adj[int(f1)].append(int(f0))

    visited = np.zeros(n_faces, dtype=bool)
    clusters: List[Dict[str, Any]] = []
    for seed in np.argsort(-areas):
        s_idx = int(seed)
        if visited[s_idx] or areas[s_idx] < 1e-4:
            continue
        n0 = normals[s_idx]
        d0 = float(np.dot(n0, centers[s_idx]))
        comp: List[int] = []
        stack = [s_idx]
        visited[s_idx] = True
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for nb in adj[cur]:
                if not visited[nb] and float(np.dot(normals[nb], n0)) > 0.995:
                    if abs(float(np.dot(n0, centers[nb])) - d0) < 0.08:
                        visited[nb] = True
                        stack.append(nb)
        mask = np.asarray(comp, dtype=np.int64)
        area_sum = float(areas[mask].sum())
        if area_sum < 10.0:
            continue
        n_avg = (normals[mask] * areas[mask, None]).sum(axis=0)
        n_norm = float(np.linalg.norm(n_avg))
        if n_norm < 1e-9:
            continue
        n_unit = n_avg / n_norm
        c_avg = (centers[mask] * areas[mask, None]).sum(axis=0) / area_sum
        pts = np.unique(np.round(tris[mask].reshape(-1, 3), 5), axis=0)
        clusters.append({
            "normal": n_unit,
            "offset": float(np.dot(n_unit, c_avg)),
            "area": area_sum,
            "centroid": c_avg,
            "pts": pts,
            "tri_indices": mask,
        })
    clusters.sort(key=lambda c: -c["area"])
    return clusters


def find_sheet_webs(
    clusters: List[Dict[str, Any]],
    extents_mm: np.ndarray,
    is_watertight: bool = True,
) -> Tuple[float, List[Dict[str, Any]]]:
    """Pair opposite planar skin faces via outward-normal interior direction & modal thickness."""
    max_span = float(np.max(extents_mm))
    total_area = float(sum(c["area"] for c in clusters))
    min_web_area = max(18.0, 0.008 * total_area)
    cand_pairs: List[Tuple[float, int, int, float]] = []

    for i, ca in enumerate(clusters):
        if ca["area"] < min_web_area:
            continue
        for j in range(i + 1, len(clusters)):
            cb = clusters[j]
            if cb["area"] < min_web_area * 0.35:
                continue
            if float(np.dot(ca["normal"], cb["normal"])) > -0.994:
                continue
            delta_c = cb["centroid"] - ca["centroid"]
            signed_proj = float(np.dot(delta_c, ca["normal"]))
            # Outward normals of opposing walls of the SAME sheet wall face away from each other:
            # moving from ca into the metal (-n_a) reaches cb -> signed_proj < 0.
            if is_watertight and signed_proj > 0.05:
                continue
            t_cand = abs(signed_proj)
            if not (0.3 <= t_cand <= 25.0):
                continue
            area_ratio = min(ca["area"], cb["area"]) / max(ca["area"], cb["area"])
            if area_ratio < 0.35:
                continue
            tang_dist = float(np.linalg.norm(delta_c - signed_proj * ca["normal"]))
            if tang_dist > max(5.0 * t_cand, 0.28 * max_span):
                continue
            score = t_cand * 3.0 + 0.15 * tang_dist - 0.02 * area_ratio
            cand_pairs.append((score, i, j, t_cand))

    # Prefer smallest modal thickness first (prevents Closed Hem 2*t false pairing)
    cand_pairs.sort(key=lambda x: x[0])
    paired: set[int] = set()
    webs: List[Dict[str, Any]] = []
    for _, i, j, t_val in cand_pairs:
        if i in paired or j in paired:
            continue
        paired.add(i)
        paired.add(j)
        ca, cb = clusters[i], clusters[j]
        webs.append({
            "web_id": len(webs),
            "normal": ca["normal"],
            "thickness": t_val,
            "area": 0.5 * (ca["area"] + cb["area"]),
            "centroid": 0.5 * (ca["centroid"] + cb["centroid"]),
            "pts": np.vstack([ca["pts"], cb["pts"]]),
            "skin_a": ca,
            "skin_b": cb,
        })

    if not webs:
        raise ValueError(ERR_NON_SHEET_METAL)
    thicknesses = np.array([w["thickness"] for w in webs], dtype=np.float64)
    t_med = float(np.median(thicknesses))
    if max_span / max(t_med, 1e-6) < 4.0 or np.any(np.abs(thicknesses - t_med) > max(0.22, 0.08 * t_med)):
        raise ValueError(ERR_NON_SHEET_METAL)
    return round(t_med, 4), webs


def resolve_inner_radius(cyl_radii: List[float], thickness_mm: float, v_opening_mm: float) -> float:
    for r_in in cyl_radii:
        for r_out in cyl_radii:
            if abs((r_out - r_in) - thickness_mm) <= 0.18:
                return round(r_in, 4)
    # Single outer cylinder with radius ~= t signals sharp virtual bend (R_i = 0)
    for r in cyl_radii:
        if abs(r - thickness_mm) <= 0.15:
            return 0.0
    small = [r for r in cyl_radii if r <= 20.0]
    return round(min(small), 4) if small else round(0.16 * v_opening_mm, 4)


def pair_bend_candidates(
    webs: List[Dict[str, Any]], gap_limit: float
) -> List[Tuple[float, int, int, float, np.ndarray, np.ndarray]]:
    """Pair non-parallel adjacent sheet webs along shared bend axes."""
    cands: List[Tuple[float, int, int, float, np.ndarray, np.ndarray]] = []
    for i in range(len(webs)):
        for j in range(i + 1, len(webs)):
            cr = np.cross(webs[i]["normal"], webs[j]["normal"])
            cr_norm = float(np.linalg.norm(cr))
            if cr_norm < 0.08:
                continue
            axis = cr / cr_norm
            if axis[int(np.argmax(np.abs(axis)))] < 0:
                axis = -axis
            pa, pb = webs[i]["pts"], webs[j]["pts"]
            diff = pa[:, None, :] - pb[None, :, :]
            dists = np.linalg.norm(diff, axis=2)
            min_d = float(dists.min())
            if min_d > gap_limit:
                continue
            near_a, near_b = np.where(dists <= min_d + max(2.0, 0.65 * gap_limit))
            s_a = pa[near_a] @ axis
            s_b = pb[near_b] @ axis
            overlap = min(float(s_a.max()), float(s_b.max())) - max(float(s_a.min()), float(s_b.min()))
            if overlap < 4.0:
                continue
            idx_flat = int(np.argmin(dists))
            ia, ib = divmod(idx_flat, len(pb))
            joint_pt = 0.5 * (pa[ia] + pb[ib])
            cands.append((overlap - 0.5 * min_d, i, j, min_d, axis, joint_pt))
    cands.sort(key=lambda x: -x[0])
    return cands


def pair_hem_candidates(
    webs: List[Dict[str, Any]],
    tm: trimesh.Trimesh,
    thickness_mm: float,
) -> List[Tuple[int, int, float, np.ndarray, np.ndarray]]:
    """Detect 180-deg parallel Open/Closed Hem flange pairs bridged by a return bend fold."""
    verts = np.asarray(tm.vertices, dtype=np.float64)
    hems: List[Tuple[int, int, float, np.ndarray, np.ndarray]] = []
    for i in range(len(webs)):
        for j in range(i + 1, len(webs)):
            na, nb = webs[i]["normal"], webs[j]["normal"]
            if abs(float(np.dot(na, nb))) < 0.992:
                continue
            d_plane = abs(float(np.dot(na, webs[j]["centroid"] - webs[i]["centroid"])))
            if not (0.85 * thickness_mm <= d_plane <= 4.5 * thickness_mm):
                continue
            gap_mm = max(0.0, d_plane - thickness_mm)
            pa, pb = webs[i]["pts"], webs[j]["pts"]
            # Build tangent basis in web_i plane
            u0 = np.array([1.0, 0.0, 0.0]) if abs(na[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
            u0 = u0 - float(np.dot(u0, na)) * na
            u0 /= max(1e-9, float(np.linalg.norm(u0)))
            v0 = np.cross(na, u0)
            ua, va = pa @ u0, pa @ v0
            ub, vb = pb @ u0, pb @ v0
            ov_u = min(float(ua.max()), float(ub.max())) - max(float(ua.min()), float(ub.min()))
            ov_v = min(float(va.max()), float(vb.max())) - max(float(va.min()), float(vb.min()))
            if ov_u < 4.0 or ov_v < 4.0:
                continue
            # Check which of the 4 bounding sides has bridging vertices extending slightly past both webs
            best_side = None
            for ax_dir, perp_dir, sign in [
                (v0, u0, 1.0), (v0, u0, -1.0), (u0, v0, 1.0), (u0, v0, -1.0)
            ]:
                p_a = (pa @ perp_dir) * sign
                p_b = (pb @ perp_dir) * sign
                e_a, e_b = float(p_a.max()), float(p_b.max())
                if abs(e_a - e_b) > max(2.5 * thickness_mm + gap_mm, 3.5):
                    continue
                edge_pos = max(e_a, e_b)
                v_perp = (verts @ perp_dir) * sign
                v_norm = verts @ na
                c_mid_n = 0.5 * float(np.dot(webs[i]["centroid"] + webs[j]["centroid"], na))
                bridge = (
                    (v_perp >= edge_pos - 0.5)
                    & (v_perp <= edge_pos + 2.5 * thickness_mm + gap_mm + 1.5)
                    & (np.abs(v_norm - c_mid_n) <= 0.5 * d_plane + thickness_mm)
                )
                if int(np.sum(bridge)) >= 4:
                    ax_u = ax_dir if ax_dir[int(np.argmax(np.abs(ax_dir)))] >= 0 else -ax_dir
                    joint_pt = verts[bridge].mean(axis=0)
                    best_side = (i, j, round(gap_mm, 4), ax_u, joint_pt)
                    break
            if best_side is not None:
                hems.append(best_side)
    return hems


def filter_bend_cylinders(
    cyl_surfaces: List[Tuple[np.ndarray, np.ndarray, float, str]], webs: List[Dict[str, Any]]
) -> List[Tuple[np.ndarray, np.ndarray, float]]:
    """Keep bend-fillet cylinders while excluding through-holes perpendicular to sheet webs."""
    bend_axes = [cr / n for a in range(len(webs)) for b in range(a + 1, len(webs)) if (n := float(np.linalg.norm(cr := np.cross(webs[a]["normal"], webs[b]["normal"])))) >= 0.08]
    out: List[Tuple[np.ndarray, np.ndarray, float]] = []
    for o, ax, r, tag in cyl_surfaces:
        if tag == "hole" or not (0.05 <= r <= 500.0):
            continue
        if tag != "fillet" and bend_axes and any(abs(float(np.dot(ax, w["normal"]))) > 0.985 for w in webs) and not any(abs(float(np.dot(ax, ba))) > 0.96 for ba in bend_axes):
            continue
        out.append((o, ax, r))
    return out
