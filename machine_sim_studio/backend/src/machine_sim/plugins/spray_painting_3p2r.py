"""5-DOF 3P2R Spray Painting Process Plugin & Sensorless Post-Processing Utilities (M6).

Implements Spec §4.4–4.5 (`spec-smc606-iec-5dof-3p2r-spray-painting-sensorless-teaching-controller-2026-11-24.md`)
and `M6-MULTI-MACHINE-EXPANSION-PLAN.md` §1.3 & §2:
- Target panel (`600 x 400 x 18 mm`, `21 x 31 = 651` front surface vertices) watertight `manifold3d`.
- Elliptical spray cone raycast (`fan_half_angle_major_deg = 25 deg`, `minor = 6 deg`,
  standoff `80..450 mm`, nominal `200 mm`) with sub-stepped motion, vectorized NumPy
  Möller–Trumbore raycast occlusion, inverse-square distance falloff, incidence cosine,
  and 2D elliptical Gaussian deposition `Delta h_v (um)`.
- Defect classification: `under_spray (< 40 um)`, `nominal (40..120 um)`, `run_sag (> 120 um)`
  emitting `ADVISORY SPRAY_RUN_SAG_DETECTED`.
- Safety interlocks: `DO_Fluid_Needle && !DO_Atomizing_Air` -> `ADVISORY ANTI_SPIT_AIR_NOT_READY`;
  `!DI_BoothFan_OK` -> `CRITICAL BOOTH_FAN_INTERLOCK_TRIP`.
- Pure utilities: `smooth_zero_phase_binomial` & `compress_trajectory_rdp_iterative` (explicit stack).
"""

from __future__ import annotations

import copy
import math
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple, Union

import manifold3d as m3d
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from machine_sim.core.geometry_builder import (
    LinkSolid,
    manifold_to_trimesh,
    sample_surface_points,
)
from machine_sim.plugins.base_plugin import (
    MeshData,
    ProcessStepOutput,
    encode_workpiece_mesh_binary,
    manifold_to_mesh_data,
)

PANEL_COLOR_HEX = "#e2e8f0"


# ---------------------------------------------------------------------------
# Spec §4.4 Pure Post-Processing Utilities (Zero-Phase Binomial + Iterative RDP)
# ---------------------------------------------------------------------------


def smooth_zero_phase_binomial(
    values: Union[Sequence[float], np.ndarray],
    *,
    passes: int = 2,
) -> np.ndarray:
    """Zero-phase forward-backward binomial filter `[0.25, 0.50, 0.25]` (Spec §4.4).

    Preserves exact endpoints and eliminates hand tremor with zero phase lag.
    """
    arr = np.asarray(values, dtype=np.float64).copy()
    n = int(arr.shape[0])
    if n < 5 or passes <= 0:
        return arr

    tmp = np.empty_like(arr)
    for _ in range(int(passes)):
        # Forward pass
        tmp[0] = arr[0]
        tmp[-1] = arr[-1]
        tmp[1:-1] = 0.25 * arr[:-2] + 0.50 * arr[1:-1] + 0.25 * arr[2:]

        # Backward pass (exact zero phase shift)
        arr[0] = tmp[0]
        arr[-1] = tmp[-1]
        arr[1:-1] = 0.25 * tmp[2:] + 0.50 * tmp[1:-1] + 0.25 * tmp[:-2]

    return arr


def _point_to_segment_distances(
    pts: np.ndarray,
    seg_start: np.ndarray,
    seg_end: np.ndarray,
) -> np.ndarray:
    """Euclidean distance from each row of `pts (K, D)` to segment `seg_start -> seg_end`."""
    seg = seg_end - seg_start
    seg_len_sq = float(np.dot(seg, seg))
    rel = pts - seg_start
    if seg_len_sq <= 1e-18:
        return np.linalg.norm(rel, axis=1)
    proj = (rel @ seg) / seg_len_sq
    proj = np.clip(proj, 0.0, 1.0)
    closest = seg_start + np.outer(proj, seg)
    return np.linalg.norm(pts - closest, axis=1)


def compress_trajectory_rdp_iterative(
    points: Union[Sequence[Sequence[float]], np.ndarray],
    epsilon: float,
    *,
    anchor_indices: Optional[Sequence[int]] = None,
    return_indices: bool = False,
) -> Union[np.ndarray, Tuple[np.ndarray, List[int]]]:
    """Non-recursive explicit-stack Ramer–Douglas–Peucker compression (Spec §4.4).

    Safely compresses 10,000+ samples without recursion while strictly retaining all
    mandatory `anchor_indices` (e.g., spray gun trigger ON/OFF edges).
    """
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim == 1:
        pts = pts[:, None]
    n = int(pts.shape[0])
    if n <= 2:
        kept = list(range(n))
        return (pts.copy(), kept) if return_indices else pts.copy()

    eps = max(0.0, float(epsilon))
    mandatory = {0, n - 1}
    if anchor_indices is not None:
        for idx in anchor_indices:
            ii = int(idx)
            if 0 <= ii < n:
                mandatory.add(ii)

    sorted_anchors = sorted(mandatory)
    kept_mask = np.zeros(n, dtype=bool)
    for a in sorted_anchors:
        kept_mask[a] = True

    stack: List[Tuple[int, int]] = []
    for k in range(len(sorted_anchors) - 1):
        i0, i1 = sorted_anchors[k], sorted_anchors[k + 1]
        if i1 - i0 > 1:
            stack.append((i0, i1))

    while stack:
        i0, i1 = stack.pop()
        if i1 - i0 <= 1:
            continue
        sub = pts[i0 + 1 : i1]
        dists = _point_to_segment_distances(sub, pts[i0], pts[i1])
        rel_max = int(np.argmax(dists))
        max_d = float(dists[rel_max])
        if max_d > eps:
            split = i0 + 1 + rel_max
            kept_mask[split] = True
            if split - i0 > 1:
                stack.append((i0, split))
            if i1 - split > 1:
                stack.append((split, i1))

    kept_indices = [int(i) for i in np.flatnonzero(kept_mask)]
    compressed = np.ascontiguousarray(pts[kept_indices], dtype=np.float64)
    if return_indices:
        return compressed, kept_indices
    return compressed


# ---------------------------------------------------------------------------
# Vectorized Möller–Trumbore Segment Occlusion Check
# ---------------------------------------------------------------------------


def _rays_occluded_by_triangles(
    origin: np.ndarray,
    targets: np.ndarray,
    obs_v0: np.ndarray,
    obs_v1: np.ndarray,
    obs_v2: np.ndarray,
) -> np.ndarray:
    """Return boolean mask `(K,)` indicating whether segment `origin -> targets[k]` hits any obstacle."""
    k_count = int(targets.shape[0])
    if k_count == 0 or obs_v0.shape[0] == 0:
        return np.zeros(k_count, dtype=bool)

    vecs = targets - origin[None, :]
    dists = np.linalg.norm(vecs, axis=1)
    dirs = vecs / np.maximum(dists[:, None], 1e-12)

    e1 = obs_v1 - obs_v0  # (T, 3)
    e2 = obs_v2 - obs_v0  # (T, 3)
    occluded = np.zeros(k_count, dtype=bool)

    for tri_idx in range(obs_v0.shape[0]):
        te1 = e1[tri_idx]
        te2 = e2[tri_idx]
        tv0 = obs_v0[tri_idx]

        active = ~occluded
        if not np.any(active):
            break
        a_idx = np.flatnonzero(active)
        d_sub = dirs[a_idx]

        h = np.cross(d_sub, np.broadcast_to(te2, d_sub.shape))
        det = h @ te1
        det_ok = np.abs(det) > 1e-12
        if not np.any(det_ok):
            continue

        sub_idx = a_idx[det_ok]
        f = 1.0 / det[det_ok]
        s = origin - tv0
        u = f * (h[det_ok] @ s)
        u_ok = (u >= -1e-9) & (u <= 1.0 + 1e-9)
        if not np.any(u_ok):
            continue

        sub_idx = sub_idx[u_ok]
        f = f[u_ok]
        u = u[u_ok]

        q = np.cross(s, te1)
        v = f * (dirs[sub_idx] @ q)
        v_ok = (v >= -1e-9) & ((u + v) <= 1.0 + 1e-9)
        if not np.any(v_ok):
            continue

        sub_idx = sub_idx[v_ok]
        f = f[v_ok]
        t_hit = f * float(np.dot(te2, q))
        hit_seg = (t_hit > 1e-4) & (t_hit < dists[sub_idx] - 1e-4)
        occluded[sub_idx[hit_seg]] = True

    return occluded


def _make_event(
    a: str,
    b: str,
    level: str,
    message: str,
    point: Sequence[float] = (0.0, 0.0, 0.0),
) -> Dict[str, Any]:
    return {
        "a": a,
        "b": b,
        "level": level,
        "severity": level,
        "overlap_volume_mm3": 0.0,
        "point": [float(point[0]), float(point[1]), float(point[2])],
        "message": message,
    }


def _transform_point(pose: np.ndarray, pt: np.ndarray) -> List[float]:
    w = pose[:3, :3] @ pt + pose[:3, 3]
    return [round(float(w[0]), 5), round(float(w[1]), 5), round(float(w[2]), 5)]


def _transform_dir(pose: np.ndarray, vec: np.ndarray) -> List[float]:
    w = pose[:3, :3] @ vec
    n = float(np.linalg.norm(w))
    if n > 1e-12:
        w = w / n
    return [round(float(w[0]), 6), round(float(w[1]), 6), round(float(w[2]), 6)]


# ---------------------------------------------------------------------------
# SprayPainting3P2RPlugin (IProcessPlugin)
# ---------------------------------------------------------------------------


class SprayPainting3P2RPlugin:
    """5-DOF 3P2R Spray Painting process plugin with per-vertex thickness heatmap (`IProcessPlugin`)."""

    def __init__(
        self,
        *,
        fan_half_angle_major_deg: float = 25.0,
        fan_half_angle_minor_deg: float = 6.0,
        nominal_standoff_mm: float = 200.0,
        min_standoff_mm: float = 80.0,
        max_standoff_mm: float = 450.0,
        min_target_um: float = 40.0,
        nominal_target_um: float = 70.0,
        run_sag_um: float = 120.0,
        nominal_deposition_rate_um_s: float = 1200.0,
        max_substep_mm: float = 8.0,
    ) -> None:
        self.fan_half_angle_major_deg = float(fan_half_angle_major_deg)
        self.fan_half_angle_minor_deg = float(fan_half_angle_minor_deg)
        self.nominal_standoff_mm = float(nominal_standoff_mm)
        self.min_standoff_mm = float(min_standoff_mm)
        self.max_standoff_mm = float(max_standoff_mm)
        self.min_target_um = float(min_target_um)
        self.nominal_target_um = float(nominal_target_um)
        self.run_sag_um = float(run_sag_um)
        self.nominal_deposition_rate_um_s = float(nominal_deposition_rate_um_s)
        self.max_substep_mm = float(max_substep_mm)

        self._initial_params: Dict[str, Any] = {
            "width_mm": 600.0,
            "height_mm": 400.0,
            "thickness_mm": 18.0,
            "rows": 21,
            "cols": 31,
        }
        self._width_mm: float = 600.0
        self._height_mm: float = 400.0
        self._thickness_mm: float = 18.0
        self._rows: int = 21
        self._cols: int = 31

        self._stock: Optional[m3d.Manifold] = None
        self._initial_volume_mm3: float = 0.0
        self._mesh_version: int = 0
        self._cached_mesh_data: Optional[MeshData] = None
        self._cached_mesh_binary: Optional[bytes] = None

        self._grid_points: np.ndarray = np.zeros((0, 3), dtype=np.float64)
        self._thickness_um: np.ndarray = np.zeros((0,), dtype=np.float64)
        self._obs_v0: np.ndarray = np.zeros((0, 3), dtype=np.float64)
        self._obs_v1: np.ndarray = np.zeros((0, 3), dtype=np.float64)
        self._obs_v2: np.ndarray = np.zeros((0, 3), dtype=np.float64)

        self.last_events: List[Dict[str, Any]] = []
        self.last_overlay: Dict[str, Any] = {}

        self.initialize_workpiece(self._initial_params)

    @property
    def mesh_version(self) -> int:
        return self._mesh_version

    @property
    def removed_volume_mm3(self) -> float:
        return 0.0

    @property
    def remaining_volume_mm3(self) -> float:
        return self._initial_volume_mm3

    def set_obstacles(self, obstacle_triangles: Optional[np.ndarray]) -> None:
        """Register optional `(T, 3, 3)` obstacle triangles in Workpiece Local Frame for occlusion."""
        if obstacle_triangles is None:
            empty = np.zeros((0, 3), dtype=np.float64)
            self._obs_v0, self._obs_v1, self._obs_v2 = empty, empty, empty
            return
        tris = np.asarray(obstacle_triangles, dtype=np.float64)
        if tris.size == 0:
            empty = np.zeros((0, 3), dtype=np.float64)
            self._obs_v0, self._obs_v1, self._obs_v2 = empty, empty, empty
            return
        if tris.ndim != 3 or tris.shape[1:] != (3, 3):
            raise ValueError(f"Expected obstacle_triangles shape (T, 3, 3), got {tris.shape}")
        self._obs_v0 = np.ascontiguousarray(tris[:, 0, :])
        self._obs_v1 = np.ascontiguousarray(tris[:, 1, :])
        self._obs_v2 = np.ascontiguousarray(tris[:, 2, :])

    def initialize_workpiece(self, stock_params: Mapping[str, Any]) -> None:
        self._initial_params = dict(stock_params) if stock_params else dict(self._initial_params)
        self._width_mm = float(self._initial_params.get("width_mm", 600.0))
        self._height_mm = float(self._initial_params.get("height_mm", 400.0))
        self._thickness_mm = float(self._initial_params.get("thickness_mm", 18.0))
        self._rows = max(2, int(self._initial_params.get("rows", 21)))
        self._cols = max(2, int(self._initial_params.get("cols", 31)))

        if self._width_mm <= 0.0 or self._height_mm <= 0.0 or self._thickness_mm <= 0.0:
            raise ValueError("Spray panel dimensions must all be > 0")

        panel = m3d.Manifold.cube(
            [self._width_mm, self._height_mm, self._thickness_mm], center=False
        ).translate([-0.5 * self._width_mm, -0.5 * self._height_mm, 0.0])

        self._stock = panel
        self._initial_volume_mm3 = float(panel.volume())
        self._mesh_version = 0
        self._cached_mesh_data = None
        self._cached_mesh_binary = None

        u_vals = np.linspace(-0.5 * self._width_mm, 0.5 * self._width_mm, self._cols)
        v_vals = np.linspace(-0.5 * self._height_mm, 0.5 * self._height_mm, self._rows)
        uu, vv = np.meshgrid(u_vals, v_vals, indexing="xy")  # shape (rows, cols)
        zz = np.full_like(uu, self._thickness_mm)
        self._grid_points = np.column_stack([uu.ravel(), vv.ravel(), zz.ravel()])
        self._thickness_um = np.zeros(self._rows * self._cols, dtype=np.float64)

        if "obstacles" in self._initial_params:
            self.set_obstacles(self._initial_params["obstacles"])
        else:
            self.set_obstacles(None)

        self.last_events = []
        self.last_overlay = self._build_overlay(
            spray_active=False,
            atomizing_air=False,
            booth_fan_ok=True,
            gun_tip_world=[1250.0, 600.0, 900.0],
            gun_axis_world=[0.0, 0.0, -1.0],
            fan_major_world=[0.0, 1.0, 0.0],
            fan_minor_world=[1.0, 0.0, 0.0],
            standoff_mm=self.nominal_standoff_mm,
        )

    def reset(self) -> None:
        self.initialize_workpiece(self._initial_params)

    def capture_checkpoint(self) -> Dict[str, Any]:
        return {
            "stock": self._stock,
            "mesh_version": self._mesh_version,
            "thickness_um": self._thickness_um.copy(),
            "last_events": copy.deepcopy(self.last_events),
            "last_overlay": copy.deepcopy(self.last_overlay),
        }

    def restore_checkpoint(self, state: Mapping[str, Any]) -> None:
        self._stock = state["stock"]
        self._mesh_version = int(state["mesh_version"])
        self._thickness_um = np.asarray(state["thickness_um"], dtype=np.float64).copy()
        self.last_events = copy.deepcopy(list(state["last_events"]))
        self.last_overlay = copy.deepcopy(dict(state["last_overlay"]))
        self._cached_mesh_data = None
        self._cached_mesh_binary = None

    def get_link_solid(self) -> LinkSolid:
        assert self._stock is not None
        tm = manifold_to_trimesh(self._stock, color_hex=PANEL_COLOR_HEX)
        pts = sample_surface_points(tm, n_samples=256)
        return LinkSolid(
            manifold=self._stock,
            trimesh=tm,
            surface_points=pts,
            color_hex=PANEL_COLOR_HEX,
        )

    def get_mesh_data(self) -> MeshData:
        assert self._stock is not None
        if self._cached_mesh_data is None or self._cached_mesh_data.version != self._mesh_version:
            self._cached_mesh_data = manifold_to_mesh_data(self._stock, version=self._mesh_version)
        return self._cached_mesh_data

    def get_mesh_binary(self) -> bytes:
        if self._cached_mesh_binary is None or (
            self._cached_mesh_data is not None
            and self._cached_mesh_data.version != self._mesh_version
        ):
            self._cached_mesh_binary = encode_workpiece_mesh_binary(self.get_mesh_data())
        return self._cached_mesh_binary

    def _stats(self) -> Dict[str, Any]:
        h = self._thickness_um
        total = max(1, int(h.size))
        uncoated = int(np.sum(h <= 1e-6))
        under_spray = int(np.sum(h < self.min_target_um))
        nominal = int(np.sum((h >= self.min_target_um) & (h <= self.run_sag_um)))
        run_sag = int(np.sum(h > self.run_sag_um))
        coverage_pct = 100.0 * float(np.sum(h >= self.min_target_um)) / total
        return {
            "min_um": round(float(np.min(h)), 3) if h.size else 0.0,
            "mean_um": round(float(np.mean(h)), 3) if h.size else 0.0,
            "max_um": round(float(np.max(h)), 3) if h.size else 0.0,
            "coverage_pct": round(coverage_pct, 2),
            "uncoated_count": uncoated,
            "under_spray_count": under_spray,
            "nominal_count": nominal,
            "run_sag_count": run_sag,
        }

    def _build_heatmap_grid_dto(self) -> Dict[str, Any]:
        return {
            "rows": int(self._rows),
            "cols": int(self._cols),
            "origin_local": [
                round(-0.5 * self._width_mm, 4),
                round(-0.5 * self._height_mm, 4),
                round(self._thickness_mm, 4),
            ],
            "u_axis_local": [1.0, 0.0, 0.0],
            "v_axis_local": [0.0, 1.0, 0.0],
            "width_mm": round(self._width_mm, 4),
            "height_mm": round(self._height_mm, 4),
            "thickness_um": [round(float(v), 3) for v in self._thickness_um],
        }

    def _build_overlay(
        self,
        *,
        spray_active: bool,
        atomizing_air: bool,
        booth_fan_ok: bool,
        gun_tip_world: List[float],
        gun_axis_world: List[float],
        fan_major_world: List[float],
        fan_minor_world: List[float],
        standoff_mm: float,
    ) -> Dict[str, Any]:
        st = self._stats()
        return {
            "kind": "painter_3p2r",
            "painter_3p2r": {
                "spray_active": bool(spray_active),
                "atomizing_air": bool(atomizing_air),
                "booth_fan_ok": bool(booth_fan_ok),
                "gun_tip_world": gun_tip_world,
                "gun_axis_world": gun_axis_world,
                "fan_major_axis_world": fan_major_world,
                "fan_minor_axis_world": fan_minor_world,
                "fan_half_angle_major_deg": self.fan_half_angle_major_deg,
                "fan_half_angle_minor_deg": self.fan_half_angle_minor_deg,
                "standoff_mm": round(float(standoff_mm), 3),
                "min_target_um": self.min_target_um,
                "nominal_target_um": self.nominal_target_um,
                "run_sag_um": self.run_sag_um,
                "min_um": st["min_um"],
                "mean_um": st["mean_um"],
                "max_um": st["max_um"],
                "coverage_pct": st["coverage_pct"],
                "under_spray_count": st["under_spray_count"],
                "nominal_count": st["nominal_count"],
                "run_sag_count": st["run_sag_count"],
                "heatmap_grid": self._build_heatmap_grid_dto(),
            },
        }

    def _deposit_substep(
        self,
        origin_local: np.ndarray,
        rot_local: np.ndarray,
        sub_dt_s: float,
        flow_rate_um_s: float,
    ) -> bool:
        d = rot_local @ np.array([0.0, 0.0, -1.0], dtype=np.float64)
        e_u = rot_local @ np.array([0.0, 1.0, 0.0], dtype=np.float64)  # fan major axis
        e_v = rot_local @ np.array([1.0, 0.0, 0.0], dtype=np.float64)  # fan minor axis

        cos_inc = float(-d[2])  # dot(-d, panel_normal=[0,0,1])
        if cos_inc <= 0.05:
            return False

        vec = self._grid_points - origin_local[None, :]
        z_d = vec @ d
        in_range = (z_d >= self.min_standoff_mm) & (z_d <= self.max_standoff_mm)
        if not np.any(in_range):
            return False

        cand = np.flatnonzero(in_range)
        vec_c = vec[cand]
        z_c = z_d[cand]
        u_proj = vec_c @ e_u
        v_proj = vec_c @ e_v

        alpha_maj = math.radians(self.fan_half_angle_major_deg)
        alpha_min = math.radians(self.fan_half_angle_minor_deg)
        theta_u = np.arctan2(u_proj, z_c)
        theta_v = np.arctan2(v_proj, z_c)
        r2 = (theta_u / alpha_maj) ** 2 + (theta_v / alpha_min) ** 2

        in_cone = r2 <= 2.25
        if not np.any(in_cone):
            return False

        cand = cand[in_cone]
        z_c = z_c[in_cone]
        r2 = r2[in_cone]

        # Raycast occlusion against registered obstacles
        if self._obs_v0.shape[0] > 0:
            occ = _rays_occluded_by_triangles(
                origin_local,
                self._grid_points[cand],
                self._obs_v0,
                self._obs_v1,
                self._obs_v2,
            )
            keep = ~occ
            if not np.any(keep):
                return False
            cand = cand[keep]
            z_c = z_c[keep]
            r2 = r2[keep]

        dist_factor = (self.nominal_standoff_mm / z_c) ** 2
        delta_h = flow_rate_um_s * dist_factor * cos_inc * np.exp(-2.0 * r2) * sub_dt_s
        self._thickness_um[cand] += delta_h
        return bool(np.any(delta_h > 1e-9))

    def step_process(
        self,
        t_work_tool_prev: np.ndarray,
        t_work_tool_curr: np.ndarray,
        process_io: Mapping[str, Any],
    ) -> ProcessStepOutput:
        t_prev = np.asarray(t_work_tool_prev, dtype=np.float64)
        t_curr = np.asarray(t_work_tool_curr, dtype=np.float64)
        t_world_work = np.asarray(
            process_io.get("t_world_work", np.eye(4, dtype=np.float64)),
            dtype=np.float64,
        )

        fluid_needle = bool(
            process_io.get(
                "DO_Fluid_Needle",
                process_io.get("fluid_needle", process_io.get("spindle_on", False)),
            )
        )
        atomizing_air = bool(
            process_io.get(
                "DO_Atomizing_Air",
                process_io.get("atomizing_air", process_io.get("spindle_on", False)),
            )
        )
        booth_fan_ok = bool(
            process_io.get("DI_BoothFan_OK", process_io.get("booth_fan_ok", True))
        )
        is_rapid = bool(process_io.get("is_rapid", False))
        dt_s = max(1e-4, float(process_io.get("dt_s", 1.0 / 60.0)))
        flow_rate_um_s = float(
            process_io.get("flow_rate_um_s", self.nominal_deposition_rate_um_s)
        )

        p0 = t_prev[:3, 3]
        p1 = t_curr[:3, 3]
        r0 = t_prev[:3, :3]
        r1 = t_curr[:3, :3]

        d_curr = r1 @ np.array([0.0, 0.0, -1.0], dtype=np.float64)
        e_maj_curr = r1 @ np.array([0.0, 1.0, 0.0], dtype=np.float64)
        e_min_curr = r1 @ np.array([1.0, 0.0, 0.0], dtype=np.float64)

        gun_tip_world = _transform_point(t_world_work, p1)
        gun_axis_world = _transform_dir(t_world_work, d_curr)
        fan_major_world = _transform_dir(t_world_work, e_maj_curr)
        fan_minor_world = _transform_dir(t_world_work, e_min_curr)

        if float(d_curr[2]) < -1e-6:
            standoff_mm = max(0.0, (self._thickness_mm - float(p1[2])) / float(d_curr[2]))
        else:
            standoff_mm = max(0.0, float(p1[2]) - self._thickness_mm)

        events: List[Dict[str, Any]] = []
        if not booth_fan_ok:
            events.append(
                _make_event(
                    a="spray_gun",
                    b="BOOTH_EXHAUST_FAN",
                    level="CRITICAL",
                    message=(
                        "BOOTH_FAN_INTERLOCK_TRIP: DI_BoothFan_OK lost — "
                        "fluid needle & spray cycle inhibited (ATEX Zone 1/2 safety)"
                    ),
                    point=gun_tip_world,
                )
            )
        if fluid_needle and not atomizing_air:
            events.append(
                _make_event(
                    a="spray_gun",
                    b="ATOMIZING_AIR_VALVE",
                    level="ADVISORY",
                    message=(
                        "ANTI_SPIT_AIR_NOT_READY: DO_Fluid_Needle requested while "
                        "DO_Atomizing_Air is OFF"
                    ),
                    point=gun_tip_world,
                )
            )

        spray_active = fluid_needle and atomizing_air and booth_fan_ok and (not is_rapid)
        modified = False

        if spray_active:
            dist = float(np.linalg.norm(p1 - p0))
            n_sub = max(1, int(math.ceil(dist / self.max_substep_mm)))
            sub_dt = dt_s / n_sub
            fracs = (np.arange(n_sub, dtype=np.float64) + 0.5) / n_sub

            rel_rot = r0.T @ r1
            cos_val = max(-1.0, min(1.0, 0.5 * (float(np.trace(rel_rot)) - 1.0)))
            rot_deg = math.degrees(math.acos(cos_val))
            if rot_deg > 1e-6:
                slerp = Slerp([0.0, 1.0], Rotation.from_matrix(np.stack([r0, r1], axis=0)))
                rot_mats = slerp(fracs).as_matrix()
            else:
                rot_mats = np.broadcast_to(r1, (n_sub, 3, 3))

            dp = p1 - p0
            for i in range(n_sub):
                o_sub = p0 + float(fracs[i]) * dp
                if self._deposit_substep(o_sub, rot_mats[i], sub_dt, flow_rate_um_s):
                    modified = True

        st = self._stats()
        if st["run_sag_count"] > 0:
            events.append(
                _make_event(
                    a="spray_gun",
                    b="WORKPIECE_STOCK",
                    level="ADVISORY",
                    message=(
                        f"SPRAY_RUN_SAG_DETECTED: {st['run_sag_count']} vertices exceeded "
                        f"{self.run_sag_um:.1f} um (max {st['max_um']:.1f} um)"
                    ),
                    point=gun_tip_world,
                )
            )

        self.last_events = events
        self.last_overlay = self._build_overlay(
            spray_active=spray_active,
            atomizing_air=atomizing_air,
            booth_fan_ok=booth_fan_ok,
            gun_tip_world=gun_tip_world,
            gun_axis_world=gun_axis_world,
            fan_major_world=fan_major_world,
            fan_minor_world=fan_minor_world,
            standoff_mm=standoff_mm,
        )

        return ProcessStepOutput(
            modified=modified,
            removed_volume_mm3=0.0,
            remaining_volume_mm3=self._initial_volume_mm3,
            mesh_version=self._mesh_version,
            mesh_data=None,
            metrics={
                "spray_active": spray_active,
                "standoff_mm": standoff_mm,
                **st,
                "events": events,
                "process_overlay": self.last_overlay,
            },
        )

    def inspect_result(self, query: Mapping[str, Any]) -> Dict[str, Any]:
        del query
        st = self._stats()
        return {
            "machine_category": "painter_3p2r",
            "panel_size_mm": [self._width_mm, self._height_mm, self._thickness_mm],
            "min_target_um": self.min_target_um,
            "nominal_target_um": self.nominal_target_um,
            "run_sag_um": self.run_sag_um,
            **st,
            "heatmap_grid": self._build_heatmap_grid_dto(),
            "mesh_version": self._mesh_version,
        }
