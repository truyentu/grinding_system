"""Fiber Laser Tube Cutting Process Plugin (M6).

Implements `IProcessPlugin` for hollow square/rectangular and round tube laser cutting:
- Watertight hollow tube solid construction via `manifold3d`.
- Pure vectorized NumPy Möller–Trumbore ray-triangle intersection (zero `rtree`/`pyembree` deps).
- Capacitive height sensor quantized to PLC `ENC5` (`0.001 mm` = `1 um` resolution),
  `bFreezeZ` corner-roll freeze gate, and `Tip Crash Trip (< 0.25 mm)`.
- Zero-Speed Laser Gate (`v_tcp < 0.5 mm/s` or `gas_ok=False` suppresses cutting outside piercing).
- Swept front-wall kerf subtraction (clamped cleanly before far wall) + locked `0x01` binary mesh.
- Opposite-wall perforation detection (`ADVISORY` / `CRITICAL` `OPPOSITE_WALL_PERFORATION`).
- Dual rotary chuck synchronization monitoring (`|A1 - A2| > 0.3 deg` -> `CRITICAL` `CHUCK_SYNC_ERROR`).
"""

from __future__ import annotations

import copy
import math
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import manifold3d as m3d
import numpy as np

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

TUBE_COLOR_HEX = "#cbd5e1"
RX_MINUS_90_3X4 = np.array(
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
    ],
    dtype=np.float64,
)


def _rounded_rect_ccw(
    width_mm: float,
    height_mm: float,
    corner_radius_mm: float,
    arc_segments: int = 6,
) -> List[Tuple[float, float]]:
    """Generate a CCW 2D rounded-rectangle polygon centered at (0, 0)."""
    hw = 0.5 * float(width_mm)
    hh = 0.5 * float(height_mm)
    r = max(0.0, min(float(corner_radius_mm), hw - 0.1, hh - 0.1))
    if r <= 0.05:
        return [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]

    pts: List[Tuple[float, float]] = []
    corners = [
        (hw - r, -hh + r, -0.5 * math.pi, 0.0),
        (hw - r, hh - r, 0.0, 0.5 * math.pi),
        (-hw + r, hh - r, 0.5 * math.pi, math.pi),
        (-hw + r, -hh + r, math.pi, 1.5 * math.pi),
    ]
    steps = max(2, int(arc_segments))
    for cx, cy, a0, a1 in corners:
        for i in range(steps + 1):
            ang = a0 + (a1 - a0) * (i / steps)
            pt = (cx + r * math.cos(ang), cy + r * math.sin(ang))
            if not pts or math.hypot(pt[0] - pts[-1][0], pt[1] - pts[-1][1]) > 1e-6:
                pts.append(pt)
    if len(pts) > 2 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) <= 1e-6:
        pts.pop()
    return pts


def build_hollow_tube_manifold(stock_params: Mapping[str, Any]) -> Tuple[m3d.Manifold, Dict[str, Any]]:
    """Construct a watertight hollow rectangular or round tube aligned along `+Y` (`y in [0, L]`)."""
    profile = str(stock_params.get("profile", "rect")).lower()
    length_mm = float(stock_params.get("length_mm", 1000.0))
    wall_mm = float(stock_params.get("wall_thickness_mm", 3.0))
    if length_mm <= 0.0 or wall_mm <= 0.0:
        raise ValueError(f"Tube length_mm ({length_mm}) and wall_thickness_mm ({wall_mm}) must be > 0")

    if profile == "round":
        outer_d = float(stock_params.get("outer_diameter_mm", stock_params.get("width_mm", 60.0)))
        r_out = 0.5 * outer_d
        r_in = r_out - wall_mm
        if r_in <= 0.2:
            raise ValueError(
                f"wall_thickness_mm ({wall_mm}) too thick for outer_diameter_mm ({outer_d})"
            )
        sections = int(stock_params.get("sections", 64))
        outer = m3d.Manifold.cylinder(
            height=length_mm,
            radius_low=r_out,
            radius_high=r_out,
            circular_segments=sections,
            center=False,
        )
        inner = m3d.Manifold.cylinder(
            height=length_mm + 2.0,
            radius_low=r_in,
            radius_high=r_in,
            circular_segments=sections,
            center=False,
        ).translate([0.0, 0.0, -1.0])
        mf = (outer - inner).transform(RX_MINUS_90_3X4)
        meta = {
            "profile": "round",
            "outer_diameter_mm": outer_d,
            "width_mm": outer_d,
            "height_mm": outer_d,
            "wall_thickness_mm": wall_mm,
            "length_mm": length_mm,
            "corner_radius_mm": r_out,
        }
        return mf, meta

    width_mm = float(stock_params.get("width_mm", 60.0))
    height_mm = float(stock_params.get("height_mm", width_mm))
    corner_r = float(stock_params.get("corner_radius_mm", 6.0))
    inner_w = width_mm - 2.0 * wall_mm
    inner_h = height_mm - 2.0 * wall_mm
    if inner_w <= 0.5 or inner_h <= 0.5:
        raise ValueError(
            f"wall_thickness_mm ({wall_mm}) too thick for tube {width_mm}x{height_mm} mm"
        )
    inner_r = max(0.0, corner_r - wall_mm)

    outer_poly = _rounded_rect_ccw(width_mm, height_mm, corner_r)
    inner_poly = _rounded_rect_ccw(inner_w, inner_h, inner_r)
    cs = m3d.CrossSection([outer_poly]) - m3d.CrossSection([inner_poly])
    if cs.is_empty():
        raise ValueError("Hollow tube CrossSection is empty")
    mf = m3d.Manifold.extrude(cs, height=length_mm).transform(RX_MINUS_90_3X4)
    meta = {
        "profile": "rect",
        "width_mm": width_mm,
        "height_mm": height_mm,
        "wall_thickness_mm": wall_mm,
        "length_mm": length_mm,
        "corner_radius_mm": corner_r,
    }
    return mf, meta


def _extract_triangles(manifold: m3d.Manifold) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Extract contiguous `(T, 3)` float64 triangle vertex arrays `(v0, v1, v2)`."""
    if manifold.is_empty():
        empty = np.zeros((0, 3), dtype=np.float64)
        return empty, empty, empty
    mesh64 = manifold.to_mesh64()
    verts = np.asarray(mesh64.vert_properties[:, :3], dtype=np.float64)
    tris = np.asarray(mesh64.tri_verts, dtype=np.int64)
    if verts.size == 0 or tris.size == 0:
        empty = np.zeros((0, 3), dtype=np.float64)
        return empty, empty, empty
    return (
        np.ascontiguousarray(verts[tris[:, 0]]),
        np.ascontiguousarray(verts[tris[:, 1]]),
        np.ascontiguousarray(verts[tris[:, 2]]),
    )


def raycast_triangles_moller_trumbore(
    ray_origin: np.ndarray,
    ray_dir: np.ndarray,
    v0: np.ndarray,
    v1: np.ndarray,
    v2: np.ndarray,
    *,
    t_min: float = 1e-6,
    dedup_tol_mm: float = 1e-3,
) -> List[Tuple[float, np.ndarray]]:
    """Exact pure-NumPy vectorized Möller–Trumbore ray-triangle intersection.

    Returns deduplicated hits sorted by increasing ray parameter `t >= t_min` as
    `[(t_mm, hit_point_3d), ...]`. Zero external dependencies (`rtree`/`pyembree` not needed).
    """
    if v0.shape[0] == 0:
        return []

    o = np.asarray(ray_origin, dtype=np.float64).reshape(3)
    d = np.asarray(ray_dir, dtype=np.float64).reshape(3)
    d_norm = float(np.linalg.norm(d))
    if d_norm <= 1e-12:
        return []
    d = d / d_norm

    e1 = v1 - v0
    e2 = v2 - v0
    h = np.cross(np.broadcast_to(d, e2.shape), e2)
    a = np.einsum("ij,ij->i", e1, h)
    valid = np.abs(a) > 1e-12
    if not np.any(valid):
        return []

    idx = np.flatnonzero(valid)
    f = 1.0 / a[idx]
    s = o - v0[idx]
    u = f * np.einsum("ij,ij->i", s, h[idx])
    u_ok = (u >= -1e-9) & (u <= 1.0 + 1e-9)
    if not np.any(u_ok):
        return []

    idx = idx[u_ok]
    f = f[u_ok]
    s = s[u_ok]
    u = u[u_ok]

    q = np.cross(s, e1[idx])
    v = f * (q @ d)
    v_ok = (v >= -1e-9) & ((u + v) <= 1.0 + 1e-9)
    if not np.any(v_ok):
        return []

    idx = idx[v_ok]
    f = f[v_ok]
    q = q[v_ok]

    t = f * np.einsum("ij,ij->i", e2[idx], q)
    t_ok = t >= float(t_min)
    if not np.any(t_ok):
        return []

    t_hits = np.sort(t[t_ok])
    hits: List[Tuple[float, np.ndarray]] = []
    for t_val in t_hits:
        tf = float(t_val)
        if not hits or (tf - hits[-1][0]) > dedup_tol_mm:
            hits.append((tf, o + tf * d))
    return hits


def _oriented_beam_cylinder(
    start_pt: np.ndarray,
    beam_dir: np.ndarray,
    length_mm: float,
    radius_mm: float,
    sections: int = 12,
) -> m3d.Manifold:
    """Create a watertight cylinder oriented along `beam_dir` spanning `[0, length_mm]`."""
    d = beam_dir / max(1e-12, float(np.linalg.norm(beam_dir)))
    ref = np.array([1.0, 0.0, 0.0], dtype=np.float64) if abs(float(d[0])) < 0.9 else np.array([0.0, 1.0, 0.0], dtype=np.float64)
    bx = np.cross(ref, d)
    bx /= max(1e-12, float(np.linalg.norm(bx)))
    by = np.cross(d, bx)

    mat = np.zeros((3, 4), dtype=np.float64)
    mat[:, 0] = bx
    mat[:, 1] = by
    mat[:, 2] = d
    mat[:, 3] = start_pt

    cyl = m3d.Manifold.cylinder(
        height=max(0.1, float(length_mm)),
        radius_low=max(0.05, float(radius_mm)),
        radius_high=max(0.05, float(radius_mm)),
        circular_segments=int(sections),
        center=False,
    )
    return cyl.transform(mat)


def _transform_point(pose: np.ndarray, pt: np.ndarray) -> List[float]:
    w = pose[:3, :3] @ pt + pose[:3, 3]
    return [round(float(w[0]), 5), round(float(w[1]), 5), round(float(w[2]), 5)]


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


class LaserTubePlugin:
    """Fiber laser hollow tube cutting process plugin (`IProcessPlugin`)."""

    def __init__(
        self,
        *,
        default_kerf_width_mm: float = 0.25,
        tip_crash_threshold_mm: float = 0.25,
        zero_speed_min_mm_s: float = 0.5,
        max_safe_wall_power_pct: float = 85.0,
        chuck_sync_limit_deg: float = 0.3,
    ) -> None:
        self.default_kerf_width_mm = float(default_kerf_width_mm)
        self.tip_crash_threshold_mm = float(tip_crash_threshold_mm)
        self.zero_speed_min_mm_s = float(zero_speed_min_mm_s)
        self.max_safe_wall_power_pct = float(max_safe_wall_power_pct)
        self.chuck_sync_limit_deg = float(chuck_sync_limit_deg)

        self._initial_params: Dict[str, Any] = {
            "profile": "rect",
            "width_mm": 60.0,
            "height_mm": 60.0,
            "wall_thickness_mm": 3.0,
            "length_mm": 1000.0,
            "corner_radius_mm": 6.0,
        }
        self._stock_meta: Dict[str, Any] = {}
        self._initial_stock: Optional[m3d.Manifold] = None
        self._stock: Optional[m3d.Manifold] = None
        self._ref_tris: Tuple[np.ndarray, np.ndarray, np.ndarray] = (
            np.zeros((0, 3), dtype=np.float64),
            np.zeros((0, 3), dtype=np.float64),
            np.zeros((0, 3), dtype=np.float64),
        )
        self._initial_volume_mm3: float = 0.0
        self._remaining_volume_mm3: float = 0.0
        self._removed_volume_mm3: float = 0.0
        self._mesh_version: int = 0
        self._cached_mesh_data: Optional[MeshData] = None
        self._cached_mesh_binary: Optional[bytes] = None

        self._last_valid_enc5_counts: int = 1000
        self._last_valid_height_mm: float = 1.0
        self._kerf_points_local: List[List[float]] = []
        self._kerf_segment_count: int = 0
        self._perforation_events_count: int = 0
        self._tip_crash_count: int = 0
        self._chuck_sync_error_deg: float = 0.0
        self.last_events: List[Dict[str, Any]] = []
        self.last_overlay: Dict[str, Any] = self._empty_overlay()

        self.initialize_workpiece(self._initial_params)

    def _empty_overlay(self) -> Dict[str, Any]:
        return {
            "kind": "laser_tube",
            "laser_tube": {
                "beam_active": False,
                "beam_origin_world": [0.0, 260.0, 340.0],
                "beam_hit_world": None,
                "opposite_wall_hit_world": None,
                "opposite_wall_perforation": False,
                "capacitive_height_mm": self._last_valid_height_mm,
                "enc5_counts": self._last_valid_enc5_counts,
                "freeze_z": False,
                "tip_crash": False,
                "chuck_sync_error_deg": 0.0,
                "power_pct": 0.0,
                "kerf_width_mm": self.default_kerf_width_mm,
                "kerf_points_local": [],
            },
        }

    @property
    def mesh_version(self) -> int:
        return self._mesh_version

    @property
    def removed_volume_mm3(self) -> float:
        return self._removed_volume_mm3

    @property
    def remaining_volume_mm3(self) -> float:
        return self._remaining_volume_mm3

    def initialize_workpiece(self, stock_params: Mapping[str, Any]) -> None:
        self._initial_params = dict(stock_params) if stock_params else dict(self._initial_params)
        mf, meta = build_hollow_tube_manifold(self._initial_params)
        self._stock_meta = meta
        self._initial_stock = mf
        self._stock = mf
        self._ref_tris = _extract_triangles(mf)
        self._stock_tris = self._ref_tris
        self._initial_volume_mm3 = float(mf.volume())
        self._remaining_volume_mm3 = self._initial_volume_mm3
        self._removed_volume_mm3 = 0.0
        self._mesh_version = 0
        self._cached_mesh_data = None
        self._cached_mesh_binary = None
        self._last_valid_enc5_counts = 1000
        self._last_valid_height_mm = 1.0
        self._kerf_points_local = []
        self._kerf_segment_count = 0
        self._perforation_events_count = 0
        self._tip_crash_count = 0
        self._chuck_sync_error_deg = 0.0
        self.last_events = []
        self.last_overlay = self._empty_overlay()

    def reset(self) -> None:
        self.initialize_workpiece(self._initial_params)

    def capture_checkpoint(self) -> Dict[str, Any]:
        return {
            "stock": self._stock,
            "stock_tris": self._stock_tris,
            "remaining_volume_mm3": self._remaining_volume_mm3,
            "removed_volume_mm3": self._removed_volume_mm3,
            "mesh_version": self._mesh_version,
            "last_valid_enc5_counts": self._last_valid_enc5_counts,
            "last_valid_height_mm": self._last_valid_height_mm,
            "kerf_points_local": [list(p) for p in self._kerf_points_local],
            "kerf_segment_count": self._kerf_segment_count,
            "perforation_events_count": self._perforation_events_count,
            "tip_crash_count": self._tip_crash_count,
            "chuck_sync_error_deg": self._chuck_sync_error_deg,
            "last_events": copy.deepcopy(self.last_events),
            "last_overlay": copy.deepcopy(self.last_overlay),
        }

    def restore_checkpoint(self, state: Mapping[str, Any]) -> None:
        self._stock = state["stock"]
        self._stock_tris = state["stock_tris"]
        self._remaining_volume_mm3 = float(state["remaining_volume_mm3"])
        self._removed_volume_mm3 = float(state["removed_volume_mm3"])
        self._mesh_version = int(state["mesh_version"])
        self._last_valid_enc5_counts = int(state["last_valid_enc5_counts"])
        self._last_valid_height_mm = float(state["last_valid_height_mm"])
        self._kerf_points_local = [list(p) for p in state["kerf_points_local"]]
        self._kerf_segment_count = int(state["kerf_segment_count"])
        self._perforation_events_count = int(state["perforation_events_count"])
        self._tip_crash_count = int(state["tip_crash_count"])
        self._chuck_sync_error_deg = float(state["chuck_sync_error_deg"])
        self.last_events = copy.deepcopy(list(state["last_events"]))
        self.last_overlay = copy.deepcopy(dict(state["last_overlay"]))
        self._cached_mesh_data = None
        self._cached_mesh_binary = None

    def get_link_solid(self) -> LinkSolid:
        assert self._stock is not None
        tm = manifold_to_trimesh(self._stock, color_hex=TUBE_COLOR_HEX)
        pts = sample_surface_points(tm, n_samples=256)
        return LinkSolid(
            manifold=self._stock,
            trimesh=tm,
            surface_points=pts,
            color_hex=TUBE_COLOR_HEX,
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

    def check_chuck_sync(
        self,
        a1_deg: float,
        a2_deg: float,
        *,
        max_error_deg: Optional[float] = None,
    ) -> Tuple[float, Optional[Dict[str, Any]]]:
        """Monitor dual rotary chuck synchronization: `|A1 - A2| > 0.3 deg` -> CRITICAL."""
        limit = self.chuck_sync_limit_deg if max_error_deg is None else float(max_error_deg)
        err = abs(float(a1_deg) - float(a2_deg))
        self._chuck_sync_error_deg = err
        if err > limit + 1e-12:
            ev = _make_event(
                a="chuck_a1_spindle",
                b="chuck_a2_front",
                level="CRITICAL",
                message=(
                    f"CHUCK_SYNC_ERROR: |A1 ({a1_deg:.3f} deg) - A2 ({a2_deg:.3f} deg)| = "
                    f"{err:.3f} deg > {limit:.3f} deg"
                ),
            )
            return err, ev
        return err, None

    def step_process(
        self,
        t_work_tool_prev: np.ndarray,
        t_work_tool_curr: np.ndarray,
        process_io: Mapping[str, Any],
    ) -> ProcessStepOutput:
        assert self._stock is not None
        t_prev = np.asarray(t_work_tool_prev, dtype=np.float64)
        t_curr = np.asarray(t_work_tool_curr, dtype=np.float64)
        t_world_work = np.asarray(
            process_io.get("t_world_work", np.eye(4, dtype=np.float64)),
            dtype=np.float64,
        )

        laser_on = bool(process_io.get("laser_on", process_io.get("spindle_on", False)))
        piercing = bool(process_io.get("piercing", False))
        freeze_z = bool(process_io.get("freeze_z", False))
        gas_ok = bool(process_io.get("gas_ok", True))
        is_rapid = bool(process_io.get("is_rapid", False))
        power_pct = float(process_io.get("power_pct", 80.0 if laser_on else 0.0))
        kerf_width_mm = max(0.05, float(process_io.get("kerf_width_mm", self.default_kerf_width_mm)))
        dt_s = max(1e-4, float(process_io.get("dt_s", 1.0 / 60.0)))

        origin_prev = t_prev[:3, 3]
        dir_prev = t_prev[:3, :3] @ np.array([0.0, 0.0, -1.0], dtype=np.float64)
        origin_curr = t_curr[:3, 3]
        dir_curr = t_curr[:3, :3] @ np.array([0.0, 0.0, -1.0], dtype=np.float64)

        v_tcp_mm_s = (
            float(process_io["v_tcp_mm_s"])
            if "v_tcp_mm_s" in process_io
            else float(np.linalg.norm(origin_curr - origin_prev)) / dt_s
        )

        # Raycast against LIVE cut tube (`_stock_tris`) for ENC5 capacitive height & wall perforation,
        # plus reference uncut tube (`_ref_tris`) to classify front vs opposite wall across open kerfs.
        hits_stock = raycast_triangles_moller_trumbore(
            origin_curr, dir_curr, self._stock_tris[0], self._stock_tris[1], self._stock_tris[2]
        )
        hits_ref = raycast_triangles_moller_trumbore(
            origin_curr, dir_curr, self._ref_tris[0], self._ref_tris[1], self._ref_tris[2]
        )

        events: List[Dict[str, Any]] = []
        beam_origin_world = _transform_point(t_world_work, origin_curr)

        # 1. Chuck sync monitoring (if A1/A2 provided)
        chuck_sync_err = 0.0
        chuck_fault = False
        if "a1_deg" in process_io and "a2_deg" in process_io:
            chuck_sync_err, sync_ev = self.check_chuck_sync(
                float(process_io["a1_deg"]), float(process_io["a2_deg"])
            )
            if sync_ev is not None:
                events.append(sync_ev)
                chuck_fault = True

        # 2. Capacitive Height Sensor -> ENC5 (1 um resolution) + bFreezeZ + Tip Crash Trip
        wall_mm = float(self._stock_meta.get("wall_thickness_mm", 3.0))
        ref_front: Optional[Tuple[float, np.ndarray]] = hits_ref[0] if hits_ref else None
        front_hit: Optional[Tuple[float, np.ndarray]] = None
        opp_hit: Optional[Tuple[float, np.ndarray]] = None

        if hits_stock:
            if ref_front is None or hits_stock[0][0] <= ref_front[0] + wall_mm + 2.0:
                front_hit = hits_stock[0]
                for t_h, p_h in hits_stock[1:]:
                    if (t_h - front_hit[0]) > wall_mm + 2.0:
                        opp_hit = (t_h, p_h)
                        break
            else:
                # Front wall has been cut open at origin_curr: ray hits opposite inner wall directly!
                front_hit = None
                opp_hit = hits_stock[0]

        if front_hit is None and ref_front is not None:
            # Capacitive nozzle copper ring (r = 0.35 mm): still senses surrounding metal over tiny pinholes,
            # while dropping to 25.0 mm (25000 counts) over open cut slots wider than 0.7 mm.
            d_unit = dir_curr / max(1e-12, float(np.linalg.norm(dir_curr)))
            arb = np.array([1.0, 0.0, 0.0]) if abs(float(d_unit[0])) < 0.9 else np.array([0.0, 1.0, 0.0])
            u_p = np.cross(d_unit, arb)
            u_p = u_p / max(1e-12, float(np.linalg.norm(u_p)))
            v_p = np.cross(d_unit, u_p)
            for off_vec in (0.35 * u_p, -0.35 * u_p, 0.35 * v_p, -0.35 * v_p):
                ring_hits = raycast_triangles_moller_trumbore(
                    origin_curr + off_vec,
                    dir_curr,
                    self._stock_tris[0],
                    self._stock_tris[1],
                    self._stock_tris[2],
                )
                if ring_hits and ring_hits[0][0] <= ref_front[0] + wall_mm + 2.0:
                    front_hit = ring_hits[0]
                    break

        if freeze_z:
            enc5_counts = self._last_valid_enc5_counts
            cap_height_mm = self._last_valid_height_mm
            tip_crash = False
        elif front_hit is not None:
            raw_standoff = min(25.0, max(0.0, float(front_hit[0])))
            enc5_counts = int(round(raw_standoff * 1000.0))
            cap_height_mm = enc5_counts * 0.001
            self._last_valid_enc5_counts = enc5_counts
            self._last_valid_height_mm = cap_height_mm
            tip_crash = cap_height_mm < self.tip_crash_threshold_mm
        else:
            enc5_counts = 25000
            cap_height_mm = 25.0
            tip_crash = False

        if tip_crash:
            self._tip_crash_count += 1
            hit_w = _transform_point(t_world_work, front_hit[1]) if front_hit else beam_origin_world
            events.append(
                _make_event(
                    a="laser_nozzle",
                    b="WORKPIECE_STOCK",
                    level="CRITICAL",
                    message=(
                        f"TIP_CRASH_TRIP: capacitive height {cap_height_mm:.3f} mm "
                        f"({enc5_counts} ENC5 counts) < {self.tip_crash_threshold_mm:.2f} mm"
                    ),
                    point=hit_w,
                )
            )

        # 3. Zero-Speed Laser Gate & Gas Pressure Interlock
        if laser_on and not gas_ok:
            events.append(
                _make_event(
                    a="laser_nozzle",
                    b="GAS_SUPPLY",
                    level="CRITICAL",
                    message="GAS_PRESSURE_LOW_INTERLOCK: assist gas pressure not OK, beam suppressed",
                    point=beam_origin_world,
                )
            )

        zero_speed_gated = laser_on and (not piercing) and (v_tcp_mm_s < self.zero_speed_min_mm_s)
        beam_active = (
            laser_on
            and gas_ok
            and (not is_rapid)
            and (not tip_crash)
            and (not chuck_fault)
            and (not zero_speed_gated)
            and (power_pct > 0.0)
        )

        # 4. Opposite-Wall Perforation Detection
        opposite_wall_perforation = False
        opp_hit_local: Optional[List[float]] = None
        opp_hit_world: Optional[List[float]] = None
        if opp_hit is not None:
            opp_hit_local = [round(float(v), 5) for v in opp_hit[1]]
            opp_hit_world = _transform_point(t_world_work, opp_hit[1])

        if beam_active and opp_hit is not None:
            unshielded_high_pierce = (
                piercing
                and (not bool(process_io.get("anti_slag_shield", False)))
                and power_pct >= 80.0
            )
            slow_overburn = (not piercing) and v_tcp_mm_s < 5.0 and power_pct >= 75.0
            overpower = power_pct > self.max_safe_wall_power_pct
            if overpower or unshielded_high_pierce or slow_overburn:
                opposite_wall_perforation = True
                self._perforation_events_count += 1
                perf_level = (
                    "CRITICAL"
                    if (power_pct >= 95.0 or bool(process_io.get("fail_on_perforation", False)))
                    else "ADVISORY"
                )
                events.append(
                    _make_event(
                        a="laser_nozzle",
                        b="WORKPIECE_STOCK",
                        level=perf_level,
                        message=(
                            f"OPPOSITE_WALL_PERFORATION: residual beam at {power_pct:.1f}% "
                            f"impacted opposite inner wall at {opp_hit_world}"
                        ),
                        point=opp_hit_world or beam_origin_world,
                    )
                )

        # 5. Subtractive Front-Wall Kerf Boolean Cut
        modified = False
        delta_vol = 0.0
        cut_front = front_hit if front_hit is not None else ref_front
        beam_hit_world: Optional[List[float]] = (
            _transform_point(t_world_work, cut_front[1]) if cut_front is not None else None
        )

        if beam_active and cut_front is not None:
            t_front, p_front = cut_front
            cut_depth = wall_mm + 1.5
            if opp_hit is not None:
                safe_gap = (opp_hit[0] - t_front) - 2.0
                cut_depth = min(cut_depth, max(wall_mm + 0.5, safe_gap))

            rad = 0.5 * kerf_width_mm
            cyl_start_curr = origin_curr + dir_curr * max(0.0, t_front - 0.6)
            cyl_len = cut_depth + 0.6
            cyl_curr = _oriented_beam_cylinder(cyl_start_curr, dir_curr, cyl_len, rad)

            cutter = cyl_curr
            if not piercing:
                hits_prev = raycast_triangles_moller_trumbore(
                    origin_prev, dir_prev, self._ref_tris[0], self._ref_tris[1], self._ref_tris[2]
                )
                if hits_prev:
                    t_f0, p_f0 = hits_prev[0]
                    if float(np.linalg.norm(p_front - p_f0)) > 1e-4:
                        cyl_start_prev = origin_prev + dir_prev * max(0.0, t_f0 - 0.6)
                        cyl_prev = _oriented_beam_cylinder(cyl_start_prev, dir_prev, cyl_len, rad)
                        cutter = m3d.Manifold.batch_hull([cyl_prev, cyl_curr])

            vol_before = self._remaining_volume_mm3
            new_stock = self._stock - cutter
            vol_after = 0.0 if new_stock.is_empty() else float(new_stock.volume())
            delta_vol = max(0.0, vol_before - vol_after)
            if delta_vol > 1e-6:
                self._stock = new_stock
                self._stock_tris = _extract_triangles(new_stock)
                self._remaining_volume_mm3 = vol_after
                self._removed_volume_mm3 = max(0.0, self._initial_volume_mm3 - vol_after)
                self._mesh_version += 1
                self._cached_mesh_data = None
                self._cached_mesh_binary = None
                self._kerf_segment_count += 1
                modified = True

            self._kerf_points_local.append([round(float(v), 4) for v in p_front])
            if len(self._kerf_points_local) > 2000:
                self._kerf_points_local = self._kerf_points_local[-2000:]

        self.last_events = events
        self.last_overlay = {
            "kind": "laser_tube",
            "laser_tube": {
                "beam_active": bool(beam_active),
                "beam_origin_world": beam_origin_world,
                "beam_hit_world": beam_hit_world,
                "opposite_wall_hit_world": opp_hit_world,
                "opposite_wall_perforation": bool(opposite_wall_perforation),
                "capacitive_height_mm": round(float(cap_height_mm), 4),
                "enc5_counts": int(enc5_counts),
                "freeze_z": bool(freeze_z),
                "tip_crash": bool(tip_crash),
                "chuck_sync_error_deg": round(float(chuck_sync_err), 5),
                "power_pct": round(float(power_pct if beam_active else 0.0), 2),
                "kerf_width_mm": round(float(kerf_width_mm), 4),
                "kerf_points_local": list(self._kerf_points_local[-400:]),
            },
        }

        return ProcessStepOutput(
            modified=modified,
            removed_volume_mm3=delta_vol,
            remaining_volume_mm3=self._remaining_volume_mm3,
            mesh_version=self._mesh_version,
            mesh_data=self.get_mesh_data() if modified else None,
            metrics={
                "beam_active": beam_active,
                "enc5_counts": enc5_counts,
                "capacitive_height_mm": cap_height_mm,
                "opposite_wall_perforation": opposite_wall_perforation,
                "opposite_wall_hit_local": opp_hit_local,
                "opposite_wall_hit_world": opp_hit_world,
                "zero_speed_gated": zero_speed_gated,
                "v_tcp_mm_s": v_tcp_mm_s,
                "events": events,
                "process_overlay": self.last_overlay,
            },
        )

    def inspect_result(self, query: Mapping[str, Any]) -> Dict[str, Any]:
        del query
        return {
            "machine_category": "laser_tube",
            "tube_profile": self._stock_meta,
            "initial_volume_mm3": round(self._initial_volume_mm3, 5),
            "remaining_volume_mm3": round(self._remaining_volume_mm3, 5),
            "removed_volume_mm3": round(self._removed_volume_mm3, 5),
            "kerf_segment_count": self._kerf_segment_count,
            "kerf_point_count": len(self._kerf_points_local),
            "perforation_events_count": self._perforation_events_count,
            "tip_crash_count": self._tip_crash_count,
            "last_enc5_counts": self._last_valid_enc5_counts,
            "last_capacitive_height_mm": round(self._last_valid_height_mm, 4),
            "chuck_sync_error_deg": round(self._chuck_sync_error_deg, 5),
            "mesh_version": self._mesh_version,
        }
