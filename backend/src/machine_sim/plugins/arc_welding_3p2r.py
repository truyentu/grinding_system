"""5-DOF 3P2R Arc Welding Robot Process Plugin & Closed-Form Kinematics (M6).

Implements Spec §4 (`spec-smc606-iec-5dof-3p2r-welding-robot-controller-2026-11-24.md`):
- Pure closed-form `Robot3P2RCalib`, `fk_3p2r`, `ik_3p2r` (Case A & Case B with continuous R unwrap),
  and `calc_trapezoidal_weave` (`FK(IK(...)) < 1e-12 mm`).
- `ArcWelding3P2RPlugin` (`IProcessPlugin`):
  - Swept 3D watertight weld bead (`manifold3d`) deposited on steel workpiece plate when
    `DO_ArcStart = TRUE`, scaling bead width with `weave_amp_mm` and inversely with `v_tcp_mm_s`.
  - Torch tilt angle vs workpiece normal + torch cone metadata (`ADVISORY` when `tilt > 45 deg`).
  - Wrist `R +-270 deg` cable-twist monitoring (`ADVISORY` >= 240 deg, `CRITICAL` > 270 deg).
  - Hard safety interlocks: `DO_ArcStart && DO_TouchSenseRelay` -> `CRITICAL TOUCH_SENSE_ARC_INTERLOCK`,
    `DI_TorchCrash_OK == False` -> `CRITICAL TORCH_CRASH_CLUTCH_TRIP`.
"""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass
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

PLATE_COLOR_HEX = "#94a3b8"


# ---------------------------------------------------------------------------
# Pure Closed-Form 3P2R Kinematics & Trapezoidal Weave (Spec §4.1 - §4.5)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Robot3P2RCalib:
    """Geometric calibration parameters for a right-handed `+Z` up 3P2R robot (mm)."""

    d_x: float = 0.0
    d_y: float = 0.0
    d_z: float = 600.0
    L_r: float = 0.0
    L_y: float = 85.0
    L_t: float = 220.0


def fk_3p2r(
    q_x: float,
    q_y: float,
    q_z: float,
    r_deg: float,
    t_deg: float,
    *,
    calib: Robot3P2RCalib = Robot3P2RCalib(),
) -> Tuple[np.ndarray, np.ndarray]:
    """Exact closed-form Forward Kinematics returning `(P_tcp_mm, u_torch_unit)`."""
    rad_r = math.radians(float(r_deg))
    rad_t = math.radians(float(t_deg))
    cr, sr = math.cos(rad_r), math.sin(rad_r)
    ct, st = math.cos(rad_t), math.sin(rad_t)

    u = np.array([cr * st, sr * st, -ct], dtype=np.float64)
    radial = calib.L_r + calib.L_t * st
    px = float(q_x) + calib.d_x + radial * cr - calib.L_y * sr
    py = float(q_y) + calib.d_y + radial * sr + calib.L_y * cr
    pz = float(q_z) + calib.d_z - calib.L_t * ct
    return np.array([px, py, pz], dtype=np.float64), u


def ik_3p2r(
    p_tcp: Sequence[float],
    *,
    r_deg: Optional[float] = None,
    t_deg: Optional[float] = None,
    u_axis: Optional[Sequence[float]] = None,
    prev_r_deg: float = 0.0,
    branch_sign: int = 1,
    calib: Robot3P2RCalib = Robot3P2RCalib(),
    x_limits: Tuple[float, float] = (0.0, 1000.0),
    y_limits: Tuple[float, float] = (0.0, 1000.0),
    z_limits: Tuple[float, float] = (0.0, 800.0),
    r_limit_deg: float = 270.0,
    t_limit_deg: float = 145.0,
) -> Dict[str, Any]:
    """Exact closed-form Inverse Kinematics supporting both Case A `(R, T)` and Case B `(u_axis)`."""
    p = np.asarray(p_tcp, dtype=np.float64).reshape(3)
    s_b = 1.0 if int(branch_sign) >= 0 else -1.0

    if r_deg is not None and t_deg is not None:
        resolved_r = float(r_deg)
        resolved_t = float(t_deg)
    elif u_axis is not None:
        u_raw = np.asarray(u_axis, dtype=np.float64).reshape(3)
        u_norm = float(np.linalg.norm(u_raw))
        if u_norm <= 1e-12:
            raise ValueError(f"u_axis must be a non-zero 3D vector, got {u_axis}")
        u_unit = u_raw / u_norm
        u_xy = math.hypot(float(u_unit[0]), float(u_unit[1]))
        if u_xy < 1e-7:
            resolved_r = float(prev_r_deg)
            resolved_t = 0.0 if float(u_unit[2]) <= 0.0 else s_b * 180.0
        else:
            resolved_t = s_b * math.degrees(math.atan2(u_xy, -float(u_unit[2])))
            r_raw = math.degrees(math.atan2(s_b * float(u_unit[1]), s_b * float(u_unit[0])))
            resolved_r = r_raw + 360.0 * round((float(prev_r_deg) - r_raw) / 360.0)
    else:
        raise ValueError("Provide either (r_deg, t_deg) or u_axis to ik_3p2r()")

    rad_r = math.radians(resolved_r)
    rad_t = math.radians(resolved_t)
    cr, sr = math.cos(rad_r), math.sin(rad_r)
    ct, st = math.cos(rad_t), math.sin(rad_t)

    radial = calib.L_r + calib.L_t * st
    q_x = float(p[0]) - calib.d_x - radial * cr + calib.L_y * sr
    q_y = float(p[1]) - calib.d_y - radial * sr - calib.L_y * cr
    q_z = float(p[2]) - calib.d_z + calib.L_t * ct
    u_out = np.array([cr * st, sr * st, -ct], dtype=np.float64)

    out_of_range = (
        abs(resolved_r) > r_limit_deg + 1e-9
        or abs(resolved_t) > t_limit_deg + 1e-9
        or q_x < x_limits[0] - 1e-9
        or q_x > x_limits[1] + 1e-9
        or q_y < y_limits[0] - 1e-9
        or q_y > y_limits[1] + 1e-9
        or q_z < z_limits[0] - 1e-9
        or q_z > z_limits[1] + 1e-9
    )

    return {
        "q_x": q_x,
        "q_y": q_y,
        "q_z": q_z,
        "r_deg": resolved_r,
        "t_deg": resolved_t,
        "u_axis": u_out,
        "out_of_range": bool(out_of_range),
    }


def calc_trapezoidal_weave(
    phase: float,
    amp_mm: float,
    toe_dwell_ratio: float = 0.25,
) -> float:
    """Symmetric trapezoidal weave waveform in `[-amp_mm, +amp_mm]` with left/right toe dwell."""
    amp = float(amp_mm)
    if abs(amp) <= 1e-12:
        return 0.0
    p = float(phase) % 1.0
    d = max(0.0, min(0.45, float(toe_dwell_ratio)))
    r = 0.25 - 0.5 * d  # quarter-cycle ramp fraction; 4*r + 2*d == 1.0

    if p < r:
        return amp * (p / max(1e-9, r))
    if p < r + d:
        return amp
    if p < 3.0 * r + d:
        frac = (p - (r + d)) / max(1e-9, 2.0 * r)
        return amp * (1.0 - 2.0 * frac)
    if p < 3.0 * r + 2.0 * d:
        return -amp
    frac = (p - (3.0 * r + 2.0 * d)) / max(1e-9, r)
    return -amp * (1.0 - frac)


# ---------------------------------------------------------------------------
# ArcWelding3P2RPlugin (IProcessPlugin)
# ---------------------------------------------------------------------------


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


class ArcWelding3P2RPlugin:
    """5-DOF 3P2R MIG/MAG Arc Welding process plugin (`IProcessPlugin`)."""

    def __init__(
        self,
        *,
        calib: Robot3P2RCalib = Robot3P2RCalib(),
        torch_cone_half_angle_deg: float = 22.0,
        torch_stickout_mm: float = 15.0,
        max_advisory_tilt_deg: float = 45.0,
        cable_twist_warn_deg: float = 240.0,
        cable_twist_limit_deg: float = 270.0,
    ) -> None:
        self.calib = calib
        self.torch_cone_half_angle_deg = float(torch_cone_half_angle_deg)
        self.torch_stickout_mm = float(torch_stickout_mm)
        self.max_advisory_tilt_deg = float(max_advisory_tilt_deg)
        self.cable_twist_warn_deg = float(cable_twist_warn_deg)
        self.cable_twist_limit_deg = float(cable_twist_limit_deg)

        self._initial_params: Dict[str, Any] = {
            "width_mm": 400.0,
            "length_mm": 300.0,
            "thickness_mm": 20.0,
        }
        self._width_mm: float = 400.0
        self._length_mm: float = 300.0
        self._thickness_mm: float = 20.0
        self._stock: Optional[m3d.Manifold] = None
        self._initial_volume_mm3: float = 0.0
        self._remaining_volume_mm3: float = 0.0
        self._deposited_volume_mm3: float = 0.0
        self._mesh_version: int = 0
        self._cached_mesh_data: Optional[MeshData] = None
        self._cached_mesh_binary: Optional[bytes] = None
        self._bead_segments_local: List[Dict[str, Any]] = []
        self._max_tilt_deg: float = 0.0
        self._max_abs_wrist_r_deg: float = 0.0
        self.last_events: List[Dict[str, Any]] = []
        self.last_overlay: Dict[str, Any] = {}

        self.initialize_workpiece(self._initial_params)

    def _empty_overlay(self) -> Dict[str, Any]:
        return {
            "kind": "welder_3p2r",
            "welder_3p2r": {
                "arc_active": False,
                "torch_tip_world": [400.0, 500.0, 640.0],
                "torch_axis_world": [0.0, 0.0, -1.0],
                "torch_tilt_deg": 0.0,
                "torch_cone_half_angle_deg": self.torch_cone_half_angle_deg,
                "torch_stickout_mm": self.torch_stickout_mm,
                "bead_width_mm": 0.0,
                "bead_height_mm": 0.0,
                "weave_amp_mm": 0.0,
                "v_tcp_mm_s": 0.0,
                "wrist_r_deg": 0.0,
                "cable_twist_level": "NORMAL",
                "bead_segments_local": [],
            },
        }

    @property
    def mesh_version(self) -> int:
        return self._mesh_version

    @property
    def removed_volume_mm3(self) -> float:
        return 0.0

    @property
    def deposited_volume_mm3(self) -> float:
        return self._deposited_volume_mm3

    @property
    def remaining_volume_mm3(self) -> float:
        return self._remaining_volume_mm3

    def initialize_workpiece(self, stock_params: Mapping[str, Any]) -> None:
        self._initial_params = dict(stock_params) if stock_params else dict(self._initial_params)
        self._width_mm = float(self._initial_params.get("width_mm", 400.0))
        self._length_mm = float(self._initial_params.get("length_mm", 300.0))
        self._thickness_mm = float(self._initial_params.get("thickness_mm", 20.0))
        if self._width_mm <= 0.0 or self._length_mm <= 0.0 or self._thickness_mm <= 0.0:
            raise ValueError("Weld plate dimensions must all be > 0")

        plate = m3d.Manifold.cube(
            [self._width_mm, self._length_mm, self._thickness_mm], center=False
        ).translate([-0.5 * self._width_mm, -0.5 * self._length_mm, 0.0])

        self._stock = plate
        self._initial_volume_mm3 = float(plate.volume())
        self._remaining_volume_mm3 = self._initial_volume_mm3
        self._deposited_volume_mm3 = 0.0
        self._mesh_version = 0
        self._cached_mesh_data = None
        self._cached_mesh_binary = None
        self._bead_segments_local = []
        self._max_tilt_deg = 0.0
        self._max_abs_wrist_r_deg = 0.0
        self.last_events = []
        self.last_overlay = self._empty_overlay()

    def reset(self) -> None:
        self.initialize_workpiece(self._initial_params)

    def capture_checkpoint(self) -> Dict[str, Any]:
        return {
            "stock": self._stock,
            "remaining_volume_mm3": self._remaining_volume_mm3,
            "deposited_volume_mm3": self._deposited_volume_mm3,
            "mesh_version": self._mesh_version,
            "bead_segments_local": copy.deepcopy(self._bead_segments_local),
            "max_tilt_deg": self._max_tilt_deg,
            "max_abs_wrist_r_deg": self._max_abs_wrist_r_deg,
            "last_events": copy.deepcopy(self.last_events),
            "last_overlay": copy.deepcopy(self.last_overlay),
        }

    def restore_checkpoint(self, state: Mapping[str, Any]) -> None:
        self._stock = state["stock"]
        self._remaining_volume_mm3 = float(state["remaining_volume_mm3"])
        self._deposited_volume_mm3 = float(state["deposited_volume_mm3"])
        self._mesh_version = int(state["mesh_version"])
        self._bead_segments_local = copy.deepcopy(list(state["bead_segments_local"]))
        self._max_tilt_deg = float(state["max_tilt_deg"])
        self._max_abs_wrist_r_deg = float(state["max_abs_wrist_r_deg"])
        self.last_events = copy.deepcopy(list(state["last_events"]))
        self.last_overlay = copy.deepcopy(dict(state["last_overlay"]))
        self._cached_mesh_data = None
        self._cached_mesh_binary = None

    def get_link_solid(self) -> LinkSolid:
        assert self._stock is not None
        tm = manifold_to_trimesh(self._stock, color_hex=PLATE_COLOR_HEX)
        pts = sample_surface_points(tm, n_samples=256)
        return LinkSolid(
            manifold=self._stock,
            trimesh=tm,
            surface_points=pts,
            color_hex=PLATE_COLOR_HEX,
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

    def _build_bead_segment_manifold(
        self,
        p0: np.ndarray,
        p1: np.ndarray,
        bead_width_mm: float,
        bead_height_mm: float,
    ) -> m3d.Manifold:
        """Build a watertight 3D semi-elliptical weld bead crown spanning `p0 -> p1`."""
        half_w = 0.5 * float(bead_width_mm)
        h = float(bead_height_mm)
        dome = m3d.Manifold.sphere(radius=1.0, circular_segments=12).scale([half_w, half_w, h])
        d0 = dome.translate([float(p0[0]), float(p0[1]), self._thickness_mm])
        if float(np.linalg.norm(p1[:2] - p0[:2])) <= 1e-4:
            return d0
        d1 = dome.translate([float(p1[0]), float(p1[1]), self._thickness_mm])
        return m3d.Manifold.batch_hull([d0, d1])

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

        arc_start = bool(
            process_io.get(
                "DO_ArcStart",
                process_io.get("arc_start", process_io.get("spindle_on", False)),
            )
        )
        touch_sense_relay = bool(
            process_io.get("DO_TouchSenseRelay", process_io.get("touch_sense_relay", False))
        )
        torch_crash_ok = bool(
            process_io.get("DI_TorchCrash_OK", process_io.get("torch_crash_ok", True))
        )
        gas_flow_ok = bool(
            process_io.get("DI_GasFlow_OK", process_io.get("gas_flow_ok", True))
        )
        is_rapid = bool(process_io.get("is_rapid", False))
        weave_amp_mm = max(0.0, float(process_io.get("weave_amp_mm", 0.0)))
        dt_s = max(1e-4, float(process_io.get("dt_s", 1.0 / 60.0)))

        axes_dict = process_io.get("axes")
        if "wrist_r_deg" in process_io:
            wrist_r_deg = float(process_io["wrist_r_deg"])
        elif isinstance(axes_dict, Mapping) and "R" in axes_dict:
            wrist_r_deg = float(axes_dict["R"])
        else:
            wrist_r_deg = 0.0

        p0 = t_prev[:3, 3]
        p1 = t_curr[:3, 3]
        u_local = t_curr[:3, :3] @ np.array([0.0, 0.0, -1.0], dtype=np.float64)
        u_norm = float(np.linalg.norm(u_local))
        if u_norm > 1e-12:
            u_local = u_local / u_norm

        tip_world = _transform_point(t_world_work, p1)
        axis_world = _transform_dir(t_world_work, u_local)

        # Torch tilt angle relative to plate normal (+Z in workpiece local frame)
        cos_tilt = max(-1.0, min(1.0, float(-u_local[2])))
        torch_tilt_deg = math.degrees(math.acos(cos_tilt))
        self._max_tilt_deg = max(self._max_tilt_deg, torch_tilt_deg)
        self._max_abs_wrist_r_deg = max(self._max_abs_wrist_r_deg, abs(wrist_r_deg))

        events: List[Dict[str, Any]] = []
        interlock_tripped = False

        # 1. Mutual-exclusion interlock: DO_ArcStart && DO_TouchSenseRelay
        if arc_start and touch_sense_relay:
            interlock_tripped = True
            events.append(
                _make_event(
                    a="weld_torch",
                    b="TOUCH_SENSE_RELAY",
                    level="CRITICAL",
                    message=(
                        "TOUCH_SENSE_ARC_INTERLOCK: DO_ArcStart and DO_TouchSenseRelay "
                        "cannot be energized simultaneously"
                    ),
                    point=tip_world,
                )
            )

        # 2. Torch collision clutch trip
        if not torch_crash_ok:
            interlock_tripped = True
            events.append(
                _make_event(
                    a="weld_torch",
                    b="TORCH_CLUTCH",
                    level="CRITICAL",
                    message="TORCH_CRASH_CLUTCH_TRIP: DI_TorchCrash_OK opened (torch impact detected)",
                    point=tip_world,
                )
            )

        # 3. Wrist R +-270 deg cable-twist monitoring
        abs_r = abs(wrist_r_deg)
        if abs_r > self.cable_twist_limit_deg + 1e-9:
            cable_twist_level = "CRITICAL"
            interlock_tripped = True
            events.append(
                _make_event(
                    a="wrist_r_yoke",
                    b="WELD_CABLE_HARNESS",
                    level="CRITICAL",
                    message=(
                        f"WELD_CABLE_TWIST_LIMIT_EXCEEDED: |R| = {abs_r:.2f} deg > "
                        f"{self.cable_twist_limit_deg:.1f} deg"
                    ),
                    point=tip_world,
                )
            )
        elif abs_r >= self.cable_twist_warn_deg - 1e-9:
            cable_twist_level = "ADVISORY"
            events.append(
                _make_event(
                    a="wrist_r_yoke",
                    b="WELD_CABLE_HARNESS",
                    level="ADVISORY",
                    message=(
                        f"WELD_CABLE_TWIST_WARNING: |R| = {abs_r:.2f} deg >= "
                        f"{self.cable_twist_warn_deg:.1f} deg (recommend Cable Unwind)"
                    ),
                    point=tip_world,
                )
            )
        else:
            cable_twist_level = "NORMAL"

        # 4. Torch tilt advisory (> 45 deg)
        if torch_tilt_deg > self.max_advisory_tilt_deg + 1e-6:
            events.append(
                _make_event(
                    a="weld_torch",
                    b="WORKPIECE_STOCK",
                    level="ADVISORY",
                    message=(
                        f"TORCH_TILT_ADVISORY: torch tilt {torch_tilt_deg:.2f} deg > "
                        f"{self.max_advisory_tilt_deg:.1f} deg"
                    ),
                    point=tip_world,
                )
            )

        seg_dist_mm = float(np.linalg.norm(p1 - p0))
        v_tcp_mm_s = (
            float(process_io["v_tcp_mm_s"])
            if "v_tcp_mm_s" in process_io
            else (seg_dist_mm / dt_s)
        )

        arc_active = arc_start and gas_flow_ok and (not is_rapid) and (not interlock_tripped)
        bead_width_mm = 0.0
        bead_height_mm = 0.0
        modified = False
        added_vol = 0.0

        if arc_active:
            v_eff = max(2.0, v_tcp_mm_s)
            base_w = 18.0 / math.sqrt(v_eff)
            bead_width_mm = max(3.0, min(26.0, base_w + 2.0 * weave_amp_mm))
            bead_height_mm = max(1.2, min(6.0, 7.5 / math.sqrt(v_eff)))

            # Deposit bead if wire tip is within arc gap of plate top surface & footprint
            hw = 0.5 * self._width_mm + 5.0
            hl = 0.5 * self._length_mm + 5.0
            in_footprint = (
                abs(float(p1[0])) <= hw
                and abs(float(p1[1])) <= hl
                and -3.0 <= (float(p1[2]) - self._thickness_mm) <= 15.0
            )
            if in_footprint:
                bead_mf = self._build_bead_segment_manifold(p0, p1, bead_width_mm, bead_height_mm)
                vol_before = self._remaining_volume_mm3
                new_stock = self._stock + bead_mf
                vol_after = float(new_stock.volume())
                added_vol = max(0.0, vol_after - vol_before)
                if added_vol > 1e-6:
                    self._stock = new_stock
                    self._remaining_volume_mm3 = vol_after
                    self._deposited_volume_mm3 = max(0.0, vol_after - self._initial_volume_mm3)
                    self._mesh_version += 1
                    self._cached_mesh_data = None
                    self._cached_mesh_binary = None
                    modified = True

                self._bead_segments_local.append(
                    {
                        "p0": [round(float(p0[0]), 4), round(float(p0[1]), 4), round(self._thickness_mm, 4)],
                        "p1": [round(float(p1[0]), 4), round(float(p1[1]), 4), round(self._thickness_mm, 4)],
                        "width_mm": round(bead_width_mm, 4),
                        "height_mm": round(bead_height_mm, 4),
                    }
                )
                if len(self._bead_segments_local) > 1000:
                    self._bead_segments_local = self._bead_segments_local[-1000:]

        self.last_events = events
        self.last_overlay = {
            "kind": "welder_3p2r",
            "welder_3p2r": {
                "arc_active": bool(arc_active),
                "torch_tip_world": tip_world,
                "torch_axis_world": axis_world,
                "torch_tilt_deg": round(float(torch_tilt_deg), 4),
                "torch_cone_half_angle_deg": self.torch_cone_half_angle_deg,
                "torch_stickout_mm": self.torch_stickout_mm,
                "bead_width_mm": round(float(bead_width_mm), 4),
                "bead_height_mm": round(float(bead_height_mm), 4),
                "weave_amp_mm": round(float(weave_amp_mm), 4),
                "v_tcp_mm_s": round(float(v_tcp_mm_s), 4),
                "wrist_r_deg": round(float(wrist_r_deg), 4),
                "cable_twist_level": cable_twist_level,
                "bead_segments_local": list(self._bead_segments_local),
            },
        }

        return ProcessStepOutput(
            modified=modified,
            removed_volume_mm3=0.0,
            remaining_volume_mm3=self._remaining_volume_mm3,
            mesh_version=self._mesh_version,
            mesh_data=self.get_mesh_data() if modified else None,
            metrics={
                "arc_active": arc_active,
                "deposited_delta_mm3": added_vol,
                "deposited_volume_mm3": self._deposited_volume_mm3,
                "bead_width_mm": bead_width_mm,
                "bead_height_mm": bead_height_mm,
                "torch_tilt_deg": torch_tilt_deg,
                "cable_twist_level": cable_twist_level,
                "events": events,
                "process_overlay": self.last_overlay,
            },
        )

    def inspect_result(self, query: Mapping[str, Any]) -> Dict[str, Any]:
        del query
        widths = [float(s["width_mm"]) for s in self._bead_segments_local]
        heights = [float(s["height_mm"]) for s in self._bead_segments_local]
        return {
            "machine_category": "welder_3p2r",
            "initial_volume_mm3": round(self._initial_volume_mm3, 5),
            "remaining_volume_mm3": round(self._remaining_volume_mm3, 5),
            "deposited_volume_mm3": round(self._deposited_volume_mm3, 5),
            "bead_segment_count": len(self._bead_segments_local),
            "mean_bead_width_mm": round(float(np.mean(widths)), 4) if widths else 0.0,
            "mean_bead_height_mm": round(float(np.mean(heights)), 4) if heights else 0.0,
            "max_torch_tilt_deg": round(self._max_tilt_deg, 4),
            "max_abs_wrist_r_deg": round(self._max_abs_wrist_r_deg, 4),
            "mesh_version": self._mesh_version,
        }
