"""Peak Penetration Plasticity Memory & Multi-Step Sheet-Metal Folding (M4-U3).

Implements `M4-U3-shared-sim-studio-architecture.md` §3.1-§3.2:
- `SheetMetalPlasticMemory`: Monotonic peak penetration memory (`d_peak`) per active bend `k`
  with elastic hysteresis unloading (`Decompression` & `AngleCheckReHit`) preventing rubber-band
  rebound to 180 deg, plus explicit multi-step bend commit (`front_chain[]` / `rear_chain[]`
  with optional `flip_part` 180-deg part rotation).
- `build_multistep_sheet_manifolds`: Recursive multi-step sheet-metal manifold builder conserving
  volume (`>= 99%`) with clean bend transitions and trimmed non-adjacent segment manifolds for
  Rule 8 self-intersection detection (`E22 <-> E22`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import manifold3d as m3d
import numpy as np

DEFAULT_SPRINGBACK_DEG = 2.0
DEFAULT_DECOMP_DIST_MM = 0.6


def _compute_inner_bend_radius_mm(v_opening_mm: float) -> float:
    if v_opening_mm <= 0.0:
        raise ValueError(f"v_opening_mm must be > 0, got {v_opening_mm}")
    return 0.16 * float(v_opening_mm)


def _compute_bend_angle_from_penetration(
    penetration_depth_mm: float,
    max_penetration_mm: float,
    loaded_target_angle_deg: float,
) -> float:
    d = max(0.0, float(penetration_depth_mm))
    if d <= 1e-9 or max_penetration_mm <= 1e-9:
        return 180.0
    loaded_alpha = max(15.0, min(179.9, float(loaded_target_angle_deg)))
    theta_max_rad = math.radians(0.5 * (180.0 - loaded_alpha))
    k_cal = math.tan(theta_max_rad) / float(max_penetration_mm)
    theta_rad = math.atan(k_cal * d)
    alpha = 180.0 - 2.0 * math.degrees(theta_rad)
    return max(15.0, min(180.0, alpha))


@dataclass
class ActiveBendMemory:
    """Monotonic peak penetration & springback state for active bend `k`."""

    bend_index: int = 1
    d_max_mm: float = 5.42
    target_unloaded_angle_deg: float = 90.0
    springback_deg: float = DEFAULT_SPRINGBACK_DEG
    decomp_dist_mm: float = DEFAULT_DECOMP_DIST_MM
    d_peak_mm: float = 0.0
    alpha_loaded_min_deg: float = 180.0
    alpha_unloaded_deg: float = 180.0
    effective_springback_deg: float = 0.0
    current_angle_deg: float = 180.0
    current_d_sheet_mm: float = 0.0


@dataclass
class CommittedBendSegment:
    """Permanently folded flange segment recorded after a multi-step bend completes."""

    bend_index: int
    side: str  # "front" or "rear"
    length_mm: float
    angle_deg: float
    direction: str = "up"  # "up" or "down"
    flipped_after: bool = False

    def to_chain_entry(self) -> Dict[str, Any]:
        return {
            "bend_index": self.bend_index,
            "length_mm": float(self.length_mm),
            "angle_deg": float(self.angle_deg),
            "direction": str(self.direction),
        }

    def to_dict(self) -> Dict[str, Any]:
        return {
            "bend_index": self.bend_index,
            "side": self.side,
            "length_mm": round(float(self.length_mm), 4),
            "angle_deg": round(float(self.angle_deg), 4),
            "direction": self.direction,
            "flipped_after": self.flipped_after,
        }


class SheetMetalPlasticMemory:
    """Persistent plastic-deformation memory for `E22_sheet_metal` across phases and bends.

    Invariants:
    1. `d_peak_mm` is monotonically non-decreasing during an active bend step.
    2. Elastic unloading during `Decompression` or `AngleCheckReHit` relaxes smoothly from
       `alpha_loaded_min_deg` toward `alpha_unloaded_deg` over `decomp_dist_mm` and NEVER
       springs back to 180 deg.
    3. Transitioning to `Idle`, `Positioning`, or `Completed` NEVER resets `d_peak_mm` or
       `committed_bends`; only explicit `reset()` or `commit_active_bend()` alters history.
    """

    def __init__(self) -> None:
        self.active: ActiveBendMemory = ActiveBendMemory()
        self.committed_bends: List[CommittedBendSegment] = []
        self.front_chain: List[Dict[str, Any]] = []
        self.rear_chain: List[Dict[str, Any]] = []

    def configure_step(
        self,
        *,
        bend_index: int,
        d_max_mm: float,
        target_unloaded_angle_deg: float,
        springback_deg: float = DEFAULT_SPRINGBACK_DEG,
        decomp_dist_mm: float = DEFAULT_DECOMP_DIST_MM,
        preserve_peak: bool = False,
    ) -> None:
        """Configure kinematics/springback targets for the active bend step."""
        d_max = max(0.1, float(d_max_mm))
        target_unloaded = max(15.0, min(179.9, float(target_unloaded_angle_deg)))
        sb = max(0.0, float(springback_deg))
        decomp = max(1e-3, float(decomp_dist_mm))
        if preserve_peak and self.active.bend_index == int(bend_index):
            self.active.d_max_mm = d_max
            self.active.target_unloaded_angle_deg = target_unloaded
            self.active.springback_deg = sb
            self.active.decomp_dist_mm = decomp
            return
        self.active = ActiveBendMemory(
            bend_index=int(bend_index),
            d_max_mm=d_max,
            target_unloaded_angle_deg=target_unloaded,
            springback_deg=sb,
            decomp_dist_mm=decomp,
        )

    def update(self, d_eff_mm: float) -> Tuple[float, float]:
        """Update plastic deformation from effective punch penetration `d_eff_mm`.

        Returns `(alpha_curr_deg, d_sheet_mm)`.
        """
        d = max(0.0, float(d_eff_mm))
        a = self.active
        loaded_target = max(15.0, a.target_unloaded_angle_deg - a.springback_deg)

        if d > a.d_peak_mm + 1e-9:
            # Active plastic loading (or AngleCheckReHit deeper re-hit pass)
            a.d_peak_mm = d
            alpha_loaded = _compute_bend_angle_from_penetration(d, a.d_max_mm, loaded_target)
            a.alpha_loaded_min_deg = min(a.alpha_loaded_min_deg, alpha_loaded)
            denom = max(1e-6, 180.0 - loaded_target)
            progress = min(1.0, max(0.0, (180.0 - a.alpha_loaded_min_deg) / denom))
            a.effective_springback_deg = a.springback_deg * progress
            a.alpha_unloaded_deg = min(180.0, a.alpha_loaded_min_deg + a.effective_springback_deg)
            a.current_angle_deg = a.alpha_loaded_min_deg
            a.current_d_sheet_mm = d
            return a.current_angle_deg, a.current_d_sheet_mm

        if a.d_peak_mm > 1e-9:
            # Elastic unloading / Decompression / AngleCheckReHit lift / Idle hold
            retract = max(0.0, a.d_peak_mm - d)
            u = min(1.0, retract / max(1e-4, a.decomp_dist_mm))
            alpha_curr = a.alpha_loaded_min_deg + a.effective_springback_deg * u
            a.current_angle_deg = min(180.0, max(a.alpha_loaded_min_deg, alpha_curr))
            a.current_d_sheet_mm = d if d > 1e-9 else 0.0
            return a.current_angle_deg, a.current_d_sheet_mm

        # Sheet has never been penetrated in this active bend
        a.current_angle_deg = 180.0
        a.current_d_sheet_mm = 0.0
        return 180.0, 0.0

    def commit_active_bend(
        self,
        *,
        side: str = "rear",
        flange_length_mm: float = 80.0,
        direction: str = "up",
        flip_part: bool = False,
        next_bend_index: Optional[int] = None,
        next_d_max_mm: Optional[float] = None,
        next_target_unloaded_angle_deg: Optional[float] = None,
    ) -> CommittedBendSegment:
        """Freeze the active bend angle into `front_chain`/`rear_chain` and advance step."""
        angle_final = (
            self.active.alpha_unloaded_deg
            if self.active.d_peak_mm > 1e-9
            else self.active.target_unloaded_angle_deg
        )
        side_norm = "front" if str(side).lower() == "front" else "rear"
        dir_norm = "down" if str(direction).lower() == "down" else "up"
        seg = CommittedBendSegment(
            bend_index=self.active.bend_index,
            side=side_norm,
            length_mm=max(5.0, float(flange_length_mm)),
            angle_deg=max(15.0, min(179.0, float(angle_final))),
            direction=dir_norm,
            flipped_after=bool(flip_part),
        )
        self.committed_bends.append(seg)
        entry = seg.to_chain_entry()
        if side_norm == "front":
            # Newest committed bend is closest to the next active bend line
            self.front_chain.insert(0, entry)
        else:
            self.rear_chain.insert(0, entry)

        if flip_part:
            # 180 deg rotation around World +Y swaps front and rear flange chains
            self.front_chain, self.rear_chain = self.rear_chain, self.front_chain

        nxt_idx = int(next_bend_index) if next_bend_index is not None else (self.active.bend_index + 1)
        self.configure_step(
            bend_index=nxt_idx,
            d_max_mm=next_d_max_mm if next_d_max_mm is not None else self.active.d_max_mm,
            target_unloaded_angle_deg=(
                next_target_unloaded_angle_deg
                if next_target_unloaded_angle_deg is not None
                else self.active.target_unloaded_angle_deg
            ),
            springback_deg=self.active.springback_deg,
            decomp_dist_mm=self.active.decomp_dist_mm,
        )
        return seg

    def reset(
        self,
        *,
        bend_index: int = 1,
        d_max_mm: Optional[float] = None,
        target_unloaded_angle_deg: Optional[float] = None,
    ) -> None:
        """Explicitly reset the blank to flat unbent state (invoked by reset endpoint / new program)."""
        self.committed_bends.clear()
        self.front_chain.clear()
        self.rear_chain.clear()
        self.configure_step(
            bend_index=bend_index,
            d_max_mm=d_max_mm if d_max_mm is not None else self.active.d_max_mm,
            target_unloaded_angle_deg=(
                target_unloaded_angle_deg
                if target_unloaded_angle_deg is not None
                else self.active.target_unloaded_angle_deg
            ),
            springback_deg=self.active.springback_deg,
            decomp_dist_mm=self.active.decomp_dist_mm,
        )

    def snapshot_summary(self) -> Dict[str, Any]:
        return {
            "active_bend_index": self.active.bend_index,
            "d_peak_mm": round(float(self.active.d_peak_mm), 4),
            "alpha_loaded_min_deg": round(float(self.active.alpha_loaded_min_deg), 4),
            "alpha_unloaded_deg": round(float(self.active.alpha_unloaded_deg), 4),
            "committed_bends": [cb.to_dict() for cb in self.committed_bends],
            "front_chain": list(self.front_chain),
            "rear_chain": list(self.rear_chain),
        }


# ---------------------------------------------------------------------------
# Recursive Multi-Step Sheet-Metal Manifold Builder (Volume-Conserving)
# ---------------------------------------------------------------------------


def _extrude_2d_ccw(
    poly_xy: Sequence[Tuple[float, float]],
    depth_z: float,
    z_center: float = 0.0,
) -> m3d.Manifold:
    pts = [(float(x), float(y)) for x, y in poly_xy]
    area2 = 0.0
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        area2 += x0 * y1 - x1 * y0
    if area2 < 0.0:
        pts.reverse()
    cs = m3d.CrossSection([pts])
    mf = m3d.Manifold.extrude(cs, height=float(depth_z))
    return mf.translate([0.0, 0.0, float(z_center) - 0.5 * float(depth_z)])


def _build_ribbon_rect(
    p0: Tuple[float, float],
    direction: Tuple[float, float],
    normal: Tuple[float, float],
    length: float,
    thickness: float,
    depth_z: float,
    z_center: float = 0.0,
) -> m3d.Manifold:
    dx, dy = direction
    nx, ny = normal
    q0 = (p0[0], p0[1])
    q1 = (p0[0] + dx * length, p0[1] + dy * length)
    q2 = (q1[0] + nx * thickness, q1[1] + ny * thickness)
    q3 = (q0[0] + nx * thickness, q0[1] + ny * thickness)
    return _extrude_2d_ccw([q0, q1, q2, q3], depth_z, z_center=z_center)


def _append_recursive_chain(
    *,
    side: str,
    chain: Sequence[Mapping[str, Any]],
    start_tip: Tuple[float, float],
    start_dir: Tuple[float, float],
    start_norm: Tuple[float, float],
    thickness: float,
    depth_z: float,
    combined: m3d.Manifold,
    component_manifolds: List[Tuple[str, m3d.Manifold]],
) -> m3d.Manifold:
    """Recursively attach `front_chain[]` or `rear_chain[]` segments preserving rigid orientation.

    Each segment `(t_i, n_i)` rotates cleanly in the local `(dir, norm)` basis so:
    - `direction="up"` turns toward `+norm` (inward/top face of the sheet),
    - `direction="down"` turns toward `-norm` (outward/bottom face),
    - `new_dir = cos(turn) * dir + (dir_sign * sin(turn)) * norm`,
    - `new_norm = -(dir_sign * sin(turn)) * dir + cos(turn) * norm`.
    Because `(new_dir, new_norm)` is an exact orthonormal 2D rotation of `(dir, norm)`,
    multi-bend U/Z/C chains are 100% rigid-motion invariant when the active hinge folds,
    conserving sheet volume (`>= 99%`) across all angles.
    """
    curr_tip = start_tip
    curr_dir = start_dir
    curr_norm = start_norm
    parent_tag = "front_wing" if side == "front" else "rear_wing"

    for idx, seg in enumerate(chain):
        seg_len = max(5.0, float(seg.get("length_mm", 60.0)))
        seg_angle = max(15.0, min(175.0, float(seg.get("angle_deg", 90.0))))
        seg_dir_mode = str(seg.get("direction", "up")).lower()
        turn_rad = math.pi - math.radians(seg_angle)
        dir_sign = 1.0 if seg_dir_mode == "up" else -1.0

        c_t = math.cos(turn_rad)
        s_t = math.sin(turn_rad) * dir_sign
        new_dir = (
            c_t * curr_dir[0] + s_t * curr_norm[0],
            c_t * curr_dir[1] + s_t * curr_norm[1],
        )
        new_norm = (
            -s_t * curr_dir[0] + c_t * curr_norm[0],
            -s_t * curr_dir[1] + c_t * curr_norm[1],
        )

        # Corner anchor keeping exact sheet-face alignment & watertight weld overlap
        if dir_sign > 0.0:
            # Turning toward +norm (inner face corner): weld onto inner corner (tip + t * curr_norm)
            inner_corner = (
                curr_tip[0] + thickness * curr_norm[0],
                curr_tip[1] + thickness * curr_norm[1],
            )
            # Outer corner of new segment is inner_corner - t * new_norm - weld_back * new_dir
            weld_back = 0.5 * thickness
            anchor = (
                inner_corner[0] - thickness * new_norm[0] - weld_back * new_dir[0],
                inner_corner[1] - thickness * new_norm[1] - weld_back * new_dir[1],
            )
            eff_len = seg_len + weld_back
            next_tip = (
                anchor[0] + eff_len * new_dir[0],
                anchor[1] + eff_len * new_dir[1],
            )
        else:
            # Turning toward -norm (outer face corner): weld onto outer corner curr_tip
            weld_back = 0.5 * thickness
            anchor = (
                curr_tip[0] - weld_back * new_dir[0],
                curr_tip[1] - weld_back * new_dir[1],
            )
            eff_len = seg_len + weld_back
            next_tip = (
                anchor[0] + eff_len * new_dir[0],
                anchor[1] + eff_len * new_dir[1],
            )

        seg_mf = _build_ribbon_rect(anchor, new_dir, new_norm, eff_len, thickness, depth_z)
        combined = combined + seg_mf

        # Trimmed non-adjacent copy (starts 5 mm past joint) for Rule 8 self-intersection check
        trim_margin = min(5.0, 0.25 * seg_len)
        if seg_len > trim_margin + 1.0:
            trim_anchor = (
                anchor[0] + (weld_back + trim_margin) * new_dir[0],
                anchor[1] + (weld_back + trim_margin) * new_dir[1],
            )
            seg_trim = _build_ribbon_rect(
                trim_anchor, new_dir, new_norm, seg_len - trim_margin, thickness, depth_z
            )
            comp_name = f"chain_{side}_{idx}_parent_{parent_tag}"
            component_manifolds.append((comp_name, seg_trim))
            parent_tag = f"chain_{side}_{idx}"

        curr_tip = next_tip
        curr_dir = new_dir
        curr_norm = new_norm

    return combined


def build_multistep_sheet_manifolds(
    *,
    thickness_mm: float,
    bend_length_mm: float,
    front_flange_mm: float,
    rear_flange_mm: float,
    v_opening_mm: float,
    penetration_depth_mm: float,
    bend_angle_deg: float,
    front_chain: Sequence[Mapping[str, Any]] = (),
    rear_chain: Sequence[Mapping[str, Any]] = (),
    prior_flanges: Sequence[Mapping[str, Any]] = (),
    box_ears: Sequence[Mapping[str, Any]] = (),
    arc_segments: int = 16,
) -> Tuple[m3d.Manifold, List[Tuple[str, m3d.Manifold]]]:
    """Construct watertight multi-step articulated `E22` manifold + named sub-solids."""
    t = float(thickness_mm)
    l_z = float(bend_length_mm)
    l_front = float(front_flange_mm)
    l_rear = float(rear_flange_mm)
    r_i = _compute_inner_bend_radius_mm(v_opening_mm)
    r_o = r_i + t
    d = max(0.0, float(penetration_depth_mm))
    alpha = max(15.0, min(180.0, float(bend_angle_deg)))
    theta = math.radians(0.5 * (180.0 - alpha))

    component_manifolds: List[Tuple[str, m3d.Manifold]] = []

    if theta < 1e-4:
        poly = [
            (-l_front, 0.0),
            (l_rear, 0.0),
            (l_rear, t),
            (-l_front, t),
        ]
        base_mf = _extrude_2d_ccw(poly, l_z)
        front_tip = (-l_front, 0.0)
        front_dir = (-1.0, 0.0)
        front_norm = (0.0, 1.0)
        rear_tip = (l_rear, 0.0)
        rear_dir = (1.0, 0.0)
        rear_norm = (0.0, 1.0)
        component_manifolds.append(
            ("front_wing", _extrude_2d_ccw([(-l_front, 0.0), (-1.0, 0.0), (-1.0, t), (-l_front, t)], l_z))
        )
        component_manifolds.append(
            ("rear_wing", _extrude_2d_ccw([(1.0, 0.0), (l_rear, 0.0), (l_rear, t), (1.0, t)], l_z))
        )
    else:
        y_c = -d + r_o
        s_arc = 2.0 * theta * (r_i + 0.5 * t)
        l_f_eff = max(0.5, l_front - 0.5 * s_arc)
        l_r_eff = max(0.5, l_rear - 0.5 * s_arc)

        sin_t = math.sin(theta)
        cos_t = math.cos(theta)

        p_out_f = (-r_o * sin_t, y_c - r_o * cos_t)
        p_out_r = (r_o * sin_t, y_c - r_o * cos_t)
        front_dir = (-cos_t, sin_t)
        front_norm = (sin_t, cos_t)
        rear_dir = (cos_t, sin_t)
        rear_norm = (-sin_t, cos_t)

        tip_out_f = (p_out_f[0] + l_f_eff * front_dir[0], p_out_f[1] + l_f_eff * front_dir[1])
        tip_in_f = (tip_out_f[0] + t * front_norm[0], tip_out_f[1] + t * front_norm[1])
        tip_out_r = (p_out_r[0] + l_r_eff * rear_dir[0], p_out_r[1] + l_r_eff * rear_dir[1])
        tip_in_r = (tip_out_r[0] + t * rear_norm[0], tip_out_r[1] + t * rear_norm[1])

        outer_arc: List[Tuple[float, float]] = []
        inner_arc: List[Tuple[float, float]] = []
        n_seg = max(8, int(arc_segments))
        for i in range(n_seg + 1):
            phi = -theta + (2.0 * theta * i) / n_seg
            outer_arc.append((r_o * math.sin(phi), y_c - r_o * math.cos(phi)))
        for i in range(n_seg, -1, -1):
            phi = -theta + (2.0 * theta * i) / n_seg
            inner_arc.append((r_i * math.sin(phi), y_c - r_i * math.cos(phi)))

        contour: List[Tuple[float, float]] = [tip_out_f]
        contour.extend(outer_arc)
        contour.append(tip_out_r)
        contour.append(tip_in_r)
        contour.extend(inner_arc)
        contour.append(tip_in_f)

        base_mf = _extrude_2d_ccw(contour, l_z)
        front_tip = tip_out_f
        rear_tip = tip_out_r

        if l_f_eff > 1.5:
            f_start = (p_out_f[0] + 1.0 * front_dir[0], p_out_f[1] + 1.0 * front_dir[1])
            component_manifolds.append(
                ("front_wing", _build_ribbon_rect(f_start, front_dir, front_norm, max(0.5, l_f_eff - 1.0), t, l_z))
            )
        if l_r_eff > 1.5:
            r_start = (p_out_r[0] + 1.0 * rear_dir[0], p_out_r[1] + 1.0 * rear_dir[1])
            component_manifolds.append(
                ("rear_wing", _build_ribbon_rect(r_start, rear_dir, rear_norm, max(0.5, l_r_eff - 1.0), t, l_z))
            )

    combined = base_mf

    # Recursive multi-step front & rear flange chains
    if front_chain:
        combined = _append_recursive_chain(
            side="front",
            chain=front_chain,
            start_tip=front_tip,
            start_dir=front_dir,
            start_norm=front_norm,
            thickness=t,
            depth_z=l_z,
            combined=combined,
            component_manifolds=component_manifolds,
        )
    if rear_chain:
        combined = _append_recursive_chain(
            side="rear",
            chain=rear_chain,
            start_tip=rear_tip,
            start_dir=rear_dir,
            start_norm=rear_norm,
            thickness=t,
            depth_z=l_z,
            combined=combined,
            component_manifolds=component_manifolds,
        )

    # Legacy single-hop prior_flanges support
    for idx, pf in enumerate(prior_flanges):
        side = str(pf.get("side", "front"))
        pf_len = max(5.0, float(pf.get("length_mm", 80.0)))
        pf_angle = max(15.0, min(175.0, float(pf.get("angle_deg", 90.0))))
        pf_dir_mode = str(pf.get("direction", "up"))
        turn_rad = math.pi - math.radians(pf_angle)
        dir_sign = 1.0 if pf_dir_mode == "up" else -1.0

        if side == "front":
            base_tip, base_t, base_n = front_tip, front_dir, front_norm
            parent_tag = "front_wing"
        else:
            base_tip, base_t, base_n = rear_tip, rear_dir, rear_norm
            parent_tag = "rear_wing"

        c_turn = math.cos(turn_rad)
        s_turn = math.sin(turn_rad) * dir_sign
        new_dir = (
            c_turn * base_t[0] + s_turn * base_n[0],
            c_turn * base_t[1] + s_turn * base_n[1],
        )
        new_norm = (-new_dir[1], new_dir[0]) if side == "front" else (new_dir[1], -new_dir[0])
        if new_norm[0] * base_n[0] + new_norm[1] * base_n[1] < 0.0:
            new_norm = (-new_norm[0], -new_norm[1])

        anchor = (
            base_tip[0] - 0.5 * t * base_t[0] + (0.5 * t if pf_dir_mode == "up" else 0.0) * base_n[0],
            base_tip[1] - 0.5 * t * base_t[1] + (0.5 * t if pf_dir_mode == "up" else 0.0) * base_n[1],
        )
        pf_mf = _build_ribbon_rect(anchor, new_dir, new_norm, pf_len, t, l_z)
        combined = combined + pf_mf

        trim_anchor = (anchor[0] + 5.0 * new_dir[0], anchor[1] + 5.0 * new_dir[1])
        if pf_len > 6.0:
            pf_trim = _build_ribbon_rect(trim_anchor, new_dir, new_norm, pf_len - 5.0, t, l_z)
            component_manifolds.append((f"prior_{idx}_{parent_tag}", pf_trim))

    # Box side-wall ears (Cavalieri vertical-shear profile above inner sheet surface)
    def _sheet_inner_y(x_q: float) -> float:
        if theta < 1e-4:
            return t
        ax = abs(x_q)
        x_hinge_in = r_i * math.sin(theta)
        y_c_loc = -d + r_o
        if ax <= x_hinge_in:
            return y_c_loc - math.sqrt(max(0.0, r_i * r_i - ax * ax))
        y_hinge_in = y_c_loc - r_i * math.cos(theta)
        return y_hinge_in + (ax - x_hinge_in) * math.tan(theta)

    for ear in box_ears:
        side = str(ear.get("side", "left"))
        ear_h = max(10.0, float(ear.get("height_mm", 80.0)))
        ear_t = max(1.0, float(ear.get("thickness_mm", t)))
        ear_x_span = max(2.0, float(ear.get("x_span_mm", min(l_front, l_rear, 80.0))))
        z_pos = (-0.5 * l_z + 0.5 * ear_t) if side == "left" else (0.5 * l_z - 0.5 * ear_t)
        weld_eps = 0.02
        xs_ear = np.linspace(-ear_x_span, ear_x_span, 25)
        bot_pts = [(float(xv), _sheet_inner_y(float(xv)) - weld_eps) for xv in xs_ear]
        top_pts = [(float(xv), _sheet_inner_y(float(xv)) + ear_h) for xv in reversed(xs_ear)]
        ear_mf = _extrude_2d_ccw(bot_pts + top_pts, ear_t, z_center=z_pos)
        combined = combined + ear_mf

    return combined, component_manifolds


def are_adjacent_sheet_components(name_a: str, name_b: str) -> bool:
    """Return True if two named sheet components share a direct bend corner."""
    if name_a.endswith(f"_{name_b}") or name_b.endswith(f"_{name_a}"):
        return True
    if f"_parent_{name_b}" in name_a or f"_parent_{name_a}" in name_b:
        return True
    # Check chain_{side}_{k}_parent_{parent_tag} where parent_tag is chain_{side}_{k-1}
    base_a = name_a.split("_parent_")[0]
    base_b = name_b.split("_parent_")[0]
    if f"_parent_{base_b}" in name_a or f"_parent_{base_a}" in name_b:
        return True
    return False
