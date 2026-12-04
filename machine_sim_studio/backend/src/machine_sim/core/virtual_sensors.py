"""Virtual Sensor & Sub-0.1 um Probe Bisection Engine (v1.1).

Implements frozen contract `collision-and-safety.v1.1.md` §3 and ADR-006:
- Exact rising-edge contact detection (`d(t_{k-1}) > 0` to `d(t_k) <= 0`) using
  AABB broadphase + exact `manifold3d` intersection.
- Adaptive binary bisection guaranteeing BOTH `>= 12` iterations AND `< 0.1 um`
  (`< 1e-4 mm`) latch precision even across multi-millimeter approach steps.
- Hardware-faithful `Input-Stop` semantics: latches `q(t*)` (never post-stop
  overshoot pose), computes 3D overtravel against `overtravel_limit_mm` (`1.5 mm`),
  emits `GUARD_TRIP` with `fault_code="SETTER_OVERTRAVEL_BROKEN"` on breach, and
  provides `latch_and_freeze_segment(...)` to freeze remaining segment frames
  and disarm the probe.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, FrozenSet, List, Mapping, Optional, Sequence, Tuple, Union

import numpy as np

from machine_sim.core.collision_engine import (
    ProcessIOState,
    _aabb_tuples_overlap,
    _compute_world_aabb_tuple,
    is_link_feature_enabled,
)
from machine_sim.core.geometry_builder import LinkSolid, build_link_solid
from machine_sim.core.kinematic_tree import (
    KinematicState,
    KinematicTreeSolver,
    _invert_orthonormal,
)
from machine_sim.core.manifest_schema import (
    CollisionLevel,
    LinkSpec,
    MachineManifest,
    VirtualSensorSpec,
)

MIN_BISECTION_ITERS = 12
DEFAULT_TARGET_PRECISION_MM = 2.5e-5  # 0.025 um -> guaranteed << 0.1 um
MAX_BISECTION_ITERS = 40


@dataclass
class ProbeTriggerEvent:
    """Hardware-faithful probe latch event emitted on armed rising-edge contact."""

    sensor_id: str
    plc_input: str
    fraction_t: float
    latched_axes: Dict[str, float]
    overtravel_mm: float
    overtravel_exceeded: bool
    fault_code: Optional[str]
    level: CollisionLevel = "GUARD_TRIP"
    bisection_iterations: int = MIN_BISECTION_ITERS


@dataclass
class ProbeSegmentResult:
    """Result of executing `latch_and_freeze_segment` across a probe motion segment."""

    frames: List[Dict[str, float]]
    trigger_event: Optional[ProbeTriggerEvent]
    trigger_index: Optional[int]


def _interpolate_axes(
    axes_prev: Mapping[str, float],
    axes_curr: Mapping[str, float],
    t: float,
) -> Dict[str, float]:
    keys = set(axes_prev.keys()) | set(axes_curr.keys())
    out: Dict[str, float] = {}
    for k in keys:
        v0 = float(axes_prev.get(k, axes_curr.get(k, 0.0)))
        v1 = float(axes_curr.get(k, axes_prev.get(k, 0.0)))
        out[k] = v0 + t * (v1 - v0)
    return out


class VirtualSensorEngine:
    """Evaluates armed virtual contact probes with adaptive sub-0.1 um bisection."""

    def __init__(
        self,
        manifest: MachineManifest,
        solver: KinematicTreeSolver,
        solids: Optional[Mapping[str, LinkSolid]] = None,
        *,
        base_dir: Optional[Union[str, Path]] = None,
        min_bisection_iters: int = MIN_BISECTION_ITERS,
        target_precision_mm: float = DEFAULT_TARGET_PRECISION_MM,
        max_bisection_iters: int = MAX_BISECTION_ITERS,
    ) -> None:
        self.manifest = manifest
        self.solver = solver
        self._min_iters = max(MIN_BISECTION_ITERS, int(min_bisection_iters))
        self._target_precision_mm = min(5.0e-5, max(1.0e-7, float(target_precision_mm)))
        self._max_iters = max(self._min_iters, int(max_bisection_iters))

        self._link_by_id: Dict[str, LinkSpec] = {link.id: link for link in manifest.links}
        self._stretch_links: FrozenSet[str] = solver.linear_stretch_link_ids
        self._sensor_by_id: Dict[str, VirtualSensorSpec] = {
            s.id: s for s in manifest.virtual_sensors
        }

        self._static_solids: Dict[str, LinkSolid] = {}
        for link in manifest.links:
            if link.id in self._stretch_links:
                continue
            if not is_link_feature_enabled(link, manifest):
                continue
            if solids is not None:
                if link.id in solids:
                    self._static_solids[link.id] = solids[link.id]
            else:
                self._static_solids[link.id] = build_link_solid(link, base_dir=base_dir)

        self._dynamic_solids: Dict[str, Tuple[LinkSolid, Optional[str]]] = {}

    def set_dynamic_solid(
        self,
        body_id: str,
        solid: LinkSolid,
        *,
        mount_name: Optional[str] = "workpiece",
    ) -> None:
        """Register or update a dynamic target solid (e.g., WORKPIECE_STOCK)."""
        self._dynamic_solids[body_id] = (solid, mount_name)

    def remove_dynamic_solid(self, body_id: str) -> None:
        """Remove a previously registered dynamic solid."""
        self._dynamic_solids.pop(body_id, None)

    def _visibility_group_of(self, body_id: str) -> Optional[str]:
        link = self._link_by_id.get(body_id)
        if link is not None:
            return link.visibility_group
        if body_id == "WORKPIECE_STOCK":
            return "WORKPIECE"
        return None

    def _body_solid_and_pose(
        self,
        body_id: str,
        state: KinematicState,
        extra_poses: Mapping[str, np.ndarray],
    ) -> Optional[Tuple[LinkSolid, np.ndarray]]:
        if body_id in self._static_solids:
            pose = state.link_poses.get(body_id)
            if pose is None:
                return None
            return self._static_solids[body_id], pose
        if body_id in self._dynamic_solids:
            solid, mount_name = self._dynamic_solids[body_id]
            if body_id in extra_poses:
                pose = np.asarray(extra_poses[body_id], dtype=np.float64)
            elif mount_name is not None and mount_name in state.mount_poses:
                pose = state.mount_poses[mount_name]
            else:
                pose = np.eye(4, dtype=np.float64)
            return solid, pose
        return None

    def _resolve_target_ids(self, sensor: VirtualSensorSpec) -> List[str]:
        targets: List[str] = []
        tg = sensor.target_group
        tg_lower = tg.lower()

        for bid in self._static_solids:
            if bid == sensor.sensor_link:
                continue
            if tg == "*" or bid == tg:
                targets.append(bid)
                continue
            grp = self._visibility_group_of(bid)
            if grp is not None and grp.lower() == tg_lower:
                targets.append(bid)

        for bid, (_solid, mount_name) in self._dynamic_solids.items():
            if bid == sensor.sensor_link:
                continue
            if tg == "*" or bid == tg:
                targets.append(bid)
                continue
            grp = self._visibility_group_of(bid)
            if grp is not None and grp.lower() == tg_lower:
                targets.append(bid)
                continue
            if mount_name is not None and mount_name.lower() == tg_lower:
                targets.append(bid)

        return targets

    def _detect_contact(
        self,
        sensor: VirtualSensorSpec,
        state: KinematicState,
        extra_poses: Mapping[str, np.ndarray],
    ) -> Optional[str]:
        """Return first target body ID with strict interior overlap (volume > 0), else None."""
        sensor_pair = self._body_solid_and_pose(sensor.sensor_link, state, extra_poses)
        if sensor_pair is None:
            return None
        sensor_solid, sensor_pose = sensor_pair
        sensor_aabb = _compute_world_aabb_tuple(
            sensor_solid.local_center, sensor_solid.local_half_extents, sensor_pose
        )
        sensor_mf = None

        for target_id in self._resolve_target_ids(sensor):
            target_pair = self._body_solid_and_pose(target_id, state, extra_poses)
            if target_pair is None:
                continue
            target_solid, target_pose = target_pair
            target_aabb = _compute_world_aabb_tuple(
                target_solid.local_center, target_solid.local_half_extents, target_pose
            )
            if not _aabb_tuples_overlap(sensor_aabb, target_aabb):
                continue

            if sensor_mf is None:
                sensor_mf = sensor_solid.manifold.transform(sensor_pose[:3, :])
            target_mf = target_solid.manifold.transform(target_pose[:3, :])
            inter = sensor_mf ^ target_mf
            if not inter.is_empty() and float(inter.volume()) > 0.0:
                return target_id
        return None

    def _relative_displacement_mm(
        self,
        sensor_link: str,
        target_id: str,
        state_a: KinematicState,
        state_b: KinematicState,
        extra_poses: Mapping[str, np.ndarray],
    ) -> float:
        s_a = self._body_solid_and_pose(sensor_link, state_a, extra_poses)
        t_a = self._body_solid_and_pose(target_id, state_a, extra_poses)
        s_b = self._body_solid_and_pose(sensor_link, state_b, extra_poses)
        t_b = self._body_solid_and_pose(target_id, state_b, extra_poses)
        if s_a is None or t_a is None or s_b is None or t_b is None:
            return 0.0
        rel_a = _invert_orthonormal(t_a[1]) @ s_a[1]
        rel_b = _invert_orthonormal(t_b[1]) @ s_b[1]
        return float(np.linalg.norm(rel_b[:3, 3] - rel_a[:3, 3]))

    def _is_sensor_armed(
        self,
        sensor: VirtualSensorSpec,
        io_state: ProcessIOState,
    ) -> bool:
        return (
            sensor.id in io_state.armed_probes
            or sensor.sensor_link in io_state.armed_probes
        )

    def _disarm_sensor(
        self,
        sensor: VirtualSensorSpec,
        io_state: ProcessIOState,
    ) -> None:
        io_state.armed_probes.discard(sensor.id)
        io_state.armed_probes.discard(sensor.sensor_link)

    def _compute_adaptive_iters(
        self,
        axes_prev: Mapping[str, float],
        axes_curr: Mapping[str, float],
        rel_step_mm: float,
    ) -> int:
        keys = set(axes_prev.keys()) | set(axes_curr.keys())
        axis_sq = sum(
            (float(axes_curr.get(k, 0.0)) - float(axes_prev.get(k, 0.0))) ** 2
            for k in keys
        )
        step_dist_mm = max(math.sqrt(axis_sq), float(rel_step_mm))
        if step_dist_mm <= 0.0:
            return self._min_iters
        needed = math.ceil(math.log2(max(1.0, step_dist_mm / self._target_precision_mm)))
        return min(self._max_iters, max(self._min_iters, needed))

    def check_step(
        self,
        axes_prev: Mapping[str, float],
        axes_curr: Mapping[str, float],
        io_state: ProcessIOState,
        *,
        extra_poses: Optional[Mapping[str, np.ndarray]] = None,
        extra_decel_overshoot_mm: float = 0.0,
        auto_disarm: bool = False,
    ) -> Optional[ProbeTriggerEvent]:
        """Check armed contact probes for rising-edge contact across [axes_prev -> axes_curr]."""
        if not io_state.armed_probes:
            return None

        extra = extra_poses or {}
        state_prev = self.solver.solve(axes_prev, enforce_limits=False)
        state_curr = self.solver.solve(axes_curr, enforce_limits=False)

        earliest_event: Optional[ProbeTriggerEvent] = None
        earliest_sensor: Optional[VirtualSensorSpec] = None

        for sensor in self.manifest.virtual_sensors:
            if not self._is_sensor_armed(sensor, io_state):
                continue

            # Rising-edge invariant: must be separated at t=0 and contacting at t=1
            if self._detect_contact(sensor, state_prev, extra) is not None:
                continue
            hit_target = self._detect_contact(sensor, state_curr, extra)
            if hit_target is None:
                continue

            rel_step_mm = self._relative_displacement_mm(
                sensor.sensor_link, hit_target, state_prev, state_curr, extra
            )
            iters = self._compute_adaptive_iters(axes_prev, axes_curr, rel_step_mm)

            lo = 0.0
            hi = 1.0
            active_target = hit_target
            for _ in range(iters):
                mid = 0.5 * (lo + hi)
                q_mid = _interpolate_axes(axes_prev, axes_curr, mid)
                state_mid = self.solver.solve(q_mid, enforce_limits=False)
                mid_hit = self._detect_contact(sensor, state_mid, extra)
                if mid_hit is not None:
                    hi = mid
                    active_target = mid_hit
                else:
                    lo = mid

            t_star = 0.5 * (lo + hi)
            latched_axes = _interpolate_axes(axes_prev, axes_curr, t_star)
            state_latched = self.solver.solve(latched_axes, enforce_limits=False)

            geom_overtravel_mm = self._relative_displacement_mm(
                sensor.sensor_link, active_target, state_latched, state_curr, extra
            )
            overtravel_mm = geom_overtravel_mm + float(extra_decel_overshoot_mm)
            overtravel_exceeded = overtravel_mm > float(sensor.overtravel_limit_mm) + 1e-12
            fault_code = "SETTER_OVERTRAVEL_BROKEN" if overtravel_exceeded else None

            event = ProbeTriggerEvent(
                sensor_id=sensor.id,
                plc_input=sensor.plc_input,
                fraction_t=t_star,
                latched_axes=latched_axes,
                overtravel_mm=overtravel_mm,
                overtravel_exceeded=overtravel_exceeded,
                fault_code=fault_code,
                level="GUARD_TRIP",
                bisection_iterations=iters,
            )
            if earliest_event is None or event.fraction_t < earliest_event.fraction_t:
                earliest_event = event
                earliest_sensor = sensor

        if earliest_event is not None and auto_disarm and earliest_sensor is not None:
            self._disarm_sensor(earliest_sensor, io_state)

        return earliest_event

    def latch_and_freeze_segment(
        self,
        segment_frames: Sequence[Mapping[str, float]],
        io_state: ProcessIOState,
        *,
        extra_poses: Optional[Mapping[str, np.ndarray]] = None,
        extra_decel_overshoot_mm: float = 0.0,
    ) -> ProbeSegmentResult:
        """Execute hardware-faithful Input-Stop across a probe motion segment.

        Scans consecutive frames in `segment_frames`. On first armed rising-edge
        contact at index `k`:
        - Latches exact `q(t*)` via adaptive `>= 12`-step bisection (`< 0.1 um`),
        - Freezes frame `k` and all remaining frames `k+1..N-1` strictly at `q(t*)`,
        - Disarms the triggered probe in `io_state.armed_probes`.
        """
        out_frames: List[Dict[str, float]] = [
            {k: float(v) for k, v in frame.items()} for frame in segment_frames
        ]
        if len(out_frames) < 2:
            return ProbeSegmentResult(
                frames=out_frames,
                trigger_event=None,
                trigger_index=None,
            )

        for idx in range(1, len(out_frames)):
            event = self.check_step(
                out_frames[idx - 1],
                out_frames[idx],
                io_state,
                extra_poses=extra_poses,
                extra_decel_overshoot_mm=extra_decel_overshoot_mm,
                auto_disarm=True,
            )
            if event is not None:
                frozen_pose = dict(event.latched_axes)
                for rem_idx in range(idx, len(out_frames)):
                    out_frames[rem_idx] = dict(frozen_pose)
                return ProbeSegmentResult(
                    frames=out_frames,
                    trigger_event=event,
                    trigger_index=idx,
                )

        return ProbeSegmentResult(
            frames=out_frames,
            trigger_event=None,
            trigger_index=None,
        )
