"""Timeline TrajectoryPlayer with Stop-on-Critical and hardware-faithful Input-Stop Latch.

Built strictly on top of M1 headless core APIs:
- `KinematicTreeSolver.solve(...)`
- `CollisionEngine.check(...)`
- `VirtualSensorEngine.check_step(...)`
- `build_link_solid(...)`, `build_workpiece_blank_solid(...)`
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple, Union

import numpy as np

from machine_sim.core.collision_engine import (
    CollisionEngine,
    CollisionEvent,
    CollisionReport,
    ProcessIOState,
)
from machine_sim.core.geometry_builder import (
    LinkSolid,
    build_link_solid,
    build_workpiece_blank_solid,
)
from machine_sim.core.kinematic_tree import KinematicState, KinematicTreeSolver
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.core.virtual_sensors import (
    ProbeTriggerEvent,
    VirtualSensorEngine,
    _interpolate_axes,
)
from machine_sim.plugins.base_plugin import IProcessPlugin, ProcessStepOutput

WORKPIECE_ID = "WORKPIECE_STOCK"


def home_axes_for_manifest(manifest: MachineManifest) -> Dict[str, float]:
    """Return canonical home axis positions from manifest axis_mapping."""
    return {
        axis_name: float(manifest.get_joint(joint_id).home)
        for axis_name, joint_id in manifest.axis_mapping.items()
    }


@dataclass
class FrameRecord:
    """Single discrete simulation frame expanded from a cycle waypoint."""

    frame_index: int
    segment_index: int
    label: str
    axes: Dict[str, float]
    spindle_on: bool
    is_rapid: bool
    arm_probe: bool
    kin_state: Optional[KinematicState] = None
    collision_report: Optional[CollisionReport] = None
    probe_event: Optional[ProbeTriggerEvent] = None
    process_output: Optional[ProcessStepOutput] = None
    source_line: Optional[int] = None
    source_text: Optional[str] = None
    step_id: Optional[int] = None
    active_pocket: Optional[str] = None
    active_tool_id: Optional[str] = None
    feed_mode: Optional[str] = None
    process_io: Optional[Dict[str, Any]] = None


def _clone_frame_template(f: FrameRecord) -> FrameRecord:
    return FrameRecord(
        frame_index=f.frame_index,
        segment_index=f.segment_index,
        label=f.label,
        axes=dict(f.axes),
        spindle_on=f.spindle_on,
        is_rapid=f.is_rapid,
        arm_probe=f.arm_probe,
        source_line=f.source_line,
        source_text=f.source_text,
        step_id=f.step_id,
        active_pocket=f.active_pocket,
        active_tool_id=f.active_tool_id,
        feed_mode=f.feed_mode,
        process_io=dict(f.process_io) if f.process_io is not None else None,
    )


@dataclass
class RunSummary:
    """Aggregate execution summary produced by `TrajectoryPlayer.run_all()`."""

    total_frames_executed: int
    crashed: bool
    crash_frame_index: Optional[int]
    probe_events: List[ProbeTriggerEvent] = field(default_factory=list)
    process_contact_frames: int = 0
    total_removed_volume_mm3: float = 0.0


class TrajectoryPlayer:
    """Deterministic waypoint trajectory player with Input-Stop probe latching."""

    def __init__(
        self,
        manifest: MachineManifest,
        solver: KinematicTreeSolver,
        collision: CollisionEngine,
        sensors: VirtualSensorEngine,
        frames: List[FrameRecord],
        *,
        solids: Optional[Dict[str, LinkSolid]] = None,
        workpiece_solid: Optional[LinkSolid] = None,
        cycle_name: str = "Cycle",
        start_axes: Optional[Mapping[str, float]] = None,
        waypoints: Optional[Sequence[Mapping[str, Any]]] = None,
        process_plugin: Optional[IProcessPlugin] = None,
        tool_swap_callback: Optional[Callable[[FrameRecord], None]] = None,
    ) -> None:
        self.manifest = manifest
        self.solver = solver
        self.collision = collision
        self.sensors = sensors
        self.solids: Dict[str, LinkSolid] = solids or {}
        self.workpiece_solid: Optional[LinkSolid] = workpiece_solid
        self.cycle_name: str = cycle_name
        self.process_plugin: Optional[IProcessPlugin] = process_plugin
        self.tool_swap_callback: Optional[Callable[[FrameRecord], None]] = tool_swap_callback
        self._last_plugin_frame_index: Optional[int] = None
        self._last_work_to_tool: Optional[np.ndarray] = None
        self._plugin_checkpoints: Dict[int, Dict[str, Any]] = {}
        self.plugin_replay_epoch: int = 0
        self._synced_stock_obj_id: Optional[Any] = None
        self._fast_collision: Optional[Any] = None
        self._fast_collision_sig: Optional[Tuple[Any, ...]] = None
        self._watchlist_uses_workpiece: bool = any(
            WORKPIECE_ID in pair for pair in manifest.collision_rules.watchlist
        )
        self._rotary_axes: set[str] = {
            ax
            for ax, jid in manifest.axis_mapping.items()
            if manifest.get_joint(jid).type == "revolute"
        } | {"A", "B", "C"}
        self._start_axes: Dict[str, float] = (
            {k: float(v) for k, v in start_axes.items()}
            if start_axes is not None
            else home_axes_for_manifest(manifest)
        )
        self._waypoints: List[Dict[str, Any]] = [
            {
                "label": str(wp.get("label", f"Segment {idx + 1}")),
                "axes": {k: float(v) for k, v in wp["axes"].items()},
                "spindle_on": bool(wp.get("spindle_on", False)),
                "is_rapid": bool(wp.get("is_rapid", False)),
                "arm_probe": bool(wp.get("arm_probe", False)),
                "steps": max(1, int(wp.get("steps", 10))),
            }
            for idx, wp in enumerate(waypoints or ())
        ]
        self._initial_frames_template: List[FrameRecord] = [
            _clone_frame_template(f) for f in frames
        ]
        self.frames: List[FrameRecord] = []
        self.cursor: int = 0
        self.last_latch: Optional[ProbeTriggerEvent] = None
        self._latched_segments: Dict[int, Tuple[int, ProbeTriggerEvent]] = {}
        self._restore_frames_from_template()

    def _restore_frames_from_template(self) -> None:
        self.frames = [_clone_frame_template(f) for f in self._initial_frames_template]

    def update_solids_and_engines(
        self,
        *,
        solids: Optional[Dict[str, LinkSolid]] = None,
        collision: Optional[CollisionEngine] = None,
        sensors: Optional[VirtualSensorEngine] = None,
        manifest: Optional[MachineManifest] = None,
    ) -> None:
        """Update runtime solids / collision / sensor references after live tool hot-swap."""
        if manifest is not None:
            self.manifest = manifest
        if solids is not None:
            self.solids = solids
        if collision is not None:
            self.collision = collision
            self._synced_stock_obj_id = None
            self._fast_collision = None
            self._fast_collision_sig = None
        if sensors is not None:
            self.sensors = sensors
            self._synced_stock_obj_id = None

    @classmethod
    def from_manifest_and_frames(
        cls,
        manifest: MachineManifest,
        base_dir: Union[str, Path],
        frames: Sequence[FrameRecord],
        *,
        cycle_name: str = "G-Code Program",
        solids: Optional[Dict[str, LinkSolid]] = None,
        workpiece_solid: Optional[LinkSolid] = None,
        solver: Optional[KinematicTreeSolver] = None,
        collision: Optional[CollisionEngine] = None,
        sensors: Optional[VirtualSensorEngine] = None,
        process_plugin: Optional[IProcessPlugin] = None,
        start_axes: Optional[Mapping[str, float]] = None,
    ) -> "TrajectoryPlayer":
        """Construct a TrajectoryPlayer directly from precompiled FrameRecords."""
        m_dir = Path(base_dir)
        link_solids = (
            solids
            if solids is not None
            else {link.id: build_link_solid(link, base_dir=m_dir) for link in manifest.links}
        )
        kin_solver = solver if solver is not None else KinematicTreeSolver(manifest)
        col_engine = collision if collision is not None else CollisionEngine(manifest, link_solids)
        sensor_engine = (
            sensors
            if sensors is not None
            else VirtualSensorEngine(manifest, kin_solver, link_solids)
        )
        if workpiece_solid is not None:
            col_engine.set_dynamic_solid(WORKPIECE_ID, workpiece_solid, mount_name="workpiece")
            sensor_engine.set_dynamic_solid(WORKPIECE_ID, workpiece_solid, mount_name="workpiece")

        resolved_start = (
            {k: float(v) for k, v in start_axes.items()}
            if start_axes is not None
            else home_axes_for_manifest(manifest)
        )
        return cls(
            manifest=manifest,
            solver=kin_solver,
            collision=col_engine,
            sensors=sensor_engine,
            frames=list(frames),
            solids=link_solids,
            workpiece_solid=workpiece_solid,
            cycle_name=cycle_name,
            start_axes=resolved_start,
            waypoints=(),
            process_plugin=process_plugin,
        )

    @classmethod
    def from_manifest_and_msteps(
        cls,
        manifest: MachineManifest,
        base_dir: Union[str, Path],
        msteps_doc: Any,
        *,
        max_steps_per_block: int = 30,
        solids: Optional[Dict[str, LinkSolid]] = None,
        workpiece_solid: Optional[LinkSolid] = None,
        solver: Optional[KinematicTreeSolver] = None,
        collision: Optional[CollisionEngine] = None,
        sensors: Optional[VirtualSensorEngine] = None,
        process_plugin: Optional[IProcessPlugin] = None,
    ) -> "TrajectoryPlayer":
        """Compile a `MachineStepsDocument` and construct a ready-to-run `TrajectoryPlayer`."""
        from machine_sim.gcode.machine_steps import compile_msteps_to_frames

        frames, _lines = compile_msteps_to_frames(
            msteps_doc,
            manifest,
            max_steps_per_block=max_steps_per_block,
        )
        start_axes = getattr(msteps_doc, "initial_axes", None) or home_axes_for_manifest(manifest)
        program_name = str(getattr(msteps_doc, "program_name", "G-Code Program"))
        return cls.from_manifest_and_frames(
            manifest=manifest,
            base_dir=base_dir,
            frames=frames,
            cycle_name=program_name,
            solids=solids,
            workpiece_solid=workpiece_solid,
            solver=solver,
            collision=collision,
            sensors=sensors,
            process_plugin=process_plugin,
            start_axes=start_axes,
        )

    @classmethod
    def from_manifest_and_cycle(
        cls,
        manifest: MachineManifest,
        base_dir: Union[str, Path],
        cycle_data: Mapping[str, Any],
        *,
        solids: Optional[Dict[str, LinkSolid]] = None,
        workpiece_solid: Optional[LinkSolid] = None,
        solver: Optional[KinematicTreeSolver] = None,
        collision: Optional[CollisionEngine] = None,
        sensors: Optional[VirtualSensorEngine] = None,
        process_plugin: Optional[IProcessPlugin] = None,
    ) -> "TrajectoryPlayer":
        """Construct a TrajectoryPlayer from a validated manifest and cycle dict."""
        m_dir = Path(base_dir)
        link_solids = (
            solids
            if solids is not None
            else {link.id: build_link_solid(link, base_dir=m_dir) for link in manifest.links}
        )
        kin_solver = solver if solver is not None else KinematicTreeSolver(manifest)
        col_engine = collision if collision is not None else CollisionEngine(manifest, link_solids)
        sensor_engine = (
            sensors
            if sensors is not None
            else VirtualSensorEngine(manifest, kin_solver, link_solids)
        )

        wp_solid = workpiece_solid
        wp_spec = cycle_data.get("workpiece")
        if wp_solid is None and wp_spec is not None:
            wp_solid = build_workpiece_blank_solid(
                diameter_mm=float(wp_spec["diameter_mm"]),
                length_mm=float(wp_spec["length_mm"]),
                stickout_mm=float(wp_spec.get("stickout_mm", wp_spec["length_mm"])),
            )
        if wp_solid is not None:
            col_engine.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")
            sensor_engine.set_dynamic_solid(WORKPIECE_ID, wp_solid, mount_name="workpiece")

        start_axes = home_axes_for_manifest(manifest)
        waypoints = list(cycle_data.get("waypoints", ()))
        frames = cls._expand_waypoints(start_axes, waypoints)

        return cls(
            manifest=manifest,
            solver=kin_solver,
            collision=col_engine,
            sensors=sensor_engine,
            frames=frames,
            solids=link_solids,
            workpiece_solid=wp_solid,
            cycle_name=str(cycle_data.get("cycle_name", "Cycle")),
            start_axes=start_axes,
            waypoints=waypoints,
            process_plugin=process_plugin,
        )

    @staticmethod
    def _expand_waypoints(
        start_axes: Mapping[str, float],
        waypoints: Sequence[Mapping[str, Any]],
    ) -> List[FrameRecord]:
        records: List[FrameRecord] = []
        prev_axes = {k: float(v) for k, v in start_axes.items()}
        frame_idx = 0
        for seg_idx, wp in enumerate(waypoints):
            target = dict(prev_axes)
            for axis_name, val in wp["axes"].items():
                target[axis_name] = float(val)
            steps = max(1, int(wp.get("steps", 10)))
            label = str(wp.get("label", f"Segment {seg_idx + 1}"))
            spindle_on = bool(wp.get("spindle_on", False))
            is_rapid = bool(wp.get("is_rapid", False))
            arm_probe = bool(wp.get("arm_probe", False))

            for step in range(1, steps + 1):
                axes_s = _interpolate_axes(prev_axes, target, step / steps)
                records.append(
                    FrameRecord(
                        frame_index=frame_idx,
                        segment_index=seg_idx,
                        label=label,
                        axes=axes_s,
                        spindle_on=spindle_on,
                        is_rapid=is_rapid,
                        arm_probe=arm_probe,
                    )
                )
                frame_idx += 1
            prev_axes = target
        return records

    def home_axes(self) -> Dict[str, float]:
        """Return a copy of the machine's home axes."""
        return dict(self._start_axes)

    def reset(self) -> None:
        """Reset playback cursor, probe latches, plugin state, and restore all un-frozen frames."""
        self._restore_frames_from_template()
        self._latched_segments.clear()
        self.last_latch = None
        self.cursor = 0
        self._last_plugin_frame_index = None
        self._last_work_to_tool = None
        self._plugin_checkpoints.clear()
        self.plugin_replay_epoch += 1
        if self.process_plugin is not None and hasattr(self.process_plugin, "reset"):
            self.process_plugin.reset()  # type: ignore[attr-defined]
        self._sync_plugin_stock_to_engines_if_needed()

    def _plugin_stock_token(self) -> Optional[Any]:
        """Return lightweight stock state token without forcing slab materialization."""
        if self.process_plugin is None:
            return None
        if hasattr(self.process_plugin, "stock_state_token"):
            try:
                return getattr(self.process_plugin, "stock_state_token")
            except Exception:
                return None
        if hasattr(self.process_plugin, "stock_manifold"):
            try:
                return id(getattr(self.process_plugin, "stock_manifold"))
            except Exception:
                return None
        return None

    def _is_stock_sync_pending(self) -> bool:
        tok = self._plugin_stock_token()
        return tok is not None and tok != self._synced_stock_obj_id

    def _collision_cache_signature(self) -> Tuple[Any, ...]:
        dyn_sig = tuple(
            (k, id(v[0]), v[1]) for k, v in sorted(self.collision._dynamic_solids.items())
        )
        stat_sig = tuple(
            (k, id(v)) for k, v in sorted(self.collision._static_solids.items())
        )
        return (id(self.collision), stat_sig, dyn_sig)

    def _check_collision_fast(
        self,
        kin_state: KinematicState,
        io_state: ProcessIOState,
    ) -> CollisionReport:
        """Exact collision & watchlist check accelerated by ConservativeCollisionEvaluator."""
        if type(self.collision) is not CollisionEngine:
            return self.collision.check(kin_state, io_state)
        sig = self._collision_cache_signature()
        if self._fast_collision is None or self._fast_collision_sig != sig:
            from machine_sim.drivers.headless_batch import ConservativeCollisionEvaluator

            self._fast_collision = ConservativeCollisionEvaluator(
                self.collision, evaluate_watchlist=True
            )
            self._fast_collision_sig = sig
        return self._fast_collision.check(kin_state, io_state)

    def _sync_plugin_stock_to_engines_if_needed(self) -> None:
        """Synchronize cut workpiece stock solid into CollisionEngine & VirtualSensorEngine."""
        if self.process_plugin is None:
            return
        if not hasattr(self.process_plugin, "stock_manifold") or not hasattr(
            self.process_plugin, "get_link_solid"
        ):
            return
        tok = self._plugin_stock_token()
        if tok is None or tok == self._synced_stock_obj_id:
            return
        solid = self.process_plugin.get_link_solid()  # type: ignore[attr-defined]
        if solid is not None:
            self.collision.set_dynamic_solid(WORKPIECE_ID, solid, mount_name="workpiece")
            self.sensors.set_dynamic_solid(WORKPIECE_ID, solid, mount_name="workpiece")
            if self._fast_collision is not None and type(self.collision) is CollisionEngine:
                self._fast_collision.refresh_dynamic_solid(WORKPIECE_ID, solid)
                self._fast_collision_sig = self._collision_cache_signature()
            self.workpiece_solid = solid
            self._synced_stock_obj_id = self._plugin_stock_token()

    def _save_checkpoint(self, checkpoint_index: int) -> None:
        if self.process_plugin is None or not hasattr(self.process_plugin, "capture_checkpoint"):
            return
        self._plugin_checkpoints[checkpoint_index] = {
            "plugin": self.process_plugin.capture_checkpoint(),  # type: ignore[attr-defined]
            "last_work_to_tool": (
                self._last_work_to_tool.copy() if self._last_work_to_tool is not None else None
            ),
            "last_plugin_frame_index": (
                None if checkpoint_index < 0 else int(checkpoint_index)
            ),
        }

    def _restore_checkpoint(self, checkpoint_index: int) -> None:
        cp = self._plugin_checkpoints.get(checkpoint_index)
        if cp is None or self.process_plugin is None:
            return
        self._rewind_latches_after(checkpoint_index)
        self.process_plugin.restore_checkpoint(cp["plugin"])  # type: ignore[attr-defined]
        wtt = cp.get("last_work_to_tool")
        self._last_work_to_tool = wtt.copy() if wtt is not None else None
        self._last_plugin_frame_index = cp.get("last_plugin_frame_index")
        if 0 <= checkpoint_index < len(self.frames) and self.tool_swap_callback is not None:
            self.tool_swap_callback(self.frames[checkpoint_index])
        elif checkpoint_index < 0 and self.frames and self.tool_swap_callback is not None:
            self.tool_swap_callback(self.frames[0])
        self._sync_plugin_stock_to_engines_if_needed()

    def _rewind_latches_after(self, index: int) -> None:
        """Clear any probe latches triggered after `index` and restore their segments."""
        stale_segments = [
            seg_idx
            for seg_idx, (trig_idx, _ev) in self._latched_segments.items()
            if trig_idx > index
        ]
        if not stale_segments:
            return

        for seg_idx in stale_segments:
            del self._latched_segments[seg_idx]
            # Restore both the probe segment and its immediate follower segment
            affected_segs = {seg_idx, seg_idx + 1}
            for i, tmpl in enumerate(self._initial_frames_template):
                if tmpl.segment_index in affected_segs:
                    self.frames[i] = _clone_frame_template(tmpl)

        # Recompute last_latch from remaining latches at or before `index`
        valid = sorted(
            (
                (trig_idx, ev)
                for trig_idx, ev in self._latched_segments.values()
                if trig_idx <= index
            ),
            key=lambda item: item[0],
        )
        self.last_latch = valid[-1][1] if valid else None

    def _apply_input_stop(
        self,
        trigger_index: int,
        segment_index: int,
        event: ProbeTriggerEvent,
    ) -> None:
        """Freeze remaining frames of the triggered probe segment at `q(t*)` and disarm.

        Also re-interpolates the immediately following retract segment starting from
        the actual hardware stop pose `q(t*)` rather than the unreached nominal search target.
        """
        stop_axes = dict(event.latched_axes)
        self.frames[trigger_index].axes = dict(stop_axes)
        self.frames[trigger_index].probe_event = event

        k = trigger_index + 1
        while k < len(self.frames) and self.frames[k].segment_index == segment_index:
            self.frames[k].axes = dict(stop_axes)
            self.frames[k].arm_probe = False
            self.frames[k].probe_event = None
            self.frames[k].kin_state = None
            self.frames[k].collision_report = None
            k += 1

        # Re-interpolate the next segment from actual stop pose q(t*) to its target
        next_seg = segment_index + 1
        if k < len(self.frames) and self.frames[k].segment_index == next_seg:
            seg_end = k
            while seg_end < len(self.frames) and self.frames[seg_end].segment_index == next_seg:
                seg_end += 1
            next_count = seg_end - k
            next_target = dict(self._initial_frames_template[seg_end - 1].axes)
            for offset in range(next_count):
                frac = (offset + 1) / next_count
                self.frames[k + offset].axes = _interpolate_axes(stop_axes, next_target, frac)
                self.frames[k + offset].kin_state = None
                self.frames[k + offset].collision_report = None

    def _evaluate_single_step(self, index: int, *, run_plugin: bool = True) -> FrameRecord:
        rec = self.frames[index]
        self.cursor = index

        all_sensor_ids = {s.id for s in self.manifest.virtual_sensors}
        io_armed: set[str] = set()
        prev_axes = self.frames[index - 1].axes if index > 0 else self._start_axes

        # Defer expensive Trimesh/KDTree stock sync during continuous cutting (`cut_stock ⊆ synced_stock`
        # is conservative); always flush immediately before probing, spindle-off, or rapid moves.
        if rec.arm_probe or (not rec.spindle_on) or rec.is_rapid:
            self._sync_plugin_stock_to_engines_if_needed()

        latched_info = self._latched_segments.get(rec.segment_index)
        if latched_info is not None:
            trig_idx, trig_ev = latched_info
            if index >= trig_idx:
                # Holding motionless at latched contact pose q(t*) inside the same probe segment
                io_armed = {trig_ev.sensor_id}
                rec.probe_event = trig_ev if index == trig_idx else None
        elif rec.arm_probe:
            sensor_io = ProcessIOState(
                spindle_on=rec.spindle_on,
                is_rapid=rec.is_rapid,
                armed_probes=set(all_sensor_ids),
            )
            event = self.sensors.check_step(
                prev_axes,
                rec.axes,
                sensor_io,
                auto_disarm=True,
            )
            if event is not None:
                self._latched_segments[rec.segment_index] = (index, event)
                self.last_latch = event
                self._apply_input_stop(index, rec.segment_index, event)
                io_armed = {event.sensor_id}
            else:
                io_armed = set(all_sensor_ids)

        kin_state = self.solver.solve(rec.axes, enforce_limits=False)
        io_state = ProcessIOState(
            spindle_on=rec.spindle_on,
            is_rapid=rec.is_rapid,
            armed_probes=io_armed,
        )
        report = self._check_collision_fast(kin_state, io_state)

        # Conservative re-check guard: if stock sync was deferred during active cutting and the
        # superset stock triggered any CRITICAL / GUARD_TRIP / ADVISORY involving WORKPIECE_STOCK,
        # flush the exact cut stock immediately and re-evaluate once to prevent false positives.
        if self._is_stock_sync_pending() and any(
            ev.level in ("CRITICAL", "GUARD_TRIP", "ADVISORY")
            and (ev.a == WORKPIECE_ID or ev.b == WORKPIECE_ID)
            for ev in report.events
        ):
            self._sync_plugin_stock_to_engines_if_needed()
            report = self._check_collision_fast(kin_state, io_state)

        # CRIT-01: Convert axis hard-travel limit violations into clean CRITICAL collision events
        # without raising unhandled JointLimitError on /ws/sim!
        if kin_state.limit_violations:
            for viol in kin_state.limit_violations:
                report.events.append(
                    CollisionEvent(
                        a="AXIS_LIMIT",
                        b="HARD_TRAVEL_STOP",
                        level="CRITICAL",
                        severity="CRITICAL",
                        overlap_volume_mm3=0.0,
                        message=f"AXIS_HARD_LIMIT_EXCEEDED: {viol}",
                    )
                )
            report.has_fatal_crash = True

        # DEF-04: Sub-chord anti-tunneling check if coarse frame jump > 5.0 mm / 5.0 deg
        if not report.has_fatal_crash:
            lin_sq = 0.0
            rot_max = 0.0
            for ax in set(prev_axes.keys()) | set(rec.axes.keys()):
                delta = float(rec.axes.get(ax, 0.0)) - float(prev_axes.get(ax, 0.0))
                if ax in self._rotary_axes:
                    rot_max = max(rot_max, abs(delta))
                else:
                    lin_sq += delta * delta
            lin_jump = math.sqrt(lin_sq)
            if lin_jump > 5.01 or rot_max > 5.01:
                self._sync_plugin_stock_to_engines_if_needed()
                n_sub = min(256, int(math.ceil(max(lin_jump / 5.0, rot_max / 5.0))))
                for s_i in range(1, n_sub):
                    q_sub = _interpolate_axes(prev_axes, rec.axes, s_i / n_sub)
                    ks_sub = self.solver.solve(q_sub, enforce_limits=False)
                    rep_sub = self._check_collision_fast(ks_sub, io_state)
                    if rep_sub.has_fatal_crash or rep_sub.has_guard_trip:
                        for ev in rep_sub.events:
                            if ev.level in ("CRITICAL", "GUARD_TRIP"):
                                report.events.append(ev)
                        report.has_fatal_crash = report.has_fatal_crash or rep_sub.has_fatal_crash
                        report.has_guard_trip = report.has_guard_trip or rep_sub.has_guard_trip
                        break

        rec.kin_state = kin_state
        rec.collision_report = report

        if self.process_plugin is not None and run_plugin:
            t_curr = kin_state.work_to_tool
            if (
                self._last_plugin_frame_index == index - 1
                and self._last_work_to_tool is not None
            ):
                t_prev = self._last_work_to_tool
            elif index > 0:
                prev_rec = self.frames[index - 1]
                prev_kin = (
                    prev_rec.kin_state
                    if prev_rec.kin_state is not None
                    else self.solver.solve(prev_rec.axes, enforce_limits=False)
                )
                t_prev = prev_kin.work_to_tool
            else:
                t_prev = self.solver.solve(self._start_axes, enforce_limits=False).work_to_tool

            plugin_io: Dict[str, Any] = dict(rec.process_io) if rec.process_io else {}
            plugin_io["spindle_on"] = rec.spindle_on
            plugin_io["is_rapid"] = rec.is_rapid
            plugin_io["frame_index"] = index
            plugin_io["label"] = rec.label
            plugin_io.setdefault("defer_mesh_data", True)
            rec.process_output = self.process_plugin.step_process(
                t_prev,
                t_curr,
                plugin_io,
            )
            self._last_plugin_frame_index = index
            self._last_work_to_tool = t_curr
        else:
            rec.process_output = None

        return rec

    def evaluate_frame(self, index: int, *, run_plugin: bool = True) -> FrameRecord:
        """Evaluate FK, virtual probe bisection (Input-Stop), 4-tier collisions, and optional plugin.

        Supports deterministic backward/jump timeline scrubbing via periodic 25-frame + M6 checkpoints.
        """
        if index < 0 or index >= len(self.frames):
            raise IndexError(f"Frame index {index} out of range [0, {len(self.frames) - 1}]")

        has_cp = (
            run_plugin
            and self.process_plugin is not None
            and hasattr(self.process_plugin, "capture_checkpoint")
            and hasattr(self.process_plugin, "restore_checkpoint")
        )
        if not has_cp:
            self._rewind_latches_after(index)
            if self.tool_swap_callback is not None:
                self.tool_swap_callback(self.frames[index])
            return self._evaluate_single_step(index, run_plugin=run_plugin)

        if -1 not in self._plugin_checkpoints:
            if self.frames and self.tool_swap_callback is not None:
                self.tool_swap_callback(self.frames[0])
            self._save_checkpoint(-1)

        expected_next = 0 if self._last_plugin_frame_index is None else (self._last_plugin_frame_index + 1)
        if index == expected_next:
            self._rewind_latches_after(index)
            tool_changed = False
            if index > 0:
                prev_t = (self.frames[index - 1].active_pocket, self.frames[index - 1].active_tool_id)
                curr_t = (self.frames[index].active_pocket, self.frames[index].active_tool_id)
                tool_changed = curr_t != prev_t
                if tool_changed and (index - 1) not in self._plugin_checkpoints:
                    self._save_checkpoint(index - 1)
            if self.tool_swap_callback is not None:
                self.tool_swap_callback(self.frames[index])
            rec = self._evaluate_single_step(index, run_plugin=True)
            if (index % 25 == 0) or tool_changed:
                self._save_checkpoint(index)
            return rec

        # Non-sequential timeline scrub (backward seek, rewind to 0, or forward jump):
        # restore nearest prior checkpoint (< index) and deterministically replay to `index`.
        assert self.process_plugin is not None
        stock_before_id = self._plugin_stock_token()
        self.plugin_replay_epoch += 1

        if index in self._plugin_checkpoints:
            self._rewind_latches_after(index)
            self._restore_checkpoint(index)
            if self.tool_swap_callback is not None:
                self.tool_swap_callback(self.frames[index])
            rec = self._evaluate_single_step(index, run_plugin=False)
            self._last_plugin_frame_index = index
            if rec.kin_state is not None:
                self._last_work_to_tool = rec.kin_state.work_to_tool
            stock_after_id = self._plugin_stock_token()
            if stock_before_id != stock_after_id and hasattr(self.process_plugin, "get_mesh_data"):
                rec.process_output = ProcessStepOutput(
                    modified=True,
                    removed_volume_mm3=float(getattr(self.process_plugin, "removed_volume_mm3", 0.0)),
                    remaining_volume_mm3=float(getattr(self.process_plugin, "remaining_volume_mm3", 0.0)),
                    mesh_version=int(getattr(self.process_plugin, "mesh_version", 1)),
                    mesh_data=self.process_plugin.get_mesh_data(),  # type: ignore[attr-defined]
                    metrics={"restored_checkpoint": index},
                )
            return rec

        cp_idx = max(k for k in self._plugin_checkpoints if k < index)
        self._restore_checkpoint(cp_idx)

        for k in range(cp_idx + 1, index):
            k_tool_changed = False
            if k > 0:
                prev_t = (self.frames[k - 1].active_pocket, self.frames[k - 1].active_tool_id)
                curr_t = (self.frames[k].active_pocket, self.frames[k].active_tool_id)
                k_tool_changed = curr_t != prev_t
                if k_tool_changed and (k - 1) not in self._plugin_checkpoints:
                    self._save_checkpoint(k - 1)
            if self.tool_swap_callback is not None:
                self.tool_swap_callback(self.frames[k])
            self._evaluate_single_step(k, run_plugin=True)
            if (k % 25 == 0) or k_tool_changed:
                self._save_checkpoint(k)

        idx_tool_changed = False
        if index > 0:
            prev_t = (self.frames[index - 1].active_pocket, self.frames[index - 1].active_tool_id)
            curr_t = (self.frames[index].active_pocket, self.frames[index].active_tool_id)
            idx_tool_changed = curr_t != prev_t
            if idx_tool_changed and (index - 1) not in self._plugin_checkpoints:
                self._save_checkpoint(index - 1)
        if self.tool_swap_callback is not None:
            self.tool_swap_callback(self.frames[index])
        rec = self._evaluate_single_step(index, run_plugin=True)
        if (index % 25 == 0) or idx_tool_changed:
            self._save_checkpoint(index)

        stock_after_id = self._plugin_stock_token()
        if (
            stock_before_id != stock_after_id
            and rec.process_output is not None
            and not rec.process_output.modified
            and hasattr(self.process_plugin, "get_mesh_data")
        ):
            rec.process_output = ProcessStepOutput(
                modified=True,
                removed_volume_mm3=rec.process_output.removed_volume_mm3,
                remaining_volume_mm3=rec.process_output.remaining_volume_mm3,
                mesh_version=rec.process_output.mesh_version,
                mesh_data=self.process_plugin.get_mesh_data(),  # type: ignore[attr-defined]
                metrics=dict(rec.process_output.metrics),
            )
        return rec

    def run_all(self, stop_on_crash: bool = True) -> RunSummary:
        """Execute all frames from start, stopping immediately on CRITICAL crash when enabled."""
        self.reset()
        probes: List[ProbeTriggerEvent] = []
        process_contact_frames = 0
        summed_removed_mm3 = 0.0

        def _current_removed_mm3() -> float:
            if self.process_plugin is not None and hasattr(
                self.process_plugin, "removed_volume_mm3"
            ):
                return float(getattr(self.process_plugin, "removed_volume_mm3"))
            return summed_removed_mm3

        for idx in range(len(self.frames)):
            rec = self.evaluate_frame(idx)
            if rec.probe_event is not None:
                probes.append(rec.probe_event)
            if rec.process_output is not None and rec.process_output.modified:
                summed_removed_mm3 += float(rec.process_output.removed_volume_mm3)
            if rec.collision_report is not None:
                if any(ev.level == "PROCESS" for ev in rec.collision_report.events):
                    process_contact_frames += 1
                if rec.collision_report.has_fatal_crash and stop_on_crash:
                    return RunSummary(
                        total_frames_executed=idx + 1,
                        crashed=True,
                        crash_frame_index=idx,
                        probe_events=probes,
                        process_contact_frames=process_contact_frames,
                        total_removed_volume_mm3=_current_removed_mm3(),
                    )

        return RunSummary(
            total_frames_executed=len(self.frames),
            crashed=False,
            crash_frame_index=None,
            probe_events=probes,
            process_contact_frames=process_contact_frames,
            total_removed_volume_mm3=_current_removed_mm3(),
        )
