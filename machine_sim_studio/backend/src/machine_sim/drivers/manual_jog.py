"""Manual Joint Jog & Numerical-Jacobian TCP Pivot Jog Driver (M4.2).

Built strictly on headless M1 core APIs:
- `KinematicTreeSolver`
- `CollisionEngine`
- `build_link_solid`
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Mapping, Optional, Sequence, Tuple, Union

import numpy as np

from machine_sim.core.collision_engine import (
    CollisionEngine,
    CollisionReport,
    ProcessIOState,
)
from machine_sim.core.geometry_builder import LinkSolid, build_link_solid
from machine_sim.core.kinematic_tree import (
    KinematicState,
    KinematicTreeSolver,
    _rpy_deg_to_rotation_matrix,
)
from machine_sim.core.manifest_schema import MachineManifest
from machine_sim.drivers.trajectory_player import WORKPIECE_ID, home_axes_for_manifest
from machine_sim.plugins.base_plugin import IProcessPlugin, ProcessStepOutput


def _rotmat_to_rotvec_deg(rot: np.ndarray) -> np.ndarray:
    """Exact SO(3) matrix logarithm returning axis-angle rotation vector in degrees."""
    trace = float(rot[0, 0] + rot[1, 1] + rot[2, 2])
    cos_theta = max(-1.0, min(1.0, 0.5 * (trace - 1.0)))
    theta = math.acos(cos_theta)

    skew = np.array(
        [
            float(rot[2, 1] - rot[1, 2]),
            float(rot[0, 2] - rot[2, 0]),
            float(rot[1, 0] - rot[0, 1]),
        ],
        dtype=np.float64,
    )

    if theta < 1e-7:
        rotvec_rad = 0.5 * skew
    elif (math.pi - theta) > 1e-5:
        rotvec_rad = (theta / (2.0 * math.sin(theta))) * skew
    else:
        # Near pi: extract dominant unit eigenvector from (R + I) / 2
        diag = np.maximum(0.0, 0.5 * (np.diag(rot) + 1.0))
        axis = np.sqrt(diag)
        max_idx = int(np.argmax(axis))
        for k in range(3):
            if k != max_idx and rot[max_idx, k] < 0.0:
                axis[k] = -axis[k]
        norm = float(np.linalg.norm(axis))
        if norm > 1e-12:
            axis = axis / norm
        else:
            axis = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        rotvec_rad = theta * axis

    return rotvec_rad * (180.0 / math.pi)


@dataclass
class JogStepResult:
    """Structured result returned by every ManualJogDriver motion command."""

    axes: Dict[str, float]
    kin_state: KinematicState
    collision_report: CollisionReport
    process_output: Optional[ProcessStepOutput] = None
    tcp_position_error_mm: Optional[float] = None
    ik_iterations: int = 0


class ManualJogDriver:
    """Interactive joint-space & TCP-pivot manual jog driver."""

    def __init__(
        self,
        manifest: MachineManifest,
        *,
        base_dir: Optional[Union[str, Path]] = None,
        solids: Optional[Dict[str, LinkSolid]] = None,
        workpiece_solid: Optional[LinkSolid] = None,
        solver: Optional[KinematicTreeSolver] = None,
        collision: Optional[CollisionEngine] = None,
        process_plugin: Optional[IProcessPlugin] = None,
        enforce_limits: bool = True,
    ) -> None:
        self.manifest = manifest
        self.solids: Dict[str, LinkSolid] = (
            dict(solids)
            if solids is not None
            else {link.id: build_link_solid(link, base_dir=base_dir) for link in manifest.links}
        )
        self.solver = solver if solver is not None else KinematicTreeSolver(manifest)
        self.collision = (
            collision if collision is not None else CollisionEngine(manifest, self.solids)
        )
        self.workpiece_solid = workpiece_solid
        if workpiece_solid is not None:
            self.collision.set_dynamic_solid(
                WORKPIECE_ID, workpiece_solid, mount_name="workpiece"
            )
        self.process_plugin = process_plugin
        self.enforce_limits = bool(enforce_limits)

        self.axes: Dict[str, float] = home_axes_for_manifest(manifest)
        self.spindle_on: bool = False
        self.is_rapid: bool = False
        self._last_work_to_tool: np.ndarray = self.solver.solve(
            self.axes, enforce_limits=False
        ).work_to_tool

    def _clamp_axis(self, axis_name: str, value: float) -> float:
        joint_id = self.manifest.axis_mapping.get(axis_name)
        if joint_id is None:
            return float(value)
        joint = self.manifest.get_joint(joint_id)
        if joint.limits is not None and not joint.continuous:
            lo, hi = joint.limits
            return float(max(lo, min(hi, float(value))))
        return float(value)

    def _evaluate_current(
        self,
        *,
        label: str,
        run_plugin: bool = True,
        tcp_position_error_mm: Optional[float] = None,
        ik_iterations: int = 0,
    ) -> JogStepResult:
        kin_state = self.solver.solve(self.axes, enforce_limits=False)
        report = self.collision.check(
            kin_state,
            ProcessIOState(spindle_on=self.spindle_on, is_rapid=self.is_rapid),
        )
        t_prev = self._last_work_to_tool
        t_curr = kin_state.work_to_tool
        self._last_work_to_tool = t_curr

        proc_out: Optional[ProcessStepOutput] = None
        if self.process_plugin is not None and run_plugin:
            proc_out = self.process_plugin.step_process(
                t_prev,
                t_curr,
                {
                    "spindle_on": self.spindle_on,
                    "is_rapid": self.is_rapid,
                    "label": label,
                },
            )

        return JogStepResult(
            axes=dict(self.axes),
            kin_state=kin_state,
            collision_report=report,
            process_output=proc_out,
            tcp_position_error_mm=tcp_position_error_mm,
            ik_iterations=ik_iterations,
        )

    def home(self) -> JogStepResult:
        """Reset all axes to manifest home coordinates with spindle OFF."""
        self.axes = home_axes_for_manifest(self.manifest)
        self.spindle_on = False
        self.is_rapid = False
        return self._evaluate_current(label="Home", run_plugin=False)

    def set_axes(
        self,
        axes: Mapping[str, float],
        *,
        spindle_on: Optional[bool] = None,
        is_rapid: Optional[bool] = None,
        enforce_limits: Optional[bool] = None,
    ) -> JogStepResult:
        """Move directly to target axis coordinates (clamping to joint limits if enabled)."""
        clamp = self.enforce_limits if enforce_limits is None else bool(enforce_limits)
        for axis_name, raw_val in axes.items():
            key = str(axis_name)
            val = float(raw_val)
            self.axes[key] = self._clamp_axis(key, val) if clamp else val
        if spindle_on is not None:
            self.spindle_on = bool(spindle_on)
        if is_rapid is not None:
            self.is_rapid = bool(is_rapid)
        return self._evaluate_current(label="Manual Jog", run_plugin=True)

    def jog_axis(
        self,
        axis_name: str,
        delta: float,
        *,
        spindle_on: Optional[bool] = None,
        is_rapid: Optional[bool] = None,
        enforce_limits: Optional[bool] = None,
    ) -> JogStepResult:
        """Increment a single named axis by `delta` (mm for linear, deg for rotary)."""
        if axis_name not in self.axes and axis_name not in self.manifest.axis_mapping:
            raise KeyError(
                f"Unknown axis '{axis_name}' for machine '{self.manifest.machine_id}'"
            )
        curr = float(self.axes.get(axis_name, 0.0))
        return self.set_axes(
            {axis_name: curr + float(delta)},
            spindle_on=spindle_on,
            is_rapid=is_rapid,
            enforce_limits=enforce_limits,
        )

    def _get_tool_and_work_poses(
        self, state: KinematicState
    ) -> Tuple[np.ndarray, np.ndarray]:
        t_tool = state.mount_poses.get("active_tool")
        t_work = state.mount_poses.get("workpiece")
        if t_tool is None:
            t_tool = state.link_poses[self.manifest.links[-1].id]
        if t_work is None:
            t_work = np.eye(4, dtype=np.float64)
        return t_tool, t_work

    def _eval_tcp_frame(
        self,
        axes_map: Mapping[str, float],
        frame: str,
        r_work_ref: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray]:
        state = self.solver.solve(axes_map, enforce_limits=False)
        t_tool, t_work = self._get_tool_and_work_poses(state)
        if frame == "workpiece":
            p_wt = t_work[:3, :3].T @ (t_tool[:3, 3] - t_work[:3, 3])
            r_wt = t_work[:3, :3].T @ t_tool[:3, :3]
            return p_wt, r_wt
        # frame == "world": relative tool-to-workpiece vector in world frame, and
        # world-aligned relative orientation R_work(q0) @ R_work(q)^T @ R_tool(q).
        p_rel_w = t_tool[:3, 3] - t_work[:3, 3]
        r_eff_w = r_work_ref @ (t_work[:3, :3].T @ t_tool[:3, :3])
        return p_rel_w, r_eff_w

    def jog_tcp_delta(
        self,
        delta_xyz_mm: Sequence[float],
        delta_rpy_deg: Sequence[float] = (0.0, 0.0, 0.0),
        *,
        frame: str = "world",
        damping: float = 1e-3,
        max_iters: int = 30,
        fd_eps: float = 1e-4,
        spindle_on: Optional[bool] = None,
        is_rapid: Optional[bool] = None,
        enforce_limits: Optional[bool] = None,
    ) -> JogStepResult:
        """TCP Pivot / Cartesian Jog via central-difference numerical Jacobian DLS IK.

        Solves `dq = J^T (J J^T + lambda^2 I)^-1 dx` iteratively so pivoting rotary
        axes (`B`, `C`) automatically compensates linear axes (`X`, `Y`, `Z`) to keep
        the active TCP pivot stationary (< 0.05 mm drift).
        """
        if frame not in ("world", "workpiece"):
            raise ValueError(f"Unsupported TCP frame '{frame}'; expected 'world' or 'workpiece'")
        if len(delta_xyz_mm) != 3 or len(delta_rpy_deg) != 3:
            raise ValueError("delta_xyz_mm and delta_rpy_deg must each have 3 elements")

        clamp = self.enforce_limits if enforce_limits is None else bool(enforce_limits)
        if spindle_on is not None:
            self.spindle_on = bool(spindle_on)
        if is_rapid is not None:
            self.is_rapid = bool(is_rapid)

        axis_names: List[str] = list(self.manifest.axis_mapping.keys())
        if not axis_names:
            return self._evaluate_current(label="TCP Jog", run_plugin=True, tcp_position_error_mm=0.0)

        q_curr = {ax: float(self.axes.get(ax, 0.0)) for ax in axis_names}
        init_state = self.solver.solve(q_curr, enforce_limits=False)
        _t_tool0, t_work0 = self._get_tool_and_work_poses(init_state)
        r_work_ref = t_work0[:3, :3].copy()

        p0, r0 = self._eval_tcp_frame(q_curr, frame, r_work_ref)
        p_target = p0 + np.asarray(delta_xyz_mm, dtype=np.float64)
        r_delta = _rpy_deg_to_rotation_matrix(delta_rpy_deg)
        r_target = r_delta @ r0

        n_axes = len(axis_names)
        lam2 = float(damping) ** 2
        eye6 = np.eye(6, dtype=np.float64)
        inv_2eps = 0.5 / float(fd_eps)

        iters_done = 0
        pos_err_mm = 0.0
        for it in range(1, max(1, int(max_iters)) + 1):
            iters_done = it
            p_cur, r_cur = self._eval_tcp_frame(q_curr, frame, r_work_ref)
            e_pos = p_target - p_cur
            e_rot = _rotmat_to_rotvec_deg(r_target @ r_cur.T)
            pos_err_mm = float(np.linalg.norm(e_pos))
            rot_err_deg = float(np.linalg.norm(e_rot))

            if pos_err_mm < 1e-5 and rot_err_deg < 1e-4:
                break

            # Central finite-difference 6 x N geometric Jacobian (units: mm and deg)
            jac = np.empty((6, n_axes), dtype=np.float64)
            for col, ax in enumerate(axis_names):
                base_val = q_curr[ax]
                q_curr[ax] = base_val + fd_eps
                p_plus, r_plus = self._eval_tcp_frame(q_curr, frame, r_work_ref)
                q_curr[ax] = base_val - fd_eps
                p_minus, r_minus = self._eval_tcp_frame(q_curr, frame, r_work_ref)
                q_curr[ax] = base_val

                jac[:3, col] = (p_plus - p_minus) * inv_2eps
                jac[3:, col] = _rotmat_to_rotvec_deg(r_plus @ r_minus.T) * inv_2eps

            err_vec = np.concatenate((e_pos, e_rot))
            # Damped Least Squares: dq = J^T (J J^T + lambda^2 I)^-1 e
            jjt = jac @ jac.T + lam2 * eye6
            dq = jac.T @ np.linalg.solve(jjt, err_vec)

            # Cap step magnitude per iteration for smooth convergence on large pivots
            max_step = float(np.max(np.abs(dq)))
            if max_step > 10.0:
                dq = dq * (10.0 / max_step)

            for col, ax in enumerate(axis_names):
                updated = q_curr[ax] + float(dq[col])
                q_curr[ax] = self._clamp_axis(ax, updated) if clamp else updated

            if float(np.linalg.norm(dq)) < 1e-6:
                break

        p_final, _ = self._eval_tcp_frame(q_curr, frame, r_work_ref)
        pos_err_mm = float(np.linalg.norm(p_target - p_final))

        for ax, val in q_curr.items():
            self.axes[ax] = val

        return self._evaluate_current(
            label=f"TCP Pivot ({frame})",
            run_plugin=True,
            tcp_position_error_mm=pos_err_mm,
            ik_iterations=iters_done,
        )
