"""Workpiece Parent-Transfer & Zero-Jump Controller (`IPanelHooker`, M4-U3 §3.7).

Implements seamless dynamic re-parenting of `E22_sheet_metal` across:
  - `DIE_SHOULDER` (`E02_base_frame_root` / `workpiece` mount)
  - `PINCH_CLAMP` (`E09_upper_ram` / punch-die clamp)
  - `SF1_SF2_FOLLOWER` (`E27_sf1_arm` / `E28_sf2_arm` front sheet followers)
  - `ROBOT_GRIPPER` (external automation cell robot flange)

Zero-Jump Invariant:
  When switching parent from `src` to `dest` at identical instant:
      T_dest_sheet = inv(T_world_dest) @ T_world_src @ T_src_sheet
  so `T_world_dest @ T_dest_sheet == T_world_src @ T_src_sheet` with error `< 1e-6 mm`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, Literal, Mapping, Optional

import numpy as np

HookerMode = Literal[
    "DIE_SHOULDER",
    "PINCH_CLAMP",
    "SF1_SF2_FOLLOWER",
    "ROBOT_GRIPPER",
]

VALID_HOOKER_MODES = (
    "DIE_SHOULDER",
    "PINCH_CLAMP",
    "SF1_SF2_FOLLOWER",
    "ROBOT_GRIPPER",
)


def _as_mat4(mat: Optional[np.ndarray]) -> np.ndarray:
    if mat is None:
        return np.eye(4, dtype=np.float64)
    arr = np.asarray(mat, dtype=np.float64)
    if arr.shape != (4, 4):
        raise ValueError(f"Expected 4x4 transform matrix, got shape {arr.shape}")
    return arr.copy()


def _rigid_inv(mat: np.ndarray) -> np.ndarray:
    """Exact 4x4 rigid SE(3) inverse (falls back to np.linalg.inv if scaled)."""
    r = mat[:3, :3]
    if np.allclose(r.T @ r, np.eye(3), atol=1e-7):
        inv = np.eye(4, dtype=np.float64)
        inv[:3, :3] = r.T
        inv[:3, 3] = -(r.T @ mat[:3, 3])
        return inv
    return np.linalg.inv(mat)


@dataclass
class WorkpieceHookerState:
    mode: HookerMode = "DIE_SHOULDER"
    parent_link_id: str = "workpiece"
    t_world_parent: np.ndarray = field(default_factory=lambda: np.eye(4, dtype=np.float64))
    t_parent_sheet: np.ndarray = field(default_factory=lambda: np.eye(4, dtype=np.float64))


class WorkpieceHookerController:
    """Zero-Jump parent transfer controller for `E22_sheet_metal` (visual + collision sync)."""

    def __init__(
        self,
        *,
        initial_world_pose: Optional[np.ndarray] = None,
        initial_mode: HookerMode = "DIE_SHOULDER",
        initial_parent_link_id: str = "workpiece",
    ) -> None:
        t0 = _as_mat4(initial_world_pose)
        self._state = WorkpieceHookerState(
            mode=initial_mode,
            parent_link_id=initial_parent_link_id,
            t_world_parent=t0.copy(),
            t_parent_sheet=np.eye(4, dtype=np.float64),
        )

    @property
    def mode(self) -> HookerMode:
        return self._state.mode

    @property
    def parent_link_id(self) -> str:
        return self._state.parent_link_id

    @property
    def t_parent_sheet(self) -> np.ndarray:
        return self._state.t_parent_sheet.copy()

    @property
    def t_world_sheet(self) -> np.ndarray:
        return self._state.t_world_parent @ self._state.t_parent_sheet

    def reset_to_die_shoulder(self, t_world_die_mount: np.ndarray) -> np.ndarray:
        """Snap sheet cleanly back to the die shoulder `workpiece` mount frame."""
        t_die = _as_mat4(t_world_die_mount)
        self._state = WorkpieceHookerState(
            mode="DIE_SHOULDER",
            parent_link_id="workpiece",
            t_world_parent=t_die,
            t_parent_sheet=np.eye(4, dtype=np.float64),
        )
        return self.t_world_sheet

    def switch_parent(
        self,
        new_mode: HookerMode,
        dest_link_id: str,
        t_world_dest: np.ndarray,
    ) -> np.ndarray:
        """Zero-Jump transfer to `dest_link_id` at `t_world_dest`; returns unchanged `T_world_sheet`."""
        if new_mode not in VALID_HOOKER_MODES:
            raise ValueError(f"Unsupported hooker mode '{new_mode}'")
        t_dest = _as_mat4(t_world_dest)
        t_world_curr = self.t_world_sheet
        t_dest_sheet = _rigid_inv(t_dest) @ t_world_curr
        self._state = WorkpieceHookerState(
            mode=new_mode,
            parent_link_id=str(dest_link_id),
            t_world_parent=t_dest,
            t_parent_sheet=t_dest_sheet,
        )
        return self.t_world_sheet

    def update_parent_pose(self, t_world_parent: np.ndarray) -> np.ndarray:
        """Advance current parent world pose and compute updated `T_world_sheet`."""
        self._state.t_world_parent = _as_mat4(t_world_parent)
        return self.t_world_sheet

    def sync_for_sub_phase(
        self,
        *,
        sub_phase: Optional[str],
        kin_link_poses: Dict[str, np.ndarray],
        t_world_die_mount: np.ndarray,
        sf_enabled: bool = False,
        robot_holding: bool = False,
        t_world_robot: Optional[np.ndarray] = None,
        automation_handshake: Optional[Mapping[str, bool]] = None,
    ) -> np.ndarray:
        """Automatic hooker state machine for telemetry/cycle playback (Zero-Jump on transition)."""
        sp = sub_phase or "None"
        hs = automation_handshake or {}
        hs_robot_grip = bool(hs.get("atBdcWaitRobotGrip", False))
        hs_pinch_clamped = bool(hs.get("atPinchPointClamped", False))

        if (robot_holding or hs_robot_grip) and t_world_robot is not None:
            if self.mode != "ROBOT_GRIPPER":
                return self.switch_parent("ROBOT_GRIPPER", "E29_robot_gripper", t_world_robot)
            return self.update_parent_pose(t_world_robot)

        if (sp == "PinchPointClamp" or hs_pinch_clamped) and "E09_upper_ram" in kin_link_poses:
            t_ram = kin_link_poses["E09_upper_ram"]
            if self.mode != "PINCH_CLAMP":
                return self.switch_parent("PINCH_CLAMP", "E09_upper_ram", t_ram)
            # While clamped stationary at pinch point, maintain exact Zero-Jump sheet pose on die
            return self.switch_parent("PINCH_CLAMP", "E09_upper_ram", t_ram)

        if (
            sp in ("BendingPress", "Dwell", "Decompression", "AngleCheckReHit")
            and sf_enabled
            and "E27_sf1_arm" in kin_link_poses
        ):
            # Maintain sheet root on die shoulder while marking SF1/SF2 follower support active
            if self.mode != "SF1_SF2_FOLLOWER":
                return self.switch_parent("SF1_SF2_FOLLOWER", "workpiece", t_world_die_mount)
            return self.update_parent_pose(t_world_die_mount)

        if self.mode != "DIE_SHOULDER":
            return self.switch_parent("DIE_SHOULDER", "workpiece", t_world_die_mount)
        return self.update_parent_pose(t_world_die_mount)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "mode": self.mode,
            "parent_link_id": self.parent_link_id,
        }
