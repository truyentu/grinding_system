"""Topological Forward Kinematics solver for Universal Machine Manifest v1.1.

Implements frozen contract `kinematics-and-frames.v1.1.md`, ADR-004, ADR-005, ADR-006:
- Native execution in manifest `world_up` ('+Z' or '+Y') with zero silent axis swaps.
- Standard rigid joints (`fixed`, `prismatic`, `revolute`) with `origin_rpy` = Rz@Ry@Rx.
- Topological `mimic` dependency resolution.
- `dual_gantry_coupled` (`Y1/Y2` center, `Rx(tilt_sign * theta_tilt)` with `tilt_sign=-1`,
  skew warning / `SMC606_Y1_Y2_SKEW_FAULT` trip / `max_tilt_mm` enforcement).
- `drivetrain_ratio` (`screw`, `driver_pulley`, `motor_rotor`, `belt_uv`, `invert_dir`).
- Post-FK non-rigid `linear_stretch` emitting `link_scales` while keeping every
  `link_poses[id]` strictly orthonormal rigid (`R^T R = I`, `det(R) = +1`).
- Exact `work_to_tool = (^World T_Work)^-1 @ ^World T_Tool`.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, FrozenSet, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from machine_sim.core.manifest_schema import (
    DrivetrainRatioSpec,
    DualGantryCoupledSpec,
    JointSpec,
    MachineManifest,
    WorldUp,
)


class JointLimitError(ValueError):
    """Raised when one or more joint coordinates or dual-gantry tilt exceed limits."""

    def __init__(self, violations: Sequence[str]) -> None:
        self.violations = list(violations)
        super().__init__("Joint limit violation(s): " + "; ".join(self.violations))


@dataclass
class KinematicState:
    """Evaluated forward kinematics snapshot for a single machine pose."""

    joint_values: Dict[str, float]
    link_poses: Dict[str, np.ndarray]
    link_scales: Dict[str, Tuple[float, float, float]] = field(default_factory=dict)
    belt_uv_travel_mm: Dict[str, float] = field(default_factory=dict)
    mount_poses: Dict[str, np.ndarray] = field(default_factory=dict)
    work_to_tool: np.ndarray = field(default_factory=lambda: np.eye(4, dtype=np.float64))
    y1_y2_skew_mm: Optional[float] = None
    skew_warnings: List[str] = field(default_factory=list)
    skew_faults: List[str] = field(default_factory=list)
    limit_violations: List[str] = field(default_factory=list)
    axis_values: Dict[str, float] = field(default_factory=dict)


@dataclass(frozen=True)
class _DualGantryPrecomp:
    primary_axis: str
    secondary_axis: str
    span_mm: float
    tilt_sign: float
    skew_warning_mm: float
    skew_trip_mm: float
    max_tilt_mm: float
    u_trans: np.ndarray
    u_tilt: Tuple[float, float, float]
    pivot: np.ndarray


@dataclass(frozen=True)
class _StretchPrecomp:
    child_link: str
    anchor_parent_link: str
    anchor_parent_xyz: np.ndarray
    anchor_target_link: str
    anchor_target_xyz: np.ndarray
    u_local: np.ndarray
    ux2: float
    uy2: float
    uz2: float
    inv_rest_length: float
    min_length_mm: Optional[float]
    max_length_mm: Optional[float]


def _normalize_vec3(vec: Sequence[float]) -> np.ndarray:
    arr = np.asarray(vec, dtype=np.float64)
    norm = float(np.linalg.norm(arr))
    if norm <= 1e-12:
        raise ValueError(f"Zero-length axis vector: {vec}")
    return arr / norm


def _rodrigues_3x3(ux: float, uy: float, uz: float, angle_rad: float) -> np.ndarray:
    """Right-handed 3x3 Rodrigues rotation matrix around unit axis (ux, uy, uz)."""
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    t = 1.0 - c
    tx, ty, tz = t * ux, t * uy, t * uz
    sx, sy, sz = s * ux, s * uy, s * uz
    return np.array(
        [
            [tx * ux + c, tx * uy - sz, tx * uz + sy],
            [tx * uy + sz, ty * uy + c, ty * uz - sx],
            [tx * uz - sy, ty * uz + sx, tz * uz + c],
        ],
        dtype=np.float64,
    )


def _rpy_deg_to_rotation_matrix(rpy_deg: Sequence[float]) -> np.ndarray:
    """Fixed-axis roll-pitch-yaw [roll, pitch, yaw] in deg: Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    roll = math.radians(float(rpy_deg[0]))
    pitch = math.radians(float(rpy_deg[1]))
    yaw = math.radians(float(rpy_deg[2]))

    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


def make_origin_transform(
    origin_xyz: Sequence[float],
    origin_rpy_deg: Sequence[float],
) -> np.ndarray:
    """Construct a rigid 4x4 SE(3) origin transform from xyz (mm) and rpy (deg)."""
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = _rpy_deg_to_rotation_matrix(origin_rpy_deg)
    mat[:3, 3] = np.asarray(origin_xyz, dtype=np.float64)
    return mat


def _invert_orthonormal(mat: np.ndarray) -> np.ndarray:
    """Fast exact SE(3) inverse for internally-constructed orthonormal rigid matrices."""
    rt = mat[:3, :3].T
    inv = np.empty((4, 4), dtype=np.float64)
    inv[:3, :3] = rt
    inv[:3, 3] = -(rt @ mat[:3, 3])
    inv[3, 0] = 0.0
    inv[3, 1] = 0.0
    inv[3, 2] = 0.0
    inv[3, 3] = 1.0
    return inv


def invert_rigid_transform(mat: np.ndarray) -> np.ndarray:
    """Invert an orthonormal right-handed rigid SE(3) 4x4 matrix via R^T."""
    arr = np.asarray(mat, dtype=np.float64)
    if arr.shape != (4, 4):
        raise ValueError(f"Expected 4x4 rigid transform, got shape {arr.shape}")
    rot = arr[:3, :3]
    det = float(np.linalg.det(rot))
    if not np.allclose(rot.T @ rot, np.eye(3), atol=1e-5) or abs(det - 1.0) > 1e-5:
        raise ValueError(
            f"Matrix is not a right-handed orthonormal rigid transform (det={det:.6f})"
        )
    return _invert_orthonormal(arr)


def matrix_to_column_major_list(mat: np.ndarray) -> List[float]:
    """Serialize 4x4 transform into 16-float column-major list for THREE.Matrix4.fromArray()."""
    arr = np.asarray(mat, dtype=np.float64)
    if arr.shape != (4, 4):
        raise ValueError(f"Expected 4x4 matrix, got shape {arr.shape}")
    return [float(x) for x in arr.T.reshape(16)]


def compute_drivetrain_output(
    spec: DrivetrainRatioSpec,
    master_displacement_mm: float,
) -> Tuple[float, bool]:
    """Evaluate drivetrain_ratio equations per `kinematics-and-frames.v1.1.md` §5.

    Returns:
        (value, is_belt_uv):
            - For rotary stages ('screw', 'driver_pulley', 'motor_rotor'): (angle_deg, False)
            - For 'belt_uv': (linear_travel_mm, True)
    """
    dir_sign = -1.0 if spec.invert_dir else 1.0
    theta_screw_rad = 2.0 * math.pi * (float(master_displacement_mm) / float(spec.screw_lead_mm))
    i_belt = float(spec.pulley_teeth_screw) / float(spec.pulley_teeth_motor)
    i_gear = float(spec.gearbox_num) / float(spec.gearbox_denom)

    if spec.stage == "screw":
        return math.degrees(theta_screw_rad) * dir_sign, False
    if spec.stage == "driver_pulley":
        return math.degrees(theta_screw_rad * i_belt) * dir_sign, False
    if spec.stage == "motor_rotor":
        return math.degrees(theta_screw_rad * i_belt * i_gear) * dir_sign, False
    if spec.stage == "belt_uv":
        assert spec.pulley_pitch_radius_mm is not None
        s_belt_mm = theta_screw_rad * float(spec.pulley_pitch_radius_mm) * dir_sign
        return s_belt_mm, True

    raise ValueError(f"Unsupported drivetrain stage: {spec.stage!r}")


class KinematicTreeSolver:
    """Stateless-per-call Forward Kinematics solver operating natively in manifest.world_up."""

    def __init__(self, manifest: MachineManifest) -> None:
        self.manifest = manifest
        self.world_up: WorldUp = manifest.world_up
        self.root_link_id: str = manifest.root_link_id
        self._joint_by_id: Dict[str, JointSpec] = {j.id: j for j in manifest.joints}
        self._ordered_joints: List[JointSpec] = self._build_topological_joints()
        self._mimic_order: List[JointSpec] = self._build_mimic_order()
        self._drivetrain_joints: List[JointSpec] = [
            j for j in self._ordered_joints if j.drivetrain_ratio is not None
        ]

        # Precompute defaults so solve() avoids repeated comprehensions
        self._default_joint_values: Dict[str, float] = {
            j.id: float(j.home) for j in self._ordered_joints
        }
        self._default_resolved_axes: Dict[str, float] = {
            axis_name: float(self._joint_by_id[target_jid].home)
            for axis_name, target_jid in manifest.axis_mapping.items()
        }
        self._axis_direct_target: Dict[str, str] = {
            axis_name: target_jid
            for axis_name, target_jid in manifest.axis_mapping.items()
            if self._joint_by_id[target_jid].type != "dual_gantry_coupled"
        }

        # Precompute static origin transforms, identity flags, and unit axes
        eye4 = np.eye(4, dtype=np.float64)
        self._origin_transforms: Dict[str, np.ndarray] = {}
        self._origin_is_identity: Dict[str, bool] = {}
        self._joint_unit_axes: Dict[str, Tuple[float, float, float]] = {}
        self._joint_unit_axes_arr: Dict[str, np.ndarray] = {}
        self._dual_gantry_precomp: Dict[str, _DualGantryPrecomp] = {}

        for j in self._ordered_joints:
            t_orig = make_origin_transform(j.origin_xyz, j.origin_rpy)
            self._origin_transforms[j.id] = t_orig
            self._origin_is_identity[j.id] = bool(np.array_equal(t_orig, eye4))

            if j.axis is not None:
                u = _normalize_vec3(j.axis)
                self._joint_unit_axes[j.id] = (float(u[0]), float(u[1]), float(u[2]))
                self._joint_unit_axes_arr[j.id] = u

            if j.type == "dual_gantry_coupled" and j.dual_gantry is not None:
                dg = j.dual_gantry
                u_trans = _normalize_vec3(dg.translate_axis)
                u_tilt = _normalize_vec3(dg.tilt_axis)
                self._dual_gantry_precomp[j.id] = _DualGantryPrecomp(
                    primary_axis=dg.primary_axis,
                    secondary_axis=dg.secondary_axis,
                    span_mm=float(dg.span_mm),
                    tilt_sign=float(dg.tilt_sign),
                    skew_warning_mm=float(dg.skew_warning_mm),
                    skew_trip_mm=float(dg.skew_trip_mm),
                    max_tilt_mm=float(dg.max_tilt_mm),
                    u_trans=u_trans,
                    u_tilt=(float(u_tilt[0]), float(u_tilt[1]), float(u_tilt[2])),
                    pivot=np.asarray(dg.pivot_offset_xyz, dtype=np.float64),
                )

        self._mount_entries: List[Tuple[str, str, np.ndarray, bool]] = []
        for name, m in manifest.mounts.items():
            t_m = make_origin_transform(m.origin_xyz, m.origin_rpy)
            self._mount_entries.append(
                (name, m.parent_link, t_m, bool(np.array_equal(t_m, eye4)))
            )

        self._stretch_precomp: List[_StretchPrecomp] = []
        for j in self._ordered_joints:
            if j.type == "linear_stretch" and j.linear_stretch is not None:
                ls = j.linear_stretch
                u_local = _normalize_vec3(ls.stretch_axis)
                self._stretch_precomp.append(
                    _StretchPrecomp(
                        child_link=j.child,
                        anchor_parent_link=ls.anchor_parent_link,
                        anchor_parent_xyz=np.asarray(ls.anchor_parent_xyz, dtype=np.float64),
                        anchor_target_link=ls.anchor_target_link,
                        anchor_target_xyz=np.asarray(ls.anchor_target_xyz, dtype=np.float64),
                        u_local=u_local,
                        ux2=float(u_local[0] ** 2),
                        uy2=float(u_local[1] ** 2),
                        uz2=float(u_local[2] ** 2),
                        inv_rest_length=1.0 / float(ls.rest_length_mm),
                        min_length_mm=(
                            float(ls.min_length_mm) if ls.min_length_mm is not None else None
                        ),
                        max_length_mm=(
                            float(ls.max_length_mm) if ls.max_length_mm is not None else None
                        ),
                    )
                )

        self.linear_stretch_link_ids: FrozenSet[str] = frozenset(
            sp.child_link for sp in self._stretch_precomp
        )

    def _build_topological_joints(self) -> List[JointSpec]:
        children_joints: Dict[str, List[JointSpec]] = {
            link.id: [] for link in self.manifest.links
        }
        for joint in self.manifest.joints:
            children_joints[joint.parent].append(joint)

        ordered: List[JointSpec] = []
        queue: deque[str] = deque([self.root_link_id])
        while queue:
            parent_id = queue.popleft()
            for joint in children_joints[parent_id]:
                ordered.append(joint)
                queue.append(joint.child)
        return ordered

    def _build_mimic_order(self) -> List[JointSpec]:
        """Order mimic joints so every mimic target is evaluated before its dependents."""
        mimic_joints = [j for j in self.manifest.joints if j.mimic is not None]
        ordered: List[JointSpec] = []
        visited: set[str] = set()

        def visit(joint: JointSpec) -> None:
            if joint.id in visited:
                return
            if joint.mimic is not None:
                target = self._joint_by_id[joint.mimic.joint]
                if target.mimic is not None:
                    visit(target)
            visited.add(joint.id)
            ordered.append(joint)

        for j in mimic_joints:
            visit(j)
        return ordered

    def solve(
        self,
        axis_values: Optional[Mapping[str, float]] = None,
        *,
        enforce_limits: bool = True,
    ) -> KinematicState:
        """Compute full rigid FK, drivetrain ratios, dual-gantry coupling, and post-FK stretch."""
        joint_values = self._default_joint_values.copy()
        resolved_axes = self._default_resolved_axes.copy()

        # Apply caller-provided coordinates (axis names or direct joint IDs)
        if axis_values:
            direct_map = self._axis_direct_target
            axis_map = self.manifest.axis_mapping
            joint_by_id = self._joint_by_id
            for key, raw_val in axis_values.items():
                val = float(raw_val)
                resolved_axes[key] = val
                target_jid = direct_map.get(key)
                if target_jid is not None:
                    joint_values[target_jid] = val
                elif key not in axis_map and key in joint_by_id:
                    joint_values[key] = val

        # Evaluate drivetrain_ratio joints from their master_axis displacements
        belt_uv_travel_mm: Dict[str, float] = {}
        for joint in self._drivetrain_joints:
            dr = joint.drivetrain_ratio
            assert dr is not None
            master_disp = resolved_axes.get(dr.master_axis)
            if master_disp is None:
                master_disp = joint_values.get(dr.master_axis, 0.0)
            out_val, is_belt = compute_drivetrain_output(dr, master_disp)
            if is_belt:
                belt_uv_travel_mm[joint.id] = out_val
            else:
                joint_values[joint.id] = out_val

        # Evaluate mimic joints in topological dependency order
        for joint in self._mimic_order:
            m = joint.mimic
            assert m is not None
            joint_values[joint.id] = joint_values[m.joint] * m.multiplier + m.offset

        # Limit enforcement & rigid forward kinematics pass
        limit_violations: List[str] = []
        skew_warnings: List[str] = []
        skew_faults: List[str] = []
        y1_y2_skew_mm: Optional[float] = None

        link_poses: Dict[str, np.ndarray] = {
            self.root_link_id: np.eye(4, dtype=np.float64)
        }

        origin_transforms = self._origin_transforms
        origin_is_id = self._origin_is_identity
        unit_axes_tuple = self._joint_unit_axes
        unit_axes_arr = self._joint_unit_axes_arr
        dg_precomp_map = self._dual_gantry_precomp

        for joint in self._ordered_joints:
            jid = joint.id
            jtype = joint.type
            t_parent = link_poses[joint.parent]
            if origin_is_id[jid]:
                t_po = t_parent
            else:
                t_po = t_parent @ origin_transforms[jid]

            if jtype == "fixed" or jtype == "linear_stretch":
                link_poses[joint.child] = t_po.copy() if origin_is_id[jid] else t_po

            elif jtype == "prismatic":
                q = joint_values[jid]
                if joint.limits is not None:
                    lo, hi = joint.limits
                    if q < lo - 1e-9 or q > hi + 1e-9:
                        limit_violations.append(
                            f"joint '{jid}' value {q:.4f} outside limits [{lo}, {hi}]"
                        )
                disp = q * joint.sign
                out = t_po.copy() if origin_is_id[jid] else t_po
                if disp != 0.0:
                    out[:3, 3] = out[:3, 3] + (out[:3, :3] @ unit_axes_arr[jid]) * disp
                link_poses[joint.child] = out

            elif jtype == "revolute":
                q = joint_values[jid]
                if (not joint.continuous) and (joint.limits is not None):
                    lo, hi = joint.limits
                    if q < lo - 1e-9 or q > hi + 1e-9:
                        limit_violations.append(
                            f"joint '{jid}' value {q:.4f} outside limits [{lo}, {hi}]"
                        )
                angle_deg = q * joint.sign
                out = t_po.copy() if origin_is_id[jid] else t_po
                if angle_deg != 0.0:
                    ux, uy, uz = unit_axes_tuple[jid]
                    r_mot = _rodrigues_3x3(ux, uy, uz, math.radians(angle_deg))
                    out[:3, :3] = out[:3, :3] @ r_mot
                link_poses[joint.child] = out

            elif jtype == "dual_gantry_coupled":
                dgp = dg_precomp_map[jid]
                r_mot, t_mot, y_center, skew_signed = self._eval_dual_gantry(
                    joint=joint,
                    dgp=dgp,
                    resolved_axes=resolved_axes,
                    skew_warnings=skew_warnings,
                    skew_faults=skew_faults,
                    limit_violations=limit_violations,
                )
                joint_values[jid] = y_center
                y1_y2_skew_mm = skew_signed

                out = np.empty((4, 4), dtype=np.float64)
                r_po = t_po[:3, :3]
                out[:3, :3] = r_po @ r_mot
                out[:3, 3] = t_po[:3, 3] + r_po @ t_mot
                out[3, 0] = 0.0
                out[3, 1] = 0.0
                out[3, 2] = 0.0
                out[3, 3] = 1.0
                link_poses[joint.child] = out

        if enforce_limits and limit_violations:
            raise JointLimitError(limit_violations)

        # Post-FK non-rigid linear_stretch pass (ADR-005): emit link_scales without
        # mutating rigid link_poses (keeps every R strictly orthonormal with det=+1).
        link_scales: Dict[str, Tuple[float, float, float]] = {}
        for sp in self._stretch_precomp:
            t_a = link_poses[sp.anchor_parent_link]
            t_b = link_poses[sp.anchor_target_link]
            p_a = t_a[:3, :3] @ sp.anchor_parent_xyz + t_a[:3, 3]
            p_b = t_b[:3, :3] @ sp.anchor_target_xyz + t_b[:3, 3]

            u_world = link_poses[sp.child_link][:3, :3] @ sp.u_local
            v = p_b - p_a
            l_curr = abs(
                float(v[0] * u_world[0] + v[1] * u_world[1] + v[2] * u_world[2])
            )
            if sp.min_length_mm is not None and l_curr < sp.min_length_mm:
                l_curr = sp.min_length_mm
            if sp.max_length_mm is not None and l_curr > sp.max_length_mm:
                l_curr = sp.max_length_mm

            delta_s = l_curr * sp.inv_rest_length - 1.0
            link_scales[sp.child_link] = (
                1.0 + delta_s * sp.ux2,
                1.0 + delta_s * sp.uy2,
                1.0 + delta_s * sp.uz2,
            )

        # Evaluate named mounts
        mount_poses: Dict[str, np.ndarray] = {}
        for mount_name, parent_link, t_m, m_is_id in self._mount_entries:
            p_pose = link_poses[parent_link]
            mount_poses[mount_name] = p_pose if m_is_id else (p_pose @ t_m)

        # Workpiece-to-Tool transform: (^World T_Work)^-1 @ ^World T_Tool
        t_work = mount_poses.get("workpiece")
        t_tool = mount_poses.get("active_tool")
        if t_work is not None and t_tool is not None:
            work_to_tool = _invert_orthonormal(t_work) @ t_tool
        else:
            work_to_tool = np.eye(4, dtype=np.float64)

        return KinematicState(
            joint_values=joint_values,
            link_poses=link_poses,
            link_scales=link_scales,
            belt_uv_travel_mm=belt_uv_travel_mm,
            mount_poses=mount_poses,
            work_to_tool=work_to_tool,
            y1_y2_skew_mm=y1_y2_skew_mm,
            skew_warnings=skew_warnings,
            skew_faults=skew_faults,
            limit_violations=limit_violations,
            axis_values=resolved_axes,
        )

    def _eval_dual_gantry(
        self,
        joint: JointSpec,
        dgp: _DualGantryPrecomp,
        resolved_axes: Mapping[str, float],
        skew_warnings: List[str],
        skew_faults: List[str],
        limit_violations: List[str],
    ) -> Tuple[np.ndarray, np.ndarray, float, float]:
        y1 = resolved_axes.get(dgp.primary_axis, joint.home)
        y2 = resolved_axes.get(dgp.secondary_axis, joint.home)
        if joint.limits is not None:
            lo, hi = joint.limits
            if y1 < lo - 1e-9 or y1 > hi + 1e-9:
                limit_violations.append(
                    f"dual_gantry '{joint.id}' axis '{dgp.primary_axis}' value {y1:.4f} "
                    f"outside limits [{lo}, {hi}]"
                )
            if y2 < lo - 1e-9 or y2 > hi + 1e-9:
                limit_violations.append(
                    f"dual_gantry '{joint.id}' axis '{dgp.secondary_axis}' value {y2:.4f} "
                    f"outside limits [{lo}, {hi}]"
                )

        y_center = 0.5 * (y1 + y2)
        skew_signed = y2 - y1
        skew_abs = abs(skew_signed)

        if skew_abs > dgp.skew_warning_mm + 1e-12:
            skew_warnings.append(
                f"dual_gantry '{joint.id}' |{dgp.secondary_axis}-{dgp.primary_axis}|="
                f"{skew_abs:.3f} mm > skew_warning_mm ({dgp.skew_warning_mm:.3f} mm)"
            )
        if skew_abs > dgp.skew_trip_mm + 1e-12:
            skew_faults.append("SMC606_Y1_Y2_SKEW_FAULT")
        if skew_abs > dgp.max_tilt_mm + 1e-12:
            limit_violations.append(
                f"dual_gantry '{joint.id}' |{dgp.secondary_axis}-{dgp.primary_axis}|="
                f"{skew_abs:.3f} mm > max_tilt_mm ({dgp.max_tilt_mm:.3f} mm)"
            )

        # Closed-form SE(3) for T(u_trans * y_center) @ T(+piv) @ R(u_tilt, sign*theta) @ T(-piv):
        #   R_motion = R(u_tilt, tilt_sign * theta_tilt)
        #   t_motion = piv - R_motion @ piv + u_trans * y_center
        if skew_abs == 0.0:
            r_mot = np.eye(3, dtype=np.float64)
            t_mot = dgp.u_trans * y_center
        else:
            theta_tilt_rad = math.atan2(skew_signed, dgp.span_mm)
            ux, uy, uz = dgp.u_tilt
            r_mot = _rodrigues_3x3(ux, uy, uz, dgp.tilt_sign * theta_tilt_rad)
            t_mot = dgp.pivot - (r_mot @ dgp.pivot) + dgp.u_trans * y_center
        return r_mot, t_mot, y_center, skew_signed
