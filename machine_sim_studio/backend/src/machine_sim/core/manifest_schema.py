"""Universal Machine Manifest v1.1 Pydantic schema & topology validator.

Implements frozen contract `machine-manifest.v1.1.schema.json` with deterministic
backward compatibility for v1.0 manifests (ADR-003).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Annotated, Dict, List, Literal, Optional, Tuple, Union

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

SchemaVersion = Literal["1.0", "1.1"]
MachineCategory = Literal[
    "grinder",
    "pressbrake",
    "laser_tube",
    "welder_3p2r",
    "painter_3p2r",
    "generic",
]
WorldUp = Literal["+Z", "+Y"]
ShellVisibilityMode = Literal["SOLID", "XRAY_GHOST", "HIDDEN"]
VisibilityGroup = Literal[
    "SHELL_FRAME",
    "SHELL_HOOD",
    "SAFETY_GUARD",
    "TOOLING",
    "ACTUATOR",
    "WORKPIECE",
    "SENSOR",
]
FeatureFlag = Literal[
    "ALWAYS",
    "LINEAR_SCALE_ENABLED",
    "AOPD_ENABLED",
    "CROWN_MOTORIZED",
]
CollisionLevel = Literal["CRITICAL", "ADVISORY", "PROCESS", "GUARD_TRIP"]
DefaultCollisionPolicy = Literal["CRITICAL", "ADVISORY", "IGNORE", "FATAL_CRASH"]
CollisionPairPolicy = Literal[
    "IGNORE",
    "CRITICAL",
    "ADVISORY",
    "PROCESS_WHEN_SPINDLE_ON",
    "PROCESS_WHEN_PROBE_ARMED",
    "PROCESS_WHEN_BENDING",
    "GUARD_TRIP_WHEN_AOPD_ACTIVE",
    "FATAL_CRASH",
    "PROCESS_CONTACT_WHEN_SPINDLE_ON",
    "PROBE_CONTACT_WHEN_ARMED",
]
JointType = Literal[
    "fixed",
    "prismatic",
    "revolute",
    "dual_gantry_coupled",
    "linear_stretch",
]
DrivetrainStage = Literal["screw", "driver_pulley", "motor_rotor", "belt_uv"]
SensorType = Literal[
    "contact_probe",
    "aopd_laser_curtain",
    "capacitive_height",
    "limit_switch",
]
YFeedbackMode = Literal["WithLinearScale", "WithoutLinearScaleServoOaOb"]
CameraPreset = Literal[
    "ISO_FRONT_RIGHT",
    "FRONT_OPERATOR",
    "SIDE_THROAT_CUTAWAY",
    "REAR_BACKGAUGE",
    "TOP_DRIVETRAIN",
]

Vec2 = Tuple[float, float]
Vec3 = Tuple[float, float, float]


def _validate_finite_vec(vec: Tuple[float, ...], name: str) -> Tuple[float, ...]:
    for val in vec:
        if not math.isfinite(val):
            raise ValueError(f"{name} must contain finite numbers, got {vec}")
    return vec


def _validate_nonzero_vec3(vec: Vec3, name: str) -> Vec3:
    _validate_finite_vec(vec, name)
    norm = math.sqrt(vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2])
    if norm <= 1e-9:
        raise ValueError(f"{name} must be a non-zero 3D vector, got {vec}")
    return vec


def _validate_strict_sign(value: int, name: str) -> int:
    if isinstance(value, bool) or value not in (-1, 1):
        raise ValueError(f"{name} must be -1 or 1, got {value!r}")
    return value


class UnitsSpec(BaseModel):
    model_config = ConfigDict(extra="forbid")

    length: Literal["mm"] = "mm"
    angle: Literal["deg"] = "deg"


class BoxGeometrySpec(BaseModel):
    model_config = ConfigDict(extra="allow")

    type: Literal["box"]
    size: Vec3
    color_hex: str = "#8899aa"

    @field_validator("size")
    @classmethod
    def _check_positive_size(cls, v: Vec3) -> Vec3:
        _validate_finite_vec(v, "size")
        if any(dim <= 0.0 for dim in v):
            raise ValueError(f"box size dimensions must all be > 0, got {v}")
        return v


class CylinderGeometrySpec(BaseModel):
    model_config = ConfigDict(extra="allow")

    type: Literal["cylinder"]
    radius: float = Field(gt=0.0)
    length: float = Field(gt=0.0)
    sections: int = Field(default=64, ge=16, le=256)
    color_hex: str = "#8899aa"

    @field_validator("radius", "length")
    @classmethod
    def _check_finite(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("cylinder dimensions must be finite")
        return v


class RevolvedProfileGeometrySpec(BaseModel):
    model_config = ConfigDict(extra="allow")

    type: Literal["revolved_profile"]
    profile_rz: List[Vec2] = Field(min_length=3)
    abrasive_segments: List[Tuple[int, int]] = Field(default_factory=list)
    sections: int = Field(default=64, ge=16, le=256)
    color_hex: str = "#8899aa"

    @field_validator("profile_rz")
    @classmethod
    def _check_profile_rz(cls, v: List[Vec2]) -> List[Vec2]:
        for idx, (r, z) in enumerate(v):
            if not (math.isfinite(r) and math.isfinite(z)):
                raise ValueError(f"profile_rz[{idx}] must be finite, got {(r, z)}")
            if r < 0.0:
                raise ValueError(
                    f"profile_rz[{idx}] radius r must be >= 0, got {r}"
                )
        return v

    @model_validator(mode="after")
    def _check_abrasive_segments(self) -> RevolvedProfileGeometrySpec:
        n = len(self.profile_rz)
        for seg_idx, (a, b) in enumerate(self.abrasive_segments):
            if a < 0 or b < 0 or a >= n or b >= n:
                raise ValueError(
                    f"abrasive_segments[{seg_idx}]={(a, b)} out of range for profile_rz length {n}"
                )
        return self


class ExtrudedProfileGeometrySpec(BaseModel):
    model_config = ConfigDict(extra="allow")

    type: Literal["extruded_profile"]
    profile_xy: List[Vec2] = Field(min_length=3)
    extrude_depth: float = Field(gt=0.0)
    color_hex: str = "#8899aa"

    @field_validator("profile_xy")
    @classmethod
    def _check_profile_xy(cls, v: List[Vec2]) -> List[Vec2]:
        for idx, (x, y) in enumerate(v):
            if not (math.isfinite(x) and math.isfinite(y)):
                raise ValueError(f"profile_xy[{idx}] must be finite, got {(x, y)}")
        return v

    @field_validator("extrude_depth")
    @classmethod
    def _check_depth_finite(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("extrude_depth must be finite")
        return v


class MeshGeometrySpec(BaseModel):
    model_config = ConfigDict(extra="allow")

    type: Literal["mesh"]
    uri: str = Field(min_length=1)
    scale: float = Field(default=1.0, gt=0.0)
    color_hex: str = "#8899aa"

    @field_validator("scale")
    @classmethod
    def _check_scale_finite(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("mesh scale must be finite")
        return v


GeometrySpec = Annotated[
    Union[
        BoxGeometrySpec,
        CylinderGeometrySpec,
        RevolvedProfileGeometrySpec,
        ExtrudedProfileGeometrySpec,
        MeshGeometrySpec,
    ],
    Field(discriminator="type"),
]


class LinkSpec(BaseModel):
    model_config = ConfigDict(extra="allow")

    id: str = Field(min_length=1)
    geometry: GeometrySpec
    visibility_group: Optional[VisibilityGroup] = None
    default_visibility: ShellVisibilityMode = "SOLID"
    xray_alpha: float = Field(default=0.18, ge=0.0, le=1.0)
    feature_flag: FeatureFlag = "ALWAYS"


class MimicSpec(BaseModel):
    model_config = ConfigDict(extra="forbid")

    joint: str = Field(min_length=1)
    multiplier: float = 1.0
    offset: float = 0.0

    @field_validator("multiplier", "offset")
    @classmethod
    def _check_finite(cls, v: float) -> float:
        if not math.isfinite(v):
            raise ValueError("mimic parameters must be finite")
        return v


class DualGantryCoupledSpec(BaseModel):
    model_config = ConfigDict(extra="forbid")

    primary_axis: str = Field(default="Y1", min_length=1)
    secondary_axis: str = Field(default="Y2", min_length=1)
    span_mm: float = Field(default=2150.0, gt=0.0)
    pivot_offset_xyz: Vec3 = (0.0, 0.0, 1250.0)
    translate_axis: Vec3 = (0.0, 1.0, 0.0)
    tilt_axis: Vec3 = (1.0, 0.0, 0.0)
    tilt_sign: Literal[-1, 1] = -1
    skew_warning_mm: float = Field(default=0.30, ge=0.0)
    skew_trip_mm: float = Field(default=1.00, ge=0.0)
    max_tilt_mm: float = Field(default=1.50, ge=0.0)
    reference_mm: float = 350.0
    pinch_y_mm: Optional[float] = None

    @field_validator("pivot_offset_xyz")
    @classmethod
    def _check_pivot_finite(cls, v: Vec3) -> Vec3:
        _validate_finite_vec(v, "pivot_offset_xyz")
        return v

    @field_validator("translate_axis")
    @classmethod
    def _check_translate_axis(cls, v: Vec3) -> Vec3:
        return _validate_nonzero_vec3(v, "translate_axis")

    @field_validator("tilt_axis")
    @classmethod
    def _check_tilt_axis(cls, v: Vec3) -> Vec3:
        return _validate_nonzero_vec3(v, "tilt_axis")

    @field_validator("tilt_sign", mode="before")
    @classmethod
    def _check_tilt_sign(cls, v: int) -> int:
        return _validate_strict_sign(v, "tilt_sign")

    @model_validator(mode="after")
    def _check_axes_distinct(self) -> DualGantryCoupledSpec:
        if self.primary_axis == self.secondary_axis:
            raise ValueError(
                "dual_gantry primary_axis and secondary_axis must be distinct"
            )
        return self


class DrivetrainRatioSpec(BaseModel):
    model_config = ConfigDict(extra="forbid")

    master_axis: str = Field(min_length=1)
    gearbox_num: float = Field(gt=0.0)
    gearbox_denom: float = Field(gt=0.0)
    pulley_teeth_motor: float = Field(gt=0.0)
    pulley_teeth_screw: float = Field(gt=0.0)
    screw_lead_mm: float = Field(gt=0.0)
    pulley_pitch_radius_mm: Optional[float] = Field(default=None, gt=0.0)
    stage: DrivetrainStage
    invert_dir: bool = False

    @model_validator(mode="after")
    def _check_belt_uv_radius(self) -> DrivetrainRatioSpec:
        if self.stage == "belt_uv" and self.pulley_pitch_radius_mm is None:
            raise ValueError(
                "pulley_pitch_radius_mm is required when drivetrain_ratio stage == 'belt_uv'"
            )
        return self


class LinearStretchSpec(BaseModel):
    model_config = ConfigDict(extra="forbid")

    anchor_parent_link: str = Field(min_length=1)
    anchor_parent_xyz: Vec3
    anchor_target_link: str = Field(min_length=1)
    anchor_target_xyz: Vec3
    stretch_axis: Vec3 = (0.0, 1.0, 0.0)
    rest_length_mm: float = Field(gt=0.0)
    min_length_mm: Optional[float] = Field(default=None, ge=0.0)
    max_length_mm: Optional[float] = Field(default=None, gt=0.0)

    @field_validator("anchor_parent_xyz", "anchor_target_xyz")
    @classmethod
    def _check_anchor_finite(cls, v: Vec3) -> Vec3:
        _validate_finite_vec(v, "anchor_xyz")
        return v

    @field_validator("stretch_axis")
    @classmethod
    def _check_stretch_axis(cls, v: Vec3) -> Vec3:
        return _validate_nonzero_vec3(v, "stretch_axis")

    @model_validator(mode="after")
    def _check_length_bounds(self) -> LinearStretchSpec:
        if (
            self.min_length_mm is not None
            and self.max_length_mm is not None
            and self.min_length_mm > self.max_length_mm
        ):
            raise ValueError(
                f"linear_stretch min_length_mm ({self.min_length_mm}) "
                f"must be <= max_length_mm ({self.max_length_mm})"
            )
        return self


class JointSpec(BaseModel):
    model_config = ConfigDict(extra="allow")

    id: str = Field(min_length=1)
    type: JointType
    parent: str = Field(min_length=1)
    child: str = Field(min_length=1)
    origin_xyz: Vec3 = (0.0, 0.0, 0.0)
    origin_rpy: Vec3 = (0.0, 0.0, 0.0)
    axis: Optional[Vec3] = None
    sign: Literal[-1, 1] = 1
    limits: Optional[Vec2] = None
    continuous: bool = False
    home: float = 0.0
    mimic: Optional[MimicSpec] = None
    dual_gantry: Optional[DualGantryCoupledSpec] = None
    drivetrain_ratio: Optional[DrivetrainRatioSpec] = None
    linear_stretch: Optional[LinearStretchSpec] = None

    @field_validator("origin_xyz", "origin_rpy")
    @classmethod
    def _check_origin_finite(cls, v: Vec3) -> Vec3:
        _validate_finite_vec(v, "origin")
        return v

    @field_validator("sign", mode="before")
    @classmethod
    def _check_sign(cls, v: int) -> int:
        return _validate_strict_sign(v, "sign")

    @field_validator("limits")
    @classmethod
    def _check_limits(cls, v: Optional[Vec2]) -> Optional[Vec2]:
        if v is not None:
            _validate_finite_vec(v, "limits")
            if v[0] > v[1]:
                raise ValueError(
                    f"joint limits must satisfy lower <= upper, got {v}"
                )
        return v

    @model_validator(mode="after")
    def _check_joint_type_constraints(self) -> JointSpec:
        if self.parent == self.child:
            raise ValueError(
                f"joint '{self.id}' cannot have identical parent and child '{self.parent}'"
            )

        if self.type in ("prismatic", "revolute"):
            if self.axis is None:
                raise ValueError(
                    f"joint '{self.id}' of type '{self.type}' requires non-zero 'axis'"
                )
            _validate_nonzero_vec3(self.axis, f"joint '{self.id}' axis")
        elif self.axis is not None:
            _validate_nonzero_vec3(self.axis, f"joint '{self.id}' axis")

        if self.type == "dual_gantry_coupled" and self.dual_gantry is None:
            raise ValueError(
                f"joint '{self.id}' of type 'dual_gantry_coupled' requires 'dual_gantry' spec"
            )

        if self.type == "linear_stretch" and self.linear_stretch is None:
            raise ValueError(
                f"joint '{self.id}' of type 'linear_stretch' requires 'linear_stretch' spec"
            )

        return self


class MountSpec(BaseModel):
    model_config = ConfigDict(extra="forbid")

    parent_link: str = Field(min_length=1)
    origin_xyz: Vec3 = (0.0, 0.0, 0.0)
    origin_rpy: Vec3 = (0.0, 0.0, 0.0)

    @field_validator("origin_xyz", "origin_rpy")
    @classmethod
    def _check_origin_finite(cls, v: Vec3) -> Vec3:
        _validate_finite_vec(v, "mount origin")
        return v


class VirtualSensorSpec(BaseModel):
    model_config = ConfigDict(extra="allow")

    id: str = Field(min_length=1)
    type: SensorType
    sensor_link: str = Field(min_length=1)
    target_group: str = Field(min_length=1)
    plc_input: str = Field(min_length=1)
    overtravel_limit_mm: float = Field(default=1.5, ge=0.0)


class CollisionPairRule(BaseModel):
    model_config = ConfigDict(extra="forbid")

    a: str = Field(min_length=1)
    b: str = Field(min_length=1)
    policy: CollisionPairPolicy
    tolerance_mm: float = Field(default=0.0, ge=0.0)


class CollisionRulesSpec(BaseModel):
    model_config = ConfigDict(extra="forbid")

    default: DefaultCollisionPolicy = "CRITICAL"
    ignore_adjacent: bool = True
    advisory_threshold_mm: float = Field(default=5.0, ge=0.0)
    watchlist: List[Tuple[str, str]] = Field(default_factory=list)
    pairs: List[CollisionPairRule] = Field(default_factory=list)


class RuntimeOptionsSpec(BaseModel):
    model_config = ConfigDict(extra="allow")

    y_feedback_mode: Optional[YFeedbackMode] = None
    aopd_laser_guard_installed: bool = True
    default_camera_preset: CameraPreset = "ISO_FRONT_RIGHT"


class MachineManifest(BaseModel):
    model_config = ConfigDict(extra="allow")

    schema_version: SchemaVersion = "1.1"
    machine_id: str = Field(min_length=1)
    display_name: str = Field(min_length=1)
    machine_category: MachineCategory = "generic"
    world_up: WorldUp = "+Z"
    units: UnitsSpec = Field(default_factory=UnitsSpec)
    links: List[LinkSpec] = Field(min_length=1)
    joints: List[JointSpec] = Field(default_factory=list)
    axis_mapping: Dict[str, str] = Field(default_factory=dict)
    mounts: Dict[str, MountSpec] = Field(default_factory=dict)
    virtual_sensors: List[VirtualSensorSpec] = Field(default_factory=list)
    collision_rules: CollisionRulesSpec = Field(default_factory=CollisionRulesSpec)
    runtime_options: RuntimeOptionsSpec = Field(default_factory=RuntimeOptionsSpec)

    @model_validator(mode="after")
    def _validate_topology_and_references(self) -> MachineManifest:
        # 1. Unique link IDs
        link_ids: set[str] = set()
        for link in self.links:
            if link.id in link_ids:
                raise ValueError(f"duplicate link id '{link.id}'")
            link_ids.add(link.id)

        # 2. Unique joint IDs & valid link endpoints
        joint_by_id: Dict[str, JointSpec] = {}
        parent_of: Dict[str, str] = {}
        children_of: Dict[str, List[str]] = {lid: [] for lid in link_ids}

        for joint in self.joints:
            if joint.id in joint_by_id:
                raise ValueError(f"duplicate joint id '{joint.id}'")
            joint_by_id[joint.id] = joint

            if joint.parent not in link_ids:
                raise ValueError(
                    f"joint '{joint.id}' references unknown parent link '{joint.parent}'"
                )
            if joint.child not in link_ids:
                raise ValueError(
                    f"joint '{joint.id}' references unknown child link '{joint.child}'"
                )
            if joint.child in parent_of:
                raise ValueError(
                    f"link '{joint.child}' has multiple parent joints (tree required)"
                )
            parent_of[joint.child] = joint.parent
            children_of[joint.parent].append(joint.child)

        # 3. Single root & connected acyclic tree
        roots = [lid for lid in link_ids if lid not in parent_of]
        if len(roots) == 0:
            raise ValueError(
                "kinematic graph has no root link (contains a cycle)"
            )
        if len(roots) > 1:
            raise ValueError(
                f"kinematic tree must have exactly one root link, found {sorted(roots)}"
            )

        root = roots[0]
        visited: set[str] = set()
        stack: List[str] = [root]
        while stack:
            curr = stack.pop()
            if curr in visited:
                raise ValueError(
                    f"kinematic graph contains a cycle involving link '{curr}'"
                )
            visited.add(curr)
            stack.extend(children_of[curr])

        if len(visited) != len(link_ids):
            unreached = sorted(link_ids - visited)
            raise ValueError(
                f"kinematic tree has disconnected links or isolated cycles: {unreached}"
            )

        # 4. Mimic references & acyclicity
        mimic_target: Dict[str, str] = {}
        for joint in self.joints:
            if joint.mimic is not None:
                target = joint.mimic.joint
                if target == joint.id:
                    raise ValueError(
                        f"joint '{joint.id}' cannot mimic itself"
                    )
                if target not in joint_by_id:
                    raise ValueError(
                        f"joint '{joint.id}' mimic target '{target}' does not exist"
                    )
                mimic_target[joint.id] = target

        # 3-color DFS on mimic dependency edges
        color: Dict[str, int] = {}  # 0=unvisited, 1=visiting, 2=done
        for jid in mimic_target:
            if color.get(jid, 0) != 0:
                continue
            path: List[str] = []
            curr: Optional[str] = jid
            while curr is not None and curr in mimic_target:
                state = color.get(curr, 0)
                if state == 1:
                    raise ValueError(
                        f"mimic cycle detected involving joint '{curr}'"
                    )
                if state == 2:
                    break
                color[curr] = 1
                path.append(curr)
                curr = mimic_target[curr]
            for node in path:
                color[node] = 2

        # 5. Linear stretch anchor links
        for joint in self.joints:
            if joint.linear_stretch is not None:
                ls = joint.linear_stretch
                if ls.anchor_parent_link not in link_ids:
                    raise ValueError(
                        f"joint '{joint.id}' linear_stretch unknown anchor_parent_link "
                        f"'{ls.anchor_parent_link}'"
                    )
                if ls.anchor_target_link not in link_ids:
                    raise ValueError(
                        f"joint '{joint.id}' linear_stretch unknown anchor_target_link "
                        f"'{ls.anchor_target_link}'"
                    )

        # 6. axis_mapping targets
        for axis_name, target_joint in self.axis_mapping.items():
            if target_joint not in joint_by_id:
                raise ValueError(
                    f"axis_mapping '{axis_name}' references unknown joint '{target_joint}'"
                )

        # 7. mounts link references
        for mount_name, mount in self.mounts.items():
            if mount.parent_link not in link_ids:
                raise ValueError(
                    f"mount '{mount_name}' references unknown parent_link '{mount.parent_link}'"
                )

        # 8. virtual_sensors uniqueness & link references
        sensor_ids: set[str] = set()
        for sensor in self.virtual_sensors:
            if sensor.id in sensor_ids:
                raise ValueError(f"duplicate virtual sensor id '{sensor.id}'")
            sensor_ids.add(sensor.id)
            if sensor.sensor_link not in link_ids:
                raise ValueError(
                    f"virtual sensor '{sensor.id}' references unknown sensor_link "
                    f"'{sensor.sensor_link}'"
                )

        return self

    @property
    def root_link_id(self) -> str:
        child_links = {j.child for j in self.joints}
        for link in self.links:
            if link.id not in child_links:
                return link.id
        raise RuntimeError("Validated manifest must have a root link")

    def get_link(self, link_id: str) -> LinkSpec:
        for link in self.links:
            if link.id == link_id:
                return link
        raise KeyError(f"Unknown link id '{link_id}'")

    def get_joint(self, joint_id: str) -> JointSpec:
        for joint in self.joints:
            if joint.id == joint_id:
                return joint
        raise KeyError(f"Unknown joint id '{joint_id}'")

    @classmethod
    def load_file(cls, path: Union[str, Path]) -> MachineManifest:
        file_path = Path(path)
        raw = file_path.read_text(encoding="utf-8")
        return cls.model_validate_json(raw)
