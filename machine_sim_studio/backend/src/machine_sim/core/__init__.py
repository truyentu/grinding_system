"""Pure headless core simulation engine (v1.1).

Strictly zero UI, windowing, or web-server imports allowed in this package.
"""

from machine_sim.core.collision_engine import (
    ClearanceMeasurement,
    CollisionEngine,
    CollisionEvent,
    CollisionReport,
    ProcessIOState,
)
from machine_sim.core.geometry_builder import (
    LinkSolid,
    build_link_solid,
    build_workpiece_blank_solid,
    export_solid_to_glb,
)
from machine_sim.core.kinematic_tree import (
    JointLimitError,
    KinematicState,
    KinematicTreeSolver,
    invert_rigid_transform,
    matrix_to_column_major_list,
)
from machine_sim.core.manifest_schema import (
    CollisionLevel,
    MachineManifest,
)
from machine_sim.core.virtual_sensors import (
    ProbeSegmentResult,
    ProbeTriggerEvent,
    VirtualSensorEngine,
)

__all__ = [
    "ClearanceMeasurement",
    "CollisionEngine",
    "CollisionEvent",
    "CollisionLevel",
    "CollisionReport",
    "JointLimitError",
    "KinematicState",
    "KinematicTreeSolver",
    "LinkSolid",
    "MachineManifest",
    "ProbeSegmentResult",
    "ProbeTriggerEvent",
    "ProcessIOState",
    "VirtualSensorEngine",
    "build_link_solid",
    "build_workpiece_blank_solid",
    "export_solid_to_glb",
    "invert_rigid_transform",
    "matrix_to_column_major_list",
]
