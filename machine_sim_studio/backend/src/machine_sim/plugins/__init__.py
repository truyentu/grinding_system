"""Process plugins package for MachineSim Studio (M3+)."""

from typing import Any

from machine_sim.plugins.base_plugin import (
    WORKPIECE_MESH_FRAME_TYPE,
    WORKPIECE_MESH_HEADER_BYTES,
    IProcessPlugin,
    MeshData,
    ProcessStepOutput,
    decode_workpiece_mesh_binary,
    encode_workpiece_mesh_binary,
    manifold_to_mesh_data,
)

__all__ = [
    "GrindingSubtractivePlugin",
    "IProcessPlugin",
    "MeshData",
    "ProcessStepOutput",
    "WORKPIECE_MESH_FRAME_TYPE",
    "WORKPIECE_MESH_HEADER_BYTES",
    "decode_workpiece_mesh_binary",
    "encode_workpiece_mesh_binary",
    "manifold_to_mesh_data",
]


def __getattr__(name: str) -> Any:
    if name == "GrindingSubtractivePlugin":
        from machine_sim.plugins.grinding_subtractive import GrindingSubtractivePlugin

        return GrindingSubtractivePlugin
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
