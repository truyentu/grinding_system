"""Process plugin base protocol and locked v1.1 binary workpiece mesh codec (M3).

Implements `M3-GRINDING-SUBTRACTIVE-METROLOGY-PLAN.md` §2.A & Task M3.1:
- 12-byte 4-byte-aligned little-endian header (`<B3xII`):
  - byte 0: 0x01 (`WORKPIECE_MESH_FRAME_TYPE`)
  - bytes 1..3: 0x00, 0x00, 0x00
  - bytes 4..7: uint32 LE `vertexCount`
  - bytes 8..11: uint32 LE `indexCount`
- Float32Array LE interleaved `[px, py, pz, nx, ny, nz]` (`vertexCount * 24` bytes)
- Uint32Array LE triangle indices (`indexCount * 4` bytes)
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Any, Dict, Mapping, Optional, Protocol, runtime_checkable

import manifold3d as m3d
import numpy as np

WORKPIECE_MESH_FRAME_TYPE: int = 0x01
WORKPIECE_MESH_HEADER_STRUCT = struct.Struct("<B3xII")
WORKPIECE_MESH_HEADER_BYTES: int = WORKPIECE_MESH_HEADER_STRUCT.size  # 12 bytes
VERTEX_STRIDE_BYTES: int = 24  # 6 x float32: px, py, pz, nx, ny, nz
INDEX_STRIDE_BYTES: int = 4  # 1 x uint32


@dataclass
class MeshData:
    """Flat-shaded triangle mesh payload in Workpiece Local Frame (`mm`)."""

    vertices: np.ndarray
    normals: np.ndarray
    indices: np.ndarray
    version: int = 0


@dataclass
class ProcessStepOutput:
    """Result returned by a single `IProcessPlugin.step_process(...)` call."""

    modified: bool
    removed_volume_mm3: float
    remaining_volume_mm3: float
    mesh_version: int
    mesh_data: Optional[MeshData] = None
    metrics: Dict[str, Any] = field(default_factory=dict)


@runtime_checkable
class IProcessPlugin(Protocol):
    """Protocol implemented by material-removal / deformation process plugins."""

    def initialize_workpiece(self, stock_params: Mapping[str, Any]) -> None:
        """Initialize or re-initialize the workpiece blank in Workpiece Local Frame."""
        ...

    def step_process(
        self,
        t_work_tool_prev: np.ndarray,
        t_work_tool_curr: np.ndarray,
        process_io: Mapping[str, Any],
    ) -> ProcessStepOutput:
        """Advance the process between two Workpiece-to-Tool rigid transforms (`^Work T_Tool`)."""
        ...

    def inspect_result(self, query: Mapping[str, Any]) -> Dict[str, Any]:
        """Run geometric metrology / inspection against the current processed workpiece."""
        ...


def manifold_to_mesh_data(manifold: m3d.Manifold, version: int = 0) -> MeshData:
    """Extract unshared per-triangle flat-shaded `[px,py,pz]` & `[nx,ny,nz]` from a Manifold.

    Unshared per-triangle vertices preserve razor-sharp ground clearance facet creases
    during Three.js PBR shading without normal smoothing bleed across cutting edges.
    """
    if manifold.is_empty():
        return MeshData(
            vertices=np.zeros((0, 3), dtype=np.float32),
            normals=np.zeros((0, 3), dtype=np.float32),
            indices=np.zeros((0,), dtype=np.uint32),
            version=int(version),
        )

    mesh64 = manifold.to_mesh64()
    verts_raw = np.asarray(mesh64.vert_properties[:, :3], dtype=np.float64)
    tris = np.asarray(mesh64.tri_verts, dtype=np.int64)
    if tris.size == 0 or verts_raw.size == 0:
        return MeshData(
            vertices=np.zeros((0, 3), dtype=np.float32),
            normals=np.zeros((0, 3), dtype=np.float32),
            indices=np.zeros((0,), dtype=np.uint32),
            version=int(version),
        )

    tri_pts = verts_raw[tris]  # (T, 3, 3)
    cross = np.cross(tri_pts[:, 1, :] - tri_pts[:, 0, :], tri_pts[:, 2, :] - tri_pts[:, 0, :])
    lengths = np.linalg.norm(cross, axis=1)
    valid = lengths > 1e-12
    if not np.any(valid):
        return MeshData(
            vertices=np.zeros((0, 3), dtype=np.float32),
            normals=np.zeros((0, 3), dtype=np.float32),
            indices=np.zeros((0,), dtype=np.uint32),
            version=int(version),
        )

    tri_pts = tri_pts[valid]
    face_normals = cross[valid] / lengths[valid, None]

    vertices = np.ascontiguousarray(tri_pts.reshape(-1, 3), dtype=np.float32)
    normals = np.ascontiguousarray(np.repeat(face_normals, 3, axis=0), dtype=np.float32)
    indices = np.arange(vertices.shape[0], dtype=np.uint32)
    return MeshData(
        vertices=vertices,
        normals=normals,
        indices=indices,
        version=int(version),
    )


def encode_workpiece_mesh_binary(mesh: MeshData) -> bytes:
    """Serialize `MeshData` into the locked 12-byte `<B3xII` binary WebSocket frame."""
    verts = np.ascontiguousarray(mesh.vertices, dtype="<f4")
    norms = np.ascontiguousarray(mesh.normals, dtype="<f4")
    idxs = np.ascontiguousarray(mesh.indices, dtype="<u4").reshape(-1)

    if verts.ndim != 2 or verts.shape[1] != 3:
        raise ValueError(f"Expected vertices shape (V, 3), got {verts.shape}")
    if norms.shape != verts.shape:
        raise ValueError(
            f"Expected normals shape {verts.shape} matching vertices, got {norms.shape}"
        )
    if idxs.size % 3 != 0:
        raise ValueError(f"indexCount ({idxs.size}) must be a multiple of 3")

    vertex_count = int(verts.shape[0])
    index_count = int(idxs.size)
    if index_count > 0 and (vertex_count == 0 or int(idxs.max()) >= vertex_count):
        raise ValueError(
            f"Triangle index {int(idxs.max())} out of bounds for vertexCount={vertex_count}"
        )

    header = WORKPIECE_MESH_HEADER_STRUCT.pack(
        WORKPIECE_MESH_FRAME_TYPE,
        vertex_count,
        index_count,
    )
    if vertex_count == 0 and index_count == 0:
        return header

    interleaved = np.empty((vertex_count, 6), dtype="<f4")
    interleaved[:, 0:3] = verts
    interleaved[:, 3:6] = norms
    return header + interleaved.tobytes() + idxs.tobytes()


def decode_workpiece_mesh_binary(payload: bytes, *, version: int = 0) -> MeshData:
    """Decode and strictly validate a binary `0x01` workpiece mesh frame."""
    buf = memoryview(payload)
    if len(buf) < WORKPIECE_MESH_HEADER_BYTES:
        raise ValueError(
            f"Binary mesh frame too short: {len(buf)} < {WORKPIECE_MESH_HEADER_BYTES} bytes"
        )

    frame_type, vertex_count, index_count = WORKPIECE_MESH_HEADER_STRUCT.unpack_from(buf, 0)
    if frame_type != WORKPIECE_MESH_FRAME_TYPE:
        raise ValueError(
            f"Unexpected binary frame magic 0x{frame_type:02x}; expected 0x{WORKPIECE_MESH_FRAME_TYPE:02x}"
        )
    if bytes(buf[1:4]) != b"\x00\x00\x00":
        raise ValueError("Invalid non-zero alignment padding bytes in 12-byte mesh header")
    if index_count % 3 != 0:
        raise ValueError(f"indexCount ({index_count}) must be a multiple of 3")

    expected_bytes = (
        WORKPIECE_MESH_HEADER_BYTES
        + vertex_count * VERTEX_STRIDE_BYTES
        + index_count * INDEX_STRIDE_BYTES
    )
    if len(buf) != expected_bytes:
        raise ValueError(
            f"Binary mesh payload length mismatch: got {len(buf)} bytes, "
            f"expected {expected_bytes} (V={vertex_count}, I={index_count})"
        )

    if vertex_count == 0:
        if index_count > 0:
            raise ValueError("Non-zero indexCount with zero vertexCount")
        return MeshData(
            vertices=np.zeros((0, 3), dtype=np.float32),
            normals=np.zeros((0, 3), dtype=np.float32),
            indices=np.zeros((0,), dtype=np.uint32),
            version=int(version),
        )

    vert_end = WORKPIECE_MESH_HEADER_BYTES + vertex_count * VERTEX_STRIDE_BYTES
    interleaved = np.frombuffer(buf[WORKPIECE_MESH_HEADER_BYTES:vert_end], dtype="<f4").reshape(
        vertex_count, 6
    )
    vertices = np.ascontiguousarray(interleaved[:, 0:3], dtype=np.float32)
    normals = np.ascontiguousarray(interleaved[:, 3:6], dtype=np.float32)
    indices = np.ascontiguousarray(np.frombuffer(buf[vert_end:], dtype="<u4"), dtype=np.uint32)

    if index_count > 0 and int(indices.max()) >= vertex_count:
        raise ValueError(
            f"Decoded triangle index {int(indices.max())} out of bounds for vertexCount={vertex_count}"
        )

    return MeshData(
        vertices=vertices,
        normals=normals,
        indices=indices,
        version=int(version),
    )
