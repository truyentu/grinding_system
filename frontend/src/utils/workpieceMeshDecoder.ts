/**
 * Pure binary decoder for Milestone M3 incremental workpiece mesh stream (0x01).
 *
 * Wire layout (`wire-protocol.v1.1.md` §3 / M3-GRINDING-SUBTRACTIVE-METROLOGY-PLAN.md §2.A):
 * - 12-byte 4-byte-aligned little-endian header (`<B3xII`):
 *   - Byte 0:      uint8  = 0x01 (WORKPIECE_MESH_DELTA)
 *   - Bytes 1..3:  padding (0x00, 0x00, 0x00)
 *   - Bytes 4..7:  uint32 (LE) vertexCount (V >= 0)
 *   - Bytes 8..11: uint32 (LE) indexCount  (I >= 0, multiple of 3)
 * - Vertex payload (`V * 24` bytes at offset 12):
 *   - Float32Array (LE) interleaved `[px, py, pz, nx, ny, nz]` in Workpiece Local Frame (mm)
 * - Index payload (`I * 4` bytes at offset `12 + V * 24`):
 *   - Uint32Array (LE) triangle indices `< V`
 * - Exact total byte length = `12 + V * 24 + I * 4`
 */

import { WORKPIECE_MESH_DELTA_MAGIC } from "../types/sim.ts";
import type { DecodedWorkpieceMesh } from "../types/sim.ts";

export const WORKPIECE_MESH_HEADER_BYTES = 12 as const;
export const WORKPIECE_MESH_VERTEX_STRIDE_FLOATS = 6 as const;
export const WORKPIECE_MESH_VERTEX_STRIDE_BYTES = 24 as const;
export const WORKPIECE_MESH_INDEX_BYTES = 4 as const;

const HOST_IS_LITTLE_ENDIAN: boolean =
  new Uint8Array(new Uint32Array([0x01020304]).buffer)[0] === 0x04;

export function decodeWorkpieceMeshBinary(
  input: ArrayBuffer | ArrayBufferView,
): DecodedWorkpieceMesh {
  let rawBuffer: ArrayBufferLike;
  let baseByteOffset: number;
  let byteLength: number;

  if (input instanceof ArrayBuffer) {
    rawBuffer = input;
    baseByteOffset = 0;
    byteLength = input.byteLength;
  } else if (ArrayBuffer.isView(input)) {
    rawBuffer = input.buffer;
    baseByteOffset = input.byteOffset;
    byteLength = input.byteLength;
  } else {
    throw new TypeError("Expected ArrayBuffer or ArrayBufferView for workpiece mesh frame");
  }

  if (byteLength < WORKPIECE_MESH_HEADER_BYTES) {
    throw new Error(
      `Workpiece mesh frame too short for ${WORKPIECE_MESH_HEADER_BYTES}-byte header (got ${byteLength} bytes)`,
    );
  }

  const view = new DataView(rawBuffer, baseByteOffset, byteLength);
  const magic = view.getUint8(0);
  if (magic !== WORKPIECE_MESH_DELTA_MAGIC) {
    throw new Error(
      `Invalid workpiece mesh frame type magic 0x${magic.toString(16).padStart(2, "0")} (expected 0x01)`,
    );
  }

  const vertexCount = view.getUint32(4, true);
  const indexCount = view.getUint32(8, true);

  if (indexCount % 3 !== 0) {
    throw new Error(
      `Invalid workpiece mesh indexCount ${indexCount}: must be a multiple of 3`,
    );
  }

  const vertexBytes = vertexCount * WORKPIECE_MESH_VERTEX_STRIDE_BYTES;
  const indexBytes = indexCount * WORKPIECE_MESH_INDEX_BYTES;
  const expectedByteLength = WORKPIECE_MESH_HEADER_BYTES + vertexBytes + indexBytes;

  if (byteLength !== expectedByteLength) {
    throw new Error(
      `Workpiece mesh byte length mismatch: expected ${expectedByteLength} bytes (V=${vertexCount}, I=${indexCount}), got ${byteLength}`,
    );
  }

  if (vertexCount === 0 && indexCount === 0) {
    return {
      frameType: WORKPIECE_MESH_DELTA_MAGIC,
      vertexCount: 0,
      indexCount: 0,
      positions: new Float32Array(0),
      normals: new Float32Array(0),
      indices: new Uint32Array(0),
    };
  }

  if (vertexCount === 0 && indexCount > 0) {
    throw new Error(
      `Triangle index out of range: indexCount=${indexCount} with vertexCount=0`,
    );
  }

  const positions = new Float32Array(vertexCount * 3);
  const normals = new Float32Array(vertexCount * 3);
  const indices = new Uint32Array(indexCount);

  const vertexBaseOffset = baseByteOffset + WORKPIECE_MESH_HEADER_BYTES;
  const indexBaseOffset = vertexBaseOffset + vertexBytes;
  const canUseFastTypedViews =
    HOST_IS_LITTLE_ENDIAN &&
    vertexBaseOffset % 4 === 0 &&
    indexBaseOffset % 4 === 0;

  if (canUseFastTypedViews) {
    const interleaved = new Float32Array(
      rawBuffer,
      vertexBaseOffset,
      vertexCount * WORKPIECE_MESH_VERTEX_STRIDE_FLOATS,
    );
    for (let i = 0; i < vertexCount; i++) {
      const src = i * WORKPIECE_MESH_VERTEX_STRIDE_FLOATS;
      const dst = i * 3;
      const px = interleaved[src];
      const py = interleaved[src + 1];
      const pz = interleaved[src + 2];
      const nx = interleaved[src + 3];
      const ny = interleaved[src + 4];
      const nz = interleaved[src + 5];
      if (
        !(
          Number.isFinite(px) &&
          Number.isFinite(py) &&
          Number.isFinite(pz) &&
          Number.isFinite(nx) &&
          Number.isFinite(ny) &&
          Number.isFinite(nz)
        )
      ) {
        throw new Error(`Non-finite float detected in workpiece mesh vertex ${i}`);
      }
      positions[dst] = px;
      positions[dst + 1] = py;
      positions[dst + 2] = pz;
      normals[dst] = nx;
      normals[dst + 1] = ny;
      normals[dst + 2] = nz;
    }

    const srcIndices = new Uint32Array(rawBuffer, indexBaseOffset, indexCount);
    for (let k = 0; k < indexCount; k++) {
      const idx = srcIndices[k];
      if (idx >= vertexCount) {
        throw new Error(
          `Triangle index out of range at position ${k}: ${idx} >= vertexCount (${vertexCount})`,
        );
      }
      indices[k] = idx;
    }
  } else {
    let offset = WORKPIECE_MESH_HEADER_BYTES;
    for (let i = 0; i < vertexCount; i++) {
      const dst = i * 3;
      const px = view.getFloat32(offset, true);
      const py = view.getFloat32(offset + 4, true);
      const pz = view.getFloat32(offset + 8, true);
      const nx = view.getFloat32(offset + 12, true);
      const ny = view.getFloat32(offset + 16, true);
      const nz = view.getFloat32(offset + 20, true);
      offset += WORKPIECE_MESH_VERTEX_STRIDE_BYTES;

      if (
        !(
          Number.isFinite(px) &&
          Number.isFinite(py) &&
          Number.isFinite(pz) &&
          Number.isFinite(nx) &&
          Number.isFinite(ny) &&
          Number.isFinite(nz)
        )
      ) {
        throw new Error(`Non-finite float detected in workpiece mesh vertex ${i}`);
      }
      positions[dst] = px;
      positions[dst + 1] = py;
      positions[dst + 2] = pz;
      normals[dst] = nx;
      normals[dst + 1] = ny;
      normals[dst + 2] = nz;
    }

    for (let k = 0; k < indexCount; k++) {
      const idx = view.getUint32(offset, true);
      offset += WORKPIECE_MESH_INDEX_BYTES;
      if (idx >= vertexCount) {
        throw new Error(
          `Triangle index out of range at position ${k}: ${idx} >= vertexCount (${vertexCount})`,
        );
      }
      indices[k] = idx;
    }
  }

  return {
    frameType: WORKPIECE_MESH_DELTA_MAGIC,
    vertexCount,
    indexCount,
    positions,
    normals,
    indices,
  };
}
