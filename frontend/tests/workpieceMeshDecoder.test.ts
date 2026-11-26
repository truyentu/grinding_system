import assert from "node:assert/strict";
import test from "node:test";

import { WORKPIECE_MESH_DELTA_MAGIC } from "../src/types/sim.ts";
import {
  decodeWorkpieceMeshBinary,
  WORKPIECE_MESH_HEADER_BYTES,
  WORKPIECE_MESH_VERTEX_STRIDE_BYTES,
} from "../src/utils/workpieceMeshDecoder.ts";

/**
 * Independent wire-contract builder matching Python `struct.pack("<B3xII", 0x01, V, I)`
 * followed by interleaved little-endian float32 `[px, py, pz, nx, ny, nz]` and uint32 indices.
 */
function packWorkpieceMeshFrame(options: {
  magic?: number;
  vertices: ReadonlyArray<readonly [number, number, number, number, number, number]>;
  indices: ReadonlyArray<number>;
  vertexCountOverride?: number;
  indexCountOverride?: number;
}): ArrayBuffer {
  const magic = options.magic ?? WORKPIECE_MESH_DELTA_MAGIC;
  const vCount = options.vertexCountOverride ?? options.vertices.length;
  const iCount = options.indexCountOverride ?? options.indices.length;

  const byteLength =
    WORKPIECE_MESH_HEADER_BYTES +
    options.vertices.length * WORKPIECE_MESH_VERTEX_STRIDE_BYTES +
    options.indices.length * 4;
  const buffer = new ArrayBuffer(byteLength);
  const view = new DataView(buffer);

  view.setUint8(0, magic);
  view.setUint8(1, 0);
  view.setUint8(2, 0);
  view.setUint8(3, 0);
  view.setUint32(4, vCount, true);
  view.setUint32(8, iCount, true);

  let offset = WORKPIECE_MESH_HEADER_BYTES;
  for (const v of options.vertices) {
    for (let c = 0; c < 6; c++) {
      view.setFloat32(offset, v[c], true);
      offset += 4;
    }
  }

  for (const idx of options.indices) {
    view.setUint32(offset, idx, true);
    offset += 4;
  }

  return buffer;
}

test("decodeWorkpieceMeshBinary decodes multi-triangle interleaved float32 + uint32 frame", () => {
  // Two triangles forming a chamfered relief facet in Workpiece Local Frame (mm)
  const vertices: Array<readonly [number, number, number, number, number, number]> = [
    [4.5, 0.0, 35.0, 0.0, 0.10452846, 0.9945219],
    [4.5, 1.2, 34.873875, 0.0, 0.10452846, 0.9945219],
    [3.5, 1.2, 34.873875, 0.0, 0.10452846, 0.9945219],
    [3.5, 0.0, 35.0, 0.0, 0.10452846, 0.9945219],
    [4.5, 3.6, 34.094067, 0.0, 0.309017, 0.95105654],
    [3.5, 3.6, 34.094067, 0.0, 0.309017, 0.95105654],
  ];
  const indices = [0, 1, 2, 0, 2, 3, 1, 4, 5, 1, 5, 2];

  const payload = packWorkpieceMeshFrame({ vertices, indices });
  assert.equal(payload.byteLength, 12 + 6 * 24 + 12 * 4);

  const decoded = decodeWorkpieceMeshBinary(payload);
  assert.equal(decoded.frameType, WORKPIECE_MESH_DELTA_MAGIC);
  assert.equal(decoded.vertexCount, 6);
  assert.equal(decoded.indexCount, 12);
  assert.ok(decoded.positions instanceof Float32Array);
  assert.ok(decoded.normals instanceof Float32Array);
  assert.ok(decoded.indices instanceof Uint32Array);
  assert.equal(decoded.positions.length, 18);
  assert.equal(decoded.normals.length, 18);
  assert.equal(decoded.indices.length, 12);

  for (let i = 0; i < vertices.length; i++) {
    const expected = vertices[i];
    for (let axis = 0; axis < 3; axis++) {
      assert.ok(
        Math.abs(decoded.positions[i * 3 + axis] - Math.fround(expected[axis])) < 1e-6,
        `position[${i}][${axis}] mismatch`,
      );
      assert.ok(
        Math.abs(decoded.normals[i * 3 + axis] - Math.fround(expected[axis + 3])) < 1e-6,
        `normal[${i}][${axis}] mismatch`,
      );
    }
  }

  assert.deepEqual(Array.from(decoded.indices), indices);
});

test("decodeWorkpieceMeshBinary accepts empty mesh (0 vertices, 0 indices)", () => {
  const payload = packWorkpieceMeshFrame({ vertices: [], indices: [] });
  assert.equal(payload.byteLength, 12);

  const decoded = decodeWorkpieceMeshBinary(payload);
  assert.equal(decoded.frameType, 0x01);
  assert.equal(decoded.vertexCount, 0);
  assert.equal(decoded.indexCount, 0);
  assert.equal(decoded.positions.length, 0);
  assert.equal(decoded.normals.length, 0);
  assert.equal(decoded.indices.length, 0);
});

test("decodeWorkpieceMeshBinary handles unaligned Uint8Array view slices safely", () => {
  const payload = packWorkpieceMeshFrame({
    vertices: [
      [1.0, 2.0, 3.0, 0.0, 0.0, 1.0],
      [4.0, 5.0, 6.0, 0.0, 0.0, 1.0],
      [7.0, 8.0, 9.0, 0.0, 0.0, 1.0],
    ],
    indices: [0, 1, 2],
  });

  // Place valid frame at byteOffset = 3 (not divisible by 4) inside a padded buffer
  const padded = new Uint8Array(payload.byteLength + 7);
  padded.set(new Uint8Array(payload), 3);
  const unalignedSlice = padded.subarray(3, 3 + payload.byteLength);

  const decoded = decodeWorkpieceMeshBinary(unalignedSlice);
  assert.equal(decoded.vertexCount, 3);
  assert.equal(decoded.indexCount, 3);
  assert.deepEqual(Array.from(decoded.positions), [1, 2, 3, 4, 5, 6, 7, 8, 9]);
  assert.deepEqual(Array.from(decoded.normals), [0, 0, 1, 0, 0, 1, 0, 0, 1]);
  assert.deepEqual(Array.from(decoded.indices), [0, 1, 2]);
});

test("decodeWorkpieceMeshBinary rejects bad magic byte", () => {
  const badMagic00 = packWorkpieceMeshFrame({ magic: 0x00, vertices: [], indices: [] });
  const badMagic02 = packWorkpieceMeshFrame({ magic: 0x02, vertices: [], indices: [] });

  assert.throws(() => decodeWorkpieceMeshBinary(badMagic00), /magic|frame type/i);
  assert.throws(() => decodeWorkpieceMeshBinary(badMagic02), /magic|frame type/i);
});

test("decodeWorkpieceMeshBinary rejects truncated and oversized buffers", () => {
  // Shorter than 12-byte header
  assert.throws(() => decodeWorkpieceMeshBinary(new ArrayBuffer(0)), /header|length|short/i);
  assert.throws(() => decodeWorkpieceMeshBinary(new ArrayBuffer(11)), /header|length|short/i);

  // Header claims 3 verts + 3 indices, but payload truncated by 4 bytes
  const valid = packWorkpieceMeshFrame({
    vertices: [
      [0, 0, 0, 0, 0, 1],
      [1, 0, 0, 0, 0, 1],
      [0, 1, 0, 0, 0, 1],
    ],
    indices: [0, 1, 2],
  });
  const truncated = valid.slice(0, valid.byteLength - 4);
  assert.throws(() => decodeWorkpieceMeshBinary(truncated), /length|byte/i);

  // Extra trailing bytes beyond exact 12 + V*24 + I*4
  const oversized = new Uint8Array(valid.byteLength + 4);
  oversized.set(new Uint8Array(valid), 0);
  assert.throws(() => decodeWorkpieceMeshBinary(oversized.buffer), /length|byte/i);
});

test("decodeWorkpieceMeshBinary rejects indexCount not divisible by 3", () => {
  const badIndexCount = packWorkpieceMeshFrame({
    vertices: [
      [0, 0, 0, 0, 0, 1],
      [1, 0, 0, 0, 0, 1],
      [0, 1, 0, 0, 0, 1],
    ],
    indices: [0, 1],
  });
  assert.throws(() => decodeWorkpieceMeshBinary(badIndexCount), /multiple of 3|indexCount/i);
});

test("decodeWorkpieceMeshBinary rejects out-of-range vertex indices", () => {
  // Index equals vertexCount (3 >= 3)
  const indexEqualV = packWorkpieceMeshFrame({
    vertices: [
      [0, 0, 0, 0, 0, 1],
      [1, 0, 0, 0, 0, 1],
      [0, 1, 0, 0, 0, 1],
    ],
    indices: [0, 1, 3],
  });
  assert.throws(() => decodeWorkpieceMeshBinary(indexEqualV), /out of range|index/i);

  // Huge uint32 index
  const hugeIndex = packWorkpieceMeshFrame({
    vertices: [
      [0, 0, 0, 0, 0, 1],
      [1, 0, 0, 0, 0, 1],
      [0, 1, 0, 0, 0, 1],
    ],
    indices: [0, 1, 0xffffffff],
  });
  assert.throws(() => decodeWorkpieceMeshBinary(hugeIndex), /out of range|index/i);

  // Zero vertices with non-zero triangle indices
  const zeroVertsWithTris = packWorkpieceMeshFrame({
    vertices: [],
    indices: [0, 0, 0],
  });
  assert.throws(() => decodeWorkpieceMeshBinary(zeroVertsWithTris), /out of range|index/i);
});

test("decodeWorkpieceMeshBinary rejects non-finite vertex position or normal floats", () => {
  const nanPos = packWorkpieceMeshFrame({
    vertices: [
      [Number.NaN, 0, 0, 0, 0, 1],
      [1, 0, 0, 0, 0, 1],
      [0, 1, 0, 0, 0, 1],
    ],
    indices: [0, 1, 2],
  });
  assert.throws(() => decodeWorkpieceMeshBinary(nanPos), /non-finite|finite/i);

  const infNormal = packWorkpieceMeshFrame({
    vertices: [
      [0, 0, 0, 0, 0, Number.POSITIVE_INFINITY],
      [1, 0, 0, 0, 0, 1],
      [0, 1, 0, 0, 0, 1],
    ],
    indices: [0, 1, 2],
  });
  assert.throws(() => decodeWorkpieceMeshBinary(infNormal), /non-finite|finite/i);
});
