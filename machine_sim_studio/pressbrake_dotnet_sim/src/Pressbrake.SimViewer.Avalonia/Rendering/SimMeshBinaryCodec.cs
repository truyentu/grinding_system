using System.Buffers.Binary;

namespace Pressbrake.Hmi.Avalonia.Rendering;

/// <summary>
/// Decoded 3D triangle mesh matching the MachineSim Studio 12-byte &lt;B3xII binary contract:
/// interleaved float32[V*6] (px,py,pz,nx,ny,nz) + uint32[I] triangle indices.
/// </summary>
public sealed record DecodedBinaryMesh(
    float[] InterleavedPosNorm,
    uint[] Indices,
    int VertexCount,
    int IndexCount,
    long EstimatedGpuBytes);

public readonly record struct MeshDecodeResult(
    bool Ok,
    DecodedBinaryMesh? Mesh,
    string? ErrorCode);

/// <summary>
/// Zero-dependency, fail-closed little-endian decoder for 12-byte &lt;B3xII binary mesh frames
/// (GET /api/pressbrake/machines/{id}/links/{link_id}/mesh.bin and WS /ws/sim 0x01 frames).
/// </summary>
public static class SimMeshBinaryCodec
{
    public const byte FrameTypeMesh = 0x01;
    public const int HeaderBytes = 12;
    public const int FloatsPerVertex = 6;
    public const int BytesPerVertex = FloatsPerVertex * sizeof(float);
    public const int MaxVerticesHardCap = 2_000_000;
    public const int MaxIndicesHardCap = 6_000_000;

    public static MeshDecodeResult TryDecode(
        ReadOnlySpan<byte> payload,
        long maxGpuBytes = GpuResourceBudget.MaxGpuResourceSizeBytes)
    {
        if (maxGpuBytes <= 0)
            return Fail("GPU_MEMORY_BUDGET_EXCEEDED");
        if (payload.Length < HeaderBytes)
            return Fail("MESH_HEADER_TOO_SHORT");
        if (payload[0] != FrameTypeMesh)
            return Fail("MESH_BAD_FRAME_TYPE");
        if (payload[1] != 0 || payload[2] != 0 || payload[3] != 0)
            return Fail("MESH_NONZERO_PAD");

        uint vCount = BinaryPrimitives.ReadUInt32LittleEndian(payload.Slice(4, 4));
        uint iCount = BinaryPrimitives.ReadUInt32LittleEndian(payload.Slice(8, 4));
        if (vCount > MaxVerticesHardCap || iCount > MaxIndicesHardCap)
            return Fail("MESH_COUNT_LIMIT_EXCEEDED");
        if (iCount % 3u != 0u)
            return Fail("MESH_INDICES_NOT_TRIANGLES");
        if (vCount == 0u && iCount > 0u)
            return Fail("MESH_INDEX_OUT_OF_RANGE");

        long vertexBytes, indexBytes, gpuBytes, expectedBytes;
        try
        {
            vertexBytes = checked((long)vCount * BytesPerVertex);
            indexBytes = checked((long)iCount * sizeof(uint));
            gpuBytes = checked(vertexBytes + indexBytes);
            expectedBytes = checked(HeaderBytes + gpuBytes);
        }
        catch (OverflowException)
        {
            return Fail("MESH_SIZE_OVERFLOW");
        }

        if (gpuBytes > maxGpuBytes)
            return Fail("GPU_MEMORY_BUDGET_EXCEEDED");
        if (payload.Length != expectedBytes)
            return Fail("MESH_LENGTH_MISMATCH");

        int floatCount = (int)vCount * FloatsPerVertex;
        var verts = new float[floatCount];
        int cursor = HeaderBytes;
        for (int i = 0; i < floatCount; i++)
        {
            float val = BinaryPrimitives.ReadSingleLittleEndian(payload.Slice(cursor, 4));
            if (!float.IsFinite(val))
                return Fail("MESH_NON_FINITE_VERTEX");
            verts[i] = val;
            cursor += 4;
        }

        var indices = new uint[iCount];
        for (int i = 0; i < (int)iCount; i++)
        {
            uint idx = BinaryPrimitives.ReadUInt32LittleEndian(payload.Slice(cursor, 4));
            if (idx >= vCount)
                return Fail("MESH_INDEX_OUT_OF_RANGE");
            indices[i] = idx;
            cursor += 4;
        }

        var mesh = new DecodedBinaryMesh(verts, indices, (int)vCount, (int)iCount, gpuBytes);
        return new(true, mesh, null);
    }

    public static byte[] Encode(ReadOnlySpan<float> interleavedPosNorm, ReadOnlySpan<uint> indices)
    {
        if (interleavedPosNorm.Length % FloatsPerVertex != 0)
            throw new ArgumentException("Vertex float length must be a multiple of 6.", nameof(interleavedPosNorm));
        if (indices.Length % 3 != 0)
            throw new ArgumentException("Index count must be a multiple of 3.", nameof(indices));

        int vCount = interleavedPosNorm.Length / FloatsPerVertex;
        int iCount = indices.Length;
        int totalBytes = checked(HeaderBytes + vCount * BytesPerVertex + iCount * sizeof(uint));
        var buf = new byte[totalBytes];
        buf[0] = FrameTypeMesh;
        BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(4, 4), (uint)vCount);
        BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(8, 4), (uint)iCount);

        int cursor = HeaderBytes;
        for (int i = 0; i < interleavedPosNorm.Length; i++)
        {
            BinaryPrimitives.WriteSingleLittleEndian(buf.AsSpan(cursor, 4), interleavedPosNorm[i]);
            cursor += 4;
        }
        for (int i = 0; i < indices.Length; i++)
        {
            BinaryPrimitives.WriteUInt32LittleEndian(buf.AsSpan(cursor, 4), indices[i]);
            cursor += 4;
        }
        return buf;
    }

    private static MeshDecodeResult Fail(string code) => new(false, null, code);
}
