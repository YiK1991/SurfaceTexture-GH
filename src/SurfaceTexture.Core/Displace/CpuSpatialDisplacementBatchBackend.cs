using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Canonical IEEE-754 FP64 CPU reference backend for chunked spatial displacement evaluation.
/// Consumes the single existing <see cref="SpatialProjectionField"/> and shares
/// <see cref="SpatialProjection.PlaceWithTrig"/> so batch and pointwise math remain identical.
/// </summary>
internal sealed class CpuSpatialDisplacementBatchBackend : ISpatialDisplacementBatchBackend
{
    internal const string ReferenceBackendId = "cpu-fp64-reference";

    // Per-element scratch footprint: SpatialGroupSampleInput (48 B) + double (8 B) + status byte (1 B).
    internal const long ScratchBytesPerElement = 57L;

    internal static CpuSpatialDisplacementBatchBackend Instance { get; } = new();

    private CpuSpatialDisplacementBatchBackend()
    {
    }

    public string BackendId => ReferenceBackendId;

    public long EstimateScratchBytes(int chunkSize, int textureWidth, int textureHeight)
    {
        if (textureWidth <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(textureWidth), textureWidth, "Texture width must be positive.");
        }

        if (textureHeight <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(textureHeight), textureHeight, "Texture height must be positive.");
        }

        int boundedChunk = SpatialDisplacementBatchOptions.ClampChunkSize(chunkSize);
        return boundedChunk * ScratchBytesPerElement;
    }

    public void EvaluateChunk(
        SpatialProjectionPlacement placement,
        SpatialProjectionField spatialField,
        TextureNeutral neutral,
        double height,
        ReadOnlySpan<SpatialGroupSampleInput> inputs,
        Span<double> displacements,
        Span<SpatialBatchSampleStatus> statuses)
    {
        ArgumentNullException.ThrowIfNull(spatialField);
        if (displacements.Length < inputs.Length)
        {
            throw new ArgumentException("Displacement output span is shorter than input span.", nameof(displacements));
        }

        if (statuses.Length < inputs.Length)
        {
            throw new ArgumentException("Status output span is shorter than input span.", nameof(statuses));
        }

        if (inputs.IsEmpty)
        {
            return;
        }

        bool validParameters =
            (neutral == TextureNeutral.Black || neutral == TextureNeutral.MidGray) &&
            double.IsFinite(height);
        if (!validParameters)
        {
            for (int index = 0; index < inputs.Length; index++)
            {
                displacements[index] = 0.0;
                statuses[index] = SpatialBatchSampleStatus.SamplingRejected;
            }

            return;
        }

        // Precompute rotation trig once per chunk; PlaceWithTrig uses the exact same FP64 operations as Place.
        double cosRotation = Math.Cos(placement.RotationRadians);
        double sinRotation = Math.Sin(placement.RotationRadians);
        EvaluateRange(placement, spatialField, neutral, height, cosRotation, sinRotation, inputs, displacements, statuses);
    }

    internal static void EvaluateRange(
        SpatialProjectionPlacement placement,
        SpatialProjectionField spatialField,
        TextureNeutral neutral,
        double height,
        double cosRotation,
        double sinRotation,
        SpatialGroupSampleInput[] inputs,
        double[] displacements,
        SpatialBatchSampleStatus[] statuses,
        int startIndex,
        int endExclusive)
    {
        int length = endExclusive - startIndex;
        if (length <= 0)
        {
            return;
        }

        EvaluateRange(
            placement,
            spatialField,
            neutral,
            height,
            cosRotation,
            sinRotation,
            inputs.AsSpan(startIndex, length),
            displacements.AsSpan(startIndex, length),
            statuses.AsSpan(startIndex, length));
    }

    internal static void EvaluateRange(
        SpatialProjectionPlacement placement,
        SpatialProjectionField spatialField,
        TextureNeutral neutral,
        double height,
        double cosRotation,
        double sinRotation,
        ReadOnlySpan<SpatialGroupSampleInput> inputs,
        Span<double> displacements,
        Span<SpatialBatchSampleStatus> statuses)
    {
        for (int index = 0; index < inputs.Length; index++)
        {
            SpatialGroupSampleInput input = inputs[index];
            if (!TryNormalizeNormal(input.Nx, input.Ny, input.Nz, out double unitNx, out double unitNy, out double unitNz))
            {
                displacements[index] = 0.0;
                statuses[index] = SpatialBatchSampleStatus.InvalidNormal;
                continue;
            }

            if (!TryProjectWithTrig(
                    placement,
                    cosRotation,
                    sinRotation,
                    input.X,
                    input.Y,
                    input.Z,
                    unitNx,
                    unitNy,
                    unitNz,
                    out SpatialProjectionCoordinates coordinates))
            {
                displacements[index] = 0.0;
                statuses[index] = SpatialBatchSampleStatus.ProjectionRejected;
                continue;
            }

            if (!spatialField.TryDisplacement(coordinates, neutral, height, out double delta))
            {
                displacements[index] = 0.0;
                statuses[index] = SpatialBatchSampleStatus.SamplingRejected;
                continue;
            }

            if (!double.IsFinite(delta))
            {
                displacements[index] = 0.0;
                statuses[index] = SpatialBatchSampleStatus.NonFiniteDisplacement;
                continue;
            }

            displacements[index] = delta;
            statuses[index] = SpatialBatchSampleStatus.Ok;
        }
    }

    private static bool TryNormalizeNormal(
        double nx,
        double ny,
        double nz,
        out double unitNx,
        out double unitNy,
        out double unitNz)
    {
        unitNx = 0.0;
        unitNy = 0.0;
        unitNz = 0.0;
        if (!SpatialProjection.AllFinite(nx, ny, nz))
        {
            return false;
        }

        double lengthSquared = (nx * nx) + (ny * ny) + (nz * nz);
        double length = Math.Sqrt(lengthSquared);
        if (!double.IsFinite(length) || length <= 0.0)
        {
            return false;
        }

        unitNx = nx / length;
        unitNy = ny / length;
        unitNz = nz / length;
        return SpatialProjection.AllFinite(unitNx, unitNy, unitNz);
    }

    private static bool TryProjectWithTrig(
        SpatialProjectionPlacement placement,
        double cosRotation,
        double sinRotation,
        double px,
        double py,
        double pz,
        double nx,
        double ny,
        double nz,
        out SpatialProjectionCoordinates coordinates)
    {
        coordinates = default;
        if (!SpatialProjection.AllFinite(px, py, pz) || !SpatialProjection.AllFinite(nx, ny, nz))
        {
            return false;
        }

        double dx = px - placement.OriginX;
        double dy = py - placement.OriginY;
        double dz = pz - placement.OriginZ;
        double x = SpatialProjection.Dot(dx, dy, dz, placement.XAxisX, placement.XAxisY, placement.XAxisZ);
        double y = SpatialProjection.Dot(dx, dy, dz, placement.YAxisX, placement.YAxisY, placement.YAxisZ);
        double z = SpatialProjection.Dot(dx, dy, dz, placement.ZAxisX, placement.ZAxisY, placement.ZAxisZ);
        if (!SpatialProjection.AllFinite(x, y, z) ||
            !SpatialProjection.TryWorldToLocalNormal(placement, nx, ny, nz, out double localNx, out double localNy, out double localNz))
        {
            return false;
        }

        double x2 = localNx * localNx;
        double y2 = localNy * localNy;
        double z2 = localNz * localNz;
        double x4 = x2 * x2;
        double y4 = y2 * y2;
        double z4 = z2 * z2;
        double sum = x4 + y4 + z4;
        if (!(sum > 0.0) || !double.IsFinite(sum))
        {
            return false;
        }

        var xy = SpatialProjection.PlaceWithTrig(placement, cosRotation, sinRotation, localNz >= 0.0 ? x : -x, y);
        var xz = SpatialProjection.PlaceWithTrig(placement, cosRotation, sinRotation, localNy >= 0.0 ? -x : x, z);
        var yz = SpatialProjection.PlaceWithTrig(placement, cosRotation, sinRotation, localNx >= 0.0 ? y : -y, z);
        if (!SpatialProjection.AllFinite(xy.U, xy.V, xz.U) || !SpatialProjection.AllFinite(xz.V, yz.U, yz.V))
        {
            return false;
        }

        coordinates = new SpatialProjectionCoordinates(
            xy.U,
            xy.V,
            xz.U,
            xz.V,
            yz.U,
            yz.V,
            x4 / sum,
            y4 / sum,
            z4 / sum);
        return true;
    }
}
