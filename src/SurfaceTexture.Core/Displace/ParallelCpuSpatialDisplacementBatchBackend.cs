using System;
using System.Buffers;
using System.Threading.Tasks;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Multi-threaded IEEE-754 FP64 CPU backend for chunked spatial displacement evaluation.
/// Shares <see cref="CpuSpatialDisplacementBatchBackend.EvaluateRange(SpatialProjectionPlacement, SpatialProjectionField, TextureNeutral, double, double, double, SpatialGroupSampleInput[], double[], SpatialBatchSampleStatus[], int, int)"/>
/// across cache-line aligned, non-overlapping partitions with zero shared mutable state so results remain
/// bit-identical to <see cref="CpuSpatialDisplacementBatchBackend.Instance"/>.
/// </summary>
internal sealed class ParallelCpuSpatialDisplacementBatchBackend : ISpatialDisplacementBatchBackend
{
    internal const string ParallelBackendId = "cpu-fp64-parallel";
    internal const int DefaultParallelThreshold = 2048;
    internal const int MinItemsPerPartition = 512;
    internal const int CacheLinePartitionAlignment = 64;

    internal static int DefaultMaxDegreeOfParallelism => Math.Clamp(Environment.ProcessorCount - 1, 1, 16);

    internal static ParallelCpuSpatialDisplacementBatchBackend Instance { get; } = new();

    internal ParallelCpuSpatialDisplacementBatchBackend(
        int maxDegreeOfParallelism = -1,
        int parallelThreshold = DefaultParallelThreshold)
    {
        MaxDegreeOfParallelism = maxDegreeOfParallelism <= 0
            ? DefaultMaxDegreeOfParallelism
            : Math.Clamp(maxDegreeOfParallelism, 1, 64);
        ParallelThreshold = Math.Max(MinItemsPerPartition, parallelThreshold);
    }

    public string BackendId => ParallelBackendId;

    internal int MaxDegreeOfParallelism { get; }

    internal int ParallelThreshold { get; }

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
        if (boundedChunk < ParallelThreshold || MaxDegreeOfParallelism <= 1)
        {
            return CpuSpatialDisplacementBatchBackend.Instance.EstimateScratchBytes(chunkSize, textureWidth, textureHeight);
        }

        long pooledCapacity = RoundUpToPowerOf2(boundedChunk);
        return checked(pooledCapacity * CpuSpatialDisplacementBatchBackend.ScratchBytesPerElement);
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

        int itemCount = inputs.Length;
        if (itemCount < ParallelThreshold || MaxDegreeOfParallelism <= 1)
        {
            CpuSpatialDisplacementBatchBackend.Instance.EvaluateChunk(
                placement, spatialField, neutral, height, inputs, displacements, statuses);
            return;
        }

        bool validParameters =
            (neutral == TextureNeutral.Black || neutral == TextureNeutral.MidGray) &&
            double.IsFinite(height);
        if (!validParameters)
        {
            displacements.Slice(0, itemCount).Clear();
            statuses.Slice(0, itemCount).Fill(SpatialBatchSampleStatus.SamplingRejected);
            return;
        }

        double cosRotation = Math.Cos(placement.RotationRadians);
        double sinRotation = Math.Sin(placement.RotationRadians);

        int maxPartitions = Math.Min(MaxDegreeOfParallelism, Math.Max(1, itemCount / MinItemsPerPartition));
        if (maxPartitions <= 1)
        {
            CpuSpatialDisplacementBatchBackend.EvaluateRange(
                placement, spatialField, neutral, height, cosRotation, sinRotation, inputs, displacements, statuses);
            return;
        }

        int rawPerPartition = (itemCount + maxPartitions - 1) / maxPartitions;
        int alignedStride = ((rawPerPartition + CacheLinePartitionAlignment - 1) / CacheLinePartitionAlignment) * CacheLinePartitionAlignment;
        int partitionCount = (itemCount + alignedStride - 1) / alignedStride;

        SpatialGroupSampleInput[] pooledInputs = ArrayPool<SpatialGroupSampleInput>.Shared.Rent(itemCount);
        double[] pooledDisplacements = ArrayPool<double>.Shared.Rent(itemCount);
        SpatialBatchSampleStatus[] pooledStatuses = ArrayPool<SpatialBatchSampleStatus>.Shared.Rent(itemCount);
        try
        {
            inputs.CopyTo(pooledInputs.AsSpan(0, itemCount));

            var parallelOptions = new ParallelOptions { MaxDegreeOfParallelism = MaxDegreeOfParallelism };
            Parallel.For(0, partitionCount, parallelOptions, partitionIndex =>
            {
                int start = partitionIndex * alignedStride;
                int end = Math.Min(itemCount, start + alignedStride);
                if (start < end)
                {
                    CpuSpatialDisplacementBatchBackend.EvaluateRange(
                        placement,
                        spatialField,
                        neutral,
                        height,
                        cosRotation,
                        sinRotation,
                        pooledInputs,
                        pooledDisplacements,
                        pooledStatuses,
                        start,
                        end);
                }
            });

            pooledDisplacements.AsSpan(0, itemCount).CopyTo(displacements);
            pooledStatuses.AsSpan(0, itemCount).CopyTo(statuses);
        }
        finally
        {
            ArrayPool<SpatialGroupSampleInput>.Shared.Return(pooledInputs, clearArray: false);
            ArrayPool<double>.Shared.Return(pooledDisplacements, clearArray: false);
            ArrayPool<SpatialBatchSampleStatus>.Shared.Return(pooledStatuses, clearArray: false);
        }
    }

    private static long RoundUpToPowerOf2(int value)
    {
        long p = 16L;
        while (p < value)
        {
            p <<= 1;
        }

        return p;
    }
}
