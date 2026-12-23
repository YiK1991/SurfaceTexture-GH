using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Chunked streaming spatial displacement evaluator with bounded <c>O(1)</c> scratch memory
/// and deterministic fallback to <see cref="CpuSpatialDisplacementBatchBackend.Instance"/>
/// whenever a non-CPU backend throws or emits non-finite results.
/// </summary>
internal static class SpatialDisplacementBatchEvaluator
{
    internal delegate void ChunkFillDelegate<TState>(TState state, int count, Span<SpatialGroupSampleInput> destination);
    internal delegate void ChunkConsumeDelegate<TState>(TState state, int count, ReadOnlySpan<double> displacement, ReadOnlySpan<SpatialBatchSampleStatus> status);

    // Benchmark-qualified default (Wave 4B-3): parallel FP64 CPU is bit-identical to the single-thread
    // reference and measured >=2.5x faster for large group batches (20k/200k/2.03M fixture); below the
    // threshold the single-thread reference avoids parallel scheduling overhead.
    internal const int DefaultParallelMinGroups = 65536;

    internal static ISpatialDisplacementBatchBackend ResolveBackend(int totalGroups) =>
        totalGroups >= DefaultParallelMinGroups && ParallelCpuSpatialDisplacementBatchBackend.DefaultMaxDegreeOfParallelism > 1
            ? ParallelCpuSpatialDisplacementBatchBackend.Instance
            : CpuSpatialDisplacementBatchBackend.Instance;

    internal static int ResolveDefaultChunkSize(int totalGroups, ISpatialDisplacementBatchBackend backend) =>
        backend is ParallelCpuSpatialDisplacementBatchBackend && totalGroups >= DefaultParallelMinGroups
            ? SpatialDisplacementBatchOptions.DefaultParallelChunkSize
            : SpatialDisplacementBatchOptions.DefaultChunkSize;

    /// <summary>
    /// Evaluates contiguous input spans in bounded chunks of <see cref="SpatialDisplacementBatchOptions.ChunkSize"/>.
    /// </summary>
    internal static SpatialDisplacementBatchSummary Evaluate(
        SpatialProjectionPlacement placement,
        SpatialProjectionField spatialField,
        TextureNeutral neutral,
        double height,
        ReadOnlySpan<SpatialGroupSampleInput> inputs,
        Span<double> displacements,
        Span<SpatialBatchSampleStatus> statuses,
        SpatialDisplacementBatchOptions? options = null,
        ISpatialDisplacementBatchBackend? backend = null)
    {
        ArgumentNullException.ThrowIfNull(spatialField);
        if (displacements.Length < inputs.Length)
        {
            throw new ArgumentException("Displacement span must be at least as long as inputs.", nameof(displacements));
        }

        if (statuses.Length < inputs.Length)
        {
            throw new ArgumentException("Status span must be at least as long as inputs.", nameof(statuses));
        }

        ISpatialDisplacementBatchBackend requestedBackend = backend ?? ResolveBackend(inputs.Length);
        int chunkSize = SpatialDisplacementBatchOptions.ClampChunkSize(
            options.HasValue
                ? options.Value.ChunkSize
                : ResolveDefaultChunkSize(inputs.Length, requestedBackend));
        ISpatialDisplacementBatchBackend activeBackend = requestedBackend;
        long scratchBytes = EstimateScratchBytesSafe(
            requestedBackend,
            chunkSize,
            spatialField.ProcessedTexture.Width,
            spatialField.ProcessedTexture.Height);

        if (inputs.IsEmpty)
        {
            return new SpatialDisplacementBatchSummary(
                requestedBackend.BackendId,
                activeBackend.BackendId,
                totalGroups: 0,
                chunkSize: chunkSize,
                chunkCount: 0,
                estimatedScratchBytes: scratchBytes,
                succeededCount: 0,
                failedCount: 0,
                fellBackToCpuReference: false,
                fallbackReason: null);
        }

        int chunkCount = 0;
        int succeededCount = 0;
        int failedCount = 0;
        bool fellBack = false;
        string? fallbackReason = null;

        for (int offset = 0; offset < inputs.Length; offset += chunkSize)
        {
            int count = Math.Min(chunkSize, inputs.Length - offset);
            ReadOnlySpan<SpatialGroupSampleInput> inputSlice = inputs.Slice(offset, count);
            Span<double> displacementSlice = displacements.Slice(offset, count);
            Span<SpatialBatchSampleStatus> statusSlice = statuses.Slice(offset, count);

            EvaluateChunkWithFallback(
                placement,
                spatialField,
                neutral,
                height,
                inputSlice,
                displacementSlice,
                statusSlice,
                ref activeBackend,
                ref fellBack,
                ref fallbackReason);

            CountChunkOutcomes(statusSlice, ref succeededCount, ref failedCount);
            chunkCount++;
        }

        return new SpatialDisplacementBatchSummary(
            requestedBackend.BackendId,
            activeBackend.BackendId,
            totalGroups: inputs.Length,
            chunkSize: chunkSize,
            chunkCount: chunkCount,
            estimatedScratchBytes: scratchBytes,
            succeededCount: succeededCount,
            failedCount: failedCount,
            fellBackToCpuReference: fellBack,
            fallbackReason: fallbackReason);
    }

    /// <summary>
    /// Streams <paramref name="totalCount"/> items through a single reusable <c>O(1)</c> adaptive chunk scratch buffer
    /// (4096 elements by default, 32768 for large parallel batches), avoiding full-mesh allocations in host callers.
    /// </summary>
    internal static SpatialDisplacementBatchSummary EvaluateStreaming<TState>(
        int totalCount,
        SpatialProjectionPlacement placement,
        SpatialProjectionField spatialField,
        TextureNeutral neutral,
        double height,
        TState state,
        ChunkFillDelegate<TState> fillChunk,
        ChunkConsumeDelegate<TState> consumeChunk,
        SpatialDisplacementBatchOptions? options = null,
        ISpatialDisplacementBatchBackend? backend = null)
    {
        ArgumentNullException.ThrowIfNull(spatialField);
        ArgumentNullException.ThrowIfNull(fillChunk);
        ArgumentNullException.ThrowIfNull(consumeChunk);
        if (totalCount < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(totalCount), totalCount, "Total count cannot be negative.");
        }

        ISpatialDisplacementBatchBackend requestedBackend = backend ?? ResolveBackend(totalCount);
        int chunkSize = SpatialDisplacementBatchOptions.ClampChunkSize(
            options.HasValue
                ? options.Value.ChunkSize
                : ResolveDefaultChunkSize(totalCount, requestedBackend));
        ISpatialDisplacementBatchBackend activeBackend = requestedBackend;
        long scratchBytes = EstimateScratchBytesSafe(
            requestedBackend,
            chunkSize,
            spatialField.ProcessedTexture.Width,
            spatialField.ProcessedTexture.Height);

        if (totalCount == 0)
        {
            return new SpatialDisplacementBatchSummary(
                requestedBackend.BackendId,
                activeBackend.BackendId,
                totalGroups: 0,
                chunkSize: chunkSize,
                chunkCount: 0,
                estimatedScratchBytes: scratchBytes,
                succeededCount: 0,
                failedCount: 0,
                fellBackToCpuReference: false,
                fallbackReason: null);
        }

        int bufferLength = Math.Min(chunkSize, totalCount);
        var inputBuffer = new SpatialGroupSampleInput[bufferLength];
        var displacementBuffer = new double[bufferLength];
        var statusBuffer = new SpatialBatchSampleStatus[bufferLength];

        int chunkCount = 0;
        int succeededCount = 0;
        int failedCount = 0;
        bool fellBack = false;
        string? fallbackReason = null;

        for (int offset = 0; offset < totalCount; offset += chunkSize)
        {
            int count = Math.Min(chunkSize, totalCount - offset);
            Span<SpatialGroupSampleInput> inputSlice = inputBuffer.AsSpan(0, count);
            Span<double> displacementSlice = displacementBuffer.AsSpan(0, count);
            Span<SpatialBatchSampleStatus> statusSlice = statusBuffer.AsSpan(0, count);

            fillChunk(state, offset, inputSlice);

            EvaluateChunkWithFallback(
                placement,
                spatialField,
                neutral,
                height,
                inputSlice,
                displacementSlice,
                statusSlice,
                ref activeBackend,
                ref fellBack,
                ref fallbackReason);

            CountChunkOutcomes(statusSlice, ref succeededCount, ref failedCount);
            consumeChunk(state, offset, displacementSlice, statusSlice);
            chunkCount++;
        }

        return new SpatialDisplacementBatchSummary(
            requestedBackend.BackendId,
            activeBackend.BackendId,
            totalGroups: totalCount,
            chunkSize: chunkSize,
            chunkCount: chunkCount,
            estimatedScratchBytes: scratchBytes,
            succeededCount: succeededCount,
            failedCount: failedCount,
            fellBackToCpuReference: fellBack,
            fallbackReason: fallbackReason);
    }

    private static void EvaluateChunkWithFallback(
        SpatialProjectionPlacement placement,
        SpatialProjectionField spatialField,
        TextureNeutral neutral,
        double height,
        ReadOnlySpan<SpatialGroupSampleInput> inputs,
        Span<double> displacements,
        Span<SpatialBatchSampleStatus> statuses,
        ref ISpatialDisplacementBatchBackend activeBackend,
        ref bool fellBack,
        ref string? fallbackReason)
    {
        if (ReferenceEquals(activeBackend, CpuSpatialDisplacementBatchBackend.Instance))
        {
            activeBackend.EvaluateChunk(placement, spatialField, neutral, height, inputs, displacements, statuses);
            return;
        }

        string? failure = null;
        try
        {
            activeBackend.EvaluateChunk(placement, spatialField, neutral, height, inputs, displacements, statuses);
            if (!ValidateBackendOutputs(displacements, statuses, out string? validationError))
            {
                failure = validationError ?? "Backend produced invalid or non-finite output.";
            }
        }
        catch (Exception exception)
        {
            failure = FormattableString.Invariant($"{exception.GetType().Name}: {exception.Message}");
        }

        if (failure is null)
        {
            return;
        }

        fellBack = true;
        fallbackReason ??= failure;
        activeBackend = CpuSpatialDisplacementBatchBackend.Instance;
        activeBackend.EvaluateChunk(placement, spatialField, neutral, height, inputs, displacements, statuses);
    }

    private static bool ValidateBackendOutputs(
        ReadOnlySpan<double> displacements,
        ReadOnlySpan<SpatialBatchSampleStatus> statuses,
        out string? error)
    {
        error = null;
        for (int index = 0; index < statuses.Length; index++)
        {
            SpatialBatchSampleStatus status = statuses[index];
            if ((byte)status > (byte)SpatialBatchSampleStatus.NonFiniteDisplacement)
            {
                error = FormattableString.Invariant($"Unknown sample status {(byte)status} at chunk index {index}.");
                return false;
            }

            if (!double.IsFinite(displacements[index]))
            {
                error = FormattableString.Invariant(
                    $"Non-finite displacement ({displacements[index]:R}) emitted at chunk index {index}.");
                return false;
            }
        }

        return true;
    }

    private static void CountChunkOutcomes(
        ReadOnlySpan<SpatialBatchSampleStatus> statuses,
        ref int succeededCount,
        ref int failedCount)
    {
        for (int index = 0; index < statuses.Length; index++)
        {
            if (statuses[index] == SpatialBatchSampleStatus.Ok)
            {
                succeededCount++;
            }
            else
            {
                failedCount++;
            }
        }
    }

    private static long EstimateScratchBytesSafe(
        ISpatialDisplacementBatchBackend backend,
        int chunkSize,
        int textureWidth,
        int textureHeight)
    {
        try
        {
            long estimated = backend.EstimateScratchBytes(chunkSize, textureWidth, textureHeight);
            if (estimated > 0)
            {
                return estimated;
            }
        }
        catch (Exception)
        {
            return CpuSpatialDisplacementBatchBackend.Instance.EstimateScratchBytes(chunkSize, textureWidth, textureHeight);
        }

        return CpuSpatialDisplacementBatchBackend.Instance.EstimateScratchBytes(chunkSize, textureWidth, textureHeight);
    }
}
