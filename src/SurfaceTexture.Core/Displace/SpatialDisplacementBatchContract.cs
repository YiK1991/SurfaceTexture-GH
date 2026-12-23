using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Host-free input record for one continuity-group spatial displacement evaluation:
/// undistorted 3D world position and unnormalized group normal.
/// </summary>
internal readonly record struct SpatialGroupSampleInput(
    double X,
    double Y,
    double Z,
    double Nx,
    double Ny,
    double Nz);

/// <summary>
/// Per-group outcome code produced by an <see cref="ISpatialDisplacementBatchBackend"/>.
/// </summary>
internal enum SpatialBatchSampleStatus : byte
{
    /// <summary>Finite scalar displacement was computed successfully.</summary>
    Ok = 0,

    /// <summary>Input normal was non-finite or had zero length.</summary>
    InvalidNormal = 1,

    /// <summary>Spatial projection rejected the world point or local normal.</summary>
    ProjectionRejected = 2,

    /// <summary>Texture field or neutral/height validation rejected the sample.</summary>
    SamplingRejected = 3,

    /// <summary>Evaluated displacement was NaN or Infinity.</summary>
    NonFiniteDisplacement = 4,
}

/// <summary>
/// Execution parameters for chunked spatial displacement evaluation.
/// Chunk size is clamped to <c>[256, 65536]</c> so scratch memory remains strictly <c>O(1)</c>.
/// </summary>
internal readonly record struct SpatialDisplacementBatchOptions
{
    internal const int MinChunkSize = 256;
    internal const int DefaultChunkSize = 4096;
    internal const int DefaultParallelChunkSize = 32768;
    internal const int MaxChunkSize = 65536;

    internal SpatialDisplacementBatchOptions(int chunkSize)
    {
        ChunkSize = ClampChunkSize(chunkSize);
    }

    internal static SpatialDisplacementBatchOptions Default => new(DefaultChunkSize);

    /// <summary>Effective per-chunk group count, always within <c>[MinChunkSize, MaxChunkSize]</c>.</summary>
    internal int ChunkSize { get; }

    /// <summary>Clamps an arbitrary chunk size request into the supported bounded range.</summary>
    internal static int ClampChunkSize(int requestedChunkSize) =>
        Math.Clamp(requestedChunkSize, MinChunkSize, MaxChunkSize);
}

/// <summary>
/// Diagnostic summary returned by <see cref="SpatialDisplacementBatchEvaluator"/> after a batch run.
/// </summary>
internal readonly record struct SpatialDisplacementBatchSummary
{
    internal SpatialDisplacementBatchSummary(
        string requestedBackendId,
        string effectiveBackendId,
        int totalGroups,
        int chunkSize,
        int chunkCount,
        long estimatedScratchBytes,
        int succeededCount,
        int failedCount,
        bool fellBackToCpuReference,
        string? fallbackReason)
    {
        RequestedBackendId = requestedBackendId;
        EffectiveBackendId = effectiveBackendId;
        TotalGroups = totalGroups;
        ChunkSize = chunkSize;
        ChunkCount = chunkCount;
        EstimatedScratchBytes = estimatedScratchBytes;
        SucceededCount = succeededCount;
        FailedCount = failedCount;
        FellBackToCpuReference = fellBackToCpuReference;
        FallbackReason = fallbackReason;
    }

    internal string RequestedBackendId { get; }

    internal string EffectiveBackendId { get; }

    internal int TotalGroups { get; }

    internal int ChunkSize { get; }

    internal int ChunkCount { get; }

    internal long EstimatedScratchBytes { get; }

    internal int SucceededCount { get; }

    internal int FailedCount { get; }

    internal bool FellBackToCpuReference { get; }

    internal string? FallbackReason { get; }
}

/// <summary>
/// Pure host-free compute backend contract for chunked spatial displacement evaluation.
/// All backends consume the single canonical <see cref="SpatialProjectionField"/> and
/// <see cref="SpatialProjectionPlacement"/> authorities without creating a second field identity.
/// </summary>
internal interface ISpatialDisplacementBatchBackend
{
    /// <summary>Stable identifier for diagnostics and telemetry (e.g. <c>cpu-fp64-reference</c>).</summary>
    string BackendId { get; }

    /// <summary>
    /// Estimates fixed <c>O(1)</c> per-chunk working scratch bytes required for one chunk evaluation.
    /// </summary>
    long EstimateScratchBytes(int chunkSize, int textureWidth, int textureHeight);

    /// <summary>
    /// Evaluates one bounded chunk of continuity-group inputs into parallel displacement and status spans.
    /// </summary>
    void EvaluateChunk(
        SpatialProjectionPlacement placement,
        SpatialProjectionField spatialField,
        TextureNeutral neutral,
        double height,
        ReadOnlySpan<SpatialGroupSampleInput> inputs,
        Span<double> displacements,
        Span<SpatialBatchSampleStatus> statuses);
}
