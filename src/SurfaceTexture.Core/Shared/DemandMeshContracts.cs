using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

internal enum TextureDemandKind
{
    Constant,
    Affine,
    LocalPolynomial,
    Uncertified,
}

internal readonly record struct DemandConstructionOptions(
    int MaxLeafRegions = 65536,
    double? RelativeFeatureAllowanceFraction = 0.15,
    double MinSubTexelSpan = 1.0 / 64.0,
    int MaxOutputTriangles = 2_000_000,
    int? MaxResidualRefinementOps = null)
{
    internal static DemandConstructionOptions Default => new(65536, 0.15, 1.0 / 64.0, 2_000_000, null);
}

internal readonly record struct TextureDemandRegion(
    double UMin,
    double UMax,
    double VMin,
    double VMax,
    TextureDemandKind Kind,
    double CertifiedBoundMm,
    double ObservedResidualMm,
    double UnresolvedDemandMm);

internal readonly record struct AffineHaloCertificate(
    bool Certified,
    double BoundMm,
    double Residual,
    double A0,
    double Au,
    double Av,
    double CenterU,
    double CenterV,
    int HaloTexelsScanned,
    long IxLo,
    long IxHi,
    long IyLo,
    long IyHi,
    double RmsLowerBoundMm = 0.0,
    bool RejectedByRmsLowerBound = false);

internal readonly record struct LocalPolynomialCertificate(
    bool Certified,
    double BoundMm,
    double ObservedResidualMm,
    double MaxBernsteinDiff,
    double TwistSag,
    bool NeedSplitU,
    bool NeedSplitV);

internal readonly record struct DemandMeshVertex(
    double X,
    double Y,
    double Z,
    double U,
    double V);

internal readonly record struct DemandMeshTriangle(int A, int B, int C);

[Flags]
internal enum TinStopReason
{
    NotRun = 0,
    QueueDrained = 1,
    OperationLimit = 2,
    TriangleLimit = 4,
    NoAdmissibleSite = 8,
}

internal readonly record struct DemandMeshMetrics(
    int InitialCellCount,
    int MergedRegionCount,
    int ConstantRegionCount,
    int AffineRegionCount,
    int LocalPolynomialRegionCount,
    int UncertifiedRegionCount,
    int FinalVertexCount,
    int FinalTriangleCount,
    int InteriorTextureSitesOnCertifiedRegions,
    int PyramidQueries,
    int AffineResidualChecks,
    int MaxTexelsScanned,
    int TotalHaloTexelsScanned,
    int TextureSampleEvaluations,
    int ResidualRefinementOps,
    double MaxCertifiedBoundMm,
    double MaxObservedResidualMm,
    double MaxUnresolvedDemandMm,
    double AnalysisElapsedMs,
    double MergeElapsedMs,
    double ConstructionElapsedMs,
    double TotalElapsedMs)
{
    internal TinStopReason TinStop { get; init; }

    internal bool MotifCacheHit { get; init; }

    internal int CachedMotifPyramidQueries { get; init; }

    internal int CachedMotifAffineResidualChecks { get; init; }

    internal int CachedMotifMaxTexelsScanned { get; init; }

    internal int CachedMotifTotalHaloTexelsScanned { get; init; }

    internal int CachedMotifTextureSampleEvaluations { get; init; }

    internal double CachedMotifAnalysisElapsedMs { get; init; }

    internal double CachedMotifMergeElapsedMs { get; init; }
}

internal sealed class DemandMeshResult
{
    internal DemandMeshResult(
        IReadOnlyList<TextureDemandRegion> regions,
        IReadOnlyList<DemandMeshVertex> vertices,
        IReadOnlyList<DemandMeshTriangle> triangles,
        DemandMeshMetrics metrics)
    {
        Regions = regions;
        Vertices = vertices;
        Triangles = triangles;
        Metrics = metrics;
    }

    internal IReadOnlyList<TextureDemandRegion> Regions { get; }

    internal IReadOnlyList<DemandMeshVertex> Vertices { get; }

    internal IReadOnlyList<DemandMeshTriangle> Triangles { get; }

    internal DemandMeshMetrics Metrics { get; }
}

/// <summary>
/// Strictly solve-local cache for canonical <c>[0, 1]^2</c> periodic motifs across multi-period
/// planar faces sharing identical field, placement, neutral, height, allowance, and construction options.
/// Never shared globally across solves and never conflates per-face UV, Normal, or Miter data.
/// </summary>
internal sealed class CanonicalPeriodicMotifCache
{
    private readonly record struct MotifKey(
        TextureField Field, double PeriodU, double PeriodV, double OffsetU, double OffsetV, double RotationRadians,
        TextureNeutral Neutral, double Height, double ErrorAllowanceMm, int EngineKind,
        double? OptRelFrac, double OptMinSpan, int OptMaxLeaf, int OptMaxTris, int? OptMaxResOps,
        double DirCohThresh, double DirCurvedCohThresh, bool EnablePostDrainSubCellPolish);

    private readonly struct CachedMotif
    {
        internal CachedMotif(object payload, int builtBudget, bool hitBudgetCap)
        {
            Payload = payload;
            BuiltBudget = builtBudget;
            HitBudgetCap = hitBudgetCap;
        }

        internal object Payload { get; }
        internal int BuiltBudget { get; }
        internal bool HitBudgetCap { get; }
    }

    private readonly Dictionary<MotifKey, CachedMotif> _entries = new();

    private static MotifKey CreateKey(
        TextureField field, in SpatialProjectionPlacement placement, TextureNeutral neutral,
        double height, double errorAllowanceMm, int engineKind, in DemandConstructionOptions options,
        double dirCohThresh = 0.0, double dirCurvedCohThresh = 0.0, bool enablePostDrainSubCellPolish = false) =>
        new(
            field, placement.PeriodU, placement.PeriodV, placement.OffsetU, placement.OffsetV, placement.RotationRadians,
            neutral, height, errorAllowanceMm, engineKind,
            options.RelativeFeatureAllowanceFraction, options.MinSubTexelSpan, options.MaxLeafRegions,
            options.MaxOutputTriangles, options.MaxResidualRefinementOps,
            dirCohThresh, dirCurvedCohThresh, enablePostDrainSubCellPolish);

    internal bool TryGet<T>(
        TextureField field, in SpatialProjectionPlacement placement, TextureNeutral neutral,
        double height, double errorAllowanceMm, int engineKind, in DemandConstructionOptions options,
        int requiredBudget, out T? payload,
        double dirCohThresh = 0.0, double dirCurvedCohThresh = 0.0, bool enablePostDrainSubCellPolish = false)
        where T : class
    {
        MotifKey key = CreateKey(
            field, placement, neutral, height, errorAllowanceMm, engineKind, options,
            dirCohThresh, dirCurvedCohThresh, enablePostDrainSubCellPolish);
        if (_entries.TryGetValue(key, out CachedMotif entry) &&
            entry.Payload is T typed &&
            (!entry.HitBudgetCap || entry.BuiltBudget == requiredBudget))
        {
            payload = typed;
            return true;
        }

        payload = null;
        return false;
    }

    internal void Store(
        TextureField field, in SpatialProjectionPlacement placement, TextureNeutral neutral,
        double height, double errorAllowanceMm, int engineKind, in DemandConstructionOptions options,
        object payload, int builtBudget, bool hitBudgetCap,
        double dirCohThresh = 0.0, double dirCurvedCohThresh = 0.0, bool enablePostDrainSubCellPolish = false)
    {
        MotifKey key = CreateKey(
            field, placement, neutral, height, errorAllowanceMm, engineKind, options,
            dirCohThresh, dirCurvedCohThresh, enablePostDrainSubCellPolish);
        _entries[key] = new CachedMotif(payload, builtBudget, hitBudgetCap);
    }
}

