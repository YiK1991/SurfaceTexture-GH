using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

internal readonly record struct DirectionalDemandOptions(
    double CoherenceThreshold = 0.42,
    double CurvedLocalCoherenceThreshold = 0.48,
    int MaxLeafRegions = 65536,
    double? RelativeFeatureAllowanceFraction = 0.15,
    double MinSubTexelSpan = 1.0 / 64.0,
    int MaxOutputTriangles = 2_000_000,
    int? MaxResidualRefinementOps = null)
{
    internal static DirectionalDemandOptions Default => new(0.42, 0.48, 65536, 0.15, 1.0 / 64.0, 2_000_000, null);
}

internal readonly record struct DirectionalTensorStats(
    double MeanCoherence,
    double BlockCoherence,
    double DominantAngleDegrees,
    double MeanAnisotropyRatio,
    int DirectionalBlockCount,
    int IsotropicFallbackBlockCount,
    int ContourPolylineCount,
    double MeanTriangleAspectRatio);

internal sealed class DirectionalMeshResult
{
    internal DirectionalMeshResult(DemandMeshResult mesh, DirectionalTensorStats directionalStats)
    {
        Mesh = mesh;
        DirectionalStats = directionalStats;
    }

    internal DemandMeshResult Mesh { get; }

    internal DirectionalTensorStats DirectionalStats { get; }
}

/// <summary>
/// Directional anisotropic region constructor operating directly on a processed
/// <see cref="TextureField"/> via smoothed 2x2 structure tensors, directional second derivatives,
/// contour-following strip extraction, and conforming zero-T-junction triangulation.
/// </summary>
internal static class DirectionalTextureRegions
{

    internal static DemandMeshResult ConstructTileDomain(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double uMin = 0.0,
        double uMax = 1.0,
        double vMin = 0.0,
        double vMax = 1.0,
        DirectionalDemandOptions? options = null,
        DemandFieldIndex? precomputedIndex = null,
        CanonicalPeriodicMotifCache? canonicalMotifCache = null) =>
        ConstructWithDiagnostics(
            field,
            placement,
            neutral,
            height,
            errorAllowanceMm,
            uMin,
            uMax,
            vMin,
            vMax,
            options,
            precomputedIndex,
            canonicalMotifCache).Mesh;

    internal static DirectionalMeshResult ConstructWithDiagnostics(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double uMin = 0.0,
        double uMax = 1.0,
        double vMin = 0.0,
        double vMax = 1.0,
        DirectionalDemandOptions? options = null,
        DemandFieldIndex? precomputedIndex = null,
        CanonicalPeriodicMotifCache? canonicalMotifCache = null)
    {
        ArgumentNullException.ThrowIfNull(field);
        ValidateNeutral(neutral);
        ValidateDomainBounds(uMin, uMax, vMin, vMax);
        ValidateHeightAndAllowance(height, errorAllowanceMm);
        DirectionalDemandOptions resolved = options ?? DirectionalDemandOptions.Default;
        ValidateOptions(resolved);
        DemandFieldIndex.ValidateForField(precomputedIndex, field, nameof(precomputedIndex));

        var totalWatch = Stopwatch.StartNew();
        DemandConstructionOptions demandOpts = ToDemandOptions(resolved);
        if (height == 0.0)
        {
            DemandMeshResult zeroMesh = TextureGeometryDemand.ConstructTileDomain(
                field,
                placement,
                neutral,
                height,
                errorAllowanceMm,
                uMin,
                uMax,
                vMin,
                vMax,
                demandOpts,
                precomputedIndex: precomputedIndex);
            return new DirectionalMeshResult(zeroMesh, new DirectionalTensorStats(0.0, 0.0, 0.0, 1.0, 0, 1, 0, DirectionalSubdomainBuilder.ComputeMeanAspectRatio(zeroMesh)));
        }

        if (precomputedIndex is null)
        {
            field.SampleRepeatRange(0.0, 1.0, 0.0, 1.0, out double gMin, out double gMax);
            if (gMax <= gMin)
            {
                DemandMeshResult constantMesh = TextureGeometryDemand.ConstructTileDomain(
                    field,
                    placement,
                    neutral,
                    height,
                    errorAllowanceMm,
                    uMin,
                    uMax,
                    vMin,
                    vMax,
                    demandOpts);
                return new DirectionalMeshResult(constantMesh, new DirectionalTensorStats(0.0, 0.0, 0.0, 1.0, 0, 1, 0, DirectionalSubdomainBuilder.ComputeMeanAspectRatio(constantMesh)));
            }
        }

        DemandFieldIndex index = precomputedIndex ?? new DemandFieldIndex(field);
        double absHeight = Math.Abs(height);
        double globalBaseAllow = DemandFieldIndex.ComputeGlobalBaseAllowance(
            index.GlobalAmplitude,
            absHeight,
            errorAllowanceMm,
            resolved.RelativeFeatureAllowanceFraction);

        // Fast short-circuit for constant or globally affine regions.
        AffineHaloCertificate rootAffine = TextureGeometryDemand.EvaluateAffineHaloCertificate(
            index,
            uMin,
            uMax,
            vMin,
            vMax,
            height,
            globalBaseAllow);
        if (rootAffine.Certified)
        {
            DemandMeshResult simple = TextureGeometryDemand.ConstructTileDomain(
                field,
                placement,
                neutral,
                height,
                errorAllowanceMm,
                uMin,
                uMax,
                vMin,
                vMax,
                demandOpts,
                precomputedIndex: index);
            return new DirectionalMeshResult(simple, new DirectionalTensorStats(0.0, 0.0, 0.0, 1.0, 0, 1, 0, DirectionalSubdomainBuilder.ComputeMeanAspectRatio(simple)));
        }

        bool spansMultipleTiles = (uMax - uMin) > 1.0 + 1e-12 || (vMax - vMin) > 1.0 + 1e-12;
        if (spansMultipleTiles)
        {
            long kuStart = (long)Math.Floor(uMin + 1e-12);
            long kuEnd = (long)Math.Ceiling(uMax - 1e-12) - 1L;
            long kvStart = (long)Math.Floor(vMin + 1e-12);
            long kvEnd = (long)Math.Ceiling(vMax - 1e-12) - 1L;
            long kuSpan = Math.Max(1L, kuEnd - kuStart + 1L);
            long kvSpan = Math.Max(1L, kvEnd - kvStart + 1L);

            if (kuSpan > resolved.MaxOutputTriangles || kvSpan > resolved.MaxOutputTriangles / kuSpan)
            {
                DemandMeshResult boundedOverflow = TextureGeometryDemand.ConstructTileDomain(
                    field, placement, neutral, height, errorAllowanceMm, uMin, uMax, vMin, vMax, demandOpts, index);
                return new DirectionalMeshResult(boundedOverflow, new DirectionalTensorStats(0.0, 0.0, 0.0, 1.0, 0, 1, 0, DirectionalSubdomainBuilder.ComputeMeanAspectRatio(boundedOverflow)));
            }

            long tileCount = kuSpan * kvSpan;
            long perTileTriBudget = resolved.MaxOutputTriangles / tileCount;
            if (perTileTriBudget < 2L ||
                !HasManagedHeadroomForPeriodicInstantiation(canonicalRegionCount: 2, canonicalVertexCount: 4, canonicalTriangleCount: 2, tileCount))
            {
                DemandMeshResult bounded = TextureGeometryDemand.ConstructTileDomain(
                    field, placement, neutral, height, errorAllowanceMm, uMin, uMax, vMin, vMax, demandOpts, index);
                return new DirectionalMeshResult(bounded, new DirectionalTensorStats(0.0, 0.0, 0.0, 1.0, 0, 1, 0, DirectionalSubdomainBuilder.ComputeMeanAspectRatio(bounded)));
            }

            // Analyze ONE canonical [0, 1]^2 period with per-tile output budget; reuse TextureGeometryDemand.InstantiatePeriodicMotifAndClip.
            int perTileOutputBudget = (int)Math.Min(int.MaxValue, perTileTriBudget);
            int canonicalTinBudget = resolved.MaxLeafRegions < DirectionalDemandOptions.Default.MaxLeafRegions
                ? Math.Min(perTileOutputBudget, Math.Max(2, resolved.MaxLeafRegions))
                : perTileOutputBudget;

            List<TextureDemandRegion> canRegions;
            List<DemandMeshVertex> canVerts;
            List<DemandMeshTriangle> canTris;
            DirectionalTensorGrid.DirectionalBuildStats multiStats;
            double totalMultiAnalysisMs;
            double multiBuildMs;
            double cBlockCoh, cMeanCoh, cnx, cny, cAniso;

            if (canonicalMotifCache is not null &&
                canonicalMotifCache.TryGet(
                    field, placement, neutral, height, errorAllowanceMm,
                    engineKind: 1, demandOpts, requiredBudget: canonicalTinBudget,
                    out DirectionalTensorGrid.CanonicalDirectionalMotifPayload? cachedDir,
                    resolved.CoherenceThreshold, resolved.CurvedLocalCoherenceThreshold) &&
                cachedDir is not null &&
                cachedDir.Triangles.Count <= perTileOutputBudget)
            {
                canRegions = cachedDir.Regions;
                canVerts = cachedDir.Vertices;
                canTris = cachedDir.Triangles;
                multiStats = cachedDir.BuildStats;
                totalMultiAnalysisMs = cachedDir.TotalAnalysisMs;
                multiBuildMs = cachedDir.BuildMs;
                cBlockCoh = cachedDir.BlockCoh;
                cMeanCoh = cachedDir.MeanCoh;
                cnx = cachedDir.Nx;
                cny = cachedDir.Ny;
                cAniso = cachedDir.Aniso;
            }
            else
            {
                var multiAnalysisWatch = Stopwatch.StartNew();
                DirectionalTensorGrid.TensorGrid canonicalGrid = DirectionalTensorGridBuilder.BuildTensorGrid(field, placement, 0.0, 1.0, 0.0, 1.0);
                canonicalGrid.SummarizeBlock(0.0, 1.0, 0.0, 1.0, out cBlockCoh, out cMeanCoh, out _, out cnx, out cny, out cAniso);
                multiAnalysisWatch.Stop();

                multiStats = new DirectionalTensorGrid.DirectionalBuildStats();
                DirectionalSubdomainBuilder.ConstructSubdomainG02B(
                    index,
                    canonicalGrid,
                    placement,
                    neutral,
                    height,
                    errorAllowanceMm,
                    globalBaseAllow,
                    resolved,
                    perTileOutputBudget,
                    canonicalTinBudget,
                    0.0,
                    1.0,
                    0.0,
                    1.0,
                    periodicBoundaries: true,
                    out canRegions,
                    out canVerts,
                    out canTris,
                    out _,
                    ref multiStats,
                    out double multiAnalysisMs,
                    out multiBuildMs);
                totalMultiAnalysisMs = multiAnalysisWatch.Elapsed.TotalMilliseconds + multiAnalysisMs;

                bool hitBudget = canTris.Count == 0 ||
                                 (multiStats.TinStop & (TinStopReason.TriangleLimit | TinStopReason.OperationLimit)) != 0 ||
                                 (canonicalTinBudget < int.MaxValue && canTris.Count + 4 >= canonicalTinBudget);
                canonicalMotifCache?.Store(
                    field, placement, neutral, height, errorAllowanceMm,
                    engineKind: 1, demandOpts,
                    new DirectionalTensorGrid.CanonicalDirectionalMotifPayload(
                        canRegions, canVerts, canTris, multiStats,
                        totalMultiAnalysisMs, multiBuildMs,
                        cBlockCoh, cMeanCoh, cnx, cny, cAniso),
                    builtBudget: canonicalTinBudget,
                    hitBudgetCap: hitBudget,
                    resolved.CoherenceThreshold,
                    resolved.CurvedLocalCoherenceThreshold);
            }

            if (canTris.Count == 0 || canTris.Count > resolved.MaxOutputTriangles / tileCount)
            {
                DemandMeshResult boundedMulti = TextureGeometryDemand.ConstructTileDomain(
                    field, placement, neutral, height, errorAllowanceMm, uMin, uMax, vMin, vMax, demandOpts, index);
                double bDomAngle = Math.Atan2(-cnx, cny) * (180.0 / Math.PI);
                return new DirectionalMeshResult(
                    boundedMulti,
                    new DirectionalTensorStats(
                        cMeanCoh, cBlockCoh, bDomAngle, cAniso,
                        multiStats.DirectionalBlockCount, multiStats.IsotropicFallbackBlockCount,
                        multiStats.ContourPolylineCount, DirectionalSubdomainBuilder.ComputeMeanAspectRatio(boundedMulti)));
            }

            if (!HasManagedHeadroomForPeriodicInstantiation(canRegions.Count, canVerts.Count, canTris.Count, tileCount))
            {
                DemandMeshResult memoryBounded = DemandPeriodicMotifInstantiator.BuildBoundedCoarseDomainMesh(
                    index, placement, neutral, height, globalBaseAllow,
                    uMin, uMax, vMin, vMax, demandOpts, multiStats.SampleEvaluations,
                    totalMultiAnalysisMs, multiBuildMs);
                double mDomAngle = Math.Atan2(-cnx, cny) * (180.0 / Math.PI);
                return new DirectionalMeshResult(
                    memoryBounded,
                    new DirectionalTensorStats(
                        cMeanCoh, cBlockCoh, mDomAngle, cAniso,
                        multiStats.DirectionalBlockCount, multiStats.IsotropicFallbackBlockCount,
                        multiStats.ContourPolylineCount, DirectionalSubdomainBuilder.ComputeMeanAspectRatio(memoryBounded)));
            }

            var multiBuildWatch = Stopwatch.StartNew();
            int multiEvals = multiStats.SampleEvaluations;
            DemandPeriodicMotifInstantiator.InstantiatePeriodicMotifAndClip(
                field,
                placement,
                neutral,
                height,
                uMin,
                uMax,
                vMin,
                vMax,
                canRegions,
                canVerts,
                canTris,
                out List<TextureDemandRegion> tiledRegions,
                out List<DemandMeshVertex> tiledVerts,
                out List<DemandMeshTriangle> tiledTris,
                ref multiEvals);
            multiStats.SampleEvaluations = multiEvals;
            multiBuildWatch.Stop();
            double totalMultiBuildMs = multiBuildMs + multiBuildWatch.Elapsed.TotalMilliseconds;

            if (tiledTris.Count > resolved.MaxOutputTriangles)
            {
                DemandMeshResult boundedFallback = DemandPeriodicMotifInstantiator.BuildBoundedCoarseDomainMesh(
                    index, placement, neutral, height, globalBaseAllow,
                    uMin, uMax, vMin, vMax, demandOpts, multiEvals,
                    totalMultiAnalysisMs, totalMultiBuildMs);
                double fDomAngle = Math.Atan2(-cnx, cny) * (180.0 / Math.PI);
                return new DirectionalMeshResult(
                    boundedFallback,
                    new DirectionalTensorStats(
                        cMeanCoh, cBlockCoh, fDomAngle, cAniso,
                        multiStats.DirectionalBlockCount, multiStats.IsotropicFallbackBlockCount,
                        multiStats.ContourPolylineCount, DirectionalSubdomainBuilder.ComputeMeanAspectRatio(boundedFallback)));
            }

            totalWatch.Stop();
            DemandMeshResult multiMesh = DirectionalSubdomainBuilder.CreateResult(
                tiledRegions,
                tiledVerts,
                tiledTris,
                interiorCertifiedSites: 0,
                multiStats,
                totalMultiAnalysisMs,
                totalMultiBuildMs,
                totalWatch.Elapsed.TotalMilliseconds);
            double multiDomAngleDeg = Math.Atan2(-cnx, cny) * (180.0 / Math.PI);
            return new DirectionalMeshResult(
                multiMesh,
                new DirectionalTensorStats(
                    cMeanCoh,
                    cBlockCoh,
                    multiDomAngleDeg,
                    cAniso,
                    multiStats.DirectionalBlockCount,
                    multiStats.IsotropicFallbackBlockCount,
                    multiStats.ContourPolylineCount,
                    DirectionalSubdomainBuilder.ComputeMeanAspectRatio(multiMesh)));
        }

        var analysisWatch = Stopwatch.StartNew();
        DirectionalTensorGrid.TensorGrid tensorGrid = DirectionalTensorGridBuilder.BuildTensorGrid(field, placement, uMin, uMax, vMin, vMax);
        tensorGrid.SummarizeBlock(uMin, uMax, vMin, vMax, out double globalBlockCoh, out double globalMeanCoh, out _, out double gnx, out double gny, out double globalAniso);
        analysisWatch.Stop();

        var stats = new DirectionalTensorGrid.DirectionalBuildStats();
        int singleTinBudget = resolved.MaxLeafRegions < DirectionalDemandOptions.Default.MaxLeafRegions
            ? Math.Min(resolved.MaxOutputTriangles, Math.Max(2, resolved.MaxLeafRegions))
            : resolved.MaxOutputTriangles;
        DirectionalSubdomainBuilder.ConstructSubdomainG02B(
            index,
            tensorGrid,
            placement,
            neutral,
            height,
            errorAllowanceMm,
            globalBaseAllow,
            resolved,
            resolved.MaxOutputTriangles,
            singleTinBudget,
            uMin,
            uMax,
            vMin,
            vMax,
            periodicBoundaries: false,
            out List<TextureDemandRegion> regions,
            out List<DemandMeshVertex> vertices,
            out List<DemandMeshTriangle> triangles,
            out int interiorCertifiedSites,
            ref stats,
            out double singleAnalysisMs,
            out double singleBuildMs);
        totalWatch.Stop();

        if (triangles.Count > resolved.MaxOutputTriangles)
        {
            DemandMeshResult boundedSingle = TextureGeometryDemand.ConstructTileDomain(
                field, placement, neutral, height, errorAllowanceMm, uMin, uMax, vMin, vMax, demandOpts, index);
            double sDomAngle = Math.Atan2(-gnx, gny) * (180.0 / Math.PI);
            return new DirectionalMeshResult(
                boundedSingle,
                new DirectionalTensorStats(
                    globalMeanCoh, globalBlockCoh, sDomAngle, globalAniso,
                    stats.DirectionalBlockCount, stats.IsotropicFallbackBlockCount,
                    stats.ContourPolylineCount, DirectionalSubdomainBuilder.ComputeMeanAspectRatio(boundedSingle)));
        }

        DemandMeshResult mesh = DirectionalSubdomainBuilder.CreateResult(
            regions,
            vertices,
            triangles,
            interiorCertifiedSites,
            stats,
            analysisWatch.Elapsed.TotalMilliseconds + singleAnalysisMs,
            singleBuildMs,
            totalWatch.Elapsed.TotalMilliseconds);

        double domAngleDeg = Math.Atan2(-gnx, gny) * (180.0 / Math.PI);
        double meanAspect = DirectionalSubdomainBuilder.ComputeMeanAspectRatio(mesh);
        var dirStats = new DirectionalTensorStats(
            globalMeanCoh,
            globalBlockCoh,
            domAngleDeg,
            globalAniso,
            stats.DirectionalBlockCount,
            stats.IsotropicFallbackBlockCount,
            stats.ContourPolylineCount,
            meanAspect);

        return new DirectionalMeshResult(mesh, dirStats);
    }

    private static bool HasManagedHeadroomForPeriodicInstantiation(
        int canonicalRegionCount,
        int canonicalVertexCount,
        int canonicalTriangleCount,
        long tileCount)
    {
        if (tileCount <= 0L)
        {
            return false;
        }

        GCMemoryInfo gcInfo = GC.GetGCMemoryInfo();
        long avail = gcInfo.TotalAvailableMemoryBytes;
        long headroomBytes = avail > 0L
            ? Math.Max(256L * 1024L * 1024L, (avail - Math.Min(gcInfo.MemoryLoadBytes, avail)) / 2L)
            : 1L << 30;

        double estBytes =
            ((double)canonicalTriangleCount * tileCount * 24.0) +
            ((double)canonicalRegionCount * tileCount * 64.0) +
            ((double)canonicalVertexCount * tileCount * 88.0);
        return estBytes <= headroomBytes;
    }


    private static void ValidateDomainBounds(double minA, double maxA, double minB, double maxB)
    {
        if (!double.IsFinite(minA) || !double.IsFinite(maxA) || !(maxA > minA))
        {
            throw new ArgumentOutOfRangeException(nameof(maxA), "Domain bounds must be finite with max > min.");
        }

        if (!double.IsFinite(minB) || !double.IsFinite(maxB) || !(maxB > minB))
        {
            throw new ArgumentOutOfRangeException(nameof(maxB), "Domain bounds must be finite with max > min.");
        }
    }

    private static void ValidateHeightAndAllowance(double height, double errorAllowanceMm)
    {
        if (!double.IsFinite(height))
        {
            throw new ArgumentOutOfRangeException(nameof(height), height, "Height must be finite.");
        }

        if (!double.IsFinite(errorAllowanceMm) || errorAllowanceMm <= 0.0)
        {
            throw new ArgumentOutOfRangeException(nameof(errorAllowanceMm), errorAllowanceMm, "Error allowance must be finite and greater than zero.");
        }
    }

    private static void ValidateNeutral(TextureNeutral neutral)
    {
        if (neutral != TextureNeutral.Black && neutral != TextureNeutral.MidGray)
        {
            throw new ArgumentOutOfRangeException(nameof(neutral), neutral, "Unsupported neutral basis.");
        }
    }

    private static void ValidateOptions(DirectionalDemandOptions options)
    {
        if (!double.IsFinite(options.CoherenceThreshold) || options.CoherenceThreshold < 0.0 || options.CoherenceThreshold > 1.0)
        {
            throw new ArgumentOutOfRangeException(nameof(options), options.CoherenceThreshold, "CoherenceThreshold must be in [0, 1].");
        }

        if (!double.IsFinite(options.CurvedLocalCoherenceThreshold) || options.CurvedLocalCoherenceThreshold < 0.0 || options.CurvedLocalCoherenceThreshold > 1.0)
        {
            throw new ArgumentOutOfRangeException(nameof(options), options.CurvedLocalCoherenceThreshold, "CurvedLocalCoherenceThreshold must be in [0, 1].");
        }

        if (options.MaxLeafRegions <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(options), options.MaxLeafRegions, "MaxLeafRegions must be greater than zero.");
        }

        if (options.RelativeFeatureAllowanceFraction is { } relFrac &&
            (!double.IsFinite(relFrac) || relFrac <= 0.0 || relFrac > 1.0))
        {
            throw new ArgumentOutOfRangeException(nameof(options), options.RelativeFeatureAllowanceFraction, "RelativeFeatureAllowanceFraction must be in (0, 1].");
        }

        if (!double.IsFinite(options.MinSubTexelSpan) || options.MinSubTexelSpan <= 0.0 || options.MinSubTexelSpan > 1.0)
        {
            throw new ArgumentOutOfRangeException(nameof(options), options.MinSubTexelSpan, "MinSubTexelSpan must be in (0, 1].");
        }

        if (options.MaxOutputTriangles < 2)
        {
            throw new ArgumentOutOfRangeException(nameof(options), options.MaxOutputTriangles, "MaxOutputTriangles must be at least 2.");
        }

        if (options.MaxResidualRefinementOps is < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(options), options.MaxResidualRefinementOps, "MaxResidualRefinementOps must be non-negative.");
        }
    }

    internal static DemandConstructionOptions ToDemandOptions(DirectionalDemandOptions options) =>
        new(
            options.MaxLeafRegions,
            options.RelativeFeatureAllowanceFraction,
            options.MinSubTexelSpan,
            options.MaxOutputTriangles,
            options.MaxResidualRefinementOps);
}
