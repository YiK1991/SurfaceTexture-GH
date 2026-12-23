using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Canonical periodic tile-domain construction for isotropic demand meshes.</summary>
internal static class DemandTileDomainBuilder
{
    internal sealed class CanonicalIsotropicMotifPayload
    {
        internal CanonicalIsotropicMotifPayload(
            List<TextureDemandRegion> merged,
            List<DemandMeshVertex> vertices,
            List<DemandMeshTriangle> triangles,
            int initialCellCount,
            int pyramidQueries,
            int affineResidualChecks,
            int maxTexelsScanned,
            int totalHaloTexelsScanned,
            int textureSampleEvaluations,
            double analysisMs,
            double mergeMs)
        {
            Merged = merged;
            Vertices = vertices;
            Triangles = triangles;
            InitialCellCount = initialCellCount;
            PyramidQueries = pyramidQueries;
            AffineResidualChecks = affineResidualChecks;
            MaxTexelsScanned = maxTexelsScanned;
            TotalHaloTexelsScanned = totalHaloTexelsScanned;
            TextureSampleEvaluations = textureSampleEvaluations;
            AnalysisMs = analysisMs;
            MergeMs = mergeMs;
        }

        internal List<TextureDemandRegion> Merged { get; }
        internal List<DemandMeshVertex> Vertices { get; }
        internal List<DemandMeshTriangle> Triangles { get; }
        internal int InitialCellCount { get; }
        internal int PyramidQueries { get; }
        internal int AffineResidualChecks { get; }
        internal int MaxTexelsScanned { get; }
        internal int TotalHaloTexelsScanned { get; }
        internal int TextureSampleEvaluations { get; }
        internal double AnalysisMs { get; }
        internal double MergeMs { get; }
    }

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
        DemandConstructionOptions? options = null,
        DemandFieldIndex? precomputedIndex = null,
        CanonicalPeriodicMotifCache? canonicalMotifCache = null)
    {
        ArgumentNullException.ThrowIfNull(field);
        TextureGeometryDemand.ValidateNeutral(neutral);
        TextureGeometryDemand.ValidateDomainBounds(uMin, uMax, vMin, vMax);
        TextureGeometryDemand.ValidateHeightAndAllowance(height, errorAllowanceMm);
        DemandConstructionOptions resolvedOptions = options ?? DemandConstructionOptions.Default;
        TextureGeometryDemand.ValidateOptions(resolvedOptions);
        DemandFieldIndex.ValidateForField(precomputedIndex, field, nameof(precomputedIndex));

        var totalWatch = Stopwatch.StartNew();
        var analysisWatch = Stopwatch.StartNew();
        var stats = new TextureGeometryDemand.AnalysisStats();
        List<TextureDemandRegion> merged;
        TimeSpan mergeDuration = TimeSpan.Zero;

        if (height == 0.0)
        {
            merged = new List<TextureDemandRegion>
            {
                new(uMin, uMax, vMin, vMax, TextureDemandKind.Constant, 0.0, 0.0, 0.0)
            };
            stats.InitialCellCount = 1;
            analysisWatch.Stop();
        }
        else
        {
            double absHeight = Math.Abs(height);
            bool spansMultipleTiles = (uMax - uMin) > 1.0 + 1e-12 || (vMax - vMin) > 1.0 + 1e-12;

            if (precomputedIndex is null &&
                DemandRegionAnalyzer.TryFastCertifyConstantBeforeIndex(
                    field,
                    uMin,
                    uMax,
                    vMin,
                    vMax,
                    absHeight,
                    errorAllowanceMm,
                    resolvedOptions,
                    spansMultipleTiles,
                    ref stats,
                    out TextureDemandRegion fastConst))
            {
                merged = new List<TextureDemandRegion> { fastConst };
                stats.InitialCellCount = 1;
                analysisWatch.Stop();
            }
            else
            {
                DemandFieldIndex index = precomputedIndex ?? new DemandFieldIndex(field);
                double globalBaseAllow = DemandFieldIndex.ComputeGlobalBaseAllowance(
                    index.GlobalAmplitude,
                    absHeight,
                    errorAllowanceMm,
                    resolvedOptions.RelativeFeatureAllowanceFraction);

                var scratch = new TextureGeometryDemand.HaloScanScratch();

                if (spansMultipleTiles &&
                    DemandRegionAnalyzer.TryCertifyConstant(index, uMin, uMax, vMin, vMax, absHeight, globalBaseAllow, ref stats, out TextureDemandRegion globalConst))
                {
                    merged = new List<TextureDemandRegion> { globalConst };
                    stats.InitialCellCount = 1;
                    analysisWatch.Stop();
                }
                else if (spansMultipleTiles)
                {
                    // Analyze the canonical [0, 1]^2 period once with the full motif budget (never divided by tileCount),
                    // build a periodic-seam-matched canonical mesh, and instantiate + clip across tiles within MaxOutputTriangles.
                    long kuStart = (long)Math.Floor(uMin + 1e-12);
                    long kuEnd = (long)Math.Ceiling(uMax - 1e-12) - 1L;
                    long kvStart = (long)Math.Floor(vMin + 1e-12);
                    long kvEnd = (long)Math.Ceiling(vMax - 1e-12) - 1L;
                    long tileCount = Math.Max(1L, (kuEnd - kuStart + 1L) * (kvEnd - kvStart + 1L));
                    long perTileTriBudget = resolvedOptions.MaxOutputTriangles / tileCount;

                    if (perTileTriBudget < 2)
                    {
                        analysisWatch.Stop();
                        totalWatch.Stop();
                        return DemandPeriodicMotifInstantiator.BuildBoundedCoarseDomainMesh(
                            index,
                            placement,
                            neutral,
                            height,
                            globalBaseAllow,
                            uMin,
                            uMax,
                            vMin,
                            vMax,
                            resolvedOptions,
                            scratch,
                            ref stats,
                            analysisWatch.Elapsed.TotalMilliseconds,
                            0.0,
                            totalWatch.Elapsed.TotalMilliseconds);
                    }

                    var buildWatchMulti = Stopwatch.StartNew();
                    List<TextureDemandRegion> canonicalMerged;
                    List<DemandMeshVertex> canVerts;
                    List<DemandMeshTriangle> canTris;
                    int evalCount;
                    double canonicalAnalysisMs;

                    int fullLeafBudget = resolvedOptions.MaxLeafRegions;
                    CanonicalIsotropicMotifPayload? hitIsoPayload = null;
                    if (canonicalMotifCache is not null &&
                        canonicalMotifCache.TryGet(
                            field, placement, neutral, height, errorAllowanceMm,
                            engineKind: 0, resolvedOptions, requiredBudget: fullLeafBudget,
                            out CanonicalIsotropicMotifPayload? cachedIso) &&
                        cachedIso is not null &&
                        (long)cachedIso.Triangles.Count * tileCount <= resolvedOptions.MaxOutputTriangles)
                    {
                        analysisWatch.Stop();
                        hitIsoPayload = cachedIso;
                        canonicalMerged = cachedIso.Merged;
                        canVerts = cachedIso.Vertices;
                        canTris = cachedIso.Triangles;
                        stats.InitialCellCount = cachedIso.InitialCellCount;
                        evalCount = stats.TextureSampleEvaluations;
                        canonicalAnalysisMs = analysisWatch.Elapsed.TotalMilliseconds;
                        mergeDuration = TimeSpan.Zero;
                    }
                    else
                    {
                        int preMotifPyramidQueries = stats.PyramidQueries;
                        int motifLeafBudget = fullLeafBudget;
                        canonicalMerged = DemandPeriodicMotifInstantiator.AnalyzeAndMergeSingleDomain(
                            index, 0.0, 1.0, 0.0, 1.0, height, globalBaseAllow,
                            resolvedOptions with { MaxLeafRegions = motifLeafBudget },
                            scratch, ref stats, out int initialCells, out TimeSpan mrgDur);
                        stats.InitialCellCount = initialCells;
                        analysisWatch.Stop();
                        mergeDuration = mrgDur;

                        bool clippedByTileBudget = false;
                        if (tileCount * Math.Max(2L, canonicalMerged.Count * 2L) > resolvedOptions.MaxOutputTriangles)
                        {
                            clippedByTileBudget = true;
                            motifLeafBudget = (int)Math.Min(resolvedOptions.MaxLeafRegions, Math.Max(1L, perTileTriBudget >= 4 ? perTileTriBudget / 3 : 1L));
                            canonicalMerged = DemandPeriodicMotifInstantiator.AnalyzeAndMergeSingleDomain(
                                index, 0.0, 1.0, 0.0, 1.0, height, globalBaseAllow,
                                resolvedOptions with { MaxLeafRegions = motifLeafBudget },
                                scratch, ref stats, out initialCells, out mrgDur);
                            stats.InitialCellCount = initialCells;
                            mergeDuration += mrgDur;
                        }

                        DemandRegionMergerAndMesher.BuildConformingMesh(
                            field,
                            placement,
                            neutral,
                            height,
                            canonicalMerged,
                            out canVerts,
                            out canTris,
                            ref stats,
                            periodicSeam: true);

                        if ((long)canTris.Count * tileCount > resolvedOptions.MaxOutputTriangles && motifLeafBudget > 1)
                        {
                            clippedByTileBudget = true;
                            motifLeafBudget = Math.Max(1, (int)Math.Floor(motifLeafBudget * (perTileTriBudget / (double)canTris.Count) * 0.75));
                            canonicalMerged = DemandPeriodicMotifInstantiator.AnalyzeAndMergeSingleDomain(
                                index, 0.0, 1.0, 0.0, 1.0, height, globalBaseAllow,
                                resolvedOptions with { MaxLeafRegions = motifLeafBudget },
                                scratch, ref stats, out initialCells, out mrgDur);
                            stats.InitialCellCount = initialCells;
                            mergeDuration += mrgDur;
                            DemandRegionMergerAndMesher.BuildConformingMesh(
                                field,
                                placement,
                                neutral,
                                height,
                                canonicalMerged,
                                out canVerts,
                                out canTris,
                                ref stats,
                                periodicSeam: true);
                        }

                        canonicalAnalysisMs = analysisWatch.Elapsed.TotalMilliseconds;
                        evalCount = stats.TextureSampleEvaluations;

                        if (canonicalMotifCache is not null && (long)canTris.Count * tileCount <= resolvedOptions.MaxOutputTriangles)
                        {
                            canonicalMotifCache.Store(
                                field, placement, neutral, height, errorAllowanceMm,
                                engineKind: 0, resolvedOptions,
                                new CanonicalIsotropicMotifPayload(
                                    canonicalMerged, canVerts, canTris,
                                    stats.InitialCellCount, stats.PyramidQueries - preMotifPyramidQueries, stats.AffineResidualChecks,
                                    stats.MaxTexelsScanned, stats.TotalHaloTexelsScanned, evalCount,
                                    canonicalAnalysisMs, mergeDuration.TotalMilliseconds),
                                builtBudget: motifLeafBudget,
                                hitBudgetCap: clippedByTileBudget);
                        }
                    }

                    if ((long)canTris.Count * tileCount > resolvedOptions.MaxOutputTriangles)
                    {
                        buildWatchMulti.Stop();
                        totalWatch.Stop();
                        return DemandPeriodicMotifInstantiator.BuildBoundedCoarseDomainMesh(
                            index,
                            placement,
                            neutral,
                            height,
                            globalBaseAllow,
                            uMin,
                            uMax,
                            vMin,
                            vMax,
                            resolvedOptions,
                            scratch,
                            ref stats,
                            canonicalAnalysisMs,
                            mergeDuration.TotalMilliseconds,
                            totalWatch.Elapsed.TotalMilliseconds);
                    }

                    DemandPeriodicMotifInstantiator.InstantiatePeriodicMotifAndClip(
                        field,
                        placement,
                        neutral,
                        height,
                        uMin,
                        uMax,
                        vMin,
                        vMax,
                        canonicalMerged,
                        canVerts,
                        canTris,
                        out List<TextureDemandRegion> tiledRegions,
                        out List<DemandMeshVertex> tiledVerts,
                        out List<DemandMeshTriangle> tiledTris,
                        ref evalCount);
                    stats.TextureSampleEvaluations = evalCount;
                    buildWatchMulti.Stop();

                    if (tiledTris.Count > resolvedOptions.MaxOutputTriangles)
                    {
                        totalWatch.Stop();
                        return DemandPeriodicMotifInstantiator.BuildBoundedCoarseDomainMesh(
                            index,
                            placement,
                            neutral,
                            height,
                            globalBaseAllow,
                            uMin,
                            uMax,
                            vMin,
                            vMax,
                            resolvedOptions,
                            scratch,
                            ref stats,
                            canonicalAnalysisMs,
                            mergeDuration.TotalMilliseconds,
                            totalWatch.Elapsed.TotalMilliseconds);
                    }

                    totalWatch.Stop();
                    int tiledInteriorSites = DemandRegionMergerAndMesher.CountInteriorSitesOnCertifiedRegions(
                        tiledRegions,
                        tiledVerts,
                        isTileDomain: true,
                        uMin,
                        uMax,
                        vMin,
                        vMax);

                    DemandMeshResult multiResult = TextureGeometryDemand.CreateResult(
                        tiledRegions,
                        tiledVerts,
                        tiledTris,
                        tiledInteriorSites,
                        stats,
                        canonicalAnalysisMs,
                        mergeDuration.TotalMilliseconds,
                        buildWatchMulti.Elapsed.TotalMilliseconds,
                        totalWatch.Elapsed.TotalMilliseconds);

                    if (hitIsoPayload is not null)
                    {
                        multiResult = new DemandMeshResult(
                            multiResult.Regions,
                            multiResult.Vertices,
                            multiResult.Triangles,
                            multiResult.Metrics with
                            {
                                MotifCacheHit = true,
                                CachedMotifPyramidQueries = hitIsoPayload.PyramidQueries,
                                CachedMotifAffineResidualChecks = hitIsoPayload.AffineResidualChecks,
                                CachedMotifMaxTexelsScanned = hitIsoPayload.MaxTexelsScanned,
                                CachedMotifTotalHaloTexelsScanned = hitIsoPayload.TotalHaloTexelsScanned,
                                CachedMotifTextureSampleEvaluations = hitIsoPayload.TextureSampleEvaluations,
                                CachedMotifAnalysisElapsedMs = hitIsoPayload.AnalysisMs,
                                CachedMotifMergeElapsedMs = hitIsoPayload.MergeMs,
                            });
                    }

                    return multiResult;
                }
                else
                {
                    int singleLeafBudget = Math.Min(resolvedOptions.MaxLeafRegions, Math.Max(1, resolvedOptions.MaxOutputTriangles / 2));
                    merged = DemandPeriodicMotifInstantiator.AnalyzeAndMergeSingleDomain(
                        index, uMin, uMax, vMin, vMax, height, globalBaseAllow,
                        resolvedOptions with { MaxLeafRegions = singleLeafBudget },
                        scratch, ref stats, out int initialCells, out TimeSpan mrgDur);
                    stats.InitialCellCount = initialCells;
                    analysisWatch.Stop();
                    mergeDuration = mrgDur;

                    var singleBuildWatch = Stopwatch.StartNew();
                    DemandRegionMergerAndMesher.BuildConformingMesh(
                        field,
                        placement,
                        neutral,
                        height,
                        merged,
                        out List<DemandMeshVertex> singleVerts,
                        out List<DemandMeshTriangle> singleTris,
                        ref stats);

                    if (singleTris.Count > resolvedOptions.MaxOutputTriangles && singleLeafBudget > 1)
                    {
                        singleLeafBudget = Math.Max(1, (int)Math.Floor(merged.Count * (resolvedOptions.MaxOutputTriangles / (double)singleTris.Count) * 0.75));
                        merged = DemandPeriodicMotifInstantiator.AnalyzeAndMergeSingleDomain(
                            index, uMin, uMax, vMin, vMax, height, globalBaseAllow,
                            resolvedOptions with { MaxLeafRegions = singleLeafBudget },
                            scratch, ref stats, out initialCells, out mrgDur);
                        stats.InitialCellCount = initialCells;
                        mergeDuration += mrgDur;
                        DemandRegionMergerAndMesher.BuildConformingMesh(
                            field,
                            placement,
                            neutral,
                            height,
                            merged,
                            out singleVerts,
                            out singleTris,
                            ref stats);
                    }

                    singleBuildWatch.Stop();
                    if (singleTris.Count > resolvedOptions.MaxOutputTriangles)
                    {
                        totalWatch.Stop();
                        return DemandPeriodicMotifInstantiator.BuildBoundedCoarseDomainMesh(
                            index,
                            placement,
                            neutral,
                            height,
                            globalBaseAllow,
                            uMin,
                            uMax,
                            vMin,
                            vMax,
                            resolvedOptions,
                            scratch,
                            ref stats,
                            analysisWatch.Elapsed.TotalMilliseconds,
                            mergeDuration.TotalMilliseconds,
                            totalWatch.Elapsed.TotalMilliseconds);
                    }

                    totalWatch.Stop();
                    int singleInteriorSites = DemandRegionMergerAndMesher.CountInteriorSitesOnCertifiedRegions(
                        merged,
                        singleVerts,
                        isTileDomain: true,
                        uMin,
                        uMax,
                        vMin,
                        vMax);

                    return TextureGeometryDemand.CreateResult(
                        merged,
                        singleVerts,
                        singleTris,
                        singleInteriorSites,
                        stats,
                        analysisWatch.Elapsed.TotalMilliseconds,
                        mergeDuration.TotalMilliseconds,
                        singleBuildWatch.Elapsed.TotalMilliseconds,
                        totalWatch.Elapsed.TotalMilliseconds);
                }
            }
        }

        var buildWatch = Stopwatch.StartNew();
        DemandRegionMergerAndMesher.BuildConformingMesh(
            field,
            placement,
            neutral,
            height,
            merged,
            out List<DemandMeshVertex> vertices,
            out List<DemandMeshTriangle> triangles,
            ref stats);
        buildWatch.Stop();
        totalWatch.Stop();

        int interiorCertifiedSites = DemandRegionMergerAndMesher.CountInteriorSitesOnCertifiedRegions(
            merged,
            vertices,
            isTileDomain: true,
            uMin,
            uMax,
            vMin,
            vMax);

        return TextureGeometryDemand.CreateResult(
            merged,
            vertices,
            triangles,
            interiorCertifiedSites,
            stats,
            analysisWatch.Elapsed.TotalMilliseconds,
            mergeDuration.TotalMilliseconds,
            buildWatch.Elapsed.TotalMilliseconds,
            totalWatch.Elapsed.TotalMilliseconds);
    }
}
