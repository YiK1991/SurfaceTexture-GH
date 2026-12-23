using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Builds multi-period and single-span structured tile domain meshes.</summary>
internal static class StructuredTileDomainBuilder
{

    internal static DemandMeshResult ConstructMultiPeriodTileDomain(
        DemandFieldIndex index,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double globalBaseAllow,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        DemandConstructionOptions options,
        ref StructuredTextureRegions.EvalStats stats,
        Stopwatch analysisWatch,
        Stopwatch totalWatch,
        CanonicalPeriodicMotifCache? canonicalMotifCache = null,
        bool enablePostDrainSubCellPolish = false)
    {
        long kuStart = (long)Math.Floor(uMin + 1e-12);
        long kuEnd = (long)Math.Ceiling(uMax - 1e-12) - 1L;
        long kvStart = (long)Math.Floor(vMin + 1e-12);
        long kvEnd = (long)Math.Ceiling(vMax - 1e-12) - 1L;
        long tileCount = Math.Max(1L, (kuEnd - kuStart + 1L) * (kvEnd - kvStart + 1L));

        if (options.MaxOutputTriangles / tileCount < 2)
        {
            analysisWatch.Stop();
            totalWatch.Stop();
            return DemandPeriodicMotifInstantiator.BuildBoundedCoarseDomainMesh(
                index, placement, neutral, height, globalBaseAllow,
                uMin, uMax, vMin, vMax, options, stats.TextureSampleEvaluations,
                analysisWatch.Elapsed.TotalMilliseconds, 0.0);
        }

        // For dense TIN periodic motifs, split total output triangle budget evenly across tileCount so a single
        // canonical motif does not exceed MaxOutputTriangles when instantiated and force a coarse fallback.
        int perMotif = (int)Math.Min(options.MaxOutputTriangles, options.MaxOutputTriangles / tileCount);
        bool useDenseTin = StructuredTextureRegions.ShouldUseDataDependentTin(
            index.Field, 0.0, 1.0, 0.0, 1.0,
            -0.5, index.Field.Width - 0.5,
            -0.5, index.Field.Height - 0.5,
            Math.Abs(height), globalBaseAllow);
        DemandConstructionOptions motifOptions = useDenseTin
            ? options with { MaxOutputTriangles = perMotif }
            : options;
        int motifTinBudget = Math.Min(motifOptions.MaxOutputTriangles, Math.Max(2, motifOptions.MaxLeafRegions * 2));
        if (canonicalMotifCache is null ||
            !canonicalMotifCache.TryGet(
                index.Field, placement, neutral, height, errorAllowanceMm,
                engineKind: 2, motifOptions, requiredBudget: motifTinBudget,
                out DemandMeshResult? canonical,
                enablePostDrainSubCellPolish: enablePostDrainSubCellPolish) ||
            canonical is null)
        {
            canonical = ConstructSingleSpanTileDomain(
                index,
                placement,
                neutral,
                height,
                errorAllowanceMm,
                globalBaseAllow,
                0.0,
                1.0,
                0.0,
                1.0,
                motifOptions,
                periodicBoundaries: true,
                ref stats,
                analysisWatch,
                Stopwatch.StartNew(),
                enablePostDrainSubCellPolish: enablePostDrainSubCellPolish);

            canonicalMotifCache?.Store(
                index.Field, placement, neutral, height, errorAllowanceMm,
                engineKind: 2, motifOptions,
                canonical,
                builtBudget: motifTinBudget,
                hitBudgetCap: (canonical.Metrics.TinStop & (TinStopReason.TriangleLimit | TinStopReason.OperationLimit)) != 0,
                enablePostDrainSubCellPolish: enablePostDrainSubCellPolish);
        }
        else
        {
            analysisWatch.Stop();
            stats.InitialCellCount = canonical.Metrics.InitialCellCount;
            stats.PyramidQueries += canonical.Metrics.PyramidQueries;
            stats.AffineResidualChecks += canonical.Metrics.AffineResidualChecks;
            stats.MaxTexelsScanned = Math.Max(stats.MaxTexelsScanned, canonical.Metrics.MaxTexelsScanned);
            stats.TotalHaloTexelsScanned += canonical.Metrics.TotalHaloTexelsScanned;
            stats.ResidualRefinementOps += canonical.Metrics.ResidualRefinementOps;
            stats.TinStop |= canonical.Metrics.TinStop;
        }

        if ((long)canonical.Triangles.Count * tileCount > options.MaxOutputTriangles)
        {
            // Output budget exceeded by multi-period instantiation: degrade cleanly via bounded quadtree/coarse fallback.
            return TextureGeometryDemand.ConstructTileDomain(
                index.Field,
                placement,
                neutral,
                height,
                errorAllowanceMm,
                uMin,
                uMax,
                vMin,
                vMax,
                options,
                index);
        }

        var clipWatch = Stopwatch.StartNew();
        int evalCount = canonical.Metrics.TextureSampleEvaluations;
        DemandPeriodicMotifInstantiator.InstantiatePeriodicMotifAndClip(
            index.Field,
            placement,
            neutral,
            height,
            uMin,
            uMax,
            vMin,
            vMax,
            canonical.Regions,
            canonical.Vertices,
            canonical.Triangles,
            out List<TextureDemandRegion> regions,
            out List<DemandMeshVertex> vertList,
            out List<DemandMeshTriangle> clippedTris,
            ref evalCount);

        clipWatch.Stop();
        if (clippedTris.Count > options.MaxOutputTriangles)
        {
            totalWatch.Stop();
            return DemandPeriodicMotifInstantiator.BuildBoundedCoarseDomainMesh(
                index, placement, neutral, height, globalBaseAllow,
                uMin, uMax, vMin, vMax, options, evalCount,
                canonical.Metrics.AnalysisElapsedMs, canonical.Metrics.MergeElapsedMs);
        }

        totalWatch.Stop();
        stats.TextureSampleEvaluations = evalCount;
        return StructuredTextureRegions.CreateResult(
            regions,
            vertList,
            clippedTris,
            interiorCertifiedSites: 0,
            stats,
            canonical.Metrics.AnalysisElapsedMs,
            canonical.Metrics.MergeElapsedMs,
            canonical.Metrics.ConstructionElapsedMs + clipWatch.Elapsed.TotalMilliseconds,
            totalWatch.Elapsed.TotalMilliseconds);
    }

    internal static DemandMeshResult ConstructSingleSpanTileDomain(
        DemandFieldIndex index,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double globalBaseAllow,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        DemandConstructionOptions options,
        bool periodicBoundaries,
        ref StructuredTextureRegions.EvalStats stats,
        Stopwatch analysisWatch,
        Stopwatch totalWatch,
        bool enablePostDrainSubCellPolish = false)
    {
        TextureField field = index.Field;
        int w = field.Width;
        int h = field.Height;
        double absHeight = Math.Abs(height);

        double xDomMin = (uMin * w) - 0.5;
        double xDomMax = (uMax * w) - 0.5;
        double yDomMin = (vMin * h) - 0.5;
        double yDomMax = (vMax * h) - 0.5;

        if (StructuredTextureRegions.ShouldUseDataDependentTin(field, uMin, uMax, vMin, vMax, xDomMin, xDomMax, yDomMin, yDomMax, absHeight, globalBaseAllow))
        {
            analysisWatch.Stop();
            var tinBuildWatch = Stopwatch.StartNew();
            int tinBudget = Math.Min(options.MaxOutputTriangles, Math.Max(2, options.MaxLeafRegions * 2));
            int tinOps = options.MaxResidualRefinementOps ?? tinBudget;
            TinGreedyEntryAndScanline.BuildGreedyDataDependentTinMesh(
                index,
                placement,
                neutral,
                height,
                globalBaseAllow,
                options.RelativeFeatureAllowanceFraction,
                options.MinSubTexelSpan,
                tinBudget,
                uMin,
                uMax,
                vMin,
                vMax,
                periodicBoundaries,
                initialCols: 1,
                initialRows: 1,
                tinOps,
                out List<TextureDemandRegion> tinRegions,
                out List<DemandMeshVertex> tinVertices,
                out List<DemandMeshTriangle> tinTriangles,
                out int tinEvals,
                out _,
                out int tinResOps,
                out TinStopReason tinStop,
                directUvSampling: false,
                stage2BernsteinPolish: enablePostDrainSubCellPolish);
            tinBuildWatch.Stop();
            stats.TextureSampleEvaluations += tinEvals;
            stats.ResidualRefinementOps += tinResOps;
            stats.TinStop |= tinStop;

            if (!periodicBoundaries && tinTriangles.Count > options.MaxOutputTriangles)
            {
                return TextureGeometryDemand.ConstructTileDomain(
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
                    index);
            }

            totalWatch.Stop();
            return StructuredTextureRegions.CreateResult(
                tinRegions,
                tinVertices,
                tinTriangles,
                interiorCertifiedSites: 0,
                stats,
                analysisWatch.Elapsed.TotalMilliseconds,
                0.0,
                tinBuildWatch.Elapsed.TotalMilliseconds,
                totalWatch.Elapsed.TotalMilliseconds);
        }

        // 1. Extract structured 2D PSLG (plateaus/troughs, iso-shoulders, ridge/valley creases).
        StructuredPslgExtractor.ExtractStructuralPslg(
            field,
            xDomMin,
            xDomMax,
            yDomMin,
            yDomMax,
            absHeight,
            globalBaseAllow,
            periodicBoundaries,
            out List<Vec2> pslgVertices,
            out List<Segment2> pslgSegments,
            out int[,]? cellComponentMap,
            out long mapIx0,
            out long mapIy0,
            ref stats);

        analysisWatch.Stop();
        var mergeWatch = Stopwatch.StartNew();

        // 2. Build Constrained Delaunay Triangulation (CDT) over PSLG.
        var mesh = new DataDependentTinMesh(
            field,
            placement,
            neutral,
            height,
            xDomMin,
            xDomMax,
            yDomMin,
            yDomMax,
            uMin,
            uMax,
            vMin,
            vMax,
            periodicBoundaries);
        TinPslgAndGreedyRefiner.BuildFromPslg(mesh, pslgVertices, pslgSegments, ref stats.TextureSampleEvaluations);
        if (periodicBoundaries)
        {
            TinBoundaryEdgeRefiner.SynchronizePeriodicBoundaries(mesh, affectedTris: null, allowFlipBetweenConstant: true, ref stats.TextureSampleEvaluations);
        }

        mergeWatch.Stop();
        var buildWatch = Stopwatch.StartNew();

        // Per-solve reusable scratch: eliminates per-triangle/per-split allocations without changing results.
        var haloScratch = new TextureGeometryDemand.HaloScanScratch();
        var cellScratch = new (long Ix, long Iy)[1024];
        var affectedTrisScratch = new List<int>(16);

        // 3. Certify triangles and adaptively refine ONLY uncertified bevel/curvature triangles.
        var queue = new PriorityQueue<int, (double Priority, int Tie)>();
        int nextGen = 1;
        int activeCount = mesh.ActiveTriangleCount;
        for (int t = 0; t < mesh.TriangleCapacity; t++)
        {
            if (!mesh.IsActive(t))
            {
                continue;
            }

            StructuredTriangleEvaluator.EvaluateTriangle(
                index,
                mesh,
                t,
                absHeight,
                globalBaseAllow,
                options,
                cellComponentMap,
                mapIx0,
                mapIy0,
                haloScratch,
                cellScratch,
                ref stats);

            if (mesh.GetKind(t) == TextureDemandKind.Uncertified)
            {
                StructuredTriangleEvaluator.EnqueueIfSplittable(mesh, t, options.MinSubTexelSpan, queue, ref nextGen);
            }
        }

        int maxTriangles = Math.Min(
            options.MaxOutputTriangles,
            Math.Max(activeCount, options.MaxLeafRegions * 2));
        int remainingResidualOps = options.MaxResidualRefinementOps ?? 65536;
        while (queue.Count > 0 &&
               remainingResidualOps > 0 &&
               activeCount + 2 <= maxTriangles)
        {
            int triIdx = queue.Dequeue();
            if (!mesh.IsActive(triIdx) || mesh.GetKind(triIdx) != TextureDemandKind.Uncertified)
            {
                continue;
            }

            if (!TinBoundaryEdgeRefiner.TryPickSplitEdge(mesh, 
                    triIdx,
                    field,
                    height,
                    globalBaseAllow,
                    options.MinSubTexelSpan,
                    ref stats.TextureSampleEvaluations,
                    out int edgeToSplit))
            {
                continue;
            }

            if (!TinBoundaryEdgeRefiner.SplitEdgeConforming(mesh, triIdx, edgeToSplit, affectedTrisScratch, ref stats.TextureSampleEvaluations))
            {
                continue;
            }

            remainingResidualOps--;
            stats.ResidualRefinementOps++;
            activeCount = mesh.ActiveTriangleCount;

            for (int i = 0; i < affectedTrisScratch.Count; i++)
            {
                int child = affectedTrisScratch[i];
                if (!mesh.IsActive(child))
                {
                    continue;
                }

                StructuredTriangleEvaluator.EvaluateTriangle(
                    index,
                    mesh,
                    child,
                    absHeight,
                    globalBaseAllow,
                    options,
                    cellComponentMap,
                    mapIx0,
                    mapIy0,
                    haloScratch,
                    cellScratch,
                    ref stats);

                if (mesh.GetKind(child) == TextureDemandKind.Uncertified)
                {
                    StructuredTriangleEvaluator.EnqueueIfSplittable(mesh, child, options.MinSubTexelSpan, queue, ref nextGen);
                }
            }
        }

        if (periodicBoundaries)
        {
            var postSyncTris = new List<int>();
            TinBoundaryEdgeRefiner.SynchronizePeriodicBoundaries(mesh, postSyncTris, allowFlipBetweenConstant: false, ref stats.TextureSampleEvaluations);
            for (int i = 0; i < postSyncTris.Count; i++)
            {
                int child = postSyncTris[i];
                if (mesh.IsActive(child))
                {
                    StructuredTriangleEvaluator.EvaluateTriangle(
                        index,
                        mesh,
                        child,
                        absHeight,
                        globalBaseAllow,
                        options,
                        cellComponentMap,
                        mapIx0,
                        mapIy0,
                        haloScratch,
                        cellScratch,
                        ref stats);
                }
            }
        }

        // Compute honest dense observed residual for any remaining Uncertified triangles.
        for (int t = 0; t < mesh.TriangleCapacity; t++)
        {
            if (mesh.IsActive(t) && mesh.GetKind(t) == TextureDemandKind.Uncertified)
            {
                TinPslgAndGreedyRefiner.FinalizeUncertifiedResidual(mesh, t, field, height, ref stats.TextureSampleEvaluations);
            }
        }

        TinMeshExportAndLocate.ExportMesh(mesh, 
            out List<TextureDemandRegion> regions,
            out List<DemandMeshVertex> finalVertices,
            out List<DemandMeshTriangle> finalTriangles);

        buildWatch.Stop();
        if (!periodicBoundaries && finalTriangles.Count > options.MaxOutputTriangles)
        {
            return TextureGeometryDemand.ConstructTileDomain(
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
                index);
        }

        totalWatch.Stop();

        return StructuredTextureRegions.CreateResult(
            regions,
            finalVertices,
            finalTriangles,
            interiorCertifiedSites: 0,
            stats,
            analysisWatch.Elapsed.TotalMilliseconds,
            mergeWatch.Elapsed.TotalMilliseconds,
            buildWatch.Elapsed.TotalMilliseconds,
            totalWatch.Elapsed.TotalMilliseconds);
    }
}
