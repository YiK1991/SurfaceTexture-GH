using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Directional G02B subdomain construction and result assembly.</summary>
internal static class DirectionalSubdomainBuilder
{
    internal static void ConstructSubdomainG02B(
        DemandFieldIndex index,
        DirectionalTensorGrid.TensorGrid tensorGrid,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double globalBaseAllow,
        DirectionalDemandOptions options,
        int maxOutputTriBudget,
        int maxTinTriangles,
        double domUMin,
        double domUMax,
        double domVMin,
        double domVMax,
        bool periodicBoundaries,
        out List<TextureDemandRegion> regions,
        out List<DemandMeshVertex> vertices,
        out List<DemandMeshTriangle> triangles,
        out int interiorCertifiedSites,
        ref DirectionalTensorGrid.DirectionalBuildStats stats,
        out double analysisMs,
        out double buildMs)
    {
        var aWatch = Stopwatch.StartNew();
        tensorGrid.SummarizeBlock(
            domUMin,
            domUMax,
            domVMin,
            domVMax,
            out double blockCoh,
            out double meanCoh,
            out double lowCohFrac,
            out double nx,
            out double ny,
            out _);

        double texelU = (domUMax - domUMin) * index.Width;
        double texelV = (domVMax - domVMin) * index.Height;

        // 1. Pure rank-1 straight fast path: bypass >160-texel artificial block splitting completely.
        if (texelU >= 4.0 &&
            texelV >= 4.0 &&
            blockCoh >= options.CoherenceThreshold &&
            meanCoh >= options.CoherenceThreshold &&
            lowCohFrac < 0.03)
        {
            double localAllow = index.ComputeLocalEffectiveAllowance(
                domUMin,
                domUMax,
                domVMin,
                domVMax,
                Math.Abs(height),
                globalBaseAllow,
                options.RelativeFeatureAllowanceFraction);
            var straightPolygons = new List<DirectionalTensorGrid.BlockPolygon>();
            var probeStats = stats;
            if (DirectionalStraightBlockBuilder.TryBuildStraightDirectionalBlock(
                    index,
                    tensorGrid,
                    height,
                    localAllow,
                    options,
                    Math.Min(options.MaxLeafRegions, Math.Max(8, maxOutputTriBudget)),
                    domUMin,
                    domUMax,
                    domVMin,
                    domVMax,
                    nx,
                    ny,
                    straightPolygons,
                    ref probeStats) &&
                straightPolygons.Count > 0)
            {
                stats = probeStats;
                aWatch.Stop();
                analysisMs = aWatch.Elapsed.TotalMilliseconds;
                var bWatch = Stopwatch.StartNew();
                DirectionalPolygonMesher.BuildConformingPolygonMesh(
                    index,
                    placement,
                    neutral,
                    height,
                    straightPolygons,
                    domUMin,
                    domUMax,
                    domVMin,
                    domVMax,
                    out regions,
                    out vertices,
                    out triangles,
                    out interiorCertifiedSites,
                    ref stats,
                    periodicBoundaries);
                bWatch.Stop();
                buildMs = bWatch.Elapsed.TotalMilliseconds;
                return;
            }
            stats.SampleEvaluations = probeStats.SampleEvaluations;
        }

        // 2. Pure low-coherence isotropic domains reuse shared StructuredTextureRegions.
        if (meanCoh < options.CurvedLocalCoherenceThreshold &&
            blockCoh < options.CoherenceThreshold &&
            lowCohFrac >= 0.35)
        {
            aWatch.Stop();
            analysisMs = aWatch.Elapsed.TotalMilliseconds;
            var bWatch = Stopwatch.StartNew();
            DemandConstructionOptions isoOptions = DirectionalTextureRegions.ToDemandOptions(options) with
            {
                MaxOutputTriangles = Math.Min(options.MaxOutputTriangles, Math.Max(2, maxOutputTriBudget)),
            };
            DemandMeshResult isoResult = StructuredTextureRegions.ConstructTileDomain(
                index.Field,
                placement,
                neutral,
                height,
                errorAllowanceMm,
                domUMin,
                domUMax,
                domVMin,
                domVMax,
                isoOptions,
                precomputedIndex: index,
                periodicBoundaries: periodicBoundaries);
            bWatch.Stop();
            buildMs = bWatch.Elapsed.TotalMilliseconds;

            regions = new List<TextureDemandRegion>(isoResult.Regions);
            vertices = new List<DemandMeshVertex>(isoResult.Vertices);
            triangles = new List<DemandMeshTriangle>(isoResult.Triangles);
            interiorCertifiedSites = isoResult.Metrics.InteriorTextureSitesOnCertifiedRegions;
            stats.IsotropicFallbackBlockCount = Math.Max(1, stats.IsotropicFallbackBlockCount + 1);
            stats.SampleEvaluations += isoResult.Metrics.TextureSampleEvaluations;
            stats.ResidualRefinementOps += isoResult.Metrics.ResidualRefinementOps;
            stats.TinStop |= isoResult.Metrics.TinStop;
            return;
        }

        // 3. Continuous non-straight directional/mixed TIN on shared DataDependentTinMesh.
        AccumulateMacroTensorBlockStats(tensorGrid, options, domUMin, domUMax, domVMin, domVMax, ref stats);
        if (stats.DirectionalBlockCount == 0 && (blockCoh >= options.CoherenceThreshold || meanCoh >= options.CurvedLocalCoherenceThreshold))
        {
            stats.DirectionalBlockCount = 1;
        }
        aWatch.Stop();
        analysisMs = aWatch.Elapsed.TotalMilliseconds;

        var tinWatch = Stopwatch.StartNew();
        int initialCols = 1;
        int initialRows = 1;
        if (texelU > 192.0 || texelV > 192.0)
        {
            double targetAllowMm = 0.96 * Math.Max(1e-7, errorAllowanceMm);
            if (!DataDependentTinMesh.HasSparseActiveCells(index.Field, Math.Abs(height), targetAllowMm, domUMin, domUMax, domVMin, domVMax))
            {
                if (blockCoh >= options.CoherenceThreshold)
                {
                    double tx = Math.Abs(ny);
                    double ty = Math.Abs(nx);
                    if (tx >= ty)
                    {
                        initialCols = Math.Clamp((int)Math.Round(texelU / 64.0), 8, 32);
                        initialRows = Math.Clamp((int)Math.Round(texelV / 16.0), 8, 96);
                    }
                    else
                    {
                        initialCols = Math.Clamp((int)Math.Round(texelU / 16.0), 8, 96);
                        initialRows = Math.Clamp((int)Math.Round(texelV / 64.0), 8, 32);
                    }
                }
                else
                {
                    initialCols = Math.Clamp((int)Math.Round(texelU / 48.0), 6, 32);
                    initialRows = Math.Clamp((int)Math.Round(texelV / 48.0), 6, 32);
                }
            }
        }

        int remainingOps = options.MaxResidualRefinementOps is { } explicitOps
            ? Math.Max(0, explicitOps - stats.ResidualRefinementOps)
            : maxTinTriangles;
        TinGreedyEntryAndScanline.BuildGreedyDataDependentTinMesh(
            index,
            placement,
            neutral,
            height,
            globalBaseAllow,
            options.RelativeFeatureAllowanceFraction,
            options.MinSubTexelSpan,
            maxTinTriangles,
            domUMin,
            domUMax,
            domVMin,
            domVMax,
            periodicBoundaries,
            initialCols,
            initialRows,
            remainingOps,
            out regions,
            out vertices,
            out triangles,
            out int evals,
            out _,
            out int actualOps,
            out TinStopReason tinStop,
            directUvSampling: true);
        tinWatch.Stop();
        buildMs = tinWatch.Elapsed.TotalMilliseconds;

        interiorCertifiedSites = 0;
        stats.SampleEvaluations += evals;
        stats.ResidualRefinementOps += actualOps;
        stats.TinStop |= tinStop;
    }

    internal static void AccumulateMacroTensorBlockStats(
        DirectionalTensorGrid.TensorGrid tensorGrid,
        DirectionalDemandOptions options,
        double domUMin,
        double domUMax,
        double domVMin,
        double domVMax,
        ref DirectionalTensorGrid.DirectionalBuildStats stats)
    {
        const int maxGridDim = 8;
        int nxCells = Math.Clamp((int)Math.Ceiling((domUMax - domUMin) * maxGridDim), 1, maxGridDim);
        int nyCells = Math.Clamp((int)Math.Ceiling((domVMax - domVMin) * maxGridDim), 1, maxGridDim);
        double du = (domUMax - domUMin) / nxCells;
        double dv = (domVMax - domVMin) / nyCells;
        for (int iy = 0; iy < nyCells; iy++)
        {
            double v0 = domVMin + (iy * dv);
            double v1 = iy == nyCells - 1 ? domVMax : domVMin + ((iy + 1) * dv);
            for (int ix = 0; ix < nxCells; ix++)
            {
                double u0 = domUMin + (ix * du);
                double u1 = ix == nxCells - 1 ? domUMax : domUMin + ((ix + 1) * du);
                tensorGrid.SummarizeBlock(u0, u1, v0, v1, out double bCoh, out double mCoh, out double lowFrac, out _, out _, out _);
                if (bCoh >= options.CoherenceThreshold || (mCoh >= options.CurvedLocalCoherenceThreshold && lowFrac < 0.25))
                {
                    stats.DirectionalBlockCount++;
                }
                else
                {
                    stats.IsotropicFallbackBlockCount++;
                }
            }
        }
    }


    internal static DemandMeshResult CreateResult(
        List<TextureDemandRegion> regions,
        List<DemandMeshVertex> vertices,
        List<DemandMeshTriangle> triangles,
        int interiorCertifiedSites,
        DirectionalTensorGrid.DirectionalBuildStats stats,
        double analysisMs,
        double buildMs,
        double totalMs)
    {
        int constantCount = 0;
        int affineCount = 0;
        int polyCount = 0;
        int uncertifiedCount = 0;
        double maxCert = 0.0;
        double maxObs = 0.0;
        double maxUnres = 0.0;

        for (int i = 0; i < regions.Count; i++)
        {
            TextureDemandRegion r = regions[i];
            switch (r.Kind)
            {
                case TextureDemandKind.Constant: constantCount++; break;
                case TextureDemandKind.Affine: affineCount++; break;
                case TextureDemandKind.LocalPolynomial: polyCount++; break;
                default: uncertifiedCount++; break;
            }

            if (r.Kind != TextureDemandKind.Uncertified && r.CertifiedBoundMm > maxCert) maxCert = r.CertifiedBoundMm;
            if (r.ObservedResidualMm > maxObs) maxObs = r.ObservedResidualMm;
            if (r.UnresolvedDemandMm > maxUnres) maxUnres = r.UnresolvedDemandMm;
        }

        var metrics = new DemandMeshMetrics(
            regions.Count,
            regions.Count,
            constantCount,
            affineCount,
            polyCount,
            uncertifiedCount,
            vertices.Count,
            triangles.Count,
            interiorCertifiedSites,
            stats.PyramidQueries,
            stats.AffineResidualChecks,
            stats.MaxTexelsScanned,
            stats.TotalHaloTexelsScanned,
            stats.SampleEvaluations,
            stats.ResidualRefinementOps,
            maxCert,
            maxObs,
            maxUnres,
            analysisMs,
            MergeElapsedMs: 0.0,
            buildMs,
            totalMs)
        {
            TinStop = stats.TinStop,
        };

        return new DemandMeshResult(regions, vertices, triangles, metrics);
    }

    internal static double ComputeMeanAspectRatio(DemandMeshResult mesh)
    {
        if (mesh.Triangles.Count == 0) return 1.0;
        double sum = 0.0;
        for (int i = 0; i < mesh.Triangles.Count; i++)
        {
            DemandMeshTriangle t = mesh.Triangles[i];
            DemandMeshVertex a = mesh.Vertices[t.A];
            DemandMeshVertex b = mesh.Vertices[t.B];
            DemandMeshVertex c = mesh.Vertices[t.C];

            double l0 = Math.Sqrt(((b.X - a.X) * (b.X - a.X)) + ((b.Y - a.Y) * (b.Y - a.Y)));
            double l1 = Math.Sqrt(((c.X - b.X) * (c.X - b.X)) + ((c.Y - b.Y) * (c.Y - b.Y)));
            double l2 = Math.Sqrt(((a.X - c.X) * (a.X - c.X)) + ((a.Y - c.Y) * (a.Y - c.Y)));
            double maxEdge = Math.Max(l0, Math.Max(l1, l2));
            double area2 = Math.Abs(((b.X - a.X) * (c.Y - a.Y)) - ((b.Y - a.Y) * (c.X - a.X)));
            double altitude = maxEdge > 1e-18 ? area2 / maxEdge : 0.0;
            double aspect = altitude > 1e-18 ? maxEdge / altitude : 1.0;
            sum += Math.Min(aspect, 1000.0);
        }

        return sum / mesh.Triangles.Count;
    }
}
