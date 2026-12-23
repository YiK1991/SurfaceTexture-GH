using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Structured 2D texture-region demand meshing with conservative cross-bevel certification and conforming refinement.</summary>
internal static class StructuredTextureRegions
{
    internal const double CatmullRomAffineFactor = 25.0 / 8.0;

    internal struct EvalStats
    {
        internal int InitialCellCount;
        internal int PyramidQueries;
        internal int AffineResidualChecks;
        internal int MaxTexelsScanned;
        internal int TotalHaloTexelsScanned;
        internal int TextureSampleEvaluations;
        internal int ResidualRefinementOps;
        internal TinStopReason TinStop;
    }

    /// <summary>
    /// Constructs a strictly conforming 2D structured demand mesh over <c>[uMin, uMax] x [vMin, vMax]</c>.
    /// </summary>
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
        bool periodicBoundaries = false,
        CanonicalPeriodicMotifCache? canonicalMotifCache = null,
        bool enablePostDrainSubCellPolish = false)
    {
        ArgumentNullException.ThrowIfNull(field);
        ValidateNeutral(neutral);
        ValidateDomainBounds(uMin, uMax, vMin, vMax);
        ValidateHeightAndAllowance(height, errorAllowanceMm);
        DemandConstructionOptions resolvedOptions = options ?? DemandConstructionOptions.Default;
        ValidateOptions(resolvedOptions);
        DemandFieldIndex.ValidateForField(precomputedIndex, field, nameof(precomputedIndex));

        var totalWatch = Stopwatch.StartNew();
        var analysisWatch = Stopwatch.StartNew();
        var stats = new EvalStats();

        if (height == 0.0)
        {
            analysisWatch.Stop();
            var buildWatch = Stopwatch.StartNew();
            DemandMeshResult zeroResult = BuildSingleRegionQuad(
                field,
                placement,
                neutral,
                height: 0.0,
                uMin,
                uMax,
                vMin,
                vMax,
                boundMm: 0.0,
                observedMm: 0.0,
                ref stats,
                analysisWatch.Elapsed.TotalMilliseconds,
                buildWatch);
            totalWatch.Stop();
            return WithTotalElapsed(zeroResult, totalWatch.Elapsed.TotalMilliseconds);
        }

        double absHeight = Math.Abs(height);
        double globalAmplitude;
        if (precomputedIndex is not null)
        {
            globalAmplitude = precomputedIndex.GlobalAmplitude;
        }
        else
        {
            field.SampleRepeatRange(0.0, 1.0, 0.0, 1.0, out double fullMin, out double fullMax);
            globalAmplitude = Math.Max(0.0, fullMax - fullMin);
        }

        double globalBaseAllow = DemandFieldIndex.ComputeGlobalBaseAllowance(
            globalAmplitude,
            absHeight,
            errorAllowanceMm,
            resolvedOptions.RelativeFeatureAllowanceFraction);

        // Global O(1) constant fast-path before allocating DemandFieldIndex.
        stats.PyramidQueries++;
        field.SampleRepeatRangeExact(uMin, uMax, vMin, vMax, out double gMin, out double gMax, out _);
        double globalRangeMm = absHeight * Math.Max(0.0, gMax - gMin);
        if (globalRangeMm <= globalBaseAllow)
        {
            analysisWatch.Stop();
            var buildWatch = Stopwatch.StartNew();
            DemandMeshResult constResult = BuildSingleRegionQuad(
                field,
                placement,
                neutral,
                height,
                uMin,
                uMax,
                vMin,
                vMax,
                boundMm: globalRangeMm,
                observedMm: globalRangeMm,
                ref stats,
                analysisWatch.Elapsed.TotalMilliseconds,
                buildWatch);
            totalWatch.Stop();
            return WithTotalElapsed(constResult, totalWatch.Elapsed.TotalMilliseconds);
        }

        DemandFieldIndex index = precomputedIndex ?? new DemandFieldIndex(field);

        bool spansMultipleTiles = (uMax - uMin) > 1.0 + 1e-12 || (vMax - vMin) > 1.0 + 1e-12;
        bool isCachedUnitPeriodic = canonicalMotifCache is not null &&
            Math.Abs((uMax - uMin) - 1.0) <= 1e-9 &&
            Math.Abs((vMax - vMin) - 1.0) <= 1e-9;
        if (spansMultipleTiles || isCachedUnitPeriodic)
        {
            DemandMeshResult multiResult = StructuredTileDomainBuilder.ConstructMultiPeriodTileDomain(
                index,
                placement,
                neutral,
                height,
                errorAllowanceMm,
                globalBaseAllow,
                uMin,
                uMax,
                vMin,
                vMax,
                resolvedOptions,
                ref stats,
                analysisWatch,
                totalWatch,
                canonicalMotifCache,
                enablePostDrainSubCellPolish);
            return multiResult;
        }

        bool effectivePeriodic = periodicBoundaries &&
            Math.Abs((uMax - uMin) - 1.0) <= 1e-9 &&
            Math.Abs((vMax - vMin) - 1.0) <= 1e-9;
        DemandMeshResult singleResult = StructuredTileDomainBuilder.ConstructSingleSpanTileDomain(
            index,
            placement,
            neutral,
            height,
            errorAllowanceMm,
            globalBaseAllow,
            uMin,
            uMax,
            vMin,
            vMax,
            resolvedOptions,
            periodicBoundaries: effectivePeriodic,
            ref stats,
            analysisWatch,
            totalWatch,
            enablePostDrainSubCellPolish: enablePostDrainSubCellPolish);
        return singleResult;
    }

    /// <summary>
    /// Constructs a strictly conforming 2D structured demand mesh over physical box <c>[xMin, xMax] x [yMin, yMax]</c>,
    /// supporting non-isotropic periods, offsets, and arbitrary rotation angles.
    /// </summary>
    internal static DemandMeshResult ConstructPlanarBox(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double xMin,
        double xMax,
        double yMin,
        double yMax,
        DemandConstructionOptions? options = null,
        DemandFieldIndex? precomputedIndex = null,
        bool enablePostDrainSubCellPolish = false)
    {
        ArgumentNullException.ThrowIfNull(field);
        ValidateNeutral(neutral);
        ValidateDomainBounds(xMin, xMax, yMin, yMax);
        ValidateHeightAndAllowance(height, errorAllowanceMm);
        DemandConstructionOptions resolvedOptions = options ?? DemandConstructionOptions.Default;
        ValidateOptions(resolvedOptions);
        DemandFieldIndex.ValidateForField(precomputedIndex, field, nameof(precomputedIndex));

        if (placement.RotationRadians == 0.0)
        {
            (double uMin, double vMin) = TextureGeometryMapping.PhysicalToTile(placement, xMin, yMin);
            (double uMax, double vMax) = TextureGeometryMapping.PhysicalToTile(placement, xMax, yMax);
            return ConstructTileDomain(
                field, placement, neutral, height, errorAllowanceMm,
                uMin, uMax, vMin, vMax, resolvedOptions, precomputedIndex,
                enablePostDrainSubCellPolish: enablePostDrainSubCellPolish);
        }

        (double u00, double v00) = TextureGeometryMapping.PhysicalToTile(placement, xMin, yMin);
        (double u10, double v10) = TextureGeometryMapping.PhysicalToTile(placement, xMax, yMin);
        (double u11, double v11) = TextureGeometryMapping.PhysicalToTile(placement, xMax, yMax);
        (double u01, double v01) = TextureGeometryMapping.PhysicalToTile(placement, xMin, yMax);
        double uMinBox = Math.Min(Math.Min(u00, u10), Math.Min(u11, u01));
        double uMaxBox = Math.Max(Math.Max(u00, u10), Math.Max(u11, u01));
        double vMinBox = Math.Min(Math.Min(v00, v10), Math.Min(v11, v01));
        double vMaxBox = Math.Max(Math.Max(v00, v10), Math.Max(v11, v01));

        var totalWatch = Stopwatch.StartNew();
        DemandMeshResult tileMesh = ConstructTileDomain(
            field,
            placement,
            neutral,
            height,
            errorAllowanceMm,
            uMinBox,
            uMaxBox,
            vMinBox,
            vMaxBox,
            resolvedOptions,
            precomputedIndex,
            enablePostDrainSubCellPolish: enablePostDrainSubCellPolish);

        var clipWatch = Stopwatch.StartNew();
        int evalCount = tileMesh.Metrics.TextureSampleEvaluations;
        DemandIndexedTriangleClipper.ClipMeshToPhysicalBox(
            field,
            placement,
            neutral,
            height,
            xMin,
            xMax,
            yMin,
            yMax,
            tileMesh.Vertices,
            tileMesh.Triangles,
            out List<DemandMeshVertex> clippedVertices,
            out List<DemandMeshTriangle> clippedTriangles,
            ref evalCount);
        clipWatch.Stop();
        totalWatch.Stop();

        DemandMeshMetrics m = tileMesh.Metrics;
        var updatedMetrics = m with
        {
            FinalVertexCount = clippedVertices.Count,
            FinalTriangleCount = clippedTriangles.Count,
            InteriorTextureSitesOnCertifiedRegions = 0,
            TextureSampleEvaluations = evalCount,
            ConstructionElapsedMs = m.ConstructionElapsedMs + clipWatch.Elapsed.TotalMilliseconds,
            TotalElapsedMs = m.TotalElapsedMs + clipWatch.Elapsed.TotalMilliseconds,
        };

        return new DemandMeshResult(tileMesh.Regions, clippedVertices, clippedTriangles, updatedMetrics);
    }

    internal static bool ShouldUseDataDependentTin(
        TextureField field,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double xDomMin,
        double xDomMax,
        double yDomMin,
        double yDomMax,
        double absHeight,
        double globalBaseAllow)
    {
        double spanX = xDomMax - xDomMin;
        double spanY = yDomMax - yDomMin;
        if (absHeight <= 1e-15 ||
            (uMax - uMin) < 1.0 - 1e-9 ||
            (vMax - vMin) < 1.0 - 1e-9 ||
            (spanX <= 128.0 && spanY <= 128.0) ||
            (spanX * spanY) <= 40_000.0)
        {
            return false;
        }

        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;
        long ixStart = (long)Math.Floor(xDomMin - 1e-9);
        long ixEnd = (long)Math.Ceiling(xDomMax + 1e-9);
        long iyStart = (long)Math.Floor(yDomMin - 1e-9);
        long iyEnd = (long)Math.Ceiling(yDomMax + 1e-9);
        int cw = (int)(ixEnd - ixStart);
        int ch = (int)(iyEnd - iyStart);
        if (cw <= 0 || ch <= 0)
        {
            return false;
        }

        double flatCellTolNorm = Math.Min(0.12, (0.65 * globalBaseAllow) / Math.Max(1e-12, absHeight));
        const int DenseNonFlatCellThreshold = 4096;
        int nonFlatCells = 0;

        for (int cy = 0; cy < ch; cy++)
        {
            int y0 = WrapIndex(iyStart + cy, h) * w;
            int y1 = WrapIndex(iyStart + cy + 1L, h) * w;
            for (int cx = 0; cx < cw; cx++)
            {
                int x0 = WrapIndex(ixStart + cx, w);
                int x1 = WrapIndex(ixStart + cx + 1L, w);
                double s00 = samples[y0 + x0];
                double s10 = samples[y0 + x1];
                double s01 = samples[y1 + x0];
                double s11 = samples[y1 + x1];
                double lo = Math.Min(Math.Min(s00, s10), Math.Min(s01, s11));
                double hi = Math.Max(Math.Max(s00, s10), Math.Max(s01, s11));
                if ((hi - lo) > flatCellTolNorm && ++nonFlatCells > DenseNonFlatCellThreshold)
                {
                    return true;
                }
            }
        }

        return false;
    }

    internal static DemandMeshResult BuildSingleRegionQuad(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double boundMm,
        double observedMm,
        ref EvalStats stats,
        double analysisElapsedMs,
        Stopwatch buildWatch)
    {
        double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        var regions = new List<TextureDemandRegion>
        {
            new(uMin, uMax, vMin, vMax, TextureDemandKind.Constant, boundMm, Math.Min(boundMm, observedMm), 0.0),
        };

        (double u, double v)[] corners =
        {
            (uMin, vMin),
            (uMax, vMin),
            (uMax, vMax),
            (uMin, vMax),
        };

        var vertices = new List<DemandMeshVertex>(4);
        for (int i = 0; i < 4; i++)
        {
            (double cu, double cv) = corners[i];
            (double px, double py) = TextureGeometryMapping.TileToPhysical(placement, cu, cv);
            double pz = 0.0;
            if (height != 0.0)
            {
                (double pu, double pv) = TextureGeometryMapping.PhysicalToTile(placement, px, py);
                double s = field.SampleRepeatSmooth(pu, pv);
                stats.TextureSampleEvaluations++;
                pz = height * (s - neutralShift);
            }

            vertices.Add(new DemandMeshVertex(px, py, pz, cu, cv));
        }

        var triangles = new List<DemandMeshTriangle>
        {
            new(0, 1, 2),
            new(0, 2, 3),
        };

        stats.InitialCellCount = 1;
        buildWatch.Stop();
        return CreateResult(
            regions,
            vertices,
            triangles,
            interiorCertifiedSites: 0,
            stats,
            analysisElapsedMs,
            mergeElapsedMs: 0.0,
            buildWatch.Elapsed.TotalMilliseconds,
            totalElapsedMs: 0.0);
    }

    internal static DemandMeshResult CreateResult(
        IReadOnlyList<TextureDemandRegion> regions,
        IReadOnlyList<DemandMeshVertex> vertices,
        IReadOnlyList<DemandMeshTriangle> triangles,
        int interiorCertifiedSites,
        EvalStats stats,
        double analysisElapsedMs,
        double mergeElapsedMs,
        double constructionElapsedMs,
        double totalElapsedMs)
    {
        int constantCount = 0;
        int affineCount = 0;
        int localPolyCount = 0;
        int uncertifiedCount = 0;
        double maxCertifiedBound = 0.0;
        double maxObservedResidual = 0.0;
        double maxUnresolvedDemand = 0.0;

        for (int i = 0; i < regions.Count; i++)
        {
            TextureDemandRegion r = regions[i];
            switch (r.Kind)
            {
                case TextureDemandKind.Constant:
                    constantCount++;
                    break;
                case TextureDemandKind.Affine:
                    affineCount++;
                    break;
                case TextureDemandKind.LocalPolynomial:
                    localPolyCount++;
                    break;
                default:
                    uncertifiedCount++;
                    break;
            }

            if (r.Kind != TextureDemandKind.Uncertified && r.CertifiedBoundMm > maxCertifiedBound)
            {
                maxCertifiedBound = r.CertifiedBoundMm;
            }

            if (r.ObservedResidualMm > maxObservedResidual)
            {
                maxObservedResidual = r.ObservedResidualMm;
            }

            if (r.UnresolvedDemandMm > maxUnresolvedDemand)
            {
                maxUnresolvedDemand = r.UnresolvedDemandMm;
            }
        }

        var metrics = new DemandMeshMetrics(
            stats.InitialCellCount,
            regions.Count,
            constantCount,
            affineCount,
            localPolyCount,
            uncertifiedCount,
            vertices.Count,
            triangles.Count,
            interiorCertifiedSites,
            stats.PyramidQueries,
            stats.AffineResidualChecks,
            stats.MaxTexelsScanned,
            stats.TotalHaloTexelsScanned,
            stats.TextureSampleEvaluations,
            stats.ResidualRefinementOps,
            maxCertifiedBound,
            maxObservedResidual,
            maxUnresolvedDemand,
            analysisElapsedMs,
            mergeElapsedMs,
            constructionElapsedMs,
            totalElapsedMs)
        {
            TinStop = stats.TinStop,
        };

        return new DemandMeshResult(regions, vertices, triangles, metrics);
    }

    internal static DemandMeshResult WithTotalElapsed(DemandMeshResult r, double totalMs) =>
        new(r.Regions, r.Vertices, r.Triangles, r.Metrics with { TotalElapsedMs = totalMs });

    internal static double Cross2D(Vec2 a, Vec2 b, Vec2 c) =>
        ((b.X - a.X) * (c.Y - a.Y)) - ((b.Y - a.Y) * (c.X - a.X));

    internal static int WrapIndex(long index, int length)
    {
        long wrapped = index % length;
        return (int)(wrapped < 0 ? wrapped + length : wrapped);
    }

    internal static void ValidateDomainBounds(double minA, double maxA, double minB, double maxB)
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

    internal static void ValidateHeightAndAllowance(double height, double errorAllowanceMm)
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

    internal static void ValidateNeutral(TextureNeutral neutral)
    {
        if (neutral != TextureNeutral.Black && neutral != TextureNeutral.MidGray)
        {
            throw new ArgumentOutOfRangeException(nameof(neutral), neutral, "Unsupported neutral basis.");
        }
    }

    internal static void ValidateOptions(DemandConstructionOptions options) =>
        TextureGeometryDemand.ValidateOptions(options);
}
