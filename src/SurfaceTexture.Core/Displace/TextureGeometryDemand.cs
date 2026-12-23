using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Upstream geometry-demand pre-analysis and conforming planar mesh constructor operating directly on
/// a processed <see cref="TextureField"/> without altering the target sampler <c>D(q)</c>.
/// </summary>
internal static class TextureGeometryDemand
{
    internal const double CatmullRomAffineFactor = 25.0 / 8.0;
    internal const double CoordClusterTolerance = 1e-12;
    internal const double OneSixth = 1.0 / 6.0;

    internal sealed class HaloScanScratch
    {
        internal int[] WrappedX = Array.Empty<int>();
        internal double[] FirstRowResiduals = Array.Empty<double>();

        internal void EnsureCapacity(int nx)
        {
            if (WrappedX.Length < nx)
            {
                int size = Math.Max(nx, Math.Max(64, WrappedX.Length * 2));
                WrappedX = new int[size];
                FirstRowResiduals = new double[size];
            }
        }
    }

    internal struct AnalysisStats
    {
        internal int InitialCellCount;
        internal int PyramidQueries;
        internal int AffineResidualChecks;
        internal int MaxTexelsScanned;
        internal int TotalHaloTexelsScanned;
        internal int TextureSampleEvaluations;
    }

    internal readonly record struct PendingDemandCell(
        double UMin,
        double UMax,
        double VMin,
        double VMax,
        double LocalAllowanceMm,
        double ObservedResidualMm,
        double UnresolvedDemandMm,
        bool SplitU,
        bool SplitV,
        double USplit,
        double VSplit);

    /// <summary>
    /// Evaluates the exact unwrapped 4x4 Catmull-Rom stencil-halo OLS affine certificate over
    /// <c>[uMin, uMax] x [vMin, vMax]</c> using <c>(25/8) * |height| * (r + epsFp) &lt;= errorAllowanceMm</c>.
    /// </summary>
    internal static AffineHaloCertificate EvaluateAffineHaloCertificate(
        TextureField field,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double errorAllowanceMm)
    {
        ArgumentNullException.ThrowIfNull(field);
        ValidateDomainBounds(uMin, uMax, vMin, vMax);
        ValidateHeightAndAllowance(height, errorAllowanceMm);

        var scratch = new HaloScanScratch();
        return DemandHaloCertificateEvaluator.EvaluateAffineHaloDirect(
            field,
            uMin,
            uMax,
            vMin,
            vMax,
            height,
            errorAllowanceMm,
            scratch,
            out _,
            out _);
    }

    /// <summary>
    /// Evaluates the indexed O(1) SAT OLS + RMS lower bound followed (only if RMS passes) by the
    /// exact halo infinity-norm residual scan using a reusable scratch buffer.
    /// </summary>
    internal static AffineHaloCertificate EvaluateAffineHaloCertificate(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double errorAllowanceMm)
    {
        ArgumentNullException.ThrowIfNull(index);
        ValidateDomainBounds(uMin, uMax, vMin, vMax);
        ValidateHeightAndAllowance(height, errorAllowanceMm);

        var scratch = new HaloScanScratch();
        return DemandHaloCertificateEvaluator.EvaluateAffineHaloIndexed(
            index,
            uMin,
            uMax,
            vMin,
            vMax,
            height,
            errorAllowanceMm,
            scratch,
            out _,
            out _);
    }

    /// <summary>
    /// Evaluates the indexed O(1) SAT OLS + RMS lower bound followed (only if RMS passes) by the
    /// exact halo infinity-norm residual scan, reusing a caller-owned <see cref="HaloScanScratch"/> so a
    /// per-solve loop allocates no scratch per triangle. Bit-identical to the allocating overload.
    /// </summary>
    internal static AffineHaloCertificate EvaluateAffineHaloCertificate(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double errorAllowanceMm,
        HaloScanScratch scratch)
    {
        ArgumentNullException.ThrowIfNull(index);
        ArgumentNullException.ThrowIfNull(scratch);
        ValidateDomainBounds(uMin, uMax, vMin, vMax);
        ValidateHeightAndAllowance(height, errorAllowanceMm);

        return DemandHaloCertificateEvaluator.EvaluateAffineHaloIndexed(
            index,
            uMin,
            uMax,
            vMin,
            vMax,
            height,
            errorAllowanceMm,
            scratch,
            out _,
            out _);
    }

    /// <summary>
    /// Evaluates the exact clamped (3, 3) Catmull-Rom Bernstein control-net certificate on a single
    /// smooth sub-texel patch strictly inside one 2x2 texel cell (never straddling a texel-center C2 seam).
    /// </summary>
    internal static LocalPolynomialCertificate EvaluateLocalPolynomialCertificate(
        TextureField field,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double errorAllowanceMm)
    {
        ArgumentNullException.ThrowIfNull(field);
        ValidateDomainBounds(uMin, uMax, vMin, vMax);
        ValidateHeightAndAllowance(height, errorAllowanceMm);

        if (!DemandHaloCertificateEvaluator.TryResolveSinglePatchCell(field, index: null, uMin, uMax, vMin, vMax, out long ix0, out long iy0, out double a0, out double a1, out double b0, out double b1))
        {
            throw new ArgumentException("LocalPolynomial evaluation requires [uMin, uMax] x [vMin, vMax] to lie inside a single 2x2 Catmull-Rom cell.", nameof(uMin));
        }

        int dummyEvals = 0;
        return DemandBernsteinEvaluator.EvaluateLocalPolynomialBernstein(
            field,
            uMin,
            uMax,
            vMin,
            vMax,
            ix0,
            iy0,
            a0,
            a1,
            b0,
            b1,
            height,
            errorAllowanceMm,
            ref dummyEvals);
    }

    /// <summary>
    /// Computes an exact continuous upper bound in millimeters on
    /// <c>sup_{t in [0,1]} |height * (f((1-t)*coordA + t*coordB) - ((1-t)*f(coordA) + t*f(coordB)))|</c>
    /// for a 1D slice of a locally clamped Catmull-Rom <see cref="TextureField"/> when the orthogonal axis is
    /// already proven bit-uniform on the Catmull-Rom support halo.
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
        CanonicalPeriodicMotifCache? canonicalMotifCache = null)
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
                field,
                placement,
                neutral,
                height,
                errorAllowanceMm,
                uMin,
                uMax,
                vMin,
                vMax,
                resolvedOptions,
                precomputedIndex,
                canonicalMotifCache);
        }

        // Rotated box: cover the physical rectangle in tile space, build conforming mesh, then clip conforming edges.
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
            canonicalMotifCache);

        var clipWatch = Stopwatch.StartNew();
        int evalCount = tileMesh.Metrics.TextureSampleEvaluations;
        DemandPhysicalBoxClipper.ClipMeshToPhysicalBox(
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

        int interiorCertifiedSites = DemandRegionMergerAndMesher.CountInteriorSitesOnCertifiedRegions(
            tileMesh.Regions,
            clippedVertices,
            isTileDomain: false,
            xMin,
            xMax,
            yMin,
            yMax);

        DemandMeshMetrics m = tileMesh.Metrics;
        var updatedMetrics = m with
        {
            FinalVertexCount = clippedVertices.Count,
            FinalTriangleCount = clippedTriangles.Count,
            InteriorTextureSitesOnCertifiedRegions = interiorCertifiedSites,
            TextureSampleEvaluations = evalCount,
            ConstructionElapsedMs = m.ConstructionElapsedMs + clipWatch.Elapsed.TotalMilliseconds,
            TotalElapsedMs = m.TotalElapsedMs + clipWatch.Elapsed.TotalMilliseconds,
        };

        return new DemandMeshResult(tileMesh.Regions, clippedVertices, clippedTriangles, updatedMetrics);
    }

    internal static DemandMeshResult CreateResult(
        IReadOnlyList<TextureDemandRegion> regions,
        IReadOnlyList<DemandMeshVertex> vertices,
        IReadOnlyList<DemandMeshTriangle> triangles,
        int interiorCertifiedSites,
        AnalysisStats stats,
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
            ResidualRefinementOps: 0,
            maxCertifiedBound,
            maxObservedResidual,
            maxUnresolvedDemand,
            analysisElapsedMs,
            mergeElapsedMs,
            constructionElapsedMs,
            totalElapsedMs);

        return new DemandMeshResult(regions, vertices, triangles, metrics);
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

    internal static void ValidateOptions(DemandConstructionOptions options)
    {
        if (options.MaxLeafRegions <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(options), options.MaxLeafRegions, "MaxLeafRegions must be greater than zero.");
        }

        if (options.RelativeFeatureAllowanceFraction is { } relFrac &&
            (!double.IsFinite(relFrac) || relFrac <= 0.0 || relFrac > 1.0))
        {
            throw new ArgumentOutOfRangeException(nameof(options), options.RelativeFeatureAllowanceFraction, "RelativeFeatureAllowanceFraction must be in (0, 1].");
        }

        if (!double.IsFinite(options.MinSubTexelSpan) ||
            options.MinSubTexelSpan <= 0.0 ||
            options.MinSubTexelSpan > 1.0)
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
        CanonicalPeriodicMotifCache? canonicalMotifCache = null) =>
        DemandTileDomainBuilder.ConstructTileDomain(field, placement, neutral, height, errorAllowanceMm,
            uMin, uMax, vMin, vMax, options, precomputedIndex, canonicalMotifCache);

}
