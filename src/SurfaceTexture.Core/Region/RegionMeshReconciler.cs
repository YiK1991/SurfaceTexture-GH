using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

internal enum DemandRegionFamily
{
    Isotropic = 0,
    Directional = 1,
    Structured2D = 2,
    Mixed = 3,
}

internal readonly record struct ReconciledPatch(
    DemandRegionFamily Family,
    double UMin,
    double UMax,
    double VMin,
    double VMax,
    DemandMeshResult Mesh);

internal readonly record struct ReconciledFamilyBreakdown(
    int IsotropicPatchCount,
    int DirectionalPatchCount,
    int Structured2DPatchCount,
    int StitchedSeamSplitCount,
    int WeldedVertexCount);

internal sealed class ReconciledDemandResult
{
    internal ReconciledDemandResult(
        DemandMeshResult mesh,
        DemandRegionFamily primaryFamily,
        ReconciledFamilyBreakdown breakdown,
        DirectionalTensorStats? directionalStats)
    {
        Mesh = mesh;
        PrimaryFamily = primaryFamily;
        Breakdown = breakdown;
        DirectionalStats = directionalStats;
    }

    internal DemandMeshResult Mesh { get; }

    internal DemandRegionFamily PrimaryFamily { get; }

    internal ReconciledFamilyBreakdown Breakdown { get; }

    internal DirectionalTensorStats? DirectionalStats { get; }
}

/// <summary>
/// Unified G2d geometric demand orchestrator composing <see cref="TextureGeometryDemand"/> (G2a),
/// <see cref="DirectionalTextureRegions"/> (G2b), and <see cref="StructuredTextureRegions"/> (G2c)
/// with fast signal-based family routing, cross-family conforming seam stitching, and zero-T-junction
/// rotated physical box clipping.
/// </summary>
internal static class RegionMeshReconciler
{
    internal static DemandRegionFamily ClassifyDomainSignals(
        TextureField field,
        SpatialProjectionPlacement placement,
        double uMin = 0.0,
        double uMax = 1.0,
        double vMin = 0.0,
        double vMax = 1.0)
    {
        ArgumentNullException.ThrowIfNull(field);
        TextureGeometryDemand.ValidateDomainBounds(uMin, uMax, vMin, vMax);
        List<RegionDomainRouter.PatchSpec> specs = RegionDomainRouter.AnalyzeDomainRoute(field, uMin, uMax, vMin, vMax);
        if (specs.Count == 1)
        {
            return specs[0].Family;
        }

        DemandRegionFamily first = specs[0].Family;
        for (int i = 1; i < specs.Count; i++)
        {
            if (specs[i].Family != first)
            {
                return DemandRegionFamily.Mixed;
            }
        }

        return first;
    }

    internal static ReconciledDemandResult StripGeometryKeepMetrics(ReconciledDemandResult source) =>
        new(
            new DemandMeshResult(
                Array.Empty<TextureDemandRegion>(),
                Array.Empty<DemandMeshVertex>(),
                Array.Empty<DemandMeshTriangle>(),
                source.Mesh.Metrics),
            source.PrimaryFamily,
            source.Breakdown,
            source.DirectionalStats);

    internal static ReconciledDemandResult ConstructTileDomain(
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
        DirectionalDemandOptions? directionalOptions = null,
        DemandFieldIndex? precomputedIndex = null,
        CanonicalPeriodicMotifCache? canonicalMotifCache = null,
        bool enablePostDrainSubCellPolish = false, bool enableExact1DStrips = false, bool exactBandSubChordSafe = false,
        DemandFieldIndex?[]? indexSink = null)
    {
        ArgumentNullException.ThrowIfNull(field);
        TextureGeometryDemand.ValidateNeutral(neutral);
        TextureGeometryDemand.ValidateDomainBounds(uMin, uMax, vMin, vMax);
        TextureGeometryDemand.ValidateHeightAndAllowance(height, errorAllowanceMm);
        DemandConstructionOptions resolvedOptions = options ?? DemandConstructionOptions.Default;
        TextureGeometryDemand.ValidateOptions(resolvedOptions);
        DemandFieldIndex.ValidateForField(precomputedIndex, field, nameof(precomputedIndex));
        DirectionalDemandOptions resolvedDir = directionalOptions ?? new DirectionalDemandOptions(
            MaxLeafRegions: resolvedOptions.MaxLeafRegions,
            RelativeFeatureAllowanceFraction: resolvedOptions.RelativeFeatureAllowanceFraction,
            MinSubTexelSpan: resolvedOptions.MinSubTexelSpan,
            MaxOutputTriangles: resolvedOptions.MaxOutputTriangles,
            MaxResidualRefinementOps: resolvedOptions.MaxResidualRefinementOps);

        var totalWatch = Stopwatch.StartNew();

        // O(1) root fast-path: zero height returns 2 triangles with zero texture evaluations.
        if (height == 0.0)
        {
            DemandMeshResult zero = TextureGeometryDemand.ConstructTileDomain(
                field, placement, neutral, height, errorAllowanceMm, uMin, uMax, vMin, vMax, resolvedOptions, precomputedIndex);
            totalWatch.Stop();
            return SinglePatchResult(DemandRegionFamily.Isotropic, zero, null, totalWatch.Elapsed.TotalMilliseconds);
        }

        double absHeight = Math.Abs(height);
        field.SampleRepeatRangeExact(uMin, uMax, vMin, vMax, out double minS, out double maxS, out _);
        double localRange = Math.Max(0.0, maxS - minS);
        if (localRange == 0.0)
        {
            DemandMeshResult constant = CellBernsteinTriangleBound.TryBuildCertifiedConstantQuad(field, placement, neutral, height, errorAllowanceMm, uMin, uMax, vMin, vMax)
                ?? TextureGeometryDemand.ConstructTileDomain(
                    field, placement, neutral, height, errorAllowanceMm, uMin, uMax, vMin, vMax, resolvedOptions, precomputedIndex);
            totalWatch.Stop();
            return SinglePatchResult(DemandRegionFamily.Isotropic, constant, null, totalWatch.Elapsed.TotalMilliseconds);
        }

        // Single pre-index constant authority: reuse the existing analysis gate instead of a second rule.
        if (precomputedIndex is null &&
            DemandRegionAnalyzer.CanFastCertifyConstantBeforeIndex(
                field, uMin, uMax, vMin, vMax, absHeight, errorAllowanceMm, resolvedOptions))
        {
            DemandMeshResult fastConst = TextureGeometryDemand.ConstructTileDomain(
                field, placement, neutral, height, errorAllowanceMm, uMin, uMax, vMin, vMax, resolvedOptions, precomputedIndex: null);
            totalWatch.Stop();
            return SinglePatchResult(DemandRegionFamily.Isotropic, fastConst, null, totalWatch.Elapsed.TotalMilliseconds);
        }

        DemandFieldIndex index = precomputedIndex ?? new DemandFieldIndex(field);
        if (indexSink is { Length: > 0 }) indexSink[0] = index;
        double globalBaseAllow = DemandFieldIndex.ComputeGlobalBaseAllowance(
            index.GlobalAmplitude,
            absHeight,
            errorAllowanceMm,
            resolvedOptions.RelativeFeatureAllowanceFraction);

        // O(1) root constant / single-tile affine short-circuit.
        if (absHeight * localRange <= globalBaseAllow)
        {
            DemandMeshResult flat = TextureGeometryDemand.ConstructTileDomain(field, placement, neutral, height, errorAllowanceMm, uMin, uMax, vMin, vMax, resolvedOptions, index);
            totalWatch.Stop(); return SinglePatchResult(DemandRegionFamily.Isotropic, flat, null, totalWatch.Elapsed.TotalMilliseconds);
        }
        if ((uMax - uMin) <= 1.5 && (vMax - vMin) <= 1.5)
        {
            AffineHaloCertificate rootAffine = TextureGeometryDemand.EvaluateAffineHaloCertificate(index, uMin, uMax, vMin, vMax, height, globalBaseAllow);
            if (rootAffine.Certified)
            {
                DemandMeshResult affine = TextureGeometryDemand.ConstructTileDomain(field, placement, neutral, height, errorAllowanceMm, uMin, uMax, vMin, vMax, resolvedOptions, index);
                totalWatch.Stop(); return SinglePatchResult(DemandRegionFamily.Isotropic, affine, null, totalWatch.Elapsed.TotalMilliseconds);
            }
        }
        bool subChordSafe = exactBandSubChordSafe || placement.RotationRadians != 0.0;
        if (enableExact1DStrips && Exact1DStripBuilder.TryConstructTileDomain(field, placement, neutral, height, globalBaseAllow, uMin, uMax, vMin, vMax, resolvedOptions, out DemandMeshResult? strip1D, out DirectionalTensorStats? stripStats, subChordSafe))
        { totalWatch.Stop(); return SinglePatchResult(DemandRegionFamily.Directional, strip1D!, stripStats, totalWatch.Elapsed.TotalMilliseconds); }
        if (enableExact1DStrips && Exact2DRectilinearGridBuilder.TryConstructTileDomain(field, placement, neutral, height, globalBaseAllow, uMin, uMax, vMin, vMax, resolvedOptions, subChordSafe, out DemandMeshResult? grid2D))
        { totalWatch.Stop(); return SinglePatchResult(DemandRegionFamily.Structured2D, grid2D!, null, totalWatch.Elapsed.TotalMilliseconds); }

        List<RegionDomainRouter.PatchSpec> route = RegionDomainRouter.AnalyzeDomainRoute(field, uMin, uMax, vMin, vMax);
        if (route.Count == 1)
        {
            RegionDomainRouter.PatchSpec spec = route[0];
            (DemandMeshResult mesh, DirectionalTensorStats? dirStats) = RunEngine(
                spec.Family, field, placement, neutral, height, errorAllowanceMm,
                spec.UMin, spec.UMax, spec.VMin, spec.VMax, resolvedOptions, resolvedDir, index, canonicalMotifCache,
                enablePostDrainSubCellPolish);
            totalWatch.Stop();
            return SinglePatchResult(spec.Family, mesh, dirStats, totalWatch.Elapsed.TotalMilliseconds);
        }

        var patches = new List<ReconciledPatch>(route.Count);
        DirectionalTensorStats? lastDirStats = null;
        for (int i = 0; i < route.Count; i++)
        {
            RegionDomainRouter.PatchSpec spec = route[i];
            (DemandMeshResult patchMesh, DirectionalTensorStats? dirStats) = RunEngine(
                spec.Family, field, placement, neutral, height, errorAllowanceMm,
                spec.UMin, spec.UMax, spec.VMin, spec.VMax, resolvedOptions, resolvedDir, index, canonicalMotifCache,
                enablePostDrainSubCellPolish);
            if (dirStats.HasValue)
            {
                lastDirStats = dirStats;
            }

            patches.Add(new ReconciledPatch(spec.Family, spec.UMin, spec.UMax, spec.VMin, spec.VMax, patchMesh));
        }

        ReconciledDemandResult reconciled = RegionPatchSeamStitcher.ReconcilePatches(
            field, placement, neutral, height, patches, uMin, uMax, vMin, vMax, lastDirStats);
        totalWatch.Stop();
        return WithUpdatedTotalElapsed(reconciled, totalWatch.Elapsed.TotalMilliseconds);
    }

    internal static ReconciledDemandResult ConstructPlanarBox(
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
        DirectionalDemandOptions? directionalOptions = null,
        DemandFieldIndex? precomputedIndex = null,
        CanonicalPeriodicMotifCache? canonicalMotifCache = null,
        bool enablePostDrainSubCellPolish = false, bool enableExact1DStrips = false, bool exactBandSubChordSafe = false)
    {
        ArgumentNullException.ThrowIfNull(field);
        TextureGeometryDemand.ValidateNeutral(neutral);
        TextureGeometryDemand.ValidateDomainBounds(xMin, xMax, yMin, yMax);
        TextureGeometryDemand.ValidateHeightAndAllowance(height, errorAllowanceMm);
        DemandConstructionOptions resolvedOptions = options ?? DemandConstructionOptions.Default;
        TextureGeometryDemand.ValidateOptions(resolvedOptions);
        DemandFieldIndex.ValidateForField(precomputedIndex, field, nameof(precomputedIndex));

        if (placement.RotationRadians == 0.0)
        {
            (double uMin, double vMin) = TextureGeometryMapping.PhysicalToTile(placement, xMin, yMin);
            (double uMax, double vMax) = TextureGeometryMapping.PhysicalToTile(placement, xMax, yMax);
            return ConstructTileDomain(
                field, placement, neutral, height, errorAllowanceMm,
                uMin, uMax, vMin, vMax, resolvedOptions, directionalOptions, precomputedIndex, canonicalMotifCache,
                enablePostDrainSubCellPolish, enableExact1DStrips, exactBandSubChordSafe);
        }

        (double u00, double v00) = TextureGeometryMapping.PhysicalToTile(placement, xMin, yMin);
        (double u10, double v10) = TextureGeometryMapping.PhysicalToTile(placement, xMax, yMin);
        (double u11, double v11) = TextureGeometryMapping.PhysicalToTile(placement, xMax, yMax);
        (double u01, double v01) = TextureGeometryMapping.PhysicalToTile(placement, xMin, yMax);
        double uMinBox = Math.Min(Math.Min(u00, u10), Math.Min(u11, u01));
        double uMaxBox = Math.Max(Math.Max(u00, u10), Math.Max(u11, u01));
        double vMinBox = Math.Min(Math.Min(v00, v10), Math.Min(v11, v01));
        double vMaxBox = Math.Max(Math.Max(v00, v10), Math.Max(v11, v01));

        // Proportional cover pad keeps rotated corners strictly inside tile mesh and clear of G2c 1e-11 border tolerance.
        double padU = 1e-5 * (uMaxBox - uMinBox);
        double padV = 1e-5 * (vMaxBox - vMinBox);

        var totalWatch = Stopwatch.StartNew();
        var tileIndexSink = new DemandFieldIndex?[1];
        ReconciledDemandResult tileResult = ConstructTileDomain(
            field, placement, neutral, height, errorAllowanceMm,
            uMinBox - padU, uMaxBox + padU, vMinBox - padV, vMaxBox + padV,
            resolvedOptions, directionalOptions, precomputedIndex, canonicalMotifCache,
            enablePostDrainSubCellPolish, enableExact1DStrips, exactBandSubChordSafe: true,
            indexSink: tileIndexSink);

        var clipWatch = Stopwatch.StartNew();
        DemandMeshResult tileMesh = tileResult.Mesh;
        int evalCount = tileMesh.Metrics.TextureSampleEvaluations;
        RegionPhysicalBoxClipper.ClipToPhysicalBoxConforming(
            field, placement, neutral, height, xMin, xMax, yMin, yMax,
            tileMesh.Vertices, tileMesh.Triangles,
            out List<DemandMeshVertex> clippedVertices, out List<DemandMeshTriangle> clippedTriangles,
            out List<bool> vertexClippedOrShifted, out List<int> clippedTriSources, ref evalCount);
        List<TextureDemandRegion> keptRegions = RegionPhysicalBoxClipper.FilterRegionsTouchingPhysicalBox(
            tileMesh.Regions, placement, xMin, xMax, yMin, yMax);
        if (height != 0.0 && keptRegions.Count > 0 && clippedTriangles.Count > 0)
        {
            double globalBaseAllow = DemandFieldIndex.ComputeGlobalBaseAllowance(
                field.GlobalAmplitude, Math.Abs(height), errorAllowanceMm, resolvedOptions.RelativeFeatureAllowanceFraction);
            RegionPhysicalBoxClipper.ReverifyClippedBoxRegions(
                field, neutral, height, globalBaseAllow, resolvedOptions.RelativeFeatureAllowanceFraction,
                tileMesh.Vertices, tileMesh.Triangles, clippedVertices, clippedTriangles,
                vertexClippedOrShifted, clippedTriSources, keptRegions, ref evalCount,
                tileIndexSink[0] ?? precomputedIndex);
        }
        clipWatch.Stop();
        totalWatch.Stop();

        int interiorCertifiedSites = tileResult.PrimaryFamily == DemandRegionFamily.Isotropic
            ? DemandRegionMergerAndMesher.CountInteriorSitesOnCertifiedRegions(
                keptRegions, clippedVertices, isTileDomain: false, xMin, xMax, yMin, yMax)
            : tileMesh.Metrics.InteriorTextureSitesOnCertifiedRegions;
        DemandMeshMetrics m = SummarizeMetrics(
            keptRegions, clippedVertices.Count, clippedTriangles.Count, interiorCertifiedSites,
            tileMesh.Metrics with
            {
                TextureSampleEvaluations = evalCount,
                ConstructionElapsedMs = tileMesh.Metrics.ConstructionElapsedMs + clipWatch.Elapsed.TotalMilliseconds,
                TotalElapsedMs = tileMesh.Metrics.TotalElapsedMs + clipWatch.Elapsed.TotalMilliseconds,
            });
        var finalMesh = new DemandMeshResult(keptRegions, clippedVertices, clippedTriangles, m);
        return new ReconciledDemandResult(finalMesh, tileResult.PrimaryFamily, tileResult.Breakdown, tileResult.DirectionalStats);
    }

    private static (DemandMeshResult Mesh, DirectionalTensorStats? DirectionalStats) RunEngine(
        DemandRegionFamily family,
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        DemandConstructionOptions options,
        DirectionalDemandOptions directionalOptions,
        DemandFieldIndex precomputedIndex,
        CanonicalPeriodicMotifCache? canonicalMotifCache,
        bool enablePostDrainSubCellPolish = false, bool enableExact1DStrips = false, bool exactBandSubChordSafe = false)
    {
        switch (family)
        {
            case DemandRegionFamily.Directional:
                DirectionalMeshResult dirResult = DirectionalTextureRegions.ConstructWithDiagnostics(
                    field, placement, neutral, height, errorAllowanceMm,
                    uMin, uMax, vMin, vMax, directionalOptions, precomputedIndex, canonicalMotifCache);
                return (dirResult.Mesh, dirResult.DirectionalStats);
            case DemandRegionFamily.Structured2D:
                DemandMeshResult strResult = StructuredTextureRegions.ConstructTileDomain(
                    field, placement, neutral, height, errorAllowanceMm,
                    uMin, uMax, vMin, vMax, options, precomputedIndex,
                    canonicalMotifCache: canonicalMotifCache,
                    enablePostDrainSubCellPolish: enablePostDrainSubCellPolish);
                return (strResult, null);
            default:
                DemandMeshResult isoResult = TextureGeometryDemand.ConstructTileDomain(
                    field, placement, neutral, height, errorAllowanceMm,
                    uMin, uMax, vMin, vMax, options, precomputedIndex, canonicalMotifCache);
                return (isoResult, null);
        }
    }

    private static ReconciledDemandResult SinglePatchResult(
        DemandRegionFamily family,
        DemandMeshResult mesh,
        DirectionalTensorStats? directionalStats,
        double totalMs)
    {
        DemandMeshResult timedMesh = new(
            mesh.Regions,
            mesh.Vertices,
            mesh.Triangles,
            mesh.Metrics with { TotalElapsedMs = totalMs });

        var breakdown = new ReconciledFamilyBreakdown(
            IsotropicPatchCount: family == DemandRegionFamily.Isotropic ? 1 : 0,
            DirectionalPatchCount: family == DemandRegionFamily.Directional ? 1 : 0,
            Structured2DPatchCount: family == DemandRegionFamily.Structured2D ? 1 : 0,
            StitchedSeamSplitCount: 0,
            WeldedVertexCount: 0);
        return new ReconciledDemandResult(timedMesh, family, breakdown, directionalStats);
    }

    private static ReconciledDemandResult WithUpdatedTotalElapsed(ReconciledDemandResult result, double totalMs)
    {
        DemandMeshResult m = result.Mesh;
        var updatedMesh = new DemandMeshResult(
            m.Regions,
            m.Vertices,
            m.Triangles,
            m.Metrics with { TotalElapsedMs = totalMs });
        return new ReconciledDemandResult(updatedMesh, result.PrimaryFamily, result.Breakdown, result.DirectionalStats);
    }

    internal static DemandMeshMetrics SummarizeMetrics(
        IReadOnlyList<TextureDemandRegion> regions,
        int vertexCount,
        int triangleCount,
        int interiorCertifiedSites,
        DemandMeshMetrics baseMetrics)
    {
        int c = 0;
        int a = 0;
        int p = 0;
        int u = 0;
        double maxCert = 0.0;
        double maxObs = 0.0;
        double maxUnres = 0.0;

        for (int i = 0; i < regions.Count; i++)
        {
            TextureDemandRegion r = regions[i];
            switch (r.Kind)
            {
                case TextureDemandKind.Constant:
                    c++;
                    break;
                case TextureDemandKind.Affine:
                    a++;
                    break;
                case TextureDemandKind.LocalPolynomial:
                    p++;
                    break;
                default:
                    u++;
                    break;
            }

            if (r.Kind != TextureDemandKind.Uncertified && r.CertifiedBoundMm > maxCert)
            {
                maxCert = r.CertifiedBoundMm;
            }

            if (r.ObservedResidualMm > maxObs)
            {
                maxObs = r.ObservedResidualMm;
            }

            if (r.UnresolvedDemandMm > maxUnres)
            {
                maxUnres = r.UnresolvedDemandMm;
            }
        }

        return baseMetrics with
        {
            MergedRegionCount = regions.Count,
            ConstantRegionCount = c,
            AffineRegionCount = a,
            LocalPolynomialRegionCount = p,
            UncertifiedRegionCount = u,
            FinalVertexCount = vertexCount,
            FinalTriangleCount = triangleCount,
            InteriorTextureSitesOnCertifiedRegions = interiorCertifiedSites,
            MaxCertifiedBoundMm = maxCert,
            MaxObservedResidualMm = maxObs,
            MaxUnresolvedDemandMm = maxUnres,
        };
    }
}
