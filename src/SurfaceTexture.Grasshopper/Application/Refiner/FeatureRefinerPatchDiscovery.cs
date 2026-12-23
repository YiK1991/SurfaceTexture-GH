using System;
using System.Collections.Generic;
using System.Diagnostics;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Patch registration, chart construction and demand discovery.</summary>
internal static class FeatureRefinerPatchDiscovery
{
    internal static FeatureRefinerSchedulerModels.FeatureSchedulerReport FinishFeatureScheduler(
        FeatureRefinerSchedulerModels.FeatureSchedulerWork work,
        int patches,
        int insertions,
        FeatureRefinerSchedulerModels.FeatureSchedulerStopReason stopReason,
        Stopwatch clock,
        Stopwatch discoveryClock,
        Stopwatch? insertionClock,
        Dictionary<string, int>? assessmentLedger)
    {
        clock.Stop();
        discoveryClock.Stop();
        insertionClock?.Stop();
        if (assessmentLedger is not null)
        {
            assessmentLedger["refinement/featureFirstPatches"] = patches;
            assessmentLedger["refinement/featureFirstIndexQueries"] = work.IndexQueries;
            assessmentLedger["refinement/featureFirstIndexQueriesXy"] = work.IndexQueriesXy;
            assessmentLedger["refinement/featureFirstIndexQueriesXz"] = work.IndexQueriesXz;
            assessmentLedger["refinement/featureFirstIndexQueriesYz"] = work.IndexQueriesYz;
            assessmentLedger["refinement/featureFirstCandidates"] = work.CandidatesVisited;
            assessmentLedger["refinement/featureFirstSourceEvaluations"] = work.SourceEvaluations;
            assessmentLedger["refinement/featureFirstFieldSamples"] = work.FieldSamples;
            assessmentLedger["refinement/featureFirstAttributionRejects"] = work.AttributionRejects;
            assessmentLedger["refinement/featureFirstDedupeHits"] = work.DedupeHits;
            assessmentLedger["refinement/featureFirstIterations"] = work.Iterations;
            assessmentLedger["refinement/featureFirstLocalizedTriangles"] = work.TrianglesLocalized;
            assessmentLedger["refinement/featureFirstCandidatesOutsideCoverage"] = work.CandidatesOutsideCoverage;
            assessmentLedger["refinement/featureFirstCandidatesWithoutOwner"] = work.CandidatesWithoutOwner;
            assessmentLedger["refinement/featureFirstClosureFaces"] = work.ClosureFaces;
            assessmentLedger["refinement/featureFirstClosureRejects"] = work.ClosureRejects;
            assessmentLedger["refinement/featureFirstClosureFacesPerInsertion"] = insertions > 0
                ? (int)Math.Round((double)work.ClosureFaces / insertions, MidpointRounding.AwayFromZero)
                : 0;
            assessmentLedger["refinement/featureFirstElapsedMilliseconds"] =
                (int)Math.Round(clock.Elapsed.TotalMilliseconds, MidpointRounding.AwayFromZero);

            // The ATTRIBUTABLE split the corpus needs: the bounded discovery (patch charts, reverse index, cheap
            // enumeration and the K paid evaluations) is reported separately from the commit loop, so a refine-time
            // change can be assigned to one of them instead of to the whole invocation.
            assessmentLedger["refinement/featureFirstDiscoveryMilliseconds"] =
                (int)Math.Round(discoveryClock.Elapsed.TotalMilliseconds, MidpointRounding.AwayFromZero);
            assessmentLedger["refinement/featureFirstInsertionMilliseconds"] = insertionClock is null
                ? 0
                : (int)Math.Round(insertionClock.Elapsed.TotalMilliseconds, MidpointRounding.AwayFromZero);
            assessmentLedger["refinement/featureFirstDiscoverySamples"] = work.DiscoverySamples;
            assessmentLedger["refinement/featureFirstDeferredSamples"] = work.DeferredSamples;
            assessmentLedger["refinement/featureFirstCandidateSites"] = work.CandidateSites;
            assessmentLedger["refinement/featureFirstCandidatesDeferred"] = work.CandidatesDeferred;
            assessmentLedger["refinement/featureFirstDiscoverySampleBudget"] = work.DiscoverySampleBudget;
            assessmentLedger["refinement/featureFirstDeferredSampleBudget"] = work.DeferredSampleBudget;
            assessmentLedger["refinement/featureFirstDiscoveryKMin"] = work.DiscoveryKMin;
            assessmentLedger["refinement/featureFirstDiscoveryKMax"] = work.DiscoveryKMax;
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstStop/" + stopReason);
        }

        return new FeatureRefinerSchedulerModels.FeatureSchedulerReport(
            patches,
            work.IndexQueries,
            work.CandidatesVisited,
            work.SourceEvaluations,
            work.FieldSamples,
            insertions,
            work.DedupeHits,
            work.Iterations,
            work.TrianglesLocalized,
            work.CandidatesOutsideCoverage,
            work.CandidatesWithoutOwner,
            work.SourceIdentityRejects,
            work.ForwardPhaseRejects,
            work.ClosureFaces,
            work.ClosureRejects,
            stopReason,
            clock.Elapsed.TotalMilliseconds);
    }

    /// <summary>
    /// Adds one original M0 sub-triangle to the patch list: its single-chart projection or, when the corners blend
    /// charts, a chart-less patch that keeps the existing per-triangle localization for its own triangles.
    /// </summary>
    internal static void AddMaterialPatch(
        List<FeatureRefinerSchedulerModels.MaterialPatch> patches,
        int origFace,
        int sourceFace,
        GeometrySourceSide side,
        int v0,
        int v1,
        int v2,
        IReadOnlyList<Point3d> pos,
        IReadOnlyList<Vector3d> norm,
        IReadOnlyList<Point2d> uv,
        SpatialProjectionPlacement placement,
        Dictionary<string, int>? assessmentLedger)
    {
        if (!TryCreateMaterialChart(origFace, sourceFace, side, v0, v1, v2, pos, norm, uv, placement,
                out FeatureRefinerSchedulerModels.MaterialPatch patch, out FeatureLocalizationState state))
        {
            patches.Add(new FeatureRefinerSchedulerModels.MaterialPatch(origFace, sourceFace, side));
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstPatchPerTriangle/" + state);
            return;
        }

        patches.Add(patch);
    }

    internal static bool TryCreateMaterialChart(
        int origFace,
        int sourceFace,
        GeometrySourceSide side,
        int v0,
        int v1,
        int v2,
        IReadOnlyList<Point3d> pos,
        IReadOnlyList<Vector3d> norm,
        IReadOnlyList<Point2d> uv,
        SpatialProjectionPlacement placement,
        out FeatureRefinerSchedulerModels.MaterialPatch patch,
        out FeatureLocalizationState state)
    {
        patch = default;
        state = FeatureLocalizationState.SourceUnproven;
        if (sourceFace < 0 || v0 < 0 || v1 < 0 || v2 < 0 ||
            v0 >= pos.Count || v1 >= pos.Count || v2 >= pos.Count ||
            v0 >= norm.Count || v1 >= norm.Count || v2 >= norm.Count ||
            v0 >= uv.Count || v1 >= uv.Count || v2 >= uv.Count)
        {
            return false;
        }

        Point3d p0 = pos[v0];
        Point3d p1 = pos[v1];
        Point3d p2 = pos[v2];
        Vector3d n0 = norm[v0];
        Vector3d n1 = norm[v1];
        Vector3d n2 = norm[v2];
        Point2d uv0 = uv[v0];
        Point2d uv1 = uv[v1];
        Point2d uv2 = uv[v2];
        if (!p0.IsValid || !p1.IsValid || !p2.IsValid || !uv0.IsValid || !uv1.IsValid || !uv2.IsValid)
        {
            return false;
        }

        if (!SpatialProjection.TryProject(placement, p0.X, p0.Y, p0.Z, n0.X, n0.Y, n0.Z, out SpatialProjectionCoordinates c0) ||
            !SpatialProjection.TryProject(placement, p1.X, p1.Y, p1.Z, n1.X, n1.Y, n1.Z, out SpatialProjectionCoordinates c1) ||
            !SpatialProjection.TryProject(placement, p2.X, p2.Y, p2.Z, n2.X, n2.Y, n2.Z, out SpatialProjectionCoordinates c2))
        {
            state = FeatureLocalizationState.NonPlanarProjection;
            return false;
        }

        if (!FeatureRefinerTextureAnalysis.TryResolvePlanarCorner(placement, c0, n0, out int chart0, out int sign0) ||
            !FeatureRefinerTextureAnalysis.TryResolvePlanarCorner(placement, c1, n1, out int chart1, out int sign1) ||
            !FeatureRefinerTextureAnalysis.TryResolvePlanarCorner(placement, c2, n2, out int chart2, out int sign2) ||
            chart0 != chart1 || chart0 != chart2 || sign0 != sign1 || sign0 != sign2)
        {
            state = FeatureLocalizationState.NonPlanarProjection;
            return false;
        }

        double u0 = chart0 == 0 ? c0.Uxy : chart0 == 1 ? c0.Uxz : c0.Uyz;
        double v0Phase = chart0 == 0 ? c0.Vxy : chart0 == 1 ? c0.Vxz : c0.Vyz;
        double u1 = chart0 == 0 ? c1.Uxy : chart0 == 1 ? c1.Uxz : c1.Uyz;
        double v1Phase = chart0 == 0 ? c1.Vxy : chart0 == 1 ? c1.Vxz : c1.Vyz;
        double u2 = chart0 == 0 ? c2.Uxy : chart0 == 1 ? c2.Uxz : c2.Uyz;
        double v2Phase = chart0 == 0 ? c2.Vxy : chart0 == 1 ? c2.Vxz : c2.Vyz;

        double det = ((u1 - u0) * (v2Phase - v0Phase)) - ((u2 - u0) * (v1Phase - v0Phase));
        if (!double.IsFinite(det) || det == 0.0)
        {
            state = FeatureLocalizationState.DegenerateCoverage;
            return false;
        }

        double minU = Math.Min(u0, Math.Min(u1, u2));
        double maxU = Math.Max(u0, Math.Max(u1, u2));
        double minV = Math.Min(v0Phase, Math.Min(v1Phase, v2Phase));
        double maxV = Math.Max(v0Phase, Math.Max(v1Phase, v2Phase));
        double firstTileU = Math.Floor(minU);
        double lastTileU = Math.Ceiling(maxU) - 1.0;
        double firstTileV = Math.Floor(minV);
        double lastTileV = Math.Ceiling(maxV) - 1.0;
        if (!double.IsFinite(firstTileU) || !double.IsFinite(lastTileU) ||
            !double.IsFinite(firstTileV) || !double.IsFinite(lastTileV) ||
            firstTileU < int.MinValue || lastTileU > int.MaxValue ||
            firstTileV < int.MinValue || lastTileV > int.MaxValue ||
            lastTileU < firstTileU || lastTileV < firstTileV)
        {
            state = FeatureLocalizationState.DegenerateCoverage;
            return false;
        }

        long tilesU = ((long)lastTileU - (long)firstTileU) + 1L;
        long tilesV = ((long)lastTileV - (long)firstTileV) + 1L;
        if (tilesU * tilesV > int.MaxValue)
        {
            state = FeatureLocalizationState.DegenerateCoverage;
            return false;
        }

        patch = new FeatureRefinerSchedulerModels.MaterialPatch(
            origFace, sourceFace, side, v0, v1, v2, uv0, uv1, uv2, chart0,
            u0, v0Phase, u1, v1Phase, u2, v2Phase, det,
            (int)firstTileU, (int)lastTileU, (int)firstTileV, (int)lastTileV);
        state = FeatureLocalizationState.Localized;
        return true;
    }

    /// <summary>
    /// The CHEAP discovery pass for one charted patch: every nominated texel on every intersected tile becomes a
    /// candidate site (tile, texel, material parameter and the field-only depth proxy measured against the patch's own
    /// centroid displacement). No source evaluation, no proof and no closure are paid here; the proxy costs one
    /// projection and one field sample. The sites are ordered by that proxy with the exact coordinate tie-break, at
    /// most <see cref="FeatureRefinerSchedulerModels.DiscoverySamplesForPatch"/> of them are fully evaluated, and every remaining site is handed to
    /// the deferred post-pass instead of being dropped.
    /// </summary>
    internal static void DiscoverPatchDemands(
        int patchIndex,
        FeatureRefinerSchedulerModels.MaterialPatch patch,
        List<int> patchTriangles,
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<int> topoGroup,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        FeatureAwareAdaptiveRefiner.SourceSampleProbe sourceSampleProbe,
        HashSet<FeatureRefinerSchedulerModels.DemandKey> insertedKeys,
        FeatureRefinerSchedulerModels.FeatureSchedulerWork work,
        List<FeatureRefinerSchedulerModels.LocalFeatureDemand> demands,
        List<FeatureRefinerSchedulerModels.PatchCandidateSite> deferred,
        Dictionary<string, int>? assessmentLedger,
        IReadOnlyDictionary<ulong, List<int>> adjacency)
    {
        if (!patch.HasChart)
        {
            FeatureRefinerDemandEvaluator.DiscoverPatchTriangleFallback(
                patchIndex, patchTriangles, tris, pos, norm, uv, topoGroup, placement, processedField,
                neutral, height, documentTolerance, sourceSampleProbe, insertedKeys, work, demands, assessmentLedger,
                adjacency);
            return;
        }

        TextureField tex = processedField.ProcessedTexture;
        double referenceDisplacement = 0.0;
        bool hasReference = FeatureRefinerScheduler.TryPatchPointDisplacement(
            patch, pos, norm, placement, processedField, neutral, height, 1.0 / 3.0, 1.0 / 3.0,
            out referenceDisplacement);
        double coverageMinU = Math.Min(patch.PhaseU0, Math.Min(patch.PhaseU1, patch.PhaseU2));
        double coverageMaxU = Math.Max(patch.PhaseU0, Math.Max(patch.PhaseU1, patch.PhaseU2));
        double coverageMinV = Math.Min(patch.PhaseV0, Math.Min(patch.PhaseV1, patch.PhaseV2));
        double coverageMaxV = Math.Max(patch.PhaseV0, Math.Max(patch.PhaseV1, patch.PhaseV2));
        var sites = new List<FeatureRefinerSchedulerModels.PatchCandidateSite>(8);
        for (int tileU = patch.TileUFirst; tileU <= patch.TileULast; tileU++)
        {
            double clippedMinU = Math.Max(tileU, coverageMinU);
            double clippedMaxU = Math.Min(tileU + 1.0, coverageMaxU);
            for (int tileV = patch.TileVFirst; tileV <= patch.TileVLast; tileV++)
            {
                double clippedMinV = Math.Max(tileV, coverageMinV);
                double clippedMaxV = Math.Min(tileV + 1.0, coverageMaxV);
                if (clippedMaxU <= clippedMinU || clippedMaxV <= clippedMinV)
                {
                    continue;
                }

                // One query per patch/tile, on its own clipped rectangle. This is the R4a index's own nomination
                // list, never a no-feature claim; the residual is always measured from the real field.
                TextureFeatureQuery query = tex.QueryFeatures(clippedMinU, clippedMaxU, clippedMinV, clippedMaxV);
                work.IndexQueries++;
                if (patch.Chart == 0)
                {
                    work.IndexQueriesXy++;
                }
                else if (patch.Chart == 1)
                {
                    work.IndexQueriesXz++;
                }
                else
                {
                    work.IndexQueriesYz++;
                }
                work.CandidatesVisited += query.CandidateVisits;
                for (int c = 0; c < query.Features.Count; c++)
                {
                    TextureFeatureCandidate feature = query.Features[c];
                    double phaseU = tileU + ((feature.TexelX + 0.5) / tex.Width);
                    double phaseV = tileV + ((feature.TexelY + 0.5) / tex.Height);
                    double slack = 1e-9 * (1.0 + Math.Abs(phaseU - patch.PhaseU0) + Math.Abs(phaseV - patch.PhaseV0));
                    Point2d sourceUv = patch.MapPhaseToSourceUv(phaseU, phaseV, out double alpha, out double beta);
                    if (alpha < -slack || beta < -slack || alpha + beta > 1.0 + slack)
                    {
                        work.CandidatesOutsideCoverage++;
                        continue;
                    }

                    if (!sourceUv.IsValid || !double.IsFinite(sourceUv.X) || !double.IsFinite(sourceUv.Y))
                    {
                        continue;
                    }

                    FeatureRefinerSchedulerModels.DemandKey key = new FeatureRefinerSchedulerModels.DemandKey(
                        patch.OrigFace, patch.Chart, patch.SourceFace, patch.SourceSide, tileU, tileV,
                        feature.TexelX, feature.TexelY);
                    if (insertedKeys.Contains(key))
                    {
                        work.DedupeHits++;
                        continue;
                    }

                    sites.Add(new FeatureRefinerSchedulerModels.PatchCandidateSite(
                        patchIndex, tileU, tileV, feature.TexelX, feature.TexelY, feature.Kind, sourceUv,
                        FeatureRefinerScheduler.SiteDepthProxy(
                            patch, pos, norm, placement, processedField, neutral, height,
                            alpha, beta, referenceDisplacement, hasReference)));
                }
            }
        }

        if (sites.Count == 0)
        {
            return;
        }

        work.CandidateSites += sites.Count;
        sites.Sort(FeatureRefinerSchedulerModels.ComparePatchCandidateSites);

        double patchArea = FeatureRefinerMeshBuilder.TriangleArea(pos[patch.V0], pos[patch.V1], pos[patch.V2]);
        int remainingBudget = work.DiscoverySampleBudget - work.DiscoverySamples;
        int k = FeatureRefinerSchedulerModels.DiscoverySamplesForPatch(
            sites.Count, patchArea, work.TotalPatchArea, remainingBudget);
        work.DiscoveryKMin = work.DiscoveryKMin == 0 ? k : Math.Min(work.DiscoveryKMin, k);
        work.DiscoveryKMax = Math.Max(work.DiscoveryKMax, k);

        for (int s = 0; s < sites.Count; s++)
        {
            if (s < k)
            {
                work.DiscoverySamples++;
                TryCreatePatchDemand(
                    patchIndex, patch, patchTriangles, sites[s], tris, pos, uv, topoGroup, placement, processedField,
                    neutral, height, documentTolerance, sourceSampleProbe, insertedKeys, work, demands,
                    assessmentLedger, adjacency);
            }
            else
            {
                deferred.Add(sites[s]);
                work.CandidatesDeferred++;
            }
        }
    }

    /// <summary>
    /// The full evaluation of ONE candidate site: it pays the original Source evaluation, the geometric identity and
    /// forward-phase proofs, the processed-field sample, the reverse-index owner lookup, the owner's displaced corners,
    /// the residual and the compatible-closure plan, and records the demand only when that residual beats the
    /// document tolerance and the closure is committable. Shared verbatim by the bounded discovery pass and by the
    /// deferred post-pass, so a deferred site is evaluated exactly like a freshly discovered one.
    /// </summary>
    internal static bool TryCreatePatchDemand(
        int patchIndex,
        FeatureRefinerSchedulerModels.MaterialPatch patch,
        List<int> patchTriangles,
        FeatureRefinerSchedulerModels.PatchCandidateSite site,
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Point2d> uv,
        List<int> topoGroup,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        FeatureAwareAdaptiveRefiner.SourceSampleProbe sourceSampleProbe,
        HashSet<FeatureRefinerSchedulerModels.DemandKey> insertedKeys,
        FeatureRefinerSchedulerModels.FeatureSchedulerWork work,
        List<FeatureRefinerSchedulerModels.LocalFeatureDemand> demands,
        Dictionary<string, int>? assessmentLedger,
        IReadOnlyDictionary<ulong, List<int>> adjacency)
    {
        TextureField tex = processedField.ProcessedTexture;
        double witnessArea = FeatureRefinerLocalInserter.PatchWitnessArea(patch, tex, pos);
        int tileU = site.TileU;
        int tileV = site.TileV;
        Point2d sourceUv = site.SourceUv;
        FeatureRefinerSchedulerModels.DemandKey key = new FeatureRefinerSchedulerModels.DemandKey(
            patch.OrigFace, patch.Chart, patch.SourceFace, patch.SourceSide, tileU, tileV, site.TexelX, site.TexelY);
        if (insertedKeys.Contains(key))
        {
            work.DedupeHits++;
            return false;
        }

        work.SourceEvaluations++;
        if (!sourceSampleProbe(patch.OrigFace, sourceUv, out GeometrySourceEvaluation sample) ||
            !sample.Point.IsValid)
        {
            return false;
        }

        // The same geometric identity R5.1 proved per triangle: a candidate whose source evaluation lands on a
        // different native face, or on the other side of this face, is not a point of this patch.
        if ((patch.SourceFace >= 0 && sample.SourceFaceIndex != patch.SourceFace) ||
            sample.Side != patch.SourceSide)
        {
            work.SourceIdentityRejects++;
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstCandidateRefused/SourceUnproven");
            return false;
        }

        if (!SpatialProjection.TryProject(
                placement,
                sample.Point.X, sample.Point.Y, sample.Point.Z,
                sample.Normal.X, sample.Normal.Y, sample.Normal.Z,
                out SpatialProjectionCoordinates sampleCoordinates))
        {
            return false;
        }

        // The forward physical phase check: the evaluated source point must project back into the candidate's own
        // texel cell in this patch's active chart, tile index included.
        double actualPhaseU = patch.Chart == 0
            ? sampleCoordinates.Uxy
            : patch.Chart == 1 ? sampleCoordinates.Uxz : sampleCoordinates.Uyz;
        double actualPhaseV = patch.Chart == 0
            ? sampleCoordinates.Vxy
            : patch.Chart == 1 ? sampleCoordinates.Vxz : sampleCoordinates.Vyz;
        double expectedPhaseU = tileU + ((site.TexelX + 0.5) / tex.Width);
        double expectedPhaseV = tileV + ((site.TexelY + 0.5) / tex.Height);
        if (Math.Abs(actualPhaseU - expectedPhaseU) > 0.5 / tex.Width ||
            Math.Abs(actualPhaseV - expectedPhaseV) > 0.5 / tex.Height)
        {
            work.ForwardPhaseRejects++;
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstCandidateRefused/ForwardPhase");
            return false;
        }

        work.FieldSamples++;
        if (!processedField.TryDisplacement(sampleCoordinates, neutral, height, out double displacement))
        {
            return false;
        }

        // The reverse material index names the one current triangle that strictly contains this parameter; a
        // candidate outside every current triangle is refused, never silently placed.
        if (!FeatureRefinerDemandEvaluator.TryFindOwningTriangle(
                tris, uv, patchTriangles, sourceUv,
                out int owningIndex, out double w0, out double w1, out double w2, work))
        {
            return false;
        }

        FeatureAwareAdaptiveRefiner.Tri owner = tris[owningIndex];

        // M_current(q) is the owning triangle's own DISPLACED surface: each corner X_i resolved once per solve and
        // reused, so a candidate pays no per-triangle three-corner cost.
        if (!FeatureRefinerDemandEvaluator.TryResolveCachedDisplacedCorner(
                owner.V0, owner.OrigFace, owner.SourceFace, owner.SourceSide,
                pos, uv, placement, processedField, neutral, height, sourceSampleProbe, work,
                out Point3d x0) ||
            !FeatureRefinerDemandEvaluator.TryResolveCachedDisplacedCorner(
                owner.V1, owner.OrigFace, owner.SourceFace, owner.SourceSide,
                pos, uv, placement, processedField, neutral, height, sourceSampleProbe, work,
                out Point3d x1) ||
            !FeatureRefinerDemandEvaluator.TryResolveCachedDisplacedCorner(
                owner.V2, owner.OrigFace, owner.SourceFace, owner.SourceSide,
                pos, uv, placement, processedField, neutral, height, sourceSampleProbe, work,
                out Point3d x2))
        {
            work.SourceIdentityRejects++;
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstCornerRefused/SourceUnproven");
            return false;
        }

        Point3d currentPoint = new Point3d(
            x0.X + ((x1.X - x0.X) * w1) + ((x2.X - x0.X) * w2),
            x0.Y + ((x1.Y - x0.Y) * w1) + ((x2.Y - x0.Y) * w2),
            x0.Z + ((x1.Z - x0.Z) * w1) + ((x2.Z - x0.Z) * w2));
        Point3d displacedPoint = new Point3d(
            sample.Point.X + (sample.Normal.X * displacement),
            sample.Point.Y + (sample.Normal.Y * displacement),
            sample.Point.Z + (sample.Normal.Z * displacement));
        double residual = displacedPoint.DistanceTo(currentPoint);
        if (!double.IsFinite(residual) || residual <= documentTolerance)
        {
            return false;
        }

        var candidate = new FeatureLocalizationCandidate(
            new CurrentTriangleIdentity(
                owner.V0, owner.V1, owner.V2, owner.OrigFace, owner.SourceFace, owner.SourceSide),
            w0,
            w1,
            w2,
            tileU,
            tileV,
            site.TexelX,
            site.TexelY,
            site.Kind,
            patch.Chart,
            sample.SourceFaceIndex,
            sample.Side,
            sourceUv,
            sample.Point,
            sample.Normal,
            displacement,
            currentPoint,
            residual);

        // CLOSURE: the full compatible closure and its ACTUAL added faces are computed before the demand is ranked,
        // so its benefit denominator is the real cost and an uncommittable closure never queues.
        if (!FeatureRefinerLocalInserter.TryPlanLocalClosure(
                owningIndex, candidate, tris, pos, topoGroup, adjacency, documentTolerance,
                out FeatureRefinerLocalInserter.LocalClosurePlan closure, out FeatureRefinerLocalInserter.LocalInsertionRejectReason closureReason))
        {
            work.ClosureRejects++;
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/localClosureRejected/" + closureReason);
            return false;
        }

        demands.Add(new FeatureRefinerSchedulerModels.LocalFeatureDemand(
            patchIndex,
            owningIndex,
            candidate,
            key,
            residual,
            witnessArea,
            closure.DeltaFaces,
            documentTolerance));
        return true;
    }
}
