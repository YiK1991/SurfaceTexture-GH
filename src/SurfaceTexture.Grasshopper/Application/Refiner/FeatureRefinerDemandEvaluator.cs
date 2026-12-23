using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Chart-less fallback discovery, demand reevaluation and axis charts.</summary>
internal static class FeatureRefinerDemandEvaluator
{
    /// <summary>
    /// The chart-less fallback for one patch: the existing per-triangle localization of this patch's own current
    /// triangles, so a curved source keeps the insertions it had before this round. It is patch-local, never a
    /// whole-mesh re-localization.
    /// </summary>
    internal static void DiscoverPatchTriangleFallback(
        int patchIndex,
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
        Dictionary<string, int>? assessmentLedger,
        IReadOnlyDictionary<ulong, List<int>> adjacency)
    {
        for (int slot = 0; slot < patchTriangles.Count; slot++)
        {
            int globalIndex = patchTriangles[slot];
            if (globalIndex < 0 || globalIndex >= tris.Count)
            {
                continue;
            }

            work.TrianglesLocalized++;
            FeatureLocalizationResult localized = FeatureRefinerFeatureLocalizer.LocalizeTriangleFeatures(
                tris[globalIndex], pos, norm, uv, placement, processedField, neutral, height, sourceSampleProbe);
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstFallbackLocalized");
            work.IndexQueries += localized.IndexQueries;
            work.IndexQueriesXy += localized.IndexQueriesXy;
            work.IndexQueriesXz += localized.IndexQueriesXz;
            work.IndexQueriesYz += localized.IndexQueriesYz;
            work.CandidatesVisited += localized.CandidatesVisited;
            work.SourceEvaluations += localized.SourceEvaluations;
            work.FieldSamples += localized.HeightSamples;
            work.ForwardPhaseRejects += localized.ForwardPhaseRejects;
            work.AttributionRejects += localized.AttributionRejects;
            if (localized.State != FeatureLocalizationState.Localized)
            {
                FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstFallbackSkipped/" + localized.State);
                continue;
            }

            for (int c = 0; c < localized.Candidates.Count; c++)
            {
                FeatureLocalizationCandidate candidate = localized.Candidates[c];
                FeatureRefinerSchedulerModels.DemandKey key = new FeatureRefinerSchedulerModels.DemandKey(
                    tris[globalIndex].OrigFace,
                    candidate.Chart,
                    tris[globalIndex].SourceFace,
                    tris[globalIndex].SourceSide,
                    candidate.TileU,
                    candidate.TileV,
                    candidate.TexelX,
                    candidate.TexelY);
                if (insertedKeys.Contains(key))
                {
                    work.DedupeHits++;
                    continue;
                }

                if (!(candidate.Residual > documentTolerance))
                {
                    continue;
                }

                if (!FeatureRefinerLocalInserter.TryPlanLocalClosure(
                        globalIndex, candidate, tris, pos, topoGroup, adjacency, documentTolerance,
                        out FeatureRefinerLocalInserter.LocalClosurePlan closure, out FeatureRefinerLocalInserter.LocalInsertionRejectReason closureReason))
                {
                    work.ClosureRejects++;
                    FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/localClosureRejected/" + closureReason);
                    continue;
                }

                // A chart-less patch keeps the per-triangle localization, so its witness is one texel cell of the
                // triangle itself: one witness of weight one, never a fabricated physical area.
                demands.Add(new FeatureRefinerSchedulerModels.LocalFeatureDemand(
                    patchIndex, globalIndex, candidate, key, candidate.Residual, 1.0, closure.DeltaFaces, documentTolerance));
            }
        }
    }

    /// <summary>
    /// Re-resolves one still-unmet demand through its patch's current reverse index, re-measures its residual against
    /// the updated displaced geometry, and keeps it while it still beats the document tolerance. The candidate's own
    /// original Source point, normal and processed displacement are already evaluated and are never re-sampled.
    /// </summary>
    internal static bool TryReevaluateDemand(
        FeatureRefinerSchedulerModels.LocalFeatureDemand demand,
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
        List<int>[] patchTriangles,
        IReadOnlyDictionary<ulong, List<int>> adjacency,
        FeatureRefinerSchedulerModels.FeatureSchedulerWork work,
        Dictionary<string, int>? assessmentLedger)
    {
        if (!TryFindOwningTriangle(
                tris, uv, patchTriangles[demand.Patch], demand.Candidate.SourceUv,
                out int owningIndex, out double w0, out double w1, out double w2, work))
        {
            return false;
        }

        FeatureAwareAdaptiveRefiner.Tri owner = tris[owningIndex];
        if (!TryResolveCachedDisplacedCorner(
                owner.V0, owner.OrigFace, owner.SourceFace, owner.SourceSide,
                pos, uv, placement, processedField, neutral, height, sourceSampleProbe, work, out Point3d x0) ||
            !TryResolveCachedDisplacedCorner(
                owner.V1, owner.OrigFace, owner.SourceFace, owner.SourceSide,
                pos, uv, placement, processedField, neutral, height, sourceSampleProbe, work, out Point3d x1) ||
            !TryResolveCachedDisplacedCorner(
                owner.V2, owner.OrigFace, owner.SourceFace, owner.SourceSide,
                pos, uv, placement, processedField, neutral, height, sourceSampleProbe, work, out Point3d x2))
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
            demand.Candidate.SourcePoint.X + (demand.Candidate.SourceNormal.X * demand.Candidate.FieldDisplacement),
            demand.Candidate.SourcePoint.Y + (demand.Candidate.SourceNormal.Y * demand.Candidate.FieldDisplacement),
            demand.Candidate.SourcePoint.Z + (demand.Candidate.SourceNormal.Z * demand.Candidate.FieldDisplacement));
        double residual = displacedPoint.DistanceTo(currentPoint);
        if (!double.IsFinite(residual) || residual <= documentTolerance)
        {
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/featureFirstDemandSatisfied");
            return false;
        }

        // The demand's closure is re-planned on its NEW owning triangle: its actual added faces and its
        // T-junction/multi-side legality are properties of where the site now sits, never of where it was discovered.
        if (!FeatureRefinerLocalInserter.TryPlanLocalClosure(
                owningIndex, demand.Candidate, tris, pos, topoGroup, adjacency, documentTolerance,
                out FeatureRefinerLocalInserter.LocalClosurePlan closure, out FeatureRefinerLocalInserter.LocalInsertionRejectReason closureReason))
        {
            FeatureRefinerFeatureLocalizer.IncrementLedger(assessmentLedger, "refinement/localClosureRejected/" + closureReason);
            work.ClosureRejects++;
            return false;
        }

        demand.TriangleIndex = owningIndex;
        demand.DeltaFaces = closure.DeltaFaces;
        demand.Candidate = new FeatureLocalizationCandidate(
            new CurrentTriangleIdentity(
                owner.V0, owner.V1, owner.V2, owner.OrigFace, owner.SourceFace, owner.SourceSide),
            w0,
            w1,
            w2,
            demand.Candidate.TileU,
            demand.Candidate.TileV,
            demand.Candidate.TexelX,
            demand.Candidate.TexelY,
            demand.Candidate.Kind,
            demand.Candidate.Chart,
            demand.Candidate.NativeFace,
            demand.Candidate.Side,
            demand.Candidate.SourceUv,
            demand.Candidate.SourcePoint,
            demand.Candidate.SourceNormal,
            demand.Candidate.FieldDisplacement,
            currentPoint,
            residual);
        demand.Residual = residual;
        return true;
    }

    internal static bool TryResolveCachedDisplacedCorner(
        int vertexIndex,
        int origFace,
        int sourceFace,
        GeometrySourceSide side,
        IReadOnlyList<Point3d> pos,
        IReadOnlyList<Point2d> uv,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        FeatureAwareAdaptiveRefiner.SourceSampleProbe sourceSampleProbe,
        FeatureRefinerSchedulerModels.FeatureSchedulerWork work,
        out Point3d displacedPoint)
    {
        if (work.DisplacedCorners.TryGetValue(vertexIndex, out displacedPoint))
        {
            return displacedPoint.IsValid;
        }

        displacedPoint = default;
        if (vertexIndex < 0 || vertexIndex >= pos.Count || vertexIndex >= uv.Count)
        {
            return false;
        }

        work.SourceEvaluations++;
        work.FieldSamples++;
        if (!FeatureRefinerFeatureLocalizer.TryResolveDisplacedCorner(
                origFace, uv[vertexIndex], sourceFace, side,
                placement, processedField, neutral, height, sourceSampleProbe,
                out displacedPoint) ||
            !displacedPoint.IsValid)
        {
            return false;
        }

        work.DisplacedCorners[vertexIndex] = displacedPoint;
        return true;
    }

    /// <summary>
    /// The reverse material index's one lookup. It scans the patch's own stable triangle slots, rejects by the
    /// triangle's material-UV box first, and then requires strict barycentric containment through the triangle's own
    /// three vertex parameters: exactly the interiority the insertion operator will later prove again.
    /// </summary>
    internal static bool TryFindOwningTriangle(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        IReadOnlyList<Point2d> uv,
        List<int> patchTriangles,
        Point2d sourceUv,
        out int owningIndex,
        out double w0,
        out double w1,
        out double w2,
        FeatureRefinerSchedulerModels.FeatureSchedulerWork work)
    {
        owningIndex = -1;
        w0 = 0.0;
        w1 = 0.0;
        w2 = 0.0;
        for (int slot = 0; slot < patchTriangles.Count; slot++)
        {
            int globalIndex = patchTriangles[slot];
            if (globalIndex < 0 || globalIndex >= tris.Count)
            {
                continue;
            }

            FeatureAwareAdaptiveRefiner.Tri candidate = tris[globalIndex];
            if (candidate.V0 < 0 || candidate.V1 < 0 || candidate.V2 < 0 ||
                candidate.V0 >= uv.Count || candidate.V1 >= uv.Count || candidate.V2 >= uv.Count)
            {
                continue;
            }

            if (!TryMaterialUvBarycentric(
                    uv[candidate.V0], uv[candidate.V1], uv[candidate.V2], sourceUv,
                    out double l0, out double l1, out double l2))
            {
                continue;
            }

            if (!(l0 > 0.0) || !(l1 > 0.0) || !(l2 > 0.0))
            {
                continue;
            }

            owningIndex = globalIndex;
            w0 = l0;
            w1 = l1;
            w2 = l2;
            work.TrianglesLocalized++;
            return true;
        }

        work.CandidatesWithoutOwner++;
        return false;
    }

    internal static bool TryMaterialUvBarycentric(
        Point2d a,
        Point2d b,
        Point2d c,
        Point2d q,
        out double w0,
        out double w1,
        out double w2)
    {
        w0 = 0.0;
        w1 = 0.0;
        w2 = 0.0;
        if (!a.IsValid || !b.IsValid || !c.IsValid || !q.IsValid)
        {
            return false;
        }

        // The bbox query comes first: a candidate outside this triangle's own parameter box cannot be its point.
        double minX = Math.Min(a.X, Math.Min(b.X, c.X));
        double maxX = Math.Max(a.X, Math.Max(b.X, c.X));
        double minY = Math.Min(a.Y, Math.Min(b.Y, c.Y));
        double maxY = Math.Max(a.Y, Math.Max(b.Y, c.Y));
        if (q.X < minX || q.X > maxX || q.Y < minY || q.Y > maxY)
        {
            return false;
        }

        double den = ((b.Y - c.Y) * (a.X - c.X)) + ((c.X - b.X) * (a.Y - c.Y));
        if (!double.IsFinite(den) || den == 0.0)
        {
            return false;
        }

        w0 = (((b.Y - c.Y) * (q.X - c.X)) + ((c.X - b.X) * (q.Y - c.Y))) / den;
        w1 = (((c.Y - a.Y) * (q.X - c.X)) + ((a.X - c.X) * (q.Y - c.Y))) / den;
        w2 = 1.0 - w0 - w1;
        return double.IsFinite(w0) && double.IsFinite(w1) && double.IsFinite(w2);
    }

    /// <summary>
    /// The whole-invocation selection order: the highest area-weighted benefit per ACTUALLY added closure face first,
    /// each proposal's own deepest local witness error beside it as the local max control, and the physical site key
    /// (M0 face, native face, side, tile, texel) only breaking an exact tie. It is a total order, so the committed set
    /// never depends on discovery order or on the R4a index's internal ordering.
    /// </summary>
    internal static int CompareDemands(FeatureRefinerSchedulerModels.LocalFeatureDemand left, FeatureRefinerSchedulerModels.LocalFeatureDemand right)
    {
        int byBenefit = FeatureRefinerLocalInserter.CompareLocalBenefits(left.Benefit, left.Residual, right.Benefit, right.Residual);
        if (byBenefit != 0)
        {
            return byBenefit;
        }

        if (left.Key.M0Face != right.Key.M0Face)
        {
            return left.Key.M0Face < right.Key.M0Face ? -1 : 1;
        }

        if (left.Key.NativeFace != right.Key.NativeFace)
        {
            return left.Key.NativeFace < right.Key.NativeFace ? -1 : 1;
        }

        if (left.Key.Side != right.Key.Side)
        {
            return (int)left.Key.Side < (int)right.Key.Side ? -1 : 1;
        }

        if (left.Key.TileU != right.Key.TileU)
        {
            return left.Key.TileU < right.Key.TileU ? -1 : 1;
        }

        if (left.Key.TileV != right.Key.TileV)
        {
            return left.Key.TileV < right.Key.TileV ? -1 : 1;
        }

        if (left.Key.TexelX != right.Key.TexelX)
        {
            return left.Key.TexelX < right.Key.TexelX ? -1 : 1;
        }

        return left.Key.TexelY < right.Key.TexelY ? -1 : 1;
    }

    /// <summary>
    /// Reduces one phase difference to its representative inside a single repeat period, so a whole-tile difference is
    /// the same physical site and only a real sub-texel offset is measured.
    /// </summary>
    internal static double DeltaRepeats(double delta) =>
        delta - Math.Round(delta, MidpointRounding.AwayFromZero);

    /// <summary>
    /// One participating placement chart of the current triangle: the directed corner phases of that chart, the
    /// affine phase-to-parameter inverse on those corners, and the integer repeat tiles its coverage intersects.
    /// </summary>
    internal readonly struct AxisChart
    {
        internal AxisChart(
            int axis,
            double u0,
            double v0,
            double du1,
            double dv1,
            double du2,
            double dv2,
            double det,
            double minU,
            double maxU,
            double minV,
            double maxV,
            int tileUFirst,
            int tileULast,
            int tileVFirst,
            int tileVLast,
            int tilesU,
            int tilesV)
        {
            IsUsable = true;
            Axis = axis;
            U0 = u0;
            V0 = v0;
            Du1 = du1;
            Dv1 = dv1;
            Du2 = du2;
            Dv2 = dv2;
            Det = det;
            MinU = minU;
            MaxU = maxU;
            MinV = minV;
            MaxV = maxV;
            TileUFirst = tileUFirst;
            TileULast = tileULast;
            TileVFirst = tileVFirst;
            TileVLast = tileVLast;
            TilesU = tilesU;
            TilesV = tilesV;
        }

        internal readonly bool IsUsable;
        internal readonly int Axis;
        internal readonly double U0;
        internal readonly double V0;
        internal readonly double Du1;
        internal readonly double Dv1;
        internal readonly double Du2;
        internal readonly double Dv2;
        internal readonly double Det;
        internal readonly double MinU;
        internal readonly double MaxU;
        internal readonly double MinV;
        internal readonly double MaxV;
        internal readonly int TileUFirst;
        internal readonly int TileULast;
        internal readonly int TileVFirst;
        internal readonly int TileVLast;
        internal readonly int TilesU;
        internal readonly int TilesV;
    }

    /// <summary>The production |n|^4 blend weight the placement gives one chart at one location.</summary>
    internal static double AxisWeight(SpatialProjectionCoordinates coordinates, int axis) =>
        axis == 0 ? coordinates.Wz : axis == 1 ? coordinates.Wy : coordinates.Wx;

    /// <summary>The directed U phase of one chart at one location (TryProject's own table).</summary>
    internal static double AxisPhaseU(SpatialProjectionCoordinates coordinates, int axis) =>
        axis == 0 ? coordinates.Uxy : axis == 1 ? coordinates.Uxz : coordinates.Uyz;

    /// <summary>The directed V phase of one chart at one location (TryProject's own table).</summary>
    internal static double AxisPhaseV(SpatialProjectionCoordinates coordinates, int axis) =>
        axis == 0 ? coordinates.Vxy : axis == 1 ? coordinates.Vxz : coordinates.Vyz;

    /// <summary>
    /// Qualifies one placement chart from the triangle's corners: the chart participates when a corner normal carries
    /// a positive |n|^4 weight on it, and it is usable only while its directed mirror sign is the same at all three
    /// corners (no projection discontinuity inside the triangle) and its corner-phase chart is non-singular. A chart
    /// that fails only the last test is reported as <c>singular</c>, which keeps the single-chart DegenerateCoverage
    /// refusal exactly as it was.
    /// </summary>
    internal static bool TryBuildAxisChart(
        SpatialProjectionPlacement placement,
        int axis,
        SpatialProjectionCoordinates c0,
        SpatialProjectionCoordinates c1,
        SpatialProjectionCoordinates c2,
        Vector3d n0,
        Vector3d n1,
        Vector3d n2,
        out AxisChart chart,
        out bool singular)
    {
        chart = default;
        singular = false;
        double w0 = AxisWeight(c0, axis);
        double w1 = AxisWeight(c1, axis);
        double w2 = AxisWeight(c2, axis);
        if (!(w0 > 0.0) && !(w1 > 0.0) && !(w2 > 0.0))
        {
            return false;
        }

        if (!FeatureRefinerTextureAnalysis.TryAxialMirrorSign(placement, axis, n0, out int sign0) ||
            !FeatureRefinerTextureAnalysis.TryAxialMirrorSign(placement, axis, n1, out int sign1) ||
            !FeatureRefinerTextureAnalysis.TryAxialMirrorSign(placement, axis, n2, out int sign2) ||
            sign0 != sign1 || sign0 != sign2)
        {
            return false;
        }

        double u0 = AxisPhaseU(c0, axis);
        double v0 = AxisPhaseV(c0, axis);
        double u1 = AxisPhaseU(c1, axis);
        double v1 = AxisPhaseV(c1, axis);
        double u2 = AxisPhaseU(c2, axis);
        double v2 = AxisPhaseV(c2, axis);
        double du1 = u1 - u0;
        double dv1 = v1 - v0;
        double du2 = u2 - u0;
        double dv2 = v2 - v0;
        double det = (du1 * dv2) - (du2 * dv1);
        if (!double.IsFinite(det) || det == 0.0)
        {
            singular = true;
            return false;
        }

        double minU = Math.Min(u0, Math.Min(u1, u2));
        double maxU = Math.Max(u0, Math.Max(u1, u2));
        double minV = Math.Min(v0, Math.Min(v1, v2));
        double maxV = Math.Max(v0, Math.Max(v1, v2));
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
            singular = true;
            return false;
        }

        long tilesU = ((long)lastTileU - (long)firstTileU) + 1L;
        long tilesV = ((long)lastTileV - (long)firstTileV) + 1L;
        if (tilesU * tilesV > int.MaxValue)
        {
            singular = true;
            return false;
        }

        chart = new AxisChart(
            axis, u0, v0, du1, dv1, du2, dv2, det, minU, maxU, minV, maxV,
            (int)firstTileU, (int)lastTileU, (int)firstTileV, (int)lastTileV, (int)tilesU, (int)tilesV);
        return true;
    }
}
