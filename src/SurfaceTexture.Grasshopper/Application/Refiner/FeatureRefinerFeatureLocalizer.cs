using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Feature index admission and per-triangle feature localization.</summary>
internal static class FeatureRefinerFeatureLocalizer
{
    /// <summary>
    /// One assessment counter per state, in the existing Auto ledger's key=count vocabulary, plus which range source
    /// the classification queried: <c>assessment/exactBound</c> or <c>assessment/coarseBound</c>.
    /// </summary>
    internal static void RecordAssessment(
        Dictionary<string, int>? assessmentLedger,
        TriangleAssessmentState state,
        bool? usedExactBound = null)
    {
        if (assessmentLedger is null)
        {
            return;
        }

        string key = state switch
        {
            TriangleAssessmentState.ProvableConstant => "assessment/provableConstant",
            TriangleAssessmentState.ProvableAffine => "assessment/provableAffine",
            TriangleAssessmentState.UnresolvedFeature => "assessment/unresolved",
            TriangleAssessmentState.SourceUnproven => "assessment/sourceUnproven",
            _ => "assessment/estimated",
        };
        IncrementLedger(assessmentLedger, key);
        if (usedExactBound is bool exactUsed)
        {
            IncrementLedger(assessmentLedger, exactUsed ? "assessment/exactBound" : "assessment/coarseBound");
        }
    }

    internal static void IncrementLedger(Dictionary<string, int>? assessmentLedger, string key)
    {
        if (assessmentLedger is null)
        {
            return;
        }

        long total = (assessmentLedger.TryGetValue(key, out int current) ? current : 0L) + 1L;
        assessmentLedger[key] = total > int.MaxValue ? int.MaxValue : (int)total;
    }

    /// <summary>
    /// Upper bound on one lazy R4a feature index's managed bytes per texel: two int texel coordinates (8), two
    /// double value/variation fields (16) and one kind byte (1) = 25 retained bytes, plus at most one byte per
    /// texel for the bucket start table (one int per 256 texels) and the two transient build bucket arrays.
    /// A dense 2048x2048 texture is therefore about 109 MB. Mirror of <c>TextureField</c>'s private 16-texel bucket
    /// edge, which only this admission estimate reads.
    /// </summary>
    internal const long FeatureIndexWorstCaseBytesPerTexel = 26L;

    /// <summary>
    /// The pre-build admission of the lazy R4a index against the solve's existing memory envelope,
    /// <see cref="DisplaceQuality.AdmissionCostLimit"/>. It is calculated before the first <c>QueryFeatures</c> call,
    /// so a dense texture is refused with a stated resource reason instead of being allocated; the caller then
    /// reports the feature-candidate route as UNRESOLVED_BY_RESOURCE, never as NoFeature. No cache, no second budget.
    /// </summary>
    internal static bool TryAdmitFeatureIndex(int width, int height, out long worstCaseBytes, out string? reason)
    {
        worstCaseBytes = 0L;
        reason = null;
        if (width <= 0 || height <= 0)
        {
            reason = "the processed texture has no texels to index";
            return false;
        }

        worstCaseBytes = (long)width * height * FeatureIndexWorstCaseBytesPerTexel;
        double ledger = DisplaceQuality.AdmissionCostLimit;
        if (!double.IsFinite(ledger) || worstCaseBytes > ledger)
        {
            reason = FormattableString.Invariant(
                $"the R4a feature index worst case is {worstCaseBytes} bytes, above the {ledger:R} byte solve admission ledger; the feature-candidate route is UNRESOLVED_BY_RESOURCE (search not executed), never a no-feature result");
            return false;
        }

        return true;
    }

    /// <summary>
    /// One corner of the current triangle as the production chain will displace it: the original Source point and
    /// normal at that corner's own parameter, then that field displacement applied once, giving
    /// <c>X_i = P0_i + D_i*N0_i</c>. The triangle's own surface at a parameter is the barycentric of these three
    /// displaced corners, never the barycentric of the undisplaced base positions.
    /// <para>
    /// The resolved sample must carry the triangle's declared source identity: a point evaluated on a different native
    /// face, or on the other side of the same face, is never the corner of this triangle, so the mismatch returns
    /// false and the caller refuses the triangle with its existing typed reason instead of building a surface from the
    /// wrong source.
    /// </para>
    /// </summary>
    internal static bool TryResolveDisplacedCorner(
        int origFace,
        Point2d cornerUv,
        int expectedSourceFace,
        GeometrySourceSide expectedSide,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        FeatureAwareAdaptiveRefiner.SourceSampleProbe? sourceSampleProbe,
        out Point3d displacedPoint)
    {
        displacedPoint = default;
        if (sourceSampleProbe is null || !cornerUv.IsValid ||
            !sourceSampleProbe(origFace, cornerUv, out GeometrySourceEvaluation sample) ||
            !sample.Point.IsValid ||
            (expectedSourceFace >= 0 && sample.SourceFaceIndex != expectedSourceFace) ||
            sample.Side != expectedSide ||
            !SpatialProjection.TryProject(
                placement,
                sample.Point.X, sample.Point.Y, sample.Point.Z,
                sample.Normal.X, sample.Normal.Y, sample.Normal.Z,
                out SpatialProjectionCoordinates coordinates) ||
            !processedField.TryDisplacement(coordinates, neutral, height, out double displacement))
        {
            return false;
        }

        displacedPoint = new Point3d(
            sample.Point.X + (sample.Normal.X * displacement),
            sample.Point.Y + (sample.Normal.Y * displacement),
            sample.Point.Z + (sample.Normal.Z * displacement));
        return displacedPoint.IsValid;
    }

    /// <summary>
    /// Localizes the real processed-texture features inside one current triangle's physical coverage and measures
    /// what inserting one would save. The triangle is qualified per placement chart: every chart its corner normals
    /// actually carry a positive <c>|n|^4</c> weight on is inverted and queried through that chart only, and each
    /// candidate is attributed to the chart whose production weight dominates at its own source location. A
    /// single-chart planar triangle resolves exactly its one chart, so nothing about its result changes; a patch
    /// whose participating charts are all mirror-unstable or singular is the typed
    /// <see cref="FeatureLocalizationState.NonPlanarProjection"/> refusal rather than an approximation.
    /// <para>
    /// Each participating chart's coverage rectangle is the axis-aligned box of its corners' authoritative
    /// <c>TryProject</c> phases, so every mirror sign the projection already applied is inside those phases. Each
    /// intersected integer repeat tile is enumerated separately and queried on its own clipped rectangle: a multi-tile
    /// coverage is never collapsed to the base tile, and <c>(chart, TileU, TileV, texel)</c> is one candidate instance.
    /// </para>
    /// <para>
    /// The triangle's own surface at a candidate parameter is the barycentric of its three DISPLACED corners
    /// <c>X_i = P0_i + D_i*N0_i</c>, resolved once per triangle through the same source probe and the same processed
    /// field the production chain uses (three source evaluations and three field samples per localized triangle),
    /// and the residual <c>||Phi(q) - M_current(q)||</c> is then a true representation error: a triangle whose
    /// displaced surface already carries the field measures about zero there, while a feature its surface misses
    /// measures that feature's full depth. The field sample and the residual use the production BLENDED normal
    /// weights at the candidate's own location, never a per-axis substitute.
    /// </para>
    /// <para>
    /// An empty <c>QueryFeatures</c> result means only that this index found no candidate under its own direction-only
    /// 8-neighbour rule (peaks, valleys and structural ridge/valley/plateau-lip edges on the fixed 16x16 texel
    /// buckets with no magnitude gate; the correction landed at main <c>cf16834</c>, PR #1569). It is neither a
    /// zero-error nor a no-refinement claim: a smooth non-plateau gradient is not an index candidate and remains the
    /// existing curvature/chord path's job, while the residual is always measured from the real processed field,
    /// never the index value, so every nominated texel carries its true height.
    /// No Mesh, split, decision, budget, ceiling or pass is touched.
    /// </para>
    /// </summary>
    internal static FeatureLocalizationResult LocalizeTriangleFeatures(
        FeatureAwareAdaptiveRefiner.Tri tri,
        IReadOnlyList<Point3d> pos,
        IReadOnlyList<Vector3d> norm,
        IReadOnlyList<Point2d> uv,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        FeatureAwareAdaptiveRefiner.SourceSampleProbe? sourceSampleProbe)
    {
        var result = new FeatureLocalizationResult();
        if (sourceSampleProbe is null || tri.SourceFace < 0 || tri.OrigFace < 0 ||
            tri.V0 < 0 || tri.V1 < 0 || tri.V2 < 0 ||
            tri.V0 >= pos.Count || tri.V1 >= pos.Count || tri.V2 >= pos.Count ||
            tri.V0 >= norm.Count || tri.V1 >= norm.Count || tri.V2 >= norm.Count ||
            tri.V0 >= uv.Count || tri.V1 >= uv.Count || tri.V2 >= uv.Count)
        {
            return Refuse(result, FeatureLocalizationState.SourceUnproven,
                "no resolved declared source face, corner source parameter or source probe");
        }

        Point3d p0 = pos[tri.V0];
        Point3d p1 = pos[tri.V1];
        Point3d p2 = pos[tri.V2];
        Vector3d n0 = norm[tri.V0];
        Vector3d n1 = norm[tri.V1];
        Vector3d n2 = norm[tri.V2];
        Point2d uv0 = uv[tri.V0];
        Point2d uv1 = uv[tri.V1];
        Point2d uv2 = uv[tri.V2];
        if (!p0.IsValid || !p1.IsValid || !p2.IsValid ||
            !uv0.IsValid || !uv1.IsValid || !uv2.IsValid)
        {
            return Refuse(result, FeatureLocalizationState.SourceUnproven,
                "a corner position or source parameter is invalid");
        }

        if (!SpatialProjection.TryProject(placement, p0.X, p0.Y, p0.Z, n0.X, n0.Y, n0.Z, out SpatialProjectionCoordinates c0) ||
            !SpatialProjection.TryProject(placement, p1.X, p1.Y, p1.Z, n1.X, n1.Y, n1.Z, out SpatialProjectionCoordinates c1) ||
            !SpatialProjection.TryProject(placement, p2.X, p2.Y, p2.Z, n2.X, n2.Y, n2.Z, out SpatialProjectionCoordinates c2))
        {
            return Refuse(result, FeatureLocalizationState.NonPlanarProjection,
                "a corner projection is degenerate or non-finite");
        }

        // Per-axis patch-chart qualification. A chart participates when a corner normal carries a positive |n|^4
        // weight on it (the same dominance SpatialProjection.TryProject uses); it is usable only while its directed
        // mirror sign is the same at all three corners (no projection discontinuity inside the triangle) and its
        // corner-phase chart is non-singular. A planar single-chart triangle resolves exactly one chart, so its
        // coverage, query and candidate counts are unchanged; a blended (curved) triangle resolves every chart the
        // mapping actually uses, and each is inverted and queried on its own.
        var axisCharts = new FeatureRefinerDemandEvaluator.AxisChart[3];
        int usableCharts = 0;
        bool anySingularChart = false;
        for (int axis = 0; axis < 3; axis++)
        {
            if (FeatureRefinerDemandEvaluator.TryBuildAxisChart(placement, axis, c0, c1, c2, n0, n1, n2, out FeatureRefinerDemandEvaluator.AxisChart axisChart, out bool singular))
            {
                axisCharts[axis] = axisChart;
                usableCharts++;
            }
            else if (singular)
            {
                anySingularChart = true;
            }
        }

        if (usableCharts == 0)
        {
            if (anySingularChart)
            {
                return Refuse(result, FeatureLocalizationState.DegenerateCoverage,
                    "the triangle's projected coverage or source-parameter chart is singular");
            }

            return Refuse(result, FeatureLocalizationState.NonPlanarProjection,
                "the corner normals blend placement charts and no participating chart is a stable, non-singular chart of this patch; a blended projection is not localized");
        }

        for (int axis = 0; axis < 3; axis++)
        {
            if (axisCharts[axis].IsUsable)
            {
                result.TilesU = Math.Max(result.TilesU, axisCharts[axis].TilesU);
                result.TilesV = Math.Max(result.TilesV, axisCharts[axis].TilesV);
                result.TileInstances += axisCharts[axis].TilesU * axisCharts[axis].TilesV;
            }
        }

        // The corner phases and the corner source parameters are both affine coordinate charts of the same patch, so
        // the chart's own 2x2 solve inverts the placement projection back onto the declared source face. It uses the
        // corner correspondence the mesh already carries; it is never a world-space ClosestPoint guess.
        double uvx0 = uv0.X;
        double uvy0 = uv0.Y;
        double uvx1 = uv1.X - uvx0;
        double uvy1 = uv1.Y - uvy0;
        double uvx2 = uv2.X - uvx0;
        double uvy2 = uv2.Y - uvy0;

        TextureField tex = processedField.ProcessedTexture;
        if (tex.FeatureIndexBuildCount == 0 &&
            !TryAdmitFeatureIndex(tex.Width, tex.Height, out _, out string? admissionReason))
        {
            return Refuse(result, FeatureLocalizationState.IndexNotAdmitted, admissionReason ?? string.Empty);
        }

        // The triangle's own DISPLACED surface: each corner is evaluated exactly as the production chain displaces
        // it (original Source point and normal at the corner's parameter, that field displacement applied once), so
        // M_current(q) is the barycentric of X_0/X_1/X_2. Using the undisplaced base positions instead would make
        // the residual collapse to |D| and let a plateau triangle outrank the pit it is meant to capture. Three
        // source evaluations and three field samples are charged once per localized triangle.
        result.SourceEvaluations += 3;
        result.HeightSamples += 3;
        if (!TryResolveDisplacedCorner(
                tri.OrigFace, uv[tri.V0], tri.SourceFace, tri.SourceSide,
                placement, processedField, neutral, height, sourceSampleProbe,
                out Point3d displacedCorner0) ||
            !TryResolveDisplacedCorner(
                tri.OrigFace, uv[tri.V1], tri.SourceFace, tri.SourceSide,
                placement, processedField, neutral, height, sourceSampleProbe,
                out Point3d displacedCorner1) ||
            !TryResolveDisplacedCorner(
                tri.OrigFace, uv[tri.V2], tri.SourceFace, tri.SourceSide,
                placement, processedField, neutral, height, sourceSampleProbe,
                out Point3d displacedCorner2))
        {
            return Refuse(result, FeatureLocalizationState.SourceUnproven,
                "a corner of the current triangle cannot be displaced from its own source sample");
        }

        // The one current-triangle identity every candidate carries; R5 proves interiority through the candidate's
        // own barycentric weights, which are the same correspondence used below to map the parameter to both sides.
        var triangleIdentity = new CurrentTriangleIdentity(
            tri.V0, tri.V1, tri.V2, tri.OrigFace, tri.SourceFace, tri.SourceSide);
        for (int axis = 0; axis < 3; axis++)
        {
            if (!axisCharts[axis].IsUsable)
            {
                continue;
            }

            FeatureRefinerDemandEvaluator.AxisChart chart = axisCharts[axis];
            for (int tileU = chart.TileUFirst; tileU <= chart.TileULast; tileU++)
            {
                double clippedMinU = Math.Max(tileU, chart.MinU);
                double clippedMaxU = Math.Min(tileU + 1.0, chart.MaxU);
                for (int tileV = chart.TileVFirst; tileV <= chart.TileVLast; tileV++)
                {
                    double clippedMinV = Math.Max(tileV, chart.MinV);
                    double clippedMaxV = Math.Min(tileV + 1.0, chart.MaxV);
                    if (clippedMaxU <= clippedMinU || clippedMaxV <= clippedMinV)
                    {
                        continue;
                    }

                    // One query per participating chart/tile, on that chart's own clipped rectangle. An empty result
                    // is the index's own candidate rule speaking, never "no refinement needed" and never a
                    // zero-error claim.
                    TextureFeatureQuery query = tex.QueryFeatures(clippedMinU, clippedMaxU, clippedMinV, clippedMaxV);
                    FeatureRefinerTextureAnalysis.CountAxisQuery(result, axis);
                    result.CandidatesVisited += query.CandidateVisits;
                    foreach (TextureFeatureCandidate feature in query.Features)
                    {
                        double du = (tileU + ((feature.TexelX + 0.5) / tex.Width)) - chart.U0;
                        double dv = (tileV + ((feature.TexelY + 0.5) / tex.Height)) - chart.V0;
                        double alpha = ((du * chart.Dv2) - (dv * chart.Du2)) / chart.Det;
                        double beta = ((chart.Du1 * dv) - (chart.Dv1 * du)) / chart.Det;
                        double slack = 1e-9 * (1.0 + Math.Abs(du) + Math.Abs(dv));
                        if (alpha < -slack || beta < -slack || alpha + beta > 1.0 + slack)
                        {
                            continue;
                        }

                        Point2d sourceUv = new Point2d(
                            uvx0 + (uvx1 * alpha) + (uvx2 * beta),
                            uvy0 + (uvy1 * alpha) + (uvy2 * beta));
                        if (!sourceUv.IsValid || !double.IsFinite(sourceUv.X) || !double.IsFinite(sourceUv.Y))
                        {
                            continue;
                        }

                        result.SourceEvaluations++;
                        if (!sourceSampleProbe(tri.OrigFace, sourceUv, out GeometrySourceEvaluation sample) ||
                            !sample.Point.IsValid)
                        {
                            continue;
                        }

                        // The same geometric identity the corner resolution proves: a candidate whose source
                        // evaluation lands on a different native face, or on the other side of this face, is not a
                        // point of this triangle at all. That is the existing typed refusal, never a silently
                        // dropped candidate.
                        if ((tri.SourceFace >= 0 && sample.SourceFaceIndex != tri.SourceFace) ||
                            sample.Side != tri.SourceSide)
                        {
                            return Refuse(result, FeatureLocalizationState.SourceUnproven,
                                "a candidate source sample disagrees with the triangle's declared source identity");
                        }

                        // D comes from the real processed field at the original source point and normal, exactly
                        // the production displacement path; the index value and its direction-only rule never enter
                        // this number. TryProject is the production blend: one call returns the three charts' phases
                        // and their |n|^4 weights at this one location.
                        if (!SpatialProjection.TryProject(
                                placement,
                                sample.Point.X, sample.Point.Y, sample.Point.Z,
                                sample.Normal.X, sample.Normal.Y, sample.Normal.Z,
                                out SpatialProjectionCoordinates sampleCoordinates))
                        {
                            continue;
                        }

                        // The forward physical phase check: the evaluated source point must project back into the
                        // candidate's own texel cell in the chart it was inverted through. A point whose parameter
                        // and phase disagree is not a demand for this texel and is rejected and counted, never
                        // inserted.
                        double actualPhaseU = FeatureRefinerDemandEvaluator.AxisPhaseU(sampleCoordinates, axis);
                        double actualPhaseV = FeatureRefinerDemandEvaluator.AxisPhaseV(sampleCoordinates, axis);
                        double expectedPhaseU = tileU + ((feature.TexelX + 0.5) / tex.Width);
                        double expectedPhaseV = tileV + ((feature.TexelY + 0.5) / tex.Height);
                        if (Math.Abs(FeatureRefinerDemandEvaluator.DeltaRepeats(actualPhaseU - expectedPhaseU)) > 0.5 / tex.Width ||
                            Math.Abs(FeatureRefinerDemandEvaluator.DeltaRepeats(actualPhaseV - expectedPhaseV)) > 0.5 / tex.Height)
                        {
                            result.ForwardPhaseRejects++;
                            continue;
                        }

                        // ATTRIBUTION: the production blend at this candidate's own location must be dominated by
                        // the chart its texel was found in, so a texel of another chart is never guessed into this
                        // one. A tie has no dominant chart at all.
                        if (!FeatureRefinerTextureAnalysis.IsDominantChart(sampleCoordinates, axis))
                        {
                            result.AttributionRejects++;
                            continue;
                        }

                        // The field sample is the production BLENDED value at this location: all three chart
                        // samples weighted by the same |n|^4 weights that decided attribution. It is never a
                        // per-axis substitute.
                        result.HeightSamples++;
                        if (!processedField.TryDisplacement(sampleCoordinates, neutral, height, out double displacement))
                        {
                            continue;
                        }

                        // M_current(q) is the current triangle's own DISPLACED surface at this same source
                        // parameter: the barycentric of the three displaced corners X_i = P0_i + D_i*N0_i. Phi(q) is
                        // P0 + D*N0 with D applied exactly once from the real processed field, so the residual is a
                        // true representation error, never the raw height and never a second application of it.
                        Point3d currentPoint = new Point3d(
                            displacedCorner0.X + ((displacedCorner1.X - displacedCorner0.X) * alpha) +
                                ((displacedCorner2.X - displacedCorner0.X) * beta),
                            displacedCorner0.Y + ((displacedCorner1.Y - displacedCorner0.Y) * alpha) +
                                ((displacedCorner2.Y - displacedCorner0.Y) * beta),
                            displacedCorner0.Z + ((displacedCorner1.Z - displacedCorner0.Z) * alpha) +
                                ((displacedCorner2.Z - displacedCorner0.Z) * beta));
                        Point3d displacedPoint = new Point3d(
                            sample.Point.X + (sample.Normal.X * displacement),
                            sample.Point.Y + (sample.Normal.Y * displacement),
                            sample.Point.Z + (sample.Normal.Z * displacement));
                        double residual = displacedPoint.DistanceTo(currentPoint);
                        if (!double.IsFinite(residual))
                        {
                            continue;
                        }

                        result.Candidates.Add(new FeatureLocalizationCandidate(
                            triangleIdentity,
                            1.0 - alpha - beta,
                            alpha,
                            beta,
                            tileU,
                            tileV,
                            feature.TexelX,
                            feature.TexelY,
                            feature.Kind,
                            axis,
                            sample.SourceFaceIndex,
                            sample.Side,
                            sourceUv,
                            sample.Point,
                            sample.Normal,
                            displacement,
                            currentPoint,
                            residual));
                        if (residual > result.MaxResidual)
                        {
                            result.MaxResidual = residual;
                        }
                    }
                }
            }
        }

        return result;
    }

    internal static FeatureLocalizationResult Refuse(
        FeatureLocalizationResult result,
        FeatureLocalizationState state,
        string reason)
    {
        result.State = state;
        result.Reason = reason;
        return result;
    }
}
