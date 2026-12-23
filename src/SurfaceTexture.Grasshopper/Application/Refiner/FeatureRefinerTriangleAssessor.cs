using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Triangle witness caching, refinement predicates and error assessment.</summary>
internal static class FeatureRefinerTriangleAssessor
{
    /// <summary>
    /// The seven texture samples the Phase-1 decision and its observation-only assessment both read: the three
    /// corners, the three edge midpoints and the centroid. A triangle pays for them once per pass, and the second
    /// reader of the pass reuses the values instead of repeating the same projection and field lookup.
    /// </summary>
    internal struct TriangleWitness
    {
        internal bool Attempted;
        internal bool Loaded;
        internal double S0;
        internal double S1;
        internal double S2;
        internal double S01;
        internal double S12;
        internal double S20;
        internal double SCentroid;
    }

    /// <summary>
    /// Evaluates the triangle's seven witness samples once and remembers the outcome, failure included, so a triangle
    /// the samples cannot resolve is not sampled again by the assessment. The sample points, their order and the
    /// short-circuiting are exactly the ones the decision used when it evaluated them itself.
    /// </summary>
    internal static bool TryEnsureTriangleWitness(
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        Point3d p0,
        Point3d p1,
        Point3d p2,
        Vector3d n0,
        Vector3d n1,
        Vector3d n2,
        ref TriangleWitness witness)
    {
        if (witness.Attempted)
        {
            return witness.Loaded;
        }

        witness.Attempted = true;
        witness.Loaded =
            FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, p0, n0, out witness.S0) &&
            FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, p1, n1, out witness.S1) &&
            FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, p2, n2, out witness.S2) &&
            FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, 0.5 * (p0 + p1), InterpolateNormal(n0, n1), out witness.S01) &&
            FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, 0.5 * (p1 + p2), InterpolateNormal(n1, n2), out witness.S12) &&
            FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, 0.5 * (p2 + p0), InterpolateNormal(n2, n0), out witness.S20) &&
            FeatureRefinerTextureAnalysis.TrySamplePoint(
                placement, processedField, (p0 + p1 + p2) / 3.0, InterpolateNormal(n0 + n1, n2), out witness.SCentroid);
        return witness.Loaded;
    }

    internal static bool ShouldRefineTriangle(
        FeatureAwareAdaptiveRefiner.Tri tri,
        List<Point3d> pos,
        List<Vector3d> norm,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        TextureField tex,
        double padU,
        double padV,
        double effectiveFeatureEdge,
        double captureEdgeScale,
        double minPeriod,
        double chordHeightTol,
        double absHeight,
        double documentTolerance)
    {
        // The standalone decision reads its own witness; the pass hands the shared one to the assessment.
        var witness = new TriangleWitness();
        return ShouldRefineTriangle(
            tri,
            pos,
            norm,
            placement,
            processedField,
            tex,
            padU,
            padV,
            effectiveFeatureEdge,
            captureEdgeScale,
            minPeriod,
            chordHeightTol,
            absHeight,
            documentTolerance,
            ref witness);
    }

    internal static bool ShouldRefineTriangle(
        FeatureAwareAdaptiveRefiner.Tri tri,
        List<Point3d> pos,
        List<Vector3d> norm,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        TextureField tex,
        double padU,
        double padV,
        double effectiveFeatureEdge,
        double captureEdgeScale,
        double minPeriod,
        double chordHeightTol,
        double absHeight,
        double documentTolerance,
        ref TriangleWitness witness)
    {
        Point3d p0 = pos[tri.V0];
        Point3d p1 = pos[tri.V1];
        Point3d p2 = pos[tri.V2];

        double l0 = p1.DistanceTo(p2);
        double l1 = p2.DistanceTo(p0);
        double l2 = p0.DistanceTo(p1);
        double maxEdge = Math.Max(l0, Math.Max(l1, l2));

        Vector3d n0 = norm[tri.V0];
        Vector3d n1 = norm[tri.V1];
        Vector3d n2 = norm[tri.V2];
        double minDot = Math.Min(n0 * n1, Math.Min(n1 * n2, n2 * n0));

        // Physically tie flat-region discrimination to document tolerance and requested relief magnitude.
        double minObservableDelta = Math.Max(documentTolerance * 0.25, absHeight * 0.002);
        double flatRangeTol = absHeight > 1e-12
            ? Math.Min(0.004, minObservableDelta / absHeight)
            : 0.002;

        // Stop if longest edge already meets finest target resolution. The stop alone answers this triangle, so the
        // padded window scan below is paid only by the triangles the stop does not already refuse.
        if (maxEdge <= effectiveFeatureEdge * 1.05)
        {
            return false;
        }

        bool hasTexRange = TryQueryTriangleTextureRange(
            p0, p1, p2, n0, n1, n2, placement, tex, padU, padV, out double texRange);

        // Preserve underlying CAD curvature without over-tessellating smooth texture-flat curved patches:
        // linear triangle chord sagitta ~= (1/8) * deltaNormal * edgeLength.
        double maxChordNorm = Math.Sqrt(Math.Max(0.0, 2.0 * (1.0 - Math.Min(1.0, minDot))));
        double curvatureSagitta = 0.125 * maxChordNorm * maxEdge;
        double curvatureSagittaTol = Math.Max(documentTolerance * 5.0, Math.Min(effectiveFeatureEdge * 0.08, chordHeightTol * 2.0));
        if (curvatureSagitta > curvatureSagittaTol)
        {
            return true;
        }

        // The hoisted padded UV AABB range with the 7-point residual checks, applied uniformly on planar and
        // curved surfaces.
        if (hasTexRange)
        {
            // Flat background protection: mathematically proven negligible relief variation -> DO NOT SPLIT.
            if (texRange <= flatRangeTol)
            {
                return false;
            }

            // Truly huge seed triangles containing an interior feature must split before local sampling.
            if (maxEdge > captureEdgeScale * 1.6)
            {
                return true;
            }

            // Evaluate 7 points (plus 3 interior points for plateau exemption on narrow rib tops). The seven are
            // the pass's shared witness: the observation-only assessment reuses them instead of re-sampling the
            // same points for its ledger counters.
            if (TryEnsureTriangleWitness(placement, processedField, p0, p1, p2, n0, n1, n2, ref witness))
            {
                Point3d pc = (p0 + p1 + p2) / 3.0;
                Vector3d nc = InterpolateNormal(n0 + n1, n2);
                double s0 = witness.S0;
                double s1 = witness.S1;
                double s2 = witness.S2;
                double sm01 = witness.S01;
                double sm12 = witness.S12;
                double sm20 = witness.S20;
                double sc = witness.SCentroid;
                double min7 = Math.Min(Math.Min(Math.Min(s0, s1), Math.Min(s2, sc)), Math.Min(sm01, Math.Min(sm12, sm20)));
                double max7 = Math.Max(Math.Max(Math.Max(s0, s1), Math.Max(s2, sc)), Math.Max(sm01, Math.Max(sm12, sm20)));

                // Plateau interior exemption: if all 7 samples + 3 median midpoints lie on the same
                // flat plateau/trough (even if padded UV AABB grazed a slope outside), stop subdividing
                // unless an unpadded pyramid query proves a narrow groove or ridge sits strictly inside.
                double flatBand = Math.Max(flatRangeTol * 1.5, 0.004);
                if ((max7 - min7 <= flatBand || absHeight * (max7 - min7) <= documentTolerance * 1.5) &&
                    maxEdge <= minPeriod * 0.25)
                {
                    bool hasNarrowInteriorFeature =
                        maxEdge > effectiveFeatureEdge * 1.3 &&
                        TryQueryTriangleTextureRange(p0, p1, p2, n0, n1, n2, placement, tex, 0.0, 0.0, out double exactRange) &&
                        exactRange - (max7 - min7) > Math.Max(flatRangeTol * 2.0, 0.03);
                    if (hasNarrowInteriorFeature)
                    {
                        return true;
                    }

                    bool interiorFlat = maxEdge <= captureEdgeScale * 0.75;
                    if (!interiorFlat &&
                        FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, 0.5 * (p0 + pc), InterpolateNormal(n0, nc), out double si0) &&
                        FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, 0.5 * (p1 + pc), InterpolateNormal(n1, nc), out double si1) &&
                        FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, 0.5 * (p2 + pc), InterpolateNormal(n2, nc), out double si2))
                    {
                        double min10 = Math.Min(min7, Math.Min(si0, Math.Min(si1, si2)));
                        double max10 = Math.Max(max7, Math.Max(si0, Math.Max(si1, si2)));
                        interiorFlat = (max10 - min10 <= flatBand) || (absHeight * (max10 - min10) <= documentTolerance * 1.5);
                    }

                    if (interiorFlat)
                    {
                        return false;
                    }
                }

                if (maxEdge > captureEdgeScale)
                {
                    return true;
                }

                double err01 = Math.Abs(sm01 - (0.5 * (s0 + s1)));
                double err12 = Math.Abs(sm12 - (0.5 * (s1 + s2)));
                double err20 = Math.Abs(sm20 - (0.5 * (s2 + s0)));
                double errC = Math.Abs(sc - ((s0 + s1 + s2) / 3.0));
                double maxErrHeight = Math.Max(Math.Max(err01, err12), Math.Max(err20, errC)) * absHeight;

                // Keep low-curvature linear ramps at moderate density; reserve finest triangles for rims/peaks.
                if (maxErrHeight <= chordHeightTol && maxEdge <= Math.Max(effectiveFeatureEdge * 2.1, minPeriod * 0.04))
                {
                    return false;
                }

                return true;
            }

            return true;
        }

        return maxEdge > effectiveFeatureEdge * 1.6;
    }

    internal static Vector3d InterpolateNormal(Vector3d a, Vector3d b)
    {
        Vector3d sum = a + b;
        return FeatureRefinerStarCommit.TryUnitize(ref sum) ? sum : a;
    }

    internal static bool TryQueryTriangleTextureRange(
        Point3d p0,
        Point3d p1,
        Point3d p2,
        Vector3d n0,
        Vector3d n1,
        Vector3d n2,
        SpatialProjectionPlacement placement,
        TextureField tex,
        double padU,
        double padV,
        out double maxRange)
    {
        maxRange = 0.0;
        if (!SpatialProjection.TryProject(
                placement, p0.X, p0.Y, p0.Z, n0.X, n0.Y, n0.Z, out SpatialProjectionCoordinates c0) ||
            !SpatialProjection.TryProject(
                placement, p1.X, p1.Y, p1.Z, n1.X, n1.Y, n1.Z, out SpatialProjectionCoordinates c1) ||
            !SpatialProjection.TryProject(
                placement, p2.X, p2.Y, p2.Z, n2.X, n2.Y, n2.Z, out SpatialProjectionCoordinates c2))
        {
            return false;
        }

        double range = 0.0;
        bool anyChannel = false;

        if (Math.Max(c0.Wz, Math.Max(c1.Wz, c2.Wz)) > 1e-4)
        {
            double minU = Math.Min(c0.Uxy, Math.Min(c1.Uxy, c2.Uxy)) - padU;
            double maxU = Math.Max(c0.Uxy, Math.Max(c1.Uxy, c2.Uxy)) + padU;
            double minV = Math.Min(c0.Vxy, Math.Min(c1.Vxy, c2.Vxy)) - padV;
            double maxV = Math.Max(c0.Vxy, Math.Max(c1.Vxy, c2.Vxy)) + padV;
            tex.SampleRepeatRange(minU, maxU, minV, maxV, out double minS, out double maxS);
            range = Math.Max(range, maxS - minS);
            anyChannel = true;
        }

        if (Math.Max(c0.Wy, Math.Max(c1.Wy, c2.Wy)) > 1e-4)
        {
            double minU = Math.Min(c0.Uxz, Math.Min(c1.Uxz, c2.Uxz)) - padU;
            double maxU = Math.Max(c0.Uxz, Math.Max(c1.Uxz, c2.Uxz)) + padU;
            double minV = Math.Min(c0.Vxz, Math.Min(c1.Vxz, c2.Vxz)) - padV;
            double maxV = Math.Max(c0.Vxz, Math.Max(c1.Vxz, c2.Vxz)) + padV;
            tex.SampleRepeatRange(minU, maxU, minV, maxV, out double minS, out double maxS);
            range = Math.Max(range, maxS - minS);
            anyChannel = true;
        }

        if (Math.Max(c0.Wx, Math.Max(c1.Wx, c2.Wx)) > 1e-4)
        {
            double minU = Math.Min(c0.Uyz, Math.Min(c1.Uyz, c2.Uyz)) - padU;
            double maxU = Math.Max(c0.Uyz, Math.Max(c1.Uyz, c2.Uyz)) + padU;
            double minV = Math.Min(c0.Vyz, Math.Min(c1.Vyz, c2.Vyz)) - padV;
            double maxV = Math.Max(c0.Vyz, Math.Max(c1.Vyz, c2.Vyz)) + padV;
            tex.SampleRepeatRange(minU, maxU, minV, maxV, out double minS, out double maxS);
            range = Math.Max(range, maxS - minS);
            anyChannel = true;
        }

        maxRange = range;
        return anyChannel;
    }

    /// <summary>
    /// The same zero-padded range query, keeping what the single-range copy drops: the lowest channel minimum and
    /// the highest channel maximum. The blended field is a convex combination of the three channel samples with
    /// non-negative weights that sum to one, so its value always lies between those two channel levels, even when the
    /// triplanar weights change across the triangle. That level span is what lets a channel-constant triangle with
    /// different channel heights be refused as a constant field instead of passing on three individually constant
    /// channels. Each channel prefers <see cref="TextureField.SampleRepeatRangeExact"/> and reports through
    /// <paramref name="usedExactBound"/> whether every active channel got the exact bound.
    /// </summary>
    internal static bool TryQueryTriangleBlendBound(
        Point3d p0,
        Point3d p1,
        Point3d p2,
        Vector3d n0,
        Vector3d n1,
        Vector3d n2,
        SpatialProjectionPlacement placement,
        TextureField tex,
        out double maxChannelRange,
        out double blendMin,
        out double blendMax,
        out bool usedExactBound)
    {
        maxChannelRange = 0.0;
        blendMin = 0.0;
        blendMax = 0.0;
        usedExactBound = false;
        if (!SpatialProjection.TryProject(
                placement, p0.X, p0.Y, p0.Z, n0.X, n0.Y, n0.Z, out SpatialProjectionCoordinates c0) ||
            !SpatialProjection.TryProject(
                placement, p1.X, p1.Y, p1.Z, n1.X, n1.Y, n1.Z, out SpatialProjectionCoordinates c1) ||
            !SpatialProjection.TryProject(
                placement, p2.X, p2.Y, p2.Z, n2.X, n2.Y, n2.Z, out SpatialProjectionCoordinates c2))
        {
            return false;
        }

        double range = 0.0;
        double lowest = double.PositiveInfinity;
        double highest = double.NegativeInfinity;
        bool anyChannel = false;
        bool allChannelsExact = true;

        void Query(double maxWeight, double u0, double v0, double u1, double v1, double u2, double v2)
        {
            if (maxWeight <= 1e-4)
            {
                return;
            }

            double minU = Math.Min(u0, Math.Min(u1, u2));
            double maxU = Math.Max(u0, Math.Max(u1, u2));
            double minV = Math.Min(v0, Math.Min(v1, v2));
            double maxV = Math.Max(v0, Math.Max(v1, v2));
            tex.SampleRepeatRangeExact(minU, maxU, minV, maxV, out double minS, out double maxS, out bool exact);
            allChannelsExact &= exact;
            range = Math.Max(range, maxS - minS);
            lowest = Math.Min(lowest, minS);
            highest = Math.Max(highest, maxS);
            anyChannel = true;
        }

        Query(Math.Max(c0.Wz, Math.Max(c1.Wz, c2.Wz)), c0.Uxy, c0.Vxy, c1.Uxy, c1.Vxy, c2.Uxy, c2.Vxy);
        Query(Math.Max(c0.Wy, Math.Max(c1.Wy, c2.Wy)), c0.Uxz, c0.Vxz, c1.Uxz, c1.Vxz, c2.Uxz, c2.Vxz);
        Query(Math.Max(c0.Wx, Math.Max(c1.Wx, c2.Wx)), c0.Uyz, c0.Vyz, c1.Uyz, c1.Vyz, c2.Uyz, c2.Vyz);

        if (!anyChannel)
        {
            return false;
        }

        maxChannelRange = range;
        blendMin = lowest;
        blendMax = highest;
        usedExactBound = allChannelsExact;
        return true;
    }

    /// <summary>
    /// Reads one triangle without changing anything: the observed range from the same seven samples the decision
    /// takes, the proven range (maximum per active channel), and the observability bound both are compared
    /// against. The proven range prefers the exact dilated-texel bound and falls back to the block-aligned pyramid
    /// for wide boxes; <see cref="TriangleAssessment.UsedExactBound"/> reports which was used.
    /// States are assigned in this order: SourceUnproven; Estimated when the range query cannot bound
    /// the whole triangle; ProvableConstant when the max channel range and the channel-level span are both inside
    /// the bound; UnresolvedFeature when the samples miss a feature the proven range sees, or the proven levels leave
    /// the affine corner bracket; ProvableAffine only for an agreeing-normal, non-degenerate triangle whose corner
    /// samples bound the proven levels and reproduce the seven samples affinely; Estimated otherwise.
    /// </summary>
    internal static TriangleAssessment AssessTriangle(
        FeatureAwareAdaptiveRefiner.Tri tri,
        IReadOnlyList<Point3d> pos,
        IReadOnlyList<Vector3d> norm,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        double height,
        double documentTolerance,
        double effectiveFeatureEdge,
        double chordHeightTol)
    {
        // The standalone assessment reads its own witness; the pass hands it the decision's shared one.
        var witness = new TriangleWitness();
        return AssessTriangle(
            tri,
            pos,
            norm,
            placement,
            processedField,
            height,
            documentTolerance,
            effectiveFeatureEdge,
            chordHeightTol,
            ref witness);
    }

    internal static TriangleAssessment AssessTriangle(
        FeatureAwareAdaptiveRefiner.Tri tri,
        IReadOnlyList<Point3d> pos,
        IReadOnlyList<Vector3d> norm,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        double height,
        double documentTolerance,
        double effectiveFeatureEdge,
        double chordHeightTol,
        ref TriangleWitness witness)
    {
        double absHeight = Math.Abs(height);
        // The decision's own physical bound (ShouldRefineTriangle's minObservableDelta), in sample units.
        double minObservableDelta = Math.Max(documentTolerance * 0.25, absHeight * 0.002);
        double bound = absHeight > 1e-12 ? minObservableDelta / absHeight : double.PositiveInfinity;
        double flatRangeTol = absHeight > 1e-12 ? Math.Min(0.004, bound) : 0.002;

        Point3d p0 = pos[tri.V0];
        Point3d p1 = pos[tri.V1];
        Point3d p2 = pos[tri.V2];
        Vector3d n0 = norm[tri.V0];
        Vector3d n1 = norm[tri.V1];
        Vector3d n2 = norm[tri.V2];
        double maxEdge = Math.Max(p1.DistanceTo(p2), Math.Max(p2.DistanceTo(p0), p0.DistanceTo(p1)));
        double minDot = Math.Min(n0 * n1, Math.Min(n1 * n2, n2 * n0));

        // The decision's curvature tolerance; the chord sagitta is 0.125*sqrt(2*(1-minDot))*maxEdge, so the
        // agreeing-normal tilt is minDot >= 1 - 0.5*(curvatureSagittaTol/(0.125*maxEdge))^2.
        double curvatureSagittaTol = Math.Max(
            documentTolerance * 5.0,
            Math.Min(effectiveFeatureEdge * 0.08, chordHeightTol * 2.0));
        double sagittaPerDot = 0.125 * maxEdge;
        double normalTilt = sagittaPerDot > 0.0 ? curvatureSagittaTol / sagittaPerDot : double.PositiveInfinity;
        bool normalsAgree = minDot >= 1.0 - (0.5 * normalTilt * normalTilt);

        if (tri.SourceFace < 0)
        {
            return new TriangleAssessment(
                TriangleAssessmentState.SourceUnproven, 0.0, 0.0, bound, normalsAgree, false);
        }

        TextureField tex = processedField.ProcessedTexture;
        if (!TryQueryTriangleBlendBound(
                p0, p1, p2, n0, n1, n2, placement, tex,
                out double maxChannelRange, out double blendMin, out double blendMax, out bool usedExactBound))
        {
            return new TriangleAssessment(TriangleAssessmentState.Estimated, 0.0, 0.0, bound, normalsAgree, true);
        }

        double observedRange = 0.0;
        double affineResidual = double.PositiveInfinity;
        bool sampled = false;
        double s0 = 0.0;
        double s1 = 0.0;
        double s2 = 0.0;
        if (TryEnsureTriangleWitness(placement, processedField, p0, p1, p2, n0, n1, n2, ref witness))
        {
            double sm01 = witness.S01;
            double sm12 = witness.S12;
            double sm20 = witness.S20;
            double sc = witness.SCentroid;
            s0 = witness.S0;
            s1 = witness.S1;
            s2 = witness.S2;
            double min7 = Math.Min(Math.Min(Math.Min(s0, s1), Math.Min(s2, sc)), Math.Min(sm01, Math.Min(sm12, sm20)));
            double max7 = Math.Max(Math.Max(Math.Max(s0, s1), Math.Max(s2, sc)), Math.Max(sm01, Math.Max(sm12, sm20)));
            observedRange = max7 - min7;
            affineResidual = Math.Max(
                Math.Max(Math.Abs(sm01 - (0.5 * (s0 + s1))), Math.Abs(sm12 - (0.5 * (s1 + s2)))),
                Math.Max(Math.Abs(sm20 - (0.5 * (s2 + s0))), Math.Abs(sc - ((s0 + s1 + s2) / 3.0))));
            sampled = true;
        }

        if (maxChannelRange <= bound && blendMax - blendMin <= bound)
        {
            return new TriangleAssessment(
                TriangleAssessmentState.ProvableConstant, observedRange, maxChannelRange, bound, normalsAgree, true,
                usedExactBound);
        }

        if (!sampled)
        {
            return new TriangleAssessment(
                TriangleAssessmentState.Estimated, 0.0, maxChannelRange, bound, normalsAgree, true, usedExactBound);
        }

        // An interior feature the samples miss: the same test and the same two limits the decision uses.
        if (maxChannelRange - observedRange > Math.Max(flatRangeTol * 2.0, 0.03))
        {
            return new TriangleAssessment(
                TriangleAssessmentState.UnresolvedFeature, observedRange, maxChannelRange, bound, normalsAgree, true,
                usedExactBound);
        }

        bool nonDegenerate =
            (p1 - p0).Length > 1e-12 &&
            Vector3d.CrossProduct(p1 - p0, p2 - p0).Length > 1e-12;
        if (normalsAgree && nonDegenerate)
        {
            // The affine fit through the three corner samples is unique for a non-degenerate triangle, and an
            // affine function attains its extrema on a triangle at its corners, so these are its UV-corner bounds.
            double affineMin = Math.Min(s0, Math.Min(s1, s2));
            double affineMax = Math.Max(s0, Math.Max(s1, s2));
            if (blendMax <= affineMax + bound &&
                blendMin >= affineMin - bound &&
                affineResidual <= bound)
            {
                return new TriangleAssessment(
                    TriangleAssessmentState.ProvableAffine, observedRange, maxChannelRange, bound, normalsAgree, true,
                    usedExactBound);
            }

            return new TriangleAssessment(
                TriangleAssessmentState.UnresolvedFeature, observedRange, maxChannelRange, bound, normalsAgree, true,
                usedExactBound);
        }

        return new TriangleAssessment(
            TriangleAssessmentState.Estimated, observedRange, maxChannelRange, bound, normalsAgree, true,
            usedExactBound);
    }
}
