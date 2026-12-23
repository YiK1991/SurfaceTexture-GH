using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Star move admission, barycentric checks and vector utilities.</summary>
internal static class FeatureRefinerStarCommit
{
    /// <summary>
    /// The admission and write step of one vertex move onto its star. The well-shaped floor is applied to the
    /// candidate; the position that is actually committed — which may be the original-surface re-projection of that
    /// candidate — is then validated, re-sampled and written. A non-null iso target also holds the committed sample
    /// to the same admission band, because that sample is the value the vertex stores.
    /// </summary>
    /// <returns>True when the move was written; false leaves the star exactly as it was.</returns>
    internal static bool TryCommitVertexMoveOnStar(
        int v,
        Point3d pCand,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        FeatureAwareAdaptiveRefiner.SourceEvaluationProbe? sourceProbe,
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<bool> placed,
        int[] vTriOffsets,
        int[] vTriFlat,
        out double committedSample,
        double? isoTarget = null)
    {
        committedSample = 0.0;
        int start = vTriOffsets[v];
        int end = vTriOffsets[v + 1];
        Vector3d refN = norm[v];

        // Check every incident triangle remains valid and well-shaped after moving v -> pCand.
        double bestContainScore = double.NegativeInfinity;
        int bestTriIdx = -1;
        double bestW0 = 0.0, bestW1 = 0.0, bestW2 = 0.0;

        for (int k = start; k < end; k++)
        {
            int ti = vTriFlat[k];
            FeatureAwareAdaptiveRefiner.Tri tr = tris[ti];

            Point3d p0Orig = pos[tr.V0];
            Point3d p1Orig = pos[tr.V1];
            Point3d p2Orig = pos[tr.V2];
            double origArea = FeatureRefinerMeshBuilder.TriangleArea(p0Orig, p1Orig, p2Orig);

            Point3d p0New = tr.V0 == v ? pCand : p0Orig;
            Point3d p1New = tr.V1 == v ? pCand : p1Orig;
            Point3d p2New = tr.V2 == v ? pCand : p2Orig;
            if (!IsWellShapedPositiveTri(p0New, p1New, p2New, refN, FeatureAwareAdaptiveRefiner.MinStarShapeQuality, out double newArea) ||
                newArea < origArea * 0.25)
            {
                return false;
            }

            if (TryComputeBarycentric2D(p0Orig, p1Orig, p2Orig, pCand, out double w0, out double w1, out double w2))
            {
                double score = Math.Min(w0, Math.Min(w1, w2));
                if (score > bestContainScore)
                {
                    bestContainScore = score;
                    bestTriIdx = ti;
                    bestW0 = w0;
                    bestW1 = w1;
                    bestW2 = w2;
                }
            }
        }

        if (bestTriIdx < 0)
        {
            return false;
        }

        FeatureAwareAdaptiveRefiner.Tri hostTri = tris[bestTriIdx];
        FeatureAwareAdaptiveRefiner.Vec4 newL = new FeatureAwareAdaptiveRefiner.Vec4(
            (bestW0 * hostTri.L0.W0) + (bestW1 * hostTri.L1.W0) + (bestW2 * hostTri.L2.W0),
            (bestW0 * hostTri.L0.W1) + (bestW1 * hostTri.L1.W1) + (bestW2 * hostTri.L2.W1),
            (bestW0 * hostTri.L0.W2) + (bestW1 * hostTri.L1.W2) + (bestW2 * hostTri.L2.W2),
            (bestW0 * hostTri.L0.W3) + (bestW1 * hostTri.L1.W3) + (bestW2 * hostTri.L2.W3));

        Point2d uv0 = uv[hostTri.V0];
        Point2d uv1 = uv[hostTri.V1];
        Point2d uv2 = uv[hostTri.V2];
        Point2d newUv = (uv0.IsValid && uv1.IsValid && uv2.IsValid)
            ? new Point2d(
                (bestW0 * uv0.X) + (bestW1 * uv1.X) + (bestW2 * uv2.X),
                (bestW0 * uv0.Y) + (bestW1 * uv1.Y) + (bestW2 * uv2.Y))
            : uv[v];

        Point3d finalPos = pCand;
        Vector3d finalNormal = refN;
        bool newPlaced = false;
        if (sourceProbe is not null && hostTri.OrigFace >= 0 && newUv.IsValid &&
            sourceProbe(hostTri.OrigFace, newUv, out Point3d surfPos, out Vector3d surfNormal) && surfPos.IsValid)
        {
            finalPos = surfPos;
            newPlaced = true;

            // A source-placed vertex takes the original-surface normal at its committed parameter; the pre-move
            // interpolation describes the point it moved away from. An unusable normal keeps the interpolated one.
            Vector3d unitNormal = surfNormal;
            if (TryUnitize(ref unitNormal))
            {
                finalNormal = unitNormal;
            }
        }

        // The stored field value must describe the position and normal that are actually committed, not the candidate
        // the star check approved. A committed point that cannot be sampled refuses the move before anything is
        // written, so no stale candidate value can survive as the vertex's sample.
        if (!FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, finalPos, finalNormal, out committedSample))
        {
            return false;
        }

        // The caller's iso admission tested the candidate; the vertex stores the committed sample instead. That
        // committed value is the authoritative admission, and it is checked before the write below, so a refusal
        // leaves the star untouched. Null keeps the earlier candidate-only behaviour.
        if (isoTarget is double target && Math.Abs(committedSample - target) > FeatureAwareAdaptiveRefiner.IsoTargetAdmissionBand)
        {
            return false;
        }

        // A disagreement with the discrete star refuses the move and leaves the star exactly as it was.
        if (!TryCommitResolvedStarMove(v, newUv, newL, finalPos, newPlaced, tris, pos, uv, placed, vTriOffsets, vTriFlat))
        {
            return false;
        }

        if (newPlaced)
        {
            norm[v] = finalNormal;
        }

        return true;
    }

    /// <summary>
    /// The original-surface evaluation behind <see cref="FeatureAwareAdaptiveRefiner.SourceEvaluationProbe"/> for this solve's prepared item.
    /// </summary>
    internal static FeatureAwareAdaptiveRefiner.SourceEvaluationProbe CreateSourceProbe(PreparedGeometryItem sourcePrepared)
    {
        return (int originalFaceIndex, Point2d sourceParameter, out Point3d point, out Vector3d normal) =>
        {
            point = Point3d.Unset;
            normal = Vector3d.Unset;
            if (!sourcePrepared.TryEvaluateSource(originalFaceIndex, sourceParameter, out GeometrySourceEvaluation evaluation) ||
                !evaluation.Point.IsValid)
            {
                return false;
            }

            point = evaluation.Point;
            normal = evaluation.Normal;
            return true;
        };
    }

    /// <summary>
    /// The admission and write step of a vertex move onto its star: validates the position that will actually be
    /// committed, then writes it. A refusal touches nothing, so the caller keeps its previous vertex and lambdas.
    /// Shared with the managed refusal test, which drives this call.
    /// </summary>
    /// <returns>False when the committed position disagrees with the discrete star.</returns>
    internal static bool TryCommitResolvedStarMove(
        int v,
        Point2d newUv,
        FeatureAwareAdaptiveRefiner.Vec4 newL,
        Point3d committed,
        bool newPlaced,
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Point2d> uv,
        List<bool> placed,
        int[] vTriOffsets,
        int[] vTriFlat)
    {
        if (!committed.IsValid)
        {
            return false;
        }

        int start = vTriOffsets[v];
        int end = vTriOffsets[v + 1];
        for (int k = start; k < end; k++)
        {
            int ti = vTriFlat[k];
            FeatureAwareAdaptiveRefiner.Tri tr = tris[ti];
            Point3d p0Orig = pos[tr.V0];
            Point3d p1Orig = pos[tr.V1];
            Point3d p2Orig = pos[tr.V2];
            Point3d p0New = tr.V0 == v ? committed : p0Orig;
            Point3d p1New = tr.V1 == v ? committed : p1Orig;
            Point3d p2New = tr.V2 == v ? committed : p2Orig;

            // The same orientation and area rule the pre-move star check applies to its candidate, plus that check's
            // shape-quality floor: the committed point may tilt a face as far as a creased or corner star needs, as
            // long as that face stays positively oriented against its own pre-move normal, keeps a quarter of its
            // pre-move area, and leaves no sliver. The 0.95 near-rigidity cone stays on the pre-move candidate alone.
            Vector3d prevNormal = Vector3d.CrossProduct(p1Orig - p0Orig, p2Orig - p0Orig);
            if (!TryUnitize(ref prevNormal) ||
                !TryTriangleOrientationAndArea(p0New, p1New, p2New, prevNormal, out double normalDot, out double newArea) ||
                normalDot <= 0.0 ||
                newArea < FeatureRefinerMeshBuilder.TriangleArea(p0Orig, p1Orig, p2Orig) * 0.25 ||
                !TryTriangleShapeQuality(p0New, p1New, p2New, newArea, out double shapeQuality) ||
                shapeQuality < FeatureAwareAdaptiveRefiner.MinStarShapeQuality)
            {
                return false;
            }
        }

        pos[v] = committed;
        uv[v] = newUv;
        placed[v] = newPlaced;

        for (int k = start; k < end; k++)
        {
            int ti = vTriFlat[k];
            FeatureAwareAdaptiveRefiner.Tri tr = tris[ti];
            if (tr.V0 == v) tr.L0 = newL;
            if (tr.V1 == v) tr.L1 = newL;
            if (tr.V2 == v) tr.L2 = newL;
            tris[ti] = tr;
        }

        return true;
    }

    internal static bool TryExtractEdgeRoles(
        FeatureAwareAdaptiveRefiner.Tri tr,
        int firstV,
        int secondV,
        out int thirdV,
        out FeatureAwareAdaptiveRefiner.Vec4 lFirst,
        out FeatureAwareAdaptiveRefiner.Vec4 lSecond,
        out FeatureAwareAdaptiveRefiner.Vec4 lThird)
    {
        if (tr.V0 == firstV && tr.V1 == secondV)
        {
            thirdV = tr.V2;
            lFirst = tr.L0;
            lSecond = tr.L1;
            lThird = tr.L2;
            return true;
        }

        if (tr.V1 == firstV && tr.V2 == secondV)
        {
            thirdV = tr.V0;
            lFirst = tr.L1;
            lSecond = tr.L2;
            lThird = tr.L0;
            return true;
        }

        if (tr.V2 == firstV && tr.V0 == secondV)
        {
            thirdV = tr.V1;
            lFirst = tr.L2;
            lSecond = tr.L0;
            lThird = tr.L1;
            return true;
        }

        thirdV = -1;
        lFirst = default;
        lSecond = default;
        lThird = default;
        return false;
    }

    /// <summary>
    /// Orientation and area of one triangle against a reference normal. Shared by the pre-move star check and the
    /// committed-position check; how far a triangle may tilt from that normal is the caller's floor.
    /// </summary>
    internal static bool TryTriangleOrientationAndArea(
        Point3d p0,
        Point3d p1,
        Point3d p2,
        Vector3d refNormal,
        out double normalDot,
        out double area)
    {
        normalDot = 0.0;
        Vector3d cross = Vector3d.CrossProduct(p1 - p0, p2 - p0);
        double dblArea = cross.Length;
        area = 0.5 * dblArea;
        if (!double.IsFinite(dblArea) || dblArea <= 1e-18)
        {
            return false;
        }

        normalDot = (cross * refNormal) / dblArea;
        return true;
    }

    internal static bool IsWellShapedPositiveTri(
        Point3d p0,
        Point3d p1,
        Point3d p2,
        Vector3d refNormal,
        double minQuality,
        out double area)
    {
        if (!TryTriangleOrientationAndArea(p0, p1, p2, refNormal, out double normalDot, out area) ||
            normalDot < 0.95)
        {
            return false;
        }

        return TryTriangleShapeQuality(p0, p1, p2, area, out double quality) && quality >= minQuality;
    }

    /// <summary>
    /// Triangular shape quality <c>4*sqrt(3)*area/(l0^2+l1^2+l2^2)</c>, the one measure the pre-move star check and
    /// the committed-point check both apply. False for a degenerate edge sum, so a caller refuses instead of
    /// dividing by it.
    /// </summary>
    internal static bool TryTriangleShapeQuality(
        Point3d p0,
        Point3d p1,
        Point3d p2,
        double area,
        out double quality)
    {
        quality = 0.0;
        double denom = p1.DistanceToSquared(p2) + p2.DistanceToSquared(p0) + p0.DistanceToSquared(p1);
        if (!double.IsFinite(denom) || denom <= 1e-24)
        {
            return false;
        }

        quality = (6.928203230275509 * area) / denom; // 4 * sqrt(3) * area / (l0^2 + l1^2 + l2^2)
        return double.IsFinite(quality);
    }

    internal static bool TryComputeBarycentric2D(
        Point3d p0,
        Point3d p1,
        Point3d p2,
        Point3d p,
        out double w0,
        out double w1,
        out double w2)
    {
        Vector3d e1 = p1 - p0;
        Vector3d e2 = p2 - p0;
        Vector3d ep = p - p0;
        double d00 = e1 * e1;
        double d01 = e1 * e2;
        double d11 = e2 * e2;
        double d20 = ep * e1;
        double d21 = ep * e2;
        double denom = (d00 * d11) - (d01 * d01);
        if (Math.Abs(denom) <= 1e-24)
        {
            w0 = 0.0;
            w1 = 0.0;
            w2 = 0.0;
            return false;
        }

        w1 = ((d11 * d20) - (d01 * d21)) / denom;
        w2 = ((d00 * d21) - (d01 * d20)) / denom;
        w0 = 1.0 - w1 - w2;
        return double.IsFinite(w0) && double.IsFinite(w1) && double.IsFinite(w2);
    }

    internal static bool TryUnitize(ref Vector3d v)
    {
        if (!double.IsFinite(v.X) || !double.IsFinite(v.Y) || !double.IsFinite(v.Z))
        {
            return false;
        }

        double lenSq = (v.X * v.X) + (v.Y * v.Y) + (v.Z * v.Z);
        if (!double.IsFinite(lenSq) || lenSq <= 1e-24)
        {
            return false;
        }

        double inv = 1.0 / Math.Sqrt(lenSq);
        v = new Vector3d(v.X * inv, v.Y * inv, v.Z * inv);
        return true;
    }
}
