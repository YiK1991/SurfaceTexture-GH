using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Adaptive Rivara pass, contour-aligned pass and midpoint source probe.</summary>
internal static class FeatureRefinerRivaraPasses
{
    internal static bool RunAdaptiveRivaraPass(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<int> topoGroup,
        List<bool> placed,
        ref int nextTgGroup,
        SourcePointEvaluator? sourceEvaluator,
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
        int triangleCeiling,
        Dictionary<string, int>? assessmentLedger,
        out List<FeatureAwareAdaptiveRefiner.Tri> nextTris)
    {
        int triCount = tris.Count;
        var longestEdgeKeys = new ulong[triCount];
        var edgeKey0 = new ulong[triCount];
        var edgeKey1 = new ulong[triCount];
        var edgeKey2 = new ulong[triCount];

        // Map unique topology edge key -> dense edge id for O(1) Rivara propagation.
        var edgeKeyToId = new Dictionary<ulong, int>(triCount * 2, EdgeKeyComparer.Instance);
        var edgeIdToKey = new List<ulong>(triCount * 2);
        var edgeIncidenceTemp = new List<FeatureAwareAdaptiveRefiner.EdgeIncident>(triCount * 3);

        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            int tg0 = topoGroup[tri.V0];
            int tg1 = topoGroup[tri.V1];
            int tg2 = topoGroup[tri.V2];

            Point3d p0 = pos[tri.V0];
            Point3d p1 = pos[tri.V1];
            Point3d p2 = pos[tri.V2];

            // Opposite edges: e0=(v1,v2), e1=(v2,v0), e2=(v0,v1).
            double l0Sq = p1.DistanceToSquared(p2);
            double l1Sq = p2.DistanceToSquared(p0);
            double l2Sq = p0.DistanceToSquared(p1);

            ulong k0 = FeatureRefinerMeshBuilder.CanonicalKey(tg1, tg2);
            ulong k1 = FeatureRefinerMeshBuilder.CanonicalKey(tg2, tg0);
            ulong k2 = FeatureRefinerMeshBuilder.CanonicalKey(tg0, tg1);
            edgeKey0[t] = k0;
            edgeKey1[t] = k1;
            edgeKey2[t] = k2;

            // Deterministic tie-breaker guarantees Rivara closure terminates without cycles.
            int lIdx = FeatureRefinerMeshBuilder.SelectLongestEdgeIndex(l0Sq, k0, l1Sq, k1, l2Sq, k2);
            ulong lKey = lIdx == 0 ? k0 : (lIdx == 1 ? k1 : k2);
            longestEdgeKeys[t] = lKey;

            int id0 = FeatureRefinerMeshBuilder.RegisterEdge(k0, tg1 == tg2, edgeKeyToId, edgeIdToKey);
            if (id0 >= 0)
            {
                edgeIncidenceTemp.Add(new FeatureAwareAdaptiveRefiner.EdgeIncident(t, id0));
            }

            int id1 = FeatureRefinerMeshBuilder.RegisterEdge(k1, tg2 == tg0, edgeKeyToId, edgeIdToKey);
            if (id1 >= 0)
            {
                edgeIncidenceTemp.Add(new FeatureAwareAdaptiveRefiner.EdgeIncident(t, id1));
            }

            int id2 = FeatureRefinerMeshBuilder.RegisterEdge(k2, tg0 == tg1, edgeKeyToId, edgeIdToKey);
            if (id2 >= 0)
            {
                edgeIncidenceTemp.Add(new FeatureAwareAdaptiveRefiner.EdgeIncident(t, id2));
            }
        }

        int uniqueEdges = edgeIdToKey.Count;
        var edgeCounts = new int[uniqueEdges];
        for (int i = 0; i < edgeIncidenceTemp.Count; i++)
        {
            edgeCounts[edgeIncidenceTemp[i].EdgeId]++;
        }

        var edgeOffsets = new int[uniqueEdges + 1];
        for (int e = 0; e < uniqueEdges; e++)
        {
            edgeOffsets[e + 1] = edgeOffsets[e] + edgeCounts[e];
        }

        var flatAdjTris = new int[edgeIncidenceTemp.Count];
        var writeCursor = new int[uniqueEdges];
        Array.Copy(edgeOffsets, writeCursor, uniqueEdges);
        for (int i = 0; i < edgeIncidenceTemp.Count; i++)
        {
            FeatureAwareAdaptiveRefiner.EdgeIncident inc = edgeIncidenceTemp[i];
            flatAdjTris[writeCursor[inc.EdgeId]++] = inc.TriIndex;
        }

        var markedEdgeIds = new bool[uniqueEdges];
        var queue = new Queue<int>();

        // Evaluate triangle refinement demand.
        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            ulong lKey = longestEdgeKeys[t];
            if (!edgeKeyToId.TryGetValue(lKey, out int longestId))
            {
                continue;
            }

            // One witness per triangle: the decision fills it when its own rules read the samples, and the
            // observation-only assessment below reuses those values instead of re-sampling the same points.
            var witness = new FeatureRefinerTriangleAssessor.TriangleWitness();
            bool refineTriangle = FeatureRefinerTriangleAssessor.ShouldRefineTriangle(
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

            // Observation only: the assessment is computed after the decision and never feeds it. It reads the
            // decision's witness when the decision took one, and samples only the triangles the decision skipped.
            // A null ledger is the Manual case, so this branch is the whole of the Manual-visible behavior change.
            if (assessmentLedger is not null)
            {
                TriangleAssessment assessment = FeatureRefinerTriangleAssessor.AssessTriangle(
                    tri,
                    pos,
                    norm,
                    placement,
                    processedField,
                    absHeight,
                    documentTolerance,
                    effectiveFeatureEdge,
                    chordHeightTol,
                    ref witness);
                FeatureRefinerFeatureLocalizer.RecordAssessment(assessmentLedger, assessment.State, assessment.UsedExactBound);
            }

            if (refineTriangle)
            {
                if (!markedEdgeIds[longestId])
                {
                    markedEdgeIds[longestId] = true;
                    queue.Enqueue(longestId);
                }
            }
        }

        if (queue.Count == 0)
        {
            nextTris = tris;
            return false;
        }

        // Propagate longest-edge closure so every marked triangle has its longest edge split.
        while (queue.Count > 0)
        {
            int eid = queue.Dequeue();
            int start = edgeOffsets[eid];
            int end = edgeOffsets[eid + 1];
            for (int k = start; k < end; k++)
            {
                int nbrTri = flatAdjTris[k];
                if (edgeKeyToId.TryGetValue(longestEdgeKeys[nbrTri], out int nbrLongestId) &&
                    !markedEdgeIds[nbrLongestId])
                {
                    markedEdgeIds[nbrLongestId] = true;
                    queue.Enqueue(nbrLongestId);
                }
            }
        }

        // Build canonical edge splits once per marked topology edge (watertight across seams). The value is the
        // canonical cut parameter; Rivara always cuts at the midpoint, contour cuts carry their own crossing.
        var splitByTopoKey = new Dictionary<ulong, double>(queue.Count + 128, EdgeKeyComparer.Instance);
        for (int e = 0; e < uniqueEdges; e++)
        {
            if (markedEdgeIds[e])
            {
                splitByTopoKey[edgeIdToKey[e]] = 0.5;
            }
        }

        if (!FeatureAwareAdaptiveRefiner.HasExactPassHeadroom(tris, topoGroup, splitByTopoKey, triangleCeiling))
        {
            nextTris = tris;
            return false;
        }

        if (!FeatureRefinerConformingSplitter.TryExecuteConformingSplit(
                tris,
                splitByTopoKey,
                pos,
                norm,
                uv,
                topoGroup,
                placed,
                ref nextTgGroup,
                CreateSplitSourceProbe(sourceEvaluator),
                documentTolerance,
                out nextTris,
                out _))
        {
            return false;
        }

        return nextTris.Count > triCount;
    }

    /// <summary>
    /// Samples the contour passes' per-vertex texture values once for the whole vertex list and, after every split,
    /// only for the vertices the split appended. The sample is a pure function of the vertex position and normal,
    /// which a split never changes for an existing vertex, so sharing the value across thresholds reads the same
    /// plane per triangle as re-sampling it inside every pass did. Returns how many vertices this call sampled, so
    /// the one-sample-per-vertex contract is observable.
    /// </summary>
    internal static int EnsureContourVertexSamples(
        List<Point3d> pos,
        List<Vector3d> norm,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        ref double[] samples,
        ref bool[] valid,
        ref int sampledCount)
    {
        int vertCount = pos.Count;
        if (samples.Length < vertCount)
        {
            Array.Resize(ref samples, vertCount);
            Array.Resize(ref valid, vertCount);
        }

        int firstNew = sampledCount;
        for (int v = firstNew; v < vertCount; v++)
        {
            if (FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, pos[v], norm[v], out double s))
            {
                samples[v] = s;
                valid[v] = true;
            }
        }

        sampledCount = vertCount;
        return vertCount - firstNew;
    }

    internal static bool RunContourAlignedPass(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<int> topoGroup,
        List<bool> placed,
        ref int nextTgGroup,
        SourcePointEvaluator? sourceEvaluator,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        double[] vertSamples,
        bool[] vertSampleValid,
        double threshold,
        double effectiveFeatureEdge,
        double documentTolerance,
        int triangleCeiling,
        out List<FeatureAwareAdaptiveRefiner.Tri> nextTris)
    {
        int triCount = tris.Count;
        var splitByTopoKey = new Dictionary<ulong, double>(triCount / 8 + 64, EdgeKeyComparer.Instance);
        var evaluatedTopoKeys = new HashSet<ulong>(triCount / 4 + 64, EdgeKeyComparer.Instance);
        double minSplitDist = Math.Max(documentTolerance * 4.0, effectiveFeatureEdge * 0.15);
        double maxSplitDist = Math.Max(minSplitDist * 2.0, effectiveFeatureEdge * 3.5);

        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            CheckContourEdge(tri.V0, tri.V1);
            CheckContourEdge(tri.V1, tri.V2);
            CheckContourEdge(tri.V2, tri.V0);
        }

        if (splitByTopoKey.Count == 0)
        {
            nextTris = tris;
            return false;
        }

        // Prevent needle slivers when an off-center contour cut lands on a skinny triangle:
        // also split the triangle's unmarked longest edge at its midpoint (t = 0.5) so the conforming split
        // promotes the 1-edge cut into a well-shaped shorter-diagonal quad split.
        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            double l0Sq = pos[tri.V1].DistanceToSquared(pos[tri.V2]);
            double l1Sq = pos[tri.V2].DistanceToSquared(pos[tri.V0]);
            double l2Sq = pos[tri.V0].DistanceToSquared(pos[tri.V1]);
            int lSide = (l0Sq >= l1Sq && l0Sq >= l2Sq) ? 0 : (l1Sq >= l2Sq ? 1 : 2);

            double maxSq = lSide == 0 ? l0Sq : (lSide == 1 ? l1Sq : l2Sq);
            double minSq = Math.Min(l0Sq, Math.Min(l1Sq, l2Sq));
            if (maxSq <= (1.8 * 1.8) * minSq)
            {
                continue;
            }

            bool hasSkewedCut =
                IsSkewedMarkedEdge(tri.V1, tri.V2) ||
                IsSkewedMarkedEdge(tri.V2, tri.V0) ||
                IsSkewedMarkedEdge(tri.V0, tri.V1);
            if (!hasSkewedCut)
            {
                continue;
            }

            (int la, int lb) = lSide == 0 ? (tri.V1, tri.V2) : (lSide == 1 ? (tri.V2, tri.V0) : (tri.V0, tri.V1));
            int tga = topoGroup[la];
            int tgb = topoGroup[lb];
            if (tga == tgb || maxSq < (minSplitDist * minSplitDist * 2.25))
            {
                continue;
            }

            ulong longestKey = FeatureRefinerMeshBuilder.CanonicalKey(tga, tgb);
            if (!splitByTopoKey.ContainsKey(longestKey))
            {
                splitByTopoKey[longestKey] = 0.5;
            }
        }

        if (!FeatureAwareAdaptiveRefiner.HasExactPassHeadroom(tris, topoGroup, splitByTopoKey, triangleCeiling))
        {
            nextTris = tris;
            return false;
        }

        if (!FeatureRefinerConformingSplitter.TryExecuteConformingSplit(
                tris,
                splitByTopoKey,
                pos,
                norm,
                uv,
                topoGroup,
                placed,
                ref nextTgGroup,
                CreateSplitSourceProbe(sourceEvaluator),
                documentTolerance,
                out nextTris,
                out _))
        {
            return false;
        }

        return nextTris.Count > triCount;

        bool IsSkewedMarkedEdge(int va, int vb)
        {
            int tgA = topoGroup[va];
            int tgB = topoGroup[vb];
            if (tgA == tgB || !splitByTopoKey.TryGetValue(FeatureRefinerMeshBuilder.CanonicalKey(tgA, tgB), out double canonT))
            {
                return false;
            }

            return canonT < 0.22 || canonT > 0.78;
        }

        void CheckContourEdge(int va, int vb)
        {
            int tgA = topoGroup[va];
            int tgB = topoGroup[vb];
            if (tgA == tgB)
            {
                return;
            }

            if (!vertSampleValid[va] || !vertSampleValid[vb])
            {
                return;
            }

            double sa = vertSamples[va];
            double sb = vertSamples[vb];
            const double band = 0.012;
            bool crosses = (sa < threshold - band && sb > threshold + band) ||
                           (sa > threshold + band && sb < threshold - band);
            if (!crosses)
            {
                return;
            }

            double edgeLen = pos[va].DistanceTo(pos[vb]);
            if (edgeLen < minSplitDist || edgeLen > maxSplitDist)
            {
                return;
            }

            ulong key = FeatureRefinerMeshBuilder.CanonicalKey(tgA, tgB);
            if (!evaluatedTopoKeys.Add(key))
            {
                return;
            }

            // Binary search exact iso-contour crossing along surface/chord segment.
            double lo = 0.0;
            double hi = 1.0;
            bool loBelow = sa < threshold;
            Point3d pA = pos[va];
            Point3d pB = pos[vb];
            Vector3d nA = norm[va];
            Vector3d nB = norm[vb];
            for (int iter = 0; iter < 7; iter++)
            {
                double mid = 0.5 * (lo + hi);
                Point3d pm = ((1.0 - mid) * pA) + (mid * pB);
                Vector3d nm = ((1.0 - mid) * nA) + (mid * nB);
                if (!FeatureRefinerStarCommit.TryUnitize(ref nm))
                {
                    nm = nA;
                }

                if (!FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, pm, nm, out double sm))
                {
                    break;
                }

                if ((sm < threshold) == loBelow)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }

            double tLocal = 0.5 * (lo + hi);
            if (tLocal < FeatureAwareAdaptiveRefiner.MinEdgeSplitT || tLocal > FeatureAwareAdaptiveRefiner.MaxEdgeSplitT)
            {
                return;
            }

            double canonT = tgA < tgB ? tLocal : (1.0 - tLocal);
            splitByTopoKey[key] = canonT;
        }
    }

    /// <summary>
    /// The managed cross product the split's staged-topology check uses, so the check costs no native call.
    /// </summary>
    internal static Vector3d ManagedCross(Vector3d a, Vector3d b) =>
        new Vector3d(
            (a.Y * b.Z) - (a.Z * b.Y),
            (a.Z * b.X) - (a.X * b.Z),
            (a.X * b.Y) - (a.Y * b.X));

    /// <summary>The managed length the split's staged-topology check uses, so the check costs no native call.</summary>
    internal static double ManagedLength(Vector3d v) =>
        Math.Sqrt((v.X * v.X) + (v.Y * v.Y) + (v.Z * v.Z));

    /// <summary>
    /// The managed signed parameter-domain area the split's chart-orientation check uses. Zero is a collapsed
    /// chart, which the child check refuses; a negative value is the opposite winding.
    /// </summary>
    internal static double ManagedUvArea(Point2d a, Point2d b, Point2d c) =>
        ((b.X - a.X) * (c.Y - a.Y)) - ((c.X - a.X) * (b.Y - a.Y));

    /// <summary>
    /// The split core's one source sample, adapted from the solve's bound evaluator. A null evaluator is the
    /// source-less Mesh, so a null result is the same fact as "no analytic source".
    /// </summary>
    internal static FeatureAwareAdaptiveRefiner.SourceSampleProbe? CreateSplitSourceProbe(SourcePointEvaluator? evaluator)
    {
        if (evaluator is null)
        {
            return null;
        }

        return (int preparedMeshFaceIndex, Point2d sourceUv, out GeometrySourceEvaluation sample) =>
            evaluator.TryEvaluateSample(preparedMeshFaceIndex, sourceUv, out sample);
    }
}
