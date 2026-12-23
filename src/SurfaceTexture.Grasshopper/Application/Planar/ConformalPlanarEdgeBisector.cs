using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Conformal Rivara longest-edge bisection for planar 3D/UV meshes with canonical seam edge tracking.
/// </summary>
internal static class ConformalPlanarEdgeBisector
{
    internal static double ComputeSafeMinEdgeLength(
        IReadOnlyList<(Point3d P0, Point2d SurfaceUv)> vertices,
        double absoluteTolerance)
    {
        double maxAbsCoord = 0.0;
        for (int i = 0; i < vertices.Count; i++)
        {
            Float32CoincidentEdgeCollapser.UpdateMaxAbsCoord(vertices[i].P0, ref maxAbsCoord);
        }

        double maxCoordF32Ulp = 0.0;
        if (maxAbsCoord > 0.0)
        {
            float maxFloat = (float)maxAbsCoord;
            maxCoordF32Ulp = (double)MathF.BitIncrement(maxFloat) - maxFloat;
        }

        return Math.Max(absoluteTolerance, 4.0 * maxCoordF32Ulp);
    }

    internal static ((int Lo, int Hi) Edge, double LengthSq) FindCanonicalLongestEdge(
        IReadOnlyList<(Point3d P0, Point2d SurfaceUv)> vertices,
        (int A, int B, int C) tri)
    {
        (int Lo, int Hi) e0 = CanonicalBoundaryEdgeSeg.CanonicalEdge(tri.A, tri.B);
        (int Lo, int Hi) e1 = CanonicalBoundaryEdgeSeg.CanonicalEdge(tri.B, tri.C);
        (int Lo, int Hi) e2 = CanonicalBoundaryEdgeSeg.CanonicalEdge(tri.C, tri.A);
        double l0 = (vertices[tri.A].P0 - vertices[tri.B].P0).SquareLength;
        double l1 = (vertices[tri.B].P0 - vertices[tri.C].P0).SquareLength;
        double l2 = (vertices[tri.C].P0 - vertices[tri.A].P0).SquareLength;

        (int Lo, int Hi) bestEdge = e0;
        double bestLen = l0;
        if (IsEdgeOrderGreater(e1, l1, bestEdge, bestLen))
        {
            bestEdge = e1;
            bestLen = l1;
        }

        if (IsEdgeOrderGreater(e2, l2, bestEdge, bestLen))
        {
            bestEdge = e2;
            bestLen = l2;
        }

        return (bestEdge, bestLen);
    }

    internal static bool TrySplitSelectedEdgesConformal(
        in UntrimmedPlanarSourceDomain domain,
        List<(Point3d P0, Point2d SurfaceUv)> vertices,
        List<(int A, int B, int C)> triangles,
        (int Lo, int Hi)[] triLongestEdges,
        List<(int Lo, int Hi)> seedEdges,
        int maxTriangles,
        List<bool>? preservedFlags,
        List<TiltedTriangleAssessment>? assessments,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>? canonicalSegments,
        AlignedPlaneMapping? canonicalMapping,
        PlanarBrepEdgeInfo[]? canonicalEdges,
        double[][]? canonicalEdgeCumS,
        out int firstNewVertexIndex,
        out bool stoppedByBudget)
    {
        firstNewVertexIndex = vertices.Count;
        stoppedByBudget = false;
        if (seedEdges.Count == 0)
        {
            return true;
        }

        if (triangles.Count >= maxTriangles)
        {
            stoppedByBudget = true;
            return true;
        }

        // Rivara longest-edge conformal propagation (guaranteed cycle-free via strict edge total order).
        Dictionary<(int Lo, int Hi), (int T0, int T1)> edgeToTris = BuildEdgeToTrianglesMap(triangles);
        HashSet<(int Lo, int Hi)> splitEdges = PropagateLongestEdgeSplits(
            triangles, edgeToTris, triLongestEdges, seedEdges, out int addedTriangles);

        while (triangles.Count + addedTriangles > maxTriangles && seedEdges.Count > 1)
        {
            seedEdges.RemoveRange(seedEdges.Count / 2, seedEdges.Count - (seedEdges.Count / 2));
            splitEdges = PropagateLongestEdgeSplits(
                triangles, edgeToTris, triLongestEdges, seedEdges, out addedTriangles);
        }

        if (splitEdges.Count == 0 || triangles.Count + addedTriangles > maxTriangles)
        {
            stoppedByBudget = true;
            return true;
        }

        double sMin = domain.DomainU.Min;
        double sMax = domain.DomainU.Max;
        double tMin = domain.DomainV.Min;
        double tMax = domain.DomainV.Max;

        var edgeMidpoints = new Dictionary<(int Lo, int Hi), int>(splitEdges.Count);
        foreach ((int lo, int hi) in splitEdges)
        {
            Point2d uvMid;
            Point3d p0Mid;
            CanonicalBoundaryEdgeSeg canonSeg = default;
            bool hasCanonicalSeg = canonicalSegments is not null &&
                                   canonicalMapping is not null &&
                                   canonicalEdges is not null &&
                                   canonicalEdgeCumS is not null &&
                                   canonicalSegments.TryGetValue((lo, hi), out canonSeg);
            if (hasCanonicalSeg)
            {
                double sLo = canonSeg.GetSFor(lo, lo);
                double sHi = canonSeg.GetSFor(lo, hi);
                double sMid = 0.5 * (sLo + sHi);
                p0Mid = CanonicalBoundaryEdgeSeg.EvaluateAtS(
                    canonicalEdges![canonSeg.EdgeIndex], canonicalEdgeCumS![canonSeg.EdgeIndex], sMid);
                Point2d rawUvMid = canonicalMapping!.Value.WorldToSurfaceUv(domain, p0Mid);
                uvMid = new Point2d(
                    Math.Clamp(rawUvMid.X, sMin, sMax),
                    Math.Clamp(rawUvMid.Y, tMin, tMax));
            }
            else
            {
                Point2d uvLo = vertices[lo].SurfaceUv;
                Point2d uvHi = vertices[hi].SurfaceUv;
                uvMid = new Point2d(
                    Math.Clamp(0.5 * (uvLo.X + uvHi.X), sMin, sMax),
                    Math.Clamp(0.5 * (uvLo.Y + uvHi.Y), tMin, tMax));
                p0Mid = AlignedPlaneMapping.SurfaceUvToWorld(domain, uvMid);
            }

            int midIdx = vertices.Count;
            vertices.Add((p0Mid, uvMid));
            edgeMidpoints[(lo, hi)] = midIdx;

            if (hasCanonicalSeg && canonicalSegments!.Remove((lo, hi), out canonSeg))
            {
                double sLo = canonSeg.GetSFor(lo, lo);
                double sHi = canonSeg.GetSFor(lo, hi);
                double sMid = 0.5 * (sLo + sHi);
                canonicalSegments[CanonicalBoundaryEdgeSeg.CanonicalEdge(lo, midIdx)] =
                    CanonicalBoundaryEdgeSeg.Create(canonSeg.EdgeIndex, lo, sLo, midIdx, sMid);
                canonicalSegments[CanonicalBoundaryEdgeSeg.CanonicalEdge(midIdx, hi)] =
                    CanonicalBoundaryEdgeSeg.Create(canonSeg.EdgeIndex, midIdx, sMid, hi, sHi);
            }
        }

        int nextCap = triangles.Count + addedTriangles;
        var nextTriangles = new List<(int A, int B, int C)>(nextCap);
        List<TiltedTriangleAssessment>? nextAssessments = assessments is not null
            ? new List<TiltedTriangleAssessment>(nextCap)
            : null;
        List<bool>? nextPreserved = preservedFlags is not null
            ? new List<bool>(nextCap)
            : null;

        for (int ti = 0; ti < triangles.Count; ti++)
        {
            (int a, int b, int c) = triangles[ti];
            TiltedTriangleAssessment existingAssessment = assessments is not null && ti < assessments.Count
                ? assessments[ti]
                : default;
            bool existingPreserved = preservedFlags is not null && ti < preservedFlags.Count && preservedFlags[ti];
            if (!TrySplitTriangleByMidpoints(
                    a, b, c, triLongestEdges[ti], edgeMidpoints, nextTriangles,
                    nextAssessments, existingAssessment, nextPreserved, existingPreserved))
            {
                return false;
            }
        }

        triangles.Clear();
        triangles.AddRange(nextTriangles);
        if (assessments is not null && nextAssessments is not null)
        {
            assessments.Clear();
            assessments.AddRange(nextAssessments);
        }

        if (preservedFlags is not null && nextPreserved is not null)
        {
            preservedFlags.Clear();
            preservedFlags.AddRange(nextPreserved);
        }

        return true;
    }

    private static bool IsEdgeOrderGreater(
        (int Lo, int Hi) edge,
        double lengthSq,
        (int Lo, int Hi) currentBest,
        double currentBestLenSq)
    {
        if (lengthSq != currentBestLenSq)
        {
            return lengthSq > currentBestLenSq;
        }

        return edge.Lo != currentBest.Lo
            ? edge.Lo > currentBest.Lo
            : edge.Hi > currentBest.Hi;
    }

    private static Dictionary<(int Lo, int Hi), (int T0, int T1)> BuildEdgeToTrianglesMap(
        IReadOnlyList<(int A, int B, int C)> triangles)
    {
        var map = new Dictionary<(int Lo, int Hi), (int T0, int T1)>(triangles.Count * 2);
        for (int ti = 0; ti < triangles.Count; ti++)
        {
            (int a, int b, int c) = triangles[ti];
            AddEdgeTriangle(map, CanonicalBoundaryEdgeSeg.CanonicalEdge(a, b), ti);
            AddEdgeTriangle(map, CanonicalBoundaryEdgeSeg.CanonicalEdge(b, c), ti);
            AddEdgeTriangle(map, CanonicalBoundaryEdgeSeg.CanonicalEdge(c, a), ti);
        }

        return map;

        static void AddEdgeTriangle(Dictionary<(int Lo, int Hi), (int T0, int T1)> m, (int Lo, int Hi) edge, int ti)
        {
            if (m.TryGetValue(edge, out (int T0, int T1) pair))
            {
                m[edge] = (pair.T0, ti);
            }
            else
            {
                m[edge] = (ti, -1);
            }
        }
    }

    private static HashSet<(int Lo, int Hi)> PropagateLongestEdgeSplits(
        IReadOnlyList<(int A, int B, int C)> triangles,
        Dictionary<(int Lo, int Hi), (int T0, int T1)> edgeToTris,
        (int Lo, int Hi)[] triLongestEdges,
        IReadOnlyList<(int Lo, int Hi)> seedEdges,
        out int addedTriangles)
    {
        var splitEdges = new HashSet<(int Lo, int Hi)>(seedEdges.Count * 2);
        var queue = new Queue<(int Lo, int Hi)>(seedEdges.Count * 2);
        for (int i = 0; i < seedEdges.Count; i++)
        {
            if (splitEdges.Add(seedEdges[i]))
            {
                queue.Enqueue(seedEdges[i]);
            }
        }

        while (queue.TryDequeue(out (int Lo, int Hi) edge))
        {
            if (!edgeToTris.TryGetValue(edge, out (int T0, int T1) pair))
            {
                continue;
            }

            if (pair.T0 >= 0)
            {
                (int Lo, int Hi) le0 = triLongestEdges[pair.T0];
                if (splitEdges.Add(le0))
                {
                    queue.Enqueue(le0);
                }
            }

            if (pair.T1 >= 0)
            {
                (int Lo, int Hi) le1 = triLongestEdges[pair.T1];
                if (splitEdges.Add(le1))
                {
                    queue.Enqueue(le1);
                }
            }
        }

        addedTriangles = 0;
        for (int ti = 0; ti < triangles.Count; ti++)
        {
            (int a, int b, int c) = triangles[ti];
            if (splitEdges.Contains(CanonicalBoundaryEdgeSeg.CanonicalEdge(a, b))) addedTriangles++;
            if (splitEdges.Contains(CanonicalBoundaryEdgeSeg.CanonicalEdge(b, c))) addedTriangles++;
            if (splitEdges.Contains(CanonicalBoundaryEdgeSeg.CanonicalEdge(c, a))) addedTriangles++;
        }

        return splitEdges;
    }

    private static bool TrySplitTriangleByMidpoints(
        int a,
        int b,
        int c,
        (int Lo, int Hi) longestEdge,
        Dictionary<(int Lo, int Hi), int> edgeMidpoints,
        List<(int A, int B, int C)> outTriangles,
        List<TiltedTriangleAssessment>? outAssessments,
        TiltedTriangleAssessment existingAssessment,
        List<bool>? outPreserved = null,
        bool existingPreserved = false)
    {
        bool sAB = edgeMidpoints.TryGetValue(CanonicalBoundaryEdgeSeg.CanonicalEdge(a, b), out int mAB);
        bool sBC = edgeMidpoints.TryGetValue(CanonicalBoundaryEdgeSeg.CanonicalEdge(b, c), out int mBC);
        bool sCA = edgeMidpoints.TryGetValue(CanonicalBoundaryEdgeSeg.CanonicalEdge(c, a), out int mCA);
        int count = (sAB ? 1 : 0) + (sBC ? 1 : 0) + (sCA ? 1 : 0);

        if (count == 0)
        {
            outTriangles.Add((a, b, c));
            outAssessments?.Add(existingAssessment);
            outPreserved?.Add(existingPreserved);
            return true;
        }

        if (count == 3)
        {
            outTriangles.Add((a, mAB, mCA));
            outTriangles.Add((mAB, b, mBC));
            outTriangles.Add((mCA, mBC, c));
            outTriangles.Add((mAB, mBC, mCA));
            for (int i = 0; i < 4; i++)
            {
                outAssessments?.Add(default);
                outPreserved?.Add(false);
            }

            return true;
        }

        // Rotate cyclically so longestEdge is (r0, r1) while preserving orientation.
        int r0, r1, r2;
        bool sr12, sr20;
        int mr01, mr12, mr20;
        if (CanonicalBoundaryEdgeSeg.CanonicalEdge(a, b) == longestEdge)
        {
            r0 = a; r1 = b; r2 = c;
            mr01 = mAB; mr12 = mBC; mr20 = mCA;
            sr12 = sBC; sr20 = sCA;
        }
        else if (CanonicalBoundaryEdgeSeg.CanonicalEdge(b, c) == longestEdge)
        {
            r0 = b; r1 = c; r2 = a;
            mr01 = mBC; mr12 = mCA; mr20 = mAB;
            sr12 = sCA; sr20 = sAB;
        }
        else if (CanonicalBoundaryEdgeSeg.CanonicalEdge(c, a) == longestEdge)
        {
            r0 = c; r1 = a; r2 = b;
            mr01 = mCA; mr12 = mAB; mr20 = mBC;
            sr12 = sAB; sr20 = sBC;
        }
        else
        {
            return false;
        }

        if (count == 1)
        {
            outTriangles.Add((r0, mr01, r2));
            outTriangles.Add((mr01, r1, r2));
            outAssessments?.Add(default);
            outAssessments?.Add(default);
            outPreserved?.Add(false);
            outPreserved?.Add(false);
            return true;
        }

        // count == 2
        if (sr12)
        {
            outTriangles.Add((r0, mr01, r2));
            outTriangles.Add((mr01, r1, mr12));
            outTriangles.Add((mr01, mr12, r2));
        }
        else if (sr20)
        {
            outTriangles.Add((r0, mr01, mr20));
            outTriangles.Add((mr01, r1, r2));
            outTriangles.Add((mr01, r2, mr20));
        }
        else
        {
            return false;
        }

        for (int i = 0; i < 3; i++)
        {
            outAssessments?.Add(default);
            outPreserved?.Add(false);
        }

        return true;
    }
}
