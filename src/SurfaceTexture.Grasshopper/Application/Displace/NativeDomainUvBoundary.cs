using System;
using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Oriented UV boundary extraction, collinear segment merging, and directed-cycle matching
/// backing <see cref="NativeDomainUvCoverage"/>.
/// </summary>
internal static class NativeDomainUvBoundary
{
    internal readonly record struct UvSegment(
        Point2d Start,
        Point2d End,
        int FromVertex,
        int ToVertex);

    internal static double SignedTwiceUvArea(Point2d a, Point2d b, Point2d c) =>
        ((b.X - a.X) * (c.Y - a.Y)) - ((c.X - a.X) * (b.Y - a.Y));

    internal static double Distance2d(Point2d a, Point2d b)
    {
        double dx = b.X - a.X;
        double dy = b.Y - a.Y;
        return Math.Sqrt((dx * dx) + (dy * dy));
    }

    internal static bool TryReadFiniteTriangleUvs(
        NativeDomainUvCoverage.UvTriangle tri,
        IReadOnlyList<Point2d> uvs,
        out Point2d uv0,
        out Point2d uv1,
        out Point2d uv2,
        out string? failureReason)
    {
        uv0 = default;
        uv1 = default;
        uv2 = default;
        if (tri.V0 < 0 || tri.V0 >= uvs.Count ||
            tri.V1 < 0 || tri.V1 >= uvs.Count ||
            tri.V2 < 0 || tri.V2 >= uvs.Count ||
            tri.V0 == tri.V1 || tri.V1 == tri.V2 || tri.V2 == tri.V0)
        {
            failureReason = "triangle has invalid or repeated vertex indices";
            return false;
        }

        uv0 = uvs[tri.V0];
        uv1 = uvs[tri.V1];
        uv2 = uvs[tri.V2];
        if (!double.IsFinite(uv0.X) || !double.IsFinite(uv0.Y) ||
            !double.IsFinite(uv1.X) || !double.IsFinite(uv1.Y) ||
            !double.IsFinite(uv2.X) || !double.IsFinite(uv2.Y))
        {
            failureReason = "triangle contains non-finite UV coordinates";
            return false;
        }

        failureReason = null;
        return true;
    }

    internal static void ExpandBounds(
        Point2d p,
        ref double minU,
        ref double maxU,
        ref double minV,
        ref double maxV)
    {
        if (p.X < minU) minU = p.X;
        if (p.X > maxU) maxU = p.X;
        if (p.Y < minV) minV = p.Y;
        if (p.Y > maxV) maxV = p.Y;
    }

    internal static ulong DirectedEdgeKey(int from, int to) => ((ulong)(uint)from << 32) | (uint)to;

    internal static bool TryExtractOrientedBoundary(
        IReadOnlyList<NativeDomainUvCoverage.UvTriangle> tris,
        IReadOnlyList<Point2d> uvs,
        double minTwiceUvArea,
        ref int expectedSign,
        out double twiceAreaSum,
        out HashSet<ulong> openHalfEdges,
        out string? failureReason)
    {
        twiceAreaSum = 0.0;
        openHalfEdges = new HashSet<ulong>(EdgeKeyComparer.Instance);
        failureReason = null;

        var seenDirected = new HashSet<ulong>(tris.Count * 3, EdgeKeyComparer.Instance);

        for (int i = 0; i < tris.Count; i++)
        {
            NativeDomainUvCoverage.UvTriangle tri = tris[i];
            double twiceArea = SignedTwiceUvArea(uvs[tri.V0], uvs[tri.V1], uvs[tri.V2]);
            if (!double.IsFinite(twiceArea) || Math.Abs(twiceArea) <= minTwiceUvArea)
            {
                failureReason = "contains a degenerate or zero-area UV triangle";
                return false;
            }

            if (expectedSign == 0)
            {
                expectedSign = twiceArea > 0.0 ? 1 : -1;
            }
            else if (twiceArea * expectedSign <= minTwiceUvArea)
            {
                failureReason = "contains a flipped or oppositely wound UV triangle";
                return false;
            }

            twiceAreaSum += twiceArea * expectedSign;

            if (!AddHalfEdge(tri.V0, tri.V1, seenDirected, openHalfEdges, out failureReason) ||
                !AddHalfEdge(tri.V1, tri.V2, seenDirected, openHalfEdges, out failureReason) ||
                !AddHalfEdge(tri.V2, tri.V0, seenDirected, openHalfEdges, out failureReason))
            {
                return false;
            }
        }

        if (openHalfEdges.Count < 3)
        {
            failureReason = "closed surface mesh cannot leave fewer than 3 directed UV boundary edges";
            return false;
        }

        return true;
    }

    private static bool AddHalfEdge(
        int from,
        int to,
        HashSet<ulong> seenDirected,
        HashSet<ulong> openHalfEdges,
        out string? failureReason)
    {
        ulong fwd = DirectedEdgeKey(from, to);
        if (!seenDirected.Add(fwd))
        {
            failureReason = "has duplicate directed UV half-edges (overlapping, folded, or non-manifold triangles)";
            return false;
        }

        ulong rev = DirectedEdgeKey(to, from);
        if (!openHalfEdges.Remove(rev))
        {
            openHalfEdges.Add(fwd);
        }

        failureReason = null;
        return true;
    }

    internal static bool TryBuildBoundarySegments(
        HashSet<ulong> openHalfEdges,
        IReadOnlyList<Point2d> uvs,
        double domainExtent,
        double uvTol,
        bool allowCollinearBoundaryMerge,
        out List<UvSegment> segments,
        out string? failureReason)
    {
        segments = new List<UvSegment>(openHalfEdges.Count);
        var sortedKeys = new ulong[openHalfEdges.Count];
        openHalfEdges.CopyTo(sortedKeys);
        Array.Sort(sortedKeys);

        var rawSegs = new List<UvSegment>(sortedKeys.Length);
        var inDeg = new Dictionary<int, int>(sortedKeys.Length);
        var outDeg = new Dictionary<int, int>(sortedKeys.Length);
        double minSegLen = 1e-12 * domainExtent;

        for (int i = 0; i < sortedKeys.Length; i++)
        {
            ulong key = sortedKeys[i];
            int from = (int)(key >> 32);
            int to = (int)(uint)key;
            Point2d start = uvs[from];
            Point2d end = uvs[to];
            if (Distance2d(start, end) <= minSegLen)
            {
                failureReason = "contains a zero-length UV boundary segment";
                return false;
            }

            rawSegs.Add(new UvSegment(start, end, from, to));
            outDeg[from] = outDeg.TryGetValue(from, out int od) ? od + 1 : 1;
            inDeg[to] = inDeg.TryGetValue(to, out int id) ? id + 1 : 1;
        }

        foreach (KeyValuePair<int, int> pair in outDeg)
        {
            if (!inDeg.TryGetValue(pair.Key, out int id) || id != pair.Value)
            {
                failureReason = "directed UV boundary does not form closed Eulerian cycles";
                return false;
            }
        }

        if (inDeg.Count != outDeg.Count)
        {
            failureReason = "directed UV boundary has unmatched incoming vertices";
            return false;
        }

        if (!allowCollinearBoundaryMerge)
        {
            segments.AddRange(rawSegs);
            failureReason = null;
            return true;
        }

        var outgoing = new Dictionary<int, List<int>>(outDeg.Count);
        for (int i = 0; i < rawSegs.Count; i++)
        {
            int from = rawSegs[i].FromVertex;
            if (!outgoing.TryGetValue(from, out List<int>? list))
            {
                list = new List<int>(1);
                outgoing.Add(from, list);
            }

            list.Add(i);
        }

        var used = new bool[rawSegs.Count];
        var chain = new List<UvSegment>();

        // 1. Canonicalize open maximal chains bounded by junction vertices (inDeg != 1 || outDeg != 1).
        foreach (KeyValuePair<int, List<int>> pair in outgoing)
        {
            int v = pair.Key;
            if (inDeg[v] == 1 && outDeg[v] == 1)
            {
                continue;
            }

            List<int> starts = pair.Value;
            for (int si = 0; si < starts.Count; si++)
            {
                int segIdx = starts[si];
                if (used[segIdx])
                {
                    continue;
                }

                chain.Clear();
                int curSeg = segIdx;
                while (!used[curSeg])
                {
                    used[curSeg] = true;
                    UvSegment seg = rawSegs[curSeg];
                    chain.Add(seg);
                    int nextV = seg.ToVertex;
                    if (inDeg[nextV] != 1 || outDeg[nextV] != 1)
                    {
                        break;
                    }

                    curSeg = outgoing[nextV][0];
                }

                if (chain.Count > 0)
                {
                    MergeCollinearChain(chain, uvTol, segments);
                }
            }
        }

        // 2. Canonicalize remaining simple cycles where every vertex has (inDeg == 1 && outDeg == 1).
        for (int i = 0; i < rawSegs.Count; i++)
        {
            if (used[i])
            {
                continue;
            }

            chain.Clear();
            int curSeg = i;
            while (!used[curSeg])
            {
                used[curSeg] = true;
                UvSegment seg = rawSegs[curSeg];
                chain.Add(seg);
                curSeg = outgoing[seg.ToVertex][0];
            }

            if (chain.Count < 3 || !TryRotateCycleToSharpestCorner(chain, out List<UvSegment> rotated))
            {
                failureReason = "contains a degenerate or cornerless UV boundary loop";
                return false;
            }

            int beforeCount = segments.Count;
            MergeCollinearChain(rotated, uvTol, segments);
            if (segments.Count - beforeCount < 3)
            {
                failureReason = "UV boundary loop collapsed to fewer than 3 boundary segments";
                return false;
            }
        }

        failureReason = null;
        return true;
    }

    private static bool TryRotateCycleToSharpestCorner(
        List<UvSegment> cycle,
        out List<UvSegment> rotated)
    {
        int m = cycle.Count;
        int bestPos = -1;
        double minCos = double.PositiveInfinity;
        for (int k = 0; k < m; k++)
        {
            UvSegment prev = cycle[(k - 1 + m) % m];
            UvSegment next = cycle[k];
            double inDx = prev.End.X - prev.Start.X;
            double inDy = prev.End.Y - prev.Start.Y;
            double outDx = next.End.X - next.Start.X;
            double outDy = next.End.Y - next.Start.Y;
            double inLen = Math.Sqrt((inDx * inDx) + (inDy * inDy));
            double outLen = Math.Sqrt((outDx * outDx) + (outDy * outDy));
            if (inLen <= 0.0 || outLen <= 0.0)
            {
                rotated = cycle;
                return false;
            }

            double cos = ((inDx * outDx) + (inDy * outDy)) / (inLen * outLen);
            if (cos < minCos)
            {
                minCos = cos;
                bestPos = k;
            }
        }

        if (bestPos < 0)
        {
            rotated = cycle;
            return false;
        }

        rotated = new List<UvSegment>(m);
        for (int i = 0; i < m; i++)
        {
            rotated.Add(cycle[(bestPos + i) % m]);
        }

        return true;
    }

    private static void MergeCollinearChain(
        IReadOnlyList<UvSegment> chain,
        double uvTol,
        List<UvSegment> output)
    {
        int i = 0;
        while (i < chain.Count)
        {
            Point2d start = chain[i].Start;
            int fromVertex = chain[i].FromVertex;
            int lastGood = i;
            for (int j = i + 1; j < chain.Count; j++)
            {
                Point2d candidateEnd = chain[j].End;
                double dx = candidateEnd.X - start.X;
                double dy = candidateEnd.Y - start.Y;
                double lenSq = (dx * dx) + (dy * dy);
                if (!double.IsFinite(lenSq) || lenSq <= 0.0)
                {
                    break;
                }

                double invLen = 1.0 / Math.Sqrt(lenSq);
                double ux = dx * invLen;
                double uy = dy * invLen;

                bool ok = true;
                for (int k = i; k <= j; k++)
                {
                    double ex = chain[k].End.X - chain[k].Start.X;
                    double ey = chain[k].End.Y - chain[k].Start.Y;
                    if (((ex * ux) + (ey * uy)) <= 0.0)
                    {
                        ok = false;
                        break;
                    }
                }

                if (!ok)
                {
                    break;
                }

                for (int k = i; k < j; k++)
                {
                    Point2d mid = chain[k].End;
                    double perpDist = Math.Abs(((mid.X - start.X) * uy) - ((mid.Y - start.Y) * ux));
                    if (perpDist > uvTol)
                    {
                        ok = false;
                        break;
                    }
                }

                if (!ok)
                {
                    break;
                }

                lastGood = j;
            }

            output.Add(new UvSegment(start, chain[lastGood].End, fromVertex, chain[lastGood].ToVertex));
            i = lastGood + 1;
        }
    }

    private static (long Cu, long Cv) QuantizedCellKey(
        double u,
        double v,
        double originU,
        double originV,
        double cell)
    {
        double qx = Math.Clamp(Math.Floor((u - originU) / cell), -1e12, 1e12);
        double qy = Math.Clamp(Math.Floor((v - originV) / cell), -1e12, 1e12);
        return ((long)qx, (long)qy);
    }

    internal static bool TryMatchDirectedBoundarySegments(
        IReadOnlyList<UvSegment> origSegments,
        IReadOnlyList<UvSegment> currSegments,
        double originU,
        double originV,
        double domainExtent,
        double uvTol,
        out string? failureReason)
    {
        double cell = Math.Max(uvTol * 4.0, 1e-9);
        var buckets = new Dictionary<(long Cu, long Cv), List<int>>(currSegments.Count);
        for (int idx = 0; idx < currSegments.Count; idx++)
        {
            Point2d s = currSegments[idx].Start;
            (long Cu, long Cv) key = QuantizedCellKey(s.X, s.Y, originU, originV, cell);
            if (!buckets.TryGetValue(key, out List<int>? list))
            {
                list = new List<int>(2);
                buckets.Add(key, list);
            }

            list.Add(idx);
        }

        var consumed = new bool[currSegments.Count];
        double minStepLen = 1e-15 * domainExtent;

        for (int oIdx = 0; oIdx < origSegments.Count; oIdx++)
        {
            UvSegment orig = origSegments[oIdx];
            double len = Distance2d(orig.Start, orig.End);
            if (!double.IsFinite(len) || len <= 0.0)
            {
                failureReason = "original boundary contains invalid segment length";
                return false;
            }

            double ux = (orig.End.X - orig.Start.X) / len;
            double uy = (orig.End.Y - orig.Start.Y) / len;
            double maxEndT = 1.0 + (uvTol / len);
            Point2d curPoint = orig.Start;
            double curT = 0.0;
            bool matched = false;

            for (int step = 0; step < currSegments.Count; step++)
            {
                (long cu, long cv) = QuantizedCellKey(curPoint.X, curPoint.Y, originU, originV, cell);
                int bestIdx = -1;
                double bestPerpDist = double.PositiveInfinity;
                double bestNextT = curT;

                for (long du = -1; du <= 1; du++)
                {
                    for (long dv = -1; dv <= 1; dv++)
                    {
                        if (!buckets.TryGetValue((cu + du, cv + dv), out List<int>? candidates))
                        {
                            continue;
                        }

                        for (int ci = 0; ci < candidates.Count; ci++)
                        {
                            int idx = candidates[ci];
                            if (consumed[idx])
                            {
                                continue;
                            }

                            UvSegment cand = currSegments[idx];
                            if (Distance2d(cand.Start, curPoint) > uvTol)
                            {
                                continue;
                            }

                            double dx = cand.End.X - cand.Start.X;
                            double dy = cand.End.Y - cand.Start.Y;
                            if (((dx * ux) + (dy * uy)) <= 0.0)
                            {
                                continue;
                            }

                            if (Distance2d(cand.End, curPoint) <= minStepLen)
                            {
                                continue;
                            }

                            double relX = cand.End.X - orig.Start.X;
                            double relY = cand.End.Y - orig.Start.Y;
                            double perpDist = Math.Abs((relX * uy) - (relY * ux));
                            if (perpDist > uvTol)
                            {
                                continue;
                            }

                            double nextT = ((relX * ux) + (relY * uy)) / len;
                            if (nextT <= curT || nextT > maxEndT)
                            {
                                continue;
                            }

                            if (perpDist < bestPerpDist || (perpDist == bestPerpDist && idx < bestIdx))
                            {
                                bestPerpDist = perpDist;
                                bestNextT = nextT;
                                bestIdx = idx;
                            }
                        }
                    }
                }

                if (bestIdx < 0)
                {
                    break;
                }

                consumed[bestIdx] = true;
                curPoint = currSegments[bestIdx].End;
                curT = bestNextT;

                if (Distance2d(curPoint, orig.End) <= uvTol && Math.Abs(curT - 1.0) * len <= uvTol)
                {
                    matched = true;
                    break;
                }
            }

            if (!matched)
            {
                failureReason = "current UV boundary does not match original directed boundary edge";
                return false;
            }
        }

        for (int i = 0; i < consumed.Length; i++)
        {
            if (!consumed[i])
            {
                failureReason = "current mesh contains unconsumed extra UV boundary segments";
                return false;
            }
        }

        failureReason = null;
        return true;
    }
}
