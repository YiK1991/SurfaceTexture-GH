using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Section 6.4 local and domain-wide oriented UV boundary-cycle coverage proof for native cross-M0 mutations.
/// </summary>
internal static class NativeDomainUvCoverage
{
    internal readonly record struct UvTriangle(int V0, int V1, int V2);

    internal readonly struct VerifiedSingularLine
    {
        internal VerifiedSingularLine(bool isConstantV, double coord, Point3d polePoint3d)
        {
            IsConstantV = isConstantV;
            Coord = coord;
            PolePoint3d = polePoint3d;
        }

        internal bool IsConstantV { get; }
        internal double Coord { get; }
        internal Point3d PolePoint3d { get; }
        internal Point2d Project(Point2d uv) => IsConstantV ? new Point2d(uv.X, Coord) : new Point2d(Coord, uv.Y);
        internal double FixedCoord(Point2d uv) => IsConstantV ? uv.Y : uv.X;
        internal double VaryingCoord(Point2d uv) => IsConstantV ? uv.X : uv.Y;
    }

    internal static List<VerifiedSingularLine>? DetectVerifiedSingularLines(
        IReadOnlyList<UvTriangle> origTris,
        IReadOnlyList<Point2d> origUvs,
        IReadOnlyList<Point3d> origVertices,
        int sourceFace,
        GeometrySourceSide sourceSide,
        double numericalMargin,
        WholeComputeObservationBuilder.TryProjectNativeChartDelegate tryProjectNativeChart,
        WholeComputeObservationBuilder.TryEvaluateNativeDelegate tryEvaluateNative)
    {
        if (origTris is null || origTris.Count == 0 || origUvs is null || origVertices is null ||
            sourceFace < 0 || origVertices.Count != origUvs.Count)
        {
            return null;
        }

        double minU = double.PositiveInfinity;
        double maxU = double.NegativeInfinity;
        double minV = double.PositiveInfinity;
        double maxV = double.NegativeInfinity;
        var openHalfEdges = new HashSet<ulong>(EdgeKeyComparer.Instance);
        for (int i = 0; i < origTris.Count; i++)
        {
            UvTriangle tri = origTris[i];
            if (!NativeDomainUvBoundary.TryReadFiniteTriangleUvs(tri, origUvs, out Point2d uv0, out Point2d uv1, out Point2d uv2, out _))
            {
                return null;
            }

            NativeDomainUvBoundary.ExpandBounds(uv0, ref minU, ref maxU, ref minV, ref maxV);
            NativeDomainUvBoundary.ExpandBounds(uv1, ref minU, ref maxU, ref minV, ref maxV);
            NativeDomainUvBoundary.ExpandBounds(uv2, ref minU, ref maxU, ref minV, ref maxV);

            ToggleUndirectedBoundary(tri.V0, tri.V1, openHalfEdges);
            ToggleUndirectedBoundary(tri.V1, tri.V2, openHalfEdges);
            ToggleUndirectedBoundary(tri.V2, tri.V0, openHalfEdges);
        }

        double domainExtent = Math.Max(maxU - minU, maxV - minV);
        if (!double.IsFinite(domainExtent) || domainExtent <= 1e-15 || openHalfEdges.Count < 2)
        {
            return null;
        }

        var bVertSet = new HashSet<int>(openHalfEdges.Count);
        foreach (ulong key in openHalfEdges)
        {
            bVertSet.Add((int)(key >> 32));
            bVertSet.Add((int)(uint)key);
        }

        if (bVertSet.Count < 2)
        {
            return null;
        }

        var bVerts = new int[bVertSet.Count];
        bVertSet.CopyTo(bVerts);
        Array.Sort(bVerts);

        double uvTol = Math.Max(1e-12, domainExtent * 1e-6);
        double worldTol = Math.Max(numericalMargin, 1e-5);
        double worldTolSq = worldTol * worldTol;
        double cellSize = Math.Max(worldTol * 2.0, 1e-6);
        var spatialBuckets = new Dictionary<(long X, long Y, long Z), List<int>>(bVerts.Length);

        (long X, long Y, long Z) SpatialCell(Point3d p) =>
        (
            (long)Math.Clamp(Math.Floor(p.X / cellSize), -1e12, 1e12),
            (long)Math.Clamp(Math.Floor(p.Y / cellSize), -1e12, 1e12),
            (long)Math.Clamp(Math.Floor(p.Z / cellSize), -1e12, 1e12)
        );

        for (int i = 0; i < bVerts.Length; i++)
        {
            int v = bVerts[i];
            if (v < 0 || v >= origVertices.Count || !origVertices[v].IsValid)
            {
                continue;
            }

            (long X, long Y, long Z) cell = SpatialCell(origVertices[v]);
            if (!spatialBuckets.TryGetValue(cell, out List<int>? list))
            {
                list = new List<int>(2);
                spatialBuckets.Add(cell, list);
            }

            list.Add(v);
        }

        var visited = new HashSet<int>(bVerts.Length);
        var clusterVerts = new List<int>(32);
        var queue = new Queue<int>(32);
        List<VerifiedSingularLine>? lines = null;

        for (int i = 0; i < bVerts.Length; i++)
        {
            int seed = bVerts[i];
            if (seed < 0 || seed >= origVertices.Count || !origVertices[seed].IsValid || !visited.Add(seed))
            {
                continue;
            }

            clusterVerts.Clear();
            queue.Clear();
            queue.Enqueue(seed);
            Point3d polePt = origVertices[seed];

            while (queue.Count > 0)
            {
                int cur = queue.Dequeue();
                clusterVerts.Add(cur);
                Point3d pCur = origVertices[cur];
                (long cx, long cy, long cz) = SpatialCell(pCur);
                for (long dx = -1; dx <= 1; dx++)
                {
                    for (long dy = -1; dy <= 1; dy++)
                    {
                        for (long dz = -1; dz <= 1; dz++)
                        {
                            if (!spatialBuckets.TryGetValue((cx + dx, cy + dy, cz + dz), out List<int>? cand))
                            {
                                continue;
                            }

                            for (int k = 0; k < cand.Count; k++)
                            {
                                int nxt = cand[k];
                                if (!visited.Contains(nxt) &&
                                    origVertices[nxt].DistanceToSquared(pCur) <= worldTolSq &&
                                    visited.Add(nxt))
                                {
                                    queue.Enqueue(nxt);
                                }
                            }
                        }
                    }
                }
            }

            if (clusterVerts.Count < 2)
            {
                continue;
            }

            double cMinU = double.PositiveInfinity;
            double cMaxU = double.NegativeInfinity;
            double cMinV = double.PositiveInfinity;
            double cMaxV = double.NegativeInfinity;
            for (int k = 0; k < clusterVerts.Count; k++)
            {
                NativeDomainUvBoundary.ExpandBounds(origUvs[clusterVerts[k]], ref cMinU, ref cMaxU, ref cMinV, ref cMaxV);
            }

            bool isConstV;
            double coord;
            double otherMin;
            double otherMax;
            if ((cMaxV - cMinV) <= uvTol && (cMaxU - cMinU) > uvTol)
            {
                isConstV = true;
                coord = 0.5 * (cMinV + cMaxV);
                otherMin = cMinU;
                otherMax = cMaxU;
            }
            else if ((cMaxU - cMinU) <= uvTol && (cMaxV - cMinV) > uvTol)
            {
                isConstV = false;
                coord = 0.5 * (cMinU + cMaxU);
                otherMin = cMinV;
                otherMax = cMaxV;
            }
            else
            {
                continue;
            }

            bool allLanded = true;
            for (int pi = 0; pi < 5; pi++)
            {
                double t = pi * 0.25;
                double other = otherMin + (t * (otherMax - otherMin));
                Point2d probeUv = isConstV ? new Point2d(other, coord) : new Point2d(coord, other);
                if (!tryProjectNativeChart(sourceFace, probeUv, out Point2d projProbeUv) ||
                    !tryEvaluateNative(sourceFace, sourceSide, projProbeUv, out GeometrySourceEvaluation eval) ||
                    eval.SourceFaceIndex != sourceFace ||
                    eval.Side != sourceSide ||
                    !eval.Point.IsValid ||
                    eval.Point.DistanceToSquared(polePt) > worldTolSq)
                {
                    allLanded = false;
                    break;
                }
            }

            if (!allLanded)
            {
                continue;
            }

            bool duplicate = false;
            if (lines is not null)
            {
                for (int li = 0; li < lines.Count; li++)
                {
                    VerifiedSingularLine existing = lines[li];
                    if (existing.IsConstantV == isConstV &&
                        Math.Abs(existing.Coord - coord) <= uvTol &&
                        existing.PolePoint3d.DistanceToSquared(polePt) <= worldTolSq)
                    {
                        duplicate = true;
                        break;
                    }
                }
            }

            if (!duplicate)
            {
                lines ??= new List<VerifiedSingularLine>(2);
                lines.Add(new VerifiedSingularLine(isConstV, coord, polePt));
            }
        }

        return lines;
    }

    internal static void ToggleUndirectedBoundary(int from, int to, HashSet<ulong> openHalfEdges)
    {
        ulong rev = NativeDomainUvBoundary.DirectedEdgeKey(to, from);
        if (!openHalfEdges.Remove(rev))
        {
            openHalfEdges.Add(NativeDomainUvBoundary.DirectedEdgeKey(from, to));
        }
    }

    internal static bool TryVerifyDomainCoverage(
        IReadOnlyList<UvTriangle> origTris,
        IReadOnlyList<Point2d> origUvs,
        IReadOnlyList<UvTriangle> currTris,
        IReadOnlyList<Point2d> currUvs,
        bool allowCollinearBoundaryMerge,
        out string? failureReason,
        IReadOnlyList<VerifiedSingularLine>? singularLines = null,
        int sourceFace = -1,
        GeometrySourceSide sourceSide = GeometrySourceSide.Front,
        double singularWorldTol = 0.0,
        WholeComputeObservationBuilder.TryProjectNativeChartDelegate? tryProjectNativeChart = null,
        WholeComputeObservationBuilder.TryEvaluateNativeDelegate? tryEvaluateNative = null)
    {
        failureReason = null;

        if (origTris is null || origTris.Count == 0 || origUvs is null || origUvs.Count < 3 ||
            currTris is null || currTris.Count == 0 || currUvs is null || currUvs.Count < 3)
        {
            failureReason = "original or candidate UV mesh is empty";
            return false;
        }

        double minU = double.PositiveInfinity;
        double maxU = double.NegativeInfinity;
        double minV = double.PositiveInfinity;
        double maxV = double.NegativeInfinity;
        for (int i = 0; i < origTris.Count; i++)
        {
            UvTriangle tri = origTris[i];
            if (!NativeDomainUvBoundary.TryReadFiniteTriangleUvs(tri, origUvs, out Point2d uv0, out Point2d uv1, out Point2d uv2,
                    out failureReason))
            {
                return false;
            }

            NativeDomainUvBoundary.ExpandBounds(uv0, ref minU, ref maxU, ref minV, ref maxV);
            NativeDomainUvBoundary.ExpandBounds(uv1, ref minU, ref maxU, ref minV, ref maxV);
            NativeDomainUvBoundary.ExpandBounds(uv2, ref minU, ref maxU, ref minV, ref maxV);
        }

        for (int i = 0; i < currTris.Count; i++)
        {
            if (!NativeDomainUvBoundary.TryReadFiniteTriangleUvs(currTris[i], currUvs, out _, out _, out _, out failureReason))
            {
                return false;
            }
        }

        double uSpan = maxU - minU;
        double vSpan = maxV - minV;
        double domainExtent = Math.Max(uSpan, vSpan);
        if (!double.IsFinite(domainExtent) || domainExtent <= 1e-15)
        {
            failureReason = "original UV domain extent is degenerate or non-finite";
            return false;
        }

        double uvTol = Math.Max(1e-12, domainExtent * 1e-7);
        double domainAreaScale = Math.Max(uSpan * vSpan, domainExtent * domainExtent * 1e-12);
        double minTwiceUvArea = Math.Max(1e-24, domainAreaScale * 1e-14);

        int expectedSign = 0;
        if (!NativeDomainUvBoundary.TryExtractOrientedBoundary(
                origTris, origUvs, minTwiceUvArea, ref expectedSign,
                out double origTwiceAreaSum, out HashSet<ulong> openOrigHalfEdges, out failureReason))
        {
            failureReason = "original domain " + failureReason;
            return false;
        }

        if (!NativeDomainUvBoundary.TryExtractOrientedBoundary(
                currTris, currUvs, minTwiceUvArea, ref expectedSign,
                out double currTwiceAreaSum, out HashSet<ulong> openCurrHalfEdges,
                out failureReason))
        {
            failureReason = "current domain " + failureReason;
            return false;
        }

        IReadOnlyList<Point2d> effectiveOrigUvs = origUvs;
        IReadOnlyList<Point2d> effectiveCurrUvs = currUvs;
        bool origClosed = false;
        bool currClosed = false;
        if (singularLines is { Count: > 0 } && sourceFace >= 0 &&
            tryProjectNativeChart is not null && tryEvaluateNative is not null)
        {
            CloseSingularPoleNotches(
                openOrigHalfEdges, origUvs, singularLines, domainExtent, minTwiceUvArea, uvTol, expectedSign,
                sourceFace, sourceSide, singularWorldTol, tryProjectNativeChart, tryEvaluateNative,
                ref origTwiceAreaSum, out effectiveOrigUvs, out origClosed);
            CloseSingularPoleNotches(
                openCurrHalfEdges, currUvs, singularLines, domainExtent, minTwiceUvArea, uvTol, expectedSign,
                sourceFace, sourceSide, singularWorldTol, tryProjectNativeChart, tryEvaluateNative,
                ref currTwiceAreaSum, out effectiveCurrUvs, out currClosed);
        }

        double areaTol = Math.Max(minTwiceUvArea * 100.0, origTwiceAreaSum * 1e-6);
        if (!double.IsFinite(currTwiceAreaSum) || Math.Abs(currTwiceAreaSum - origTwiceAreaSum) > areaTol)
        {
            failureReason = FormattableString.Invariant(
                $"UV area parity failed: orig={0.5 * origTwiceAreaSum:R}, curr={0.5 * currTwiceAreaSum:R}");
            return false;
        }

        bool effectiveCollinear = allowCollinearBoundaryMerge || origClosed || currClosed;
        if (!NativeDomainUvBoundary.TryBuildBoundarySegments(
                openOrigHalfEdges, effectiveOrigUvs, domainExtent, uvTol, effectiveCollinear,
                out List<NativeDomainUvBoundary.UvSegment> origSegments, out failureReason))
        {
            failureReason = "original boundary " + failureReason;
            return false;
        }

        if (!NativeDomainUvBoundary.TryBuildBoundarySegments(
                openCurrHalfEdges, effectiveCurrUvs, domainExtent, uvTol, effectiveCollinear,
                out List<NativeDomainUvBoundary.UvSegment> currSegments, out failureReason))
        {
            failureReason = "current boundary " + failureReason;
            return false;
        }

        return NativeDomainUvBoundary.TryMatchDirectedBoundarySegments(origSegments, currSegments, minU, minV, domainExtent, uvTol,
            out failureReason);
    }

    private static void CloseSingularPoleNotches(
        HashSet<ulong> openHalfEdges,
        IReadOnlyList<Point2d> uvs,
        IReadOnlyList<VerifiedSingularLine> singularLines,
        double domainExtent,
        double minTwiceUvArea,
        double uvTol,
        int expectedSign,
        int sourceFace,
        GeometrySourceSide sourceSide,
        double singularWorldTol,
        WholeComputeObservationBuilder.TryProjectNativeChartDelegate tryProjectNativeChart,
        WholeComputeObservationBuilder.TryEvaluateNativeDelegate tryEvaluateNative,
        ref double twiceAreaSum,
        out IReadOnlyList<Point2d> closedUvs,
        out bool anyClosed)
    {
        closedUvs = uvs;
        anyClosed = false;
        if (openHalfEdges.Count == 0 || singularLines.Count == 0)
        {
            return;
        }

        double singularUvTol = Math.Max(1e-12, domainExtent * 1e-6);
        double quantScale = 1.0 / Math.Max(uvTol * 2.0, 1e-12);
        double worldTol = Math.Max(singularWorldTol, 1e-5);
        double worldTolSq = worldTol * worldTol;
        double minSegLen = 1e-12 * domainExtent;

        var sortedKeys = new ulong[openHalfEdges.Count];
        openHalfEdges.CopyTo(sortedKeys);
        Array.Sort(sortedKeys);

        var boundVertsSet = new HashSet<int>(sortedKeys.Length);
        for (int i = 0; i < sortedKeys.Length; i++)
        {
            boundVertsSet.Add((int)(sortedKeys[i] >> 32));
            boundVertsSet.Add((int)(uint)sortedKeys[i]);
        }

        var boundVerts = new int[boundVertsSet.Count];
        boundVertsSet.CopyTo(boundVerts);
        Array.Sort(boundVerts);

        var projVertexCache = new Dictionary<(int LineIdx, long QuantOther), int>(64);
        var evalVerifiedCache = new Dictionary<(int LineIdx, long QuantOther), bool>(64);
        for (int i = 0; i < boundVerts.Length; i++)
        {
            int bv = boundVerts[i];
            Point2d puv = uvs[bv];
            for (int li = 0; li < singularLines.Count; li++)
            {
                VerifiedSingularLine line = singularLines[li];
                if (Math.Abs(line.FixedCoord(puv) - line.Coord) <= singularUvTol)
                {
                    long q = (long)Math.Clamp(Math.Round(line.VaryingCoord(puv) * quantScale), -1e12, 1e12);
                    projVertexCache.TryAdd((li, q), bv);
                }
            }
        }

        List<Point2d>? closedList = null;
        for (int i = 0; i < sortedKeys.Length; i++)
        {
            ulong edgeKey = sortedKeys[i];
            if (!openHalfEdges.Contains(edgeKey))
            {
                continue;
            }

            int a = (int)(edgeKey >> 32);
            int b = (int)(uint)edgeKey;
            Point2d uvA = closedList is not null ? closedList[a] : uvs[a];
            Point2d uvB = closedList is not null ? closedList[b] : uvs[b];

            for (int li = 0; li < singularLines.Count; li++)
            {
                VerifiedSingularLine line = singularLines[li];
                bool aOn = Math.Abs(line.FixedCoord(uvA) - line.Coord) <= singularUvTol;
                bool bOn = Math.Abs(line.FixedCoord(uvB) - line.Coord) <= singularUvTol;
                if (aOn == bOn)
                {
                    continue;
                }

                Point2d uvP = aOn ? uvA : uvB;
                Point2d uvR = aOn ? uvB : uvA;
                double otherCoord = line.VaryingCoord(uvR);
                if (Math.Abs(line.VaryingCoord(uvP) - otherCoord) <= uvTol)
                {
                    continue;
                }

                Point2d projUv = line.Project(uvR);
                if (NativeDomainUvBoundary.Distance2d(uvA, projUv) <= minSegLen || NativeDomainUvBoundary.Distance2d(projUv, uvB) <= minSegLen)
                {
                    continue;
                }

                double notchTwiceArea = NativeDomainUvBoundary.SignedTwiceUvArea(uvA, projUv, uvB) * expectedSign;
                if (!double.IsFinite(notchTwiceArea) || notchTwiceArea <= minTwiceUvArea)
                {
                    continue;
                }

                long qOther = (long)Math.Clamp(Math.Round(otherCoord * quantScale), -1e12, 1e12);
                var cacheKey = (li, qOther);
                if (!evalVerifiedCache.TryGetValue(cacheKey, out bool poleValid))
                {
                    poleValid = tryProjectNativeChart(sourceFace, projUv, out Point2d mappedUv) &&
                        tryEvaluateNative(sourceFace, sourceSide, mappedUv, out GeometrySourceEvaluation eval) &&
                        eval.SourceFaceIndex == sourceFace &&
                        eval.Side == sourceSide &&
                        eval.Point.IsValid &&
                        eval.Point.DistanceToSquared(line.PolePoint3d) <= worldTolSq;
                    evalVerifiedCache.Add(cacheKey, poleValid);
                }

                if (!poleValid)
                {
                    continue;
                }

                if (!projVertexCache.TryGetValue(cacheKey, out int vProj) ||
                    Math.Abs(line.VaryingCoord(closedList is not null ? closedList[vProj] : uvs[vProj]) - otherCoord) > singularUvTol)
                {
                    closedList ??= new List<Point2d>(uvs);
                    vProj = closedList.Count;
                    closedList.Add(projUv);
                    projVertexCache[cacheKey] = vProj;
                }

                if (vProj == a || vProj == b)
                {
                    continue;
                }

                openHalfEdges.Remove(edgeKey);
                ToggleUndirectedBoundary(a, vProj, openHalfEdges);
                ToggleUndirectedBoundary(vProj, b, openHalfEdges);
                twiceAreaSum += notchTwiceArea;
                anyClosed = true;
                break;
            }
        }

        if (closedList is not null)
        {
            closedUvs = closedList;
        }
    }
}
