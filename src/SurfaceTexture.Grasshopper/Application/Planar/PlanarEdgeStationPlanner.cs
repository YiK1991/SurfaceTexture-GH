using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Canonical arc-length parameterization and demand-crossing station planning on planar Brep edges.
/// </summary>
internal static class PlanarEdgeStationPlanner
{
    internal static double[] ComputeNormalizedArcLength(IReadOnlyList<Point3d> pts)
    {
        var cum = new double[pts.Count];
        if (pts.Count <= 1)
        {
            return cum;
        }

        double total = 0.0;
        for (int i = 1; i < pts.Count; i++)
        {
            total += pts[i - 1].DistanceTo(pts[i]);
            cum[i] = total;
        }

        if (!(total > 0.0))
        {
            for (int i = 1; i < cum.Length; i++)
            {
                cum[i] = (double)i / (cum.Length - 1);
            }

            return cum;
        }

        for (int i = 1; i < cum.Length - 1; i++)
        {
            cum[i] /= total;
        }

        cum[^1] = 1.0;
        return cum;
    }

    private readonly record struct NativeEdgeSegment2D(
        int EdgeIndex,
        double P0x,
        double P0y,
        double P1x,
        double P1y,
        double Sdx,
        double Sdy,
        double SegLenSq,
        double BbMinX,
        double BbMaxX,
        double BbMinY,
        double BbMaxY,
        double S0,
        double SSpan,
        Point3d P30,
        Point3d P31);

    internal static bool TryBuildCanonicalEdgeStationPlans(
        PlanarBrepTopology topology,
        (double X, double Y)[][] demandUvsByFace,
        (int A, int B, int C)[][] demandTrisByFace,
        out MultiFacePlanarPilot.CanonicalEdgeStationPlan[] plans)
    {
        int faceCount = topology.Faces.Length;
        int edgeCount = topology.Edges.Length;
        plans = new MultiFacePlanarPilot.CanonicalEdgeStationPlan[edgeCount];

        var baseCumSByEdge = new double[edgeCount][];
        var nonCadCrossingsByEdge = new List<(double S, Point3d Q)>[edgeCount];
        var incidentEdgesByFace = new List<int>[faceCount];
        for (int fi = 0; fi < faceCount; fi++)
        {
            incidentEdgesByFace[fi] = new List<int>(4);
        }

        for (int ei = 0; ei < edgeCount; ei++)
        {
            PlanarBrepEdgeInfo edge = topology.Edges[ei];
            baseCumSByEdge[ei] = ComputeNormalizedArcLength(edge.BasePoints3d);
            nonCadCrossingsByEdge[ei] = new List<(double S, Point3d Q)>();
            for (int ai = 0; ai < edge.AdjacentFaceIndices.Length; ai++)
            {
                int adjFi = edge.AdjacentFaceIndices[ai];
                if ((uint)adjFi < (uint)faceCount)
                {
                    incidentEdgesByFace[adjFi].Add(ei);
                }
            }
        }

        for (int fi = 0; fi < faceCount; fi++)
        {
            UntrimmedPlanarSourceDomain dom = topology.Faces[fi].Domain;
            if (!AlignedPlaneMapping.TryComputeOrthonormalBasis(dom, out Vector3d e1, out Vector3d e2))
            {
                return false;
            }

            List<int> faceEdges = incidentEdgesByFace[fi];
            if (faceEdges.Count == 0)
            {
                continue;
            }

            var segments = new List<NativeEdgeSegment2D>(faceEdges.Count * 2);
            for (int fei = 0; fei < faceEdges.Count; fei++)
            {
                int ei = faceEdges[fei];
                PlanarBrepEdgeInfo edge = topology.Edges[ei];
                double[] baseCumS = baseCumSByEdge[ei];
                Point3d[] basePts = edge.BasePoints3d;
                if (basePts.Length < 2)
                {
                    continue;
                }

                Vector3d d0 = basePts[0] - dom.Origin;
                double prevX = d0 * e1;
                double prevY = d0 * e2;
                for (int seg = 0; seg < basePts.Length - 1; seg++)
                {
                    Vector3d d1 = basePts[seg + 1] - dom.Origin;
                    double nextX = d1 * e1;
                    double nextY = d1 * e2;
                    double sdx = nextX - prevX;
                    double sdy = nextY - prevY;
                    double segLenSq = (sdx * sdx) + (sdy * sdy);
                    if (segLenSq > 0.0)
                    {
                        double segPad = 1e-9 * Math.Sqrt(segLenSq);
                        segments.Add(new NativeEdgeSegment2D(
                            ei,
                            prevX, prevY, nextX, nextY,
                            sdx, sdy, segLenSq,
                            Math.Min(prevX, nextX) - segPad,
                            Math.Max(prevX, nextX) + segPad,
                            Math.Min(prevY, nextY) - segPad,
                            Math.Max(prevY, nextY) + segPad,
                            baseCumS[seg],
                            baseCumS[seg + 1] - baseCumS[seg],
                            basePts[seg],
                            basePts[seg + 1]));
                    }

                    prevX = nextX;
                    prevY = nextY;
                }
            }

            if (segments.Count == 0)
            {
                continue;
            }

            double u0 = dom.U0;
            double v0 = dom.V0;
            double du1 = dom.Du * e1;
            double dv1 = dom.Dv * e1;
            double du2 = dom.Du * e2;
            double dv2 = dom.Dv * e2;

            (double X, double Y)[] uvs = demandUvsByFace[fi];
            (int A, int B, int C)[] tris = demandTrisByFace[fi];
            var seenBoundaryEdgeSegs = new HashSet<(int SegIdx, int Lo, int Hi)>();

            for (int ti = 0; ti < tris.Length; ti++)
            {
                (int a, int b, int c) = tris[ti];
                (double ua, double va) = uvs[a];
                (double ub, double vb) = uvs[b];
                (double uc, double vc) = uvs[c];

                double dau = ua - u0, dav = va - v0;
                double ax = (dau * du1) + (dav * dv1);
                double ay = (dau * du2) + (dav * dv2);

                double dbu = ub - u0, dbv = vb - v0;
                double bx = (dbu * du1) + (dbv * dv1);
                double by = (dbu * du2) + (dbv * dv2);

                double dcu = uc - u0, dcv = vc - v0;
                double cx = (dcu * du1) + (dcv * dv1);
                double cy = (dcu * du2) + (dcv * dv2);

                double tMinX = Math.Min(ax, Math.Min(bx, cx));
                double tMaxX = Math.Max(ax, Math.Max(bx, cx));
                double tMinY = Math.Min(ay, Math.Min(by, cy));
                double tMaxY = Math.Max(ay, Math.Max(by, cy));

                for (int si = 0; si < segments.Count; si++)
                {
                    NativeEdgeSegment2D seg = segments[si];
                    if (tMaxX < seg.BbMinX || tMinX > seg.BbMaxX ||
                        tMaxY < seg.BbMinY || tMinY > seg.BbMaxY)
                    {
                        continue;
                    }

                    List<(double S, Point3d Q)> crossings = nonCadCrossingsByEdge[seg.EdgeIndex];
                    AccumulateCanonicalSegmentEdgeCrossing(si, seg, a, ax, ay, b, bx, by, seenBoundaryEdgeSegs, crossings);
                    AccumulateCanonicalSegmentEdgeCrossing(si, seg, b, bx, by, c, cx, cy, seenBoundaryEdgeSegs, crossings);
                    AccumulateCanonicalSegmentEdgeCrossing(si, seg, c, cx, cy, a, ax, ay, seenBoundaryEdgeSegs, crossings);
                }
            }
        }

        for (int ei = 0; ei < edgeCount; ei++)
        {
            DeduplicateEdgeStations(
                topology.Edges[ei],
                baseCumSByEdge[ei],
                nonCadCrossingsByEdge[ei],
                out double[] outS,
                out Point3d[] outPts);
            plans[ei] = new MultiFacePlanarPilot.CanonicalEdgeStationPlan(outS, outPts, baseCumSByEdge[ei]);
        }

        return true;
    }

    private static void AccumulateCanonicalSegmentEdgeCrossing(
        int segIdx,
        in NativeEdgeSegment2D seg,
        int vertA,
        double ax,
        double ay,
        int vertB,
        double bx,
        double by,
        HashSet<(int SegIdx, int Lo, int Hi)> seenBoundaryEdgeSegs,
        List<(double S, Point3d Q)> nonCadCrossings)
    {
        if (Math.Max(ax, bx) < seg.BbMinX || Math.Min(ax, bx) > seg.BbMaxX ||
            Math.Max(ay, by) < seg.BbMinY || Math.Min(ay, by) > seg.BbMaxY)
        {
            return;
        }

        int lo, hi;
        double ux, uy, vx, vy;
        if (vertA <= vertB)
        {
            lo = vertA; ux = ax; uy = ay;
            hi = vertB; vx = bx; vy = by;
        }
        else
        {
            lo = vertB; ux = bx; uy = by;
            hi = vertA; vx = ax; vy = ay;
        }

        if (!seenBoundaryEdgeSegs.Add((segIdx, lo, hi)))
        {
            return;
        }

        double oU = (seg.Sdx * (uy - seg.P0y)) - (seg.Sdy * (ux - seg.P0x));
        double oV = (seg.Sdx * (vy - seg.P0y)) - (seg.Sdy * (vx - seg.P0x));
        if ((oU > 0.0 && oV > 0.0) || (oU < 0.0 && oV < 0.0))
        {
            return;
        }

        double edx = vx - ux;
        double edy = vy - uy;
        double q0 = (edx * (seg.P0y - uy)) - (edy * (seg.P0x - ux));
        double q1 = (edx * (seg.P1y - uy)) - (edy * (seg.P1x - ux));
        if (oU == 0.0 && oV == 0.0)
        {
            double tU = (((ux - seg.P0x) * seg.Sdx) + ((uy - seg.P0y) * seg.Sdy)) / seg.SegLenSq;
            double tV = (((vx - seg.P0x) * seg.Sdx) + ((vy - seg.P0y) * seg.Sdy)) / seg.SegLenSq;
            if (tU > 0.0 && tU < 1.0)
            {
                nonCadCrossings.Add((seg.S0 + (tU * seg.SSpan), ((1.0 - tU) * seg.P30) + (tU * seg.P31)));
            }

            if (tV > 0.0 && tV < 1.0)
            {
                nonCadCrossings.Add((seg.S0 + (tV * seg.SSpan), ((1.0 - tV) * seg.P30) + (tV * seg.P31)));
            }

            return;
        }

        if ((q0 > 0.0 && q1 > 0.0) || (q0 < 0.0 && q1 < 0.0))
        {
            return;
        }

        double denom = q0 - q1;
        if (denom == 0.0)
        {
            return;
        }

        double tCross = q0 / denom;
        if (tCross > 0.0 && tCross < 1.0)
        {
            double sGlob = seg.S0 + (tCross * seg.SSpan);
            Point3d qGlob = ((1.0 - tCross) * seg.P30) + (tCross * seg.P31);
            nonCadCrossings.Add((sGlob, qGlob));
        }
    }

    internal static double ComputeNormalizedEdgeFloat32Tol(
        in PlanarBrepEdgeInfo edge,
        IReadOnlyList<Point3d> pts,
        double ulpFactor)
    {
        double maxAbs = 0.0;
        for (int i = 0; i < pts.Count; i++)
        {
            Float32CoincidentEdgeCollapser.UpdateMaxAbsCoord(pts[i], ref maxAbs);
        }

        double maxF32Ulp = 0.0;
        if (maxAbs > 0.0)
        {
            float mf = (float)maxAbs;
            maxF32Ulp = (double)MathF.BitIncrement(mf) - mf;
        }

        double tol = Math.Max(ulpFactor * maxF32Ulp, 1e-8 * edge.TotalLength);
        return tol < 0.25 * edge.TotalLength ? tol : 1e-8 * edge.TotalLength;
    }

    private static void DeduplicateEdgeStations(
        in PlanarBrepEdgeInfo edge,
        double[] baseCumS,
        List<(double S, Point3d Q)> crossings,
        out double[] outS,
        out Point3d[] outPts)
    {
        double dedupTol = ComputeNormalizedEdgeFloat32Tol(edge, edge.BasePoints3d, 4.0);

        var stations = new List<(double S, Point3d Q, bool IsCad)>(
            edge.BasePoints3d.Length + crossings.Count);
        for (int i = 0; i < edge.BasePoints3d.Length; i++)
        {
            stations.Add((baseCumS[i], edge.BasePoints3d[i], true));
        }

        if (crossings.Count > 0)
        {
            crossings.Sort(static (a, b) => a.S.CompareTo(b.S));
            Point3d? lastKeptCrossing = null;
            for (int i = 0; i < crossings.Count; i++)
            {
                (double s, Point3d q) = crossings[i];
                if (!(s > 0.0 && s < 1.0))
                {
                    continue;
                }

                bool nearCad = false;
                for (int k = 0; k < edge.BasePoints3d.Length; k++)
                {
                    if (q.DistanceTo(edge.BasePoints3d[k]) <= dedupTol)
                    {
                        nearCad = true;
                        break;
                    }
                }

                if (nearCad)
                {
                    continue;
                }

                if (lastKeptCrossing is { } prevQ && q.DistanceTo(prevQ) <= dedupTol)
                {
                    continue;
                }

                lastKeptCrossing = q;
                stations.Add((s, q, false));
            }
        }

        stations.Sort(static (a, b) =>
        {
            int cmp = a.S.CompareTo(b.S);
            return cmp != 0 ? cmp : b.IsCad.CompareTo(a.IsCad);
        });

        outS = new double[stations.Count];
        outPts = new Point3d[stations.Count];
        for (int i = 0; i < stations.Count; i++)
        {
            outS[i] = stations[i].S;
            outPts[i] = stations[i].Q;
        }
    }

    internal static bool TryBuildFaceCanonicalLoops(
        in PlanarBrepFaceTopology face,
        in AlignedPlaneMapping mapping,
        PlanarBrepEdgeInfo[] edges,
        MultiFacePlanarPilot.CanonicalEdgeStationPlan[] edgePlans,
        out PlanarDomainClipper.CanonicalTrimLoop outerLoop,
        out List<PlanarDomainClipper.CanonicalTrimLoop> holeLoops)
    {
        outerLoop = new PlanarDomainClipper.CanonicalTrimLoop(Array.Empty<PlanarDomainClipper.CanonicalLoopPoint>(), Array.Empty<PlanarDomainClipper.CanonicalLoopSegment>());
        holeLoops = new List<PlanarDomainClipper.CanonicalTrimLoop>();
        if (!AlignedPlaneMapping.TryComputeOrthonormalBasis(face.Domain, out Vector3d e1, out Vector3d e2))
        {
            return false;
        }

        bool sawOuter = false;
        for (int li = 0; li < face.Loops.Length; li++)
        {
            PlanarBrepLoop loop = face.Loops[li];
            var points = new List<PlanarDomainClipper.CanonicalLoopPoint>(loop.Trims.Length * 4);
            var segments = new List<PlanarDomainClipper.CanonicalLoopSegment>(loop.Trims.Length * 4);
            var pts2d = new List<(double X, double Y)>(loop.Trims.Length * 4);

            for (int ti = 0; ti < loop.Trims.Length; ti++)
            {
                PlanarBrepTrimRef tr = loop.Trims[ti];
                MultiFacePlanarPilot.CanonicalEdgeStationPlan plan = edgePlans[tr.EdgeIndex];
                double[] stS = plan.StationsS;
                Point3d[] stQ = plan.Stations3d;
                if (stQ.Length < 2)
                {
                    return false;
                }

                if (!tr.Reversed)
                {
                    for (int k = 0; k < stQ.Length - 1; k++)
                    {
                        Point3d wp = stQ[k];
                        Point2d uv = mapping.WorldToSurfaceUv(face.Domain, wp);
                        points.Add(new PlanarDomainClipper.CanonicalLoopPoint(wp, uv, IsPinnedCanonical: true));
                        segments.Add(new PlanarDomainClipper.CanonicalLoopSegment(tr.EdgeIndex, stS[k], stS[k + 1]));
                        Vector3d d = wp - face.Domain.Origin;
                        pts2d.Add((d * e1, d * e2));
                    }
                }
                else
                {
                    for (int k = stQ.Length - 1; k >= 1; k--)
                    {
                        Point3d wp = stQ[k];
                        Point2d uv = mapping.WorldToSurfaceUv(face.Domain, wp);
                        points.Add(new PlanarDomainClipper.CanonicalLoopPoint(wp, uv, IsPinnedCanonical: true));
                        segments.Add(new PlanarDomainClipper.CanonicalLoopSegment(tr.EdgeIndex, stS[k], stS[k - 1]));
                        Vector3d d = wp - face.Domain.Origin;
                        pts2d.Add((d * e1, d * e2));
                    }
                }
            }

            if (points.Count < 3)
            {
                return false;
            }

            double twiceArea = 0.0;
            for (int i = 0; i < pts2d.Count; i++)
            {
                (double x0, double y0) = pts2d[i];
                (double x1, double y1) = pts2d[(i + 1) % pts2d.Count];
                twiceArea += (x0 * y1) - (y0 * x1);
            }

            bool needReverse = (!loop.IsHole && twiceArea < 0.0) || (loop.IsHole && twiceArea > 0.0);
            if (needReverse)
            {
                int n = points.Count;
                var revPts = new PlanarDomainClipper.CanonicalLoopPoint[n];
                var revSegs = new PlanarDomainClipper.CanonicalLoopSegment[n];
                for (int i = 0; i < n; i++)
                {
                    int origStart = (n - i) % n;
                    int origSegIdx = (n - 1 - i + n) % n;
                    PlanarDomainClipper.CanonicalLoopSegment origSeg = segments[origSegIdx];
                    revPts[i] = points[origStart];
                    revSegs[i] = new PlanarDomainClipper.CanonicalLoopSegment(origSeg.EdgeIndex, origSeg.EndS, origSeg.StartS);
                }

                var canonicalLoop = new PlanarDomainClipper.CanonicalTrimLoop(revPts, revSegs);
                if (!loop.IsHole)
                {
                    if (sawOuter) return false;
                    sawOuter = true;
                    outerLoop = canonicalLoop;
                }
                else
                {
                    holeLoops.Add(canonicalLoop);
                }
            }
            else
            {
                var canonicalLoop = new PlanarDomainClipper.CanonicalTrimLoop(points.ToArray(), segments.ToArray());
                if (!loop.IsHole)
                {
                    if (sawOuter) return false;
                    sawOuter = true;
                    outerLoop = canonicalLoop;
                }
                else
                {
                    holeLoops.Add(canonicalLoop);
                }
            }
        }

        return sawOuter;
    }

}
