using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Constrained loop and canonical segment insertion on <see cref="ConformalClipTriangulation"/>.</summary>
internal static class ConformalClipSegmentInserter
{
    internal static bool TryInsertLoop(
        ConformalClipTriangulation mesh,(double X, double Y, double U, double V)[] loop)
    {
        var loopIndices = new int[loop.Length];
        for (int i = 0; i < loop.Length; i++)
        {
            (double x, double y, double u, double v) = loop[i];
            if (!ConformalClipVertexInserter.TryInsertVertex(mesh, x, y, u, v, out int vi, pinStation: mesh.PreserveAllLoopStations))
            {
                return false;
            }

            loopIndices[i] = vi;
        }

        for (int i = 0; i < loopIndices.Length; i++)
        {
            int startV = loopIndices[i];
            int targetV = loopIndices[(i + 1) % loopIndices.Length];
            if (startV == targetV)
            {
                continue;
            }

            if (!TryInsertConstrainedSegment(mesh, startV, targetV))
            {
                return false;
            }
        }

        return true;
    }

    internal static bool TryInsertCanonicalLoop(

        ConformalClipTriangulation mesh,in CanonicalClipLoop loop)
    {
        var loopIndices = new int[loop.Points.Length];
        for (int i = 0; i < loop.Points.Length; i++)
        {
            CanonicalClipLoopPoint cp = loop.Points[i];
            if (!ConformalClipVertexInserter.TryInsertVertex(mesh, 
                    cp.X,
                    cp.Y,
                    cp.U,
                    cp.V,
                    out int vi,
                    pinStation: cp.IsPinned || mesh.PreserveAllLoopStations,
                    sourceTag: cp.Tag,
                    isExactLoopStation: true))
            {
                return false;
            }

            loopIndices[i] = vi;
        }

        for (int i = 0; i < loopIndices.Length; i++)
        {
            int startV = loopIndices[i];
            int targetV = loopIndices[(i + 1) % loopIndices.Length];
            CanonicalClipLoopSegment seg = loop.Segments[i];
            if (startV == targetV)
            {
                CanonicalClipLoopPoint p0 = loop.Points[i];
                CanonicalClipLoopPoint p1 = loop.Points[(i + 1) % loop.Points.Length];
                if (Math.Abs(seg.EndS - seg.StartS) <= 1e-12 ||
                    ConformalPolygonClip2D.Hypot(p1.X - p0.X, p1.Y - p0.Y) <= mesh.VertSnapTol)
                {
                    continue;
                }

                return false;
            }

            if (!TryInsertConstrainedSegment(mesh, startV, targetV, seg.EdgeIndex, seg.StartS, seg.EndS))
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryInsertConstrainedSegment(

        ConformalClipTriangulation mesh,
        int startV,
        int targetV,
        int canonicalEdgeIndex = -1,
        double startS = 0.0,
        double targetS = 0.0)
    {
        int curr = startV;
        double currS = startS;
        bool trackCanonical = canonicalEdgeIndex >= 0 && mesh.EvaluateCanonicalEdge is not null;
        List<(int Vert, double S)>? canonicalChain = trackCanonical
            ? new List<(int Vert, double S)>(4) { (startV, startS) }
            : null;
        int steps = 0;
        int maxSteps = Math.Max(4 * mesh.Tris.Count + 64, 512);

        while (curr != targetV && steps++ < maxSteps)
        {
            (double cx, double cy, _, _) = mesh.Verts[curr];
            (double tx, double ty, _, _) = mesh.Verts[targetV];
            double dx = tx - cx;
            double dy = ty - cy;
            double segLenSq = dx * dx + dy * dy;
            double segLen = Math.Sqrt(segLenSq);
            if (!(segLen > 0.0))
            {
                if (canonicalChain is not null)
                {
                    RecordCanonicalChainSegments(mesh, canonicalEdgeIndex, canonicalChain, targetV, targetS);
                }

                return true;
            }

            int bestCollinear = -1;
            double bestProj = double.NegativeInfinity;
            bool directHit = false;

            List<int> star = mesh.VertTris[curr];
            for (int i = 0; i < star.Count; i++)
            {
                ConformalClipTriangulation.Tri t = mesh.Tris[star[i]];
                if (!t.Active)
                {
                    continue;
                }

                int kCurr = t.FindVertexSlot(curr);
                int oppA = t.GetV((kCurr + 1) % 3);
                int oppB = t.GetV((kCurr + 2) % 3);
                if (oppA == targetV || oppB == targetV)
                {
                    directHit = true;
                    break;
                }

                for (int side = 0; side < 2; side++)
                {
                    int w = side == 0 ? oppA : oppB;
                    double wx = mesh.Verts[w].X - cx;
                    double wy = mesh.Verts[w].Y - cy;
                    double proj = wx * dx + wy * dy;
                    if (!(proj > 0.0) || proj >= segLenSq)
                    {
                        continue;
                    }

                    double perp = Math.Abs(mesh.Orient2D(curr, targetV, w)) / segLen;
                    if (perp <= mesh.EdgeSnapTol && proj > bestProj)
                    {
                        if (trackCanonical &&
                            !CanSnapIntermediateOntoCanonicalEdge(mesh, 
                                w, proj / segLenSq, currS, targetS, canonicalEdgeIndex, out _, out _))
                        {
                            continue;
                        }

                        bestProj = proj;
                        bestCollinear = w;
                    }
                }
            }

            if (directHit)
            {
                mesh.MarkEdgeBoundary(curr, targetV);
                canonicalChain?.Add((targetV, targetS));
                if (canonicalChain is not null)
                {
                    RecordCanonicalChainSegments(mesh, canonicalEdgeIndex, canonicalChain, targetV, targetS);
                }

                return true;
            }

            if (bestCollinear >= 0)
            {
                double nextS = currS;
                if (trackCanonical &&
                    CanSnapIntermediateOntoCanonicalEdge(mesh, 
                        bestCollinear,
                        bestProj / segLenSq,
                        currS,
                        targetS,
                        canonicalEdgeIndex,
                        out nextS,
                        out (double X, double Y, double U, double V) exactQ))
                {
                    SnapIntermediateVertexOnCanonicalEdge(mesh, bestCollinear, canonicalEdgeIndex, nextS, exactQ);
                }

                mesh.MarkEdgeBoundary(curr, bestCollinear);
                curr = bestCollinear;
                currS = nextS;
                canonicalChain?.Add((curr, currS));
                continue;
            }

            bool advanced = false;
            for (int i = 0; i < star.Count; i++)
            {
                int ti = star[i];
                ConformalClipTriangulation.Tri t = mesh.Tris[ti];
                if (!t.Active)
                {
                    continue;
                }

                int kCurr = t.FindVertexSlot(curr);
                int oppA = t.GetV((kCurr + 1) % 3);
                int oppB = t.GetV((kCurr + 2) % 3);
                double sA = mesh.Orient2D(curr, targetV, oppA);
                double sB = mesh.Orient2D(curr, targetV, oppB);
                if (!(sA < 0.0 && sB > 0.0))
                {
                    continue;
                }

                double denom = sB - sA;
                double alpha = -sA / denom;
                (double ax, double ay, double au, double av) = mesh.Verts[oppA];
                (double bx, double by, double bu, double bv) = mesh.Verts[oppB];
                double edgeLen = ConformalPolygonClip2D.Hypot(bx - ax, by - ay);
                if (alpha * edgeLen <= mesh.VertSnapTol &&
                    ((ax - cx) * dx + (ay - cy) * dy) > 0.0)
                {
                    if (!trackCanonical)
                    {
                        mesh.MarkEdgeBoundary(curr, oppA);
                        curr = oppA;
                        advanced = true;
                        break;
                    }

                    double projA = Math.Clamp(((ax - cx) * dx + (ay - cy) * dy) / segLenSq, 0.0, 1.0);
                    if (CanSnapIntermediateOntoCanonicalEdge(mesh, 
                            oppA,
                            projA,
                            currS,
                            targetS,
                            canonicalEdgeIndex,
                            out double sSnapA,
                            out (double X, double Y, double U, double V) qSnapA))
                    {
                        SnapIntermediateVertexOnCanonicalEdge(mesh, oppA, canonicalEdgeIndex, sSnapA, qSnapA);
                        mesh.MarkEdgeBoundary(curr, oppA);
                        curr = oppA;
                        currS = sSnapA;
                        canonicalChain?.Add((curr, currS));
                        advanced = true;
                        break;
                    }
                }

                if ((1.0 - alpha) * edgeLen <= mesh.VertSnapTol &&
                    ((bx - cx) * dx + (by - cy) * dy) > 0.0)
                {
                    if (!trackCanonical)
                    {
                        mesh.MarkEdgeBoundary(curr, oppB);
                        curr = oppB;
                        advanced = true;
                        break;
                    }

                    double projB = Math.Clamp(((bx - cx) * dx + (by - cy) * dy) / segLenSq, 0.0, 1.0);
                    if (CanSnapIntermediateOntoCanonicalEdge(mesh, 
                            oppB,
                            projB,
                            currS,
                            targetS,
                            canonicalEdgeIndex,
                            out double sSnapB,
                            out (double X, double Y, double U, double V) qSnapB))
                    {
                        SnapIntermediateVertexOnCanonicalEdge(mesh, oppB, canonicalEdgeIndex, sSnapB, qSnapB);
                        mesh.MarkEdgeBoundary(curr, oppB);
                        curr = oppB;
                        currS = sSnapB;
                        canonicalChain?.Add((curr, currS));
                        advanced = true;
                        break;
                    }
                }

                double px = ax + alpha * (bx - ax);
                double py = ay + alpha * (by - ay);
                double pu = au + alpha * (bu - au);
                double pv = av + alpha * (bv - av);
                ConformalClipVertexInserter.SplitEdge(mesh, ti, kCurr, px, py, pu, pv, isConstrainedSpoke: true, out int xVert);
                if (trackCanonical)
                {
                    double projX = Math.Clamp(((px - cx) * dx + (py - cy) * dy) / segLenSq, 0.0, 1.0);
                    double sX = currS + projX * (targetS - currS);
                    (double _, double _, double qu, double qv) = mesh.EvaluateCanonicalEdge!(canonicalEdgeIndex, sX);
                    mesh.CanonicalVertexStations[xVert] = (canonicalEdgeIndex, sX);
                    mesh.Verts[xVert] = (px, py, qu, qv);
                    currS = sX;
                }

                curr = xVert;
                canonicalChain?.Add((curr, currS));
                advanced = true;
                break;
            }

            if (!advanced)
            {
                return false;
            }
        }

        if (curr == targetV && canonicalChain is not null)
        {
            RecordCanonicalChainSegments(mesh, canonicalEdgeIndex, canonicalChain, targetV, targetS);
        }

        return curr == targetV;
    }

    private static bool CanSnapIntermediateOntoCanonicalEdge(

        ConformalClipTriangulation mesh,
        int vertIdx,
        double tFraction,
        double currS,
        double targetS,
        int canonicalEdgeIndex,
        out double snappedS,
        out (double X, double Y, double U, double V) exactQ)
    {
        double clampedT = Math.Clamp(tFraction, 0.0, 1.0);
        snappedS = currS + clampedT * (targetS - currS);
        exactQ = mesh.EvaluateCanonicalEdge!(canonicalEdgeIndex, snappedS);
        if (!double.IsFinite(exactQ.X) || !double.IsFinite(exactQ.Y) ||
            !double.IsFinite(exactQ.U) || !double.IsFinite(exactQ.V))
        {
            return false;
        }

        if (mesh.IsPinnedStation[vertIdx])
        {
            return ConformalPolygonClip2D.Hypot(exactQ.X - mesh.Verts[vertIdx].X, exactQ.Y - mesh.Verts[vertIdx].Y) <= mesh.VertSnapTol;
        }

        return mesh.CanMoveVertexSafely(vertIdx, exactQ.X, exactQ.Y);
    }

    private static void SnapIntermediateVertexOnCanonicalEdge(

        ConformalClipTriangulation mesh,
        int vertIdx,
        int canonicalEdgeIndex,
        double snappedS,
        in (double X, double Y, double U, double V) exactQ)
    {
        if (mesh.IsPinnedStation[vertIdx])
        {
            return;
        }

        mesh.Verts[vertIdx] = exactQ;
        mesh.CanonicalVertexStations[vertIdx] = (canonicalEdgeIndex, snappedS);
        mesh.InvalidateTrianglesTouchingVertex(vertIdx);
    }

    private static void RecordCanonicalChainSegments(

        ConformalClipTriangulation mesh,
        int edgeIndex,
        List<(int Vert, double S)> chain,
        int targetV,
        double targetS)
    {
        if (chain[^1].Vert != targetV)
        {
            chain.Add((targetV, targetS));
        }

        for (int i = 0; i < chain.Count - 1; i++)
        {
            (int u, double sU) = chain[i];
            (int v, double sV) = chain[i + 1];
            if (u == v)
            {
                continue;
            }

            (int Lo, int Hi) key = u < v ? (u, v) : (v, u);
            mesh.CanonicalSegments[key] = CanonicalClipEdgeSeg.Create(edgeIndex, u, sU, v, sV);
        }
    }
}
