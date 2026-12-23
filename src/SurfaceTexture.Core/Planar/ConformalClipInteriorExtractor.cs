using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Interior triangle extraction, boundary-mask assembly and canonical segment remapping for conformal clipping.</summary>
internal static class ConformalClipInteriorExtractor
{
    internal static bool TryExtractInteriorAndBuildBoundaryMasks(
        ConformalClipTriangulation mesh,
        (double X, double Y, double U, double V)[] outerLoop,
        List<(double X, double Y, double U, double V)[]> holeLoops,
        out ConformalPolygonClip2DResult? result)
    {
        result = null;
        var visited = new bool[mesh.Tris.Count];
        var keepTri = new bool[mesh.Tris.Count];
        var comp = new List<int>(64);
        var queue = new Queue<int>(64);

        for (int start = 0; start < mesh.Tris.Count; start++)
        {
            if (visited[start] || !mesh.Tris[start].Active)
            {
                continue;
            }

            comp.Clear();
            visited[start] = true;
            queue.Enqueue(start);
            int bestAreaTri = start;
            double bestArea = 0.0;

            while (queue.Count > 0)
            {
                int ti = queue.Dequeue();
                comp.Add(ti);
                ConformalClipTriangulation.Tri t = mesh.Tris[ti];
                double area2 = mesh.Orient2D(t.A, t.B, t.C);
                if (area2 > bestArea)
                {
                    bestArea = area2;
                    bestAreaTri = ti;
                }

                for (int k = 0; k < 3; k++)
                {
                    if (t.GetB(k))
                    {
                        continue;
                    }

                    int nb = t.GetN(k);
                    if (nb >= 0 && !visited[nb] && mesh.Tris[nb].Active)
                    {
                        visited[nb] = true;
                        queue.Enqueue(nb);
                    }
                }
            }

            if (!(bestArea > 0.0))
            {
                continue;
            }

            ConformalClipTriangulation.Tri rep = mesh.Tris[bestAreaTri];
            double cx = (mesh.Verts[rep.A].X + mesh.Verts[rep.B].X + mesh.Verts[rep.C].X) / 3.0;
            double cy = (mesh.Verts[rep.A].Y + mesh.Verts[rep.B].Y + mesh.Verts[rep.C].Y) / 3.0;

            bool inside = ConformalPolygonClip2D.IsPointInPolygonEvenOdd(cx, cy, outerLoop);
            if (inside)
            {
                for (int hi = 0; hi < holeLoops.Count; hi++)
                {
                    if (ConformalPolygonClip2D.IsPointInPolygonEvenOdd(cx, cy, holeLoops[hi]))
                    {
                        inside = false;
                        break;
                    }
                }
            }

            if (!inside)
            {
                continue;
            }

            for (int i = 0; i < comp.Count; i++)
            {
                keepTri[comp[i]] = true;
            }
        }

        // Compact out all unreferenced demand-grid or intermediate split vertices.
        var remap = new int[mesh.Verts.Count];
        Array.Fill(remap, -1);
        int usedCount = 0;
        int RemapVertex(int v)
        {
            int mapped = remap[v];
            if (mapped < 0)
            {
                mapped = usedCount++;
                remap[v] = mapped;
            }

            return mapped;
        }

        var outTriangles = new List<(int A, int B, int C)>(mesh.Tris.Count);
        var outPreserved = new List<bool>(mesh.Tris.Count);
        var edgeCounts = new Dictionary<(int Lo, int Hi), int>();
        void CountEdge(int u, int v)
        {
            (int Lo, int Hi) key = u < v ? (u, v) : (v, u);
            edgeCounts[key] = edgeCounts.TryGetValue(key, out int c) ? c + 1 : 1;
        }

        for (int ti = 0; ti < mesh.Tris.Count; ti++)
        {
            if (!keepTri[ti])
            {
                continue;
            }

            ConformalClipTriangulation.Tri t = mesh.Tris[ti];
            int ra = RemapVertex(t.A);
            int rb = RemapVertex(t.B);
            int rc = RemapVertex(t.C);
            outTriangles.Add((ra, rb, rc));
            outPreserved.Add(t.PreservedFromDemand);
            CountEdge(ra, rb);
            CountEdge(rb, rc);
            CountEdge(rc, ra);
        }

        if (outTriangles.Count == 0 || usedCount < 3)
        {
            return false;
        }

        var outVertices = new (double X, double Y)[usedCount];
        var outAuxCoords = new (double U, double V)[usedCount];
        var outPinned = new bool[usedCount];
        var outCanonicalStations = new (int EdgeIndex, double S)?[usedCount];
        var outSourceTags = new int[usedCount];
        for (int oldIdx = 0; oldIdx < remap.Length; oldIdx++)
        {
            int newIdx = remap[oldIdx];
            if (newIdx < 0)
            {
                continue;
            }

            outVertices[newIdx] = (mesh.Verts[oldIdx].X, mesh.Verts[oldIdx].Y);
            outAuxCoords[newIdx] = (mesh.Verts[oldIdx].U, mesh.Verts[oldIdx].V);
            outPinned[newIdx] = mesh.IsPinnedStation[oldIdx];
            outCanonicalStations[newIdx] = mesh.CanonicalVertexStations[oldIdx];
            outSourceTags[newIdx] = mesh.SourceLoopVertexTags[oldIdx];
        }

        var boundaryEdges = new HashSet<(int Lo, int Hi)>();
        var bNeighbors = new List<int>[usedCount];
        foreach (KeyValuePair<(int Lo, int Hi), int> kvp in edgeCounts)
        {
            if (kvp.Value != 1)
            {
                continue;
            }

            boundaryEdges.Add(kvp.Key);
            bNeighbors[kvp.Key.Lo] ??= new List<int>(2);
            bNeighbors[kvp.Key.Hi] ??= new List<int>(2);
            bNeighbors[kvp.Key.Lo].Add(kvp.Key.Hi);
            bNeighbors[kvp.Key.Hi].Add(kvp.Key.Lo);
        }

        var boundaryMasks = new byte[usedCount];
        for (int vi = 0; vi < usedCount; vi++)
        {
            List<int>? nbs = bNeighbors[vi];
            if (nbs is null || nbs.Count == 0)
            {
                boundaryMasks[vi] = 0;
                continue;
            }

            if (outPinned[vi])
            {
                boundaryMasks[vi] = 3;
                continue;
            }

            boundaryMasks[vi] = nbs.Count == 2 && IsCollinearBoundaryVertex(outVertices, nbs[0], vi, nbs[1])
                ? (byte)1
                : (byte)3;
        }

        Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg>? outCanonicalSegments = null;
        if (mesh.CanonicalSegments.Count > 0)
        {
            outCanonicalSegments = new Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg>(mesh.CanonicalSegments.Count);
            foreach (KeyValuePair<(int Lo, int Hi), CanonicalClipEdgeSeg> kvp in mesh.CanonicalSegments)
            {
                int rLo = remap[kvp.Key.Lo];
                int rHi = remap[kvp.Key.Hi];
                if (rLo < 0 || rHi < 0)
                {
                    continue;
                }

                (int Lo, int Hi) compactKey = rLo < rHi ? (rLo, rHi) : (rHi, rLo);
                if (boundaryEdges.Contains(compactKey))
                {
                    CanonicalClipEdgeSeg seg = kvp.Value;
                    outCanonicalSegments[compactKey] =
                        CanonicalClipEdgeSeg.Create(seg.EdgeIndex, rLo, seg.SLo, rHi, seg.SHi);
                }
            }
        }

        result = new ConformalPolygonClip2DResult(
            outVertices,
            outAuxCoords,
            outTriangles.ToArray(),
            boundaryMasks,
            boundaryEdges,
            outPreserved.ToArray(),
            canonicalSegments: outCanonicalSegments,
            canonicalVertexStations: outCanonicalStations,
            sourceLoopVertexTags: outSourceTags);
        return true;
    }

    private static bool IsCollinearBoundaryVertex((double X, double Y)[] verts, int n0, int mid, int n1)
    {
        double ax = verts[mid].X - verts[n0].X;
        double ay = verts[mid].Y - verts[n0].Y;
        double bx = verts[n1].X - verts[mid].X;
        double by = verts[n1].Y - verts[mid].Y;
        double la = ConformalPolygonClip2D.Hypot(ax, ay);
        double lb = ConformalPolygonClip2D.Hypot(bx, by);
        if (!(la > 0.0) || !(lb > 0.0))
        {
            return true;
        }

        double dot = (ax * bx + ay * by) / (la * lb);
        return dot > 1.0 - 1e-12;
    }
}
