using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>2D cap polygon boundary extraction, ear clipping and float32 collapse repair helpers.</summary>
internal static class CylinderCapPolygonRepair
{
    internal static bool TryExtractSingleCcwBoundaryLoop(
        List<(int A, int B, int C)> tris,
        out List<int> loop,
        out bool[] isBoundary)
    {
        loop = new List<int>();
        isBoundary = Array.Empty<bool>();
        if (tris.Count == 0)
        {
            return false;
        }

        int maxVert = 0;
        var directedEdges = new HashSet<(int U, int V)>(tris.Count * 3);
        for (int ti = 0; ti < tris.Count; ti++)
        {
            (int a, int b, int c) = tris[ti];
            if (a > maxVert) maxVert = a;
            if (b > maxVert) maxVert = b;
            if (c > maxVert) maxVert = c;
            if (!directedEdges.Add((a, b)) || !directedEdges.Add((b, c)) || !directedEdges.Add((c, a)))
            {
                return false;
            }
        }

        var nextByVert = new Dictionary<int, int>();
        foreach ((int u, int v) in directedEdges)
        {
            if (!directedEdges.Contains((v, u)))
            {
                if (!nextByVert.TryAdd(u, v))
                {
                    return false;
                }
            }
        }

        if (nextByVert.Count < 3)
        {
            return false;
        }

        isBoundary = new bool[maxVert + 1];
        int start = -1;
        foreach (int k in nextByVert.Keys)
        {
            start = k;
            break;
        }

        int cur = start;
        for (int step = 0; step < nextByVert.Count; step++)
        {
            loop.Add(cur);
            isBoundary[cur] = true;
            if (!nextByVert.TryGetValue(cur, out cur))
            {
                return false;
            }
        }

        return cur == start && loop.Count == nextByVert.Count;
    }

    internal static bool TryRemoveInteriorVertexByEarClipping(
        List<(double X, double Y)> verts,
        List<(int A, int B, int C)> tris,
        int targetV,
        double areaEps,
        Func<int, int, int, bool>? isValidTriangle = null)
    {
        var incidentIndices = new List<int>(12);
        var nextInStar = new Dictionary<int, int>(12);
        for (int ti = 0; ti < tris.Count; ti++)
        {
            (int a, int b, int c) = tris[ti];
            if (a != targetV && b != targetV && c != targetV)
            {
                continue;
            }

            incidentIndices.Add(ti);
            int oppU;
            int oppV;
            if (a == targetV) { oppU = b; oppV = c; }
            else if (b == targetV) { oppU = c; oppV = a; }
            else { oppU = a; oppV = b; }

            if (!nextInStar.TryAdd(oppU, oppV))
            {
                return false;
            }
        }

        if (incidentIndices.Count < 3 || nextInStar.Count != incidentIndices.Count)
        {
            return false;
        }

        int start = -1;
        foreach (int k in nextInStar.Keys)
        {
            start = k;
            break;
        }

        var ring = new List<int>(nextInStar.Count);
        int cur = start;
        for (int i = 0; i < nextInStar.Count; i++)
        {
            ring.Add(cur);
            if (!nextInStar.TryGetValue(cur, out cur))
            {
                return false;
            }
        }

        if (cur != start || ring.Count < 3)
        {
            return false;
        }

        var newTris = new List<(int A, int B, int C)>(ring.Count - 2);
        var work = new List<int>(ring);
        int guard = work.Count * work.Count + 4;
        while (work.Count > 3 && guard-- > 0)
        {
            bool clipped = false;
            int m = work.Count;
            for (int i = 0; i < m; i++)
            {
                int prev = work[(i - 1 + m) % m];
                int curr = work[i];
                int next = work[(i + 1) % m];
                if (Orient2D(verts[prev], verts[curr], verts[next]) <= areaEps ||
                    (isValidTriangle is not null && !isValidTriangle(prev, curr, next)))
                {
                    continue;
                }

                bool containsOther = false;
                for (int j = 0; j < m; j++)
                {
                    int q = work[j];
                    if (q == prev || q == curr || q == next)
                    {
                        continue;
                    }

                    if (PointInOrOnTriangle(verts[q], verts[prev], verts[curr], verts[next], areaEps))
                    {
                        containsOther = true;
                        break;
                    }
                }

                if (containsOther)
                {
                    continue;
                }

                newTris.Add((prev, curr, next));
                work.RemoveAt(i);
                clipped = true;
                break;
            }

            if (!clipped)
            {
                return false;
            }
        }

        if (work.Count != 3 ||
            Orient2D(verts[work[0]], verts[work[1]], verts[work[2]]) <= areaEps ||
            (isValidTriangle is not null && !isValidTriangle(work[0], work[1], work[2])))
        {
            return false;
        }

        newTris.Add((work[0], work[1], work[2]));
        int replaceCount = Math.Min(incidentIndices.Count, newTris.Count);
        for (int i = 0; i < replaceCount; i++)
        {
            tris[incidentIndices[i]] = newTris[i];
        }

        for (int i = incidentIndices.Count - 1; i >= replaceCount; i--)
        {
            int removeIdx = incidentIndices[i];
            int lastIdx = tris.Count - 1;
            if (removeIdx < lastIdx)
            {
                tris[removeIdx] = tris[lastIdx];
            }

            tris.RemoveAt(lastIdx);
        }

        for (int i = replaceCount; i < newTris.Count; i++)
        {
            tris.Add(newTris[i]);
        }

        return true;

        static bool PointInOrOnTriangle(
            in (double X, double Y) p,
            in (double X, double Y) a,
            in (double X, double Y) b,
            in (double X, double Y) c,
            double areaEps)
        {
            double tol = -areaEps * 1e-4;
            return Orient2D(a, b, p) >= tol &&
                   Orient2D(b, c, p) >= tol &&
                   Orient2D(c, a, p) >= tol;
        }
    }

    internal static bool TryFlipBoundaryTriangleDiagonal(
        List<(double X, double Y)> verts,
        List<(int A, int B, int C)> tris,
        int badTriIdx,
        double areaEps,
        Func<int, int, int, bool>? isValidTriangle = null)
    {
        (int a, int b, int c) = tris[badTriIdx];
        ReadOnlySpan<(int U, int V, int W)> edges = stackalloc (int, int, int)[] { (a, b, c), (b, c, a), (c, a, b) };
        for (int ei = 0; ei < edges.Length; ei++)
        {
            (int u, int v, int w) = edges[ei];
            for (int tj = 0; tj < tris.Count; tj++)
            {
                if (tj == badTriIdx)
                {
                    continue;
                }

                (int ta, int tb, int tc) = tris[tj];
                int d;
                if (ta == v && tb == u) d = tc;
                else if (tb == v && tc == u) d = ta;
                else if (tc == v && ta == u) d = tb;
                else continue;

                if (d == w)
                {
                    continue;
                }

                if (Orient2D(verts[u], verts[d], verts[w]) > areaEps &&
                    Orient2D(verts[d], verts[v], verts[w]) > areaEps &&
                    (isValidTriangle is null || (isValidTriangle(u, d, w) && isValidTriangle(d, v, w))))
                {
                    tris[badTriIdx] = (u, d, w);
                    tris[tj] = (d, v, w);
                    return true;
                }

                break;
            }
        }

        return false;
    }

    internal static bool TryCollapseFloat32CoincidentBoundaryEdge(
        List<(int A, int B, int C)> tris,
        bool[] isBoundary,
        int seamVertex,
        int badTriIdx,
        Func<int, int, bool> areFloat32Coincident)
    {
        (int a, int b, int c) = tris[badTriIdx];
        ReadOnlySpan<(int U, int V)> edges = stackalloc (int, int)[] { (a, b), (b, c), (c, a) };
        for (int ei = 0; ei < edges.Length; ei++)
        {
            (int u, int v) = edges[ei];
            if (u >= isBoundary.Length || v >= isBoundary.Length || !isBoundary[u] || !isBoundary[v])
            {
                continue;
            }

            if (!areFloat32Coincident(u, v))
            {
                continue;
            }

            bool isInteriorChord = false;
            for (int tj = 0; tj < tris.Count; tj++)
            {
                (int ta, int tb, int tc) = tris[tj];
                if ((ta == v && tb == u) || (tb == v && tc == u) || (tc == v && ta == u))
                {
                    isInteriorChord = true;
                    break;
                }
            }

            if (isInteriorChord)
            {
                continue;
            }

            int keep = v == seamVertex ? v : u;
            int drop = keep == u ? v : u;
            for (int ti = tris.Count - 1; ti >= 0; ti--)
            {
                (int ta, int tb, int tc) = tris[ti];
                if (ta == drop) ta = keep;
                if (tb == drop) tb = keep;
                if (tc == drop) tc = keep;
                if (ta == tb || tb == tc || tc == ta)
                {
                    int lastIdx = tris.Count - 1;
                    if (ti < lastIdx)
                    {
                        tris[ti] = tris[lastIdx];
                    }

                    tris.RemoveAt(lastIdx);
                }
                else if (ta != tris[ti].A || tb != tris[ti].B || tc != tris[ti].C)
                {
                    tris[ti] = (ta, tb, tc);
                }
            }

            isBoundary[drop] = false;
            return true;
        }

        return false;
    }

    private static double Orient2D(in (double X, double Y) a, in (double X, double Y) b, in (double X, double Y) c) =>
        ((b.X - a.X) * (c.Y - a.Y)) - ((b.Y - a.Y) * (c.X - a.X));

}
