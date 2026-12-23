using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Stitches, simplifies and clips structural polyline chains.</summary>
internal static class StructuredPolylineChainBuilder
{
    internal static void CheckCreaseDir(
        double c,
        double mSide,
        double pSide,
        double tol,
        byte bit,
        ref byte mask,
        ref sbyte bestPol,
        ref double bestScore)
    {
        double d1 = mSide - c;
        double d2 = pSide - c;
        double cur = Math.Abs(d1 + d2);
        if (cur <= tol)
        {
            return;
        }

        // Strict or weak 1D ridge/valley extremum.
        bool valley = d1 >= 0.0 && d2 >= 0.0 && (d1 > 0.0 || d2 > 0.0);
        bool ridge = d1 <= 0.0 && d2 <= 0.0 && (d1 < 0.0 || d2 < 0.0);
        if (!valley && !ridge)
        {
            return;
        }

        sbyte pol = ridge ? (sbyte)1 : (sbyte)-1;
        if (bestPol == 0 || cur > bestScore)
        {
            if (pol != bestPol)
            {
                mask = 0;
            }

            bestScore = cur;
            bestPol = pol;
        }

        if (pol == bestPol)
        {
            mask |= bit;
        }
    }

    internal static bool IsInsideLargeFlatComponent(
        int gx,
        int gy,
        int[,] cellComponentMap,
        List<(double Min, double Max, int Count, bool TouchesHigher, bool TouchesLower)> compRanges)
    {
        int cw = cellComponentMap.GetLength(0);
        int ch = cellComponentMap.GetLength(1);
        if (gx <= 0 || gx >= cw || gy <= 0 || gy >= ch)
        {
            return false;
        }

        int c00 = cellComponentMap[gx - 1, gy - 1];
        int c10 = cellComponentMap[gx, gy - 1];
        int c01 = cellComponentMap[gx - 1, gy];
        int c11 = cellComponentMap[gx, gy];
        return c00 >= 0 && c00 == c10 && c00 == c01 && c00 == c11 && compRanges[c00].Count >= 4;
    }

    internal static void StitchSegmentsIntoChains(
        List<(Vec2 A, Vec2 B)> segs,
        bool isCrease,
        List<List<Vec2>> outChains,
        List<bool> outIsCrease)
    {
        if (segs.Count == 0)
        {
            return;
        }

        const double keyScale = 1e6;
        static (long X, long Y) KeyOf(Vec2 p) => ((long)Math.Round(p.X * keyScale), (long)Math.Round(p.Y * keyScale));

        var verts = new List<Vec2>();
        var vertMap = new Dictionary<(long X, long Y), int>();
        var adj = new List<List<(int EdgeIdx, int OtherVert)>>();
        var edges = new List<(int U, int V, bool Used)>();

        int GetVert(Vec2 p)
        {
            var k = KeyOf(p);
            if (vertMap.TryGetValue(k, out int existing))
            {
                return existing;
            }

            int idx = verts.Count;
            verts.Add(p);
            vertMap.Add(k, idx);
            adj.Add(new List<(int, int)>());
            return idx;
        }

        for (int i = 0; i < segs.Count; i++)
        {
            int u = GetVert(segs[i].A);
            int v = GetVert(segs[i].B);
            if (u == v)
            {
                continue;
            }

            int eIdx = edges.Count;
            edges.Add((u, v, false));
            adj[u].Add((eIdx, v));
            adj[v].Add((eIdx, u));
        }

        // First trace chains starting at non-degree-2 junction/endpoint vertices.
        for (int startV = 0; startV < verts.Count; startV++)
        {
            if (adj[startV].Count == 2)
            {
                continue;
            }

            for (int ai = 0; ai < adj[startV].Count; ai++)
            {
                (int startE, int nextV) = adj[startV][ai];
                if (edges[startE].Used)
                {
                    continue;
                }

                TraceChain(startV, startE, nextV, verts, adj, edges, isCrease, outChains, outIsCrease);
            }
        }

        // Remaining unused edges are pure degree-2 closed loops.
        for (int eIdx = 0; eIdx < edges.Count; eIdx++)
        {
            if (edges[eIdx].Used)
            {
                continue;
            }

            TraceChain(edges[eIdx].U, eIdx, edges[eIdx].V, verts, adj, edges, isCrease, outChains, outIsCrease);
        }
    }

    internal static void TraceChain(
        int startV,
        int startE,
        int nextV,
        List<Vec2> verts,
        List<List<(int EdgeIdx, int OtherVert)>> adj,
        List<(int U, int V, bool Used)> edges,
        bool isCrease,
        List<List<Vec2>> outChains,
        List<bool> outIsCrease)
    {
        var chain = new List<Vec2> { verts[startV] };
        edges[startE] = edges[startE] with { Used = true };
        int cur = nextV;
        chain.Add(verts[cur]);

        while (cur != startV && adj[cur].Count == 2)
        {
            int nextEdge = -1;
            int nextNode = -1;
            for (int i = 0; i < 2; i++)
            {
                if (!edges[adj[cur][i].EdgeIdx].Used)
                {
                    nextEdge = adj[cur][i].EdgeIdx;
                    nextNode = adj[cur][i].OtherVert;
                    break;
                }
            }

            if (nextEdge < 0)
            {
                break;
            }

            edges[nextEdge] = edges[nextEdge] with { Used = true };
            cur = nextNode;
            chain.Add(verts[cur]);
        }

        outChains.Add(chain);
        outIsCrease.Add(isCrease);
    }

    internal static List<Vec2> SimplifyPolylineErrorBounded(
        TextureField field,
        List<Vec2> chain,
        double absHeight,
        double geomTolTexels,
        double heightTolMm,
        ref int sampleEvaluations)
    {
        int n = chain.Count;
        if (n <= 2)
        {
            return new List<Vec2>(chain);
        }

        bool isClosed = Math.Abs(chain[0].X - chain[^1].X) < 1e-8 && Math.Abs(chain[0].Y - chain[^1].Y) < 1e-8;
        int w = field.Width;
        int h = field.Height;

        var heights = new double[n];
        for (int i = 0; i < n; i++)
        {
            heights[i] = absHeight * field.SampleRepeatSmooth((chain[i].X + 0.5) / w, (chain[i].Y + 0.5) / h);
            sampleEvaluations++;
        }

        var keep = new bool[n];
        keep[0] = true;
        keep[n - 1] = true;

        if (isClosed && n >= 4)
        {
            // Anchor opposite-most vertex on closed loops so DP never collapses a loop to a single point.
            int farIdx = 1;
            double maxD2 = -1.0;
            for (int i = 1; i < n - 1; i++)
            {
                double dx = chain[i].X - chain[0].X;
                double dy = chain[i].Y - chain[0].Y;
                double d2 = (dx * dx) + (dy * dy);
                if (d2 > maxD2)
                {
                    maxD2 = d2;
                    farIdx = i;
                }
            }

            keep[farIdx] = true;
            DpRecurse(0, farIdx, chain, heights, field, w, h, absHeight, geomTolTexels, heightTolMm, keep, ref sampleEvaluations);
            DpRecurse(farIdx, n - 1, chain, heights, field, w, h, absHeight, geomTolTexels, heightTolMm, keep, ref sampleEvaluations);
        }
        else
        {
            DpRecurse(0, n - 1, chain, heights, field, w, h, absHeight, geomTolTexels, heightTolMm, keep, ref sampleEvaluations);
        }

        var simplified = new List<Vec2>();
        for (int i = 0; i < n; i++)
        {
            if (keep[i])
            {
                simplified.Add(chain[i]);
            }
        }

        return simplified;
    }

    internal static void DpRecurse(
        int start,
        int end,
        List<Vec2> chain,
        double[] heights,
        TextureField field,
        int w,
        int h,
        double absHeight,
        double geomTolTexels,
        double heightTolMm,
        bool[] keep,
        ref int sampleEvaluations)
    {
        if (end - start <= 1)
        {
            return;
        }

        Vec2 a = chain[start];
        Vec2 b = chain[end];
        double abx = b.X - a.X;
        double aby = b.Y - a.Y;
        double abLenSq = (abx * abx) + (aby * aby);
        double abLen = Math.Sqrt(abLenSq);

        int worstIdx = -1;
        double worstRatio = 1.0;

        for (int i = start + 1; i < end; i++)
        {
            Vec2 p = chain[i];
            double dist2D;
            double t;
            if (abLenSq <= 1e-18)
            {
                dist2D = Math.Sqrt(((p.X - a.X) * (p.X - a.X)) + ((p.Y - a.Y) * (p.Y - a.Y)));
                t = 0.0;
            }
            else
            {
                dist2D = Math.Abs(((p.X - a.X) * aby) - ((p.Y - a.Y) * abx)) / abLen;
                t = Math.Clamp((((p.X - a.X) * abx) + ((p.Y - a.Y) * aby)) / abLenSq, 0.0, 1.0);
            }

            double hInterp = heights[start] + ((heights[end] - heights[start]) * t);
            double hErr = Math.Abs(heights[i] - hInterp);

            double ratio = Math.Max(dist2D / geomTolTexels, hErr / Math.Max(1e-12, heightTolMm));
            if (ratio > worstRatio)
            {
                worstRatio = ratio;
                worstIdx = i;
            }
        }

        if (worstIdx < 0 && abLen > 2.5)
        {
            double mx = 0.5 * (a.X + b.X);
            double my = 0.5 * (a.Y + b.Y);
            double midH = absHeight * field.SampleRepeatSmooth((mx + 0.5) / w, (my + 0.5) / h);
            sampleEvaluations++;
            double midErr = Math.Abs(midH - (0.5 * (heights[start] + heights[end])));
            if (midErr > 1.25 * heightTolMm)
            {
                worstIdx = (start + end) >> 1;
            }
        }

        if (worstIdx > start && worstIdx < end)
        {
            keep[worstIdx] = true;
            DpRecurse(start, worstIdx, chain, heights, field, w, h, absHeight, geomTolTexels, heightTolMm, keep, ref sampleEvaluations);
            DpRecurse(worstIdx, end, chain, heights, field, w, h, absHeight, geomTolTexels, heightTolMm, keep, ref sampleEvaluations);
        }
    }

    internal static bool TryClipSegmentToRect(
        Vec2 a,
        Vec2 b,
        double xMin,
        double xMax,
        double yMin,
        double yMax,
        out Vec2 ca,
        out Vec2 cb)
    {
        double minDim = Math.Min(xMax - xMin, yMax - yMin);
        double clipEps = Math.Min(1e-12, 1e-6 * minDim);
        double t0 = 0.0;
        double t1 = 1.0;
        double dx = b.X - a.X;
        double dy = b.Y - a.Y;

        if (!ClipTest(-dx, a.X - xMin, clipEps, ref t0, ref t1) ||
            !ClipTest(dx, xMax - a.X, clipEps, ref t0, ref t1) ||
            !ClipTest(-dy, a.Y - yMin, clipEps, ref t0, ref t1) ||
            !ClipTest(dy, yMax - a.Y, clipEps, ref t0, ref t1))
        {
            ca = default;
            cb = default;
            return false;
        }

        ca = new Vec2(a.X + (t0 * dx), a.Y + (t0 * dy));
        cb = new Vec2(a.X + (t1 * dx), a.Y + (t1 * dy));
        double len2 = ((cb.X - ca.X) * (cb.X - ca.X)) + ((cb.Y - ca.Y) * (cb.Y - ca.Y));
        double minLen2 = Math.Max(1e-24, 1e-12 * Math.Min(1.0, minDim * minDim));
        return len2 > minLen2;
    }

    private static bool ClipTest(double p, double q, double eps, ref double t0, ref double t1)
    {
        if (Math.Abs(p) <= 1e-15)
        {
            return q >= -eps;
        }

        double r = q / p;
        if (p < 0.0)
        {
            if (r > t1) return false;
            if (r > t0) t0 = r;
        }
        else
        {
            if (r < t0) return false;
            if (r < t1) t1 = r;
        }

        return true;
    }
}
