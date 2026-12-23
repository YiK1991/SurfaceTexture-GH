using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Closed-seam pair removal and local ear-clipping cavity repair for cylinders.</summary>
internal static class CylinderEarClipOperations
{
    internal static bool TryRemoveClosedSeamPair(
        int drop,
        double sMin,
        double sMax,
        IReadOnlyList<int> oppSeamVerts,
        List<(double S, double Z)> coords2D,
        List<(int A, int B, int C)> tris2D,
        List<bool> activeTri,
        List<bool> queued,
        List<int>[] vertTris,
        EarClipScratch scratch,
        out int addedTrisStart)
    {
        addedTrisStart = tris2D.Count;
        double dropS = coords2D[drop].S;
        double dropZ = coords2D[drop].Z;
        if (dropS != sMin && dropS != sMax)
        {
            return false;
        }

        double oppS = dropS == sMin ? sMax : sMin;
        int dropMate = -1;
        double bestDz = 1e-8;
        for (int k = 0; k < oppSeamVerts.Count; k++)
        {
            int i = oppSeamVerts[k];
            if (i == drop || vertTris[i].Count == 0) continue;
            double dz = Math.Abs(coords2D[i].Z - dropZ);
            if (dz <= bestDz && HasActiveTriangle(i, activeTri, vertTris))
            {
                bestDz = dz;
                dropMate = i;
            }
        }

        if (dropMate < 0)
        {
            return false;
        }

        CollectActiveIncidentTriangles(drop, tris2D, activeTri, vertTris, scratch.TrisA);
        CollectActiveIncidentTriangles(dropMate, tris2D, activeTri, vertTris, scratch.TrisB);
        if (scratch.TrisA.Count < 2 || scratch.TrisB.Count < 2)
        {
            return false;
        }

        scratch.Replacements.Clear();
        if (!TryClipOneSidedBoundaryTriangles(drop, scratch.TrisA, dropS, 0.0, lineIsZ: false, coords2D, tris2D, scratch, scratch.Replacements, out _, out _) ||
            !TryClipOneSidedBoundaryTriangles(dropMate, scratch.TrisB, oppS, 0.0, lineIsZ: false, coords2D, tris2D, scratch, scratch.Replacements, out _, out _))
        {
            return false;
        }

        CommitEarClipReplacements(scratch.TrisA, scratch.Replacements, activeTri, tris2D, queued, vertTris, vertTris[drop]);
        for (int i = 0; i < scratch.TrisB.Count; i++)
        {
            activeTri[scratch.TrisB[i]] = false;
        }

        vertTris[dropMate].Clear();
        return true;
    }

    internal static bool TryRemoveVertexByEarClipping(
        int drop,
        int dropPriority,
        double cutS,
        double sMin,
        double sMax,
        double snapEpsS,
        List<(double S, double Z)> coords2D,
        List<(int A, int B, int C)> tris2D,
        List<bool> activeTri,
        List<bool> queued,
        List<int>[] vertTris,
        double axialStart,
        double axialEnd,
        EarClipScratch scratch,
        out int addedTrisStart)
    {
        addedTrisStart = tris2D.Count;
        CollectActiveIncidentTriangles(drop, tris2D, activeTri, vertTris, scratch.DropTris);
        List<int> dropTris = scratch.DropTris;
        List<(int A, int B, int C)> replacements = scratch.Replacements;
        replacements.Clear();

        if (dropPriority == 1)
        {
            List<int> leftTris = scratch.LeftTris;
            List<int> rightTris = scratch.RightTris;
            leftTris.Clear();
            rightTris.Clear();
            for (int i = 0; i < dropTris.Count; i++)
            {
                int vt = dropTris[i];
                (int a, int b, int c) = tris2D[vt];
                double minS = Math.Min(coords2D[a].S, Math.Min(coords2D[b].S, coords2D[c].S));
                double maxS = Math.Max(coords2D[a].S, Math.Max(coords2D[b].S, coords2D[c].S));
                if (maxS <= cutS + snapEpsS && minS < cutS - snapEpsS) leftTris.Add(vt);
                else if (minS >= cutS - snapEpsS && maxS > cutS + snapEpsS) rightTris.Add(vt);
                else return false;
            }

            if (leftTris.Count < 2 || rightTris.Count < 2)
            {
                return false;
            }

            if (!TryClipOneSidedBoundaryTriangles(drop, leftTris, cutS, snapEpsS, lineIsZ: false, coords2D, tris2D, scratch, replacements, out int l0, out int l1) ||
                !TryClipOneSidedBoundaryTriangles(drop, rightTris, cutS, snapEpsS, lineIsZ: false, coords2D, tris2D, scratch, replacements, out int r0, out int r1) ||
                l0 != r1 ||
                l1 != r0)
            {
                return false;
            }
        }
        else if (dropPriority == 2 || dropPriority == 4)
        {
            if (dropTris.Count < 2)
            {
                return false;
            }

            bool lineIsZ = dropPriority == 2;
            double fixedCoord = lineIsZ ? coords2D[drop].Z : coords2D[drop].S;
            bool onOuter = lineIsZ ? (fixedCoord == axialStart || fixedCoord == axialEnd) : (fixedCoord == sMin || fixedCoord == sMax);
            if (!onOuter ||
                !TryClipOneSidedBoundaryTriangles(drop, dropTris, fixedCoord, 0.0, lineIsZ, coords2D, tris2D, scratch, replacements, out _, out _))
            {
                return false;
            }
        }
        else
        {
            if (dropTris.Count < 3)
            {
                return false;
            }

            if (!TryExtractDirectedLink(drop, dropTris, tris2D, isClosed: true, scratch, scratch.Ring) ||
                !TryEarClipSimplePolygon(scratch.Ring, coords2D, scratch.Poly, replacements))
            {
                return false;
            }
        }

        CommitEarClipReplacements(dropTris, replacements, activeTri, tris2D, queued, vertTris, vertTris[drop]);
        return true;
    }

    private static bool TryClipOneSidedBoundaryTriangles(
        int drop,
        IReadOnlyList<int> subsetTris,
        double fixedLineCoord,
        double lineTol,
        bool lineIsZ,
        List<(double S, double Z)> coords2D,
        List<(int A, int B, int C)> tris2D,
        EarClipScratch scratch,
        List<(int A, int B, int C)> replacements,
        out int endpoint0,
        out int endpoint1)
    {
        endpoint0 = -1;
        endpoint1 = -1;
        List<int> ring = scratch.Ring;
        if (!TryExtractDirectedLink(drop, subsetTris, tris2D, isClosed: false, scratch, ring))
        {
            return false;
        }

        endpoint0 = ring[0];
        endpoint1 = ring[^1];
        double line0 = lineIsZ ? coords2D[endpoint0].Z : coords2D[endpoint0].S;
        double line1 = lineIsZ ? coords2D[endpoint1].Z : coords2D[endpoint1].S;
        double ortho0 = lineIsZ ? coords2D[endpoint0].S : coords2D[endpoint0].Z;
        double ortho1 = lineIsZ ? coords2D[endpoint1].S : coords2D[endpoint1].Z;
        double orthoDrop = lineIsZ ? coords2D[drop].S : coords2D[drop].Z;

        if (Math.Abs(line0 - fixedLineCoord) > lineTol ||
            Math.Abs(line1 - fixedLineCoord) > lineTol ||
            (orthoDrop - ortho0) * (ortho1 - orthoDrop) <= 0.0)
        {
            return false;
        }

        for (int i = 1; i + 1 < ring.Count; i++)
        {
            double midLine = lineIsZ ? coords2D[ring[i]].Z : coords2D[ring[i]].S;
            if (Math.Abs(midLine - fixedLineCoord) <= lineTol)
            {
                return false;
            }
        }

        return TryEarClipSimplePolygon(ring, coords2D, scratch.Poly, replacements);
    }

    internal static bool HasActiveTriangle(int v, List<bool> activeTri, List<int>[] vertTris)
    {
        List<int> list = vertTris[v];
        for (int i = 0; i < list.Count; i++)
        {
            if (activeTri[list[i]]) return true;
        }

        return false;
    }

    private static void CollectActiveIncidentTriangles(
        int drop,
        List<(int A, int B, int C)> tris2D,
        List<bool> activeTri,
        List<int>[] vertTris,
        List<int> dropTris)
    {
        dropTris.Clear();
        List<int> vList = vertTris[drop];
        for (int i = 0; i < vList.Count; i++)
        {
            int vt = vList[i];
            if (!activeTri[vt] || dropTris.Contains(vt)) continue;
            (int a, int b, int c) = tris2D[vt];
            if (a == drop || b == drop || c == drop)
            {
                dropTris.Add(vt);
            }
        }
    }

    private static void CommitEarClipReplacements(
        List<int> dropTris,
        List<(int A, int B, int C)> replacements,
        List<bool> activeTri,
        List<(int A, int B, int C)> tris2D,
        List<bool> queued,
        List<int>[] vertTris,
        List<int> dropVertTris)
    {
        for (int i = 0; i < dropTris.Count; i++)
        {
            activeTri[dropTris[i]] = false;
        }

        for (int i = 0; i < replacements.Count; i++)
        {
            (int na, int nb, int nc) = replacements[i];
            int newTriIdx = tris2D.Count;
            tris2D.Add((na, nb, nc));
            activeTri.Add(true);
            queued.Add(false);
            vertTris[na].Add(newTriIdx);
            vertTris[nb].Add(newTriIdx);
            vertTris[nc].Add(newTriIdx);
        }

        dropVertTris.Clear();
    }

    private static bool TryExtractDirectedLink(
        int drop,
        IReadOnlyList<int> subsetTris,
        List<(int A, int B, int C)> tris2D,
        bool isClosed,
        EarClipScratch scratch,
        List<int> ring)
    {
        ring.Clear();
        Dictionary<int, int> nextInRing = scratch.NextInRing;
        HashSet<int> hasIncoming = scratch.HasIncoming;
        nextInRing.Clear();
        hasIncoming.Clear();
        int firstPrev = -1;

        for (int i = 0; i < subsetTris.Count; i++)
        {
            (int a, int b, int c) = tris2D[subsetTris[i]];
            int prevVert;
            int nextVert;
            if (a == drop)
            {
                prevVert = b;
                nextVert = c;
            }
            else if (b == drop)
            {
                prevVert = c;
                nextVert = a;
            }
            else
            {
                prevVert = a;
                nextVert = b;
            }

            if (!nextInRing.TryAdd(prevVert, nextVert) || !hasIncoming.Add(nextVert))
            {
                return false;
            }

            if (firstPrev < 0) firstPrev = prevVert;
        }

        if (firstPrev < 0)
        {
            return false;
        }

        int start = -1;
        if (isClosed)
        {
            start = firstPrev;
        }
        else
        {
            foreach (int cand in nextInRing.Keys)
            {
                if (!hasIncoming.Contains(cand))
                {
                    if (start >= 0) return false;
                    start = cand;
                }
            }

            if (start < 0) return false;
        }

        int cur = start;
        for (int step = 0; step < subsetTris.Count; step++)
        {
            ring.Add(cur);
            if (!nextInRing.TryGetValue(cur, out cur))
            {
                return false;
            }
        }

        if (isClosed)
        {
            return cur == start && ring.Count == subsetTris.Count;
        }

        if (nextInRing.ContainsKey(cur))
        {
            return false;
        }

        ring.Add(cur);
        return ring.Count == subsetTris.Count + 1;
    }

    private static bool TryEarClipSimplePolygon(
        List<int> ring,
        List<(double S, double Z)> coords2D,
        List<int> poly,
        List<(int A, int B, int C)> output)
    {
        int countBefore = output.Count;
        poly.Clear();
        poly.AddRange(ring);
        while (poly.Count > 3)
        {
            int count = poly.Count;
            int bestIdx = -1;
            double bestScore = -1.0;

            for (int i = 0; i < count; i++)
            {
                int prev = poly[(i - 1 + count) % count];
                int curr = poly[i];
                int next = poly[(i + 1) % count];
                if (prev == curr || curr == next || prev == next) continue;

                double earCross = CylinderDemandMesh.Cross2D(coords2D[prev], coords2D[curr], coords2D[next]);
                if (!double.IsFinite(earCross) || earCross <= 0.0) continue;

                bool containsOtherVertex = false;
                for (int k = 0; k < count; k++)
                {
                    int q = poly[k];
                    if (q == prev || q == curr || q == next) continue;
                    if (PointInOrOnTriangle2D(coords2D[q], coords2D[prev], coords2D[curr], coords2D[next]))
                    {
                        containsOtherVertex = true;
                        break;
                    }
                }

                if (containsOtherVertex) continue;

                double ds1 = coords2D[curr].S - coords2D[prev].S;
                double dz1 = coords2D[curr].Z - coords2D[prev].Z;
                double ds2 = coords2D[next].S - coords2D[curr].S;
                double dz2 = coords2D[next].Z - coords2D[curr].Z;
                double ds3 = coords2D[prev].S - coords2D[next].S;
                double dz3 = coords2D[prev].Z - coords2D[next].Z;
                double maxEdgeSq = Math.Max((ds1 * ds1) + (dz1 * dz1), Math.Max((ds2 * ds2) + (dz2 * dz2), (ds3 * ds3) + (dz3 * dz3)));
                double score = maxEdgeSq > 0.0 ? earCross / maxEdgeSq : earCross;
                if (score > bestScore)
                {
                    bestScore = score;
                    bestIdx = i;
                }
            }

            if (bestIdx < 0)
            {
                return false;
            }

            int pv = poly[(bestIdx - 1 + count) % count];
            int cv = poly[bestIdx];
            int nv = poly[(bestIdx + 1) % count];
            output.Add((pv, cv, nv));
            poly.RemoveAt(bestIdx);
        }

        if (poly.Count == 3)
        {
            double finalCross = CylinderDemandMesh.Cross2D(coords2D[poly[0]], coords2D[poly[1]], coords2D[poly[2]]);
            if (!double.IsFinite(finalCross) || finalCross <= 0.0)
            {
                return false;
            }

            output.Add((poly[0], poly[1], poly[2]));
        }

        return (output.Count - countBefore) == ring.Count - 2;
    }

    private static bool PointInOrOnTriangle2D(
        (double S, double Z) q,
        (double S, double Z) a,
        (double S, double Z) b,
        (double S, double Z) c)
    {
        double minS = Math.Min(a.S, Math.Min(b.S, c.S));
        double maxS = Math.Max(a.S, Math.Max(b.S, c.S));
        double minZ = Math.Min(a.Z, Math.Min(b.Z, c.Z));
        double maxZ = Math.Max(a.Z, Math.Max(b.Z, c.Z));
        if (q.S < minS || q.S > maxS || q.Z < minZ || q.Z > maxZ)
        {
            return false;
        }

        return CylinderDemandMesh.Cross2D(a, b, q) >= 0.0 &&
               CylinderDemandMesh.Cross2D(b, c, q) >= 0.0 &&
               CylinderDemandMesh.Cross2D(c, a, q) >= 0.0;
    }



    internal sealed class EarClipScratch
    {
        public readonly List<int> DropTris = new(8);
        public readonly List<int> LeftTris = new(8);
        public readonly List<int> RightTris = new(8);
        public readonly List<int> TrisA = new(8);
        public readonly List<int> TrisB = new(8);
        public readonly List<(int A, int B, int C)> Replacements = new(16);
        public readonly List<int> Ring = new(16);
        public readonly List<int> Poly = new(16);
        public readonly Dictionary<int, int> NextInRing = new(16);
        public readonly HashSet<int> HasIncoming = new(16);
    }
}
