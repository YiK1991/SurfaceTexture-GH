using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>2D rim station injection and convex cut-polygon triangulation for cylinders.</summary>
internal static class CylinderRimStationInjector
{
    internal static bool TryInjectRimStations2D(
        double sMin,
        double sMax,
        double zMin,
        double zMax,
        double snapEpsS,
        double snapEpsZ,
        IReadOnlyList<double> sortedBottomRimS,
        IReadOnlyList<double> sortedTopRimS,
        List<(double S, double Z)> coords2D,
        List<(int A, int B, int C)> tris2D)
    {
        if (!double.IsFinite(sMin) || !double.IsFinite(sMax) || !(sMax > sMin) ||
            !double.IsFinite(zMin) || !double.IsFinite(zMax) || !(zMax > zMin) ||
            coords2D is null || tris2D is null || tris2D.Count == 0 ||
            sortedBottomRimS is null || sortedTopRimS is null)
        {
            return false;
        }

        double sTol = Math.Max(1e-9, snapEpsS * 0.5);
        double zTol = Math.Max(1e-9, snapEpsZ * 0.5);
        return InjectRimLine(sMin, sMax, zMin, sTol, zTol, sortedBottomRimS, coords2D, tris2D) &&
               InjectRimLine(sMin, sMax, zMax, sTol, zTol, sortedTopRimS, coords2D, tris2D);

        static bool InjectRimLine(
            double sMin,
            double sMax,
            double targetZ,
            double sTol,
            double zTol,
            IReadOnlyList<double> sortedStationsS,
            List<(double S, double Z)> coords2D,
            List<(int A, int B, int C)> tris2D)
        {
            if (sortedStationsS.Count == 0)
            {
                return true;
            }

            var edgeCounts = new Dictionary<(int Lo, int Hi), (int Count, int TriIdx)>(tris2D.Count);
            for (int ti = 0; ti < tris2D.Count; ti++)
            {
                (int ia, int ib, int ic) = tris2D[ti];
                AddRimEdge(ia, ib, ti);
                AddRimEdge(ib, ic, ti);
                AddRimEdge(ic, ia, ti);
            }

            void AddRimEdge(int u, int v, int ti)
            {
                if (Math.Abs(coords2D[u].Z - targetZ) > zTol ||
                    Math.Abs(coords2D[v].Z - targetZ) > zTol)
                {
                    return;
                }

                (int Lo, int Hi) key = u < v ? (u, v) : (v, u);
                edgeCounts[key] = edgeCounts.TryGetValue(key, out (int Count, int TriIdx) cur)
                    ? (cur.Count + 1, ti)
                    : (1, ti);
            }

            var toInsert = new List<double>();
            foreach (KeyValuePair<(int Lo, int Hi), (int Count, int TriIdx)> kvp in edgeCounts)
            {
                if (kvp.Value.Count != 1)
                {
                    continue;
                }

                int ti = kvp.Value.TriIdx;
                (int ia, int ib, int ic) = tris2D[ti];
                int lo = kvp.Key.Lo;
                int hi = kvp.Key.Hi;
                int opp;
                bool directedLoToHi;
                if (ia == lo && ib == hi) { opp = ic; directedLoToHi = true; }
                else if (ib == lo && ic == hi) { opp = ia; directedLoToHi = true; }
                else if (ic == lo && ia == hi) { opp = ib; directedLoToHi = true; }
                else if (ia == hi && ib == lo) { opp = ic; directedLoToHi = false; }
                else if (ib == hi && ic == lo) { opp = ia; directedLoToHi = false; }
                else if (ic == hi && ia == lo) { opp = ib; directedLoToHi = false; }
                else
                {
                    return false;
                }

                double sLo = coords2D[lo].S;
                double sHi = coords2D[hi].S;
                int vLeft = sLo <= sHi ? lo : hi;
                int vRight = sLo <= sHi ? hi : lo;
                double sLeft = Math.Min(sLo, sHi);
                double sRight = Math.Max(sLo, sHi);
                bool leftToRightInTri = (sLo <= sHi) ? directedLoToHi : !directedLoToHi;

                toInsert.Clear();
                for (int i = 0; i < sortedStationsS.Count; i++)
                {
                    double sv = sortedStationsS[i];
                    if (sv >= sRight - sTol)
                    {
                        break;
                    }

                    if (sv > sLeft + sTol &&
                        (toInsert.Count == 0 || sv - toInsert[^1] > sTol))
                    {
                        toInsert.Add(sv);
                    }
                }

                if (toInsert.Count == 0)
                {
                    continue;
                }

                var midVerts = new int[toInsert.Count];
                for (int i = 0; i < toInsert.Count; i++)
                {
                    int newIdx = coords2D.Count;
                    coords2D.Add((toInsert[i], targetZ));
                    midVerts[i] = newIdx;
                }

                int startV = leftToRightInTri ? vLeft : vRight;
                int endV = leftToRightInTri ? vRight : vLeft;
                int prev = startV;
                for (int i = 0; i < midVerts.Length; i++)
                {
                    int mv = midVerts[leftToRightInTri ? i : (midVerts.Length - 1 - i)];
                    if (i == 0)
                    {
                        tris2D[ti] = (prev, mv, opp);
                    }
                    else
                    {
                        tris2D.Add((prev, mv, opp));
                    }

                    prev = mv;
                }

                tris2D.Add((prev, endV, opp));
            }

            return true;
        }
    }


    internal static int FindMatchingCutIndex(
        double s,
        double[] cuts,
        double sMin,
        double sSpan,
        int sliceCount,
        double snapEpsS)
    {
        int k = (int)Math.Clamp(Math.Round(((s - sMin) / sSpan) * sliceCount), 0, sliceCount);
        return Math.Abs(s - cuts[k]) <= snapEpsS ? k : -1;
    }

    internal static int FindMatchingCutEdge(
        double s0,
        double s1,
        double[] cuts,
        double sMin,
        double sSpan,
        int sliceCount,
        double snapEpsS)
    {
        int k0 = FindMatchingCutIndex(s0, cuts, sMin, sSpan, sliceCount, snapEpsS);
        if (k0 < 0) return -1;
        return Math.Abs(s1 - cuts[k0]) <= snapEpsS ? k0 : -1;
    }

    internal static double[] ClusterSeamZs(
        List<double> rawZs,
        double axialStart,
        double axialEnd,
        double tol)
    {
        rawZs.Sort();
        var clustered = new List<double>(rawZs.Count);
        for (int i = 0; i < rawZs.Count; i++)
        {
            double z = Math.Clamp(rawZs[i], axialStart, axialEnd);
            if (Math.Abs(z - axialStart) <= tol) z = axialStart;
            else if (Math.Abs(z - axialEnd) <= tol) z = axialEnd;

            if (clustered.Count == 0 || Math.Abs(z - clustered[^1]) > tol)
            {
                clustered.Add(z);
            }
            else if (z == axialEnd)
            {
                clustered[^1] = axialEnd;
            }
        }

        if (clustered[0] != axialStart) clustered.Insert(0, axialStart);
        if (clustered[^1] != axialEnd) clustered.Add(axialEnd);
        return clustered.ToArray();
    }

    internal static double NearestSortedValue(double[] sorted, double value)
    {
        int lo = 0;
        int hi = sorted.Length - 1;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (sorted[mid] < value) lo = mid + 1;
            else hi = mid;
        }

        double best = sorted[lo];
        if (lo > 0 && Math.Abs(sorted[lo - 1] - value) < Math.Abs(best - value))
        {
            best = sorted[lo - 1];
        }

        return best;
    }

    internal static void CollectInteriorStations(
        List<(double Z, int Idx)> sorted,
        double zFrom,
        double zTo,
        double tol,
        List<int> output)
    {
        bool forward = zTo > zFrom;
        double minZ = (forward ? zFrom : zTo) + tol;
        double maxZ = (forward ? zTo : zFrom) - tol;
        if (maxZ <= minZ) return;

        int lo = 0;
        int hi = sorted.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (sorted[mid].Z < minZ) lo = mid + 1;
            else hi = mid;
        }

        int start = lo;
        hi = sorted.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (sorted[mid].Z <= maxZ) lo = mid + 1;
            else hi = mid;
        }

        int end = lo - 1;
        if (end < start) return;

        if (forward)
        {
            for (int i = start; i <= end; i++) output.Add(sorted[i].Idx);
        }
        else
        {
            for (int i = end; i >= start; i--) output.Add(sorted[i].Idx);
        }
    }

    internal static void RemoveSpikeDuplicates(List<int> poly)
    {
        bool removed = true;
        while (removed && poly.Count >= 3)
        {
            removed = false;
            int m = poly.Count;
            for (int i = 0; i < m; i++)
            {
                int prev = poly[(i - 1 + m) % m];
                int next = poly[(i + 1) % m];
                if (prev == next)
                {
                    int removeHi = Math.Max(i, (i + 1) % m);
                    int removeLo = Math.Min(i, (i + 1) % m);
                    poly.RemoveAt(removeHi);
                    if (removeLo != removeHi && poly.Count > removeLo)
                    {
                        poly.RemoveAt(removeLo);
                    }

                    removed = true;
                    break;
                }
            }
        }
    }

    internal static void TriangulateConvexCCW(
        List<int> poly,
        List<(double S, double Z)> coords,
        List<(int A, int B, int C)> output)
    {
        int m = poly.Count;
        if (m == 3)
        {
            int a = poly[0];
            int b = poly[1];
            int c = poly[2];
            if (a != b && b != c && a != c)
            {
                double cross = CylinderDemandMesh.Cross2D(coords[a], coords[b], coords[c]);
                if (double.IsFinite(cross) && cross > 0.0)
                {
                    output.Add((a, b, c));
                }
            }

            return;
        }

        double twiceArea = 0.0;
        (double s0, double z0) = coords[poly[0]];
        for (int k = 1; k + 1 < m; k++)
        {
            (double s1, double z1) = coords[poly[k]];
            (double s2, double z2) = coords[poly[k + 1]];
            twiceArea += ((s1 - s0) * (z2 - z0)) - ((z1 - z0) * (s2 - s0));
        }

        if (!double.IsFinite(twiceArea) || twiceArea <= 0.0)
        {
            return;
        }

        // Prefer a fan pivot with strictly positive triangle areas across all wedges.
        for (int pivot = 0; pivot < m; pivot++)
        {
            int ia = poly[pivot];
            bool allPositive = true;
            for (int k = 1; k + 1 < m; k++)
            {
                int ib = poly[(pivot + k) % m];
                int ic = poly[(pivot + k + 1) % m];
                if (ia == ib || ib == ic || ia == ic ||
                    !double.IsFinite(CylinderDemandMesh.Cross2D(coords[ia], coords[ib], coords[ic])) ||
                    CylinderDemandMesh.Cross2D(coords[ia], coords[ib], coords[ic]) <= 0.0)
                {
                    allPositive = false;
                    break;
                }
            }

            if (allPositive)
            {
                for (int k = 1; k + 1 < m; k++)
                {
                    output.Add((ia, poly[(pivot + k) % m], poly[(pivot + k + 1) % m]));
                }

                return;
            }
        }

        // Fall back to max-area strictly positive ear clipping for collinear multi-vertex edges.
        while (poly.Count > 3)
        {
            int count = poly.Count;
            int bestIdx = -1;
            double bestCross = 0.0;
            for (int i = 0; i < count; i++)
            {
                int p = poly[(i - 1 + count) % count];
                int c = poly[i];
                int n = poly[(i + 1) % count];
                if (p == c || c == n || p == n) continue;

                double earCross = CylinderDemandMesh.Cross2D(coords[p], coords[c], coords[n]);
                if (double.IsFinite(earCross) && earCross > bestCross)
                {
                    bestCross = earCross;
                    bestIdx = i;
                }
            }

            if (bestIdx < 0) break;

            int pv = poly[(bestIdx - 1 + count) % count];
            int cv = poly[bestIdx];
            int nv = poly[(bestIdx + 1) % count];
            output.Add((pv, cv, nv));
            poly.RemoveAt(bestIdx);
        }

        if (poly.Count == 3)
        {
            int a = poly[0];
            int b = poly[1];
            int c = poly[2];
            if (a != b && b != c && a != c && CylinderDemandMesh.Cross2D(coords[a], coords[b], coords[c]) > 0.0)
            {
                output.Add((a, b, c));
            }
        }
    }
}
