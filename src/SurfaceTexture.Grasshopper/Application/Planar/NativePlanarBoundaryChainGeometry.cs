using System;
using System.Collections.Generic;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Ordered station lookup and zero-span shared chain collapse geometry helpers.</summary>
internal static class NativePlanarBoundaryChainGeometry
{
    internal static int LowerBound(double[] sorted, double target)
    {
        int lo = 0;
        int hi = sorted.Length;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (sorted[mid] < target)
            {
                lo = mid + 1;
            }
            else
            {
                hi = mid;
            }
        }

        return lo;
    }

    internal static bool AllIncidentTrianglesPositive2D(
        List<(double X, double Y)> verts,
        List<(int A, int B, int C)> tris,
        List<int>? incidentTris,
        int targetV,
        double newX,
        double newY)
    {
        if (incidentTris is null)
        {
            return true;
        }

        for (int ii = 0; ii < incidentTris.Count; ii++)
        {
            (int a, int b, int c) = tris[incidentTris[ii]];
            (double ax, double ay) = a == targetV ? (newX, newY) : verts[a];
            (double bx, double by) = b == targetV ? (newX, newY) : verts[b];
            (double cx, double cy) = c == targetV ? (newX, newY) : verts[c];
            double cross = ((bx - ax) * (cy - ay)) - ((by - ay) * (cx - ax));
            if (!double.IsFinite(cross) || !(cross > 1e-16))
            {
                return false;
            }
        }

        return true;
    }

    internal static int FindOrderedStationIndex(double[] sorted, double s, double tol)
    {
        if (sorted is null || sorted.Length == 0 || !double.IsFinite(s) || !double.IsFinite(tol) || tol < 0.0)
        {
            return -1;
        }

        int idx = Array.BinarySearch(sorted, s);
        if (idx >= 0)
        {
            return idx;
        }

        int ins = ~idx;
        int best = -1;
        double bestDiff = double.PositiveInfinity;
        if (ins - 1 >= 0)
        {
            double dLeft = Math.Abs(sorted[ins - 1] - s);
            if (dLeft <= tol)
            {
                bestDiff = dLeft;
                best = ins - 1;
            }
        }

        if (ins < sorted.Length)
        {
            double dRight = Math.Abs(sorted[ins] - s);
            if (dRight <= tol && dRight < bestDiff)
            {
                best = ins;
            }
        }

        return best;
    }

    internal static void BuildPatchBoundaryLookups(
        Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> segs, List<(int A, int B, int C)> pTris, bool includePhase1IncidentLookups,
        out Dictionary<(int Lo, int Hi), int> bMap, out Dictionary<int, List<(int Lo, int Hi)>> byChain,
        out Dictionary<(int ChainId, int Vert), List<(int Lo, int Hi)>> byChainVert, out Dictionary<int, List<int>> incidentByVert)
    {
        bMap = new Dictionary<(int Lo, int Hi), int>(segs.Count);
        byChain = new Dictionary<int, List<(int Lo, int Hi)>>();
        byChainVert = new Dictionary<(int ChainId, int Vert), List<(int Lo, int Hi)>>(includePhase1IncidentLookups ? segs.Count * 2 : 0);
        incidentByVert = new Dictionary<int, List<int>>(includePhase1IncidentLookups ? segs.Count * 2 : 0);

        foreach (KeyValuePair<(int Lo, int Hi), CanonicalClipEdgeSeg> kvp in segs)
        {
            (int Lo, int Hi) key = kvp.Key;
            int eid = kvp.Value.EdgeIndex;
            if (!byChain.TryGetValue(eid, out List<(int Lo, int Hi)>? chainList))
                byChain[eid] = chainList = new List<(int Lo, int Hi)>(8);
            chainList.Add(key);
            if (!includePhase1IncidentLookups) continue;

            AddChainVertKey(byChainVert, eid, key.Lo, key);
            AddChainVertKey(byChainVert, eid, key.Hi, key);
            incidentByVert.TryAdd(key.Lo, new List<int>(4));
            incidentByVert.TryAdd(key.Hi, new List<int>(4));
        }

        for (int ti = 0; ti < pTris.Count; ti++)
        {
            (int a, int b, int c) = pTris[ti];
            if (includePhase1IncidentLookups)
            {
                if (incidentByVert.TryGetValue(a, out List<int>? incA)) incA.Add(ti);
                if (incidentByVert.TryGetValue(b, out List<int>? incB)) incB.Add(ti);
                if (incidentByVert.TryGetValue(c, out List<int>? incC)) incC.Add(ti);
            }

            MarkBoundaryEdge(segs, bMap, a, b, ti);
            MarkBoundaryEdge(segs, bMap, b, c, ti);
            MarkBoundaryEdge(segs, bMap, c, a, ti);
        }

        static void AddChainVertKey(Dictionary<(int ChainId, int Vert), List<(int Lo, int Hi)>> map, int chainId, int vert, (int Lo, int Hi) key)
        {
            if (!map.TryGetValue((chainId, vert), out List<(int Lo, int Hi)>? list))
                map[(chainId, vert)] = list = new List<(int Lo, int Hi)>(2);
            list.Add(key);
        }

        static void MarkBoundaryEdge(Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> segMap, Dictionary<(int Lo, int Hi), int> edgeTriMap, int u, int v, int ti)
        {
            (int Lo, int Hi) key = u < v ? (u, v) : (v, u);
            if (segMap.ContainsKey(key)) edgeTriMap[key] = ti;
        }
    }

    internal static bool TryCollapseZeroSpanSharedChainSegments(
        IReadOnlyList<FrozenMultiPlanarEdgeChain> edgeChains, double[]?[] orderedInteriorStationsByChain,
        List<(double X, double Y)> pVerts, List<(int A, int B, int C)> pTris, List<int> pTags,
        List<(int EdgeIndex, double S)?> pStations, Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> pSegs, out bool collapsedAny)
    {
        collapsedAny = false;
        const double StationTol = 1e-11;

        static double ResolveS(List<(int EdgeIndex, double S)?> stations, List<int> tags, int v, int eid, double segS) =>
            tags[v] >= 0 ? segS : (stations[v] is { } st && st.EdgeIndex == eid ? st.S : segS);

        bool TryFindZeroSpan(out (int Lo, int Hi) foundKey, out int foundEid, out double sLo, out double sHi, out double[]? chainStations, out int sharedIdx)
        {
            foreach (KeyValuePair<(int Lo, int Hi), CanonicalClipEdgeSeg> kvp in pSegs)
            {
                foundKey = kvp.Key;
                foundEid = kvp.Value.EdgeIndex;
                if (edgeChains[foundEid].PatchB < 0) continue;

                chainStations = orderedInteriorStationsByChain[foundEid];
                sLo = ResolveS(pStations, pTags, foundKey.Lo, foundEid, kvp.Value.SLo);
                sHi = ResolveS(pStations, pTags, foundKey.Hi, foundEid, kvp.Value.SHi);
                sharedIdx = -1;

                if (pTags[foundKey.Lo] >= 0 || pTags[foundKey.Hi] >= 0)
                {
                    if (Math.Abs(sLo - sHi) <= StationTol) return true;
                    continue;
                }

                if (chainStations is { Length: > 0 })
                {
                    int iLo = FindOrderedStationIndex(chainStations, sLo, StationTol);
                    int iHi = FindOrderedStationIndex(chainStations, sHi, StationTol);
                    if (iLo >= 0 && iLo == iHi) { sharedIdx = iLo; return true; }
                }

                if (Math.Abs(sLo - sHi) <= StationTol) return true;
            }

            foundKey = default; foundEid = -1; sLo = 0.0; sHi = 0.0; chainStations = null; sharedIdx = -1;
            return false;
        }

        if (!TryFindZeroSpan(out (int Lo, int Hi) foundKey, out int foundEid, out double foundSLo, out double foundSHi, out double[]? foundStations, out int foundSharedIdx))
            return true;

        var vertTris = new List<int>[pVerts.Count];
        void AddTri(int v, int ti) => (vertTris[v] ??= new List<int>(6)).Add(ti);
        for (int ti = 0; ti < pTris.Count; ti++) { AddTri(pTris[ti].A, ti); AddTri(pTris[ti].B, ti); AddTri(pTris[ti].C, ti); }

        bool CanCollapseDrop(int keep, int drop)
        {
            List<int>? inc = vertTris[drop];
            if (inc is null) return true;
            (double kx, double ky) = pVerts[keep];
            for (int i = 0; i < inc.Count; i++)
            {
                (int a, int b, int c) = pTris[inc[i]];
                if (a < 0 || a == keep || b == keep || c == keep) continue;
                (double ax0, double ay0) = pVerts[a]; (double bx0, double by0) = pVerts[b]; (double cx0, double cy0) = pVerts[c];
                double origCross = ((bx0 - ax0) * (cy0 - ay0)) - ((by0 - ay0) * (cx0 - ax0));
                (double ax, double ay) = a == drop ? (kx, ky) : (ax0, ay0);
                (double bx, double by) = b == drop ? (kx, ky) : (bx0, by0);
                (double cx, double cy) = c == drop ? (kx, ky) : (cx0, cy0);
                double newCross = ((bx - ax) * (cy - ay)) - ((by - ay) * (cx - ax));
                if (!double.IsFinite(newCross) || Math.Abs(newCross) <= Math.Min(1e-16, 0.5 * Math.Abs(origCross)) ||
                    (origCross > 0.0 ? !(newCross > 0.0) : !(newCross < 0.0)))
                    return false;
            }
            return true;
        }

        var touchedSegs = new List<KeyValuePair<(int Lo, int Hi), CanonicalClipEdgeSeg>>(2);
        do
        {
            int lo = foundKey.Lo, hi = foundKey.Hi;
            if (pTags[lo] >= 0 && pTags[hi] >= 0) return false;

            int keep, drop;
            double sKeep;
            if (pTags[lo] >= 0) { keep = lo; drop = hi; sKeep = foundSLo; if (!CanCollapseDrop(keep, drop)) return false; }
            else if (pTags[hi] >= 0) { keep = hi; drop = lo; sKeep = foundSHi; if (!CanCollapseDrop(keep, drop)) return false; }
            else
            {
                bool canLo = CanCollapseDrop(lo, hi), canHi = CanCollapseDrop(hi, lo);
                if (!canLo && !canHi) return false;
                bool pickHi = canHi && (!canLo || (foundSharedIdx >= 0 && foundStations is not null &&
                    Math.Abs(foundSHi - foundStations[foundSharedIdx]) < Math.Abs(foundSLo - foundStations[foundSharedIdx])));
                keep = pickHi ? hi : lo; drop = pickHi ? lo : hi; sKeep = pickHi ? foundSHi : foundSLo;
            }

            pSegs.Remove(foundKey);
            touchedSegs.Clear();
            foreach (KeyValuePair<(int Lo, int Hi), CanonicalClipEdgeSeg> kvp in pSegs)
                if (kvp.Key.Lo == drop || kvp.Key.Hi == drop) touchedSegs.Add(kvp);

            for (int i = 0; i < touchedSegs.Count; i++)
            {
                KeyValuePair<(int Lo, int Hi), CanonicalClipEdgeSeg> kvp = touchedSegs[i];
                int other = kvp.Key.Lo == drop ? kvp.Key.Hi : kvp.Key.Lo;
                if (other == keep || (kvp.Value.EdgeIndex != foundEid && pTags[keep] < 0)) return false;
                double sOther = kvp.Key.Lo == other ? kvp.Value.SLo : kvp.Value.SHi;
                double sKeepOnSeg = kvp.Value.EdgeIndex == foundEid ? sKeep : ((kvp.Key.Lo == drop ? kvp.Value.SLo : kvp.Value.SHi) < 0.5 ? 0.0 : 1.0);
                pSegs.Remove(kvp.Key);
                (int Lo, int Hi) nk = keep < other ? (keep, other) : (other, keep);
                if (pSegs.ContainsKey(nk)) return false;
                pSegs[nk] = CanonicalClipEdgeSeg.Create(kvp.Value.EdgeIndex, keep, sKeepOnSeg, other, sOther);
            }

            if (vertTris[drop] is { } incDrop)
            {
                for (int i = 0; i < incDrop.Count; i++)
                {
                    int ti = incDrop[i];
                    (int a, int b, int c) = pTris[ti];
                    if (a < 0) continue;
                    if (a == keep || b == keep || c == keep) pTris[ti] = (-1, -1, -1);
                    else { pTris[ti] = (a == drop ? keep : a, b == drop ? keep : b, c == drop ? keep : c); AddTri(keep, ti); }
                }
                vertTris[drop] = null!;
            }

            pStations[drop] = null;
            collapsedAny = true;
        }
        while (TryFindZeroSpan(out foundKey, out foundEid, out foundSLo, out foundSHi, out foundStations, out foundSharedIdx));

        int write = 0;
        for (int i = 0; i < pTris.Count; i++) if (pTris[i].A >= 0) pTris[write++] = pTris[i];
        if (write < pTris.Count) pTris.RemoveRange(write, pTris.Count - write);
        return true;
    }

}
