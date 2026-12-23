using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Indexed triangle-to-rectangle clipping with welded boundary maps and fan pivots.</summary>
internal static class DemandIndexedTriangleClipper
{
    internal static void ClipIndexedTrianglesToRect(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        bool coordsArePhysical,
        List<(double A, double B)> workingCoords,
        IReadOnlyList<DemandMeshVertex>? sourceOriginalVertices,
        IReadOnlyList<DemandMeshTriangle> sourceTriangles,
        double aMin,
        double aMax,
        double bMin,
        double bMax,
        out List<DemandMeshVertex> vertices,
        out List<DemandMeshTriangle> triangles,
        ref int evalCount,
        List<DemandMeshVertex>? appendToVertices = null,
        List<DemandMeshTriangle>? appendToTriangles = null,
        IReadOnlyList<int>? seedOutVertexIndices = null)
    {
        double spanA = aMax - aMin;
        double spanB = bMax - bMin;
        double snapEpsA = Math.Min(1e-5 * spanA, 1e-11 * Math.Max(1.0, spanA));
        double snapEpsB = Math.Min(1e-5 * spanB, 1e-11 * Math.Max(1.0, spanB));
        double domainArea = spanA * spanB;
        double minTwiceArea = 1e-16 * Math.Max(1e-12, domainArea);

        double SnapA(double a) =>
            Math.Abs(a - aMin) <= snapEpsA ? aMin :
            Math.Abs(a - aMax) <= snapEpsA ? aMax : a;

        double SnapB(double b) =>
            Math.Abs(b - bMin) <= snapEpsB ? bMin :
            Math.Abs(b - bMax) <= snapEpsB ? bMax : b;

        int origCount = workingCoords.Count;
        var movedOrig = new bool[origCount];
        for (int i = 0; i < origCount; i++)
        {
            (double a, double b) = workingCoords[i];
            double sa = SnapA(a);
            double sb = SnapB(b);
            if (sa != a || sb != b)
            {
                workingCoords[i] = (sa, sb);
                movedOrig[i] = true;
            }
        }

        var edgeSplits = new Dictionary<(int Lo, int Hi, int ClipPlane), int>();

        int GetOrCreateEdgeSplit(
            int prevIdx,
            int currIdx,
            int clipPlane,
            bool isAxisA,
            double bound,
            double snapEps)
        {
            double prevCoord = isAxisA ? workingCoords[prevIdx].A : workingCoords[prevIdx].B;
            double currCoord = isAxisA ? workingCoords[currIdx].A : workingCoords[currIdx].B;
            if (Math.Abs(prevCoord - bound) <= snapEps)
            {
                return prevIdx;
            }

            if (Math.Abs(currCoord - bound) <= snapEps)
            {
                return currIdx;
            }

            int lo = prevIdx < currIdx ? prevIdx : currIdx;
            int hi = prevIdx < currIdx ? currIdx : prevIdx;
            var key = (lo, hi, clipPlane);
            if (edgeSplits.TryGetValue(key, out int existingIdx))
            {
                return existingIdx;
            }

            (double aLo, double bLo) = workingCoords[lo];
            (double aHi, double bHi) = workingCoords[hi];
            double cLo = isAxisA ? aLo : bLo;
            double cHi = isAxisA ? aHi : bHi;
            double denom = cHi - cLo;
            double alpha = Math.Abs(denom) > 0.0 ? Math.Clamp((bound - cLo) / denom, 0.0, 1.0) : 0.0;

            double splitA = isAxisA ? bound : SnapA(aLo + (alpha * (aHi - aLo)));
            double splitB = isAxisA ? SnapB(bLo + (alpha * (bHi - bLo))) : bound;
            int newIdx = workingCoords.Count;
            workingCoords.Add((splitA, splitB));
            edgeSplits.Add(key, newIdx);
            return newIdx;
        }

        void ClipPolygonHalfPlane(
            List<int> poly,
            List<int> scratch,
            int clipPlane,
            bool isAxisA,
            bool isMinSide,
            double bound,
            double snapEps)
        {
            if (poly.Count == 0)
            {
                return;
            }

            scratch.Clear();
            void AppendUnique(int vertexIndex)
            {
                if (scratch.Count == 0 || scratch[^1] != vertexIndex)
                {
                    scratch.Add(vertexIndex);
                }
            }

            int prevIdx = poly[^1];
            double prevCoord = isAxisA ? workingCoords[prevIdx].A : workingCoords[prevIdx].B;
            bool prevInside = isMinSide ? prevCoord >= bound : prevCoord <= bound;

            for (int i = 0; i < poly.Count; i++)
            {
                int currIdx = poly[i];
                double currCoord = isAxisA ? workingCoords[currIdx].A : workingCoords[currIdx].B;
                bool currInside = isMinSide ? currCoord >= bound : currCoord <= bound;

                if (currInside != prevInside)
                {
                    AppendUnique(GetOrCreateEdgeSplit(prevIdx, currIdx, clipPlane, isAxisA, bound, snapEps));
                }

                if (currInside)
                {
                    AppendUnique(currIdx);
                }

                prevIdx = currIdx;
                prevInside = currInside;
            }

            if (scratch.Count > 1 && scratch[^1] == scratch[0])
            {
                scratch.RemoveAt(scratch.Count - 1);
            }

            poly.Clear();
            poly.AddRange(scratch);
        }

        var poly = new List<int>(8);
        var scratch = new List<int>(8);
        var rawTriangles = new List<(int A, int B, int C)>(sourceTriangles.Count);

        for (int t = 0; t < sourceTriangles.Count; t++)
        {
            DemandMeshTriangle tri = sourceTriangles[t];
            poly.Clear();
            poly.Add(tri.A);
            poly.Add(tri.B);
            poly.Add(tri.C);

            ClipPolygonHalfPlane(poly, scratch, clipPlane: 0, isAxisA: true, isMinSide: true, aMin, snapEpsA);
            ClipPolygonHalfPlane(poly, scratch, clipPlane: 1, isAxisA: true, isMinSide: false, aMax, snapEpsA);
            ClipPolygonHalfPlane(poly, scratch, clipPlane: 2, isAxisA: false, isMinSide: true, bMin, snapEpsB);
            ClipPolygonHalfPlane(poly, scratch, clipPlane: 3, isAxisA: false, isMinSide: false, bMax, snapEpsB);

            if (poly.Count < 3)
            {
                continue;
            }

            int pivot = FindNonDegenerateFanPivot(poly, workingCoords, minTwiceArea);
            int m = poly.Count;
            int ia = poly[pivot];
            (double a0, double b0) = workingCoords[ia];
            for (int k = 1; k + 1 < m; k++)
            {
                int ib = poly[(pivot + k) % m];
                int ic = poly[(pivot + k + 1) % m];
                if (ia == ib || ib == ic || ia == ic)
                {
                    continue;
                }

                (double a1, double b1) = workingCoords[ib];
                (double a2, double b2) = workingCoords[ic];
                double cross = ((a1 - a0) * (b2 - b0)) - ((b1 - b0) * (a2 - a0));
                if (cross > 0.0)
                {
                    rawTriangles.Add((ia, ib, ic));
                }
            }
        }

        double sliverTwiceArea = Math.Min(coordsArePhysical ? 2e-12 : 2e-13, 1e-8 * domainArea);
        int[] weldMap = BuildClipBoundaryWeldMap(
            workingCoords, rawTriangles, aMin, aMax, bMin, bMax, spanA, spanB, sliverTwiceArea, minTwiceArea, seedOutVertexIndices);

        double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        var compactMap = new int[workingCoords.Count];
        Array.Fill(compactMap, -1);
        var outVerts = appendToVertices ?? new List<DemandMeshVertex>(Math.Min(workingCoords.Count, (rawTriangles.Count / 2) + 4));
        int localEvalCount = evalCount;

        int RemapVertex(int rawIdx)
        {
            int idx = weldMap[rawIdx];
            if (seedOutVertexIndices is not null && idx < seedOutVertexIndices.Count)
            {
                int seeded = seedOutVertexIndices[idx];
                if (seeded >= 0)
                {
                    return seeded;
                }
            }

            int mapped = compactMap[idx];
            if (mapped >= 0)
            {
                return mapped;
            }

            (double rawA, double rawB) = workingCoords[idx];
            double ca = Math.Clamp(rawA, aMin, aMax);
            double cb = Math.Clamp(rawB, bMin, bMax);

            double px, py, pu, pv, pz;
            if (coordsArePhysical)
            {
                px = ca;
                py = cb;
                if (sourceOriginalVertices is not null && idx < origCount && !movedOrig[idx] &&
                    ca == rawA && cb == rawB)
                {
                    DemandMeshVertex orig = sourceOriginalVertices[idx];
                    pu = orig.U;
                    pv = orig.V;
                    pz = orig.Z;
                }
                else
                {
                    (pu, pv) = TextureGeometryMapping.PhysicalToTile(placement, px, py);
                    pz = 0.0;
                    if (height != 0.0)
                    {
                        pz = height * (field.SampleRepeatSmooth(pu, pv) - neutralShift);
                        localEvalCount++;
                    }
                }
            }
            else
            {
                pu = ca;
                pv = cb;
                (px, py) = TextureGeometryMapping.TileToPhysical(placement, pu, pv);
                pz = 0.0;
                if (height != 0.0)
                {
                    (double eu, double ev) = TextureGeometryMapping.PhysicalToTile(placement, px, py);
                    pz = height * (field.SampleRepeatSmooth(eu, ev) - neutralShift);
                    localEvalCount++;
                }
            }

            mapped = outVerts.Count;
            compactMap[idx] = mapped;
            outVerts.Add(new DemandMeshVertex(px, py, pz, pu, pv));
            return mapped;
        }

        var outTris = appendToTriangles ?? new List<DemandMeshTriangle>(rawTriangles.Count);
        for (int i = 0; i < rawTriangles.Count; i++)
        {
            (int ia, int ib, int ic) = rawTriangles[i];
            int wa = weldMap[ia];
            int wb = weldMap[ib];
            int wc = weldMap[ic];
            if (wa == wb || wb == wc || wc == wa)
            {
                continue;
            }

            (double a0, double b0) = workingCoords[wa];
            (double a1, double b1) = workingCoords[wb];
            (double a2, double b2) = workingCoords[wc];
            double cross = ((a1 - a0) * (b2 - b0)) - ((b1 - b0) * (a2 - a0));
            if (cross <= minTwiceArea)
            {
                continue;
            }

            outTris.Add(new DemandMeshTriangle(RemapVertex(wa), RemapVertex(wb), RemapVertex(wc)));
        }

        evalCount = localEvalCount;
        vertices = outVerts;
        triangles = outTris;
    }

    internal static int[] BuildClipBoundaryWeldMap(
        List<(double A, double B)> coords,
        List<(int A, int B, int C)> rawTriangles,
        double aMin,
        double aMax,
        double bMin,
        double bMax,
        double spanA,
        double spanB,
        double sliverTwiceArea,
        double minTwiceArea,
        IReadOnlyList<int>? seedOutVertexIndices = null)
    {
        var weldMap = new int[coords.Count];
        for (int i = 0; i < weldMap.Length; i++)
        {
            weldMap[i] = i;
        }

        int FindRoot(int x)
        {
            while (weldMap[x] != x) x = weldMap[x];
            return x;
        }

        var vertTris = new List<int>[coords.Count];
        for (int t = 0; t < rawTriangles.Count; t++)
        {
            (int a, int b, int c) = rawTriangles[t];
            (vertTris[a] ??= new List<int>(4)).Add(t);
            (vertTris[b] ??= new List<int>(4)).Add(t);
            (vertTris[c] ??= new List<int>(4)).Add(t);
        }

        // Match weld tolerance to sqrt(sliverTwiceArea) (~4.5e-7 UV / ~1.4e-6 physical) so boundary slivers
        // with cross <= sliverTwiceArea are actually reachable for safe collapse without leaving < 1e-13 slivers.
        double weldTolA = Math.Min(1e-5 * spanA, 1e-6 * Math.Max(1.0, spanA));
        double weldTolB = Math.Min(1e-5 * spanB, 1e-6 * Math.Max(1.0, spanB));

        bool CanMoveSafely(int fromRoot, int toRoot)
        {
            List<int>? tris = vertTris[fromRoot];
            if (tris is null) return true;
            for (int k = 0; k < tris.Count; k++)
            {
                (int a, int b, int c) = rawTriangles[tris[k]];
                int wa = FindRoot(a);
                int wb = FindRoot(b);
                int wc = FindRoot(c);
                if (wa == wb || wb == wc || wc == wa) continue;
                int na = wa == fromRoot ? toRoot : wa;
                int nb = wb == fromRoot ? toRoot : wb;
                int nc = wc == fromRoot ? toRoot : wc;
                if (na == nb || nb == nc || nc == na) continue;

                (double a0, double b0) = coords[na];
                (double a1, double b1) = coords[nb];
                (double a2, double b2) = coords[nc];
                double newCross = ((a1 - a0) * (b2 - b0)) - ((b1 - b0) * (a2 - a0));
                if (newCross <= Math.Max(minTwiceArea, 0.5 * sliverTwiceArea))
                {
                    return false;
                }
            }

            return true;
        }

        bool TryWeldPair(int u, int v)
        {
            u = FindRoot(u);
            v = FindRoot(v);
            if (u == v) return false;

            bool uSeeded = seedOutVertexIndices is not null && u < seedOutVertexIndices.Count && seedOutVertexIndices[u] >= 0;
            bool vSeeded = seedOutVertexIndices is not null && v < seedOutVertexIndices.Count && seedOutVertexIndices[v] >= 0;
            if (uSeeded && vSeeded) return false;

            (double ua, double ub) = coords[u];
            (double va, double vb) = coords[v];
            bool uOnBnd = ua == aMin || ua == aMax || ub == bMin || ub == bMax;
            bool vOnBnd = va == aMin || va == aMax || vb == bMin || vb == bMax;
            bool sameBnd =
                (ua == aMin && va == aMin && Math.Abs(ub - vb) <= weldTolB) ||
                (ua == aMax && va == aMax && Math.Abs(ub - vb) <= weldTolB) ||
                (ub == bMin && vb == bMin && Math.Abs(ua - va) <= weldTolA) ||
                (ub == bMax && vb == bMax && Math.Abs(ua - va) <= weldTolA);
            bool nearBndCollapse = !sameBnd && (uOnBnd ^ vOnBnd) &&
                Math.Abs(ua - va) <= weldTolA && Math.Abs(ub - vb) <= weldTolB;
            if (!sameBnd && !nearBndCollapse) return false;

            bool uCorner = (ua == aMin || ua == aMax) && (ub == bMin || ub == bMax);
            bool vCorner = (va == aMin || va == aMax) && (vb == bMin || vb == bMax);
            int firstFrom;
            int firstTo;
            bool allowReverse;
            if (nearBndCollapse)
            {
                // Always weld the near-boundary interior vertex onto the boundary vertex so the clip edge stays exact.
                firstFrom = uOnBnd ? v : u;
                firstTo = uOnBnd ? u : v;
                if ((firstFrom == u && uSeeded) || (firstFrom == v && vSeeded)) return false;
                allowReverse = false;
            }
            else
            {
                firstFrom = uSeeded ? v : (vSeeded ? u : (vCorner && !uCorner ? u : (uCorner && !vCorner ? v : (u < v ? v : u))));
                firstTo = firstFrom == u ? v : u;
                allowReverse = !(uSeeded || vSeeded || uCorner || vCorner);
            }

            void CommitWeld(int fromRoot, int toRoot)
            {
                weldMap[fromRoot] = toRoot;
                if (vertTris[fromRoot] is { } src)
                {
                    var dst = vertTris[toRoot] ??= new List<int>(src.Count);
                    dst.AddRange(src);
                }
            }

            if (CanMoveSafely(firstFrom, firstTo))
            {
                CommitWeld(firstFrom, firstTo);
                return true;
            }

            if (allowReverse && CanMoveSafely(firstTo, firstFrom))
            {
                CommitWeld(firstTo, firstFrom);
                return true;
            }

            return false;
        }

        for (int i = 0; i < rawTriangles.Count; i++)
        {
            (int ia, int ib, int ic) = rawTriangles[i];
            int wa = FindRoot(ia);
            int wb = FindRoot(ib);
            int wc = FindRoot(ic);
            if (wa == wb || wb == wc || wc == wa) continue;

            (double a0, double b0) = coords[wa];
            (double a1, double b1) = coords[wb];
            (double a2, double b2) = coords[wc];
            double cross = ((a1 - a0) * (b2 - b0)) - ((b1 - b0) * (a2 - a0));
            if (cross > sliverTwiceArea)
            {
                continue;
            }

            if (!TryWeldPair(wa, wb) && !TryWeldPair(wb, wc))
            {
                TryWeldPair(wc, wa);
            }
        }

        for (int i = 0; i < weldMap.Length; i++)
        {
            weldMap[i] = FindRoot(i);
        }

        return weldMap;
    }

    internal static int FindNonDegenerateFanPivot(
        List<int> poly,
        List<(double A, double B)> coords,
        double minTwiceArea)
    {
        int m = poly.Count;
        if (m <= 3)
        {
            return 0;
        }

        for (int pivot = 0; pivot < m; pivot++)
        {
            int ia = poly[pivot];
            (double a0, double b0) = coords[ia];
            bool allGood = true;
            for (int k = 1; k + 1 < m; k++)
            {
                int ib = poly[(pivot + k) % m];
                int ic = poly[(pivot + k + 1) % m];
                if (ia == ib || ib == ic || ia == ic)
                {
                    allGood = false;
                    break;
                }

                (double a1, double b1) = coords[ib];
                (double a2, double b2) = coords[ic];
                double cross = ((a1 - a0) * (b2 - b0)) - ((b1 - b0) * (a2 - a0));
                if (!double.IsFinite(cross) || cross <= minTwiceArea)
                {
                    allGood = false;
                    break;
                }
            }

            if (allGood)
            {
                return pivot;
            }
        }

        return 0;
    }

    internal static void ClipMeshToPhysicalBox(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double xMin,
        double xMax,
        double yMin,
        double yMax,
        IReadOnlyList<DemandMeshVertex> sourceVertices,
        IReadOnlyList<DemandMeshTriangle> sourceTriangles,
        out List<DemandMeshVertex> vertices,
        out List<DemandMeshTriangle> triangles,
        ref int evalCount)
    {
        var workingCoords = new List<(double A, double B)>(sourceVertices.Count);
        for (int i = 0; i < sourceVertices.Count; i++)
        {
            DemandMeshVertex sv = sourceVertices[i];
            workingCoords.Add((sv.X, sv.Y));
        }

        DemandIndexedTriangleClipper.ClipIndexedTrianglesToRect(
            field,
            placement,
            neutral,
            height,
            coordsArePhysical: true,
            workingCoords,
            sourceVertices,
            sourceTriangles,
            xMin,
            xMax,
            yMin,
            yMax,
            out vertices,
            out triangles,
            ref evalCount);
    }
}
