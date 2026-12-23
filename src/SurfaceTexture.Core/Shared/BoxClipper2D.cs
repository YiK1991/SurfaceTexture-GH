using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Texture-free 2D triangle clipping against axis-aligned boxes with convex polygon triangulation.</summary>
internal static class BoxClipper2D
{
    internal static double ComputeSnapEpsilon2D(double minCoord, double maxCoord)
    {
        double span = maxCoord - minCoord;
        return Math.Min(1e-8 * span, 1e-10 * Math.Max(1.0, Math.Max(Math.Abs(minCoord), Math.Abs(maxCoord))));
    }

    /// <summary>
    /// Conformal 4-halfplane 2D box clipper shared by physical-box construction and planar domain clipping.
    /// Deduplicates all boundary/corner splits by exact snapped coordinate and preserves every positive-area
    /// sub-triangle (no area-cutoff hole tearing).
    /// </summary>
    internal static bool ClipTrianglesToBox2D(
        IReadOnlyList<(double X, double Y)> sourceCoords, IReadOnlyList<(int A, int B, int C)> sourceTriangles,
        double xMin, double xMax, double yMin, double yMax,
        out List<(double X, double Y)> workingCoords, out List<int> workingToSingleUnmovedOrigIndex,
        out List<(int A, int B, int C)> clippedTriangles, List<int>? clippedTriangleSourceIndices = null)
    {
        int origCount = sourceCoords.Count;
        workingCoords = new List<(double X, double Y)>(origCount + 16);
        workingToSingleUnmovedOrigIndex = new List<int>(origCount + 16);
        clippedTriangles = new List<(int A, int B, int C)>(sourceTriangles.Count);

        double spanX = xMax - xMin;
        double spanY = yMax - yMin;
        if (origCount < 3 || sourceTriangles.Count == 0 ||
            !double.IsFinite(spanX) || !(spanX > 0.0) ||
            !double.IsFinite(spanY) || !(spanY > 0.0))
        {
            return false;
        }

        double snapEpsX = ComputeSnapEpsilon2D(xMin, xMax);
        double snapEpsY = ComputeSnapEpsilon2D(yMin, yMax);

        static double SnapCoord(double c, double cMin, double cMax, double eps) =>
            Math.Abs(c - cMin) <= eps ? cMin :
            Math.Abs(c - cMax) <= eps ? cMax : c;

        var origToWorking = new int[origCount];
        var coordMap = new Dictionary<(double X, double Y), int>(origCount + 16);

        for (int i = 0; i < origCount; i++)
        {
            (double rx, double ry) = sourceCoords[i];
            if (!double.IsFinite(rx) || !double.IsFinite(ry))
            {
                return false;
            }

            double sx = SnapCoord(rx, xMin, xMax, snapEpsX);
            double sy = SnapCoord(ry, yMin, yMax, snapEpsY);
            bool unmoved = sx == rx && sy == ry;

            if (coordMap.TryGetValue((sx, sy), out int existing))
            {
                origToWorking[i] = existing;
                if (unmoved && workingToSingleUnmovedOrigIndex[existing] < 0)
                {
                    workingToSingleUnmovedOrigIndex[existing] = i;
                }
            }
            else
            {
                int wIdx = workingCoords.Count;
                workingCoords.Add((sx, sy));
                workingToSingleUnmovedOrigIndex.Add(unmoved ? i : -1);
                coordMap.Add((sx, sy), wIdx);
                origToWorking[i] = wIdx;
            }
        }

        var edgeSplits = new Dictionary<(int Lo, int Hi, int ClipPlane), int>();
        List<(double X, double Y)> coordsRef = workingCoords;
        List<int> unmovedRef = workingToSingleUnmovedOrigIndex;

        int GetOrCreateEdgeSplit(int prevIdx, int currIdx, int clipPlane, bool isAxisX, double bound)
        {
            double prevCoord = isAxisX ? coordsRef[prevIdx].X : coordsRef[prevIdx].Y;
            double currCoord = isAxisX ? coordsRef[currIdx].X : coordsRef[currIdx].Y;
            if (prevCoord == bound) return prevIdx;
            if (currCoord == bound) return currIdx;

            int lo = prevIdx < currIdx ? prevIdx : currIdx;
            int hi = prevIdx < currIdx ? currIdx : prevIdx;
            var key = (lo, hi, clipPlane);
            if (edgeSplits.TryGetValue(key, out int existing))
            {
                return existing;
            }

            (double xLo, double yLo) = coordsRef[lo];
            (double xHi, double yHi) = coordsRef[hi];
            double cLo = isAxisX ? xLo : yLo;
            double cHi = isAxisX ? xHi : yHi;
            double denom = cHi - cLo;
            double alpha = Math.Abs(denom) > 0.0 ? Math.Clamp((bound - cLo) / denom, 0.0, 1.0) : 0.0;

            double splitX = isAxisX ? bound : SnapCoord(xLo + (alpha * (xHi - xLo)), xMin, xMax, snapEpsX);
            double splitY = isAxisX ? SnapCoord(yLo + (alpha * (yHi - yLo)), yMin, yMax, snapEpsY) : bound;

            if (coordMap.TryGetValue((splitX, splitY), out int existingAtCoord))
            {
                edgeSplits.Add(key, existingAtCoord);
                return existingAtCoord;
            }

            int newIdx = coordsRef.Count;
            coordsRef.Add((splitX, splitY));
            unmovedRef.Add(-1);
            coordMap.Add((splitX, splitY), newIdx);
            edgeSplits.Add(key, newIdx);
            return newIdx;
        }

        void ClipPolygonHalfPlane(List<int> poly, List<int> scratch, int clipPlane, bool isAxisX, bool minSide, double bound)
        {
            if (poly.Count == 0) return;
            scratch.Clear();

            static void AppendUnique(List<int> list, int vertexIndex)
            {
                if (list.Count == 0 || list[^1] != vertexIndex)
                {
                    list.Add(vertexIndex);
                }
            }

            int prevIdx = poly[^1];
            double prevCoord = isAxisX ? coordsRef[prevIdx].X : coordsRef[prevIdx].Y;
            bool prevInside = minSide ? prevCoord >= bound : prevCoord <= bound;

            for (int i = 0; i < poly.Count; i++)
            {
                int currIdx = poly[i];
                double currCoord = isAxisX ? coordsRef[currIdx].X : coordsRef[currIdx].Y;
                bool currInside = minSide ? currCoord >= bound : currCoord <= bound;

                if (currInside != prevInside)
                {
                    AppendUnique(scratch, GetOrCreateEdgeSplit(prevIdx, currIdx, clipPlane, isAxisX, bound));
                }

                if (currInside)
                {
                    AppendUnique(scratch, currIdx);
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

        for (int t = 0; t < sourceTriangles.Count; t++)
        {
            (int triA, int triB, int triC) = sourceTriangles[t];
            if ((uint)triA >= (uint)origCount ||
                (uint)triB >= (uint)origCount ||
                (uint)triC >= (uint)origCount)
            {
                return false;
            }

            int ia = origToWorking[triA];
            int ib = origToWorking[triB];
            int ic = origToWorking[triC];
            if (ia == ib || ib == ic || ia == ic) continue;

            double origCross = Cross2DPair(workingCoords[ia], workingCoords[ib], workingCoords[ic]);
            if (!double.IsFinite(origCross) || origCross == 0.0) continue;

            bool reverseInput = origCross < 0.0;
            poly.Clear();
            poly.Add(ia);
            poly.Add(reverseInput ? ic : ib);
            poly.Add(reverseInput ? ib : ic);

            ClipPolygonHalfPlane(poly, scratch, clipPlane: 0, isAxisX: true, minSide: true, xMin);
            ClipPolygonHalfPlane(poly, scratch, clipPlane: 1, isAxisX: true, minSide: false, xMax);
            ClipPolygonHalfPlane(poly, scratch, clipPlane: 2, isAxisX: false, minSide: true, yMin);
            ClipPolygonHalfPlane(poly, scratch, clipPlane: 3, isAxisX: false, minSide: false, yMax);

            RemoveSpikeDuplicates(poly);
            if (poly.Count < 3) continue;

            int beforeCount = clippedTriangles.Count;
            TriangulateClippedConvexPolygonCCW(poly, workingCoords, reverseInput, clippedTriangles);
            if (clippedTriangleSourceIndices is not null)
                for (int k = beforeCount; k < clippedTriangles.Count; k++) clippedTriangleSourceIndices.Add(t);
        }

        return clippedTriangles.Count > 0;
    }

    private static double Cross2DPair((double X, double Y) a, (double X, double Y) b, (double X, double Y) c) =>
        ((b.X - a.X) * (c.Y - a.Y)) - ((b.Y - a.Y) * (c.X - a.X));

    private static void RemoveSpikeDuplicates(List<int> poly)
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

    private static void TriangulateClippedConvexPolygonCCW(
        List<int> poly,
        List<(double X, double Y)> coords,
        bool reverseOutput,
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
                double cross = Cross2DPair(coords[a], coords[b], coords[c]);
                if (double.IsFinite(cross) && cross > 0.0)
                {
                    output.Add(reverseOutput ? (a, c, b) : (a, b, c));
                }
            }

            return;
        }

        double totalTwiceArea = 0.0;
        (double xBase, double yBase) = coords[poly[0]];
        for (int k = 1; k + 1 < m; k++)
        {
            (double x1, double y1) = coords[poly[k]];
            (double x2, double y2) = coords[poly[k + 1]];
            totalTwiceArea += ((x1 - xBase) * (y2 - yBase)) - ((y1 - yBase) * (x2 - xBase));
        }

        if (!double.IsFinite(totalTwiceArea) || totalTwiceArea <= 0.0)
        {
            return;
        }

        int pivot = FindAllPositiveFanPivot(poly, coords);
        if (pivot >= 0)
        {
            int ia = poly[pivot];
            for (int k = 1; k + 1 < m; k++)
            {
                int ib = poly[(pivot + k) % m];
                int ic = poly[(pivot + k + 1) % m];
                output.Add(reverseOutput ? (ia, ic, ib) : (ia, ib, ic));
            }

            return;
        }

        // Convex polygons with collinear chains on multiple edges always yield a valid strictly-positive ear walk.
        while (poly.Count > 3)
        {
            int count = poly.Count;
            int bestEarIdx = -1;
            double bestCross = 0.0;

            for (int i = 0; i < count; i++)
            {
                int prev = poly[(i - 1 + count) % count];
                int curr = poly[i];
                int next = poly[(i + 1) % count];
                if (prev == curr || curr == next || prev == next) continue;

                double earCross = Cross2DPair(coords[prev], coords[curr], coords[next]);
                if (double.IsFinite(earCross) && earCross > bestCross)
                {
                    bestCross = earCross;
                    bestEarIdx = i;
                }
            }

            if (bestEarIdx < 0)
            {
                break;
            }

            int p = poly[(bestEarIdx - 1 + count) % count];
            int c = poly[bestEarIdx];
            int n = poly[(bestEarIdx + 1) % count];
            output.Add(reverseOutput ? (p, n, c) : (p, c, n));
            poly.RemoveAt(bestEarIdx);
        }

        if (poly.Count == 3)
        {
            int a = poly[0];
            int b = poly[1];
            int c = poly[2];
            if (a != b && b != c && a != c)
            {
                double cross = Cross2DPair(coords[a], coords[b], coords[c]);
                if (double.IsFinite(cross) && cross > 0.0)
                {
                    output.Add(reverseOutput ? (a, c, b) : (a, b, c));
                }
            }
        }
    }

    private static int FindAllPositiveFanPivot(List<int> poly, List<(double X, double Y)> coords)
    {
        int m = poly.Count;
        for (int pivot = 0; pivot < m; pivot++)
        {
            int ia = poly[pivot];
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

                double cross = Cross2DPair(coords[ia], coords[ib], coords[ic]);
                if (!double.IsFinite(cross) || cross <= 0.0)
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

        return -1;
    }
}
