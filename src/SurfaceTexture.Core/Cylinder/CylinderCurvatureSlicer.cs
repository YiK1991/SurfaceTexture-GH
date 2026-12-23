using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Curvature-driven axial/circumferential slicing of unwrapped cylindrical meshes.</summary>
internal static class CylinderCurvatureSlicer
{
    internal static double[] BuildSliceCuts(double sMin, double sMax, int sliceCount)
    {
        var cuts = new double[sliceCount + 1];
        cuts[0] = sMin;
        cuts[sliceCount] = sMax;
        double span = sMax - sMin;
        for (int k = 1; k < sliceCount; k++)
        {
            cuts[k] = sMin + ((k / (double)sliceCount) * span);
        }

        return cuts;
    }

    internal static void BuildConstantStrip2D(
        double[] cuts,
        double axialStart,
        double axialEnd,
        out List<(double S, double Z)> coords2D,
        out List<(int A, int B, int C)> tris2D)
    {
        int sliceCount = cuts.Length - 1;
        coords2D = new List<(double S, double Z)>((sliceCount + 1) * 2);
        for (int k = 0; k <= sliceCount; k++)
        {
            coords2D.Add((cuts[k], axialStart));
            coords2D.Add((cuts[k], axialEnd));
        }

        tris2D = new List<(int A, int B, int C)>(sliceCount * 2);
        for (int k = 0; k < sliceCount; k++)
        {
            int i00 = k * 2;
            int i01 = i00 + 1;
            int i10 = i00 + 2;
            int i11 = i00 + 3;
            tris2D.Add((i00, i10, i11));
            tris2D.Add((i00, i11, i01));
        }
    }

    internal static void SlicePlanarMeshAlongCurvatureCuts(
        IReadOnlyList<DemandMeshVertex> srcVerts,
        IReadOnlyList<DemandMeshTriangle> srcTris,
        double[] cuts,
        double axialStart,
        double axialEnd,
        double snapEpsS,
        double safeCutSnapS,
        double snapEpsZ,
        out List<(double S, double Z)> coords2D,
        out List<(int A, int B, int C)> tris2D,
        out int curvatureSplitTriangleCount)
    {
        int sliceCount = cuts.Length - 1;
        double sMin = cuts[0];
        double sMax = cuts[sliceCount];
        double sSpan = sMax - sMin;

        var workCoords = new List<(double S, double Z)>(srcVerts.Count + (sliceCount * 4));
        var coordMap = new Dictionary<(double S, double Z), int>(srcVerts.Count + (sliceCount * 4));
        var origToWork = new int[srcVerts.Count];

        (double S, double Z) Snap2D(double rawS, double rawZ)
        {
            double cs = Math.Clamp(rawS, sMin, sMax);
            int kNearest = (int)Math.Clamp(Math.Round(((cs - sMin) / sSpan) * sliceCount), 0, sliceCount);
            if (Math.Abs(cs - cuts[kNearest]) <= snapEpsS)
            {
                cs = cuts[kNearest];
            }

            double cz = Math.Clamp(rawZ, axialStart, axialEnd);
            if (Math.Abs(cz - axialStart) <= snapEpsZ) cz = axialStart;
            else if (Math.Abs(cz - axialEnd) <= snapEpsZ) cz = axialEnd;

            return (cs, cz);
        }

        int GetOrAddCoord(double s, double z)
        {
            if (coordMap.TryGetValue((s, z), out int existing))
            {
                return existing;
            }

            int idx = workCoords.Count;
            workCoords.Add((s, z));
            coordMap.Add((s, z), idx);
            return idx;
        }

        for (int i = 0; i < srcVerts.Count; i++)
        {
            DemandMeshVertex sv = srcVerts[i];
            (double cs, double cz) = Snap2D(sv.X, sv.Y);
            origToWork[i] = GetOrAddCoord(cs, cz);
        }

        if (sliceCount > 1 && safeCutSnapS > snapEpsS)
        {
            SnapInteriorVerticesToCutsSafely(
                srcTris, origToWork, workCoords, coordMap, cuts, sMin, sMax, sSpan, sliceCount, safeCutSnapS);
        }

        var edgeSplits = new Dictionary<(int Lo, int Hi, int CutIdx), int>();

        int GetOrCreateCutSplit(int prevIdx, int currIdx, int cutIdx)
        {
            double cutS = cuts[cutIdx];
            double prevS = workCoords[prevIdx].S;
            double currS = workCoords[currIdx].S;
            if (prevS == cutS) return prevIdx;
            if (currS == cutS) return currIdx;

            int lo = prevIdx < currIdx ? prevIdx : currIdx;
            int hi = prevIdx < currIdx ? currIdx : prevIdx;
            var key = (lo, hi, cutIdx);
            if (edgeSplits.TryGetValue(key, out int existing))
            {
                return existing;
            }

            (double sLo, double zLo) = workCoords[lo];
            (double sHi, double zHi) = workCoords[hi];
            double denom = sHi - sLo;
            double alpha = Math.Abs(denom) > 0.0 ? Math.Clamp((cutS - sLo) / denom, 0.0, 1.0) : 0.0;
            double rawZ = zLo + (alpha * (zHi - zLo));
            double splitZ = Math.Clamp(rawZ, axialStart, axialEnd);
            if (Math.Abs(splitZ - axialStart) <= snapEpsZ) splitZ = axialStart;
            else if (Math.Abs(splitZ - axialEnd) <= snapEpsZ) splitZ = axialEnd;

            int idx = GetOrAddCoord(cutS, splitZ);
            edgeSplits.Add(key, idx);
            return idx;
        }

        static void AppendUnique(List<int> list, int vIdx)
        {
            if (list.Count == 0 || list[^1] != vIdx)
            {
                list.Add(vIdx);
            }
        }

        tris2D = new List<(int A, int B, int C)>(srcTris.Count + (sliceCount * 2));
        curvatureSplitTriangleCount = 0;

        var rightPoly = new List<int>(8);
        var leftPoly = new List<int>(8);
        var nextRightPoly = new List<int>(8);

        for (int t = 0; t < srcTris.Count; t++)
        {
            DemandMeshTriangle tri = srcTris[t];
            int ia = origToWork[tri.A];
            int ib = origToWork[tri.B];
            int ic = origToWork[tri.C];
            if (ia == ib || ib == ic || ia == ic)
            {
                continue;
            }

            double cross = CylinderDemandMesh.Cross2D(workCoords[ia], workCoords[ib], workCoords[ic]);
            if (!double.IsFinite(cross) || cross == 0.0)
            {
                continue;
            }

            if (cross < 0.0)
            {
                (ib, ic) = (ic, ib);
            }

            double sLo = Math.Min(workCoords[ia].S, Math.Min(workCoords[ib].S, workCoords[ic].S));
            double sHi = Math.Max(workCoords[ia].S, Math.Max(workCoords[ib].S, workCoords[ic].S));

            int kFirst = Math.Max(1, (int)Math.Floor(((sLo - sMin) / sSpan) * sliceCount) + 1);
            while (kFirst < sliceCount && cuts[kFirst] <= sLo) kFirst++;
            int kLast = Math.Min(sliceCount - 1, (int)Math.Ceiling(((sHi - sMin) / sSpan) * sliceCount) - 1);
            while (kLast >= 1 && cuts[kLast] >= sHi) kLast--;

            if (kFirst > kLast)
            {
                tris2D.Add((ia, ib, ic));
                continue;
            }

            rightPoly.Clear();
            rightPoly.Add(ia);
            rightPoly.Add(ib);
            rightPoly.Add(ic);

            int trisBefore = tris2D.Count;
            for (int k = kFirst; k <= kLast; k++)
            {
                double cutS = cuts[k];
                leftPoly.Clear();
                nextRightPoly.Clear();

                int prevIdx = rightPoly[^1];
                double prevS = workCoords[prevIdx].S;
                bool prevInLeft = prevS <= cutS;
                bool prevInRight = prevS >= cutS;

                for (int i = 0; i < rightPoly.Count; i++)
                {
                    int currIdx = rightPoly[i];
                    double currS = workCoords[currIdx].S;
                    bool currInLeft = currS <= cutS;
                    bool currInRight = currS >= cutS;

                    if (currInLeft != prevInLeft)
                    {
                        int splitIdx = GetOrCreateCutSplit(prevIdx, currIdx, k);
                        AppendUnique(leftPoly, splitIdx);
                    }

                    if (currInLeft)
                    {
                        AppendUnique(leftPoly, currIdx);
                    }

                    if (currInRight != prevInRight)
                    {
                        int splitIdx = GetOrCreateCutSplit(prevIdx, currIdx, k);
                        AppendUnique(nextRightPoly, splitIdx);
                    }

                    if (currInRight)
                    {
                        AppendUnique(nextRightPoly, currIdx);
                    }

                    prevIdx = currIdx;
                    prevInLeft = currInLeft;
                    prevInRight = currInRight;
                }

                if (leftPoly.Count > 1 && leftPoly[^1] == leftPoly[0])
                {
                    leftPoly.RemoveAt(leftPoly.Count - 1);
                }

                if (nextRightPoly.Count > 1 && nextRightPoly[^1] == nextRightPoly[0])
                {
                    nextRightPoly.RemoveAt(nextRightPoly.Count - 1);
                }

                CylinderRimStationInjector.RemoveSpikeDuplicates(leftPoly);
                if (leftPoly.Count >= 3)
                {
                    CylinderRimStationInjector.TriangulateConvexCCW(leftPoly, workCoords, tris2D);
                }

                rightPoly.Clear();
                rightPoly.AddRange(nextRightPoly);
                CylinderRimStationInjector.RemoveSpikeDuplicates(rightPoly);
                if (rightPoly.Count < 3)
                {
                    break;
                }
            }

            if (rightPoly.Count >= 3)
            {
                CylinderRimStationInjector.TriangulateConvexCCW(rightPoly, workCoords, tris2D);
            }

            curvatureSplitTriangleCount += tris2D.Count - trisBefore;
        }

        coords2D = workCoords;
    }

    internal static void SnapInteriorVerticesToCutsSafely(
        IReadOnlyList<DemandMeshTriangle> srcTris,
        int[] origToWork,
        List<(double S, double Z)> workCoords,
        Dictionary<(double S, double Z), int> coordMap,
        double[] cuts,
        double sMin,
        double sMax,
        double sSpan,
        int sliceCount,
        double safeCutSnapS)
    {
        var vertTris = new List<(int A, int B, int C)>[workCoords.Count];
        for (int t = 0; t < srcTris.Count; t++)
        {
            DemandMeshTriangle tri = srcTris[t];
            int ia = origToWork[tri.A];
            int ib = origToWork[tri.B];
            int ic = origToWork[tri.C];
            if (ia == ib || ib == ic || ia == ic) continue;

            double cross = CylinderDemandMesh.Cross2D(workCoords[ia], workCoords[ib], workCoords[ic]);
            if (!double.IsFinite(cross) || cross == 0.0) continue;
            if (cross < 0.0) (ib, ic) = (ic, ib);

            var oriented = (ia, ib, ic);
            (vertTris[ia] ??= new List<(int, int, int)>(6)).Add(oriented);
            (vertTris[ib] ??= new List<(int, int, int)>(6)).Add(oriented);
            (vertTris[ic] ??= new List<(int, int, int)>(6)).Add(oriented);
        }

        for (int v = 0; v < workCoords.Count; v++)
        {
            List<(int A, int B, int C)>? incident = vertTris[v];
            if (incident is null || incident.Count == 0) continue;

            (double s, double z) = workCoords[v];
            if (s <= sMin || s >= sMax) continue;

            int k = (int)Math.Clamp(Math.Round(((s - sMin) / sSpan) * sliceCount), 1, sliceCount - 1);
            double cutS = cuts[k];
            double dist = Math.Abs(s - cutS);
            if (dist == 0.0 || dist > safeCutSnapS) continue;

            var snapped = (cutS, z);
            if (coordMap.ContainsKey(snapped)) continue;

            bool allValid = true;
            for (int i = 0; i < incident.Count; i++)
            {
                (int ia, int ib, int ic) = incident[i];
                (double S, double Z) pa = ia == v ? snapped : workCoords[ia];
                (double S, double Z) pb = ib == v ? snapped : workCoords[ib];
                (double S, double Z) pc = ic == v ? snapped : workCoords[ic];
                double newCross = CylinderDemandMesh.Cross2D(pa, pb, pc);
                if (!double.IsFinite(newCross) || newCross <= 0.0)
                {
                    allValid = false;
                    break;
                }
            }

            if (allValid)
            {
                coordMap.Remove((s, z));
                workCoords[v] = snapped;
                coordMap[snapped] = v;
            }
        }
    }
}
