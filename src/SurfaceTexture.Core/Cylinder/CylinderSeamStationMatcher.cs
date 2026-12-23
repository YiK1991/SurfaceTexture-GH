using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Closed-seam and vertical station matching across unwrapped cylinder strips.</summary>
internal static class CylinderSeamStationMatcher
{
    internal static void MatchClosedSeamAndVerticalStations(
        double[] cuts,
        double axialStart,
        double axialEnd,
        double snapEpsS,
        double snapEpsZ,
        List<(double S, double Z)> coords2D,
        List<(int A, int B, int C)> tris2D,
        ref int seamSplitTriangleCount,
        out double[] seamZs,
        out bool anyChanges)
    {
        // Drop any inactive vertices from prior collapses before collecting seam stations.
        CylinderSurfaceLifter.Compact2DMesh(coords2D, tris2D);

        int splitsBefore = seamSplitTriangleCount;
        double sMin = cuts[0];
        double sMax = cuts[^1];

        var active = new bool[coords2D.Count];
        for (int t = 0; t < tris2D.Count; t++)
        {
            (int ia, int ib, int ic) = tris2D[t];
            active[ia] = true;
            active[ib] = true;
            active[ic] = true;
        }

        var rawZs = new List<double> { axialStart, axialEnd };
        for (int i = 0; i < coords2D.Count; i++)
        {
            if (active[i] && (coords2D[i].S == sMin || coords2D[i].S == sMax))
            {
                rawZs.Add(coords2D[i].Z);
            }
        }

        seamZs = CylinderRimStationInjector.ClusterSeamZs(rawZs, axialStart, axialEnd, snapEpsZ);

        // Snap seam vertices onto canonical seamZs and merge any clustered seam duplicates cleanly.
        var remap = new int[coords2D.Count];
        var coordMap = new Dictionary<(double S, double Z), int>(coords2D.Count + seamZs.Length);
        bool anySnapped = false;
        for (int i = 0; i < coords2D.Count; i++)
        {
            remap[i] = i;
            if (!active[i])
            {
                continue;
            }

            (double s, double z) = coords2D[i];
            if (s == sMin || s == sMax)
            {
                double snappedZ = CylinderRimStationInjector.NearestSortedValue(seamZs, z);
                if (snappedZ != z)
                {
                    z = snappedZ;
                    coords2D[i] = (s, z);
                    anySnapped = true;
                }
            }

            if (coordMap.TryGetValue((s, z), out int existing))
            {
                remap[i] = existing;
            }
            else
            {
                coordMap.Add((s, z), i);
            }
        }

        // Ensure canonical seam vertices exist on both sMin and sMax before vertical station fan-splits.
        int canonicalVertexStart = coords2D.Count;
        for (int k = 0; k < seamZs.Length; k++)
        {
            double z = seamZs[k];
            if (!coordMap.ContainsKey((sMin, z)))
            {
                int idx = coords2D.Count;
                coords2D.Add((sMin, z));
                coordMap.Add((sMin, z), idx);
            }

            if (!coordMap.ContainsKey((sMax, z)))
            {
                int idx = coords2D.Count;
                coords2D.Add((sMax, z));
                coordMap.Add((sMax, z), idx);
            }
        }

        bool anyRemapped = false;
        for (int i = 0; i < remap.Length; i++)
        {
            if (remap[i] != i)
            {
                anyRemapped = true;
                break;
            }
        }

        if (anyRemapped)
        {
            int write = 0;
            for (int t = 0; t < tris2D.Count; t++)
            {
                (int ia, int ib, int ic) = tris2D[t];
                int ra = remap[ia];
                int rb = remap[ib];
                int rc = remap[ic];
                double cross = ra != rb && rb != rc && ra != rc
                    ? CylinderDemandMesh.Cross2D(coords2D[ra], coords2D[rb], coords2D[rc])
                    : 0.0;
                if (double.IsFinite(cross) && cross > 0.0)
                {
                    tris2D[write++] = (ra, rb, rc);
                }
            }

            if (write < tris2D.Count)
            {
                tris2D.RemoveRange(write, tris2D.Count - write);
            }
        }

        ReconcileVerticalStations(
            cuts,
            seamZs,
            isFullClosed: true,
            canonicalVertexStart,
            snapEpsS,
            snapEpsZ,
            coords2D,
            tris2D,
            ref seamSplitTriangleCount);

        anyChanges = anyRemapped || anySnapped || seamSplitTriangleCount != splitsBefore;
    }

    internal static void ReconcileVerticalStations(
        double[] cuts,
        double[]? seamZs,
        bool isFullClosed,
        int canonicalVertexStart,
        double snapEpsS,
        double stationTolZ,
        List<(double S, double Z)> coords2D,
        List<(int A, int B, int C)> tris2D,
        ref int seamSplitTriangleCount)
    {
        int sliceCount = cuts.Length - 1;
        double sMin = cuts[0];
        double sMax = cuts[sliceCount];
        double sSpan = sMax - sMin;

        var active = new bool[coords2D.Count];
        for (int t = 0; t < tris2D.Count; t++)
        {
            (int ia, int ib, int ic) = tris2D[t];
            active[ia] = true;
            active[ib] = true;
            active[ic] = true;
        }

        var stationsByCut = new List<(double Z, int Idx)>[cuts.Length];
        for (int k = 0; k < cuts.Length; k++)
        {
            stationsByCut[k] = new List<(double Z, int Idx)>();
        }

        for (int i = 0; i < coords2D.Count; i++)
        {
            (double s, double z) = coords2D[i];
            int k = CylinderRimStationInjector.FindMatchingCutIndex(s, cuts, sMin, sSpan, sliceCount, snapEpsS);
            if (k < 0)
            {
                continue;
            }

            if (active[i])
            {
                stationsByCut[k].Add((z, i));
            }
            else if (isFullClosed && i >= canonicalVertexStart && (k == 0 || k == sliceCount) && seamZs is not null)
            {
                stationsByCut[k].Add((z, i));
            }
        }

        for (int k = 0; k < cuts.Length; k++)
        {
            stationsByCut[k].Sort(static (a, b) => a.Z.CompareTo(b.Z));
        }

        var edgeStations = new List<int>(8);
        int origTriCount = tris2D.Count;
        for (int t = 0; t < origTriCount; t++)
        {
            (int ia, int ib, int ic) = tris2D[t];

            int p0;
            int p1;
            int opp;
            int cutK;
            if ((cutK = CylinderRimStationInjector.FindMatchingCutEdge(coords2D[ia].S, coords2D[ib].S, cuts, sMin, sSpan, sliceCount, snapEpsS)) >= 0)
            {
                p0 = ia;
                p1 = ib;
                opp = ic;
            }
            else if ((cutK = CylinderRimStationInjector.FindMatchingCutEdge(coords2D[ib].S, coords2D[ic].S, cuts, sMin, sSpan, sliceCount, snapEpsS)) >= 0)
            {
                p0 = ib;
                p1 = ic;
                opp = ia;
            }
            else if ((cutK = CylinderRimStationInjector.FindMatchingCutEdge(coords2D[ic].S, coords2D[ia].S, cuts, sMin, sSpan, sliceCount, snapEpsS)) >= 0)
            {
                p0 = ic;
                p1 = ia;
                opp = ib;
            }
            else
            {
                continue;
            }

            edgeStations.Clear();
            CylinderRimStationInjector.CollectInteriorStations(
                stationsByCut[cutK],
                coords2D[p0].Z,
                coords2D[p1].Z,
                stationTolZ * 0.5,
                edgeStations);

            if (edgeStations.Count == 0)
            {
                continue;
            }

            if (isFullClosed && (cutK == 0 || cutK == sliceCount))
            {
                seamSplitTriangleCount++;
            }

            int prev = p0;
            bool replacedCurrent = false;
            for (int s = 0; s < edgeStations.Count; s++)
            {
                int mid = edgeStations[s];
                if (!replacedCurrent)
                {
                    tris2D[t] = (prev, mid, opp);
                    replacedCurrent = true;
                }
                else
                {
                    tris2D.Add((prev, mid, opp));
                }

                prev = mid;
            }

            tris2D.Add((prev, p1, opp));
        }
    }
}
