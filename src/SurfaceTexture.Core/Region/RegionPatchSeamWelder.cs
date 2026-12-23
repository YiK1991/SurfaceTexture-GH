using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

internal readonly record struct WeldedPatchSeamIndex(
    double USpan,
    double VSpan,
    double SnapTolU,
    double SnapTolV,
    int IsoCount,
    int DirCount,
    int StrCount,
    int TotalTris,
    int WeldedVertexCount,
    int SampleEvaluations,
    List<DemandMeshVertex> GlobalVertices,
    int[][] PatchRemap,
    Dictionary<double, List<(double Coord, int Index)>> ByU,
    Dictionary<double, List<(double Coord, int Index)>> ByV);

/// <summary>Clusters patch seam coordinates, snaps near-seam vertices and builds sorted global seam-station indices.</summary>
internal static class RegionPatchSeamWelder
{
    internal static WeldedPatchSeamIndex WeldPatches(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        IReadOnlyList<ReconciledPatch> patches,
        double uMin,
        double uMax,
        double vMin,
        double vMax)
    {
        double uSpan = uMax - uMin;
        double vSpan = vMax - vMin;
        double snapTolU = Math.Min(1e-5 * uSpan, 1e-11 * Math.Max(1.0, Math.Max(Math.Abs(uMin), Math.Abs(uMax))));
        double snapTolV = Math.Min(1e-5 * vSpan, 1e-11 * Math.Max(1.0, Math.Max(Math.Abs(vMin), Math.Abs(vMax))));

        var rawSeamUs = new List<double>((patches.Count * 2) + 2) { uMin, uMax };
        var rawSeamVs = new List<double>((patches.Count * 2) + 2) { vMin, vMax };
        int isoCount = 0;
        int dirCount = 0;
        int strCount = 0;
        int totalVerts = 0;
        int totalTris = 0;

        for (int p = 0; p < patches.Count; p++)
        {
            ReconciledPatch patch = patches[p];
            if (patch.Mesh is null)
            {
                throw new ArgumentException($"Patch {p} has a null Mesh.", nameof(patches));
            }

            rawSeamUs.Add(patch.UMin);
            rawSeamUs.Add(patch.UMax);
            rawSeamVs.Add(patch.VMin);
            rawSeamVs.Add(patch.VMax);
            totalVerts += patch.Mesh.Vertices.Count;
            totalTris += patch.Mesh.Triangles.Count;

            switch (patch.Family)
            {
                case DemandRegionFamily.Directional:
                    dirCount++;
                    break;
                case DemandRegionFamily.Structured2D:
                    strCount++;
                    break;
                default:
                    isoCount++;
                    break;
            }
        }

        double[] seamUs = ClusterSorted(rawSeamUs, snapTolU);
        double[] seamVs = ClusterSorted(rawSeamVs, snapTolV);

        // Snap near-seam vertices onto canonical seam coordinates so shared corners/edges match cleanly.
        var patchSnappedCoords = new (double U, double V, bool Modified)[patches.Count][];
        var coordsOnSeamU = new Dictionary<double, List<double>>(seamUs.Length);
        var coordsOnSeamV = new Dictionary<double, List<double>>(seamVs.Length);
        for (int i = 0; i < seamUs.Length; i++) coordsOnSeamU[seamUs[i]] = new List<double>();
        for (int i = 0; i < seamVs.Length; i++) coordsOnSeamV[seamVs[i]] = new List<double>();

        for (int p = 0; p < patches.Count; p++)
        {
            IReadOnlyList<DemandMeshVertex> pVerts = patches[p].Mesh.Vertices;
            var coords = new (double U, double V, bool Modified)[pVerts.Count];
            for (int vi = 0; vi < pVerts.Count; vi++)
            {
                double u = pVerts[vi].U;
                double v = pVerts[vi].V;
                double su = SnapIfWithin(seamUs, u, snapTolU, out bool modU);
                double sv = SnapIfWithin(seamVs, v, snapTolV, out bool modV);
                coords[vi] = (su, sv, modU || modV);
                if (coordsOnSeamU.TryGetValue(su, out List<double>? uCol))
                {
                    uCol.Add(sv);
                }

                if (coordsOnSeamV.TryGetValue(sv, out List<double>? vRow))
                {
                    vRow.Add(su);
                }
            }

            patchSnappedCoords[p] = coords;
        }

        var canonicalOnSeamU = new Dictionary<double, double[]>(seamUs.Length);
        foreach (KeyValuePair<double, List<double>> kv in coordsOnSeamU)
        {
            canonicalOnSeamU[kv.Key] = ClusterSorted(kv.Value, snapTolV);
        }

        var canonicalOnSeamV = new Dictionary<double, double[]>(seamVs.Length);
        foreach (KeyValuePair<double, List<double>> kv in coordsOnSeamV)
        {
            canonicalOnSeamV[kv.Key] = ClusterSorted(kv.Value, snapTolU);
        }

        // Weld all vertices into unified global vertex table.
        var globalVertexMap = new Dictionary<(double U, double V), int>(totalVerts);
        var globalVertices = new List<DemandMeshVertex>(totalVerts);
        var patchRemap = new int[patches.Count][];
        int weldedVertexCount = 0;
        int sampleEvaluations = 0;
        double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;

        for (int p = 0; p < patches.Count; p++)
        {
            IReadOnlyList<DemandMeshVertex> pVerts = patches[p].Mesh.Vertices;
            (double U, double V, bool Modified)[] snapped = patchSnappedCoords[p];
            var remap = new int[pVerts.Count];

            for (int vi = 0; vi < pVerts.Count; vi++)
            {
                (double su, double sv, bool modified) = snapped[vi];
                if (canonicalOnSeamV.TryGetValue(sv, out double[]? rowUs))
                {
                    double csu = SnapIfWithin(rowUs, su, snapTolU, out bool modClusterU);
                    if (modClusterU)
                    {
                        su = csu;
                        modified = true;
                    }
                }

                if (canonicalOnSeamU.TryGetValue(su, out double[]? colVs))
                {
                    double csv = SnapIfWithin(colVs, sv, snapTolV, out bool modClusterV);
                    if (modClusterV)
                    {
                        sv = csv;
                        modified = true;
                    }
                }

                var key = (su, sv);
                if (globalVertexMap.TryGetValue(key, out int existingIdx))
                {
                    remap[vi] = existingIdx;
                    weldedVertexCount++;
                    continue;
                }

                DemandMeshVertex vert;
                if (!modified)
                {
                    vert = pVerts[vi];
                }
                else
                {
                    (double px, double py) = TextureGeometryMapping.TileToPhysical(placement, su, sv);
                    double pz = 0.0;
                    if (height != 0.0)
                    {
                        pz = height * (field.SampleRepeatSmooth(su, sv) - neutralShift);
                        sampleEvaluations++;
                    }

                    vert = new DemandMeshVertex(px, py, pz, su, sv);
                }

                int newIdx = globalVertices.Count;
                globalVertexMap.Add(key, newIdx);
                globalVertices.Add(vert);
                remap[vi] = newIdx;
            }

            patchRemap[p] = remap;
        }

        // Index all global seam stations sorted along each seam line.
        var byU = new Dictionary<double, List<(double Coord, int Index)>>(seamUs.Length);
        var byV = new Dictionary<double, List<(double Coord, int Index)>>(seamVs.Length);
        for (int i = 0; i < seamUs.Length; i++) byU[seamUs[i]] = new List<(double Coord, int Index)>();
        for (int i = 0; i < seamVs.Length; i++) byV[seamVs[i]] = new List<(double Coord, int Index)>();

        for (int vi = 0; vi < globalVertices.Count; vi++)
        {
            DemandMeshVertex gv = globalVertices[vi];
            if (byU.TryGetValue(gv.U, out List<(double Coord, int Index)>? col))
            {
                col.Add((gv.V, vi));
            }

            if (byV.TryGetValue(gv.V, out List<(double Coord, int Index)>? row))
            {
                row.Add((gv.U, vi));
            }
        }

        foreach (List<(double Coord, int Index)> list in byU.Values)
        {
            list.Sort(static (a, b) => a.Coord.CompareTo(b.Coord));
        }

        foreach (List<(double Coord, int Index)> list in byV.Values)
        {
            list.Sort(static (a, b) => a.Coord.CompareTo(b.Coord));
        }

        return new WeldedPatchSeamIndex(
            uSpan, vSpan, snapTolU, snapTolV,
            isoCount, dirCount, strCount, totalTris,
            weldedVertexCount, sampleEvaluations,
            globalVertices, patchRemap, byU, byV);
    }

    internal static void CollectInteriorSeamStations(
        int startIdx,
        int endIdx,
        List<DemandMeshVertex> vertices,
        Dictionary<double, List<(double Coord, int Index)>> byU,
        Dictionary<double, List<(double Coord, int Index)>> byV,
        double tolU,
        double tolV,
        List<int> stations)
    {
        DemandMeshVertex a = vertices[startIdx];
        DemandMeshVertex b = vertices[endIdx];

        if (a.U == b.U && a.V != b.V && byU.TryGetValue(a.U, out List<(double Coord, int Index)>? col))
        {
            CollectInteriorOrdered(col, a.V, b.V, tolV, stations);
        }
        else if (a.V == b.V && a.U != b.U && byV.TryGetValue(a.V, out List<(double Coord, int Index)>? row))
        {
            CollectInteriorOrdered(row, a.U, b.U, tolU, stations);
        }
    }

    private static void CollectInteriorOrdered(
        List<(double Coord, int Index)> sorted,
        double fromCoord,
        double toCoord,
        double tol,
        List<int> output)
    {
        bool forward = toCoord > fromCoord;
        double minC = (forward ? fromCoord : toCoord) + tol;
        double maxC = (forward ? toCoord : fromCoord) - tol;
        if (maxC <= minC) return;

        int lo = 0;
        int hi = sorted.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (sorted[mid].Coord < minC) lo = mid + 1;
            else hi = mid;
        }

        int start = lo;
        hi = sorted.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (sorted[mid].Coord <= maxC) lo = mid + 1;
            else hi = mid;
        }

        int end = lo - 1;
        if (end < start) return;

        if (forward)
        {
            for (int i = start; i <= end; i++) output.Add(sorted[i].Index);
        }
        else
        {
            for (int i = end; i >= start; i--) output.Add(sorted[i].Index);
        }
    }

    private static double[] ClusterSorted(List<double> values, double tol)
    {
        if (values.Count == 0) return Array.Empty<double>();
        double[] arr = values.ToArray();
        Array.Sort(arr);
        var unique = new List<double>(arr.Length) { arr[0] };
        for (int i = 1; i < arr.Length; i++)
        {
            if (Math.Abs(arr[i] - unique[^1]) > tol)
            {
                unique.Add(arr[i]);
            }
        }

        return unique.ToArray();
    }

    private static double SnapIfWithin(double[] sortedCanonical, double value, double tol, out bool modified)
    {
        modified = false;
        if (sortedCanonical.Length == 0) return value;

        int lo = 0;
        int hi = sortedCanonical.Length - 1;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (sortedCanonical[mid] < value) lo = mid + 1;
            else hi = mid;
        }

        double best = sortedCanonical[lo];
        double bestDist = Math.Abs(best - value);
        if (lo > 0)
        {
            double prev = sortedCanonical[lo - 1];
            double prevDist = Math.Abs(value - prev);
            if (prevDist < bestDist)
            {
                best = prev;
                bestDist = prevDist;
            }
        }

        if (bestDist <= tol && best != value)
        {
            modified = true;
            return best;
        }

        return value;
    }
}
