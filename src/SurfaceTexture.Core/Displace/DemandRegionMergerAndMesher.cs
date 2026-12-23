using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Certified-region merging, conforming mesh assembly and station clustering.</summary>
internal static class DemandRegionMergerAndMesher
{
    internal static List<TextureDemandRegion> MergeCertifiedRegions(
        DemandFieldIndex index,
        List<TextureDemandRegion> leaves,
        double height,
        double globalBaseAllow,
        DemandConstructionOptions options,
        TextureGeometryDemand.HaloScanScratch scratch,
        ref TextureGeometryDemand.AnalysisStats stats)
    {
        var current = new List<TextureDemandRegion>(leaves);
        var next = new List<TextureDemandRegion>(leaves.Count);
        bool changed = true;

        while (changed)
        {
            changed = false;

            // Pass 1: horizontal merges (matching VMin, VMax, contiguous U).
            current.Sort(static (a, b) =>
            {
                int cmp = a.VMin.CompareTo(b.VMin);
                if (cmp != 0) return cmp;
                cmp = a.VMax.CompareTo(b.VMax);
                return cmp != 0 ? cmp : a.UMin.CompareTo(b.UMin);
            });

            next.Clear();
            for (int i = 0; i < current.Count; i++)
            {
                TextureDemandRegion acc = current[i];
                while (i + 1 < current.Count)
                {
                    TextureDemandRegion candidate = current[i + 1];
                    if (DemandRegionAnalyzer.IsMergeableCertified(acc) && DemandRegionAnalyzer.IsMergeableCertified(candidate) &&
                        DemandRegionAnalyzer.ApproxEqual(acc.VMin, candidate.VMin) &&
                        DemandRegionAnalyzer.ApproxEqual(acc.VMax, candidate.VMax) &&
                        DemandRegionAnalyzer.ApproxEqual(acc.UMax, candidate.UMin) &&
                        TryCertifyUnion(index, acc.UMin, candidate.UMax, acc.VMin, acc.VMax, height, globalBaseAllow, options, scratch, ref stats, out TextureDemandRegion merged))
                    {
                        acc = merged;
                        i++;
                        changed = true;
                        continue;
                    }

                    break;
                }

                next.Add(acc);
            }

            (current, next) = (next, current);

            // Pass 2: vertical merges (matching UMin, UMax, contiguous V).
            current.Sort(static (a, b) =>
            {
                int cmp = a.UMin.CompareTo(b.UMin);
                if (cmp != 0) return cmp;
                cmp = a.UMax.CompareTo(b.UMax);
                return cmp != 0 ? cmp : a.VMin.CompareTo(b.VMin);
            });

            next.Clear();
            for (int i = 0; i < current.Count; i++)
            {
                TextureDemandRegion acc = current[i];
                while (i + 1 < current.Count)
                {
                    TextureDemandRegion candidate = current[i + 1];
                    if (DemandRegionAnalyzer.IsMergeableCertified(acc) && DemandRegionAnalyzer.IsMergeableCertified(candidate) &&
                        DemandRegionAnalyzer.ApproxEqual(acc.UMin, candidate.UMin) &&
                        DemandRegionAnalyzer.ApproxEqual(acc.UMax, candidate.UMax) &&
                        DemandRegionAnalyzer.ApproxEqual(acc.VMax, candidate.VMin) &&
                        TryCertifyUnion(index, acc.UMin, acc.UMax, acc.VMin, candidate.VMax, height, globalBaseAllow, options, scratch, ref stats, out TextureDemandRegion merged))
                    {
                        acc = merged;
                        i++;
                        changed = true;
                        continue;
                    }

                    break;
                }

                next.Add(acc);
            }

            (current, next) = (next, current);
        }

        return current;
    }

    internal static bool TryCertifyUnion(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double globalBaseAllow,
        DemandConstructionOptions options,
        TextureGeometryDemand.HaloScanScratch scratch,
        ref TextureGeometryDemand.AnalysisStats stats,
        out TextureDemandRegion merged)
    {
        // O(1) merge guard using precomputed SumPeaksValleys: never swallow any interior peak/valley extremum.
        if (index.ContainsOpenInteriorPeakOrValley(uMin, uMax, vMin, vMax))
        {
            merged = default;
            return false;
        }

        double absHeight = Math.Abs(height);
        double localAllow = DemandRegionAnalyzer.ComputeLocalEffectiveAllowance(index, uMin, uMax, vMin, vMax, absHeight, globalBaseAllow, options);

        if (DemandRegionAnalyzer.TryCertifyConstant(index, uMin, uMax, vMin, vMax, absHeight, localAllow, ref stats, out merged))
        {
            return true;
        }

        return DemandRegionAnalyzer.TryEvalAffineForSubdivision(index, uMin, uMax, vMin, vMax, height, localAllow, scratch, ref stats, out merged, out _, out _, out _, out _);
    }

    internal static void BuildConformingMesh(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        List<TextureDemandRegion> regions,
        out List<DemandMeshVertex> vertices,
        out List<DemandMeshTriangle> triangles,
        ref TextureGeometryDemand.AnalysisStats stats,
        bool periodicSeam = false)
    {
        var uValues = new double[regions.Count * 2];
        var vValues = new double[regions.Count * 2];
        for (int i = 0; i < regions.Count; i++)
        {
            uValues[2 * i] = regions[i].UMin;
            uValues[(2 * i) + 1] = regions[i].UMax;
            vValues[2 * i] = regions[i].VMin;
            vValues[(2 * i) + 1] = regions[i].VMax;
        }

        double[] canonicalU = ClusterCoordinates(uValues);
        double[] canonicalV = ClusterCoordinates(vValues);
        for (int i = 0; i < regions.Count; i++)
        {
            TextureDemandRegion r = regions[i];
            regions[i] = r with
            {
                UMin = SnapToCanonical(canonicalU, r.UMin),
                UMax = SnapToCanonical(canonicalU, r.UMax),
                VMin = SnapToCanonical(canonicalV, r.VMin),
                VMax = SnapToCanonical(canonicalV, r.VMax),
            };
        }

        var vertexMap = new Dictionary<(double U, double V), int>();
        var uvList = new List<(double U, double V)>();
        var byV = new Dictionary<double, List<(double U, int Index)>>();
        var byU = new Dictionary<double, List<(double V, int Index)>>();

        int GetOrAddVertex(double u, double v)
        {
            var key = (u, v);
            if (vertexMap.TryGetValue(key, out int existing))
            {
                return existing;
            }

            int idx = uvList.Count;
            vertexMap.Add(key, idx);
            uvList.Add(key);

            if (!byV.TryGetValue(v, out List<(double U, int Index)>? row))
            {
                row = new List<(double U, int Index)>();
                byV.Add(v, row);
            }

            row.Add((u, idx));

            if (!byU.TryGetValue(u, out List<(double V, int Index)>? col))
            {
                col = new List<(double V, int Index)>();
                byU.Add(u, col);
            }

            col.Add((v, idx));
            return idx;
        }

        for (int i = 0; i < regions.Count; i++)
        {
            TextureDemandRegion r = regions[i];
            GetOrAddVertex(r.UMin, r.VMin);
            GetOrAddVertex(r.UMax, r.VMin);
            GetOrAddVertex(r.UMax, r.VMax);
            GetOrAddVertex(r.UMin, r.VMax);
        }

        if (periodicSeam)
        {
            var leftVs = byU.TryGetValue(0.0, out List<(double V, int Index)>? colL) ? new List<(double V, int Index)>(colL) : null;
            var rightVs = byU.TryGetValue(1.0, out List<(double V, int Index)>? colR) ? new List<(double V, int Index)>(colR) : null;
            if (leftVs is not null)
            {
                for (int i = 0; i < leftVs.Count; i++) GetOrAddVertex(1.0, leftVs[i].V);
            }
            if (rightVs is not null)
            {
                for (int i = 0; i < rightVs.Count; i++) GetOrAddVertex(0.0, rightVs[i].V);
            }

            var botUs = byV.TryGetValue(0.0, out List<(double U, int Index)>? rowB) ? new List<(double U, int Index)>(rowB) : null;
            var topUs = byV.TryGetValue(1.0, out List<(double U, int Index)>? rowT) ? new List<(double U, int Index)>(rowT) : null;
            if (botUs is not null)
            {
                for (int i = 0; i < botUs.Count; i++) GetOrAddVertex(botUs[i].U, 1.0);
            }
            if (topUs is not null)
            {
                for (int i = 0; i < topUs.Count; i++) GetOrAddVertex(topUs[i].U, 0.0);
            }
        }

        foreach (List<(double U, int Index)> list in byV.Values)
        {
            list.Sort(static (a, b) => a.U.CompareTo(b.U));
        }

        foreach (List<(double V, int Index)> list in byU.Values)
        {
            list.Sort(static (a, b) => a.V.CompareTo(b.V));
        }

        triangles = new List<DemandMeshTriangle>(regions.Count * 2);
        var ring = new List<int>(16);

        for (int i = 0; i < regions.Count; i++)
        {
            TextureDemandRegion r = regions[i];
            ring.Clear();

            CollectSegmentVertices(byV[r.VMin], r.UMin, r.UMax, reverse: false, skipEnd: true, ring);
            CollectSegmentVertices(byU[r.UMax], r.VMin, r.VMax, reverse: false, skipEnd: true, ring);
            CollectSegmentVertices(byV[r.VMax], r.UMin, r.UMax, reverse: true, skipEnd: true, ring);
            CollectSegmentVertices(byU[r.UMin], r.VMin, r.VMax, reverse: true, skipEnd: true, ring);

            TriangulateConvexPerimeter(ring, uvList, (r.UMax - r.UMin) * (r.VMax - r.VMin), triangles);
        }

        vertices = new List<DemandMeshVertex>(uvList.Count);
        double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        for (int i = 0; i < uvList.Count; i++)
        {
            (double u, double v) = uvList[i];
            (double x, double y) = TextureGeometryMapping.TileToPhysical(placement, u, v);
            double z = 0.0;
            if (height != 0.0)
            {
                double s = field.SampleRepeatSmooth(u, v);
                stats.TextureSampleEvaluations++;
                z = height * (s - neutralShift);
            }

            vertices.Add(new DemandMeshVertex(x, y, z, u, v));
        }
    }

    internal static void TriangulateConvexPerimeter(
        List<int> ring,
        List<(double U, double V)> uvList,
        double rectArea,
        List<DemandMeshTriangle> triangles)
    {
        if (ring.Count < 3)
        {
            return;
        }

        if (ring.Count == 3)
        {
            triangles.Add(new DemandMeshTriangle(ring[0], ring[1], ring[2]));
            return;
        }

        if (ring.Count == 4)
        {
            triangles.Add(new DemandMeshTriangle(ring[0], ring[1], ring[2]));
            triangles.Add(new DemandMeshTriangle(ring[0], ring[2], ring[3]));
            return;
        }

        double areaEps = 1e-12 * Math.Max(1e-18, rectArea);
        var active = new List<int>(ring);
        int cursor = 0;
        int guard = 0;
        int maxGuard = checked(active.Count * active.Count * 2);

        while (active.Count > 3 && guard++ < maxGuard)
        {
            int m = active.Count;
            int idxPrev = (cursor + m - 1) % m;
            int idxCurr = cursor % m;
            int idxNext = (cursor + 1) % m;

            int vPrev = active[idxPrev];
            int vCurr = active[idxCurr];
            int vNext = active[idxNext];

            double cross = DemandRegionAnalyzer.Cross2D(uvList[vPrev], uvList[vCurr], uvList[vNext]);
            if (cross > areaEps)
            {
                int vPrevPrev = active[(idxPrev + m - 1) % m];
                int vNextNext = active[(idxNext + 1) % m];
                bool leavesArea =
                    Math.Abs(DemandRegionAnalyzer.Cross2D(uvList[vPrev], uvList[vNext], uvList[vPrevPrev])) > areaEps ||
                    Math.Abs(DemandRegionAnalyzer.Cross2D(uvList[vPrev], uvList[vNext], uvList[vNextNext])) > areaEps;

                if (leavesArea)
                {
                    triangles.Add(new DemandMeshTriangle(vPrev, vCurr, vNext));
                    active.RemoveAt(idxCurr);
                    cursor = idxCurr % active.Count;
                    continue;
                }
            }

            cursor = (cursor + 1) % m;
        }

        if (active.Count == 3 && DemandRegionAnalyzer.Cross2D(uvList[active[0]], uvList[active[1]], uvList[active[2]]) > areaEps)
        {
            triangles.Add(new DemandMeshTriangle(active[0], active[1], active[2]));
        }
    }


    internal static int CountInteriorSitesOnCertifiedRegions(
        IReadOnlyList<TextureDemandRegion> regions,
        IReadOnlyList<DemandMeshVertex> vertices,
        bool isTileDomain,
        double domainMinA,
        double domainMaxA,
        double domainMinB,
        double domainMaxB)
    {
        double domEpsA = 1e-10 * Math.Max(1.0, domainMaxA - domainMinA);
        double domEpsB = 1e-10 * Math.Max(1.0, domainMaxB - domainMinB);
        var interiorSites = new List<(double U, double V)>(vertices.Count);

        for (int vi = 0; vi < vertices.Count; vi++)
        {
            DemandMeshVertex v = vertices[vi];
            double coordA = isTileDomain ? v.U : v.X;
            double coordB = isTileDomain ? v.V : v.Y;

            // Outer mesh boundary vertices (including physical clip boundaries on rotated boxes) are domain constraints, not interior texture sites.
            if (coordA <= domainMinA + domEpsA || coordA >= domainMaxA - domEpsA ||
                coordB <= domainMinB + domEpsB || coordB >= domainMaxB - domEpsB)
            {
                continue;
            }

            interiorSites.Add((v.U, v.V));
        }

        if (interiorSites.Count == 0 || regions.Count == 0)
        {
            return 0;
        }

        interiorSites.Sort(static (a, b) => a.U.CompareTo(b.U));
        var counted = new bool[interiorSites.Count];
        int count = 0;

        for (int ri = 0; ri < regions.Count; ri++)
        {
            TextureDemandRegion r = regions[ri];
            if (r.Kind == TextureDemandKind.Uncertified)
            {
                continue;
            }

            double epsU = 1e-11 * Math.Max(1.0, r.UMax - r.UMin);
            double epsV = 1e-11 * Math.Max(1.0, r.VMax - r.VMin);
            double uLo = r.UMin + epsU;
            double uHi = r.UMax - epsU;
            double vLo = r.VMin + epsV;
            double vHi = r.VMax - epsV;
            if (uHi <= uLo || vHi <= vLo)
            {
                continue;
            }

            int lo = 0;
            int hi = interiorSites.Count;
            while (lo < hi)
            {
                int mid = lo + ((hi - lo) >> 1);
                if (interiorSites[mid].U <= uLo) lo = mid + 1;
                else hi = mid;
            }

            for (int k = lo; k < interiorSites.Count && interiorSites[k].U < uHi; k++)
            {
                if (!counted[k] && interiorSites[k].V > vLo && interiorSites[k].V < vHi)
                {
                    counted[k] = true;
                    count++;
                }
            }
        }

        return count;
    }

    internal static void CollectSegmentVertices(
        List<(double Coord, int Index)> sorted,
        double minCoord,
        double maxCoord,
        bool reverse,
        bool skipEnd,
        List<int> output)
    {
        int start = LowerBound(sorted, minCoord);
        int end = UpperBound(sorted, maxCoord);
        if (!reverse)
        {
            int limit = skipEnd ? end - 1 : end;
            for (int i = start; i <= limit; i++)
            {
                output.Add(sorted[i].Index);
            }
        }
        else
        {
            int limit = skipEnd ? start + 1 : start;
            for (int i = end; i >= limit; i--)
            {
                output.Add(sorted[i].Index);
            }
        }
    }

    internal static int LowerBound(List<(double Coord, int Index)> list, double target)
    {
        int lo = 0;
        int hi = list.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (list[mid].Coord < target)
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

    internal static int UpperBound(List<(double Coord, int Index)> list, double target)
    {
        int lo = 0;
        int hi = list.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (list[mid].Coord <= target)
            {
                lo = mid + 1;
            }
            else
            {
                hi = mid;
            }
        }

        return lo - 1;
    }

    internal static double[] ClusterCoordinates(double[] values)
    {
        if (values.Length == 0)
        {
            return Array.Empty<double>();
        }

        Array.Sort(values);
        var unique = new List<double>(values.Length) { values[0] };
        for (int i = 1; i < values.Length; i++)
        {
            double prev = unique[^1];
            double tol = TextureGeometryDemand.CoordClusterTolerance * Math.Max(1.0, Math.Abs(prev));
            if (Math.Abs(values[i] - prev) > tol)
            {
                unique.Add(values[i]);
            }
        }

        return unique.ToArray();
    }

    internal static double SnapToCanonical(double[] canonical, double value)
    {
        int lo = 0;
        int hi = canonical.Length - 1;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (canonical[mid] < value)
            {
                lo = mid + 1;
            }
            else
            {
                hi = mid;
            }
        }

        if (lo > 0 && Math.Abs(value - canonical[lo - 1]) < Math.Abs(canonical[lo] - value))
        {
            return canonical[lo - 1];
        }

        return canonical[lo];
    }
}
