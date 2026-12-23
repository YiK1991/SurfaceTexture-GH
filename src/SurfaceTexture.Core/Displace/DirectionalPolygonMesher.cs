using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Conforming polygon meshing and coordinate clustering helpers.</summary>
internal static class DirectionalPolygonMesher
{
    internal static void BuildConformingPolygonMesh(
        DemandFieldIndex index,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        List<DirectionalTensorGrid.BlockPolygon> polygons,
        double domainUMin,
        double domainUMax,
        double domainVMin,
        double domainVMax,
        out List<TextureDemandRegion> regions,
        out List<DemandMeshVertex> vertices,
        out List<DemandMeshTriangle> triangles,
        out int interiorCertifiedSites,
        ref DirectionalTensorGrid.DirectionalBuildStats stats,
        bool periodicBoundaries = false)
    {
        TextureField field = index.Field;

        var allU = new List<double>((polygons.Count * 8) + 2) { domainUMin, domainUMax };
        var allV = new List<double>((polygons.Count * 8) + 2) { domainVMin, domainVMax };
        for (int p = 0; p < polygons.Count; p++)
        {
            List<(double U, double V)> ring = polygons[p].Ring;
            for (int i = 0; i < ring.Count; i++)
            {
                allU.Add(ring[i].U);
                allV.Add(ring[i].V);
            }
        }

        double[] canonicalU = ClusterCoordinates(allU.ToArray(), domainUMin, domainUMax);
        double[] canonicalV = ClusterCoordinates(allV.ToArray(), domainVMin, domainVMax);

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

        var snappedRings = new List<List<int>>(polygons.Count);
        var snappedRoles = new List<List<byte>?>(polygons.Count);
        for (int p = 0; p < polygons.Count; p++)
        {
            DirectionalTensorGrid.BlockPolygon bp = polygons[p];
            List<(double U, double V)> ring = bp.Ring;
            byte[]? srcRoles = bp.RingRoles;
            var idxRing = new List<int>(ring.Count);
            var roleRing = srcRoles is not null ? new List<byte>(ring.Count) : null;

            for (int i = 0; i < ring.Count; i++)
            {
                double u = SnapToCanonical(canonicalU, ring[i].U);
                double v = SnapToCanonical(canonicalV, ring[i].V);
                int vi = GetOrAddVertex(u, v);
                if (idxRing.Count == 0 || idxRing[^1] != vi)
                {
                    idxRing.Add(vi);
                    roleRing?.Add(srcRoles![i]);
                }
                else if (roleRing is not null && srcRoles![i] == 0)
                {
                    roleRing[^1] = 0;
                }
            }

            if (idxRing.Count > 1 && idxRing[0] == idxRing[^1])
            {
                if (roleRing is not null && roleRing[^1] == 0)
                {
                    roleRing[0] = 0;
                }

                idxRing.RemoveAt(idxRing.Count - 1);
                roleRing?.RemoveAt(roleRing.Count - 1);
            }

            snappedRings.Add(idxRing);
            snappedRoles.Add(roleRing);
        }

        if (periodicBoundaries)
        {
            var leftVs = byU.TryGetValue(domainUMin, out List<(double V, int Index)>? colL) ? new List<(double V, int Index)>(colL) : null;
            var rightVs = byU.TryGetValue(domainUMax, out List<(double V, int Index)>? colR) ? new List<(double V, int Index)>(colR) : null;
            if (leftVs is not null)
            {
                for (int i = 0; i < leftVs.Count; i++) GetOrAddVertex(domainUMax, leftVs[i].V);
            }
            if (rightVs is not null)
            {
                for (int i = 0; i < rightVs.Count; i++) GetOrAddVertex(domainUMin, rightVs[i].V);
            }

            var botUs = byV.TryGetValue(domainVMin, out List<(double U, int Index)>? rowB) ? new List<(double U, int Index)>(rowB) : null;
            var topUs = byV.TryGetValue(domainVMax, out List<(double U, int Index)>? rowT) ? new List<(double U, int Index)>(rowT) : null;
            if (botUs is not null)
            {
                for (int i = 0; i < botUs.Count; i++) GetOrAddVertex(botUs[i].U, domainVMax);
            }
            if (topUs is not null)
            {
                for (int i = 0; i < topUs.Count; i++) GetOrAddVertex(topUs[i].U, domainVMin);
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

        // First collect all vertices cleanly before evaluating sample heights on them.
        triangles = new List<DemandMeshTriangle>(polygons.Count * 4);
        regions = new List<TextureDemandRegion>(polygons.Count);
        var polygonTriRanges = new (int Start, int Count, bool HadTJunction)[polygons.Count];
        var reconciled = new List<int>(32);
        var reconciledRoles = new List<byte>(32);
        double domainArea = (domainUMax - domainUMin) * (domainVMax - domainVMin);

        for (int p = 0; p < polygons.Count; p++)
        {
            List<int> ring = snappedRings[p];
            List<byte>? srcRoles = snappedRoles[p];
            if (ring.Count < 3)
            {
                polygonTriRanges[p] = (triangles.Count, 0, false);
                continue;
            }

            reconciled.Clear();
            reconciledRoles.Clear();
            for (int i = 0; i < ring.Count; i++)
            {
                int aIdx = ring[i];
                int bIdx = ring[(i + 1) % ring.Count];
                reconciled.Add(aIdx);
                if (srcRoles is not null) reconciledRoles.Add(srcRoles[i]);

                (double au, double av) = uvList[aIdx];
                (double bu, double bv) = uvList[bIdx];

                if (av == bv && au != bu && byV.TryGetValue(av, out List<(double U, int Index)>? row))
                {
                    int before = reconciled.Count;
                    InsertInteriorEdgeVertices(row, au, bu, reconciled);
                    if (srcRoles is not null)
                    {
                        for (int k = before; k < reconciled.Count; k++) reconciledRoles.Add(0);
                    }
                }
                else if (au == bu && av != bv && byU.TryGetValue(au, out List<(double V, int Index)>? col))
                {
                    int before = reconciled.Count;
                    InsertInteriorEdgeVertices(col, av, bv, reconciled);
                    if (srcRoles is not null)
                    {
                        for (int k = before; k < reconciled.Count; k++) reconciledRoles.Add(0);
                    }
                }
            }

            bool hadTJunction = reconciled.Count > ring.Count;
            int triStart = triangles.Count;
            DirectionalPolygonTriangulator.TriangulateSimplePolygon(
                reconciled,
                srcRoles is not null ? reconciledRoles : null,
                uvList,
                field.Width,
                field.Height,
                domainArea,
                triangles);
            polygonTriRanges[p] = (triStart, triangles.Count - triStart, hadTJunction);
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
                stats.SampleEvaluations++;
                z = height * (s - neutralShift);
            }

            vertices.Add(new DemandMeshVertex(x, y, z, u, v));
        }

        // Compute honest triangle-interior ObservedResidualMm and build final DemandRegions.
        double absHeight = Math.Abs(height);
        for (int p = 0; p < polygons.Count; p++)
        {
            DirectionalTensorGrid.BlockPolygon bp = polygons[p];
            (int tStart, int tCount, bool hadTJunction) = polygonTriRanges[p];
            if (tCount <= 0) continue;

            double minU = double.PositiveInfinity;
            double maxU = double.NegativeInfinity;
            double minV = double.PositiveInfinity;
            double maxV = double.NegativeInfinity;
            double triObs = bp.ObservedResidualMm;

            for (int t = 0; t < tCount; t++)
            {
                DemandMeshTriangle tri = triangles[tStart + t];
                DemandMeshVertex a = vertices[tri.A];
                DemandMeshVertex b = vertices[tri.B];
                DemandMeshVertex c = vertices[tri.C];

                minU = Math.Min(minU, Math.Min(a.U, Math.Min(b.U, c.U)));
                maxU = Math.Max(maxU, Math.Max(a.U, Math.Max(b.U, c.U)));
                minV = Math.Min(minV, Math.Min(a.V, Math.Min(b.V, c.V)));
                maxV = Math.Max(maxV, Math.Max(a.V, Math.Max(b.V, c.V)));

                if ((!bp.IsAxisAligned || hadTJunction) && height != 0.0)
                {
                    double cU = (a.U + b.U + c.U) / 3.0;
                    double cV = (a.V + b.V + c.V) / 3.0;
                    double zMeshC = (a.Z + b.Z + c.Z) / 3.0;
                    double zRealC = height * (field.SampleRepeatSmooth(cU, cV) - neutralShift);
                    stats.SampleEvaluations++;
                    double e = Math.Abs(zMeshC - zRealC);
                    if (e > triObs) triObs = e;
                }
            }

            TextureDemandKind finalKind = bp.Kind;
            double finalCert = bp.CertifiedBoundMm;
            double finalUnres = bp.UnresolvedDemandMm;

            if (hadTJunction && finalKind == TextureDemandKind.LocalPolynomial && double.IsFinite(finalCert))
            {
                // T-junction vertices along a strip edge can create sub-chords whose 1D deviation reaches up to 2x
                // the full-strip chord bound by the triangle inequality.
                finalCert *= 2.0;
            }

            if (finalKind == TextureDemandKind.Uncertified)
            {
                if (triObs > finalUnres)
                {
                    finalUnres = triObs;
                }
            }
            else if (triObs > finalCert + 1e-12)
            {
                // Maintain invariant CertifiedBoundMm >= ObservedResidualMm without ever understating residual.
                finalKind = TextureDemandKind.Uncertified;
                finalCert = double.NaN;
                finalUnres = Math.Max(triObs, absHeight * 1e-12);
            }

            regions.Add(new TextureDemandRegion(minU, maxU, minV, maxV, finalKind, finalCert, triObs, finalUnres));
        }

        // Count interior texture sites strictly inside certified region polygons in O(R log V).
        interiorCertifiedSites = 0;
        double domEpsU = 1e-10 * Math.Max(1.0, domainUMax - domainUMin);
        double domEpsV = 1e-10 * Math.Max(1.0, domainVMax - domainVMin);
        var interiorVerts = new List<(double U, double V)>(vertices.Count);
        for (int vi = 0; vi < vertices.Count; vi++)
        {
            DemandMeshVertex v = vertices[vi];
            if (v.U <= domainUMin + domEpsU || v.U >= domainUMax - domEpsU ||
                v.V <= domainVMin + domEpsV || v.V >= domainVMax - domEpsV)
            {
                continue;
            }

            interiorVerts.Add((v.U, v.V));
        }

        if (interiorVerts.Count > 0)
        {
            interiorVerts.Sort(static (x, y) => x.U.CompareTo(y.U));
            var counted = new bool[interiorVerts.Count];
            int pIdx = 0;
            for (int p = 0; p < polygons.Count; p++)
            {
                if (polygonTriRanges[p].Count <= 0) continue;
                TextureDemandRegion r = regions[pIdx++];
                if (r.Kind == TextureDemandKind.Uncertified) continue;

                double epsU = 1e-11 * Math.Max(1.0, r.UMax - r.UMin);
                double epsV = 1e-11 * Math.Max(1.0, r.VMax - r.VMin);
                double uLo = r.UMin + epsU;
                double uHi = r.UMax - epsU;
                if (uHi <= uLo) continue;

                int lo = 0;
                int hi = interiorVerts.Count;
                while (lo < hi)
                {
                    int mid = lo + ((hi - lo) >> 1);
                    if (interiorVerts[mid].U <= uLo) lo = mid + 1;
                    else hi = mid;
                }

                for (int k = lo; k < interiorVerts.Count && interiorVerts[k].U < uHi; k++)
                {
                    if (counted[k]) continue;
                    double vCoord = interiorVerts[k].V;
                    if (vCoord > r.VMin + epsV && vCoord < r.VMax - epsV &&
                        (polygons[p].IsAxisAligned || DirectionalPolygonTriangulator.IsStrictlyInsidePolygon(polygons[p].Ring, interiorVerts[k].U, vCoord)))
                    {
                        counted[k] = true;
                        interiorCertifiedSites++;
                    }
                }
            }
        }
    }

    private static void InsertInteriorEdgeVertices(
        List<(double Coord, int Index)> sorted,
        double fromCoord,
        double toCoord,
        List<int> output)
    {
        bool forward = toCoord > fromCoord;
        double minC = forward ? fromCoord : toCoord;
        double maxC = forward ? toCoord : fromCoord;

        int lo = 0;
        int hi = sorted.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (sorted[mid].Coord <= minC) lo = mid + 1;
            else hi = mid;
        }

        int start = lo;
        lo = start;
        hi = sorted.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (sorted[mid].Coord < maxC) lo = mid + 1;
            else hi = mid;
        }

        int end = lo - 1;
        if (end < start) return;

        if (forward)
        {
            for (int i = start; i <= end; i++)
            {
                output.Add(sorted[i].Index);
            }
        }
        else
        {
            for (int i = end; i >= start; i--)
            {
                output.Add(sorted[i].Index);
            }
        }
    }


    internal static double[] ClusterCoordinates(double[] values, double exactMin, double exactMax)
    {
        if (values.Length == 0) return Array.Empty<double>();
        double tolMin = DirectionalTensorGrid.CoordClusterTolerance * Math.Max(1.0, Math.Abs(exactMin));
        double tolMax = DirectionalTensorGrid.CoordClusterTolerance * Math.Max(1.0, Math.Abs(exactMax));
        for (int i = 0; i < values.Length; i++)
        {
            if (Math.Abs(values[i] - exactMin) <= tolMin)
            {
                values[i] = exactMin;
            }
            else if (Math.Abs(values[i] - exactMax) <= tolMax)
            {
                values[i] = exactMax;
            }
        }

        Array.Sort(values);
        var unique = new List<double>(values.Length) { values[0] };
        for (int i = 1; i < values.Length; i++)
        {
            double prev = unique[^1];
            double tol = DirectionalTensorGrid.CoordClusterTolerance * Math.Max(1.0, Math.Abs(prev));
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
            if (canonical[mid] < value) lo = mid + 1;
            else hi = mid;
        }

        if (lo > 0 && Math.Abs(value - canonical[lo - 1]) < Math.Abs(canonical[lo] - value))
        {
            return canonical[lo - 1];
        }

        return canonical[lo];
    }

    internal static double Cross2D((double U, double V) a, (double U, double V) b, (double U, double V) c) =>
        ((b.U - a.U) * (c.V - a.V)) - ((b.V - a.V) * (c.U - a.U));

    internal static int WrapIndex(long index, int length)
    {
        long wrapped = index % length;
        return (int)(wrapped < 0 ? wrapped + length : wrapped);
    }
}
