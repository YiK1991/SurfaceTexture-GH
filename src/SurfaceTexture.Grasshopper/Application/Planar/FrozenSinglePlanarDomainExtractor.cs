using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Extracts exact single-domain planar definitions from a <see cref="FrozenMeshSource"/>.</summary>
internal static class FrozenSinglePlanarDomainExtractor
{
    internal static bool TryExtract(
        FrozenMeshSource source,
        in SpatialProjectionPlacement placement,
        out FrozenPlanarDomain domain)
    {
        domain = default;
        if (source.DomainCount != 1 || source.PlanarChartDomainCount != 1 || source.Domains[0] is not { } dom ||
            source.FacetVertices.Length == 0 || source.Positions.Length < 3 ||
            source.OriginalVertexSplitCount != source.OriginalInputVertexCount)
        {
            return false;
        }

        for (int f = 0; f < source.FacetSourceFace.Length; f++)
        {
            if (source.FacetSourceFace[f] != 0)
            {
                return false;
            }
        }

        // Exact coplanarity and constant oriented normal to numerical roundoff (never flatten shallow bends).
        double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
        for (int v = 0; v < source.Positions.Length; v++)
        {
            Point3d p = source.Positions[v];
            if (!p.IsValid || !double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z))
            {
                return false;
            }

            if (p.X < minX) minX = p.X;
            if (p.X > maxX) maxX = p.X;
            if (p.Y < minY) minY = p.Y;
            if (p.Y > maxY) maxY = p.Y;
            if (p.Z < minZ) minZ = p.Z;
            if (p.Z > maxZ) maxZ = p.Z;
        }

        double dxBox = maxX - minX;
        double dyBox = maxY - minY;
        double dzBox = maxZ - minZ;
        double diag = Math.Sqrt((dxBox * dxBox) + (dyBox * dyBox) + (dzBox * dzBox));
        if (!double.IsFinite(diag) || !(diag > 1e-6))
        {
            return false;
        }

        (int f0A, int f0B, int f0C) = source.FacetVertices[0];
        Vector3d n0 = Vector3d.CrossProduct(source.Positions[f0B] - source.Positions[f0A], source.Positions[f0C] - source.Positions[f0A]);
        if (!FrozenMeshSource.TryUnitize(ref n0) || Vector3d.Multiply(n0, dom.Normal) < 1.0 - 1e-10)
        {
            return false;
        }

        Point3d pRef = source.Positions[f0A];
        double planeDistTol = Math.Max(1e-9, 1e-8 * diag);
        for (int v = 0; v < source.Positions.Length; v++)
        {
            if (Math.Abs(Vector3d.Multiply(source.Positions[v] - pRef, n0)) > planeDistTol)
            {
                return false;
            }
        }

        for (int f = 0; f < source.FacetVertices.Length; f++)
        {
            (int va, int vb, int vc) = source.FacetVertices[f];
            Vector3d nf = Vector3d.CrossProduct(source.Positions[vb] - source.Positions[va], source.Positions[vc] - source.Positions[va]);
            if (!FrozenMeshSource.TryUnitize(ref nf) || Vector3d.Multiply(nf, n0) < 1.0 - 1e-10)
            {
                return false;
            }
        }

        // Match SpatialProjection.TryProject axis and mirror-sign rules verbatim.
        if (!TryBuildFrozenDomainForAxis(
                placement,
                domainId: 0,
                origin: dom.Origin,
                axisU: dom.AxisU,
                axisV: dom.AxisV,
                normal: n0,
                referencePoint: pRef,
                sourceFacetCount: source.FacetVertices.Length,
                out FrozenPlanarDomain candidate))
        {
            return false;
        }

        var chartPts = new (double A, double B)[source.Positions.Length];
        double aMin = double.PositiveInfinity, aMax = double.NegativeInfinity;
        double bMin = double.PositiveInfinity, bMax = double.NegativeInfinity;
        for (int v = 0; v < source.Positions.Length; v++)
        {
            (double a, double b) = candidate.ChartFromWorld(placement, source.Positions[v]);
            chartPts[v] = (a, b);
            if (a < aMin) aMin = a;
            if (a > aMax) aMax = a;
            if (b < bMin) bMin = b;
            if (b > bMax) bMax = b;
        }

        double spanA = aMax - aMin;
        double spanB = bMax - bMin;
        if (!(spanA > 1e-6) || !(spanB > 1e-6))
        {
            return false;
        }

        // Verify oriented manifold surface, consistent 2D triangle sign, and single connected facet component.
        var edgeMap = new Dictionary<ulong, (int Count, int FirstA, int FirstB, int Tri0, int Tri1)>(source.FacetVertices.Length * 2);
        var triAdj = new List<int>[source.FacetVertices.Length];
        int expectedOrientationSign = 0;
        double totalTriArea = 0.0;
        for (int f = 0; f < source.FacetVertices.Length; f++)
        {
            triAdj[f] = new List<int>(3);
            (int va, int vb, int vc) = source.FacetVertices[f];
            (double a0, double b0) = chartPts[va];
            (double a1, double b1) = chartPts[vb];
            (double a2, double b2) = chartPts[vc];
            double cross = ((a1 - a0) * (b2 - b0)) - ((b1 - b0) * (a2 - a0));
            if (!double.IsFinite(cross) || Math.Abs(cross) <= 1e-12)
            {
                return false;
            }

            int sign = cross > 0.0 ? 1 : -1;
            if (expectedOrientationSign == 0)
            {
                expectedOrientationSign = sign;
            }
            else if (sign != expectedOrientationSign)
            {
                return false;
            }

            totalTriArea += 0.5 * Math.Abs(cross);

            bool AddHalfEdge(int eA, int eB)
            {
                ulong key = FrozenMeshSource.CanonicalKey(eA, eB);
                if (!edgeMap.TryGetValue(key, out var rec))
                {
                    edgeMap[key] = (1, eA, eB, f, -1);
                    return true;
                }

                if (rec.Count != 1 || rec.FirstA != eB || rec.FirstB != eA)
                {
                    return false;
                }

                edgeMap[key] = (2, rec.FirstA, rec.FirstB, rec.Tri0, f);
                triAdj[rec.Tri0].Add(f);
                triAdj[f].Add(rec.Tri0);
                return true;
            }

            if (!AddHalfEdge(va, vb) || !AddHalfEdge(vb, vc) || !AddHalfEdge(vc, va))
            {
                return false;
            }
        }

        // Single connected facet component.
        var visited = new bool[source.FacetVertices.Length];
        var queue = new Queue<int>(source.FacetVertices.Length);
        visited[0] = true;
        queue.Enqueue(0);
        int visitedCount = 0;
        while (queue.Count > 0)
        {
            int cur = queue.Dequeue();
            visitedCount++;
            foreach (int nxt in triAdj[cur])
            {
                if (!visited[nxt])
                {
                    visited[nxt] = true;
                    queue.Enqueue(nxt);
                }
            }
        }

        if (visitedCount != source.FacetVertices.Length)
        {
            return false;
        }

        // Extract all simple closed naked boundary cycles (degree-1 in/out vertices; rejects pinch vertices).
        var boundaryNext = new Dictionary<int, int>();
        var boundaryIncoming = new HashSet<int>();
        foreach (var kv in edgeMap)
        {
            var rec = kv.Value;
            if (rec.Count != 1)
            {
                continue;
            }

            if (boundaryNext.ContainsKey(rec.FirstA) || !boundaryIncoming.Add(rec.FirstB))
            {
                return false;
            }

            boundaryNext[rec.FirstA] = rec.FirstB;
        }

        if (boundaryNext.Count < 3 || boundaryNext.Count != boundaryIncoming.Count)
        {
            return false;
        }

        double edgeTol = Math.Max(1e-9, 1e-7 * Math.Max(spanA, spanB));
        double minLoopArea = Math.Max(1e-12, 1e-12 * diag * diag);
        var simplifiedLoops = new List<((double A, double B)[] Loop, double SignedArea)>(2);
        var visitedBoundary = new HashSet<int>(boundaryNext.Count);

        foreach (int seedV in boundaryNext.Keys)
        {
            if (!visitedBoundary.Add(seedV))
            {
                continue;
            }

            var pts = new List<(double A, double B)>(16) { chartPts[seedV] };
            int cur = boundaryNext[seedV];
            int guard = 0;
            while (cur != seedV)
            {
                if (!visitedBoundary.Add(cur) || ++guard > boundaryNext.Count || !boundaryNext.TryGetValue(cur, out int nxt))
                {
                    return false;
                }

                pts.Add(chartPts[cur]);
                cur = nxt;
            }

            if (pts.Count < 3)
            {
                return false;
            }

            // O(N) removal of strictly collinear interior stations so sparse & dense triangulations produce identical loops.
            int cursor = 0;
            int cleanChecks = 0;
            while (pts.Count >= 4 && cleanChecks < pts.Count)
            {
                int count = pts.Count;
                (double pa, double pb) = pts[(cursor - 1 + count) % count];
                (double ca, double cb) = pts[cursor];
                (double na, double nb) = pts[(cursor + 1) % count];
                double dxa = na - pa;
                double dxb = nb - pb;
                double chord = Math.Sqrt((dxa * dxa) + (dxb * dxb));
                if (chord <= 1e-12)
                {
                    return false;
                }

                double perpDist = Math.Abs(((ca - pa) * dxb) - ((cb - pb) * dxa)) / chord;
                double forwardDot = ((ca - pa) * (na - ca)) + ((cb - pb) * (nb - cb));
                if (perpDist <= edgeTol && forwardDot > 0.0)
                {
                    pts.RemoveAt(cursor);
                    cursor = pts.Count == 0 ? 0 : cursor % pts.Count;
                    cleanChecks = 0;
                }
                else
                {
                    cursor = (cursor + 1) % count;
                    cleanChecks++;
                }
            }

            if (pts.Count < 3)
            {
                return false;
            }

            (double A, double B)[] arr = pts.ToArray();
            double area = ConformalPolygonClip2D.ComputeSignedArea2D(arr);
            if (!double.IsFinite(area) || Math.Abs(area) <= minLoopArea)
            {
                return false;
            }

            simplifiedLoops.Add((arr, area));
        }

        if (simplifiedLoops.Count == 0)
        {
            return false;
        }

        int outerIdx = 0;
        double outerAbsArea = Math.Abs(simplifiedLoops[0].SignedArea);
        for (int li = 1; li < simplifiedLoops.Count; li++)
        {
            double absArea = Math.Abs(simplifiedLoops[li].SignedArea);
            if (absArea > outerAbsArea)
            {
                outerAbsArea = absArea;
                outerIdx = li;
            }
        }

        (double A, double B)[] outerLoop = simplifiedLoops[outerIdx].Loop;
        if (simplifiedLoops[outerIdx].SignedArea < 0.0)
        {
            Array.Reverse(outerLoop);
        }

        var holeList = new List<(double A, double B)[]>(Math.Max(0, simplifiedLoops.Count - 1));
        double sumHoleAbsArea = 0.0;
        for (int li = 0; li < simplifiedLoops.Count; li++)
        {
            if (li == outerIdx)
            {
                continue;
            }

            (double A, double B)[] hole = simplifiedLoops[li].Loop;
            double holeSignedArea = simplifiedLoops[li].SignedArea;
            double holeAbsArea = Math.Abs(holeSignedArea);
            if (holeAbsArea >= outerAbsArea * (1.0 - 1e-9))
            {
                return false;
            }

            if (holeSignedArea > 0.0)
            {
                Array.Reverse(hole);
            }

            for (int hi = 0; hi < hole.Length; hi++)
            {
                if (!ConformalPolygonClip2D.IsPointInPolygonWithHoles(hole[hi].A, hole[hi].B, outerLoop, null))
                {
                    return false;
                }
            }

            sumHoleAbsArea += holeAbsArea;
            holeList.Add(hole);
        }

        double netExpectedArea = outerAbsArea - sumHoleAbsArea;
        double areaTol = Math.Max(1e-9, 1e-6 * outerAbsArea);
        if (!(netExpectedArea > areaTol) || Math.Abs(totalTriArea - netExpectedArea) > areaTol)
        {
            return false;
        }

        bool isExactRectangle = false;
        if (holeList.Count == 0 && outerLoop.Length == 4 &&
            Math.Abs(outerAbsArea - (spanA * spanB)) <= areaTol)
        {
            int matchedMask = 0;
            var cornerKinds = new int[4];
            bool allCorners = true;
            for (int i = 0; i < 4; i++)
            {
                (double a, double b) = outerLoop[i];
                bool atAMin = Math.Abs(a - aMin) <= edgeTol;
                bool atAMax = Math.Abs(a - aMax) <= edgeTol;
                bool atBMin = Math.Abs(b - bMin) <= edgeTol;
                bool atBMax = Math.Abs(b - bMax) <= edgeTol;
                int bit;
                if (atAMin && atBMin) bit = 0;
                else if (atAMax && atBMin) bit = 1;
                else if (atAMax && atBMax) bit = 2;
                else if (atAMin && atBMax) bit = 3;
                else { allCorners = false; break; }

                matchedMask |= 1 << bit;
                cornerKinds[i] = bit;
            }

            if (allCorners && matchedMask == 0b1111)
            {
                bool adjacentSides = true;
                for (int i = 0; i < 4; i++)
                {
                    if (((cornerKinds[i] ^ cornerKinds[(i + 1) & 3]) & 1) == 0)
                    {
                        adjacentSides = false;
                        break;
                    }
                }

                isExactRectangle = adjacentSides;
            }
        }

        domain = candidate with
        {
            AMin = aMin,
            AMax = aMax,
            BMin = bMin,
            BMax = bMax,
            IsExactRectangle = isExactRectangle,
            OuterLoopChart = outerLoop,
            HoleLoopsChart = holeList.Count == 0 ? Array.Empty<(double A, double B)[]>() : holeList.ToArray(),
        };
        return true;
    }

    internal static bool TryBuildFrozenDomainForAxis(
        in SpatialProjectionPlacement placement,
        int domainId,
        Point3d origin,
        Vector3d axisU,
        Vector3d axisV,
        Vector3d normal,
        Point3d referencePoint,
        int sourceFacetCount,
        out FrozenPlanarDomain candidate)
    {
        candidate = default;
        if (!SpatialProjection.TryWorldToLocalNormal(
                placement, normal.X, normal.Y, normal.Z,
                out double localNx, out double localNy, out double localNz))
        {
            return false;
        }

        double maxAbs = Math.Max(Math.Abs(localNx), Math.Max(Math.Abs(localNy), Math.Abs(localNz)));
        if (!double.IsFinite(maxAbs) || maxAbs < SpatialProjection.AxisAlignmentMinDot)
        {
            return false;
        }

        double dOriginX = referencePoint.X - placement.OriginX;
        double dOriginY = referencePoint.Y - placement.OriginY;
        double dOriginZ = referencePoint.Z - placement.OriginZ;
        double planeOffsetD = (dOriginX * normal.X) + (dOriginY * normal.Y) + (dOriginZ * normal.Z);

        SpatialProjection.ClassifyDominantAxis(localNx, localNy, localNz, out PrincipalAxis axis, out double mirrorSign);
        double planeCoord = axis switch
        {
            PrincipalAxis.XY => SpatialProjection.Dot(dOriginX, dOriginY, dOriginZ, placement.ZAxisX, placement.ZAxisY, placement.ZAxisZ),
            PrincipalAxis.XZ => SpatialProjection.Dot(dOriginX, dOriginY, dOriginZ, placement.YAxisX, placement.YAxisY, placement.YAxisZ),
            _ => SpatialProjection.Dot(dOriginX, dOriginY, dOriginZ, placement.XAxisX, placement.XAxisY, placement.XAxisZ),
        };

        candidate = new FrozenPlanarDomain(
            DomainId: domainId,
            Origin: origin,
            AxisU: axisU,
            AxisV: axisV,
            Normal: normal,
            Axis: axis,
            MirrorSign: mirrorSign,
            PlaneCoordinateInPlacement: planeCoord,
            LocalNx: localNx,
            LocalNy: localNy,
            LocalNz: localNz,
            PlaneOffsetD: planeOffsetD,
            AMin: 0.0,
            AMax: 0.0,
            BMin: 0.0,
            BMax: 0.0,
            SourceFacetCount: sourceFacetCount,
            IsExactRectangle: false,
            OuterLoopChart: Array.Empty<(double A, double B)>(),
            HoleLoopsChart: Array.Empty<(double A, double B)[]>());
        return true;
    }

}
