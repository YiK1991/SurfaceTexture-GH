using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Shared crease station synchronization, near-station snapping, and missing-station edge splitting.
/// </summary>
internal static class PlanarCreaseStationSynchronizer
{
    internal static bool TrySynchronizeSharedEdgeStations(
        PlanarBrepTopology topology,
        AlignedPlaneMapping[] mappings,
        List<(Point3d P0, Point2d SurfaceUv)>[] vertsByFace,
        List<(int A, int B, int C)>[] trisByFace,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>[] segsByFace) =>
        TrySynchronizeSharedEdgeStationsCore(
            topology, mappings, vertsByFace, trisByFace, segsByFace,
            preservedByFace: null, tiltedByFace: null);

    internal static bool TrySynchronizeSharedEdgeStationsCore(
        PlanarBrepTopology topology,
        AlignedPlaneMapping[] mappings,
        List<(Point3d P0, Point2d SurfaceUv)>[] vertsByFace,
        List<(int A, int B, int C)>[] trisByFace,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>[] segsByFace,
        List<bool>[]? preservedByFace,
        List<TiltedTriangleAssessment>?[]? tiltedByFace)
    {
        int faceCount = topology.Faces.Length;
        var boundaryTriByEdgePerFace = new Dictionary<(int Lo, int Hi), int>[faceCount];
        for (int fi = 0; fi < faceCount; fi++)
        {
            List<(int A, int B, int C)> tris = trisByFace[fi];
            var edgeCounts = new Dictionary<(int Lo, int Hi), (int Count, int LastTri)>(tris.Count * 2);
            for (int ti = 0; ti < tris.Count; ti++)
            {
                (int a, int b, int c) = tris[ti];
                RecordTriEdge(edgeCounts, CanonicalBoundaryEdgeSeg.CanonicalEdge(a, b), ti);
                RecordTriEdge(edgeCounts, CanonicalBoundaryEdgeSeg.CanonicalEdge(b, c), ti);
                RecordTriEdge(edgeCounts, CanonicalBoundaryEdgeSeg.CanonicalEdge(c, a), ti);
            }

            var bMap = new Dictionary<(int Lo, int Hi), int>();
            foreach (KeyValuePair<(int Lo, int Hi), (int Count, int LastTri)> kvp in edgeCounts)
            {
                if (kvp.Value.Count == 1) bMap[kvp.Key] = kvp.Value.LastTri;
            }

            boundaryTriByEdgePerFace[fi] = bMap;
        }

        int totalSeamTris = WholeItemTriangleBudget.SumTriangles(trisByFace);
        for (int ei = 0; ei < topology.Edges.Length; ei++)
        {
            PlanarBrepEdgeInfo edge = topology.Edges[ei];
            if (edge.AdjacentFaceIndices.Length != 2) continue;

            int f0 = edge.AdjacentFaceIndices[0];
            int f1 = edge.AdjacentFaceIndices[1];

            // Snap cross-face interior stations separated by <= 4 * maxF32Ulp / length without collapsing
            // valid same-face half-segments down to 2 * maxF32Ulp.
            TrySnapNearStationsAcrossFaces(
                ei, edge,
                topology.Faces[f1].Domain, mappings[f1],
                vertsByFace[f0], segsByFace[f0],
                vertsByFace[f1], trisByFace[f1], segsByFace[f1],
                preservedByFace?[f1], tiltedByFace?[f1]);

            var rawUnion = new List<(double S, Point3d Q)>();
            CollectFaceEdgeStations(f0, ei, vertsByFace[f0], segsByFace[f0], rawUnion);
            CollectFaceEdgeStations(f1, ei, vertsByFace[f1], segsByFace[f1], rawUnion);
            if (rawUnion.Count < 2) return false;

            rawUnion.Sort(static (a, b) => a.S.CompareTo(b.S));
            var unionStations = new List<(double S, Point3d Q)>(rawUnion.Count);
            for (int i = 0; i < rawUnion.Count; i++)
            {
                (double s, Point3d q) = rawUnion[i];
                if (unionStations.Count > 0 && Math.Abs(s - unionStations[^1].S) <= 1e-12)
                {
                    continue;
                }

                unionStations.Add((s, q));
            }

            for (int ai = 0; ai < 2; ai++)
            {
                int fi = edge.AdjacentFaceIndices[ai];
                int beforeFaceTris = trisByFace[fi].Count;
                int faceTriBudget = WholeItemTriangleBudget.DefaultWholeItemMaxTriangles - (totalSeamTris - beforeFaceTris);
                if (faceTriBudget < beforeFaceTris ||
                    !SplitMissingEdgeStationsOnFace(
                        faceTriBudget, ei, topology.Faces[fi].Domain, mappings[fi],
                        unionStations, vertsByFace[fi], trisByFace[fi],
                        segsByFace[fi], boundaryTriByEdgePerFace[fi],
                        preservedByFace?[fi], tiltedByFace?[fi]))
                {
                    return false;
                }

                totalSeamTris += trisByFace[fi].Count - beforeFaceTris;
            }

            // Both faces now hold the same station SET, but each face kept its own 64-bit Point3d for it. When
            // the two doubles differ by one ULP (1.776e-15 mm) Rhino's double-precision Mesh.TopologyVertices
            // compares exact doubles and splits that station into two TopologyVertices, leaving a naked spike and
            // rejecting the whole closed Box. Rewrite every touching face's endpoint onto the single union Point3d
            // so all faces share one bit-identical coordinate. Endpoints are anchored to the shared edge corner
            // points so the three faces meeting at a Box corner also agree exactly.
            for (int ai = 0; ai < 2; ai++)
            {
                int fi = edge.AdjacentFaceIndices[ai];
                CanonicalizeFaceEdgeStationsToUnion(
                    ei, edge, unionStations, vertsByFace[fi], segsByFace[fi]);
            }
        }

        return true;

        static void RecordTriEdge(
            Dictionary<(int Lo, int Hi), (int Count, int LastTri)> map,
            (int Lo, int Hi) key,
            int ti)
        {
            map[key] = map.TryGetValue(key, out (int Count, int LastTri) curr)
                ? (curr.Count + 1, ti)
                : (1, ti);
        }

        static void CollectFaceEdgeStations(
            int _,
            int targetEdge,
            List<(Point3d P0, Point2d SurfaceUv)> verts,
            Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> segs,
            List<(double S, Point3d Q)> output)
        {
            foreach (KeyValuePair<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> kvp in segs)
            {
                if (kvp.Value.EdgeIndex != targetEdge) continue;

                output.Add((kvp.Value.SLo, verts[kvp.Key.Lo].P0));
                output.Add((kvp.Value.SHi, verts[kvp.Key.Hi].P0));
            }
        }
    }

    private static void TrySnapNearStationsAcrossFaces(
        int edgeIndex,
        in PlanarBrepEdgeInfo edge,
        in UntrimmedPlanarSourceDomain targetDomain,
        in AlignedPlaneMapping targetMapping,
        List<(Point3d P0, Point2d SurfaceUv)> refVerts,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> refSegs,
        List<(Point3d P0, Point2d SurfaceUv)> targetVerts,
        List<(int A, int B, int C)> targetTris,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> targetSegs,
        List<bool>? targetPreserved,
        List<TiltedTriangleAssessment>? targetTilted)
    {
        if (!(edge.TotalLength > 0.0))
        {
            return;
        }

        double worldTol = PlanarEdgeStationPlanner.ComputeNormalizedEdgeFloat32Tol(edge, edge.BasePoints3d, 4.0);
        double sSnapTol = worldTol / edge.TotalLength;
        if (!(sSnapTol > 1e-12))
        {
            return;
        }

        var refStations = new List<(double S, Point3d Q)>();
        foreach (KeyValuePair<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> kvp in refSegs)
        {
            if (kvp.Value.EdgeIndex != edgeIndex) continue;
            refStations.Add((kvp.Value.SLo, refVerts[kvp.Key.Lo].P0));
            refStations.Add((kvp.Value.SHi, refVerts[kvp.Key.Hi].P0));
        }

        if (refStations.Count < 2)
        {
            return;
        }

        refStations.Sort(static (a, b) => a.S.CompareTo(b.S));

        var orderedTargetSegs = new List<(int StartV, double StartS, int EndV, double EndS)>();
        foreach (KeyValuePair<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> kvp in targetSegs)
        {
            if (kvp.Value.EdgeIndex != edgeIndex) continue;
            int lo = kvp.Key.Lo;
            int hi = kvp.Key.Hi;
            double sLo = kvp.Value.SLo;
            double sHi = kvp.Value.SHi;
            orderedTargetSegs.Add(sLo <= sHi ? (lo, sLo, hi, sHi) : (hi, sHi, lo, sLo));
        }

        if (orderedTargetSegs.Count < 2)
        {
            return;
        }

        orderedTargetSegs.Sort(static (a, b) => a.StartS.CompareTo(b.StartS));

        List<int>[]? vertTris = null;
        HashSet<(float X, float Y, float Z)>? float32Verts = null;
        double uMin = targetDomain.DomainU.Min, uMax = targetDomain.DomainU.Max;
        double vMin = targetDomain.DomainV.Min, vMax = targetDomain.DomainV.Max;

        for (int i = 0; i < orderedTargetSegs.Count - 1; i++)
        {
            var left = orderedTargetSegs[i];
            var right = orderedTargetSegs[i + 1];
            if (left.EndV != right.StartV || Math.Abs(left.EndS - right.StartS) > 1e-12)
            {
                continue;
            }

            int vert = left.EndV;
            double sCurr = left.EndS;
            double sPrev = left.StartS;
            double sNext = right.EndS;

            int bestIdx = FindNearestFirstStationIndex(refStations, sCurr);
            double bestS0 = refStations[bestIdx].S;
            Point3d bestQ0 = refStations[bestIdx].Q;
            double bestDiff = Math.Abs(bestS0 - sCurr);

            if (!(bestDiff > 1e-12 && bestDiff <= sSnapTol) ||
                !(bestS0 > sPrev + 1e-12 && bestS0 < sNext - 1e-12))
            {
                continue;
            }

            if (vertTris is null)
            {
                vertTris = new List<int>[targetVerts.Count];
                for (int vi = 0; vi < targetVerts.Count; vi++) vertTris[vi] = new List<int>(4);
                for (int ti = 0; ti < targetTris.Count; ti++)
                {
                    (int a, int b, int c) = targetTris[ti];
                    vertTris[a].Add(ti);
                    vertTris[b].Add(ti);
                    vertTris[c].Add(ti);
                }

                float32Verts = new HashSet<(float X, float Y, float Z)>(targetVerts.Count);
                for (int vi = 0; vi < targetVerts.Count; vi++)
                {
                    Point3d p = targetVerts[vi].P0;
                    float32Verts.Add(((float)p.X, (float)p.Y, (float)p.Z));
                }
            }

            var movedKey = ((float)bestQ0.X, (float)bestQ0.Y, (float)bestQ0.Z);
            Point3d oldQ = targetVerts[vert].P0;
            var oldKey = ((float)oldQ.X, (float)oldQ.Y, (float)oldQ.Z);
            if (movedKey != oldKey && float32Verts!.Contains(movedKey))
            {
                continue;
            }

            bool allOriented = true;
            List<int> incident = vertTris[vert];
            for (int k = 0; k < incident.Count; k++)
            {
                (int a, int b, int c) = targetTris[incident[k]];
                Point3d pa = a == vert ? bestQ0 : targetVerts[a].P0;
                Point3d pb = b == vert ? bestQ0 : targetVerts[b].P0;
                Point3d pc = c == vert ? bestQ0 : targetVerts[c].P0;
                if (!(Vector3d.CrossProduct(pb - pa, pc - pa) * targetDomain.UnitNormal > 0.0))
                {
                    allOriented = false;
                    break;
                }
            }

            if (!allOriented)
            {
                continue;
            }

            Point2d rawUv = targetMapping.WorldToSurfaceUv(targetDomain, bestQ0);
            var clampedUv = new Point2d(
                Math.Clamp(rawUv.X, uMin, uMax),
                Math.Clamp(rawUv.Y, vMin, vMax));
            float32Verts!.Remove(oldKey);
            float32Verts.Add(movedKey);
            targetVerts[vert] = (bestQ0, clampedUv);
            targetSegs[CanonicalBoundaryEdgeSeg.CanonicalEdge(left.StartV, vert)] =
                CanonicalBoundaryEdgeSeg.Create(edgeIndex, left.StartV, sPrev, vert, bestS0);
            targetSegs[CanonicalBoundaryEdgeSeg.CanonicalEdge(vert, right.EndV)] =
                CanonicalBoundaryEdgeSeg.Create(edgeIndex, vert, bestS0, right.EndV, sNext);
            orderedTargetSegs[i] = (left.StartV, sPrev, vert, bestS0);
            orderedTargetSegs[i + 1] = (vert, bestS0, right.EndV, sNext);

            for (int k = 0; k < incident.Count; k++)
            {
                int ti = incident[k];
                if (targetPreserved is not null && ti < targetPreserved.Count)
                {
                    targetPreserved[ti] = false;
                }

                if (targetTilted is not null && ti < targetTilted.Count)
                {
                    targetTilted[ti] = default;
                }
            }
        }
    }

    /// <summary>
    /// Rewrites one face's endpoints that lie on <paramref name="edgeIndex"/> onto the exact 64-bit
    /// <see cref="Point3d"/> held by the cross-face union station list, so the two faces that share this edge no
    /// longer differ by a single double ULP. That ULP difference is enough for a double-precision
    /// <see cref="Mesh.TopologyVertices"/> build to split a shared station into two topology vertices, which then
    /// shows up as a naked edge on an otherwise closed multi-face Mesh.
    ///
    /// Edge corner stations are anchored to <see cref="PlanarBrepEdgeInfo.BasePoints3d"/> instead of whichever
    /// union entry happened to survive deduplication, so every face meeting at a Box corner shares one exact
    /// corner coordinate as well.
    /// </summary>
    private static void CanonicalizeFaceEdgeStationsToUnion(
        int edgeIndex,
        in PlanarBrepEdgeInfo edge,
        List<(double S, Point3d Q)> unionStations,
        List<(Point3d P0, Point2d SurfaceUv)> verts,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> segs)
    {
        if (unionStations.Count == 0 || edge.BasePoints3d.Length == 0)
        {
            return;
        }

        foreach (KeyValuePair<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> kvp in segs)
        {
            if (kvp.Value.EdgeIndex != edgeIndex)
            {
                continue;
            }

            int lo = kvp.Key.Lo;
            int hi = kvp.Key.Hi;
            double sLo = kvp.Value.SLo;
            double sHi = kvp.Value.SHi;
            Point3d canonicalLo = ResolveCanonicalEdgePoint(sLo, unionStations, edge);
            Point3d canonicalHi = ResolveCanonicalEdgePoint(sHi, unionStations, edge);

            // A station with no union match within 1e-12 keeps its own point; never write an unset sentinel.
            if (canonicalLo.IsValid && (uint)lo < (uint)verts.Count && !verts[lo].P0.Equals(canonicalLo))
            {
                verts[lo] = (canonicalLo, verts[lo].SurfaceUv);
            }

            if (canonicalHi.IsValid && (uint)hi < (uint)verts.Count && !verts[hi].P0.Equals(canonicalHi))
            {
                verts[hi] = (canonicalHi, verts[hi].SurfaceUv);
            }

            segs[kvp.Key] = CanonicalBoundaryEdgeSeg.Create(edgeIndex, lo, sLo, hi, sHi);
        }
    }

    /// <summary>
    /// Resolves the single authoritative 64-bit point for one normalized station on an edge: the shared edge
    /// corner for s==0 or s==1, otherwise the nearest union station within the 1e-12 canonical tolerance.
    /// </summary>
    private static Point3d ResolveCanonicalEdgePoint(
        double s,
        List<(double S, Point3d Q)> unionStations,
        in PlanarBrepEdgeInfo edge)
    {
        // Corners are shared by every face meeting there, so anchor them to the edge's own endpoints rather than
        // to an arbitrary surviving union duplicate.
        if (s <= 1e-12)
        {
            return edge.BasePoints3d[0];
        }

        if (s >= 1.0 - 1e-12)
        {
            return edge.BasePoints3d[^1];
        }

        int bestIdx = FindNearestFirstStationIndex(unionStations, s);
        return bestIdx >= 0 && Math.Abs(unionStations[bestIdx].S - s) <= 1e-12
            ? unionStations[bestIdx].Q
            : Point3d.Unset;
    }

    internal static int LowerBoundStation(List<(double S, Point3d Q)> stations, double target)
    {
        int lo = 0, hi = stations.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (stations[mid].S < target) lo = mid + 1;
            else hi = mid;
        }
        return lo;
    }

    internal static int UpperBoundStation(List<(double S, Point3d Q)> stations, double target)
    {
        int lo = 0, hi = stations.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (stations[mid].S <= target) lo = mid + 1;
            else hi = mid;
        }
        return lo;
    }

    internal static int FindNearestFirstStationIndex(List<(double S, Point3d Q)> stations, double target)
    {
        int count = stations.Count;
        if (count == 0) return -1;
        int idx = LowerBoundStation(stations, target);
        if (idx == 0) return 0;
        int left = idx - 1;
        double leftS = stations[left].S;
        while (left > 0 && stations[left - 1].S == leftS) left--;
        if (idx >= count) return left;
        double dLeft = target - leftS;
        double dRight = stations[idx].S - target;
        return dLeft <= dRight ? left : idx;
    }

    internal static bool SplitMissingEdgeStationsOnFace(
        int maxFaceTriangles,
        int edgeIndex,
        in UntrimmedPlanarSourceDomain domain,
        in AlignedPlaneMapping mapping,
        List<(double S, Point3d Q)> unionStations,
        List<(Point3d P0, Point2d SurfaceUv)> verts,
        List<(int A, int B, int C)> tris,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> canonicalSegs,
        Dictionary<(int Lo, int Hi), int> boundaryTriByEdge,
        List<bool>? preservedFlags = null,
        List<TiltedTriangleAssessment>? tiltedAssessments = null)
    {
        var edgeSegments = new List<((int Lo, int Hi) Key, CanonicalBoundaryEdgeSeg Seg)>();
        foreach (KeyValuePair<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> kvp in canonicalSegs)
        {
            if (kvp.Value.EdgeIndex == edgeIndex)
            {
                edgeSegments.Add((kvp.Key, kvp.Value));
            }
        }

        double uMin = domain.DomainU.Min;
        double uMax = domain.DomainU.Max;
        double vMin = domain.DomainV.Min;
        double vMax = domain.DomainV.Max;

        for (int si = 0; si < edgeSegments.Count; si++)
        {
            ((int lo, int hi), CanonicalBoundaryEdgeSeg seg) = edgeSegments[si];
            double sMinSeg = Math.Min(seg.SLo, seg.SHi);
            double sMaxSeg = Math.Max(seg.SLo, seg.SHi);

            int missingStart = UpperBoundStation(unionStations, sMinSeg + 1e-12);
            int missingEnd = LowerBoundStation(unionStations, sMaxSeg - 1e-12);
            int missingCount = missingEnd - missingStart;
            if (missingCount <= 0) continue;
            if (!WholeItemTriangleBudget.CanSplitSeamTriangles(tris.Count, missingCount, maxFaceTriangles))
            {
                return false;
            }

            double sLo = seg.SLo;
            double sHi = seg.SHi;

            var newVertsLoToHi = new List<int>(missingCount);
            var newSLoToHi = new List<double>(missingCount);
            bool loToHiIncreasing = sLo <= sHi;
            for (int mi = 0; mi < missingCount; mi++)
            {
                (double sNew, Point3d qNew) = unionStations[loToHiIncreasing ? (missingStart + mi) : (missingEnd - 1 - mi)];
                Point2d rawUv = mapping.WorldToSurfaceUv(domain, qNew);
                var clampedUv = new Point2d(
                    Math.Clamp(rawUv.X, uMin, uMax),
                    Math.Clamp(rawUv.Y, vMin, vMax));
                int newVert = verts.Count;
                verts.Add((qNew, clampedUv));
                newVertsLoToHi.Add(newVert);
                newSLoToHi.Add(sNew);
            }

            canonicalSegs.Remove((lo, hi));
            if (!SharedCreaseAssembler.TrySplitBoundaryEdgeFan(
                    tris, boundaryTriByEdge, lo, hi, newVertsLoToHi,
                    out int firstTriIdx, out int lastTriIdx, out int v0, out int v1, out int _, out bool reversed))
            {
                return false;
            }

            if (preservedFlags is not null && firstTriIdx < preservedFlags.Count) preservedFlags[firstTriIdx] = false;
            if (tiltedAssessments is not null && firstTriIdx < tiltedAssessments.Count) tiltedAssessments[firstTriIdx] = default;

            int prevV = v0;
            double prevS = seg.GetSFor(lo, v0);
            int mCount = newVertsLoToHi.Count;
            for (int mi = 0; mi < mCount; mi++)
            {
                int idx = reversed ? (mCount - 1 - mi) : mi;
                int nv = newVertsLoToHi[idx];
                double ns = newSLoToHi[idx];
                canonicalSegs[CanonicalBoundaryEdgeSeg.CanonicalEdge(prevV, nv)] =
                    CanonicalBoundaryEdgeSeg.Create(edgeIndex, prevV, prevS, nv, ns);
                if (mi > 0)
                {
                    preservedFlags?.Add(false);
                    tiltedAssessments?.Add(default);
                }

                prevV = nv;
                prevS = ns;
            }

            preservedFlags?.Add(false);
            tiltedAssessments?.Add(default);
            double sV1 = seg.GetSFor(lo, v1);
            canonicalSegs[CanonicalBoundaryEdgeSeg.CanonicalEdge(prevV, v1)] =
                CanonicalBoundaryEdgeSeg.Create(edgeIndex, prevV, prevS, v1, sV1);
            _ = lastTriIdx;
        }

        return true;
    }

}
