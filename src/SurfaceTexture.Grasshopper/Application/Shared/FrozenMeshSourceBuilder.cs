using System;
using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Ingests raw Native Rhino mesh arrays into coplanar <see cref="FrozenMeshSource"/> domains.</summary>
internal static class FrozenMeshSourceBuilder
{
    internal static bool TryCreateFromRawData(
        IReadOnlyList<Point3d> rawPositions,
        IReadOnlyList<int> rawTopoGroups,
        IReadOnlyList<(int A, int B, int C, int D, bool IsTriangle)> rawFaces,
        double documentTolerance,
        out FrozenMeshSource? source)
    {
        source = null;
        if (rawPositions is null || rawTopoGroups is null || rawFaces is null ||
            rawPositions.Count == 0 || rawTopoGroups.Count != rawPositions.Count || rawFaces.Count == 0 ||
            !double.IsFinite(documentTolerance) || documentTolerance <= 0.0)
        {
            return false;
        }

        int origVCount = rawPositions.Count;
        for (int v = 0; v < origVCount; v++)
        {
            Point3d p = rawPositions[v];
            if (!p.IsValid || !double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z) ||
                rawTopoGroups[v] < 0)
            {
                return false;
            }
        }

        var triV0 = new List<int>(rawFaces.Count * 2);
        var triV1 = new List<int>(rawFaces.Count * 2);
        var triV2 = new List<int>(rawFaces.Count * 2);
        var facetNormals = new List<Vector3d>(rawFaces.Count * 2);

        bool AddFrozenTriangle(int a, int b, int c)
        {
            Vector3d n = Vector3d.CrossProduct(rawPositions[b] - rawPositions[a], rawPositions[c] - rawPositions[a]);
            if (!FrozenMeshSource.TryUnitize(ref n))
            {
                return false;
            }

            triV0.Add(a);
            triV1.Add(b);
            triV2.Add(c);
            facetNormals.Add(n);
            return true;
        }

        for (int f = 0; f < rawFaces.Count; f++)
        {
            (int a, int b, int c, int d, bool isTri) = rawFaces[f];
            if ((uint)a >= (uint)origVCount || (uint)b >= (uint)origVCount || (uint)c >= (uint)origVCount)
            {
                return false;
            }

            if (isTri)
            {
                if (!AddFrozenTriangle(a, b, c)) return false;
            }
            else
            {
                if ((uint)d >= (uint)origVCount) return false;
                if (rawPositions[a].DistanceToSquared(rawPositions[c]) <=
                    rawPositions[b].DistanceToSquared(rawPositions[d]))
                {
                    if (!AddFrozenTriangle(a, b, c) || !AddFrozenTriangle(a, c, d)) return false;
                }
                else
                {
                    if (!AddFrozenTriangle(a, b, d) || !AddFrozenTriangle(b, c, d)) return false;
                }
            }
        }

        int facetCount = triV0.Count;
        var rawEdgeHolders = new Dictionary<ulong, EdgeHolders>(
            facetCount * 2, EdgeKeyComparer.Instance);
        var facetsByOrigV = new List<int>[origVCount];
        for (int t = 0; t < facetCount; t++)
        {
            int a = triV0[t];
            int b = triV1[t];
            int c = triV2[t];
            (facetsByOrigV[a] ??= new List<int>(6)).Add(t);
            (facetsByOrigV[b] ??= new List<int>(6)).Add(t);
            (facetsByOrigV[c] ??= new List<int>(6)).Add(t);

            AddTopoEdgeHolder(rawEdgeHolders, rawTopoGroups, a, b, t);
            AddTopoEdgeHolder(rawEdgeHolders, rawTopoGroups, b, c, t);
            AddTopoEdgeHolder(rawEdgeHolders, rawTopoGroups, c, a, t);
        }

        var splitPositions = new List<Point3d>(origVCount);
        var splitNormals = new List<Vector3d>(origVCount);
        var splitTopoGroups = new List<int>(origVCount);
        for (int v = 0; v < origVCount; v++)
        {
            splitPositions.Add(rawPositions[v]);
            splitNormals.Add(Vector3d.ZAxis);
            splitTopoGroups.Add(rawTopoGroups[v]);
        }

        var compOfIncident = new List<int>(12);
        var compQueue = new Queue<int>(12);
        var compNormals = new List<Vector3d>(4);

        bool TryCornerAngleForRawVertex(int t, int rawV, out double angle)
        {
            angle = 0.0;
            int a = triV0[t];
            int b = triV1[t];
            int c = triV2[t];
            int pIdx, qIdx;
            if (a == rawV) { pIdx = b; qIdx = c; }
            else if (b == rawV) { pIdx = c; qIdx = a; }
            else if (c == rawV) { pIdx = a; qIdx = b; }
            else return false;

            Vector3d uVec = rawPositions[pIdx] - rawPositions[rawV];
            Vector3d vVec = rawPositions[qIdx] - rawPositions[rawV];
            if (!FrozenMeshSource.TryUnitize(ref uVec) || !FrozenMeshSource.TryUnitize(ref vVec))
            {
                return false;
            }

            angle = Math.Atan2(Vector3d.CrossProduct(uVec, vVec).Length, Vector3d.Multiply(uVec, vVec));
            return double.IsFinite(angle) && angle > 0.0;
        }

        bool ShareSmoothRawEdgeAround(int rawV, int tA, int tB)
        {
            if (Vector3d.Multiply(facetNormals[tA], facetNormals[tB]) < FrozenMeshSource.HardCreaseCosine)
            {
                return false;
            }

            int a1 = triV0[tA] == rawV ? triV1[tA] : (triV1[tA] == rawV ? triV2[tA] : triV0[tA]);
            int a2 = triV0[tA] == rawV ? triV2[tA] : (triV1[tA] == rawV ? triV0[tA] : triV1[tA]);
            int b0 = triV0[tB];
            int b1 = triV1[tB];
            int b2 = triV2[tB];

            int sharedOther = -1;
            if (a1 != rawV && (b0 == a1 || b1 == a1 || b2 == a1))
            {
                sharedOther = a1;
            }
            else if (a2 != rawV && (b0 == a2 || b1 == a2 || b2 == a2))
            {
                sharedOther = a2;
            }

            if (sharedOther < 0)
            {
                return false;
            }

            int tgV = rawTopoGroups[rawV];
            int tgO = rawTopoGroups[sharedOther];
            if (tgV == tgO || !rawEdgeHolders.TryGetValue(FrozenMeshSource.CanonicalKey(tgV, tgO), out EdgeHolders? holders))
            {
                return false;
            }

            return holders.Count == 2 && holders.Contains(tA) && holders.Contains(tB);
        }

        var reboundV0 = new int[facetCount];
        var reboundV1 = new int[facetCount];
        var reboundV2 = new int[facetCount];
        triV0.CopyTo(reboundV0, 0);
        triV1.CopyTo(reboundV1, 0);
        triV2.CopyTo(reboundV2, 0);

        for (int v = 0; v < origVCount; v++)
        {
            List<int>? inc = facetsByOrigV[v];
            if (inc is null || inc.Count == 0)
            {
                continue;
            }

            int incCount = inc.Count;
            compOfIncident.Clear();
            compNormals.Clear();
            for (int i = 0; i < incCount; i++) compOfIncident.Add(-1);

            for (int seed = 0; seed < incCount; seed++)
            {
                if (compOfIncident[seed] >= 0) continue;
                int compIdx = compNormals.Count;
                compOfIncident[seed] = compIdx;
                compQueue.Clear();
                compQueue.Enqueue(seed);
                Vector3d nAcc = default;
                while (compQueue.Count > 0)
                {
                    int cur = compQueue.Dequeue();
                    int tCur = inc[cur];
                    if (TryCornerAngleForRawVertex(tCur, v, out double angle))
                    {
                        nAcc += angle * facetNormals[tCur];
                    }

                    for (int other = 0; other < incCount; other++)
                    {
                        if (compOfIncident[other] >= 0) continue;
                        if (ShareSmoothRawEdgeAround(v, tCur, inc[other]))
                        {
                            compOfIncident[other] = compIdx;
                            compQueue.Enqueue(other);
                        }
                    }
                }

                if (!FrozenMeshSource.TryUnitize(ref nAcc))
                {
                    nAcc = facetNormals[inc[seed]];
                }

                compNormals.Add(nAcc);
            }

            splitNormals[v] = compNormals[0];
            int baseExtra = splitPositions.Count;
            for (int c = 1; c < compNormals.Count; c++)
            {
                splitPositions.Add(rawPositions[v]);
                splitNormals.Add(compNormals[c]);
                splitTopoGroups.Add(rawTopoGroups[v]);
            }

            for (int i = 0; i < incCount; i++)
            {
                int compIdx = compOfIncident[i];
                if (compIdx <= 0) continue;
                int targetV = baseExtra + (compIdx - 1);
                int t = inc[i];
                if (triV0[t] == v) reboundV0[t] = targetV;
                if (triV1[t] == v) reboundV1[t] = targetV;
                if (triV2[t] == v) reboundV2[t] = targetV;
            }
        }

        // Strict coplanar BFS on split-raw adjacency.
        var splitEdgeHolders = new Dictionary<ulong, EdgeHolders>(
            facetCount * 2, EdgeKeyComparer.Instance);
        for (int t = 0; t < facetCount; t++)
        {
            AddTopoEdgeHolder(splitEdgeHolders, splitTopoGroups, reboundV0[t], reboundV1[t], t);
            AddTopoEdgeHolder(splitEdgeHolders, splitTopoGroups, reboundV1[t], reboundV2[t], t);
            AddTopoEdgeHolder(splitEdgeHolders, splitTopoGroups, reboundV2[t], reboundV0[t], t);
        }

        bool TriHasSplitRawPair(int t, int svA, int svB)
        {
            int a = reboundV0[t], b = reboundV1[t], c = reboundV2[t];
            return (a == svA || b == svA || c == svA) && (a == svB || b == svB || c == svB);
        }

        double planeTol = Math.Max(1e-7, documentTolerance * 0.5);
        var facetDomain = new int[facetCount];
        Array.Fill(facetDomain, -1);
        var domainSeeds = new List<Vector3d>(16);
        var domainOrigins = new List<Point3d>(16);
        var domainFacets = new List<List<int>>(16);
        var bfsQueue = new Queue<int>(32);

        for (int seed = 0; seed < facetCount; seed++)
        {
            if (facetDomain[seed] >= 0) continue;
            int domId = domainFacets.Count;
            Vector3d seedNormal = facetNormals[seed];
            Point3d seedOrigin = splitPositions[reboundV0[seed]];
            var domList = new List<int>(8) { seed };
            facetDomain[seed] = domId;
            domainSeeds.Add(seedNormal);
            domainOrigins.Add(seedOrigin);
            bfsQueue.Clear();
            bfsQueue.Enqueue(seed);

            while (bfsQueue.Count > 0)
            {
                int cur = bfsQueue.Dequeue();
                for (int e = 0; e < 3; e++)
                {
                    int svA = e == 0 ? reboundV0[cur] : (e == 1 ? reboundV1[cur] : reboundV2[cur]);
                    int svB = e == 0 ? reboundV1[cur] : (e == 1 ? reboundV2[cur] : reboundV0[cur]);
                    ulong key = FrozenMeshSource.CanonicalKey(splitTopoGroups[svA], splitTopoGroups[svB]);
                    if (!splitEdgeHolders.TryGetValue(key, out EdgeHolders? holders) || holders.Count != 2)
                    {
                        continue;
                    }

                    int nbr = holders[0] == cur ? holders[1] : holders[0];
                    if (nbr < 0 || facetDomain[nbr] >= 0 || !TriHasSplitRawPair(nbr, svA, svB))
                    {
                        continue;
                    }

                    if (Vector3d.Multiply(facetNormals[nbr], seedNormal) <= FrozenMeshSource.CoplanarNormalCosine)
                    {
                        continue;
                    }

                    Point3d p0 = splitPositions[reboundV0[nbr]];
                    Point3d p1 = splitPositions[reboundV1[nbr]];
                    Point3d p2 = splitPositions[reboundV2[nbr]];
                    if (Math.Abs(Vector3d.Multiply(p0 - seedOrigin, seedNormal)) > planeTol ||
                        Math.Abs(Vector3d.Multiply(p1 - seedOrigin, seedNormal)) > planeTol ||
                        Math.Abs(Vector3d.Multiply(p2 - seedOrigin, seedNormal)) > planeTol)
                    {
                        continue;
                    }

                    facetDomain[nbr] = domId;
                    domList.Add(nbr);
                    bfsQueue.Enqueue(nbr);
                }
            }

            domainFacets.Add(domList);
        }

        int splitVCount = splitPositions.Count;
        var vertexDomain = new int[splitVCount];
        Array.Fill(vertexDomain, -1);
        for (int t = 0; t < facetCount; t++)
        {
            int d = facetDomain[t];
            void MarkVertex(int sv)
            {
                if (vertexDomain[sv] == -1) vertexDomain[sv] = d;
                else if (vertexDomain[sv] != d) vertexDomain[sv] = -2;
            }

            MarkVertex(reboundV0[t]);
            MarkVertex(reboundV1[t]);
            MarkVertex(reboundV2[t]);
        }

        int domCount = domainFacets.Count;
        var splitUvs = new Point2d[splitVCount];
        Array.Fill(splitUvs, Point2d.Unset);
        var domains = new FrozenMeshSource.PlanarDomain?[domCount];
        var facetSourceFace = new int[facetCount];
        Array.Fill(facetSourceFace, -1);
        var facetVertices = new (int V0, int V1, int V2)[facetCount];
        for (int t = 0; t < facetCount; t++)
        {
            facetVertices[t] = (reboundV0[t], reboundV1[t], reboundV2[t]);
        }

        double binTol = Math.Max(1e-6, documentTolerance);
        int planarChartDomainCount = 0;
        for (int d = 0; d < domCount; d++)
        {
            List<int> list = domainFacets[d];
            if (list.Count == 0) continue;

            bool isolated = true;
            for (int i = 0; i < list.Count; i++)
            {
                int t = list[i];
                if (vertexDomain[reboundV0[t]] != d ||
                    vertexDomain[reboundV1[t]] != d ||
                    vertexDomain[reboundV2[t]] != d)
                {
                    isolated = false;
                    break;
                }
            }

            if (!isolated)
            {
                continue;
            }

            int f0 = list[0];
            Point3d origin = splitPositions[reboundV0[f0]];
            Vector3d normal = domainSeeds[d];
            Vector3d axisU = splitPositions[reboundV1[f0]] - origin;
            if (!FrozenMeshSource.TryUnitize(ref axisU))
            {
                axisU = splitPositions[reboundV2[f0]] - origin;
                if (!FrozenMeshSource.TryUnitize(ref axisU))
                {
                    continue;
                }
            }

            Vector3d axisV = Vector3d.CrossProduct(normal, axisU);
            if (!FrozenMeshSource.TryUnitize(ref axisV))
            {
                continue;
            }

            double minU = double.PositiveInfinity, maxU = double.NegativeInfinity;
            double minV = double.PositiveInfinity, maxV = double.NegativeInfinity;
            var tris2d = new (Point2d A, Point2d B, Point2d C)[list.Count];
            for (int i = 0; i < list.Count; i++)
            {
                int t = list[i];
                facetSourceFace[t] = d;
                Point2d ProjectV(int sv)
                {
                    if (!splitUvs[sv].IsValid)
                    {
                        Vector3d rel = splitPositions[sv] - origin;
                        splitUvs[sv] = new Point2d(Vector3d.Multiply(rel, axisU), Vector3d.Multiply(rel, axisV));
                    }

                    Point2d q = splitUvs[sv];
                    if (q.X < minU) minU = q.X;
                    if (q.X > maxU) maxU = q.X;
                    if (q.Y < minV) minV = q.Y;
                    if (q.Y > maxV) maxV = q.Y;
                    return q;
                }

                Point2d q0 = ProjectV(reboundV0[t]);
                Point2d q1 = ProjectV(reboundV1[t]);
                Point2d q2 = ProjectV(reboundV2[t]);
                tris2d[i] = (q0, q1, q2);
            }

            int gridDim = Math.Clamp((int)Math.Ceiling(Math.Sqrt(list.Count)), 1, 64);
            int cellCount = gridDim * gridDim;
            var cellCounts = new int[cellCount];
            double spanU = Math.Max(1e-12, maxU - minU);
            double spanV = Math.Max(1e-12, maxV - minV);

            (int Cx0, int Cx1, int Cy0, int Cy1) BoundsForTri(in (Point2d A, Point2d B, Point2d C) tri)
            {
                double tMinU = Math.Min(tri.A.X, Math.Min(tri.B.X, tri.C.X)) - binTol;
                double tMaxU = Math.Max(tri.A.X, Math.Max(tri.B.X, tri.C.X)) + binTol;
                double tMinV = Math.Min(tri.A.Y, Math.Min(tri.B.Y, tri.C.Y)) - binTol;
                double tMaxV = Math.Max(tri.A.Y, Math.Max(tri.B.Y, tri.C.Y)) + binTol;
                int x0 = Math.Clamp((int)Math.Floor(((tMinU - minU) / spanU) * gridDim), 0, gridDim - 1);
                int x1 = Math.Clamp((int)Math.Floor(((tMaxU - minU) / spanU) * gridDim), 0, gridDim - 1);
                int y0 = Math.Clamp((int)Math.Floor(((tMinV - minV) / spanV) * gridDim), 0, gridDim - 1);
                int y1 = Math.Clamp((int)Math.Floor(((tMaxV - minV) / spanV) * gridDim), 0, gridDim - 1);
                return (x0, x1, y0, y1);
            }

            for (int i = 0; i < tris2d.Length; i++)
            {
                (int cx0, int cx1, int cy0, int cy1) = BoundsForTri(tris2d[i]);
                for (int cy = cy0; cy <= cy1; cy++)
                {
                    int row = cy * gridDim;
                    for (int cx = cx0; cx <= cx1; cx++)
                    {
                        cellCounts[row + cx]++;
                    }
                }
            }

            var cellOffsets = new int[cellCount + 1];
            int totalEntries = 0;
            for (int c = 0; c < cellCount; c++)
            {
                cellOffsets[c] = totalEntries;
                totalEntries += cellCounts[c];
            }

            cellOffsets[cellCount] = totalEntries;
            var cellFill = new int[cellCount];
            Array.Copy(cellOffsets, cellFill, cellCount);
            var cellTris = new int[totalEntries];
            for (int i = 0; i < tris2d.Length; i++)
            {
                (int cx0, int cx1, int cy0, int cy1) = BoundsForTri(tris2d[i]);
                for (int cy = cy0; cy <= cy1; cy++)
                {
                    int row = cy * gridDim;
                    for (int cx = cx0; cx <= cx1; cx++)
                    {
                        int cell = row + cx;
                        cellTris[cellFill[cell]++] = i;
                    }
                }
            }

            domains[d] = new FrozenMeshSource.PlanarDomain(
                origin, axisU, axisV, normal,
                minU, maxU, minV, maxV, binTol,
                gridDim, cellOffsets, tris2d, cellTris, list.ToArray());
            planarChartDomainCount++;
        }

        source = new FrozenMeshSource(
            splitPositions.ToArray(),
            splitNormals.ToArray(),
            splitUvs,
            splitTopoGroups.ToArray(),
            facetVertices,
            facetSourceFace,
            domains,
            planarChartDomainCount,
            origVCount);
        return true;
    }

    private static void AddTopoEdgeHolder(
        Dictionary<ulong, EdgeHolders> map,
        IReadOnlyList<int> topoGroups,
        int vA,
        int vB,
        int facetIndex)
    {
        int tgA = topoGroups[vA];
        int tgB = topoGroups[vB];
        if (tgA == tgB) return;
        ulong key = FrozenMeshSource.CanonicalKey(tgA, tgB);
        if (!map.TryGetValue(key, out EdgeHolders? holders))
        {
            holders = new EdgeHolders();
            map.Add(key, holders);
        }

        holders.Add(facetIndex);
    }

}
