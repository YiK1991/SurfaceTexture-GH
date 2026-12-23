using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Extracts exact multi-patch axis-aligned planar assemblies from a <see cref="FrozenMeshSource"/>.</summary>
internal static class FrozenMultiPlanarAssemblyExtractor
{
    private sealed record TopoEdgeBuilderRecord(int TgLo, int TgHi)
    {
        public int Count;
        public int HalfAFrom;
        public int HalfATo;
        public int Facet0 = -1;
        public int Facet1 = -1;
    }

    /// <summary>
    /// Qualifies a multi-patch (patchCount >= 2) axis-aligned exact-planar manifold Native Mesh assembly
    /// using original <see cref="FrozenMeshSource.TopoGroups"/> adjacency, seed-plane tolerances (rejecting shallow bends),
    /// and unique shared straight edge chains anchored at topological corners.
    /// </summary>
    internal static bool TryExtract(
        FrozenMeshSource source,
        in SpatialProjectionPlacement placement,
        out FrozenMultiPlanarAssembly? assembly)
    {
        assembly = null;
        if (source.FacetVertices.Length < 2 || source.Positions.Length < 4 || source.TopoGroups.Length != source.Positions.Length)
        {
            return false;
        }

        double minX = double.PositiveInfinity, minY = double.PositiveInfinity, minZ = double.PositiveInfinity;
        double maxX = double.NegativeInfinity, maxY = double.NegativeInfinity, maxZ = double.NegativeInfinity;
        var tgPos = new Dictionary<int, Point3d>(source.Positions.Length);
        for (int v = 0; v < source.Positions.Length; v++)
        {
            Point3d p = source.Positions[v];
            if (!p.IsValid || !double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z) || source.TopoGroups[v] < 0)
            {
                return false;
            }

            if (p.X < minX) minX = p.X;
            if (p.X > maxX) maxX = p.X;
            if (p.Y < minY) minY = p.Y;
            if (p.Y > maxY) maxY = p.Y;
            if (p.Z < minZ) minZ = p.Z;
            if (p.Z > maxZ) maxZ = p.Z;
            tgPos.TryAdd(source.TopoGroups[v], p);
        }

        double diag = Math.Sqrt(((maxX - minX) * (maxX - minX)) + ((maxY - minY) * (maxY - minY)) + ((maxZ - minZ) * (maxZ - minZ)));
        if (!double.IsFinite(diag) || !(diag > 1e-6))
        {
            return false;
        }

        double tgMatchTol = Math.Max(1e-9, 1e-8 * diag);
        for (int v = 0; v < source.Positions.Length; v++)
        {
            if (source.Positions[v].DistanceTo(tgPos[source.TopoGroups[v]]) > tgMatchTol)
            {
                return false;
            }
        }

        int facetCount = source.FacetVertices.Length;
        var fNormals = new Vector3d[facetCount];
        var edgeMap = new Dictionary<ulong, TopoEdgeBuilderRecord>(facetCount * 2);
        for (int f = 0; f < facetCount; f++)
        {
            (int va, int vb, int vc) = source.FacetVertices[f];
            Vector3d fn = Vector3d.CrossProduct(source.Positions[vb] - source.Positions[va], source.Positions[vc] - source.Positions[va]);
            if (!FrozenMeshSource.TryUnitize(ref fn))
            {
                return false;
            }

            fNormals[f] = fn;
            int t0 = source.TopoGroups[va], t1 = source.TopoGroups[vb], t2 = source.TopoGroups[vc];
            if (!AddHalf(t0, t1, f) || !AddHalf(t1, t2, f) || !AddHalf(t2, t0, f))
            {
                return false;
            }
        }

        bool AddHalf(int tgFrom, int tgTo, int f)
        {
            if (tgFrom == tgTo) return false;
            ulong key = FrozenMeshSource.CanonicalKey(tgFrom, tgTo);
            if (!edgeMap.TryGetValue(key, out TopoEdgeBuilderRecord? rec))
            {
                rec = new TopoEdgeBuilderRecord(Math.Min(tgFrom, tgTo), Math.Max(tgFrom, tgTo))
                {
                    Count = 1,
                    HalfAFrom = tgFrom,
                    HalfATo = tgTo,
                    Facet0 = f,
                };
                edgeMap.Add(key, rec);
                return true;
            }

            if (rec.Count != 1 || rec.HalfAFrom != tgTo || rec.HalfATo != tgFrom)
            {
                return false;
            }

            rec.Count = 2;
            rec.Facet1 = f;
            return true;
        }

        // Strict seed-plane BFS clustering (rejects 0.03 deg transitive bends).
        const double StrictNormalMinDot = 1.0 - 1e-10;
        double strictPlaneTol = Math.Max(1e-9, 1e-8 * diag);
        var facetPatch = new int[facetCount];
        Array.Fill(facetPatch, -1);
        var patchFacets = new List<List<int>>(8);
        var patchSeeds = new List<(Point3d Origin, Vector3d Normal)>(8);
        var queue = new Queue<int>(16);

        for (int seed = 0; seed < facetCount; seed++)
        {
            if (facetPatch[seed] >= 0) continue;
            int pid = patchFacets.Count;
            Vector3d nSeed = fNormals[seed];
            Point3d pSeed = source.Positions[source.FacetVertices[seed].V0];
            var facets = new List<int>(8) { seed };
            facetPatch[seed] = pid;
            patchSeeds.Add((pSeed, nSeed));
            queue.Clear();
            queue.Enqueue(seed);

            while (queue.Count > 0)
            {
                int cur = queue.Dequeue();
                (int va, int vb, int vc) = source.FacetVertices[cur];
                int t0 = source.TopoGroups[va], t1 = source.TopoGroups[vb], t2 = source.TopoGroups[vc];
                for (int e = 0; e < 3; e++)
                {
                    int a = e == 0 ? t0 : (e == 1 ? t1 : t2);
                    int b = e == 0 ? t1 : (e == 1 ? t2 : t0);
                    TopoEdgeBuilderRecord rec = edgeMap[FrozenMeshSource.CanonicalKey(a, b)];
                    if (rec.Count != 2) continue;
                    int nbr = rec.Facet0 == cur ? rec.Facet1 : rec.Facet0;
                    if (nbr < 0 || facetPatch[nbr] >= 0) continue;
                    if (Vector3d.Multiply(fNormals[nbr], nSeed) < StrictNormalMinDot) continue;
                    (int na, int nb, int nc) = source.FacetVertices[nbr];
                    if (Math.Abs(Vector3d.Multiply(source.Positions[na] - pSeed, nSeed)) > strictPlaneTol ||
                        Math.Abs(Vector3d.Multiply(source.Positions[nb] - pSeed, nSeed)) > strictPlaneTol ||
                        Math.Abs(Vector3d.Multiply(source.Positions[nc] - pSeed, nSeed)) > strictPlaneTol)
                    {
                        continue;
                    }

                    facetPatch[nbr] = pid;
                    facets.Add(nbr);
                    queue.Enqueue(nbr);
                }
            }

            patchFacets.Add(facets);
        }

        int patchCount = patchFacets.Count;
        if (patchCount < 2)
        {
            return false;
        }

        var baseDomains = new FrozenPlanarDomain[patchCount];
        var patchTriAreas = new double[patchCount];
        for (int pid = 0; pid < patchCount; pid++)
        {
            (Point3d origin, Vector3d nSeed) = patchSeeds[pid];
            Vector3d upSeed = Math.Abs(nSeed.Z) < 0.9 ? Vector3d.ZAxis : Vector3d.XAxis;
            Vector3d axisU = Vector3d.CrossProduct(upSeed, nSeed);
            if (!FrozenMeshSource.TryUnitize(ref axisU)) return false;
            Vector3d axisV = Vector3d.CrossProduct(nSeed, axisU);
            if (!FrozenMeshSource.TryUnitize(ref axisV)) return false;

            if (!FrozenSinglePlanarDomainExtractor.TryBuildFrozenDomainForAxis(
                    placement, pid, origin, axisU, axisV, nSeed, origin, patchFacets[pid].Count,
                    out FrozenPlanarDomain dom))
            {
                return false;
            }

            double aMin = double.PositiveInfinity, aMax = double.NegativeInfinity;
            double bMin = double.PositiveInfinity, bMax = double.NegativeInfinity;
            double triArea = 0.0;
            foreach (int f in patchFacets[pid])
            {
                (int va, int vb, int vc) = source.FacetVertices[f];
                (double a0, double b0) = dom.ChartFromWorld(placement, source.Positions[va]);
                (double a1, double b1) = dom.ChartFromWorld(placement, source.Positions[vb]);
                (double a2, double b2) = dom.ChartFromWorld(placement, source.Positions[vc]);
                double cross = ((a1 - a0) * (b2 - b0)) - ((b1 - b0) * (a2 - a0));
                if (!double.IsFinite(cross) || cross <= 1e-12)
                {
                    return false;
                }

                triArea += 0.5 * cross;
                if (a0 < aMin) aMin = a0; if (a0 > aMax) aMax = a0;
                if (a1 < aMin) aMin = a1; if (a1 > aMax) aMax = a1;
                if (a2 < aMin) aMin = a2; if (a2 > aMax) aMax = a2;
                if (b0 < bMin) bMin = b0; if (b0 > bMax) bMax = b0;
                if (b1 < bMin) bMin = b1; if (b1 > bMax) bMax = b1;
                if (b2 < bMin) bMin = b2; if (b2 > bMax) bMax = b2;
            }

            if (!(aMax - aMin > 1e-6) || !(bMax - bMin > 1e-6))
            {
                return false;
            }

            patchTriAreas[pid] = triArea;
            baseDomains[pid] = dom with { AMin = aMin, AMax = aMax, BMin = bMin, BMax = bMax };
        }

        // Collect all non-interior edges (naked or crease between two distinct patches).
        var boundaryRawEdges = new List<(TopoEdgeBuilderRecord Rec, int PatchA, int PatchB, bool FwdA, bool FwdB)>();
        var tgIncidentBoundaryEdges = new Dictionary<int, List<int>>();
        bool hasAnyNaked = false;

        foreach (TopoEdgeBuilderRecord rec in edgeMap.Values)
        {
            int p0 = facetPatch[rec.Facet0];
            if (rec.Count == 1)
            {
                hasAnyNaked = true;
                int ei = boundaryRawEdges.Count;
                bool nakedFwd = rec.HalfAFrom == rec.TgLo && rec.HalfATo == rec.TgHi;
                boundaryRawEdges.Add((rec, p0, -1, nakedFwd, false));
                AddIncident(rec.TgLo, ei);
                AddIncident(rec.TgHi, ei);
                continue;
            }

            int p1 = facetPatch[rec.Facet1];
            if (p0 == p1) continue;

            // Normalize so PatchA < PatchB; record whether HalfA traverses TgLo -> TgHi.
            bool halfALoToHi = rec.HalfAFrom == rec.TgLo && rec.HalfATo == rec.TgHi;
            int patchA = p0 < p1 ? p0 : p1;
            int patchB = p0 < p1 ? p1 : p0;
            bool fwdA = p0 < p1 ? halfALoToHi : !halfALoToHi;
            bool fwdB = p0 < p1 ? !halfALoToHi : halfALoToHi;
            int idx = boundaryRawEdges.Count;
            boundaryRawEdges.Add((rec, patchA, patchB, fwdA, fwdB));
            AddIncident(rec.TgLo, idx);
            AddIncident(rec.TgHi, idx);
        }

        void AddIncident(int tg, int edgeIdx)
        {
            if (!tgIncidentBoundaryEdges.TryGetValue(tg, out List<int>? list))
            {
                list = new List<int>(2);
                tgIncidentBoundaryEdges.Add(tg, list);
            }

            list.Add(edgeIdx);
        }

        if (boundaryRawEdges.Count < 3)
        {
            return false;
        }

        bool SamePatchPair(int e0, int e1) =>
            boundaryRawEdges[e0].PatchA == boundaryRawEdges[e1].PatchA &&
            boundaryRawEdges[e0].PatchB == boundaryRawEdges[e1].PatchB;

        var corners = new HashSet<int>();
        foreach (KeyValuePair<int, List<int>> kv in tgIncidentBoundaryEdges)
        {
            if (kv.Value.Count != 2 || !SamePatchPair(kv.Value[0], kv.Value[1]))
            {
                corners.Add(kv.Key);
            }
        }

        double chainCollinearTol = Math.Max(1e-9, 1e-7 * diag);
        var edgeVisited = new bool[boundaryRawEdges.Count];
        var chains = new List<FrozenMultiPlanarEdgeChain>();
        var chainFirstSegDirs = new List<(bool FwdA, bool FwdB)>();

        void SimplifyAndEmitChain(List<int> path, int pA, int pB, bool fwdAAlongPath, bool fwdBAlongPath)
        {
            // Douglas-Peucker recursively splits at non-collinear corners so curved/L chains split consistently.
            void Recurse(int i0, int i1)
            {
                int tg0 = path[i0];
                int tg1 = path[i1];
                Point3d q0 = tgPos[tg0];
                Point3d q1 = tgPos[tg1];
                Vector3d chord = q1 - q0;
                double chordLenSq = chord.SquareLength;
                int splitIdx = -1;
                double maxDist = chainCollinearTol;

                if (i1 - i0 >= 2 && chordLenSq > 1e-24)
                {
                    double chordLen = Math.Sqrt(chordLenSq);
                    for (int k = i0 + 1; k < i1; k++)
                    {
                        Point3d qk = tgPos[path[k]];
                        Vector3d rel = qk - q0;
                        double proj = Vector3d.Multiply(rel, chord);
                        double dist = Vector3d.CrossProduct(rel, chord).Length / chordLen;
                        if (proj <= 0.0 || proj >= chordLenSq || dist > maxDist)
                        {
                            if (dist > maxDist || proj <= 0.0 || proj >= chordLenSq)
                            {
                                maxDist = Math.Max(dist, maxDist);
                                splitIdx = k;
                            }
                        }
                    }
                }
                else if (i1 - i0 >= 2)
                {
                    splitIdx = (i0 + i1) / 2;
                }

                if (splitIdx >= 0)
                {
                    corners.Add(path[splitIdx]);
                    Recurse(i0, splitIdx);
                    Recurse(splitIdx, i1);
                    return;
                }

                if (tg0 == tg1 || !(chordLenSq > 1e-18))
                {
                    return;
                }

                int id = chains.Count;
                chains.Add(new FrozenMultiPlanarEdgeChain(id, tg0, tg1, q0, q1, pA, pB));
                chainFirstSegDirs.Add((fwdAAlongPath, fwdBAlongPath));
            }

            Recurse(0, path.Count - 1);
        }

        // Trace open chains starting at corners.
        foreach (int startCorner in new List<int>(corners))
        {
            foreach (int seedEdge in tgIncidentBoundaryEdges[startCorner])
            {
                if (edgeVisited[seedEdge]) continue;
                var info = boundaryRawEdges[seedEdge];
                int currV = startCorner;
                int currE = seedEdge;
                var path = new List<int>(8) { currV };

                bool firstLo = info.Rec.TgLo == currV;
                bool fwdA = firstLo ? info.FwdA : !info.FwdA;
                bool fwdB = firstLo ? info.FwdB : !info.FwdB;

                while (true)
                {
                    edgeVisited[currE] = true;
                    TopoEdgeBuilderRecord r = boundaryRawEdges[currE].Rec;
                    int nextV = r.TgLo == currV ? r.TgHi : r.TgLo;
                    path.Add(nextV);
                    if (corners.Contains(nextV))
                    {
                        break;
                    }

                    List<int> incNext = tgIncidentBoundaryEdges[nextV];
                    int otherEdge = incNext[0] == currE ? incNext[1] : incNext[0];
                    currV = nextV;
                    currE = otherEdge;
                }

                SimplifyAndEmitChain(path, info.PatchA, info.PatchB, fwdA, fwdB);
            }
        }

        // Trace any remaining closed degree-2 cycles (interior holes within one patch).
        for (int seedEdge = 0; seedEdge < boundaryRawEdges.Count; seedEdge++)
        {
            if (edgeVisited[seedEdge]) continue;
            var info = boundaryRawEdges[seedEdge];
            var cycle = new List<int>(16);
            int minTg = info.Rec.TgLo;
            int currV = info.Rec.TgLo;
            int currE = seedEdge;
            do
            {
                edgeVisited[currE] = true;
                if (currV < minTg) minTg = currV;
                cycle.Add(currV);
                TopoEdgeBuilderRecord r = boundaryRawEdges[currE].Rec;
                int nextV = r.TgLo == currV ? r.TgHi : r.TgLo;
                List<int> incNext = tgIncidentBoundaryEdges[nextV];
                int otherEdge = incNext[0] == currE ? incNext[1] : incNext[0];
                currV = nextV;
                currE = otherEdge;
            }
            while (!edgeVisited[currE]);

            if (cycle.Count < 3) return false;
            int minIdx = cycle.IndexOf(minTg);
            var rotated = new List<int>(cycle.Count + 1);
            for (int k = 0; k < cycle.Count; k++) rotated.Add(cycle[(minIdx + k) % cycle.Count]);
            rotated.Add(rotated[0]);
            corners.Add(rotated[0]);

            // Force at least two split points on a closed cycle before Douglas-Peucker.
            int farIdx = 1;
            double maxSq = -1.0;
            for (int k = 1; k < rotated.Count - 1; k++)
            {
                double sq = tgPos[rotated[k]].DistanceToSquared(tgPos[rotated[0]]);
                if (sq > maxSq) { maxSq = sq; farIdx = k; }
            }

            if (farIdx <= 1 || farIdx >= rotated.Count - 2) return false;
            corners.Add(rotated[farIdx]);

            bool OrientedFwd(int a, int b)
            {
                TopoEdgeBuilderRecord rec = edgeMap[FrozenMeshSource.CanonicalKey(a, b)];
                bool loToHi = rec.HalfAFrom == rec.TgLo && rec.HalfATo == rec.TgHi;
                bool aToBIsLoToHi = a < b;
                bool matchesRecA = (info.PatchA == facetPatch[rec.Facet0])
                    ? (aToBIsLoToHi ? loToHi : !loToHi)
                    : (aToBIsLoToHi ? !loToHi : loToHi);
                return matchesRecA;
            }

            var part1 = rotated.GetRange(0, farIdx + 1);
            var part2 = rotated.GetRange(farIdx, rotated.Count - farIdx);
            SimplifyAndEmitChain(part1, info.PatchA, -1, OrientedFwd(part1[0], part1[1]), false);
            SimplifyAndEmitChain(part2, info.PatchA, -1, OrientedFwd(part2[0], part2[1]), false);
        }

        // Assemble directed outer (CCW) and hole (CW) chain loops for every patch.
        var patches = new FrozenMultiPlanarPatch[patchCount];
        for (int pid = 0; pid < patchCount; pid++)
        {
            FrozenPlanarDomain dom = baseDomains[pid];
            var nextMap = new Dictionary<int, (int ChainId, int ToCorner, bool Reversed)>();
            var incoming = new HashSet<int>();
            int patchEdgeCount = 0;

            for (int ci = 0; ci < chains.Count; ci++)
            {
                FrozenMultiPlanarEdgeChain ch = chains[ci];
                bool fwd;
                if (ch.PatchA == pid) fwd = chainFirstSegDirs[ci].FwdA;
                else if (ch.PatchB == pid) fwd = chainFirstSegDirs[ci].FwdB;
                else continue;

                int fromC = fwd ? ch.StartTopoVertId : ch.EndTopoVertId;
                int toC = fwd ? ch.EndTopoVertId : ch.StartTopoVertId;
                bool reversed = !fwd;
                if (!nextMap.TryAdd(fromC, (ch.EdgeId, toC, reversed)) || !incoming.Add(toC))
                {
                    return false;
                }

                patchEdgeCount++;
            }

            if (patchEdgeCount < 3 || nextMap.Count != incoming.Count)
            {
                return false;
            }

            var visitedC = new HashSet<int>(nextMap.Count);
            var loops = new List<(FrozenMultiPlanarChainRef[] Chains, (double A, double B)[] ChartLoop, double Area)>();
            foreach (int seedC in nextMap.Keys)
            {
                if (!visitedC.Add(seedC)) continue;
                var loopChains = new List<FrozenMultiPlanarChainRef>(8);
                var loopChart = new List<(double A, double B)>(8);
                int cur = seedC;
                int guard = 0;
                while (true)
                {
                    if (++guard > nextMap.Count || !nextMap.TryGetValue(cur, out var step)) return false;
                    loopChains.Add(new FrozenMultiPlanarChainRef(step.ChainId, step.Reversed));
                    loopChart.Add(dom.ChartFromWorld(placement, tgPos[cur]));
                    if (step.ToCorner == seedC) break;
                    if (!visitedC.Add(step.ToCorner)) return false;
                    cur = step.ToCorner;
                }

                if (loopChains.Count < 3) return false;
                (double A, double B)[] arr = loopChart.ToArray();
                double area = ConformalPolygonClip2D.ComputeSignedArea2D(arr);
                if (!double.IsFinite(area) || Math.Abs(area) <= Math.Max(1e-12, 1e-12 * diag * diag))
                {
                    return false;
                }

                loops.Add((loopChains.ToArray(), arr, area));
            }

            int outerIdx = -1;
            double outerArea = 0.0;
            for (int li = 0; li < loops.Count; li++)
            {
                if (loops[li].Area > outerArea)
                {
                    outerArea = loops[li].Area;
                    outerIdx = li;
                }
            }

            if (outerIdx < 0)
            {
                return false;
            }

            (double A, double B)[] outerPoly = loops[outerIdx].ChartLoop;
            var holeChainsList = new List<FrozenMultiPlanarChainRef[]>(Math.Max(0, loops.Count - 1));
            var holePolysList = new List<(double A, double B)[]>(Math.Max(0, loops.Count - 1));
            double sumHoleArea = 0.0;
            for (int li = 0; li < loops.Count; li++)
            {
                if (li == outerIdx) continue;
                if (!(loops[li].Area < 0.0)) return false;
                (double A, double B)[] hPoly = loops[li].ChartLoop;
                for (int hi = 0; hi < hPoly.Length; hi++)
                {
                    if (!ConformalPolygonClip2D.IsPointInPolygonWithHoles(hPoly[hi].A, hPoly[hi].B, outerPoly, null))
                    {
                        return false;
                    }
                }

                sumHoleArea += -loops[li].Area;
                holeChainsList.Add(loops[li].Chains);
                holePolysList.Add(hPoly);
            }

            double netArea = outerArea - sumHoleArea;
            double areaTol = Math.Max(1e-9, 1e-6 * outerArea);
            if (!(netArea > areaTol) || Math.Abs(patchTriAreas[pid] - netArea) > areaTol)
            {
                return false;
            }

            patches[pid] = new FrozenMultiPlanarPatch(
                pid,
                dom with
                {
                    OuterLoopChart = outerPoly,
                    HoleLoopsChart = holePolysList.ToArray(),
                },
                loops[outerIdx].Chains,
                holeChainsList.ToArray());
        }

        assembly = new FrozenMultiPlanarAssembly(patches, chains.ToArray(), !hasAnyNaked);
        return true;
    }

}
