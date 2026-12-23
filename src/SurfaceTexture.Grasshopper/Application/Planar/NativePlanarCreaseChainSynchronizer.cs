using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Phase-1 shared-chain station collection and patch-input assembly for multi-planar crease stitching.</summary>
internal static class NativePlanarCreaseChainSynchronizer
{
    internal static bool CollectAndCollapsePhase1(
        AutoSpatialMappingDefinition spatial, FrozenMultiPlanarAssembly assembly,
        List<(double X, double Y)>[] chartVertsByPatch, List<(int A, int B, int C)>[] trisByPatch,
        List<int>[] tagsByPatch, List<(int EdgeIndex, double S)?>[] stationsByPatch,
        Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg>[] segsByPatch,
        out Dictionary<(int Lo, int Hi), int>[] boundaryTriByEdgePerPatch,
        out Dictionary<int, List<(int Lo, int Hi)>>[] segsByChainPerPatch,
        out double[]?[] orderedInteriorStationsByChain,
        out int totalSeamTris,
        out string? failureDetail)
    {
        int patchCount = assembly.Patches.Length;
        int chainCount = assembly.EdgeChains.Length;
        SpatialProjectionPlacement placement = spatial.Placement;
        failureDetail = null;
        totalSeamTris = 0;
        boundaryTriByEdgePerPatch = new Dictionary<(int Lo, int Hi), int>[patchCount];
        segsByChainPerPatch = new Dictionary<int, List<(int Lo, int Hi)>>[patchCount];
        orderedInteriorStationsByChain = new double[chainCount][];
        var segKeysByChainVertPerPatch = new Dictionary<(int ChainId, int Vert), List<(int Lo, int Hi)>>[patchCount];
        var incidentTrisByBoundaryVertPerPatch = new Dictionary<int, List<int>>[patchCount];

        for (int pid = 0; pid < patchCount; pid++)
        {
            NativePlanarBoundaryChainGeometry.BuildPatchBoundaryLookups(
                segsByPatch[pid],
                trisByPatch[pid],
                includePhase1IncidentLookups: true,
                out boundaryTriByEdgePerPatch[pid],
                out segsByChainPerPatch[pid],
                out segKeysByChainVertPerPatch[pid],
                out incidentTrisByBoundaryVertPerPatch[pid]);
        }

        // Phase 1: synchronize each shared edge chain in sorted parameter space using two-pointer merge
        // and local incident-triangle adjacency before any boundary edges are split.
        var rawStationsA = new List<double>(16);
        var uniqueA = new List<double>(16);
        var rawStationsB = new List<(double S, int Vert)>(16);
        var seenVertsB = new HashSet<int>();
        var unmatchedB = new List<double>(16);
        var finalMerged = new List<double>(32);

        for (int chainId = 0; chainId < chainCount; chainId++)
        {
            FrozenMultiPlanarEdgeChain ch = assembly.EdgeChains[chainId];
            if (ch.PatchB < 0)
            {
                continue;
            }

            double chainLen = ch.StartWorld.DistanceTo(ch.EndWorld);
            if (!(chainLen > 0.0))
            {
                failureDetail = $"Shared edge chain {chainId} has zero length.";
                return false;
            }

            rawStationsA.Clear();
            uniqueA.Clear();
            rawStationsB.Clear();
            seenVertsB.Clear();
            unmatchedB.Clear();
            finalMerged.Clear();

            if (segsByChainPerPatch[ch.PatchA].TryGetValue(chainId, out List<(int Lo, int Hi)>? keysA))
            {
                List<(int EdgeIndex, double S)?> stListA = stationsByPatch[ch.PatchA];
                Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> segMapA = segsByPatch[ch.PatchA];
                for (int ki = 0; ki < keysA.Count; ki++)
                {
                    (int lo, int hi) = keysA[ki];
                    CanonicalClipEdgeSeg seg = segMapA[(lo, hi)];
                    double sLo = stListA[lo] is { } vsLo && vsLo.EdgeIndex == chainId ? vsLo.S : seg.SLo;
                    if (sLo > 1e-12 && sLo < 1.0 - 1e-12) rawStationsA.Add(sLo);
                    double sHi = stListA[hi] is { } vsHi && vsHi.EdgeIndex == chainId ? vsHi.S : seg.SHi;
                    if (sHi > 1e-12 && sHi < 1.0 - 1e-12) rawStationsA.Add(sHi);
                }
            }

            if (segsByChainPerPatch[ch.PatchB].TryGetValue(chainId, out List<(int Lo, int Hi)>? keysB))
            {
                List<(int EdgeIndex, double S)?> stListB = stationsByPatch[ch.PatchB];
                Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> segMapB = segsByPatch[ch.PatchB];
                for (int ki = 0; ki < keysB.Count; ki++)
                {
                    (int lo, int hi) = keysB[ki];
                    CanonicalClipEdgeSeg seg = segMapB[(lo, hi)];
                    double sLo = stListB[lo] is { } vsLo && vsLo.EdgeIndex == chainId ? vsLo.S : seg.SLo;
                    if (sLo > 1e-12 && sLo < 1.0 - 1e-12 && seenVertsB.Add(lo)) rawStationsB.Add((sLo, lo));
                    double sHi = stListB[hi] is { } vsHi && vsHi.EdgeIndex == chainId ? vsHi.S : seg.SHi;
                    if (sHi > 1e-12 && sHi < 1.0 - 1e-12 && seenVertsB.Add(hi)) rawStationsB.Add((sHi, hi));
                }
            }

            // Deduplicate within Float32 precision only when proven representable and safe on PatchB.
            double maxAbsCoord = Math.Max(1.0, Math.Max(ch.StartWorld.DistanceTo(Point3d.Origin), ch.EndWorld.DistanceTo(Point3d.Origin)));
            double worldTol = 4.0 * Math.Max(1e-7, (double)(float)maxAbsCoord * 1.1920929e-7);
            double sSnapTol = Math.Min(1e-4, worldTol / chainLen);

            rawStationsA.Sort();
            for (int i = 0; i < rawStationsA.Count; i++)
            {
                if (uniqueA.Count == 0 || Math.Abs(rawStationsA[i] - uniqueA[^1]) > 1e-12)
                {
                    uniqueA.Add(rawStationsA[i]);
                }
            }

            rawStationsB.Sort((x, y) =>
            {
                int cmp = x.S.CompareTo(y.S);
                return cmp != 0 ? cmp : x.Vert.CompareTo(y.Vert);
            });

            // Safely snap PatchB stations onto existing stations in O(1) amortized time using local adjacency.
            List<(double X, double Y)> vertsB = chartVertsByPatch[ch.PatchB];
            List<(int A, int B, int C)> trisB = trisByPatch[ch.PatchB];
            Dictionary<int, List<int>> incidentByVertB = incidentTrisByBoundaryVertPerPatch[ch.PatchB];
            Dictionary<(int ChainId, int Vert), List<(int Lo, int Hi)>> chainVertSegsB = segKeysByChainVertPerPatch[ch.PatchB];
            Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> pSegsB = segsByPatch[ch.PatchB];

            int ia = 0;
            for (int i = 0; i < rawStationsB.Count; i++)
            {
                (double sB, int vertB) = rawStationsB[i];
                double? candS = null;
                double nearestDiff = double.PositiveInfinity;

                if (uniqueA.Count > 0)
                {
                    while (ia + 1 < uniqueA.Count && uniqueA[ia + 1] <= sB)
                    {
                        ia++;
                    }

                    double d0 = Math.Abs(uniqueA[ia] - sB);
                    candS = uniqueA[ia];
                    nearestDiff = d0;
                    if (ia + 1 < uniqueA.Count)
                    {
                        double d1 = Math.Abs(uniqueA[ia + 1] - sB);
                        if (d1 < nearestDiff)
                        {
                            nearestDiff = d1;
                            candS = uniqueA[ia + 1];
                        }
                    }
                }

                if (unmatchedB.Count > 0)
                {
                    double dLastB = Math.Abs(unmatchedB[^1] - sB);
                    if (dLastB < nearestDiff)
                    {
                        nearestDiff = dLastB;
                        candS = unmatchedB[^1];
                    }
                }

                if (candS.HasValue && nearestDiff <= 1e-12)
                {
                    continue;
                }

                if (candS.HasValue && nearestDiff <= sSnapTol)
                {
                    double targetS = candS.Value;
                    Point3d targetWp = ch.StartWorld + (targetS * (ch.EndWorld - ch.StartWorld));
                    (double nx, double ny) = assembly.Patches[ch.PatchB].Domain.ChartFromWorld(placement, targetWp);
                    incidentByVertB.TryGetValue(vertB, out List<int>? incidentTris);
                    if (NativePlanarBoundaryChainGeometry.AllIncidentTrianglesPositive2D(vertsB, trisB, incidentTris, vertB, nx, ny))
                    {
                        vertsB[vertB] = (nx, ny);
                        stationsByPatch[ch.PatchB][vertB] = (chainId, targetS);
                        if (chainVertSegsB.TryGetValue((chainId, vertB), out List<(int Lo, int Hi)>? vertKeys))
                        {
                            for (int ki = 0; ki < vertKeys.Count; ki++)
                            {
                                (int lo, int hi) = vertKeys[ki];
                                CanonicalClipEdgeSeg seg = pSegsB[(lo, hi)];
                                pSegsB[(lo, hi)] = vertB == lo
                                    ? seg with { SLo = targetS }
                                    : seg with { SHi = targetS };
                            }
                        }

                        continue;
                    }
                }

                unmatchedB.Add(sB);
            }

            // O(|A| + |B|) linear two-pointer merge with 1e-12 dedup -> OrderedStationIds 0..M-1.
            int pA = 0;
            int pB = 0;
            while (pA < uniqueA.Count || pB < unmatchedB.Count)
            {
                double next = pB >= unmatchedB.Count || (pA < uniqueA.Count && uniqueA[pA] <= unmatchedB[pB])
                    ? uniqueA[pA++]
                    : unmatchedB[pB++];
                if (finalMerged.Count == 0 || Math.Abs(next - finalMerged[^1]) > 1e-12)
                {
                    finalMerged.Add(next);
                }
            }

            orderedInteriorStationsByChain[chainId] = finalMerged.ToArray();
        }

        // Collapse shared-chain micro-segments whose endpoints share a canonical station before Phase 2 edge splitting.
        for (int pid = 0; pid < patchCount; pid++)
        {
            if (!NativePlanarBoundaryChainGeometry.TryCollapseZeroSpanSharedChainSegments(
                    assembly.EdgeChains, orderedInteriorStationsByChain, chartVertsByPatch[pid],
                    trisByPatch[pid], tagsByPatch[pid], stationsByPatch[pid], segsByPatch[pid], out bool collapsedAny))
            {
                failureDetail = $"Shared crease zero-span boundary collapse failed on patch {pid}.";
                return false;
            }

            if (collapsedAny)
            {
                NativePlanarBoundaryChainGeometry.BuildPatchBoundaryLookups(
                    segsByPatch[pid], trisByPatch[pid], includePhase1IncidentLookups: false,
                    out boundaryTriByEdgePerPatch[pid], out segsByChainPerPatch[pid], out _, out _);
            }
        }
        totalSeamTris = WholeItemTriangleBudget.SumTriangles(trisByPatch);
        return true;
    }

    internal static bool TryBuildPatchInputs(
        AutoSpatialMappingDefinition spatial, FrozenMultiPlanarAssembly assembly,
        SpatialProjectionField field, TextureNeutral neutral, double height,
        List<(double X, double Y)>[] chartVertsByPatch, List<(int A, int B, int C)>[] trisByPatch,
        List<int>[] tagsByPatch, List<(int EdgeIndex, double S)?>[] stationsByPatch,
        Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg>[] segsByPatch,
        double[]?[] orderedInteriorStationsByChain,
        out SharedCreasePatchInput[] patchInputs, out Point2d[][] planeUvsByPatch, out string? failureDetail)
    {
        int patchCount = assembly.Patches.Length; SpatialProjectionPlacement placement = spatial.Placement;
        patchInputs = new SharedCreasePatchInput[patchCount];
        planeUvsByPatch = new Point2d[patchCount][];
        failureDetail = null;

        for (int pid = 0; pid < patchCount; pid++)
        {
            FrozenMultiPlanarPatch patch = assembly.Patches[pid];
            List<(double X, double Y)> pVerts = chartVertsByPatch[pid];
            List<int> pTags = tagsByPatch[pid];
            List<(int EdgeIndex, double S)?> pStations = stationsByPatch[pid];
            Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> pSegs = segsByPatch[pid];

            int vCount = pVerts.Count;
            var sites = new CanonicalSiteKey[vCount];
            var basePts = new Point3d[vCount];
            var normals = new Vector3d[vCount];
            var disps = new double[vCount];
            var planeUvs = new Point2d[vCount];

            // Pre-bind every shared-edge boundary vertex from CanonicalSegments & CanonicalVertexStations.
            var boundChainVertex = new (int ChainId, double S)?[vCount];
            for (int vi = 0; vi < vCount; vi++)
            {
                if (pStations[vi] is { } st && assembly.EdgeChains[st.EdgeIndex].PatchB >= 0)
                {
                    boundChainVertex[vi] = st;
                }
            }

            foreach (KeyValuePair<(int Lo, int Hi), CanonicalClipEdgeSeg> kvp in pSegs)
            {
                int eid = kvp.Value.EdgeIndex;
                if (assembly.EdgeChains[eid].PatchB < 0) continue;
                boundChainVertex[kvp.Key.Lo] ??= (eid, kvp.Value.SLo);
                boundChainVertex[kvp.Key.Hi] ??= (eid, kvp.Value.SHi);
            }

            for (int vi = 0; vi < vCount; vi++)
            {
                Point3d p0;
                Point2d uv;
                int tag = pTags[vi];
                if (tag >= 0)
                {
                    sites[vi] = new CanonicalSiteKey(CanonicalSiteKind.SharedCorner, tag, 0);
                    (double ca, double cb) = pVerts[vi];
                    p0 = patch.Domain.WorldFromChart(placement, ca, cb);
                    uv = patch.Domain.PlaneUvFromChart(placement, ca, cb);
                }
                else if (boundChainVertex[vi] is { } cbv)
                {
                    double[]? chainStations = orderedInteriorStationsByChain[cbv.ChainId];
                    int orderedIdx = chainStations is null ? -1 : NativePlanarBoundaryChainGeometry.FindOrderedStationIndex(chainStations, cbv.S, 1e-11);
                    if (chainStations is null || orderedIdx < 0)
                    {
                        failureDetail = $"Shared chain {cbv.ChainId} on patch {pid} missed ordered station mapping at s={cbv.S:R}.";
                        return false;
                    }

                    FrozenMultiPlanarEdgeChain ch = assembly.EdgeChains[cbv.ChainId];
                    double exactS = chainStations[orderedIdx];
                    sites[vi] = new CanonicalSiteKey(CanonicalSiteKind.SharedEdgeStation, cbv.ChainId, orderedIdx);
                    p0 = ch.StartWorld + (exactS * (ch.EndWorld - ch.StartWorld));
                    Vector3d rel = p0 - patch.Domain.Origin;
                    uv = new Point2d(Vector3d.Multiply(rel, patch.Domain.AxisU), Vector3d.Multiply(rel, patch.Domain.AxisV));
                }
                else
                {
                    sites[vi] = new CanonicalSiteKey(CanonicalSiteKind.Interior, pid, vi);
                    (double ca, double cb) = pVerts[vi];
                    p0 = patch.Domain.WorldFromChart(placement, ca, cb);
                    uv = patch.Domain.PlaneUvFromChart(placement, ca, cb);
                }

                double disp = 0.0;
                if (height != 0.0)
                {
                    if (!spatial.TryProject(p0.X, p0.Y, p0.Z,
                            patch.Domain.Normal.X, patch.Domain.Normal.Y, patch.Domain.Normal.Z,
                            out SpatialProjectionCoordinates coords) ||
                        !field.TryDisplacement(coords, neutral, height, out disp))
                    {
                        failureDetail = $"Triplanar projection or displacement evaluation failed at patch {pid} vertex {vi}.";
                        return false;
                    }
                }

                if (!p0.IsValid || !double.IsFinite(disp) || !double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                {
                    failureDetail = $"Non-finite vertex evaluation on patch {pid} vertex {vi}.";
                    return false;
                }

                basePts[vi] = p0;
                normals[vi] = patch.Domain.Normal;
                disps[vi] = disp;
                planeUvs[vi] = uv;
            }

            // Ensure outward base winding matches patch.Domain.Normal.
            List<(int A, int B, int C)> pTris = trisByPatch[pid];
            var orientedTris = new (int A, int B, int C)[pTris.Count];
            for (int ti = 0; ti < pTris.Count; ti++)
            {
                (int a, int b, int c) = pTris[ti];
                double dot = Vector3d.Multiply(
                    Vector3d.CrossProduct(basePts[b] - basePts[a], basePts[c] - basePts[a]),
                    patch.Domain.Normal);
                if (!double.IsFinite(dot) || Math.Abs(dot) <= 1e-18)
                {
                    failureDetail = $"Degenerate triangle {ti} on patch {pid} during winding verification.";
                    return false;
                }

                orientedTris[ti] = dot >= 0.0 ? (a, b, c) : (a, c, b);
            }

            planeUvsByPatch[pid] = planeUvs;
            patchInputs[pid] = new SharedCreasePatchInput(pid, sites, basePts, normals, disps, orientedTris);
        }

        return true;
    }
}
