using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Performs conforming 3-edge seam-station fan splits and certificate reverification across welded patches.</summary>
internal static class RegionPatchSeamStitcher
{
    internal static ReconciledDemandResult ReconcilePatches(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        IReadOnlyList<ReconciledPatch> patches,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        DirectionalTensorStats? directionalStats = null)
    {
        ArgumentNullException.ThrowIfNull(field);
        TextureGeometryDemand.ValidateNeutral(neutral);
        TextureGeometryDemand.ValidateDomainBounds(uMin, uMax, vMin, vMax);
        if (!double.IsFinite(height))
        {
            throw new ArgumentOutOfRangeException(nameof(height), height, "Height must be finite.");
        }

        ArgumentNullException.ThrowIfNull(patches);
        if (patches.Count == 0)
        {
            throw new ArgumentException("At least one patch is required for reconciliation.", nameof(patches));
        }

        var watch = Stopwatch.StartNew();
        WeldedPatchSeamIndex welded = RegionPatchSeamWelder.WeldPatches(
            field, placement, neutral, height, patches, uMin, uMax, vMin, vMax);
        double uSpan = welded.USpan;
        double vSpan = welded.VSpan;
        double snapTolU = welded.SnapTolU;
        double snapTolV = welded.SnapTolV;
        int isoCount = welded.IsoCount;
        int dirCount = welded.DirCount;
        int strCount = welded.StrCount;
        int totalTris = welded.TotalTris;
        int weldedVertexCount = welded.WeldedVertexCount;
        int sampleEvaluations = welded.SampleEvaluations;
        List<DemandMeshVertex> globalVertices = welded.GlobalVertices;
        int[][] patchRemap = welded.PatchRemap;
        Dictionary<double, List<(double Coord, int Index)>> byU = welded.ByU;
        Dictionary<double, List<(double Coord, int Index)>> byV = welded.ByV;

        double parentAreaEps = 1e-24 * uSpan * vSpan;
        var outTriangles = new List<DemandMeshTriangle>(totalTris + (weldedVertexCount * 2));
        var patchRegions = new List<TextureDemandRegion>();
        var regionTriIndices = new List<(int PatchIdx, int TriIdx)>();
        var seamStationsA = new List<int>(16);
        var seamStationsB = new List<int>(16);
        var seamStationsC = new List<int>(16);
        var stepTriangles = new List<DemandMeshTriangle>(16);
        int seamSplitCount = 0;

        for (int p = 0; p < patches.Count; p++)
        {
            ReconciledPatch patch = patches[p];
            int[] remap = patchRemap[p];
            IReadOnlyList<DemandMeshTriangle> pTris = patch.Mesh.Triangles;
            int regionStart = patchRegions.Count;
            for (int ri = 0; ri < patch.Mesh.Regions.Count; ri++)
            {
                patchRegions.Add(patch.Mesh.Regions[ri]);
            }

            for (int ti = 0; ti < pTris.Count; ti++)
            {
                DemandMeshTriangle tri = pTris[ti];
                int ia = remap[tri.A];
                int ib = remap[tri.B];
                int ic = remap[tri.C];
                if (ia == ib || ib == ic || ia == ic)
                {
                    continue;
                }

                double cross = Cross2DUv(globalVertices[ia], globalVertices[ib], globalVertices[ic]);
                if (!double.IsFinite(cross) || Math.Abs(cross) <= parentAreaEps)
                {
                    continue;
                }

                if (cross < 0.0)
                {
                    (ib, ic) = (ic, ib);
                }

                seamStationsA.Clear();
                seamStationsB.Clear();
                seamStationsC.Clear();
                RegionPatchSeamWelder.CollectInteriorSeamStations(ia, ib, globalVertices, byU, byV, snapTolU, snapTolV, seamStationsA);
                RegionPatchSeamWelder.CollectInteriorSeamStations(ib, ic, globalVertices, byU, byV, snapTolU, snapTolV, seamStationsB);
                RegionPatchSeamWelder.CollectInteriorSeamStations(ic, ia, globalVertices, byU, byV, snapTolU, snapTolV, seamStationsC);

                if (seamStationsA.Count == 0 && seamStationsB.Count == 0 && seamStationsC.Count == 0)
                {
                    outTriangles.Add(new DemandMeshTriangle(ia, ib, ic));
                    continue;
                }

                seamSplitCount++;
                stepTriangles.Clear();

                // Step 1: Split AB opposite C.
                if (seamStationsA.Count > 0)
                {
                    int prev = ia;
                    for (int s = 0; s < seamStationsA.Count; s++)
                    {
                        int cur = seamStationsA[s];
                        stepTriangles.Add(new DemandMeshTriangle(prev, cur, ic));
                        prev = cur;
                    }

                    stepTriangles.Add(new DemandMeshTriangle(prev, ib, ic));
                }
                else
                {
                    stepTriangles.Add(new DemandMeshTriangle(ia, ib, ic));
                }

                // Step 2: Split BC on whichever sub-triangle owns (ib, ic) (only its (B, C) edge can contain ib->ic).
                if (seamStationsB.Count > 0)
                {
                    int idx = stepTriangles.Count - 1;
                    DemandMeshTriangle target = stepTriangles[idx];
                    stepTriangles.RemoveAt(idx);
                    int opp = target.A;
                    int prev = target.B;
                    for (int s = 0; s < seamStationsB.Count; s++)
                    {
                        int cur = seamStationsB[s];
                        stepTriangles.Add(new DemandMeshTriangle(opp, prev, cur));
                        prev = cur;
                    }

                    stepTriangles.Add(new DemandMeshTriangle(opp, prev, target.C));
                }

                // Step 3: Split CA on whichever sub-triangle owns (ic, ia) (the first triangle whose (C, A) edge is ic->ia).
                if (seamStationsC.Count > 0)
                {
                    int targetIdx = -1;
                    for (int sIdx = 0; sIdx < stepTriangles.Count; sIdx++)
                    {
                        if (stepTriangles[sIdx].C == ic && stepTriangles[sIdx].A == ia)
                        {
                            targetIdx = sIdx;
                            break;
                        }
                    }

                    if (targetIdx >= 0)
                    {
                        DemandMeshTriangle target = stepTriangles[targetIdx];
                        stepTriangles.RemoveAt(targetIdx);
                        int opp = target.B;
                        int prev = target.C;
                        for (int s = 0; s < seamStationsC.Count; s++)
                        {
                            int cur = seamStationsC[s];
                            stepTriangles.Add(new DemandMeshTriangle(opp, prev, cur));
                            prev = cur;
                        }

                        stepTriangles.Add(new DemandMeshTriangle(opp, prev, target.A));
                    }
                }

                for (int k = 0; k < stepTriangles.Count; k++)
                {
                    DemandMeshTriangle st = stepTriangles[k];
                    double sCross = Cross2DUv(globalVertices[st.A], globalVertices[st.B], globalVertices[st.C]);
                    if (double.IsFinite(sCross) && sCross > 0.0)
                    {
                        int outIdx = outTriangles.Count;
                        outTriangles.Add(st);
                        if (height != 0.0 && patch.Mesh.Regions.Count > 0)
                        {
                            regionTriIndices.Add((p, outIdx));
                        }
                    }
                }
            }

            // Reverify boundary split triangles against owning regions so CertifiedBoundMm >= ObservedResidualMm holds strictly.
            if (height != 0.0 && regionTriIndices.Count > 0)
            {
                double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
                int regionEnd = patchRegions.Count;
                for (int rti = regionTriIndices.Count - 1; rti >= 0 && regionTriIndices[rti].PatchIdx == p; rti--)
                {
                    DemandMeshTriangle st = outTriangles[regionTriIndices[rti].TriIdx];
                    DemandMeshVertex va = globalVertices[st.A];
                    DemandMeshVertex vb = globalVertices[st.B];
                    DemandMeshVertex vc = globalVertices[st.C];
                    double cu = (va.U + vb.U + vc.U) / 3.0;
                    double cv = (va.V + vb.V + vc.V) / 3.0;
                    double zReal = height * (field.SampleRepeatSmooth(cu, cv) - neutralShift);
                    sampleEvaluations++;
                    double obs = Math.Abs(((va.Z + vb.Z + vc.Z) / 3.0) - zReal);

                    for (int ri = regionStart; ri < regionEnd; ri++)
                    {
                        TextureDemandRegion reg = patchRegions[ri];
                        if (cu >= reg.UMin - snapTolU && cu <= reg.UMax + snapTolU &&
                            cv >= reg.VMin - snapTolV && cv <= reg.VMax + snapTolV)
                        {
                            if (obs > reg.ObservedResidualMm)
                            {
                                if (reg.Kind != TextureDemandKind.Uncertified && obs > reg.CertifiedBoundMm + 1e-12)
                                {
                                    patchRegions[ri] = reg with
                                    {
                                        Kind = TextureDemandKind.Uncertified,
                                        CertifiedBoundMm = double.NaN,
                                        ObservedResidualMm = obs,
                                        UnresolvedDemandMm = Math.Max(obs, Math.Abs(height) * 1e-12),
                                    };
                                }
                                else if (reg.Kind == TextureDemandKind.Uncertified)
                                {
                                    patchRegions[ri] = reg with
                                    {
                                        ObservedResidualMm = obs,
                                        UnresolvedDemandMm = Math.Max(reg.UnresolvedDemandMm, obs),
                                    };
                                }
                                else
                                {
                                    patchRegions[ri] = reg with { ObservedResidualMm = obs };
                                }
                            }

                            break;
                        }
                    }
                }
            }
        }

        watch.Stop();

        int interiorCertifiedSites = CountReconciledInteriorSites(patches, patchRegions, globalVertices, byU, byV);

        DemandMeshMetrics baseMetrics = AggregatePatchMetrics(patches, sampleEvaluations, watch.Elapsed.TotalMilliseconds);
        DemandMeshMetrics finalMetrics = RegionMeshReconciler.SummarizeMetrics(
            patchRegions, globalVertices.Count, outTriangles.Count, interiorCertifiedSites, baseMetrics);

        var combinedMesh = new DemandMeshResult(patchRegions, globalVertices, outTriangles, finalMetrics);
        DemandRegionFamily primaryFamily = ResolvePrimaryFamily(isoCount, dirCount, strCount);
        var breakdown = new ReconciledFamilyBreakdown(isoCount, dirCount, strCount, seamSplitCount, weldedVertexCount);
        return new ReconciledDemandResult(combinedMesh, primaryFamily, breakdown, directionalStats);
    }

    private static DemandMeshMetrics AggregatePatchMetrics(
        IReadOnlyList<ReconciledPatch> patches,
        int extraEvaluations,
        double mergeElapsedMs)
    {
        int init = 0;
        int pyr = 0;
        int aff = 0;
        int maxScan = 0;
        int totHalo = 0;
        int evals = extraEvaluations;
        int resOps = 0;
        double anMs = 0.0;
        double mrgMs = mergeElapsedMs;
        double bldMs = 0.0;
        double totMs = mergeElapsedMs;

        for (int i = 0; i < patches.Count; i++)
        {
            DemandMeshMetrics m = patches[i].Mesh.Metrics;
            init += m.InitialCellCount;
            pyr += m.PyramidQueries;
            aff += m.AffineResidualChecks;
            if (m.MaxTexelsScanned > maxScan) maxScan = m.MaxTexelsScanned;
            totHalo += m.TotalHaloTexelsScanned;
            evals += m.TextureSampleEvaluations;
            resOps += m.ResidualRefinementOps;
            anMs += m.AnalysisElapsedMs;
            mrgMs += m.MergeElapsedMs;
            bldMs += m.ConstructionElapsedMs;
            totMs += m.TotalElapsedMs;
        }

        return new DemandMeshMetrics(
            init, 0, 0, 0, 0, 0, 0, 0, 0,
            pyr, aff, maxScan, totHalo, evals, resOps,
            0.0, 0.0, 0.0, anMs, mrgMs, bldMs, totMs);
    }

    private static int CountReconciledInteriorSites(
        IReadOnlyList<ReconciledPatch> patches,
        List<TextureDemandRegion> allRegions,
        List<DemandMeshVertex> vertices,
        Dictionary<double, List<(double Coord, int Index)>> byU,
        Dictionary<double, List<(double Coord, int Index)>> byV)
    {
        int count = 0;
        var isoRegions = new List<TextureDemandRegion>();
        int regionOffset = 0;

        for (int p = 0; p < patches.Count; p++)
        {
            ReconciledPatch patch = patches[p];
            int regCount = patch.Mesh.Regions.Count;
            if (patch.Family == DemandRegionFamily.Isotropic)
            {
                for (int i = 0; i < regCount; i++)
                {
                    TextureDemandRegion r = allRegions[regionOffset + i];
                    if (r.Kind != TextureDemandKind.Uncertified)
                    {
                        isoRegions.Add(r);
                    }
                }
            }
            else
            {
                count += patch.Mesh.Metrics.InteriorTextureSitesOnCertifiedRegions;
            }

            regionOffset += regCount;
        }

        if (isoRegions.Count == 0)
        {
            return count;
        }

        for (int vi = 0; vi < vertices.Count; vi++)
        {
            DemandMeshVertex v = vertices[vi];
            if (byU.ContainsKey(v.U) || byV.ContainsKey(v.V))
            {
                continue;
            }

            for (int ri = 0; ri < isoRegions.Count; ri++)
            {
                TextureDemandRegion r = isoRegions[ri];
                double epsU = 1e-11 * Math.Max(1.0, r.UMax - r.UMin);
                double epsV = 1e-11 * Math.Max(1.0, r.VMax - r.VMin);
                if (v.U > r.UMin + epsU && v.U < r.UMax - epsU &&
                    v.V > r.VMin + epsV && v.V < r.VMax - epsV)
                {
                    count++;
                    break;
                }
            }
        }

        return count;
    }

    private static DemandRegionFamily ResolvePrimaryFamily(int isoCount, int dirCount, int strCount)
    {
        int active = (isoCount > 0 ? 1 : 0) + (dirCount > 0 ? 1 : 0) + (strCount > 0 ? 1 : 0);
        if (active > 1) return DemandRegionFamily.Mixed;
        if (dirCount > 0) return DemandRegionFamily.Directional;
        if (strCount > 0) return DemandRegionFamily.Structured2D;
        return DemandRegionFamily.Isotropic;
    }

    private static double Cross2DUv(DemandMeshVertex a, DemandMeshVertex b, DemandMeshVertex c) =>
        ((b.U - a.U) * (c.V - a.V)) - ((b.V - a.V) * (c.U - a.U));
}
