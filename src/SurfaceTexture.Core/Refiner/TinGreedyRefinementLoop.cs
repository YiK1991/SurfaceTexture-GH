using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Priority-queue greedy data-dependent TIN refinement loop.</summary>
internal static class TinGreedyRefinementLoop
{
    internal static void RefineGreedyDataDependentTin(DataDependentTinMesh mesh, 
        DemandFieldIndex index,
        double errorAllowanceMm,
        double minSubTexelSpan,
        int maxOutputTriangles,
        ref int sampleEvaluations,
        out int dataDependentFlips,
        out int residualRefinementOps,
        int maxResidualRefinementOps,
        out TinStopReason stopReason,
        bool stage2BernsteinPolish = false,
        bool enableNarrowAFastPath = true)
    {
        mesh._lastStage2Stats = default;
        dataDependentFlips = 0;
        residualRefinementOps = 0;
        double absHeight = Math.Abs(mesh._height);
        double globalAllow = Math.Max(1e-7, errorAllowanceMm);
        if (absHeight <= 1e-15)
        {
            stopReason = TinStopReason.QueueDrained;
            TinSiteInsertionAndFlips.FinalizeTinLeaves(mesh, absHeight, globalAllow, cachedStates: null, ref sampleEvaluations);
            return;
        }

        maxResidualRefinementOps = Math.Max(0, maxResidualRefinementOps);

        double minDist2 = Math.Max(1e-6, minSubTexelSpan * minSubTexelSpan);
        double minAltStop = Math.Max(0.02, minSubTexelSpan);

        var triStates = new List<DataDependentTinMesh.TriRefineState>(Math.Max(64, mesh._triangles.Count));

        var pq = new PriorityQueue<int, (double NegRatio, double NegArea2, int Stamp)>();
        int nextStamp = 0;

        void EnsureCapacity(int count)
        {
            while (triStates.Count < count)
            {
                triStates.Add(new DataDependentTinMesh.TriRefineState
                {
                    ErrMm = 0.0,
                    CertBoundMm = double.NaN,
                    Ratio = 0.0,
                    BestX = 0.0,
                    BestY = 0.0,
                    EdgeHint = -1,
                    Stamp = -1,
                    Stuck = false,
                });
            }
        }

        void EvaluateAndMaybeEnqueue(int triIdx, ref int evals)
        {
            if (!mesh.IsActive(triIdx))
            {
                return;
            }

            EnsureCapacity(mesh._triangles.Count);
            if (triStates[triIdx].Stuck)
            {
                return;
            }

            DataDependentTinMesh.TriNode tri = mesh._triangles[triIdx];
            double area2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, tri.V2);
            TinAssessment res = TinSiteInsertionAndFlips.AssessTriangleSites(mesh, 
                tri.V0,
                tri.V1,
                tri.V2,
                tri.C0,
                tri.C1,
                tri.C2,
                double.PositiveInfinity,
                ref evals);

            ref DataDependentTinMesh.TriRefineState st = ref System.Runtime.InteropServices.CollectionsMarshal.AsSpan(triStates)[triIdx];
            st.ErrMm = res.ObservedMm;
            st.CertBoundMm = res.CertifiedBoundMm;
            st.Ratio = res.Ratio;
            st.BestX = res.BestX;
            st.BestY = res.BestY;
            st.EdgeHint = (sbyte)res.EdgeHint;

            if (res.Ratio > 1.0)
            {
                int stamp = nextStamp++;
                st.Stamp = stamp;
                pq.Enqueue(triIdx, (-res.Ratio, -area2, stamp));
            }
        }

        for (int t = 0; t < mesh._triangles.Count; t++)
        {
            EvaluateAndMaybeEnqueue(t, ref sampleEvaluations);
        }

        var cavityTris = new List<int>(16);
        var touchedTris = new List<int>(32);
        bool sawNoAdmissibleSite = false;

        while (pq.Count > 0 && residualRefinementOps < maxResidualRefinementOps && mesh._activeTriangles + 4 <= maxOutputTriangles)
        {
            if (!pq.TryDequeue(out int t, out (double NegRatio, double NegArea2, int Stamp) pqKey) || !mesh.IsActive(t) || triStates[t].Stamp != pqKey.Stamp || triStates[t].Stuck)
            {
                continue;
            }

            if (triStates[t].Ratio <= 1.0)
            {
                continue;
            }

            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            double area2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, tri.V2);
            TinSite v0 = mesh._vertices[tri.V0];
            TinSite v1 = mesh._vertices[tri.V1];
            TinSite v2 = mesh._vertices[tri.V2];
            double l0 = Math.Sqrt(((v2.X - v1.X) * (v2.X - v1.X)) + ((v2.Y - v1.Y) * (v2.Y - v1.Y)));
            double l1 = Math.Sqrt(((v0.X - v2.X) * (v0.X - v2.X)) + ((v0.Y - v2.Y) * (v0.Y - v2.Y)));
            double l2 = Math.Sqrt(((v1.X - v0.X) * (v1.X - v0.X)) + ((v1.Y - v0.Y) * (v1.Y - v0.Y)));
            double maxEdge = Math.Max(l0, Math.Max(l1, l2));
            double minAlt = area2 / Math.Max(1e-12, maxEdge);

            if (maxEdge <= minSubTexelSpan * 2.0 || area2 <= mesh._minCrossTexel * 16.0)
            {
                System.Runtime.InteropServices.CollectionsMarshal.AsSpan(triStates)[t].Stuck = true;
                sawNoAdmissibleSite = true;
                continue;
            }

            double bx = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(triStates)[t].BestX;
            double by = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(triStates)[t].BestY;
            int edgeHint = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(triStates)[t].EdgeHint;

            // Classify whether site should split an edge (prevents slivers near edges and honors boundary splits).
            int splitEdge = edgeHint;
            if (splitEdge < 0)
            {
                if (bx <= mesh._xDomMin + 0.04)
                {
                    splitEdge = TinBoundaryEdgeRefiner.FindOuterEdgeOnSide(mesh, tri, DataDependentTinMesh.BoundarySide.Left);
                }

                if (splitEdge < 0 && bx >= mesh._xDomMax - 0.04)
                {
                    splitEdge = TinBoundaryEdgeRefiner.FindOuterEdgeOnSide(mesh, tri, DataDependentTinMesh.BoundarySide.Right);
                }

                if (splitEdge < 0 && by <= mesh._yDomMin + 0.04)
                {
                    splitEdge = TinBoundaryEdgeRefiner.FindOuterEdgeOnSide(mesh, tri, DataDependentTinMesh.BoundarySide.Bottom);
                }

                if (splitEdge < 0 && by >= mesh._yDomMax - 0.04)
                {
                    splitEdge = TinBoundaryEdgeRefiner.FindOuterEdgeOnSide(mesh, tri, DataDependentTinMesh.BoundarySide.Top);
                }
            }

            if (splitEdge < 0)
            {
                double w0 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V1, tri.V2, bx, by) / Math.Max(1e-20, area2);
                double w1 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V2, tri.V0, bx, by) / Math.Max(1e-20, area2);
                double w2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, bx, by) / Math.Max(1e-20, area2);
                double d0 = Math.Abs(w0) * area2 / Math.Max(1e-12, l0);
                double d1 = Math.Abs(w1) * area2 / Math.Max(1e-12, l1);
                double d2 = Math.Abs(w2) * area2 / Math.Max(1e-12, l2);
                if (d0 <= 0.10 && w0 < 0.025) splitEdge = 0;
                if (d1 <= 0.10 && w1 < 0.025)
                {
                    if (splitEdge < 0 || d1 < d0) splitEdge = 1;
                }
                if (d2 <= 0.10 && w2 < 0.025)
                {
                    if (splitEdge < 0 || d2 < Math.Min(d0, d1)) splitEdge = 2;
                }
            }

            cavityTris.Clear();
            touchedTris.Clear();
            bool useDelaunay = area2 > 8192.0;
            int insertedV = -1;
            bool inserted = false;

            if (splitEdge >= 0)
            {
                inserted = TinSiteInsertionAndFlips.TrySplitEdgeForTinSite(mesh, 
                    t,
                    splitEdge,
                    bx,
                    by,
                    minDist2,
                    useDelaunay,
                    cavityTris,
                    out insertedV,
                    ref sampleEvaluations,
                    useDelaunay ? null : triStates);
            }

            if (!inserted && minAlt >= Math.Max(minAltStop, 0.03 * maxEdge))
            {
                inserted = TinSiteInsertionAndFlips.TryInsertInteriorForTinSite(mesh, 
                    t,
                    bx,
                    by,
                    minDist2,
                    useDelaunay,
                    cavityTris,
                    out insertedV,
                    ref sampleEvaluations);
            }

            if (!inserted)
            {
                int longestEdge = l0 >= l1 && l0 >= l2 ? 0 : (l1 >= l2 ? 1 : 2);
                DataDependentTinMesh.GetEdgeVertices(mesh._triangles[t], longestEdge, out int la, out int lb);
                double mx = 0.5 * (mesh._vertices[la].X + mesh._vertices[lb].X);
                double my = 0.5 * (mesh._vertices[la].Y + mesh._vertices[lb].Y);
                cavityTris.Clear();
                inserted = TinSiteInsertionAndFlips.TrySplitEdgeForTinSite(mesh, 
                    t,
                    longestEdge,
                    mx,
                    my,
                    minDist2,
                    useDelaunay,
                    cavityTris,
                    out insertedV,
                    ref sampleEvaluations,
                    useDelaunay ? null : triStates);
            }

            if (!inserted)
            {
                System.Runtime.InteropServices.CollectionsMarshal.AsSpan(triStates)[t].Stuck = true;
                sawNoAdmissibleSite = true;
                continue;
            }

            residualRefinementOps++;

            if (useDelaunay)
            {
                for (int ci = 0; ci < cavityTris.Count; ci++)
                {
                    EvaluateAndMaybeEnqueue(cavityTris[ci], ref sampleEvaluations);
                }
            }
            else
            {
                // Evaluate initial cavity tris first so data-dependent flip checks have exact before-ratios.
                for (int ci = 0; ci < cavityTris.Count; ci++)
                {
                    int ct = cavityTris[ci];
                    if (!mesh.IsActive(ct))
                    {
                        continue;
                    }

                    EnsureCapacity(mesh._triangles.Count);
                    DataDependentTinMesh.TriNode cNode = mesh._triangles[ct];
                    TinAssessment cRes = TinSiteInsertionAndFlips.AssessTriangleSites(mesh, 
                        cNode.V0,
                        cNode.V1,
                        cNode.V2,
                        cNode.C0,
                        cNode.C1,
                        cNode.C2,
                        double.PositiveInfinity,
                        ref sampleEvaluations);
                    ref DataDependentTinMesh.TriRefineState cst = ref System.Runtime.InteropServices.CollectionsMarshal.AsSpan(triStates)[ct];
                    cst.ErrMm = cRes.ObservedMm;
                    cst.CertBoundMm = cRes.CertifiedBoundMm;
                    cst.Ratio = cRes.Ratio;
                    cst.BestX = cRes.BestX;
                    cst.BestY = cRes.BestY;
                    cst.EdgeHint = (sbyte)cRes.EdgeHint;
                    cst.Stuck = false;
                    touchedTris.Add(ct);
                }

                if (insertedV >= 0)
                {
                    int flips = TinSiteInsertionAndFlips.ApplyDataDependentFlipsAroundVertex(mesh, 
                        insertedV,
                        touchedTris,
                        triStates,
                        EnsureCapacity,
                        ref sampleEvaluations);
                    dataDependentFlips += flips;
                }

                for (int ti = 0; ti < touchedTris.Count; ti++)
                {
                    int kt = touchedTris[ti];
                    if (!mesh.IsActive(kt) || triStates[kt].Stuck)
                    {
                        continue;
                    }

                    double kRatio = triStates[kt].Ratio;
                    if (kRatio > 1.0)
                    {
                        double kArea2 = TinGeometryPredicatesAndStars.Orient2D(mesh, mesh._triangles[kt].V0, mesh._triangles[kt].V1, mesh._triangles[kt].V2);
                        int kStamp = nextStamp++;
                        System.Runtime.InteropServices.CollectionsMarshal.AsSpan(triStates)[kt].Stamp = kStamp;
                        pq.Enqueue(kt, (-kRatio, -kArea2, kStamp));
                    }
                }
            }
        }

        while (pq.TryPeek(out int peekTri, out (double NegRatio, double NegArea2, int Stamp) peekKey))
        {
            if (!mesh.IsActive(peekTri) || triStates[peekTri].Stamp != peekKey.Stamp || triStates[peekTri].Stuck || triStates[peekTri].Ratio <= 1.0)
            {
                pq.Dequeue();
                continue;
            }

            break;
        }

        stopReason = sawNoAdmissibleSite ? TinStopReason.NoAdmissibleSite : TinStopReason.NotRun;
        if (pq.Count == 0)
        {
            stopReason |= TinStopReason.QueueDrained;
        }
        else
        {
            if (residualRefinementOps >= maxResidualRefinementOps)
            {
                stopReason |= TinStopReason.OperationLimit;
            }

            if (mesh._activeTriangles + 4 > maxOutputTriangles)
            {
                stopReason |= TinStopReason.TriangleLimit;
            }
        }

        if (mesh._periodicBoundaries)
        {
            var syncTris = new List<int>(16);
            TinBoundaryEdgeRefiner.SynchronizePeriodicBoundaries(mesh, syncTris, allowFlipBetweenConstant: false, ref sampleEvaluations);
            for (int si = 0; si < syncTris.Count; si++)
            {
                int st = syncTris[si];
                if (mesh.IsActive(st))
                {
                    EnsureCapacity(mesh._triangles.Count);
                    DataDependentTinMesh.TriNode sNode = mesh._triangles[st];
                    TinAssessment sRes = TinSiteInsertionAndFlips.AssessTriangleSites(mesh, 
                        sNode.V0,
                        sNode.V1,
                        sNode.V2,
                        sNode.C0,
                        sNode.C1,
                        sNode.C2,
                        double.PositiveInfinity,
                        ref sampleEvaluations);
                    ref DataDependentTinMesh.TriRefineState pst = ref System.Runtime.InteropServices.CollectionsMarshal.AsSpan(triStates)[st];
                    pst.ErrMm = sRes.ObservedMm;
                    pst.CertBoundMm = sRes.CertifiedBoundMm;
                    pst.Ratio = sRes.Ratio;
                }
            }
        }

        TinSiteInsertionAndFlips.FinalizeTinLeaves(mesh, absHeight, globalAllow, triStates, ref sampleEvaluations);

        if (stage2BernsteinPolish)
        {
            DataDependentTinMesh._threadStage2InvocationCount++;
            DataDependentTinMesh.Stage2StatsAccumulator stage2Acc = default;
            TinStage2SubCellPolisher.PolishUncertifiedLeaves(mesh, 
                index, absHeight, globalAllow, minSubTexelSpan, maxOutputTriangles, maxResidualRefinementOps,
                enableNarrowAFastPath, ref residualRefinementOps, ref stopReason, ref sampleEvaluations, ref stage2Acc);
            if (mesh._periodicBoundaries)
            {
                var syncTris = new List<int>(16);
                TinBoundaryEdgeRefiner.SynchronizePeriodicBoundaries(mesh, syncTris, allowFlipBetweenConstant: false, ref sampleEvaluations);
                for (int si = 0; si < syncTris.Count; si++)
                {
                    if (mesh.IsActive(syncTris[si])) TinSiteInsertionAndFlips.FinalizeTinLeaf(mesh, syncTris[si], absHeight, globalAllow, ref sampleEvaluations);
                }
            }
            mesh._lastStage2Stats = stage2Acc.Build();
            DataDependentTinMesh._threadLastStage2Stats = mesh._lastStage2Stats;
        }
    }
}
