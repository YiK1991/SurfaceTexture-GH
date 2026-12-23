using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>TIN leaf finalization, witness-site insertion and data-dependent edge flips.</summary>
internal static class TinSiteInsertionAndFlips
{
    internal static void FinalizeTinLeaf(DataDependentTinMesh mesh, int t, double absHeight, double errorAllowanceMm, ref int sampleEvaluations)
    {
        if (!mesh.IsActive(t))
        {
            return;
        }

        DataDependentTinMesh.TriNode tri = mesh._triangles[t];
        double obs = Math.Max(0.0, tri.ObservedResidualMm);
        if (absHeight <= 1e-15)
        {
            mesh.MarkCertified(t, TextureDemandKind.Constant, 0.0, 0.0, -1);
            return;
        }

        mesh.GetTriangleCoords(
            t, out _, out _, out _, out _, out _, out _,
            out double uMin, out double uMax, out double vMin, out double vMax);
        if (mesh._tinField.TryCheckConstantLeaf(uMin, uMax, vMin, vMax, errorAllowanceMm, obs, out double constBound))
        {
            mesh.MarkCertified(t, TextureDemandKind.Constant, constBound, obs, -1);
            return;
        }

        TinAssessment measured = TinSiteInsertionAndFlips.AssessTriangleSites(mesh, 
            tri.V0, tri.V1, tri.V2, tri.C0, tri.C1, tri.C2,
            double.PositiveInfinity, ref sampleEvaluations);
        obs = Math.Max(obs, Math.Max(0.0, measured.ObservedMm));
        if (double.IsFinite(measured.CertifiedBoundMm) && measured.CertifiedBoundMm <= errorAllowanceMm)
        {
            mesh.MarkCertified(
                t, TextureDemandKind.LocalPolynomial, Math.Max(measured.CertifiedBoundMm, obs), obs, -1);
            return;
        }

        mesh.MarkUncertified(t, obs, Math.Max(1e-12, obs));
    }

    internal static void FinalizeTinLeaves(DataDependentTinMesh mesh, 
        double absHeight,
        double errorAllowanceMm,
        List<DataDependentTinMesh.TriRefineState>? cachedStates,
        ref int sampleEvaluations)
    {
        for (int t = 0; t < mesh._triangles.Count; t++)
        {
            if (!mesh.IsActive(t))
            {
                continue;
            }

            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            double obs = (cachedStates is not null && t < cachedStates.Count) ? Math.Max(0.0, cachedStates[t].ErrMm) : 0.0;
            if (absHeight <= 1e-15)
            {
                mesh.MarkCertified(t, TextureDemandKind.Constant, 0.0, 0.0, -1);
                continue;
            }

            double certBound = (cachedStates is not null && t < cachedStates.Count) ? cachedStates[t].CertBoundMm : double.NaN;
            if (double.IsFinite(certBound) && certBound <= errorAllowanceMm)
            {
                mesh.MarkCertified(t, TextureDemandKind.LocalPolynomial, Math.Max(certBound, obs), obs, -1);
                continue;
            }

            // Check O(1) index bounding box for genuine constant regions.
            mesh.GetTriangleCoords(
                t,
                out _,
                out _,
                out _,
                out _,
                out _,
                out _,
                out double uMin,
                out double uMax,
                out double vMin,
                out double vMax);
            if (mesh._tinField.TryCheckConstantLeaf(uMin, uMax, vMin, vMax, errorAllowanceMm, obs, out double constBound))
            {
                mesh.MarkCertified(t, TextureDemandKind.Constant, constBound, obs, -1);
                continue;
            }

            if (cachedStates is null || t >= cachedStates.Count)
            {
                TinAssessment measured = TinSiteInsertionAndFlips.AssessTriangleSites(mesh, 
                    tri.V0,
                    tri.V1,
                    tri.V2,
                    tri.C0,
                    tri.C1,
                    tri.C2,
                    double.PositiveInfinity,
                    ref sampleEvaluations);
                obs = Math.Max(0.0, measured.ObservedMm);
                if (double.IsFinite(measured.CertifiedBoundMm) && measured.CertifiedBoundMm <= errorAllowanceMm)
                {
                    mesh.MarkCertified(t, TextureDemandKind.LocalPolynomial, Math.Max(measured.CertifiedBoundMm, obs), obs, -1);
                    continue;
                }
            }

            mesh.MarkUncertified(t, obs, Math.Max(1e-12, obs));
        }
    }

    internal static bool TrySplitEdgeForTinSite(DataDependentTinMesh mesh, 
        int t,
        int localEdge,
        double siteX,
        double siteY,
        double minDist2,
        bool useDelaunay,
        List<int> cavityTris,
        out int splitV,
        ref int sampleEvaluations,
        List<DataDependentTinMesh.TriRefineState>? protectConvergedStates = null)
    {
        splitV = -1;
        DataDependentTinMesh.TriNode tri = mesh._triangles[t];
        DataDependentTinMesh.GetEdgeVertices(tri, localEdge, out int va, out int vb);
        TinSite pA = mesh._vertices[va];
        TinSite pB = mesh._vertices[vb];
        double dx = pB.X - pA.X;
        double dy = pB.Y - pA.Y;
        double len2 = (dx * dx) + (dy * dy);
        if (len2 <= minDist2 * 4.0)
        {
            return false;
        }

        double tProj = (((siteX - pA.X) * dx) + ((siteY - pA.Y) * dy)) / len2;
        tProj = Math.Clamp(tProj, 0.05, 0.95);
        double sx = pA.X + (tProj * dx);
        double sy = pA.Y + (tProj * dy);
        if (((sx - pA.X) * (sx - pA.X)) + ((sy - pA.Y) * (sy - pA.Y)) <= minDist2 ||
            ((sx - pB.X) * (sx - pB.X)) + ((sy - pB.Y) * (sy - pB.Y)) <= minDist2)
        {
            return false;
        }

        DataDependentTinMesh.BoundarySide splitSide = default;
        bool isOuterBoundary = TinBoundaryEdgeRefiner.TryClassifyOuterEdge(mesh, tri, localEdge, out splitSide);
        double minSplitArea = mesh._minCrossTexel * 4.0;

        int nbr = DataDependentTinMesh.GetNeighbor(tri, localEdge);
        double minSideArea = mesh.IsActive(nbr) ? Math.Min(mesh.TriangleTexelArea(t), mesh.TriangleTexelArea(nbr)) : mesh.TriangleTexelArea(t);
        if (Math.Min(tProj, 1.0 - tProj) * minSideArea <= minSplitArea)
        {
            return false;
        }

        if (isOuterBoundary)
        {
            switch (splitSide)
            {
                case DataDependentTinMesh.BoundarySide.Left: sx = mesh._xDomMin; break;
                case DataDependentTinMesh.BoundarySide.Right: sx = mesh._xDomMax; break;
                case DataDependentTinMesh.BoundarySide.Bottom: sy = mesh._yDomMin; break;
                case DataDependentTinMesh.BoundarySide.Top: sy = mesh._yDomMax; break;
            }
        }
        else
        {
            const double boundaryClearance = 0.01;
            if (sx <= mesh._xDomMin + boundaryClearance || sx >= mesh._xDomMax - boundaryClearance ||
                sy <= mesh._yDomMin + boundaryClearance || sy >= mesh._yDomMax - boundaryClearance)
            {
                return false;
            }
        }

        bool isPeriodicBoundary = mesh._periodicBoundaries && isOuterBoundary;

        splitV = mesh.AddVertex(sx, sy, ref sampleEvaluations);
        if (!TinBoundaryEdgeRefiner.SplitEdgeAtVertex(mesh, t, localEdge, splitV, allowFlipBetweenConstant: useDelaunay, cavityTris, protectConvergedStates))
        {
            return false;
        }

        if (isPeriodicBoundary)
        {
            TinBoundaryEdgeRefiner.TrySplitOppositeBoundary(mesh, splitSide, splitV, cavityTris, allowFlipBetweenConstant: useDelaunay, ref sampleEvaluations, protectConvergedStates);
        }

        return true;
    }

    internal static bool TryInsertInteriorForTinSite(DataDependentTinMesh mesh, 
        int t,
        double bx,
        double by,
        double minDist2,
        bool useDelaunay,
        List<int> cavityTris,
        out int vi,
        ref int sampleEvaluations)
    {
        vi = -1;
        const double boundaryClearance = 0.04;
        if (bx <= mesh._xDomMin + boundaryClearance || bx >= mesh._xDomMax - boundaryClearance ||
            by <= mesh._yDomMin + boundaryClearance || by >= mesh._yDomMax - boundaryClearance)
        {
            return false;
        }

        DataDependentTinMesh.TriNode tri = mesh._triangles[t];
        TinSite p0 = mesh._vertices[tri.V0];
        TinSite p1 = mesh._vertices[tri.V1];
        TinSite p2 = mesh._vertices[tri.V2];

        double d0 = ((bx - p0.X) * (bx - p0.X)) + ((by - p0.Y) * (by - p0.Y));
        double d1 = ((bx - p1.X) * (bx - p1.X)) + ((by - p1.Y) * (by - p1.Y));
        double d2 = ((bx - p2.X) * (bx - p2.X)) + ((by - p2.Y) * (by - p2.Y));
        if (d0 <= minDist2 || d1 <= minDist2 || d2 <= minDist2)
        {
            return false;
        }

        double minSubArea2 = Math.Max(mesh._minCrossTexel * 8.0, mesh._minFlipCrossTexel);
        if (TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, bx, by) <= minSubArea2 ||
            TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V1, tri.V2, bx, by) <= minSubArea2 ||
            TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V2, tri.V0, bx, by) <= minSubArea2)
        {
            return false;
        }

        vi = mesh.AddVertex(bx, by, ref sampleEvaluations);
        mesh.DeactivateTriangle(t);

        int ta = mesh.AddTriangle(tri.V0, tri.V1, vi);
        int tb = mesh.AddTriangle(tri.V1, tri.V2, vi);
        int tc = mesh.AddTriangle(tri.V2, tri.V0, vi);

        mesh.LinkOuter(ta, 2, tri.N2, tri.C2);
        mesh.LinkOuter(tb, 2, tri.N0, tri.C0);
        mesh.LinkOuter(tc, 2, tri.N1, tri.C1);

        mesh.LinkPair(ta, 0, tb, 1, constrained: false);
        mesh.LinkPair(tb, 0, tc, 1, constrained: false);
        mesh.LinkPair(tc, 0, ta, 1, constrained: false);

        cavityTris.Add(ta);
        cavityTris.Add(tb);
        cavityTris.Add(tc);

        if (useDelaunay)
        {
            mesh._flipStack.Clear();
            mesh._flipStack.Push((ta, vi));
            mesh._flipStack.Push((tb, vi));
            mesh._flipStack.Push((tc, vi));
            TinMeshExportAndLocate.LegalizeEdges(mesh, mesh._flipStack, allowFlipBetweenConstant: true, touchedTris: cavityTris);
        }

        return true;
    }

    internal static int ApplyDataDependentFlipsAroundVertex(DataDependentTinMesh mesh, 
        int centerV,
        List<int> touchedTris,
        List<DataDependentTinMesh.TriRefineState> triStates,
        Action<int> ensureCapacity,
        ref int sampleEvaluations)
    {
        mesh._flipQueue.Clear();
        for (int i = 0; i < touchedTris.Count; i++)
        {
            mesh._flipQueue.Enqueue(touchedTris[i]);
        }

        int flipsDone = 0;
        const int maxFlipsPerSite = 8;

        while (mesh._flipQueue.Count > 0 && flipsDone < maxFlipsPerSite)
        {
            int t = mesh._flipQueue.Dequeue();
            if (!mesh.IsActive(t))
            {
                continue;
            }

            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            int oppEdge;
            if (tri.V0 == centerV) oppEdge = 0;
            else if (tri.V1 == centerV) oppEdge = 1;
            else if (tri.V2 == centerV) oppEdge = 2;
            else continue;

            bool constrainedT = oppEdge == 0 ? tri.C0 : (oppEdge == 1 ? tri.C1 : tri.C2);
            if (constrainedT)
            {
                continue;
            }

            int u = oppEdge == 0 ? tri.N0 : (oppEdge == 1 ? tri.N1 : tri.N2);
            if (u < 0 || u == t || !mesh.IsActive(u))
            {
                continue;
            }

            double areaT2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, tri.V2);
            DataDependentTinMesh.TriNode uTri = mesh._triangles[u];
            double areaU2 = TinGeometryPredicatesAndStars.Orient2D(mesh, uTri.V0, uTri.V1, uTri.V2);
            if (Math.Max(areaT2, areaU2) > 8192.0)
            {
                continue;
            }

            int va = oppEdge == 0 ? tri.V1 : (oppEdge == 1 ? tri.V2 : tri.V0);
            int vb = oppEdge == 0 ? tri.V2 : (oppEdge == 1 ? tri.V0 : tri.V1);

            int eu;
            int vq;
            if (uTri.V1 == vb && uTri.V2 == va)
            {
                eu = 0;
                vq = uTri.V0;
            }
            else if (uTri.V2 == vb && uTri.V0 == va)
            {
                eu = 1;
                vq = uTri.V1;
            }
            else if (uTri.V0 == vb && uTri.V1 == va)
            {
                eu = 2;
                vq = uTri.V2;
            }
            else
            {
                continue;
            }

            bool constrainedU = eu == 0 ? uTri.C0 : (eu == 1 ? uTri.C1 : uTri.C2);
            if (constrainedU || vq == centerV || vq == va || vq == vb)
            {
                continue;
            }

            double a1 = TinGeometryPredicatesAndStars.Orient2D(mesh, centerV, va, vq);
            double a2 = TinGeometryPredicatesAndStars.Orient2D(mesh, centerV, vq, vb);
            double minFlipQuadArea2 = Math.Max(mesh._minFlipCrossTexel * 4.0, 0.04 * (areaT2 + areaU2));
            if (a1 <= minFlipQuadArea2 || a2 <= minFlipQuadArea2)
            {
                continue;
            }

            // Prevent data-dependent edge flips from collapsing triangles into near-degenerate needles.
            double maxEdge1 = TinSiteInsertionAndFlips.MaxEdgeLen(mesh, centerV, va, vq);
            double maxEdge2 = TinSiteInsertionAndFlips.MaxEdgeLen(mesh, centerV, vq, vb);
            double minAlt1 = a1 / Math.Max(1e-12, maxEdge1);
            double minAlt2 = a2 / Math.Max(1e-12, maxEdge2);
            if (minAlt1 < Math.Max(0.05, 0.035 * maxEdge1) || minAlt2 < Math.Max(0.05, 0.035 * maxEdge2))
            {
                continue;
            }

            double ratioT = t < triStates.Count ? triStates[t].Ratio : 0.0;
            double ratioU = u < triStates.Count ? triStates[u].Ratio : 0.0;
            double beforeMax = Math.Max(ratioT, ratioU);
            double beforeSum = ratioT + ratioU;
            if (beforeMax <= 1e-12)
            {
                continue;
            }

            bool cAq = eu == 0 ? uTri.C1 : (eu == 1 ? uTri.C2 : uTri.C0);
            bool cQb = eu == 0 ? uTri.C2 : (eu == 1 ? uTri.C0 : uTri.C1);
            bool cBp = oppEdge == 0 ? tri.C1 : (oppEdge == 1 ? tri.C2 : tri.C0);
            bool cPa = oppEdge == 0 ? tri.C2 : (oppEdge == 1 ? tri.C0 : tri.C1);

            double abortFlipRatio = beforeMax + 1e-6 + Math.Max(1e-12, 1e-9 * beforeMax);
            TinAssessment res1 = TinSiteInsertionAndFlips.AssessTriangleSites(mesh, 
                centerV,
                va,
                vq,
                cAq,
                false,
                cPa,
                abortFlipRatio,
                ref sampleEvaluations);
            if (res1.Ratio >= abortFlipRatio)
            {
                continue;
            }

            TinAssessment res2 = TinSiteInsertionAndFlips.AssessTriangleSites(mesh, 
                centerV,
                vq,
                vb,
                cQb,
                cBp,
                false,
                abortFlipRatio,
                ref sampleEvaluations);
            if (res2.Ratio >= abortFlipRatio)
            {
                continue;
            }

            double afterMax = Math.Max(res1.Ratio, res2.Ratio);
            double afterSum = res1.Ratio + res2.Ratio;
            double minImprove = Math.Max(1e-6, 0.02 * beforeMax);
            bool improves = afterMax < beforeMax - minImprove ||
                (Math.Abs(afterMax - beforeMax) <= 1e-6 && afterSum < beforeSum - Math.Max(1e-6, 0.02 * beforeSum));
            if (!improves)
            {
                continue;
            }

            int nAq = eu == 0 ? uTri.N1 : (eu == 1 ? uTri.N2 : uTri.N0);
            int nQb = eu == 0 ? uTri.N2 : (eu == 1 ? uTri.N0 : uTri.N1);
            int nBp = oppEdge == 0 ? tri.N1 : (oppEdge == 1 ? tri.N2 : tri.N0);
            int nPa = oppEdge == 0 ? tri.N2 : (oppEdge == 1 ? tri.N0 : tri.N1);

            mesh.DeactivateTriangle(t);
            mesh.DeactivateTriangle(u);

            int n1 = mesh.AddTriangle(centerV, va, vq);
            int n2 = mesh.AddTriangle(centerV, vq, vb);
            mesh.LinkOuter(n1, 0, nAq, cAq);
            mesh.LinkOuter(n1, 2, nPa, cPa);
            mesh.LinkOuter(n2, 0, nQb, cQb);
            mesh.LinkOuter(n2, 1, nBp, cBp);
            mesh.LinkPair(n1, 1, n2, 2, constrained: false);

            ensureCapacity(mesh._triangles.Count);
            var spanStates = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(triStates);
            ref DataDependentTinMesh.TriRefineState ns1 = ref spanStates[n1];
            ns1.ErrMm = res1.ObservedMm;
            ns1.CertBoundMm = res1.CertifiedBoundMm;
            ns1.Ratio = res1.Ratio;
            ns1.BestX = res1.BestX;
            ns1.BestY = res1.BestY;
            ns1.EdgeHint = (sbyte)res1.EdgeHint;
            ns1.Stuck = false;

            ref DataDependentTinMesh.TriRefineState ns2 = ref spanStates[n2];
            ns2.ErrMm = res2.ObservedMm;
            ns2.CertBoundMm = res2.CertifiedBoundMm;
            ns2.Ratio = res2.Ratio;
            ns2.BestX = res2.BestX;
            ns2.BestY = res2.BestY;
            ns2.EdgeHint = (sbyte)res2.EdgeHint;
            ns2.Stuck = false;

            touchedTris.Add(n1);
            touchedTris.Add(n2);
            mesh._flipQueue.Enqueue(n1);
            mesh._flipQueue.Enqueue(n2);
            flipsDone++;
        }

        return flipsDone;
    }

    internal static TinAssessment AssessTriangleSites(DataDependentTinMesh mesh, 
        int i0,
        int i1,
        int i2,
        bool c0,
        bool c1,
        bool c2,
        double rejectRatio,
        ref int sampleEvaluations)
    {
        ReadOnlySpan<TinSite> verts = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(mesh._vertices);
        return mesh._tinField.Assess(in verts[i0], in verts[i1], in verts[i2], c0, c1, c2, rejectRatio, ref sampleEvaluations);
    }

    internal static double MaxEdgeLen(DataDependentTinMesh mesh, int i0, int i1, int i2) => Math.Sqrt(MaxEdgeLenSq(mesh, i0, i1, i2));

    internal static double MaxEdgeLenSq(DataDependentTinMesh mesh, int i0, int i1, int i2)
    {
        TinSite p0 = mesh._vertices[i0];
        TinSite p1 = mesh._vertices[i1];
        TinSite p2 = mesh._vertices[i2];
        double l0 = ((p1.X - p0.X) * (p1.X - p0.X)) + ((p1.Y - p0.Y) * (p1.Y - p0.Y));
        double l1 = ((p2.X - p1.X) * (p2.X - p1.X)) + ((p2.Y - p1.Y) * (p2.Y - p1.Y));
        double l2 = ((p0.X - p2.X) * (p0.X - p2.X)) + ((p0.Y - p2.Y) * (p0.Y - p2.Y));
        return Math.Max(l0, Math.Max(l1, l2));
    }
}
