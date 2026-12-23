using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>TIN mesh export, vertex insertion, triangle walk location and Delaunay legalization.</summary>
internal static class TinMeshExportAndLocate
{
    internal static void ExportMesh(DataDependentTinMesh mesh, 
        out List<TextureDemandRegion> regions,
        out List<DemandMeshVertex> vertices,
        out List<DemandMeshTriangle> triangles)
    {
        vertices = new List<DemandMeshVertex>(mesh._vertices.Count);

        for (int i = 0; i < mesh._vertices.Count; i++)
        {
            TinSite v = mesh._vertices[i];
            vertices.Add(mesh._tinField.Export(in v));
        }

        triangles = new List<DemandMeshTriangle>(mesh._activeTriangles);
        var constantGroups = new Dictionary<int, TextureDemandRegion>();
        regions = new List<TextureDemandRegion>();

        for (int t = 0; t < mesh._triangles.Count; t++)
        {
            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            if (!tri.Active)
            {
                continue;
            }

            triangles.Add(new DemandMeshTriangle(tri.V0, tri.V1, tri.V2));

            TinSite va = mesh._vertices[tri.V0];
            TinSite vb = mesh._vertices[tri.V1];
            TinSite vc = mesh._vertices[tri.V2];
            double rUMin = Math.Min(va.U, Math.Min(vb.U, vc.U));
            double rUMax = Math.Max(va.U, Math.Max(vb.U, vc.U));
            double rVMin = Math.Min(va.V, Math.Min(vb.V, vc.V));
            double rVMax = Math.Max(va.V, Math.Max(vb.V, vc.V));

            if (tri.Kind == TextureDemandKind.Constant && tri.ComponentId >= 0)
            {
                if (constantGroups.TryGetValue(tri.ComponentId, out TextureDemandRegion existing))
                {
                    constantGroups[tri.ComponentId] = existing with
                    {
                        UMin = Math.Min(existing.UMin, rUMin),
                        UMax = Math.Max(existing.UMax, rUMax),
                        VMin = Math.Min(existing.VMin, rVMin),
                        VMax = Math.Max(existing.VMax, rVMax),
                        CertifiedBoundMm = Math.Max(existing.CertifiedBoundMm, tri.CertifiedBoundMm),
                        ObservedResidualMm = Math.Max(existing.ObservedResidualMm, tri.ObservedResidualMm),
                    };
                }
                else
                {
                    constantGroups.Add(tri.ComponentId, new TextureDemandRegion(
                        rUMin, rUMax, rVMin, rVMax,
                        TextureDemandKind.Constant,
                        tri.CertifiedBoundMm,
                        tri.ObservedResidualMm,
                        0.0));
                }
            }
            else
            {
                regions.Add(new TextureDemandRegion(
                    rUMin,
                    rUMax,
                    rVMin,
                    rVMax,
                    tri.Kind,
                    tri.CertifiedBoundMm,
                    tri.ObservedResidualMm,
                    tri.UnresolvedDemandMm));
            }
        }

        foreach (TextureDemandRegion grp in constantGroups.Values)
        {
            regions.Add(grp);
        }
    }

    internal static int InsertExistingVertex(DataDependentTinMesh mesh, int vi, int hintTri)
    {
        TinSite p = mesh._vertices[vi];
        if (!TinMeshExportAndLocate.TryLocateTriangle(mesh, p.X, p.Y, hintTri, out int t, out int onEdge))
        {
            return hintTri;
        }

        DataDependentTinMesh.TriNode tri = mesh._triangles[t];
        if (vi == tri.V0 || vi == tri.V1 || vi == tri.V2)
        {
            return t;
        }

        if (onEdge >= 0)
        {
            return TinBoundaryEdgeRefiner.SplitEdgeAtVertex(mesh, t, onEdge, vi, allowFlipBetweenConstant: true, affectedTris: null, out int edgeChild)
                ? edgeChild
                : (mesh.IsActive(t) ? t : mesh.FindAnyActive());
        }

        // Guard against zero-area or inverted 1->3 child triangles if vi landed on/outside a sliver edge.
        if (TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, vi) <= 0.0 ||
            TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V1, tri.V2, vi) <= 0.0 ||
            TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V2, tri.V0, vi) <= 0.0)
        {
            int fallbackEdge = TinMeshExportAndLocate.FindNearEdge(mesh, tri, p.X, p.Y, 1e-6);
            if (fallbackEdge >= 0)
            {
                return TinBoundaryEdgeRefiner.SplitEdgeAtVertex(mesh, t, fallbackEdge, vi, allowFlipBetweenConstant: true, affectedTris: null, out int fallbackChild)
                    ? fallbackChild
                    : (mesh.IsActive(t) ? t : mesh.FindAnyActive());
            }

            return t;
        }

        // Strictly interior 1 -> 3 split.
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

        var flipStack = new Stack<(int Tri, int OppVert)>();
        flipStack.Push((ta, vi));
        flipStack.Push((tb, vi));
        flipStack.Push((tc, vi));
        TinMeshExportAndLocate.LegalizeEdges(mesh, flipStack, allowFlipBetweenConstant: true, touchedTris: null);
        return ta;
    }

    internal static bool TryLocateTriangle(DataDependentTinMesh mesh, double x, double y, int hintTri, out int foundTri, out int onEdge)
    {
        int cur = mesh.IsActive(hintTri) ? hintTri : mesh.FindAnyActive();
        int steps = 0;
        int maxSteps = mesh._activeTriangles + 16;

        while (cur >= 0 && steps++ < maxSteps)
        {
            DataDependentTinMesh.TriNode tri = mesh._triangles[cur];
            double d0 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V1, tri.V2, x, y);
            double d1 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V2, tri.V0, x, y);
            double d2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, x, y);

            if (d0 >= -mesh._orientTol && d1 >= -mesh._orientTol && d2 >= -mesh._orientTol)
            {
                onEdge = TinMeshExportAndLocate.FindNearEdge(mesh, tri, x, y, Math.Min(1e-9, mesh._orientTol * 100.0));
                if (d0 > 0.0 && d1 > 0.0 && d2 > 0.0 || onEdge >= 0)
                {
                    foundTri = cur;
                    return true;
                }
            }

            int next = -1;
            double worst = 0.0;
            if (d0 < worst && tri.N0 >= 0) { worst = d0; next = tri.N0; }
            if (d1 < worst && tri.N1 >= 0) { worst = d1; next = tri.N1; }
            if (d2 < worst && tri.N2 >= 0) { next = tri.N2; }

            if (next < 0)
            {
                if (d0 >= -mesh._orientTol && d1 >= -mesh._orientTol && d2 >= -mesh._orientTol)
                {
                    onEdge = TinMeshExportAndLocate.FindNearEdge(mesh, tri, x, y, Math.Min(1e-6, mesh._orientTol * 1e5));
                    foundTri = cur;
                    return true;
                }

                break;
            }

            cur = next;
        }

        // Exact fallback scan.
        for (int t = 0; t < mesh._triangles.Count; t++)
        {
            if (!mesh.IsActive(t))
            {
                continue;
            }

            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            double d0 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V1, tri.V2, x, y);
            double d1 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V2, tri.V0, x, y);
            double d2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, x, y);
            if (d0 >= -(mesh._orientTol * 10.0) && d1 >= -(mesh._orientTol * 10.0) && d2 >= -(mesh._orientTol * 10.0))
            {
                onEdge = TinMeshExportAndLocate.FindNearEdge(mesh, tri, x, y, Math.Min(1e-8, mesh._orientTol * 1000.0));
                foundTri = t;
                return true;
            }
        }

        foundTri = -1;
        onEdge = -1;
        return false;
    }

    internal static int FindNearEdge(DataDependentTinMesh mesh, DataDependentTinMesh.TriNode tri, double x, double y, double tol)
    {
        int bestEdge = -1;
        double bestDist = double.PositiveInfinity;
        for (int e = 0; e < 3; e++)
        {
            DataDependentTinMesh.GetEdgeVertices(tri, e, out int va, out int vb);
            TinSite a = mesh._vertices[va];
            TinSite b = mesh._vertices[vb];
            double dx = b.X - a.X;
            double dy = b.Y - a.Y;
            double len2 = (dx * dx) + (dy * dy);
            double len = Math.Sqrt(len2);
            if (len <= 1e-14)
            {
                continue;
            }

            double tProj = (((x - a.X) * dx) + ((y - a.Y) * dy)) / len2;
            if (tProj <= 1e-10 || tProj >= 1.0 - 1e-10)
            {
                continue;
            }

            double dist = Math.Abs(((x - a.X) * dy) - ((y - a.Y) * dx)) / len;
            if (dist <= tol && dist < bestDist)
            {
                int vc = DataDependentTinMesh.GetOppositeVertex(tri, e);
                if (TinGeometryPredicatesAndStars.Orient2D(mesh, va, vc, x, y) < 0.0 && TinGeometryPredicatesAndStars.Orient2D(mesh, vc, vb, x, y) < 0.0)
                {
                    bestDist = dist;
                    bestEdge = e;
                }
            }
        }

        return bestEdge;
    }

    internal static void LegalizeEdges(DataDependentTinMesh mesh, 
        Stack<(int Tri, int OppVert)> stack,
        bool allowFlipBetweenConstant,
        List<int>? touchedTris,
        List<DataDependentTinMesh.TriRefineState>? protectConvergedStates = null)
    {
        int flipCount = 0;
        const int maxFlips = 2000;

        while (stack.Count > 0 && flipCount < maxFlips)
        {
            (int t, int oppV) = stack.Pop();
            if (!mesh.IsActive(t))
            {
                continue;
            }

            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            int e = DataDependentTinMesh.GetEdgeOpposite(tri, oppV);
            if (e < 0 || DataDependentTinMesh.GetConstrained(tri, e))
            {
                continue;
            }

            int nbr = DataDependentTinMesh.GetNeighbor(tri, e);
            if (!mesh.IsActive(nbr))
            {
                continue;
            }

            DataDependentTinMesh.TriNode nNode = mesh._triangles[nbr];
            if (!allowFlipBetweenConstant &&
                tri.Evaluated && nNode.Evaluated &&
                tri.Kind == TextureDemandKind.Constant && nNode.Kind == TextureDemandKind.Constant)
            {
                continue;
            }

            DataDependentTinMesh.GetEdgeVertices(tri, e, out int va, out int vb);
            int nLocal = mesh.FindLocalEdge(nbr, vb, va);
            if (nLocal < 0)
            {
                continue;
            }

            int q = DataDependentTinMesh.GetOppositeVertex(nNode, nLocal);

            // Verify strict convexity and non-sliver areas before flipping.
            double a1 = TinGeometryPredicatesAndStars.Orient2D(mesh, oppV, va, q);
            double a2 = TinGeometryPredicatesAndStars.Orient2D(mesh, oppV, q, vb);
            if (a1 <= mesh._minFlipCrossTexel || a2 <= mesh._minFlipCrossTexel)
            {
                continue;
            }

            if (!TinGeometryPredicatesAndStars.InCirclePositive(mesh, oppV, va, vb, q))
            {
                continue;
            }

            // Protect already-certified Constant (flat) PSLG neighbors from conformal Delaunay invasion unless the split child is a geometric sliver.
            // Do not freeze non-constant (LocalPolynomial) neighbors: Delaunay legalization must still disconnect sloped shoulder triangles from flat plateaus.
            if (!allowFlipBetweenConstant && nNode.Evaluated && nNode.Kind == TextureDemandKind.Constant)
            {
                double areaT2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, tri.V2);
                double maxE2T = TinSiteInsertionAndFlips.MaxEdgeLenSq(mesh, tri.V0, tri.V1, tri.V2);
                if (areaT2 > mesh._minFlipCrossTexel * 4.0 && areaT2 >= 0.04 * maxE2T)
                {
                    continue;
                }
            }

            // Protect already-converged TIN neighbors (Ratio <= 1.0) from conformal Delaunay invasion unless either
            // triangle is a geometric sliver whose minimum aspect ratio strictly improves after flipping.
            if (protectConvergedStates is not null &&
                nbr < protectConvergedStates.Count &&
                protectConvergedStates[nbr].Ratio <= 1.0)
            {
                double areaT2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, tri.V2);
                double areaU2 = TinGeometryPredicatesAndStars.Orient2D(mesh, nNode.V0, nNode.V1, nNode.V2);
                double aspectT = areaT2 / Math.Max(1e-20, TinSiteInsertionAndFlips.MaxEdgeLenSq(mesh, tri.V0, tri.V1, tri.V2));
                double aspectU = areaU2 / Math.Max(1e-20, TinSiteInsertionAndFlips.MaxEdgeLenSq(mesh, nNode.V0, nNode.V1, nNode.V2));
                double beforeMinAspect = Math.Min(aspectT, aspectU);
                if (beforeMinAspect >= 0.08)
                {
                    continue;
                }

                double afterMinAspect = Math.Min(
                    a1 / Math.Max(1e-20, TinSiteInsertionAndFlips.MaxEdgeLenSq(mesh, oppV, va, q)),
                    a2 / Math.Max(1e-20, TinSiteInsertionAndFlips.MaxEdgeLenSq(mesh, oppV, q, vb)));
                if (afterMinAspect <= beforeMinAspect * 1.05)
                {
                    continue;
                }
            }

            int tEdgeVB = (e + 1) % 3;
            int tEdgeVA = (e + 2) % 3;
            int nEdgeVA = (nLocal + 1) % 3;
            int nEdgeVB = (nLocal + 2) % 3;

            int nTVB = DataDependentTinMesh.GetNeighbor(tri, tEdgeVB);
            bool cTVB = DataDependentTinMesh.GetConstrained(tri, tEdgeVB);
            int nTVA = DataDependentTinMesh.GetNeighbor(tri, tEdgeVA);
            bool cTVA = DataDependentTinMesh.GetConstrained(tri, tEdgeVA);
            int nNVA = DataDependentTinMesh.GetNeighbor(nNode, nEdgeVA);
            bool cNVA = DataDependentTinMesh.GetConstrained(nNode, nEdgeVA);
            int nNVB = DataDependentTinMesh.GetNeighbor(nNode, nEdgeVB);
            bool cNVB = DataDependentTinMesh.GetConstrained(nNode, nEdgeVB);

            // Replace t with (oppV, va, q) and nbr with (oppV, q, vb).
            mesh._triangles[t] = new DataDependentTinMesh.TriNode
            {
                Active = true,
                V0 = oppV,
                V1 = va,
                V2 = q,
                N0 = -1,
                N1 = -1,
                N2 = -1,
            };
            mesh._triangles[nbr] = new DataDependentTinMesh.TriNode
            {
                Active = true,
                V0 = oppV,
                V1 = q,
                V2 = vb,
                N0 = -1,
                N1 = -1,
                N2 = -1,
            };

            mesh.LinkOuter(t, 2, nTVA, cTVA);
            mesh.LinkOuter(t, 0, nNVA, cNVA);
            mesh.LinkOuter(nbr, 0, nNVB, cNVB);
            mesh.LinkOuter(nbr, 1, nTVB, cTVB);
            mesh.LinkPair(t, 1, nbr, 2, constrained: false);

            if (touchedTris is not null)
            {
                if (!touchedTris.Contains(t)) touchedTris.Add(t);
                if (!touchedTris.Contains(nbr)) touchedTris.Add(nbr);
            }

            flipCount++;
            stack.Push((t, oppV));
            stack.Push((nbr, oppV));
        }
    }
}
