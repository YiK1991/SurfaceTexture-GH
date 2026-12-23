using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Edge-split selection, conforming splits and periodic boundary synchronization.</summary>
internal static class TinBoundaryEdgeRefiner
{
    internal static bool HasSplittableEdge(DataDependentTinMesh mesh, int t, double minSubTexelSpan, out double texelArea)
    {
        DataDependentTinMesh.TriNode tri = mesh._triangles[t];
        TinSite a = mesh._vertices[tri.V0];
        TinSite b = mesh._vertices[tri.V1];
        TinSite c = mesh._vertices[tri.V2];
        texelArea = 0.5 * Math.Abs(((b.X - a.X) * (c.Y - a.Y)) - ((b.Y - a.Y) * (c.X - a.X)));
        if (texelArea <= 2.0 * mesh._minCrossTexel)
        {
            return false;
        }

        double l0 = Math.Sqrt(((c.X - b.X) * (c.X - b.X)) + ((c.Y - b.Y) * (c.Y - b.Y)));
        double l1 = Math.Sqrt(((a.X - c.X) * (a.X - c.X)) + ((a.Y - c.Y) * (a.Y - c.Y)));
        double l2 = Math.Sqrt(((b.X - a.X) * (b.X - a.X)) + ((b.Y - a.Y) * (b.Y - a.Y)));
        double maxEdgeLen = Math.Max(l0, Math.Max(l1, l2));
        if (maxEdgeLen <= minSubTexelSpan + 1e-9)
        {
            return false;
        }

        return (2.0 * texelArea) > (maxEdgeLen * 3e-4);
    }

    internal static bool TryPickSplitEdge(DataDependentTinMesh mesh, 
        int t,
        TextureField field,
        double height,
        double localAllow,
        double minSubTexelSpan,
        ref int sampleEvaluations,
        out int edgeIdx)
    {
        DataDependentTinMesh.TriNode tri = mesh._triangles[t];
        double area = mesh.TriangleTexelArea(t);
        if (area <= 2.0 * mesh._minCrossTexel)
        {
            edgeIdx = -1;
            return false;
        }

        double absHeight = Math.Abs(height);
        int w = field.Width;
        int h = field.Height;

        Span<double> lens = stackalloc double[3];
        double maxEdgeLen = 0.0;
        for (int e = 0; e < 3; e++)
        {
            DataDependentTinMesh.GetEdgeVertices(tri, e, out int va, out int vb);
            TinSite p = mesh._vertices[va];
            TinSite q = mesh._vertices[vb];
            double len = Math.Sqrt(((q.X - p.X) * (q.X - p.X)) + ((q.Y - p.Y) * (q.Y - p.Y)));
            lens[e] = len;
            if (len > maxEdgeLen) maxEdgeLen = len;
        }

        if (maxEdgeLen <= minSubTexelSpan + 1e-9 || (2.0 * area) <= (maxEdgeLen * 3e-4))
        {
            edgeIdx = -1;
            return false;
        }

        // Rivara longest-edge discipline: tighten to longest-edge bisection once altitude shrinks into sub-millitexel range.
        double minAllowedLen = Math.Max(minSubTexelSpan + 1e-9, ((2.0 * area) < (maxEdgeLen * 2e-3) ? 0.85 : 0.55) * maxEdgeLen);

        int bestEdge = -1;
        double bestScore = -1.0;

        for (int e = 0; e < 3; e++)
        {
            double len = lens[e];
            if (len < minAllowedLen)
            {
                continue;
            }

            int nbr = DataDependentTinMesh.GetNeighbor(tri, e);
            if (mesh.IsActive(nbr) && mesh.TriangleTexelArea(nbr) <= 2.0 * mesh._minCrossTexel)
            {
                continue;
            }

            DataDependentTinMesh.GetEdgeVertices(tri, e, out int va, out int vb);
            TinSite p = mesh._vertices[va];
            TinSite q = mesh._vertices[vb];

            double mx = 0.5 * (p.X + q.X);
            double my = 0.5 * (p.Y + q.Y);
            double ms = field.SampleRepeatSmooth((mx + 0.5) / w, (my + 0.5) / h);
            sampleEvaluations++;
            double err = absHeight * Math.Abs(ms - (0.5 * (p.S + q.S)));

            // Strongly prefer cross-bevel curved edges among longest-class edges when midpoint error exceeds tolerance.
            // Prefer splitting edges shared with uncertified/boundary neighbors over invading already-certified regions.
            bool nbrCertified = mesh.IsActive(nbr) && mesh._triangles[nbr].Evaluated && mesh._triangles[nbr].Kind != TextureDemandKind.Uncertified;
            double score = err > 0.20 * localAllow
                ? ((nbrCertified ? 0.5e6 : 1e6) * err) + len
                : (nbrCertified ? 0.5 * len : len);
            if (score > bestScore)
            {
                bestScore = score;
                bestEdge = e;
            }
        }

        edgeIdx = bestEdge;
        return bestEdge >= 0;
    }

    internal static bool SplitEdgeConforming(DataDependentTinMesh mesh, 
        int triIdx,
        int localEdge,
        out List<int> affectedTris,
        ref int sampleEvaluations)
    {
        affectedTris = new List<int>(8);
        return TinBoundaryEdgeRefiner.SplitEdgeConforming(mesh, triIdx, localEdge, affectedTris, ref sampleEvaluations);
    }

    /// <summary>
    /// Conforming edge split replaying the exact same split geometry, writing affected triangles into a
    /// caller-owned buffer so a per-solve refinement loop allocates no <see cref="List{T}"/> per split.
    /// The buffer is cleared at entry; bit-identical to the allocating overload.
    /// </summary>
    internal static bool SplitEdgeConforming(DataDependentTinMesh mesh, 
        int triIdx,
        int localEdge,
        List<int> affectedTris,
        ref int sampleEvaluations)
    {
        ArgumentNullException.ThrowIfNull(affectedTris);
        affectedTris.Clear();
        DataDependentTinMesh.TriNode tri = mesh._triangles[triIdx];
        DataDependentTinMesh.GetEdgeVertices(tri, localEdge, out int va, out int vb);
        TinSite pA = mesh._vertices[va];
        TinSite pB = mesh._vertices[vb];

        int nbr = DataDependentTinMesh.GetNeighbor(tri, localEdge);
        double minSideArea = mesh.IsActive(nbr) ? Math.Min(mesh.TriangleTexelArea(triIdx), mesh.TriangleTexelArea(nbr)) : mesh.TriangleTexelArea(triIdx);

        // Snap bevel edge split onto an interior cell-seam grid line when close to midpoint,
        // resolving SampleRepeatSmooth integer clamp boundaries in 1 split instead of 5.
        double midX = 0.5 * (pA.X + pB.X);
        double midY = 0.5 * (pA.Y + pB.Y);
        double splitX = midX;
        double splitY = midY;
        double bestDistFromHalf = 0.31;

        double dx = pB.X - pA.X;
        if (Math.Abs(dx) > 1e-9)
        {
            double ixMid = Math.Round(midX);
            double tx = (ixMid - pA.X) / dx;
            if (tx >= 0.20 && tx <= 0.80 &&
                Math.Min(tx, 1.0 - tx) * minSideArea > mesh._minCrossTexel &&
                Math.Abs(tx - 0.5) < bestDistFromHalf)
            {
                bestDistFromHalf = Math.Abs(tx - 0.5);
                splitX = ixMid;
                splitY = pA.Y + (tx * (pB.Y - pA.Y));
            }
        }

        double dy = pB.Y - pA.Y;
        if (Math.Abs(dy) > 1e-9)
        {
            double iyMid = Math.Round(midY);
            double ty = (iyMid - pA.Y) / dy;
            if (ty >= 0.20 && ty <= 0.80 &&
                Math.Min(ty, 1.0 - ty) * minSideArea > mesh._minCrossTexel &&
                Math.Abs(ty - 0.5) < bestDistFromHalf)
            {
                splitX = pA.X + (ty * dx);
                splitY = iyMid;
            }
        }

        DataDependentTinMesh.BoundarySide splitSide = default;
        bool isPeriodicBoundary = mesh._periodicBoundaries && TinBoundaryEdgeRefiner.TryClassifyOuterEdge(mesh, tri, localEdge, out splitSide);
        int midV = mesh.AddVertex(splitX, splitY, ref sampleEvaluations);
        if (!TinBoundaryEdgeRefiner.SplitEdgeAtVertex(mesh, triIdx, localEdge, midV, allowFlipBetweenConstant: false, affectedTris))
        {
            return false;
        }

        if (isPeriodicBoundary)
        {
            TinBoundaryEdgeRefiner.TrySplitOppositeBoundary(mesh, splitSide, midV, affectedTris, allowFlipBetweenConstant: false, ref sampleEvaluations);
        }

        return true;
    }

    internal static void SynchronizePeriodicBoundaries(DataDependentTinMesh mesh, 
        List<int>? affectedTris,
        bool allowFlipBetweenConstant,
        ref int sampleEvaluations)
    {
        if (!mesh._periodicBoundaries)
        {
            return;
        }

        var sides = new (DataDependentTinMesh.BoundarySide Src, DataDependentTinMesh.BoundarySide Opp)[]
        {
            (DataDependentTinMesh.BoundarySide.Left, DataDependentTinMesh.BoundarySide.Right),
            (DataDependentTinMesh.BoundarySide.Right, DataDependentTinMesh.BoundarySide.Left),
            (DataDependentTinMesh.BoundarySide.Bottom, DataDependentTinMesh.BoundarySide.Top),
            (DataDependentTinMesh.BoundarySide.Top, DataDependentTinMesh.BoundarySide.Bottom),
        };

        for (int pass = 0; pass < 4; pass++)
        {
            bool anySplit = false;
            for (int si = 0; si < sides.Length; si++)
            {
                (DataDependentTinMesh.BoundarySide srcSide, _) = sides[si];
                var srcVerts = TinBoundaryEdgeRefiner.CollectBoundaryInteriorVertices(mesh, srcSide);
                for (int vi = 0; vi < srcVerts.Count; vi++)
                {
                    if (TinBoundaryEdgeRefiner.TrySplitOppositeBoundary(mesh, srcSide, srcVerts[vi], affectedTris, allowFlipBetweenConstant, ref sampleEvaluations))
                    {
                        anySplit = true;
                    }
                }
            }

            if (!anySplit)
            {
                break;
            }
        }
    }

    internal static List<int> CollectBoundaryInteriorVertices(DataDependentTinMesh mesh, DataDependentTinMesh.BoundarySide side)
    {
        var seen = new HashSet<int>();
        var list = new List<int>();
        foreach (int t in mesh._outerBoundaryTris)
        {
            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            if (!tri.Active)
            {
                continue;
            }

            for (int e = 0; e < 3; e++)
            {
                if (!TinBoundaryEdgeRefiner.TryClassifyOuterEdge(mesh, tri, e, out DataDependentTinMesh.BoundarySide edgeSide) || edgeSide != side)
                {
                    continue;
                }

                DataDependentTinMesh.GetEdgeVertices(tri, e, out int va, out int vb);
                if (va >= 4 && seen.Add(va)) list.Add(va);
                if (vb >= 4 && seen.Add(vb)) list.Add(vb);
            }
        }

        return list;
    }

    internal static bool TryClassifyOuterEdge(DataDependentTinMesh mesh, DataDependentTinMesh.TriNode tri, int edge, out DataDependentTinMesh.BoundarySide side)
    {
        if (DataDependentTinMesh.GetNeighbor(tri, edge) >= 0)
        {
            side = default;
            return false;
        }

        DataDependentTinMesh.GetEdgeVertices(tri, edge, out int va, out int vb);
        TinSite a = mesh._vertices[va];
        TinSite b = mesh._vertices[vb];
        if (a.X == mesh._xDomMin && b.X == mesh._xDomMin) { side = DataDependentTinMesh.BoundarySide.Left; return true; }
        if (a.X == mesh._xDomMax && b.X == mesh._xDomMax) { side = DataDependentTinMesh.BoundarySide.Right; return true; }
        if (a.Y == mesh._yDomMin && b.Y == mesh._yDomMin) { side = DataDependentTinMesh.BoundarySide.Bottom; return true; }
        if (a.Y == mesh._yDomMax && b.Y == mesh._yDomMax) { side = DataDependentTinMesh.BoundarySide.Top; return true; }
        side = default;
        return false;
    }

    internal static int FindOuterEdgeOnSide(DataDependentTinMesh mesh, DataDependentTinMesh.TriNode tri, DataDependentTinMesh.BoundarySide targetSide)
    {
        for (int edge = 0; edge < 3; edge++)
        {
            if (TinBoundaryEdgeRefiner.TryClassifyOuterEdge(mesh, tri, edge, out DataDependentTinMesh.BoundarySide side) && side == targetSide)
            {
                return edge;
            }
        }

        return -1;
    }

    internal static bool TrySplitOppositeBoundary(DataDependentTinMesh mesh, 
        DataDependentTinMesh.BoundarySide srcSide,
        int sourceVert,
        List<int>? affectedTris,
        bool allowFlipBetweenConstant,
        ref int sampleEvaluations,
        List<DataDependentTinMesh.TriRefineState>? protectConvergedStates = null)
    {
        DataDependentTinMesh.BoundarySide oppSide = srcSide switch
        {
            DataDependentTinMesh.BoundarySide.Left => DataDependentTinMesh.BoundarySide.Right,
            DataDependentTinMesh.BoundarySide.Right => DataDependentTinMesh.BoundarySide.Left,
            DataDependentTinMesh.BoundarySide.Bottom => DataDependentTinMesh.BoundarySide.Top,
            _ => DataDependentTinMesh.BoundarySide.Bottom,
        };

        bool isVertical = oppSide == DataDependentTinMesh.BoundarySide.Left || oppSide == DataDependentTinMesh.BoundarySide.Right;
        TinSite src = mesh._vertices[sourceVert];
        double coord = isVertical ? src.Y : src.X;
        double span = isVertical ? (mesh._yDomMax - mesh._yDomMin) : (mesh._xDomMax - mesh._xDomMin);
        double matchTol = Math.Min(1e-11, 1e-6 * span);

        int targetTri = -1;
        int targetEdge = -1;
        foreach (int t in mesh._outerBoundaryTris)
        {
            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            if (!tri.Active)
            {
                continue;
            }

            for (int e = 0; e < 3; e++)
            {
                if (!TinBoundaryEdgeRefiner.TryClassifyOuterEdge(mesh, tri, e, out DataDependentTinMesh.BoundarySide edgeSide) || edgeSide != oppSide)
                {
                    continue;
                }

                DataDependentTinMesh.GetEdgeVertices(tri, e, out int oa, out int ob);
                double ca = isVertical ? mesh._vertices[oa].Y : mesh._vertices[oa].X;
                double cb = isVertical ? mesh._vertices[ob].Y : mesh._vertices[ob].X;
                if (Math.Abs(ca - coord) <= matchTol || Math.Abs(cb - coord) <= matchTol)
                {
                    return false;
                }

                if ((coord - ca) * (cb - coord) > 0.0)
                {
                    targetTri = t;
                    targetEdge = e;
                    break;
                }
            }

            if (targetTri >= 0)
            {
                break;
            }
        }

        if (targetTri < 0)
        {
            return false;
        }

        int mirrorV = TinBoundaryEdgeRefiner.AddBoundaryMirrorVertex(mesh, oppSide, src, ref sampleEvaluations);
        return TinBoundaryEdgeRefiner.SplitEdgeAtVertex(mesh, targetTri, targetEdge, mirrorV, allowFlipBetweenConstant, affectedTris, out _, protectConvergedStates);
    }

    internal static int AddBoundaryMirrorVertex(DataDependentTinMesh mesh, DataDependentTinMesh.BoundarySide oppSide, TinSite src, ref int sampleEvaluations)
    {
        double x = oppSide switch
        {
            DataDependentTinMesh.BoundarySide.Left => mesh._xDomMin,
            DataDependentTinMesh.BoundarySide.Right => mesh._xDomMax,
            _ => src.X,
        };
        double y = oppSide switch
        {
            DataDependentTinMesh.BoundarySide.Bottom => mesh._yDomMin,
            DataDependentTinMesh.BoundarySide.Top => mesh._yDomMax,
            _ => src.Y,
        };
        double u = oppSide switch
        {
            DataDependentTinMesh.BoundarySide.Left => mesh._uMin,
            DataDependentTinMesh.BoundarySide.Right => mesh._uMax,
            _ => src.U,
        };
        double v = oppSide switch
        {
            DataDependentTinMesh.BoundarySide.Bottom => mesh._vMin,
            DataDependentTinMesh.BoundarySide.Top => mesh._vMax,
            _ => src.V,
        };

        TinSite site = mesh._tinField.SampleBoundaryMirror(x, y, u, v, ref sampleEvaluations);

        int idx = mesh._vertices.Count;
        mesh._vertices.Add(site);
        return idx;
    }

    internal static bool SplitEdgeAtVertex(DataDependentTinMesh mesh, 
        int triIdx,
        int localEdge,
        int splitV,
        bool allowFlipBetweenConstant,
        List<int>? affectedTris,
        List<DataDependentTinMesh.TriRefineState>? protectConvergedStates = null) =>
        TinBoundaryEdgeRefiner.SplitEdgeAtVertex(mesh, triIdx, localEdge, splitV, allowFlipBetweenConstant, affectedTris, out _, protectConvergedStates);

    internal static bool SplitEdgeAtVertex(DataDependentTinMesh mesh, 
        int triIdx,
        int localEdge,
        int splitV,
        bool allowFlipBetweenConstant,
        List<int>? affectedTris,
        out int anyIncidentTri,
        List<DataDependentTinMesh.TriRefineState>? protectConvergedStates = null)
    {
        anyIncidentTri = -1;
        DataDependentTinMesh.TriNode tri = mesh._triangles[triIdx];
        DataDependentTinMesh.GetEdgeVertices(tri, localEdge, out int va, out int vb);
        if (splitV == va || splitV == vb)
        {
            return false;
        }

        int vc = DataDependentTinMesh.GetOppositeVertex(tri, localEdge);
        int nbr = DataDependentTinMesh.GetNeighbor(tri, localEdge);
        bool wasConstrained = DataDependentTinMesh.GetConstrained(tri, localEdge);
        mesh._flipStack.Clear();

        if (nbr < 0)
        {
            int triEdgeVB = (localEdge + 1) % 3;
            int triEdgeVA = (localEdge + 2) % 3;
            int nTriVB = DataDependentTinMesh.GetNeighbor(tri, triEdgeVB);
            bool cTriVB = DataDependentTinMesh.GetConstrained(tri, triEdgeVB);
            int nTriVA = DataDependentTinMesh.GetNeighbor(tri, triEdgeVA);
            bool cTriVA = DataDependentTinMesh.GetConstrained(tri, triEdgeVA);

            mesh.DeactivateTriangle(triIdx);
            int t1 = mesh.AddTriangle(va, splitV, vc);
            int t2 = mesh.AddTriangle(splitV, vb, vc);

            mesh.LinkOuter(t1, 1, nTriVA, cTriVA);
            mesh.LinkOuter(t1, 2, -1, wasConstrained);
            mesh.LinkOuter(t2, 0, nTriVB, cTriVB);
            mesh.LinkOuter(t2, 2, -1, wasConstrained);
            mesh.LinkPair(t1, 0, t2, 1, constrained: false);

            affectedTris?.Add(t1);
            affectedTris?.Add(t2);
            mesh._flipStack.Push((t1, splitV));
            mesh._flipStack.Push((t2, splitV));
            TinMeshExportAndLocate.LegalizeEdges(mesh, mesh._flipStack, allowFlipBetweenConstant, affectedTris, protectConvergedStates);

            // LegalizeEdges rewrites flipped pairs in-place with V0 = splitV, keeping t1 and t2 active and incident to splitV.
            anyIncidentTri = t1;
            return true;
        }

        DataDependentTinMesh.TriNode nNode = mesh._triangles[nbr];
        int nLocal = mesh.FindLocalEdge(nbr, vb, va);
        if (nLocal < 0)
        {
            return false;
        }

        int vd = DataDependentTinMesh.GetOppositeVertex(nNode, nLocal);
        int nEdgeVB = (localEdge + 1) % 3;
        int nEdgeVA = (localEdge + 2) % 3;
        int outerTriVB = DataDependentTinMesh.GetNeighbor(tri, nEdgeVB);
        bool cOuterTriVB = DataDependentTinMesh.GetConstrained(tri, nEdgeVB);
        int outerTriVA = DataDependentTinMesh.GetNeighbor(tri, nEdgeVA);
        bool cOuterTriVA = DataDependentTinMesh.GetConstrained(tri, nEdgeVA);

        int nbrEdgeVA = (nLocal + 1) % 3;
        int nbrEdgeVB = (nLocal + 2) % 3;
        int nNbrVA = DataDependentTinMesh.GetNeighbor(nNode, nbrEdgeVA);
        bool cNbrVA = DataDependentTinMesh.GetConstrained(nNode, nbrEdgeVA);
        int nNbrVB = DataDependentTinMesh.GetNeighbor(nNode, nbrEdgeVB);
        bool cNbrVB = DataDependentTinMesh.GetConstrained(nNode, nbrEdgeVB);

        mesh.DeactivateTriangle(triIdx);
        mesh.DeactivateTriangle(nbr);

        int tA = mesh.AddTriangle(va, splitV, vc);
        int tB = mesh.AddTriangle(splitV, vb, vc);
        int tC = mesh.AddTriangle(vb, splitV, vd);
        int tD = mesh.AddTriangle(splitV, va, vd);

        mesh.LinkOuter(tA, 1, outerTriVA, cOuterTriVA);
        mesh.LinkOuter(tB, 0, outerTriVB, cOuterTriVB);
        mesh.LinkOuter(tC, 1, nNbrVB, cNbrVB);
        mesh.LinkOuter(tD, 0, nNbrVA, cNbrVA);

        mesh.LinkPair(tA, 0, tB, 1, constrained: false);
        mesh.LinkPair(tC, 0, tD, 1, constrained: false);
        mesh.LinkPair(tA, 2, tD, 2, constrained: wasConstrained);
        mesh.LinkPair(tB, 2, tC, 2, constrained: wasConstrained);

        affectedTris?.Add(tA);
        affectedTris?.Add(tB);
        affectedTris?.Add(tC);
        affectedTris?.Add(tD);

        mesh._flipStack.Push((tA, splitV));
        mesh._flipStack.Push((tB, splitV));
        mesh._flipStack.Push((tC, splitV));
        mesh._flipStack.Push((tD, splitV));
        TinMeshExportAndLocate.LegalizeEdges(mesh, mesh._flipStack, allowFlipBetweenConstant, affectedTris, protectConvergedStates);

        // LegalizeEdges rewrites flipped pairs in-place with V0 = splitV, keeping tA..tD active and incident to splitV.
        anyIncidentTri = tA;
        return true;
    }
}
