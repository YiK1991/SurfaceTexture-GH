using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Constrained PSLG segment insertion, recursive splitting and cavity ear clipping.</summary>
internal static class TinConstraintSegmentInserter
{
    private readonly record struct BoundaryEdgeRef(int Tri, int Edge, bool Constrained);

    internal static void InsertConstraintSegment(DataDependentTinMesh mesh, 
        int vStart,
        int vEnd,
        int depth,
        ref List<int>[] vertexStars,
        ref int sampleEvaluations)
    {
        if (vStart == vEnd || depth > 32)
        {
            return;
        }

        List<int> startStar = vertexStars[vStart];
        for (int i = 0; i < startStar.Count; i++)
        {
            int t = startStar[i];
            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            int e = mesh.FindLocalEdge(t, vStart, vEnd);
            if (e >= 0)
            {
                mesh.SetConstrained(t, e, true);
                int nbr = DataDependentTinMesh.GetNeighbor(tri, e);
                if (mesh.IsActive(nbr))
                {
                    int ne = mesh.FindLocalEdge(nbr, vEnd, vStart);
                    if (ne >= 0) mesh.SetConstrained(nbr, ne, true);
                }

                return;
            }
        }

        TinSite vs = mesh._vertices[vStart];
        TinSite ve = mesh._vertices[vEnd];
        double segLen = Math.Sqrt(((ve.X - vs.X) * (ve.X - vs.X)) + ((ve.Y - vs.Y) * (ve.Y - vs.Y)));
        if (segLen <= 1e-12)
        {
            return;
        }

        int firstTri = -1;
        int oppEdge = -1;
        for (int i = 0; i < startStar.Count; i++)
        {
            int t = startStar[i];
            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            int e = DataDependentTinMesh.GetEdgeOpposite(tri, vStart);
            DataDependentTinMesh.GetEdgeVertices(tri, e, out int va, out int vb);
            double perpA = TinGeometryPredicatesAndStars.Orient2D(mesh, vStart, vEnd, va) / segLen;
            double perpB = TinGeometryPredicatesAndStars.Orient2D(mesh, vStart, vEnd, vb) / segLen;

            if (Math.Abs(perpA) <= 1e-9 && TinGeometryPredicatesAndStars.IsStrictlyBetween(mesh, vStart, vEnd, va))
            {
                TinConstraintSegmentInserter.InsertConstraintSegment(mesh, vStart, va, depth + 1, ref vertexStars, ref sampleEvaluations);
                TinConstraintSegmentInserter.InsertConstraintSegment(mesh, va, vEnd, depth + 1, ref vertexStars, ref sampleEvaluations);
                return;
            }

            if (Math.Abs(perpB) <= 1e-9 && TinGeometryPredicatesAndStars.IsStrictlyBetween(mesh, vStart, vEnd, vb))
            {
                TinConstraintSegmentInserter.InsertConstraintSegment(mesh, vStart, vb, depth + 1, ref vertexStars, ref sampleEvaluations);
                TinConstraintSegmentInserter.InsertConstraintSegment(mesh, vb, vEnd, depth + 1, ref vertexStars, ref sampleEvaluations);
                return;
            }

            if (perpA < 0.0 && perpB > 0.0)
            {
                firstTri = t;
                oppEdge = e;
                break;
            }
        }

        if (firstTri < 0)
        {
            return;
        }

        if (DataDependentTinMesh.GetConstrained(mesh._triangles[firstTri], oppEdge))
        {
            DataDependentTinMesh.GetEdgeVertices(mesh._triangles[firstTri], oppEdge, out int cva, out int cvb);
            TinConstraintSegmentInserter.SplitCrossedConstraintAndRecurse(mesh, firstTri, oppEdge, cva, cvb, vStart, vEnd, depth, ref vertexStars, ref sampleEvaluations);
            return;
        }

        var crossedTris = new List<int> { firstTri };
        var leftChain = new List<int> { vStart };
        var rightChain = new List<int> { vStart };

        DataDependentTinMesh.GetEdgeVertices(mesh._triangles[firstTri], oppEdge, out int curRight, out int curLeft);
        rightChain.Add(curRight);
        leftChain.Add(curLeft);

        int curTri = firstTri;
        int curExitEdge = oppEdge;

        while (true)
        {
            if (DataDependentTinMesh.GetConstrained(mesh._triangles[curTri], curExitEdge))
            {
                TinConstraintSegmentInserter.SplitCrossedConstraintAndRecurse(mesh, curTri, curExitEdge, curRight, curLeft, vStart, vEnd, depth, ref vertexStars, ref sampleEvaluations);
                return;
            }

            int nextTri = DataDependentTinMesh.GetNeighbor(mesh._triangles[curTri], curExitEdge);
            if (!mesh.IsActive(nextTri))
            {
                return;
            }

            crossedTris.Add(nextTri);
            DataDependentTinMesh.TriNode nextNode = mesh._triangles[nextTri];
            int enterEdge = mesh.FindLocalEdge(nextTri, curLeft, curRight);
            if (enterEdge < 0)
            {
                return;
            }

            int oppV = DataDependentTinMesh.GetOppositeVertex(nextNode, enterEdge);
            if (oppV == vEnd)
            {
                leftChain.Add(vEnd);
                rightChain.Add(vEnd);
                break;
            }

            double perp = TinGeometryPredicatesAndStars.Orient2D(mesh, vStart, vEnd, oppV) / segLen;
            if (Math.Abs(perp) <= 1e-9 && TinGeometryPredicatesAndStars.IsStrictlyBetween(mesh, vStart, vEnd, oppV))
            {
                TinConstraintSegmentInserter.InsertConstraintSegment(mesh, vStart, oppV, depth + 1, ref vertexStars, ref sampleEvaluations);
                TinConstraintSegmentInserter.InsertConstraintSegment(mesh, oppV, vEnd, depth + 1, ref vertexStars, ref sampleEvaluations);
                return;
            }

            if (perp > 0.0)
            {
                curLeft = oppV;
                leftChain.Add(oppV);
                curExitEdge = (enterEdge + 1) % 3;
            }
            else
            {
                curRight = oppV;
                rightChain.Add(oppV);
                curExitEdge = (enterEdge + 2) % 3;
            }

            curTri = nextTri;
        }

        var cavitySet = new HashSet<int>(crossedTris);
        var outerMap = new Dictionary<(int A, int B), BoundaryEdgeRef>();

        for (int i = 0; i < crossedTris.Count; i++)
        {
            int t = crossedTris[i];
            DataDependentTinMesh.TriNode node = mesh._triangles[t];
            for (int e = 0; e < 3; e++)
            {
                int nbr = DataDependentTinMesh.GetNeighbor(node, e);
                if (nbr >= 0 && cavitySet.Contains(nbr))
                {
                    continue;
                }

                DataDependentTinMesh.GetEdgeVertices(node, e, out int va, out int vb);
                int nbrEdge = mesh.IsActive(nbr) ? mesh.FindLocalEdge(nbr, vb, va) : -1;
                outerMap[(va, vb)] = new BoundaryEdgeRef(nbr, nbrEdge, DataDependentTinMesh.GetConstrained(node, e));
            }
        }

        for (int i = 0; i < crossedTris.Count; i++)
        {
            int ct = crossedTris[i];
            DataDependentTinMesh.TriNode cNode = mesh._triangles[ct];
            if (cNode.Active)
            {
                TinGeometryPredicatesAndStars.RemoveTriangleFromLocalStars(vertexStars, cNode, ct);
                mesh.DeactivateTriangle(ct);
            }
        }

        // Left cavity polygon in CCW order: [vStart, vEnd, left[k], ..., left[1]].
        var leftPoly = new List<int>(leftChain.Count);
        leftPoly.Add(vStart);
        for (int i = leftChain.Count - 1; i >= 1; i--)
        {
            if (leftChain[i] != leftPoly[^1])
            {
                leftPoly.Add(leftChain[i]);
            }
        }

        // Right cavity polygon in CCW order: [vStart, right[1], ..., right[m], vEnd].
        var rightPoly = new List<int>(rightChain.Count);
        for (int i = 0; i < rightChain.Count; i++)
        {
            if (rightPoly.Count == 0 || rightChain[i] != rightPoly[^1])
            {
                rightPoly.Add(rightChain[i]);
            }
        }

        var newTris = new List<int>(leftPoly.Count + rightPoly.Count);
        TinConstraintSegmentInserter.EarClipSimpleCavity(mesh, leftPoly, newTris);
        TinConstraintSegmentInserter.EarClipSimpleCavity(mesh, rightPoly, newTris);

        var newEdges = new Dictionary<(int A, int B), (int Tri, int Edge)>(newTris.Count * 3);
        for (int i = 0; i < newTris.Count; i++)
        {
            int nt = newTris[i];
            DataDependentTinMesh.TriNode nNode = mesh._triangles[nt];
            vertexStars[nNode.V0].Add(nt);
            vertexStars[nNode.V1].Add(nt);
            vertexStars[nNode.V2].Add(nt);
            for (int e = 0; e < 3; e++)
            {
                DataDependentTinMesh.GetEdgeVertices(nNode, e, out int va, out int vb);
                newEdges[(va, vb)] = (nt, e);
            }
        }

        var flipStack = new Stack<(int Tri, int OppVert)>();
        foreach (KeyValuePair<(int A, int B), (int Tri, int Edge)> kvp in newEdges)
        {
            (int va, int vb) = kvp.Key;
            (int nt, int ne) = kvp.Value;

            if (outerMap.TryGetValue((va, vb), out BoundaryEdgeRef outer))
            {
                mesh.LinkOuter(nt, ne, outer.Tri, outer.Edge >= 0 ? outer.Constrained : true);
            }
            else if (newEdges.TryGetValue((vb, va), out (int Tri, int Edge) twin))
            {
                bool isInsertedConstraint = (va == vStart && vb == vEnd) || (va == vEnd && vb == vStart);
                if (nt < twin.Tri)
                {
                    mesh.LinkPair(nt, ne, twin.Tri, twin.Edge, isInsertedConstraint);
                    if (!isInsertedConstraint)
                    {
                        flipStack.Push((nt, DataDependentTinMesh.GetOppositeVertex(mesh._triangles[nt], ne)));
                    }
                }
            }
        }

        var legalizedTris = new List<int>(newTris);
        TinMeshExportAndLocate.LegalizeEdges(mesh, flipStack, allowFlipBetweenConstant: true, touchedTris: legalizedTris);
        TinGeometryPredicatesAndStars.SyncLocalVertexStars(mesh, vertexStars, legalizedTris);
    }

    internal static void SplitCrossedConstraintAndRecurse(DataDependentTinMesh mesh, 
        int triIdx,
        int localEdge,
        int edgeA,
        int edgeB,
        int vStart,
        int vEnd,
        int depth,
        ref List<int>[] vertexStars,
        ref int sampleEvaluations)
    {
        if (depth > 30)
        {
            return;
        }

        TinSite vs = mesh._vertices[vStart];
        TinSite ve = mesh._vertices[vEnd];
        TinSite va = mesh._vertices[edgeA];
        TinSite vb = mesh._vertices[edgeB];

        double u = 0.5;
        if (DataDependentTinMesh.TryIntersectSegments(
                new Vec2(vs.X, vs.Y),
                new Vec2(ve.X, ve.Y),
                new Vec2(va.X, va.Y),
                new Vec2(vb.X, vb.Y),
                out _,
                out double hitU))
        {
            u = hitU;
        }

        if (u <= 1e-6)
        {
            TinConstraintSegmentInserter.InsertConstraintSegment(mesh, vStart, edgeA, depth + 1, ref vertexStars, ref sampleEvaluations);
            TinConstraintSegmentInserter.InsertConstraintSegment(mesh, edgeA, vEnd, depth + 1, ref vertexStars, ref sampleEvaluations);
            return;
        }

        if (u >= 1.0 - 1e-6)
        {
            TinConstraintSegmentInserter.InsertConstraintSegment(mesh, vStart, edgeB, depth + 1, ref vertexStars, ref sampleEvaluations);
            TinConstraintSegmentInserter.InsertConstraintSegment(mesh, edgeB, vEnd, depth + 1, ref vertexStars, ref sampleEvaluations);
            return;
        }

        u = Math.Clamp(u, 1e-5, 1.0 - 1e-5);
        double ix = va.X + (u * (vb.X - va.X));
        double iy = va.Y + (u * (vb.Y - va.Y));
        int xV = mesh.AddVertex(ix, iy, ref sampleEvaluations);
        TinGeometryPredicatesAndStars.EnsureLocalVertexStarCapacity(ref vertexStars, mesh._vertices.Count);

        DataDependentTinMesh.TriNode oldTri = mesh._triangles[triIdx];
        int oldNbr = DataDependentTinMesh.GetNeighbor(oldTri, localEdge);
        bool hadActiveNbr = mesh.IsActive(oldNbr);
        DataDependentTinMesh.TriNode oldNbrNode = hadActiveNbr ? mesh._triangles[oldNbr] : default;

        var splitAffected = new List<int>(8);
        if (TinBoundaryEdgeRefiner.SplitEdgeAtVertex(mesh, triIdx, localEdge, xV, allowFlipBetweenConstant: true, splitAffected, out _))
        {
            TinGeometryPredicatesAndStars.RemoveTriangleFromLocalStars(vertexStars, oldTri, triIdx);
            if (hadActiveNbr)
            {
                TinGeometryPredicatesAndStars.RemoveTriangleFromLocalStars(vertexStars, oldNbrNode, oldNbr);
            }

            TinGeometryPredicatesAndStars.SyncLocalVertexStars(mesh, vertexStars, splitAffected);
            TinConstraintSegmentInserter.InsertConstraintSegment(mesh, vStart, xV, depth + 1, ref vertexStars, ref sampleEvaluations);
            TinConstraintSegmentInserter.InsertConstraintSegment(mesh, xV, vEnd, depth + 1, ref vertexStars, ref sampleEvaluations);
        }
    }

    internal static void EarClipSimpleCavity(DataDependentTinMesh mesh, List<int> poly, List<int> createdTris)
    {
        var ring = new List<int>(poly);
        while (ring.Count > 3)
        {
            int m = ring.Count;
            int bestGoodIdx = -1;
            double bestGoodScore = -1.0;
            int bestFallbackIdx = -1;
            double bestFallbackScore = -1.0;

            for (int i = 0; i < m; i++)
            {
                int vp = ring[(i + m - 1) % m];
                int vc = ring[i];
                int vn = ring[(i + 1) % m];

                double area = TinGeometryPredicatesAndStars.Orient2D(mesh, vp, vc, vn);
                if (area <= 0.0)
                {
                    continue;
                }

                bool containsVertex = false;
                for (int j = 0; j < m; j++)
                {
                    int testV = ring[j];
                    if (testV == vp || testV == vc || testV == vn)
                    {
                        continue;
                    }

                    if (TinGeometryPredicatesAndStars.PointInOrOnTriangle(mesh, vp, vc, vn, testV))
                    {
                        containsVertex = true;
                        break;
                    }
                }

                if (!containsVertex)
                {
                    if (area > mesh._minCrossTexel && area > bestGoodScore)
                    {
                        bestGoodScore = area;
                        bestGoodIdx = i;
                    }
                    else if (area > bestFallbackScore)
                    {
                        bestFallbackScore = area;
                        bestFallbackIdx = i;
                    }
                }
            }

            int bestIdx = bestGoodIdx >= 0 ? bestGoodIdx : bestFallbackIdx;
            if (bestIdx < 0)
            {
                break;
            }

            int a = ring[(bestIdx + m - 1) % m];
            int b = ring[bestIdx];
            int c = ring[(bestIdx + 1) % m];
            createdTris.Add(mesh.AddTriangle(a, b, c));
            ring.RemoveAt(bestIdx);
        }

        if (ring.Count == 3 && TinGeometryPredicatesAndStars.Orient2D(mesh, ring[0], ring[1], ring[2]) > 0.0)
        {
            createdTris.Add(mesh.AddTriangle(ring[0], ring[1], ring[2]));
        }
    }
}
