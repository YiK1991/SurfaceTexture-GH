using System;
using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Evaluates newly inserted interior and shared boundary edge midpoints against real source domains
/// and displacement fields for <see cref="SharedCreaseManualEdgeRefiner"/>.
/// </summary>
internal interface ISharedCreaseEdgeMidpointEvaluator
{
    bool TryCreateInteriorEdgeMidpoint(
        int patchId,
        int localU,
        int localV,
        out int localMid,
        out Point3d displacedMid,
        out string? failureDetail);

    bool TryCreateSharedEdgeMidpoint(
        int patchId0,
        int localU0,
        int localV0,
        int patchId1,
        int localU1,
        int localV1,
        out int localMid0,
        out int localMid1,
        out PatchSideConstraint side0,
        out PatchSideConstraint side1,
        out string? failureDetail);
}

internal readonly record struct SharedCreaseEdgeRefinementStats(
    int SplitCount,
    bool BudgetLimited,
    double InitialMaxEdge,
    double FinalMaxEdge);

/// <summary>
/// Conforming longest-edge bisection refiner operating on an already miter-assembled multi-patch
/// <see cref="Mesh"/> so post-miter 3D edge lengths respect <c>maxEdgeLength</c> without collapsing
/// shared creases or averaging displaced positions across corners/seams.
/// </summary>
internal static class SharedCreaseManualEdgeRefiner
{
    internal static bool TryRefineToMaxEdge(
        Mesh assembledMesh,
        ref int[] facePatchIds,
        ref (int A, int B, int C)[] faceLocalTris,
        ref bool[] faceIsCrease,
        ISharedCreaseEdgeMidpointEvaluator evaluator,
        double maxEdgeLength,
        double maxAbsHeight,
        int maxTotalTriangles,
        out SharedCreaseEdgeRefinementStats stats,
        out string? failureDetail) =>
        TryRefineToMaxEdge(
            assembledMesh,
            ref facePatchIds,
            ref faceLocalTris,
            ref faceIsCrease,
            evaluator,
            maxEdgeLength,
            maxAbsHeight,
            maxTotalTriangles,
            initialVertexIsCrease: null,
            out stats,
            out failureDetail);

    internal static bool TryRefineToMaxEdge(
        Mesh assembledMesh,
        ref int[] facePatchIds,
        ref (int A, int B, int C)[] faceLocalTris,
        ref bool[] faceIsCrease,
        ISharedCreaseEdgeMidpointEvaluator evaluator,
        double maxEdgeLength,
        double maxAbsHeight,
        int maxTotalTriangles,
        bool[]? initialVertexIsCrease,
        out SharedCreaseEdgeRefinementStats stats,
        out string? failureDetail)
    {
        stats = default;
        failureDetail = null;

        if (assembledMesh is null || !assembledMesh.IsValid ||
            facePatchIds is null || faceLocalTris is null || faceIsCrease is null ||
            evaluator is null ||
            !double.IsFinite(maxEdgeLength) || !(maxEdgeLength > 0.0) ||
            !double.IsFinite(maxAbsHeight) || maxAbsHeight < 0.0)
        {
            failureDetail = "Post-miter Manual edge refinement received invalid mesh, provenance arrays, or edge limit.";
            return false;
        }

        int initialFaceCount = assembledMesh.Faces.Count;
        int initialVertCount = assembledMesh.Vertices.Count;
        if (initialFaceCount == 0 || initialVertCount < 3 ||
            assembledMesh.Faces.TriangleCount != initialFaceCount ||
            facePatchIds.Length != initialFaceCount ||
            faceLocalTris.Length != initialFaceCount ||
            faceIsCrease.Length != initialFaceCount ||
            (initialVertexIsCrease is not null && initialVertexIsCrease.Length != initialVertCount))
        {
            failureDetail = "Post-miter Manual edge refinement requires a non-empty valid triangle mesh matching facet provenance.";
            return false;
        }

        if (!TryComputeMaxEdgeSq(assembledMesh, out double initialMaxSq))
        {
            failureDetail = "Mesh contains non-finite vertex coordinates before Manual edge refinement.";
            return false;
        }

        double maxEdgeSq = maxEdgeLength * maxEdgeLength;
        if (initialMaxSq <= maxEdgeSq)
        {
            double edgeLen = Math.Sqrt(initialMaxSq);
            stats = new SharedCreaseEdgeRefinementStats(0, false, edgeLen, edgeLen);
            return true;
        }

        var verts = new List<Point3d>(initialVertCount + 128);
        for (int vi = 0; vi < initialVertCount; vi++)
        {
            verts.Add(assembledMesh.Vertices.Point3dAt(vi));
        }

        var tris = new List<(int A, int B, int C)>(initialFaceCount + 256);
        for (int fi = 0; fi < initialFaceCount; fi++)
        {
            MeshFace f = assembledMesh.Faces[fi];
            tris.Add((f.A, f.B, f.C));
        }

        var patchIds = new List<int>(facePatchIds);
        var localTris = new List<(int A, int B, int C)>(faceLocalTris);
        var isCreaseList = new List<bool>(faceIsCrease);

        // Track per-vertex crease membership so split child triangles recompute faceIsCrease
        // from their actual 3 vertices rather than inheriting a parent triangle's crease flag.
        bool[] seedVertexCrease = initialVertexIsCrease is not null
            ? initialVertexIsCrease
            : InferInitialCreaseVertices(initialVertCount, tris, patchIds, isCreaseList);
        var vertexIsCrease = new List<bool>(initialVertCount + 128);
        vertexIsCrease.AddRange(seedVertexCrease);

        var edgeToTris = new Dictionary<(int Lo, int Hi), (int T0, int T1)>(initialFaceCount * 2);
        for (int ti = 0; ti < tris.Count; ti++)
        {
            (int a, int b, int c) = tris[ti];
            if (!TryRegisterEdgeTri(edgeToTris, a, b, ti, out failureDetail) ||
                !TryRegisterEdgeTri(edgeToTris, b, c, ti, out failureDetail) ||
                !TryRegisterEdgeTri(edgeToTris, c, a, ti, out failureDetail))
            {
                return false;
            }
        }

        var heap = new PriorityQueue<(int Lo, int Hi), double>();
        foreach (KeyValuePair<(int Lo, int Hi), (int T0, int T1)> kvp in edgeToTris)
        {
            (int lo, int hi) = kvp.Key;
            double lenSq = verts[lo].DistanceToSquared(verts[hi]);
            if (lenSq > maxEdgeSq)
            {
                heap.Enqueue((lo, hi), -lenSq);
            }
        }

        int splitCount = 0;
        bool budgetLimited = false;

        while (heap.Count > 0)
        {
            (int gLo, int gHi) = heap.Dequeue();
            if (!edgeToTris.TryGetValue((gLo, gHi), out (int T0, int T1) inc) || inc.T0 < 0)
            {
                continue;
            }

            double liveLenSq = verts[gLo].DistanceToSquared(verts[gHi]);
            if (liveLenSq <= maxEdgeSq)
            {
                continue;
            }

            int t0 = inc.T0;
            int t1 = inc.T1;
            int addedTris = t1 >= 0 ? 2 : 1;
            if (tris.Count + addedTris > maxTotalTriangles)
            {
                budgetLimited = true;
                break;
            }

            if (!TryOrientEdgeOnTri(
                    tris[t0], localTris[t0], gLo, gHi,
                    out int gA0, out int gB0, out int gOpp0,
                    out int lA0, out int lB0, out int lOpp0,
                    out int lU0, out int lV0))
            {
                failureDetail = $"Edge adjacency mismatch on triangle {t0} for ({gLo}, {gHi}).";
                return false;
            }

            int gA1 = -1, gB1 = -1, gOpp1 = -1, lA1 = -1, lB1 = -1, lOpp1 = -1, lU1 = -1, lV1 = -1;
            if (t1 >= 0 && !TryOrientEdgeOnTri(
                    tris[t1], localTris[t1], gLo, gHi,
                    out gA1, out gB1, out gOpp1,
                    out lA1, out lB1, out lOpp1,
                    out lU1, out lV1))
            {
                failureDetail = $"Edge adjacency mismatch on adjacent triangle {t1} for ({gLo}, {gHi}).";
                return false;
            }

            int pid0 = patchIds[t0];
            int lMid0;
            int lMid1;
            Point3d displacedMid;
            bool midIsCrease;

            bool isSharedBoundary = t1 >= 0 &&
                (pid0 != patchIds[t1] || lU0 != lU1 || lV0 != lV1);

            if (!isSharedBoundary)
            {
                if (!evaluator.TryCreateInteriorEdgeMidpoint(
                        pid0, lU0, lV0, out lMid0, out displacedMid, out failureDetail))
                {
                    return false;
                }

                lMid1 = lMid0;
                midIsCrease = false;
            }
            else
            {
                if (!evaluator.TryCreateSharedEdgeMidpoint(
                        pid0, lU0, lV0,
                        patchIds[t1], lU1, lV1,
                        out lMid0, out lMid1,
                        out PatchSideConstraint side0, out PatchSideConstraint side1,
                        out failureDetail))
                {
                    return false;
                }

                if (!SharedCreaseAssembler.TrySolveBoundarySiteDisplacedPosition(
                        new[] { side0, side1 },
                        maxAbsHeight,
                        out displacedMid,
                        out midIsCrease,
                        out failureDetail))
                {
                    return false;
                }
            }

            if (!displacedMid.IsValid ||
                !double.IsFinite(displacedMid.X) ||
                !double.IsFinite(displacedMid.Y) ||
                !double.IsFinite(displacedMid.Z))
            {
                failureDetail = $"Evaluated Manual edge midpoint on ({gLo}, {gHi}) is non-finite.";
                return false;
            }

            int gMid = verts.Count;
            verts.Add(displacedMid);
            vertexIsCrease.Add(midIsCrease);
            edgeToTris.Remove((gLo, gHi));

            int t0New = tris.Count;
            tris[t0] = (gA0, gMid, gOpp0);
            localTris[t0] = (lA0, lMid0, lOpp0);
            isCreaseList[t0] = vertexIsCrease[gA0] || midIsCrease || vertexIsCrease[gOpp0];

            tris.Add((gMid, gB0, gOpp0));
            localTris.Add((lMid0, lB0, lOpp0));
            patchIds.Add(pid0);
            isCreaseList.Add(midIsCrease || vertexIsCrease[gB0] || vertexIsCrease[gOpp0]);

            if (!TryReplaceEdgeTri(edgeToTris, gB0, gOpp0, t0, t0New, out failureDetail) ||
                !TryRegisterEdgeTri(edgeToTris, gA0, gMid, t0, out failureDetail) ||
                !TryRegisterEdgeTri(edgeToTris, gMid, gB0, t0New, out failureDetail) ||
                !TryRegisterEdgeTri(edgeToTris, gMid, gOpp0, t0, out failureDetail) ||
                !TryRegisterEdgeTri(edgeToTris, gMid, gOpp0, t0New, out failureDetail))
            {
                return false;
            }

            if (t1 >= 0)
            {
                int t1New = tris.Count;
                int pid1 = patchIds[t1];
                tris[t1] = (gA1, gMid, gOpp1);
                localTris[t1] = (lA1, lMid1, lOpp1);
                isCreaseList[t1] = vertexIsCrease[gA1] || midIsCrease || vertexIsCrease[gOpp1];

                tris.Add((gMid, gB1, gOpp1));
                localTris.Add((lMid1, lB1, lOpp1));
                patchIds.Add(pid1);
                isCreaseList.Add(midIsCrease || vertexIsCrease[gB1] || vertexIsCrease[gOpp1]);

                if (!TryReplaceEdgeTri(edgeToTris, gB1, gOpp1, t1, t1New, out failureDetail) ||
                    !TryRegisterEdgeTri(edgeToTris, gA1, gMid, t1, out failureDetail) ||
                    !TryRegisterEdgeTri(edgeToTris, gMid, gB1, t1New, out failureDetail) ||
                    !TryRegisterEdgeTri(edgeToTris, gMid, gOpp1, t1, out failureDetail) ||
                    !TryRegisterEdgeTri(edgeToTris, gMid, gOpp1, t1New, out failureDetail))
                {
                    return false;
                }

                EnqueueIfOverlong(heap, verts, gMid, gOpp1, maxEdgeSq);
            }

            EnqueueIfOverlong(heap, verts, gLo, gMid, maxEdgeSq);
            EnqueueIfOverlong(heap, verts, gMid, gHi, maxEdgeSq);
            EnqueueIfOverlong(heap, verts, gMid, gOpp0, maxEdgeSq);
            splitCount++;
        }

        for (int vi = initialVertCount; vi < verts.Count; vi++)
        {
            Point3d pt = verts[vi];
            assembledMesh.Vertices.Add(pt.X, pt.Y, pt.Z);
        }

        for (int fi = 0; fi < initialFaceCount; fi++)
        {
            (int a, int b, int c) = tris[fi];
            assembledMesh.Faces.SetFace(fi, a, b, c);
        }

        for (int fi = initialFaceCount; fi < tris.Count; fi++)
        {
            (int a, int b, int c) = tris[fi];
            assembledMesh.Faces.AddFace(a, b, c);
        }

        assembledMesh.FaceNormals.ComputeFaceNormals();
        assembledMesh.Normals.ComputeNormals();
        if (!assembledMesh.IsValid ||
            assembledMesh.Vertices.Count != verts.Count ||
            assembledMesh.Faces.Count != tris.Count)
        {
            failureDetail = "Post-miter Manual edge refinement produced an invalid mesh or mismatched counts.";
            return false;
        }

        if (!TryComputeMaxEdgeSq(assembledMesh, out double finalMaxSq))
        {
            failureDetail = "Post-miter Manual edge refinement produced non-finite vertex coordinates.";
            return false;
        }

        facePatchIds = patchIds.ToArray();
        faceLocalTris = localTris.ToArray();
        faceIsCrease = isCreaseList.ToArray();
        stats = new SharedCreaseEdgeRefinementStats(
            splitCount,
            budgetLimited,
            Math.Sqrt(initialMaxSq),
            Math.Sqrt(finalMaxSq));
        return true;
    }

    /// <summary>
    /// Infers per-vertex crease membership from initial multi-patch triangle topology and
    /// <see cref="SharedCreaseAssembler"/> facet crease flags: a vertex is a crease vertex iff
    /// it is shared by at least two distinct patches and every incident face is marked as a crease face.
    /// </summary>
    internal static bool[] InferInitialCreaseVertices(
        int vertCount,
        IReadOnlyList<(int A, int B, int C)> tris,
        IReadOnlyList<int> patchIds,
        IReadOnlyList<bool> faceIsCrease)
    {
        var firstPatch = new int[vertCount];
        Array.Fill(firstPatch, -1);
        var hasMultiplePatches = new bool[vertCount];
        var hasNonCreaseFace = new bool[vertCount];

        for (int ti = 0; ti < tris.Count; ti++)
        {
            (int a, int b, int c) = tris[ti];
            int pid = patchIds[ti];
            bool crease = faceIsCrease[ti];
            Visit(a, pid, crease);
            Visit(b, pid, crease);
            Visit(c, pid, crease);
        }

        void Visit(int v, int pid, bool crease)
        {
            if ((uint)v >= (uint)vertCount)
            {
                return;
            }

            if (firstPatch[v] == -1)
            {
                firstPatch[v] = pid;
            }
            else if (firstPatch[v] != pid)
            {
                hasMultiplePatches[v] = true;
            }

            if (!crease)
            {
                hasNonCreaseFace[v] = true;
            }
        }

        var result = new bool[vertCount];
        for (int v = 0; v < vertCount; v++)
        {
            result[v] = hasMultiplePatches[v] && !hasNonCreaseFace[v];
        }

        return result;
    }

    private static (int Lo, int Hi) EdgeKey(int u, int v) => u < v ? (u, v) : (v, u);

    private static bool TryComputeMaxEdgeSq(Mesh mesh, out double maxEdgeSq)
    {
        maxEdgeSq = 0.0;
        int faceCount = mesh.Faces.Count;
        for (int fi = 0; fi < faceCount; fi++)
        {
            MeshFace f = mesh.Faces[fi];
            Point3d pa = mesh.Vertices.Point3dAt(f.A);
            Point3d pb = mesh.Vertices.Point3dAt(f.B);
            Point3d pc = mesh.Vertices.Point3dAt(f.C);
            if (!pa.IsValid || !pb.IsValid || !pc.IsValid)
            {
                return false;
            }

            double d0 = pa.DistanceToSquared(pb);
            double d1 = pb.DistanceToSquared(pc);
            double d2 = pc.DistanceToSquared(pa);
            if (!double.IsFinite(d0) || !double.IsFinite(d1) || !double.IsFinite(d2))
            {
                return false;
            }

            double m = Math.Max(d0, Math.Max(d1, d2));
            if (m > maxEdgeSq)
            {
                maxEdgeSq = m;
            }
        }

        return true;
    }

    private static bool TryRegisterEdgeTri(
        Dictionary<(int Lo, int Hi), (int T0, int T1)> edgeToTris,
        int u,
        int v,
        int triIdx,
        out string? failureDetail)
    {
        failureDetail = null;
        (int Lo, int Hi) key = EdgeKey(u, v);
        if (!edgeToTris.TryGetValue(key, out (int T0, int T1) existing))
        {
            edgeToTris[key] = (triIdx, -1);
            return true;
        }

        if (existing.T0 == triIdx || existing.T1 == triIdx)
        {
            return true;
        }

        if (existing.T1 < 0)
        {
            edgeToTris[key] = (existing.T0, triIdx);
            return true;
        }

        failureDetail = $"Non-manifold edge ({key.Lo}, {key.Hi}) encountered during Manual edge refinement.";
        return false;
    }

    private static bool TryReplaceEdgeTri(
        Dictionary<(int Lo, int Hi), (int T0, int T1)> edgeToTris,
        int u,
        int v,
        int oldTri,
        int newTri,
        out string? failureDetail)
    {
        failureDetail = null;
        (int Lo, int Hi) key = EdgeKey(u, v);
        if (!edgeToTris.TryGetValue(key, out (int T0, int T1) existing))
        {
            failureDetail = $"Missing edge ({key.Lo}, {key.Hi}) while updating triangle {oldTri} -> {newTri}.";
            return false;
        }

        if (existing.T0 == oldTri)
        {
            edgeToTris[key] = (newTri, existing.T1);
            return true;
        }

        if (existing.T1 == oldTri)
        {
            edgeToTris[key] = (existing.T0, newTri);
            return true;
        }

        failureDetail = $"Edge ({key.Lo}, {key.Hi}) did not reference triangle {oldTri}.";
        return false;
    }

    private static bool TryOrientEdgeOnTri(
        in (int A, int B, int C) gTri,
        in (int A, int B, int C) lTri,
        int gLo,
        int gHi,
        out int gA,
        out int gB,
        out int gOpp,
        out int lA,
        out int lB,
        out int lOpp,
        out int lU,
        out int lV)
    {
        if ((gTri.A == gLo && gTri.B == gHi) || (gTri.A == gHi && gTri.B == gLo))
        {
            gA = gTri.A; gB = gTri.B; gOpp = gTri.C;
            lA = lTri.A; lB = lTri.B; lOpp = lTri.C;
        }
        else if ((gTri.B == gLo && gTri.C == gHi) || (gTri.B == gHi && gTri.C == gLo))
        {
            gA = gTri.B; gB = gTri.C; gOpp = gTri.A;
            lA = lTri.B; lB = lTri.C; lOpp = lTri.A;
        }
        else if ((gTri.C == gLo && gTri.A == gHi) || (gTri.C == gHi && gTri.A == gLo))
        {
            gA = gTri.C; gB = gTri.A; gOpp = gTri.B;
            lA = lTri.C; lB = lTri.A; lOpp = lTri.B;
        }
        else
        {
            gA = gB = gOpp = lA = lB = lOpp = lU = lV = -1;
            return false;
        }

        if (gA == gLo)
        {
            lU = lA;
            lV = lB;
        }
        else
        {
            lU = lB;
            lV = lA;
        }

        return true;
    }

    private static void EnqueueIfOverlong(
        PriorityQueue<(int Lo, int Hi), double> heap,
        List<Point3d> verts,
        int u,
        int v,
        double maxEdgeSq)
    {
        (int lo, int hi) = EdgeKey(u, v);
        double lenSq = verts[lo].DistanceToSquared(verts[hi]);
        if (lenSq > maxEdgeSq)
        {
            heap.Enqueue((lo, hi), -lenSq);
        }
    }
}
