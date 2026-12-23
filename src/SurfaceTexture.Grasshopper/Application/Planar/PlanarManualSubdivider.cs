using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Undisplaced planar mesh materialization, manual target-edge subdivision, and crease miter seeding.
/// </summary>
internal static class PlanarManualSubdivider
{
    internal static bool TryBuildUndisplacedMesh(
        IReadOnlyList<(Point3d P0, Point2d SurfaceUv)> vertices,
        IReadOnlyList<(int A, int B, int C)> triangles,
        out Mesh? mesh,
        out Point2d[]? uvArray)
    {
        mesh = null;
        uvArray = null;
        if (vertices.Count < 3 || triangles.Count == 0 || !AreAllVerticesReferenced(vertices.Count, triangles))
            return false;

        Mesh candidate = new Mesh();
        try
        {
            candidate.Vertices.UseDoublePrecisionVertices = true;
            candidate.Vertices.Capacity = vertices.Count;
            candidate.Faces.Capacity = triangles.Count;
            var uvs = new Point2d[vertices.Count];
            for (int i = 0; i < vertices.Count; i++)
            {
                (Point3d p0, Point2d uv) = vertices[i];
                if (!p0.IsValid || !double.IsFinite(p0.X) || !double.IsFinite(p0.Y) || !double.IsFinite(p0.Z) ||
                    !double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                    return false;
                candidate.Vertices.Add(p0.X, p0.Y, p0.Z);
                uvs[i] = uv;
            }

            for (int i = 0; i < triangles.Count; i++)
            {
                (int a, int b, int c) = triangles[i];
                candidate.Faces.AddFace(a, b, c);
            }

            candidate.FaceNormals.ComputeFaceNormals();
            candidate.Normals.ComputeNormals();
            bool manifoldOriented = candidate.IsManifold(true, out bool isOriented, out _) && isOriented;
            if (candidate.Vertices.Count != uvs.Length || candidate.Faces.Count != triangles.Count ||
                !candidate.IsValid || candidate.IsClosed || !manifoldOriented)
                return false;

            uvArray = uvs;
            mesh = candidate;
            candidate = null!;
            return true;
        }
        finally { candidate?.Dispose(); }
    }

    internal static bool AreAllVerticesReferenced(
        int vertexCount,
        IReadOnlyList<(int A, int B, int C)> triangles)
    {
        var used = new bool[vertexCount];
        for (int i = 0; i < triangles.Count; i++)
        {
            (int a, int b, int c) = triangles[i];
            if ((uint)a >= (uint)vertexCount || (uint)b >= (uint)vertexCount || (uint)c >= (uint)vertexCount ||
                a == b || b == c || c == a)
            {
                return false;
            }

            used[a] = true;
            used[b] = true;
            used[c] = true;
        }

        for (int i = 0; i < used.Length; i++)
        {
            if (!used[i])
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// One solve-local <see cref="DemandFieldIndex"/> shared by demand construction, tilted refinement
    /// and published accuracy, matching the zero-height/constant-field short-circuit the audit applies.
    /// </summary>
    internal static bool TrySubdividePlanarToManualEdge(
        in SpatialProjectionPlacement placement,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height,
        double requestedEdge,
        double absoluteTolerance,
        int maxTotalTriangles,
        UntrimmedPlanarSourceDomain[] domains,
        AlignedPlaneMapping[] mappings,
        List<(Point3d P0, Point2d SurfaceUv)>[] vertsByFace,
        List<(int A, int B, int C)>[] trisByFace,
        List<bool>[] preservedByFace,
        List<TiltedTriangleAssessment>?[] tiltedByFace,
        PlanarBrepTopology? topology,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>[]? canonicalSegsByFace,
        double[][]? edgeCumSByEdge,
        out bool hitBudgetOrLimit,
        out int passesExecuted)
    {
        hitBudgetOrLimit = false;
        passesExecuted = 0;
        if (!(requestedEdge > 0.0) || !double.IsFinite(requestedEdge) || maxTotalTriangles < 1)
        {
            return false;
        }

        int faceCount = domains.Length;
        var vertDispsByFace = new List<double>[faceCount];
        for (int fi = 0; fi < faceCount; fi++)
        {
            List<(Point3d P0, Point2d SurfaceUv)> verts = vertsByFace[fi];
            var disps = new List<double>(verts.Count);
            Vector3d unitNormal = domains[fi].UnitNormal;
            for (int vi = 0; vi < verts.Count; vi++)
            {
                if (!PlanarTriangleErrorBounds.TrySampleBlendedAtPoint(placement, unitNormal, field, neutral, height, verts[vi].P0,
                        out _, out double disp))
                {
                    return false;
                }

                disps.Add(disp);
            }

            vertDispsByFace[fi] = disps;
        }

        for (int pass = 0; pass < TiltedPlanarMeshRefiner.MaxTiltedBisectionPasses; pass++)
        {
            double maxAbsCoord = 0.0;
            for (int fi = 0; fi < faceCount; fi++)
            {
                List<(Point3d P0, Point2d SurfaceUv)> verts = vertsByFace[fi];
                for (int vi = 0; vi < verts.Count; vi++)
                {
                    Float32CoincidentEdgeCollapser.UpdateMaxAbsCoord(verts[vi].P0, ref maxAbsCoord);
                }
            }

            double maxCoordF32Ulp = 0.0;
            if (maxAbsCoord > 0.0)
            {
                float maxFloat = (float)maxAbsCoord;
                maxCoordF32Ulp = (double)MathF.BitIncrement(maxFloat) - maxFloat;
            }

            double minEdgeLength = Math.Max(absoluteTolerance, 4.0 * maxCoordF32Ulp);
            double minEdgeSq = minEdgeLength * minEdgeLength;
            double effTargetEdge = Math.Max(minEdgeLength, requestedEdge - (4.0 * maxCoordF32Ulp));
            double effTargetEdgeSq = effTargetEdge * effTargetEdge;

            var yEstByFace = new Point3d[faceCount][];
            for (int fi = 0; fi < faceCount; fi++)
            {
                List<(Point3d P0, Point2d SurfaceUv)> verts = vertsByFace[fi];
                List<double> disps = vertDispsByFace[fi];
                Vector3d n = domains[fi].UnitNormal;
                var arr = new Point3d[verts.Count];
                for (int vi = 0; vi < verts.Count; vi++)
                {
                    arr[vi] = verts[vi].P0 + (disps[vi] * n);
                }

                yEstByFace[fi] = arr;
            }

            if (topology is not null && canonicalSegsByFace is not null)
            {
                ApplyEstimatedCreaseMiterDisplacements(
                    topology, domains, vertsByFace, vertDispsByFace, canonicalSegsByFace, yEstByFace);
            }

            var seedsByFace = new List<((int Lo, int Hi) Edge, double MetricLenSq)>[faceCount];
            var triLongestByFace = new (int Lo, int Hi)[faceCount][];
            int totalTris = 0;
            int facesNeedingSplit = 0;
            bool anyBlockedByMinEdge = false;

            for (int fi = 0; fi < faceCount; fi++)
            {
                List<(Point3d P0, Point2d SurfaceUv)> verts = vertsByFace[fi];
                List<(int A, int B, int C)> tris = trisByFace[fi];
                Point3d[] yEst = yEstByFace[fi];
                totalTris += tris.Count;

                var triLongest = new (int Lo, int Hi)[tris.Count];
                var seenSeed = new HashSet<(int Lo, int Hi)>();
                var faceSeeds = new List<((int Lo, int Hi) Edge, double MetricLenSq)>();

                void ConsiderEdge(int u, int v)
                {
                    (int Lo, int Hi) key = CanonicalBoundaryEdgeSeg.CanonicalEdge(u, v);
                    double p0Sq = (verts[u].P0 - verts[v].P0).SquareLength;
                    double dispSq = (yEst[u] - yEst[v]).SquareLength;
                    double maxSq = Math.Max(p0Sq, dispSq);
                    if (maxSq > effTargetEdgeSq)
                    {
                        if (p0Sq > minEdgeSq)
                        {
                            if (seenSeed.Add(key))
                            {
                                faceSeeds.Add((key, maxSq));
                            }
                        }
                        else
                        {
                            anyBlockedByMinEdge = true;
                        }
                    }
                }

                for (int ti = 0; ti < tris.Count; ti++)
                {
                    (int a, int b, int c) = tris[ti];
                    triLongest[ti] = ConformalPlanarEdgeBisector.FindCanonicalLongestEdge(verts, tris[ti]).Edge;
                    ConsiderEdge(a, b);
                    ConsiderEdge(b, c);
                    ConsiderEdge(c, a);
                }

                triLongestByFace[fi] = triLongest;
                seedsByFace[fi] = faceSeeds;
                if (faceSeeds.Count > 0)
                {
                    facesNeedingSplit++;
                }
            }

            if (facesNeedingSplit == 0)
            {
                if (anyBlockedByMinEdge)
                {
                    hitBudgetOrLimit = true;
                }

                break;
            }

            if (totalTris >= maxTotalTriangles)
            {
                hitBudgetOrLimit = true;
                break;
            }

            bool anySplitThisPass = false;
            int remainingFaces = facesNeedingSplit;
            for (int fi = 0; fi < faceCount; fi++)
            {
                List<((int Lo, int Hi) Edge, double MetricLenSq)> faceSeeds = seedsByFace[fi];
                if (faceSeeds.Count == 0)
                {
                    continue;
                }

                int remainingGlobal = maxTotalTriangles - totalTris;
                if (remainingGlobal <= 0)
                {
                    hitBudgetOrLimit = true;
                    break;
                }

                int share = Math.Max(1, remainingGlobal / remainingFaces);
                int faceBudget = trisByFace[fi].Count + share;

                faceSeeds.Sort(static (x, y) => y.MetricLenSq.CompareTo(x.MetricLenSq));
                int capSeedCount = faceSeeds.Count;
                if (capSeedCount > share)
                {
                    capSeedCount = share;
                }

                var seedEdgeList = new List<(int Lo, int Hi)>(capSeedCount);
                for (int i = 0; i < capSeedCount; i++)
                {
                    seedEdgeList.Add(faceSeeds[i].Edge);
                }

                int trisBefore = trisByFace[fi].Count;
                if (!ConformalPlanarEdgeBisector.TrySplitSelectedEdgesConformal(
                        domains[fi], vertsByFace[fi], trisByFace[fi], triLongestByFace[fi], seedEdgeList,
                        faceBudget, preservedByFace[fi], tiltedByFace[fi],
                        canonicalSegsByFace?[fi], mappings[fi], topology?.Edges, edgeCumSByEdge,
                        out _, out bool stoppedByBudget))
                {
                    return false;
                }

                int trisAdded = trisByFace[fi].Count - trisBefore;
                totalTris += trisAdded;
                remainingFaces--;

                if (trisAdded > 0)
                {
                    anySplitThisPass = true;
                }

                if (stoppedByBudget)
                {
                    hitBudgetOrLimit = true;
                }
            }

            if (!anySplitThisPass)
            {
                hitBudgetOrLimit = true;
                break;
            }

            if (topology is not null && canonicalSegsByFace is not null &&
                !PlanarCreaseStationSynchronizer.TrySynchronizeSharedEdgeStationsCore(
                    topology, mappings, vertsByFace, trisByFace, canonicalSegsByFace,
                    preservedByFace, tiltedByFace))
            {
                return false;
            }

            for (int fi = 0; fi < faceCount; fi++)
            {
                List<(Point3d P0, Point2d SurfaceUv)> verts = vertsByFace[fi];
                List<double> disps = vertDispsByFace[fi];
                Vector3d n = domains[fi].UnitNormal;
                for (int vi = disps.Count; vi < verts.Count; vi++)
                {
                    if (!PlanarTriangleErrorBounds.TrySampleBlendedAtPoint(placement, n, field, neutral, height, verts[vi].P0,
                            out _, out double disp))
                    {
                        return false;
                    }

                    disps.Add(disp);
                }
            }

            passesExecuted++;
        }

        return true;
    }

    private static void ApplyEstimatedCreaseMiterDisplacements(
        PlanarBrepTopology topology,
        UntrimmedPlanarSourceDomain[] domains,
        List<(Point3d P0, Point2d SurfaceUv)>[] vertsByFace,
        List<double>[] vertDispsByFace,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>[] canonicalSegsByFace,
        Point3d[][] yEstByFace)
    {
        var sharedBuckets = new Dictionary<(float X, float Y, float Z), List<(int FaceIdx, int VertIdx)>>();
        for (int fi = 0; fi < domains.Length; fi++)
        {
            var seenOnFace = new HashSet<int>();
            List<(Point3d P0, Point2d SurfaceUv)> verts = vertsByFace[fi];
            foreach (KeyValuePair<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> kvp in canonicalSegsByFace[fi])
            {
                if (topology.Edges[kvp.Value.EdgeIndex].AdjacentFaceIndices.Length < 2)
                {
                    continue;
                }

                AddBucketVertex(kvp.Key.Lo);
                AddBucketVertex(kvp.Key.Hi);
            }

            void AddBucketVertex(int vi)
            {
                if (!seenOnFace.Add(vi))
                {
                    return;
                }

                Point3d p = verts[vi].P0;
                var key = ((float)p.X, (float)p.Y, (float)p.Z);
                if (!sharedBuckets.TryGetValue(key, out List<(int FaceIdx, int VertIdx)>? list))
                {
                    list = new List<(int FaceIdx, int VertIdx)>(3);
                    sharedBuckets[key] = list;
                }

                list.Add((fi, vi));
            }
        }

        var clusterNormals = new List<Vector3d>(4);
        var clusterSumH = new List<double>(4);
        var clusterCounts = new List<int>(4);

        foreach (List<(int FaceIdx, int VertIdx)> bucket in sharedBuckets.Values)
        {
            if (bucket.Count < 2)
            {
                continue;
            }

            clusterNormals.Clear();
            clusterSumH.Clear();
            clusterCounts.Clear();

            for (int i = 0; i < bucket.Count; i++)
            {
                (int fi, int vi) = bucket[i];
                Vector3d n = domains[fi].UnitNormal;
                double h = vertDispsByFace[fi][vi];
                int matched = -1;
                for (int c = 0; c < clusterNormals.Count; c++)
                {
                    if (Vector3d.Multiply(clusterNormals[c], n) >= 0.999)
                    {
                        matched = c;
                        break;
                    }
                }

                if (matched >= 0)
                {
                    clusterSumH[matched] += h;
                    clusterCounts[matched]++;
                }
                else
                {
                    clusterNormals.Add(n);
                    clusterSumH.Add(h);
                    clusterCounts.Add(1);
                }
            }

            if (clusterNormals.Count < 2)
            {
                continue;
            }

            var heights = new double[clusterNormals.Count];
            double maxAbsHeight = 0.0;
            for (int c = 0; c < clusterNormals.Count; c++)
            {
                double hc = clusterSumH[c] / clusterCounts[c];
                heights[c] = hc;
                maxAbsHeight = Math.Max(maxAbsHeight, Math.Abs(hc));
            }

            if (!MiterDisplacementSolver.TrySolveMiterPlanes(clusterNormals, heights, maxAbsHeight, out Vector3d miter))
            {
                miter = Vector3d.Zero;
                for (int c = 0; c < clusterNormals.Count; c++)
                {
                    miter += clusterNormals[c] * heights[c];
                }

                miter /= clusterNormals.Count;
            }

            if (double.IsFinite(miter.X) && double.IsFinite(miter.Y) && double.IsFinite(miter.Z))
            {
                for (int i = 0; i < bucket.Count; i++)
                {
                    (int fi, int vi) = bucket[i];
                    yEstByFace[fi][vi] = vertsByFace[fi][vi].P0 + miter;
                }
            }
        }
    }

}
