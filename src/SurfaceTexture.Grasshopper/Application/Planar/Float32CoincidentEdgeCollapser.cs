using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Collapses edges and opposite-vertex pairs whose 3D endpoints become coincident under Float32
/// Rhino <see cref="Mesh"/> round-trip while preserving planar boundaries and canonical seam stations.
/// </summary>
internal static class Float32CoincidentEdgeCollapser
{
    internal static void CollapseFloat32CoincidentEdges(
        List<(Point3d P0, Point2d SurfaceUv)> vertices,
        List<(int A, int B, int C)> triangles,
        in UntrimmedPlanarSourceDomain domain,
        double sMin,
        double sMax,
        double tMin,
        double tMax,
        double snapEpsS,
        double snapEpsT,
        byte[]? customBoundaryMasks = null,
        HashSet<(int Lo, int Hi)>? trimmedBoundaryEdges = null,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>? canonicalSegments = null,
        List<bool>? preservedFlags = null)
    {
        double maxAbsCoord = 0.0;
        for (int i = 0; i < triangles.Count; i++)
        {
            (int a, int b, int c) = triangles[i];
            UpdateMaxAbsCoord(vertices[a].P0, ref maxAbsCoord);
            UpdateMaxAbsCoord(vertices[b].P0, ref maxAbsCoord);
            UpdateMaxAbsCoord(vertices[c].P0, ref maxAbsCoord);
        }

        double maxCoordF32Ulp = 0.0;
        if (maxAbsCoord > 0.0)
        {
            float maxFloat = (float)maxAbsCoord;
            maxCoordF32Ulp = (double)MathF.BitIncrement(maxFloat) - maxFloat;
        }

        double spanU = (domain.DomainU.Length * domain.Du).Length;
        double spanV = (domain.DomainV.Length * domain.Dv).Length;
        double minWorldSpan = Math.Min(spanU, spanV);
        double coordTol = Math.Min(maxCoordF32Ulp, 1e-6 * minWorldSpan);

        bool hasAnyCoincidentEdge = false;
        for (int i = 0; i < triangles.Count && !hasAnyCoincidentEdge; i++)
        {
            (int a, int b, int c) = triangles[i];
            hasAnyCoincidentEdge =
                AreFloat32Coincident(vertices[a].P0, vertices[b].P0, coordTol, out _) ||
                AreFloat32Coincident(vertices[b].P0, vertices[c].P0, coordTol, out _) ||
                AreFloat32Coincident(vertices[c].P0, vertices[a].P0, coordTol, out _);
        }

        bool hasFloat32BucketCollision = false;
        if (!hasAnyCoincidentEdge)
        {
            var visited = new bool[vertices.Count];
            var seenFloat32 = new HashSet<(float X, float Y, float Z)>(vertices.Count);

            bool HasBucketCollision(int vi)
            {
                if (visited[vi])
                {
                    return false;
                }

                visited[vi] = true;
                Point3d p = vertices[vi].P0;
                return !seenFloat32.Add(((float)p.X, (float)p.Y, (float)p.Z));
            }

            for (int i = 0; i < triangles.Count; i++)
            {
                (int a, int b, int c) = triangles[i];
                if (HasBucketCollision(a) || HasBucketCollision(b) || HasBucketCollision(c))
                {
                    hasFloat32BucketCollision = true;
                    break;
                }
            }
        }

        if (!hasAnyCoincidentEdge && !hasFloat32BucketCollision)
        {
            return;
        }

        int vertexCount = vertices.Count;
        byte[] boundaryMasks;
        if (customBoundaryMasks is not null)
        {
            boundaryMasks = customBoundaryMasks;
        }
        else
        {
            boundaryMasks = new byte[vertexCount];
            for (int i = 0; i < vertexCount; i++)
            {
                Point2d uv = vertices[i].SurfaceUv;
                byte mask = 0;
                if (Math.Abs(uv.X - sMin) <= snapEpsS) mask |= 1;
                if (Math.Abs(uv.X - sMax) <= snapEpsS) mask |= 2;
                if (Math.Abs(uv.Y - tMin) <= snapEpsT) mask |= 4;
                if (Math.Abs(uv.Y - tMax) <= snapEpsT) mask |= 8;
                boundaryMasks[i] = mask;
            }
        }

        var active = new bool[triangles.Count];
        Array.Fill(active, true);
        int activeCount = triangles.Count;

        var vertexTris = new List<int>[vertexCount];
        for (int i = 0; i < vertexCount; i++)
        {
            vertexTris[i] = new List<int>();
        }

        for (int ti = 0; ti < triangles.Count; ti++)
        {
            (int a, int b, int c) = triangles[ti];
            vertexTris[a].Add(ti);
            vertexTris[b].Add(ti);
            vertexTris[c].Add(ti);
        }

        var queue = new PriorityQueue<(int Lo, int Hi), double>();
        var queuedAtEpoch = new Dictionary<(int Lo, int Hi), int>();
        int[] vertexEpoch = new int[vertexCount];

        void EnqueueEdgeIfCoincident(int u, int v)
        {
            if (u == v)
            {
                return;
            }

            if (!AreFloat32Coincident(vertices[u].P0, vertices[v].P0, coordTol, out double distSq))
            {
                return;
            }

            int lo = u < v ? u : v;
            int hi = u < v ? v : u;
            int edgeEpoch = unchecked(vertexEpoch[lo] + vertexEpoch[hi]);
            if (queuedAtEpoch.TryGetValue((lo, hi), out int lastEpoch) && lastEpoch == edgeEpoch)
            {
                return;
            }

            queuedAtEpoch[(lo, hi)] = edgeEpoch;
            queue.Enqueue((lo, hi), distSq);
        }

        for (int ti = 0; ti < triangles.Count; ti++)
        {
            (int a, int b, int c) = triangles[ti];
            EnqueueEdgeIfCoincident(a, b);
            EnqueueEdgeIfCoincident(b, c);
            EnqueueEdgeIfCoincident(c, a);
        }

        var sharedTris = new List<int>(4);
        var sharedOpposites = new List<int>(4);
        var survivingDropTris = new List<int>(8);
        var keepNeighbors = new HashSet<int>();
        var dropNeighbors = new HashSet<int>();
        var affectedVertices = new HashSet<int>();
        var edgeOppCounts = new Dictionary<int, int>();

        while (true)
        {
            while (queue.TryDequeue(out (int Lo, int Hi) item, out double _))
            {
                int u = item.Lo;
                int v = item.Hi;
                if (vertexTris[u].Count == 0 || vertexTris[v].Count == 0)
                {
                    continue;
                }

                byte maskU = boundaryMasks[u];
                byte maskV = boundaryMasks[v];
                bool allowBoundaryEdge = trimmedBoundaryEdges is null ||
                    trimmedBoundaryEdges.Contains((Math.Min(u, v), Math.Max(u, v)));
                bool canKeepU = CanDropIntoKeep(maskU, maskV) && (maskV == 0 || allowBoundaryEdge);
                bool canKeepV = CanDropIntoKeep(maskV, maskU) && (maskU == 0 || allowBoundaryEdge);
                if (!canKeepU && !canKeepV)
                {
                    continue;
                }

                (int firstKeep, int firstDrop, int secondKeep, int secondDrop, bool hasSecond) =
                    (canKeepU, canKeepV) switch
                    {
                        (true, true) => (u, v, v, u, true),
                        (true, false) => (u, v, -1, -1, false),
                        _ => (v, u, -1, -1, false),
                    };

                int collapsedKeep = firstKeep;
                int collapsedDrop = firstDrop;
                bool collapsed = PlanarEdgeCollapsePrimitives.TryCollapseOrientedHalfEdge(
                    firstKeep, firstDrop, domain.UnitNormal,
                    vertices, triangles, active, ref activeCount, vertexTris,
                    sharedTris, sharedOpposites, survivingDropTris,
                    keepNeighbors, dropNeighbors, edgeOppCounts, affectedVertices);

                if (!collapsed && hasSecond)
                {
                    collapsedKeep = secondKeep;
                    collapsedDrop = secondDrop;
                    collapsed = PlanarEdgeCollapsePrimitives.TryCollapseOrientedHalfEdge(
                        secondKeep, secondDrop, domain.UnitNormal,
                        vertices, triangles, active, ref activeCount, vertexTris,
                        sharedTris, sharedOpposites, survivingDropTris,
                        keepNeighbors, dropNeighbors, edgeOppCounts, affectedVertices);
                }

                if (!collapsed)
                {
                    continue;
                }

                if (trimmedBoundaryEdges is not null && boundaryMasks[collapsedDrop] != 0)
                {
                    (int Lo, int Hi) collapsedEdgeKey = CanonicalBoundaryEdgeSeg.CanonicalEdge(collapsedKeep, collapsedDrop);
                    trimmedBoundaryEdges.Remove(collapsedEdgeKey);
                    CanonicalBoundaryEdgeSeg collapsedSeg = default;
                    bool hadCollapsedCanonical = canonicalSegments is not null &&
                        canonicalSegments.Remove(collapsedEdgeKey, out collapsedSeg);
                    foreach (int neighbor in dropNeighbors)
                    {
                        if (neighbor == collapsedKeep)
                        {
                            continue;
                        }

                        (int Lo, int Hi) dropNbKey = CanonicalBoundaryEdgeSeg.CanonicalEdge(collapsedDrop, neighbor);
                        if (trimmedBoundaryEdges.Remove(dropNbKey))
                        {
                            trimmedBoundaryEdges.Add(CanonicalBoundaryEdgeSeg.CanonicalEdge(collapsedKeep, neighbor));
                        }

                        if (canonicalSegments is not null &&
                            canonicalSegments.Remove(dropNbKey, out CanonicalBoundaryEdgeSeg nbSeg) &&
                            hadCollapsedCanonical &&
                            collapsedSeg.EdgeIndex == nbSeg.EdgeIndex)
                        {
                            double sKeep = collapsedSeg.GetSFor(collapsedEdgeKey.Lo, collapsedKeep);
                            double sNeighbor = nbSeg.GetSFor(dropNbKey.Lo, neighbor);
                            canonicalSegments[CanonicalBoundaryEdgeSeg.CanonicalEdge(collapsedKeep, neighbor)] =
                                CanonicalBoundaryEdgeSeg.Create(nbSeg.EdgeIndex, collapsedKeep, sKeep, neighbor, sNeighbor);
                        }
                    }
                }

                BumpEpochsAndEnqueueAffected(
                    affectedVertices, vertexEpoch, vertexTris, triangles, EnqueueEdgeIfCoincident,
                    active, preservedFlags);
            }

            if (!TryCollapseOppositeEdgeFloat32Pairs(
                    vertices, boundaryMasks, domain.UnitNormal, coordTol,
                    triangles, active, ref activeCount, vertexTris,
                    survivingDropTris, keepNeighbors, dropNeighbors, edgeOppCounts, affectedVertices,
                    vertexEpoch, EnqueueEdgeIfCoincident,
                    disallowBoundaryDrops: trimmedBoundaryEdges is not null,
                    preservedFlags))
            {
                break;
            }
        }

        int write = 0;
        for (int i = 0; i < triangles.Count; i++)
        {
            if (active[i])
            {
                triangles[write] = triangles[i];
                if (preservedFlags is not null)
                {
                    preservedFlags[write] = preservedFlags[i];
                }

                write++;
            }
        }

        if (write < triangles.Count)
        {
            triangles.RemoveRange(write, triangles.Count - write);
            if (preservedFlags is not null && write < preservedFlags.Count)
            {
                preservedFlags.RemoveRange(write, preservedFlags.Count - write);
            }
        }
    }

    internal static void UpdateMaxAbsCoord(Point3d p, ref double maxAbsCoord)
    {
        double mx = Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));
        if (mx > maxAbsCoord)
        {
            maxAbsCoord = mx;
        }
    }

    private static void BumpEpochsAndEnqueueAffected(
        HashSet<int> affectedVertices,
        int[] vertexEpoch,
        List<int>[] vertexTris,
        List<(int A, int B, int C)> triangles,
        Action<int, int> enqueueEdgeIfCoincident,
        bool[]? active = null,
        List<bool>? preservedFlags = null)
    {
        foreach (int affected in affectedVertices)
        {
            vertexEpoch[affected]++;
        }

        foreach (int affected in affectedVertices)
        {
            List<int> incident = vertexTris[affected];
            for (int k = 0; k < incident.Count; k++)
            {
                int ti = incident[k];
                if (preservedFlags is not null && active is not null && active[ti] && ti < preservedFlags.Count)
                {
                    preservedFlags[ti] = false;
                }

                (int a, int b, int c) = triangles[ti];
                enqueueEdgeIfCoincident(a, b);
                enqueueEdgeIfCoincident(b, c);
                enqueueEdgeIfCoincident(c, a);
            }
        }
    }

    private static bool TryCollapseOppositeEdgeFloat32Pairs(
        List<(Point3d P0, Point2d SurfaceUv)> vertices,
        byte[] boundaryMasks,
        Vector3d unitNormal,
        double coordTol,
        List<(int A, int B, int C)> triangles,
        bool[] active,
        ref int activeCount,
        List<int>[] vertexTris,
        List<int> survivingDropTris,
        HashSet<int> keepNeighbors,
        HashSet<int> dropNeighbors,
        Dictionary<int, int> edgeOppCounts,
        HashSet<int> affectedVertices,
        int[] vertexEpoch,
        Action<int, int> enqueueEdgeIfCoincident,
        bool disallowBoundaryDrops,
        List<bool>? preservedFlags = null)
    {
        var buckets = new Dictionary<(float X, float Y, float Z), List<int>>();
        for (int vi = 0; vi < vertices.Count; vi++)
        {
            if (vertexTris[vi].Count == 0)
            {
                continue;
            }

            Point3d p = vertices[vi].P0;
            var key = ((float)p.X, (float)p.Y, (float)p.Z);
            if (!buckets.TryGetValue(key, out List<int>? list))
            {
                list = new List<int>(2);
                buckets[key] = list;
            }

            list.Add(vi);
        }

        bool anyCollapsed = false;
        foreach (List<int> bucket in buckets.Values)
        {
            if (bucket.Count < 2)
            {
                continue;
            }

            for (int i = 0; i < bucket.Count; i++)
            {
                int u = bucket[i];
                if (vertexTris[u].Count == 0) continue;

                for (int j = i + 1; j < bucket.Count; j++)
                {
                    int v = bucket[j];
                    if (vertexTris[v].Count == 0) continue;
                    if (!AreFloat32Coincident(vertices[u].P0, vertices[v].P0, coordTol, out _)) continue;

                    byte maskU = boundaryMasks[u];
                    byte maskV = boundaryMasks[v];
                    bool canKeepU = CanDropIntoKeep(maskU, maskV) && (!disallowBoundaryDrops || maskV == 0);
                    bool canKeepV = CanDropIntoKeep(maskV, maskU) && (!disallowBoundaryDrops || maskU == 0);
                    if (!canKeepU && !canKeepV) continue;

                    bool collapsed = (canKeepU && PlanarEdgeCollapsePrimitives.TryFlipAndCollapseOppositePair(
                        u, v, unitNormal, vertices, triangles, active, ref activeCount,
                        vertexTris, survivingDropTris, keepNeighbors, dropNeighbors,
                        edgeOppCounts, affectedVertices)) ||
                        (canKeepV && PlanarEdgeCollapsePrimitives.TryFlipAndCollapseOppositePair(
                        v, u, unitNormal, vertices, triangles, active, ref activeCount,
                        vertexTris, survivingDropTris, keepNeighbors, dropNeighbors,
                        edgeOppCounts, affectedVertices));

                    if (collapsed)
                    {
                        anyCollapsed = true;
                        BumpEpochsAndEnqueueAffected(
                            affectedVertices, vertexEpoch, vertexTris, triangles, enqueueEdgeIfCoincident,
                            active, preservedFlags);
                        break;
                    }
                }
            }
        }

        return anyCollapsed;
    }

    private static bool AreFloat32Coincident(Point3d a, Point3d b, double coordTol, out double distSq)
    {
        double dx = a.X - b.X;
        double dy = a.Y - b.Y;
        double dz = a.Z - b.Z;
        distSq = (dx * dx) + (dy * dy) + (dz * dz);

        if ((float)a.X == (float)b.X &&
            (float)a.Y == (float)b.Y &&
            (float)a.Z == (float)b.Z)
        {
            return true;
        }

        return Math.Abs(dx) <= coordTol &&
               Math.Abs(dy) <= coordTol &&
               Math.Abs(dz) <= coordTol;
    }

    private static bool CanDropIntoKeep(byte keepMask, byte dropMask) =>
        // Never move corner vertices (popcount >= 2); non-corner boundary vertices may only slide along a shared edge.
        (dropMask & (dropMask - 1)) == 0 &&
        (keepMask & dropMask) == dropMask;
}
