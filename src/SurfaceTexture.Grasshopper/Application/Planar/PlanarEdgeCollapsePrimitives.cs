using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Topology-preserving oriented half-edge and opposite-edge-pair collapse primitives for planar 2D/3D meshes.
/// </summary>
internal static class PlanarEdgeCollapsePrimitives
{
    internal static bool TryFlipAndCollapseOppositePair(
        int keep,
        int drop,
        Vector3d unitNormal,
        List<(Point3d P0, Point2d SurfaceUv)> vertices,
        List<(int A, int B, int C)> triangles,
        bool[] active,
        ref int activeCount,
        List<int>[] vertexTris,
        List<int> survivingDropTris,
        HashSet<int> keepNeighbors,
        HashSet<int> dropNeighbors,
        Dictionary<int, int> edgeOppCounts,
        HashSet<int> affectedVertices)
    {
        List<int> keepIncident = vertexTris[keep];
        List<int> dropIncident = vertexTris[drop];
        if (keepIncident.Count < 2 || dropIncident.Count < 2 || activeCount <= 2)
        {
            return false;
        }

        // Find a shared interior edge (edgeA, edgeB) separating keep and drop.
        int triKeep = -1;
        int triDrop = -1;
        int edgeA = -1;
        int edgeB = -1;

        for (int ki = 0; ki < keepIncident.Count && triKeep < 0; ki++)
        {
            int tk = keepIncident[ki];
            if (!active[tk]) continue;
            (int ka, int kb, int kc) = triangles[tk];
            (int o1, int o2) = ka == keep ? (kb, kc) : kb == keep ? (kc, ka) : (ka, kb);
            if (o1 == drop || o2 == drop) return false;

            for (int di = 0; di < dropIncident.Count; di++)
            {
                int td = dropIncident[di];
                if (!active[td]) continue;
                (int da, int db, int dc) = triangles[td];
                if ((da == o2 && db == o1 && dc == drop) ||
                    (db == o2 && dc == o1 && da == drop) ||
                    (dc == o2 && da == o1 && db == drop))
                {
                    triKeep = tk;
                    triDrop = td;
                    edgeA = o1;
                    edgeB = o2;
                    break;
                }
            }
        }

        if (triKeep < 0 || triDrop < 0)
        {
            return false;
        }

        // Link condition: common neighbors of keep and drop must be strictly {edgeA, edgeB}.
        keepNeighbors.Clear();
        for (int i = 0; i < keepIncident.Count; i++)
        {
            int tk = keepIncident[i];
            if (!active[tk]) continue;
            (int a, int b, int c) = triangles[tk];
            if (a != keep) keepNeighbors.Add(a);
            if (b != keep) keepNeighbors.Add(b);
            if (c != keep) keepNeighbors.Add(c);
        }

        dropNeighbors.Clear();
        for (int i = 0; i < dropIncident.Count; i++)
        {
            int td = dropIncident[i];
            if (!active[td]) continue;
            (int a, int b, int c) = triangles[td];
            if (a != drop) dropNeighbors.Add(a);
            if (b != drop) dropNeighbors.Add(b);
            if (c != drop) dropNeighbors.Add(c);
        }

        int commonCount = 0;
        foreach (int w in dropNeighbors)
        {
            if (w == keep || !keepNeighbors.Contains(w)) continue;
            if (w != edgeA && w != edgeB) return false;
            commonCount++;
        }

        if (commonCount != 2)
        {
            return false;
        }

        if (IsTopologicalBoundaryVertex(keep, vertexTris, triangles, active, edgeOppCounts) &&
            IsTopologicalBoundaryVertex(drop, vertexTris, triangles, active, edgeOppCounts))
        {
            return false;
        }

        survivingDropTris.Clear();
        Point3d pKeep = vertices[keep].P0;
        for (int i = 0; i < dropIncident.Count; i++)
        {
            int td = dropIncident[i];
            if (!active[td] || td == triDrop) continue;
            survivingDropTris.Add(td);

            (int a, int b, int c) = triangles[td];
            int na = a == drop ? keep : a;
            int nb = b == drop ? keep : b;
            int nc = c == drop ? keep : c;
            if (na == nb || nb == nc || na == nc) return false;

            Point3d pa = na == keep ? pKeep : vertices[na].P0;
            Point3d pb = nb == keep ? pKeep : vertices[nb].P0;
            Point3d pc = nc == keep ? pKeep : vertices[nc].P0;
            double orientedTwiceArea = Vector3d.CrossProduct(pb - pa, pc - pa) * unitNormal;
            if (!double.IsFinite(orientedTwiceArea) || orientedTwiceArea <= 1e-18)
            {
                return false;
            }

            for (int k = 0; k < keepIncident.Count; k++)
            {
                int tk = keepIncident[k];
                if (!active[tk] || tk == triKeep) continue;
                if (HasSameUnorderedVertices(triangles[tk], na, nb, nc)) return false;
            }
        }

        // Commit simultaneous edge flip (edgeA,edgeB)->(keep,drop) + collapse drop->keep.
        affectedVertices.Clear();
        affectedVertices.Add(keep);
        affectedVertices.Add(edgeA);
        affectedVertices.Add(edgeB);
        for (int i = 0; i < survivingDropTris.Count; i++)
        {
            (int a, int b, int c) = triangles[survivingDropTris[i]];
            if (a != drop) affectedVertices.Add(a);
            if (b != drop) affectedVertices.Add(b);
            if (c != drop) affectedVertices.Add(c);
        }

        foreach (int del in new[] { triKeep, triDrop })
        {
            (int da, int db, int dc) = triangles[del];
            active[del] = false;
            activeCount--;
            vertexTris[da].Remove(del);
            vertexTris[db].Remove(del);
            vertexTris[dc].Remove(del);
        }

        for (int i = 0; i < survivingDropTris.Count; i++)
        {
            int td = survivingDropTris[i];
            (int a, int b, int c) = triangles[td];
            triangles[td] = (
                a == drop ? keep : a,
                b == drop ? keep : b,
                c == drop ? keep : c);
            vertexTris[keep].Add(td);
        }

        vertexTris[drop].Clear();
        return true;
    }

    internal static bool TryCollapseOrientedHalfEdge(
        int keep,
        int drop,
        Vector3d unitNormal,
        List<(Point3d P0, Point2d SurfaceUv)> vertices,
        List<(int A, int B, int C)> triangles,
        bool[] active,
        ref int activeCount,
        List<int>[] vertexTris,
        List<int> sharedTris,
        List<int> sharedOpposites,
        List<int> survivingDropTris,
        HashSet<int> keepNeighbors,
        HashSet<int> dropNeighbors,
        Dictionary<int, int> edgeOppCounts,
        HashSet<int> affectedVertices)
    {
        sharedTris.Clear();
        sharedOpposites.Clear();
        survivingDropTris.Clear();

        List<int> dropIncident = vertexTris[drop];
        for (int i = 0; i < dropIncident.Count; i++)
        {
            int ti = dropIncident[i];
            if (!active[ti])
            {
                continue;
            }

            (int a, int b, int c) = triangles[ti];
            if (a == keep || b == keep || c == keep)
            {
                sharedTris.Add(ti);
                int opp = a != keep && a != drop ? a :
                          b != keep && b != drop ? b : c;
                sharedOpposites.Add(opp);
            }
            else
            {
                survivingDropTris.Add(ti);
            }
        }

        if (sharedTris.Count is < 1 or > 2 || activeCount <= sharedTris.Count)
        {
            return false;
        }

        if (sharedTris.Count == 2 && sharedOpposites[0] == sharedOpposites[1])
        {
            return false;
        }

        // Link condition: every common neighbor of keep and drop must be an opposite vertex of sharedTris.
        keepNeighbors.Clear();
        List<int> keepIncident = vertexTris[keep];
        for (int i = 0; i < keepIncident.Count; i++)
        {
            int ti = keepIncident[i];
            if (!active[ti])
            {
                continue;
            }

            (int a, int b, int c) = triangles[ti];
            if (a != keep) keepNeighbors.Add(a);
            if (b != keep) keepNeighbors.Add(b);
            if (c != keep) keepNeighbors.Add(c);
        }

        dropNeighbors.Clear();
        for (int i = 0; i < dropIncident.Count; i++)
        {
            int ti = dropIncident[i];
            if (!active[ti])
            {
                continue;
            }

            (int a, int b, int c) = triangles[ti];
            if (a != drop) dropNeighbors.Add(a);
            if (b != drop) dropNeighbors.Add(b);
            if (c != drop) dropNeighbors.Add(c);
        }

        int commonNeighbors = 0;
        foreach (int w in dropNeighbors)
        {
            if (w == keep || !keepNeighbors.Contains(w))
            {
                continue;
            }

            if (!sharedOpposites.Contains(w))
            {
                return false;
            }

            commonNeighbors++;
        }

        if (commonNeighbors != sharedTris.Count)
        {
            return false;
        }

        // Never pinch two topological mesh boundary vertices across an interior edge.
        if (sharedTris.Count == 2 &&
            IsTopologicalBoundaryVertex(keep, vertexTris, triangles, active, edgeOppCounts) &&
            IsTopologicalBoundaryVertex(drop, vertexTris, triangles, active, edgeOppCounts))
        {
            return false;
        }

        // Orientation + non-duplicate guard for all surviving faces incident to drop.
        Point3d pKeep = vertices[keep].P0;
        for (int i = 0; i < survivingDropTris.Count; i++)
        {
            (int a, int b, int c) = triangles[survivingDropTris[i]];
            int na = a == drop ? keep : a;
            int nb = b == drop ? keep : b;
            int nc = c == drop ? keep : c;
            if (na == nb || nb == nc || na == nc)
            {
                return false;
            }

            Point3d pa = na == keep ? pKeep : vertices[na].P0;
            Point3d pb = nb == keep ? pKeep : vertices[nb].P0;
            Point3d pc = nc == keep ? pKeep : vertices[nc].P0;
            double orientedTwiceArea = Vector3d.CrossProduct(pb - pa, pc - pa) * unitNormal;
            if (!double.IsFinite(orientedTwiceArea) || orientedTwiceArea <= 1e-18)
            {
                return false;
            }

            for (int k = 0; k < keepIncident.Count; k++)
            {
                int tk = keepIncident[k];
                if (!active[tk] || sharedTris.Contains(tk))
                {
                    continue;
                }

                if (HasSameUnorderedVertices(triangles[tk], na, nb, nc))
                {
                    return false;
                }
            }
        }

        // Commit collapse: record affected 1-ring before mutating adjacency lists.
        affectedVertices.Clear();
        affectedVertices.Add(keep);
        for (int i = 0; i < sharedOpposites.Count; i++)
        {
            affectedVertices.Add(sharedOpposites[i]);
        }

        for (int i = 0; i < survivingDropTris.Count; i++)
        {
            (int a, int b, int c) = triangles[survivingDropTris[i]];
            if (a != drop) affectedVertices.Add(a);
            if (b != drop) affectedVertices.Add(b);
            if (c != drop) affectedVertices.Add(c);
        }

        for (int i = 0; i < sharedTris.Count; i++)
        {
            int si = sharedTris[i];
            (int a, int b, int c) = triangles[si];
            active[si] = false;
            activeCount--;
            vertexTris[a].Remove(si);
            vertexTris[b].Remove(si);
            vertexTris[c].Remove(si);
        }

        for (int i = 0; i < survivingDropTris.Count; i++)
        {
            int ti = survivingDropTris[i];
            (int a, int b, int c) = triangles[ti];
            triangles[ti] = (
                a == drop ? keep : a,
                b == drop ? keep : b,
                c == drop ? keep : c);
            vertexTris[keep].Add(ti);
        }

        vertexTris[drop].Clear();
        return true;
    }

    private static bool IsTopologicalBoundaryVertex(
        int vertex,
        List<int>[] vertexTris,
        List<(int A, int B, int C)> triangles,
        bool[] active,
        Dictionary<int, int> neighborCounts)
    {
        neighborCounts.Clear();
        List<int> incident = vertexTris[vertex];
        for (int i = 0; i < incident.Count; i++)
        {
            int ti = incident[i];
            if (!active[ti])
            {
                continue;
            }

            (int a, int b, int c) = triangles[ti];
            if (a != vertex) neighborCounts[a] = neighborCounts.GetValueOrDefault(a) + 1;
            if (b != vertex) neighborCounts[b] = neighborCounts.GetValueOrDefault(b) + 1;
            if (c != vertex) neighborCounts[c] = neighborCounts.GetValueOrDefault(c) + 1;
        }

        foreach (int count in neighborCounts.Values)
        {
            if (count == 1)
            {
                return true;
            }
        }

        return false;
    }

    private static bool HasSameUnorderedVertices((int A, int B, int C) tri, int x, int y, int z) =>
        (tri.A == x || tri.B == x || tri.C == x) &&
        (tri.A == y || tri.B == y || tri.C == y) &&
        (tri.A == z || tri.B == z || tri.C == z);
}
