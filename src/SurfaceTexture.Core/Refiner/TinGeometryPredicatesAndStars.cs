using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Local vertex-star bookkeeping and robust 2D orientation/incircle predicates.</summary>
internal static class TinGeometryPredicatesAndStars
{
    internal static List<int>[] BuildLocalVertexStars(DataDependentTinMesh mesh)
    {
        var stars = new List<int>[mesh._vertices.Count];
        for (int v = 0; v < stars.Length; v++)
        {
            stars[v] = new List<int>(6);
        }

        for (int t = 0; t < mesh._triangles.Count; t++)
        {
            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            if (!tri.Active)
            {
                continue;
            }

            stars[tri.V0].Add(t);
            stars[tri.V1].Add(t);
            stars[tri.V2].Add(t);
        }

        return stars;
    }

    internal static void EnsureLocalVertexStarCapacity(ref List<int>[] vertexStars, int requiredCount)
    {
        int oldLen = vertexStars.Length;
        if (requiredCount <= oldLen)
        {
            return;
        }

        int newLen = Math.Max(requiredCount, oldLen + Math.Max(16, oldLen / 2));
        Array.Resize(ref vertexStars, newLen);
        for (int v = oldLen; v < newLen; v++)
        {
            vertexStars[v] = new List<int>(6);
        }
    }

    internal static void RemoveTriangleFromLocalStars(List<int>[] vertexStars, DataDependentTinMesh.TriNode tri, int triIdx)
    {
        vertexStars[tri.V0].Remove(triIdx);
        vertexStars[tri.V1].Remove(triIdx);
        vertexStars[tri.V2].Remove(triIdx);
    }

    internal static void SyncLocalVertexStars(DataDependentTinMesh mesh, List<int>[] vertexStars, List<int> touchedTris)
    {
        // Every in-place flip in LegalizeEdges replaces (t, nbr) over the same 4 quad vertices and appends
        // both triangles to touchedTris, so the union of vertices of touchedTris covers all affected stars.
        var affectedVerts = new HashSet<int>();
        for (int i = 0; i < touchedTris.Count; i++)
        {
            int t = touchedTris[i];
            if (!mesh.IsActive(t))
            {
                continue;
            }

            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            affectedVerts.Add(tri.V0);
            affectedVerts.Add(tri.V1);
            affectedVerts.Add(tri.V2);
        }

        foreach (int v in affectedVerts)
        {
            List<int> star = vertexStars[v];
            for (int k = star.Count - 1; k >= 0; k--)
            {
                int tr = star[k];
                if (!mesh.IsActive(tr))
                {
                    star.RemoveAt(k);
                    continue;
                }

                DataDependentTinMesh.TriNode node = mesh._triangles[tr];
                if (node.V0 != v && node.V1 != v && node.V2 != v)
                {
                    star.RemoveAt(k);
                }
            }
        }

        for (int i = 0; i < touchedTris.Count; i++)
        {
            int t = touchedTris[i];
            if (!mesh.IsActive(t))
            {
                continue;
            }

            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            if (!vertexStars[tri.V0].Contains(t)) vertexStars[tri.V0].Add(t);
            if (!vertexStars[tri.V1].Contains(t)) vertexStars[tri.V1].Add(t);
            if (!vertexStars[tri.V2].Contains(t)) vertexStars[tri.V2].Add(t);
        }
    }


    internal static bool IsStrictlyBetween(DataDependentTinMesh mesh, int va, int vb, int vc)
    {
        TinSite a = mesh._vertices[va];
        TinSite b = mesh._vertices[vb];
        TinSite c = mesh._vertices[vc];
        double dx = b.X - a.X;
        double dy = b.Y - a.Y;
        double len2 = (dx * dx) + (dy * dy);
        if (len2 <= 1e-18)
        {
            return false;
        }

        double dot = ((c.X - a.X) * dx) + ((c.Y - a.Y) * dy);
        return dot > 1e-10 * len2 && dot < (1.0 - 1e-10) * len2;
    }

    internal static bool PointInOrOnTriangle(DataDependentTinMesh mesh, int va, int vb, int vc, int vp)
    {
        TinSite p = mesh._vertices[vp];
        double tol = mesh._orientTol * 0.1;
        return TinGeometryPredicatesAndStars.Orient2D(mesh, va, vb, p.X, p.Y) >= -tol &&
               TinGeometryPredicatesAndStars.Orient2D(mesh, vb, vc, p.X, p.Y) >= -tol &&
               TinGeometryPredicatesAndStars.Orient2D(mesh, vc, va, p.X, p.Y) >= -tol;
    }

    internal static double Orient2D(DataDependentTinMesh mesh, int va, int vb, int vc)
    {
        TinSite c = mesh._vertices[vc];
        return TinGeometryPredicatesAndStars.Orient2D(mesh, va, vb, c.X, c.Y);
    }

    internal static double Orient2D(DataDependentTinMesh mesh, int va, int vb, double cx, double cy)
    {
        TinSite a = mesh._vertices[va];
        TinSite b = mesh._vertices[vb];
        double det = ((b.X - a.X) * (cy - a.Y)) - ((b.Y - a.Y) * (cx - a.X));
        double scale = (Math.Abs(b.X - a.X) + Math.Abs(cx - a.X)) * (Math.Abs(b.Y - a.Y) + Math.Abs(cy - a.Y));
        if (Math.Abs(det) <= 1e-11 * scale && Math.Max(Math.Abs(a.X), Math.Abs(a.Y)) < 1e12)
        {
            decimal ax = (decimal)a.X, ay = (decimal)a.Y;
            decimal bx = (decimal)b.X, by = (decimal)b.Y;
            decimal dcx = (decimal)cx, dcy = (decimal)cy;
            return (double)(((bx - ax) * (dcy - ay)) - ((by - ay) * (dcx - ax)));
        }

        return det;
    }

    internal static bool InCirclePositive(DataDependentTinMesh mesh, int va, int vb, int vc, int vd)
    {
        TinSite a = mesh._vertices[va];
        TinSite b = mesh._vertices[vb];
        TinSite c = mesh._vertices[vc];
        TinSite d = mesh._vertices[vd];

        double adx = a.X - d.X;
        double ady = a.Y - d.Y;
        double bdx = b.X - d.X;
        double bdy = b.Y - d.Y;
        double cdx = c.X - d.X;
        double cdy = c.Y - d.Y;

        double abdet = (adx * bdy) - (bdx * ady);
        double bcdet = (bdx * cdy) - (cdx * bdy);
        double cadet = (cdx * ady) - (adx * cdy);
        double alift = (adx * adx) + (ady * ady);
        double blift = (bdx * bdx) + (bdy * bdy);
        double clift = (cdx * cdx) + (cdy * cdy);

        double det = (alift * bcdet) + (blift * cadet) + (clift * abdet);
        double scale = (alift + blift + clift) * (Math.Abs(abdet) + Math.Abs(bcdet) + Math.Abs(cadet));
        return det > 1e-11 * scale;
    }
}
