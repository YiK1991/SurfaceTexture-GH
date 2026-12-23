using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Axis-aligned physical box polygon clipper for demand meshes.</summary>
internal static class DemandPhysicalBoxClipper
{
    internal static void ClipMeshToPhysicalBox(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double xMin,
        double xMax,
        double yMin,
        double yMax,
        IReadOnlyList<DemandMeshVertex> sourceVertices,
        IReadOnlyList<DemandMeshTriangle> sourceTriangles,
        out List<DemandMeshVertex> vertices,
        out List<DemandMeshTriangle> triangles,
        ref int evalCount)
    {
        var vertList = new List<DemandMeshVertex>();
        var keyMap = new Dictionary<(long X, long Y), int>();
        double scale = 1e10 / Math.Max(1.0, Math.Max(xMax - xMin, yMax - yMin));
        double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        double areaEps = 1e-12 * (xMax - xMin) * (yMax - yMin);
        int localEvalCount = evalCount;

        int AddOrGetPoint(double x, double y, double? knownZ = null)
        {
            long kx = (long)Math.Round(x * scale);
            long ky = (long)Math.Round(y * scale);
            if (keyMap.TryGetValue((kx, ky), out int existing))
            {
                return existing;
            }

            (double u, double v) = TextureGeometryMapping.PhysicalToTile(placement, x, y);
            double z;
            if (knownZ is double exactZ)
            {
                z = exactZ;
            }
            else if (height == 0.0)
            {
                z = 0.0;
            }
            else
            {
                z = height * (field.SampleRepeatSmooth(u, v) - neutralShift);
                localEvalCount++;
            }

            int idx = vertList.Count;
            keyMap.Add((kx, ky), idx);
            vertList.Add(new DemandMeshVertex(x, y, z, u, v));
            return idx;
        }

        var outTris = new List<DemandMeshTriangle>(sourceTriangles.Count);
        var poly = new List<(double X, double Y, double? Z)>(8);
        var nextPoly = new List<(double X, double Y, double? Z)>(8);

        for (int t = 0; t < sourceTriangles.Count; t++)
        {
            DemandMeshTriangle tri = sourceTriangles[t];
            DemandMeshVertex va = sourceVertices[tri.A];
            DemandMeshVertex vb = sourceVertices[tri.B];
            DemandMeshVertex vc = sourceVertices[tri.C];

            poly.Clear();
            poly.Add((va.X, va.Y, va.Z));
            poly.Add((vb.X, vb.Y, vb.Z));
            poly.Add((vc.X, vc.Y, vc.Z));

            ClipPolygonAxis(poly, nextPoly, axisX: true, minSide: true, bound: xMin);
            ClipPolygonAxis(poly, nextPoly, axisX: true, minSide: false, bound: xMax);
            ClipPolygonAxis(poly, nextPoly, axisX: false, minSide: true, bound: yMin);
            ClipPolygonAxis(poly, nextPoly, axisX: false, minSide: false, bound: yMax);

            if (poly.Count < 3)
            {
                continue;
            }

            int i0 = AddOrGetPoint(poly[0].X, poly[0].Y, poly[0].Z);
            for (int k = 1; k + 1 < poly.Count; k++)
            {
                int i1 = AddOrGetPoint(poly[k].X, poly[k].Y, poly[k].Z);
                int i2 = AddOrGetPoint(poly[k + 1].X, poly[k + 1].Y, poly[k + 1].Z);
                if (i0 == i1 || i1 == i2 || i0 == i2)
                {
                    continue;
                }

                DemandMeshVertex p0 = vertList[i0];
                DemandMeshVertex p1 = vertList[i1];
                DemandMeshVertex p2 = vertList[i2];
                double cross = ((p1.X - p0.X) * (p2.Y - p0.Y)) - ((p1.Y - p0.Y) * (p2.X - p0.X));
                if (cross > areaEps)
                {
                    outTris.Add(new DemandMeshTriangle(i0, i1, i2));
                }
            }
        }

        evalCount = localEvalCount;
        vertices = vertList;
        triangles = outTris;
    }

    internal static void ClipPolygonAxis(
        List<(double X, double Y, double? Z)> poly,
        List<(double X, double Y, double? Z)> scratch,
        bool axisX,
        bool minSide,
        double bound)
    {
        if (poly.Count == 0)
        {
            return;
        }

        scratch.Clear();
        (double X, double Y, double? Z) prev = poly[^1];
        double prevCoord = axisX ? prev.X : prev.Y;
        bool prevInside = minSide ? prevCoord >= bound : prevCoord <= bound;

        for (int i = 0; i < poly.Count; i++)
        {
            (double X, double Y, double? Z) curr = poly[i];
            double currCoord = axisX ? curr.X : curr.Y;
            bool currInside = minSide ? currCoord >= bound : currCoord <= bound;

            if (currInside != prevInside)
            {
                double denom = currCoord - prevCoord;
                double t = Math.Abs(denom) > 0.0 ? Math.Clamp((bound - prevCoord) / denom, 0.0, 1.0) : 0.0;
                double ix = axisX ? bound : prev.X + ((curr.X - prev.X) * t);
                double iy = axisX ? prev.Y + ((curr.Y - prev.Y) * t) : bound;
                scratch.Add((ix, iy, null));
            }

            if (currInside)
            {
                scratch.Add(curr);
            }

            prev = curr;
            prevCoord = currCoord;
            prevInside = currInside;
        }

        poly.Clear();
        poly.AddRange(scratch);
    }
}
