using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

internal readonly record struct CanonicalClipEdgeSeg(int EdgeIndex, double SLo, double SHi)
{
    internal double GetSFor(int lo, int v) => v == lo ? SLo : SHi;

    internal static CanonicalClipEdgeSeg Create(int edgeIndex, int a, double sa, int b, double sb) =>
        a < b ? new CanonicalClipEdgeSeg(edgeIndex, sa, sb) : new CanonicalClipEdgeSeg(edgeIndex, sb, sa);
}

internal readonly record struct CanonicalClipLoopPoint(
    double X,
    double Y,
    double U,
    double V,
    bool IsPinned = true,
    int Tag = -1);

internal readonly record struct CanonicalClipLoopSegment(
    int EdgeIndex,
    double StartS,
    double EndS);

internal readonly record struct CanonicalClipLoop(
    CanonicalClipLoopPoint[] Points,
    CanonicalClipLoopSegment[] Segments);

internal sealed class ConformalPolygonClip2DResult
{
    internal ConformalPolygonClip2DResult(
        (double X, double Y)[] vertices,
        (double U, double V)[] auxCoords,
        (int A, int B, int C)[] triangles,
        byte[] boundaryMasks,
        HashSet<(int Lo, int Hi)> boundaryEdges,
        bool[] preservedFromDemand,
        Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg>? canonicalSegments = null,
        (int EdgeIndex, double S)?[]? canonicalVertexStations = null,
        int[]? sourceLoopVertexTags = null)
    {
        Vertices = vertices;
        AuxCoords = auxCoords;
        Triangles = triangles;
        BoundaryMasks = boundaryMasks;
        BoundaryEdges = boundaryEdges;
        PreservedFromDemand = preservedFromDemand;
        CanonicalSegments = canonicalSegments ?? new Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg>();
        CanonicalVertexStations = canonicalVertexStations ?? Array.Empty<(int EdgeIndex, double S)?>();
        SourceLoopVertexTags = sourceLoopVertexTags ?? Array.Empty<int>();
    }

    internal (double X, double Y)[] Vertices { get; }

    internal (double U, double V)[] AuxCoords { get; }

    internal (int A, int B, int C)[] Triangles { get; }

    internal byte[] BoundaryMasks { get; }

    internal HashSet<(int Lo, int Hi)> BoundaryEdges { get; }

    internal bool[] PreservedFromDemand { get; }

    internal Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> CanonicalSegments { get; }

    internal (int EdgeIndex, double S)?[] CanonicalVertexStations { get; }

    internal int[] SourceLoopVertexTags { get; }
}

/// <summary>
/// Pure-2D conforming polygon and hole clipping kernel shared across planar trimmed/multi-face Breps,
/// unwrapped cylindrical domains, and exact-coplanar Native Mesh boundaries. Zero Rhino dependencies.
/// </summary>
internal static class ConformalPolygonClip2D
{
    internal static bool TryClip(
        (double X, double Y)[] sourceVertices,
        (int A, int B, int C)[] sourceTriangles,
        (double X, double Y)[] outerLoop,
        IReadOnlyList<(double X, double Y)[]>? holeLoops,
        out ConformalPolygonClip2DResult? result,
        (double U, double V)[]? sourceAuxCoords = null,
        (double U, double V)[]? outerAuxCoords = null,
        IReadOnlyList<(double U, double V)[]>? holeAuxCoords = null,
        double? physScaleOverride = null,
        bool preserveAllLoopStations = false)
    {
        result = null;
        if (sourceVertices is null || sourceTriangles is null ||
            sourceVertices.Length < 3 || sourceTriangles.Length == 0 ||
            outerLoop is null || outerLoop.Length < 3)
        {
            return false;
        }

        if (sourceAuxCoords is not null && sourceAuxCoords.Length != sourceVertices.Length)
        {
            return false;
        }

        if (outerAuxCoords is not null && outerAuxCoords.Length != outerLoop.Length)
        {
            return false;
        }

        if (holeAuxCoords is not null && (holeLoops is null || holeAuxCoords.Count != holeLoops.Count))
        {
            return false;
        }

        if (!TryComputeLoopPhysScale(outerLoop, physScaleOverride, out double physScale))
        {
            return false;
        }

        var mesh = new ConformalClipTriangulation(physScale, preserveAllLoopStations: preserveAllLoopStations);
        if (!TryNormalizeLoop(mesh.VertSnapTol, mesh.PreserveAllLoopStations, outerLoop, outerAuxCoords, out (double X, double Y, double U, double V)[] normalizedOuter))
        {
            return false;
        }

        int holeCount = holeLoops?.Count ?? 0;
        var normalizedHoles = new List<(double X, double Y, double U, double V)[]>(holeCount);
        for (int i = 0; i < holeCount; i++)
        {
            (double U, double V)[]? holeAux = holeAuxCoords?[i];
            if (!TryNormalizeLoop(mesh.VertSnapTol, mesh.PreserveAllLoopStations, holeLoops![i], holeAux, out (double X, double Y, double U, double V)[] hole))
            {
                return false;
            }

            normalizedHoles.Add(hole);
        }

        if (!mesh.TryLoadDemandMesh(sourceVertices, sourceAuxCoords, sourceTriangles))
        {
            return false;
        }

        if (!ConformalClipSegmentInserter.TryInsertLoop(mesh, normalizedOuter) ||
            !normalizedHoles.TrueForAll(h => ConformalClipSegmentInserter.TryInsertLoop(mesh, h)))
        {
            return false;
        }

        return ConformalClipInteriorExtractor.TryExtractInteriorAndBuildBoundaryMasks(mesh, 
            normalizedOuter, normalizedHoles, out result);
    }

    internal static bool TryClipCanonical(
        (double X, double Y)[] sourceVertices,
        (int A, int B, int C)[] sourceTriangles,
        in CanonicalClipLoop outerLoop,
        IReadOnlyList<CanonicalClipLoop>? holeLoops,
        out ConformalPolygonClip2DResult? result,
        (double U, double V)[]? sourceAuxCoords = null,
        Func<int, double, (double X, double Y, double U, double V)>? evaluateCanonicalEdge = null,
        double? physScaleOverride = null,
        bool preserveAllLoopStations = true)
    {
        result = null;
        if (sourceVertices is null || sourceTriangles is null ||
            sourceVertices.Length < 3 || sourceTriangles.Length == 0 ||
            outerLoop.Points is not { Length: >= 3 } ||
            outerLoop.Segments is null ||
            outerLoop.Segments.Length != outerLoop.Points.Length)
        {
            return false;
        }

        if (sourceAuxCoords is not null && sourceAuxCoords.Length != sourceVertices.Length)
        {
            return false;
        }

        if (!TryComputeLoopPhysScale(outerLoop.Points, physScaleOverride, out double physScale))
        {
            return false;
        }

        var mesh = new ConformalClipTriangulation(
            physScale,
            preserveAllLoopStations: preserveAllLoopStations,
            evaluateCanonicalEdge: evaluateCanonicalEdge);
        if (!mesh.TryLoadDemandMesh(sourceVertices, sourceAuxCoords, sourceTriangles))
        {
            return false;
        }

        if (!TryExtractCanonicalLoop2D(outerLoop, out (double X, double Y, double U, double V)[] outer2d) ||
            !ConformalClipSegmentInserter.TryInsertCanonicalLoop(mesh, outerLoop))
        {
            return false;
        }

        int holeCount = holeLoops?.Count ?? 0;
        var holes2d = new List<(double X, double Y, double U, double V)[]>(holeCount);
        for (int hi = 0; hi < holeCount; hi++)
        {
            CanonicalClipLoop hole = holeLoops![hi];
            if (!TryExtractCanonicalLoop2D(hole, out (double X, double Y, double U, double V)[] hole2d) ||
                !ConformalClipSegmentInserter.TryInsertCanonicalLoop(mesh, hole))
            {
                return false;
            }

            holes2d.Add(hole2d);
        }

        return ConformalClipInteriorExtractor.TryExtractInteriorAndBuildBoundaryMasks(mesh, outer2d, holes2d, out result);
    }

    private static bool TryComputeLoopPhysScale(
        (double X, double Y)[] outerLoop,
        double? physScaleOverride,
        out double physScale)
    {
        physScale = 0.0;
        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
        double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
        for (int i = 0; i < outerLoop.Length; i++)
        {
            (double px, double py) = outerLoop[i];
            if (!double.IsFinite(px) || !double.IsFinite(py))
            {
                return false;
            }

            if (px < minX) minX = px;
            if (px > maxX) maxX = px;
            if (py < minY) minY = py;
            if (py > maxY) maxY = py;
        }

        return TryFinishPhysScale(minX, minY, maxX, maxY, physScaleOverride, out physScale);
    }

    private static bool TryComputeLoopPhysScale(
        CanonicalClipLoopPoint[] outerLoop,
        double? physScaleOverride,
        out double physScale)
    {
        physScale = 0.0;
        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
        double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
        for (int i = 0; i < outerLoop.Length; i++)
        {
            CanonicalClipLoopPoint pt = outerLoop[i];
            if (!double.IsFinite(pt.X) || !double.IsFinite(pt.Y) ||
                !double.IsFinite(pt.U) || !double.IsFinite(pt.V))
            {
                return false;
            }

            if (pt.X < minX) minX = pt.X;
            if (pt.X > maxX) maxX = pt.X;
            if (pt.Y < minY) minY = pt.Y;
            if (pt.Y > maxY) maxY = pt.Y;
        }

        return TryFinishPhysScale(minX, minY, maxX, maxY, physScaleOverride, out physScale);
    }

    private static bool TryFinishPhysScale(
        double minX,
        double minY,
        double maxX,
        double maxY,
        double? physScaleOverride,
        out double physScale)
    {
        physScale = physScaleOverride ?? Hypot(maxX - minX, maxY - minY);
        return double.IsFinite(physScale) && physScale > 0.0;
    }

    internal static bool IsPointInPolygonWithHoles(
        double x,
        double y,
        (double X, double Y)[] outerLoop,
        IReadOnlyList<(double X, double Y)[]>? holeLoops)
    {
        if (outerLoop is null || outerLoop.Length < 3 || !IsPointInPolygonEvenOdd(x, y, outerLoop))
        {
            return false;
        }

        if (holeLoops is not null)
        {
            for (int hi = 0; hi < holeLoops.Count; hi++)
            {
                (double X, double Y)[] hole = holeLoops[hi];
                if (hole is { Length: >= 3 } && IsPointInPolygonEvenOdd(x, y, hole))
                {
                    return false;
                }
            }
        }

        return true;
    }

    internal static double ComputeSignedArea2D(IReadOnlyList<(double X, double Y)> loop)
    {
        if (loop is null || loop.Count < 3)
        {
            return 0.0;
        }

        double twiceArea = 0.0;
        for (int i = 0; i < loop.Count; i++)
        {
            (double x0, double y0) = loop[i];
            (double x1, double y1) = loop[(i + 1) % loop.Count];
            twiceArea += (x0 * y1) - (y0 * x1);
        }

        return 0.5 * twiceArea;
    }

    internal static double Hypot(double dx, double dy) => Math.Sqrt((dx * dx) + (dy * dy));

    private static bool IsPointInPolygonEvenOdd(double x, double y, (double X, double Y)[] poly)
    {
        bool inside = false;
        int n = poly.Length;
        for (int i = 0, j = n - 1; i < n; j = i++)
        {
            double xi = poly[i].X;
            double yi = poly[i].Y;
            double xj = poly[j].X;
            double yj = poly[j].Y;
            bool straddles = (yi > y) != (yj > y);
            if (straddles)
            {
                double xIntersect = ((xj - xi) * (y - yi) / (yj - yi)) + xi;
                if (x < xIntersect)
                {
                    inside = !inside;
                }
            }
        }

        return inside;
    }

    internal static bool IsPointInPolygonEvenOdd(double x, double y, (double X, double Y, double U, double V)[] poly)
    {
        bool inside = false;
        int n = poly.Length;
        for (int i = 0, j = n - 1; i < n; j = i++)
        {
            double xi = poly[i].X;
            double yi = poly[i].Y;
            double xj = poly[j].X;
            double yj = poly[j].Y;
            bool straddles = (yi > y) != (yj > y);
            if (straddles)
            {
                double xIntersect = ((xj - xi) * (y - yi) / (yj - yi)) + xi;
                if (x < xIntersect)
                {
                    inside = !inside;
                }
            }
        }

        return inside;
    }

    private static bool TryNormalizeLoop(
        double vertSnapTol,
        bool preserveAllLoopStations,
        (double X, double Y)[] rawLoop,
        (double U, double V)[]? rawAux,
        out (double X, double Y, double U, double V)[] normalized)
    {
        normalized = Array.Empty<(double X, double Y, double U, double V)>();
        if (rawLoop is null || rawLoop.Length < 3 ||
            (rawAux is not null && rawAux.Length != rawLoop.Length))
        {
            return false;
        }

        var cleaned = new List<(double X, double Y, double U, double V)>(rawLoop.Length);
        for (int i = 0; i < rawLoop.Length; i++)
        {
            (double x, double y) = rawLoop[i];
            (double u, double v) = rawAux is not null ? rawAux[i] : (x, y);
            if (!double.IsFinite(x) || !double.IsFinite(y) ||
                !double.IsFinite(u) || !double.IsFinite(v))
            {
                return false;
            }

            if (!preserveAllLoopStations && cleaned.Count > 0)
            {
                (double lx, double ly, _, _) = cleaned[^1];
                if (Hypot(x - lx, y - ly) <= vertSnapTol)
                {
                    continue;
                }
            }

            cleaned.Add((x, y, u, v));
        }

        if (!preserveAllLoopStations && cleaned.Count >= 2)
        {
            (double fx, double fy, _, _) = cleaned[0];
            (double lx, double ly, _, _) = cleaned[^1];
            if (Hypot(lx - fx, ly - fy) <= vertSnapTol)
            {
                cleaned.RemoveAt(cleaned.Count - 1);
            }
        }

        if (cleaned.Count < 3)
        {
            return false;
        }

        normalized = cleaned.ToArray();
        return true;
    }

    internal static bool TryExtractCanonicalLoop2D(
        in CanonicalClipLoop loop,
        out (double X, double Y, double U, double V)[] poly2d)
    {
        poly2d = Array.Empty<(double X, double Y, double U, double V)>();
        if (loop.Points is not { Length: >= 3 } ||
            loop.Segments is null ||
            loop.Segments.Length != loop.Points.Length)
        {
            return false;
        }

        var pts = new (double X, double Y, double U, double V)[loop.Points.Length];
        for (int i = 0; i < loop.Points.Length; i++)
        {
            CanonicalClipLoopPoint pt = loop.Points[i];
            if (!double.IsFinite(pt.X) || !double.IsFinite(pt.Y) ||
                !double.IsFinite(pt.U) || !double.IsFinite(pt.V))
            {
                return false;
            }

            pts[i] = (pt.X, pt.Y, pt.U, pt.V);
        }

        poly2d = pts;
        return true;
    }
}
