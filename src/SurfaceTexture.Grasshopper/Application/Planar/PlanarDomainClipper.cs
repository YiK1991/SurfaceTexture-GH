using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Conformal 2D domain clipping for untrimmed and trimmed planar demand triangulations.
/// </summary>
internal static class PlanarDomainClipper
{
    internal readonly record struct CanonicalLoopPoint(
        Point3d WorldPt,
        Point2d SurfaceUv,
        bool IsPinnedCanonical);

    internal readonly record struct CanonicalLoopSegment(
        int EdgeIndex,
        double StartS,
        double EndS);

    internal sealed record CanonicalTrimLoop(
        CanonicalLoopPoint[] Points,
        CanonicalLoopSegment[] Segments);

    internal static bool TryClipDemandTrianglesToPlanarDomain(
        in SpatialProjectionPlacement placement,
        in PlanarSourceDomain planarDomain,
        in AlignedPlaneMapping mapping,
        IReadOnlyList<DemandMeshVertex> demandVertices,
        IReadOnlyList<DemandMeshTriangle> demandTriangles,
        out List<(Point3d P0, Point2d SurfaceUv)> clippedVertices,
        out List<(int A, int B, int C)> clippedTriangles) =>
        TryClipDemandTrianglesToPlanarDomain(
            placement, planarDomain, mapping, demandVertices, demandTriangles,
            out clippedVertices, out clippedTriangles, out _);

    internal static bool TryClipDemandTrianglesToPlanarDomain(
        in SpatialProjectionPlacement placement,
        in PlanarSourceDomain planarDomain,
        in AlignedPlaneMapping mapping,
        IReadOnlyList<DemandMeshVertex> demandVertices,
        IReadOnlyList<DemandMeshTriangle> demandTriangles,
        out List<(Point3d P0, Point2d SurfaceUv)> clippedVertices,
        out List<(int A, int B, int C)> clippedTriangles,
        out List<bool> preservedFromDemand)
    {
        if (!planarDomain.IsTrimmed)
        {
            return TryClipDemandTrianglesToDomain(
                placement, planarDomain.BaseDomain, mapping,
                demandVertices, demandTriangles,
                out clippedVertices, out clippedTriangles, out preservedFromDemand);
        }

        var outVertices = new List<(Point3d P0, Point2d SurfaceUv)>();
        var outTriangles = new List<(int A, int B, int C)>();
        var outPreserved = new List<bool>();
        clippedVertices = outVertices;
        clippedTriangles = outTriangles;
        preservedFromDemand = outPreserved;

        if (!AlignedPlaneMapping.TryProjectDemandMeshToSurfaceUv(
                placement, planarDomain.BaseDomain, mapping,
                demandVertices, demandTriangles,
                out (double X, double Y)[] sourceUvCoords,
                out (int A, int B, int C)[] sourceTris))
        {
            return false;
        }

        if (!TryClipPlanarUnwrapped(
                planarDomain, sourceUvCoords, sourceTris,
                out List<(Point3d P0, Point2d SurfaceUv)> workingVertices,
                out List<(int A, int B, int C)> rawTriangles,
                out byte[] boundaryMasks,
                out HashSet<(int Lo, int Hi)> boundaryEdges,
                out List<bool> rawPreserved))
        {
            return false;
        }

        return FinalizePlanarClippedMesh(
            planarDomain.BaseDomain,
            workingVertices,
            rawTriangles,
            customBoundaryMasks: boundaryMasks,
            trimmedBoundaryEdges: boundaryEdges,
            exactWorldPositions: null,
            canonicalSegments: null,
            outVertices,
            outTriangles,
            rawPreserved,
            outPreserved);
    }

    internal static bool TryClipDemandTrianglesToDomain(
        in SpatialProjectionPlacement placement,
        in UntrimmedPlanarSourceDomain domain,
        in AlignedPlaneMapping mapping,
        IReadOnlyList<DemandMeshVertex> demandVertices,
        IReadOnlyList<DemandMeshTriangle> demandTriangles,
        out List<(Point3d P0, Point2d SurfaceUv)> clippedVertices,
        out List<(int A, int B, int C)> clippedTriangles) =>
        TryClipDemandTrianglesToDomain(
            placement, domain, mapping, demandVertices, demandTriangles,
            out clippedVertices, out clippedTriangles, out _);

    internal static bool TryClipDemandTrianglesToDomain(
        in SpatialProjectionPlacement placement,
        in UntrimmedPlanarSourceDomain domain,
        in AlignedPlaneMapping mapping,
        IReadOnlyList<DemandMeshVertex> demandVertices,
        IReadOnlyList<DemandMeshTriangle> demandTriangles,
        out List<(Point3d P0, Point2d SurfaceUv)> clippedVertices,
        out List<(int A, int B, int C)> clippedTriangles,
        out List<bool> preservedFromDemand)
    {
        UntrimmedPlanarSourceDomain sourceDomain = domain;
        var outVertices = new List<(Point3d P0, Point2d SurfaceUv)>();
        var outTriangles = new List<(int A, int B, int C)>();
        var outPreserved = new List<bool>();
        clippedVertices = outVertices;
        clippedTriangles = outTriangles;
        preservedFromDemand = outPreserved;

        if (!AlignedPlaneMapping.TryProjectDemandMeshToSurfaceUv(
                placement, sourceDomain, mapping,
                demandVertices, demandTriangles,
                out (double X, double Y)[] sourceUvCoords,
                out (int A, int B, int C)[] sourceTris))
        {
            return false;
        }

        double sMin = sourceDomain.DomainU.Min;
        double sMax = sourceDomain.DomainU.Max;
        double tMin = sourceDomain.DomainV.Min;
        double tMax = sourceDomain.DomainV.Max;

        if (!BoxClipper2D.ClipTrianglesToBox2D(
                sourceUvCoords, sourceTris, sMin, sMax, tMin, tMax,
                out List<(double X, double Y)> clippedUvCoords,
                out List<int> unmovedOrigIndices,
                out List<(int A, int B, int C)> rawTriangles))
        {
            return false;
        }

        var workingVertices = new List<(Point3d P0, Point2d SurfaceUv)>(clippedUvCoords.Count);
        for (int i = 0; i < clippedUvCoords.Count; i++)
        {
            var uv = new Point2d(clippedUvCoords[i].X, clippedUvCoords[i].Y);
            Point3d p0 = AlignedPlaneMapping.SurfaceUvToWorld(sourceDomain, uv);
            workingVertices.Add((p0, uv));
        }

        var rawPreserved = new List<bool>(rawTriangles.Count);
        for (int i = 0; i < rawTriangles.Count; i++)
        {
            (int a, int b, int c) = rawTriangles[i];
            rawPreserved.Add(
                unmovedOrigIndices[a] >= 0 &&
                unmovedOrigIndices[b] >= 0 &&
                unmovedOrigIndices[c] >= 0);
        }

        return FinalizePlanarClippedMesh(
            sourceDomain,
            workingVertices,
            rawTriangles,
            customBoundaryMasks: null,
            trimmedBoundaryEdges: null,
            exactWorldPositions: null,
            canonicalSegments: null,
            outVertices,
            outTriangles,
            rawPreserved,
            outPreserved);
    }

    internal static bool FinalizePlanarClippedMesh(
        in UntrimmedPlanarSourceDomain sourceDomain,
        List<(Point3d P0, Point2d SurfaceUv)> workingVertices,
        List<(int A, int B, int C)> rawTriangles,
        byte[]? customBoundaryMasks,
        HashSet<(int Lo, int Hi)>? trimmedBoundaryEdges,
        IReadOnlyList<Point3d?>? exactWorldPositions,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>? canonicalSegments,
        List<(Point3d P0, Point2d SurfaceUv)> outVertices,
        List<(int A, int B, int C)> outTriangles,
        List<bool>? rawPreservedFlags = null,
        List<bool>? outPreservedFlags = null)
    {
        for (int i = 0; i < rawTriangles.Count; i++)
        {
            (int ia, int ib, int ic) = rawTriangles[i];
            Point3d pa = workingVertices[ia].P0;
            Point3d pb = workingVertices[ib].P0;
            Point3d pc = workingVertices[ic].P0;
            double orientedTwiceArea = Vector3d.CrossProduct(pb - pa, pc - pa) * sourceDomain.UnitNormal;
            if (orientedTwiceArea < 0.0)
            {
                rawTriangles[i] = (ia, ic, ib);
            }
        }

        double sMin = sourceDomain.DomainU.Min;
        double sMax = sourceDomain.DomainU.Max;
        double tMin = sourceDomain.DomainV.Min;
        double tMax = sourceDomain.DomainV.Max;
        double snapEpsS = BoxClipper2D.ComputeSnapEpsilon2D(sMin, sMax);
        double snapEpsT = BoxClipper2D.ComputeSnapEpsilon2D(tMin, tMax);
        Float32CoincidentEdgeCollapser.CollapseFloat32CoincidentEdges(
            workingVertices,
            rawTriangles,
            sourceDomain,
            sMin,
            sMax,
            tMin,
            tMax,
            snapEpsS,
            snapEpsT,
            customBoundaryMasks,
            trimmedBoundaryEdges,
            canonicalSegments,
            rawPreservedFlags);

        if (rawTriangles.Count == 0)
        {
            return false;
        }

        var compactMap = new int[workingVertices.Count];
        Array.Fill(compactMap, -1);
        var vertexClamped = new bool[workingVertices.Count];
        UntrimmedPlanarSourceDomain domainCopy = sourceDomain;

        int RemapVertex(int idx)
        {
            int mapped = compactMap[idx];
            if (mapped >= 0)
            {
                return mapped;
            }

            (Point3d _, Point2d rawUv) = workingVertices[idx];
            var clampedUv = new Point2d(
                Math.Clamp(rawUv.X, sMin, sMax),
                Math.Clamp(rawUv.Y, tMin, tMax));
            bool hasExact = exactWorldPositions is not null &&
                            idx < exactWorldPositions.Count &&
                            exactWorldPositions[idx] is { };
            Point3d p0 = hasExact
                ? exactWorldPositions![idx]!.Value
                : AlignedPlaneMapping.SurfaceUvToWorld(domainCopy, clampedUv);
            mapped = outVertices.Count;
            compactMap[idx] = mapped;
            vertexClamped[mapped] = hasExact || clampedUv.X != rawUv.X || clampedUv.Y != rawUv.Y;
            outVertices.Add((p0, clampedUv));
            return mapped;
        }

        for (int i = 0; i < rawTriangles.Count; i++)
        {
            (int ia, int ib, int ic) = rawTriangles[i];
            int na = RemapVertex(ia);
            int nb = RemapVertex(ib);
            int nc = RemapVertex(ic);
            outTriangles.Add((na, nb, nc));
            if (outPreservedFlags is not null)
            {
                bool preserved = rawPreservedFlags is not null &&
                                 i < rawPreservedFlags.Count &&
                                 rawPreservedFlags[i] &&
                                 !vertexClamped[na] &&
                                 !vertexClamped[nb] &&
                                 !vertexClamped[nc];
                outPreservedFlags.Add(preserved);
            }
        }

        if (canonicalSegments is not null && canonicalSegments.Count > 0)
        {
            var remapped = new Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>(canonicalSegments.Count);
            foreach (KeyValuePair<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> kvp in canonicalSegments)
            {
                int oldLo = kvp.Key.Lo;
                int oldHi = kvp.Key.Hi;
                int newLo = oldLo >= 0 && oldLo < compactMap.Length ? compactMap[oldLo] : -1;
                int newHi = oldHi >= 0 && oldHi < compactMap.Length ? compactMap[oldHi] : -1;
                if (newLo < 0 || newHi < 0 || newLo == newHi)
                {
                    continue;
                }

                remapped[CanonicalBoundaryEdgeSeg.CanonicalEdge(newLo, newHi)] = CanonicalBoundaryEdgeSeg.Create(
                    kvp.Value.EdgeIndex, newLo, kvp.Value.SLo, newHi, kvp.Value.SHi);
            }

            canonicalSegments.Clear();
            foreach (KeyValuePair<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> kvp in remapped)
            {
                canonicalSegments[kvp.Key] = kvp.Value;
            }
        }

        return outVertices.Count >= 3 && outTriangles.Count > 0;
    }

    private static bool TryClipPlanarUnwrapped(
        in PlanarSourceDomain planarDomain,
        (double X, double Y)[] sourceUvCoords,
        (int A, int B, int C)[] sourceTris,
        out List<(Point3d P0, Point2d SurfaceUv)> outVertices,
        out List<(int A, int B, int C)> outTriangles,
        out byte[] boundaryMasks,
        out HashSet<(int Lo, int Hi)> boundaryEdges,
        out List<bool> preservedFromDemand)
    {
        outVertices = new List<(Point3d P0, Point2d SurfaceUv)>();
        outTriangles = new List<(int A, int B, int C)>();
        boundaryMasks = Array.Empty<byte>();
        boundaryEdges = new HashSet<(int Lo, int Hi)>();
        preservedFromDemand = new List<bool>();

        if (planarDomain.OuterLoopUv is not { Length: >= 3 } ||
            sourceUvCoords is null || sourceTris is null)
        {
            return false;
        }

        UntrimmedPlanarSourceDomain domain = planarDomain.BaseDomain;
        if (!AlignedPlaneMapping.TryComputeOrthonormalBasis(domain, out Vector3d e1, out Vector3d e2))
        {
            return false;
        }

        (double X, double Y) ProjectUv(Point2d uv)
        {
            Point3d wp = AlignedPlaneMapping.SurfaceUvToWorld(domain, uv);
            Vector3d delta = wp - domain.Origin;
            return (delta * e1, delta * e2);
        }

        var outerPhys = new (double X, double Y)[planarDomain.OuterLoopUv.Length];
        var outerAux = new (double U, double V)[planarDomain.OuterLoopUv.Length];
        for (int i = 0; i < planarDomain.OuterLoopUv.Length; i++)
        {
            Point2d uv = planarDomain.OuterLoopUv[i];
            if (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
            {
                return false;
            }

            outerPhys[i] = ProjectUv(uv);
            outerAux[i] = (uv.X, uv.Y);
        }

        int holeCount = planarDomain.HoleLoopsUv?.Length ?? 0;
        var holesPhys = new List<(double X, double Y)[]>(holeCount);
        var holesAux = new List<(double U, double V)[]>(holeCount);
        for (int hi = 0; hi < holeCount; hi++)
        {
            Point2d[] rawHole = planarDomain.HoleLoopsUv![hi];
            if (rawHole is null || rawHole.Length < 3)
            {
                return false;
            }

            var holePhys = new (double X, double Y)[rawHole.Length];
            var holeAux = new (double U, double V)[rawHole.Length];
            for (int i = 0; i < rawHole.Length; i++)
            {
                Point2d uv = rawHole[i];
                if (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                {
                    return false;
                }

                holePhys[i] = ProjectUv(uv);
                holeAux[i] = (uv.X, uv.Y);
            }

            holesPhys.Add(holePhys);
            holesAux.Add(holeAux);
        }

        var sourcePhys = new (double X, double Y)[sourceUvCoords.Length];
        for (int i = 0; i < sourceUvCoords.Length; i++)
        {
            sourcePhys[i] = ProjectUv(new Point2d(sourceUvCoords[i].X, sourceUvCoords[i].Y));
        }

        if (!ConformalPolygonClip2D.TryClip(
                sourcePhys,
                sourceTris,
                outerPhys,
                holesPhys,
                out ConformalPolygonClip2DResult? clipResult,
                sourceAuxCoords: sourceUvCoords,
                outerAuxCoords: outerAux,
                holeAuxCoords: holesAux) ||
            clipResult is null)
        {
            return false;
        }

        outVertices.Capacity = clipResult.AuxCoords.Length;
        for (int i = 0; i < clipResult.AuxCoords.Length; i++)
        {
            var uv = new Point2d(clipResult.AuxCoords[i].U, clipResult.AuxCoords[i].V);
            outVertices.Add((AlignedPlaneMapping.SurfaceUvToWorld(domain, uv), uv));
        }

        outTriangles.AddRange(clipResult.Triangles);
        boundaryMasks = clipResult.BoundaryMasks;
        boundaryEdges = clipResult.BoundaryEdges;
        preservedFromDemand.AddRange(clipResult.PreservedFromDemand);
        return true;
    }

    internal static bool TryClipPlanarCanonical(
        in UntrimmedPlanarSourceDomain domain,
        in AlignedPlaneMapping mapping,
        PlanarBrepEdgeInfo[] edges,
        double[][] edgeCumS,
        CanonicalTrimLoop outerLoop,
        IReadOnlyList<CanonicalTrimLoop> holeLoops,
        (double X, double Y)[] sourceUvCoords,
        (int A, int B, int C)[] sourceTris,
        out List<(Point3d P0, Point2d SurfaceUv)> outVertices,
        out List<(int A, int B, int C)> outTriangles,
        out byte[] boundaryMasks,
        out HashSet<(int Lo, int Hi)> boundaryEdges,
        out List<Point3d?> exactWorldPositions,
        out Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> canonicalSegments,
        out List<bool> preservedFromDemand)
    {
        outVertices = new List<(Point3d P0, Point2d SurfaceUv)>();
        outTriangles = new List<(int A, int B, int C)>();
        boundaryMasks = Array.Empty<byte>();
        boundaryEdges = new HashSet<(int Lo, int Hi)>();
        exactWorldPositions = new List<Point3d?>();
        canonicalSegments = new Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>();
        preservedFromDemand = new List<bool>();

        if (outerLoop.Points.Length < 3 ||
            !AlignedPlaneMapping.TryComputeOrthonormalBasis(domain, out Vector3d e1, out Vector3d e2))
        {
            return false;
        }

        UntrimmedPlanarSourceDomain domainCopy = domain;
        AlignedPlaneMapping mappingCopy = mapping;
        var sourcePhys = new (double X, double Y)[sourceUvCoords.Length];
        for (int i = 0; i < sourceUvCoords.Length; i++)
        {
            Point3d wp = AlignedPlaneMapping.SurfaceUvToWorld(domainCopy, new Point2d(sourceUvCoords[i].X, sourceUvCoords[i].Y));
            Vector3d d = wp - domainCopy.Origin;
            sourcePhys[i] = (d * e1, d * e2);
        }

        var sourceLoopPts = new List<CanonicalLoopPoint>(outerLoop.Points.Length * 2);
        bool TryConvertCanonicalLoop(CanonicalTrimLoop src, out CanonicalClipLoop converted)
        {
            converted = default;
            if (src.Points.Length < 3 || src.Segments.Length != src.Points.Length)
            {
                return false;
            }

            var pts = new CanonicalClipLoopPoint[src.Points.Length];
            for (int i = 0; i < src.Points.Length; i++)
            {
                CanonicalLoopPoint cp = src.Points[i];
                Vector3d d = cp.WorldPt - domainCopy.Origin;
                double x = d * e1;
                double y = d * e2;
                if (!double.IsFinite(x) || !double.IsFinite(y))
                {
                    return false;
                }

                int tag = sourceLoopPts.Count;
                sourceLoopPts.Add(cp);
                pts[i] = new CanonicalClipLoopPoint(
                    x, y, cp.SurfaceUv.X, cp.SurfaceUv.Y, cp.IsPinnedCanonical, tag);
            }

            var segs = new CanonicalClipLoopSegment[src.Segments.Length];
            for (int i = 0; i < src.Segments.Length; i++)
            {
                CanonicalLoopSegment s = src.Segments[i];
                segs[i] = new CanonicalClipLoopSegment(s.EdgeIndex, s.StartS, s.EndS);
            }

            converted = new CanonicalClipLoop(pts, segs);
            return true;
        }

        if (!TryConvertCanonicalLoop(outerLoop, out CanonicalClipLoop outer2d))
        {
            return false;
        }

        var holes2d = new List<CanonicalClipLoop>(holeLoops.Count);
        for (int hi = 0; hi < holeLoops.Count; hi++)
        {
            if (!TryConvertCanonicalLoop(holeLoops[hi], out CanonicalClipLoop hole2d))
            {
                return false;
            }

            holes2d.Add(hole2d);
        }

        (double X, double Y, double U, double V) EvaluateEdge2D(int edgeIndex, double s)
        {
            Point3d wp = CanonicalBoundaryEdgeSeg.EvaluateAtS(edges[edgeIndex], edgeCumS[edgeIndex], s);
            Vector3d d = wp - domainCopy.Origin;
            Point2d uv = mappingCopy.WorldToSurfaceUv(domainCopy, wp);
            return (d * e1, d * e2, uv.X, uv.Y);
        }

        if (!ConformalPolygonClip2D.TryClipCanonical(
                sourcePhys,
                sourceTris,
                outer2d,
                holes2d,
                out ConformalPolygonClip2DResult? clipResult,
                sourceAuxCoords: sourceUvCoords,
                evaluateCanonicalEdge: EvaluateEdge2D,
                preserveAllLoopStations: true) ||
            clipResult is null)
        {
            return false;
        }

        outVertices.Capacity = clipResult.AuxCoords.Length;
        exactWorldPositions.Capacity = clipResult.AuxCoords.Length;
        for (int i = 0; i < clipResult.AuxCoords.Length; i++)
        {
            var uv = new Point2d(clipResult.AuxCoords[i].U, clipResult.AuxCoords[i].V);
            Point3d? exactWp = null;
            if (i < clipResult.CanonicalVertexStations.Length &&
                clipResult.CanonicalVertexStations[i] is { } station)
            {
                exactWp = CanonicalBoundaryEdgeSeg.EvaluateAtS(edges[station.EdgeIndex], edgeCumS[station.EdgeIndex], station.S);
            }
            else if (i < clipResult.SourceLoopVertexTags.Length)
            {
                int tag = clipResult.SourceLoopVertexTags[i];
                if ((uint)tag < (uint)sourceLoopPts.Count)
                {
                    exactWp = sourceLoopPts[tag].WorldPt;
                }
            }

            exactWorldPositions.Add(exactWp);
            outVertices.Add((exactWp ?? AlignedPlaneMapping.SurfaceUvToWorld(domainCopy, uv), uv));
        }

        outTriangles.AddRange(clipResult.Triangles);
        boundaryMasks = clipResult.BoundaryMasks;
        boundaryEdges = clipResult.BoundaryEdges;
        preservedFromDemand.AddRange(clipResult.PreservedFromDemand);
        foreach (KeyValuePair<(int Lo, int Hi), CanonicalClipEdgeSeg> kvp in clipResult.CanonicalSegments)
        {
            canonicalSegments[kvp.Key] = new CanonicalBoundaryEdgeSeg(
                kvp.Value.EdgeIndex, kvp.Value.SLo, kvp.Value.SHi);
        }

        return true;
    }

}
