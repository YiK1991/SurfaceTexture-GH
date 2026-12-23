using System;
using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>
/// Read-only exact affine description of a single untrimmed planar source face or surface.
/// </summary>
internal readonly record struct UntrimmedPlanarSourceDomain(
    Interval DomainU,
    Interval DomainV,
    GeometrySourceSide ActualSide,
    double U0,
    double V0,
    Point3d Origin,
    Vector3d Du,
    Vector3d Dv,
    Vector3d UnitNormal);

/// <summary>
/// Read-only exact affine description of a single untrimmed or trimmed planar source face or surface,
/// carrying closed outer and hole trim boundary loops in native surface (u,v) coordinates.
/// </summary>
internal readonly record struct PlanarSourceDomain(
    UntrimmedPlanarSourceDomain BaseDomain,
    bool IsTrimmed,
    Point2d[] OuterLoopUv,
    Point2d[][] HoleLoopsUv);

/// <summary>
/// Canonical 3D polyline description of one manifold <see cref="BrepEdge"/> in a planar <see cref="Brep"/>.
/// </summary>
internal readonly record struct PlanarBrepEdgeInfo(
    int EdgeIndex,
    int StartVertex,
    int EndVertex,
    double[] BaseParamT,
    Point3d[] BasePoints3d,
    double TotalLength,
    Interval EdgeDomain,
    int[] AdjacentFaceIndices);

/// <summary>
/// Oriented reference to one canonical <see cref="PlanarBrepEdgeInfo"/> inside a face trim loop.
/// </summary>
internal readonly record struct PlanarBrepTrimRef(int EdgeIndex, bool Reversed);

/// <summary>
/// Closed outer or hole trim loop referencing canonical <see cref="PlanarBrepEdgeInfo"/> edges.
/// </summary>
internal readonly record struct PlanarBrepLoop(bool IsHole, PlanarBrepTrimRef[] Trims);

/// <summary>
/// Per-face exact affine description and trim loop references for a multi-face planar <see cref="Brep"/>.
/// </summary>
internal readonly record struct PlanarBrepFaceTopology(
    int NativeFaceIndex,
    UntrimmedPlanarSourceDomain Domain,
    PlanarBrepLoop[] Loops);

/// <summary>
/// Canonical shared-edge topology for a planar <see cref="Brep"/> whose faces are all exact affine planes.
/// </summary>
internal sealed record PlanarBrepTopology(
    Point3d[] VertexPositions,
    PlanarBrepFaceTopology[] Faces,
    PlanarBrepEdgeInfo[] Edges,
    bool IsClosed);

/// <summary>
/// Extracts exact affine planar domains and canonical shared-edge topology from planar Breps and Surfaces.
/// </summary>
internal static class PlanarBrepTopologyExtractor
{
    internal delegate bool FaceDomainResolver(int faceIndex, out UntrimmedPlanarSourceDomain domain);

    internal static bool TryBuildTopology(
        Brep brep,
        double chordTolerance,
        FaceDomainResolver tryGetFaceDomain,
        out PlanarBrepTopology? topology)
    {
        topology = null;
        if (!double.IsFinite(chordTolerance) || !(chordTolerance > 0.0))
        {
            return false;
        }

        try
        {
            if (!brep.IsValid ||
                brep.SolidOrientation == BrepSolidOrientation.Inward ||
                brep.Faces.Count < 1 ||
                brep.Vertices.Count < 3 ||
                brep.Edges.Count < 3)
            {
                return false;
            }

            bool isClosed = brep.IsSolid;
            var vertexPositions = new Point3d[brep.Vertices.Count];
            for (int vi = 0; vi < brep.Vertices.Count; vi++)
            {
                BrepVertex vertex = brep.Vertices[vi];
                if (vertex is null || !PlanarBrepLoopTessellator.TryValidateFinitePoint3d(vertex.Location, out Point3d loc))
                {
                    return false;
                }

                vertexPositions[vi] = loc;
            }

            var baseDomains = new UntrimmedPlanarSourceDomain[brep.Faces.Count];
            for (int fi = 0; fi < brep.Faces.Count; fi++)
            {
                if (!tryGetFaceDomain(fi, out UntrimmedPlanarSourceDomain domain))
                {
                    return false;
                }

                baseDomains[fi] = domain;
            }

            double planeDistTol = Math.Max(1e-3, 10.0 * chordTolerance);
            var edges = new PlanarBrepEdgeInfo[brep.Edges.Count];
            bool sawBoundaryEdge = false;
            for (int ei = 0; ei < brep.Edges.Count; ei++)
            {
                BrepEdge edge = brep.Edges[ei];
                if (edge is null || !edge.IsValid ||
                    edge.StartVertex is null || edge.EndVertex is null)
                {
                    return false;
                }

                int sv = edge.StartVertex.VertexIndex;
                int ev = edge.EndVertex.VertexIndex;
                if (sv < 0 || sv >= vertexPositions.Length ||
                    ev < 0 || ev >= vertexPositions.Length)
                {
                    return false;
                }

                int[] adjFaces = edge.AdjacentFaces();
                if (adjFaces is null || adjFaces.Length is < 1 or > 2)
                {
                    return false;
                }

                if (adjFaces.Length == 1)
                {
                    if (isClosed)
                    {
                        return false;
                    }

                    sawBoundaryEdge = true;
                }
                else if (adjFaces[0] == adjFaces[1])
                {
                    return false;
                }

                Point3d startPt = vertexPositions[sv];
                Point3d endPt = vertexPositions[ev];
                for (int ai = 0; ai < adjFaces.Length; ai++)
                {
                    int af = adjFaces[ai];
                    if (af < 0 || af >= baseDomains.Length ||
                        PlanarBrepLoopTessellator.DistanceToPlane(baseDomains[af], startPt) > planeDistTol ||
                        PlanarBrepLoopTessellator.DistanceToPlane(baseDomains[af], endPt) > planeDistTol)
                    {
                        return false;
                    }
                }

                if (!PlanarBrepLoopTessellator.TryTessellateEdge3d(
                        edge, startPt, endPt, chordTolerance,
                        out double[] paramT, out Point3d[] points3d, out double totalLength, out Interval edDom))
                {
                    return false;
                }

                for (int ai = 0; ai < adjFaces.Length; ai++)
                {
                    int af = adjFaces[ai];
                    Point3d midPt = points3d[points3d.Length / 2];
                    if (PlanarBrepLoopTessellator.DistanceToPlane(baseDomains[af], midPt) > planeDistTol)
                    {
                        return false;
                    }
                }

                edges[ei] = new PlanarBrepEdgeInfo(
                    ei, sv, ev, paramT, points3d, totalLength, edDom, adjFaces);
            }

            if (!isClosed && !sawBoundaryEdge)
            {
                return false;
            }

            var faces = new PlanarBrepFaceTopology[brep.Faces.Count];
            for (int fi = 0; fi < brep.Faces.Count; fi++)
            {
                if (!TryExtractFaceTopologyLoops(
                        brep.Faces[fi], fi, baseDomains[fi], edges, out PlanarBrepLoop[] loops))
                {
                    return false;
                }

                faces[fi] = new PlanarBrepFaceTopology(fi, baseDomains[fi], loops);
            }

            topology = new PlanarBrepTopology(vertexPositions, faces, edges, isClosed);
            return true;
        }
        catch (ObjectDisposedException)
        {
            return false;
        }
        catch (InvalidOperationException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }
    private static bool TryExtractFaceTopologyLoops(
        BrepFace face,
        int faceIndex,
        in UntrimmedPlanarSourceDomain baseDomain,
        PlanarBrepEdgeInfo[] edges,
        out PlanarBrepLoop[] loops)
    {
        loops = Array.Empty<PlanarBrepLoop>();
        if (face.Loops.Count == 0 ||
            !PlanarBrepLoopTessellator.TryCreateOrthonormalPlaneBasis(baseDomain, out Vector3d e1, out Vector3d e2))
        {
            return false;
        }

        var result = new List<PlanarBrepLoop>(face.Loops.Count);
        bool sawOuter = false;
        double outerAbsArea = 0.0;
        double totalHoleAbsArea = 0.0;

        for (int li = 0; li < face.Loops.Count; li++)
        {
            BrepLoop loop = face.Loops[li];
            if (loop is null || !loop.IsValid || loop.Trims.Count == 0)
            {
                return false;
            }

            bool isHole;
            if (loop.LoopType == BrepLoopType.Outer)
            {
                isHole = false;
            }
            else if (loop.LoopType == BrepLoopType.Inner)
            {
                isHole = true;
            }
            else
            {
                return false;
            }

            var trimRefs = new PlanarBrepTrimRef[loop.Trims.Count];
            int firstStartV = -1;
            int prevEndV = -1;
            var poly2d = new List<(double X, double Y)>(loop.Trims.Count * 4);
            double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
            double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;

            for (int ti = 0; ti < loop.Trims.Count; ti++)
            {
                BrepTrim trim = loop.Trims[ti];
                if (trim is null || !trim.IsValid ||
                    trim.TrimType is not (BrepTrimType.Boundary or BrepTrimType.Mated) ||
                    trim.Edge is not { } edge)
                {
                    return false;
                }

                int ei = edge.EdgeIndex;
                if (ei < 0 || ei >= edges.Length)
                {
                    return false;
                }

                PlanarBrepEdgeInfo edgeInfo = edges[ei];
                if (Array.IndexOf(edgeInfo.AdjacentFaceIndices, faceIndex) < 0)
                {
                    return false;
                }

                bool reversed = trim.IsReversed();
                int trimStartV = reversed ? edgeInfo.EndVertex : edgeInfo.StartVertex;
                int trimEndV = reversed ? edgeInfo.StartVertex : edgeInfo.EndVertex;
                if (ti == 0)
                {
                    firstStartV = trimStartV;
                }
                else if (trimStartV != prevEndV)
                {
                    return false;
                }

                prevEndV = trimEndV;
                trimRefs[ti] = new PlanarBrepTrimRef(ei, reversed);

                Point3d[] pts = edgeInfo.BasePoints3d;
                if (!reversed)
                {
                    for (int pi = 0; pi < pts.Length - 1; pi++)
                    {
                        AccumulatePlane2D(baseDomain, e1, e2, pts[pi], poly2d, ref minX, ref maxX, ref minY, ref maxY);
                    }
                }
                else
                {
                    for (int pi = pts.Length - 1; pi >= 1; pi--)
                    {
                        AccumulatePlane2D(baseDomain, e1, e2, pts[pi], poly2d, ref minX, ref maxX, ref minY, ref maxY);
                    }
                }
            }

            if (prevEndV != firstStartV || poly2d.Count < 3)
            {
                return false;
            }

            double physDiag = Math.Sqrt(((maxX - minX) * (maxX - minX)) + ((maxY - minY) * (maxY - minY)));
            if (!double.IsFinite(physDiag) || !(physDiag > 0.0))
            {
                return false;
            }

            double twiceArea = 0.0;
            for (int i = 0; i < poly2d.Count; i++)
            {
                (double x0, double y0) = poly2d[i];
                (double x1, double y1) = poly2d[(i + 1) % poly2d.Count];
                twiceArea += (x0 * y1) - (y0 * x1);
            }

            double absArea = 0.5 * Math.Abs(twiceArea);
            if (!double.IsFinite(absArea) || absArea <= 1e-14 * physDiag * physDiag)
            {
                return false;
            }

            if (!isHole)
            {
                if (sawOuter)
                {
                    return false;
                }

                sawOuter = true;
                outerAbsArea = absArea;
            }
            else
            {
                totalHoleAbsArea += absArea;
            }

            result.Add(new PlanarBrepLoop(isHole, trimRefs));
        }

        if (!sawOuter || !(outerAbsArea > totalHoleAbsArea))
        {
            return false;
        }

        loops = result.ToArray();
        return true;

        static void AccumulatePlane2D(
            in UntrimmedPlanarSourceDomain domain,
            Vector3d axis1,
            Vector3d axis2,
            Point3d worldPt,
            List<(double X, double Y)> poly2d,
            ref double minX,
            ref double maxX,
            ref double minY,
            ref double maxY)
        {
            Vector3d d = worldPt - domain.Origin;
            double x = d * axis1;
            double y = d * axis2;
            poly2d.Add((x, y));
            if (x < minX) minX = x;
            if (x > maxX) maxX = x;
            if (y < minY) minY = y;
            if (y > maxY) maxY = y;
        }
    }

    internal static bool TryExtractPlanarSurfaceDomain(Surface surface, out UntrimmedPlanarSourceDomain domain)
    {
        domain = default;
        if (!surface.IsValid) return false;
        Interval domainU = surface.Domain(0), domainV = surface.Domain(1);
        if (!domainU.IsValid || !domainV.IsValid) return false;
        double u0 = domainU.Min, v0 = domainV.Min, spanU = domainU.Max - u0, spanV = domainV.Max - v0;
        if (!double.IsFinite(spanU) || !(spanU > 0.0) || !double.IsFinite(spanV) || !(spanV > 0.0) ||
            !surface.IsPlanar() || !TryVerifyExactAffinePlane(surface, domainU, domainV, out Point3d origin, out Vector3d du, out Vector3d dv, out Vector3d unitNormal))
        {
            return false;
        }

        domain = new UntrimmedPlanarSourceDomain(domainU, domainV, GeometrySourceSide.Surface, u0, v0, origin, du, dv, unitNormal);
        return true;
    }

    internal static bool TryVerifyExactAffinePlane(
        Surface evalSurface,
        Interval domainU,
        Interval domainV,
        out Point3d origin,
        out Vector3d du,
        out Vector3d dv,
        out Vector3d unitNormal)
    {
        origin = default;
        du = default;
        dv = default;
        unitNormal = default;

        double u0 = domainU.Min;
        double v0 = domainV.Min;
        double u1 = domainU.Max;
        double v1 = domainV.Max;
        double spanU = u1 - u0;
        double spanV = v1 - v0;
        double uMid = 0.5 * (u0 + u1);
        double vMid = 0.5 * (v0 + v1);

        Point3d p00 = evalSurface.PointAt(u0, v0);
        Point3d p10 = evalSurface.PointAt(u1, v0);
        Point3d p01 = evalSurface.PointAt(u0, v1);
        Point3d p11 = evalSurface.PointAt(u1, v1);
        Point3d pMid = evalSurface.PointAt(uMid, vMid);
        if (!p00.IsValid || !p10.IsValid || !p01.IsValid || !p11.IsValid || !pMid.IsValid ||
            !PlanarBrepLoopTessellator.TryNormalizeFinite(evalSurface.NormalAt(u0, v0), out Vector3d n00) ||
            !PlanarBrepLoopTessellator.TryNormalizeFinite(evalSurface.NormalAt(u1, v0), out Vector3d n10) ||
            !PlanarBrepLoopTessellator.TryNormalizeFinite(evalSurface.NormalAt(u0, v1), out Vector3d n01) ||
            !PlanarBrepLoopTessellator.TryNormalizeFinite(evalSurface.NormalAt(u1, v1), out Vector3d n11) ||
            !PlanarBrepLoopTessellator.TryNormalizeFinite(evalSurface.NormalAt(uMid, vMid), out Vector3d nMid) ||
            (n00 * n10) < 1.0 - 1e-12 ||
            (n00 * n01) < 1.0 - 1e-12 ||
            (n00 * n11) < 1.0 - 1e-12 ||
            (n00 * nMid) < 1.0 - 1e-12)
        {
            return false;
        }

        Vector3d duSpan = p10 - p00;
        Vector3d dvSpan = p01 - p00;
        Vector3d candidateDu = duSpan / spanU;
        Vector3d candidateDv = dvSpan / spanV;
        double posTol = Math.Max(1e-11, Math.Max(duSpan.Length, dvSpan.Length) * 1e-12);
        Point3d expectedP11 = p00 + duSpan + dvSpan;
        Point3d expectedPMid = p00 + (0.5 * duSpan) + (0.5 * dvSpan);
        if (!double.IsFinite(candidateDu.X) || !double.IsFinite(candidateDu.Y) || !double.IsFinite(candidateDu.Z) ||
            !double.IsFinite(candidateDv.X) || !double.IsFinite(candidateDv.Y) || !double.IsFinite(candidateDv.Z) ||
            p11.DistanceTo(expectedP11) > posTol ||
            pMid.DistanceTo(expectedPMid) > posTol)
        {
            return false;
        }

        origin = p00;
        du = candidateDu;
        dv = candidateDv;
        unitNormal = n00;
        return true;
    }

}
