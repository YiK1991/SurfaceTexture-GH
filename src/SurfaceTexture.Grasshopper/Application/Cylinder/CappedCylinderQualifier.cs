using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Qualifies closed commensurate capped-cylinder Breps, planar caps, rim edges and corner stations.</summary>
internal static class CappedCylinderQualifier
{
    internal readonly record struct CappedCylinderQualification(
        int CylinderFaceIndex,
        CylinderDemandWholePilot.CylinderSourceDomain CylinderDomain,
        int BottomCapFaceIndex,
        UntrimmedPlanarSourceDomain BottomCapDomain,
        AlignedPlaneMapping BottomCapMapping,
        int TopCapFaceIndex,
        UntrimmedPlanarSourceDomain TopCapDomain,
        AlignedPlaneMapping TopCapMapping,
        List<int> BottomRimEdgeIndices,
        List<int> TopRimEdgeIndices,
        int LateralSeamSourceId,
        List<(double S, int BrepVertexIndex)> BottomCorners,
        List<(double S, int BrepVertexIndex)> TopCorners);

    internal sealed class CapMeshingData
    {
        internal List<(double X, double Y)> Verts2D = null!;
        internal List<(int A, int B, int C)> Tris2D = null!;
        internal List<Point2d> SurfaceUvs = null!;
        internal double CenterX;
        internal double CenterY;
        internal double ExX;
        internal double ExY;
        internal double EyX;
        internal double EyY;
        internal List<int> BoundaryLoop = null!;
        internal double[] BoundaryThetas = null!;
        internal Dictionary<int, double> RimSByVertex = null!;
        internal bool IncreasingThetaInCcw;
        internal int SeamVertexIndex;
    }


    internal static bool TryQualifyCappedCylinderBrep(
        Brep brep,
        PreparedGeometryItem prepared,
        BrepSourceEvaluationMap sourceMap,
        in SpatialProjectionPlacement placement,
        out CappedCylinderQualification qualification)
    {
        qualification = default;
        if (!brep.IsValid ||
            !brep.IsSolid ||
            brep.SolidOrientation == BrepSolidOrientation.Inward ||
            brep.Faces.Count != 3 ||
            sourceMap.SourceFaceIndexByMeshFace.Count == 0 ||
            sourceMap.SourceSideByMeshFace.Count != sourceMap.SourceFaceIndexByMeshFace.Count)
        {
            return false;
        }

        double tol = prepared.DocumentSettings.AbsoluteTolerance;
        var sideByFace = new GeometrySourceSide[3];
        var hasSide = new bool[3];
        for (int i = 0; i < sourceMap.SourceFaceIndexByMeshFace.Count; i++)
        {
            int fi = sourceMap.SourceFaceIndexByMeshFace[i];
            if ((uint)fi >= 3u)
            {
                return false;
            }

            GeometrySourceSide side = sourceMap.SourceSideByMeshFace[i];
            if (!hasSide[fi])
            {
                hasSide[fi] = true;
                sideByFace[fi] = side;
            }
            else if (sideByFace[fi] != side)
            {
                return false;
            }
        }

        int cylFaceIdx = -1;
        CylinderDemandWholePilot.CylinderSourceDomain? cylDomain = null;
        var planarFaces = new List<(int FaceIndex, UntrimmedPlanarSourceDomain Domain, AlignedPlaneMapping Mapping)>(2);

        for (int fi = 0; fi < 3; fi++)
        {
            BrepFace face = brep.Faces[fi];
            if (face is null || !face.IsValid || !hasSide[fi])
            {
                return false;
            }

            GeometrySourceSide expectedSide = face.OrientationIsReversed ? GeometrySourceSide.Back : GeometrySourceSide.Front;
            if (sideByFace[fi] != expectedSide)
            {
                return false;
            }

            using Surface? surf = face.UnderlyingSurface();
            if (surf is null || !surf.IsValid)
            {
                return false;
            }

            if (surf.TryGetFiniteCylinder(out _, tol) &&
                CylinderSurfaceQualifier.TryQualifyAndBuildDomain(
                    surf, expectedSide, placement, prepared, face, out CylinderDemandWholePilot.CylinderSourceDomain? candidateCyl, sourceFaceIndex: fi, allowNonCommensurate: true) &&
                candidateCyl is not null &&
                candidateCyl.SurfaceIsClosedCircumference &&
                Math.Abs((candidateCyl.ThetaMax - candidateCyl.ThetaMin) - CylinderDemandWholePilot.TwoPi) <= 1e-5 &&
                (candidateCyl.TrimHoleLoopsSz is null || candidateCyl.TrimHoleLoopsSz.Length == 0))
            {
                if (cylFaceIdx >= 0)
                {
                    return false;
                }

                if (candidateCyl.IsTrimmed &&
                    !LateralTrimLoopIsNaturalRectangle(candidateCyl, tol))
                {
                    return false;
                }

                cylFaceIdx = fi;
                cylDomain = candidateCyl;
                continue;
            }

            if (!TryQualifyPlanarCapFace(
                    face, fi, expectedSide, surf, prepared, placement, tol,
                    out UntrimmedPlanarSourceDomain capDomain, out AlignedPlaneMapping capMapping))
            {
                return false;
            }

            planarFaces.Add((fi, capDomain, capMapping));
        }

        if (cylFaceIdx < 0 || cylDomain is null || planarFaces.Count != 2)
        {
            return false;
        }

        CylinderMappingFrame frame = cylDomain.Frame;
        var axis = new Vector3d(frame.AxisX, frame.AxisY, frame.AxisZ);
        var center = new Point3d(frame.CenterX, frame.CenterY, frame.CenterZ);
        double axialSpan = Math.Max(1.0, cylDomain.AxialMaxMm - cylDomain.AxialMinMm);
        double axialMatchTol = Math.Max(tol * 10.0, 1e-5 * axialSpan);

        int bottomCapIdx = -1;
        UntrimmedPlanarSourceDomain bottomDomain = default;
        AlignedPlaneMapping bottomMapping = default;
        int topCapIdx = -1;
        UntrimmedPlanarSourceDomain topDomain = default;
        AlignedPlaneMapping topMapping = default;

        for (int i = 0; i < 2; i++)
        {
            (int capIdx, UntrimmedPlanarSourceDomain capDom, AlignedPlaneMapping capMap) = planarFaces[i];
            double axisDot = Vector3d.Multiply(capDom.UnitNormal, axis);
            double planeAxialMm = Vector3d.Multiply(capDom.Origin - center, axis) - frame.AxialOriginZ;
            if (axisDot <= -(1.0 - 1e-8) &&
                Math.Abs(planeAxialMm - cylDomain.AxialMinMm) <= axialMatchTol)
            {
                if (bottomCapIdx >= 0) return false;
                bottomCapIdx = capIdx;
                bottomDomain = capDom;
                bottomMapping = capMap;
            }
            else if (axisDot >= 1.0 - 1e-8 &&
                     Math.Abs(planeAxialMm - cylDomain.AxialMaxMm) <= axialMatchTol)
            {
                if (topCapIdx >= 0) return false;
                topCapIdx = capIdx;
                topDomain = capDom;
                topMapping = capMap;
            }
            else
            {
                return false;
            }
        }

        if (bottomCapIdx < 0 || topCapIdx < 0)
        {
            return false;
        }

        // Verify cap trim loops and extract shared BrepEdge indices and authentic BrepVertex corners.
        if (!TryExtractRimEdgesAndCorners(
                brep, frame, cylFaceIdx, bottomCapIdx, cylDomain.AxialMinMm,
                cylDomain.ThetaMin, axialMatchTol, tol,
                out List<int> bottomRimEdges, out List<(double S, int BrepVertexIndex)> bottomCorners) ||
            !TryExtractRimEdgesAndCorners(
                brep, frame, cylFaceIdx, topCapIdx, cylDomain.AxialMaxMm,
                cylDomain.ThetaMin, axialMatchTol, tol,
                out List<int> topRimEdges, out List<(double S, int BrepVertexIndex)> topCorners))
        {
            return false;
        }

        int seamSourceId = -(cylFaceIdx + 1000);
        for (int ei = 0; ei < brep.Edges.Count; ei++)
        {
            BrepEdge e = brep.Edges[ei];
            if (e is null || e.Valence != EdgeAdjacency.Interior)
            {
                continue;
            }

            int[] adj = e.AdjacentFaces();
            if (adj.Length == 1 && adj[0] == cylFaceIdx ||
                (adj.Length == 2 && adj[0] == cylFaceIdx && adj[1] == cylFaceIdx))
            {
                seamSourceId = e.EdgeIndex;
                break;
            }
        }

        qualification = new CappedCylinderQualification(
            cylFaceIdx,
            cylDomain,
            bottomCapIdx,
            bottomDomain,
            bottomMapping,
            topCapIdx,
            topDomain,
            topMapping,
            bottomRimEdges,
            topRimEdges,
            seamSourceId,
            bottomCorners,
            topCorners);
        return true;
    }

    private static bool LateralTrimLoopIsNaturalRectangle(CylinderDemandWholePilot.CylinderSourceDomain domain, double tol)
    {
        if (domain.TrimOuterLoopSz is not { Length: >= 3 } loop)
        {
            return false;
        }

        double radius = domain.Frame.Radius;
        double sMin = radius * domain.ThetaMin;
        double sMax = radius * domain.ThetaMax;
        double sTol = Math.Max(tol * 2.0, 1e-5 * Math.Max(1.0, radius));
        double zTol = Math.Max(tol * 2.0, 1e-5 * Math.Max(1.0, domain.AxialMaxMm - domain.AxialMinMm));

        for (int i = 0; i < loop.Length; i++)
        {
            (double s, double z) = loop[i];
            bool onS = Math.Abs(s - sMin) <= sTol || Math.Abs(s - sMax) <= sTol;
            bool onZ = Math.Abs(z - domain.AxialMinMm) <= zTol || Math.Abs(z - domain.AxialMaxMm) <= zTol;
            if (!onS && !onZ)
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryQualifyPlanarCapFace(
        BrepFace face,
        int faceIndex,
        GeometrySourceSide expectedSide,
        Surface surface,
        PreparedGeometryItem prepared,
        in SpatialProjectionPlacement placement,
        double tol,
        out UntrimmedPlanarSourceDomain domain,
        out AlignedPlaneMapping mapping)
    {
        domain = default;
        mapping = default;
        if (face.IsClosed(0) || face.IsClosed(1) ||
            face.Loops.Count != 1 ||
            face.OuterLoop is not { IsValid: true, LoopType: BrepLoopType.Outer } loop ||
            loop.Trims.Count == 0 ||
            !surface.TryGetPlane(out Plane plane, tol) ||
            !plane.IsValid)
        {
            return false;
        }

        for (int ti = 0; ti < loop.Trims.Count; ti++)
        {
            BrepTrim tr = loop.Trims[ti];
            if (tr is null || !tr.IsValid || tr.TrimType is BrepTrimType.Singular or BrepTrimType.Seam)
            {
                return false;
            }
        }

        Interval domU = surface.Domain(0);
        Interval domV = surface.Domain(1);
        if (!domU.IsValid || !domV.IsValid || !(domU.Length > 0.0) || !(domV.Length > 0.0))
        {
            return false;
        }

        double u0 = domU.Min;
        double v0 = domV.Min;
        if (!face.Evaluate(u0, v0, 1, out Point3d origin, out Vector3d[] derivs) ||
            derivs is null || derivs.Length < 2 || !origin.IsValid)
        {
            return false;
        }

        Vector3d du = derivs[0];
        Vector3d dv = derivs[1];
        Vector3d rawN = Vector3d.CrossProduct(du, dv);
        if (face.OrientationIsReversed)
        {
            rawN = -rawN;
        }

        if (!CylinderOpenMeshBuilder.TryUnitizeFinite(rawN, out Vector3d unitNormal))
        {
            return false;
        }

        for (int iu = 0; iu <= 2; iu++)
        {
            double u = domU.ParameterAt(iu * 0.5);
            for (int iv = 0; iv <= 2; iv++)
            {
                double v = domV.ParameterAt(iv * 0.5);
                Point3d affinePt = origin + ((u - u0) * du) + ((v - v0) * dv);
                if (!face.Evaluate(u, v, 0, out Point3d exactPt, out _) ||
                    affinePt.DistanceTo(exactPt) > tol)
                {
                    return false;
                }

                if (face.IsPointOnFace(u, v, tol) is PointFaceRelation.Interior or PointFaceRelation.Boundary)
                {
                    if (!prepared.TryEvaluateNative(faceIndex, expectedSide, new Point2d(u, v), out GeometrySourceEvaluation eval) ||
                        eval.SourceFaceIndex != faceIndex ||
                        eval.Side != expectedSide ||
                        eval.Point.DistanceTo(exactPt) > tol ||
                        Vector3d.Multiply(eval.Normal, unitNormal) < 1.0 - 1e-5)
                    {
                        return false;
                    }
                }
            }
        }

        domain = new UntrimmedPlanarSourceDomain(domU, domV, expectedSide, u0, v0, origin, du, dv, unitNormal);
        return AlignedPlaneMapping.TryResolve(placement, domain, out mapping);
    }

    private static bool TryExtractRimEdgesAndCorners(
        Brep brep,
        CylinderMappingFrame frame,
        int cylFaceIdx,
        int capFaceIdx,
        double rimAxialMm,
        double thetaStart,
        double axialMatchTol,
        double tol,
        out List<int> rimEdgeIndices,
        out List<(double S, int BrepVertexIndex)> corners)
    {
        rimEdgeIndices = new List<int>(4);
        corners = new List<(double S, int BrepVertexIndex)>(4);

        BrepLoop capLoop = brep.Faces[capFaceIdx].OuterLoop;
        var seenEdges = new HashSet<int>();
        var seenVerts = new HashSet<int>();
        double radialTol = Math.Max(tol * 2.0, 1e-5 * frame.Radius);
        double sMin = frame.Radius * thetaStart;
        double sMax = frame.Radius * (thetaStart + CylinderDemandWholePilot.TwoPi);
        double seamSnapS = Math.Max(tol * 2.0, 1e-6 * frame.Radius);

        for (int ti = 0; ti < capLoop.Trims.Count; ti++)
        {
            BrepTrim tr = capLoop.Trims[ti];
            BrepEdge? edge = tr.Edge;
            if (edge is null || !edge.IsValid)
            {
                return false;
            }

            int[] adj = edge.AdjacentFaces();
            if (adj.Length != 2 ||
                !((adj[0] == cylFaceIdx && adj[1] == capFaceIdx) ||
                  (adj[1] == cylFaceIdx && adj[0] == capFaceIdx)))
            {
                return false;
            }

            if (seenEdges.Add(edge.EdgeIndex))
            {
                rimEdgeIndices.Add(edge.EdgeIndex);
            }

            for (int k = 0; k < 5; k++)
            {
                double t = edge.Domain.ParameterAt(k * 0.25);
                Point3d pt = edge.PointAt(t);
                if (!CylinderTrimLoopExtractor.TryProjectWorldPoint(frame, frame.Radius, radialTol, pt, out _, out double z) ||
                    Math.Abs(z - rimAxialMm) > axialMatchTol)
                {
                    return false;
                }
            }

            BrepVertex? sv = edge.StartVertex;
            BrepVertex? ev = edge.EndVertex;
            if (sv is not null && seenVerts.Add(sv.VertexIndex))
            {
                if (!TryProjectCornerS(frame, sv.Location, radialTol, thetaStart, sMin, sMax, seamSnapS, out double s))
                {
                    return false;
                }

                corners.Add((s, sv.VertexIndex));
            }

            if (ev is not null && seenVerts.Add(ev.VertexIndex))
            {
                if (!TryProjectCornerS(frame, ev.Location, radialTol, thetaStart, sMin, sMax, seamSnapS, out double s))
                {
                    return false;
                }

                corners.Add((s, ev.VertexIndex));
            }
        }

        corners.Sort(static (a, b) => a.S.CompareTo(b.S));
        return rimEdgeIndices.Count > 0;
    }

    private static bool TryProjectCornerS(
        CylinderMappingFrame frame,
        Point3d loc,
        double radialTol,
        double thetaStart,
        double sMin,
        double sMax,
        double seamSnapS,
        out double s)
    {
        s = 0.0;
        if (!CylinderTrimLoopExtractor.TryProjectWorldPoint(frame, frame.Radius, radialTol, loc, out double rawTheta, out _))
        {
            return false;
        }

        double wrapped = CylinderRimArcBuilder.WrapThetaIntoHalfOpen(rawTheta, thetaStart);
        s = frame.Radius * wrapped;
        if (Math.Abs(s - sMin) <= seamSnapS || Math.Abs(s - sMax) <= seamSnapS)
        {
            s = sMin;
        }

        return true;
    }

    internal static double WrapSignedMinusPiToPi(double delta)
    {
        delta -= CylinderDemandWholePilot.TwoPi * Math.Floor((delta + Math.PI) / CylinderDemandWholePilot.TwoPi);
        if (delta > Math.PI) delta -= CylinderDemandWholePilot.TwoPi;
        if (delta <= -Math.PI) delta += CylinderDemandWholePilot.TwoPi;
        return delta;
    }

    internal static List<double> CollectLateralRimStations(
        List<(double S, double Z)> latCoords,
        double targetZ,
        double snapEpsZ)
    {
        double zTol = Math.Max(1e-9, snapEpsZ * 0.5);
        var vals = new List<double>();
        for (int i = 0; i < latCoords.Count; i++)
        {
            if (Math.Abs(latCoords[i].Z - targetZ) <= zTol)
            {
                vals.Add(latCoords[i].S);
            }
        }

        vals.Sort();
        var dedup = new List<double>(vals.Count);
        for (int i = 0; i < vals.Count; i++)
        {
            if (dedup.Count == 0 || vals[i] - dedup[^1] > 1e-12)
            {
                dedup.Add(vals[i]);
            }
        }

        return dedup;
    }


    internal static Point3d EvaluateCircleWorldPoint(CylinderMappingFrame frame, double theta, double axialMm) =>
        EvaluateCircleWorldPoint(frame, theta, axialMm, frame.Radius);

    internal static Point3d EvaluateCircleWorldPoint(CylinderMappingFrame frame, double theta, double axialMm, double radialDistance)
    {
        double ct = Math.Cos(theta);
        double st = Math.Sin(theta);
        double rx = (ct * frame.XcX) + (st * frame.YcX);
        double ry = (ct * frame.XcY) + (st * frame.YcY);
        double rz = (ct * frame.XcZ) + (st * frame.YcZ);
        double wAx = axialMm + frame.AxialOriginZ;
        return new Point3d(
            frame.CenterX + (radialDistance * rx) + (wAx * frame.AxisX),
            frame.CenterY + (radialDistance * ry) + (wAx * frame.AxisY),
            frame.CenterZ + (radialDistance * rz) + (wAx * frame.AxisZ));
    }
}
