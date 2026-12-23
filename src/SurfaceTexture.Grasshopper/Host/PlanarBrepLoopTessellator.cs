using System;
using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>
/// Shared curve, edge, and trim-loop tessellation helpers plus finite plane-basis and normal checks
/// used by <see cref="PlanarBrepTopologyExtractor"/> and <see cref="BrepSourceEvaluationMap"/>.
/// </summary>
internal static class PlanarBrepLoopTessellator
{
    internal static bool TryCreateOrthonormalPlaneBasis(
        in UntrimmedPlanarSourceDomain domain,
        out Vector3d e1,
        out Vector3d e2)
    {
        e1 = default;
        e2 = default;
        double duLen = domain.Du.Length;
        if (!double.IsFinite(duLen) || !(duLen > 0.0))
        {
            return false;
        }

        e1 = domain.Du / duLen;
        e2 = Vector3d.CrossProduct(domain.UnitNormal, e1);
        double e2Len = e2.Length;
        if (!double.IsFinite(e2Len) || !(e2Len > 0.0))
        {
            return false;
        }

        e2 /= e2Len;
        return true;
    }

    internal static bool TryValidateFinitePoint3d(Point3d pt, out Point3d valid)
    {
        if (!pt.IsValid || !double.IsFinite(pt.X) || !double.IsFinite(pt.Y) || !double.IsFinite(pt.Z))
        {
            valid = default;
            return false;
        }

        valid = pt;
        return true;
    }

    internal static double DistanceToPlane(in UntrimmedPlanarSourceDomain domain, Point3d pt) =>
        Math.Abs((pt - domain.Origin) * domain.UnitNormal);

    internal static bool TryNormalizeFinite(Vector3d normal, out Vector3d unitNormal)
    {
        unitNormal = Vector3d.Unset;
        if (!IsFiniteNonzero(normal))
        {
            return false;
        }

        unitNormal = normal;
        return unitNormal.Unitize();
    }

    internal static bool IsFiniteNonzero(Vector3d vector)
        => vector.IsValid &&
           double.IsFinite(vector.X) && double.IsFinite(vector.Y) && double.IsFinite(vector.Z) &&
           double.IsFinite(vector.Length) && vector.Length > 0.0;

    internal static bool TryTessellateEdge3d(
        BrepEdge edge,
        Point3d startPt,
        Point3d endPt,
        double chordTolerance,
        out double[] paramT,
        out Point3d[] points3d,
        out double totalLength,
        out Interval edDom)
    {
        paramT = Array.Empty<double>();
        points3d = Array.Empty<Point3d>();
        totalLength = 0.0;
        edDom = edge.Domain;
        if (!edDom.IsValid || !double.IsFinite(edDom.T0) || !double.IsFinite(edDom.T1) || !(edDom.Length > 0.0))
        {
            return false;
        }

        double chordSpan = startPt.DistanceTo(endPt);
        double vertexEdgeTol = Math.Max(1e-3, 100.0 * chordTolerance);
        if (edge.PointAtStart.DistanceTo(startPt) > vertexEdgeTol ||
            edge.PointAtEnd.DistanceTo(endPt) > vertexEdgeTol)
        {
            return false;
        }

        int sv = edge.StartVertex.VertexIndex;
        int ev = edge.EndVertex.VertexIndex;
        if (sv != ev && chordSpan > 0.0 && edge.IsLinear(1e-9 * Math.Max(1.0, chordSpan)))
        {
            paramT = new[] { edDom.T0, edDom.T1 };
            points3d = new[] { startPt, endPt };
            totalLength = chordSpan;
            return double.IsFinite(totalLength) && totalLength > 0.0;
        }

        BoundingBox bbox = edge.GetBoundingBox(true);
        double physDiag = bbox.IsValid ? bbox.Diagonal.Length : chordSpan;
        if (!double.IsFinite(physDiag) || !(physDiag > 0.0))
        {
            return false;
        }

        int spanCount = edge.SpanCount;
        if (spanCount <= 0)
        {
            return false;
        }

        double minChord = 1e-8 * physDiag;
        double targetChord = Math.Clamp(0.25 * chordTolerance, minChord, Math.Max(minChord, 0.02 * physDiag));
        double tinyLinearEps = 1e-12 * physDiag;

        static double PointDistToSegment3D(Point3d p, Point3d a, Point3d b)
        {
            Vector3d ab = b - a;
            double lenSq = ab.SquareLength;
            if (!(lenSq > 0.0))
            {
                return p.DistanceTo(a);
            }

            double proj = Math.Clamp(((p - a) * ab) / lenSq, 0.0, 1.0);
            Point3d q = a + (proj * ab);
            return p.DistanceTo(q);
        }

        var rawSamples = new List<(double T, Point3d Pt)>(32);

        bool SampleSpan(double t0, Point3d p0, double t1, Point3d p1, int depth)
        {
            double dt = t1 - t0;
            double t25 = t0 + (0.25 * dt);
            double t50 = t0 + (0.5 * dt);
            double t75 = t0 + (0.75 * dt);
            if (!TryValidateFinitePoint3d(edge.PointAt(t25), out Point3d p25) ||
                !TryValidateFinitePoint3d(edge.PointAt(t50), out Point3d p50) ||
                !TryValidateFinitePoint3d(edge.PointAt(t75), out Point3d p75))
            {
                return false;
            }

            double dev = Math.Max(
                PointDistToSegment3D(p25, p0, p1),
                Math.Max(PointDistToSegment3D(p50, p0, p1), PointDistToSegment3D(p75, p0, p1)));
            double segLen = p0.DistanceTo(p1);
            bool needSplit = depth < 10 &&
                             (dev > targetChord ||
                              (depth < 2 && (dev > tinyLinearEps || segLen <= tinyLinearEps)));
            if (needSplit)
            {
                return SampleSpan(t0, p0, t50, p50, depth + 1) &&
                       SampleSpan(t50, p50, t1, p1, depth + 1);
            }

            rawSamples.Add((t0, p0));
            return true;
        }

        for (int spanIndex = 0; spanIndex < spanCount; spanIndex++)
        {
            Interval span = edge.SpanDomain(spanIndex);
            if (!span.IsValid || !(span.Length > 0.0) ||
                !TryValidateFinitePoint3d(edge.PointAt(span.T0), out Point3d p0) ||
                !TryValidateFinitePoint3d(edge.PointAt(span.T1), out Point3d p1) ||
                !SampleSpan(span.T0, p0, span.T1, p1, 0))
            {
                return false;
            }
        }

        rawSamples.Add((edDom.T1, endPt));
        rawSamples[0] = (edDom.T0, startPt);

        double dedupTol = 1e-10 * physDiag;
        var keptT = new List<double>(rawSamples.Count);
        var keptPts = new List<Point3d>(rawSamples.Count);
        keptT.Add(rawSamples[0].T);
        keptPts.Add(rawSamples[0].Pt);

        for (int i = 1; i < rawSamples.Count - 1; i++)
        {
            Point3d pt = rawSamples[i].Pt;
            if (pt.DistanceTo(keptPts[^1]) <= dedupTol || pt.DistanceTo(endPt) <= dedupTol)
            {
                continue;
            }

            keptT.Add(rawSamples[i].T);
            keptPts.Add(pt);
        }

        keptT.Add(edDom.T1);
        keptPts.Add(endPt);

        if (keptPts.Count < 2 || (sv == ev && keptPts.Count < 3))
        {
            return false;
        }

        double lenSum = 0.0;
        for (int i = 1; i < keptPts.Count; i++)
        {
            double seg = keptPts[i - 1].DistanceTo(keptPts[i]);
            if (!double.IsFinite(seg) || !(seg > 0.0))
            {
                return false;
            }

            lenSum += seg;
        }

        paramT = keptT.ToArray();
        points3d = keptPts.ToArray();
        totalLength = lenSum;
        return double.IsFinite(totalLength) && totalLength > 0.0;
    }

    internal static bool TryExtractFaceTrimLoopsUv(
        BrepFace face,
        in UntrimmedPlanarSourceDomain baseDomain,
        double chordTolerance,
        out Point2d[] outerLoopUv,
        out Point2d[][] holeLoopsUv)
    {
        outerLoopUv = Array.Empty<Point2d>();
        holeLoopsUv = Array.Empty<Point2d[]>();

        if (face.Loops.Count == 0 ||
            !TryCreateOrthonormalPlaneBasis(baseDomain, out Vector3d e1, out Vector3d e2))
        {
            return false;
        }

        Point2d[]? foundOuter = null;
        double outerAbsArea = 0.0;
        var holes = new List<Point2d[]>();
        double totalHoleAbsArea = 0.0;

        for (int loopIndex = 0; loopIndex < face.Loops.Count; loopIndex++)
        {
            BrepLoop loop = face.Loops[loopIndex];
            if (loop is null || !loop.IsValid || loop.Trims.Count == 0)
            {
                return false;
            }

            for (int trimIndex = 0; trimIndex < loop.Trims.Count; trimIndex++)
            {
                BrepTrim trim = loop.Trims[trimIndex];
                if (trim is null || !trim.IsValid || trim.TrimType == BrepTrimType.Singular)
                {
                    return false;
                }
            }

            using Curve? curve2d = loop.To2dCurve();
            if (curve2d is null || !curve2d.IsValid || !curve2d.IsClosed ||
                !curve2d.IsPlanar(Rhino.RhinoMath.ZeroTolerance))
            {
                return false;
            }

            if (!TryTessellateTrimLoopCurveUv(
                    curve2d, baseDomain, e1, e2, chordTolerance,
                    out Point2d[] loopUv, out double signedPhysArea))
            {
                return false;
            }

            switch (loop.LoopType)
            {
                case BrepLoopType.Outer:
                    if (foundOuter is not null)
                    {
                        return false;
                    }

                    if (signedPhysArea < 0.0)
                    {
                        Array.Reverse(loopUv);
                    }

                    foundOuter = loopUv;
                    outerAbsArea = Math.Abs(signedPhysArea);
                    break;

                case BrepLoopType.Inner:
                    if (signedPhysArea > 0.0)
                    {
                        Array.Reverse(loopUv);
                    }

                    holes.Add(loopUv);
                    totalHoleAbsArea += Math.Abs(signedPhysArea);
                    break;

                default:
                    return false;
            }
        }

        if (foundOuter is null || !(outerAbsArea > totalHoleAbsArea))
        {
            return false;
        }

        outerLoopUv = foundOuter;
        holeLoopsUv = holes.Count == 0 ? Array.Empty<Point2d[]>() : holes.ToArray();
        return true;
    }

    private static bool TryTessellateTrimLoopCurveUv(
        Curve curve2d,
        in UntrimmedPlanarSourceDomain baseDomain,
        Vector3d e1,
        Vector3d e2,
        double chordTolerance,
        out Point2d[] loopUv,
        out double signedPhysArea)
    {
        loopUv = Array.Empty<Point2d>();
        signedPhysArea = 0.0;

        BoundingBox uvBox = curve2d.GetBoundingBox(true);
        if (!uvBox.IsValid)
        {
            return false;
        }

        UntrimmedPlanarSourceDomain dom = baseDomain;

        (double X, double Y) ProjectUvToPlane2D(Point2d uv)
        {
            Vector3d d = ((uv.X - dom.U0) * dom.Du) + ((uv.Y - dom.V0) * dom.Dv);
            return (d * e1, d * e2);
        }

        double minX = double.PositiveInfinity, maxX = double.NegativeInfinity;
        double minY = double.PositiveInfinity, maxY = double.NegativeInfinity;
        ReadOnlySpan<Point2d> boxCorners = stackalloc Point2d[]
        {
            new(uvBox.Min.X, uvBox.Min.Y),
            new(uvBox.Max.X, uvBox.Min.Y),
            new(uvBox.Max.X, uvBox.Max.Y),
            new(uvBox.Min.X, uvBox.Max.Y),
        };
        for (int i = 0; i < boxCorners.Length; i++)
        {
            (double px, double py) = ProjectUvToPlane2D(boxCorners[i]);
            if (!double.IsFinite(px) || !double.IsFinite(py))
            {
                return false;
            }

            if (px < minX) minX = px;
            if (px > maxX) maxX = px;
            if (py < minY) minY = py;
            if (py > maxY) maxY = py;
        }

        double physDiag = Math.Sqrt(((maxX - minX) * (maxX - minX)) + ((maxY - minY) * (maxY - minY)));
        if (!double.IsFinite(physDiag) || !(physDiag > 0.0))
        {
            return false;
        }

        var rawUv = new List<Point2d>(64);
        if (curve2d.TryGetPolyline(out Polyline exactPoly) && exactPoly.Count >= 3)
        {
            for (int i = 0; i < exactPoly.Count; i++)
            {
                Point3d pt = exactPoly[i];
                if (!pt.IsValid || !double.IsFinite(pt.X) || !double.IsFinite(pt.Y))
                {
                    return false;
                }

                rawUv.Add(new Point2d(pt.X, pt.Y));
            }
        }
        else
        {
            int spanCount = curve2d.SpanCount;
            if (spanCount <= 0)
            {
                return false;
            }

            // CAD/document physical chord tolerance governs curved boundary sagitta (independent of texture allowance).
            double minChord = 1e-8 * physDiag;
            double targetChord = Math.Clamp(0.25 * chordTolerance, minChord, Math.Max(minChord, 0.02 * physDiag));
            double tinyLinearEps = 1e-12 * physDiag;

            static double PointDistToSegment((double X, double Y) p, (double X, double Y) a, (double X, double Y) b)
            {
                double dx = b.X - a.X;
                double dy = b.Y - a.Y;
                double lenSq = (dx * dx) + (dy * dy);
                if (!(lenSq > 0.0))
                {
                    return Math.Sqrt(((p.X - a.X) * (p.X - a.X)) + ((p.Y - a.Y) * (p.Y - a.Y)));
                }

                double proj = Math.Clamp((((p.X - a.X) * dx) + ((p.Y - a.Y) * dy)) / lenSq, 0.0, 1.0);
                double qx = a.X + (proj * dx);
                double qy = a.Y + (proj * dy);
                return Math.Sqrt(((p.X - qx) * (p.X - qx)) + ((p.Y - qy) * (p.Y - qy)));
            }

            bool SampleSpan(
                double t0, Point2d uv0, (double X, double Y) p0,
                double t1, Point2d uv1, (double X, double Y) p1,
                int depth)
            {
                double dt = t1 - t0;
                double t25 = t0 + (0.25 * dt);
                double t50 = t0 + (0.5 * dt);
                double t75 = t0 + (0.75 * dt);
                Point3d c25 = curve2d.PointAt(t25);
                Point3d c50 = curve2d.PointAt(t50);
                Point3d c75 = curve2d.PointAt(t75);
                if (!c25.IsValid || !c50.IsValid || !c75.IsValid)
                {
                    return false;
                }

                var uv25 = new Point2d(c25.X, c25.Y);
                var uv50 = new Point2d(c50.X, c50.Y);
                var uv75 = new Point2d(c75.X, c75.Y);
                (double X, double Y) p25 = ProjectUvToPlane2D(uv25);
                (double X, double Y) p50 = ProjectUvToPlane2D(uv50);
                (double X, double Y) p75 = ProjectUvToPlane2D(uv75);
                if (!double.IsFinite(p25.X) || !double.IsFinite(p25.Y) ||
                    !double.IsFinite(p50.X) || !double.IsFinite(p50.Y) ||
                    !double.IsFinite(p75.X) || !double.IsFinite(p75.Y))
                {
                    return false;
                }

                double d25 = PointDistToSegment(p25, p0, p1);
                double d50 = PointDistToSegment(p50, p0, p1);
                double d75 = PointDistToSegment(p75, p0, p1);
                double dev = Math.Max(d25, Math.Max(d50, d75));
                double segLen = Math.Sqrt(((p1.X - p0.X) * (p1.X - p0.X)) + ((p1.Y - p0.Y) * (p1.Y - p0.Y)));

                bool needSplit = depth < 10 &&
                                 (dev > targetChord ||
                                  (depth < 2 && (dev > tinyLinearEps || segLen <= tinyLinearEps)));
                if (needSplit)
                {
                    return SampleSpan(t0, uv0, p0, t50, uv50, p50, depth + 1) &&
                           SampleSpan(t50, uv50, p50, t1, uv1, p1, depth + 1);
                }

                rawUv.Add(uv0);
                return true;
            }

            for (int spanIndex = 0; spanIndex < spanCount; spanIndex++)
            {
                Interval span = curve2d.SpanDomain(spanIndex);
                if (!span.IsValid || !(span.Length > 0.0))
                {
                    return false;
                }

                Point3d c0 = curve2d.PointAt(span.T0);
                Point3d c1 = curve2d.PointAt(span.T1);
                if (!c0.IsValid || !c1.IsValid)
                {
                    return false;
                }

                var uv0 = new Point2d(c0.X, c0.Y);
                var uv1 = new Point2d(c1.X, c1.Y);
                (double X, double Y) p0 = ProjectUvToPlane2D(uv0);
                (double X, double Y) p1 = ProjectUvToPlane2D(uv1);
                if (!double.IsFinite(p0.X) || !double.IsFinite(p0.Y) ||
                    !double.IsFinite(p1.X) || !double.IsFinite(p1.Y) ||
                    !SampleSpan(span.T0, uv0, p0, span.T1, uv1, p1, 0))
                {
                    return false;
                }
            }
        }

        double dedupTol = 1e-10 * physDiag;
        double dedupTolSq = dedupTol * dedupTol;
        var cleanedUv = new List<Point2d>(rawUv.Count);
        var cleanedPhys = new List<(double X, double Y)>(rawUv.Count);

        for (int i = 0; i < rawUv.Count; i++)
        {
            Point2d raw = rawUv[i];
            if (!BrepSourceEvaluationMap.TryProjectInto(dom.DomainU, raw.X, out double u) ||
                !BrepSourceEvaluationMap.TryProjectInto(dom.DomainV, raw.Y, out double v))
            {
                return false;
            }

            var projected = new Point2d(u, v);
            (double px, double py) = ProjectUvToPlane2D(projected);
            if (!double.IsFinite(px) || !double.IsFinite(py))
            {
                return false;
            }

            if (cleanedPhys.Count > 0)
            {
                (double lx, double ly) = cleanedPhys[^1];
                double dx = px - lx;
                double dy = py - ly;
                if ((dx * dx) + (dy * dy) <= dedupTolSq)
                {
                    continue;
                }
            }

            cleanedUv.Add(projected);
            cleanedPhys.Add((px, py));
        }

        if (cleanedPhys.Count > 1)
        {
            double dx = cleanedPhys[0].X - cleanedPhys[^1].X;
            double dy = cleanedPhys[0].Y - cleanedPhys[^1].Y;
            if ((dx * dx) + (dy * dy) <= dedupTolSq)
            {
                cleanedUv.RemoveAt(cleanedUv.Count - 1);
                cleanedPhys.RemoveAt(cleanedPhys.Count - 1);
            }
        }

        if (cleanedUv.Count < 3)
        {
            return false;
        }

        double twiceArea = 0.0;
        for (int i = 0; i < cleanedPhys.Count; i++)
        {
            (double x0, double y0) = cleanedPhys[i];
            (double x1, double y1) = cleanedPhys[(i + 1) % cleanedPhys.Count];
            twiceArea += (x0 * y1) - (y0 * x1);
        }

        signedPhysArea = 0.5 * twiceArea;
        if (!double.IsFinite(signedPhysArea) || Math.Abs(signedPhysArea) <= 1e-14 * physDiag * physDiag)
        {
            return false;
        }

        loopUv = cleanedUv.ToArray();
        return true;
    }

}
