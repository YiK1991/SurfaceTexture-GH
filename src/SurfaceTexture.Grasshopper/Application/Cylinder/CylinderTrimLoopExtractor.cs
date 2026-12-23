using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Extracts unwrapped cylindrical trim loops in (s, z) coordinates.</summary>
internal static class CylinderTrimLoopExtractor
{
    internal static bool TryExtractCylinderTrimLoopsSz(
        BrepFace face,
        Surface surface,
        bool axis0IsAngular,
        Interval angDom,
        Interval axDom,
        CylinderMappingFrame refFrame,
        double radius,
        double radialTol,
        double angTol,
        double chordTolerance,
        double cylHeight,
        bool isClosedCircumference,
        double thetaAtAng0,
        double thetaAtAng1,
        out double outThetaMin,
        out double outThetaMax,
        out double outAxialMin,
        out double outAxialMax,
        out (double S, double Z)[] outerLoopSz,
        out (double S, double Z)[][] holeLoopsSz)
    {
        outThetaMin = 0.0;
        outThetaMax = 0.0;
        outAxialMin = 0.0;
        outAxialMax = 0.0;
        outerLoopSz = Array.Empty<(double S, double Z)>();
        holeLoopsSz = Array.Empty<(double S, double Z)[]>();

        double physDiagEst = Math.Sqrt((CylinderDemandWholePilot.TwoPi * radius * CylinderDemandWholePilot.TwoPi * radius) + (cylHeight * cylHeight));
        if (!double.IsFinite(physDiagEst) || !(physDiagEst > 0.0))
        {
            return false;
        }

        double minChord = 1e-8 * physDiagEst;
        double targetChord = Math.Clamp(0.25 * chordTolerance, minChord, Math.Max(minChord, 0.02 * physDiagEst));
        double tinyLinearEps = 1e-12 * physDiagEst;
        double dedupTolSq = Math.Pow(1e-10 * physDiagEst, 2);

        bool TrySampleRawLoopUv(BrepLoop loop, out List<Point2d> rawUv)
        {
            var collectedUv = new List<Point2d>(64);
            rawUv = collectedUv;
            using Curve? curve2d = loop.To2dCurve();
            if (curve2d is null || !curve2d.IsValid || !curve2d.IsClosed)
            {
                return false;
            }

            if (curve2d.TryGetPolyline(out Polyline exactPoly) && exactPoly.Count >= 3)
            {
                for (int i = 0; i < exactPoly.Count; i++)
                {
                    Point3d pt = exactPoly[i];
                    if (!pt.IsValid || !double.IsFinite(pt.X) || !double.IsFinite(pt.Y))
                    {
                        return false;
                    }
                }

                for (int i = 0; i < exactPoly.Count - 1; i++)
                {
                    Point3d p0 = exactPoly[i];
                    Point3d p1 = exactPoly[i + 1];
                    double ang0 = axis0IsAngular ? p0.X : p0.Y;
                    double ang1 = axis0IsAngular ? p1.X : p1.Y;
                    double dAng = Math.Abs(ang1 - ang0);
                    int steps = dAng > (0.125 * angDom.Length)
                        ? Math.Max(2, (int)Math.Ceiling(dAng / (0.125 * angDom.Length)))
                        : 1;
                    for (int k = 0; k < steps; k++)
                    {
                        double frac = k / (double)steps;
                        collectedUv.Add(new Point2d(
                            p0.X + (frac * (p1.X - p0.X)),
                            p0.Y + (frac * (p1.Y - p0.Y))));
                    }
                }

                return collectedUv.Count >= 3;
            }

            int spanCount = curve2d.SpanCount;
            if (spanCount <= 0)
            {
                return false;
            }

            bool TryProjectUvSz(Point2d uv, double refTheta, out double unwrappedTheta, out (double S, double Z) sz)
            {
                unwrappedTheta = refTheta;
                sz = default;
                if (!BrepSourceEvaluationMap.TryProjectInto(axis0IsAngular ? angDom : axDom, uv.X, out double u) ||
                    !BrepSourceEvaluationMap.TryProjectInto(axis0IsAngular ? axDom : angDom, uv.Y, out double v))
                {
                    return false;
                }

                Point3d worldPt = surface.PointAt(u, v);
                if (!TryProjectWorldPoint(refFrame, radius, radialTol, worldPt, out double rawTheta, out double z))
                {
                    return false;
                }

                unwrappedTheta = CylinderMappingFrame.UnwrapThetaNear(rawTheta, refTheta);
                sz = (radius * unwrappedTheta, z);
                return double.IsFinite(sz.S) && double.IsFinite(sz.Z);
            }

            static double PointDistToSegment((double S, double Z) p, (double S, double Z) a, (double S, double Z) b)
            {
                double ds = b.S - a.S;
                double dz = b.Z - a.Z;
                double lenSq = (ds * ds) + (dz * dz);
                if (!(lenSq > 0.0))
                {
                    return Math.Sqrt(((p.S - a.S) * (p.S - a.S)) + ((p.Z - a.Z) * (p.Z - a.Z)));
                }

                double proj = Math.Clamp((((p.S - a.S) * ds) + ((p.Z - a.Z) * dz)) / lenSq, 0.0, 1.0);
                double qs = a.S + (proj * ds);
                double qz = a.Z + (proj * dz);
                return Math.Sqrt(((p.S - qs) * (p.S - qs)) + ((p.Z - qz) * (p.Z - qz)));
            }

            bool SampleSpan(
                double t0, Point2d uv0, double th0, (double S, double Z) p0,
                double t1, Point2d uv1, double th1, (double S, double Z) p1,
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
                if (!TryProjectUvSz(uv25, th0, out double th25, out (double S, double Z) p25) ||
                    !TryProjectUvSz(uv50, th25, out double th50, out (double S, double Z) p50) ||
                    !TryProjectUvSz(uv75, th50, out double th75, out (double S, double Z) p75))
                {
                    return false;
                }

                // Re-unwrap p1 sequentially through p75 when depth < 3 so single-span 2*pi loops cannot alias to zero span.
                double seqTh1 = CylinderMappingFrame.UnwrapThetaNear(th1, th75);
                (double S, double Z) seqP1 = (radius * seqTh1, p1.Z);

                double d25 = PointDistToSegment(p25, p0, seqP1);
                double d50 = PointDistToSegment(p50, p0, seqP1);
                double d75 = PointDistToSegment(p75, p0, seqP1);
                double dev = Math.Max(d25, Math.Max(d50, d75));
                double segLen = Math.Sqrt(((seqP1.S - p0.S) * (seqP1.S - p0.S)) + ((seqP1.Z - p0.Z) * (seqP1.Z - p0.Z)));

                bool needSplit = depth < 10 &&
                                 (depth < 3 ||
                                  dev > targetChord ||
                                  (depth < 4 && (dev > tinyLinearEps || segLen <= tinyLinearEps)));
                if (needSplit)
                {
                    return SampleSpan(t0, uv0, th0, p0, t50, uv50, th50, p50, depth + 1) &&
                           SampleSpan(t50, uv50, th50, p50, t1, uv1, seqTh1, seqP1, depth + 1);
                }

                collectedUv.Add(uv0);
                return true;
            }

            for (int si = 0; si < spanCount; si++)
            {
                Interval span = curve2d.SpanDomain(si);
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
                double ang0 = axis0IsAngular ? uv0.X : uv0.Y;
                double frac0 = (ang0 - angDom.Min) / angDom.Length;
                double approxTh0 = thetaAtAng0 + (frac0 * (thetaAtAng1 - thetaAtAng0));
                if (!TryProjectUvSz(uv0, approxTh0, out double th0, out (double S, double Z) p0) ||
                    !TryProjectUvSz(uv1, th0, out double th1, out (double S, double Z) p1) ||
                    !SampleSpan(span.T0, uv0, th0, p0, span.T1, uv1, th1, p1, 0))
                {
                    return false;
                }
            }

            return collectedUv.Count >= 3;
        }

        bool TryUnwrapLoopThetaZ(
            List<Point2d> rawUv,
            double initialThetaAnchor,
            out List<(double Theta, double Z)> points)
        {
            points = new List<(double Theta, double Z)>(rawUv.Count);
            double prevTheta = initialThetaAnchor;
            double firstRawTheta = double.NaN;
            for (int i = 0; i < rawUv.Count; i++)
            {
                Point2d raw = rawUv[i];
                if (!BrepSourceEvaluationMap.TryProjectInto(axis0IsAngular ? angDom : axDom, raw.X, out double u) ||
                    !BrepSourceEvaluationMap.TryProjectInto(axis0IsAngular ? axDom : angDom, raw.Y, out double v))
                {
                    return false;
                }

                Point3d wp = surface.PointAt(u, v);
                if (!TryProjectWorldPoint(refFrame, radius, radialTol, wp, out double rawTheta, out double z))
                {
                    return false;
                }

                if (i == 0)
                {
                    firstRawTheta = rawTheta;
                }

                double th = CylinderMappingFrame.UnwrapThetaNear(rawTheta, prevTheta);
                prevTheta = th;

                if (points.Count > 0)
                {
                    (double pt, double pz) = points[^1];
                    double ds = radius * (th - pt);
                    double dz = z - pz;
                    if ((ds * ds) + (dz * dz) <= dedupTolSq)
                    {
                        continue;
                    }
                }

                points.Add((th, z));
            }

            if (points.Count > 1)
            {
                double ds = radius * (points[0].Theta - points[^1].Theta);
                double dz = points[0].Z - points[^1].Z;
                if ((ds * ds) + (dz * dz) <= dedupTolSq)
                {
                    points.RemoveAt(points.Count - 1);
                }
            }

            if (points.Count < 3 || !double.IsFinite(firstRawTheta))
            {
                return false;
            }

            double closeTheta = CylinderMappingFrame.UnwrapThetaNear(firstRawTheta, prevTheta);
            return Math.Abs(closeTheta - points[0].Theta) <= angTol;
        }

        BrepLoop outerBrepLoop = face.OuterLoop!;
        if (!TrySampleRawLoopUv(outerBrepLoop, out List<Point2d> outerRawUv) ||
            outerRawUv.Count < 3)
        {
            return false;
        }

        double outerAng0 = axis0IsAngular ? outerRawUv[0].X : outerRawUv[0].Y;
        double outerAnchor0 = thetaAtAng0 + (((outerAng0 - angDom.Min) / angDom.Length) * (thetaAtAng1 - thetaAtAng0));
        if (!TryUnwrapLoopThetaZ(outerRawUv, outerAnchor0, out List<(double Theta, double Z)> outerTz))
        {
            return false;
        }

        double rawMinTheta = double.PositiveInfinity;
        double rawMaxTheta = double.NegativeInfinity;
        double rawMinZ = double.PositiveInfinity;
        double rawMaxZ = double.NegativeInfinity;
        for (int i = 0; i < outerTz.Count; i++)
        {
            (double th, double z) = outerTz[i];
            if (th < rawMinTheta) rawMinTheta = th;
            if (th > rawMaxTheta) rawMaxTheta = th;
            if (z < rawMinZ) rawMinZ = z;
            if (z > rawMaxZ) rawMaxZ = z;
        }

        double spanTheta = rawMaxTheta - rawMinTheta;
        double spanZ = rawMaxZ - rawMinZ;
        if (!double.IsFinite(spanTheta) || !double.IsFinite(spanZ) || !(spanZ > chordTolerance))
        {
            return false;
        }

        if (isClosedCircumference)
        {
            if (Math.Abs(spanTheta - CylinderDemandWholePilot.TwoPi) > angTol)
            {
                return false;
            }

            outThetaMin = rawMinTheta;
            outThetaMax = rawMinTheta + CylinderDemandWholePilot.TwoPi;
            for (int i = 0; i < outerTz.Count; i++)
            {
                (double th, double z) = outerTz[i];
                if (Math.Abs(th - rawMinTheta) <= angTol) th = outThetaMin;
                else if (Math.Abs(th - rawMaxTheta) <= angTol) th = outThetaMax;
                outerTz[i] = (th, z);
            }
        }
        else
        {
            if (spanTheta <= angTol || spanTheta >= CylinderDemandWholePilot.TwoPi - angTol)
            {
                return false;
            }

            double geomMid = 0.5 * (rawMinTheta + rawMaxTheta);
            double midNorm = geomMid - (CylinderDemandWholePilot.TwoPi * Math.Round(geomMid / CylinderDemandWholePilot.TwoPi));
            if (midNorm <= -Math.PI + 1e-12)
            {
                midNorm += CylinderDemandWholePilot.TwoPi;
            }

            double shift = Math.Round((midNorm - geomMid) / CylinderDemandWholePilot.TwoPi) * CylinderDemandWholePilot.TwoPi;
            if (shift != 0.0)
            {
                for (int i = 0; i < outerTz.Count; i++)
                {
                    outerTz[i] = (outerTz[i].Theta + shift, outerTz[i].Z);
                }
            }

            outThetaMin = rawMinTheta + shift;
            outThetaMax = rawMaxTheta + shift;
        }

        outAxialMin = rawMinZ;
        outAxialMax = rawMaxZ;

        var outerSzList = new (double S, double Z)[outerTz.Count];
        for (int i = 0; i < outerTz.Count; i++)
        {
            outerSzList[i] = (radius * outerTz[i].Theta, outerTz[i].Z);
        }

        double outerArea = ConformalPolygonClip2D.ComputeSignedArea2D(outerSzList);
        if (!double.IsFinite(outerArea) || Math.Abs(outerArea) <= 1e-14 * physDiagEst * physDiagEst)
        {
            return false;
        }

        if (outerArea < 0.0)
        {
            Array.Reverse(outerSzList);
        }

        double outerAbsArea = Math.Abs(outerArea);
        double totalHoleAbsArea = 0.0;
        var holesList = new List<(double S, double Z)[]>();
        double midOuterTheta = 0.5 * (outThetaMin + outThetaMax);

        for (int li = 0; li < face.Loops.Count; li++)
        {
            BrepLoop loop = face.Loops[li];
            if (loop.LoopType != BrepLoopType.Inner)
            {
                continue;
            }

            if (!TrySampleRawLoopUv(loop, out List<Point2d> holeRawUv) || holeRawUv.Count < 3)
            {
                return false;
            }

            double holeAnchor;
            if (isClosedCircumference)
            {
                double hAng0 = axis0IsAngular ? holeRawUv[0].X : holeRawUv[0].Y;
                double frac = Math.Clamp((hAng0 - angDom.Min) / angDom.Length, 0.0, 1.0);
                holeAnchor = thetaAtAng1 >= thetaAtAng0
                    ? outThetaMin + (frac * CylinderDemandWholePilot.TwoPi)
                    : outThetaMax - (frac * CylinderDemandWholePilot.TwoPi);
            }
            else
            {
                holeAnchor = midOuterTheta;
            }

            if (!TryUnwrapLoopThetaZ(holeRawUv, holeAnchor, out List<(double Theta, double Z)> holeTz))
            {
                return false;
            }

            var holeSz = new (double S, double Z)[holeTz.Count];
            for (int i = 0; i < holeTz.Count; i++)
            {
                (double th, double z) = holeTz[i];
                if (isClosedCircumference && (th <= outThetaMin + angTol || th >= outThetaMax - angTol))
                {
                    return false;
                }

                holeSz[i] = (radius * th, z);
            }

            double holeArea = ConformalPolygonClip2D.ComputeSignedArea2D(holeSz);
            if (!double.IsFinite(holeArea) || Math.Abs(holeArea) <= 1e-14 * physDiagEst * physDiagEst)
            {
                return false;
            }

            if (holeArea > 0.0)
            {
                Array.Reverse(holeSz);
            }

            totalHoleAbsArea += Math.Abs(holeArea);
            holesList.Add(holeSz);
        }

        if (!(outerAbsArea > totalHoleAbsArea))
        {
            return false;
        }

        outerLoopSz = outerSzList;
        holeLoopsSz = holesList.Count == 0 ? Array.Empty<(double S, double Z)[]>() : holesList.ToArray();
        return true;
    }

    internal static bool TryProjectWorldPoint(
        CylinderMappingFrame frame,
        double expectedRadius,
        double radialTolerance,
        Point3d p,
        out double rawTheta,
        out double axialMm)
    {
        rawTheta = 0.0;
        axialMm = 0.0;
        if (!p.IsValid || !double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z))
        {
            return false;
        }

        double dx = p.X - frame.CenterX;
        double dy = p.Y - frame.CenterY;
        double dz = p.Z - frame.CenterZ;
        double lx = (dx * frame.XcX) + (dy * frame.XcY) + (dz * frame.XcZ);
        double ly = (dx * frame.YcX) + (dy * frame.YcY) + (dz * frame.YcZ);
        double r = Math.Sqrt((lx * lx) + (ly * ly));
        if (!double.IsFinite(r) || Math.Abs(r - expectedRadius) > radialTolerance)
        {
            return false;
        }

        rawTheta = Math.Atan2(ly, lx);
        axialMm = ((dx * frame.AxisX) + (dy * frame.AxisY) + (dz * frame.AxisZ)) - frame.AxialOriginZ;
        return double.IsFinite(rawTheta) && double.IsFinite(axialMm);
    }

}
