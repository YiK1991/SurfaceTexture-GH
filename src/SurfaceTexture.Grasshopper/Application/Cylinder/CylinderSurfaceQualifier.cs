using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Qualifies analytical right circular cylinder domains from Rhino surfaces and Brep faces.</summary>
internal static class CylinderSurfaceQualifier
{
    internal const int ParameterSampleSteps = 16;
    internal const int GridCheckSteps = 4;

    internal static bool TryQualifyAndBuildDomain(
        Surface surface,
        GeometrySourceSide actualSide,
        in SpatialProjectionPlacement placement,
        PreparedGeometryItem prepared,
        out CylinderDemandWholePilot.CylinderSourceDomain? domain) =>
        TryQualifyAndBuildDomain(surface, actualSide, placement, prepared, sourceFace: null, out domain, sourceFaceIndex: 0);

    internal static bool TryQualifyAndBuildDomain(
        Surface surface,
        GeometrySourceSide actualSide,
        in SpatialProjectionPlacement placement,
        PreparedGeometryItem prepared,
        BrepFace? sourceFace,
        out CylinderDemandWholePilot.CylinderSourceDomain? domain,
        int sourceFaceIndex = 0,
        bool allowNonCommensurate = false)
    {
        domain = null;
        double tol = prepared.DocumentSettings.AbsoluteTolerance;
        bool closed0 = surface.IsClosed(0);
        bool closed1 = surface.IsClosed(1);
        if (!surface.IsValid || (closed0 && closed1))
        {
            return false;
        }

        bool surfaceIsClosedCircumference = closed0 || closed1;
        bool isTrimmed = sourceFace is not null && !sourceFace.IsSurface;
        bool hasSeamTrims = false;
        if (isTrimmed)
        {
            BrepLoop? outerLoop = sourceFace!.OuterLoop;
            if (outerLoop is null || !outerLoop.IsValid || outerLoop.Trims.Count == 0 || sourceFace.Loops.Count == 0)
            {
                return false;
            }

            bool foundOuter = false;
            for (int li = 0; li < sourceFace.Loops.Count; li++)
            {
                BrepLoop loop = sourceFace.Loops[li];
                if (loop is null || !loop.IsValid || loop.Trims.Count == 0)
                {
                    return false;
                }

                if (loop.LoopType == BrepLoopType.Outer)
                {
                    if (foundOuter)
                    {
                        return false;
                    }

                    foundOuter = true;
                    for (int ti = 0; ti < loop.Trims.Count; ti++)
                    {
                        BrepTrim trim = loop.Trims[ti];
                        if (trim is null || !trim.IsValid || trim.TrimType == BrepTrimType.Singular)
                        {
                            return false;
                        }

                        if (trim.TrimType == BrepTrimType.Seam)
                        {
                            hasSeamTrims = true;
                        }
                    }
                }
                else if (loop.LoopType == BrepLoopType.Inner)
                {
                    for (int ti = 0; ti < loop.Trims.Count; ti++)
                    {
                        BrepTrim trim = loop.Trims[ti];
                        if (trim is null || !trim.IsValid ||
                            trim.TrimType == BrepTrimType.Singular ||
                            trim.TrimType == BrepTrimType.Seam)
                        {
                            return false;
                        }
                    }
                }
                else
                {
                    return false;
                }
            }

            if (!foundOuter || (hasSeamTrims && !surfaceIsClosedCircumference))
            {
                return false;
            }
        }

        bool isClosedCircumference = isTrimmed ? hasSeamTrims : surfaceIsClosedCircumference;

        Interval domU = surface.Domain(0);
        Interval domV = surface.Domain(1);
        if (!domU.IsValid || !domV.IsValid ||
            !double.IsFinite(domU.Min) || !double.IsFinite(domU.Max) || !(domU.Length > 0.0) ||
            !double.IsFinite(domV.Min) || !double.IsFinite(domV.Max) || !(domV.Length > 0.0))
        {
            return false;
        }

        if (!surface.TryGetFiniteCylinder(out Cylinder cyl, tol) || !cyl.IsValid || !cyl.IsFinite)
        {
            return false;
        }

        double radius = cyl.Radius;
        double cylHeight = Math.Abs(cyl.Height2 - cyl.Height1);
        if (!double.IsFinite(radius) || !(radius > tol) ||
            !double.IsFinite(cylHeight) || !(cylHeight > tol))
        {
            return false;
        }

        if (!CylinderMappingFrame.TryCreate(
                cyl.Center.X, cyl.Center.Y, cyl.Center.Z,
                cyl.Axis.X, cyl.Axis.Y, cyl.Axis.Z,
                radius,
                isClosedCircumference,
                placement,
                out CylinderMappingFrame? refFrame,
                out _))
        {
            return false;
        }

        double radialTol = Math.Max(tol, 1e-6 * radius);
        double axialTol = Math.Max(tol * 2.0, 1e-6 * Math.Max(1.0, cylHeight));
        double angTol = Math.Max(1e-6, tol / Math.Max(1.0, radius));

        if (!CylinderTrimLoopExtractor.TryProjectWorldPoint(refFrame!, radius, radialTol, surface.PointAt(domU.Min, domV.Min), out _, out double z00) ||
            !CylinderTrimLoopExtractor.TryProjectWorldPoint(refFrame!, radius, radialTol, surface.PointAt(domU.Max, domV.Min), out _, out double z10) ||
            !CylinderTrimLoopExtractor.TryProjectWorldPoint(refFrame!, radius, radialTol, surface.PointAt(domU.Min, domV.Max), out _, out double z01) ||
            !CylinderTrimLoopExtractor.TryProjectWorldPoint(refFrame!, radius, radialTol, surface.PointAt(domU.Max, domV.Max), out _, out double z11))
        {
            return false;
        }

        bool uConstZ = Math.Abs(z10 - z00) <= axialTol && Math.Abs(z11 - z01) <= axialTol &&
                       Math.Abs(z01 - z00) > axialTol;
        bool vConstZ = Math.Abs(z01 - z00) <= axialTol && Math.Abs(z11 - z10) <= axialTol &&
                       Math.Abs(z10 - z00) > axialTol;
        if (uConstZ == vConstZ)
        {
            return false;
        }

        bool axis0IsAngular = uConstZ;
        if ((closed0 && !axis0IsAngular) || (closed1 && axis0IsAngular))
        {
            return false;
        }
        Interval angDom = axis0IsAngular ? domU : domV;
        Interval axDom = axis0IsAngular ? domV : domU;
        double angMidParam = 0.5 * (angDom.Min + angDom.Max);
        double axMidParam = 0.5 * (axDom.Min + axDom.Max);

        // Walk angular parameter monotonically across 16 steps to unwrap without +-pi discontinuity.
        var thetaSamples = new double[ParameterSampleSteps + 1];
        double axialAtMidRef = double.NaN;
        int thetaSign = 0;
        for (int k = 0; k <= ParameterSampleSteps; k++)
        {
            double pAng = angDom.ParameterAt(k / (double)ParameterSampleSteps);
            (double u, double v) = axis0IsAngular ? (pAng, axMidParam) : (axMidParam, pAng);
            if (!CylinderTrimLoopExtractor.TryProjectWorldPoint(refFrame!, radius, radialTol, surface.PointAt(u, v), out double rawTheta, out double axialMm))
            {
                return false;
            }

            if (k == 0)
            {
                axialAtMidRef = axialMm;
                thetaSamples[0] = rawTheta;
            }
            else
            {
                if (Math.Abs(axialMm - axialAtMidRef) > axialTol)
                {
                    return false;
                }

                double unwrapped = CylinderMappingFrame.UnwrapThetaNear(rawTheta, thetaSamples[k - 1]);
                double step = unwrapped - thetaSamples[k - 1];
                int stepSign = Math.Sign(step);
                if (Math.Abs(step) <= 1e-9 || (thetaSign != 0 && stepSign != thetaSign))
                {
                    return false;
                }

                thetaSign = stepSign;
                thetaSamples[k] = unwrapped;
            }
        }

        // Anchor the open arc's geometric midpoint branch cleanly in (-pi, +pi] matching CylinderMappingFrame.TryProjectPoint.
        double rawGeomMid = 0.5 * (thetaSamples[0] + thetaSamples[ParameterSampleSteps]);
        double midNormalized = rawGeomMid - (CylinderDemandWholePilot.TwoPi * Math.Round(rawGeomMid / CylinderDemandWholePilot.TwoPi));
        if (midNormalized <= -Math.PI + 1e-12)
        {
            midNormalized += CylinderDemandWholePilot.TwoPi;
        }

        double branchShift = Math.Round((midNormalized - rawGeomMid) / CylinderDemandWholePilot.TwoPi) * CylinderDemandWholePilot.TwoPi;
        for (int k = 0; k <= ParameterSampleSteps; k++)
        {
            thetaSamples[k] += branchShift;
        }

        double thetaAtAng0 = thetaSamples[0];
        double thetaAtAng1 = thetaSamples[ParameterSampleSteps];
        double thetaMin = Math.Min(thetaAtAng0, thetaAtAng1);
        double thetaMax = Math.Max(thetaAtAng0, thetaAtAng1);
        double thetaSpan = thetaMax - thetaMin;
        if (isClosedCircumference)
        {
            if (!double.IsFinite(thetaSpan) || Math.Abs(thetaSpan - CylinderDemandWholePilot.TwoPi) > angTol)
            {
                return false;
            }

            thetaMin = -Math.PI;
            thetaMax = Math.PI;
        }
        else if (surfaceIsClosedCircumference)
        {
            if (!double.IsFinite(thetaSpan) || Math.Abs(thetaSpan - CylinderDemandWholePilot.TwoPi) > angTol)
            {
                return false;
            }
        }
        else if (!double.IsFinite(thetaSpan) || thetaSpan <= angTol || thetaSpan >= CylinderDemandWholePilot.TwoPi - angTol)
        {
            return false;
        }

        // Walk axial parameter monotonically across 16 steps.
        var axialSamples = new double[ParameterSampleSteps + 1];
        double thetaAtMidRef = double.NaN;
        int axialSign = 0;
        for (int k = 0; k <= ParameterSampleSteps; k++)
        {
            double pAx = axDom.ParameterAt(k / (double)ParameterSampleSteps);
            (double u, double v) = axis0IsAngular ? (angMidParam, pAx) : (pAx, angMidParam);
            if (!CylinderTrimLoopExtractor.TryProjectWorldPoint(refFrame!, radius, radialTol, surface.PointAt(u, v), out double rawTheta, out double axialMm))
            {
                return false;
            }

            double unwrappedTheta = CylinderMappingFrame.UnwrapThetaNear(rawTheta, midNormalized);
            if (k == 0)
            {
                thetaAtMidRef = unwrappedTheta;
                axialSamples[0] = axialMm;
            }
            else
            {
                if (Math.Abs(unwrappedTheta - thetaAtMidRef) > angTol)
                {
                    return false;
                }

                double step = axialMm - axialSamples[k - 1];
                int stepSign = Math.Sign(step);
                if (Math.Abs(step) <= 1e-9 || (axialSign != 0 && stepSign != axialSign))
                {
                    return false;
                }

                axialSign = stepSign;
                axialSamples[k] = axialMm;
            }
        }

        double axialAtAx0 = axialSamples[0];
        double axialAtAx1 = axialSamples[ParameterSampleSteps];
        double axialMin = Math.Min(axialAtAx0, axialAtAx1);
        double axialMax = Math.Max(axialAtAx0, axialAtAx1);
        double axialSpan = axialMax - axialMin;
        if (!double.IsFinite(axialSpan) || axialSpan <= tol ||
            axialSpan > cylHeight + axialTol)
        {
            return false;
        }

        // Check native TryEvaluateNative consistency, cylinder surface fidelity, and inward/outward orientation across 5x5 grid.
        bool? inwardNormal = null;
        int nativeEvaluatedCount = 0;
        double expectedCenterTheta = 0.5 * (thetaMin + thetaMax);

        bool TryCheckNativeSample(double u, double v, Point3d surfacePt, double theta)
        {
            if (!surfacePt.IsValid ||
                !prepared.TryEvaluateNative(sourceFaceIndex, actualSide, new Point2d(u, v), out GeometrySourceEvaluation eval) ||
                eval.SourceFaceIndex != sourceFaceIndex ||
                eval.Side != actualSide ||
                eval.Point.DistanceTo(surfacePt) > tol)
            {
                return false;
            }

            double ct = Math.Cos(theta);
            double st = Math.Sin(theta);
            var radialOut = new Vector3d(
                (ct * refFrame!.XcX) + (st * refFrame.YcX),
                (ct * refFrame.XcY) + (st * refFrame.YcY),
                (ct * refFrame.XcZ) + (st * refFrame.YcZ));
            Vector3d nEval = eval.Normal;
            if (!nEval.Unitize())
            {
                return false;
            }

            double dot = nEval * radialOut;
            bool sampleInward;
            if (dot >= 1.0 - 1e-5)
            {
                sampleInward = false;
            }
            else if (dot <= -1.0 + 1e-5)
            {
                sampleInward = true;
            }
            else
            {
                return false;
            }

            if (inwardNormal is null)
            {
                inwardNormal = sampleInward;
            }
            else if (inwardNormal.Value != sampleInward)
            {
                return false;
            }

            nativeEvaluatedCount++;
            return true;
        }

        for (int iu = 0; iu <= GridCheckSteps; iu++)
        {
            double u = domU.ParameterAt(iu / (double)GridCheckSteps);
            for (int iv = 0; iv <= GridCheckSteps; iv++)
            {
                double v = domV.ParameterAt(iv / (double)GridCheckSteps);
                Point3d surfacePt = surface.PointAt(u, v);
                if (!surfacePt.IsValid ||
                    !CylinderTrimLoopExtractor.TryProjectWorldPoint(refFrame!, radius, radialTol, surfacePt, out double rawTheta, out double axialMm))
                {
                    return false;
                }

                double theta = CylinderMappingFrame.UnwrapThetaNear(rawTheta, expectedCenterTheta);
                if (theta < thetaMin - angTol || theta > thetaMax + angTol ||
                    axialMm < axialMin - axialTol || axialMm > axialMax + axialTol)
                {
                    return false;
                }

                if (isTrimmed &&
                    sourceFace!.IsPointOnFace(u, v, tol) is not (PointFaceRelation.Interior or PointFaceRelation.Boundary))
                {
                    continue;
                }

                if (!TryCheckNativeSample(u, v, surfacePt, theta))
                {
                    return false;
                }
            }
        }

        if (isTrimmed && nativeEvaluatedCount == 0 &&
            prepared.SourceEvaluationMap?.SurfaceParameterByMeshVertex is { Count: > 0 } fallbackUvs)
        {
            int step = Math.Max(1, fallbackUvs.Count / 8);
            for (int idx = 0; idx < fallbackUvs.Count && nativeEvaluatedCount < 8; idx += step)
            {
                Point2d uv = fallbackUvs[idx];
                if (!BrepSourceEvaluationMap.TryProjectInto(domU, uv.X, out double pu) ||
                    !BrepSourceEvaluationMap.TryProjectInto(domV, uv.Y, out double pv) ||
                    sourceFace!.IsPointOnFace(pu, pv, tol) is not (PointFaceRelation.Interior or PointFaceRelation.Boundary))
                {
                    continue;
                }

                Point3d surfacePt = surface.PointAt(pu, pv);
                if (!surfacePt.IsValid ||
                    !CylinderTrimLoopExtractor.TryProjectWorldPoint(refFrame!, radius, radialTol, surfacePt, out double rawTheta, out _))
                {
                    return false;
                }

                double theta = CylinderMappingFrame.UnwrapThetaNear(rawTheta, expectedCenterTheta);
                if (!TryCheckNativeSample(pu, pv, surfacePt, theta))
                {
                    return false;
                }
            }
        }

        if (inwardNormal is null || nativeEvaluatedCount == 0)
        {
            return false;
        }

        // Detect whether parameter->(theta, axialMm) is strictly affine linear (RevSurface / ArcCurve SumSurface)
        // vs nonlinear rational NURBS parameterization.
        double linAngTol = Math.Max(1e-7, tol / Math.Max(1.0, radius));
        double linAxTol = Math.Max(1e-7, tol);
        bool isLinearUv = true;
        for (int k = 0; k <= ParameterSampleSteps && isLinearUv; k++)
        {
            double frac = k / (double)ParameterSampleSteps;
            double expectedTheta = thetaAtAng0 + (frac * (thetaAtAng1 - thetaAtAng0));
            double expectedAxial = axialAtAx0 + (frac * (axialAtAx1 - axialAtAx0));
            if (Math.Abs(thetaSamples[k] - expectedTheta) > linAngTol ||
                Math.Abs(axialSamples[k] - expectedAxial) > linAxTol)
            {
                isLinearUv = false;
            }
        }

        if (isLinearUv)
        {
            double midExpectedAx = 0.5 * (axialAtAx0 + axialAtAx1);
            for (int k = 0; k <= GridCheckSteps && isLinearUv; k++)
            {
                double frac = k / (double)GridCheckSteps;
                double pAng = angDom.ParameterAt(frac);
                (double u, double v) = axis0IsAngular ? (pAng, axDom.Min) : (axDom.Min, pAng);
                double expectedLinTheta = thetaAtAng0 + (frac * (thetaAtAng1 - thetaAtAng0));
                if (!CylinderTrimLoopExtractor.TryProjectWorldPoint(refFrame!, radius, radialTol, surface.PointAt(u, v), out double rt, out double ax) ||
                    Math.Abs(CylinderMappingFrame.UnwrapThetaNear(rt, expectedLinTheta) - expectedLinTheta) > linAngTol ||
                    Math.Abs(ax - axialAtAx0) > axialTol ||
                    !double.IsFinite(midExpectedAx))
                {
                    isLinearUv = false;
                }
            }
        }

        (double S, double Z)[]? trimOuterSz = null;
        (double S, double Z)[][]? trimHolesSz = null;
        if (isTrimmed)
        {
            if (!CylinderTrimLoopExtractor.TryExtractCylinderTrimLoopsSz(
                    sourceFace!,
                    surface,
                    axis0IsAngular,
                    angDom,
                    axDom,
                    refFrame!,
                    radius,
                    radialTol,
                    angTol,
                    tol,
                    cylHeight,
                    isClosedCircumference,
                    thetaAtAng0,
                    thetaAtAng1,
                    out thetaMin,
                    out thetaMax,
                    out axialMin,
                    out axialMax,
                    out trimOuterSz,
                    out trimHolesSz))
            {
                return false;
            }
        }

        if (!CylinderMappingFrame.TryCreate(
                cyl.Center.X, cyl.Center.Y, cyl.Center.Z,
                cyl.Axis.X, cyl.Axis.Y, cyl.Axis.Z,
                radius,
                isClosedCircumference,
                placement,
                out CylinderMappingFrame? finalFrame,
                out _,
                thetaMin: thetaMin,
                thetaMax: thetaMax,
                axialMinMm: axialMin,
                axialMaxMm: axialMax) ||
            finalFrame is null)
        {
            return false;
        }

        if (isClosedCircumference && !allowNonCommensurate && !finalFrame.AssessSeam().IsCommensurate)
        {
            return false;
        }

        domain = new CylinderDemandWholePilot.CylinderSourceDomain(
            actualSide,
            finalFrame,
            inwardNormal.Value,
            thetaMin,
            thetaMax,
            axialMin,
            axialMax,
            domU,
            domV,
            axis0IsAngular,
            isLinearUv,
            thetaAtAng0,
            thetaAtAng1,
            axialAtAx0,
            axialAtAx1,
            isTrimmed,
            surfaceIsClosedCircumference,
            trimOuterSz,
            trimHolesSz);
        return true;
    }

}
