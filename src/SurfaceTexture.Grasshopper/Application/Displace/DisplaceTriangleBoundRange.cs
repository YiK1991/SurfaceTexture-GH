using System;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Degree-2 Bernstein plane residual range bound for barycentric coverage.</summary>
internal static class DisplaceTriangleBoundRange
{
    internal static bool TryPlaneResidualRange(DisplaceTriangleBoundSolver.BoundState s, 
            int plane,
            long cellX,
            long cellY,
            DisplaceQuality.CoveragePoint[] polygon,
            int polygonCount,
            SpatialProjectionBranchSigns branch,
            out double minimumResidual,
            out double maximumResidual)
        {
            minimumResidual = double.PositiveInfinity;
            maximumResidual = double.NegativeInfinity;
            if (polygon is null || polygonCount < 3 || polygonCount > polygon.Length)
            {
                s.LocalFailure = "PlaneCellPolygonInvalid";
                return false;
            }

            double cellU0 = ((double)cellX + 0.5) / s.CoverageWidth;
            double cellU1 = cellU0 + (1.0 / s.CoverageWidth);
            double cellV0 = ((double)cellY + 0.5) / s.CoverageHeight;
            double cellV1 = cellV0 + (1.0 / s.CoverageHeight);
            if (!double.IsFinite(cellU0) || !double.IsFinite(cellU1) || cellU1 <= cellU0 ||
                !double.IsFinite(cellV0) || !double.IsFinite(cellV1) || cellV1 <= cellV0)
            {
                s.LocalFailure = "PlaneCellCoordinateUnresolvable";
                return false;
            }

            bool samplePlane(double u, double v, out double sample)
            {
                s.TotalFieldEvaluationCount = checked(s.TotalFieldEvaluationCount + 1L);
                double uxy = plane == 0 ? u : 0.0;
                double vxy = plane == 0 ? v : 0.0;
                double uxz = plane == 1 ? u : 0.0;
                double vxz = plane == 1 ? v : 0.0;
                double uyz = plane == 2 ? u : 0.0;
                double vyz = plane == 2 ? v : 0.0;
                var coordinates = new SpatialProjectionCoordinates(
                    uxy, vxy, uxz, vxz, uyz, vyz,
                    plane == 2 ? 1.0 : 0.0,
                    plane == 1 ? 1.0 : 0.0,
                    plane == 0 ? 1.0 : 0.0);
                return s.ProcessedField.TrySample(coordinates, out sample) &&
                    double.IsFinite(sample) && sample >= 0.0 && sample <= 1.0;
            }

            if (!samplePlane(cellU0, cellV0, out double s00) ||
                !samplePlane(cellU1, cellV0, out double s10) ||
                !samplePlane(cellU0, cellV1, out double s01) ||
                !samplePlane(cellU1, cellV1, out double s11))
            {
                s.LocalFailure = "PlaneCellCornerSampleFailed";
                return false;
            }

            double duCell = cellU1 - cellU0;
            double dvCell = cellV1 - cellV0;
            double coefficientU = s10 - s00;
            double coefficientV = s01 - s00;
            double coefficientUv = s11 - s10 - s01 + s00;

            double SampleAt(double normalizedU, double normalizedV) =>
                s00 + (coefficientU * normalizedU) + (coefficientV * normalizedV) +
                (coefficientUv * normalizedU * normalizedV);

            double minimumPlaneU = double.PositiveInfinity;
            double maximumPlaneU = double.NegativeInfinity;
            double minimumPlaneV = double.PositiveInfinity;
            double maximumPlaneV = double.NegativeInfinity;
            double minimumBranchNormal = double.PositiveInfinity;
            double maximumBranchNormal = double.NegativeInfinity;
            double sampleMinimum = double.PositiveInfinity;
            double sampleMaximum = double.NegativeInfinity;
            int branchNormalComponent = plane == 0 ? 2 : plane == 1 ? 1 : 0;
            for (int index = 0; index < polygonCount; index++)
            {
                double u = DisplaceTriangleBoundSolver.CoordinateValue(polygon[index], plane == 0 ? 3 : plane == 1 ? 5 : 7);
                double v = DisplaceTriangleBoundSolver.CoordinateValue(polygon[index], plane == 0 ? 4 : plane == 1 ? 6 : 8);
                double branchNormal = DisplaceTriangleBoundSolver.CoordinateValue(polygon[index], branchNormalComponent);
                minimumPlaneU = Math.Min(minimumPlaneU, u);
                maximumPlaneU = Math.Max(maximumPlaneU, u);
                minimumPlaneV = Math.Min(minimumPlaneV, v);
                maximumPlaneV = Math.Max(maximumPlaneV, v);
                minimumBranchNormal = Math.Min(minimumBranchNormal, branchNormal);
                maximumBranchNormal = Math.Max(maximumBranchNormal, branchNormal);
            }

            double totalSampleAllowance = Math.Abs(s.Height) == 0.0
                ? 0.0
                : Math.Min(1.0, s.NumericalMargin / Math.Abs(s.Height));
            // A normalized image changes by at most one per adjacent texel. Reserve one half of
            // the sample allowance for U/V chart rounding (one quarter per axis), and the other
            // half for the bilinear range arithmetic below; this bound is independent of image data.
            double chartUAllowance = totalSampleAllowance / (4.0 * s.Width);
            double chartVAllowance = totalSampleAllowance / (4.0 * s.TextureHeight);
            double sampleRangeAllowance = totalSampleAllowance * 0.5;
            bool useCoarseRange = s.CoarseSampleMinimums is not null && s.CoarseSampleMaximums is not null;
            if (useCoarseRange &&
                DisplacePartitionMath.TryCoverageCellRange(minimumPlaneU - chartUAllowance, maximumPlaneU + chartUAllowance,
                    s.Width, out long localFirstX, out long localLastX) &&
                localFirstX == localLastX &&
                DisplacePartitionMath.TryCoverageCellRange(minimumPlaneV - chartVAllowance, maximumPlaneV + chartVAllowance,
                    s.TextureHeight, out long localFirstY, out long localLastY) &&
                localFirstY == localLastY)
            {
                // Inside one source bilinear cell, use its exact corner samples. The coarse range
                // includes neighboring source samples and therefore cannot converge as the polygon shrinks.
                // This argument covers only single-cell polygons; the boundary-spanning counterexample means
                // general convergence is not established by this branch.
                cellU0 = ((double)localFirstX + 0.5) / s.Width;
                cellU1 = cellU0 + (1.0 / s.Width);
                cellV0 = ((double)localFirstY + 0.5) / s.TextureHeight;
                cellV1 = cellV0 + (1.0 / s.TextureHeight);

                if (!double.IsFinite(cellU0) || !double.IsFinite(cellU1) || cellU1 <= cellU0 ||
                    !double.IsFinite(cellV0) || !double.IsFinite(cellV1) || cellV1 <= cellV0 ||
                    !samplePlane(cellU0, cellV0, out s00) ||
                    !samplePlane(cellU1, cellV0, out s10) ||
                    !samplePlane(cellU0, cellV1, out s01) ||
                    !samplePlane(cellU1, cellV1, out s11))
                {
                    s.LocalFailure = "PlaneCellCornerSampleFailed";
                    return false;
                }

                duCell = cellU1 - cellU0;
                dvCell = cellV1 - cellV0;
                coefficientU = s10 - s00;
                coefficientV = s01 - s00;
                coefficientUv = s11 - s10 - s01 + s00;
                useCoarseRange = false;
            }

            if (!double.IsFinite(totalSampleAllowance) || totalSampleAllowance < 0.0 ||
                !double.IsFinite(chartUAllowance) || !double.IsFinite(chartVAllowance) ||
                (!useCoarseRange &&
                 (minimumPlaneU < cellU0 - chartUAllowance || maximumPlaneU > cellU1 + chartUAllowance ||
                  minimumPlaneV < cellV0 - chartVAllowance || maximumPlaneV > cellV1 + chartVAllowance)))
            {
                s.LocalFailure = "PlaneCellChartOutsideNumericalAllowance:" +
                    plane.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" +
                    cellX.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" +
                    cellY.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                    ":u=" + minimumPlaneU.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                    maximumPlaneU.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "/" +
                    cellU0.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                    cellU1.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "/" +
                    chartUAllowance.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                    ":v=" + minimumPlaneV.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                    maximumPlaneV.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "/" +
                    cellV0.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                    cellV1.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "/" +
                    chartVAllowance.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                    ":normal=" + minimumBranchNormal.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                    maximumBranchNormal.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
                return false;
            }

            if (useCoarseRange &&
                s.CoarseSampleMinimums is not null && s.CoarseSampleMaximums is not null)
            {
                if (!DisplacePartitionMath.TryGetCoarseCoverageRange(s.CoarseSampleMinimums, s.CoarseSampleMaximums,
                        s.CoverageWidth, s.CoverageHeight,
                        minimumPlaneU - chartUAllowance, maximumPlaneU + chartUAllowance,
                        minimumPlaneV - chartVAllowance, maximumPlaneV + chartVAllowance,
                        out sampleMinimum, out sampleMaximum))
                {
                    s.LocalFailure ??= "CoarseCoverageChartRangeNotQualified";
                    return false;
                }

                if (!double.IsFinite(sampleMinimum) || !double.IsFinite(sampleMaximum) ||
                    sampleMinimum > sampleMaximum)
                {
                    s.LocalFailure = "CoarseCoverageTextureRangeNotQualified";
                    return false;
                }

                double coarseNeutralBasis = s.Neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
                double firstDisplacement = s.Height * (sampleMinimum - coarseNeutralBasis);
                double secondDisplacement = s.Height * (sampleMaximum - coarseNeutralBasis);
                double minimumDisplacement = Math.BitDecrement(
                    Math.Min(firstDisplacement, secondDisplacement));
                double maximumDisplacement = Math.BitIncrement(
                    Math.Max(firstDisplacement, secondDisplacement));
                double minimumLinearTarget = double.PositiveInfinity;
                double maximumLinearTarget = double.NegativeInfinity;
                for (int index = 0; index < polygonCount; index++)
                {
                    double target = DisplaceTriangleBoundSolver.LinearTarget(s, polygon[index]);
                    minimumLinearTarget = Math.Min(minimumLinearTarget, target);
                    maximumLinearTarget = Math.Max(maximumLinearTarget, target);
                }

                minimumResidual = DisplaceTriangleBoundSolver.SubtractLower(minimumDisplacement, maximumLinearTarget);
                maximumResidual = DisplaceTriangleBoundSolver.SubtractUpper(maximumDisplacement, minimumLinearTarget);
                if (!double.IsFinite(minimumResidual) || !double.IsFinite(maximumResidual) ||
                    minimumResidual > maximumResidual)
                {
                    s.LocalFailure = "CoarseCoverageResidualRangeNotQualified";
                    return false;
                }

                return true;
            }

            for (int index = 0; index < polygonCount; index++)
            {
                double u = DisplaceTriangleBoundSolver.CoordinateValue(polygon[index], plane == 0 ? 3 : plane == 1 ? 5 : 7);
                double v = DisplaceTriangleBoundSolver.CoordinateValue(polygon[index], plane == 0 ? 4 : plane == 1 ? 6 : 8);
                double normalizedU = (u - cellU0) / duCell;
                double normalizedV = (v - cellV0) / dvCell;
                double sample = SampleAt(normalizedU, normalizedV);
                if (!double.IsFinite(sample))
                {
                    s.LocalFailure = "PlaneCellSampleNonFinite";
                    return false;
                }

                sampleMinimum = Math.Min(sampleMinimum, sample);
                sampleMaximum = Math.Max(sampleMaximum, sample);

                int nextIndex = index + 1 == polygonCount ? 0 : index + 1;
                double nextU = DisplaceTriangleBoundSolver.CoordinateValue(polygon[nextIndex], plane == 0 ? 3 : plane == 1 ? 5 : 7);
                double nextV = DisplaceTriangleBoundSolver.CoordinateValue(polygon[nextIndex], plane == 0 ? 4 : plane == 1 ? 6 : 8);
                double nextNormalizedU = (nextU - cellU0) / duCell;
                double nextNormalizedV = (nextV - cellV0) / dvCell;
                double deltaU = nextNormalizedU - normalizedU;
                double deltaV = nextNormalizedV - normalizedV;
                double quadratic = coefficientUv * deltaU * deltaV;
                if (quadratic == 0.0)
                {
                    continue;
                }

                double linear = (coefficientU * deltaU) + (coefficientV * deltaV) +
                    (coefficientUv * ((normalizedU * deltaV) + (normalizedV * deltaU)));
                double stationary = -linear / (2.0 * quadratic);
                if (stationary > 0.0 && stationary < 1.0)
                {
                    double sampleAtStationary = SampleAt(
                        normalizedU + (stationary * deltaU),
                        normalizedV + (stationary * deltaV));
                    if (!double.IsFinite(sampleAtStationary))
                    {
                        s.LocalFailure = "PlaneCellStationarySampleNonFinite";
                        return false;
                    }

                    sampleMinimum = Math.Min(sampleMinimum, sampleAtStationary);
                    sampleMaximum = Math.Max(sampleMaximum, sampleAtStationary);
                }
            }

            double neutralBasis = s.Neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
            bool TryResidual(DisplaceQuality.CoveragePoint point, out double residual)
            {
                residual = 0.0;
                double u = DisplaceTriangleBoundSolver.CoordinateValue(point, plane == 0 ? 3 : plane == 1 ? 5 : 7);
                double v = DisplaceTriangleBoundSolver.CoordinateValue(point, plane == 0 ? 4 : plane == 1 ? 6 : 8);
                double sample = SampleAt((u - cellU0) / duCell, (v - cellV0) / dvCell);
                double displaced = s.Height * (sample - neutralBasis);
                residual = displaced - DisplaceTriangleBoundSolver.LinearTarget(s, point);
                return double.IsFinite(sample) && double.IsFinite(displaced) && double.IsFinite(residual);
            }

            // On this sign-and-sampler-cell piece, each projected sample is bilinear in two
            // affine barycentric coordinates and the candidate Mesh interpolant is affine.
            // Their difference is therefore quadratic. Its degree-two Bernstein coefficients
            // bound it over each fan triangle without assuming a global image gradient; adjacent
            // cell closures are both bounded, so derivative jumps at texel seams remain included.
            double pieceMinimum = double.PositiveInfinity;
            double pieceMaximum = double.NegativeInfinity;
            for (int triangle = 1; triangle + 1 < polygonCount; triangle++)
            {
                DisplaceQuality.CoveragePoint first = polygon[0];
                DisplaceQuality.CoveragePoint second = polygon[triangle];
                DisplaceQuality.CoveragePoint third = polygon[triangle + 1];
                if (!TryResidual(first, out double firstResidual) ||
                    !TryResidual(second, out double secondResidual) ||
                    !TryResidual(third, out double thirdResidual) ||
                    !DisplaceTriangleBoundSolver.TryMake(s, (first.LambdaA + second.LambdaA) * 0.5,
                        (first.LambdaB + second.LambdaB) * 0.5,
                        (first.LambdaC + second.LambdaC) * 0.5, branch,
                        out DisplaceQuality.CoveragePoint firstSecondMidpoint) ||
                    !DisplaceTriangleBoundSolver.TryMake(s, (second.LambdaA + third.LambdaA) * 0.5,
                        (second.LambdaB + third.LambdaB) * 0.5,
                        (second.LambdaC + third.LambdaC) * 0.5, branch,
                        out DisplaceQuality.CoveragePoint secondThirdMidpoint) ||
                    !DisplaceTriangleBoundSolver.TryMake(s, (third.LambdaA + first.LambdaA) * 0.5,
                        (third.LambdaB + first.LambdaB) * 0.5,
                        (third.LambdaC + first.LambdaC) * 0.5, branch,
                        out DisplaceQuality.CoveragePoint thirdFirstMidpoint) ||
                    !TryResidual(firstSecondMidpoint, out double firstSecondResidual) ||
                    !TryResidual(secondThirdMidpoint, out double secondThirdResidual) ||
                    !TryResidual(thirdFirstMidpoint, out double thirdFirstResidual))
                {
                    s.LocalFailure = "BarycentricPieceResidualEvaluationFailed";
                    return false;
                }

                double firstSecondLow = DisplaceTriangleBoundSolver.SubtractLower(
                    DisplaceTriangleBoundSolver.MultiplyLower(firstSecondResidual, 2.0),
                    DisplaceTriangleBoundSolver.MultiplyUpper(DisplaceTriangleBoundSolver.AddUpper(firstResidual, secondResidual), 0.5));
                double firstSecondHigh = DisplaceTriangleBoundSolver.SubtractUpper(
                    DisplaceTriangleBoundSolver.MultiplyUpper(firstSecondResidual, 2.0),
                    DisplaceTriangleBoundSolver.MultiplyLower(DisplaceTriangleBoundSolver.AddLower(firstResidual, secondResidual), 0.5));
                double secondThirdLow = DisplaceTriangleBoundSolver.SubtractLower(
                    DisplaceTriangleBoundSolver.MultiplyLower(secondThirdResidual, 2.0),
                    DisplaceTriangleBoundSolver.MultiplyUpper(DisplaceTriangleBoundSolver.AddUpper(secondResidual, thirdResidual), 0.5));
                double secondThirdHigh = DisplaceTriangleBoundSolver.SubtractUpper(
                    DisplaceTriangleBoundSolver.MultiplyUpper(secondThirdResidual, 2.0),
                    DisplaceTriangleBoundSolver.MultiplyLower(DisplaceTriangleBoundSolver.AddLower(secondResidual, thirdResidual), 0.5));
                double thirdFirstLow = DisplaceTriangleBoundSolver.SubtractLower(
                    DisplaceTriangleBoundSolver.MultiplyLower(thirdFirstResidual, 2.0),
                    DisplaceTriangleBoundSolver.MultiplyUpper(DisplaceTriangleBoundSolver.AddUpper(thirdResidual, firstResidual), 0.5));
                double thirdFirstHigh = DisplaceTriangleBoundSolver.SubtractUpper(
                    DisplaceTriangleBoundSolver.MultiplyUpper(thirdFirstResidual, 2.0),
                    DisplaceTriangleBoundSolver.MultiplyLower(DisplaceTriangleBoundSolver.AddLower(thirdResidual, firstResidual), 0.5));

                pieceMinimum = Math.Min(pieceMinimum, Math.Min(
                    Math.Min(Math.BitDecrement(firstResidual), Math.BitDecrement(secondResidual)),
                    Math.Min(Math.BitDecrement(thirdResidual),
                        Math.Min(firstSecondLow, Math.Min(secondThirdLow, thirdFirstLow)))));
                pieceMaximum = Math.Max(pieceMaximum, Math.Max(
                    Math.Max(Math.BitIncrement(firstResidual), Math.BitIncrement(secondResidual)),
                    Math.Max(Math.BitIncrement(thirdResidual),
                        Math.Max(firstSecondHigh, Math.Max(secondThirdHigh, thirdFirstHigh)))));
            }

            if (!double.IsFinite(pieceMinimum) || !double.IsFinite(pieceMaximum) ||
                pieceMinimum > pieceMaximum)
            {
                s.LocalFailure = "BarycentricPieceResidualRangeFailed";
                return false;
            }

            if (!double.IsFinite(sampleMinimum) || !double.IsFinite(sampleMaximum) ||
                sampleMinimum > sampleMaximum)
            {
                s.LocalFailure = "PlaneCellRangeNonFinite";
                return false;
            }

            if (sampleMinimum < 0.0 || sampleMaximum > 1.0)
            {
                if (!double.IsFinite(sampleRangeAllowance) || sampleRangeAllowance < 0.0 ||
                    sampleMinimum < -sampleRangeAllowance || sampleMaximum > 1.0 + sampleRangeAllowance)
                {
                    s.LocalFailure = "PlaneCellRangeOutsideNumericalAllowance:" +
                        plane.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" +
                        cellX.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" +
                        cellY.ToString(System.Globalization.CultureInfo.InvariantCulture) + ":" +
                        sampleMinimum.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                        sampleMaximum.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                        sampleRangeAllowance.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                        ":u=" + minimumPlaneU.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                        maximumPlaneU.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "/" +
                        cellU0.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                        cellU1.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                        ":v=" + minimumPlaneV.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                        maximumPlaneV.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "/" +
                        cellV0.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                        cellV1.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                        ":normal=" + minimumBranchNormal.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + "," +
                        maximumBranchNormal.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
                    return false;
                }

                sampleMinimum = Math.Clamp(sampleMinimum, 0.0, 1.0);
                sampleMaximum = Math.Clamp(sampleMaximum, sampleMinimum, 1.0);
            }

            minimumResidual = pieceMinimum;
            maximumResidual = pieceMaximum;
            return true;
        }
}
