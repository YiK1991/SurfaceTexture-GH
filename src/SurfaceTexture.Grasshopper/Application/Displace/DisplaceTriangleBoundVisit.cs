using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Branch traversal, observation probes and region bounding for barycentric coverage.</summary>
internal static class DisplaceTriangleBoundVisit
{
    internal static bool Observe(DisplaceTriangleBoundSolver.BoundState s, DisplaceQuality.CoveragePoint point, string probe)
        {
            if (!DisplaceTriangleBoundSolver.TryTarget(s, point, out double target))
            {
                s.LocalFailure = "BarycentricWitnessEvaluationFailed";
                return false;
            }

            double interpolant = DisplaceTriangleBoundSolver.LinearTarget(s, point);
            double residual = target - interpolant;
            if (!double.IsFinite(interpolant) || !double.IsFinite(residual))
            {
                s.LocalFailure = "BarycentricWitnessNonFinite";
                return false;
            }

            double absolute = Math.Abs(residual);
            if (absolute > s.MaximumObservedResidual)
            {
                s.MaximumObservedResidual = absolute;
                s.MaximumWitness = new DisplaceSpatialFeatureResult.Witness(
                    s.FaceIndex, s.FacetIdentity, probe, point.SourcePoint,
                    interpolant, target, residual);
            }

            return true;
        }

    internal static bool BoundRegion(DisplaceTriangleBoundSolver.BoundState s, 
            DisplaceQuality.CoveragePoint[] polygon,
            int polygonCount,
            long[] selectedX,
            long[] selectedY,
            SpatialProjectionBranchSigns branch)
        {
            double[] minimumQ = { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity };
            double[] maximumQ = { double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity };
            for (int index = 0; index < polygonCount; index++)
            {
                Vector3d raw = polygon[index].LocalRawNormal;
                double[] values = { raw.X, raw.Y, raw.Z };
                for (int component = 0; component < 3; component++)
                {
                    minimumQ[component] = Math.Min(minimumQ[component], values[component]);
                    maximumQ[component] = Math.Max(maximumQ[component], values[component]);
                }
            }

            if (!DisplaceSpatialFrames.TryComputeNormalPowerWeightIntervals(
                    minimumQ, maximumQ, s.MinimumNormalProjection,
                    out double[] minimumWeights, out double[] maximumWeights, out string? weightFailure))
            {
                s.LocalFailure = weightFailure ?? "NormalBlendBoundNotQualified";
                return false;
            }

            double residualMinimum = 0.0;
            double residualMaximum = 0.0;
            var planeResidualMinimums = new double[3];
            var planeResidualMaximums = new double[3];
            for (int plane = 0; plane < 3; plane++)
            {
                int weightComponent = 2 - plane;
                double componentMaximum = Math.Max(
                    Math.Abs(minimumQ[weightComponent]), Math.Abs(maximumQ[weightComponent]));
                double planeResidualMinimum = 0.0;
                double planeResidualMaximum = 0.0;
                if (componentMaximum > 0.0)
                {
                    if (!DisplaceTriangleBoundRange.TryPlaneResidualRange(s, plane, s.SelectedX[plane], s.SelectedY[plane], polygon, polygonCount,
                            branch, out planeResidualMinimum, out planeResidualMaximum))
                    {
                        s.LocalFailure ??= "PlaneCellRangeFailed";
                        return false;
                    }
                }

                planeResidualMinimums[plane] = planeResidualMinimum;
                planeResidualMaximums[plane] = planeResidualMaximum;

                // The same affine candidate interpolant is subtracted inside each projection term;
                // the normalized weights sum to one, so summing these weighted residual intervals
                // bounds the actual blended residual while retaining per-cell texture correlation.
                double contributionMinimum = DisplaceTriangleBoundSolver.MultiplyLower(
                    planeResidualMinimum,
                    planeResidualMinimum < 0.0
                        ? maximumWeights[weightComponent]
                        : minimumWeights[weightComponent]);
                double contributionMaximum = DisplaceTriangleBoundSolver.MultiplyUpper(
                    planeResidualMaximum,
                    planeResidualMaximum > 0.0
                        ? maximumWeights[weightComponent]
                        : minimumWeights[weightComponent]);
                if (!double.IsFinite(contributionMinimum) || !double.IsFinite(contributionMaximum))
                {
                    s.LocalFailure = "BarycentricPieceWeightedResidualNotFinite";
                    return false;
                }

                residualMinimum = DisplaceTriangleBoundSolver.AddLower(residualMinimum, contributionMinimum);
                residualMaximum = DisplaceTriangleBoundSolver.AddUpper(residualMaximum, contributionMaximum);
            }

            for (int index = 0; index < polygonCount; index++)
            {
                if (!DisplaceTriangleBoundVisit.Observe(s, polygon[index], "BarycentricCellVertex"))
                {
                    return false;
                }
            }

            double lambdaA = 0.0;
            double lambdaB = 0.0;
            double lambdaC = 0.0;
            for (int index = 0; index < polygonCount; index++)
            {
                lambdaA += polygon[index].LambdaA / polygonCount;
                lambdaB += polygon[index].LambdaB / polygonCount;
                lambdaC += polygon[index].LambdaC / polygonCount;
            }

            if (!DisplaceTriangleBoundSolver.TryMake(s, lambdaA, lambdaB, lambdaC, branch, out DisplaceQuality.CoveragePoint centroid) ||
                !DisplaceTriangleBoundVisit.Observe(s, centroid, "BarycentricCellInterior"))
            {
                s.LocalFailure ??= "BarycentricCentroidEvaluationFailed";
                return false;
            }

            double regionUpper = Math.BitIncrement(
                Math.Max(Math.Abs(residualMinimum), Math.Abs(residualMaximum)) + s.NumericalMargin);
            if (!double.IsFinite(regionUpper) || regionUpper < 0.0)
            {
                s.LocalFailure = "BarycentricIntervalBoundFailed";
                return false;
            }

            if (regionUpper > s.MaximumUpperBound)
            {
                static string Format(double value) =>
                    value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
                // The partition assigns a fixed sign to every axis, so this list is expected to be empty; it
                // stays on the row as evidence if a caller ever leaves an axis open again.
                string unpartitionedAxes =
                    (branch.X == 0 ? "X" : string.Empty) +
                    (branch.Y == 0 ? "Y" : string.Empty) +
                    (branch.Z == 0 ? "Z" : string.Empty);
                s.MaximumUpperBound = regionUpper;
                s.MaximumBoundDetail =
                    "cells=XY(" + s.SelectedX[0].ToString(System.Globalization.CultureInfo.InvariantCulture) + "," +
                        s.SelectedY[0].ToString(System.Globalization.CultureInfo.InvariantCulture) + "),XZ(" +
                        s.SelectedX[1].ToString(System.Globalization.CultureInfo.InvariantCulture) + "," +
                        s.SelectedY[1].ToString(System.Globalization.CultureInfo.InvariantCulture) + "),YZ(" +
                        s.SelectedX[2].ToString(System.Globalization.CultureInfo.InvariantCulture) + "," +
                        s.SelectedY[2].ToString(System.Globalization.CultureInfo.InvariantCulture) + ")" +
                    ";localRawNormal=[" + Format(minimumQ[0]) + "," + Format(maximumQ[0]) + ";" +
                        Format(minimumQ[1]) + "," + Format(maximumQ[1]) + ";" +
                        Format(minimumQ[2]) + "," + Format(maximumQ[2]) + "]" +
                    ";weightsXY=[" + Format(minimumWeights[2]) + "," + Format(maximumWeights[2]) + "]" +
                    ";weightsXZ=[" + Format(minimumWeights[1]) + "," + Format(maximumWeights[1]) + "]" +
                    ";weightsYZ=[" + Format(minimumWeights[0]) + "," + Format(maximumWeights[0]) + "]" +
                    ";residualMmXY=[" + Format(planeResidualMinimums[0]) + "," +
                        Format(planeResidualMaximums[0]) + "]" +
                    ";residualMmXZ=[" + Format(planeResidualMinimums[1]) + "," +
                        Format(planeResidualMaximums[1]) + "]" +
                    ";residualMmYZ=[" + Format(planeResidualMinimums[2]) + "," +
                        Format(planeResidualMaximums[2]) + "]" +
                    ";pieceUpperMm=" + Format(regionUpper) +
                    ";normalBranchSigns=(" +
                        branch.X.ToString(System.Globalization.CultureInfo.InvariantCulture) + "," +
                        branch.Y.ToString(System.Globalization.CultureInfo.InvariantCulture) + "," +
                        branch.Z.ToString(System.Globalization.CultureInfo.InvariantCulture) + ")" +
                    ";unpartitionedNormalAxes=" + (unpartitionedAxes.Length == 0 ? "none" : unpartitionedAxes);
            }

            s.BoundedCells++;
            return true;
        }

    internal static bool VisitPlane(DisplaceTriangleBoundSolver.BoundState s, int plane, DisplaceQuality.CoveragePoint[] polygon, int polygonCount, SpatialProjectionBranchSigns branch)
        {
            if (plane >= 3)
            {
                return DisplaceTriangleBoundVisit.BoundRegion(s, polygon, polygonCount, s.SelectedX, s.SelectedY, branch);
            }

            DisplaceQuality.CoveragePoint[] rowFirst = s.RowFirstByPlane[plane];
            DisplaceQuality.CoveragePoint[] rowSecond = s.RowSecondByPlane[plane];
            DisplaceQuality.CoveragePoint[] first = s.CellFirstByPlane[plane];
            DisplaceQuality.CoveragePoint[] second = s.CellSecondByPlane[plane];

            int weightComponent = 2 - plane;
            double minimumNormalComponent = double.PositiveInfinity;
            double maximumNormalComponent = double.NegativeInfinity;
            for (int index = 0; index < polygonCount; index++)
            {
                double value = DisplaceTriangleBoundSolver.CoordinateValue(polygon[index], weightComponent);
                minimumNormalComponent = Math.Min(minimumNormalComponent, value);
                maximumNormalComponent = Math.Max(maximumNormalComponent, value);
            }

            if (minimumNormalComponent == 0.0 && maximumNormalComponent == 0.0)
            {
                s.SelectedX[plane] = 0;
                s.SelectedY[plane] = 0;
                return DisplaceTriangleBoundVisit.VisitPlane(s, plane + 1, polygon, polygonCount, branch);
            }

            int uCoordinate = plane == 0 ? 3 : plane == 1 ? 5 : 7;
            int vCoordinate = uCoordinate + 1;
            double minimumV = double.PositiveInfinity;
            double maximumV = double.NegativeInfinity;
            for (int index = 0; index < polygonCount; index++)
            {
                double v = DisplaceTriangleBoundSolver.CoordinateValue(polygon[index], vCoordinate);
                minimumV = Math.Min(minimumV, v);
                maximumV = Math.Max(maximumV, v);
            }

            if (!DisplacePartitionMath.TryCoverageCellRange(minimumV, maximumV, s.CoverageHeight, out long firstY, out long lastY))
            {
                s.LocalFailure = "MappingCellIndexUnresolvable";
                return false;
            }

            for (long cellY = firstY; ; cellY++)
            {
                double v0 = ((double)cellY + 0.5) / s.CoverageHeight;
                double v1 = v0 + (1.0 / s.CoverageHeight);
                if (!double.IsFinite(v0) || !double.IsFinite(v1) || v1 <= v0)
                {
                    s.LocalFailure = "CellCoordinateUnresolvable";
                    return false;
                }

                if (!DisplaceTriangleBoundClip.Clip(s, polygon, polygonCount, rowFirst, vCoordinate, v0, true, branch,
                        out int rowClipped) ||
                    !DisplaceTriangleBoundClip.Clip(s, rowFirst, rowClipped, rowSecond, vCoordinate, v1, false, branch,
                        out rowClipped))
                {
                    return false;
                }

                if (rowClipped >= 3)
                {
                    double rowMinimumU = double.PositiveInfinity;
                    double rowMaximumU = double.NegativeInfinity;
                    for (int index = 0; index < rowClipped; index++)
                    {
                        double u = DisplaceTriangleBoundSolver.CoordinateValue(rowSecond[index], uCoordinate);
                        rowMinimumU = Math.Min(rowMinimumU, u);
                        rowMaximumU = Math.Max(rowMaximumU, u);
                    }

                    if (!DisplacePartitionMath.TryCoverageCellRange(rowMinimumU, rowMaximumU, s.CoverageWidth,
                            out long firstX, out long lastX))
                    {
                        s.LocalFailure = "MappingCellIndexUnresolvable";
                        return false;
                    }

                    for (long cellX = firstX; ; cellX++)
                    {
                        if (s.TestOnlyWorkLimit > 0 && s.TotalCellsVisited >= s.TestOnlyWorkLimit)
                        {
                            s.ReachedWorkLimit = true;
                            return false;
                        }

                        try
                        {
                            s.TotalCellsVisited = checked(s.TotalCellsVisited + 1L);
                            s.TotalCandidateCells = checked(s.TotalCandidateCells + 1L);
                            s.RowCellsVisited = checked(s.RowCellsVisited + 1L);
                            s.RowCandidateCells = checked(s.RowCandidateCells + 1L);
                        }
                        catch (OverflowException)
                        {
                            s.LocalFailure = "CandidateCellCountOverflow";
                            return false;
                        }

                        double u0 = ((double)cellX + 0.5) / s.CoverageWidth;
                        double u1 = u0 + (1.0 / s.CoverageWidth);
                        if (!double.IsFinite(u0) || !double.IsFinite(u1) || u1 <= u0)
                        {
                            s.LocalFailure = "CellCoordinateUnresolvable";
                            return false;
                        }

                        if (!DisplaceTriangleBoundClip.Clip(s, rowSecond, rowClipped, first, uCoordinate, u0, true, branch,
                                out int clipped) ||
                            !DisplaceTriangleBoundClip.Clip(s, first, clipped, second, uCoordinate, u1, false, branch, out clipped))
                        {
                            return false;
                        }

                        if (clipped >= 3)
                        {
                            s.SelectedX[plane] = cellX;
                            s.SelectedY[plane] = cellY;
                            if (!DisplaceTriangleBoundVisit.VisitPlane(s, plane + 1, second, clipped, branch))
                            {
                                return false;
                            }
                        }

                        if (cellX == lastX)
                        {
                            break;
                        }
                    }
                }

                if (cellY == lastY)
                {
                    break;
                }
            }

            return true;
        }

    internal static bool RunVisit(DisplaceTriangleBoundSolver.BoundState s, List<(DisplaceQuality.CoveragePoint[] Points, int Count, SpatialProjectionBranchSigns Branch)> regions, out DisplaceSpatialFeatureResult.CoverageRow? row)
    {
        row = null;
        foreach (var region in regions)
        {
            if (!DisplaceTriangleBoundVisit.VisitPlane(s, 0, region.Points, region.Count, region.Branch))
            {
                if (s.ReachedWorkLimit)
                {
                    row = new DisplaceSpatialFeatureResult.CoverageRow(
                        s.FaceIndex, s.FacetIdentity, s.ContentIdentity, "UNKNOWN",
                        "NOT_QUALIFIED_WORK_LIMIT_REACHED", s.MaximumWitness, s.MaximumObservedResidual,
                        null, null, s.Threshold, s.NumericalMargin, s.RowCandidateCells, s.BoundedCells,
                        s.RowCellsVisited, s.MaximumBoundDetail)
                    {
                        FieldEvaluationCount = s.TotalFieldEvaluationCount
                    };
                    return true;
                }

                return false;
            }
        }

        if (s.BoundedCells == 0 || s.MaximumObservedResidual < 0.0 ||
            !double.IsFinite(s.MaximumUpperBound) || s.MaximumWitness is null)
        {
            // This one label covers four different preconditions, so the row could not say which
            // of them held and a refusal could not be diagnosed from its own output. Record each
            // precondition's state in the detail the row already carries; the label, the row shape
            // and the control flow are unchanged, and every branch still refuses exactly as before.
            s.MaximumBoundDetail ??= string.Concat(
                "noSupportedBarycentricCells;boundedCellsIsZero=",
                s.BoundedCells == 0 ? "true" : "false",
                ";observedResidualMissing=",
                s.MaximumObservedResidual < 0.0 ? "true" : "false",
                ";upperBoundNotFinite=",
                double.IsFinite(s.MaximumUpperBound) ? "false" : "true",
                ";witnessMissing=",
                s.MaximumWitness is null ? "true" : "false",
                ";boundedCells=",
                s.BoundedCells.ToString(System.Globalization.CultureInfo.InvariantCulture),
                ";candidateCells=",
                s.RowCandidateCells.ToString(System.Globalization.CultureInfo.InvariantCulture),
                ";cellsVisited=",
                s.RowCellsVisited.ToString(System.Globalization.CultureInfo.InvariantCulture),
                ";remainingRegions=",
                regions.Count.ToString(System.Globalization.CultureInfo.InvariantCulture));
            // R145: a facet whose interval could not be established is a local measurement gap, not a reason to stop
            // producing geometry for the whole mesh. It stays a refinement demand carrying the explicit reason, with the
            // sampled residual as the only bound evidence available, and no target edge to claim.
            DisplaceReportingAndFacets.CountDrop(s.DropLedger, "boundGapRows");
            row = DisplaceFeatureAnalysis.CoverageGapRow(
                s.FaceIndex, s.FacetIdentity, s.ContentIdentity, s.MaximumWitness,
                s.MaximumObservedResidual >= 0.0 ? s.MaximumObservedResidual : null, s.Threshold, s.NumericalMargin,
                s.RowCandidateCells, s.BoundedCells, s.RowCellsVisited, computedRegionBound: null, s.MaximumBoundDetail);
            row.FieldEvaluationCount = s.TotalFieldEvaluationCount;
            return true;
        }

        // R145: an observation above the computed region bound proves that bound is not established. Raising the bound
        // to the observation removed an impossible interval but was never a proof that the value bounds the whole
        // region, and it let this row read COVERED while its own witness contradicted the interval. The row keeps the
        // observation and its witness as evidence, carries no interval and stays a refinement demand naming the gap.
        if (s.MaximumObservedResidual > s.MaximumUpperBound)
        {
            // R266: how wrong the computed bound was is the measurement this records; the ratio is that measurement,
            // and it is counted on every occurrence so refinement demand can be read per bucket. Nothing is raised.
            string ratioBucket;
            if (!double.IsFinite(s.MaximumUpperBound) || s.MaximumUpperBound == 0.0)
            {
                ratioBucket = "observedResidualAboveBound/unresolved";
            }
            else
            {
                double ratio = s.MaximumObservedResidual / s.MaximumUpperBound;
                ratioBucket = ratio <= 1.1 ? "observedResidualAboveBound/le1p1"
                    : ratio <= 2.0 ? "observedResidualAboveBound/le2"
                    : ratio <= 5.0 ? "observedResidualAboveBound/le5"
                    : ratio <= 20.0 ? "observedResidualAboveBound/le20"
                    : "observedResidualAboveBound/gt20";
            }

            DisplaceReportingAndFacets.CountDrop(s.DropLedger, ratioBucket);
        }

        var certificate = DisplaceFeatureAnalysis.DecideRegionCertificate(
            s.MaximumObservedResidual, s.MaximumUpperBound, s.Threshold, s.NumericalMargin, s.MaximumFacetEdge);
        if (certificate.BoundNotEstablished)
        {
            s.LocalFailure = certificate.Failure;
            DisplaceReportingAndFacets.CountDrop(s.DropLedger, "boundGapRows");
            row = DisplaceFeatureAnalysis.CoverageGapRow(
                s.FaceIndex, s.FacetIdentity, s.ContentIdentity, s.MaximumWitness, s.MaximumObservedResidual, s.Threshold,
                s.NumericalMargin, s.RowCandidateCells, s.BoundedCells, s.RowCellsVisited,
                computedRegionBound: s.MaximumUpperBound, s.MaximumBoundDetail);
            row.FieldEvaluationCount = s.TotalFieldEvaluationCount;
            return true;
        }

        if (certificate.RowFails)
        {
            s.LocalFailure = certificate.Failure;
            row = new DisplaceSpatialFeatureResult.CoverageRow(
                s.FaceIndex, s.FacetIdentity, s.ContentIdentity, certificate.State, s.LocalFailure, s.MaximumWitness,
                s.MaximumObservedResidual, certificate.LowerBound, certificate.UpperBound, s.Threshold,
                s.NumericalMargin, s.RowCandidateCells, s.BoundedCells, s.RowCellsVisited, s.MaximumBoundDetail)
            {
                FieldEvaluationCount = s.TotalFieldEvaluationCount
            };
            return false;
        }

        row = new DisplaceSpatialFeatureResult.CoverageRow(
            s.FaceIndex, s.FacetIdentity, s.ContentIdentity, certificate.State, null, s.MaximumWitness,
            s.MaximumObservedResidual, certificate.LowerBound, certificate.UpperBound, s.Threshold, s.NumericalMargin,
            s.RowCandidateCells, s.BoundedCells, s.RowCellsVisited, s.MaximumBoundDetail, certificate.TargetEdge)
        {
            FieldEvaluationCount = s.TotalFieldEvaluationCount
        };
        return true;
    }
}
