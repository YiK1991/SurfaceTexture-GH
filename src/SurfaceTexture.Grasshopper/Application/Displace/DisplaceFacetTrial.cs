using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Facet trial evaluation, barycentric solver and child-domain tolerance.</summary>
internal static class DisplaceFacetTrial
{
    /// <summary>
    /// Evaluates one explicit child triangulation against the existing W3 coverage row. This is the narrow
    /// admission seam used by the selector and by exact-host disagreement controls; each child is bounded
    /// over each child facet's complete intersection with the mesh-sized periodic coverage cells.
    /// </summary>
    internal static bool TryEvaluateFacetTrial(
        Mesh mesh,
        TextureField decodedField,
        int faceIndex,
        string facetIdentity,
        DisplaceSpatialFeatureResult.CoverageRow parentRow,
        double[] childLambdaFlat,
        AutoSpatialMappingDefinition spatial,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        double numericalMargin,
        long testOnlyPlanningWorkLimit,
        ref long cumulativeCellsVisited,
        ref long cumulativeCandidateCellCount,
        W5PlanningDiagnostic diagnostic,
        DisplaceSpatialFrames.SpatialFrameSnapshot? frames,
        DisplaceQuality.CoarseCoverageRangeCache coarseCoverageRangeCache,
        bool manualTargetEdgeRequest,
        Dictionary<string, int>? dropLedger,
        out W5FacetTrialResult? result,
        out W5PlanningFailure failure,
        out bool childBoundRowGap)
    {
        result = null;
        failure = W5PlanningFailure.UnqualifiedProjection;
        childBoundRowGap = false;
        if (mesh is null || !mesh.IsValid || faceIndex < 0 || faceIndex >= mesh.Faces.Count ||
            parentRow is null ||
            !double.IsFinite(documentTolerance) || documentTolerance <= 0.0 ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0 ||
            testOnlyPlanningWorkLimit < 0 || childLambdaFlat is null || childLambdaFlat.Length == 0 ||
            childLambdaFlat.Length % 9 != 0 ||
            !DisplaceDemandPolicy.IsTrialParentAdmissible(parentRow, manualTargetEdgeRequest) ||
            parentRow.ContentIdentity is null)
        {
            DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
            return false;
        }

        if (!string.Equals(parentRow.W7FacetIdentity, facetIdentity, StringComparison.Ordinal) ||
            !DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, faceIndex, facetIdentity, out int[] facetCorners))
        {
            DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
            return false;
        }

        int vertexA = facetCorners[0];
        int vertexB = facetCorners[1];
        int vertexC = facetCorners[2];
        Point3d a = mesh.Vertices.Point3dAt(vertexA);
        Point3d b = mesh.Vertices.Point3dAt(vertexB);
        Point3d c = mesh.Vertices.Point3dAt(vertexC);
        if (!DisplaceFacetMetrics.IsFinite(a) || !DisplaceFacetMetrics.IsFinite(b) || !DisplaceFacetMetrics.IsFinite(c))
        {
            DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
            return false;
        }

        int[] vertexGroups;
        Point3d[] groupPositions;
        double[] angleTotals;
        Vector3d[] weightedNormals;
        if (frames is not null)
        {
            vertexGroups = frames.VertexGroups;
            groupPositions = frames.GroupPositions;
            angleTotals = frames.AngleTotals;
            weightedNormals = frames.WeightedNormals;
        }
        else if (!DisplaceSpatialFrames.TryGetSpatialFrames(mesh,
                     out vertexGroups, out groupPositions, out angleTotals, out weightedNormals))
        {
            // No snapshot was supplied, so this keeps the previous behaviour exactly.
            DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
            return false;
        }

        double maximumEdge = Math.Max(a.DistanceTo(b), Math.Max(b.DistanceTo(c), c.DistanceTo(a)));
        double sourceCoordinateMagnitude =
            Math.Max(Math.Max(Math.Abs(a.X), Math.Abs(a.Y)), Math.Abs(a.Z)) +
            Math.Max(Math.Max(Math.Abs(b.X), Math.Abs(b.Y)), Math.Abs(b.Z)) +
            Math.Max(Math.Max(Math.Abs(c.X), Math.Abs(c.Y)), Math.Abs(c.Z));
        double sourceWorldRoundingMargin = 64.0 * 1.1102230246251565e-16 *
            (sourceCoordinateMagnitude + maximumEdge);
        if (!double.IsFinite(maximumEdge) || maximumEdge <= 0.0 ||
            !double.IsFinite(sourceWorldRoundingMargin))
        {
            diagnostic.Record(FormattableString.Invariant(
                $"TryEvaluateFacetTrial maximumEdge predicate: finite(maximumEdge) && maximumEdge > 0 && finite(sourceWorldRoundingMargin); facet={faceIndex}/{facetIdentity}; maximumEdge={maximumEdge:R}; sourceWorldRoundingMargin={sourceWorldRoundingMargin:R}; required maximumEdge>0"));
            failure = W5PlanningFailure.UnsafeAdjacency;
            DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
            return false;
        }

        double sourceLambdaTolerance = Math.Max(64.0 * 1.1102230246251565e-16,
            (numericalMargin + sourceWorldRoundingMargin) / (6.0 * maximumEdge));
        if (!double.IsFinite(sourceLambdaTolerance) ||
            !DisplaceChildDomainProof.TryProveChildDomainCoverage(childLambdaFlat, sourceLambdaTolerance, null, diagnostic))
        {
            diagnostic.Record(FormattableString.Invariant(
                $"TryEvaluateFacetTrial child-domain predicate: finite(sourceLambdaTolerance) && TryProveChildDomainCoverage(childLambdaFlat, sourceLambdaTolerance); facet={faceIndex}/{facetIdentity}; sourceLambdaTolerance={sourceLambdaTolerance:R}; childLambdaFlat=[{string.Join(",", childLambdaFlat.Select(value => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture)))}]; threshold=sourceLambdaTolerance"));
            failure = W5PlanningFailure.UnsafeAdjacency;
            DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
            return false;
        }

        Vector3d UnitNormal(int vertexIndex)
        {
            int group = vertexGroups[vertexIndex];
            double length = weightedNormals[group].Length;
            if (!double.IsFinite(angleTotals[group]) || angleTotals[group] <= 0.0 ||
                !double.IsFinite(length) || length <= 0.0)
            {
                return Vector3d.Unset;
            }

            return weightedNormals[group] / length;
        }

        int groupA = vertexGroups[vertexA];
        int groupB = vertexGroups[vertexB];
        int groupC = vertexGroups[vertexC];
        Point3d mapA = groupPositions[groupA];
        Point3d mapB = groupPositions[groupB];
        Point3d mapC = groupPositions[groupC];
        Vector3d normalA = UnitNormal(vertexA);
        Vector3d normalB = UnitNormal(vertexB);
        Vector3d normalC = UnitNormal(vertexC);
        if (!DisplaceFacetMetrics.IsFinite(mapA) || !DisplaceFacetMetrics.IsFinite(mapB) || !DisplaceFacetMetrics.IsFinite(mapC) ||
            !DisplaceFacetMetrics.IsFinite(normalA) || !DisplaceFacetMetrics.IsFinite(normalB) || !DisplaceFacetMetrics.IsFinite(normalC) ||
            !DisplaceSpatialFrames.TryTarget(spatial, processedField, neutral, height, mapA, normalA, out double targetA, out _) ||
            !DisplaceSpatialFrames.TryTarget(spatial, processedField, neutral, height, mapB, normalB, out double targetB, out _) ||
            !DisplaceSpatialFrames.TryTarget(spatial, processedField, neutral, height, mapC, normalC, out double targetC, out _))
        {
            DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
            return false;
        }

        int childCount = childLambdaFlat.Length / 9;
        var childBounds = new List<DisplaceSpatialFeatureResult.CoverageRow>(childCount);
        double maximumUpper = double.NegativeInfinity;
        bool algebraicallyUnchanged = true;
        bool allChildrenQualified = true;
        long initialVisited = cumulativeCellsVisited;
        long initialCandidates = cumulativeCandidateCellCount;
        for (int childIndex = 0; childIndex < childCount; childIndex++)
        {
            var childPoints = new Point3d[3];
            var childMapPoints = new Point3d[3];
            var childNormals = new Vector3d[3];
            var childTargets = new double[3];
            for (int corner = 0; corner < 3; corner++)
            {
                int offset = (childIndex * 9) + (corner * 3);
                double la = childLambdaFlat[offset];
                double lb = childLambdaFlat[offset + 1];
                double lc = childLambdaFlat[offset + 2];
                double sum = la + lb + lc;
                if (!double.IsFinite(la) || !double.IsFinite(lb) || !double.IsFinite(lc) ||
                    la < 0.0 || lb < 0.0 || lc < 0.0 || Math.Abs(sum - 1.0) > 1.0e-12)
                {
                    DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
                    return false;
                }

                childPoints[corner] = new Point3d(
                    (la * a.X) + (lb * b.X) + (lc * c.X),
                    (la * a.Y) + (lb * b.Y) + (lc * c.Y),
                    (la * a.Z) + (lb * b.Z) + (lc * c.Z));
                childMapPoints[corner] = new Point3d(
                    (la * mapA.X) + (lb * mapB.X) + (lc * mapC.X),
                    (la * mapA.Y) + (lb * mapB.Y) + (lc * mapC.Y),
                    (la * mapA.Z) + (lb * mapB.Z) + (lc * mapC.Z));
                Vector3d rawNormal = (la * normalA) + (lb * normalB) + (lc * normalC);
                double normalLength = rawNormal.Length;
                if (!DisplaceFacetMetrics.IsFinite(childPoints[corner]) || !DisplaceFacetMetrics.IsFinite(childMapPoints[corner]) ||
                    !double.IsFinite(normalLength) || normalLength <= 0.0)
                {
                    DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
                    return false;
                }

                childNormals[corner] = rawNormal / normalLength;
                if (!DisplaceSpatialFrames.TryTarget(spatial, processedField, neutral, height,
                        childMapPoints[corner], childNormals[corner],
                        out childTargets[corner], out _))
                {
                    DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
                    return false;
                }

                double parentLinear = (la * targetA) + (lb * targetB) + (lc * targetC);
                double affineRoundingMargin = 32.0 * 1.1102230246251565e-16 *
                    (Math.Abs(childTargets[corner]) + Math.Abs(parentLinear));
                algebraicallyUnchanged &= Math.Abs(childTargets[corner] - parentLinear) <=
                    numericalMargin + affineRoundingMargin;
            }

            bool bound = DisplaceTriangleBoundSolver.TryBoundTriangle(faceIndex, facetIdentity, parentRow.ContentIdentity,
                    childPoints[0], childPoints[1], childPoints[2],
                    childMapPoints[0], childMapPoints[1], childMapPoints[2],
                    childNormals[0], childNormals[1], childNormals[2],
                    childTargets[0], childTargets[1], childTargets[2],
                    spatial, processedField, neutral, height, decodedField.Width, decodedField.Height,
                    documentTolerance, numericalMargin, testOnlyPlanningWorkLimit,
                    ref cumulativeCellsVisited, ref cumulativeCandidateCellCount,
                    out DisplaceSpatialFeatureResult.CoverageRow? childRow,
                    out _, out _,
                    out bool workLimitReached, out _, coarseCoverageRangeCache, dropLedger);
            if (!bound || childRow is null || workLimitReached)
            {
                failure = workLimitReached ? W5PlanningFailure.PlanningWorkLimit :
                    W5PlanningFailure.UnqualifiedProjection;
                DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
                return false;
            }

            if (!DisplaceDemandPolicy.IsTrialChildAdmissible(parentRow, childRow, manualTargetEdgeRequest))
            {
                // A child row whose interval could not be established is a local measurement gap the plan may skip,
                // except under the manual requested-edge parent that was admitted on geometry only: there the child
                // keeps its own gap row and the split still carries the user's explicit geometric request. An
                // unqualified child input is a bad input and stays fatal.
                childBoundRowGap = DisplaceDemandPolicy.HasUnestablishedInterval(childRow);
                failure = W5PlanningFailure.UnqualifiedProjection;
                DisplaceReportingAndFacets.CountDrop(dropLedger, "trialRefused/" + failure);
                return false;
            }

            childBounds.Add(childRow);
            if (childRow.UpperBound is double childUpper)
            {
                maximumUpper = Math.Max(maximumUpper, childUpper);
            }

            allChildrenQualified &= childRow.State != "UNKNOWN";
        }

        // A manual demand admitted on geometry only has no parent interval to compare: this trial asserts that the
        // split geometry is legal, never that the error did not regress or improved. A child without its own interval
        // equally withholds every error claim from this trial.
        bool geometryOnly = DisplaceDemandPolicy.IsManualDemandWithoutEstablishedInterval(parentRow, manualTargetEdgeRequest);
        bool anyChildWithoutInterval = childBounds.Any(child => !child.UpperBound.HasValue);
        double parentUpper = parentRow.UpperBound.GetValueOrDefault();
        bool noRegression = !geometryOnly && !anyChildWithoutInterval && allChildrenQualified &&
            (maximumUpper <= parentUpper + numericalMargin || algebraicallyUnchanged);
        bool strictImprovement = !geometryOnly && !anyChildWithoutInterval && allChildrenQualified &&
            maximumUpper + numericalMargin < parentUpper;
        result = new W5FacetTrialResult(
            parentRow.OriginalFaceIndex, parentRow.W7FacetIdentity, parentRow.LowerBound.GetValueOrDefault(),
            parentUpper, maximumUpper, noRegression, strictImprovement, algebraicallyUnchanged,
            cumulativeCandidateCellCount - initialCandidates,
            cumulativeCellsVisited - initialVisited,
            cumulativeCandidateCellCount, cumulativeCellsVisited, childBounds);
        failure = noRegression ? W5PlanningFailure.None : W5PlanningFailure.NoGeometricProgress;
        return true;
    }
    internal static bool TryBarycentric(
        Point3d a,
        Point3d b,
        Point3d c,
        Point3d point,
        out double lambdaA,
        out double lambdaB,
        out double lambdaC)
    {
        lambdaA = lambdaB = lambdaC = 0.0;
        if (!DisplaceFacetMetrics.IsFinite(a) || !DisplaceFacetMetrics.IsFinite(b) || !DisplaceFacetMetrics.IsFinite(c) || !DisplaceFacetMetrics.IsFinite(point))
        {
            return false;
        }

        Vector3d first = b - a;
        Vector3d second = c - a;
        Vector3d offset = point - a;
        double scale = Math.Max(
            Math.Max(Math.Abs(first.X), Math.Max(Math.Abs(first.Y), Math.Abs(first.Z))),
            Math.Max(Math.Abs(second.X), Math.Max(Math.Abs(second.Y), Math.Abs(second.Z))));
        if (!double.IsFinite(scale) || scale <= 0.0)
        {
            return false;
        }

        first /= scale;
        second /= scale;
        offset /= scale;
        Vector3d normal = Vector3d.CrossProduct(first, second);
        if (!DisplaceFacetMetrics.IsFinite(normal))
        {
            return false;
        }

        double absX = Math.Abs(normal.X);
        double absY = Math.Abs(normal.Y);
        double absZ = Math.Abs(normal.Z);
        double denominator;
        double numeratorB;
        double numeratorC;
        if (absX >= absY && absX >= absZ)
        {
            denominator = (first.Y * second.Z) - (first.Z * second.Y);
            numeratorB = (offset.Y * second.Z) - (offset.Z * second.Y);
            numeratorC = (first.Y * offset.Z) - (first.Z * offset.Y);
        }
        else if (absY >= absZ)
        {
            denominator = (first.Z * second.X) - (first.X * second.Z);
            numeratorB = (offset.Z * second.X) - (offset.X * second.Z);
            numeratorC = (first.Z * offset.X) - (first.X * offset.Z);
        }
        else
        {
            denominator = (first.X * second.Y) - (first.Y * second.X);
            numeratorB = (offset.X * second.Y) - (offset.Y * second.X);
            numeratorC = (first.X * offset.Y) - (first.Y * offset.X);
        }

        if (!double.IsFinite(denominator) || denominator == 0.0 ||
            !double.IsFinite(numeratorB) || !double.IsFinite(numeratorC))
        {
            return false;
        }

        lambdaB = numeratorB / denominator;
        lambdaC = numeratorC / denominator;
        lambdaA = 1.0 - lambdaB - lambdaC;
        return double.IsFinite(lambdaA) && double.IsFinite(lambdaB) && double.IsFinite(lambdaC);
    }
    internal static bool TryGetChildDomainCoordinateTolerance(
        Point3d a,
        Point3d b,
        Point3d c,
        double numericalMargin,
        out double coordinateTolerance)
    {
        double maximumEdge = Math.Max(a.DistanceTo(b), Math.Max(b.DistanceTo(c), c.DistanceTo(a)));
        double magnitude = Math.Max(Math.Max(Math.Abs(a.X), Math.Abs(a.Y)), Math.Abs(a.Z)) +
            Math.Max(Math.Max(Math.Abs(b.X), Math.Abs(b.Y)), Math.Abs(b.Z)) +
            Math.Max(Math.Max(Math.Abs(c.X), Math.Abs(c.Y)), Math.Abs(c.Z));
        double worldRoundingMargin = 64.0 * 1.1102230246251565e-16 * (magnitude + maximumEdge);
        coordinateTolerance = Math.Max(64.0 * 1.1102230246251565e-16,
            (numericalMargin + worldRoundingMargin) / (6.0 * maximumEdge));
        return double.IsFinite(coordinateTolerance);
    }
}
