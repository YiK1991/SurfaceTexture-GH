using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Spatial coverage certification pass (intact).</summary>
internal static class DisplaceCoverageCertification
{
    /// <summary>
    /// Certifies mesh-sized periodic cells intersecting each physical facet in XYZ through all three IP-04
    /// planes. Coarse cells use processed-sample ranges that conservatively enclose the decoded bilinear field.
    /// The caller supplies the decoded dimensions, matching processed field, accepted content identity, and
    /// pre-frozen numeric margin. An optional requested final-edge bound adds W5 planning demands without
    /// changing the texture-coverage certificate.
    /// </summary>
    internal static DisplaceSpatialFeatureResult CertifySpatialCoverage(
        Mesh preparedMesh,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentAbsoluteTolerance,
        double numericalMargin,
        long testOnlyWorkLimit,
        string? contentIdentity,
        double? requestedMaximumEdge = null,
        Dictionary<string, int>? dropLedger = null)
    {
        static DisplaceSpatialFeatureResult Failed(string reason, string state = "FAILED") =>
            new(state, reason, Array.Empty<DisplaceSpatialFeatureResult.Witness>(), 0, 0,
                contentIdentity: null);

        if (preparedMesh is null || spatial is null || decodedField is null || processedField is null)
        {
            return Failed("InvalidInput");
        }

        if (string.IsNullOrWhiteSpace(contentIdentity))
        {
            return Failed("ContentIdentityMissing", "NOT_QUALIFIED");
        }

        if (testOnlyWorkLimit < 0 || !double.IsFinite(height) ||
            !double.IsFinite(documentAbsoluteTolerance) || documentAbsoluteTolerance <= 0.0 ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0 ||
            (requestedMaximumEdge is { } edgeBound &&
             (!double.IsFinite(edgeBound) || edgeBound <= 0.0)) ||
            (neutral != TextureNeutral.Black && neutral != TextureNeutral.MidGray))
        {
            return Failed("InvalidToleranceHeightNeutralOrWorkLimit", "NOT_QUALIFIED");
        }

        if (!preparedMesh.IsValid || preparedMesh.Vertices.Count == 0 || preparedMesh.Faces.Count == 0)
        {
            return Failed("InvalidMesh", "NOT_QUALIFIED");
        }

        int width = decodedField.Width;
        int textureHeight = decodedField.Height;
        if (width <= 0 || textureHeight <= 0)
        {
            return Failed("TextureDimensionsInvalid", "NOT_QUALIFIED");
        }

        // R145: when the caller supplies no target edge, production resolution comes from the texture itself 鈥?one texel
        // at the current placement periods. It feeds the same requested-edge machinery every other demand uses, so the
        // demand and its comparison share one ruler (displaced topology edges) and no second demand vocabulary exists.
        if (!requestedMaximumEdge.HasValue)
        {
            double texelEdge = DisplacePartitionMath.ProductionTargetEdge(spatial.PeriodU, spatial.PeriodV, width, textureHeight, null);
            if (double.IsFinite(texelEdge) && texelEdge > 0.0)
            {
                requestedMaximumEdge = texelEdge;
            }
        }

        if (!DisplaceSpatialInputBinding.TryCreate(
                preparedMesh, spatial, decodedField, processedField, neutral, height,
                documentAbsoluteTolerance, numericalMargin, contentIdentity, out var inputBinding) ||
            inputBinding is null)
        {
            return Failed("InputSnapshotNotQualified", "NOT_QUALIFIED");
        }

        if (!DisplaceSpatialFrames.TryGetSpatialFrames(preparedMesh,
                out int[] vertexGroups, out Point3d[] groupPositions,
                out double[] angleTotals, out Vector3d[] weightedNormals) ||
            groupPositions.Length != angleTotals.Length || groupPositions.Length != weightedNormals.Length)
        {
            return Failed("ContinuityFrameNotQualified", "NOT_QUALIFIED");
        }

        var groupNormals = new Vector3d[weightedNormals.Length];
        for (int group = 0; group < weightedNormals.Length; group++)
        {
            double length = weightedNormals[group].Length;
            if (!double.IsFinite(angleTotals[group]) || angleTotals[group] <= 0.0 ||
                !double.IsFinite(length) || length <= 0.0)
            {
                return Failed("ContinuityNormalNotQualified", "NOT_QUALIFIED");
            }

            groupNormals[group] = weightedNormals[group] / length;
            if (!DisplaceFacetMetrics.IsFinite(groupNormals[group]))
            {
                return Failed("ContinuityNormalNotQualified", "NOT_QUALIFIED");
            }
        }

        var rows = new List<DisplaceSpatialFeatureResult.CoverageRow>();
        int examinedFacetCount = 0;
        int unqualifiedFacetCount = 0;
        long cellsVisited = 0;
        long candidateCellCount = 0;
        bool workLimitReached = false;
        bool analysisFailed = false;
        string? failure = null;
        double threshold = documentAbsoluteTolerance;
        double coarseSampleAllowance = Math.Abs(height) == 0.0
            ? 0.0
            : Math.Min(1.0, numericalMargin / Math.Abs(height));
        var coarseCoverageRangeCache = new DisplaceQuality.CoarseCoverageRangeCache(
            processedField, width, textureHeight,
            coarseSampleAllowance / (4.0 * width),
            coarseSampleAllowance / (4.0 * textureHeight));

        bool TryTarget(Point3d point, Vector3d normal, out double target)
        {
            target = 0.0;
            if (!spatial.TryProject(point.X, point.Y, point.Z,
                    normal.X, normal.Y, normal.Z, out SpatialProjectionCoordinates coordinates))
            {
                failure = "ProjectionFailed";
                return false;
            }

            if (!processedField.TryDisplacement(coordinates, neutral, height, out target))
            {
                failure = "DisplacementFailed";
                return false;
            }

            return true;
        }

        bool TryGetDisplacedTopologyPoint(int topologyVertex, out Point3d displacedPoint)
        {
            displacedPoint = Point3d.Unset;
            if (topologyVertex < 0 || topologyVertex >= groupPositions.Length ||
                topologyVertex >= groupNormals.Length ||
                !DisplaceFacetMetrics.TryTopologyPoint(preparedMesh, topologyVertex, out Point3d sourcePoint) ||
                !TryTarget(groupPositions[topologyVertex], groupNormals[topologyVertex], out double target))
            {
                return false;
            }

            Vector3d displacement = groupNormals[topologyVertex] * target;
            displacedPoint = sourcePoint + displacement;
            return DisplaceFacetMetrics.IsFinite(displacedPoint);
        }

        bool TryGetRequestedEdgeSplitPoint(
            int faceIndex,
            string facetIdentity,
            out Point3d? splitPoint,
            out double[]? splitLambda,
            out double? splitLength)
        {
            splitPoint = null;
            splitLambda = null;
            splitLength = null;
            if (requestedMaximumEdge is not { } requestedEdge)
            {
                return true;
            }

            if (!DisplaceReportingAndFacets.TryGetW7FacetCorners(preparedMesh, faceIndex, facetIdentity, out int[] facetCorners))
            {
                return false;
            }

            double longestExceededEdge = requestedEdge;
            for (int corner = 0; corner < 3; corner++)
            {
                int firstVertex = facetCorners[corner];
                int secondVertex = facetCorners[(corner + 1) % 3];
                int firstTopology = vertexGroups[firstVertex];
                int secondTopology = vertexGroups[secondVertex];
                if (firstTopology < 0 || secondTopology < 0)
                {
                    return false;
                }

                int edgeIndex = preparedMesh.TopologyEdges.GetEdgeIndex(firstTopology, secondTopology);
                if (edgeIndex < 0)
                {
                    // A W7 quad diagonal is not a production edge and must not create a demand.
                    continue;
                }

                Rhino.IndexPair endpoints = preparedMesh.TopologyEdges.GetTopologyVertices(edgeIndex);
                if (!TryGetDisplacedTopologyPoint(endpoints.I, out Point3d firstDisplaced) ||
                    !TryGetDisplacedTopologyPoint(endpoints.J, out Point3d secondDisplaced))
                {
                    return false;
                }

                double edgeLength = firstDisplaced.DistanceTo(secondDisplaced);
                if (!double.IsFinite(edgeLength))
                {
                    return false;
                }

                if (edgeLength > longestExceededEdge)
                {
                    Point3d firstSource = preparedMesh.Vertices.Point3dAt(firstVertex);
                    Point3d secondSource = preparedMesh.Vertices.Point3dAt(secondVertex);
                    Point3d midpoint = new(
                        (firstSource.X * 0.5) + (secondSource.X * 0.5),
                        (firstSource.Y * 0.5) + (secondSource.Y * 0.5),
                        (firstSource.Z * 0.5) + (secondSource.Z * 0.5));
                    if (!DisplaceFacetMetrics.IsFinite(midpoint))
                    {
                        return false;
                    }

                    longestExceededEdge = edgeLength;
                    splitPoint = midpoint;
                    splitLambda = new double[3];
                    splitLambda[corner] = 0.5;
                    splitLambda[(corner + 1) % 3] = 0.5;
                    splitLength = edgeLength;
                }
            }

            return true;
        }

        bool TryFacet(int faceIndex, string facetIdentity, int indexA, int indexB, int indexC)
        {
            examinedFacetCount++;
            Point3d a = preparedMesh.Vertices.Point3dAt(indexA);
            Point3d b = preparedMesh.Vertices.Point3dAt(indexB);
            Point3d c = preparedMesh.Vertices.Point3dAt(indexC);
            if (!DisplaceFacetMetrics.IsFinite(a) || !DisplaceFacetMetrics.IsFinite(b) || !DisplaceFacetMetrics.IsFinite(c))
            {
                unqualifiedFacetCount++;
                rows.Add(new DisplaceSpatialFeatureResult.CoverageRow(
                    faceIndex, facetIdentity, contentIdentity, "NOT_QUALIFIED",
                    "NonFiniteSourceFacet", null, null, null, null, threshold,
                    numericalMargin, 0, 0, 0));
                return true;
            }

            int groupA = vertexGroups[indexA];
            int groupB = vertexGroups[indexB];
            int groupC = vertexGroups[indexC];
            Point3d mapA = groupPositions[groupA];
            Point3d mapB = groupPositions[groupB];
            Point3d mapC = groupPositions[groupC];
            Vector3d normalA = groupNormals[groupA];
            Vector3d normalB = groupNormals[groupB];
            Vector3d normalC = groupNormals[groupC];

            if (!TryTarget(mapA, normalA, out double targetA) ||
                !TryTarget(mapB, normalB, out double targetB) ||
                !TryTarget(mapC, normalC, out double targetC))
            {
                analysisFailed = true;
                return false;
            }

            if (!DisplaceTriangleBoundSolver.TryBoundTriangle(faceIndex, facetIdentity, contentIdentity,
                    a, b, c, mapA, mapB, mapC, normalA, normalB, normalC,
                    targetA, targetB, targetC, spatial, processedField, neutral, height,
                    width, textureHeight, threshold, numericalMargin, testOnlyWorkLimit,
                    ref cellsVisited, ref candidateCellCount,
                    out DisplaceSpatialFeatureResult.CoverageRow? row,
                    out _, out _,
                    out bool facetWorkLimitReached, out string? boundFailure,
                    coarseCoverageRangeCache, dropLedger) || row is null)
            {
                if (row is not null)
                {
                    rows.Add(row);
                }

                // A facet whose residual admits no representable target edge is a local gap in the demand set: it must
                // not abort the other facets' demands. A facet whose interval could not be established never reaches
                // here, because TryBoundTriangle returns true for it and keeps its row without a target edge.
                if (boundFailure == "ResidualTargetEdgeNotResolvable" &&
                    row?.State == "REQUIRES_REFINEMENT")
                {
                    return true;
                }

                analysisFailed = true;
                failure = boundFailure ?? "CoverageBoundFailed";
                return false;
            }

            Point3d? requestedEdgeSplitPoint = null;
            double[]? requestedEdgeSplitLambda = null;
            double? requestedEdgeSplitLength = null;
            if (requestedMaximumEdge.HasValue &&
                (row.State is "COVERED" or "REQUIRES_REFINEMENT") &&
                !TryGetRequestedEdgeSplitPoint(faceIndex, facetIdentity,
                    out requestedEdgeSplitPoint, out requestedEdgeSplitLambda, out requestedEdgeSplitLength))
            {
                analysisFailed = true;
                failure = "RequestedTargetEdgeProjectionNotQualified";
                return false;
            }

            if (requestedEdgeSplitPoint is Point3d splitPoint && requestedMaximumEdge is double maximumEdge)
            {
                if (requestedEdgeSplitLambda is not { Length: 3 } ||
                    requestedEdgeSplitLength is not double splitLength || !double.IsFinite(splitLength))
                {
                    analysisFailed = true;
                    failure = "RequestedTargetEdgeSplitNotQualified";
                    return false;
                }

                row = row.WithRequestedEdgeDemand(splitPoint, requestedEdgeSplitLambda,
                    splitLength, maximumEdge);
            }

            bool boundEstablished = row is not null && row.Reason != "ResidualBoundNotEstablished" &&
                row.LowerBound.HasValue && row.UpperBound.HasValue;
            double productionEdge = DisplacePartitionMath.ProductionTargetEdge(
                spatial.PeriodU, spatial.PeriodV, width, textureHeight, requestedMaximumEdge);
            if (row is not null && double.IsFinite(productionEdge) && productionEdge > 0.0 &&
                DisplacePartitionMath.DecideProductionResolution(boundEstablished, row.RequestedEdgeDemand, row.State)
                    == DisplacePartitionMath.ProductionResolutionAction.EndDemand)
            {
                row = row.WithProductionResolutionReached(productionEdge);
                DisplaceReportingAndFacets.CountDrop(dropLedger, "endedByProductionResolution");
            }

            rows.Add(row!);
            if (row!.State == "NOT_QUALIFIED")
            {
                unqualifiedFacetCount++;
                failure ??= row.Reason;
            }

            if (facetWorkLimitReached)
            {
                workLimitReached = true;
                failure ??= "NOT_QUALIFIED_WORK_LIMIT_REACHED";
                return false;
            }

            return true;
        }

        // One table per pass: the canonical triangles are derived once here instead of once per face, and the rule that
        // derives them stays owned by WholeMeshTrianglePreparation.
        WholeMeshTrianglePreparation.FacetTriangleTable facetTable =
            WholeMeshTrianglePreparation.PrepareTable(preparedMesh);
        for (int faceIndex = 0; faceIndex < preparedMesh.Faces.Count; faceIndex++)
        {
            if (facetTable.TryGetIdentities(faceIndex, out string[] faceIdentities))
            {
                bool facetOk = true;
                foreach (string faceIdentity in faceIdentities)
                {
                    if (!facetTable.TryGetTriangle(faceIndex, faceIdentity, out WholeMeshTrianglePreparation.FacetTriangle faceTriangle) ||
                        !TryFacet(faceIndex, faceTriangle.FacetIdentity, faceTriangle.A, faceTriangle.B, faceTriangle.C))
                    {
                        facetOk = false;
                        break;
                    }
                }

                if (!facetOk)
                {
                    break;
                }
            }
            else
            {
                examinedFacetCount++;
                unqualifiedFacetCount++;
                rows.Add(new DisplaceSpatialFeatureResult.CoverageRow(
                    faceIndex, "Unsupported", contentIdentity, "NOT_QUALIFIED",
                    "OutsideDeclaredTriangleOrQuadDomain", null, null, null, null,
                    threshold, numericalMargin, 0, 0, 0));
            }

            if (workLimitReached || analysisFailed)
            {
                break;
            }
        }

        bool anyRefinement = false;
        bool anyUnknown = false;
        bool allCovered = rows.Count > 0;
        foreach (DisplaceSpatialFeatureResult.CoverageRow row in rows)
        {
            anyRefinement |= row.State == "REQUIRES_REFINEMENT";
            anyUnknown |= row.State == "UNKNOWN";
            allCovered &= row.State == "COVERED";
        }


        string state;
        if (analysisFailed)
        {
            state = "FAILED";
        }
        else if (workLimitReached || anyUnknown)
        {
            state = "UNKNOWN";
            failure ??= workLimitReached ? "NOT_QUALIFIED_WORK_LIMIT_REACHED" :
                "NOT_QUALIFIED_BOUND_INCONCLUSIVE";
        }
        else if (unqualifiedFacetCount > 0)
        {
            state = "NOT_QUALIFIED";
            failure ??= "OutsideDeclaredDomain";
        }
        else if (anyRefinement)
        {
            state = "REQUIRES_REFINEMENT";
        }
        else if (allCovered)
        {
            state = "COVERED";
        }
        else
        {
            state = "NOT_QUALIFIED";
            failure ??= "OutsideDeclaredDomain";
        }

        if (!inputBinding.Matches(preparedMesh, spatial, decodedField, processedField, neutral,
                height, documentAbsoluteTolerance, numericalMargin, contentIdentity))
        {
            state = "NOT_QUALIFIED";
            failure = "InputChangedDuringCoverage";
        }

        return new DisplaceSpatialFeatureResult(
            state, failure, Array.Empty<DisplaceSpatialFeatureResult.Witness>(),
            examinedFacetCount, unqualifiedFacetCount, rows, contentIdentity,
            cellsVisited, candidateCellCount, testOnlyWorkLimit, inputBinding,
            coarseCoverageRangeCache.PreprocessingSampleReads);
    }
}
