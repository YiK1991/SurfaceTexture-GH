using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Coverage gap rows, region certificate decisions and Auto Target Edge estimators.</summary>
internal static class DisplaceFeatureAnalysis
{
    /// <summary>
    /// The one no-established-bound coverage row shape. A facet whose computed interval was contradicted by its own
    /// observation, and a facet whose cells could not be bounded at all, publish the same row: the reason names the
    /// gap, the sampled residual and its witness are the only evidence, and there is no interval and no target edge
    /// to plan. The contradiction detail keeps the observation next to the computed bound it exceeded.
    /// </summary>
    internal static DisplaceSpatialFeatureResult.CoverageRow CoverageGapRow(
        int originalFaceIndex,
        string w7FacetIdentity,
        string? contentIdentity,
        DisplaceSpatialFeatureResult.Witness? maximumWitness,
        double? maximumPolynomialResidual,
        double? threshold,
        double numericalMargin,
        long candidateCellCount,
        long boundedCellCount,
        long cellsVisited,
        double? computedRegionBound,
        string? boundDetail)
    {
        if (computedRegionBound is double computedBound && maximumPolynomialResidual is double observed)
        {
            boundDetail = "observedResidualExceedsRegionBound;observed=" +
                observed.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                ";regionUpper=" + computedBound.ToString("R", System.Globalization.CultureInfo.InvariantCulture) +
                (boundDetail is null ? string.Empty : ";" + boundDetail);
        }

        return new DisplaceSpatialFeatureResult.CoverageRow(
            originalFaceIndex, w7FacetIdentity, contentIdentity, "REQUIRES_REFINEMENT",
            "ResidualBoundNotEstablished", maximumWitness, maximumPolynomialResidual, null, null,
            threshold, numericalMargin, candidateCellCount, boundedCellCount, cellsVisited, boundDetail);
    }

    /// <summary>
    /// One certificate decision for a bounded facet. An observation above the computed region bound is never a
    /// certificate: it proves the error is at least that large, not that the region is bounded, so the row gets no
    /// interval and stays a refinement demand. A computed bound the observation does not contradict keeps the rule
    /// that decided the row before R145.
    /// </summary>
    internal static (bool BoundNotEstablished, bool RowFails, string State, string? Failure,
        double? LowerBound, double? UpperBound, double? TargetEdge) DecideRegionCertificate(
        double maximumObservedResidual,
        double maximumUpperBound,
        double threshold,
        double numericalMargin,
        double maximumFacetEdge)
    {
        if (maximumObservedResidual > maximumUpperBound)
        {
            return (true, false, "REQUIRES_REFINEMENT", "ResidualBoundNotEstablished", null, null, null);
        }

        double lowerBound = Math.Max(0.0, maximumObservedResidual - numericalMargin);
        string state = lowerBound > threshold || maximumUpperBound > threshold
            ? "REQUIRES_REFINEMENT"
            : "COVERED";
        if (state != "REQUIRES_REFINEMENT")
        {
            return (false, false, state, null, lowerBound, maximumUpperBound, null);
        }

        double requestedEdge = maximumFacetEdge * (threshold / maximumUpperBound);
        if (!double.IsFinite(requestedEdge) || requestedEdge <= 0.0)
        {
            return (false, true, state, "ResidualTargetEdgeNotResolvable",
                lowerBound, maximumUpperBound, null);
        }

        double? targetEdge = Math.BitDecrement(requestedEdge);
        if (!double.IsFinite(targetEdge.Value) || targetEdge.Value <= 0.0 ||
            targetEdge.Value >= maximumFacetEdge)
        {
            return (false, true, state, "ResidualTargetEdgeNotResolvable",
                lowerBound, maximumUpperBound, null);
        }

        return (false, false, state, null, lowerBound, maximumUpperBound, targetEdge);
    }
    /// <summary>
    /// W3: produce the one Auto Target Edge estimate from the base/pre-refinement Mesh and the IP-03 resolved
    /// placement UV. Triangles use their native corner order; quads use the IP-06 W7 world-shortest physical
    /// facet (AC on a tie); any other face fails closed.
    /// </summary>
    internal static DisplaceTargetEdgeEstimate EstimateTargetEdge(Mesh mesh, int textureWidth, int textureHeight)
    {
        if (mesh is null || !mesh.IsValid || mesh.Vertices.Count == 0 || mesh.Faces.Count == 0 ||
            mesh.TextureCoordinates.Count != mesh.Vertices.Count)
        {
            return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.InvalidMesh);
        }

        if (textureWidth <= 0 || textureHeight <= 0 ||
            !double.IsFinite(textureWidth) || !double.IsFinite(textureHeight))
        {
            return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.TextureDimensionsInvalid);
        }

        var minimumFootprint = double.PositiveInfinity;
        var minimumRatio = double.PositiveInfinity;
        var anyTriangle = false;

        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            var face = mesh.Faces[faceIndex];
            if (face.IsTriangle)
            {
                var failure = DisplaceFacetMetrics.EvaluateFacet(
                    mesh, face.A, face.B, face.C, textureWidth, textureHeight,
                    ref minimumFootprint, ref minimumRatio, ref anyTriangle);
                if (failure is { } reason)
                {
                    return DisplaceTargetEdgeEstimate.Failed(reason);
                }
            }
            else if (face.IsQuad)
            {
                var world = DisplaceFacetMetrics.WorldCorners(mesh, face);
                var ac = world[0].DistanceTo(world[2]);
                var bd = world[1].DistanceTo(world[3]);
                if (!double.IsFinite(ac) || !double.IsFinite(bd))
                {
                    return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.NonFiniteCoordinate);
                }

                var failure = ac <= bd
                    ? DisplaceFacetMetrics.FirstFailure(
                        DisplaceFacetMetrics.EvaluateFacet(mesh, face.A, face.B, face.C, textureWidth, textureHeight,
                            ref minimumFootprint, ref minimumRatio, ref anyTriangle),
                        DisplaceFacetMetrics.EvaluateFacet(mesh, face.A, face.C, face.D, textureWidth, textureHeight,
                            ref minimumFootprint, ref minimumRatio, ref anyTriangle))
                    : DisplaceFacetMetrics.FirstFailure(
                        DisplaceFacetMetrics.EvaluateFacet(mesh, face.B, face.C, face.D, textureWidth, textureHeight,
                            ref minimumFootprint, ref minimumRatio, ref anyTriangle),
                        DisplaceFacetMetrics.EvaluateFacet(mesh, face.B, face.D, face.A, textureWidth, textureHeight,
                            ref minimumFootprint, ref minimumRatio, ref anyTriangle));
                if (failure is { } reason)
                {
                    return DisplaceTargetEdgeEstimate.Failed(reason);
                }
            }
            else
            {
                return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.UnsupportedFace);
            }
        }

        if (!anyTriangle || !double.IsFinite(minimumFootprint) || minimumFootprint <= 0.0)
        {
            return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.NoProductionTriangle);
        }

        return DisplaceTargetEdgeEstimate.Succeeded(minimumFootprint, minimumRatio);
    }

    /// <summary>
    /// B3-P2 W3: the one spatial Auto Target Edge estimate over each production facet's world tangent basis
    /// and the IP-04 angle-weighted topology-location normals used by the result path. It follows the same
    /// directed projections as IP-03, skips rank-one or below-threshold planes, and feeds the existing guard.
    /// </summary>
    internal static DisplaceTargetEdgeEstimate EstimateTargetEdgeSpatial(
        Mesh mesh,
        AutoSpatialMappingDefinition spatial,
        int textureWidth,
        int textureHeight)
    {
        if (mesh is null || !mesh.IsValid || mesh.Vertices.Count == 0 || mesh.Faces.Count == 0 || spatial is null)
        {
            return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.InvalidMesh);
        }

        if (textureWidth <= 0 || textureHeight <= 0 ||
            !double.IsFinite(textureWidth) || !double.IsFinite(textureHeight))
        {
            return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.TextureDimensionsInvalid);
        }

        for (int vertexIndex = 0; vertexIndex < mesh.Vertices.Count; vertexIndex++)
        {
            if (!DisplaceFacetMetrics.IsFinite(mesh.Vertices.Point3dAt(vertexIndex)))
            {
                return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.NonFiniteCoordinate);
            }
        }

        if (!DisplaceSpatialFrames.TryGetSpatialFrames(mesh, out int[] vertexGroups, out _,
                out double[] angleTotals, out Vector3d[] weightedNormals))
        {
            return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.UnsupportedFace);
        }

        var mappingNormals = new Vector3d[weightedNormals.Length];
        for (int group = 0; group < weightedNormals.Length; group++)
        {
            double length = weightedNormals[group].Length;
            if (!double.IsFinite(angleTotals[group]) || angleTotals[group] <= 0.0 ||
                !double.IsFinite(length) || length <= 0.0)
            {
                return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.UnsupportedFace);
            }

            mappingNormals[group] = weightedNormals[group] / length;
        }

        var minimumFootprint = double.PositiveInfinity;
        var minimumRatio = double.PositiveInfinity;
        var anyProjection = false;

        for (var faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            var face = mesh.Faces[faceIndex];
            if (face.IsTriangle)
            {
                var failure = DisplaceFacetMetrics.EvaluateSpatialFacet(
                    mesh.Vertices.Point3dAt(face.A),
                    mesh.Vertices.Point3dAt(face.B),
                    mesh.Vertices.Point3dAt(face.C),
                    mappingNormals[vertexGroups[face.A]],
                    mappingNormals[vertexGroups[face.B]],
                    mappingNormals[vertexGroups[face.C]],
                    spatial, textureWidth, textureHeight,
                    ref minimumFootprint, ref minimumRatio, ref anyProjection);
                if (failure is { } reason)
                {
                    return DisplaceTargetEdgeEstimate.Failed(reason);
                }
            }
            else if (face.IsQuad)
            {
                var a = mesh.Vertices.Point3dAt(face.A);
                var b = mesh.Vertices.Point3dAt(face.B);
                var c = mesh.Vertices.Point3dAt(face.C);
                var d = mesh.Vertices.Point3dAt(face.D);
                if (!DisplaceFacetMetrics.IsFinite(a) || !DisplaceFacetMetrics.IsFinite(b) || !DisplaceFacetMetrics.IsFinite(c) || !DisplaceFacetMetrics.IsFinite(d))
                {
                    return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.NonFiniteCoordinate);
                }

                var ac = a.DistanceTo(c);
                var bd = b.DistanceTo(d);
                if (!double.IsFinite(ac) || !double.IsFinite(bd))
                {
                    return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.NonFiniteCoordinate);
                }

                var failure = ac <= bd
                    ? DisplaceFacetMetrics.FirstFailure(
                        DisplaceFacetMetrics.EvaluateSpatialFacet(a, b, c,
                            mappingNormals[vertexGroups[face.A]], mappingNormals[vertexGroups[face.B]],
                            mappingNormals[vertexGroups[face.C]], spatial, textureWidth, textureHeight,
                            ref minimumFootprint, ref minimumRatio, ref anyProjection),
                        DisplaceFacetMetrics.EvaluateSpatialFacet(a, c, d,
                            mappingNormals[vertexGroups[face.A]], mappingNormals[vertexGroups[face.C]],
                            mappingNormals[vertexGroups[face.D]], spatial, textureWidth, textureHeight,
                            ref minimumFootprint, ref minimumRatio, ref anyProjection))
                    : DisplaceFacetMetrics.FirstFailure(
                        DisplaceFacetMetrics.EvaluateSpatialFacet(b, c, d,
                            mappingNormals[vertexGroups[face.B]], mappingNormals[vertexGroups[face.C]],
                            mappingNormals[vertexGroups[face.D]], spatial, textureWidth, textureHeight,
                            ref minimumFootprint, ref minimumRatio, ref anyProjection),
                        DisplaceFacetMetrics.EvaluateSpatialFacet(b, d, a,
                            mappingNormals[vertexGroups[face.B]], mappingNormals[vertexGroups[face.D]],
                            mappingNormals[vertexGroups[face.A]], spatial, textureWidth, textureHeight,
                            ref minimumFootprint, ref minimumRatio, ref anyProjection));
                if (failure is { } reason)
                {
                    return DisplaceTargetEdgeEstimate.Failed(reason);
                }
            }
            else
            {
                return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.UnsupportedFace);
            }
        }

        if (!anyProjection || !double.IsFinite(minimumFootprint) || minimumFootprint <= 0.0)
        {
            return DisplaceTargetEdgeEstimate.Failed(DisplaceTargetEdgeFailure.NoProductionTriangle);
        }

        return DisplaceTargetEdgeEstimate.Succeeded(minimumFootprint, minimumRatio);
    }

    /// <summary>
    /// Emits bounded same-field material-point witnesses using the IP-04 angle-weighted continuity frame.
    /// It evaluates vertices, edge midpoints and centroid only; no observations means coverage is unknown,
    /// never that a facet needs no split.
    /// </summary>
    internal static DisplaceSpatialFeatureResult AnalyzeSpatialFeatures(
        Mesh preparedMesh,
        AutoSpatialMappingDefinition spatial,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentAbsoluteTolerance)
    {
        static DisplaceSpatialFeatureResult Failed(string reason, int examined = 0, int unqualified = 0) =>
            new("FAILED", reason, Array.Empty<DisplaceSpatialFeatureResult.Witness>(), examined, unqualified);

        if (preparedMesh is null || spatial is null || processedField is null)
        {
            return Failed("InvalidInput");
        }

        if (!preparedMesh.IsValid || preparedMesh.Vertices.Count == 0 || preparedMesh.Faces.Count == 0)
        {
            return Failed("InvalidMesh");
        }

        if (!double.IsFinite(height) || !double.IsFinite(documentAbsoluteTolerance) ||
            documentAbsoluteTolerance <= 0.0 ||
            (neutral != TextureNeutral.Black && neutral != TextureNeutral.MidGray))
        {
            return Failed("InvalidToleranceHeightOrNeutral");
        }

        if (!DisplaceSpatialFrames.TryGetSpatialFrames(preparedMesh,
                out int[] vertexGroups, out Point3d[] groupPositions,
                out double[] angleTotals, out Vector3d[] weightedNormals) ||
            groupPositions.Length != angleTotals.Length || groupPositions.Length != weightedNormals.Length)
        {
            return Failed("ContinuityFrameNotQualified");
        }

        var groupNormals = new Vector3d[weightedNormals.Length];
        for (int group = 0; group < weightedNormals.Length; group++)
        {
            double length = weightedNormals[group].Length;
            if (!double.IsFinite(angleTotals[group]) || angleTotals[group] <= 0.0 ||
                !double.IsFinite(length) || length <= 0.0)
            {
                return Failed("ContinuityNormalNotQualified");
            }

            groupNormals[group] = weightedNormals[group] / length;
            if (!DisplaceFacetMetrics.IsFinite(groupNormals[group]))
            {
                return Failed("ContinuityNormalNotQualified");
            }
        }

        var witnesses = new List<DisplaceSpatialFeatureResult.Witness>();
        int examinedFacetCount = 0;
        int unqualifiedFacetCount = 0;
        bool witnessObserved = false;
        string? failure = null;

        bool TryTarget(Point3d point, Vector3d normal, out double target)
        {
            target = 0.0;
            return spatial.TryProject(point.X, point.Y, point.Z,
                    normal.X, normal.Y, normal.Z, out SpatialProjectionCoordinates coordinates) &&
                processedField.TryDisplacement(coordinates, neutral, height, out target) &&
                double.IsFinite(target);
        }

        bool TryTriangle(int faceIndex, string facetIdentity, int indexA, int indexB, int indexC)
        {
            examinedFacetCount++;
            Point3d[] sourcePoints =
            {
                preparedMesh.Vertices.Point3dAt(indexA),
                preparedMesh.Vertices.Point3dAt(indexB),
                preparedMesh.Vertices.Point3dAt(indexC)
            };
            Point3d[] mapPoints =
            {
                groupPositions[vertexGroups[indexA]],
                groupPositions[vertexGroups[indexB]],
                groupPositions[vertexGroups[indexC]]
            };
            Vector3d[] normals =
            {
                groupNormals[vertexGroups[indexA]],
                groupNormals[vertexGroups[indexB]],
                groupNormals[vertexGroups[indexC]]
            };
            if (sourcePoints.Any(point => !DisplaceFacetMetrics.IsFinite(point)) || mapPoints.Any(point => !DisplaceFacetMetrics.IsFinite(point)) ||
                normals.Any(normal => !DisplaceFacetMetrics.IsFinite(normal)))
            {
                unqualifiedFacetCount++;
                return true;
            }

            double[] cornerTargets = new double[3];
            for (int corner = 0; corner < 3; corner++)
            {
                if (!TryTarget(mapPoints[corner], normals[corner], out cornerTargets[corner]))
                {
                    failure = "ProjectionOrDisplacementFailed";
                    return false;
                }
            }

            (string Name, double A, double B, double C)[] probes =
            {
                ("A", 1.0, 0.0, 0.0), ("B", 0.0, 1.0, 0.0), ("C", 0.0, 0.0, 1.0),
                ("AB", 0.5, 0.5, 0.0), ("BC", 0.0, 0.5, 0.5),
                ("CA", 0.5, 0.0, 0.5), ("Centroid", 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0)
            };
            foreach (var probe in probes)
            {
                double la = probe.A;
                double lb = probe.B;
                double lc = probe.C;
                Point3d sourcePoint = new(
                    (la * sourcePoints[0].X) + (lb * sourcePoints[1].X) + (lc * sourcePoints[2].X),
                    (la * sourcePoints[0].Y) + (lb * sourcePoints[1].Y) + (lc * sourcePoints[2].Y),
                    (la * sourcePoints[0].Z) + (lb * sourcePoints[1].Z) + (lc * sourcePoints[2].Z));
                Point3d mapPoint = new(
                    (la * mapPoints[0].X) + (lb * mapPoints[1].X) + (lc * mapPoints[2].X),
                    (la * mapPoints[0].Y) + (lb * mapPoints[1].Y) + (lc * mapPoints[2].Y),
                    (la * mapPoints[0].Z) + (lb * mapPoints[1].Z) + (lc * mapPoints[2].Z));
                Vector3d normal = (la * normals[0]) + (lb * normals[1]) + (lc * normals[2]);
                double normalLength = normal.Length;
                if (!DisplaceFacetMetrics.IsFinite(sourcePoint) || !DisplaceFacetMetrics.IsFinite(mapPoint) ||
                    !double.IsFinite(normalLength) || normalLength <= 0.0)
                {
                    failure = "ContinuityNormalInterpolationNotQualified";
                    return false;
                }

                normal /= normalLength;
                if (!TryTarget(mapPoint, normal, out double target))
                {
                    failure = "ProjectionOrDisplacementFailed";
                    return false;
                }

                double interpolant = (la * cornerTargets[0]) + (lb * cornerTargets[1]) + (lc * cornerTargets[2]);
                double residual = target - interpolant;
                if (!double.IsFinite(interpolant) || !double.IsFinite(residual))
                {
                    failure = "NonFiniteWitness";
                    return false;
                }

                witnesses.Add(new DisplaceSpatialFeatureResult.Witness(
                    faceIndex, facetIdentity, probe.Name, sourcePoint, interpolant, target, residual));
                witnessObserved |= Math.Abs(residual) > documentAbsoluteTolerance;
            }

            return true;
        }

        for (int faceIndex = 0; faceIndex < preparedMesh.Faces.Count; faceIndex++)
        {
            MeshFace face = preparedMesh.Faces[faceIndex];
            if (face.IsTriangle)
            {
                if (!TryTriangle(faceIndex, "ABC", face.A, face.B, face.C))
                {
                    return Failed(failure!, examinedFacetCount, unqualifiedFacetCount);
                }
            }
            else if (face.IsQuad)
            {
                // The canonical triangle view is owned by WholeMeshTrianglePreparation, so this loop no
                // longer re-derives which diagonal the quad splits on.
                if (!WholeMeshTrianglePreparation.TryDescribeFace(preparedMesh, faceIndex,
                        out WholeMeshTrianglePreparation.FacetTriangle[] quadFacets) ||
                    quadFacets.Length != 2)
                {
                    examinedFacetCount += 2;
                    unqualifiedFacetCount += 2;
                    continue;
                }

                foreach (WholeMeshTrianglePreparation.FacetTriangle facet in quadFacets)
                {
                    if (!TryTriangle(faceIndex, facet.FacetIdentity, facet.A, facet.B, facet.C))
                    {
                        return Failed(failure!, examinedFacetCount, unqualifiedFacetCount);
                    }
                }
            }
            else
            {
                examinedFacetCount++;
                unqualifiedFacetCount++;
            }
        }

        return new DisplaceSpatialFeatureResult(
            witnessObserved ? "WITNESS_OBSERVED" : "NO_WITNESS_OBSERVED_COVERAGE_UNKNOWN",
            null, witnesses, examinedFacetCount, unqualifiedFacetCount);
    }
}
