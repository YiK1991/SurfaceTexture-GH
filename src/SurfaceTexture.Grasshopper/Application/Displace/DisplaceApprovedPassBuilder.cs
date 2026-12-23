using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Approved refinement pass builder and lineage committer (Stage 2 splits).</summary>
internal static class DisplaceApprovedPassBuilder
{
    internal static bool TryBuildApprovedPass(
        Mesh workingMesh,
        W5PassCandidate candidate,
        W4CandidateDecision admission,
        PreparedGeometryItem? sourcePrepared,
        out Mesh? refinedMesh,
        out W5RefinementBirth? birth,
        out W5NativeLineage? nativeLineage,
        out DisplaceRefinementFailure failure,
        out W5FacetKey? failureMarkFacet,
        out string? failureDetail,
        out string? topologyTrace)
    {
        refinedMesh = null;
        birth = null;
        nativeLineage = null;
        failureMarkFacet = null;
        failureDetail = null;
        bool[] sourcePlaced = new bool[candidate.VertexCountAfter];
        // Bound once for this pass: every mark asks the same seam where the original surface is.
        SourcePointEvaluator? sourceBirthEvaluator = SourcePointEvaluator.TryCreate(sourcePrepared);
        if (candidate.CurrentBirth?.SourcePlacedByCurrentVertex is { } inheritedPlacement)
        {
            // A vertex born on the surface in an earlier pass does not stop being one: carry the flag forward, or a
            // later pass would hold it to the coarse chord again.
            System.Array.Copy(inheritedPlacement, sourcePlaced,
                Math.Min(inheritedPlacement.Length, sourcePlaced.Length));
        }
        failure = DisplaceRefinementFailure.NativeBuildNotQualified;
        topologyTrace = null;
        if (workingMesh is null || candidate is null || admission is null ||
            admission.State != W4CandidateState.Admitted || !admission.MatchesCandidate(candidate) ||
            !ReferenceEquals(candidate.BoundMesh, workingMesh) ||
            (candidate.CurrentBirth is null
                ? candidate.CurrentNativeLineage is null
                    ? !ReferenceEquals(candidate.OriginalPreparedMesh, workingMesh)
                    : candidate.OriginalSourceMap is not null ||
                      !DisplaceNativeLineageValidator.TryValidateNativeLineage(candidate.OriginalPreparedMesh, workingMesh,
                          candidate.CurrentNativeLineage, candidate.NumericalMargin)
                : candidate.CurrentNativeLineage is not null || candidate.OriginalSourceMap is null ||
                  !DisplaceBirthSeeding.HasLegacyFacetLineage(candidate.OriginalPreparedMesh, workingMesh, candidate.CurrentBirth) ||
                  !DisplaceNativeLineageBuilder.TryValidateBirth(candidate.OriginalPreparedMesh, workingMesh, candidate.CurrentBirth,
                      candidate.OriginalSourceMap, candidate.NumericalMargin, sourcePrepared, requiresSourceProvenance: true)) ||
            !workingMesh.IsValid ||
            !DisplaceDemandPolicy.TryValidateCoverageRows(candidate.Coverage, workingMesh, candidate.ContentIdentity,
                candidate.NumericalMargin, requireCovered: false, out var rowsByFacet))
        {
            failure = DisplaceRefinementFailure.StaleCandidate;
            return false;
        }

        DisplaceSpatialInputBinding? inputBinding = candidate.Coverage.InputBinding;
        if (inputBinding is null || !inputBinding.Matches(workingMesh, candidate.Spatial,
                candidate.DecodedField, candidate.ProcessedField, candidate.Neutral, candidate.Height,
                candidate.DocumentTolerance, candidate.NumericalMargin, candidate.ContentIdentity))
        {
            failure = DisplaceRefinementFailure.StaleCandidate;
            return false;
        }

        int[] affectedFaces = candidate.PlannedChildren.Select(child => child.ParentCurrentFace)
            .Distinct().OrderBy(face => face).ToArray();
        if (!DisplaceCandidateIncidence.TryMeasureCandidateIncidence(workingMesh, affectedFaces, candidate.PlannedChildren,
                candidate.EdgeMarks, candidate.InteriorMarks, candidate.OriginalPreparedMesh,
                candidate.CurrentBirth, candidate.CurrentNativeLineage,
                candidate.OriginalSourceMap, candidate.NumericalMargin,
                out int vertexBefore, out int edgeBefore, out int faceBefore,
                out int vertexAfter, out int edgeAfter, out int faceAfter, out _,
                sourcePrepared: sourcePrepared) ||
            vertexBefore != candidate.VertexCountBefore || edgeBefore != candidate.EdgeCountBefore ||
            faceBefore != candidate.FaceCountBefore || vertexAfter != candidate.VertexCountAfter ||
            edgeAfter != candidate.EdgeCountAfter || faceAfter != candidate.FaceCountAfter)
        {
            failure = DisplaceRefinementFailure.UnsafeAdjacency;
            return false;
        }

        var childrenByFacet = new Dictionary<W5FacetKey, List<W5PlannedChild>>();
        foreach (W5PlannedChild child in candidate.PlannedChildren)
        {
            int expectedOriginalFace = candidate.CurrentNativeLineage?.OriginalFaceByCurrentFace[
                child.ParentCurrentFace] ?? candidate.CurrentBirth?.OriginalFaceByCurrentFace[
                child.ParentCurrentFace] ?? child.ParentCurrentFace;
            if (!rowsByFacet.TryGetValue(new W5FacetKey(child.ParentCurrentFace, child.W7FacetIdentity),
                    out DisplaceSpatialFeatureResult.CoverageRow? sourceRow) ||
                child.OriginalPreparedFace != expectedOriginalFace ||
                sourceRow.State is not "REQUIRES_REFINEMENT" and not "COVERED" ||
                (candidate.OriginalSourceMap is null
                    ? child.SourceFaceIndex.HasValue || child.SourceUv is not null
                    : child.SourceFaceIndex != (candidate.CurrentBirth?.SourceFaceByCurrentFace[
                          child.ParentCurrentFace] ?? candidate.OriginalSourceMap.SourceFaceIndexByMeshFace[
                          child.ParentCurrentFace]) ||
                      child.SourceUv is null))
            {
                failure = DisplaceRefinementFailure.FinalCoverageNotQualified;
                return false;
            }

            var facetKey = new W5FacetKey(child.ParentCurrentFace, child.W7FacetIdentity);
            if (!childrenByFacet.TryGetValue(facetKey, out List<W5PlannedChild>? children))
            {
                children = new List<W5PlannedChild>();
                childrenByFacet.Add(facetKey, children);
            }

            children.Add(child);
        }

        var expectedFacets = new HashSet<W5FacetKey>();
        foreach (int faceIndex in affectedFaces)
        {
            if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(workingMesh, faceIndex, out string[] identities))
            {
                failure = DisplaceRefinementFailure.FinalCoverageNotQualified;
                return false;
            }

            foreach (string identity in identities)
            {
                expectedFacets.Add(new W5FacetKey(faceIndex, identity));
            }
        }

        if (!childrenByFacet.Keys.ToHashSet().SetEquals(expectedFacets))
        {
            failure = DisplaceRefinementFailure.FinalCoverageNotQualified;
            return false;
        }

        if (candidate.OriginalSourceMap is not null &&
            !DisplaceBirthSeeding.TrySeedBirth(sourcePrepared, candidate.OriginalPreparedMesh, workingMesh, candidate.OriginalSourceMap,
                candidate.CurrentBirth, candidate.NumericalMargin,
                out _, out _, out _, out _, out _))
        {
            failure = DisplaceRefinementFailure.SourceBirthNotQualified;
            return false;
        }

        Mesh? staging = null;
        try
        {
            staging = workingMesh.DuplicateMesh();
            if (staging is null || !staging.IsValid || staging.Vertices.Count != vertexBefore ||
                staging.Faces.Count != faceBefore)
            {
                return false;
            }

            if (candidate.CurrentBirth is not null || candidate.OriginalSourceMap is not null)
            {
                staging.Vertices.UseDoublePrecisionVertices = true;
            }

            var initialTextureUvCount = workingMesh.TextureCoordinates.Count;
            bool copyTextureUv = initialTextureUvCount == vertexBefore;
            for (int index = 0; index < candidate.EdgeMarks.Count; index++)
            {
                W5EdgeMark mark = candidate.EdgeMarks[index];
                if (mark.VertexA < 0 || mark.VertexA >= vertexBefore ||
                    mark.VertexB < 0 || mark.VertexB >= vertexBefore || mark.VertexA == mark.VertexB ||
                    !double.IsFinite(mark.T) || mark.T <= 0.0 || mark.T >= 1.0)
                {
                    failure = DisplaceRefinementFailure.StoragePrecisionNotQualified;
                    failureMarkFacet = new W5FacetKey(mark.ParentCurrentFace, mark.W7FacetIdentity);
                    failureDetail = FormattableString.Invariant(
                        $"{DisplaceQuality.BuildFailureEdgeParameterNotRepresentable}:edgeMark[{index}]:facet={DisplaceDemandPolicy.DescribeBuildFacet(failureMarkFacet.Value)}:originalPreparedFace={mark.OriginalPreparedFace}:vertexA={mark.VertexA}:vertexB={mark.VertexB}:t={DisplaceDemandPolicy.DescribeBuildDouble(mark.T)}:vertexBefore={vertexBefore}");
                    return false;
                }

                Point3d edgeA = workingMesh.Vertices.Point3dAt(mark.VertexA);
                Point3d edgeB = workingMesh.Vertices.Point3dAt(mark.VertexB);
                double edgeStartWeight = 1.0 - mark.T;
                var expected = new Point3d(
                    (edgeStartWeight * edgeA.X) + (mark.T * edgeB.X),
                    (edgeStartWeight * edgeA.Y) + (mark.T * edgeB.Y),
                    (edgeStartWeight * edgeA.Z) + (mark.T * edgeB.Z));
                if (!DisplaceFacetMetrics.IsFinite(edgeA) || !DisplaceFacetMetrics.IsFinite(edgeB) || !DisplaceFacetMetrics.IsFinite(expected))
                {
                    failure = DisplaceRefinementFailure.StoragePrecisionNotQualified;
                    failureMarkFacet = new W5FacetKey(mark.ParentCurrentFace, mark.W7FacetIdentity);
                    failureDetail = FormattableString.Invariant(
                        $"{DisplaceQuality.BuildFailureEdgeGeometryNotFinite}:edgeMark[{index}]:facet={DisplaceDemandPolicy.DescribeBuildFacet(failureMarkFacet.Value)}:originalPreparedFace={mark.OriginalPreparedFace}:vertexA={mark.VertexA}:vertexB={mark.VertexB}:t={DisplaceDemandPolicy.DescribeBuildDouble(mark.T)}:edgeA={DisplaceDemandPolicy.DescribeBuildPoint(edgeA)}:edgeB={DisplaceDemandPolicy.DescribeBuildPoint(edgeB)}:expected={DisplaceDemandPolicy.DescribeBuildPoint(expected)}");
                    return false;
                }

                // The child belongs on the original surface where the source can be evaluated; the chord is what a
                // mesh without a live source can offer. A surface point is only sanity-bounded by the parent edge
                // length, which still catches a wrong source parameter.
                Point3d placed = DisplaceReportingAndFacets.TrySelectSurfaceBirthPoint(sourceBirthEvaluator, mark.OriginalPreparedFace, mark.SourceUv,
                    expected, out DisplaceReportingAndFacets.SourceBirthOutcome outcome);
                bool placementProven = outcome == DisplaceReportingAndFacets.SourceBirthOutcome.Evaluated
                    ? DisplaceFacetMetrics.IsFinite(placed) && placed.DistanceTo(expected) <= edgeA.DistanceTo(edgeB)
                    : DisplaceNativeLineageBuilder.IsPointWithinWorldMargin(mark.SourceMaterialPoint, expected, candidate.NumericalMargin);
                if (!placementProven)
                {
                    failure = DisplaceRefinementFailure.StoragePrecisionNotQualified;
                    failureMarkFacet = new W5FacetKey(mark.ParentCurrentFace, mark.W7FacetIdentity);
                    failureDetail = FormattableString.Invariant(
                        $"{DisplaceQuality.BuildFailureEdgeSourcePlacementNotProven}:edgeMark[{index}]:facet={DisplaceDemandPolicy.DescribeBuildFacet(failureMarkFacet.Value)}:originalPreparedFace={mark.OriginalPreparedFace}:outcome={outcome}:sourceUv={(mark.SourceUv is Point2d placementUv ? DisplaceDemandPolicy.DescribeBuildPoint2d(placementUv) : "null")}:placed={DisplaceDemandPolicy.DescribeBuildPoint(placed)}:expected={DisplaceDemandPolicy.DescribeBuildPoint(expected)}:distance={DisplaceDemandPolicy.DescribeBuildDouble(placed.DistanceTo(expected))}:parentEdgeLength={DisplaceDemandPolicy.DescribeBuildDouble(edgeA.DistanceTo(edgeB))}:sourceMaterialPoint={DisplaceDemandPolicy.DescribeBuildPoint(mark.SourceMaterialPoint)}:numericalMargin={DisplaceDemandPolicy.DescribeBuildDouble(candidate.NumericalMargin)}");
                    return false;
                }

                int token = vertexBefore + index;
                sourcePlaced[token] = outcome == DisplaceReportingAndFacets.SourceBirthOutcome.Evaluated;
                int added = staging.Vertices.Add(placed);
                bool storedPointQualified = DisplaceNativeLineageBuilder.IsStoredPointQualified(staging, token,
                    placed, candidate.NumericalMargin);
                Point2d edgeUv = Point2d.Unset;
                bool textureUvQualified = !copyTextureUv ||
                    (DisplaceNativeLineageBuilder.TryInterpolateTextureUv(workingMesh, mark, out edgeUv) &&
                     DisplaceNativeLineageBuilder.AddTextureUv(staging, edgeUv));
                if (added != token || !storedPointQualified || !textureUvQualified)
                {
                    Point3d actual = token >= 0 && token < staging.Vertices.Count
                        ? staging.Vertices.Point3dAt(token)
                        : Point3d.Unset;
                    failure = DisplaceRefinementFailure.StoragePrecisionNotQualified;
                    failureMarkFacet = new W5FacetKey(mark.ParentCurrentFace, mark.W7FacetIdentity);
                    failureDetail = FormattableString.Invariant(
                        $"{DisplaceQuality.BuildFailureEdgeStorageNotQualified}:edgeMark[{index}]:facet={DisplaceDemandPolicy.DescribeBuildFacet(failureMarkFacet.Value)}:originalPreparedFace={mark.OriginalPreparedFace}:expectedToken={token}:added={added}:storedPointQualified={storedPointQualified}:textureUvQualified={textureUvQualified}:copyTextureUv={copyTextureUv}:placed={DisplaceDemandPolicy.DescribeBuildPoint(placed)}:stored={DisplaceDemandPolicy.DescribeBuildPoint(actual)}:textureUv={DisplaceDemandPolicy.DescribeBuildPoint2d(edgeUv)}:numericalMargin={DisplaceDemandPolicy.DescribeBuildDouble(candidate.NumericalMargin)}");
                    return false;
                }
            }

            for (int index = 0; index < candidate.InteriorMarks.Count; index++)
            {
                W5InteriorMark mark = candidate.InteriorMarks[index];
                if (mark.ParentCurrentFace < 0 || mark.ParentCurrentFace >= faceBefore ||
                    mark.ParentLambda.Count != 3 ||
                    !DisplaceReportingAndFacets.TryGetW7FacetCorners(workingMesh, mark.ParentCurrentFace, mark.W7FacetIdentity,
                        out int[] facetCorners))
                {
                    failure = DisplaceRefinementFailure.StoragePrecisionNotQualified;
                    failureMarkFacet = new W5FacetKey(mark.ParentCurrentFace, mark.W7FacetIdentity);
                    failureDetail = FormattableString.Invariant(
                        $"{DisplaceQuality.BuildFailureInteriorBarycentricNotRepresentable}:interiorMark[{index}]:facet={DisplaceDemandPolicy.DescribeBuildFacet(failureMarkFacet.Value)}:originalPreparedFace={mark.OriginalPreparedFace}:parentCurrentFace={mark.ParentCurrentFace}:faceBefore={faceBefore}:parentLambdaCount={mark.ParentLambda.Count}:parentLambda=[{string.Join(",", mark.ParentLambda.Select(DisplaceDemandPolicy.DescribeBuildDouble))}]");
                    return false;
                }

                Point3d parentA = workingMesh.Vertices.Point3dAt(facetCorners[0]);
                Point3d parentB = workingMesh.Vertices.Point3dAt(facetCorners[1]);
                Point3d parentC = workingMesh.Vertices.Point3dAt(facetCorners[2]);
                double lambdaA = mark.ParentLambda[0];
                double lambdaB = mark.ParentLambda[1];
                double lambdaC = mark.ParentLambda[2];
                double lambdaSum = lambdaA + lambdaB + lambdaC;
                var expected = new Point3d(
                    (lambdaA * parentA.X) + (lambdaB * parentB.X) + (lambdaC * parentC.X),
                    (lambdaA * parentA.Y) + (lambdaB * parentB.Y) + (lambdaC * parentC.Y),
                    (lambdaA * parentA.Z) + (lambdaB * parentB.Z) + (lambdaC * parentC.Z));
                if (!double.IsFinite(lambdaA) || !double.IsFinite(lambdaB) || !double.IsFinite(lambdaC) ||
                    Math.Abs(lambdaSum - 1.0) > 1.0e-12 || !DisplaceFacetMetrics.IsFinite(parentA) || !DisplaceFacetMetrics.IsFinite(parentB) ||
                    !DisplaceFacetMetrics.IsFinite(parentC) || !DisplaceFacetMetrics.IsFinite(expected) ||
                    !DisplaceNativeLineageBuilder.IsPointWithinWorldMargin(mark.SourceMaterialPoint, expected, candidate.NumericalMargin))
                {
                    failure = DisplaceRefinementFailure.StoragePrecisionNotQualified;
                    failureMarkFacet = new W5FacetKey(mark.ParentCurrentFace, mark.W7FacetIdentity);
                    failureDetail = FormattableString.Invariant(
                        $"{DisplaceQuality.BuildFailureInteriorBarycentricNotRepresentable}:interiorMark[{index}]:facet={DisplaceDemandPolicy.DescribeBuildFacet(failureMarkFacet.Value)}:originalPreparedFace={mark.OriginalPreparedFace}:parentLambda=[{DisplaceDemandPolicy.DescribeBuildDouble(lambdaA)},{DisplaceDemandPolicy.DescribeBuildDouble(lambdaB)},{DisplaceDemandPolicy.DescribeBuildDouble(lambdaC)}]:lambdaSum={DisplaceDemandPolicy.DescribeBuildDouble(lambdaSum)}:parentA={DisplaceDemandPolicy.DescribeBuildPoint(parentA)}:parentB={DisplaceDemandPolicy.DescribeBuildPoint(parentB)}:parentC={DisplaceDemandPolicy.DescribeBuildPoint(parentC)}:expected={DisplaceDemandPolicy.DescribeBuildPoint(expected)}:sourceMaterialPoint={DisplaceDemandPolicy.DescribeBuildPoint(mark.SourceMaterialPoint)}:numericalMargin={DisplaceDemandPolicy.DescribeBuildDouble(candidate.NumericalMargin)}");
                    return false;
                }

                double parentEdgeScale = Math.Max(parentA.DistanceTo(parentB),
                    Math.Max(parentB.DistanceTo(parentC), parentC.DistanceTo(parentA)));
                Point3d interiorPlaced = DisplaceReportingAndFacets.TrySelectSurfaceBirthPoint(sourceBirthEvaluator, mark.OriginalPreparedFace, mark.SourceUv,
                    expected, out DisplaceReportingAndFacets.SourceBirthOutcome interiorOutcome);
                if (!DisplaceFacetMetrics.IsFinite(interiorPlaced) || interiorPlaced.DistanceTo(expected) > parentEdgeScale)
                {
                    failure = DisplaceRefinementFailure.StoragePrecisionNotQualified;
                    failureMarkFacet = new W5FacetKey(mark.ParentCurrentFace, mark.W7FacetIdentity);
                    failureDetail = FormattableString.Invariant(
                        $"{DisplaceQuality.BuildFailureInteriorSourcePlacementNotProven}:interiorMark[{index}]:facet={DisplaceDemandPolicy.DescribeBuildFacet(failureMarkFacet.Value)}:originalPreparedFace={mark.OriginalPreparedFace}:outcome={interiorOutcome}:sourceUv={(mark.SourceUv is Point2d placementUv ? DisplaceDemandPolicy.DescribeBuildPoint2d(placementUv) : "null")}:placed={DisplaceDemandPolicy.DescribeBuildPoint(interiorPlaced)}:expected={DisplaceDemandPolicy.DescribeBuildPoint(expected)}:distance={DisplaceDemandPolicy.DescribeBuildDouble(interiorPlaced.DistanceTo(expected))}:parentEdgeScale={DisplaceDemandPolicy.DescribeBuildDouble(parentEdgeScale)}");
                    return false;
                }

                sourcePlaced[vertexBefore + candidate.EdgeMarks.Count + index] =
                    interiorOutcome == DisplaceReportingAndFacets.SourceBirthOutcome.Evaluated;
                int added = staging.Vertices.Add(interiorPlaced);
                int token = vertexBefore + candidate.EdgeMarks.Count + index;
                Point2d interiorUv = Point2d.Unset;
                bool interiorStored = added == token && DisplaceNativeLineageBuilder.IsStoredPointQualified(staging, token,
                    interiorPlaced, candidate.NumericalMargin);
                bool interiorTextureUv = !copyTextureUv ||
                    (interiorStored && DisplaceNativeLineageBuilder.TryInterpolateTextureUv(workingMesh, mark, out interiorUv) &&
                     DisplaceNativeLineageBuilder.AddTextureUv(staging, interiorUv));
                // The UV check short-circuits when there is nothing to copy onto or no stored point to copy it for,
                // so the trace says skipped instead of reporting a decision it never made.
                string interiorTextureUvCheck = !copyTextureUv
                    ? "skipped:TextureUvNotCopied"
                    : !interiorStored
                        ? "skipped:StoredPointNotQualified"
                        : interiorTextureUv ? "passed" : "failed";
                if (added != token || !interiorStored || !interiorTextureUv)
                {
                    Point3d actual = token >= 0 && token < staging.Vertices.Count
                        ? staging.Vertices.Point3dAt(token)
                        : Point3d.Unset;
                    failure = DisplaceRefinementFailure.StoragePrecisionNotQualified;
                    failureMarkFacet = new W5FacetKey(mark.ParentCurrentFace, mark.W7FacetIdentity);
                    failureDetail = FormattableString.Invariant(
                        $"{DisplaceQuality.BuildFailureInteriorStorageNotQualified}:interiorMark[{index}]:facet={DisplaceDemandPolicy.DescribeBuildFacet(failureMarkFacet.Value)}:originalPreparedFace={mark.OriginalPreparedFace}:expectedToken={token}:added={added}:storedPointQualified={interiorStored}:textureUvCheck={interiorTextureUvCheck}:copyTextureUv={copyTextureUv}:placed={DisplaceDemandPolicy.DescribeBuildPoint(interiorPlaced)}:stored={DisplaceDemandPolicy.DescribeBuildPoint(actual)}:textureUv={DisplaceDemandPolicy.DescribeBuildPoint2d(interiorUv)}:numericalMargin={DisplaceDemandPolicy.DescribeBuildDouble(candidate.NumericalMargin)}");
                    return false;
                }
            }

            if (copyTextureUv && staging.TextureCoordinates.Count != vertexAfter)
            {
                failure = DisplaceRefinementFailure.StoragePrecisionNotQualified;
                failureDetail = FormattableString.Invariant(
                    $"{DisplaceQuality.BuildFailureTextureCoordinatesNotQualified}:textureCoordinates:stored={staging.TextureCoordinates.Count}:expected={vertexAfter}");
                return false;
            }

            staging.Faces.Clear();
            staging.ClearSurfaceData();
            var finalOriginalFace = new int[faceAfter];
            var finalSourceFace = candidate.OriginalSourceMap is null ? null : new int[faceAfter];
            IReadOnlyList<GeometrySourceSide>? sideSource = candidate.OriginalSourceMap?.SourceSideByMeshFace;
            var finalSourceSide = sideSource is not null && sideSource.Count > 0
                ? new GeometrySourceSide[faceAfter]
                : null;
            var finalParentFace = new int[faceAfter];
            var finalFacetIdentity = new string[faceAfter];
            var finalLambda = new double[checked(faceAfter * DisplaceQuality.LambdaStride * DisplaceQuality.LambdaComponents)];
            double[] seedLambda = Array.Empty<double>();
            int[] seedSourceFaces = Array.Empty<int>();
            Point2d[]? sourceUv = null;
            int[] quadDiagonal = Array.Empty<int>();
            int[] seedOriginalFaces = Array.Empty<int>();
            if (candidate.OriginalSourceMap is not null &&
                !DisplaceBirthSeeding.TrySeedBirth(sourcePrepared, candidate.OriginalPreparedMesh, workingMesh, candidate.OriginalSourceMap,
                    candidate.CurrentBirth, candidate.NumericalMargin, out seedOriginalFaces,
                    out seedSourceFaces, out sourceUv, out quadDiagonal, out seedLambda))
            {
                failure = DisplaceRefinementFailure.SourceBirthNotQualified;
                return false;
            }

            bool ok = DisplaceApprovedPassCommit.AssembleAndVerify(
                workingMesh, candidate, sourcePrepared, staging, sourcePlaced, faceBefore, faceAfter,
                childrenByFacet, finalParentFace, finalOriginalFace, finalFacetIdentity, finalSourceFace,
                finalSourceSide, finalLambda, seedOriginalFaces, seedSourceFaces, sourceUv, quadDiagonal,
                seedLambda, sideSource, vertexBefore, vertexAfter, edgeAfter, out refinedMesh, out birth, out nativeLineage, out failure, out failureDetail, out topologyTrace);
            if (ok) { staging = null; }
            return ok;
        }
        catch (Exception)
        {
            failure = DisplaceRefinementFailure.NativeBuildNotQualified;
            return false;
        }
        finally
        {
            staging?.Dispose();
        }

    }
}
