using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>W5 next-pass refinement planner (Stage 2 splits).</summary>
internal static class DisplaceNextPassPlanner
{
    internal static bool TryPlanNextPass(
        PreparedGeometryItem? sourcePrepared,
        Mesh originalPreparedMesh,
        Mesh currentUndisplacedMesh,
        W5RefinementBirth? currentBirth,
        W5NativeLineage? currentNativeLineage,
        BrepSourceEvaluationMap? originalSourceMap,
        DisplaceSpatialFeatureResult features,
        AutoSpatialMappingDefinition spatial,
        TextureField decodedField,
        SpatialProjectionField processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        double numericalMargin,
        long testOnlyPlanningWorkLimit,
        HashSet<string> excludedDemands,
        W5PlanningDiagnostic diagnostic,
        double? requestedMaximumEdge,
        bool manualTargetEdgeRequest,
        Dictionary<string, int>? dropLedger,
        out IReadOnlyList<(W5FacetKey Key, int[] Region, string? ExclusionKey)> acceptedRegions,
        out W5FacetKey? refusedPlanningFacet,
        out W5PassCandidate? candidate,
        out W5PlanningFailure failure)
    {
        acceptedRegions = Array.Empty<(W5FacetKey Key, int[] Region, string? ExclusionKey)>();
        refusedPlanningFacet = null;
        candidate = null;
        failure = W5PlanningFailure.InvalidSource;
        if (originalPreparedMesh is null || currentUndisplacedMesh is null || features is null ||
            spatial is null || decodedField is null || processedField is null ||
            !originalPreparedMesh.IsValid || !currentUndisplacedMesh.IsValid ||
            currentUndisplacedMesh.Faces.Count == 0 || currentUndisplacedMesh.Vertices.Count == 0 ||
            neutral is not TextureNeutral.Black and not TextureNeutral.MidGray ||
            !double.IsFinite(height) || !double.IsFinite(documentTolerance) || documentTolerance <= 0.0 ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0 || testOnlyPlanningWorkLimit < 0 ||
            string.IsNullOrWhiteSpace(features.ContentIdentity) || features.InputBinding is null ||
            !features.InputBinding.Matches(currentUndisplacedMesh, spatial, decodedField, processedField,
                neutral, height, documentTolerance, numericalMargin, features.ContentIdentity))
        {
            diagnostic.Record("the planning guards rejected this attempt at the input-binding test: one of the " +
                "inputs was missing or invalid, or the current Mesh no longer matches the field, mapping, neutral, " +
                "height or content identity that produced it");
            DisplaceReportingAndFacets.CountDrop(dropLedger, "plannerRejectedInputBinding");
            return false;
        }

        if ((currentBirth is null
                ? currentNativeLineage is null
                    ? !ReferenceEquals(originalPreparedMesh, currentUndisplacedMesh)
                    : originalSourceMap is not null ||
                      !DisplaceNativeLineageValidator.TryValidateNativeLineage(originalPreparedMesh, currentUndisplacedMesh,
                          currentNativeLineage, numericalMargin, diagnostic)
                : currentNativeLineage is not null || originalSourceMap is null ||
                      !DisplaceBirthSeeding.HasLegacyFacetLineage(originalPreparedMesh, currentUndisplacedMesh, currentBirth) ||
                      !DisplaceNativeLineageBuilder.TryValidateBirth(originalPreparedMesh, currentUndisplacedMesh, currentBirth,
                      originalSourceMap, numericalMargin, sourcePrepared, requiresSourceProvenance: true,
                      diagnostic: diagnostic)))
        {
            diagnostic.Record("the planning guards rejected this attempt at the identity test: the current Mesh cannot " +
                "be related to the prepared source by a valid birth, a valid native lineage, or identity");
            DisplaceReportingAndFacets.CountDrop(dropLedger, "plannerRejectedIdentityLineage");
            return false;
        }

        if (originalSourceMap is not null &&
            (originalSourceMap.SourceFaceIndexByMeshFace.Count != originalPreparedMesh.Faces.Count ||
             originalSourceMap.SurfaceParameterByMeshVertex.Count != originalPreparedMesh.Vertices.Count))
        {
            diagnostic.Record("the planning guards rejected this attempt at the source-map test: the map per-face or per-vertex table does not describe the prepared Mesh");
            DisplaceReportingAndFacets.CountDrop(dropLedger, "plannerRejectedSourceMapTable");
            return false;
        }

        if (features.State == "COVERED")
        {
            DisplaceReportingAndFacets.CountDrop(dropLedger, "coverageAlreadyCovered");
            failure = W5PlanningFailure.NoGeometricProgress;
            return false;
        }

        if (!DisplaceDemandPolicy.TryValidateCoverageRows(features, currentUndisplacedMesh, features.ContentIdentity,
                numericalMargin, requireCovered: false, out var rowsByFacet))
        {
            DisplaceReportingAndFacets.CountDrop(dropLedger, "coverageRowTableNotQualified");
            failure = W5PlanningFailure.FeatureCoverageMissing;
            return false;
        }

        var faceVertices = new Dictionary<W5FacetKey, W5PlanVertex[]>();
        // One frame computation for the whole planning call. currentUndisplacedMesh is this method's parameter and does
        // not change inside it, so every facet trial was recomputing the same arrays over every face and vertex.
        DisplaceSpatialFrames.SpatialFrameSnapshot? spatialFrames = null;
        if (DisplaceSpatialFrames.TryGetSpatialFrames(currentUndisplacedMesh,
                out int[] frameVertexGroups, out Point3d[] frameGroupPositions,
                out double[] frameAngleTotals, out Vector3d[] frameWeightedNormals))
        {
            spatialFrames = new DisplaceSpatialFrames.SpatialFrameSnapshot(
                frameVertexGroups, frameGroupPositions, frameAngleTotals, frameWeightedNormals);
        }

        // One range table per pass: this call's processed field, texture size, height and numerical margin are
        // parameters that cannot change inside the pass, so every facet trial shares one memo keyed by range size.
        double coarseSampleAllowance = Math.Abs(height) == 0.0
            ? 0.0
            : Math.Min(1.0, numericalMargin / Math.Abs(height));
        var coarseCoverageRangeCache = new DisplaceQuality.CoarseCoverageRangeCache(
            processedField, decodedField.Width, decodedField.Height,
            coarseSampleAllowance / (4.0 * decodedField.Width),
            coarseSampleAllowance / (4.0 * decodedField.Height));

        var originalFaceByCurrent = new int[currentUndisplacedMesh.Faces.Count];
        for (int faceIndex = 0; faceIndex < currentUndisplacedMesh.Faces.Count; faceIndex++)
        {
            int originalFace = currentNativeLineage?.OriginalFaceByCurrentFace[faceIndex] ??
                (currentBirth is null ? faceIndex : currentBirth.OriginalFaceByCurrentFace[faceIndex]);
            if (originalFace < 0 || originalFace >= originalPreparedMesh.Faces.Count ||
                (!originalPreparedMesh.Faces[originalFace].IsTriangle &&
                 !originalPreparedMesh.Faces[originalFace].IsQuad) ||
                !DisplaceReportingAndFacets.TryGetW7FacetIdentities(currentUndisplacedMesh, faceIndex, out string[] facetIdentities))
            {
                DisplaceReportingAndFacets.CountDrop(dropLedger, "facetIdentityTableNotQualified");
                failure = W5PlanningFailure.UnqualifiedProjection;
                return false;
            }

            originalFaceByCurrent[faceIndex] = originalFace;
            MeshFace face = currentUndisplacedMesh.Faces[faceIndex];
            int[] currentFaceCorners = DisplaceBirthSeeding.FaceCorners(face);
            foreach (string facetIdentity in facetIdentities)
            {
                if (!DisplaceReportingAndFacets.TryGetW7FacetCorners(currentUndisplacedMesh, faceIndex, facetIdentity,
                        out int[] facetCorners))
                {
                    DisplaceReportingAndFacets.CountDrop(dropLedger, "facetCornersNotQualified");
                    failure = W5PlanningFailure.UnqualifiedProjection;
                    return false;
                }

                var vertices = new W5PlanVertex[3];
                for (int corner = 0; corner < 3; corner++)
                {
                    int faceCorner = Array.IndexOf(currentFaceCorners, facetCorners[corner]);
                    if (faceCorner < 0)
                    {
                        DisplaceReportingAndFacets.CountDrop(dropLedger, "facetCornerNotOnFace");
                        failure = W5PlanningFailure.UnqualifiedProjection;
                        return false;
                    }

                    var currentLambda = new double[3];
                    currentLambda[corner] = 1.0;
                    var originalLambda = new double[DisplaceQuality.LambdaComponents];
                    if (currentNativeLineage is not null)
                    {
                        int offset = ((faceIndex * DisplaceQuality.LambdaStride) + faceCorner) * DisplaceQuality.LambdaComponents;
                        Array.Copy(currentNativeLineage.LambdaFlatByCurrentFaceCorner, offset,
                            originalLambda, 0, DisplaceQuality.LambdaComponents);
                    }
                    else if (currentBirth is null)
                    {
                        originalLambda[faceCorner] = 1.0;
                    }
                    else
                    {
                        int offset = ((faceIndex * DisplaceQuality.LambdaStride) + faceCorner) * DisplaceQuality.LambdaComponents;
                        Array.Copy(currentBirth.LambdaFlatByCurrentFaceCorner, offset,
                            originalLambda, 0, DisplaceQuality.LambdaComponents);
                    }

                    int vertexIndex = facetCorners[corner];
                    int vertexToken = vertexIndex;
                    if (originalSourceMap is not null &&
                        !DisplaceTopologyChecks.TryGetTopologyVertexToken(currentUndisplacedMesh, vertexIndex, out vertexToken))
                    {
                        diagnostic.SetContext($"facet={faceIndex}/{facetIdentity}; corner={corner}; vertexIndex={vertexIndex}; expected topology token");
                        diagnostic.Record("TryPlanNextPass source-token predicate failed: TryGetTopologyVertexToken(mesh, vertexIndex)");
                        DisplaceReportingAndFacets.CountDrop(dropLedger, "sourceVertexTokenNotQualified");
                        failure = W5PlanningFailure.UnsafeAdjacency;
                        return false;
                    }

                    Point3d world = currentUndisplacedMesh.Vertices.Point3dAt(vertexToken);
                    Point2d? sourceUv = null;
                    if (originalSourceMap is not null)
                    {
                        int sourceFace = currentBirth is null
                            ? originalSourceMap.SourceFaceIndexByMeshFace[originalFaceByCurrent[faceIndex]]
                            : currentBirth.SourceFaceByCurrentFace[faceIndex];
                        int originalFaceIndex = originalFaceByCurrent[faceIndex];
                        if (sourceFace < 0 || originalFaceIndex < 0 ||
                            originalFaceIndex >= originalPreparedMesh.Faces.Count ||
                            originalSourceMap.SourceFaceIndexByMeshFace[originalFaceIndex] != sourceFace)
                        {
                            DisplaceReportingAndFacets.CountDrop(dropLedger, "sourceFaceMappingNotQualified");
                            failure = W5PlanningFailure.InvalidSource;
                            return false;
                        }

                        int[] originalCorners = DisplaceBirthSeeding.FaceCorners(originalPreparedMesh.Faces[originalFaceIndex]);
                        double u = 0.0;
                        double v = 0.0;
                        for (int sourceCorner = 0; sourceCorner < originalCorners.Length; sourceCorner++)
                        {
                            Point2d uv = originalSourceMap.SurfaceParameterByMeshVertex[
                                originalCorners[sourceCorner]];
                            u += originalLambda[sourceCorner] * uv.X;
                            v += originalLambda[sourceCorner] * uv.Y;
                        }

                        if (!double.IsFinite(u) || !double.IsFinite(v))
                        {
                            DisplaceReportingAndFacets.CountDrop(dropLedger, "sourceParameterNotFinite");
                            failure = W5PlanningFailure.InvalidSource;
                            return false;
                        }

                        sourceUv = new Point2d(u, v);
                    }

                    vertices[corner] = new W5PlanVertex(world, currentLambda, originalLambda,
                        sourceUv, vertexToken);
                }

                faceVertices.Add(new W5FacetKey(faceIndex, facetIdentity), vertices);
            }
        }

        if (!rowsByFacet.Values.Any(row => row.State == "REQUIRES_REFINEMENT"))
        {
            DisplaceReportingAndFacets.CountDrop(dropLedger, "noRefinementRowAtAll");
            failure = W5PlanningFailure.NoGeometricProgress;
            return false;
        }

        // R283: two unplannable row shapes get two different endings. A facet whose residual admits no representable
        // target edge keeps its pass-fatal ending: the certificate lets it exist so the table can name the cause, not
        // so the planner can skip it. A facet whose interval was never established is the measurement gap the
        // candidate set drops instead - and the manual flag, not the presence of a target edge, decides whether it is
        // a demand at all, because Auto stamps its own budget edge onto that same row shape.
        if (rowsByFacet.Values.Any(DisplaceDemandPolicy.IsUnresolvableTargetEdgeDemand))
        {
            string facets = string.Join(",", rowsByFacet.Values
                .Where(DisplaceDemandPolicy.IsUnresolvableTargetEdgeDemand)
                .Select(row => $"{row.OriginalFaceIndex}/{row.W7FacetIdentity}")
                .OrderBy(description => description, StringComparer.Ordinal));
            diagnostic.Record("a refinement row's residual admits no representable target edge; facets=" + facets);
            DisplaceReportingAndFacets.CountDrop(dropLedger, "unresolvableTargetEdgeDemand");
            failure = W5PlanningFailure.NoGeometricProgress;
            return false;
        }

        // R145: only a row the planner may lawfully try is planned. A facet whose observation contradicted its
        // computed bound stays counted and named as unresolved, and never spends the shared non-advancing attempt
        // budget being refused or holds the region its plannable neighbours need.
        var demandRows = DisplaceDemandPolicy.FilterExcludedDemands(
            DisplaceDemandPolicy.SelectPlannableDemands(rowsByFacet.Values, manualTargetEdgeRequest),
            excludedDemands,
            row => DisplaceDemandPolicy.DemandExclusionKey(currentUndisplacedMesh, originalFaceByCurrent,
                row.OriginalFaceIndex, row.W7FacetIdentity),
            dropLedger);
        var affectedFacets = new HashSet<W5FacetKey>();
        var edgeMarks = new List<W5EdgeMark>();
        var interiorMarks = new List<W5InteriorMark>();
        long cellsVisited = 0;
        long candidateCellCount = 0;
        long planningTrialCount = 0;
        long evaluatedVirtualChildCount = 0;
        W5PlanningFailure planningFailure = W5PlanningFailure.None;

        // R132: a demand's impact region is its own face plus every face sharing a vertex with it. Two demands may share a
        // pass only when their regions are disjoint, because an edge split propagates to the connected facets and a quad
        // can carry two W7 facets, so matching triangle indices are not enough evidence of independence.
        // The conflict rule is owned by RefinementPlanner. An unrecognised topology refuses the pass here instead of
        // skipping a vertex, because skipping would let two conflicting demands be planned together.
        if (!RefinementPlanner.TryBuildFaceAdjacency(
                currentUndisplacedMesh, out RefinementPlanner.FaceAdjacency? demandAdjacency, out string? adjacencyRefusal))
        {
            DisplaceReportingAndFacets.CountDrop(dropLedger, "demandAdjacencyRefused");
            failure = W5PlanningFailure.UnsafeAdjacency;
            diagnostic.Record(adjacencyRefusal ?? "UnsafeAdjacency");
            return false;
        }

        var state = new PlanState
        {
            SourcePrepared = sourcePrepared,
            OriginalPreparedMesh = originalPreparedMesh,
            CurrentUndisplacedMesh = currentUndisplacedMesh,
            CurrentBirth = currentBirth,
            CurrentNativeLineage = currentNativeLineage,
            OriginalSourceMap = originalSourceMap,
            Features = features,
            Spatial = spatial,
            DecodedField = decodedField,
            ProcessedField = processedField,
            Neutral = neutral,
            Height = height,
            DocumentTolerance = documentTolerance,
            NumericalMargin = numericalMargin,
            TestOnlyPlanningWorkLimit = testOnlyPlanningWorkLimit,
            ExcludedDemands = excludedDemands,
            Diagnostic = diagnostic,
            RequestedMaximumEdge = requestedMaximumEdge,
            ManualTargetEdgeRequest = manualTargetEdgeRequest,
            DropLedger = dropLedger,
            RowsByFacet = rowsByFacet,
            FaceVertices = faceVertices,
            SpatialFrames = spatialFrames,
            CoarseCoverageRangeCache = coarseCoverageRangeCache,
            OriginalFaceByCurrent = originalFaceByCurrent,
            DemandRows = demandRows,
            AffectedFacets = affectedFacets,
            EdgeMarks = edgeMarks,
            InteriorMarks = interiorMarks,
            DemandAdjacency = demandAdjacency!,
            CellsVisited = cellsVisited,
            CandidateCellCount = candidateCellCount,
            PlanningTrialCount = planningTrialCount,
            EvaluatedVirtualChildCount = evaluatedVirtualChildCount,
            PlanningFailure = planningFailure,
        };
        return DisplaceNextPassTrialLoop.RunTrialLoop(state, out acceptedRegions, out refusedPlanningFacet, out candidate, out failure);
    }

    internal sealed class PlanState
    {
        internal required PreparedGeometryItem? SourcePrepared;
        internal required Mesh OriginalPreparedMesh;
        internal required Mesh CurrentUndisplacedMesh;
        internal required W5RefinementBirth? CurrentBirth;
        internal required W5NativeLineage? CurrentNativeLineage;
        internal required BrepSourceEvaluationMap? OriginalSourceMap;
        internal required DisplaceSpatialFeatureResult Features;
        internal required AutoSpatialMappingDefinition Spatial;
        internal required TextureField DecodedField;
        internal required SpatialProjectionField ProcessedField;
        internal required TextureNeutral Neutral;
        internal required double Height;
        internal required double DocumentTolerance;
        internal required double NumericalMargin;
        internal required long TestOnlyPlanningWorkLimit;
        internal required HashSet<string> ExcludedDemands;
        internal required W5PlanningDiagnostic Diagnostic;
        internal required double? RequestedMaximumEdge;
        internal required bool ManualTargetEdgeRequest;
        internal required Dictionary<string, int>? DropLedger;
        internal required Dictionary<W5FacetKey, DisplaceSpatialFeatureResult.CoverageRow> RowsByFacet;
        internal required Dictionary<W5FacetKey, W5PlanVertex[]> FaceVertices;
        internal required DisplaceSpatialFrames.SpatialFrameSnapshot? SpatialFrames;
        internal required DisplaceQuality.CoarseCoverageRangeCache CoarseCoverageRangeCache;
        internal required int[] OriginalFaceByCurrent;
        internal required DisplaceSpatialFeatureResult.CoverageRow[] DemandRows;
        internal required HashSet<W5FacetKey> AffectedFacets;
        internal required List<W5EdgeMark> EdgeMarks;
        internal required List<W5InteriorMark> InteriorMarks;
        internal required RefinementPlanner.FaceAdjacency DemandAdjacency;
        internal string? DemandRegionRefusal;
        internal long CellsVisited;
        internal long CandidateCellCount;
        internal long PlanningTrialCount;
        internal long EvaluatedVirtualChildCount;
        internal W5PlanningFailure PlanningFailure;
    }

    internal static bool TryDemandRegionIsFree(PlanState s, int faceIndex, HashSet<int> acceptedFaces, out int[] region)
        {
            region = System.Array.Empty<int>();
            s.DemandRegionRefusal = null;
            if (!RefinementPlanner.TryGetImpactRegion(
                    s.CurrentUndisplacedMesh, s.DemandAdjacency!, faceIndex, acceptedFaces,
                    out RefinementPlanner.Region? impact, out string? regionRefusal))
            {
                s.DemandRegionRefusal = regionRefusal ?? "UnsafeAdjacency";
                return false;
            }

            region = impact!.Faces;
            return impact.IsFree;
        }

    internal static bool TryBeginPlanningAttempt(PlanState s, W5FacetKey demandKey)
        {
            if (!s.Diagnostic.TryBeginPlanningAttempt())
            {
                string facets = string.Join(",", s.AffectedFacets.Append(demandKey).Distinct()
                    .OrderBy(key => key.FaceIndex).ThenBy(key => key.FacetIdentity, StringComparer.Ordinal)
                    .Select(key => $"{key.FaceIndex}/{key.FacetIdentity}"));
                s.Diagnostic.RecordPlanningLimit(s.Diagnostic.AttemptsWithoutMeshProgress, facets);
                return false;
            }

            return true;
        }

    internal static bool TryProvenance(PlanState s, W5FacetKey facetKey, double[] parentLambda,
            out int? sourceFaceIndex, out Point2d? sourceUv)
        {
            sourceFaceIndex = null;
            sourceUv = null;
            if (s.OriginalSourceMap is null)
            {
                return true;
            }

            int sourceFace = s.CurrentBirth is null
                ? s.OriginalSourceMap.SourceFaceIndexByMeshFace[facetKey.FaceIndex]
                : s.CurrentBirth.SourceFaceByCurrentFace[facetKey.FaceIndex];
            if (sourceFace < 0)
            {
                return false;
            }

            W5PlanVertex[] parent = s.FaceVertices[facetKey];
            double u = 0.0;
            double v = 0.0;
            for (int corner = 0; corner < 3; corner++)
            {
                if (parent[corner].SourceUv is not Point2d uv)
                {
                    return false;
                }

                u += parentLambda[corner] * uv.X;
                v += parentLambda[corner] * uv.Y;
            }

            if (!double.IsFinite(u) || !double.IsFinite(v))
            {
                return false;
            }

            sourceFaceIndex = sourceFace;
            sourceUv = new Point2d(u, v);
            return true;
        }

    internal static bool AddAffectedFaceFacets(PlanState s, int faceIndex)
        {
            if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(s.CurrentUndisplacedMesh, faceIndex, out string[] identities))
            {
                return false;
            }

            foreach (string identity in identities)
            {
                var key = new W5FacetKey(faceIndex, identity);
                if (!s.FaceVertices.ContainsKey(key) || !s.RowsByFacet.ContainsKey(key))
                {
                    s.PlanningFailure = W5PlanningFailure.FeatureCoverageMissing;
                    return false;
                }

                s.AffectedFacets.Add(key);
            }

            return true;
        }
}
