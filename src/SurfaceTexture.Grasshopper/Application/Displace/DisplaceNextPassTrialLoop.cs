using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Accepted demand selection, refused-demand skipping, W5 trial loop and support witness marks.</summary>
internal static class DisplaceNextPassTrialLoop
{
    internal static bool RunTrialLoop(
        DisplaceNextPassPlanner.PlanState s,
        out IReadOnlyList<(W5FacetKey Key, int[] Region, string? ExclusionKey)> acceptedRegions,
        out W5FacetKey? refusedPlanningFacet,
        out W5PassCandidate? candidate,
        out W5PlanningFailure failure)
    {
        acceptedRegions = Array.Empty<(W5FacetKey Key, int[] Region, string? ExclusionKey)>();
        refusedPlanningFacet = null;
        candidate = null;
        failure = W5PlanningFailure.None;
        var acceptedRegionFaces = new HashSet<int>();
        bool anyDemandAccepted = false;
        W5FacetKey trialAnchorKey = default;
        // Keep each accepted demand's impact region so a refused facet trial can drop only that demand's marks and
        // plan the remaining demands, instead of ending the whole pass on one unqualified facet.
        var acceptedDemandRegions = new List<(W5FacetKey Key, int[] Region, string? ExclusionKey)>();
        int acceptedDemandCount = 0;
        foreach (DisplaceSpatialFeatureResult.CoverageRow candidateDemand in s.DemandRows)
        {
            s.PlanningFailure = W5PlanningFailure.None;
            var candidateKey = new W5FacetKey(candidateDemand.OriginalFaceIndex, candidateDemand.W7FacetIdentity);
            Point3d? candidatePoint = candidateDemand.RequestedEdgeSplitPoint ??
                candidateDemand.MaximumWitness?.SourceMaterialPoint;
            if (candidatePoint is not Point3d candidateWitness)
            {
                DisplaceReportingAndFacets.CountDrop(s.DropLedger, "demandWithoutSplitPoint");
                continue;
            }

            if (!DisplaceNextPassPlanner.TryDemandRegionIsFree(s, candidateKey.FaceIndex, acceptedRegionFaces, out int[] candidateRegion))
            {
                if (s.DemandRegionRefusal is not null)
                {
                    // An unrecognised topology relation must refuse the pass, not skip one demand.
                    DisplaceReportingAndFacets.CountDrop(s.DropLedger, "demandRegionUnresolved");
                    failure = W5PlanningFailure.UnsafeAdjacency;
                    s.Diagnostic.Record(s.DemandRegionRefusal);
                    return false;
                }

                DisplaceReportingAndFacets.CountDrop(s.DropLedger, "demandRegionBusy");
                continue;
            }

            int edgeCountBefore = s.EdgeMarks.Count;
            int interiorCountBefore = s.InteriorMarks.Count;
            W5FacetKey[] affectedBefore = s.AffectedFacets.ToArray();
            if (!DisplaceNextPassMarks.TryAddWitnessMark(s, candidateKey, candidateWitness, supportMark: false,
                    knownParentLambda: candidateDemand.RequestedEdgeSplitLambda))
            {
                if (s.EdgeMarks.Count > edgeCountBefore)
                {
                    s.EdgeMarks.RemoveRange(edgeCountBefore, s.EdgeMarks.Count - edgeCountBefore);
                }

                if (s.InteriorMarks.Count > interiorCountBefore)
                {
                    s.InteriorMarks.RemoveRange(interiorCountBefore, s.InteriorMarks.Count - interiorCountBefore);
                }

                s.AffectedFacets.Clear();
                foreach (W5FacetKey affectedBeforeKey in affectedBefore)
                {
                    s.AffectedFacets.Add(affectedBeforeKey);
                }

                failure = s.PlanningFailure;
                DisplaceReportingAndFacets.CountDrop(s.DropLedger, "witnessRefused/" + s.PlanningFailure);
                // The key above names this attempt's event; the fatal or unaccepted-pass ending that follows adds none.
                if (failure is W5PlanningFailure.InvalidSource or W5PlanningFailure.FeatureCoverageMissing or
                    W5PlanningFailure.UnsafeAdjacency or W5PlanningFailure.UnqualifiedProjection)
                {
                    // A fatally classified demand must not discard the marks already accepted: stop collecting and plan
                    // what is already sound instead of aborting the whole pass.
                    if (anyDemandAccepted)
                    {
                        break;
                    }

                    return false;
                }

                continue;
            }

            foreach (int regionFace in candidateRegion)
            {
                acceptedRegionFaces.Add(regionFace);
            }

            if (!anyDemandAccepted)
            {
                trialAnchorKey = candidateKey;
            }

            anyDemandAccepted = true;
            acceptedDemandCount++;
            acceptedDemandRegions.Add((candidateKey, candidateRegion, DisplaceDemandPolicy.DemandExclusionKey(
                s.CurrentUndisplacedMesh, s.OriginalFaceByCurrent, candidateKey.FaceIndex,
                candidateKey.FacetIdentity)));
        }

        if (!anyDemandAccepted)
        {
            DisplaceReportingAndFacets.CountDrop(s.DropLedger, "noDemandAccepted");
            failure = W5PlanningFailure.NoGeometricProgress;
            return false;
        }

        // The accepted demand regions are disjoint, so a facet under trial belongs to exactly one of them. Dropping
        // that demand's marks (and the support marks propagated inside its region) leaves a still-sound aggregate to
        // trial again.
        bool TrySkipRefusedDemand(W5FacetKey facet, out bool anyDemandRemains)
        {
            anyDemandRemains = false;
            int recordIndex = acceptedDemandRegions.FindIndex(record =>
                Array.IndexOf(record.Region, facet.FaceIndex) >= 0);
            if (recordIndex < 0)
            {
                return false;
            }

            (W5FacetKey skippedKey, int[] skippedRegion, _) = acceptedDemandRegions[recordIndex];
            acceptedDemandRegions.RemoveAt(recordIndex);
            s.EdgeMarks.RemoveAll(mark => Array.IndexOf(skippedRegion, mark.ParentCurrentFace) >= 0);
            s.InteriorMarks.RemoveAll(mark => Array.IndexOf(skippedRegion, mark.ParentCurrentFace) >= 0);
            s.AffectedFacets.RemoveWhere(key => Array.IndexOf(skippedRegion, key.FaceIndex) >= 0);
            foreach (int regionFace in skippedRegion)
            {
                acceptedRegionFaces.Remove(regionFace);
            }

            acceptedDemandCount = acceptedDemandRegions.Count;
            anyDemandAccepted = acceptedDemandCount > 0;
            if (trialAnchorKey == skippedKey)
            {
                trialAnchorKey = acceptedDemandRegions.Count > 0
                    ? acceptedDemandRegions[0].Key
                    : default;
            }

            anyDemandRemains = anyDemandAccepted;
            return true;
        }

        {
            while (true)
            {
                if (!DisplaceNextPassPlanner.TryBeginPlanningAttempt(s, trialAnchorKey))
                {
                    DisplaceReportingAndFacets.CountDrop(s.DropLedger, "planningAttemptLimitReached");
                    failure = W5PlanningFailure.NoGeometricProgress;
                    return false;
                }
                s.PlanningTrialCount = checked(s.PlanningTrialCount + 1L);
                var trialResults = new Dictionary<W5FacetKey, W5FacetTrialResult>();
                var childByFacet = new Dictionary<W5FacetKey, List<W5PlanTriangle>>();
                bool allNoRegression = true;
                W5FacetKey? refusedFacet = null;
                W5PlanningFailure refusedFailure = W5PlanningFailure.None;
                foreach (W5FacetKey affectedFacet in s.AffectedFacets
                             .OrderBy(key => key.FaceIndex)
                             .ThenBy(key => key.FacetIdentity, StringComparer.Ordinal))
                {
                    List<W5PlanTriangle>? children = DisplaceNextPassMarks.BuildChildren(s, affectedFacet);
                    if (children is null || children.Count == 0)
                    {
                        DisplaceReportingAndFacets.CountDrop(s.DropLedger, "childBuildRefused/" + s.PlanningFailure);
                        failure = s.PlanningFailure;
                        allNoRegression = false;
                        break;
                    }

                    var childLambdaFlat = new double[checked(children.Count * 9)];
                    var childTokens = new int[checked(children.Count * 3)];
                    var childWorld = new Point3d[checked(children.Count * 3)];
                    for (int child = 0; child < children.Count; child++)
                    {
                        for (int corner = 0; corner < 3; corner++)
                        {
                            W5PlanVertex vertex = children[child].Vertices[corner];
                            double[] lambda = vertex.ParentLambda;
                            Array.Copy(lambda, 0, childLambdaFlat, (child * 9) + (corner * 3), 3);
                            childTokens[(child * 3) + corner] = vertex.VertexToken;
                            childWorld[(child * 3) + corner] = vertex.World;
                        }
                    }

                    // Physical-world containment is false for a child placed on the source, because the parent facet
                    // is a chord and the surface lies outside it. With an evaluable source the facet-domain partition
                    // is the claim that matters; without one the world overload is all this mesh can be right about.
                    // The partition statement is dimensionless, so its tolerance must be too: a world margin would
                    // make strictness scale with facet size.
                    double facetDomainTolerance = 1.0e-9;
                    bool sourceIsEvaluable = s.SourcePrepared?.SourceEvaluationMap is not null;
                    bool childDomainProven = sourceIsEvaluable
                        ? DisplaceChildDomainProof.TryProveChildDomainCoverage(childLambdaFlat, facetDomainTolerance, childTokens,
                            s.Diagnostic)
                        : DisplaceSourceEdgeValidation.TryProveChildDomainCoverage(s.CurrentUndisplacedMesh, affectedFacet.FaceIndex,
                            affectedFacet.FacetIdentity,
                            childLambdaFlat, childTokens, childWorld, s.NumericalMargin, s.Diagnostic);
                    if (!childDomainProven)
                    {
                        s.Diagnostic.SetContext(FormattableString.Invariant(
                            $"facet={affectedFacet.FaceIndex}/{affectedFacet.FacetIdentity}; childVertexTokens=[{string.Join(",", childTokens)}]; childLambdaFlat=[{string.Join(",", childLambdaFlat.Select(value => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture)))}]; numericalMargin={s.NumericalMargin:R}; childCount={children.Count}"));
                        s.Diagnostic.Record("TryProveChildDomainCoverage(sourceMesh, faceIndex, facetIdentity, childLambdaFlat, childTokens, childWorld, numericalMargin) returned false; see predicate at DisplaceQuality.cs:5446-5492");
                        // R285: the refusal is a local fact about the one accepted demand whose region contains this
                        // trialled facet. Report the facet instead of letting it cancel every other legal demand; the
                        // caller isolates that demand and re-plans the unchanged Mesh, or keeps today's stop sentence.
                        refusedPlanningFacet = affectedFacet;
                        DisplaceReportingAndFacets.CountDrop(s.DropLedger, "childDomainCoverageRefused");
                        failure = W5PlanningFailure.UnsafeAdjacency;
                        allNoRegression = false;
                        break;
                    }

                    if (!DisplaceFacetTrial.TryEvaluateFacetTrial(s.CurrentUndisplacedMesh, s.DecodedField, affectedFacet.FaceIndex,
                            affectedFacet.FacetIdentity, s.RowsByFacet[affectedFacet],
                            childLambdaFlat, s.Spatial, s.ProcessedField, s.Neutral, s.Height,
                            s.DocumentTolerance, s.NumericalMargin, s.TestOnlyPlanningWorkLimit,
                            ref s.CellsVisited, ref s.CandidateCellCount,
                            s.Diagnostic,
                            s.SpatialFrames,
                            s.CoarseCoverageRangeCache,
                            s.ManualTargetEdgeRequest,
                            s.DropLedger,
                            out W5FacetTrialResult? trial, out W5PlanningFailure trialFailure,
                            out bool childBoundRowGap) || trial is null)
                    {
                        if (trialFailure == W5PlanningFailure.UnqualifiedProjection && childBoundRowGap)
                        {
                            // This one facet's child bound could not be established. Drop its demand instead of
                            // ending the pass, so the demands already accepted can still be planned. Any other
                            // unqualified child input is bad input and keeps the pass's fatal ending.
                            DisplaceReportingAndFacets.CountDrop(s.DropLedger, "childBoundGapSkips");
                            refusedFacet = affectedFacet;
                            refusedFailure = trialFailure;
                            break;
                        }

                        DisplaceReportingAndFacets.CountDrop(s.DropLedger, "trialRefusedStopsPass/" + trialFailure);
                        failure = trialFailure;
                        allNoRegression = false;
                        break;
                    }

                    s.EvaluatedVirtualChildCount = checked(s.EvaluatedVirtualChildCount + children.Count);
                    childByFacet.Add(affectedFacet, children);
                    trialResults.Add(affectedFacet, trial);
                    allNoRegression &= trial.NoRegression;
                }

                if (refusedFacet is W5FacetKey skippedFacet)
                {
                    if (!TrySkipRefusedDemand(skippedFacet, out bool anyDemandRemains))
                    {
                        // The refused facet is not owned by any accepted demand, which the disjoint-region rule
                        // rules out; keep the pass's old ending rather than inventing a new failure path. The
                        // refusal key above already names this attempt, so this ending adds none.
                        failure = W5PlanningFailure.NoGeometricProgress;
                        return false;
                    }

                    s.Diagnostic.Record(FormattableString.Invariant(
                        $"the plan loop skipped facet {skippedFacet.FaceIndex}/{skippedFacet.FacetIdentity} after its trial refused with {refusedFailure}; acceptedDemands={acceptedDemandCount}"));
                    if (!anyDemandRemains)
                    {
                        // The refusal key above already named the skipped attempt; this ending adds none.
                        failure = W5PlanningFailure.NoGeometricProgress;
                        return false;
                    }

                    continue;
                }

                if (trialResults.Count != s.AffectedFacets.Count)
                {
                    // The facet loop break just named this attempt's exit; an incomplete result set adds no key.
                    break;
                }

                bool requestedEdgeProgress = trialResults.Any(pair =>
                    s.RowsByFacet[pair.Key].RequestedEdgeDemand &&
                    s.EdgeMarks.Any(mark => mark.ParentCurrentFace == pair.Key.FaceIndex &&
                        mark.W7FacetIdentity == pair.Key.FacetIdentity));
                bool strictDemandProgress = requestedEdgeProgress || trialResults.Any(pair =>
                    !s.RowsByFacet[pair.Key].RequestedEdgeDemand &&
                    s.RowsByFacet[pair.Key].State == "REQUIRES_REFINEMENT" &&
                    pair.Value.StrictImprovement);
                bool childCoverageQualified = trialResults.Count == s.AffectedFacets.Count &&
                    trialResults.All(pair => pair.Value.ChildBounds.Count > 0 &&
                        pair.Value.ChildBounds.All(child =>
                            DisplaceDemandPolicy.IsEstablishedIntervalChild(child) ||
                            (DisplaceDemandPolicy.IsManualDemandWithoutEstablishedInterval(s.RowsByFacet[pair.Key], s.ManualTargetEdgeRequest) &&
                             DisplaceDemandPolicy.HasUnestablishedInterval(child))));
                // A target-edge split is still useful when its certified children have a looser W3 upper
                // bound than their parent. Keep every child bound qualified and let the next Refine pass
                // report the measured limitation instead of spending the shared no-progress budget trying
                // to improve coverage before admitting this explicit density change.
                bool qualifiedRequestedEdgeProgress = requestedEdgeProgress && childCoverageQualified;
                // R291: partition every attempt whose trials all succeeded by whether this branch saw strict progress,
                // so one host run can tell whether the no-improvement class is what exhausts the 64 non-advancing attempts.
                DisplaceReportingAndFacets.CountDrop(s.DropLedger, strictDemandProgress ? "trialStrictImprovement" : "trialNoStrictImprovement");
                if (strictDemandProgress && (allNoRegression || qualifiedRequestedEdgeProgress))
                {
                    var plannedChildren = new List<W5PlannedChild>();
                    foreach (W5FacetKey affectedFacet in s.AffectedFacets
                                 .OrderBy(key => key.FaceIndex)
                                 .ThenBy(key => key.FacetIdentity, StringComparer.Ordinal))
                    {
                        List<W5PlanTriangle> facetChildren = childByFacet[affectedFacet];
                        IReadOnlyList<DisplaceSpatialFeatureResult.CoverageRow> faceBounds =
                            trialResults[affectedFacet].ChildBounds;
                        if (facetChildren.Count != faceBounds.Count)
                        {
                            DisplaceReportingAndFacets.CountDrop(s.DropLedger, "plannedChildBoundsMisaligned");
                            failure = W5PlanningFailure.UnqualifiedProjection;
                            return false;
                        }

                        for (int childIndex = 0; childIndex < facetChildren.Count; childIndex++)
                        {
                            W5PlanTriangle child = facetChildren[childIndex];
                            var world = child.Vertices.Select(vertex => vertex.World).ToArray();
                            var vertexTokens = child.Vertices.Select(vertex => vertex.VertexToken).ToArray();
                            var parentLambda = new double[9];
                            var lambda = new double[12];
                            for (int corner = 0; corner < 3; corner++)
                            {
                                Array.Copy(child.Vertices[corner].ParentLambda, 0,
                                    parentLambda, corner * 3, 3);
                                Array.Copy(child.Vertices[corner].OriginalLambda, 0, lambda, corner * 4, 4);
                            }

                            bool hasSource = s.OriginalSourceMap is not null;
                            var sourceUv = hasSource
                                ? child.Vertices.Select(vertex => vertex.SourceUv!.Value).ToArray()
                                : null;
                            int? sourceFace = hasSource
                                ? (s.CurrentBirth is null
                                    ? s.OriginalSourceMap!.SourceFaceIndexByMeshFace[affectedFacet.FaceIndex]
                                    : s.CurrentBirth.SourceFaceByCurrentFace[affectedFacet.FaceIndex])
                                : null;
                            plannedChildren.Add(new W5PlannedChild(
                                affectedFacet.FaceIndex, s.OriginalFaceByCurrent[affectedFacet.FaceIndex],
                                affectedFacet.FacetIdentity, world, vertexTokens,
                                parentLambda, lambda, sourceFace, sourceUv, faceBounds[childIndex]));
                        }
                    }

                    int[] affectedFaces = s.AffectedFacets.Select(key => key.FaceIndex)
                        .Distinct().OrderBy(face => face).ToArray();
                    if (!DisplaceCandidateIncidence.TryMeasureCandidateIncidence(s.CurrentUndisplacedMesh,
                            affectedFaces, plannedChildren,
                            s.EdgeMarks, s.InteriorMarks, s.OriginalPreparedMesh, s.CurrentBirth,
                            s.CurrentNativeLineage, s.OriginalSourceMap, s.NumericalMargin,
                            out int vertexBefore, out int edgeBefore, out int faceBefore,
                            out int vertexAfter, out int edgeAfter, out int faceAfter,
                            out int sourceCopies, s.Diagnostic, s.SourcePrepared))
                    {
                        s.Diagnostic.SetContext($"affectedFaces=[{string.Join(",", affectedFaces)}]; plannedChildren={plannedChildren.Count}; edgeMarks=[{string.Join(";", s.EdgeMarks.Select(mark => $"{mark.ParentCurrentFace}/{mark.W7FacetIdentity}:v{mark.VertexA}-v{mark.VertexB}:t={mark.T:R}"))}]; interiorMarks={s.InteriorMarks.Count}; numericalMargin={s.NumericalMargin:R}");
                        s.Diagnostic.Record("TryMeasureCandidateIncidence(mesh, affectedFaces, plannedChildren, edgeMarks, interiorMarks, ..., numericalMargin) returned false; structural predicates are at DisplaceQuality.cs:6520-7032");
                        DisplaceReportingAndFacets.CountDrop(s.DropLedger, "candidateIncidenceNotQualified");
                        failure = W5PlanningFailure.UnsafeAdjacency;
                        return false;
                    }

                    if (!s.Features.InputBinding!.Matches(s.CurrentUndisplacedMesh, s.Spatial, s.DecodedField,
                            s.ProcessedField, s.Neutral, s.Height, s.DocumentTolerance,
                            s.NumericalMargin, s.Features.ContentIdentity))
                    {
                        DisplaceReportingAndFacets.CountDrop(s.DropLedger, "candidateBindingNotQualified");
                        failure = W5PlanningFailure.InvalidSource;
                        return false;
                    }

                    acceptedRegions = acceptedDemandRegions.ToArray();
                    candidate = new W5PassCandidate(
                        s.OriginalPreparedMesh, s.CurrentUndisplacedMesh, s.CurrentBirth, s.CurrentNativeLineage,
                        s.OriginalSourceMap, s.Features,
                        s.Spatial, s.DecodedField, s.ProcessedField, s.Neutral, s.Height, s.DocumentTolerance,
                        s.NumericalMargin, s.TestOnlyPlanningWorkLimit, s.Features.ContentIdentity!,
                        vertexBefore, faceBefore, edgeBefore, vertexAfter, faceAfter, edgeAfter,
                        sourceCopies,
                        s.PlanningTrialCount, s.EvaluatedVirtualChildCount, s.CandidateCellCount,
                        s.CellsVisited, s.EdgeMarks.ToArray(),
                        plannedChildren.ToArray(), s.InteriorMarks.ToArray());
                    failure = W5PlanningFailure.None;
                    return true;
                }

                var supportCandidates = new List<(
                    W5FacetKey FacetKey,
                    int ChildIndex,
                    DisplaceSpatialFeatureResult.CoverageRow Row,
                    W5PlanTriangle Leaf,
                    double UpperBound)>();
                foreach (KeyValuePair<W5FacetKey, W5FacetTrialResult> trialPair in trialResults)
                {
                    List<W5PlanTriangle> children = childByFacet[trialPair.Key];
                    for (int childIndex = 0; childIndex < trialPair.Value.ChildBounds.Count; childIndex++)
                    {
                        DisplaceSpatialFeatureResult.CoverageRow childRow = trialPair.Value.ChildBounds[childIndex];
                        if (childRow.UpperBound.HasValue && childRow.MaximumWitness is not null &&
                            childIndex < children.Count)
                        {
                            supportCandidates.Add((trialPair.Key, childIndex, childRow, children[childIndex],
                                childRow.UpperBound.Value));
                        }
                    }
                }

                if (supportCandidates.Count == 0)
                {
                    DisplaceReportingAndFacets.CountDrop(s.DropLedger, "noSupportCandidate");
                    failure = W5PlanningFailure.NoGeometricProgress;
                    break;
                }

                bool supportMarkAdded = false;
                foreach (var support in supportCandidates
                             .OrderByDescending(item => item.UpperBound)
                             .ThenBy(item => item.FacetKey.FaceIndex)
                             .ThenBy(item => item.FacetKey.FacetIdentity, StringComparer.Ordinal)
                             .ThenBy(item => item.ChildIndex))
                {
                    Point3d supportPoint = support.Row.MaximumWitness!.SourceMaterialPoint;
                    if (!DisplaceFacetTrial.TryBarycentric(support.Leaf.Vertices[0].World, support.Leaf.Vertices[1].World,
                            support.Leaf.Vertices[2].World, supportPoint,
                            out double supportA, out double supportB, out double supportC))
                    {
                        DisplaceReportingAndFacets.CountDrop(s.DropLedger, "supportBarycentricNotQualified");
                        failure = W5PlanningFailure.UnqualifiedProjection;
                        return false;
                    }

                    double supportScale = 1.0 + Math.Abs(supportA) + Math.Abs(supportB) +
                        Math.Abs(supportC);
                    double supportTolerance = 256.0 * 1.1102230246251565e-16 * supportScale;
                    int distinctCandidateWitnessCount = supportCandidates
                        .Where(item => item.FacetKey.FaceIndex == support.FacetKey.FaceIndex &&
                            string.Equals(item.FacetKey.FacetIdentity, support.FacetKey.FacetIdentity,
                                StringComparison.Ordinal))
                        .Select(item => item.Row.MaximumWitness!.SourceMaterialPoint)
                        .Select(point => FormattableString.Invariant(
                            $"{point.X:R},{point.Y:R},{point.Z:R}"))
                        .Distinct(StringComparer.Ordinal)
                        .Count();

                    // Texture extrema can lie on one straight feature (for example, a repeated rib), and
                    // high-frequency textures put the maximum residual exactly on a child edge. A mark on
                    // that edge makes a zero-area fan child and is correctly refused by the coverage proof.
                    // Try the center of its already-certified child as an alternate interior support point;
                    // the unchanged child-area proof and strict bound-improvement check still decide whether
                    // this candidate is usable.
                    Point3d supportCentroid = new(
                        (support.Leaf.Vertices[0].World.X + support.Leaf.Vertices[1].World.X +
                         support.Leaf.Vertices[2].World.X) / 3.0,
                        (support.Leaf.Vertices[0].World.Y + support.Leaf.Vertices[1].World.Y +
                         support.Leaf.Vertices[2].World.Y) / 3.0,
                        (support.Leaf.Vertices[0].World.Z + support.Leaf.Vertices[1].World.Z +
                         support.Leaf.Vertices[2].World.Z) / 3.0);
                    foreach ((Point3d supportMarkPoint, string refusalDrop) in DisplaceNextPassTrialLoop.SupportWitnessMarkPoints(
                                 supportPoint, supportCentroid, supportA, supportB, supportC,
                                 supportTolerance))
                    {
                        if (DisplaceNextPassMarks.TryAddWitnessMark(s, support.FacetKey, supportMarkPoint, supportMark: true,
                                distinctCandidateWitnessCount: distinctCandidateWitnessCount))
                        {
                            supportMarkAdded = true;
                            break;
                        }

                        if (s.PlanningFailure != W5PlanningFailure.NoGeometricProgress)
                        {
                            DisplaceReportingAndFacets.CountDrop(s.DropLedger, refusalDrop + s.PlanningFailure);
                            failure = s.PlanningFailure;
                            return false;
                        }
                    }
                }

                if (!supportMarkAdded)
                {
                    DisplaceReportingAndFacets.CountDrop(s.DropLedger, "noSupportMarkAddable");
                    failure = W5PlanningFailure.NoGeometricProgress;
                    break;
                }
            }

            if (candidate is not null)
            {
                return true;
            }

            // One demand facet is selected per candidate. A failed trial does not silently trim unknown rows;
            // only a fully certified aggregate entered this selector.
        }

        // R285: a refused trial reports the accepted demands it had collected, so the caller can attribute the refusal
        // through the same acceptance records (and exclusion keys) the build-failure isolation already uses.
        acceptedRegions = acceptedDemandRegions.ToArray();
        failure = W5PlanningFailure.NoGeometricProgress;
        return false;
    }

    internal static (Point3d Point, string RefusalDrop)[] SupportWitnessMarkPoints(
        Point3d witness,
        Point3d centroid,
        double supportA,
        double supportB,
        double supportC,
        double supportTolerance)
    {
        bool strictInterior = supportA > supportTolerance && supportB > supportTolerance &&
            supportC > supportTolerance;
        return strictInterior
            ? new[] { (witness, "supportMarkRefusedFatal/"), (centroid, "supportCentroidRefusedFatal/") }
            : new[] { (centroid, "supportCentroidRefusedFatal/") };
    }
}
