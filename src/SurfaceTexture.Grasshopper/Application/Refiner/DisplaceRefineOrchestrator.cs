using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>W5 refinement orchestrator loop (intact).</summary>
internal static class DisplaceRefineOrchestrator
{
    /// <summary>
    /// The one production W5 entry. Each pass re-certifies the current Mesh, plans one immutable candidate,
    /// asks W4 about that exact candidate and commits only the private Native build after admission. A sound
    /// current Mesh remains returnable when accuracy or requested-edge refinement stops; structural and resource
    /// failures do not.
    /// </summary>
    internal static DisplaceRefinementResult Refine(
        Mesh workingMesh,
        AutoSpatialMappingDefinition? spatial,
        TextureField? decodedField,
        SpatialProjectionField? processedField,
        TextureNeutral neutral,
        double height,
        double documentTolerance,
        double numericalMargin,
        long testOnlyCoverageWorkLimit = 0,
        long testOnlyPlanningWorkLimit = 0,
        string? contentIdentity = null,
        BrepSourceEvaluationMap? sourceMap = null,
        DisplaceQualityScope scope = DisplaceQualityScope.Whole,
        double? requestedMaximumEdge = null,
        PreparedGeometryItem? sourcePrepared = null,
        double? autoFaceBudget = null)
    {
        if (workingMesh is null || !workingMesh.IsValid ||
            !double.IsFinite(documentTolerance) || documentTolerance <= 0.0 ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0 ||
            testOnlyCoverageWorkLimit < 0 || testOnlyPlanningWorkLimit < 0 ||
            (requestedMaximumEdge is { } edgeBound &&
             (!double.IsFinite(edgeBound) || edgeBound <= 0.0)) ||
            spatial is null || decodedField is null || processedField is null)
        {
            return DisplaceRefinementResult.Failed(DisplaceRefinementFailure.CoverageInputsNotQualified);
        }

        if (testOnlyCoverageWorkLimit == 0 &&
            testOnlyPlanningWorkLimit == 0)
        {
            return FeatureRefinerPassDriver.TryRefine(
                workingMesh,
                spatial,
                decodedField,
                processedField,
                neutral,
                height,
                documentTolerance,
                numericalMargin,
                sourceMap,
                requestedMaximumEdge,
                sourcePrepared,
                out DisplaceRefinementResult adaptiveResult)
                ? adaptiveResult
                : DisplaceRefinementResult.Failed(DisplaceRefinementFailure.NativeBuildNotQualified);
        }

        Mesh currentMesh = workingMesh;
        // Only a caller-supplied target edge on the Manual path is the user's explicit geometric request. Auto
        // supplies its own budget edge, so it keeps every existing rule, including refusing an absent interval.
        bool manualTargetEdgeRequested = !autoFaceBudget.HasValue && requestedMaximumEdge.HasValue;
        Mesh? ownedCurrentMesh = null;
        W5RefinementBirth? currentBirth = null;
        W5NativeLineage? currentNativeLineage = null;
        W5PassCandidate? lastCandidate = null;
        int passes = 0;
        var coverageProgression = new List<DisplaceRefinementPass>();
        var excludedDemands = new HashSet<string>();
        // Measurement only: a supplied budget marks the Auto path. Every entry counts a demand or candidate dropped,
        // ended, or committed at a named refinement stage, never an error. Manual passes null and stays byte-identical.
        var dropLedger = autoFaceBudget.HasValue
            ? new Dictionary<string, int>(StringComparer.Ordinal)
            : null;
        var isolatedBuildFailureDetails = new List<string>();
        int buildFailureIsolationCount = 0;
        int buildFailureIsolationLimit = -1;
        // R285: a planning refusal is isolated with the same exclusion set and key as a build failure, but it is a
        // different layer, so its own count, cap and published details keep the two distinguishable at runtime.
        var isolatedPlanningFailureDetails = new List<string>();
        int planningFailureIsolationCount = 0;
        int planningFailureIsolationLimit = -1;
        // True once a committed pass added density for a manual requested-edge demand whose interval was never
        // established. Every later limitation then says the subdivision rests on a geometric request, not accuracy.
        bool subdividedOnGeometricRequest = false;
        string? ComposedDropLedger() => dropLedger is null ? null : DisplaceReportingAndFacets.DescribeDropLedger(dropLedger);
        DisplaceRefinementResult Failed(
            DisplaceRefinementFailure failure, W5PlanningFailure? planningFailure = null) =>
            DisplaceRefinementResult.Failed(failure, passes, coverageProgression, planningFailure)
                .WithDropLedger(ComposedDropLedger());
        DisplaceRefinementResult PublishAccuracyLimited(
            DisplaceSpatialFeatureResult coverage,
            string limitation,
            W5PlanningFailure? planningFailure = null)
        {
            if (!currentMesh.IsValid || currentMesh.Faces.Count == 0)
            {
                return Failed(DisplaceRefinementFailure.CoverageNotQualified, planningFailure);
            }

            if (ReferenceEquals(ownedCurrentMesh, currentMesh))
            {
                ownedCurrentMesh = null;
            }

            limitation = DisplaceDemandPolicy.AppendGeometricRequestAccuracyNotEstablished(
                limitation, coverage.CoverageRows, subdividedOnGeometricRequest, manualTargetEdgeRequested);

            if (isolatedBuildFailureDetails.Count > 0)
            {
                limitation += "; PriorIsolatedBuildFailures=" +
                    string.Join(" | ", isolatedBuildFailureDetails);
            }

            if (isolatedPlanningFailureDetails.Count > 0)
            {
                limitation += "; PriorIsolatedPlanningFailures=" +
                    string.Join(" | ", isolatedPlanningFailureDetails);
            }

            if (dropLedger is not null)
            {
                limitation += " " + DisplaceReportingAndFacets.DescribeDropLedger(dropLedger);
            }

            return DisplaceRefinementResult.AccuracyLimited(currentMesh, passes, currentBirth,
                currentNativeLineage, coverage, coverageProgression, limitation, planningFailure)
                .WithDropLedger(ComposedDropLedger());
        }
        long remainingCoverageWork = testOnlyCoverageWorkLimit;
        long remainingPlanningWork = testOnlyPlanningWorkLimit;
        var planningDiagnostic = new W5PlanningDiagnostic();
        try
        {
            while (true)
            {
                double passNumericalMargin = numericalMargin;
                if (passes > 0 && !DisplaceSpatialFrames.TryComputeSpatialNumericalMargin(currentMesh, spatial, decodedField, height,
                        documentTolerance, out passNumericalMargin, out _, out _))
                {
                    return Failed(DisplaceRefinementFailure.CoverageInputsNotQualified);
                }

                DisplaceSpatialFeatureResult coverage = DisplaceCoverageCertification.CertifySpatialCoverage(
                    currentMesh, spatial, decodedField, processedField, neutral, height,
                    documentTolerance, passNumericalMargin, remainingCoverageWork, contentIdentity,
                    requestedMaximumEdge, dropLedger);
                DisplaceSpatialFeatureResult.CoverageRow? targetRow = coverage.CoverageRows
                    .Where(row => row.State == "REQUIRES_REFINEMENT" && row.TargetEdge.HasValue)
                    .OrderBy(row => row.TargetEdge!.Value)
                    .ThenBy(row => row.OriginalFaceIndex)
                    .FirstOrDefault();
                coverageProgression.Add(new DisplaceRefinementPass(
                    passes,
                    coverage.State,
                    coverage.Failure,
                    coverage.CoverageRows.Where(row => row.MaximumPolynomialResidual.HasValue &&
                            double.IsFinite(row.MaximumPolynomialResidual.Value))
                        .Select(row => row.MaximumPolynomialResidual).Max(),
                    coverage.CoverageRows.Where(row => row.UpperBound.HasValue &&
                            double.IsFinite(row.UpperBound.Value))
                        .Select(row => row.UpperBound).Max(),
                    targetRow?.OriginalFaceIndex,
                    targetRow?.TargetEdge,
                    targetRow?.UpperBound,
                    targetRow?.Threshold,
                    coverage.CoverageRows.Count(row => row.State == "REQUIRES_REFINEMENT"),
                    coverage.CellsVisited,
                    DisplaceFacetMetrics.TryGetMaximumSurfaceEdge(currentMesh, out double currentMaximumEdge)
                        ? currentMaximumEdge
                        : null,
                    currentMesh.Faces.Count));
                // Only a table with no plannable demand at all ends the pass here. One unplannable row is a local fact
                // about that row; letting it cancel every other demand is what left the C row isolation unproven in
                // production even after the row certificate rule was tightened. The manual flag decides which
                // absent-interval rows are lawful candidates, so an Auto budget-derived target edge cannot keep such
                // a row in this count.
                if (coverage.State == "REQUIRES_REFINEMENT" &&
                    !DisplaceDemandPolicy.HasPlannableDemand(coverage.CoverageRows, manualTargetEdgeRequested) &&
                    coverage.CoverageRows.Any(row => row.State == "REQUIRES_REFINEMENT"))
                {
                    // Name the cause the rows actually carry: an interval that could not be established is not the
                    // same defect as a residual with no representable edge, and the user is entitled to the right one.
                    string gapCause = coverage.CoverageRows.Any(row =>
                        row.State == "REQUIRES_REFINEMENT" && DisplaceDemandPolicy.HasUnestablishedInterval(row))
                        ? "ResidualBoundNotEstablished"
                        : "ResidualTargetEdgeNotResolvable";
                    return PublishAccuracyLimited(coverage, gapCause);
                }

                if (coverage.CellsVisited < 0 ||
                    (testOnlyCoverageWorkLimit > 0 && coverage.CellsVisited > remainingCoverageWork))
                {
                    return PublishAccuracyLimited(coverage, "CoverageWorkAccountingNotQualified");
                }

                if (testOnlyCoverageWorkLimit > 0)
                {
                    remainingCoverageWork -= coverage.CellsVisited;
                }
                if (coverage.State == "COVERED")
                {
                    if (!DisplaceReportingAndFacets.TryValidateCoveredOriginalFacets(coverage, currentMesh, contentIdentity,
                            passNumericalMargin))
                    {
                        return PublishAccuracyLimited(coverage, "CoverageReportNotQualified");
                    }

                    if (passes == 0)
                    {
                        return DisplaceRefinementResult.NoSplitCertified(currentMesh, coverage,
                            coverageProgression).WithDropLedger(ComposedDropLedger());
                    }

                    Mesh completedMesh = currentMesh;
                    ownedCurrentMesh = null;
                    return DisplaceRefinementResult.Succeeded(completedMesh, passes, currentBirth,
                        currentNativeLineage, passes == 1 ? lastCandidate : null, coverage,
                        coverageProgression).WithDropLedger(ComposedDropLedger());
                }

                if (coverage.State == "UNKNOWN")
                {
                    return PublishAccuracyLimited(coverage, "CoverageUnknown");
                }

                if (coverage.State != "REQUIRES_REFINEMENT")
                {
                    // Name what the certifier actually decided, so the user learns why refinement stopped
                    // instead of being told only that it did.
                    return PublishAccuracyLimited(coverage,
                        "CoverageStateNotQualified:" + DisplaceReportingAndFacets.DescribeCoverageDecision(coverage));
                }

                if (passes >= DisplaceQuality.MaxRefinementPasses)
                {
                    return PublishAccuracyLimited(coverage, "MaxRefinementPasses");
                }

                if (testOnlyPlanningWorkLimit > 0 && remainingPlanningWork <= 0)
                {
                    return Failed(DisplaceRefinementFailure.PlanningNotQualified);
                }

                if ((currentNativeLineage is not null && currentNativeLineage.Passes != passes) ||
                    (currentBirth is not null && currentBirth.Passes != passes) ||
                    (currentNativeLineage is null && currentBirth is null && passes != 0))
                {
                    return PublishAccuracyLimited(coverage, "PlanningLineageStateNotQualified");
                }

                bool planned = DisplaceNextPassPlanner.TryPlanNextPass(
                    sourcePrepared,
                    workingMesh, currentMesh, currentBirth, currentNativeLineage, sourceMap,
                    coverage, spatial, decodedField, processedField, neutral, height,
                    documentTolerance, passNumericalMargin, remainingPlanningWork,
                    excludedDemands, planningDiagnostic, requestedMaximumEdge,
                    manualTargetEdgeRequested, dropLedger,
                    out IReadOnlyList<(W5FacetKey Key, int[] Region, string? ExclusionKey)> acceptedRegions,
                    out W5FacetKey? refusedPlanningFacet,
                    out W5PassCandidate? candidate, out W5PlanningFailure planningFailure);
                if (!planned || candidate is null)
                {
                    string planningNote = "PlanningNotQualified:" + planningFailure;
                    if ((planningFailure == W5PlanningFailure.UnsafeAdjacency ||
                         planningFailure == W5PlanningFailure.NoGeometricProgress ||
                         planningFailure == W5PlanningFailure.InvalidSource) &&
                        planningDiagnostic.Detail is not null)
                    {
                        planningNote += "; PlanningDiagnostic: " + planningDiagnostic.Detail;
                    }

                    // R285: a planning refusal isolates the one accepted demand whose region owns the trialled facet,
                    // mirroring the build-failure isolation. No owner, two owners, or an unresolvable identity keep
                    // today's stop-and-publish sentence unchanged.
                    int planningIsolationLimit = planningFailureIsolationLimit < 0
                        ? acceptedRegions.Count
                        : planningFailureIsolationLimit;
                    DisplaceDemandPolicy.PlanningRefusalAction planningDecision = DisplaceQuality.DecidePlanningRefusal(
                        acceptedRegions, refusedPlanningFacet, excludedDemands,
                        planningFailureIsolationCount, planningIsolationLimit, out var planningOwner);
                    if (planningDecision == DisplaceDemandPolicy.PlanningRefusalAction.Isolate)
                    {
                        DisplaceDemandPolicy.TryExcludeDemand(excludedDemands, planningOwner!.Value.ExclusionKey);
                        planningFailureIsolationCount++;
                        planningFailureIsolationLimit = planningIsolationLimit;
                        DisplaceReportingAndFacets.CountDrop(dropLedger, "planningIsolated");
                        isolatedPlanningFailureDetails.Add(
                            planningNote + ":owner=" + DisplaceDemandPolicy.DescribeBuildFacet(planningOwner.Value.Key));
                        planningDiagnostic.Record(
                            "the planning refusal was isolated to one accepted demand; re-planning the unchanged current Mesh without it");
                        continue;
                    }

                    if (planningDecision == DisplaceDemandPolicy.PlanningRefusalAction.Repeat)
                    {
                        return PublishAccuracyLimited(coverage,
                            "RefinementPlanningRefusalRepeatedForExcludedDemand:" + planningFailure +
                            ":owner=" + DisplaceDemandPolicy.DescribeBuildFacet(planningOwner!.Value.Key), planningFailure);
                    }

                    if (planningDecision == DisplaceDemandPolicy.PlanningRefusalAction.Exhausted)
                    {
                        return PublishAccuracyLimited(coverage,
                            "RefinementPlanningRefusalsExhausted:" + planningFailure +
                            ":owner=" + DisplaceDemandPolicy.DescribeBuildFacet(planningOwner!.Value.Key) +
                            ":isolations=" + planningFailureIsolationCount.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                            "/" + planningIsolationLimit.ToString(System.Globalization.CultureInfo.InvariantCulture),
                            planningFailure);
                    }

                    return PublishAccuracyLimited(coverage,
                        planningNote, planningFailure);
                }

                if (candidate.PlanningWorkCount <= 0 ||
                    (testOnlyPlanningWorkLimit > 0 &&
                     candidate.PlanningWorkCount > remainingPlanningWork))
                {
                    return PublishAccuracyLimited(coverage, "PlanningWorkCountNotQualified");
                }

                if (testOnlyPlanningWorkLimit > 0)
                {
                    remainingPlanningWork -= candidate.PlanningWorkCount;
                }
                long nativeEdgeLineageUpper = 0;
                if (sourceMap is null)
                {
                    try
                    {
                        nativeEdgeLineageUpper = checked(sizeof(int) *
                            ((long)candidate.EdgeCountBefore + 1L + candidate.EdgeCountAfter));
                    }
                    catch (OverflowException)
                    {
                        return PublishAccuracyLimited(coverage, "RefinementLineageSizeNotQualified");
                    }
                }

                if (!DisplaceMemoryUpperBounds.TryEstimatePhase3RetainedLiveUpperBytes(candidate, out long phase3RetainedLiveUpperBytes) ||
                    !DisplaceMemoryUpperBounds.TryEstimatePhase4AdditionalLiveUpperBytes(candidate, out long phase4AdditionalLiveUpperBytes) ||
                    !DisplaceResourceAdmission.TryEstimatePhase1AdditionalLiveUpperBytes(candidate, out long phase1SnapshotUpperBytes))
                {
                    return PublishAccuracyLimited(coverage, "RefinementResourceEstimateNotQualified");
                }

                long phase2AdditionalLiveUpperBytes;
                try
                {
                    // The W3 input snapshot remains live while the admitted Builder materializes edge lineage.
                    phase2AdditionalLiveUpperBytes = checked(nativeEdgeLineageUpper + phase1SnapshotUpperBytes);
                }
                catch (OverflowException)
                {
                    return PublishAccuracyLimited(coverage, "RefinementLiveSetSizeNotQualified");
                }

                // Every pass uses the same W4 admission for its exact candidate and current live Meshes.
                var liveSet = new W4LiveSetFacts(
                    candidate, scope, phase1SnapshotUpperBytes, phase2AdditionalLiveUpperBytes,
                    phase3RetainedLiveUpperBytes, phase4AdditionalLiveUpperBytes, 2.0);
                W4CandidateDecision admission = DisplaceResourceAdmission.EvaluateCandidate(candidate, scope, liveSet);
                if (admission.State != W4CandidateState.Admitted)
                {
                    DisplaceReportingAndFacets.CountDrop(dropLedger, "admissionRefused/" + admission.Reason);
                    return PublishAccuracyLimited(coverage,
                        "RefinementCandidateNotAdmitted:" + admission.Reason);
                }

                if (!DisplaceApprovedPassBuilder.TryBuildApprovedPass(
                        currentMesh, candidate, admission, sourcePrepared, out Mesh? refinedMesh,
                        out W5RefinementBirth? birth, out W5NativeLineage? nativeLineage,
                        out DisplaceRefinementFailure buildFailure, out W5FacetKey? failureMarkFacet,
                        out string? buildFailureDetail, out string? topologyTrace) || refinedMesh is null)
                {
                    // One refused build ends this pass, so this counts every candidate dropped by that predicate.
                    DisplaceReportingAndFacets.CountDrop(dropLedger, "buildRefused/" + buildFailure);
                    string buildFailureNote = "RefinementCandidateBuildNotQualified:" + buildFailure +
                        (buildFailureDetail is null ? string.Empty : ":" + buildFailureDetail) +
                        (failureMarkFacet is W5FacetKey failedFacet
                            ? ":markFacet=" + DisplaceDemandPolicy.DescribeBuildFacet(failedFacet)
                            : string.Empty);
                    (W5FacetKey Key, string? ExclusionKey)? owner = failureMarkFacet is W5FacetKey markFacet
                        ? DisplaceDemandPolicy.FindAcceptedDemandOwner(acceptedRegions, markFacet.FaceIndex)
                        : null;
                    if (owner is not { } demand)
                    {
                        return PublishAccuracyLimited(coverage,
                            buildFailureNote + ":owner=unattributed" +
                            (topologyTrace is null ? string.Empty : ":" + topologyTrace));
                    }

                    if (demand.ExclusionKey is not { } exclusionKey)
                    {
                        // An unresolvable facet identity cannot key an isolation: one shared empty key would hide every
                        // other unresolvable row from planning. This is the honest stop, naming the failed facet.
                        return PublishAccuracyLimited(coverage,
                            buildFailureNote + ":owner=" + DisplaceDemandPolicy.DescribeBuildFacet(demand.Key) +
                            ":ownerCouldNotBeEstablished" +
                            (topologyTrace is null ? string.Empty : ":" + topologyTrace));
                    }

                    if (DisplaceDemandPolicy.IsDemandExcluded(excludedDemands, exclusionKey))
                    {
                        return PublishAccuracyLimited(coverage,
                            "RefinementBuildFailureRepeatedForExcludedDemand:" + buildFailure +
                            (buildFailureDetail is null ? string.Empty : ":" + buildFailureDetail) +
                            ":owner=" + DisplaceDemandPolicy.DescribeBuildFacet(demand.Key) +
                            (topologyTrace is null ? string.Empty : ":" + topologyTrace));
                    }

                    // One build failure removes one evidenced demand and replans the unchanged current Mesh. The cap is
                    // the number of demands the failing candidate had accepted, so this cannot outrun its evidence.
                    DisplaceDemandPolicy.TryExcludeDemand(excludedDemands, exclusionKey);
                    buildFailureIsolationCount++;
                    if (buildFailureIsolationLimit < 0)
                    {
                        buildFailureIsolationLimit = acceptedRegions.Count;
                    }

                    if (buildFailureIsolationCount > buildFailureIsolationLimit)
                    {
                        return PublishAccuracyLimited(coverage,
                            "RefinementBuildFailuresExhausted:" + buildFailure +
                            (buildFailureDetail is null ? string.Empty : ":" + buildFailureDetail) +
                            ":owner=" + DisplaceDemandPolicy.DescribeBuildFacet(demand.Key) +
                            ":isolations=" + buildFailureIsolationCount.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                            "/" + buildFailureIsolationLimit.ToString(System.Globalization.CultureInfo.InvariantCulture) +
                            (topologyTrace is null ? string.Empty : ":" + topologyTrace));
                    }

                    isolatedBuildFailureDetails.Add(buildFailureNote + ":owner=" + DisplaceDemandPolicy.DescribeBuildFacet(demand.Key));
                    planningDiagnostic.Record("the build failure was isolated to one accepted demand; re-planning the unchanged current Mesh without it");
                    continue;
                }

                if ((sourceMap is null &&
                     (nativeLineage is null || nativeLineage.Passes != passes + 1)) ||
                    (sourceMap is not null && (birth is null || nativeLineage is not null)))
                {
                    refinedMesh.Dispose();
                    return PublishAccuracyLimited(coverage, "RefinementLineageNotQualified");
                }

                Mesh? previousOwnedMesh = ownedCurrentMesh;
                ownedCurrentMesh = refinedMesh;
                currentMesh = refinedMesh;
                // This is the commit point: the admitted pass advances the current Mesh here, so an exclusion recorded
                // against the previous Mesh no longer describes the geometry any demand is now planned on.
                DisplaceDemandPolicy.ClearDemandExclusionsOnMeshAdvance(excludedDemands);
                planningDiagnostic.MeshAdvanced();
                buildFailureIsolationCount = 0;
                buildFailureIsolationLimit = -1;
                planningFailureIsolationCount = 0;
                planningFailureIsolationLimit = -1;
                currentBirth = birth;
                currentNativeLineage = nativeLineage;
                lastCandidate = candidate;
                subdividedOnGeometricRequest |= candidate.PlannedChildren.Any(child =>
                    candidate.Coverage.CoverageRows.Any(row =>
                        row.OriginalFaceIndex == child.ParentCurrentFace &&
                        string.Equals(row.W7FacetIdentity, child.W7FacetIdentity, StringComparison.Ordinal) &&
                        DisplaceDemandPolicy.IsManualDemandWithoutEstablishedInterval(row, manualTargetEdgeRequested)));
                DisplaceReportingAndFacets.CountDrop(dropLedger, "passesCommitted");
                passes++;
                previousOwnedMesh?.Dispose();
            }
        }
        finally
        {
            ownedCurrentMesh?.Dispose();
        }
    }
}
