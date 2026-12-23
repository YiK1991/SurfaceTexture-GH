using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Wave 3 planar vertical slice: routes qualified single (untrimmed/trimmed) and multi-face planar Auto
/// solves through G2 geometric demand construction and the sole <see cref="WholeDisplacement.ExecuteSpatial"/>
/// pipeline while bypassing dense NativeSeed meshing.
/// </summary>
internal static class PlanarDemandWholePilot
{
    internal const int DefaultMaxTiltedRefinementTriangles = 200_000;

    internal static bool TryExecute(
        DisplaceWholeComputeInputs inputs,
        PreparedGeometryItem prepared,
        AutoSpatialMappingDefinition spatial,
        TextureField decoded,
        SpatialProjectionField field,
        WholeComputeObservationBuilder? observation,
        out GeometryItemResult? pilotResult,
        int maxSubdivisionTriangles = DefaultMaxTiltedRefinementTriangles)
    {
        pilotResult = null;
        if (inputs is null || prepared is null || spatial is null || decoded is null || field is null ||
            maxSubdivisionTriangles < 1 ||
            (!inputs.AutoTargetEdge &&
             (inputs.RequestedEdge is not double manualReqEdge || !double.IsFinite(manualReqEdge) || manualReqEdge <= 0.0)) ||
            prepared.SourceKind == GeometrySourceKind.Mesh ||
            !double.IsFinite(prepared.DocumentSettings.AbsoluteTolerance) ||
            !(prepared.DocumentSettings.AbsoluteTolerance > 0.0) ||
            prepared.SourceEvaluationMap is not { HasEvaluator: true } sourceMap ||
            decoded.Width <= 0 || decoded.Height <= 0 ||
            !double.IsFinite(spatial.PeriodU) || !(spatial.PeriodU > 0.0) ||
            !double.IsFinite(spatial.PeriodV) || !(spatial.PeriodV > 0.0) ||
            !double.IsFinite(spatial.RotationRadians) ||
            !double.IsFinite(spatial.OffsetU) || !double.IsFinite(spatial.OffsetV) ||
            !double.IsFinite(inputs.Height) ||
            !EngineeringAllowanceUnits.TryConvertToModelUnits(
                prepared.DocumentSettings.ModelUnits, inputs.ResolvedEngineeringAllowanceMm, out double allowanceModelUnits))
        {
            return false;
        }

        DemandConstructionOptions demandOptions = DemandConstructionOptions.Default with
        {
            RelativeFeatureAllowanceFraction = inputs.EngineeringAllowanceMm.HasValue
                ? null
                : DemandConstructionOptions.Default.RelativeFeatureAllowanceFraction
        };

        double? manualRequestedEdge = inputs.AutoTargetEdge ? null : inputs.RequestedEdge;
        double chordTol = prepared.DocumentSettings.AbsoluteTolerance;
        SpatialProjectionPlacement placement = spatial.Placement;
        if (prepared.Expectation == GeometryExpectation.Open &&
            sourceMap.TryGetSinglePlanarDomain(chordTol, out PlanarSourceDomain planarDomain))
        {
            UntrimmedPlanarSourceDomain domain = planarDomain.BaseDomain;
            if (!AlignedPlaneMapping.TryResolve(placement, domain, out AlignedPlaneMapping mapping) ||
                !PlanarProjectionAndAssembly.TryComputePlanarDomainProjectionBounds(placement, planarDomain, mapping,
                    out double aMin, out double aMax, out double bMin, out double bMax,
                    out _, out _, out _, out _))
            {
                return false;
            }

            if (planarDomain.IsTrimmed)
            {
                // Slightly pad box bounds around outer trim vertices so trim edges never graze temporary G2 box edges.
                double padA = 1e-4 * (aMax - aMin);
                double padB = 1e-4 * (bMax - bMin);
                aMin -= padA;
                aMax += padA;
                bMin -= padB;
                bMax += padB;
            }

            var spatialScopeTimer = Stopwatch.StartNew();
            var constructionTimer = Stopwatch.StartNew();
            string domainLabel = planarDomain.IsTrimmed ? "single trimmed planar" : "single untrimmed planar";
            RecordPlanarNativeSeedBypass(observation, domainLabel, inputs.AutoTargetEdge, manualRequestedEdge);

            DemandFieldIndex? solveFieldIndex = TryCreateSolveFieldIndex(field, inputs.Height);
            ReconciledDemandResult reconciled = RegionMeshReconciler.ConstructPlanarBox(
                field.ProcessedTexture, placement, inputs.Neutral, inputs.Height, allowanceModelUnits,
                aMin, aMax, bMin, bMax,
                options: demandOptions, precomputedIndex: solveFieldIndex, enablePostDrainSubCellPolish: true, enableExact1DStrips: true, exactBandSubChordSafe: planarDomain.IsTrimmed || placement.RotationRadians != 0.0);

            return TryCompleteSinglePlanar(
                inputs, prepared, spatial, decoded, field, observation,
                spatialScopeTimer, constructionTimer, planarDomain, mapping, reconciled, solveFieldIndex,
                allowanceModelUnits, manualRequestedEdge, maxSubdivisionTriangles, out pilotResult);
        }

        if (sourceMap.TryGetPlanarBrepTopology(chordTol, out PlanarBrepTopology? multiTopology) &&
            multiTopology is { Faces.Length: >= 2 } &&
            multiTopology.IsClosed == (prepared.Expectation == GeometryExpectation.Closed))
        {
            return MultiFacePlanarPilot.TryExecuteMultiFacePlanar(
                inputs, prepared, spatial, decoded, field, observation,
                multiTopology, allowanceModelUnits, manualRequestedEdge, maxSubdivisionTriangles,
                demandOptions, out pilotResult);
        }

        return false;
    }

    private static bool TryCompleteSinglePlanar(
        DisplaceWholeComputeInputs inputs,
        PreparedGeometryItem prepared,
        AutoSpatialMappingDefinition spatial,
        TextureField decoded,
        SpatialProjectionField field,
        WholeComputeObservationBuilder? observation,
        Stopwatch spatialScopeTimer,
        Stopwatch constructionTimer,
        in PlanarSourceDomain planarDomain,
        in AlignedPlaneMapping mapping,
        ReconciledDemandResult reconciled,
        DemandFieldIndex? solveFieldIndex,
        double allowanceModelUnits,
        double? manualRequestedEdge,
        int maxSubdivisionTriangles,
        out GeometryItemResult? pilotResult)
    {
        pilotResult = null;
        UntrimmedPlanarSourceDomain domain = planarDomain.BaseDomain;
        SpatialProjectionPlacement placement = spatial.Placement;
        DemandMeshResult demand = reconciled.Mesh;

        if (!PlanarDomainClipper.TryClipDemandTrianglesToPlanarDomain(
                placement, planarDomain, mapping, demand.Vertices, demand.Triangles,
                out List<(Point3d P0, Point2d SurfaceUv)> clippedVertices,
                out List<(int A, int B, int C)> clippedTriangles,
                out List<bool> preservedFromDemand))
        {
            pilotResult = GeometryItemResult.Failed(
                prepared.Identity,
                GeometryPreparationFailure.InvalidWorkingMesh,
                failureDetail: "Planar G2 demand construction and conformal domain clipping produced no valid manifold Mesh.");
            return true;
        }

        double secondaryAmplitudeMm = AlignedPlaneMapping.ComputeSecondaryAmplitudeMm(mapping, field.ProcessedTexture, inputs.Height);
        BlendedRefinementSummary? blendedSummary = null;
        List<TiltedTriangleAssessment>? tiltedAssessments = null;
        if (secondaryAmplitudeMm > AlignedPlaneMapping.SecondaryNegligibleAmplitudeMm)
        {
            if (!TiltedPlanarMeshRefiner.TryRefineTiltedMeshToBlendedAllowanceCore(
                    placement,
                    domain,
                    field,
                    inputs.Neutral,
                    inputs.Height,
                    allowanceModelUnits,
                    prepared.DocumentSettings.AbsoluteTolerance,
                    clippedVertices,
                    clippedTriangles,
                    maxSubdivisionTriangles,
                    out BlendedRefinementSummary summary,
                    out tiltedAssessments,
                    preservedFromDemand,
                    precomputedIndex: solveFieldIndex))
            {
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.InvalidWorkingMesh,
                    failureDetail: "Tilted planar 3-chart blended refinement could not evaluate the SpatialProjection field.");
                return true;
            }

            blendedSummary = summary;
        }

        bool manualHitBudget = false;
        int manualPasses = 0;
        var domainArr = new[] { domain };
        var mappingArr = new[] { mapping };
        var vertsByFace = new[] { clippedVertices };
        var trisByFace = new[] { clippedTriangles };
        var preservedByFace = new[] { preservedFromDemand };
        var tiltedByFace = new List<TiltedTriangleAssessment>?[] { tiltedAssessments };

        if (manualRequestedEdge is double reqEdge &&
            !PlanarManualSubdivider.TrySubdividePlanarToManualEdge(
                placement, field, inputs.Neutral, inputs.Height, reqEdge,
                prepared.DocumentSettings.AbsoluteTolerance, maxSubdivisionTriangles,
                domainArr, mappingArr, vertsByFace, trisByFace, preservedByFace, tiltedByFace,
                topology: null, canonicalSegsByFace: null, edgeCumSByEdge: null,
                out manualHitBudget, out manualPasses))
        {
            pilotResult = GeometryItemResult.Failed(
                prepared.Identity,
                GeometryPreparationFailure.InvalidWorkingMesh,
                failureDetail: "Manual planar Target Edge subdivision could not evaluate the SpatialProjection field.");
            return true;
        }

        if (!PlanarManualSubdivider.TryBuildUndisplacedMesh(
                clippedVertices, clippedTriangles,
                out Mesh? refinedMesh, out Point2d[]? uvArray) ||
            refinedMesh is null || uvArray is null)
        {
            refinedMesh?.Dispose();
            pilotResult = GeometryItemResult.Failed(
                prepared.Identity,
                GeometryPreparationFailure.InvalidWorkingMesh,
                failureDetail: "Planar G2 demand construction and conformal domain clipping produced no valid manifold Mesh.");
            return true;
        }

        constructionTimer.Stop();

        var sourceFaces = new int[refinedMesh.Faces.Count];
        var sourceSides = new GeometrySourceSide[refinedMesh.Faces.Count];
        Array.Fill(sourceSides, domain.ActualSide);
        int totalPasses = 1 + (blendedSummary?.PassesExecuted ?? 0) + manualPasses;
        bool isTrimmedDomain = planarDomain.IsTrimmed;
        AlignedPlaneMapping localMapping = mapping;
        string modelUnits = prepared.DocumentSettings.ModelUnits.ToString();
        var reconciledArr = new[] { reconciled };
        var secAmpArr = new[] { secondaryAmplitudeMm };
        var blendedArr = new BlendedRefinementSummary?[] { blendedSummary };
        string? domainLimitation = DescribePlanarRefinementLimitation(
            reconciledArr, blendedArr, allowanceModelUnits, modelUnits, isMultiFace: false);

        return TrySolveAndPublishPlanarMesh(
            inputs, prepared, spatial, decoded, field, observation,
            spatialScopeTimer, constructionTimer, refinedMesh, sourceFaces, sourceSides, uvArray,
            totalPasses, domainLimitation, manualRequestedEdge, manualHitBudget, maxSubdivisionTriangles,
            (preMesh, postMesh) => PlanarMeshAccuracyAudit.AuditPublishedPlanarAccuracyReport(
                placement, field, inputs.Neutral, inputs.Height, allowanceModelUnits, modelUnits,
                prepared.DocumentSettings.AbsoluteTolerance, preMesh, postMesh,
                domainArr, reconciledArr, secAmpArr, blendedArr, sourceFaces,
                preservedByFace, tiltedByFace, solveFieldIndex),
            (cov, off, vCount, fCount, units, actualMaxEdge) => PlanarProjectionAndAssembly.DescribePlanarDemandDecision(
                reconciled, inputs.ResolvedEngineeringAllowanceMm, allowanceModelUnits, localMapping, vCount, fCount,
                units, inputs.Texture?.ContentIdentity, cov, off, inputs.Height,
                blendedSummary, isTrimmedDomain, manualRequestedEdge, actualMaxEdge, manualHitBudget,
                inputs.EngineeringAllowanceMm.HasValue),
            out pilotResult);
    }

    internal static void RecordPlanarNativeSeedBypass(
        WholeComputeObservationBuilder? observation,
        string domainLabel,
        bool isAutoTargetEdge,
        double? manualRequestedEdge)
    {
        string modeLabel = isAutoTargetEdge
            ? "Auto solve"
            : FormattableString.Invariant($"Manual solve (requested {manualRequestedEdge:R})");
        observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
            attempted: false,
            attemptedReason: $"No native rebuild was attempted because the qualified {domainLabel} {modeLabel} routed directly through G2 demand mesh construction.",
            generated: false,
            generatedReason: $"No native candidate was generated because the qualified planar {modeLabel} bypassed PrepareAutoNativeSeed.",
            adopted: false,
            adoptedReason: $"No Auto native candidate was adopted because the qualified planar {modeLabel} constructed its working Mesh directly from G2 demand RegionMeshReconciler.",
            fellBack: false,
            fellBackReason: $"No fallback occurred because the qualified planar {modeLabel} bypassed NativeSeed cleanly."));
        observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
            $"Native seeding was bypassed cleanly by the qualified {domainLabel} {modeLabel}.");
    }

    internal static string? DescribePlanarRefinementLimitation(
        ReconciledDemandResult[] reconciledByFace,
        BlendedRefinementSummary?[] blendedByFace,
        double allowanceModelUnits,
        string modelUnits,
        bool isMultiFace)
    {
        int uncertTiltedFaces = 0;
        int uncertTiltedTris = 0;
        int totalTiltedTris = 0;
        int uncertDemandRegions = 0;
        double maxTiltedErr = 0.0;
        double maxDemandErr = 0.0;
        string? lastTiltedStop = null;

        for (int fi = 0; fi < reconciledByFace.Length; fi++)
        {
            if (blendedByFace[fi] is { UncertifiedTriangleCount: > 0 } bs)
            {
                uncertTiltedFaces++;
                uncertTiltedTris += bs.UncertifiedTriangleCount;
                totalTiltedTris += bs.FinalTriangleCount;
                lastTiltedStop = bs.StopReason;
                if (bs.MaxErrorOrBoundMm > maxTiltedErr) maxTiltedErr = bs.MaxErrorOrBoundMm;
            }
            else if (reconciledByFace[fi].Mesh.Metrics.UncertifiedRegionCount > 0 && blendedByFace[fi] is null)
            {
                uncertDemandRegions += reconciledByFace[fi].Mesh.Metrics.UncertifiedRegionCount;
                if (reconciledByFace[fi].Mesh.Metrics.MaxUnresolvedDemandMm > maxDemandErr)
                {
                    maxDemandErr = reconciledByFace[fi].Mesh.Metrics.MaxUnresolvedDemandMm;
                }
            }
        }

        if (uncertTiltedFaces > 0)
        {
            return isMultiFace
                ? FormattableString.Invariant(
                    $"Multi-face tilted planar 3-chart blended refinement left uncertified triangles on {uncertTiltedFaces} face(s) (max blended error {maxTiltedErr:R} {modelUnits}, threshold {allowanceModelUnits:R} {modelUnits}). The current-resolution Mesh remains the published Result.")
                : FormattableString.Invariant(
                    $"Tilted planar 3-chart blended refinement left {uncertTiltedTris} of {totalTiltedTris} triangle(s) uncertified (max blended error {maxTiltedErr:R} {modelUnits}, threshold {allowanceModelUnits:R} {modelUnits}; {lastTiltedStop ?? "refinement limit reached"}). The current-resolution Mesh remains the published Result.");
        }

        if (uncertDemandRegions > 0)
        {
            string prefix = isMultiFace ? "Multi-face planar G2 demand" : "Planar G2 demand";
            return FormattableString.Invariant(
                $"{prefix} left {uncertDemandRegions} uncertified region(s) (max unresolved demand {maxDemandErr:R} {modelUnits}). The current-resolution Mesh remains the published Result.");
        }

        return null;
    }

    internal static bool TrySolveAndPublishPlanarMesh(
        DisplaceWholeComputeInputs inputs,
        PreparedGeometryItem prepared,
        AutoSpatialMappingDefinition spatial,
        TextureField decoded,
        SpatialProjectionField field,
        WholeComputeObservationBuilder? observation,
        Stopwatch spatialScopeTimer,
        Stopwatch constructionTimer,
        Mesh refinedMesh,
        int[] sourceFaces,
        GeometrySourceSide[] sourceSides,
        Point2d[] uvArray,
        int totalPasses,
        string? initialRefinementLimitation,
        double? manualRequestedEdge,
        bool manualBudgetClamped,
        int manualBudgetCap,
        Func<Mesh, Mesh?, DisplaceAccuracyReport> createAccuracyReport,
        Func<SourceTargetCoverage, SourceTargetBasePointOffset, int, int, string, double?, string> describeDecision,
        out GeometryItemResult? pilotResult)
    {
        pilotResult = null;
        try
        {
            if (!WholeItemTriangleBudget.ValidateFinalMeshFaceCount(
                    refinedMesh, WholeItemTriangleBudget.DefaultWholeItemMaxTriangles, out string? meshBudgetErr))
            {
                observation?.MarkUnmeasured(WholeComputeStage.M1, meshBudgetErr!);
                pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: meshBudgetErr);
                return true;
            }

            int faceCount = refinedMesh.Faces.Count;
            int vertexCount = refinedMesh.Vertices.Count;
            var sourcePlaced = new bool[vertexCount];
            Array.Fill(sourcePlaced, true);

            var birth = new W5RefinementBirth(
                prepared.Mesh.Faces.Count,
                Array.Empty<int>(),
                sourceFaces,
                uvArray,
                Array.Empty<int>(),
                Array.Empty<double>(),
                passes: totalPasses,
                sourcePlacedByCurrentVertex: sourcePlaced,
                sourceSideByCurrentFace: sourceSides);

            var currentSourceMap = new BrepSourceEvaluationMap(sourceFaces, sourceSides, uvArray);
            var currentPrepared = new PreparedGeometryItem(
                prepared.Identity,
                prepared.SourceKind,
                prepared.Expectation,
                prepared.DocumentSettings,
                refinedMesh,
                currentSourceMap);

            observation?.ObserveMesh(
                WholeComputeStage.Mpre,
                refinedMesh,
                currentSourceMap,
                currentPrepared,
                WholeComputeObservationStatus.OBSERVED,
                evaluatingMap: prepared.SourceEvaluationMap,
                evaluatingOwner: prepared,
                birth: birth);

            var sourceCoverage = new SourceTargetCoverage();
            var basePointOffset = new SourceTargetBasePointOffset();
            GeometryItemResult result = WholeDisplacement.ExecuteSpatial(
                currentPrepared, spatial, field, inputs.Neutral, inputs.Height,
                sourceCoverage, originalSource: prepared, birth: birth, basePointOffset: basePointOffset);

            string modelUnits = prepared.DocumentSettings.ModelUnits.ToString();
            DisplaceAccuracyReport accuracyReport = createAccuracyReport(refinedMesh, result.Mesh);

            if (result.State == GeometryResultState.Failure || result.Mesh is null)
            {
                observation?.MarkUnmeasured(WholeComputeStage.M1,
                    "Whole displacement did not COMPUTE a final Mesh: " + result.Failure + ".");
                pilotResult = result.WithAccuracyReport(accuracyReport);
                return true;
            }

            observation?.ObserveMesh(
                WholeComputeStage.M1,
                result.Mesh,
                result.SourceEvaluationMap,
                currentPrepared,
                WholeComputeObservationStatus.COMPUTED_NOT_PUBLISHED,
                evaluatingMap: prepared.SourceEvaluationMap,
                evaluatingOwner: prepared,
                birth: birth);

            DisplaceFinalMeshErrorReport finalError = DisplaceQuality.DescribeFinalMeshError(
                refinedMesh, result.Mesh, spatial, decoded, field, inputs.Neutral, inputs.Height,
                prepared.DocumentSettings.AbsoluteTolerance, inputs.Texture?.ContentIdentity, modelUnits);
            spatialScopeTimer.Stop();

            double? actualMaximumEdge =
                result.Mesh.Vertices.Count == refinedMesh.Vertices.Count &&
                result.Mesh.Faces.Count == refinedMesh.Faces.Count &&
                accuracyReport.EffectiveEdge is double auditedEdge
                    ? auditedEdge
                    : DisplaceQuality.TryGetMaximumSurfaceEdge(result.Mesh, out double measuredEdge)
                        ? measuredEdge
                        : null;
            finalError.RefinementElapsedMilliseconds = constructionTimer.Elapsed.TotalMilliseconds;
            finalError.RefinementPassCount = totalPasses;
            finalError.SpatialSolveElapsedMilliseconds = spatialScopeTimer.Elapsed.TotalMilliseconds;
            finalError.AutoTargetEdgeDecision = describeDecision(
                sourceCoverage, basePointOffset, vertexCount, faceCount, modelUnits, actualMaximumEdge);
            finalError.RefinementLimitation = initialRefinementLimitation;

            if (manualRequestedEdge is double reqEdge)
            {
                AppendManualTargetEdgeLimitations(
                    finalError, reqEdge, actualMaximumEdge, manualBudgetClamped, manualBudgetCap,
                    prepared.DocumentSettings.AbsoluteTolerance, modelUnits);
            }

            bool incompleteSourceTargets = sourceCoverage.ApproximatedLocations > 0 ||
                                           sourceCoverage.FellBackLocations > 0 ||
                                           sourceCoverage.UnavailableReason is not null;
            if (incompleteSourceTargets &&
                DisplaceWholeCompute.DescribeSourceTargetCoverage(sourceCoverage) is { } coverageLimitation)
            {
                finalError.RefinementLimitation = string.IsNullOrWhiteSpace(finalError.RefinementLimitation)
                    ? coverageLimitation
                    : finalError.RefinementLimitation + " " + coverageLimitation;
            }

            GeometryItemResult published = DisplaceWholeCompute.AttachReportEvidence(
                result, accuracyReport, finalError);
            if (incompleteSourceTargets)
            {
                published = DisplaceWholeCompute.AttachSourceRebuildLimitation(
                    published,
                    DisplaceWholeCompute.DescribeSourceTargetBasePointOffset(
                        basePointOffset, inputs.Height, modelUnits));
            }

            pilotResult = published;
            return true;
        }
        finally
        {
            refinedMesh.Dispose();
        }
    }

    internal static void AppendManualTargetEdgeLimitations(
        DisplaceFinalMeshErrorReport finalError,
        double requestedEdge,
        double? actualMaximumEdge,
        bool manualBudgetClamped,
        int manualBudgetCap,
        double absoluteTolerance,
        string modelUnits)
    {
        string units = string.IsNullOrWhiteSpace(modelUnits) ? "unknown units" : modelUnits;
        bool exceeded = actualMaximumEdge is not double actual ||
                        !double.IsFinite(actual) ||
                        actual - requestedEdge > absoluteTolerance;
        if (manualBudgetClamped && exceeded)
        {
            string actualText = actualMaximumEdge is double a && double.IsFinite(a)
                ? a.ToString("R", CultureInfo.InvariantCulture) + " " + units
                : "unavailable";
            string budgetNote = FormattableString.Invariant(
                $"Manual Target Edge budget-clamped at {manualBudgetCap} triangle limit (requested {requestedEdge:R} {units}; achieved final max edge {actualText}). The safe current Mesh remains published.");
            finalError.RefinementLimitation = WholeItemTriangleBudget.AppendBudgetLimitedLimitation(finalError.RefinementLimitation, budgetNote);
        }

        if (DisplaceWholeCompute.DescribeRequestedEdgeLimitation(
                requestedEdge, actualMaximumEdge, absoluteTolerance, modelUnits) is { } reqLimitation)
        {
            finalError.RefinementLimitation = string.IsNullOrWhiteSpace(finalError.RefinementLimitation)
                ? reqLimitation
                : finalError.RefinementLimitation + " " + reqLimitation;
        }

        if (DisplaceQuality.DescribeProductionResolution(
                requestedEdge, actualMaximumEdge, modelUnits, fromRequestedEdge: true) is { } prodLimitation)
        {
            finalError.RefinementLimitation = string.IsNullOrWhiteSpace(finalError.RefinementLimitation)
                ? prodLimitation
                : finalError.RefinementLimitation + " " + prodLimitation;
        }
    }

    internal static DemandFieldIndex? TryCreateSolveFieldIndex(SpatialProjectionField field, double height)
    {
        if (height == 0.0)
        {
            return null;
        }

        field.ProcessedTexture.SampleRepeatRange(0.0, 1.0, 0.0, 1.0, out double gMin, out double gMax);
        return gMax > gMin ? new DemandFieldIndex(field.ProcessedTexture) : null;
    }

}
