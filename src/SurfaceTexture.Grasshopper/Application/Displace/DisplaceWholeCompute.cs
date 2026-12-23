using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal static class DisplaceWholeCompute
{
    internal const double SeedFaceBudget = DisplaceWholeNativeSeedPlanner.SeedFaceBudget;
    internal const double AutoNativeSeedFacesPerArea = DisplaceWholeNativeSeedPlanner.AutoNativeSeedFacesPerArea;
    internal static GeometryItemResult? Execute(DisplaceWholeComputeInputs inputs)
    {
        if (inputs?.Geometry is not { } geometry)
        {
            return null;
        }
        using var observationScope = new WholeComputeObservationScope(inputs.ObservationObserver);
        WholeComputeObservationBuilder? observation = observationScope.Builder;
        var identity = geometry.Identity;
        if (inputs.Texture is null)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.ComputeTextureMissing);
        }
        if (!inputs.HeightPresent)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.ComputeHeightUnavailable);
        }
        if (!double.IsFinite(inputs.Height))
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.DisplaceHeightInvalid);
        }
        if (!double.IsFinite(inputs.Smoothing) || inputs.Smoothing < 0.0)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.DisplaceSmoothingInvalid);
        }
        if (inputs.Neutral != TextureNeutral.Black && inputs.Neutral != TextureNeutral.MidGray)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.DisplaceNeutralInvalid);
        }
        if (!inputs.AutoTargetEdge &&
            (inputs.RequestedEdge is not { } manualEdge || !double.IsFinite(manualEdge) || manualEdge <= 0.0))
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.DisplaceTargetEdgeInvalid);
        }
        if (inputs.EngineeringAllowanceMm is double explicitAllowance &&
            (!double.IsFinite(explicitAllowance) || explicitAllowance <= 0.0))
        {
            return GeometryItemResult.Failed(
                identity,
                GeometryPreparationFailure.InvalidDisplacementInput,
                failureDetail: "EngineeringAllowanceMm must be finite and greater than zero when specified.");
        }
        TextureField decoded;
        try { decoded = inputs.PrevalidatedTexture is { } pv && ReferenceEquals(pv.Source, inputs.Texture) ? pv.Field : inputs.Texture.ResolveCurrentField(); }
        catch (Exception exception) { return GeometryItemResult.Failed(identity, GeometryPreparationFailure.TextureDecodeFailed, failureDetail: exception.GetType().Name + ": " + exception.Message); }
        GeometryPreparationOutcome? lazyPreparation = null;
        SpatialProjectionField? spatialField = null;
        AutoSpatialMappingDefinition? candidateSpatial = inputs.SpatialMappingDefinition;
        if (candidateSpatial is not null)
        {
            try
            {
                spatialField = new SpatialProjectionField(decoded, inputs.Smoothing, inputs.Invert);
            }
            catch (Exception exception)
            {
                return GeometryItemResult.Failed(identity, GeometryPreparationFailure.SpatialFieldConstructionFailed,
                    failureDetail: exception.GetType().Name + ": " + exception.Message);
            }
        }
        if (observation is null && candidateSpatial is not null && spatialField is { } lazyField)
        {
            var rawOutcome = GeometrySourcePreparer.ResolveRawSource(geometry);
            if (rawOutcome.RawSource is not { } rawSource)
            {
                return GeometryItemResult.Failed(
                    identity,
                    rawOutcome.Failure ?? GeometryPreparationFailure.GeometryPreparationStateInconsistent);
            }
            using (rawSource)
            {
                if (SphereDemandWholePilot.TryExecute(
                        inputs, prepared: null, candidateSpatial, decoded, lazyField, observation: null,
                        out GeometryItemResult? lazySphereResult, rawSource: rawSource))
                {
                    return lazySphereResult;
                }
                if (NurbsDemandWholePilot.TryExecute(inputs, prepared: null, candidateSpatial, decoded, lazyField, observation: null, out GeometryItemResult? lazyNurbs, rawSource: rawSource)) { return lazyNurbs; }
                lazyPreparation = rawSource.MaterializeSeedMesh();
            }
        }
        var preparation = lazyPreparation ?? (observation is null
            ? GeometrySourcePreparer.Prepare(geometry)
            : GeometrySourcePreparer.PrepareWithObservation(geometry, observation.SourceObserver));
        if (preparation.Prepared is not { } prepared)
        {
            observation?.MarkUnmeasured(WholeComputeStage.M0,
                "Initial source preparation failed: " + preparation.Failure + ".");
            return GeometryItemResult.Failed(
                identity,
                preparation.Failure ?? GeometryPreparationFailure.GeometryPreparationStateInconsistent);
        }
        if (lazyPreparation is null)
        {
            observation?.ObserveMesh(WholeComputeStage.M0, prepared.Mesh, prepared.SourceEvaluationMap, prepared);
        }
        bool preparedOwned = true;
        string? sourceRebuildLimitation = null;
        string? autoNativeSeedDecision = null;
        DisplaceQualityGuardResult? manualPreBuildBudget = null;
        double? manualEffectiveEdge = null;
        try
        {
            if (candidateSpatial is not null && spatialField is { } dispatchField)
            {
                if (PlanarDemandWholePilot.TryExecute(
                        inputs, prepared, candidateSpatial, decoded, dispatchField, observation,
                        out GeometryItemResult? pilotResult))
                {
                    return pilotResult;
                }
                if (CylinderDemandWholePilot.TryExecute(
                        inputs, prepared, candidateSpatial, decoded, dispatchField, observation,
                        out GeometryItemResult? cylinderPilotResult))
                {
                    return cylinderPilotResult;
                }
                if (NativePlanarDemandWholePilot.TryExecute(
                        inputs, prepared, candidateSpatial, decoded, dispatchField, observation,
                        out GeometryItemResult? nativePlanarPilotResult))
                {
                    return nativePlanarPilotResult;
                }
                if (SphereDemandWholePilot.TryExecute(
                        inputs, prepared, candidateSpatial, decoded, dispatchField, observation,
                        out GeometryItemResult? spherePilotResult))
                {
                    return spherePilotResult;
                }
                if (NurbsDemandWholePilot.TryExecute(inputs, prepared, candidateSpatial, decoded, dispatchField, observation, out GeometryItemResult? nurbsResult)) { return nurbsResult; }
            }
            prepared = PrepareAutoNativeSeed(
                geometry, prepared, inputs, decoded,
                out sourceRebuildLimitation, out autoNativeSeedDecision, observation)!;
            if (!inputs.AutoTargetEdge)
            {
                manualPreBuildBudget = DisplaceQuality.EvaluateGuard(
                    prepared.Mesh, inputs.RequestedEdge, auto: false, DisplaceQualityScope.Whole);
                if (ApplySourceBudgetGuard(identity, manualPreBuildBudget) is { } sourceFailure)
                {
                    return sourceFailure;
                }
                if (manualPreBuildBudget.EffectiveEdge is not { } selectedEdge ||
                    !double.IsFinite(selectedEdge) || selectedEdge <= 0.0)
                {
                    return GeometryItemResult.Failed(identity, GeometryPreparationFailure.SourceResourceLimitExceeded);
                }
                manualEffectiveEdge = manualPreBuildBudget.State == DisplaceQualityGuardState.ManualBlocked
                    ? inputs.RequestedEdge
                    : selectedEdge;
                double? nativeSeedEdge = SelectManualNativeSeedEdge(prepared.SourceKind, manualPreBuildBudget);
                if (nativeSeedEdge is { } candidateSeedEdge &&
                    DisplaceQuality.TryGetMaximumSurfaceEdge(prepared.Mesh, out double admissionMaximumEdge) &&
                    candidateSeedEdge < admissionMaximumEdge &&
                    !NativeSeedFitsAdmissionBudget(prepared.Mesh, candidateSeedEdge, out string? seedRefusal))
                {
                    observation?.MarkUnmeasured(WholeComputeStage.NativeSeed, seedRefusal!);
                    sourceRebuildLimitation = seedRefusal;
                    nativeSeedEdge = null;
                }
                if (nativeSeedEdge is { } selectedNativeSeedEdge &&
                    double.IsFinite(selectedNativeSeedEdge) && selectedNativeSeedEdge > 0.0 &&
                    DisplaceQuality.TryGetMaximumSurfaceEdge(prepared.Mesh, out double seedMaximumEdge) &&
                    selectedNativeSeedEdge < seedMaximumEdge)
                {
                    PreparedGeometryItem baselineForNative = prepared;
                    bool retainBaseline = false;
                    try
                    {
                        GeometryPreparationOutcome? densePreparation = null;
                        string? nativePreparationException = null;
                        try
                        {
                            densePreparation = GeometrySourcePreparer.Prepare(geometry, selectedNativeSeedEdge);
                        }
                        catch (OutOfMemoryException exception)
                        {
                            observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
                                "Native seed preparation reached a memory limit: " + exception.GetType().Name + ".");
                            return GeometryItemResult.Failed(identity,
                                GeometryPreparationFailure.SourceResourceLimitExceeded,
                                failureDetail: exception.GetType().Name + ": " + exception.Message);
                        }
                        catch (Exception exception)
                        {
                            nativePreparationException = exception.GetType().Name + ": " + exception.Message;
                        }
                        if (nativePreparationException is not null)
                        {
                            observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
                                "Native seed preparation failed: " + nativePreparationException + ".");
                            retainBaseline = true;
                            sourceRebuildLimitation = DescribeManualNativeSeedLimitation(nativePreparationException);
                        }
                        else if (densePreparation is { } nativeOutcome && nativeOutcome.Prepared is { } candidate)
                        {
                            if (nativeOutcome.Failure is not null)
                            {
                                observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
                                    "Native seed preparation returned an inconsistent candidate: " + nativeOutcome.Failure + ".");
                                ReleasePreparedSource(candidate);
                                return GeometryItemResult.Failed(identity,
                                    GeometryPreparationFailure.GeometryPreparationStateInconsistent);
                            }
                            if (!ReferenceEquals(candidate, baselineForNative))
                            {
                                observation?.ObserveMesh(
                                    WholeComputeStage.NativeSeed,
                                    candidate.Mesh,
                                    candidate.SourceEvaluationMap,
                                    candidate);
                            }
                            prepared = candidate;
                            preparedOwned = true;
                        }
                        else if (densePreparation is { } failedNative &&
                            CanRetainManualBaselineAfterNativeFailure(failedNative.Failure))
                        {
                            observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
                                "Native seed was not produced: " + failedNative.Failure + ".");
                            retainBaseline = true;
                            prepared = SelectManualNativeSeedOrBaseline(
                                prepared, failedNative, out sourceRebuildLimitation);
                        }
                        else
                        {
                            GeometryPreparationFailure failure = densePreparation?.Failure ??
                                GeometryPreparationFailure.GeometryPreparationStateInconsistent;
                            observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
                                "Native seed was not produced: " + failure + ".");
                            return GeometryItemResult.Failed(identity, failure);
                        }
                    }
                    finally
                    {
                        if (!retainBaseline)
                        {
                            ReleasePreparedSource(baselineForNative);
                            if (ReferenceEquals(prepared, baselineForNative)) preparedOwned = false;
                        }
                    }
                }
                else if (sourceRebuildLimitation is null)
                {
                    observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
                        "No denser Native seed was selected by the current Manual Target Edge request.");
                }
            }
            if (spatialField is { } fieldBuilt && candidateSpatial is { } spatialDefinition)
            {
                var spatialResult = ExecuteSpatial(
                    inputs, prepared, spatialDefinition, decoded, manualPreBuildBudget, manualEffectiveEdge,
                    observation, fieldBuilt);
                return AttachSourceRebuildLimitation(spatialResult, sourceRebuildLimitation, autoNativeSeedDecision);
            }
            var refinement = DisplaceQuality.Refine(
                prepared.Mesh,
                spatial: null,
                decodedField: decoded,
                processedField: null,
                neutral: inputs.Neutral,
                height: inputs.Height,
                documentTolerance: prepared.DocumentSettings.AbsoluteTolerance,
                numericalMargin: double.NaN,
                contentIdentity: inputs.Texture!.ContentIdentity,
                sourceMap: prepared.SourceEvaluationMap,
                scope: DisplaceQualityScope.Whole,
                requestedMaximumEdge: manualEffectiveEdge ?? inputs.RequestedEdge);
            return GeometryItemResult.Failed(
                identity,
                refinement.Failure.HasValue
                    ? GeometryPreparationFailure.QualityRefinementRejected
                    : GeometryPreparationFailure.LegacyMappingRouteNotQualified,
                refinement.Failure);
        }
        finally
        {
            if (preparedOwned)
            {
                try
                {
                    prepared.ReleaseSourceEvaluation();
                }
                finally
                {
                    prepared.Mesh.Dispose();
                }
            }
        }
    }
    internal static double? SelectManualNativeSeedEdge(
        GeometrySourceKind sourceKind,
        DisplaceQualityGuardResult preBuildGuard)
    {
        ArgumentNullException.ThrowIfNull(preBuildGuard);
        if (sourceKind == GeometrySourceKind.Mesh)
        {
            return null;
        }

        return preBuildGuard.State switch
        {
            DisplaceQualityGuardState.Executable or DisplaceQualityGuardState.ManualBlocked =>
                preBuildGuard.RequestedEdge ?? preBuildGuard.EffectiveEdge,
            _ => null,
        };
    }

    /// <summary>
    /// R149-0: a Brep or Surface native seed is produced by the native mesher, which allocates the whole mesh before any
    /// caller can inspect it. The resident-mesh guard deliberately says nothing about that build, so the projection is
    /// made here from the one resource model, and the seed is refused rather than attempted when it does not fit. It
    /// uses the same admission envelope as every other candidate; it does not introduce a second budget authority.
    /// </summary>
    internal static bool NativeSeedFitsAdmissionBudget(Mesh baselineMesh, double seedEdge, out string? refusalReason) => DisplaceWholeNativeSeedPlanner.NativeSeedFitsAdmissionBudget(baselineMesh, seedEdge, out refusalReason);
    internal static bool NativeSeedProjectionFits(double projectedBytes, double admissionLimit, double seedEdge, out string? refusal) => DisplaceWholeNativeSeedPlanner.NativeSeedProjectionFits(projectedBytes, admissionLimit, seedEdge, out refusal);
    internal static bool CanRetainManualBaselineAfterNativeFailure(GeometryPreparationFailure? failure) => failure is GeometryPreparationFailure.MeshingFailed or GeometryPreparationFailure.SourceEvaluationFailed;
    internal static PreparedGeometryItem SelectManualNativeSeedOrBaseline(PreparedGeometryItem baseline, GeometryPreparationOutcome nativePreparation, out string? limitation) => DisplaceWholeNativeSeedPlanner.SelectManualNativeSeedOrBaseline(baseline, nativePreparation, out limitation);
    internal static string DescribeManualNativeSeedLimitation(string detail) => DisplaceWholeNativeSeedPlanner.DescribeManualNativeSeedLimitation(detail);
    private static GeometryItemResult ExecuteSpatial(
        DisplaceWholeComputeInputs inputs,
        PreparedGeometryItem prepared,
        AutoSpatialMappingDefinition spatial,
        TextureField decoded,
        DisplaceQualityGuardResult? manualPreBuildBudget,
        double? manualEffectiveEdge,
        WholeComputeObservationBuilder? observation,
        SpatialProjectionField? prebuiltField = null)
    {
        var identity = prepared.Identity;
        var spatialScopeTimer = System.Diagnostics.Stopwatch.StartNew();
        DisplaceTargetEdgeEstimate? autoEstimate = inputs.AutoTargetEdge
            ? DisplaceQuality.EstimateTargetEdgeSpatial(prepared.Mesh, spatial, decoded.Width, decoded.Height)
            : null;
        double? requestedEdge = inputs.AutoTargetEdge
            ? autoEstimate!.RequestedEdge
            : manualEffectiveEdge ?? inputs.RequestedEdge;
        DisplaceQualityGuardResult sourceBudget = DisplaceQuality.EvaluateGuard(
            prepared.Mesh, requestedEdge, inputs.AutoTargetEdge, DisplaceQualityScope.Whole);
        if (ApplySourceBudgetGuard(identity, sourceBudget) is { } sourceBudgetFailure)
        {
            return sourceBudgetFailure;
        }
        double? refinementTargetEdge = inputs.AutoTargetEdge ? null : requestedEdge;
        double? autoFaceBudget = null;
        SpatialProjectionField field;
        if (prebuiltField is not null)
        {
            field = prebuiltField;
        }
        else
        {
            try
            {
                field = new SpatialProjectionField(decoded, inputs.Smoothing, inputs.Invert);
            }
            catch (Exception exception)
            {
                return GeometryItemResult.Failed(identity, GeometryPreparationFailure.SpatialFieldConstructionFailed,
                    failureDetail: exception.GetType().Name + ": " + exception.Message);
            }
        }
        var refinementTimer = System.Diagnostics.Stopwatch.StartNew();
        DisplaceRefinementResult refinement = InvokeRefinementWithRequestedEdge(
            inputs,
            requestedEdge => DisplaceQuality.Refine(
                prepared.Mesh,
                spatial,
                decoded,
                field,
                inputs.Neutral,
                inputs.Height,
                prepared.DocumentSettings.AbsoluteTolerance,
                numericalMargin: 0.0,
                contentIdentity: inputs.Texture?.ContentIdentity,
                sourceMap: prepared.SourceEvaluationMap,
                scope: DisplaceQualityScope.Whole,
                requestedMaximumEdge: requestedEdge,
                sourcePrepared: prepared,
                autoFaceBudget: autoFaceBudget),
            refinementTargetEdge);
        bool coverageFallback = false;
        string? planningNote = refinement.Failure?.ToString() ?? refinement.QualityLimitation;
        refinementTimer.Stop();
        Mesh? candidateMesh = refinement?.Mesh;
        if (candidateMesh is null)
        {
            candidateMesh = prepared.Mesh;
            coverageFallback = true;
        }
        Mesh refinedMesh = candidateMesh ?? prepared.Mesh;
        try
        {
            BrepSourceEvaluationMap? currentSourceMap = prepared.SourceEvaluationMap;
            if (!ReferenceEquals(refinedMesh, prepared.Mesh) &&
                refinement?.Birth is { SourceUvByCurrentVertex: not null } birth)
            {
                currentSourceMap = birth.SourceSideByCurrentFace is { Length: > 0 } sides
                    ? new BrepSourceEvaluationMap(
                        birth.SourceFaceByCurrentFace, sides, birth.SourceUvByCurrentVertex)
                    : new BrepSourceEvaluationMap(
                        birth.SourceFaceByCurrentFace, birth.SourceUvByCurrentVertex);
            }
            var currentPrepared = ReferenceEquals(refinedMesh, prepared.Mesh)
                ? prepared
                : new PreparedGeometryItem(
                    prepared.Identity, prepared.SourceKind, prepared.Expectation, prepared.DocumentSettings,
                    refinedMesh, currentSourceMap);
            observation?.ObserveMesh(
                WholeComputeStage.Mpre,
                refinedMesh,
                currentSourceMap,
                currentPrepared,
                WholeComputeObservationStatus.OBSERVED,
                evaluatingMap: prepared.SourceEvaluationMap,
                evaluatingOwner: prepared,
                birth: refinement?.Birth);
            SourceTargetCoverage sourceCoverage = new SourceTargetCoverage();
            var basePointOffset = inputs.AutoTargetEdge ? new SourceTargetBasePointOffset() : null;
            GeometryItemResult result = WholeDisplacement.ExecuteSpatial(
                currentPrepared, spatial, field, inputs.Neutral, inputs.Height, sourceCoverage,
                originalSource: prepared, birth: refinement?.Birth, basePointOffset: basePointOffset);
            if (result.State == GeometryResultState.Failure || result.Mesh is null)
            {
                observation?.MarkUnmeasured(WholeComputeStage.M1,
                    "Whole displacement did not COMPUTE a final Mesh: " + result.Failure + ".");
                return refinement?.AccuracyReport is { } accuracy
                    ? result.WithAccuracyReport(accuracy)
                    : result;
            }
            observation?.ObserveMesh(
                WholeComputeStage.M1,
                result.Mesh,
                result.SourceEvaluationMap,
                currentPrepared,
                WholeComputeObservationStatus.COMPUTED_NOT_PUBLISHED,
                evaluatingMap: prepared.SourceEvaluationMap,
                evaluatingOwner: prepared,
                birth: refinement?.Birth);
            DisplaceFinalMeshErrorReport finalError = DisplaceQuality.DescribeFinalMeshError(
                refinedMesh, result.Mesh, spatial, decoded, field,
                inputs.Neutral, inputs.Height, prepared.DocumentSettings.AbsoluteTolerance,
                inputs.Texture?.ContentIdentity, prepared.DocumentSettings.ModelUnits.ToString());
            finalError.RefinementElapsedMilliseconds = refinementTimer.Elapsed.TotalMilliseconds;
            if (refinement is { } measuredRefinement)
            {
                finalError.RefinementPassCount = measuredRefinement.Passes;
            }
            finalError.SpatialSolveElapsedMilliseconds = spatialScopeTimer.Elapsed.TotalMilliseconds;
            string units = prepared.DocumentSettings.ModelUnits.ToString();
            if (inputs.AutoTargetEdge)
                finalError.AutoTargetEdgeDecision = DescribeAutoTargetEdgeDecision(
                    inputs, autoEstimate!, sourceBudget, spatial.PeriodU, spatial.PeriodV, decoded, units, inputs.Texture?.ContentIdentity);
            double? actualMaximumEdge = DisplaceQuality.TryGetMaximumSurfaceEdge(result.Mesh!, out double measuredEdge) ? measuredEdge : null;
            string? autoTargetLimitation = DescribeAutoRefinementBudgetLimitation(
                inputs.AutoTargetEdge ? requestedEdge : null, refinementTargetEdge, double.NaN, units);
            return DisplaceWholeReportFormatter.FinalizeSpatialReport(
                inputs, prepared, spatial, decoded, sourceBudget, manualPreBuildBudget,
                requestedEdge, refinementTargetEdge, refinement, coverageFallback, planningNote,
                sourceCoverage, basePointOffset, finalError, result, autoTargetLimitation, actualMaximumEdge);
        }
        finally { if (!ReferenceEquals(refinedMesh, prepared.Mesh)) refinedMesh.Dispose(); }
    }
    internal static TResult InvokeRefinementWithRequestedEdge<TResult>(
        DisplaceWholeComputeInputs inputs,
        Func<double?, TResult> refinement,
        double? requestedEdge = null)
    {
        ArgumentNullException.ThrowIfNull(inputs);
        ArgumentNullException.ThrowIfNull(refinement);
        return refinement(inputs.AutoTargetEdge ? requestedEdge : (requestedEdge ?? inputs.RequestedEdge));
    }
    internal static string? DescribeAutoTargetEdgeDecision(DisplaceWholeComputeInputs inputs, DisplaceTargetEdgeEstimate estimate, DisplaceQualityGuardResult guard, double periodU, double periodV, TextureField decoded, string modelUnits, string? contentIdentity) => DisplaceWholeReportFormatter.DescribeAutoTargetEdgeDecision(inputs, estimate, guard, periodU, periodV, decoded, modelUnits, contentIdentity);
    internal static string? DescribeAutoTargetEdgeLimitation(DisplaceQualityGuardResult guard, string modelUnits) => DisplaceWholeReportFormatter.DescribeAutoTargetEdgeLimitation(guard, modelUnits);
    internal static string? DescribeAutoRefinementBudgetLimitation(double? oneTexelEdge, double? refinementTargetEdge, double reverseSolvedEdge, string modelUnits) => DisplaceWholeReportFormatter.DescribeAutoRefinementBudgetLimitation(oneTexelEdge, refinementTargetEdge, reverseSolvedEdge, modelUnits);
    internal static string? DescribeManualTargetEdgeBudgetLimitation(double? requestedEdge, DisplaceQualityGuardResult? preBuildGuard, string modelUnits) => DisplaceWholeReportFormatter.DescribeManualTargetEdgeBudgetLimitation(requestedEdge, preBuildGuard, modelUnits);
    internal static void ReleasePreparedSource(PreparedGeometryItem prepared) { try { prepared.ReleaseSourceEvaluation(); } finally { prepared.Mesh.Dispose(); } }
    internal static string? DescribeSourceTargetCoverage(SourceTargetCoverage coverage) => DisplaceWholeReportFormatter.DescribeSourceTargetCoverage(coverage);
    internal static string? DescribeSourceTargetBasePointOffset(SourceTargetBasePointOffset? offset, double requestedHeight, string modelUnits) => DisplaceWholeReportFormatter.DescribeSourceTargetBasePointOffset(offset, requestedHeight, modelUnits);
    internal static GeometryItemResult AttachSourceRebuildLimitation(GeometryItemResult result, string? limitation, string? autoNativeSeedDecision = null) => DisplaceWholeReportFormatter.AttachSourceRebuildLimitation(result, limitation, autoNativeSeedDecision);
    internal static GeometryItemResult AttachReportEvidence(GeometryItemResult result, DisplaceAccuracyReport? certification, DisplaceFinalMeshErrorReport finalError) => DisplaceWholeReportFormatter.AttachReportEvidence(result, certification, finalError);
    internal static string? DescribeRequestedEdgeLimitation(double? requestedEdge, double? actualMaximumEdge, double documentTolerance, string modelUnits) => DisplaceWholeReportFormatter.DescribeRequestedEdgeLimitation(requestedEdge, actualMaximumEdge, documentTolerance, modelUnits);
    internal static GeometryItemResult? ApplySourceBudgetGuard(GeometryItemIdentity identity, DisplaceQualityGuardResult guard) => DisplaceWholeNativeSeedPlanner.ApplySourceBudgetGuard(identity, guard);
    internal static double? ReverseSolveAutoNativeSeedEdge(double surfaceArea, double oneTexelEdge, out double reverseSolvedEdge) => DisplaceWholeNativeSeedPlanner.ReverseSolveAutoNativeSeedEdge(surfaceArea, oneTexelEdge, out reverseSolvedEdge);
    internal static double? ScaleAutoNativeSeedHint(double projectedMotifPeriod) => DisplaceWholeNativeSeedPlanner.ScaleAutoNativeSeedHint(projectedMotifPeriod);
    internal static PreparedGeometryItem SelectAutoNativeSeedOrBaseline(PreparedGeometryItem baseline, GeometryPreparationOutcome densePreparation, out string? limitation) => DisplaceWholeNativeSeedPlanner.SelectAutoNativeSeedOrBaseline(baseline, densePreparation, out limitation);
    private static PreparedGeometryItem PrepareAutoNativeSeed(GeometryItemInput geometry, PreparedGeometryItem baseline, DisplaceWholeComputeInputs inputs, TextureField decoded, out string? sourceRebuildLimitation, out string? autoNativeSeedDecision, WholeComputeObservationBuilder? observation)
    {
        sourceRebuildLimitation = null; autoNativeSeedDecision = null;
        if (!inputs.AutoTargetEdge || inputs.SpatialMappingDefinition is not { } spatial) { DisplaceWholeNativeSeedPlanner.RecordSeedDisabled(observation); return baseline; }
        double? requestedSeedEdge = EstimateAutoNativeSeedEdge(baseline.Mesh, spatial, decoded, out string seedEstimate);
        if (requestedSeedEdge is not { } requested) { autoNativeSeedDecision = seedEstimate; DisplaceWholeNativeSeedPlanner.RecordSeedUnavailable(observation, seedEstimate); return baseline; }
        DisplaceQualityGuardResult seedBudget = DisplaceQuality.EvaluateGuard(baseline.Mesh, requested, auto: true, DisplaceQualityScope.Whole);
        if (seedBudget.State == DisplaceQualityGuardState.BaseTopologyBlocked || seedBudget.EffectiveEdge is not { } selectedSeedEdge || !double.IsFinite(selectedSeedEdge) || selectedSeedEdge <= 0.0)
        { autoNativeSeedDecision = seedEstimate + " W4 could not safely admit an initial native seed; the existing W4 displacement checks remain authoritative."; DisplaceWholeNativeSeedPlanner.RecordSeedBudgetRefused(observation); return baseline; }
        bool nativeSeedAttempted = false; PreparedGeometryItem selectedPrepared = baseline;
        if (baseline.SourceKind != GeometrySourceKind.Mesh && DisplaceQuality.TryGetMaximumSurfaceEdge(baseline.Mesh, out double autoBaselineEdge) && selectedSeedEdge < autoBaselineEdge && !NativeSeedFitsAdmissionBudget(baseline.Mesh, selectedSeedEdge, out string? autoSeedRefusal))
        { autoNativeSeedDecision = seedEstimate + " " + autoSeedRefusal; DisplaceWholeNativeSeedPlanner.RecordSeedAdmissionRefused(observation, autoSeedRefusal!); return baseline; }
        if (baseline.SourceKind != GeometrySourceKind.Mesh && DisplaceQuality.TryGetMaximumSurfaceEdge(baseline.Mesh, out double baselineMaximumEdge) && selectedSeedEdge < baselineMaximumEdge)
        { nativeSeedAttempted = true; GeometryPreparationOutcome densePreparation = GeometrySourcePreparer.Prepare(geometry, selectedSeedEdge); selectedPrepared = SelectAutoNativeSeedOrBaseline(baseline, densePreparation, out sourceRebuildLimitation); DisplaceWholeNativeSeedPlanner.RecordSeedAttempted(observation, baseline, densePreparation.Prepared, selectedPrepared, densePreparation, selectedSeedEdge, sourceRebuildLimitation); }
        else { DisplaceWholeNativeSeedPlanner.RecordSeedSkipped(observation, baseline.SourceKind); }
        string units = selectedPrepared.DocumentSettings.ModelUnits.ToString();
        string achievedText = DisplaceQuality.TryGetMaximumSurfaceEdge(selectedPrepared.Mesh, out double achievedSeedEdge) ? achievedSeedEdge.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + " " + units : "unavailable";
        string outcome = sourceRebuildLimitation is not null ? "native seed preparation was unavailable; the legal baseline was retained" : nativeSeedAttempted ? "native seed preparation completed" : "the existing legal source was retained because it was already no coarser than the hint or was a Mesh";
        autoNativeSeedDecision = seedEstimate + " W4 selected native hint " + selectedSeedEdge.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + " " + units + "; " + outcome + "; achieved initial source maximum edge " + achievedText + ".";
        return selectedPrepared;
    }
    internal static double? EstimateAutoNativeSeedEdge(Mesh sourceMesh, AutoSpatialMappingDefinition spatial, TextureField decoded, out string measurement)
    {
        ArgumentNullException.ThrowIfNull(sourceMesh); ArgumentNullException.ThrowIfNull(spatial); ArgumentNullException.ThrowIfNull(decoded);
        int? motifTexelsU = decoded.ShortestExactRepeatPeriodU; int? motifTexelsV = decoded.ShortestExactRepeatPeriodV;
        if (motifTexelsU is not { } periodU || motifTexelsV is not { } periodV)
        {
            int partialU = motifTexelsU is { } ku && ku > 0 ? decoded.Width / ku : decoded.Width;
            int partialV = motifTexelsV is { } kv && kv > 0 ? decoded.Height / kv : decoded.Height;
            DisplaceTargetEdgeEstimate texelEstimate;
            try { texelEstimate = DisplaceQuality.EstimateTargetEdgeSpatial(sourceMesh, spatial, partialU, partialV); }
            catch (Exception ex) when (ex is DllNotFoundException or EntryPointNotFoundException)
            { measurement = "Auto native seed UNMET: the exact repeat period is not fully known (U=" + (motifTexelsU?.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "unknown") + ", V=" + (motifTexelsV?.ToString(System.Globalization.CultureInfo.InvariantCulture) ?? "unknown") + " texels) and Rhino geometry measurement is unavailable in this environment."; return null; }
            return DisplaceWholeNativeSeedPlanner.FinalizeNonPeriodicSeed(sourceMesh, texelEstimate, motifTexelsU, motifTexelsV, out measurement);
        }
        if (decoded.Width % periodU != 0 || decoded.Height % periodV != 0 || !double.IsFinite(spatial.PeriodU) || spatial.PeriodU <= 0.0 || !double.IsFinite(spatial.PeriodV) || spatial.PeriodV <= 0.0)
        { measurement = "Auto native seed UNMET: the decoded repeat periods or physical mapping periods are inconsistent; no dense native request was invented."; return null; }
        DisplaceTargetEdgeEstimate motifEstimate = DisplaceQuality.EstimateTargetEdgeSpatial(sourceMesh, spatial, decoded.Width / periodU, decoded.Height / periodV);
        if (motifEstimate.RequestedEdge is not { } motifEdge || !double.IsFinite(motifEdge) || motifEdge <= 0.0) { measurement = "Auto native seed UNMET: W3 could not measure a finite projected physical motif period (" + motifEstimate.Failure + "); the exact image repeat was known, but no native hint was selected."; return null; }
        if (ScaleAutoNativeSeedHint(motifEdge) is not { } requestedEdge) { measurement = "Auto native seed UNMET: the W3 motif period did not yield a finite positive native hint."; return null; }
        measurement = DisplaceWholeNativeSeedPlanner.FormatPeriodicSeedMeasurement(requestedEdge, periodU, periodV, spatial.PeriodU * periodU / decoded.Width, spatial.PeriodV * periodV / decoded.Height, motifEdge);
        return requestedEdge;
    }
}
