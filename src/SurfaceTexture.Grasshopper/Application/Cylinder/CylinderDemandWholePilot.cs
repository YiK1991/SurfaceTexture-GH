using System;
using System.Diagnostics;
using System.Globalization;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Wave 3 C1.2-C1.4 cylinder production integration: routes qualified open and closed commensurate
/// untrimmed or trimmed/holed single-face cylindrical <c>Surface</c> or <c>Brep</c> solves through
/// <see cref="CylinderMappingFrame"/> isometric construction, <see cref="ConformalPolygonClip2D"/>,
/// and <see cref="CylinderDemandMesh"/>, applying displacement in a single pass without Triplanar fallback.
/// </summary>
internal static class CylinderDemandWholePilot
{
    internal const double TwoPi = 2.0 * Math.PI;

    internal sealed class CylinderSourceDomain
    {
        internal CylinderSourceDomain(
            GeometrySourceSide actualSide,
            CylinderMappingFrame frame,
            bool inwardNormal,
            double thetaMin,
            double thetaMax,
            double axialMinMm,
            double axialMaxMm,
            Interval domainU,
            Interval domainV,
            bool axis0IsAngular,
            bool isLinearUv,
            double thetaAtAng0,
            double thetaAtAng1,
            double axialAtAx0,
            double axialAtAx1,
            bool isTrimmed = false,
            bool surfaceIsClosedCircumference = false,
            (double S, double Z)[]? trimOuterLoopSz = null,
            (double S, double Z)[][]? trimHoleLoopsSz = null)
        {
            ActualSide = actualSide;
            Frame = frame;
            InwardNormal = inwardNormal;
            ThetaMin = thetaMin;
            ThetaMax = thetaMax;
            AxialMinMm = axialMinMm;
            AxialMaxMm = axialMaxMm;
            DomainU = domainU;
            DomainV = domainV;
            Axis0IsAngular = axis0IsAngular;
            IsLinearUv = isLinearUv;
            ThetaAtAng0 = thetaAtAng0;
            ThetaAtAng1 = thetaAtAng1;
            AxialAtAx0 = axialAtAx0;
            AxialAtAx1 = axialAtAx1;
            IsTrimmed = isTrimmed;
            SurfaceIsClosedCircumference = surfaceIsClosedCircumference;
            TrimOuterLoopSz = trimOuterLoopSz;
            TrimHoleLoopsSz = trimHoleLoopsSz;
        }

        internal GeometrySourceSide ActualSide { get; }
        internal CylinderMappingFrame Frame { get; }
        internal bool InwardNormal { get; }
        internal double ThetaMin { get; }
        internal double ThetaMax { get; }
        internal double AxialMinMm { get; }
        internal double AxialMaxMm { get; }
        internal Interval DomainU { get; }
        internal Interval DomainV { get; }
        internal bool Axis0IsAngular { get; }
        internal bool IsLinearUv { get; }
        internal double ThetaAtAng0 { get; }
        internal double ThetaAtAng1 { get; }
        internal double AxialAtAx0 { get; }
        internal double AxialAtAx1 { get; }
        internal bool IsTrimmed { get; }
        internal bool SurfaceIsClosedCircumference { get; }
        internal (double S, double Z)[]? TrimOuterLoopSz { get; }
        internal (double S, double Z)[][]? TrimHoleLoopsSz { get; }
    }

    internal static bool TryExecute(
        DisplaceWholeComputeInputs inputs,
        PreparedGeometryItem prepared,
        AutoSpatialMappingDefinition spatial,
        TextureField decoded,
        SpatialProjectionField field,
        WholeComputeObservationBuilder? observation,
        out GeometryItemResult? pilotResult,
        int? maxOutputTriangles = null)
    {
        pilotResult = null;
        if (inputs is null || inputs.Geometry is not { } geometryInput ||
            prepared is null || spatial is null || decoded is null || field is null ||
            (!inputs.AutoTargetEdge &&
             (inputs.RequestedEdge is not { } reqEdge || !double.IsFinite(reqEdge) || !(reqEdge > 0.0))) ||
            prepared.SourceKind == GeometrySourceKind.Mesh ||
            prepared.SourceEvaluationMap is not { HasEvaluator: true } sourceMap ||
            decoded.Width <= 0 || decoded.Height <= 0 ||
            !double.IsFinite(spatial.PeriodU) || !(spatial.PeriodU > 0.0) ||
            !double.IsFinite(spatial.PeriodV) || !(spatial.PeriodV > 0.0) ||
            !double.IsFinite(spatial.RotationRadians) ||
            !double.IsFinite(spatial.OffsetU) || !double.IsFinite(spatial.OffsetV) ||
            !double.IsFinite(inputs.Height) ||
            !double.IsFinite(prepared.DocumentSettings.AbsoluteTolerance) ||
            !(prepared.DocumentSettings.AbsoluteTolerance > 0.0) ||
            !EngineeringAllowanceUnits.TryConvertToModelUnits(
                prepared.DocumentSettings.ModelUnits, inputs.ResolvedEngineeringAllowanceMm, out double allowanceModelUnits))
        {
            return false;
        }

        if (prepared.Expectation == GeometryExpectation.Closed)
        {
            if (prepared.SourceKind != GeometrySourceKind.Brep || geometryInput is null) return false;
            Brep? brep = geometryInput.TryDuplicateBrep();
            if (brep is null) return false;
            return CappedCylinderDemandExecutor.TryExecuteCommensurateCappedCylinder(
                inputs, prepared, brep, sourceMap, spatial, decoded, field,
                allowanceModelUnits, observation, out pilotResult, maxOutputTriangles);
        }

        if (prepared.Expectation != GeometryExpectation.Open)
        {
            return false;
        }

        double? manualRequestedEdge = inputs.AutoTargetEdge ? null : inputs.RequestedEdge;

        Brep? ownedBrep = null;
        Surface? ownedSurface = null;
        try
        {
            if (!TryExtractSourceSurface(geometryInput, prepared, sourceMap,
                    out ownedBrep, out ownedSurface, out BrepFace? sourceFace, out GeometrySourceSide actualSide) ||
                ownedSurface is null ||
                !CylinderSurfaceQualifier.TryQualifyAndBuildDomain(
                    ownedSurface, actualSide, spatial.Placement, prepared,
                    sourceFace, out CylinderSourceDomain? domain) ||
                domain is null)
            {
                return false;
            }

            var spatialScopeTimer = Stopwatch.StartNew();
            var constructionTimer = Stopwatch.StartNew();

            string modeName = manualRequestedEdge.HasValue ? "Manual Target Edge" : "Auto";
            observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
                attempted: false,
                attemptedReason: $"No native rebuild was attempted because the qualified cylindrical {modeName} solve routed directly through CylinderDemandMesh isometric construction.",
                generated: false,
                generatedReason: $"No native candidate was generated because the qualified cylindrical {modeName} solve bypassed PrepareAutoNativeSeed.",
                adopted: false,
                adoptedReason: $"No Auto native candidate was adopted because the qualified cylindrical {modeName} solve constructed its working Mesh directly from CylinderDemandMesh.",
                fellBack: false,
                fellBackReason: $"No fallback occurred because the qualified cylindrical {modeName} solve bypassed NativeSeed cleanly."));
            observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
                $"Native seeding was bypassed cleanly by the qualified cylindrical {modeName} solve.");

            bool isExplicitAllowance = inputs.EngineeringAllowanceMm.HasValue;
            DemandConstructionOptions demandOptions = isExplicitAllowance
                ? DemandConstructionOptions.Default with { RelativeFeatureAllowanceFraction = null }
                : DemandConstructionOptions.Default;
            CylinderDemandOptions? constructOptions = (isExplicitAllowance || manualRequestedEdge.HasValue || domain.IsTrimmed)
                ? CylinderDemandOptions.Default with
                {
                    DemandOptions = demandOptions,
                    ManualMaxEdgeModelUnits = manualRequestedEdge,
                    TrimOuterLoopSz = domain.TrimOuterLoopSz,
                    TrimHoleLoopsSz = domain.TrimHoleLoopsSz
                }
                : null;
            CylinderDemandMeshResult demandResult;
            try
            {
                demandResult = CylinderDemandMesh.Construct(
                    domain.Frame,
                    field.ProcessedTexture,
                    inputs.Neutral,
                    inputs.Height,
                    allowanceModelUnits,
                    axialStartMm: domain.AxialMinMm,
                    axialEndMm: domain.AxialMaxMm,
                    thetaStart: domain.ThetaMin,
                    thetaEnd: domain.ThetaMax,
                    inwardNormal: domain.InwardNormal,
                    options: constructOptions);
            }
            catch (ArgumentOutOfRangeException ex)
            {
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.DisplacementFailed,
                    failureDetail: ex.Message);
                return true;
            }

            Mesh? refinedMesh = null;
            if (!CylinderOpenMeshBuilder.TryMapDemandVerticesToNativeUv(
                    ownedSurface, domain, demandResult.Vertices, out Point2d[]? uvArray) ||
                uvArray is null ||
                !CylinderOpenMeshBuilder.TryBuildUndisplacedCylinderMesh(
                    domain, prepared.DocumentSettings.AbsoluteTolerance, demandResult.Vertices, demandResult.Triangles, out refinedMesh) ||
                refinedMesh is null)
            {
                refinedMesh?.Dispose();
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.InvalidWorkingMesh,
                    failureDetail: "Open cylindrical G2 demand construction produced no valid manifold Mesh or native UV mapping.");
                return true;
            }

            constructionTimer.Stop();

            try
            {
                int faceCount = refinedMesh.Faces.Count;
                int vertexCount = refinedMesh.Vertices.Count;
                var sourceFaces = new int[faceCount];
                var sourceSides = new GeometrySourceSide[faceCount];
                Array.Fill(sourceSides, domain.ActualSide);
                var sourcePlaced = new bool[vertexCount];
                Array.Fill(sourcePlaced, true);

                var birth = new W5RefinementBirth(
                    prepared.Mesh.Faces.Count,
                    Array.Empty<int>(),
                    sourceFaces,
                    uvArray,
                    Array.Empty<int>(),
                    Array.Empty<double>(),
                    passes: 1,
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
                SessionSourceTargets? targets = SessionSourceTargets.Build(
                    currentPrepared,
                    sourceCoverage,
                    originalSource: prepared,
                    birth: birth,
                    basePointOffset: basePointOffset);

                if (!CylinderOpenMeshBuilder.TryApplySinglePassCylinderDisplacement(
                        refinedMesh, demandResult.Vertices, targets, sourceCoverage,
                        out Mesh? displaced, out string? displacementFailure) ||
                    displaced is null)
                {
                    displaced?.Dispose();
                    observation?.MarkUnmeasured(WholeComputeStage.M1,
                        "Open cylinder single-pass displacement did not compute a valid Mesh: " +
                        (displacementFailure ?? "unknown failure") + ".");
                    pilotResult = GeometryItemResult.Failed(
                        prepared.Identity,
                        GeometryPreparationFailure.DisplacementFailed,
                        failureDetail: displacementFailure);
                    return true;
                }

                // WholeDisplacement.ValidateAndTransfer takes ownership of `displaced` and disposes it on failure.
                GeometryItemResult result = WholeDisplacement.ValidateAndTransfer(currentPrepared, displaced);
                if (result.State == GeometryResultState.Failure || result.Mesh is null)
                {
                    observation?.MarkUnmeasured(WholeComputeStage.M1,
                        "Whole displacement did not COMPUTE a final Mesh: " + result.Failure + ".");
                    pilotResult = result;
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

                string modelUnits = prepared.DocumentSettings.ModelUnits.ToString();
                DisplaceFinalMeshErrorReport finalError = CylinderErrorReporter.DescribeCylinderFinalMeshError(
                    domain,
                    result.Mesh,
                    demandResult,
                    decoded,
                    field,
                    inputs.Neutral,
                    inputs.Height,
                    prepared.DocumentSettings.AbsoluteTolerance,
                    inputs.Texture?.ContentIdentity,
                    modelUnits);
                spatialScopeTimer.Stop();

                bool isConstantField = CylinderErrorReporter.IsConstantTextureField(field.ProcessedTexture, inputs.Height);
                DisplaceAccuracyReport accuracyReport = CylinderErrorReporter.CreateCylinderAccuracyReport(
                    demandResult,
                    result.Mesh,
                    allowanceModelUnits,
                    isConstantField,
                    finalError.AbsoluteDeviation?.Maximum,
                    modelUnits,
                    sourceCoverage);

                double? actualMaxEdge = DisplaceQuality.TryGetMaximumSurfaceEdge(result.Mesh, out double measuredEdge)
                    ? measuredEdge
                    : null;
                finalError.RefinementElapsedMilliseconds = constructionTimer.Elapsed.TotalMilliseconds;
                finalError.RefinementPassCount = 1;
                finalError.SpatialSolveElapsedMilliseconds = spatialScopeTimer.Elapsed.TotalMilliseconds;
                finalError.AutoTargetEdgeDecision = CylinderErrorReporter.DescribeCylinderDemandDecision(
                    demandResult,
                    domain,
                    allowanceModelUnits,
                    vertexCount,
                    faceCount,
                    modelUnits,
                    inputs.Texture?.ContentIdentity,
                    sourceCoverage,
                    basePointOffset,
                    inputs.Height,
                    isExplicitAllowance,
                    manualRequestedEdge,
                    actualMaxEdge);

                if (demandResult.Fidelity.TextureDemandMetrics.UncertifiedRegionCount > 0)
                {
                    DemandMeshMetrics m = demandResult.Fidelity.TextureDemandMetrics;
                    string topologyLabel = $"{(domain.Frame.IsClosedCircumference ? "Closed" : "Open")} {(domain.IsTrimmed ? "trimmed " : string.Empty)}cylinder";
                    finalError.RefinementLimitation = FormattableString.Invariant(
                        $"{topologyLabel} 2D G2 demand left {m.UncertifiedRegionCount} uncertified region(s) (max unresolved demand {m.MaxUnresolvedDemandMm:R} {modelUnits}). The current-resolution Mesh remains the published Result.");
                }

                if (manualRequestedEdge is double manualReq)
                {
                    double absTol = prepared.DocumentSettings.AbsoluteTolerance;
                    bool exceeded = actualMaxEdge is not double actual ||
                                    !double.IsFinite(actual) ||
                                    actual - manualReq > absTol;
                    if (demandResult.Fidelity.ManualEdgeBudgetLimited && exceeded)
                    {
                        string actualText = actualMaxEdge is double a && double.IsFinite(a)
                            ? a.ToString("R", CultureInfo.InvariantCulture) + " " + modelUnits
                            : "unavailable";
                        string budgetNote = FormattableString.Invariant(
                            $"Cylinder Manual Target Edge reached triangle limit before all overlong edges resolved (requested {manualReq:R} {modelUnits}; achieved final max edge {actualText}; splits={demandResult.Fidelity.ManualEdgeSplitCount}). The safe current Mesh remains published.");
                        finalError.RefinementLimitation = string.IsNullOrWhiteSpace(finalError.RefinementLimitation)
                            ? budgetNote
                            : finalError.RefinementLimitation + " " + budgetNote;
                    }

                    if (DisplaceWholeCompute.DescribeRequestedEdgeLimitation(
                            manualReq, actualMaxEdge, absTol, modelUnits) is { } reqLimitation)
                    {
                        finalError.RefinementLimitation = string.IsNullOrWhiteSpace(finalError.RefinementLimitation)
                            ? reqLimitation
                            : finalError.RefinementLimitation + " " + reqLimitation;
                    }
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
        finally
        {
            ownedSurface?.Dispose();
            ownedBrep?.Dispose();
        }
    }

    private static bool TryExtractSourceSurface(
        GeometryItemInput geometryInput,
        PreparedGeometryItem prepared,
        BrepSourceEvaluationMap sourceMap,
        out Brep? ownedBrep,
        out Surface? ownedSurface,
        out BrepFace? sourceFace,
        out GeometrySourceSide actualSide)
    {
        ownedBrep = null;
        ownedSurface = null;
        sourceFace = null;
        actualSide = GeometrySourceSide.Surface;

        if (geometryInput is null)
        {
            return false;
        }

        switch (geometryInput.TryDuplicateBrepOrSurface(out Brep? dupBrep, out Surface? dupSurface))
        {
            case DuplicatedGeometryPayloadKind.SurfaceBrep:
            {
                Brep surfaceBrep = dupBrep!;
                if (prepared.SourceKind != GeometrySourceKind.Surface ||
                    surfaceBrep.Faces.Count != 1)
                {
                    surfaceBrep.Dispose();
                    return false;
                }

                ownedBrep = surfaceBrep;
                BrepFace sFace = surfaceBrep.Faces[0];
                if (sFace.IsClosed(0) && sFace.IsClosed(1))
                {
                    return false;
                }

                sourceFace = sFace;
                ownedSurface = sFace.UnderlyingSurface();
                actualSide = GeometrySourceSide.Surface;
                return ownedSurface is not null && SidecarMatchesSingleFace(sourceMap, actualSide);
            }
            case DuplicatedGeometryPayloadKind.Brep:
            {
                Brep brep = dupBrep!;
                ownedBrep = brep;
                if (prepared.SourceKind != GeometrySourceKind.Brep ||
                    !brep.IsValid ||
                    brep.IsSolid ||
                    brep.Faces.Count != 1)
                {
                    return false;
                }

                BrepFace face = brep.Faces[0];
                if (face.IsClosed(0) && face.IsClosed(1))
                {
                    return false;
                }

                actualSide = face.OrientationIsReversed ? GeometrySourceSide.Back : GeometrySourceSide.Front;
                if (actualSide is not (GeometrySourceSide.Front or GeometrySourceSide.Back) ||
                    !SidecarMatchesSingleFace(sourceMap, actualSide))
                {
                    return false;
                }

                sourceFace = face;
                ownedSurface = face.UnderlyingSurface();
                return ownedSurface is not null;
            }
            case DuplicatedGeometryPayloadKind.Surface:
            {
                Surface surface = dupSurface!;
                ownedSurface = surface;
                if (prepared.SourceKind != GeometrySourceKind.Surface ||
                    !surface.IsValid ||
                    (surface.IsClosed(0) && surface.IsClosed(1)))
                {
                    return false;
                }

                actualSide = GeometrySourceSide.Surface;
                return SidecarMatchesSingleFace(sourceMap, actualSide);
            }
            default:
                return false;
        }
    }

    private static bool SidecarMatchesSingleFace(BrepSourceEvaluationMap sourceMap, GeometrySourceSide expectedSide)
    {
        int faceCount = sourceMap.SourceFaceIndexByMeshFace.Count;
        if (faceCount == 0 || sourceMap.SourceSideByMeshFace.Count != faceCount)
        {
            return false;
        }

        for (int i = 0; i < faceCount; i++)
        {
            if (sourceMap.SourceFaceIndexByMeshFace[i] != 0 || sourceMap.SourceSideByMeshFace[i] != expectedSide)
            {
                return false;
            }
        }

        return true;
    }


    internal static bool TryQualifyAndBuildDomain(
        Surface surface, GeometrySourceSide actualSide, in SpatialProjectionPlacement placement,
        PreparedGeometryItem prepared, out CylinderSourceDomain? domain) =>
        CylinderSurfaceQualifier.TryQualifyAndBuildDomain(surface, actualSide, placement, prepared, out domain);

    internal static bool TryQualifyAndBuildDomain(
        Surface surface, GeometrySourceSide actualSide, in SpatialProjectionPlacement placement,
        PreparedGeometryItem prepared, BrepFace? sourceFace, out CylinderSourceDomain? domain,
        int sourceFaceIndex = 0, bool allowNonCommensurate = false) =>
        CylinderSurfaceQualifier.TryQualifyAndBuildDomain(surface, actualSide, placement, prepared, sourceFace, out domain, sourceFaceIndex, allowNonCommensurate);

    internal static DisplaceAccuracyReport CreateCylinderAccuracyReport(
        CylinderDemandMeshResult demandResult, Mesh mesh, double allowanceModelUnits,
        bool isConstantField, double? observedMax3DError, string modelUnits, SourceTargetCoverage sourceCoverage) =>
        CylinderErrorReporter.CreateCylinderAccuracyReport(demandResult, mesh, allowanceModelUnits, isConstantField, observedMax3DError, modelUnits, sourceCoverage);

    internal static string DescribeCylinderDemandDecision(
        CylinderDemandMeshResult demandResult, CylinderSourceDomain domain, double allowanceModelUnits,
        int vertexCount, int faceCount, string modelUnits, string? contentIdentity,
        SourceTargetCoverage sourceCoverage, SourceTargetBasePointOffset basePointOffset,
        double requestedHeight, bool isExplicitAllowance = false, double? manualRequestedEdge = null, double? actualMaxEdge = null) =>
        CylinderErrorReporter.DescribeCylinderDemandDecision(
            demandResult, domain, allowanceModelUnits, vertexCount, faceCount, modelUnits,
            contentIdentity, sourceCoverage, basePointOffset, requestedHeight, isExplicitAllowance, manualRequestedEdge, actualMaxEdge);
}
