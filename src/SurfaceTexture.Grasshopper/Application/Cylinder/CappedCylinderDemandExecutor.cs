using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Orchestrates commensurate closed capped-cylinder demand solving, rim reconciliation, mitering and reporting.</summary>
internal static class CappedCylinderDemandExecutor
{
    internal static bool TryExecuteCommensurateCappedCylinder(
        DisplaceWholeComputeInputs inputs,
        PreparedGeometryItem prepared,
        Brep brep,
        BrepSourceEvaluationMap sourceMap,
        AutoSpatialMappingDefinition spatial,
        TextureField decoded,
        SpatialProjectionField field,
        double allowanceModelUnits,
        WholeComputeObservationBuilder? observation,
        out GeometryItemResult? pilotResult,
        int? maxOutputTrianglesOverride = null)
    {
        pilotResult = null;

        try
        {
            if (!CappedCylinderQualifier.TryQualifyCappedCylinderBrep(
                    brep, prepared, sourceMap, spatial.Placement, out CappedCylinderQualifier.CappedCylinderQualification qual))
            {
                return false;
            }

            var spatialScopeTimer = Stopwatch.StartNew();
            var constructionTimer = Stopwatch.StartNew();

            bool isExplicitAllowance = inputs.EngineeringAllowanceMm.HasValue;
            double? manualRequestedEdge = inputs.AutoTargetEdge ? null : inputs.RequestedEdge;
            string modeName = manualRequestedEdge.HasValue ? "Manual Target Edge" : "Auto";

            observation?.RecordAutoNativeSeedOutcome(new WholeComputeAutoNativeSeedOutcome(
                attempted: false,
                attemptedReason: $"No native rebuild was attempted because the qualified capped cylinder {modeName} solve routed through CylinderDemandMesh + Planar cap assembly.",
                generated: false,
                generatedReason: $"No native candidate was generated because the qualified capped cylinder {modeName} solve bypassed PrepareAutoNativeSeed.",
                adopted: false,
                adoptedReason: $"No Auto native candidate was adopted because the qualified capped cylinder {modeName} solve constructed its working Mesh directly via demand-first assembly.",
                fellBack: false,
                fellBackReason: $"No fallback occurred because the qualified capped cylinder {modeName} solve bypassed NativeSeed cleanly."));
            observation?.MarkUnmeasured(WholeComputeStage.NativeSeed,
                $"Native seeding was bypassed cleanly by the qualified capped cylinder {modeName} solve.");

            DemandConstructionOptions demandOptions = isExplicitAllowance
                ? DemandConstructionOptions.Default with { RelativeFeatureAllowanceFraction = null }
                : DemandConstructionOptions.Default;
            if (maxOutputTrianglesOverride is int explicitMaxTris)
            {
                demandOptions = demandOptions with { MaxOutputTriangles = explicitMaxTris };
            }

            int cappedCylinderTotalTriangleBudget = maxOutputTrianglesOverride is int explicitTotalCap
                ? explicitTotalCap
                : Math.Min(4_000_000, demandOptions.MaxOutputTriangles * 3);
            int perRimStationBudget = Math.Max(
                CylinderRimArcBuilder.MinUniformRimStations,
                Math.Min(CylinderRimArcBuilder.MaxConstructibleRimStations, demandOptions.MaxOutputTriangles / 2));
            var cylOptions = CylinderDemandOptions.Default with { DemandOptions = demandOptions };

            DemandFieldIndex? sharedIndex = null;
            if (inputs.Height != 0.0)
            {
                field.ProcessedTexture.SampleRepeatRange(0.0, 1.0, 0.0, 1.0, out double gMin, out double gMax);
                if (gMax > gMin)
                {
                    sharedIndex = new DemandFieldIndex(field.ProcessedTexture);
                }
            }

            var motifCache = new CanonicalPeriodicMotifCache();

            CylinderDemandWholePilot.CylinderSourceDomain cylDomain = qual.CylinderDomain;
            double radius = cylDomain.Frame.Radius;
            double zMin = Math.Min(cylDomain.AxialMinMm, cylDomain.AxialMaxMm);
            double zMax = Math.Max(cylDomain.AxialMinMm, cylDomain.AxialMaxMm);
            double axialSpan = zMax - zMin;
            double absTol = prepared.DocumentSettings.AbsoluteTolerance;
            double minCapTexPitchMm = Math.Min(
                Math.Min(
                    field.ProcessedTexture.Width > 0 ? Math.Abs(cylDomain.Frame.SizeU) / field.ProcessedTexture.Width : double.PositiveInfinity,
                    field.ProcessedTexture.Height > 0 ? Math.Abs(cylDomain.Frame.SizeV) / field.ProcessedTexture.Height : double.PositiveInfinity),
                Math.Min(
                    field.ProcessedTexture.Width > 0 ? Math.Abs(spatial.Placement.PeriodU) / field.ProcessedTexture.Width : double.PositiveInfinity,
                    field.ProcessedTexture.Height > 0 ? Math.Abs(spatial.Placement.PeriodV) / field.ProcessedTexture.Height : double.PositiveInfinity));
            double worldCoordScale = Math.Max(
                Math.Max(Math.Abs(cylDomain.Frame.CenterX) + radius, Math.Abs(cylDomain.Frame.CenterY) + radius),
                Math.Max(
                    Math.Abs(cylDomain.Frame.CenterZ + cylDomain.Frame.AxialOriginZ + zMin) + radius,
                    Math.Abs(cylDomain.Frame.CenterZ + cylDomain.Frame.AxialOriginZ + zMax) + radius));
            float worldScaleF = (float)Math.Max(1.0, worldCoordScale);
            double worldUlp32 = (double)MathF.BitIncrement(worldScaleF) - worldScaleF;
            double rimMergeTolS = Math.Max(1e-9, Math.Min(Math.Max(1e-9, 0.05 * minCapTexPitchMm), 8.0 * worldUlp32));

            Vector3d axisVec = new Vector3d(cylDomain.Frame.AxisX, cylDomain.Frame.AxisY, cylDomain.Frame.AxisZ);
            double botOutSign = Vector3d.Multiply(qual.BottomCapDomain.UnitNormal, axisVec) < 0.0 ? 1.0 : -1.0;
            double topOutSign = Vector3d.Multiply(qual.TopCapDomain.UnitNormal, axisVec) > 0.0 ? 1.0 : -1.0;

            bool TrySampleCapDispAtRim(double theta, double axialMm, Vector3d capNormal, out double disp)
            {
                disp = 0.0;
                if (inputs.Height == 0.0)
                {
                    return true;
                }

                Point3d p = CappedCylinderQualifier.EvaluateCircleWorldPoint(cylDomain.Frame, theta, axialMm);
                if (!spatial.TryProject(p.X, p.Y, p.Z, capNormal.X, capNormal.Y, capNormal.Z,
                        out SpatialProjectionCoordinates coords) ||
                    !field.TryDisplacement(coords, inputs.Neutral, inputs.Height, out disp))
                {
                    return false;
                }

                return double.IsFinite(disp);
            }

            bool TrySampleLatDispAtRim(double s, double axialMm, out double disp)
            {
                disp = 0.0;
                if (inputs.Height == 0.0)
                {
                    return true;
                }

                if (!CylinderDemandMesh.TryLiftUnwrappedVertex(
                        cylDomain.Frame,
                        field.ProcessedTexture,
                        inputs.Neutral,
                        inputs.Height,
                        cylDomain.InwardNormal,
                        cylDomain.ThetaMin,
                        cylDomain.ThetaMax,
                        isFullClosed: true,
                        radius * cylDomain.ThetaMin,
                        radius * cylDomain.ThetaMax,
                        s,
                        axialMm,
                        out CylinderDemandVertex v))
                {
                    return false;
                }

                disp = v.Displacement;
                return double.IsFinite(disp);
            }

            var st = new CappedCylinderStageState
            {
                Inputs = inputs, Prepared = prepared, Spatial = spatial, Field = field, Observation = observation,
                Qual = qual, CylDomain = cylDomain, DemandOptions = demandOptions, CylOptions = cylOptions,
                SharedIndex = sharedIndex, MotifCache = motifCache, AllowanceModelUnits = allowanceModelUnits,
                Radius = radius, ZMin = zMin, ZMax = zMax, AxialSpan = axialSpan, AbsTol = absTol,
                MinCapTexPitchMm = minCapTexPitchMm, RimMergeTolS = rimMergeTolS, BotOutSign = botOutSign, TopOutSign = topOutSign,
                CappedCylinderTotalTriangleBudget = cappedCylinderTotalTriangleBudget, PerRimStationBudget = perRimStationBudget,
                SampleCap = (th, z, n) => { bool ok = TrySampleCapDispAtRim(th, z, n, out double d); return (ok, d); },
                SampleLat = (s, z) => { bool ok = TrySampleLatDispAtRim(s, z, out double d); return (ok, d); },
            };
            if (CappedCylinderDomainAndCapBuilder.TryBuild(st, out pilotResult)) return true;
            if (CappedCylinderRimRetreatReconciler.TryReconcile(st, out pilotResult)) return true;
            var unwrapped = st.Unwrapped; var latCoords = st.LatCoords; var latTris = st.LatTris;
            var bottomUnionS = st.BottomUnionS; var topUnionS = st.TopUnionS;
            var bottomCap = st.BottomCap; var topCap = st.TopCap;
            if (!CappedCylinderPatchAssembler.TryBuildCappedCylinderPatches(
                    brep,
                    qual,
                    unwrapped,
                    latCoords,
                    latTris,
                    bottomUnionS,
                    topUnionS,
                    bottomCap,
                    topCap,
                    spatial,
                    field,
                    inputs.Neutral,
                    inputs.Height,
                    rimMergeTolS,
                    absTol,
                    out SharedCreasePatchInput[] patchInputs,
                    out CylinderUnrolledCoordinates[] latVertCoords,
                    out double patchSeamJumpMaxMm,
                    out string? buildPatchFailure))
            {
                string detail = buildPatchFailure ?? "Capped cylinder patch evaluation failed.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.DisplacementFailed,
                    failureDetail: detail);
                return true;
            }

            if (!SharedCreaseAssembler.TryAssemblePatchesWithMiter(
                    patchInputs,
                    Math.Abs(inputs.Height),
                    out Mesh? assembledMesh,
                    out int[] facePatchIds,
                    out (int A, int B, int C)[] faceLocalTris,
                    out bool[] faceIsCrease,
                    out string? assemblyFailure) ||
                assembledMesh is null)
            {
                assembledMesh?.Dispose();
                string detail = assemblyFailure ?? "Capped cylinder shared crease miter assembly failed.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.InvalidWorkingMesh,
                    failureDetail: detail);
                return true;
            }

            if (!WholeItemTriangleBudget.ValidateFinalMeshFaceCount(
                    assembledMesh, cappedCylinderTotalTriangleBudget, out string? preManualBudgetErr))
            {
                assembledMesh.Dispose();
                string detail = preManualBudgetErr ?? "Assembled capped cylinder exceeded hard whole-item triangle budget.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                pilotResult = GeometryItemResult.Failed(
                    prepared.Identity,
                    GeometryPreparationFailure.InvalidWorkingMesh,
                    failureDetail: detail);
                return true;
            }

            var latVertCoordsList = new List<CylinderUnrolledCoordinates>(latVertCoords);
            SharedCreaseEdgeRefinementStats manualStats = default;
            if (manualRequestedEdge is double manualReqEdge)
            {
                // Only a cap that actually grew an ear carries the extra UV, so an ear-less cap must not be fed
                // miter points for an ordinary boundary edge.
                // A cap carries an ear only when its patch has more triangles than the base 2D triangulation.
                Dictionary<int, Point3d>? botEarMiterPts = CappedCylinderSeamAndRimHelpers.EarMiterPoints(
                    patchInputs, assembledMesh, facePatchIds, faceLocalTris, 1,
                    qual.BottomCapDomain, qual.BottomCapMapping, bottomCap.Tris2D.Count);
                Dictionary<int, Point3d>? topEarMiterPts = CappedCylinderSeamAndRimHelpers.EarMiterPoints(
                    patchInputs, assembledMesh, facePatchIds, faceLocalTris, 2,
                    qual.TopCapDomain, qual.TopCapMapping, topCap.Tris2D.Count);
                var midpointEvaluator = new CappedCylinderEdgeMidpointEvaluator(
                    cylDomain.Frame,
                    qual,
                    unwrapped,
                    latCoords,
                    new List<double>(patchInputs[0].Displacements),
                    latVertCoordsList,
                    bottomCap.SurfaceUvs,
                    topCap.SurfaceUvs,
                    spatial,
                    field,
                    inputs.Neutral,
                    inputs.Height,
                    botEarMiterPts,
                    topEarMiterPts);

                if (!SharedCreaseManualEdgeRefiner.TryRefineToMaxEdge(
                        assembledMesh,
                        ref facePatchIds,
                        ref faceLocalTris,
                        ref faceIsCrease,
                        midpointEvaluator,
                        manualReqEdge,
                        Math.Abs(inputs.Height),
                        cappedCylinderTotalTriangleBudget,
                        out manualStats,
                        out string? refineFailure))
                {
                    assembledMesh.Dispose();
                    string detail = refineFailure ?? "Post-miter capped cylinder Manual edge refinement failed.";
                    observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                    pilotResult = GeometryItemResult.Failed(
                        prepared.Identity,
                        GeometryPreparationFailure.DisplacementFailed,
                        failureDetail: detail);
                    return true;
                }

                if (manualStats.SplitCount > 0)
                {
                    latVertCoords = latVertCoordsList.ToArray();
                }

                if (!WholeItemTriangleBudget.ValidateFinalMeshFaceCount(
                        assembledMesh, cappedCylinderTotalTriangleBudget, out string? postManualBudgetErr))
                {
                    assembledMesh.Dispose();
                    string detail = postManualBudgetErr ?? "Post-manual capped cylinder exceeded hard whole-item triangle budget.";
                    observation?.MarkUnmeasured(WholeComputeStage.M1, detail);
                    pilotResult = GeometryItemResult.Failed(
                        prepared.Identity,
                        GeometryPreparationFailure.InvalidWorkingMesh,
                        failureDetail: detail);
                    return true;
                }
            }

            constructionTimer.Stop();

            try
            {
                int aFaceCount = assembledMesh.Faces.Count;
                var srcFaces = new int[aFaceCount];
                var srcSides = new GeometrySourceSide[aFaceCount];
                for (int fi = 0; fi < aFaceCount; fi++)
                {
                    int pid = facePatchIds[fi];
                    srcFaces[fi] = pid == 0
                        ? qual.CylinderFaceIndex
                        : pid == 1 ? qual.BottomCapFaceIndex : qual.TopCapFaceIndex;
                    srcSides[fi] = pid == 0
                        ? qual.CylinderDomain.ActualSide
                        : pid == 1 ? qual.BottomCapDomain.ActualSide : qual.TopCapDomain.ActualSide;
                }

                var currentSourceMap = new BrepSourceEvaluationMap(srcFaces, srcSides);
                var currentPrepared = new PreparedGeometryItem(
                    prepared.Identity,
                    prepared.SourceKind,
                    prepared.Expectation,
                    prepared.DocumentSettings,
                    prepared.Mesh,
                    currentSourceMap);

                Mesh assembledRef = assembledMesh;
                GeometryItemResult transfer = WholeDisplacement.ValidateAndTransfer(currentPrepared, assembledMesh);
                assembledMesh = null;
                if (transfer.State == GeometryResultState.Failure || transfer.Mesh is null)
                {
                    observation?.MarkUnmeasured(WholeComputeStage.M1,
                        $"Capped cylinder validation failed: {transfer.Failure}.");
                    pilotResult = transfer;
                    return true;
                }

                if (!ReferenceEquals(transfer.Mesh, assembledRef) ||
                    transfer.Mesh.Faces.Count != facePatchIds.Length)
                {
                    transfer.Mesh.Dispose();
                    observation?.MarkUnmeasured(WholeComputeStage.M1,
                        "Post-transfer facet identity verification failed on capped cylinder.");
                    pilotResult = GeometryItemResult.Failed(
                        prepared.Identity,
                        GeometryPreparationFailure.WholeStructureValidationFailed,
                        failureDetail: "Post-transfer facet identity verification failed on capped cylinder.");
                    return true;
                }

                observation?.ObserveMesh(
                    WholeComputeStage.M1,
                    transfer.Mesh,
                    transfer.SourceEvaluationMap,
                    currentPrepared,
                    WholeComputeObservationStatus.COMPUTED_NOT_PUBLISHED,
                    evaluatingMap: null,
                    evaluatingOwner: prepared);

                string modelUnits = prepared.DocumentSettings.ModelUnits.ToString();
                var evaluator = new CappedCylinderFacetEvaluator(
                    qual,
                    unwrapped,
                    latVertCoords,
                    bottomCap.SurfaceUvs.ToArray(),
                    topCap.SurfaceUvs.ToArray(),
                    facePatchIds,
                    faceLocalTris,
                    faceIsCrease,
                    spatial,
                    decoded,
                    field,
                    inputs.Neutral,
                    inputs.Height);

                DisplaceFinalMeshErrorReport finalError = FinalMeshErrorReport.BuildForFacetDomainEvaluator(
                    transfer.Mesh,
                    evaluator,
                    spatial,
                    decoded,
                    field,
                    inputs.Neutral,
                    inputs.Height,
                    absTol,
                    inputs.Texture?.ContentIdentity,
                    modelUnits);
                spatialScopeTimer.Stop();

                double? actualMaxEdge = manualRequestedEdge.HasValue &&
                    DisplaceQuality.TryGetMaximumSurfaceEdge(transfer.Mesh, out double measuredEdge)
                    ? measuredEdge
                    : null;
                finalError.RefinementElapsedMilliseconds = constructionTimer.Elapsed.TotalMilliseconds;
                finalError.RefinementPassCount = 1;
                finalError.SpatialSolveElapsedMilliseconds = spatialScopeTimer.Elapsed.TotalMilliseconds;
                                string allowanceMode = isExplicitAllowance ? "explicit" : "auto";
                // Honest disclosure: a non-commensurate closed seam cannot be described as commensurate, and its
                // measured radial displacement jump belongs in the report instead of being silently smoothed.
                CylinderSeamAssessment seamReport = cylDomain.Frame.AssessSeam();
                string seamModeText = seamReport.IsCommensurate
                    ? "commensurate"
                    : FormattableString.Invariant(
                        $"NonCommensurate[mismatchU={seamReport.MismatchU:R}, mismatchV={seamReport.MismatchV:R}, seamJumpMm={Math.Max(patchSeamJumpMaxMm, unwrapped.Mapping.SeamDisplacementJumpMaxMm):R}]");
                string identityText = string.IsNullOrWhiteSpace(inputs.Texture?.ContentIdentity)
                    ? "unavailable"
                    : inputs.Texture!.ContentIdentity!;
                if (manualRequestedEdge is double manualReq)
                {
                    string actualText = actualMaxEdge is double a && double.IsFinite(a)
                        ? a.ToString("R", CultureInfo.InvariantCulture) + " " + modelUnits
                        : "unavailable";
                    finalError.AutoTargetEdgeDecision = FormattableString.Invariant(
                        $"Manual Target Edge {manualReq:R} {modelUnits} routed closed {seamModeText} capped cylinder (R={cylDomain.Frame.Radius:R} {modelUnits}, z=[{zMin:R},{zMax:R}] {modelUnits}, lateral=CylinderIsometric [{unwrapped.Fidelity.PrimaryTextureFamily}], caps=Triplanar) through shared rim miter assembly and post-miter edge refinement (achieved final max edge {actualText}, splits={manualStats.SplitCount}, budgetLimited={manualStats.BudgetLimited}, {allowanceMode} allowance={allowanceModelUnits:R} {modelUnits}, image identity {identityText}, rim stations bottom={bottomUnionS.Length - 1}, top={topUnionS.Length - 1}, vertices={transfer.Mesh.Vertices.Count}, faces={transfer.Mesh.Faces.Count}).");
                }
                else
                {
                    finalError.AutoTargetEdgeDecision = FormattableString.Invariant(
                        $"Auto Target Edge routed closed {seamModeText} capped cylinder (R={cylDomain.Frame.Radius:R} {modelUnits}, z=[{zMin:R},{zMax:R}] {modelUnits}, lateral=CylinderIsometric [{unwrapped.Fidelity.PrimaryTextureFamily}], caps=Triplanar) through shared rim miter assembly ({allowanceMode} allowance={allowanceModelUnits:R} {modelUnits}, image identity {identityText}, rim stations bottom={bottomUnionS.Length - 1}, top={topUnionS.Length - 1}, vertices={transfer.Mesh.Vertices.Count}, faces={transfer.Mesh.Faces.Count}).");
                }

                if (unwrapped.Fidelity.TextureDemandMetrics.UncertifiedRegionCount > 0)
                {
                    DemandMeshMetrics lm = unwrapped.Fidelity.TextureDemandMetrics;
                    finalError.RefinementLimitation = FormattableString.Invariant(
                        $"Closed capped cylinder lateral 2D G2 demand left {lm.UncertifiedRegionCount} uncertified region(s) (max unresolved demand {lm.MaxUnresolvedDemandMm:R} {modelUnits}). The current-resolution Mesh remains the published Result.");
                }

                if (manualRequestedEdge is double reqLimit)
                {
                    bool exceeded = actualMaxEdge is not double actual ||
                                    !double.IsFinite(actual) ||
                                    actual - reqLimit > absTol;
                    if (manualStats.BudgetLimited && exceeded)
                    {
                        string actualText = actualMaxEdge is double a && double.IsFinite(a)
                            ? a.ToString("R", CultureInfo.InvariantCulture) + " " + modelUnits
                            : "unavailable";
                        string budgetNote = FormattableString.Invariant(
                            $"Closed capped cylinder Manual Target Edge reached triangle limit before all overlong edges resolved (requested {reqLimit:R} {modelUnits}; achieved final max edge {actualText}; splits={manualStats.SplitCount}). The safe current Mesh remains published.");
                        finalError.RefinementLimitation = string.IsNullOrWhiteSpace(finalError.RefinementLimitation)
                            ? budgetNote
                            : finalError.RefinementLimitation + " " + budgetNote;
                    }

                    if (DisplaceWholeCompute.DescribeRequestedEdgeLimitation(
                            reqLimit, actualMaxEdge, absTol, modelUnits) is { } reqLimitation)
                    {
                        finalError.RefinementLimitation = string.IsNullOrWhiteSpace(finalError.RefinementLimitation)
                            ? reqLimitation
                            : finalError.RefinementLimitation + " " + reqLimitation;
                    }
                }

                pilotResult = DisplaceWholeCompute.AttachReportEvidence(transfer, certification: null, finalError);
                return true;
            }
            finally
            {
                assembledMesh?.Dispose();
            }
        }
        finally
        {
            brep.Dispose();
        }
    }
}
