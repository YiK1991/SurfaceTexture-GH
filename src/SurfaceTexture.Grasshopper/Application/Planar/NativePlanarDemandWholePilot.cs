using System;
using System.Collections.Generic;
using System.Diagnostics;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Wave 4 M1/M2a/M2b production pilot for qualified exact-coplanar single-patch (simple polygon + N holes)
/// and axis-aligned multi-patch (e.g., 90° open folded Native Mesh, 6-face closed Native Box) triangular Native
/// Meshes: decouples output demand triangulation from input mesh density, clips bounding demand meshes via
/// <see cref="ConformalPolygonClip2D"/>, synchronizes shared canonical crease stations, solves true per-side
/// miter creases via <see cref="SharedCreaseAssembler"/>, and builds sampled accuracy reports via
/// <see cref="IFacetErrorDomainEvaluator"/>.
/// </summary>
internal static class NativePlanarDemandWholePilot
{
    internal static bool TryExecute(
        DisplaceWholeComputeInputs inputs,
        PreparedGeometryItem prepared,
        AutoSpatialMappingDefinition spatial,
        TextureField decoded,
        SpatialProjectionField field,
        WholeComputeObservationBuilder? observation,
        out GeometryItemResult? pilotResult)
    {
        pilotResult = null;
        if (inputs is null || prepared is null || spatial is null || decoded is null || field is null ||
            prepared.SourceKind != GeometrySourceKind.Mesh ||
            (!inputs.AutoTargetEdge &&
             (inputs.RequestedEdge is not { } reqEdge || !double.IsFinite(reqEdge) || !(reqEdge > 0.0))) ||
            (prepared.Expectation != GeometryExpectation.Open &&
             prepared.Expectation != GeometryExpectation.Closed) ||
            prepared.Mesh is null || !prepared.Mesh.IsValid ||
            prepared.Mesh.Faces.Count == 0 ||
            prepared.Mesh.Faces.TriangleCount != prepared.Mesh.Faces.Count ||
            !double.IsFinite(prepared.DocumentSettings.AbsoluteTolerance) ||
            !(prepared.DocumentSettings.AbsoluteTolerance > 0.0) ||
            decoded.Width <= 0 || decoded.Height <= 0 ||
            !double.IsFinite(spatial.PeriodU) || !(spatial.PeriodU > 0.0) ||
            !double.IsFinite(spatial.PeriodV) || !(spatial.PeriodV > 0.0) ||
            !double.IsFinite(spatial.RotationRadians) ||
            !double.IsFinite(spatial.OffsetU) || !double.IsFinite(spatial.OffsetV) ||
            !double.IsFinite(inputs.Height) ||
            !EngineeringAllowanceUnits.TryConvertToModelUnits(
                prepared.DocumentSettings.ModelUnits,
                inputs.ResolvedEngineeringAllowanceMm,
                out double allowanceModelUnits))
        {
            return false;
        }

        double chordTol = prepared.DocumentSettings.AbsoluteTolerance;
        if (!FrozenMeshSource.TryCreate(prepared.Mesh, chordTol, out FrozenMeshSource? frozen) ||
            frozen is null ||
            frozen.FacetVertices.Length != prepared.Mesh.Faces.Count)
        {
            return false;
        }

        bool isExplicitAllowance = inputs.EngineeringAllowanceMm.HasValue;
        DemandConstructionOptions demandOptions = DemandConstructionOptions.Default with
        {
            RelativeFeatureAllowanceFraction = isExplicitAllowance
                ? null
                : DemandConstructionOptions.Default.RelativeFeatureAllowanceFraction
        };

        if (prepared.Expectation == GeometryExpectation.Open &&
            FrozenSinglePlanarDomainExtractor.TryExtract(frozen, spatial.Placement, out FrozenPlanarDomain domain))
        {
            return TryExecuteSinglePlanar(
                inputs, prepared, spatial, decoded, field, frozen, in domain,
                allowanceModelUnits, chordTol, isExplicitAllowance, demandOptions, observation, out pilotResult);
        }

        if (FrozenMultiPlanarAssemblyExtractor.TryExtract(frozen, spatial.Placement, out FrozenMultiPlanarAssembly? assembly) &&
            assembly is not null &&
            assembly.IsClosed == (prepared.Expectation == GeometryExpectation.Closed))
        {
            return TryExecuteMultiPlanar(
                inputs, prepared, spatial, decoded, field, assembly,
                allowanceModelUnits, chordTol, isExplicitAllowance, demandOptions, observation, out pilotResult);
        }

        return false;
    }
    private static bool TryExecuteSinglePlanar(
        DisplaceWholeComputeInputs inputs, PreparedGeometryItem prepared, AutoSpatialMappingDefinition spatial,
        TextureField decoded, SpatialProjectionField field, FrozenMeshSource frozen, in FrozenPlanarDomain domain,
        double allowanceModelUnits, double chordTol, bool isExplicitAllowance, in DemandConstructionOptions demandOptions,
        WholeComputeObservationBuilder? observation, out GeometryItemResult? pilotResult)
    {
        pilotResult = null;
        double? manualRequestedEdge = inputs.AutoTargetEdge ? null : inputs.RequestedEdge;
        string modeLabel = manualRequestedEdge.HasValue ? "Manual Target Edge" : "Auto";
        string shapeLabel = domain.IsExactRectangle ? "rectangular" : "polygon";
        NativePlanarReportAndEvaluators.RecordPilotBypassObservation(observation, $"qualified exact-coplanar {shapeLabel}", modeLabel);
        var spatialScopeTimer = Stopwatch.StartNew(); var constructionTimer = Stopwatch.StartNew();
        ReconciledDemandResult reconciled = RegionMeshReconciler.ConstructPlanarBox(
            field.ProcessedTexture, spatial.Placement, inputs.Neutral, inputs.Height, allowanceModelUnits,
            domain.AMin, domain.AMax, domain.BMin, domain.BMax, options: demandOptions, enablePostDrainSubCellPolish: true);
        DemandMeshResult demand = reconciled.Mesh;
        if (!TryBuildDisplacedMesh(spatial.Placement, domain, demand, field, inputs.Neutral, inputs.Height, out Mesh? displaced, out Point2d[]? sourceUvByVertex) || displaced is null || sourceUvByVertex is null)
        {
            displaced?.Dispose();
            string err = $"Native exact-coplanar {shapeLabel} G2 demand construction produced no valid manifold Mesh.";
            observation?.MarkUnmeasured(WholeComputeStage.M1, err);
            pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: err);
            return true;
        }
        SharedCreaseEdgeRefinementStats manualStats = default;
        if (manualRequestedEdge is double manualReqEdge)
        {
            int initialFaceCount = displaced.Faces.Count;
            var facePatchIds = new int[initialFaceCount]; var faceLocalTris = new (int A, int B, int C)[initialFaceCount]; var faceIsCrease = new bool[initialFaceCount];
            for (int fi = 0; fi < initialFaceCount; fi++) { MeshFace f = displaced.Faces[fi]; faceLocalTris[fi] = (f.A, f.B, f.C); }
            var planeUvList = new List<Point2d>(sourceUvByVertex);
            if (!WholeItemTriangleBudget.TryComputeManualRefinementCap(initialFaceCount, demandOptions.MaxOutputTriangles, WholeItemTriangleBudget.DefaultWholeItemMaxTriangles, out int maxTotalTriangles, out string? capFailure))
            { displaced.Dispose(); observation?.MarkUnmeasured(WholeComputeStage.M1, capFailure!); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: capFailure); return true; }
            var midpointEvaluator = new FrozenSinglePlanarEdgeMidpointEvaluator(in domain, planeUvList, spatial, field, inputs.Neutral, inputs.Height);
            if (!SharedCreaseManualEdgeRefiner.TryRefineToMaxEdge(displaced, ref facePatchIds, ref faceLocalTris, ref faceIsCrease, midpointEvaluator, manualReqEdge, Math.Abs(inputs.Height), maxTotalTriangles, out manualStats, out string? refineFailure))
            { displaced.Dispose(); string reason = refineFailure ?? $"Native exact-coplanar {shapeLabel} Manual edge refinement failed."; observation?.MarkUnmeasured(WholeComputeStage.M1, reason); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.DisplacementFailed, failureDetail: reason); return true; }
            if (manualStats.SplitCount > 0) sourceUvByVertex = planeUvList.ToArray();
        }
        constructionTimer.Stop();
        if (!WholeItemTriangleBudget.ValidateFinalMeshFaceCount(displaced, WholeItemTriangleBudget.DefaultWholeItemMaxTriangles, out string? singleCapErr))
        { displaced.Dispose(); observation?.MarkUnmeasured(WholeComputeStage.M1, singleCapErr!); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: singleCapErr); return true; }
        GeometryItemResult transfer = WholeDisplacement.ValidateAndTransfer(prepared, displaced);
        if (transfer.State == GeometryResultState.Failure || transfer.Mesh is null)
        { observation?.MarkUnmeasured(WholeComputeStage.M1, $"Native exact-coplanar {shapeLabel} displacement did not validate: " + transfer.Failure + "."); pilotResult = transfer; return true; }
        observation?.ObserveMesh(WholeComputeStage.M1, transfer.Mesh, transfer.SourceEvaluationMap, prepared, WholeComputeObservationStatus.COMPUTED_NOT_PUBLISHED, evaluatingMap: null, evaluatingOwner: prepared);
        string modelUnits = prepared.DocumentSettings.ModelUnits.ToString();
        DisplaceFinalMeshErrorReport finalError = FinalMeshErrorReport.BuildForFrozenPlanar(frozen, in domain, sourceUvByVertex, transfer.Mesh, spatial, decoded, field, inputs.Neutral, inputs.Height, chordTol, inputs.Texture?.ContentIdentity, modelUnits);
        spatialScopeTimer.Stop();
        NativePlanarReportAndEvaluators.PopulateSinglePlanarReport(finalError, reconciled, in domain, inputs, demand, allowanceModelUnits, chordTol, isExplicitAllowance, manualRequestedEdge, in manualStats, transfer.Mesh, modelUnits, shapeLabel, constructionTimer.Elapsed.TotalMilliseconds, spatialScopeTimer.Elapsed.TotalMilliseconds);
        pilotResult = DisplaceWholeCompute.AttachReportEvidence(transfer, certification: null, finalError);
        return true;
    }

    private static bool TryBuildDisplacedMesh(
        in SpatialProjectionPlacement placement, in FrozenPlanarDomain domain, DemandMeshResult demand,
        SpatialProjectionField field, TextureNeutral neutral, double height, out Mesh? displaced, out Point2d[]? sourceUvByVertex)
    {
        displaced = null; sourceUvByVertex = null;
        if (demand.Vertices.Count < 3 || demand.Triangles.Count == 0) return false;
        var srcChartPts = new (double X, double Y)[demand.Vertices.Count];
        for (int i = 0; i < demand.Vertices.Count; i++)
        {
            DemandMeshVertex dv = demand.Vertices[i];
            if (!double.IsFinite(dv.U) || !double.IsFinite(dv.V) || !double.IsFinite(dv.Z)) return false;
            srcChartPts[i] = TextureGeometryMapping.TileToPhysical(placement, dv.U, dv.V);
            if (!double.IsFinite(srcChartPts[i].X) || !double.IsFinite(srcChartPts[i].Y)) return false;
        }
        (double X, double Y)[] finalChartPts; (int A, int B, int C)[] finalTris; double[] finalDisplacements;
        if (domain.IsExactRectangle)
        {
            finalChartPts = srcChartPts; finalTris = new (int A, int B, int C)[demand.Triangles.Count];
            for (int i = 0; i < demand.Triangles.Count; i++) { DemandMeshTriangle tri = demand.Triangles[i]; finalTris[i] = (tri.A, tri.B, tri.C); }
            finalDisplacements = new double[demand.Vertices.Count];
            for (int i = 0; i < demand.Vertices.Count; i++) finalDisplacements[i] = demand.Vertices[i].Z;
        }
        else
        {
            var srcTris = new (int A, int B, int C)[demand.Triangles.Count];
            for (int i = 0; i < demand.Triangles.Count; i++) { DemandMeshTriangle tri = demand.Triangles[i]; srcTris[i] = (tri.A, tri.B, tri.C); }
            if (!ConformalPolygonClip2D.TryClip(srcChartPts, srcTris, domain.OuterLoopChart, domain.HoleLoopsChart, out ConformalPolygonClip2DResult? clipRes) || clipRes is null || clipRes.Vertices.Length < 3 || clipRes.Triangles.Length == 0) return false;
            finalChartPts = clipRes.Vertices; finalTris = clipRes.Triangles; finalDisplacements = new double[finalChartPts.Length];
            if (height != 0.0)
            {
                double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
                for (int i = 0; i < finalChartPts.Length; i++) { (double u, double v) = TextureGeometryMapping.PhysicalToTile(placement, finalChartPts[i].X, finalChartPts[i].Y); finalDisplacements[i] = height * (field.ProcessedTexture.SampleRepeatSmooth(u, v) - neutralShift); }
            }
        }
        return NativePlanarMeshBuilder.BuildDisplacedMeshFromPoints(in placement, in domain, finalChartPts, finalTris, finalDisplacements, out displaced, out sourceUvByVertex);
    }

    private static bool TryExecuteMultiPlanar(
        DisplaceWholeComputeInputs inputs, PreparedGeometryItem prepared, AutoSpatialMappingDefinition spatial,
        TextureField decoded, SpatialProjectionField field, FrozenMultiPlanarAssembly assembly,
        double allowanceModelUnits, double chordTol, bool isExplicitAllowance, in DemandConstructionOptions demandOptions,
        WholeComputeObservationBuilder? observation, out GeometryItemResult? pilotResult)
    {
        pilotResult = null; int patchCount = assembly.Patches.Length;
        string closureLabel = assembly.IsClosed ? "closed" : "open";
        double? manualRequestedEdge = inputs.AutoTargetEdge ? null : inputs.RequestedEdge;
        NativePlanarReportAndEvaluators.RecordPilotBypassObservation(observation, $"qualified exact-coplanar multi-patch ({patchCount} patches, {closureLabel})", manualRequestedEdge.HasValue ? "Manual Target Edge" : "Auto");
        var spatialScopeTimer = Stopwatch.StartNew(); var constructionTimer = Stopwatch.StartNew();
        var chartVertsByPatch = new List<(double X, double Y)>[patchCount]; var trisByPatch = new List<(int A, int B, int C)>[patchCount];
        var tagsByPatch = new List<int>[patchCount]; var stationsByPatch = new List<(int EdgeIndex, double S)?>[patchCount];
        var segsByPatch = new Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg>[patchCount];
        int totalUncertified = 0; double maxUnresolvedMm = 0.0; string? firstFamilyText = null; DemandFieldIndex? sharedIndex = null;
        if (inputs.Height != 0.0) { field.ProcessedTexture.SampleRepeatRange(0.0, 1.0, 0.0, 1.0, out double gMin, out double gMax); if (gMax > gMin) sharedIndex = new DemandFieldIndex(field.ProcessedTexture); }
        var probeSpec = new PeriodicDensityProbeSpec(field.ProcessedTexture, spatial.Placement, inputs.Neutral, inputs.Height, allowanceModelUnits, demandOptions, sharedIndex);
        if (!NativePlanarMeshBuilder.TryInitializeMultiPlanarBudget(in probeSpec, assembly, out WholeItemTriangleBudget? budget, out string? preflightErr) || budget is null)
        { string reason = preflightErr ?? "Native multi-patch whole-item triangle budget preflight failed."; observation?.MarkUnmeasured(WholeComputeStage.M1, reason); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: reason); return true; }
        var motifCache = new CanonicalPeriodicMotifCache();
        try
        {
            for (int pid = 0; pid < patchCount; pid++)
            {
                if (!budget.TryBeginFaceRawWorkspace(pid, demandOptions, out ScopedFaceDemandReservation resv, out string? scopeErr))
                { observation?.MarkUnmeasured(WholeComputeStage.M1, scopeErr!); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: scopeErr); return true; }
                FrozenMultiPlanarPatch patch = assembly.Patches[pid];
                ReconciledDemandResult reconciled = RegionMeshReconciler.ConstructPlanarBox(field.ProcessedTexture, spatial.Placement, inputs.Neutral, inputs.Height, allowanceModelUnits, patch.Domain.AMin, patch.Domain.AMax, patch.Domain.BMin, patch.Domain.BMax, options: resv.DemandOptions, directionalOptions: resv.DirectionalOptions, precomputedIndex: sharedIndex, canonicalMotifCache: motifCache);
                budget.NoteFaceDemandOutcome(reconciled, demandOptions, resv.DemandOptions);
                if (!budget.TryCommitFaceRawWorkspace(pid, reconciled.Mesh.Vertices.Count, reconciled.Mesh.Triangles.Count, out string? rawErr))
                { observation?.MarkUnmeasured(WholeComputeStage.M1, rawErr!); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: rawErr); return true; }
                if (pid == 0) firstFamilyText = reconciled.PrimaryFamily.ToString();
                DemandMeshResult demand = reconciled.Mesh; totalUncertified += demand.Metrics.UncertifiedRegionCount;
                if (demand.Metrics.MaxUnresolvedDemandMm > maxUnresolvedMm) maxUnresolvedMm = demand.Metrics.MaxUnresolvedDemandMm;
                bool clippedOk = TryClipMultiPlanarPatch(spatial.Placement, patch, assembly.EdgeChains, demand, out chartVertsByPatch[pid], out trisByPatch[pid], out tagsByPatch[pid], out stationsByPatch[pid], out segsByPatch[pid]);
                if (!TryFinalizeClippedPatchTriangles(clippedOk, trisByPatch[pid].Count, pid, patchCount - 1 - pid, budget, out string? patchErr))
                { observation?.MarkUnmeasured(WholeComputeStage.M1, patchErr!); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: patchErr); return true; }
            }
        }
        finally { budget.ReleaseAllRawWorkspace(); }
        if (!TrySynchronizeMultiPlanarChainsAndAssemble(spatial, assembly, field, inputs.Neutral, inputs.Height, chartVertsByPatch, trisByPatch, tagsByPatch, stationsByPatch, segsByPatch, !manualRequestedEdge.HasValue, out Mesh? assembledMesh, out int[] facePatchIds, out (int A, int B, int C)[] faceLocalTris, out Point2d[][] planeUvsByPatch, out bool[] faceIsCrease, out string? assemblyFailure) || assembledMesh is null)
        { assembledMesh?.Dispose(); string reason = assemblyFailure ?? "Native multi-patch shared crease synchronization or miter assembly failed."; observation?.MarkUnmeasured(WholeComputeStage.M1, reason); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: reason); return true; }
        SharedCreaseEdgeRefinementStats manualStats = default;
        if (manualRequestedEdge is double manualReqEdge)
        {
            var planeUvListsByPatch = new List<Point2d>[patchCount];
            for (int pid = 0; pid < patchCount; pid++) planeUvListsByPatch[pid] = new List<Point2d>(planeUvsByPatch[pid]);
            if (!WholeItemTriangleBudget.TryComputeManualRefinementCap(assembledMesh.Faces.Count, (long)demandOptions.MaxOutputTriangles * patchCount, WholeItemTriangleBudget.DefaultWholeItemMaxTriangles, out int maxTotalTriangles, out string? manualCapErr))
            { assembledMesh.Dispose(); observation?.MarkUnmeasured(WholeComputeStage.M1, manualCapErr!); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: manualCapErr); return true; }
            var midpointEvaluator = new FrozenMultiPlanarEdgeMidpointEvaluator(assembly, planeUvListsByPatch, spatial, field, inputs.Neutral, inputs.Height);
            if (!SharedCreaseManualEdgeRefiner.TryRefineToMaxEdge(assembledMesh, ref facePatchIds, ref faceLocalTris, ref faceIsCrease, midpointEvaluator, manualReqEdge, Math.Abs(inputs.Height), maxTotalTriangles, out manualStats, out string? refineFailure))
            { assembledMesh.Dispose(); string reason = refineFailure ?? "Native multi-patch post-miter Manual edge refinement failed."; observation?.MarkUnmeasured(WholeComputeStage.M1, reason); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.DisplacementFailed, failureDetail: reason); return true; }
            if (manualStats.SplitCount > 0) { for (int pid = 0; pid < patchCount; pid++) planeUvsByPatch[pid] = planeUvListsByPatch[pid].ToArray(); }
        }
        constructionTimer.Stop();
        try
        {
            if (!WholeItemTriangleBudget.ValidateFinalMeshFaceCount(assembledMesh, WholeItemTriangleBudget.DefaultWholeItemMaxTriangles, out string? postCapErr))
            { observation?.MarkUnmeasured(WholeComputeStage.M1, postCapErr!); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: postCapErr); return true; }
            Mesh assembledRef = assembledMesh;
            GeometryItemResult transfer = WholeDisplacement.ValidateAndTransfer(prepared, assembledMesh);
            assembledMesh = null;
            if (transfer.State == GeometryResultState.Failure || transfer.Mesh is null)
            { observation?.MarkUnmeasured(WholeComputeStage.M1, $"Native multi-patch exact-planar displacement did not validate: {transfer.Failure}."); pilotResult = transfer; return true; }
            if (!ReferenceEquals(transfer.Mesh, assembledRef) || transfer.Mesh.Faces.Count != facePatchIds.Length)
            { transfer.Mesh.Dispose(); observation?.MarkUnmeasured(WholeComputeStage.M1, "Post-transfer facet identity verification failed on multi-patch Native Mesh."); pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.WholeStructureValidationFailed, failureDetail: "Post-transfer facet identity verification failed on multi-patch Native Mesh."); return true; }
            observation?.ObserveMesh(WholeComputeStage.M1, transfer.Mesh, transfer.SourceEvaluationMap, prepared, WholeComputeObservationStatus.COMPUTED_NOT_PUBLISHED, evaluatingMap: null, evaluatingOwner: prepared);
            string modelUnits = prepared.DocumentSettings.ModelUnits.ToString();
            var facetEvaluator = new FrozenMultiPlanarFacetEvaluator(assembly, facePatchIds, faceLocalTris, planeUvsByPatch, faceIsCrease, spatial, decoded, field, inputs.Neutral, inputs.Height);
            DisplaceFinalMeshErrorReport finalError = FinalMeshErrorReport.BuildForFacetDomainEvaluator(transfer.Mesh, facetEvaluator, spatial, decoded, field, inputs.Neutral, inputs.Height, chordTol, inputs.Texture?.ContentIdentity, modelUnits);
            spatialScopeTimer.Stop();
            NativePlanarReportAndEvaluators.PopulateMultiPlanarReport(finalError, inputs, prepared, patchCount, closureLabel, firstFamilyText, totalUncertified, maxUnresolvedMm, budget, allowanceModelUnits, chordTol, isExplicitAllowance, manualRequestedEdge, in manualStats, transfer.Mesh, modelUnits, constructionTimer.Elapsed.TotalMilliseconds, spatialScopeTimer.Elapsed.TotalMilliseconds);
            pilotResult = DisplaceWholeCompute.AttachReportEvidence(transfer, certification: null, finalError);
            return true;
        }
        finally { assembledMesh?.Dispose(); }
    }

    private static bool TryClipMultiPlanarPatch(
        in SpatialProjectionPlacement placement, FrozenMultiPlanarPatch patch, FrozenMultiPlanarEdgeChain[] edgeChains,
        DemandMeshResult demand, out List<(double X, double Y)> chartVerts, out List<(int A, int B, int C)> tris,
        out List<int> cornerTags, out List<(int EdgeIndex, double S)?> vertStations,
        out Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> canonicalSegs)
    {
        chartVerts = new List<(double X, double Y)>(); tris = new List<(int A, int B, int C)>(); cornerTags = new List<int>();
        vertStations = new List<(int EdgeIndex, double S)?>(); canonicalSegs = new Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg>();
        if (!NativePlanarMeshBuilder.PrepareMultiPlanarClipInputs(in placement, patch, edgeChains, demand, out var srcChartPts, out var srcTris, out var outerLoop, out var holeLoops, out var evaluateEdge)) return false;
        if (!ConformalPolygonClip2D.TryClipCanonical(srcChartPts, srcTris, outerLoop, holeLoops, out ConformalPolygonClip2DResult? clipRes, evaluateCanonicalEdge: evaluateEdge, preserveAllLoopStations: true) || clipRes is null || clipRes.Vertices.Length < 3 || clipRes.Triangles.Length == 0) return false;
        NativePlanarMeshBuilder.ExtractMultiPlanarClipOutput(clipRes, chartVerts, tris, cornerTags, vertStations, canonicalSegs);
        return true;
    }

    private static bool TrySynchronizeMultiPlanarChainsAndAssemble(
        AutoSpatialMappingDefinition spatial, FrozenMultiPlanarAssembly assembly,
        SpatialProjectionField field, TextureNeutral neutral, double height,
        List<(double X, double Y)>[] chartVertsByPatch, List<(int A, int B, int C)>[] trisByPatch,
        List<int>[] tagsByPatch, List<(int EdgeIndex, double S)?>[] stationsByPatch,
        Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg>[] segsByPatch,
        bool useStreamingAssembly,
        out Mesh? assembledMesh, out int[] facePatchIds, out (int A, int B, int C)[] faceLocalTris,
        out Point2d[][] planeUvsByPatch, out bool[] faceIsCrease, out string? failureDetail)
    {
        assembledMesh = null; facePatchIds = Array.Empty<int>(); faceLocalTris = Array.Empty<(int, int, int)>();
        planeUvsByPatch = Array.Empty<Point2d[]>(); faceIsCrease = Array.Empty<bool>();
        if (!NativePlanarCreaseChainSynchronizer.CollectAndCollapsePhase1(spatial, assembly, chartVertsByPatch, trisByPatch, tagsByPatch, stationsByPatch, segsByPatch, out var boundaryTriByEdgePerPatch, out var segsByChainPerPatch, out var orderedInteriorStationsByChain, out int totalSeamTris, out failureDetail)) return false;
        int chainCount = assembly.EdgeChains.Length; SpatialProjectionPlacement placement = spatial.Placement;
        for (int chainId = 0; chainId < chainCount; chainId++)
        {
            FrozenMultiPlanarEdgeChain ch = assembly.EdgeChains[chainId];
            if (ch.PatchB < 0) continue;
            double[]? chainStations = orderedInteriorStationsByChain[chainId];
            if (chainStations is null || chainStations.Length == 0) continue;

            for (int si = 0; si < 2; si++)
            {
                int pid = si == 0 ? ch.PatchA : ch.PatchB;
                if (!segsByChainPerPatch[pid].TryGetValue(chainId, out List<(int Lo, int Hi)>? chainKeys))
                {
                    continue;
                }

                FrozenMultiPlanarPatch patch = assembly.Patches[pid];
                List<(double X, double Y)> pVerts = chartVertsByPatch[pid];
                List<(int A, int B, int C)> pTris = trisByPatch[pid];
                List<int> pTags = tagsByPatch[pid];
                List<(int EdgeIndex, double S)?> pStations = stationsByPatch[pid];
                Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> pSegs = segsByPatch[pid];
                Dictionary<(int Lo, int Hi), int> bMap = boundaryTriByEdgePerPatch[pid];

                for (int ci = 0; ci < chainKeys.Count; ci++)
                {
                    (int lo, int hi) = chainKeys[ci];
                    CanonicalClipEdgeSeg seg = pSegs[(lo, hi)];
                    double sMin = Math.Min(seg.SLo, seg.SHi);
                    double sMax = Math.Max(seg.SLo, seg.SHi);

                    int loIdx = NativePlanarBoundaryChainGeometry.LowerBound(chainStations, sMin + 1e-12);
                    while (loIdx < chainStations.Length && !(chainStations[loIdx] > sMin + 1e-12))
                    {
                        loIdx++;
                    }

                    int hiIdx = NativePlanarBoundaryChainGeometry.LowerBound(chainStations, sMax - 1e-12);
                    int missingCount = hiIdx - loIdx;
                    if (missingCount <= 0) continue;
                    if (!WholeItemTriangleBudget.CanSplitSeamTriangles(totalSeamTris, missingCount, WholeItemTriangleBudget.DefaultWholeItemMaxTriangles))
                    {
                        failureDetail = FormattableString.Invariant(
                            $"Shared crease synchronization exceeded whole-item triangle budget ({WholeItemTriangleBudget.DefaultWholeItemMaxTriangles:N0}).");
                        return false;
                    }

                    totalSeamTris += missingCount;
                    var missingVertsLoToHi = new List<int>(missingCount);
                    var missingSLoToHi = new List<double>(missingCount);
                    bool loToHiIncreasing = seg.SLo <= seg.SHi;
                    for (int offset = 0; offset < missingCount; offset++)
                    {
                        double sU = chainStations[loToHiIncreasing ? (loIdx + offset) : (hiIdx - 1 - offset)];
                        Point3d qU = ch.StartWorld + (sU * (ch.EndWorld - ch.StartWorld));
                        (double ca, double cb) = patch.Domain.ChartFromWorld(placement, qU);
                        int nv = pVerts.Count;
                        pVerts.Add((ca, cb));
                        pTags.Add(-1);
                        pStations.Add((chainId, sU));
                        missingVertsLoToHi.Add(nv);
                        missingSLoToHi.Add(sU);
                    }

                    pSegs.Remove((lo, hi));
                    if (!SharedCreaseAssembler.TrySplitBoundaryEdgeFan(
                            pTris, bMap, lo, hi, missingVertsLoToHi,
                            out _, out _, out int v0, out int v1, out int opp, out bool reversed))
                    {
                        failureDetail = $"Failed local boundary edge split on patch {pid} chain {chainId}.";
                        return false;
                    }

                    int prevV = v0;
                    double prevS = v0 == lo ? seg.SLo : seg.SHi;
                    int mCount = missingVertsLoToHi.Count;
                    for (int mi = 0; mi < mCount; mi++)
                    {
                        int idx = reversed ? (mCount - 1 - mi) : mi;
                        int nv = missingVertsLoToHi[idx];
                        double ns = missingSLoToHi[idx];
                        (int Lo, int Hi) sk = prevV < nv ? (prevV, nv) : (nv, prevV);
                        pSegs[sk] = CanonicalClipEdgeSeg.Create(chainId, prevV, prevS, nv, ns);
                        prevV = nv;
                        prevS = ns;
                    }

                    double endS = v1 == lo ? seg.SLo : seg.SHi;
                    (int Lo, int Hi) fk = prevV < v1 ? (prevV, v1) : (v1, prevV);
                    pSegs[fk] = CanonicalClipEdgeSeg.Create(chainId, prevV, prevS, v1, endS);
                }
            }
        }
        if (useStreamingAssembly)
        {
            return NativePlanarStreamAssembler.TryAssembleStreaming(
                spatial, assembly, field, neutral, height,
                chartVertsByPatch, trisByPatch, tagsByPatch, stationsByPatch, segsByPatch,
                boundaryTriByEdgePerPatch, segsByChainPerPatch, orderedInteriorStationsByChain,
                out assembledMesh, out facePatchIds, out faceLocalTris, out planeUvsByPatch,
                out faceIsCrease, out StreamingAssemblyMetrics _, out failureDetail);
        }

        if (!NativePlanarCreaseChainSynchronizer.TryBuildPatchInputs(spatial, assembly, field, neutral, height, chartVertsByPatch, trisByPatch, tagsByPatch, stationsByPatch, segsByPatch, orderedInteriorStationsByChain, out var patchInputs, out planeUvsByPatch, out failureDetail)) return false;
        return SharedCreaseAssembler.TryAssemblePatchesWithMiter(patchInputs, Math.Abs(height), out assembledMesh, out facePatchIds, out faceLocalTris, out faceIsCrease, out failureDetail);
    }

    internal static bool TryFinalizeClippedPatchTriangles(bool clippedOk, int clippedTriangleCount, int patchIndex, int remainingPatchesAfter, WholeItemTriangleBudget budget, out string? failureDetail) =>
        NativePlanarMeshBuilder.TryFinalizeClippedPatchTriangles(clippedOk, clippedTriangleCount, patchIndex, remainingPatchesAfter, budget, out failureDetail);
    internal static int FindOrderedStationIndex(double[] sorted, double s, double tol) =>
        NativePlanarBoundaryChainGeometry.FindOrderedStationIndex(sorted, s, tol);
    internal static bool TryCollapseZeroSpanSharedChainSegments(
        IReadOnlyList<FrozenMultiPlanarEdgeChain> edgeChains, double[]?[] orderedInteriorStationsByChain,
        List<(double X, double Y)> pVerts, List<(int A, int B, int C)> pTris, List<int> pTags,
        List<(int EdgeIndex, double S)?> pStations, Dictionary<(int Lo, int Hi), CanonicalClipEdgeSeg> pSegs, out bool collapsedAny) =>
        NativePlanarBoundaryChainGeometry.TryCollapseZeroSpanSharedChainSegments(
            edgeChains, orderedInteriorStationsByChain, pVerts, pTris, pTags, pStations, pSegs, out collapsedAny);
}
