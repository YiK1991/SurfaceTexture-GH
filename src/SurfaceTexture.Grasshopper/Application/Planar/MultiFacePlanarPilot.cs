using System;
using System.Collections.Generic;
using System.Diagnostics;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Multi-face planar Brep whole-item demand orchestration, raw-demand budgeting, and tilted refinement.
/// </summary>
internal static class MultiFacePlanarPilot
{
    internal readonly record struct CanonicalEdgeStationPlan(
        double[] StationsS,
        Point3d[] Stations3d,
        double[] BaseCumS);

    internal static bool TryExecuteMultiFacePlanar(
        DisplaceWholeComputeInputs inputs,
        PreparedGeometryItem prepared,
        AutoSpatialMappingDefinition spatial,
        TextureField decoded,
        SpatialProjectionField field,
        WholeComputeObservationBuilder? observation,
        PlanarBrepTopology topology,
        double allowanceModelUnits,
        double? manualRequestedEdge,
        int maxSubdivisionTriangles,
        DemandConstructionOptions demandOptions,
        out GeometryItemResult? pilotResult)
    {
        pilotResult = null;
        int faceCount = topology.Faces.Length;
        SpatialProjectionPlacement placement = spatial.Placement;
        if (!TryResolveMultiFaceProjectionBounds(
                topology, placement,
                out AlignedPlaneMapping[] mappings,
                out double[] aMins, out double[] aMaxs, out double[] bMins, out double[] bMaxs))
        {
            return false;
        }

        var spatialScopeTimer = Stopwatch.StartNew();
        var constructionTimer = Stopwatch.StartNew();
        string domainLabel = topology.IsClosed
            ? $"multi-face ({faceCount} faces) closed planar"
            : $"multi-face ({faceCount} faces) open planar";
        PlanarDemandWholePilot.RecordPlanarNativeSeedBypass(observation, domainLabel, inputs.AutoTargetEdge, manualRequestedEdge);

        DemandFieldIndex? solveFieldIndex = PlanarDemandWholePilot.TryCreateSolveFieldIndex(field, inputs.Height);

        var motifCache = new CanonicalPeriodicMotifCache();
        var probeSpec = new PeriodicDensityProbeSpec(
            field.ProcessedTexture, placement, inputs.Neutral, inputs.Height, allowanceModelUnits, demandOptions, solveFieldIndex,
            motifCache, EnablePostDrainSubCellPolish: true);
        var bounds = new MultiFacePlanarBounds(aMins, aMaxs, bMins, bMaxs);
        var solveSpec = new MultiFacePlanarSolveSpec(
            topology, placement, field, inputs.Neutral, inputs.Height, allowanceModelUnits,
            prepared.DocumentSettings.AbsoluteTolerance, maxSubdivisionTriangles, mappings, bounds, solveFieldIndex, demandOptions, motifCache);
        if (!TryInitializeMultiFacePlanarBudget(in probeSpec, faceCount, bounds, out WholeItemTriangleBudget? budget, out string? constructFailure) ||
            budget is null ||
            !TryConstructMultiFaceWithBudget(in solveSpec, budget, out MultiFacePlanarConstructedData? constructed, out constructFailure) ||
            constructed is null)
        {
            string reason = constructFailure ?? "Multi-face planar G2 demand construction failed.";
            observation?.MarkUnmeasured(WholeComputeStage.M1, reason);
            pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: reason);
            return true;
        }

        ReconciledDemandResult[] reconciledByFace = constructed.ReconciledByFace;
        List<(Point3d P0, Point2d SurfaceUv)>[] clippedVertsByFace = constructed.ClippedVertsByFace;
        List<(int A, int B, int C)>[] clippedTrisByFace = constructed.ClippedTrisByFace;
        List<bool>[] preservedByFace = constructed.PreservedByFace;
        List<TiltedTriangleAssessment>?[] tiltedByFace = constructed.TiltedByFace;
        double[] secondaryAmpByFace = constructed.SecondaryAmpByFace;
        BlendedRefinementSummary?[] blendedSummariesByFace = constructed.BlendedSummariesByFace;
        double[][] edgeCumSByEdge = constructed.EdgeCumSByEdge;
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>[] canonicalSegsByFace = constructed.CanonicalSegsByFace;

        var domains = new UntrimmedPlanarSourceDomain[faceCount];
        for (int fi = 0; fi < faceCount; fi++)
        {
            domains[fi] = topology.Faces[fi].Domain;
        }

        int effectiveManualCap = Math.Min(maxSubdivisionTriangles, WholeItemTriangleBudget.DefaultWholeItemMaxTriangles);
        bool manualHitBudget = false;
        int manualPasses = 0;
        if (manualRequestedEdge is double reqEdge)
        {
            int preManualTris = WholeItemTriangleBudget.SumTriangles(clippedTrisByFace);
            if (!WholeItemTriangleBudget.TryComputeManualRefinementCap(
                    preManualTris, effectiveManualCap, WholeItemTriangleBudget.DefaultWholeItemMaxTriangles,
                    out effectiveManualCap, out string? manualCapErr) ||
                !PlanarManualSubdivider.TrySubdividePlanarToManualEdge(
                    placement, field, inputs.Neutral, inputs.Height, reqEdge,
                    prepared.DocumentSettings.AbsoluteTolerance, effectiveManualCap,
                    domains, mappings, clippedVertsByFace, clippedTrisByFace, preservedByFace, tiltedByFace,
                    topology, canonicalSegsByFace, edgeCumSByEdge,
                    out manualHitBudget, out manualPasses))
            {
                string reason = manualCapErr ?? "Manual multi-face planar Target Edge subdivision failed or exceeded whole-item triangle budget.";
                observation?.MarkUnmeasured(WholeComputeStage.M1, reason);
                pilotResult = GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.InvalidWorkingMesh, failureDetail: reason);
                return true;
            }
        }

        if (!PlanarProjectionAndAssembly.TryCombineMultiFaceUndisplacedMesh(
                topology, clippedVertsByFace, clippedTrisByFace,
                out Mesh? refinedMesh, out int[]? sourceFaces,
                out GeometrySourceSide[]? sourceSides, out Point2d[]? uvArray) ||
            refinedMesh is null || sourceFaces is null || sourceSides is null || uvArray is null)
        {
            refinedMesh?.Dispose();
            pilotResult = GeometryItemResult.Failed(
                prepared.Identity,
                GeometryPreparationFailure.InvalidWorkingMesh,
                failureDetail: "Multi-face planar G2 demand construction produced no valid manifold Mesh.");
            return true;
        }

        constructionTimer.Stop();

        var localFaceByTri = new int[refinedMesh.Faces.Count];
        int triWrite = 0;
        for (int fi = 0; fi < faceCount; fi++)
        {
            int count = clippedTrisByFace[fi].Count;
            Array.Fill(localFaceByTri, fi, triWrite, count);
            triWrite += count;
            clippedVertsByFace[fi] = null!;
            clippedTrisByFace[fi] = null!;
        }

        int maxFacePasses = 0;
        for (int fi = 0; fi < faceCount; fi++)
        {
            if (blendedSummariesByFace[fi] is { PassesExecuted: int p } && p > maxFacePasses)
            {
                maxFacePasses = p;
            }
        }

        int totalPasses = 1 + maxFacePasses + manualPasses;
        string modelUnits = prepared.DocumentSettings.ModelUnits.ToString();
        string? domainLimitation = PlanarDemandWholePilot.DescribePlanarRefinementLimitation(
            reconciledByFace, blendedSummariesByFace, allowanceModelUnits, modelUnits, isMultiFace: true);
        if (budget.WasBudgetLimited) domainLimitation = WholeItemTriangleBudget.AppendBudgetLimitedLimitation(domainLimitation);

        return PlanarDemandWholePilot.TrySolveAndPublishPlanarMesh(
            inputs, prepared, spatial, decoded, field, observation,
            spatialScopeTimer, constructionTimer, refinedMesh, sourceFaces, sourceSides, uvArray,
            totalPasses, domainLimitation, manualRequestedEdge, manualHitBudget, effectiveManualCap,
            (preMesh, postMesh) => PlanarMeshAccuracyAudit.AuditPublishedPlanarAccuracyReport(
                placement, field, inputs.Neutral, inputs.Height, allowanceModelUnits, modelUnits,
                prepared.DocumentSettings.AbsoluteTolerance, preMesh, postMesh,
                domains, reconciledByFace, secondaryAmpByFace, blendedSummariesByFace, localFaceByTri,
                preservedByFace, tiltedByFace, solveFieldIndex),
            (cov, off, vCount, fCount, units, actualMaxEdge) => PlanarProjectionAndAssembly.DescribeMultiFacePlanarDemandDecision(
                reconciledByFace, inputs.ResolvedEngineeringAllowanceMm, allowanceModelUnits, mappings, vCount, fCount,
                units, inputs.Texture?.ContentIdentity, cov, off, inputs.Height,
                blendedSummariesByFace, topology.IsClosed, manualRequestedEdge, actualMaxEdge, manualHitBudget,
                inputs.EngineeringAllowanceMm.HasValue),
            out pilotResult);
    }

    internal static bool TryResolveMultiFaceProjectionBounds(
        PlanarBrepTopology topology,
        in SpatialProjectionPlacement placement,
        out AlignedPlaneMapping[] mappings,
        out double[] aMins,
        out double[] aMaxs,
        out double[] bMins,
        out double[] bMaxs)
    {
        int faceCount = topology.Faces.Length;
        mappings = new AlignedPlaneMapping[faceCount];
        aMins = new double[faceCount];
        aMaxs = new double[faceCount];
        bMins = new double[faceCount];
        bMaxs = new double[faceCount];

        for (int fi = 0; fi < faceCount; fi++)
        {
            PlanarBrepFaceTopology face = topology.Faces[fi];
            if (!AlignedPlaneMapping.TryResolve(placement, face.Domain, out AlignedPlaneMapping mapping) ||
                !TryComputeFaceTopologyProjectionBounds(placement, face, topology.Edges, mapping,
                    out double aMin, out double aMax, out double bMin, out double bMax))
            {
                return false;
            }

            double padA = 1e-4 * (aMax - aMin);
            double padB = 1e-4 * (bMax - bMin);
            mappings[fi] = mapping;
            aMins[fi] = aMin - padA;
            aMaxs[fi] = aMax + padA;
            bMins[fi] = bMin - padB;
            bMaxs[fi] = bMax + padB;
        }

        return true;
    }

    internal static bool TryConstructMultiFaceVerticesAndTriangles(
        PlanarBrepTopology topology, in SpatialProjectionPlacement placement, SpatialProjectionField field,
        TextureNeutral neutral, double height, double allowanceModelUnits, double absoluteTolerance,
        out AlignedPlaneMapping[] mappings, out ReconciledDemandResult[]? reconciledByFace,
        out List<(Point3d P0, Point2d SurfaceUv)>[]? clippedVertsByFace, out List<(int A, int B, int C)>[]? clippedTrisByFace,
        out double[]? secondaryAmpByFace, out BlendedRefinementSummary?[]? blendedSummariesByFace,
        out string? failureDetail, DemandConstructionOptions? demandOptions = null)
    {
        reconciledByFace = null;
        clippedVertsByFace = null;
        clippedTrisByFace = null;
        secondaryAmpByFace = null;
        blendedSummariesByFace = null;
        if (!TryResolveMultiFaceProjectionBounds(
                topology, placement, out mappings,
                out double[] aMins, out double[] aMaxs, out double[] bMins, out double[] bMaxs))
        {
            failureDetail = "Multi-face planar orientation or projection bounds could not be resolved.";
            return false;
        }

        return TryConstructMultiFaceCore(
            topology, placement, field, neutral, height, allowanceModelUnits, absoluteTolerance,
            PlanarDemandWholePilot.DefaultMaxTiltedRefinementTriangles, mappings, aMins, aMaxs, bMins, bMaxs,
            out reconciledByFace, out clippedVertsByFace, out clippedTrisByFace,
            out _, out _, out secondaryAmpByFace, out blendedSummariesByFace, out _, out _, out failureDetail,
            demandOptions: demandOptions);
    }

    private readonly record struct MultiFacePlanarBounds(double[] AMins, double[] AMaxs, double[] BMins, double[] BMaxs);

    private readonly record struct MultiFacePlanarSolveSpec(
        PlanarBrepTopology Topology, SpatialProjectionPlacement Placement, SpatialProjectionField Field,
        TextureNeutral Neutral, double Height, double AllowanceModelUnits, double AbsoluteTolerance,
        int MaxTotalTriangles, AlignedPlaneMapping[] Mappings, MultiFacePlanarBounds Bounds,
        DemandFieldIndex? SharedIndex, DemandConstructionOptions BaseDemandOptions, CanonicalPeriodicMotifCache MotifCache);

    private readonly record struct MultiFacePhase1RawPlan(
        ReconciledDemandResult[] ReconciledByFace, (double X, double Y)[][] DemandUvsByFace,
        (int A, int B, int C)[][] DemandTrisByFace, CanonicalEdgeStationPlan[] EdgePlans, double[][] EdgeCumS);

    private sealed record MultiFacePlanarConstructedData(
        ReconciledDemandResult[] ReconciledByFace, List<(Point3d P0, Point2d SurfaceUv)>[] ClippedVertsByFace,
        List<(int A, int B, int C)>[] ClippedTrisByFace, List<bool>[] PreservedByFace,
        List<TiltedTriangleAssessment>?[] TiltedByFace, double[] SecondaryAmpByFace,
        BlendedRefinementSummary?[] BlendedSummariesByFace, double[][] EdgeCumSByEdge,
        Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>[] CanonicalSegsByFace);

    internal static bool TryConstructMultiFaceCore(
        PlanarBrepTopology topology, in SpatialProjectionPlacement placement, SpatialProjectionField field,
        TextureNeutral neutral, double height, double allowanceModelUnits, double absoluteTolerance,
        int maxTotalTriangles, AlignedPlaneMapping[] mappings, double[] aMins, double[] aMaxs, double[] bMins, double[] bMaxs,
        out ReconciledDemandResult[]? reconciledByFace, out List<(Point3d P0, Point2d SurfaceUv)>[]? clippedVertsByFace,
        out List<(int A, int B, int C)>[]? clippedTrisByFace, out List<bool>[]? preservedByFace,
        out List<TiltedTriangleAssessment>?[]? tiltedByFace, out double[]? secondaryAmpByFace,
        out BlendedRefinementSummary?[]? blendedSummariesByFace, out double[][]? edgeCumSByEdge,
        out Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>[]? canonicalSegsByFace, out string? failureDetail,
        DemandFieldIndex? precomputedIndex = null, DemandConstructionOptions? demandOptions = null)
    {
        reconciledByFace = null; clippedVertsByFace = null; clippedTrisByFace = null;
        preservedByFace = null; tiltedByFace = null; secondaryAmpByFace = null;
        blendedSummariesByFace = null; edgeCumSByEdge = null; canonicalSegsByFace = null;
        DemandFieldIndex? sharedIndex = precomputedIndex ?? PlanarDemandWholePilot.TryCreateSolveFieldIndex(field, height);
        DemandConstructionOptions baseDemandOpts = demandOptions ?? DemandConstructionOptions.Default;
        var motifCache = new CanonicalPeriodicMotifCache();
        var bounds = new MultiFacePlanarBounds(aMins, aMaxs, bMins, bMaxs);
        var probeSpec = new PeriodicDensityProbeSpec(field.ProcessedTexture, placement, neutral, height, allowanceModelUnits, baseDemandOpts, sharedIndex, motifCache, EnablePostDrainSubCellPolish: true);
        var solveSpec = new MultiFacePlanarSolveSpec(topology, placement, field, neutral, height, allowanceModelUnits, absoluteTolerance, maxTotalTriangles, mappings, bounds, sharedIndex, baseDemandOpts, motifCache);
        if (!TryInitializeMultiFacePlanarBudget(in probeSpec, topology.Faces.Length, bounds, out WholeItemTriangleBudget? budget, out failureDetail) ||
            budget is null ||
            !TryConstructMultiFaceWithBudget(in solveSpec, budget, out MultiFacePlanarConstructedData? c, out failureDetail) ||
            c is null)
        {
            return false;
        }

        reconciledByFace = c.ReconciledByFace; clippedVertsByFace = c.ClippedVertsByFace; clippedTrisByFace = c.ClippedTrisByFace;
        preservedByFace = c.PreservedByFace; tiltedByFace = c.TiltedByFace; secondaryAmpByFace = c.SecondaryAmpByFace;
        blendedSummariesByFace = c.BlendedSummariesByFace; edgeCumSByEdge = c.EdgeCumSByEdge; canonicalSegsByFace = c.CanonicalSegsByFace;
        return true;
    }

    private static bool TryConstructMultiFaceWithBudget(
        in MultiFacePlanarSolveSpec spec,
        WholeItemTriangleBudget budget,
        out MultiFacePlanarConstructedData? constructed,
        out string? failureDetail)
    {
        constructed = null;
        try
        {
            if (!TryBuildMultiFaceRawDemandAndEdgePlans(in spec, budget, out MultiFacePhase1RawPlan phase1, out failureDetail))
            {
                return false;
            }

            return TryClipCommitAndRefineMultiFace(in spec, budget, in phase1, out constructed, out failureDetail);
        }
        finally
        {
            budget.ReleaseAllRawWorkspace();
        }
    }

    private static bool TryBuildMultiFaceRawDemandAndEdgePlans(
        in MultiFacePlanarSolveSpec spec,
        WholeItemTriangleBudget budget,
        out MultiFacePhase1RawPlan phase1,
        out string? failureDetail)
    {
        phase1 = default;
        failureDetail = null;
        int faceCount = spec.Topology.Faces.Length;
        CanonicalPeriodicMotifCache motifCache = spec.MotifCache;
        var reconciledArr = new ReconciledDemandResult[faceCount];
        var demandUvsByFace = new (double X, double Y)[faceCount][];
        var demandTrisByFace = new (int A, int B, int C)[faceCount][];

        for (int fi = 0; fi < faceCount; fi++)
        {
            if (!budget.TryBeginFaceRawWorkspace(fi, spec.BaseDemandOptions, out ScopedFaceDemandReservation resv, out failureDetail))
            {
                return false;
            }

            ReconciledDemandResult reconciled = RegionMeshReconciler.ConstructPlanarBox(
                spec.Field.ProcessedTexture, spec.Placement, spec.Neutral, spec.Height, spec.AllowanceModelUnits,
                spec.Bounds.AMins[fi], spec.Bounds.AMaxs[fi], spec.Bounds.BMins[fi], spec.Bounds.BMaxs[fi],
                options: resv.DemandOptions, directionalOptions: resv.DirectionalOptions,
                precomputedIndex: spec.SharedIndex, canonicalMotifCache: motifCache, enablePostDrainSubCellPolish: true);
            budget.NoteFaceDemandOutcome(reconciled, spec.BaseDemandOptions, resv.DemandOptions);
            if (!budget.TryCommitFaceRawWorkspace(fi, reconciled.Mesh.Vertices.Count, reconciled.Mesh.Triangles.Count, out failureDetail))
            {
                return false;
            }

            reconciledArr[fi] = RegionMeshReconciler.StripGeometryKeepMetrics(reconciled);
            if (!AlignedPlaneMapping.TryProjectDemandMeshToSurfaceUv(
                    spec.Placement, spec.Topology.Faces[fi].Domain, spec.Mappings[fi],
                    reconciled.Mesh.Vertices, reconciled.Mesh.Triangles,
                    out (double X, double Y)[] uvCoords, out (int A, int B, int C)[] tris))
            {
                failureDetail = "Multi-face planar G2 demand construction could not project onto a source face plane.";
                return false;
            }

            demandUvsByFace[fi] = uvCoords;
            demandTrisByFace[fi] = tris;
        }

        if (!PlanarEdgeStationPlanner.TryBuildCanonicalEdgeStationPlans(spec.Topology, demandUvsByFace, demandTrisByFace, out CanonicalEdgeStationPlan[] edgePlans))
        {
            failureDetail = "Multi-face planar canonical edge station planning failed.";
            return false;
        }

        var edgeCumS = new double[spec.Topology.Edges.Length][];
        for (int ei = 0; ei < edgePlans.Length; ei++)
        {
            edgeCumS[ei] = edgePlans[ei].BaseCumS;
        }

        phase1 = new MultiFacePhase1RawPlan(reconciledArr, demandUvsByFace, demandTrisByFace, edgePlans, edgeCumS);
        return true;
    }

    private static bool TryClipCommitAndRefineMultiFace(
        in MultiFacePlanarSolveSpec spec, WholeItemTriangleBudget budget, in MultiFacePhase1RawPlan phase1,
        out MultiFacePlanarConstructedData? constructed, out string? failureDetail)
    {
        constructed = null; failureDetail = null;
        int faceCount = spec.Topology.Faces.Length;
        var vertsArr = new List<(Point3d P0, Point2d SurfaceUv)>[faceCount];
        var trisArr = new List<(int A, int B, int C)>[faceCount];
        var preservedArr = new List<bool>[faceCount];
        var tiltedArr = new List<TiltedTriangleAssessment>?[faceCount];
        var segsByFace = new Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg>[faceCount];
        var secAmpArr = new double[faceCount];
        var blendedArr = new BlendedRefinementSummary?[faceCount];

        for (int fi = 0; fi < faceCount; fi++)
        {
            PlanarBrepFaceTopology face = spec.Topology.Faces[fi];
            if (!PlanarEdgeStationPlanner.TryBuildFaceCanonicalLoops(face, spec.Mappings[fi], spec.Topology.Edges, phase1.EdgePlans,
                    out PlanarDomainClipper.CanonicalTrimLoop outerLoop, out List<PlanarDomainClipper.CanonicalTrimLoop> holeLoops))
            {
                failureDetail = "Multi-face planar boundary loop assembly failed.";
                return false;
            }

            bool clippedOk = PlanarDomainClipper.TryClipPlanarCanonical(
                face.Domain, spec.Mappings[fi], spec.Topology.Edges, phase1.EdgeCumS, outerLoop, holeLoops,
                phase1.DemandUvsByFace[fi], phase1.DemandTrisByFace[fi],
                out List<(Point3d P0, Point2d SurfaceUv)> workingVertices, out List<(int A, int B, int C)> rawTriangles,
                out byte[] boundaryMasks, out HashSet<(int Lo, int Hi)> boundaryEdges, out List<Point3d?> exactWorldPositions,
                out Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> canonicalSegments, out List<bool> rawPreserved);
            phase1.DemandUvsByFace[fi] = null!; phase1.DemandTrisByFace[fi] = null!;
            budget.ReleaseFaceRawWorkspace(fi);
            if (!clippedOk) { failureDetail = $"Face {fi}: TryClipPlanarCanonical returned false."; return false; }

            var outVertices = new List<(Point3d P0, Point2d SurfaceUv)>();
            var outTriangles = new List<(int A, int B, int C)>();
            var outPreserved = new List<bool>();
            if (!PlanarDomainClipper.FinalizePlanarClippedMesh(face.Domain, workingVertices, rawTriangles, boundaryMasks, boundaryEdges,
                    exactWorldPositions, canonicalSegments, outVertices, outTriangles, rawPreserved, outPreserved))
            {
                failureDetail = $"Face {fi}: FinalizePlanarClippedMesh returned false.";
                return false;
            }

            if (!budget.TryCommitFaceTriangles(outTriangles.Count, faceCount - 1 - fi, out failureDetail))
            {
                return false;
            }

            double secAmp = AlignedPlaneMapping.ComputeSecondaryAmplitudeMm(spec.Mappings[fi], spec.Field.ProcessedTexture, spec.Height);
            secAmpArr[fi] = secAmp;
            if (secAmp > AlignedPlaneMapping.SecondaryNegligibleAmplitudeMm)
            {
                if (!TryRefineTiltedMultiFace(in spec, budget, (fi, phase1.EdgeCumS, outVertices, outTriangles, outPreserved, canonicalSegments),
                        out (BlendedRefinementSummary? Summary, List<TiltedTriangleAssessment>? Assessments) tiltedOut, out failureDetail))
                {
                    return false;
                }

                (blendedArr[fi], tiltedArr[fi]) = tiltedOut;
            }

            vertsArr[fi] = outVertices;
            trisArr[fi] = outTriangles;
            preservedArr[fi] = outPreserved;
            segsByFace[fi] = canonicalSegments;
        }

        if (!PlanarCreaseStationSynchronizer.TrySynchronizeSharedEdgeStationsCore(spec.Topology, spec.Mappings, vertsArr, trisArr, segsByFace, preservedArr, tiltedArr))
        {
            failureDetail = "Multi-face planar shared-edge conformal synchronization failed.";
            return false;
        }

        constructed = new MultiFacePlanarConstructedData(
            phase1.ReconciledByFace, vertsArr, trisArr, preservedArr, tiltedArr, secAmpArr, blendedArr, phase1.EdgeCumS, segsByFace);
        return true;
    }

    private static bool TryRefineTiltedMultiFace(
        in MultiFacePlanarSolveSpec spec, WholeItemTriangleBudget budget,
        (int FaceIdx, double[][] EdgeCumS, List<(Point3d P0, Point2d SurfaceUv)> Verts, List<(int A, int B, int C)> Tris, List<bool> Preserved, Dictionary<(int Lo, int Hi), CanonicalBoundaryEdgeSeg> Segs) ctx,
        out (BlendedRefinementSummary? Summary, List<TiltedTriangleAssessment>? Assessments) result, out string? failureDetail)
    {
        result = default; failureDetail = null;
        int fi = ctx.FaceIdx, preTilted = ctx.Tris.Count;
        int faceCap = budget.ComputeTiltedFaceTriangleCap(preTilted, spec.Topology.Faces.Length - fi, spec.MaxTotalTriangles);
        if (!TiltedPlanarMeshRefiner.TryRefineTiltedMeshToBlendedAllowanceCore(
                spec.Placement, spec.Topology.Faces[fi].Domain, spec.Field, spec.Neutral, spec.Height, spec.AllowanceModelUnits,
                spec.AbsoluteTolerance, ctx.Verts, ctx.Tris, faceCap, out BlendedRefinementSummary summary,
                out List<TiltedTriangleAssessment> assessments, ctx.Preserved, ctx.Segs,
                spec.Mappings[fi], spec.Topology.Edges, ctx.EdgeCumS, precomputedIndex: spec.SharedIndex) ||
            !budget.TryAdjustCommittedTriangles(ctx.Tris.Count - preTilted, out failureDetail))
        {
            failureDetail ??= "Multi-face tilted planar 3-chart blended refinement could not evaluate the SpatialProjection field.";
            return false;
        }

        budget.NoteTiltedFaceOutcome(summary.UncertifiedTriangleCount, ctx.Tris.Count, faceCap);
        result = (summary, assessments);
        return true;
    }

    private static bool TryInitializeMultiFacePlanarBudget(
        in PeriodicDensityProbeSpec probeSpec,
        int faceCount,
        MultiFacePlanarBounds bounds,
        out WholeItemTriangleBudget? budget,
        out string? failureDetail)
    {
        if (!WholeItemTriangleBudget.TryCreate(
                faceCount, WholeItemTriangleBudget.DefaultWholeItemMaxTriangles, out budget, out failureDetail) ||
            budget is null)
        {
            return false;
        }

        for (int fi = 0; fi < faceCount; fi++)
        {
            if (!budget.TryRegisterFaceTileBounds(
                    probeSpec.Placement, (bounds.AMins[fi], bounds.AMaxs[fi], bounds.BMins[fi], bounds.BMaxs[fi]), out failureDetail))
            {
                return false;
            }
        }

        return budget.TryConfigurePeriodicTileDensity(in probeSpec, out _, out failureDetail);
    }

    private static bool TryComputeFaceTopologyProjectionBounds(
        in SpatialProjectionPlacement placement,
        in PlanarBrepFaceTopology face,
        PlanarBrepEdgeInfo[] edges,
        in AlignedPlaneMapping mapping,
        out double aMin,
        out double aMax,
        out double bMin,
        out double bMax)
    {
        aMin = double.PositiveInfinity;
        aMax = double.NegativeInfinity;
        bMin = double.PositiveInfinity;
        bMax = double.NegativeInfinity;

        for (int li = 0; li < face.Loops.Length; li++)
        {
            PlanarBrepLoop loop = face.Loops[li];
            for (int ti = 0; ti < loop.Trims.Length; ti++)
            {
                Point3d[] pts = edges[loop.Trims[ti].EdgeIndex].BasePoints3d;
                for (int pi = 0; pi < pts.Length; pi++)
                {
                    (double a, double b) = mapping.WorldToProjectionPlane(placement, pts[pi]);
                    if (!double.IsFinite(a) || !double.IsFinite(b))
                    {
                        return false;
                    }

                    if (a < aMin) aMin = a;
                    if (a > aMax) aMax = a;
                    if (b < bMin) bMin = b;
                    if (b > bMax) bMax = b;
                }
            }
        }

        return double.IsFinite(aMin) && double.IsFinite(aMax) && aMax > aMin &&
               double.IsFinite(bMin) && double.IsFinite(bMax) && bMax > bMin;
    }

}
