using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.InteropServices;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Canonical thin facade for W3/W4/W5 displacement quality, resource admission and planning contracts.</summary>
internal static class DisplaceQuality
{
    internal readonly struct CoveragePoint
    {
        internal CoveragePoint(
            double lambdaA,
            double lambdaB,
            double lambdaC,
            Point3d sourcePoint,
            Point3d mappingPoint,
            Vector3d rawNormal,
            Vector3d localNormal,
            Vector3d localRawNormal,
            SpatialProjectionCoordinates coordinates,
            SpatialProjectionCoordinates coverageCoordinates)
        {
            LambdaA = lambdaA;
            LambdaB = lambdaB;
            LambdaC = lambdaC;
            SourcePoint = sourcePoint;
            MappingPoint = mappingPoint;
            RawNormal = rawNormal;
            LocalNormal = localNormal;
            LocalRawNormal = localRawNormal;
            Coordinates = coordinates;
            CoverageCoordinates = coverageCoordinates;
        }

        internal double LambdaA { get; }
        internal double LambdaB { get; }
        internal double LambdaC { get; }
        internal Point3d SourcePoint { get; }
        internal Point3d MappingPoint { get; }
        internal Vector3d RawNormal { get; }
        internal Vector3d LocalNormal { get; }
        internal Vector3d LocalRawNormal { get; }

        /// <summary>The production projection of this point, with its own normal's sign; used for observations.</summary>
        internal SpatialProjectionCoordinates Coordinates { get; }

        /// <summary>The chart of this clipped region's fixed branch; used for every cell polygon and interval.</summary>
        internal SpatialProjectionCoordinates CoverageCoordinates { get; }

        internal CoveragePoint WithCoverageCoordinates(SpatialProjectionCoordinates coverageCoordinates) =>
            new(
                LambdaA, LambdaB, LambdaC, SourcePoint, MappingPoint, RawNormal,
                LocalNormal, LocalRawNormal, Coordinates, coverageCoordinates);
    }

    /// <summary>
    /// Frozen dimensionless near-singular UV threshold for <c>sigma_min(U)/sigma_max(U)</c>. Below this the
    /// double-precision Gram/eigenvalue route can no longer resolve the condition ratio or the mapped
    /// footprint, so the estimator fails closed. It is scale-invariant, not a document tolerance or user knob.
    /// The value is receipt-backed by the bounded G2 ill-conditioning/uniform-scale sweep against an
    /// independent higher-precision reference; see <c>DisplaceQualityHostChecks.py</c>.
    /// </summary>
    internal const double UvConditionMin = 1.0e-5;

    /// <summary>
    /// One quarter of the 1 GiB native admission headroom bounds Local's pre-mutation projected managed payload.
    /// ProjectedCost does not account for the complete live job object: native/runtime allocations and other
    /// concurrent working sets remain unmodelled, so 768 MiB (three quarters) stays as their reserve. Whole
    /// source admission uses Rhino's resident Mesh memory estimate; exact W5 candidates use W4LiveSetFacts. This
    /// is five times the recorded 53,528,216-byte 2 mm / 100 mm-box projection, before removing the phantom
    /// TriangleUvs term; spending more of the unmeasured reserve has no supporting full-job live-set evidence.
    /// The exact candidate admission checks below remain the hard boundary; there is no fixed job-object cap.
    /// </summary>
    /// <summary>
    /// The planning envelope is measured from the machine's free physical memory, not from a GC heap allowance and not
    /// from a fixed host cap. The owned-host launcher installs no job-object memory limit, so a hardcoded 2 GiB figure
    /// would budget against a constraint that no longer exists; <c>TotalAvailableMemoryBytes</c> is the collector's own
    /// allowance, which is not the memory Rhino's native allocations can actually take. Half of the free physical
    /// memory leaves room for the native Mesh beside the managed heap, and the 1 GiB floor keeps a small machine from
    /// being made more permissive than the old fixed cap allowed.
    /// </summary>
    internal static readonly long NativeAdmissionHeadroomBytes =
        Math.Max(1L * 1024L * 1024L * 1024L, AvailablePhysicalMemoryBytes() / 2L);

    /// <summary>
    /// A planning band, not a product capability limit: it decides when Auto coarsens its own projection, and the exact
    /// refusal of a candidate is still governed by the projected cost against <see cref="NativeAdmissionHeadroomBytes"/>.
    /// </summary>
    internal static readonly double CostLimit = NativeAdmissionHeadroomBytes / 4.0;

    /// <summary>Free physical memory as the OS reports it, or 0 when the query is unavailable.</summary>
    internal static long AvailablePhysicalMemoryBytes()
    {
        MemoryStatusEx status = new() { Length = (uint)Marshal.SizeOf(typeof(MemoryStatusEx)) };
        if (!GlobalMemoryStatusEx(ref status))
        {
            return 0L;
        }

        return status.AvailPhys > (ulong)long.MaxValue ? long.MaxValue : (long)status.AvailPhys;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal struct MemoryStatusEx
    {
        internal uint Length;
        internal uint MemoryLoad;
        internal ulong TotalPhys;
        internal ulong AvailPhys;
        internal ulong TotalPageFile;
        internal ulong AvailPageFile;
        internal ulong TotalVirtual;
        internal ulong AvailVirtual;
        internal ulong AvailExtendedVirtual;
    }

    [DllImport("kernel32.dll", SetLastError = true)]
    internal static extern bool GlobalMemoryStatusEx(ref MemoryStatusEx buffer);

    /// <summary>The one admission envelope, readable by the native-seed gate so it adds no second budget authority.</summary>
    internal static double AdmissionCostLimit => CostLimit;

    internal const long NativePositionAndNormalBytesPerVertex = 48L;

    internal const long NativeFaceNormalBytesPerFace = 24L;

    internal const long NativeFaceRelationBytesPerFace = sizeof(int);

    internal const long NativeUvBytesPerVertex = 16L;

    internal const long NativeTriangleFaceIndexBytes = 12L;

    internal const long NativeQuadFaceIndexBytes = 16L;

    internal const long NativeTopologyIndexBytesPerElement = sizeof(int);

    internal const long SourceBirthLambdaBytesPerFace = 16L * sizeof(double);

    // Fixed reserves are deliberately separate from the declared per-case safety factor. The topology
    // reserve is sixteen 4 KiB slabs per Rhino Mesh; the candidate reserve covers managed object/array
    // headers around the exact candidate payload counted below.
    internal const long NativeMeshTopologyFixedOverheadBytes = 64L * 1024L;

    internal const long CandidateMetadataFixedOverheadBytes = 64L * 1024L;

    // Per-element candidate payload upper bounds include the current value fields and child arrays;
    // variable W7/content strings and the container references are charged separately.
    internal const long CoverageRowPayloadUpperBytes = 176L;

    internal const long CoverageWitnessPayloadUpperBytes = 96L;

    internal const long W5EdgeMarkPayloadUpperBytes = 176L;

    internal const long W5InteriorMarkPayloadUpperBytes = 160L;

    internal const long W5PlannedChildPayloadUpperBytes = 260L;

    internal const int MaxRefinementPasses = 64;

    // The predicates behind DisplaceRefinementFailure.StoragePrecisionNotQualified. The typed failure alone cannot
    // tell a bad edge parameter from an unrepresentable stored point; the build trace names the one hit, and each
    // name states the condition that check actually tests.
    internal const string BuildFailureEdgeParameterNotRepresentable = "EdgeMarkParameterNotRepresentable";
    internal const string BuildFailureEdgeGeometryNotFinite = "EdgeMarkEdgeGeometryNotFinite";
    internal const string BuildFailureEdgeSourcePlacementNotProven = "EdgeMarkSourcePlacementNotProven";
    internal const string BuildFailureEdgeStorageNotQualified = "EdgeMarkStorageNotQualified";
    internal const string BuildFailureInteriorBarycentricNotRepresentable = "InteriorMarkBarycentricNotRepresentable";
    internal const string BuildFailureInteriorSourcePlacementNotProven = "InteriorMarkSourcePlacementNotProven";
    internal const string BuildFailureInteriorStorageNotQualified = "InteriorMarkStorageNotQualified";
    internal const string BuildFailureTextureCoordinatesNotQualified = "TextureCoordinatesNotQualified";


    /// <summary>Maximum corners of one original prepared face; the birth lambda stride.</summary>
    internal const int LambdaStride = 4;

    /// <summary>Components stored per birth lambda (a triangle leaves its fourth component zero).</summary>
    internal const int LambdaComponents = 4;

    /// <summary>Number of concurrently live processed texture buffers used in the projection floor.</summary>
    internal const double LiveTextureCopies = 2.0;


    internal sealed class CoarseCoverageRangeCache
    {
        private const long RetainedArrayByteLimit = 64L * 1024L * 1024L;
        private const long ArrayHeaderBytes = 24L;
        private readonly SpatialProjectionField _processedField;
        private readonly int _width;
        private readonly int _height;
        private readonly double _chartUAllowance;
        private readonly double _chartVAllowance;
        private double[]? _processedSamples;
        private double[]? _minimums;
        private double[]? _maximums;
        private int _rangeWidth;
        private int _rangeHeight;
        private long _preprocessingSampleReads;
        private bool _sampleBuildAttempted;

        public CoarseCoverageRangeCache(
            SpatialProjectionField processedField,
            int width,
            int height,
            double chartUAllowance,
            double chartVAllowance)
        {
            _processedField = processedField;
            _width = width;
            _height = height;
            _chartUAllowance = chartUAllowance;
            _chartVAllowance = chartVAllowance;
        }

        public long RetainedBytes =>
            ArrayBytes(_processedSamples) + ArrayBytes(_minimums) + ArrayBytes(_maximums);

        public long PreprocessingSampleReads => _preprocessingSampleReads;

        private static long ArrayBytes(double[]? values) => values is null
            ? 0L
            : checked((values.LongLength * sizeof(double)) + ArrayHeaderBytes);

        public bool TryGet(
            int coarseWidth,
            int coarseHeight,
            out double[] minimums,
            out double[] maximums)
        {
            minimums = Array.Empty<double>();
            maximums = Array.Empty<double>();
            if (coarseWidth <= 0 || coarseHeight <= 0 ||
                coarseWidth > Array.MaxLength / coarseHeight ||
                _width <= 0 || _height <= 0 || _width > Array.MaxLength / _height)
            {
                return false;
            }

            long processedSampleCount = (long)_width * _height;
            long rangeCount = (long)coarseWidth * coarseHeight;
            long requestedArrayBytes;
            try
            {
                requestedArrayBytes = checked(
                    ((processedSampleCount + (2L * rangeCount)) * sizeof(double)) +
                    (3L * ArrayHeaderBytes));
            }
            catch (OverflowException)
            {
                return false;
            }

            if (requestedArrayBytes > RetainedArrayByteLimit)
            {
                return false;
            }

            if (_rangeWidth != coarseWidth || _rangeHeight != coarseHeight)
            {
                _minimums = null;
                _maximums = null;
                _rangeWidth = 0;
                _rangeHeight = 0;
            }

            if (_minimums is null || _maximums is null)
            {
                try
                {
                    if (!_sampleBuildAttempted)
                    {
                        _sampleBuildAttempted = true;
                        if (!DisplacePartitionMath.TryBuildProcessedCoverageSamples(
                                _processedField, _width, _height,
                                ref _preprocessingSampleReads, out _processedSamples))
                        {
                            return false;
                        }
                    }

                    if (_processedSamples is null ||
                        !DisplacePartitionMath.TryBuildCoarseCoverageRanges(_processedSamples, _width, _height,
                            coarseWidth, coarseHeight, _chartUAllowance, _chartVAllowance,
                            ref _preprocessingSampleReads,
                            out double[] builtMinimums, out double[] builtMaximums))
                    {
                        return false;
                    }

                    _minimums = builtMinimums;
                    _maximums = builtMaximums;
                    _rangeWidth = coarseWidth;
                    _rangeHeight = coarseHeight;
                }
                catch (OverflowException)
                {
                    return false;
                }
            }

            minimums = _minimums;
            maximums = _maximums;
            return true;
        }
    }

    /// <summary>
    /// Classifies a planning refusal (an unproven child-domain coverage on a trialled facet) against the accepted demand
    /// regions and the current exclusion set. The caller performs the isolation, so this only decides and stays provable
    /// without a host Mesh. Zero or two owners, or an unresolvable identity, return Stop rather than invent an owner.
    /// </summary>
    internal static DisplaceDemandPolicy.PlanningRefusalAction DecidePlanningRefusal(
        IReadOnlyList<(W5FacetKey Key, int[] Region, string? ExclusionKey)> acceptedDemandRegions,
        W5FacetKey? refusedFacet,
        HashSet<string> excludedDemands,
        int isolationCount,
        int isolationLimit,
        out (W5FacetKey Key, string? ExclusionKey)? owner)
    {
        owner = refusedFacet is W5FacetKey facet
            ? DisplaceDemandPolicy.FindAcceptedDemandOwner(acceptedDemandRegions, facet.FaceIndex)
            : null;
        if (owner is not { } demand || string.IsNullOrEmpty(demand.ExclusionKey))
        {
            return DisplaceDemandPolicy.PlanningRefusalAction.Stop;
        }

        if (DisplaceDemandPolicy.IsDemandExcluded(excludedDemands, demand.ExclusionKey))
        {
            return DisplaceDemandPolicy.PlanningRefusalAction.Repeat;
        }

        return isolationLimit >= 0 && isolationCount >= isolationLimit
            ? DisplaceDemandPolicy.PlanningRefusalAction.Exhausted
            : DisplaceDemandPolicy.PlanningRefusalAction.Isolate;
    }

    internal static DisplaceQualityGuardResult EvaluateGuard(
        Mesh currentMesh,
        double? requestedEdge,
        bool auto,
        DisplaceQualityScope scope,
        double fixedFloorBytes = 0.0)
    {
        if (currentMesh is null || !currentMesh.IsValid)
        {
            return new DisplaceQualityGuardResult(
                DisplaceQualityGuardState.BaseTopologyBlocked, requestedEdge, null, null, null,
                blockReason: DisplaceQualityBlockReason.InvalidMesh);
        }

        if (!double.IsFinite(fixedFloorBytes) || fixedFloorBytes < 0.0)
        {
            return new DisplaceQualityGuardResult(
                DisplaceQualityGuardState.BaseTopologyBlocked, requestedEdge, null, null, null,
                blockReason: DisplaceQualityBlockReason.InternalContractViolation);
        }

        if (!DisplaceFacetMetrics.TryMaxSurfaceEdge(currentMesh, out var currentMaxEdge))
        {
            return new DisplaceQualityGuardResult(
                DisplaceQualityGuardState.BaseTopologyBlocked, requestedEdge, null, null, null,
                blockReason: DisplaceQualityBlockReason.UnmeasurableEdge);
        }

        if (scope == DisplaceQualityScope.Local)
        {
            return DisplaceBirthSeeding.EvaluateLocalGuard(currentMesh, currentMaxEdge, requestedEdge, auto, fixedFloorBytes);
        }

        if (scope != DisplaceQualityScope.Whole)
        {
            return new DisplaceQualityGuardResult(
                DisplaceQualityGuardState.BaseTopologyBlocked, requestedEdge, null, null, null,
                blockReason: DisplaceQualityBlockReason.InvalidRequest);
        }

        return DisplaceBirthSeeding.EvaluateResidentMeshGuard(
            currentMaxEdge, currentMesh.MemoryEstimate(), requestedEdge, auto, scope, fixedFloorBytes);
    }

    internal readonly struct RefinedCounts
    {
        internal RefinedCounts(double faces, double vertices, double topologyVertices, double topologyEdges, double corners)
        {
            Faces = faces;
            Vertices = vertices;
            TopologyVertices = topologyVertices;
            TopologyEdges = topologyEdges;
            Corners = corners;
        }

        internal double Faces { get; }

        internal double Vertices { get; }

        internal double TopologyVertices { get; }

        internal double TopologyEdges { get; }

        internal double Corners { get; }
    }

    // ---- Thin reflection & external-caller forwarders ----
    internal static DisplaceAccuracyReport CreateAccuracyReport( Mesh mesh, DisplaceSpatialFeatureResult coverage, string? limitation) => DisplaceReportingAndFacets.CreateAccuracyReport(mesh, coverage, limitation);
    internal static string DescribeDropLedger(Dictionary<string, int> dropLedger) => DisplaceReportingAndFacets.DescribeDropLedger(dropLedger);
    internal static DisplaceFinalMeshErrorReport DescribeFinalMeshError( Mesh sourceMesh, Mesh finalMesh, AutoSpatialMappingDefinition spatial, TextureField decodedField, SpatialProjectionField processedField, TextureNeutral neutral, double height, double documentTolerance, string? contentIdentity, string modelUnits) => DisplaceReportingAndFacets.DescribeFinalMeshError(sourceMesh, finalMesh, spatial, decodedField, processedField, neutral, height, documentTolerance, contentIdentity, modelUnits);
    internal static string? DescribeProductionResolution( double productionTargetEdge, double? actualMaximumEdge, string modelUnits, bool fromRequestedEdge = false) => DisplacePartitionMath.DescribeProductionResolution(productionTargetEdge, actualMaximumEdge, modelUnits, fromRequestedEdge);
    internal static DisplaceTargetEdgeEstimate EstimateTargetEdge(Mesh mesh, int textureWidth, int textureHeight) => DisplaceFeatureAnalysis.EstimateTargetEdge(mesh, textureWidth, textureHeight);
    internal static DisplaceTargetEdgeEstimate EstimateTargetEdgeSpatial( Mesh mesh, AutoSpatialMappingDefinition spatial, int textureWidth, int textureHeight) => DisplaceFeatureAnalysis.EstimateTargetEdgeSpatial(mesh, spatial, textureWidth, textureHeight);
    internal static double ProductionTargetEdge( double periodU, double periodV, int textureWidth, int textureHeight, double? requestedEdge) => DisplacePartitionMath.ProductionTargetEdge(periodU, periodV, textureWidth, textureHeight, requestedEdge);
    internal static double ProjectedCost(Mesh currentMesh, double edge, DisplaceQualityScope scope, double fixedFloorBytes = 0.0) => DisplaceBirthSeeding.ProjectedCost(currentMesh, edge, scope, fixedFloorBytes);
    internal static DisplaceRefinementResult Refine( Mesh workingMesh, AutoSpatialMappingDefinition? spatial, TextureField? decodedField, SpatialProjectionField? processedField, TextureNeutral neutral, double height, double documentTolerance, double numericalMargin, long testOnlyCoverageWorkLimit = 0, long testOnlyPlanningWorkLimit = 0, string? contentIdentity = null, BrepSourceEvaluationMap? sourceMap = null, DisplaceQualityScope scope = DisplaceQualityScope.Whole, double? requestedMaximumEdge = null, PreparedGeometryItem? sourcePrepared = null, double? autoFaceBudget = null) => DisplaceRefineOrchestrator.Refine(workingMesh, spatial, decodedField, processedField, neutral, height, documentTolerance, numericalMargin, testOnlyCoverageWorkLimit, testOnlyPlanningWorkLimit, contentIdentity, sourceMap, scope, requestedMaximumEdge, sourcePrepared, autoFaceBudget);
    internal static bool TryComputeSpatialNumericalMargin( Mesh preparedMesh, AutoSpatialMappingDefinition spatial, TextureField decodedField, double height, double documentAbsoluteTolerance, out double numericalMargin, out string dominantTerm, out double dominantTermValue) => DisplaceSpatialFrames.TryComputeSpatialNumericalMargin(preparedMesh, spatial, decodedField, height, documentAbsoluteTolerance, out numericalMargin, out dominantTerm, out dominantTermValue);
    internal static bool TryGetMaximumSurfaceEdge(Mesh mesh, out double maxEdge) => DisplaceFacetMetrics.TryGetMaximumSurfaceEdge(mesh, out maxEdge);
    internal static bool TryGetSpatialFrames( Mesh source, out int[] vertexGroups, out Point3d[] positions, out double[] angleTotals, out Vector3d[] weightedNormals) => DisplaceSpatialFrames.TryGetSpatialFrames(source, out vertexGroups, out positions, out angleTotals, out weightedNormals);
    internal static DisplaceQualityGuardResult EvaluateResidentMeshGuard( double currentMaxEdge, long residentMemoryBytes, double? requestedEdge, bool auto, DisplaceQualityScope scope, double fixedFloorBytes = 0.0) => DisplaceBirthSeeding.EvaluateResidentMeshGuard(currentMaxEdge, residentMemoryBytes, requestedEdge, auto, scope, fixedFloorBytes);
    internal static DisplaceSpatialFeatureResult CertifySpatialCoverage( Mesh preparedMesh, AutoSpatialMappingDefinition spatial, TextureField decodedField, SpatialProjectionField processedField, TextureNeutral neutral, double height, double documentAbsoluteTolerance, double numericalMargin, long testOnlyWorkLimit, string? contentIdentity, double? requestedMaximumEdge = null, Dictionary<string, int>? dropLedger = null) => DisplaceCoverageCertification.CertifySpatialCoverage(preparedMesh, spatial, decodedField, processedField, neutral, height, documentAbsoluteTolerance, numericalMargin, testOnlyWorkLimit, contentIdentity, requestedMaximumEdge, dropLedger);
    internal static bool TryBoundTriangle( int faceIndex, string facetIdentity, string contentIdentity, Point3d a, Point3d b, Point3d c, Point3d mapA, Point3d mapB, Point3d mapC, Vector3d normalA, Vector3d normalB, Vector3d normalC, double targetA, double targetB, double targetC, AutoSpatialMappingDefinition spatial, SpatialProjectionField processedField, TextureNeutral neutral, double height, int width, int textureHeight, double threshold, double numericalMargin, long testOnlyWorkLimit, ref long cellsVisited, ref long candidateCellCount, out DisplaceSpatialFeatureResult.CoverageRow? row, out int positiveClippedPolygonVertexCount, out int negativeClippedPolygonVertexCount, out bool workLimitReached, out string? failure, CoarseCoverageRangeCache? coarseCoverageRangeCache = null, Dictionary<string, int>? dropLedger = null) => DisplaceTriangleBoundSolver.TryBoundTriangle(faceIndex, facetIdentity, contentIdentity, a, b, c, mapA, mapB, mapC, normalA, normalB, normalC, targetA, targetB, targetC, spatial, processedField, neutral, height, width, textureHeight, threshold, numericalMargin, testOnlyWorkLimit, ref cellsVisited, ref candidateCellCount, out row, out positiveClippedPolygonVertexCount, out negativeClippedPolygonVertexCount, out workLimitReached, out failure, coarseCoverageRangeCache, dropLedger);
    internal static bool TryComputeNormalPowerWeightIntervals( double[] minimumQ, double[] maximumQ, double minimumNormalProjection, out double[] minimumWeights, out double[] maximumWeights, out string? failure) => DisplaceSpatialFrames.TryComputeNormalPowerWeightIntervals(minimumQ, maximumQ, minimumNormalProjection, out minimumWeights, out maximumWeights, out failure);
    internal static DisplaceSpatialFeatureResult AnalyzeSpatialFeatures( Mesh preparedMesh, AutoSpatialMappingDefinition spatial, SpatialProjectionField processedField, TextureNeutral neutral, double height, double documentAbsoluteTolerance) => DisplaceFeatureAnalysis.AnalyzeSpatialFeatures(preparedMesh, spatial, processedField, neutral, height, documentAbsoluteTolerance);
    internal static string? BarycentricPartitionAreaFailure(CoveragePoint[] vertices, int count) => DisplacePartitionMath.BarycentricPartitionAreaFailure(vertices, count);
    internal static BigInteger BarycentricPartitionSignedTwiceArea(CoveragePoint[] vertices, int count) => DisplacePartitionMath.BarycentricPartitionSignedTwiceArea(vertices, count);
    internal static int CoverageDimension(double period, double meshTargetEdge, int sampleCount) => DisplacePartitionMath.CoverageDimension(period, meshTargetEdge, sampleCount);
    internal static bool SpatialPixelPhase(SpatialProjectionCoordinates coordinates, DisplaceFacetMetrics.SpatialProjectionAxis axis, int textureWidth, int textureHeight, out Vector2d phase) => DisplaceFacetMetrics.SpatialPixelPhase(coordinates, axis, textureWidth, textureHeight, out phase);
    internal static bool TryPlanNextPass(PreparedGeometryItem? sourcePrepared, Mesh originalPreparedMesh, Mesh currentUndisplacedMesh, W5RefinementBirth? currentBirth, W5NativeLineage? currentNativeLineage, BrepSourceEvaluationMap? originalSourceMap, DisplaceSpatialFeatureResult features, AutoSpatialMappingDefinition spatial, TextureField decodedField, SpatialProjectionField processedField, TextureNeutral neutral, double height, double documentTolerance, double numericalMargin, long testOnlyPlanningWorkLimit, HashSet<string> excludedDemands, W5PlanningDiagnostic diagnostic, double? requestedMaximumEdge, bool manualTargetEdgeRequest, Dictionary<string, int>? dropLedger, out IReadOnlyList<(W5FacetKey Key, int[] Region, string? ExclusionKey)> acceptedRegions, out W5FacetKey? refusedPlanningFacet, out W5PassCandidate? candidate, out W5PlanningFailure failure) => DisplaceNextPassPlanner.TryPlanNextPass(sourcePrepared, originalPreparedMesh, currentUndisplacedMesh, currentBirth, currentNativeLineage, originalSourceMap, features, spatial, decodedField, processedField, neutral, height, documentTolerance, numericalMargin, testOnlyPlanningWorkLimit, excludedDemands, diagnostic, requestedMaximumEdge, manualTargetEdgeRequest, dropLedger, out acceptedRegions, out refusedPlanningFacet, out candidate, out failure);
    internal static bool TryEvaluateFacetTrial( Mesh mesh, TextureField decodedField, int faceIndex, string facetIdentity, DisplaceSpatialFeatureResult.CoverageRow parentRow, double[] childLambdaFlat, AutoSpatialMappingDefinition spatial, SpatialProjectionField processedField, TextureNeutral neutral, double height, double documentTolerance, double numericalMargin, long testOnlyPlanningWorkLimit, ref long cumulativeCellsVisited, ref long cumulativeCandidateCellCount, W5PlanningDiagnostic diagnostic, DisplaceSpatialFrames.SpatialFrameSnapshot? frames, CoarseCoverageRangeCache coarseCoverageRangeCache, bool manualTargetEdgeRequest, Dictionary<string, int>? dropLedger, out W5FacetTrialResult? result, out W5PlanningFailure failure, out bool childBoundRowGap) => DisplaceFacetTrial.TryEvaluateFacetTrial(mesh, decodedField, faceIndex, facetIdentity, parentRow, childLambdaFlat, spatial, processedField, neutral, height, documentTolerance, numericalMargin, testOnlyPlanningWorkLimit, ref cumulativeCellsVisited, ref cumulativeCandidateCellCount, diagnostic, frames, coarseCoverageRangeCache, manualTargetEdgeRequest, dropLedger, out result, out failure, out childBoundRowGap);
    internal static bool TryBarycentric( Point3d a, Point3d b, Point3d c, Point3d point, out double lambdaA, out double lambdaB, out double lambdaC) => DisplaceFacetTrial.TryBarycentric(a, b, c, point, out lambdaA, out lambdaB, out lambdaC);
    internal static bool TrySnapNearZeroSourceEdgeLambda( Mesh mesh, int faceIndex, double[] parentLambda, double lambdaTolerance, out int edgeOppositeCorner) => DisplaceSourceEdgeValidation.TrySnapNearZeroSourceEdgeLambda(mesh, faceIndex, parentLambda, lambdaTolerance, out edgeOppositeCorner);
    internal static bool TryProveChildDomainCoverage( double[] childLambdaFlat, double coordinateTolerance, int[]? vertexTokens, W5PlanningDiagnostic? diagnostic = null) => DisplaceChildDomainProof.TryProveChildDomainCoverage(childLambdaFlat, coordinateTolerance, vertexTokens, diagnostic);
    internal static bool TryMeasureCandidateIncidence( Mesh mesh, int[] affectedFaces, IReadOnlyList<W5PlannedChild> plannedChildren, IReadOnlyList<W5EdgeMark> edgeMarks, IReadOnlyList<W5InteriorMark> interiorMarks, Mesh originalPreparedMesh, W5RefinementBirth? currentBirth, W5NativeLineage? currentNativeLineage, BrepSourceEvaluationMap? sourceMap, double numericalMargin, out int vertexCountBefore, out int edgeCountBefore, out int faceCountBefore, out int vertexCountAfter, out int edgeCountAfter, out int faceCountAfter, out int sourceCopies, W5PlanningDiagnostic? diagnostic = null, PreparedGeometryItem? sourcePrepared = null) => DisplaceCandidateIncidence.TryMeasureCandidateIncidence(mesh, affectedFaces, plannedChildren, edgeMarks, interiorMarks, originalPreparedMesh, currentBirth, currentNativeLineage, sourceMap, numericalMargin, out vertexCountBefore, out edgeCountBefore, out faceCountBefore, out vertexCountAfter, out edgeCountAfter, out faceCountAfter, out sourceCopies, diagnostic, sourcePrepared);
    internal static bool TryBuildApprovedPass( Mesh workingMesh, W5PassCandidate candidate, W4CandidateDecision admission, PreparedGeometryItem? sourcePrepared, out Mesh? refinedMesh, out W5RefinementBirth? birth, out W5NativeLineage? nativeLineage, out DisplaceRefinementFailure failure, out W5FacetKey? failureMarkFacet, out string? failureDetail, out string? topologyTrace) => DisplaceApprovedPassBuilder.TryBuildApprovedPass(workingMesh, candidate, admission, sourcePrepared, out refinedMesh, out birth, out nativeLineage, out failure, out failureMarkFacet, out failureDetail, out topologyTrace);
    internal static bool TryValidateNativeLineage( Mesh originalPreparedMesh, Mesh currentMesh, W5NativeLineage lineage, double numericalMargin, W5PlanningDiagnostic? diagnostic = null) => DisplaceNativeLineageValidator.TryValidateNativeLineage(originalPreparedMesh, currentMesh, lineage, numericalMargin, diagnostic);
    internal static bool IsStoredPointQualified(Mesh mesh, int vertexIndex, Point3d expected, double numericalMargin) => DisplaceNativeLineageBuilder.IsStoredPointQualified(mesh, vertexIndex, expected, numericalMargin);
    internal static W4CandidateDecision EvaluateCandidate( W5PassCandidate? candidate, DisplaceQualityScope scope, W4LiveSetFacts? liveSet) => DisplaceResourceAdmission.EvaluateCandidate(candidate, scope, liveSet);
    internal static bool TryEstimatePhase1AdditionalLiveUpperBytes(W5PassCandidate candidate, out long bytes) => DisplaceResourceAdmission.TryEstimatePhase1AdditionalLiveUpperBytes(candidate, out bytes);
    internal static bool TryEstimatePhase3RetainedLiveUpperBytes(W5PassCandidate candidate, out long bytes) => DisplaceMemoryUpperBounds.TryEstimatePhase3RetainedLiveUpperBytes(candidate, out bytes);
    internal static bool TryEstimatePhase4AdditionalLiveUpperBytes(W5PassCandidate candidate, out long bytes) => DisplaceMemoryUpperBounds.TryEstimatePhase4AdditionalLiveUpperBytes(candidate, out bytes);
    internal static bool TryEstimateMeshUpperBytes(Mesh mesh, bool includeTextureUv, out long bytes) => DisplaceMemoryUpperBounds.TryEstimateMeshUpperBytes(mesh, includeTextureUv, out bytes);
    internal static bool TryProjectRefinedCounts(Mesh mesh, double edge, out RefinedCounts counts) => DisplaceCostModel.TryProjectRefinedCounts(mesh, edge, out counts);
    internal static double ManagedMeshCost(RefinedCounts counts) => DisplaceCostModel.ManagedMeshCost(counts);
    internal static double LocalConstructionCost(RefinedCounts counts) => DisplaceCostModel.LocalConstructionCost(counts);
    internal static bool TryFindBudgetEdge(Mesh mesh, DisplaceQualityScope scope, double fixedFloorBytes, out double budgetEdge) => DisplaceCostModel.TryFindBudgetEdge(mesh, scope, fixedFloorBytes, out budgetEdge);
    internal static bool TryPasses(Mesh mesh, double edge, out int passes) => DisplaceCostModel.TryPasses(mesh, edge, out passes);
}
