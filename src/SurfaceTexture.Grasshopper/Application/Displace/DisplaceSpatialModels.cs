using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>The one W4 request outcome after the pre-mutation guard has run.</summary>
internal enum DisplaceQualityGuardState
{
    Executable,
    AutoBudgetLimited,
    ManualBlocked,
    BaseTopologyBlocked
}

/// <summary>
/// Why the quality guard refused. The single BaseTopologyBlocked state covers an invalid Mesh, an edge or resident
/// measurement the guard cannot use, an invalid request, a caller contract violation and a real resource limit.
/// Reporting all of them as a resource limit told the user to free memory for problems memory cannot fix.
/// </summary>
internal enum DisplaceQualityBlockReason
{
    None,
    InvalidMesh,
    UnmeasurableEdge,
    InvalidRequest,
    InternalContractViolation,
    ResourceLimit,
}

/// <summary>
/// One W4 guard result. <see cref="RequestedEdge"/> is the user or Auto request; <see cref="EffectiveEdge"/>
/// is what W5 will refine toward; <see cref="BudgetEdge"/> is the smallest edge whose projected cost fits the
/// one CostLimit. Manual over-budget is <see cref="DisplaceQualityGuardState.ManualBlocked"/>; Auto may coarsen
/// to <see cref="DisplaceQualityGuardState.AutoBudgetLimited"/>; a base-topology floor overflow blocks both.
/// </summary>
internal sealed class DisplaceQualityGuardResult
{
    internal DisplaceQualityGuardResult(
        DisplaceQualityGuardState state,
        double? requestedEdge,
        double? effectiveEdge,
        double? budgetEdge,
        double? projectedCost,
        double? residentMemoryBytes = null,
        DisplaceQualityBlockReason blockReason = DisplaceQualityBlockReason.None)
    {
        State = state;
        RequestedEdge = requestedEdge;
        EffectiveEdge = effectiveEdge;
        BudgetEdge = budgetEdge;
        ProjectedCost = projectedCost;
        ResidentMemoryBytes = residentMemoryBytes;
        BlockReason = blockReason;
    }

    /// <summary>Why this result refuses; meaningful only when the state is BaseTopologyBlocked.</summary>
    internal DisplaceQualityBlockReason BlockReason { get; }

    internal DisplaceQualityGuardState State { get; }

    internal double? RequestedEdge { get; }

    internal double? EffectiveEdge { get; }

    internal double? BudgetEdge { get; }

    internal double? ProjectedCost { get; }

    internal double? ResidentMemoryBytes { get; }
}

internal enum W4CandidateState
{
    Admitted,
    Blocked,
    EstimateNotQualified
}

/// <summary>
/// Solve-local residual upper facts for phase allocations not derived from the candidate's structural arrays.
/// Null is unknown; zero is an explicit assertion that this phase has no additional live bytes.
/// </summary>
internal sealed class W4LiveSetFacts
{
    internal W4LiveSetFacts(
        W5PassCandidate candidate,
        DisplaceQualityScope scope,
        long? additionalPhase1LiveUpperBytes,
        long? additionalPhase2LiveUpperBytes,
        long? additionalPhase3LiveUpperBytes,
        long? additionalPhase4LiveUpperBytes,
        double? safetyFactor)
    {
        Candidate = candidate;
        Scope = scope;
        AdditionalPhase1LiveUpperBytes = additionalPhase1LiveUpperBytes;
        AdditionalPhase2LiveUpperBytes = additionalPhase2LiveUpperBytes;
        AdditionalPhase3LiveUpperBytes = additionalPhase3LiveUpperBytes;
        AdditionalPhase4LiveUpperBytes = additionalPhase4LiveUpperBytes;
        SafetyFactor = safetyFactor;
    }

    internal W5PassCandidate Candidate { get; }

    internal DisplaceQualityScope Scope { get; }

    internal long? AdditionalPhase1LiveUpperBytes { get; }

    internal long? AdditionalPhase2LiveUpperBytes { get; }

    internal long? AdditionalPhase3LiveUpperBytes { get; }

    internal long? AdditionalPhase4LiveUpperBytes { get; }

    internal double? SafetyFactor { get; }
}

/// <summary>One current-candidate W4 verdict, bound to the exact W5 planning pass and input snapshot.</summary>
internal sealed class W4CandidateDecision
{
    private readonly object? _planningPassIdentity;
    private readonly Mesh? _boundMesh;
    private readonly DisplaceSpatialInputBinding? _inputBinding;

    internal W4CandidateDecision(
        W4CandidateState state,
        string reason,
        W5PassCandidate? candidate,
        long? vertexCountBefore,
        long? edgeCountBefore,
        long? faceCountBefore,
        long? vertexCountAfter,
        long? edgeCountAfter,
        long? faceCountAfter,
        long? sourceCopies,
        long? phasePeakBytes,
        int? phasePeak,
        bool phasePeakQualified,
        long? birthLambdaBytes,
        long? phase1LiveUpperBytes = null,
        long? phase2LiveUpperBytes = null,
        long? phase3LiveUpperBytes = null,
        long? phase4LiveUpperBytes = null,
        double? safetyFactor = null,
        long? headroomAdjustedPeakBytes = null,
        long? currentNativeUpperBytes = null,
        long? nextNativeUpperBytes = null,
        long? candidatePayloadUpperBytes = null,
        long? nativeUvBytes = null,
        long? nativeFaceIndexBytes = null,
        long? nativeTopologyIndexBytes = null,
        long? currentFaceNormalBytes = null,
        long? nextFaceNormalBytes = null,
        long? childToSourceFaceBytes = null,
        long? parentSourceRelationCount = null,
        long? parentSourceRelationBytes = null,
        long? birthSourceUvBytes = null,
        long? birthQuadDiagonalBytes = null,
        long? birthClonePayloadBytes = null)
    {
        State = state;
        Reason = reason;
        CandidateBindingIdentity = candidate?.PlanningPassIdentity;
        CandidateContentIdentity = candidate?.ContentIdentity;
        _planningPassIdentity = candidate?.PlanningPassIdentity;
        _boundMesh = candidate?.BoundMesh;
        _inputBinding = candidate?.Coverage.InputBinding;
        VertexCountBefore = vertexCountBefore;
        EdgeCountBefore = edgeCountBefore;
        FaceCountBefore = faceCountBefore;
        VertexCountAfter = vertexCountAfter;
        EdgeCountAfter = edgeCountAfter;
        FaceCountAfter = faceCountAfter;
        SourceCopies = sourceCopies;
        PhasePeakBytes = phasePeakBytes;
        PhasePeak = phasePeak;
        PhasePeakQualified = phasePeakQualified;
        BirthLambdaBytes = birthLambdaBytes;
        Phase1LiveUpperBytes = phase1LiveUpperBytes;
        Phase2LiveUpperBytes = phase2LiveUpperBytes;
        Phase3LiveUpperBytes = phase3LiveUpperBytes;
        Phase4LiveUpperBytes = phase4LiveUpperBytes;
        SafetyFactor = safetyFactor;
        HeadroomAdjustedPeakBytes = headroomAdjustedPeakBytes;
        CurrentNativeUpperBytes = currentNativeUpperBytes;
        NextNativeUpperBytes = nextNativeUpperBytes;
        CandidatePayloadUpperBytes = candidatePayloadUpperBytes;
        NativeUvBytes = nativeUvBytes;
        NativeFaceIndexBytes = nativeFaceIndexBytes;
        NativeTopologyIndexBytes = nativeTopologyIndexBytes;
        CurrentFaceNormalBytes = currentFaceNormalBytes;
        NextFaceNormalBytes = nextFaceNormalBytes;
        ChildToSourceFaceBytes = childToSourceFaceBytes;
        ParentSourceRelationCount = parentSourceRelationCount;
        ParentSourceRelationBytes = parentSourceRelationBytes;
        BirthSourceUvBytes = birthSourceUvBytes;
        BirthQuadDiagonalBytes = birthQuadDiagonalBytes;
        BirthClonePayloadBytes = birthClonePayloadBytes;
    }

    internal W4CandidateState State { get; }

    internal string Reason { get; }

    internal object? CandidateBindingIdentity { get; }

    internal string? CandidateContentIdentity { get; }

    internal long? VertexCountBefore { get; }

    internal long? EdgeCountBefore { get; }

    internal long? FaceCountBefore { get; }

    internal long? VertexCountAfter { get; }

    internal long? EdgeCountAfter { get; }

    internal long? FaceCountAfter { get; }

    internal long? SourceCopies { get; }

    internal long? PhasePeakBytes { get; }

    internal int? PhasePeak { get; }

    internal bool PhasePeakQualified { get; }

    internal long? BirthLambdaBytes { get; }

    internal long? Phase1LiveUpperBytes { get; }

    internal long? Phase2LiveUpperBytes { get; }

    internal long? Phase3LiveUpperBytes { get; }

    internal long? Phase4LiveUpperBytes { get; }

    internal double? SafetyFactor { get; }

    internal long? HeadroomAdjustedPeakBytes { get; }

    internal long? CurrentNativeUpperBytes { get; }

    internal long? NextNativeUpperBytes { get; }

    internal long? CandidatePayloadUpperBytes { get; }

    internal long? NativeUvBytes { get; }

    internal long? NativeFaceIndexBytes { get; }

    internal long? NativeTopologyIndexBytes { get; }

    internal long? CurrentFaceNormalBytes { get; }

    internal long? NextFaceNormalBytes { get; }

    internal long? ChildToSourceFaceBytes { get; }

    internal long? ParentSourceRelationCount { get; }

    internal long? ParentSourceRelationBytes { get; }

    internal long? BirthSourceUvBytes { get; }

    internal long? BirthQuadDiagonalBytes { get; }

    internal long? BirthClonePayloadBytes { get; }

    internal bool MatchesCandidate(W5PassCandidate? candidate) =>
        candidate is not null && ReferenceEquals(_planningPassIdentity, candidate.PlanningPassIdentity) &&
        ReferenceEquals(_boundMesh, candidate.BoundMesh) &&
        ReferenceEquals(_inputBinding, candidate.Coverage.InputBinding) &&
        string.Equals(CandidateContentIdentity, candidate.ContentIdentity, StringComparison.Ordinal);
}

/// <summary>One bounded W3-A same-field witness result; an empty observation is never a coverage certificate.</summary>
internal sealed class DisplaceSpatialFeatureResult
{
    internal sealed class CoverageRow
    {
        internal CoverageRow(
            int originalFaceIndex,
            string w7FacetIdentity,
            string? contentIdentity,
            string state,
            string? reason,
            Witness? maximumWitness,
            double? maximumPolynomialResidual,
            double? lowerBound,
            double? upperBound,
            double? threshold,
            double numericalMargin,
            long candidateCellCount,
            long boundedCellCount,
            long cellsVisited,
            string? boundDetail = null,
            double? targetEdge = null)
        {
            OriginalFaceIndex = originalFaceIndex;
            W7FacetIdentity = w7FacetIdentity;
            ContentIdentity = contentIdentity;
            State = state;
            Reason = reason;
            MaximumWitness = maximumWitness;
            MaximumPolynomialResidual = maximumPolynomialResidual;
            LowerBound = lowerBound;
            UpperBound = upperBound;
            Threshold = threshold;
            NumericalMargin = numericalMargin;
            CandidateCellCount = candidateCellCount;
            BoundedCellCount = boundedCellCount;
            CellsVisited = cellsVisited;
            BoundDetail = boundDetail;
            TargetEdge = targetEdge;
        }

        internal int OriginalFaceIndex { get; }

        internal string W7FacetIdentity { get; }

        internal string? ContentIdentity { get; }

        internal string State { get; }

        internal string? Reason { get; }

        internal Witness? MaximumWitness { get; }

        internal double? MaximumPolynomialResidual { get; }

        internal double? LowerBound { get; }

        internal double? UpperBound { get; }

        internal double? Threshold { get; }

        internal double NumericalMargin { get; }

        internal long CandidateCellCount { get; }

        internal long BoundedCellCount { get; }

        internal long CellsVisited { get; }

        internal string? BoundDetail { get; }

        /// <summary>W5 planning edge hint from texture coverage or the requested bound.</summary>
        internal double? TargetEdge { get; }

        /// <summary>True when W5 also refines this facet to meet the requested final Mesh edge bound.</summary>
        internal bool RequestedEdgeDemand { get; private set; }

        /// <summary>The source-space edge midpoint used to plan a requested-edge split.</summary>
        internal Point3d? RequestedEdgeSplitPoint { get; private set; }

        /// <summary>The exact facet barycentrics for the known requested-edge midpoint.</summary>
        internal double[]? RequestedEdgeSplitLambda { get; private set; }

        /// <summary>The measured displaced length of the topology edge selected for this request.</summary>
        internal double? RequestedEdgeSplitLength { get; private set; }

        /// <summary>
        /// True when this facet already meets the production target edge, so only the measured error remains above the
        /// reporting reference. Production resolution and error measurement are separate authorities: this flag lets the
        /// certificate say "produced as far as asked" without claiming the measured error is small.
        /// </summary>
        internal bool ProductionResolutionReached { get; private set; }

        /// <summary>The facet is produced as far as the current production resolution requires. The measured residual and
        /// its bound stay on the row for reporting and no longer decide the subdivision.</summary>
        internal CoverageRow WithProductionResolutionReached(double productionEdge) =>
            new CoverageRow(
                OriginalFaceIndex, W7FacetIdentity, ContentIdentity, "COVERED", Reason, MaximumWitness,
                MaximumPolynomialResidual, LowerBound, UpperBound, Threshold, NumericalMargin,
                CandidateCellCount, BoundedCellCount, CellsVisited, BoundDetail, productionEdge)
            {
                FieldEvaluationCount = FieldEvaluationCount,
                ProductionResolutionReached = true
            };

        internal CoverageRow WithRequestedEdgeDemand(
            Point3d splitPoint,
            double[] splitLambda,
            double splitLength,
            double requestedEdge)
        {
            var row = new CoverageRow(
                OriginalFaceIndex, W7FacetIdentity, ContentIdentity, "REQUIRES_REFINEMENT", Reason,
                MaximumWitness, MaximumPolynomialResidual, LowerBound, UpperBound, Threshold,
                NumericalMargin, CandidateCellCount, BoundedCellCount, CellsVisited, BoundDetail,
                TargetEdge is double existing ? Math.Min(existing, requestedEdge) : requestedEdge)
            {
                FieldEvaluationCount = FieldEvaluationCount,
                RequestedEdgeDemand = true,
                RequestedEdgeSplitPoint = splitPoint,
                RequestedEdgeSplitLambda = splitLambda.ToArray(),
                RequestedEdgeSplitLength = splitLength
            };
            return row;
        }

        internal long FieldEvaluationCount { get; set; }
    }

    internal sealed class Witness
    {
        internal Witness(
            int originalFaceIndex,
            string w7FacetIdentity,
            string probeIdentity,
            Point3d sourceMaterialPoint,
            double triangleInterpolant,
            double targetSignedHeight,
            double residual)
        {
            OriginalFaceIndex = originalFaceIndex;
            W7FacetIdentity = w7FacetIdentity;
            ProbeIdentity = probeIdentity;
            SourceMaterialPoint = sourceMaterialPoint;
            TriangleInterpolant = triangleInterpolant;
            TargetSignedHeight = targetSignedHeight;
            Residual = residual;
        }

        internal int OriginalFaceIndex { get; }

        internal string W7FacetIdentity { get; }

        internal string ProbeIdentity { get; }

        internal Point3d SourceMaterialPoint { get; }

        internal double TriangleInterpolant { get; }

        internal double TargetSignedHeight { get; }

        internal double Residual { get; }
    }

    internal DisplaceSpatialFeatureResult(
        string state,
        string? failure,
        IReadOnlyList<Witness> witnesses,
        int examinedFacetCount,
        int unqualifiedFacetCount,
        IReadOnlyList<CoverageRow>? coverageRows = null,
        string? contentIdentity = null,
        long cellsVisited = 0,
        long candidateCellCount = 0,
        long workLimit = 0,
        DisplaceSpatialInputBinding? inputBinding = null,
        long preprocessingSampleReads = 0)
    {
        State = state;
        Failure = failure;
        Witnesses = witnesses;
        ExaminedFacetCount = examinedFacetCount;
        UnqualifiedFacetCount = unqualifiedFacetCount;
        CoverageRows = coverageRows ?? Array.Empty<CoverageRow>();
        ContentIdentity = contentIdentity;
        CellsVisited = cellsVisited;
        CandidateCellCount = candidateCellCount;
        WorkLimit = workLimit;
        InputBinding = inputBinding;
        PreprocessingSampleReads = preprocessingSampleReads;
    }

    internal string State { get; }

    internal string? Failure { get; }

    internal IReadOnlyList<Witness> Witnesses { get; }

    internal int ExaminedFacetCount { get; }

    internal int UnqualifiedFacetCount { get; }

    internal IReadOnlyList<CoverageRow> CoverageRows { get; }

    internal string? ContentIdentity { get; }

    internal long CellsVisited { get; }

    internal long CandidateCellCount { get; }

    internal long WorkLimit { get; }

    internal DisplaceSpatialInputBinding? InputBinding { get; }

    internal long PreprocessingSampleReads { get; }
}
