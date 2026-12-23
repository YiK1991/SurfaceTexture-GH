using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Solve-local Scope used by the one W4 resource projection. Whole excludes local construction overhead.</summary>
internal enum DisplaceQualityScope
{
    Whole,
    Local
}

/// <summary>The first current-input reason the W3 Auto Target Edge estimator refuses to produce a footprint.</summary>
internal enum DisplaceTargetEdgeFailure
{
    InvalidMesh,
    UnsupportedFace,
    TextureDimensionsInvalid,
    NonFiniteCoordinate,
    SingularUvBasis,
    IllConditionedUvBasis,
    NonFiniteFootprint,
    NoProductionTriangle
}

/// <summary>
/// The one W3 Auto Target Edge estimator result. <see cref="RequestedEdge"/> is the smallest positive finite
/// one-texel world footprint over every production triangle; it is null on failure and
/// <see cref="Failure"/> carries the fail-closed reason. <see cref="MinimumUvConditionRatio"/> is the smallest
/// dimensionless <c>sigma_min(U)/sigma_max(U)</c> seen and is recorded only as a receipt.
/// </summary>
internal sealed class DisplaceTargetEdgeEstimate
{
    private DisplaceTargetEdgeEstimate(
        double? requestedEdge,
        double? minimumUvConditionRatio,
        DisplaceTargetEdgeFailure? failure)
    {
        RequestedEdge = requestedEdge;
        MinimumUvConditionRatio = minimumUvConditionRatio;
        Failure = failure;
    }

    internal double? RequestedEdge { get; }

    internal double? MinimumUvConditionRatio { get; }

    internal DisplaceTargetEdgeFailure? Failure { get; }

    internal static DisplaceTargetEdgeEstimate Succeeded(double requestedEdge, double minimumUvConditionRatio) =>
        new(requestedEdge, minimumUvConditionRatio, null);

    internal static DisplaceTargetEdgeEstimate Failed(DisplaceTargetEdgeFailure failure) =>
        new(null, null, failure);
}

/// <summary>The one W5 pre-mutation reason refinement cannot proceed without changing a derived Mapping truth.</summary>
internal enum DisplaceRefinementBlock
{
    MappingRouteNotReEvaluable
}

/// <summary>Native Mesh ancestry retained only for this Solve; Region consumers do not read it in this package.</summary>
internal sealed class W5NativeLineage
{
    internal W5NativeLineage(
        int originalFaceCount,
        int[] originalFaceByCurrentFace,
        double[] lambdaFlatByCurrentFaceCorner,
        int originalTopologyEdgeCount,
        int[] currentTopologyEdgeOffsetsByOriginalTopologyEdge,
        int[] currentTopologyEdgeIndicesByOriginalTopologyEdge,
        int passes)
    {
        OriginalFaceCount = originalFaceCount;
        OriginalFaceByCurrentFace = (int[])originalFaceByCurrentFace.Clone();
        LambdaFlatByCurrentFaceCorner = (double[])lambdaFlatByCurrentFaceCorner.Clone();
        OriginalTopologyEdgeCount = originalTopologyEdgeCount;
        CurrentTopologyEdgeOffsetsByOriginalTopologyEdge =
            (int[])currentTopologyEdgeOffsetsByOriginalTopologyEdge.Clone();
        CurrentTopologyEdgeIndicesByOriginalTopologyEdge =
            (int[])currentTopologyEdgeIndicesByOriginalTopologyEdge.Clone();
        Passes = passes;
    }

    internal int OriginalFaceCount { get; }

    internal int[] OriginalFaceByCurrentFace { get; }

    /// <summary>Original-facet barycentrics for every current FaceCorner, with the W5 birth 4-slot stride.</summary>
    internal double[] LambdaFlatByCurrentFaceCorner { get; }

    internal int OriginalTopologyEdgeCount { get; }

    /// <summary>Offsets into <see cref="CurrentTopologyEdgeIndicesByOriginalTopologyEdge"/> for each original edge.</summary>
    internal int[] CurrentTopologyEdgeOffsetsByOriginalTopologyEdge { get; }

    /// <summary>Current topology edge indices, in source-edge order, grouped by original topology edge.</summary>
    internal int[] CurrentTopologyEdgeIndicesByOriginalTopologyEdge { get; }

    internal int Passes { get; }
}

/// <summary>A compact certificate summary for one W5 re-certification pass.</summary>
internal sealed class DisplaceRefinementPass
{
    internal DisplaceRefinementPass(
        int pass,
        string state,
        string? failure,
        double? maximumObservedResidual,
        double? maximumUpperBound,
        int? targetFace,
        double? targetEdge,
        double? targetUpperBound,
        double? targetThreshold,
        int refinementRowCount,
        long cellsVisited,
        double? currentMaximumEdge,
        int currentFaceCount)
    {
        Pass = pass;
        State = state;
        Failure = failure;
        MaximumObservedResidual = maximumObservedResidual;
        MaximumUpperBound = maximumUpperBound;
        TargetFace = targetFace;
        TargetEdge = targetEdge;
        TargetUpperBound = targetUpperBound;
        TargetThreshold = targetThreshold;
        RefinementRowCount = refinementRowCount;
        CellsVisited = cellsVisited;
        CurrentMaximumEdge = currentMaximumEdge;
        CurrentFaceCount = currentFaceCount;
    }

    internal int Pass { get; }

    internal string State { get; }

    internal string? Failure { get; }

    internal double? MaximumObservedResidual { get; }

    internal double? MaximumUpperBound { get; }

    internal int? TargetFace { get; }

    internal double? TargetEdge { get; }

    internal double? TargetUpperBound { get; }

    internal double? TargetThreshold { get; }

    internal int RefinementRowCount { get; }

    internal long CellsVisited { get; }

    internal double? CurrentMaximumEdge { get; }

    internal int CurrentFaceCount { get; }
}

/// <summary>The one W5 refinement result: a sound current Mesh with its W3 report, or a real input/build failure.</summary>
internal sealed class DisplaceRefinementResult
{
    private DisplaceRefinementResult(
        Mesh? mesh,
        int passes,
        DisplaceRefinementBlock? block,
        DisplaceRefinementFailure? failure,
        W5RefinementBirth? birth,
        W5NativeLineage? nativeLineage,
        W5PassCandidate? candidate,
        DisplaceSpatialFeatureResult? finalCoverage,
        bool certifiedNoSplit,
        IReadOnlyList<DisplaceRefinementPass>? coverageProgression,
        W5PlanningFailure? planningFailure = null,
        string? qualityLimitation = null,
        DisplaceAccuracyReport? accuracyReport = null)
    {
        Mesh = mesh;
        Passes = passes;
        Block = block;
        Failure = failure;
        Birth = birth;
        NativeLineage = nativeLineage;
        Candidate = candidate;
        FinalCoverage = finalCoverage;
        CertifiedNoSplit = certifiedNoSplit;
        CoverageProgression = Array.AsReadOnly((coverageProgression ?? Array.Empty<DisplaceRefinementPass>()).ToArray());
        PlanningFailure = planningFailure;
        QualityLimitation = qualityLimitation;
        AccuracyReport = accuracyReport;
    }

    internal Mesh? Mesh { get; }

    internal int Passes { get; }

    internal DisplaceRefinementBlock? Block { get; }

    internal DisplaceRefinementFailure? Failure { get; }

    /// <summary>The solve-local source birth for <see cref="Passes"/> &gt; 0; null for the no-op route.</summary>
    internal W5RefinementBirth? Birth { get; }

    /// <summary>Native face and source-edge ancestry for a mesh without a Brep source chart.</summary>
    internal W5NativeLineage? NativeLineage { get; }

    /// <summary>The exact admitted pass used to build this Mesh; null for a certified no-split.</summary>
    internal W5PassCandidate? Candidate { get; }

    /// <summary>The final W3 certificate bound to the actual returned Mesh.</summary>
    internal DisplaceSpatialFeatureResult? FinalCoverage { get; }

    /// <summary>True only when the full W3 certificate proves every original face COVERED.</summary>
    internal bool CertifiedNoSplit { get; }

    /// <summary>Small per-pass bound summaries retained for exact Host refusal and convergence evidence.</summary>
    internal IReadOnlyList<DisplaceRefinementPass> CoverageProgression { get; }

    /// <summary>The W5 planning stop when a finite certificate could not produce a split.</summary>
    internal W5PlanningFailure? PlanningFailure { get; }

    /// <summary>The accuracy condition that stopped refinement while leaving a sound current Mesh publishable.</summary>
    internal string? QualityLimitation { get; }

    internal DisplaceAccuracyReport? AccuracyReport { get; }

    /// <summary>
    /// The composed W5 stage ledger sentence for this Solve, or null when the caller supplied no Auto face budget.
    /// The Whole caller appends it only after a real limitation already exists, so a recount can never create one.
    /// </summary>
    internal string? DropLedger { get; private set; }

    /// <summary>Attaches the composed ledger sentence so the Auto caller can publish it on an already-limited run.</summary>
    internal DisplaceRefinementResult WithDropLedger(string? dropLedger)
    {
        DropLedger = dropLedger;
        return this;
    }

    internal static DisplaceRefinementResult Succeeded(Mesh mesh, int passes) =>
        new(mesh, passes, null, null, null, null, null, null, false, null);

    internal static DisplaceRefinementResult Succeeded(Mesh mesh, int passes, W5RefinementBirth? birth) =>
        new(mesh, passes, null, null, birth, null, null, null, false, null);

    internal static DisplaceRefinementResult Succeeded(
        Mesh mesh, int passes, W5RefinementBirth? birth, W5NativeLineage? nativeLineage) =>
        new(mesh, passes, null, null, birth, nativeLineage, null, null, false, null);

    internal static DisplaceRefinementResult Succeeded(
        Mesh mesh, int passes, W5RefinementBirth? birth, W5NativeLineage? nativeLineage,
        W5PassCandidate candidate) =>
        new(mesh, passes, null, null, birth, nativeLineage, candidate, null, false, null);

    internal static DisplaceRefinementResult Succeeded(
        Mesh mesh, int passes, W5RefinementBirth? birth, W5NativeLineage? nativeLineage,
        W5PassCandidate? candidate, DisplaceSpatialFeatureResult finalCoverage,
        IReadOnlyList<DisplaceRefinementPass>? coverageProgression = null) =>
        new(mesh, passes, null, null, birth, nativeLineage, candidate, finalCoverage, false,
            coverageProgression, accuracyReport: DisplaceQuality.CreateAccuracyReport(
                mesh, finalCoverage, null));

    internal static DisplaceRefinementResult NoSplitCertified(
        Mesh mesh, DisplaceSpatialFeatureResult finalCoverage,
        IReadOnlyList<DisplaceRefinementPass>? coverageProgression = null) =>
        new(mesh, 0, null, null, null, null, null, finalCoverage, true, coverageProgression,
            accuracyReport: DisplaceQuality.CreateAccuracyReport(mesh, finalCoverage, null));

    internal static DisplaceRefinementResult AccuracyLimited(
        Mesh mesh,
        int passes,
        W5RefinementBirth? birth,
        W5NativeLineage? nativeLineage,
        DisplaceSpatialFeatureResult finalCoverage,
        IReadOnlyList<DisplaceRefinementPass>? coverageProgression,
        string qualityLimitation,
        W5PlanningFailure? planningFailure = null) =>
        new(mesh, passes, null, null, birth, nativeLineage, null, finalCoverage, false,
            coverageProgression, planningFailure, qualityLimitation,
            DisplaceQuality.CreateAccuracyReport(mesh, finalCoverage, qualityLimitation));

    internal static DisplaceRefinementResult Blocked(DisplaceRefinementBlock block) =>
        new(null, 0, block, null, null, null, null, null, false, null);

    internal static DisplaceRefinementResult Failed(
        DisplaceRefinementFailure failure,
        int passes = 0,
        IReadOnlyList<DisplaceRefinementPass>? coverageProgression = null,
        W5PlanningFailure? planningFailure = null) =>
        new(null, passes, null, failure, null, null, null, null, false, coverageProgression,
            planningFailure);
}
