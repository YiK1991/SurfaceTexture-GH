using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal enum GeometryResultState
{
    ClosedSuccess,
    OpenSuccess,
    Failure
}

internal sealed class GeometryItemResult
{
    private GeometryItemResult(
        GeometryItemIdentity identity,
        GeometryResultState state,
        GeometrySourceKind? sourceKind,
        Mesh? mesh,
        GeometryDocumentSettings? documentSettings,
        GeometryPreparationFailure? failure,
        DisplaceRefinementFailure? refinementFailure,
        string? failureDetail,
        BrepSourceEvaluationMap? sourceEvaluationMap,
        DisplaceAccuracyReport? accuracyReport,
        DisplaceFinalMeshErrorReport? finalMeshErrorReport)
    {
        Identity = identity;
        State = state;
        SourceKind = sourceKind;
        Mesh = mesh;
        DocumentSettings = documentSettings;
        Failure = failure;
        RefinementFailure = refinementFailure;
        FailureDetail = failureDetail;
        SourceEvaluationMap = sourceEvaluationMap;
        AccuracyReport = accuracyReport;
        FinalMeshErrorReport = finalMeshErrorReport;
    }

    internal GeometryItemIdentity Identity { get; }

    internal GeometryResultState State { get; }

    internal GeometrySourceKind? SourceKind { get; }

    internal Mesh? Mesh { get; }

    internal GeometryDocumentSettings? DocumentSettings { get; }

    internal GeometryPreparationFailure? Failure { get; }

    internal DisplaceRefinementFailure? RefinementFailure { get; }

    internal string? FailureDetail { get; }

    internal BrepSourceEvaluationMap? SourceEvaluationMap { get; }

    /// <summary>Measured W3 residual report for this exact successful Mesh; it is not a texture-fidelity verdict.</summary>
    internal DisplaceAccuracyReport? AccuracyReport { get; }

    internal DisplaceFinalMeshErrorReport? FinalMeshErrorReport { get; }

    internal static GeometryItemResult Succeeded(PreparedGeometryItem prepared) =>
        new(
            prepared.Identity,
            prepared.Expectation == GeometryExpectation.Closed
                ? GeometryResultState.ClosedSuccess
                : GeometryResultState.OpenSuccess,
            prepared.SourceKind,
            prepared.Mesh,
            prepared.DocumentSettings,
            null,
            null,
            null,
            prepared.SourceEvaluationMap,
            null,
            null);

    internal GeometryItemResult WithAccuracyReport(DisplaceAccuracyReport? accuracyReport)
    {
        if (State == GeometryResultState.Failure || accuracyReport is null)
        {
            return this;
        }

        return new GeometryItemResult(
            Identity,
            State,
            SourceKind,
            Mesh,
            DocumentSettings,
            Failure,
            RefinementFailure,
            FailureDetail,
            SourceEvaluationMap,
            accuracyReport,
            FinalMeshErrorReport);
    }

    internal GeometryItemResult WithFinalMeshErrorReport(DisplaceFinalMeshErrorReport report)
    {
        if (report is null)
        {
            return this;
        }

        return new GeometryItemResult(
            Identity,
            State,
            SourceKind,
            Mesh,
            DocumentSettings,
            Failure,
            RefinementFailure,
            FailureDetail,
            SourceEvaluationMap,
            AccuracyReport,
            report);
    }

    internal static GeometryItemResult Failed(
        GeometryItemIdentity identity,
        GeometryPreparationFailure failure,
        DisplaceRefinementFailure? refinementFailure = null,
        string? failureDetail = null) =>
        new(identity, GeometryResultState.Failure, null, null, null, failure, refinementFailure, failureDetail, null, null, null);
}
