using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Severity of one operator-facing IP-08 feedback item.</summary>
internal enum DisplaceFeedbackSeverity
{
    /// <summary>Informational state that is not a failure, such as a user-requested pause (R101-A).</summary>
    Remark,
    Warning,
    Error
}

/// <summary>
/// The Owner that can actually fix a reported IP-08 failure (Owner §12.13). IP-08 owns feedback
/// materialization; it never renames the underlying algorithm responsibility as its own.
/// </summary>
internal enum DisplaceOwningArea
{
    Document,
    Geometry,
    Texture,
    Mapping,
    Region,
    Width,
    Quality,
    Displacement,
    Result
}

/// <summary>
/// One operator-facing feedback item: a human-readable cause, the Owner that can fix it, and an optional
/// provisional Issue Geometry marker. The marker is only set when a real current-world location exists, and
/// it never references the private candidate Mesh. One current success publishes no feedback, so Result and
/// Issue are mutually exclusive (Owner §12.12.1 B10).
/// </summary>
internal sealed class DisplaceFeedback
{
    private DisplaceFeedback(
        DisplaceFeedbackSeverity severity,
        string message,
        DisplaceOwningArea owningArea,
        GeometryBase? issueGeometry)
    {
        Severity = severity;
        Message = message;
        OwningArea = owningArea;
        IssueGeometry = issueGeometry;
    }

    internal DisplaceFeedbackSeverity Severity { get; }

    internal string Message { get; }

    internal DisplaceOwningArea OwningArea { get; }

    /// <summary>Provisional issue marker at a real current-world location, or null. Never a candidate Mesh.</summary>
    internal GeometryBase? IssueGeometry { get; }

    internal static DisplaceFeedback Error(
        string message,
        DisplaceOwningArea owningArea,
        GeometryBase? issueGeometry = null) =>
        new(DisplaceFeedbackSeverity.Error, message, owningArea, issueGeometry);

    internal static DisplaceFeedback Warning(
        string message,
        DisplaceOwningArea owningArea,
        GeometryBase? issueGeometry = null) =>
        new(DisplaceFeedbackSeverity.Warning, message, owningArea, issueGeometry);

    /// <summary>
    /// One informational state that must not read as a solve failure (R101-A). It still travels the single
    /// feedback channel so the publisher sees an already-explained state and never synthesizes an Error.
    /// </summary>
    internal static DisplaceFeedback Remark(
        string message,
        DisplaceOwningArea owningArea,
        GeometryBase? issueGeometry = null) =>
        new(DisplaceFeedbackSeverity.Remark, message, owningArea, issueGeometry);

    internal static DisplaceFeedback Describe(
        GeometryPreparationFailure failure, DisplaceScopeIntent scope, LocalBoundaryMode? mode,
        GeometryBase? issueGeometry = null, string? detail = null, DisplaceRefinementFailure? refinementFailure = null) =>
        DisplaceFeedbackMessages.Describe(failure, scope, mode, issueGeometry, detail, refinementFailure);

    internal static DisplaceFeedback PublicationRejected(string? detail = null, GeometryBase? issueGeometry = null) =>
        DisplaceFeedbackMessages.PublicationRejected(detail, issueGeometry);
}

/// <summary>
/// The one IP-08 W8/W10 current Result lifecycle policy (Owner §12.12 / §12.12.1). It owns the single private
/// transient Compute request and the single current Result for one Surface Texture instance. It never
/// serializes the request or the Result, never keeps a last-success cache and never stores a run generation.
///
/// W13 owns the concrete public component, port order and GUID; this policy is the component-facing state
/// that the W11 feedback map and the W12 first-use surface read.
/// </summary>
internal sealed class DisplaceLifecycle
{
    /// <summary>The one GH serialization/Undo key owned by Displace; nothing else is persisted.</summary>
    internal const string ShowLayoutKey = "SurfaceTexture.Displace.ShowLayout";

    private GeometryItemResult? _currentResult;
    private bool _currentPublished;
    private bool _requestArmed;
    private bool _eligibleThisSolution;
    private bool _showLayout;

    /// <summary>The current solve's private success candidate, or null. Never a last-success cache.</summary>
    internal GeometryItemResult? CurrentResult => _currentResult;

    internal bool HasCurrentResult => _currentResult is not null;

    /// <summary>
    /// True only after the host actually accepted one publication (SetData true plus proven output ownership).
    /// Ready-to-attempt is <see cref="HasCurrentResult"/> without this flag; exact-host fixture observation only.
    /// </summary>
    internal bool IsCurrentPublished => _currentPublished;

    /// <summary>Current operator feedback, or null when the current solve has one valid Result.</summary>
    internal DisplaceFeedback? CurrentFeedback { get; private set; }

    /// <summary>The one persistent display-only state; never result-affecting.</summary>
    internal bool ShowLayout
    {
        get => _showLayout;
        set => _showLayout = value;
    }

    /// <summary>True only between one accepted action and the owning solution that consumes it.</summary>
    internal bool HasPendingComputeRequest => _requestArmed || _eligibleThisSolution;

    /// <summary>
    /// W8 ordinary expiration: a result-affecting change immediately drops the prior Result, feedback and any
    /// pending request. It never restores a prior success.
    /// </summary>
    internal void Expire()
    {
        _currentResult = null;
        _currentPublished = false;
        CurrentFeedback = null;
        _requestArmed = false;
        _eligibleThisSolution = false;
    }

    /// <summary>
    /// W10 one accepted UI action. It invalidates the prior Result and arms exactly one private transient
    /// request. The caller then runs <see cref="RequestOwnersSolution"/>.
    /// </summary>
    internal bool TryArm(bool isLocked, bool documentEnabled)
    {
        if (isLocked || !documentEnabled)
        {
            return false;
        }

        _currentResult = null;
        _currentPublished = false;
        CurrentFeedback = null;
        _requestArmed = true;
        return true;
    }

    /// <summary>
    /// W10 asks the owner for its solution. If the native expiration does not reach and consume this owner's
    /// owning solution before it returns, the request is dropped fail-closed (Owner §12.16.1b):
    /// <c>_requestArmed = false</c> and <c>_eligibleThisSolution = false</c>.
    /// </summary>
    internal void RequestOwnersSolution(Action expireSolution)
    {
        ArgumentNullException.ThrowIfNull(expireSolution);
        try
        {
            expireSolution();
        }
        finally
        {
            // The request may only survive inside the owning solution that this call reaches; a request that
            // would otherwise wait for a later ordinary solve is invalidated here.
            _requestArmed = false;
            _eligibleThisSolution = false;
        }
    }

    /// <summary>
    /// W10 owning-solution ClearData handoff. An armed click becomes eligible for exactly this solution; an
    /// ordinary ClearData with no arm clears any stale eligibility so a failed click can never replay on a
    /// later repair solve (Owner §12.12.1 A3 / TX-04).
    /// </summary>
    internal void OnOwningSolutionClearData()
    {
        _eligibleThisSolution = _requestArmed;
        _requestArmed = false;
    }

    /// <summary>
    /// W10 one-shot consumption, called before any expensive refinement or displacement. It returns true at
    /// most once per owning solution.
    /// </summary>
    internal bool TryConsumeCompute()
    {
        if (!_eligibleThisSolution)
        {
            return false;
        }

        _eligibleThisSolution = false;
        return true;
    }

    /// <summary>
    /// W8 the only publication of a current success. Only a result that passed its final validation is
    /// accepted; a failure state is never published as the current Result.
    /// </summary>
    internal void PublishSuccess(GeometryItemResult result)
    {
        ArgumentNullException.ThrowIfNull(result);
        if (result.State == GeometryResultState.Failure)
        {
            throw new ArgumentException("A failure result is not a current success.", nameof(result));
        }

        _currentResult = result;
        _currentPublished = false;
        CurrentFeedback = null;
    }

    /// <summary>
    /// W8 the one SetData attempt gate: true once for each ready current success, so the component performs
    /// exactly one <c>SetData(Result)</c>. It only grants the attempt; <see cref="CommitPublish"/> is the sole
    /// transition to committed output, and a rejection clears the candidate so the attempt cannot repeat.
    /// </summary>
    internal bool TryBeginPublish()
    {
        return _currentResult is not null && !_currentPublished;
    }

    /// <summary>
    /// W8 commit of the current success after the host accepted the publication: only a true <c>SetData</c>
    /// with proven GH output ownership reaches here. It never accepts a candidate on its own.
    /// </summary>
    internal void CommitPublish()
    {
        if (_currentResult is not null)
        {
            _currentPublished = true;
        }
    }

    /// <summary>
    /// W11 publication of one feedback item. Feedback is either a failure report or an informational
    /// state such as a user-requested pause (R101-A); either way it is mutually exclusive with a
    /// current Result and never references the private candidate.
    /// </summary>
    internal void PublishFeedback(DisplaceFeedback? feedback)
    {
        CurrentFeedback = feedback;
        if (feedback is not null)
        {
            _currentResult = null;
            _currentPublished = false;
        }
    }

    /// <summary>W9 toggles the one persistent display-only preference and refreshes only the display.</summary>
    internal void ToggleShowLayout(Action refreshDisplay)
    {
        ArgumentNullException.ThrowIfNull(refreshDisplay);
        _showLayout = !_showLayout;
        refreshDisplay();
    }
}

/// <summary>
/// The ONE shared atomic Result publication primitive (Owner §12.16.6c UX0-A). Every Displace carrier - the
/// legacy advanced <c>TextureDisplaceComponent</c> and the future seven-port card - runs this exact code path:
/// result-to-lifecycle materialization, exactly one <c>SetData</c> attempt for the ready candidate, inspection
/// of the real GH output ownership, and an ownership-aware commit / rollback that never leaves a ghost Result
/// and never disposes the untransferred candidate twice.
///
/// It is deliberately NOT a singleton and keeps no state and no cache of its own: the caller owns its
/// <see cref="DisplaceLifecycle"/>, its Result/Issue output parameters and its own exact-host counters. The
/// shared route is this single non-global method pair, not a second FinalMesh or publish function.
/// </summary>
internal static class DisplaceResultPublisher
{
    /// <summary>
    /// W8/W13 materialization of one computed outcome: only a final-validation success reaches
    /// <see cref="DisplaceLifecycle.PublishSuccess"/>; a failure maps to the one W11 feedback item and is never
    /// published as the current Result. Shared verbatim by every Displace carrier.
    /// </summary>
    internal static void PublishOutcome(
        DisplaceLifecycle lifecycle,
        GeometryItemResult? result,
        DisplaceScopeIntent scope,
        LocalBoundaryMode? mode,
        GeometryBase? issueGeometry = null)
    {
        ArgumentNullException.ThrowIfNull(lifecycle);

        if (result is null)
        {
            lifecycle.PublishFeedback(DisplaceFeedback.Describe(
                GeometryPreparationFailure.ComputeResultUnavailable,
                scope,
                mode,
                issueGeometry));
            return;
        }

        if (result.State == GeometryResultState.Failure)
        {
            lifecycle.PublishFeedback(
                DisplaceFeedback.Describe(
                    result.Failure ?? GeometryPreparationFailure.ResultFailureCodeUnavailable,
                    scope,
                    mode,
                    issueGeometry,
                    result.FailureDetail,
                    refinementFailure: result.RefinementFailure));
            return;
        }

        lifecycle.PublishSuccess(result);
    }

}

/// <summary>
/// W12 one-line component status. It reports the current Scope/Quality/Layout state and the current
/// Computed/Blocked/feedback state so the designer can see the next required action before Compute and after
/// a recompute.
/// </summary>
internal static class DisplaceStatusMessage
{
    internal static string Compose(DisplaceReadinessState readiness, DisplaceLifecycle lifecycle)
    {
        ArgumentNullException.ThrowIfNull(readiness);
        ArgumentNullException.ThrowIfNull(lifecycle);

        if (lifecycle.CurrentFeedback is { } feedback)
        {
            return feedback.Message;
        }

        var baseStatus = "Target " + readiness.Layout.Target + " | " + readiness.Layout.Scope + " | " +
                         readiness.Layout.TexturePhase + " | " + readiness.Layout.Quality;
        if (lifecycle.HasCurrentResult)
        {
            GeometryItemResult? result = lifecycle.CurrentResult;
            var closed = result?.State == GeometryResultState.ClosedSuccess ? "Closed" : "Open";
            string status = baseStatus + " | Computed " + closed;
            if (result?.FinalMeshErrorReport is not null)
            {
                status += " | sampled texture error report attached";
            }

            return status;
        }

        if (lifecycle.HasPendingComputeRequest)
        {
            return baseStatus + " | Compute pending";
        }

        return readiness.ComputeReady
            ? baseStatus + " | Ready to Compute"
            : baseStatus + " | " + DescribeBlock(readiness.Block);
    }

    private static string DescribeBlock(DisplaceComputeBlock? block) => block switch
    {
        DisplaceComputeBlock.GeometryUnavailable => "Provide Geometry",
        DisplaceComputeBlock.TextureUnavailable => "Provide Texture",
        DisplaceComputeBlock.MappingUnavailable => "Provide Mapping",
        DisplaceComputeBlock.TargetEdgeInvalid => "Target Edge invalid",
        DisplaceComputeBlock.TargetEdgeWaiting => "Target Edge waiting",
        DisplaceComputeBlock.HeightMissing => "Provide Height",
        DisplaceComputeBlock.MappingTopologyChangeUnproven => "Mapping cannot follow refinement",
        _ => "Not ready"
    };

}
