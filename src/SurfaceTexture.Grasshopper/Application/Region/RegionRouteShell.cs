using System;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Shared IP06-W3 routing shell. It consumes one W2 evidence verdict per Selection patch/anchor and
/// dispatches by verdict: a strong positive binds directly, a strong negative stays Invalid, and only
/// <see cref="RegionEvidenceVerdict.GeometryOnly"/> reaches the geometry-only route named by the
/// Host-grounded <see cref="RegionGeometryRoute"/>. The shell owns no geometry, tolerance or tie-break:
/// the complete-explanation count comes from a route-family classifier, and 0/1/&gt;1 map to
/// Invalid/accepted/ambiguous with no nearest selection.
/// </summary>
internal static class RegionRouteShell
{
    /// <summary>
    /// Pure strong-verdict short-circuit for the Host resolution seam. A strong W2 verdict is terminal: it
    /// never enters the GeometryOnly matcher, and a StrongTarget retains the already-supplied W2 direct
    /// reference unchanged. A StrongTarget without the accepted current-Target direct reference is a
    /// caller-contract violation and fails fast. Returns false for GeometryOnly so the Host runs the
    /// geometry route.
    /// </summary>
    internal static bool TryResolveStrongVerdict(
        RegionEvidenceVerdict verdict,
        RegionDirectReference? directReference,
        out RegionRouteOutcome outcome,
        out RegionDirectReference? retainedReference)
    {
        if (verdict == RegionEvidenceVerdict.StrongTarget)
        {
            if (directReference is not { } strongReference || !strongReference.IsStrongTarget)
            {
                throw new InvalidOperationException(
                    "StrongTarget requires the accepted current-Target direct reference.");
            }

            outcome = RegionRouteOutcome.StrongTargetBinding;
            retainedReference = strongReference;
            return true;
        }

        if (verdict == RegionEvidenceVerdict.StrongInvalid)
        {
            outcome = RegionRouteOutcome.StrongInvalid;
            retainedReference = null;
            return true;
        }

        outcome = RegionRouteOutcome.NoCompleteRelation;
        retainedReference = null;
        return false;
    }

    /// <summary>
    /// Resolves the route outcome. Strong verdicts never read the geometry count, so a strong positive
    /// never re-runs a matcher and coincident geometry never rescues a strong negative. For the
    /// geometry-only branch, Product-decided special routes resolve by label and the accepted routes
    /// resolve strictly from <paramref name="completeRelationCount"/>.
    /// </summary>
    internal static RegionRouteOutcome Resolve(
        RegionEvidenceVerdict verdict,
        RegionGeometryRoute route,
        int completeRelationCount)
    {
        if (completeRelationCount < 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(completeRelationCount), completeRelationCount, "Count cannot be negative.");
        }

        if (verdict == RegionEvidenceVerdict.StrongTarget)
        {
            return RegionRouteOutcome.StrongTargetBinding;
        }

        if (verdict == RegionEvidenceVerdict.StrongInvalid)
        {
            return RegionRouteOutcome.StrongInvalid;
        }

        switch (route)
        {
            case RegionGeometryRoute.BrepWholeObjectArea:
                return RegionRouteOutcome.OutOfScopeByProduct;
            default:
                return completeRelationCount switch
                {
                    0 => RegionRouteOutcome.NoCompleteRelation,
                    1 => RegionRouteOutcome.AcceptedBinding,
                    _ => RegionRouteOutcome.AmbiguousRelation
                };
        }
    }
}
