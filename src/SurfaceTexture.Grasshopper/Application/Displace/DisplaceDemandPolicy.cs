using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Demand ordering, exclusion, certificate soundness and planning refusal helpers.</summary>
internal static class DisplaceDemandPolicy
{
    /// <summary>
    /// Orders the refinement demands the planner will try. Extracted so the ordering can be tested as the production
    /// path rather than copied into a test: an unplannable row now reaches this sort, and dereferencing its missing
    /// target edge here is what turned the row isolation into a Grasshopper solution exception.
    /// </summary>
    internal static DisplaceSpatialFeatureResult.CoverageRow[] OrderDemandsForPlanning(
        IEnumerable<DisplaceSpatialFeatureResult.CoverageRow> rows) =>
        rows
            .Where(row => row.State == "REQUIRES_REFINEMENT")
            .OrderByDescending(row => row.RequestedEdgeDemand)
            .ThenByDescending(row => row.RequestedEdgeDemand
                ? row.RequestedEdgeSplitLength ?? 0.0
                : 0.0)
            .ThenBy(row => TargetEdgeSortKey(row.TargetEdge))
            .ThenByDescending(row => UpperBoundSortKey(row.UpperBound))
            .ThenBy(row => row.OriginalFaceIndex)
            .ThenBy(row => row.W7FacetIdentity, StringComparer.Ordinal)
            .ToArray();

    /// <summary>
    /// Sort key for a demand row target edge. A row without a requested edge must not be dereferenced: an unplannable row
    /// is expected to reach the planner now, and <c>row.TargetEdge!.Value</c> threw on exactly that row.
    /// </summary>
    internal static double TargetEdgeSortKey(double? targetEdge) => targetEdge ?? double.PositiveInfinity;

    /// <summary>Sort key for a demand row upper bound; a missing bound sorts last for the same reason.</summary>
    internal static double UpperBoundSortKey(double? upperBound) => upperBound ?? double.NegativeInfinity;

    /// <summary>
    /// The planning candidate set for one pass: the ordered demands the planner may lawfully try. A facet whose
    /// interval was never established cannot be planned; selecting it only to be refused spent the shared
    /// non-advancing attempt budget and held the region its plannable neighbours needed. It stays named and counted
    /// as an unresolved coverage row and in the limitation text.
    /// </summary>
    internal static DisplaceSpatialFeatureResult.CoverageRow[] SelectPlannableDemands(
        IEnumerable<DisplaceSpatialFeatureResult.CoverageRow> rows,
        bool manualTargetEdgeRequest) =>
        OrderDemandsForPlanning(rows.Where(row => IsPlannableDemand(row, manualTargetEdgeRequest)));

    /// <summary>
    /// One row is plannable when it demands refinement and carries a target edge to split toward. The candidate is
    /// still refused when the row has no established interval: the target edge it may carry on Auto comes from the
    /// run's budget, not from the row's own certificate, so it cannot turn a measurement gap into a demand. Only the
    /// Manual explicit target-edge request may plan such a row. The distinction is the manual flag alone - the row
    /// shapes are otherwise identical, so the presence of a target edge cannot stand in for the request.
    /// </summary>
    internal static bool IsPlannableDemand(
        DisplaceSpatialFeatureResult.CoverageRow row, bool manualTargetEdgeRequest) =>
        row.State == "REQUIRES_REFINEMENT" && row.TargetEdge.HasValue &&
        (!HasUnestablishedInterval(row) ||
         IsManualDemandWithoutEstablishedInterval(row, manualTargetEdgeRequest));

    /// <summary>
    /// Whether the coverage table still holds at least one demand the planner can turn into a mark. What it must not
    /// do is stop the rest of the table: the previous test asked whether ANY refinement row lacked a target edge and
    /// refused the whole pass before planning began. The default is the run with no Manual requested edge, so a
    /// table read without the request answers exactly as Auto does.
    /// </summary>
    internal static bool HasPlannableDemand(
        IEnumerable<DisplaceSpatialFeatureResult.CoverageRow> rows, bool manualTargetEdgeRequest = false) =>
        rows.Any(row => IsPlannableDemand(row, manualTargetEdgeRequest));

    /// <summary>
    /// The one unplannable row shape that keeps its pass-fatal treatment: a refinement row whose residual admits no
    /// representable target edge. The certificate permits the row so the table can name the cause; it is not a
    /// measurement gap like an unestablished interval, and the narrowed candidate set must not turn it into a silent
    /// drop. Whoever selects candidates for a pass must stop the pass on this row instead.
    /// </summary>
    internal static bool IsUnresolvableTargetEdgeDemand(DisplaceSpatialFeatureResult.CoverageRow? row) =>
        row is not null && row.State == "REQUIRES_REFINEMENT" && !row.TargetEdge.HasValue &&
        row.Reason == "ResidualTargetEdgeNotResolvable";

    /// <summary>Whether this row carries the explicit "the interval could not be established" shape.</summary>
    internal static bool HasUnestablishedInterval(DisplaceSpatialFeatureResult.CoverageRow? row) =>
        row is not null && row.State == "REQUIRES_REFINEMENT" &&
        row.Reason == "ResidualBoundNotEstablished" &&
        !row.LowerBound.HasValue && !row.UpperBound.HasValue;

    /// <summary>
    /// The one missing-bound row that may proceed to planning and trial: the user explicitly requested a target
    /// edge (Manual), the certifier could not establish the interval, and the demand still carries the requested
    /// target edge and its split. A residual/accuracy demand (Auto) and every other missing-bound shape keep the
    /// existing refusal.
    /// </summary>
    internal static bool IsManualDemandWithoutEstablishedInterval(
        DisplaceSpatialFeatureResult.CoverageRow? row, bool manualTargetEdgeRequest) =>
        manualTargetEdgeRequest && row is not null && row.RequestedEdgeDemand && row.TargetEdge.HasValue &&
        HasUnestablishedInterval(row);

    /// <summary>
    /// The parent-bound guard of the facet trial: an established finite interval, or the one manual requested-edge
    /// shape allowed to proceed without one.
    /// </summary>
    internal static bool IsTrialParentAdmissible(
        DisplaceSpatialFeatureResult.CoverageRow? parentRow, bool manualTargetEdgeRequest) =>
        parentRow is not null &&
        (IsManualDemandWithoutEstablishedInterval(parentRow, manualTargetEdgeRequest) ||
         (parentRow.LowerBound is double lower && double.IsFinite(lower) &&
          parentRow.UpperBound is double upper && double.IsFinite(upper)));

    /// <summary>
    /// The child-bound row check of the facet trial: a child row carrying its own interval, or - only under the
    /// manual requested-edge parent above - the child that inherited the unestablished interval. Every other
    /// missing-bound child keeps the old refusal.
    /// </summary>
    internal static bool IsTrialChildAdmissible(
        DisplaceSpatialFeatureResult.CoverageRow parentRow,
        DisplaceSpatialFeatureResult.CoverageRow? childRow,
        bool manualTargetEdgeRequest) =>
        childRow is not null &&
        ((childRow.State != "NOT_QUALIFIED" && childRow.UpperBound.HasValue) ||
         (IsManualDemandWithoutEstablishedInterval(parentRow, manualTargetEdgeRequest) &&
          HasUnestablishedInterval(childRow)));

    /// <summary>A child row whose own finite interval makes it qualified evidence, without the manual exception.</summary>
    internal static bool IsEstablishedIntervalChild(DisplaceSpatialFeatureResult.CoverageRow? child) =>
        child is not null && child.State is "COVERED" or "REQUIRES_REFINEMENT" &&
        child.LowerBound is double lower && double.IsFinite(lower) && lower >= 0.0 &&
        child.UpperBound is double upper && double.IsFinite(upper) && upper >= lower;

    /// <summary>
    /// The one sentence the report uses when density was added because the user explicitly requested a target
    /// edge and the region's accuracy was never established: the request is geometry, not an error claim.
    /// </summary>
    internal const string GeometricRequestAccuracyNotEstablishedSentence =
        "The subdivision was carried out on a geometric request whose accuracy is not established: the user " +
        "explicitly requested a target edge and the region's error interval could not be established, so the added " +
        "density is admitted for geometry only and is not evidence that the texture error is within its bound.";

    /// <summary>
    /// The same limitation when no pass committed for that request. Nothing was subdivided, so the report may not
    /// say the subdivision was carried out; the demand it could not satisfy is what remains unestablished.
    /// </summary>
    internal const string GeometricRequestAccuracyRemainsUnestablishedSentence =
        "The requested subdivision was not carried out on a geometric request whose accuracy is not established: " +
        "the user explicitly requested a target edge and the region's error interval could not be established, so " +
        "that demand remains unestablished and is not evidence that the texture error is within its bound.";

    /// <summary>
    /// Appends that sentence to a limitation when a manual requested-edge demand was planned without an interval.
    /// It claims only what happened: the "subdivision was carried out" wording requires a committed pass that added
    /// density for such a demand; a run with none says the demand remains unestablished instead.
    /// </summary>
    internal static string AppendGeometricRequestAccuracyNotEstablished(
        string limitation,
        IEnumerable<DisplaceSpatialFeatureResult.CoverageRow>? rows,
        bool subdividedOnGeometricRequest,
        bool manualTargetEdgeRequest)
    {
        if (!manualTargetEdgeRequest)
        {
            return limitation;
        }

        bool demandAwaitsSubdivision = rows is not null && rows.Any(row =>
            IsManualDemandWithoutEstablishedInterval(row, manualTargetEdgeRequest));
        if (!subdividedOnGeometricRequest && !demandAwaitsSubdivision)
        {
            return limitation;
        }

        string sentence = subdividedOnGeometricRequest
            ? GeometricRequestAccuracyNotEstablishedSentence
            : GeometricRequestAccuracyRemainsUnestablishedSentence;
        return string.IsNullOrWhiteSpace(limitation)
            ? sentence
            : limitation + " " + sentence;
    }

    /// <summary>
    /// The Rhino-free part of the row certificate rule that concerns the target edge. A refinement row whose
    /// residual has no representable target edge is acceptable only when the row itself says so; any other row
    /// without a target edge, and any target edge that is non-finite, non-positive or not below its own threshold
    /// when no Manual edge was demanded, is not sound evidence.
    /// </summary>
    internal static bool IsTargetEdgeCertificateSound(
        string state,
        double? targetEdge,
        string? reason,
        bool requestedEdgeDemand,
        double upperBound,
        double threshold)
    {
        if (state != "REQUIRES_REFINEMENT")
        {
            return true;
        }

        if (!targetEdge.HasValue)
        {
            // Two narrow, explicitly reasoned states may lack a target edge: a residual with no representable edge, and a
            // facet whose interval could not be established. Anything else without a target edge is unsound evidence.
            return reason is "ResidualTargetEdgeNotResolvable" or "ResidualBoundNotEstablished";
        }

        if (!double.IsFinite(targetEdge.Value) || targetEdge.Value <= 0.0)
        {
            return false;
        }

        return requestedEdgeDemand || upperBound > threshold;
    }

    internal static bool TryValidateCoverageRows(
        DisplaceSpatialFeatureResult coverage,
        Mesh mesh,
        string? contentIdentity,
        double numericalMargin,
        bool requireCovered,
        out Dictionary<W5FacetKey, DisplaceSpatialFeatureResult.CoverageRow> rowsByFacet)
    {
        rowsByFacet = new Dictionary<W5FacetKey, DisplaceSpatialFeatureResult.CoverageRow>();
        if (coverage is null || mesh is null || !mesh.IsValid || mesh.Faces.Count <= 0 ||
            !DisplaceReportingAndFacets.TryGetW7FacetCount(mesh, out int expectedFacetCount) ||
            string.IsNullOrWhiteSpace(contentIdentity) ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0 ||
            coverage.CoverageRows.Count != expectedFacetCount || coverage.UnqualifiedFacetCount != 0 ||
            coverage.ContentIdentity != contentIdentity || coverage.InputBinding is null ||
            coverage.State is not "COVERED" and not "REQUIRES_REFINEMENT" ||
            (requireCovered && coverage.State != "COVERED"))
        {
            return false;
        }

        bool hasRefinementDemand = false;
        var validatedRows = new Dictionary<W5FacetKey, DisplaceSpatialFeatureResult.CoverageRow>();
        foreach (DisplaceSpatialFeatureResult.CoverageRow row in coverage.CoverageRows)
        {
            if (row is null || row.OriginalFaceIndex < 0 || row.OriginalFaceIndex >= mesh.Faces.Count ||
                row.ContentIdentity != contentIdentity ||
                row.NumericalMargin != numericalMargin ||
                row.State is not "COVERED" and not "REQUIRES_REFINEMENT" ||
                // A facet whose interval could not be established is allowed to carry no interval at all, and only that
                // reason. An observation is not a bound, so it must not be dressed up as one.
                (row.Reason == "ResidualBoundNotEstablished") != (!row.LowerBound.HasValue && !row.UpperBound.HasValue) ||
                (row.Reason != "ResidualBoundNotEstablished" && !row.LowerBound.HasValue) ||
                (row.LowerBound.HasValue && !double.IsFinite(row.LowerBound.Value)) ||
                (row.UpperBound.HasValue && !double.IsFinite(row.UpperBound.Value)) ||
                (row.LowerBound.HasValue && !row.UpperBound.HasValue) ||
                !row.Threshold.HasValue || !double.IsFinite(row.Threshold.Value) || row.Threshold.Value <= 0.0 ||
                (row.LowerBound.HasValue && row.LowerBound.Value < 0.0) ||
                (row.LowerBound.HasValue && row.UpperBound.GetValueOrDefault() < row.LowerBound.Value) ||
                // A missing target edge is only acceptable when the row says exactly why: its own residual has no
                // representable target edge. Numerically valid but unplannable is a narrow state, not a general
                // escape hatch for rows produced by any other failure path, and a target edge that exists but is
                // non-finite, non-positive or inconsistent with its own bounds still rejects the whole table.
                !IsTargetEdgeCertificateSound(row.State, row.TargetEdge, row.Reason,
                    row.RequestedEdgeDemand, row.UpperBound.GetValueOrDefault(), row.Threshold.GetValueOrDefault()) ||
                (row.RequestedEdgeDemand &&
                 (row.State != "REQUIRES_REFINEMENT" ||
                  row.RequestedEdgeSplitPoint is not Point3d splitPoint || !DisplaceFacetMetrics.IsFinite(splitPoint) ||
                  !row.RequestedEdgeSplitLength.HasValue ||
                  !double.IsFinite(row.RequestedEdgeSplitLength.Value) ||
                  row.RequestedEdgeSplitLength.Value <= row.TargetEdge.GetValueOrDefault())) ||
                !DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, row.OriginalFaceIndex, row.W7FacetIdentity, out _) ||
                !validatedRows.TryAdd(new W5FacetKey(row.OriginalFaceIndex, row.W7FacetIdentity), row))
            {
                return false;
            }

            hasRefinementDemand |= row.State == "REQUIRES_REFINEMENT";
        }

        for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(mesh, faceIndex, out string[] identities) ||
                identities.Any(identity => !validatedRows.ContainsKey(new W5FacetKey(faceIndex, identity))))
            {
                return false;
            }
        }

        if (validatedRows.Count != expectedFacetCount ||
            !(requireCovered ? !hasRefinementDemand : coverage.State == "REQUIRES_REFINEMENT" && hasRefinementDemand))
        {
            return false;
        }

        rowsByFacet = validatedRows;
        return true;
    }

    /// <summary>
    /// The evidence-based owner of a failed mark: exactly one accepted demand region contains its parent facet.
    /// Zero or two matches return null, so an ambiguous failure keeps the old stop-and-publish ending.
    /// </summary>
    internal static (W5FacetKey Key, string? ExclusionKey)? FindAcceptedDemandOwner(
        IReadOnlyList<(W5FacetKey Key, int[] Region, string? ExclusionKey)> acceptedDemandRegions,
        int parentCurrentFace)
    {
        if (acceptedDemandRegions is null || parentCurrentFace < 0)
        {
            return null;
        }

        (W5FacetKey Key, string? ExclusionKey)? owner = null;
        foreach (var accepted in acceptedDemandRegions)
        {
            if (accepted.Region is null || Array.IndexOf(accepted.Region, parentCurrentFace) < 0)
            {
                continue;
            }

            if (owner.HasValue)
            {
                return null;
            }

            owner = (accepted.Key, accepted.ExclusionKey);
        }

        return owner;
    }

    /// <summary>What a planning refusal asks the pass to do, decided on the same evidence as a build-failure refusal.</summary>
    internal enum PlanningRefusalAction
    {
        /// <summary>Exactly one accepted demand owns the trialled facet and carries an established exclusion key.</summary>
        Isolate = 0,

        /// <summary>No owner, two owners, or no resolvable identity: keep today's stop-and-publish sentence.</summary>
        Stop = 1,

        /// <summary>The owning demand is already excluded on this Mesh; a second exclusion would hide the repeat.</summary>
        Repeat = 2,

        /// <summary>The isolation budget is spent; a further exclusion would outrun the number of accepted demands.</summary>
        Exhausted = 3
    }

    /// <summary>
    /// The exclusion key of a demand in the current Mesh: the original prepared face, the canonical facet identity and
    /// the facet's mesh vertex tokens. A split rewrites and renumbers faces, but every pass duplicates the Mesh and only
    /// appends vertices, so those tokens never move, and lineage keeps the original prepared face. Sibling facets of one
    /// split share the W7 identity, so the tokens are what keep two distinct demands apart. An unresolvable identity
    /// returns null because it cannot name a demand; an empty string would be one key shared by every such row.
    /// </summary>
    internal static string? DemandExclusionKey(
        Mesh mesh,
        int[] originalFaceByCurrent,
        int currentFace,
        string facetIdentity)
    {
        if (currentFace < 0 || currentFace >= originalFaceByCurrent.Length ||
            !DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, currentFace, facetIdentity, out int[] corners) ||
            corners.Length != 3)
        {
            return null;
        }

        return FacetExclusionKey(originalFaceByCurrent[currentFace], facetIdentity,
            corners[0], corners[1], corners[2]);
    }

    /// <summary>
    /// Applies the exclusion set to already-ordered demand rows. The key builder runs only while the set can exclude
    /// something, so a normal solve with no recorded exclusion never builds a per-row exclusion key and never reaches
    /// the facet-corner lookup inside it. An empty set excludes nothing, so the ordered rows pass through unchanged.
    /// </summary>
    internal static T[] FilterExcludedDemands<T>(
        T[] orderedDemands,
        HashSet<string> excludedDemands,
        Func<T, string?> exclusionKeyOf,
        Dictionary<string, int>? dropLedger = null)
    {
        if (excludedDemands.Count == 0)
        {
            return orderedDemands;
        }

        T[] kept = orderedDemands.Where(row => !IsDemandExcluded(excludedDemands, exclusionKeyOf(row))).ToArray();
        DisplaceReportingAndFacets.CountDrop(dropLedger, "excludedDemandDrops", orderedDemands.Length - kept.Length);
        return kept;
    }

    /// <summary>True only when a demand carries an established identity that this Mesh already excluded.</summary>
    internal static bool IsDemandExcluded(HashSet<string> excludedDemands, string? exclusionKey) =>
        !string.IsNullOrEmpty(exclusionKey) && excludedDemands.Contains(exclusionKey);

    /// <summary>Records one established isolation; an unattributable key is refused rather than shared.</summary>
    internal static void TryExcludeDemand(HashSet<string> excludedDemands, string? exclusionKey)
    {
        if (!string.IsNullOrEmpty(exclusionKey))
        {
            excludedDemands.Add(exclusionKey);
        }
    }

    /// <summary>
    /// The exclusion lifecycle: exclusions belong to the Mesh a failed build was planned on, so a committed pass that
    /// advances the current Mesh clears them and makes every demand eligible again on the new geometry.
    /// </summary>
    internal static void ClearDemandExclusionsOnMeshAdvance(HashSet<string> excludedDemands) =>
        excludedDemands.Clear();

    /// <summary>The renumbering-free part of the exclusion key, testable without a host Mesh.</summary>
    internal static string FacetExclusionKey(int originalPreparedFace, string facetIdentity,
        int vertexA, int vertexB, int vertexC) =>
        FormattableString.Invariant($"{originalPreparedFace}/{facetIdentity}/{vertexA},{vertexB},{vertexC}");

    internal static string DescribeBuildFacet(W5FacetKey facet) =>
        FormattableString.Invariant($"{facet.FaceIndex}/{facet.FacetIdentity}");

    internal static string DescribeBuildPoint(Point3d point) =>
        FormattableString.Invariant($"[{point.X:R},{point.Y:R},{point.Z:R}]");

    internal static string DescribeBuildPoint2d(Point2d point) =>
        FormattableString.Invariant($"[{point.X:R},{point.Y:R}]");

    internal static string DescribeBuildDouble(double value) =>
        value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
}
