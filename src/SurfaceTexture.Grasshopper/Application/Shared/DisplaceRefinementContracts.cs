using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>The first reason the selected W5 refinement route could not reach the edge postcondition.</summary>
internal enum DisplaceRefinementFailure
{
    InvalidInput,
    CoverageInputsNotQualified,
    CoverageUnknown,
    CoverageNotQualified,
    PlanningNotQualified,
    ResourceNotAdmitted,
    StaleCandidate,
    FinalCoverageNotQualified,
    NativeBuildNotQualified,
    StoragePrecisionNotQualified,
    SourceBirthNotQualified,
    SourceSeamNotQualified,
    UnsafeAdjacency
}

/// <summary>
/// The one solve-local IP-08-W5 source-birth certificate for a mutated refined Mesh. It is owned by the
/// current Compute and dies with it: it carries no durable registry, no public SourceMap, no GUID and no
/// second chart model. Every current refined face points at the original prepared face it was born from
/// (the IP-06 W7 physical facet owner), every current actual vertex carries its original source-face (u,v)
/// chart, and the original quad W7 diagonal is frozen so a later consumer can re-prove World/UV birth.
/// </summary>
internal sealed class W5RefinementBirth
{
    internal W5RefinementBirth(
        int originalFaceCount,
        int[] originalFaceByCurrentFace,
        int[] sourceFaceByCurrentFace,
        Point2d[]? sourceUvByCurrentVertex,
        int[] originalQuadDiagonalCornerByFace,
        double[] lambdaFlatByCurrentFaceCorner,
        int passes,
        bool[]? sourcePlacedByCurrentVertex = null,
        GeometrySourceSide[]? sourceSideByCurrentFace = null)
    {
        OriginalFaceCount = originalFaceCount;
        OriginalFaceByCurrentFace = (int[])originalFaceByCurrentFace.Clone();
        SourceFaceByCurrentFace = (int[])sourceFaceByCurrentFace.Clone();
        SourceUvByCurrentVertex = sourceUvByCurrentVertex is null
            ? null
            : (Point2d[])sourceUvByCurrentVertex.Clone();
        OriginalQuadDiagonalCornerByFace = (int[])originalQuadDiagonalCornerByFace.Clone();
        LambdaFlatByCurrentFaceCorner = (double[])lambdaFlatByCurrentFaceCorner.Clone();
        SourcePlacedByCurrentVertex = sourcePlacedByCurrentVertex is null
            ? null
            : (bool[])sourcePlacedByCurrentVertex.Clone();
        SourceSideByCurrentFace = sourceSideByCurrentFace is null
            ? null
            : (GeometrySourceSide[])sourceSideByCurrentFace.Clone();
        Passes = passes;
    }

    /// <summary>
    /// For each current refined Mesh vertex, whether that vertex was created by evaluating the original source
    /// surface rather than by the coarse chord. A surface vertex is validated against the surface; an inherited
    /// vertex keeps the chord rule.
    /// </summary>
    internal bool[]? SourcePlacedByCurrentVertex { get; }

    /// <summary>The number of faces the immutable original prepared Mesh held before the first W5 mutation.</summary>
    internal int OriginalFaceCount { get; }

    /// <summary>Original prepared Mesh face index for each current refined Mesh face.</summary>
    internal int[] OriginalFaceByCurrentFace { get; }

    /// <summary>Source BrepFace index for each current refined Mesh face (inherited from the original chart).</summary>
    internal int[] SourceFaceByCurrentFace { get; }

    /// <summary>
    /// Which side of the source face each current refined Mesh face belongs to. The side is inherited with the face
    /// identity, so a surface subdivided by W5 keeps saying which side it came from instead of losing that with the
    /// topology change.
    /// </summary>
    internal GeometrySourceSide[]? SourceSideByCurrentFace { get; }

    /// <summary>Original source-surface (u,v) chart for each current refined actual Mesh vertex.</summary>
    internal Point2d[]? SourceUvByCurrentVertex { get; }

    /// <summary>
    /// For each original prepared face, the second corner of the frozen IP-06 W7 world-shortest diagonal
    /// (the first corner is always a face's first corner), or <c>-1</c> for a triangle. Tie keeps AC.
    /// </summary>
    internal int[] OriginalQuadDiagonalCornerByFace { get; }

    /// <summary>
    /// Composed original-facet barycentric for every current FaceCorner, flat with a 4-component stride:
    /// index <c>((face * 4) + corner) * 4 + component</c>. The component count for a face's original facet
    /// is its original face corner count (3 or 4); unused components stay zero.
    /// </summary>
    internal double[] LambdaFlatByCurrentFaceCorner { get; }

    /// <summary>The number of W5 subdivision passes that produced this current topology.</summary>
    internal int Passes { get; }
}

/// <summary>Measured W3 facts bound to the exact current Mesh, whether or not it meets the error threshold.</summary>
internal sealed class DisplaceAccuracyReport
{
    /// <summary>Names this evidence so a reader can tell it apart from the sampled final-mesh error report.</summary>
    internal const string ScopeTag = "W3_THRESHOLD_CERTIFICATION_CURRENT_MESH";

    internal DisplaceAccuracyReport(
        double? observedResidual,
        double? certifiedUpperBound,
        double? partialUpperBound,
        int partialUpperBoundFacetCount,
        int examinedFacetCount,
        int coverageRowCount,
        int unestablishedIntervalFacetCount,
        int productionResolutionEndedAboveThresholdFacetCount,
        double? threshold,
        double? normalizedObservedResidual,
        double? normalizedUpperBound,
        int remainingUncertifiedFacets,
        double? effectiveEdge,
        bool certifiedToThreshold,
        string? limitation)
    {
        ObservedResidual = observedResidual;
        CertifiedUpperBound = certifiedUpperBound;
        PartialUpperBound = partialUpperBound;
        PartialUpperBoundFacetCount = partialUpperBoundFacetCount;
        ExaminedFacetCount = examinedFacetCount;
        CoverageRowCount = coverageRowCount;
        UnestablishedIntervalFacetCount = unestablishedIntervalFacetCount;
        ProductionResolutionEndedAboveThresholdFacetCount = productionResolutionEndedAboveThresholdFacetCount;
        Threshold = threshold;
        NormalizedObservedResidual = normalizedObservedResidual;
        NormalizedUpperBound = normalizedUpperBound;
        RemainingUncertifiedFacets = remainingUncertifiedFacets;
        EffectiveEdge = effectiveEdge;
        CertifiedToThreshold = certifiedToThreshold;
        Limitation = limitation;
    }

    internal double? ObservedResidual { get; }

    /// <summary>The bound for every examined facet, or null unless every examined facet has a coverage row and an established interval.</summary>
    internal double? CertifiedUpperBound { get; }

    /// <summary>The largest established interval bound; it covers only <see cref="PartialUpperBoundFacetCount"/> facets.</summary>
    internal double? PartialUpperBound { get; }

    internal int PartialUpperBoundFacetCount { get; }

    /// <summary>The facets the certification examined; a facet may have produced no coverage row.</summary>
    internal int ExaminedFacetCount { get; }

    /// <summary>The coverage rows the certification produced; fewer rows than examined facets mean it aborted.</summary>
    internal int CoverageRowCount { get; }

    /// <summary>True when a facet was examined without producing a coverage row, so the row set is incomplete.</summary>
    internal bool CertificationIncomplete => CoverageRowCount != ExaminedFacetCount;

    /// <summary>Facets whose own lower/upper interval was never established.</summary>
    internal int UnestablishedIntervalFacetCount { get; }

    /// <summary>Facets ended at production resolution while their established residual stayed above the threshold.</summary>
    internal int ProductionResolutionEndedAboveThresholdFacetCount { get; }

    internal double? Threshold { get; }

    internal double? NormalizedObservedResidual { get; }

    internal double? NormalizedUpperBound { get; }

    internal int RemainingUncertifiedFacets { get; }

    internal double? EffectiveEdge { get; }

    internal bool CertifiedToThreshold { get; }

    internal string? Limitation { get; }

    /// <summary>
    /// The certification evidence in one line, scoped to the exact current Mesh. It never widens a partial maximum
    /// into a model-wide bound, never declares the model bound ESTABLISHED when a facet produced no coverage row or
    /// when the certification state is not COVERED or REQUIRES_REFINEMENT, and never reports zero remaining
    /// uncertified facets while an interval is unestablished.
    /// </summary>
    internal string ToNativeMessage()
    {
        string Number(double value) => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture);
        string Count(int value) => value.ToString(System.Globalization.CultureInfo.InvariantCulture);
        string facets = Count(ExaminedFacetCount) + " examined facets";
        string bound;
        if (CertificationIncomplete)
        {
            bound = "certified upper bound for the model NOT ESTABLISHED: certification was incomplete, " +
                Count(CoverageRowCount) + " coverage rows for " + facets +
                ", and a facet without a coverage row is counted as uncertified";
        }
        else if (ExaminedFacetCount == 0)
        {
            bound = "certified upper bound for the model NOT ESTABLISHED: no coverage row was examined";
        }
        else if (CertifiedUpperBound is double certified)
        {
            bound = "certified upper bound for the model ESTABLISHED: " + Number(certified) + " over " + facets;
        }
        else
        {
            bound = "certified upper bound for the model NOT ESTABLISHED over " + facets;
        }

        string partial = CertifiedUpperBound is null && PartialUpperBound is double partialBound
            ? " The largest established interval bound is " + Number(partialBound) + " over " +
                Count(PartialUpperBoundFacetCount) + " of " + facets +
                "; it is a partial maximum and not a model-wide bound."
            : "";
        string threshold = Threshold is double thresholdValue
            ? " Threshold " + Number(thresholdValue) +
                (CertifiedToThreshold ? " was certified." : " was not certified for the model.")
            : "";
        string remaining = ExaminedFacetCount == 0
            ? " Remaining uncertified facets: not measured, because no examined facet carries a certificate."
            : " Remaining uncertified facets: " + Count(RemainingUncertifiedFacets) + " of " + facets +
                (UnestablishedIntervalFacetCount > 0 ? " (includes every facet with an unestablished interval)." : ".");
        string productionEnded = ProductionResolutionEndedAboveThresholdFacetCount > 0
            ? " Of those, " + Count(ProductionResolutionEndedAboveThresholdFacetCount) +
                " ended at production resolution while the established residual stayed above the threshold; a count " +
                "of non-COVERED rows alone would state 0 remaining uncertified."
            : "";
        string limitation = Limitation is null ? "" : " Limitation: " + Limitation + ".";
        return ScopeTag + ": " + bound + "." + partial + threshold + remaining + productionEnded + limitation;
    }
}
