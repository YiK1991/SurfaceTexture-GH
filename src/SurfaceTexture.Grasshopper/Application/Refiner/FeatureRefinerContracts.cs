using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// The observation-only reading of one triangle. No refinement decision reads this value: it exists so the Auto
/// ledger can count what was observed, what was proven, and what stayed unresolved for each triangle the pass
/// considered. The refinement result is bit-identical whether or not this assessment is computed.
/// </summary>
internal enum TriangleAssessmentState
{
    /// <summary>The pyramid bound over the triangle's whole projected UV box is below the observability bound.</summary>
    ProvableConstant,

    /// <summary>A planar triangle whose corner samples bound the pyramid range within the observability bound.</summary>
    ProvableAffine,

    /// <summary>Evidence is insufficient to prove either constant or affine behaviour.</summary>
    Estimated,

    /// <summary>The proven range exceeds the affine corner bounds, or the samples miss an interior feature.</summary>
    UnresolvedFeature,

    /// <summary>The triangle carries no resolved source identity, so nothing about it can be proven.</summary>
    SourceUnproven,
}

/// <summary>
/// One triangle's observation: the sampled range, the pyramid-proven range, the observability bound those two
/// are compared against, and whether the source identity and the vertex normals were resolved. Ranges are in
/// texture-sample units, the same unit as the processed field's 0..1 samples, not in model units.
/// </summary>
internal readonly struct TriangleAssessment
{
    internal TriangleAssessment(
        TriangleAssessmentState state,
        double observedRangeSamples,
        double exactRangeSamples,
        double provenBoundSamples,
        bool normalsAgree,
        bool sourceResolved,
        bool? usedExactBound = null)
    {
        State = state;
        ObservedRangeSamples = observedRangeSamples;
        ExactRangeSamples = exactRangeSamples;
        ProvenBoundSamples = provenBoundSamples;
        NormalsAgree = normalsAgree;
        SourceResolved = sourceResolved;
        UsedExactBound = usedExactBound;
    }

    internal TriangleAssessmentState State { get; }

    /// <summary>Max minus min over the same seven samples the decision already takes, in sample units.</summary>
    internal double ObservedRangeSamples { get; }

    /// <summary>
    /// The pyramid range at zero padding: the maximum over the active projected channels of the channel's own
    /// UV-box range. It bounds each channel separately, never the blended field, so the classifier also bounds
    /// the blend from the per-channel levels.
    /// </summary>
    internal double ExactRangeSamples { get; }

    /// <summary>The <c>minObservableDelta</c> of the decision, expressed in sample units.</summary>
    internal double ProvenBoundSamples { get; }

    /// <summary>The three vertex normals agree within the tilt whose chord sagitta is inside the curvature tolerance.</summary>
    internal bool NormalsAgree { get; }

    /// <summary>The triangle carries a resolved source face identity (<c>Tri.SourceFace &gt;= 0</c>).</summary>
    internal bool SourceResolved { get; }

    /// <summary>
    /// Which range source produced <see cref="ExactRangeSamples"/>: true when every active channel used the exact
    /// dilated-texel bound, false when any channel fell back to the pyramid, and null when no channel was queried.
    /// Only the Auto ledger reads it; no refinement decision does.
    /// </summary>
    internal bool? UsedExactBound { get; }
}

/// <summary>
/// What one triangle's feature localization produced. <see cref="FeatureLocalizationState.Localized"/> means the
/// participating chart coverage was enumerated; an empty candidate list still means only that the R4a index found no
/// candidate under its own rule, never that the triangle needs no refinement.
/// </summary>
internal enum FeatureLocalizationState
{
    /// <summary>The participating chart coverage was enumerated; the candidate list may legitimately be empty.</summary>
    Localized,

    /// <summary>No resolved declared source face, no valid corner source parameter, or no source probe.</summary>
    SourceUnproven,

    /// <summary>
    /// The corner normals blend placement charts and no participating chart is a stable, non-singular chart of the
    /// patch, so the blended projection cannot be inverted and is never approximated.
    /// </summary>
    NonPlanarProjection,

    /// <summary>The projected coverage or the corner source-parameter map is singular.</summary>
    DegenerateCoverage,

    /// <summary>The lazy R4a index would exceed the solve memory admission ledger before its first build.</summary>
    IndexNotAdmitted,
}

/// <summary>
/// The current material triangle a candidate was localized on, exactly as the refinement passes carry it: the three
/// staged vertex indices, the M0 face, the declared native source face and the declared source side. R5 proves a
/// candidate lies strictly inside this triangle through the candidate's own barycentric correspondence, never a
/// re-derived one.
/// </summary>
internal readonly struct CurrentTriangleIdentity
{
    internal CurrentTriangleIdentity(
        int v0,
        int v1,
        int v2,
        int origFace,
        int sourceFace,
        GeometrySourceSide sourceSide)
    {
        V0 = v0;
        V1 = v1;
        V2 = v2;
        OrigFace = origFace;
        SourceFace = sourceFace;
        SourceSide = sourceSide;
    }

    internal int V0 { get; }

    internal int V1 { get; }

    internal int V2 { get; }

    /// <summary>The staged prepared-Mesh face (<c>Tri.OrigFace</c>) the source evaluation was driven through.</summary>
    internal int OrigFace { get; }

    /// <summary>The declared native source face (<c>Tri.SourceFace</c>).</summary>
    internal int SourceFace { get; }

    /// <summary>The declared source side (<c>Tri.SourceSide</c>).</summary>
    internal GeometrySourceSide SourceSide { get; }
}

/// <summary>
/// One real processed-texture feature localized on a triangle's declared source: its repeat tile and texel, the
/// original-source evaluation behind it, the processed-field displacement there, and the measured
/// <c>E(q) = ||Phi(q) - M_current(q)||</c> where <c>Phi(q) = P0(q) + D(q)*N0(q)</c> and <c>M_current(q)</c> is the
/// current triangle's own displaced surface evaluated at the same source parameter q.
/// </summary>
internal readonly struct FeatureLocalizationCandidate
{
    internal FeatureLocalizationCandidate(
        CurrentTriangleIdentity triangle,
        double barycentricV0,
        double barycentricV1,
        double barycentricV2,
        int tileU,
        int tileV,
        int texelX,
        int texelY,
        TextureFeatureKind kind,
        int chart,
        int nativeFace,
        GeometrySourceSide side,
        Point2d sourceUv,
        Point3d sourcePoint,
        Vector3d sourceNormal,
        double fieldDisplacement,
        Point3d currentPoint,
        double residual)
    {
        Triangle = triangle;
        BarycentricV0 = barycentricV0;
        BarycentricV1 = barycentricV1;
        BarycentricV2 = barycentricV2;
        TileU = tileU;
        TileV = tileV;
        TexelX = texelX;
        TexelY = texelY;
        Kind = kind;
        Chart = chart;
        NativeFace = nativeFace;
        Side = side;
        SourceUv = sourceUv;
        SourcePoint = sourcePoint;
        SourceNormal = sourceNormal;
        FieldDisplacement = fieldDisplacement;
        CurrentPoint = currentPoint;
        Residual = residual;
    }

    /// <summary>The current triangle this candidate belongs to, with its staged identity.</summary>
    internal CurrentTriangleIdentity Triangle { get; }

    /// <summary>
    /// Barycentric weight of <c>Triangle.V0</c> at this candidate's source parameter; <c>Weight0 + Weight1 +
    /// Weight2 = 1</c>. These are the same weights the triangle's parameter correspondence uses, so R5 can prove
    /// strict interiority with them.
    /// </summary>
    internal double BarycentricV0 { get; }

    /// <summary>Barycentric weight of <c>Triangle.V1</c> at this candidate's source parameter.</summary>
    internal double BarycentricV1 { get; }

    /// <summary>Barycentric weight of <c>Triangle.V2</c> at this candidate's source parameter.</summary>
    internal double BarycentricV2 { get; }

    /// <summary>The integer repeat tile of the projection U axis this instance belongs to.</summary>
    internal int TileU { get; }

    /// <summary>The integer repeat tile of the projection V axis this instance belongs to.</summary>
    internal int TileV { get; }

    internal int TexelX { get; }

    internal int TexelY { get; }

    internal TextureFeatureKind Kind { get; }

    /// <summary>
    /// The placement chart this candidate was inverted through and attributed to: 0 = XY, 1 = XZ, 2 = YZ. It is the
    /// chart whose production |n|^4 weight dominates at the candidate's own source location.
    /// </summary>
    internal int Chart { get; }

    /// <summary>The native source face the original Source evaluated at the candidate parameter.</summary>
    internal int NativeFace { get; }

    internal GeometrySourceSide Side { get; }

    /// <summary>The candidate parameter on the declared source face, from the triangle's own affine chart.</summary>
    internal Point2d SourceUv { get; }

    /// <summary>The original-source point P0 at <see cref="SourceUv"/>; evaluated once per candidate.</summary>
    internal Point3d SourcePoint { get; }

    /// <summary>The original-source normal N0 at <see cref="SourceUv"/>.</summary>
    internal Vector3d SourceNormal { get; }

    /// <summary>The processed height field's displacement D at the candidate, measured, never the index value.</summary>
    internal double FieldDisplacement { get; }

    /// <summary>The current triangle's own displaced surface <c>M_current(q)</c> at this same source parameter.</summary>
    internal Point3d CurrentPoint { get; }

    /// <summary>
    /// <c>E(q) = ||P0 + D*N0 - M_current(q)||</c>: how much inserting this candidate's feature would reduce the
    /// current approximation error. D is applied exactly once, from the production processed field.
    /// </summary>
    internal double Residual { get; }
}

/// <summary>
/// The provenance and cost one <see cref="FeatureRefinerFeatureLocalizer.LocalizeTriangleFeatures"/> call actually
/// spent, plus every candidate it localized. <see cref="FeatureLocalizationResult.MaxResidual"/> is the largest
/// measured <see cref="FeatureLocalizationCandidate.Residual"/> in <see cref="FeatureLocalizationResult.Candidates"/>.
/// </summary>
internal sealed class FeatureLocalizationResult
{
    internal FeatureLocalizationState State { get; set; } = FeatureLocalizationState.Localized;

    /// <summary>The stated reason for a non-Localized state, or the empty string when the coverage was enumerated.</summary>
    internal string Reason { get; set; } = string.Empty;

    /// <summary>The largest per-chart integer repeat-tile count enumerated along U across the participating charts.</summary>
    internal int TilesU { get; set; }

    /// <summary>The largest per-chart integer repeat-tile count enumerated along V across the participating charts.</summary>
    internal int TilesV { get; set; }

    /// <summary>Every enumerated <c>(chart, TileU, TileV)</c> instance, summed over the participating charts.</summary>
    internal int TileInstances { get; set; }

    /// <summary>R4a <c>QueryFeatures</c> calls, one per enumerated participating chart/tile.</summary>
    internal int IndexQueries { get; set; }

    /// <summary>R4a <c>QueryFeatures</c> calls spent through the XY chart.</summary>
    internal int IndexQueriesXy { get; set; }

    /// <summary>R4a <c>QueryFeatures</c> calls spent through the XZ chart.</summary>
    internal int IndexQueriesXz { get; set; }

    /// <summary>R4a <c>QueryFeatures</c> calls spent through the YZ chart.</summary>
    internal int IndexQueriesYz { get; set; }

    /// <summary>Index candidates the per-tile queries examined, including those the triangle test rejected.</summary>
    internal int CandidatesVisited { get; set; }

    /// <summary>Original Source evaluations actually spent; bounded by the accepted candidates plus refused ones.</summary>
    internal int SourceEvaluations { get; set; }

    /// <summary>Processed height-field sample attempts actually spent.</summary>
    internal int HeightSamples { get; set; }

    /// <summary>
    /// Index candidates rejected by the forward physical phase check: a source point that does not project back into
    /// the candidate's own texel cell is not a demand for that texel.
    /// </summary>
    internal int ForwardPhaseRejects { get; set; }

    /// <summary>
    /// Index candidates rejected because the chart they were inverted through does not dominate the production blend
    /// at their own source location; a blended location has one dominant chart, never a guessed second one.
    /// </summary>
    internal int AttributionRejects { get; set; }

    internal double MaxResidual { get; set; }

    internal List<FeatureLocalizationCandidate> Candidates { get; } = new List<FeatureLocalizationCandidate>();
}
