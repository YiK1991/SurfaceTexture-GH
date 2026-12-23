using System;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Host;

internal enum GeometrySourceKind
{
    Mesh,
    Brep,
    Surface
}

internal enum GeometrySourceSide
{
    Surface,
    Front,
    Back
}

internal readonly record struct GeometrySourceEvaluation(
    int SourceFaceIndex,
    GeometrySourceSide Side,
    Point3d Point,
    Vector3d Normal);

internal enum GeometryExpectation
{
    Closed,
    Open
}

internal enum GeometryPreparationFailure
{
    MissingOwningDocument,
    MissingRhinoDocument,
    InvalidDocumentSettings,
    UnresolvedReference,
    UnsupportedSource,
    InvalidSource,
    EmptySource,
    MeshingFailed,
    InvalidWorkingMesh,
    InvalidDisplacementInput,
    DisplacementFailed,
    SourceEvaluationFailed,
    InputRunUnavailable,
    InputGeometryMissing,
    InputGeometryUnavailable,
    InputTextureMissing,
    InputTextureUnavailable,
    ComputeTextureMissing,
    InputSizeUUnavailable,
    InputSizeVUnavailable,
    InputSizeUInvalid,
    InputSizeVInvalid,
    InputHeightUnavailable,
    ComputeHeightUnavailable,
    InputHeightInvalid,
    InputRotationUnavailable,
    InputRotationInvalid,
    InputInvertUnavailable,
    InputNeutralInvalid,
    InputSmoothingUnavailable,
    InputSmoothingInvalid,
    InputBoundaryModeInvalid,
    InputCardinalityInvalid,
    GeometryBoundsUnavailable,
    GeometryBoundsDegenerate,
    SourceResourceLimitExceeded,
    AutoSpatialMappingInvalid,
    ExplicitMappingNotQualified,
    ReadinessMappingUnavailable,
    ReadinessTargetEdgeInvalid,
    ReadinessTargetEdgeWaiting,
    ReadinessHeightUnavailable,
    ReadinessMappingTopologyUnproven,
    ReadinessStateInconsistent,
    DisplaceMappingConflict,
    TextureDecodeFailed,
    DisplaceHeightInvalid,
    DisplaceSmoothingInvalid,
    DisplaceNeutralInvalid,
    DisplaceTargetEdgeInvalid,
    LegacyMappingRouteNotQualified,
    SpatialFieldConstructionFailed,
    QualityNumericalMarginUnqualified,
    QualityRefinementRejected,
    QualityCandidateUnavailable,
    QualitySourceBirthUnavailable,
    QualityFinalCoverageUnqualified,
    GeometryPreparationStateInconsistent,
    QualityGuardEdgeUnmeasurable,
    QualityGuardContractViolation,
    LocalRegionPayloadInvalid,
    LocalRegionMissing,
    LocalBoundaryModeInvalid,
    LocalModeUnsupported,
    LocalWidthInvalid,
    LocalMappingUnavailable,
    LocalInitialRegionResolveFailed,
    LocalGrowthAdmissionRefused,
    LocalBoundarySegmentPreparationFailed,
    LocalBoundaryConformFailed,
    LocalFreshRegionResolveFailed,
    LocalRegionInterfaceUnavailable,
    LocalCutRimPreparationFailed,
    LocalCutTopologyHandoffFailed,
    LocalSmoothTopologyHandoffFailed,
    LocalSmoothHandoffInvalid,
    LocalSmoothWeightsUnavailable,
    LocalDisplacementFailed,
    LocalStructureValidationFailed,
    WholeMappingUnavailable,
    WholeSpatialMappingUnavailable,
    WholeIdentityMismatch,
    WholeFieldUnavailable,
    WholeHeightInvalid,
    WholeNeutralInvalid,
    WholeStructureValidationFailed,
    ComputeResultUnavailable,
    ResultFailureCodeUnavailable,
    ResultPublicationUnavailable,
    ResultPublicationRejected
}

internal sealed class PreparedGeometryItem
{
    private bool _sourceEvaluationReleased;

    internal PreparedGeometryItem(
        GeometryItemIdentity identity,
        GeometrySourceKind sourceKind,
        GeometryExpectation expectation,
        GeometryDocumentSettings documentSettings,
        Mesh mesh,
        BrepSourceEvaluationMap? sourceEvaluationMap = null)
    {
        Identity = identity;
        SourceKind = sourceKind;
        Expectation = expectation;
        DocumentSettings = documentSettings;
        Mesh = mesh;
        SourceEvaluationMap = sourceEvaluationMap;
        sourceEvaluationMap?.BindPrepared(this, mesh);
    }

    internal GeometryItemIdentity Identity { get; }

    internal GeometrySourceKind SourceKind { get; }

    internal GeometryExpectation Expectation { get; }

    internal GeometryDocumentSettings DocumentSettings { get; }

    internal Mesh Mesh { get; }

    /// <summary>
    /// The solve-local source-evaluation sidecar for <see cref="Mesh"/>, or <c>null</c> when the
    /// source genuinely has none (a native Mesh source). A <c>null</c> sidecar means every
    /// source-face/UV/normal quantity is NOT_MEASURED for this item; it is never an empty chart or a zero.
    /// </summary>
    internal BrepSourceEvaluationMap? SourceEvaluationMap { get; }

    internal bool SourceEvaluationReleased => _sourceEvaluationReleased;

    /// <summary>
    /// Releases the Brep evaluator owned by this prepared item. The caller still owns and releases
    /// <see cref="Mesh"/> separately. A derived Prepared wrapper that merely carries the original
    /// sidecar cannot release its evaluator.
    /// </summary>
    internal void ReleaseSourceEvaluation()
    {
        if (_sourceEvaluationReleased)
        {
            return;
        }

        _sourceEvaluationReleased = true;
        SourceEvaluationMap?.ReleasePreparedOwner(this);
    }

    internal bool TryEvaluateSource(int meshFaceIndex, Point2d parameter, out GeometrySourceEvaluation evaluation)
    {
        evaluation = default;
        return SourceEvaluationMap is { } map &&
               map.TryEvaluateSource(this, meshFaceIndex, parameter, out evaluation);
    }


    internal bool TryEvaluateNative(
        int nativeFaceIndex,
        GeometrySourceSide side,
        Point2d nativeUv,
        out GeometrySourceEvaluation evaluation)
    {
        evaluation = default;
        return SourceEvaluationMap is { } map &&
               map.TryEvaluateNative(this, nativeFaceIndex, side, nativeUv, out evaluation);
    }
}

internal readonly record struct GeometryPreparationOutcome(
    PreparedGeometryItem? Prepared,
    GeometryPreparationFailure? Failure)
{
    internal static GeometryPreparationOutcome Success(PreparedGeometryItem prepared) =>
        new(prepared, null);

    internal static GeometryPreparationOutcome Failed(GeometryPreparationFailure failure) =>
        new(null, failure);
}

/// <summary>
/// The validated but NOT-yet-meshed raw source for one <see cref="GeometryItemInput"/>: every identity,
/// document-settings and source-validity check <see cref="GeometrySourcePreparer.Prepare"/> performs, minus the
/// eager <c>Mesh.CreateFromBrep</c> + <see cref="BrepSourceEvaluationMap.TryBuildOwned"/> work. It owns the single
/// duplicated raw Rhino object and releases it exactly once from <see cref="Dispose"/>.
/// </summary>
internal sealed class RawGeometrySource : IDisposable
{
    private Mesh? _mesh;
    private Brep? _brep;
    private Extrusion? _extrusion;
    private Surface? _surface;
    private Box? _box;
    private bool _disposed;

    internal RawGeometrySource(
        GeometryItemIdentity identity,
        GeometrySourceKind sourceKind,
        GeometryExpectation expectation,
        GeometryDocumentSettings documentSettings,
        Mesh? mesh,
        Brep? brep,
        Extrusion? extrusion,
        Surface? surface,
        Box? box)
    {
        Identity = identity;
        SourceKind = sourceKind;
        Expectation = expectation;
        DocumentSettings = documentSettings;
        _mesh = mesh;
        _brep = brep;
        _extrusion = extrusion;
        _surface = surface;
        _box = box;
    }

    internal GeometryItemIdentity Identity { get; }

    internal GeometrySourceKind SourceKind { get; }

    internal GeometryExpectation Expectation { get; }

    internal GeometryDocumentSettings DocumentSettings { get; }

    /// <summary>The owned duplicated Mesh, or <c>null</c> when this source is not a native Mesh source.</summary>
    internal Mesh? Mesh => _mesh;

    /// <summary>The owned duplicated Brep, or <c>null</c>. For a <c>GH_Surface</c> source this is the retained sphere Brep.</summary>
    internal Brep? Brep => _brep;

    /// <summary>
    /// The owned <see cref="Surface"/> for a native surface source, or <c>null</c>. A <c>GH_Surface</c> delivery
    /// retains its Brep instead, and extracts its underlying Surface only inside <see cref="MaterializeSeedMesh"/>,
    /// so reading this property never pays an eager extraction.
    /// </summary>
    internal Surface? Surface => _surface;

    /// <summary>
    /// Runs the one eager meshing pass this source would have paid during preparation: the same
    /// <c>PrepareMesh</c>/<c>PrepareBrep</c>/<c>PrepareExtrusion</c>/<c>PrepareSurface</c>/<c>PrepareBox</c>
    /// chain <see cref="GeometrySourcePreparer.Prepare"/> uses, so callers that need a working Mesh fall back to
    /// byte-identical behaviour. Only one materialisation is permitted per instance.
    /// </summary>
    internal GeometryPreparationOutcome MaterializeSeedMesh(double? requestedMaximumEdge = null)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        if (_mesh is { } ownedMesh)
        {
            // The working Mesh IS this duplicated Mesh; ownership transfers to the Prepared item only when
            // preparation succeeded. A rejected Mesh (EmptySource / InvalidSource / InvalidWorkingMesh) stays
            // owned by this source so Dispose() still releases it deterministically.
            GeometryPreparationOutcome outcome = GeometrySourcePreparer.PrepareMesh(Identity, DocumentSettings, ownedMesh);
            if (outcome.Prepared is not null)
            {
                _mesh = null;
            }

            return outcome;
        }

        if (_brep is { } ownedBrep)
        {
            if (SourceKind == GeometrySourceKind.Surface)
            {
                // A GH_Surface delivery is prepared from its extracted underlying Surface, exactly as the
                // eager PrepareCore did, so SourceKind.Surface + TryBuildOwnedSurface parity is preserved.
                Surface? extracted = ownedBrep.Faces.Count == 1
                    ? ownedBrep.Faces[0].UnderlyingSurface()
                    : null;
                if (extracted is null)
                {
                    return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidSource);
                }

                try
                {
                    return GeometrySourcePreparer.PrepareSurface(
                        Identity, DocumentSettings, extracted, requestedMaximumEdge);
                }
                finally
                {
                    extracted.Dispose();
                }
            }

            return GeometrySourcePreparer.PrepareBrep(Identity, DocumentSettings, ownedBrep, requestedMaximumEdge);
        }

        if (_extrusion is { } ownedExtrusion)
        {
            return GeometrySourcePreparer.PrepareExtrusion(
                Identity, DocumentSettings, ownedExtrusion, requestedMaximumEdge);
        }

        if (_box is { } ownedBox)
        {
            return GeometrySourcePreparer.PrepareBox(Identity, DocumentSettings, ownedBox, requestedMaximumEdge);
        }

        if (_surface is { } ownedSurface)
        {
            return GeometrySourcePreparer.PrepareSurface(Identity, DocumentSettings, ownedSurface, requestedMaximumEdge);
        }

        return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.UnsupportedSource);
    }

    public void Dispose()
    {
        if (_disposed)
        {
            return;
        }

        _disposed = true;
        _mesh?.Dispose();
        _mesh = null;
        _surface?.Dispose();
        _surface = null;
        _brep?.Dispose();
        _brep = null;
        _extrusion?.Dispose();
        _extrusion = null;
        _box = null;
    }
}

internal readonly record struct GeometryRawSourceOutcome(
    RawGeometrySource? RawSource,
    GeometryPreparationFailure? Failure)
{
    internal static GeometryRawSourceOutcome Success(RawGeometrySource rawSource) =>
        new(rawSource, null);

    internal static GeometryRawSourceOutcome Failed(GeometryPreparationFailure failure) =>
        new(null, failure);
}
