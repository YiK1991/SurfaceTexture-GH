using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Solve-local inputs for the one IP-08 internal Local Compute caller. It carries the current GH geometry
/// item, the current source-space W6 <see cref="RegionDefinition"/> (already revalidated by the caller),
/// the current Smooth mode and Width control, the accepted IP-05 texture source and the certified IP-03
/// AutoSpatial Mapping.
/// </summary>
internal sealed class DisplaceLocalComputeInputs
{
    internal GeometryItemInput? Geometry { get; set; }

    internal RegionDefinition? Region { get; set; }

    internal LocalBoundaryMode Mode { get; set; }

    internal double Width { get; set; }

    internal TextureSource? Texture { get; set; }

    internal AutoSpatialMappingDefinition? SpatialMappingDefinition { get; set; }

    internal bool AutoTargetEdge { get; set; }

    /// <summary>Manual Target Edge; ignored when <see cref="AutoTargetEdge"/> is set.</summary>
    internal double? RequestedEdge { get; set; }

    internal double Height { get; set; }

    internal bool HeightPresent { get; set; }

    internal double Smoothing { get; set; }

    internal bool Invert { get; set; }

    internal TextureNeutral Neutral { get; set; }
}

/// <summary>
/// The one IP-08 internal Local Compute caller (Owner §12.16.3 IP08-W7 / §12.11 / §12.11.1 / §12.16.3a G4).
/// It strings the accepted stages in the Owner's fixed order into exactly one current result:
/// IP-03 base Mapping capability -> IP-08 W3/W4/W5 refinement -> IP-06 initial resolve -> same-CostLimit
/// pending-growth sanity -> IP-07 C2 conform -> fresh IP-06 resolve -> IP-07 W3/W4/W5 interface /
/// final-Local-topology prep -> IP-03 final Mapping -> IP-02 sample -> IP-08 seam eligibility filtered by the
/// same IP-07 Local construction facts -> the frozen W6 witness/tolerance -> IP-07 Local displacement /
/// finalization -> IP-01/IP-07 final structural validation. Any failure returns one empty Result and never
/// publishes a partial Mesh.
/// </summary>
internal static class DisplaceLocalCompute
{
    internal static GeometryItemResult? Execute(DisplaceLocalComputeInputs inputs)
    {
        if (inputs?.Geometry is not { } geometry)
        {
            return null;
        }

        var identity = geometry.Identity;
        if (inputs.Region is not { } submittedDefinition)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalRegionMissing);
        }

        if (!HasPayload(submittedDefinition))
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalRegionPayloadInvalid);
        }

        if (inputs.Mode != LocalBoundaryMode.Cut && inputs.Mode != LocalBoundaryMode.Smooth)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalBoundaryModeInvalid);
        }

        if (inputs.Mode == LocalBoundaryMode.Smooth &&
            (!double.IsFinite(inputs.Width) || inputs.Width <= 0.0))
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalWidthInvalid);
        }

        if (inputs.SpatialMappingDefinition is not { } spatial)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalMappingUnavailable);
        }

        if (inputs.Mode != LocalBoundaryMode.Smooth)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalModeUnsupported);
        }

        if (inputs.Texture is null)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.ComputeTextureMissing);
        }

        if (!inputs.HeightPresent)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.ComputeHeightUnavailable);
        }

        if (!double.IsFinite(inputs.Height))
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.DisplaceHeightInvalid);
        }

        if (!double.IsFinite(inputs.Smoothing) || inputs.Smoothing < 0.0)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.DisplaceSmoothingInvalid);
        }

        if (inputs.Neutral != TextureNeutral.Black && inputs.Neutral != TextureNeutral.MidGray)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.DisplaceNeutralInvalid);
        }

        if (!inputs.AutoTargetEdge &&
            (inputs.RequestedEdge is not { } manualEdge || !double.IsFinite(manualEdge) || manualEdge <= 0.0))
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.DisplaceTargetEdgeInvalid);
        }

        TextureField decodedField;
        try
        {
            decodedField = inputs.Texture.ResolveCurrentField();
        }
        catch (Exception exception)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.TextureDecodeFailed,
                failureDetail: exception.GetType().Name + ": " + exception.Message);
        }

        SpatialProjectionField processedField;
        try
        {
            processedField = new SpatialProjectionField(decodedField, inputs.Smoothing, inputs.Invert);
        }
        catch (Exception exception)
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.SpatialFieldConstructionFailed,
                failureDetail: exception.GetType().Name + ": " + exception.Message);
        }

        var preparation = GeometrySourcePreparer.Prepare(geometry);
        if (preparation.Prepared is not { } prepared)
        {
            return GeometryItemResult.Failed(
                identity,
                preparation.Failure ?? GeometryPreparationFailure.GeometryPreparationStateInconsistent);
        }

        if (!DisplaceQuality.TryComputeSpatialNumericalMargin(
                prepared.Mesh, spatial, decodedField, inputs.Height, prepared.DocumentSettings.AbsoluteTolerance,
                out double numericalMargin, out _, out _))
        {
            return GeometryItemResult.Failed(identity, GeometryPreparationFailure.QualityNumericalMarginUnqualified);
        }

        // Objects owned by this call that must be released exactly once; the returned Result Mesh never is.
        Mesh? ownedRefinedMesh = null;
        Mesh? ownedConformedMesh = null;
        Mesh? ownedRimMesh = null;
        try
        {
            var refinement = DisplaceQuality.Refine(
                prepared.Mesh,
                spatial: spatial,
                decodedField: decodedField,
                processedField: processedField,
                neutral: inputs.Neutral,
                height: inputs.Height,
                documentTolerance: prepared.DocumentSettings.AbsoluteTolerance,
                numericalMargin: numericalMargin,
                contentIdentity: inputs.Texture.ContentIdentity,
                sourceMap: prepared.SourceEvaluationMap,
                scope: DisplaceQualityScope.Local);
            Mesh? refinedMesh = refinement.Mesh;
            if (refinedMesh is not null && !ReferenceEquals(refinedMesh, prepared.Mesh))
            {
                ownedRefinedMesh = refinedMesh;
            }

            // One publication rule for every scope: a refinement that stops (accuracy-limited or otherwise)
            // still leaves the caller-owned current Mesh publishable. Only the absence of every Mesh is a
            // structural failure, so no refinement state can decide publication here.
            if (refinedMesh is null)
            {
                return GeometryItemResult.Failed(
                    identity, GeometryPreparationFailure.QualityCandidateUnavailable, refinement.Failure);
            }

            BrepSourceEvaluationMap? preConformMap = prepared.SourceEvaluationMap;
            if (refinement.Passes > 0 && prepared.SourceEvaluationMap is not null)
            {
                if (refinement.Birth is not { SourceUvByCurrentVertex: not null } w5Birth)
                {
                    return GeometryItemResult.Failed(identity, GeometryPreparationFailure.QualitySourceBirthUnavailable);
                }

                preConformMap = new BrepSourceEvaluationMap(
                    w5Birth.SourceFaceByCurrentFace, w5Birth.SourceUvByCurrentVertex);
            }

            var currentPrepared = ReferenceEquals(refinedMesh, prepared.Mesh) &&
                                  ReferenceEquals(preConformMap, prepared.SourceEvaluationMap)
                ? prepared
                : new PreparedGeometryItem(
                    identity, prepared.SourceKind, prepared.Expectation, prepared.DocumentSettings,
                    refinedMesh, preConformMap);
            // IP-06 initial resolve on the current geometry, then the one same-CostLimit pending-growth
            // sanity before the first C2 native mutation.
            ResolvedRegion initialRegion;
            if (!TryResolveInitial(submittedDefinition, currentPrepared, refinedMesh, out initialRegion))
            {
                return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalInitialRegionResolveFailed);
            }

            if (!PendingGrowthFits(refinedMesh, inputs.RequestedEdge, inputs.AutoTargetEdge, initialRegion))
            {
                return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalGrowthAdmissionRefused);
            }

            // The verified post-W5 chart is delivered only within this solve; the original #430 map remains
            // immutable for CP1.
            var conformInput = GeometryItemResult.Succeeded(currentPrepared);

            // IP-07 W2 C2 conform. An empty segment set is the accepted H0 no-change route: the current
            // topology is already the conformed topology and no mapping/region derivative is invalidated.
            if (!LocalBoundaryConform.TryPrepareCertifiedSegments(
                    conformInput, refinedMesh, submittedDefinition, initialRegion, out var certified,
                    out var prepareFailure))
            {
                return GeometryItemResult.Failed(
                    identity,
                    GeometryPreparationFailure.LocalBoundarySegmentPreparationFailed,
                    failureDetail: prepareFailure);
            }

            var currentMesh = refinedMesh;
            var currentKind = prepared.SourceKind;
            var currentExpectation = prepared.Expectation;
            BrepSourceEvaluationMap? currentSourceMap = preConformMap;
            ConformedBrepCp0Proof? cp0 = null;
            if (certified.Length > 0)
            {
                try
                {
                    if (preConformMap is null ||
                        !TryConformC2(submittedDefinition, initialRegion, currentPrepared, prepared.Mesh,
                            preConformMap, refinement.Birth, certified,
                            out var conformedMesh, out var conformedSourceMap, out cp0))
                    {
                        return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalBoundaryConformFailed);
                    }

                    ownedConformedMesh = conformedMesh;
                    currentMesh = conformedMesh!;
                    currentSourceMap = conformedSourceMap;
                }
                finally
                {
                    // The W1 certificate polylines are caller-owned and consumed by the C2 materializer.
                    foreach (var interval in certified)
                    {
                        interval.Polyline?.Dispose();
                    }
                }
            }

            // Fresh IP-06 resolve against the (conformed or unchanged) current topology. With no C2 conform
            // the current native topology is byte-identical to the one the Resolve already certified, so the
            // H0/no-change route retains that current Region instead of re-entering the original initial map.
            ResolvedRegion freshRegion;
            if (certified.Length == 0)
            {
                freshRegion = initialRegion;
            }
            else if (!TryResolveFresh(submittedDefinition, currentPrepared, currentMesh, currentSourceMap, cp0,
                         out freshRegion))
            {
                return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalFreshRegionResolveFailed);
            }

            // IP-07 W3 component-aware interface extraction over the fresh hard membership.
            if (!LocalRegionInterface.TryExtract(currentMesh, freshRegion, out var extraction, out var interfaceFailure))
            {
                return GeometryItemResult.Failed(
                    identity,
                    GeometryPreparationFailure.LocalRegionInterfaceUnavailable,
                    failureDetail: interfaceFailure);
            }

            // IP-07 W4/W5 interface + final Local-topology preparation. Cut completes the exact rim; Smooth
            // keeps the conformed topology. Only the same-operation construction facts are retained.
            LocalTopologyHandoff? handoff;
            if (inputs.Mode == LocalBoundaryMode.Cut)
            {
                Mesh? rimMesh = null;
                CutRimFacts? cutFacts = null;
                if (extraction.InterfaceEdgeCount > 0 &&
                    !LocalCutRim.TryPrepare(currentMesh, extraction, out rimMesh, out cutFacts, out var rimFailure))
                {
                    return GeometryItemResult.Failed(
                        identity,
                        GeometryPreparationFailure.LocalCutRimPreparationFailed,
                        failureDetail: rimFailure);
                }

                // A component-complete / outside-only Cut has no interface and therefore no rim mutation.
                var finalMesh = rimMesh ?? currentMesh;
                ownedRimMesh = rimMesh;
                if (!LocalTopologyHandoffFactory.TryBuildCut(
                        finalMesh, cutFacts, extraction,
                        prepared.DocumentSettings.AbsoluteTolerance, out handoff, out var cutHandoffFailure) || handoff is null)
                {
                    return GeometryItemResult.Failed(
                        identity,
                        GeometryPreparationFailure.LocalCutTopologyHandoffFailed,
                        failureDetail: cutHandoffFailure);
                }
            }
            else
            {
                if (!LocalTopologyHandoffFactory.TryBuildSmooth(currentMesh, extraction, out handoff, out var smoothHandoffFailure) ||
                    handoff is null)
                {
                    return GeometryItemResult.Failed(
                        identity,
                        GeometryPreparationFailure.LocalSmoothTopologyHandoffFailed,
                        failureDetail: smoothHandoffFailure);
                }
            }

            // AutoSpatial evaluates one world-space field at each native topology continuity location, so it
            // does not need planar per-face mapping or the planar seam witness. Smooth supplies the same
            // operation-local topology weights used by the accepted Local boundary path.
            if (handoff.Mode != LocalBoundaryMode.Smooth || handoff.LocalExtraction is not { } finalExtraction)
            {
                return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalSmoothHandoffInvalid);
            }

            if (!LocalSmooth.TryBuildWeights(
                    handoff.FinalMesh, finalExtraction, inputs.Width, out var spatialWeights, out var weightFailure) ||
                spatialWeights is null)
            {
                return GeometryItemResult.Failed(
                    identity,
                    GeometryPreparationFailure.LocalSmoothWeightsUnavailable,
                    failureDetail: weightFailure);
            }

            if (!MeshDisplacement.TryApplySpatial(
                    handoff.FinalMesh, spatial, processedField, inputs.Neutral, inputs.Height,
                    spatialWeights.EffectiveWeights, continuityPartitions: null, out var displaced) ||
                displaced is null)
            {
                return GeometryItemResult.Failed(identity, GeometryPreparationFailure.LocalDisplacementFailed);
            }

            // IP-01/IP-07 one final structural validation before the ONE current Result is published.
            if (!LocalStructuralValidation.TryValidate(
                    prepared.Mesh, displaced, null, identity, currentKind, currentExpectation,
                    prepared.DocumentSettings, out _, out var structuralFailure))
            {
                displaced.Dispose();
                return GeometryItemResult.Failed(
                    identity,
                    GeometryPreparationFailure.LocalStructureValidationFailed,
                    failureDetail: structuralFailure.ToString());
            }

            return GeometryItemResult.Succeeded(new PreparedGeometryItem(
                identity, currentKind, currentExpectation, prepared.DocumentSettings, displaced,
                sourceEvaluationMap: null)).WithAccuracyReport(refinement.AccuracyReport);
        }
        finally
        {
            // The detached working Mesh, the C2 conformed candidate and the W4 rim Mesh are caller-owned; the
            // IP-04 result Mesh is a distinct object transferred to the caller.
            if (ownedRimMesh is not null && !ReferenceEquals(ownedRimMesh, prepared.Mesh) &&
                !ReferenceEquals(ownedRimMesh, ownedConformedMesh) &&
                !ReferenceEquals(ownedRimMesh, ownedRefinedMesh))
            {
                ownedRimMesh.Dispose();
            }

            if (ownedConformedMesh is not null && !ReferenceEquals(ownedConformedMesh, prepared.Mesh) &&
                !ReferenceEquals(ownedConformedMesh, ownedRefinedMesh))
            {
                ownedConformedMesh.Dispose();
            }

            if (ownedRefinedMesh is not null && !ReferenceEquals(ownedRefinedMesh, prepared.Mesh))
            {
                ownedRefinedMesh.Dispose();
            }

            prepared.Mesh.Dispose();
        }
    }

    private static bool HasPayload(RegionDefinition definition)
        => definition.Area is not null || definition.Boundary is not null;

    /// <summary>
    /// IP-06 initial resolve on the current working Mesh. Mesh targets use the Mesh entries; Brep targets use
    /// the Brep entries. Any mode/kind pair outside the accepted resolver entries fails closed.
    /// </summary>
    private static bool TryResolveInitial(
        RegionDefinition definition,
        PreparedGeometryItem prepared,
        Mesh currentMesh,
        out ResolvedRegion region)
    {
        region = default;
        if (definition.Mode == RegionDefinitionMode.Area)
        {
            return prepared.SourceKind switch
            {
                GeometrySourceKind.Mesh => RegionResolver.TryResolveInitialMesh(definition, currentMesh, out region),
                GeometrySourceKind.Brep => RegionResolver.TryResolveInitialBrep(
                    definition, GeometryItemResult.Succeeded(prepared), out region),
                _ => false
            };
        }

        return prepared.SourceKind switch
        {
            GeometrySourceKind.Mesh => RegionResolver.TryResolveBoundaryMesh(
                definition, currentMesh, prepared.DocumentSettings.AbsoluteTolerance, out region),
            GeometrySourceKind.Brep => RegionResolver.TryResolveInitialBrepBoundary(
                definition, GeometryItemResult.Succeeded(prepared), out region),
            _ => false
        };
    }

    /// <summary>
    /// IP-07 W2 C2 conform: the accepted C2 materializer over the W1 certified intervals. C1 is never
    /// source-promotable (no explicit birth), so the only accepted route is C2.
    /// </summary>
    private static bool TryConformC2(
        RegionDefinition definition,
        ResolvedRegion region,
        PreparedGeometryItem prepared,
        Mesh originalPreparedMesh,
        BrepSourceEvaluationMap preConformMap,
        W5RefinementBirth? w5Birth,
        LocalBoundaryConform.CertifiedInterval[] certified,
        out Mesh? conformed,
        out BrepSourceEvaluationMap? conformedSourceMap,
        out ConformedBrepCp0Proof? cp0)
    {
        conformed = null;
        conformedSourceMap = null;
        cp0 = null;
        if (prepared.SourceEvaluationMap is null)
        {
            // C2 needs the immutable original #430 chart for CP1; a Mesh target has none.
            return false;
        }

        var route = LocalBoundaryConform.TryQualifyC1(
            prepared.Mesh, certified, prepared.DocumentSettings.AbsoluteTolerance, out var pieces, out _);
        foreach (var piece in pieces)
        {
            piece?.Dispose();
        }

        if (route != BoundaryConformRoute.C2)
        {
            return false;
        }

        // The W2 candidate is held here until CP0 accepts it. A producer failure already disposed its own
        // object and left the out Mesh null, so the local finally disposes exactly one still-owned candidate.
        Mesh? candidate = null;
        try
        {
            if (!LocalBoundaryConform.TryMaterializeC2(
                    prepared.Mesh,
                    preConformMap,
                    certified,
                    definition.Mode == RegionDefinitionMode.Area ? region.BoundaryComponents : null,
                    definition.Boundary,
                    prepared.DocumentSettings.AbsoluteTolerance,
                    out candidate,
                    out var candidateMap,
                    out var intervalFacts,
                    out var materializeFailure) ||
                candidate is null || candidateMap is null)
            {
                return false;
            }

            if (!TryBuildCp0(prepared, originalPreparedMesh, w5Birth, intervalFacts, candidate, out var proof))
            {
                return false;
            }

            // Clearing candidate is the one ownership-transfer marker: the caller now owns the Mesh.
            conformedSourceMap = candidateMap;
            cp0 = proof;
            conformed = candidate;
            candidate = null;
            return true;
        }
        finally
        {
            candidate?.Dispose();
        }
    }

    /// <summary>
    /// Constructs the one existing CP0 proof from the same-solve W2 candidate birth and native paths. The
    /// W1 certified intervals are already paired to the W2 <c>C2IntervalFact</c> by the materializer; this
    /// caller only rejects a candidate missing its birth, its native path, or its original W1 World bound
    /// before handing the proof to CP1. A dummy CP0, a Boolean qualification or an invented source-t is never
    /// created, and the W2 total WorldBound is never substituted for the original W1 bound.
    /// </summary>
    private static bool TryBuildCp0(
        PreparedGeometryItem prepared,
        Mesh originalPreparedMesh,
        W5RefinementBirth? w5Birth,
        LocalBoundaryConform.C2IntervalFact[] intervalFacts,
        Mesh conformed,
        out ConformedBrepCp0Proof? cp0)
    {
        cp0 = null;
        if (prepared.SourceEvaluationMap is not { } originalMap ||
            intervalFacts is null || intervalFacts.Length == 0 ||
            intervalFacts[0].CandidateBirth is not { } birth)
        {
            return false;
        }

        var faceCount = conformed.Faces.Count;
        if (birth.SourceFaces.Count != faceCount || birth.ParentFacets.Count != faceCount ||
            birth.Faces.Count != faceCount || birth.VertexUvs.Count != conformed.Vertices.Count)
        {
            return false;
        }

        int[] preConformSourceFaceByFace;
        Point2d[] preConformSourceUvByVertex;
        if (w5Birth is null)
        {
            preConformSourceFaceByFace = originalMap.SourceFaceIndexByMeshFace.ToArray();
            preConformSourceUvByVertex = originalMap.SurfaceParameterByMeshVertex.ToArray();
        }
        else if (w5Birth.SourceUvByCurrentVertex is { } w5Uvs &&
                 w5Birth.SourceFaceByCurrentFace.Length == prepared.Mesh.Faces.Count &&
                 w5Uvs.Length == prepared.Mesh.Vertices.Count)
        {
            preConformSourceFaceByFace = w5Birth.SourceFaceByCurrentFace;
            preConformSourceUvByVertex = w5Uvs;
        }
        else
        {
            return false;
        }

        var faceSlots = new int[faceCount];
        var parentFacets = new int[faceCount];
        var actualCorners = new int[faceCount][];
        var topologyCorners = new int[faceCount][];
        for (var face = 0; face < faceCount; face++)
        {
            var faceBirth = birth.Faces[face];
            if (faceBirth is null || faceBirth.FaceSlot != face ||
                faceBirth.SourceFace != birth.SourceFaces[face] ||
                faceBirth.ParentFacet != birth.ParentFacets[face])
            {
                return false;
            }

            faceSlots[face] = faceBirth.FaceSlot;
            parentFacets[face] = birth.ParentFacets[face];
            actualCorners[face] = faceBirth.ActualCorners.ToArray();
            topologyCorners[face] = faceBirth.TopologyCorners.ToArray();
        }

        var nativePaths = new List<ConformedBrepCp0NativePath>(intervalFacts.Length);
        foreach (var fact in intervalFacts)
        {
            if (!TryBuildCp0NativePath(conformed, fact, out var path))
            {
                return false;
            }

            nativePaths.Add(path);
        }

        cp0 = new ConformedBrepCp0Proof(
            prepared.Mesh,
            originalPreparedMesh,
            originalMap,
            preConformSourceFaceByFace,
            preConformSourceUvByVertex,
            faceSlots,
            parentFacets,
            actualCorners,
            topologyCorners,
            nativePaths,
            w5Birth);
        return true;
    }

    private static bool TryBuildCp0NativePath(
        Mesh conformed,
        LocalBoundaryConform.C2IntervalFact fact,
        out ConformedBrepCp0NativePath path)
    {
        path = null!;
        if (fact.CandidateBirth is null || !fact.CompleteCandidate ||
            fact.NativePath is null || fact.NativePath.Count != fact.EdgeCount ||
            fact.NativePath.Count == 0 ||
            fact.SourceFace < 0 || fact.ParentFacet < 0 ||
            !double.IsFinite(fact.Start) || !double.IsFinite(fact.End) || fact.Start == fact.End ||
            !double.IsFinite(fact.OriginalWorldBound) || fact.OriginalWorldBound < 0.0 ||
            !fact.WorldStart.IsValid || !fact.WorldEnd.IsValid)
        {
            return false;
        }

        var boundaryPath = fact.Mode == RegionDefinitionMode.Boundary;
        var edgeIndices = new int[fact.NativePath.Count];
        var sStarts = new double[fact.NativePath.Count];
        var sEnds = new double[fact.NativePath.Count];
        var previousS = 0.0;
        for (var index = 0; index < fact.NativePath.Count; index++)
        {
            var edge = fact.NativePath[index];
            if (edge.EdgeIndex < 0 || edge.EdgeIndex >= conformed.TopologyEdges.Count ||
                !double.IsFinite(edge.S0) || !double.IsFinite(edge.S1) ||
                edge.S0 != previousS || !(edge.S1 > edge.S0) || edge.S1 > 1.0)
            {
                return false;
            }

            edgeIndices[index] = edge.EdgeIndex;
            sStarts[index] = edge.S0;
            sEnds[index] = edge.S1;
            previousS = edge.S1;
        }

        if (previousS != 1.0)
        {
            return false;
        }

        path = new ConformedBrepCp0NativePath(
            boundaryPath,
            fact.SourceFace,
            fact.ParentFacet,
            boundaryPath ? fact.Step : -1,
            fact.Constraint,
            fact.Span,
            fact.Start,
            fact.End,
            fact.WorldStart,
            fact.WorldEnd,
            fact.OriginalWorldBound,
            edgeIndices,
            sStarts,
            sEnds);
        return true;
    }

    /// <summary>
    /// Fresh IP-06 resolve against the current conformed topology. After a real C2 conform the resolver
    /// consumes the explicit solve-local source relation and the same-solve CP0 proof; the H0/no-C2 route is
    /// retained by the caller and never re-enters this entry. The legacy non-CP0 strict overloads remain in
    /// <see cref="RegionResolver"/> for their own consumer contexts.
    /// </summary>
    private static bool TryResolveFresh(
        RegionDefinition definition,
        PreparedGeometryItem prepared,
        Mesh currentMesh,
        BrepSourceEvaluationMap? currentSourceMap,
        ConformedBrepCp0Proof? cp0,
        out ResolvedRegion region)
    {
        region = default;
        if (prepared.SourceKind != GeometrySourceKind.Brep ||
            currentSourceMap is null || cp0 is null ||
            !double.IsFinite(prepared.DocumentSettings.AbsoluteTolerance) ||
            prepared.DocumentSettings.AbsoluteTolerance <= 0.0)
        {
            return false;
        }

        if (definition.Mode == RegionDefinitionMode.Area)
        {
            return RegionResolver.TryResolveConformedBrepTrimmedArea(
                definition,
                currentMesh,
                currentSourceMap.SourceFaceIndexByMeshFace,
                currentSourceMap.SurfaceParameterByMeshVertex,
                prepared.DocumentSettings.AbsoluteTolerance,
                cp0,
                out region);
        }

        if (definition.Mode == RegionDefinitionMode.Boundary)
        {
            return RegionResolver.TryResolveConformedBrepBoundary(
                definition,
                currentMesh,
                currentSourceMap.SourceFaceIndexByMeshFace,
                currentSourceMap.SurfaceParameterByMeshVertex,
                prepared.DocumentSettings.AbsoluteTolerance,
                cp0,
                out region);
        }

        return false;
    }

    /// <summary>
    /// The one W4 same-CostLimit pending-growth sanity. It consumes the genuine IP-06 initial facts (crossed
    /// faces and source crossing components) and rejects the candidate before the first C2 native mutation
    /// when the actual pending Local work exceeds the accepted mesh-topology envelope or the same guard no
    /// longer fits the one CostLimit. No second budget, no LocalBudgetEdge and no runtime coarsening.
    /// </summary>
    private static bool PendingGrowthFits(
        Mesh currentMesh,
        double? requestedEdge,
        bool auto,
        ResolvedRegion region)
    {
        var pending = 0;
        foreach (var membership in region.FaceMembership)
        {
            if (membership == RegionMembership.Crossed)
            {
                pending++;
            }
        }

        foreach (var component in region.BoundaryComponents)
        {
            pending += component.Hits.Count;
        }

        if (pending > currentMesh.TopologyEdges.Count)
        {
            return false;
        }

        var guard = DisplaceQuality.EvaluateGuard(currentMesh, requestedEdge, auto, DisplaceQualityScope.Local);
        return (guard.State is DisplaceQualityGuardState.Executable or
                DisplaceQualityGuardState.AutoBudgetLimited) &&
               guard.EffectiveEdge is { } effectiveEdge && double.IsFinite(effectiveEdge) && effectiveEdge > 0.0;
    }

    /// <summary>
    /// Builds the one IP-08 seam-eligibility vector from the SAME IP-07 Local construction facts used by
    /// displacement: Smooth uses the fresh W3 membership plus the W8 smooth weights, Cut uses the W4
    /// inside-face-slot classification (or the W3 membership for a component-complete Cut). Only
    /// selected-selected ordinary seams are eligible; outside-outside and selected-outside Region interface
    /// edges are skipped, and an all-zero selected-selected Smooth pair is a no-op.
    /// </summary>
    private static bool TryBuildEligibility(
        LocalTopologyHandoff handoff,
        Mesh finalMesh,
        double width,
        out bool[] eligible,
        out string failure)
    {
        eligible = Array.Empty<bool>();
        failure = string.Empty;
        var faceCount = finalMesh.Faces.Count;
        var selected = new bool[faceCount];
        double[]? weights = null;

        if (handoff.Mode == LocalBoundaryMode.Smooth)
        {
            if (handoff.LocalExtraction is not { } extraction)
            {
                failure = "W7-smooth-extraction";
                return false;
            }

            if (!TryReadSelectedFaces(extraction, faceCount, selected))
            {
                failure = "W7-smooth-membership";
                return false;
            }

            if (!double.IsFinite(width) || width <= 0.0)
            {
                failure = "W7-smooth-width";
                return false;
            }

            if (!LocalSmooth.TryBuildWeights(finalMesh, extraction, width, out var weightFacts, out failure) ||
                weightFacts is null)
            {
                return false;
            }

            weights = weightFacts.EffectiveWeights;
        }
        else if (handoff.CutFacts is { } cutFacts)
        {
            if (cutFacts.FaceCount != faceCount)
            {
                failure = "W7-cut-facts";
                return false;
            }

            for (var face = 0; face < faceCount; face++)
            {
                selected[face] = cutFacts.InsideFaceSlot[face];
            }
        }
        else if (handoff.LocalExtraction is { } cutExtraction)
        {
            if (!TryReadSelectedFaces(cutExtraction, faceCount, selected))
            {
                failure = "W7-cut-membership";
                return false;
            }
        }
        else
        {
            failure = "W7-cut-extraction";
            return false;
        }

        eligible = DisplaceLocalSeamEligibility.Build(finalMesh, selected, weights);
        return true;
    }

    private static bool TryReadSelectedFaces(
        LocalInterfaceExtraction extraction,
        int faceCount,
        bool[] selected)
    {
        var membership = extraction.FreshRegion.FaceMembership;
        if (membership.Count != faceCount)
        {
            return false;
        }

        for (var face = 0; face < faceCount; face++)
        {
            selected[face] = membership[face] == RegionMembership.Inside;
        }

        return true;
    }
}

/// <summary>
/// The one IP-08 Local seam-eligibility filter. It owns no geometry, no weight algorithm and no field math;
/// it only classifies ordinary two-face native topology seams from the same IP-07 Local face-role / weight
/// facts. A Cut eligible seam is selected-selected; a Smooth eligible seam is selected-selected and carries
/// at least one non-zero involved topology weight (an all-zero selected-selected pair is a no-op). Every
/// outside-outside, selected-outside Region interface, rim and naked edge is excluded by construction.
/// </summary>
internal static class DisplaceLocalSeamEligibility
{
    internal static bool[] Build(
        Mesh mesh,
        IReadOnlyList<bool> selectedFace,
        double[]? topologyWeights)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(selectedFace);

        var edges = mesh.TopologyEdges;
        var eligible = new bool[edges.Count];
        for (var edgeIndex = 0; edgeIndex < edges.Count; edgeIndex++)
        {
            var connected = edges.GetConnectedFaces(edgeIndex);
            if (connected is null || connected.Length != 2)
            {
                continue;
            }

            var first = connected[0];
            var second = connected[1];
            if (first < 0 || second < 0 || first >= selectedFace.Count || second >= selectedFace.Count ||
                !selectedFace[first] || !selectedFace[second])
            {
                continue;
            }

            if (topologyWeights is not null)
            {
                var pair = edges.GetTopologyVertices(edgeIndex);
                var weightA = pair.I >= 0 && pair.I < topologyWeights.Length ? topologyWeights[pair.I] : 0.0;
                var weightB = pair.J >= 0 && pair.J < topologyWeights.Length ? topologyWeights[pair.J] : 0.0;
                if (weightA == 0.0 && weightB == 0.0)
                {
                    // A selected-selected seam whose whole involved motion is zero can never induce an
                    // observable discontinuity, so it is a true no-op and is not sent to the witness.
                    continue;
                }
            }

            eligible[edgeIndex] = true;
        }

        return eligible;
    }
}

/// <summary>
/// The one IP-08 Local continuity materialization. It reuses the frozen W6 witness/tolerance
/// (<see cref="DisplaceContinuityAdmission.Evaluate"/>) unchanged and only selects which ordinary two-face
/// native topology seams are handed to it, according to <see cref="DisplaceLocalSeamEligibility"/>. Each
/// eligible seam is materialized as an isolated aligned adjacent triangle pair through the same current
/// <see cref="MappedCoordinates"/> values, so the witness sees exactly the seam under test; every ineligible
/// seam is omitted and can never block. No second witness, no Weld/Smooth/average and no weighted variant.
/// </summary>
internal static class DisplaceLocalSeamAdmission
{
    internal static DisplaceContinuityAdmissionResult Evaluate(
        Mesh mesh,
        MappedCoordinates coordinates,
        TextureField field,
        TextureNeutral neutral,
        double height,
        double documentAbsoluteTolerance,
        IReadOnlyList<bool>? eligibleByEdge)
    {
        ArgumentNullException.ThrowIfNull(mesh);
        ArgumentNullException.ThrowIfNull(coordinates);
        ArgumentNullException.ThrowIfNull(field);

        var checkedEdges = 0;
        var witnessedEdges = 0;
        var maximumError = 0.0;

        for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
        {
            var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            if (connected is null || connected.Length != 2)
            {
                continue;
            }

            if (eligibleByEdge is not null &&
                (edgeIndex >= eligibleByEdge.Count || !eligibleByEdge[edgeIndex]))
            {
                continue;
            }

            checkedEdges++;
            if (!TryMaterializeSeam(mesh, connected[0], connected[1], out var seamMesh, out var seamCoordinates))
            {
                return DisplaceContinuityAdmissionResult.Blocked(
                    checkedEdges, witnessedEdges, maximumError, edgeIndex);
            }

            try
            {
                var result = DisplaceContinuityAdmission.Evaluate(
                    seamMesh, seamCoordinates, field, neutral, height, documentAbsoluteTolerance);
                if (!result.Passed)
                {
                    return DisplaceContinuityAdmissionResult.Blocked(
                        checkedEdges,
                        witnessedEdges + result.WitnessedEdgeCount,
                        Math.Max(maximumError, result.MaximumError),
                        edgeIndex);
                }

                witnessedEdges += result.WitnessedEdgeCount;
                if (result.MaximumError > maximumError)
                {
                    maximumError = result.MaximumError;
                }
            }
            finally
            {
                seamMesh.Dispose();
            }
        }

        return DisplaceContinuityAdmissionResult.Admitted(checkedEdges, witnessedEdges, maximumError);
    }

    /// <summary>
    /// Materializes one eligible native seam as a detached two-face Mesh plus its aligned
    /// <see cref="MappedCoordinates"/>. Actual vertex identity is preserved by mapping each original actual
    /// vertex to exactly one detached vertex, so the witness's native-topology-vertex sharing is unchanged.
    /// </summary>
    private static bool TryMaterializeSeam(
        Mesh mesh,
        int firstFace,
        int secondFace,
        out Mesh seamMesh,
        out MappedCoordinates seamCoordinates)
    {
        seamMesh = new Mesh();
        seamCoordinates = null!;
        try
        {
            if (mesh.TextureCoordinates.Count != mesh.Vertices.Count)
            {
                seamMesh.Dispose();
                return false;
            }

            var indexByOriginal = new Dictionary<int, int>();
            var triangles = new List<TriangleUvs>(4);
            if (!AppendFace(mesh, firstFace, indexByOriginal, seamMesh, triangles) ||
                !AppendFace(mesh, secondFace, indexByOriginal, seamMesh, triangles))
            {
                seamMesh.Dispose();
                return false;
            }

            seamMesh.FaceNormals.ComputeFaceNormals();
            seamMesh.Normals.ComputeNormals();
            seamCoordinates = new MappedCoordinates(triangles);
            return true;
        }
        catch (Exception)
        {
            seamMesh.Dispose();
            return false;
        }
    }

    private static bool AppendFace(
        Mesh mesh,
        int faceIndex,
        Dictionary<int, int> indexByOriginal,
        Mesh seamMesh,
        List<TriangleUvs> triangles)
    {
        if (faceIndex < 0 || faceIndex >= mesh.Faces.Count)
        {
            return false;
        }

        var face = mesh.Faces[faceIndex];
        var a = MapVertex(mesh, face.A, indexByOriginal, seamMesh);
        var b = MapVertex(mesh, face.B, indexByOriginal, seamMesh);
        var c = MapVertex(mesh, face.C, indexByOriginal, seamMesh);
        var uvA = UvAt(mesh, face.A);
        var uvB = UvAt(mesh, face.B);
        var uvC = UvAt(mesh, face.C);
        if (face.IsTriangle)
        {
            seamMesh.Faces.AddFace(a, b, c);
            triangles.Add(new TriangleUvs(uvA, uvB, uvC));
            return true;
        }

        if (face.IsQuad)
        {
            var d = MapVertex(mesh, face.D, indexByOriginal, seamMesh);
            seamMesh.Faces.AddFace(a, b, c, d);
            triangles.Add(new TriangleUvs(uvA, uvB, uvC));
            triangles.Add(new TriangleUvs(uvA, uvC, UvAt(mesh, face.D)));
            return true;
        }

        return false;
    }

    private static int MapVertex(
        Mesh mesh,
        int originalVertex,
        Dictionary<int, int> indexByOriginal,
        Mesh seamMesh)
    {
        if (!indexByOriginal.TryGetValue(originalVertex, out var mapped))
        {
            mapped = seamMesh.Vertices.Count;
            var point = mesh.Vertices.Point3dAt(originalVertex);
            seamMesh.Vertices.Add(point);
            indexByOriginal[originalVertex] = mapped;
        }

        return mapped;
    }

    private static UvPair UvAt(Mesh mesh, int vertex)
    {
        var coordinate = mesh.TextureCoordinates[vertex];
        return new UvPair(coordinate.X, coordinate.Y);
    }
}
