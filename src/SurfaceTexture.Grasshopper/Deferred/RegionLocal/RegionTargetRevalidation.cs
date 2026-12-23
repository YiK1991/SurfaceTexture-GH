using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// IP06-W8 accepted target-validity terminal for one provenance-less procedural current Geometry. It is the
/// accepted <c>SEMANTIC_EQUIVALENCE_ACCEPTED</c> branch result: there is no synthetic instance identity, so
/// the only two outcomes are "the current Geometry is the same source-space semantic target" and "it is
/// not". A distinguishable non-equivalent target, a missing/ambiguous source fact and an invalid constraint
/// all fail closed as <see cref="TargetMismatch"/>; the owning downstream UX label (Issue
/// <c>TargetMismatch</c> / <c>TargetChangedUnresolved</c>) is derived by the consumer, which is why the
/// Owner keeps the failure-class names as design labels rather than a frozen public enum.
/// </summary>
internal enum RegionTargetOutcome
{
    /// <summary>Every frozen W6 source constraint reconstructed uniquely on the current Geometry.</summary>
    SameSemanticTarget,

    /// <summary>Invalid: the current Geometry is not the same semantic source-space target.</summary>
    TargetMismatch
}

/// <summary>
/// IP06-W8 semantic target revalidation for provenance-less procedural Geometry. It consumes ONE frozen
/// <see cref="RegionDefinition"/> (the W6 source-space truth) plus the current consumer-side Geometry item
/// and re-derives the Region meaning on that current Geometry by re-running the already accepted oracles:
/// the W3 complete-relation Binding (<see cref="RegionGeometryRouteProbe"/>), the W4-C1 cycle normalization
/// (<see cref="RegionBoundaryCycleNormalizer"/>), the W4-B side/Seed selection
/// (<see cref="RegionBoundarySideSelector"/>) and the W5 logical-OR normalization
/// (<see cref="RegionAreaSourceConstraintNormalizer"/>), then re-freezes the same W6 definition shape against
/// the current Geometry. It never invents a second matcher, never uses nearest/closest or plain geometry
/// equality as identity, and never mutates or broadens the frozen W6 payload.
///
/// The seam owns no state: a working-topology change simply re-runs the resolver against the unchanged W6
/// source truth and the previous <see cref="ResolvedRegion"/> is discarded by the caller, so there is no
/// persistent Region state, token, cache or registry to invalidate. Referenced/document-backed Targets keep
/// their existing W2/W3 strong owning-document/ObjectId route unchanged; this seam is only the
/// geometry-only branch, which is why it consumes no direct reference.
///
/// Every accepted Area source family is re-run from the ORIGINAL source-space fact its frozen W6 constraint
/// retained: the trimmed patch Selection, the whole original source Geometry, the original source-face index
/// of a whole Brep part (re-derived as one analysis-only source-face Selection, never read on the current
/// target), or the original source-face set of a Mesh face-set (re-extracted from a disposable copy of the
/// original source Mesh, because RhinoCommon <c>ExtractFaces</c> removes the faces from its receiver). The
/// derived analysis Geometry is disposed on every path and the frozen W6 payload is never mutated, copied
/// into or broadened. A constraint whose original source-space fact is genuinely absent or invalid still
/// fails closed as <see cref="RegionTargetOutcome.TargetMismatch"/> rather than treating an old index as
/// cross-Geometry identity.
///
/// Binding authority ruling (#313, recorded verbatim): "#313 admits only exactly semantically equivalent
/// independent targets; distinguishable non-equivalent complete Target must block for BOTH Area and
/// Boundary; no second matcher/identity/fingerprint/registry/W6 payload/plan doc." The one whole-Target gate
/// below applies that ruling to both modes without introducing a second matcher, identity, fingerprint,
/// registry, W6 payload or plan document.
/// </summary>
internal static class RegionTargetRevalidation
{
    /// <summary>
    /// Revalidates one frozen W6 <paramref name="definition"/> against the current Geometry item
    /// <paramref name="currentTarget"/> of kind <paramref name="currentKind"/>. On
    /// <see cref="RegionTargetOutcome.SameSemanticTarget"/> <paramref name="revalidated"/> is the same W6
    /// definition shape re-frozen against <paramref name="currentTarget"/>, ready for the accepted W7
    /// current-topology resolver; otherwise it is the default value. A null/kind-mismatched current target,
    /// a missing payload, an empty source constraint, a non-unique current explanation, an ambiguous
    /// side/Seed and a not-reconstructable retained Selection all fail closed with no result. The mode-specific
    /// W3/W4/W5 rebuild only produces a local candidate; the one whole-Target equivalence gate below is the
    /// final authority for BOTH Boundary and Area, so a distinguishable non-equivalent complete Target never
    /// publishes a re-frozen definition.
    /// </summary>
    internal static RegionTargetOutcome Revalidate(
        RegionDefinition definition,
        GeometryBase? currentTarget,
        GeometrySourceKind currentKind,
        double absoluteTolerance,
        out RegionDefinition revalidated)
    {
        revalidated = default;

        if (currentTarget is null ||
            !TryReadExpectedTargetSource(definition, out var expectedTarget) ||
            !TargetKindsAgree(expectedTarget, currentTarget, currentKind))
        {
            return RegionTargetOutcome.TargetMismatch;
        }

        RegionTargetOutcome outcome;
        RegionDefinition candidate;
        var completeMeshProven = false;
        if (definition.Mode == RegionDefinitionMode.Boundary)
        {
            outcome = RevalidateBoundary(
                definition.Boundary!.Value, currentTarget, currentKind, absoluteTolerance, out candidate);
        }
        else if (definition.Mode == RegionDefinitionMode.Area)
        {
            outcome = RevalidateArea(
                definition.Area!.Value, currentTarget, currentKind, absoluteTolerance,
                out candidate, out completeMeshProven);
        }
        else
        {
            return RegionTargetOutcome.TargetMismatch;
        }

        if (outcome != RegionTargetOutcome.SameSemanticTarget)
        {
            return RegionTargetOutcome.TargetMismatch;
        }

        // The recorded #313 ruling is mode-independent: a distinguishable non-equivalent COMPLETE Target
        // must block for both Boundary and Area. This single whole-Target gate is that one authority, and it
        // runs on an otherwise accepted local candidate so invalid-input fixtures still fail via the cheap
        // mode-specific guards without touching native geometry. When a frozen whole-Mesh WholePart Area
        // constraint already proved this exact original/current pair through the same accepted
        // MeshCompleteTargetEquivalent matcher in RevalidateArea, the duplicate whole-Mesh oracle is skipped;
        // every other Boundary/Area shape still runs this one common gate.
        if (!completeMeshProven && !CompleteTargetIsEquivalent(expectedTarget, currentTarget, absoluteTolerance))
        {
            revalidated = default;
            return RegionTargetOutcome.TargetMismatch;
        }

        revalidated = candidate;
        return RegionTargetOutcome.SameSemanticTarget;
    }

    /// <summary>
    /// Re-runs the accepted W3 Boundary Binding, W4-C1 cycle normalization and W4-B side/Seed selection for
    /// every ordered frozen W6 source step against the current Geometry, then re-freezes the Boundary
    /// definition. The original Curve per step and the original W4-B Seed are the only retained source facts
    /// consumed; no old topology index, no re-matched ownership identity and no side re-guess is involved.
    /// </summary>
    private static RegionTargetOutcome RevalidateBoundary(
        RegionBoundaryDefinition boundary,
        GeometryBase currentTarget,
        GeometrySourceKind currentKind,
        double absoluteTolerance,
        out RegionDefinition candidate)
    {
        candidate = default;

        var steps = boundary.ClosedSourceConstraint.Steps;
        if (steps.Count == 0)
        {
            return RegionTargetOutcome.TargetMismatch;
        }

        var segments = new Curve[steps.Count];
        var resolutions = new RegionBoundaryResolution[steps.Count];
        for (var index = 0; index < steps.Count; index++)
        {
            var segment = steps[index].Segment;
            if (segment is null)
            {
                return RegionTargetOutcome.TargetMismatch;
            }

            segments[index] = segment;
            var resolution = RegionGeometryRouteProbe.ResolveBoundary(
                null, segment, currentTarget, currentKind, absoluteTolerance);
            if (resolution.Outcome != RegionRouteOutcome.AcceptedBinding)
            {
                return RegionTargetOutcome.TargetMismatch;
            }

            resolutions[index] = resolution;
        }

        var cycle = RegionBoundaryCycleNormalizer.Normalize(segments, resolutions, absoluteTolerance);
        if (!cycle.IsValid)
        {
            return RegionTargetOutcome.TargetMismatch;
        }

        var side = RegionBoundarySideSelector.Select(
            cycle, segments, resolutions, boundary.SideWitness.Seed, absoluteTolerance);
        if (side.Outcome == RegionBoundarySideOutcome.Invalid ||
            !RegionDefinition.TryFreezeBoundary(segments, resolutions, cycle, side, out candidate))
        {
            candidate = default;
            return RegionTargetOutcome.TargetMismatch;
        }

        return RegionTargetOutcome.SameSemanticTarget;
    }

    /// <summary>
    /// Re-runs the accepted W3 Area Binding and W5 logical-OR normalization for every frozen W6 Area source
    /// constraint against the current Geometry, then re-freezes the Area definition. Each constraint is
    /// re-run from the original source-space fact it retained: a trimmed constraint consumes its original
    /// retained one-face Selection patch; a whole-part Mesh consumes the frozen whole source Mesh; a
    /// whole-part Brep re-derives its one-face Selection from the ORIGINAL source-face index; a Mesh face-set
    /// re-extracts its original face set from a disposable copy of the frozen source Mesh. Every temporary
    /// analysis Geometry is disposed on all paths, and a genuinely missing or invalid retained fact fails
    /// closed. The re-derived accepted relation must keep the frozen constraint's accepted kind: a rematch
    /// that silently changes the Region meaning (whole part &lt;-&gt; subset, whole Brep part -&gt; trimmed face)
    /// fails closed as <see cref="RegionTargetOutcome.TargetMismatch"/> with no re-frozen definition. A frozen
    /// whole-Mesh <see cref="RegionAcceptedRelationKind.WholePart"/> constraint keeps the accepted W3 first-freeze
    /// R5a/R5b route untouched, but because an independently recreated complete Mesh may carry only reordered
    /// vertex ordinals it consults the SAME accepted <see cref="RegionGeometryRouteProbe.MeshCompleteTargetEquivalent"/>
    /// oracle at this seam and, when it proves the one complete N-to-N embedding, rebinds the current Mesh as
    /// the same WholePart kind (setting <paramref name="completeMeshProven"/> so the common gate does not run
    /// the whole-Mesh oracle twice); every other constraint still rebuilds its original Selection and re-runs
    /// W3. The complete current Target is then checked by the common <see cref="CompleteTargetIsEquivalent"/> gate
    /// in <see cref="Revalidate"/>; a distinguishable non-equivalent complete Target fails closed there with no
    /// re-frozen definition.
    /// </summary>
    private static RegionTargetOutcome RevalidateArea(
        RegionAreaDefinition area,
        GeometryBase currentTarget,
        GeometrySourceKind currentKind,
        double absoluteTolerance,
        out RegionDefinition candidate,
        out bool completeMeshProven)
    {
        candidate = default;
        completeMeshProven = false;

        var constraints = area.SourceConstraints;
        if (constraints.Count == 0)
        {
            return RegionTargetOutcome.TargetMismatch;
        }

        var selections = new GeometryBase[constraints.Count];
        var resolutions = new RegionAreaResolution[constraints.Count];
        var ownedSelections = new List<GeometryBase>();
        try
        {
            for (var index = 0; index < constraints.Count; index++)
            {
                var constraint = constraints[index];
                if (!TryRebuildAreaSelection(
                        constraint, area.TargetSource, ownedSelections, out var selection))
                {
                    return RegionTargetOutcome.TargetMismatch;
                }

                selections[index] = selection;

                // W8 whole-Mesh WholePart reorder seam (#466). A frozen whole-source Mesh Area constraint
                // keeps the accepted W3 first-freeze R5a/R5b index-aligned structural-equality route on a
                // fresh binding, so an independently recreated complete current Mesh with only reordered
                // vertex ordinals is rejected before the common Target gate. When the frozen constraint is
                // EXACTLY that whole-Mesh WholePart shape, consult the one accepted W8 complete-Mesh oracle
                // on (original, current) -- the same authority the common Target gate already applies -- and
                // rebind the CURRENT Mesh so W5 re-freezes the same Kind. W3 first-freeze is untouched and no
                // general WholePart promotion, second matcher, cache or persistent state is introduced.
                if (currentTarget is Mesh currentWholeMesh &&
                    area.TargetSource is Mesh originalWholeMesh &&
                    constraint.Accepted.Kind == RegionAcceptedRelationKind.WholePart &&
                    constraint.Accepted.Route == RegionGeometryRoute.MeshWholeArea &&
                    constraint.Accepted.SourceIndex == -1 &&
                    constraint.TrimmedPatch is null &&
                    ReferenceEquals(constraint.Accepted.Source, area.TargetSource))
                {
                    if (completeMeshProven ||
                        RegionGeometryRouteProbe.MeshCompleteTargetEquivalent(
                            originalWholeMesh, currentWholeMesh, absoluteTolerance))
                    {
                        completeMeshProven = true;
                        resolutions[index] = new RegionAreaResolution(
                            RegionRouteOutcome.AcceptedBinding,
                            new RegionAcceptedRelation(
                                RegionGeometryRoute.MeshWholeArea,
                                RegionAcceptedRelationKind.WholePart,
                                currentWholeMesh,
                                -1),
                            null);
                        continue;
                    }

                    // The complete-Mesh oracle rejected this exact whole-Mesh shape; no narrower W3 route can
                    // accept it, so fail closed with no temporary definition rather than publish a mismatch.
                    return RegionTargetOutcome.TargetMismatch;
                }

                var resolution = RegionGeometryRouteProbe.ResolveArea(
                    null, selection, currentTarget, currentKind, absoluteTolerance);
                // The accepted W3 route re-derives the relation on the current Geometry, so its kind is
                // the one existing accepted route fact this seam can compare. A kind change means the
                // frozen W6 source-region meaning was silently reinterpreted (a whole source part
                // re-matched as a subset of a distinguishably truncated complete Target, or the
                // symmetric subset re-matched as that smaller Target's whole, or a whole Brep part
                // re-matched as a trimmed face). None of those is the same semantic target, so fail
                // closed with no result rather than return a Region carrying the changed meaning.
                if (resolution.Outcome != RegionRouteOutcome.AcceptedBinding ||
                    resolution.Relation is not { } rebound ||
                    rebound.Kind != constraint.Accepted.Kind)
                {
                    return RegionTargetOutcome.TargetMismatch;
                }

                resolutions[index] = resolution;
            }

            // The accepted per-constraint W3 route above only proves the frozen SELECTED source part
            // re-binds; the common complete-Target gate in Revalidate is the one whole-Target authority.
            if (!RegionDefinition.TryFreezeArea(selections, resolutions, out candidate))
            {
                candidate = default;
                return RegionTargetOutcome.TargetMismatch;
            }

            return RegionTargetOutcome.SameSemanticTarget;
        }
        finally
        {
            for (var index = 0; index < ownedSelections.Count; index++)
            {
                ownedSelections[index].Dispose();
            }
        }
    }

    /// <summary>
    /// Rebuilds the one analysis-only ORIGINAL-source Selection that re-runs one frozen W6 Area constraint
    /// through the existing W3 <see cref="RegionGeometryRouteProbe.ResolveArea"/> oracle. Only the retained
    /// original source-space fact is read: the trimmed patch reference, the whole source Mesh, the original
    /// source-face index of a whole Brep part, or the original Mesh face-set indices. A source-face index is
    /// only ever read on <paramref name="originalSource"/>, never on the current target. Any newly created
    /// analysis Geometry is appended to <paramref name="ownedSelections"/> so the caller disposes it on every
    /// path; the frozen source itself is never mutated or disposed.
    /// </summary>
    private static bool TryRebuildAreaSelection(
        RegionAreaSourceConstraint constraint,
        GeometryBase originalSource,
        List<GeometryBase> ownedSelections,
        out GeometryBase selection)
    {
        selection = null!;

        if (constraint.TrimmedPatch is { } trimmedPatch)
        {
            selection = trimmedPatch;
            return true;
        }

        switch (constraint.Accepted.Kind)
        {
            case RegionAcceptedRelationKind.WholePart:
                // A whole source Mesh is already exactly the original Selection input.
                if (originalSource is Mesh)
                {
                    selection = originalSource;
                    return true;
                }

                // A whole Brep part is one accepted source face of the original source Brep; re-derive that
                // one-face Selection from the original face index only.
                if (originalSource is Brep brep &&
                    constraint.Accepted.SourceIndex >= 0 &&
                    constraint.Accepted.SourceIndex < brep.Faces.Count)
                {
                    var sourceFace = brep.Faces[constraint.Accepted.SourceIndex].DuplicateFace(false);
                    if (sourceFace is null)
                    {
                        return false;
                    }

                    ownedSelections.Add(sourceFace);
                    selection = sourceFace;
                    return true;
                }

                return false;

            case RegionAcceptedRelationKind.MeshFaceSet:
                if (originalSource is not Mesh faceSetSource)
                {
                    return false;
                }

                if (!TryExtractMeshFaces(
                        faceSetSource, constraint.Accepted.SourceFaceIndices, ownedSelections, out var extracted))
                {
                    return false;
                }

                selection = extracted;
                return true;

            default:
                return false;
        }
    }

    /// <summary>
    /// Extracts one analysis-only Mesh of exactly the given original source face indices through the same
    /// accepted W3 <c>ExtractFaces</c> fact the frozen Mesh face-set route was built from. RhinoCommon
    /// <c>ExtractFaces</c> removes the faces from its receiver, so it runs on a disposable copy of the frozen
    /// source and never on the frozen source itself. The result is appended to
    /// <paramref name="ownedSelections"/> so the caller disposes it on every path.
    /// </summary>
    private static bool TryExtractMeshFaces(
        Mesh source,
        IReadOnlyList<int> faceIndices,
        List<GeometryBase> ownedSelections,
        out Mesh extracted)
    {
        extracted = null!;
        if (faceIndices.Count == 0)
        {
            return false;
        }

        var copy = source.DuplicateMesh();
        if (copy is null)
        {
            return false;
        }

        Mesh? result;
        try
        {
            result = copy.Faces.ExtractFaces(faceIndices);
        }
        finally
        {
            copy.Dispose();
        }

        if (result is null)
        {
            return false;
        }

        ownedSelections.Add(result);
        extracted = result;
        return true;
    }

    /// <summary>
    /// Verifies the COMPLETE current Target against the frozen W6 ORIGINAL source shape using only facts the
    /// frozen definition already carries plus the accepted W3 route. No fingerprint, token, registry, global
    /// matcher or W6 payload extension is introduced, and no per-constraint or selected/remainder split is
    /// involved: a Mesh is compared as one whole through the accepted W3 native matcher
    /// (<see cref="RegionGeometryRouteProbe.MeshCompleteTargetEquivalent"/>), and a Brep/Surface through the
    /// accepted native exact-shape fact the W3 whole-face route already uses. A Brep/Surface shape fact is
    /// order/trim sensitive: an equivalently rebuilt target that is not an exact duplicate fails closed
    /// rather than being accepted as the same complete Target.
    /// </summary>
    private static bool CompleteTargetIsEquivalent(
        GeometryBase originalWholeTarget, GeometryBase currentWholeTarget, double absoluteTolerance) =>
        originalWholeTarget switch
        {
            Mesh sourceMesh when currentWholeTarget is Mesh currentMesh =>
                RegionGeometryRouteProbe.MeshCompleteTargetEquivalent(sourceMesh, currentMesh, absoluteTolerance),
            Brep sourceBrep when currentWholeTarget is Brep currentBrep =>
                sourceBrep.Faces.Count == currentBrep.Faces.Count &&
                sourceBrep.IsDuplicate(currentBrep, absoluteTolerance),
            Surface sourceSurface when currentWholeTarget is Surface currentSurface =>
                SurfaceCompleteTargetIsEquivalent(sourceSurface, currentSurface, absoluteTolerance),
            _ => false
        };

    /// <summary>
    /// The Surface arm of <see cref="CompleteTargetIsEquivalent"/>: the accepted W3 whole-face exact-shape
    /// fact applied to the one-face Brep form of each untrimmed Surface. The temporary analysis Breps are
    /// disposed on every path.
    /// </summary>
    private static bool SurfaceCompleteTargetIsEquivalent(
        Surface source, Surface current, double absoluteTolerance)
    {
        var sourceBrep = source.ToBrep();
        var currentBrep = current.ToBrep();
        try
        {
            return sourceBrep is not null &&
                currentBrep is not null &&
                sourceBrep.Faces.Count == currentBrep.Faces.Count &&
                sourceBrep.IsDuplicate(currentBrep, absoluteTolerance);
        }
        finally
        {
            sourceBrep?.Dispose();
            currentBrep?.Dispose();
        }
    }

    /// <summary>
    /// Reads the accepted Target/source binding of either W6 payload arm. A missing payload (including the
    /// default <see cref="RegionDefinition"/>, whose mode tag is Boundary but which carries no Boundary arm)
    /// fails closed with no source.
    /// </summary>
    private static bool TryReadExpectedTargetSource(RegionDefinition definition, out GeometryBase expected)
    {
        expected = null!;
        switch (definition.Mode)
        {
            case RegionDefinitionMode.Boundary when definition.Boundary is { } boundary:
                expected = boundary.TargetSource;
                return true;
            case RegionDefinitionMode.Area when definition.Area is { } area:
                expected = area.TargetSource;
                return true;
            default:
                return false;
        }
    }

    /// <summary>
    /// The current Geometry item is the semantic revalidation input only when its declared Target source kind
    /// and its concrete Geometry category both match the frozen W6 Target/source binding. This is a
    /// Geometry-kind fact only: it never compares coordinates, identity or provenance.
    /// </summary>
    private static bool TargetKindsAgree(
        GeometryBase expected, GeometryBase current, GeometrySourceKind currentKind) =>
        expected switch
        {
            Mesh => current is Mesh && currentKind == GeometrySourceKind.Mesh,
            Brep => current is Brep && currentKind is GeometrySourceKind.Brep or GeometrySourceKind.Surface,
            Surface => current is Surface && currentKind == GeometrySourceKind.Surface,
            _ => false
        };
}
