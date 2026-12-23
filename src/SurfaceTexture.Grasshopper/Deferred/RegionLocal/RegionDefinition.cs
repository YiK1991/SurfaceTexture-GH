using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// IP06-W6 internal Region mode tag. It records which normalized source definition one
/// <see cref="RegionDefinition"/> carries; it is a package-local design label, not a frozen public enum,
/// and it produces no second Region authority.
/// </summary>
internal enum RegionDefinitionMode
{
    /// <summary>The payload is a Boundary definition: one closed source constraint plus a side witness.</summary>
    Boundary,

    /// <summary>The payload is an Area definition: one logical OR of normalized source patch constraints.</summary>
    Area
}

/// <summary>
/// IP06-W6 one internal source-space Region definition: an internal mode tag plus exactly one mode payload.
/// It is the single shared Region definition shell that IP06-W7 and the later Area batch consume. It
/// deliberately carries no current-topology state, no W8 target guard, no public carrier and no
/// persistence; the accepted target/source binding lives inside the mode payload as an exact source
/// reference. The Boundary and Area arms of the payload union are each produced by their own mode entry.
/// </summary>
internal readonly struct RegionDefinition
{
    private RegionDefinition(RegionDefinitionMode mode, RegionBoundaryDefinition boundary)
    {
        Mode = mode;
        Boundary = boundary;
        Area = null;
    }

    private RegionDefinition(RegionDefinitionMode mode, RegionAreaDefinition area)
    {
        Mode = mode;
        Boundary = null;
        Area = area;
    }

    /// <summary>The internal Boundary/Area mode tag of this definition.</summary>
    internal RegionDefinitionMode Mode { get; }

    /// <summary>
    /// The Boundary arm of the payload union; present exactly when <see cref="Mode"/> is
    /// <see cref="RegionDefinitionMode.Boundary"/>. It is null for any other mode.
    /// </summary>
    internal RegionBoundaryDefinition? Boundary { get; }

    /// <summary>
    /// The Area arm of the payload union; present exactly when <see cref="Mode"/> is
    /// <see cref="RegionDefinitionMode.Area"/>. It is null for any other mode.
    /// </summary>
    internal RegionAreaDefinition? Area { get; }

    /// <summary>
    /// Freezes one internal Boundary Region definition from the already accepted IP06-W4-C1 normalized
    /// cycle, the same original Boundary segments and accepted IP06-W3 resolutions it was normalized from,
    /// and the already resolved IP06-W4-B side selection. It copies the referenced source facts (original
    /// Curve, accepted relation and traversal direction) into one self-contained ordered constraint in
    /// normalized traversal order; nothing is rebuilt, cloned or re-derived, no current-input index is
    /// retained and no working-topology state is read. The call fails closed (no payload) for an invalid
    /// cycle, an invalid/ambiguous side selection, a non-accepted or Boundary-out-of-scope resolution, a
    /// count mismatch, a duplicate/out-of-range segment index, a null segment and a second
    /// reference-distinct source. Exactly one accepted Target/source Geometry binding is required.
    /// </summary>
    internal static bool TryFreezeBoundary(
        IReadOnlyList<Curve>? segments,
        IReadOnlyList<RegionBoundaryResolution>? resolutions,
        RegionBoundaryCycle closedCycle,
        RegionBoundarySideSelection sideWitness,
        out RegionDefinition definition)
    {
        definition = default;

        if (!closedCycle.IsValid ||
            sideWitness.Outcome == RegionBoundarySideOutcome.Invalid)
        {
            return false;
        }

        if (segments is null ||
            resolutions is null ||
            segments.Count == 0 ||
            segments.Count != resolutions.Count ||
            closedCycle.Steps.Count != segments.Count)
        {
            return false;
        }

        var count = segments.Count;
        var steps = new RegionBoundarySourceStep[count];
        var consumed = new bool[count];
        GeometryBase? source = null;
        for (var index = 0; index < count; index++)
        {
            var cycleStep = closedCycle.Steps[index];
            var segmentIndex = cycleStep.SegmentIndex;
            if (segmentIndex < 0 || segmentIndex >= count || consumed[segmentIndex])
            {
                return false;
            }

            consumed[segmentIndex] = true;

            var segment = segments[segmentIndex];
            if (segment is null)
            {
                return false;
            }

            if (!TryReadAcceptedBoundaryBinding(resolutions[segmentIndex], out var relation))
            {
                return false;
            }

            if (source is null)
            {
                source = relation.Source;
            }
            else if (!ReferenceEquals(source, relation.Source))
            {
                // One evaluated Region operation consumes one current Geometry Item. A second
                // reference-distinct source is a caller-contract failure, not a correspondence question.
                return false;
            }

            steps[index] = new RegionBoundarySourceStep(segment, relation, cycleStep.Reversed);
        }

        if (source is null)
        {
            return false;
        }

        definition = new RegionDefinition(
            RegionDefinitionMode.Boundary,
            new RegionBoundaryDefinition(
                source,
                RegionBoundarySourceConstraint.FromSteps(steps),
                sideWitness));
        return true;
    }

    /// <summary>
    /// Freezes one internal Area Region definition. It validates non-null, aligned, non-empty original Area
    /// Selections and accepted W3 Area resolutions, then calls the one
    /// <see cref="RegionAreaSourceConstraintNormalizer.TryNormalize(IReadOnlyList{GeometryBase}, IReadOnlyList{RegionAreaResolution}, out RegionAreaSourceConstraint[])"/>
    /// exactly once (accepted WholePart/MeshFaceSet/trimmed relations over one reference-identical source;
    /// any invalid, not-yet-qualified, misaligned or second-source item fails the whole mode) and holds its
    /// logical OR output as-is. The frozen <see cref="RegionAreaDefinition.TargetSource"/> is the exact
    /// reference-identical source of <c>constraints[0].Accepted</c>. Nothing is rebuilt, no combined geometry
    /// is created and no not-yet-qualified trimmed predicate is fabricated.
    /// </summary>
    internal static bool TryFreezeArea(
        IReadOnlyList<GeometryBase>? originalAreaSelections,
        IReadOnlyList<RegionAreaResolution>? resolutions,
        out RegionDefinition definition)
    {
        definition = default;

        if (originalAreaSelections is null ||
            resolutions is null ||
            originalAreaSelections.Count == 0 ||
            originalAreaSelections.Count != resolutions.Count ||
            !RegionAreaSourceConstraintNormalizer.TryNormalize(
                originalAreaSelections, resolutions, out var sourceConstraints))
        {
            return false;
        }

        definition = new RegionDefinition(
            RegionDefinitionMode.Area,
            new RegionAreaDefinition(sourceConstraints[0].Accepted.Source, sourceConstraints));
        return true;
    }

    /// <summary>
    /// The accepted Boundary binding kinds shared with the IP06-W4-C1/W4-B entry contract: a Brep edge,
    /// face or face-chain and a Mesh topology edge or whole Mesh. Area-only kinds (whole part, Mesh face
    /// set) stay out of the Boundary payload.
    /// </summary>
    private static bool TryReadAcceptedBoundaryBinding(
        RegionBoundaryResolution resolution, out RegionAcceptedRelation relation)
    {
        relation = default;
        if (resolution.Outcome != RegionRouteOutcome.AcceptedBinding || resolution.Relation is not { } accepted)
        {
            return false;
        }

        switch (accepted.Kind)
        {
            case RegionAcceptedRelationKind.BrepEdge:
            case RegionAcceptedRelationKind.BrepFace:
            case RegionAcceptedRelationKind.BrepFaceChain:
            case RegionAcceptedRelationKind.MeshTopologyEdge:
            case RegionAcceptedRelationKind.MeshWhole:
                relation = accepted;
                return true;
            default:
                return false;
        }
    }
}

/// <summary>
/// IP06-W6 one ordered Boundary source step: the original current-solve Boundary Curve, the accepted
/// IP06-W3 relation it was normalized from and the IP06-W4-C1 traversal direction bit. It carries no
/// current-input segment index, no copied geometry and no working-topology fact, so W7 can derive the
/// source barrier from one W6 definition plus one current working topology without reaching back into
/// pre-W6 inputs.
/// </summary>
internal readonly struct RegionBoundarySourceStep
{
    internal RegionBoundarySourceStep(Curve segment, RegionAcceptedRelation relation, bool reversed)
    {
        Segment = segment;
        Relation = relation;
        Reversed = reversed;
    }

    /// <summary>The exact original current-solve Boundary Curve referenced by this step; never a copy.</summary>
    internal Curve Segment { get; }

    /// <summary>The exact accepted IP06-W3 relation this step was normalized from.</summary>
    internal RegionAcceptedRelation Relation { get; }

    /// <summary>The IP06-W4-C1 traversal direction bit for this step.</summary>
    internal bool Reversed { get; }
}

/// <summary>
/// IP06-W6 self-contained normalized Boundary source constraint: one ordered sequence of original Curve +
/// accepted W3 relation + traversal direction steps, copied into a private array in normalized traversal
/// order so a caller mutating or reordering its input lists cannot change the frozen sequence. It retains
/// no current-input segment index, no joined/rebuilt authoritative Curve, no topology identity and no
/// persistence.
/// </summary>
internal readonly struct RegionBoundarySourceConstraint
{
    private readonly RegionBoundarySourceStep[]? _steps;

    private RegionBoundarySourceConstraint(RegionBoundarySourceStep[] steps)
    {
        _steps = steps;
    }

    internal static RegionBoundarySourceConstraint FromSteps(RegionBoundarySourceStep[] steps) => new(steps);

    /// <summary>The ordered source steps in normalized traversal order; empty for the default value.</summary>
    internal IReadOnlyList<RegionBoundarySourceStep> Steps =>
        _steps ?? Array.Empty<RegionBoundarySourceStep>();
}

/// <summary>
/// IP06-W6 Boundary payload: the accepted current Target/source Geometry binding, the self-contained
/// normalized source constraint (ordered original Curve + accepted W3 relation + traversal direction
/// steps) and the IP06-W4-B resolved side witness, each held exactly as its owning slice produced it. No
/// fragment id, centroid, current face index, UV token or working-topology state is copied in. Every fact
/// is topology-independent source-space truth that can be re-evaluated after a working-topology change.
/// </summary>
internal readonly struct RegionBoundaryDefinition
{
    internal RegionBoundaryDefinition(
        GeometryBase targetSource,
        RegionBoundarySourceConstraint closedSourceConstraint,
        RegionBoundarySideSelection sideWitness)
    {
        TargetSource = targetSource ?? throw new ArgumentNullException(nameof(targetSource));
        ClosedSourceConstraint = closedSourceConstraint;
        SideWitness = sideWitness;
    }

    /// <summary>The accepted current Target/source Geometry binding that the accepted Boundary relations anchor to.</summary>
    internal GeometryBase TargetSource { get; }

    /// <summary>The self-contained normalized source-space closed Boundary constraint, consumed unchanged.</summary>
    internal RegionBoundarySourceConstraint ClosedSourceConstraint { get; }

    /// <summary>The resolved IP06-W4-B side witness: one unique side, or the exact original user Seed.</summary>
    internal RegionBoundarySideSelection SideWitness { get; }
}

/// <summary>
/// IP06-W6 Area payload: the accepted current Target/source Geometry binding plus the one merged IP06-W5
/// normalized logical OR of minimum Area patch constraints (accepted WholePart, MeshFaceSet and trimmed
/// BrepFace relations), each held exactly as the normalizer consumed it. No combined union geometry, no
/// Boolean/intersection engine, no generic predicate hierarchy, no patch ordering or set identity and no
/// not-yet-qualified trimmed predicate is copied in. Every fact is topology-independent source-space truth
/// that can be re-evaluated after a working-topology change.
/// </summary>
internal readonly struct RegionAreaDefinition
{
    internal RegionAreaDefinition(
        GeometryBase targetSource,
        IReadOnlyList<RegionAreaSourceConstraint> sourceConstraints)
    {
        TargetSource = targetSource ?? throw new ArgumentNullException(nameof(targetSource));
        SourceConstraints = sourceConstraints ?? throw new ArgumentNullException(nameof(sourceConstraints));
    }

    /// <summary>The accepted current Target/source Geometry binding shared by every accepted Area constraint.</summary>
    internal GeometryBase TargetSource { get; }

    /// <summary>The merged IP06-W5 normalized accepted Area constraints; membership is their logical OR.</summary>
    internal IReadOnlyList<RegionAreaSourceConstraint> SourceConstraints { get; }
}
