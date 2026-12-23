using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// IP06-W5 one normalized Area source constraint: the exact accepted W3 Area relation plus, only for an
/// accepted trimmed BrepFace Area relation, the original one-face trimmed Selection Brep that already
/// carries the native source-space active-region definition (the W3-proven compatible U/V parameterization
/// and the original Outer/Inner BrepLoop boundary topology). A WholePart or MeshFaceSet constraint carries a
/// null patch. The patch is a reference to the original solve input, never a rebuilt, copied or
/// Boolean-merged Brep; the value stores no current working-Mesh index, no ResolvedRegion, no combined
/// geometry, no predicate hierarchy and no persistence.
/// </summary>
internal readonly struct RegionAreaSourceConstraint
{
    internal RegionAreaSourceConstraint(RegionAcceptedRelation accepted, Brep? trimmedPatch)
    {
        Accepted = accepted;
        TrimmedPatch = trimmedPatch;
    }

    /// <summary>The exact accepted IP06-W3 Area relation retained unchanged from the resolution.</summary>
    internal RegionAcceptedRelation Accepted { get; }

    /// <summary>
    /// The original one-face trimmed Selection Brep for an accepted trimmed Area relation; null for a
    /// WholePart or MeshFaceSet constraint. It is the exact original solve input reference, never a copy.
    /// </summary>
    internal Brep? TrimmedPatch { get; }
}

/// <summary>
/// IP06-W5 Area source-constraint normalization. It consumes the original per-item Area Selection geometry
/// in aligned order with the accepted W3 Area resolutions and keeps the exact solve-local WholePart,
/// MeshFaceSet and trimmed BrepFace relations as the Area source-definition slice. Membership is the logical
/// OR of those exact accepted source constraints: it rematches no ownership, stores no combined geometry,
/// exposes no predicate hierarchy, and holds no canonical set identity or patch ordering. The retained
/// trimmed Area route additionally keeps the original one-face trimmed Selection Brep so W7 can later query
/// the native source-space active region without W5 precomputing any current-topology fact.
/// </summary>
internal static class RegionAreaSourceConstraintNormalizer
{
    /// <summary>
    /// The one W5 Area normalization. It consumes the
    /// original per-item Area Selection geometry in aligned order with the already accepted W3 Area
    /// resolutions and produces one <see cref="RegionAreaSourceConstraint"/> per accepted item. A WholePart or
    /// MeshFaceSet accepted relation carries only the exact relation; an accepted trimmed BrepFace relation
    /// additionally carries the original one-face trimmed Selection Brep as its
    /// <see cref="RegionAreaSourceConstraint.TrimmedPatch"/> reference. W3 ownership is trusted: the trimmed
    /// route is only ever produced for a one-face Selection, so this method does not rerun #408 and does not
    /// read any native face count. It fails closed (empty output) for an empty list, for a misaligned list, and
    /// for any item that is not an accepted binding, a Boundary BrepFace relation attempted as an Area
    /// constraint, a trimmed relation without its original Selection Brep, or a second reference-distinct
    /// source. Input order is preserved exactly; no constraint is sorted, merged, deduplicated, copied or
    /// rebuilt.
    /// </summary>
    internal static bool TryNormalize(
        IReadOnlyList<GeometryBase>? originalAreaSelections,
        IReadOnlyList<RegionAreaResolution>? areaResolutions,
        out RegionAreaSourceConstraint[] constraints)
    {
        ArgumentNullException.ThrowIfNull(originalAreaSelections);
        ArgumentNullException.ThrowIfNull(areaResolutions);

        constraints = Array.Empty<RegionAreaSourceConstraint>();
        if (originalAreaSelections.Count == 0 ||
            originalAreaSelections.Count != areaResolutions.Count)
        {
            return false;
        }

        var count = areaResolutions.Count;
        var accepted = new List<RegionAreaSourceConstraint>(count);
        var hasOperationSource = false;
        GeometryBase? operationSource = null;
        for (var index = 0; index < count; index++)
        {
            var resolution = areaResolutions[index];
            if (resolution.Outcome != RegionRouteOutcome.AcceptedBinding ||
                resolution.Relation is not { } relation ||
                !TryReadSourceConstraint(relation, originalAreaSelections[index], out var trimmedPatch))
            {
                constraints = Array.Empty<RegionAreaSourceConstraint>();
                return false;
            }

            if (!hasOperationSource)
            {
                operationSource = relation.Source;
                hasOperationSource = true;
            }
            else if (!ReferenceEquals(relation.Source, operationSource))
            {
                // One evaluated Region operation has one current Geometry Item. A second reference-distinct
                // source is a caller-contract violation, never a geometry-correspondence question.
                constraints = Array.Empty<RegionAreaSourceConstraint>();
                return false;
            }

            accepted.Add(new RegionAreaSourceConstraint(relation, trimmedPatch));
        }

        constraints = accepted.ToArray();
        return true;
    }

    /// <summary>
    /// Reads one accepted W5 Area source constraint from one accepted relation. WholePart and MeshFaceSet are
    /// the two #409 source-constraint kinds and carry no patch. An accepted trimmed Area BrepFace relation is
    /// the one relation kind that additionally retains the original one-face trimmed Selection Brep; any other
    /// BrepFace relation (a Boundary face) is not widened into this value. The accepted W3 trimmed route is
    /// only produced for a one-face Selection, so the one-face precondition is trusted from that route and no
    /// native face count is read here.
    /// </summary>
    private static bool TryReadSourceConstraint(
        RegionAcceptedRelation relation,
        GeometryBase? originalAreaSelection,
        out Brep? trimmedPatch)
    {
        trimmedPatch = null;
        switch (relation.Kind)
        {
            case RegionAcceptedRelationKind.WholePart:
            case RegionAcceptedRelationKind.MeshFaceSet:
                return true;

            case RegionAcceptedRelationKind.BrepFace:
                if (relation.Route != RegionGeometryRoute.BrepTrimmedArea ||
                    originalAreaSelection is not Brep trimmedSelection)
                {
                    return false;
                }

                trimmedPatch = trimmedSelection;
                return true;

            default:
                return false;
        }
    }

    /// <summary>
    /// The aggregate Area membership predicate over the accepted source constraints. Source identity is
    /// reference identity, never coordinate or shape equality. A negative <paramref name="sourceIndex"/> is
    /// not a current source face and is never selected. A whole-part anchor with a negative index (a whole
    /// Mesh) selects every non-negative current face index; a non-negative whole-part anchor selects exactly
    /// its accepted source part; a MeshFaceSet selects exactly the indices it carries. A trimmed BrepFace
    /// constraint is never a WholePart/MeshFaceSet membership fact, so it selects nothing here; the generic
    /// resolver fails the whole entry closed before this predicate when any retained trimmed patch is present.
    /// The query is idempotent, independent of the accepted list order, and performs no geometry range check.
    /// </summary>
    internal static bool IsSelectedSourcePart(
        IReadOnlyList<RegionAreaSourceConstraint> sourceConstraints,
        GeometryBase source,
        int sourceIndex)
    {
        ArgumentNullException.ThrowIfNull(sourceConstraints);
        ArgumentNullException.ThrowIfNull(source);

        if (sourceIndex < 0)
        {
            return false;
        }

        foreach (var constraint in sourceConstraints)
        {
            var relation = constraint.Accepted;
            if (!ReferenceEquals(relation.Source, source))
            {
                continue;
            }

            if (relation.Kind == RegionAcceptedRelationKind.MeshFaceSet)
            {
                if (ContainsFaceIndex(relation.SourceFaceIndices, sourceIndex))
                {
                    return true;
                }

                continue;
            }

            if (relation.Kind == RegionAcceptedRelationKind.WholePart &&
                (relation.SourceIndex < 0 || relation.SourceIndex == sourceIndex))
            {
                return true;
            }
        }

        return false;
    }

    private static bool ContainsFaceIndex(IReadOnlyList<int> faceIndices, int sourceIndex)
    {
        for (var index = 0; index < faceIndices.Count; index++)
        {
            if (faceIndices[index] == sourceIndex)
            {
                return true;
            }
        }

        return false;
    }
}
