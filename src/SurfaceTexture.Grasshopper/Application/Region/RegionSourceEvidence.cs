using System;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Package-local IP06-W2 design verdict for one Selection patch/anchor. These are design labels, not a
/// frozen public enum. <see cref="GeometryOnly"/> is handed to the geometry-only W3 route; a strong-positive
/// or strong-negative verdict terminates this patch's evidence route.
/// </summary>
internal enum RegionEvidenceVerdict
{
    /// <summary>A current-Target subobject relation with a preserved ComponentIndex: bind directly.</summary>
    StrongTarget,

    /// <summary>Stale/unresolvable strong relation, or an invalid preserved current-Target component: Invalid.</summary>
    StrongInvalid,

    /// <summary>Strong subobject evidence is genuinely absent or lost: hand to W3 for unique shell correspondence.</summary>
    GeometryOnly
}

/// <summary>
/// Direct Rhino subobject facts for one Selection patch/anchor, captured before any detach. The captured
/// owning ObjectId and ComponentIndex are retained, not reduced to a boolean, so a positive relation can
/// still name its source part downstream. Coordinates and history are never consulted.
///
/// A parent ObjectId only proves which Rhino object the value came from; it cannot prove which current
/// Target source part was selected. Direct subobject strong provenance therefore requires the component
/// fact itself (<see cref="ComponentIndexPreserved"/>).
/// </summary>
internal readonly struct RegionDirectReference
{
    internal RegionDirectReference(
        bool resolvesInOwningDocument,
        bool referencesCurrentTargetObject,
        bool componentIndexPreserved,
        bool componentIsOnTargetShell,
        Guid referencedObjectId,
        int componentIndexTypeValue,
        int componentIndexValue)
    {
        ResolvesInOwningDocument = resolvesInOwningDocument;
        ReferencesCurrentTargetObject = referencesCurrentTargetObject;
        ComponentIndexPreserved = componentIndexPreserved;
        ComponentIsOnTargetShell = componentIsOnTargetShell;
        ReferencedObjectId = referencedObjectId;
        ComponentIndexTypeValue = componentIndexTypeValue;
        ComponentIndexValue = componentIndexValue;
    }

    /// <summary>True when the referenced object/subobject still resolves in the owning document.</summary>
    internal bool ResolvesInOwningDocument { get; }

    /// <summary>True when the reference names the current Target object in the same owning document.</summary>
    internal bool ReferencesCurrentTargetObject { get; }

    /// <summary>
    /// True when the host route genuinely preserved a non-unset ComponentIndex. False when the component
    /// was lost/unset, in which case the optional subobject strong route is unavailable.
    /// </summary>
    internal bool ComponentIndexPreserved { get; }

    /// <summary>True when the preserved ComponentIndex still names a component of the Target original shell.</summary>
    internal bool ComponentIsOnTargetShell { get; }

    /// <summary>The captured parent Rhino object id, or <see cref="Guid.Empty"/> when none was captured.</summary>
    internal Guid ReferencedObjectId { get; }

    /// <summary>The captured component type as <c>(int)Rhino.Geometry.ComponentIndexType</c>; <c>InvalidType</c> (0)
    /// when the goo route delivered no component, and -1 when the reference did not resolve.</summary>
    internal int ComponentIndexTypeValue { get; }

    /// <summary>The captured component index; -1 when unset or unresolved.</summary>
    internal int ComponentIndexValue { get; }

    /// <summary>
    /// True only when every captured direct fact positively binds: resolving same current Target object
    /// with a genuinely preserved ComponentIndex still on the Target original shell.
    /// </summary>
    internal bool IsStrongTarget =>
        ResolvesInOwningDocument
        && ReferencesCurrentTargetObject
        && ComponentIndexPreserved
        && ComponentIsOnTargetShell;
}

/// <summary>Fail-closed IP06-W2 classification of one Selection patch/anchor's direct source evidence.</summary>
internal static class RegionSourceEvidence
{
    /// <summary>
    /// Classifies one Selection patch/anchor per the Owner's fixed W2 decision tree:
    /// no referenced strong evidence -> GeometryOnly; an unresolvable reference -> StrongInvalid;
    /// a resolved reference with no preserved ComponentIndex carries only parent ObjectId/Selection
    /// identity -> GeometryOnly regardless of same/different ObjectId; a genuinely preserved foreign
    /// ComponentIndex -> StrongInvalid; same current Target with a preserved in-range ComponentIndex ->
    /// StrongTarget; a preserved current-Target ComponentIndex that is stale/out of range -> StrongInvalid.
    /// Geometry is never consulted by this classifier: geometry-only correspondence remains W3's job.
    /// </summary>
    internal static RegionEvidenceVerdict Classify(RegionDirectReference? directReference)
    {
        if (directReference is not { } direct)
        {
            return RegionEvidenceVerdict.GeometryOnly;
        }

        if (!direct.ResolvesInOwningDocument)
        {
            return RegionEvidenceVerdict.StrongInvalid;
        }

        // Parent ObjectId alone is only Selection-object identity. Without a preserved component fact,
        // same/different ObjectId both fall through to W3 geometry-only correspondence.
        if (!direct.ComponentIndexPreserved)
        {
            return RegionEvidenceVerdict.GeometryOnly;
        }

        // A genuinely preserved component on another Rhino object is concrete foreign subobject
        // provenance and stays terminal StrongInvalid; geometry must never rescue it.
        if (!direct.ReferencesCurrentTargetObject)
        {
            return RegionEvidenceVerdict.StrongInvalid;
        }

        return direct.ComponentIsOnTargetShell
            ? RegionEvidenceVerdict.StrongTarget
            : RegionEvidenceVerdict.StrongInvalid;
    }
}
