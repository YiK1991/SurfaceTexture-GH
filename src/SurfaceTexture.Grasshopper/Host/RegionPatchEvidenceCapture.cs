using System;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.DocObjects;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Application;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>
/// IP06-W2 host-facing capture of direct Rhino subobject evidence for one Selection patch against the
/// current Target geometry item. It runs before any detach so the owning document + parent ObjectId +
/// ComponentIndex survive; detached copies are never used to reconstruct that history.
///
/// Recorded host fact (probed on Rhino/GH 8.30.26103.11001): the public Grasshopper goo route transfers
/// only parent-ObjectId-level evidence. <c>GH_Convert.ObjRefToGeometry</c> builds
/// <c>GH_Surface</c>/<c>GH_Curve</c> through their internal <c>ObjRef</c> constructors, which store only
/// a whole-object <c>m_objref</c> (and only for a headless owning document), so
/// <c>GH_Convert.GeometryToObjRef</c> never yields a ComponentIndex on this host. A real
/// <see cref="ObjRef"/> is the only concrete carrier of owning document + ObjectId + ComponentIndex; no
/// public goo route retains one here, so a same-ObjectId reference carries only parent-ObjectId evidence
/// and must classify as geometry-only (the optional strong subobject route is unavailable). No
/// package-local carrier is synthesized to force a ComponentIndex.
/// </summary>
internal static class RegionPatchEvidenceCapture
{
    /// <summary>
    /// Captures a direct Rhino subobject relation, or <see langword="null"/> when the patch carries no
    /// referenced-geometry evidence and must fall through to the geometry-only route. A referenced but
    /// unresolvable patch is returned as a non-binding reference so it stays Invalid. The captured
    /// ObjectId and ComponentIndex are retained at their actually delivered values; when the host route
    /// lost the component (<see cref="RegionDirectReference.ComponentIndexPreserved"/> false) the result
    /// classifies as geometry-only rather than a synthesized strong verdict.
    /// </summary>
    internal static RegionDirectReference? CaptureDirectReference(
        IGH_GeometricGoo patch,
        IGH_GeometricGoo target)
    {
        ArgumentNullException.ThrowIfNull(patch);
        ArgumentNullException.ThrowIfNull(target);

        if (!patch.IsReferencedGeometry)
        {
            return null;
        }

        var patchReference = GH_Convert.GeometryToObjRef(patch);
        if (patchReference?.Document is null)
        {
            return new RegionDirectReference(false, false, false, false, Guid.Empty, -1, -1);
        }

        var component = patchReference.GeometryComponentIndex;
        var componentIndexPreserved = !component.IsUnset();
        var targetReference = GH_Convert.GeometryToObjRef(target);
        if (targetReference?.Document is null)
        {
            return new RegionDirectReference(
                resolvesInOwningDocument: true,
                referencesCurrentTargetObject: false,
                componentIndexPreserved: componentIndexPreserved,
                componentIsOnTargetShell: false,
                referencedObjectId: patchReference.ObjectId,
                componentIndexTypeValue: (int)component.ComponentIndexType,
                componentIndexValue: component.Index);
        }

        var sameDocument = patchReference.Document.RuntimeSerialNumber == targetReference.Document.RuntimeSerialNumber;
        var sameObject = sameDocument && patchReference.ObjectId == targetReference.ObjectId;
        return new RegionDirectReference(
            resolvesInOwningDocument: true,
            referencesCurrentTargetObject: sameObject,
            componentIndexPreserved: componentIndexPreserved,
            componentIsOnTargetShell: sameObject && IsComponentOnTargetShell(component, targetReference),
            referencedObjectId: patchReference.ObjectId,
            componentIndexTypeValue: (int)component.ComponentIndexType,
            componentIndexValue: component.Index);
    }

    private static bool IsComponentOnTargetShell(ComponentIndex component, ObjRef targetReference)
    {
        // An unset component is not a resolved subobject binding: the strong subobject route is
        // unavailable, so it must never be reported as on-target-shell.
        if (component.IsUnset())
        {
            return false;
        }

        var geometry = targetReference.Geometry();
        return component.ComponentIndexType switch
        {
            ComponentIndexType.BrepFace => geometry is Brep brepFace && IsInRange(component.Index, brepFace.Faces.Count),
            ComponentIndexType.BrepEdge => geometry is Brep brepEdge && IsInRange(component.Index, brepEdge.Edges.Count),
            ComponentIndexType.BrepVertex => geometry is Brep brepVertex && IsInRange(component.Index, brepVertex.Vertices.Count),
            ComponentIndexType.BrepTrim => geometry is Brep brepTrim && IsInRange(component.Index, brepTrim.Trims.Count),
            ComponentIndexType.BrepLoop => geometry is Brep brepLoop && IsInRange(component.Index, brepLoop.Loops.Count),
            ComponentIndexType.MeshFace => geometry is Mesh meshFace && IsInRange(component.Index, meshFace.Faces.Count),
            ComponentIndexType.MeshVertex => geometry is Mesh meshVertex && IsInRange(component.Index, meshVertex.Vertices.Count),
            ComponentIndexType.MeshTopologyVertex => geometry is Mesh meshTopologyVertex &&
                IsInRange(component.Index, meshTopologyVertex.TopologyVertices.Count),
            ComponentIndexType.MeshTopologyEdge => geometry is Mesh meshTopologyEdge &&
                IsInRange(component.Index, meshTopologyEdge.TopologyEdges.Count),
            ComponentIndexType.MeshNgon => geometry is Mesh meshNgon && IsInRange(component.Index, meshNgon.Ngons.Count),
            _ => false
        };
    }

    private static bool IsInRange(int index, int count) => index >= 0 && index < count;
}
