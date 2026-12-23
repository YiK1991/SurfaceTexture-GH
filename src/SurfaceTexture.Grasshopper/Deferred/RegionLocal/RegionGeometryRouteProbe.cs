using System;
using System.Collections.Generic;
using BigInteger = System.Numerics.BigInteger;
using Rhino;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using SurfaceTexture.Grasshopper.Application;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>Exact kind of one solve-local accepted source relation. A design label, not a persistent identity.</summary>
internal enum RegionAcceptedRelationKind
{
    /// <summary>R3c: the exact current Target Brep edge that carries the whole original Selection span.</summary>
    BrepEdge,

    /// <summary>R3d / R4f: the exact current Target active face that carries the whole original Selection span.</summary>
    BrepFace,

    /// <summary>R3a: an ordered original-curve span partition with one accepted current face anchor per span.</summary>
    BrepFaceChain,

    /// <summary>R5e: the exact current source Mesh topology edge that carries the whole original Selection span.</summary>
    MeshTopologyEdge,

    /// <summary>R5e: the current source Mesh with its accepted ordered span partition (no topology edge).</summary>
    MeshWhole,

    /// <summary>R5c/R5d: the exact current source Mesh face-index set accepted by the bounded face-set embedding.</summary>
    MeshFaceSet,

    /// <summary>R1b/R1c/R4a/R4b/R4c/R5a/R5b: the whole current source part (Brep face or source Mesh).</summary>
    WholePart
}

/// <summary>
/// One ordered original-curve span with its accepted current source anchor. Used by the R3a face-chain and
/// the R5e whole-Mesh route so W4 does not rematch. <see cref="SourceIndex"/> is the current Brep face index
/// (R3a) or current Mesh face index (R5e).
/// </summary>
internal readonly struct RegionSourceSpanAnchor
{
    internal RegionSourceSpanAnchor(double start, double end, int sourceIndex)
    {
        Start = start;
        End = end;
        SourceIndex = sourceIndex;
    }

    internal double Start { get; }

    internal double End { get; }

    internal int SourceIndex { get; }
}

/// <summary>
/// The exact unique solve-local relation for one GeometryOnly accepted W3 binding. It is rebuilt from the
/// current Target source geometry on every solve, carries no persistent ID and no working-Mesh ancestry.
/// </summary>
internal readonly struct RegionAcceptedRelation
{
    private static readonly RegionSourceSpanAnchor[] NoSpans = Array.Empty<RegionSourceSpanAnchor>();

    private static readonly int[] NoFaceIndices = Array.Empty<int>();

    internal RegionAcceptedRelation(
        RegionGeometryRoute route,
        RegionAcceptedRelationKind kind,
        GeometryBase source,
        int sourceIndex,
        IReadOnlyList<RegionSourceSpanAnchor>? spanAnchors = null,
        IReadOnlyList<int>? sourceFaceIndices = null)
    {
        Route = route;
        Kind = kind;
        Source = source;
        SourceIndex = sourceIndex;
        SpanAnchors = spanAnchors ?? NoSpans;
        SourceFaceIndices = sourceFaceIndices ?? NoFaceIndices;
    }

    internal RegionGeometryRoute Route { get; }

    internal RegionAcceptedRelationKind Kind { get; }

    /// <summary>The exact current Target source geometry the relation is anchored in (Brep or Mesh).</summary>
    internal GeometryBase Source { get; }

    /// <summary>Current source part index (Brep edge/face or Mesh topology edge); -1 when the relation is whole or a face set.</summary>
    internal int SourceIndex { get; }

    /// <summary>Ordered original-curve span partition with one current source anchor per span (R3a/R5e only).</summary>
    internal IReadOnlyList<RegionSourceSpanAnchor> SpanAnchors { get; }

    /// <summary>Exact current source face-index set (R5c/R5d <see cref="RegionAcceptedRelationKind.MeshFaceSet"/> only).</summary>
    internal IReadOnlyList<int> SourceFaceIndices { get; }
}

/// <summary>Host-facing Boundary resolution: the pure outcome plus the exact accepted binding, if any.</summary>
internal readonly struct RegionBoundaryResolution
{
    internal RegionBoundaryResolution(
        RegionRouteOutcome outcome,
        RegionAcceptedRelation? relation,
        RegionDirectReference? directReference)
    {
        Outcome = outcome;
        Relation = relation;
        DirectReference = directReference;
    }

    internal RegionRouteOutcome Outcome { get; }

    /// <summary>Exact solve-local relation when the GeometryOnly outcome is Accepted; null otherwise.</summary>
    internal RegionAcceptedRelation? Relation { get; }

    /// <summary>Existing W2 direct reference when the outcome is StrongTarget; null otherwise.</summary>
    internal RegionDirectReference? DirectReference { get; }
}

/// <summary>Host-facing Area resolution: the pure outcome plus the exact accepted binding, if any.</summary>
internal readonly struct RegionAreaResolution
{
    internal RegionAreaResolution(
        RegionRouteOutcome outcome,
        RegionAcceptedRelation? relation,
        RegionDirectReference? directReference)
    {
        Outcome = outcome;
        Relation = relation;
        DirectReference = directReference;
    }

    internal RegionRouteOutcome Outcome { get; }

    /// <summary>Exact solve-local relation when the GeometryOnly outcome is Accepted; null otherwise.</summary>
    internal RegionAcceptedRelation? Relation { get; }

    /// <summary>Existing W2 direct reference when the outcome is StrongTarget; null otherwise.</summary>
    internal RegionDirectReference? DirectReference { get; }
}

/// <summary>
/// IP06-W3 host-facing route probe. It grounds one Selection against the current Target with the accepted
/// native facts and hands the resulting complete-relation count to <see cref="RegionRouteShell"/>. When the
/// count is exactly one it also returns the exact solve-local relation Host already found, so W4/W5 do not
/// rematch. Candidate discovery (<c>Brep.ClosestPoint</c>, <c>Mesh.ClosestPoint</c>) only narrows
/// candidates; acceptance is always a whole-Selection complete relation, so a nearest/closest-only match
/// can never close a verdict. The owning <c>ModelAbsoluteTolerance</c> is the only world-distance threshold.
/// </summary>
internal static class RegionGeometryRouteProbe
{
    // ------------------------------------------------------------------ Boundary routes (#377)

    internal static RegionBoundaryResolution ResolveBoundary(
        RegionDirectReference? directReference,
        GeometryBase boundarySelection,
        GeometryBase targetShell,
        GeometrySourceKind targetKind,
        double absoluteTolerance)
    {
        var verdict = RegionSourceEvidence.Classify(directReference);
        if (RegionRouteShell.TryResolveStrongVerdict(
                verdict, directReference, out var strongOutcome, out var retainedReference))
        {
            // Strong verdicts are terminal: the geometry matcher is never entered, and a strong positive
            // keeps the already-retained W2 direct reference.
            return new RegionBoundaryResolution(strongOutcome, null, retainedReference);
        }

        ArgumentNullException.ThrowIfNull(boundarySelection);
        ArgumentNullException.ThrowIfNull(targetShell);
        RegionNativeGrounding.ValidateTolerance(absoluteTolerance);

        if (boundarySelection is not Curve curve)
        {
            throw new ArgumentException("A Boundary Selection must be a Curve.", nameof(boundarySelection));
        }

        return targetKind switch
        {
            GeometrySourceKind.Mesh => ResolveMeshBoundary(curve, RequireMesh(targetShell), absoluteTolerance),
            GeometrySourceKind.Surface => ResolveBrepBoundary(curve, targetShell, surface: true, absoluteTolerance),
            GeometrySourceKind.Brep => ResolveBrepBoundary(curve, targetShell, surface: false, absoluteTolerance),
            _ => throw new ArgumentOutOfRangeException(nameof(targetKind), targetKind, "Unknown Target source kind.")
        };
    }

    private static RegionBoundaryResolution ResolveBrepBoundary(
        Curve curve, GeometryBase targetShell, bool surface, double tolerance)
    {
        var brep = AcquireAnalysisBrep(targetShell, out var ownsAnalysisBrep);
        try
        {
            var completeEdges = BrepCompleteEdgeExplanations(curve, brep, tolerance);
            var completeFaces = BrepCompleteFaceExplanations(curve, brep, tolerance);
            var faceChain = BrepShellFaceChain(curve, brep, tolerance);
            var relation = surface
                ? RegionBoundaryRelationClassifier.ClassifySurface(completeFaces)
                : RegionBoundaryRelationClassifier.ClassifyBrep(completeEdges, completeFaces, faceChain is not null);
            var outcome = RegionRouteShell.Resolve(RegionEvidenceVerdict.GeometryOnly, relation.Route, relation.Count);
            var binding = outcome == RegionRouteOutcome.AcceptedBinding
                ? BuildBrepBoundaryBinding(relation.Route, targetShell, completeEdges, completeFaces, faceChain)
                : null;
            return new RegionBoundaryResolution(outcome, binding, null);
        }
        finally
        {
            if (ownsAnalysisBrep)
            {
                brep.Dispose();
            }
        }
    }

    private static RegionAcceptedRelation? BuildBrepBoundaryBinding(
        RegionGeometryRoute route,
        GeometryBase bindingSource,
        IReadOnlyList<int> completeEdges,
        IReadOnlyList<int> completeFaces,
        IReadOnlyList<RegionSourceSpanAnchor>? faceChain)
    {
        switch (route)
        {
            case RegionGeometryRoute.BrepBoundaryTargetEdge when completeEdges.Count == 1:
                return new RegionAcceptedRelation(
                    route, RegionAcceptedRelationKind.BrepEdge, bindingSource, completeEdges[0]);
            case RegionGeometryRoute.BrepBoundarySingleFace when completeFaces.Count == 1:
            case RegionGeometryRoute.SurfaceBoundarySingleFace when completeFaces.Count == 1:
                return new RegionAcceptedRelation(
                    route, RegionAcceptedRelationKind.BrepFace, bindingSource, completeFaces[0]);
            case RegionGeometryRoute.BrepBoundaryShellFaceChain when faceChain is not null:
                return new RegionAcceptedRelation(
                    route, RegionAcceptedRelationKind.BrepFaceChain, bindingSource, -1, faceChain);
            default:
                return null;
        }
    }

    private static RegionBoundaryResolution ResolveMeshBoundary(Curve curve, Mesh mesh, double tolerance)
    {
        // The accepted R5e representation is the qualified PolylineCurve Mesh-patch boundary: no arbitrary
        // Curve path can close this route.
        if (curve is not PolylineCurve polyline)
        {
            return new RegionBoundaryResolution(RegionRouteOutcome.NoCompleteRelation, null, null);
        }

        var spans = MeshPolylineSpans(polyline, mesh, tolerance);
        var completeTopologyEdges = MeshTopologyEdgeExplanations(polyline, mesh, tolerance);
        var relation = RegionBoundaryRelationClassifier.ClassifyMesh(spans is not null, completeTopologyEdges);
        var outcome = RegionRouteShell.Resolve(RegionEvidenceVerdict.GeometryOnly, relation.Route, relation.Count);

        RegionAcceptedRelation? binding = null;
        if (outcome == RegionRouteOutcome.AcceptedBinding && relation.Count == 1)
        {
            if (completeTopologyEdges.Count == 1)
            {
                binding = new RegionAcceptedRelation(
                    relation.Route, RegionAcceptedRelationKind.MeshTopologyEdge, mesh, completeTopologyEdges[0]);
            }
            else if (spans is not null)
            {
                binding = new RegionAcceptedRelation(
                    relation.Route, RegionAcceptedRelationKind.MeshWhole, mesh, -1, spans);
            }
        }

        return new RegionBoundaryResolution(outcome, binding, null);
    }

    private static List<int> BrepCompleteFaceExplanations(Curve curve, Brep brep, double tolerance)
    {
        var complete = new List<int>();
        for (var index = 0; index < brep.Faces.Count; index++)
        {
            var face = brep.Faces[index];
            var succeeded = Intersection.CurveBrepFace(
                curve, face, tolerance, out var overlapCurves, out var intersectionPoints);
            try
            {
                if (!succeeded)
                {
                    // Native overlap processing failed: the partial event arrays are not a complete witness.
                    continue;
                }

                var eventParameters = new List<double>();
                if (intersectionPoints is not null)
                {
                    eventParameters.AddRange(RegionNativeGrounding.MapPointsToCurveParameters(curve, intersectionPoints));
                }

                eventParameters.AddRange(RegionNativeGrounding.MapOverlapCurveEvents(curve, overlapCurves));
                if (RegionNativeGrounding.SpansCompletelyOn(
                        curve,
                        eventParameters,
                        midpoint => RegionNativeGrounding.IsOnActiveFace(face, midpoint, tolerance, out _)))
                {
                    complete.Add(index);
                }
            }
            finally
            {
                // The native overlap curves are analysis-only and owned by this call.
                DisposeCurves(overlapCurves);
            }
        }

        return complete;
    }

    private static List<int> BrepCompleteEdgeExplanations(Curve curve, Brep brep, double tolerance)
    {
        var complete = new List<int>();
        for (var index = 0; index < brep.Edges.Count; index++)
        {
            var edgeCurve = brep.Edges[index].EdgeCurve;
            if (edgeCurve is null)
            {
                continue;
            }

            // Source-topology edge acceptance is exactly the union of the real CurveCurve OverlapA
            // intervals covering the whole original Selection domain. Zero overlap events (a point
            // contact), a partial overlap or a disjoint interval with an uncovered gap can never be an
            // edge explanation; no midpoint/ClosestPoint gap fill or parameter tolerance is used.
            var intervals = new List<(double Start, double End)>();
            using var events = Intersection.CurveCurve(curve, edgeCurve, tolerance, tolerance);
            if (events is not null)
            {
                for (var eventIndex = 0; eventIndex < events.Count; eventIndex++)
                {
                    var intersection = events[eventIndex];
                    if (intersection.IsOverlap)
                    {
                        intervals.Add((intersection.OverlapA.T0, intersection.OverlapA.T1));
                    }
                }
            }

            if (RegionNativeGrounding.DomainFullyCovered(curve.Domain.Min, curve.Domain.Max, intervals))
            {
                complete.Add(index);
            }
        }

        return complete;
    }

    /// <summary>
    /// R3a target-shell-face-chain: an ordered partition of the original curve (from the returned CurveBrep
    /// curve parameters plus the mapped native overlap start/end points) with one accepted current Target
    /// face anchor per span, or <see langword="null"/> when the whole loop is not a complete shell
    /// face-chain. The span anchors are never converted to edges.
    /// </summary>
    private static List<RegionSourceSpanAnchor>? BrepShellFaceChain(Curve curve, Brep brep, double tolerance)
    {
        var succeeded = Intersection.CurveBrep(
            curve, brep, tolerance, out var overlapCurves, out _, out var curveParameters);
        try
        {
            if (!succeeded)
            {
                // Native overlap processing failed: the partial event arrays are not a complete witness.
                return null;
            }

            var eventParameters = new List<double>();
            if (curveParameters is not null)
            {
                eventParameters.AddRange(curveParameters);
            }

            eventParameters.AddRange(RegionNativeGrounding.MapOverlapCurveEvents(curve, overlapCurves));
            if (eventParameters.Count == 0)
            {
                return null;
            }

            var spans = RegionNativeGrounding.PartitionSpans(curve.Domain, eventParameters);
            if (spans.Count == 0)
            {
                return null;
            }

            var anchors = new List<RegionSourceSpanAnchor>(spans.Count);
            foreach (var span in spans)
            {
                var midpoint = curve.PointAt((span.Start + span.End) * 0.5);
                if (!RegionNativeGrounding.IsOnBrepShell(brep, midpoint, tolerance, out _))
                {
                    return null;
                }

                if (!RegionNativeGrounding.TryClosestComponent(brep, midpoint, tolerance, out var component, out _) ||
                    component.ComponentIndexType != ComponentIndexType.BrepFace)
                {
                    return null;
                }

                anchors.Add(new RegionSourceSpanAnchor(span.Start, span.End, component.Index));
            }

            return anchors;
        }
        finally
        {
            // The native overlap curves are analysis-only and owned by this call.
            DisposeCurves(overlapCurves);
        }
    }

    private static List<RegionSourceSpanAnchor>? MeshPolylineSpans(
        PolylineCurve polyline, Mesh mesh, double tolerance)
    {
        var points = Intersection.MeshPolyline(mesh, polyline, out _);
        var eventParameters = new List<double>();
        if (points is not null)
        {
            foreach (var point in points)
            {
                if (polyline.ClosestPoint(point, out var parameter))
                {
                    eventParameters.Add(parameter);
                }
            }
        }

        var spans = RegionNativeGrounding.PartitionSpans(polyline.Domain, eventParameters);
        if (spans.Count == 0)
        {
            return null;
        }

        var anchors = new List<RegionSourceSpanAnchor>(spans.Count);
        foreach (var span in spans)
        {
            var midpoint = polyline.PointAt((span.Start + span.End) * 0.5);
            if (!RegionNativeGrounding.IsOnMesh(mesh, midpoint, tolerance, out var faceIndex))
            {
                return null;
            }

            anchors.Add(new RegionSourceSpanAnchor(span.Start, span.End, faceIndex));
        }

        return anchors;
    }

    private static List<int> MeshTopologyEdgeExplanations(
        PolylineCurve polyline, Mesh mesh, double tolerance)
    {
        var complete = new List<int>();
        var vertices = RegionNativeGrounding.PolylineVertices(polyline);
        if (vertices.Count == 0)
        {
            return complete;
        }

        var topologyEdges = mesh.TopologyEdges;
        for (var index = 0; index < topologyEdges.Count; index++)
        {
            var connectedFaces = topologyEdges.GetConnectedFaces(index);
            if (connectedFaces is null || connectedFaces.Length < 2)
            {
                continue;
            }

            // Every real polyline vertex must lie on the same finite topology-edge segment. No
            // densification, sampling or midpoint gap fill.
            var line = topologyEdges.EdgeLine(index);
            var allOnEdge = true;
            foreach (var vertex in vertices)
            {
                if (vertex.DistanceTo(line.ClosestPoint(vertex, true)) > tolerance)
                {
                    allOnEdge = false;
                    break;
                }
            }

            if (allOnEdge)
            {
                complete.Add(index);
            }
        }

        return complete;
    }

    // ------------------------------------------------------------------ Area routes (#378)

    internal static RegionAreaResolution ResolveArea(
        RegionDirectReference? directReference,
        GeometryBase areaSelection,
        GeometryBase targetShell,
        GeometrySourceKind targetKind,
        double absoluteTolerance)
    {
        var verdict = RegionSourceEvidence.Classify(directReference);
        if (RegionRouteShell.TryResolveStrongVerdict(
                verdict, directReference, out var strongOutcome, out var retainedReference))
        {
            // Strong verdicts are terminal: the geometry matcher is never entered, and a strong positive
            // keeps the already-retained W2 direct reference.
            return new RegionAreaResolution(strongOutcome, null, retainedReference);
        }

        ArgumentNullException.ThrowIfNull(areaSelection);
        ArgumentNullException.ThrowIfNull(targetShell);
        RegionNativeGrounding.ValidateTolerance(absoluteTolerance);

        return targetKind switch
        {
            GeometrySourceKind.Mesh => ResolveMeshArea(areaSelection, RequireMesh(targetShell), absoluteTolerance),
            GeometrySourceKind.Brep or GeometrySourceKind.Surface =>
                ResolveBrepArea(areaSelection, targetShell, absoluteTolerance),
            _ => throw new ArgumentOutOfRangeException(nameof(targetKind), targetKind, "Unknown Target source kind.")
        };
    }

    private static RegionAreaResolution ResolveBrepArea(
        GeometryBase areaSelection, GeometryBase targetShell, double tolerance)
    {
        if (areaSelection is not Brep selection)
        {
            throw new ArgumentException("A Brep/Surface Area Selection must be a Brep or Surface.", nameof(areaSelection));
        }

        var target = AcquireAnalysisBrep(targetShell, out var ownsAnalysisBrep);
        try
        {
            var wholeSourcePartEqual = selection.Faces.Count == 1
                && target.Faces.Count == 1
                && RegionNativeGrounding.HasAcceptedTrimShape(selection, target)
                && selection.IsDuplicate(target, tolerance);
            var untrimmedSurface = selection.Faces.Count == 1 && selection.Faces[0].IsSurface;
            List<int> matches;
            if (wholeSourcePartEqual)
            {
                matches = new List<int>();
            }
            else if (untrimmedSurface)
            {
                matches = ExactTargetFaceMatches(selection, target, tolerance);
            }
            else if (selection.Faces.Count == 1)
            {
                matches = TrimmedTargetFaceExplanations(selection, target);
            }
            else
            {
                matches = new List<int>();
            }

            var relation = RegionAreaRelationClassifier.ClassifyBrep(
                selection.Faces.Count, wholeSourcePartEqual, untrimmedSurface, matches);
            var outcome = RegionRouteShell.Resolve(RegionEvidenceVerdict.GeometryOnly, relation.Route, relation.Count);

            RegionAcceptedRelation? binding = null;
            if (outcome == RegionRouteOutcome.AcceptedBinding && relation.Count == 1)
            {
                switch (relation.Route)
                {
                    case RegionGeometryRoute.BrepWholeFaceArea:
                        var faceIndex = wholeSourcePartEqual ? 0 : matches[0];
                        // Bind the ORIGINAL current Target source geometry; the Brep conversion is analysis only.
                        binding = new RegionAcceptedRelation(
                            relation.Route, RegionAcceptedRelationKind.WholePart, targetShell, faceIndex);
                        break;
                    case RegionGeometryRoute.BrepTrimmedArea:
                        // The accepted #408 trimmed relation is one existing BrepFace explanation.
                        binding = new RegionAcceptedRelation(
                            relation.Route, RegionAcceptedRelationKind.BrepFace, targetShell, matches[0]);
                        break;
                }
            }

            return new RegionAreaResolution(outcome, binding, null);
        }
        finally
        {
            if (ownsAnalysisBrep)
            {
                target.Dispose();
            }
        }
    }

    private static List<int> ExactTargetFaceMatches(Brep selection, Brep target, double tolerance)
    {
        var matches = new List<int>();
        for (var index = 0; index < target.Faces.Count; index++)
        {
            var faceBrep = target.Faces[index].DuplicateFace(true);
            try
            {
                if (faceBrep is not null &&
                    selection.IsDuplicate(faceBrep, tolerance) &&
                    RegionNativeGrounding.HasAcceptedTrimShape(selection, faceBrep))
                {
                    matches.Add(index);
                }
            }
            finally
            {
                faceBrep?.Dispose();
            }
        }

        return matches;
    }

    // ------------------------------------------------------------------ trimmed Area oracle (#408)

    /// <summary>
    /// The accepted #408 trimmed Area oracle for one one-face Selection: every current Target face index
    /// whose active region completely explains the Selection's active region. A0 proves an exact shared
    /// parameterization, rung 1 uses the original BrepLoop 2D <c>PlanarClosedCurveRelationship</c>, and
    /// rung 2 uses the bounded native Boolean residual only for touch/coincidence/indeterminate cases.
    /// Every analysis curve is disposed locally; a failed native call contributes no explanation and never
    /// escalates the tolerance.
    /// </summary>
    private static List<int> TrimmedTargetFaceExplanations(Brep selection, Brep target)
    {
        var complete = new List<int>();
        if (selection.Faces.Count != 1)
        {
            return complete;
        }

        var selectionFace = selection.Faces[0];
        for (var index = 0; index < target.Faces.Count; index++)
        {
            if (IsCompleteTrimmedTargetFace(selectionFace, target.Faces[index]))
            {
                complete.Add(index);
            }
        }

        return complete;
    }

    private static bool IsCompleteTrimmedTargetFace(BrepFace selectionFace, BrepFace targetFace)
    {
        var selectionSurface = selectionFace.UnderlyingSurface();
        var targetSurface = targetFace.UnderlyingSurface();
        if (selectionSurface is null ||
            targetSurface is null ||
            !SameUvParameterization(selectionSurface, targetSurface) ||
            !TryDeriveUvApiTolerance(selectionFace, targetFace, out var uvTolerance))
        {
            return false;
        }

        var owned = new List<Curve>();
        try
        {
            if (!TryFaceLoops(selectionFace, owned, out var outer, out var inners) ||
                !TryFaceLoops(targetFace, owned, out var targetOuter, out var targetInners))
            {
                return false;
            }

            var rung1 = Rung1Decide(outer, inners, targetOuter, targetInners, uvTolerance);
            return rung1 ?? Rung2Decide(outer, inners, targetOuter, targetInners, uvTolerance);
        }
        finally
        {
            DisposeCurves(owned);
        }
    }

    /// <summary>
    /// A0 parameterization gate: exact U/V domains, read-only <c>ToNurbsSurface(0.0, out accuracy)</c> with
    /// <c>accuracy == 1</c>, and exact parameterization-preserving NURBS equality. No
    /// <c>MakeCompatible</c>, reparameterization, <c>Pull</c> or <c>Project</c>.
    /// </summary>
    private static bool SameUvParameterization(Surface selectionSurface, Surface targetSurface)
    {
        if (selectionSurface.Domain(0).Min != targetSurface.Domain(0).Min ||
            selectionSurface.Domain(0).Max != targetSurface.Domain(0).Max ||
            selectionSurface.Domain(1).Min != targetSurface.Domain(1).Min ||
            selectionSurface.Domain(1).Max != targetSurface.Domain(1).Max)
        {
            return false;
        }

        var selectionNurbs = ToNurbsChecked(selectionSurface, out var selectionAccuracy);
        var targetNurbs = ToNurbsChecked(targetSurface, out var targetAccuracy);
        try
        {
            return selectionNurbs is not null &&
                targetNurbs is not null &&
                selectionAccuracy == 1 &&
                targetAccuracy == 1 &&
                selectionNurbs.EpsilonEquals(targetNurbs, 0.0);
        }
        finally
        {
            DisposeNurbs(selectionSurface, selectionNurbs);
            DisposeNurbs(targetSurface, targetNurbs);
        }
    }

    private static NurbsSurface? ToNurbsChecked(Surface surface, out int accuracy)
    {
        if (surface is NurbsSurface nurbs)
        {
            accuracy = 1;
            return nurbs;
        }

        return surface.ToNurbsSurface(0.0, out accuracy);
    }

    private static void DisposeNurbs(Surface source, NurbsSurface? nurbs)
    {
        if (nurbs is not null && !ReferenceEquals(nurbs, source))
        {
            nurbs.Dispose();
        }
    }

    /// <summary>
    /// The #408 numeric contract: <c>max(every participating finite/set BrepTrim toleranceU/toleranceV,
    /// RhinoMath.ZeroTolerance)</c>. Literal 0.0 is valid; UnsetValue / negative / non-finite makes the
    /// candidate unavailable, never a larger-scalar retry.
    /// </summary>
    private static bool TryDeriveUvApiTolerance(
        BrepFace selectionFace, BrepFace targetFace, out double uvTolerance)
    {
        uvTolerance = RhinoMath.ZeroTolerance;
        return AccumulateTrimTolerance(selectionFace, ref uvTolerance) &&
            AccumulateTrimTolerance(targetFace, ref uvTolerance);
    }

    private static bool AccumulateTrimTolerance(BrepFace face, ref double uvTolerance)
    {
        for (var loopIndex = 0; loopIndex < face.Loops.Count; loopIndex++)
        {
            var loop = face.Loops[loopIndex];
            for (var trimIndex = 0; trimIndex < loop.Trims.Count; trimIndex++)
            {
                loop.Trims[trimIndex].GetTolerances(out var toleranceU, out var toleranceV);
                if (toleranceU == RhinoMath.UnsetValue ||
                    toleranceV == RhinoMath.UnsetValue ||
                    !double.IsFinite(toleranceU) ||
                    !double.IsFinite(toleranceV) ||
                    toleranceU < 0.0 ||
                    toleranceV < 0.0)
                {
                    return false;
                }

                uvTolerance = Math.Max(uvTolerance, Math.Max(toleranceU, toleranceV));
            }
        }

        return true;
    }

    private static bool TryFaceLoops(BrepFace face, List<Curve> owned, out Curve outer, out List<Curve> inners)
    {
        Curve? found = null;
        var holes = new List<Curve>();
        outer = null!;
        inners = holes;
        for (var loopIndex = 0; loopIndex < face.Loops.Count; loopIndex++)
        {
            var loop = face.Loops[loopIndex];
            var curve = loop.To2dCurve();
            if (curve is null)
            {
                // Accepted W7 fail-closed policy for the same native fact: a null To2dCurve() leaves the
                // active region unexplained, so the route must not certify an incomplete loop set. Never
                // widen the conversion or skip the loop. Owned curves stay with the caller's finally.
                return false;
            }

            owned.Add(curve);
            if (!curve.IsClosed || !curve.IsPlanar(RhinoMath.ZeroTolerance))
            {
                return false;
            }

            switch (loop.LoopType)
            {
                case BrepLoopType.Outer:
                    if (found is not null)
                    {
                        return false;
                    }

                    found = curve;
                    break;
                case BrepLoopType.Inner:
                    holes.Add(curve);
                    break;
                default:
                    return false;
            }
        }

        outer = found!;
        inners = holes;
        return found is not null;
    }

    /// <summary>
    /// A1 rung 1: original BrepLoop 2D <c>PlanarClosedCurveRelationship</c> at the #408 scalar. Strict
    /// containment that is directly decidable finishes here; a touch/coincidence/indeterminate result
    /// returns <see langword="null"/> so rung 2 decides.
    /// </summary>
    private static bool? Rung1Decide(
        Curve outer,
        IReadOnlyList<Curve> inners,
        Curve targetOuter,
        IReadOnlyList<Curve> targetInners,
        double uvTolerance)
    {
        var outerRelation = PlanarRelationship(outer, targetOuter, uvTolerance);
        if (outerRelation == RegionContainment.Disjoint || outerRelation == RegionContainment.BInsideA)
        {
            return false;
        }

        if (outerRelation != RegionContainment.AInsideB)
        {
            return null;
        }

        for (var holeIndex = 0; holeIndex < targetInners.Count; holeIndex++)
        {
            var hole = targetInners[holeIndex];
            var holeRelation = PlanarRelationship(hole, outer, uvTolerance);
            if (holeRelation == RegionContainment.Disjoint)
            {
                continue;
            }

            if (holeRelation == RegionContainment.BInsideA)
            {
                return false;
            }

            if (holeRelation != RegionContainment.AInsideB)
            {
                return null;
            }

            var masked = false;
            for (var innerIndex = 0; innerIndex < inners.Count; innerIndex++)
            {
                if (PlanarRelationship(hole, inners[innerIndex], uvTolerance) == RegionContainment.AInsideB)
                {
                    masked = true;
                    break;
                }
            }

            if (!masked)
            {
                return null;
            }
        }

        return true;
    }

    private static RegionContainment? PlanarRelationship(Curve a, Curve b, double uvTolerance)
    {
        var relation = Curve.PlanarClosedCurveRelationship(a, b, Plane.WorldXY, uvTolerance);
        return relation switch
        {
            RegionContainment.Disjoint or RegionContainment.MutualIntersection or
                RegionContainment.AInsideB or RegionContainment.BInsideA => relation,
            _ => null
        };
    }

    /// <summary>
    /// A1 rung 2: the accepted #408 bounded native Boolean residual route, used only after rung 1 is
    /// indeterminate. Selection outer minus Target outer must leave no residual; each Target inner hole is
    /// intersected with the Selection outer and the Selection inner loops are subtracted from that overlap;
    /// any remaining active overlap rejects the candidate. All Boolean result curves are analysis-only and
    /// disposed locally.
    /// </summary>
    private static bool Rung2Decide(
        Curve outer,
        IReadOnlyList<Curve> inners,
        Curve targetOuter,
        IReadOnlyList<Curve> targetInners,
        double uvTolerance)
    {
        Curve[]? residualOutside;
        try
        {
            residualOutside = Curve.CreateBooleanDifference(outer, targetOuter, uvTolerance);
        }
        catch (Exception)
        {
            return false;
        }

        var residualOutsideCount = residualOutside?.Length ?? 0;
        DisposeCurves(residualOutside);
        if (residualOutsideCount > 0)
        {
            return false;
        }

        for (var holeIndex = 0; holeIndex < targetInners.Count; holeIndex++)
        {
            Curve[]? overlaps;
            try
            {
                overlaps = Curve.CreateBooleanIntersection(outer, targetInners[holeIndex], uvTolerance);
            }
            catch (Exception)
            {
                return false;
            }

            if (overlaps is null || overlaps.Length == 0)
            {
                DisposeCurves(overlaps);
                continue;
            }

            var residualTotal = 0;
            for (var overlapIndex = 0; overlapIndex < overlaps.Length; overlapIndex++)
            {
                if (inners.Count == 0)
                {
                    residualTotal += 1;
                    continue;
                }

                Curve[]? residual;
                try
                {
                    residual = Curve.CreateBooleanDifference(overlaps[overlapIndex], inners, uvTolerance);
                }
                catch (Exception)
                {
                    DisposeCurves(overlaps);
                    return false;
                }

                residualTotal += residual?.Length ?? 0;
                DisposeCurves(residual);
            }

            DisposeCurves(overlaps);
            if (residualTotal > 0)
            {
                return false;
            }
        }

        return true;
    }

    private static void DisposeCurves(IReadOnlyList<Curve>? curves)
    {
        if (curves is null)
        {
            return;
        }

        for (var index = 0; index < curves.Count; index++)
        {
            curves[index]?.Dispose();
        }
    }

    private static RegionAreaResolution ResolveMeshArea(
        GeometryBase areaSelection, Mesh targetMesh, double tolerance)
    {
        if (areaSelection is not Mesh selection)
        {
            throw new ArgumentException("A Mesh Area Selection must be a Mesh.", nameof(areaSelection));
        }

        // A whole-Target-size selection keeps the accepted R5a/R5b structural-equality route; every proper
        // subset reaches the accepted R5c/R5d bounded face-set embedding and binds the exact source faces.
        var whole = selection.Faces.Count == targetMesh.Faces.Count;
        var embeddingCount = 0;
        List<int> faceIndices = new List<int>();
        if (!whole)
        {
            (embeddingCount, faceIndices, _) = CountCompleteFaceSetEmbeddings(selection, targetMesh, tolerance);
        }

        var structurallyEqual = whole && MeshStructuralEquality(selection, targetMesh, tolerance);
        var relation = RegionAreaRelationClassifier.ClassifyMesh(
            structurallyEqual, selection.Faces.Count, targetMesh.Faces.Count, embeddingCount);
        var outcome = RegionRouteShell.Resolve(RegionEvidenceVerdict.GeometryOnly, relation.Route, relation.Count);

        RegionAcceptedRelation? binding = null;
        if (outcome == RegionRouteOutcome.AcceptedBinding)
        {
            binding = relation.Route == RegionGeometryRoute.MeshWholeArea
                ? new RegionAcceptedRelation(
                    relation.Route, RegionAcceptedRelationKind.WholePart, targetMesh, -1)
                : new RegionAcceptedRelation(
                    relation.Route,
                    RegionAcceptedRelationKind.MeshFaceSet,
                    targetMesh,
                    -1,
                    spanAnchors: null,
                    sourceFaceIndices: faceIndices);
        }

        return new RegionAreaResolution(outcome, binding, null);
    }

    private static bool MeshStructuralEquality(Mesh selection, Mesh target, double tolerance)
    {
        if (selection.Vertices.Count != target.Vertices.Count || selection.Faces.Count != target.Faces.Count)
        {
            return false;
        }

        for (var index = 0; index < selection.Vertices.Count; index++)
        {
            if (selection.Vertices.Point3dAt(index).DistanceTo(target.Vertices.Point3dAt(index)) > tolerance)
            {
                return false;
            }
        }

        for (var index = 0; index < selection.Faces.Count; index++)
        {
            var selectionFace = selection.Faces.GetFace(index);
            var targetFace = target.Faces.GetFace(index);
            if (selectionFace.IsQuad != targetFace.IsQuad ||
                selectionFace.A != targetFace.A ||
                selectionFace.B != targetFace.B ||
                selectionFace.C != targetFace.C ||
                (selectionFace.IsQuad && selectionFace.D != targetFace.D))
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// W8 complete-Mesh equivalence: the ENTIRE frozen source Mesh and the ENTIRE current Target are proven
    /// equivalent as one whole through the same accepted W3 native face/vertex/edge matcher the R5c/R5d
    /// face-set route already uses. The ordinary same-index re-solve takes a native same-index positive
    /// (structural shape plus topology-vertex grouping, edge incidence and weld parity); otherwise one
    /// complete N-to-N embedding must exist uniquely and preserve every face winding. Non-manifold meshes,
    /// unused mesh vertices, an empty mesh and any non-finite/zero tolerance fail closed. The complete-N
    /// embedding preserves the cross-part source seam through one global injective topology-vertex map, so
    /// a pair accepted only by per-part or index-union coverage cannot pass. No new identity, fingerprint,
    /// registry, nearest/centroid route, W6 payload or persistent state is introduced.
    /// </summary>
    internal static bool MeshCompleteTargetEquivalent(Mesh original, Mesh current, double tolerance)
    {
        if (!double.IsFinite(tolerance) || tolerance <= 0.0 ||
            original.Faces.Count == 0 ||
            original.Faces.Count != current.Faces.Count ||
            original.Vertices.Count != current.Vertices.Count ||
            original.TopologyVertices.Count != current.TopologyVertices.Count ||
            original.TopologyEdges.Count != current.TopologyEdges.Count ||
            !original.IsValid ||
            !current.IsValid ||
            !HasOnlyManifoldEdges(original) ||
            !HasOnlyManifoldEdges(current))
        {
            return false;
        }

        if (MeshStructuralEquality(original, current, tolerance) &&
            AllFacesNonDegenerate(original, tolerance) &&
            AllFacesNonDegenerate(current, tolerance) &&
            SameIndexedNativeTopology(original, current))
        {
            // The same-index shortcut proves the structural/topology identity only. It must still run the
            // same per-effective-face consumer guard the unique N-to-N route runs, so a sub-tolerance
            // position drift can never be published as the same consumer surface. The identity topology
            // map is expressed as a null map, so the fast path allocates no second full-size dictionary.
            var identityFaceMap = IdentityFaceMap(original.Faces.Count);
            return CompleteEmbeddingPreservesOrientation(original, current, identityFaceMap) &&
                CompleteEmbeddingPreservesEffectiveFacets(original, current, identityFaceMap, null);
        }

        // The N-to-N face/vertex map cannot prove the placement of mesh vertices no face references, so an
        // unused-vertex mesh is accepted only by the exact index-aligned positive above.
        if (HasUnusedVertices(original) || HasUnusedVertices(current))
        {
            return false;
        }

        var (count, faceIndices, vertexMap) = CountCompleteFaceSetEmbeddings(original, current, tolerance);
        return count == 1 &&
            vertexMap is not null &&
            CompleteEmbeddingPreservesOrientation(original, current, faceIndices) &&
            CompleteEmbeddingPreservesEffectiveFacets(original, current, faceIndices, vertexMap);
    }

    private static int[] IdentityFaceMap(int faceCount)
    {
        var map = new int[faceCount];
        for (var face = 0; face < faceCount; face++)
        {
            map[face] = face;
        }

        return map;
    }

    private static bool HasOnlyManifoldEdges(Mesh mesh)
    {
        var edges = mesh.TopologyEdges;
        for (var edge = 0; edge < edges.Count; edge++)
        {
            if (edges.GetConnectedFaces(edge).Length > 2)
            {
                return false;
            }
        }

        return true;
    }

    private static bool HasUnusedVertices(Mesh mesh)
    {
        var used = new bool[mesh.Vertices.Count];
        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            var corners = mesh.Faces.GetFace(face);
            used[corners.A] = true;
            used[corners.B] = true;
            used[corners.C] = true;
            if (corners.IsQuad)
            {
                used[corners.D] = true;
            }
        }

        for (var vertex = 0; vertex < used.Length; vertex++)
        {
            if (!used[vertex])
            {
                return true;
            }
        }

        return false;
    }

    private static bool AllFacesNonDegenerate(Mesh mesh, double tolerance)
    {
        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            var cycle = mesh.TopologyVertices.IndicesFromFace(face);
            if (cycle is null || cycle.Length < 3 || IsDegenerateFace(mesh, face, cycle, tolerance))
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// The native same-index topology proof for the ordinary re-solve: topology-vertex grouping by mesh
    /// vertex ordinal, and every source topology edge resolved on the current Mesh by its mapped endpoint
    /// pair with the same incident-face set and <c>IsEdgeUnwelded</c> state. Raw topology edge IDs are never
    /// compared across two independent Meshes.
    /// </summary>
    private static bool SameIndexedNativeTopology(Mesh original, Mesh current)
    {
        for (var vertex = 0; vertex < original.Vertices.Count; vertex++)
        {
            if (original.TopologyVertices.TopologyVertexIndex(vertex) !=
                current.TopologyVertices.TopologyVertexIndex(vertex))
            {
                return false;
            }
        }

        for (var edge = 0; edge < original.TopologyEdges.Count; edge++)
        {
            var pair = original.TopologyEdges.GetTopologyVertices(edge);
            var currentEdge = current.TopologyEdges.GetEdgeIndex(pair.I, pair.J);
            if (currentEdge < 0 ||
                original.TopologyEdges.IsEdgeUnwelded(edge) !=
                    current.TopologyEdges.IsEdgeUnwelded(currentEdge) ||
                !SameConnectedFaces(
                    original.TopologyEdges.GetConnectedFaces(edge),
                    current.TopologyEdges.GetConnectedFaces(currentEdge)))
            {
                return false;
            }
        }

        return true;
    }

    private static bool SameConnectedFaces(int[] left, int[] right)
    {
        if (left.Length != right.Length)
        {
            return false;
        }

        return left.Length switch
        {
            0 => true,
            1 => left[0] == right[0],
            2 => (left[0] == right[0] && left[1] == right[1]) ||
                 (left[0] == right[1] && left[1] == right[0]),
            _ => false
        };
    }

    /// <summary>
    /// Every source face must keep its winding direction under the already-derived source-to-current face
    /// correspondence. A reversed embedding preserves positions/adjacency but reverses the signed face
    /// normal the downstream displacement reads, so a non-finite/zero dot fails closed.
    /// </summary>
    private static bool CompleteEmbeddingPreservesOrientation(
        Mesh original, Mesh current, IReadOnlyList<int> currentFaceOfSource)
    {
        if (currentFaceOfSource.Count != original.Faces.Count)
        {
            return false;
        }

        for (var sourceFace = 0; sourceFace < original.Faces.Count; sourceFace++)
        {
            var currentFace = currentFaceOfSource[sourceFace];
            if (currentFace < 0 || currentFace >= current.Faces.Count)
            {
                return false;
            }

            var dot = OrientedFaceArea(original, sourceFace) * OrientedFaceArea(current, currentFace);
            if (!double.IsFinite(dot) || dot <= 0.0)
            {
                return false;
            }
        }

        return true;
    }

    private static Vector3d OrientedFaceArea(Mesh mesh, int faceIndex)
    {
        var face = mesh.Faces.GetFace(faceIndex);
        var a = mesh.Vertices.Point3dAt(face.A);
        var b = mesh.Vertices.Point3dAt(face.B);
        var c = mesh.Vertices.Point3dAt(face.C);
        var area = Vector3d.CrossProduct(b - a, c - a);
        if (face.IsQuad)
        {
            var d = mesh.Vertices.Point3dAt(face.D);
            area += Vector3d.CrossProduct(c - a, d - a);
        }

        return area;
    }

    /// <summary>
    /// The single per-effective-face consumer guard shared by the same-index fast positive and the unique
    /// N-to-N route. Every matching source/current face pair must carry the same consumer geometry: for
    /// every triangle and every same-diagonal quad the matched actual corners must hold finite,
    /// componentwise exactly equal stored binary64 positions; for a quad whose mapped effective diagonal
    /// changed, the already-accepted exact coplanar-convex fan proof of
    /// <see cref="ChangedDiagonalPreservesEffectiveFacets"/> is reused. The owning model tolerance is never
    /// used here: a position that only matches within tolerance can still rotate the IP-04 unit facet
    /// normal and change every future Height displacement, so it fails closed. The topology-vertex map
    /// (or the identity map when the same-index route already proved it) resolves each source face-local
    /// actual corner to its current face-local actual copy.
    /// </summary>
    private static bool CompleteEmbeddingPreservesEffectiveFacets(
        Mesh original,
        Mesh current,
        IReadOnlyList<int> currentFaceOfSource,
        Dictionary<int, int>? vertexMap)
    {
        for (var sourceFace = 0; sourceFace < original.Faces.Count; sourceFace++)
        {
            var currentFace = currentFaceOfSource[sourceFace];
            if (original.Faces.GetFace(sourceFace).IsQuad)
            {
                var sourceCycle = original.TopologyVertices.IndicesFromFace(sourceFace);
                var currentCycle = current.TopologyVertices.IndicesFromFace(currentFace);
                if (sourceCycle is null || sourceCycle.Length != 4 ||
                    currentCycle is null || currentCycle.Length != 4 ||
                    !TryMapTopologyVertex(vertexMap, sourceCycle[0], out var mappedFirst) ||
                    !TryMapTopologyVertex(vertexMap, sourceCycle[2], out var mappedThird))
                {
                    return false;
                }

                var sameDiagonal =
                    (mappedFirst == currentCycle[0] && mappedThird == currentCycle[2]) ||
                    (mappedFirst == currentCycle[2] && mappedThird == currentCycle[0]);
                if (!sameDiagonal)
                {
                    if (!ChangedDiagonalPreservesEffectiveFacets(
                            original, sourceFace, current, currentFace, vertexMap))
                    {
                        return false;
                    }

                    continue;
                }
            }

            if (!TryMatchFaceCornersExactly(
                    original, sourceFace, current, currentFace, vertexMap,
                    out _, out _))
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// Aligns one source face's stored actual corners (A/B/C, and D for a quad) to the current face's
    /// stored actual corners through the topology-vertex map, and requires every matched pair to hold
    /// finite, componentwise exactly equal stored binary64 positions. The topology IDs only prove native
    /// connectivity; the actual corner copies (which may be unwelded) carry the consumer positions.
    /// </summary>
    private static bool TryMatchFaceCornersExactly(
        Mesh original,
        int sourceFace,
        Mesh current,
        int currentFace,
        Dictionary<int, int>? vertexMap,
        out Point3d[] sourcePoints,
        out Point3d[] currentPoints)
    {
        var sourceCorners = original.Faces.GetFace(sourceFace);
        var currentCorners = current.Faces.GetFace(currentFace);
        sourcePoints = Array.Empty<Point3d>();
        currentPoints = Array.Empty<Point3d>();
        if (sourceCorners.IsQuad != currentCorners.IsQuad)
        {
            return false;
        }

        var arity = sourceCorners.IsQuad ? 4 : 3;
        var sourceActual = new[] { sourceCorners.A, sourceCorners.B, sourceCorners.C, sourceCorners.D };
        var currentActual = new[] { currentCorners.A, currentCorners.B, currentCorners.C, currentCorners.D };
        sourcePoints = new Point3d[arity];
        currentPoints = new Point3d[arity];
        var matched = new bool[arity];
        for (var step = 0; step < arity; step++)
        {
            var sourceTopology = original.TopologyVertices.TopologyVertexIndex(sourceActual[step]);
            if (!TryMapTopologyVertex(vertexMap, sourceTopology, out var mappedTopology))
            {
                return false;
            }

            var currentStep = -1;
            for (var candidate = 0; candidate < arity; candidate++)
            {
                if (!matched[candidate] &&
                    current.TopologyVertices.TopologyVertexIndex(currentActual[candidate]) == mappedTopology)
                {
                    currentStep = candidate;
                    break;
                }
            }

            if (currentStep < 0)
            {
                return false;
            }

            matched[currentStep] = true;
            sourcePoints[step] = original.Vertices.Point3dAt(sourceActual[step]);
            currentPoints[step] = current.Vertices.Point3dAt(currentActual[currentStep]);
            if (!StoredExactlyEqual(sourcePoints[step], currentPoints[step]))
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// The identity topology map the same-index fast positive already proved is expressed as a null map, so
    /// the fast path never allocates a second full-size dictionary.
    /// </summary>
    private static bool TryMapTopologyVertex(
        Dictionary<int, int>? vertexMap, int sourceTopology, out int mappedTopology)
    {
        if (vertexMap is null)
        {
            mappedTopology = sourceTopology;
            return true;
        }

        return vertexMap.TryGetValue(sourceTopology, out mappedTopology);
    }

    /// <summary>
    /// The bounded proof for a quad whose mapped effective diagonal changed: the four actual corner points
    /// of the source face and of its matched current face must carry identical stored binary64 coordinates
    /// and must form one strictly coplanar convex quad whose stored source fan and stored current fan are
    /// both nondegenerate and share one oriented plane. Any mismatch, warp, reversal, degeneracy or numeric
    /// ambiguity fails closed; the owning model tolerance never substitutes for this proof.
    /// </summary>
    private static bool ChangedDiagonalPreservesEffectiveFacets(
        Mesh original,
        int sourceFace,
        Mesh current,
        int currentFace,
        Dictionary<int, int>? vertexMap)
    {
        if (!original.Faces.GetFace(sourceFace).IsQuad || !current.Faces.GetFace(currentFace).IsQuad)
        {
            return false;
        }

        // The embedding already proved the topology-vertex identity; carry it to the actual (possibly
        // unwelded) corner copies and require the stored coordinates to match exactly, so a near-tolerance
        // position match can never certify a changed diagonal. TryMatchFaceCornersExactly returns the
        // current points aligned to the SOURCE stored order for that per-corner anchor, so that array must
        // never be reused as the current consumer fan.
        if (!TryMatchFaceCornersExactly(
                original, sourceFace, current, currentFace, vertexMap,
                out var sourcePoints, out _))
        {
            return false;
        }

        if (!StrictlyCoplanar(sourcePoints[0], sourcePoints[1], sourcePoints[2], sourcePoints[3]))
        {
            return false;
        }

        // Source stored order and current stored order are the two consumer diagonals. Both must split the
        // shared planar quad into two nondegenerate same-oriented triangles (equivalent, under the exact
        // coplanarity above, to strict convexity), and both faces must agree on the oriented plane. The
        // current fan is read from the CURRENT face's own stored A/B/C/D cycle, so a changed diagonal whose
        // current fan is reversed or degenerate fails independently of the source fan.
        var currentStored = current.Faces.GetFace(currentFace);
        return TryStoredFanNormal(sourcePoints[0], sourcePoints[1], sourcePoints[2], sourcePoints[3], out var sourceNormal) &&
            TryStoredFanNormal(
                current.Vertices.Point3dAt(currentStored.A),
                current.Vertices.Point3dAt(currentStored.B),
                current.Vertices.Point3dAt(currentStored.C),
                current.Vertices.Point3dAt(currentStored.D),
                out var currentNormal) &&
            Vector3d.Multiply(sourceNormal, currentNormal) > 0.0;
    }

    private static bool StoredExactlyEqual(Point3d left, Point3d right)
    {
        return double.IsFinite(left.X) && double.IsFinite(left.Y) && double.IsFinite(left.Z) &&
            double.IsFinite(right.X) && double.IsFinite(right.Y) && double.IsFinite(right.Z) &&
            left.X == right.X && left.Y == right.Y && left.Z == right.Z;
    }

    private static bool TryStoredFanNormal(Point3d a, Point3d b, Point3d c, Point3d d, out Vector3d normal)
    {
        normal = Vector3d.Zero;
        var first = Vector3d.CrossProduct(b - a, c - a);
        var second = Vector3d.CrossProduct(c - a, d - a);
        if (!HasNonZeroComponent(first) || !HasNonZeroComponent(second))
        {
            return false;
        }

        if (!(Vector3d.Multiply(first, second) > 0.0))
        {
            return false;
        }

        normal = first;
        return true;
    }

    private static bool HasNonZeroComponent(Vector3d value) =>
        value.X != 0.0 || value.Y != 0.0 || value.Z != 0.0;

    /// <summary>
    /// Strict coplanarity of four stored binary64 corners, evaluated exactly: each coordinate is scaled by
    /// one common power of two into an integer and the scalar triple product is computed in exact integer
    /// arithmetic, so no fitted-plane residual or rounding cancellation can be mistaken for a planar quad.
    /// Non-finite input fails closed.
    /// </summary>
    private static bool StrictlyCoplanar(Point3d p0, Point3d p1, Point3d p2, Point3d p3)
    {
        var values = new[]
        {
            p0.X, p0.Y, p0.Z, p1.X, p1.Y, p1.Z, p2.X, p2.Y, p2.Z, p3.X, p3.Y, p3.Z
        };
        var components = new (BigInteger Significand, int Exponent)[12];
        var minimumExponent = int.MaxValue;
        for (var index = 0; index < values.Length; index++)
        {
            if (!double.IsFinite(values[index]))
            {
                return false;
            }

            var component = DecomposeBinary64(values[index]);
            components[index] = component;
            if (component.Significand != BigInteger.Zero && component.Exponent < minimumExponent)
            {
                minimumExponent = component.Exponent;
            }
        }

        if (minimumExponent == int.MaxValue)
        {
            return true;
        }

        var scaled = new BigInteger[12];
        for (var index = 0; index < values.Length; index++)
        {
            var (significand, exponent) = components[index];
            if (significand == BigInteger.Zero)
            {
                scaled[index] = BigInteger.Zero;
                continue;
            }

            var shifted = significand << (exponent - minimumExponent);
            scaled[index] = values[index] < 0.0 ? -shifted : shifted;
        }

        var first = new[] { scaled[3] - scaled[0], scaled[4] - scaled[1], scaled[5] - scaled[2] };
        var second = new[] { scaled[6] - scaled[0], scaled[7] - scaled[1], scaled[8] - scaled[2] };
        var third = new[] { scaled[9] - scaled[0], scaled[10] - scaled[1], scaled[11] - scaled[2] };
        var determinant =
            first[0] * (second[1] * third[2] - second[2] * third[1]) -
            first[1] * (second[0] * third[2] - second[2] * third[0]) +
            first[2] * (second[0] * third[1] - second[1] * third[0]);
        return determinant.IsZero;
    }

    private static (BigInteger Significand, int Exponent) DecomposeBinary64(double value)
    {
        var bits = BitConverter.DoubleToInt64Bits(Math.Abs(value));
        var rawExponent = (int)((bits >> 52) & 0x7FF);
        var fraction = bits & 0xFFFFFFFFFFFFFL;
        return rawExponent == 0
            ? (fraction, -1074)
            : (fraction | 0x10000000000000L, rawExponent - 1075);
    }

    /// <summary>
    /// Bounded complete face-set embedding for the accepted R5c/R5d route: for each Selection face its
    /// native topology-vertex cycle, only same-arity non-degenerate Target faces, and only cyclic /
    /// reversed-cyclic position pairings within the owning tolerance; backtrack one consistent injective
    /// Selection-topology-vertex -&gt; Target-topology-vertex map with one Target face per Selection face;
    /// at a full assignment every internal Selection shared edge must resolve to a unique mapped Target
    /// edge with the same <c>IsEdgeUnwelded</c> value. Counts distinct complete embeddings, stops at the
    /// second, and keeps only the first assignment's exact source face set. No <c>ClosestPoint</c>, nearest
    /// ordering, projection, spatial index or graph abstraction; the temporary map and search state die
    /// with this call.
    /// </summary>
    private static (int Count, List<int> FaceIndices, Dictionary<int, int>? VertexMap)
        CountCompleteFaceSetEmbeddings(Mesh selection, Mesh target, double tolerance)
    {
        var faceCount = selection.Faces.Count;
        if (faceCount == 0)
        {
            return (0, new List<int>(), null);
        }

        var selectionCycles = new int[faceCount][];
        for (var face = 0; face < faceCount; face++)
        {
            var cycle = selection.TopologyVertices.IndicesFromFace(face);
            if (cycle is null || cycle.Length < 3 || IsDegenerateFace(selection, face, cycle, tolerance))
            {
                // A degenerate Selection face fails closed: no complete embedding exists.
                return (0, new List<int>(), null);
            }

            selectionCycles[face] = cycle;
        }

        // One solve-local candidate-discovery index over the exact current Target topology-face boxes.
        // It only narrows candidates; the unchanged checks and full pairing search still decide.
        using var targetFaceBoxes = BuildTargetFaceBoundingBoxIndex(target, tolerance);
        var candidatesPerFace = new List<MeshFaceCandidate>[faceCount];
        for (var face = 0; face < faceCount; face++)
        {
            candidatesPerFace[face] = FaceCandidates(
                selection, face, selectionCycles[face], target, targetFaceBoxes, tolerance);
        }

        var internalEdges = InternalSelectionEdges(selection);

        // Search the most-constrained Selection face first. Ordering is a search heuristic only: it never
        // changes the distinct-embedding count.
        var order = new int[faceCount];
        for (var index = 0; index < faceCount; index++)
        {
            order[index] = index;
        }

        Array.Sort(order, (left, right) => candidatesPerFace[left].Count.CompareTo(candidatesPerFace[right].Count));

        var assignment = new int[faceCount];
        Array.Fill(assignment, -1);
        var usedTargetFaces = new bool[target.Faces.Count];
        var vertexMap = new Dictionary<int, int>();
        var usedTargetVertices = new HashSet<int>();
        var count = 0;
        int[]? firstAssignment = null;
        Dictionary<int, int>? firstVertexMap = null;

        void Search(int depth)
        {
            if (count >= 2)
            {
                return;
            }

            if (depth == faceCount)
            {
                if (MappedInternalEdgesAgree(selection, target, internalEdges, assignment, vertexMap))
                {
                    count++;
                    firstAssignment ??= (int[])assignment.Clone();
                    firstVertexMap ??= new Dictionary<int, int>(vertexMap);
                }

                return;
            }

            var face = order[depth];
            foreach (var candidate in candidatesPerFace[face])
            {
                if (count >= 2)
                {
                    return;
                }

                if (usedTargetFaces[candidate.TargetFace])
                {
                    continue;
                }

                var additions = new List<(int Selection, int Target)>(candidate.VertexMap.Count);
                var staged = new HashSet<int>();
                var consistent = true;
                foreach (var pair in candidate.VertexMap)
                {
                    if (vertexMap.TryGetValue(pair.Key, out var mapped))
                    {
                        if (mapped != pair.Value)
                        {
                            consistent = false;
                            break;
                        }
                    }
                    else if (usedTargetVertices.Contains(pair.Value) || !staged.Add(pair.Value))
                    {
                        consistent = false;
                        break;
                    }
                    else
                    {
                        additions.Add((pair.Key, pair.Value));
                    }
                }

                if (!consistent)
                {
                    continue;
                }

                foreach (var (selectionVertex, targetVertex) in additions)
                {
                    vertexMap[selectionVertex] = targetVertex;
                    usedTargetVertices.Add(targetVertex);
                }

                assignment[face] = candidate.TargetFace;
                usedTargetFaces[candidate.TargetFace] = true;

                Search(depth + 1);

                usedTargetFaces[candidate.TargetFace] = false;
                assignment[face] = -1;
                foreach (var (selectionVertex, targetVertex) in additions)
                {
                    vertexMap.Remove(selectionVertex);
                    usedTargetVertices.Remove(targetVertex);
                }
            }
        }

        Search(0);

        var faceIndices = new List<int>(faceCount);
        if (firstAssignment is not null)
        {
            for (var face = 0; face < faceCount; face++)
            {
                faceIndices.Add(firstAssignment[face]);
            }
        }

        return (count, faceIndices, firstVertexMap);
    }

    /// <summary>
    /// Solve-local candidate-discovery index: one enclosing native <see cref="BoundingBox"/> per
    /// nondegenerate current Target face, built from the exact actual face-corner points selected by
    /// the face's topology cycle. Unlike a summed centroid, box min/max are insensitive to cyclic
    /// starting index and summation-order cancellation. The index can yield false positives but cannot hide a valid face
    /// candidate; a failed native insert is a native failure, never a zero-embedding verdict. The caller
    /// disposes it; no persistent cache and no global index.
    /// </summary>
    private static RTree BuildTargetFaceBoundingBoxIndex(Mesh target, double tolerance)
    {
        var tree = new RTree();
        for (var targetFace = 0; targetFace < target.Faces.Count; targetFace++)
        {
            var cycle = target.TopologyVertices.IndicesFromFace(targetFace);
            if (cycle is null || cycle.Length < 3 || IsDegenerateFace(target, targetFace, cycle, tolerance) ||
                !TryGetActualFacePoints(target, targetFace, cycle, out var targetPoints))
            {
                continue;
            }

            var box = BoundingBox.Empty;
            for (var index = 0; index < cycle.Length; index++)
            {
                box.Union(targetPoints[index]);
            }

            if (!box.IsValid || !tree.Insert(box, targetFace))
            {
                tree.Dispose();
                throw new InvalidOperationException(
                    "Native candidate index construction failed for a current Target face.");
            }
        }

        return tree;
    }

    private static List<MeshFaceCandidate> FaceCandidates(
        Mesh selection,
        int selectionFace,
        int[] selectionCycle,
        Mesh target,
        RTree targetFaceBoxes,
        double tolerance)
    {
        var candidates = new List<MeshFaceCandidate>();
        var arity = selectionCycle.Length;
        if (!TryGetActualFacePoints(selection, selectionFace, selectionCycle, out var selectionPoints))
        {
            return candidates;
        }

        // Soundness: every valid complete face pairing maps the first Selection topology vertex to some
        // Target topology vertex within the owning tolerance. That Target vertex lies in its enclosing
        // face box and in the coordinate-wise [P +/- tolerance] query box, so the two boxes intersect.
        var first = selectionPoints[0];
        var queryBox = new BoundingBox(
            new Point3d(first.X - tolerance, first.Y - tolerance, first.Z - tolerance),
            new Point3d(first.X + tolerance, first.Y + tolerance, first.Z + tolerance));
        if (!queryBox.IsValid)
        {
            throw new InvalidOperationException("Invalid native candidate query box.");
        }

        var targetFaces = new SortedSet<int>();
        if (!targetFaceBoxes.Search(queryBox, (_, args) => targetFaces.Add(args.Id)))
        {
            throw new InvalidOperationException("Native candidate index search failed.");
        }

        foreach (var targetFace in targetFaces)
        {
            var targetCycle = target.TopologyVertices.IndicesFromFace(targetFace);
            if (targetCycle is null || targetCycle.Length != arity ||
                IsDegenerateFace(target, targetFace, targetCycle, tolerance) ||
                !TryGetActualFacePoints(target, targetFace, targetCycle, out var targetPoints))
            {
                continue;
            }

            AddCyclicPairings(
                selectionCycle, selectionPoints, targetCycle, targetPoints, targetFace, tolerance, candidates);
        }

        return candidates;
    }

    private static void AddCyclicPairings(
        int[] selectionCycle,
        Point3d[] selectionPoints,
        int[] targetCycle,
        Point3d[] targetPoints,
        int targetFace,
        double tolerance,
        List<MeshFaceCandidate> candidates)
    {
        var arity = selectionCycle.Length;
        for (var direction = 1; direction >= -1; direction -= 2)
        {
            for (var rotation = 0; rotation < arity; rotation++)
            {
                var vertexMap = new Dictionary<int, int>(arity);
                var matches = true;
                for (var step = 0; step < arity; step++)
                {
                    var targetIndex = (((rotation + direction * step) % arity) + arity) % arity;
                    if (selectionPoints[step].DistanceTo(targetPoints[targetIndex]) > tolerance)
                    {
                        matches = false;
                        break;
                    }

                    vertexMap[selectionCycle[step]] = targetCycle[targetIndex];
                }

                if (matches)
                {
                    candidates.Add(new MeshFaceCandidate(targetFace, vertexMap));
                }
            }
        }
    }

    private static bool IsDegenerateFace(Mesh mesh, int faceIndex, int[] cycle, double tolerance)
    {
        var seen = new HashSet<int>(cycle.Length);
        foreach (var vertex in cycle)
        {
            if (!seen.Add(vertex))
            {
                return true;
            }
        }

        if (!TryGetActualFacePoints(mesh, faceIndex, cycle, out var points))
        {
            return true;
        }

        var anchor = points[0];
        var normal = Vector3d.Zero;
        for (var index = 1; index < points.Length - 1; index++)
        {
            normal += Vector3d.CrossProduct(
                points[index] - anchor,
                points[index + 1] - anchor);
        }

        return normal.Length * 0.5 <= tolerance * tolerance;
    }

    private static bool TryGetActualFacePoints(
        Mesh mesh, int faceIndex, int[] topologyCycle, out Point3d[] points)
    {
        points = Array.Empty<Point3d>();
        if (faceIndex < 0 || faceIndex >= mesh.Faces.Count)
        {
            return false;
        }

        var face = mesh.Faces.GetFace(faceIndex);
        var actualIndices = face.IsQuad
            ? new[] { face.A, face.B, face.C, face.D }
            : new[] { face.A, face.B, face.C };
        if (actualIndices.Length != topologyCycle.Length)
        {
            return false;
        }

        points = new Point3d[actualIndices.Length];
        for (var index = 0; index < actualIndices.Length; index++)
        {
            if (mesh.TopologyVertices.TopologyVertexIndex(actualIndices[index]) != topologyCycle[index])
            {
                points = Array.Empty<Point3d>();
                return false;
            }

            points[index] = mesh.Vertices.Point3dAt(actualIndices[index]);
        }

        return true;
    }

    private static List<(int Edge, int FaceA, int FaceB)> InternalSelectionEdges(Mesh selection)
    {
        var internalEdges = new List<(int Edge, int FaceA, int FaceB)>();
        var edges = selection.TopologyEdges;
        for (var edge = 0; edge < edges.Count; edge++)
        {
            var connected = edges.GetConnectedFaces(edge);
            if (connected is { Length: 2 })
            {
                internalEdges.Add((edge, connected[0], connected[1]));
            }
        }

        return internalEdges;
    }

    private static bool MappedInternalEdgesAgree(
        Mesh selection,
        Mesh target,
        IReadOnlyList<(int Edge, int FaceA, int FaceB)> internalEdges,
        int[] assignment,
        Dictionary<int, int> vertexMap)
    {
        foreach (var (edge, faceA, faceB) in internalEdges)
        {
            if (assignment[faceA] < 0 || assignment[faceB] < 0)
            {
                continue;
            }

            var mappedEdge = ResolveMappedEdge(selection, target, edge, assignment[faceA], vertexMap);
            if (mappedEdge < 0 ||
                selection.TopologyEdges.IsEdgeUnwelded(edge) != target.TopologyEdges.IsEdgeUnwelded(mappedEdge))
            {
                return false;
            }
        }

        return true;
    }

    private static int ResolveMappedEdge(
        Mesh selection, Mesh target, int selectionEdge, int targetFace, Dictionary<int, int> vertexMap)
    {
        var pair = selection.TopologyEdges.GetTopologyVertices(selectionEdge);
        if (!vertexMap.TryGetValue(pair.I, out var first) || !vertexMap.TryGetValue(pair.J, out var second))
        {
            return -1;
        }

        foreach (var targetEdge in target.TopologyEdges.GetEdgesForFace(targetFace))
        {
            var targetPair = target.TopologyEdges.GetTopologyVertices(targetEdge);
            if ((targetPair.I == first && targetPair.J == second) ||
                (targetPair.I == second && targetPair.J == first))
            {
                return targetEdge;
            }
        }

        return -1;
    }

    private readonly struct MeshFaceCandidate
    {
        internal MeshFaceCandidate(int targetFace, Dictionary<int, int> vertexMap)
        {
            TargetFace = targetFace;
            VertexMap = vertexMap;
        }

        internal int TargetFace { get; }

        internal Dictionary<int, int> VertexMap { get; }
    }

    // ------------------------------------------------------------------ shared

    private static Brep AcquireAnalysisBrep(GeometryBase targetShell, out bool owned)
    {
        switch (targetShell)
        {
            case Brep brep:
                owned = false;
                return brep;
            case Surface surface:
                owned = true;
                return surface.ToBrep();
            default:
                throw new ArgumentException("Expected a Brep or Surface Target shell.", nameof(targetShell));
        }
    }

    private static Mesh RequireMesh(GeometryBase targetShell) => targetShell as Mesh
        ?? throw new ArgumentException("Expected a Mesh Target shell.", nameof(targetShell));
}

// ------------------------------------------------------------------ IP07-W3 component-aware interface extraction

/// <summary>
/// IP07-W3 solve-local classification of one current connected Target face component against fresh IP-06
/// hard membership. A design label only: it is rebuilt on every solve and never becomes a second Region
/// authority. <see cref="RegionMembership.Crossed"/> is not a legal W3 input, so only the three states below
/// exist.
/// </summary>
internal enum LocalComponentClassification
{
    /// <summary>No selected face in this connected component: base geometry, weight 0.</summary>
    OutsideOnly,

    /// <summary>Selected and unselected faces coexist: a legal selected/unselected interface is required.</summary>
    PartialInterfaceBearing,

    /// <summary>Every face is selected: legally no interface for this component.</summary>
    ComponentComplete
}

/// <summary>
/// One directed selected-left interface topology edge inside one connected Target face component. The
/// direction follows the selected incident face winding; the outside incident face traverses the same native
/// edge in the opposite direction. Solve-local only: no persistent identity, no face-corner index and no
/// stable topology-edge id survives the solve.
/// </summary>
internal readonly struct LocalInterfaceEdge
{
    internal LocalInterfaceEdge(
        int faceComponentIndex,
        int topologyEdgeIndex,
        int selectedFaceIndex,
        int outsideFaceIndex,
        int fromTopologyVertexIndex,
        int toTopologyVertexIndex)
    {
        FaceComponentIndex = faceComponentIndex;
        TopologyEdgeIndex = topologyEdgeIndex;
        SelectedFaceIndex = selectedFaceIndex;
        OutsideFaceIndex = outsideFaceIndex;
        FromTopologyVertexIndex = fromTopologyVertexIndex;
        ToTopologyVertexIndex = toTopologyVertexIndex;
    }

    internal int FaceComponentIndex { get; }

    internal int TopologyEdgeIndex { get; }

    internal int SelectedFaceIndex { get; }

    internal int OutsideFaceIndex { get; }

    internal int FromTopologyVertexIndex { get; }

    internal int ToTopologyVertexIndex { get; }
}

/// <summary>
/// One solve-local manifold 1D interface chain of directed <see cref="LocalInterfaceEdge"/> values. A closed
/// cycle has no terminals; an open chain has exactly two degree-1 terminal topology vertices, both on a
/// preserved source naked/open boundary of the current conformed Mesh.
/// </summary>
internal readonly struct LocalInterfaceChain
{
    internal LocalInterfaceChain(
        int faceComponentIndex,
        bool isClosed,
        LocalInterfaceEdge[] edges,
        int[] openTerminalTopologyVertexIndices)
    {
        FaceComponentIndex = faceComponentIndex;
        IsClosed = isClosed;
        Edges = edges;
        OpenTerminalTopologyVertexIndices = openTerminalTopologyVertexIndices;
    }

    internal int FaceComponentIndex { get; }

    internal bool IsClosed { get; }

    internal LocalInterfaceEdge[] Edges { get; }

    internal int[] OpenTerminalTopologyVertexIndices { get; }
}

/// <summary>One connected Target face component and its current W3 classification.</summary>
internal readonly struct LocalFaceComponent
{
    internal LocalFaceComponent(
        int componentIndex,
        LocalComponentClassification classification,
        int[] faceIndices,
        int selectedFaceCount)
    {
        ComponentIndex = componentIndex;
        Classification = classification;
        FaceIndices = faceIndices;
        SelectedFaceCount = selectedFaceCount;
    }

    internal int ComponentIndex { get; }

    internal LocalComponentClassification Classification { get; }

    internal int[] FaceIndices { get; }

    internal int SelectedFaceCount { get; }
}

/// <summary>
/// The IP07-W3 result: the fresh IP-06 hard membership consumed unchanged, the current connected component
/// classification and the current directed interface chains. It is rebuilt on every solve and dies with it.
/// </summary>
internal readonly struct LocalInterfaceExtraction
{
    internal LocalInterfaceExtraction(
        ResolvedRegion freshRegion,
        LocalFaceComponent[] components,
        LocalInterfaceChain[] chains,
        int interfaceEdgeCount)
    {
        FreshRegion = freshRegion;
        Components = components;
        Chains = chains;
        InterfaceEdgeCount = interfaceEdgeCount;
    }

    internal ResolvedRegion FreshRegion { get; }

    internal LocalFaceComponent[] Components { get; }

    internal LocalInterfaceChain[] Chains { get; }

    internal int InterfaceEdgeCount { get; }
}

/// <summary>
/// IP07-W3 component-aware interface extraction over one W2-conformed current Mesh and one FRESH IP-06
/// <see cref="ResolvedRegion"/> produced by <see cref="RegionResolver"/> on that same Mesh. W3 never derives
/// membership, never re-runs the Region matcher and never writes back into the Region: IP-06 stays the sole
/// membership authority and the fresh facts are marked stale by any later rim mutation. Only a shared native
/// topology edge with exactly two incident faces inside the SAME connected component and opposite
/// Inside/Outside roles is an interface; a naked (one-face) source edge, Inside/Inside and Outside/Outside
/// edges are all ignored. A non-manifold (&gt;2 face) edge, an illegal partial interface (branch, inconsistent
/// winding, a vertex pinch or an open terminal that is not on a preserved source naked boundary) and a
/// partial component that produces no interface fail closed.
/// </summary>
internal static class LocalRegionInterface
{
    internal static bool TryExtract(
        Mesh mesh,
        ResolvedRegion freshRegion,
        out LocalInterfaceExtraction extraction,
        out string failure)
    {
        extraction = default;
        failure = string.Empty;

        if (mesh is null || mesh.Faces.Count == 0)
        {
            failure = "W3-mesh-invalid";
            return false;
        }

        var membership = freshRegion.FaceMembership;
        var faceCount = mesh.Faces.Count;
        if (membership.Count != faceCount)
        {
            failure = "W3-membership-count-mismatch";
            return false;
        }

        for (var face = 0; face < faceCount; face++)
        {
            if (membership[face] != RegionMembership.Inside && membership[face] != RegionMembership.Outside)
            {
                failure = "W3-membership-not-hard:" + face;
                return false;
            }
        }

        var edges = mesh.TopologyEdges;
        var parent = new int[faceCount];
        for (var face = 0; face < faceCount; face++)
        {
            parent[face] = face;
        }

        for (var edge = 0; edge < edges.Count; edge++)
        {
            var connected = edges.GetConnectedFaces(edge);
            if (connected is null)
            {
                continue;
            }

            if (connected.Length > 2)
            {
                // Non-manifold adjacency is a whole-candidate failure, not a component connection.
                failure = "W3-non-manifold-edge:" + edge;
                return false;
            }

            if (connected.Length == 2)
            {
                Union(parent, connected[0], connected[1]);
            }
        }

        if (!mesh.IsValid)
        {
            failure = "W3-mesh-invalid";
            return false;
        }

        var componentIndexByFace = new int[faceCount];
        var componentFaces = new List<List<int>>();
        var componentIndexByRoot = new Dictionary<int, int>();
        for (var face = 0; face < faceCount; face++)
        {
            var root = Find(parent, face);
            if (!componentIndexByRoot.TryGetValue(root, out var componentIndex))
            {
                componentIndex = componentFaces.Count;
                componentIndexByRoot[root] = componentIndex;
                componentFaces.Add(new List<int>());
            }

            componentIndexByFace[face] = componentIndex;
            componentFaces[componentIndex].Add(face);
        }

        var components = new LocalFaceComponent[componentFaces.Count];
        for (var component = 0; component < componentFaces.Count; component++)
        {
            var faces = componentFaces[component];
            var selected = 0;
            for (var index = 0; index < faces.Count; index++)
            {
                if (membership[faces[index]] == RegionMembership.Inside)
                {
                    selected++;
                }
            }

            var classification = selected == 0
                ? LocalComponentClassification.OutsideOnly
                : selected == faces.Count
                    ? LocalComponentClassification.ComponentComplete
                    : LocalComponentClassification.PartialInterfaceBearing;
            components[component] = new LocalFaceComponent(component, classification, faces.ToArray(), selected);
        }

        // On the W2-conformed topology a one-face native edge is the preserved original source boundary.
        var nakedTopologyVertex = new bool[mesh.TopologyVertices.Count];
        for (var edge = 0; edge < edges.Count; edge++)
        {
            var connected = edges.GetConnectedFaces(edge);
            if (connected is { Length: 1 })
            {
                var ends = edges.GetTopologyVertices(edge);
                nakedTopologyVertex[ends.I] = true;
                nakedTopologyVertex[ends.J] = true;
            }
        }

        var interfaceEdges = new List<LocalInterfaceEdge>();
        for (var edge = 0; edge < edges.Count; edge++)
        {
            var connected = edges.GetConnectedFaces(edge);
            if (connected is not { Length: 2 })
            {
                continue;
            }

            var faceA = connected[0];
            var faceB = connected[1];
            var roleA = membership[faceA];
            var roleB = membership[faceB];
            if (roleA == roleB)
            {
                // Inside/Inside and Outside/Outside are internal or external, never an interface.
                continue;
            }

            var selectedFace = roleA == RegionMembership.Inside ? faceA : faceB;
            var outsideFace = roleA == RegionMembership.Inside ? faceB : faceA;
            var selectedSlot = roleA == RegionMembership.Inside ? 0 : 1;

            edges.GetConnectedFaces(edge, out var orientationMatchesEdgeDirection);
            if (orientationMatchesEdgeDirection is null ||
                orientationMatchesEdgeDirection.Length != 2 ||
                orientationMatchesEdgeDirection[0] == orientationMatchesEdgeDirection[1])
            {
                // A shared edge whose two incident faces traverse it the same way is not a legal interface.
                failure = "W3-interface-winding:" + edge;
                return false;
            }

            var ends = edges.GetTopologyVertices(edge);
            var from = orientationMatchesEdgeDirection[selectedSlot] ? ends.I : ends.J;
            var to = orientationMatchesEdgeDirection[selectedSlot] ? ends.J : ends.I;
            interfaceEdges.Add(new LocalInterfaceEdge(
                componentIndexByFace[selectedFace], edge, selectedFace, outsideFace, from, to));
        }

        var adjacency = new Dictionary<int, List<int>>();
        for (var segment = 0; segment < interfaceEdges.Count; segment++)
        {
            AddAdjacency(adjacency, interfaceEdges[segment].FromTopologyVertexIndex, segment);
            AddAdjacency(adjacency, interfaceEdges[segment].ToTopologyVertexIndex, segment);
        }

        foreach (var pair in adjacency)
        {
            if (pair.Value.Count > 2)
            {
                failure = "W3-interface-branch:" + pair.Key;
                return false;
            }

            if (!IsLegalInterfaceVertex(mesh, pair.Key, membership, out failure))
            {
                return false;
            }
        }

        var used = new bool[interfaceEdges.Count];
        var chains = new List<LocalInterfaceChain>();

        // Open chains terminate on the preserved source naked boundary.
        foreach (var pair in adjacency)
        {
            if (pair.Value.Count != 1 || used[pair.Value[0]])
            {
                continue;
            }

            var start = pair.Key;
            var current = start;
            var chainEdges = new List<LocalInterfaceEdge>();
            var terminal = -1;
            while (true)
            {
                var next = NextUnused(adjacency[current], used);
                if (next < 0)
                {
                    failure = "W3-interface-open-walk";
                    return false;
                }

                used[next] = true;
                var edge = interfaceEdges[next];
                chainEdges.Add(edge);
                current = edge.FromTopologyVertexIndex == current
                    ? edge.ToTopologyVertexIndex
                    : edge.FromTopologyVertexIndex;
                if (adjacency[current].Count == 1)
                {
                    terminal = current;
                    break;
                }
            }

            if (terminal < 0 || !nakedTopologyVertex[start] || !nakedTopologyVertex[terminal])
            {
                failure = "W3-interface-open-endpoint-not-source-naked";
                return false;
            }

            chains.Add(new LocalInterfaceChain(
                chainEdges[0].FaceComponentIndex, false, chainEdges.ToArray(), new[] { start, terminal }));
        }

        // Remaining segments form closed cycles.
        for (var segment = 0; segment < interfaceEdges.Count; segment++)
        {
            if (used[segment])
            {
                continue;
            }

            var start = interfaceEdges[segment].FromTopologyVertexIndex;
            var current = start;
            var chainEdges = new List<LocalInterfaceEdge>();
            while (true)
            {
                var next = NextUnused(adjacency[current], used);
                if (next < 0)
                {
                    break;
                }

                used[next] = true;
                var edge = interfaceEdges[next];
                chainEdges.Add(edge);
                current = edge.FromTopologyVertexIndex == current
                    ? edge.ToTopologyVertexIndex
                    : edge.FromTopologyVertexIndex;
                if (current == start)
                {
                    break;
                }
            }

            if (chainEdges.Count == 0)
            {
                failure = "W3-interface-closed-walk";
                return false;
            }

            chains.Add(new LocalInterfaceChain(
                chainEdges[0].FaceComponentIndex, true, chainEdges.ToArray(), Array.Empty<int>()));
        }

        var chainCountByComponent = new int[components.Length];
        for (var chain = 0; chain < chains.Count; chain++)
        {
            chainCountByComponent[chains[chain].FaceComponentIndex]++;
        }

        for (var component = 0; component < components.Length; component++)
        {
            if (components[component].Classification == LocalComponentClassification.PartialInterfaceBearing &&
                chainCountByComponent[component] == 0)
            {
                failure = "W3-partial-without-interface:" + component;
                return false;
            }
        }

        extraction = new LocalInterfaceExtraction(freshRegion, components, chains.ToArray(), interfaceEdges.Count);
        return true;
    }

    /// <summary>
    /// One interface vertex is legal only when its incident selected faces form exactly one contiguous
    /// angular run. A branch/pinch that only touches at the vertex is rejected here even when the raw
    /// interface graph degree is 2 (for example a boundary fan colored Inside/Outside/Inside).
    /// </summary>
    private static bool IsLegalInterfaceVertex(
        Mesh mesh,
        int topologyVertex,
        IReadOnlyList<RegionMembership> membership,
        out string failure)
    {
        failure = string.Empty;
        var edges = mesh.TopologyEdges;
        var incidentFaces = mesh.TopologyVertices.ConnectedFaces(topologyVertex);
        if (incidentFaces is null || incidentFaces.Length == 0)
        {
            failure = "W3-interface-vertex-no-faces";
            return false;
        }

        var indexByFace = new Dictionary<int, int>();
        for (var index = 0; index < incidentFaces.Length; index++)
        {
            indexByFace[incidentFaces[index]] = index;
        }

        var neighbors = new List<int>[incidentFaces.Length];
        for (var index = 0; index < incidentFaces.Length; index++)
        {
            neighbors[index] = new List<int>();
        }

        var incidentEdges = mesh.TopologyVertices.ConnectedEdges(topologyVertex);
        if (incidentEdges is null)
        {
            failure = "W3-interface-vertex-no-edges";
            return false;
        }

        foreach (var edge in incidentEdges)
        {
            var connected = edges.GetConnectedFaces(edge);
            if (connected is not { Length: 2 })
            {
                continue;
            }

            if (!indexByFace.TryGetValue(connected[0], out var first) ||
                !indexByFace.TryGetValue(connected[1], out var second))
            {
                failure = "W3-interface-vertex-edge-face-not-incident";
                return false;
            }

            neighbors[first].Add(second);
            neighbors[second].Add(first);
        }

        var closedFan = true;
        var start = -1;
        for (var index = 0; index < incidentFaces.Length; index++)
        {
            if (neighbors[index].Count > 2)
            {
                failure = "W3-interface-vertex-fan-branch";
                return false;
            }

            if (neighbors[index].Count <= 1)
            {
                closedFan = false;
                if (start < 0)
                {
                    start = index;
                }
            }
        }

        if (start < 0)
        {
            start = 0;
        }

        var order = new List<int>(incidentFaces.Length);
        var visited = new bool[incidentFaces.Length];
        var previous = -1;
        var current = start;
        while (current >= 0 && !visited[current])
        {
            visited[current] = true;
            order.Add(current);
            var next = -1;
            foreach (var candidate in neighbors[current])
            {
                if (candidate != previous && !visited[candidate])
                {
                    next = candidate;
                    break;
                }
            }

            previous = current;
            current = next;
        }

        if (order.Count != incidentFaces.Length)
        {
            failure = "W3-interface-vertex-pinch";
            return false;
        }

        var runs = 0;
        for (var index = 0; index < order.Count; index++)
        {
            var selected = membership[incidentFaces[order[index]]] == RegionMembership.Inside;
            if (!selected)
            {
                continue;
            }

            var previousSelected = index == 0
                ? closedFan && membership[incidentFaces[order[order.Count - 1]]] == RegionMembership.Inside
                : membership[incidentFaces[order[index - 1]]] == RegionMembership.Inside;
            if (!previousSelected)
            {
                runs++;
            }
        }

        if (runs != 1)
        {
            failure = "W3-interface-vertex-pinch";
            return false;
        }

        return true;
    }

    private static void AddAdjacency(Dictionary<int, List<int>> adjacency, int vertex, int segment)
    {
        if (!adjacency.TryGetValue(vertex, out var segments))
        {
            segments = new List<int>();
            adjacency[vertex] = segments;
        }

        segments.Add(segment);
    }

    private static int NextUnused(List<int> segments, bool[] used)
    {
        for (var index = 0; index < segments.Count; index++)
        {
            if (!used[segments[index]])
            {
                return segments[index];
            }
        }

        return -1;
    }

    private static int Find(int[] parent, int face)
    {
        while (parent[face] != face)
        {
            parent[face] = parent[parent[face]];
            face = parent[face];
        }

        return face;
    }

    private static void Union(int[] parent, int first, int second)
    {
        var left = Find(parent, first);
        var right = Find(parent, second);
        if (left != right)
        {
            parent[right] = left;
        }
    }
}
