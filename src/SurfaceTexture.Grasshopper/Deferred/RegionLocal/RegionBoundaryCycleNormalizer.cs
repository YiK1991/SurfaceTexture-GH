using System;
using System.Collections.Generic;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// One ordered traversal step of the normalized Boundary cycle: an index into the current input segment
/// list plus the direction the walk takes through that segment. It is solve-local input indexing, never a
/// persistent segment identity.
/// </summary>
internal readonly struct RegionBoundaryCycleStep
{
    internal RegionBoundaryCycleStep(int segmentIndex, bool reversed)
    {
        if (segmentIndex < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(segmentIndex), segmentIndex, "Value cannot be negative.");
        }

        SegmentIndex = segmentIndex;
        Reversed = reversed;
    }

    /// <summary>Current-input index of this traversal segment.</summary>
    internal int SegmentIndex { get; }

    /// <summary>True when the walk runs the segment from its end to its start.</summary>
    internal bool Reversed { get; }
}

/// <summary>
/// IP06-W4-C1 one-result: exactly one simple closed connected non-branching source-space Boundary cycle,
/// expressed only as ordered current-input segment indices plus one traversal direction bit each, or
/// Invalid. The result carries no side selection, no Seed, no joined/rebuilt authoritative Curve and no
/// persistent identity; a shuffled/reversed input describes the same semantic cycle through different
/// current-input indices.
/// </summary>
internal readonly struct RegionBoundaryCycle
{
    private readonly RegionBoundaryCycleStep[]? _steps;

    private RegionBoundaryCycle(RegionBoundaryCycleStep[] steps)
    {
        _steps = steps;
    }

    /// <summary>The explicit fail-closed result: no single simple closed cycle was established.</summary>
    internal static RegionBoundaryCycle Invalid => default;

    /// <summary>True only when this result is the one normalized simple closed cycle.</summary>
    internal bool IsValid => _steps is not null;

    /// <summary>Ordered traversal steps; empty for Invalid.</summary>
    internal IReadOnlyList<RegionBoundaryCycleStep> Steps => _steps ?? Array.Empty<RegionBoundaryCycleStep>();

    internal static RegionBoundaryCycle Closed(RegionBoundaryCycleStep[] steps) => new(steps);
}

/// <summary>
/// IP06-W4-C1 one finite normalization pass over the already accepted W3 Boundary bindings. It turns 1..n
/// current-input Boundary segments plus one accepted GeometryOnly W3 current-source relation per segment
/// into exactly one simple closed connected non-branching source-space cycle (ordered current-input
/// segment indices plus one direction bit each), or Invalid. It never reruns W3 ownership: endpoint
/// source facts are read from the accepted relation with native topology access only, and the simple-loop
/// check uses the native <c>Intersection.CurveSelf</c>/<c>CurveCurve</c> facts. There is no iterative
/// solver, convergence loop, cache, registry, generic graph or arrangement framework, and no side
/// selection/Seed (that is a later W4 slice).
/// </summary>
internal static class RegionBoundaryCycleNormalizer
{
    /// <summary>
    /// Runs the single finite normalization for one Boundary operation.
    /// </summary>
    /// <param name="segments">1..n original Boundary curve segments in current-input order.</param>
    /// <param name="resolutions">One accepted W3 Boundary resolution per segment, in the same order.</param>
    /// <param name="absoluteTolerance">The owning <c>ModelAbsoluteTolerance</c>.</param>
    internal static RegionBoundaryCycle Normalize(
        IReadOnlyList<Curve>? segments,
        IReadOnlyList<RegionBoundaryResolution>? resolutions,
        double absoluteTolerance)
    {
        ArgumentNullException.ThrowIfNull(segments);
        ArgumentNullException.ThrowIfNull(resolutions);
        RegionNativeGrounding.ValidateTolerance(absoluteTolerance);

        if (segments.Count == 0 || segments.Count != resolutions.Count)
        {
            throw new ArgumentException(
                "Exactly one Boundary segment and its accepted W3 resolution are required per supplied segment.",
                nameof(resolutions));
        }

        var count = segments.Count;

        // Entry validation: every resolution must already be one accepted GeometryOnly Boundary binding.
        // Any other outcome (StrongTarget/StrongInvalid/Invalid/Ambiguous/OutOfScope) or a
        // missing/non-Boundary relation fails this C1 slice instead of dropping the segment.
        var relations = new RegionAcceptedRelation[count];
        for (var index = 0; index < count; index++)
        {
            if (!TryReadAcceptedBoundaryBinding(resolutions[index], out relations[index]))
            {
                return RegionBoundaryCycle.Invalid;
            }
        }

        // OPERATION-LEVEL SOURCE INVARIANT: the caller obtains the current Geometry Item once per
        // operation, so every accepted relation must anchor to the same current Target instance.
        // Independently duplicated Targets are a caller/orchestration defect: fail closed with the normal
        // Invalid result rather than inventing source equivalence.
        var source = relations[0].Source;
        for (var index = 1; index < count; index++)
        {
            if (!ReferenceEquals(source, relations[index].Source))
            {
                return RegionBoundaryCycle.Invalid;
            }
        }

        // Closure must be a native segment fact, not endpoint proximity: one legal Boundary segment must
        // itself be closed, and an individually closed segment inside a multi-segment collection is
        // already a second cycle.
        for (var index = 0; index < count; index++)
        {
            var candidate = segments[index];
            if (candidate is null || (count == 1 ? !candidate.IsClosed : candidate.IsClosed))
            {
                return RegionBoundaryCycle.Invalid;
            }
        }

        var endpoints = new Endpoint[count * 2];
        for (var index = 0; index < count; index++)
        {
            var segment = segments[index];
            if (!TryBuildEndpoint(
                    relations[index], segment, 0, segment.PointAtStart, absoluteTolerance, out endpoints[index * 2]) ||
                !TryBuildEndpoint(
                    relations[index], segment, 1, segment.PointAtEnd, absoluteTolerance, out endpoints[index * 2 + 1]))
            {
                return RegionBoundaryCycle.Invalid;
            }
        }

        if (!TryPairEndpoints(endpoints, absoluteTolerance, out var partner))
        {
            return RegionBoundaryCycle.Invalid;
        }

        if (!TryWalkCycle(partner, count, out var steps))
        {
            return RegionBoundaryCycle.Invalid;
        }

        if (!IsSimpleLoop(segments, relations, endpoints, partner, count, absoluteTolerance))
        {
            return RegionBoundaryCycle.Invalid;
        }

        return RegionBoundaryCycle.Closed(steps);
    }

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

    // ------------------------------------------------------------------ endpoint derivation

    private static bool TryBuildEndpoint(
        RegionAcceptedRelation relation,
        Curve segment,
        int slot,
        Point3d point,
        double tolerance,
        out Endpoint endpoint)
    {
        endpoint = default;
        var parameter = slot == 0 ? segment.Domain.Min : segment.Domain.Max;
        if (!TryLocationsForParameter(relation, parameter, point, tolerance, out var locations))
        {
            return false;
        }

        endpoint = new Endpoint(point, locations);
        return true;
    }

    private static bool TryLocationsForParameter(
        RegionAcceptedRelation relation,
        double parameter,
        Point3d point,
        double tolerance,
        out IReadOnlyList<SourceLocation> locations)
    {
        locations = Array.Empty<SourceLocation>();
        switch (relation.Kind)
        {
            case RegionAcceptedRelationKind.BrepEdge:
                if (relation.Source is not Brep edgeBrep)
                {
                    return false;
                }

                locations = new[] { LocateBrepEdgeEndpoint(edgeBrep, relation.SourceIndex, point, tolerance) };
                return true;

            case RegionAcceptedRelationKind.BrepFace:
                switch (relation.Source)
                {
                    case Brep faceBrep:
                        if (!TryLocateBrepFaceEndpoint(
                                faceBrep, relation.SourceIndex, point, tolerance, out var faceLocation))
                        {
                            return false;
                        }

                        locations = new[] { faceLocation };
                        return true;
                    case Surface:
                        locations = new[] { new SourceLocation(SourceLocationKind.Surface, -1, point) };
                        return true;
                    default:
                        return false;
                }

            case RegionAcceptedRelationKind.BrepFaceChain:
                return relation.Source is Brep chainBrep
                    && TryBrepFaceContextLocations(
                        chainBrep, relation.SpanAnchors, parameter, point, tolerance, out locations);

            case RegionAcceptedRelationKind.MeshTopologyEdge:
                if (relation.Source is not Mesh edgeMesh)
                {
                    return false;
                }

                locations = new[] { LocateMeshTopologyEdgeEndpoint(edgeMesh, relation.SourceIndex, point, tolerance) };
                return true;

            case RegionAcceptedRelationKind.MeshWhole:
                return relation.Source is Mesh wholeMesh
                    && TryMeshFaceContextLocations(
                        wholeMesh, relation.SpanAnchors, parameter, point, tolerance, out locations);

            default:
                return false;
        }
    }

    /// <summary>
    /// A Brep edge endpoint keeps the exact native vertex only when the supplied point uniquely matches one
    /// of that already-accepted edge's two vertices; otherwise it stays on the accepted edge context with
    /// the point. A different edge is never chosen by nearest search.
    /// </summary>
    private static SourceLocation LocateBrepEdgeEndpoint(
        Brep brep, int edgeIndex, Point3d point, double tolerance)
    {
        var edge = brep.Edges[edgeIndex];
        var matchesStart = point.DistanceTo(edge.PointAtStart) <= tolerance;
        var matchesEnd = point.DistanceTo(edge.PointAtEnd) <= tolerance;
        if (matchesStart ^ matchesEnd)
        {
            var vertexIndex = matchesStart ? edge.StartVertex.VertexIndex : edge.EndVertex.VertexIndex;
            return new SourceLocation(SourceLocationKind.BrepVertex, vertexIndex, point);
        }

        return new SourceLocation(SourceLocationKind.BrepEdge, edgeIndex, point);
    }

    /// <summary>
    /// A Mesh topology-edge endpoint keeps the exact native topology vertex only on a unique match against
    /// that already-accepted edge's two topology vertices; otherwise it stays on the accepted edge context.
    /// </summary>
    private static SourceLocation LocateMeshTopologyEdgeEndpoint(
        Mesh mesh, int edgeIndex, Point3d point, double tolerance)
    {
        var pair = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
        var matchesI = point.DistanceTo(TopologyVertexPoint(mesh, pair.I)) <= tolerance;
        var matchesJ = point.DistanceTo(TopologyVertexPoint(mesh, pair.J)) <= tolerance;
        if (matchesI ^ matchesJ)
        {
            return new SourceLocation(
                SourceLocationKind.MeshTopologyVertex, matchesI ? pair.I : pair.J, point);
        }

        return new SourceLocation(SourceLocationKind.MeshTopologyEdge, edgeIndex, point);
    }

    /// <summary>
    /// Localizes one point against the single already-accepted Brep face. Only that face's native boundary
    /// edges (and the vertices they carry) can strengthen the context; the face is never re-matched and a
    /// multiple distinct candidate set stays ambiguous.
    /// </summary>
    private static bool TryLocateBrepFaceEndpoint(
        Brep brep, int faceIndex, Point3d point, double tolerance, out SourceLocation location)
    {
        location = default;
        var adjacent = brep.Faces[faceIndex].AdjacentEdges();
        brep.FindCoincidentBrepComponents(point, tolerance, out _, out var coincidentEdges, out var coincidentVertices);

        var allowedEdges = new List<int>();
        if (coincidentEdges is not null)
        {
            foreach (var edge in coincidentEdges)
            {
                if (Array.IndexOf(adjacent, edge) >= 0 && !allowedEdges.Contains(edge))
                {
                    allowedEdges.Add(edge);
                }
            }
        }

        var allowedVertices = new List<int>();
        if (coincidentVertices is not null)
        {
            foreach (var vertex in coincidentVertices)
            {
                if (allowedVertices.Contains(vertex))
                {
                    continue;
                }

                foreach (var edge in brep.Vertices[vertex].EdgeIndices())
                {
                    if (Array.IndexOf(adjacent, edge) >= 0)
                    {
                        allowedVertices.Add(vertex);
                        break;
                    }
                }
            }
        }

        if (allowedVertices.Count == 1)
        {
            location = new SourceLocation(SourceLocationKind.BrepVertex, allowedVertices[0], point);
            return true;
        }

        if (allowedVertices.Count == 0 && allowedEdges.Count == 1)
        {
            location = new SourceLocation(SourceLocationKind.BrepEdge, allowedEdges[0], point);
            return true;
        }

        if (allowedVertices.Count == 0 && allowedEdges.Count == 0)
        {
            location = new SourceLocation(SourceLocationKind.BrepFace, faceIndex, point);
            return true;
        }

        return false;
    }

    /// <summary>
    /// Localizes one point against one already-accepted Mesh face using only that face's native topology.
    /// Unique topology vertex beats unique topology edge, which beats the accepted face-interior context;
    /// multiple distinct candidates stay ambiguous.
    /// </summary>
    private static bool TryLocateMeshFaceEndpoint(
        Mesh mesh, int faceIndex, Point3d point, double tolerance, out SourceLocation location)
    {
        location = default;
        var faceEdges = mesh.TopologyEdges.GetEdgesForFace(faceIndex);
        var candidateVertices = new List<int>();
        foreach (var edgeIndex in faceEdges)
        {
            var pair = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
            AddUnique(candidateVertices, pair.I);
            AddUnique(candidateVertices, pair.J);
        }

        var matchingVertices = new List<int>();
        foreach (var vertexIndex in candidateVertices)
        {
            if (point.DistanceTo(TopologyVertexPoint(mesh, vertexIndex)) <= tolerance)
            {
                matchingVertices.Add(vertexIndex);
            }
        }

        var matchingEdges = new List<int>();
        foreach (var edgeIndex in faceEdges)
        {
            var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
            if (point.DistanceTo(line.ClosestPoint(point, true)) <= tolerance)
            {
                AddUnique(matchingEdges, edgeIndex);
            }
        }

        if (matchingVertices.Count == 1)
        {
            location = new SourceLocation(SourceLocationKind.MeshTopologyVertex, matchingVertices[0], point);
            return true;
        }

        if (matchingVertices.Count == 0 && matchingEdges.Count == 1)
        {
            location = new SourceLocation(SourceLocationKind.MeshTopologyEdge, matchingEdges[0], point);
            return true;
        }

        if (matchingVertices.Count == 0 && matchingEdges.Count == 0)
        {
            location = new SourceLocation(SourceLocationKind.MeshFace, faceIndex, point);
            return true;
        }

        return false;
    }

    private static bool TryBrepFaceContextLocations(
        Brep brep,
        IReadOnlyList<RegionSourceSpanAnchor> anchors,
        double parameter,
        Point3d point,
        double tolerance,
        out IReadOnlyList<SourceLocation> locations)
    {
        var result = new List<SourceLocation>();
        foreach (var anchor in anchors)
        {
            if (parameter < anchor.Start || parameter > anchor.End)
            {
                continue;
            }

            if (!TryLocateBrepFaceEndpoint(brep, anchor.SourceIndex, point, tolerance, out var location))
            {
                locations = Array.Empty<SourceLocation>();
                return false;
            }

            result.Add(location);
        }

        locations = result;
        return result.Count > 0;
    }

    private static bool TryMeshFaceContextLocations(
        Mesh mesh,
        IReadOnlyList<RegionSourceSpanAnchor> anchors,
        double parameter,
        Point3d point,
        double tolerance,
        out IReadOnlyList<SourceLocation> locations)
    {
        var result = new List<SourceLocation>();
        foreach (var anchor in anchors)
        {
            if (parameter < anchor.Start || parameter > anchor.End)
            {
                continue;
            }

            if (!TryLocateMeshFaceEndpoint(mesh, anchor.SourceIndex, point, tolerance, out var location))
            {
                locations = Array.Empty<SourceLocation>();
                return false;
            }

            result.Add(location);
        }

        locations = result;
        return result.Count > 0;
    }

    private static Point3d TopologyVertexPoint(Mesh mesh, int topologyVertexIndex)
    {
        var point = mesh.TopologyVertices[topologyVertexIndex];
        return new Point3d(point.X, point.Y, point.Z);
    }

    // ------------------------------------------------------------------ endpoint pairing

    private static bool TryPairEndpoints(Endpoint[] endpoints, double tolerance, out int[] partner)
    {
        var count = endpoints.Length;
        partner = new int[count];
        for (var index = 0; index < count; index++)
        {
            var match = -1;
            var matches = 0;
            for (var other = 0; other < count; other++)
            {
                if (other == index || !EndpointsCompatible(endpoints[index], endpoints[other], tolerance))
                {
                    continue;
                }

                match = other;
                matches++;
            }

            // Zero partners is an open chain; more than one is an ambiguous/non-transitive cluster. Neither
            // is ever resolved by a nearest pick.
            if (matches != 1)
            {
                return false;
            }

            partner[index] = match;
        }

        for (var index = 0; index < count; index++)
        {
            if (partner[partner[index]] != index)
            {
                return false;
            }
        }

        return true;
    }

    private static bool EndpointsCompatible(Endpoint left, Endpoint right, double tolerance)
    {
        foreach (var leftLocation in left.Locations)
        {
            foreach (var rightLocation in right.Locations)
            {
                if (SourceLocationsCompatible(leftLocation, rightLocation, tolerance))
                {
                    return true;
                }
            }
        }

        return false;
    }

    /// <summary>
    /// Fixed source-location compatibility precedence: same exact topology vertex, then same topology
    /// edge plus coincident point, then same accepted face/source-part context plus coincident point, then
    /// genuine same Surface plus coincident point. Nothing else merges.
    /// </summary>
    private static bool SourceLocationsCompatible(SourceLocation left, SourceLocation right, double tolerance)
    {
        if (left.Kind != right.Kind)
        {
            return false;
        }

        switch (left.Kind)
        {
            case SourceLocationKind.BrepVertex:
            case SourceLocationKind.MeshTopologyVertex:
                return left.Index == right.Index;
            case SourceLocationKind.BrepEdge:
            case SourceLocationKind.BrepFace:
            case SourceLocationKind.MeshTopologyEdge:
            case SourceLocationKind.MeshFace:
            case SourceLocationKind.Surface:
                return left.Index == right.Index && left.Point.DistanceTo(right.Point) <= tolerance;
            default:
                return false;
        }
    }

    // ------------------------------------------------------------------ traversal

    private static bool TryWalkCycle(int[] partner, int count, out RegionBoundaryCycleStep[] steps)
    {
        steps = Array.Empty<RegionBoundaryCycleStep>();
        var visited = new bool[count];
        var walk = new List<RegionBoundaryCycleStep>(count);
        var currentSegment = 0;
        var entrySlot = 0;
        for (var index = 0; index < count; index++)
        {
            // Revisiting a segment before covering all of them is a second cycle or a redundant span.
            if (visited[currentSegment])
            {
                return false;
            }

            visited[currentSegment] = true;
            var exitSlot = 1 - entrySlot;
            walk.Add(new RegionBoundaryCycleStep(currentSegment, entrySlot == 1));
            var next = partner[currentSegment * 2 + exitSlot];
            currentSegment = next / 2;
            entrySlot = next % 2;
        }

        // A valid cycle must return to its starting endpoint after exactly count segments.
        if (currentSegment != 0 || entrySlot != 0)
        {
            return false;
        }

        steps = walk.ToArray();
        return true;
    }

    // ------------------------------------------------------------------ simple-loop check

    private static bool IsSimpleLoop(
        IReadOnlyList<Curve> segments,
        RegionAcceptedRelation[] relations,
        Endpoint[] endpoints,
        int[] partner,
        int count,
        double tolerance)
    {
        for (var index = 0; index < count; index++)
        {
            var segment = segments[index];
            using var selfEvents = Intersection.CurveSelf(segment, tolerance);
            foreach (var intersection in selfEvents)
            {
                if (!IsAllowedSelfEvent(segment, relations[index], intersection, tolerance))
                {
                    return false;
                }
            }
        }

        for (var first = 0; first < count; first++)
        {
            for (var second = first + 1; second < count; second++)
            {
                GetSharedNode(partner, endpoints, first, second, out var sharedNode, out var adjacent);

                using var pairEvents = Intersection.CurveCurve(
                    segments[first], segments[second], tolerance, tolerance);
                foreach (var intersection in pairEvents)
                {
                    if (!IsAllowedPairEvent(
                            segments[first],
                            relations[first],
                            segments[second],
                            relations[second],
                            intersection,
                            sharedNode,
                            adjacent,
                            tolerance))
                    {
                        return false;
                    }
                }
            }
        }

        return true;
    }

    private static bool IsAllowedSelfEvent(
        Curve curve, RegionAcceptedRelation relation, IntersectionEvent intersection, double tolerance)
    {
        // Ordinary logical closure of a closed segment is not a semantic crossing.
        if (IsClosureSeam(curve, intersection, tolerance))
        {
            return true;
        }

        return ClassifyEventRelation(relation, curve, relation, curve, intersection, tolerance)
            == EventSourceRelation.NotEquivalent;
    }

    private static bool IsAllowedPairEvent(
        Curve firstCurve,
        RegionAcceptedRelation firstRelation,
        Curve secondCurve,
        RegionAcceptedRelation secondRelation,
        IntersectionEvent intersection,
        Point3d sharedNode,
        bool adjacent,
        double tolerance)
    {
        var relation = ClassifyEventRelation(
            firstRelation, firstCurve, secondRelation, secondCurve, intersection, tolerance);

        if (relation != EventSourceRelation.Equivalent)
        {
            // An intrinsically ambiguous localization fails closed; a world-space event on distinct source
            // layers is not a semantic crossing.
            return relation == EventSourceRelation.NotEquivalent;
        }

        // A source-equivalent overlap is a retraced semantic span, and a source-equivalent point is allowed
        // only as the already-accepted shared cycle node.
        if (intersection.IsOverlap || !adjacent)
        {
            return false;
        }

        return intersection.PointA.DistanceTo(sharedNode) <= tolerance
            && intersection.PointB.DistanceTo(sharedNode) <= tolerance;
    }

    private static EventSourceRelation ClassifyEventRelation(
        RegionAcceptedRelation firstRelation,
        Curve firstCurve,
        RegionAcceptedRelation secondRelation,
        Curve secondCurve,
        IntersectionEvent intersection,
        double tolerance)
    {
        // Overlap events are decided from the full native OverlapA/OverlapB interval membership, never from
        // the single overlap start: a span-boundary touch at one end cannot decide the affected span.
        if (intersection.IsOverlap)
        {
            if (!TryOverlapLocations(firstRelation, firstCurve, intersection.OverlapA, tolerance, out var firstOverlapLocations) ||
                !TryOverlapLocations(secondRelation, secondCurve, intersection.OverlapB, tolerance, out var secondOverlapLocations))
            {
                return EventSourceRelation.Ambiguous;
            }

            return LocationsEquivalent(firstOverlapLocations, secondOverlapLocations, tolerance)
                ? EventSourceRelation.Equivalent
                : EventSourceRelation.NotEquivalent;
        }

        if (!TryLocationsForParameter(
                firstRelation, intersection.ParameterA, intersection.PointA, tolerance, out var firstLocations) ||
            !TryLocationsForParameter(
                secondRelation, intersection.ParameterB, intersection.PointB, tolerance, out var secondLocations))
        {
            return EventSourceRelation.Ambiguous;
        }

        return LocationsEquivalent(firstLocations, secondLocations, tolerance)
            ? EventSourceRelation.Equivalent
            : EventSourceRelation.NotEquivalent;
    }

    /// <summary>
    /// Collects the source contexts across the whole native overlap interval. For the accepted R3a/R5e
    /// span partitions the interval is cut at every W3 SpanAnchor boundary it actually crosses, so a
    /// boundary touch at one end cannot substitute for the interval fact; a zero-length contact is never a
    /// semantic overlap span.
    /// </summary>
    private static bool TryOverlapLocations(
        RegionAcceptedRelation relation, Curve curve, Interval overlap, double tolerance,
        out IReadOnlyList<SourceLocation> locations)
    {
        locations = Array.Empty<SourceLocation>();
        var min = Math.Min(overlap.Min, overlap.Max);
        var max = Math.Max(overlap.Min, overlap.Max);
        if (!(max > min))
        {
            return false;
        }

        var samples = new List<double>();
        if (relation.Kind is RegionAcceptedRelationKind.BrepFaceChain or RegionAcceptedRelationKind.MeshWhole)
        {
            var cuts = new List<double> { min, max };
            foreach (var anchor in relation.SpanAnchors)
            {
                if (anchor.Start > min && anchor.Start < max)
                {
                    cuts.Add(anchor.Start);
                }

                if (anchor.End > min && anchor.End < max)
                {
                    cuts.Add(anchor.End);
                }
            }

            cuts.Sort();
            for (var index = 0; index < cuts.Count - 1; index++)
            {
                if (cuts[index + 1] > cuts[index])
                {
                    samples.Add((cuts[index] + cuts[index + 1]) * 0.5);
                }
            }
        }
        else
        {
            samples.Add((min + max) * 0.5);
        }

        var result = new List<SourceLocation>();
        foreach (var parameter in samples)
        {
            if (!TryLocationsForParameter(
                    relation, parameter, curve.PointAt(parameter), tolerance, out var sampleLocations))
            {
                locations = Array.Empty<SourceLocation>();
                return false;
            }

            result.AddRange(sampleLocations);
        }

        locations = result;
        return result.Count > 0;
    }

    private static bool LocationsEquivalent(
        IReadOnlyList<SourceLocation> left, IReadOnlyList<SourceLocation> right, double tolerance)
    {
        foreach (var first in left)
        {
            foreach (var second in right)
            {
                if (SourceLocationsCompatible(first, second, tolerance))
                {
                    return true;
                }
            }
        }

        return false;
    }

    private static void GetSharedNode(
        int[] partner,
        Endpoint[] endpoints,
        int first,
        int second,
        out Point3d sharedNode,
        out bool adjacent)
    {
        for (var slot = 0; slot < 2; slot++)
        {
            var endpointIndex = first * 2 + slot;
            var other = partner[endpointIndex];
            if (other / 2 != second)
            {
                continue;
            }

            sharedNode = endpoints[endpointIndex].Point;
            adjacent = true;
            return;
        }

        sharedNode = default;
        adjacent = false;
    }

    private static bool IsClosureSeam(Curve curve, IntersectionEvent intersection, double tolerance)
    {
        if (!curve.IsClosed || !intersection.IsPoint)
        {
            return false;
        }

        // The ordinary closure is a world-space fact under the owning ModelAbsoluteTolerance: both event
        // sides sit on the segment's own closure point. No project-owned parameter epsilon is introduced.
        return intersection.PointA.DistanceTo(curve.PointAtStart) <= tolerance
            && intersection.PointB.DistanceTo(curve.PointAtEnd) <= tolerance;
    }

    private static void AddUnique(List<int> values, int value)
    {
        if (!values.Contains(value))
        {
            values.Add(value);
        }
    }

    private enum EventSourceRelation
    {
        Equivalent,
        NotEquivalent,
        Ambiguous
    }

    private enum SourceLocationKind
    {
        BrepVertex,
        BrepEdge,
        BrepFace,
        MeshTopologyVertex,
        MeshTopologyEdge,
        MeshFace,
        Surface
    }

    private readonly struct SourceLocation
    {
        internal SourceLocation(SourceLocationKind kind, int index, Point3d point)
        {
            Kind = kind;
            Index = index;
            Point = point;
        }

        internal SourceLocationKind Kind { get; }

        internal int Index { get; }

        internal Point3d Point { get; }
    }

    private readonly struct Endpoint
    {
        internal Endpoint(Point3d point, IReadOnlyList<SourceLocation> locations)
        {
            Point = point;
            Locations = locations;
        }

        internal Point3d Point { get; }

        internal IReadOnlyList<SourceLocation> Locations { get; }
    }
}
