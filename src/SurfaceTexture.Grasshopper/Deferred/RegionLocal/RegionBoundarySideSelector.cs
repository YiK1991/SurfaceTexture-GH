using System;
using System.Collections.Generic;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// IP06-W4-B one-result side-selection outcome. <see cref="Invalid"/> and <see cref="UniqueSide"/> carry no
/// further state; the original Seed is retained only for <see cref="Seeded"/>.
/// </summary>
internal enum RegionBoundarySideOutcome
{
    Invalid,
    UniqueSide,
    Seeded
}

/// <summary>
/// IP06-W4-B tiny internal result: one accepted side selection or Invalid. A unique side stores nothing
/// extra; a seeded selection stores the exact original user Seed. No split-fragment id, centroid, face-index
/// hint, UV token or persistent side identity survives.
/// </summary>
internal readonly struct RegionBoundarySideSelection
{
    private RegionBoundarySideSelection(RegionBoundarySideOutcome outcome, Point3d? seed)
    {
        Outcome = outcome;
        Seed = seed;
    }

    internal RegionBoundarySideOutcome Outcome { get; }

    /// <summary>The exact original Seed for a <see cref="RegionBoundarySideOutcome.Seeded"/> result.</summary>
    internal Point3d? Seed { get; }

    internal static RegionBoundarySideSelection Invalid => new(RegionBoundarySideOutcome.Invalid, null);

    internal static RegionBoundarySideSelection UniqueSide => new(RegionBoundarySideOutcome.UniqueSide, null);

    internal static RegionBoundarySideSelection FromSeed(Point3d seed) =>
        new(RegionBoundarySideOutcome.Seeded, seed);
}

/// <summary>
/// IP06-W4-B finite Boundary side/Seed selection over the already accepted W3/C1 inputs. It consumes one
/// valid normalized <see cref="RegionBoundaryCycle"/> plus the same original segments and accepted W3
/// resolutions used by C1. Brep and Mesh each have one bounded native route; a raw <see cref="Surface"/> is
/// not a production route in this slice and stays Invalid. It rematches no ownership, mutates no source
/// geometry, keeps no split fragment and returns one of Invalid / UniqueSide / Seeded(original Seed). No
/// interface, factory, service, registry, generic graph or persistent side identity is introduced.
/// </summary>
internal static class RegionBoundarySideSelector
{
    /// <summary>
    /// Runs the single finite side/Seed selection for one Boundary operation.
    /// </summary>
    /// <param name="cycle">The valid normalized Boundary cycle from IP06-W4-C1.</param>
    /// <param name="segments">1..n original Boundary curve segments in current-input order.</param>
    /// <param name="resolutions">One accepted W3 Boundary resolution per segment, in the same order.</param>
    /// <param name="seed">Optional original user Seed.</param>
    /// <param name="absoluteTolerance">The owning <c>ModelAbsoluteTolerance</c>.</param>
    internal static RegionBoundarySideSelection Select(
        RegionBoundaryCycle cycle,
        IReadOnlyList<Curve>? segments,
        IReadOnlyList<RegionBoundaryResolution>? resolutions,
        Point3d? seed,
        double absoluteTolerance)
    {
        ArgumentNullException.ThrowIfNull(segments);
        ArgumentNullException.ThrowIfNull(resolutions);
        RegionNativeGrounding.ValidateTolerance(absoluteTolerance);

        if (!cycle.IsValid)
        {
            return RegionBoundarySideSelection.Invalid;
        }

        var count = segments.Count;
        if (count == 0 || count != resolutions.Count)
        {
            throw new ArgumentException(
                "One Boundary segment and its accepted W3 resolution are required per supplied segment.",
                nameof(resolutions));
        }

        if (cycle.Steps.Count != count)
        {
            return RegionBoundarySideSelection.Invalid;
        }

        // Entry validation: every resolution must already be one accepted GeometryOnly Boundary binding.
        var relations = new RegionAcceptedRelation[count];
        for (var index = 0; index < count; index++)
        {
            if (!TryReadAcceptedBoundaryBinding(resolutions[index], out relations[index]))
            {
                return RegionBoundarySideSelection.Invalid;
            }
        }

        // OPERATION-LEVEL SOURCE INVARIANT: one evaluated operation consumes one current Geometry Item, so
        // every accepted relation must anchor to the same source instance. A second reference-distinct source
        // is a caller/orchestration defect that fails closed as the normal Invalid result.
        var source = relations[0].Source;
        for (var index = 1; index < count; index++)
        {
            if (!ReferenceEquals(source, relations[index].Source))
            {
                return RegionBoundarySideSelection.Invalid;
            }
        }

        // Rebuild the ordered traversal from the normalized cycle. Direction is a walk fact only; every side
        // decision below is direction-invariant, so it is not stored.
        var steps = new TraversalStep[count];
        var used = new bool[count];
        for (var index = 0; index < count; index++)
        {
            var segmentIndex = cycle.Steps[index].SegmentIndex;
            if (segmentIndex < 0 || segmentIndex >= count || used[segmentIndex])
            {
                return RegionBoundarySideSelection.Invalid;
            }

            used[segmentIndex] = true;
            var segment = segments[segmentIndex];
            if (segment is null)
            {
                return RegionBoundarySideSelection.Invalid;
            }

            steps[index] = new TraversalStep(segment, relations[segmentIndex]);
        }

        return source switch
        {
            Brep brep => SelectBrep(brep, steps, seed, absoluteTolerance),
            Mesh mesh => SelectMesh(mesh, steps, seed, absoluteTolerance),
            // A raw Surface is not a production route in this slice; normal GH Surface values arrive as
            // one-face Breps. The #399 sampled Surface UV probe is deliberately not reproduced here.
            _ => RegionBoundarySideSelection.Invalid
        };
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

    // ------------------------------------------------------------------ Brep

    private static RegionBoundarySideSelection SelectBrep(
        Brep brep, TraversalStep[] steps, Point3d? seed, double tolerance)
    {
        // Existing-topology fast path FIRST: an already manifold source-edge loop must not be misclassified
        // merely because native Brep.Split has no new cut to create.
        if (TrySelectExistingTopologyBarrier(brep, steps, seed, tolerance, out var fastSelection))
        {
            return fastSelection;
        }

        return SelectBrepBySplit(brep, steps, seed, tolerance);
    }

    private static bool TrySelectExistingTopologyBarrier(
        Brep brep,
        TraversalStep[] steps,
        Point3d? seed,
        double tolerance,
        out RegionBoundarySideSelection selection)
    {
        selection = RegionBoundarySideSelection.Invalid;

        // Map the whole cycle onto complete current-source topology edges. An exact BrepEdge binding
        // contributes its SourceIndex directly; a BrepFace / BrepFaceChain binding contributes only the
        // edges of its own already-accepted face context that the segment completely covers. The whole Brep
        // is never scanned and no edge is rediscovered from coordinates outside the accepted context.
        var edgeGroups = new Dictionary<int, List<Curve>>();
        var edgeOrder = new List<int>();
        foreach (var step in steps)
        {
            switch (step.Relation.Kind)
            {
                case RegionAcceptedRelationKind.BrepEdge:
                {
                    var edgeIndex = step.Relation.SourceIndex;
                    if (edgeIndex < 0 || edgeIndex >= brep.Edges.Count ||
                        !SegmentCoveredByEdge(step.Segment, brep.Edges[edgeIndex].EdgeCurve, tolerance))
                    {
                        return false;
                    }

                    AddEdgeSegment(edgeGroups, edgeOrder, edgeIndex, step.Segment);
                    break;
                }
                case RegionAcceptedRelationKind.BrepFace:
                case RegionAcceptedRelationKind.BrepFaceChain:
                {
                    var candidates = FaceContextEdges(brep, step.Relation);
                    if (candidates is null)
                    {
                        return false;
                    }

                    var contributed = new List<int>();
                    foreach (var candidate in candidates)
                    {
                        if (EdgeCoveredByStep(step.Segment, brep.Edges[candidate].EdgeCurve, tolerance))
                        {
                            contributed.Add(candidate);
                        }
                    }

                    // A face-bound span must run entirely along complete source edges; otherwise it is not a
                    // topology barrier and falls through to the private split route.
                    if (contributed.Count == 0 ||
                        !StepCoveredByEdges(brep, step.Segment, contributed, tolerance))
                    {
                        return false;
                    }

                    foreach (var candidate in contributed)
                    {
                        AddEdgeSegment(edgeGroups, edgeOrder, candidate, step.Segment);
                    }

                    break;
                }
                default:
                    return false;
            }
        }

        if (edgeOrder.Count == 0)
        {
            return false;
        }

        // Every used source edge domain must be completely covered by the union of native overlaps from all
        // cycle segments mapped to it. A point contact is not coverage; uncovered length falls through.
        foreach (var edgeIndex in edgeOrder)
        {
            var edgeCurve = brep.Edges[edgeIndex].EdgeCurve;
            if (edgeCurve is null ||
                !EdgeDomainCovered(edgeCurve, edgeGroups[edgeIndex], tolerance))
            {
                return false;
            }
        }

        // The covered source edges must form one closed topology loop: every used source vertex has degree 2.
        var degree = new Dictionary<int, int>();
        foreach (var edgeIndex in edgeOrder)
        {
            var edge = brep.Edges[edgeIndex];
            Increment(degree, edge.StartVertex.VertexIndex);
            Increment(degree, edge.EndVertex.VertexIndex);
        }

        if (degree.Count == 0 || !AllDegreesAreTwo(degree))
        {
            return false;
        }

        var hasNaked = false;
        var hasInterior = false;
        foreach (var edgeIndex in edgeOrder)
        {
            switch (brep.Edges[edgeIndex].Valence)
            {
                case EdgeAdjacency.Naked:
                    hasNaked = true;
                    break;
                case EdgeAdjacency.Interior:
                    hasInterior = true;
                    break;
                default:
                    // EdgeAdjacency.None (wire) / NonManifold / anything unexpected is Invalid.
                    selection = RegionBoundarySideSelection.Invalid;
                    return true;
            }
        }

        if (hasNaked && hasInterior)
        {
            selection = RegionBoundarySideSelection.Invalid;
            return true;
        }

        if (hasNaked)
        {
            // One source bank: the one-sided naked boundary.
            selection = RegionBoundarySideSelection.UniqueSide;
            return true;
        }

        // All-interior topology barrier: remove the barrier from ORIGINAL source-face adjacency, then count the
        // bank components reached from the barrier-incident faces. Remote components are simply never reached.
        var barrierEdges = new HashSet<int>(edgeOrder);
        var incidentFaces = new List<int>();
        foreach (var edgeIndex in edgeOrder)
        {
            foreach (var face in brep.Edges[edgeIndex].AdjacentFaces())
            {
                AddUnique(incidentFaces, face);
            }
        }

        var faceRoot = BuildBrepFaceComponents(brep, barrierEdges);
        var bankRoots = DistinctRoots(faceRoot, incidentFaces);
        selection = bankRoots.Count == 2
            ? ResolveBrepBankSeed(brep, faceRoot, bankRoots, steps, seed, tolerance)
            : RegionBoundarySideSelection.Invalid;
        return true;
    }

    private static void AddEdgeSegment(
        Dictionary<int, List<Curve>> edgeGroups, List<int> edgeOrder, int edgeIndex, Curve segment)
    {
        if (!edgeGroups.TryGetValue(edgeIndex, out var group))
        {
            group = new List<Curve>();
            edgeGroups.Add(edgeIndex, group);
            edgeOrder.Add(edgeIndex);
        }

        group.Add(segment);
    }

    private static List<int>? FaceContextEdges(Brep brep, RegionAcceptedRelation relation)
    {
        var edges = new List<int>();
        if (relation.Kind == RegionAcceptedRelationKind.BrepFace)
        {
            if (relation.SourceIndex < 0 || relation.SourceIndex >= brep.Faces.Count)
            {
                return null;
            }

            foreach (var edge in brep.Faces[relation.SourceIndex].AdjacentEdges())
            {
                AddUnique(edges, edge);
            }

            return edges;
        }

        foreach (var anchor in relation.SpanAnchors)
        {
            if (anchor.SourceIndex < 0 || anchor.SourceIndex >= brep.Faces.Count)
            {
                return null;
            }

            foreach (var edge in brep.Faces[anchor.SourceIndex].AdjacentEdges())
            {
                AddUnique(edges, edge);
            }
        }

        return edges.Count > 0 ? edges : null;
    }

    private static bool SegmentCoveredByEdge(Curve segment, Curve? edgeCurve, double tolerance)
    {
        if (edgeCurve is null)
        {
            return false;
        }

        var segmentIntervals = new List<(double Start, double End)>();
        CollectOverlaps(segment, edgeCurve, tolerance, segmentIntervals, null);
        return RegionNativeGrounding.DomainFullyCovered(
            segment.Domain.Min, segment.Domain.Max, segmentIntervals);
    }

    private static bool EdgeCoveredByStep(Curve segment, Curve? edgeCurve, double tolerance)
    {
        if (edgeCurve is null)
        {
            return false;
        }

        var edgeIntervals = new List<(double Start, double End)>();
        CollectOverlaps(segment, edgeCurve, tolerance, null, edgeIntervals);
        return RegionNativeGrounding.DomainFullyCovered(
            edgeCurve.Domain.Min, edgeCurve.Domain.Max, edgeIntervals);
    }

    private static bool StepCoveredByEdges(
        Brep brep, Curve segment, IReadOnlyList<int> edges, double tolerance)
    {
        var segmentIntervals = new List<(double Start, double End)>();
        foreach (var edgeIndex in edges)
        {
            var edgeCurve = brep.Edges[edgeIndex].EdgeCurve;
            if (edgeCurve is null)
            {
                return false;
            }

            CollectOverlaps(segment, edgeCurve, tolerance, segmentIntervals, null);
        }

        return RegionNativeGrounding.DomainFullyCovered(
            segment.Domain.Min, segment.Domain.Max, segmentIntervals);
    }

    private static bool EdgeDomainCovered(
        Curve edgeCurve, IReadOnlyList<Curve> segments, double tolerance)
    {
        var edgeIntervals = new List<(double Start, double End)>();
        foreach (var segment in segments)
        {
            CollectOverlaps(segment, edgeCurve, tolerance, null, edgeIntervals);
        }

        return RegionNativeGrounding.DomainFullyCovered(
            edgeCurve.Domain.Min, edgeCurve.Domain.Max, edgeIntervals);
    }

    private static void CollectOverlaps(
        Curve first,
        Curve second,
        double tolerance,
        List<(double Start, double End)>? firstIntervals,
        List<(double Start, double End)>? secondIntervals)
    {
        using var events = Intersection.CurveCurve(first, second, tolerance, tolerance);
        if (events is null)
        {
            return;
        }

        foreach (var intersection in events)
        {
            if (!intersection.IsOverlap)
            {
                continue;
            }

            firstIntervals?.Add((intersection.OverlapA.T0, intersection.OverlapA.T1));
            secondIntervals?.Add((intersection.OverlapB.T0, intersection.OverlapB.T1));
        }
    }

    private static RegionBoundarySideSelection SelectBrepBySplit(
        Brep brep, TraversalStep[] steps, Point3d? seed, double tolerance)
    {
        // 1) Original source face anchors touched by the accepted relations.
        var anchors = new List<int>();
        foreach (var step in steps)
        {
            switch (step.Relation.Kind)
            {
                case RegionAcceptedRelationKind.BrepFace:
                    if (!TryAddBrepFace(brep, step.Relation.SourceIndex, anchors))
                    {
                        return RegionBoundarySideSelection.Invalid;
                    }

                    break;
                case RegionAcceptedRelationKind.BrepFaceChain:
                    foreach (var spanAnchor in step.Relation.SpanAnchors)
                    {
                        if (!TryAddBrepFace(brep, spanAnchor.SourceIndex, anchors))
                        {
                            return RegionBoundarySideSelection.Invalid;
                        }
                    }

                    break;
                case RegionAcceptedRelationKind.BrepEdge:
                    if (step.Relation.SourceIndex < 0 || step.Relation.SourceIndex >= brep.Edges.Count)
                    {
                        return RegionBoundarySideSelection.Invalid;
                    }

                    foreach (var face in brep.Edges[step.Relation.SourceIndex].AdjacentFaces())
                    {
                        AddUnique(anchors, face);
                    }

                    break;
                default:
                    return RegionBoundarySideSelection.Invalid;
            }
        }

        if (anchors.Count == 0)
        {
            return RegionBoundarySideSelection.Invalid;
        }

        // 2) The one connected original source-face component containing those anchors.
        var componentRoot = BuildBrepFaceComponents(brep, EmptyBrepEdges);
        var root = FaceRoot(componentRoot, anchors[0]);
        foreach (var anchor in anchors)
        {
            if (FaceRoot(componentRoot, anchor) != root)
            {
                return RegionBoundarySideSelection.Invalid;
            }
        }

        var componentFaces = new List<int>();
        for (var faceIndex = 0; faceIndex < brep.Faces.Count; faceIndex++)
        {
            if (FaceRoot(componentRoot, faceIndex) == root)
            {
                componentFaces.Add(faceIndex);
            }
        }

        // 6) Eligible ORIGINAL source edges: only edges incident to the connected component's faces. Remote
        // shells contribute nothing, even when they are coordinate-coincident.
        var eligibleEdges = new HashSet<int>();
        foreach (var faceIndex in componentFaces)
        {
            foreach (var edgeIndex in brep.Faces[faceIndex].AdjacentEdges())
            {
                eligibleEdges.Add(edgeIndex);
            }
        }

        // 3) One private analysis component; disposed locally.
        var analysis = brep.DuplicateSubBrep(componentFaces);
        if (analysis is null)
        {
            return RegionBoundarySideSelection.Invalid;
        }

        try
        {
            // 7) Contact audit against only the eligible component edges.
            var nakedIntervals = new List<(double Start, double End)>[steps.Length];
            for (var index = 0; index < steps.Length; index++)
            {
                nakedIntervals[index] = new List<(double Start, double End)>();
            }

            var hasNakedOverlap = false;
            var hasManifoldContact = false;
            foreach (var edgeIndex in eligibleEdges)
            {
                var valence = brep.Edges[edgeIndex].Valence;
                var edgeCurve = brep.Edges[edgeIndex].EdgeCurve;
                if (edgeCurve is null)
                {
                    continue;
                }

                for (var index = 0; index < steps.Length; index++)
                {
                    using var events = Intersection.CurveCurve(steps[index].Segment, edgeCurve, tolerance, tolerance);
                    if (events is null)
                    {
                        continue;
                    }

                    foreach (var intersection in events)
                    {
                        if (valence is EdgeAdjacency.None or EdgeAdjacency.NonManifold)
                        {
                            return RegionBoundarySideSelection.Invalid;
                        }

                        if (intersection.IsOverlap)
                        {
                            if (valence == EdgeAdjacency.Naked)
                            {
                                hasNakedOverlap = true;
                                nakedIntervals[index].Add(
                                    (intersection.OverlapA.T0, intersection.OverlapA.T1));
                            }
                            else
                            {
                                // A partial run along an interior/manifold edge is a mixed/partial barrier.
                                return RegionBoundarySideSelection.Invalid;
                            }
                        }
                        else if (intersection.IsPoint)
                        {
                            if (valence == EdgeAdjacency.Naked)
                            {
                                // Transversal crossing of a naked boundary edge is Invalid.
                                return RegionBoundarySideSelection.Invalid;
                            }

                            hasManifoldContact = true;
                        }
                    }
                }
            }

            // 4) Native Split with the original finite cutter set; no Join/Project/Pull/heal.
            var cutters = new Curve[steps.Length];
            for (var index = 0; index < steps.Length; index++)
            {
                cutters[index] = steps[index].Segment;
            }

            var pieces = analysis.Split(cutters, tolerance);
            try
            {
                var pieceCount = pieces?.Length ?? 0;

                // 8 + 9) 1 piece is valid only as the proven complete all-naked-boundary loop.
                if (hasNakedOverlap)
                {
                    if (hasManifoldContact || pieceCount != 1 || !AllSegmentsNakedCovered(steps, nakedIntervals))
                    {
                        return RegionBoundarySideSelection.Invalid;
                    }

                    return RegionBoundarySideSelection.UniqueSide;
                }

                // 10) 0 / >2 pieces are Invalid; 1 piece without naked coverage is non-separating.
                if (pieceCount != 2)
                {
                    return RegionBoundarySideSelection.Invalid;
                }

                // 11) Two private side pieces; Seed may select exactly one.
                return ResolveBrepSplitSeed(brep, pieces!, steps, seed, tolerance);
            }
            finally
            {
                if (pieces is not null)
                {
                    foreach (var piece in pieces)
                    {
                        piece?.Dispose();
                    }
                }
            }
        }
        finally
        {
            analysis.Dispose();
        }
    }

    private static RegionBoundarySideSelection ResolveBrepSplitSeed(
        Brep brep, Brep[] pieces, TraversalStep[] steps, Point3d? seed, double tolerance)
    {
        if (seed is not { } point ||
            !RegionNativeGrounding.TryClosestComponent(brep, point, tolerance, out _, out _) ||
            !IsOffBoundary(point, steps, tolerance))
        {
            return RegionBoundarySideSelection.Invalid;
        }

        var hits = 0;
        foreach (var piece in pieces)
        {
            if (piece is not null &&
                piece.ClosestPoint(point, out var closest, out _, out _, out _, tolerance, out _) &&
                point.DistanceTo(closest) <= tolerance)
            {
                hits++;
            }
        }

        return hits == 1 ? RegionBoundarySideSelection.FromSeed(point) : RegionBoundarySideSelection.Invalid;
    }

    private static RegionBoundarySideSelection ResolveBrepBankSeed(
        Brep brep,
        int[] faceRoot,
        IReadOnlyList<int> bankRoots,
        TraversalStep[] steps,
        Point3d? seed,
        double tolerance)
    {
        if (seed is not { } point || !IsOffBoundary(point, steps, tolerance))
        {
            return RegionBoundarySideSelection.Invalid;
        }

        // Resolve against the ORIGINAL source only; a point off the local component or on the boundary
        // between two banks never selects.
        if (!TryClosestBrepFaceRoot(brep, faceRoot, point, tolerance, out var root) ||
            !ContainsRoot(bankRoots, root))
        {
            return RegionBoundarySideSelection.Invalid;
        }

        return RegionBoundarySideSelection.FromSeed(point);
    }

    private static bool TryClosestBrepFaceRoot(
        Brep brep, int[] faceRoot, Point3d point, double tolerance, out int root)
    {
        root = -1;
        if (!RegionNativeGrounding.TryClosestComponent(brep, point, tolerance, out var component, out _))
        {
            return false;
        }

        switch (component.ComponentIndexType)
        {
            case ComponentIndexType.BrepFace:
                if (component.Index < 0 || component.Index >= faceRoot.Length)
                {
                    return false;
                }

                root = faceRoot[component.Index];
                return true;
            case ComponentIndexType.BrepEdge:
                if (component.Index < 0 || component.Index >= brep.Edges.Count)
                {
                    return false;
                }

                var resolved = false;
                foreach (var face in brep.Edges[component.Index].AdjacentFaces())
                {
                    if (face < 0 || face >= faceRoot.Length)
                    {
                        return false;
                    }

                    if (!resolved)
                    {
                        root = faceRoot[face];
                        resolved = true;
                    }
                    else if (root != faceRoot[face])
                    {
                        return false;
                    }
                }

                return resolved;
            default:
                return false;
        }
    }

    private static bool AllSegmentsNakedCovered(
        TraversalStep[] steps, List<(double Start, double End)>[] nakedIntervals)
    {
        for (var index = 0; index < steps.Length; index++)
        {
            var domain = steps[index].Segment.Domain;
            if (!RegionNativeGrounding.DomainFullyCovered(domain.Min, domain.Max, nakedIntervals[index]))
            {
                return false;
            }
        }

        return true;
    }

    // ------------------------------------------------------------------ Mesh

    private static RegionBoundarySideSelection SelectMesh(
        Mesh mesh, TraversalStep[] steps, Point3d? seed, double tolerance)
    {
        var barrier = new List<int>();
        var consumed = new HashSet<int>();
        foreach (var step in steps)
        {
            switch (step.Relation.Kind)
            {
                case RegionAcceptedRelationKind.MeshTopologyEdge:
                    if (!TryConsumeMeshEdge(mesh, step.Relation.SourceIndex, barrier, consumed))
                    {
                        return RegionBoundarySideSelection.Invalid;
                    }

                    break;
                case RegionAcceptedRelationKind.MeshWhole:
                    if (!TryConsumeMeshWholeStep(mesh, step, tolerance, barrier, consumed))
                    {
                        return RegionBoundarySideSelection.Invalid;
                    }

                    break;
                default:
                    return RegionBoundarySideSelection.Invalid;
            }
        }

        if (barrier.Count == 0)
        {
            return RegionBoundarySideSelection.Invalid;
        }

        // 3) Barrier topology vertex incidence must be degree 2.
        var degree = new Dictionary<int, int>();
        foreach (var edgeIndex in barrier)
        {
            var pair = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
            Increment(degree, pair.I);
            Increment(degree, pair.J);
        }

        if (!AllDegreesAreTwo(degree))
        {
            return RegionBoundarySideSelection.Invalid;
        }

        // 4) One-sided or two-sided barrier only; anything else is Invalid.
        var oneFaceEdges = 0;
        var twoFaceEdges = 0;
        foreach (var edgeIndex in barrier)
        {
            switch (mesh.TopologyEdges.GetConnectedFaces(edgeIndex)?.Length ?? 0)
            {
                case 1:
                    oneFaceEdges++;
                    break;
                case 2:
                    twoFaceEdges++;
                    break;
                default:
                    return RegionBoundarySideSelection.Invalid;
            }
        }

        // 7) A mixed one-face/two-face barrier is Invalid for this first-release route.
        if (oneFaceEdges > 0 && twoFaceEdges > 0)
        {
            return RegionBoundarySideSelection.Invalid;
        }

        var incidentFaces = new List<int>();
        foreach (var edgeIndex in barrier)
        {
            foreach (var face in mesh.TopologyEdges.GetConnectedFaces(edgeIndex))
            {
                AddUnique(incidentFaces, face);
            }
        }

        var faceRoot = BuildMeshFaceComponents(mesh, new HashSet<int>(barrier));
        var bankRoots = DistinctRoots(faceRoot, incidentFaces);

        // 5) All naked / one-sided: removing the barrier must leave exactly one incident component.
        if (oneFaceEdges > 0)
        {
            return bankRoots.Count == 1
                ? RegionBoundarySideSelection.UniqueSide
                : RegionBoundarySideSelection.Invalid;
        }

        // 6) All two-sided: exactly two bank components, Seed resolves exactly one.
        if (bankRoots.Count != 2 || seed is not { } point || !IsOffBoundary(point, steps, tolerance))
        {
            return RegionBoundarySideSelection.Invalid;
        }

        if (!RegionNativeGrounding.IsOnMesh(mesh, point, tolerance, out var faceIndex) ||
            faceIndex < 0 || faceIndex >= faceRoot.Length ||
            !ContainsRoot(bankRoots, faceRoot[faceIndex]))
        {
            return RegionBoundarySideSelection.Invalid;
        }

        return RegionBoundarySideSelection.FromSeed(point);
    }

    /// <summary>
    /// Consumes one exact accepted W3 topology edge. Reusing the same edge twice is an inconsistency.
    /// </summary>
    private static bool TryConsumeMeshEdge(Mesh mesh, int edgeIndex, List<int> barrier, HashSet<int> consumed)
    {
        if (edgeIndex < 0 || edgeIndex >= mesh.TopologyEdges.Count || !consumed.Add(edgeIndex))
        {
            return false;
        }

        barrier.Add(edgeIndex);
        return true;
    }

    /// <summary>
    /// Expands one accepted MeshWhole binding into its real polyline spans, then resolves exactly one finite
    /// topology edge inside the accepted SpanAnchor face context of each span. Candidate edges come only from
    /// that accepted face via <c>GetEdgesForFace</c>; the whole Mesh is never scanned.
    /// </summary>
    private static bool TryConsumeMeshWholeStep(
        Mesh mesh, TraversalStep step, double tolerance, List<int> barrier, HashSet<int> consumed)
    {
        var anchors = step.Relation.SpanAnchors;
        if (anchors.Count == 0)
        {
            return false;
        }

        var points = RealCurveVertices(step.Segment);
        if (points.Count < 2)
        {
            return false;
        }

        for (var index = 0; index + 1 < points.Count; index++)
        {
            var startPoint = points[index];
            var endPoint = points[index + 1];
            var midpoint = new Point3d(
                (startPoint.X + endPoint.X) * 0.5,
                (startPoint.Y + endPoint.Y) * 0.5,
                (startPoint.Z + endPoint.Z) * 0.5);
            if (!step.Segment.ClosestPoint(midpoint, out var parameter))
            {
                return false;
            }

            var faceIndex = -1;
            foreach (var anchor in anchors)
            {
                if (parameter < anchor.Start || parameter > anchor.End)
                {
                    continue;
                }

                // The accepted span partition is ordered and disjoint, so exactly one anchor may cover it.
                if (faceIndex >= 0)
                {
                    return false;
                }

                faceIndex = anchor.SourceIndex;
            }

            if (faceIndex < 0 ||
                !TryConsumeMeshWholeSpan(
                    mesh, startPoint, endPoint, faceIndex, tolerance, barrier, consumed))
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryConsumeMeshWholeSpan(
        Mesh mesh,
        Point3d startPoint,
        Point3d endPoint,
        int faceIndex,
        double tolerance,
        List<int> barrier,
        HashSet<int> consumed)
    {
        if (faceIndex < 0 || faceIndex >= mesh.Faces.Count)
        {
            return false;
        }

        var match = -1;
        foreach (var edgeIndex in mesh.TopologyEdges.GetEdgesForFace(faceIndex))
        {
            var pair = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
            var first = TopologyVertexPoint(mesh, pair.I);
            var second = TopologyVertexPoint(mesh, pair.J);
            var forward = startPoint.DistanceTo(first) <= tolerance && endPoint.DistanceTo(second) <= tolerance;
            var backward = startPoint.DistanceTo(second) <= tolerance && endPoint.DistanceTo(first) <= tolerance;
            if (!forward && !backward)
            {
                continue;
            }

            // 0 or >1 eligible-context matches -> Invalid; never first-match wins.
            if (match >= 0)
            {
                return false;
            }

            match = edgeIndex;
        }

        return match >= 0 && TryConsumeMeshEdge(mesh, match, barrier, consumed);
    }

    private static List<Point3d> RealCurveVertices(Curve curve)
    {
        var points = new List<Point3d>();
        if (curve is PolylineCurve polyline)
        {
            for (var index = 0; index < polyline.PointCount; index++)
            {
                points.Add(polyline.Point(index));
            }
        }
        else
        {
            points.Add(curve.PointAtStart);
            points.Add(curve.PointAtEnd);
        }

        return points;
    }

    private static int[] BuildMeshFaceComponents(Mesh mesh, HashSet<int> barrier)
    {
        var count = mesh.Faces.Count;
        var parent = new int[count];
        for (var index = 0; index < count; index++)
        {
            parent[index] = index;
        }

        for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
        {
            if (barrier.Contains(edgeIndex))
            {
                continue;
            }

            var faces = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            if (faces is null || faces.Length < 2)
            {
                continue;
            }

            for (var index = 1; index < faces.Length; index++)
            {
                Union(parent, faces[0], faces[index]);
            }
        }

        for (var index = 0; index < count; index++)
        {
            parent[index] = Find(parent, index);
        }

        return parent;
    }

    private static Point3d TopologyVertexPoint(Mesh mesh, int topologyVertexIndex)
    {
        var point = mesh.TopologyVertices[topologyVertexIndex];
        return new Point3d(point.X, point.Y, point.Z);
    }

    // ------------------------------------------------------------------ shared

    private static int[] BuildBrepFaceComponents(Brep brep, HashSet<int> barrierEdges)
    {
        var count = brep.Faces.Count;
        var parent = new int[count];
        for (var index = 0; index < count; index++)
        {
            parent[index] = index;
        }

        for (var edgeIndex = 0; edgeIndex < brep.Edges.Count; edgeIndex++)
        {
            if (barrierEdges.Contains(edgeIndex))
            {
                continue;
            }

            var faces = brep.Edges[edgeIndex].AdjacentFaces();
            if (faces is null || faces.Length < 2)
            {
                continue;
            }

            for (var index = 1; index < faces.Length; index++)
            {
                Union(parent, faces[0], faces[index]);
            }
        }

        for (var index = 0; index < count; index++)
        {
            parent[index] = Find(parent, index);
        }

        return parent;
    }

    private static List<int> DistinctRoots(int[] faceRoot, IReadOnlyList<int> faces)
    {
        var roots = new List<int>();
        foreach (var face in faces)
        {
            if (face < 0 || face >= faceRoot.Length)
            {
                continue;
            }

            AddUnique(roots, faceRoot[face]);
        }

        return roots;
    }

    private static int FaceRoot(int[] faceRoot, int face) =>
        face >= 0 && face < faceRoot.Length ? faceRoot[face] : -1;

    private static bool ContainsRoot(IReadOnlyList<int> roots, int root)
    {
        foreach (var candidate in roots)
        {
            if (candidate == root)
            {
                return true;
            }
        }

        return false;
    }

    private static bool TryAddBrepFace(Brep brep, int faceIndex, List<int> faces)
    {
        if (faceIndex < 0 || faceIndex >= brep.Faces.Count)
        {
            return false;
        }

        AddUnique(faces, faceIndex);
        return true;
    }

    private static bool IsOffBoundary(Point3d point, TraversalStep[] steps, double tolerance)
    {
        foreach (var step in steps)
        {
            if (step.Segment.ClosestPoint(point, out var parameter) &&
                point.DistanceTo(step.Segment.PointAt(parameter)) <= tolerance)
            {
                return false;
            }
        }

        return true;
    }

    private static bool AllDegreesAreTwo(Dictionary<int, int> degree)
    {
        foreach (var value in degree.Values)
        {
            if (value != 2)
            {
                return false;
            }
        }

        return true;
    }

    private static void Increment(Dictionary<int, int> counts, int key)
    {
        counts.TryGetValue(key, out var value);
        counts[key] = value + 1;
    }

    private static void AddUnique(List<int> values, int value)
    {
        if (!values.Contains(value))
        {
            values.Add(value);
        }
    }

    private static int Find(int[] parent, int index)
    {
        while (parent[index] != index)
        {
            parent[index] = parent[parent[index]];
            index = parent[index];
        }

        return index;
    }

    private static void Union(int[] parent, int first, int second)
    {
        var firstRoot = Find(parent, first);
        var secondRoot = Find(parent, second);
        if (firstRoot != secondRoot)
        {
            parent[secondRoot] = firstRoot;
        }
    }

    private static HashSet<int> EmptyBrepEdges { get; } = new();

    private readonly struct TraversalStep
    {
        internal TraversalStep(Curve segment, RegionAcceptedRelation relation)
        {
            Segment = segment;
            Relation = relation;
        }

        internal Curve Segment { get; }

        internal RegionAcceptedRelation Relation { get; }
    }
}
