using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// One undirected edge named by its two vertex tokens, normalized so the smaller token comes first. The canonical
/// order is smaller token then larger token, so an edge has exactly one key no matter which triangle or corner order
/// named it.
/// </summary>
internal readonly record struct LeppEdgeKey
{
    private LeppEdgeKey(int minToken, int maxToken)
    {
        MinToken = minToken;
        MaxToken = maxToken;
    }

    internal int MinToken { get; }

    internal int MaxToken { get; }

    internal static LeppEdgeKey Create(int first, int second) =>
        first < second ? new LeppEdgeKey(first, second) : new LeppEdgeKey(second, first);
}

/// <summary>
/// One triangle named by three ascending vertex tokens. Identity is the token set, so the same triangle supplied with
/// its corners in another order is the same triangle.
/// </summary>
internal readonly record struct LeppTriangleKey
{
    private LeppTriangleKey(int first, int second, int third)
    {
        A = first;
        B = second;
        C = third;
    }

    internal int A { get; }

    internal int B { get; }

    internal int C { get; }

    internal static LeppTriangleKey Create(int first, int second, int third)
    {
        if (first == second || second == third || first == third)
        {
            throw new ArgumentException("A triangle needs three distinct vertex tokens.", nameof(second));
        }

        if (first > second)
        {
            (first, second) = (second, first);
        }

        if (second > third)
        {
            (second, third) = (third, second);
        }

        if (first > second)
        {
            (first, second) = (second, first);
        }

        return new LeppTriangleKey(first, second, third);
    }

    internal int CompareOrder(LeppTriangleKey other)
    {
        int byA = A.CompareTo(other.A);
        if (byA != 0)
        {
            return byA;
        }

        int byB = B.CompareTo(other.B);
        return byB != 0 ? byB : C.CompareTo(other.C);
    }
}

/// <summary>
/// The one owner of the longest-edge propagation plan: for a triangle set and a set of marked triangles, which edges
/// get bisected and in what order. It is pure - tokens in, edge keys out, no mesh and no host types - and it is
/// deterministic: triangle order, corner order and marker order never change the plan.
/// </summary>
/// <remarks>
/// Rivara's longest-edge propagation path: a triangle's reference edge is its longest edge, and a length tie keeps
/// the smallest edge key, so the scan below runs in canonical key order and only a strictly longer edge wins. The
/// path follows the neighbour across that edge until the edge is on the boundary or is also that neighbour's
/// longest edge, and every edge on the path is planned from the far end back to the marked triangle. A consumer must
/// bisect in that order, and must for every entry split every triangle that CURRENTLY carries that edge: earlier
/// entries have already bisected the input triangles, so a plan that named input triangles would go stale.
/// </remarks>
internal static class LeppRefinement
{
    /// <summary>
    /// Plans the edge bisections for the marked triangles, one entry per edge to bisect in split order. The plan
    /// names edges only, so a consumer must, for each entry in order, split every triangle that currently carries
    /// that edge - not the triangles the input named, which earlier entries may already have replaced. The token
    /// triangles must be a mesh where each edge carries at most two triangles, and every marker must name a supplied
    /// triangle; anything else has no conforming plan. An edge missing from <paramref name="lengths"/> counts as
    /// zero, so without lengths every edge ties and the smallest edge key is the reference edge.
    /// </summary>
    internal static IReadOnlyList<LeppEdgeKey> Plan(
        IEnumerable<(int A, int B, int C)> triangles,
        IEnumerable<(int A, int B, int C)> markers,
        IReadOnlyDictionary<LeppEdgeKey, double>? lengths = null)
    {
        ArgumentNullException.ThrowIfNull(triangles);
        ArgumentNullException.ThrowIfNull(markers);

        // The triangle set and its order come from the tokens, never from the input order.
        var trianglesInOrder = new List<LeppTriangleKey>();
        var knownTriangles = new HashSet<LeppTriangleKey>();
        foreach ((int A, int B, int C) triangle in triangles)
        {
            LeppTriangleKey key = LeppTriangleKey.Create(triangle.A, triangle.B, triangle.C);
            if (knownTriangles.Add(key))
            {
                trianglesInOrder.Add(key);
            }
        }

        trianglesInOrder.Sort(static (left, right) => left.CompareOrder(right));

        var indexByTriangle = new Dictionary<LeppTriangleKey, int>(trianglesInOrder.Count);
        var trianglesByEdge = new Dictionary<LeppEdgeKey, List<int>>();
        for (int index = 0; index < trianglesInOrder.Count; index++)
        {
            indexByTriangle.Add(trianglesInOrder[index], index);
            foreach (LeppEdgeKey edge in EdgesOf(trianglesInOrder[index]))
            {
                if (!trianglesByEdge.TryGetValue(edge, out List<int>? carrying))
                {
                    carrying = new List<int>(2);
                    trianglesByEdge.Add(edge, carrying);
                }

                carrying.Add(index);
            }
        }

        foreach (List<int> carrying in trianglesByEdge.Values)
        {
            if (carrying.Count > 2)
            {
                throw new ArgumentException("An edge carries more than two triangles, so no conforming plan exists.", nameof(triangles));
            }
        }

        var referenceEdges = new LeppEdgeKey[trianglesInOrder.Count];
        for (int index = 0; index < referenceEdges.Length; index++)
        {
            referenceEdges[index] = ReferenceEdge(trianglesInOrder[index], lengths);
        }

        var marked = new HashSet<int>();
        foreach ((int A, int B, int C) marker in markers)
        {
            LeppTriangleKey key = LeppTriangleKey.Create(marker.A, marker.B, marker.C);
            if (!indexByTriangle.TryGetValue(key, out int markedIndex))
            {
                throw new ArgumentException("A marker names a triangle the input does not contain.", nameof(markers));
            }

            marked.Add(markedIndex);
        }

        var plannedEdges = new HashSet<LeppEdgeKey>();
        var planned = new List<LeppEdgeKey>();

        void PlanReferenceEdge(int triangleIndex)
        {
            LeppEdgeKey edge = referenceEdges[triangleIndex];

            // An edge is planned at most once, so repeated markers and repeated calls cannot add an operation.
            // shortcut: a propagation path that loops back through a closed fan is cut at the first already-planned
            // edge instead of on a terminal pair; upgrade when such a closed path must terminate the textbook way.
            if (!plannedEdges.Add(edge))
            {
                return;
            }

            // Rivara's path: the neighbour is refined on its own longest edge first, so the shared edge is split only
            // once the neighbour has already conformed at its end of the path.
            int neighbour = NeighbourAcross(edge, triangleIndex, trianglesByEdge);
            if (neighbour >= 0 && referenceEdges[neighbour] != edge)
            {
                PlanReferenceEdge(neighbour);
            }

            planned.Add(edge);
        }

        // shortcut: one pass only - a triangle that carries several planned edges keeps every split, and its derived
        // halves are never planned again, so at most one level of irregularity is closed per pass; upgrade when
        // multi-level red-green refinement is required.
        var markerIndices = new List<int>(marked);
        markerIndices.Sort();
        foreach (int markedIndex in markerIndices)
        {
            PlanReferenceEdge(markedIndex);
        }

        return planned;
    }

    // Canonical key order, so the reference-edge scan that starts with the first entry keeps the smallest key on a
    // length tie and only a strictly longer edge replaces the current one.
    private static LeppEdgeKey[] EdgesOf(LeppTriangleKey triangle) => new[]
    {
        LeppEdgeKey.Create(triangle.A, triangle.B),
        LeppEdgeKey.Create(triangle.A, triangle.C),
        LeppEdgeKey.Create(triangle.B, triangle.C),
    };

    private static LeppEdgeKey ReferenceEdge(LeppTriangleKey triangle, IReadOnlyDictionary<LeppEdgeKey, double>? lengths)
    {
        LeppEdgeKey[] edges = EdgesOf(triangle);
        LeppEdgeKey reference = edges[0];
        double referenceLength = LengthOf(reference, lengths);
        for (int index = 1; index < edges.Length; index++)
        {
            double length = LengthOf(edges[index], lengths);
            if (length > referenceLength)
            {
                reference = edges[index];
                referenceLength = length;
            }
        }

        return reference;
    }

    private static double LengthOf(LeppEdgeKey edge, IReadOnlyDictionary<LeppEdgeKey, double>? lengths) =>
        lengths is not null && lengths.TryGetValue(edge, out double length) ? length : 0.0;

    private static int NeighbourAcross(
        LeppEdgeKey edge, int triangleIndex, Dictionary<LeppEdgeKey, List<int>> trianglesByEdge)
    {
        List<int> carrying = trianglesByEdge[edge];
        if (carrying.Count != 2)
        {
            return -1;
        }

        return carrying[0] == triangleIndex ? carrying[1] : carrying[0];
    }
}
