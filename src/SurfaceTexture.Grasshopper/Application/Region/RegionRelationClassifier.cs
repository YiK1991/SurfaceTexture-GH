using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Pure IP06-W3 complete-relation classification ported from the accepted #377/#378 qualification oracles.
/// It consumes only candidate-explanation facts grounded by Host; it owns no geometry and no tolerance.
/// Source-topology precedence (a unique Target edge, then a unique active face, then the shell face-chain)
/// is a documented topology order, never a nearest/smallest-distance tie-break.
/// </summary>
internal static class RegionBoundaryRelationClassifier
{
    /// <summary>
    /// Brep Boundary complete-relation classification. Accepted #377 oracle
    /// <c>classify_brep_relation</c>: a unique source-topology edge wins; otherwise a unique active face;
    /// otherwise the whole shell face-chain explains the loop (1) or nothing does (0).
    /// </summary>
    internal static RegionRelationCount ClassifyBrep(
        IReadOnlyList<int> completeEdgeExplanations,
        IReadOnlyList<int> completeFaceExplanations,
        bool shellComplete)
    {
        ArgumentNullException.ThrowIfNull(completeEdgeExplanations);
        ArgumentNullException.ThrowIfNull(completeFaceExplanations);

        if (completeEdgeExplanations.Count > 0)
        {
            return new RegionRelationCount(
                RegionGeometryRoute.BrepBoundaryTargetEdge, completeEdgeExplanations.Count);
        }

        if (completeFaceExplanations.Count > 0)
        {
            return new RegionRelationCount(
                RegionGeometryRoute.BrepBoundarySingleFace, completeFaceExplanations.Count);
        }

        return new RegionRelationCount(
            RegionGeometryRoute.BrepBoundaryShellFaceChain, shellComplete ? 1 : 0);
    }

    /// <summary>Surface Boundary classification, accepted #377 row R4f: trim-aware single active face.</summary>
    internal static RegionRelationCount ClassifySurface(IReadOnlyList<int> completeFaceExplanations)
    {
        ArgumentNullException.ThrowIfNull(completeFaceExplanations);

        return new RegionRelationCount(
            RegionGeometryRoute.SurfaceBoundarySingleFace, completeFaceExplanations.Count);
    }

    /// <summary>
    /// Mesh Boundary classification, accepted #377 oracle <c>classify_mesh_relation</c>: a unique source
    /// topology edge wins; otherwise the whole MeshPolyline partition closes (1) or nothing does (0).
    /// </summary>
    internal static RegionRelationCount ClassifyMesh(
        bool meshComplete,
        IReadOnlyList<int> completeTopologyEdgeExplanations)
    {
        ArgumentNullException.ThrowIfNull(completeTopologyEdgeExplanations);

        return completeTopologyEdgeExplanations.Count > 0
            ? new RegionRelationCount(
                RegionGeometryRoute.MeshBoundaryLoop, completeTopologyEdgeExplanations.Count)
            : new RegionRelationCount(RegionGeometryRoute.MeshBoundaryLoop, meshComplete ? 1 : 0);
    }
}

/// <summary>
/// Pure IP06-W3 Area route-shape classification. The accepted #378 rows fix which shapes reach a qualified
/// route: a whole untrimmed single Brep face exact-matches a Target face (R1b/R1c) and a whole Mesh
/// structural-equals the Target Mesh (R5a/R5b). Every other observed Area shape is routed to its explicit
/// Product/Surface/out-of-scope label instead of being silently accepted or rejected.
/// </summary>
internal static class RegionAreaRelationClassifier
{
    /// <summary>
    /// Brep/Surface Area classification. A whole current source-part equality is one semantic relation
    /// (R4a/R4b and whole-trimmed R4c) and accepts immediately; R1a multi-face Brep-as-Area is Product
    /// out-of-scope; an untrimmed one-face patch reaches the accepted R1b/R1c exact target-face route; every
    /// strict trimmed subset reaches the accepted #408 trimmed single-face route.
    /// </summary>
    internal static RegionRelationCount ClassifyBrep(
        int selectionFaceCount,
        bool wholeSourcePartEqual,
        bool selectionFaceIsUntrimmedSurface,
        IReadOnlyList<int> completeFaceExplanations)
    {
        ArgumentNullException.ThrowIfNull(completeFaceExplanations);
        if (selectionFaceCount < 1)
        {
            throw new ArgumentOutOfRangeException(
                nameof(selectionFaceCount), selectionFaceCount, "A Brep Area selection needs at least one face.");
        }

        if (selectionFaceCount > 1)
        {
            return new RegionRelationCount(RegionGeometryRoute.BrepWholeObjectArea, 0);
        }

        if (wholeSourcePartEqual)
        {
            return new RegionRelationCount(RegionGeometryRoute.BrepWholeFaceArea, 1);
        }

        if (selectionFaceIsUntrimmedSurface)
        {
            return new RegionRelationCount(
                RegionGeometryRoute.BrepWholeFaceArea, completeFaceExplanations.Count);
        }

        return new RegionRelationCount(
            RegionGeometryRoute.BrepTrimmedArea, completeFaceExplanations.Count);
    }

    /// <summary>
    /// Mesh Area classification. A whole-Target-size selection reaches the accepted R5a/R5b whole-mesh
    /// structural-equality route (1 or 0); a single face is R5c and any proper subset is R5d, both accepted
    /// #378 rows whose complete-relation count is the Host-grounded distinct complete face-set embedding
    /// count (0 -&gt; Invalid, 1 -&gt; accepted, &gt;1 -&gt; ambiguous).
    /// </summary>
    internal static RegionRelationCount ClassifyMesh(
        bool wholeMeshStructurallyEqual,
        int selectionFaceCount,
        int targetFaceCount,
        int completeEmbeddingCount)
    {
        if (selectionFaceCount < 0 || targetFaceCount < 0 || completeEmbeddingCount < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(selectionFaceCount), "Counts cannot be negative.");
        }

        if (selectionFaceCount == targetFaceCount)
        {
            return new RegionRelationCount(
                RegionGeometryRoute.MeshWholeArea, wholeMeshStructurallyEqual ? 1 : 0);
        }

        return new RegionRelationCount(
            selectionFaceCount == 1
                ? RegionGeometryRoute.MeshSingleFaceArea
                : RegionGeometryRoute.MeshFaceSubsetArea,
            completeEmbeddingCount);
    }
}
