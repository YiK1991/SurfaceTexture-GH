using System;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// IP06-W3 geometry-only route selected for one Selection kind. These are package-local design labels,
/// not a frozen public enum. Each label names the accepted #377/#378 qualification row (or the
/// Product-decided special case) that grounds the route, so a route-local production STOP can name exactly
/// which relation is missing.
/// </summary>
internal enum RegionGeometryRoute
{
    /// <summary>Brep Boundary whole-span shell face-chain route (<c>target-shell-face-chain</c>), accepted #377 row R3a.</summary>
    BrepBoundaryShellFaceChain,

    /// <summary>Brep Boundary unique Target edge route (<c>source-topology-edge</c>), accepted #377 row R3c.</summary>
    BrepBoundaryTargetEdge,

    /// <summary>Brep Boundary unique active Target face route (<c>source-topology-face</c>), accepted #377 row R3d.</summary>
    BrepBoundarySingleFace,

    /// <summary>Surface Boundary trim-aware single-face route (<c>source-topology-face</c>), accepted #377 row R4f.</summary>
    SurfaceBoundarySingleFace,

    /// <summary>Mesh Boundary whole-boundary MeshPolyline route (<c>target-mesh</c>), accepted #377 row R5e.</summary>
    MeshBoundaryLoop,

    /// <summary>Whole single-face Brep Area exact-equality route (<c>face-0-exact-equality</c>), accepted #378 rows R1b/R1c.</summary>
    BrepWholeFaceArea,

    /// <summary>Whole-Mesh structural-equality route (<c>whole-mesh-structural-equality</c>), accepted #378 rows R5a/R5b.</summary>
    MeshWholeArea,

    /// <summary>Product out-of-scope whole multi-face Brep-as-Area input, frozen decision row R1a.</summary>
    BrepWholeObjectArea,

    /// <summary>Mesh single-face Area (<c>mesh-face-set</c>), accepted #378 row R5c (face set of length 1).</summary>
    MeshSingleFaceArea,

    /// <summary>Mesh face-subset Area (<c>mesh-face-set</c>), accepted #378 row R5d.</summary>
    MeshFaceSubsetArea,

    /// <summary>Trimmed Brep/Surface Area single-face route, accepted #408 rows R2a/R2b/R2d/R4d/R4e.</summary>
    BrepTrimmedArea
}

/// <summary>
/// IP06-W3 route outcome for one Selection against the current Target. Strong W2 verdicts appear here so a
/// caller cannot read a strong positive/negative as a geometry-count result; only the geometry-only route
/// produces the 0/1/&gt;1 labels. <see cref="OutOfScopeByProduct"/> is an explicit route-local STOP, never
/// a silent Invalid.
/// </summary>
internal enum RegionRouteOutcome
{
    /// <summary>W2 strong positive: bind directly from evidence; the geometry matcher must not run.</summary>
    StrongTargetBinding,

    /// <summary>W2 strong negative: Invalid; coincidence must never rescue it and the matcher must not run.</summary>
    StrongInvalid,

    /// <summary>0 complete explanations of the whole original logical Selection: Invalid.</summary>
    NoCompleteRelation,

    /// <summary>Exactly 1 complete explanation: accepted current binding.</summary>
    AcceptedBinding,

    /// <summary>More than 1 complete explanation: ambiguous / Invalid; the closest is never chosen.</summary>
    AmbiguousRelation,

    /// <summary>R1a whole multi-face Brep-as-Area is out of scope by Product decision.</summary>
    OutOfScopeByProduct
}

/// <summary>
/// One route-family classification result: the selected route label plus the number of complete
/// explanations that fully cover the original logical Selection. The count is meaningful only for the
/// accepted routes; special routes carry 0 and are resolved by label.
/// </summary>
internal readonly struct RegionRelationCount
{
    internal RegionRelationCount(RegionGeometryRoute route, int count)
    {
        if (count < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(count), count, "Count cannot be negative.");
        }

        Route = route;
        Count = count;
    }

    internal RegionGeometryRoute Route { get; }

    internal int Count { get; }
}
