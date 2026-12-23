using System;
using System.Collections.Generic;
using System.Linq;
using Rhino;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// IP06-W7 hard membership of one current topology face against the W6 source-space Area definition. It is
/// exactly <see cref="Outside"/> / <see cref="Inside"/> / <see cref="Crossed"/>; the pure Area slice never
/// emits <see cref="Crossed"/>, which the later Boundary slice introduces.
/// </summary>
internal enum RegionMembership
{
    /// <summary>The face is not part of the aggregated source Area.</summary>
    Outside,

    /// <summary>The face is unambiguously part of the aggregated source Area.</summary>
    Inside,

    /// <summary>The face is still crossed by the source-space Region boundary. Emitted by the Boundary slice and the trimmed Area slice.</summary>
    Crossed
}

/// <summary>
/// IP06-W7 one solve-local derivative: the hard membership of every current topology face, plus the
/// zero-or-more deterministic ordered Boundary components carried by the Boundary slices. It is produced
/// only by <see cref="RegionResolver"/> and dies with the current solve. It deliberately stores no
/// <see cref="Mesh"/> reference, no source definition, no current-face-to-source-face map, no target
/// identity, no topology fingerprint/token, no cache and no persistence; only the copied membership array
/// and the copied component/hit data survive the call. A whole-part Area resolve always has empty Boundary
/// components; the trimmed Area row carries the solve-local cut components of a Crossed face.
/// </summary>
internal readonly struct ResolvedRegion
{
    private readonly RegionMembership[] _faceMembership;
    private readonly RegionBoundaryComponent[]? _boundaryComponents;

    internal ResolvedRegion(RegionMembership[] faceMembership)
        : this(faceMembership, null)
    {
    }

    internal ResolvedRegion(
        RegionMembership[] faceMembership,
        RegionBoundaryComponent[]? boundaryComponents)
    {
        _faceMembership = faceMembership ?? throw new ArgumentNullException(nameof(faceMembership));
        _boundaryComponents = boundaryComponents;
    }

    /// <summary>The hard membership of current face <c>i</c> at index <c>i</c>; empty for a failed result.</summary>
    internal IReadOnlyList<RegionMembership> FaceMembership =>
        _faceMembership ?? Array.Empty<RegionMembership>();

    /// <summary>
    /// The deterministic ordered residual Boundary crossing components of the solve; empty for a whole-part
    /// Area row, for a topology-aligned Mesh boundary and for a failed result. The trimmed Area row carries
    /// the solve-local cut components of a Crossed face. A component is a solve-local unresolved
    /// crossing/cut-needed fact for IP-07, never an invented midpoint hit on an aligned edge.
    /// </summary>
    internal IReadOnlyList<RegionBoundaryComponent> BoundaryComponents =>
        _boundaryComponents ?? Array.Empty<RegionBoundaryComponent>();
}

/// <summary>
/// IP06-W7 exclusive Boundary hit vocabulary. There is no fourth kind, no generic intersections graph, no
/// UUID/component id and no UV/topology token: <see cref="ExistingVertex"/> is a current topology vertex
/// plus its native point; <see cref="TopologyEdgeInterior"/> is a current topology edge plus a native edge
/// parameter and hit point strictly inside the edge (an edge-endpoint hit canonicalizes to
/// <see cref="ExistingVertex"/>); <see cref="FaceInterior"/> is a current face plus the original W6
/// source step/span and the exact entry/exit points and parameters for a later IP-07 conform.
/// </summary>
internal enum RegionBoundaryHitKind
{
    ExistingVertex,
    TopologyEdgeInterior,
    FaceInterior
}

/// <summary>
/// One solve-local, typed Boundary hit. Only the fields of its <see cref="Kind"/> are meaningful; the
/// others stay at their default value. It stores current topology indices and native points only, so it
/// never retains a <see cref="Mesh"/> reference and dies with the resolve.
/// </summary>
internal readonly struct RegionBoundaryHit
{
    private RegionBoundaryHit(
        RegionBoundaryHitKind kind,
        int topologyVertexIndex,
        Point3d vertexPoint,
        int topologyEdgeIndex,
        double edgeParameter,
        Point3d edgePoint,
        int faceIndex,
        int sourceStepIndex,
        int sourceSpanIndex,
        Point3d entryPoint,
        double entryParameter,
        Point3d exitPoint,
        double exitParameter)
    {
        Kind = kind;
        TopologyVertexIndex = topologyVertexIndex;
        VertexPoint = vertexPoint;
        TopologyEdgeIndex = topologyEdgeIndex;
        EdgeParameter = edgeParameter;
        EdgePoint = edgePoint;
        FaceIndex = faceIndex;
        SourceStepIndex = sourceStepIndex;
        SourceSpanIndex = sourceSpanIndex;
        EntryPoint = entryPoint;
        EntryParameter = entryParameter;
        ExitPoint = exitPoint;
        ExitParameter = exitParameter;
    }

    internal RegionBoundaryHitKind Kind { get; }

    internal int TopologyVertexIndex { get; }

    internal Point3d VertexPoint { get; }

    internal int TopologyEdgeIndex { get; }

    internal double EdgeParameter { get; }

    internal Point3d EdgePoint { get; }

    internal int FaceIndex { get; }

    internal int SourceStepIndex { get; }

    internal int SourceSpanIndex { get; }

    internal Point3d EntryPoint { get; }

    internal double EntryParameter { get; }

    internal Point3d ExitPoint { get; }

    internal double ExitParameter { get; }

    /// <summary>One exact current topology vertex event; the endpoint form beats a duplicate edge-interior event.</summary>
    internal static RegionBoundaryHit ExistingVertex(int topologyVertexIndex, Point3d point) =>
        new(RegionBoundaryHitKind.ExistingVertex, topologyVertexIndex, point, -1, 0.0, default,
            -1, -1, -1, default, 0.0, default, 0.0);

    /// <summary>One Brep-source topology vertex carrying its original W6 source event.</summary>
    internal static RegionBoundaryHit ExistingVertex(
        int topologyVertexIndex, Point3d point, int sourceStepIndex, int sourceSpanIndex, double originalRawSourceT) =>
        new(RegionBoundaryHitKind.ExistingVertex, topologyVertexIndex, point, -1, 0.0, default,
            -1, sourceStepIndex, sourceSpanIndex, point, originalRawSourceT, point, originalRawSourceT);

    /// <summary>One current topology edge event at a strict native interior parameter and point.</summary>
    internal static RegionBoundaryHit TopologyEdgeInterior(int topologyEdgeIndex, double parameter, Point3d point) =>
        new(RegionBoundaryHitKind.TopologyEdgeInterior, -1, default, topologyEdgeIndex, parameter, point,
            -1, -1, -1, default, 0.0, default, 0.0);

    /// <summary>One Brep-source edge event carrying its original W6 source event.</summary>
    internal static RegionBoundaryHit TopologyEdgeInterior(
        int topologyEdgeIndex, double parameter, Point3d point,
        int sourceStepIndex, int sourceSpanIndex, double originalRawSourceT) =>
        new(RegionBoundaryHitKind.TopologyEdgeInterior, -1, default, topologyEdgeIndex, parameter, point,
            -1, sourceStepIndex, sourceSpanIndex, point, originalRawSourceT, point, originalRawSourceT);

    /// <summary>One face-interior entry/exit event tied to the original W6 source step/span (Brep route).</summary>
    internal static RegionBoundaryHit FaceInterior(
        int faceIndex,
        int sourceStepIndex,
        int sourceSpanIndex,
        Point3d entryPoint,
        double entryParameter,
        Point3d exitPoint,
        double exitParameter) =>
        new(RegionBoundaryHitKind.FaceInterior, -1, default, -1, 0.0, default,
            faceIndex, sourceStepIndex, sourceSpanIndex, entryPoint, entryParameter, exitPoint, exitParameter);
}

/// <summary>
/// IP06-W7 one deterministic ordered Boundary component: a real source-space contour carried by current
/// topology, in traversal order. It carries no component id, no persistent identity and no reference to
/// the current Mesh; a reordered equivalent contour is compared by cyclic meaning, never by literal start.
/// </summary>
internal readonly struct RegionBoundaryComponent
{
    private readonly RegionBoundaryHit[] _hits;

    internal RegionBoundaryComponent(RegionBoundaryHit[] hits)
    {
        _hits = hits ?? throw new ArgumentNullException(nameof(hits));
    }

    internal IReadOnlyList<RegionBoundaryHit> Hits => _hits ?? Array.Empty<RegionBoundaryHit>();
}

/// <summary>
/// The bounded same-solve facts needed by the post-conform CP1 consumer. This is an internal borrowed view,
/// not a durable provenance model: the caller owns both meshes and the source map for the duration of one
/// resolve. W5 first-level births are intentionally absent from this value; CP1 can prove the identity case
/// by comparing the post-W5 input against the immutable prepared mesh, while a W5-mutated input remains
/// unqualified until its producer supplies independently checked first-level births.
/// </summary>
internal sealed class ConformedBrepCp0Proof
{
    internal ConformedBrepCp0Proof(
        Mesh preConformMesh,
        Mesh originalPreparedMesh,
        BrepSourceEvaluationMap originalPreparedSourceMap,
        IReadOnlyList<int> preConformSourceFaceByFace,
        IReadOnlyList<Point2d> preConformSourceUvByVertex,
        IReadOnlyList<int> faceSlotByCurrentFace,
        IReadOnlyList<int> parentFacetByCurrentFace,
        IReadOnlyList<int[]> actualCornersByCurrentFace,
        IReadOnlyList<int[]> topologyCornersByCurrentFace,
        IReadOnlyList<ConformedBrepCp0NativePath> nativePaths)
        : this(
            preConformMesh, originalPreparedMesh, originalPreparedSourceMap, preConformSourceFaceByFace,
            preConformSourceUvByVertex, faceSlotByCurrentFace, parentFacetByCurrentFace,
            actualCornersByCurrentFace, topologyCornersByCurrentFace, nativePaths, null)
    {
    }

    /// <summary>
    /// W5-aware overload. When <paramref name="w5Birth"/> is supplied the pre-conform Mesh is the current
    /// W5-refined topology and CP1 composes each W2 corner's pre-conform birth with the independently
    /// emitted first-level W5 birth to reach the immutable original prepared facet. The identity case
    /// (null birth) keeps the byte-identical original isomorph proof.
    /// </summary>
    internal ConformedBrepCp0Proof(
        Mesh preConformMesh,
        Mesh originalPreparedMesh,
        BrepSourceEvaluationMap originalPreparedSourceMap,
        IReadOnlyList<int> preConformSourceFaceByFace,
        IReadOnlyList<Point2d> preConformSourceUvByVertex,
        IReadOnlyList<int> faceSlotByCurrentFace,
        IReadOnlyList<int> parentFacetByCurrentFace,
        IReadOnlyList<int[]> actualCornersByCurrentFace,
        IReadOnlyList<int[]> topologyCornersByCurrentFace,
        IReadOnlyList<ConformedBrepCp0NativePath> nativePaths,
        W5RefinementBirth? w5Birth)
    {
        PreConformMesh = preConformMesh ?? throw new ArgumentNullException(nameof(preConformMesh));
        OriginalPreparedMesh = originalPreparedMesh ?? throw new ArgumentNullException(nameof(originalPreparedMesh));
        OriginalPreparedSourceMap = originalPreparedSourceMap ??
            throw new ArgumentNullException(nameof(originalPreparedSourceMap));
        PreConformSourceFaceByFace = Copy(preConformSourceFaceByFace);
        PreConformSourceUvByVertex = Copy(preConformSourceUvByVertex);
        FaceSlotByCurrentFace = Copy(faceSlotByCurrentFace);
        ParentFacetByCurrentFace = Copy(parentFacetByCurrentFace);
        ActualCornersByCurrentFace = CopyNested(actualCornersByCurrentFace);
        TopologyCornersByCurrentFace = CopyNested(topologyCornersByCurrentFace);
        NativePaths = nativePaths is null
            ? throw new ArgumentNullException(nameof(nativePaths))
            : new List<ConformedBrepCp0NativePath>(nativePaths);
        W5Birth = w5Birth;
    }

    internal Mesh PreConformMesh { get; }

    internal Mesh OriginalPreparedMesh { get; }

    internal BrepSourceEvaluationMap OriginalPreparedSourceMap { get; }

    internal int[] PreConformSourceFaceByFace { get; }

    internal Point2d[] PreConformSourceUvByVertex { get; }

    internal int[] FaceSlotByCurrentFace { get; }

    internal int[] ParentFacetByCurrentFace { get; }

    internal int[][] ActualCornersByCurrentFace { get; }

    internal int[][] TopologyCornersByCurrentFace { get; }

    internal IReadOnlyList<ConformedBrepCp0NativePath> NativePaths { get; }

    /// <summary>The W5 first-level birth when the pre-conform topology was refined; null for W5 NO_CHANGE.</summary>
    internal W5RefinementBirth? W5Birth { get; }

    private static int[] Copy(IReadOnlyList<int> source)
    {
        ArgumentNullException.ThrowIfNull(source);

        var result = new int[source.Count];
        for (var index = 0; index < source.Count; index++)
        {
            result[index] = source[index];
        }

        return result;
    }

    private static Point2d[] Copy(IReadOnlyList<Point2d> source)
    {
        ArgumentNullException.ThrowIfNull(source);

        var result = new Point2d[source.Count];
        for (var index = 0; index < source.Count; index++)
        {
            result[index] = source[index];
        }

        return result;
    }

    private static int[][] CopyNested(IReadOnlyList<int[]> source)
    {
        ArgumentNullException.ThrowIfNull(source);

        var result = new int[source.Count][];
        for (var index = 0; index < source.Count; index++)
        {
            result[index] = source[index] is { } values ? (int[])values.Clone() :
                throw new ArgumentException("A CP0 corner cycle cannot be null.", nameof(source));
        }

        return result;
    }
}

/// <summary>
/// One W1-certified directed original-facet chord and its complete current native edge chain. WorldBound is
/// the original W1 bound; the CP1 consumer adds its independently measured current writeback delta. The s
/// values belong to the chord only; SourceT0/SourceT1 remain original W6 endpoints and are never interpolated
/// for intermediate native vertices.
/// </summary>
internal sealed class ConformedBrepCp0NativePath
{
    internal ConformedBrepCp0NativePath(
        bool boundaryPath,
        int sourceFaceIndex,
        int parentFacetIndex,
        int boundaryStepIndex,
        int constraintIndex,
        int loopIndex,
        double sourceT0,
        double sourceT1,
        Point3d chordStart,
        Point3d chordEnd,
        double worldBound,
        IReadOnlyList<int> topologyEdgeIndices,
        IReadOnlyList<double> sStarts,
        IReadOnlyList<double> sEnds)
    {
        IsBoundaryPath = boundaryPath;
        SourceFaceIndex = sourceFaceIndex;
        ParentFacetIndex = parentFacetIndex;
        BoundaryStepIndex = boundaryStepIndex;
        ConstraintIndex = constraintIndex;
        LoopIndex = loopIndex;
        SourceT0 = sourceT0;
        SourceT1 = sourceT1;
        ChordStart = chordStart;
        ChordEnd = chordEnd;
        WorldBound = worldBound;
        TopologyEdgeIndices = Copy(topologyEdgeIndices);
        SStarts = Copy(sStarts);
        SEnds = Copy(sEnds);
    }

    internal bool IsBoundaryPath { get; }

    internal int SourceFaceIndex { get; }

    internal int ParentFacetIndex { get; }

    internal int BoundaryStepIndex { get; }

    internal int ConstraintIndex { get; }

    internal int LoopIndex { get; }

    internal double SourceT0 { get; }

    internal double SourceT1 { get; }

    internal Point3d ChordStart { get; }

    internal Point3d ChordEnd { get; }

    internal double WorldBound { get; }

    internal int[] TopologyEdgeIndices { get; }

    internal double[] SStarts { get; }

    internal double[] SEnds { get; }

    private static int[] Copy(IReadOnlyList<int> source)
    {
        ArgumentNullException.ThrowIfNull(source);

        var result = new int[source.Count];
        for (var index = 0; index < source.Count; index++)
        {
            result[index] = source[index];
        }

        return result;
    }

    private static double[] Copy(IReadOnlyList<double> source)
    {
        ArgumentNullException.ThrowIfNull(source);

        var result = new double[source.Count];
        for (var index = 0; index < source.Count; index++)
        {
            result[index] = source[index];
        }

        return result;
    }
}

/// <summary>
/// IP06-W7 solve-local resolver for the Mesh + Area (MeshFaceSet) row. The three entry points share one
/// pure membership core: the W5 logical-OR predicate is the only Area decision, and a current face is
/// <see cref="RegionMembership.Inside"/> iff its source face is selected. There is no nearest/projection/
/// centroid/majority classifier, no combined union geometry and no second Area predicate.
///
/// The two <see cref="Mesh"/> entries are the thin native extraction layer (they read Mesh face counts and,
/// for the initial route, the exact #425/#429 topology isomorph); the shared
/// <see cref="TryResolveMembership"/> core is pure and carries the full fail-closed contract, so it is the
/// managed proof surface while the exact Rhino topology behavior stays with the bounded host fixture.
/// </summary>
internal static class RegionResolver
{
    /// <summary>
    /// Entry A: one W6 Area definition plus its initial prepared working Mesh. The working Mesh must be the
    /// exact topology isomorph of the definition's <see cref="Mesh"/> target source, so current face <c>i</c>
    /// maps to source face <c>i</c> and membership is the W5 OR at that same native index. Any count,
    /// position, face-cycle, topology-vertex, topology-edge or unweld disagreement (including a same-
    /// coordinate winding change) fails closed; there is no nearest or recovery remap.
    /// </summary>
    internal static bool TryResolveInitialMesh(
        RegionDefinition definition,
        Mesh currentWorkingMesh,
        out ResolvedRegion region)
    {
        region = default;

        if (!TryReadAreaMesh(definition, out _, out var sourceMesh) ||
            !IsResolvableMesh(sourceMesh) ||
            !IsResolvableMesh(currentWorkingMesh) ||
            !IsExactTopologyIsomorph(sourceMesh, currentWorkingMesh))
        {
            return false;
        }

        return TryResolveMembership(
            definition,
            sourceMesh.Faces.Count,
            currentWorkingMesh.Faces.Count,
            sourceFaceIndexByCurrentFace: null,
            out region);
    }

    /// <summary>
    /// Entry B: one W6 Area definition, one current/conformed Mesh and the explicit #429 continuity relation
    /// <paramref name="sourceFaceIndexByCurrentFace"/>. The map is solve-local W7 input; W7 validates only the
    /// map shape (one source face index per current face, every index in the target source range, many-to-one
    /// allowed) and never sorts, dedups, canonicalizes, persists or derives it. IP-07 owns the later
    /// derivation/preservation of this relation after a topology mutation.
    /// </summary>
    internal static bool TryResolveConformedMesh(
        RegionDefinition definition,
        Mesh currentMesh,
        IReadOnlyList<int> sourceFaceIndexByCurrentFace,
        out ResolvedRegion region)
    {
        region = default;

        if (sourceFaceIndexByCurrentFace is null ||
            !TryReadAreaMesh(definition, out _, out var sourceMesh) ||
            !IsResolvableMesh(sourceMesh) ||
            !IsResolvableMesh(currentMesh))
        {
            return false;
        }

        return TryResolveMembership(
            definition,
            sourceMesh.Faces.Count,
            currentMesh.Faces.Count,
            sourceFaceIndexByCurrentFace,
            out region);
    }

    /// <summary>
    /// Entry C: one W6 Area definition whose target source is a Brep plus the prepared complete result for
    /// the initial working Mesh. The merged #430 <see cref="BrepSourceEvaluationMap"/> is the accepted
    /// solve-local relation: it carries one source BrepFace index per current mesh face and one native
    /// source-surface (u,v) per current mesh vertex, and the two read-only arrays must match the current Mesh
    /// lengths exactly. Every face owner must be a real source face, and every vertex's (u,v) must reproduce
    /// that exact vertex on the original BrepFace that owns the incident current face (the per-actual-vertex
    /// chart of that face, never a global collapsed parameter). Any disagreement fails closed; no
    /// nearest/Project/Pull/centroid/majority/sampling or chart reconstruction is involved.
    /// </summary>
    internal static bool TryResolveInitialBrep(
        RegionDefinition definition,
        GeometryItemResult geometry,
        out ResolvedRegion region)
    {
        region = default;

        if (geometry is null ||
            geometry.Mesh is not { } currentMesh ||
            !IsResolvableMesh(currentMesh) ||
            geometry.SourceEvaluationMap is not { } sourceEvaluationMap ||
            geometry.DocumentSettings is not { } documentSettings ||
            !TryReadAreaBrep(definition, out var area, out var sourceBrep) ||
            !TryBuildSourceEvaluationChart(
                sourceBrep,
                currentMesh,
                sourceEvaluationMap,
                documentSettings.AbsoluteTolerance,
                out var sourceFaceByFace,
                out var sourceFaceByVertex,
                out var parameterByVertex))
        {
            return false;
        }

        if (HasTrimmedAreaConstraint(area))
        {
            return TryResolveTrimmedAreaMembership(
                area,
                sourceBrep,
                currentMesh,
                sourceFaceByFace,
                sourceFaceByVertex,
                parameterByVertex,
                documentSettings.AbsoluteTolerance,
                out region);
        }

        return TryResolveAreaMembership(
            area,
            sourceBrep.Faces.Count,
            currentMesh.Faces.Count,
            sourceEvaluationMap.SourceFaceIndexByMeshFace,
            out region);
    }

    /// <summary>
    /// Entry D: one W6 Area definition whose target source is a Brep plus one current/conformed Mesh and the
    /// explicit solve-local one-source-BrepFace-index-per-current-face relation. The relation is W7 input
    /// that future IP-07 owns deriving/preserving after a topology mutation; W7 validates only its shape and
    /// never derives, sorts, dedups, canonicalizes or persists it. The initial #430 sidecar's native (u,v)
    /// chart does not exist for a conformed topology, so this entry validates indices only, exactly like the
    /// Mesh conformed entry.
    /// </summary>
    internal static bool TryResolveConformedBrep(
        RegionDefinition definition,
        Mesh currentMesh,
        IReadOnlyList<int> sourceFaceIndexByCurrentFace,
        out ResolvedRegion region)
    {
        region = default;

        if (sourceFaceIndexByCurrentFace is null ||
            !TryReadAreaBrep(definition, out var area, out var sourceBrep) ||
            !IsResolvableMesh(currentMesh))
        {
            return false;
        }

        return TryResolveAreaMembership(
            area,
            sourceBrep.Faces.Count,
            currentMesh.Faces.Count,
            sourceFaceIndexByCurrentFace,
            out region);
    }

    /// <summary>
    /// IP-06 W5-R: the one bounded pre-conform consumer for a W5-mutated Brep Mesh. A current refined Mesh
    /// plus the independently emitted <see cref="W5RefinementBirth"/> is verified by
    /// <see cref="TryValidateW5FacetBirth"/> (original facet World/UV birth, one source BrepFace per current
    /// face, every original facet covered), then the existing membership cores run on the verified
    /// current-face-to-source-face relation: Whole-face Area uses the Area OR, Trimmed Area uses the existing
    /// W7 source loops (Crossed is allowed pre-conform) and Brep Boundary uses the existing native aligned
    /// edge core. The caller must keep using the legacy initial entries whenever W5 did not mutate topology
    /// (<c>passes == 0</c> or no birth).
    /// </summary>
    internal static bool TryResolveW5RefinedPreConform(
        RegionDefinition definition,
        GeometryItemResult originalPrepared,
        Mesh currentRefinedMesh,
        W5RefinementBirth birth,
        out ResolvedRegion region)
    {
        region = default;
        if (birth is null || birth.Passes <= 0 ||
            originalPrepared is null ||
            originalPrepared.Mesh is not { } originalMesh ||
            originalPrepared.SourceEvaluationMap is not { } originalMap ||
            originalPrepared.DocumentSettings is not { } settings ||
            birth.SourceUvByCurrentVertex is null ||
            !IsResolvableMesh(originalMesh) ||
            !IsResolvableMesh(currentRefinedMesh) ||
            !TryValidateW5FacetBirth(
                originalMesh, originalMap, currentRefinedMesh, birth, settings.AbsoluteTolerance))
        {
            return false;
        }

        if (definition.Mode == RegionDefinitionMode.Area)
        {
            if (!TryReadAreaBrep(definition, out var area, out var sourceBrep))
            {
                return false;
            }

            if (!HasTrimmedAreaConstraint(area))
            {
                return TryResolveAreaMembership(
                    area,
                    sourceBrep.Faces.Count,
                    currentRefinedMesh.Faces.Count,
                    birth.SourceFaceByCurrentFace,
                    out region);
            }

            if (!TryValidateConformedBrepBoundaryChart(
                    currentRefinedMesh,
                    birth.SourceFaceByCurrentFace,
                    birth.SourceUvByCurrentVertex,
                    out var sourceFaceByFace,
                    out var sourceFaceByVertex,
                    out var parameterByVertex))
            {
                return false;
            }

            return TryResolveTrimmedAreaMembership(
                area, sourceBrep, currentRefinedMesh, sourceFaceByFace, sourceFaceByVertex,
                parameterByVertex, settings.AbsoluteTolerance, out region);
        }

        if (definition.Mode == RegionDefinitionMode.Boundary)
        {
            if (!TryReadBoundaryBrep(definition, out var boundary, out var sourceBrep) ||
                !TryValidateConformedBrepBoundaryChart(
                    currentRefinedMesh,
                    birth.SourceFaceByCurrentFace,
                    birth.SourceUvByCurrentVertex,
                    out var sourceFaceByFace,
                    out var sourceFaceByVertex,
                    out var parameterByVertex))
            {
                return false;
            }

            return TryResolveBrepBoundaryCore(
                boundary, sourceBrep, currentRefinedMesh, sourceFaceByFace, sourceFaceByVertex,
                parameterByVertex, settings.AbsoluteTolerance, null, null, null, out region);
        }

        return false;
    }

    /// <summary>
    /// Independently proves the W5 source birth against the immutable original prepared Mesh + source map:
    /// complete lengths, exactly one original source BrepFace owner per current face, every original facet
    /// covered, and for every current FaceCorner <c>child World = sum(lambda) originalFacet World</c> and
    /// <c>child UV = sum(lambda) originalFacet source UV</c> against the frozen canonical parent barycentric.
    /// The W7 world-shortest quad diagonal is re-derived from the immutable mesh, so a forged parent or a
    /// padded old source map fails here rather than producing a current membership.
    /// </summary>
    private static bool TryValidateW5FacetBirth(
        Mesh originalMesh,
        BrepSourceEvaluationMap originalMap,
        Mesh currentMesh,
        W5RefinementBirth birth,
        double absoluteTolerance)
    {
        var currentFaceCount = currentMesh.Faces.Count;
        if (birth.OriginalFaceCount != originalMesh.Faces.Count ||
            birth.OriginalFaceByCurrentFace.Length != currentFaceCount ||
            birth.SourceFaceByCurrentFace.Length != currentFaceCount ||
            originalMap.SourceFaceIndexByMeshFace.Count != originalMesh.Faces.Count ||
            originalMap.SurfaceParameterByMeshVertex.Count != originalMesh.Vertices.Count ||
            birth.SourceUvByCurrentVertex is null ||
            birth.SourceUvByCurrentVertex.Length != currentMesh.Vertices.Count ||
            birth.LambdaFlatByCurrentFaceCorner.Length != checked(currentFaceCount * 4 * 4) ||
            birth.OriginalQuadDiagonalCornerByFace.Length != originalMesh.Faces.Count ||
            !double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0)
        {
            return false;
        }

        var covered = new bool[originalMesh.Faces.Count];
        for (var face = 0; face < currentFaceCount; face++)
        {
            var parent = birth.OriginalFaceByCurrentFace[face];
            if (parent < 0 || parent >= originalMesh.Faces.Count ||
                birth.SourceFaceByCurrentFace[face] != originalMap.SourceFaceIndexByMeshFace[parent])
            {
                return false;
            }

            covered[parent] = true;
            if (!TryBuildOriginalFacetChart(
                    originalMesh, originalMap, parent,
                    out var parentWorld, out var parentUv))
            {
                return false;
            }

            var actual = FaceActualCorners(currentMesh.Faces.GetFace(face));
            var cornerCount = parentWorld.Length;
            for (var corner = 0; corner < actual.Length; corner++)
            {
                if (!TryReadW5BirthLambda(birth, face, corner, cornerCount, out var lambda))
                {
                    return false;
                }

                var point = currentMesh.Vertices.Point3dAt(actual[corner]);
                var expectedWorld = W5BirthPoint(parentWorld, lambda);
                if (!IsFinitePoint(point) || point.DistanceTo(expectedWorld) > absoluteTolerance)
                {
                    return false;
                }

                var expectedUv = W5BirthPoint2d(parentUv, lambda);
                var givenUv = birth.SourceUvByCurrentVertex[actual[corner]];
                if (!WithinW5BirthUv(givenUv.X, expectedUv.X) ||
                    !WithinW5BirthUv(givenUv.Y, expectedUv.Y))
                {
                    return false;
                }
            }
        }

        for (var parent = 0; parent < covered.Length; parent++)
        {
            if (!covered[parent])
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryBuildOriginalFacetChart(
        Mesh originalMesh,
        BrepSourceEvaluationMap originalMap,
        int parentFace,
        out Point3d[] parentWorld,
        out Point2d[] parentUv)
    {
        parentWorld = Array.Empty<Point3d>();
        parentUv = Array.Empty<Point2d>();
        if (parentFace < 0 || parentFace >= originalMesh.Faces.Count)
        {
            return false;
        }

        var corners = FaceActualCorners(originalMesh.Faces.GetFace(parentFace));
        if (corners.Length is < 3 or > 4)
        {
            return false;
        }

        var world = new Point3d[corners.Length];
        var uv = new Point2d[corners.Length];
        for (var index = 0; index < corners.Length; index++)
        {
            var actual = corners[index];
            world[index] = originalMesh.Vertices.Point3dAt(actual);
            uv[index] = originalMap.SurfaceParameterByMeshVertex[actual];
            if (!IsFinitePoint(world[index]) || !double.IsFinite(uv[index].X) || !double.IsFinite(uv[index].Y))
            {
                return false;
            }
        }

        parentWorld = world;
        parentUv = uv;
        return true;
    }

    /// <summary>
    /// Reads and independently bounds one composed original-facet barycentric from the birth. The lambda
    /// must be finite, sum to one and stay inside the dimensionless convex envelope; a single forged
    /// component, a padded old facet or a wrong parent fails before any membership is published.
    /// </summary>
    private static bool TryReadW5BirthLambda(
        W5RefinementBirth birth,
        int face,
        int corner,
        int componentCount,
        out double[] lambda)
    {
        lambda = Array.Empty<double>();
        if (componentCount is < 3 or > 4)
        {
            return false;
        }

        var baseIndex = ((face * 4) + corner) * 4;
        if (baseIndex < 0 || baseIndex + componentCount > birth.LambdaFlatByCurrentFaceCorner.Length)
        {
            return false;
        }

        var values = new double[componentCount];
        var sum = 0.0;
        var scale = 0.0;
        for (var component = 0; component < componentCount; component++)
        {
            values[component] = birth.LambdaFlatByCurrentFaceCorner[baseIndex + component];
            if (!double.IsFinite(values[component]))
            {
                return false;
            }

            sum += values[component];
            scale += Math.Abs(values[component]);
        }

        // DL-5 (design §2.4.2 dimensionless lambda row): the W5 birth lambda is composed only from exact
        // rational subdivision weights and the exact seed lambdas, never from stored World points, so its
        // own error source is the finite composition rounding over birth.Passes passes. Envelope is the
        // composed gamma_k*scale; no storage term (delta_storage = 0) because the producer composes lambdas.
        var operationCount = (16.0 * birth.Passes) + 16.0;
        var operationProduct = operationCount * W5BirthUnitRoundoff;
        if (!double.IsFinite(operationProduct) || !(operationProduct < 1.0))
        {
            return false;
        }

        var envelope = operationProduct / (1.0 - operationProduct) * scale;
        if (!double.IsFinite(envelope) || !double.IsFinite(sum) || Math.Abs(sum - 1.0) > envelope)
        {
            return false;
        }

        for (var component = 0; component < componentCount; component++)
        {
            if (values[component] < -envelope || values[component] > 1.0 + envelope)
            {
                return false;
            }
        }

        lambda = values;
        return true;
    }

    private static Point3d W5BirthPoint(Point3d[] corners, double[] lambda)
    {
        var x = 0.0;
        var y = 0.0;
        var z = 0.0;
        for (var index = 0; index < lambda.Length; index++)
        {
            x += lambda[index] * corners[index].X;
            y += lambda[index] * corners[index].Y;
            z += lambda[index] * corners[index].Z;
        }

        return new Point3d(x, y, z);
    }

    private static Point2d W5BirthPoint2d(Point2d[] values, double[] lambda)
    {
        var x = 0.0;
        var y = 0.0;
        for (var index = 0; index < lambda.Length; index++)
        {
            x += lambda[index] * values[index].X;
            y += lambda[index] * values[index].Y;
        }

        return new Point2d(x, y);
    }

    /// <summary>
    /// The W5 source-UV birth bound is a dimensionless storage-roundoff envelope (never the owning World
    /// tolerance): the producer and this verifier evaluate the same composed barycentric over the same
    /// double source-UV chart, so only the composed floating-point rounding has to be absorbed.
    /// </summary>
    private static bool WithinW5BirthUv(double given, double expected)
    {
        var scale = 1.0 + Math.Abs(given) + Math.Abs(expected);
        return double.IsFinite(given) && double.IsFinite(expected) &&
            Math.Abs(given - expected) <= 4096.0 * W5BirthUnitRoundoff * scale;
    }

    private const double W5BirthUnitRoundoff = 2.2204460492503131e-16; // 2^-52

    /// <summary>
    /// Entry D': one W6 Area definition whose target source is a Brep plus the explicit solve-local
    /// source-face/UV continuity relation for a current/conformed Mesh. It is the trimmed-Area sibling of
    /// <see cref="TryResolveConformedBrep"/>: the one-source-BrepFace-per-current-face relation and one
    /// native (u,v) per current actual vertex are the only source-topology facts a conformed trimmed Area
    /// has after mutation. W7 validates them (shape, index range, finiteness, one chart owner per vertex,
    /// non-degenerate face chart) and, because this entry is consumed at the pre-displacement conform stage,
    /// proves the chart still reproduces each current actual vertex on its owning original source BrepFace
    /// within the owning world tolerance; it never derives, sorts, dedups, canonicalizes or persists them and
    /// never falls back to a whole-face classification. IP-07 stage B (boundary-conform) owns producing the
    /// relation; displacement is a later stage, so a post-displacement mesh is out of this entry's contract.
    /// </summary>
    internal static bool TryResolveConformedBrepTrimmedArea(
        RegionDefinition definition,
        Mesh currentMesh,
        IReadOnlyList<int> sourceFaceIndexByCurrentFace,
        IReadOnlyList<Point2d> sourceParameterByCurrentVertex,
        double absoluteTolerance,
        out ResolvedRegion region)
    {
        region = default;

        if (sourceFaceIndexByCurrentFace is null ||
            sourceParameterByCurrentVertex is null ||
            !TryReadAreaBrep(definition, out var area, out var sourceBrep) ||
            !IsResolvableMesh(currentMesh) ||
            !double.IsFinite(absoluteTolerance) ||
            absoluteTolerance <= 0.0 ||
            !TryValidateConformedBrepTrimmedChart(
                sourceBrep,
                currentMesh,
                sourceFaceIndexByCurrentFace,
                sourceParameterByCurrentVertex,
                absoluteTolerance,
                out var sourceFaceByFace,
                out var sourceFaceByVertex,
                out var parameterByVertex))
        {
            return false;
        }

        return TryResolveTrimmedAreaMembership(
            area,
            sourceBrep,
            currentMesh,
            sourceFaceByFace,
            sourceFaceByVertex,
            parameterByVertex,
            absoluteTolerance,
            out region);
    }

    /// <summary>
    /// POST-CONFORM CP1 overload for one same-solve W2 candidate. A supplied CP0 proof is validated before
    /// membership is considered; failure is final for this private candidate and never falls back to the
    /// strict analytic overload or the pre-conform W5-R route. The original overload above remains the
    /// unchanged strict analytic entry when no CP0 is supplied.
    /// </summary>
    internal static bool TryResolveConformedBrepTrimmedArea(
        RegionDefinition definition,
        Mesh currentMesh,
        IReadOnlyList<int> sourceFaceIndexByCurrentFace,
        IReadOnlyList<Point2d> sourceParameterByCurrentVertex,
        double absoluteTolerance,
        ConformedBrepCp0Proof cp0,
        out ResolvedRegion region)
    {
        region = default;
        if (cp0 is null ||
            !TryReadAreaBrep(definition, out var area, out var sourceBrep) ||
            !IsResolvableMesh(currentMesh) ||
            !double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0 ||
            !TryValidateConformedBrepBoundaryChart(
                currentMesh,
                sourceFaceIndexByCurrentFace,
                sourceParameterByCurrentVertex,
                out var sourceFaceByFace,
                out var sourceFaceByVertex,
                out var parameterByVertex) ||
            !ValidateCp0BirthRelations(
                sourceBrep,
                currentMesh,
                sourceFaceByFace,
                sourceFaceByVertex,
                parameterByVertex,
                absoluteTolerance,
                cp0))
        {
            return false;
        }

        return TryResolveConformedTrimmedAreaCp1(
            area,
            sourceBrep,
            currentMesh,
            sourceFaceByFace,
            sourceFaceByVertex,
            parameterByVertex,
            absoluteTolerance,
            cp0,
            out region);
    }

    /// <summary>
    /// The pure Brep-target membership core reachable without a native Brep read: it requires an Area
    /// definition whose target source is a Brep and then evaluates the shared source-face OR. It exists so
    /// the exact Brep whole-part membership slice is managed-testable exactly as the Mesh
    /// <see cref="TryResolveMembership"/> core is; the native initial-Brep entry above adds the #430 sidecar
    /// validation.
    /// </summary>
    internal static bool TryResolveBrepMembership(
        RegionDefinition definition,
        int sourceFaceCount,
        int currentFaceCount,
        IReadOnlyList<int>? sourceFaceIndexByCurrentFace,
        out ResolvedRegion region)
    {
        region = default;

        if (!TryReadAreaBrep(definition, out var area, out _))
        {
            return false;
        }

        return TryResolveAreaMembership(
            area, sourceFaceCount, currentFaceCount, sourceFaceIndexByCurrentFace, out region);
    }

    /// <summary>
    /// Entry C: one frozen W6 Boundary definition plus its initial prepared working Mesh. The working Mesh
    /// must be the exact #425 topology isomorph of the definition's Mesh
    /// <see cref="RegionBoundaryDefinition.TargetSource"/>, so the accepted W3 source relation is consumed by
    /// native index (a <see cref="RegionAcceptedRelationKind.MeshTopologyEdge"/> source edge directly; a
    /// <see cref="RegionAcceptedRelationKind.MeshWhole"/> binding through its accepted SpanAnchor face
    /// context) and the W4-B side witness is consumed unchanged. No W3 rematch, no rebuilt joined Curve, no
    /// W4 side re-selection, no nearest/projection/recovery.
    /// </summary>
    internal static bool TryResolveBoundaryMesh(
        RegionDefinition definition,
        Mesh currentWorkingMesh,
        double absoluteTolerance,
        out ResolvedRegion region)
    {
        region = default;

        if (!TryReadBoundaryMesh(definition, out var boundary, out var sourceMesh) ||
            !IsResolvableMesh(sourceMesh) ||
            !IsResolvableMesh(currentWorkingMesh) ||
            !IsExactTopologyIsomorph(sourceMesh, currentWorkingMesh) ||
            !TryDeriveBoundaryBarrierEdges(boundary, currentWorkingMesh, absoluteTolerance, out var barrierEdges))
        {
            return false;
        }

        return TryResolveBoundaryMeshCore(
            boundary, currentWorkingMesh, barrierEdges, absoluteTolerance, out region);
    }

    /// <summary>
    /// Entry D: one frozen W6 Boundary definition plus a current/conformed Mesh and the explicit solve-local
    /// source-barrier relation <paramref name="currentBarrierTopologyEdgeIndices"/>. That relation is the
    /// ordered current topology edge list that carries the accepted source boundary; it is a separate
    /// solve-local W7 input (future IP-07 owns deriving/preserving it after mutation) and W7 never persists,
    /// re-derives or re-matches it. Only shape, range, degree, valence and side consistency are validated,
    /// so a stale pre-conform index list fails closed rather than being treated as current.
    /// </summary>
    internal static bool TryResolveBoundaryMeshConformed(
        RegionDefinition definition,
        Mesh currentMesh,
        IReadOnlyList<int>? currentBarrierTopologyEdgeIndices,
        double absoluteTolerance,
        out ResolvedRegion region)
    {
        region = default;

        if (currentBarrierTopologyEdgeIndices is null ||
            !TryReadBoundaryMesh(definition, out var boundary, out _) ||
            !IsResolvableMesh(currentMesh))
        {
            return false;
        }

        return TryResolveBoundaryMeshCore(
            boundary, currentMesh, currentBarrierTopologyEdgeIndices, absoluteTolerance, out region);
    }

    /// <summary>
    /// Reads the Boundary arm of one W6 definition and applies the W6-only input rule: every ordered step
    /// must carry a non-null original Curve and bind by reference to the one
    /// <see cref="RegionBoundaryDefinition.TargetSource"/>, must be a supported Mesh Boundary W3 relation
    /// (<see cref="RegionAcceptedRelationKind.MeshTopologyEdge"/> / <see cref="RegionAcceptedRelationKind.MeshWhole"/>),
    /// and the W4-B side witness must not be Invalid. No external segment/resolution list is accepted.
    /// A Boundary definition over a non-Mesh target, a missing payload, an unsupported relation and an
    /// Invalid side all fail closed before any native Mesh call.
    /// </summary>
    private static bool TryReadBoundaryMesh(
        RegionDefinition definition,
        out RegionBoundaryDefinition boundary,
        out Mesh sourceMesh)
    {
        boundary = default;
        sourceMesh = null!;

        if (definition.Mode != RegionDefinitionMode.Boundary ||
            definition.Boundary is not { } payload ||
            payload.TargetSource is not Mesh mesh ||
            payload.SideWitness.Outcome == RegionBoundarySideOutcome.Invalid)
        {
            return false;
        }

        var steps = payload.ClosedSourceConstraint.Steps;
        if (steps.Count == 0)
        {
            return false;
        }

        foreach (var step in steps)
        {
            if (step.Segment is null || !ReferenceEquals(step.Relation.Source, payload.TargetSource))
            {
                return false;
            }

            switch (step.Relation.Kind)
            {
                case RegionAcceptedRelationKind.MeshTopologyEdge:
                case RegionAcceptedRelationKind.MeshWhole:
                    break;
                default:
                    return false;
            }
        }

        boundary = payload;
        sourceMesh = mesh;
        return true;
    }

    /// <summary>
    /// Derives the ordered current barrier topology edges from the frozen W6 steps alone. A
    /// <see cref="RegionAcceptedRelationKind.MeshTopologyEdge"/> step consumes its accepted source edge
    /// index directly; a <see cref="RegionAcceptedRelationKind.MeshWhole"/> step expands its real accepted
    /// polyline/line spans inside the accepted SpanAnchor owning-face context. A reused edge, a missing/
    /// ambiguous candidate or an out-of-range context fails closed; there is no first-match fallback.
    /// </summary>
    private static bool TryDeriveBoundaryBarrierEdges(
        RegionBoundaryDefinition boundary,
        Mesh mesh,
        double absoluteTolerance,
        out List<int> barrierEdges)
    {
        barrierEdges = new List<int>();
        RegionNativeGrounding.ValidateTolerance(absoluteTolerance);

        var consumed = new HashSet<int>();
        foreach (var step in boundary.ClosedSourceConstraint.Steps)
        {
            switch (step.Relation.Kind)
            {
                case RegionAcceptedRelationKind.MeshTopologyEdge:
                    if (!TryConsumeMeshEdge(mesh, step.Relation.SourceIndex, barrierEdges, consumed))
                    {
                        return false;
                    }

                    break;
                case RegionAcceptedRelationKind.MeshWhole:
                    if (!TryConsumeMeshWholeStep(mesh, step, absoluteTolerance, barrierEdges, consumed))
                    {
                        return false;
                    }

                    break;
                default:
                    return false;
            }
        }

        return barrierEdges.Count > 0;
    }

    /// <summary>
    /// Consumes one exact accepted W3 topology edge. Reusing the same edge twice is an inconsistency; the
    /// bounded rule mirrors <c>RegionBoundarySideSelector</c> and never re-matches by coordinates.
    /// </summary>
    private static bool TryConsumeMeshEdge(
        Mesh mesh, int edgeIndex, List<int> barrier, HashSet<int> consumed)
    {
        if (edgeIndex < 0 || edgeIndex >= mesh.TopologyEdges.Count || !consumed.Add(edgeIndex))
        {
            return false;
        }

        barrier.Add(edgeIndex);
        return true;
    }

    /// <summary>
    /// Expands one accepted MeshWhole binding into its real accepted polyline/line spans, then resolves
    /// exactly one finite topology edge inside the accepted SpanAnchor face context of each span. Candidate
    /// edges come only from that accepted face via <c>GetEdgesForFace</c>; the whole Mesh is never scanned
    /// and 0 or &gt;1 eligible candidates fail closed.
    /// </summary>
    private static bool TryConsumeMeshWholeStep(
        Mesh mesh,
        RegionBoundarySourceStep step,
        double tolerance,
        List<int> barrier,
        HashSet<int> consumed)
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
            if (edgeIndex < 0 || edgeIndex >= mesh.TopologyEdges.Count)
            {
                return false;
            }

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

    /// <summary>
    /// The one shared Boundary core over an ordered current barrier edge list. It applies the bounded
    /// selector rules (all-edge degree 2; valence 1 or 2 only; no mixed naked/manifold; reused or
    /// out-of-range edge fails),
    /// counts only barrier-incident bank components as sides, and assigns every
    /// current face a hard Inside/Outside bank relation. A non-separating loop leaves one bank, an ambiguous
    /// side fails, and a remote disconnected component is never a bank. The Mesh route is topology-aligned,
    /// so it emits zero Crossed faces and zero residual BoundaryComponents: the real Region contour survives
    /// in the frozen W6 source constraint plus the aligned topology edges and hard Inside/Outside transitions.
    /// </summary>
    private static bool TryResolveBoundaryMeshCore(
        RegionBoundaryDefinition boundary,
        Mesh mesh,
        IReadOnlyList<int> barrierEdges,
        double absoluteTolerance,
        out ResolvedRegion region)
    {
        region = default;
        RegionNativeGrounding.ValidateTolerance(absoluteTolerance);

        if (boundary.ClosedSourceConstraint.Steps.Count == 0 || barrierEdges.Count == 0)
        {
            return false;
        }

        var barrier = new int[barrierEdges.Count];
        var consumed = new HashSet<int>();
        var vertexDegree = new Dictionary<int, int>();
        for (var index = 0; index < barrierEdges.Count; index++)
        {
            var edge = barrierEdges[index];
            if (edge < 0 || edge >= mesh.TopologyEdges.Count || !consumed.Add(edge))
            {
                return false;
            }

            barrier[index] = edge;
            var pair = mesh.TopologyEdges.GetTopologyVertices(edge);
            Increment(vertexDegree, pair.I);
            Increment(vertexDegree, pair.J);
        }

        if (!AllDegreesAreTwo(vertexDegree))
        {
            return false;
        }

        var oneFaceEdges = 0;
        var twoFaceEdges = 0;
        foreach (var edge in barrier)
        {
            switch (mesh.TopologyEdges.GetConnectedFaces(edge)?.Length ?? 0)
            {
                case 1:
                    oneFaceEdges++;
                    break;
                case 2:
                    twoFaceEdges++;
                    break;
                default:
                    return false;
            }
        }

        if (oneFaceEdges > 0 && twoFaceEdges > 0)
        {
            return false;
        }

        var faceRoot = BuildMeshFaceComponents(mesh, new HashSet<int>(barrier));
        var incidentFaces = new List<int>();
        foreach (var edge in barrier)
        {
            foreach (var face in mesh.TopologyEdges.GetConnectedFaces(edge))
            {
                AddUnique(incidentFaces, face);
            }
        }

        var bankRoots = DistinctRoots(faceRoot, incidentFaces);

        int insideRoot;
        if (oneFaceEdges > 0)
        {
            if (bankRoots.Count != 1 || boundary.SideWitness.Outcome != RegionBoundarySideOutcome.UniqueSide)
            {
                return false;
            }

            insideRoot = bankRoots[0];
        }
        else
        {
            if (bankRoots.Count != 2 ||
                boundary.SideWitness.Outcome != RegionBoundarySideOutcome.Seeded ||
                boundary.SideWitness.Seed is not { } seed ||
                !TryResolveMeshBoundarySeedRoot(
                    mesh, seed, absoluteTolerance, faceRoot, bankRoots, out var seedRoot))
            {
                return false;
            }

            insideRoot = seedRoot;
        }

        var membership = new RegionMembership[mesh.Faces.Count];
        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            membership[face] = faceRoot[face] == insideRoot
                ? RegionMembership.Inside
                : RegionMembership.Outside;
        }

        region = new ResolvedRegion(membership, Array.Empty<RegionBoundaryComponent>());
        return true;
    }

    // ------------------------------------------------------------------ Brep Boundary row (#415 row 4)

    /// <summary>
    /// Entry E: one frozen W6 Boundary definition whose target source is a Brep plus the prepared complete
    /// result for the initial working Mesh. The merged #430 <see cref="BrepSourceEvaluationMap"/> is the
    /// accepted solve-local relation: one source BrepFace index per current mesh face plus one native
    /// source-surface (u,v) per current mesh vertex. It validates the exact map (lengths, in-range owners,
    /// per-actual-vertex chart reproduction on the same original BrepFace) and then consumes the frozen W6
    /// steps (original Curve + accepted BrepEdge/BrepFace/BrepFaceChain relation + Reversed) and the W4 side
    /// witness only: no W3 rematch, no rebuilt joined Curve, no W4 side re-selection, no nearest-Brep
    /// closest-point search, no Project/Pull, no UV sampling grid, no planar polygon engine and no tolerance
    /// inflation.
    /// </summary>
    internal static bool TryResolveInitialBrepBoundary(
        RegionDefinition definition,
        GeometryItemResult geometry,
        out ResolvedRegion region)
    {
        region = default;

        if (geometry is null ||
            geometry.Mesh is not { } currentMesh ||
            !IsResolvableMesh(currentMesh) ||
            geometry.SourceEvaluationMap is not { } sourceEvaluationMap ||
            geometry.DocumentSettings is not { } settings ||
            !TryReadBoundaryBrep(definition, out var boundary, out var sourceBrep) ||
            !TryBuildSourceEvaluationChart(
                sourceBrep,
                currentMesh,
                sourceEvaluationMap,
                settings.AbsoluteTolerance,
                out var sourceFaceByFace,
                out var sourceFaceByVertex,
                out var parameterByVertex))
        {
            return false;
        }

        return TryResolveBrepBoundaryCore(
            boundary,
            sourceBrep,
            currentMesh,
            sourceFaceByFace,
            sourceFaceByVertex,
            parameterByVertex,
            settings.AbsoluteTolerance,
            null,
            null,
            null,
            out region);
    }

    /// <summary>
    /// Entry F: one frozen W6 Boundary definition whose target source is a Brep plus a current/conformed Mesh
    /// and the explicit solve-local source-face/UV continuity relation owned by future IP-07. The relation is
    /// one source BrepFace index per current face plus one source-surface (u,v) per current actual vertex; it
    /// is consumed unchanged (shape, index-range, finiteness and one-chart-per-vertex are validated only) and
    /// never derived, sorted, deduped, canonicalized or persisted. The frozen original W6 source Brep is
    /// still available on the definition and is passed to the core so an accepted BrepEdge relation can be
    /// certified against the original source-face adjacency; it is used for original source-owner
    /// certification only, never to infer a curved source-surface match for a newly conformed facet point.
    /// A stale pre-conform relation fails closed.
    /// </summary>
    internal static bool TryResolveConformedBrepBoundary(
        RegionDefinition definition,
        Mesh currentMesh,
        IReadOnlyList<int> sourceFaceIndexByCurrentFace,
        IReadOnlyList<Point2d> sourceParameterByCurrentVertex,
        double absoluteTolerance,
        out ResolvedRegion region)
    {
        region = default;

        if (sourceFaceIndexByCurrentFace is null ||
            sourceParameterByCurrentVertex is null ||
            !TryReadBoundaryBrep(definition, out var boundary, out var sourceBrep) ||
            !IsResolvableMesh(currentMesh) ||
            !double.IsFinite(absoluteTolerance) ||
            absoluteTolerance <= 0.0 ||
            !TryValidateConformedBrepBoundaryChart(
                currentMesh,
                sourceFaceIndexByCurrentFace,
                sourceParameterByCurrentVertex,
                out var sourceFaceByFace,
                out var sourceFaceByVertex,
                out var parameterByVertex))
        {
            return false;
        }

        return TryResolveBrepBoundaryCore(
            boundary,
            sourceBrep,
            currentMesh,
            sourceFaceByFace,
            sourceFaceByVertex,
            parameterByVertex,
            absoluteTolerance,
            null,
            null,
            null,
            out region);
    }

    /// <summary>
    /// POST-CONFORM CP1 overload for one same-solve W2 candidate. CP0-proven W1 native path edges are
    /// injected into the existing Boundary aligned-edge/bank/SideWitness core. All other source segments
    /// still use the strict CurveLine route; invalid CP0 returns false without falling back to it.
    /// </summary>
    internal static bool TryResolveConformedBrepBoundary(
        RegionDefinition definition,
        Mesh currentMesh,
        IReadOnlyList<int> sourceFaceIndexByCurrentFace,
        IReadOnlyList<Point2d> sourceParameterByCurrentVertex,
        double absoluteTolerance,
        ConformedBrepCp0Proof cp0,
        out ResolvedRegion region)
    {
        region = default;
        if (cp0 is null ||
            !TryReadBoundaryBrep(definition, out var boundary, out var sourceBrep) ||
            !IsResolvableMesh(currentMesh) ||
            !double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0 ||
            !TryValidateConformedBrepBoundaryChart(
                currentMesh,
                sourceFaceIndexByCurrentFace,
                sourceParameterByCurrentVertex,
                out var sourceFaceByFace,
                out var sourceFaceByVertex,
                out var parameterByVertex) ||
            !ValidateCp0BirthRelations(
                sourceBrep,
                currentMesh,
                sourceFaceByFace,
                sourceFaceByVertex,
                parameterByVertex,
                absoluteTolerance,
                cp0) ||
            !TryPrepareCp1BoundaryAlignedEdges(
                boundary, sourceBrep, currentMesh, sourceFaceByFace, absoluteTolerance, cp0,
                out var cp1AlignedEdgesByStep,
                out var cp1AlignedH0EdgesByStep,
                out var cp1CertifiedSteps))
        {
            return false;
        }

        if (!TryResolveBrepBoundaryCore(
            boundary,
            sourceBrep,
            currentMesh,
            sourceFaceByFace,
            sourceFaceByVertex,
            parameterByVertex,
            absoluteTolerance,
            cp1AlignedEdgesByStep,
            cp1AlignedH0EdgesByStep,
            cp1CertifiedSteps,
            out var candidateRegion) ||
            candidateRegion.FaceMembership.Count != currentMesh.Faces.Count)
        {
            return false;
        }

        for (var face = 0; face < candidateRegion.FaceMembership.Count; face++)
        {
            if (candidateRegion.FaceMembership[face] == RegionMembership.Crossed)
            {
                return false;
            }
        }

        region = candidateRegion;
        return true;
    }

    private static bool TryPrepareCp1BoundaryAlignedEdges(
        RegionBoundaryDefinition boundary,
        Brep sourceBrep,
        Mesh mesh,
        int[] sourceFaceByFace,
        double absoluteTolerance,
        ConformedBrepCp0Proof cp0,
        out Dictionary<int, HashSet<int>> c2EdgesByStep,
        out Dictionary<int, HashSet<int>> h0EdgesByStep,
        out HashSet<int> certifiedSteps)
    {
        c2EdgesByStep = new Dictionary<int, HashSet<int>>();
        h0EdgesByStep = new Dictionary<int, HashSet<int>>();
        certifiedSteps = new HashSet<int>();
        if (!double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0 ||
            sourceFaceByFace.Length != mesh.Faces.Count)
        {
            return false;
        }

        var rangesByStep = new Dictionary<int, List<(double Low, double High)>>();
        var allClaimedEdges = new HashSet<int>();
        foreach (var path in cp0.NativePaths)
        {
            if (!path.IsBoundaryPath || path.BoundaryStepIndex < 0 ||
                path.BoundaryStepIndex >= boundary.ClosedSourceConstraint.Steps.Count ||
                path.ConstraintIndex != -1 || path.LoopIndex != -1 ||
                path.TopologyEdgeIndices.Length == 0 ||
                path.TopologyEdgeIndices.Length != path.SStarts.Length ||
                path.TopologyEdgeIndices.Length != path.SEnds.Length ||
                !double.IsFinite(path.SourceT0) || !double.IsFinite(path.SourceT1) ||
                path.SourceT0 == path.SourceT1 || !double.IsFinite(path.WorldBound) || path.WorldBound < 0.0)
            {
                return false;
            }

            var step = boundary.ClosedSourceConstraint.Steps[path.BoundaryStepIndex];
            var curve = step.Segment;
            if (curve is null || !curve.Domain.IncludesParameter(path.SourceT0) ||
                !curve.Domain.IncludesParameter(path.SourceT1))
            {
                return false;
            }

            var domain = curve.Domain;
            var directedStart = step.Reversed ? domain.T1 - path.SourceT0 : path.SourceT0 - domain.T0;
            var directedEnd = step.Reversed ? domain.T1 - path.SourceT1 : path.SourceT1 - domain.T0;
            var start = curve.PointAt(path.SourceT0);
            var end = curve.PointAt(path.SourceT1);
            if (!double.IsFinite(directedStart) || !double.IsFinite(directedEnd) ||
                !(directedEnd > directedStart) ||
                !IsFinitePoint(start) || !IsFinitePoint(end) ||
                start.DistanceTo(path.ChordStart) > path.WorldBound ||
                end.DistanceTo(path.ChordEnd) > path.WorldBound)
            {
                return false;
            }

            if (!rangesByStep.TryGetValue(path.BoundaryStepIndex, out var ranges))
            {
                ranges = new List<(double Low, double High)>();
                rangesByStep.Add(path.BoundaryStepIndex, ranges);
            }

            ranges.Add((directedStart, directedEnd));

            int? spanOwner = null;
            foreach (var edge in path.TopologyEdgeIndices)
            {
                if (edge < 0 || edge >= mesh.TopologyEdges.Count || !allClaimedEdges.Add(edge))
                {
                    return false;
                }

                var faces = mesh.TopologyEdges.GetConnectedFaces(edge);
                if (faces is null || faces.Length is < 1 or > 2)
                {
                    return false;
                }

                foreach (var face in faces)
                {
                    var ownership0 = ResolveBrepBoundaryFaceSpan(
                        boundary, sourceBrep, sourceFaceByFace, path.BoundaryStepIndex,
                        face, path.SourceT0, out var span0);
                    var ownership1 = ResolveBrepBoundaryFaceSpan(
                        boundary, sourceBrep, sourceFaceByFace, path.BoundaryStepIndex,
                        face, path.SourceT1, out var span1);
                    if (ownership0 != 1 || ownership1 != 1 || span0 != span1 ||
                        (spanOwner is not null && spanOwner.Value != span0))
                    {
                        return false;
                    }

                    spanOwner = span0;
                }

                if (!c2EdgesByStep.TryGetValue(path.BoundaryStepIndex, out var stepEdges))
                {
                    stepEdges = new HashSet<int>();
                    c2EdgesByStep.Add(path.BoundaryStepIndex, stepEdges);
                }

                if (!stepEdges.Add(edge))
                {
                    return false;
                }
            }
        }

        for (var stepIndex = 0; stepIndex < boundary.ClosedSourceConstraint.Steps.Count; stepIndex++)
        {
            var step = boundary.ClosedSourceConstraint.Steps[stepIndex];
            var curve = step.Segment;
            if (curve is null || !(curve.Domain.Length > 0.0))
            {
                return false;
            }

            var domain = curve.Domain;
            var stepLength = domain.Length;
            if (!rangesByStep.TryGetValue(stepIndex, out var ranges))
            {
                ranges = new List<(double Low, double High)>();
                rangesByStep.Add(stepIndex, ranges);
            }

            var h0Edges = new HashSet<int>();
            for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
            {
                // This edge already passed the C2 path and source-owner proofs for this same step. Skip only
                // that exact same-step alias; another step claiming it remains a contradictory owner.
                if (c2EdgesByStep.TryGetValue(stepIndex, out var sameStepC2Edges) &&
                    sameStepC2Edges.Contains(edgeIndex))
                {
                    continue;
                }

                var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
                double sourceStart;
                double sourceEnd;
                var aligned = TryGetQualifiedAlignedLine(
                    curve, domain, line, absoluteTolerance, out sourceStart, out sourceEnd);
                if (!aligned)
                {
                    using var intersections = Intersection.CurveLine(
                        curve, line, absoluteTolerance, absoluteTolerance);
                    if (intersections is null)
                    {
                        continue;
                    }

                    foreach (var intersection in intersections)
                    {
                        if (!intersection.IsOverlap ||
                            !TryGetQualifiedAlignedOverlap(
                                curve, domain, line, intersection, absoluteTolerance,
                                out sourceStart, out sourceEnd, out var coversWholeEdge) ||
                            !TryResolveBrepBoundaryOverlapOwner(
                                boundary, sourceBrep, sourceFaceByFace, mesh, edgeIndex,
                                stepIndex, curve, sourceStart, sourceEnd, absoluteTolerance))
                        {
                            continue;
                        }

                        if (!coversWholeEdge)
                        {
                            return false;
                        }

                        aligned = true;
                        break;
                    }
                }

                if (!aligned ||
                    !TryResolveBrepBoundaryOverlapOwner(
                        boundary, sourceBrep, sourceFaceByFace, mesh, edgeIndex,
                        stepIndex, curve, sourceStart, sourceEnd, absoluteTolerance))
                {
                    continue;
                }

                if (allClaimedEdges.Contains(edgeIndex))
                {
                    return false;
                }

                var edgeStart = line.From;
                var edgeEnd = line.To;
                var sourceStartPoint = curve.PointAt(sourceStart);
                var sourceEndPoint = curve.PointAt(sourceEnd);
                if (!IsFinitePoint(edgeStart) || !IsFinitePoint(edgeEnd) ||
                    !IsFinitePoint(sourceStartPoint) || !IsFinitePoint(sourceEndPoint))
                {
                    return false;
                }

                var directDelta = Math.Max(
                    edgeStart.DistanceTo(sourceStartPoint), edgeEnd.DistanceTo(sourceEndPoint));
                var reverseDelta = Math.Max(
                    edgeStart.DistanceTo(sourceEndPoint), edgeEnd.DistanceTo(sourceStartPoint));
                var delta = Math.Min(directDelta, reverseDelta);
                if (!double.IsFinite(delta) || delta > absoluteTolerance ||
                    !allClaimedEdges.Add(edgeIndex))
                {
                    return false;
                }

                var low = step.Reversed ? domain.T1 - sourceEnd : sourceStart - domain.T0;
                var high = step.Reversed ? domain.T1 - sourceStart : sourceEnd - domain.T0;
                if (!double.IsFinite(low) || !double.IsFinite(high) || !(high > low) ||
                    low < 0.0 || high > stepLength || !h0Edges.Add(edgeIndex))
                {
                    return false;
                }

                ranges.Add((low, high));
            }

            ranges.Sort((left, right) => left.Low.CompareTo(right.Low));
            var cursor = 0.0;
            foreach (var range in ranges)
            {
                if (!double.IsFinite(range.Low) || !double.IsFinite(range.High) ||
                    range.Low != cursor || !(range.High > range.Low))
                {
                    return false;
                }

                cursor = range.High;
            }

            if (cursor != stepLength)
            {
                return false;
            }

            if (!c2EdgesByStep.ContainsKey(stepIndex))
            {
                c2EdgesByStep.Add(stepIndex, new HashSet<int>());
            }

            h0EdgesByStep.Add(stepIndex, h0Edges);
            certifiedSteps.Add(stepIndex);
        }

        return certifiedSteps.Count == boundary.ClosedSourceConstraint.Steps.Count;
    }

    /// <summary>
    /// Reads the Boundary arm of one W6 definition and applies the W6-only input rule for a Brep target: the
    /// payload must bind a <see cref="Brep"/> <see cref="RegionBoundaryDefinition.TargetSource"/>, the side
    /// witness must not be Invalid, and every ordered step must carry a non-null original Curve that binds by
    /// reference to the one target and a supported Brep W3 relation
    /// (<see cref="RegionAcceptedRelationKind.BrepEdge"/> / <see cref="RegionAcceptedRelationKind.BrepFace"/> /
    /// <see cref="RegionAcceptedRelationKind.BrepFaceChain"/>). No external segment/resolution list is accepted.
    /// </summary>
    private static bool TryReadBoundaryBrep(
        RegionDefinition definition,
        out RegionBoundaryDefinition boundary,
        out Brep sourceBrep)
    {
        boundary = default;
        sourceBrep = null!;

        if (definition.Mode != RegionDefinitionMode.Boundary ||
            definition.Boundary is not { } payload ||
            payload.TargetSource is not Brep brep ||
            payload.SideWitness.Outcome == RegionBoundarySideOutcome.Invalid)
        {
            return false;
        }

        var steps = payload.ClosedSourceConstraint.Steps;
        if (steps.Count == 0)
        {
            return false;
        }

        foreach (var step in steps)
        {
            if (step.Segment is null || !ReferenceEquals(step.Relation.Source, payload.TargetSource))
            {
                return false;
            }

            switch (step.Relation.Kind)
            {
                case RegionAcceptedRelationKind.BrepEdge:
                case RegionAcceptedRelationKind.BrepFace:
                case RegionAcceptedRelationKind.BrepFaceChain:
                    break;
                default:
                    return false;
            }
        }

        boundary = payload;
        sourceBrep = brep;
        return true;
    }

    /// <summary>
    /// Validates the explicit solve-local source-face/UV continuity relation of a conformed Brep Boundary
    /// input. One source face index per current face and one finite (u,v) per current actual vertex are
    /// required, and one vertex may carry only one chart owner (a shared vertex is never collapsed to a
    /// topology-global parameter). A negative index or a count mismatch fails closed.
    /// </summary>
    private static bool TryValidateConformedBrepBoundaryChart(
        Mesh current,
        IReadOnlyList<int> sourceFaceIndexByCurrentFace,
        IReadOnlyList<Point2d> sourceParameterByCurrentVertex,
        out int[] sourceFaceByFace,
        out int[] sourceFaceByVertex,
        out Point2d[] parameterByVertex)
    {
        sourceFaceByFace = Array.Empty<int>();
        sourceFaceByVertex = Array.Empty<int>();
        parameterByVertex = Array.Empty<Point2d>();

        if (sourceFaceIndexByCurrentFace.Count != current.Faces.Count ||
            sourceParameterByCurrentVertex.Count != current.Vertices.Count)
        {
            return false;
        }

        var faceOwner = new int[current.Faces.Count];
        var vertexOwner = new int[current.Vertices.Count];
        Array.Fill(vertexOwner, -1);

        for (var face = 0; face < current.Faces.Count; face++)
        {
            var sourceFaceIndex = sourceFaceIndexByCurrentFace[face];
            if (sourceFaceIndex < 0)
            {
                return false;
            }

            faceOwner[face] = sourceFaceIndex;
            var meshFace = current.Faces.GetFace(face);
            if (!TryAssignVertexOwner(vertexOwner, meshFace.A, sourceFaceIndex) ||
                !TryAssignVertexOwner(vertexOwner, meshFace.B, sourceFaceIndex) ||
                !TryAssignVertexOwner(vertexOwner, meshFace.C, sourceFaceIndex) ||
                (meshFace.IsQuad && !TryAssignVertexOwner(vertexOwner, meshFace.D, sourceFaceIndex)))
            {
                return false;
            }
        }

        var parameters = new Point2d[current.Vertices.Count];
        for (var vertex = 0; vertex < current.Vertices.Count; vertex++)
        {
            if (vertexOwner[vertex] < 0)
            {
                return false;
            }

            var parameter = sourceParameterByCurrentVertex[vertex];
            if (!double.IsFinite(parameter.X) || !double.IsFinite(parameter.Y))
            {
                return false;
            }

            parameters[vertex] = parameter;
        }

        sourceFaceByFace = faceOwner;
        sourceFaceByVertex = vertexOwner;
        parameterByVertex = parameters;
        return true;
    }

    private const double Cp1UnitRoundoff = 1.1102230246251565e-16;

    private const double Cp1Gamma8 = (8.0 * Cp1UnitRoundoff) / (1.0 - (8.0 * Cp1UnitRoundoff));

    /// <summary>
    /// Proves the W2 FaceCorner birth against the immutable pre-C2 input. This bounded consumer currently
    /// admits only W5 NO_CHANGE: exact native mesh identity plus the original prepared source map establishes
    /// the first-level identity composition. A W5-mutated input without an independently emitted and checked
    /// LambdaW5 birth fails here; CP1 never treats W2's current-input ParentFacet as an IP-01 facet index.
    /// </summary>
    private static bool ValidateCp0BirthRelations(
        Brep sourceBrep,
        Mesh currentMesh,
        int[] sourceFaceByCurrentFace,
        int[] sourceFaceByCurrentVertex,
        Point2d[] sourceUvByCurrentVertex,
        double absoluteTolerance,
        ConformedBrepCp0Proof cp0)
    {
        var preConform = cp0.PreConformMesh;
        var prepared = cp0.OriginalPreparedMesh;
        if (!IsResolvableMesh(preConform) ||
            !IsResolvableMesh(prepared) ||
            cp0.PreConformSourceFaceByFace.Length != preConform.Faces.Count ||
            cp0.PreConformSourceUvByVertex.Length != preConform.Vertices.Count ||
            cp0.FaceSlotByCurrentFace.Length != currentMesh.Faces.Count ||
            cp0.ParentFacetByCurrentFace.Length != currentMesh.Faces.Count ||
            cp0.ActualCornersByCurrentFace.Length != currentMesh.Faces.Count ||
            cp0.TopologyCornersByCurrentFace.Length != currentMesh.Faces.Count ||
            !TryBuildSourceEvaluationChart(
                sourceBrep,
                prepared,
                cp0.OriginalPreparedSourceMap,
                absoluteTolerance,
                out var preparedFaceOwner,
                out var preparedVertexOwner,
                out var preparedUv))
        {
            return false;
        }

        if (cp0.W5Birth is null)
        {
            // W5 NO_CHANGE identity: the pre-conform input is the immutable prepared input, so the first
            // level birth is the exact native isomorph plus the original #430 chart equality.
            if (!IsExactTopologyIsomorph(prepared, preConform) ||
                preparedFaceOwner.Length != cp0.PreConformSourceFaceByFace.Length ||
                preparedUv.Length != cp0.PreConformSourceUvByVertex.Length)
            {
                return false;
            }

            for (var face = 0; face < preparedFaceOwner.Length; face++)
            {
                if (preparedFaceOwner[face] != cp0.PreConformSourceFaceByFace[face])
                {
                    return false;
                }
            }

            for (var vertex = 0; vertex < preparedUv.Length; vertex++)
            {
                if (preparedVertexOwner[vertex] < 0 ||
                    preparedVertexOwner[vertex] >= sourceBrep.Faces.Count ||
                    preparedUv[vertex] != cp0.PreConformSourceUvByVertex[vertex])
                {
                    return false;
                }
            }
        }
        else if (!ValidateCp1W5PreConformChart(
                     prepared, preparedFaceOwner, preparedUv, preConform, cp0, absoluteTolerance))
        {
            return false;
        }

        var preConformFaceUsed = new bool[preConform.Faces.Count];
        var parentFaceByCurrentFace = Enumerable.Repeat(-1, currentMesh.Faces.Count).ToArray();
        var parentOrdinalByCurrentFace = Enumerable.Repeat(-1, currentMesh.Faces.Count).ToArray();
        var childrenByParentFacet = new Dictionary<int, List<(int Face, Cp1CornerBirth[] Corners)>>();
        var untouchedQuadParents = new HashSet<int>();
        for (var face = 0; face < currentMesh.Faces.Count; face++)
        {
            var nativeFace = currentMesh.Faces.GetFace(face);
            var actual = FaceActualCorners(nativeFace);
            var topology = new int[actual.Length];
            if (cp0.FaceSlotByCurrentFace[face] != face ||
                !SameIntSequence(actual, cp0.ActualCornersByCurrentFace[face]) ||
                cp0.TopologyCornersByCurrentFace[face].Length != actual.Length)
            {
                return false;
            }

            for (var corner = 0; corner < actual.Length; corner++)
            {
                topology[corner] = currentMesh.TopologyVertices.TopologyVertexIndex(actual[corner]);
                if (topology[corner] < 0 || topology[corner] != cp0.TopologyCornersByCurrentFace[face][corner])
                {
                    return false;
                }
            }

            var parentFacet = cp0.ParentFacetByCurrentFace[face];
            if (parentFacet >= 0 && nativeFace.IsTriangle)
            {
                if (!TryDecodeCp1ParentFacet(
                        preConform,
                        parentFacet,
                        sourceFaceByCurrentFace[face],
                        cp0.PreConformSourceFaceByFace,
                        out var parentFace,
                        out var facetOrdinal,
                        out _, out _, out _))
                {
                    return false;
                }

                if (!ValidateCp1TriangleFaceCornerBirth(
                        preConform,
                        currentMesh,
                        face,
                        parentFacet,
                        sourceFaceByCurrentFace[face],
                        cp0.PreConformSourceFaceByFace,
                        cp0.PreConformSourceUvByVertex,
                        sourceFaceByCurrentVertex,
                        sourceUvByCurrentVertex,
                        absoluteTolerance,
                        out var verifiedParentFace,
                        out var verifiedFacetOrdinal,
                        out var cornerLambdas) ||
                    verifiedParentFace != parentFace || verifiedFacetOrdinal != facetOrdinal)
                {
                    return false;
                }

                preConformFaceUsed[parentFace] = true;
                parentFaceByCurrentFace[face] = parentFace;
                parentOrdinalByCurrentFace[face] = facetOrdinal;
                if (!childrenByParentFacet.TryGetValue(parentFacet, out var children))
                {
                    children = new List<(int Face, Cp1CornerBirth[] Corners)>();
                    childrenByParentFacet.Add(parentFacet, children);
                }

                children.Add((face, cornerLambdas));
            }
            else if (parentFacet == -1 && nativeFace.IsQuad)
            {
                if (!ValidateCp1UntouchedQuadBirth(
                        preConform,
                        currentMesh,
                        face,
                        sourceFaceByCurrentFace[face],
                        cp0.PreConformSourceFaceByFace,
                        cp0.PreConformSourceUvByVertex,
                        sourceFaceByCurrentVertex,
                        sourceUvByCurrentVertex,
                        out var untouchedParent))
                {
                    return false;
                }

                preConformFaceUsed[untouchedParent] = true;
                parentFaceByCurrentFace[face] = untouchedParent;
                untouchedQuadParents.Add(untouchedParent);
            }
            else
            {
                // In particular, a negative ParentFacet on a Triangle and a fabricated triangular
                // ParentFacet on an untouched Quad are not repairable by the analytic path.
                return false;
            }
        }

        for (var face = 0; face < preConformFaceUsed.Length; face++)
        {
            if (!preConformFaceUsed[face])
            {
                // Every source face/shell/Ngon face must remain represented; no unrelated shell or hole may
                // disappear while the same-solve W2 candidate is being consumed.
                return false;
            }
        }

        if (!TryValidateCp1FacetCoverage(
                preConform,
                currentMesh,
                sourceFaceByCurrentFace,
                parentFaceByCurrentFace,
                parentOrdinalByCurrentFace,
                cp0.PreConformSourceFaceByFace,
                childrenByParentFacet,
                untouchedQuadParents) ||
            !TryValidateCp1UntouchedQuadNativeRelation(
                preConform,
                currentMesh,
                sourceFaceByCurrentFace,
                parentFaceByCurrentFace,
                parentOrdinalByCurrentFace,
                cp0.PreConformSourceFaceByFace,
                untouchedQuadParents))
        {
            return false;
        }

        for (var topologyVertex = 0; topologyVertex < currentMesh.TopologyVertices.Count; topologyVertex++)
        {
            var actualVertices = currentMesh.TopologyVertices.MeshVertexIndices(topologyVertex);
            if (actualVertices is null || actualVertices.Length == 0)
            {
                return false;
            }

            foreach (var actual in actualVertices)
            {
                if (actual < 0 || actual >= currentMesh.Vertices.Count ||
                    currentMesh.TopologyVertices.TopologyVertexIndex(actual) != topologyVertex)
                {
                    return false;
                }
            }
        }

        var seenEdges = new HashSet<int>();
        foreach (var path in cp0.NativePaths)
        {
            if (path is null ||
                path.SourceFaceIndex < 0 || path.SourceFaceIndex >= sourceBrep.Faces.Count ||
                path.ParentFacetIndex < 0 ||
                path.TopologyEdgeIndices.Length == 0 ||
                path.TopologyEdgeIndices.Length != path.SStarts.Length ||
                path.TopologyEdgeIndices.Length != path.SEnds.Length ||
                !double.IsFinite(path.WorldBound) || path.WorldBound < 0.0 ||
                !IsFinitePoint(path.ChordStart) || !IsFinitePoint(path.ChordEnd) ||
                !double.IsFinite(path.SourceT0) || !double.IsFinite(path.SourceT1) ||
                path.SourceT0 == path.SourceT1)
            {
                return false;
            }

            if (!TryDecodeCp1ParentFacet(
                    preConform,
                    path.ParentFacetIndex,
                    path.SourceFaceIndex,
                    cp0.PreConformSourceFaceByFace,
                    out var pathParentFace,
                    out _, out _, out _, out _) ||
                !preConformFaceUsed[pathParentFace])
            {
                return false;
            }

            var previousS = 0.0;
            var maximumDelta = 0.0;
            var sEnvelope = UnitParameterEnvelope();
            for (var index = 0; index < path.TopologyEdgeIndices.Length; index++)
            {
                var edge = path.TopologyEdgeIndices[index];
                var s0 = path.SStarts[index];
                var s1 = path.SEnds[index];
                if (edge < 0 || edge >= currentMesh.TopologyEdges.Count ||
                    !seenEdges.Add(edge) ||
                    !double.IsFinite(s0) || !double.IsFinite(s1) ||
                    Math.Abs(s0 - previousS) > sEnvelope || !(s1 > s0) || s1 > 1.0)
                {
                    return false;
                }

                var incidentFaces = currentMesh.TopologyEdges.GetConnectedFaces(edge);
                if (incidentFaces is null || incidentFaces.Length is < 1 or > 2)
                {
                    return false;
                }

                var pair = currentMesh.TopologyEdges.GetTopologyVertices(edge);
                var firstActuals = currentMesh.TopologyVertices.MeshVertexIndices(pair.I);
                var secondActuals = currentMesh.TopologyVertices.MeshVertexIndices(pair.J);
                if (firstActuals is null || firstActuals.Length == 0 ||
                    secondActuals is null || secondActuals.Length == 0)
                {
                    return false;
                }
                var firstPoint = TopologyVertexPoint(currentMesh, pair.I);
                var secondPoint = TopologyVertexPoint(currentMesh, pair.J);
                var firstSPoint = PointAtChord(path, s0);
                var secondSPoint = PointAtChord(path, s1);
                var firstEndPoint = PointAtChord(path, s1);
                var secondEndPoint = PointAtChord(path, s0);
                var alignedForward = firstPoint.DistanceTo(firstSPoint) < firstPoint.DistanceTo(firstEndPoint) &&
                    secondPoint.DistanceTo(secondSPoint) <= secondPoint.DistanceTo(secondEndPoint);
                var alignedReverse = firstPoint.DistanceTo(firstEndPoint) < firstPoint.DistanceTo(firstSPoint) &&
                    secondPoint.DistanceTo(firstSPoint) < secondPoint.DistanceTo(secondSPoint);
                if (alignedForward == alignedReverse)
                {
                    return false;
                }

                var expectedAtFirst = alignedForward ? firstSPoint : firstEndPoint;
                var expectedAtSecond = alignedForward ? secondSPoint : secondEndPoint;
                maximumDelta = Math.Max(maximumDelta, firstPoint.DistanceTo(expectedAtFirst));
                maximumDelta = Math.Max(maximumDelta, secondPoint.DistanceTo(expectedAtSecond));
                foreach (var face in incidentFaces)
                {
                    if (face < 0 || face >= currentMesh.Faces.Count ||
                        sourceFaceByCurrentFace[face] != path.SourceFaceIndex ||
                        cp0.ParentFacetByCurrentFace[face] != path.ParentFacetIndex)
                    {
                        return false;
                    }

                    foreach (var actual in FaceActualCorners(currentMesh.Faces.GetFace(face)))
                    {
                        var topologyVertex = currentMesh.TopologyVertices.TopologyVertexIndex(actual);
                        if ((topologyVertex == pair.I && Array.IndexOf(firstActuals, actual) < 0) ||
                            (topologyVertex == pair.J && Array.IndexOf(secondActuals, actual) < 0))
                        {
                            return false;
                        }

                        if (topologyVertex == pair.I)
                        {
                            maximumDelta = Math.Max(maximumDelta,
                                currentMesh.Vertices.Point3dAt(actual).DistanceTo(expectedAtFirst));
                        }
                        else if (topologyVertex == pair.J)
                        {
                            maximumDelta = Math.Max(maximumDelta,
                                currentMesh.Vertices.Point3dAt(actual).DistanceTo(expectedAtSecond));
                        }
                    }
                }

                previousS = s1;
            }

            if (Math.Abs(previousS - 1.0) > sEnvelope ||
                !double.IsFinite(maximumDelta) ||
                path.WorldBound + maximumDelta > absoluteTolerance)
            {
                return false;
            }

            foreach (var edge in path.TopologyEdgeIndices)
            {
                var pair = currentMesh.TopologyEdges.GetTopologyVertices(edge);
                var first = TopologyVertexPoint(currentMesh, pair.I);
                var second = TopologyVertexPoint(currentMesh, pair.J);
                for (var other = 0; other < currentMesh.TopologyEdges.Count; other++)
                {
                    if (other == edge || currentMesh.TopologyEdges.GetConnectedFaces(other)?.Length != 1)
                    {
                        continue;
                    }

                    var otherPair = currentMesh.TopologyEdges.GetTopologyVertices(other);
                    var otherFirst = TopologyVertexPoint(currentMesh, otherPair.I);
                    var otherSecond = TopologyVertexPoint(currentMesh, otherPair.J);
                    var coincident =
                        (first.DistanceTo(otherFirst) <= absoluteTolerance && second.DistanceTo(otherSecond) <= absoluteTolerance) ||
                        (first.DistanceTo(otherSecond) <= absoluteTolerance && second.DistanceTo(otherFirst) <= absoluteTolerance);
                    if (coincident)
                    {
                        return false;
                    }
                }
            }
        }

        if (cp0.W5Birth is not null &&
            !ValidateCp1W5OriginalBirth(
                prepared, preparedFaceOwner, preparedUv, preConform, currentMesh,
                sourceFaceByCurrentFace, sourceUvByCurrentVertex, cp0, absoluteTolerance))
        {
            return false;
        }

        return true;
    }

    /// <summary>
    /// W5-changed first-level proof: independently re-verifies the emitted W5 refinement birth against the
    /// immutable original prepared Mesh + #430 map, then proves the supplied pre-conform chart is exactly
    /// that birth's chart (one original source BrepFace owner and one source UV per pre-conform element).
    /// </summary>
    private static bool ValidateCp1W5PreConformChart(
        Mesh prepared,
        int[] preparedFaceOwner,
        Point2d[] preparedUv,
        Mesh preConform,
        ConformedBrepCp0Proof cp0,
        double absoluteTolerance)
    {
        if (cp0.W5Birth is not { } birth ||
            birth.SourceUvByCurrentVertex is null ||
            birth.OriginalFaceByCurrentFace.Length != preConform.Faces.Count ||
            birth.SourceFaceByCurrentFace.Length != preConform.Faces.Count ||
            birth.SourceUvByCurrentVertex.Length != preConform.Vertices.Count ||
            !TryValidateW5FacetBirth(
                prepared, cp0.OriginalPreparedSourceMap, preConform, birth, absoluteTolerance))
        {
            return false;
        }

        if (cp0.PreConformSourceFaceByFace.Length != birth.SourceFaceByCurrentFace.Length ||
            cp0.PreConformSourceUvByVertex.Length != birth.SourceUvByCurrentVertex.Length)
        {
            return false;
        }

        for (var face = 0; face < preConform.Faces.Count; face++)
        {
            var originalFace = birth.OriginalFaceByCurrentFace[face];
            if (originalFace < 0 || originalFace >= preparedFaceOwner.Length ||
                cp0.PreConformSourceFaceByFace[face] != birth.SourceFaceByCurrentFace[face] ||
                preparedFaceOwner[originalFace] != cp0.PreConformSourceFaceByFace[face])
            {
                return false;
            }
        }

        for (var vertex = 0; vertex < preConform.Vertices.Count; vertex++)
        {
            if (cp0.PreConformSourceUvByVertex[vertex] != birth.SourceUvByCurrentVertex[vertex])
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// W5-changed CP1 composition: for every current W2 corner, composes its pre-conform physical-facet
    /// barycentric with the frozen W5 first-level barycentric of that pre-conform facet corner and verifies
    /// the composed original-facet World and source-UV birth. A W2-local ParentFacet is decoded only against
    /// the W5-refined pre-conform topology; it is never treated as an original IP-01 facet id.
    /// </summary>
    private static bool ValidateCp1W5OriginalBirth(
        Mesh prepared,
        int[] preparedFaceOwner,
        Point2d[] preparedUv,
        Mesh preConform,
        Mesh currentMesh,
        int[] sourceFaceByCurrentFace,
        Point2d[] sourceUvByCurrentVertex,
        ConformedBrepCp0Proof cp0,
        double absoluteTolerance)
    {
        if (cp0.W5Birth is not { } birth)
        {
            return false;
        }

        for (var face = 0; face < currentMesh.Faces.Count; face++)
        {
            var nativeFace = currentMesh.Faces.GetFace(face);
            var actual = FaceActualCorners(nativeFace);
            var parentFacet = cp0.ParentFacetByCurrentFace[face];
            if (parentFacet >= 0)
            {
                if (!nativeFace.IsTriangle)
                {
                    return false;
                }

                var preConformFace = parentFacet / 2;
                var facetOrdinal = parentFacet % 2;
                if (preConformFace < 0 || preConformFace >= preConform.Faces.Count)
                {
                    return false;
                }

                var physical = ParentPhysicalTriangles(preConform, preConform.Faces.GetFace(preConformFace));
                if (facetOrdinal < 0 || facetOrdinal >= physical.Count)
                {
                    return false;
                }

                var triangle = physical[facetOrdinal];
                if (!TryValidateW5ComposedTriangleBirth(
                        prepared, preparedFaceOwner, preparedUv, preConform, currentMesh, birth,
                        preConformFace, new[] { triangle.A, triangle.B, triangle.C }, actual,
                        sourceFaceByCurrentFace[face], sourceUvByCurrentVertex, cp0.OriginalPreparedSourceMap,
                        absoluteTolerance))
                {
                    return false;
                }
            }
            else if (nativeFace.IsQuad)
            {
                var matches = 0;
                var matchedParentFace = -1;
                for (var candidate = 0; candidate < preConform.Faces.Count; candidate++)
                {
                    var candidateFace = preConform.Faces.GetFace(candidate);
                    if (!candidateFace.IsQuad ||
                        cp0.PreConformSourceFaceByFace[candidate] != sourceFaceByCurrentFace[face] ||
                        !SameIntSequence(actual, FaceActualCorners(candidateFace)))
                    {
                        continue;
                    }

                    matches++;
                    matchedParentFace = candidate;
                }

                if (matches != 1 ||
                    !TryValidateW5UntouchedQuadBirth(
                        prepared, preparedFaceOwner, preparedUv, preConform, birth, matchedParentFace,
                        actual, sourceFaceByCurrentFace[face], sourceUvByCurrentVertex,
                        cp0.OriginalPreparedSourceMap, absoluteTolerance))
                {
                    return false;
                }
            }
            else
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryValidateW5ComposedTriangleBirth(
        Mesh prepared,
        int[] preparedFaceOwner,
        Point2d[] preparedUv,
        Mesh preConform,
        Mesh currentMesh,
        W5RefinementBirth birth,
        int preConformFace,
        int[] triangleActual,
        int[] currentCorners,
        int sourceFaceIndex,
        Point2d[] sourceUvByCurrentVertex,
        BrepSourceEvaluationMap originalMap,
        double absoluteTolerance)
    {
        if (triangleActual.Length != 3 || currentCorners.Length != 3 ||
            !TryBuildW5OriginalFacetChart(
                prepared, preparedUv, preConform, birth, preConformFace, sourceFaceIndex, originalMap,
                out var originalWorld, out var originalUv))
        {
            return false;
        }

        var preConformFaceCorners = FaceActualCorners(preConform.Faces.GetFace(preConformFace));
        var componentCount = originalWorld.Length;
        var preConformLambdas = new double[3][];
        for (var corner = 0; corner < 3; corner++)
        {
            var ordinal = Array.IndexOf(preConformFaceCorners, triangleActual[corner]);
            if (ordinal < 0 ||
                !TryReadW5BirthLambda(birth, preConformFace, ordinal, componentCount, out preConformLambdas[corner]))
            {
                return false;
            }
        }

        for (var corner = 0; corner < 3; corner++)
        {
            var point = currentMesh.Vertices.Point3dAt(currentCorners[corner]);
            if (!TryFacetBarycentric(
                    preConform.Vertices.Point3dAt(triangleActual[0]),
                    preConform.Vertices.Point3dAt(triangleActual[1]),
                    preConform.Vertices.Point3dAt(triangleActual[2]),
                    point,
                    out var lambdaA, out var lambdaB, out var lambdaC, out _))
            {
                return false;
            }

            var composed = new double[componentCount];
            for (var component = 0; component < componentCount; component++)
            {
                composed[component] =
                    (lambdaA * preConformLambdas[0][component]) +
                    (lambdaB * preConformLambdas[1][component]) +
                    (lambdaC * preConformLambdas[2][component]);
            }

            if (!ValidateW5ComposedCorner(
                    originalWorld, originalUv, composed, point,
                    sourceUvByCurrentVertex[currentCorners[corner]], absoluteTolerance))
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryValidateW5UntouchedQuadBirth(
        Mesh prepared,
        int[] preparedFaceOwner,
        Point2d[] preparedUv,
        Mesh preConform,
        W5RefinementBirth birth,
        int preConformFace,
        int[] currentCorners,
        int sourceFaceIndex,
        Point2d[] sourceUvByCurrentVertex,
        BrepSourceEvaluationMap originalMap,
        double absoluteTolerance)
    {
        if (currentCorners.Length != 4 ||
            !TryBuildW5OriginalFacetChart(
                prepared, preparedUv, preConform, birth, preConformFace, sourceFaceIndex, originalMap,
                out var originalWorld, out var originalUv))
        {
            return false;
        }

        var componentCount = originalWorld.Length;
        for (var corner = 0; corner < 4; corner++)
        {
            if (!TryReadW5BirthLambda(birth, preConformFace, corner, componentCount, out var lambda) ||
                !ValidateW5ComposedCorner(
                    originalWorld, originalUv, lambda, preConform.Vertices.Point3dAt(currentCorners[corner]),
                    sourceUvByCurrentVertex[currentCorners[corner]], absoluteTolerance))
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryBuildW5OriginalFacetChart(
        Mesh prepared,
        Point2d[] preparedUv,
        Mesh preConform,
        W5RefinementBirth birth,
        int preConformFace,
        int sourceFaceIndex,
        BrepSourceEvaluationMap originalMap,
        out Point3d[] originalWorld,
        out Point2d[] originalUv)
    {
        originalWorld = Array.Empty<Point3d>();
        originalUv = Array.Empty<Point2d>();
        if (preConformFace < 0 || preConformFace >= preConform.Faces.Count ||
            birth.OriginalFaceByCurrentFace.Length != preConform.Faces.Count ||
            originalMap is null)
        {
            return false;
        }

        var originalFace = birth.OriginalFaceByCurrentFace[preConformFace];
        if (originalFace < 0 || originalFace >= prepared.Faces.Count ||
            originalMap.SourceFaceIndexByMeshFace.Count != prepared.Faces.Count ||
            originalMap.SourceFaceIndexByMeshFace[originalFace] != sourceFaceIndex ||
            !TryBuildOriginalFacetChart(prepared, originalMap, originalFace, out originalWorld, out originalUv))
        {
            return false;
        }

        var originalCorners = FaceActualCorners(prepared.Faces.GetFace(originalFace));
        for (var corner = 0; corner < originalCorners.Length; corner++)
        {
            if (originalUv[corner] != preparedUv[originalCorners[corner]])
            {
                return false;
            }
        }

        return true;
    }

    private static bool ValidateW5ComposedCorner(
        Point3d[] originalWorld,
        Point2d[] originalUv,
        double[] lambda,
        Point3d currentPoint,
        Point2d currentUv,
        double absoluteTolerance)
    {
        if (lambda.Length != originalWorld.Length || lambda.Length != originalUv.Length ||
            !IsFinitePoint(currentPoint))
        {
            return false;
        }

        var expectedWorld = W5BirthPoint(originalWorld, lambda);
        if (!IsFinitePoint(expectedWorld) || currentPoint.DistanceTo(expectedWorld) > absoluteTolerance)
        {
            return false;
        }

        var expectedUv = W5BirthPoint2d(originalUv, lambda);
        return WithinW5BirthUv(currentUv.X, expectedUv.X) && WithinW5BirthUv(currentUv.Y, expectedUv.Y);
    }

    private static int[] FaceActualCorners(MeshFace face) => face.IsQuad
        ? new[] { face.A, face.B, face.C, face.D }
        : new[] { face.A, face.B, face.C };

    private static Point3d PointAtChord(ConformedBrepCp0NativePath path, double s) =>
        new(
            path.ChordStart.X + (s * (path.ChordEnd.X - path.ChordStart.X)),
            path.ChordStart.Y + (s * (path.ChordEnd.Y - path.ChordStart.Y)),
            path.ChordStart.Z + (s * (path.ChordEnd.Z - path.ChordStart.Z)));

    /// <summary>
    /// One certified CP1 corner: the dimensionless barycentric lambda plus the same projected chart's
    /// (gradientSum, storageDelta) pair. The pair is threaded once per corner so the composite
    /// lambda/sign envelope E = Cp1Gamma8*scale + gradientSum*storageDelta is not mirrored per predicate.
    /// </summary>
    private readonly struct Cp1CornerBirth
    {
        internal Cp1CornerBirth(double[] lambda, double gradientSum, double storageDelta)
        {
            Lambda = lambda;
            GradientSum = gradientSum;
            StorageDelta = storageDelta;
        }

        internal double[] Lambda { get; }

        internal double GradientSum { get; }

        internal double StorageDelta { get; }
    }

    private static bool ValidateCp1TriangleFaceCornerBirth(
        Mesh preConform,
        Mesh current,
        int currentFaceIndex,
        int parentFacetIndex,
        int sourceFaceIndex,
        int[] preConformSourceFaceByFace,
        Point2d[] preConformSourceUvByVertex,
        int[] sourceFaceByCurrentVertex,
        Point2d[] sourceUvByCurrentVertex,
        double absoluteTolerance,
        out int parentFaceIndex,
        out int facetOrdinal,
        out Cp1CornerBirth[] cornerLambdas)
    {
        parentFaceIndex = -1;
        facetOrdinal = -1;
        cornerLambdas = Array.Empty<Cp1CornerBirth>();
        if (!TryDecodeCp1ParentFacet(
                preConform,
                parentFacetIndex,
                sourceFaceIndex,
                preConformSourceFaceByFace,
                out parentFaceIndex,
                out facetOrdinal,
                out var triangleA,
                out var triangleB,
                out var triangleC))
        {
            return false;
        }

        var currentCorners = FaceActualCorners(current.Faces.GetFace(currentFaceIndex));
        var lambdas = new Cp1CornerBirth[currentCorners.Length];
        var trianglePointA = preConform.Vertices.Point3dAt(triangleA);
        var trianglePointB = preConform.Vertices.Point3dAt(triangleB);
        var trianglePointC = preConform.Vertices.Point3dAt(triangleC);
        for (var corner = 0; corner < currentCorners.Length; corner++)
        {
            var point = current.Vertices.Point3dAt(currentCorners[corner]);
            if (!TryFacetBarycentric(
                    trianglePointA,
                    trianglePointB,
                    trianglePointC,
                    point,
                    out var lambdaA,
                    out var lambdaB,
                    out var lambdaC,
                    out var gradientSum))
            {
                return false;
            }

            var storageDelta = Cp1StorageDelta(
                preConform, current, trianglePointA, trianglePointB, trianglePointC, point);
            if (!WithinCp1LambdaEnvelope(lambdaA, lambdaB, lambdaC, gradientSum, storageDelta))
            {
                return false;
            }

            var uvA = preConformSourceUvByVertex[triangleA];
            var uvB = preConformSourceUvByVertex[triangleB];
            var uvC = preConformSourceUvByVertex[triangleC];
            var actualIndex = currentCorners[corner];
            if (sourceFaceByCurrentVertex[actualIndex] != sourceFaceIndex ||
                !WithinCp1UvBirth(
                    uvA, uvB, uvC, sourceUvByCurrentVertex[actualIndex],
                    lambdaA, lambdaB, lambdaC, gradientSum, storageDelta) ||
                !WithinCp1WorldWriteback(
                    trianglePointA,
                    trianglePointB,
                    trianglePointC,
                    point,
                    lambdaA, lambdaB, lambdaC))
            {
                return false;
            }

            lambdas[corner] = new Cp1CornerBirth(
                new[] { lambdaA, lambdaB, lambdaC }, gradientSum, storageDelta);
        }

        for (var corner = 0; corner < currentCorners.Length; corner++)
        {
            var actual = currentCorners[corner];
            var uv = sourceUvByCurrentVertex[actual];
            if (!TryOriginalFacetUvToWorld(
                    preConform.Vertices.Point3dAt(triangleA),
                    preConform.Vertices.Point3dAt(triangleB),
                    preConform.Vertices.Point3dAt(triangleC),
                    preConformSourceUvByVertex[triangleA],
                    preConformSourceUvByVertex[triangleB],
                    preConformSourceUvByVertex[triangleC],
                    uv,
                    lambdas[corner].GradientSum,
                    lambdas[corner].StorageDelta,
                    absoluteTolerance,
                    out var mapped) ||
                mapped.DistanceTo(current.Vertices.Point3dAt(actual)) > absoluteTolerance)
            {
                return false;
            }
        }

        cornerLambdas = lambdas;
        return true;
    }

    private static bool TryDecodeCp1ParentFacet(
        Mesh preConform,
        int parentFacetIndex,
        int sourceFaceIndex,
        int[] preConformSourceFaceByFace,
        out int parentFaceIndex,
        out int facetOrdinal,
        out int triangleA,
        out int triangleB,
        out int triangleC)
    {
        parentFaceIndex = -1;
        facetOrdinal = -1;
        triangleA = triangleB = triangleC = -1;
        if (parentFacetIndex < 0 || sourceFaceIndex < 0 ||
            preConformSourceFaceByFace.Length != preConform.Faces.Count)
        {
            return false;
        }

        parentFaceIndex = parentFacetIndex / 2;
        facetOrdinal = parentFacetIndex % 2;
        if (parentFaceIndex >= preConform.Faces.Count ||
            preConformSourceFaceByFace[parentFaceIndex] != sourceFaceIndex)
        {
            return false;
        }

        var parent = preConform.Faces.GetFace(parentFaceIndex);
        if (parent.IsTriangle && facetOrdinal != 0)
        {
            return false;
        }

        var physicalTriangles = ParentPhysicalTriangles(preConform, parent);
        if (facetOrdinal >= physicalTriangles.Count)
        {
            return false;
        }

        var selected = physicalTriangles[facetOrdinal];
        triangleA = selected.A;
        triangleB = selected.B;
        triangleC = selected.C;
        return true;
    }

    private static List<(int A, int B, int C)> ParentPhysicalTriangles(Mesh mesh, MeshFace face)
    {
        if (!face.IsQuad)
        {
            return new List<(int A, int B, int C)> { (face.A, face.B, face.C) };
        }

        var ac = mesh.Vertices.Point3dAt(face.A).DistanceTo(mesh.Vertices.Point3dAt(face.C));
        var bd = mesh.Vertices.Point3dAt(face.B).DistanceTo(mesh.Vertices.Point3dAt(face.D));
        return ac <= bd
            ? new List<(int A, int B, int C)> { (face.A, face.B, face.C), (face.A, face.C, face.D) }
            : new List<(int A, int B, int C)> { (face.B, face.C, face.D), (face.B, face.D, face.A) };
    }

    private static bool TryValidateCp1FacetCoverage(
        Mesh preConform,
        Mesh current,
        int[] sourceFaceByCurrentFace,
        int[] parentFaceByCurrentFace,
        int[] parentOrdinalByCurrentFace,
        int[] preConformSourceFaceByFace,
        Dictionary<int, List<(int Face, Cp1CornerBirth[] Corners)>> childrenByParentFacet,
        HashSet<int> untouchedQuadParents)
    {
        if (sourceFaceByCurrentFace.Length != current.Faces.Count ||
            parentFaceByCurrentFace.Length != current.Faces.Count ||
            parentOrdinalByCurrentFace.Length != current.Faces.Count ||
            preConformSourceFaceByFace.Length != preConform.Faces.Count)
        {
            return false;
        }

        for (var parentFaceIndex = 0; parentFaceIndex < preConform.Faces.Count; parentFaceIndex++)
        {
            var parent = preConform.Faces.GetFace(parentFaceIndex);
            if (parent.IsTriangle)
            {
                if (!TryValidateCp1PhysicalFacetCoverage(
                        preConform, current, parentFaceIndex, 0,
                        childrenByParentFacet, parentFaceByCurrentFace, parentOrdinalByCurrentFace,
                        sourceFaceByCurrentFace, preConformSourceFaceByFace))
                {
                    return false;
                }
            }
            else if (parent.IsQuad)
            {
                if (untouchedQuadParents.Contains(parentFaceIndex))
                {
                    if (childrenByParentFacet.ContainsKey(checked(parentFaceIndex * 2)) ||
                        childrenByParentFacet.ContainsKey(checked((parentFaceIndex * 2) + 1)))
                    {
                        return false;
                    }

                    continue;
                }

                if (!TryValidateCp1PhysicalFacetCoverage(
                        preConform, current, parentFaceIndex, 0,
                        childrenByParentFacet, parentFaceByCurrentFace, parentOrdinalByCurrentFace,
                        sourceFaceByCurrentFace, preConformSourceFaceByFace) ||
                    !TryValidateCp1PhysicalFacetCoverage(
                        preConform, current, parentFaceIndex, 1,
                        childrenByParentFacet, parentFaceByCurrentFace, parentOrdinalByCurrentFace,
                        sourceFaceByCurrentFace, preConformSourceFaceByFace))
                {
                    return false;
                }
            }
            else
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryValidateCp1PhysicalFacetCoverage(
        Mesh preConform,
        Mesh current,
        int parentFaceIndex,
        int facetOrdinal,
        Dictionary<int, List<(int Face, Cp1CornerBirth[] Corners)>> childrenByParentFacet,
        int[] parentFaceByCurrentFace,
        int[] parentOrdinalByCurrentFace,
        int[] sourceFaceByCurrentFace,
        int[] preConformSourceFaceByFace)
    {
        var parentFacetIndex = checked((parentFaceIndex * 2) + facetOrdinal);
        if (!childrenByParentFacet.TryGetValue(parentFacetIndex, out var children) || children.Count == 0)
        {
            return false;
        }

        var physical = ParentPhysicalTriangles(preConform, preConform.Faces.GetFace(parentFaceIndex));
        if (facetOrdinal < 0 || facetOrdinal >= physical.Count)
        {
            return false;
        }

        var sourceTriangle = physical[facetOrdinal];
        var parentTriangle = new[] { sourceTriangle.A, sourceTriangle.B, sourceTriangle.C };
        var rangesBySide = new[]
        {
            new List<(double Low, double High, double GradientSum, double StorageDelta)>(),
            new List<(double Low, double High, double GradientSum, double StorageDelta)>(),
            new List<(double Low, double High, double GradientSum, double StorageDelta)>()
        };
        var edgeUses = new Dictionary<int, List<(int Face, int Start, int End, Cp1CornerBirth StartCorner, Cp1CornerBirth EndCorner)>>();
        var childFaceIndices = new HashSet<int>();
        var directedBoundaryEdges = new List<(int Start, int End)>();
        var areaSum = 0.0;
        var areaCompensation = 0.0;
        var areaError = 0.0;

        foreach (var child in children)
        {
            var corners = child.Corners;
            if (corners.Length != 3 || corners.Any(corner => corner.Lambda.Length != 3))
            {
                return false;
            }

            var faceIndex = child.Face;
            if (faceIndex < 0 || faceIndex >= current.Faces.Count ||
                parentFaceByCurrentFace[faceIndex] != parentFaceIndex ||
                parentOrdinalByCurrentFace[faceIndex] != facetOrdinal ||
                sourceFaceByCurrentFace[faceIndex] != preConformSourceFaceByFace[parentFaceIndex] ||
                !childFaceIndices.Add(faceIndex))
            {
                return false;
            }

            var p0 = corners[0].Lambda;
            var p1 = corners[1].Lambda;
            var p2 = corners[2].Lambda;
            var left = (p1[1] - p0[1]) * (p2[2] - p0[2]);
            var right = (p1[2] - p0[2]) * (p2[1] - p0[1]);
            var determinant = left - right;
            var determinantScale = Math.Abs(left) + Math.Abs(right);
            // Design §2.4.2 dimensionless coverage/partition-sum row: the child twice-area is a
            // dimensionless sum whose corner coordinates are float32-stored World points lifted through
            // this facet's own chart, so its error is the per-corner composite envelope
            // E = c·u·scale + G·δ_storage propagated through this child's own determinant (the LBC
            // faceAreaError form). δ_storage is 0 for double storage.
            var cornerError0 = Cp1CornerLambdaError(p0, corners[0].GradientSum, corners[0].StorageDelta);
            var cornerError1 = Cp1CornerLambdaError(p1, corners[1].GradientSum, corners[1].StorageDelta);
            var cornerError2 = Cp1CornerLambdaError(p2, corners[2].GradientSum, corners[2].StorageDelta);
            var childAreaError = Cp1ChildCoverageError(
                p0[1], p0[2], p1[1], p1[2], p2[1], p2[2], cornerError0, cornerError1, cornerError2);
            if (!double.IsFinite(determinant) || !double.IsFinite(determinantScale) ||
                !double.IsFinite(childAreaError) ||
                !(determinant > 64.0 * Cp1UnitRoundoff * determinantScale))
            {
                return false;
            }

            var adjustedArea = determinant - areaCompensation;
            var nextArea = areaSum + adjustedArea;
            areaCompensation = (nextArea - areaSum) - adjustedArea;
            areaSum = nextArea;
            areaError = RoundUp(areaError + childAreaError +
                (Cp1UnitRoundoff * (Math.Abs(areaSum) + Math.Abs(determinant))));
            var actual = FaceActualCorners(current.Faces.GetFace(faceIndex));
            var topologyCorners = new int[3];
            for (var side = 0; side < 3; side++)
            {
                topologyCorners[side] = current.TopologyVertices.TopologyVertexIndex(actual[side]);
                if (topologyCorners[side] < 0 || topologyCorners.Take(side).Contains(topologyCorners[side]))
                {
                    return false;
                }
            }

            for (var side = 0; side < 3; side++)
            {
                var next = (side + 1) % 3;
                var startTopology = topologyCorners[side];
                var endTopology = topologyCorners[next];
                var edge = current.TopologyEdges.GetEdgeIndex(startTopology, endTopology);
                if (edge < 0)
                {
                    return false;
                }

                if (!edgeUses.TryGetValue(edge, out var uses))
                {
                    uses = new List<(int Face, int Start, int End, Cp1CornerBirth StartCorner, Cp1CornerBirth EndCorner)>();
                    edgeUses.Add(edge, uses);
                }

                uses.Add((faceIndex, startTopology, endTopology, corners[side], corners[next]));
            }
        }

        if (!WithinCp1CoverageSum(areaSum, areaError))
        {
            return false;
        }

        foreach (var pair in edgeUses)
        {
            var uses = pair.Value;
            var incidentFaces = current.TopologyEdges.GetConnectedFaces(pair.Key);
            if (incidentFaces is null || incidentFaces.Length is < 1 or > 2)
            {
                return false;
            }

            if (uses.Count == 2)
            {
                if (uses[0].Start != uses[1].End || uses[0].End != uses[1].Start ||
                    incidentFaces.Length != 2 ||
                    !incidentFaces.Contains(uses[0].Face) || !incidentFaces.Contains(uses[1].Face))
                {
                    return false;
                }

                continue;
            }

            if (uses.Count != 1 ||
                !TryGetCp1FacetBoundaryInterval(
                    uses[0].StartCorner, uses[0].EndCorner,
                    out var sideIndex, out var startParameter, out var endParameter) ||
                !TryValidateCp1FacetBoundaryIncidence(
                    preConform,
                    current,
                    parentFaceIndex,
                    facetOrdinal,
                    parentTriangle,
                    pair.Key,
                    sideIndex,
                    incidentFaces,
                    parentFaceByCurrentFace,
                    parentOrdinalByCurrentFace,
                    sourceFaceByCurrentFace,
                    preConformSourceFaceByFace))
            {
                return false;
            }

            if (!(endParameter > startParameter))
            {
                return false;
            }

            rangesBySide[sideIndex].Add((startParameter, endParameter,
                Math.Max(uses[0].StartCorner.GradientSum, uses[0].EndCorner.GradientSum),
                Math.Max(uses[0].StartCorner.StorageDelta, uses[0].EndCorner.StorageDelta)));
            directedBoundaryEdges.Add((uses[0].Start, uses[0].End));
        }

        var nextBoundaryVertex = new Dictionary<int, int>();
        var boundaryVertices = new HashSet<int>();
        foreach (var edge in directedBoundaryEdges)
        {
            if (!nextBoundaryVertex.TryAdd(edge.Start, edge.End) || !boundaryVertices.Add(edge.End))
            {
                return false;
            }
        }

        if (directedBoundaryEdges.Count == 0 || nextBoundaryVertex.Count != boundaryVertices.Count)
        {
            return false;
        }

        var firstBoundaryVertex = directedBoundaryEdges[0].Start;
        var currentBoundaryVertex = firstBoundaryVertex;
        var visitedBoundaryVertices = new HashSet<int>();
        for (var index = 0; index < directedBoundaryEdges.Count; index++)
        {
            if (!visitedBoundaryVertices.Add(currentBoundaryVertex) ||
                !nextBoundaryVertex.TryGetValue(currentBoundaryVertex, out currentBoundaryVertex))
            {
                return false;
            }
        }

        if (currentBoundaryVertex != firstBoundaryVertex ||
            visitedBoundaryVertices.Count != nextBoundaryVertex.Count)
        {
            return false;
        }

        foreach (var ranges in rangesBySide)
        {
            if (ranges.Count == 0)
            {
                return false;
            }

            ranges.Sort((leftRange, rightRange) => leftRange.Low.CompareTo(rightRange.Low));
            var sideGradient = 0.0;
            var sideStorage = 0.0;
            foreach (var range in ranges)
            {
                sideGradient = Math.Max(sideGradient, range.GradientSum);
                sideStorage = Math.Max(sideStorage, range.StorageDelta);
            }

            // DL-4 (design §2.4.2 dimensionless lambda row): the boundary interval endpoints are
            // lambda-derived, so the [0,1] side partition coverage uses the composite envelope
            // Cp1Gamma8*1 + gradientSum*storageDelta of that side's own certified corners, not a
            // conditioning-only constant.
            var sideEnvelope = Cp1Gamma8 + (sideGradient * sideStorage);
            if (!double.IsFinite(sideEnvelope))
            {
                return false;
            }

            var cursor = 0.0;
            foreach (var range in ranges)
            {
                if (Math.Abs(range.Low - cursor) > sideEnvelope)
                {
                    return false;
                }

                cursor = range.High;
            }

            if (Math.Abs(cursor - 1.0) > sideEnvelope)
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryGetCp1FacetBoundaryInterval(
        Cp1CornerBirth startCorner,
        Cp1CornerBirth endCorner,
        out int sideIndex,
        out double startParameter,
        out double endParameter)
    {
        sideIndex = -1;
        startParameter = endParameter = 0.0;
        var startLambda = startCorner.Lambda;
        var endLambda = endCorner.Lambda;
        var isAb = Cp1LambdaIsZero(startLambda, 2, startCorner.GradientSum, startCorner.StorageDelta) &&
            Cp1LambdaIsZero(endLambda, 2, endCorner.GradientSum, endCorner.StorageDelta);
        var isBc = Cp1LambdaIsZero(startLambda, 0, startCorner.GradientSum, startCorner.StorageDelta) &&
            Cp1LambdaIsZero(endLambda, 0, endCorner.GradientSum, endCorner.StorageDelta);
        var isCa = Cp1LambdaIsZero(startLambda, 1, startCorner.GradientSum, startCorner.StorageDelta) &&
            Cp1LambdaIsZero(endLambda, 1, endCorner.GradientSum, endCorner.StorageDelta);
        if ((isAb ? 1 : 0) + (isBc ? 1 : 0) + (isCa ? 1 : 0) != 1)
        {
            return false;
        }

        if (isAb)
        {
            sideIndex = 0;
            startParameter = startLambda[1];
            endParameter = endLambda[1];
        }
        else if (isBc)
        {
            sideIndex = 1;
            startParameter = startLambda[2];
            endParameter = endLambda[2];
        }
        else
        {
            sideIndex = 2;
            startParameter = startLambda[0];
            endParameter = endLambda[0];
        }

        return Cp1ClampUnitParameter(ref startParameter, startLambda, startCorner.GradientSum, startCorner.StorageDelta) &&
            Cp1ClampUnitParameter(ref endParameter, endLambda, endCorner.GradientSum, endCorner.StorageDelta);
    }

    private static bool Cp1LambdaIsZero(double[] lambda, int index, double gradientSum, double storageDelta)
    {
        var scale = Math.Abs(lambda[0]) + Math.Abs(lambda[1]) + Math.Abs(lambda[2]);
        // DL-2 (design §2.4.2 dimensionless lambda row): zero/sign test uses q > -E with the composite
        // envelope E = Cp1Gamma8*scale + gradientSum*storageDelta.
        var envelope = (Cp1Gamma8 * scale) + (gradientSum * storageDelta);
        return double.IsFinite(lambda[index]) && double.IsFinite(scale) && double.IsFinite(envelope) &&
            Math.Abs(lambda[index]) <= envelope;
    }

    private static bool Cp1ClampUnitParameter(ref double parameter, double[] lambda,
        double gradientSum, double storageDelta)
    {
        var scale = Math.Abs(lambda[0]) + Math.Abs(lambda[1]) + Math.Abs(lambda[2]);
        // DL-3 (design §2.4.2 dimensionless lambda row): the unit side-parameter clamp uses the same
        // composite envelope as the lambda it was derived from.
        var envelope = (Cp1Gamma8 * scale) + (gradientSum * storageDelta);
        if (!double.IsFinite(parameter) || !double.IsFinite(scale) || !double.IsFinite(envelope))
        {
            return false;
        }

        if (parameter < 0.0 && parameter >= -envelope)
        {
            parameter = 0.0;
        }
        else if (parameter > 1.0 && parameter <= 1.0 + envelope)
        {
            parameter = 1.0;
        }

        return parameter >= 0.0 && parameter <= 1.0;
    }

    private static bool TryValidateCp1FacetBoundaryIncidence(
        Mesh preConform,
        Mesh current,
        int parentFaceIndex,
        int facetOrdinal,
        int[] parentTriangle,
        int currentEdgeIndex,
        int sideIndex,
        int[] currentIncidentFaces,
        int[] parentFaceByCurrentFace,
        int[] parentOrdinalByCurrentFace,
        int[] sourceFaceByCurrentFace,
        int[] preConformSourceFaceByFace)
    {
        var edgeStart = sideIndex == 0 ? 0 : sideIndex == 1 ? 1 : 2;
        var edgeEnd = (edgeStart + 1) % 3;
        var startTopology = preConform.TopologyVertices.TopologyVertexIndex(parentTriangle[edgeStart]);
        var endTopology = preConform.TopologyVertices.TopologyVertexIndex(parentTriangle[edgeEnd]);
        var parentEdge = preConform.TopologyEdges.GetEdgeIndex(startTopology, endTopology);
        var currentParents = new HashSet<int>();
        foreach (var face in currentIncidentFaces)
        {
            if (face < 0 || face >= current.Faces.Count || parentFaceByCurrentFace[face] < 0 ||
                parentFaceByCurrentFace[face] >= preConform.Faces.Count ||
                sourceFaceByCurrentFace[face] !=
                    preConformSourceFaceByFace[parentFaceByCurrentFace[face]])
            {
                return false;
            }

            currentParents.Add(parentFaceByCurrentFace[face]);
        }

        if (parentEdge < 0)
        {
            // The only original-quad physical-facet side without a native edge is its selected AC/BD diagonal.
            return preConform.Faces.GetFace(parentFaceIndex).IsQuad && currentIncidentFaces.Length == 2 &&
                currentParents.Count == 1 && currentParents.Contains(parentFaceIndex) &&
                parentOrdinalByCurrentFace[currentIncidentFaces[0]] !=
                    parentOrdinalByCurrentFace[currentIncidentFaces[1]] &&
                parentOrdinalByCurrentFace[currentIncidentFaces[0]] >= 0 &&
                parentOrdinalByCurrentFace[currentIncidentFaces[1]] >= 0;
        }

        var expectedParents = new HashSet<int>(preConform.TopologyEdges.GetConnectedFaces(parentEdge) ?? Array.Empty<int>());
        if (expectedParents.Count != currentParents.Count || !expectedParents.SetEquals(currentParents))
        {
            return false;
        }

        var currentPair = current.TopologyEdges.GetTopologyVertices(currentEdgeIndex);
        var currentStartActuals = current.TopologyVertices.MeshVertexIndices(currentPair.I);
        var currentEndActuals = current.TopologyVertices.MeshVertexIndices(currentPair.J);
        return currentStartActuals is { Length: > 0 } && currentEndActuals is { Length: > 0 };
    }

    private static bool TryValidateCp1UntouchedQuadNativeRelation(
        Mesh preConform,
        Mesh current,
        int[] sourceFaceByCurrentFace,
        int[] parentFaceByCurrentFace,
        int[] parentOrdinalByCurrentFace,
        int[] preConformSourceFaceByFace,
        HashSet<int> untouchedQuadParents)
    {
        foreach (var currentFaceIndex in Enumerable.Range(0, current.Faces.Count))
        {
            var parentFaceIndex = parentFaceByCurrentFace[currentFaceIndex];
            if (parentFaceIndex < 0 || !untouchedQuadParents.Contains(parentFaceIndex))
            {
                continue;
            }

            var parentFace = preConform.Faces.GetFace(parentFaceIndex);
            var currentFace = current.Faces.GetFace(currentFaceIndex);
            var parentCorners = FaceActualCorners(parentFace);
            var currentCorners = FaceActualCorners(currentFace);
            if (!parentFace.IsQuad || !currentFace.IsQuad || parentOrdinalByCurrentFace[currentFaceIndex] != -1 ||
                !SameIntSequence(parentCorners, currentCorners) ||
                preConform.Ngons.NgonIndexFromFaceIndex(parentFaceIndex) !=
                    current.Ngons.NgonIndexFromFaceIndex(currentFaceIndex))
            {
                return false;
            }

            var ngonIndex = preConform.Ngons.NgonIndexFromFaceIndex(parentFaceIndex);
            if (ngonIndex >= 0)
            {
                if (ngonIndex >= preConform.Ngons.Count || ngonIndex >= current.Ngons.Count)
                {
                    return false;
                }

                var originalNgon = preConform.Ngons.GetNgon(ngonIndex);
                var currentNgon = current.Ngons.GetNgon(ngonIndex);
                var originalBoundary = originalNgon.BoundaryVertexIndexList();
                var currentBoundary = currentNgon.BoundaryVertexIndexList();
                var originalNgonFaceIndices = originalNgon.FaceIndexList();
                var currentNgonFaceIndices = currentNgon.FaceIndexList();
                if (originalBoundary is null || currentBoundary is null ||
                    originalNgonFaceIndices is null || currentNgonFaceIndices is null ||
                    !originalBoundary.SequenceEqual(currentBoundary) ||
                    preConform.Ngons.Orientation(ngonIndex, true) == 0 ||
                    current.Ngons.Orientation(ngonIndex, true) != preConform.Ngons.Orientation(ngonIndex, true))
                {
                    return false;
                }

                var originalNgonFaces = new HashSet<int>();
                foreach (var face in originalNgonFaceIndices)
                {
                    var faceIndex = checked((int)face);
                    if (faceIndex < 0 || faceIndex >= preConform.Faces.Count ||
                        !originalNgonFaces.Add(faceIndex))
                    {
                        return false;
                    }
                }

                var currentNgonFaces = new HashSet<int>();
                foreach (var face in currentNgonFaceIndices)
                {
                    var faceIndex = checked((int)face);
                    if (faceIndex < 0 || faceIndex >= current.Faces.Count ||
                        !currentNgonFaces.Add(faceIndex) ||
                        !originalNgonFaces.Contains(parentFaceByCurrentFace[faceIndex]))
                    {
                        return false;
                    }
                }

                var expectedCurrentNgonFaces = new HashSet<int>();
                for (var faceIndex = 0; faceIndex < current.Faces.Count; faceIndex++)
                {
                    if (originalNgonFaces.Contains(parentFaceByCurrentFace[faceIndex]))
                    {
                        expectedCurrentNgonFaces.Add(faceIndex);
                    }
                }

                var representedOriginalNgonFaces = currentNgonFaces
                    .Select(faceIndex => parentFaceByCurrentFace[faceIndex])
                    .ToHashSet();
                if (!currentNgonFaces.SetEquals(expectedCurrentNgonFaces) ||
                    !representedOriginalNgonFaces.SetEquals(originalNgonFaces))
                {
                    return false;
                }
            }

            for (var side = 0; side < parentCorners.Length; side++)
            {
                var next = (side + 1) % parentCorners.Length;
                var sourceStart = preConform.TopologyVertices.TopologyVertexIndex(parentCorners[side]);
                var sourceEnd = preConform.TopologyVertices.TopologyVertexIndex(parentCorners[next]);
                var currentStart = current.TopologyVertices.TopologyVertexIndex(currentCorners[side]);
                var currentEnd = current.TopologyVertices.TopologyVertexIndex(currentCorners[next]);
                var sourceEdge = preConform.TopologyEdges.GetEdgeIndex(sourceStart, sourceEnd);
                var currentEdge = current.TopologyEdges.GetEdgeIndex(currentStart, currentEnd);
                if (sourceEdge < 0 || currentEdge < 0)
                {
                    return false;
                }

                var sourceIncident = preConform.TopologyEdges.GetConnectedFaces(sourceEdge);
                var currentIncident = current.TopologyEdges.GetConnectedFaces(currentEdge);
                if (sourceIncident is null || sourceIncident.Length is < 1 or > 2 ||
                    currentIncident is null || currentIncident.Length != sourceIncident.Length)
                {
                    return false;
                }

                var mappedCurrentParents = new HashSet<int>();
                foreach (var currentIncidentFace in currentIncident)
                {
                    if (currentIncidentFace < 0 || currentIncidentFace >= current.Faces.Count ||
                        parentFaceByCurrentFace[currentIncidentFace] < 0 ||
                        sourceFaceByCurrentFace[currentIncidentFace] !=
                            preConformSourceFaceByFace[parentFaceByCurrentFace[currentIncidentFace]])
                    {
                        return false;
                    }

                    mappedCurrentParents.Add(parentFaceByCurrentFace[currentIncidentFace]);
                }

                if (!mappedCurrentParents.SetEquals(sourceIncident))
                {
                    return false;
                }
            }
        }

        return true;
    }

    private static bool ValidateCp1UntouchedQuadBirth(
        Mesh preConform,
        Mesh current,
        int currentFaceIndex,
        int sourceFaceIndex,
        int[] preConformSourceFaceByFace,
        Point2d[] preConformSourceUvByVertex,
        int[] sourceFaceByCurrentVertex,
        Point2d[] sourceUvByCurrentVertex,
        out int matchedParentFace)
    {
        matchedParentFace = -1;
        var currentCorners = FaceActualCorners(current.Faces.GetFace(currentFaceIndex));
        var matches = 0;
        for (var candidateIndex = 0; candidateIndex < preConform.Faces.Count; candidateIndex++)
        {
            var candidate = preConform.Faces.GetFace(candidateIndex);
            if (!candidate.IsQuad || preConformSourceFaceByFace[candidateIndex] != sourceFaceIndex ||
                !SameIntSequence(currentCorners, FaceActualCorners(candidate)))
            {
                continue;
            }

            matches++;
            matchedParentFace = candidateIndex;
            for (var corner = 0; corner < currentCorners.Length; corner++)
            {
                var actual = currentCorners[corner];
                if (sourceFaceByCurrentVertex[actual] != sourceFaceIndex ||
                    current.Vertices.Point3dAt(actual) != preConform.Vertices.Point3dAt(actual) ||
                    sourceUvByCurrentVertex[actual] != preConformSourceUvByVertex[actual])
                {
                    return false;
                }
            }
        }

        return matches == 1;
    }

    private static bool TryFacetBarycentric(
        Point3d a,
        Point3d b,
        Point3d c,
        Point3d point,
        out double lambdaA,
        out double lambdaB,
        out double lambdaC,
        out double gradientSum)
    {
        lambdaA = lambdaB = lambdaC = 0.0;
        gradientSum = 0.0;
        var ab = b - a;
        var ac = c - a;
        var ap = point - a;
        if (!IsFiniteVector(ab) || !IsFiniteVector(ac) || !IsFiniteVector(ap))
        {
            return false;
        }

        var scale = Math.Max(
            Math.Max(Math.Max(Math.Abs(ab.X), Math.Abs(ab.Y)), Math.Abs(ab.Z)),
            Math.Max(
                Math.Max(Math.Max(Math.Abs(ac.X), Math.Abs(ac.Y)), Math.Abs(ac.Z)),
                Math.Max(Math.Max(Math.Abs(ap.X), Math.Abs(ap.Y)), Math.Abs(ap.Z))));
        if (!(scale > 0.0) || !double.IsFinite(scale))
        {
            return false;
        }

        // Normalize local origin-relative vectors before forming projected 2x2 determinants. This keeps
        // each product bounded and avoids subtracting two O(edge^4) Gram products for skinny facets.
        var abx = ab.X / scale;
        var aby = ab.Y / scale;
        var abz = ab.Z / scale;
        var acx = ac.X / scale;
        var acy = ac.Y / scale;
        var acz = ac.Z / scale;
        var apx = ap.X / scale;
        var apy = ap.Y / scale;
        var apz = ap.Z / scale;
        if (!double.IsFinite(abx) || !double.IsFinite(aby) || !double.IsFinite(abz) ||
            !double.IsFinite(acx) || !double.IsFinite(acy) || !double.IsFinite(acz) ||
            !double.IsFinite(apx) || !double.IsFinite(apy) || !double.IsFinite(apz))
        {
            return false;
        }

        var normalX = (aby * acz) - (abz * acy);
        var normalY = (abz * acx) - (abx * acz);
        var normalZ = (abx * acy) - (aby * acx);
        var dominantX = Math.Abs(normalX);
        var dominantY = Math.Abs(normalY);
        var dominantZ = Math.Abs(normalZ);
        var normalLength = Math.Sqrt((normalX * normalX) + (normalY * normalY) + (normalZ * normalZ));
        var abLength = Math.Sqrt((abx * abx) + (aby * aby) + (abz * abz));
        var acLength = Math.Sqrt((acx * acx) + (acy * acy) + (acz * acz));
        if (!double.IsFinite(dominantX) || !double.IsFinite(dominantY) ||
            !double.IsFinite(dominantZ) || !double.IsFinite(normalLength) ||
            !double.IsFinite(abLength) || !double.IsFinite(acLength) ||
            !(normalLength > 64.0 * Cp1UnitRoundoff * abLength * acLength))
        {
            return false;
        }

        double ab0;
        double ab1;
        double ac0;
        double ac1;
        double ap0;
        double ap1;
        if (dominantX >= dominantY && dominantX >= dominantZ)
        {
            ab0 = aby;
            ab1 = abz;
            ac0 = acy;
            ac1 = acz;
            ap0 = apy;
            ap1 = apz;
        }
        else if (dominantY >= dominantZ)
        {
            ab0 = abx;
            ab1 = abz;
            ac0 = acx;
            ac1 = acz;
            ap0 = apx;
            ap1 = apz;
        }
        else
        {
            ab0 = abx;
            ab1 = aby;
            ac0 = acx;
            ac1 = acy;
            ap0 = apx;
            ap1 = apy;
        }

        var determinantLeft = ab0 * ac1;
        var determinantRight = ab1 * ac0;
        var determinant = determinantLeft - determinantRight;
        var determinantScale = Math.Abs(determinantLeft) + Math.Abs(determinantRight);
        if (!double.IsFinite(determinant) || !double.IsFinite(determinantScale) ||
            !(Math.Abs(determinant) > 64.0 * Cp1UnitRoundoff * determinantScale))
        {
            return false;
        }

        var lambdaBNumerator = (ap0 * ac1) - (ap1 * ac0);
        var lambdaCNumerator = (ab0 * ap1) - (ab1 * ap0);
        lambdaB = lambdaBNumerator / determinant;
        lambdaC = lambdaCNumerator / determinant;
        lambdaA = 1.0 - lambdaB - lambdaC;
        // (g_B + g_C): the physical World inverse gradient (1/mm) of the same projected 2x2 chart,
        // shared by the CP1 Lambda/UV/Area consumers. ab0..ac1 were normalized by `scale`, so the
        // inverse-map condition number must be divided by `scale` to return World units instead of the
        // dimensionless normalized value (which is ~scale times too large and inflates T_k).
        gradientSum = (Math.Sqrt((ab0 * ab0) + (ab1 * ab1)) + Math.Sqrt((ac0 * ac0) + (ac1 * ac1))) /
            (Math.Abs(determinant) * scale);
        return double.IsFinite(lambdaA) && double.IsFinite(lambdaB) && double.IsFinite(lambdaC);
    }

    private static bool IsFiniteVector(Vector3d value) =>
        double.IsFinite(value.X) && double.IsFinite(value.Y) && double.IsFinite(value.Z);

    private static bool WithinCp1LambdaEnvelope(double lambdaA, double lambdaB, double lambdaC,
        double gradientSum, double storageDelta)
    {
        var sum = lambdaA + lambdaB + lambdaC;
        var scale = Math.Abs(lambdaA) + Math.Abs(lambdaB) + Math.Abs(lambdaC);
        // DL-1 (design §2.4.2 dimensionless lambda row): unique form E = c·u·scale + G·δ_storage,
        // c·u·scale = Cp1Gamma8*scale and G·δ_storage = gradientSum*storageDelta from the same projected
        // chart and the same §2c-i float32 half-ULP source as T_k. Zero for double storage.
        var envelope = (Cp1Gamma8 * scale) + (gradientSum * storageDelta);
        return double.IsFinite(sum) && double.IsFinite(scale) && double.IsFinite(envelope) &&
            Math.Abs(sum - 1.0) <= envelope &&
            lambdaA >= -envelope && lambdaB >= -envelope && lambdaC >= -envelope &&
            lambdaA <= 1.0 + envelope && lambdaB <= 1.0 + envelope && lambdaC <= 1.0 + envelope;
    }

    private static bool WithinCp1UvBirth(
        Point2d a,
        Point2d b,
        Point2d c,
        Point2d given,
        double lambdaA,
        double lambdaB,
        double lambdaC,
        double gradientSum,
        double storageDelta) =>
        WithinCp1UvComponent(a.X, b.X, c.X, given.X, lambdaA, lambdaB, lambdaC, gradientSum, storageDelta) &&
        WithinCp1UvComponent(a.Y, b.Y, c.Y, given.Y, lambdaA, lambdaB, lambdaC, gradientSum, storageDelta);

    private static bool WithinCp1UvComponent(
        double a,
        double b,
        double c,
        double given,
        double lambdaA,
        double lambdaB,
        double lambdaC,
        double gradientSum,
        double storageDelta)
    {
        // IP-06 §2c-i storage-covariant term T_k: the float32 World storage half-ULP propagated through
        // the same barycentric chart gradient. Zero for double-precision storage. The cap is this
        // chart's own local SourceUV span D_k = max(|b-a|,|c-a|,|c-b|); the absolute UV origin is never
        // used, and T_k > D_k means the storage term is indistinguishable for this chart -> fail closed.
        var storageEnvelope = gradientSum * storageDelta * (Math.Abs(b - a) + Math.Abs(c - a));
        var localUvSpan = Math.Max(Math.Abs(b - a), Math.Max(Math.Abs(c - a), Math.Abs(c - b)));
        if (!double.IsFinite(storageEnvelope) || !double.IsFinite(localUvSpan) ||
            (localUvSpan == 0.0 ? storageEnvelope != 0.0 : storageEnvelope > localUvSpan))
        {
            return false;
        }

        var expected = (lambdaA * a) + (lambdaB * b) + (lambdaC * c);
        var absoluteErrorBound = (2.0 * Cp1Gamma8 *
            ((Math.Abs(lambdaA * a) + Math.Abs(lambdaB * b) + Math.Abs(lambdaC * c)) + Math.Abs(given))) +
            storageEnvelope;
        var relative = (given - a) - ((lambdaB * (b - a)) + (lambdaC * (c - a)));
        var relativeScale = Math.Abs(given - a) +
            Math.Abs(lambdaB * (b - a)) + Math.Abs(lambdaC * (c - a));
        var ulp = Math.Max(Ulp(a), Ulp(given));
        var relativeErrorBound = ulp + (2.0 * Cp1Gamma8 * relativeScale) + storageEnvelope;
        return double.IsFinite(expected) && double.IsFinite(absoluteErrorBound) &&
            double.IsFinite(relative) && double.IsFinite(relativeErrorBound) &&
            Math.Abs(given - expected) <= absoluteErrorBound &&
            Math.Abs(relative) <= relativeErrorBound;
    }

    private static double Ulp(double value)
    {
        var next = value >= 0.0 ? Math.BitIncrement(value) : Math.BitDecrement(value);
        var ulp = Math.Abs(next - value);
        return double.IsFinite(ulp) ? ulp : double.NaN;
    }

    // Design §2.4.2 rows 3/4/6: one consistent, error-source-derived envelope per physical quantity.
    private static double ParameterDomainEnvelope(double domainLength)
    {
        var envelope = 64.0 * Cp1UnitRoundoff * Math.Abs(domainLength);
        return double.IsFinite(envelope) ? envelope : double.NaN;
    }

    private static double UnitParameterEnvelope() => 64.0 * Cp1UnitRoundoff;

    private static double DimensionlessEnvelope(double scale)
    {
        var envelope = 64.0 * Cp1UnitRoundoff * Math.Abs(scale);
        return double.IsFinite(envelope) ? envelope : double.NaN;
    }

    // Design §2.4.2 coverage/partition-sum row: one upward-rounded accumulation of a composed bound.
    private static double RoundUp(double value) =>
        !double.IsFinite(value) || value <= 0.0 ? value : Math.BitIncrement(value);

    // Design §2.4.2 dimensionless lambda row: the per-corner composite envelope
    // E = c·u·scale + G·δ_storage (δ_storage is 0 for double storage).
    private static double Cp1CornerLambdaError(double[] lambda, double gradientSum, double storageDelta)
    {
        var scale = Math.Abs(lambda[0]) + Math.Abs(lambda[1]) + Math.Abs(lambda[2]);
        return (Cp1Gamma8 * scale) + (gradientSum * storageDelta);
    }

    // Design §2.4.2 dimensionless coverage/partition-sum row: first-order propagation of the per-corner
    // lambda envelopes through one child's signed twice-area in the (λB, λC) facet chart, plus the
    // finite-operation term. Mirrors the LBC faceAreaError form; the corner errors already carry the
    // float32 storage term, so double storage leaves only the finite-operation term.
    private static double Cp1ChildCoverageError(
        double p0B, double p0C, double p1B, double p1C, double p2B, double p2C,
        double error0, double error1, double error2)
    {
        var abB = p1B - p0B;
        var abC = p1C - p0C;
        var acB = p2B - p0B;
        var acC = p2C - p0C;
        var determinantScale = Math.Abs(abB * acC) + Math.Abs(abC * acB);
        var edgeError01 = error0 + error1;
        var edgeError02 = error0 + error2;
        return RoundUp(
            (Math.Sqrt(2.0) * edgeError01 * Math.Sqrt((acB * acB) + (acC * acC))) +
            (Math.Sqrt(2.0) * edgeError02 * Math.Sqrt((abB * abB) + (abC * abC))) +
            (2.0 * edgeError01 * edgeError02) +
            ((3.0 + (16.0 * Cp1UnitRoundoff)) * Cp1UnitRoundoff * determinantScale));
    }

    // Design §2.4.2 coverage/partition-sum row: a normalized coverage sum is accepted only within the
    // accumulated per-term error of its own exact target 1.
    private static bool WithinCp1CoverageSum(double areaSum, double areaError) =>
        double.IsFinite(areaSum) && double.IsFinite(areaError) && Math.Abs(areaSum - 1.0) <= areaError;

    // IP-06 §2c-i: the storage term s_P + max(s_A, s_B, s_C), zero for double-precision meshes.
    private static double Cp1StorageDelta(
        Mesh preConform, Mesh current, Point3d a, Point3d b, Point3d c, Point3d point)
    {
        if (preConform.Vertices.UseDoublePrecisionVertices && current.Vertices.UseDoublePrecisionVertices)
        {
            return 0.0;
        }

        var storagePoint = current.Vertices.UseDoublePrecisionVertices ? 0.0 : StorageHalfUlp(point);
        var storageTriangle = preConform.Vertices.UseDoublePrecisionVertices
            ? 0.0
            : Math.Max(StorageHalfUlp(a), Math.Max(StorageHalfUlp(b), StorageHalfUlp(c)));
        var delta = storagePoint + storageTriangle;
        return double.IsFinite(delta) ? delta : double.NaN;
    }

    // s_X for one stored World point: sqrt of the squared per-axis float32 half-ULP.
    private static double StorageHalfUlp(Point3d point)
    {
        var x = 0.5 * Float32Spacing(point.X);
        var y = 0.5 * Float32Spacing(point.Y);
        var z = 0.5 * Float32Spacing(point.Z);
        var magnitude = Math.Sqrt((x * x) + (y * y) + (z * z));
        return double.IsFinite(magnitude) ? magnitude : double.NaN;
    }

    private static double Float32Spacing(double coordinate)
    {
        var stored = (float)coordinate;
        if (!float.IsFinite(stored))
        {
            return double.NaN;
        }

        var lower = MathF.BitDecrement(stored);
        var upper = MathF.BitIncrement(stored);
        var lowerSpacing = float.IsFinite(lower) ? Math.Abs((double)stored - lower) : 0.0;
        var upperSpacing = float.IsFinite(upper) ? Math.Abs((double)upper - stored) : 0.0;
        var spacing = Math.Max(lowerSpacing, upperSpacing);
        return double.IsFinite(spacing) ? spacing : double.NaN;
    }

    private static bool WithinCp1WorldWriteback(
        Point3d a,
        Point3d b,
        Point3d c,
        Point3d point,
        double lambdaA,
        double lambdaB,
        double lambdaC)
    {
        var dx = (point.X - a.X) - (lambdaB * (b.X - a.X) + lambdaC * (c.X - a.X));
        var dy = (point.Y - a.Y) - (lambdaB * (b.Y - a.Y) + lambdaC * (c.Y - a.Y));
        var dz = (point.Z - a.Z) - (lambdaB * (b.Z - a.Z) + lambdaC * (c.Z - a.Z));
        var scale = Math.Abs(point.X - a.X) + Math.Abs(lambdaB * (b.X - a.X)) + Math.Abs(lambdaC * (c.X - a.X)) +
            Math.Abs(point.Y - a.Y) + Math.Abs(lambdaB * (b.Y - a.Y)) + Math.Abs(lambdaC * (c.Y - a.Y)) +
            Math.Abs(point.Z - a.Z) + Math.Abs(lambdaB * (b.Z - a.Z)) + Math.Abs(lambdaC * (c.Z - a.Z));
        var residual = Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
        return double.IsFinite(residual) && residual <= 2.0 * Cp1Gamma8 * scale +
            Math.Sqrt(Math.Pow(Ulp(a.X) + Ulp(point.X), 2.0) +
                      Math.Pow(Ulp(a.Y) + Ulp(point.Y), 2.0) +
                      Math.Pow(Ulp(a.Z) + Ulp(point.Z), 2.0));
    }

    private static bool TryOriginalFacetUvToWorld(
        Point3d worldA,
        Point3d worldB,
        Point3d worldC,
        Point2d uvA,
        Point2d uvB,
        Point2d uvC,
        Point2d uv,
        double gradientSum,
        double storageDelta,
        double absoluteTolerance,
        out Point3d mapped)
    {
        mapped = default;
        var abU = uvB.X - uvA.X;
        var abV = uvB.Y - uvA.Y;
        var acU = uvC.X - uvA.X;
        var acV = uvC.Y - uvA.Y;
        var pU = uv.X - uvA.X;
        var pV = uv.Y - uvA.Y;
        var first = abU * acV;
        var second = acU * abV;
        var determinant = first - second;
        var determinantScale = Math.Abs(first) + Math.Abs(second);
        if (!double.IsFinite(determinant) || !double.IsFinite(determinantScale) ||
            !(Math.Abs(determinant) > 64.0 * Cp1UnitRoundoff * determinantScale) ||
            !TryCp1LocalUvBarycentric(abU, abV, acU, acV, pU, pV,
                out var lambdaA, out var lambdaB, out var lambdaC))
        {
            return false;
        }

        if (!WithinCp1LambdaEnvelope(lambdaA, lambdaB, lambdaC, gradientSum, storageDelta))
        {
            return false;
        }

        mapped = new Point3d(
            worldA.X + (lambdaB * (worldB.X - worldA.X)) + (lambdaC * (worldC.X - worldA.X)),
            worldA.Y + (lambdaB * (worldB.Y - worldA.Y)) + (lambdaC * (worldC.Y - worldA.Y)),
            worldA.Z + (lambdaB * (worldB.Z - worldA.Z)) + (lambdaC * (worldC.Z - worldA.Z)));
        return IsFinitePoint(mapped);
    }

    private static bool TryCp1LocalUvBarycentric(
        double abU,
        double abV,
        double acU,
        double acV,
        double pU,
        double pV,
        out double lambdaA,
        out double lambdaB,
        out double lambdaC)
    {
        lambdaA = lambdaB = lambdaC = 0.0;
        var scale = Math.Max(
            Math.Max(Math.Abs(abU), Math.Abs(abV)),
            Math.Max(
                Math.Max(Math.Abs(acU), Math.Abs(acV)),
                Math.Max(Math.Abs(pU), Math.Abs(pV))));
        if (!(scale > 0.0) || !double.IsFinite(scale))
        {
            return false;
        }

        // Reuse the established two-dimensional barycentric solver on source-UV differences translated
        // to A and scaled to a bounded local frame. The strict CP1 gamma8 domain guard follows this call;
        // this helper's legacy construction epsilon never becomes the CP1 acceptance envelope.
        return TryBarycentric(
            new Point2d(0.0, 0.0),
            new Point2d(abU / scale, abV / scale),
            new Point2d(acU / scale, acV / scale),
            new Point2d(pU / scale, pV / scale),
            out lambdaA,
            out lambdaB,
            out lambdaC) &&
            double.IsFinite(lambdaA) && double.IsFinite(lambdaB) && double.IsFinite(lambdaC);
    }

    /// <summary>
    /// The pre-displacement trimmed-Area continuity proof. It starts from the shared shape validation and
    /// then requires every supplied (u,v) to reproduce its current actual vertex on the owning original
    /// source BrepFace surface within the owning world tolerance. The conformed trimmed entry is consumed
    /// before any displacement (IP-07 boundary-conform changes topology, not geometry), so the supplied chart
    /// is a pre-displace fact and the source surface PointAt must still reproduce the current vertex. This
    /// rejects a finite, in-domain but wrong chart; it is not a nearest/Project/Pull or reparameterization
    /// step, and it is deliberately not applied to a post-displacement mesh.
    /// </summary>
    private static bool TryValidateConformedBrepTrimmedChart(
        Brep sourceBrep,
        Mesh current,
        IReadOnlyList<int> sourceFaceIndexByCurrentFace,
        IReadOnlyList<Point2d> sourceParameterByCurrentVertex,
        double absoluteTolerance,
        out int[] sourceFaceByFace,
        out int[] sourceFaceByVertex,
        out Point2d[] parameterByVertex)
    {
        if (!TryValidateConformedBrepBoundaryChart(
                current,
                sourceFaceIndexByCurrentFace,
                sourceParameterByCurrentVertex,
                out sourceFaceByFace,
                out sourceFaceByVertex,
                out parameterByVertex))
        {
            return false;
        }

        for (var vertex = 0; vertex < current.Vertices.Count; vertex++)
        {
            var sourceFaceIndex = sourceFaceByVertex[vertex];
            if (sourceFaceIndex < 0 || sourceFaceIndex >= sourceBrep.Faces.Count)
            {
                return false;
            }

            var surface = sourceBrep.Faces[sourceFaceIndex].UnderlyingSurface();
            if (surface is null)
            {
                return false;
            }

            var parameter = parameterByVertex[vertex];
            if (surface.PointAt(parameter.X, parameter.Y).DistanceTo(current.Vertices.Point3dAt(vertex)) >
                absoluteTolerance)
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// The one shared Brep Boundary core. It consumes the frozen W6 steps as original Curves and qualifies
    /// every native event against the current working Mesh before it is collected: the native
    /// <c>Intersection.CurveLine</c> line is infinite, so a point hit is an event only when it lies on the
    /// finite W6 step domain and reproduces the finite current topology edge within the owning world
    /// tolerance; an edge-aligned run is an overlap on the real common interval. A current face entered and
    /// left by one W6 step on two distinct strict-interior boundary events is
    /// <see cref="RegionMembership.Crossed"/> with an exact <see cref="RegionBoundaryHitKind.FaceInterior"/>
    /// arc; a strict-interior event is <see cref="RegionBoundaryHitKind.TopologyEdgeInterior"/> and an edge
    /// endpoint event canonicalizes to <see cref="RegionBoundaryHitKind.ExistingVertex"/>. The crossed current
    /// edges are the cut between the two banks, so their welded vertex degree is arbitrary and the banks are
    /// the native topology-edge face components that remain after removing the cut. A contour that only
    /// follows current topology edges is fully aligned: it gets hard Inside/Outside banks and EMPTY
    /// BoundaryComponents, so no midpoint hit is fabricated per the Owner W7 clarification. Ownership is
    /// resolved per event from the accepted source-face relation. Every qualified occurrence is retained;
    /// ambiguous ownership, a short-edge double endpoint, an unpaired/tangent arc, a mixed naked/manifold
    /// barrier, a non-manifold barrier edge, an off-barrier or on-crossed Seed and a non-separating side all
    /// fail closed.
    /// </summary>
    private static bool TryResolveBrepBoundaryCore(
        RegionBoundaryDefinition boundary,
        Brep? sourceBrep,
        Mesh mesh,
        int[] sourceFaceByFace,
        int[] sourceFaceByVertex,
        Point2d[] parameterByVertex,
        double absoluteTolerance,
        Dictionary<int, HashSet<int>>? cp1AlignedEdgesByStep,
        Dictionary<int, HashSet<int>>? cp1AlignedH0EdgesByStep,
        HashSet<int>? cp1CertifiedSteps,
        out ResolvedRegion region)
    {
        region = default;
        RegionNativeGrounding.ValidateTolerance(absoluteTolerance);
        var steps = boundary.ClosedSourceConstraint.Steps;
        if (steps.Count == 0 ||
            sourceFaceByFace.Length != mesh.Faces.Count ||
            sourceFaceByVertex.Length != mesh.Vertices.Count ||
            parameterByVertex.Length != mesh.Vertices.Count ||
            mesh.TopologyEdges.Count == 0 ||
            mesh.TopologyVertices.Count == 0)
        {
            return false;
        }

        if (cp1CertifiedSteps is not null && cp1CertifiedSteps.Count != steps.Count)
        {
            return false;
        }

        const double edgeParameterEpsilon = 1.0e-9;
        var alignedEdges = new HashSet<int>();
        var occurrences = new List<BrepBoundaryEdgeOccurrence>();
        var occurrencesByEdge = new Dictionary<int, List<BrepBoundaryEdgeOccurrence>>();
        var faceEvents = new Dictionary<int, List<BrepBoundaryFaceEvent>>();

        for (var stepIndex = 0; stepIndex < steps.Count; stepIndex++)
        {
            var step = steps[stepIndex];
            var curve = step.Segment;
            if (curve is null)
            {
                return false;
            }

            var domain = curve.Domain;
            if (!(domain.Length > 0.0) || !double.IsFinite(domain.T0) || !double.IsFinite(domain.T1))
            {
                return false;
            }

            // Source-t units are native curve parameters and must be scaled to THIS step's finite domain;
            // the normalized edge-u domain stays a separate dimensionless check below.
            var sourceEpsilon = 1.0e-9 * domain.Length;

            if (cp1CertifiedSteps is not null)
            {
                if (!cp1CertifiedSteps.Contains(stepIndex) ||
                    cp1AlignedEdgesByStep is null ||
                    !cp1AlignedEdgesByStep.TryGetValue(stepIndex, out var c2Edges) ||
                    cp1AlignedH0EdgesByStep is null ||
                    !cp1AlignedH0EdgesByStep.TryGetValue(stepIndex, out var h0Edges) ||
                    c2Edges.Overlaps(h0Edges))
                {
                    return false;
                }

                foreach (var edge in c2Edges)
                {
                    if (edge < 0 || edge >= mesh.TopologyEdges.Count || !alignedEdges.Add(edge))
                    {
                        return false;
                    }
                }

                foreach (var edge in h0Edges)
                {
                    if (edge < 0 || edge >= mesh.TopologyEdges.Count || !alignedEdges.Add(edge))
                    {
                        return false;
                    }
                }

                // The CP1 step's complete source interval was partitioned into its H0 and C2 owners before
                // entering this shared core. Do not re-run the original curve against non-path facet edges.
                continue;
            }

            for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
            {
                if (cp1AlignedEdgesByStep is not null &&
                    cp1AlignedEdgesByStep.TryGetValue(stepIndex, out var cp1StepEdges) &&
                    cp1StepEdges.Contains(edgeIndex))
                {
                    // CP1 has already source-bound this exact W1 interval to this current native edge path.
                    // Only that edge/step pair bypasses analytic CurveLine overlap; every other edge retains
                    // the original strict qualification below.
                    alignedEdges.Add(edgeIndex);
                    continue;
                }

                var line = mesh.TopologyEdges.EdgeLine(edgeIndex);
                if (TryGetQualifiedAlignedLine(
                        curve, domain, line, absoluteTolerance,
                        out var alignedStart, out var alignedEnd))
                {
                    if (TryResolveBrepBoundaryOverlapOwner(
                            boundary, sourceBrep, sourceFaceByFace, mesh, edgeIndex,
                            stepIndex, curve, alignedStart, alignedEnd, absoluteTolerance))
                    {
                        alignedEdges.Add(edgeIndex);
                    }

                    // A finite collinear native subedge is an aligned contour carrier even when Rhino
                    // reports endpoint point events instead of an overlap interval. Without a certified
                    // owner, suppress those observations rather than publishing fabricated hits.
                    continue;
                }

                using var intersections = Intersection.CurveLine(
                    curve, line, absoluteTolerance, absoluteTolerance);
                if (intersections is null)
                {
                    continue;
                }

                foreach (var intersection in intersections)
                {
                    if (intersection.IsOverlap)
                    {
                        if (TryGetQualifiedAlignedOverlap(
                                curve, domain, line, intersection, absoluteTolerance,
                                out var overlapStart, out var overlapEnd, out var coversWholeEdge) &&
                            TryResolveBrepBoundaryOverlapOwner(
                                boundary, sourceBrep, sourceFaceByFace, mesh, edgeIndex,
                                stepIndex, curve, overlapStart, overlapEnd, absoluteTolerance))
                        {
                            if (!coversWholeEdge)
                            {
                                // A partial owned aligned span has no bounded one-sided partition in this
                                // solve-local graph: it is not a whole-edge barrier and must fail closed.
                                return false;
                            }

                            alignedEdges.Add(edgeIndex);
                        }

                        continue;
                    }

                    if (!intersection.IsPoint)
                    {
                        continue;
                    }

                    var sourceT = intersection.ParameterA;
                    if (!double.IsFinite(sourceT))
                    {
                        return false;
                    }

                    if (sourceT < domain.T0 - sourceEpsilon || sourceT > domain.T1 + sourceEpsilon)
                    {
                        // The native edge line is infinite; a hit outside the finite W6 step is not an event.
                        continue;
                    }

                    var classification = ClassifyBrepBoundaryPoint(
                        mesh,
                        edgeIndex,
                        line,
                        intersection.PointA,
                        intersection.PointB,
                        absoluteTolerance,
                        out var point,
                        out var edgeParameter,
                        out var topologyVertex);
                    if (classification == 0)
                    {
                        // The infinite line met the edge extension, not the finite current edge segment.
                        continue;
                    }

                    if (classification == 2)
                    {
                        // The point lies within tolerance of both current edge endpoints: not uniquely placeable.
                        return false;
                    }

                    if (topologyVertex >= 0 &&
                        (IsSourceStepEndpoint(step, sourceT, atStart: true) ||
                         IsSourceStepEndpoint(step, sourceT, atStart: false)))
                    {
                        // A facial source-step endpoint is a source locator for ownership, not a fabricated
                        // Mesh topology-edge hit. A true adjacent-step junction in an edge interior remains
                        // eligible and is normalized by AddBrepBoundaryOccurrence below.
                        continue;
                    }

                    if (topologyVertex >= 0 &&
                        TryRegisterAlignedIncidentEdge(
                            boundary, sourceBrep, sourceFaceByFace, mesh, topologyVertex, alignedEdges,
                            stepIndex, curve, domain, absoluteTolerance))
                    {
                        // A native vertex on an aligned contour subedge is carried by that subedge; an
                        // incident non-aligned edge must not turn the same contour point into a residual hit.
                        continue;
                    }

                    var sourcePoint = curve.PointAt(sourceT);
                    if (!sourcePoint.IsValid || sourcePoint.DistanceTo(point) > absoluteTolerance)
                    {
                        // The native source parameter must reproduce the finite event point; no world-only
                        // coordinate coincidence can grant ownership or a barrier event.
                        continue;
                    }

                    var directed = step.Reversed ? domain.T1 - sourceT : sourceT - domain.T0;
                    var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
                    if (connected is null || connected.Length == 0)
                    {
                        continue;
                    }

                    var acceptedSpans = new List<int>();
                    var pendingFaceEvents = new List<(int Face, BrepBoundaryFaceEvent Event)>();
                    foreach (var face in connected)
                    {
                        if (face < 0 || face >= mesh.Faces.Count)
                        {
                            return false;
                        }

                        var ownership = ResolveBrepBoundaryFaceSpan(
                            boundary, sourceBrep, sourceFaceByFace, stepIndex, face, sourceT, out var spanIndex);
                        if (ownership == 0)
                        {
                            continue;
                        }

                        if (ownership == 2)
                        {
                            return false;
                        }

                        AddUnique(acceptedSpans, spanIndex);
                        if (topologyVertex < 0)
                        {
                            pendingFaceEvents.Add((
                                face,
                                new BrepBoundaryFaceEvent(
                                    edgeIndex, sourceT, directed, spanIndex, point, sourcePoint, topologyVertex,
                                    stepIndex)));
                        }
                        else if (TryProveVertexIncidentFaceSector(
                                     mesh, face, topologyVertex, curve, sourceT, sourcePoint, absoluteTolerance,
                                     out var vertexPoint))
                        {
                            // A source-interior parameter landing exactly on a topology vertex is a private
                            // face endpoint only where the actual facet triangle proves a proper interior
                            // sector across the source line at that vertex. The public hit stays the single
                            // ExistingVertex; no TopologyEdgeInterior is fabricated here.
                            pendingFaceEvents.Add((
                                face,
                                new BrepBoundaryFaceEvent(
                                    edgeIndex, sourceT, directed, spanIndex, vertexPoint, sourcePoint,
                                    topologyVertex, stepIndex)));
                        }
                    }

                    if (acceptedSpans.Count == 0)
                    {
                        // An unrelated native edge hit is not an occurrence and cannot affect parity.
                        continue;
                    }

                    // Ownership is complete before either collector is changed. This keeps an ambiguous or
                    // unowned native coincidence from becoming a barrier or a published hit.
                    foreach (var pending in pendingFaceEvents)
                    {
                        var faceKey = pending.Face;
                        if (!faceEvents.TryGetValue(faceKey, out var events))
                        {
                            events = new List<BrepBoundaryFaceEvent>();
                            faceEvents.Add(faceKey, events);
                        }

                        // A topology vertex is an endpoint of several incident native edges, so the same real
                        // crossing can be observed once per edge. Canonicalize that duplicate by the original
                        // step and its native segment t at the actual vertex, never by rounded coordinates.
                        var duplicate = false;
                        if (pending.Event.TopologyVertex >= 0)
                        {
                            foreach (var existing in events)
                            {
                                if (existing.TopologyVertex == pending.Event.TopologyVertex &&
                                    existing.StepIndex == pending.Event.StepIndex &&
                                    existing.SpanIndex == pending.Event.SpanIndex &&
                                    existing.SourceT == pending.Event.SourceT)
                                {
                                    duplicate = true;
                                    break;
                                }
                            }
                        }

                        if (!duplicate)
                        {
                            events.Add(pending.Event);
                        }
                    }

                    foreach (var sourceSpanIndex in acceptedSpans)
                    {
                        AddBrepBoundaryOccurrence(
                            boundary, occurrencesByEdge, occurrences, edgeIndex, stepIndex, sourceSpanIndex,
                            sourceT, directed, point, sourcePoint, edgeParameter, topologyVertex,
                            edgeParameterEpsilon, absoluteTolerance);
                    }

                }
            }
        }

        if (alignedEdges.Count == 0 && occurrencesByEdge.Count == 0)
        {
            return false;
        }

        // An aligned overlap is a whole-edge separation by construction. A strict point occurrence is a cut
        // location only: its native edge is split into open parameter subintervals for fragment association.
        // Their welded vertex degree is arbitrary, so no fixed vertex-degree closure premise is applied.
        var pointCutParametersByEdge = new Dictionary<int, List<double>>();
        foreach (var pair in occurrencesByEdge)
        {
            var pointCuts = new List<double>();
            foreach (var occurrence in pair.Value)
            {
                if (occurrence.TopologyVertex < 0 && !pointCuts.Contains(occurrence.EdgeParameter))
                {
                    pointCuts.Add(occurrence.EdgeParameter);
                }
            }

            if (pointCuts.Count > 0)
            {
                pointCuts.Sort();
                pointCutParametersByEdge.Add(pair.Key, pointCuts);
            }
        }

        // Strict point occurrences are cut locations, never whole-edge barriers. Keep the native event
        // edges only for ExistingVertex normalization; aligned overlaps alone carry whole-edge barrier
        // semantics and the side witness below. This prevents odd point parity from suppressing the open
        // subintervals used by the certified fragment selector.
        var eventEdges = new HashSet<int>(alignedEdges);
        eventEdges.UnionWith(occurrencesByEdge.Keys);

        var oneFaceBarriers = 0;
        var twoFaceBarriers = 0;
        foreach (var edge in alignedEdges)
        {
            var connected = mesh.TopologyEdges.GetConnectedFaces(edge);
            var count = connected?.Length ?? 0;
            if (count == 1)
            {
                oneFaceBarriers++;
            }
            else if (count == 2)
            {
                twoFaceBarriers++;
            }
            else
            {
                return false;
            }
        }

        if (oneFaceBarriers > 0 && twoFaceBarriers > 0)
        {
            return false;
        }

        // Pair each face's contour events into arcs. Events are grouped per face (not per step) so a legal
        // in-facet adjacent-Step split is paired, while independent crossings remain distinct.
        var arcsByFace = new Dictionary<int, List<BrepBoundaryArc>>();
        var intervals = new List<BrepBoundaryInterval>();
        foreach (var pair in faceEvents)
        {
            var face = pair.Key;
            var events = pair.Value;
            if (events.Count == 0)
            {
                continue;
            }

            if ((events.Count & 1) != 0)
            {
                // A lone strict-interior boundary event cannot be a paired entering/leaving arc.
                return false;
            }

            events.Sort(BrepBoundaryFaceEvent.Compare);
            var faceArcs = new List<BrepBoundaryArc>();
            for (var index = 0; index + 1 < events.Count; index += 2)
            {
                var entry = events[index];
                var exit = events[index + 1];
                if (entry.Point.DistanceTo(exit.Point) <= absoluteTolerance)
                {
                    // A tangent/degenerate arc through the same physical location is ambiguous.
                    return false;
                }

                var arc = BuildBrepBoundaryFaceArc(boundary, face, entry, exit, absoluteTolerance);
                if (arc is null)
                {
                    return false;
                }

                faceArcs.Add(arc);
                intervals.AddRange(arc.Segments);
            }

            arcsByFace.Add(face, faceArcs);
        }

        if (arcsByFace.Count > 0 && intervals.Count == 0)
        {
            return false;
        }

        // One solve-local fragment graph: one whole node for an uncut Triangle, two signed nodes for a
        // Triangle carrying exactly one certified straight chord. A Quad, a multi-arc facet or an
        // unqualified chord ancestry fails closed; the source Mesh is never re-triangulated.
        var cutFaces = new bool[mesh.Faces.Count];
        var chordsByFace = new BrepBoundaryChord?[mesh.Faces.Count];
        foreach (var pair in arcsByFace)
        {
            if (pair.Value.Count != 1)
            {
                return false;
            }

            var arc = pair.Value[0];
            if (!TryCertifyBrepBoundaryChord(
                    mesh, pair.Key, arc.Entry.Point, arc.Exit.Point, absoluteTolerance, out var chord))
            {
                return false;
            }

            cutFaces[pair.Key] = true;
            chordsByFace[pair.Key] = chord;
        }

        // Only a native-edge position that is this face-chord's own original W6 entry/exit (the same point
        // event on this edge, or the exact topology vertex of either endpoint) may later normalize a
        // weak-zero signed side to cut-zero. An unrelated native vertex or another face's W6 hit carries no
        // provenance for this chord and must fail closed.
        var certifiedCutsByFace = new Dictionary<int, List<(int Edge, double EdgeParameter, Point3d Point)>>();
        foreach (var pair in arcsByFace)
        {
            var arc = pair.Value[0];
            var cutsForFace = new List<(int Edge, double EdgeParameter, Point3d Point)>();
            var chordSpanKeys = new HashSet<(int Step, int Span)>();
            foreach (var segment in arc.Segments)
            {
                chordSpanKeys.Add((segment.StepIndex, segment.SpanIndex));
            }

            // Every original W6 point event of this chord's own source step/span is a certified cut where it
            // lands on a native edge. A different step/span or an unrelated native vertex is never certified.
            foreach (var edgePair in occurrencesByEdge)
            {
                foreach (var occurrence in edgePair.Value)
                {
                    if (occurrence.TopologyVertex < 0 &&
                        chordSpanKeys.Contains((occurrence.StepIndex, occurrence.SourceSpanIndex)))
                    {
                        cutsForFace.Add((edgePair.Key, occurrence.EdgeParameter, occurrence.Point));
                    }
                }
            }

            // Segment boundary events carry the exact topology-vertex identity and the adjacent-step junction
            // recovery for the outer entry/exit of a chord plus any certified in-facet junction.
            foreach (var segment in arc.Segments)
            {
                AddBrepBoundaryChordCut(
                    boundary, mesh, occurrencesByEdge, segment.Entry, segment.Entry.Point, edgeParameterEpsilon,
                    absoluteTolerance, cutsForFace);
                AddBrepBoundaryChordCut(
                    boundary, mesh, occurrencesByEdge, segment.Exit, segment.Exit.Point, edgeParameterEpsilon,
                    absoluteTolerance, cutsForFace);
            }

            certifiedCutsByFace.Add(pair.Key, cutsForFace);
        }

        var nodeBase = new int[mesh.Faces.Count];
        var nodeCount = 0;
        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            nodeBase[face] = nodeCount;
            nodeCount += cutFaces[face] ? 2 : 1;
        }

        var parent = new int[nodeCount];
        for (var index = 0; index < nodeCount; index++)
        {
            parent[index] = index;
        }

        for (var edgeIndex = 0; edgeIndex < mesh.TopologyEdges.Count; edgeIndex++)
        {
            // An aligned overlap is a whole-edge barrier and has no union. A strict point occurrence splits
            // its native edge into open parameter subintervals that still connect the incident fragments.
            if (alignedEdges.Contains(edgeIndex))
            {
                continue;
            }

            var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
            var faceCount = connected?.Length ?? 0;
            if (faceCount == 0 || faceCount == 1)
            {
                // A naked boundary has no cross-face union; an empty adjacency has nothing to connect.
                continue;
            }

            if (faceCount != 2)
            {
                return false;
            }

            var first = connected![0];
            var second = connected[1];
            var cuts = new List<double> { 0.0, 1.0 };
            if (pointCutParametersByEdge.TryGetValue(edgeIndex, out var pointCuts))
            {
                foreach (var cut in pointCuts)
                {
                    if (!double.IsFinite(cut) || cut < -edgeParameterEpsilon || cut > 1.0 + edgeParameterEpsilon)
                    {
                        return false;
                    }

                    if (cut <= edgeParameterEpsilon || cut >= 1.0 - edgeParameterEpsilon)
                    {
                        continue;
                    }

                    cuts.Add(cut);
                }
            }

            cuts.Sort();
            for (var index = 1; index < cuts.Count; index++)
            {
                if (cuts[index] - cuts[index - 1] <= edgeParameterEpsilon)
                {
                    // No clamp and no merged partition: a degenerate subinterval is ambiguous.
                    return false;
                }
            }

            var edgeLine = mesh.TopologyEdges.EdgeLine(edgeIndex);
            for (var index = 0; index + 1 < cuts.Count; index++)
            {
                var intervalStart = edgeLine.PointAt(cuts[index]);
                var intervalEnd = edgeLine.PointAt(cuts[index + 1]);
                // A weak-zero subinterval endpoint is cut-zero only when it is this face-chord's own
                // original W6 entry/exit here. The certificate is computed per (face, edge, endpoint); it
                // is never a constant. An uncertified weak zero stays world-tolerance uncertainty and the
                // pair of per-face side proofs below must both succeed before either fragment is unioned.
                if (!TryResolveBrepBoundaryFragmentSide(
                        chordsByFace[first], intervalStart, intervalEnd, absoluteTolerance,
                        IsCertifiedBrepBoundaryChordCut(
                            certifiedCutsByFace, first, edgeIndex, cuts[index], intervalStart,
                            absoluteTolerance, edgeParameterEpsilon),
                        IsCertifiedBrepBoundaryChordCut(
                            certifiedCutsByFace, first, edgeIndex, cuts[index + 1], intervalEnd,
                            absoluteTolerance, edgeParameterEpsilon),
                        out var firstSide) ||
                    !TryResolveBrepBoundaryFragmentSide(
                        chordsByFace[second], intervalStart, intervalEnd, absoluteTolerance,
                        IsCertifiedBrepBoundaryChordCut(
                            certifiedCutsByFace, second, edgeIndex, cuts[index], intervalStart,
                            absoluteTolerance, edgeParameterEpsilon),
                        IsCertifiedBrepBoundaryChordCut(
                            certifiedCutsByFace, second, edgeIndex, cuts[index + 1], intervalEnd,
                            absoluteTolerance, edgeParameterEpsilon),
                        out var secondSide))
                {
                    return false;
                }

                Union(
                    parent,
                    BrepBoundaryFragmentNode(nodeBase, cutFaces, first, firstSide),
                    BrepBoundaryFragmentNode(nodeBase, cutFaces, second, secondSide));
            }
        }

        // The working Mesh can legitimately carry more than one disconnected native shell. The unique shell
        // owning accepted aligned source edges and any qualified cut faces is the target; a complete uncut
        // shell is published Outside without being unioned into the bank partition or losing faces.
        var shellByFace = BuildMeshFaceComponents(mesh, new HashSet<int>());
        var targetShell = -1;

        // Accepted aligned source edges identify the target shell even when the complete boundary is already
        // native-aligned and therefore has no cut face. When both forms of evidence exist, they must name the
        // same native shell; unrelated complete shells stay outside the target bank partition.
        foreach (var edge in alignedEdges)
        {
            var incidentFaces = mesh.TopologyEdges.GetConnectedFaces(edge);
            if (incidentFaces is null || incidentFaces.Length == 0)
            {
                return false;
            }

            foreach (var face in incidentFaces)
            {
                if (face < 0 || face >= mesh.Faces.Count)
                {
                    return false;
                }

                var shell = Find(shellByFace, face);
                if (targetShell < 0)
                {
                    targetShell = shell;
                }
                else if (targetShell != shell)
                {
                    return false;
                }
            }
        }

        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            if (!cutFaces[face])
            {
                continue;
            }

            var shell = Find(shellByFace, face);
            if (targetShell < 0)
            {
                targetShell = shell;
            }
            else if (targetShell != shell)
            {
                // Cuts on two different native shells cannot share one bank partition.
                return false;
            }
        }

        if (targetShell < 0)
        {
            return false;
        }

        var bankRoots = new List<int>();
        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            if (Find(shellByFace, face) != targetShell)
            {
                continue;
            }

            AddUnique(bankRoots, Find(parent, nodeBase[face]));
            if (cutFaces[face])
            {
                AddUnique(bankRoots, Find(parent, nodeBase[face] + 1));
            }
        }

        int insideRoot;
        if (oneFaceBarriers > 0)
        {
            if (bankRoots.Count != 1 || boundary.SideWitness.Outcome != RegionBoundarySideOutcome.UniqueSide)
            {
                return false;
            }

            insideRoot = bankRoots[0];
        }
        else
        {
            if (bankRoots.Count != 2 ||
                boundary.SideWitness.Outcome != RegionBoundarySideOutcome.Seeded ||
                boundary.SideWitness.Seed is not { } seed ||
                !TryResolveBrepBoundarySeedBank(
                    mesh, seed, absoluteTolerance, parent, nodeBase, cutFaces, chordsByFace, out var seedRoot) ||
                !ContainsRoot(bankRoots, seedRoot))
            {
                return false;
            }

            insideRoot = seedRoot;
        }

        var membership = new RegionMembership[mesh.Faces.Count];
        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            membership[face] = cutFaces[face]
                ? RegionMembership.Crossed
                : Find(parent, nodeBase[face]) == insideRoot
                    ? RegionMembership.Inside
                    : RegionMembership.Outside;
        }

        if (!TryBuildBrepBoundaryComponents(
                boundary, sourceBrep, mesh, sourceFaceByFace, occurrences, eventEdges, alignedEdges, intervals,
                absoluteTolerance, out var components))
        {
            return false;
        }

        region = new ResolvedRegion(membership, components);
        return true;
    }

    /// <summary>
    /// Qualifies one native overlap event against the finite W6 step and the finite current edge: the
    /// overlap must be a real finite interval and at least one finite current edge endpoint must lie on the
    /// finite W6 step within tolerance. An overlap that only exists on the infinite edge line, far from the
    /// W6 contour, is not an aligned barrier.
    /// </summary>
    private static bool TryGetQualifiedAlignedOverlap(
        Curve curve,
        Interval domain,
        Line line,
        IntersectionEvent intersection,
        double tolerance,
        out double sourceStart,
        out double sourceEnd,
        out bool coversWholeEdge)
    {
        sourceStart = 0.0;
        sourceEnd = 0.0;
        coversWholeEdge = false;
        var overlapA = intersection.OverlapA;
        var overlapB = intersection.OverlapB;
        if (!overlapA.IsValid ||
            !overlapB.IsValid ||
            !double.IsFinite(overlapA.T0) ||
            !double.IsFinite(overlapA.T1) ||
            !double.IsFinite(overlapB.T0) ||
            !double.IsFinite(overlapB.T1) ||
            Math.Abs(overlapA.T1 - overlapA.T0) <= 0.0)
        {
            return false;
        }

        sourceStart = Math.Min(overlapA.T0, overlapA.T1);
        sourceEnd = Math.Max(overlapA.T0, overlapA.T1);
        var domainEpsilon = 1.0e-9 * Math.Abs(domain.Length);
        if (sourceStart < domain.T0 - domainEpsilon || sourceEnd > domain.T1 + domainEpsilon)
        {
            return false;
        }

        var sourceStartPoint = curve.PointAt(sourceStart);
        var sourceEndPoint = curve.PointAt(sourceEnd);
        var overlapStartPoint = line.PointAt(overlapB.T0);
        var overlapEndPoint = line.PointAt(overlapB.T1);
        if (!sourceStartPoint.IsValid ||
            !sourceEndPoint.IsValid ||
            !overlapStartPoint.IsValid ||
            !overlapEndPoint.IsValid)
        {
            return false;
        }

        var sameDirection = sourceStartPoint.DistanceTo(overlapStartPoint) <= tolerance &&
                            sourceEndPoint.DistanceTo(overlapEndPoint) <= tolerance;
        var reverseDirection = sourceStartPoint.DistanceTo(overlapEndPoint) <= tolerance &&
                               sourceEndPoint.DistanceTo(overlapStartPoint) <= tolerance;
        if (!sameDirection && !reverseDirection)
        {
            return false;
        }

        var sourceMid = sourceStart + ((sourceEnd - sourceStart) * 0.5);
        var sourceMidPoint = curve.PointAt(sourceMid);
        if (!sourceMidPoint.IsValid || !IsPointOnFiniteCurve(curve, domain, sourceMidPoint, tolerance))
        {
            return false;
        }

        // Only a full-edge coincidence is a whole-edge barrier. A partial aligned span has no bounded partition
        // in this bounded G3 and its caller fails closed.
        var overlapLow = Math.Min(overlapB.T0, overlapB.T1);
        var overlapHigh = Math.Max(overlapB.T0, overlapB.T1);
        coversWholeEdge = overlapLow <= 1.0e-9 && overlapHigh >= 1.0 - 1.0e-9;
        return true;
    }

    /// <summary>
    /// Recognizes a directly certified linear source/edge coincidence when Rhino reports only endpoint point
    /// events instead of an overlap interval. This is intentionally limited to a LineCurve with both finite
    /// endpoints matching the finite native edge; no curved or sampled coincidence is inferred.
    /// </summary>
    private static bool TryGetQualifiedAlignedLine(
        Curve curve,
        Interval domain,
        Line line,
        double tolerance,
        out double sourceStart,
        out double sourceEnd)
    {
        sourceStart = 0.0;
        sourceEnd = 0.0;
        if (curve is not LineCurve ||
            !double.IsFinite(domain.T0) || !double.IsFinite(domain.T1) ||
            !(domain.T1 > domain.T0))
        {
            return false;
        }

        var domainEpsilon = 1.0e-9 * Math.Abs(domain.Length);
        if (!curve.ClosestPoint(line.From, out var lineStartParameter) ||
            !curve.ClosestPoint(line.To, out var lineEndParameter) ||
            !double.IsFinite(lineStartParameter) || !double.IsFinite(lineEndParameter) ||
            lineStartParameter < domain.T0 - domainEpsilon || lineStartParameter > domain.T1 + domainEpsilon ||
            lineEndParameter < domain.T0 - domainEpsilon || lineEndParameter > domain.T1 + domainEpsilon)
        {
            return false;
        }

        var projectedStart = curve.PointAt(lineStartParameter);
        var projectedEnd = curve.PointAt(lineEndParameter);
        if (!projectedStart.IsValid || !projectedEnd.IsValid ||
            projectedStart.DistanceTo(line.From) > tolerance ||
            projectedEnd.DistanceTo(line.To) > tolerance ||
            Math.Abs(lineStartParameter - lineEndParameter) <= 1.0e-12)
        {
            return false;
        }

        sourceStart = Math.Min(lineStartParameter, lineEndParameter);
        sourceEnd = Math.Max(lineStartParameter, lineEndParameter);
        return true;
    }

    /// <summary>
    /// True when <paramref name="point"/> reproduces the finite W6 step within tolerance at a parameter that
    /// lies on the step's own domain.
    /// </summary>
    private static bool IsPointOnFiniteCurve(Curve curve, Interval domain, Point3d point, double tolerance)
    {
        if (!curve.ClosestPoint(point, out var parameter))
        {
            return false;
        }

        var domainEpsilon = 1.0e-9 * Math.Abs(domain.Length);
        if (parameter < domain.T0 - domainEpsilon || parameter > domain.T1 + domainEpsilon)
        {
            return false;
        }

        return curve.PointAt(parameter).DistanceTo(point) <= tolerance;
    }

    /// <summary>
    /// Proves that an aligned overlap has at least one stable, accepted incident source owner across its
    /// complete native source interval before the aligned edge is published. A world-only line coincidence,
    /// an unrelated edge, an ambiguous chain span or an owner that changes inside the overlap is ignored.
    /// </summary>
    private static bool TryResolveBrepBoundaryOverlapOwner(
        RegionBoundaryDefinition boundary,
        Brep? sourceBrep,
        int[] sourceFaceByFace,
        Mesh mesh,
        int edgeIndex,
        int stepIndex,
        Curve curve,
        double sourceStart,
        double sourceEnd,
        double tolerance)
    {
        var connected = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
        if (connected is null || connected.Length == 0)
        {
            return false;
        }

        var sourceMid = sourceStart + ((sourceEnd - sourceStart) * 0.5);
        var samples = new[] { sourceStart, sourceMid, sourceEnd };
        var stableOwners = new HashSet<(int Face, int Span)>();
        var firstSample = true;
        foreach (var sourceT in samples)
        {
            var sourcePoint = curve.PointAt(sourceT);
            if (!sourcePoint.IsValid)
            {
                return false;
            }

            var sampleOwners = new HashSet<(int Face, int Span)>();
            foreach (var face in connected)
            {
                if (face < 0 || face >= mesh.Faces.Count)
                {
                    return false;
                }

                var ownership = ResolveBrepBoundaryFaceSpan(
                    boundary, sourceBrep, sourceFaceByFace, stepIndex, face, sourceT, out var spanIndex);
                if (ownership == 2)
                {
                    return false;
                }

                if (ownership == 1)
                {
                    sampleOwners.Add((face, spanIndex));
                }
            }

            if (sampleOwners.Count == 0)
            {
                return false;
            }

            if (firstSample)
            {
                stableOwners.UnionWith(sampleOwners);
                firstSample = false;
            }
            else
            {
                stableOwners.IntersectWith(sampleOwners);
            }

            if (stableOwners.Count == 0)
            {
                return false;
            }
        }

        return stableOwners.Count > 0;
    }

    private static bool TryRegisterAlignedIncidentEdge(
        RegionBoundaryDefinition boundary,
        Brep? sourceBrep,
        int[] sourceFaceByFace,
        Mesh mesh,
        int topologyVertex,
        HashSet<int> alignedEdges,
        int stepIndex,
        Curve curve,
        Interval domain,
        double tolerance)
    {
        if (topologyVertex < 0 || topologyVertex >= mesh.TopologyVertices.Count)
        {
            return false;
        }

        foreach (var incidentEdge in mesh.TopologyVertices.ConnectedEdges(topologyVertex))
        {
            if (alignedEdges.Contains(incidentEdge))
            {
                return true;
            }

            var line = mesh.TopologyEdges.EdgeLine(incidentEdge);
            if (!TryGetQualifiedAlignedLine(
                    curve, domain, line, tolerance, out var sourceStart, out var sourceEnd) ||
                !TryResolveBrepBoundaryOverlapOwner(
                    boundary, sourceBrep, sourceFaceByFace, mesh, incidentEdge, stepIndex,
                    curve, sourceStart, sourceEnd, tolerance))
            {
                continue;
            }

            alignedEdges.Add(incidentEdge);
            return true;
        }

        return false;
    }

    /// <summary>
    /// Classifies one native point event against the finite current topology edge. Returns 0 when the point is
    /// an infinite-line artefact outside the finite edge segment, 2 when it lies within tolerance of both
    /// endpoints (not uniquely placeable), and 1 otherwise with the canonical point, the finite edge parameter
    /// and the exact topology vertex (or -1 for an interior crossing).
    /// </summary>
    private static int ClassifyBrepBoundaryPoint(
        Mesh mesh,
        int edgeIndex,
        Line line,
        Point3d curvePoint,
        Point3d linePoint,
        double tolerance,
        out Point3d canonical,
        out double edgeParameter,
        out int topologyVertex)
    {
        canonical = default;
        edgeParameter = 0.0;
        topologyVertex = -1;

        // A valid event is one common point: the finite W6 step point and the (possibly infinite) edge-line
        // point must actually agree before the point is placed on the finite current edge.
        if (curvePoint.DistanceTo(linePoint) > tolerance)
        {
            return 0;
        }

        var rawParameter = line.ClosestParameter(linePoint);
        if (!double.IsFinite(rawParameter) || rawParameter < 0.0 || rawParameter > 1.0)
        {
            // A finite edge parameter outside the native segment is an invalid event, never a substituted endpoint.
            return 0;
        }

        var projected = line.PointAt(rawParameter);
        if (linePoint.DistanceTo(projected) > tolerance)
        {
            return 0;
        }

        var pair = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
        var first = TopologyVertexPoint(mesh, pair.I);
        var second = TopologyVertexPoint(mesh, pair.J);
        var nearFirst = linePoint.DistanceTo(first) <= tolerance;
        var nearSecond = linePoint.DistanceTo(second) <= tolerance;
        if (nearFirst && nearSecond)
        {
            return 2;
        }

        if (nearFirst)
        {
            topologyVertex = pair.I;
        }
        else if (nearSecond)
        {
            topologyVertex = pair.J;
        }
        else
        {
            edgeParameter = rawParameter;
        }

        canonical = projected;
        return 1;
    }

    /// <summary>
    /// Resolves one collected event's owning current face against the accepted W6 source relation. Returns 0
    /// when the face is not a legal owner of the event, 2 when the ownership is ambiguous (a face-chain point
    /// inside more than one claimed span), and 1 otherwise with the exact span index (-1 for non-chain
    /// relations).
    /// </summary>
    private static int ResolveBrepBoundaryFaceSpan(
        RegionBoundaryDefinition boundary,
        Brep? sourceBrep,
        int[] sourceFaceByFace,
        int stepIndex,
        int face,
        double sourceT,
        out int spanIndex)
    {
        spanIndex = -1;
        var relation = boundary.ClosedSourceConstraint.Steps[stepIndex].Relation;
        var owner = sourceFaceByFace[face];
        switch (relation.Kind)
        {
            case RegionAcceptedRelationKind.BrepFace:
                return owner == relation.SourceIndex ? 1 : 0;
            case RegionAcceptedRelationKind.BrepFaceChain:
                var matched = -1;
                for (var index = 0; index < relation.SpanAnchors.Count; index++)
                {
                    var anchor = relation.SpanAnchors[index];
                    if (sourceT < anchor.Start || sourceT > anchor.End)
                    {
                        continue;
                    }

                    if (anchor.SourceIndex != owner)
                    {
                        return 0;
                    }

                    if (matched >= 0)
                    {
                        return 2;
                    }

                    matched = index;
                }

                if (matched < 0)
                {
                    return 0;
                }

                spanIndex = matched;
                return 1;
            case RegionAcceptedRelationKind.BrepEdge:
                if (sourceBrep is not { } brep ||
                    relation.SourceIndex < 0 ||
                    relation.SourceIndex >= brep.Edges.Count)
                {
                    // Without the frozen original source Brep (or with an out-of-range edge index) there is
                    // no native adjacency proof of an exact source-edge owner, so the owner is rejected
                    // rather than fabricated.
                    return 0;
                }

                foreach (var adjacent in brep.Edges[relation.SourceIndex].AdjacentFaces())
                {
                    if (adjacent == owner)
                    {
                        return 1;
                    }
                }

                return 0;
            default:
                return 0;
        }
    }

    private static void AddBrepBoundaryOccurrence(
        RegionBoundaryDefinition boundary,
        Dictionary<int, List<BrepBoundaryEdgeOccurrence>> occurrencesByEdge,
        List<BrepBoundaryEdgeOccurrence> occurrences,
        int edgeIndex,
        int stepIndex,
        int sourceSpanIndex,
        double sourceT,
        double directedParameter,
        Point3d point,
        Point3d sourcePoint,
        double edgeParameter,
        int topologyVertex,
        double edgeParameterEpsilon,
        double tolerance)
    {
        if (!occurrencesByEdge.TryGetValue(edgeIndex, out var edgeOccurrences))
        {
            edgeOccurrences = new List<BrepBoundaryEdgeOccurrence>();
            occurrencesByEdge.Add(edgeIndex, edgeOccurrences);
        }

        foreach (var occurrence in edgeOccurrences)
        {
            if (occurrence.StepIndex == stepIndex &&
                occurrence.SourceSpanIndex == sourceSpanIndex &&
                occurrence.SourceT == sourceT &&
                occurrence.EdgeParameter == edgeParameter)
            {
                return;
            }

            // Adjacent W6 steps can meet at one source endpoint while the native mesh places that point in
            // the strict interior of one topology edge. That certified junction is one real crossing, not
            // two parity events. The endpoint/source identity proof below deliberately runs only for
            // adjacent traversal steps; nearby independent crossings are never merged by tolerance alone.
            if (Math.Abs(occurrence.EdgeParameter - edgeParameter) <= edgeParameterEpsilon &&
                occurrence.TopologyVertex == topologyVertex &&
                IsCertifiedAdjacentSourceStepJunction(
                    boundary, occurrence, stepIndex, sourceSpanIndex, sourceT, sourcePoint, point, tolerance))
            {
                return;
            }
        }

        var addedOccurrence = new BrepBoundaryEdgeOccurrence(
            stepIndex, sourceSpanIndex, sourceT, directedParameter, edgeIndex, point, sourcePoint,
            edgeParameter, topologyVertex);
        edgeOccurrences.Add(addedOccurrence);
        occurrences.Add(addedOccurrence);
    }

    private static bool IsCertifiedAdjacentSourceStepJunction(
        RegionBoundaryDefinition boundary,
        BrepBoundaryEdgeOccurrence existing,
        int stepIndex,
        int sourceSpanIndex,
        double sourceT,
        Point3d sourcePoint,
        Point3d point,
        double tolerance)
    {
        var steps = boundary.ClosedSourceConstraint.Steps;
        if (steps.Count < 2 || existing.StepIndex < 0 || existing.StepIndex >= steps.Count ||
            stepIndex < 0 || stepIndex >= steps.Count || existing.StepIndex == stepIndex ||
            existing.SourceSpanIndex != sourceSpanIndex ||
            !existing.SourcePoint.IsValid || !sourcePoint.IsValid ||
            existing.SourcePoint.DistanceTo(sourcePoint) > tolerance ||
            existing.Point.DistanceTo(point) > tolerance)
        {
            return false;
        }

        var existingStep = steps[existing.StepIndex];
        var currentStep = steps[stepIndex];
        var existingDomain = existingStep.Segment.Domain;
        var currentDomain = currentStep.Segment.Domain;
        if (!double.IsFinite(existingDomain.T0) || !double.IsFinite(existingDomain.T1) ||
            !double.IsFinite(currentDomain.T0) || !double.IsFinite(currentDomain.T1) ||
            !existingDomain.IncludesParameter(existing.SourceT) ||
            !currentDomain.IncludesParameter(sourceT))
        {
            return false;
        }

        var existingDirected = existingStep.Reversed
            ? existingDomain.T1 - existing.SourceT
            : existing.SourceT - existingDomain.T0;
        var currentDirected = currentStep.Reversed
            ? currentDomain.T1 - sourceT
            : sourceT - currentDomain.T0;
        if (!double.IsFinite(existingDirected) || !double.IsFinite(currentDirected) ||
            existingDirected != existing.DirectedParameter)
        {
            return false;
        }

        var currentFollowsExisting =
            (existing.StepIndex + 1) % steps.Count == stepIndex &&
            IsSourceStepEndpoint(existingStep, existing.SourceT, atStart: false) &&
            IsSourceStepEndpoint(currentStep, sourceT, atStart: true);
        var existingFollowsCurrent =
            (stepIndex + 1) % steps.Count == existing.StepIndex &&
            IsSourceStepEndpoint(currentStep, sourceT, atStart: false) &&
            IsSourceStepEndpoint(existingStep, existing.SourceT, atStart: true);
        return currentFollowsExisting || existingFollowsCurrent;
    }

    private static bool IsSourceStepEndpoint(
        RegionBoundarySourceStep step,
        double sourceT,
        bool atStart)
    {
        // Each original W6 step carries its own native domain: a fixed absolute source-t floor would treat a
        // genuine interior parameter on a short domain as an endpoint.
        var domain = step.Segment.Domain;
        var epsilon = 1.0e-9 * Math.Abs(domain.Length);
        var endpoint = atStart == step.Reversed ? domain.T1 : domain.T0;
        return Math.Abs(sourceT - endpoint) <= epsilon;
    }

    /// <summary>
    /// Resolves the unique fragment/whole node containing the W4-B Seed. A cut triangle requires the Seed to
    /// lie strictly off its certified chord by world-length signed distance; a Seed on the real cut, on an
    /// ambiguous fragment boundary, or spanning two distinct banks fails closed.
    /// </summary>
    private static bool TryResolveBrepBoundarySeedBank(
        Mesh mesh,
        Point3d seed,
        double tolerance,
        int[] parent,
        int[] nodeBase,
        bool[] cutFaces,
        BrepBoundaryChord?[] chordsByFace,
        out int seedRoot)
    {
        seedRoot = -1;
        var candidates = new List<int>();
        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            if (!IsPointOnMeshFace(mesh, face, seed, tolerance))
            {
                continue;
            }

            if (cutFaces[face])
            {
                if (chordsByFace[face] is not { } chord)
                {
                    return false;
                }

                var signedDistance = chord.SignedDistance(seed);
                if (!double.IsFinite(signedDistance) || Math.Abs(signedDistance) <= tolerance)
                {
                    // A Seed on the real cut chord is not a bank witness.
                    return false;
                }

                AddUnique(
                    candidates,
                    Find(parent, signedDistance > 0.0 ? nodeBase[face] + 1 : nodeBase[face]));
            }
            else
            {
                AddUnique(candidates, Find(parent, nodeBase[face]));
            }
        }

        if (candidates.Count != 1)
        {
            return false;
        }

        seedRoot = candidates[0];
        return true;
    }

    /// <summary>
    /// Certifies one effective straight chord through a non-degenerate triangle: both endpoints must lie on
    /// the facet plane and both clipped half-plane fragments must have strictly positive area. The route is
    /// bounded to a single straight chord on a real triangle; a quad or an unqualified ancestry fails closed.
    /// </summary>
    private static bool TryCertifyBrepBoundaryChord(
        Mesh mesh,
        int face,
        Point3d start,
        Point3d end,
        double tolerance,
        out BrepBoundaryChord chord)
    {
        chord = default;
        var meshFace = mesh.Faces.GetFace(face);
        if (meshFace.IsQuad)
        {
            return false;
        }

        var first = mesh.Vertices.Point3dAt(meshFace.A);
        var second = mesh.Vertices.Point3dAt(meshFace.B);
        var third = mesh.Vertices.Point3dAt(meshFace.C);
        var normal = Vector3d.CrossProduct(second - first, third - first);
        var chordVector = end - start;
        var normalLength = normal.Length;
        var chordLength = chordVector.Length;
        var maxEdge = Math.Max(
            (second - first).Length,
            Math.Max((third - second).Length, (first - third).Length));
        if (!double.IsFinite(normalLength) || !double.IsFinite(chordLength) || !double.IsFinite(maxEdge) ||
            maxEdge <= 0.0 || normalLength / maxEdge <= tolerance || chordLength <= tolerance)
        {
            return false;
        }

        if (!IsOnFacetPlane(first, normal, normalLength, start, tolerance) ||
            !IsOnFacetPlane(first, normal, normalLength, end, tolerance))
        {
            return false;
        }

        var triangle = new[] { first, second, third };
        if (!TryClipStrictlyPositiveArea(
                triangle, start, chordVector, normal, chordLength, normalLength, tolerance, positive: true) ||
            !TryClipStrictlyPositiveArea(
                triangle, start, chordVector, normal, chordLength, normalLength, tolerance, positive: false))
        {
            return false;
        }

        chord = new BrepBoundaryChord(start, end, normal, chordLength, normalLength);
        return true;
    }

    private static bool IsOnFacetPlane(
        Point3d origin, Vector3d normal, double normalLength, Point3d point, double tolerance)
    {
        var distance = Math.Abs((point - origin) * normal) / normalLength;
        return double.IsFinite(distance) && distance <= tolerance;
    }

    private static bool TryClipStrictlyPositiveArea(
        Point3d[] triangle,
        Point3d chordStart,
        Vector3d chord,
        Vector3d normal,
        double chordLength,
        double normalLength,
        double tolerance,
        bool positive)
    {
        var clipped = new List<Point3d>();
        for (var index = 0; index < triangle.Length; index++)
        {
            var current = triangle[index];
            var next = triangle[(index + 1) % triangle.Length];
            var currentSide = BrepBoundaryChord.Side(
                chordStart, chord, normal, chordLength, normalLength, current);
            var nextSide = BrepBoundaryChord.Side(
                chordStart, chord, normal, chordLength, normalLength, next);
            if (!double.IsFinite(currentSide) || !double.IsFinite(nextSide))
            {
                return false;
            }

            var keepCurrent = positive ? currentSide >= 0.0 : currentSide <= 0.0;
            var keepNext = positive ? nextSide >= 0.0 : nextSide <= 0.0;
            if (keepCurrent)
            {
                clipped.Add(current);
            }

            if (keepCurrent != keepNext)
            {
                var ratio = currentSide / (currentSide - nextSide);
                if (!double.IsFinite(ratio))
                {
                    return false;
                }

                clipped.Add(current + ((next - current) * ratio));
            }
        }

        if (clipped.Count < 3)
        {
            return false;
        }

        var accumulated = Vector3d.Zero;
        for (var index = 1; index + 1 < clipped.Count; index++)
        {
            accumulated += Vector3d.CrossProduct(
                clipped[index] - clipped[0], clipped[index + 1] - clipped[0]);
        }

        var area = 0.5 * accumulated.Length;
        var perimeter = 0.0;
        for (var index = 0; index < clipped.Count; index++)
        {
            perimeter += (clipped[(index + 1) % clipped.Count] - clipped[index]).Length;
        }

        if (!double.IsFinite(area) || !double.IsFinite(perimeter) || area <= 0.0 || perimeter <= 0.0)
        {
            return false;
        }

        // 2*Area/Perimeter is this clipped fragment's resolved world-length width floor. A raw positive L^2
        // area compared against the world tolerance cannot reject a thin sliver, so compare length to length.
        return 2.0 * area / perimeter > tolerance;
    }

    /// <summary>
    /// Adds one certified native-edge cut for a face chord from its own original W6 event. A point event is
    /// certified only on its recorded native edge at the same edge parameter; a topology-vertex event is the
    /// exact shared vertex, so it is certified at parameter 0/1 of every incident native edge.
    /// </summary>
    private static void AddBrepBoundaryChordCut(
        RegionBoundaryDefinition boundary,
        Mesh mesh,
        Dictionary<int, List<BrepBoundaryEdgeOccurrence>> occurrencesByEdge,
        BrepBoundaryFaceEvent chordEvent,
        Point3d chordEndpoint,
        double edgeParameterEpsilon,
        double tolerance,
        List<(int Edge, double EdgeParameter, Point3d Point)> cuts)
    {
        var edge = chordEvent.EdgeIndex;
        if (edge < 0 || edge >= mesh.TopologyEdges.Count)
        {
            return;
        }

        if (chordEvent.TopologyVertex >= 0)
        {
            foreach (var incidentEdge in mesh.TopologyVertices.ConnectedEdges(chordEvent.TopologyVertex))
            {
                if (incidentEdge < 0 || incidentEdge >= mesh.TopologyEdges.Count)
                {
                    continue;
                }

                var pair = mesh.TopologyEdges.GetTopologyVertices(incidentEdge);
                if (pair.I == chordEvent.TopologyVertex)
                {
                    cuts.Add((incidentEdge, 0.0, chordEndpoint));
                }

                if (pair.J == chordEvent.TopologyVertex)
                {
                    cuts.Add((incidentEdge, 1.0, chordEndpoint));
                }
            }

            return;
        }

        if (!occurrencesByEdge.TryGetValue(edge, out var edgeOccurrences))
        {
            return;
        }

        foreach (var occurrence in edgeOccurrences)
        {
            if (occurrence.StepIndex == chordEvent.StepIndex &&
                occurrence.SourceSpanIndex == chordEvent.SpanIndex &&
                occurrence.SourceT == chordEvent.SourceT)
            {
                cuts.Add((edge, occurrence.EdgeParameter, chordEndpoint));
                return;
            }
        }

        // A source-step endpoint junction is deduplicated onto its adjacent step's surviving occurrence.
        // The endpoint is still this chord's own original W6 entry/exit at the SAME native edge parameter,
        // so the certified adjacent junction is the correct provenance.
        foreach (var occurrence in edgeOccurrences)
        {
            if (occurrence.TopologyVertex < 0 &&
                IsCertifiedAdjacentSourceStepJunction(
                    boundary, occurrence, chordEvent.StepIndex, chordEvent.SpanIndex,
                    chordEvent.SourceT, chordEvent.SourcePoint,
                    chordEvent.Point, tolerance))
            {
                cuts.Add((edge, occurrence.EdgeParameter, chordEndpoint));
                return;
            }
        }
    }

    /// <summary>
    /// True when (face, edge, edgeParameter, endpoint) is exactly one of the face chord's own original W6
    /// entry/exit cuts. The world position is compared only after the source provenance above has matched.
    /// </summary>
    private static bool IsCertifiedBrepBoundaryChordCut(
        Dictionary<int, List<(int Edge, double EdgeParameter, Point3d Point)>> certifiedCutsByFace,
        int face,
        int edgeIndex,
        double edgeParameter,
        Point3d endpoint,
        double tolerance,
        double edgeParameterEpsilon)
    {
        if (!endpoint.IsValid || !certifiedCutsByFace.TryGetValue(face, out var cuts))
        {
            return false;
        }

        foreach (var cut in cuts)
        {
            if (cut.Edge == edgeIndex &&
                Math.Abs(cut.EdgeParameter - edgeParameter) <= edgeParameterEpsilon &&
                endpoint.DistanceTo(cut.Point) <= tolerance)
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// Proves one open edge subinterval lies on a single side of a face's certified chord. The signed side is
    /// affine along a straight native edge, so a strict sign change between the subinterval endpoints is an
    /// interior root that the partition must have certified as a cut; a straddling interval fails closed.
    /// </summary>
    private static bool TryResolveBrepBoundaryFragmentSide(
        BrepBoundaryChord? chordOrNull,
        Point3d intervalStart,
        Point3d intervalEnd,
        double tolerance,
        bool startIsCertifiedCut,
        bool endIsCertifiedCut,
        out int side)
    {
        side = 0;
        if (chordOrNull is not { } chord)
        {
            return true;
        }

        return TryProveConstantChordSide(
            chord.SignedDistance(intervalStart), chord.SignedDistance(intervalEnd), tolerance,
            startIsCertifiedCut, endIsCertifiedCut, out side);
    }

    /// <summary>
    /// Proves an open straight subinterval keeps one chord side from its two signed endpoint values. The
    /// signed side is affine along the edge, so a strict opposite-sign pair is a REAL interior root and fails
    /// closed before any world-tolerance normalization. A certified native cut is exactly on the chord, so
    /// its floating-point residual is a numeric zero (not a tolerance pass); an uncertified weak zero is
    /// world-tolerance uncertainty and also fails closed. A certified endpoint that is a nonzero fraction of
    /// the world tolerance keeps its real sign rather than being erased to zero.
    /// </summary>
    private static bool TryProveConstantChordSide(
        double startSide,
        double endSide,
        double tolerance,
        bool startIsCertifiedCut,
        bool endIsCertifiedCut,
        out int side)
    {
        side = 0;
        if (!double.IsFinite(startSide) || !double.IsFinite(endSide))
        {
            return false;
        }

        // A certified native cut is exactly on the chord; only a numeric round-off residual may be treated
        // as zero here. This is not the world tolerance: erasing a nonzero fraction of the tolerance would
        // hide an affine interior root.
        var numericZero = tolerance * 1.0e-6;
        var rawStart = startIsCertifiedCut && Math.Abs(startSide) <= numericZero ? 0.0 : startSide;
        var rawEnd = endIsCertifiedCut && Math.Abs(endSide) <= numericZero ? 0.0 : endSide;

        // A strict raw opposite-sign pair on the finite open interval is a REAL interior affine root. Never
        // erase a nonzero negative to turn that reversal into an acceptance.
        if ((rawStart < 0.0 && rawEnd > 0.0) || (rawStart > 0.0 && rawEnd < 0.0))
        {
            return false;
        }

        // A weak-zero endpoint is provable cut-zero only when the caller certified the face-chord's own
        // original W6 entry/exit there. An uncertified weak zero cannot prove which side the interval is on.
        if (Math.Abs(startSide) <= tolerance && !startIsCertifiedCut)
        {
            return false;
        }

        if (Math.Abs(endSide) <= tolerance && !endIsCertifiedCut)
        {
            return false;
        }

        if (rawStart > 0.0 || rawEnd > 0.0)
        {
            side = 1;
            return true;
        }

        if (rawStart < 0.0 || rawEnd < 0.0)
        {
            side = -1;
            return true;
        }

        return false;
    }

    private static int BrepBoundaryFragmentNode(int[] nodeBase, bool[] cutFaces, int face, int side) =>
        cutFaces[face] && side > 0 ? nodeBase[face] + 1 : nodeBase[face];

    /// <summary>
    /// True when the original W6 step is a native straight line segment. A face-local effective chord is
    /// admissible only when the whole source interval is provably straight; an arc, NURBS or poly-curve step
    /// fails closed instead of having its straight chord silently substituted.
    /// </summary>
    private static bool IsStraightSourceStep(RegionBoundarySourceStep step) => step.Segment is LineCurve;

    /// <summary>
    /// Builds one face-local arc from a paired entry/exit event. A single original step is one segment; a legal
    /// interior junction between two forward-adjacent W6 steps is one straight effective chord while both
    /// original step sub-intervals (and their true native source t) are retained.
    /// </summary>
    private static BrepBoundaryArc? BuildBrepBoundaryArc(
        RegionBoundaryDefinition boundary,
        int face,
        BrepBoundaryFaceEvent entry,
        BrepBoundaryFaceEvent exit,
        double tolerance)
    {
        var steps = boundary.ClosedSourceConstraint.Steps;
        if (entry.StepIndex < 0 || entry.StepIndex >= steps.Count)
        {
            return null;
        }

        if (!IsStraightSourceStep(steps[entry.StepIndex]))
        {
            // The effective face cut is the straight chord between the two events. A non-straight original
            // W6 step cannot be proven straight over the whole P->Q interval, so fail closed instead of
            // silently substituting its chord as the face cut.
            return null;
        }

        if (entry.StepIndex == exit.StepIndex)
        {
            var single = new BrepBoundaryInterval(face, entry.StepIndex, entry, exit);
            return new BrepBoundaryArc(face, entry, exit, new List<BrepBoundaryInterval> { single });
        }

        if (exit.StepIndex < 0 ||
            exit.StepIndex >= steps.Count ||
            (entry.StepIndex + 1) % steps.Count != exit.StepIndex)
        {
            // Only a forward-adjacent W6 pair can be one legal in-facet split; anything else is ambiguous.
            return null;
        }

        var firstStep = steps[entry.StepIndex];
        var secondStep = steps[exit.StepIndex];
        if (!IsStraightSourceStep(secondStep))
        {
            // Both halves of an in-facet split must be provably straight; a curved step fails closed.
            return null;
        }
        var firstDomain = firstStep.Segment.Domain;
        var secondDomain = secondStep.Segment.Domain;
        var firstEndT = firstStep.Reversed ? firstDomain.T0 : firstDomain.T1;
        var secondStartT = secondStep.Reversed ? secondDomain.T1 : secondDomain.T0;
        var junction = firstStep.Segment.PointAt(firstEndT);
        var junctionMirror = secondStep.Segment.PointAt(secondStartT);
        if (!junction.IsValid || !junctionMirror.IsValid ||
            junction.DistanceTo(junctionMirror) > tolerance)
        {
            return null;
        }

        var chordVector = exit.Point - entry.Point;
        if (!TryProveInteriorChordJunction(chordVector, junction - entry.Point, tolerance, out _))
        {
            // A degenerate, bent or endpoint/backtracking interior junction is not one straight chord.
            return null;
        }

        var firstExit = new BrepBoundaryFaceEvent(
            entry.EdgeIndex, firstEndT, firstDomain.Length, entry.SpanIndex, junction, junction, -1,
            entry.StepIndex);
        var secondEntry = new BrepBoundaryFaceEvent(
            exit.EdgeIndex, secondStartT, 0.0, exit.SpanIndex, junctionMirror, junctionMirror, -1,
            exit.StepIndex);
        return new BrepBoundaryArc(face, entry, exit, new List<BrepBoundaryInterval>
        {
            new(face, entry.StepIndex, entry, firstExit),
            new(face, exit.StepIndex, secondEntry, exit),
        });
    }

    /// <summary>
    /// Proves a shared source junction is strictly interior to the effective face chord with a world-length
    /// height inside tolerance. A degenerate chord, an endpoint/backtracking junction (alpha outside (0, 1))
    /// or a bent junction fails closed.
    /// </summary>
    private static bool TryProveInteriorChordJunction(
        Vector3d chord, Vector3d offset, double tolerance, out double alpha)
    {
        alpha = 0.0;
        var denominator = chord * chord;
        if (!double.IsFinite(denominator) || denominator <= tolerance * tolerance)
        {
            return false;
        }

        alpha = (offset * chord) / denominator;
        if (!(alpha > 0.0) || !(alpha < 1.0))
        {
            return false;
        }

        var height = Vector3d.CrossProduct(chord, offset).Length / Math.Sqrt(denominator);
        return double.IsFinite(height) && height <= tolerance;
    }

    /// <summary>
    /// Pairs one face's two qualified events into its single straight chord. The ordinary forward-adjacent
    /// order is tried first; for a cyclic W6 source whose only missing junction is the final -> first seam
    /// ({0, N-1} with N > 2) the physically directed wrap entry=last, exit=first is tried through the same
    /// validated builder. Two proven orientations (a two-step cycle) are ambiguous and fail closed.
    /// </summary>
    private static BrepBoundaryArc? BuildBrepBoundaryFaceArc(
        RegionBoundaryDefinition boundary,
        int face,
        BrepBoundaryFaceEvent first,
        BrepBoundaryFaceEvent second,
        double tolerance)
    {
        var steps = boundary.ClosedSourceConstraint.Steps;
        var ordinary = BuildBrepBoundaryArc(boundary, face, first, second, tolerance);

        BrepBoundaryArc? wrap = null;
        if (first.StepIndex == 0 && second.StepIndex == steps.Count - 1)
        {
            wrap = BuildBrepBoundaryArc(boundary, face, second, first, tolerance);
        }

        if (ordinary is not null && wrap is not null)
        {
            return null;
        }

        return ordinary ?? wrap;
    }

    private sealed class BrepBoundaryArc
    {
        internal BrepBoundaryArc(
            int face, BrepBoundaryFaceEvent entry, BrepBoundaryFaceEvent exit,
            List<BrepBoundaryInterval> segments)
        {
            Face = face;
            Entry = entry;
            Exit = exit;
            Segments = segments;
        }

        internal int Face { get; }

        internal BrepBoundaryFaceEvent Entry { get; }

        internal BrepBoundaryFaceEvent Exit { get; }

        internal List<BrepBoundaryInterval> Segments { get; }
    }

    private readonly struct BrepBoundaryChord
    {
        internal BrepBoundaryChord(
            Point3d start, Point3d end, Vector3d normal, double chordLength, double normalLength)
        {
            Start = start;
            End = end;
            Normal = normal;
            ChordLength = chordLength;
            NormalLength = normalLength;
        }

        internal Point3d Start { get; }

        internal Point3d End { get; }

        internal Vector3d Normal { get; }

        internal double ChordLength { get; }

        internal double NormalLength { get; }

        internal double SignedDistance(Point3d point) =>
            Side(Start, End - Start, Normal, ChordLength, NormalLength, point);

        internal static double Side(
            Point3d start, Vector3d chord, Vector3d normal, double chordLength, double normalLength,
            Point3d point) =>
            Vector3d.CrossProduct(chord, point - start) * normal / (chordLength * normalLength);
    }


    private static bool TryResolveMeshBoundarySeedRoot(
        Mesh mesh,
        Point3d seed,
        double tolerance,
        int[] faceRoots,
        IReadOnlyList<int> bankRoots,
        out int seedRoot)
    {
        seedRoot = -1;
        var candidates = new List<int>();
        for (var face = 0; face < mesh.Faces.Count; face++)
        {
            if (face >= faceRoots.Length || !IsPointOnMeshFace(mesh, face, seed, tolerance))
            {
                continue;
            }

            AddUnique(candidates, faceRoots[face]);
        }

        if (candidates.Count != 1 || !ContainsRoot(bankRoots, candidates[0]))
        {
            return false;
        }

        seedRoot = candidates[0];
        return true;
    }

    private static bool IsPointOnMeshFace(Mesh mesh, int faceIndex, Point3d point, double tolerance)
    {
        if (faceIndex < 0 || faceIndex >= mesh.Faces.Count || !point.IsValid)
        {
            return false;
        }

        var face = mesh.Faces.GetFace(faceIndex);
        var first = mesh.Vertices.Point3dAt(face.A);
        var second = mesh.Vertices.Point3dAt(face.B);
        var third = mesh.Vertices.Point3dAt(face.C);
        if (IsPointInMeshTriangle(point, first, second, third, tolerance))
        {
            return true;
        }

        return face.IsQuad && IsPointInMeshTriangle(
            point,
            first,
            third,
            mesh.Vertices.Point3dAt(face.D),
            tolerance);
    }

    private static bool IsPointInMeshTriangle(
        Point3d point,
        Point3d first,
        Point3d second,
        Point3d third,
        double tolerance)
    {
        var normal = Vector3d.CrossProduct(second - first, third - first);
        var normalLength = normal.Length;
        var maxEdge = Math.Max(
            (second - first).Length,
            Math.Max((third - second).Length, (first - third).Length));
        if (!normal.IsValid || !double.IsFinite(normalLength) || !double.IsFinite(maxEdge) ||
            maxEdge <= 0.0 || normalLength / maxEdge <= tolerance)
        {
            return false;
        }

        var planeDistance = Math.Abs((point - first) * normal) / normalLength;
        if (!double.IsFinite(planeDistance) || planeDistance > tolerance)
        {
            return false;
        }

        var firstEdge = second - first;
        var secondEdge = third - second;
        var thirdEdge = first - third;
        var firstSide = Vector3d.CrossProduct(firstEdge, point - first) * normal / normalLength;
        var secondSide = Vector3d.CrossProduct(secondEdge, point - second) * normal / normalLength;
        var thirdSide = Vector3d.CrossProduct(thirdEdge, point - third) * normal / normalLength;
        return firstSide >= -tolerance * firstEdge.Length &&
            secondSide >= -tolerance * secondEdge.Length &&
            thirdSide >= -tolerance * thirdEdge.Length;
    }

    /// <summary>
    /// The deterministic ordered Boundary components for the Brep row. Every qualified occurrence is emitted
    /// exactly once (a topology-vertex occurrence only when it is not carried solely by aligned edges), every
    /// paired FaceInterior arc is emitted, and the three hit kinds are interleaved by W6 step ordinal and
    /// directed source position. An aligned-only contour emits no hit.
    /// </summary>
    private static bool TryBuildBrepBoundaryComponents(
        RegionBoundaryDefinition boundary,
        Brep? sourceBrep,
        Mesh mesh,
        int[] sourceFaceByFace,
        IReadOnlyList<BrepBoundaryEdgeOccurrence> occurrences,
        HashSet<int> eventEdges,
        HashSet<int> alignedEdges,
        IReadOnlyList<BrepBoundaryInterval> intervals,
        double absoluteTolerance,
        out RegionBoundaryComponent[] components)
    {
        components = Array.Empty<RegionBoundaryComponent>();
        var steps = boundary.ClosedSourceConstraint.Steps;
        if (sourceFaceByFace.Length != mesh.Faces.Count || !(absoluteTolerance >= 0.0) ||
            !double.IsFinite(absoluteTolerance))
        {
            return false;
        }

        // A topology-vertex occurrence is a genuine crossing vertex only when it is not carried solely by
        // aligned contour edges: the native endpoints of the non-aligned event edges. Strict point events
        // remain cuts for their open subintervals; eventEdges is not a whole-edge connectivity barrier.
        var nonAlignedEdgeEndpoints = new HashSet<int>();
        foreach (var edge in eventEdges)
        {
            if (alignedEdges.Contains(edge))
            {
                continue;
            }

            var pair = mesh.TopologyEdges.GetTopologyVertices(edge);
            nonAlignedEdgeEndpoints.Add(pair.I);
            nonAlignedEdgeEndpoints.Add(pair.J);
        }

        var ordered = new List<BrepBoundaryOrderedHit>();
        var emittedVertices = new Dictionary<int, List<BrepBoundaryEdgeOccurrence>>();
        foreach (var occurrence in occurrences)
        {
            if (occurrence.StepIndex < 0 || occurrence.StepIndex >= steps.Count ||
                !double.IsFinite(occurrence.SourceT) || !double.IsFinite(occurrence.DirectedParameter) ||
                !double.IsFinite(occurrence.EdgeParameter) || occurrence.EdgeIndex < 0 ||
                occurrence.EdgeIndex >= mesh.TopologyEdges.Count || !occurrence.Point.IsValid ||
                !occurrence.SourcePoint.IsValid)
            {
                return false;
            }

            var step = steps[occurrence.StepIndex];
            var segment = step.Segment;
            var domain = segment.Domain;
            if (!double.IsFinite(domain.T0) || !double.IsFinite(domain.T1) ||
                !domain.IncludesParameter(occurrence.SourceT))
            {
                return false;
            }

            Point3d reproducedSourcePoint;
            try
            {
                reproducedSourcePoint = segment.PointAt(occurrence.SourceT);
            }
            catch (Exception)
            {
                return false;
            }

            var directedParameter = step.Reversed
                ? domain.T1 - occurrence.SourceT
                : occurrence.SourceT - domain.T0;
            if (!reproducedSourcePoint.IsValid ||
                reproducedSourcePoint.DistanceTo(occurrence.SourcePoint) > absoluteTolerance ||
                reproducedSourcePoint.DistanceTo(occurrence.Point) > absoluteTolerance ||
                occurrence.SourcePoint.DistanceTo(occurrence.Point) > absoluteTolerance ||
                directedParameter != occurrence.DirectedParameter)
            {
                return false;
            }

            var edgeVertices = mesh.TopologyEdges.GetTopologyVertices(occurrence.EdgeIndex);
            if (occurrence.TopologyVertex >= 0)
            {
                if (occurrence.TopologyVertex >= mesh.TopologyVertices.Count ||
                    (edgeVertices.I != occurrence.TopologyVertex && edgeVertices.J != occurrence.TopologyVertex))
                {
                    return false;
                }

                var topologyPoint = TopologyVertexPoint(mesh, occurrence.TopologyVertex);
                if (!topologyPoint.IsValid || topologyPoint.DistanceTo(occurrence.Point) > absoluteTolerance ||
                    occurrence.EdgeParameter < 0.0 || occurrence.EdgeParameter > 1.0)
                {
                    return false;
                }
            }
            else if (!(occurrence.EdgeParameter > 0.0 && occurrence.EdgeParameter < 1.0))
            {
                return false;
            }
            else
            {
                var nativeEdge = mesh.TopologyEdges.EdgeLine(occurrence.EdgeIndex);
                var nativeEdgePoint = nativeEdge.PointAt(occurrence.EdgeParameter);
                if (!nativeEdge.From.IsValid || !nativeEdge.To.IsValid || !nativeEdgePoint.IsValid ||
                    nativeEdgePoint.DistanceTo(occurrence.Point) > absoluteTolerance)
                {
                    return false;
                }
            }

            var sourceBindingFound = false;
            var connectedFaces = mesh.TopologyEdges.GetConnectedFaces(occurrence.EdgeIndex);
            if (connectedFaces is null)
            {
                return false;
            }

            foreach (var face in connectedFaces)
            {
                if (face < 0 || face >= mesh.Faces.Count)
                {
                    return false;
                }

                if (ResolveBrepBoundaryFaceSpan(
                        boundary, sourceBrep, sourceFaceByFace, occurrence.StepIndex, face,
                        occurrence.SourceT, out var sourceSpanIndex) == 1 &&
                    sourceSpanIndex == occurrence.SourceSpanIndex)
                {
                    sourceBindingFound = true;
                    break;
                }
            }

            if (!sourceBindingFound)
            {
                return false;
            }

            if (alignedEdges.Contains(occurrence.EdgeIndex))
            {
                // An aligned overlap carries the source contour on this native edge; endpoint/point
                // observations on that same edge are not residual crossing hits.
                continue;
            }

            RegionBoundaryHit hit;
            if (occurrence.TopologyVertex >= 0)
            {
                if (!nonAlignedEdgeEndpoints.Contains(occurrence.TopologyVertex))
                {
                    continue;
                }

                if (!emittedVertices.TryGetValue(occurrence.TopologyVertex, out var priorOccurrences))
                {
                    priorOccurrences = new List<BrepBoundaryEdgeOccurrence>();
                    emittedVertices.Add(occurrence.TopologyVertex, priorOccurrences);
                }

                var sameSourceEvent = false;
                foreach (var prior in priorOccurrences)
                {
                    if (prior.StepIndex == occurrence.StepIndex &&
                        prior.SourceSpanIndex == occurrence.SourceSpanIndex &&
                        prior.SourceT == occurrence.SourceT &&
                        prior.Point.DistanceTo(occurrence.Point) <= absoluteTolerance)
                    {
                        sameSourceEvent = true;
                        break;
                    }

                    if (IsCertifiedAdjacentSourceStepJunction(
                            boundary, prior, occurrence.StepIndex, occurrence.SourceSpanIndex, occurrence.SourceT,
                            occurrence.SourcePoint, occurrence.Point, absoluteTolerance))
                    {
                        sameSourceEvent = true;
                        break;
                    }
                }

                if (sameSourceEvent)
                {
                    continue;
                }

                if (priorOccurrences.Count > 0)
                {
                    return false;
                }

                priorOccurrences.Add(occurrence);
                hit = RegionBoundaryHit.ExistingVertex(
                    occurrence.TopologyVertex, occurrence.Point,
                    occurrence.StepIndex, occurrence.SourceSpanIndex, occurrence.SourceT);
            }
            else
            {
                hit = RegionBoundaryHit.TopologyEdgeInterior(
                    occurrence.EdgeIndex, occurrence.EdgeParameter, occurrence.Point,
                    occurrence.StepIndex, occurrence.SourceSpanIndex, occurrence.SourceT);
            }

            ordered.Add(new BrepBoundaryOrderedHit(
                occurrence.StepIndex, occurrence.DirectedParameter, occurrence.EdgeIndex, hit));
        }

        foreach (var interval in intervals)
        {
            var segment = boundary.ClosedSourceConstraint.Steps[interval.StepIndex].Segment;
            ordered.Add(new BrepBoundaryOrderedHit(
                interval.StepIndex,
                interval.Entry.DirectedParameter,
                interval.Entry.EdgeIndex,
                RegionBoundaryHit.FaceInterior(
                    interval.Face,
                    interval.StepIndex,
                    interval.SpanIndex,
                    segment.PointAt(interval.Entry.SourceT),
                    interval.Entry.SourceT,
                    segment.PointAt(interval.Exit.SourceT),
                    interval.Exit.SourceT)));
        }

        if (ordered.Count == 0)
        {
            components = Array.Empty<RegionBoundaryComponent>();
            return true;
        }

        ordered.Sort(BrepBoundaryOrderedHit.Compare);
        var hits = new RegionBoundaryHit[ordered.Count];
        for (var index = 0; index < ordered.Count; index++)
        {
            hits[index] = ordered[index].Hit;
        }

        components = new[] { new RegionBoundaryComponent(hits) };
        return true;
    }

    private sealed class BrepBoundaryEdgeOccurrence
    {
        internal BrepBoundaryEdgeOccurrence(
            int stepIndex,
            int sourceSpanIndex,
            double sourceT,
            double directedParameter,
            int edgeIndex,
            Point3d point,
            Point3d sourcePoint,
            double edgeParameter,
            int topologyVertex)
        {
            StepIndex = stepIndex;
            SourceSpanIndex = sourceSpanIndex;
            SourceT = sourceT;
            DirectedParameter = directedParameter;
            EdgeIndex = edgeIndex;
            Point = point;
            SourcePoint = sourcePoint;
            EdgeParameter = edgeParameter;
            TopologyVertex = topologyVertex;
        }

        internal int StepIndex { get; }

        internal int SourceSpanIndex { get; }

        internal double SourceT { get; }

        internal double DirectedParameter { get; }

        internal int EdgeIndex { get; }

        internal Point3d Point { get; }

        internal Point3d SourcePoint { get; }

        internal double EdgeParameter { get; }

        internal int TopologyVertex { get; }
    }

    private sealed class BrepBoundaryFaceEvent
    {
        internal BrepBoundaryFaceEvent(
            int edgeIndex,
            double sourceT,
            double directedParameter,
            int spanIndex,
            Point3d point,
            Point3d sourcePoint,
            int topologyVertex,
            int stepIndex)
        {
            EdgeIndex = edgeIndex;
            SourceT = sourceT;
            DirectedParameter = directedParameter;
            SpanIndex = spanIndex;
            Point = point;
            SourcePoint = sourcePoint;
            TopologyVertex = topologyVertex;
            StepIndex = stepIndex;
        }

        internal int EdgeIndex { get; }

        internal double SourceT { get; }

        internal double DirectedParameter { get; }

        internal int SpanIndex { get; }

        internal Point3d Point { get; }

        internal Point3d SourcePoint { get; }

        internal int TopologyVertex { get; }

        internal int StepIndex { get; }

        internal static int Compare(BrepBoundaryFaceEvent left, BrepBoundaryFaceEvent right)
        {
            var compare = left.StepIndex.CompareTo(right.StepIndex);
            if (compare != 0)
            {
                return compare;
            }

            compare = left.DirectedParameter.CompareTo(right.DirectedParameter);
            if (compare != 0)
            {
                return compare;
            }

            compare = left.EdgeIndex.CompareTo(right.EdgeIndex);
            return compare != 0 ? compare : left.SourceT.CompareTo(right.SourceT);
        }
    }

    private sealed class BrepBoundaryInterval
    {
        internal BrepBoundaryInterval(
            int face, int stepIndex, BrepBoundaryFaceEvent entry, BrepBoundaryFaceEvent exit)
        {
            Face = face;
            StepIndex = stepIndex;
            Entry = entry;
            Exit = exit;
            SpanIndex = entry.SpanIndex == exit.SpanIndex ? entry.SpanIndex : -1;
        }

        internal int Face { get; }

        internal int StepIndex { get; }

        internal BrepBoundaryFaceEvent Entry { get; }

        internal BrepBoundaryFaceEvent Exit { get; }

        internal int SpanIndex { get; }
    }

    private readonly struct BrepBoundaryOrderedHit
    {
        internal BrepBoundaryOrderedHit(int stepIndex, double directedParameter, int edgeIndex, RegionBoundaryHit hit)
        {
            StepIndex = stepIndex;
            DirectedParameter = directedParameter;
            EdgeIndex = edgeIndex;
            Hit = hit;
        }

        internal int StepIndex { get; }

        internal double DirectedParameter { get; }

        internal int EdgeIndex { get; }

        internal RegionBoundaryHit Hit { get; }

        internal static int Compare(BrepBoundaryOrderedHit left, BrepBoundaryOrderedHit right)
        {
            var compare = left.StepIndex.CompareTo(right.StepIndex);
            if (compare != 0)
            {
                return compare;
            }

            compare = left.DirectedParameter.CompareTo(right.DirectedParameter);
            if (compare != 0)
            {
                return compare;
            }

            compare = left.EdgeIndex.CompareTo(right.EdgeIndex);
            return compare != 0 ? compare : left.Hit.Kind.CompareTo(right.Hit.Kind);
        }
    }

    /// <summary>
    /// Proves that a source-interior parameter landing exactly on a topology vertex is a proper interior
    /// crossing of the actual facet triangle: the two non-vertex corners must lie on opposite strict sides of
    /// the source line through the vertex. A tangent touch (both corners the same strict sign) or an
    /// ambiguous/edge-coincident side proves no face cut and fails closed.
    /// </summary>
    private static bool TryProveVertexIncidentFaceSector(
        Mesh mesh,
        int face,
        int topologyVertex,
        Curve curve,
        double sourceT,
        Point3d sourcePoint,
        double tolerance,
        out Point3d vertex)
    {
        vertex = default;
        if (face < 0 || face >= mesh.Faces.Count || topologyVertex < 0 ||
            topologyVertex >= mesh.TopologyVertices.Count)
        {
            return false;
        }

        var meshFace = mesh.Faces.GetFace(face);
        if (meshFace.IsQuad)
        {
            return false;
        }

        var corners = new[]
        {
            mesh.Vertices.Point3dAt(meshFace.A),
            mesh.Vertices.Point3dAt(meshFace.B),
            mesh.Vertices.Point3dAt(meshFace.C),
        };
        var vertexPoint = TopologyVertexPoint(mesh, topologyVertex);
        if (!vertexPoint.IsValid || !sourcePoint.IsValid || sourcePoint.DistanceTo(vertexPoint) > tolerance)
        {
            return false;
        }

        var vertexIndex = -1;
        for (var index = 0; index < corners.Length; index++)
        {
            if (corners[index].DistanceTo(vertexPoint) > tolerance)
            {
                continue;
            }

            if (vertexIndex >= 0)
            {
                return false;
            }

            vertexIndex = index;
        }

        if (vertexIndex < 0)
        {
            return false;
        }

        vertex = corners[vertexIndex];
        var first = corners[(vertexIndex + 1) % corners.Length];
        var second = corners[(vertexIndex + 2) % corners.Length];
        var normal = Vector3d.CrossProduct(first - vertex, second - vertex);
        var direction = curve.TangentAt(sourceT);
        if (!direction.IsValid)
        {
            return false;
        }

        return TryProveVertexIncidentFaceSector(vertex, first, second, direction, normal, tolerance, out _);
    }

    /// <summary>
    /// World-length source-line side test for a vertex-incident facet sector. The two non-vertex corners must
    /// be strictly opposite across the source line; the same strict sign is a tangent touch only.
    /// </summary>
    private static bool TryProveVertexIncidentFaceSector(
        Point3d vertex,
        Point3d first,
        Point3d second,
        Vector3d direction,
        Vector3d normal,
        double tolerance,
        out double[] sides)
    {
        sides = new[] { 0.0, 0.0 };
        var directionLength = direction.Length;
        var normalLength = normal.Length;
        if (!double.IsFinite(directionLength) || !double.IsFinite(normalLength) ||
            directionLength <= 0.0 || normalLength <= 0.0)
        {
            return false;
        }

        var firstSide = BrepBoundaryChord.Side(
            vertex, direction, normal, directionLength, normalLength, first);
        var secondSide = BrepBoundaryChord.Side(
            vertex, direction, normal, directionLength, normalLength, second);
        if (!double.IsFinite(firstSide) || !double.IsFinite(secondSide))
        {
            return false;
        }

        sides = new[] { firstSide, secondSide };
        return (firstSide > tolerance && secondSide < -tolerance) ||
               (firstSide < -tolerance && secondSide > tolerance);
    }

    private static Point3d TopologyVertexPoint(Mesh mesh, int topologyVertexIndex)
    {
        var point = mesh.TopologyVertices[topologyVertexIndex];
        return new Point3d(point.X, point.Y, point.Z);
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

    private static bool AllDegreesAreTwo(Dictionary<int, int> degree)
    {
        if (degree.Count == 0)
        {
            return false;
        }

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

    /// <summary>
    /// Entry A/B pure core: requires an Area definition bound to a <see cref="Mesh"/> and delegates to the
    /// one shared <see cref="TryResolveAreaMembership"/> core. A null
    /// <paramref name="sourceFaceIndexByCurrentFace"/> is the identity relation (current face <c>i</c> is
    /// source face <c>i</c>, so the counts must agree); a non-null map is the explicit conformed relation.
    /// Exactly one source face index per current face is required, every index must be in
    /// <c>[0, sourceFaceCount)</c>, and a negative/empty surface fails closed with no result. Membership is
    /// always the W5 OR of the frozen source constraints; no <see cref="RegionMembership.Crossed"/> value is
    /// ever emitted in this Area slice.
    /// </summary>
    internal static bool TryResolveMembership(
        RegionDefinition definition,
        int sourceFaceCount,
        int currentFaceCount,
        IReadOnlyList<int>? sourceFaceIndexByCurrentFace,
        out ResolvedRegion region)
    {
        region = default;

        if (!TryReadAreaMesh(definition, out var area, out _))
        {
            return false;
        }

        return TryResolveAreaMembership(
            area, sourceFaceCount, currentFaceCount, sourceFaceIndexByCurrentFace, out region);
    }

    /// <summary>
    /// The one pure Area membership core shared by the Mesh and Brep entries. A null
    /// <paramref name="sourceFaceIndexByCurrentFace"/> is the identity relation (current face <c>i</c> is
    /// source face <c>i</c>, so the counts must agree); a non-null map is the explicit conformed relation.
    /// Exactly one source part index per current face is required, every index must be in
    /// <c>[0, sourceFaceCount)</c>, and a negative/empty surface fails closed with no result. If any frozen
    /// constraint retains an original trimmed patch the generic WholePart/MeshFaceSet predicate cannot decide
    /// the source-space active region, so the whole entry fails closed with no partial
    /// <see cref="ResolvedRegion"/> rather than marking a trimmed-only source face Inside or skipping it as
    /// Outside; the specialized trimmed W7 consumer later evaluates that original patch.
    /// </summary>
    private static bool TryResolveAreaMembership(
        RegionAreaDefinition area,
        int sourceFaceCount,
        int currentFaceCount,
        IReadOnlyList<int>? sourceFaceIndexByCurrentFace,
        out ResolvedRegion region)
    {
        region = default;

        if (sourceFaceCount <= 0 || currentFaceCount <= 0)
        {
            return false;
        }

        foreach (var constraint in area.SourceConstraints)
        {
            if (constraint.TrimmedPatch is not null)
            {
                return false;
            }
        }

        if (sourceFaceIndexByCurrentFace is null && sourceFaceCount != currentFaceCount)
        {
            return false;
        }

        if (sourceFaceIndexByCurrentFace is not null &&
            sourceFaceIndexByCurrentFace.Count != currentFaceCount)
        {
            return false;
        }

        var membership = new RegionMembership[currentFaceCount];
        for (var face = 0; face < currentFaceCount; face++)
        {
            var sourceFace = sourceFaceIndexByCurrentFace is null
                ? face
                : sourceFaceIndexByCurrentFace[face];
            if (sourceFace < 0 || sourceFace >= sourceFaceCount)
            {
                return false;
            }

            membership[face] = RegionAreaSourceConstraintNormalizer.IsSelectedSourcePart(
                area.SourceConstraints, area.TargetSource, sourceFace)
                ? RegionMembership.Inside
                : RegionMembership.Outside;
        }

        region = new ResolvedRegion(membership);
        return true;
    }

    // ------------------------------------------------------------------ trimmed Area row (#415 trimmed)

    /// <summary>
    /// True only when the frozen W6 Area definition retains at least one original one-face trimmed Selection
    /// patch. The generic WholePart/MeshFaceSet predicate cannot decide such an active region, so the trimmed
    /// core runs instead of failing the whole entry closed.
    /// </summary>
    private static bool HasTrimmedAreaConstraint(RegionAreaDefinition area)
    {
        for (var index = 0; index < area.SourceConstraints.Count; index++)
        {
            if (area.SourceConstraints[index].TrimmedPatch is not null)
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// The one shared trimmed Area membership core. It consumes the SAME frozen W6
    /// <see cref="RegionAreaDefinition"/> (its accepted BrepFace relations plus the original one-face
    /// <see cref="RegionAreaSourceConstraint.TrimmedPatch"/> references) and the exact solve-local source-face
    /// / per-actual-vertex UV chart supplied by the caller; W7 never invents that chart with
    /// <c>ClosestPoint</c>, projection, sampling or a stale index. It builds, once per source face, the
    /// effective selected/unselected interface of the ORIGINAL W6 face-local loops in their native domains
    /// and uses that single truth for both hard membership and cut-needed spans. An invalid/ambiguous patch,
    /// chart or native planar result returns Invalid (false) for the whole input; there is no whole-face
    /// fallback and no independent Boolean source outline.
    /// </summary>

    private static bool TryResolveTrimmedAreaMembership(
        RegionAreaDefinition area,
        Brep? sourceBrep,
        Mesh mesh,
        int[] sourceFaceByFace,
        int[] sourceFaceByVertex,
        Point2d[] parameterByVertex,
        double absoluteTolerance,
        out ResolvedRegion region)
    {
        region = default;

        if (!double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0 ||
            sourceFaceByFace.Length != mesh.Faces.Count ||
            sourceFaceByVertex.Length != mesh.Vertices.Count ||
            parameterByVertex.Length != mesh.Vertices.Count)
        {
            return false;
        }

        var patches = new List<TrimmedPatchRegion>();
        var collector = new TrimmedAreaHitCollector();
        var contourScope = new NativeCurveScope();
        var membership = new RegionMembership[mesh.Faces.Count];
        var patchesBySourceFace = new Dictionary<int, List<TrimmedPatchRegion>>();
        var contoursBySourceFace = new Dictionary<int, List<TrimmedSourceContour>>();
        var toleranceBySourceFace = new Dictionary<int, double>();
        var sawTrimmed = false;
        try
        {
            for (var index = 0; index < area.SourceConstraints.Count; index++)
            {
                var constraint = area.SourceConstraints[index];
                if (constraint.TrimmedPatch is not { } patchBrep)
                {
                    continue;
                }

                sawTrimmed = true;
                var sourceFaceIndex = constraint.Accepted.SourceIndex;
                if (sourceFaceIndex < 0 ||
                    (sourceBrep is not null && sourceFaceIndex >= sourceBrep.Faces.Count) ||
                    !TryBuildTrimmedPatchRegion(patchBrep, index, sourceFaceIndex, sourceBrep, out var patchRegion))
                {
                    return false;
                }

                patches.Add(patchRegion);
                if (!patchesBySourceFace.TryGetValue(sourceFaceIndex, out var group))
                {
                    group = new List<TrimmedPatchRegion>();
                    patchesBySourceFace.Add(sourceFaceIndex, group);
                }

                group.Add(patchRegion);
            }

            if (!sawTrimmed)
            {
                return false;
            }

            var nextContourId = 0;
            var sourceFaces = new List<int>(patchesBySourceFace.Keys);
            sourceFaces.Sort();
            for (var faceIndex = 0; faceIndex < sourceFaces.Count; faceIndex++)
            {
                var sourceFaceIndex = sourceFaces[faceIndex];
                var group = patchesBySourceFace[sourceFaceIndex];
                var uvTolerance = RhinoMath.ZeroTolerance;
                for (var patchIndex = 0; patchIndex < group.Count; patchIndex++)
                {
                    uvTolerance = Math.Max(uvTolerance, group[patchIndex].UvTolerance);
                }

                if (!TryBuildSourceFaceContours(group, uvTolerance, contourScope, out var contours))
                {
                    return false;
                }

                for (var contourIndex = 0; contourIndex < contours.Count; contourIndex++)
                {
                    contours[contourIndex].Id = nextContourId++;
                }

                contoursBySourceFace.Add(sourceFaceIndex, contours);
                toleranceBySourceFace.Add(sourceFaceIndex, uvTolerance);
            }

            for (var face = 0; face < mesh.Faces.Count; face++)
            {
                var sourceFace = sourceFaceByFace[face];
                if (sourceFace < 0 || (sourceBrep is not null && sourceFace >= sourceBrep.Faces.Count))
                {
                    return false;
                }

                if (RegionAreaSourceConstraintNormalizer.IsSelectedSourcePart(
                        area.SourceConstraints, area.TargetSource, sourceFace))
                {
                    membership[face] = RegionMembership.Inside;
                    continue;
                }

                if (!patchesBySourceFace.TryGetValue(sourceFace, out var matching) ||
                    !contoursBySourceFace.TryGetValue(sourceFace, out var contours))
                {
                    membership[face] = RegionMembership.Outside;
                    continue;
                }

                if (!TryClassifyTrimmedFace(
                        mesh,
                        face,
                        parameterByVertex,
                        matching,
                        contours,
                        toleranceBySourceFace[sourceFace],
                        absoluteTolerance,
                        collector,
                        out var faceMembership))
                {
                    return false;
                }

                membership[face] = faceMembership;
            }

            region = new ResolvedRegion(membership, collector.Build());
            return true;
        }
        finally
        {
            contourScope.Dispose();
            for (var index = 0; index < patches.Count; index++)
            {
                patches[index].Dispose();
            }
        }
    }

    /// <summary>
    /// Classifies one current face against the effective source-boundary contours of its matching original
    /// W6 patches. A face is <see cref="RegionMembership.Crossed"/> iff an effective original-source boundary
    /// traverses its interior; otherwise a single strictly-interior witness decides hard Inside/Outside from
    /// the same W5 OR. There is no Boolean outline, no centroid/majority guess and no second membership
    /// predicate.
    /// </summary>
    private static bool TryClassifyTrimmedFace(
        Mesh mesh,
        int faceIndex,
        Point2d[] parameterByVertex,
        IReadOnlyList<TrimmedPatchRegion> patches,
        IReadOnlyList<TrimmedSourceContour> contours,
        double uvTolerance,
        double absoluteTolerance,
        TrimmedAreaHitCollector collector,
        out RegionMembership membership)
    {
        membership = RegionMembership.Outside;

        var scope = new NativeCurveScope();
        try
        {
            if (!TryBuildFaceUvChart(mesh, faceIndex, parameterByVertex, scope, out var facePolygon, out var chart))
            {
                return false;
            }

            var crossed = false;
            for (var index = 0; index < contours.Count; index++)
            {
                if (!TryClipSourceContourToFace(
                        mesh, faceIndex, contours[index], chart, facePolygon, uvTolerance, absoluteTolerance,
                        scope, collector,
                        out var contourCrossed))
                {
                    return false;
                }

                crossed |= contourCrossed;
            }

            if (crossed)
            {
                membership = RegionMembership.Crossed;
                return true;
            }

            return TryClassifyTrimmedFaceHardWitness(
                chart, facePolygon, patches, uvTolerance, out membership);
        }
        catch (Exception)
        {
            // Any unexpected native failure of the planar tools fails this input closed; there is no
            // whole-face fallback and no tolerance retry.
            return false;
        }
        finally
        {
            scope.Dispose();
        }
    }

    /// <summary>
    /// Post-conform trimmed Area consumer. It reuses the frozen W5 OR contours and strict hard witness, but
    /// takes crossed banks only from CP0-proven current native paths. It deliberately never calls
    /// TryClassifyTrimmedFace, whose original-curve clipping is reserved for the pre-conform W5-R stage.
    /// </summary>
    private static bool TryResolveConformedTrimmedAreaCp1(
        RegionAreaDefinition area,
        Brep sourceBrep,
        Mesh mesh,
        int[] sourceFaceByFace,
        int[] sourceFaceByVertex,
        Point2d[] parameterByVertex,
        double absoluteTolerance,
        ConformedBrepCp0Proof cp0,
        out ResolvedRegion region)
    {
        region = default;
        var patches = new List<TrimmedPatchRegion>();
        var scope = new NativeCurveScope();
        try
        {
            var pathsBySourceFace = new Dictionary<int, List<ConformedBrepCp0NativePath>>();
            foreach (var path in cp0.NativePaths)
            {
                if (path.IsBoundaryPath || path.SourceFaceIndex < 0 ||
                    path.SourceFaceIndex >= sourceBrep.Faces.Count ||
                    path.ConstraintIndex < 0 || path.ConstraintIndex >= area.SourceConstraints.Count ||
                    path.LoopIndex < 0)
                {
                    return false;
                }

                // This check precedes trimmed-patch construction by design: a redundant internal patch
                // boundary on an already whole-face-selected SourceFace is not a W5 effective interface.
                if (RegionAreaSourceConstraintNormalizer.IsSelectedSourcePart(
                        area.SourceConstraints, area.TargetSource, path.SourceFaceIndex))
                {
                    return false;
                }

                if (!pathsBySourceFace.TryGetValue(path.SourceFaceIndex, out var paths))
                {
                    paths = new List<ConformedBrepCp0NativePath>();
                    pathsBySourceFace.Add(path.SourceFaceIndex, paths);
                }

                paths.Add(path);
            }

            var patchesBySourceFace = new Dictionary<int, List<TrimmedPatchRegion>>();
            var contoursBySourceFace = new Dictionary<int, List<TrimmedSourceContour>>();
            var uvToleranceBySourceFace = new Dictionary<int, double>();
            var arcByPath = new Dictionary<ConformedBrepCp0NativePath, (TrimmedSourceArc Arc, bool FollowsSelectedLeft)>();
            for (var constraintIndex = 0; constraintIndex < area.SourceConstraints.Count; constraintIndex++)
            {
                var constraint = area.SourceConstraints[constraintIndex];
                if (constraint.TrimmedPatch is not { } patchBrep)
                {
                    continue;
                }

                var sourceFace = constraint.Accepted.SourceIndex;
                if (sourceFace < 0 || sourceFace >= sourceBrep.Faces.Count ||
                    !TryBuildTrimmedPatchRegion(
                        patchBrep, constraintIndex, sourceFace, sourceBrep, out var patchRegion))
                {
                    return false;
                }

                patches.Add(patchRegion);
                if (!patchesBySourceFace.TryGetValue(sourceFace, out var group))
                {
                    group = new List<TrimmedPatchRegion>();
                    patchesBySourceFace.Add(sourceFace, group);
                }

                group.Add(patchRegion);
            }

            foreach (var pair in patchesBySourceFace)
            {
                if (RegionAreaSourceConstraintNormalizer.IsSelectedSourcePart(
                        area.SourceConstraints, area.TargetSource, pair.Key))
                {
                    // Whole SourceFace selection dominates every trimmed subset on this face. The patch
                    // remains in the frozen W5 OR but contributes no internal CP1 barrier.
                    continue;
                }

                var uvTolerance = RhinoMath.ZeroTolerance;
                foreach (var patch in pair.Value)
                {
                    uvTolerance = Math.Max(uvTolerance, patch.UvTolerance);
                }

                if (!TryBuildSourceFaceContours(pair.Value, uvTolerance, scope, out var contours))
                {
                    return false;
                }

                contoursBySourceFace.Add(pair.Key, contours);
                uvToleranceBySourceFace.Add(pair.Key, uvTolerance);
                if (!TryValidateCp1AreaArcCoverage(
                        pair.Key,
                        contours,
                        pathsBySourceFace.TryGetValue(pair.Key, out var facePaths)
                            ? facePaths
                            : Array.Empty<ConformedBrepCp0NativePath>(),
                        out var faceArcByPath))
                {
                    return false;
                }

                foreach (var assignment in faceArcByPath)
                {
                    arcByPath.Add(assignment.Key, assignment.Value);
                }
            }

            foreach (var pair in pathsBySourceFace)
            {
                if (!contoursBySourceFace.ContainsKey(pair.Key) ||
                    pair.Value.Any(path => !arcByPath.ContainsKey(path)))
                {
                    return false;
                }
            }

            var graphBarriers = new HashSet<int>();
            var certifiedCutEdges = new HashSet<int>();
            var labelsByFace = new Dictionary<int, RegionMembership>();
            foreach (var path in cp0.NativePaths)
            {
                if (!arcByPath.TryGetValue(path, out var arcAssignment) ||
                    !TryValidateCp1AreaPathUvLocator(
                        sourceBrep, path, arcAssignment.Arc, absoluteTolerance))
                {
                    return false;
                }

                for (var edgeIndex = 0; edgeIndex < path.TopologyEdgeIndices.Length; edgeIndex++)
                {
                    var edge = path.TopologyEdgeIndices[edgeIndex];
                    graphBarriers.Add(edge);
                    certifiedCutEdges.Add(edge);
                    if (!TryLabelCp1AreaBarrierEdge(
                            mesh,
                            edge,
                            path.SStarts[edgeIndex],
                            path.SEnds[edgeIndex],
                            path,
                            arcAssignment.FollowsSelectedLeft,
                            sourceFaceByFace,
                            parameterByVertex,
                            labelsByFace))
                    {
                        return false;
                    }
                }
            }

            // A true original shared Brep seam blocks a wrong chart-bank union. It is not automatically a
            // Region interface; role differences are checked separately after hard membership is resolved.
            for (var edge = 0; edge < mesh.TopologyEdges.Count; edge++)
            {
                var faces = mesh.TopologyEdges.GetConnectedFaces(edge);
                if (faces is null || faces.Length != 2)
                {
                    continue;
                }

                var firstSource = sourceFaceByFace[faces[0]];
                var secondSource = sourceFaceByFace[faces[1]];
                if (firstSource != secondSource)
                {
                    if (!BrepFacesShareEdge(sourceBrep, firstSource, secondSource))
                    {
                        return false;
                    }

                    graphBarriers.Add(edge);
                }
            }

            var banks = BuildMeshFaceComponents(mesh, graphBarriers);
            var membership = new RegionMembership[mesh.Faces.Count];
            var bankMembership = new Dictionary<int, RegionMembership>();
            for (var face = 0; face < mesh.Faces.Count; face++)
            {
                var sourceFace = sourceFaceByFace[face];
                var root = Find(banks, face);
                RegionMembership selected;
                if (RegionAreaSourceConstraintNormalizer.IsSelectedSourcePart(
                        area.SourceConstraints, area.TargetSource, sourceFace))
                {
                    selected = RegionMembership.Inside;
                }
                else if (labelsByFace.TryGetValue(face, out var hardLabel))
                {
                    selected = hardLabel;
                }
                else if (!patchesBySourceFace.TryGetValue(sourceFace, out var facePatches) ||
                    facePatches.Count == 0)
                {
                    selected = RegionMembership.Outside;
                }
                else
                {
                    if (!TryBuildFaceUvChart(mesh, face, parameterByVertex, scope, out var polygon, out var chart) ||
                        !TryClassifyTrimmedFaceHardWitness(
                            chart, polygon, facePatches, uvToleranceBySourceFace[sourceFace], out selected))
                    {
                        return false;
                    }
                }

                if (bankMembership.TryGetValue(root, out var prior) && prior != selected)
                {
                    return false;
                }

                bankMembership[root] = selected;
                membership[face] = selected;
            }

            for (var edge = 0; edge < mesh.TopologyEdges.Count; edge++)
            {
                var faces = mesh.TopologyEdges.GetConnectedFaces(edge);
                if (faces is null || faces.Length != 2)
                {
                    continue;
                }

                if (membership[faces[0]] == membership[faces[1]])
                {
                    if (certifiedCutEdges.Contains(edge))
                    {
                        return false;
                    }

                    continue;
                }

                var sameSourceFace = sourceFaceByFace[faces[0]] == sourceFaceByFace[faces[1]];
                if (sameSourceFace && !certifiedCutEdges.Contains(edge))
                {
                    return false;
                }

                if (!sameSourceFace && !BrepFacesShareEdge(
                        sourceBrep, sourceFaceByFace[faces[0]], sourceFaceByFace[faces[1]]))
                {
                    return false;
                }
            }

            if (membership.Length != mesh.Faces.Count)
            {
                return false;
            }

            region = new ResolvedRegion(membership);
            return true;
        }
        catch (Exception)
        {
            region = default;
            return false;
        }
        finally
        {
            scope.Dispose();
            for (var index = 0; index < patches.Count; index++)
            {
                patches[index].Dispose();
            }
        }
    }

    private static bool TryValidateCp1AreaArcCoverage(
        int sourceFaceIndex,
        IReadOnlyList<TrimmedSourceContour> contours,
        IReadOnlyList<ConformedBrepCp0NativePath> paths,
        out Dictionary<ConformedBrepCp0NativePath, (TrimmedSourceArc Arc, bool FollowsSelectedLeft)> arcByPath)
    {
        arcByPath = new Dictionary<ConformedBrepCp0NativePath, (TrimmedSourceArc Arc, bool FollowsSelectedLeft)>();
        var rangesByArc = new Dictionary<TrimmedSourceArc, List<(double Low, double High)>>();
        foreach (var path in paths)
        {
            if (path is null || path.SourceFaceIndex != sourceFaceIndex || path.IsBoundaryPath ||
                !double.IsFinite(path.SourceT0) || !double.IsFinite(path.SourceT1) ||
                path.SourceT0 == path.SourceT1)
            {
                return false;
            }

            var arc = FindCp1PathArc(path, contours, out var followsSelectedLeft);
            if (arc is null)
            {
                return false;
            }

            if (!arcByPath.TryAdd(path, (arc, followsSelectedLeft)))
            {
                return false;
            }
            if (!rangesByArc.TryGetValue(arc, out var ranges))
            {
                ranges = new List<(double Low, double High)>();
                rangesByArc.Add(arc, ranges);
            }

            ranges.Add((Math.Min(path.SourceT0, path.SourceT1), Math.Max(path.SourceT0, path.SourceT1)));
        }

        foreach (var contour in contours)
        {
            foreach (var arc in contour.Arcs)
            {
                if (!rangesByArc.TryGetValue(arc, out var ranges) || ranges.Count == 0)
                {
                    return false;
                }

                ranges.Sort((left, right) => left.Low.CompareTo(right.Low));
                var cursor = Math.Min(arc.Start, arc.End);
                var tEnvelope = ParameterDomainEnvelope(arc.Source.Domain.Length);
                foreach (var range in ranges)
                {
                    if (Math.Abs(range.Low - cursor) > tEnvelope || !(range.High > range.Low))
                    {
                        return false;
                    }

                    cursor = range.High;
                }

                if (Math.Abs(cursor - Math.Max(arc.Start, arc.End)) > tEnvelope)
                {
                    return false;
                }
            }
        }

        return arcByPath.Count == paths.Count && rangesByArc.Count == contours.Sum(contour => contour.Arcs.Count);
    }

    private static bool TryValidateCp1AreaPathUvLocator(
        Brep sourceBrep,
        ConformedBrepCp0NativePath path,
        TrimmedSourceArc arc,
        double absoluteTolerance)
    {
        if (path.SourceFaceIndex < 0 || path.SourceFaceIndex >= sourceBrep.Faces.Count ||
            !arc.Source.Domain.IncludesParameter(path.SourceT0) ||
            !arc.Source.Domain.IncludesParameter(path.SourceT1))
        {
            return false;
        }

        var startUv = arc.Source.PointAt(path.SourceT0);
        var endUv = arc.Source.PointAt(path.SourceT1);
        var surface = sourceBrep.Faces[path.SourceFaceIndex].UnderlyingSurface();
        if (!startUv.IsValid || !endUv.IsValid || surface is null)
        {
            return false;
        }

        var start = surface.PointAt(startUv.X, startUv.Y);
        var end = surface.PointAt(endUv.X, endUv.Y);
        var chord = path.ChordEnd - path.ChordStart;
        if (!IsFinitePoint(start) || !IsFinitePoint(end) ||
            !IsFinitePoint(path.ChordStart) || !IsFinitePoint(path.ChordEnd) ||
            !IsFiniteVector(chord) || !double.IsFinite(path.WorldBound) || path.WorldBound < 0.0 ||
            !double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0)
        {
            return false;
        }

        // IP-06 section 2c-ii: one bounded Binary64 re-evaluation envelope per endpoint. P is this round's
        // Native UV -> World re-evaluation, Q the frozen W1 chord endpoint, L that chord's difference; E pays
        // only the same-source repeated double evaluation's own representation difference, and B adds it to
        // the original W1 path.WorldBound. No bare Distance<=Tdoc, no fixed epsilon, no W2 combined bound.
        static bool WithinEnvelope(
            Point3d point, Point3d chordPoint, Vector3d chordVector, double worldBound, double tolerance)
        {
            var scale = Math.Abs(point.X) + Math.Abs(chordPoint.X) + Math.Abs(chordVector.X) +
                Math.Abs(point.Y) + Math.Abs(chordPoint.Y) + Math.Abs(chordVector.Y) +
                Math.Abs(point.Z) + Math.Abs(chordPoint.Z) + Math.Abs(chordVector.Z);
            var ulp = Math.Sqrt(
                Math.Pow(Ulp(point.X) + Ulp(chordPoint.X), 2.0) +
                Math.Pow(Ulp(point.Y) + Ulp(chordPoint.Y), 2.0) +
                Math.Pow(Ulp(point.Z) + Ulp(chordPoint.Z), 2.0));
            var envelope = RoundUp((2.0 * Cp1Gamma8 * scale) + ulp);
            var bound = RoundUp(worldBound + envelope);
            return double.IsFinite(envelope) && double.IsFinite(bound) && bound <= tolerance &&
                point.DistanceTo(chordPoint) <= bound;
        }

        return WithinEnvelope(start, path.ChordStart, chord, path.WorldBound, absoluteTolerance) &&
            WithinEnvelope(end, path.ChordEnd, chord, path.WorldBound, absoluteTolerance);
    }

    private static TrimmedSourceArc? FindCp1PathArc(
        ConformedBrepCp0NativePath path,
        IReadOnlyList<TrimmedSourceContour> contours,
        out bool followsSelectedLeft)
    {
        followsSelectedLeft = false;
        TrimmedSourceArc? match = null;
        foreach (var contour in contours)
        {
            foreach (var arc in contour.Arcs)
            {
                if (arc.ConstraintIndex != path.ConstraintIndex || arc.LoopIndex != path.LoopIndex ||
                    path.SourceT0 < Math.Min(arc.Start, arc.End) ||
                    path.SourceT1 < Math.Min(arc.Start, arc.End) ||
                    path.SourceT0 > Math.Max(arc.Start, arc.End) ||
                    path.SourceT1 > Math.Max(arc.Start, arc.End))
                {
                    continue;
                }

                if (match is not null)
                {
                    return null;
                }

                match = arc;
                followsSelectedLeft =
                    (path.SourceT1 > path.SourceT0) == (arc.End > arc.Start);
            }
        }

        return match;
    }

    private static bool TryLabelCp1AreaBarrierEdge(
        Mesh mesh,
        int edgeIndex,
        double sStart,
        double sEnd,
        ConformedBrepCp0NativePath path,
        bool followsSelectedLeft,
        int[] sourceFaceByFace,
        Point2d[] sourceUvByVertex,
        Dictionary<int, RegionMembership> labelsByFace)
    {
        var faces = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
        if (faces is null || faces.Length == 1)
        {
            // A source naked edge is a terminal witness, not an Inside/Outside mate or a Rim.
            return true;
        }

        if (faces.Length != 2)
        {
            return false;
        }

        var pair = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
        var firstPoint = TopologyVertexPoint(mesh, pair.I);
        var secondPoint = TopologyVertexPoint(mesh, pair.J);
        var start = PointAtChord(path, sStart);
        var end = PointAtChord(path, sEnd);
        var firstIsStart = firstPoint.DistanceTo(start) < firstPoint.DistanceTo(end);
        var secondIsStart = secondPoint.DistanceTo(start) < secondPoint.DistanceTo(end);
        if (firstIsStart == secondIsStart)
        {
            return false;
        }

        var pathStartTopology = firstIsStart ? pair.I : pair.J;
        var pathEndTopology = firstIsStart ? pair.J : pair.I;
        foreach (var face in faces)
        {
            if (face < 0 || face >= mesh.Faces.Count ||
                sourceFaceByFace[face] != path.SourceFaceIndex ||
                !TryFaceCornerUvForTopology(mesh, face, pathStartTopology, sourceUvByVertex, out var startUv) ||
                !TryFaceCornerUvForTopology(mesh, face, pathEndTopology, sourceUvByVertex, out var endUv))
            {
                return false;
            }

            var u0 = followsSelectedLeft ? startUv : endUv;
            var u1 = followsSelectedLeft ? endUv : startUv;
            var faceCorners = FaceActualCorners(mesh.Faces.GetFace(face));
            var sawCorner = false;
            RegionMembership? faceLabel = null;
            foreach (var actual in faceCorners)
            {
                var topology = mesh.TopologyVertices.TopologyVertexIndex(actual);
                if (topology == pair.I || topology == pair.J)
                {
                    continue;
                }

                var q = sourceUvByVertex[actual];
                var p = (u1.X - u0.X) * (q.Y - u0.Y);
                var r = (u1.Y - u0.Y) * (q.X - u0.X);
                var d = p - r;
                var error = (3.0 + (16.0 * Cp1UnitRoundoff)) * Cp1UnitRoundoff *
                    (Math.Abs(p) + Math.Abs(r));
                if (!double.IsFinite(d) || !double.IsFinite(error) || !(error >= 0.0))
                {
                    return false;
                }

                var label = d > error ? RegionMembership.Inside :
                    d < -error ? RegionMembership.Outside : (RegionMembership?)null;
                if (label is null || (faceLabel is not null && faceLabel.Value != label.Value))
                {
                    return false;
                }

                faceLabel = label;
                sawCorner = true;
            }

            if (!sawCorner || faceLabel is null ||
                (labelsByFace.TryGetValue(face, out var previous) && previous != faceLabel.Value))
            {
                return false;
            }

            labelsByFace[face] = faceLabel.Value;
        }

        return true;
    }

    private static bool TryFaceCornerUvForTopology(
        Mesh mesh,
        int faceIndex,
        int topologyVertex,
        Point2d[] sourceUvByVertex,
        out Point2d uv)
    {
        uv = default;
        var found = false;
        foreach (var actual in FaceActualCorners(mesh.Faces.GetFace(faceIndex)))
        {
            if (mesh.TopologyVertices.TopologyVertexIndex(actual) != topologyVertex)
            {
                continue;
            }

            if (found)
            {
                return false;
            }

            uv = sourceUvByVertex[actual];
            found = true;
        }

        return found && double.IsFinite(uv.X) && double.IsFinite(uv.Y);
    }

    private static bool BrepFacesShareEdge(Brep brep, int firstFace, int secondFace)
    {
        if (firstFace < 0 || firstFace >= brep.Faces.Count ||
            secondFace < 0 || secondFace >= brep.Faces.Count || firstFace == secondFace)
        {
            return false;
        }

        for (var edge = 0; edge < brep.Edges.Count; edge++)
        {
            var adjacent = brep.Edges[edge].AdjacentFaces();
            if (adjacent is not null && adjacent.Length == 2 &&
                ((adjacent[0] == firstFace && adjacent[1] == secondFace) ||
                 (adjacent[0] == secondFace && adjacent[1] == firstFace)))
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// Classifies one face using only its strictly interior UV witness and the existing W5 OR. This is shared
    /// with the post-conform CP1 path, whose native cut barrier has already proved which faces are crossed and
    /// must not re-clip the original NURBS contours against a materialized facet chord.
    /// </summary>
    private static bool TryClassifyTrimmedFaceHardWitness(
        FaceUvChart chart,
        Curve facePolygon,
        IReadOnlyList<TrimmedPatchRegion> patches,
        double uvTolerance,
        out RegionMembership membership)
    {
        membership = RegionMembership.Outside;
        if (!TryPickTrimmedFaceWitness(chart, facePolygon, uvTolerance, out var witness) ||
            !TryIsTrimmedPointSelected(patches, witness, uvTolerance, out var selected))
        {
            return false;
        }

        membership = selected ? RegionMembership.Inside : RegionMembership.Outside;
        return true;
    }

    /// <summary>
    /// One strictly interior witness of a current face in the accepted source UV chart. A candidate is taken
    /// from the face's real triangulation (for a quad the same native short-diagonal split the facet map in
    /// <see cref="TryMapUvToFace3d"/> uses) and is accepted only when the native point-in-polygon containment
    /// puts it strictly <see cref="PointContainment.Inside"/> the face polygon. A concave UV quad whose
    /// vertex-0 fan centroid falls in the removed notch can therefore never be published as a selected
    /// witness; when no triangulation centroid certifies Inside, the face fails closed.
    /// </summary>
    private static bool TryPickTrimmedFaceWitness(
        FaceUvChart chart, Curve facePolygon, double uvTolerance, out Point3d witness)
    {
        witness = default;
        var count = chart.Parameters.Length;
        if (count < 3)
        {
            return false;
        }

        var best = double.NegativeInfinity;
        var found = false;
        var origin = count == 4 &&
                     chart.Points[0].DistanceTo(chart.Points[2]) > chart.Points[1].DistanceTo(chart.Points[3])
            ? 1
            : 0;
        for (var index = 1; index + 1 < count; index++)
        {
            if (TryCertifyTrimmedWitness(
                    chart, facePolygon, uvTolerance,
                    origin, (origin + index) % count, (origin + index + 1) % count,
                    ref best, ref witness))
            {
                found = true;
            }
        }

        return found;
    }

    private static bool TryCertifyTrimmedWitness(
        FaceUvChart chart,
        Curve facePolygon,
        double uvTolerance,
        int a,
        int b,
        int c,
        ref double best,
        ref Point3d witness)
    {
        var first = chart.Parameters[a];
        var second = chart.Parameters[b];
        var third = chart.Parameters[c];
        var area = Math.Abs(
            ((second.X - first.X) * (third.Y - first.Y)) - ((third.X - first.X) * (second.Y - first.Y)));
        var areaScale = (second - first).Length * (third - first).Length;
        if (!(area > DimensionlessEnvelope(areaScale)) || area <= best)
        {
            return false;
        }

        var candidate = new Point3d(
            (first.X + second.X + third.X) / 3.0, (first.Y + second.Y + third.Y) / 3.0, 0.0);
        if (facePolygon.Contains(candidate, Plane.WorldXY, uvTolerance) != PointContainment.Inside)
        {
            return false;
        }

        best = area;
        witness = candidate;
        return true;
    }

    /// <summary>
    /// The W5 logical-OR membership of one UV point over the accepted one-face patches of its source face.
    /// Each patch contributes one of four states on the SAME native <c>Contains</c> facts: an Outer
    /// <see cref="PointContainment.Unset"/> (or any evaluated Hole Unset) is invalid; an Outer
    /// <see cref="PointContainment.Coincident"/> is uncertain; an Outer Inside is definitely outside when
    /// any Hole is Inside, uncertain when no Hole is Inside but some Hole is Coincident, and definitely
    /// inside when every Hole is Outside. The fold is order-independent: any invalid fails the whole input
    /// closed, otherwise a definitely-inside patch wins, otherwise any uncertainty fails closed, otherwise
    /// the point is Outside. Coincident is never widened to Inside and Unset is never downgraded to
    /// Coincident, so reordered or duplicated accepted patches keep one W5 OR.
    /// </summary>
    private static bool TryIsTrimmedPointSelected(
        IReadOnlyList<TrimmedPatchRegion> patches, Point3d uv, double uvTolerance, out bool selected)
    {
        selected = false;
        var definitelyInside = false;
        var coincidentWithoutProof = false;
        for (var patchIndex = 0; patchIndex < patches.Count; patchIndex++)
        {
            var patch = patches[patchIndex];
            var outer = patch.Outer.Contains(uv, Plane.WorldXY, uvTolerance);
            if (outer == PointContainment.Unset)
            {
                return false;
            }

            if (outer == PointContainment.Coincident)
            {
                coincidentWithoutProof = true;
                continue;
            }

            if (outer == PointContainment.Outside)
            {
                continue;
            }

            if (outer != PointContainment.Inside)
            {
                return false;
            }

            var definitelyInHole = false;
            var coincidentHole = false;
            var holes = patch.Holes;
            for (var holeIndex = 0; holeIndex < holes.Count; holeIndex++)
            {
                var hole = holes[holeIndex].Contains(uv, Plane.WorldXY, uvTolerance);
                if (hole == PointContainment.Unset)
                {
                    return false;
                }

                if (hole == PointContainment.Inside)
                {
                    definitelyInHole = true;
                }
                else if (hole == PointContainment.Coincident)
                {
                    coincidentHole = true;
                }
                else if (hole != PointContainment.Outside)
                {
                    return false;
                }
            }

            if (definitelyInHole)
            {
                continue;
            }

            if (coincidentHole)
            {
                coincidentWithoutProof = true;
            }
            else
            {
                definitelyInside = true;
            }
        }

        selected = definitelyInside;
        return definitelyInside || !coincidentWithoutProof;
    }

    /// <summary>
    /// Builds the effective selected/unselected interface of every original W6 face-local loop of one source
    /// face. Each loop keeps its exact constraint ordinal, original face-local loop ordinal and native
    /// parameter domain; it is split only at real native point/overlap events from
    /// <see cref="Intersection.CurveCurve"/>. A split arc is kept iff the same W5 OR differs on its two local
    /// sides and is oriented so the selected region lies on the arc's left. Coincident (duplicate or
    /// reversed) arcs are deduplicated, then linked into closed/native contours only through the unique
    /// selected-sector continuation.
    /// </summary>
    private static bool TryBuildSourceFaceContours(
        IReadOnlyList<TrimmedPatchRegion> patches,
        double uvTolerance,
        NativeCurveScope scope,
        out List<TrimmedSourceContour> contours)
    {
        contours = new List<TrimmedSourceContour>();

        var constraints = new List<int>();
        var loopIndices = new List<int>();
        var curves = new List<Curve>();
        var domains = new List<Interval>();
        for (var patchIndex = 0; patchIndex < patches.Count; patchIndex++)
        {
            var patch = patches[patchIndex];
            for (var loopIndex = 0; loopIndex < patch.OriginalLoopCount; loopIndex++)
            {
                var lifted = scope.Own(patch.OriginalLoop(loopIndex).DuplicateCurve());
                if (lifted is null || !lifted.ChangeDimension(3))
                {
                    return false;
                }

                constraints.Add(patch.ConstraintIndex);
                loopIndices.Add(loopIndex);
                curves.Add(lifted);
                domains.Add(lifted.Domain);
            }
        }

        if (curves.Count == 0)
        {
            return true;
        }

        var splits = new List<double>[curves.Count];
        for (var index = 0; index < curves.Count; index++)
        {
            splits[index] = new List<double> { domains[index].Min, domains[index].Max };
        }

        for (var first = 0; first < curves.Count; first++)
        {
            for (var second = first + 1; second < curves.Count; second++)
            {
                CurveIntersections? events;
                try
                {
                    events = Intersection.CurveCurve(curves[first], curves[second], uvTolerance, uvTolerance);
                }
                catch (Exception)
                {
                    return false;
                }

                using var ownedEvents = events;
                if (events is null)
                {
                    return false;
                }

                foreach (var native in events)
                {
                    if (native.IsPoint)
                    {
                        splits[first].Add(native.ParameterA);
                        splits[second].Add(native.ParameterB);
                    }
                    else if (native.IsOverlap)
                    {
                        splits[first].Add(native.OverlapA.T0);
                        splits[first].Add(native.OverlapA.T1);
                        splits[second].Add(native.OverlapB.T0);
                        splits[second].Add(native.OverlapB.T1);
                    }
                }
            }
        }

        var arcs = new List<TrimmedSourceArc>();
        for (var index = 0; index < curves.Count; index++)
        {
            var cuts = NormalizeTrimmedSourceCuts(curves[index], splits[index], domains[index], uvTolerance);
            if (cuts.Count <= 2)
            {
                if (!TryBuildTrimmedSourceArc(
                        patches, curves, constraints[index], loopIndices[index], curves[index],
                        domains[index].Min, domains[index].Max, uvTolerance, arcs))
                {
                    return false;
                }

                continue;
            }

            for (var cutIndex = 0; cutIndex + 1 < cuts.Count; cutIndex++)
            {
                if (!TryBuildTrimmedSourceArc(
                        patches, curves, constraints[index], loopIndices[index], curves[index],
                        cuts[cutIndex], cuts[cutIndex + 1], uvTolerance, arcs))
                {
                    return false;
                }
            }
        }

        var deduped = DedupTrimmedSourceArcs(arcs, uvTolerance);
        return TryLinkTrimmedSourceContours(deduped, uvTolerance, contours);
    }

    private static List<double> NormalizeTrimmedSourceCuts(
        Curve curve, List<double> values, Interval domain, double tolerance)
    {
        values.Sort();
        var result = new List<double>();
        for (var index = 0; index < values.Count; index++)
        {
            var value = values[index];
            if (value < domain.Min - tolerance || value > domain.Max + tolerance)
            {
                continue;
            }

            value = Math.Min(domain.Max, Math.Max(domain.Min, value));
            // Coincidence is decided by the evaluated original-loop UV location, not by a raw parameter
            // delta: a curve domain uses an arbitrary parameterization unrelated to the UV unit the
            // tolerance is measured in.
            if (result.Count == 0 ||
                curve.PointAt(value).DistanceTo(curve.PointAt(result[result.Count - 1])) > tolerance)
            {
                result.Add(value);
            }
            else
            {
                result[result.Count - 1] = Math.Max(result[result.Count - 1], value);
            }
        }

        if (result.Count == 0 || result[0] > domain.Min)
        {
            result.Insert(0, domain.Min);
        }

        if (result[result.Count - 1] < domain.Max)
        {
            result.Add(domain.Max);
        }

        return result;
    }

    private static bool TryBuildTrimmedSourceArc(
        IReadOnlyList<TrimmedPatchRegion> patches,
        IReadOnlyList<Curve> loops,
        int constraintIndex,
        int loopIndex,
        Curve curve,
        double start,
        double end,
        double uvTolerance,
        List<TrimmedSourceArc> arcs)
    {
        var low = Math.Min(start, end);
        var high = Math.Max(start, end);
        var span = high - low;
        if (!(span > 0.0))
        {
            return false;
        }

        var fractions = new[] { 0.5, 0.375, 0.625, 0.25, 0.75, 0.125, 0.875, 0.0625, 0.9375 };
        var sawDecisive = false;
        var uvScale = curve.GetBoundingBox(true).Diagonal.Length;
        for (var index = 0; index < fractions.Length; index++)
        {
            var probe = low + (span * fractions[index]);
            var tangent = curve.TangentAt(probe);
            var left = new Vector3d(-tangent.Y, tangent.X, 0.0);
            if (!(left.Length > DimensionlessEnvelope(uvScale)))
            {
                continue;
            }

            left.Unitize();
            var uv = curve.PointAt(probe);
            if (!TryTrimmedPerpendicularOffset(loops, uv, left, uvTolerance, out var offset))
            {
                continue;
            }
            var leftPoint = uv + (left * offset);
            var rightPoint = uv - (left * offset);
            if (!TryIsTrimmedPointSelected(patches, leftPoint, uvTolerance, out var leftSelected) ||
                !TryIsTrimmedPointSelected(patches, rightPoint, uvTolerance, out var rightSelected))
            {
                continue;
            }

            if (leftSelected == rightSelected)
            {
                // A genuine selected-selected or unselected-unselected arc; remember it in case every other
                // candidate is a degenerate corner probe and keep scanning for a differing-side candidate.
                sawDecisive = true;
                continue;
            }

            arcs.Add(leftSelected
                ? new TrimmedSourceArc(constraintIndex, loopIndex, curve, start, end, probe)
                : new TrimmedSourceArc(constraintIndex, loopIndex, curve, end, start, probe));
            return true;
        }

        return sawDecisive;
    }

    /// <summary>
    /// A quarter of the smallest perpendicular clearance from the probe point to any original loop boundary
    /// in either direction. The clearance is measured by a native ray/native-loop intersection, so the probe
    /// is separated from every source boundary without an arbitrary or source-domain-scaled epsilon, and it
    /// can never overshoot the owning patch to land past its opposite edge. The ray reach is the union UV
    /// bounding-box diagonal of the actual original loops, so it spans the real patch at any native scale
    /// instead of a hidden fixed length.
    /// </summary>
    private static bool TryTrimmedPerpendicularOffset(
        IReadOnlyList<Curve> loops, Point3d uv, Vector3d left, double uvTolerance, out double offset)
    {
        offset = 0.0;
        if (!TryTrimmedRayReach(loops, out var reach) ||
            !TryTrimmedRayClearance(loops, uv, left, reach, uvTolerance, out var leftClearance) ||
            !TryTrimmedRayClearance(loops, uv, -left, reach, uvTolerance, out var rightClearance))
        {
            return false;
        }

        var clearance = Math.Min(leftClearance, rightClearance);
        if (!double.IsFinite(clearance) || !(clearance > 0.0))
        {
            return false;
        }

        offset = clearance * 0.25;
        return true;
    }

    /// <summary>
    /// The finite native ray reach of one original-loop group: the diagonal of the union UV bounding box.
    /// The probe and every loop lie inside that box, so the ray always spans the real patch without a hidden
    /// fixed length; a degenerate or non-finite box fails closed.
    /// </summary>
    private static bool TryTrimmedRayReach(IReadOnlyList<Curve> loops, out double reach)
    {
        reach = 0.0;
        if (loops.Count == 0)
        {
            return false;
        }

        var bounds = BoundingBox.Empty;
        for (var index = 0; index < loops.Count; index++)
        {
            var box = loops[index].GetBoundingBox(true);
            if (!box.IsValid)
            {
                return false;
            }

            bounds.Union(box);
        }

        if (!bounds.IsValid)
        {
            return false;
        }

        reach = bounds.Diagonal.Length;
        return double.IsFinite(reach) && reach > 0.0;
    }

    private static bool TryTrimmedRayClearance(
        IReadOnlyList<Curve> loops, Point3d uv, Vector3d direction, double reach, double uvTolerance,
        out double clearance)
    {
        clearance = double.PositiveInfinity;
        var end = uv + (direction * reach);
        for (var index = 0; index < loops.Count; index++)
        {
            CurveIntersections? events;
            try
            {
                using var segment = new LineCurve(uv, end);
                var domain = segment.Domain;
                var span = domain.T1 - domain.T0;
                if (!(span > 0.0))
                {
                    return false;
                }

                events = Intersection.CurveCurve(segment, loops[index], uvTolerance, uvTolerance);
                using var ownedEvents = events;
                if (events is null)
                {
                    continue;
                }

                foreach (var intersection in events)
                {
                    if (intersection.IsPoint)
                    {
                        var fraction = (intersection.ParameterA - domain.T0) / span;
                        var distance = fraction * reach;
                        if (fraction > 1.0e-9 && distance < clearance)
                        {
                            clearance = distance;
                        }
                    }
                    else if (intersection.IsOverlap)
                    {
                        var low = Math.Min(intersection.OverlapA.T0, intersection.OverlapA.T1);
                        var fraction = (low - domain.T0) / span;
                        if (fraction > 1.0e-9 && fraction * reach < clearance)
                        {
                            clearance = fraction * reach;
                        }
                    }
                }
            }
            catch (Exception)
            {
                return false;
            }
        }

        return true;
    }

    private static List<TrimmedSourceArc> DedupTrimmedSourceArcs(List<TrimmedSourceArc> arcs, double uvTolerance)
    {
        var result = new List<TrimmedSourceArc>();
        for (var index = 0; index < arcs.Count; index++)
        {
            var candidate = arcs[index];
            var duplicate = false;
            for (var kept = 0; kept < result.Count; kept++)
            {
                if (TrimmedSourceArcsCoincide(candidate, result[kept], uvTolerance))
                {
                    duplicate = true;
                    break;
                }
            }

            if (!duplicate)
            {
                result.Add(candidate);
            }
        }

        return result;
    }

    private static bool TrimmedSourceArcsCoincide(TrimmedSourceArc left, TrimmedSourceArc right, double uvTolerance)
    {
        var leftMiddle = left.Source.PointAt((left.Start + left.End) * 0.5);
        var rightMiddle = right.Source.PointAt((right.Start + right.End) * 0.5);
        var sameDirection =
            left.StartUv.DistanceTo(right.StartUv) <= uvTolerance &&
            left.EndUv.DistanceTo(right.EndUv) <= uvTolerance &&
            leftMiddle.DistanceTo(rightMiddle) <= uvTolerance;
        if (sameDirection)
        {
            return true;
        }

        return left.StartUv.DistanceTo(right.EndUv) <= uvTolerance &&
               left.EndUv.DistanceTo(right.StartUv) <= uvTolerance &&
               leftMiddle.DistanceTo(rightMiddle) <= uvTolerance;
    }

    private static bool TryLinkTrimmedSourceContours(
        List<TrimmedSourceArc> arcs, double uvTolerance, List<TrimmedSourceContour> contours)
    {
        var count = arcs.Count;
        var next = new int[count];
        var startConsumed = new bool[count];
        for (var index = 0; index < count; index++)
        {
            next[index] = -1;
            var best = -1;
            var bestAngle = double.PositiveInfinity;
            for (var candidate = 0; candidate < count; candidate++)
            {
                if (candidate == index || startConsumed[candidate] ||
                    arcs[index].EndUv.DistanceTo(arcs[candidate].StartUv) > uvTolerance)
                {
                    continue;
                }

                var angle = TrimmedSourceCcwAngle(arcs[index].EndTangent, arcs[candidate].StartTangent);
                if (angle < bestAngle)
                {
                    bestAngle = angle;
                    best = candidate;
                }
            }

            if (best >= 0)
            {
                startConsumed[best] = true;
                next[index] = best;
            }
        }

        var visited = new bool[count];
        for (var index = 0; index < count; index++)
        {
            if (visited[index] || startConsumed[index])
            {
                continue;
            }

            if (!TryAppendTrimmedSourceChain(arcs, next, visited, index, contours))
            {
                return false;
            }
        }

        for (var index = 0; index < count; index++)
        {
            if (!visited[index] && !TryAppendTrimmedSourceChain(arcs, next, visited, index, contours))
            {
                return false;
            }
        }

        return true;
    }

    private static bool TryAppendTrimmedSourceChain(
        List<TrimmedSourceArc> arcs, int[] next, bool[] visited, int start, List<TrimmedSourceContour> contours)
    {
        var chain = new List<TrimmedSourceArc>();
        var current = start;
        var closed = false;
        while (current >= 0)
        {
            if (visited[current])
            {
                closed = current == start;
                break;
            }

            visited[current] = true;
            chain.Add(arcs[current]);
            current = next[current];
        }

        if (chain.Count == 0)
        {
            return true;
        }

        if (chain.Count == 1)
        {
            closed = chain[0].StartUv.DistanceTo(chain[0].EndUv) <= RhinoMath.ZeroTolerance;
        }

        contours.Add(new TrimmedSourceContour(chain, closed));
        return true;
    }

    private static double TrimmedSourceCcwAngle(Vector3d incoming, Vector3d outgoing)
    {
        var dot = (incoming.X * outgoing.X) + (incoming.Y * outgoing.Y);
        var cross = (incoming.X * outgoing.Y) - (incoming.Y * outgoing.X);
        var angle = Math.Atan2(cross, dot);
        return angle < 0.0 ? angle + (2.0 * Math.PI) : angle;
    }

    /// <summary>
    /// Clips one effective source contour to a current UV face. A closed contour that never touches the face
    /// boundary is emitted as ONE contained source-backed <see cref="RegionBoundaryHitKind.FaceInterior"/>.
    /// Otherwise every source arc is split at its real native face-edge point/overlap events; each strictly
    /// face-interior piece emits an ordered source interval and each real edge/vertex event is a genuine
    /// topology hit. Fully aligned pieces emit nothing and invent no midpoint crossing.
    /// </summary>
    private static bool TryClipSourceContourToFace(
        Mesh mesh,
        int faceIndex,
        TrimmedSourceContour contour,
        FaceUvChart chart,
        Curve facePolygon,
        double uvTolerance,
        double absoluteTolerance,
        NativeCurveScope scope,
        TrimmedAreaHitCollector collector,
        out bool crossed)
    {
        crossed = false;

        var arcEvents = new List<TrimmedArcFaceEvent>[contour.Arcs.Count];
        var arcOverlaps = new TrimmedOverlapMap[contour.Arcs.Count];
        var hasBoundaryContact = false;
        for (var arcIndex = 0; arcIndex < contour.Arcs.Count; arcIndex++)
        {
            if (!TryCollectTrimmedArcFaceEvents(
                    contour.Arcs[arcIndex], chart, uvTolerance, scope, out arcEvents[arcIndex], out arcOverlaps[arcIndex]))
            {
                return false;
            }

            hasBoundaryContact |= arcEvents[arcIndex].Count > 0;
        }

        if (contour.Closed && !hasBoundaryContact && contour.Arcs.Count > 0)
        {
            var arcs = contour.Arcs;
            for (var arcIndex = 0; arcIndex < arcs.Count; arcIndex++)
            {
                var next = arcIndex + 1 == arcs.Count ? 0 : arcIndex + 1;
                if (arcs[arcIndex].EndUv.DistanceTo(arcs[next].StartUv) > uvTolerance)
                {
                    return false;
                }
            }

            var uv = arcs[0].Source.PointAt(arcs[0].Start);
            var relation = facePolygon.Contains(uv, Plane.WorldXY, uvTolerance);
            if (relation == PointContainment.Inside)
            {
                for (var arcIndex = 0; arcIndex < arcs.Count; arcIndex++)
                {
                    var arc = arcs[arcIndex];
                    if (!TryMapUvToFace3d(chart, ToUv2d(arc.StartUv), out var entryPoint) ||
                        !TryMapUvToFace3d(chart, ToUv2d(arc.EndUv), out var exitPoint))
                    {
                        return false;
                    }

                    collector.AddFaceInterior(
                        contour.Id,
                        RegionBoundaryHit.FaceInterior(
                            faceIndex,
                            arc.ConstraintIndex,
                            arc.LoopIndex,
                            entryPoint,
                            arc.Start,
                            exitPoint,
                            arc.End),
                        arcIndex);
                }

                crossed = true;
            }

            return true;
        }

        var sortBase = 0.0;
        for (var arcIndex = 0; arcIndex < contour.Arcs.Count; arcIndex++)
        {
            if (!TryClipTrimmedSourceArc(
                    mesh, contour.Id, faceIndex, sortBase, contour.Arcs[arcIndex], arcEvents[arcIndex],
                    arcOverlaps[arcIndex], chart, facePolygon, uvTolerance, absoluteTolerance, collector,
                    out var arcCrossed))
            {
                return false;
            }

            crossed |= arcCrossed;
            sortBase += Math.Abs(contour.Arcs[arcIndex].End - contour.Arcs[arcIndex].Start);
        }

        return true;
    }

    private static bool TryCollectTrimmedArcFaceEvents(
        TrimmedSourceArc arc,
        FaceUvChart chart,
        double uvTolerance,
        NativeCurveScope scope,
        out List<TrimmedArcFaceEvent> events,
        out TrimmedOverlapMap overlaps)
    {
        events = new List<TrimmedArcFaceEvent>();
        overlaps = new TrimmedOverlapMap();
        var low = Math.Min(arc.Start, arc.End);
        var high = Math.Max(arc.Start, arc.End);
        if (!double.IsFinite(low) || !double.IsFinite(high) ||
            !arc.Source.Domain.IncludesParameter(low) || !arc.Source.Domain.IncludesParameter(high))
        {
            return false;
        }

        var corners = chart.Parameters.Length;
        for (var corner = 0; corner < corners; corner++)
        {
            var next = (corner + 1) % corners;
            var edge = scope.Own(new LineCurve(
                ToUvPoint(chart.Parameters[corner]), ToUvPoint(chart.Parameters[next])));
            CurveIntersections? intersections;
            try
            {
                intersections = Intersection.CurveCurve(arc.Source, edge, uvTolerance, uvTolerance);
            }
            catch (Exception)
            {
                return false;
            }

            using var ownedIntersections = intersections;
            if (intersections is null)
            {
                return false;
            }

            foreach (var intersection in intersections)
            {
                if (intersection.IsPoint)
                {
                    if (!TryAddTrimmedArcFaceEvent(
                            events, arc, chart, intersection.ParameterA, corner, low, high, uvTolerance))
                    {
                        return false;
                    }

                    continue;
                }

                if (!intersection.IsOverlap)
                {
                    continue;
                }

                var overlapStart = intersection.OverlapA.T0;
                var overlapEnd = intersection.OverlapA.T1;
                if (!double.IsFinite(overlapStart) || !double.IsFinite(overlapEnd) ||
                    !arc.Source.Domain.IncludesParameter(overlapStart) ||
                    !arc.Source.Domain.IncludesParameter(overlapEnd))
                {
                    return false;
                }

                var overlapLow = Math.Min(overlapStart, overlapEnd);
                var overlapHigh = Math.Max(overlapStart, overlapEnd);
                var sourceDomain = arc.Source.Domain;
                var clippedSourceLow = Math.Max(Math.Max(overlapLow, low), sourceDomain.Min);
                var clippedSourceHigh = Math.Min(Math.Min(overlapHigh, high), sourceDomain.Max);
                if (!(clippedSourceHigh > clippedSourceLow))
                {
                    continue;
                }

                if (!double.IsFinite(clippedSourceLow) || !double.IsFinite(clippedSourceHigh) ||
                    !sourceDomain.IncludesParameter(clippedSourceLow) ||
                    !sourceDomain.IncludesParameter(clippedSourceHigh) ||
                    !TryAddTrimmedArcFaceEvent(
                        events, arc, chart, clippedSourceLow, corner, low, high, uvTolerance) ||
                    !TryAddTrimmedArcFaceEvent(
                        events, arc, chart, clippedSourceHigh, corner, low, high, uvTolerance))
                {
                    return false;
                }

                var firstUv = arc.Source.PointAt(clippedSourceLow);
                var secondUv = arc.Source.PointAt(clippedSourceHigh);
                var a = chart.Parameters[corner];
                var b = chart.Parameters[next];
                var dx = b.X - a.X;
                var dy = b.Y - a.Y;
                var lengthSquared = (dx * dx) + (dy * dy);
                if (!IsFinitePoint(firstUv) || !IsFinitePoint(secondUv) ||
                    !double.IsFinite(a.X) || !double.IsFinite(a.Y) ||
                    !double.IsFinite(b.X) || !double.IsFinite(b.Y) ||
                    !double.IsFinite(lengthSquared) || !(lengthSquared > 0.0))
                {
                    return false;
                }

                var firstParameter = (((firstUv.X - a.X) * dx) + ((firstUv.Y - a.Y) * dy)) / lengthSquared;
                var secondParameter = (((secondUv.X - a.X) * dx) + ((secondUv.Y - a.Y) * dy)) / lengthSquared;
                var firstProjected = new Point2d(a.X + (firstParameter * dx), a.Y + (firstParameter * dy));
                var secondProjected = new Point2d(a.X + (secondParameter * dx), a.Y + (secondParameter * dy));
                var firstResidual = new Point2d(firstUv.X, firstUv.Y).DistanceTo(firstProjected);
                var secondResidual = new Point2d(secondUv.X, secondUv.Y).DistanceTo(secondProjected);
                if (!double.IsFinite(firstParameter) || !double.IsFinite(secondParameter) ||
                    firstParameter < 0.0 || firstParameter > 1.0 ||
                    secondParameter < 0.0 || secondParameter > 1.0 ||
                    !double.IsFinite(firstProjected.X) || !double.IsFinite(firstProjected.Y) ||
                    !double.IsFinite(secondProjected.X) || !double.IsFinite(secondProjected.Y) ||
                    !double.IsFinite(firstResidual) || firstResidual > uvTolerance ||
                    !double.IsFinite(secondResidual) || secondResidual > uvTolerance)
                {
                    return false;
                }

                overlaps.Add(corner, firstParameter, secondParameter);
            }
        }

        // W5 may make an original source-curve endpoint the exact end of the effective arc while a native
        // point intersection reports a parameter just outside that interval. Preserve the W5 endpoint's
        // own original t when it lies on a finite current chart edge; never publish or clamp the excluded
        // IntersectionEvent.ParameterA as that endpoint.
        for (var endpointIndex = 0; endpointIndex < 2; endpointIndex++)
        {
            var sourceT = endpointIndex == 0 ? arc.Start : arc.End;
            if (!double.IsFinite(sourceT) || !arc.Source.Domain.IncludesParameter(sourceT))
            {
                return false;
            }

            Point3d endpointUv;
            try
            {
                endpointUv = arc.Source.PointAt(sourceT);
            }
            catch (Exception)
            {
                return false;
            }

            if (!IsFinitePoint(endpointUv))
            {
                return false;
            }

            for (var corner = 0; corner < corners; corner++)
            {
                if (IsUvPointOnChartEdge(chart, corner, endpointUv, uvTolerance) &&
                    !TryAddTrimmedArcFaceEvent(events, arc, chart, sourceT, corner, low, high, uvTolerance))
                {
                    return false;
                }
            }
        }

        events.Sort((left, right) => left.Parameter.CompareTo(right.Parameter));
        return true;
    }

    private static bool TryAddTrimmedArcFaceEvent(
        List<TrimmedArcFaceEvent> events,
        TrimmedSourceArc arc,
        FaceUvChart chart,
        double parameter,
        int corner,
        double low,
        double high,
        double uvTolerance)
    {
        if (!double.IsFinite(parameter) || !arc.Source.Domain.IncludesParameter(parameter) ||
            !double.IsFinite(low) || !double.IsFinite(high) || low > high ||
            corner < 0 || corner >= chart.Parameters.Length || !(uvTolerance >= 0.0) ||
            !double.IsFinite(uvTolerance))
        {
            return false;
        }

        // This intersection belongs to the original loop but not to this effective W5 arc. It is a proven
        // irrelevant event, so retain neither a clamped parameter nor a face-boundary hit.
        if (parameter < low || parameter > high)
        {
            return true;
        }

        Point3d uvPoint;
        try
        {
            uvPoint = arc.Source.PointAt(parameter);
        }
        catch (Exception)
        {
            return false;
        }

        if (!IsFinitePoint(uvPoint) ||
            !IsUvPointOnChartEdge(chart, corner, uvPoint, uvTolerance))
        {
            return false;
        }

        for (var index = 0; index < events.Count; index++)
        {
            if (events[index].UvPoint.DistanceTo(uvPoint) <= uvTolerance)
            {
                if (!IsSameTrimmedOriginalEvent(arc, events[index].Parameter, parameter, uvTolerance))
                {
                    // Equal UV is not proof of equal original source visit, even when it is reported by a
                    // different finite edge of this current face.
                    return false;
                }

                if (events[index].Corner == corner ||
                    IsSameTrimmedNativeVertexRepresentation(
                        chart, events[index].Corner, corner, uvPoint, uvTolerance))
                {
                    return true;
                }

                // The source event is the same, but its current native edge binding differs and no common
                // topology vertex proves the observations equivalent. Retain both edge events separately;
                // TryEmitTrimmedArcHit or the collector will fail closed if their native loci disagree.
            }
        }

        events.Add(new TrimmedArcFaceEvent(parameter, corner, uvPoint));
        return true;
    }

    private static bool IsSameTrimmedNativeVertexRepresentation(
        FaceUvChart chart, int firstCorner, int secondCorner, Point3d sourceUv, double uvTolerance)
    {
        var count = chart.Parameters.Length;
        if (firstCorner < 0 || firstCorner >= count || secondCorner < 0 || secondCorner >= count || count < 2)
        {
            return false;
        }

        var firstStart = chart.TopologyVertices[firstCorner];
        var firstEnd = chart.TopologyVertices[(firstCorner + 1) % count];
        var secondStart = chart.TopologyVertices[secondCorner];
        var secondEnd = chart.TopologyVertices[(secondCorner + 1) % count];
        var sharedVertex = -1;
        if (firstStart == secondStart || firstStart == secondEnd)
        {
            sharedVertex = firstStart;
        }

        if (firstEnd == secondStart || firstEnd == secondEnd)
        {
            if (sharedVertex >= 0 && sharedVertex != firstEnd)
            {
                return false;
            }

            sharedVertex = firstEnd;
        }

        if (sharedVertex < 0)
        {
            return false;
        }

        for (var corner = 0; corner < count; corner++)
        {
            if (chart.TopologyVertices[corner] != sharedVertex)
            {
                continue;
            }

            var point = chart.Parameters[corner];
            var distance = new Point2d(sourceUv.X, sourceUv.Y).DistanceTo(point);
            if (double.IsFinite(distance) && distance <= uvTolerance)
            {
                return true;
            }
        }

        return false;
    }

    private static bool IsSameTrimmedOriginalEvent(
        TrimmedSourceArc arc, double firstT, double secondT, double uvTolerance)
    {
        if (firstT == secondT)
        {
            return true;
        }

        var domain = arc.Source.Domain;
        var isClosedSeam = arc.Source.IsClosed &&
            ((firstT == domain.T0 && secondT == domain.T1) ||
             (firstT == domain.T1 && secondT == domain.T0));
        if (!isClosedSeam)
        {
            return false;
        }

        var first = arc.Source.PointAt(firstT);
        var second = arc.Source.PointAt(secondT);
        return IsFinitePoint(first) && IsFinitePoint(second) && first.DistanceTo(second) <= uvTolerance;
    }

    private static bool IsSameNativeTrimmedCurveEvent(
        Curve firstCurve, double firstT, Curve secondCurve, double secondT, double uvTolerance)
    {
        if (!ReferenceEquals(firstCurve, secondCurve))
        {
            return false;
        }

        if (firstT == secondT)
        {
            return true;
        }

        var domain = firstCurve.Domain;
        if (!firstCurve.IsClosed ||
            !((firstT == domain.T0 && secondT == domain.T1) ||
              (firstT == domain.T1 && secondT == domain.T0)))
        {
            return false;
        }

        var first = firstCurve.PointAt(firstT);
        var second = firstCurve.PointAt(secondT);
        return IsFinitePoint(first) && IsFinitePoint(second) && first.DistanceTo(second) <= uvTolerance;
    }

    private static bool IsUvPointOnChartEdge(
        FaceUvChart chart, int corner, Point3d point, double uvTolerance)
    {
        if (corner < 0 || corner >= chart.Parameters.Length || chart.Parameters.Length < 2 ||
            !IsFinitePoint(point))
        {
            return false;
        }

        var first = chart.Parameters[corner];
        var second = chart.Parameters[(corner + 1) % chart.Parameters.Length];
        var dx = second.X - first.X;
        var dy = second.Y - first.Y;
        var lengthSquared = (dx * dx) + (dy * dy);
        if (!(lengthSquared > 0.0) || !double.IsFinite(lengthSquared))
        {
            return false;
        }

        var raw = (((point.X - first.X) * dx) + ((point.Y - first.Y) * dy)) / lengthSquared;
        if (!double.IsFinite(raw) || raw < 0.0 || raw > 1.0)
        {
            return false;
        }

        var projected = new Point3d(
            first.X + (Math.Min(1.0, Math.Max(0.0, raw)) * dx),
            first.Y + (Math.Min(1.0, Math.Max(0.0, raw)) * dy),
            0.0);
        return IsFinitePoint(projected) && point.DistanceTo(projected) <= uvTolerance;
    }

    private static bool IsFinitePoint(Point3d point) =>
        point.IsValid && double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z);

    private static bool TryClipTrimmedSourceArc(
        Mesh mesh,
        int contourId,
        int faceIndex,
        double sortBase,
        TrimmedSourceArc arc,
        List<TrimmedArcFaceEvent> events,
        TrimmedOverlapMap overlaps,
        FaceUvChart chart,
        Curve facePolygon,
        double uvTolerance,
        double absoluteTolerance,
        TrimmedAreaHitCollector collector,
        out bool crossed)
    {
        crossed = false;
        var low = Math.Min(arc.Start, arc.End);
        var high = Math.Max(arc.Start, arc.End);

        // Keep every distinct original source parameter as its own boundary. UV-near points can be separate
        // visits of one native loop, and short source domains make fixed parameter buckets invalid.
        var lowUv = arc.Start <= arc.End ? arc.StartUv : arc.EndUv;
        var highUv = arc.Start <= arc.End ? arc.EndUv : arc.StartUv;
        var ordered = new List<(double Parameter, Point3d Uv, int Event)>(events.Count + 2)
        {
            (low, lowUv, -1),
        };
        for (var index = 0; index < events.Count; index++)
        {
            ordered.Add((events[index].Parameter, events[index].UvPoint, index));
        }

        ordered.Add((high, highUv, -2));
        ordered.Sort((left, right) => left.Parameter.CompareTo(right.Parameter));
        var distinct = new List<double>(ordered.Count);
        var distinctUv = new List<Point3d>(ordered.Count);
        var eventGroup = new int[events.Count];
        for (var index = 0; index < ordered.Count; index++)
        {
            var entry = ordered[index];
            if (distinct.Count == 0 || distinct[distinct.Count - 1] != entry.Parameter)
            {
                distinct.Add(entry.Parameter);
                distinctUv.Add(entry.Uv);
            }
            else
            {
                if (distinctUv[distinctUv.Count - 1].DistanceTo(entry.Uv) > uvTolerance)
                {
                    return false;
                }
            }

            if (entry.Event >= 0)
            {
                eventGroup[entry.Event] = distinct.Count - 1;
            }
        }

        var inside = new bool[Math.Max(0, distinct.Count - 1)];
        for (var index = 0; index < inside.Length; index++)
        {
            var middle = (distinct[index] + distinct[index + 1]) * 0.5;
            var uv = arc.Source.PointAt(middle);
            if (!TryCheckTrimmedAligned(chart, overlaps, uv, uvTolerance, out var aligned))
            {
                return false;
            }

            if (aligned)
            {
                continue;
            }

            var relation = facePolygon.Contains(uv, Plane.WorldXY, uvTolerance);
            if (relation == PointContainment.Unset)
            {
                return false;
            }

            inside[index] = relation == PointContainment.Inside;
        }

        for (var index = 0; index < inside.Length; index++)
        {
            if (!inside[index])
            {
                continue;
            }

            crossed = true;
            var first = distinct[index];
            var second = distinct[index + 1];
            double entryParameter;
            double exitParameter;
            Point3d entryUv;
            Point3d exitUv;
            if (arc.Start <= arc.End)
            {
                entryParameter = first;
                exitParameter = second;
                entryUv = arc.Source.PointAt(first);
                exitUv = arc.Source.PointAt(second);
            }
            else
            {
                entryParameter = second;
                exitParameter = first;
                entryUv = arc.Source.PointAt(second);
                exitUv = arc.Source.PointAt(first);
            }

            if (!TryMapUvToFace3d(chart, ToUv2d(entryUv), out var entryPoint) ||
                !TryMapUvToFace3d(chart, ToUv2d(exitUv), out var exitPoint))
            {
                return false;
            }

            var sort = sortBase + Math.Abs(entryParameter - arc.Start);
            collector.AddFaceInterior(
                contourId,
                RegionBoundaryHit.FaceInterior(
                    faceIndex, arc.ConstraintIndex, arc.LoopIndex,
                    entryPoint, entryParameter, exitPoint, exitParameter),
                sort);
        }

        for (var eventIndex = 0; eventIndex < events.Count; eventIndex++)
        {
            var position = eventGroup[eventIndex];
            var leftInside = position > 0 && inside[position - 1];
            var rightInside = position < inside.Length && inside[position];
            if (!leftInside && !rightInside)
            {
                continue;
            }

            var sort = sortBase + Math.Abs(events[eventIndex].Parameter - arc.Start);
            if (!TryEmitTrimmedArcHit(
                    contourId, arc, sort, mesh, chart, uvTolerance, absoluteTolerance, events[eventIndex], collector))
            {
                return false;
            }
        }

        // A closed source arc wraps its start point back onto its end point, so a membership change across
        // that seam is a real cut even though neither end has a neighbouring sub-interval on the other side.
        if (arc.Closed && inside.Length > 0 && inside[0] != inside[inside.Length - 1])
        {
            for (var eventIndex = 0; eventIndex < events.Count; eventIndex++)
            {
                if (eventGroup[eventIndex] == 0 || eventGroup[eventIndex] == distinct.Count - 1)
                {
                    var sort = sortBase + Math.Abs(events[eventIndex].Parameter - arc.Start);
                    if (!TryEmitTrimmedArcHit(
                            contourId, arc, sort, mesh, chart, uvTolerance, absoluteTolerance,
                            events[eventIndex], collector))
                    {
                        return false;
                    }

                    break;
                }
            }
        }

        return true;
    }

    private static bool TryEmitTrimmedArcHit(
        int contourId,
        TrimmedSourceArc arc,
        double sort,
        Mesh mesh,
        FaceUvChart chart,
        double uvTolerance,
        double absoluteTolerance,
        TrimmedArcFaceEvent native,
        TrimmedAreaHitCollector collector)
    {
        var uv = ToUv2d(native.UvPoint);
        if (!double.IsFinite(uvTolerance) || uvTolerance < 0.0 ||
            !double.IsFinite(absoluteTolerance) || absoluteTolerance <= 0.0)
        {
            return false;
        }

        if (native.Corner < 0 || native.Corner >= chart.Parameters.Length || chart.Parameters.Length < 2)
        {
            return false;
        }

        var first = native.Corner;
        var second = (native.Corner + 1) % chart.Parameters.Length;
        var a = chart.Parameters[first];
        var b = chart.Parameters[second];
        var dx = b.X - a.X;
        var dy = b.Y - a.Y;
        var lengthSquared = (dx * dx) + (dy * dy);
        if (!double.IsFinite(a.X) || !double.IsFinite(a.Y) ||
            !double.IsFinite(b.X) || !double.IsFinite(b.Y) ||
            !double.IsFinite(lengthSquared) || !(lengthSquared > 0.0) ||
            !IsUvPointOnChartEdge(chart, native.Corner, native.UvPoint, uvTolerance))
        {
            return false;
        }

        var edgeParameter = (((uv.X - a.X) * dx) + ((uv.Y - a.Y) * dy)) / lengthSquared;
        if (!double.IsFinite(edgeParameter) || edgeParameter < 0.0 || edgeParameter > 1.0)
        {
            return false;
        }

        var projectedUv = new Point2d(a.X + (edgeParameter * dx), a.Y + (edgeParameter * dy));
        var uvDeviation = uv.DistanceTo(projectedUv);
        if (!double.IsFinite(projectedUv.X) || !double.IsFinite(projectedUv.Y) ||
            !double.IsFinite(uvDeviation) || uvDeviation > uvTolerance)
        {
            return false;
        }

        var edgeParameterEnvelope = UnitParameterEnvelope();
        if (Math.Abs(edgeParameter) <= edgeParameterEnvelope ||
            Math.Abs(edgeParameter - 1.0) <= edgeParameterEnvelope)
        {
            var cornerVertex = Math.Abs(edgeParameter) <= edgeParameterEnvelope ? first : second;
            var matchingCorners = 0;
            for (var index = 0; index < chart.Parameters.Length; index++)
            {
                var distance = uv.DistanceTo(chart.Parameters[index]);
                if (!double.IsFinite(distance))
                {
                    return false;
                }

                if (distance <= uvTolerance)
                {
                    matchingCorners++;
                    if (index != cornerVertex)
                    {
                        return false;
                    }
                }
            }

            if (matchingCorners != 1 || !IsFinitePoint(chart.Points[cornerVertex]) ||
                !TryMapUvToFace3d(chart, uv, out var vertexWorldPoint) || !IsFinitePoint(vertexWorldPoint))
            {
                return false;
            }

            var vertexWorldDeviation = vertexWorldPoint.DistanceTo(chart.Points[cornerVertex]);
            if (!double.IsFinite(vertexWorldDeviation) || vertexWorldDeviation > absoluteTolerance)
            {
                return false;
            }

            var topologyVertex = chart.TopologyVertices[cornerVertex];
            return collector.TryAddVertex(
                contourId,
                arc.ConstraintIndex,
                arc.LoopIndex,
                topologyVertex,
                arc.Source,
                native.Parameter,
                native.UvPoint,
                RegionBoundaryHit.ExistingVertex(
                    topologyVertex, chart.Points[cornerVertex], arc.ConstraintIndex, arc.LoopIndex, native.Parameter),
                sort,
                uvTolerance);
        }

        if (!(edgeParameter > 0.0 && edgeParameter < 1.0) ||
            !TryMapUvToFace3d(chart, uv, out var sourceWorldPoint) || !IsFinitePoint(sourceWorldPoint))
        {
            return false;
        }

        var edgeIndex = chart.EdgeIndices[native.Corner];
        if (edgeIndex < 0 || edgeIndex >= mesh.TopologyEdges.Count)
        {
            return false;
        }

        var pair = mesh.TopologyEdges.GetTopologyVertices(edgeIndex);
        double nativeParameter;
        if (chart.TopologyVertices[first] == pair.I && chart.TopologyVertices[second] == pair.J)
        {
            nativeParameter = edgeParameter;
        }
        else if (chart.TopologyVertices[first] == pair.J && chart.TopologyVertices[second] == pair.I)
        {
            nativeParameter = 1.0 - edgeParameter;
        }
        else
        {
            return false;
        }

        if (!double.IsFinite(nativeParameter) || !(nativeParameter > 0.0 && nativeParameter < 1.0))
        {
            return false;
        }

        var nativeEdge = mesh.TopologyEdges.EdgeLine(edgeIndex);
        if (!nativeEdge.IsValid)
        {
            return false;
        }

        var nativeEdgePoint = nativeEdge.PointAt(nativeParameter);
        var worldDistance = sourceWorldPoint.DistanceTo(nativeEdgePoint);
        if (!IsFinitePoint(nativeEdgePoint) || !double.IsFinite(worldDistance) ||
            worldDistance > absoluteTolerance)
        {
            return false;
        }

        return collector.TryAddEdge(
            contourId,
            arc.ConstraintIndex,
            arc.LoopIndex,
            edgeIndex,
            native.UvPoint,
            arc.Source,
            native.Parameter,
            RegionBoundaryHit.TopologyEdgeInterior(
                edgeIndex, nativeParameter, nativeEdgePoint, arc.ConstraintIndex, arc.LoopIndex, native.Parameter),
            sort,
            uvTolerance);
    }

    private static bool TryCheckTrimmedAligned(
        FaceUvChart chart, TrimmedOverlapMap overlaps, Point3d uv, double uvTolerance, out bool aligned)
    {
        aligned = false;
        if (overlaps.IsEmpty)
        {
            return true;
        }

        if (!IsFinitePoint(uv) || !double.IsFinite(uvTolerance) || uvTolerance < 0.0)
        {
            return false;
        }

        for (var corner = 0; corner < chart.Parameters.Length; corner++)
        {
            var next = (corner + 1) % chart.Parameters.Length;
            var a = chart.Parameters[corner];
            var b = chart.Parameters[next];
            var dx = b.X - a.X;
            var dy = b.Y - a.Y;
            var lengthSquared = (dx * dx) + (dy * dy);
            if (!double.IsFinite(a.X) || !double.IsFinite(a.Y) ||
                !double.IsFinite(b.X) || !double.IsFinite(b.Y) ||
                !double.IsFinite(lengthSquared) || !(lengthSquared > 0.0))
            {
                return false;
            }

            var parameter = (((uv.X - a.X) * dx) + ((uv.Y - a.Y) * dy)) / lengthSquared;
            if (!double.IsFinite(parameter) || parameter < 0.0 || parameter > 1.0)
            {
                continue;
            }

            var projected = new Point2d(a.X + (parameter * dx), a.Y + (parameter * dy));
            var residual = new Point2d(uv.X, uv.Y).DistanceTo(projected);
            if (!double.IsFinite(projected.X) || !double.IsFinite(projected.Y) || !double.IsFinite(residual))
            {
                return false;
            }

            var contained = false;
            if (residual <= uvTolerance &&
                !overlaps.TryContains(corner, parameter, Math.Sqrt(lengthSquared), uvTolerance, out contained))
            {
                return false;
            }

            if (residual <= uvTolerance && contained)
            {
                aligned = true;
                return true;
            }
        }

        return true;
    }

    private sealed class TrimmedSourceArc
    {
        internal TrimmedSourceArc(
            int constraintIndex, int loopIndex, Curve source, double start, double end, double probe)
        {
            ConstraintIndex = constraintIndex;
            LoopIndex = loopIndex;
            Source = source;
            Start = start;
            End = end;
            StartUv = source.PointAt(start);
            EndUv = source.PointAt(end);
            var interior = source.PointAt(probe);
            StartTangent = Direction(StartUv, interior);
            EndTangent = Direction(interior, EndUv);
        }

        internal int ConstraintIndex { get; }

        internal int LoopIndex { get; }

        internal Curve Source { get; }

        internal double Start { get; }

        internal double End { get; }

        internal Point3d StartUv { get; }

        internal Point3d EndUv { get; }

        internal Vector3d StartTangent { get; }

        internal Vector3d EndTangent { get; }

        internal bool Closed => StartUv.DistanceTo(EndUv) <=
            DimensionlessEnvelope(Math.Max(StartUv.DistanceTo(Point3d.Origin), EndUv.DistanceTo(Point3d.Origin)));

        private static Vector3d Direction(Point3d from, Point3d to)
        {
            var vector = to - from;
            if (vector.Length > RhinoMath.ZeroTolerance)
            {
                vector.Unitize();
            }

            return vector;
        }
    }

    private sealed class TrimmedSourceContour
    {
        internal TrimmedSourceContour(List<TrimmedSourceArc> arcs, bool closed)
        {
            Arcs = arcs;
            Closed = closed;
        }

        internal int Id { get; set; }

        internal List<TrimmedSourceArc> Arcs { get; }

        internal bool Closed { get; }
    }

    private readonly struct TrimmedArcFaceEvent
    {
        internal TrimmedArcFaceEvent(double parameter, int corner, Point3d uvPoint)
        {
            Parameter = parameter;
            Corner = corner;
            UvPoint = uvPoint;
        }

        internal double Parameter { get; }

        internal int Corner { get; }

        internal Point3d UvPoint { get; }
    }

    private static bool TryBuildFaceUvChart(
        Mesh mesh,
        int faceIndex,
        Point2d[] parameterByVertex,
        NativeCurveScope scope,
        out Curve facePolygon,
        out FaceUvChart chart)
    {
        facePolygon = null!;
        chart = default;

        if (faceIndex < 0 || faceIndex >= mesh.Faces.Count)
        {
            return false;
        }

        var meshFace = mesh.Faces.GetFace(faceIndex);
        var meshVertices = meshFace.IsQuad
            ? new[] { meshFace.A, meshFace.B, meshFace.C, meshFace.D }
            : new[] { meshFace.A, meshFace.B, meshFace.C };
        var parameters = new Point2d[meshVertices.Length];
        var points = new Point3d[meshVertices.Length];
        var topologyVertices = new int[meshVertices.Length];
        for (var index = 0; index < meshVertices.Length; index++)
        {
            var vertex = meshVertices[index];
            if (vertex < 0 || vertex >= mesh.Vertices.Count || vertex >= parameterByVertex.Length)
            {
                return false;
            }

            var parameter = parameterByVertex[vertex];
            if (!double.IsFinite(parameter.X) || !double.IsFinite(parameter.Y))
            {
                return false;
            }

            parameters[index] = parameter;
            points[index] = mesh.Vertices.Point3dAt(vertex);
            topologyVertices[index] = mesh.TopologyVertices.TopologyVertexIndex(vertex);
            if (topologyVertices[index] < 0)
            {
                return false;
            }
        }

        if (!IsNonDegenerateUvFace(parameters) ||
            !TryResolveFaceEdgeIndices(mesh, faceIndex, topologyVertices, out var edgeIndices))
        {
            return false;
        }

        var polygon = new Polyline();
        for (var index = 0; index <= parameters.Length; index++)
        {
            var parameter = parameters[index % parameters.Length];
            polygon.Add(new Point3d(parameter.X, parameter.Y, 0.0));
        }

        facePolygon = scope.Own(new PolylineCurve(polygon));
        chart = new FaceUvChart(parameters, points, topologyVertices, edgeIndices);
        return true;
    }

    private static bool IsNonDegenerateUvFace(Point2d[] parameters)
    {
        var twiceArea = 0.0;
        var scale = 0.0;
        for (var index = 0; index < parameters.Length; index++)
        {
            var current = parameters[index];
            var next = parameters[(index + 1) % parameters.Length];
            twiceArea += current.X * next.Y - next.X * current.Y;
            scale += Math.Abs(current.X * next.Y) + Math.Abs(next.X * current.Y);
        }

        return Math.Abs(twiceArea) > DimensionlessEnvelope(scale);
    }

    private static bool TryResolveFaceEdgeIndices(
        Mesh mesh,
        int faceIndex,
        int[] topologyVertices,
        out int[] edgeIndices)
    {
        edgeIndices = new int[topologyVertices.Length];
        var faceEdges = mesh.TopologyEdges.GetEdgesForFace(faceIndex);
        if (faceEdges is null || faceEdges.Length != topologyVertices.Length)
        {
            return false;
        }

        var used = new bool[faceEdges.Length];
        for (var corner = 0; corner < topologyVertices.Length; corner++)
        {
            var first = topologyVertices[corner];
            var second = topologyVertices[(corner + 1) % topologyVertices.Length];
            var match = -1;
            for (var index = 0; index < faceEdges.Length; index++)
            {
                if (used[index])
                {
                    continue;
                }

                var pair = mesh.TopologyEdges.GetTopologyVertices(faceEdges[index]);
                if ((pair.I == first && pair.J == second) || (pair.I == second && pair.J == first))
                {
                    if (match >= 0)
                    {
                        return false;
                    }

                    match = index;
                }
            }

            if (match < 0)
            {
                return false;
            }

            used[match] = true;
            edgeIndices[corner] = faceEdges[match];
        }

        return true;
    }

    private static bool TryMapUvToFace3d(FaceUvChart chart, Point2d uv, out Point3d point)
    {
        point = default;
        var count = chart.Parameters.Length;
        if (count == 4)
        {
            // Native short-diagonal triangulation: Rhino's MeshFaceList.ConvertQuadsToTriangles chooses the
            // shorter 3-D diagonal. Use the same deterministic split here so the W7 facet map matches a
            // copied working mesh; the UV subtriangles follow the chosen pair and no endpoint chord is used.
            var ac = chart.Points[0].DistanceTo(chart.Points[2]);
            var bd = chart.Points[1].DistanceTo(chart.Points[3]);
            if (ac <= bd)
            {
                return TryMapUvTriangle(chart, 0, 1, 2, uv, out point) ||
                       TryMapUvTriangle(chart, 0, 2, 3, uv, out point);
            }

            return TryMapUvTriangle(chart, 1, 2, 3, uv, out point) ||
                   TryMapUvTriangle(chart, 1, 3, 0, uv, out point);
        }

        for (var index = 1; index + 1 < count; index++)
        {
            if (TryMapUvTriangle(chart, 0, index, index + 1, uv, out point))
            {
                return true;
            }
        }

        return false;
    }

    private static bool TryMapUvTriangle(FaceUvChart chart, int a, int b, int c, Point2d uv, out Point3d point)
    {
        point = default;
        if (!TryBarycentric(
                chart.Parameters[a], chart.Parameters[b], chart.Parameters[c], uv,
                out var first, out var second, out var third))
        {
            return false;
        }

        var p0 = chart.Points[a];
        var p1 = chart.Points[b];
        var p2 = chart.Points[c];
        point = new Point3d(
            (p0.X * first) + (p1.X * second) + (p2.X * third),
            (p0.Y * first) + (p1.Y * second) + (p2.Y * third),
            (p0.Z * first) + (p1.Z * second) + (p2.Z * third));
        return true;
    }

    private static bool TryBarycentric(
        Point2d a,
        Point2d b,
        Point2d c,
        Point2d point,
        out double first,
        out double second,
        out double third)
    {
        first = 0.0;
        second = 0.0;
        third = 0.0;
        var determinant = (b.Y - c.Y) * (a.X - c.X) + (c.X - b.X) * (a.Y - c.Y);
        var determinantScale =
            Math.Abs((b.Y - c.Y) * (a.X - c.X)) + Math.Abs((c.X - b.X) * (a.Y - c.Y));
        if (!(Math.Abs(determinant) > 64.0 * Cp1UnitRoundoff * determinantScale))
        {
            return false;
        }

        first = ((b.Y - c.Y) * (point.X - c.X) + (c.X - b.X) * (point.Y - c.Y)) / determinant;
        second = ((c.Y - a.Y) * (point.X - c.X) + (a.X - c.X) * (point.Y - c.Y)) / determinant;
        third = 1.0 - first - second;
        // DL-6 (design §2.4.2 dimensionless lambda row): the legacy fixed 1e-9 is replaced by the chart
        // conditioning envelope of the three numerator terms (the determinant guard above is already the
        // same 64u*determinantScale form); the certified lambda owner applies the storage term.
        var envelope = DimensionlessEnvelope(Math.Abs(first) + Math.Abs(second) + Math.Abs(third));
        return double.IsFinite(envelope) &&
            first >= -envelope && second >= -envelope && third >= -envelope;
    }

    /// <summary>
    /// Builds one original one-face trimmed Selection active region in the accepted source-face UV space:
    /// exactly one BrepLoop <see cref="BrepLoopType.Outer"/> plus every <see cref="BrepLoopType.Inner"/>,
    /// each as the native original <c>To2dCurve()</c> (never a rebuilt or guessed polygon), with the #408
    /// numeric scalar. Every curve is owned by the returned value and disposed after the solve.
    /// </summary>
    private static bool TryBuildTrimmedPatchRegion(
        Brep patch,
        int constraintIndex,
        int sourceFaceIndex,
        Brep? sourceBrep,
        out TrimmedPatchRegion region)
    {
        region = default;

        if (patch.Faces.Count != 1)
        {
            return false;
        }

        var face = patch.Faces[0];
        if (!TryDeriveUvApiTolerance(face, sourceBrep, sourceFaceIndex, out var uvTolerance))
        {
            return false;
        }

        var owned = new List<Curve>();
        var loops = new List<Curve>();
        Curve? outer = null;
        var holes = new List<Curve>();
        try
        {
            for (var loopIndex = 0; loopIndex < face.Loops.Count; loopIndex++)
            {
                var loop = face.Loops[loopIndex];
                var curve = loop.To2dCurve();
                if (curve is null)
                {
                    DisposeCurves(owned);
                    return false;
                }

                // Own the native curve before validating it so a non-null but non-closed/non-planar
                // To2dCurve() is disposed on the fail-closed path (no separate disposal pipeline).
                owned.Add(curve);
                if (!curve.IsClosed || !curve.IsPlanar(RhinoMath.ZeroTolerance))
                {
                    DisposeCurves(owned);
                    return false;
                }

                loops.Add(curve);
                switch (loop.LoopType)
                {
                    case BrepLoopType.Outer:
                        if (outer is not null)
                        {
                            DisposeCurves(owned);
                            return false;
                        }

                        outer = curve;
                        break;
                    case BrepLoopType.Inner:
                        holes.Add(curve);
                        break;
                    default:
                        DisposeCurves(owned);
                        return false;
                }
            }
        }
        catch (Exception)
        {
            DisposeCurves(owned);
            return false;
        }

        if (outer is null)
        {
            DisposeCurves(owned);
            return false;
        }

        region = new TrimmedPatchRegion(
            constraintIndex, sourceFaceIndex, outer, holes.ToArray(), loops.ToArray(), uvTolerance);
        return true;
    }

    /// <summary>
    /// The #408 numeric contract: <c>max(every participating finite/set BrepTrim toleranceU/toleranceV,
    /// RhinoMath.ZeroTolerance)</c>. Literal 0.0 is valid; UnsetValue / negative / non-finite makes the
    /// candidate unavailable rather than escalating the scalar. The participating trims are the retained
    /// original Selection patch and, when the original source Brep is available, its accepted source face.
    /// </summary>
    private static bool TryDeriveUvApiTolerance(
        BrepFace patchFace,
        Brep? sourceBrep,
        int sourceFaceIndex,
        out double uvTolerance)
    {
        uvTolerance = RhinoMath.ZeroTolerance;
        if (!AccumulateTrimTolerance(patchFace, ref uvTolerance))
        {
            return false;
        }

        if (sourceBrep is not null && sourceFaceIndex >= 0 && sourceFaceIndex < sourceBrep.Faces.Count)
        {
            return AccumulateTrimTolerance(sourceBrep.Faces[sourceFaceIndex], ref uvTolerance);
        }

        return true;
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

    private static Point3d ToUvPoint(Point2d parameter) => new(parameter.X, parameter.Y, 0.0);

    private static Point2d ToUv2d(Point3d point) => new(point.X, point.Y);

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

    /// <summary>
    /// The normalized native overlap intervals of one aggregate outline loop per current edge. It replaces
    /// the old "any overlap means the whole edge is aligned" flag with the exact native OverlapA/OverlapB
    /// sub-intervals, so a partial coincidence keeps its real sub-edge cut endpoints and only a point inside
    /// a proven interval (or a corner at a proven interval end) is carried by the aligned barrier.
    /// </summary>
    private sealed class TrimmedOverlapMap
    {
        private readonly Dictionary<int, List<(double Start, double End)>> _intervals = new();

        internal bool IsEmpty => _intervals.Count == 0;

        internal void Add(int edge, double first, double second)
        {
            var start = Math.Min(first, second);
            var end = Math.Max(first, second);
            if (!_intervals.TryGetValue(edge, out var intervals))
            {
                intervals = new List<(double Start, double End)>();
                _intervals.Add(edge, intervals);
            }

            intervals.Add((start, end));
        }

        internal bool TryContains(
            int edge, double parameter, double edgeUvLength, double uvTolerance, out bool contains)
        {
            contains = false;
            if (!_intervals.TryGetValue(edge, out var intervals))
            {
                return true;
            }

            if (!double.IsFinite(parameter) || !double.IsFinite(edgeUvLength) ||
                !double.IsFinite(uvTolerance) || uvTolerance < 0.0 || edgeUvLength <= uvTolerance)
            {
                return false;
            }

            var parameterSlack = uvTolerance / edgeUvLength;
            if (!double.IsFinite(parameterSlack) || parameterSlack < 0.0)
            {
                return false;
            }

            for (var index = 0; index < intervals.Count; index++)
            {
                var interval = intervals[index];
                if (!double.IsFinite(interval.Start) || !double.IsFinite(interval.End))
                {
                    return false;
                }

                if (parameter >= interval.Start - parameterSlack &&
                    parameter <= interval.End + parameterSlack)
                {
                    contains = true;
                    return true;
                }
            }

            return true;
        }
    }

    private readonly struct FaceUvChart
    {
        internal FaceUvChart(Point2d[] parameters, Point3d[] points, int[] topologyVertices, int[] edgeIndices)
        {
            Parameters = parameters;
            Points = points;
            TopologyVertices = topologyVertices;
            EdgeIndices = edgeIndices;
        }

        internal Point2d[] Parameters { get; }

        internal Point3d[] Points { get; }

        internal int[] TopologyVertices { get; }

        internal int[] EdgeIndices { get; }
    }

    private readonly struct TrimmedPatchRegion : IDisposable
    {
        private readonly Curve[] _holes;
        private readonly Curve[] _loops;

        internal TrimmedPatchRegion(
            int constraintIndex,
            int sourceFaceIndex,
            Curve outer,
            Curve[] holes,
            Curve[] loops,
            double uvTolerance)
        {
            ConstraintIndex = constraintIndex;
            SourceFaceIndex = sourceFaceIndex;
            Outer = outer;
            _holes = holes;
            _loops = loops;
            UvTolerance = uvTolerance;
        }

        internal int ConstraintIndex { get; }

        internal int SourceFaceIndex { get; }

        internal Curve Outer { get; }

        internal double UvTolerance { get; }

        internal IReadOnlyList<Curve> Holes => _holes ?? Array.Empty<Curve>();

        internal int OriginalLoopCount => _loops?.Length ?? 0;

        internal Curve OriginalLoop(int index) => _loops[index];

        public void Dispose()
        {
            if (_loops is null)
            {
                return;
            }

            for (var index = 0; index < _loops.Length; index++)
            {
                _loops[index]?.Dispose();
            }
        }
    }

    private sealed class NativeCurveScope : IDisposable
    {
        private readonly List<Curve> _owned = new();

        internal Curve Own(Curve curve)
        {
            Track(curve);
            return curve;
        }

        internal void Own(IEnumerable<Curve>? curves)
        {
            if (curves is null)
            {
                return;
            }

            foreach (var curve in curves)
            {
                Track(curve);
            }
        }

        public void Dispose()
        {
            for (var index = _owned.Count - 1; index >= 0; index--)
            {
                _owned[index].Dispose();
            }

            _owned.Clear();
        }

        private void Track(Curve curve)
        {
            if (curve is null)
            {
                return;
            }

            for (var index = 0; index < _owned.Count; index++)
            {
                if (ReferenceEquals(_owned[index], curve))
                {
                    return;
                }
            }

            _owned.Add(curve);
        }
    }

    private sealed class TrimmedAreaHitCollector
    {
        private readonly SortedDictionary<int, List<(double Sort, long Sequence, RegionBoundaryHit Hit)>>
            _components = new();

        private readonly Dictionary<(int Step, int Loop, int Edge), List<(Curve Source, double SourceT, Point3d SourceUv)>>
            _edgeSeen = new();

        private readonly Dictionary<(int Step, int Loop, int Vertex), List<(Curve Source, double SourceT, Point3d SourceUv)>>
            _vertexSeen = new();

        private long _sequence;

        internal void AddFaceInterior(int contourId, RegionBoundaryHit hit, double sort) =>
            Add(contourId, sort, hit);

        internal bool TryAddEdge(
            int contourId,
            int step,
            int loop,
            int edgeIndex,
            Point3d sourceUv,
            Curve sourceCurve,
            double sourceT,
            RegionBoundaryHit hit,
            double sort,
            double uvTolerance)
        {
            if (!sourceUv.IsValid || !double.IsFinite(sourceT) ||
                !sourceCurve.Domain.IncludesParameter(sourceT) || !(uvTolerance >= 0.0) ||
                !double.IsFinite(uvTolerance))
            {
                return false;
            }

            if (!_edgeSeen.TryGetValue((step, loop, edgeIndex), out var seen))
            {
                seen = new List<(Curve Source, double SourceT, Point3d SourceUv)>();
                _edgeSeen.Add((step, loop, edgeIndex), seen);
            }

            for (var index = 0; index < seen.Count; index++)
            {
                var previous = seen[index];
                if (IsSameNativeTrimmedCurveEvent(previous.Source, previous.SourceT, sourceCurve, sourceT, uvTolerance))
                {
                    return previous.SourceUv.DistanceTo(sourceUv) <= uvTolerance;
                }
            }

            seen.Add((sourceCurve, sourceT, sourceUv));
            Add(contourId, sort, hit);
            return true;
        }

        internal bool TryAddVertex(
            int contourId,
            int step,
            int loop,
            int topologyVertex,
            Curve sourceCurve,
            double sourceT,
            Point3d sourceUv,
            RegionBoundaryHit hit,
            double sort,
            double uvTolerance)
        {
            if (!sourceUv.IsValid || !double.IsFinite(sourceT) ||
                !sourceCurve.Domain.IncludesParameter(sourceT) || !(uvTolerance >= 0.0) ||
                !double.IsFinite(uvTolerance))
            {
                return false;
            }

            if (!_vertexSeen.TryGetValue((step, loop, topologyVertex), out var seen))
            {
                seen = new List<(Curve Source, double SourceT, Point3d SourceUv)>();
                _vertexSeen.Add((step, loop, topologyVertex), seen);
            }

            for (var index = 0; index < seen.Count; index++)
            {
                var previous = seen[index];
                if (IsSameNativeTrimmedCurveEvent(previous.Source, previous.SourceT, sourceCurve, sourceT, uvTolerance))
                {
                    return previous.SourceUv.DistanceTo(sourceUv) <= uvTolerance;
                }
            }

            seen.Add((sourceCurve, sourceT, sourceUv));
            Add(contourId, sort, hit);
            return true;
        }

        internal RegionBoundaryComponent[] Build()
        {
            var components = new RegionBoundaryComponent[_components.Count];
            var index = 0;
            foreach (var pair in _components)
            {
                var hits = pair.Value;
                hits.Sort((left, right) => left.Sort != right.Sort
                    ? left.Sort.CompareTo(right.Sort)
                    : left.Sequence.CompareTo(right.Sequence));
                var ordered = new RegionBoundaryHit[hits.Count];
                for (var hitIndex = 0; hitIndex < hits.Count; hitIndex++)
                {
                    ordered[hitIndex] = hits[hitIndex].Hit;
                }

                components[index++] = new RegionBoundaryComponent(ordered);
            }

            return components;
        }

        private void Add(int contourId, double sort, RegionBoundaryHit hit)
        {
            if (!_components.TryGetValue(contourId, out var hits))
            {
                hits = new List<(double Sort, long Sequence, RegionBoundaryHit Hit)>();
                _components.Add(contourId, hits);
            }

            hits.Add((sort, _sequence++, hit));
        }
    }

    /// <summary>
    /// Reads the Area arm of one W6 definition and requires its exact source binding to be a
    /// <see cref="Mesh"/>. A Boundary definition, an Area definition whose
    /// <see cref="RegionAreaDefinition.TargetSource"/> is not a Mesh, and a missing payload all fail closed.
    /// </summary>
    private static bool TryReadAreaMesh(
        RegionDefinition definition,
        out RegionAreaDefinition area,
        out Mesh sourceMesh)
    {
        if (definition.Mode == RegionDefinitionMode.Area &&
            definition.Area is { TargetSource: Mesh mesh } payload)
        {
            area = payload;
            sourceMesh = mesh;
            return true;
        }

        area = default;
        sourceMesh = null!;
        return false;
    }

    /// <summary>
    /// Reads the Area arm of one W6 definition and requires its exact source binding to be a
    /// <see cref="Brep"/>. A Boundary definition, an Area definition whose
    /// <see cref="RegionAreaDefinition.TargetSource"/> is not a Brep, and a missing payload all fail closed.
    /// </summary>
    private static bool TryReadAreaBrep(
        RegionDefinition definition,
        out RegionAreaDefinition area,
        out Brep sourceBrep)
    {
        if (definition.Mode == RegionDefinitionMode.Area &&
            definition.Area is { TargetSource: Brep brep } payload)
        {
            area = payload;
            sourceBrep = brep;
            return true;
        }

        area = default;
        sourceBrep = null!;
        return false;
    }

    /// <summary>
    /// Validates the #430 sidecar against the current initial working Mesh and the owning Brep and returns
    /// the per-current-face source BrepFace owner, the per-actual-vertex source BrepFace owner and the
    /// per-actual-vertex native (u,v) chart. The two read-only arrays must match the Mesh face/vertex
    /// lengths exactly, every source face owner must be a real <see cref="Brep.Faces"/> index, and every
    /// vertex's native (u,v) must reproduce that exact vertex on the original BrepFace that owns the
    /// incident current mesh face. The (u,v) is the per-actual-vertex chart of that source face; a vertex
    /// shared by faces of different source faces (or a non-finite or non-reproducing parameter) fails the
    /// whole result closed rather than collapsing the charts. No nearest/Project/Pull/tolerance-inflation or
    /// chart reconstruction is used.
    /// </summary>
    private static bool TryBuildSourceEvaluationChart(
        Brep source,
        Mesh current,
        BrepSourceEvaluationMap map,
        double tolerance,
        out int[] sourceFaceByFace,
        out int[] sourceFaceByVertex,
        out Point2d[] parameterByVertex)
    {
        sourceFaceByFace = Array.Empty<int>();
        sourceFaceByVertex = Array.Empty<int>();
        parameterByVertex = Array.Empty<Point2d>();

        if (map.SourceFaceIndexByMeshFace.Count != current.Faces.Count ||
            map.SurfaceParameterByMeshVertex.Count != current.Vertices.Count ||
            !double.IsFinite(tolerance) ||
            tolerance <= 0.0)
        {
            return false;
        }

        var faceOwner = new int[current.Faces.Count];
        var vertexOwner = new int[current.Vertices.Count];
        Array.Fill(vertexOwner, -1);

        for (var face = 0; face < current.Faces.Count; face++)
        {
            var sourceFaceIndex = map.SourceFaceIndexByMeshFace[face];
            if (sourceFaceIndex < 0 || sourceFaceIndex >= source.Faces.Count)
            {
                return false;
            }

            faceOwner[face] = sourceFaceIndex;
            var meshFace = current.Faces.GetFace(face);
            if (!TryAssignVertexOwner(vertexOwner, meshFace.A, sourceFaceIndex) ||
                !TryAssignVertexOwner(vertexOwner, meshFace.B, sourceFaceIndex) ||
                !TryAssignVertexOwner(vertexOwner, meshFace.C, sourceFaceIndex) ||
                (meshFace.IsQuad && !TryAssignVertexOwner(vertexOwner, meshFace.D, sourceFaceIndex)))
            {
                return false;
            }
        }

        var parameters = new Point2d[current.Vertices.Count];
        for (var vertex = 0; vertex < current.Vertices.Count; vertex++)
        {
            var sourceFaceIndex = vertexOwner[vertex];
            if (sourceFaceIndex < 0)
            {
                return false;
            }

            var parameter = map.SurfaceParameterByMeshVertex[vertex];
            if (!double.IsFinite(parameter.X) || !double.IsFinite(parameter.Y))
            {
                return false;
            }

            var surface = source.Faces[sourceFaceIndex].UnderlyingSurface();
            if (surface is null ||
                surface.PointAt(parameter.X, parameter.Y).DistanceTo(current.Vertices.Point3dAt(vertex)) > tolerance)
            {
                return false;
            }

            parameters[vertex] = parameter;
        }

        sourceFaceByFace = faceOwner;
        sourceFaceByVertex = vertexOwner;
        parameterByVertex = parameters;
        return true;
    }

    private static bool TryAssignVertexOwner(int[] vertexOwner, int vertexIndex, int sourceFaceIndex)
    {
        if (vertexIndex < 0 || vertexIndex >= vertexOwner.Length)
        {
            return false;
        }

        if (vertexOwner[vertexIndex] < 0)
        {
            vertexOwner[vertexIndex] = sourceFaceIndex;
            return true;
        }

        return vertexOwner[vertexIndex] == sourceFaceIndex;
    }

    /// <summary>A current working Mesh is resolvable only when it is non-null, non-empty and valid.</summary>
    private static bool IsResolvableMesh(Mesh? mesh) =>
        mesh is not null && mesh.Vertices.Count > 0 && mesh.Faces.Count > 0 && mesh.IsValid;

    /// <summary>
    /// The exact #425/#429 topology isomorph between the W6 target source and the prepared working Mesh: all
    /// counts, same-index vertex positions, same-index ordered face cycles, per-topology-vertex mesh-vertex
    /// sets, and per-topology-edge endpoint pair, connected-face set and <c>IsEdgeUnwelded</c> must agree.
    /// The ordered face cycle makes a same-coordinate winding change a disagreement, so a coordinates-only
    /// or nearest matcher can never pass. No tolerance remap, graph search, backtracking or canonical
    /// matcher is involved.
    /// </summary>
    private static bool IsExactTopologyIsomorph(Mesh source, Mesh current)
    {
        if (source.Vertices.Count != current.Vertices.Count ||
            source.Faces.Count != current.Faces.Count ||
            source.TopologyVertices.Count != current.TopologyVertices.Count ||
            source.TopologyEdges.Count != current.TopologyEdges.Count)
        {
            return false;
        }

        for (var vertex = 0; vertex < source.Vertices.Count; vertex++)
        {
            if (source.Vertices.Point3dAt(vertex) != current.Vertices.Point3dAt(vertex))
            {
                return false;
            }
        }

        for (var face = 0; face < source.Faces.Count; face++)
        {
            if (!SameFace(source.Faces.GetFace(face), current.Faces.GetFace(face)) ||
                !SameIntSequence(
                    source.TopologyVertices.IndicesFromFace(face),
                    current.TopologyVertices.IndicesFromFace(face)))
            {
                return false;
            }
        }

        for (var edge = 0; edge < source.TopologyEdges.Count; edge++)
        {
            var sourcePair = source.TopologyEdges.GetTopologyVertices(edge);
            var currentPair = current.TopologyEdges.GetTopologyVertices(edge);
            if (sourcePair.I != currentPair.I ||
                sourcePair.J != currentPair.J ||
                !SameIntSet(
                    source.TopologyEdges.GetConnectedFaces(edge),
                    current.TopologyEdges.GetConnectedFaces(edge)) ||
                source.TopologyEdges.IsEdgeUnwelded(edge) != current.TopologyEdges.IsEdgeUnwelded(edge))
            {
                return false;
            }
        }

        for (var topologyVertex = 0; topologyVertex < source.TopologyVertices.Count; topologyVertex++)
        {
            if (!SameIntSet(
                    source.TopologyVertices.MeshVertexIndices(topologyVertex),
                    current.TopologyVertices.MeshVertexIndices(topologyVertex)))
            {
                return false;
            }
        }

        return true;
    }

    private static bool SameFace(MeshFace left, MeshFace right) =>
        left.A == right.A &&
        left.B == right.B &&
        left.C == right.C &&
        left.IsQuad == right.IsQuad &&
        (!left.IsQuad || left.D == right.D);

    private static bool SameIntSequence(int[] left, int[] right)
    {
        if (left.Length != right.Length)
        {
            return false;
        }

        for (var index = 0; index < left.Length; index++)
        {
            if (left[index] != right[index])
            {
                return false;
            }
        }

        return true;
    }

    private static bool SameIntSet(int[] left, int[] right)
    {
        if (left.Length != right.Length)
        {
            return false;
        }

        var sortedLeft = (int[])left.Clone();
        var sortedRight = (int[])right.Clone();
        Array.Sort(sortedLeft);
        Array.Sort(sortedRight);
        return SameIntSequence(sortedLeft, sortedRight);
    }
}
