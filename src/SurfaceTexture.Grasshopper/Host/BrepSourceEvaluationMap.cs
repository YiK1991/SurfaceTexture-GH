using System;
using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>
/// Solve-local evaluator for the exact initial working Mesh. It preserves, for every working Mesh
/// face, the source face and oriented side, and for every working Mesh vertex, the native source
/// (u,v) and original normal captured before refinement. Evaluation reads the owned original surface
/// directly; it is never reconstructed from the working Mesh.
/// </summary>
internal sealed class BrepSourceEvaluationMap
{
    internal readonly record struct CachedBrepFaceMeta(
        bool Initialized,
        bool Valid,
        Interval DomainU,
        Interval DomainV,
        GeometrySourceSide ActualSide,
        bool IsUntrimmedSurface,
        bool IsExactAffinePlane,
        double U0,
        double V0,
        Point3d Origin,
        Vector3d Du,
        Vector3d Dv,
        Vector3d UnitNormal);

    internal readonly int[] _sourceFaceIndexByMeshFace;
    internal readonly GeometrySourceSide[] _sourceSideByMeshFace;
    internal readonly Point2d[] _surfaceParameterByMeshVertex;
    internal readonly Vector3d[] _originalNormalByMeshVertex;
    private Brep? _ownedSourceBrep;
    private Surface? _ownedSourceSurface;
    private CachedBrepFaceMeta[]? _cachedBrepFaceMeta;
    private PreparedGeometryItem? _preparedOwner;
    private Mesh? _preparedMesh;
    private bool? _boundMeshValid;
    private bool _disposed;

    internal BrepSourceEvaluationMap(
        int[] sourceFaceIndexByMeshFace,
        GeometrySourceSide[] sourceSideByMeshFace,
        Point2d[] surfaceParameterByMeshVertex,
        Vector3d[] originalNormalByMeshVertex)
        : this(sourceFaceIndexByMeshFace, sourceSideByMeshFace, surfaceParameterByMeshVertex, originalNormalByMeshVertex, null, null)
    {
    }

    /// <summary>
    /// Metadata-only lineage. A mesh that was subdivided still knows which face and which side each of its faces came
    /// from; only the live evaluator is absent, not the identity.
    /// </summary>
    internal BrepSourceEvaluationMap(
        int[] sourceFaceIndexByMeshFace,
        GeometrySourceSide[] sourceSideByMeshFace,
        Point2d[] surfaceParameterByMeshVertex)
        : this(sourceFaceIndexByMeshFace, sourceSideByMeshFace, surfaceParameterByMeshVertex,
            Array.Empty<Vector3d>(), null, null)
    {
    }

    /// <summary>Metadata-only lineage that carries no side, for callers whose source never had one.</summary>
    internal BrepSourceEvaluationMap(int[] sourceFaceIndexByMeshFace, Point2d[] surfaceParameterByMeshVertex)
        : this(sourceFaceIndexByMeshFace, Array.Empty<GeometrySourceSide>(), surfaceParameterByMeshVertex)
    {
    }

    /// <summary>
    /// Metadata-only face and side lineage for assembled mixed-domain Brep results where per-vertex
    /// chart UVs are neither shared at corners nor required for downstream source-identity checks.
    /// </summary>
    internal BrepSourceEvaluationMap(int[] sourceFaceIndexByMeshFace, GeometrySourceSide[] sourceSideByMeshFace)
        : this(sourceFaceIndexByMeshFace, sourceSideByMeshFace,
            Array.Empty<Point2d>(), Array.Empty<Vector3d>(), null, null)
    {
    }

    internal BrepSourceEvaluationMap(
        int[] sourceFaceIndexByMeshFace,
        GeometrySourceSide[] sourceSideByMeshFace,
        Point2d[] surfaceParameterByMeshVertex,
        Vector3d[] originalNormalByMeshVertex,
        Brep? ownedSourceBrep,
        Surface? ownedSourceSurface)
    {
        _sourceFaceIndexByMeshFace = sourceFaceIndexByMeshFace;
        _sourceSideByMeshFace = sourceSideByMeshFace;
        _surfaceParameterByMeshVertex = surfaceParameterByMeshVertex;
        _originalNormalByMeshVertex = originalNormalByMeshVertex;
        _ownedSourceBrep = ownedSourceBrep;
        _ownedSourceSurface = ownedSourceSurface;
        SourceFaceIndexByMeshFace = Array.AsReadOnly(_sourceFaceIndexByMeshFace);
        SourceSideByMeshFace = Array.AsReadOnly(_sourceSideByMeshFace);
        SurfaceParameterByMeshVertex = Array.AsReadOnly(_surfaceParameterByMeshVertex);
        OriginalNormalByMeshVertex = Array.AsReadOnly(_originalNormalByMeshVertex);
    }

    /// <summary>Original source-face identity for each face of the initial working Mesh.</summary>
    internal IReadOnlyList<int> SourceFaceIndexByMeshFace { get; }

    /// <summary>Orientation side of each source face used by the initial working Mesh.</summary>
    /// <summary>
    /// Whether this map holds an evaluator it can use. A metadata-only map carries the same per-vertex parameters as a
    /// real one, so a caller that tests only array lengths will mistake it for an evaluable map and fail on every
    /// vertex - which is exactly what happened.
    /// </summary>
    internal bool HasEvaluator => _ownedSourceBrep is not null || _ownedSourceSurface is not null;

    internal bool IsDisposed => _disposed;
    internal Brep? OwnedSourceBrep => _ownedSourceBrep;
    internal Surface? OwnedSourceSurface => _ownedSourceSurface;

    internal IReadOnlyList<GeometrySourceSide> SourceSideByMeshFace { get; }

    /// <summary>
    /// Relative slack allowed when projecting a blend onto a face's parameter domain, chosen at the same order as the
    /// weight envelope so that rounding between two valid corner charts is absorbed and anything larger is refused.
    /// </summary>
    private const double ChartProjectionSlack = 1e-6;

    /// <summary>Native source (u,v) for each vertex of the initial working Mesh.</summary>
    internal IReadOnlyList<Point2d> SurfaceParameterByMeshVertex { get; }

    /// <summary>Original source-surface normal captured at each initial vertex before refinement.</summary>
    internal IReadOnlyList<Vector3d> OriginalNormalByMeshVertex { get; }

    /// <summary>
    /// True when this sidecar is still a complete, per-face and per-vertex description of
    /// <paramref name="mesh"/>: one recorded source-face index for every face, one recorded source
    /// (u,v) for every vertex, every recorded index non-negative and every parameter finite. It is
    /// used to check that the sidecar a caller carries still describes the exact Mesh it is attached
    /// to after a displacement transfer. It checks only the sidecar structure; metadata-only maps
    /// may omit side and N0, and cannot evaluate a source point. It does not measure displaced-Mesh
    /// fidelity.
    /// </summary>
    internal bool Describes(Mesh mesh)
    {
        ArgumentNullException.ThrowIfNull(mesh);

        if (_sourceFaceIndexByMeshFace.Length != mesh.Faces.Count ||
            (_sourceSideByMeshFace.Length != 0 && _sourceSideByMeshFace.Length != mesh.Faces.Count) ||
            ((HasEvaluator || _surfaceParameterByMeshVertex.Length != 0) && _surfaceParameterByMeshVertex.Length != mesh.Vertices.Count) ||
            (_originalNormalByMeshVertex.Length != 0 && _originalNormalByMeshVertex.Length != mesh.Vertices.Count))
        {
            return false;
        }

        foreach (var sourceFaceIndex in _sourceFaceIndexByMeshFace)
        {
            if (sourceFaceIndex < 0)
            {
                return false;
            }
        }

        foreach (var side in _sourceSideByMeshFace)
        {
            if (side is not (GeometrySourceSide.Surface or GeometrySourceSide.Front or GeometrySourceSide.Back))
            {
                return false;
            }
        }

        foreach (var parameter in _surfaceParameterByMeshVertex)
        {
            if (!double.IsFinite(parameter.X) || !double.IsFinite(parameter.Y))
            {
                return false;
            }
        }

        foreach (var normal in _originalNormalByMeshVertex)
        {
            if (!PlanarBrepLoopTessellator.IsFiniteNonzero(normal))
            {
                return false;
            }
        }

        return true;
    }

    internal void BindPrepared(PreparedGeometryItem prepared, Mesh mesh)
    {
        ArgumentNullException.ThrowIfNull(prepared);
        ArgumentNullException.ThrowIfNull(mesh);
        if (_disposed || (_ownedSourceBrep is null && _ownedSourceSurface is null) || _preparedOwner is not null)
        {
            return;
        }

        _preparedOwner = prepared;
        _preparedMesh = mesh;
        _boundMeshValid = mesh.IsValid;
    }

    internal void ReleasePreparedOwner(PreparedGeometryItem prepared)
    {
        if (ReferenceEquals(_preparedOwner, prepared))
        {
            Dispose();
        }
    }

    /// <summary>
    /// Projects a chart onto the valid parameter region of one original face, the way a caller must before asking for
    /// an evaluation. A barycentric blend with weights summing to one can still land a few relative-1e-6 units outside
    /// because the envelope permits tiny negative weights; that is rounding, not a different point. A shift larger
    /// than the same relative order is not rounding and is refused. Projection belongs here because this type owns the
    /// only handle to the original Brep, and a caller that clamped on its own would be inventing a tolerance.
    /// </summary>
    internal bool TryProjectChart(int meshFaceIndex, Point2d chart, out Point2d projected)
    {
        projected = chart;
        if (_disposed || meshFaceIndex < 0 || meshFaceIndex >= _sourceFaceIndexByMeshFace.Length)
        {
            return false;
        }

        return TryProjectNativeChart(_sourceFaceIndexByMeshFace[meshFaceIndex], chart, out projected);
    }

    /// <summary>
    /// Projects a native-face chart onto the owned surface or BrepFace parameter domain, absorbing only
    /// relative-1e-6 barycentric rounding noise via <see cref="TryProjectInto"/> without requiring an M0 face index.
    /// </summary>
    internal bool TryProjectNativeChart(int nativeFaceIndex, Point2d chart, out Point2d projected)
    {
        projected = chart;
        if (_disposed || !double.IsFinite(chart.X) || !double.IsFinite(chart.Y) ||
            !TryGetNativeDomains(nativeFaceIndex, out Interval domainU, out Interval domainV) ||
            !TryProjectInto(domainU, chart.X, out double u) ||
            !TryProjectInto(domainV, chart.Y, out double v))
        {
            return false;
        }

        projected = new Point2d(u, v);
        return true;
    }

    private bool TryGetNativeDomains(int nativeFaceIndex, out Interval domainU, out Interval domainV)
    {
        domainU = Interval.Unset;
        domainV = Interval.Unset;
        if (_ownedSourceSurface is { } surface)
        {
            if (nativeFaceIndex != 0)
            {
                return false;
            }

            domainU = surface.Domain(0);
            domainV = surface.Domain(1);
            return true;
        }

        if (_ownedSourceBrep is { } brep)
        {
            if (!TryGetBrepFaceMeta(brep, nativeFaceIndex, out CachedBrepFaceMeta meta) || !meta.Valid)
            {
                return false;
            }

            domainU = meta.DomainU;
            domainV = meta.DomainV;
            return true;
        }

        return false;
    }

    internal bool TryGetBrepFaceMeta(Brep brep, int nativeFaceIndex, out CachedBrepFaceMeta meta)
    {
        meta = default;
        if (nativeFaceIndex < 0 || nativeFaceIndex >= brep.Faces.Count)
        {
            return false;
        }

        CachedBrepFaceMeta[]? cache = _cachedBrepFaceMeta;
        if (cache is null || cache.Length != brep.Faces.Count)
        {
            cache = new CachedBrepFaceMeta[brep.Faces.Count];
            _cachedBrepFaceMeta = cache;
        }

        ref CachedBrepFaceMeta cached = ref cache[nativeFaceIndex];
        if (!cached.Initialized)
        {
            cached = BrepSourceEvaluationMapBuilder.BuildBrepFaceMeta(brep.Faces[nativeFaceIndex]);
        }

        meta = cached;
        return meta.Valid;
    }

    internal bool TryGetSingleUntrimmedPlanarDomain(out UntrimmedPlanarSourceDomain domain) =>
        BrepPlanarDomainExtractor.TryGetSingleUntrimmedPlanarDomain(this, out domain);

    internal bool TryGetSinglePlanarDomain(double chordTolerance, out PlanarSourceDomain domain) =>
        BrepPlanarDomainExtractor.TryGetSinglePlanarDomain(this, chordTolerance, out domain);

    internal bool TryGetPlanarBrepTopology(double chordTolerance, out PlanarBrepTopology? topology) =>
        BrepPlanarDomainExtractor.TryGetPlanarBrepTopology(this, chordTolerance, out topology);

    internal static bool TryProjectInto(Interval domain, double value, out double projected)
    {
        projected = value;
        if (!domain.IsValid)
        {
            return false;
        }

        double lo = domain.Min;
        double hi = domain.Max;
        double width = hi - lo;
        // The blend's error is relative to the domain it is blended in, so the slack has to be too.
        double slack = width * ChartProjectionSlack;
        if (!double.IsFinite(value) || !double.IsFinite(lo) || !double.IsFinite(hi) ||
            !double.IsFinite(width) || !double.IsFinite(slack))
        {
            return false;
        }

        if (value < lo - slack || value > hi + slack)
        {
            return false;
        }

        projected = Math.Clamp(value, lo, hi);
        return true;
    }

    /// <summary>
    /// Unwraps a periodic triangle's three parameter-space corners into one continuous sheet of
    /// <paramref name="angularDomain"/> before linear barycentric interpolation across a closed seam.
    /// </summary>
    internal static bool TryUnwrapPeriodicTriangle(
        Interval angularDomain,
        in Point2d a,
        in Point2d b,
        in Point2d c,
        bool axis0IsAngular,
        out Point2d ua,
        out Point2d ub,
        out Point2d uc)
    {
        ua = a;
        ub = b;
        uc = c;
        double period = angularDomain.Length;
        if (!angularDomain.IsValid || !double.IsFinite(period) || !(period > 0.0) ||
            !double.IsFinite(a.X) || !double.IsFinite(a.Y) ||
            !double.IsFinite(b.X) || !double.IsFinite(b.Y) ||
            !double.IsFinite(c.X) || !double.IsFinite(c.Y))
        {
            return false;
        }

        double refAng = axis0IsAngular ? a.X : a.Y;
        static double UnwrapNear(double value, double reference, double domainPeriod) =>
            value - (Math.Round((value - reference) / domainPeriod) * domainPeriod);

        if (axis0IsAngular)
        {
            ub = new Point2d(UnwrapNear(b.X, refAng, period), b.Y);
            uc = new Point2d(UnwrapNear(c.X, refAng, period), c.Y);
        }
        else
        {
            ub = new Point2d(b.X, UnwrapNear(b.Y, refAng, period));
            uc = new Point2d(c.X, UnwrapNear(c.Y, refAng, period));
        }

        return true;
    }

    internal bool TryEvaluateSource(
        PreparedGeometryItem prepared,
        int meshFaceIndex,
        Point2d parameter,
        out GeometrySourceEvaluation evaluation)
    {
        evaluation = default;
        if (_disposed || meshFaceIndex < 0 ||
            meshFaceIndex >= _sourceFaceIndexByMeshFace.Length ||
            meshFaceIndex >= _sourceSideByMeshFace.Length)
        {
            return false;
        }

        return TryEvaluateNative(
            prepared,
            _sourceFaceIndexByMeshFace[meshFaceIndex],
            _sourceSideByMeshFace[meshFaceIndex],
            parameter,
            out evaluation);
    }

    /// <summary>
    /// Evaluates the frozen original Surface or BrepFace directly at <paramref name="nativeFaceIndex"/>,
    /// <paramref name="side"/>, and <paramref name="nativeUv"/> without consulting M0 prepared-Mesh face indices.
    /// </summary>
    internal bool TryEvaluateNative(
        PreparedGeometryItem prepared,
        int nativeFaceIndex,
        GeometrySourceSide side,
        Point2d nativeUv,
        out GeometrySourceEvaluation evaluation)
    {
        evaluation = default;
        if (!IsAvailableFor(prepared) ||
            !double.IsFinite(nativeUv.X) || !double.IsFinite(nativeUv.Y))
        {
            return false;
        }

        var tolerance = prepared.DocumentSettings.AbsoluteTolerance;
        if (!double.IsFinite(tolerance) || tolerance <= 0.0)
        {
            return false;
        }

        try
        {
            if (_ownedSourceSurface is { } surface)
            {
                if (nativeFaceIndex != 0 || side != GeometrySourceSide.Surface ||
                    !TryProjectInto(surface.Domain(0), nativeUv.X, out double u) ||
                    !TryProjectInto(surface.Domain(1), nativeUv.Y, out double v) ||
                    !TryCreateEvaluation(surface.PointAt(u, v), surface.NormalAt(u, v),
                        nativeFaceIndex, side, out evaluation))
                {
                    return false;
                }

                return true;
            }

            var source = _ownedSourceBrep;
            if (source is null ||
                side is not (GeometrySourceSide.Front or GeometrySourceSide.Back) ||
                !TryGetBrepFaceMeta(source, nativeFaceIndex, out CachedBrepFaceMeta meta) ||
                !meta.Valid ||
                meta.ActualSide != side)
            {
                return false;
            }

            if (!TryProjectInto(meta.DomainU, nativeUv.X, out double faceU) ||
                !TryProjectInto(meta.DomainV, nativeUv.Y, out double faceV))
            {
                return false;
            }

            BrepFace? face = null;
            if (!meta.IsUntrimmedSurface)
            {
                face = source.Faces[nativeFaceIndex];
                var relation = face.IsPointOnFace(faceU, faceV, tolerance);
                if (relation is not (PointFaceRelation.Interior or PointFaceRelation.Boundary))
                {
                    return false;
                }
            }

            if (meta.IsExactAffinePlane)
            {
                Point3d point = meta.Origin + ((faceU - meta.U0) * meta.Du) + ((faceV - meta.V0) * meta.Dv);
                if (!point.IsValid || !double.IsFinite(point.X) || !double.IsFinite(point.Y) || !double.IsFinite(point.Z))
                {
                    return false;
                }

                evaluation = new GeometrySourceEvaluation(nativeFaceIndex, meta.ActualSide, point, meta.UnitNormal);
                return true;
            }

            face ??= source.Faces[nativeFaceIndex];
            if (!TryCreateEvaluation(face.PointAt(faceU, faceV), face.NormalAt(faceU, faceV),
                    nativeFaceIndex, meta.ActualSide, out evaluation))
            {
                return false;
            }

            return true;
        }
        catch (ObjectDisposedException)
        {
            return false;
        }
        catch (InvalidOperationException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    internal void Dispose()
    {
        if (_disposed)
        {
            return;
        }

        _disposed = true;
        _preparedOwner = null;
        _preparedMesh = null;
        _boundMeshValid = null;
        _cachedBrepFaceMeta = null;
        var sourceBrep = _ownedSourceBrep;
        var sourceSurface = _ownedSourceSurface;
        _ownedSourceBrep = null;
        _ownedSourceSurface = null;
        sourceBrep?.Dispose();
        sourceSurface?.Dispose();
    }

    private bool IsAvailableFor(PreparedGeometryItem prepared)
    {
        if (_disposed || (_ownedSourceBrep is null && _ownedSourceSurface is null) ||
            !ReferenceEquals(_preparedOwner, prepared) ||
            !ReferenceEquals(_preparedMesh, prepared.Mesh) ||
            !ReferenceEquals(prepared.SourceEvaluationMap, this) ||
            prepared.SourceEvaluationReleased)
        {
            return false;
        }

        try
        {
            bool meshValid = _boundMeshValid ??= prepared.Mesh.IsValid;
            return meshValid &&
                   _sourceFaceIndexByMeshFace.Length == prepared.Mesh.Faces.Count &&
                   _sourceSideByMeshFace.Length == prepared.Mesh.Faces.Count &&
                   _surfaceParameterByMeshVertex.Length == prepared.Mesh.Vertices.Count &&
                   _originalNormalByMeshVertex.Length == prepared.Mesh.Vertices.Count;
        }
        catch (ObjectDisposedException)
        {
            return false;
        }
        catch (InvalidOperationException)
        {
            return false;
        }
    }

    internal static bool TryCreateEvaluation(
        Point3d point,
        Vector3d normal,
        int sourceFaceIndex,
        GeometrySourceSide side,
        out GeometrySourceEvaluation evaluation)
    {
        evaluation = default;
        if (!point.IsValid ||
            !double.IsFinite(point.X) || !double.IsFinite(point.Y) || !double.IsFinite(point.Z) ||
            !PlanarBrepLoopTessellator.TryNormalizeFinite(normal, out var unitNormal))
        {
            return false;
        }

        evaluation = new GeometrySourceEvaluation(sourceFaceIndex, side, point, unitNormal);
        return true;
    }

    internal static bool TryBuild(Brep source, Mesh[] parts, double tolerance, out BrepSourceEvaluationMap? map, out Mesh? working) =>
        BrepSourceEvaluationMapBuilder.TryBuild(source, parts, tolerance, out map, out working);

    internal static bool TryBuildOwned(Brep source, Mesh[] parts, double tolerance, out BrepSourceEvaluationMap? map, out Mesh? working) =>
        BrepSourceEvaluationMapBuilder.TryBuildOwned(source, parts, tolerance, out map, out working);

    internal static bool TryBuildOwnedSurface(Surface source, Brep meshingBrep, Mesh[] parts, double tolerance, out BrepSourceEvaluationMap? map, out Mesh? working) =>
        BrepSourceEvaluationMapBuilder.TryBuildOwnedSurface(source, meshingBrep, parts, tolerance, out map, out working);
}
