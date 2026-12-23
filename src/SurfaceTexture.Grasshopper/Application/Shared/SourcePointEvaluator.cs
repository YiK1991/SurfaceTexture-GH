using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Proven single connected exact-coplanar simple-polygon (plus N holes) native planar domain aligned with a
/// placement chart axis.
/// </summary>
internal sealed class SourcePointEvaluator
{
    internal delegate bool NativeSourceSampleDelegate(
        int nativeFaceIndex,
        GeometrySourceSide side,
        Point2d nativeUv,
        out GeometrySourceEvaluation sample);

    private readonly PreparedGeometryItem? _item;
    private readonly BrepSourceEvaluationMap? _map;
    private readonly FrozenMeshSource? _frozenMesh;
    private readonly NativeSourceSampleDelegate? _nativeDelegate;
    private readonly Func<int, (int SourceFace, GeometrySourceSide Side)>? _m0FaceResolver;

    private SourcePointEvaluator(PreparedGeometryItem item, BrepSourceEvaluationMap map)
    {
        _item = item;
        _map = map;
    }

    private SourcePointEvaluator(FrozenMeshSource frozenMesh)
    {
        _frozenMesh = frozenMesh;
    }

    private SourcePointEvaluator(
        NativeSourceSampleDelegate nativeDelegate,
        Func<int, (int SourceFace, GeometrySourceSide Side)>? m0FaceResolver)
    {
        _nativeDelegate = nativeDelegate;
        _m0FaceResolver = m0FaceResolver;
    }

    internal bool IsFrozenMesh => _frozenMesh is not null;

    /// <summary>
    /// Binds an analytic delegate evaluator so managed tests can exercise the real curved-Source path.
    /// </summary>
    internal static SourcePointEvaluator CreateForNativeDelegate(
        NativeSourceSampleDelegate evaluator,
        Func<int, (int SourceFace, GeometrySourceSide Side)>? m0FaceResolver = null)
    {
        ArgumentNullException.ThrowIfNull(evaluator);
        return new SourcePointEvaluator(evaluator, m0FaceResolver);
    }

    /// <summary>
    /// Binds to the item for this solve, or returns null when the surface is not evaluable. A null result means every
    /// consumer must fall back to the chord; it is never a silently degraded evaluator.
    /// </summary>
    internal static SourcePointEvaluator? TryCreate(PreparedGeometryItem? sourcePrepared)
    {
        if (sourcePrepared?.SourceEvaluationMap is not { } map)
        {
            return null;
        }

        return new SourcePointEvaluator(sourcePrepared, map);
    }

    /// <summary>Binds a frozen user Mesh source to the refiner without fabricating a Brep sidecar.</summary>
    internal static SourcePointEvaluator? TryCreateForFrozenMesh(FrozenMeshSource? frozenMesh)
    {
        return frozenMesh is null ? null : new SourcePointEvaluator(frozenMesh);
    }

    /// <summary>
    /// The one analytic sample of the original surface at one prepared face and parameter: the point and the
    /// oriented normal the map returns, evaluated once. Returns false rather than a substitute when the parameter
    /// is not finite, the face is out of range, or the surface cannot be evaluated.
    /// </summary>
    /// <param name="preparedMeshFaceIndex">
    /// Index into the prepared Mesh's faces, not into the Brep's faces: the map resolves it to the source face.
    /// </param>
    /// <param name="sourceUv">The source surface parameter, in the map's UV convention.</param>
    /// <param name="sample">The map's own evaluation, unchanged; valid only on success.</param>
    internal bool TryEvaluateSample(
        int preparedMeshFaceIndex,
        Point2d sourceUv,
        out GeometrySourceEvaluation sample)
    {
        sample = default;
        if (preparedMeshFaceIndex < 0 ||
            !double.IsFinite(sourceUv.X) || !double.IsFinite(sourceUv.Y))
        {
            return false;
        }

        if (_frozenMesh is not null)
        {
            if (!_frozenMesh.TryEvaluateFacet(preparedMeshFaceIndex, sourceUv, out GeometrySourceEvaluation meshVal) ||
                !IsUsableSample(meshVal))
            {
                return false;
            }

            sample = meshVal;
            return true;
        }

        if (_nativeDelegate is not null)
        {
            (int srcFace, GeometrySourceSide srcSide) = _m0FaceResolver?.Invoke(preparedMeshFaceIndex)
                ?? (0, GeometrySourceSide.Front);
            return TryEvaluateNativeSample(srcFace, srcSide, sourceUv, out sample);
        }

        if (_map is null || _item is null ||
            !_map.TryEvaluateSource(_item, preparedMeshFaceIndex, sourceUv, out GeometrySourceEvaluation value) ||
            !IsUsableSample(value))
        {
            return false;
        }

        // The map's own point and normal, never reversed, re-signed or re-oriented here.
        sample = value;
        return true;
    }

    /// <summary>
    /// Evaluates the original Surface or BrepFace directly by native face index, oriented side, and native (u,v)
    /// without consulting M0 prepared-Mesh face indices.
    /// </summary>
    internal bool TryEvaluateNativeSample(
        int nativeFaceIndex,
        GeometrySourceSide side,
        Point2d nativeUv,
        out GeometrySourceEvaluation sample)
    {
        sample = default;
        if (nativeFaceIndex < 0 ||
            side is not (GeometrySourceSide.Surface or GeometrySourceSide.Front or GeometrySourceSide.Back) ||
            !double.IsFinite(nativeUv.X) || !double.IsFinite(nativeUv.Y))
        {
            return false;
        }

        if (_frozenMesh is not null)
        {
            if (!_frozenMesh.TryEvaluateNative(nativeFaceIndex, side, nativeUv, out GeometrySourceEvaluation meshVal) ||
                !IsUsableSample(meshVal))
            {
                return false;
            }

            sample = meshVal;
            return true;
        }

        if (_nativeDelegate is not null)
        {
            if (!_nativeDelegate(nativeFaceIndex, side, nativeUv, out GeometrySourceEvaluation delegateVal) ||
                !IsUsableSample(delegateVal))
            {
                return false;
            }

            sample = delegateVal;
            return true;
        }

        if (_map is null || _item is null ||
            !_map.TryEvaluateNative(_item, nativeFaceIndex, side, nativeUv, out GeometrySourceEvaluation value) ||
            !IsUsableSample(value))
        {
            return false;
        }

        sample = value;
        return true;
    }

    /// <summary>The original surface point at one native face, side, and parameter.</summary>
    internal bool TryEvaluateNative(
        int nativeFaceIndex,
        GeometrySourceSide side,
        Point2d nativeUv,
        out Point3d point)
    {
        point = Point3d.Unset;
        if (!TryEvaluateNativeSample(nativeFaceIndex, side, nativeUv, out GeometrySourceEvaluation sample))
        {
            return false;
        }

        point = sample.Point;
        return true;
    }

    private static bool IsUsableSample(in GeometrySourceEvaluation value) =>
        value.Point.IsValid &&
        double.IsFinite(value.Point.X) && double.IsFinite(value.Point.Y) &&
        double.IsFinite(value.Point.Z) &&
        double.IsFinite(value.Normal.X) && double.IsFinite(value.Normal.Y) &&
        double.IsFinite(value.Normal.Z) && value.Normal.SquareLength > 0.0;

    /// <summary>
    /// The original surface point at one face and parameter. The analytic normal is dropped here only for the
    /// callers that ask for a point; they read the sample through <see cref="TryEvaluateSample"/>.
    /// </summary>
    /// <param name="preparedMeshFaceIndex">
    /// Index into the prepared Mesh's faces, not into the Brep's faces: the map resolves it to the source face.
    /// </param>
    /// <param name="sourceUv">The source surface parameter, in the map's UV convention.</param>
    /// <param name="point">The surface point, valid only on success.</param>
    internal bool TryEvaluate(
        int preparedMeshFaceIndex,
        Point2d sourceUv,
        out Point3d point)
    {
        point = Point3d.Unset;
        if (!TryEvaluateSample(preparedMeshFaceIndex, sourceUv, out GeometrySourceEvaluation sample))
        {
            return false;
        }

        point = sample.Point;
        return true;
    }
}
