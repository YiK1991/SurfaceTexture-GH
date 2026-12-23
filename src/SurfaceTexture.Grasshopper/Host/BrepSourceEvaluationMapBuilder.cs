using System;
using System.Collections.Generic;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>Builds <see cref="BrepSourceEvaluationMap"/> instances from native Rhino Brep/Surface meshing parts.</summary>
internal static class BrepSourceEvaluationMapBuilder
{
    internal static BrepSourceEvaluationMap.CachedBrepFaceMeta BuildBrepFaceMeta(BrepFace face)
    {
        Interval domainU = face.Domain(0);
        Interval domainV = face.Domain(1);
        GeometrySourceSide actualSide = face.OrientationIsReversed ? GeometrySourceSide.Back : GeometrySourceSide.Front;
        if (!domainU.IsValid || !domainV.IsValid)
        {
            return new BrepSourceEvaluationMap.CachedBrepFaceMeta(
                true, false, domainU, domainV, actualSide, false, false, 0.0, 0.0, default, default, default, default);
        }

        bool isUntrimmed = face.IsSurface;
        bool isExactAffinePlane = false;
        double u0 = domainU.Min;
        double v0 = domainV.Min;
        double u1 = domainU.Max;
        double v1 = domainV.Max;
        double spanU = u1 - u0;
        double spanV = v1 - v0;
        Point3d origin = default;
        Vector3d du = default;
        Vector3d dv = default;
        Vector3d unitNormal = default;

        using Surface? underlyingSurface = face.UnderlyingSurface();
        if (double.IsFinite(spanU) && spanU > 0.0 &&
            double.IsFinite(spanV) && spanV > 0.0 &&
            underlyingSurface is PlaneSurface &&
            face.IsPlanar() &&
            PlanarBrepTopologyExtractor.TryVerifyExactAffinePlane(
                face, domainU, domainV,
                out origin, out du, out dv, out unitNormal))
        {
            isExactAffinePlane = true;
        }

        return new BrepSourceEvaluationMap.CachedBrepFaceMeta(
            true, true, domainU, domainV, actualSide, isUntrimmed, isExactAffinePlane,
            u0, v0, origin, du, dv, unitNormal);
    }


    /// <summary>
    /// Builds the initial working Mesh and its source-face, UV, side, and original-normal facts from
    /// native <c>Mesh.CreateFromBrep</c> parts. Returns <c>false</c> without publishing a partial
    /// result when any fail-closed condition holds.
    /// </summary>
    internal static bool TryBuild(
        Brep source,
        Mesh[] parts,
        double tolerance,
        out BrepSourceEvaluationMap? map,
        out Mesh? working)
    {
        map = null;
        working = null;
        if (!source.IsValid || !double.IsFinite(tolerance) || tolerance <= 0.0 ||
            parts.Length != source.Faces.Count)
        {
            return false;
        }

        var sourceFaceIndexByMeshFace = new List<int>();
        var sourceSideByMeshFace = new List<GeometrySourceSide>();
        var surfaceParameterByMeshVertex = new List<Point2d>();
        var originalNormalByMeshVertex = new List<Vector3d>();
        Mesh? combined = new Mesh();
        try
        {
            for (var partIndex = 0; partIndex < parts.Length; partIndex++)
            {
                var part = parts[partIndex];
                var face = source.Faces[partIndex];
                if (part is null || !TryDecodeParameters(face, part, tolerance, out var parameters))
                {
                    return false;
                }

                var side = face.OrientationIsReversed ? GeometrySourceSide.Back : GeometrySourceSide.Front;
                for (var faceIndex = 0; faceIndex < part.Faces.Count; faceIndex++)
                {
                    sourceFaceIndexByMeshFace.Add(partIndex);
                    sourceSideByMeshFace.Add(side);
                }

                foreach (var parameter in parameters)
                {
                    if (!PlanarBrepLoopTessellator.TryNormalizeFinite(face.NormalAt(parameter.X, parameter.Y), out var normal))
                    {
                        return false;
                    }

                    originalNormalByMeshVertex.Add(normal);
                }

                surfaceParameterByMeshVertex.AddRange(parameters);
                combined.Append(part);
            }

            if (combined.Vertices.Count != surfaceParameterByMeshVertex.Count ||
                combined.Faces.Count != sourceFaceIndexByMeshFace.Count ||
                !EveryFaceReferencesAnchoredVertex(combined, surfaceParameterByMeshVertex.Count))
            {
                return false;
            }

            map = new BrepSourceEvaluationMap(
                sourceFaceIndexByMeshFace.ToArray(),
                sourceSideByMeshFace.ToArray(),
                surfaceParameterByMeshVertex.ToArray(),
                originalNormalByMeshVertex.ToArray());
            working = combined;
            combined = null;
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
        finally
        {
            combined?.Dispose();
            if (working is null)
            {
                map?.Dispose();
                map = null;
            }
        }
    }

    /// <summary>
    /// Builds a sidecar that owns an independent native evaluator for the prepared Brep. The
    /// metadata-only TryBuild entry above does not take ownership of its caller's source Brep.
    /// </summary>
    internal static bool TryBuildOwned(
        Brep source,
        Mesh[] parts,
        double tolerance,
        out BrepSourceEvaluationMap? map,
        out Mesh? working)
    {
        map = null;
        working = null;
        Brep? evaluator = null;
        var transferred = false;
        try
        {
            evaluator = source.DuplicateBrep();
            if (evaluator is null || !evaluator.IsValid)
            {
                return false;
            }

            if (!TryBuild(evaluator, parts, tolerance, out var metadata, out working) || metadata is null)
            {
                return false;
            }

            map = new BrepSourceEvaluationMap(
                metadata._sourceFaceIndexByMeshFace,
                metadata._sourceSideByMeshFace,
                metadata._surfaceParameterByMeshVertex,
                metadata._originalNormalByMeshVertex,
                evaluator,
                null);
            metadata.Dispose();
            evaluator = null;
            transferred = true;
            return true;
        }
        catch (ObjectDisposedException)
        {
            return false;
        }
        finally
        {
            evaluator?.Dispose();
            if (!transferred)
            {
                working?.Dispose();
                working = null;
                map?.Dispose();
                map = null;
            }
        }
    }

    /// <summary>
    /// Builds the same face/UV mesh relation as the native one-face Brep mesher while retaining and
    /// evaluating a duplicate of the original Rhino Surface. Its original normals are sampled from
    /// that Surface before any refinement.
    /// </summary>
    internal static bool TryBuildOwnedSurface(
        Surface source,
        Brep meshingSource,
        Mesh[] parts,
        double tolerance,
        out BrepSourceEvaluationMap? map,
        out Mesh? working)
    {
        map = null;
        working = null;
        Surface? evaluator = null;
        BrepSourceEvaluationMap? metadata = null;
        var transferred = false;
        try
        {
            if (!source.IsValid || !meshingSource.IsValid || meshingSource.Faces.Count != 1 || parts.Length != 1)
            {
                return false;
            }

            evaluator = source.Duplicate() as Surface;
            if (evaluator is null || !evaluator.IsValid ||
                !TryBuild(meshingSource, parts, tolerance, out metadata, out working) || metadata is null)
            {
                return false;
            }

            var rawParameters = metadata._surfaceParameterByMeshVertex;
            var parameters = new Point2d[rawParameters.Length];
            var originalNormals = new Vector3d[rawParameters.Length];
            Interval domainU = evaluator.Domain(0);
            Interval domainV = evaluator.Domain(1);
            for (var vertexIndex = 0; vertexIndex < rawParameters.Length; vertexIndex++)
            {
                Point2d rawParam = rawParameters[vertexIndex];
                if (!BrepSourceEvaluationMap.TryProjectInto(domainU, rawParam.X, out double u) ||
                    !BrepSourceEvaluationMap.TryProjectInto(domainV, rawParam.Y, out double v) ||
                    !PlanarBrepLoopTessellator.TryNormalizeFinite(evaluator.NormalAt(u, v), out originalNormals[vertexIndex]))
                {
                    return false;
                }

                Point3d evaluatedPoint = evaluator.PointAt(u, v);
                if (!evaluatedPoint.IsValid ||
                    !(evaluatedPoint.DistanceTo(working!.Vertices.Point3dAt(vertexIndex)) <= tolerance))
                {
                    return false;
                }

                parameters[vertexIndex] = new Point2d(u, v);
            }

            var sourceFaces = new int[metadata._sourceFaceIndexByMeshFace.Length];
            var sourceSides = new GeometrySourceSide[metadata._sourceSideByMeshFace.Length];
            Array.Fill(sourceSides, GeometrySourceSide.Surface);
            map = new BrepSourceEvaluationMap(
                sourceFaces,
                sourceSides,
                parameters,
                originalNormals,
                null,
                evaluator);
            evaluator = null;
            transferred = true;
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
        finally
        {
            metadata?.Dispose();
            evaluator?.Dispose();
            if (!transferred)
            {
                working?.Dispose();
                working = null;
                map?.Dispose();
                map = null;
            }
        }
    }

    /// <summary>
    /// Reads the native (u,v) already stored on <paramref name="part"/>. A diagnostic duplicate is
    /// evaluated through the native <c>EvaluateMeshGeometry</c> contract with an analysis plane
    /// whose point evaluation encodes parameters as world XY: PointAt(u,v) -&gt; (u,v,0). The
    /// original part is never evaluated or mutated.
    /// </summary>
    private static bool TryDecodeParameters(BrepFace face, Mesh part, double tolerance, out Point2d[] parameters)
    {
        parameters = new Point2d[part.Vertices.Count];
        using var surface = face.UnderlyingSurface();
        if (surface is null)
        {
            return false;
        }

        var diagnostic = part.DuplicateMesh();
        if (diagnostic is null)
        {
            return false;
        }

        try
        {
            Interval domainU = surface.Domain(0);
            Interval domainV = surface.Domain(1);
            var parameterSurface = new PlaneSurface(Plane.WorldXY, domainU, domainV);
            try
            {
                diagnostic.Vertices.UseDoublePrecisionVertices = true;
                if (!diagnostic.EvaluateMeshGeometry(parameterSurface) ||
                    diagnostic.Vertices.Count != part.Vertices.Count)
                {
                    return false;
                }

                for (var vertexIndex = 0; vertexIndex < part.Vertices.Count; vertexIndex++)
                {
                    Point3d decoded = diagnostic.Vertices.Point3dAt(vertexIndex);
                    if (!BrepSourceEvaluationMap.TryProjectInto(domainU, decoded.X, out double u) ||
                        !BrepSourceEvaluationMap.TryProjectInto(domainV, decoded.Y, out double v) ||
                        !double.IsFinite(u) || !double.IsFinite(v))
                    {
                        return false;
                    }

                    var relation = face.IsPointOnFace(u, v, tolerance);
                    if (relation is not (PointFaceRelation.Interior or PointFaceRelation.Boundary))
                    {
                        return false;
                    }

                    Point3d original = part.Vertices.Point3dAt(vertexIndex);
                    Point3d evaluated = surface.PointAt(u, v);
                    if (!evaluated.IsValid || !(evaluated.DistanceTo(original) <= tolerance))
                    {
                        return false;
                    }

                    parameters[vertexIndex] = new Point2d(u, v);
                }
            }
            finally
            {
                parameterSurface.Dispose();
            }
        }
        finally
        {
            diagnostic.Dispose();
        }

        return true;
    }

    private static bool EveryFaceReferencesAnchoredVertex(Mesh mesh, int anchorCount)
    {
        foreach (var face in mesh.Faces)
        {
            if (face.A >= anchorCount || face.B >= anchorCount || face.C >= anchorCount || face.D >= anchorCount)
            {
                return false;
            }
        }

        return true;
    }
}
