using System;
using System.Diagnostics;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Host;

internal static class GeometrySourcePreparer
{
    internal static GeometryPreparationOutcome Prepare(GeometryItemInput input, double? requestedMaximumEdge = null) =>
        PrepareCore(input, requestedMaximumEdge, sourceObserver: null);

    internal static GeometryPreparationOutcome PrepareWithObservation(
        GeometryItemInput input,
        Action<object?> sourceObserver) =>
        PrepareCore(input, requestedMaximumEdge: null, sourceObserver: sourceObserver);

    private static GeometryPreparationOutcome PrepareCore(
        GeometryItemInput input,
        double? requestedMaximumEdge,
        Action<object?>? sourceObserver)
    {
        // One validation/ownership implementation: resolve the raw source (no M0 meshing), then materialise
        // the eager working Mesh exactly as before. Prepare/PrepareWithObservation therefore stay byte-identical.
        var resolved = ResolveRawSource(input, sourceObserver);
        if (resolved.RawSource is not { } rawSource)
        {
            return GeometryPreparationOutcome.Failed(
                resolved.Failure ?? GeometryPreparationFailure.GeometryPreparationStateInconsistent);
        }

        using (rawSource)
        {
            return rawSource.MaterializeSeedMesh(requestedMaximumEdge);
        }
    }

    /// <summary>
    /// The validation-and-ownership half of preparation: document settings, referenced-geometry loading, the single
    /// duplicate, the source observer and every source-kind/validity/emptiness check, WITHOUT
    /// <c>Mesh.CreateFromBrep</c> or <see cref="BrepSourceEvaluationMap.TryBuildOwned"/>. Failure codes are identical
    /// to <see cref="PrepareCore"/> because this is the only implementation of those checks.
    /// </summary>
    internal static GeometryRawSourceOutcome ResolveRawSource(
        GeometryItemInput input,
        Action<object?>? sourceObserver = null)
    {
        var ghDocument = input.Owner.OnPingDocument();
        if (ghDocument is null)
        {
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.MissingOwningDocument);
        }

        var rhinoDocument = ghDocument.RhinoDocument;
        if (rhinoDocument is null)
        {
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.MissingRhinoDocument);
        }

        var settings = new GeometryDocumentSettings(
            rhinoDocument.ModelUnitSystem,
            rhinoDocument.ModelAbsoluteTolerance,
            rhinoDocument.ModelRelativeTolerance,
            rhinoDocument.ModelAngleToleranceRadians);
        if (!double.IsFinite(settings.AbsoluteTolerance) || settings.AbsoluteTolerance <= 0.0 ||
            !double.IsFinite(settings.RelativeTolerance) || settings.RelativeTolerance < 0.0 ||
            !double.IsFinite(settings.AngleToleranceRadians) || settings.AngleToleranceRadians <= 0.0)
        {
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.InvalidDocumentSettings);
        }

        var goo = input.Geometry;
        if (goo.IsReferencedGeometry && !goo.LoadGeometry(rhinoDocument))
        {
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.UnresolvedReference);
        }

        var duplicateGeometry = goo.DuplicateGeometry();
        if (duplicateGeometry is GH_Surface surfaceGoo &&
            surfaceGoo.Value is { IsSurface: true } surfaceBrep)
        {
            NotifySourceObserver(sourceObserver, surfaceBrep);
            if (surfaceBrep.Faces.Count != 1)
            {
                surfaceBrep.Dispose();
                return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.InvalidSource);
            }

            if (surfaceBrep.Faces[0].UnderlyingSurface() is not { } probeSurface)
            {
                surfaceBrep.Dispose();
                return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.InvalidSource);
            }

            // The probe only proves a single face exposes an underlying surface; the retained Brep is
            // re-extracted on demand inside MaterializeSeedMesh so nothing is meshed eagerly here.
            probeSurface.Dispose();
            return GeometryRawSourceOutcome.Success(new RawGeometrySource(
                input.Identity,
                GeometrySourceKind.Surface,
                surfaceBrep.IsSolid ? GeometryExpectation.Closed : GeometryExpectation.Open,
                settings,
                mesh: null,
                brep: surfaceBrep,
                extrusion: null,
                surface: null,
                box: null));
        }

        var source = duplicateGeometry?.ScriptVariable();
        if (source is null)
        {
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        NotifySourceObserver(sourceObserver, source);

        switch (source)
        {
            case Mesh mesh:
                return ResolveMeshSource(input.Identity, settings, mesh);
            case Brep brep:
                return ResolveBrepSource(input.Identity, settings, brep);
            case Extrusion extrusion:
                return ResolveExtrusionSource(input.Identity, settings, extrusion);
            case Surface surface:
                return ResolveSurfaceSource(input.Identity, settings, surface);
            case Box box:
                return ResolveBoxSource(input.Identity, settings, box);
            default:
                if (source is IDisposable disposable)
                {
                    disposable.Dispose();
                }

                return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.UnsupportedSource);
        }
    }

    private static GeometryRawSourceOutcome ResolveMeshSource(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Mesh mesh)
    {
        if (!HasGeometry(mesh))
        {
            mesh.Dispose();
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.EmptySource);
        }

        if (!mesh.IsValid || !HasFiniteVertices(mesh))
        {
            mesh.Dispose();
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        return GeometryRawSourceOutcome.Success(new RawGeometrySource(
            identity, GeometrySourceKind.Mesh,
            mesh.IsClosed ? GeometryExpectation.Closed : GeometryExpectation.Open,
            settings, mesh, brep: null, extrusion: null, surface: null, box: null));
    }

    private static GeometryRawSourceOutcome ResolveBrepSource(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Brep brep)
    {
        if (brep.Faces.Count == 0)
        {
            brep.Dispose();
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.EmptySource);
        }

        if (!brep.IsValid)
        {
            brep.Dispose();
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        return GeometryRawSourceOutcome.Success(new RawGeometrySource(
            identity, GeometrySourceKind.Brep,
            brep.IsSolid ? GeometryExpectation.Closed : GeometryExpectation.Open,
            settings, mesh: null, brep, extrusion: null, surface: null, box: null));
    }

    private static GeometryRawSourceOutcome ResolveExtrusionSource(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Extrusion extrusion)
    {
        if (!extrusion.IsValid)
        {
            extrusion.Dispose();
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        var probeBrep = extrusion.ToBrep(false);
        bool isSolid = probeBrep is { IsValid: true, IsSolid: true };
        probeBrep?.Dispose();
        return GeometryRawSourceOutcome.Success(new RawGeometrySource(
            identity, GeometrySourceKind.Brep,
            isSolid ? GeometryExpectation.Closed : GeometryExpectation.Open,
            settings, mesh: null, brep: null, extrusion, surface: null, box: null));
    }

    private static GeometryRawSourceOutcome ResolveSurfaceSource(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Surface surface)
    {
        if (!surface.IsValid)
        {
            surface.Dispose();
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        return GeometryRawSourceOutcome.Success(new RawGeometrySource(
            identity, GeometrySourceKind.Surface, GeometryExpectation.Open,
            settings, mesh: null, brep: null, extrusion: null, surface, box: null));
    }

    private static GeometryRawSourceOutcome ResolveBoxSource(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Box box)
    {
        if (!box.IsValid)
        {
            return GeometryRawSourceOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        return GeometryRawSourceOutcome.Success(new RawGeometrySource(
            identity, GeometrySourceKind.Brep, GeometryExpectation.Closed,
            settings, mesh: null, brep: null, extrusion: null, surface: null, box));
    }

    private static void NotifySourceObserver(Action<object?>? sourceObserver, object source)
    {
        if (sourceObserver is null)
        {
            return;
        }

        try
        {
            sourceObserver(source);
        }
        catch (Exception exception) when (exception is not OutOfMemoryException)
        {
            // An optional observation copy cannot change source preparation or publication.
            Debug.WriteLine($"Source observer failed: {exception.Message}");
        }
    }

    internal static GeometryPreparationOutcome PrepareMesh(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Mesh source)
    {
        if (!HasGeometry(source))
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.EmptySource);
        }

        if (!source.IsValid || !HasFiniteVertices(source))
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        var expectation = source.IsClosed ? GeometryExpectation.Closed : GeometryExpectation.Open;
        return ValidateWorkingMesh(identity, GeometrySourceKind.Mesh, expectation, settings, source);
    }

    internal static GeometryPreparationOutcome PrepareBrep(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Brep source,
        double? requestedMaximumEdge = null)
    {
        if (source.Faces.Count == 0)
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.EmptySource);
        }

        if (!source.IsValid)
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        var expectation = source.IsSolid ? GeometryExpectation.Closed : GeometryExpectation.Open;
        return PrepareBrepAtEdge(identity, settings, source, expectation, requestedMaximumEdge);
    }

    private static GeometryPreparationOutcome PrepareBrepAtEdge(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Brep source,
        GeometryExpectation expectation,
        double? maximumEdge)
    {
        var parameters = CreateMeshingParameters(settings, expectation, maximumEdge);
        var parts = Mesh.CreateFromBrep(source, parameters);
        if (parts is null || parts.Length == 0)
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.MeshingFailed);
        }

        // This frame owns the native mesher's temporary parts and the detached working Mesh until the
        // success transfer. Exactly one finally releases every still-owned object exactly once on the
        // invalid-part, TryBuild-false, validation-rejection and validation-throw paths.
        Mesh? working = null;
        BrepSourceEvaluationMap? evaluationMap = null;
        try
        {
            foreach (var part in parts)
            {
                if (part is null || !HasGeometry(part) || !part.IsValid || !HasFiniteVertices(part))
                {
                    return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.MeshingFailed);
                }
            }

            if (!BrepSourceEvaluationMap.TryBuildOwned(
                    source, parts, settings.AbsoluteTolerance, out evaluationMap, out working))
            {
                return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.SourceEvaluationFailed);
            }

            var outcome = ValidateWorkingMesh(
                identity, GeometrySourceKind.Brep, expectation, settings, working!, evaluationMap);
            if (outcome.Prepared is not null)
            {
                // The success transfer: the caller owns the working Mesh and Prepared owns the
                // evaluator sidecar. Callers release the evaluator in their solve-final cleanup.
                working = null;
                evaluationMap = null;
            }

            return outcome;
        }
        finally
        {
            foreach (var part in parts)
            {
                part?.Dispose();
            }

            working?.Dispose();
            evaluationMap?.Dispose();
        }
    }

    internal static GeometryPreparationOutcome PrepareBox(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Box box,
        double? requestedMaximumEdge)
    {
        if (!box.IsValid)
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        var brep = box.ToBrep();
        if (brep is null || !brep.IsValid)
        {
            brep?.Dispose();
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        try
        {
            return PrepareBrep(identity, settings, brep, requestedMaximumEdge);
        }
        finally
        {
            brep.Dispose();
        }
    }

    internal static GeometryPreparationOutcome PrepareExtrusion(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Extrusion extrusion,
        double? requestedMaximumEdge)
    {
        if (!extrusion.IsValid)
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        var brep = extrusion.ToBrep();
        if (brep is null || !brep.IsValid)
        {
            brep?.Dispose();
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        try
        {
            return PrepareBrep(identity, settings, brep, requestedMaximumEdge);
        }
        finally
        {
            brep.Dispose();
        }
    }

    internal static GeometryPreparationOutcome PrepareSurface(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Surface source,
        double? requestedMaximumEdge = null)
    {
        if (!source.IsValid)
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        var meshingBrep = Brep.CreateFromSurface(source);
        if (meshingBrep is null || !meshingBrep.IsValid || meshingBrep.Faces.Count != 1)
        {
            meshingBrep?.Dispose();
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidSource);
        }

        try
        {
            return PrepareSurfaceAtEdge(identity, settings, source, meshingBrep, requestedMaximumEdge);
        }
        finally
        {
            meshingBrep.Dispose();
        }
    }

    private static GeometryPreparationOutcome PrepareSurfaceAtEdge(
        GeometryItemIdentity identity,
        GeometryDocumentSettings settings,
        Surface source,
        Brep meshingBrep,
        double? maximumEdge)
    {
        var expectation = meshingBrep.IsSolid ? GeometryExpectation.Closed : GeometryExpectation.Open;
        var parameters = CreateMeshingParameters(settings, expectation, maximumEdge);
        Mesh[]? parts = null;
        Mesh? working = null;
        BrepSourceEvaluationMap? evaluationMap = null;
        try
        {
            parts = Mesh.CreateFromBrep(meshingBrep, parameters);
            if (parts is null || parts.Length != 1)
            {
                return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.MeshingFailed);
            }

            foreach (var part in parts)
            {
                if (part is null || !HasGeometry(part) || !part.IsValid || !HasFiniteVertices(part))
                {
                    return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.MeshingFailed);
                }
            }

            if (!BrepSourceEvaluationMap.TryBuildOwnedSurface(
                    source, meshingBrep, parts, settings.AbsoluteTolerance, out evaluationMap, out working))
            {
                return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.SourceEvaluationFailed);
            }

            var outcome = ValidateWorkingMesh(
                identity, GeometrySourceKind.Surface, expectation, settings, working!, evaluationMap);
            if (outcome.Prepared is not null)
            {
                // Prepared owns the live Surface evaluator; the caller owns the detached working Mesh.
                working = null;
                evaluationMap = null;
            }

            return outcome;
        }
        finally
        {
            if (parts is not null)
            {
                foreach (var part in parts)
                {
                    part?.Dispose();
                }
            }

            working?.Dispose();
            evaluationMap?.Dispose();
        }
    }

    internal static GeometryPreparationOutcome ValidateWorkingMesh(
        GeometryItemIdentity identity,
        GeometrySourceKind sourceKind,
        GeometryExpectation expectation,
        GeometryDocumentSettings settings,
        Mesh mesh,
        BrepSourceEvaluationMap? sourceEvaluationMap = null)
    {
        if (!HasGeometry(mesh) || !mesh.IsValid || !HasFiniteVertices(mesh))
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidWorkingMesh);
        }

        if (mesh.IsClosed != (expectation == GeometryExpectation.Closed))
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidWorkingMesh);
        }

        if (!mesh.IsManifold() || !mesh.IsOriented)
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidWorkingMesh);
        }

        // A supplied sidecar must still describe this exact Mesh. Otherwise a stale or foreign
        // source-face/UV chart would be carried into the published Result as if it belonged to the
        // current Mesh, and every later source-identity query would silently read the wrong face.
        if (sourceEvaluationMap is not null && !sourceEvaluationMap.Describes(mesh))
        {
            return GeometryPreparationOutcome.Failed(GeometryPreparationFailure.InvalidWorkingMesh);
        }

        return GeometryPreparationOutcome.Success(
            new PreparedGeometryItem(identity, sourceKind, expectation, settings, mesh, sourceEvaluationMap));
    }

    private static MeshingParameters CreateMeshingParameters(
        GeometryDocumentSettings settings,
        GeometryExpectation expectation,
        double? maximumEdge = null)
    {
        var parameters = new MeshingParameters(MeshingParameters.Default)
        {
            Tolerance = settings.AbsoluteTolerance,
            RelativeTolerance = settings.RelativeTolerance,
            JaggedSeams = false,
            ClosedObjectPostProcess = expectation == GeometryExpectation.Closed
        };

        if (maximumEdge is { } edge)
        {
            // Target Edge and Rhino geometry coordinates both use document model units.
            parameters.SimplePlanes = false;
            parameters.MaximumEdgeLength = edge;
        }

        return parameters;
    }

    private static bool HasGeometry(Mesh mesh) => mesh.Vertices.Count > 0 && mesh.Faces.Count > 0;

    private static bool HasFiniteVertices(Mesh mesh)
    {
        foreach (var vertex in mesh.Vertices)
        {
            if (!float.IsFinite(vertex.X) || !float.IsFinite(vertex.Y) || !float.IsFinite(vertex.Z))
            {
                return false;
            }
        }

        return true;
    }
}
