using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Builds observations only for a Solve that explicitly supplied an observer.</summary>
internal sealed class WholeComputeObservationBuilder
{
    private static readonly WholeComputeStage[] StageOrder =
    {
        WholeComputeStage.Source,
        WholeComputeStage.M0,
        WholeComputeStage.NativeSeed,
        WholeComputeStage.Mpre,
        WholeComputeStage.M1
    };

    private readonly WholeComputeStageSnapshot[] _stages = new WholeComputeStageSnapshot[StageOrder.Length];
    private WholeComputeAutoNativeSeedOutcome? _autoNativeSeedOutcome;

    internal WholeComputeObservationBuilder()
    {
        SourceObserver = ObserveSource;
        MarkUnmeasured(WholeComputeStage.Source, "Raw source geometry was not captured by this Solve.");
        MarkUnmeasured(WholeComputeStage.M0, "Initial geometry preparation did not produce a working Mesh.");
        MarkUnmeasured(WholeComputeStage.NativeSeed, "No successful denser native rebuild was observed in this Solve.");
        MarkUnmeasured(WholeComputeStage.Mpre, "Whole did not reach a pre-displacement working Mesh.");
        MarkUnmeasured(WholeComputeStage.M1, "Whole did not COMPUTE a final Mesh.");
    }

    internal Action<object?> SourceObserver { get; }

    internal void ObserveSource(object? source)
    {
        GeometryBase? geometryCopy = null;
        try
        {
            switch (source)
            {
                case GeometryBase geometry:
                    geometryCopy = geometry.Duplicate();
                    SetObserved(
                        WholeComputeStage.Source,
                        "Detached copy of the raw geometry extracted by the current Solve before source preparation.",
                        geometryCopy,
                        null,
                        UnmeasuredNormals("Raw source has no sampled SOURCE_BREP normals at working-Mesh vertices."),
                        UnmeasuredNormals("Raw source is not the prepared working Mesh."),
                        UnmeasuredCorrespondence("No source-to-working-Mesh correspondence exists before meshing."));
                    geometryCopy = null;
                    return;
                case Box box:
                    SetObserved(
                        WholeComputeStage.Source,
                        "Copied the raw Box value extracted by the current Solve before source preparation.",
                        null,
                        box,
                        UnmeasuredNormals("Raw Box has no sampled SOURCE_BREP normals at working-Mesh vertices."),
                        UnmeasuredNormals("Raw source is not the prepared working Mesh."),
                        UnmeasuredCorrespondence("No source-to-working-Mesh correspondence exists before meshing."));
                    return;
                case null:
                    MarkUnmeasured(WholeComputeStage.Source, "The current Solve extracted no raw source geometry.");
                    return;
                default:
                    MarkUnmeasured(WholeComputeStage.Source,
                        "Raw source type " + source.GetType().FullName + " has no supported detached geometry representation.");
                    return;
            }
        }
        catch (Exception exception)
        {
            DisposeQuietly(geometryCopy);
            try
            {
                MarkUnmeasured(WholeComputeStage.Source,
                    "Raw source copy could not be captured: " + exception.GetType().Name + ".");
            }
            catch (Exception ex)
        {
            // An unavailable observation never blocks source preparation.
            System.Diagnostics.Debug.WriteLine(ex.Message);
        }
        }
    }

    internal void ObserveMesh(
        WholeComputeStage stage,
        Mesh mesh,
        BrepSourceEvaluationMap? sourceMap,
        PreparedGeometryItem? evaluatorOwner,
        WholeComputeObservationStatus status = WholeComputeObservationStatus.OBSERVED,
        BrepSourceEvaluationMap? evaluatingMap = null,
        PreparedGeometryItem? evaluatingOwner = null,
        W5RefinementBirth? birth = null)
    {
        Mesh? geometryCopy = null;
        try
        {
            geometryCopy = mesh.DuplicateMesh();
            Mesh? preDisplacementMesh = stage == WholeComputeStage.M1
                ? _stages[(int)WholeComputeStage.Mpre]?.GeometryCopy as Mesh
                : mesh;
            WholeComputeNormalSnapshot sourceNormals =
                CaptureSourceBrepNormals(stage, mesh, sourceMap, evaluatingMap, evaluatingOwner, birth, preDisplacementMesh);
            WholeComputeNormalSnapshot workingNormals = CaptureWorkingMeshNormals(mesh);
            WholeComputeSourceCorrespondenceSnapshot correspondence =
                CaptureCorrespondence(mesh, sourceMap, evaluatorOwner);
            SetObserved(
                stage,
                status == WholeComputeObservationStatus.COMPUTED_NOT_PUBLISHED
                    ? "Detached copy of the actual M1 Mesh computed by WholeDisplacement.ExecuteSpatial; publication was not observed by this layer."
                    : "Detached copy of the actual " + stage + " Mesh from this Solve; no Mesh was rebuilt for observation.",
                geometryCopy,
                null,
                sourceNormals,
                workingNormals,
                correspondence,
                status);
            geometryCopy = null;
        }
        catch (Exception exception)
        {
            DisposeQuietly(geometryCopy);
            try
            {
                MarkUnmeasured(stage,
                    "The actual " + stage + " Mesh could not be copied for observation: " + exception.GetType().Name + ".");
            }
            catch (Exception ex)
        {
            // An unavailable observation never blocks Whole computation.
            System.Diagnostics.Debug.WriteLine(ex.Message);
        }
        }
    }

    internal void MarkUnmeasured(WholeComputeStage stage, string reason)
    {
        try
        {
            ReplaceStage(new WholeComputeStageSnapshot(
                stage,
                WholeComputeObservationStatus.UNMEASURED,
                reason,
                null,
                null,
                UnmeasuredNormals(reason),
                UnmeasuredNormals(reason),
                UnmeasuredCorrespondence(reason)));
        }
        catch (Exception ex)
        {
            // Observation metadata is optional and cannot block a legal Whole Result.
            System.Diagnostics.Debug.WriteLine(ex.Message);
        }
    }

    internal void RecordAutoNativeSeedOutcome(WholeComputeAutoNativeSeedOutcome outcome)
    {
        try
        {
            _autoNativeSeedOutcome = outcome;
        }
        catch (Exception ex)
        {
            // Observation metadata is optional and cannot block a legal Whole Result.
            System.Diagnostics.Debug.WriteLine(ex.Message);
        }
    }

    internal WholeComputeObservation Build()
    {
        var ordered = new WholeComputeStageSnapshot[StageOrder.Length];
        for (int i = 0; i < StageOrder.Length; i++)
        {
            ordered[i] = _stages[(int)StageOrder[i]];
        }

        return new WholeComputeObservation(ordered, _autoNativeSeedOutcome);
    }

    internal void SetObserved(
        WholeComputeStage stage,
        string reason,
        GeometryBase? geometryCopy,
        Box? boxCopy,
        WholeComputeNormalSnapshot sourceBrepNormals,
        WholeComputeNormalSnapshot workingMeshNormals,
        WholeComputeSourceCorrespondenceSnapshot sourceCorrespondence,
        WholeComputeObservationStatus status = WholeComputeObservationStatus.OBSERVED)
    {
        ReplaceStage(new WholeComputeStageSnapshot(
            stage,
            status,
            reason,
            geometryCopy,
            boxCopy,
            sourceBrepNormals,
            workingMeshNormals,
            sourceCorrespondence));
    }

    private void ReplaceStage(WholeComputeStageSnapshot replacement)
    {
        int index = (int)replacement.Stage;
        WholeComputeStageSnapshot? previous = _stages[index];
        _stages[index] = replacement;
        if (previous is not null && !ReferenceEquals(previous.GeometryCopy, replacement.GeometryCopy))
        {
            previous.DisposeGeometryCopy();
        }
    }

    private static WholeComputeNormalSnapshot CaptureSourceBrepNormals(
        WholeComputeStage stage,
        Mesh mesh,
        BrepSourceEvaluationMap? sourceMap,
        BrepSourceEvaluationMap? evaluatingMap = null,
        PreparedGeometryItem? evaluatingOwner = null,
        W5RefinementBirth? birth = null,
        Mesh? preDisplacementMesh = null)
    {
        if (sourceMap is null)
        {
            return UnmeasuredNormals("No BrepSourceEvaluationMap exists for this source; SOURCE_BREP normals are unmeasured.");
        }

        if (!sourceMap.Describes(mesh))
        {
            return UnmeasuredNormals("The existing source map does not describe this exact Mesh; SOURCE_BREP normals are unmeasured.");
        }

        var normals = sourceMap.OriginalNormalByMeshVertex;
        if (normals.Count != mesh.Vertices.Count)
        {
            // A subdivided Mesh has a metadata-only map: no frozen normals, and no evaluator of its own. The source
            // itself is still live in the map that produced M0, and the birth record says which original face each
            // current face came from and which source chart each current vertex sits on, so the original surface can
            // be evaluated at those coordinates instead of inventing a normal from the refined topology.
            if (evaluatingMap is not null && evaluatingOwner is not null && birth is not null)
            {
                return EvaluateSourceNormalsThrough(
                    mesh, sourceMap, evaluatingMap, evaluatingOwner, birth,
                    stage == WholeComputeStage.M1 ? preDisplacementMesh : mesh);
            }

            return UnmeasuredNormals("The existing source map has no complete original SOURCE_BREP normal array for this Mesh.");
        }

        var copy = new Vector3d[normals.Count];
        for (int i = 0; i < copy.Length; i++)
        {
            Vector3d normal = normals[i];
            if (!IsFiniteNonzero(normal))
            {
                return UnmeasuredNormals("The existing source map contains an invalid SOURCE_BREP normal at vertex " + i + ".");
            }

            copy[i] = normal;
        }

        return new WholeComputeNormalSnapshot(
            WholeComputeObservationStatus.OBSERVED,
            WholeComputeNormalProvenance.SOURCE_BREP,
            "Copied original oriented Brep normals from the existing source map; these are not working-Mesh normals.",
            Array.AsReadOnly(copy));
    }

    /// <summary>
    /// How far the surface point implied by a corner's weights may sit from the point W5 actually placed before the
    /// correspondence is treated as broken. Scaled from the document tolerance because both evaluations come from the
    /// same original surface, so only rounding should separate them.
    /// </summary>
    private static double CorrespondenceTolerance(PreparedGeometryItem owner)
    {
        double tolerance = owner.DocumentSettings.AbsoluteTolerance;
        return double.IsFinite(tolerance) && tolerance > 0.0 ? tolerance * 10.0 : 1e-6;
    }

    /// <summary>How far a corner's source weights may stray from summing to one before the record is refused.</summary>
    internal const double LambdaTotalEnvelope = 1e-6;

    /// <summary>
    /// Source normals for a subdivided Mesh, evaluated per FACE CORNER on the original surface. One normal per vertex
    /// cannot describe a hard edge - a vertex at a crease belongs to two sides - so the unit here is the corner. The
    /// corner's source chart is the barycentric combination of the birth weights with the original facet's own vertex
    /// charts, which keeps the facet's side instead of borrowing a vertex's chart. Publishes nothing unless every corner
    /// evaluates.
    /// </summary>


    internal delegate bool TryProjectNativeChartDelegate(int nativeFaceIndex, Point2d chart, out Point2d projected);

    internal delegate bool TryEvaluateNativeDelegate(
        int nativeFaceIndex,
        GeometrySourceSide side,
        Point2d chart,
        out GeometrySourceEvaluation evaluation);


    private static WholeComputeNormalSnapshot EvaluateSourceNormalsThrough(
        Mesh mesh,
        BrepSourceEvaluationMap currentSourceMap,
        BrepSourceEvaluationMap evaluatingMap,
        PreparedGeometryItem evaluatingOwner,
        W5RefinementBirth birth,
        Mesh? preDisplacementMesh)
    {
        ObservationMeshData current = ObservationMeshReader.ReadObservationMeshData(mesh);
        ObservationMeshData original = ObservationMeshReader.ReadObservationMeshData(evaluatingOwner.Mesh);
        Point3d[]? preDispVertices = null;
        if (preDisplacementMesh is not null)
        {
            if (preDisplacementMesh.Vertices.Count != mesh.Vertices.Count)
            {
                return UnmeasuredNormals(
                    "The pre-displacement Mesh vertex count does not match the current Mesh.");
            }

            preDispVertices = new Point3d[preDisplacementMesh.Vertices.Count];
            for (int v = 0; v < preDispVertices.Length; v++)
            {
                preDispVertices[v] = preDisplacementMesh.Vertices.Point3dAt(v);
            }
        }

        return SourceNormalObservationEvaluator.EvaluateSourceNormalsCore(
            current,
            original,
            currentSourceMap.SourceFaceIndexByMeshFace,
            currentSourceMap.SourceSideByMeshFace,
            currentSourceMap.SurfaceParameterByMeshVertex,
            evaluatingMap.SourceFaceIndexByMeshFace,
            evaluatingMap.SourceSideByMeshFace,
            evaluatingMap.SurfaceParameterByMeshVertex,
            birth,
            CorrespondenceTolerance(evaluatingOwner),
            (int nativeFaceIndex, Point2d chart, out Point2d projected) =>
                evaluatingMap.TryProjectNativeChart(nativeFaceIndex, chart, out projected),
            (int nativeFaceIndex, GeometrySourceSide side, Point2d chart, out GeometrySourceEvaluation evaluation) =>
                evaluatingMap.TryEvaluateNative(evaluatingOwner, nativeFaceIndex, side, chart, out evaluation),
            preDispVertices);
    }

    private static WholeComputeNormalSnapshot CaptureWorkingMeshNormals(Mesh mesh)
    {
        if (mesh.Normals.Count != mesh.Vertices.Count)
        {
            return UnmeasuredNormals("The actual working Mesh has no complete stored vertex-normal array; normals were not computed for observation.");
        }

        var copy = new Vector3d[mesh.Normals.Count];
        for (int i = 0; i < copy.Length; i++)
        {
            var normal = mesh.Normals[i];
            var value = new Vector3d(normal.X, normal.Y, normal.Z);
            if (!IsFiniteNonzero(value))
            {
                return UnmeasuredNormals("The actual working Mesh has an invalid stored normal at vertex " + i + ".");
            }

            copy[i] = value;
        }

        return new WholeComputeNormalSnapshot(
            WholeComputeObservationStatus.OBSERVED,
            WholeComputeNormalProvenance.WORKING_MESH,
            "Copied only normals already stored on the actual working Mesh; no normals were computed for observation.",
            Array.AsReadOnly(copy));
    }

    private static WholeComputeSourceCorrespondenceSnapshot CaptureCorrespondence(
        Mesh mesh,
        BrepSourceEvaluationMap? sourceMap,
        PreparedGeometryItem? evaluatorOwner)
    {
        if (sourceMap is null)
        {
            return UnmeasuredCorrespondence("No BrepSourceEvaluationMap exists for this source Mesh.");
        }

        if (!sourceMap.Describes(mesh))
        {
            return UnmeasuredCorrespondence("The existing BrepSourceEvaluationMap does not describe this exact Mesh.");
        }

        var sourceFaces = Copy(sourceMap.SourceFaceIndexByMeshFace);
        var sourceSides = Copy(sourceMap.SourceSideByMeshFace);
        var parameters = Copy(sourceMap.SurfaceParameterByMeshVertex);
        var trimSamples = new List<WholeComputeTrimSample>();

        for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            MeshFace face = mesh.Faces[faceIndex];
            int cornerCount = face.IsQuad ? 4 : 3;
            for (int corner = 0; corner < cornerCount; corner++)
            {
                int vertexIndex = corner switch
                {
                    0 => face.A,
                    1 => face.B,
                    2 => face.C,
                    _ => face.D
                };
                if (evaluatorOwner is not null &&
                    sourceSides.Length == mesh.Faces.Count &&
                    parameters.Length == mesh.Vertices.Count &&
                    evaluatorOwner.TryEvaluateNative(
                        sourceFaces[faceIndex], sourceSides[faceIndex], parameters[vertexIndex], out _))
                {
                    trimSamples.Add(new WholeComputeTrimSample(
                        faceIndex,
                        vertexIndex,
                        WholeComputeTrimMembership.ACCEPTED_BY_SOURCE_TRIM,
                        "The existing source evaluator accepted this stored native face/side/UV tuple on the trimmed source face."));
                }
                else
                {
                    trimSamples.Add(new WholeComputeTrimSample(
                        faceIndex,
                        vertexIndex,
                        WholeComputeTrimMembership.UNMEASURED,
                        "The existing source evaluator was unavailable or did not accept this stored face/UV pair; trim membership was not inferred."));
                }
            }
        }

        string reason = "Copied the existing source face and UV arrays. Trim membership is recorded only when the live source evaluator accepts the exact stored pair.";
        if (sourceSides.Length != mesh.Faces.Count)
        {
            reason += " Source side is UNMEASURED because the map has no complete side array.";
        }
        if (parameters.Length != mesh.Vertices.Count)
        {
            reason += " Per-vertex UV is UNMEASURED because the map carries face/side lineage only.";
        }

        return new WholeComputeSourceCorrespondenceSnapshot(
            WholeComputeObservationStatus.OBSERVED,
            reason,
            Array.AsReadOnly(sourceFaces),
            Array.AsReadOnly(sourceSides),
            Array.AsReadOnly(parameters),
            trimSamples.AsReadOnly());
    }

    private static int[] Copy(IReadOnlyList<int> values)
    {
        var copy = new int[values.Count];
        for (int i = 0; i < copy.Length; i++) copy[i] = values[i];
        return copy;
    }

    private static GeometrySourceSide[] Copy(IReadOnlyList<GeometrySourceSide> values)
    {
        var copy = new GeometrySourceSide[values.Count];
        for (int i = 0; i < copy.Length; i++) copy[i] = values[i];
        return copy;
    }

    private static Point2d[] Copy(IReadOnlyList<Point2d> values)
    {
        var copy = new Point2d[values.Count];
        for (int i = 0; i < copy.Length; i++) copy[i] = values[i];
        return copy;
    }

    internal static WholeComputeNormalSnapshot UnmeasuredNormals(string reason) => new(
        WholeComputeObservationStatus.UNMEASURED,
        WholeComputeNormalProvenance.UNMEASURED,
        reason,
        Array.Empty<Vector3d>());

    private static WholeComputeSourceCorrespondenceSnapshot UnmeasuredCorrespondence(string reason) => new(
        WholeComputeObservationStatus.UNMEASURED,
        reason,
        Array.Empty<int>(),
        Array.Empty<GeometrySourceSide>(),
        Array.Empty<Point2d>(),
        Array.Empty<WholeComputeTrimSample>());

    internal static bool IsFinitePoint(Point3d point) =>
        point.IsValid &&
        double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z);

    internal static bool IsFiniteNonzero(Vector3d normal) =>
        normal.IsValid &&
        double.IsFinite(normal.X) && double.IsFinite(normal.Y) && double.IsFinite(normal.Z) &&
        double.IsFinite(normal.Length) && normal.Length > 0.0;

    private static void DisposeQuietly(GeometryBase? geometry)
    {
        try
        {
            geometry?.Dispose();
        }
        catch (Exception ex)
        {
            // Snapshot cleanup cannot change Whole computation.
            System.Diagnostics.Debug.WriteLine(ex.Message);
        }
    }
}
