using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// The Auto-only measurement of ||Mpre_i - S_i||: production moves Mpre_i + d(S_i, N_i) * N_i, while the
/// source-anchored target is S_i + d(S_i, N_i) * N_i, so every resolved vertex carries the base-point gap as a
/// constant offset. Measured and reported; no decision reads it.
/// </summary>
internal sealed class SourceTargetBasePointOffset
{
    internal int ResolvedVertices { get; set; }

    internal int FallbackVertices { get; set; }

    internal double Max { get; set; }

    internal double P95 { get; set; }

    internal double Mean { get; set; }
}

internal delegate bool TryEvaluateNativeTargetDelegate(
    int nativeFaceIndex,
    GeometrySourceSide side,
    Point2d uv,
    out GeometrySourceEvaluation evaluation);

/// <summary>
/// The ORIGINAL material point and normal for every vertex of the prepared Mesh, evaluated once per Solve through
/// the map that owns the source. Read, never rebuilt: a mesh the map does not describe yields nothing, and the
/// displacement then keeps its documented approximation instead of inventing a target.
/// </summary>
internal sealed class SessionSourceTargets
{
    private SessionSourceTargets(
        IReadOnlyList<Vector3d> positions,
        IReadOnlyList<Vector3d> normals,
        IReadOnlyList<bool> unavailable)
    {
        Positions = positions;
        Normals = normals;
        Unavailable = unavailable;
    }

    internal IReadOnlyList<Vector3d> Positions { get; }

    internal IReadOnlyList<Vector3d> Normals { get; }

    internal IReadOnlyList<bool> Unavailable { get; }

    private static void RecordUnavailable(SourceTargetCoverage? coverage, string reason)
    {
        if (coverage is not null && coverage.UnavailableReason is null)
        {
            coverage.UnavailableReason = reason;
        }
    }

    internal static SessionSourceTargets? Build(
        PreparedGeometryItem prepared,
        SourceTargetCoverage? coverage,
        PreparedGeometryItem? originalSource,
        W5RefinementBirth? birth,
        SourceTargetBasePointOffset? basePointOffset = null)
    {
        Mesh mesh = prepared.Mesh;

        // Choose the one owning native source evaluator and explicit per-face (NativeFace, Side) + per-vertex UV.
        BrepSourceEvaluationMap? map = prepared.SourceEvaluationMap;
        bool currentMapEvaluates = map is not null && map.HasEvaluator &&
                                   map.SourceFaceIndexByMeshFace.Count == mesh.Faces.Count &&
                                   map.SourceSideByMeshFace.Count == mesh.Faces.Count &&
                                   map.SurfaceParameterByMeshVertex.Count == mesh.Vertices.Count;
        BrepSourceEvaluationMap? evaluationMap;
        PreparedGeometryItem? evaluationOwner;
        IReadOnlyList<int> nativeFaceByFace;
        IReadOnlyList<GeometrySourceSide> nativeSideByFace;
        IReadOnlyList<Point2d> parameters;
        bool[]? placedByVertex;
        if (currentMapEvaluates)
        {
            evaluationMap = map;
            evaluationOwner = prepared;
            nativeFaceByFace = map!.SourceFaceIndexByMeshFace;
            nativeSideByFace = map.SourceSideByMeshFace;
            parameters = map.SurfaceParameterByMeshVertex;
            placedByVertex = null;
        }
        else if (originalSource is not null &&
                 originalSource.SourceEvaluationMap is { HasEvaluator: true } sourceMap &&
                 birth is not null &&
                 birth.SourceFaceByCurrentFace.Length == mesh.Faces.Count &&
                 birth.SourceUvByCurrentVertex is { } charts &&
                 charts.Length == mesh.Vertices.Count)
        {
            evaluationMap = sourceMap;
            evaluationOwner = originalSource;
            nativeFaceByFace = birth.SourceFaceByCurrentFace;
            parameters = charts;
            placedByVertex = birth.SourcePlacedByCurrentVertex;
            if (birth.SourceSideByCurrentFace is { } birthSides && birthSides.Length == mesh.Faces.Count)
            {
                nativeSideByFace = birthSides;
            }
            else if (map is not null && map.SourceSideByMeshFace.Count == mesh.Faces.Count)
            {
                nativeSideByFace = map.SourceSideByMeshFace;
            }
            else if (birth.OriginalFaceByCurrentFace.Length == mesh.Faces.Count &&
                     sourceMap.SourceSideByMeshFace.Count == originalSource.Mesh.Faces.Count)
            {
                var derivedSides = new GeometrySourceSide[mesh.Faces.Count];
                for (int f = 0; f < mesh.Faces.Count; f++)
                {
                    int origFace = birth.OriginalFaceByCurrentFace[f];
                    if (origFace < 0 || origFace >= sourceMap.SourceSideByMeshFace.Count)
                    {
                        RecordUnavailable(coverage, "no source sides available for this Mesh");
                        return null;
                    }

                    derivedSides[f] = sourceMap.SourceSideByMeshFace[origFace];
                }

                nativeSideByFace = derivedSides;
            }
            else
            {
                RecordUnavailable(coverage, "no source sides available for this Mesh");
                return null;
            }
        }
        else if (prepared.SourceKind == GeometrySourceKind.Mesh)
        {
            return BuildFrozenMeshTargets(
                mesh, prepared.DocumentSettings.AbsoluteTolerance, birth, coverage, basePointOffset);
        }
        else
        {
            RecordUnavailable(coverage, "no map can evaluate this Mesh");
            return null;
        }

        ObservationMeshData meshData =
            ObservationMeshReader.ReadObservationMeshData(mesh);
        double documentTolerance = prepared.DocumentSettings.AbsoluteTolerance;
        double correspondenceTolerance = double.IsFinite(documentTolerance) && documentTolerance > 0.0
            ? documentTolerance * 10.0
            : 1e-6;

        return ResolveVertexSourceTargetsCore(
            meshData.VertexCount,
            meshData.FaceCount,
            meshData.FaceCornersFlat,
            meshData.FaceIsQuad,
            meshData.Vertices,
            nativeFaceByFace,
            nativeSideByFace,
            parameters,
            placedByVertex,
            correspondenceTolerance,
            (int nf, GeometrySourceSide ns, Point2d uvPt, out GeometrySourceEvaluation eval) =>
                evaluationMap!.TryEvaluateNative(evaluationOwner!, nf, ns, uvPt, out eval),
            coverage,
            basePointOffset);
    }

    private static SessionSourceTargets? BuildFrozenMeshTargets(
        Mesh mesh,
        double documentTolerance,
        W5RefinementBirth? birth,
        SourceTargetCoverage? coverage,
        SourceTargetBasePointOffset? basePointOffset)
    {
        double meshTol = double.IsFinite(documentTolerance) && documentTolerance > 0.0
            ? documentTolerance
            : 1e-6;
        int vertexCount = mesh.Vertices.Count;

        if (birth is not null)
        {
            RecordUnavailable(coverage, "frozen mesh birth targets are unavailable for this Mesh.");
            return null;
        }

        if (FrozenMeshSource.TryBuildUnmodifiedVertexTargets(
                mesh, meshTol, out Vector3d[] directPositions, out Vector3d[] directNormals) &&
            directPositions.Length == vertexCount &&
            directNormals.Length == vertexCount)
        {
            var unavailable = new bool[vertexCount];
            if (basePointOffset is not null)
            {
                basePointOffset.FallbackVertices = 0;
                basePointOffset.ResolvedVertices = vertexCount;
                basePointOffset.Max = 0.0;
                basePointOffset.P95 = 0.0;
                basePointOffset.Mean = 0.0;
            }

            return new SessionSourceTargets(directPositions, directNormals, unavailable);
        }

        RecordUnavailable(coverage, "no map can evaluate this Mesh");
        return null;
    }

    internal static SessionSourceTargets ResolveVertexSourceTargetsCore(
        int vertexCount,
        int faceCount,
        int[] faceCornersFlat,
        bool[] faceIsQuad,
        Point3d[] vertices,
        IReadOnlyList<int> nativeFaceByFace,
        IReadOnlyList<GeometrySourceSide> nativeSideByFace,
        IReadOnlyList<Point2d> uvByVertex,
        bool[]? placedByVertex,
        double correspondenceTolerance,
        TryEvaluateNativeTargetDelegate tryEvaluateNative,
        SourceTargetCoverage? coverage = null,
        SourceTargetBasePointOffset? basePointOffset = null)
    {
        var domainsByVertex = new List<(int NativeFace, GeometrySourceSide Side)>[vertexCount];
        for (int faceIndex = 0; faceIndex < faceCount; faceIndex++)
        {
            int nf = nativeFaceByFace[faceIndex];
            GeometrySourceSide ns = nativeSideByFace[faceIndex];
            int cornerCount = faceIsQuad[faceIndex] ? 4 : 3;
            int offset = faceIndex * 4;
            for (int corner = 0; corner < cornerCount; corner++)
            {
                int vertex = faceCornersFlat[offset + corner];
                if (vertex < 0 || vertex >= domainsByVertex.Length)
                {
                    continue;
                }

                List<(int NativeFace, GeometrySourceSide Side)>? list = domainsByVertex[vertex];
                if (list is null)
                {
                    list = new List<(int NativeFace, GeometrySourceSide Side)>(2);
                    domainsByVertex[vertex] = list;
                }

                var key = (nf, ns);
                if (!list.Contains(key))
                {
                    list.Add(key);
                }
            }
        }

        var positions = new Vector3d[vertexCount];
        var normals = new Vector3d[vertexCount];
        var unavailable = new bool[vertexCount];
        int unavailableCount = 0;
        int unavailableForNormalDisagreement = 0;
        int unavailableForNoCandidateFace = 0;
        int unreferencedVertices = 0;
        int unavailableEvaluationRejected = 0;
        int unavailableCorrespondenceRejected = 0;
        List<double>? basePointOffsets = basePointOffset is null ? null : new List<double>();

        static bool IsUsableEvaluation(in GeometrySourceEvaluation evaluation, int expectedFace, GeometrySourceSide expectedSide) =>
            evaluation.SourceFaceIndex == expectedFace &&
            evaluation.Side == expectedSide &&
            evaluation.Point.IsValid &&
            double.IsFinite(evaluation.Point.X) && double.IsFinite(evaluation.Point.Y) &&
            double.IsFinite(evaluation.Point.Z) &&
            evaluation.Normal.IsValid &&
            double.IsFinite(evaluation.Normal.X) && double.IsFinite(evaluation.Normal.Y) &&
            double.IsFinite(evaluation.Normal.Z) &&
            evaluation.Normal.Length > 0.0;

        for (int vertex = 0; vertex < vertexCount; vertex++)
        {
            List<(int NativeFace, GeometrySourceSide Side)>? distinctDomains = domainsByVertex[vertex];
            if (distinctDomains is null || distinctDomains.Count == 0)
            {
                unreferencedVertices++;
                continue;
            }

            Point2d chart = uvByVertex[vertex];
            Point3d vertexPoint = vertices[vertex];
            bool placedOnSurface = placedByVertex is not null &&
                                   placedByVertex.Length > vertex && placedByVertex[vertex];
            if (!double.IsFinite(chart.X) || !double.IsFinite(chart.Y))
            {
                unavailable[vertex] = true;
                unavailableCount++;
                unavailableForNoCandidateFace++;
                unavailableEvaluationRejected++;
                continue;
            }

            if (distinctDomains.Count == 1)
            {
                (int nf, GeometrySourceSide ns) = distinctDomains[0];
                if (!tryEvaluateNative(nf, ns, chart, out GeometrySourceEvaluation evaluation) ||
                    !IsUsableEvaluation(evaluation, nf, ns))
                {
                    unavailable[vertex] = true;
                    unavailableCount++;
                    unavailableForNoCandidateFace++;
                    unavailableEvaluationRejected++;
                    continue;
                }

                if (placedOnSurface)
                {
                    double gap = vertexPoint.DistanceTo(evaluation.Point);
                    if (!double.IsFinite(gap) || gap > correspondenceTolerance)
                    {
                        unavailable[vertex] = true;
                        unavailableCount++;
                        unavailableForNoCandidateFace++;
                        unavailableCorrespondenceRejected++;
                        continue;
                    }
                }

                positions[vertex] = new Vector3d(evaluation.Point.X, evaluation.Point.Y, evaluation.Point.Z);
                normals[vertex] = evaluation.Normal;
                if (basePointOffsets is not null)
                {
                    double basePointGap = vertexPoint.DistanceTo(evaluation.Point);
                    if (double.IsFinite(basePointGap))
                    {
                        basePointOffsets.Add(basePointGap);
                    }
                }

                continue;
            }

            // Multiple distinct (NativeFace, Side) incident domains: NEVER silently pick one "first legal face".
            // Require EVERY distinct incident domain to evaluate cleanly at the shared UV, agree on 3D position,
            // and agree on normal; any failure or disagreement marks the vertex unavailable.
            GeometrySourceEvaluation firstEval = default;
            bool hasFirst = false;
            bool disagreeOrInvalid = false;
            for (int d = 0; d < distinctDomains.Count; d++)
            {
                (int nf, GeometrySourceSide ns) = distinctDomains[d];
                if (!tryEvaluateNative(nf, ns, chart, out GeometrySourceEvaluation evaluation) ||
                    !IsUsableEvaluation(evaluation, nf, ns))
                {
                    disagreeOrInvalid = true;
                    break;
                }

                if (placedOnSurface)
                {
                    double placedGap = vertexPoint.DistanceTo(evaluation.Point);
                    if (!double.IsFinite(placedGap) || placedGap > correspondenceTolerance)
                    {
                        disagreeOrInvalid = true;
                        break;
                    }
                }

                if (!hasFirst)
                {
                    firstEval = evaluation;
                    hasFirst = true;
                }
                else
                {
                    double pointGap = firstEval.Point.DistanceTo(evaluation.Point);
                    double cosine = (firstEval.Normal * evaluation.Normal) /
                                    (firstEval.Normal.Length * evaluation.Normal.Length);
                    if (!double.IsFinite(pointGap) || pointGap > correspondenceTolerance ||
                        !double.IsFinite(cosine) || cosine < 0.999999)
                    {
                        disagreeOrInvalid = true;
                        break;
                    }
                }
            }

            if (disagreeOrInvalid || !hasFirst)
            {
                unavailable[vertex] = true;
                unavailableCount++;
                unavailableForNormalDisagreement++;
                continue;
            }

            positions[vertex] = new Vector3d(firstEval.Point.X, firstEval.Point.Y, firstEval.Point.Z);
            normals[vertex] = firstEval.Normal;
            if (basePointOffsets is not null)
            {
                double basePointGap = vertexPoint.DistanceTo(firstEval.Point);
                if (double.IsFinite(basePointGap))
                {
                    basePointOffsets.Add(basePointGap);
                }
            }
        }

        if (unavailableCount > 0 || unreferencedVertices > 0)
        {
            string text = "";
            if (unavailableCount > 0)
            {
                text = unavailableCount + " of " + positions.Length +
                     " vertices have no usable original face (" + unavailableForNormalDisagreement +
                     " because incident faces disagree about the normal" +
                     (unavailableForNoCandidateFace > 0
                         ? ", " + unavailableForNoCandidateFace + " because no incident face yielded a " +
                           "usable target: " + unavailableEvaluationRejected + " whose evaluation failed, " +
                           unavailableCorrespondenceRejected + " evaluated somewhere other than this vertex"
                         : "") + ")";
            }

            if (unreferencedVertices > 0)
            {
                text += (text.Length > 0 ? "; " : "") + unreferencedVertices + " of " + positions.Length +
                        " vertices are referenced by no face and are not part of the surface";
            }

            RecordUnavailable(coverage, text + ".");
        }

        if (basePointOffset is not null && basePointOffsets is not null)
        {
            basePointOffset.FallbackVertices = unavailableCount;
            basePointOffset.ResolvedVertices = basePointOffsets.Count;
            (double max, double p95, double mean) = SummarizeBasePointOffsets(basePointOffsets);
            basePointOffset.Max = max;
            basePointOffset.P95 = p95;
            basePointOffset.Mean = mean;
        }

        return new SessionSourceTargets(positions, normals, unavailable);
    }

    /// <summary>
    /// Nearest-rank max/p95/mean over the measured offsets. Empty input gives zeros; the caller decides whether an
    /// empty distribution is reported at all.
    /// </summary>
    internal static (double Max, double P95, double Mean) SummarizeBasePointOffsets(
        IReadOnlyList<double> offsets)
    {
        if (offsets is null || offsets.Count == 0)
        {
            return (0.0, 0.0, 0.0);
        }

        var sorted = new double[offsets.Count];
        double sum = 0.0;
        for (int index = 0; index < offsets.Count; index++)
        {
            sorted[index] = offsets[index];
            sum += sorted[index];
        }

        Array.Sort(sorted);
        int p95Index = (int)Math.Ceiling(0.95 * sorted.Length) - 1;
        if (p95Index < 0)
        {
            p95Index = 0;
        }
        else if (p95Index >= sorted.Length)
        {
            p95Index = sorted.Length - 1;
        }

        return (sorted[sorted.Length - 1], sorted[p95Index], sum / sorted.Length);
    }
}
