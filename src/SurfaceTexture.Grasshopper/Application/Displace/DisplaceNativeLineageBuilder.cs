using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Texture UV addition, storage precision qualification and native lineage construction.</summary>
internal static class DisplaceNativeLineageBuilder
{
    internal static bool AddTextureUv(Mesh mesh, Point2d uv)
    {
        if (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y) ||
            Math.Abs(uv.X) > float.MaxValue || Math.Abs(uv.Y) > float.MaxValue)
        {
            return false;
        }

        var stored = new Point2f((float)uv.X, (float)uv.Y);
        if (!DisplaceFacetMetrics.IsFinite(stored) || stored.X != (float)uv.X || stored.Y != (float)uv.Y)
        {
            return false;
        }

        mesh.TextureCoordinates.Add(stored);
        return true;
    }

    internal static bool TryInterpolateTextureUv(Mesh mesh, W5EdgeMark mark, out Point2d uv)
    {
        uv = Point2d.Unset;
        if (mesh.TextureCoordinates.Count != mesh.Vertices.Count ||
            mark.VertexA < 0 || mark.VertexA >= mesh.Vertices.Count ||
            mark.VertexB < 0 || mark.VertexB >= mesh.Vertices.Count ||
            !double.IsFinite(mark.T) || mark.T <= 0.0 || mark.T >= 1.0)
        {
            return false;
        }

        Point2f a = mesh.TextureCoordinates[mark.VertexA];
        Point2f b = mesh.TextureCoordinates[mark.VertexB];
        if (!DisplaceFacetMetrics.IsFinite(a) || !DisplaceFacetMetrics.IsFinite(b))
        {
            return false;
        }

        double u = ((1.0 - mark.T) * a.X) + (mark.T * b.X);
        double v = ((1.0 - mark.T) * a.Y) + (mark.T * b.Y);
        if (!double.IsFinite(u) || !double.IsFinite(v))
        {
            return false;
        }

        uv = new Point2d(u, v);
        return true;
    }

    internal static bool TryInterpolateTextureUv(Mesh mesh, W5InteriorMark mark, out Point2d uv)
    {
        uv = Point2d.Unset;
        if (mesh.TextureCoordinates.Count != mesh.Vertices.Count ||
            mark.ParentCurrentFace < 0 || mark.ParentCurrentFace >= mesh.Faces.Count ||
            mark.ParentLambda.Count != 3)
        {
            return false;
        }

        MeshFace face = mesh.Faces[mark.ParentCurrentFace];
        if (!face.IsTriangle)
        {
            return false;
        }

        int[] corners = { face.A, face.B, face.C };
        double u = 0.0;
        double v = 0.0;
        double sum = 0.0;
        for (int corner = 0; corner < 3; corner++)
        {
            double weight = mark.ParentLambda[corner];
            if (!double.IsFinite(weight) || weight < 0.0)
            {
                return false;
            }

            Point2f source = mesh.TextureCoordinates[corners[corner]];
            if (!DisplaceFacetMetrics.IsFinite(source))
            {
                return false;
            }

            u += weight * source.X;
            v += weight * source.Y;
            sum += weight;
        }

        if (!double.IsFinite(u) || !double.IsFinite(v) || Math.Abs(sum - 1.0) > 1.0e-12)
        {
            return false;
        }

        uv = new Point2d(u, v);
        return true;
    }

    internal static bool IsStoredPointQualified(Mesh mesh, int vertexIndex, Point3d expected, double numericalMargin)
    {
        if (vertexIndex < 0 || vertexIndex >= mesh.Vertices.Count || !DisplaceFacetMetrics.IsFinite(expected) ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0)
        {
            return false;
        }

        Point3d actual = mesh.Vertices.Point3dAt(vertexIndex);
        double allowanceX = numericalMargin + StorageHalfUlp(expected.X, mesh.Vertices.UseDoublePrecisionVertices);
        double allowanceY = numericalMargin + StorageHalfUlp(expected.Y, mesh.Vertices.UseDoublePrecisionVertices);
        double allowanceZ = numericalMargin + StorageHalfUlp(expected.Z, mesh.Vertices.UseDoublePrecisionVertices);
        return DisplaceFacetMetrics.IsFinite(actual) && Math.Abs(actual.X - expected.X) <= allowanceX &&
            Math.Abs(actual.Y - expected.Y) <= allowanceY && Math.Abs(actual.Z - expected.Z) <= allowanceZ &&
            IsPointWithinWorldMargin(actual, expected, numericalMargin);
    }

    internal static bool IsPointWithinWorldMargin(Point3d actual, Point3d expected, double numericalMargin)
    {
        if (!DisplaceFacetMetrics.IsFinite(actual) || !DisplaceFacetMetrics.IsFinite(expected) || !double.IsFinite(numericalMargin) || numericalMargin < 0.0)
        {
            return false;
        }

        double distance = ManagedDistance3d(actual, expected);
        return double.IsFinite(distance) && distance <= numericalMargin;
    }

    internal static double ManagedDistance3d(Point3d a, Point3d b) =>
        Math.Sqrt(ManagedDistance3dSquared(a, b));

    internal static double ManagedDistance3dSquared(Point3d a, Point3d b)
    {
        double dx = b.X - a.X;
        double dy = b.Y - a.Y;
        double dz = b.Z - a.Z;
        return (dx * dx) + (dy * dy) + (dz * dz);
    }

    internal static double StorageHalfUlp(double value, bool doublePrecision)
    {
        if (!double.IsFinite(value))
        {
            return double.PositiveInfinity;
        }

        if (doublePrecision)
        {
            return 16.0 * 2.2204460492503131e-16 * Math.Max(Math.Abs(value), 1.0e-300);
        }

        float stored = (float)value;
        if (!float.IsFinite(stored))
        {
            return double.PositiveInfinity;
        }

        double up = Math.Abs((double)MathF.BitIncrement(stored) - stored);
        double down = Math.Abs((double)stored - MathF.BitDecrement(stored));
        return 0.5 * Math.Max(up, down);
    }

    internal static bool TryBuildNativeLineage(
        Mesh original,
        Mesh previousCurrent,
        Mesh next,
        W5PassCandidate candidate,
        W5NativeLineage? previousLineage,
        int[] originalFaceByCurrentFace,
        double[] lambdaFlatByCurrentFaceCorner,
        out W5NativeLineage? lineage)
    {
        lineage = null;
        if (original is null || previousCurrent is null || next is null || candidate is null ||
            !ReferenceEquals(candidate.OriginalPreparedMesh, original) ||
            !ReferenceEquals(candidate.BoundMesh, previousCurrent) ||
            candidate.CurrentNativeLineage != previousLineage ||
            (previousLineage is null
                ? !ReferenceEquals(original, previousCurrent)
                : !DisplaceNativeLineageValidator.TryValidateNativeLineage(original, previousCurrent, previousLineage,
                    candidate.NumericalMargin)) ||
            !next.IsValid || next.Faces.Count == 0)
        {
            return false;
        }

        var offsets = new int[original.TopologyEdges.Count + 1];
        var indices = new List<int>();
        var marksByTopologyEdge = new Dictionary<long, int>();
        for (int markIndex = 0; markIndex < candidate.EdgeMarks.Count; markIndex++)
        {
            W5EdgeMark mark = candidate.EdgeMarks[markIndex];
            if (!TryCurrentTopologyEdge(previousCurrent, mark.VertexA, mark.VertexB, out int edgeIndex))
            {
                if (!DisplaceSourceEdgeValidation.TryValidateFacetEdgeIncidence(previousCurrent,
                        new W5FacetKey(mark.ParentCurrentFace, mark.W7FacetIdentity),
                        mark.VertexA, mark.VertexB, out W5FacetKey[] connectedFacets) ||
                    connectedFacets.Length != 2 || connectedFacets.Any(key =>
                        key.FaceIndex != mark.ParentCurrentFace))
                {
                    return false;
                }

                // A W7 diagonal is shared by two facets inside one quad, not by an original native topology edge.
                continue;
            }

            Rhino.IndexPair endpoints = previousCurrent.TopologyEdges.GetTopologyVertices(edgeIndex);
            long key = TopologyEdgeKey(endpoints.I, endpoints.J);
            if (!marksByTopologyEdge.TryAdd(key, markIndex))
            {
                return false;
            }
        }

        var emittedEdges = new HashSet<int>();
        bool TryAppendNextSegment(int previousStartVertex, int previousEndVertex)
        {
            if (!TryCurrentTopologyEdge(previousCurrent, previousStartVertex, previousEndVertex,
                    out int previousEdge))
            {
                return false;
            }

            Rhino.IndexPair previousEndpoints = previousCurrent.TopologyEdges.GetTopologyVertices(previousEdge);
            long key = TopologyEdgeKey(previousEndpoints.I, previousEndpoints.J);
            if (marksByTopologyEdge.TryGetValue(key, out int markIndex))
            {
                int midpoint = candidate.VertexCountBefore + markIndex;
                if (!TryCurrentTopologyEdge(next, previousStartVertex, midpoint, out int first) ||
                    !TryCurrentTopologyEdge(next, midpoint, previousEndVertex, out int second) ||
                    !emittedEdges.Add(first) || !emittedEdges.Add(second))
                {
                    return false;
                }

                indices.Add(first);
                indices.Add(second);
                return true;
            }

            if (!TryCurrentTopologyEdge(next, previousStartVertex, previousEndVertex, out int unchanged) ||
                !emittedEdges.Add(unchanged))
            {
                return false;
            }

            indices.Add(unchanged);
            return true;
        }

        for (int edge = 0; edge < original.TopologyEdges.Count; edge++)
        {
            offsets[edge] = indices.Count;
            Rhino.IndexPair originalEndpoints = original.TopologyEdges.GetTopologyVertices(edge);
            int originalStartVertex = FirstMeshVertex(original, originalEndpoints.I);
            int originalEndVertex = FirstMeshVertex(original, originalEndpoints.J);
            if (originalStartVertex < 0 || originalEndVertex < 0)
            {
                return false;
            }

            Point3d originalStart = original.Vertices.Point3dAt(originalStartVertex);
            Point3d originalEnd = original.Vertices.Point3dAt(originalEndVertex);
            if (previousLineage is null)
            {
                if (!TryAppendNextSegment(originalStartVertex, originalEndVertex))
                {
                    return false;
                }
            }
            else
            {
                int start = previousLineage.CurrentTopologyEdgeOffsetsByOriginalTopologyEdge[edge];
                int end = previousLineage.CurrentTopologyEdgeOffsetsByOriginalTopologyEdge[edge + 1];
                int cursorTopologyVertex = -1;
                int[] previousEdges = previousLineage.CurrentTopologyEdgeIndicesByOriginalTopologyEdge;
                if (start < 0 || end <= start || end > previousEdges.Length)
                {
                    return false;
                }

                for (int position = start; position < end; position++)
                {
                    int previousEdge = previousEdges[position];
                    if (previousEdge < 0 || previousEdge >= previousCurrent.TopologyEdges.Count)
                    {
                        return false;
                    }

                    Rhino.IndexPair previousEndpoints = previousCurrent.TopologyEdges
                        .GetTopologyVertices(previousEdge);
                    int startTopologyVertex;
                    int endTopologyVertex;
                    if (position == start)
                    {
                        int firstVertex = FirstMeshVertex(previousCurrent, previousEndpoints.I);
                        int secondVertex = FirstMeshVertex(previousCurrent, previousEndpoints.J);
                        if (firstVertex < 0 || secondVertex < 0)
                        {
                            return false;
                        }

                        bool firstIsStart = previousCurrent.Vertices.Point3dAt(firstVertex)
                            .DistanceTo(originalStart) == 0.0;
                        bool secondIsStart = previousCurrent.Vertices.Point3dAt(secondVertex)
                            .DistanceTo(originalStart) == 0.0;
                        if (firstIsStart == secondIsStart)
                        {
                            return false;
                        }

                        startTopologyVertex = firstIsStart ? previousEndpoints.I : previousEndpoints.J;
                        endTopologyVertex = firstIsStart ? previousEndpoints.J : previousEndpoints.I;
                    }
                    else if (previousEndpoints.I == cursorTopologyVertex)
                    {
                        startTopologyVertex = previousEndpoints.I;
                        endTopologyVertex = previousEndpoints.J;
                    }
                    else if (previousEndpoints.J == cursorTopologyVertex)
                    {
                        startTopologyVertex = previousEndpoints.J;
                        endTopologyVertex = previousEndpoints.I;
                    }
                    else
                    {
                        return false;
                    }

                    int startVertex = FirstMeshVertex(previousCurrent, startTopologyVertex);
                    int endVertex = FirstMeshVertex(previousCurrent, endTopologyVertex);
                    if (startVertex < 0 || endVertex < 0 ||
                        !TryAppendNextSegment(startVertex, endVertex))
                    {
                        return false;
                    }

                    cursorTopologyVertex = endTopologyVertex;
                }

                int finalVertex = FirstMeshVertex(previousCurrent, cursorTopologyVertex);
                if (finalVertex < 0 ||
                    previousCurrent.Vertices.Point3dAt(finalVertex).DistanceTo(originalEnd) != 0.0)
                {
                    return false;
                }
            }
        }

        offsets[original.TopologyEdges.Count] = indices.Count;
        if (indices.Count == 0 || originalFaceByCurrentFace.Length != next.Faces.Count ||
            lambdaFlatByCurrentFaceCorner.Length != checked(next.Faces.Count * DisplaceQuality.LambdaStride * DisplaceQuality.LambdaComponents))
        {
            return false;
        }

        lineage = new W5NativeLineage(original.Faces.Count, originalFaceByCurrentFace, lambdaFlatByCurrentFaceCorner,
            original.TopologyEdges.Count, offsets, indices.ToArray(), (previousLineage?.Passes ?? 0) + 1);
        return DisplaceNativeLineageValidator.TryValidateNativeLineage(original, next, lineage, candidate.NumericalMargin);
    }

    internal static bool TryCurrentTopologyEdge(Mesh mesh, int meshVertexA, int meshVertexB, out int edgeIndex)
    {
        edgeIndex = -1;
        int topologyA = mesh.TopologyVertices.TopologyVertexIndex(meshVertexA);
        int topologyB = mesh.TopologyVertices.TopologyVertexIndex(meshVertexB);
        if (topologyA < 0 || topologyB < 0 || topologyA == topologyB)
        {
            return false;
        }

        edgeIndex = mesh.TopologyEdges.GetEdgeIndex(topologyA, topologyB);
        return edgeIndex >= 0 && edgeIndex < mesh.TopologyEdges.Count;
    }

    internal static int FirstMeshVertex(Mesh mesh, int topologyVertex)
    {
        if (topologyVertex < 0 || topologyVertex >= mesh.TopologyVertices.Count)
        {
            return -1;
        }

        int[] members = mesh.TopologyVertices.MeshVertexIndices(topologyVertex);
        return members is { Length: > 0 } ? members[0] : -1;
    }

    internal static long TopologyEdgeKey(int vertexA, int vertexB)
    {
        int low = Math.Min(vertexA, vertexB);
        int high = Math.Max(vertexA, vertexB);
        return ((long)low << 32) | (uint)high;
    }

    /// <summary>
    /// Validates a refinement birth against the immutable original prepared Mesh and its native source map using
    /// per-<c>(SourceFace, Side)</c> UV domain boundary coverage (§6.4) and native source provenance.
    /// </summary>
    internal static bool TryValidateBirth(
        Mesh originalMesh,
        Mesh currentMesh,
        W5RefinementBirth birth,
        BrepSourceEvaluationMap sourceMap,
        double numericalMargin,
        PreparedGeometryItem? sourcePrepared = null,
        bool requiresSourceProvenance = false,
        W5PlanningDiagnostic? diagnostic = null)
    {
        bool Reject(string clause)
        {
            diagnostic?.Record("TryValidateBirth precondition clause failed: " + clause);
            return false;
        }

        if (originalMesh is null)
        {
            return Reject("originalMesh is null");
        }

        if (currentMesh is null)
        {
            return Reject("currentMesh is null");
        }

        if (birth is null)
        {
            return Reject("birth is null");
        }

        if (sourceMap is null)
        {
            return Reject("sourceMap is null");
        }

        if (!originalMesh.IsValid)
        {
            return Reject("originalMesh.IsValid is false");
        }

        if (!currentMesh.IsValid)
        {
            return Reject("currentMesh.IsValid is false");
        }

        WholeComputeObservationBuilder.TryProjectNativeChartDelegate? tryProjectNativeChart = null;
        WholeComputeObservationBuilder.TryEvaluateNativeDelegate? tryEvaluateNative = null;
        if (sourcePrepared is not null && sourcePrepared.SourceEvaluationMap is { HasEvaluator: true } evalMap)
        {
            tryProjectNativeChart = evalMap.TryProjectNativeChart;
            tryEvaluateNative = (int nativeFaceIndex, GeometrySourceSide side, Point2d chart,
                out GeometrySourceEvaluation evaluation) =>
                evalMap.TryEvaluateNative(sourcePrepared, nativeFaceIndex, side, chart, out evaluation);
        }

        return DisplaceBirthValidator.TryValidateBirthCore(
            ObservationMeshReader.ReadObservationMeshData(originalMesh),
            ObservationMeshReader.ReadObservationMeshData(currentMesh),
            birth,
            sourceMap.SourceFaceIndexByMeshFace,
            sourceMap.SourceSideByMeshFace,
            sourceMap.SurfaceParameterByMeshVertex,
            numericalMargin,
            tryProjectNativeChart,
            tryEvaluateNative,
            requiresSourceProvenance,
            diagnostic,
            allowCollinearBoundaryMerge: false);
    }
}
