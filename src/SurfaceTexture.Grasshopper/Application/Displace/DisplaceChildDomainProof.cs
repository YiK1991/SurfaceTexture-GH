using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Child-domain coverage proof overloads (preserves DisplaceQuality.cs: diagnostic prefix).</summary>
internal static class DisplaceChildDomainProof
{
    /// <summary>
    /// FACET DOMAIN. A statement about how the child triangles partition the parent triangle's barycentric domain.
    /// It is about the subdivision and nothing else, so it stays valid whether the vertices later sit on the parent
    /// facet or on the original surface.
    /// </summary>
    internal static bool TryProveChildDomainCoverage(double[] childLambdaFlat, double coordinateTolerance) =>
        TryProveChildDomainCoverage(childLambdaFlat, coordinateTolerance, null);

    /// <summary>
    /// FACET DOMAIN plus vertex identity: the same partition statement, keyed by vertex tokens so two children
    /// cannot claim the same corner.
    /// </summary>
    internal static bool TryProveChildDomainCoverage(
        double[] childLambdaFlat,
        double coordinateTolerance,
        int[]? vertexTokens,
        W5PlanningDiagnostic? diagnostic = null)
    {
        bool Reject([System.Runtime.CompilerServices.CallerLineNumber] int sourceLine = 0)
        {
            string lambdas = childLambdaFlat is null
                ? "null"
                : string.Join(",", childLambdaFlat.Select(value =>
                    value.ToString("R", System.Globalization.CultureInfo.InvariantCulture)));
            string tokens = vertexTokens is null ? "null" : string.Join(",", vertexTokens);
            diagnostic?.Record($"TryProveChildDomainCoverage predicate failed at DisplaceQuality.cs:{sourceLine}; coordinateTolerance={coordinateTolerance:R}; childLambdaFlat=[{lambdas}]; vertexTokens=[{tokens}]; compare threshold is the predicate on that source line");
            return false;
        }

        if (childLambdaFlat is null || childLambdaFlat.Length == 0 || childLambdaFlat.Length % 9 != 0 ||
            !double.IsFinite(coordinateTolerance) || coordinateTolerance < 0.0 ||
            (vertexTokens is not null && vertexTokens.Length != (childLambdaFlat.Length / 3)))
        {
            return Reject();
        }

        string VertexKey(int child, int corner, int offset)
        {
            if (vertexTokens is not null)
            {
                return "T" + vertexTokens[(child * 3) + corner].ToString(
                    System.Globalization.CultureInfo.InvariantCulture);
            }

            static long Bits(double value) => BitConverter.DoubleToInt64Bits(value == 0.0 ? 0.0 : value);
            return Bits(childLambdaFlat[offset]).ToString("X16", System.Globalization.CultureInfo.InvariantCulture) + ":" +
                Bits(childLambdaFlat[offset + 1]).ToString("X16", System.Globalization.CultureInfo.InvariantCulture) + ":" +
                Bits(childLambdaFlat[offset + 2]).ToString("X16", System.Globalization.CultureInfo.InvariantCulture);
        }

        var edgeCounts = new Dictionary<string, (int Count, int Direction)>();
        var boundaryEdgeKeys = new HashSet<string>();
        var boundarySegments = new List<(double Start, double End)>[3]
        {
            new(), new(), new()
        };
        double totalAreaScale = 0.0;
        int childCount = childLambdaFlat.Length / 9;
        var coordinatesByToken = vertexTokens is null ? null : new Dictionary<int, double[]>();
        for (int child = 0; child < childCount; child++)
        {
            int offset = child * 9;
            double[] a = { childLambdaFlat[offset], childLambdaFlat[offset + 1], childLambdaFlat[offset + 2] };
            double[] b = { childLambdaFlat[offset + 3], childLambdaFlat[offset + 4], childLambdaFlat[offset + 5] };
            double[] c = { childLambdaFlat[offset + 6], childLambdaFlat[offset + 7], childLambdaFlat[offset + 8] };
            foreach (double[] vertex in new[] { a, b, c })
            {
                double sum = vertex[0] + vertex[1] + vertex[2];
                if (!double.IsFinite(vertex[0]) || !double.IsFinite(vertex[1]) || !double.IsFinite(vertex[2]) ||
                    vertex[0] < -coordinateTolerance || vertex[1] < -coordinateTolerance ||
                    vertex[2] < -coordinateTolerance || Math.Abs(sum - 1.0) > coordinateTolerance)
                {
                    return Reject();
                }
            }

            double area = ((b[1] - a[1]) * (c[2] - a[2])) - ((b[2] - a[2]) * (c[1] - a[1]));
            if (!double.IsFinite(area) || area <= coordinateTolerance)
            {
                return Reject();
            }

            totalAreaScale += area;
            string[] keys = { VertexKey(child, 0, offset), VertexKey(child, 1, offset + 3),
                VertexKey(child, 2, offset + 6) };
            double[][] vertices = { a, b, c };
            if (vertexTokens is not null)
            {
                for (int corner = 0; corner < 3; corner++)
                {
                    int token = vertexTokens[(child * 3) + corner];
                    double[] point = vertices[corner];
                    if (token < 0)
                    {
                        return Reject();
                    }

                    if (coordinatesByToken!.TryGetValue(token, out double[]? previousPoint))
                    {
                        if (Math.Abs(point[0] - previousPoint[0]) > coordinateTolerance ||
                            Math.Abs(point[1] - previousPoint[1]) > coordinateTolerance ||
                            Math.Abs(point[2] - previousPoint[2]) > coordinateTolerance)
                        {
                            return Reject();
                        }
                    }
                    else
                    {
                        coordinatesByToken!.Add(token, point);
                    }
                }
            }

            for (int edge = 0; edge < 3; edge++)
            {
                int next = (edge + 1) % 3;
                string first = keys[edge];
                string second = keys[next];
                if (first == second)
                {
                    return Reject();
                }

                bool forward = string.CompareOrdinal(first, second) < 0;
                string edgeKey = forward ? first + "/" + second : second + "/" + first;
                edgeCounts.TryGetValue(edgeKey, out (int Count, int Direction) previous);
                int count = previous.Count + 1;
                int direction = previous.Direction + (forward ? 1 : -1);
                if (count > 2 || (count == 2 && direction != 0))
                {
                    return Reject();
                }

                edgeCounts[edgeKey] = (count, direction);
                int boundarySide = -1;
                for (int side = 0; side < 3; side++)
                {
                    if (Math.Abs(vertices[edge][side]) <= coordinateTolerance &&
                        Math.Abs(vertices[next][side]) <= coordinateTolerance)
                    {
                        boundarySide = side;
                        break;
                    }
                }

                if (boundarySide >= 0)
                {
                    boundaryEdgeKeys.Add(edgeKey);
                    double start = vertices[edge][(boundarySide + 2) % 3];
                    double end = vertices[next][(boundarySide + 2) % 3];
                    if (end - start <= coordinateTolerance)
                    {
                        return Reject();
                    }

                    boundarySegments[boundarySide].Add((start, end));
                }
            }
        }

        double areaTolerance = (4.0 * coordinateTolerance +
            64.0 * 1.1102230246251565e-16) * childCount;
        if (!double.IsFinite(totalAreaScale) || Math.Abs(totalAreaScale - 1.0) > areaTolerance)
        {
            return Reject();
        }

        if (edgeCounts.Any(pair => pair.Value.Count !=
                (boundaryEdgeKeys.Contains(pair.Key) ? 1 : 2)))
        {
            return Reject();
        }

        foreach (List<(double Start, double End)> segments in boundarySegments)
        {
            if (segments.Count == 0)
            {
                return Reject();
            }

            segments.Sort((left, right) => left.Start.CompareTo(right.Start));
            if (Math.Abs(segments[0].Start) > coordinateTolerance)
            {
                return Reject();
            }

            double end = segments[0].End;
            for (int index = 1; index < segments.Count; index++)
            {
                if (Math.Abs(segments[index].Start - end) > coordinateTolerance)
                {
                    return Reject();
                }

                end = segments[index].End;
            }

            if (Math.Abs(end - 1.0) > coordinateTolerance)
            {
                return Reject();
            }
        }

        return true;
    }

    internal static bool TryProveChildDomainCoverage(
        Mesh sourceMesh,
        int faceIndex,
        double[] childLambdaFlat,
        int[] childVertexTokens,
        Point3d[] childWorldVertices,
        double numericalMargin)
    {
        if (sourceMesh is null || faceIndex < 0 || faceIndex >= sourceMesh.Faces.Count ||
            !sourceMesh.Faces[faceIndex].IsTriangle || childLambdaFlat is null ||
            childLambdaFlat.Length == 0 || childLambdaFlat.Length % 9 != 0 ||
            childVertexTokens is null || childVertexTokens.Length != childLambdaFlat.Length / 3 ||
            childWorldVertices is null || childWorldVertices.Length != childVertexTokens.Length ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0)
        {
            return false;
        }

        MeshFace face = sourceMesh.Faces[faceIndex];
        Point3d a = sourceMesh.Vertices.Point3dAt(face.A);
        Point3d b = sourceMesh.Vertices.Point3dAt(face.B);
        Point3d c = sourceMesh.Vertices.Point3dAt(face.C);
        double maximumEdge = Math.Max(a.DistanceTo(b), Math.Max(b.DistanceTo(c), c.DistanceTo(a)));
        double sourceCoordinateMagnitude =
            Math.Max(Math.Max(Math.Abs(a.X), Math.Abs(a.Y)), Math.Abs(a.Z)) +
            Math.Max(Math.Max(Math.Abs(b.X), Math.Abs(b.Y)), Math.Abs(b.Z)) +
            Math.Max(Math.Max(Math.Abs(c.X), Math.Abs(c.Y)), Math.Abs(c.Z));
        double worldRoundingMargin = 64.0 * 1.1102230246251565e-16 *
            (sourceCoordinateMagnitude + maximumEdge);
        if (!DisplaceFacetMetrics.IsFinite(a) || !DisplaceFacetMetrics.IsFinite(b) || !DisplaceFacetMetrics.IsFinite(c) || !double.IsFinite(maximumEdge) ||
            maximumEdge <= 0.0 || !double.IsFinite(worldRoundingMargin))
        {
            return false;
        }

        double coordinateTolerance = Math.Max(64.0 * 1.1102230246251565e-16,
            (numericalMargin + worldRoundingMargin) / (6.0 * maximumEdge));
        var lambdaByToken = new Dictionary<int, double[]>();
        for (int vertex = 0; vertex < childVertexTokens.Length; vertex++)
        {
            int token = childVertexTokens[vertex];
            int offset = vertex * 3;
            double la = childLambdaFlat[offset];
            double lb = childLambdaFlat[offset + 1];
            double lc = childLambdaFlat[offset + 2];
            double sum = la + lb + lc;
            double sumRoundoff = 32.0 * 1.1102230246251565e-16 *
                (Math.Abs(la) + Math.Abs(lb) + Math.Abs(lc));
            if (token < 0 || !double.IsFinite(sum) || Math.Abs(sum - 1.0) > sumRoundoff ||
                !DisplaceFacetMetrics.IsWithinSourceWorldMargin(childWorldVertices[vertex], a, b, c,
                    la, lb, lc, numericalMargin))
            {
                return false;
            }

            if (lambdaByToken.TryGetValue(token, out double[]? previous))
            {
                if (Math.Abs(la - previous[0]) > coordinateTolerance ||
                    Math.Abs(lb - previous[1]) > coordinateTolerance ||
                    Math.Abs(lc - previous[2]) > coordinateTolerance)
                {
                    return false;
                }
            }
            else
            {
                lambdaByToken.Add(token, new[] { la, lb, lc });
            }
        }

        return TryProveChildDomainCoverage(childLambdaFlat, coordinateTolerance, childVertexTokens);
    }

    internal static bool TryProveChildDomainCoverage(
        Mesh originalPreparedMesh,
        int faceIndex,
        W5PlannedChild[] plannedChildren,
        double numericalMargin)
    {
        if (originalPreparedMesh is null || faceIndex < 0 ||
            faceIndex >= originalPreparedMesh.Faces.Count ||
            !originalPreparedMesh.Faces[faceIndex].IsTriangle || plannedChildren is null ||
            plannedChildren.Length == 0 || !double.IsFinite(numericalMargin) || numericalMargin < 0.0)
        {
            return false;
        }

        MeshFace face = originalPreparedMesh.Faces[faceIndex];
        Point3d a = originalPreparedMesh.Vertices.Point3dAt(face.A);
        Point3d b = originalPreparedMesh.Vertices.Point3dAt(face.B);
        Point3d c = originalPreparedMesh.Vertices.Point3dAt(face.C);
        double edgeAB = a.DistanceTo(b);
        double edgeBC = b.DistanceTo(c);
        double edgeCA = c.DistanceTo(a);
        double maximumEdge = Math.Max(edgeAB, Math.Max(edgeBC, edgeCA));
        if (!DisplaceFacetMetrics.IsFinite(a) || !DisplaceFacetMetrics.IsFinite(b) || !DisplaceFacetMetrics.IsFinite(c) || !double.IsFinite(maximumEdge) ||
            maximumEdge <= 0.0)
        {
            return false;
        }

        double coordinateMagnitude = Math.Max(Math.Max(Math.Abs(a.X), Math.Abs(a.Y)), Math.Abs(a.Z)) +
            Math.Max(Math.Max(Math.Abs(b.X), Math.Abs(b.Y)), Math.Abs(b.Z)) +
            Math.Max(Math.Max(Math.Abs(c.X), Math.Abs(c.Y)), Math.Abs(c.Z));
        double worldRoundingMargin = 64.0 * 1.1102230246251565e-16 *
            (coordinateMagnitude + maximumEdge);
        double coordinateTolerance = Math.Max(
            64.0 * 1.1102230246251565e-16,
            (numericalMargin + worldRoundingMargin) / (6.0 * maximumEdge));
        var children = new double[plannedChildren.Length * 9];
        var tokens = new int[plannedChildren.Length * 3];
        var canonicalLambdaByToken = new Dictionary<int, double[]>();
        for (int childIndex = 0; childIndex < plannedChildren.Length; childIndex++)
        {
            W5PlannedChild child = plannedChildren[childIndex];
            if (child is null || child.ParentCurrentFace != faceIndex ||
                child.OriginalPreparedFace != faceIndex || child.W7FacetIdentity != "ABC" ||
                child.WorldVertices.Count != 3 || child.VertexTokens.Count != 3 ||
                child.ParentLambdaFlat.Count != 9 || child.OriginalLambdaFlat.Count != 12 ||
                child.CoverageBound is null ||
                child.CoverageBound.OriginalFaceIndex != faceIndex ||
                child.CoverageBound.W7FacetIdentity != "ABC")
            {
                return false;
            }

            for (int corner = 0; corner < 3; corner++)
            {
                int token = child.VertexTokens[corner];
                if (token < 0)
                {
                    return false;
                }

                var lambda = new double[3];
                double sum = 0.0;
                for (int component = 0; component < 4; component++)
                {
                    double value = child.OriginalLambdaFlat[(corner * 4) + component];
                    if (!double.IsFinite(value) || value < 0.0 ||
                        (component == 3 && value != 0.0))
                    {
                        return false;
                    }

                    if (component < 3)
                    {
                        lambda[component] = value;
                        sum += value;
                    }
                }

                double sumRoundoff = 32.0 * 1.1102230246251565e-16 *
                    (Math.Abs(lambda[0]) + Math.Abs(lambda[1]) + Math.Abs(lambda[2]));
                if (Math.Abs(sum - 1.0) > sumRoundoff ||
                    !DisplaceFacetMetrics.IsWithinSourceWorldMargin(child.WorldVertices[corner], a, b, c,
                        lambda[0], lambda[1], lambda[2], numericalMargin))
                {
                    return false;
                }

                if (canonicalLambdaByToken.TryGetValue(token, out double[]? canonical))
                {
                    if (Math.Abs(lambda[0] - canonical[0]) > coordinateTolerance ||
                        Math.Abs(lambda[1] - canonical[1]) > coordinateTolerance ||
                        Math.Abs(lambda[2] - canonical[2]) > coordinateTolerance)
                    {
                        return false;
                    }

                    lambda = canonical;
                }
                else
                {
                    canonicalLambdaByToken.Add(token, lambda);
                }

                for (int component = 0; component < 3; component++)
                {
                    if (Math.Abs(lambda[component]) <= coordinateTolerance)
                    {
                        lambda[component] = 0.0;
                    }
                }

                sum = lambda[0] + lambda[1] + lambda[2];
                if (!double.IsFinite(sum) || sum <= 0.0)
                {
                    return false;
                }

                for (int component = 0; component < 3; component++)
                {
                    children[(childIndex * 9) + (corner * 3) + component] = lambda[component] / sum;
                }

                tokens[(childIndex * 3) + corner] = token;
            }
        }

        return TryProveChildDomainCoverage(children, coordinateTolerance, tokens);
    }
}
