using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Native lineage validation across refinement steps.</summary>
internal static class DisplaceNativeLineageValidator
{
    /// <summary>
    /// Plans one immutable next-pass candidate from one exact W3 coverage result. The plan never mutates either
    /// mesh; every affected child is bounded before a candidate can be returned.
    /// </summary>
    internal static bool TryValidateNativeLineage(
        Mesh originalPreparedMesh,
        Mesh currentMesh,
        W5NativeLineage lineage,
        double numericalMargin,
        W5PlanningDiagnostic? diagnostic = null)
    {
        bool Reject(string clause)
        {
            diagnostic?.Record("TryValidateNativeLineage precondition clause failed: " + clause);
            return false;
        }

        bool RejectCheck(string check)
        {
            diagnostic?.Record("TryValidateNativeLineage check failed: " + check);
            return false;
        }

        if (originalPreparedMesh is null)
        {
            return Reject("originalPreparedMesh is null");
        }

        if (currentMesh is null)
        {
            return Reject("currentMesh is null");
        }

        if (lineage is null)
        {
            return Reject("lineage is null");
        }

        if (!originalPreparedMesh.IsValid)
        {
            return Reject("originalPreparedMesh.IsValid is false");
        }

        if (!currentMesh.IsValid)
        {
            return Reject("currentMesh.IsValid is false");
        }

        if (originalPreparedMesh.Faces.Count == 0)
        {
            return Reject("originalPreparedMesh has no faces");
        }

        if (currentMesh.Faces.Count == 0)
        {
            return Reject("currentMesh has no faces");
        }

        if (originalPreparedMesh.Faces.Any(face => !face.IsTriangle && !face.IsQuad))
        {
            return Reject("an original prepared face is neither a triangle nor a quad");
        }

        if (currentMesh.Faces.Any(face => !face.IsTriangle))
        {
            return Reject("a current face is not a triangle");
        }

        if (!double.IsFinite(numericalMargin))
        {
            return Reject("numericalMargin is not finite");
        }

        if (numericalMargin < 0.0)
        {
            return Reject("numericalMargin is negative");
        }

        if (lineage.OriginalFaceCount != originalPreparedMesh.Faces.Count)
        {
            return Reject("lineage.OriginalFaceCount differs from originalPreparedMesh.Faces.Count");
        }

        if (lineage.OriginalFaceByCurrentFace.Length != currentMesh.Faces.Count)
        {
            return Reject(
                "lineage.OriginalFaceByCurrentFace.Length differs from currentMesh.Faces.Count");
        }

        if (lineage.LambdaFlatByCurrentFaceCorner.LongLength !=
            (long)currentMesh.Faces.Count * DisplaceQuality.LambdaStride * DisplaceQuality.LambdaComponents)
        {
            return Reject(
                "lineage.LambdaFlatByCurrentFaceCorner.LongLength differs from currentMesh.Faces.Count * " +
                "LambdaStride * LambdaComponents");
        }

        if (lineage.OriginalTopologyEdgeCount != originalPreparedMesh.TopologyEdges.Count)
        {
            return Reject(
                "lineage.OriginalTopologyEdgeCount differs from originalPreparedMesh.TopologyEdges.Count");
        }

        if (lineage.CurrentTopologyEdgeOffsetsByOriginalTopologyEdge.Length !=
            originalPreparedMesh.TopologyEdges.Count + 1)
        {
            return Reject(
                "lineage.CurrentTopologyEdgeOffsetsByOriginalTopologyEdge.Length differs from " +
                "originalPreparedMesh.TopologyEdges.Count plus one");
        }

        if (lineage.CurrentTopologyEdgeIndicesByOriginalTopologyEdge.Length == 0)
        {
            return Reject("lineage.CurrentTopologyEdgeIndicesByOriginalTopologyEdge is empty");
        }

        if (lineage.Passes <= 0)
        {
            return Reject("lineage.Passes is not greater than zero");
        }

        var representedOriginalFaces = new HashSet<int>();
        var representedOriginalFacets = new Dictionary<int, HashSet<string>>();
        for (int faceIndex = 0; faceIndex < currentMesh.Faces.Count; faceIndex++)
        {
            int originalFaceIndex = lineage.OriginalFaceByCurrentFace[faceIndex];
            if (originalFaceIndex < 0 || originalFaceIndex >= originalPreparedMesh.Faces.Count)
            {
                return RejectCheck(
                    "lineage.OriginalFaceByCurrentFace points outside the original prepared face range");
            }

            representedOriginalFaces.Add(originalFaceIndex);
            MeshFace originalFace = originalPreparedMesh.Faces[originalFaceIndex];
            MeshFace currentFace = currentMesh.Faces[faceIndex];
            int[] currentCorners = { currentFace.A, currentFace.B, currentFace.C };
            for (int corner = 0; corner < 3; corner++)
            {
                int offset = ((faceIndex * DisplaceQuality.LambdaStride) + corner) * DisplaceQuality.LambdaComponents;
                double[] lambda = lineage.LambdaFlatByCurrentFaceCorner.Skip(offset)
                    .Take(DisplaceQuality.LambdaComponents).ToArray();
                Point3d currentPoint = currentMesh.Vertices.Point3dAt(currentCorners[corner]);
                if (!DisplaceReportingAndFacets.TryReconstructFacePoint(originalPreparedMesh, originalFaceIndex, lambda,
                        out Point3d expected) ||
                    !DisplaceNativeLineageBuilder.IsPointWithinWorldMargin(currentPoint, expected, numericalMargin))
                {
                    return RejectCheck(
                        "a current face corner does not reconstruct as its stored barycentric point within the numerical margin");
                }

                if (corner == 0)
                {
                    if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(originalPreparedMesh, originalFaceIndex,
                            out string[] identities))
                    {
                        return RejectCheck("the original face does not expose its W7 facet identities");
                    }

                    string? representedFacet = identities.FirstOrDefault(identity =>
                        Enumerable.Range(0, 3).All(otherCorner =>
                            DisplaceReportingAndFacets.IsLambdaInsideW7Facet(originalPreparedMesh, originalFaceIndex, identity,
                                lineage.LambdaFlatByCurrentFaceCorner.Skip(
                                    ((faceIndex * DisplaceQuality.LambdaStride) + otherCorner) * DisplaceQuality.LambdaComponents)
                                    .Take(DisplaceQuality.LambdaComponents).ToArray())));
                    if (representedFacet is null)
                    {
                        return RejectCheck(
                            "no W7 facet identity of the original face contains all three current corner barycentric points");
                    }

                    if (!representedOriginalFacets.TryGetValue(originalFaceIndex, out HashSet<string>? facets))
                    {
                        facets = new HashSet<string>(StringComparer.Ordinal);
                        representedOriginalFacets.Add(originalFaceIndex, facets);
                    }

                    facets.Add(representedFacet);
                }

            }
        }

        if (representedOriginalFaces.Count != originalPreparedMesh.Faces.Count ||
            Enumerable.Range(0, originalPreparedMesh.Faces.Count).Any(face =>
                !DisplaceReportingAndFacets.TryGetW7FacetIdentities(originalPreparedMesh, face, out string[] identities) ||
                !representedOriginalFacets.TryGetValue(face, out HashSet<string>? represented) ||
                !represented.SetEquals(identities)))
        {
            return RejectCheck(
                "not every original face has its complete W7 facet identity set represented by the current faces");
        }

        int[] offsets = lineage.CurrentTopologyEdgeOffsetsByOriginalTopologyEdge;
        int[] currentEdges = lineage.CurrentTopologyEdgeIndicesByOriginalTopologyEdge;
        if (offsets[0] != 0 || offsets[^1] != currentEdges.Length)
        {
            return RejectCheck(
                "the topology-edge offset table does not start at zero or end at the claimed current edge count");
        }

        var claimedCurrentEdges = new HashSet<int>();
        for (int sourceEdge = 0; sourceEdge < originalPreparedMesh.TopologyEdges.Count; sourceEdge++)
        {
            int startOffset = offsets[sourceEdge];
            int endOffset = offsets[sourceEdge + 1];
            if (startOffset < 0 || endOffset <= startOffset || endOffset > currentEdges.Length)
            {
                return RejectCheck("a topology-edge offset is negative, empty or beyond the claimed current edges");
            }

            Rhino.IndexPair sourceEndpoints = originalPreparedMesh.TopologyEdges.GetTopologyVertices(sourceEdge);
            int sourceStartVertex = DisplaceNativeLineageBuilder.FirstMeshVertex(originalPreparedMesh, sourceEndpoints.I);
            int sourceEndVertex = DisplaceNativeLineageBuilder.FirstMeshVertex(originalPreparedMesh, sourceEndpoints.J);
            if (sourceStartVertex < 0 || sourceEndVertex < 0)
            {
                return RejectCheck("a source topology edge endpoint has no mesh vertex");
            }

            Point3d sourceStart = originalPreparedMesh.Vertices.Point3dAt(sourceStartVertex);
            Point3d sourceEnd = originalPreparedMesh.Vertices.Point3dAt(sourceEndVertex);
            Vector3d sourceDirection = sourceEnd - sourceStart;
            double sourceLengthSquared = sourceDirection.SquareLength;
            if (!DisplaceFacetMetrics.IsFinite(sourceStart) || !DisplaceFacetMetrics.IsFinite(sourceEnd) ||
                !double.IsFinite(sourceLengthSquared) || sourceLengthSquared <= 0.0)
            {
                return RejectCheck(
                    "a source topology edge endpoint or its squared length is not finite and positive");
            }

            int cursorTopologyVertex = -1;
            double previousEndParameter = double.NegativeInfinity;
            for (int position = startOffset; position < endOffset; position++)
            {
                int currentEdge = currentEdges[position];
                if (currentEdge < 0 || currentEdge >= currentMesh.TopologyEdges.Count ||
                    !claimedCurrentEdges.Add(currentEdge))
                {
                    return RejectCheck(
                        "a claimed current topology edge is out of range or already claimed by another source edge");
                }

                Rhino.IndexPair currentEndpoints = currentMesh.TopologyEdges.GetTopologyVertices(currentEdge);
                int firstVertex = DisplaceNativeLineageBuilder.FirstMeshVertex(currentMesh, currentEndpoints.I);
                int secondVertex = DisplaceNativeLineageBuilder.FirstMeshVertex(currentMesh, currentEndpoints.J);
                if (firstVertex < 0 || secondVertex < 0)
                {
                    return RejectCheck("a current topology edge endpoint has no mesh vertex");
                }

                int startTopologyVertex;
                int endTopologyVertex;
                if (position == startOffset)
                {
                    Point3d firstPoint = currentMesh.Vertices.Point3dAt(firstVertex);
                    Point3d secondPoint = currentMesh.Vertices.Point3dAt(secondVertex);
                    bool firstIsStart = firstPoint.DistanceTo(sourceStart) == 0.0;
                    bool secondIsStart = secondPoint.DistanceTo(sourceStart) == 0.0;
                    if (firstIsStart == secondIsStart)
                    {
                        return RejectCheck(
                            "the first current segment does not touch exactly one source edge endpoint");
                    }

                    startTopologyVertex = firstIsStart ? currentEndpoints.I : currentEndpoints.J;
                    endTopologyVertex = firstIsStart ? currentEndpoints.J : currentEndpoints.I;
                }
                else
                {
                    if (currentEndpoints.I == cursorTopologyVertex)
                    {
                        startTopologyVertex = currentEndpoints.I;
                        endTopologyVertex = currentEndpoints.J;
                    }
                    else if (currentEndpoints.J == cursorTopologyVertex)
                    {
                        startTopologyVertex = currentEndpoints.J;
                        endTopologyVertex = currentEndpoints.I;
                    }
                    else
                    {
                        return RejectCheck("a current topology edge does not continue from the previous segment end");
                    }
                }

                Point3d segmentStart = currentMesh.Vertices.Point3dAt(
                    DisplaceNativeLineageBuilder.FirstMeshVertex(currentMesh, startTopologyVertex));
                Point3d segmentEnd = currentMesh.Vertices.Point3dAt(
                    DisplaceNativeLineageBuilder.FirstMeshVertex(currentMesh, endTopologyVertex));
                double startParameter = ((segmentStart - sourceStart) * sourceDirection) / sourceLengthSquared;
                double endParameter = ((segmentEnd - sourceStart) * sourceDirection) / sourceLengthSquared;
                double parameterTolerance = 128.0 * 1.1102230246251565e-16 *
                    (1.0 + Math.Abs(startParameter) + Math.Abs(endParameter));
                Point3d projectedStart = sourceStart + (startParameter * sourceDirection);
                Point3d projectedEnd = sourceStart + (endParameter * sourceDirection);
                if (!DisplaceFacetMetrics.IsFinite(segmentStart) || !DisplaceFacetMetrics.IsFinite(segmentEnd) ||
                    !double.IsFinite(startParameter) || !double.IsFinite(endParameter) ||
                    (position > startOffset &&
                     Math.Abs(startParameter - previousEndParameter) > parameterTolerance) ||
                    endParameter <= startParameter + parameterTolerance ||
                    startParameter < -parameterTolerance || endParameter > 1.0 + parameterTolerance ||
                    segmentStart.DistanceTo(projectedStart) > numericalMargin ||
                    segmentEnd.DistanceTo(projectedEnd) > numericalMargin)
                {
                    return RejectCheck(
                        "a current segment is non-finite, non-monotonic along the source edge, outside its parameter range, or farther from the source chord than the numerical margin");
                }

                previousEndParameter = endParameter;
                cursorTopologyVertex = endTopologyVertex;
            }

            int finalVertex = DisplaceNativeLineageBuilder.FirstMeshVertex(currentMesh, cursorTopologyVertex);
            if (finalVertex < 0 ||
                currentMesh.Vertices.Point3dAt(finalVertex).DistanceTo(sourceEnd) != 0.0)
            {
                return RejectCheck("the current edge chain does not end at the source edge end point");
            }
        }

        return true;
    }
}
