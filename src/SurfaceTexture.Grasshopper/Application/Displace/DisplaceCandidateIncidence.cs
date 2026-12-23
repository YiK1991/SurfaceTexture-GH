using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Candidate incidence measurement (preserves DisplaceQuality.cs: diagnostic prefix).</summary>
internal static class DisplaceCandidateIncidence
{
    internal static bool TryMeasureCandidateIncidence(
        Mesh mesh,
        int[] affectedFaces,
        IReadOnlyList<W5PlannedChild> plannedChildren,
        IReadOnlyList<W5EdgeMark> edgeMarks,
        IReadOnlyList<W5InteriorMark> interiorMarks,
        Mesh originalPreparedMesh,
        W5RefinementBirth? currentBirth,
        W5NativeLineage? currentNativeLineage,
        BrepSourceEvaluationMap? sourceMap,
        double numericalMargin,
        out int vertexCountBefore,
        out int edgeCountBefore,
        out int faceCountBefore,
        out int vertexCountAfter,
        out int edgeCountAfter,
        out int faceCountAfter,
        out int sourceCopies,
        W5PlanningDiagnostic? diagnostic = null,
        PreparedGeometryItem? sourcePrepared = null)
    {
        vertexCountBefore = edgeCountBefore = faceCountBefore = 0;
        vertexCountAfter = edgeCountAfter = faceCountAfter = sourceCopies = 0;

        bool Reject([System.Runtime.CompilerServices.CallerLineNumber] int sourceLine = 0)
        {
            string facets = affectedFaces is null
                ? "null"
                : string.Join(",", affectedFaces.Select(faceIndex =>
                {
                    if (mesh is null || faceIndex < 0 || faceIndex >= mesh.Faces.Count ||
                        !DisplaceReportingAndFacets.TryGetW7FacetIdentities(mesh, faceIndex, out string[] identities))
                    {
                        return faceIndex + "/<unavailable>";
                    }

                    return string.Join("|", identities.Select(identity => faceIndex + "/" + identity));
                }));
            string edges = edgeMarks is null
                ? "null"
                : string.Join(";", edgeMarks.Select(mark =>
                {
                    int topologyA = mesh is null || mark.VertexA < 0 || mark.VertexA >= mesh.Vertices.Count
                        ? -1
                        : mesh.TopologyVertices.TopologyVertexIndex(mark.VertexA);
                    int topologyB = mesh is null || mark.VertexB < 0 || mark.VertexB >= mesh.Vertices.Count
                        ? -1
                        : mesh.TopologyVertices.TopologyVertexIndex(mark.VertexB);
                    int edgeIndex = topologyA < 0 || topologyB < 0 || mesh is null
                        ? -1
                        : mesh.TopologyEdges.GetEdgeIndex(topologyA, topologyB);
                    int[] connectedFaces = edgeIndex < 0 || edgeIndex >= (mesh?.TopologyEdges.Count ?? 0)
                        ? Array.Empty<int>()
                        : mesh!.TopologyEdges.GetConnectedFaces(edgeIndex);
                    return FormattableString.Invariant(
                        $"{mark.ParentCurrentFace}/{mark.W7FacetIdentity}:meshVertices=[{mark.VertexA},{mark.VertexB}],topologyVertices=[{topologyA},{topologyB}],edgeIndex={edgeIndex},adjacentFaces=[{string.Join(",", connectedFaces)}],t={mark.T:R}");
                }));
            diagnostic?.Record($"TryMeasureCandidateIncidence predicate failed at DisplaceQuality.cs:{sourceLine}; affectedW7Facets=[{facets}]; edgeFacts=[{edges}]; numericalMargin={numericalMargin:R}; compare threshold is the exact predicate on that source line");
            return false;
        }

        if (mesh is null || originalPreparedMesh is null ||
            (currentBirth is null
                ? currentNativeLineage is null
                    ? !ReferenceEquals(mesh, originalPreparedMesh)
                    : sourceMap is not null ||
                      !DisplaceNativeLineageValidator.TryValidateNativeLineage(originalPreparedMesh, mesh, currentNativeLineage,
                          numericalMargin, diagnostic)
                : currentNativeLineage is not null || sourceMap is null ||
                  !DisplaceBirthSeeding.HasLegacyFacetLineage(originalPreparedMesh, mesh, currentBirth) ||
                  !DisplaceNativeLineageBuilder.TryValidateBirth(originalPreparedMesh, mesh, currentBirth, sourceMap, numericalMargin,
                      sourcePrepared: sourcePrepared, diagnostic: diagnostic)) ||
            affectedFaces is null || affectedFaces.Length == 0 || plannedChildren is null ||
            plannedChildren.Count == 0 || edgeMarks is null || interiorMarks is null ||
            !double.IsFinite(numericalMargin) || numericalMargin < 0.0 ||
            !mesh.IsValid || mesh.Faces.Count == 0 ||
            (sourceMap is not null &&
             (sourceMap.SourceFaceIndexByMeshFace.Count != originalPreparedMesh.Faces.Count ||
              sourceMap.SurfaceParameterByMeshVertex.Count != originalPreparedMesh.Vertices.Count)))
        {
            return Reject();
        }

        vertexCountBefore = mesh.Vertices.Count;
        faceCountBefore = mesh.Faces.Count;
        int newVertexCount = checked(edgeMarks.Count + interiorMarks.Count);
        vertexCountAfter = checked(vertexCountBefore + newVertexCount);
        int incidenceVertexCountBefore = vertexCountBefore;
        int incidenceVertexCountAfter = vertexCountAfter;
        var affected = new HashSet<int>(affectedFaces);
        if (affected.Count != affectedFaces.Length ||
            affected.Any(face => face < 0 || face >= mesh.Faces.Count))
        {
            return Reject();
        }

        var childrenByFacet = new Dictionary<W5FacetKey, List<W5PlannedChild>>();
        var childWorldByToken = new Dictionary<int, Point3d>();
        for (int vertex = 0; vertex < vertexCountBefore; vertex++)
        {
            Point3d point = mesh.Vertices.Point3dAt(vertex);
            if (!DisplaceFacetMetrics.IsFinite(point) || !childWorldByToken.TryAdd(vertex, point))
            {
                return Reject();
            }
        }

        for (int index = 0; index < edgeMarks.Count; index++)
        {
            int token = vertexCountBefore + index;
            Point3d point = edgeMarks[index].SourceMaterialPoint;
            if (!DisplaceFacetMetrics.IsFinite(point) || !childWorldByToken.TryAdd(token, point))
            {
                return Reject();
            }
        }

        for (int index = 0; index < interiorMarks.Count; index++)
        {
            int token = vertexCountBefore + edgeMarks.Count + index;
            Point3d point = interiorMarks[index].SourceMaterialPoint;
            if (!DisplaceFacetMetrics.IsFinite(point) || !childWorldByToken.TryAdd(token, point))
            {
                return Reject();
            }
        }

        var newTokensUsed = new HashSet<int>();
        var sourceUvByCopy = new Dictionary<(int Token, int SourceFace, int OriginalFace), Point2d>();
        foreach (W5PlannedChild child in plannedChildren)
        {
            if (child is null)
            {
                return Reject();
            }

            if (!affected.Contains(child.ParentCurrentFace))
            {
                return Reject();
            }

            int expectedOriginalFace = currentNativeLineage?.OriginalFaceByCurrentFace[child.ParentCurrentFace] ??
                currentBirth?.OriginalFaceByCurrentFace[child.ParentCurrentFace] ?? child.ParentCurrentFace;
            if (child.OriginalPreparedFace != expectedOriginalFace ||
                child.WorldVertices.Count != 3 || child.VertexTokens.Count != 3 ||
                child.ParentLambdaFlat.Count != 9 || child.OriginalLambdaFlat.Count != 12 ||
                child.OriginalPreparedFace < 0 ||
                child.OriginalPreparedFace >= originalPreparedMesh.Faces.Count ||
                !DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, child.ParentCurrentFace, child.W7FacetIdentity, out _) ||
                (sourceMap is null && (child.SourceFaceIndex.HasValue || child.SourceUv is not null)) ||
                (sourceMap is not null &&
                 (!child.SourceFaceIndex.HasValue || child.SourceUv is null || child.SourceUv.Count != 3)))
            {
                return Reject();
            }

            MeshFace originalFace = originalPreparedMesh.Faces[child.OriginalPreparedFace];
            int[] originalCorners = DisplaceBirthSeeding.FaceCorners(originalFace);
            int? expectedSourceFace = sourceMap is null
                ? null
                : sourceMap.SourceFaceIndexByMeshFace[child.OriginalPreparedFace];
            if (expectedSourceFace.HasValue && child.SourceFaceIndex != expectedSourceFace)
            {
                return Reject();
            }

            var tokenTriangle = new int[3];
            var originalLambdas = new double[3][];
            for (int corner = 0; corner < 3; corner++)
            {
                int token = child.VertexTokens[corner];
                if (tokenTriangle.Take(corner).Contains(token) ||
                    !childWorldByToken.TryGetValue(token, out Point3d expectedWorld))
                {
                    return Reject();
                }

                Point3d world = child.WorldVertices[corner];
                if (!DisplaceFacetMetrics.IsFinite(world) || world.X != expectedWorld.X || world.Y != expectedWorld.Y ||
                    world.Z != expectedWorld.Z)
                {
                    return Reject();
                }

                tokenTriangle[corner] = token;
                if (token >= vertexCountBefore)
                {
                    newTokensUsed.Add(token);
                }

                double lambdaSum = 0.0;
                originalLambdas[corner] = new double[DisplaceQuality.LambdaComponents];
                for (int component = 0; component < 4; component++)
                {
                    double value = child.OriginalLambdaFlat[(corner * 4) + component];
                    if (!double.IsFinite(value) || value < 0.0)
                    {
                        return Reject();
                    }

                    lambdaSum += value;
                    originalLambdas[corner][component] = value;
                }

                // The coordinate claim belongs to the build: a planned child that this pass has not created yet has
                // no world position to compare, and the barycentric sum above is what the plan itself can prove.
                bool vertexExists = token >= 0 && token < mesh.Vertices.Count;
                bool coordinateProven = true;
                if (vertexExists && !DisplaceReportingAndFacets.IsSourcePlacedVertex(currentBirth, token))
                {
                    coordinateProven =
                        DisplaceReportingAndFacets.TryReconstructFacePoint(originalPreparedMesh, child.OriginalPreparedFace,
                            originalLambdas[corner], out Point3d mapped) &&
                        DisplaceNativeLineageBuilder.IsPointWithinWorldMargin(world, mapped, numericalMargin);
                }

                if (Math.Abs(lambdaSum - 1.0) > 1.0e-12 || !coordinateProven)
                {
                    return Reject();
                }

                if (sourceMap is not null)
                {
                    Point2d uv = child.SourceUv![corner];
                    if (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                    {
                        return Reject();
                    }

                    double expectedU = 0.0;
                    double expectedV = 0.0;
                    for (int sourceCorner = 0; sourceCorner < originalCorners.Length; sourceCorner++)
                    {
                        Point2d sourceUv = sourceMap.SurfaceParameterByMeshVertex[originalCorners[sourceCorner]];
                        double lambda = child.OriginalLambdaFlat[(corner * 4) + sourceCorner];
                        expectedU += lambda * sourceUv.X;
                        expectedV += lambda * sourceUv.Y;
                    }

                    double uvToleranceU = 64.0 * 1.1102230246251565e-16 *
                        (1.0 + Math.Abs(uv.X) + Math.Abs(expectedU));
                    double uvToleranceV = 64.0 * 1.1102230246251565e-16 *
                        (1.0 + Math.Abs(uv.Y) + Math.Abs(expectedV));
                    if (!double.IsFinite(expectedU) || !double.IsFinite(expectedV) ||
                        Math.Abs(uv.X - expectedU) > uvToleranceU ||
                        Math.Abs(uv.Y - expectedV) > uvToleranceV)
                    {
                        return Reject();
                    }

                    if (token >= vertexCountBefore)
                    {
                        var sourceCopyKey = (token, child.SourceFaceIndex!.Value,
                            child.OriginalPreparedFace);
                        if (sourceUvByCopy.TryGetValue(sourceCopyKey, out Point2d previousUv))
                        {
                            double sourceCopyToleranceU = 64.0 * 1.1102230246251565e-16 *
                                (1.0 + Math.Abs(previousUv.X) + Math.Abs(uv.X));
                            double sourceCopyToleranceV = 64.0 * 1.1102230246251565e-16 *
                                (1.0 + Math.Abs(previousUv.Y) + Math.Abs(uv.Y));
                            if (Math.Abs(previousUv.X - uv.X) > sourceCopyToleranceU ||
                                Math.Abs(previousUv.Y - uv.Y) > sourceCopyToleranceV)
                            {
                                return Reject();
                            }
                        }
                        else
                        {
                            sourceUvByCopy.Add(sourceCopyKey, uv);
                        }
                    }
                }
            }

            if (!DisplaceReportingAndFacets.TryGetCommonW7FacetIdentity(originalPreparedMesh, child.OriginalPreparedFace,
                    originalLambdas, out _))
            {
                return Reject();
            }

            var facetKey = new W5FacetKey(child.ParentCurrentFace, child.W7FacetIdentity);
            if (!childrenByFacet.TryGetValue(facetKey, out List<W5PlannedChild>? faceChildren))
            {
                faceChildren = new List<W5PlannedChild>();
                childrenByFacet.Add(facetKey, faceChildren);
            }

            faceChildren.Add(child);
        }

        var expectedAffectedFacets = new HashSet<W5FacetKey>();
        foreach (int face in affected)
        {
            if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(mesh, face, out string[] identities))
            {
                return Reject();
            }

            foreach (string identity in identities)
            {
                expectedAffectedFacets.Add(new W5FacetKey(face, identity));
            }
        }

        if (!childrenByFacet.Keys.ToHashSet().SetEquals(expectedAffectedFacets) ||
            expectedAffectedFacets.Any(key => childrenByFacet[key].Count == 0) ||
            Enumerable.Range(vertexCountBefore, newVertexCount)
                .Any(token => !newTokensUsed.Contains(token)))
        {
            return Reject();
        }

        foreach (W5FacetKey facetKey in expectedAffectedFacets)
        {
            if (!DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, facetKey.FaceIndex, facetKey.FacetIdentity,
                    out int[] currentFacetCorners))
            {
                return Reject();
            }

            W5PlannedChild[] children = childrenByFacet[facetKey].ToArray();
            var currentLambdaFlat = new double[checked(children.Length * 9)];
            var currentTokens = new int[checked(children.Length * 3)];
            var currentWorld = new Point3d[checked(children.Length * 3)];
            for (int childIndex = 0; childIndex < children.Length; childIndex++)
            {
                for (int corner = 0; corner < 3; corner++)
                {
                    Point3d world = children[childIndex].WorldVertices[corner];
                    int offset = (childIndex * 9) + (corner * 3);
                    currentLambdaFlat[offset] = children[childIndex].ParentLambdaFlat[corner * 3];
                    currentLambdaFlat[offset + 1] = children[childIndex].ParentLambdaFlat[(corner * 3) + 1];
                    currentLambdaFlat[offset + 2] = children[childIndex].ParentLambdaFlat[(corner * 3) + 2];
                    currentTokens[(childIndex * 3) + corner] = children[childIndex].VertexTokens[corner];
                    currentWorld[(childIndex * 3) + corner] = world;
                }
            }

            if (!DisplaceSourceEdgeValidation.TryProveChildDomainCoverage(mesh, facetKey.FaceIndex, facetKey.FacetIdentity,
                    currentLambdaFlat, currentTokens,
                    currentWorld, numericalMargin))
            {
                return Reject();
            }
        }

        bool TryCountEdges(IEnumerable<(int A, int B, int C)> faces,
            out Dictionary<long, (int Count, int Direction)> edges)
        {
            var measuredEdges = new Dictionary<long, (int Count, int Direction)>();
            edges = measuredEdges;
            foreach ((int a, int b, int c) in faces)
            {
                if (a < 0 || b < 0 || c < 0 || a == b || b == c || c == a ||
                    !AddEdge(a, b) || !AddEdge(b, c) || !AddEdge(c, a))
                {
                    return Reject();
                }
            }

            return measuredEdges.Values.All(value => (value.Count is 1 or 2) &&
                (value.Count != 2 || value.Direction == 0));

            bool AddEdge(int a, int b)
            {
                if (!TryIncidenceVertexToken(a, out int ownerA) ||
                    !TryIncidenceVertexToken(b, out int ownerB) || ownerA == ownerB)
                {
                    return Reject();
                }

                long key = EdgeKey(ownerA, ownerB);
                measuredEdges.TryGetValue(key, out (int Count, int Direction) previous);
                int count = previous.Count + 1;
                int direction = previous.Direction + (ownerA < ownerB ? 1 : -1);
                if (count > 2 || (count == 2 && direction != 0))
                {
                    return Reject();
                }

                measuredEdges[key] = (count, direction);
                return true;
            }
        }

        bool TryIncidenceVertexToken(int token, out int ownerToken)
        {
            ownerToken = token;
            if (sourceMap is null || token >= incidenceVertexCountBefore)
            {
                return token >= 0 && token < incidenceVertexCountAfter;
            }

            // A Brep periodic seam keeps per-face source UV branches in the four-slot lambda and lineage,
            // while Rhino owns coincident physical corners through one existing topology vertex. Use that
            // owner for edge incidence before construction; do not weld the candidate after it is built.
            return DisplaceTopologyChecks.TryGetTopologyVertexToken(mesh, token, out ownerToken);
        }

        static long EdgeKey(int a, int b)
        {
            int low = Math.Min(a, b);
            int high = Math.Max(a, b);
            return ((long)low << 32) | (uint)high;
        }

        var originalFacets = new List<(int A, int B, int C)>();
        for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(mesh, faceIndex, out string[] identities))
            {
                return Reject();
            }

            foreach (string identity in identities)
            {
                if (!DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, faceIndex, identity, out int[] corners))
                {
                    return Reject();
                }

                int a = corners[0];
                int b = corners[1];
                int c = corners[2];
                if (sourceMap is not null &&
                    (!DisplaceTopologyChecks.TryGetTopologyVertexToken(mesh, corners[0], out a) ||
                     !DisplaceTopologyChecks.TryGetTopologyVertexToken(mesh, corners[1], out b) ||
                     !DisplaceTopologyChecks.TryGetTopologyVertexToken(mesh, corners[2], out c)))
                {
                    return Reject();
                }

                originalFacets.Add(sourceMap is null
                    ? (corners[0], corners[1], corners[2])
                    : (a, b, c));
            }
        }

        if (!TryCountEdges(originalFacets, out Dictionary<long, (int Count, int Direction)> beforeEdges))
        {
            return Reject();
        }

        edgeCountBefore = mesh.TopologyEdges.Count;
        var outputFaces = new List<(int A, int B, int C)>();
        for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(mesh, faceIndex, out string[] identities))
            {
                return Reject();
            }

            if (affected.Contains(faceIndex))
            {
                foreach (string identity in identities.OrderBy(value => value, StringComparer.Ordinal))
                {
                    foreach (W5PlannedChild child in childrenByFacet[new W5FacetKey(faceIndex, identity)])
                    {
                        outputFaces.Add((child.VertexTokens[0], child.VertexTokens[1], child.VertexTokens[2]));
                    }
                }
            }
            else
            {
                foreach (string identity in identities)
                {
                    if (!DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, faceIndex, identity, out int[] corners))
                    {
                        return Reject();
                    }

                    int a = corners[0];
                    int b = corners[1];
                    int c = corners[2];
                    if (sourceMap is not null &&
                        (!DisplaceTopologyChecks.TryGetTopologyVertexToken(mesh, corners[0], out a) ||
                         !DisplaceTopologyChecks.TryGetTopologyVertexToken(mesh, corners[1], out b) ||
                         !DisplaceTopologyChecks.TryGetTopologyVertexToken(mesh, corners[2], out c)))
                    {
                        return Reject();
                    }

                    outputFaces.Add(sourceMap is null
                        ? (corners[0], corners[1], corners[2])
                        : (a, b, c));
                }
            }
        }

        if (!TryCountEdges(outputFaces, out Dictionary<long, (int Count, int Direction)> afterEdges))
        {
            return Reject();
        }

        // Edge counts alone allow a one-sided shared-edge split against an unchanged neighbor.
        var expectedBoundaryEdges = new HashSet<long>(
            beforeEdges.Where(pair => pair.Value.Count == 1).Select(pair => pair.Key));
        var markedOriginalEdges = new HashSet<long>();
        for (int index = 0; index < edgeMarks.Count; index++)
        {
            W5EdgeMark edgeMark = edgeMarks[index];
            if (edgeMark.VertexA < 0 || edgeMark.VertexA >= vertexCountBefore ||
                edgeMark.VertexB < 0 || edgeMark.VertexB >= vertexCountBefore ||
                edgeMark.VertexA == edgeMark.VertexB)
            {
                return Reject();
            }

            if (!TryIncidenceVertexToken(edgeMark.VertexA, out int ownerA) ||
                !TryIncidenceVertexToken(edgeMark.VertexB, out int ownerB) || ownerA == ownerB)
            {
                return Reject();
            }

            long originalEdge = EdgeKey(ownerA, ownerB);
            if (!markedOriginalEdges.Add(originalEdge) ||
                !beforeEdges.TryGetValue(originalEdge, out (int Count, int Direction) originalUse) ||
                originalUse.Count is not (1 or 2) || afterEdges.ContainsKey(originalEdge))
            {
                return Reject();
            }

            int markedToken = vertexCountBefore + index;
            long firstSegment = EdgeKey(ownerA, markedToken);
            long secondSegment = EdgeKey(markedToken, ownerB);
            if (!afterEdges.TryGetValue(firstSegment, out (int Count, int Direction) firstUse) ||
                firstUse.Count != originalUse.Count ||
                !afterEdges.TryGetValue(secondSegment, out (int Count, int Direction) secondUse) ||
                secondUse.Count != originalUse.Count)
            {
                return Reject();
            }

            if (originalUse.Count == 1 &&
                (!expectedBoundaryEdges.Remove(originalEdge) ||
                 !expectedBoundaryEdges.Add(firstSegment) ||
                 !expectedBoundaryEdges.Add(secondSegment)))
            {
                return Reject();
            }
        }

        var actualBoundaryEdges = new HashSet<long>(
            afterEdges.Where(pair => pair.Value.Count == 1).Select(pair => pair.Key));
        if (!actualBoundaryEdges.SetEquals(expectedBoundaryEdges))
        {
            return Reject();
        }

        faceCountAfter = outputFaces.Count;
        edgeCountAfter = afterEdges.Count;
        sourceCopies = sourceMap is null ? 0 : sourceUvByCopy.Count;
        return true;
    }
}
