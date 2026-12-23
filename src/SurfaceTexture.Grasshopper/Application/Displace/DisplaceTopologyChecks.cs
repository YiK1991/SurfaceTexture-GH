using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Edge incidence, topology tokens and native topology no-op checks.</summary>
internal static class DisplaceTopologyChecks
{
    internal static bool TryValidateEdgeIncidence(
        Mesh mesh,
        int parentFace,
        int vertexA,
        int vertexB,
        out int[] connectedFaces,
        W5PlanningDiagnostic? diagnostic = null)
    {
        connectedFaces = Array.Empty<int>();
        if (!TryGetTopologyVertexToken(mesh, vertexA, out int sharedA) ||
            !TryGetTopologyVertexToken(mesh, vertexB, out int sharedB))
        {
            diagnostic?.Record($"TryValidateEdgeIncidence topology-token predicate failed: both endpoints need topology tokens; parentFace={parentFace}; edgeMeshVertices=[{vertexA},{vertexB}]");
            return false;
        }

        int topologyA = mesh.TopologyVertices.TopologyVertexIndex(sharedA);
        int topologyB = mesh.TopologyVertices.TopologyVertexIndex(sharedB);
        if (topologyA < 0 || topologyB < 0 || topologyA == topologyB)
        {
            diagnostic?.Record($"TryValidateEdgeIncidence topology-index predicate failed: topologyA >= 0 && topologyB >= 0 && topologyA != topologyB; parentFace={parentFace}; edgeMeshVertices=[{vertexA},{vertexB}]; topologyVertices=[{topologyA},{topologyB}]; sharedMeshTokens=[{sharedA},{sharedB}]; required distinct nonnegative indices");
            return false;
        }

        int edgeIndex = mesh.TopologyEdges.GetEdgeIndex(topologyA, topologyB);
        if (edgeIndex < 0 || edgeIndex >= mesh.TopologyEdges.Count)
        {
            diagnostic?.Record($"TryValidateEdgeIncidence topology-edge-index predicate failed: 0 <= edgeIndex < TopologyEdges.Count; parentFace={parentFace}; edgeMeshVertices=[{vertexA},{vertexB}]; topologyVertices=[{topologyA},{topologyB}]; edgeIndex={edgeIndex}; topologyEdgeCount={mesh.TopologyEdges.Count}; required [0,{mesh.TopologyEdges.Count})");
            return false;
        }

        int[] nativeFaces = mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
        if (nativeFaces is null || nativeFaces.Length is < 1 or > 2 || !nativeFaces.Contains(parentFace))
        {
            diagnostic?.Record($"TryValidateEdgeIncidence native-connected-face predicate failed: nativeFaces != null && 1 <= nativeFaces.Length <= 2 && nativeFaces.Contains(parentFace); parentFace={parentFace}; edgeIndex={edgeIndex}; edgeMeshVertices=[{vertexA},{vertexB}]; topologyVertices=[{topologyA},{topologyB}]; nativeFaces=[{(nativeFaces is null ? "null" : string.Join(",", nativeFaces))}]; adjacentW7Facets=[{DescribeW7Facets(nativeFaces)}]; comparedCount={nativeFaces?.Length ?? -1}; threshold=1..2 and contains parentFace");
            return false;
        }

        var actualFaces = new List<int>();
        var orientation = new Dictionary<int, int>();
        for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
        {
            MeshFace face = mesh.Faces[faceIndex];
            int[] corners = DisplaceBirthSeeding.FaceCorners(face);
            int directed = 0;
            for (int index = 0; index < corners.Length; index++)
            {
                int current = mesh.TopologyVertices.TopologyVertexIndex(corners[index]);
                int next = mesh.TopologyVertices.TopologyVertexIndex(corners[(index + 1) % corners.Length]);
                if (current == topologyA && next == topologyB)
                {
                    if (directed != 0)
                    {
                        diagnostic?.Record($"TryValidateEdgeIncidence duplicate-directed-face-incidence predicate failed: at most one directed occurrence of topology edge per face; parentFace={parentFace}; currentFace={faceIndex}; edgeIndex={edgeIndex}; edgeTopologyVertices=[{topologyA},{topologyB}]; priorDirection={directed}; repeatedDirection=+1; threshold=1 occurrence");
                        return false;
                    }

                    directed = 1;
                }
                else if (current == topologyB && next == topologyA)
                {
                    if (directed != 0)
                    {
                        diagnostic?.Record($"TryValidateEdgeIncidence duplicate-directed-face-incidence predicate failed: at most one directed occurrence of topology edge per face; parentFace={parentFace}; currentFace={faceIndex}; edgeIndex={edgeIndex}; edgeTopologyVertices=[{topologyA},{topologyB}]; priorDirection={directed}; repeatedDirection=-1; threshold=1 occurrence");
                        return false;
                    }

                    directed = -1;
                }
            }

            if (directed != 0)
            {
                actualFaces.Add(faceIndex);
                orientation.Add(faceIndex, directed);
            }
        }

        if (actualFaces.Count != nativeFaces.Length || actualFaces.Except(nativeFaces).Any() ||
            nativeFaces.Except(actualFaces).Any() ||
            (nativeFaces.Length == 2 && orientation[nativeFaces[0]] == orientation[nativeFaces[1]]))
        {
            string orientationValues = string.Join(",", orientation.OrderBy(pair => pair.Key)
                .Select(pair => pair.Key + ":" + pair.Value));
            diagnostic?.Record($"TryValidateEdgeIncidence enumerated/native adjacency predicate failed: actualFaces.Count == nativeFaces.Length && actualFaces.SetEquals(nativeFaces) && (if two faces, orientations differ); parentFace={parentFace}; edgeIndex={edgeIndex}; edgeMeshVertices=[{vertexA},{vertexB}]; topologyVertices=[{topologyA},{topologyB}]; nativeFaces=[{string.Join(",", nativeFaces)}]; adjacentW7Facets=[{DescribeW7Facets(nativeFaces)}]; enumeratedFaces=[{string.Join(",", actualFaces)}]; orientations(face:+1 A->B,-1 B->A)=[{orientationValues}]; comparedCounts={actualFaces.Count}/{nativeFaces.Length}; if 2 faces required orientation product=-1");
            return false;
        }

        connectedFaces = nativeFaces.OrderBy(index => index).ToArray();
        return true;

        string DescribeW7Facets(int[]? faces)
        {
            if (faces is null)
            {
                return "none";
            }

            return string.Join(",", faces.SelectMany(faceIndex =>
            {
                if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(mesh, faceIndex, out string[] identities))
                {
                    return Array.Empty<string>();
                }

                return identities.Where(identity =>
                        DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, faceIndex, identity, out int[] corners) &&
                        FacetHasTopologyEdge(mesh, corners, topologyA, topologyB))
                    .Select(identity => faceIndex + "/" + identity);
            }));
        }
    }

    internal static bool TryGetTopologyVertexToken(Mesh mesh, int meshVertex, out int sharedToken)
    {
        sharedToken = -1;
        if (mesh is null || meshVertex < 0 || meshVertex >= mesh.Vertices.Count)
        {
            return false;
        }

        int topologyVertex = mesh.TopologyVertices.TopologyVertexIndex(meshVertex);
        if (topologyVertex < 0 || topologyVertex >= mesh.TopologyVertices.Count)
        {
            return false;
        }

        sharedToken = DisplaceNativeLineageBuilder.FirstMeshVertex(mesh, topologyVertex);
        return sharedToken >= 0 && sharedToken < mesh.Vertices.Count;
    }

    /// <summary>
    /// The staged corner vertices of an un-subdivided output facet are the facet's own working-Mesh
    /// corners. Coincident corners already share one Rhino topology vertex, so the facet keeps its own
    /// vertex, texture coordinate and source attribution while its topology and the closure of the plan
    /// are unchanged. Replacing them with the first mesh vertex at the shared location hands this face
    /// a neighbour's identity and leaves the facet's own vertices referenced by no face.
    /// </summary>
    /// <param name="ownCorners">The working Mesh's own corner vertices for the facet.</param>
    /// <param name="vertexCount">How many vertices the staged Mesh holds.</param>
    /// <param name="a">The staged vertex index of the first corner.</param>
    /// <param name="b">The staged vertex index of the second corner.</param>
    /// <param name="c">The staged vertex index of the third corner.</param>
    /// <returns>True when the three own corners are staged vertices.</returns>
    internal static bool TryResolveUnsubdividedFacetCorners(
        int[] ownCorners, int vertexCount, out int a, out int b, out int c)
    {
        a = -1;
        b = -1;
        c = -1;
        if (ownCorners is not { Length: 3 })
        {
            return false;
        }

        a = ownCorners[0];
        b = ownCorners[1];
        c = ownCorners[2];
        return a >= 0 && b >= 0 && c >= 0 &&
            a < vertexCount && b < vertexCount && c < vertexCount;
    }

    internal static bool FacetHasTopologyEdge(Mesh mesh, int[] facetCorners, int topologyTokenA, int topologyTokenB)
    {
        if (mesh is null || facetCorners is null || facetCorners.Length != 3 || topologyTokenA == topologyTokenB)
        {
            return false;
        }

        int topologyA = mesh.TopologyVertices.TopologyVertexIndex(topologyTokenA);
        int topologyB = mesh.TopologyVertices.TopologyVertexIndex(topologyTokenB);
        if (topologyA < 0 || topologyB < 0 || topologyA == topologyB)
        {
            return false;
        }

        for (int index = 0; index < facetCorners.Length; index++)
        {
            int current = mesh.TopologyVertices.TopologyVertexIndex(facetCorners[index]);
            int next = mesh.TopologyVertices.TopologyVertexIndex(facetCorners[(index + 1) % facetCorners.Length]);
            if ((current == topologyA && next == topologyB) || (current == topologyB && next == topologyA))
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// W5: the one read-only topology predicate shared by public Readiness and the existing estimator APIs.
    /// admission. It is true only when the current Mesh is valid and its maximum native topology-edge
    /// length is at or below <paramref name="effectiveEdge"/> plus <paramref name="geometryTolerance"/>.
    /// It never Subdivides, duplicates or disposes a Mesh, returns false for invalid/unreadable topology,
    /// non-finite or non-positive inputs, an empty topology-edge set or an overflowed bound, and false
    /// never authorizes a topology mutation.
    /// </summary>
    internal static bool IsNativeTopologyNoOp(Mesh mesh, double effectiveEdge, double geometryTolerance)
    {
        if (mesh is null || !mesh.IsValid ||
            !double.IsFinite(effectiveEdge) || effectiveEdge <= 0.0 ||
            !double.IsFinite(geometryTolerance) || geometryTolerance <= 0.0)
        {
            return false;
        }

        var limit = effectiveEdge + geometryTolerance;
        if (!double.IsFinite(limit))
        {
            return false;
        }

        return DisplaceFacetMetrics.TryMaxSurfaceEdge(mesh, out var maxEdge) && maxEdge <= limit;
    }
}
