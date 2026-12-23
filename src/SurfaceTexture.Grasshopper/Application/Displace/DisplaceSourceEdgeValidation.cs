using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Near-zero source-edge lambda snapping and facet edge incidence checks.</summary>
internal static class DisplaceSourceEdgeValidation
{
    internal static bool TrySnapNearZeroSourceEdgeLambda(
        Mesh mesh,
        int faceIndex,
        double[] parentLambda,
        double lambdaTolerance,
        out int edgeOppositeCorner)
    {
        edgeOppositeCorner = -1;
        if (mesh is null || parentLambda is null || parentLambda.Length != 3 ||
            !double.IsFinite(lambdaTolerance) || lambdaTolerance < 0.0 ||
            parentLambda.Any(value => !double.IsFinite(value) || value < -lambdaTolerance))
        {
            return false;
        }

        int[] nearZero = Enumerable.Range(0, 3)
            .Where(index => Math.Abs(parentLambda[index]) <= lambdaTolerance).ToArray();

        if (nearZero.Length == 0)
        {
            return true;
        }

        if (nearZero.Length != 1)
        {
            return false;
        }

        int opposite = nearZero[0];
        int firstCorner = (opposite + 1) % 3;
        int secondCorner = (opposite + 2) % 3;
        if (parentLambda[firstCorner] <= 0.0 || parentLambda[secondCorner] <= 0.0 ||
            faceIndex < 0 || faceIndex >= mesh.Faces.Count || !mesh.Faces[faceIndex].IsTriangle)
        {
            return false;
        }

        MeshFace face = mesh.Faces[faceIndex];
        int[] actualCorners = { face.A, face.B, face.C };
        if (!DisplaceTopologyChecks.TryValidateEdgeIncidence(mesh, faceIndex, actualCorners[firstCorner],
                actualCorners[secondCorner], out _))
        {
            return false;
        }

        parentLambda[opposite] = 0.0;
        edgeOppositeCorner = opposite;
        return true;
    }

    internal static bool TrySnapNearZeroSourceEdgeLambda(
        Mesh mesh,
        int faceIndex,
        string facetIdentity,
        double[] parentLambda,
        double lambdaTolerance,
        out int edgeOppositeCorner,
        W5PlanningDiagnostic? diagnostic = null)
    {
        edgeOppositeCorner = -1;
        if (mesh is null || parentLambda is null || parentLambda.Length != 3 ||
            !double.IsFinite(lambdaTolerance) || lambdaTolerance < 0.0 ||
            parentLambda.Any(value => !double.IsFinite(value) || value < -lambdaTolerance) ||
            !DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, faceIndex, facetIdentity, out int[] facetCorners))
        {
            diagnostic?.Record(FormattableString.Invariant(
                $"TrySnapNearZeroSourceEdgeLambda input predicate failed; facet={faceIndex}/{facetIdentity}; lambda=[{(parentLambda is null ? "null" : string.Join(",", parentLambda.Select(value => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture))))}]; lambdaTolerance={lambdaTolerance:R}; required finite 位 >= -lambdaTolerance and valid W7 facet"));
            return false;
        }

        int[] nearZero = Enumerable.Range(0, 3)
            .Where(index => Math.Abs(parentLambda[index]) <= lambdaTolerance).ToArray();

        string DescribeFacetAdjacency()
        {
            return string.Join(" | ", Enumerable.Range(0, 3).Select(localEdgeIndex =>
            {
                int first = localEdgeIndex;
                int second = (localEdgeIndex + 1) % 3;
                int meshA = facetCorners[first];
                int meshB = facetCorners[second];
                int topologyA = mesh.TopologyVertices.TopologyVertexIndex(meshA);
                int topologyB = mesh.TopologyVertices.TopologyVertexIndex(meshB);
                int edgeIndex = topologyA < 0 || topologyB < 0
                    ? -1
                    : mesh.TopologyEdges.GetEdgeIndex(topologyA, topologyB);
                int[] connectedFaces = edgeIndex < 0 || edgeIndex >= mesh.TopologyEdges.Count
                    ? Array.Empty<int>()
                    : mesh.TopologyEdges.GetConnectedFaces(edgeIndex);
                string adjacentFacets = string.Join(",", connectedFaces.SelectMany(connectedFace =>
                {
                    if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(mesh, connectedFace, out string[] identities))
                    {
                        return Array.Empty<string>();
                    }

                    return identities.Where(identity =>
                            DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, connectedFace, identity, out int[] corners) &&
                            DisplaceTopologyChecks.FacetHasTopologyEdge(mesh, corners, topologyA, topologyB))
                        .Select(identity => connectedFace + "/" + identity);
                }));
                return FormattableString.Invariant(
                    $"localEdge={localEdgeIndex}; topologyEdgeIndex={edgeIndex}; meshVertices=[{meshA},{meshB}]; topologyVertices=[{topologyA},{topologyB}]; connectedFaces=[{string.Join(",", connectedFaces)}]; adjacentFacets=[{adjacentFacets}]");
            }));
        }

        if (nearZero.Length == 0)
        {
            return true;
        }

        if (nearZero.Length != 1)
        {
            diagnostic?.Record(FormattableString.Invariant(
                $"TrySnapNearZeroSourceEdgeLambda near-zero-count predicate failed: count(Abs(位[i]) <= lambdaTolerance) == 1; facet={faceIndex}/{facetIdentity}; nearZeroCorners=[{string.Join(",", nearZero)}]; lambda=[{string.Join(",", parentLambda.Select(value => value.ToString("R", System.Globalization.CultureInfo.InvariantCulture)))}]; lambdaTolerance={lambdaTolerance:R}; required count=1; localEdgeAdjacency=[{DescribeFacetAdjacency()}]"));
            return false;
        }

        int opposite = nearZero[0];
        int firstCorner = (opposite + 1) % 3;
        int secondCorner = (opposite + 2) % 3;
        if (parentLambda[firstCorner] <= 0.0 || parentLambda[secondCorner] <= 0.0 ||
            !TryValidateFacetEdgeIncidence(mesh, new W5FacetKey(faceIndex, facetIdentity),
                facetCorners[firstCorner], facetCorners[secondCorner], out _, diagnostic))
        {
            diagnostic?.Record(FormattableString.Invariant(
                $"TrySnapNearZeroSourceEdgeLambda edge predicate failed: 位[{firstCorner}] > 0 && 位[{secondCorner}] > 0 && valid facet-edge incidence; facet={faceIndex}/{facetIdentity}; endpointCornerIndices=[{firstCorner},{secondCorner}]; endpointMeshVertices=[{facetCorners[firstCorner]},{facetCorners[secondCorner]}]; endpointLambdas=[{parentLambda[firstCorner]:R},{parentLambda[secondCorner]:R}]; required > 0; localEdgeAdjacency=[{DescribeFacetAdjacency()}]"));
            return false;
        }

        parentLambda[opposite] = 0.0;
        edgeOppositeCorner = opposite;
        return true;
    }

    internal static bool TryValidateFacetEdgeIncidence(
        Mesh mesh,
        W5FacetKey facetKey,
        int vertexA,
        int vertexB,
        out W5FacetKey[] connectedFacets,
        W5PlanningDiagnostic? diagnostic = null)
    {
        connectedFacets = Array.Empty<W5FacetKey>();
        if (!DisplaceTopologyChecks.TryGetTopologyVertexToken(mesh, vertexA, out int sharedA))
        {
            diagnostic?.Record($"TryValidateFacetEdgeIncidence topology-token predicate failed: TryGetTopologyVertexToken(mesh, vertexA={vertexA}); facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; edgeMeshVertices=[{vertexA},{vertexB}]; required both endpoints have topology tokens");
            return false;
        }

        if (!DisplaceTopologyChecks.TryGetTopologyVertexToken(mesh, vertexB, out int sharedB))
        {
            diagnostic?.Record($"TryValidateFacetEdgeIncidence topology-token predicate failed: TryGetTopologyVertexToken(mesh, vertexB={vertexB}); facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; edgeMeshVertices=[{vertexA},{vertexB}]; sharedA={sharedA}; required both endpoints have topology tokens");
            return false;
        }

        if (sharedA == sharedB)
        {
            diagnostic?.Record($"TryValidateFacetEdgeIncidence endpoint-identity predicate failed: sharedA != sharedB; facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; edgeMeshVertices=[{vertexA},{vertexB}]; sharedTopologyVertices=[{sharedA},{sharedB}]; required distinct topology vertices");
            return false;
        }

        if (!DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, facetKey.FaceIndex, facetKey.FacetIdentity,
                out int[] parentCorners))
        {
            diagnostic?.Record($"TryValidateFacetEdgeIncidence W7 facet lookup predicate failed: TryGetW7FacetCorners(face={facetKey.FaceIndex}, facet={facetKey.FacetIdentity}); edgeMeshVertices=[{vertexA},{vertexB}]");
            return false;
        }

        if (!DisplaceTopologyChecks.FacetHasTopologyEdge(mesh, parentCorners, sharedA, sharedB))
        {
            diagnostic?.Record($"TryValidateFacetEdgeIncidence parent-edge predicate failed: FacetHasTopologyEdge(parentCorners, {sharedA}, {sharedB}); facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; parentCorners=[{string.Join(",", parentCorners)}]; edgeMeshVertices=[{vertexA},{vertexB}]; edgeTopologyVertices=[{sharedA},{sharedB}]");
            return false;
        }

        var adjacent = new List<W5FacetKey>();
        if (DisplaceReportingAndFacets.TryGetW7FacetIdentities(mesh, facetKey.FaceIndex, out string[] sameFaceFacets))
        {
            foreach (string identity in sameFaceFacets)
            {
                if (DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, facetKey.FaceIndex, identity, out int[] corners) &&
                    DisplaceTopologyChecks.FacetHasTopologyEdge(mesh, corners, sharedA, sharedB))
                {
                    adjacent.Add(new W5FacetKey(facetKey.FaceIndex, identity));
                }
            }
        }
        else
        {
            diagnostic?.Record($"TryValidateFacetEdgeIncidence same-face facet lookup predicate failed: TryGetW7FacetIdentities(face={facetKey.FaceIndex}); facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; edgeTopologyVertices=[{sharedA},{sharedB}]");
            return false;
        }

        if (adjacent.Count == 2 && mesh.Faces[facetKey.FaceIndex].IsQuad)
        {
            if (!adjacent.Contains(facetKey) || sameFaceFacets.Length != 2)
            {
                diagnostic?.Record($"TryValidateFacetEdgeIncidence quad-diagonal predicate failed: adjacent.Contains(currentFacet) && sameFaceFacets.Length == 2; facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; adjacentFacets=[{string.Join(",", adjacent.Select(key => key.FaceIndex + "/" + key.FacetIdentity))}]; sameFaceFacets=[{string.Join(",", sameFaceFacets)}]; edgeTopologyVertices=[{sharedA},{sharedB}]; required two same-quad facets including current facet");
                return false;
            }

            // A W7 diagonal is internal to the physical quad; it joins exactly its two W7 facets.
            connectedFacets = adjacent.OrderBy(key => key.FacetIdentity, StringComparer.Ordinal).ToArray();
            return true;
        }

        if (adjacent.Count != 1 || adjacent[0] != facetKey ||
            !DisplaceTopologyChecks.TryValidateEdgeIncidence(mesh, facetKey.FaceIndex, vertexA, vertexB, out int[] connectedFaces,
                diagnostic))
        {
            diagnostic?.Record($"TryValidateFacetEdgeIncidence physical-edge facet-count predicate failed: adjacent.Count == 1 && adjacent[0] == currentFacet && TryValidateEdgeIncidence(...); facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; adjacentFacets=[{string.Join(",", adjacent.Select(key => key.FaceIndex + "/" + key.FacetIdentity))}]; sameFaceFacets=[{string.Join(",", sameFaceFacets)}]; edgeMeshVertices=[{vertexA},{vertexB}]; edgeTopologyVertices=[{sharedA},{sharedB}]; required exactly current W7 facet before native edge check");
            return false;
        }

        var physicalFacets = new List<W5FacetKey>(2);
        foreach (int faceIndex in connectedFaces)
        {
            if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(mesh, faceIndex, out string[] identities))
            {
                diagnostic?.Record($"TryValidateFacetEdgeIncidence adjacent-face facet lookup predicate failed: TryGetW7FacetIdentities(face={faceIndex}); facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; connectedFaces=[{string.Join(",", connectedFaces)}]; edgeTopologyVertices=[{sharedA},{sharedB}]");
                return false;
            }

            string[] edgeFacets = identities.Where(identity =>
                DisplaceReportingAndFacets.TryGetW7FacetCorners(mesh, faceIndex, identity, out int[] corners) &&
                DisplaceTopologyChecks.FacetHasTopologyEdge(mesh, corners, sharedA, sharedB)).ToArray();
            if (edgeFacets.Length != 1)
            {
                diagnostic?.Record($"TryValidateFacetEdgeIncidence adjacent-face edge-facet-count predicate failed: count(W7 facets containing edge) == 1; facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; adjacentPhysicalFace={faceIndex}; adjacentFacets=[{string.Join(",", edgeFacets.Select(identity => faceIndex + "/" + identity))}]; connectedFaces=[{string.Join(",", connectedFaces)}]; edgeTopologyVertices=[{sharedA},{sharedB}]; comparedCount={edgeFacets.Length}; threshold=1");
                return false;
            }

            physicalFacets.Add(new W5FacetKey(faceIndex, edgeFacets[0]));
        }

        if (physicalFacets.Count is < 1 or > 2 || !physicalFacets.Contains(facetKey))
        {
            diagnostic?.Record($"TryValidateFacetEdgeIncidence physical-facet-count predicate failed: 1 <= physicalFacets.Count <= 2 && physicalFacets.Contains(currentFacet); facet={facetKey.FaceIndex}/{facetKey.FacetIdentity}; adjacentFacets=[{string.Join(",", physicalFacets.Select(key => key.FaceIndex + "/" + key.FacetIdentity))}]; connectedFaces=[{string.Join(",", connectedFaces)}]; edgeTopologyVertices=[{sharedA},{sharedB}]; comparedCount={physicalFacets.Count}; threshold=1..2");
            return false;
        }

        connectedFacets = physicalFacets.OrderBy(key => key.FaceIndex)
            .ThenBy(key => key.FacetIdentity, StringComparer.Ordinal).ToArray();
        return true;
    }

    internal static bool TryProveChildDomainCoverage(
        Mesh sourceMesh,
        int faceIndex,
        string facetIdentity,
        double[] childLambdaFlat,
        int[] childVertexTokens,
        Point3d[] childWorldVertices,
        double numericalMargin,
        W5PlanningDiagnostic? diagnostic = null)
    {
        if (!DisplaceReportingAndFacets.TryGetW7FacetCorners(sourceMesh, faceIndex, facetIdentity, out int[] corners) ||
            childLambdaFlat is null || childLambdaFlat.Length == 0 || childLambdaFlat.Length % 9 != 0 ||
            childVertexTokens is null || childVertexTokens.Length != childLambdaFlat.Length / 3 ||
            childWorldVertices is null || childWorldVertices.Length != childVertexTokens.Length)
        {
            diagnostic?.Record($"TryProveChildDomainCoverage W7 child-shape predicate failed: valid W7 facet and child arrays with lambda count divisible by 9 and token/world counts equal lambda count / 3; facet={faceIndex}/{facetIdentity}; lambdaCount={childLambdaFlat?.Length ?? -1}; tokenCount={childVertexTokens?.Length ?? -1}; worldCount={childWorldVertices?.Length ?? -1}; lambda threshold=multiple of 9");
            return false;
        }

        Point3d a = sourceMesh.Vertices.Point3dAt(corners[0]);
        Point3d b = sourceMesh.Vertices.Point3dAt(corners[1]);
        Point3d c = sourceMesh.Vertices.Point3dAt(corners[2]);
        if (!DisplaceFacetTrial.TryGetChildDomainCoordinateTolerance(a, b, c, numericalMargin,
                out double coordinateTolerance))
        {
            return false;
        }

        var facetLambda = new double[childLambdaFlat.Length];
        for (int vertex = 0; vertex < childVertexTokens.Length; vertex++)
        {
            int offset = vertex * 3;
            double la = childLambdaFlat[offset];
            double lb = childLambdaFlat[offset + 1];
            double lc = childLambdaFlat[offset + 2];
            double sum = la + lb + lc;
            double sumRoundoff = 32.0 * 1.1102230246251565e-16 *
                (Math.Abs(la) + Math.Abs(lb) + Math.Abs(lc));
            if (childVertexTokens[vertex] < 0 || !double.IsFinite(sum) ||
                Math.Abs(sum - 1.0) > sumRoundoff ||
                !DisplaceFacetMetrics.IsWithinSourceWorldMargin(childWorldVertices[vertex], a, b, c,
                    la, lb, lc, numericalMargin))
            {
                diagnostic?.Record(FormattableString.Invariant(
                    $"TryProveChildDomainCoverage child world-coordinate predicate failed: child token has finite source-facet barycentrics with unit sum and IsWithinSourceWorldMargin; facet={faceIndex}/{facetIdentity}; childVertex={vertex}; token={childVertexTokens[vertex]}; lambda=[{la:R},{lb:R},{lc:R}]; world=({childWorldVertices[vertex].X:R},{childWorldVertices[vertex].Y:R},{childWorldVertices[vertex].Z:R}); numericalMargin={numericalMargin:R}"));
                return false;
            }

            facetLambda[offset] = la;
            facetLambda[offset + 1] = lb;
            facetLambda[offset + 2] = lc;
        }

        return DisplaceChildDomainProof.TryProveChildDomainCoverage(facetLambda, coordinateTolerance, childVertexTokens, diagnostic);
    }

    internal static bool TryComposeOriginalLambda(
        double[] currentLambda,
        W5PlanVertex[] parentVertices,
        out double[] originalLambda)
    {
        originalLambda = new double[4];
        if (currentLambda.Length != 3 || parentVertices.Length != 3)
        {
            return false;
        }

        for (int component = 0; component < 4; component++)
        {
            originalLambda[component] =
                (currentLambda[0] * parentVertices[0].OriginalLambda[component]) +
                (currentLambda[1] * parentVertices[1].OriginalLambda[component]) +
                (currentLambda[2] * parentVertices[2].OriginalLambda[component]);
            if (!double.IsFinite(originalLambda[component]))
            {
                return false;
            }
        }

        return true;
    }
}
