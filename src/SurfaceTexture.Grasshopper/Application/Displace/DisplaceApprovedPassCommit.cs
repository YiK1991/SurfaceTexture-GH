using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Face/lineage assembly and post-build verification for an approved refinement pass.</summary>
internal static class DisplaceApprovedPassCommit
{
    internal static bool AssembleAndVerify(
        Mesh workingMesh,
        W5PassCandidate candidate,
        PreparedGeometryItem? sourcePrepared,
        Mesh staging,
        bool[] sourcePlaced,
        int faceBefore,
        int faceAfter,
        Dictionary<W5FacetKey, List<W5PlannedChild>> childrenByFacet,
        int[] finalParentFace,
        int[] finalOriginalFace,
        string[] finalFacetIdentity,
        int[]? finalSourceFace,
        GeometrySourceSide[]? finalSourceSide,
        double[] finalLambda,
        int[] seedOriginalFaces,
        int[] seedSourceFaces,
        Point2d[]? sourceUv,
        int[] quadDiagonal,
        double[] seedLambda,
        IReadOnlyList<GeometrySourceSide>? sideSource,
        int vertexBefore,
        int vertexAfter,
        int edgeAfter,
        out Mesh? refinedMesh,
        out W5RefinementBirth? birth,
        out W5NativeLineage? nativeLineage,
        out DisplaceRefinementFailure failure,
        out string? failureDetail,
        out string? topologyTrace)
    {
        refinedMesh = null;
        birth = null;
        nativeLineage = null;
        failure = DisplaceRefinementFailure.NativeBuildNotQualified;
        failureDetail = null;
        topologyTrace = null;
            int outputFace = 0;
            for (int inputFace = 0; inputFace < faceBefore; inputFace++)
            {
                if (DisplaceReportingAndFacets.TryGetW7FacetIdentities(workingMesh, inputFace, out string[] inputFacetIdentities) == false)
                {
                    failure = DisplaceRefinementFailure.NativeBuildNotQualified;
                    return false;
                }

                int originalFaceIndex = candidate.CurrentNativeLineage?.OriginalFaceByCurrentFace[inputFace] ??
                    candidate.CurrentBirth?.OriginalFaceByCurrentFace[inputFace] ?? inputFace;
                int? sourceFaceIndex = finalSourceFace is null
                    ? null
                    : seedSourceFaces[inputFace];
                foreach (string identity in inputFacetIdentities)
                {
                    var facetKey = new W5FacetKey(inputFace, identity);
                    if (childrenByFacet.TryGetValue(facetKey, out List<W5PlannedChild>? children))
                    {
                        foreach (W5PlannedChild child in children)
                        {
                            int a = child.VertexTokens[0];
                            int b = child.VertexTokens[1];
                            int c = child.VertexTokens[2];
                            if (staging.Faces.AddFace(a, b, c) < 0)
                            {
                                failure = DisplaceRefinementFailure.NativeBuildNotQualified;
                                return false;
                            }

                            finalOriginalFace[outputFace] = child.OriginalPreparedFace;
                            finalParentFace[outputFace] = inputFace;
                            finalFacetIdentity[outputFace] = identity;
                            if (finalSourceFace is not null)
                            {
                                finalSourceFace[outputFace] = child.SourceFaceIndex!.Value;
                                // keep the null check: a source map with no sides leaves this array null, and the two-argument
                                // metadata constructor exists exactly for that case. Only the range guard is gone, so an out-of-range
                                // index is a real defect. It is not loud: the enclosing catch reports a generic qualification failure.
                                // But it does stop a plausible-but-impossible default side being written and published.
                                if (finalSourceSide is not null)
                                {
                                    finalSourceSide[outputFace] = sideSource![finalOriginalFace[outputFace]];
                                }
                            }

                            for (int corner = 0; corner < 3; corner++)
                            {
                                int destination = ((outputFace * DisplaceQuality.LambdaStride) + corner) * DisplaceQuality.LambdaComponents;
                                for (int component = 0; component < DisplaceQuality.LambdaComponents; component++)
                                {
                                    finalLambda[destination + component] = child.OriginalLambdaFlat[
                                        (corner * DisplaceQuality.LambdaComponents) + component];
                                }
                            }

                            outputFace++;
                        }
                        continue;
                    }

                    if (!DisplaceReportingAndFacets.TryGetW7FacetCorners(workingMesh, inputFace, identity, out int[] corners))
                    {
                        failure = DisplaceRefinementFailure.NativeBuildNotQualified;
                        return false;
                    }

                    if (!DisplaceTopologyChecks.TryResolveUnsubdividedFacetCorners(corners, staging.Vertices.Count,
                            out int cornerA, out int cornerB, out int cornerC) ||
                        staging.Faces.AddFace(cornerA, cornerB, cornerC) < 0)
                    {
                        failure = DisplaceRefinementFailure.NativeBuildNotQualified;
                        return false;
                    }

                    finalOriginalFace[outputFace] = originalFaceIndex;
                    finalParentFace[outputFace] = inputFace;
                    finalFacetIdentity[outputFace] = identity;
                    if (finalSourceFace is not null)
                    {
                        finalSourceFace[outputFace] = sourceFaceIndex!.Value;
                        // keep the null check: a source map with no sides leaves this array null, and the two-argument
                        // metadata constructor exists exactly for that case. Only the range guard is gone, so an out-of-range
                        // index is a real defect. It is not loud: the enclosing catch reports a generic qualification failure.
                            // But it does stop a plausible-but-impossible default side being written and published.
                        if (finalSourceSide is not null)
                        {
                            finalSourceSide[outputFace] = sideSource![finalOriginalFace[outputFace]];
                        }
                    }

                    int[] inputCorners = DisplaceBirthSeeding.FaceCorners(workingMesh.Faces[inputFace]);
                    for (int corner = 0; corner < 3; corner++)
                    {
                        int inputCorner = Array.IndexOf(inputCorners, corners[corner]);
                        if (inputCorner < 0)
                        {
                            failure = DisplaceRefinementFailure.NativeBuildNotQualified;
                            return false;
                        }

                        int sourceOffset = ((inputFace * DisplaceQuality.LambdaStride) + inputCorner) * DisplaceQuality.LambdaComponents;
                        int destination = ((outputFace * DisplaceQuality.LambdaStride) + corner) * DisplaceQuality.LambdaComponents;
                        if (candidate.OriginalSourceMap is not null)
                        {
                            Array.Copy(seedLambda, sourceOffset, finalLambda, destination, DisplaceQuality.LambdaComponents);
                        }
                        else if (candidate.CurrentNativeLineage is not null)
                        {
                            Array.Copy(candidate.CurrentNativeLineage.LambdaFlatByCurrentFaceCorner,
                                sourceOffset, finalLambda, destination, DisplaceQuality.LambdaComponents);
                        }
                        else
                        {
                            finalLambda[destination + inputCorner] = 1.0;
                        }
                    }

                    outputFace++;
                }
            }

            if (outputFace != faceAfter || staging.Vertices.Count != vertexAfter ||
                staging.Faces.Count != faceAfter)
            {
                failure = DisplaceRefinementFailure.NativeBuildNotQualified;
                return false;
            }

            staging.FaceNormals.ComputeFaceNormals();
            staging.Normals.ComputeNormals();
            if (staging.Vertices.Count == vertexAfter && staging.Faces.Count == faceAfter &&
                staging.TopologyEdges.Count != edgeAfter)
            {
                var topologyOwners = new Dictionary<long,
                    List<(long RawEdge, int Face, int EdgeOrdinal, int TopologyA, int TopologyB,
                        int RawA, int RawB)>>();
                (long TopologyEdge, (long RawEdge, int Face, int EdgeOrdinal, int TopologyA,
                    int TopologyB, int RawA, int RawB) First,
                    (long RawEdge, int Face, int EdgeOrdinal, int TopologyA,
                        int TopologyB, int RawA, int RawB) Second)? firstAliasedEdge = null;
                int aliasedTopologyEdgeCount = 0;
                for (int outputIndex = 0; outputIndex < staging.Faces.Count; outputIndex++)
                {
                    MeshFace output = staging.Faces[outputIndex];
                    int[] corners = { output.A, output.B, output.C };
                    for (int edgeOrdinal = 0; edgeOrdinal < 3; edgeOrdinal++)
                    {
                        int rawA = corners[edgeOrdinal];
                        int rawB = corners[(edgeOrdinal + 1) % 3];
                        int topologyA = staging.TopologyVertices.TopologyVertexIndex(rawA);
                        int topologyB = staging.TopologyVertices.TopologyVertexIndex(rawB);
                        if (topologyA < 0 || topologyB < 0 || topologyA == topologyB)
                        {
                            continue;
                        }

                        long topologyKey = TraceEdgeKey(topologyA, topologyB);
                        long rawKey = TraceEdgeKey(rawA, rawB);
                        var owner = (rawKey, outputIndex, edgeOrdinal, topologyA, topologyB, rawA, rawB);
                        if (!topologyOwners.TryGetValue(topologyKey, out var owners))
                        {
                            owners = new List<(long RawEdge, int Face, int EdgeOrdinal, int TopologyA,
                                int TopologyB, int RawA, int RawB)>();
                            topologyOwners.Add(topologyKey, owners);
                        }

                        var prior = owners.FirstOrDefault(item => item.RawEdge != rawKey);
                        if (prior.RawEdge != 0)
                        {
                            if (firstAliasedEdge is null)
                            {
                                firstAliasedEdge = (topologyKey, prior, owner);
                            }
                        }

                        owners.Add(owner);
                    }
                }

                aliasedTopologyEdgeCount = topologyOwners.Values.Count(owners =>
                    owners.Select(owner => owner.RawEdge).Distinct().Skip(1).Any());

                Point2d? SourceUvAt(int token)
                {
                    if (candidate.OriginalSourceMap is null)
                    {
                        return null;
                    }

                    if (token < vertexBefore)
                    {
                        return sourceUv is null ? null : sourceUv[token];
                    }

                    int edgeTokenEnd = vertexBefore + candidate.EdgeMarks.Count;
                    return token < edgeTokenEnd
                        ? candidate.EdgeMarks[token - vertexBefore].SourceUv
                        : candidate.InteriorMarks[token - edgeTokenEnd].SourceUv;
                }

                object OwnerFacts(int faceIndex, int edgeOrdinal, int rawA, int rawB,
                    int topologyA, int topologyB)
                {
                    double[] LambdaAt(int token)
                    {
                        MeshFace face = staging.Faces[faceIndex];
                        int corner = token == face.A ? 0 : token == face.B ? 1 : token == face.C ? 2 : -1;
                        if (corner < 0)
                        {
                            return Array.Empty<double>();
                        }

                        int offset = ((faceIndex * DisplaceQuality.LambdaStride) + corner) * DisplaceQuality.LambdaComponents;
                        return new[] { finalLambda[offset], finalLambda[offset + 1],
                            finalLambda[offset + 2], finalLambda[offset + 3] };
                    }

                    object Endpoint(int token, int topologyVertex)
                    {
                        Point2d? uv = SourceUvAt(token);
                        return new
                        {
                            meshVertex = token,
                            topologyVertex,
                            lambda4 = LambdaAt(token),
                            sourceUv = uv is Point2d value ? new[] { value.X, value.Y } : null
                        };
                    }

                    return new
                    {
                        outputFace = faceIndex,
                        currentFace = finalParentFace[faceIndex],
                        w7Facet = finalFacetIdentity[faceIndex],
                        originalPreparedFace = finalOriginalFace[faceIndex],
                        sourceBrepFace = finalSourceFace is null ? (int?)null : finalSourceFace[faceIndex],
                        nextBirthPass = (candidate.CurrentBirth?.Passes ?? 0) + 1,
                        edgeOrdinal,
                        rawEdge = new[] { rawA, rawB },
                        endpoints = new[] { Endpoint(rawA, topologyA), Endpoint(rawB, topologyB) }
                    };
                }

                object? firstAliasFacts = null;
                if (firstAliasedEdge is { } alias)
                {
                    int edgeIndex = staging.TopologyEdges.GetEdgeIndex(
                        alias.First.TopologyA, alias.First.TopologyB);
                    int[] connectedFaces = edgeIndex >= 0 && edgeIndex < staging.TopologyEdges.Count
                        ? staging.TopologyEdges.GetConnectedFaces(edgeIndex)
                        : Array.Empty<int>();
                    firstAliasFacts = new
                    {
                        topologyVertices = new[] { alias.First.TopologyA, alias.First.TopologyB },
                        topologyEdgeIndex = edgeIndex,
                        connectedOutputFaces = connectedFaces,
                        owners = new[]
                        {
                            OwnerFacts(alias.First.Face, alias.First.EdgeOrdinal, alias.First.RawA,
                                alias.First.RawB, alias.First.TopologyA, alias.First.TopologyB),
                            OwnerFacts(alias.Second.Face, alias.Second.EdgeOrdinal, alias.Second.RawA,
                                alias.Second.RawB, alias.Second.TopologyA, alias.Second.TopologyB)
                        }
                    };
                }

                topologyTrace = JsonSerializer.Serialize(new
                {
                    before = new
                    {
                        meshVertices = workingMesh.Vertices.Count,
                        topologyVertices = workingMesh.TopologyVertices.Count,
                        topologyEdges = workingMesh.TopologyEdges.Count,
                        faces = workingMesh.Faces.Count
                    },
                    plannedAfter = new
                    {
                        meshVertices = vertexAfter,
                        incidenceEdges = edgeAfter,
                        faces = faceAfter
                    },
                    actualAfter = new
                    {
                        meshVertices = staging.Vertices.Count,
                        topologyVertices = staging.TopologyVertices.Count,
                        topologyEdges = staging.TopologyEdges.Count,
                        faces = staging.Faces.Count,
                        isValid = staging.IsValid,
                        isClosed = staging.IsClosed
                    },
                    aliasedTopologyEdgeCount,
                    firstAliasedEdge = firstAliasFacts
                });
            }

            if (!staging.IsValid || staging.Vertices.Count != vertexAfter ||
                staging.Faces.Count != faceAfter || staging.TopologyEdges.Count != edgeAfter)
            {
                failure = DisplaceRefinementFailure.NativeBuildNotQualified;
                return false;
            }

            if (candidate.OriginalSourceMap is not null)
            {
                var finalSourceUv = new Point2d[vertexAfter];
                Array.Copy(sourceUv!, finalSourceUv, vertexBefore);
                for (int index = 0; index < candidate.EdgeMarks.Count; index++)
                {
                    if (candidate.EdgeMarks[index].SourceUv is not Point2d uv ||
                        !double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                    {
                        failure = DisplaceRefinementFailure.SourceBirthNotQualified;
                        return false;
                    }

                    finalSourceUv[vertexBefore + index] = uv;
                }

                for (int index = 0; index < candidate.InteriorMarks.Count; index++)
                {
                    if (candidate.InteriorMarks[index].SourceUv is not Point2d uv ||
                        !double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                    {
                        failure = DisplaceRefinementFailure.SourceBirthNotQualified;
                        return false;
                    }

                    finalSourceUv[vertexBefore + candidate.EdgeMarks.Count + index] = uv;
                }

                birth = new W5RefinementBirth(candidate.OriginalPreparedMesh.Faces.Count, finalOriginalFace,
                    finalSourceFace!, finalSourceUv, quadDiagonal, finalLambda,
                    (candidate.CurrentBirth?.Passes ?? 0) + 1, sourcePlaced, finalSourceSide);
            }
            else
            {
                if (!DisplaceNativeLineageBuilder.TryBuildNativeLineage(candidate.OriginalPreparedMesh, workingMesh, staging,
                        candidate, candidate.CurrentNativeLineage, finalOriginalFace, finalLambda,
                        out nativeLineage))
                {
                    failure = DisplaceRefinementFailure.NativeBuildNotQualified;
                    return false;
                }
            }

            refinedMesh = staging;
            failure = default;
            return true;

        static long TraceEdgeKey(int a, int b)
        {
            int low = Math.Min(a, b);
            int high = Math.Max(a, b);
            return ((long)low << 32) | (uint)high;
        }
    }
}
