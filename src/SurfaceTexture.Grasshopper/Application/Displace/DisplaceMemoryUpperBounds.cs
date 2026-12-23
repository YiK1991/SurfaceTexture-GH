using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Phase 3/4 retained and candidate payload memory upper bounds.</summary>
internal static class DisplaceMemoryUpperBounds
{
    internal static bool TryEstimatePhase3RetainedLiveUpperBytes(W5PassCandidate candidate, out long bytes)
    {
        bytes = 0;
        if (candidate is null)
        {
            return false;
        }

        try
        {
            bool chartRequired = candidate.PlannedChildren.Any(child => child.SourceUv is not null);
            if (!TryEstimateMeshUpperBytes(candidate.BoundMesh, chartRequired, out long currentMeshUpperBytes) ||
                !TryEstimateCandidatePayloadUpper(candidate, out long candidatePayloadUpperBytes))
            {
                return false;
            }

            long decodedAndProcessedFieldBytes = checked((long)candidate.DecodedField.Width *
                candidate.DecodedField.Height * 2L * sizeof(double));
            long candidateMetadataUpperBytes = checked(candidatePayloadUpperBytes - decodedAndProcessedFieldBytes);
            if (candidateMetadataUpperBytes < 0)
            {
                return false;
            }

            long originalSnapshotUpperBytes = 0;
            if (!ReferenceEquals(candidate.OriginalPreparedMesh, candidate.BoundMesh) &&
                !TryEstimateMeshUpperBytes(candidate.OriginalPreparedMesh, chartRequired,
                    out originalSnapshotUpperBytes))
            {
                return false;
            }

            long currentBirthPayloadBytes = candidate.CurrentBirth is null ? 0L :
                checked(((long)candidate.CurrentBirth.OriginalFaceByCurrentFace.Length * sizeof(int)) +
                    ((long)candidate.CurrentBirth.SourceFaceByCurrentFace.Length * sizeof(int)) +
                    ((long)(candidate.CurrentBirth.SourceUvByCurrentVertex?.Length ?? 0) * DisplaceQuality.NativeUvBytesPerVertex) +
                    ((long)candidate.CurrentBirth.OriginalQuadDiagonalCornerByFace.Length * sizeof(int)) +
                    ((long)candidate.CurrentBirth.LambdaFlatByCurrentFaceCorner.Length * sizeof(double)));

            // These retained inputs are co-live with the refined and displaced meshes in phase 3.
            // The decoded/processed PNG fields and IP-04 workspace are already in the structural phase.
            bytes = checked(currentMeshUpperBytes + originalSnapshotUpperBytes + candidateMetadataUpperBytes +
                currentBirthPayloadBytes);
            return true;
        }
        catch (OverflowException)
        {
            bytes = 0;
            return false;
        }
    }

    internal static bool TryEstimatePhase4AdditionalLiveUpperBytes(W5PassCandidate candidate, out long bytes)
    {
        bytes = 0;
        if (candidate?.BoundMesh is null || candidate.OriginalPreparedMesh is null ||
            candidate.Coverage?.InputBinding is not { } inputBinding ||
            candidate.EdgeMarks is null || candidate.InteriorMarks is null ||
            candidate.PlannedChildren is null || candidate.PlannedChildren.Count == 0 ||
            candidate.VertexCountAfter < 0 ||
            candidate.EdgeCountBefore < 0 || candidate.EdgeCountAfter < 0 || candidate.FaceCountAfter < 0 ||
            !inputBinding.Matches(candidate.BoundMesh, candidate.Spatial, candidate.DecodedField,
                candidate.ProcessedField, candidate.Neutral, candidate.Height, candidate.DocumentTolerance,
                candidate.NumericalMargin, candidate.ContentIdentity))
        {
            return false;
        }

        try
        {
            bool chartRequired = candidate.PlannedChildren.Any(child => child.SourceUv is not null);
            if ((candidate.OriginalSourceMap is not null &&
                 candidate.PlannedChildren.Any(child => child.SourceUv is null || child.SourceFaceIndex is null)) ||
                (candidate.OriginalSourceMap is null &&
                 candidate.PlannedChildren.Any(child => child.SourceUv is not null || child.SourceFaceIndex is not null)) ||
                !TryEstimateMeshUpperBytes(candidate.BoundMesh, chartRequired, out long retainedSourceMeshUpperBytes) ||
                !TryEstimateCandidatePayloadUpper(candidate, out long candidatePayloadUpperBytes) ||
                !DisplaceResourceAdmission.TryEstimatePhase1AdditionalLiveUpperBytes(candidate, out long inputSnapshotUpperBytes) ||
                !TryEstimatePhase4RefinementProofUpperBytes(candidate, out long refinementProofUpperBytes))
            {
                return false;
            }

            long originalSourceMeshUpperBytes = 0;
            if (!ReferenceEquals(candidate.OriginalPreparedMesh, candidate.BoundMesh) &&
                !TryEstimateMeshUpperBytes(candidate.OriginalPreparedMesh, chartRequired,
                    out originalSourceMeshUpperBytes))
            {
                return false;
            }

            long currentBirthPayloadBytes = candidate.CurrentBirth is null ? 0L :
                checked(((long)candidate.CurrentBirth.OriginalFaceByCurrentFace.Length * sizeof(int)) +
                    ((long)candidate.CurrentBirth.SourceFaceByCurrentFace.Length * sizeof(int)) +
                    ((long)(candidate.CurrentBirth.SourceUvByCurrentVertex?.Length ?? 0) * DisplaceQuality.NativeUvBytesPerVertex) +
                    ((long)candidate.CurrentBirth.OriginalQuadDiagonalCornerByFace.Length * sizeof(int)) +
                    ((long)candidate.CurrentBirth.LambdaFlatByCurrentFaceCorner.Length * sizeof(double)));

            // The structural Phase 4 term already owns the one final Result Mesh. This residual owns
            // the still-referenced source meshes, complete candidate (including both fields), W3 snapshot,
            // and the birth/lineage arrays returned with the refined result.
            bytes = checked(retainedSourceMeshUpperBytes + originalSourceMeshUpperBytes +
                candidatePayloadUpperBytes + inputSnapshotUpperBytes + refinementProofUpperBytes +
                currentBirthPayloadBytes);
            return true;
        }
        catch (OverflowException)
        {
            bytes = 0;
            return false;
        }
    }

    internal static bool TryEstimatePhase4RefinementProofUpperBytes(W5PassCandidate candidate, out long bytes)
    {
        bytes = 0;
        try
        {
            if (candidate.OriginalSourceMap is null)
            {
                // W5NativeLineage retains the current-face map, FaceCorner source lambdas, edge offsets,
                // and one or two current-edge indices for each original edge.
                long lineageEdgeIndices = checked((long)candidate.EdgeCountBefore + candidate.EdgeMarks.Count);
                long faceLineageBytes = checked((long)candidate.FaceCountAfter *
                    (sizeof(int) + DisplaceQuality.SourceBirthLambdaBytesPerFace));
                bytes = checked(faceLineageBytes +
                    ((long)candidate.EdgeCountBefore + 1L + lineageEdgeIndices) * sizeof(int));
                return true;
            }

            long sourceBirthLambdaBytes = checked((long)candidate.FaceCountAfter * DisplaceQuality.SourceBirthLambdaBytesPerFace);
            long currentFaceRelationBytes = checked((long)candidate.FaceCountAfter * DisplaceQuality.NativeFaceRelationBytesPerFace);
            long sourceFaceRelationBytes = checked((long)candidate.FaceCountAfter * DisplaceQuality.NativeFaceRelationBytesPerFace);
            long sourceUvBytes = checked((long)candidate.VertexCountAfter * DisplaceQuality.NativeUvBytesPerVertex);
            long originalQuadDiagonalBytes = checked((long)candidate.OriginalPreparedMesh.Faces.Count *
                DisplaceQuality.NativeFaceRelationBytesPerFace);
            bytes = checked(sourceBirthLambdaBytes + currentFaceRelationBytes + sourceFaceRelationBytes +
                sourceUvBytes + originalQuadDiagonalBytes);
            return true;
        }
        catch (OverflowException)
        {
            bytes = 0;
            return false;
        }
    }

    internal static bool TryEstimateMeshUpperBytes(Mesh mesh, bool includeTextureUv, out long bytes)
    {
        bytes = 0;
        if (mesh is null || !mesh.IsValid || !TryGetMeshFaceIndexBytes(mesh, null, out long faceIndexBytes))
        {
            return false;
        }

        try
        {
            long vertices = mesh.Vertices.Count;
            long faces = mesh.Faces.Count;
            long edges = mesh.TopologyEdges.Count;
            long uvBytes = includeTextureUv ? checked(vertices * DisplaceQuality.NativeUvBytesPerVertex) : 0L;
            long faceNormalBytes = checked(faces * DisplaceQuality.NativeFaceNormalBytesPerFace);
            long topologyBytes = checked((vertices + edges + faces) * DisplaceQuality.NativeTopologyIndexBytesPerElement +
                DisplaceQuality.NativeMeshTopologyFixedOverheadBytes);
            bytes = checked((vertices * DisplaceQuality.NativePositionAndNormalBytesPerVertex) + uvBytes + faceNormalBytes +
                faceIndexBytes + topologyBytes);
            return true;
        }
        catch (OverflowException)
        {
            bytes = 0;
            return false;
        }
    }

    internal static bool TryEstimateCandidatePayloadUpper(W5PassCandidate candidate, out long bytes)
    {
        bytes = DisplaceQuality.CandidateMetadataFixedOverheadBytes;
        try
        {
            bytes = checked(bytes + ((long)candidate.DecodedField.Width * candidate.DecodedField.Height *
                2L * sizeof(double)) + StringStorageBytes(candidate.ContentIdentity));

            foreach (DisplaceSpatialFeatureResult.CoverageRow row in candidate.Coverage.CoverageRows)
            {
                bytes = checked(bytes + DisplaceQuality.CoverageRowPayloadUpperBytes + StringStorageBytes(row.W7FacetIdentity) +
                    StringStorageBytes(row.ContentIdentity) + StringStorageBytes(row.State) +
                    StringStorageBytes(row.Reason));
            }

            foreach (DisplaceSpatialFeatureResult.Witness witness in candidate.Coverage.Witnesses)
            {
                bytes = checked(bytes + DisplaceQuality.CoverageWitnessPayloadUpperBytes + StringStorageBytes(witness.W7FacetIdentity) +
                    StringStorageBytes(witness.ProbeIdentity));
            }

            bytes = checked(bytes + ((long)candidate.EdgeMarks.Count * (DisplaceQuality.W5EdgeMarkPayloadUpperBytes + IntPtr.Size)) +
                ((long)candidate.InteriorMarks.Count * (DisplaceQuality.W5InteriorMarkPayloadUpperBytes + IntPtr.Size)) +
                ((long)candidate.PlannedChildren.Count * (DisplaceQuality.W5PlannedChildPayloadUpperBytes + IntPtr.Size)));
            foreach (W5EdgeMark mark in candidate.EdgeMarks)
            {
                bytes = checked(bytes + StringStorageBytes(mark.W7FacetIdentity));
            }

            foreach (W5InteriorMark mark in candidate.InteriorMarks)
            {
                bytes = checked(bytes + StringStorageBytes(mark.W7FacetIdentity));
            }

            foreach (W5PlannedChild child in candidate.PlannedChildren)
            {
                bytes = checked(bytes + (child.SourceUv is null ? 0L : 48L) +
                    StringStorageBytes(child.W7FacetIdentity));
            }

            if (candidate.OriginalSourceMap is { } sourceMap)
            {
                bytes = checked(bytes + ((long)sourceMap.SourceFaceIndexByMeshFace.Count * sizeof(int)) +
                    ((long)sourceMap.SurfaceParameterByMeshVertex.Count * 16L));
            }

            if (candidate.CurrentNativeLineage is { } nativeLineage)
            {
                bytes = checked(bytes +
                    ((long)nativeLineage.OriginalFaceByCurrentFace.Length * sizeof(int)) +
                    ((long)nativeLineage.LambdaFlatByCurrentFaceCorner.Length * sizeof(double)) +
                    ((long)nativeLineage.CurrentTopologyEdgeOffsetsByOriginalTopologyEdge.Length * sizeof(int)) +
                    ((long)nativeLineage.CurrentTopologyEdgeIndicesByOriginalTopologyEdge.Length * sizeof(int)));
            }

            return true;
        }
        catch (OverflowException)
        {
            bytes = 0;
            return false;
        }
    }

    internal static bool TryGetMeshFaceIndexBytes(Mesh mesh, HashSet<int>? excludedFaces, out long bytes)
    {
        bytes = 0;
        try
        {
            for (int faceIndex = 0; faceIndex < mesh.Faces.Count; faceIndex++)
            {
                if (excludedFaces?.Contains(faceIndex) == true)
                {
                    continue;
                }

                MeshFace face = mesh.Faces[faceIndex];
                if (face.IsQuad)
                {
                    bytes = checked(bytes + DisplaceQuality.NativeQuadFaceIndexBytes);
                }
                else if (face.IsTriangle)
                {
                    bytes = checked(bytes + DisplaceQuality.NativeTriangleFaceIndexBytes);
                }
                else
                {
                    return false;
                }
            }

            return true;
        }
        catch (OverflowException)
        {
            bytes = 0;
            return false;
        }
    }

    internal static long StringStorageBytes(string? value) => value is null ? 0L : checked(value.Length * 2L);
}
