using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>W4 candidate resource admission and structural phase upper bounds.</summary>
internal static class DisplaceResourceAdmission
{
    /// <summary>Qualifies the exact read-only W5 candidate against the current W3 input binding and live facts.</summary>
    internal static W4CandidateDecision EvaluateCandidate(
        W5PassCandidate? candidate,
        DisplaceQualityScope scope,
        W4LiveSetFacts? liveSet)
    {
        if (candidate is null)
        {
            return new W4CandidateDecision(W4CandidateState.EstimateNotQualified, "CandidateMissing", null,
                null, null, null, null, null, null, null, null, null, false, null);
        }

        DisplaceSpatialInputBinding? inputBinding = candidate.Coverage?.InputBinding;
        if (inputBinding is null || !inputBinding.Matches(candidate.BoundMesh, candidate.Spatial,
                candidate.DecodedField, candidate.ProcessedField, candidate.Neutral, candidate.Height,
                candidate.DocumentTolerance, candidate.NumericalMargin, candidate.ContentIdentity))
        {
            return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                "StaleOrMismatchedCandidate", candidate, null, null, null, null, null, null, null,
                null, null, false, null);
        }

        if (scope is not DisplaceQualityScope.Whole and not DisplaceQualityScope.Local)
        {
            return new W4CandidateDecision(W4CandidateState.EstimateNotQualified, "ScopeInvalid", candidate,
                null, null, null, null, null, null, null, null, null, false, null);
        }

        if (liveSet is null || !ReferenceEquals(liveSet.Candidate, candidate) || liveSet.Scope != scope)
        {
            return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                "LiveSetFactsMissingOrMismatched", candidate, null, null, null, null, null, null, null,
                null, null, false, null);
        }

        W4LiveSetFacts selectedLiveSet = liveSet;

        long? vertexBefore = null;
        long? edgeBefore = null;
        long? faceBefore = null;
        long? vertexAfter = null;
        long? edgeAfter = null;
        long? faceAfter = null;
        long? sourceCopies = null;
        long? birthLambdaBytes = null;
        int? knownPeakPhase = null;
        long? knownPeakBytes = null;
        long? phase1Bytes = null;
        long? phase2Bytes = null;
        long? phase3Bytes = null;
        long? phase4Bytes = null;
        long? adjustedPeakBytes = null;
        long? currentNativeBytes = null;
        long? nextNativeBytes = null;
        long? candidatePayloadBytes = null;
        long? nativeUvBytes = null;
        long? nativeFaceIndexBytes = null;
        long? nativeTopologyIndexBytes = null;
        long? currentFaceNormalBytes = null;
        long? nextFaceNormalBytes = null;
        long? childToSourceFaceBytes = null;
        long? parentSourceRelationCount = null;
        long? parentSourceRelationBytes = null;
        long? birthSourceUvBytes = null;
        long? birthQuadDiagonalBytes = null;
        long? birthClonePayloadBytes = null;
        double? safetyFactor = selectedLiveSet.SafetyFactor;
        try
        {
            if (candidate.BoundMesh is null || candidate.OriginalPreparedMesh is null ||
                candidate.PlannedChildren is null || candidate.PlannedChildren.Count == 0 ||
                candidate.PlannedChildren.Any(child => child is null) ||
                candidate.EdgeMarks is null || candidate.InteriorMarks is null ||
                candidate.VertexCountBefore < 0 || candidate.EdgeCountBefore < 0 || candidate.FaceCountBefore < 0 ||
                candidate.VertexCountAfter < 0 || candidate.EdgeCountAfter < 0 || candidate.FaceCountAfter < 0 ||
                candidate.SourceCopies < 0)
            {
                return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                    "CandidateTopologyInvalid", candidate, null, null, null, null, null, null, null,
                    null, null, false, null);
            }

            int[] affectedFaces = candidate.PlannedChildren.Select(child => child.ParentCurrentFace)
                .Distinct().OrderBy(face => face).ToArray();
            if (!DisplaceReportingAndFacets.TryGetW7FacetCount(candidate.BoundMesh, out int currentFacetCount))
            {
                return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                    "CandidateFacetCountNotQualified", candidate, null, null, null, null, null, null,
                    null, null, null, false, null);
            }

            long affectedFacetCount = 0;
            foreach (int face in affectedFaces)
            {
                if (!DisplaceReportingAndFacets.TryGetW7FacetIdentities(candidate.BoundMesh, face, out string[] identities))
                {
                    return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                        "CandidateFacetCountNotQualified", candidate, null, null, null, null, null, null,
                        null, null, null, false, null);
                }

                affectedFacetCount = checked(affectedFacetCount + identities.Length);
            }

            long expectedFaceCount = checked((long)currentFacetCount - affectedFacetCount +
                candidate.PlannedChildren.Count);
            long expectedVertexCount = checked((long)candidate.BoundMesh.Vertices.Count +
                candidate.EdgeMarks.Count + candidate.InteriorMarks.Count);
            if (expectedFaceCount < 0 || expectedVertexCount < 0 ||
                expectedFaceCount > int.MaxValue || expectedVertexCount > int.MaxValue)
            {
                return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                    "TopologyCountOverflow", candidate, null, null, null, null, null, null, null,
                    null, null, false, null);
            }

            birthLambdaBytes = checked(expectedFaceCount * DisplaceQuality.SourceBirthLambdaBytesPerFace);
            // The W4 projection runs before the candidate is built, so there is no source evaluation to validate
            // here; the structural incidence check is all it needs. Birth is validated against the surface where
            // the item is in scope.
            if (!DisplaceCandidateIncidence.TryMeasureCandidateIncidence(candidate.BoundMesh, affectedFaces,
                    candidate.PlannedChildren, candidate.EdgeMarks, candidate.InteriorMarks,
                    candidate.OriginalPreparedMesh, candidate.CurrentBirth, candidate.CurrentNativeLineage,
                    candidate.OriginalSourceMap, candidate.NumericalMargin,
                    out int measuredVertexBefore, out int measuredEdgeBefore, out int measuredFaceBefore,
                    out int measuredVertexAfter, out int measuredEdgeAfter, out int measuredFaceAfter,
                    out int measuredSourceCopies))
            {
                return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                    "CandidateIncidenceNotQualified", candidate, null, null, null, null, null, null,
                    null, null, null, false, birthLambdaBytes);
            }

            vertexBefore = measuredVertexBefore;
            edgeBefore = measuredEdgeBefore;
            faceBefore = measuredFaceBefore;
            vertexAfter = measuredVertexAfter;
            edgeAfter = measuredEdgeAfter;
            faceAfter = measuredFaceAfter;
            sourceCopies = measuredSourceCopies;
            if (measuredFaceAfter != expectedFaceCount || measuredVertexAfter != expectedVertexCount ||
                measuredVertexBefore != candidate.VertexCountBefore ||
                measuredEdgeBefore != candidate.EdgeCountBefore || measuredFaceBefore != candidate.FaceCountBefore ||
                measuredVertexAfter != candidate.VertexCountAfter ||
                measuredEdgeAfter != candidate.EdgeCountAfter || measuredFaceAfter != candidate.FaceCountAfter ||
                measuredSourceCopies != candidate.SourceCopies)
            {
                return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                    "CandidateCountMismatch", candidate, vertexBefore, edgeBefore, faceBefore,
                    vertexAfter, edgeAfter, faceAfter, sourceCopies, null, null, false, birthLambdaBytes);
            }

            if (selectedLiveSet.AdditionalPhase1LiveUpperBytes is < 0 ||
                selectedLiveSet.AdditionalPhase2LiveUpperBytes is < 0 ||
                selectedLiveSet.AdditionalPhase3LiveUpperBytes is < 0 ||
                selectedLiveSet.AdditionalPhase4LiveUpperBytes is < 0)
            {
                return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                    "LiveSetFactsInvalid", candidate, vertexBefore, edgeBefore, faceBefore,
                    vertexAfter, edgeAfter, faceAfter, sourceCopies, null, null, false, birthLambdaBytes);
            }

            if (safetyFactor is null)
            {
                return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                    "SafetyFactorNotQualified", candidate, vertexBefore, edgeBefore, faceBefore,
                    vertexAfter, edgeAfter, faceAfter, sourceCopies, null, null, false, birthLambdaBytes);
            }

            if (!double.IsFinite(safetyFactor.Value) || safetyFactor.Value < 1.0)
            {
                return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                    "LiveSetFactsInvalid", candidate, vertexBefore, edgeBefore, faceBefore,
                    vertexAfter, edgeAfter, faceAfter, sourceCopies, null, null, false, birthLambdaBytes);
            }

            if (selectedLiveSet.AdditionalPhase1LiveUpperBytes is null ||
                selectedLiveSet.AdditionalPhase2LiveUpperBytes is null ||
                selectedLiveSet.AdditionalPhase3LiveUpperBytes is null ||
                selectedLiveSet.AdditionalPhase4LiveUpperBytes is null)
            {
                return new W4CandidateDecision(W4CandidateState.EstimateNotQualified,
                    "PhaseUpperNotQualified", candidate, vertexBefore, edgeBefore, faceBefore,
                    vertexAfter, edgeAfter, faceAfter, sourceCopies, null, null, false, birthLambdaBytes);
            }

            if (!TryEstimateStructuralPhaseUpper(candidate, measuredVertexBefore, measuredEdgeBefore,
                    measuredFaceBefore, measuredVertexAfter, measuredEdgeAfter, measuredFaceAfter,
                    birthLambdaBytes.Value, scope, out long structuralPhase1, out long structuralPhase2,
                    out long structuralPhase3, out long structuralPhase4, out long currentMeshUpper,
                    out long nextMeshUpper, out long candidateUpper, out long uvBytes, out long faceIndexBytes,
                    out long topologyIndexBytes, out long currentFaceNormalBytesValue,
                    out long nextFaceNormalBytesValue, out long childToSourceFaceBytesValue,
                    out long parentSourceRelationCountValue, out long parentSourceRelationBytesValue,
                    out long birthSourceUvBytesValue, out long birthQuadDiagonalBytesValue,
                    out long birthClonePayloadBytesValue, out string structuralFailure))
            {
                return new W4CandidateDecision(W4CandidateState.EstimateNotQualified, structuralFailure,
                    candidate, vertexBefore, edgeBefore, faceBefore, vertexAfter, edgeAfter, faceAfter,
                    sourceCopies, null, null, false, birthLambdaBytes);
            }

            currentFaceNormalBytes = currentFaceNormalBytesValue;
            nextFaceNormalBytes = nextFaceNormalBytesValue;
            childToSourceFaceBytes = childToSourceFaceBytesValue;
            parentSourceRelationCount = parentSourceRelationCountValue;
            parentSourceRelationBytes = parentSourceRelationBytesValue;
            birthSourceUvBytes = birthSourceUvBytesValue;
            birthQuadDiagonalBytes = birthQuadDiagonalBytesValue;
            birthClonePayloadBytes = birthClonePayloadBytesValue;

            phase1Bytes = checked(structuralPhase1 + selectedLiveSet.AdditionalPhase1LiveUpperBytes.Value);
            phase2Bytes = checked(structuralPhase2 + selectedLiveSet.AdditionalPhase2LiveUpperBytes.Value);
            phase3Bytes = checked(structuralPhase3 + selectedLiveSet.AdditionalPhase3LiveUpperBytes.Value);
            phase4Bytes = checked(structuralPhase4 + selectedLiveSet.AdditionalPhase4LiveUpperBytes.Value);
            knownPeakBytes = phase1Bytes;
            knownPeakPhase = 1;
            if (phase2Bytes.Value > knownPeakBytes.Value)
            {
                knownPeakBytes = phase2Bytes;
                knownPeakPhase = 2;
            }

            if (phase3Bytes.Value > knownPeakBytes.Value)
            {
                knownPeakBytes = phase3Bytes;
                knownPeakPhase = 3;
            }

            if (phase4Bytes.Value > knownPeakBytes.Value)
            {
                knownPeakBytes = phase4Bytes;
                knownPeakPhase = 4;
            }

            double adjustedBytes = Math.Ceiling(knownPeakBytes.Value * safetyFactor.Value);
            if (!double.IsFinite(adjustedBytes) || adjustedBytes > long.MaxValue)
            {
                throw new OverflowException();
            }

            adjustedPeakBytes = (long)adjustedBytes;
            W4CandidateState state = adjustedPeakBytes.Value > DisplaceQuality.NativeAdmissionHeadroomBytes
                ? W4CandidateState.EstimateNotQualified
                : W4CandidateState.Admitted;
            string reason = adjustedPeakBytes.Value > DisplaceQuality.NativeAdmissionHeadroomBytes
                ? "PeakEnvelopeExceedsHeadroomNotQualified"
                : "WithinStructuralHeadroom";
            currentNativeBytes = currentMeshUpper;
            nextNativeBytes = nextMeshUpper;
            candidatePayloadBytes = candidateUpper;
            nativeUvBytes = uvBytes;
            nativeFaceIndexBytes = faceIndexBytes;
            nativeTopologyIndexBytes = topologyIndexBytes;
            return new W4CandidateDecision(state, reason, candidate, vertexBefore, edgeBefore, faceBefore,
                vertexAfter, edgeAfter, faceAfter, sourceCopies, knownPeakBytes, knownPeakPhase,
                true, birthLambdaBytes, phase1Bytes, phase2Bytes, phase3Bytes, phase4Bytes,
                safetyFactor, adjustedPeakBytes, currentNativeBytes, nextNativeBytes,
                candidatePayloadBytes, nativeUvBytes, nativeFaceIndexBytes, nativeTopologyIndexBytes,
                currentFaceNormalBytes, nextFaceNormalBytes, childToSourceFaceBytes,
                parentSourceRelationCount, parentSourceRelationBytes, birthSourceUvBytes,
                birthQuadDiagonalBytes, birthClonePayloadBytes);
        }
        catch (OverflowException)
        {
            return new W4CandidateDecision(W4CandidateState.EstimateNotQualified, "TopologyOrCostOverflow",
                candidate, vertexBefore, edgeBefore, faceBefore, vertexAfter, edgeAfter, faceAfter,
                sourceCopies, knownPeakBytes, knownPeakPhase, false, birthLambdaBytes,
                phase1Bytes, phase2Bytes, phase3Bytes, phase4Bytes, safetyFactor, adjustedPeakBytes,
                currentNativeBytes, nextNativeBytes, candidatePayloadBytes, nativeUvBytes,
                nativeFaceIndexBytes, nativeTopologyIndexBytes, currentFaceNormalBytes,
                nextFaceNormalBytes, childToSourceFaceBytes, parentSourceRelationCount,
                parentSourceRelationBytes, birthSourceUvBytes, birthQuadDiagonalBytes,
                birthClonePayloadBytes);
        }
    }

    internal static bool TryEstimateStructuralPhaseUpper(
        W5PassCandidate candidate,
        int vertexBefore,
        int edgeBefore,
        int faceBefore,
        int vertexAfter,
        int edgeAfter,
        int faceAfter,
        long birthLambdaBytes,
        DisplaceQualityScope scope,
        out long phase1Bytes,
        out long phase2Bytes,
        out long phase3Bytes,
        out long phase4Bytes,
        out long currentMeshUpperBytes,
        out long nextMeshUpperBytes,
        out long candidatePayloadUpperBytes,
        out long uvBytes,
        out long nextFaceIndexBytes,
        out long nextTopologyIndexBytes,
        out long currentFaceNormalBytes,
        out long nextFaceNormalBytes,
        out long childToSourceFaceBytes,
        out long parentSourceRelationCount,
        out long parentSourceRelationBytes,
        out long birthSourceUvBytes,
        out long birthQuadDiagonalBytes,
        out long birthClonePayloadBytes,
        out string failure)
    {
        phase1Bytes = 0;
        phase2Bytes = 0;
        phase3Bytes = 0;
        phase4Bytes = 0;
        currentMeshUpperBytes = 0;
        nextMeshUpperBytes = 0;
        candidatePayloadUpperBytes = 0;
        uvBytes = 0;
        nextFaceIndexBytes = 0;
        nextTopologyIndexBytes = 0;
        currentFaceNormalBytes = 0;
        nextFaceNormalBytes = 0;
        childToSourceFaceBytes = 0;
        parentSourceRelationCount = 0;
        parentSourceRelationBytes = 0;
        birthSourceUvBytes = 0;
        birthQuadDiagonalBytes = 0;
        birthClonePayloadBytes = 0;
        failure = "StructuralNativeUpperNotQualified";

        // D5a has no defensible Local Region/rim upper until those phase arrays have an owner-bound model.
        if (scope != DisplaceQualityScope.Whole)
        {
            failure = "PhaseUpperNotQualified";
            return false;
        }

        var affectedFaces = new HashSet<int>(candidate.PlannedChildren.Select(child => child.ParentCurrentFace));
        bool chartRequired = candidate.PlannedChildren.Any(child => child.SourceUv is not null);
        if (candidate.OriginalSourceMap is not null &&
            candidate.PlannedChildren.Any(child => child.SourceUv is null || child.SourceFaceIndex is null))
        {
            failure = "CandidateChartNotQualified";
            return false;
        }

        if (candidate.OriginalSourceMap is null &&
            candidate.PlannedChildren.Any(child => child.SourceUv is not null || child.SourceFaceIndex is not null))
        {
            failure = "CandidateChartNotQualified";
            return false;
        }

        if (!DisplaceMemoryUpperBounds.TryGetMeshFaceIndexBytes(candidate.BoundMesh, null, out long currentFaceIndexBytes) ||
            !DisplaceMemoryUpperBounds.TryGetMeshFaceIndexBytes(candidate.BoundMesh, affectedFaces, out long untouchedFaceIndexBytes))
        {
            failure = "NativeFaceTableNotQualified";
            return false;
        }

        long childFaceIndexBytes = checked(candidate.PlannedChildren.Count * DisplaceQuality.NativeTriangleFaceIndexBytes);
        nextFaceIndexBytes = checked(untouchedFaceIndexBytes + childFaceIndexBytes);
        long currentTopologyBytes = checked(((long)vertexBefore + edgeBefore + faceBefore) *
            DisplaceQuality.NativeTopologyIndexBytesPerElement +
            DisplaceQuality.NativeMeshTopologyFixedOverheadBytes);
        nextTopologyIndexBytes = checked(((long)vertexAfter + edgeAfter + faceAfter) *
            DisplaceQuality.NativeTopologyIndexBytesPerElement +
            DisplaceQuality.NativeMeshTopologyFixedOverheadBytes);
        currentFaceNormalBytes = checked((long)faceBefore * DisplaceQuality.NativeFaceNormalBytesPerFace);
        nextFaceNormalBytes = checked((long)faceAfter * DisplaceQuality.NativeFaceNormalBytesPerFace);
        long currentUvBytes = chartRequired ? checked((long)vertexBefore * DisplaceQuality.NativeUvBytesPerVertex) : 0L;
        uvBytes = chartRequired ? checked((long)vertexAfter * DisplaceQuality.NativeUvBytesPerVertex) : 0L;
        childToSourceFaceBytes = checked((long)faceAfter * DisplaceQuality.NativeFaceRelationBytesPerFace);
        // R is one child-to-parent relation, plus the candidate's Brep source-face relation when present.
        parentSourceRelationCount = candidate.OriginalSourceMap is null ? 1L : 2L;
        parentSourceRelationBytes = checked(parentSourceRelationCount * faceAfter * DisplaceQuality.NativeFaceRelationBytesPerFace);
        birthSourceUvBytes = candidate.OriginalSourceMap is null ? 0L :
            checked((long)vertexAfter * DisplaceQuality.NativeUvBytesPerVertex);
        birthQuadDiagonalBytes = candidate.OriginalSourceMap is null ? 0L :
            checked((long)candidate.OriginalPreparedMesh.Faces.Count * DisplaceQuality.NativeFaceRelationBytesPerFace);
        // W5RefinementBirth clones child-to-original face, source-face, SourceUV, original diagonals and lambda.
        birthClonePayloadBytes = candidate.OriginalSourceMap is null ? 0L :
            checked(birthLambdaBytes + childToSourceFaceBytes +
                ((long)faceAfter * DisplaceQuality.NativeFaceRelationBytesPerFace) + birthSourceUvBytes + birthQuadDiagonalBytes);
        long currentBirthPayloadBytes = candidate.CurrentBirth is null ? 0L :
            checked(((long)candidate.CurrentBirth.OriginalFaceByCurrentFace.Length * sizeof(int)) +
                ((long)candidate.CurrentBirth.SourceFaceByCurrentFace.Length * sizeof(int)) +
                ((long)(candidate.CurrentBirth.SourceUvByCurrentVertex?.Length ?? 0) * DisplaceQuality.NativeUvBytesPerVertex) +
                ((long)candidate.CurrentBirth.OriginalQuadDiagonalCornerByFace.Length * sizeof(int)) +
                ((long)candidate.CurrentBirth.LambdaFlatByCurrentFaceCorner.Length * sizeof(double)));
        currentMeshUpperBytes = checked(((long)vertexBefore * DisplaceQuality.NativePositionAndNormalBytesPerVertex) + currentUvBytes +
            currentFaceNormalBytes + currentFaceIndexBytes + currentTopologyBytes);
        nextMeshUpperBytes = checked(((long)vertexAfter * DisplaceQuality.NativePositionAndNormalBytesPerVertex) + uvBytes +
            nextFaceNormalBytes + nextFaceIndexBytes + nextTopologyIndexBytes);

        if (!DisplaceMemoryUpperBounds.TryEstimateCandidatePayloadUpper(candidate, out candidatePayloadUpperBytes))
        {
            failure = "CandidatePayloadNotQualified";
            return false;
        }

        long originalSnapshotUpperBytes = 0;
        if (!ReferenceEquals(candidate.OriginalPreparedMesh, candidate.BoundMesh))
        {
            Mesh original = candidate.OriginalPreparedMesh;
            long originalFaceIndexBytes;
            if (!DisplaceMemoryUpperBounds.TryGetMeshFaceIndexBytes(original, null, out originalFaceIndexBytes))
            {
                failure = "OriginalMeshFaceTableNotQualified";
                return false;
            }

            long originalVertices = original.Vertices.Count;
            long originalFaces = original.Faces.Count;
            long originalEdges = original.TopologyEdges.Count;
            long originalUvBytes = chartRequired ? checked(originalVertices * DisplaceQuality.NativeUvBytesPerVertex) : 0L;
            long originalTopologyBytes = checked((originalVertices + originalEdges + originalFaces) *
                DisplaceQuality.NativeTopologyIndexBytesPerElement +
                DisplaceQuality.NativeMeshTopologyFixedOverheadBytes);
            originalSnapshotUpperBytes = checked((originalVertices * DisplaceQuality.NativePositionAndNormalBytesPerVertex) + originalUvBytes +
                (originalFaces * DisplaceQuality.NativeFaceNormalBytesPerFace) + originalFaceIndexBytes + originalTopologyBytes);
        }

        long decodedAndProcessedFieldBytes = checked((long)candidate.DecodedField.Width *
            candidate.DecodedField.Height * 2L * sizeof(double));
        long phase1Base = checked(currentMeshUpperBytes + originalSnapshotUpperBytes +
            candidatePayloadUpperBytes + currentBirthPayloadBytes);
        phase1Bytes = checked(phase1Base);

        // Phase 2 includes the candidate-derived child/source relations and the arrays that are cloned by
        // W5RefinementBirth. The cloned payload is co-live only when a source map causes that certificate
        // to be constructed; its source arrays remain live for this phase as well.
        long birthSourceArraysBytes = checked(birthLambdaBytes + childToSourceFaceBytes +
            parentSourceRelationBytes + birthSourceUvBytes + birthQuadDiagonalBytes);
        phase2Bytes = checked(phase1Base + nextMeshUpperBytes + birthSourceArraysBytes +
            birthClonePayloadBytes);

        // Phase 3 follows the real spatial displacement caller: vertex groups, position sums/counts,
        // angle totals, weighted normals/displacements, result vectors and effective weights. V is an
        // exact upper for every topology group; these arrays are conservatively treated as co-live.
        long ip04WorkspaceBytes = checked((long)vertexAfter * (sizeof(int) + 24L + sizeof(int) +
            sizeof(double) + 24L + sizeof(double) + 24L + sizeof(double)));
        long retainedBirthBytes = candidate.OriginalSourceMap is null
            ? checked(birthLambdaBytes + childToSourceFaceBytes)
            : birthClonePayloadBytes;
        phase3Bytes = checked((nextMeshUpperBytes * 2L) + retainedBirthBytes + currentBirthPayloadBytes +
            decodedAndProcessedFieldBytes + ip04WorkspaceBytes);

        // Whole Preview/Downstream/Bake share the one Result mesh reference; no second copy is charged.
        phase4Bytes = nextMeshUpperBytes;

        return true;
    }

    internal static bool TryEstimatePhase1AdditionalLiveUpperBytes(W5PassCandidate candidate, out long bytes)
    {
        bytes = 0;
        if (candidate?.Coverage?.InputBinding is not { } inputBinding ||
            !inputBinding.Matches(candidate.BoundMesh, candidate.Spatial, candidate.DecodedField,
                candidate.ProcessedField, candidate.Neutral, candidate.Height, candidate.DocumentTolerance,
                candidate.NumericalMargin, candidate.ContentIdentity))
        {
            return false;
        }

        // These are the actual copied vertex/face/normal/UV arrays retained by the W3 binding.
        return inputBinding.TryEstimateSnapshotPayloadUpperBytes(out bytes);
    }
}
