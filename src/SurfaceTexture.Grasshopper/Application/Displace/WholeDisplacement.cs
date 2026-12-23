using System;
using System.Collections.Generic;
using System.Linq;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;


internal static class WholeDisplacement
{
    internal static (double Max, double P95, double Mean) SummarizeBasePointOffsets(IReadOnlyList<double> offsets) =>
        SessionSourceTargets.SummarizeBasePointOffsets(offsets);

    /// <summary>
    /// B3-P3: the thinnest spatial entry. It validates only its own spatial/field/neutral/height, then reuses
    /// the merged IP-04 B2 <see cref="MeshDisplacement.TryApplySpatial"/> once with the same one whole-weight
    /// grouping and the same shared post-displacement validation and detached transfer.
    /// It adds no p/n sampling, no copied normal algorithm and no second Height multiplication.
    /// </summary>
    internal static GeometryItemResult ExecuteSpatial(
        PreparedGeometryItem prepared,
        AutoSpatialMappingDefinition spatial,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height,
        SourceTargetCoverage? coverage = null,
        PreparedGeometryItem? originalSource = null,
        W5RefinementBirth? birth = null,
        SourceTargetBasePointOffset? basePointOffset = null)
    {
        ArgumentNullException.ThrowIfNull(prepared);

        if (spatial is null)
        {
            return GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.WholeSpatialMappingUnavailable);
        }

        if (field is null)
        {
            return GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.WholeFieldUnavailable);
        }

        if (neutral != TextureNeutral.Black && neutral != TextureNeutral.MidGray)
        {
            return GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.WholeNeutralInvalid);
        }

        if (!double.IsFinite(height))
        {
            return GeometryItemResult.Failed(prepared.Identity, GeometryPreparationFailure.WholeHeightInvalid);
        }

        var weights = Enumerable.Repeat(1.0, prepared.Mesh.TopologyVertices.Count).ToArray();
        SessionSourceTargets? targets = SessionSourceTargets.Build(
            prepared, coverage, originalSource, birth, basePointOffset);
        if (!MeshDisplacement.TryApplySpatial(
                prepared.Mesh,
                spatial,
                field,
                neutral,
                height,
                weights,
                continuityPartitions: null,
                out var displaced,
                sourcePositionsByVertex: targets?.Positions,
                sourceNormalsByVertex: targets?.Normals,
                sourceUnavailableByVertex: targets?.Unavailable,
                sourcePositionTolerance: prepared.DocumentSettings.AbsoluteTolerance,
                coverage: coverage) || displaced is null)
        {
            displaced?.Dispose();
            // The rejection names the check that refused the Mesh plus the state it started from, so the next host
            // run answers "which check" instead of "did not pass displacement processing". It rides the existing
            // FailureDetail channel; no second message is created.
            string? rejection = coverage?.RejectionReason;
            if (rejection is null && displaced is null)
            {
                rejection = "TryApplySpatial returned false without a recorded reason";
            }

            return GeometryItemResult.Failed(
                prepared.Identity, GeometryPreparationFailure.DisplacementFailed, failureDetail: rejection);
        }

        return ValidateAndTransfer(prepared, displaced);
    }


    internal static GeometryItemResult ValidateAndTransfer(PreparedGeometryItem prepared, Mesh displaced)
    {
        // Delegate to the identity/settings overload so both entry points share one validation and one
        // decisive dispose-on-failure path. A Closed preparation compares against the original Mesh's
        // solid orientation, exactly as before.
        return ValidateAndTransferLazy(
            prepared.Identity,
            prepared.SourceKind,
            prepared.Expectation,
            prepared.DocumentSettings,
            expectedSolidOrientation: prepared.Expectation == GeometryExpectation.Closed
                ? prepared.Mesh.SolidOrientation()
                : 0,
            sourceEvaluationMap: prepared.SourceEvaluationMap,
            displaced);
    }

    /// <summary>
    /// The shared post-displacement step for a source that never produced an eager M0 working Mesh: the same
    /// Closed solid-orientation comparison against <paramref name="expectedSolidOrientation"/>, the same
    /// <see cref="GeometrySourcePreparer.ValidateWorkingMesh"/> structural acceptance and the same publication,
    /// with the detached candidate released exactly once whenever it has not been transferred.
    /// </summary>
    internal static GeometryItemResult ValidateAndTransferLazy(
        GeometryItemIdentity identity,
        GeometrySourceKind sourceKind,
        GeometryExpectation expectation,
        GeometryDocumentSettings documentSettings,
        int expectedSolidOrientation,
        BrepSourceEvaluationMap? sourceEvaluationMap,
        Mesh displaced)
    {
        var transferred = false;
        try
        {
            if (expectation == GeometryExpectation.Closed &&
                displaced.SolidOrientation() != expectedSolidOrientation)
            {
                return GeometryItemResult.Failed(identity, GeometryPreparationFailure.WholeStructureValidationFailed);
            }

            var validation = GeometrySourcePreparer.ValidateWorkingMesh(
                identity,
                sourceKind,
                expectation,
                documentSettings,
                displaced,
                sourceEvaluationMap);
            if (validation.Prepared is null)
            {
                return GeometryItemResult.Failed(
                    identity,
                    validation.Failure ?? GeometryPreparationFailure.InvalidWorkingMesh);
            }

            transferred = true;
            return GeometryItemResult.Succeeded(validation.Prepared);
        }
        finally
        {
            if (!transferred)
            {
                displaced.Dispose();
            }
        }
    }

}
