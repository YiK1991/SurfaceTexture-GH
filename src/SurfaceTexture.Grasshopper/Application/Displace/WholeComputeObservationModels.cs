using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

internal enum WholeComputeStage
{
    Source,
    M0,
    NativeSeed,
    Mpre,
    M1
}

internal enum WholeComputeObservationStatus
{
    OBSERVED,
    COMPUTED_NOT_PUBLISHED,
    UNMEASURED
}

internal sealed class WholeComputeAutoNativeSeedOutcome
{
    internal WholeComputeAutoNativeSeedOutcome(
        bool attempted,
        string attemptedReason,
        bool generated,
        string generatedReason,
        bool adopted,
        string adoptedReason,
        bool fellBack,
        string fellBackReason)
    {
        Attempted = attempted;
        AttemptedReason = attemptedReason;
        Generated = generated;
        GeneratedReason = generatedReason;
        Adopted = adopted;
        AdoptedReason = adoptedReason;
        FellBack = fellBack;
        FellBackReason = fellBackReason;
    }

    internal bool Attempted { get; }

    internal string AttemptedReason { get; }

    internal bool Generated { get; }

    internal string GeneratedReason { get; }

    internal bool Adopted { get; }

    internal string AdoptedReason { get; }

    internal bool FellBack { get; }

    internal string FellBackReason { get; }
}

internal enum WholeComputeNormalProvenance
{
    SOURCE_BREP,
    WORKING_MESH,
    UNMEASURED
}

internal enum WholeComputeTrimMembership
{
    ACCEPTED_BY_SOURCE_TRIM,
    UNMEASURED
}

/// <summary>
/// A solve-local, read-only-to-Whole observation. Geometry is handed to the observer as detached copies;
/// mutating or disposing a copy cannot mutate a production Mesh, Brep, field, or lifecycle object. Copies
/// are valid only for the synchronous observer callback and are disposed when it returns.
/// </summary>
internal sealed class WholeComputeObservation
{
    private readonly IReadOnlyList<WholeComputeStageSnapshot> _stages;

    internal WholeComputeObservation(
        WholeComputeStageSnapshot[] stages,
        WholeComputeAutoNativeSeedOutcome? autoNativeSeedOutcome = null)
    {
        _stages = Array.AsReadOnly(stages);
        AutoNativeSeedOutcome = autoNativeSeedOutcome;
    }

    internal IReadOnlyList<WholeComputeStageSnapshot> Stages => _stages;

    internal WholeComputeAutoNativeSeedOutcome? AutoNativeSeedOutcome { get; }

    internal WholeComputeStageSnapshot this[WholeComputeStage stage]
    {
        get
        {
            foreach (var snapshot in _stages)
            {
                if (snapshot.Stage == stage)
                {
                    return snapshot;
                }
            }

            throw new ArgumentOutOfRangeException(nameof(stage), stage, "Unknown Whole compute stage.");
        }
    }

    internal void DisposeGeometryCopies()
    {
        foreach (var snapshot in _stages)
        {
            snapshot.DisposeGeometryCopy();
        }
    }
}

internal sealed class WholeComputeStageSnapshot
{
    internal WholeComputeStageSnapshot(
        WholeComputeStage stage,
        WholeComputeObservationStatus status,
        string reason,
        GeometryBase? geometryCopy,
        Box? boxCopy,
        WholeComputeNormalSnapshot sourceBrepNormals,
        WholeComputeNormalSnapshot workingMeshNormals,
        WholeComputeSourceCorrespondenceSnapshot sourceCorrespondence)
    {
        Stage = stage;
        Status = status;
        Reason = reason;
        GeometryCopy = geometryCopy;
        BoxCopy = boxCopy;
        SourceBrepNormals = sourceBrepNormals;
        WorkingMeshNormals = workingMeshNormals;
        SourceCorrespondence = sourceCorrespondence;
    }

    internal WholeComputeStage Stage { get; }

    internal WholeComputeObservationStatus Status { get; }

    internal string Reason { get; }

    /// <summary>Detached source or working Mesh copy. It is never the live Solve geometry.</summary>
    internal GeometryBase? GeometryCopy { get; }

    /// <summary>The raw input Box value when the GH source was a Box value type.</summary>
    internal Box? BoxCopy { get; }

    internal WholeComputeNormalSnapshot SourceBrepNormals { get; }

    internal WholeComputeNormalSnapshot WorkingMeshNormals { get; }

    internal WholeComputeSourceCorrespondenceSnapshot SourceCorrespondence { get; }

    internal void DisposeGeometryCopy()
    {
        try
        {
            GeometryCopy?.Dispose();
        }
        catch (Exception ex)
        {
            // Snapshot cleanup must not change Whole's published result.
            System.Diagnostics.Debug.WriteLine(ex.Message);
        }
    }
}

internal sealed class WholeComputeNormalSnapshot
{
    internal WholeComputeNormalSnapshot(
        WholeComputeObservationStatus status,
        WholeComputeNormalProvenance provenance,
        string reason,
        IReadOnlyList<Vector3d> values)
    {
        Status = status;
        Provenance = provenance;
        Reason = reason;
        Values = values;
    }

    internal WholeComputeObservationStatus Status { get; }

    internal WholeComputeNormalProvenance Provenance { get; }

    internal string Reason { get; }

    internal IReadOnlyList<Vector3d> Values { get; }
}

internal sealed class WholeComputeTrimSample
{
    internal WholeComputeTrimSample(
        int meshFaceIndex,
        int meshVertexIndex,
        WholeComputeTrimMembership membership,
        string reason)
    {
        MeshFaceIndex = meshFaceIndex;
        MeshVertexIndex = meshVertexIndex;
        Membership = membership;
        Reason = reason;
    }

    internal int MeshFaceIndex { get; }

    internal int MeshVertexIndex { get; }

    internal WholeComputeTrimMembership Membership { get; }

    internal string Reason { get; }
}

internal sealed class WholeComputeSourceCorrespondenceSnapshot
{
    internal WholeComputeSourceCorrespondenceSnapshot(
        WholeComputeObservationStatus status,
        string reason,
        IReadOnlyList<int> sourceFaceIndexByMeshFace,
        IReadOnlyList<GeometrySourceSide> sourceSideByMeshFace,
        IReadOnlyList<Point2d> surfaceParameterByMeshVertex,
        IReadOnlyList<WholeComputeTrimSample> trimSamples)
    {
        Status = status;
        Reason = reason;
        SourceFaceIndexByMeshFace = sourceFaceIndexByMeshFace;
        SourceSideByMeshFace = sourceSideByMeshFace;
        SurfaceParameterByMeshVertex = surfaceParameterByMeshVertex;
        TrimSamples = trimSamples;
    }

    internal WholeComputeObservationStatus Status { get; }

    internal string Reason { get; }

    internal IReadOnlyList<int> SourceFaceIndexByMeshFace { get; }

    internal IReadOnlyList<GeometrySourceSide> SourceSideByMeshFace { get; }

    internal IReadOnlyList<Point2d> SurfaceParameterByMeshVertex { get; }

    internal IReadOnlyList<WholeComputeTrimSample> TrimSamples { get; }
}

/// <summary>Owns the optional callback for one Execute call without allocating when it is absent.</summary>
internal readonly struct WholeComputeObservationScope : IDisposable
{
    private readonly Action<WholeComputeObservation>? _observer;

    internal WholeComputeObservationScope(Action<WholeComputeObservation>? observer)
    {
        _observer = observer;
        Builder = null;
        if (observer is null)
        {
            return;
        }

        try
        {
            Builder = new WholeComputeObservationBuilder();
        }
        catch (Exception ex)
        {
            // Missing diagnostics cannot prevent a legal Whole Result.
            System.Diagnostics.Debug.WriteLine(ex.Message);
        }
    }

    internal WholeComputeObservationBuilder? Builder { get; }

    public void Dispose()
    {
        if (_observer is null || Builder is null)
        {
            return;
        }

        try
        {
            WholeComputeObservation snapshot = Builder.Build();
            try
            {
                _observer(snapshot);
            }
            catch (Exception ex)
        {
            // Diagnostics cannot withhold or replace the Whole Result.
            System.Diagnostics.Debug.WriteLine(ex.Message);
        }
            finally
            {
                snapshot.DisposeGeometryCopies();
            }
        }
        catch (Exception ex)
        {
            // Snapshot allocation or cleanup cannot change the Whole Result.
            System.Diagnostics.Debug.WriteLine(ex.Message);
        }
    }
}

