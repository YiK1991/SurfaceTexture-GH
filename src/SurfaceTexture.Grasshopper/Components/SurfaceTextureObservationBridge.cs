using System;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Application;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Components;

/// <summary>Owns per-Solve detached observation capture, published M1 identity signing and runtime message reporting.</summary>
internal sealed class SurfaceTextureObservationBridge
{
    private readonly GH_Component _owner;
    private readonly int _resultIndex;

    internal SurfaceTextureObservationBridge(GH_Component owner, int resultIndex) { _owner = owner; _resultIndex = resultIndex; }

    internal bool ObservationRequestedForNextSolve { get; set; }
    internal bool ObserveCurrentSolve { get; set; }
    private WholeComputeObservation? _currentObservation;

    /// <summary>The detached observation bound to the current Solve, when one was requested.</summary>
    internal WholeComputeObservation? CurrentObservation => _currentObservation;

    /// <summary>Number of per-Solve observation payload copies; remains zero when observation is off.</summary>
    internal int ObservationSnapshotCopyCount { get; private set; }

    /// <summary>Number of callback-owned CAD/Mesh payloads duplicated for the current Solve.</summary>
    internal int ObservationGeometryCopyCount { get; private set; }

    /// <summary>Requests one detached observation from this component's next Solve only.</summary>
    internal void RequestObservationForNextSolve() => ObservationRequestedForNextSolve = true;

    /// <summary>Starts one Solve-local binding and consumes any one-shot observation request.</summary>
    internal bool BeginObservationSolve()
    {
        ClearCurrentObservation();
        ObservationSnapshotCopyCount = 0;
        ObservationGeometryCopyCount = 0;
        ObserveCurrentSolve = ObservationRequestedForNextSolve;
        ObservationRequestedForNextSolve = false;
        return ObserveCurrentSolve;
    }

    /// <summary>The observer is absent when this Solve has no registered consumer.</summary>
    internal Action<WholeComputeObservation>? CurrentSolveObservationObserver =>
        ObserveCurrentSolve ? CaptureCurrentObservation : null;

    /// <summary>Detaches all payloads while the compute callback's geometry copies are still alive.</summary>
    internal void CaptureCurrentObservation(WholeComputeObservation observation)
    {
        ArgumentNullException.ThrowIfNull(observation);
        if (!ObserveCurrentSolve)
        {
            return;
        }

        ObservationSnapshotCopyCount++;
        ClearCurrentObservation();
        try
        {
            _currentObservation = CopyObservation(observation);
        }
        catch (Exception exception)
        {
            ClearCurrentObservation();
            try
            {
                _owner.AddRuntimeMessage(GH_RuntimeMessageLevel.Remark,
                    "Whole observation was not retained because a synchronous payload copy failed: " +
                    exception.GetType().Name + ". The current Result is unaffected.");
            }
            catch (Exception reportFailure)
            {
                System.Diagnostics.Debug.WriteLine(reportFailure.Message);
            }
        }
        finally
        {
            ObserveCurrentSolve = false;
        }
    }


    internal void AssociatePublishedObservation(DisplaceLifecycle lifecycle)
    {
        WholeComputeObservation? observation = _currentObservation;
        if (observation is null)
        {
            return;
        }

        WholeComputeStageSnapshot m1 = observation[WholeComputeStage.M1];
        if (m1.GeometryCopy is not Mesh computedMesh)
        {
            return;
        }

        string reason;
        bool matches = false;
        if (!lifecycle.IsCurrentPublished)
        {
            reason = "M1 was computed, but the Publisher did not confirm a current Result Sink publication; " +
                     "published identity was not signed.";
        }
        else if (!TryGetPublishedResultMesh(out Mesh? publishedMesh, out string outputFailure))
        {
            reason = "M1 was computed, but the current Result Sink could not be read: " + outputFailure +
                     " Published identity was not signed.";
        }
        else
        {
            try
            {
                matches = PublishedMeshMatches(computedMesh, publishedMesh!, out reason);
                reason = matches
                    ? "The current Result Sink Mesh matches computed M1 at every vertex X/Y/Z coordinate and every face A/B/C/D index. " +
                      "The published identity is signed for this Solve."
                    : "The current Result Sink differs from computed M1: " + reason +
                      " Published identity was not signed.";
            }
            catch (Exception exception)
            {
                reason = "The current Result Sink could not be compared with computed M1 (" +
                         exception.GetType().Name + "); published identity was not signed.";
            }
        }

        ReplaceM1Observation(observation, m1, matches, reason);
        if (!matches)
        {
            _owner.AddRuntimeMessage(GH_RuntimeMessageLevel.Remark, reason);
        }
    }

    private bool TryGetPublishedResultMesh(out Mesh? mesh, out string failure)
    {
        mesh = null;
        int itemCount = 0;
        bool hasNonMeshItem = false;
        foreach (IGH_Goo item in _owner.Params.Output[_resultIndex].VolatileData.AllData(true))
        {
            itemCount++;
            if (item is GH_Mesh goo && goo.Value is not null)
            {
                mesh = goo.Value;
            }
            else
            {
                hasNonMeshItem = true;
            }
        }

        if (itemCount != 1)
        {
            mesh = null;
            failure = "expected exactly one current Mesh item, found " + itemCount + ".";
            return false;
        }

        if (hasNonMeshItem || mesh is null)
        {
            failure = "the one current Result item is not a readable GH_Mesh.";
            return false;
        }

        failure = string.Empty;
        return true;
    }

    internal static bool PublishedMeshMatches(Mesh computed, Mesh published, out string mismatch)
    {
        ArgumentNullException.ThrowIfNull(computed);
        ArgumentNullException.ThrowIfNull(published);

        if (computed.Vertices.Count != published.Vertices.Count)
        {
            mismatch = "vertex count differs (computed " + computed.Vertices.Count + ", published " +
                       published.Vertices.Count + ").";
            return false;
        }

        for (int i = 0; i < computed.Vertices.Count; i++)
        {
            var expected = computed.Vertices[i];
            var actual = published.Vertices[i];
            if (expected.X != actual.X || expected.Y != actual.Y || expected.Z != actual.Z)
            {
                mismatch = "vertex " + i + " XYZ differs (computed " + expected.X + ", " + expected.Y + ", " +
                           expected.Z + "; published " + actual.X + ", " + actual.Y + ", " + actual.Z + ").";
                return false;
            }
        }

        if (computed.Faces.Count != published.Faces.Count)
        {
            mismatch = "face count differs (computed " + computed.Faces.Count + ", published " +
                       published.Faces.Count + ").";
            return false;
        }

        for (int i = 0; i < computed.Faces.Count; i++)
        {
            MeshFace expected = computed.Faces[i];
            MeshFace actual = published.Faces[i];
            if (expected.A != actual.A || expected.B != actual.B ||
                expected.C != actual.C || expected.D != actual.D)
            {
                mismatch = "face " + i + " indices differ (computed " + expected.A + ", " + expected.B + ", " +
                           expected.C + ", " + expected.D + "; published " + actual.A + ", " + actual.B + ", " +
                           actual.C + ", " + actual.D + ").";
                return false;
            }
        }

        mismatch = string.Empty;
        return true;
    }

    private void ReplaceM1Observation(
        WholeComputeObservation observation,
        WholeComputeStageSnapshot m1,
        bool publishedMatch,
        string reason)
    {
        var stages = new WholeComputeStageSnapshot[observation.Stages.Count];
        for (int i = 0; i < stages.Length; i++)
        {
            WholeComputeStageSnapshot stage = observation.Stages[i];
            stages[i] = stage.Stage == WholeComputeStage.M1
                ? new WholeComputeStageSnapshot(
                    WholeComputeStage.M1,
                    publishedMatch
                        ? WholeComputeObservationStatus.OBSERVED
                        : WholeComputeObservationStatus.COMPUTED_NOT_PUBLISHED,
                    reason,
                    m1.GeometryCopy,
                    m1.BoxCopy,
                    m1.SourceBrepNormals,
                    m1.WorkingMeshNormals,
                    m1.SourceCorrespondence)
                : stage;
        }

        _currentObservation = new WholeComputeObservation(stages, observation.AutoNativeSeedOutcome);
    }

    private WholeComputeObservation CopyObservation(WholeComputeObservation observation)
    {
        var stages = new WholeComputeStageSnapshot[observation.Stages.Count];
        try
        {
            for (int i = 0; i < stages.Length; i++)
            {
                WholeComputeStageSnapshot source = observation.Stages[i];
                GeometryBase? geometryCopy = null;
                WholeComputeObservationStatus status = source.Status;
                string reason = source.Reason;
                if (source.GeometryCopy is { } geometry)
                {
                    ObservationGeometryCopyCount++;
                    try
                    {
                        geometryCopy = geometry.Duplicate();
                        if (ReferenceEquals(geometryCopy, geometry))
                        {
                            geometryCopy = null;
                            throw new InvalidOperationException("Geometry.Duplicate returned the live callback object.");
                        }
                    }
                    catch (Exception exception)
                    {
                        status = WholeComputeObservationStatus.UNMEASURED;
                        reason += " The component could not detach this payload during the synchronous callback: " +
                                  exception.GetType().Name + ".";
                    }
                }

                try
                {
                    stages[i] = new WholeComputeStageSnapshot(
                        source.Stage,
                        status,
                        reason,
                        geometryCopy,
                        source.BoxCopy,
                        CopyNormals(source.SourceBrepNormals),
                        CopyNormals(source.WorkingMeshNormals),
                        CopyCorrespondence(source.SourceCorrespondence));
                }
                catch
                {
                    geometryCopy?.Dispose();
                    throw;
                }
            }

            WholeComputeAutoNativeSeedOutcome? seed = observation.AutoNativeSeedOutcome is { } outcome
                ? new WholeComputeAutoNativeSeedOutcome(
                    outcome.Attempted,
                    outcome.AttemptedReason,
                    outcome.Generated,
                    outcome.GeneratedReason,
                    outcome.Adopted,
                    outcome.AdoptedReason,
                    outcome.FellBack,
                    outcome.FellBackReason)
                : null;
            return new WholeComputeObservation(stages, seed);
        }
        catch
        {
            foreach (WholeComputeStageSnapshot? stage in stages)
            {
                stage?.DisposeGeometryCopy();
            }

            throw;
        }
    }

    private static WholeComputeNormalSnapshot CopyNormals(WholeComputeNormalSnapshot snapshot)
    {
        var values = new Vector3d[snapshot.Values.Count];
        for (int i = 0; i < values.Length; i++) values[i] = snapshot.Values[i];
        return new WholeComputeNormalSnapshot(
            snapshot.Status,
            snapshot.Provenance,
            snapshot.Reason,
            Array.AsReadOnly(values));
    }

    private static WholeComputeSourceCorrespondenceSnapshot CopyCorrespondence(
        WholeComputeSourceCorrespondenceSnapshot snapshot)
    {
        var faces = new int[snapshot.SourceFaceIndexByMeshFace.Count];
        for (int i = 0; i < faces.Length; i++) faces[i] = snapshot.SourceFaceIndexByMeshFace[i];
        var sides = new GeometrySourceSide[snapshot.SourceSideByMeshFace.Count];
        for (int i = 0; i < sides.Length; i++) sides[i] = snapshot.SourceSideByMeshFace[i];
        var parameters = new Point2d[snapshot.SurfaceParameterByMeshVertex.Count];
        for (int i = 0; i < parameters.Length; i++) parameters[i] = snapshot.SurfaceParameterByMeshVertex[i];
        var trims = new WholeComputeTrimSample[snapshot.TrimSamples.Count];
        for (int i = 0; i < trims.Length; i++)
        {
            WholeComputeTrimSample trim = snapshot.TrimSamples[i];
            trims[i] = new WholeComputeTrimSample(trim.MeshFaceIndex, trim.MeshVertexIndex, trim.Membership, trim.Reason);
        }

        return new WholeComputeSourceCorrespondenceSnapshot(
            snapshot.Status,
            snapshot.Reason,
            Array.AsReadOnly(faces),
            Array.AsReadOnly(sides),
            Array.AsReadOnly(parameters),
            Array.AsReadOnly(trims));
    }

    internal void ClearCurrentObservation()
    {
        WholeComputeObservation? previous = _currentObservation;
        _currentObservation = null;
        previous?.DisposeGeometryCopies();
    }

}
