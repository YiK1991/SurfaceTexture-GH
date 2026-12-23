using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>
/// How much of the displacement actually used the original source target. A run that silently degraded and a run that
/// used the source everywhere have produced identical reports in this lane before, so the counts are stated instead of
/// inferred. The caller owns the instance and may ignore it.
/// </summary>
internal sealed class SourceTargetCoverage
{
    internal int SourceTargetLocations { get; set; }

    internal int ApproximatedLocations { get; set; }

    /// <summary>
    /// Locations that had a source target but could not be sampled there, so they were moved from the working
    /// position with the mesh normal. Counted so a fallback cannot pass as a source-target hit.
    /// </summary>
    internal int FellBackLocations { get; set; }

    /// <summary>
    /// Why the source target was not used, when it was not. Without this a count of zero cannot distinguish missing
    /// source data from every location disagreeing, and those need different fixes.
    /// </summary>
    internal string? UnavailableReason { get; set; }

    /// <summary>
    /// Why <see cref="MeshDisplacement.TryApplySpatial"/> rejected this Mesh, when it did: one sentence naming the
    /// check that failed, the value it failed on, and the source state the call started from. Null when it accepted.
    /// </summary>
    internal string? RejectionReason { get; set; }
}

internal static class MeshDisplacement
{
    internal static bool TryApply(Mesh source, MappedCoordinates coordinates, TextureField processedField, TextureNeutral neutral, double height, IReadOnlyList<double> effectiveWeights, IReadOnlyList<int>? continuityPartitions, out Mesh? result) =>
        MeshDisplacementTopologyHelpers.TryApply(source, coordinates, processedField, neutral, height, effectiveWeights, continuityPartitions, out result);

    internal static bool TryAccumulateAngleWeightedNormals(Mesh source, int[] vertexGroups, double[] angleTotals, Vector3d[] weightedNormals) =>
        MeshDisplacementTopologyHelpers.TryAccumulateAngleWeightedNormals(source, vertexGroups, angleTotals, weightedNormals);

    /// <summary>
    /// The Auto world-space multi-sample spatial route of IP-03 搂7.12.3. It performs the minimal
    /// two-stage accumulation on the same native topology continuity locations as <see cref="TryApply"/>:
    /// first one undistorted current <c>(p, n)</c> per location (angle-weighted normal), then exactly
    /// one B1 spatial sample per location, then the existing effective weight and one shared vector to
    /// every member copy. It never samples or displaces per face or per corner, and never merges
    /// unrelated coincident world points that belong to different continuity locations.
    /// </summary>
    /// <summary>
    /// How far two members of one continuity location may sit apart in their ORIGINAL material positions and still be
    /// treated as the same point. A W5 location is a single physical place, so its members' source points agree up to
    /// the precision of the document that produced them; the caller passes that document's own absolute tolerance
    /// rather than replacing it with a fixed constant, which would discard creases that are exact for the document.
    /// </summary>
    internal static bool TryApplySpatial(
        Mesh source,
        AutoSpatialMappingDefinition spatialMapping,
        SpatialProjectionField spatialField,
        TextureNeutral neutral,
        double height,
        IReadOnlyList<double> effectiveWeights,
        IReadOnlyList<int>? continuityPartitions,
        out Mesh? result,
        IReadOnlyList<Vector3d>? sourcePositionsByVertex = null,
        IReadOnlyList<Vector3d>? sourceNormalsByVertex = null,
        SourceTargetCoverage? coverage = null,
        IReadOnlyList<bool>? sourceUnavailableByVertex = null,
        double sourcePositionTolerance = double.NaN)
    {
        result = null;
        if (coverage is not null)
        {
            coverage.RejectionReason = null;
        }

        if (source is null)
        {
            if (coverage is not null)
            {
                coverage.RejectionReason = "source is null";
            }

            return false;
        }

        string? meshState = null;
        string? miterNote = null;
        void Reject(string why)
        {
            if (coverage is null)
            {
                return;
            }

            meshState ??= MeshDisplacementTopologyHelpers.DescribeSourceState(source);
            coverage.RejectionReason = miterNote is null
                ? why + "; " + meshState
                : why + "; " + meshState + "; earlier fallback: " + miterNote;
        }

        // A refused Miter is a documented fallback, not a failure: it only explains a call that fails anyway, so
        // it is kept off the success path and can never be blamed instead of the fatal reason.
        void Note(string why) => miterNote ??= why;

        if (spatialMapping is null)
        {
            Reject("spatialMapping is null");
            return false;
        }

        if (spatialField is null)
        {
            Reject("spatialField is null");
            return false;
        }

        if (effectiveWeights is null)
        {
            Reject("effectiveWeights is null");
            return false;
        }

        if (neutral != TextureNeutral.Black && neutral != TextureNeutral.MidGray)
        {
            Reject(FormattableString.Invariant($"neutral is neither Black nor MidGray: {neutral}"));
            return false;
        }

        if (!double.IsFinite(height))
        {
            Reject(FormattableString.Invariant($"height is not finite: {height:R}"));
            return false;
        }

        if (!IsValidSpatialSource(source, out string? sourceState))
        {
            Reject(sourceState ?? "source is not valid");
            return false;
        }

        if (continuityPartitions is not null && continuityPartitions.Count != source.Vertices.Count)
        {
            Reject(FormattableString.Invariant(
                $"continuityPartitions has {continuityPartitions.Count} entries for {source.Vertices.Count} vertices"));
            return false;
        }

        int vertexCount = source.Vertices.Count;
        if (!MeshDisplacementTopologyHelpers.TryBuildGroups(source, continuityPartitions, effectiveWeights, vertexCount,
                out int[] vertexGroups, out int nextGroup, out string? groupReason))
        {
            Reject(groupReason ?? "TryBuildGroups rejected the grouping");
            return false;
        }

        // Stage 1a: one undistorted current position per continuity location. Member copies of a
        // location are aggregated only within their own group; unrelated coincident points in a
        // different group are never mixed in.
        var positionSums = new Vector3d[nextGroup];
        var positionCounts = new int[nextGroup];
        for (int vertexIndex = 0; vertexIndex < vertexCount; vertexIndex++)
        {
            Point3d point = source.Vertices.Point3dAt(vertexIndex);
            int group = vertexGroups[vertexIndex];
            positionSums[group] += new Vector3d(point.X, point.Y, point.Z);
            positionCounts[group]++;
        }

        // Stage 1b: one angle-weighted normal per continuity location, reusing the legacy corner
        // angle weighting.
        var angleTotals = new double[nextGroup];
        var sourceTargetForGroup = new bool[nextGroup];
        var sourcePositionForGroup = new Vector3d[nextGroup];
        var sourceNormalForGroup = new Vector3d[nextGroup];
        var hasCreaseNormalSpread = new bool[nextGroup];
        var hasResolvedMiter = new bool[nextGroup];
        var resolvedMiterForGroup = new Vector3d[nextGroup];
        Dictionary<int, List<int>>? creaseMembersByGroup = null;
        int approximatedGroups = 0;
        var weightedNormals = new Vector3d[nextGroup];
        // What stage 2's fallback has to retry with: the mesh normal each location held before a source target replaced it.
        var meshNormals = new Vector3d[nextGroup];
        if (!MeshDisplacementTopologyHelpers.TryAccumulateAngleWeightedNormals(source, vertexGroups, angleTotals, weightedNormals,
                out string? angleReason))
        {
            Reject(angleReason ?? "TryAccumulateAngleWeightedNormals rejected the Mesh");
            return false;
        }

        // Stage 1c: source target per continuity location. Smooth interior locations use a single normal;
        // crease and corner continuity groups (whose per-face member vertices agree on 3D base position
        // within the document's own absolute tolerance while carrying distinct face normals) solve the group
        // Miter equation N * delta = h so all face copies move identically and hard Box creases remain crisp
        // and watertight.
        bool hasSource = sourceNormalsByVertex is not null &&
                         sourceNormalsByVertex.Count == vertexCount &&
                         sourcePositionsByVertex is not null &&
                         sourcePositionsByVertex.Count == vertexCount &&
                         (sourceUnavailableByVertex is null || sourceUnavailableByVertex.Count == vertexCount);
        if (hasSource && (!double.IsFinite(sourcePositionTolerance) || sourcePositionTolerance <= 0.0))
        {
            // The grouping budget decides whether several per-side copies are one physical location. Without the
            // document's own tolerance there is no correct budget, so refuse instead of borrowing a literal.
            Reject(FormattableString.Invariant(
                $"the source position agreement tolerance is not a usable document tolerance: {sourcePositionTolerance:R}"));
            return false;
        }

        if (hasSource)
        {
            Vector3d[] firstPosition = new Vector3d[nextGroup];
            Vector3d[] firstNormal = new Vector3d[nextGroup];
            bool[] seen = new bool[nextGroup];
            bool[] groupedOut = new bool[nextGroup];
            for (int vertexIndex = 0; vertexIndex < vertexCount; vertexIndex++)
            {
                int group = vertexGroups[vertexIndex];
                if ((sourceUnavailableByVertex is { } unavailable && unavailable[vertexIndex]) ||
                    !SourceNormalIsUsable(sourceNormalsByVertex![vertexIndex]))
                {
                    seen[group] = true;
                    groupedOut[group] = true;
                    continue;
                }

                if (!seen[group])
                {
                    seen[group] = true;
                    firstPosition[group] = sourcePositionsByVertex![vertexIndex];
                    firstNormal[group] = sourceNormalsByVertex![vertexIndex];
                    continue;
                }

                if (!SourcePositionsAgree(firstPosition[group], sourcePositionsByVertex![vertexIndex],
                        sourcePositionTolerance))
                {
                    groupedOut[group] = true;
                    continue;
                }

                if (!SourceNormalsAgree(firstNormal[group], sourceNormalsByVertex![vertexIndex]))
                {
                    hasCreaseNormalSpread[group] = true;
                }
            }

            if (Array.IndexOf(hasCreaseNormalSpread, true) >= 0)
            {
                creaseMembersByGroup = new Dictionary<int, List<int>>();
                for (int vertexIndex = 0; vertexIndex < vertexCount; vertexIndex++)
                {
                    int group = vertexGroups[vertexIndex];
                    if (groupedOut[group] || !hasCreaseNormalSpread[group])
                    {
                        continue;
                    }

                    if (!creaseMembersByGroup.TryGetValue(group, out List<int>? members))
                    {
                        members = new List<int>(4);
                        creaseMembersByGroup.Add(group, members);
                    }

                    members.Add(vertexIndex);
                }
            }

            for (int group = 0; group < nextGroup; group++)
            {
                if (!seen[group] || groupedOut[group] || !SourceNormalIsUsable(firstNormal[group]))
                {
                    approximatedGroups++;
                    continue;
                }

                sourceTargetForGroup[group] = true;
                sourcePositionForGroup[group] = firstPosition[group];
                sourceNormalForGroup[group] = firstNormal[group] / firstNormal[group].Length;
                meshNormals[group] = weightedNormals[group];
                weightedNormals[group] = sourceNormalForGroup[group];
            }
        }
        else
        {
            approximatedGroups = nextGroup;
        }

        // Stage 2: per-group sampling (Miter on crease/corner groups; chunked batch evaluation on scalar groups).
        var weightedDisplacements = new double[nextGroup];
        var scalarGroups = new int[nextGroup];
        int scalarGroupCount = 0;
        for (int group = 0; group < nextGroup; group++)
        {
            if (positionCounts[group] == 0 || !double.IsFinite(angleTotals[group]) || angleTotals[group] <= 0.0)
            {
                Reject(FormattableString.Invariant($"group {group}: positionCounts={positionCounts[group]}, angleTotal={angleTotals[group]:R} (both must be finite and the angle total positive)"));
                return false;
            }
            if (sourceTargetForGroup[group] && hasCreaseNormalSpread[group] &&
                creaseMembersByGroup is not null && creaseMembersByGroup.TryGetValue(group, out List<int>? creaseMembers))
            {
                if (MiterDisplacementSolver.TrySolveGroupMiterDisplacement(
                        spatialMapping.Placement, spatialField, neutral, height, effectiveWeights[group],
                        sourcePositionsByVertex!, sourceNormalsByVertex!, creaseMembers,
                        sourcePositionForGroup[group], out Vector3d miterDelta, out string? miterReason))
                {
                    hasResolvedMiter[group] = true;
                    resolvedMiterForGroup[group] = miterDelta;
                    weightedDisplacements[group] = 0.0;
                    continue;
                }
                Note(FormattableString.Invariant($"group {group}: Miter solve refused ({miterReason ?? "unknown"}); used the working normal"));
                sourceTargetForGroup[group] = false;
                weightedNormals[group] = meshNormals[group];
                approximatedGroups++;
            }
            scalarGroups[scalarGroupCount++] = group;
        }
        int sourceFellBackLocations = 0;
        string? stage2Failure = null;
        if (scalarGroupCount > 0)
        {
            SpatialDisplacementBatchEvaluator.EvaluateStreaming(
                scalarGroupCount, spatialMapping.Placement, spatialField, neutral, height, 0,
                (_, offset, inputChunk) =>
                {
                    for (int k = 0; k < inputChunk.Length; k++)
                    {
                        int g = scalarGroups[offset + k];
                        Vector3d pos = sourceTargetForGroup[g] ? sourcePositionForGroup[g] : positionSums[g] / positionCounts[g];
                        Vector3d nrm = sourceTargetForGroup[g] ? sourceNormalForGroup[g] : weightedNormals[g];
                        inputChunk[k] = new SpatialGroupSampleInput(pos.X, pos.Y, pos.Z, nrm.X, nrm.Y, nrm.Z);
                    }
                },
                (_, offset, deltaChunk, statusChunk) =>
                {
                    if (stage2Failure is not null) return;
                    for (int k = 0; k < deltaChunk.Length; k++)
                    {
                        int g = scalarGroups[offset + k];
                        if (statusChunk[k] == SpatialBatchSampleStatus.Ok) { weightedDisplacements[g] = deltaChunk[k] * angleTotals[g]; continue; }
                        Vector3d workingPos = positionSums[g] / positionCounts[g];
                        Vector3d primaryPos = sourceTargetForGroup[g] ? sourcePositionForGroup[g] : workingPos;
                        Vector3d primaryNrm = sourceTargetForGroup[g] ? sourceNormalForGroup[g] : weightedNormals[g];
                        TrySampleGroup(spatialMapping.Placement, spatialField, neutral, height, primaryPos, primaryNrm, out double _, out string? sampleReason);
                        string? retryReason = null;
                        if (!sourceTargetForGroup[g] || !TrySampleGroup(spatialMapping.Placement, spatialField, neutral, height, workingPos, meshNormals[g], out double retryDelta, out retryReason))
                        {
                            stage2Failure = sourceTargetForGroup[g]
                                ? FormattableString.Invariant($"group {g}: source-position sample failed ({sampleReason}); working-position retry failed ({retryReason ?? "unknown"})")
                                : FormattableString.Invariant($"group {g}: sample failed at the working position ({sampleReason})");
                            return;
                        }
                        weightedNormals[g] = meshNormals[g];
                        sourceTargetForGroup[g] = false;
                        sourceFellBackLocations++;
                        weightedDisplacements[g] = retryDelta * angleTotals[g];
                    }
                });
            if (stage2Failure is not null) { Reject(stage2Failure); return false; }
        }

        if (coverage is not null)
        {
            for (int group = 0; group < nextGroup; group++)
            {
                if (sourceTargetForGroup[group])
                {
                    coverage.SourceTargetLocations++;
                }
            }

            // A fallen-back location is no longer a source-target hit, but it is still an approximation.
            coverage.ApproximatedLocations = approximatedGroups + sourceFellBackLocations;
            coverage.FellBackLocations = sourceFellBackLocations;
        }

        if (!TryResolveAndApply(
                source, vertexGroups, angleTotals, weightedDisplacements, weightedNormals, effectiveWeights,
                out result, out string? applyReason, hasResolvedMiter, resolvedMiterForGroup, sourceTargetForGroup,
                sourcePositionForGroup))
        {
            Reject(applyReason ?? "the final displacement vector or Mesh was rejected");
            return false;
        }

        return true;
    }

    /// <summary>
    /// One stage-2 spatial sample. The primary attempt and the source-target fallback retry share it, so the retry
    /// cannot drift from the sampling it retries.
    /// </summary>
    internal static bool TrySampleGroup(
        SpatialProjectionPlacement placement,
        SpatialProjectionField spatialField,
        TextureNeutral neutral,
        double height,
        Vector3d position,
        Vector3d normal,
        out double delta,
        out string? reason)
    {
        delta = 0.0;
        reason = null;
        double normalLength = normal.Length;
        if (!double.IsFinite(normalLength) || normalLength <= 0.0)
        {
            reason = double.IsFinite(normalLength)
                ? FormattableString.Invariant(
                    $"normal length is zero at ({normal.X:R},{normal.Y:R},{normal.Z:R})")
                : FormattableString.Invariant(
                    $"normal length is not finite at ({normal.X:R},{normal.Y:R},{normal.Z:R})");
            return false;
        }

        normal /= normalLength;
        if (!SpatialProjection.TryProject(placement, position.X, position.Y, position.Z,
                normal.X, normal.Y, normal.Z, out SpatialProjectionCoordinates coordinates))
        {
            reason = FormattableString.Invariant(
                $"spatial projection rejected the point at ({position.X:R},{position.Y:R},{position.Z:R})");
            return false;
        }

        if (!spatialField.TryDisplacement(coordinates, neutral, height, out delta))
        {
            reason = "displacement sampling rejected the projection";
            return false;
        }

        if (!double.IsFinite(delta))
        {
            reason = "sampled displacement is not finite";
            return false;
        }

        return true;
    }

    /// <summary>
    /// The shared tail of both displacement routes: angle-average the samples, then move every member copy by its
    /// location's shared vector. Shared so neither route can resolve or apply differently from the other.
    /// </summary>
    internal static bool TryResolveAndApply(
        Mesh source,
        int[] vertexGroups,
        double[] angleTotals,
        double[] weightedDisplacements,
        Vector3d[] weightedNormals,
        IReadOnlyList<double> effectiveWeights,
        out Mesh? result,
        out string? reason,
        bool[]? hasResolvedMiter = null,
        Vector3d[]? resolvedMiterForGroup = null,
        bool[]? sourceTargetForGroup = null,
        Vector3d[]? sourcePositionForGroup = null)
    {
        result = null;
        if (!MeshDisplacementTopologyHelpers.TryResolveDisplacements(angleTotals, weightedDisplacements, weightedNormals, effectiveWeights,
                out Vector3d[] displacements, out string? resolveReason, hasResolvedMiter, resolvedMiterForGroup))
        {
            reason = resolveReason ?? "displacement resolution was rejected";
            return false;
        }

        if (!MeshDisplacementTopologyHelpers.TryApplyDisplacements(
                source, vertexGroups, displacements, out result, out string? applyReason,
                sourceTargetForGroup, sourcePositionForGroup))
        {
            reason = applyReason ?? "displacement application was rejected";
            return false;
        }

        reason = null;
        return true;
    }

    /// <summary>
    /// Maps every mesh vertex to its native topology continuity location and validates the effective
    /// weight table. Shared by the legacy and spatial routes so both use exactly one grouping.
    /// </summary>
    internal static bool SourceNormalIsUsable(Vector3d normal)
    {
        return double.IsFinite(normal.X) && double.IsFinite(normal.Y) && double.IsFinite(normal.Z) &&
               normal.Length > 0.0;
    }

    /// <summary>
    /// The production crease test: two member normals are one direction when their cosine is this close, in which case
    /// the location is smooth and keeps the scalar path instead of a Miter. Shared with the tests.
    /// </summary>
    internal static bool SourceNormalsAgree(Vector3d first, Vector3d other)
    {
        if (!SourceNormalIsUsable(first) || !SourceNormalIsUsable(other))
        {
            return false;
        }

        return ((first.X * other.X) + (first.Y * other.Y) + (first.Z * other.Z))
               / (first.Length * other.Length) > 0.999999;
    }

    /// <summary>
    /// The production grouping gate: two per-side copies are ONE physical location when their proved source points
    /// agree inside the document's own absolute tolerance. Shared with the tests so the gate itself, not a copy of it,
    /// is what the controls exercise.
    /// </summary>
    internal static bool SourcePositionsAgree(Vector3d first, Vector3d other, double tolerance)
    {
        if (!double.IsFinite(tolerance) || tolerance <= 0.0)
        {
            return false;
        }

        Vector3d difference = first - other;
        return double.IsFinite(difference.Length) && difference.Length <= tolerance;
    }

    /// <summary>Spatial source validity: finite positions only; an authored UV is not required.</summary>
    internal static bool IsValidSpatialSource(Mesh mesh) => IsValidSpatialSource(mesh, out _);

    internal static bool IsValidSpatialSource(Mesh mesh, out string? reason)
    {
        reason = null;
        if (!mesh.IsValid)
        {
            reason = "mesh.IsValid is false on entry";
            return false;
        }

        if (mesh.Vertices.Count == 0)
        {
            reason = "mesh has no vertices";
            return false;
        }

        if (mesh.Faces.Count == 0)
        {
            reason = "mesh has no faces";
            return false;
        }

        int nonFinite = 0;
        Point3d firstNonFinite = Point3d.Unset;
        int firstIndex = -1;
        for (int index = 0; index < mesh.Vertices.Count; index++)
        {
            Point3d point = mesh.Vertices.Point3dAt(index);
            if (!double.IsFinite(point.X) || !double.IsFinite(point.Y) || !double.IsFinite(point.Z))
            {
                nonFinite++;
                if (firstIndex < 0)
                {
                    firstIndex = index;
                    firstNonFinite = point;
                }
            }
        }

        if (nonFinite > 0)
        {
            reason = FormattableString.Invariant(
                $"{nonFinite} of {mesh.Vertices.Count} vertices are not finite; first is vertex {firstIndex} at ({firstNonFinite.X:R},{firstNonFinite.Y:R},{firstNonFinite.Z:R})");
            return false;
        }

        return true;
    }

    internal static bool IsFinite(Vector3d vector) =>
        double.IsFinite(vector.X) && double.IsFinite(vector.Y) && double.IsFinite(vector.Z);
}
