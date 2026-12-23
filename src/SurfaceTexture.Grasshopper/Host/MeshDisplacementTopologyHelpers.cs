using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>Topology grouping, angle-weighted normal accumulation and vertex displacement application helpers.</summary>
internal static class MeshDisplacementTopologyHelpers
{
    /// <summary>
    /// The legacy per-corner single-UV route: it samples the IP-02 field once per corner and
    /// angle-weight-averages those samples per native continuity location. It is mutually exclusive
    /// with <see cref="MeshDisplacement.TryApplySpatial"/> and is unchanged.
    /// </summary>
    internal static bool TryApply(
        Mesh source,
        MappedCoordinates coordinates,
        TextureField processedField,
        TextureNeutral neutral,
        double height,
        IReadOnlyList<double> effectiveWeights,
        IReadOnlyList<int>? continuityPartitions,
        out Mesh? result)
    {
        result = null;
        if (source is null || coordinates is null || processedField is null || effectiveWeights is null ||
            (neutral != TextureNeutral.Black && neutral != TextureNeutral.MidGray) ||
            !double.IsFinite(height) || source.TextureCoordinates.Count != source.Vertices.Count ||
            !IsValidSource(source) ||
            coordinates.Triangles.Count != TriangleCount(source) ||
            (continuityPartitions is not null && continuityPartitions.Count != source.Vertices.Count))
        {
            return false;
        }

        int vertexCount = source.Vertices.Count;
        if (!TryBuildGroups(source, continuityPartitions, effectiveWeights, vertexCount,
                out int[] vertexGroups, out int nextGroup, out _))
        {
            return false;
        }

        var weightedDisplacements = new double[nextGroup];
        var angleTotals = new double[nextGroup];
        var weightedNormals = new Vector3d[nextGroup];
        int triangleIndex = 0;
        for (int faceIndex = 0; faceIndex < source.Faces.Count; faceIndex++)
        {
            MeshFace face = source.Faces[faceIndex];
            if (face.IsTriangle)
            {
                if (!AccumulateUvTriangle(source, coordinates.Triangles[triangleIndex++],
                        face.A, face.B, face.C, processedField, neutral, height,
                        vertexGroups, weightedDisplacements, angleTotals, weightedNormals))
                {
                    return false;
                }
            }
            else if (face.IsQuad)
            {
                if (!AccumulateUvTriangle(source, coordinates.Triangles[triangleIndex++],
                        face.A, face.B, face.C, processedField, neutral, height,
                        vertexGroups, weightedDisplacements, angleTotals, weightedNormals) ||
                    !AccumulateUvTriangle(source, coordinates.Triangles[triangleIndex++],
                        face.A, face.C, face.D, processedField, neutral, height,
                        vertexGroups, weightedDisplacements, angleTotals, weightedNormals))
                {
                    return false;
                }
            }
            else
            {
                return false;
            }
        }

        return MeshDisplacement.TryResolveAndApply(
            source, vertexGroups, angleTotals, weightedDisplacements, weightedNormals, effectiveWeights,
            out result, out _);
    }


    internal static bool TryBuildGroups(
        Mesh source,
        IReadOnlyList<int>? continuityPartitions,
        IReadOnlyList<double> effectiveWeights,
        int vertexCount,
        out int[] vertexGroups,
        out int nextGroup,
        out string? reason)
    {
        vertexGroups = new int[vertexCount];
        var groupToNative = new Dictionary<int, int>();
        nextGroup = continuityPartitions is null ? source.TopologyVertices.Count : 0;
        reason = null;

        for (int vertexIndex = 0; vertexIndex < vertexCount; vertexIndex++)
        {
            int topologyIndex = source.TopologyVertices.TopologyVertexIndex(vertexIndex);
            if (topologyIndex < 0)
            {
                reason = FormattableString.Invariant(
                    $"vertex {vertexIndex} has no native topology vertex (TopologyVertexIndex returned {topologyIndex})");
                return false;
            }

            if (continuityPartitions is null)
            {
                vertexGroups[vertexIndex] = topologyIndex;
                continue;
            }

            int partition = continuityPartitions[vertexIndex];
            if (partition < 0)
            {
                reason = FormattableString.Invariant($"vertex {vertexIndex} has a negative continuity partition: {partition}");
                return false;
            }

            if (!groupToNative.TryAdd(partition, topologyIndex) && groupToNative[partition] != topologyIndex)
            {
                reason = FormattableString.Invariant(
                    $"continuity partition {partition} holds topology vertices {groupToNative[partition]} and {topologyIndex}");
                return false;
            }

            vertexGroups[vertexIndex] = partition;
            nextGroup = Math.Max(nextGroup, partition + 1);
        }

        if (continuityPartitions is not null)
        {
            if (groupToNative.Count != nextGroup || effectiveWeights.Count != nextGroup)
            {
                reason = FormattableString.Invariant(
                    $"continuity locations disagree: partitions={groupToNative.Count}, nextGroup={nextGroup}, effectiveWeights={effectiveWeights.Count}");
                return false;
            }

            for (int group = 0; group < nextGroup; group++)
            {
                if (!groupToNative.ContainsKey(group))
                {
                    reason = FormattableString.Invariant($"continuity location {group} has no member vertex");
                    return false;
                }
            }
        }
        else if (effectiveWeights.Count != nextGroup)
        {
            reason = FormattableString.Invariant(
                $"effectiveWeights has {effectiveWeights.Count} entries for {nextGroup} topology vertices");
            return false;
        }

        for (int index = 0; index < effectiveWeights.Count; index++)
        {
            double weight = effectiveWeights[index];
            if (!double.IsFinite(weight) || weight < 0.0 || weight > 1.0)
            {
                reason = FormattableString.Invariant(
                    $"effectiveWeight[{index}] is not a finite weight in [0,1]: {weight:R}");
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// The existing per-group solve: angle-average the accumulated samples and emit one shared vector
    /// per continuity location. Shared unchanged by the legacy and spatial routes.
    /// </summary>
    internal static bool TryResolveDisplacements(
        double[] angleTotals,
        double[] weightedDisplacements,
        Vector3d[] weightedNormals,
        IReadOnlyList<double> effectiveWeights,
        out Vector3d[] displacements,
        out string? reason,
        bool[]? hasResolvedMiter = null,
        Vector3d[]? resolvedMiterForGroup = null)
    {
        displacements = new Vector3d[angleTotals.Length];
        reason = null;
        for (int group = 0; group < angleTotals.Length; group++)
        {
            if (hasResolvedMiter is not null && hasResolvedMiter[group] && resolvedMiterForGroup is not null)
            {
                Vector3d miter = resolvedMiterForGroup[group];
                if (!MeshDisplacement.IsFinite(miter))
                {
                    reason = FormattableString.Invariant($"group {group}: the stored Miter vector is not finite");
                    return false;
                }

                displacements[group] = miter;
                continue;
            }

            if (!double.IsFinite(angleTotals[group]) || angleTotals[group] <= 0.0 ||
                !double.IsFinite(weightedDisplacements[group]))
            {
                reason = FormattableString.Invariant(
                    $"group {group}: angleTotal={angleTotals[group]:R} (must be finite and positive), weightedDisplacement={weightedDisplacements[group]:R} (must be finite)");
                return false;
            }

            double delta = weightedDisplacements[group] / angleTotals[group];
            double weight = effectiveWeights[group];
            Vector3d normal = weightedNormals[group];
            double normalLength = normal.Length;
            bool zeroMotion = weight == 0.0 || delta == 0.0;
            if (!double.IsFinite(normalLength) || normalLength <= 0.0)
            {
                if (!zeroMotion)
                {
                    reason = FormattableString.Invariant(
                        $"group {group}: weighted normal length is {normalLength:R} while the motion is not zero");
                    return false;
                }

                displacements[group] = Vector3d.Zero;
                continue;
            }

            normal /= normalLength;
            displacements[group] = normal * (weight * delta);
            if (!MeshDisplacement.IsFinite(displacements[group]))
            {
                reason = FormattableString.Invariant($"group {group}: the resolved displacement is not finite");
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// The existing final application: duplicate the source and move every copy by its own location's
    /// shared vector. Shared unchanged by the legacy and spatial routes.
    /// </summary>
    internal static bool TryApplyDisplacements(
        Mesh source,
        int[] vertexGroups,
        Vector3d[] displacements,
        out Mesh? result,
        out string? reason,
        bool[]? sourceTargetForGroup = null,
        Vector3d[]? sourcePositionForGroup = null)
    {
        result = null;
        reason = null;
        Mesh? duplicate = source.DuplicateMesh();
        if (duplicate is null)
        {
            reason = "source.DuplicateMesh() returned null";
            return false;
        }

        bool completed = false;
        try
        {
            for (int vertexIndex = 0; vertexIndex < source.Vertices.Count; vertexIndex++)
            {
                int group = vertexGroups[vertexIndex];
                Point3d point = (sourceTargetForGroup is not null &&
                                 sourcePositionForGroup is not null &&
                                 sourceTargetForGroup[group])
                    ? new Point3d(
                        sourcePositionForGroup[group].X,
                        sourcePositionForGroup[group].Y,
                        sourcePositionForGroup[group].Z)
                    : source.Vertices.Point3dAt(vertexIndex);
                Vector3d displacement = displacements[group];
                double x = point.X + displacement.X;
                double y = point.Y + displacement.Y;
                double z = point.Z + displacement.Z;
                if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(z) ||
                    Math.Abs(x) > float.MaxValue || Math.Abs(y) > float.MaxValue || Math.Abs(z) > float.MaxValue)
                {
                    reason = FormattableString.Invariant(
                        $"vertex {vertexIndex}: the displaced position ({x:R},{y:R},{z:R}) is not finite or exceeds the Mesh single-precision range");
                    return false;
                }

                duplicate.Vertices.SetVertex(vertexIndex, new Point3d(x, y, z));
            }

            duplicate.FaceNormals.ComputeFaceNormals();
            duplicate.Normals.ComputeNormals();
            if (!duplicate.IsValid)
            {
                // The validity log is the only cheap evidence of WHERE the moved Mesh became invalid; one capped line
                // is enough to tell a NaN-populated vertex from a genuine topology rejection.
                string validityLog = string.Empty;
                _ = duplicate.IsValidWithLog(out validityLog);
                reason = string.IsNullOrWhiteSpace(validityLog)
                    ? "the final displaced Mesh reports IsValid=false"
                    : "the final displaced Mesh reports IsValid=false; reported error: " + Shorten(validityLog, 120);
                return false;
            }

            result = duplicate;
            completed = true;
            return true;
        }
        finally
        {
            if (!completed)
            {
                duplicate.Dispose();
            }
        }
    }

    private static bool AccumulateUvTriangle(
        Mesh mesh,
        TriangleUvs uvs,
        int a,
        int b,
        int c,
        TextureField field,
        TextureNeutral neutral,
        double height,
        int[] groups,
        double[] weightedDisplacements,
        double[] angleTotals,
        Vector3d[] weightedNormals)
    {
        Point3d pa = mesh.Vertices.Point3dAt(a);
        Point3d pb = mesh.Vertices.Point3dAt(b);
        Point3d pc = mesh.Vertices.Point3dAt(c);
        Vector3d ab = pb - pa;
        Vector3d ac = pc - pa;
        Vector3d normal = Vector3d.CrossProduct(ab, ac);
        double normalLength = normal.Length;
        if (!double.IsFinite(normalLength) || normalLength <= 0.0)
        {
            return false;
        }

        normal /= normalLength;
        return TryAccumulateUvCorner(mesh, a, uvs.A, pa, pb, pc, normal, field, neutral, height, groups, weightedDisplacements, angleTotals, weightedNormals)
            && TryAccumulateUvCorner(mesh, b, uvs.B, pb, pc, pa, normal, field, neutral, height, groups, weightedDisplacements, angleTotals, weightedNormals)
            && TryAccumulateUvCorner(mesh, c, uvs.C, pc, pa, pb, normal, field, neutral, height, groups, weightedDisplacements, angleTotals, weightedNormals);
    }

    private static bool TryAccumulateUvCorner(
        Mesh mesh, int vertexIndex, UvPair uv, Point3d origin, Point3d first, Point3d second, Vector3d normal,
        TextureField field, TextureNeutral neutral, double height, int[] groups,
        double[] weightedDisplacements, double[] angleTotals, Vector3d[] weightedNormals)
    {
        Point2f currentUv = mesh.TextureCoordinates[vertexIndex];
        if (uv.U != currentUv.X || uv.V != currentUv.Y || !TryCornerAngle(origin, first, second, out double angle))
        {
            return false;
        }

        double delta;
        try { delta = field.DisplacementAt(uv.U, uv.V, neutral, height); }
        catch (ArgumentOutOfRangeException) { return false; }

        if (!double.IsFinite(delta)) return false;

        int group = groups[vertexIndex];
        weightedDisplacements[group] += angle * delta;
        angleTotals[group] += angle;
        weightedNormals[group] += angle * normal;
        return true;
    }

    /// <summary>The existing IP-04 angle-weighted normal accumulation, shared read-only with quality.</summary>
    internal static bool TryAccumulateAngleWeightedNormals(
        Mesh source,
        int[] vertexGroups,
        double[] angleTotals,
        Vector3d[] weightedNormals) =>
        TryAccumulateAngleWeightedNormals(source, vertexGroups, angleTotals, weightedNormals, out _);

    internal static bool TryAccumulateAngleWeightedNormals(
        Mesh source,
        int[] vertexGroups,
        double[] angleTotals,
        Vector3d[] weightedNormals,
        out string? reason)
    {
        reason = null;
        for (int faceIndex = 0; faceIndex < source.Faces.Count; faceIndex++)
        {
            MeshFace face = source.Faces[faceIndex];
            if (face.IsTriangle)
            {
                if (!AccumulateFaceAngles(source, face.A, face.B, face.C, vertexGroups, angleTotals, weightedNormals,
                        out string? triangleReason))
                {
                    reason = FormattableString.Invariant($"face {faceIndex}: {triangleReason ?? "angle accumulation rejected"}");
                    return false;
                }
            }
            else if (face.IsQuad)
            {
                if (!AccumulateFaceAngles(source, face.A, face.B, face.C, vertexGroups, angleTotals, weightedNormals,
                        out string? firstHalfReason))
                {
                    reason = FormattableString.Invariant(
                        $"face {faceIndex}: {firstHalfReason ?? "angle accumulation rejected"}");
                    return false;
                }

                if (!AccumulateFaceAngles(source, face.A, face.C, face.D, vertexGroups, angleTotals, weightedNormals,
                        out string? secondHalfReason))
                {
                    reason = FormattableString.Invariant(
                        $"face {faceIndex}: {secondHalfReason ?? "angle accumulation rejected"}");
                    return false;
                }
            }
            else
            {
                reason = FormattableString.Invariant($"face {faceIndex} is neither a triangle nor a quad");
                return false;
            }
        }

        return true;
    }

    private static bool AccumulateFaceAngles(
        Mesh mesh,
        int a,
        int b,
        int c,
        int[] groups,
        double[] angleTotals,
        Vector3d[] weightedNormals,
        out string? reason)
    {
        reason = null;
        Point3d pa = mesh.Vertices.Point3dAt(a);
        Point3d pb = mesh.Vertices.Point3dAt(b);
        Point3d pc = mesh.Vertices.Point3dAt(c);
        Vector3d normal = Vector3d.CrossProduct(pb - pa, pc - pa);
        double normalLength = normal.Length;
        if (!double.IsFinite(normalLength) || normalLength <= 0.0)
        {
            reason = FormattableString.Invariant(
                $"face normal is not computable (cross-product length {normalLength:R} at vertices {a},{b},{c})");
            return false;
        }

        normal /= normalLength;
        return TryAccumulateFaceCornerAngle(a, pa, pb, pc, normal, groups, angleTotals, weightedNormals, out reason)
            && TryAccumulateFaceCornerAngle(b, pb, pc, pa, normal, groups, angleTotals, weightedNormals, out reason)
            && TryAccumulateFaceCornerAngle(c, pc, pa, pb, normal, groups, angleTotals, weightedNormals, out reason);
    }

    private static bool TryAccumulateFaceCornerAngle(
        int vertexIndex, Point3d origin, Point3d first, Point3d second, Vector3d normal,
        int[] groups, double[] angleTotals, Vector3d[] weightedNormals, out string? reason)
    {
        if (!TryCornerAngle(origin, first, second, out double angle))
        {
            reason = FormattableString.Invariant(
                $"vertex {vertexIndex} angle is zero or non-finite at ({origin.X:R},{origin.Y:R},{origin.Z:R})");
            return false;
        }

        int group = groups[vertexIndex];
        angleTotals[group] += angle;
        weightedNormals[group] += angle * normal;
        reason = null;
        return true;
    }

    private static bool TryCornerAngle(Point3d origin, Point3d first, Point3d second, out double angle)
    {
        angle = 0.0;
        Vector3d left = first - origin;
        Vector3d right = second - origin;
        double leftLength = left.Length;
        double rightLength = right.Length;
        if (!double.IsFinite(leftLength) || !double.IsFinite(rightLength) || leftLength <= 0.0 || rightLength <= 0.0)
        {
            return false;
        }

        left /= leftLength;
        right /= rightLength;
        double cosine = Vector3d.Multiply(left, right);
        double sine = Vector3d.CrossProduct(left, right).Length;
        if (!double.IsFinite(cosine) || !double.IsFinite(sine))
        {
            return false;
        }

        angle = Math.Atan2(sine, cosine);
        return double.IsFinite(angle) && angle > 0.0;
    }

    /// <summary>Legacy source validity: finite positions and finite per-vertex texture coordinates.</summary>
    private static bool IsValidSource(Mesh mesh)
    {
        if (!MeshDisplacement.IsValidSpatialSource(mesh))
        {
            return false;
        }

        for (int index = 0; index < mesh.Vertices.Count; index++)
        {
            Point2f uv = mesh.TextureCoordinates[index];
            if (!float.IsFinite(uv.X) || !float.IsFinite(uv.Y))
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// The one line every TryApplySpatial rejection carries: it settles whether the Mesh was invalid or merely
    /// carried non-finite coordinates, so a bare "returned false" never leaves that question open.
    /// </summary>
    internal static string DescribeSourceState(Mesh source)
    {
        int nonFinite = 0;
        for (int index = 0; index < source.Vertices.Count; index++)
        {
            Point3d point = source.Vertices.Point3dAt(index);
            if (!double.IsFinite(point.X) || !double.IsFinite(point.Y) || !double.IsFinite(point.Z))
            {
                nonFinite++;
            }
        }

        return FormattableString.Invariant(
            $"mesh vertices={source.Vertices.Count}, triangles={TriangleCount(source)}, IsValid={source.IsValid}, nonFiniteVertices={nonFinite}");
    }

    internal static string Shorten(string text, int maxLength) =>
        text.Length <= maxLength ? text : string.Concat(text.AsSpan(0, maxLength), "...");

    internal static int TriangleCount(Mesh mesh)
    {
        int count = 0;
        for (int index = 0; index < mesh.Faces.Count; index++)
        {
            MeshFace face = mesh.Faces[index];
            if (!face.IsTriangle && !face.IsQuad)
            {
                return -1;
            }

            count += face.IsTriangle ? 1 : 2;
        }

        return count;
    }

}
