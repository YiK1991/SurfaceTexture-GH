using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>Crease and corner miter plane displacement solver shared by spatial displacement and crease assembly.</summary>
internal static class MiterDisplacementSolver
{
    internal static bool TrySolveGroupMiterDisplacement(
        SpatialProjectionPlacement placement,
        SpatialProjectionField spatialField,
        TextureNeutral neutral,
        double height,
        double effectiveWeight,
        IReadOnlyList<Vector3d> sourcePositionsByVertex,
        IReadOnlyList<Vector3d> sourceNormalsByVertex,
        IReadOnlyList<int> members,
        Vector3d basePoint,
        out Vector3d resolvedVector,
        out string? reason)
    {
        resolvedVector = Vector3d.Zero;
        reason = null;
        if (members.Count == 0)
        {
            reason = "the crease/corner group has no member vertices";
            return false;
        }

        if (!double.IsFinite(effectiveWeight))
        {
            reason = FormattableString.Invariant($"effectiveWeight is not finite: {effectiveWeight:R}");
            return false;
        }

        if (!MeshDisplacement.IsFinite(basePoint))
        {
            reason = "the location's base point is not finite";
            return false;
        }

        // Cluster member vertices by distinct unit normal direction so each CAD face incident to the crease/corner
        // samples its own projection direction and contributes one plane equation n_k . delta = h_k.
        var clusterNormals = new List<Vector3d>(4);
        var clusterPosSums = new List<Vector3d>(4);
        var clusterCounts = new List<int>(4);
        for (int i = 0; i < members.Count; i++)
        {
            int v = members[i];
            Vector3d n = sourceNormalsByVertex[v];
            if (!MeshDisplacement.SourceNormalIsUsable(n))
            {
                reason = FormattableString.Invariant($"crease member vertex {v} has no usable source normal");
                return false;
            }

            n /= n.Length;
            Vector3d p = sourcePositionsByVertex[v];
            int matched = -1;
            for (int c = 0; c < clusterNormals.Count; c++)
            {
                if (Vector3d.Multiply(clusterNormals[c], n) >= 0.999)
                {
                    matched = c;
                    break;
                }
            }

            if (matched >= 0)
            {
                clusterPosSums[matched] += p;
                clusterCounts[matched]++;
            }
            else
            {
                clusterNormals.Add(n);
                clusterPosSums.Add(p);
                clusterCounts.Add(1);
            }
        }

        if (clusterNormals.Count == 0)
        {
            reason = "no distinct source normal direction survived clustering";
            return false;
        }

        var heights = new double[clusterNormals.Count];
        double maxAbsHeight = 0.0;
        double maxBasePointOffset = 0.0;
        for (int c = 0; c < clusterNormals.Count; c++)
        {
            Vector3d avgPos = clusterPosSums[c] / clusterCounts[c];
            if (!MeshDisplacement.TrySampleGroup(placement, spatialField, neutral, height, avgPos, clusterNormals[c],
                    out double h, out string? clusterSampleReason))
            {
                reason = FormattableString.Invariant(
                    $"normal cluster {c} of {clusterNormals.Count} could not be sampled: {clusterSampleReason ?? "unknown"}");
                return false;
            }

            // The location moves from ONE base point, so a side whose own P0 sits elsewhere satisfies its own plane
            // n . (X - P0) = h only when that offset is part of its equation. This keeps every side at the height the
            // caller asked for even when the grouping gate admitted a spread inside the document tolerance.
            Vector3d offset = avgPos - basePoint;
            double correction = Vector3d.Multiply(clusterNormals[c], offset);
            heights[c] = h + correction;
            maxAbsHeight = Math.Max(maxAbsHeight, Math.Abs(heights[c]));
            maxBasePointOffset = Math.Max(maxBasePointOffset, Math.Abs(correction));
        }

        if (!TrySolveMiterPlanes(clusterNormals, heights, maxAbsHeight, out Vector3d miter))
        {
            reason = FormattableString.Invariant(
                $"the {clusterNormals.Count}-plane Miter system was refused (max |height|={maxAbsHeight:R}, largest per-side P0 offset from the base point={maxBasePointOffset:R})");
            return false;
        }

        resolvedVector = miter * effectiveWeight;
        if (!MeshDisplacement.IsFinite(resolvedVector))
        {
            reason = "the resolved Miter vector is not finite";
            return false;
        }

        return true;
    }

    // The damping constant of the general normal-equation path: (N^T N + MiterDamping I) delta = N^T h.
    private const double MiterDamping = 1e-3;

    // Relative residual allowed for the closed-form m <= 3 solves: they differ from the exact face planes only
    // by double rounding. 1e-6 of the largest sampled height is far above that rounding and far below the
    // O(maxAbsHeight) error a length clamp hides.
    private const double ExactMiterResidualRelativeTolerance = 1e-6;

    // Relative residual allowed for the damped normal equations (N^T N + 1e-3 I) delta = N^T h: the damping that
    // stabilises the weakest rank direction also leaves a residual of order damping * |delta|, so the bound is
    // ten times the damping (1 % of the largest height). It is a constraint bound, never a length budget.
    private const double DampedMiterResidualRelativeTolerance = 10.0 * MiterDamping;

    private const double MiterResidualAbsoluteFloor = 1e-9;

    internal static bool TrySolveMiterPlanes(
        IReadOnlyList<Vector3d> normals,
        double[] heights,
        double maxAbsHeight,
        out Vector3d miter)
    {
        return TrySolveMiterPlanes(normals, heights, maxAbsHeight, out miter, out _);
    }

    /// <summary>
    /// Solves N * delta = h and accepts the result only when it satisfies every face plane n_i . delta = h_i
    /// within a tolerance. The vector's length is not a constraint: scaling it to a budget would break the
    /// heights the caller asked for, so a miss is refused and the caller falls back to its weighted normal.
    /// </summary>
    internal static bool TrySolveMiterPlanes(
        IReadOnlyList<Vector3d> normals,
        double[] heights,
        double maxAbsHeight,
        out Vector3d miter,
        out double maxResidual)
    {
        miter = Vector3d.Zero;
        maxResidual = 0.0;
        if (maxAbsHeight == 0.0)
        {
            return true;
        }

        int m = normals.Count;
        double exactTolerance = ExactMiterResidualTolerance(maxAbsHeight);
        if (m == 1)
        {
            miter = normals[0] * heights[0];
            return MeshDisplacement.IsFinite(miter) &&
                   TryVerifyMiterResiduals(normals, heights, miter, exactTolerance, out _, out maxResidual);
        }

        if (m == 2)
        {
            Vector3d n0 = normals[0];
            Vector3d n1 = normals[1];
            double h0 = heights[0];
            double h1 = heights[1];
            double dot = Vector3d.Multiply(n0, n1);
            double denom = 1.0 - (dot * dot);
            if (denom > 0.02)
            {
                double a0 = (h0 - (dot * h1)) / denom;
                double a1 = (h1 - (dot * h0)) / denom;
                miter = (n0 * a0) + (n1 * a1);
                if (MeshDisplacement.IsFinite(miter))
                {
                    return TryVerifyMiterResiduals(
                        normals, heights, miter, exactTolerance, out _, out maxResidual);
                }
            }
        }

        if (m == 3)
        {
            Vector3d n0 = normals[0];
            Vector3d n1 = normals[1];
            Vector3d n2 = normals[2];
            Vector3d c12 = Vector3d.CrossProduct(n1, n2);
            double det = Vector3d.Multiply(n0, c12);
            if (Math.Abs(det) > 0.02)
            {
                Vector3d c20 = Vector3d.CrossProduct(n2, n0);
                Vector3d c01 = Vector3d.CrossProduct(n0, n1);
                miter = ((c12 * heights[0]) + (c20 * heights[1]) + (c01 * heights[2])) / det;
                if (MeshDisplacement.IsFinite(miter))
                {
                    return TryVerifyMiterResiduals(
                        normals, heights, miter, exactTolerance, out _, out maxResidual);
                }
            }
        }

        // General damped normal equations (N^T N + lambda I) delta = N^T h for m >= 4 or near-singular creases.
        const double damping = MiterDamping;
        double a00 = damping, a01 = 0.0, a02 = 0.0;
        double a11 = damping, a12 = 0.0, a22 = damping;
        double b0 = 0.0, b1 = 0.0, b2 = 0.0;
        for (int i = 0; i < m; i++)
        {
            Vector3d n = normals[i];
            double h = heights[i];
            a00 += n.X * n.X;
            a01 += n.X * n.Y;
            a02 += n.X * n.Z;
            a11 += n.Y * n.Y;
            a12 += n.Y * n.Z;
            a22 += n.Z * n.Z;
            b0 += n.X * h;
            b1 += n.Y * h;
            b2 += n.Z * h;
        }

        double cof00 = (a11 * a22) - (a12 * a12);
        double cof01 = (a02 * a12) - (a01 * a22);
        double cof02 = (a01 * a12) - (a02 * a11);
        double cof11 = (a00 * a22) - (a02 * a02);
        double cof12 = (a01 * a02) - (a00 * a12);
        double cof22 = (a00 * a11) - (a01 * a01);
        double sysDet = (a00 * cof00) + (a01 * cof01) + (a02 * cof02);
        if (!double.IsFinite(sysDet) || Math.Abs(sysDet) <= 1e-12)
        {
            return false;
        }

        double rx = ((cof00 * b0) + (cof01 * b1) + (cof02 * b2)) / sysDet;
        double ry = ((cof01 * b0) + (cof11 * b1) + (cof12 * b2)) / sysDet;
        double rz = ((cof02 * b0) + (cof12 * b1) + (cof22 * b2)) / sysDet;
        miter = new Vector3d(rx, ry, rz);
        if (!MeshDisplacement.IsFinite(miter))
        {
            return false;
        }

        return TryVerifyMiterResiduals(
            normals, heights, miter, DampedMiterResidualTolerance(maxAbsHeight), out _, out maxResidual);
    }

    /// <summary>
    /// Checks n_i . delta = h_i for every face and reports the largest miss. A Miter is accepted only when the
    /// planes are satisfied within the tolerance; the vector's length is never part of the decision.
    /// </summary>
    internal static bool TryVerifyMiterResiduals(
        IReadOnlyList<Vector3d> normals,
        double[] heights,
        Vector3d delta,
        double tolerance,
        out int worstIndex,
        out double worstResidual)
    {
        worstIndex = -1;
        worstResidual = 0.0;
        if (!MeshDisplacement.IsFinite(delta) || !double.IsFinite(tolerance) || tolerance < 0.0 ||
            heights.Length < normals.Count)
        {
            return false;
        }

        double worst = 0.0;
        for (int i = 0; i < normals.Count; i++)
        {
            double residual = Vector3d.Multiply(normals[i], delta) - heights[i];
            if (!double.IsFinite(residual))
            {
                return false;
            }

            double magnitude = Math.Abs(residual);
            if (magnitude > worst)
            {
                worst = magnitude;
                worstIndex = i;
            }
        }

        worstResidual = worst;
        return worst <= tolerance;
    }

    internal static double ExactMiterResidualTolerance(double maxAbsHeight) =>
        Math.Max(MiterResidualAbsoluteFloor, maxAbsHeight * ExactMiterResidualRelativeTolerance);

    internal static double DampedMiterResidualTolerance(double maxAbsHeight) =>
        Math.Max(MiterResidualAbsoluteFloor, maxAbsHeight * DampedMiterResidualRelativeTolerance);

}
