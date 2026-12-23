#pragma warning disable CS1591

using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Application;

internal enum CapTriangleOrientation : sbyte
{
    NegativeInverted = -1,
    CollinearDegenerate = 0,
    PositiveValid = 1,
}

/// <summary>
/// Three-tier pre-expansion station &amp; triangle budget contract for circular cylinder rim construction (#1784, F14-04):
/// <list type="number">
/// <item><description><see cref="AbsoluteSafetyStationCeiling"/>: hard constructible station cap (<c>1,000,000</c>);</description></item>
/// <item><description><see cref="PerRimAllocationBudget"/>: station budget allocated to the current rim loop;</description></item>
/// <item><description><see cref="FinalMeshTotalTriangleBudget"/>: total output mesh triangle budget minus <see cref="AlreadyCommittedMeshTriangles"/>.</description></item>
/// </list>
/// </summary>
internal readonly record struct RimStationBudgetSpec(
    int AbsoluteSafetyStationCeiling,
    int PerRimAllocationBudget,
    int FinalMeshTotalTriangleBudget,
    int AlreadyCommittedMeshTriangles = 0,
    int MinTrianglesPerRimStation = 2)
{
    internal static RimStationBudgetSpec FromDemandOptions(
        int maxOutputTriangles,
        int alreadyCommittedTriangles = 0,
        int minTrianglesPerRimStation = 2) =>
        new(
            AbsoluteSafetyStationCeiling: CylinderRimArcBuilder.MaxConstructibleRimStations,
            PerRimAllocationBudget: Math.Max(
                CylinderRimArcBuilder.MinUniformRimStations,
                Math.Min(CylinderRimArcBuilder.MaxConstructibleRimStations, maxOutputTriangles / 2)),
            FinalMeshTotalTriangleBudget: maxOutputTriangles,
            AlreadyCommittedMeshTriangles: Math.Max(0, alreadyCommittedTriangles),
            MinTrianglesPerRimStation: Math.Max(1, minTrianglesPerRimStation));
}

/// <summary>
/// Pre-construction circular rim arc-step calculator, pre-expansion three-tier budget station builder,
/// canonical periodic half-open angle wrapper, and 3-state 2D + world-space <c>Point3f</c> (<c>float32</c>)
/// orientation classifier for closed cylinder end-cap clipping and lateral rim compatibility (Refs #1784, C-A, F14-04).
/// </summary>
internal static class CylinderRimArcBuilder
{
    internal const int MinUniformRimStations = 16;
    internal const int MaxConstructibleRimStations = 1_000_000;
    private const double TwoPi = 2.0 * Math.PI;
    private const double MaxTexelRadialChordShiftFraction = 0.05;

    internal static double WrapThetaIntoHalfOpen(double rawTheta, double thetaStart)
    {
        if (!double.IsFinite(rawTheta) || !double.IsFinite(thetaStart))
        {
            throw new ArgumentOutOfRangeException(nameof(rawTheta), rawTheta, "Angles must be finite.");
        }

        double rel = rawTheta - thetaStart;
        rel -= TwoPi * Math.Floor(rel / TwoPi);
        if (rel >= TwoPi) rel -= TwoPi;
        if (rel < 0.0) rel += TwoPi;
        double wrapped = thetaStart + rel;
        if (wrapped >= thetaStart + TwoPi || wrapped < thetaStart)
        {
            return thetaStart;
        }

        return wrapped;
    }

    internal static double ComputeMaxCircularRimArcStepS(
        double radiusMm,
        double contractAllowanceMm,
        double minCapTexelPitchMm,
        bool allowUnboundedStationCount = false)
    {
        if (!double.IsFinite(radiusMm) || radiusMm <= 0.0)
        {
            throw new ArgumentOutOfRangeException(nameof(radiusMm), radiusMm, "Cylinder radius must be positive and finite.");
        }

        if (!double.IsFinite(contractAllowanceMm) || contractAllowanceMm <= 0.0)
        {
            throw new ArgumentOutOfRangeException(nameof(contractAllowanceMm), contractAllowanceMm, "Contract allowance must be positive and finite.");
        }

        if (double.IsNaN(minCapTexelPitchMm) || minCapTexelPitchMm <= 0.0)
        {
            throw new ArgumentOutOfRangeException(nameof(minCapTexelPitchMm), minCapTexelPitchMm, "Minimum cap texel pitch must be positive (or +Infinity when unbounded).");
        }

        double effectiveSagMm = double.IsFinite(minCapTexelPitchMm)
            ? Math.Min(0.5 * contractAllowanceMm, MaxTexelRadialChordShiftFraction * minCapTexelPitchMm)
            : 0.5 * contractAllowanceMm;

        // Exact half-angle identity: 1 - cos(dTheta / 2) = 2 * sin^2(dTheta / 4) = effectiveSagMm / radiusMm
        // => sin(dTheta / 4) = sqrt(effectiveSagMm / (2 * radiusMm)), avoiding 1 - cos(x) catastrophic cancellation.
        double halfAngleSinSq = Math.Min(0.25, effectiveSagMm / (2.0 * radiusMm));
        if (!(halfAngleSinSq > 0.0) || !double.IsFinite(halfAngleSinSq))
        {
            throw new ArgumentOutOfRangeException(
                nameof(minCapTexelPitchMm),
                minCapTexelPitchMm,
                "Effective sagitta underflowed double precision relative to cylinder radius.");
        }

        double maxStepTheta = Math.Min(Math.PI / 3.0, 4.0 * Math.Asin(Math.Sqrt(halfAngleSinSq)));
        double maxStepS = radiusMm * maxStepTheta;
        if (!(maxStepS > 0.0) || !double.IsFinite(maxStepS))
        {
            throw new ArgumentOutOfRangeException(nameof(radiusMm), radiusMm, "Computed circular rim arc step is non-positive or non-finite.");
        }

        if (!allowUnboundedStationCount)
        {
            double requiredStations = Math.Ceiling((TwoPi * radiusMm) / maxStepS);
            if (!double.IsFinite(requiredStations) || requiredStations > MaxConstructibleRimStations)
            {
                throw new ArgumentOutOfRangeException(
                    nameof(minCapTexelPitchMm),
                    minCapTexelPitchMm,
                    $"Required circular rim station count ({requiredStations:G6}) exceeds fail-closed ceiling ({MaxConstructibleRimStations}).");
            }
        }

        return maxStepS;
    }

    internal static bool TryComputeMaxCircularRimArcStepS(
        double radiusMm,
        double contractAllowanceMm,
        double minCapTexelPitchMm,
        int maxConstructibleStations,
        out double maxStepS,
        out string? failureDetail)
    {
        maxStepS = 0.0;
        failureDetail = null;
        if (maxConstructibleStations < MinUniformRimStations)
        {
            failureDetail = $"Maximum constructible rim station ceiling ({maxConstructibleStations}) is below minimum ({MinUniformRimStations}).";
            return false;
        }

        try
        {
            maxStepS = ComputeMaxCircularRimArcStepS(radiusMm, contractAllowanceMm, minCapTexelPitchMm, allowUnboundedStationCount: true);
        }
        catch (ArgumentOutOfRangeException ex)
        {
            failureDetail = ex.Message;
            return false;
        }

        double requiredUniform = Math.Ceiling((TwoPi * radiusMm) / maxStepS);
        if (!double.IsFinite(requiredUniform) || requiredUniform > maxConstructibleStations)
        {
            failureDetail = $"Required circular rim station count ({requiredUniform:G6}) exceeds fail-closed budget ceiling ({maxConstructibleStations}).";
            maxStepS = 0.0;
            return false;
        }

        return true;
    }

    /// <summary>
    /// Deduplicates sorted anchor rim stations on <c>[sMin, sMax)</c>, pre-counts exact per-span subdivisions
    /// <c>n_i = max(1, ceil((s_{i+1} - s_i) / s_max))</c> and <c>N_rim = sum(n_i)</c>, and validates all three
    /// budget tiers BEFORE allocating or populating the expanded station list (F14-04).
    /// </summary>
    internal static bool TryExpandMergedRimStationsWithinBudget(
        IReadOnlyList<double> lateralStationsS,
        IReadOnlyList<double> cornerStationsS,
        double sMin,
        double sMax,
        double mergeTolS,
        double radiusMm,
        double contractAllowanceMm,
        double minCapTexelPitchMm,
        in RimStationBudgetSpec budget,
        out List<double> expandedStationsS,
        out long requiredStationCount,
        out string? failureDetail)
    {
        expandedStationsS = new List<double>(0);
        requiredStationCount = 0;
        failureDetail = null;

        if (!double.IsFinite(sMin) || !double.IsFinite(sMax) || !(sMax > sMin) || !double.IsFinite(mergeTolS) || mergeTolS < 0.0)
        {
            failureDetail = "Circular rim arc-length domain [sMin, sMax) or merge tolerance is invalid.";
            return false;
        }

        double maxStepS;
        try
        {
            maxStepS = ComputeMaxCircularRimArcStepS(radiusMm, contractAllowanceMm, minCapTexelPitchMm, allowUnboundedStationCount: true);
        }
        catch (ArgumentOutOfRangeException ex)
        {
            failureDetail = ex.Message;
            return false;
        }

        var rawAnchors = new List<double>(lateralStationsS.Count + cornerStationsS.Count + 2) { sMin };
        for (int i = 0; i < lateralStationsS.Count; i++)
        {
            double s = lateralStationsS[i];
            if (s > sMin + mergeTolS && s < sMax - mergeTolS)
            {
                rawAnchors.Add(s);
            }
        }

        for (int i = 0; i < cornerStationsS.Count; i++)
        {
            double cs = cornerStationsS[i];
            if (cs > sMin + mergeTolS && cs < sMax - mergeTolS)
            {
                rawAnchors.Add(cs);
            }
        }

        rawAnchors.Sort();
        var uniqueAnchors = new List<double>(rawAnchors.Count) { sMin };
        for (int i = 0; i < rawAnchors.Count; i++)
        {
            if (rawAnchors[i] - uniqueAnchors[^1] > mergeTolS && sMax - rawAnchors[i] > mergeTolS)
            {
                uniqueAnchors.Add(rawAnchors[i]);
            }
        }

        int anchorCount = uniqueAnchors.Count;
        var subCounts = new int[anchorCount];
        long totalStations = 0;
        int safetyCap = Math.Min(MaxConstructibleRimStations, Math.Max(0, budget.AbsoluteSafetyStationCeiling));

        for (int i = 0; i < anchorCount; i++)
        {
            double a = uniqueAnchors[i];
            double b = i + 1 < anchorCount ? uniqueAnchors[i + 1] : sMax;
            double span = b - a;
            long segs = 1;
            if (span > maxStepS)
            {
                double rawSegs = Math.Ceiling(span / maxStepS);
                if (!double.IsFinite(rawSegs) || rawSegs > MaxConstructibleRimStations)
                {
                    requiredStationCount = long.MaxValue;
                    failureDetail = $"Rim arc span subdivision ({rawSegs:G6}) exceeded absolute safety ceiling ({safetyCap}) before allocation.";
                    return false;
                }

                segs = Math.Max(2L, (long)rawSegs);
            }

            totalStations += segs;
            requiredStationCount = totalStations;

            if (totalStations > safetyCap)
            {
                failureDetail = $"Pre-expansion rim station count ({totalStations}) exceeds Tier-1 absolute safety ceiling ({safetyCap}).";
                return false;
            }

            if (totalStations > budget.PerRimAllocationBudget)
            {
                failureDetail = $"Pre-expansion rim station count ({totalStations}) exceeds Tier-2 per-rim allocation budget ({budget.PerRimAllocationBudget}).";
                return false;
            }

            subCounts[i] = (int)segs;
        }

        long minRimTriangles = totalStations * Math.Max(1L, budget.MinTrianglesPerRimStation);
        if ((long)budget.AlreadyCommittedMeshTriangles + minRimTriangles > budget.FinalMeshTotalTriangleBudget)
        {
            failureDetail = $"Pre-expansion rim triangle demand ({budget.AlreadyCommittedMeshTriangles} + {minRimTriangles}) exceeds Tier-3 final mesh triangle budget ({budget.FinalMeshTotalTriangleBudget}).";
            return false;
        }

        var refined = new List<double>((int)totalStations);
        for (int i = 0; i < anchorCount; i++)
        {
            double a = uniqueAnchors[i];
            double b = i + 1 < anchorCount ? uniqueAnchors[i + 1] : sMax;
            refined.Add(a);
            int n = subCounts[i];
            if (n > 1)
            {
                double span = b - a;
                for (int k = 1; k < n; k++)
                {
                    refined.Add(a + (span * k / n));
                }
            }
        }

        expandedStationsS = refined;
        return true;
    }

    internal static int ComputeRequiredUniformRimStationCount(
        double radiusMm,
        double contractAllowanceMm,
        double minCapTexelPitchMm)
    {
        double maxStepS = ComputeMaxCircularRimArcStepS(radiusMm, contractAllowanceMm, minCapTexelPitchMm, allowUnboundedStationCount: false);
        int rawCount = (int)Math.Ceiling((TwoPi * radiusMm) / maxStepS);
        return Math.Max(MinUniformRimStations, rawCount);
    }

    internal static CapTriangleOrientation ClassifyClippedCapTriangle(
        in (double X, double Y) a,
        in (double X, double Y) b,
        in (double X, double Y) c,
        double clipRadiusMm)
    {
        if (!double.IsFinite(clipRadiusMm) || clipRadiusMm <= 0.0)
        {
            throw new ArgumentOutOfRangeException(nameof(clipRadiusMm), clipRadiusMm, "Clip radius must be positive and finite.");
        }

        double twiceArea = ((b.X - a.X) * (c.Y - a.Y)) - ((b.Y - a.Y) * (c.X - a.X));
        double zeroTwiceAreaEps = Math.Max(double.Epsilon, 1e-15 * clipRadiusMm * clipRadiusMm);
        if (!double.IsFinite(twiceArea) || Math.Abs(twiceArea) <= zeroTwiceAreaEps)
        {
            return CapTriangleOrientation.CollinearDegenerate;
        }

        return twiceArea < 0.0
            ? CapTriangleOrientation.NegativeInverted
            : CapTriangleOrientation.PositiveValid;
    }

    /// <summary>
    /// Classifies 2D signed twice-area after <c>float32</c> quantization (both inverted and zero-area degenerate).
    /// </summary>
    internal static CapTriangleOrientation ClassifyFloat32QuantizedCapTriangle(
        in (double X, double Y) a,
        in (double X, double Y) b,
        in (double X, double Y) c)
    {
        double ax = (float)a.X;
        double ay = (float)a.Y;
        double bx = (float)b.X;
        double by = (float)b.Y;
        double cx = (float)c.X;
        double cy = (float)c.Y;
        double twiceArea32 = ((bx - ax) * (cy - ay)) - ((by - ay) * (cx - ax));
        if (!double.IsFinite(twiceArea32) || twiceArea32 == 0.0)
        {
            return CapTriangleOrientation.CollinearDegenerate;
        }

        return twiceArea32 < 0.0
            ? CapTriangleOrientation.NegativeInverted
            : CapTriangleOrientation.PositiveValid;
    }

    /// <summary>
    /// Classifies 3D world-space <c>Point3f</c> (<c>float32</c>) quantized cap triangle orientation along
    /// <paramref name="unitNormal"/> so large world-origin translations cannot collapse or invert stored Rhino faces.
    /// </summary>
    internal static CapTriangleOrientation ClassifyWorldFloat32CapTriangle(
        in (double X, double Y, double Z) a,
        in (double X, double Y, double Z) b,
        in (double X, double Y, double Z) c,
        in (double X, double Y, double Z) unitNormal)
    {
        double ax = (float)a.X, ay = (float)a.Y, az = (float)a.Z;
        double bx = (float)b.X, by = (float)b.Y, bz = (float)b.Z;
        double cx = (float)c.X, cy = (float)c.Y, cz = (float)c.Z;

        double ux = bx - ax, uy = by - ay, uz = bz - az;
        double vx = cx - ax, vy = cy - ay, vz = cz - az;
        double nx = (uy * vz) - (uz * vy);
        double ny = (uz * vx) - (ux * vz);
        double nz = (ux * vy) - (uy * vx);
        double signedTwiceArea32 = (nx * unitNormal.X) + (ny * unitNormal.Y) + (nz * unitNormal.Z);
        if (!double.IsFinite(signedTwiceArea32) || signedTwiceArea32 == 0.0)
        {
            return CapTriangleOrientation.CollinearDegenerate;
        }

        return signedTwiceArea32 < 0.0
            ? CapTriangleOrientation.NegativeInverted
            : CapTriangleOrientation.PositiveValid;
    }
}
