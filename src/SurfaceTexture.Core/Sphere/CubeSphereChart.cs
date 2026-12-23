using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Pure Core analytic equiangular/gnomonic CubeSphere geometry construction chart (Doc 53 §3, §7.6, §8
/// and Doc 54 §2, §7). Separates spherical geometry construction from texture mapping without introducing
/// a generic M0 abstraction layer.
/// </summary>
internal static class CubeSphereChart
{
    /// <summary>Maximum absolute angular coordinate <c>pi/4</c> on each equiangular chart.</summary>
    internal const double MaxAbsAngle = Math.PI * 0.25;

    /// <summary>Exact corner Jacobian condition number <c>sqrt(3) ≈ 1.7320508075688772</c>.</summary>
    internal static readonly double CornerConditionNumber = Math.Sqrt(3.0);

    /// <summary>Exact great-circle arc angle <c>arccos(1/3) ≈ 1.2309594173407747 rad</c> along each cube edge.</summary>
    internal static readonly double CubeEdgeGreatCircleArcRadians = Math.Acos(1.0 / 3.0);

    private const double AngleTolerance = 1e-12;
    private static readonly double InvSqrt3 = 1.0 / Math.Sqrt(3.0);

    /// <summary>
    /// Eight unit corner directions indexed by bitmask <c>(sx ? 1 : 0) | (sy ? 2 : 0) | (sz ? 4 : 0)</c>.
    /// </summary>
    internal static readonly CubeSpherePoint3[] SharedCornerUnitDirections =
    {
        new(-InvSqrt3, -InvSqrt3, -InvSqrt3), // 0: (-,-,-)
        new( InvSqrt3, -InvSqrt3, -InvSqrt3), // 1: (+,-,-)
        new(-InvSqrt3,  InvSqrt3, -InvSqrt3), // 2: (-,+,-)
        new( InvSqrt3,  InvSqrt3, -InvSqrt3), // 3: (+,+,-)
        new(-InvSqrt3, -InvSqrt3,  InvSqrt3), // 4: (-,-,+)
        new( InvSqrt3, -InvSqrt3,  InvSqrt3), // 5: (+,-,+)
        new(-InvSqrt3,  InvSqrt3,  InvSqrt3), // 6: (-,+,+)
        new( InvSqrt3,  InvSqrt3,  InvSqrt3), // 7: (+,+,+)
    };

    /// <summary>
    /// Twelve shared great-circle cube edges with exact corner and face adjacency.
    /// </summary>
    internal static readonly CubeSphereEdgeTopology[] SharedEdges =
    {
        // 4 edges varying along X
        new(0,  0, 1, CubeSphereFace.NegativeY, CubeSphereFace.NegativeZ),
        new(1,  2, 3, CubeSphereFace.PositiveY, CubeSphereFace.NegativeZ),
        new(2,  4, 5, CubeSphereFace.NegativeY, CubeSphereFace.PositiveZ),
        new(3,  6, 7, CubeSphereFace.PositiveY, CubeSphereFace.PositiveZ),
        // 4 edges varying along Y
        new(4,  0, 2, CubeSphereFace.NegativeX, CubeSphereFace.NegativeZ),
        new(5,  1, 3, CubeSphereFace.PositiveX, CubeSphereFace.NegativeZ),
        new(6,  4, 6, CubeSphereFace.NegativeX, CubeSphereFace.PositiveZ),
        new(7,  5, 7, CubeSphereFace.PositiveX, CubeSphereFace.PositiveZ),
        // 4 edges varying along Z
        new(8,  0, 4, CubeSphereFace.NegativeX, CubeSphereFace.NegativeY),
        new(9,  1, 5, CubeSphereFace.PositiveX, CubeSphereFace.NegativeY),
        new(10, 2, 6, CubeSphereFace.NegativeX, CubeSphereFace.PositiveY),
        new(11, 3, 7, CubeSphereFace.PositiveX, CubeSphereFace.PositiveY),
    };

    internal static void GetFaceBasis(
        CubeSphereFace face,
        out CubeSpherePoint3 e1,
        out CubeSpherePoint3 e2,
        out CubeSpherePoint3 e3)
    {
        switch (face)
        {
            case CubeSphereFace.PositiveX:
                e1 = new(0.0, 1.0, 0.0);
                e2 = new(0.0, 0.0, 1.0);
                e3 = new(1.0, 0.0, 0.0);
                break;
            case CubeSphereFace.NegativeX:
                e1 = new(0.0, -1.0, 0.0);
                e2 = new(0.0, 0.0, 1.0);
                e3 = new(-1.0, 0.0, 0.0);
                break;
            case CubeSphereFace.PositiveY:
                e1 = new(-1.0, 0.0, 0.0);
                e2 = new(0.0, 0.0, 1.0);
                e3 = new(0.0, 1.0, 0.0);
                break;
            case CubeSphereFace.NegativeY:
                e1 = new(1.0, 0.0, 0.0);
                e2 = new(0.0, 0.0, 1.0);
                e3 = new(0.0, -1.0, 0.0);
                break;
            case CubeSphereFace.PositiveZ:
                e1 = new(1.0, 0.0, 0.0);
                e2 = new(0.0, 1.0, 0.0);
                e3 = new(0.0, 0.0, 1.0);
                break;
            default: // NegativeZ
                e1 = new(1.0, 0.0, 0.0);
                e2 = new(0.0, -1.0, 0.0);
                e3 = new(0.0, 0.0, -1.0);
                break;
        }
    }

    /// <summary>
    /// Lightweight gnomonic position and outward unit-normal evaluation directly from
    /// <c>(u, v) = (tan alpha, tan beta) in [-1, 1]^2</c> with zero <c>Math.Atan</c>,
    /// derivative, metric, or eigenvalue overhead (Doc 54 §7.2).
    /// </summary>
    internal static bool TryEvaluateGnomonicPositionNormal(
        CubeSphereFace face,
        double u,
        double v,
        CubeSpherePoint3 center,
        double radius,
        out CubeSpherePoint3 position,
        out CubeSpherePoint3 unitNormal)
    {
        position = default;
        unitNormal = default;
        if (!center.IsFinite || !double.IsFinite(radius) || !(radius > 0.0) ||
            !double.IsFinite(u) || !double.IsFinite(v) ||
            Math.Abs(u) > 1.0 + AngleTolerance ||
            Math.Abs(v) > 1.0 + AngleTolerance)
        {
            return false;
        }

        double cu = Math.Clamp(u, -1.0, 1.0);
        double cv = Math.Clamp(v, -1.0, 1.0);
        GetFaceBasis(face, out CubeSpherePoint3 e1, out CubeSpherePoint3 e2, out CubeSpherePoint3 e3);
        double invRho = 1.0 / Math.Sqrt(1.0 + (cu * cu) + (cv * cv));
        unitNormal = (e3 + (cu * e1) + (cv * e2)) * invRho;
        position = center + (radius * unitNormal);
        return position.IsFinite && unitNormal.IsFinite;
    }

    internal static bool TryEvaluate(
        CubeSphereFace face,
        double alpha,
        double beta,
        CubeSpherePoint3 center,
        double radius,
        out CubeSphereSample sample)
    {
        sample = default;
        if (!center.IsFinite || !double.IsFinite(radius) || !(radius > 0.0) ||
            !double.IsFinite(alpha) || !double.IsFinite(beta) ||
            Math.Abs(alpha) > MaxAbsAngle + AngleTolerance ||
            Math.Abs(beta) > MaxAbsAngle + AngleTolerance)
        {
            return false;
        }

        double a = Math.Clamp(alpha, -MaxAbsAngle, MaxAbsAngle);
        double b = Math.Clamp(beta, -MaxAbsAngle, MaxAbsAngle);
        return TryEvaluateCore(face, a, b, Math.Tan(a), Math.Tan(b), center, radius, out sample);
    }

    /// <summary>
    /// Evaluates a full <see cref="CubeSphereSample"/> on <paramref name="face"/> directly from
    /// gnomonic coordinates <c>(u, v) = (tan alpha, tan beta) in [-1, 1]^2</c> (Doc 54 §2).
    /// </summary>
    internal static bool TryEvaluateGnomonic(
        CubeSphereFace face,
        double u,
        double v,
        CubeSpherePoint3 center,
        double radius,
        out CubeSphereSample sample)
    {
        sample = default;
        if (!center.IsFinite || !double.IsFinite(radius) || !(radius > 0.0) ||
            !double.IsFinite(u) || !double.IsFinite(v) ||
            Math.Abs(u) > 1.0 + AngleTolerance ||
            Math.Abs(v) > 1.0 + AngleTolerance)
        {
            return false;
        }

        double cu = Math.Clamp(u, -1.0, 1.0);
        double cv = Math.Clamp(v, -1.0, 1.0);
        return TryEvaluateCore(face, Math.Atan(cu), Math.Atan(cv), cu, cv, center, radius, out sample);
    }

    private static bool TryEvaluateCore(
        CubeSphereFace face,
        double a,
        double b,
        double u,
        double v,
        CubeSpherePoint3 center,
        double radius,
        out CubeSphereSample sample)
    {
        sample = default;
        double sec2A = 1.0 + (u * u);
        double sec2B = 1.0 + (v * v);
        double rho2 = 1.0 + (u * u) + (v * v);
        double rho = Math.Sqrt(rho2);

        GetFaceBasis(face, out CubeSpherePoint3 e1, out CubeSpherePoint3 e2, out CubeSpherePoint3 e3);
        double invRho = 1.0 / rho;
        CubeSpherePoint3 n = (e3 + (u * e1) + (v * e2)) * invRho;
        CubeSpherePoint3 p0 = center + (radius * n);

        // dn/du = e1 / rho - (u / rho^2) * n,  dn/dv = e2 / rho - (v / rho^2) * n
        double invRho2 = 1.0 / rho2;
        CubeSpherePoint3 dnDu = (e1 * invRho) - (n * (u * invRho2));
        CubeSpherePoint3 dnDv = (e2 * invRho) - (n * (v * invRho2));
        CubeSpherePoint3 dPda = dnDu * (radius * sec2A);
        CubeSpherePoint3 dPdb = dnDv * (radius * sec2B);

        double r2 = radius * radius;
        double denom = rho2 * rho2;
        double metricE = r2 * (sec2A * sec2A * sec2B) / denom;
        double metricG = r2 * (sec2B * sec2B * sec2A) / denom;
        double metricF = -r2 * (u * v * sec2A * sec2B) / denom;

        double det = Math.Max(0.0, (metricE * metricG) - (metricF * metricF));
        double areaElement = Math.Sqrt(det);
        double trace = metricE + metricG;
        double diff = metricE - metricG;
        double disc = Math.Sqrt(Math.Max(0.0, (diff * diff) + (4.0 * metricF * metricF)));
        double lambdaMax = 0.5 * (trace + disc);
        double lambdaMin = 0.5 * (trace - disc);
        if (!(lambdaMin > 0.0) || !double.IsFinite(lambdaMax) || !double.IsFinite(areaElement))
        {
            return false;
        }

        double conditionNumber = Math.Sqrt(lambdaMax / lambdaMin);
        sample = new CubeSphereSample(
            face, a, b, u, v, p0, n, dPda, dPdb,
            metricE, metricF, metricG, areaElement, conditionNumber);
        return true;
    }

    /// <summary>
    /// Projects a unit normal direction onto an explicit <paramref name="face"/> using that chart's
    /// local basis: <c>alpha = atan2(N·e1, N·e3)</c>, <c>beta = atan2(N·e2, N·e3)</c> (Doc 53 §8 / §6.1).
    /// Unlike <see cref="TryProjectInverse"/>, this resolves shared great-circle edge stations and
    /// 3-face corners unambiguously on every adjacent chart.
    /// </summary>
    internal static bool TryProjectOntoFace(
        CubeSphereFace face,
        CubeSpherePoint3 unitNormal,
        out double alpha,
        out double beta)
    {
        alpha = 0.0;
        beta = 0.0;
        if (!unitNormal.IsFinite)
        {
            return false;
        }

        double lenSq = unitNormal.LengthSquared;
        if (!(lenSq > 0.0) || !double.IsFinite(lenSq))
        {
            return false;
        }

        GetFaceBasis(face, out CubeSpherePoint3 e1, out CubeSpherePoint3 e2, out CubeSpherePoint3 e3);
        double ne3 = CubeSpherePoint3.Dot(unitNormal, e3);
        if (!(ne3 > 0.0))
        {
            return false;
        }

        double rawAlpha = Math.Atan2(CubeSpherePoint3.Dot(unitNormal, e1), ne3);
        double rawBeta = Math.Atan2(CubeSpherePoint3.Dot(unitNormal, e2), ne3);
        if (!double.IsFinite(rawAlpha) || !double.IsFinite(rawBeta) ||
            Math.Abs(rawAlpha) > MaxAbsAngle + AngleTolerance ||
            Math.Abs(rawBeta) > MaxAbsAngle + AngleTolerance)
        {
            return false;
        }

        alpha = Math.Clamp(rawAlpha, -MaxAbsAngle, MaxAbsAngle);
        beta = Math.Clamp(rawBeta, -MaxAbsAngle, MaxAbsAngle);
        return true;
    }

    /// <summary>
    /// Projects a unit normal direction onto an explicit <paramref name="face"/> directly in
    /// gnomonic coordinates <c>(u, v) = (N·e1 / N·e3, N·e2 / N·e3) in [-1, 1]^2</c> with zero
    /// <c>Math.Atan2</c> overhead.
    /// </summary>
    internal static bool TryProjectOntoFaceGnomonic(
        CubeSphereFace face,
        CubeSpherePoint3 unitNormal,
        out double u,
        out double v)
    {
        u = 0.0;
        v = 0.0;
        if (!unitNormal.IsFinite)
        {
            return false;
        }

        GetFaceBasis(face, out CubeSpherePoint3 e1, out CubeSpherePoint3 e2, out CubeSpherePoint3 e3);
        double ne3 = CubeSpherePoint3.Dot(unitNormal, e3);
        if (!(ne3 > 0.0))
        {
            return false;
        }

        double rawU = CubeSpherePoint3.Dot(unitNormal, e1) / ne3;
        double rawV = CubeSpherePoint3.Dot(unitNormal, e2) / ne3;
        if (!double.IsFinite(rawU) || !double.IsFinite(rawV) ||
            Math.Abs(rawU) > 1.0 + AngleTolerance ||
            Math.Abs(rawV) > 1.0 + AngleTolerance)
        {
            return false;
        }

        u = Math.Clamp(rawU, -1.0, 1.0);
        v = Math.Clamp(rawV, -1.0, 1.0);
        return true;
    }

    internal static bool TryProjectInverse(
        CubeSpherePoint3 point,
        CubeSpherePoint3 center,
        out CubeSphereFace face,
        out double alpha,
        out double beta)
    {
        face = CubeSphereFace.PositiveX;
        alpha = 0.0;
        beta = 0.0;
        if (!point.IsFinite || !center.IsFinite)
        {
            return false;
        }

        CubeSpherePoint3 d = point - center;
        double ax = Math.Abs(d.X);
        double ay = Math.Abs(d.Y);
        double az = Math.Abs(d.Z);
        double maxComp = Math.Max(ax, Math.Max(ay, az));
        if (!(maxComp > 0.0) || !double.IsFinite(maxComp))
        {
            return false;
        }

        if (ax >= ay && ax >= az)
        {
            face = d.X >= 0.0 ? CubeSphereFace.PositiveX : CubeSphereFace.NegativeX;
        }
        else if (ay >= ax && ay >= az)
        {
            face = d.Y >= 0.0 ? CubeSphereFace.PositiveY : CubeSphereFace.NegativeY;
        }
        else
        {
            face = d.Z >= 0.0 ? CubeSphereFace.PositiveZ : CubeSphereFace.NegativeZ;
        }

        return TryProjectOntoFace(face, d, out alpha, out beta);
    }

    /// <summary>
    /// Evaluates an exact point along one of the 12 shared great-circle cube edges for <c>s in [0, 1]</c>
    /// via constant-speed spherical linear interpolation (exact arc length <c>R * arccos(1/3)</c>).
    /// </summary>
    internal static bool TryEvaluateSharedEdge(
        int edgeId,
        double s,
        CubeSpherePoint3 center,
        double radius,
        out CubeSpherePoint3 position,
        out CubeSpherePoint3 unitNormal)
    {
        position = default;
        unitNormal = default;
        if ((uint)edgeId >= (uint)SharedEdges.Length ||
            !center.IsFinite || !double.IsFinite(radius) || !(radius > 0.0) ||
            !double.IsFinite(s) || s < -AngleTolerance || s > 1.0 + AngleTolerance)
        {
            return false;
        }

        double t = Math.Clamp(s, 0.0, 1.0);
        CubeSphereEdgeTopology edge = SharedEdges[edgeId];
        CubeSpherePoint3 n0 = SharedCornerUnitDirections[edge.StartCornerId];
        CubeSpherePoint3 n1 = SharedCornerUnitDirections[edge.EndCornerId];
        double omega = CubeEdgeGreatCircleArcRadians;
        double sinOmega = Math.Sin(omega);
        double w0 = Math.Sin((1.0 - t) * omega) / sinOmega;
        double w1 = Math.Sin(t * omega) / sinOmega;
        unitNormal = (n0 * w0) + (n1 * w1);
        double len = unitNormal.Length;
        if (!(len > 0.0) || !double.IsFinite(len))
        {
            return false;
        }

        unitNormal = unitNormal * (1.0 / len);
        position = center + (unitNormal * radius);
        return position.IsFinite;
    }

    /// <summary>
    /// Projects a canonical shared great-circle edge station at arc-fraction <paramref name="s"/>
    /// into the local <c>(alpha, beta)</c> coordinates of <paramref name="face"/> (either <c>FaceA</c> or <c>FaceB</c>).
    /// </summary>
    internal static bool TryEvaluateSharedEdgeInFace(
        int edgeId,
        double s,
        CubeSphereFace face,
        out double alpha,
        out double beta)
    {
        alpha = 0.0;
        beta = 0.0;
        if ((uint)edgeId >= (uint)SharedEdges.Length)
        {
            return false;
        }

        CubeSphereEdgeTopology edge = SharedEdges[edgeId];
        if (edge.FaceA != face && edge.FaceB != face)
        {
            return false;
        }

        if (!TryEvaluateSharedEdge(edgeId, s, new CubeSpherePoint3(0.0, 0.0, 0.0), 1.0, out _, out CubeSpherePoint3 unitN))
        {
            return false;
        }

        return TryProjectOntoFace(face, unitN, out alpha, out beta);
    }

    /// <summary>
    /// Projects one of the 8 shared cube corners onto all three adjacent CubeSphere faces.
    /// </summary>
    internal static bool TryProjectCornerOntoAdjacentFaces(
        int cornerId,
        out (CubeSphereFace Face, double Alpha, double Beta)[] projections)
    {
        projections = Array.Empty<(CubeSphereFace, double, double)>();
        if ((uint)cornerId >= (uint)SharedCornerUnitDirections.Length)
        {
            return false;
        }

        CubeSpherePoint3 unitN = SharedCornerUnitDirections[cornerId];
        var hits = new (CubeSphereFace Face, double Alpha, double Beta)[3];
        int count = 0;
        for (int f = 0; f < 6; f++)
        {
            var face = (CubeSphereFace)f;
            if (TryProjectOntoFace(face, unitN, out double a, out double b))
            {
                if (count >= 3)
                {
                    return false;
                }

                hits[count++] = (face, a, b);
            }
        }

        if (count != 3)
        {
            return false;
        }

        projections = hits;
        return true;
    }
}
