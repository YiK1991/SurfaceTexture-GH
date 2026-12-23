using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Spherical triangle linear-function extrema and 3D vector-error evaluation on the cube-sphere.</summary>
internal static class CubeSphereSphericalTriangle
{
    /// <summary>Deterministic 4-point in-triangle barycentric sample weights matching FinalMeshErrorReport.</summary>
    internal static readonly (double A, double B, double C)[] TriangleErrorSampleWeights =
    {
        (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0),
        (2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0),
        (1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0),
        (1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0),
    };

    /// <summary>
    /// Computes the exact continuous minimum and maximum of an affine spherical function
    /// <c>f(n) = Dot(a, n) + b</c> over the closed spherical triangle defined by unit normals
    /// <c>(n0, n1, n2)</c> and their connecting short great-circle arcs (Doc 54 §7.1 A).
    /// Evaluates the 3 vertices, interior extrema along each of the 3 short great-circle arcs,
    /// and interior extrema <c>±normalize(a)</c> when inside the spherical triangle.
    /// </summary>
    internal static bool TryComputeLinearFunctionExtremaOnSphericalTriangle(
        CubeSpherePoint3 n0,
        CubeSpherePoint3 n1,
        CubeSpherePoint3 n2,
        CubeSpherePoint3 a,
        double b,
        out double minVal,
        out double maxVal)
    {
        minVal = 0.0;
        maxVal = 0.0;
        if (!n0.IsFinite || !n1.IsFinite || !n2.IsFinite || !a.IsFinite || !double.IsFinite(b))
        {
            return false;
        }

        if (!TryComputeOrientedEdgePlaneNormals(n0, n1, n2, out CubeSpherePoint3 k01, out CubeSpherePoint3 k12, out CubeSpherePoint3 k20))
        {
            return false;
        }

        double v0 = CubeSpherePoint3.Dot(a, n0) + b;
        double v1 = CubeSpherePoint3.Dot(a, n1) + b;
        double v2 = CubeSpherePoint3.Dot(a, n2) + b;
        double lo = Math.Min(v0, Math.Min(v1, v2));
        double hi = Math.Max(v0, Math.Max(v1, v2));

        CheckEdgeExtrema(n0, n1, k01, a, b, ref lo, ref hi);
        CheckEdgeExtrema(n1, n2, k12, a, b, ref lo, ref hi);
        CheckEdgeExtrema(n2, n0, k20, a, b, ref lo, ref hi);

        double aLen = a.Length;
        if (aLen > 1e-15)
        {
            CubeSpherePoint3 aHat = a * (1.0 / aLen);
            if (CubeSpherePoint3.Dot(aHat, k01) >= -1e-12 &&
                CubeSpherePoint3.Dot(aHat, k12) >= -1e-12 &&
                CubeSpherePoint3.Dot(aHat, k20) >= -1e-12)
            {
                double val = aLen + b;
                if (val < lo) lo = val;
                if (val > hi) hi = val;
            }

            CubeSpherePoint3 negAHat = aHat * -1.0;
            if (CubeSpherePoint3.Dot(negAHat, k01) >= -1e-12 &&
                CubeSpherePoint3.Dot(negAHat, k12) >= -1e-12 &&
                CubeSpherePoint3.Dot(negAHat, k20) >= -1e-12)
            {
                double val = -aLen + b;
                if (val < lo) lo = val;
                if (val > hi) hi = val;
            }
        }

        minVal = lo;
        maxVal = hi;
        return double.IsFinite(minVal) && double.IsFinite(maxVal);
    }

    /// <summary>
    /// Tests whether unit normal <paramref name="candidate"/> lies inside the closed spherical
    /// triangle bounded by the three short great-circle arcs of <c>(n0, n1, n2)</c>.
    /// </summary>
    internal static bool IsUnitNormalInSphericalTriangle(
        CubeSpherePoint3 n0,
        CubeSpherePoint3 n1,
        CubeSpherePoint3 n2,
        CubeSpherePoint3 candidate,
        double tol = 1e-12)
    {
        if (!candidate.IsFinite ||
            !TryComputeOrientedEdgePlaneNormals(n0, n1, n2, out CubeSpherePoint3 k01, out CubeSpherePoint3 k12, out CubeSpherePoint3 k20))
        {
            return false;
        }

        return CubeSpherePoint3.Dot(candidate, k01) >= -tol &&
               CubeSpherePoint3.Dot(candidate, k12) >= -tol &&
               CubeSpherePoint3.Dot(candidate, k20) >= -tol;
    }

    private static bool TryComputeOrientedEdgePlaneNormals(
        CubeSpherePoint3 n0,
        CubeSpherePoint3 n1,
        CubeSpherePoint3 n2,
        out CubeSpherePoint3 k01,
        out CubeSpherePoint3 k12,
        out CubeSpherePoint3 k20)
    {
        k01 = CubeSpherePoint3.Cross(n0, n1);
        k12 = CubeSpherePoint3.Cross(n1, n2);
        k20 = CubeSpherePoint3.Cross(n2, n0);
        double l01 = k01.Length;
        double l12 = k12.Length;
        double l20 = k20.Length;
        if (!(l01 > 1e-15) || !(l12 > 1e-15) || !(l20 > 1e-15))
        {
            return false;
        }

        k01 = k01 * (1.0 / l01);
        k12 = k12 * (1.0 / l12);
        k20 = k20 * (1.0 / l20);
        if (CubeSpherePoint3.Dot(k01, n2) < 0.0)
        {
            k01 = k01 * -1.0;
            k12 = k12 * -1.0;
            k20 = k20 * -1.0;
        }

        return true;
    }

    private static void CheckEdgeExtrema(
        CubeSpherePoint3 ni,
        CubeSpherePoint3 nj,
        CubeSpherePoint3 k,
        CubeSpherePoint3 a,
        double b,
        ref double lo,
        ref double hi)
    {
        double ak = CubeSpherePoint3.Dot(a, k);
        CubeSpherePoint3 proj = a - (k * ak);
        double pLen = proj.Length;
        if (!(pLen > 1e-15))
        {
            return;
        }

        CubeSpherePoint3 pHat = proj * (1.0 / pLen);
        if (CubeSpherePoint3.Dot(CubeSpherePoint3.Cross(ni, pHat), k) >= -1e-12 &&
            CubeSpherePoint3.Dot(CubeSpherePoint3.Cross(pHat, nj), k) >= -1e-12)
        {
            double val = CubeSpherePoint3.Dot(a, pHat) + b;
            if (val < lo) lo = val;
            if (val > hi) hi = val;
        }

        CubeSpherePoint3 negPHat = pHat * -1.0;
        if (CubeSpherePoint3.Dot(CubeSpherePoint3.Cross(ni, negPHat), k) >= -1e-12 &&
            CubeSpherePoint3.Dot(CubeSpherePoint3.Cross(negPHat, nj), k) >= -1e-12)
        {
            double val = CubeSpherePoint3.Dot(a, negPHat) + b;
            if (val < lo) lo = val;
            if (val > hi) hi = val;
        }
    }

    /// <summary>
    /// Evaluates the true displaced 3D vector target <c>Phi(q) = P0(q) + D(q) * N0(q)</c> (Doc 53 §7.6).
    /// </summary>
    internal static CubeSpherePoint3 EvaluateDisplacedTarget(in CubeSphereSample sample, double displacementD) =>
        sample.Position + (sample.UnitNormal * displacementD);

    /// <summary>
    /// Evaluates the true 3D Euclidean triangle error <c>||Phi(q) - (b0*v0 + b1*v1 + b2*v2)||</c>.
    /// </summary>
    internal static double ComputeTriangleVectorError(
        CubeSpherePoint3 targetPhi,
        CubeSpherePoint3 v0,
        CubeSpherePoint3 v1,
        CubeSpherePoint3 v2,
        double b0,
        double b1,
        double b2)
    {
        CubeSpherePoint3 interp = (v0 * b0) + (v1 * b1) + (v2 * b2);
        return targetPhi.DistanceTo(interp);
    }

    /// <summary>
    /// Evaluates the deterministic 4-sample maximum 3D Euclidean vector error of a displaced triangle
    /// on <paramref name="face"/> against the exact analytic sphere and <paramref name="displacementEvaluator"/>.
    /// </summary>
    internal static bool TryEvaluateTriangleVectorError(
        CubeSphereFace face,
        (double Alpha, double Beta) p0,
        (double Alpha, double Beta) p1,
        (double Alpha, double Beta) p2,
        CubeSpherePoint3 v0,
        CubeSpherePoint3 v1,
        CubeSpherePoint3 v2,
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSphereSample, double> displacementEvaluator,
        out double maxVectorError)
    {
        maxVectorError = 0.0;
        if (displacementEvaluator is null)
        {
            return false;
        }

        double u0 = Math.Tan(p0.Alpha);
        double v0g = Math.Tan(p0.Beta);
        double u1 = Math.Tan(p1.Alpha);
        double v1g = Math.Tan(p1.Beta);
        double u2 = Math.Tan(p2.Alpha);
        double v2g = Math.Tan(p2.Beta);

        for (int i = 0; i < TriangleErrorSampleWeights.Length; i++)
        {
            (double w0, double w1, double w2) = TriangleErrorSampleWeights[i];
            double u = (u0 * w0) + (u1 * w1) + (u2 * w2);
            double v = (v0g * w0) + (v1g * w1) + (v2g * w2);
            if (!CubeSphereChart.TryEvaluateGnomonic(face, u, v, center, radius, out CubeSphereSample sample))
            {
                return false;
            }

            double d = displacementEvaluator(sample);
            if (!double.IsFinite(d))
            {
                return false;
            }

            CubeSpherePoint3 targetPhi = EvaluateDisplacedTarget(in sample, d);
            double err = ComputeTriangleVectorError(targetPhi, v0, v1, v2, w0, w1, w2);
            if (!double.IsFinite(err))
            {
                return false;
            }

            if (err > maxVectorError)
            {
                maxVectorError = err;
            }
        }

        return true;
    }
}
