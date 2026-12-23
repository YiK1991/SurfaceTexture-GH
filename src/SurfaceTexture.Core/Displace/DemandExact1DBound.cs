using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Exact 1D cubic segment error bound and open-interval quadratic root solver.</summary>
internal static class DemandExact1DBound
{
    internal static bool TryComputeExact1DSegmentBoundMm(
        TextureField field,
        bool variesAlongU,
        double fixedCoord,
        double coordA,
        double coordB,
        double absHeight,
        out double boundMm)
    {
        boundMm = double.PositiveInfinity;
        if (absHeight <= 1e-15)
        {
            boundMm = 0.0;
            return true;
        }

        if (!double.IsFinite(fixedCoord) || !double.IsFinite(coordA) || !double.IsFinite(coordB))
        {
            return false;
        }

        double loCoord = Math.Min(coordA, coordB);
        double hiCoord = Math.Max(coordA, coordB);
        if (hiCoord - loCoord <= 1e-15)
        {
            boundMm = 0.0;
            return true;
        }

        int dim = variesAlongU ? field.Width : field.Height;
        int orthoDim = variesAlongU ? field.Height : field.Width;
        double xA = (loCoord * dim) - 0.5;
        double xB = (hiCoord * dim) - 0.5;
        double fixedScaled = (fixedCoord * orthoDim) - 0.5;
        if (!double.IsFinite(xA) || !double.IsFinite(xB) || !double.IsFinite(fixedScaled) ||
            Math.Abs(xA) > 9007199254740992.0 || Math.Abs(xB) > 9007199254740992.0 || Math.Abs(fixedScaled) > 9007199254740992.0)
        {
            return false;
        }

        long kStart = (long)Math.Floor(xA);
        long kEnd = (long)Math.Floor(xB);
        long cellSpan = kEnd - kStart + 1L;
        if (cellSpan <= 0L || cellSpan > 2048L)
        {
            return false;
        }

        long fixedIdxLong = (long)Math.Floor(fixedScaled);
        int fixedIdx = (int)(((fixedIdxLong % orthoDim) + orthoDim) % orthoDim);
        ReadOnlySpan<double> samples = field.SamplesSpan;
        int strideW = field.Width;

        static double Sample1D(ReadOnlySpan<double> span, int w, int dimSize, bool alongU, int fixedIndex, long k)
        {
            int wrapped = (int)(((k % dimSize) + dimSize) % dimSize);
            return alongU
                ? span[(fixedIndex * w) + wrapped]
                : span[(wrapped * w) + fixedIndex];
        }

        static double EvalClamped1D(ReadOnlySpan<double> span, int w, int dimSize, bool alongU, int fixedIndex, double x)
        {
            long k = (long)Math.Floor(x);
            double t = x - k;
            double sm1 = Sample1D(span, w, dimSize, alongU, fixedIndex, k - 1L);
            double s0 = Sample1D(span, w, dimSize, alongU, fixedIndex, k);
            double s1 = Sample1D(span, w, dimSize, alongU, fixedIndex, k + 1L);
            double s2 = Sample1D(span, w, dimSize, alongU, fixedIndex, k + 2L);
            double c0 = s0;
            double c1 = 0.5 * (s1 - sm1);
            double c2 = sm1 - (2.5 * s0) + (2.0 * s1) - (0.5 * s2);
            double c3 = (-0.5 * sm1) + (1.5 * s0) - (1.5 * s1) + (0.5 * s2);
            double val = (((c3 * t) + c2) * t + c1) * t + c0;
            return Math.Clamp(val, Math.Min(s0, s1), Math.Max(s0, s1));
        }

        double fA = EvalClamped1D(samples, strideW, dim, variesAlongU, fixedIdx, xA);
        double fB = EvalClamped1D(samples, strideW, dim, variesAlongU, fixedIdx, xB);
        double slope = (fB - fA) / (xB - xA);
        double maxErr = 0.0;

        for (long k = kStart; k <= kEnd; k++)
        {
            double x0 = Math.Max(xA, k);
            double x1 = Math.Min(xB, k + 1.0);
            if (x1 <= x0 + 1e-15)
            {
                continue;
            }

            double t0 = Math.Clamp(x0 - k, 0.0, 1.0);
            double t1 = Math.Clamp(x1 - k, 0.0, 1.0);
            double sm1 = Sample1D(samples, strideW, dim, variesAlongU, fixedIdx, k - 1L);
            double s0 = Sample1D(samples, strideW, dim, variesAlongU, fixedIdx, k);
            double s1 = Sample1D(samples, strideW, dim, variesAlongU, fixedIdx, k + 1L);
            double s2 = Sample1D(samples, strideW, dim, variesAlongU, fixedIdx, k + 2L);
            double lo = Math.Min(s0, s1);
            double hi = Math.Max(s0, s1);
            double b = fA + (slope * (k - xA));
            double l0 = (slope * t0) + b;
            double l1 = (slope * t1) + b;
            if (hi <= lo)
            {
                double eConst = Math.Max(Math.Abs(lo - l0), Math.Abs(lo - l1));
                if (eConst > maxErr) maxErr = eConst;
                continue;
            }

            double c0 = s0;
            double c1 = 0.5 * (s1 - sm1);
            double c2 = sm1 - (2.5 * s0) + (2.0 * s1) - (0.5 * s2);
            double c3 = (-0.5 * sm1) + (1.5 * s0) - (1.5 * s1) + (0.5 * s2);

            double EvalPoly(double t) => (((c3 * t) + c2) * t + c1) * t + c0;
            double EvalUnclampedErr(double t) => Math.Abs(EvalPoly(t) - ((slope * t) + b));

            // Exact continuous upper bound on sup_{t in [t0, t1]} |clamp(p(t), lo, hi) - l(t)|:
            // When p(t) > hi and l(t) <= hi, |hi - l(t)| < |p(t) - l(t)|; when l(t) > hi, |hi - l(t)| = l(t) - hi.
            // Symmetrically for p(t) < lo.
            double e = EvalUnclampedErr(t0);
            if (e > maxErr) maxErr = e;
            e = EvalUnclampedErr(t1);
            if (e > maxErr) maxErr = e;

            // Stationary points of unclamped error e'(t) = 3*c3*t^2 + 2*c2*t + (c1 - slope) = 0.
            int errRoots = SolveQuadraticRootsInOpenInterval(3.0 * c3, 2.0 * c2, c1 - slope, t0, t1, out double er1, out double er2);
            if (errRoots >= 1)
            {
                double erVal = EvalUnclampedErr(er1);
                if (erVal > maxErr) maxErr = erVal;
            }

            if (errRoots >= 2)
            {
                double erVal = EvalUnclampedErr(er2);
                if (erVal > maxErr) maxErr = erVal;
            }

            double lMin = Math.Min(l0, l1);
            double lMax = Math.Max(l0, l1);
            if (lMin < lo || lMax > hi)
            {
                double pMin = Math.Min(EvalPoly(t0), EvalPoly(t1));
                double pMax = Math.Max(EvalPoly(t0), EvalPoly(t1));
                int polyRoots = SolveQuadraticRootsInOpenInterval(3.0 * c3, 2.0 * c2, c1, t0, t1, out double pr1, out double pr2);
                if (polyRoots >= 1)
                {
                    double pv = EvalPoly(pr1);
                    if (pv < pMin) pMin = pv;
                    if (pv > pMax) pMax = pv;
                }

                if (polyRoots >= 2)
                {
                    double pv = EvalPoly(pr2);
                    if (pv < pMin) pMin = pv;
                    if (pv > pMax) pMax = pv;
                }

                if (pMin < lo && lMin < lo)
                {
                    double eLo = lo - lMin;
                    if (eLo > maxErr) maxErr = eLo;
                }

                if (pMax > hi && lMax > hi)
                {
                    double eHi = lMax - hi;
                    if (eHi > maxErr) maxErr = eHi;
                }
            }
        }

        boundMm = (absHeight * maxErr) + (1e-12 * absHeight);
        return double.IsFinite(boundMm);
    }

    /// <summary>
    /// Numerically stable Citardauq quadratic root finder on the open interval <c>(t0, t1)</c>;
    /// avoids catastrophic cancellation when <c>|a|</c> is near-zero (exact or near-quadratic stencils).
    /// </summary>
    internal static int SolveQuadraticRootsInOpenInterval(
        double a,
        double b,
        double c,
        double t0,
        double t1,
        out double r1,
        out double r2)
    {
        r1 = double.NaN;
        r2 = double.NaN;
        double scale = Math.Max(1.0, Math.Max(Math.Abs(b), Math.Abs(c)));
        if (Math.Abs(a) <= 1e-15 * scale)
        {
            if (Math.Abs(b) > 1e-15 * scale)
            {
                double r = -c / b;
                if (r > t0 && r < t1)
                {
                    r1 = r;
                    return 1;
                }
            }

            return 0;
        }

        double disc = (b * b) - (4.0 * a * c);
        if (disc < 0.0)
        {
            return 0;
        }

        double cand1;
        double cand2;
        if (b == 0.0)
        {
            double root = Math.Sqrt(Math.Max(0.0, -c / a));
            cand1 = -root;
            cand2 = root;
        }
        else
        {
            double sqrtD = Math.Sqrt(disc);
            double q = -0.5 * (b + Math.CopySign(sqrtD, b));
            cand1 = q / a;
            cand2 = q != 0.0 ? c / q : 0.0;
        }

        int count = 0;
        if (cand1 > t0 && cand1 < t1)
        {
            r1 = cand1;
            count = 1;
        }

        if (cand2 > t0 && cand2 < t1 && cand2 != cand1)
        {
            if (count == 0) r1 = cand2;
            else r2 = cand2;
            count++;
        }

        return count;
    }
}
