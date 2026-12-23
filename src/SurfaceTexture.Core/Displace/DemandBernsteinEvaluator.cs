using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Exact local Catmull-Rom to Bernstein polynomial certificate evaluator.</summary>
internal static class DemandBernsteinEvaluator
{
    internal static LocalPolynomialCertificate EvaluateLocalPolynomialBernstein(
        TextureField field,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        long ix0,
        long iy0,
        double a0,
        double a1,
        double b0,
        double b1,
        double height,
        double localAllowanceMm,
        ref int sampleEvaluations)
    {
        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;

        Span<int> wx = stackalloc int[4];
        wx[0] = DemandRegionAnalyzer.WrapIndex(ix0 - 1L, w);
        wx[1] = DemandRegionAnalyzer.WrapIndex(ix0, w);
        wx[2] = DemandRegionAnalyzer.WrapIndex(ix0 + 1L, w);
        wx[3] = DemandRegionAnalyzer.WrapIndex(ix0 + 2L, w);

        Span<int> wy = stackalloc int[4];
        wy[0] = DemandRegionAnalyzer.WrapIndex(iy0 - 1L, h);
        wy[1] = DemandRegionAnalyzer.WrapIndex(iy0, h);
        wy[2] = DemandRegionAnalyzer.WrapIndex(iy0 + 1L, h);
        wy[3] = DemandRegionAnalyzer.WrapIndex(iy0 + 2L, h);

        double s00 = samples[(wy[1] * w) + wx[1]];
        double s10 = samples[(wy[1] * w) + wx[2]];
        double s01 = samples[(wy[2] * w) + wx[1]];
        double s11 = samples[(wy[2] * w) + wx[2]];
        double lo = Math.Min(Math.Min(s00, s10), Math.Min(s01, s11));
        double hi = Math.Max(Math.Max(s00, s10), Math.Max(s01, s11));

        // 1. Convert 4x4 Catmull-Rom stencil to (3, 3) Bernstein net on [0, 1]^2, then De Casteljau split to [a0, a1] x [b0, b1].
        Span<double> rowBez = stackalloc double[16];
        Span<double> tmp = stackalloc double[4];
        for (int ry = 0; ry < 4; ry++)
        {
            int row = wy[ry] * w;
            CatmullRomToBezier1D(
                samples[row + wx[0]],
                samples[row + wx[1]],
                samples[row + wx[2]],
                samples[row + wx[3]],
                tmp);
            ExtractBezierSubInterval1D(tmp, a0, a1, rowBez.Slice(ry * 4, 4));
        }

        Span<double> b = stackalloc double[16];
        Span<double> colIn = stackalloc double[4];
        Span<double> colOut = stackalloc double[4];
        for (int cx = 0; cx < 4; cx++)
        {
            CatmullRomToBezier1D(
                rowBez[cx],
                rowBez[4 + cx],
                rowBez[8 + cx],
                rowBez[12 + cx],
                colIn);
            ExtractBezierSubInterval1D(colIn, b0, b1, colOut);
            b[cx] = colOut[0];
            b[4 + cx] = colOut[1];
            b[8 + cx] = colOut[2];
            b[12 + cx] = colOut[3];
        }

        // 2. Clamped corner values + degree-elevated (3, 3) bilinear control net Q.
        double s00c = Math.Clamp(b[0], lo, hi);
        double s10c = Math.Clamp(b[3], lo, hi);
        double s01c = Math.Clamp(b[12], lo, hi);
        double s11c = Math.Clamp(b[15], lo, hi);

        double maxBernsteinDiff = 0.0;
        double maxDeviationU = 0.0;
        double maxDeviationV = 0.0;

        for (int j = 0; j < 4; j++)
        {
            double v = j / 3.0;
            double rowStart = b[j * 4];
            double rowEnd = b[(j * 4) + 3];
            for (int i = 0; i < 4; i++)
            {
                double u = i / 3.0;
                double q = ((1.0 - u) * (1.0 - v) * s00c)
                    + (u * (1.0 - v) * s10c)
                    + ((1.0 - u) * v * s01c)
                    + (u * v * s11c);

                double diff = Math.Abs(b[(j * 4) + i] - q);
                if (diff > maxBernsteinDiff)
                {
                    maxBernsteinDiff = diff;
                }

                double linRow = rowStart + ((rowEnd - rowStart) * u);
                double du = Math.Abs(b[(j * 4) + i] - linRow);
                if (du > maxDeviationU)
                {
                    maxDeviationU = du;
                }

                double colStart = b[i];
                double colEnd = b[12 + i];
                double linCol = colStart + ((colEnd - colStart) * v);
                double dv = Math.Abs(b[(j * 4) + i] - linCol);
                if (dv > maxDeviationV)
                {
                    maxDeviationV = dv;
                }
            }
        }

        double twistSag = 0.25 * Math.Abs(s00c - s10c + s11c - s01c);
        double absHeight = Math.Abs(height);
        double maxScale = Math.Max(1.0, Math.Max(Math.Abs(lo), Math.Abs(hi)));
        double epsFp = 64e-15 * absHeight * maxScale;

        // Compute actual sub-cell corner/midpoint samples for Reported ObservedResidualMm AND
        // capture any SampleRepeatSmooth cell-boundary clamp discontinuity at a=0/1 or b=0/1.
        double p00 = field.SampleRepeatSmooth(uMin, vMin);
        double p10 = field.SampleRepeatSmooth(uMax, vMin);
        double p11 = field.SampleRepeatSmooth(uMax, vMax);
        double p01 = field.SampleRepeatSmooth(uMin, vMax);
        double pMid = field.SampleRepeatSmooth(0.5 * (uMin + uMax), 0.5 * (vMin + vMax));
        double pS = field.SampleRepeatSmooth(0.5 * (uMin + uMax), vMin);
        double pN = field.SampleRepeatSmooth(0.5 * (uMin + uMax), vMax);
        double pW = field.SampleRepeatSmooth(uMin, 0.5 * (vMin + vMax));
        double pE = field.SampleRepeatSmooth(uMax, 0.5 * (vMin + vMax));
        sampleEvaluations += 9;

        double cornerJump = Math.Max(
            Math.Max(Math.Abs(p00 - s00c), Math.Abs(p10 - s10c)),
            Math.Max(Math.Abs(p01 - s01c), Math.Abs(p11 - s11c)));

        static double EdgeBernsteinDiff(double b0e, double b1e, double b2e, double b3e, double c0, double c1)
        {
            double d0 = Math.Abs(b0e - c0);
            double d1 = Math.Abs(b1e - ((2.0 * c0 + c1) / 3.0));
            double d2 = Math.Abs(b2e - ((c0 + 2.0 * c1) / 3.0));
            double d3 = Math.Abs(b3e - c1);
            return Math.Max(Math.Max(d0, d1), Math.Max(d2, d3));
        }

        double seamEdgeBound = 0.0;
        if (cornerJump > 0.0 || a0 <= 1e-11 || a1 >= 1.0 - 1e-11 || b0 <= 1e-11 || b1 >= 1.0 - 1e-11)
        {
            seamEdgeBound = Math.Max(
                Math.Max(EdgeBernsteinDiff(b[0], b[1], b[2], b[3], p00, p10), EdgeBernsteinDiff(b[12], b[13], b[14], b[15], p01, p11)),
                Math.Max(EdgeBernsteinDiff(b[0], b[4], b[8], b[12], p00, p01), EdgeBernsteinDiff(b[3], b[7], b[11], b[15], p10, p11)));
        }

        double maxObs = Math.Max(
            Math.Max(Math.Abs(pMid - (0.5 * (p00 + p11))), Math.Abs(pMid - (0.5 * (p10 + p01)))),
            Math.Max(
                Math.Max(Math.Abs(pS - (0.5 * (p00 + p10))), Math.Abs(pN - (0.5 * (p01 + p11)))),
                Math.Max(Math.Abs(pW - (0.5 * (p00 + p01))), Math.Abs(pE - (0.5 * (p10 + p11))))));
        double observedResidualMm = absHeight * maxObs;
        double boundNormalized = Math.Max(Math.Min(hi - lo, maxBernsteinDiff + twistSag) + cornerJump, seamEdgeBound);
        double boundMm = (absHeight * boundNormalized) + epsFp;

        bool certified = boundMm <= localAllowanceMm;
        if (certified)
        {
            return new LocalPolynomialCertificate(true, boundMm, observedResidualMm, maxBernsteinDiff, twistSag, false, false);
        }

        double devUMm = absHeight * maxDeviationU;
        double devVMm = absHeight * maxDeviationV;
        double twistMm = absHeight * twistSag;
        bool hasTwist = twistMm > 1e-13;
        bool twistDominant = hasTwist && twistMm > 0.35 * localAllowanceMm;
        bool needU = twistDominant || devUMm > 0.5 * localAllowanceMm;
        bool needV = twistDominant || devVMm > 0.5 * localAllowanceMm;
        if (!needU && !needV)
        {
            if (hasTwist && Math.Abs(devUMm - devVMm) <= 0.25 * Math.Max(devUMm, devVMm))
            {
                needU = true;
                needV = true;
            }
            else
            {
                needU = devUMm >= devVMm;
                needV = !needU;
            }
        }

        return new LocalPolynomialCertificate(false, boundMm, observedResidualMm, maxBernsteinDiff, twistSag, needU, needV);
    }

    internal static void CatmullRomToBezier1D(double p0, double p1, double p2, double p3, Span<double> bezier)
    {
        bezier[0] = p1;
        bezier[1] = p1 + ((p2 - p0) * TextureGeometryDemand.OneSixth);
        bezier[2] = p2 + ((p1 - p3) * TextureGeometryDemand.OneSixth);
        bezier[3] = p2;
    }

    internal static void ExtractBezierSubInterval1D(ReadOnlySpan<double> src, double t0, double t1, Span<double> dst)
    {
        // Step 1: isolate right segment [t0, 1].
        Span<double> right = stackalloc double[4];
        if (t0 <= 0.0)
        {
            src.CopyTo(right);
            t0 = 0.0;
        }
        else if (t0 >= 1.0)
        {
            dst[0] = dst[1] = dst[2] = dst[3] = src[3];
            return;
        }
        else
        {
            double q0 = DemandRegionAnalyzer.Lerp(src[0], src[1], t0);
            double q1 = DemandRegionAnalyzer.Lerp(src[1], src[2], t0);
            double q2 = DemandRegionAnalyzer.Lerp(src[2], src[3], t0);
            double r0 = DemandRegionAnalyzer.Lerp(q0, q1, t0);
            double r1 = DemandRegionAnalyzer.Lerp(q1, q2, t0);
            double s0 = DemandRegionAnalyzer.Lerp(r0, r1, t0);
            right[0] = s0;
            right[1] = r1;
            right[2] = q2;
            right[3] = src[3];
        }

        // Step 2: isolate left portion [0, u] of [t0, 1] where u = (t1 - t0) / (1 - t0).
        if (t1 >= 1.0)
        {
            right.CopyTo(dst);
            return;
        }

        double denom = 1.0 - t0;
        double u = denom > 0.0 ? Math.Clamp((t1 - t0) / denom, 0.0, 1.0) : 0.0;
        double d0 = DemandRegionAnalyzer.Lerp(right[0], right[1], u);
        double d1 = DemandRegionAnalyzer.Lerp(right[1], right[2], u);
        double d2 = DemandRegionAnalyzer.Lerp(right[2], right[3], u);
        double e0 = DemandRegionAnalyzer.Lerp(d0, d1, u);
        double e1 = DemandRegionAnalyzer.Lerp(d1, d2, u);
        double f0 = DemandRegionAnalyzer.Lerp(e0, e1, u);

        dst[0] = right[0];
        dst[1] = d0;
        dst[2] = e0;
        dst[3] = f0;
    }
}
