using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Conservative per-cell clamped bicubic Catmull-Rom Bernstein error certificates shared by
/// <see cref="StructuredTextureRegions"/> and <see cref="DataDependentTinMesh"/>.
/// Layers: L0 unclipped 2x2 hull -&gt; clipped-polygon 2x2 hull -&gt; B4-R1a 4-true-corner Tensor-(3,3)
/// 1-sided clamped fast screen -&gt; exact degree-6 Simplex-6 Bernstein (fail-closed on slivers, 0D/1D contacts, and non-finite bounds).
/// </summary>
internal static class CellBernsteinCertificate
{
    private const double OneSixth = 1.0 / 6.0;
    private const double OneThird = 1.0 / 3.0;
    private const double CornerTol = 1e-12;
    
    private static readonly int[] Tri3I = { 3, 2, 2, 1, 1, 1, 0, 0, 0, 0 };
    private static readonly int[] Tri3J = { 0, 1, 0, 2, 1, 0, 3, 2, 1, 0 };
    private static readonly double[] InvBinom6 = CreateInvBinom6();

    private static double[] CreateInvBinom6()
    {
        var fact = new[] { 1.0, 1.0, 2.0, 6.0, 24.0, 120.0, 720.0 };
        var inv = new double[28];
        for (int i = 0; i <= 6; i++)
        {
            for (int j = 0; j <= 6 - i; j++)
            {
                int k = 6 - i - j;
                inv[(i * (15 - i) / 2) + j] = (fact[i] * fact[j] * fact[k]) / 720.0;
            }
        }

        return inv;
    }

    internal static double DoubleUlp(double value)
    {
        double abs = Math.Abs(value);
        if (!double.IsFinite(abs)) return double.PositiveInfinity;
        if (abs == 0.0) return double.Epsilon;
        long bits = BitConverter.DoubleToInt64Bits(abs);
        return BitConverter.Int64BitsToDouble(bits + 1L) - abs;
    }

    internal static double ComputeDefaultTexelPad(double c0, double c1, double c2, int dim)
    {
        double maxAbs = Math.Max(1.0, Math.Max(Math.Abs(c0), Math.Max(Math.Abs(c1), Math.Abs(c2))));
        return (16.0 * DoubleUlp(maxAbs)) + (16.0 * DoubleUlp(dim)) + 1e-13;
    }

    private static double ComputeCellLinearEps(
        double s0, double gx, double gy, double dx0, double dy0, long ix0, long iy0, double epsPad = 0.0) =>
        (32e-15 * (Math.Abs(s0)
            + (Math.Abs(gx) * (Math.Max(Math.Abs(dx0), Math.Abs((double)ix0) * 0.0625) + 1.0))
            + (Math.Abs(gy) * (Math.Max(Math.Abs(dy0), Math.Abs((double)iy0) * 0.0625) + 1.0)))) + epsPad;

    internal static double EvaluateTriangleCellWiseBernstein(
        TextureField field, Vec2 p0, Vec2 p1, Vec2 p2,
        double s0, double s1, double s2,
        ReadOnlySpan<(long Ix, long Iy)> scratch, int cellCount,
        double absHeight, double localAllow,
        double padX = -1.0, double padY = -1.0)
    {
        if (cellCount <= 0 || cellCount > scratch.Length ||
            !double.IsFinite(s0) || !double.IsFinite(s1) || !double.IsFinite(s2) ||
            !double.IsFinite(absHeight) || absHeight < 0.0 || !double.IsFinite(localAllow) || localAllow < 0.0 ||
            !double.IsFinite(p0.X) || !double.IsFinite(p0.Y) || !double.IsFinite(p1.X) ||
            !double.IsFinite(p1.Y) || !double.IsFinite(p2.X) || !double.IsFinite(p2.Y))
        {
            return double.PositiveInfinity;
        }

        double effPadX = padX >= 0.0 ? padX : ComputeDefaultTexelPad(p0.X, p1.X, p2.X, field.Width);
        double effPadY = padY >= 0.0 ? padY : ComputeDefaultTexelPad(p0.Y, p1.Y, p2.Y, field.Height);
        if (!double.IsFinite(effPadX) || !double.IsFinite(effPadY))
        {
            return double.PositiveInfinity;
        }

        Span<Vec2> poly = stackalloc Vec2[8];
        Span<Vec2> clipTmp = stackalloc Vec2[8];

        double denom = ((p1.X - p0.X) * (p2.Y - p0.Y)) - ((p1.Y - p0.Y) * (p2.X - p0.X));
        if (!double.IsFinite(denom))
        {
            return double.PositiveInfinity;
        }

        // Degenerate/collinear triangle bounded fallback: interpolant stays within [min(s0,s1,s2), max(s0,s1,s2)].
        if (Math.Abs(denom) <= 1e-18)
        {
            double sLo = Math.Min(s0, Math.Min(s1, s2));
            double sHi = Math.Max(s0, Math.Max(s1, s2));
            double cMin = double.PositiveInfinity, cMax = double.NegativeInfinity;
            bool anyDegClip = false;
            ReadOnlySpan<double> samples = field.SamplesSpan;
            for (int ci = 0; ci < cellCount; ci++)
            {
                (long ix0, long iy0) = scratch[ci];
                int n = StructuredTexelCellRange.ClipTriangleToTexelCell(p0, p1, p2, ix0, iy0, poly, clipTmp, effPadX, effPadY);
                if (n <= 0) continue;
                anyDegClip = true;
                StructuredTexelCellRange.EvaluateTightCellSliceRange(samples, field.Width, field.Height, ix0, iy0, poly.Slice(0, n), effPadX, effPadY, out double lo, out double hi);
                if (lo < cMin) cMin = lo;
                if (hi > cMax) cMax = hi;
            }

            if (!anyDegClip || !double.IsFinite(cMin) || !double.IsFinite(cMax)) return double.PositiveInfinity;
            double epsDeg = 256e-15 * Math.Max(1.0, Math.Max(Math.Abs(cMin), Math.Abs(cMax)));
            double degBound = absHeight * (Math.Max(Math.Max(0.0, cMax - sLo), Math.Max(0.0, sHi - cMin)) + epsDeg);
            return double.IsFinite(degBound) && degBound <= localAllow ? degBound : double.PositiveInfinity;
        }

        double ds1 = s1 - s0, ds2 = s2 - s0;
        double gx = ((ds1 * (p2.Y - p0.Y)) - (ds2 * (p1.Y - p0.Y))) / denom;
        double gy = (((p1.X - p0.X) * ds2) - ((p2.X - p0.X) * ds1)) / denom;
        if (!double.IsFinite(gx) || !double.IsFinite(gy))
        {
            return double.PositiveInfinity;
        }

        double epsPad = (Math.Abs(gx) * effPadX) + (Math.Abs(gy) * effPadY);
        double worstBoundMm = 0.0;
        bool anyEvaluated = false;
        for (int ci = 0; ci < cellCount; ci++)
        {
            (long ix0, long iy0) = scratch[ci];
            int n = StructuredTexelCellRange.ClipTriangleToTexelCell(p0, p1, p2, ix0, iy0, poly, clipTmp, effPadX, effPadY);
            if (n <= 0) continue;
            anyEvaluated = true;
            double cellBoundMm = EvaluateSingleCellBernsteinBoundMm(
                field, p0, s0, gx, gy, ix0, iy0, poly.Slice(0, n), absHeight, localAllow, out _, epsPad);
            if (!double.IsFinite(cellBoundMm) || cellBoundMm > localAllow)
            {
                return double.PositiveInfinity;
            }

            if (cellBoundMm > worstBoundMm) worstBoundMm = cellBoundMm;
        }

        return anyEvaluated ? worstBoundMm : double.PositiveInfinity;
    }

    internal static bool TryCertifyUnclippedCellLinearHullMm(
        ReadOnlySpan<double> samples, int w, int h, Vec2 p0,
        double s0, double gx, double gy, double triLinMin, double triLinMax,
        long ix0, long iy0, double absHeight, double localAllow, double epsPad, out double l0HullBoundMm)
    {
        // The unclipped L0 hull must never be more optimistic than the clipped evaluation that would
        // otherwise run, so it carries the same cell-clip padding.
        if (!double.IsFinite(epsPad) || epsPad < 0.0)
        {
            l0HullBoundMm = double.PositiveInfinity;
            return false;
        }

        int x1 = WrapIndex(ix0, w), x2 = WrapIndex(ix0 + 1L, w);
        int y1 = WrapIndex(iy0, h), y2 = WrapIndex(iy0 + 1L, h);
        double c00 = samples[(y1 * w) + x1], c10 = samples[(y1 * w) + x2];
        double c01 = samples[(y2 * w) + x1], c11 = samples[(y2 * w) + x2];
        double lo = Math.Min(Math.Min(c00, c10), Math.Min(c01, c11));
        double hi = Math.Max(Math.Max(c00, c10), Math.Max(c01, c11));
        double dx0 = ix0 - p0.X, dy0 = iy0 - p0.Y;
        double l00 = s0 + (gx * dx0) + (gy * dy0);
        double lMinBox = l00 + Math.Min(0.0, gx) + Math.Min(0.0, gy);
        double lMaxBox = l00 + Math.Max(0.0, gx) + Math.Max(0.0, gy);
        double epsLin = ComputeCellLinearEps(s0, gx, gy, dx0, dy0, ix0, iy0, epsPad);
        // Every vertex of ClipTriangleToTexelCell lies inside [ix0, ix0+1] x [iy0, iy0+1], so evaluating
        // s0 + gx*(v.X-p0.X) + gy*(v.Y-p0.Y) over the cell box [lMinBox, lMaxBox] is strictly conservative
        // against the clipped polygon even on ill-conditioned skinny triangles where triLinMin/triLinMax
        // can diverge from the affine gradient evaluation by O(1/denom).
        double lMinL0 = lMinBox - epsLin;
        double lMaxL0 = lMaxBox + epsLin;
        double epsFp = 256e-15 * Math.Max(1.0,
            Math.Max(Math.Max(Math.Abs(lo), Math.Abs(hi)), Math.Max(Math.Abs(lMinL0), Math.Abs(lMaxL0))));
        l0HullBoundMm = absHeight * (Math.Max(Math.Max(0.0, hi - lMinL0), Math.Max(0.0, lMaxL0 - lo)) + epsFp + epsLin);
        return double.IsFinite(l0HullBoundMm) && l0HullBoundMm <= localAllow;
    }

    internal static double EvaluateSingleCellBernsteinBoundMm(
        TextureField field, Vec2 p0, double s0, double gx, double gy,
        long ix0, long iy0, ReadOnlySpan<Vec2> clippedPoly, double absHeight, double localAllow) =>
        EvaluateSingleCellBernsteinBoundMm(
            field, p0, s0, gx, gy, ix0, iy0, clippedPoly, absHeight, localAllow, out _, 0.0);

    internal static double EvaluateSingleCellBernsteinBoundMm(
        TextureField field, Vec2 p0, double s0, double gx, double gy,
        long ix0, long iy0, scoped ReadOnlySpan<Vec2> clippedPoly, double absHeight, double localAllow,
        out bool usedDegree6Bernstein, double epsPad = 0.0)
    {
        usedDegree6Bernstein = false;
        int rawN = clippedPoly.Length;
        if (rawN <= 0 || !double.IsFinite(s0) || !double.IsFinite(gx) || !double.IsFinite(gy) ||
            !double.IsFinite(absHeight) || absHeight < 0.0 || !double.IsFinite(localAllow) || localAllow < 0.0 ||
            !double.IsFinite(epsPad) || epsPad < 0.0)
        {
            return double.PositiveInfinity;
        }

        // Pad 0D point (n=1) or 1D segment (n=2) contacts to 3 vertices so hull and Simplex-6 evaluate them soundly.
        Span<Vec2> padded = stackalloc Vec2[3];
        if (rawN < 3)
        {
            padded[0] = clippedPoly[0];
            padded[1] = rawN == 2 ? clippedPoly[1] : clippedPoly[0];
            padded[2] = padded[1];
            clippedPoly = padded;
        }

        int n = clippedPoly.Length;
        int w = field.Width, h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;

        Span<int> wx = stackalloc int[4] { WrapIndex(ix0 - 1L, w), WrapIndex(ix0, w), WrapIndex(ix0 + 1L, w), WrapIndex(ix0 + 2L, w) };
        Span<int> wy = stackalloc int[4] { WrapIndex(iy0 - 1L, h), WrapIndex(iy0, h), WrapIndex(iy0 + 1L, h), WrapIndex(iy0 + 2L, h) };

        double c00 = samples[(wy[1] * w) + wx[1]], c10 = samples[(wy[1] * w) + wx[2]];
        double c01 = samples[(wy[2] * w) + wx[1]], c11 = samples[(wy[2] * w) + wx[2]];
        double lo = Math.Min(Math.Min(c00, c10), Math.Min(c01, c11));
        double hi = Math.Max(Math.Max(c00, c10), Math.Max(c01, c11));
        double epsFp = 256e-15 * Math.Max(1.0, Math.Max(Math.Abs(lo), Math.Abs(hi)));
        double epsLin = ComputeCellLinearEps(s0, gx, gy, ix0 - p0.X, iy0 - p0.Y, ix0, iy0, epsPad);

        double lMinPoly = double.PositiveInfinity, lMaxPoly = double.NegativeInfinity;
        int fullCellCornerMask = 0;
        for (int pk = 0; pk < n; pk++)
        {
            Vec2 v = clippedPoly[pk];
            if (!double.IsFinite(v.X) || !double.IsFinite(v.Y)) return double.PositiveInfinity;
            double lv = s0 + (gx * (v.X - p0.X)) + (gy * (v.Y - p0.Y));
            if (lv < lMinPoly) lMinPoly = lv;
            if (lv > lMaxPoly) lMaxPoly = lv;

            if (n >= 4)
            {
                double ux = v.X - ix0, vy = v.Y - iy0;
                if (Math.Abs(ux) <= CornerTol && Math.Abs(vy) <= CornerTol) fullCellCornerMask |= 1;
                else if (Math.Abs(ux - 1.0) <= CornerTol && Math.Abs(vy) <= CornerTol) fullCellCornerMask |= 2;
                else if (Math.Abs(ux - 1.0) <= CornerTol && Math.Abs(vy - 1.0) <= CornerTol) fullCellCornerMask |= 4;
                else if (Math.Abs(ux) <= CornerTol && Math.Abs(vy - 1.0) <= CornerTol) fullCellCornerMask |= 8;
            }
        }

        double lMinHull = lMinPoly - epsLin, lMaxHull = lMaxPoly + epsLin;
        double cellHullBoundMm = absHeight * (Math.Max(Math.Max(0.0, hi - lMinHull), Math.Max(0.0, lMaxHull - lo)) + epsFp);
        if (double.IsFinite(cellHullBoundMm) && cellHullBoundMm <= localAllow)
        {
            return cellHullBoundMm;
        }

        Span<double> b = stackalloc double[16];
        BuildCellBezier4x4(samples, w, wx, wy, b);

        if (fullCellCornerMask == 0b1111)
        {
            double tensorBoundMm = EvaluateFullCellTensor33BoundMm(
                b, lo, hi, epsFp, p0, s0, gx, gy, ix0, iy0, absHeight, epsPad);
            if (double.IsFinite(tensorBoundMm) && tensorBoundMm <= localAllow)
            {
                return tensorBoundMm;
            }
        }

        usedDegree6Bernstein = true;
        Span<double> uBasis = stackalloc double[40];
        Span<double> vBasis = stackalloc double[40];
        Span<double> hPoly = stackalloc double[10];
        Span<double> c6Scaled = stackalloc double[28];

        Vec2 qA = clippedPoly[0];
        double uA = Math.Clamp(qA.X - ix0, 0.0, 1.0), vA = Math.Clamp(qA.Y - iy0, 0.0, 1.0);
        double lA = s0 + (gx * (qA.X - p0.X)) + (gy * (qA.Y - p0.Y));

        double worstSubBoundMm = 0.0;
        int evaluatedSubTris = 0;
        for (int pk = 1; pk + 1 < n; pk++)
        {
            Vec2 qB = clippedPoly[pk], qC = clippedPoly[pk + 1];
            double uB = Math.Clamp(qB.X - ix0, 0.0, 1.0), vB = Math.Clamp(qB.Y - iy0, 0.0, 1.0);
            double lB = s0 + (gx * (qB.X - p0.X)) + (gy * (qB.Y - p0.Y));
            double uC = Math.Clamp(qC.X - ix0, 0.0, 1.0), vC = Math.Clamp(qC.Y - iy0, 0.0, 1.0);
            double lC = s0 + (gx * (qC.X - p0.X)) + (gy * (qC.Y - p0.Y));

            BuildLinearBernsteinCubics(uA, uB, uC, uBasis);
            BuildLinearBernsteinCubics(vA, vB, vC, vBasis);

            c6Scaled.Clear();
            for (int pi = 0; pi < 4; pi++)
            {
                hPoly.Clear();
                for (int pj = 0; pj < 4; pj++)
                {
                    double bij = b[(pj * 4) + pi];
                    ReadOnlySpan<double> vj = vBasis.Slice(pj * 10, 10);
                    for (int m = 0; m < 10; m++) hPoly[m] += bij * vj[m];
                }

                ReadOnlySpan<double> ui = uBasis.Slice(pi * 10, 10);
                for (int ia = 0; ia < 10; ia++)
                {
                    double uCoeff = ui[ia];
                    int iA = Tri3I[ia], jA = Tri3J[ia];
                    for (int ib = 0; ib < 10; ib++)
                    {
                        int ii = iA + Tri3I[ib], jj = jA + Tri3J[ib];
                        c6Scaled[(ii * (15 - ii) / 2) + jj] += uCoeff * hPoly[ib];
                    }
                }
            }

            double maxCMinusL = double.NegativeInfinity, maxLMinusC = double.NegativeInfinity;
            for (int ii = 0; ii <= 6; ii++)
            {
                for (int jj = 0; jj <= 6 - ii; jj++)
                {
                    int kk = 6 - ii - jj;
                    int outIdx = (ii * (15 - ii) / 2) + jj;
                    double diff = (c6Scaled[outIdx] * InvBinom6[outIdx]) - (((ii * lA) + (jj * lB) + (kk * lC)) * OneSixth);
                    if (diff > maxCMinusL) maxCMinusL = diff;
                    if (-diff > maxLMinusC) maxLMinusC = -diff;
                }
            }

            double qMin = Math.Min(lA, Math.Min(lB, lC)) - epsLin;
            double qMax = Math.Max(lA, Math.Max(lB, lC)) + epsLin;
            double upperDiff = Math.Max(Math.Max(0.0, lo - qMin), Math.Min(Math.Max(0.0, hi - qMin), Math.Max(0.0, maxCMinusL)));
            double lowerDiff = Math.Max(Math.Max(0.0, qMax - hi), Math.Min(Math.Max(0.0, qMax - lo), Math.Max(0.0, maxLMinusC)));
            double subBoundMm = absHeight * (Math.Max(upperDiff, lowerDiff) + epsFp + epsLin);
            if (!double.IsFinite(subBoundMm) || subBoundMm > localAllow)
            {
                return double.PositiveInfinity;
            }

            evaluatedSubTris++;
            if (subBoundMm > worstSubBoundMm) worstSubBoundMm = subBoundMm;
        }

        return evaluatedSubTris > 0 && double.IsFinite(worstSubBoundMm) ? worstSubBoundMm : double.PositiveInfinity;
    }

    internal static double EvaluateFullCellTensor33BoundMm(
        ReadOnlySpan<double> b, double lo, double hi, double epsFp,
        Vec2 p0, double s0, double gx, double gy, long ix0, long iy0, double absHeight, double epsPad = 0.0)
    {
        double dx0 = ix0 - p0.X, dy0 = iy0 - p0.Y;
        double l00 = s0 + (gx * dx0) + (gy * dy0);
        double epsLin = ComputeCellLinearEps(s0, gx, gy, dx0, dy0, ix0, iy0, epsPad);

        double maxCMinusL = double.NegativeInfinity, maxLMinusC = double.NegativeInfinity;
        for (int pj = 0; pj < 4; pj++)
        {
            double ly = l00 + (gy * (pj * OneThird));
            int rowOff = pj * 4;
            for (int pi = 0; pi < 4; pi++)
            {
                double diff = b[rowOff + pi] - (ly + (gx * (pi * OneThird)));
                if (diff > maxCMinusL) maxCMinusL = diff;
                if (-diff > maxLMinusC) maxLMinusC = -diff;
            }
        }

        double qMin = l00 + Math.Min(0.0, gx) + Math.Min(0.0, gy) - epsLin;
        double qMax = l00 + Math.Max(0.0, gx) + Math.Max(0.0, gy) + epsLin;
        double upperDiff = Math.Max(Math.Max(0.0, lo - qMin), Math.Min(Math.Max(0.0, hi - qMin), Math.Max(0.0, maxCMinusL)));
        double lowerDiff = Math.Max(Math.Max(0.0, qMax - hi), Math.Min(Math.Max(0.0, qMax - lo), Math.Max(0.0, maxLMinusC)));
        return absHeight * (Math.Max(upperDiff, lowerDiff) + epsFp + epsLin);
    }

    internal static void BuildCellBezier4x4(
        ReadOnlySpan<double> samples, int w, ReadOnlySpan<int> wx, ReadOnlySpan<int> wy, Span<double> b)
    {
        Span<double> tmp = stackalloc double[4];
        Span<double> rowBez = stackalloc double[16];
        Span<double> colIn = stackalloc double[4];
        for (int ry = 0; ry < 4; ry++)
        {
            int row = wy[ry] * w;
            CatmullRomToBezier1D(samples[row + wx[0]], samples[row + wx[1]], samples[row + wx[2]], samples[row + wx[3]], tmp);
            tmp.CopyTo(rowBez.Slice(ry * 4, 4));
        }

        for (int cx = 0; cx < 4; cx++)
        {
            CatmullRomToBezier1D(rowBez[cx], rowBez[4 + cx], rowBez[8 + cx], rowBez[12 + cx], colIn);
            b[cx] = colIn[0];
            b[4 + cx] = colIn[1];
            b[8 + cx] = colIn[2];
            b[12 + cx] = colIn[3];
        }
    }

    private static void CatmullRomToBezier1D(double p0, double p1, double p2, double p3, Span<double> bezier)
    {
        bezier[0] = p1;
        bezier[1] = p1 + ((p2 - p0) * OneSixth);
        bezier[2] = p2 + ((p1 - p3) * OneSixth);
        bezier[3] = p2;
    }

    private static void BuildLinearBernsteinCubics(double a, double b, double c, Span<double> out40)
    {
        double oa = 1.0 - a, ob = 1.0 - b, oc = 1.0 - c;
        Span<double> x2 = stackalloc double[6];
        Span<double> y2 = stackalloc double[6];
        MulTri1x1(a, b, c, a, b, c, x2);
        MulTri1x1(oa, ob, oc, oa, ob, oc, y2);

        Span<double> b0 = out40.Slice(0, 10), b1 = out40.Slice(10, 10);
        Span<double> b2 = out40.Slice(20, 10), b3 = out40.Slice(30, 10);
        MulTri2x1(y2, oa, ob, oc, b0);
        MulTri2x1(y2, a, b, c, b1);
        MulTri2x1(x2, oa, ob, oc, b2);
        MulTri2x1(x2, a, b, c, b3);
        for (int i = 0; i < 10; i++) { b1[i] *= 3.0; b2[i] *= 3.0; }
    }

    private static void MulTri1x1(double a0, double a1, double a2, double b0, double b1, double b2, Span<double> dst6)
    {
        dst6[0] = a0 * b0;
        dst6[1] = a1 * b1;
        dst6[2] = a2 * b2;
        dst6[3] = (a0 * b1) + (a1 * b0);
        dst6[4] = (a0 * b2) + (a2 * b0);
        dst6[5] = (a1 * b2) + (a2 * b1);
    }

    private static void MulTri2x1(ReadOnlySpan<double> q, double c0, double c1, double c2, Span<double> dst10)
    {
        dst10[0] = q[0] * c0;
        dst10[1] = (q[0] * c1) + (q[3] * c0);
        dst10[2] = (q[0] * c2) + (q[4] * c0);
        dst10[3] = (q[3] * c1) + (q[1] * c0);
        dst10[4] = (q[3] * c2) + (q[4] * c1) + (q[5] * c0);
        dst10[5] = (q[4] * c2) + (q[2] * c0);
        dst10[6] = q[1] * c1;
        dst10[7] = (q[1] * c2) + (q[5] * c1);
        dst10[8] = (q[5] * c2) + (q[2] * c1);
        dst10[9] = q[2] * c2;
    }


    private static int WrapIndex(long index, int length)
    {
        long wrapped = index % length;
        return (int)(wrapped < 0 ? wrapped + length : wrapped);
    }
}
