using System;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Exact 2x2 texel-cell continuous range and sub-texel Lipschitz upper bounds for planar triangles.
/// </summary>
internal static class PlanarTriangleCellRangeBound
{
    /// <summary>
    /// Computes an exact continuous range bound <c>|H| * (sMax - sMin)</c> over ONLY the 2x2 bilinear/Catmull-Rom
    /// texel cells actually intersected by triangle <c>(u0,v0)-(u1,v1)-(u2,v2)</c>. Because
    /// <see cref="TextureField.SampleRepeatSmooth"/> clamps strictly to each cell's 2x2 texel corner hull, this
    /// bound is exact for rotated triangles whose UV AABB would otherwise swallow nearby exterior features.
    /// </summary>
    internal static bool TryComputeExactTriangleCellRangeBoundMm(
        TextureField tex,
        double absWeightedHeight,
        double u0,
        double v0,
        double u1,
        double v1,
        double u2,
        double v2,
        out double boundMm)
    {
        boundMm = double.PositiveInfinity;
        int w = tex.Width;
        int h = tex.Height;
        double x0 = (u0 * w) - 0.5;
        double y0 = (v0 * h) - 0.5;
        double x1 = (u1 * w) - 0.5;
        double y1 = (v1 * h) - 0.5;
        double x2 = (u2 * w) - 0.5;
        double y2 = (v2 * h) - 0.5;

        double minY = Math.Min(y0, Math.Min(y1, y2));
        double maxY = Math.Max(y0, Math.Max(y1, y2));
        double minX = Math.Min(x0, Math.Min(x1, x2));
        double maxX = Math.Max(x0, Math.Max(x1, x2));
        long iyStart = (long)Math.Floor(minY - 1e-9);
        long iyEnd = (long)Math.Floor(maxY + 1e-9);
        long ixBoundLo = (long)Math.Floor(minX - 1e-9);
        long ixBoundHi = (long)Math.Floor(maxX + 1e-9);
        if (iyEnd < iyStart || ixBoundHi < ixBoundLo ||
            (iyEnd - iyStart) > 128L || (ixBoundHi - ixBoundLo) > 128L)
        {
            return false;
        }

        ReadOnlySpan<double> samples = tex.SamplesSpan;
        double sMin = double.PositiveInfinity;
        double sMax = double.NegativeInfinity;

        static void ClipEdgeToYBand(
            double ax, double ay, double bx, double by,
            double bandLo, double bandHi,
            ref double xLo, ref double xHi)
        {
            if ((ay < bandLo && by < bandLo) || (ay > bandHi && by > bandHi))
            {
                return;
            }

            if (ay >= bandLo && ay <= bandHi)
            {
                if (ax < xLo) xLo = ax;
                if (ax > xHi) xHi = ax;
            }

            if (by >= bandLo && by <= bandHi)
            {
                if (bx < xLo) xLo = bx;
                if (bx > xHi) xHi = bx;
            }

            double dy = by - ay;
            if (Math.Abs(dy) > 1e-15)
            {
                double tLo = (bandLo - ay) / dy;
                if (tLo >= 0.0 && tLo <= 1.0)
                {
                    double x = ax + (tLo * (bx - ax));
                    if (x < xLo) xLo = x;
                    if (x > xHi) xHi = x;
                }

                double tHi = (bandHi - ay) / dy;
                if (tHi >= 0.0 && tHi <= 1.0)
                {
                    double x = ax + (tHi * (bx - ax));
                    if (x < xLo) xLo = x;
                    if (x > xHi) xHi = x;
                }
            }
        }

        for (long iy = iyStart; iy <= iyEnd; iy++)
        {
            double bandLo = iy - 1e-9;
            double bandHi = iy + 1.0 + 1e-9;
            double rowXLo = double.PositiveInfinity;
            double rowXHi = double.NegativeInfinity;
            ClipEdgeToYBand(x0, y0, x1, y1, bandLo, bandHi, ref rowXLo, ref rowXHi);
            ClipEdgeToYBand(x1, y1, x2, y2, bandLo, bandHi, ref rowXLo, ref rowXHi);
            ClipEdgeToYBand(x2, y2, x0, y0, bandLo, bandHi, ref rowXLo, ref rowXHi);
            if (rowXHi < rowXLo)
            {
                continue;
            }

            long ixLo = (long)Math.Floor(rowXLo - 1e-9);
            long ixHi = (long)Math.Floor(rowXHi + 1e-9);
            int yRow0 = (int)(((iy % h) + h) % h) * w;
            int yRow1 = (int)((((iy + 1L) % h) + h) % h) * w;

            for (long ix = ixLo; ix <= ixHi + 1L; ix++)
            {
                int wx = (int)(((ix % w) + w) % w);
                double vA = samples[yRow0 + wx];
                double vB = samples[yRow1 + wx];
                if (vA < sMin) sMin = vA;
                if (vA > sMax) sMax = vA;
                if (vB < sMin) sMin = vB;
                if (vB > sMax) sMax = vB;
            }
        }

        if (!double.IsFinite(sMin) || !double.IsFinite(sMax))
        {
            return false;
        }

        boundMm = absWeightedHeight * Math.Max(0.0, sMax - sMin);
        return double.IsFinite(boundMm);
    }

    internal static double ComputeSubTexelLipschitzBoundMm(
        TextureField tex,
        double absWeightedHeight,
        long ixLo,
        long ixHi,
        long iyLo,
        long iyHi,
        double dxTexels,
        double dyTexels)
    {
        int w = tex.Width;
        int h = tex.Height;
        ReadOnlySpan<double> samples = tex.SamplesSpan;

        static int WrapIdx(long index, int length)
        {
            long wrapped = index % length;
            return (int)(wrapped < 0 ? wrapped + length : wrapped);
        }

        static double MaxCatmullRomSlope1D(double p0, double p1, double p2, double p3)
        {
            double a = 0.5 * (-p0 + p2);
            double b = (2.0 * p0) - (5.0 * p1) + (4.0 * p2) - p3;
            double c = 1.5 * (-p0 + (3.0 * p1) - (3.0 * p2) + p3);
            double maxSlope = Math.Max(Math.Abs(a), Math.Abs(a + b + c));
            if (Math.Abs(c) > 1e-15)
            {
                double tStar = -b / (2.0 * c);
                if (tStar > 0.0 && tStar < 1.0)
                {
                    maxSlope = Math.Max(maxSlope, Math.Abs(a + (b * tStar) + (c * tStar * tStar)));
                }
            }

            return maxSlope;
        }

        static double MaxCatmullRomClampOvershoot1D(double p0, double p1, double p2, double p3)
        {
            double lo = Math.Min(p1, p2);
            double hi = Math.Max(p1, p2);
            double b1 = p1 + ((p2 - p0) / 6.0);
            double b2 = p2 - ((p3 - p1) / 6.0);
            double maxB = Math.Max(b1, b2);
            double minB = Math.Min(b1, b2);
            return Math.Max(0.0, Math.Max(maxB - hi, lo - minB));
        }

        double maxRowSlope = 0.0;
        double maxColSlope = 0.0;
        double seamJump = 0.0;

        for (long iy = iyLo; iy <= iyHi; iy++)
        {
            for (long ix = ixLo; ix <= ixHi; ix++)
            {
                for (int ry = -1; ry <= 2; ry++)
                {
                    int row = WrapIdx(iy + ry, h) * w;
                    double s = MaxCatmullRomSlope1D(
                        samples[row + WrapIdx(ix - 1L, w)],
                        samples[row + WrapIdx(ix, w)],
                        samples[row + WrapIdx(ix + 1L, w)],
                        samples[row + WrapIdx(ix + 2L, w)]);
                    if (s > maxRowSlope) maxRowSlope = s;
                }

                for (int cx = -1; cx <= 2; cx++)
                {
                    int col = WrapIdx(ix + cx, w);
                    double s = MaxCatmullRomSlope1D(
                        samples[(WrapIdx(iy - 1L, h) * w) + col],
                        samples[(WrapIdx(iy, h) * w) + col],
                        samples[(WrapIdx(iy + 1L, h) * w) + col],
                        samples[(WrapIdx(iy + 2L, h) * w) + col]);
                    if (s > maxColSlope) maxColSlope = s;
                }
            }
        }

        if (ixHi > ixLo)
        {
            int seamCol = WrapIdx(ixHi, w);
            for (long iy = iyLo; iy <= iyHi; iy++)
            {
                double ov = MaxCatmullRomClampOvershoot1D(
                    samples[(WrapIdx(iy - 1L, h) * w) + seamCol],
                    samples[(WrapIdx(iy, h) * w) + seamCol],
                    samples[(WrapIdx(iy + 1L, h) * w) + seamCol],
                    samples[(WrapIdx(iy + 2L, h) * w) + seamCol]);
                if (ov > seamJump) seamJump = ov;
            }
        }

        if (iyHi > iyLo)
        {
            int seamRow = WrapIdx(iyHi, h) * w;
            for (long ix = ixLo; ix <= ixHi; ix++)
            {
                double ov = MaxCatmullRomClampOvershoot1D(
                    samples[seamRow + WrapIdx(ix - 1L, w)],
                    samples[seamRow + WrapIdx(ix, w)],
                    samples[seamRow + WrapIdx(ix + 1L, w)],
                    samples[seamRow + WrapIdx(ix + 2L, w)]);
                if (ov > seamJump) seamJump = ov;
            }
        }

        double maxDx = 1.25 * maxRowSlope;
        double maxDy = 1.25 * maxColSlope;
        return absWeightedHeight * ((maxDx * dxTexels) + (maxDy * dyTexels) + seamJump);
    }
}
