using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Prefix-sum, wrapped-interval and max-variation pyramid helpers for <see cref="DemandFieldIndex"/>.</summary>
internal static class DemandFieldIndexPyramid
{
    internal static bool TryResolveOpenInteriorTexelSpan(double minCoord, double maxCoord, int dim, out long kLo, out long kHi)
    {
        double eps = 1e-12 * Math.Max(1.0, maxCoord - minCoord);
        double loCoord = minCoord + eps;
        double hiCoord = maxCoord - eps;
        if (hiCoord < loCoord)
        {
            kLo = 0;
            kHi = -1;
            return false;
        }

        kLo = (long)Math.Ceiling((loCoord * dim) - 0.5);
        kHi = (long)Math.Floor((hiCoord * dim) - 0.5);
        return kHi >= kLo;
    }

    internal static void ResolveDilatedSupportSpan(double minCoord, double maxCoord, int dim, out long kLo, out long kHi)
    {
        double eps = 1e-11 * Math.Max(1.0, Math.Max(Math.Abs(minCoord), Math.Abs(maxCoord)) * dim);
        kLo = (long)Math.Floor((minCoord * dim) - 0.5 - eps);
        kHi = (long)Math.Floor((maxCoord * dim) - 0.5 + eps) + 1L;
    }

    internal static void ResolveWrappedBounds(
        long lo,
        long hi,
        int dim,
        out int segCount,
        out int s0,
        out int e0,
        out int s1,
        out int e1)
    {
        long count = hi - lo + 1L;
        if (count >= dim)
        {
            segCount = 1;
            s0 = 0;
            e0 = dim - 1;
            s1 = 0;
            e1 = -1;
            return;
        }

        int w0 = WrapIndex(lo, dim);
        int w1 = WrapIndex(hi, dim);
        if (w0 <= w1)
        {
            segCount = 1;
            s0 = w0;
            e0 = w1;
            s1 = 0;
            e1 = -1;
            return;
        }

        segCount = 2;
        s0 = w0;
        e0 = dim - 1;
        s1 = 0;
        e1 = w1;
    }

    internal static int DecomposeInterval(
        long lo,
        long hi,
        int dim,
        long rebaseOrigin,
        Span<(int Start, int End, long Shift)> partials,
        out long fullPeriods,
        out long fullSumShift)
    {
        fullPeriods = 0;
        fullSumShift = 0;
        int partialCount = 0;
        long cur = lo;

        while (cur <= hi)
        {
            int wStart = WrapIndex(cur, dim);
            long rem = hi - cur + 1L;
            if (wStart == 0 && rem >= dim)
            {
                long k = rem / dim;
                long firstShift = cur - rebaseOrigin;
                fullPeriods += k;
                fullSumShift += (k * firstShift) + ((long)dim * k * (k - 1L) / 2L);
                cur += k * dim;
                continue;
            }

            int take = (int)Math.Min(rem, dim - wStart);
            partials[partialCount++] = (wStart, wStart + take - 1, (cur - wStart) - rebaseOrigin);
            cur += take;
        }

        return partialCount;
    }

    internal static bool IsAxisExtremumOrPlateauLip(ReadOnlySpan<double> samples, int w, int h, int x, int y)
    {
        double center = samples[(y * w) + x];
        int xm = WrapIndex(x - 1L, w);
        int xp = WrapIndex(x + 1L, w);
        int ym = WrapIndex(y - 1L, h);
        int yp = WrapIndex(y + 1L, h);
        int row = y * w;

        double l = samples[row + xm];
        double r = samples[row + xp];
        double u = samples[(ym * w) + x];
        double d = samples[(yp * w) + x];

        bool hExtOrLip = (w > 1) && (
            ((center >= l && center >= r) && (center > l || center > r)) ||
            ((center <= l && center <= r) && (center < l || center < r)));
        bool vExtOrLip = (h > 1) && (
            ((center >= u && center >= d) && (center > u || center > d)) ||
            ((center <= u && center <= d) && (center < u || center < d)));
        return hExtOrLip || vExtOrLip;
    }

    internal static DemandFieldIndex.MaxVarLevel[] BuildMaxVarPyramid(
        int width,
        int height,
        (int X, int Y, double Variation)[] extrema)
    {
        var baseGrid = new double[width * height];
        for (int i = 0; i < extrema.Length; i++)
        {
            (int x, int y, double v) = extrema[i];
            int idx = (y * width) + x;
            if (v > baseGrid[idx])
            {
                baseGrid[idx] = v;
            }
        }

        var levels = new List<DemandFieldIndex.MaxVarLevel> { new(width, height, baseGrid) };
        int curW = width;
        int curH = height;
        while (curW > 1 || curH > 1)
        {
            DemandFieldIndex.MaxVarLevel prev = levels[^1];
            int nextW = Math.Max(1, (curW + 1) >> 1);
            int nextH = Math.Max(1, (curH + 1) >> 1);
            var nextMax = new double[nextW * nextH];
            for (int y = 0; y < nextH; y++)
            {
                int py0 = y << 1;
                int py1 = Math.Min(py0 + 1, curH - 1);
                for (int x = 0; x < nextW; x++)
                {
                    int px0 = x << 1;
                    int px1 = Math.Min(px0 + 1, curW - 1);
                    double m = Math.Max(
                        Math.Max(prev.Max[(py0 * curW) + px0], prev.Max[(py0 * curW) + px1]),
                        Math.Max(prev.Max[(py1 * curW) + px0], prev.Max[(py1 * curW) + px1]));
                    nextMax[(y * nextW) + x] = m;
                }
            }

            levels.Add(new DemandFieldIndex.MaxVarLevel(nextW, nextH, nextMax));
            curW = nextW;
            curH = nextH;
        }

        return levels.ToArray();
    }

    internal static void QueryMaxVarPyramid(
        DemandFieldIndex.MaxVarLevel[] pyramid,
        int x0,
        int x1,
        int y0,
        int y1,
        ref double maxVal)
    {
        int xCount = x1 - x0 + 1;
        int yCount = y1 - y0 + 1;
        long cellCount = (long)xCount * yCount;
        int span = Math.Max(xCount, yCount);
        int level = 0;
        while (level + 1 < pyramid.Length && (cellCount >> (2 * level)) > 256 && (span >> level) > 16)
        {
            level++;
        }

        DemandFieldIndex.MaxVarLevel mip = pyramid[level];
        int bx0 = Math.Clamp(x0 >> level, 0, mip.Width - 1);
        int bx1 = Math.Clamp(x1 >> level, 0, mip.Width - 1);
        int by0 = Math.Clamp(y0 >> level, 0, mip.Height - 1);
        int by1 = Math.Clamp(y1 >> level, 0, mip.Height - 1);
        int w = mip.Width;
        double[] maxs = mip.Max;
        for (int y = by0; y <= by1; y++)
        {
            int row = y * w;
            for (int x = bx0; x <= bx1; x++)
            {
                double hi = maxs[row + x];
                if (hi > maxVal) maxVal = hi;
            }
        }
    }

    internal static int WrapIndex(long index, int length)
    {
        long wrapped = index % length;
        return (int)(wrapped < 0 ? wrapped + length : wrapped);
    }
}
