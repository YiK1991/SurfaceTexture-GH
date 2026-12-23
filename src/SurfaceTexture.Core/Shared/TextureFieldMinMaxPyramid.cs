using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Lazy 2D min/max mipmap hierarchy for conservative texture range bounds on <see cref="TextureField"/>.</summary>
internal sealed class TextureFieldMinMaxPyramid
{
    /// <summary>
    /// Upper bound on the dilated texel box <see cref="TextureField.SampleRepeatRangeExact"/> reads directly, in texels. One
    /// exact query costs at most 256 sample reads per active channel, which keeps a per-triangle assessment cheap;
    /// a larger box falls back to <see cref="TextureField.SampleRepeatRange"/>.
    /// </summary>
    private const int ExactRangePixelBudget = 256;

    private readonly MinMaxLevel[] _levels;

    private readonly struct MinMaxLevel
    {
        internal MinMaxLevel(int width, int height, double[] min, double[] max)
        {
            Width = width;
            Height = height;
            Min = min;
            Max = max;
        }

        internal int Width { get; }
        internal int Height { get; }
        internal double[] Min { get; }
        internal double[] Max { get; }
    }

    /// <summary>
    /// Computes conservative minimum and maximum normalized texture values over the axis-aligned
    /// repeating UV box <c>[minU, maxU] x [minV, maxV]</c> using a 2D min/max mipmap hierarchy.
    /// Because bilinear interpolation lies strictly inside the convex hull of the four surrounding
    /// texels, this bound guarantees zero false negatives on small features inside large triangles.
    /// </summary>
    internal static void SampleRepeatRange(
        TextureField field,
        ref TextureFieldMinMaxPyramid? pyramid,
        double minU,
        double maxU,
        double minV,
        double maxV,
        out double minSample,
        out double maxSample)
    {
        if (!double.IsFinite(minU) || !double.IsFinite(maxU) ||
            !double.IsFinite(minV) || !double.IsFinite(maxV))
        {
            minSample = 0.0;
            maxSample = 1.0;
            return;
        }

        if (maxU < minU)
        {
            (minU, maxU) = (maxU, minU);
        }

        if (maxV < minV)
        {
            (minV, maxV) = (maxV, minV);
        }

        double spanU = maxU - minU;
        double spanV = maxV - minV;
        if (spanU >= 1.0 && spanV >= 1.0)
        {
            minSample = field.GlobalMin;
            maxSample = field.GlobalMax;
            return;
        }

        MinMaxLevel[] levels = Ensure(field, ref pyramid)._levels;

        // Map continuous repeating [minU, maxU] to bilinear stencil texel span [px0, px1].
        int sx0, sx1, sx2, sx3;
        int sy0, sy1, sy2, sy3;
        int xSegCount = ResolveWrappedTexelSegments(minU, spanU, field.Width, out sx0, out sx1, out sx2, out sx3);
        int ySegCount = ResolveWrappedTexelSegments(minV, spanV, field.Height, out sy0, out sy1, out sy2, out sy3);

        double overallMin = double.PositiveInfinity;
        double overallMax = double.NegativeInfinity;
        for (int xi = 0; xi < xSegCount; xi++)
        {
            int ax0 = xi == 0 ? sx0 : sx2;
            int ax1 = xi == 0 ? sx1 : sx3;
            for (int yi = 0; yi < ySegCount; yi++)
            {
                int ay0 = yi == 0 ? sy0 : sy2;
                int ay1 = yi == 0 ? sy1 : sy3;
                QueryPyramidBox(levels, ax0, ax1, ay0, ay1, ref overallMin, ref overallMax);
            }
        }

        if (!double.IsFinite(overallMin) || !double.IsFinite(overallMax))
        {
            minSample = 0.0;
            maxSample = 1.0;
            return;
        }

        minSample = overallMin;
        maxSample = overallMax;
    }

    /// <summary>
    /// The EXACT range of <see cref="TextureField.SampleRepeatSmooth"/> over the axis-aligned repeating UV box
    /// <c>[minU, maxU] x [minV, maxV]</c>. The clamped Catmull-Rom output never leaves the min/max of its inner 2x2
    /// stencil (texels x0, x1 / y0, y1 where x0 = floor((u mod 1)*field.Width - 0.5)), and across this box the sampler's
    /// stencils start at <c>floor(minU*field.Width - 0.5)</c> and end at <c>floor(maxU*field.Width - 0.5)</c>, whose last stencil
    /// column is one texel beyond. So the bound is exactly the min/max over that dilated texel box, wrapped - not a
    /// block-aligned pyramid hull that can reach past the box. Every sample in the box lies inside it.
    /// Falls back to <see cref="TextureField.SampleRepeatRange"/> and reports <paramref name="exact"/> = false when the box is not
    /// finite or its dilated texel count exceeds <see cref="ExactRangePixelBudget"/>.
    /// </summary>
    internal static void SampleRepeatRangeExact(
        TextureField field,
        ref TextureFieldMinMaxPyramid? pyramid,
        double minU,
        double maxU,
        double minV,
        double maxV,
        out double minSample,
        out double maxSample,
        out bool exact)
    {
        exact = false;
        minSample = 0.0;
        maxSample = 1.0;
        if (!double.IsFinite(minU) || !double.IsFinite(maxU) ||
            !double.IsFinite(minV) || !double.IsFinite(maxV))
        {
            return;
        }

        if (maxU < minU)
        {
            (minU, maxU) = (maxU, minU);
        }

        if (maxV < minV)
        {
            (minV, maxV) = (maxV, minV);
        }

        if (!TryResolveDilatedTexelSpan(minU, maxU, field.Width, out long firstX, out int countX) ||
            !TryResolveDilatedTexelSpan(minV, maxV, field.Height, out long firstY, out int countY) ||
            (long)countX * countY > ExactRangePixelBudget)
        {
            SampleRepeatRange(field, ref pyramid, minU, maxU, minV, maxV, out minSample, out maxSample);
            return;
        }

        double minValue = double.PositiveInfinity;
        double maxValue = double.NegativeInfinity;
        for (int yi = 0; yi < countY; yi++)
        {
            int row = TextureField.WrapIndex(firstY + yi, field.Height) * field.Width;
            for (int xi = 0; xi < countX; xi++)
            {
                double value = field.RawSamples[row + TextureField.WrapIndex(firstX + xi, field.Width)];
                if (value < minValue)
                {
                    minValue = value;
                }

                if (value > maxValue)
                {
                    maxValue = value;
                }
            }
        }

        minSample = minValue;
        maxSample = maxValue;
        exact = true;
    }

    /// <summary>
    /// The wrapped texel span a continuous coordinate interval reaches: stencil column
    /// <c>floor(minCoord*dimension - 0.5)</c> through one texel past <c>floor(maxCoord*dimension - 0.5)</c>.
    /// A whole period (or more) is every texel; indices beyond a 53-bit double are refused so the caller falls back.
    /// </summary>
    private static bool TryResolveDilatedTexelSpan(
        double minCoord,
        double maxCoord,
        int dimension,
        out long first,
        out int count)
    {
        first = 0;
        count = dimension;
        double low = Math.Floor((minCoord * dimension) - 0.5);
        double high = Math.Floor((maxCoord * dimension) - 0.5) + 1.0;
        double span = high - low + 1.0;
        if (!double.IsFinite(span) || span >= dimension)
        {
            return true;
        }

        if (!(span >= 1.0) || Math.Abs(low) > 9007199254740992.0)
        {
            return false;
        }

        first = (long)low;
        count = (int)span;
        return true;
    }

    private static int ResolveWrappedTexelSegments(
        double minCoord,
        double span,
        int dimension,
        out int s0,
        out int e0,
        out int s1,
        out int e1)
    {
        s0 = 0;
        e0 = dimension - 1;
        s1 = 0;
        e1 = -1;
        if (span >= 1.0)
        {
            return 1;
        }

        double fracMin = minCoord - Math.Floor(minCoord);
        double xStart = (fracMin * dimension) - 0.5;
        double xEnd = ((fracMin + span) * dimension) - 0.5;
        long p0 = (long)Math.Floor(xStart);
        long p1 = (long)Math.Floor(xEnd) + 1L;
        long count = p1 - p0 + 1L;
        if (count >= dimension)
        {
            return 1;
        }

        int w0 = TextureField.WrapIndex(p0, dimension);
        int w1 = TextureField.WrapIndex(p1, dimension);
        if (w0 <= w1)
        {
            s0 = w0;
            e0 = w1;
            return 1;
        }

        s0 = w0;
        e0 = dimension - 1;
        s1 = 0;
        e1 = w1;
        return 2;
    }

    private static void QueryPyramidBox(
        MinMaxLevel[] pyramid,
        int x0,
        int x1,
        int y0,
        int y1,
        ref double minVal,
        ref double maxVal)
    {
        int span = Math.Max(x1 - x0 + 1, y1 - y0 + 1);
        int level = 0;
        while (level + 1 < pyramid.Length && (span >> level) > 4)
        {
            level++;
        }

        MinMaxLevel mip = pyramid[level];
        int bx0 = Math.Clamp(x0 >> level, 0, mip.Width - 1);
        int bx1 = Math.Clamp(x1 >> level, 0, mip.Width - 1);
        int by0 = Math.Clamp(y0 >> level, 0, mip.Height - 1);
        int by1 = Math.Clamp(y1 >> level, 0, mip.Height - 1);
        int w = mip.Width;
        double[] mins = mip.Min;
        double[] maxs = mip.Max;
        for (int y = by0; y <= by1; y++)
        {
            int row = y * w;
            for (int x = bx0; x <= bx1; x++)
            {
                double lo = mins[row + x];
                double hi = maxs[row + x];
                if (lo < minVal) minVal = lo;
                if (hi > maxVal) maxVal = hi;
            }
        }
    }

    private static TextureFieldMinMaxPyramid Ensure(TextureField field, ref TextureFieldMinMaxPyramid? pyramid)
    {
        if (pyramid is not null) return pyramid;
        pyramid = new TextureFieldMinMaxPyramid(field);
        return pyramid;
    }

    private TextureFieldMinMaxPyramid(TextureField field)
    {
        var levels = new System.Collections.Generic.List<MinMaxLevel>();
        levels.Add(new MinMaxLevel(field.Width, field.Height, field.RawSamples, field.RawSamples));
        int curW = field.Width;
        int curH = field.Height;
        while (curW > 1 || curH > 1)
        {
            MinMaxLevel prev = levels[^1];
            int nextW = Math.Max(1, (curW + 1) >> 1);
            int nextH = Math.Max(1, (curH + 1) >> 1);
            var nextMin = new double[nextW * nextH];
            var nextMax = new double[nextW * nextH];
            for (int y = 0; y < nextH; y++)
            {
                int py0 = y << 1;
                int py1 = Math.Min(py0 + 1, curH - 1);
                for (int x = 0; x < nextW; x++)
                {
                    int px0 = x << 1;
                    int px1 = Math.Min(px0 + 1, curW - 1);
                    int i00 = (py0 * curW) + px0;
                    int i10 = (py0 * curW) + px1;
                    int i01 = (py1 * curW) + px0;
                    int i11 = (py1 * curW) + px1;
                    double lo = Math.Min(Math.Min(prev.Min[i00], prev.Min[i10]), Math.Min(prev.Min[i01], prev.Min[i11]));
                    double hi = Math.Max(Math.Max(prev.Max[i00], prev.Max[i10]), Math.Max(prev.Max[i01], prev.Max[i11]));
                    int dst = (y * nextW) + x;
                    nextMin[dst] = lo;
                    nextMax[dst] = hi;
                }
            }

            levels.Add(new MinMaxLevel(nextW, nextH, nextMin, nextMax));
            curW = nextW;
            curH = nextH;
        }

        MinMaxLevel[] built = levels.ToArray();
        _levels = built;
    }
}
