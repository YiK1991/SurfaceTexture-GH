using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Solve-local O(W * H) precomputed index over a processed <see cref="TextureField"/> supporting
/// O(1) wrapped halo OLS fits, O(1) RMS lower-bound rejections, O(1) axis-invariance checks,
/// and O(1) peak/valley/crest feature queries.
/// </summary>
internal sealed class DemandFieldIndex
{
    internal const double MinSignificantVariation = 2.0 / 255.0;

    [ThreadStatic]
    private static long _threadConstructionCount;

    private readonly int _stride;
    private readonly double[] _sumT;
    private readonly double[] _sumXT;
    private readonly double[] _sumYT;
    private readonly double[] _sumT2;
    private readonly double _totalSumT2FullGrid;
    private readonly int[] _peakValleyPrefix;
    private readonly int[] _diffUPrefix;
    private readonly int[] _diffVPrefix;
    private readonly (int X, int Y, double Variation)[] _significantExtrema;
    internal readonly MaxVarLevel[]? _varPyramid;

    internal readonly struct MaxVarLevel
    {
        internal MaxVarLevel(int width, int height, double[] max)
        {
            Width = width;
            Height = height;
            Max = max;
        }

        internal int Width { get; }
        internal int Height { get; }
        internal double[] Max { get; }
    }

    internal DemandFieldIndex(TextureField field)
    {
        ArgumentNullException.ThrowIfNull(field);
        _threadConstructionCount++;
        Field = field;
        Width = field.Width;
        Height = field.Height;
        _stride = Width + 1;

        ReadOnlySpan<double> samples = field.SamplesSpan;
        GlobalMin = field.GlobalMin;
        GlobalMax = field.GlobalMax;
        GlobalAmplitude = field.GlobalAmplitude;
        Anchor = 0.5 * (GlobalMin + GlobalMax);

        int tableLen = checked((Width + 1) * (Height + 1));
        _sumT = new double[tableLen];
        _sumXT = new double[tableLen];
        _sumYT = new double[tableLen];
        _sumT2 = new double[tableLen];
        _peakValleyPrefix = new int[tableLen];
        _diffUPrefix = new int[tableLen];
        _diffVPrefix = new int[tableLen];

        for (int y = 0; y < Height; y++)
        {
            int rowOffset = y * Width;
            int prevRowOffset = DemandFieldIndexPyramid.WrapIndex(y - 1L, Height) * Width;
            int dstRow = (y + 1) * _stride;
            int dstPrevRow = y * _stride;

            double rowT = 0.0;
            double rowXT = 0.0;
            double rowYT = 0.0;
            double rowT2 = 0.0;
            int rowDiffU = 0;
            int rowDiffV = 0;

            for (int x = 0; x < Width; x++)
            {
                double val = samples[rowOffset + x];
                double anchored = val - Anchor;
                rowT += anchored;
                rowXT += x * anchored;
                rowYT += y * anchored;
                rowT2 += anchored * anchored;

                double leftVal = samples[rowOffset + DemandFieldIndexPyramid.WrapIndex(x - 1L, Width)];
                double upVal = samples[prevRowOffset + x];
                if (Math.Abs(val - leftVal) > 1e-13) rowDiffU++;
                if (Math.Abs(val - upVal) > 1e-13) rowDiffV++;

                int dst = dstRow + x + 1;
                int above = dstPrevRow + x + 1;
                _sumT[dst] = _sumT[above] + rowT;
                _sumXT[dst] = _sumXT[above] + rowXT;
                _sumYT[dst] = _sumYT[above] + rowYT;
                _sumT2[dst] = _sumT2[above] + rowT2;
                _diffUPrefix[dst] = _diffUPrefix[above] + rowDiffU;
                _diffVPrefix[dst] = _diffVPrefix[above] + rowDiffV;
            }
        }

        _totalSumT2FullGrid = _sumT2[(Height * _stride) + Width];

        // One-time O(W * H) classification: the field's own bucket-ordered feature index arrays, traversed in place.
        field.GetIndexedFeatures(
            out ReadOnlySpan<int> featureX,
            out ReadOnlySpan<int> featureY,
            out ReadOnlySpan<double> featureVariation,
            out ReadOnlySpan<byte> featureKind);
        var sigExtrema = new List<(int X, int Y, double Variation)>();

        for (int i = 0; i < featureX.Length; i++)
        {
            int x = featureX[i];
            int y = featureY[i];
            double variation = featureVariation[i];
            TextureFeatureKind kind = (TextureFeatureKind)featureKind[i];
            int dst = ((y + 1) * _stride) + x + 1;
            bool isPeakOrValley = kind == TextureFeatureKind.Peak || kind == TextureFeatureKind.Valley;
            if (isPeakOrValley)
            {
                _peakValleyPrefix[dst] = 1;
                if (variation > MinSignificantVariation)
                {
                    sigExtrema.Add((x, y, variation));
                }
            }
            else if (variation > MinSignificantVariation && DemandFieldIndexPyramid.IsAxisExtremumOrPlateauLip(samples, Width, Height, x, y))
            {
                // Catch 1D straight grooves/ridges and plateau lips (emitted as Edge by 8-neighbor check).
                _peakValleyPrefix[dst] = 1;
                sigExtrema.Add((x, y, variation));
            }
        }

        for (int y = 0; y < Height; y++)
        {
            int dstRow = (y + 1) * _stride;
            int dstPrevRow = y * _stride;
            int rowPv = 0;
            for (int x = 0; x < Width; x++)
            {
                int dst = dstRow + x + 1;
                rowPv += _peakValleyPrefix[dst];
                _peakValleyPrefix[dst] = _peakValleyPrefix[dstPrevRow + x + 1] + rowPv;
            }
        }

        _significantExtrema = sigExtrema.ToArray();
        _varPyramid = _significantExtrema.Length > 64 ? DemandFieldIndexPyramid.BuildMaxVarPyramid(Width, Height, _significantExtrema) : null;
    }

    internal TextureField Field { get; }

    internal int Width { get; }

    internal int Height { get; }

    internal double GlobalMin { get; }

    internal double GlobalMax { get; }

    internal double GlobalAmplitude { get; }

    internal double Anchor { get; }

    internal bool HasAnySignificantExtrema => _significantExtrema.Length > 0;

    internal ReadOnlySpan<(int X, int Y, double Variation)> SignificantExtrema => _significantExtrema;

    internal static long ThreadConstructionCount => _threadConstructionCount;

    internal static void ValidateForField(DemandFieldIndex? index, TextureField field, string paramName)
    {
        if (index is not null && !ReferenceEquals(index.Field, field))
        {
            throw new ArgumentException("Precomputed DemandFieldIndex must belong to the provided TextureField.", paramName);
        }
    }

    internal static double ComputeGlobalBaseAllowance(
        double globalAmplitude,
        double absHeight,
        double errorAllowanceMm,
        double? relativeFeatureAllowanceFraction) =>
        relativeFeatureAllowanceFraction is { } relFrac && globalAmplitude > 0.0
            ? Math.Min(errorAllowanceMm, Math.Max(1e-6, relFrac * absHeight * globalAmplitude))
            : errorAllowanceMm;

    internal double ComputeLocalEffectiveAllowance(
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double absHeight,
        double globalBaseAllow,
        double? relativeFeatureAllowanceFraction)
    {
        if (relativeFeatureAllowanceFraction is not { } relFrac || !HasAnySignificantExtrema || absHeight == 0.0)
        {
            return globalBaseAllow;
        }

        double maxFeatureVar = QueryMaxExtremumVariation(uMin, uMax, vMin, vMax);
        if (maxFeatureVar <= MinSignificantVariation)
        {
            return globalBaseAllow;
        }

        Field.SampleRepeatRange(uMin, uMax, vMin, vMax, out double minSample, out double maxSample);
        double effectiveAmp = Math.Max(maxFeatureVar, Math.Max(0.0, maxSample - minSample));
        double noiseFloor = MinSignificantVariation * absHeight;
        double featureAllow = Math.Max(noiseFloor, relFrac * effectiveAmp * absHeight);
        return Math.Min(globalBaseAllow, featureAllow);
    }

    internal void ComputeAffineOlsAndSseBounds(
        long ixLo,
        long ixHi,
        long iyLo,
        long iyHi,
        out double a0,
        out double au,
        out double av,
        out double cu,
        out double cv,
        out double sseLower,
        out double sseUpper)
    {
        long nx = ixHi - ixLo + 1L;
        long ny = iyHi - iyLo + 1L;
        cu = (ixLo + (0.5 * nx)) / Width;
        cv = (iyLo + (0.5 * ny)) / Height;

        Span<(int Start, int End, long Shift)> xSegs = stackalloc (int, int, long)[4];
        Span<(int Start, int End, long Shift)> ySegs = stackalloc (int, int, long)[4];
        int xSegCount = DemandFieldIndexPyramid.DecomposeInterval(ixLo, ixHi, Width, ixLo, xSegs, out long fullPeriodsX, out long fullSumShiftX);
        int ySegCount = DemandFieldIndexPyramid.DecomposeInterval(iyLo, iyHi, Height, iyLo, ySegs, out long fullPeriodsY, out long fullSumShiftY);

        double sumT = 0.0;
        double sumDxT = 0.0;
        double sumDyT = 0.0;
        double sumT2 = 0.0;

        // Accumulate full period blocks first if any, then <= 2 partial wrapped segments per axis,
        // with integer texel coordinates rebased relative to (ixLo, iyLo) to avoid float64 cancellation on large offsets.
        if (fullPeriodsX > 0 && fullPeriodsY > 0)
        {
            QueryRectSat(0, Width - 1, 0, Height - 1, out double ft, out double fxt, out double fyt, out double ft2);
            double fp = (double)fullPeriodsX * fullPeriodsY;
            sumT += fp * ft;
            sumDxT += (fp * fxt) + (fullPeriodsY * fullSumShiftX * ft);
            sumDyT += (fp * fyt) + (fullPeriodsX * fullSumShiftY * ft);
            sumT2 += fp * ft2;
        }

        if (fullPeriodsX > 0)
        {
            for (int yi = 0; yi < ySegCount; yi++)
            {
                (int y0, int y1, long sy) = ySegs[yi];
                QueryRectSat(0, Width - 1, y0, y1, out double st, out double sxt, out double syt, out double st2);
                sumT += fullPeriodsX * st;
                sumDxT += (fullPeriodsX * sxt) + (fullSumShiftX * st);
                sumDyT += fullPeriodsX * (syt + (sy * st));
                sumT2 += fullPeriodsX * st2;
            }
        }

        if (fullPeriodsY > 0)
        {
            for (int xi = 0; xi < xSegCount; xi++)
            {
                (int x0, int x1, long sx) = xSegs[xi];
                QueryRectSat(x0, x1, 0, Height - 1, out double st, out double sxt, out double syt, out double st2);
                sumT += fullPeriodsY * st;
                sumDxT += fullPeriodsY * (sxt + (sx * st));
                sumDyT += (fullPeriodsY * syt) + (fullSumShiftY * st);
                sumT2 += fullPeriodsY * st2;
            }
        }

        for (int yi = 0; yi < ySegCount; yi++)
        {
            (int y0, int y1, long sy) = ySegs[yi];
            for (int xi = 0; xi < xSegCount; xi++)
            {
                (int x0, int x1, long sx) = xSegs[xi];
                QueryRectSat(x0, x1, y0, y1, out double st, out double sxt, out double syt, out double st2);
                sumT += st;
                sumDxT += sxt + (sx * st);
                sumDyT += syt + (sy * st);
                sumT2 += st2;
            }
        }

        double count = (double)nx * ny;
        double a0Shifted = sumT / count;
        double sumSxT = (2.0 * sumDxT) - ((nx - 1L) * sumT);
        double sumSyT = (2.0 * sumDyT) - ((ny - 1L) * sumT);
        double sumSx2 = ny * ((double)nx * (((double)nx * nx) - 1.0) / 3.0);
        double sumSy2 = nx * ((double)ny * (((double)ny * ny) - 1.0) / 3.0);

        au = sumSx2 > 0.0 ? (2.0 * Width * sumSxT) / sumSx2 : 0.0;
        av = sumSy2 > 0.0 ? (2.0 * Height * sumSyT) / sumSy2 : 0.0;
        a0 = a0Shifted + Anchor;

        double fitNormSq = ((sumT * sumT) / count)
            + (sumSx2 > 0.0 ? (sumSxT * sumSxT) / sumSx2 : 0.0)
            + (sumSy2 > 0.0 ? (sumSyT * sumSyT) / sumSy2 : 0.0);
        double sse = sumT2 - fitNormSq;
        double termScale = Math.Max(_totalSumT2FullGrid, count * 0.25 * GlobalAmplitude * GlobalAmplitude);
        double epsSse = 1e-11 * Math.Max(1e-24, termScale);
        sseLower = Math.Max(0.0, sse - epsSse);
        sseUpper = Math.Max(0.0, sse) + epsSse;
    }

    internal bool IsUniformAlongV(long ixLo, long ixHi, long iyLo, long iyHi)
    {
        if (iyHi <= iyLo)
        {
            return true;
        }

        if (iyHi - iyLo + 1L >= Height)
        {
            return QueryWrappedIntCount(_diffVPrefix, ixLo, ixHi, 0, Height - 1) == 0;
        }

        return QueryWrappedIntCount(_diffVPrefix, ixLo, ixHi, iyLo + 1L, iyHi) == 0;
    }

    internal bool IsUniformAlongU(long ixLo, long ixHi, long iyLo, long iyHi)
    {
        if (ixHi <= ixLo)
        {
            return true;
        }

        if (ixHi - ixLo + 1L >= Width)
        {
            return QueryWrappedIntCount(_diffUPrefix, 0, Width - 1, iyLo, iyHi) == 0;
        }

        return QueryWrappedIntCount(_diffUPrefix, ixLo + 1L, ixHi, iyLo, iyHi) == 0;
    }

    internal bool ContainsOpenInteriorPeakOrValley(double uMin, double uMax, double vMin, double vMax)
    {
        if (!HasAnyPeakValleyInGrid())
        {
            return false;
        }

        if (!DemandFieldIndexPyramid.TryResolveOpenInteriorTexelSpan(uMin, uMax, Width, out long kxLo, out long kxHi) ||
            !DemandFieldIndexPyramid.TryResolveOpenInteriorTexelSpan(vMin, vMax, Height, out long kyLo, out long kyHi))
        {
            return false;
        }

        return QueryWrappedIntCount(_peakValleyPrefix, kxLo, kxHi, kyLo, kyHi) > 0;
    }

    internal double QueryMaxExtremumVariation(double uMin, double uMax, double vMin, double vMax)
    {
        if (_significantExtrema.Length == 0)
        {
            return 0.0;
        }

        // Cover the exact dilated 2x2 sampler support so feature shoulders/flanks inside [uMin, uMax] x [vMin, vMax]
        // inherit the local feature's effective allowance even when the extremum texel center lies on a cell boundary.
        DemandFieldIndexPyramid.ResolveDilatedSupportSpan(uMin, uMax, Width, out long kxLo, out long kxHi);
        DemandFieldIndexPyramid.ResolveDilatedSupportSpan(vMin, vMax, Height, out long kyLo, out long kyHi);

        if (QueryWrappedIntCount(_peakValleyPrefix, kxLo, kxHi, kyLo, kyHi) == 0)
        {
            return 0.0;
        }

        if (kxHi - kxLo + 1L >= Width && kyHi - kyLo + 1L >= Height)
        {
            double globalMaxVar = 0.0;
            for (int i = 0; i < _significantExtrema.Length; i++)
            {
                if (_significantExtrema[i].Variation > globalMaxVar)
                {
                    globalMaxVar = _significantExtrema[i].Variation;
                }
            }

            return globalMaxVar;
        }

        DemandFieldIndexPyramid.ResolveWrappedBounds(kxLo, kxHi, Width, out int xSegs, out int sx0, out int ex0, out int sx1, out int ex1);
        DemandFieldIndexPyramid.ResolveWrappedBounds(kyLo, kyHi, Height, out int ySegs, out int sy0, out int ey0, out int sy1, out int ey1);

        double maxVar = 0.0;
        if (_varPyramid is { } pyramid)
        {
            for (int xi = 0; xi < xSegs; xi++)
            {
                int ax0 = xi == 0 ? sx0 : sx1;
                int ax1 = xi == 0 ? ex0 : ex1;
                for (int yi = 0; yi < ySegs; yi++)
                {
                    int ay0 = yi == 0 ? sy0 : sy1;
                    int ay1 = yi == 0 ? ey0 : ey1;
                    DemandFieldIndexPyramid.QueryMaxVarPyramid(pyramid, ax0, ax1, ay0, ay1, ref maxVar);
                }
            }

            return maxVar;
        }

        for (int i = 0; i < _significantExtrema.Length; i++)
        {
            (int ex, int ey, double v) = _significantExtrema[i];
            if (v <= maxVar)
            {
                continue;
            }

            bool inX = (ex >= sx0 && ex <= ex0) || (xSegs == 2 && ex >= sx1 && ex <= ex1);
            if (!inX) continue;
            bool inY = (ey >= sy0 && ey <= ey0) || (ySegs == 2 && ey >= sy1 && ey <= ey1);
            if (inY)
            {
                maxVar = v;
            }
        }

        return maxVar;
    }

    private bool HasAnyPeakValleyInGrid() => _peakValleyPrefix[(Height * _stride) + Width] > 0;

    internal int QueryWrappedIntCount(int[] prefix, long ixLo, long ixHi, long iyLo, long iyHi)
    {
        if (ixHi < ixLo || iyHi < iyLo) return 0;
        DemandFieldIndexPyramid.ResolveWrappedBounds(ixLo, ixHi, Width, out int xSegs, out int sx0, out int ex0, out int sx1, out int ex1);
        DemandFieldIndexPyramid.ResolveWrappedBounds(iyLo, iyHi, Height, out int ySegs, out int sy0, out int ey0, out int sy1, out int ey1);
        int total = 0;
        for (int xi = 0; xi < xSegs; xi++)
        {
            int ax0 = xi == 0 ? sx0 : sx1; int ax1 = xi == 0 ? ex0 : ex1;
            for (int yi = 0; yi < ySegs; yi++)
            {
                int ay0 = yi == 0 ? sy0 : sy1; int ay1 = yi == 0 ? ey0 : ey1;
                int r1 = (ay1 + 1) * _stride; int r0 = ay0 * _stride;
                total += prefix[r1 + ax1 + 1] - prefix[r0 + ax1 + 1] - prefix[r1 + ax0] + prefix[r0 + ax0];
            }
        }
        return total;
    }

    internal void QueryRectSat(int x0, int x1, int y0, int y1, out double sT, out double sXT, out double sYT, out double sT2)
    {
        int r1 = (y1 + 1) * _stride; int r0 = y0 * _stride; int c1 = x1 + 1; int c0 = x0;
        int i11 = r1 + c1; int i01 = r0 + c1; int i10 = r1 + c0; int i00 = r0 + c0;
        sT = _sumT[i11] - _sumT[i01] - _sumT[i10] + _sumT[i00];
        sXT = _sumXT[i11] - _sumXT[i01] - _sumXT[i10] + _sumXT[i00];
        sYT = _sumYT[i11] - _sumYT[i01] - _sumYT[i10] + _sumYT[i00];
        sT2 = _sumT2[i11] - _sumT2[i01] - _sumT2[i10] + _sumT2[i00];
    }
}
