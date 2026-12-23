using System;

namespace SurfaceTexture.Grasshopper.Core;

internal enum TextureNeutral
{
    Black,
    MidGray,
}

internal sealed class TextureField
{
    private readonly double[] _samples;
    private readonly double _globalMin;
    private readonly double _globalMax;
    private TextureFieldMinMaxPyramid? _minMaxPyramid;
    private TextureFieldFeatureIndex? _featureIndex;

    internal double[] RawSamples => _samples;

    private TextureField(
        int width,
        int height,
        double[] samples,
        double globalMin,
        double globalMax,
        int sourceWidth = 0,
        int sourceHeight = 0)
    {
        Width = width;
        Height = height;
        SourceWidth = sourceWidth > 0 ? sourceWidth : width;
        SourceHeight = sourceHeight > 0 ? sourceHeight : height;
        _samples = samples;
        _globalMin = globalMin;
        _globalMax = globalMax;
    }

    internal int Width { get; }

    internal int Height { get; }

    internal int SourceWidth { get; }

    internal int SourceHeight { get; }

    internal double GlobalMin => _globalMin;

    internal double GlobalMax => _globalMax;

    internal double GlobalAmplitude => Math.Max(0.0, _globalMax - _globalMin);

    internal int? ShortestExactRepeatPeriodU => FindShortestExactRepeatPeriod(horizontal: true);

    internal int? ShortestExactRepeatPeriodV => FindShortestExactRepeatPeriod(horizontal: false);

    internal static TextureField FromBytes(int width, int height, ReadOnlySpan<byte> samples)
    {
        if (width <= 0) throw new ArgumentOutOfRangeException(nameof(width), width, "Value must be greater than zero.");
        if (height <= 0) throw new ArgumentOutOfRangeException(nameof(height), height, "Value must be greater than zero.");

        int expectedLength = checked(width * height);
        if (samples.Length != expectedLength)
        {
            throw new ArgumentException("Sample count must match the image dimensions.", nameof(samples));
        }

        var normalized = new double[expectedLength];
        byte minByte = byte.MaxValue;
        byte maxByte = byte.MinValue;
        for (int index = 0; index < normalized.Length; index++)
        {
            byte raw = samples[index];
            if (raw < minByte) minByte = raw;
            if (raw > maxByte) maxByte = raw;
            normalized[index] = raw / 255.0;
        }

        return new TextureField(width, height, normalized, minByte / 255.0, maxByte / 255.0);
    }

    internal static TextureField FromNormalized(
        int width,
        int height,
        ReadOnlySpan<double> samples,
        int sourceWidth = 0,
        int sourceHeight = 0)
    {
        if (width <= 0) throw new ArgumentOutOfRangeException(nameof(width), width, "Value must be greater than zero.");
        if (height <= 0) throw new ArgumentOutOfRangeException(nameof(height), height, "Value must be greater than zero.");

        int expectedLength = checked(width * height);
        if (samples.Length != expectedLength)
        {
            throw new ArgumentException("Sample count must match the image dimensions.", nameof(samples));
        }

        var normalized = new double[expectedLength];
        double minVal = double.PositiveInfinity;
        double maxVal = double.NegativeInfinity;
        for (int index = 0; index < normalized.Length; index++)
        {
            double value = samples[index];
            double clamped = double.IsFinite(value) ? Math.Clamp(value, 0.0, 1.0) : 0.0;
            normalized[index] = clamped;
            if (clamped < minVal) minVal = clamped;
            if (clamped > maxVal) maxVal = clamped;
        }

        return new TextureField(width, height, normalized, minVal, maxVal, sourceWidth, sourceHeight);
    }

    internal static TextureField FromNormalized(
        int width,
        int height,
        double[] samples,
        int sourceWidth = 0,
        int sourceHeight = 0)
    {
        ArgumentNullException.ThrowIfNull(samples);
        return FromNormalized(width, height, samples.AsSpan(), sourceWidth, sourceHeight);
    }

    internal ReadOnlySpan<double> SamplesSpan => _samples;

    internal TextureField Process(double smoothing, bool invert)
    {
        if (!double.IsFinite(smoothing) || smoothing < 0.0)
        {
            throw new ArgumentOutOfRangeException(nameof(smoothing));
        }

        double[] processed;
        double procMin;
        double procMax;
        if (smoothing == 0.0)
        {
            processed = _samples;
            procMin = _globalMin;
            procMax = _globalMax;
        }
        else
        {
            processed = Smooth(smoothing, out procMin, out procMax);
        }

        if (!invert)
        {
            return ReferenceEquals(processed, _samples)
                ? this
                : new TextureField(Width, Height, processed, procMin, procMax, SourceWidth, SourceHeight);
        }

        var inverted = new double[processed.Length];
        double invMin = double.PositiveInfinity;
        double invMax = double.NegativeInfinity;
        for (int index = 0; index < inverted.Length; index++)
        {
            double value = 1.0 - processed[index];
            inverted[index] = value;
            if (value < invMin) invMin = value;
            if (value > invMax) invMax = value;
        }

        return new TextureField(Width, Height, inverted, invMin, invMax, SourceWidth, SourceHeight);
    }

    internal double SampleRepeat(double u, double v)
    {
        if (!double.IsFinite(u))
        {
            throw new ArgumentOutOfRangeException(nameof(u));
        }

        if (!double.IsFinite(v))
        {
            throw new ArgumentOutOfRangeException(nameof(v));
        }

        double x = (u - Math.Floor(u)) * Width - 0.5;
        double y = (v - Math.Floor(v)) * Height - 0.5;
        int x0 = (int)Math.Floor(x);
        int y0 = (int)Math.Floor(y);
        int x1 = WrapIndex(x0 + 1L, Width);
        int y1 = WrapIndex(y0 + 1L, Height);
        x0 = WrapIndex(x0, Width);
        y0 = WrapIndex(y0, Height);

        double tx = x - Math.Floor(x);
        double ty = y - Math.Floor(y);
        double top = Lerp(_samples[(y0 * Width) + x0], _samples[(y0 * Width) + x1], tx);
        double bottom = Lerp(_samples[(y1 * Width) + x0], _samples[(y1 * Width) + x1], tx);
        return Lerp(top, bottom, ty);
    }

    /// <summary>
    /// Evaluates a C1-continuous, locally clamped 4x4 Catmull-Rom interpolation across tile wrap
    /// boundaries. Reproduces linear ramps exactly without bilinear faceting or pillow ripple,
    /// and clamps strictly within the inner 2x2 texel stencil so <see cref="SampleRepeatRange"/>
    /// remains an exact conservative bound.
    /// </summary>
    internal double SampleRepeatSmooth(double u, double v)
    {
        if (!double.IsFinite(u))
        {
            throw new ArgumentOutOfRangeException(nameof(u));
        }

        if (!double.IsFinite(v))
        {
            throw new ArgumentOutOfRangeException(nameof(v));
        }

        double x = (u - Math.Floor(u)) * Width - 0.5;
        double y = (v - Math.Floor(v)) * Height - 0.5;
        long ix0 = (long)Math.Floor(x);
        long iy0 = (long)Math.Floor(y);
        double tx = x - Math.Floor(x);
        double ty = y - Math.Floor(y);

        int xm1 = WrapIndex(ix0 - 1L, Width);
        int x0 = WrapIndex(ix0, Width);
        int x1 = WrapIndex(ix0 + 1L, Width);
        int x2 = WrapIndex(ix0 + 2L, Width);

        int ym1 = WrapIndex(iy0 - 1L, Height);
        int y0 = WrapIndex(iy0, Height);
        int y1 = WrapIndex(iy0 + 1L, Height);
        int y2 = WrapIndex(iy0 + 2L, Height);

        int rowM1 = ym1 * Width;
        int row0 = y0 * Width;
        int row1 = y1 * Width;
        int row2 = y2 * Width;

        double s00 = _samples[row0 + x0];
        double s10 = _samples[row0 + x1];
        double s01 = _samples[row1 + x0];
        double s11 = _samples[row1 + x1];
        double localMin = Math.Min(Math.Min(s00, s10), Math.Min(s01, s11));
        double localMax = Math.Max(Math.Max(s00, s10), Math.Max(s01, s11));

        double rM1 = CatmullRom(_samples[rowM1 + xm1], _samples[rowM1 + x0], _samples[rowM1 + x1], _samples[rowM1 + x2], tx);
        double r0 = CatmullRom(_samples[row0 + xm1], s00, s10, _samples[row0 + x2], tx);
        double r1 = CatmullRom(_samples[row1 + xm1], s01, s11, _samples[row1 + x2], tx);
        double r2 = CatmullRom(_samples[row2 + xm1], _samples[row2 + x0], _samples[row2 + x1], _samples[row2 + x2], tx);

        double bicubic = CatmullRom(rM1, r0, r1, r2, ty);
        return Math.Clamp(bicubic, localMin, localMax);
    }

    internal double DisplacementAt(double u, double v, TextureNeutral neutral, double height)
    {
        if (!double.IsFinite(height))
        {
            throw new ArgumentOutOfRangeException(nameof(height));
        }

        double sample = SampleRepeat(u, v);
        double basis = neutral switch
        {
            TextureNeutral.Black => sample,
            TextureNeutral.MidGray => sample - 0.5,
            _ => throw new ArgumentOutOfRangeException(nameof(neutral)),
        };

        return height * basis;
    }

    /// <summary>Conservative min/max normalized value over repeating UV box via lazy 2D min/max pyramid.</summary>
    internal void SampleRepeatRange(double minU, double maxU, double minV, double maxV, out double minSample, out double maxSample) =>
        TextureFieldMinMaxPyramid.SampleRepeatRange(this, ref _minMaxPyramid, minU, maxU, minV, maxV, out minSample, out maxSample);

    /// <summary>Exact range of <see cref="SampleRepeatSmooth"/> over a small repeating UV box, falling back to <see cref="SampleRepeatRange"/>.</summary>
    internal void SampleRepeatRangeExact(double minU, double maxU, double minV, double maxV, out double minSample, out double maxSample, out bool exact) =>
        TextureFieldMinMaxPyramid.SampleRepeatRangeExact(this, ref _minMaxPyramid, minU, maxU, minV, maxV, out minSample, out maxSample, out exact);

    /// <summary>Number of lazy feature-index builds; one after the first query, zero before.</summary>
    internal int FeatureIndexBuildCount => _featureIndex is null ? 0 : 1;

    /// <summary>Total indexed candidate count, zero before the index is built.</summary>
    internal int FeatureCandidateCount => _featureIndex?.CandidateCount ?? 0;

    /// <summary>Feature bucket count, zero before the index is built.</summary>
    internal int FeatureBucketCount => _featureIndex?.BucketCount ?? 0;

    internal void GetIndexedFeatures(out ReadOnlySpan<int> texelX, out ReadOnlySpan<int> texelY, out ReadOnlySpan<double> variations, out ReadOnlySpan<byte> kinds) =>
        (_featureIndex ??= new TextureFieldFeatureIndex(this)).GetIndexedFeatures(out texelX, out texelY, out variations, out kinds);

    internal TextureFeatureQuery QueryFeatures(double minU, double maxU, double minV, double maxV) =>
        (_featureIndex ??= new TextureFieldFeatureIndex(this)).QueryFeatures(minU, maxU, minV, maxV);

    private int? FindShortestExactRepeatPeriod(bool horizontal)
    {
        int dimension = horizontal ? Width : Height;
        for (int period = 1; period < dimension; period++)
        {
            if (dimension % period != 0) continue;

            bool repeats = true;
            if (horizontal)
            {
                for (int y = 0; y < Height && repeats; y++)
                {
                    int row = y * Width;
                    for (int x = period; x < Width; x++)
                    {
                        if (_samples[row + x] == _samples[row + (x % period)]) continue;
                        repeats = false;
                        break;
                    }
                }
            }
            else
            {
                for (int y = period; y < Height && repeats; y++)
                {
                    int currentRow = y * Width;
                    int repeatRow = (y % period) * Width;
                    for (int x = 0; x < Width; x++)
                    {
                        if (_samples[currentRow + x] == _samples[repeatRow + x]) continue;
                        repeats = false;
                        break;
                    }
                }
            }

            if (repeats) return period;
        }

        return null;
    }

    private double[] Smooth(double tileSigma, out double minVal, out double maxVal)
    {
        double sigmaU = tileSigma * Width;
        double sigmaV = tileSigma * Height;
        double[] horizontalKernel = CreateKernel(sigmaU, nameof(tileSigma));
        double[] verticalKernel = CreateKernel(sigmaV, nameof(tileSigma));
        double[] horizontal = Convolve(_samples, horizontalKernel, horizontal: true, out _, out _);
        return Convolve(horizontal, verticalKernel, horizontal: false, out minVal, out maxVal);
    }

    private double[] Convolve(double[] source, double[] kernel, bool horizontal, out double minVal, out double maxVal)
    {
        int dimension = horizontal ? Width : Height;
        int radius = kernel.Length / 2;
        var result = new double[source.Length];
        minVal = double.PositiveInfinity;
        maxVal = double.NegativeInfinity;

        for (int y = 0; y < Height; y++)
        {
            for (int x = 0; x < Width; x++)
            {
                double value = 0.0;
                for (int offset = -radius; offset <= radius; offset++)
                {
                    int sampleX = horizontal ? WrapIndex(x + (long)offset, dimension) : x;
                    int sampleY = horizontal ? y : WrapIndex(y + (long)offset, dimension);
                    value += source[(sampleY * Width) + sampleX] * kernel[offset + radius];
                }

                result[(y * Width) + x] = value;
                if (value < minVal) minVal = value;
                if (value > maxVal) maxVal = value;
            }
        }

        return result;
    }

    private static double[] CreateKernel(double sigma, string parameterName)
    {
        if (!double.IsFinite(sigma))
        {
            throw new ArgumentOutOfRangeException(parameterName, "Smoothing is too large for the image dimensions.");
        }

        // ponytail: truncates the Gaussian at 3 sigma; tighten the cutoff if measured error requires it.
        double radiusValue = Math.Ceiling(3.0 * sigma);
        if (!double.IsFinite(radiusValue) || radiusValue > (Array.MaxLength - 1) / 2)
        {
            throw new ArgumentOutOfRangeException(parameterName, "Smoothing requires an unrepresentable Gaussian kernel.");
        }

        int radius = Math.Max(1, (int)radiusValue);
        var weights = new double[(radius * 2) + 1];
        double total = 0.0;
        for (int offset = -radius; offset <= radius; offset++)
        {
            double scaledOffset = offset / sigma;
            double weight = Math.Exp(-0.5 * scaledOffset * scaledOffset);
            weights[offset + radius] = weight;
            total += weight;
        }

        for (int index = 0; index < weights.Length; index++)
        {
            weights[index] /= total;
        }

        return weights;
    }

    private static double CatmullRom(double p0, double p1, double p2, double p3, double t)
    {
        double t2 = t * t;
        double t3 = t2 * t;
        return 0.5 * (
            (2.0 * p1) +
            ((-p0 + p2) * t) +
            (((2.0 * p0) - (5.0 * p1) + (4.0 * p2) - p3) * t2) +
            ((-p0 + (3.0 * p1) - (3.0 * p2) + p3) * t3));
    }

    internal static int WrapIndex(long index, int length)
    {
        long wrapped = index % length;
        return (int)(wrapped < 0 ? wrapped + length : wrapped);
    }

    internal static double Lerp(double first, double second, double amount)
    {
        return first + ((second - first) * amount);
    }
}
