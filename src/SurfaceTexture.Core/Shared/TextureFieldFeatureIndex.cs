using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Lazy bucket-indexed local feature catalog for <see cref="TextureField"/>.</summary>
internal sealed class TextureFieldFeatureIndex
{
    /// <summary>
    /// Fixed bucket edge in texels: the manual's 16x16 grid. One bucket covers 256 texels, so the offset table costs
    /// one int per 256 texels (0.2% of the 8-byte sample array) and a single-texel query walks one bucket instead of
    /// sixteen. See the bucket measurement in <c>TextureFieldTests</c> for the sub-bucket trade-off.
    /// </summary>
    private const int FeatureBucketSize = 16;

    private readonly int _width;
    private readonly int _height;
    private readonly int _featureBucketWidth;
    private readonly int[] _featureBucketStarts;
    private readonly int[] _featureX;
    private readonly int[] _featureY;
    private readonly double[] _featureValue;
    private readonly double[] _featureVariation;
    private readonly byte[] _featureKind;

    internal int CandidateCount => _featureX.Length;
    internal int BucketCount => _featureBucketStarts.Length - 1;

    /// <summary>
    /// Exposes the lazy bucket-ordered feature arrays directly as spans so full-image consumers
    /// do not materialize a temporary <see cref="List{T}"/> of <see cref="TextureFeatureCandidate"/> records.
    /// </summary>
    internal void GetIndexedFeatures(
        out ReadOnlySpan<int> texelX,
        out ReadOnlySpan<int> texelY,
        out ReadOnlySpan<double> variations,
        out ReadOnlySpan<byte> kinds)
    {
        texelX = _featureX!;
        texelY = _featureY!;
        variations = _featureVariation!;
        kinds = _featureKind!;
    }

    /// <summary>
    /// Answers "which indexed candidates lie inside this repeat-space rectangle" from the lazy bucket grid, and
    /// reports the bucket-window work it performed. The rectangle may span more than one tile; each axis is
    /// resolved into the wrapped texel cells it touches, one contiguous segment or two across the seam.
    /// Candidates come back in bucket row-major order and in build (row-major) order inside a bucket, so the
    /// returned list is the query's matches. The walk touches bucket offsets and candidate arrays only; it reads
    /// no processed sample, so the index never re-samples the field and never changes what the samplers return.
    /// </summary>
    internal TextureFeatureQuery QueryFeatures(double minU, double maxU, double minV, double maxV)
    {
        if (!double.IsFinite(minU))
        {
            throw new ArgumentOutOfRangeException(nameof(minU));
        }

        if (!double.IsFinite(maxU))
        {
            throw new ArgumentOutOfRangeException(nameof(maxU));
        }

        if (!double.IsFinite(minV))
        {
            throw new ArgumentOutOfRangeException(nameof(minV));
        }

        if (!double.IsFinite(maxV))
        {
            throw new ArgumentOutOfRangeException(nameof(maxV));
        }

        if (maxU < minU)
        {
            (minU, maxU) = (maxU, minU);
        }

        if (maxV < minV)
        {
            (minV, maxV) = (maxV, minV);
        }

        int[] starts = _featureBucketStarts!;
        int[] featureX = _featureX!;
        int[] featureY = _featureY!;
        double[] featureValue = _featureValue!;
        double[] featureVariation = _featureVariation!;
        byte[] featureKind = _featureKind!;
        var features = new List<TextureFeatureCandidate>();
        int bucketVisits = 0;
        int texelVisits = 0;
        int candidateVisits = 0;
        int xSegments = ResolveFeatureCellSegments(minU, maxU, _width, out int sx0, out int sx1, out int sx2, out int sx3);
        int ySegments = ResolveFeatureCellSegments(minV, maxV, _height, out int sy0, out int sy1, out int sy2, out int sy3);
        for (int xi = 0; xi < xSegments; xi++)
        {
            int ax0 = xi == 0 ? sx0 : sx2;
            int ax1 = xi == 0 ? sx1 : sx3;
            for (int yi = 0; yi < ySegments; yi++)
            {
                int ay0 = yi == 0 ? sy0 : sy2;
                int ay1 = yi == 0 ? sy1 : sy3;
                int bx0 = ax0 / FeatureBucketSize;
                int bx1 = ax1 / FeatureBucketSize;
                int by0 = ay0 / FeatureBucketSize;
                int by1 = ay1 / FeatureBucketSize;
                for (int by = by0; by <= by1; by++)
                {
                    for (int bx = bx0; bx <= bx1; bx++)
                    {
                        bucketVisits++;
                        texelVisits += BucketTexelCount(_width, _height, bx, by);
                        int bucket = (by * _featureBucketWidth) + bx;
                        int end = starts[bucket + 1];
                        for (int index = starts[bucket]; index < end; index++)
                        {
                            candidateVisits++;
                            int x = featureX[index];
                            int y = featureY[index];
                            if (x < ax0 || x > ax1 || y < ay0 || y > ay1)
                            {
                                continue;
                            }

                            features.Add(new TextureFeatureCandidate(
                                x,
                                y,
                                featureValue[index],
                                featureVariation[index],
                                (TextureFeatureKind)featureKind[index]));
                        }
                    }
                }
            }
        }

        return new TextureFeatureQuery(features, bucketVisits, texelVisits, candidateVisits, sampleReads: 0);
    }

    internal TextureFieldFeatureIndex(TextureField field)
    {
        _width = field.Width;
        _height = field.Height;
        int bucketWidth = (field.Width + FeatureBucketSize - 1) / FeatureBucketSize;
        int bucketHeight = (field.Height + FeatureBucketSize - 1) / FeatureBucketSize;
        int bucketCount = checked(bucketWidth * bucketHeight);
        var counts = new int[bucketCount];
        int total = 0;
        for (int y = 0; y < field.Height; y++)
        {
            for (int x = 0; x < field.Width; x++)
            {
                if (!TryClassifyFeature(field, x, y, out _, out _))
                {
                    continue;
                }

                counts[((y / FeatureBucketSize) * bucketWidth) + (x / FeatureBucketSize)]++;
                total++;
            }
        }

        var starts = new int[bucketCount + 1];
        int running = 0;
        for (int bucket = 0; bucket < bucketCount; bucket++)
        {
            starts[bucket] = running;
            running += counts[bucket];
        }

        starts[bucketCount] = running;
        var cursors = new int[bucketCount];
        Array.Copy(starts, cursors, bucketCount);
        var featureX = new int[total];
        var featureY = new int[total];
        var featureValue = new double[total];
        var featureVariation = new double[total];
        var featureKind = new byte[total];
        for (int y = 0; y < field.Height; y++)
        {
            for (int x = 0; x < field.Width; x++)
            {
                if (!TryClassifyFeature(field, x, y, out double variation, out TextureFeatureKind kind))
                {
                    continue;
                }

                int bucket = ((y / FeatureBucketSize) * bucketWidth) + (x / FeatureBucketSize);
                int destination = cursors[bucket]++;
                featureX[destination] = x;
                featureY[destination] = y;
                featureValue[destination] = field.RawSamples[(y * field.Width) + x];
                featureVariation[destination] = variation;
                featureKind[destination] = (byte)kind;
            }
        }

        _featureBucketWidth = bucketWidth;
        _featureX = featureX;
        _featureY = featureY;
        _featureValue = featureValue;
        _featureVariation = featureVariation;
        _featureKind = featureKind;
        _featureBucketStarts = starts;
    }

    /// <summary>
    /// Classifies one texel by direction alone from its wrapped 8-neighbour window, with no magnitude gate:
    /// strictly greater than every distinct neighbour is a peak, strictly smaller a valley, and a non-stationary
    /// texel that sits on a ridge crest, a valley line or a plateau lip is an edge. A uniform monotone slope is
    /// none of the three: across every axis the centre is strictly between its two neighbours, so no comparison
    /// singles it out. Wrapping can put the texel itself into its own window (width 1 or height 1); those slots
    /// are compared away rather than compared against themselves.
    /// </summary>
    private static bool TryClassifyFeature(
        TextureField field, int x, int y, out double variation, out TextureFeatureKind kind)
    {
        int left = TextureField.WrapIndex(x - 1L, field.Width);
        int right = TextureField.WrapIndex(x + 1L, field.Width);
        int up = TextureField.WrapIndex(y - 1L, field.Height);
        int down = TextureField.WrapIndex(y + 1L, field.Height);
        int row = y * field.Width;
        int rowUp = up * field.Width;
        int rowDown = down * field.Width;
        double center = field.RawSamples[row + x];
        double l = field.RawSamples[row + left];
        double r = field.RawSamples[row + right];
        double u = field.RawSamples[rowUp + x];
        double d = field.RawSamples[rowDown + x];
        double ul = field.RawSamples[rowUp + left];
        double ur = field.RawSamples[rowUp + right];
        double dl = field.RawSamples[rowDown + left];
        double dr = field.RawSamples[rowDown + right];

        bool hasDistinctNeighbour = false;
        bool greaterThanAll = true;
        bool lessThanAll = true;
        variation = 0.0;
        for (int dy = -1; dy <= 1; dy++)
        {
            int ny = TextureField.WrapIndex(y + dy, field.Height);
            int neighborRow = ny * field.Width;
            for (int dx = -1; dx <= 1; dx++)
            {
                int nx = TextureField.WrapIndex(x + dx, field.Width);
                if (nx == x && ny == y)
                {
                    continue;
                }

                double neighbor = field.RawSamples[neighborRow + nx];
                hasDistinctNeighbour = true;
                if (!(center > neighbor))
                {
                    greaterThanAll = false;
                }

                if (!(center < neighbor))
                {
                    lessThanAll = false;
                }

                double difference = Math.Abs(neighbor - center);
                if (difference > variation)
                {
                    variation = difference;
                }
            }
        }

        if (!hasDistinctNeighbour)
        {
            kind = TextureFeatureKind.Edge;
            return false;
        }

        if (greaterThanAll)
        {
            kind = TextureFeatureKind.Peak;
            return true;
        }

        if (lessThanAll)
        {
            kind = TextureFeatureKind.Valley;
            return true;
        }

        bool ridge = ((field.Width > 1) && IsRidge(l, r, center))
            || ((field.Height > 1) && IsRidge(u, d, center))
            || IsRidge(ul, dr, center)
            || IsRidge(ur, dl, center);
        kind = TextureFeatureKind.Edge;
        return ridge;
    }

    /// <summary>
    /// True when the centre is not strictly between its two neighbours along one axis: their strict extremum (a
    /// ridge crest or valley line) or an exact match for exactly one of them (a plateau lip). Two neighbours equal
    /// to the centre are a flat line, and one below plus one above is a plain slope, so neither is an edge.
    /// </summary>
    private static bool IsRidge(double first, double second, double center)
    {
        return (center > first && center > second)
            || (center < first && center < second)
            || ((center == first) != (center == second));
    }

    private static int BucketTexelCount(
        int width, int height, int bucketX, int bucketY)
    {
        int x0 = bucketX * FeatureBucketSize;
        int y0 = bucketY * FeatureBucketSize;
        int x1 = Math.Min(x0 + FeatureBucketSize, width);
        int y1 = Math.Min(y0 + FeatureBucketSize, height);
        return (x1 - x0) * (y1 - y0);
    }

    /// <summary>
    /// Resolves a continuous repeat-space interval to the texel cells [k, k+1) it touches, wrapped into one
    /// contiguous segment or two across the seam. A whole period or more is every texel.
    /// </summary>
    private static int ResolveFeatureCellSegments(
        double minCoord,
        double maxCoord,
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
        double span = maxCoord - minCoord;
        if (span >= 1.0)
        {
            return 1;
        }

        double fracMin = minCoord - Math.Floor(minCoord);
        long start = (long)Math.Floor(fracMin * dimension);
        long end = (long)Math.Ceiling((fracMin + span) * dimension) - 1L;
        if (end < start)
        {
            end = start;
        }

        if (end >= dimension)
        {
            s0 = (int)start;
            e0 = dimension - 1;
            s1 = 0;
            e1 = (int)(end - dimension);
            return 2;
        }

        s0 = (int)start;
        e0 = (int)end;
        return 1;
    }
}

/// <summary>Classification of a local texture feature candidate.</summary>
internal enum TextureFeatureKind
{
    Peak,
    Valley,
    Edge,
}

/// <summary>One candidate texel of the lazy feature index.</summary>
internal readonly struct TextureFeatureCandidate
{
    internal TextureFeatureCandidate(int texelX, int texelY, double value, double variation, TextureFeatureKind kind)
    {
        TexelX = texelX;
        TexelY = texelY;
        Value = value;
        Variation = variation;
        Kind = kind;
    }

    internal int TexelX { get; }

    internal int TexelY { get; }

    internal double Value { get; }

    /// <summary>Largest absolute processed-value difference between this texel and any distinct wrapped neighbour.</summary>
    internal double Variation { get; }

    internal TextureFeatureKind Kind { get; }
}

/// <summary>Result of a repeat-space feature query, with the work it performed.</summary>
internal readonly struct TextureFeatureQuery
{
    internal TextureFeatureQuery(
        List<TextureFeatureCandidate> features,
        int bucketsVisited,
        int texelVisits,
        int candidateVisits,
        int sampleReads)
    {
        Features = features;
        BucketsVisited = bucketsVisited;
        TexelVisits = texelVisits;
        CandidateVisits = candidateVisits;
        SampleReads = sampleReads;
    }

    /// <summary>The matched candidates, in bucket row-major order and build order inside a bucket.</summary>
    internal List<TextureFeatureCandidate> Features { get; }

    /// <summary>Bucket windows the query walked, empty ones included; the only per-query work unit.</summary>
    internal int BucketsVisited { get; }

    /// <summary>Texels covered by those bucket windows; the query never reads one of them.</summary>
    internal int TexelVisits { get; }

    /// <summary>Candidate records the query examined, including those the exact texel filter rejected.</summary>
    internal int CandidateVisits { get; }

    /// <summary>Processed-sample reads the query performed; zero because the walk touches bucket ranges only.</summary>
    internal int SampleReads { get; }
}
