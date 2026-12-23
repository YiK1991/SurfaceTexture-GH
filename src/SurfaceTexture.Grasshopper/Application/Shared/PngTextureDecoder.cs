using System;
using System.Buffers.Binary;
using System.IO;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using Hjg.Pngcs;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

internal static class PngTextureDecoder
{
    private static readonly byte[] PngSignatureBytes = { 0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A };

    // PNG signature and complete IHDR length/type/data/CRC.
    private const int MinimumHeaderLength = 8 + 8 + 13 + 4;

    internal static bool HasPngSignature(ReadOnlySpan<byte> source)
        => source.Length >= PngSignatureBytes.Length && source[..PngSignatureBytes.Length].SequenceEqual(PngSignatureBytes);

    internal static TextureField Decode(ReadOnlySpan<byte> source)
        => Decode(source, out _, out _);

    internal static TextureField Decode(ReadOnlySpan<byte> source, out byte[] canonicalSamples)
        => Decode(source, out canonicalSamples, out _);

    internal static TextureField Decode(
        ReadOnlySpan<byte> source,
        out byte[] canonical8BitSamples,
        out byte[] canonical16BitSamples)
    {
        canonical8BitSamples = Array.Empty<byte>();
        canonical16BitSamples = Array.Empty<byte>();
        if (source.Length == 0)
        {
            throw new InvalidDataException("Image input is empty.");
        }

        return DecodeCore(source.ToArray(), out canonical8BitSamples, out canonical16BitSamples);
    }

    internal static TextureField DecodeOwnedBytes(
        byte[] ownedSourceBytes,
        out byte[] canonical8BitSamples,
        out byte[] canonical16BitSamples)
    {
        ArgumentNullException.ThrowIfNull(ownedSourceBytes);
        canonical8BitSamples = Array.Empty<byte>();
        canonical16BitSamples = Array.Empty<byte>();
        if (ownedSourceBytes.Length == 0)
        {
            throw new InvalidDataException("Image input is empty.");
        }

        return DecodeCore(ownedSourceBytes, out canonical8BitSamples, out canonical16BitSamples);
    }

    private static TextureField DecodeCore(
        byte[] sourceBytes,
        out byte[] canonical8BitSamples,
        out byte[] canonical16BitSamples)
    {
        canonical8BitSamples = Array.Empty<byte>();
        canonical16BitSamples = Array.Empty<byte>();
        if (HasPngSignature(sourceBytes))
        {
            if (sourceBytes.Length < MinimumHeaderLength)
            {
                throw new InvalidDataException("PNG input is too short to contain its signature and IHDR chunk.");
            }

            if (TryDecodeStrict8BitGrayscalePng(sourceBytes, out TextureField? fast8Field, out byte[] fast8Samples))
            {
                canonical8BitSamples = fast8Samples;
                return fast8Field!;
            }
        }

        return DecodeViaWic(sourceBytes, out canonical16BitSamples);
    }

    internal static byte[] EncodeCanonicalGray16Png(TextureField field)
    {
        ArgumentNullException.ThrowIfNull(field);
        int width = field.Width;
        int height = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;
        var imageInfo = new ImageInfo(width, height, 16, false, true, false);
        using var output = new MemoryStream();
        var writer = new PngWriter(output, imageInfo);
        var row = new int[width];
        for (int y = 0; y < height; y++)
        {
            int rowOffset = y * width;
            for (int x = 0; x < width; x++)
            {
                row[x] = (int)Math.Round(
                    Math.Clamp(samples[rowOffset + x], 0.0, 1.0) * ushort.MaxValue,
                    MidpointRounding.AwayFromZero);
            }

            writer.WriteRow(row);
        }

        writer.End();
        return output.ToArray();
    }

    private static bool TryDecodeStrict8BitGrayscalePng(
        byte[] sourceBytes,
        out TextureField? field,
        out byte[] canonicalSamples)
    {
        field = null;
        canonicalSamples = Array.Empty<byte>();

        try
        {
            using var input = new MemoryStream(sourceBytes, writable: false);
            var reader = new PngReader(input)
            {
                SkipChunkMaxSize = 0,
            };

            ImageInfo info = reader.ImgInfo;
            int width = info.Cols;
            int height = info.Rows;
            if (width <= 0 || height <= 0)
            {
                throw new InvalidDataException("PNG dimensions must be positive.");
            }

            long sampleCount = (long)width * height;
            if (sampleCount > Array.MaxLength)
            {
                throw new InvalidDataException("PNG dimensions exceed the supported sample buffer size.");
            }

            // Always stream every row and validate CRC/IEND integrity via PngReader regardless of color/bit depth.
            bool strict8BitCandidate = info.BitDepth == 8 && !info.Indexed
                && ((info.Greyscale && info.Channels is 1 or 2)
                    || (!info.Greyscale && info.Channels is 3 or 4));

            if (!strict8BitCandidate)
            {
                for (int y = 0; y < height; y++)
                {
                    _ = reader.ReadRowInt(y);
                }

                reader.End();
                return false;
            }

            var samples = new byte[(int)sampleCount];
            var transparency = reader.GetMetadata().GetTRNS();
            int transparentGray = transparency is not null && info.Greyscale && !info.Alpha
                ? transparency.GetGray()
                : -1;
            int[]? transparentRgb = transparency is not null && !info.Greyscale && !info.Alpha
                ? transparency.GetRGB()
                : null;
            int channels = info.Channels;

            for (int y = 0; y < height; y++)
            {
                byte[] row = reader.ReadRowByte(y).ScanlineB;
                for (int x = 0; x < width; x++)
                {
                    int offset = x * channels;
                    byte gray = row[offset];
                    if (info.Greyscale)
                    {
                        if ((info.Alpha && row[offset + 1] != byte.MaxValue) ||
                            (!info.Alpha && transparentGray == gray))
                        {
                            strict8BitCandidate = false;
                        }
                    }
                    else
                    {
                        if (gray != row[offset + 1] || gray != row[offset + 2] ||
                            (info.Alpha && row[offset + 3] != byte.MaxValue) ||
                            (!info.Alpha && transparentRgb is { Length: >= 3 }
                                && gray == transparentRgb[0]
                                && gray == transparentRgb[1]
                                && gray == transparentRgb[2]))
                        {
                            strict8BitCandidate = false;
                        }
                    }

                    if (strict8BitCandidate)
                    {
                        samples[(y * width) + x] = gray;
                    }
                }
            }

            reader.End();
            if (!strict8BitCandidate)
            {
                return false;
            }

            field = TextureField.FromBytes(width, height, samples);
            canonicalSamples = samples;
            return true;
        }
        catch (PngjException exception)
        {
            throw new InvalidDataException("PNG data is invalid or incomplete.", exception);
        }
        catch (IOException exception)
        {
            throw new InvalidDataException("PNG data is invalid or incomplete.", exception);
        }
    }

    private static TextureField DecodeViaWic(byte[] sourceBytes, out byte[] canonical16BitSamples)
    {
        try
        {
            using var stream = new MemoryStream(sourceBytes, writable: false);
            var decoder = BitmapDecoder.Create(
                stream,
                BitmapCreateOptions.IgnoreColorProfile | BitmapCreateOptions.PreservePixelFormat,
                BitmapCacheOption.OnLoad);

            if (decoder.Frames.Count == 0)
            {
                throw new InvalidDataException("Image contains no frames.");
            }

            BitmapSource frame = decoder.Frames[0];
            int width = frame.PixelWidth;
            int height = frame.PixelHeight;
            if (width <= 0 || height <= 0)
            {
                throw new InvalidDataException("Image dimensions must be positive.");
            }

            long sampleCount = (long)width * height;
            if (sampleCount > Array.MaxLength / 2)
            {
                throw new InvalidDataException("Image dimensions exceed the supported sample buffer size.");
            }

            var normalized = new double[(int)sampleCount];
            canonical16BitSamples = new byte[(int)sampleCount * sizeof(ushort)];
            bool nativeGray = frame.Format == PixelFormats.Gray16
                || frame.Format == PixelFormats.Gray8
                || frame.Format == PixelFormats.Gray4
                || frame.Format == PixelFormats.Gray2
                || frame.Format == PixelFormats.BlackWhite;

            if (nativeGray)
            {
                BitmapSource gray16 = frame.Format == PixelFormats.Gray16
                    ? frame
                    : new FormatConvertedBitmap(frame, PixelFormats.Gray16, null, 0.0);
                int stride = checked(width * sizeof(ushort));
                var raw = new ushort[(int)sampleCount];
                gray16.CopyPixels(raw, stride, 0);

                for (int i = 0; i < raw.Length; i++)
                {
                    ushort sample = raw[i];
                    normalized[i] = sample / 65535.0;
                    BinaryPrimitives.WriteUInt16BigEndian(
                        canonical16BitSamples.AsSpan(i * sizeof(ushort), sizeof(ushort)),
                        sample);
                }
            }
            else
            {
                BitmapSource rgba64 = frame.Format == PixelFormats.Rgba64
                    ? frame
                    : new FormatConvertedBitmap(frame, PixelFormats.Rgba64, null, 0.0);
                int stride = checked(width * 4 * sizeof(ushort));
                var raw = new ushort[checked((int)sampleCount * 4)];
                rgba64.CopyPixels(raw, stride, 0);

                for (int i = 0; i < (int)sampleCount; i++)
                {
                    int baseIdx = i * 4;
                    double r = raw[baseIdx] / 65535.0;
                    double g = raw[baseIdx + 1] / 65535.0;
                    double b = raw[baseIdx + 2] / 65535.0;
                    double a = raw[baseIdx + 3] / 65535.0;
                    double luma = Math.Clamp(((0.2126 * r) + (0.7152 * g) + (0.0722 * b)) * a, 0.0, 1.0);
                    normalized[i] = luma;
                    ushort quantized16 = (ushort)Math.Round(luma * ushort.MaxValue, MidpointRounding.AwayFromZero);
                    BinaryPrimitives.WriteUInt16BigEndian(
                        canonical16BitSamples.AsSpan(i * sizeof(ushort), sizeof(ushort)),
                        quantized16);
                }
            }

            return TextureField.FromNormalized(width, height, normalized);
        }
        catch (InvalidDataException)
        {
            throw;
        }
        catch (Exception exception) when (exception is NotSupportedException or FileFormatException or InvalidOperationException or ArgumentException or IOException)
        {
            throw new InvalidDataException("Image data is invalid, truncated, or uses an unsupported format.", exception);
        }
    }
}
