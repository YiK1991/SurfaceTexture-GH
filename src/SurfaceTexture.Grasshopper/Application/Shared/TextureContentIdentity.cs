using System;
using System.Buffers.Binary;
using System.Security.Cryptography;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

internal static class TextureContentIdentity
{
    private static ReadOnlySpan<byte> Canonical16Tag => "WIC16"u8;

    internal static (TextureField Field, string ContentIdentity) DecodeAndIdentify(ReadOnlySpan<byte> png)
    {
        TextureField field = PngTextureDecoder.Decode(
            png,
            out byte[] canonical8BitSamples,
            out byte[] canonical16BitSamples);
        return (field, ComputeIdentity(field, canonical8BitSamples, canonical16BitSamples));
    }

    internal static (TextureField Field, string ContentIdentity) DecodeAndIdentifyOwned(byte[] ownedPng)
    {
        ArgumentNullException.ThrowIfNull(ownedPng);
        TextureField field = PngTextureDecoder.DecodeOwnedBytes(
            ownedPng,
            out byte[] canonical8BitSamples,
            out byte[] canonical16BitSamples);
        return (field, ComputeIdentity(field, canonical8BitSamples, canonical16BitSamples));
    }

    private static string ComputeIdentity(
        TextureField field,
        byte[] canonical8BitSamples,
        byte[] canonical16BitSamples)
    {
        Span<byte> dimensions = stackalloc byte[sizeof(uint) * 2];
        BinaryPrimitives.WriteUInt32BigEndian(dimensions, (uint)field.Width);
        BinaryPrimitives.WriteUInt32BigEndian(dimensions[sizeof(uint)..], (uint)field.Height);

        using IncrementalHash hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
        hash.AppendData(dimensions);
        if (canonical16BitSamples.Length > 0)
        {
            hash.AppendData(Canonical16Tag);
            hash.AppendData(canonical16BitSamples);
        }
        else
        {
            hash.AppendData(canonical8BitSamples);
        }

        return Convert.ToHexString(hash.GetHashAndReset());
    }
}
