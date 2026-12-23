using System;
using System.IO;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Carries the self-contained PNG selected for one current texture source.</summary>
public sealed class TextureSource
{
    private readonly byte[] _pngBytes;

    internal TextureSource(string presetId, string contentIdentity, byte[] pngBytes)
    {
        if (string.IsNullOrWhiteSpace(presetId))
        {
            throw new ArgumentException("Preset ID must not be empty.", nameof(presetId));
        }

        if (string.IsNullOrWhiteSpace(contentIdentity))
        {
            throw new ArgumentException("Content identity must not be empty.", nameof(contentIdentity));
        }

        ArgumentNullException.ThrowIfNull(pngBytes);
        PresetId = presetId;
        ContentIdentity = contentIdentity;
        _pngBytes = (byte[])pngBytes.Clone();
    }

    internal string PresetId { get; }

    /// <summary>Gets the immutable content identity carried by this source.</summary>
    public string ContentIdentity { get; }

    /// <summary>Validates the persisted PNG against its content identity and returns the decoded immutable field without cloning PNG bytes.</summary>
    internal TextureField ResolveCurrentField()
    {
        if (_pngBytes.Length == 0)
        {
            throw new InvalidDataException("The saved texture image bytes are missing. Re-pick the texture to continue.");
        }

        var (field, actualIdentity) = TextureContentIdentity.DecodeAndIdentifyOwned(_pngBytes);
        if (!string.Equals(actualIdentity, ContentIdentity, StringComparison.Ordinal))
        {
            throw new InvalidDataException("The stored PNG bytes do not match their content identity.");
        }

        return field;
    }

    /// <summary>Validates the persisted PNG and returns its owned bytes and dimensions from the same decode.</summary>
    public (byte[] PngBytes, int Width, int Height) ResolveCurrentWithDimensions()
    {
        TextureField field = ResolveCurrentField();
        return ((byte[])_pngBytes.Clone(), field.Width, field.Height);
    }

    /// <summary>Validates the persisted PNG against its identity and returns owned bytes.</summary>
    public byte[] ResolveCurrent() => ResolveCurrentWithDimensions().PngBytes;

    internal byte[] CopyPngBytes() => (byte[])_pngBytes.Clone();
}
