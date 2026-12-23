using System;
using GH_IO.Serialization;
using Grasshopper.Kernel.Types;
using SurfaceTexture.Grasshopper.Application;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>Carries a persisted self-contained PNG texture source on a Grasshopper generic wire.</summary>
public sealed class TextureSourceGoo : GH_Goo<TextureSource>
{
    /// <summary>Creates an empty Goo for Grasshopper deserialization.</summary>
    public TextureSourceGoo()
    {
    }

    internal TextureSourceGoo(TextureSource source)
        : base(source ?? throw new ArgumentNullException(nameof(source)))
    {
    }

    /// <inheritdoc />
    public override bool IsValid => Value is not null;

    /// <inheritdoc />
    public override string IsValidWhyNot => Value is null ? "No texture source selection is present." : string.Empty;

    /// <inheritdoc />
    public override string TypeName => "Texture Source";

    /// <inheritdoc />
    public override string TypeDescription => "Persisted PNG bytes and their content identity.";

    /// <inheritdoc />
    public override string ToString() => IsValid ? TypeName : IsValidWhyNot;

    /// <inheritdoc />
    public override IGH_Goo Duplicate() => Value is null ? new TextureSourceGoo() : new TextureSourceGoo(Value);

    /// <inheritdoc />
    public override bool Read(GH_IReader reader)
    {
        ArgumentNullException.ThrowIfNull(reader);
        string presetId = string.Empty;
        string contentIdentity = string.Empty;
        byte[] pngBytes = Array.Empty<byte>();
        if (!reader.TryGetString("PresetId", ref presetId)
            || string.IsNullOrWhiteSpace(presetId)
            || !reader.TryGetString("ContentIdentity", ref contentIdentity)
            || string.IsNullOrWhiteSpace(contentIdentity))
        {
            Value = default!;
            return true;
        }

        if (reader.ItemExists("PngBytes")) pngBytes = reader.GetByteArray("PngBytes");
        Value = new TextureSource(presetId, contentIdentity, pngBytes);
        return true;
    }

    /// <inheritdoc />
    public override bool Write(GH_IWriter writer)
    {
        ArgumentNullException.ThrowIfNull(writer);
        writer.SetString("PresetId", Value?.PresetId ?? string.Empty);
        writer.SetString("ContentIdentity", Value?.ContentIdentity ?? string.Empty);
        writer.SetByteArray("PngBytes", Value?.CopyPngBytes() ?? Array.Empty<byte>());
        return true;
    }
}
