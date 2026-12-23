using System;
using System.Collections.Generic;
using GH_IO.Serialization;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Data;
using SurfaceTexture.Grasshopper.Application;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Components;

/// <summary>A persistent, native Grasshopper picker for the current texture preset.</summary>
public sealed class TexturePickerParameter : GH_PersistentParam<TextureSourceGoo>
{
    private static readonly Guid StableGuid = new("e28875ac-f726-4f67-9f51-bc89ae2fcb49");
    private readonly TexturePresetCatalog _catalog;

    /// <summary>Creates a picker using the current user's preset catalog.</summary>
    public TexturePickerParameter()
        : this(TexturePresetCatalog.ForCurrentUser())
    {
    }

    internal TexturePickerParameter(TexturePresetCatalog catalog)
        : base("Texture Picker", "Texture", "Choose a current texture preset.", "Surface Texture", "Texture")
    {
        _catalog = catalog ?? throw new ArgumentNullException(nameof(catalog));
        byte[] builtinPng = TexturePresetCatalog.ReadBuiltinPng(TexturePresetCatalog.BuiltinRibsId);
        var (_, identity) = TextureContentIdentity.DecodeAndIdentify(builtinPng);
        var source = new TextureSource(TexturePresetCatalog.BuiltinRibsId, identity, builtinPng);
        ((GH_Structure<TextureSourceGoo>)PersistentData).Append(new TextureSourceGoo(source), new GH_Path(0));
    }

    /// <inheritdoc />
    public override Guid ComponentGuid => StableGuid;

    /// <inheritdoc />
    protected override System.Drawing.Bitmap Icon => new(typeof(TexturePickerParameter), "Icons.TexturePicker.png");

    /// <inheritdoc />
    public override GH_Exposure Exposure => GH_Exposure.primary;


    internal TexturePresetCatalog Catalog => _catalog;

    internal TextureSourceGoo? CurrentSelection
    {
        get
        {
            if (PersistentData.DataCount != 1) return null;
            return PersistentData.get_DataItem(0);
        }
    }

    internal void Select(TexturePresetCatalog.PresetEntry entry)
    {
        byte[] pngBytes = _catalog.ReadSource(entry);
        var source = new TextureSource(entry.PresetId, entry.ContentIdentity, pngBytes);
        var selected = new GH_Structure<TextureSourceGoo>();
        selected.Append(new TextureSourceGoo(source), new GH_Path(0));
        SetPersistentData(selected);
        if (Attributes is TexturePickerAttributes attributes) attributes.InvalidatePresentationCache();
    }

    internal void ExpirePicker()
    {
        ExpireSolution(true);
        if (Attributes is TexturePickerAttributes attributes) attributes.InvalidatePresentationCache();
        Attributes?.ExpireLayout();
    }

    /// <inheritdoc />
    public override void CreateAttributes() => m_attributes = new TexturePickerAttributes(this);

    /// <inheritdoc />
    public override void PostProcessData()
    {
        base.PostProcessData();
        VolatileData.Clear();
        if (Attributes is TexturePickerAttributes attributes) attributes.InvalidatePresentationCache();
        TextureSourceGoo? selection = CurrentSelection;
        if (selection?.Value is null)
        {
            AddRuntimeMessage(GH_RuntimeMessageLevel.Error, "Choose a valid texture preset.");
            return;
        }

        try
        {
            _ = selection.Value.ResolveCurrent();
            if (selection.Duplicate() is TextureSourceGoo output)
            {
                AddVolatileData(new GH_Path(0), 0, output);
            }
        }
        catch (Exception exception) when (exception is InvalidOperationException
            or System.IO.IOException or System.IO.InvalidDataException or UnauthorizedAccessException or ArgumentException)
        {
            AddRuntimeMessage(GH_RuntimeMessageLevel.Error, $"The selected texture is unavailable: {exception.Message}");
        }
    }

    /// <inheritdoc />
    public override bool Read(GH_IReader reader)
    {
        ArgumentNullException.ThrowIfNull(reader);
        PersistentData.Clear();
        if (Attributes is TexturePickerAttributes attributes) attributes.InvalidatePresentationCache();
        return base.Read(reader);
    }

    /// <inheritdoc />
    protected override GH_GetterResult Prompt_Singular(ref TextureSourceGoo value) => GH_GetterResult.cancel;

    /// <inheritdoc />
    protected override GH_GetterResult Prompt_Plural(ref List<TextureSourceGoo> values) => GH_GetterResult.cancel;

    /// <inheritdoc />
    public override void RemovedFromDocument(GH_Document document)
    {
        if (Attributes is TexturePickerAttributes attributes) attributes.DetachCanvas(clearCache: true);
        base.RemovedFromDocument(document);
    }

}
