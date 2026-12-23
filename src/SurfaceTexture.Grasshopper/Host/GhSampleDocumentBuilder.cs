using System;
using System.Drawing;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Parameters;
using Grasshopper.Kernel.Special;
using Grasshopper.Kernel.Types;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Components;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>
/// Builds the native Grasshopper document for the 14-port Surface Texture workflow: a real <see cref="GH_Box"/>
/// source, the one Texture Picker, the 14-input Surface Texture card with inputs 0..12 wired to native Sliders,
/// Toggles, Placement Plane and Neutral Value List, plus an unconnected Target Edge slider and a Mesh Sink wired
/// Result -&gt; Mesh. It is a plain graph builder for the sample author; it never saves .gh files and adds no second
/// renderer or algorithm.
/// </summary>
public static class GhSampleDocumentBuilder
{
    /// <summary>The 100 mm demo box edge length used by the sample.</summary>
    public const double DefaultBoxSize = 100.0;

    /// <summary>
    /// Builds the full 14-port native sample graph with inputs 0..12 wired for Auto quality. The caller owns the
    /// returned document, may add its own GH Scribble/Panel annotations and save the file; this package never saves it.
    /// </summary>
    /// <param name="boxSize">Positive finite box edge length in document model units.</param>
    public static GH_Document Build(double boxSize = DefaultBoxSize)
    {
        if (!double.IsFinite(boxSize) || boxSize <= 0.0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(boxSize), boxSize, "boxSize must be one positive finite document length.");
        }

        var document = new GH_Document { Enabled = true };

        var geometry = Add(document, new Param_Geometry { NickName = "Geometry" }, 40f, 40f);
        geometry.PersistentData.Append(new GH_Box(new Box(
            Plane.WorldXY,
            new Interval(0.0, boxSize),
            new Interval(0.0, boxSize),
            new Interval(0.0, boxSize))));

        // Reserve full 4-row expanded drawer clearance (110 + 310 = 420 < 445) above Column-1 sliders,
        // and separate Column-2 controls to X = 360 so sliders and ValueList captions never collide.
        var picker = Add(document, new TexturePickerParameter(), 40f, 110f);
        var sizeU = Add(document, Slider("Size U", boxSize / 10.0, 0.001, 10.0 * boxSize, 6), 40f, 445f);
        var sizeV = Add(document, Slider("Size V", boxSize / 10.0, 0.001, 10.0 * boxSize, 6), 40f, 495f);
        var rotation = Add(document, Slider("Rotation", 0.0, -360.0, 360.0, 4), 40f, 545f);
        var offsetU = Add(document, Slider("Offset U", 0.0, -2.0, 2.0, 4), 40f, 595f);
        var offsetV = Add(document, Slider("Offset V", 0.0, -2.0, 2.0, 4), 40f, 645f);
        var height = Add(document, Slider("Height", boxSize / 500.0, -boxSize / 10.0, boxSize / 10.0, 6), 40f, 695f);
        var run = Add(document, new GH_BooleanToggle { NickName = "Run", Value = true }, 40f, 745f);

        var placementPlane = Add(document, new Param_Plane { NickName = "Placement Plane" }, 360f, 445f);
        placementPlane.PersistentData.Append(new GH_Plane(Plane.WorldXY));
        var invert = Add(document, new GH_BooleanToggle { NickName = "Invert", Value = false }, 360f, 505f);
        var neutral = Add(document, NeutralList(), 360f, 565f);
        var smoothing = Add(document, Slider("Smoothing", 0.0, 0.0, 0.25, 4), 360f, 645f);
        var targetEdge = Add(document, Slider("Target Edge", boxSize / 50.0, Math.Max(0.1, boxSize / 500.0), boxSize, 4), 360f, 695f);

        var card = Add(document, new SurfaceTextureComponent(), 640f, 360f);
        var sink = Add(document, new Param_Mesh { NickName = "Result Mesh" }, 980f, 360f);

        card.Params.Input[SurfaceTextureComponent.GeometryIndex].AddSource(geometry);
        card.Params.Input[SurfaceTextureComponent.TextureIndex].AddSource(picker);
        card.Params.Input[SurfaceTextureComponent.SizeUIndex].AddSource(sizeU);
        card.Params.Input[SurfaceTextureComponent.SizeVIndex].AddSource(sizeV);
        card.Params.Input[SurfaceTextureComponent.RotationIndex].AddSource(rotation);
        card.Params.Input[SurfaceTextureComponent.OffsetUIndex].AddSource(offsetU);
        card.Params.Input[SurfaceTextureComponent.OffsetVIndex].AddSource(offsetV);
        card.Params.Input[SurfaceTextureComponent.HeightIndex].AddSource(height);
        card.Params.Input[SurfaceTextureComponent.RunIndex].AddSource(run);
        card.Params.Input[SurfaceTextureComponent.PlacementPlaneIndex].AddSource(placementPlane);
        card.Params.Input[SurfaceTextureComponent.InvertIndex].AddSource(invert);
        card.Params.Input[SurfaceTextureComponent.NeutralIndex].AddSource(neutral);
        card.Params.Input[SurfaceTextureComponent.SmoothingIndex].AddSource(smoothing);
        sink.AddSource(card.Params.Output[SurfaceTextureComponent.ResultIndex]);

        return document;
    }

    private static T Add<T>(GH_Document document, T item, float x, float y)
        where T : IGH_DocumentObject
    {
        item.CreateAttributes();
        if (!document.AddObject(item, false))
        {
            throw new InvalidOperationException("The sample document rejected " + typeof(T).Name + ".");
        }

        item.Attributes.Pivot = new PointF(x, y);
        item.Attributes.PerformLayout();
        return item;
    }

    private static GH_NumberSlider Slider(string nickName, double value, double minimum, double maximum, int decimals)
    {
        var slider = new GH_NumberSlider { NickName = nickName };
        slider.Slider.Minimum = (decimal)minimum;
        slider.Slider.Maximum = (decimal)maximum;
        slider.Slider.DecimalPlaces = decimals;
        slider.SetSliderValue((decimal)value);
        return slider;
    }

    private static GH_ValueList NeutralList()
    {
        var list = new GH_ValueList { NickName = "Neutral" };
        list.ListItems.Clear();
        list.ListItems.Add(new GH_ValueListItem("Black", "0"));
        list.ListItems.Add(new GH_ValueListItem("50% Gray", "1"));
        list.SelectItem(0);
        return list;
    }
}
