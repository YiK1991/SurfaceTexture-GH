using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Text;
using System.IO;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>Layer-neutral tile metadata passed from host controller to the canvas renderer.</summary>
internal readonly record struct TexturePickerTile(string PresetId, string ContentIdentity, string DisplayName);

/// <summary>Snapshot of layout bounds and state required to paint the texture picker on the canvas.</summary>
internal readonly record struct TexturePickerRenderContext(
    RectangleF Bounds, RectangleF TitleTextBounds, RectangleF GalleryButtonBounds,
    RectangleF PreviewBounds, RectangleF GridBounds, PointF OutputGrip,
    bool Expanded, int ScrollRowOffset, int ColumnsPerRow, int MaxVisibleGridRows,
    float TileSize, float TileGap, string? LayoutError, IReadOnlyList<TexturePickerTile>? Entries,
    int CurrentIndex, bool HasScrollbar, RectangleF ScrollbarBounds, int MaxScrollRow,
    int HoveredIndex = -1, int PressedIndex = -1,
    bool HoveredGalleryButton = false, bool PressedGalleryButton = false);

/// <summary>Stateless High-DPI GDI+ renderer and grid geometry helper for the native texture picker parameter (0 ms animations).</summary>
internal static class TexturePickerRenderer
{
    internal const float TitleFontPixels = 12f;
    internal const float BodyFontPixels = 11f;
    internal const float PlusGlyphPixels = 24f;
    private const string FontFamilyName = "Segoe UI";

    private static readonly SolidBrush CardBackgroundBrush = new(Color.FromArgb(248, 248, 248));
    private static readonly SolidBrush InkBrush = new(Color.FromArgb(35, 35, 35));
    private static readonly SolidBrush WarningBrush = new(Color.DarkRed);
    private static readonly SolidBrush PlaceholderFillBrush = new(Color.FromArgb(238, 238, 238));
    private static readonly SolidBrush ButtonNormalBrush = new(Color.FromArgb(236, 236, 236));
    private static readonly SolidBrush ButtonHoverBrush = new(Color.FromArgb(228, 234, 242));
    private static readonly SolidBrush ButtonPressedBrush = new(Color.FromArgb(210, 224, 242));
    private static readonly SolidBrush ButtonExpandedBrush = new(Color.FromArgb(224, 236, 250));
    private static readonly SolidBrush TileHoverBrush = new(Color.FromArgb(24, 25, 118, 210));
    private static readonly SolidBrush TilePressedBrush = new(Color.FromArgb(48, 25, 118, 210));
    private static readonly SolidBrush TileSelectedBrush = new(Color.FromArgb(228, 240, 255));
    private static readonly SolidBrush TileSelectedPressedOverlayBrush = new(Color.FromArgb(26, 21, 101, 192));
    private static readonly SolidBrush ScrollTrackBrush = new(Color.FromArgb(230, 230, 230));
    private static readonly SolidBrush ScrollThumbBrush = new(Color.FromArgb(145, 145, 145));

    private static readonly Pen CardBorderPen = new(Color.FromArgb(120, 120, 120), 1f);
    private static readonly Pen PlaceholderBorderPen = new(Color.FromArgb(208, 208, 208), 1f);
    private static readonly Pen ButtonNormalPen = new(Color.FromArgb(145, 145, 145), 1f);
    private static readonly Pen ButtonHoverPen = new(Color.FromArgb(90, 139, 194), 1f);
    private static readonly Pen ButtonPressedPen = new(Color.FromArgb(21, 101, 192), 1f);
    private static readonly Pen ButtonExpandedPen = new(Color.FromArgb(55, 115, 185), 1f);
    private static readonly Pen TileNormalPen = new(Color.FromArgb(128, 128, 128), 1f);
    private static readonly Pen TileHoverPen = new(Color.FromArgb(90, 139, 194), 1f);
    private static readonly Pen TilePressedPen = new(Color.FromArgb(21, 101, 192), 1.5f);
    private static readonly Pen TileSelectedPen = new(Color.FromArgb(25, 118, 210), 2f);
    private static readonly Pen AddTilePen = new(Color.FromArgb(169, 169, 169), 1f);

    private static readonly Font TitleFont = new(FontFamilyName, TitleFontPixels, FontStyle.Bold, GraphicsUnit.Pixel);
    private static readonly Font BodyFont = new(FontFamilyName, BodyFontPixels, FontStyle.Regular, GraphicsUnit.Pixel);
    private static readonly Font PlusFont = new(FontFamilyName, PlusGlyphPixels, FontStyle.Regular, GraphicsUnit.Pixel);
    private static readonly StringFormat TitleFormat = new() { Trimming = StringTrimming.EllipsisCharacter, FormatFlags = StringFormatFlags.NoWrap, LineAlignment = StringAlignment.Center };
    private static readonly StringFormat CurrentNameFormat = new() { Trimming = StringTrimming.EllipsisCharacter, FormatFlags = StringFormatFlags.NoWrap };
    private static readonly StringFormat CenterNoWrapFormat = new() { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center, FormatFlags = StringFormatFlags.NoWrap };

    internal static float GetEffectiveScale(Graphics graphics)
    {
        using Matrix transform = graphics.Transform;
        float[] elements = transform.Elements;
        return QuantizeScale(Math.Max(Math.Abs(elements[0]), Math.Abs(elements[3])));
    }

    internal static float QuantizeScale(float scale)
    {
        if (scale <= 1.05f || float.IsNaN(scale) || float.IsInfinity(scale)) return 1f;
        return Math.Clamp((float)(Math.Ceiling(scale * 2f) * 0.5f), 1f, 3f);
    }

    internal static RectangleF InsetBorderRect(RectangleF bounds, float penWidth)
    {
        float inset = Math.Max(0.5f, penWidth * 0.5f);
        float width = Math.Max(0f, bounds.Width - inset * 2f);
        float height = Math.Max(0f, bounds.Height - inset * 2f);
        return new RectangleF(bounds.X + inset, bounds.Y + inset, width, height);
    }

    internal static RectangleF SnapRectToPixels(RectangleF rect, float scale)
    {
        if (!float.IsFinite(scale) || scale <= 0f) return rect;
        float l = (float)Math.Round(rect.Left * scale) / scale;
        float t = (float)Math.Round(rect.Top * scale) / scale;
        float r = (float)Math.Round(rect.Right * scale) / scale;
        float b = (float)Math.Round(rect.Bottom * scale) / scale;
        return new RectangleF(l, t, Math.Max(0f, r - l), Math.Max(0f, b - t));
    }

    internal static void Render(
        Graphics graphics,
        in TexturePickerRenderContext context,
        Func<int, byte[]> readThumbnailBytes,
        TexturePickerThumbnailCache thumbnailCache)
    {
        SmoothingMode previousSmoothing = graphics.SmoothingMode;
        PixelOffsetMode previousOffset = graphics.PixelOffsetMode;
        TextRenderingHint previousHint = graphics.TextRenderingHint;
        float scale = GetEffectiveScale(graphics);
        graphics.SmoothingMode = SmoothingMode.None;
        graphics.PixelOffsetMode = PixelOffsetMode.Half;
        graphics.TextRenderingHint = TextRenderingHint.ClearTypeGridFit;
        try
        {
            RectangleF cardRect = SnapRectToPixels(context.Bounds, scale);
            graphics.FillRectangle(CardBackgroundBrush, cardRect);
            RectangleF borderBounds = InsetBorderRect(cardRect, CardBorderPen.Width);
            graphics.DrawRectangle(CardBorderPen, borderBounds.X, borderBounds.Y, borderBounds.Width, borderBounds.Height);

            graphics.DrawString("Texture Picker", TitleFont, InkBrush, SnapRectToPixels(context.TitleTextBounds, scale), TitleFormat);
            DrawGalleryButton(graphics, context.GalleryButtonBounds, context.Expanded, BodyFont, InkBrush, context.HoveredGalleryButton, context.PressedGalleryButton, scale);

            int currentIndex = context.CurrentIndex;
            TexturePickerTile? current = context.Entries is not null && currentIndex >= 0 && currentIndex < context.Entries.Count
                ? context.Entries[currentIndex] : null;
            RectangleF captionBounds = SnapRectToPixels(new RectangleF(context.PreviewBounds.X + 4f, context.PreviewBounds.Y + 4f, context.PreviewBounds.Width - 8f, 16f), scale);
            graphics.DrawString(current?.DisplayName ?? "Missing or invalid preset", BodyFont, InkBrush, captionBounds, CurrentNameFormat);
            RectangleF previewRect = SnapRectToPixels(new RectangleF(context.PreviewBounds.X + 4f, context.PreviewBounds.Y + 22f, context.PreviewBounds.Width - 8f, context.PreviewBounds.Height - 26f), scale);
            DrawPresetImage(graphics, previewRect, current, () => readThumbnailBytes(currentIndex), thumbnailCache, scale);

            if (context.Expanded)
                DrawGrid(graphics, context, scale, readThumbnailBytes, thumbnailCache);

            graphics.SmoothingMode = SmoothingMode.AntiAlias;
            PointF grip = context.OutputGrip;
            graphics.FillEllipse(Brushes.DimGray, grip.X - 4f, grip.Y - 4f, 8f, 8f);
        }
        finally
        {
            graphics.SmoothingMode = previousSmoothing;
            graphics.PixelOffsetMode = previousOffset;
            graphics.TextRenderingHint = previousHint;
        }
    }

    internal static void DrawGalleryButton(
        Graphics graphics, RectangleF button, bool expanded, Font textFont, Brush ink,
        bool hovered = false, bool pressed = false) =>
        DrawGalleryButton(graphics, button, expanded, textFont, ink, hovered, pressed, GetEffectiveScale(graphics));

    internal static void DrawGalleryButton(
        Graphics graphics, RectangleF button, bool expanded, Font textFont, Brush ink,
        bool hovered, bool pressed, float scale)
    {
        RectangleF rect = SnapRectToPixels(button, scale);
        SolidBrush fill = pressed ? ButtonPressedBrush : expanded ? ButtonExpandedBrush : hovered ? ButtonHoverBrush : ButtonNormalBrush;
        Pen border = pressed ? ButtonPressedPen : expanded ? ButtonExpandedPen : hovered ? ButtonHoverPen : ButtonNormalPen;
        graphics.FillRectangle(fill, rect);
        RectangleF buttonBorder = InsetBorderRect(rect, border.Width);
        graphics.DrawRectangle(border, buttonBorder.X, buttonBorder.Y, buttonBorder.Width, buttonBorder.Height);
        graphics.DrawString(expanded ? "图库 ▴" : "图库 ▾", textFont, ink, rect, CenterNoWrapFormat);
    }

    internal static void DrawPresetImage(
        Graphics graphics, RectangleF bounds, TexturePickerTile? entry,
        Func<byte[]> readThumbnailBytes, TexturePickerThumbnailCache thumbnailCache) =>
        DrawPresetImage(graphics, bounds, entry, readThumbnailBytes, thumbnailCache, GetEffectiveScale(graphics));

    internal static void DrawPresetImage(
        Graphics graphics, RectangleF bounds, TexturePickerTile? entry,
        Func<byte[]> readThumbnailBytes, TexturePickerThumbnailCache thumbnailCache, float scale)
    {
        RectangleF snappedBounds = SnapRectToPixels(bounds, scale);
        graphics.FillRectangle(PlaceholderFillBrush, snappedBounds);
        RectangleF placeholderBorder = InsetBorderRect(snappedBounds, PlaceholderBorderPen.Width);
        graphics.DrawRectangle(PlaceholderBorderPen, placeholderBorder.X, placeholderBorder.Y, placeholderBorder.Width, placeholderBorder.Height);
        if (entry is null || thumbnailCache.IsDisposed) return;

        try
        {
            int targetPixelSize = Math.Max(1, (int)Math.Ceiling(Math.Max(snappedBounds.Width, snappedBounds.Height) * scale));
            var key = new ThumbnailCacheKey(entry.Value.PresetId, entry.Value.ContentIdentity, targetPixelSize);
            Bitmap bitmap = thumbnailCache.GetOrCreate(key, readThumbnailBytes);
            RectangleF fitted = SnapRectToPixels(TexturePickerThumbnailCache.FitAspectPreservingBounds(snappedBounds, bitmap.Width, bitmap.Height), scale);
            InterpolationMode previousMode = graphics.InterpolationMode;
            graphics.InterpolationMode = InterpolationMode.HighQualityBicubic;
            try { graphics.DrawImage(bitmap, fitted); }
            finally { graphics.InterpolationMode = previousMode; }
        }
        catch (Exception exception) when (exception is IOException or UnauthorizedAccessException or InvalidDataException or InvalidOperationException)
        {
            graphics.DrawString("Unavailable", BodyFont, WarningBrush, snappedBounds, CenterNoWrapFormat);
        }
    }

    private static void DrawGrid(
        Graphics graphics, in TexturePickerRenderContext context, float scale,
        Func<int, byte[]> readThumbnailBytes, TexturePickerThumbnailCache thumbnailCache)
    {
        if (context.LayoutError is not null || context.Entries is null)
        {
            graphics.DrawString(context.LayoutError ?? "Presets unavailable.", BodyFont, WarningBrush, context.GridBounds);
            return;
        }

        int count = context.Entries.Count;
        for (int i = 0; i < count; i++)
        {
            if (!IsTileVisible(i, context.ColumnsPerRow, context.ScrollRowOffset, context.MaxVisibleGridRows)) continue;
            RectangleF tile = SnapRectToPixels(GetTileBounds(i, context.GridBounds, context.ColumnsPerRow, context.ScrollRowOffset, context.TileSize, context.TileGap), scale);
            bool isSelected = context.CurrentIndex == i;
            bool isPressed = context.PressedIndex == i;
            bool isHovered = context.HoveredIndex == i;
            int entryIndex = i;

            if (isSelected)
            {
                graphics.FillRectangle(TileSelectedBrush, tile);
                if (isPressed) graphics.FillRectangle(TileSelectedPressedOverlayBrush, tile);
            }
            else if (isPressed) graphics.FillRectangle(TilePressedBrush, tile);
            else if (isHovered) graphics.FillRectangle(TileHoverBrush, tile);

            RectangleF tileImage = SnapRectToPixels(new RectangleF(tile.X + 2f, tile.Y + 2f, tile.Width - 4f, tile.Height - 4f), scale);
            DrawPresetImage(graphics, tileImage, context.Entries[i], () => readThumbnailBytes(entryIndex), thumbnailCache, scale);
            Pen pen = isSelected ? TileSelectedPen : isPressed ? TilePressedPen : isHovered ? TileHoverPen : TileNormalPen;
            RectangleF tileBorder = InsetBorderRect(tile, pen.Width);
            graphics.DrawRectangle(pen, tileBorder.X, tileBorder.Y, tileBorder.Width, tileBorder.Height);
        }

        if (IsTileVisible(count, context.ColumnsPerRow, context.ScrollRowOffset, context.MaxVisibleGridRows))
        {
            RectangleF addTile = SnapRectToPixels(GetTileBounds(count, context.GridBounds, context.ColumnsPerRow, context.ScrollRowOffset, context.TileSize, context.TileGap), scale);
            bool addPressed = context.PressedIndex == count, addHovered = context.HoveredIndex == count;
            if (addPressed) graphics.FillRectangle(TilePressedBrush, addTile);
            else if (addHovered) graphics.FillRectangle(TileHoverBrush, addTile);
            Pen addPen = addPressed ? TilePressedPen : addHovered ? TileHoverPen : AddTilePen;
            RectangleF addBorder = InsetBorderRect(addTile, addPen.Width);
            graphics.DrawRectangle(addPen, addBorder.X, addBorder.Y, addBorder.Width, addBorder.Height);
            graphics.DrawString("+", PlusFont, InkBrush, addTile, CenterNoWrapFormat);
        }

        if (context.HasScrollbar)
        {
            int totalRows = GetTotalGridRows(count, context.ColumnsPerRow);
            RectangleF track = SnapRectToPixels(context.ScrollbarBounds, scale);
            graphics.FillRectangle(ScrollTrackBrush, track);
            float thumbHeight = Math.Max(14f, track.Height * ((float)context.MaxVisibleGridRows / totalRows));
            float thumbY = track.Y + (context.MaxScrollRow > 0 ? Math.Max(0f, track.Height - thumbHeight) * context.ScrollRowOffset / context.MaxScrollRow : 0f);
            graphics.FillRectangle(ScrollThumbBrush, SnapRectToPixels(new RectangleF(track.X + 1f, thumbY, Math.Max(2f, track.Width - 2f), thumbHeight), scale));
        }
    }

    internal static RectangleF GetTileBounds(int index, RectangleF gridBounds, int columnsPerRow, int scrollRowOffset, float tileSize, float tileGap)
    {
        int column = index % columnsPerRow;
        int row = (index / columnsPerRow) - scrollRowOffset;
        return new RectangleF(gridBounds.X + column * (tileSize + tileGap), gridBounds.Y + row * (tileSize + tileGap), tileSize, tileSize);
    }

    internal static bool IsTileVisible(int index, int columnsPerRow, int scrollRowOffset, int maxVisibleGridRows)
    {
        int row = (index / columnsPerRow) - scrollRowOffset;
        return row >= 0 && row < maxVisibleGridRows;
    }

    internal static int GetTotalGridRows(int entryCount, int columnsPerRow) => (int)Math.Ceiling((entryCount + 1) / (double)columnsPerRow);

    internal static bool TryHitTile(
        PointF point, int entryCount, RectangleF gridBounds, int columnsPerRow, int scrollRowOffset,
        int maxVisibleGridRows, float tileSize, float tileGap, out int index, out RectangleF tile)
    {
        for (int i = 0; i <= entryCount; i++)
        {
            if (!IsTileVisible(i, columnsPerRow, scrollRowOffset, maxVisibleGridRows)) continue;
            tile = GetTileBounds(i, gridBounds, columnsPerRow, scrollRowOffset, tileSize, tileGap);
            if (tile.Contains(point)) { index = i; return true; }
        }
        index = -1;
        tile = RectangleF.Empty;
        return false;
    }

    internal static bool TryComputeScrollbar(
        int entryCount, RectangleF gridBounds, int columnsPerRow, int maxVisibleGridRows,
        float tileSize, float tileGap, float scrollbarWidth, out RectangleF scrollbarBounds, out int maxScrollRow)
    {
        int totalRows = GetTotalGridRows(entryCount, columnsPerRow);
        if (totalRows <= maxVisibleGridRows) { scrollbarBounds = RectangleF.Empty; maxScrollRow = 0; return false; }
        maxScrollRow = totalRows - maxVisibleGridRows;
        scrollbarBounds = new RectangleF(gridBounds.Right - scrollbarWidth, gridBounds.Top, scrollbarWidth, maxVisibleGridRows * (tileSize + tileGap) - tileGap);
        return true;
    }

    internal static int ComputeScrollOffset(float canvasY, RectangleF scrollbarBounds, int maxScrollRow)
    {
        float ratio = scrollbarBounds.Height > 0f ? Math.Clamp((canvasY - scrollbarBounds.Top) / scrollbarBounds.Height, 0f, 1f) : 0f;
        return Math.Clamp((int)Math.Round(ratio * maxScrollRow, MidpointRounding.AwayFromZero), 0, maxScrollRow);
    }
}
