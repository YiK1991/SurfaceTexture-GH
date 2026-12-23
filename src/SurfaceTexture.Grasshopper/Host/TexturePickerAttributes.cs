using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Windows.Forms;
using Grasshopper.GUI;
using Grasshopper.GUI.Canvas;
using Grasshopper.Kernel;
using SurfaceTexture.Grasshopper.Application;
using SurfaceTexture.Grasshopper.Components;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>Transient canvas presentation and pointer controller for the native texture picker parameter.</summary>
internal sealed class TexturePickerAttributes : GH_Attributes<TexturePickerParameter>, IDisposable
{
    private const float Width = 216f, HeaderHeight = 30f, PreviewHeight = 112f, ScrollbarWidth = 8f;
    private const float TileSize = 30f;
    private const float TileGap = 5f;
    private const int ColumnsPerRow = 5, MaxVisibleGridRows = 4;

    private bool _expanded;
    private bool _capturedPointer;
    private bool _cursorOverridden, _draggingScrollbar, _dragging, _importDialogPending, _catalogSubscribed, _disposed;
    private bool _hoveredGalleryButton, _pressedGalleryButton;
    private int _pressedIndex = -1, _hoveredIndex = -1, _scrollRowOffset, _importDialogRequestId;
    private PointF _mouseDown;
    private GH_Canvas? _subscribedCanvas, _capturedCanvas, _interactionCanvas;
    private Cursor? _previousCursor;
    private string? _layoutError;
    private TexturePresetCatalog.CatalogSnapshot? _cachedSnapshot;
    private long _cachedCatalogStamp = -1;
    private bool _snapshotDirty = true;
    private readonly TexturePickerThumbnailCache _thumbnailCache = new();

    public override bool HasInputGrip => false;
    public override bool HasOutputGrip => true;
    public override PointF OutputGrip => new(Bounds.Right, Bounds.Top + HeaderHeight / 2f);

    internal TexturePickerAttributes(TexturePickerParameter owner) : base(owner) => SubscribeCatalog();

    private RectangleF HeaderBounds => new(Bounds.Left, Bounds.Top, Width, HeaderHeight);
    internal RectangleF GalleryButtonBounds => new(HeaderBounds.Right - 78f, HeaderBounds.Top + 4f, 70f, HeaderHeight - 8f);
    internal RectangleF TitleTextBounds => new(HeaderBounds.X + 7f, HeaderBounds.Y + 5f, GalleryButtonBounds.Left - HeaderBounds.X - 11f, HeaderHeight - 10f);
    private RectangleF PreviewBounds => new(Bounds.Left + 8f, Bounds.Top + HeaderHeight + 7f, Width - 16f, PreviewHeight);
    private RectangleF GridBounds => new(Bounds.Left + 8f, PreviewBounds.Bottom + 8f, Width - 16f, Bounds.Bottom - PreviewBounds.Bottom - 14f);

    internal void InvalidatePresentationCache() => _snapshotDirty = true;

    /// <summary>Releases canvas and catalog hooks and disposes cached thumbnail bitmaps.</summary>
    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        DetachCanvas(clearCache: true);
        _thumbnailCache.Dispose();
    }

    protected override void Layout()
    {
        if (!_disposed && !_catalogSubscribed) SubscribeCatalog();
        float height = HeaderHeight + 8f + PreviewHeight + 8f;
        if (_expanded)
        {
            _layoutError = null;
            int count = TryReadSnapshot(out TexturePresetCatalog.CatalogSnapshot? snapshot, recordError: true) ? snapshot!.Entries.Count : 0;
            int totalRows = _layoutError is null ? TexturePickerRenderer.GetTotalGridRows(count, ColumnsPerRow) : 1;
            int visibleRows = _layoutError is null ? Math.Min(MaxVisibleGridRows, Math.Max(1, totalRows)) : 1;
            _scrollRowOffset = Math.Clamp(_scrollRowOffset, 0, Math.Max(0, totalRows - visibleRows));
            height += visibleRows * (TileSize + TileGap) + 12f;
        }
        else _scrollRowOffset = 0;
        Bounds = new RectangleF(Pivot.X, Pivot.Y, Width, height);
    }

    public override GH_ObjectResponse RespondToMouseDown(GH_Canvas sender, GH_CanvasMouseEvent e)
    {
        if (!_disposed && !_catalogSubscribed) SubscribeCatalog();
        ResetPointerState();
        PointF point = e.CanvasLocation;
        if (e.Button == MouseButtons.Left)
        {
            if (GalleryButtonBounds.Contains(point))
            {
                AttachCanvas(sender);
                _interactionCanvas = sender;
                _pressedGalleryButton = true;
                _capturedPointer = true;
                _capturedCanvas = sender;
                InvalidateLocal(sender, GalleryButtonBounds);
                return GH_ObjectResponse.Capture;
            }
            if (_expanded && TryGetScrollbarBounds(out RectangleF scrollbarBounds, out int maxScrollRow) && scrollbarBounds.Contains(point))
            {
                AttachCanvas(sender);
                _interactionCanvas = sender;
                _draggingScrollbar = true;
                _capturedPointer = true;
                _capturedCanvas = sender;
                _scrollRowOffset = TexturePickerRenderer.ComputeScrollOffset(point.Y, scrollbarBounds, maxScrollRow);
                InvalidateLocal(sender, GridBounds);
                return GH_ObjectResponse.Capture;
            }
            if (_expanded && TryGetTile(point, out int index, out RectangleF tileBounds))
            {
                AttachCanvas(sender);
                _pressedIndex = index;
                _mouseDown = point;
                _dragging = false;
                _capturedPointer = true;
                _capturedCanvas = sender;
                _interactionCanvas = sender;
                InvalidateLocal(sender, tileBounds);
                return GH_ObjectResponse.Capture;
            }
        }
        if (e.Button == MouseButtons.Right && _expanded && TryGetTile(point, out int selectedIndex, out _))
        {
            _interactionCanvas = sender;
            ShowTileContextMenu(sender, point, selectedIndex);
            return GH_ObjectResponse.Handled;
        }
        return base.RespondToMouseDown(sender, e);
    }

    public override GH_ObjectResponse RespondToMouseMove(GH_Canvas sender, GH_CanvasMouseEvent e)
    {
        PointF point = e.CanvasLocation;
        if (_draggingScrollbar)
        {
            if ((e.Button & MouseButtons.Left) != 0 && TryGetScrollbarBounds(out RectangleF scrollbarBounds, out int maxScrollRow))
            {
                _scrollRowOffset = TexturePickerRenderer.ComputeScrollOffset(point.Y, scrollbarBounds, maxScrollRow);
                InvalidateLocal(sender, GridBounds);
                return GH_ObjectResponse.Capture;
            }
            ResetPointerState();
            InvalidateLocal(sender, GridBounds);
            return GH_ObjectResponse.Release;
        }
        if (_pressedGalleryButton)
        {
            if ((e.Button & MouseButtons.Left) == 0)
            {
                ResetPointerState();
                InvalidateLocal(sender, GalleryButtonBounds);
                return GH_ObjectResponse.Release;
            }
            bool inside = GalleryButtonBounds.Contains(point);
            if (inside != _hoveredGalleryButton) { _hoveredGalleryButton = inside; InvalidateLocal(sender, GalleryButtonBounds); }
            return GH_ObjectResponse.Capture;
        }
        if (_pressedIndex < 0)
        {
            UpdateHoverState(sender, point);
            return base.RespondToMouseMove(sender, e);
        }
        if ((e.Button & MouseButtons.Left) == 0)
        {
            int previousPressed = _pressedIndex;
            ResetPointerState();
            InvalidateLocal(sender, GetTileBounds(previousPressed));
            return GH_ObjectResponse.Release;
        }
        int entryCount = TryReadEntryCount(out int count) ? count : 0;
        if (!_dragging && _pressedIndex < entryCount && DistanceSquared(_mouseDown, point) >= 16f)
        {
            _dragging = true;
            _cursorOverridden = true;
            _previousCursor = sender.Cursor;
            sender.Cursor = Cursors.Hand;
        }
        if (_dragging && TryGetTile(point, out int targetIndex, out RectangleF targetBounds)
            && targetIndex < entryCount && targetIndex != _pressedIndex)
        {
            int previousIndex = _pressedIndex;
            Reorder(previousIndex, targetIndex);
            _pressedIndex = targetIndex;
            InvalidateLocal(sender, GetTileBounds(previousIndex));
            InvalidateLocal(sender, targetBounds);
        }
        return GH_ObjectResponse.Capture;
    }

    public override GH_ObjectResponse RespondToMouseUp(GH_Canvas sender, GH_CanvasMouseEvent e)
    {
        bool wasCaptured = _capturedPointer, hadButtonPress = _pressedGalleryButton, wasDragging = _dragging;
        int previousPressed = _pressedIndex;
        if (!wasCaptured && !hadButtonPress) return base.RespondToMouseUp(sender, e);
        ResetPointerState();
        if (hadButtonPress)
        {
            InvalidateLocal(sender, GalleryButtonBounds);
            if (GalleryButtonBounds.Contains(e.CanvasLocation)) ToggleExpanded(sender);
            return GH_ObjectResponse.Release;
        }
        if (previousPressed >= 0)
        {
            InvalidateLocal(sender, GetTileBounds(previousPressed));
            if (!wasDragging && TryGetTile(e.CanvasLocation, out int releaseIndex, out _) && releaseIndex == previousPressed)
                SelectPreset(releaseIndex, sender);
        }
        return GH_ObjectResponse.Release;
    }

    protected override void Render(GH_Canvas canvas, Graphics graphics, GH_CanvasChannel channel)
    {
        base.Render(canvas, graphics, channel);
        if (channel != GH_CanvasChannel.Objects) return;
        TexturePresetCatalog.CatalogSnapshot? snapshot = TryReadSnapshot(out TexturePresetCatalog.CatalogSnapshot? loaded, recordError: true) ? loaded : null;
        TexturePresetCatalog.PresetEntry? current = snapshot is null ? null : CurrentEntry(snapshot);
        RectangleF scrollbarBounds = RectangleF.Empty;
        int maxScrollRow = 0;
        bool hasScrollbar = _expanded && TryGetScrollbarBounds(out scrollbarBounds, out maxScrollRow);
        TexturePickerTile[]? tiles = null;
        int currentIndex = -1;
        if (snapshot is not null)
        {
            tiles = new TexturePickerTile[snapshot.Entries.Count];
            for (int i = 0; i < snapshot.Entries.Count; i++)
            {
                TexturePresetCatalog.PresetEntry entry = snapshot.Entries[i];
                tiles[i] = new TexturePickerTile(entry.PresetId, entry.ContentIdentity, entry.DisplayName);
                if (current is not null && ReferenceEquals(entry, current)) currentIndex = i;
            }
        }
        var context = new TexturePickerRenderContext(
            Bounds, TitleTextBounds, GalleryButtonBounds, PreviewBounds, GridBounds, OutputGrip,
            _expanded, _scrollRowOffset, ColumnsPerRow, MaxVisibleGridRows, TileSize, TileGap,
            _layoutError, tiles, currentIndex, hasScrollbar, scrollbarBounds, maxScrollRow,
            _hoveredIndex, _pressedIndex, _hoveredGalleryButton, _pressedGalleryButton);
        TexturePickerRenderer.Render(graphics, context, index => Owner.Catalog.ReadThumbnail(snapshot!.Entries[index]), _thumbnailCache);
    }

    private void DrawGalleryButton(Graphics graphics, Font textFont, Brush ink) =>
        TexturePickerRenderer.DrawGalleryButton(graphics, GalleryButtonBounds, _expanded, textFont, ink, _hoveredGalleryButton, _pressedGalleryButton);

    private void DrawPresetImage(Graphics graphics, RectangleF bounds, TexturePresetCatalog.PresetEntry? entry) =>
        TexturePickerRenderer.DrawPresetImage(
            graphics, bounds,
            entry is null ? null : new TexturePickerTile(entry.PresetId, entry.ContentIdentity, entry.DisplayName),
            () => Owner.Catalog.ReadThumbnail(entry!), _thumbnailCache);

    private bool TryReadSnapshot(out TexturePresetCatalog.CatalogSnapshot? snapshot, bool recordError = false)
    {
        try { snapshot = ReadSnapshotCached(); return true; }
        catch (Exception exception) when (exception is IOException or UnauthorizedAccessException or InvalidDataException)
        {
            if (recordError) _layoutError = $"Presets unavailable: {exception.Message}";
            snapshot = null;
            return false;
        }
    }

    private TexturePresetCatalog.CatalogSnapshot ReadSnapshotCached()
    {
        long currentStamp = Owner.Catalog.ChangeStamp;
        if (!_snapshotDirty && _cachedSnapshot is not null && _cachedCatalogStamp == currentStamp) return _cachedSnapshot;
        TexturePresetCatalog.CatalogSnapshot snapshot = Owner.Catalog.Read();
        _cachedSnapshot = snapshot;
        _cachedCatalogStamp = Owner.Catalog.ChangeStamp;
        _snapshotDirty = false;
        _thumbnailCache.PruneToKeys(new HashSet<(string PresetId, string ContentIdentity)>(
            snapshot.Entries.Select(entry => (entry.PresetId, entry.ContentIdentity))));
        return snapshot;
    }

    private TexturePresetCatalog.PresetEntry? CurrentEntry(TexturePresetCatalog.CatalogSnapshot snapshot)
    {
        if (Owner.RuntimeMessageLevel == GH_RuntimeMessageLevel.Error) return null;
        TextureSourceGoo? goo = Owner.CurrentSelection;
        return goo?.Value is null
            ? null
            : snapshot.Entries.FirstOrDefault(entry => entry.PresetId == goo.Value.PresetId && entry.ContentIdentity == goo.Value.ContentIdentity);
    }

    private bool TryGetTile(PointF point, out int index, out RectangleF tile)
    {
        if (_layoutError is null && TryReadSnapshot(out TexturePresetCatalog.CatalogSnapshot? snapshot))
            return TexturePickerRenderer.TryHitTile(point, snapshot!.Entries.Count, GridBounds, ColumnsPerRow, _scrollRowOffset, MaxVisibleGridRows, TileSize, TileGap, out index, out tile);
        index = -1;
        tile = RectangleF.Empty;
        return false;
    }

    private bool TryReadEntryCount(out int count)
    {
        TexturePresetCatalog.CatalogSnapshot? snapshot = null;
        bool ok = _layoutError is null && TryReadSnapshot(out snapshot);
        count = ok ? snapshot!.Entries.Count : 0;
        return ok;
    }

    private RectangleF GetTileBounds(int index) =>
        TexturePickerRenderer.GetTileBounds(index, GridBounds, ColumnsPerRow, _scrollRowOffset, TileSize, TileGap);

    private bool TryGetScrollbarBounds(out RectangleF scrollbarBounds, out int maxScrollRow)
    {
        if (_layoutError is null && TryReadSnapshot(out TexturePresetCatalog.CatalogSnapshot? snapshot))
            return TexturePickerRenderer.TryComputeScrollbar(snapshot!.Entries.Count, GridBounds, ColumnsPerRow, MaxVisibleGridRows, TileSize, TileGap, ScrollbarWidth, out scrollbarBounds, out maxScrollRow);
        scrollbarBounds = RectangleF.Empty;
        maxScrollRow = 0;
        return false;
    }

    private void ShowTileContextMenu(GH_Canvas sender, PointF point, int selectedIndex) =>
        RunCatalogAction("Presets are unavailable", () =>
        {
            TexturePresetCatalog.CatalogSnapshot snapshot = ReadSnapshotCached();
            if (selectedIndex < 0 || selectedIndex >= snapshot.Entries.Count
                || !string.Equals(snapshot.Entries[selectedIndex].Kind, "Imported", StringComparison.Ordinal)) return;
            string selectedPresetId = snapshot.Entries[selectedIndex].PresetId;
            var menu = new ContextMenuStrip();
            var remove = new ToolStripMenuItem("Remove from Presets");
            remove.Click += (_, _) => RemovePreset(selectedPresetId);
            menu.Items.Add(remove);
            menu.Closed += (_, _) => { if (ReferenceEquals(sender.ActiveObject, Owner)) sender.ActiveObject = null; menu.Dispose(); };
            menu.Show(sender, Point.Round(sender.Viewport.ProjectPoint(point)));
        });

    private void ToggleExpanded(GH_Canvas canvas)
    {
        _expanded = !_expanded;
        ExpireLayout();
        if (_expanded) { AttachCanvas(canvas); PrewarmVisibleThumbnails(canvas); }
        else DetachCanvas();
        canvas.Invalidate();
    }

    private void AttachCanvas(GH_Canvas canvas)
    {
        if (_disposed || canvas.IsDisposed || ReferenceEquals(_subscribedCanvas, canvas)) return;
        if (_subscribedCanvas is not null && !_subscribedCanvas.IsDisposed)
        {
            _subscribedCanvas.MouseDown -= OnCanvasMouseDown; _subscribedCanvas.MouseLeave -= OnCanvasMouseLeave; _subscribedCanvas.Disposed -= OnCanvasDisposed;
        }
        _subscribedCanvas = canvas;
        canvas.MouseDown += OnCanvasMouseDown; canvas.MouseLeave += OnCanvasMouseLeave; canvas.Disposed += OnCanvasDisposed;
    }

    private void PrewarmVisibleThumbnails(GH_Canvas canvas)
    {
        if (_disposed || _thumbnailCache.IsDisposed || !TryReadSnapshot(out TexturePresetCatalog.CatalogSnapshot? snapshot) || snapshot is null) return;
        float scale = TexturePickerRenderer.QuantizeScale(canvas.Viewport.Zoom);
        int pixelSize = Math.Max(1, (int)Math.Ceiling((TileSize - 4f) * scale));
        var items = new List<(ThumbnailCacheKey Key, Func<byte[]> ReadBytes)>();
        for (int i = 0; i < snapshot.Entries.Count; i++)
        {
            if (!TexturePickerRenderer.IsTileVisible(i, ColumnsPerRow, _scrollRowOffset, MaxVisibleGridRows)) continue;
            TexturePresetCatalog.PresetEntry entry = snapshot.Entries[i];
            items.Add((new ThumbnailCacheKey(entry.PresetId, entry.ContentIdentity, pixelSize), () => Owner.Catalog.ReadThumbnail(entry)));
        }
        _thumbnailCache.WarmUp(items);
    }

    internal void DetachCanvas(bool clearCache = false)
    {
        _expanded = false;
        CancelPendingImport();
        GH_Canvas? activeCanvas = _capturedCanvas ?? _interactionCanvas;
        if (activeCanvas is not null && !activeCanvas.IsDisposed && ReferenceEquals(activeCanvas.ActiveObject, Owner))
            activeCanvas.ActiveObject = null;
        if (_subscribedCanvas is not null)
        {
            _subscribedCanvas.MouseDown -= OnCanvasMouseDown;
            _subscribedCanvas.MouseLeave -= OnCanvasMouseLeave;
            _subscribedCanvas.Disposed -= OnCanvasDisposed;
            _subscribedCanvas = null;
        }
        ResetPointerState();
        ResetHoverState();
        _interactionCanvas = null;
        if (clearCache) { UnsubscribeCatalog(); _cachedSnapshot = null; _cachedCatalogStamp = -1; _snapshotDirty = true; _thumbnailCache.Clear(); }
    }

    private void UpdateHoverState(GH_Canvas sender, PointF point)
    {
        if (_disposed) return;
        bool newButtonHover = GalleryButtonBounds.Contains(point);
        int newTileHover = _expanded && _layoutError is null && TryGetTile(point, out int hovered, out _) ? hovered : -1;
        if (newButtonHover || newTileHover >= 0) AttachCanvas(sender);
        if (newButtonHover == _hoveredGalleryButton && newTileHover == _hoveredIndex) return;
        bool buttonChanged = newButtonHover != _hoveredGalleryButton;
        int oldTileHover = _hoveredIndex;
        _hoveredGalleryButton = newButtonHover;
        _hoveredIndex = newTileHover;
        if (buttonChanged) InvalidateLocal(sender, GalleryButtonBounds);
        if (oldTileHover >= 0 && oldTileHover != newTileHover) InvalidateLocal(sender, GetTileBounds(oldTileHover));
        if (newTileHover >= 0 && newTileHover != oldTileHover) InvalidateLocal(sender, GetTileBounds(newTileHover));
    }

    private static void InvalidateLocal(GH_Canvas? canvas, RectangleF canvasRect)
    {
        if (canvas is null || canvas.IsDisposed) return;
        PointF tl = canvas.Viewport.ProjectPoint(new PointF(canvasRect.Left, canvasRect.Top));
        PointF br = canvas.Viewport.ProjectPoint(new PointF(canvasRect.Right, canvasRect.Bottom));
        canvas.Invalidate(Rectangle.Ceiling(new RectangleF(
            Math.Min(tl.X, br.X) - 3f, Math.Min(tl.Y, br.Y) - 3f, Math.Abs(br.X - tl.X) + 6f, Math.Abs(br.Y - tl.Y) + 6f)));
    }

    private void SubscribeCatalog() { if (!_catalogSubscribed) { TexturePresetCatalog.CatalogChanged += OnCatalogChanged; _catalogSubscribed = true; } }
    private void UnsubscribeCatalog() { if (_catalogSubscribed) { TexturePresetCatalog.CatalogChanged -= OnCatalogChanged; _catalogSubscribed = false; } }

    private void OnCatalogChanged(string changedRoot)
    {
        if (_disposed || !string.Equals(changedRoot, Owner.Catalog.RootPath, StringComparison.OrdinalIgnoreCase)) return;
        InvalidatePresentationCache();
        RequestCanvasRedraw(expireLayout: true);
    }

    private void RequestCanvasRedraw(bool expireLayout = false)
    {
        GH_Canvas? canvas = _subscribedCanvas ?? _capturedCanvas ?? _interactionCanvas ?? global::Grasshopper.Instances.ActiveCanvas;
        if (canvas is null || canvas.IsDisposed) { if (expireLayout) ExpireLayout(); return; }
        if (canvas.InvokeRequired)
        {
            try
            {
                if (!canvas.IsHandleCreated) return;
                canvas.BeginInvoke(new Action(() =>
                {
                    if (_disposed || canvas.IsDisposed) return;
                    if (expireLayout) { InvalidatePresentationCache(); ExpireLayout(); }
                    InvalidateLocal(canvas, Bounds);
                }));
            }
            catch (Exception exception) when (exception is ObjectDisposedException or InvalidOperationException)
            {
                System.Diagnostics.Debug.WriteLine($"TexturePicker redraw skipped during canvas teardown: {exception.Message}");
            }
            return;
        }
        if (expireLayout) ExpireLayout();
        InvalidateLocal(canvas, Bounds);
    }

    private void ResetHoverState() { _hoveredIndex = -1; _hoveredGalleryButton = false; }

    private void ResetPointerState()
    {
        _pressedIndex = -1;
        _pressedGalleryButton = false;
        _dragging = false;
        _draggingScrollbar = false;
        _capturedPointer = false;
        if (_capturedCanvas is not null)
        {
            if (_cursorOverridden && !_capturedCanvas.IsDisposed) _capturedCanvas.Cursor = _previousCursor ?? Cursors.Default;
            _capturedCanvas = null;
            _previousCursor = null;
        }
        _cursorOverridden = false;
    }

    private void OnCanvasMouseLeave(object? sender, EventArgs e)
    {
        if (!_hoveredGalleryButton && _hoveredIndex < 0 && !_pressedGalleryButton) return;
        ResetHoverState();
        _pressedGalleryButton = false;
        if (sender is GH_Canvas canvas) InvalidateLocal(canvas, Bounds);
    }

    private void OnCanvasDisposed(object? sender, EventArgs e) { if (ReferenceEquals(sender, _subscribedCanvas)) DetachCanvas(clearCache: true); }

    private void OnCanvasMouseDown(object? sender, MouseEventArgs e)
    {
        if (sender is not GH_Canvas canvas) return;
        if (!_expanded || Bounds.Contains(canvas.Viewport.UnprojectPoint(new PointF(e.X, e.Y)))) return;
        _expanded = false;
        DetachCanvas();
        ExpireLayout();
        canvas.Invalidate();
    }

    private bool SelectPreset(int index, GH_Canvas sender)
    {
        bool selected = false;
        RunCatalogAction("The preset was not changed", () =>
        {
            TexturePresetCatalog.CatalogSnapshot snapshot = ReadSnapshotCached();
            if (index == snapshot.Entries.Count) { RequestImportPreset(sender); return; }
            if (index < 0 || index >= snapshot.Entries.Count) return;
            Owner.Select(snapshot.Entries[index]);
            Owner.ExpirePicker();
            selected = true;
        });
        return selected;
    }

    private void RequestImportPreset(GH_Canvas canvas)
    {
        if (_importDialogPending) return;
        _importDialogPending = true;
        int requestId = ++_importDialogRequestId;
        string failure = "The Grasshopper canvas is not ready. Expand the picker and try again.";
        try
        {
            if (!canvas.IsDisposed && canvas.IsHandleCreated)
            {
                canvas.BeginInvoke(new Action(() =>
                {
                    if (requestId != _importDialogRequestId) return;
                    _importDialogPending = false;
                    if (canvas.IsDisposed || !_expanded || !ReferenceEquals(_subscribedCanvas, canvas) || Owner.OnPingDocument() is null) return;
                    ImportPreset(canvas);
                }));
                return;
            }
        }
        catch (Exception exception) { failure = $"The import dialog could not be queued: {exception.Message}"; }
        CancelPendingImport();
        Owner.AddRuntimeMessage(GH_RuntimeMessageLevel.Error, failure);
    }

    private void CancelPendingImport() { _importDialogRequestId++; _importDialogPending = false; }

    private void ImportPreset(GH_Canvas? sender)
    {
        using var dialog = new OpenFileDialog { Title = "Import heightmap / texture image", Filter = "PNG Images (*.png)|*.png", CheckFileExists = true, Multiselect = false };
        if (dialog.ShowDialog(sender) != DialogResult.OK) return;
        RunCatalogAction("Texture import failed; the current selection was kept", () =>
        {
            TexturePresetCatalog.PresetEntry entry = Owner.Catalog.Import(File.ReadAllBytes(dialog.FileName), Path.GetFileNameWithoutExtension(dialog.FileName));
            _snapshotDirty = true;
            Owner.Select(entry);
            Owner.ExpirePicker();
            RequestCanvasRedraw();
        });
    }

    private void RemovePreset(string presetId) =>
        RunCatalogAction("The preset was not removed", () =>
        {
            TexturePresetCatalog.CatalogSnapshot snapshot = ReadSnapshotCached();
            TexturePresetCatalog.PresetEntry? entry = snapshot.Entries.FirstOrDefault(item => item.PresetId == presetId);
            if (entry is null || !string.Equals(entry.Kind, "Imported", StringComparison.Ordinal)) return;
            DialogResult answer = MessageBox.Show(
                "Remove this preset from the current user's texture library? Other Grasshopper documents may use it. Grasshopper Undo cannot restore the library asset.",
                "Remove texture preset", MessageBoxButtons.YesNo, MessageBoxIcon.Warning);
            if (answer != DialogResult.Yes) return;
            bool selected = Owner.CurrentSelection?.Value?.PresetId == entry.PresetId;
            Owner.Catalog.RemoveImported(entry.PresetId);
            _snapshotDirty = true;
            if (selected) Owner.Select(ReadSnapshotCached().Entries.First(item => item.Kind == "BuiltIn"));
            Owner.ExpirePicker();
            RequestCanvasRedraw();
        });

    private void Reorder(int from, int to) =>
        RunCatalogAction("Preset order was not changed", () =>
        {
            TexturePresetCatalog.CatalogSnapshot snapshot = ReadSnapshotCached();
            if (from < 0 || from >= snapshot.Order.Count || to < 0 || to >= snapshot.Order.Count || from == to) return;
            var order = snapshot.Order.ToList();
            string moving = order[from];
            order.RemoveAt(from);
            order.Insert(to, moving);
            Owner.Catalog.Reorder(order);
            _snapshotDirty = true;
            ExpireLayout();
            RequestCanvasRedraw();
        });

    private void RunCatalogAction(string errorPrefix, Action action)
    {
        try { action(); }
        catch (Exception exception) when (exception is IOException or UnauthorizedAccessException or InvalidDataException or InvalidOperationException or ArgumentException)
        {
            Owner.AddRuntimeMessage(GH_RuntimeMessageLevel.Error, $"{errorPrefix}: {exception.Message}");
        }
    }

    private static float DistanceSquared(PointF a, PointF b) => (a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y);

    public override bool IsPickRegion(PointF point)
    {
        if (!_expanded) return base.IsPickRegion(point);
        if (HeaderBounds.Contains(point) || PreviewBounds.Contains(point)) return true;
        if (_layoutError is null && TryGetTile(point, out _, out _)) return true;
        if (_layoutError is null && TryGetScrollbarBounds(out RectangleF scrollbarBounds, out _) && scrollbarBounds.Contains(point)) return true;
        return DistanceSquared(point, OutputGrip) <= 64f;
    }
}
