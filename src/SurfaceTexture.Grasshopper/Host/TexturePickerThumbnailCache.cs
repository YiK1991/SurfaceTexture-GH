using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;

namespace SurfaceTexture.Grasshopper.Host;

internal readonly record struct ThumbnailCacheKey(string PresetId, string ContentIdentity, int TargetPixelSize);

/// <summary>Bounded per-picker disposable cache of scaled UI thumbnail bitmaps (synchronized for cache mutations; returned Bitmaps are owned by the UI paint thread).</summary>
internal sealed class TexturePickerThumbnailCache : IDisposable
{
    internal const int MaxEntries = 128;

    private readonly object _sync = new();
    private readonly Dictionary<ThumbnailCacheKey, (Bitmap Bitmap, LinkedListNode<ThumbnailCacheKey> Node)> _entries = new();
    private readonly LinkedList<ThumbnailCacheKey> _lru = new();
    private bool _disposed;

    internal int Count { get { lock (_sync) return _entries.Count; } }
    internal bool IsDisposed { get { lock (_sync) return _disposed; } }

    internal static RectangleF FitAspectPreservingBounds(RectangleF targetBounds, int sourceWidth, int sourceHeight)
    {
        if (targetBounds.Width <= 0f || targetBounds.Height <= 0f || sourceWidth <= 0 || sourceHeight <= 0)
            return targetBounds;

        float scale = Math.Min(targetBounds.Width / sourceWidth, targetBounds.Height / sourceHeight);
        float drawWidth = sourceWidth * scale;
        float drawHeight = sourceHeight * scale;
        float x = targetBounds.X + (targetBounds.Width - drawWidth) * 0.5f;
        float y = targetBounds.Y + (targetBounds.Height - drawHeight) * 0.5f;
        return new RectangleF(x, y, drawWidth, drawHeight);
    }

    internal Bitmap GetOrCreate(ThumbnailCacheKey key, Func<byte[]> readPngBytes)
    {
        lock (_sync)
        {
            ObjectDisposedException.ThrowIf(_disposed, this);
            if (_entries.TryGetValue(key, out var cached))
            {
                _lru.Remove(cached.Node);
                _lru.AddLast(cached.Node);
                return cached.Bitmap;
            }
        }

        Bitmap created = DecodeScaledBitmap(readPngBytes(), key.TargetPixelSize);
        lock (_sync)
        {
            if (_disposed) { created.Dispose(); throw new ObjectDisposedException(nameof(TexturePickerThumbnailCache)); }
            if (_entries.TryGetValue(key, out var existing))
            {
                created.Dispose();
                _lru.Remove(existing.Node);
                _lru.AddLast(existing.Node);
                return existing.Bitmap;
            }
            while (_entries.Count >= MaxEntries && _lru.First is not null)
            {
                ThumbnailCacheKey oldest = _lru.First.Value;
                _lru.RemoveFirst();
                if (_entries.Remove(oldest, out var evicted)) evicted.Bitmap.Dispose();
            }
            _entries.Add(key, (created, _lru.AddLast(key)));
            return created;
        }
    }

    internal void WarmUp(IEnumerable<(ThumbnailCacheKey Key, Func<byte[]> ReadBytes)> items)
    {
        if (IsDisposed) return;
        foreach ((ThumbnailCacheKey key, Func<byte[]> readBytes) in items)
        {
            if (IsDisposed) return;
            try { GetOrCreate(key, readBytes); }
            catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or InvalidDataException or InvalidOperationException or ArgumentException)
            {
                System.Diagnostics.Debug.WriteLine($"TexturePicker thumbnail warmup skipped for '{key.PresetId}': {ex.Message}");
            }
        }
    }

    internal void PruneToKeys(IReadOnlySet<(string PresetId, string ContentIdentity)> activeKeys)
    {
        lock (_sync)
        {
            if (_disposed || _entries.Count == 0) return;
            ThumbnailCacheKey[] stale = _entries.Keys
                .Where(key => !activeKeys.Contains((key.PresetId, key.ContentIdentity)))
                .ToArray();
            foreach (ThumbnailCacheKey key in stale)
            {
                if (_entries.Remove(key, out var removed))
                {
                    _lru.Remove(removed.Node);
                    removed.Bitmap.Dispose();
                }
            }
        }
    }

    internal void Clear()
    {
        lock (_sync)
        {
            foreach (var entry in _entries.Values) entry.Bitmap.Dispose();
            _entries.Clear();
            _lru.Clear();
        }
    }

    public void Dispose()
    {
        lock (_sync)
        {
            if (_disposed) return;
            _disposed = true;
            foreach (var entry in _entries.Values) entry.Bitmap.Dispose();
            _entries.Clear();
            _lru.Clear();
        }
    }

    private static Bitmap DecodeScaledBitmap(byte[] png, int targetPixelSize)
    {
        using var stream = new MemoryStream(png, writable: false);
        using var loaded = Image.FromStream(stream);
        RectangleF fitted = FitAspectPreservingBounds(new RectangleF(0f, 0f, targetPixelSize, targetPixelSize), loaded.Width, loaded.Height);
        int targetWidth = Math.Max(1, (int)Math.Round(fitted.Width));
        int targetHeight = Math.Max(1, (int)Math.Round(fitted.Height));
        if (loaded.Width <= targetWidth && loaded.Height <= targetHeight) return new Bitmap(loaded);

        var bitmap = new Bitmap(targetWidth, targetHeight, PixelFormat.Format32bppArgb);
        try
        {
            using Graphics graphics = Graphics.FromImage(bitmap);
            graphics.CompositingMode = CompositingMode.SourceCopy;
            graphics.CompositingQuality = CompositingQuality.HighQuality;
            graphics.InterpolationMode = InterpolationMode.HighQualityBicubic;
            graphics.PixelOffsetMode = PixelOffsetMode.HighQuality;
            graphics.SmoothingMode = SmoothingMode.HighQuality;
            using var attributes = new ImageAttributes();
            attributes.SetWrapMode(WrapMode.TileFlipXY);
            graphics.DrawImage(loaded, new Rectangle(0, 0, targetWidth, targetHeight), 0, 0, loaded.Width, loaded.Height, GraphicsUnit.Pixel, attributes);
            return bitmap;
        }
        catch
        {
            bitmap.Dispose();
            throw;
        }
    }
}
