using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text.Json;
using System.Threading;
using Hjg.Pngcs;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

internal sealed class TexturePresetCatalog
{
    internal const string BuiltinRibsId = "builtin.ribs";
    private const string BuiltinResourcePrefix = "SurfaceTexture.Grasshopper.Assets.Textures.";

    private readonly record struct BuiltinDefinition(string PresetId, string DisplayName, string ResourceName);

    private static readonly BuiltinDefinition[] BuiltinDefinitions =
    {
        new(BuiltinRibsId, "Ribs", BuiltinResourcePrefix + "Ribs.png"),
        new("builtin.knurl_diamond", "Diamond Knurl", BuiltinResourcePrefix + "DiamondKnurl.png"),
        new("builtin.carbon_weave", "Carbon Weave", BuiltinResourcePrefix + "CarbonWeave.png"),
        new("builtin.leather_grain", "Leather Grain", BuiltinResourcePrefix + "LeatherGrain.png"),
        new("builtin.wave_ripple", "Wave Ripple", BuiltinResourcePrefix + "WaveRipple.png"),
        new("builtin.bark_wood", "Bark Wood", BuiltinResourcePrefix + "BarkWood.png"),
        new("builtin.hexagon", "Hexagon", BuiltinResourcePrefix + "Hexagon.png"),
        new("builtin.dimples", "Dimples", BuiltinResourcePrefix + "Dimples.png"),
        new("builtin.isogrid", "Isogrid", BuiltinResourcePrefix + "Isogrid.png"),
        new("builtin.brick", "Brick", BuiltinResourcePrefix + "Brick.png"),
        new("builtin.voronoi", "Voronoi", BuiltinResourcePrefix + "Voronoi.png"),
        new("builtin.cross_grid", "Cross Grid", BuiltinResourcePrefix + "CrossGrid.png"),
    };

    private static readonly Dictionary<string, BuiltinDefinition> BuiltinsById =
        BuiltinDefinitions.ToDictionary(item => item.PresetId, StringComparer.Ordinal);

    private static readonly Lazy<CatalogSnapshot> CachedDefaultSnapshot = new(BuildDefaultSnapshot);

    internal static IReadOnlyList<string> BuiltinIds { get; } =
        Array.AsReadOnly(BuiltinDefinitions.Select(item => item.PresetId).ToArray());

    internal static bool IsBuiltinId(string? presetId) =>
        presetId is not null && BuiltinsById.ContainsKey(presetId);

    private static readonly JsonSerializerOptions JsonOptions = new() { PropertyNamingPolicy = JsonNamingPolicy.CamelCase, WriteIndented = true };
    private static readonly ConcurrentDictionary<string, StampState> RootStamps = new(StringComparer.OrdinalIgnoreCase);

    internal static event Action<string>? CatalogChanged;

    private readonly string _root;
    private readonly string _catalogPath;
    private readonly StampState _stampState;

    internal TexturePresetCatalog(string absoluteRoot)
    {
        if (string.IsNullOrWhiteSpace(absoluteRoot) || !Path.IsPathFullyQualified(absoluteRoot))
            throw new ArgumentException("The preset catalog root must be an absolute path.", nameof(absoluteRoot));
        _root = Path.GetFullPath(absoluteRoot);
        _catalogPath = Path.Combine(_root, "catalog.json");
        _stampState = RootStamps.GetOrAdd(_root, static _ => new StampState());
    }

    internal string RootPath => _root;
    internal long ChangeStamp => _stampState.ReadStamp(_catalogPath);

    internal static TexturePresetCatalog ForCurrentUser()
    {
        string? profile = Rhino.ApplicationSettings.FileSettings.LocalProfileDataFolder;
        if (string.IsNullOrWhiteSpace(profile) || !Path.IsPathFullyQualified(profile))
            throw new InvalidOperationException("Rhino did not provide an absolute local profile data folder.");
        return new TexturePresetCatalog(Path.Combine(profile, "SurfaceTexture", "Presets"));
    }

    internal CatalogSnapshot Read()
    {
        FileStream stream;
        try { stream = new FileStream(_catalogPath, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete); }
        catch (Exception exception) when (exception is FileNotFoundException or DirectoryNotFoundException) { return CreateDefaultSnapshot(); }

        using (stream)
        {
            Manifest manifest;
            try
            {
                manifest = JsonSerializer.Deserialize<Manifest>(stream, JsonOptions)
                    ?? throw new InvalidDataException("Preset catalog JSON must contain an object.");
            }
            catch (JsonException exception) { throw new InvalidDataException("Preset catalog JSON is invalid.", exception); }
            return ValidateAndMerge(manifest);
        }
    }

    internal PresetEntry ResolvePersistedSelection(string persistedPresetId, string persistedContentIdentity)
    {
        if (string.IsNullOrWhiteSpace(persistedPresetId) || string.IsNullOrWhiteSpace(persistedContentIdentity))
            throw new InvalidDataException("Persisted preset ID and content identity must both be present.");

        CatalogSnapshot snapshot = Read();
        PresetEntry? existingId = snapshot.Entries.FirstOrDefault(entry => string.Equals(entry.PresetId, persistedPresetId, StringComparison.Ordinal));
        PresetEntry resolved;
        if (existingId is not null)
        {
            if (!string.Equals(existingId.ContentIdentity, persistedContentIdentity, StringComparison.Ordinal))
                throw new InvalidDataException("The persisted preset identity no longer matches its current ID.");
            resolved = existingId;
        }
        else
        {
            PresetEntry[] matches = snapshot.Entries
                .Where(entry => string.Equals(entry.ContentIdentity, persistedContentIdentity, StringComparison.Ordinal))
                .Take(2)
                .ToArray();
            if (matches.Length != 1)
                throw new InvalidDataException("The persisted preset identity does not resolve to exactly one current preset.");
            resolved = matches[0];
        }

        _ = ReadSource(resolved);
        return resolved;
    }

    internal void Initialize()
    {
        EnsureInitialized();
        _ = Read();
    }

    internal PresetEntry Import(byte[] png, string displayName)
    {
        ArgumentNullException.ThrowIfNull(png);
        if (string.IsNullOrWhiteSpace(displayName))
            throw new ArgumentException("Preset display name must not be empty.", nameof(displayName));

        byte[] ownedPng = PngTextureDecoder.HasPngSignature(png)
            ? (byte[])png.Clone()
            : PngTextureDecoder.EncodeCanonicalGray16Png(PngTextureDecoder.Decode(png));
        var (field, identity) = TextureContentIdentity.DecodeAndIdentify(ownedPng);

        Directory.CreateDirectory(_root);
        using FileStream writerLock = AcquireWriterLock();
        CatalogSnapshot latest = Read();
        PresetEntry? duplicate = latest.FindDuplicate(identity);
        if (duplicate is not null) return duplicate;

        string presetId = Guid.NewGuid().ToString("N");
        string assetLocator = $"assets/{presetId}.png";
        string thumbnailLocator = $"thumbnails/{presetId}.png";
        var importedEntry = new PresetEntry(presetId, "Imported", displayName, assetLocator, identity, field.Width, field.Height);
        var ownedFiles = new List<string>();
        try
        {
            Directory.CreateDirectory(Path.Combine(_root, "assets"));
            string assetTempPath = CreateTempPath("asset");
            WriteOwnedFile(assetTempPath, ownedPng, ownedFiles);
            MoveOwnedFile(assetTempPath, Path.Combine(_root, assetLocator.Replace('/', Path.DirectorySeparatorChar)), ownedFiles);

            Directory.CreateDirectory(Path.Combine(_root, "thumbnails"));
            string thumbnailTempPath = CreateTempPath("thumbnail");
            WriteOwnedFile(thumbnailTempPath, CreateThumbnailPng(field), ownedFiles);
            MoveOwnedFile(thumbnailTempPath, Path.Combine(_root, thumbnailLocator.Replace('/', Path.DirectorySeparatorChar)), ownedFiles);

            CommitCatalog(new CatalogSnapshot(latest.Entries.Append(importedEntry).ToArray(), latest.Order.Append(presetId).ToArray()));
            ownedFiles.Clear();
            return importedEntry;
        }
        catch { CleanupOwnedFiles(ownedFiles); throw; }
    }

    internal void Reorder(IReadOnlyList<string> order)
    {
        ArgumentNullException.ThrowIfNull(order);
        string[] requestedOrder = order.ToArray();

        Directory.CreateDirectory(_root);
        using FileStream writerLock = AcquireWriterLock();
        CatalogSnapshot latest = Read();
        var entriesById = latest.Entries.ToDictionary(entry => entry.PresetId, StringComparer.Ordinal);
        if (requestedOrder.Length != entriesById.Count
            || requestedOrder.Any(id => id is null || !entriesById.ContainsKey(id))
            || requestedOrder.Distinct(StringComparer.Ordinal).Count() != requestedOrder.Length)
            throw new ArgumentException("Preset order must contain each current preset ID exactly once.", nameof(order));

        CommitCatalog(new CatalogSnapshot(requestedOrder.Select(id => entriesById[id]).ToArray(), requestedOrder));
    }

    internal void RemoveImported(string presetId)
    {
        if (IsBuiltinId(presetId))
            throw new InvalidOperationException("Packaged built-in presets cannot be removed.");
        if (!IsCanonicalGuid(presetId))
            throw new ArgumentException("Imported preset ID must be a canonical lowercase GUID.", nameof(presetId));

        Directory.CreateDirectory(_root);
        using FileStream writerLock = AcquireWriterLock();
        CatalogSnapshot latest = Read();
        PresetEntry? removed = latest.Entries.FirstOrDefault(entry =>
            string.Equals(entry.PresetId, presetId, StringComparison.Ordinal)
            && string.Equals(entry.Kind, "Imported", StringComparison.Ordinal));
        if (removed is null)
            throw new KeyNotFoundException($"Imported preset '{presetId}' is not present in the current catalog.");

        CommitCatalog(new CatalogSnapshot(
            latest.Entries.Where(entry => !string.Equals(entry.PresetId, presetId, StringComparison.Ordinal)).ToArray(),
            latest.Order.Where(id => !string.Equals(id, presetId, StringComparison.Ordinal)).ToArray()));

        TryDeleteUnreferencedFile(Path.Combine(_root, removed.AssetLocator!.Replace('/', Path.DirectorySeparatorChar)));
        TryDeleteUnreferencedFile(Path.Combine(_root, "thumbnails", $"{presetId}.png"));
    }

    internal byte[] ReadSource(PresetEntry observedEntry) => ReadSourceData(observedEntry).Bytes;

    internal byte[] ReadThumbnail(PresetEntry observedEntry)
    {
        ArgumentNullException.ThrowIfNull(observedEntry);
        if (string.Equals(observedEntry.Kind, "BuiltIn", StringComparison.Ordinal))
            return ReadBuiltinPng(observedEntry.PresetId);
        if (!string.Equals(observedEntry.Kind, "Imported", StringComparison.Ordinal)
            || !IsCanonicalGuid(observedEntry.PresetId)
            || !IsManagedLocator(observedEntry.AssetLocator, observedEntry.PresetId))
            throw new InvalidDataException("The imported preset identity or asset locator is invalid.");

        (int expectedWidth, int expectedHeight) = GetThumbnailDimensions(observedEntry.Width, observedEntry.Height);
        string thumbnailDirectory = Path.Combine(_root, "thumbnails");
        string thumbnailPath = Path.Combine(thumbnailDirectory, $"{observedEntry.PresetId}.png");
        try
        {
            byte[] existingPng = File.ReadAllBytes(thumbnailPath);
            TextureField existingField = PngTextureDecoder.Decode(existingPng);
            if (existingField.Width == expectedWidth && existingField.Height == expectedHeight) return existingPng;
        }
        catch (Exception exception) when (exception is FileNotFoundException or DirectoryNotFoundException or InvalidDataException)
        {
            Debug.WriteLine($"Preset thumbnail read failed for '{thumbnailPath}': {exception.Message}");
        }

        using FileStream writerLock = AcquireWriterLock();
        TextureField sourceField = ReadSourceData(observedEntry).Field;
        Directory.CreateDirectory(thumbnailDirectory);
        byte[] rebuiltPng = CreateThumbnailPng(sourceField);
        var ownedFiles = new List<string>();
        try
        {
            string tempPath = CreateTempPath("thumbnail");
            WriteOwnedFile(tempPath, rebuiltPng, ownedFiles);
            File.Move(tempPath, thumbnailPath, overwrite: true);
            ownedFiles.Clear();
            return rebuiltPng;
        }
        catch { CleanupOwnedFiles(ownedFiles); throw; }
    }

    private (byte[] Bytes, TextureField Field) ReadSourceData(PresetEntry observedEntry)
    {
        ArgumentNullException.ThrowIfNull(observedEntry);
        byte[] bytes;
        if (string.Equals(observedEntry.Kind, "BuiltIn", StringComparison.Ordinal))
        {
            if (!IsBuiltinId(observedEntry.PresetId))
                throw new InvalidDataException("The built-in preset identity is invalid.");
            bytes = ReadBuiltinPng(observedEntry.PresetId);
        }
        else if (string.Equals(observedEntry.Kind, "Imported", StringComparison.Ordinal))
        {
            if (!IsCanonicalGuid(observedEntry.PresetId) || !IsManagedLocator(observedEntry.AssetLocator, observedEntry.PresetId))
                throw new InvalidDataException("The imported preset asset locator is invalid.");
            bytes = File.ReadAllBytes(Path.Combine(_root, observedEntry.AssetLocator!.Replace('/', Path.DirectorySeparatorChar)));
        }
        else
        {
            throw new InvalidDataException("The preset kind is invalid.");
        }

        var (field, identity) = TextureContentIdentity.DecodeAndIdentify(bytes);
        if (!string.Equals(identity, observedEntry.ContentIdentity, StringComparison.Ordinal)
            || field.Width != observedEntry.Width
            || field.Height != observedEntry.Height)
            throw new InvalidDataException("The preset source does not match its observed content identity and dimensions.");

        if (string.Equals(observedEntry.Kind, "Imported", StringComparison.Ordinal))
        {
            PresetEntry? currentEntry = Read().Entries.FirstOrDefault(entry => string.Equals(entry.PresetId, observedEntry.PresetId, StringComparison.Ordinal));
            if (currentEntry is null
                || !string.Equals(currentEntry.Kind, observedEntry.Kind, StringComparison.Ordinal)
                || !string.Equals(currentEntry.ContentIdentity, observedEntry.ContentIdentity, StringComparison.Ordinal)
                || !string.Equals(currentEntry.AssetLocator, observedEntry.AssetLocator, StringComparison.Ordinal))
                throw new InvalidDataException("The imported preset changed while its source was being read.");
        }

        return (bytes, field);
    }

    internal static byte[] ReadBuiltinPng(string presetId)
    {
        if (presetId is null || !BuiltinsById.TryGetValue(presetId, out BuiltinDefinition definition))
            throw new KeyNotFoundException($"No packaged texture preset exists for '{presetId}'.");
        using Stream resource = Assembly.GetExecutingAssembly().GetManifestResourceStream(definition.ResourceName)
            ?? throw new InvalidOperationException($"The packaged resource '{definition.ResourceName}' is unavailable.");
        using var output = new MemoryStream();
        resource.CopyTo(output);
        return output.ToArray();
    }

    private void EnsureInitialized()
    {
        if (File.Exists(_catalogPath)) return;
        Directory.CreateDirectory(_root);
        using FileStream writerLock = AcquireWriterLock();
        if (File.Exists(_catalogPath)) return;

        string tempPath = Path.Combine(_root, $"catalog.{Guid.NewGuid():N}.tmp");
        try
        {
            var initial = new Manifest { Imported = new List<ManifestEntry>(), Order = BuiltinIds.ToList() };
            using (var stream = new FileStream(tempPath, FileMode.CreateNew, FileAccess.Write, FileShare.None))
            {
                JsonSerializer.Serialize(stream, initial, JsonOptions);
                stream.Flush(flushToDisk: true);
            }
            File.Move(tempPath, _catalogPath);
            NotifyCatalogMutated();
        }
        finally { if (File.Exists(tempPath)) File.Delete(tempPath); }
    }

    private FileStream AcquireWriterLock()
    {
        try { return new FileStream(Path.Combine(_root, ".catalog.lock"), FileMode.OpenOrCreate, FileAccess.ReadWrite, FileShare.None); }
        catch (IOException exception) { throw new IOException("The preset catalog is busy; the writer mutation could not acquire its lock.", exception); }
    }

    private static CatalogSnapshot ValidateAndMerge(Manifest manifest)
    {
        if (manifest.Imported is null || manifest.Order is null)
            throw new InvalidDataException("Preset catalog must contain imported entries and order arrays.");

        var imported = new Dictionary<string, PresetEntry>(StringComparer.Ordinal);
        foreach (ManifestEntry? item in manifest.Imported)
        {
            if (item is null || string.IsNullOrWhiteSpace(item.PresetId) || !IsCanonicalGuid(item.PresetId)
                || !string.Equals(item.Kind, "Imported", StringComparison.Ordinal) || string.IsNullOrWhiteSpace(item.DisplayName)
                || !IsManagedLocator(item.AssetLocator, item.PresetId) || !IsSha256(item.ContentIdentity)
                || item.Width <= 0 || item.Height <= 0 || IsBuiltinId(item.PresetId)
                || !imported.TryAdd(item.PresetId, new PresetEntry(item.PresetId, "Imported", item.DisplayName, item.AssetLocator!, item.ContentIdentity!, item.Width, item.Height)))
                throw new InvalidDataException("Preset catalog contains an invalid or duplicate imported entry.");
        }

        CatalogSnapshot defaults = CreateDefaultSnapshot();
        var entries = new Dictionary<string, PresetEntry>(StringComparer.Ordinal);
        foreach (PresetEntry builtin in defaults.Entries) entries.Add(builtin.PresetId, builtin);
        foreach (KeyValuePair<string, PresetEntry> item in imported) entries.Add(item.Key, item.Value);

        if (manifest.Order.Any(id => id is null || !entries.ContainsKey(id))
            || manifest.Order.Distinct(StringComparer.Ordinal).Count() != manifest.Order.Count
            || !manifest.Order.Contains(BuiltinRibsId, StringComparer.Ordinal)
            || imported.Keys.Any(id => !manifest.Order.Contains(id, StringComparer.Ordinal)))
            throw new InvalidDataException("Preset catalog order must contain each current preset exactly once.");

        var resolvedOrder = new List<string>(entries.Count);
        resolvedOrder.AddRange(manifest.Order);
        foreach (string builtinId in BuiltinIds)
        {
            if (!resolvedOrder.Contains(builtinId, StringComparer.Ordinal))
                resolvedOrder.Add(builtinId);
        }

        return new CatalogSnapshot(resolvedOrder.Select(id => entries[id]).ToArray(), resolvedOrder.ToArray());
    }

    private static CatalogSnapshot CreateDefaultSnapshot() => CachedDefaultSnapshot.Value;

    private static CatalogSnapshot BuildDefaultSnapshot()
    {
        var entries = new PresetEntry[BuiltinDefinitions.Length];
        var order = new string[BuiltinDefinitions.Length];
        for (int i = 0; i < BuiltinDefinitions.Length; i++)
        {
            BuiltinDefinition def = BuiltinDefinitions[i];
            var (field, identity) = TextureContentIdentity.DecodeAndIdentify(ReadBuiltinPng(def.PresetId));
            entries[i] = new PresetEntry(def.PresetId, "BuiltIn", def.DisplayName, def.ResourceName, identity, field.Width, field.Height);
            order[i] = def.PresetId;
        }
        return new CatalogSnapshot(entries, order);
    }

    private string CreateTempPath(string purpose) => Path.Combine(_root, $"import-{purpose}-{Guid.NewGuid():N}.tmp");

    private void CommitCatalog(CatalogSnapshot snapshot)
    {
        var manifest = new Manifest
        {
            Imported = snapshot.Entries
                .Where(entry => string.Equals(entry.Kind, "Imported", StringComparison.Ordinal))
                .Select(entry => new ManifestEntry
                {
                    PresetId = entry.PresetId, Kind = entry.Kind, DisplayName = entry.DisplayName,
                    AssetLocator = entry.AssetLocator, ContentIdentity = entry.ContentIdentity,
                    Width = entry.Width, Height = entry.Height,
                })
                .ToList(),
            Order = snapshot.Order.ToList(),
        };

        var ownedFiles = new List<string>();
        try
        {
            string tempPath = CreateTempPath("catalog");
            WriteOwnedFile(tempPath, JsonSerializer.SerializeToUtf8Bytes(manifest, JsonOptions), ownedFiles);
            File.Move(tempPath, _catalogPath, overwrite: true);
            ownedFiles.Clear();
            NotifyCatalogMutated();
        }
        catch { CleanupOwnedFiles(ownedFiles); throw; }
    }

    private void NotifyCatalogMutated()
    {
        _stampState.IncrementForWrite(_catalogPath);
        CatalogChanged?.Invoke(_root);
    }

    private static void WriteOwnedFile(string path, byte[] contents, List<string> ownedFiles)
    {
        using var stream = new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None);
        ownedFiles.Add(path);
        stream.Write(contents, 0, contents.Length);
        stream.Flush(flushToDisk: true);
    }

    private static void MoveOwnedFile(string sourcePath, string destinationPath, List<string> ownedFiles)
    {
        File.Move(sourcePath, destinationPath);
        ownedFiles.Remove(sourcePath);
        ownedFiles.Add(destinationPath);
    }

    private static void CleanupOwnedFiles(List<string> ownedFiles)
    {
        for (int index = ownedFiles.Count - 1; index >= 0; index--)
        {
            try { File.Delete(ownedFiles[index]); }
            catch (Exception exception) when (exception is IOException or UnauthorizedAccessException)
            {
                Debug.WriteLine($"Preset owned file cleanup failed for '{ownedFiles[index]}': {exception.Message}");
            }
        }
    }

    private static void TryDeleteUnreferencedFile(string path)
    {
        try { File.Delete(path); }
        catch (Exception exception) when (exception is IOException or UnauthorizedAccessException)
        {
            Debug.WriteLine($"Preset unreferenced file cleanup failed for '{path}': {exception.Message}");
        }
    }

    private static byte[] CreateThumbnailPng(TextureField field)
    {
        (int width, int height) = GetThumbnailDimensions(field.Width, field.Height);
        var imageInfo = new ImageInfo(width, height, 8, false, true, false);
        using var output = new MemoryStream();
        var writer = new PngWriter(output, imageInfo);
        for (int y = 0; y < height; y++)
        {
            var row = new int[width];
            for (int x = 0; x < width; x++)
            {
                double sample = field.SampleRepeat((x + 0.5) / width, (y + 0.5) / height);
                row[x] = (int)Math.Round(sample * byte.MaxValue, MidpointRounding.AwayFromZero);
            }
            writer.WriteRow(row);
        }
        writer.End();
        return output.ToArray();
    }

    private static (int Width, int Height) GetThumbnailDimensions(int sourceWidth, int sourceHeight)
    {
        if (sourceWidth <= 0 || sourceHeight <= 0)
            throw new InvalidDataException("Preset source dimensions must be positive.");
        double scale = Math.Min(1.0, 64.0 / Math.Max(sourceWidth, sourceHeight));
        return (Math.Max(1, (int)Math.Round(sourceWidth * scale, MidpointRounding.AwayFromZero)),
                Math.Max(1, (int)Math.Round(sourceHeight * scale, MidpointRounding.AwayFromZero)));
    }

    private static bool IsCanonicalGuid(string presetId) =>
        Guid.TryParseExact(presetId, "N", out _) && string.Equals(presetId, presetId.ToLowerInvariant(), StringComparison.Ordinal);

    private static bool IsManagedLocator(string? locator, string presetId) =>
        !string.IsNullOrWhiteSpace(locator) && !locator.Contains('\\') && !Path.IsPathRooted(locator)
        && string.Equals(locator, $"assets/{presetId}.png", StringComparison.Ordinal);

    private static bool IsSha256(string? identity) =>
        identity is not null && identity.Length == 64
        && identity.All(character => (character >= '0' && character <= '9') || (character >= 'A' && character <= 'F'));

    private sealed class StampState
    {
        private readonly object _gate = new();
        private long _stamp = 1;
        private bool _hasObservedFile;
        private bool _lastExists;
        private long _lastWriteTicks;
        private long _lastLength;

        internal long ReadStamp(string catalogPath)
        {
            (bool exists, long ticks, long length) = ProbeFile(catalogPath);
            lock (_gate)
            {
                if (!_hasObservedFile) { _hasObservedFile = true; _lastExists = exists; _lastWriteTicks = ticks; _lastLength = length; }
                else if (_lastExists != exists || _lastWriteTicks != ticks || _lastLength != length)
                {
                    _lastExists = exists; _lastWriteTicks = ticks; _lastLength = length;
                    Interlocked.Increment(ref _stamp);
                }
                return Volatile.Read(ref _stamp);
            }
        }

        internal long IncrementForWrite(string catalogPath)
        {
            (bool exists, long ticks, long length) = ProbeFile(catalogPath);
            lock (_gate)
            {
                _hasObservedFile = true; _lastExists = exists; _lastWriteTicks = ticks; _lastLength = length;
                return Interlocked.Increment(ref _stamp);
            }
        }

        private static (bool Exists, long WriteTicks, long Length) ProbeFile(string path)
        {
            try { var info = new FileInfo(path); return info.Exists ? (true, info.LastWriteTimeUtc.Ticks, info.Length) : (false, 0L, 0L); }
            catch (Exception exception) when (exception is IOException or UnauthorizedAccessException) { return (false, 0L, 0L); }
        }
    }

    internal sealed record PresetEntry(string PresetId, string Kind, string DisplayName, string? AssetLocator, string ContentIdentity, int Width, int Height);

    internal sealed record CatalogSnapshot(IReadOnlyList<PresetEntry> Entries, IReadOnlyList<string> Order)
    {
        internal PresetEntry? FindDuplicate(string contentIdentity) =>
            Entries.FirstOrDefault(entry => string.Equals(entry.Kind, "BuiltIn", StringComparison.Ordinal) && string.Equals(entry.ContentIdentity, contentIdentity, StringComparison.Ordinal))
            ?? Entries.FirstOrDefault(entry => string.Equals(entry.Kind, "Imported", StringComparison.Ordinal) && string.Equals(entry.ContentIdentity, contentIdentity, StringComparison.Ordinal));
    }

    private sealed class Manifest { public List<ManifestEntry>? Imported { get; set; } public List<string>? Order { get; set; } }

    private sealed class ManifestEntry
    {
        public string? PresetId { get; set; }
        public string? Kind { get; set; }
        public string? DisplayName { get; set; }
        public string? AssetLocator { get; set; }
        public string? ContentIdentity { get; set; }
        public int Width { get; set; }
        public int Height { get; set; }
    }
}
