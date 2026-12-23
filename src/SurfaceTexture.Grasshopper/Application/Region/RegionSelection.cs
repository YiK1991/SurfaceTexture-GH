using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Selection mode of one paired current-solve Region operation.</summary>
internal enum RegionSelectionMode
{
    /// <summary>Neither Boundary nor Area carries data; publish no Region.</summary>
    WaitingSelection,

    /// <summary>Exactly one Boundary selection is present.</summary>
    Boundary,

    /// <summary>Exactly one Area selection is present.</summary>
    Area,

    /// <summary>The evaluated inputs cannot describe exactly one selection mode.</summary>
    InvalidInput
}

/// <summary>
/// Paired current-solve inputs for one Region operation. <see cref="PathIndices"/> + <see cref="ItemIndex"/>
/// mirror the host <c>GH_Path</c> + item index: they are pairing context only and never decide ownership or
/// the selection mode.
/// </summary>
internal readonly struct RegionSelectionInput
{
    private readonly int[] _pathIndices;

    internal RegionSelectionInput(
        IReadOnlyList<int> pathIndices,
        int itemIndex,
        int boundarySegmentCount,
        bool seedPresent,
        int areaPatchCount)
    {
        ArgumentNullException.ThrowIfNull(pathIndices);
        if (itemIndex < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(itemIndex), itemIndex, "Value cannot be negative.");
        }

        if (boundarySegmentCount < 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(boundarySegmentCount), boundarySegmentCount, "Value cannot be negative.");
        }

        if (areaPatchCount < 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(areaPatchCount), areaPatchCount, "Value cannot be negative.");
        }

        _pathIndices = new int[pathIndices.Count];
        for (var index = 0; index < _pathIndices.Length; index++)
        {
            _pathIndices[index] = pathIndices[index];
        }

        ItemIndex = itemIndex;
        BoundarySegmentCount = boundarySegmentCount;
        SeedPresent = seedPresent;
        AreaPatchCount = areaPatchCount;
    }

    internal IReadOnlyList<int> PathIndices => _pathIndices;

    internal int ItemIndex { get; }

    internal int BoundarySegmentCount { get; }

    internal bool SeedPresent { get; }

    internal int AreaPatchCount { get; }

    internal bool HasBoundaryData => BoundarySegmentCount > 0;

    internal bool HasAreaData => AreaPatchCount > 0;
}

/// <summary>Pure Selection-mode evaluation for one paired current-solve Region operation.</summary>
internal static class RegionSelectionModeValidator
{
    internal static RegionSelectionMode Evaluate(RegionSelectionInput input)
    {
        if (input.HasBoundaryData && input.HasAreaData)
        {
            return RegionSelectionMode.InvalidInput;
        }

        if (input.SeedPresent && !input.HasBoundaryData)
        {
            return RegionSelectionMode.InvalidInput;
        }

        if (!input.HasBoundaryData && !input.HasAreaData)
        {
            return RegionSelectionMode.WaitingSelection;
        }

        return input.HasBoundaryData ? RegionSelectionMode.Boundary : RegionSelectionMode.Area;
    }
}
