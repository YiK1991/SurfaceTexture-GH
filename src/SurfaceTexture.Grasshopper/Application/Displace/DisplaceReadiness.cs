using System;
using System.Globalization;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// One native host connection fact for an input whose mode is selected by the presence of a
/// Grasshopper source rather than by a component-owned mirrored value. Target Edge Quality
/// consumes this fact, and it can only be produced from an input's native source count, so a
/// temporary data absence can never be mistaken for an unconnected input.
/// </summary>
internal readonly struct DisplaceInputConnection
{
    private DisplaceInputConnection(bool hasSource) => HasSource = hasSource;

    internal bool HasSource { get; }

    internal static DisplaceInputConnection FromSourceCount(int sourceCount) =>
        new(sourceCount > 0);

    internal static DisplaceInputConnection From(bool hasSource) =>
        new(hasSource);
}

/// <summary>Solve-local Scope context carried into lifecycle feedback.</summary>
internal enum DisplaceScopeIntent
{
    Whole,
    Local
}

/// <summary>Solve-local Quality intent derived from the Target Edge wire connection plus current value.</summary>
internal enum DisplaceQualityIntent
{
    Auto,
    Manual,
    ManualWaiting,
    ManualInvalid
}

/// <summary>
/// The mapping capability of the current physical mapping. A non-null physical definition is evaluatable;
/// an absent definition is unavailable.
/// </summary>
internal enum DisplaceMappingCapability
{
    Evaluatable,
    Unavailable
}

/// <summary>The first current-input reason that keeps Compute blocked, in readiness order.</summary>
internal enum DisplaceComputeBlock
{
    GeometryUnavailable,
    TextureUnavailable,
    MappingUnavailable,
    TargetEdgeInvalid,
    TargetEdgeWaiting,
    HeightMissing,
    MappingTopologyChangeUnproven
}

/// <summary>
/// Viewport-only Layout status. It reuses the same IP-03 mapping capability the Compute stage
/// consumes and never materializes a displaced preview Mesh.
/// </summary>
internal sealed class DisplaceLayoutStatus
{
    internal DisplaceLayoutStatus(string target, string scope, string boundary, string texturePhase, string quality)
    {
        Target = target;
        Scope = scope;
        Boundary = boundary;
        TexturePhase = texturePhase;
        Quality = quality;
    }

    internal string Target { get; }

    internal string Scope { get; }

    internal string Boundary { get; }

    internal string TexturePhase { get; }

    internal string Quality { get; }
}

/// <summary>One solve-local readiness state carrying both Scope intent and Quality intent.</summary>
internal sealed class DisplaceReadinessState
{
    internal DisplaceReadinessState(
        DisplaceScopeIntent scope,
        DisplaceQualityIntent quality,
        DisplaceMappingCapability mapping,
        bool baseMappingValid,
        bool topologyChangeReResolvable,
        bool layoutReady,
        bool computeReady,
        DisplaceComputeBlock? block,
        double? requestedEdge,
        DisplaceLayoutStatus layout)
    {
        Scope = scope;
        Quality = quality;
        Mapping = mapping;
        BaseMappingValid = baseMappingValid;
        TopologyChangeReResolvable = topologyChangeReResolvable;
        LayoutReady = layoutReady;
        ComputeReady = computeReady;
        Block = block;
        RequestedEdge = requestedEdge;
        Layout = layout;
    }

    internal DisplaceScopeIntent Scope { get; }

    internal DisplaceQualityIntent Quality { get; }

    internal DisplaceMappingCapability Mapping { get; }

    internal bool BaseMappingValid { get; }

    internal bool TopologyChangeReResolvable { get; }

    internal bool LayoutReady { get; }

    internal bool ComputeReady { get; }

    internal DisplaceComputeBlock? Block { get; }

    /// <summary>Manual Target Edge only; Auto stays null because the W3 estimator is not run here.</summary>
    internal double? RequestedEdge { get; }

    internal DisplaceLayoutStatus Layout { get; }
}

/// <summary>Current-input facts required to derive one solve-local Displace readiness state.</summary>
internal sealed class DisplaceReadinessInputs
{
    internal GeometryItemInput? Geometry { get; set; }

    internal DisplaceInputConnection TextureConnection { get; set; }

    internal TextureSource? Texture { get; set; }

    /// <summary>
    /// The one physical mapping built from the current native period, phase, rotation, and placement inputs.
    /// It is the single typed definition consumed by the Whole entry.
    /// </summary>
    internal AutoSpatialMappingDefinition? SpatialMappingDefinition { get; set; }

    internal DisplaceInputConnection TargetEdgeConnection { get; set; }

    internal double? TargetEdge { get; set; }

    internal bool HeightPresent { get; set; }
}

/// <summary>
/// The thinnest internal orchestration helper for IP-08 W1/W2. It reads the current Geometry, the
/// IP-03 mapping route capability, the IP-05 texture source seam and the Displace-owned Height
/// control, then derives one solve-local readiness state for the current Whole component.
/// It owns no Picker catalog access, no IP-06 validity classifier, no QualityMode/Scope state and
/// no displaced preview Mesh.
/// </summary>
internal static class DisplaceReadiness
{
    internal static DisplaceReadinessState Evaluate(DisplaceReadinessInputs inputs)
    {
        ArgumentNullException.ThrowIfNull(inputs);

        var geometryAvailable = inputs.Geometry is not null;
        var textureAvailable = inputs.TextureConnection.HasSource && inputs.Texture is not null;

        var mapping = ResolveMappingCapability(inputs);
        var baseMappingValid = mapping != DisplaceMappingCapability.Unavailable;
        var topologyChangeReResolvable = mapping == DisplaceMappingCapability.Evaluatable;

        const DisplaceScopeIntent scope = DisplaceScopeIntent.Whole;

        var (quality, requestedEdge) = ResolveQuality(inputs);

        var mappingTopologyAdmitted = topologyChangeReResolvable;

        var layoutReady = geometryAvailable && textureAvailable && baseMappingValid;
        var block = FirstBlock(
            geometryAvailable,
            textureAvailable,
            baseMappingValid,
            quality,
            inputs.HeightPresent,
            mappingTopologyAdmitted);
        var computeReady = layoutReady && block is null;

        return new DisplaceReadinessState(
            scope,
            quality,
            mapping,
            baseMappingValid,
            topologyChangeReResolvable,
            layoutReady,
            computeReady,
            block,
            requestedEdge,
            new DisplaceLayoutStatus(
                FormatTarget(quality, requestedEdge),
                FormatScope(scope),
                FormatBoundary(scope),
                FormatTexturePhase(mapping),
                FormatQuality(quality)));
    }

    private static DisplaceMappingCapability ResolveMappingCapability(DisplaceReadinessInputs inputs)
    {
        return inputs.SpatialMappingDefinition is not null
            ? DisplaceMappingCapability.Evaluatable
            : DisplaceMappingCapability.Unavailable;
    }

    private static (DisplaceQualityIntent Quality, double? RequestedEdge) ResolveQuality(
        DisplaceReadinessInputs inputs)
    {
        if (!inputs.TargetEdgeConnection.HasSource)
        {
            return (DisplaceQualityIntent.Auto, null);
        }

        if (inputs.TargetEdge is not { } value)
        {
            return (DisplaceQualityIntent.ManualWaiting, null);
        }

        return double.IsFinite(value) && value > 0.0
            ? (DisplaceQualityIntent.Manual, value)
            : (DisplaceQualityIntent.ManualInvalid, null);
    }

    private static DisplaceComputeBlock? FirstBlock(
        bool geometryAvailable,
        bool textureAvailable,
        bool baseMappingValid,
        DisplaceQualityIntent quality,
        bool heightPresent,
        bool mappingTopologyAdmitted)
    {
        if (!geometryAvailable) return DisplaceComputeBlock.GeometryUnavailable;
        if (!textureAvailable) return DisplaceComputeBlock.TextureUnavailable;
        if (!baseMappingValid) return DisplaceComputeBlock.MappingUnavailable;
        if (quality == DisplaceQualityIntent.ManualInvalid) return DisplaceComputeBlock.TargetEdgeInvalid;
        if (quality == DisplaceQualityIntent.ManualWaiting) return DisplaceComputeBlock.TargetEdgeWaiting;
        if (!heightPresent) return DisplaceComputeBlock.HeightMissing;
        if (!mappingTopologyAdmitted) return DisplaceComputeBlock.MappingTopologyChangeUnproven;
        return null;
    }

    private static string FormatTarget(DisplaceQualityIntent quality, double? requestedEdge) =>
        quality switch
        {
            DisplaceQualityIntent.Auto => "Auto",
            DisplaceQualityIntent.Manual => ((double)requestedEdge!).ToString("R", CultureInfo.InvariantCulture),
            DisplaceQualityIntent.ManualWaiting => "Waiting",
            _ => "Invalid"
        };

    private static string FormatScope(DisplaceScopeIntent scope) =>
        scope switch
        {
            DisplaceScopeIntent.Whole => "Whole",
            _ => "Local"
        };

    private static string FormatBoundary(DisplaceScopeIntent scope) =>
        scope switch
        {
            DisplaceScopeIntent.Whole => "None",
            _ => "Local region"
        };

    private static string FormatTexturePhase(DisplaceMappingCapability mapping) =>
        mapping switch
        {
            DisplaceMappingCapability.Evaluatable => "Resolved",
            _ => "Unavailable"
        };

    private static string FormatQuality(DisplaceQualityIntent quality) =>
        quality switch
        {
            DisplaceQualityIntent.Auto => "Auto",
            DisplaceQualityIntent.Manual => "Manual",
            DisplaceQualityIntent.ManualWaiting => "Manual waiting",
            _ => "Manual invalid"
        };
}
