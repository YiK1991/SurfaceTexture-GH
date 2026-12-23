using System;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Solve-local inputs for the one IP-08 internal Whole Compute caller. It carries the current GH geometry
/// item, the accepted IP-05 texture source, the physical mapping, and the Displace-owned Height / field controls.
/// </summary>
internal sealed class DisplaceWholeComputeInputs
{
    internal GeometryItemInput? Geometry { get; set; }

    internal TextureSource? Texture { get; set; }

    /// <summary>
    /// The one physical mapping built by the public Surface Texture component.
    /// </summary>
    internal AutoSpatialMappingDefinition? SpatialMappingDefinition { get; set; }

    internal bool AutoTargetEdge { get; set; }

    /// <summary>Manual Target Edge; ignored when <see cref="AutoTargetEdge"/> is set.</summary>
    internal double? RequestedEdge { get; set; }

    internal double Height { get; set; }

    internal bool HeightPresent { get; set; }

    internal double Smoothing { get; set; }

    internal bool Invert { get; set; }

    internal TextureNeutral Neutral { get; set; }

    /// <summary>
    /// Internal solve-local engineering approximation allowance in millimeters (<see langword="null"/> = Auto 0.1 mm + 0.15 relative feature protection; positive finite value = Explicit absolute mode).
    /// Converted once via <see cref="Rhino.RhinoMath.UnitScale(Rhino.UnitSystem, Rhino.UnitSystem)"/> to Rhino model units; independent of Manual Target Edge.
    /// </summary>
    internal double? EngineeringAllowanceMm { get; set; }

    /// <summary>Resolved internal engineering approximation allowance in millimeters (0.1 mm when unset).</summary>
    internal double ResolvedEngineeringAllowanceMm => EngineeringAllowanceMm ?? 0.1;

    /// <summary>Optional solve-local observation callback. It is null for normal product computation.</summary>
    internal Action<WholeComputeObservation>? ObservationObserver { get; set; }
    /// <summary>Solve-local prevalidated field bound to its exact TextureSource reference (never cached across solves).</summary>
    internal (TextureSource Source, TextureField Field)? PrevalidatedTexture { get; set; }
}
