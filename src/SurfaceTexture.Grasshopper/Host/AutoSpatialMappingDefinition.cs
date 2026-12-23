using System;
using SurfaceTexture.Grasshopper.Core;
using Rhino.Geometry;

namespace SurfaceTexture.Grasshopper.Host;

/// <summary>
/// The typed physical multi-sample mapping carrier: document-length tile periods, one rotation in radians,
/// dimensionless tile-cycle offsets, and a Rhino placement plane. The plane controls the world origin and
/// orientation of the complete mapping. Degrees are converted to radians exactly once by its GH intake.
/// </summary>
internal sealed class AutoSpatialMappingDefinition
{
    internal AutoSpatialMappingDefinition(
        double periodU,
        double periodV,
        double rotationRadians,
        double offsetU,
        double offsetV)
        : this(periodU, periodV, rotationRadians, offsetU, offsetV, Plane.WorldXY)
    {
    }

    internal AutoSpatialMappingDefinition(
        double periodU,
        double periodV,
        double rotationRadians,
        double offsetU,
        double offsetV,
        Plane frame)
    {
        if (!frame.IsValid)
        {
            throw new ArgumentException("Placement Plane must be valid.", nameof(frame));
        }

        Placement = new SpatialProjectionPlacement(
            periodU,
            periodV,
            rotationRadians,
            offsetU,
            offsetV,
            frame.Origin.X,
            frame.Origin.Y,
            frame.Origin.Z,
            frame.XAxis.X,
            frame.XAxis.Y,
            frame.XAxis.Z,
            frame.YAxis.X,
            frame.YAxis.Y,
            frame.YAxis.Z,
            frame.ZAxis.X,
            frame.ZAxis.Y,
            frame.ZAxis.Z);
    }

    internal SpatialProjectionPlacement Placement { get; }

    internal double PeriodU => Placement.PeriodU;

    internal double PeriodV => Placement.PeriodV;

    internal double RotationRadians => Placement.RotationRadians;

    internal double OffsetU => Placement.OffsetU;

    internal double OffsetV => Placement.OffsetV;

    /// <summary>The frozen projection phases and weights for one undistorted source point and normal.</summary>
    internal bool TryProject(
        double px,
        double py,
        double pz,
        double nx,
        double ny,
        double nz,
        out SpatialProjectionCoordinates coordinates) =>
        SpatialProjection.TryProject(Placement, px, py, pz, nx, ny, nz, out coordinates);
}
