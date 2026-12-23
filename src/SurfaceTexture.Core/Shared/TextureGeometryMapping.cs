using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Pure physical-to-tile and tile-to-physical mapping shared by Core/Application consumers.</summary>
internal static class TextureGeometryMapping
{
    internal static (double U, double V) PhysicalToTile(
        SpatialProjectionPlacement placement,
        double x,
        double y)
    {
        double cosine = Math.Cos(placement.RotationRadians);
        double sine = Math.Sin(placement.RotationRadians);
        double rotatedA = (cosine * x) + (sine * y);
        double rotatedB = (-sine * x) + (cosine * y);
        return (
            (rotatedA / placement.PeriodU) + placement.OffsetU,
            (rotatedB / placement.PeriodV) + placement.OffsetV);
    }

    internal static (double X, double Y) TileToPhysical(
        SpatialProjectionPlacement placement,
        double u,
        double v)
    {
        double cosine = Math.Cos(placement.RotationRadians);
        double sine = Math.Sin(placement.RotationRadians);
        double rotatedA = (u - placement.OffsetU) * placement.PeriodU;
        double rotatedB = (v - placement.OffsetV) * placement.PeriodV;
        return (
            (cosine * rotatedA) - (sine * rotatedB),
            (sine * rotatedA) + (cosine * rotatedB));
    }
}
