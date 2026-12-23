using System;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

internal readonly record struct FrozenPlanarDomain(
    int DomainId,
    Point3d Origin,
    Vector3d AxisU,
    Vector3d AxisV,
    Vector3d Normal,
    PrincipalAxis Axis,
    double MirrorSign,
    double PlaneCoordinateInPlacement,
    double LocalNx,
    double LocalNy,
    double LocalNz,
    double PlaneOffsetD,
    double AMin,
    double AMax,
    double BMin,
    double BMax,
    int SourceFacetCount,
    bool IsExactRectangle,
    (double A, double B)[] OuterLoopChart,
    (double A, double B)[][] HoleLoopsChart)
{
    /// <summary>Maps placement-directed chart coordinates (a, b) back to the undistorted source plane point via exact plane inverse-solve.</summary>
    internal Point3d WorldFromChart(in SpatialProjectionPlacement placement, double a, double b)
    {
        double lx;
        double ly;
        double lz;
        switch (Axis)
        {
            case PrincipalAxis.XY:
                lx = MirrorSign * a;
                ly = b;
                lz = Math.Abs(LocalNz) > 1e-12
                    ? (PlaneOffsetD - (lx * LocalNx) - (ly * LocalNy)) / LocalNz
                    : PlaneCoordinateInPlacement;
                break;
            case PrincipalAxis.XZ:
                lx = MirrorSign * a;
                lz = b;
                ly = Math.Abs(LocalNy) > 1e-12
                    ? (PlaneOffsetD - (lx * LocalNx) - (lz * LocalNz)) / LocalNy
                    : PlaneCoordinateInPlacement;
                break;
            default:
                ly = MirrorSign * a;
                lz = b;
                lx = Math.Abs(LocalNx) > 1e-12
                    ? (PlaneOffsetD - (ly * LocalNy) - (lz * LocalNz)) / LocalNx
                    : PlaneCoordinateInPlacement;
                break;
        }

        return new Point3d(
            placement.OriginX + (lx * placement.XAxisX) + (ly * placement.YAxisX) + (lz * placement.ZAxisX),
            placement.OriginY + (lx * placement.XAxisY) + (ly * placement.YAxisY) + (lz * placement.ZAxisY),
            placement.OriginZ + (lx * placement.XAxisZ) + (ly * placement.YAxisZ) + (lz * placement.ZAxisZ));
    }

    /// <summary>Projects a source world point into the placement-directed 2D chart coordinates (a, b).</summary>
    internal (double A, double B) ChartFromWorld(in SpatialProjectionPlacement placement, Point3d worldPoint)
    {
        double dx = worldPoint.X - placement.OriginX;
        double dy = worldPoint.Y - placement.OriginY;
        double dz = worldPoint.Z - placement.OriginZ;
        double lx = (dx * placement.XAxisX) + (dy * placement.XAxisY) + (dz * placement.XAxisZ);
        double ly = (dx * placement.YAxisX) + (dy * placement.YAxisY) + (dz * placement.YAxisZ);
        double lz = (dx * placement.ZAxisX) + (dy * placement.ZAxisY) + (dz * placement.ZAxisZ);
        return Axis switch
        {
            PrincipalAxis.XY => (MirrorSign * lx, ly),
            PrincipalAxis.XZ => (MirrorSign * lx, lz),
            _ => (MirrorSign * ly, lz),
        };
    }

    /// <summary>Converts placement-directed chart coordinates (a, b) into frozen domain local UV.</summary>
    internal Point2d PlaneUvFromChart(in SpatialProjectionPlacement placement, double a, double b)
    {
        Vector3d rel = WorldFromChart(placement, a, b) - Origin;
        return new Point2d(Vector3d.Multiply(rel, AxisU), Vector3d.Multiply(rel, AxisV));
    }

    /// <summary>Reconstructs the undistorted source plane point from a frozen domain local UV.</summary>
    internal Point3d WorldFromPlaneUv(Point2d uv) =>
        Origin + (AxisU * uv.X) + (AxisV * uv.Y);

    /// <summary>Returns true iff <paramref name="uv"/> is finite and lies inside or within <paramref name="tolerance"/> of the exact planar outer+holes domain.</summary>
    internal bool ContainsPlaneUv(in SpatialProjectionPlacement placement, Point2d uv, double tolerance)
    {
        if (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y) || !double.IsFinite(tolerance) || tolerance < 0.0)
        {
            return false;
        }

        (double a, double b) = ChartFromWorld(placement, WorldFromPlaneUv(uv));
        if (!double.IsFinite(a) || !double.IsFinite(b) ||
            a < AMin - tolerance || a > AMax + tolerance ||
            b < BMin - tolerance || b > BMax + tolerance)
        {
            return false;
        }

        if (IsExactRectangle || OuterLoopChart is null || OuterLoopChart.Length < 3)
        {
            return true;
        }

        if (ConformalPolygonClip2D.IsPointInPolygonWithHoles(a, b, OuterLoopChart, HoleLoopsChart))
        {
            return true;
        }

        if (tolerance == 0.0)
        {
            return false;
        }

        double tolSq = tolerance * tolerance;
        if (IsPointNearLoop(a, b, OuterLoopChart, tolSq))
        {
            return true;
        }

        if (HoleLoopsChart is not null)
        {
            for (int hi = 0; hi < HoleLoopsChart.Length; hi++)
            {
                if (IsPointNearLoop(a, b, HoleLoopsChart[hi], tolSq))
                {
                    return true;
                }
            }
        }

        return false;
    }

    private static bool IsPointNearLoop(double a, double b, (double A, double B)[] loop, double tolSq)
    {
        for (int i = 0; i < loop.Length; i++)
        {
            (double a0, double b0) = loop[i];
            (double a1, double b1) = loop[(i + 1) % loop.Length];
            double da = a1 - a0;
            double db = b1 - b0;
            double lenSq = (da * da) + (db * db);
            double t = lenSq > 0.0 ? Math.Clamp((((a - a0) * da) + ((b - b0) * db)) / lenSq, 0.0, 1.0) : 0.0;
            double pa = a - (a0 + (t * da));
            double pb = b - (b0 + (t * db));
            if ((pa * pa) + (pb * pb) <= tolSq)
            {
                return true;
            }
        }

        return false;
    }
}

internal readonly record struct FrozenMultiPlanarChainRef(
    int ChainId,
    bool Reversed);

internal readonly record struct FrozenMultiPlanarEdgeChain(
    int EdgeId,
    int StartTopoVertId,
    int EndTopoVertId,
    Point3d StartWorld,
    Point3d EndWorld,
    int PatchA,
    int PatchB);

internal sealed record FrozenMultiPlanarPatch(
    int PatchId,
    FrozenPlanarDomain Domain,
    FrozenMultiPlanarChainRef[] OuterChains,
    FrozenMultiPlanarChainRef[][] HoleChains);

internal sealed record FrozenMultiPlanarAssembly(
    FrozenMultiPlanarPatch[] Patches,
    FrozenMultiPlanarEdgeChain[] EdgeChains,
    bool IsClosed);
