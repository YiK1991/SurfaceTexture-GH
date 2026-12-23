using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Canonical edge segment parameter range on a trimmed planar Brep boundary edge.</summary>
internal readonly record struct CanonicalBoundaryEdgeSeg(int EdgeIndex, double SLo, double SHi)
{
    public double GetSFor(int lo, int v) => v == lo ? SLo : SHi;

    public static CanonicalBoundaryEdgeSeg Create(int edgeIndex, int a, double sa, int b, double sb) =>
        a < b ? new CanonicalBoundaryEdgeSeg(edgeIndex, sa, sb) : new CanonicalBoundaryEdgeSeg(edgeIndex, sb, sa);

    internal static (int Lo, int Hi) CanonicalEdge(int u, int v) => u < v ? (u, v) : (v, u);

    internal static Point3d EvaluateAtS(
        in PlanarBrepEdgeInfo edge,
        double[] baseCumS,
        double s)
    {
        Point3d[] pts = edge.BasePoints3d;
        if (pts.Length == 0)
        {
            return default;
        }

        if (pts.Length == 1 || s <= 0.0)
        {
            return pts[0];
        }

        if (s >= 1.0)
        {
            return pts[^1];
        }

        for (int i = 0; i < baseCumS.Length - 1; i++)
        {
            double s0 = baseCumS[i];
            double s1 = baseCumS[i + 1];
            if (s <= s1 || i == baseCumS.Length - 2)
            {
                double span = s1 - s0;
                double t = span > 0.0 ? Math.Clamp((s - s0) / span, 0.0, 1.0) : 0.0;
                return ((1.0 - t) * pts[i]) + (t * pts[i + 1]);
            }
        }

        return pts[^1];
    }
}

/// <summary>
/// Bijective mapping between an untrimmed planar surface domain and its dominant
/// <see cref="SpatialProjectionPlacement"/> principal coordinate plane.
/// </summary>
internal readonly record struct AlignedPlaneMapping(
    PrincipalAxis Axis,
    double MirrorSign,
    double OriginLocalX,
    double OriginLocalY,
    double OriginLocalZ,
    double LocalNx,
    double LocalNy,
    double LocalNz,
    double Gram00,
    double Gram01,
    double Gram11,
    double GramDet)
{
    private const double MinDominantNormalAbs = 0.5;
    private const double OrthonormalTolerance = 1e-9;
    internal const double SecondaryNegligibleAmplitudeMm = 1e-9;

    internal bool IsAxisAligned =>
        Math.Max(Math.Abs(LocalNx), Math.Max(Math.Abs(LocalNy), Math.Abs(LocalNz))) >= SpatialProjection.AxisAlignmentMinDot;

    internal (double A, double B) WorldToProjectionPlane(
        in SpatialProjectionPlacement placement,
        Point3d worldPoint)
    {
        double dx = worldPoint.X - placement.OriginX;
        double dy = worldPoint.Y - placement.OriginY;
        double dz = worldPoint.Z - placement.OriginZ;
        double x = (dx * placement.XAxisX) + (dy * placement.XAxisY) + (dz * placement.XAxisZ);
        double y = (dx * placement.YAxisX) + (dy * placement.YAxisY) + (dz * placement.YAxisZ);
        double z = (dx * placement.ZAxisX) + (dy * placement.ZAxisY) + (dz * placement.ZAxisZ);
        return Axis switch
        {
            PrincipalAxis.XY => (MirrorSign * x, y),
            PrincipalAxis.XZ => (MirrorSign * x, z),
            _ => (MirrorSign * y, z),
        };
    }

    internal Point3d ProjectionPlaneToWorld(
        in SpatialProjectionPlacement placement,
        double a,
        double b)
    {
        double x;
        double y;
        double z;
        switch (Axis)
        {
            case PrincipalAxis.XY:
                x = MirrorSign * a;
                y = b;
                z = OriginLocalZ - ((((x - OriginLocalX) * LocalNx) + ((y - OriginLocalY) * LocalNy)) / LocalNz);
                break;
            case PrincipalAxis.XZ:
                x = MirrorSign * a;
                z = b;
                y = OriginLocalY - ((((x - OriginLocalX) * LocalNx) + ((z - OriginLocalZ) * LocalNz)) / LocalNy);
                break;
            default:
                y = MirrorSign * a;
                z = b;
                x = OriginLocalX - ((((y - OriginLocalY) * LocalNy) + ((z - OriginLocalZ) * LocalNz)) / LocalNx);
                break;
        }

        return new Point3d(
            placement.OriginX + (x * placement.XAxisX) + (y * placement.YAxisX) + (z * placement.ZAxisX),
            placement.OriginY + (x * placement.XAxisY) + (y * placement.YAxisY) + (z * placement.ZAxisY),
            placement.OriginZ + (x * placement.XAxisZ) + (y * placement.YAxisZ) + (z * placement.ZAxisZ));
    }

    internal Point2d WorldToSurfaceUv(in UntrimmedPlanarSourceDomain domain, Point3d worldPoint)
    {
        Vector3d d = worldPoint - domain.Origin;
        double r0 = d * domain.Du;
        double r1 = d * domain.Dv;
        double ds = ((Gram11 * r0) - (Gram01 * r1)) / GramDet;
        double dt = ((-Gram01 * r0) + (Gram00 * r1)) / GramDet;
        return new Point2d(domain.U0 + ds, domain.V0 + dt);
    }

    internal static Point3d SurfaceUvToWorld(in UntrimmedPlanarSourceDomain domain, Point2d surfaceUv) =>
        domain.Origin + ((surfaceUv.X - domain.U0) * domain.Du) + ((surfaceUv.Y - domain.V0) * domain.Dv);

    internal static bool TryResolve(
        in SpatialProjectionPlacement placement,
        in UntrimmedPlanarSourceDomain domain,
        out AlignedPlaneMapping mapping)
    {
        mapping = default;
        if (!IsOrthonormalFrame(placement) || !IsFiniteUnit(domain.UnitNormal))
        {
            return false;
        }

        if (!SpatialProjection.TryWorldToLocalNormal(
                placement,
                domain.UnitNormal.X,
                domain.UnitNormal.Y,
                domain.UnitNormal.Z,
                out double localNx,
                out double localNy,
                out double localNz))
        {
            return false;
        }

        double absX = Math.Abs(localNx);
        double absY = Math.Abs(localNy);
        double absZ = Math.Abs(localNz);
        double maxAbs = Math.Max(absX, Math.Max(absY, absZ));
        if (!double.IsFinite(maxAbs) || !(maxAbs > MinDominantNormalAbs))
        {
            return false;
        }

        Vector3d dOrigin = domain.Origin - new Point3d(placement.OriginX, placement.OriginY, placement.OriginZ);
        if (!double.IsFinite(dOrigin.X) || !double.IsFinite(dOrigin.Y) || !double.IsFinite(dOrigin.Z))
        {
            return false;
        }

        double originLocalX = (dOrigin.X * placement.XAxisX) + (dOrigin.Y * placement.XAxisY) + (dOrigin.Z * placement.XAxisZ);
        double originLocalY = (dOrigin.X * placement.YAxisX) + (dOrigin.Y * placement.YAxisY) + (dOrigin.Z * placement.YAxisZ);
        double originLocalZ = (dOrigin.X * placement.ZAxisX) + (dOrigin.Y * placement.ZAxisY) + (dOrigin.Z * placement.ZAxisZ);

        SpatialProjection.ClassifyDominantAxis(localNx, localNy, localNz, out PrincipalAxis axis, out double mirrorSign);

        double g00 = domain.Du * domain.Du;
        double g01 = domain.Du * domain.Dv;
        double g11 = domain.Dv * domain.Dv;
        double det = (g00 * g11) - (g01 * g01);
        if (!double.IsFinite(originLocalX) || !double.IsFinite(originLocalY) || !double.IsFinite(originLocalZ) ||
            !double.IsFinite(g00) || !(g00 > 0.0) ||
            !double.IsFinite(g01) ||
            !double.IsFinite(g11) || !(g11 > 0.0) ||
            !double.IsFinite(det) || !(det > 1e-14 * g00 * g11) ||
            Math.Abs(domain.Du * domain.UnitNormal) > 1e-6 * Math.Sqrt(g00) ||
            Math.Abs(domain.Dv * domain.UnitNormal) > 1e-6 * Math.Sqrt(g11))
        {
            return false;
        }

        mapping = new AlignedPlaneMapping(
            axis,
            mirrorSign,
            originLocalX,
            originLocalY,
            originLocalZ,
            localNx,
            localNy,
            localNz,
            g00,
            g01,
            g11,
            det);
        return true;
    }

    internal static bool TryComputeOrthonormalBasis(
        in UntrimmedPlanarSourceDomain domain,
        out Vector3d e1,
        out Vector3d e2)
    {
        e1 = Vector3d.Zero;
        e2 = Vector3d.Zero;
        double duLen = domain.Du.Length;
        if (!double.IsFinite(duLen) || !(duLen > 0.0))
        {
            return false;
        }

        e1 = domain.Du / duLen;
        e2 = Vector3d.CrossProduct(domain.UnitNormal, e1);
        double e2Len = e2.Length;
        if (!double.IsFinite(e2Len) || !(e2Len > 0.0))
        {
            return false;
        }

        e2 /= e2Len;
        return true;
    }

    internal static bool TryProjectDemandMeshToSurfaceUv(
        in SpatialProjectionPlacement placement,
        in UntrimmedPlanarSourceDomain sourceDomain,
        in AlignedPlaneMapping mapping,
        IReadOnlyList<DemandMeshVertex> demandVertices,
        IReadOnlyList<DemandMeshTriangle> demandTriangles,
        out (double X, double Y)[] sourceUvCoords,
        out (int A, int B, int C)[] sourceTris)
    {
        sourceUvCoords = Array.Empty<(double X, double Y)>();
        sourceTris = Array.Empty<(int A, int B, int C)>();

        if (demandVertices is null || demandTriangles is null ||
            demandVertices.Count < 3 || demandTriangles.Count == 0)
        {
            return false;
        }

        double spanS = sourceDomain.DomainU.Length;
        double spanT = sourceDomain.DomainV.Length;
        if (!double.IsFinite(spanS) || !(spanS > 0.0) ||
            !double.IsFinite(spanT) || !(spanT > 0.0))
        {
            return false;
        }

        double domainWorldArea = Vector3d.CrossProduct(spanS * sourceDomain.Du, spanT * sourceDomain.Dv).Length;
        if (!double.IsFinite(domainWorldArea) || !(domainWorldArea > 0.0))
        {
            return false;
        }

        var uvCoords = new (double X, double Y)[demandVertices.Count];
        for (int i = 0; i < demandVertices.Count; i++)
        {
            DemandMeshVertex dv = demandVertices[i];
            if (!double.IsFinite(dv.U) || !double.IsFinite(dv.V))
            {
                return false;
            }

            (double a, double b) = TextureGeometryMapping.TileToPhysical(placement, dv.U, dv.V);
            Point3d planePt = mapping.ProjectionPlaneToWorld(placement, a, b);
            Point2d rawUv = mapping.WorldToSurfaceUv(sourceDomain, planePt);
            if (!double.IsFinite(rawUv.X) || !double.IsFinite(rawUv.Y))
            {
                return false;
            }

            uvCoords[i] = (rawUv.X, rawUv.Y);
        }

        var tris = new (int A, int B, int C)[demandTriangles.Count];
        for (int i = 0; i < demandTriangles.Count; i++)
        {
            DemandMeshTriangle tri = demandTriangles[i];
            tris[i] = (tri.A, tri.B, tri.C);
        }

        sourceUvCoords = uvCoords;
        sourceTris = tris;
        return true;
    }

    internal static double ComputeSecondaryAmplitudeMm(
        in AlignedPlaneMapping mapping,
        TextureField processedTexture,
        double height)
    {
        if (mapping.IsAxisAligned || height == 0.0)
        {
            return 0.0;
        }

        double x2 = mapping.LocalNx * mapping.LocalNx;
        double y2 = mapping.LocalNy * mapping.LocalNy;
        double z2 = mapping.LocalNz * mapping.LocalNz;
        double x4 = x2 * x2;
        double y4 = y2 * y2;
        double z4 = z2 * z2;
        double sum = x4 + y4 + z4;
        if (!(sum > 0.0) || !double.IsFinite(sum))
        {
            return double.PositiveInfinity;
        }

        double wDominant = mapping.Axis switch
        {
            PrincipalAxis.XY => z4 / sum,
            PrincipalAxis.XZ => y4 / sum,
            _ => x4 / sum,
        };
        double secondaryWeight = Math.Max(0.0, 1.0 - wDominant);
        if (secondaryWeight <= 0.0)
        {
            return 0.0;
        }

        ReadOnlySpan<double> samples = processedTexture.SamplesSpan;
        double minSample = samples[0];
        double maxSample = samples[0];
        for (int i = 1; i < samples.Length; i++)
        {
            double s = samples[i];
            if (s < minSample) minSample = s;
            if (s > maxSample) maxSample = s;
        }

        double globalAmplitude = Math.Max(0.0, maxSample - minSample);
        return secondaryWeight * Math.Abs(height) * globalAmplitude;
    }

    private static bool IsOrthonormalFrame(in SpatialProjectionPlacement placement)
    {
        var x = new Vector3d(placement.XAxisX, placement.XAxisY, placement.XAxisZ);
        var y = new Vector3d(placement.YAxisX, placement.YAxisY, placement.YAxisZ);
        var z = new Vector3d(placement.ZAxisX, placement.ZAxisY, placement.ZAxisZ);
        return double.IsFinite(placement.OriginX) && double.IsFinite(placement.OriginY) && double.IsFinite(placement.OriginZ) &&
               IsFiniteUnit(x) && IsFiniteUnit(y) && IsFiniteUnit(z) &&
               Math.Abs(x * y) <= OrthonormalTolerance &&
               Math.Abs(x * z) <= OrthonormalTolerance &&
               Math.Abs(y * z) <= OrthonormalTolerance;
    }

    private static bool IsFiniteUnit(Vector3d v)
    {
        double sq = v.SquareLength;
        return double.IsFinite(v.X) && double.IsFinite(v.Y) && double.IsFinite(v.Z) &&
               double.IsFinite(sq) && Math.Abs(sq - 1.0) <= OrthonormalTolerance;
    }
}
