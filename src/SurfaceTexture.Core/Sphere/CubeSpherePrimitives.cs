using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Six outward-oriented faces of the equiangular CubeSphere parameterization.
/// </summary>
internal enum CubeSphereFace : byte
{
    PositiveX = 0,
    NegativeX = 1,
    PositiveY = 2,
    NegativeY = 3,
    PositiveZ = 4,
    NegativeZ = 5,
}

/// <summary>
/// Pure Core 3D point/vector value type with zero Rhino dependency.
/// </summary>
internal readonly record struct CubeSpherePoint3(double X, double Y, double Z)
{
    internal bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);

    internal double LengthSquared => (X * X) + (Y * Y) + (Z * Z);

    internal double Length => Math.Sqrt(LengthSquared);

    internal static double Dot(CubeSpherePoint3 a, CubeSpherePoint3 b) =>
        (a.X * b.X) + (a.Y * b.Y) + (a.Z * b.Z);

    internal static CubeSpherePoint3 Cross(CubeSpherePoint3 a, CubeSpherePoint3 b) =>
        new(
            (a.Y * b.Z) - (a.Z * b.Y),
            (a.Z * b.X) - (a.X * b.Z),
            (a.X * b.Y) - (a.Y * b.X));

    internal double DistanceTo(CubeSpherePoint3 other)
    {
        double dx = X - other.X;
        double dy = Y - other.Y;
        double dz = Z - other.Z;
        return Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
    }

    public static CubeSpherePoint3 operator +(CubeSpherePoint3 a, CubeSpherePoint3 b) =>
        new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

    public static CubeSpherePoint3 operator -(CubeSpherePoint3 a, CubeSpherePoint3 b) =>
        new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

    public static CubeSpherePoint3 operator *(CubeSpherePoint3 v, double s) =>
        new(v.X * s, v.Y * s, v.Z * s);

    public static CubeSpherePoint3 operator *(double s, CubeSpherePoint3 v) =>
        new(v.X * s, v.Y * s, v.Z * s);
}

/// <summary>
/// Analytic evaluation sample on one equiangular CubeSphere chart, including exact position,
/// unit outward normal, partial derivatives with respect to <c>(alpha, beta)</c>, first fundamental
/// form <c>(E, F, G)</c>, area element, and local Jacobian condition number.
/// </summary>
internal readonly record struct CubeSphereSample(
    CubeSphereFace Face,
    double Alpha,
    double Beta,
    double U,
    double V,
    CubeSpherePoint3 Position,
    CubeSpherePoint3 UnitNormal,
    CubeSpherePoint3 PartialAlpha,
    CubeSpherePoint3 PartialBeta,
    double MetricE,
    double MetricF,
    double MetricG,
    double AreaElement,
    double ConditionNumber);

/// <summary>
/// Shared great-circle edge connecting two cube corners and two adjacent CubeSphere faces.
/// </summary>
internal readonly record struct CubeSphereEdgeTopology(
    int EdgeId,
    int StartCornerId,
    int EndCornerId,
    CubeSphereFace FaceA,
    CubeSphereFace FaceB);
