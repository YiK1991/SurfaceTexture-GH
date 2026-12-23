using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// The frozen physical multi-sample placement: document-length tile periods, one rotation in radians,
/// dimensionless tile-cycle offsets, and a world-space origin with orthonormal placement axes.
/// </summary>
internal readonly struct SpatialProjectionPlacement
{
    internal SpatialProjectionPlacement(
        double periodU,
        double periodV,
        double rotationRadians,
        double offsetU,
        double offsetV)
        : this(periodU, periodV, rotationRadians, offsetU, offsetV,
            0.0, 0.0, 0.0,
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0)
    {
    }

    internal SpatialProjectionPlacement(
        double periodU,
        double periodV,
        double rotationRadians,
        double offsetU,
        double offsetV,
        double originX,
        double originY,
        double originZ,
        double xAxisX,
        double xAxisY,
        double xAxisZ,
        double yAxisX,
        double yAxisY,
        double yAxisZ,
        double zAxisX,
        double zAxisY,
        double zAxisZ)
    {
        PeriodU = PositiveFinite(periodU, nameof(periodU));
        PeriodV = PositiveFinite(periodV, nameof(periodV));
        RotationRadians = Finite(rotationRadians, nameof(rotationRadians));
        OffsetU = Finite(offsetU, nameof(offsetU));
        OffsetV = Finite(offsetV, nameof(offsetV));
        OriginX = Finite(originX, nameof(originX));
        OriginY = Finite(originY, nameof(originY));
        OriginZ = Finite(originZ, nameof(originZ));
        XAxisX = Finite(xAxisX, nameof(xAxisX));
        XAxisY = Finite(xAxisY, nameof(xAxisY));
        XAxisZ = Finite(xAxisZ, nameof(xAxisZ));
        YAxisX = Finite(yAxisX, nameof(yAxisX));
        YAxisY = Finite(yAxisY, nameof(yAxisY));
        YAxisZ = Finite(yAxisZ, nameof(yAxisZ));
        ZAxisX = Finite(zAxisX, nameof(zAxisX));
        ZAxisY = Finite(zAxisY, nameof(zAxisY));
        ZAxisZ = Finite(zAxisZ, nameof(zAxisZ));
    }

    /// <summary>Physical tile period along the projection U axis, in document length. Positive.</summary>
    internal double PeriodU { get; }

    /// <summary>Physical tile period along the projection V axis, in document length. Positive.</summary>
    internal double PeriodV { get; }

    /// <summary>Physical rotation applied to projection coordinates before period normalization, in radians.</summary>
    internal double RotationRadians { get; }

    /// <summary>Dimensionless tile-cycle phase offset along U; never a world length.</summary>
    internal double OffsetU { get; }

    /// <summary>Dimensionless tile-cycle phase offset along V; never a world length.</summary>
    internal double OffsetV { get; }

    internal double OriginX { get; }

    internal double OriginY { get; }

    internal double OriginZ { get; }

    internal double XAxisX { get; }

    internal double XAxisY { get; }

    internal double XAxisZ { get; }

    internal double YAxisX { get; }

    internal double YAxisY { get; }

    internal double YAxisZ { get; }

    internal double ZAxisX { get; }

    internal double ZAxisY { get; }

    internal double ZAxisZ { get; }

    private static double PositiveFinite(double value, string name)
    {
        if (!double.IsFinite(value) || value <= 0.0)
        {
            throw new ArgumentOutOfRangeException(name, value, "Value must be finite and greater than zero.");
        }

        return value;
    }

    private static double Finite(double value, string name)
    {
        if (!double.IsFinite(value))
        {
            throw new ArgumentOutOfRangeException(name, value, "Value must be finite.");
        }

        return value;
    }
}

/// <summary>
/// The discriminated spatial coordinate value for one native continuity location: the three directed
/// world projection phases (XY / XZ / YZ) plus the normal-power weights of the one blend. It is a
/// distinct value, not a single per-corner UV pair.
/// </summary>
internal readonly struct SpatialProjectionCoordinates
{
    internal SpatialProjectionCoordinates(
        double uxy,
        double vxy,
        double uxz,
        double vxz,
        double uyz,
        double vyz,
        double wx,
        double wy,
        double wz)
    {
        Uxy = uxy;
        Vxy = vxy;
        Uxz = uxz;
        Vxz = vxz;
        Uyz = uyz;
        Vyz = vyz;
        Wx = wx;
        Wy = wy;
        Wz = wz;
    }

    internal double Uxy { get; }

    internal double Vxy { get; }

    internal double Uxz { get; }

    internal double Vxz { get; }

    internal double Uyz { get; }

    internal double Vyz { get; }

    /// <summary>Normal-power blend weight of the YZ sample; <c>|localNx|^4 / S</c>.</summary>
    internal double Wx { get; }

    /// <summary>Normal-power blend weight of the XZ sample; <c>|localNy|^4 / S</c>.</summary>
    internal double Wy { get; }

    /// <summary>Normal-power blend weight of the XY sample; <c>|localNz|^4 / S</c>.</summary>
    internal double Wz { get; }
}

/// <summary>
/// The fixed mirror-sign branch of one W3 coverage region: which side of each placement-local normal
/// component's zero the region was clipped to. Each component is <c>+1</c> or <c>-1</c> once the region's
/// partition has assigned it; <c>0</c> is the unassigned state, for which the W3 caller keeps that point's
/// own sign.
/// </summary>
internal readonly struct SpatialProjectionBranchSigns
{
    internal SpatialProjectionBranchSigns(int x, int y, int z)
    {
        X = x;
        Y = y;
        Z = z;
    }

    /// <summary>Fixed sign of the local normal X component; it drives the YZ mirror.</summary>
    internal int X { get; }

    /// <summary>Fixed sign of the local normal Y component; it drives the XZ mirror.</summary>
    internal int Y { get; }

    /// <summary>Fixed sign of the local normal Z component; it drives the XY mirror.</summary>
    internal int Z { get; }

    /// <summary>
    /// Binds the fixed sign of one axis whose vertices never strictly cross zero: a region that reaches zero
    /// from one side only takes that side's mirror for every vertex, including the zero vertices. An all-zero
    /// axis is sign-free, takes the deterministic positive branch and contributes zero blend weight. A fixed
    /// sign is part of the region identity, so callers carry it through every later clip unchanged.
    /// </summary>
    internal SpatialProjectionBranchSigns WithStableAxis(int component, double minimum, double maximum)
    {
        // The same rule the cell clip uses for its inside predicate, so a fixed region never disagrees with it.
        int sign = maximum < 0.0 || (maximum == 0.0 && minimum < 0.0) ? -1 : 1;
        return component switch
        {
            0 => new SpatialProjectionBranchSigns(sign, Y, Z),
            1 => new SpatialProjectionBranchSigns(X, sign, Z),
            _ => new SpatialProjectionBranchSigns(X, Y, sign)
        };
    }
}

/// <summary>
/// The directed projection table and placement order (plane coordinates -> mirror -> physical rotation ->
/// normalization by physical periods -> phase offset). It is pure host-free math.
/// </summary>
internal static class SpatialProjection
{
    /// <summary>
    /// Computes the three directed phases and normal-power weights for one undistorted source world
    /// point and its canonical aggregated normal. Returns false for a degenerate or non-finite normal
    /// (<c>S &lt;= 0</c>) without any silent planar fallback.
    /// </summary>
    internal static bool TryProject(
        SpatialProjectionPlacement placement,
        double px,
        double py,
        double pz,
        double nx,
        double ny,
        double nz,
        out SpatialProjectionCoordinates coordinates)
    {
        coordinates = default;
        if (!AllFinite(px, py, pz) || !AllFinite(nx, ny, nz))
        {
            return false;
        }

        double dx = px - placement.OriginX;
        double dy = py - placement.OriginY;
        double dz = pz - placement.OriginZ;
        double x = Dot(dx, dy, dz, placement.XAxisX, placement.XAxisY, placement.XAxisZ);
        double y = Dot(dx, dy, dz, placement.YAxisX, placement.YAxisY, placement.YAxisZ);
        double z = Dot(dx, dy, dz, placement.ZAxisX, placement.ZAxisY, placement.ZAxisZ);
        if (!AllFinite(x, y, z) ||
            !TryWorldToLocalNormal(placement, nx, ny, nz, out double localNx, out double localNy, out double localNz))
        {
            return false;
        }

        double x4 = Pow4(localNx);
        double y4 = Pow4(localNy);
        double z4 = Pow4(localNz);
        double s = x4 + y4 + z4;
        if (!(s > 0.0) || !double.IsFinite(s))
        {
            return false;
        }

        // Mirror signs are built into the directed projection table before physical rotation.
        var xy = Place(placement, localNz >= 0.0 ? x : -x, y);
        var xz = Place(placement, localNy >= 0.0 ? -x : x, z);
        var yz = Place(placement, localNx >= 0.0 ? y : -y, z);

        coordinates = new SpatialProjectionCoordinates(
            xy.U,
            xy.V,
            xz.U,
            xz.V,
            yz.U,
            yz.V,
            x4 / s,
            y4 / s,
            z4 / s);
        return true;
    }

    /// <summary>
    /// Computes the same directed phases and normal-power weights as <see cref="TryProject"/> with the
    /// same world-to-local rotation and the same <see cref="Place"/> authority, but the three mirror signs
    /// come from the caller's region branch instead of being re-derived from this point's own normal.
    /// W3 coverage passes the fixed branch of its clipped region so the chart cannot jump inside one
    /// region; the production projection keeps <see cref="TryProject"/>'s per-point sign.
    /// </summary>
    internal static bool TryProjectWithBranch(
        SpatialProjectionPlacement placement,
        double px,
        double py,
        double pz,
        double nx,
        double ny,
        double nz,
        SpatialProjectionBranchSigns branch,
        out SpatialProjectionCoordinates coordinates)
    {
        coordinates = default;
        if (!AllFinite(px, py, pz) || !AllFinite(nx, ny, nz))
        {
            return false;
        }

        double dx = px - placement.OriginX;
        double dy = py - placement.OriginY;
        double dz = pz - placement.OriginZ;
        double x = Dot(dx, dy, dz, placement.XAxisX, placement.XAxisY, placement.XAxisZ);
        double y = Dot(dx, dy, dz, placement.YAxisX, placement.YAxisY, placement.YAxisZ);
        double z = Dot(dx, dy, dz, placement.ZAxisX, placement.ZAxisY, placement.ZAxisZ);
        if (!AllFinite(x, y, z) ||
            !TryWorldToLocalNormal(placement, nx, ny, nz, out double localNx, out double localNy, out double localNz))
        {
            return false;
        }

        double x4 = Pow4(localNx);
        double y4 = Pow4(localNy);
        double z4 = Pow4(localNz);
        double s = x4 + y4 + z4;
        if (!(s > 0.0) || !double.IsFinite(s))
        {
            return false;
        }

        // Branch +1 is the non-negative mirror of TryProject; branch -1 mirrors the first chart argument.
        var xy = Place(placement, branch.Z >= 0 ? x : -x, y);
        var xz = Place(placement, branch.Y >= 0 ? -x : x, z);
        var yz = Place(placement, branch.X >= 0 ? y : -y, z);

        coordinates = new SpatialProjectionCoordinates(
            xy.U,
            xy.V,
            xz.U,
            xz.V,
            yz.U,
            yz.V,
            x4 / s,
            y4 / s,
            z4 / s);
        return true;
    }

    /// <summary>
    /// Selects the one chart a W3 coverage region uses at a point: the region's fixed projection on every axis
    /// that carries a fixed sign, else that point's own production pair. The fixed sign is carried through every
    /// later cell clip, so a sub-region that becomes all-zero on an axis keeps its parent's chart and never
    /// re-derives one from the clipped values.
    /// </summary>
    internal static SpatialProjectionCoordinates SelectCoverageChart(
        SpatialProjectionCoordinates production,
        SpatialProjectionCoordinates fixedChart,
        SpatialProjectionBranchSigns branch) =>
        new(
            branch.Z != 0 ? fixedChart.Uxy : production.Uxy,
            branch.Z != 0 ? fixedChart.Vxy : production.Vxy,
            branch.Y != 0 ? fixedChart.Uxz : production.Uxz,
            branch.Y != 0 ? fixedChart.Vxz : production.Vxz,
            branch.X != 0 ? fixedChart.Uyz : production.Uyz,
            branch.X != 0 ? fixedChart.Vyz : production.Vyz,
            production.Wx,
            production.Wy,
            production.Wz);

    /// <summary>
    /// Transforms a world-space source normal into the placement-local frame used for directed chart
    /// signs and fourth-power blend weights. The returned components are unnormalized, preserving the
    /// input vector's scale while giving every projection consumer the same coordinate authority.
    /// </summary>
    internal static bool TryWorldToLocalNormal(
        SpatialProjectionPlacement placement,
        double worldNx,
        double worldNy,
        double worldNz,
        out double localNx,
        out double localNy,
        out double localNz)
    {
        localNx = 0.0;
        localNy = 0.0;
        localNz = 0.0;
        if (!AllFinite(worldNx, worldNy, worldNz))
        {
            return false;
        }

        localNx = Dot(worldNx, worldNy, worldNz, placement.XAxisX, placement.XAxisY, placement.XAxisZ);
        localNy = Dot(worldNx, worldNy, worldNz, placement.YAxisX, placement.YAxisY, placement.YAxisZ);
        localNz = Dot(worldNx, worldNy, worldNz, placement.ZAxisX, placement.ZAxisY, placement.ZAxisZ);
        return AllFinite(localNx, localNy, localNz);
    }

    internal const double AxisAlignmentMinDot = 1.0 - 1e-9;

    /// <summary>
    /// Classifies a placement-local normal by its dominant projection chart axis and canonical mirror sign
    /// (matching <see cref="TryProject"/>: XY uses <c>sign(localNz)</c>, XZ uses <c>-sign(localNy)</c>,
    /// YZ uses <c>sign(localNx)</c>).
    /// </summary>
    internal static void ClassifyDominantAxis(
        double localNx,
        double localNy,
        double localNz,
        out PrincipalAxis axis,
        out double mirrorSign)
    {
        double absX = Math.Abs(localNx);
        double absY = Math.Abs(localNy);
        double absZ = Math.Abs(localNz);
        if (absZ >= absX && absZ >= absY)
        {
            axis = PrincipalAxis.XY;
            mirrorSign = localNz >= 0.0 ? 1.0 : -1.0;
        }
        else if (absY >= absX)
        {
            axis = PrincipalAxis.XZ;
            mirrorSign = localNy >= 0.0 ? -1.0 : 1.0;
        }
        else
        {
            axis = PrincipalAxis.YZ;
            mirrorSign = localNx >= 0.0 ? 1.0 : -1.0;
        }
    }

    private static (double U, double V) Place(SpatialProjectionPlacement placement, double a, double b) =>
        PlaceWithTrig(placement, Math.Cos(placement.RotationRadians), Math.Sin(placement.RotationRadians), a, b);

    internal static (double U, double V) PlaceWithTrig(
        SpatialProjectionPlacement placement, double cosRotation, double sinRotation, double a, double b)
    {
        // Rotation is physical and precedes normalization, preserving unequal U/V periods.
        double rotatedA = (cosRotation * a) + (sinRotation * b);
        double rotatedB = (-sinRotation * a) + (cosRotation * b);
        return ((rotatedA / placement.PeriodU) + placement.OffsetU, (rotatedB / placement.PeriodV) + placement.OffsetV);
    }

    internal static double Dot(
        double x,
        double y,
        double z,
        double axisX,
        double axisY,
        double axisZ) =>
        (x * axisX) + (y * axisY) + (z * axisZ);

    private static double Pow4(double value)
    {
        double squared = value * value;
        return squared * squared;
    }

    internal static bool AllFinite(double first, double second, double third) =>
        double.IsFinite(first) && double.IsFinite(second) && double.IsFinite(third);
}

/// <summary>
/// The three-direction scalar field of the Auto world-space multi-sample projection. It owns exactly
/// one IP-02 <see cref="TextureField.Process"/> over the whole image, then evaluates three
/// <see cref="TextureField.SampleRepeatSmooth"/> phases and one normal-power normalized blend for a
/// location, then applies <c>height * (s - neutralBasis)</c> exactly once.
/// </summary>
internal sealed class SpatialProjectionField
{
    private readonly TextureField _geometry;

    internal SpatialProjectionField(TextureField decodedField, double smoothing, bool invert)
    {
        ArgumentNullException.ThrowIfNull(decodedField);
        _geometry = decodedField.Process(smoothing, invert);
    }

    internal TextureField ProcessedTexture => _geometry;

    internal void SampleRepeatRange(
        double minU,
        double maxU,
        double minV,
        double maxV,
        out double minSample,
        out double maxSample) =>
        _geometry.SampleRepeatRange(minU, maxU, minV, maxV, out minSample, out maxSample);

    /// <summary>
    /// Evaluates active projection charts and one normal-power normalized blend, skipping exact
    /// zero-weight projections while preserving finite-UV validation, NaN/Inf fail-closed
    /// semantics, and IEEE-754 value-identical blended results (64-bit bit-identical across all
    /// standard non-negative normalized texture samples).
    /// </summary>
    internal bool TrySample(SpatialProjectionCoordinates coordinates, out double sample)
    {
        ValidateSampleCoordinatePair(coordinates.Uxy, coordinates.Vxy);
        ValidateSampleCoordinatePair(coordinates.Uxz, coordinates.Vxz);
        ValidateSampleCoordinatePair(coordinates.Uyz, coordinates.Vyz);

        double termZ = coordinates.Wz == 0.0
            ? coordinates.Wz * 0.0
            : coordinates.Wz * _geometry.SampleRepeatSmooth(coordinates.Uxy, coordinates.Vxy);
        double termY = coordinates.Wy == 0.0
            ? coordinates.Wy * 0.0
            : coordinates.Wy * _geometry.SampleRepeatSmooth(coordinates.Uxz, coordinates.Vxz);
        double termX = coordinates.Wx == 0.0
            ? coordinates.Wx * 0.0
            : coordinates.Wx * _geometry.SampleRepeatSmooth(coordinates.Uyz, coordinates.Vyz);
        sample = (termZ + termY) + termX;
        return double.IsFinite(sample);
    }

    private static void ValidateSampleCoordinatePair(double u, double v)
    {
        if (!double.IsFinite(u))
        {
            throw new ArgumentOutOfRangeException(nameof(u));
        }

        if (!double.IsFinite(v))
        {
            throw new ArgumentOutOfRangeException(nameof(v));
        }
    }

    /// <summary><c>height * (s - neutralBasis)</c> for one location, exactly once.</summary>
    internal bool TryDisplacement(
        SpatialProjectionCoordinates coordinates,
        TextureNeutral neutral,
        double height,
        out double displacement)
    {
        displacement = 0.0;
        if (neutral != TextureNeutral.Black && neutral != TextureNeutral.MidGray)
        {
            return false;
        }

        if (!double.IsFinite(height) || !TrySample(coordinates, out double sample))
        {
            return false;
        }

        double basis = neutral == TextureNeutral.Black ? sample : sample - 0.5;
        displacement = height * basis;
        return double.IsFinite(displacement);
    }
}
