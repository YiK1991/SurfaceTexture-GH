using System;
using System.Diagnostics.CodeAnalysis;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Analytical right circular cylinder frame anchored to a Placement Plane, providing exact isometric
/// arc-length parameterization <c>(a = R * theta, b = z - axialOriginZ)</c> and the sole IP-03 physical
/// placement transform <c>(Rotation -&gt; SizeU/SizeV -&gt; OffsetU/OffsetV)</c>.
/// </summary>
internal sealed class CylinderMappingFrame
{
    internal const double DefaultSeamTolerance = 1e-9;

    internal const double TwoPi = 2.0 * Math.PI;
    internal const double AxisDegeneracyTolerance = 1e-12;

    private readonly double _cosRot;
    private readonly double _sinRot;

    internal CylinderMappingFrame(
        double centerX,
        double centerY,
        double centerZ,
        double axisX,
        double axisY,
        double axisZ,
        double xcX,
        double xcY,
        double xcZ,
        double ycX,
        double ycY,
        double ycZ,
        double radius,
        bool isClosedCircumference,
        double axialOriginZ,
        double sizeU,
        double sizeV,
        double rotationRadians,
        double offsetU,
        double offsetV,
        double? thetaMin,
        double? thetaMax,
        double? axialMinMm,
        double? axialMaxMm)
    {
        CenterX = centerX;
        CenterY = centerY;
        CenterZ = centerZ;
        AxisX = axisX;
        AxisY = axisY;
        AxisZ = axisZ;
        XcX = xcX;
        XcY = xcY;
        XcZ = xcZ;
        YcX = ycX;
        YcY = ycY;
        YcZ = ycZ;
        Radius = radius;
        IsClosedCircumference = isClosedCircumference;
        AxialOriginZ = axialOriginZ;
        SizeU = sizeU;
        SizeV = sizeV;
        RotationRadians = rotationRadians;
        OffsetU = offsetU;
        OffsetV = offsetV;
        ThetaMin = thetaMin;
        ThetaMax = thetaMax;
        AxialMinMm = axialMinMm;
        AxialMaxMm = axialMaxMm;
        _cosRot = Math.Cos(rotationRadians);
        _sinRot = Math.Sin(rotationRadians);
    }

    internal double CenterX { get; }

    internal double CenterY { get; }

    internal double CenterZ { get; }

    internal double AxisX { get; }

    internal double AxisY { get; }

    internal double AxisZ { get; }

    internal double XcX { get; }

    internal double XcY { get; }

    internal double XcZ { get; }

    internal double YcX { get; }

    internal double YcY { get; }

    internal double YcZ { get; }

    internal double Radius { get; }

    internal bool IsClosedCircumference { get; }

    internal double AxialOriginZ { get; }

    internal double SizeU { get; }

    internal double SizeV { get; }

    internal double RotationRadians { get; }

    internal double OffsetU { get; }

    internal double OffsetV { get; }

    internal double? ThetaMin { get; }

    internal double? ThetaMax { get; }

    internal double? AxialMinMm { get; }

    internal double? AxialMaxMm { get; }

    internal double CircumferenceMm => TwoPi * Radius;

    internal double? DefaultTrimmedReferenceTheta =>
        !IsClosedCircumference && ThetaMin.HasValue && ThetaMax.HasValue
            ? 0.5 * (ThetaMin.Value + ThetaMax.Value)
            : null;

    internal static bool TryCreate(
        double centerX,
        double centerY,
        double centerZ,
        double axisX,
        double axisY,
        double axisZ,
        double radius,
        bool isClosedCircumference,
        SpatialProjectionPlacement placement,
        [NotNullWhen(true)] out CylinderMappingFrame? frame,
        out string? failureReason,
        double? thetaMin = null,
        double? thetaMax = null,
        double? axialMinMm = null,
        double? axialMaxMm = null) =>
        CylinderMappingFrameFactory.TryCreate(
            centerX, centerY, centerZ, axisX, axisY, axisZ, radius, isClosedCircumference, placement,
            out frame, out failureReason, thetaMin, thetaMax, axialMinMm, axialMaxMm);

    internal static bool TryCreate(
        double centerX,
        double centerY,
        double centerZ,
        double axisX,
        double axisY,
        double axisZ,
        double radius,
        bool isClosedCircumference,
        double planeOriginX,
        double planeOriginY,
        double planeOriginZ,
        double planeXX,
        double planeXY,
        double planeXZ,
        double planeYX,
        double planeYY,
        double planeYZ,
        double planeZX,
        double planeZY,
        double planeZZ,
        double sizeU,
        double sizeV,
        double rotationRadians,
        double offsetU,
        double offsetV,
        [NotNullWhen(true)] out CylinderMappingFrame? frame,
        out string? failureReason,
        double? thetaMin = null,
        double? thetaMax = null,
        double? axialMinMm = null,
        double? axialMaxMm = null) =>
        CylinderMappingFrameFactory.TryCreate(
            centerX, centerY, centerZ, axisX, axisY, axisZ, radius, isClosedCircumference,
            planeOriginX, planeOriginY, planeOriginZ,
            planeXX, planeXY, planeXZ, planeYX, planeYY, planeYZ, planeZX, planeZY, planeZZ,
            sizeU, sizeV, rotationRadians, offsetU, offsetV,
            out frame, out failureReason, thetaMin, thetaMax, axialMinMm, axialMaxMm);

    /// <summary>
    /// Adjusts <paramref name="theta"/> by an integer multiple of <c>2*pi</c> so it lies within
    /// <c>[-pi, pi]</c> of <paramref name="referenceTheta"/>.
    /// </summary>
    internal static double UnwrapThetaNear(double theta, double referenceTheta)
    {
        double turns = Math.Round((theta - referenceTheta) / TwoPi);
        return theta - (turns * TwoPi);
    }

    /// <summary>
    /// Evaluates one processed texture field sample at <c>(u, v)</c> using clamped Catmull-Rom repeating
    /// lookup and maps it via <c>height * (sample - neutralBasis)</c>.
    /// </summary>
    internal static bool TryEvaluateSample(
        TextureField processedField,
        double u,
        double v,
        TextureNeutral neutral,
        double height,
        out double displacement)
    {
        displacement = 0.0;
        if (processedField is null ||
            (neutral != TextureNeutral.Black && neutral != TextureNeutral.MidGray) ||
            !double.IsFinite(u) ||
            !double.IsFinite(v) ||
            !double.IsFinite(height))
        {
            return false;
        }

        double sample = processedField.SampleRepeatSmooth(u, v);
        if (!double.IsFinite(sample))
        {
            return false;
        }

        double basis = neutral == TextureNeutral.Black ? sample : sample - 0.5;
        displacement = height * basis;
        return double.IsFinite(displacement);
    }

    /// <summary>
    /// Displaces a source point <c>P0</c> along a supplied oriented source normal <c>N0</c> without
    /// altering the normal's inward/outward orientation.
    /// </summary>
    internal static bool TryEvaluateDisplacedPosition(
        TextureField processedField,
        double px,
        double py,
        double pz,
        double nx,
        double ny,
        double nz,
        CylinderUnrolledCoordinates coordinates,
        TextureNeutral neutral,
        double height,
        out CylinderEvaluatedPoint result)
    {
        result = default;
        if (!SpatialProjection.AllFinite(px, py, pz) ||
            !CylinderMappingFrameFactory.TryNormalize(nx, ny, nz, out double unx, out double uny, out double unz) ||
            !TryEvaluateSample(processedField, coordinates.U, coordinates.V, neutral, height, out double displacement))
        {
            return false;
        }

        double outX = px + (displacement * unx);
        double outY = py + (displacement * uny);
        double outZ = pz + (displacement * unz);
        if (!SpatialProjection.AllFinite(outX, outY, outZ))
        {
            return false;
        }

        result = new CylinderEvaluatedPoint(
            coordinates,
            displacement,
            outX,
            outY,
            outZ,
            unx,
            uny,
            unz);
        return true;
    }

    /// <summary>
    /// Projects a world-space point onto the cylinder's unrolled isometric coordinates and analytic
    /// texture-space unit tangents. Returns <c>false</c> for non-finite inputs or on-axis singularities.
    /// </summary>
    internal bool TryProjectPoint(
        double px,
        double py,
        double pz,
        out CylinderUnrolledCoordinates coords,
        double? referenceTheta = null)
    {
        coords = default;
        if (!SpatialProjection.AllFinite(px, py, pz) || (referenceTheta.HasValue && !double.IsFinite(referenceTheta.Value)))
        {
            return false;
        }

        double dx = px - CenterX;
        double dy = py - CenterY;
        double dz = pz - CenterZ;
        double localX = SpatialProjection.Dot(dx, dy, dz, XcX, XcY, XcZ);
        double localY = SpatialProjection.Dot(dx, dy, dz, YcX, YcY, YcZ);
        double radial = Math.Sqrt((localX * localX) + (localY * localY));
        if (!double.IsFinite(radial) || radial <= AxisDegeneracyTolerance)
        {
            return false;
        }

        double theta = Math.Atan2(localY, localX);
        double? effectiveReferenceTheta = referenceTheta ?? DefaultTrimmedReferenceTheta;
        if (effectiveReferenceTheta.HasValue)
        {
            theta = UnwrapThetaNear(theta, effectiveReferenceTheta.Value);
        }
        else if (theta <= -Math.PI)
        {
            theta += TwoPi;
        }

        double axialMm = SpatialProjection.Dot(dx, dy, dz, AxisX, AxisY, AxisZ) - AxialOriginZ;
        return TryProjectThetaAxial(theta, axialMm, out coords);
    }

    /// <summary>
    /// Projects explicit <c>(theta, axialMm)</c> cylinder parameters through the IP-03 physical transform
    /// without modulo clamping, preserving explicit <c>-pi</c> vs <c>+pi</c> or unwrapped coordinates.
    /// </summary>
    internal bool TryProjectThetaAxial(
        double theta,
        double axialMm,
        out CylinderUnrolledCoordinates coords)
    {
        coords = default;
        if (!double.IsFinite(theta) || !double.IsFinite(axialMm))
        {
            return false;
        }

        double arcLengthMm = Radius * theta;
        double rotatedA = (_cosRot * arcLengthMm) + (_sinRot * axialMm);
        double rotatedB = (-_sinRot * arcLengthMm) + (_cosRot * axialMm);
        double u = (rotatedA / SizeU) + OffsetU;
        double v = (rotatedB / SizeV) + OffsetV;
        if (!double.IsFinite(u) || !double.IsFinite(v))
        {
            return false;
        }

        ComputeCircumferentialTangent(theta, out double eaX, out double eaY, out double eaZ);
        double tuX = (_cosRot * eaX) + (_sinRot * AxisX);
        double tuY = (_cosRot * eaY) + (_sinRot * AxisY);
        double tuZ = (_cosRot * eaZ) + (_sinRot * AxisZ);
        double tvX = (-_sinRot * eaX) + (_cosRot * AxisX);
        double tvY = (-_sinRot * eaY) + (_cosRot * AxisY);
        double tvZ = (-_sinRot * eaZ) + (_cosRot * AxisZ);

        coords = new CylinderUnrolledCoordinates(
            theta,
            arcLengthMm,
            axialMm,
            u,
            v,
            tuX,
            tuY,
            tuZ,
            tvX,
            tvY,
            tvZ);
        return true;
    }

    /// <summary>
    /// Projects a world point, evaluates displacement on <paramref name="processedField"/>, and applies
    /// <c>Phi = P0 + D * N0</c> using the supplied oriented source normal <c>N0</c>.
    /// </summary>
    internal bool TryEvaluatePoint(
        TextureField processedField,
        double px,
        double py,
        double pz,
        double nx,
        double ny,
        double nz,
        TextureNeutral neutral,
        double height,
        out CylinderEvaluatedPoint result,
        double? referenceTheta = null)
    {
        result = default;
        if (!TryProjectPoint(px, py, pz, out CylinderUnrolledCoordinates coords, referenceTheta))
        {
            return false;
        }

        return TryEvaluateDisplacedPosition(
            processedField,
            px,
            py,
            pz,
            nx,
            ny,
            nz,
            coords,
            neutral,
            height,
            out result);
    }

    /// <summary>
    /// Evaluates the local first fundamental form of the cylindrical parameterization <c>P(a, b)</c>
    /// constructed by this frame, confirming isometric unit stretch and orthogonality.
    /// </summary>
    internal CylinderIsometricMetric ComputeIsometricMetricCheck(double theta)
    {
        if (!double.IsFinite(theta))
        {
            throw new ArgumentOutOfRangeException(nameof(theta), theta, "Theta must be finite.");
        }

        ComputeCircumferentialTangent(theta, out double daX, out double daY, out double daZ);
        double dbX = AxisX;
        double dbY = AxisY;
        double dbZ = AxisZ;

        double e = SpatialProjection.Dot(daX, daY, daZ, daX, daY, daZ);
        double f = SpatialProjection.Dot(daX, daY, daZ, dbX, dbY, dbZ);
        double g = SpatialProjection.Dot(dbX, dbY, dbZ, dbX, dbY, dbZ);

        double stretchA = Math.Sqrt(e);
        double stretchB = Math.Sqrt(g);
        double trace = e + g;
        double diff = e - g;
        double disc = Math.Sqrt((diff * diff) + (4.0 * f * f));
        double lambdaMax = 0.5 * (trace + disc);
        double lambdaMin = Math.Max(0.0, 0.5 * (trace - disc));
        double anisotropyRatio = lambdaMin > 0.0 ? Math.Sqrt(lambdaMax / lambdaMin) : double.PositiveInfinity;
        double sinShear = stretchA > 0.0 && stretchB > 0.0
            ? Math.Clamp(Math.Abs(f) / (stretchA * stretchB), 0.0, 1.0)
            : 1.0;
        double shearDegrees = Math.Asin(sinShear) * (180.0 / Math.PI);

        return new CylinderIsometricMetric(stretchA, stretchB, f, anisotropyRatio, shearDegrees);
    }

    internal bool TryComputeIsometricMetricCheck(
        double px,
        double py,
        double pz,
        out CylinderIsometricMetric metric)
    {
        metric = default;
        if (!TryProjectPoint(px, py, pz, out CylinderUnrolledCoordinates coords))
        {
            return false;
        }

        metric = ComputeIsometricMetricCheck(coords.Theta);
        return true;
    }

    /// <summary>
    /// Classifies circumference seam commensurability without silently rescaling <see cref="SizeU"/> or
    /// <see cref="SizeV"/>.
    /// </summary>
    internal CylinderSeamAssessment AssessSeam(double tolerance = DefaultSeamTolerance)
    {
        if (!double.IsFinite(tolerance) || tolerance < 0.0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(tolerance),
                tolerance,
                "Tolerance must be finite and non-negative.");
        }

        double circumferenceMm = CircumferenceMm;
        if (!IsClosedCircumference)
        {
            return new CylinderSeamAssessment(
                CylinderSeamMode.OpenTrimmed,
                circumferenceMm,
                0.0,
                0.0,
                0.0,
                0.0,
                tolerance);
        }

        double deltaU = _cosRot * circumferenceMm / SizeU;
        double deltaV = -_sinRot * circumferenceMm / SizeV;
        double mismatchU = Math.Abs(deltaU - Math.Round(deltaU));
        double mismatchV = Math.Abs(deltaV - Math.Round(deltaV));
        CylinderSeamMode mode = mismatchU <= tolerance && mismatchV <= tolerance
            ? CylinderSeamMode.Commensurate
            : CylinderSeamMode.NonCommensurate;

        return new CylinderSeamAssessment(
            mode,
            circumferenceMm,
            deltaU,
            deltaV,
            mismatchU,
            mismatchV,
            tolerance);
    }

    internal bool TryProjectTriangle(
        double ax, double ay, double az,
        double bx, double by, double bz,
        double cx, double cy, double cz,
        out CylinderUnrolledCoordinates coordsA,
        out CylinderUnrolledCoordinates coordsB,
        out CylinderUnrolledCoordinates coordsC,
        double? patchReferenceTheta = null) =>
        CylinderMeshGrid.TryProjectTriangle(
            this, ax, ay, az, bx, by, bz, cx, cy, cz,
            out coordsA, out coordsB, out coordsC, patchReferenceTheta);

    internal bool TrySampleTriangleBarycentric(
        TextureField processedField,
        double ax, double ay, double az,
        double bx, double by, double bz,
        double cx, double cy, double cz,
        double wA, double wB, double wC,
        TextureNeutral neutral,
        double height,
        out CylinderUnrolledCoordinates coordinates,
        out double displacement,
        double? patchReferenceTheta = null) =>
        CylinderMeshGrid.TrySampleTriangleBarycentric(
            this, processedField, ax, ay, az, bx, by, bz, cx, cy, cz,
            wA, wB, wC, neutral, height, out coordinates, out displacement, patchReferenceTheta);

    internal bool TryBuildSeamSplitGrid(
        int uSegments,
        int vSegments,
        [NotNullWhen(true)] out CylinderMeshGrid? grid,
        out string? failureReason,
        double? axialStartMm = null,
        double? axialEndMm = null,
        double? thetaStart = null,
        double? thetaEnd = null,
        bool inwardNormal = false) =>
        CylinderMeshGrid.TryBuildSeamSplitGrid(
            this, uSegments, vSegments, out grid, out failureReason,
            axialStartMm, axialEndMm, thetaStart, thetaEnd, inwardNormal);

    private void ComputeCircumferentialTangent(double theta, out double eaX, out double eaY, out double eaZ)
    {
        double sinTheta = Math.Sin(theta);
        double cosTheta = Math.Cos(theta);
        eaX = (-sinTheta * XcX) + (cosTheta * YcX);
        eaY = (-sinTheta * XcY) + (cosTheta * YcY);
        eaZ = (-sinTheta * XcZ) + (cosTheta * YcZ);
    }

}
