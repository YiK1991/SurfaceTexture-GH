using System;
using System.Diagnostics.CodeAnalysis;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Validates geometric cylinder inputs and constructs canonical <see cref="CylinderMappingFrame"/> instances.</summary>
internal static class CylinderMappingFrameFactory
{
    private const double ParallelAxisTolerance = 1e-10;

    /// <summary>
    /// Constructs a cylinder isometric mapping frame using a <see cref="SpatialProjectionPlacement"/> for
    /// Placement Plane origin/axes and physical texture placement parameters.
    /// </summary>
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
        TryCreate(
            centerX,
            centerY,
            centerZ,
            axisX,
            axisY,
            axisZ,
            radius,
            isClosedCircumference,
            placement.OriginX,
            placement.OriginY,
            placement.OriginZ,
            placement.XAxisX,
            placement.XAxisY,
            placement.XAxisZ,
            placement.YAxisX,
            placement.YAxisY,
            placement.YAxisZ,
            placement.ZAxisX,
            placement.ZAxisY,
            placement.ZAxisZ,
            placement.PeriodU,
            placement.PeriodV,
            placement.RotationRadians,
            placement.OffsetU,
            placement.OffsetV,
            out frame,
            out failureReason,
            thetaMin,
            thetaMax,
            axialMinMm,
            axialMaxMm);

    /// <summary>
    /// Validates and builds an analytical right circular cylinder mapping frame anchored to a Placement Plane.
    /// Rejects non-positive radius, degenerate axes, non-finite inputs, or invalid bounds without fallback to
    /// general surfaces of revolution.
    /// </summary>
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
        double? axialMaxMm = null)
    {
        frame = null;
        failureReason = null;

        if (!SpatialProjection.AllFinite(centerX, centerY, centerZ) ||
            !SpatialProjection.AllFinite(planeOriginX, planeOriginY, planeOriginZ) ||
            !double.IsFinite(rotationRadians) ||
            !double.IsFinite(offsetU) ||
            !double.IsFinite(offsetV))
        {
            failureReason = "Cylinder origin, placement origin, rotation, and offsets must be finite.";
            return false;
        }

        if (!double.IsFinite(radius) || radius <= 0.0)
        {
            failureReason = "Cylinder radius must be finite and greater than zero.";
            return false;
        }

        if (!double.IsFinite(sizeU) || sizeU <= 0.0 || !double.IsFinite(sizeV) || sizeV <= 0.0)
        {
            failureReason = "Physical texture SizeU and SizeV must be finite and greater than zero.";
            return false;
        }

        if (!TryNormalize(axisX, axisY, axisZ, out double zcx, out double zcy, out double zcz))
        {
            failureReason = "Cylinder axis must be finite and non-degenerate.";
            return false;
        }

        if (!TryValidatePair(thetaMin, thetaMax, "theta", out failureReason) ||
            !TryValidatePair(axialMinMm, axialMaxMm, "axial", out failureReason))
        {
            return false;
        }

        if (thetaMin.HasValue && thetaMax.HasValue)
        {
            double span = thetaMax.Value - thetaMin.Value;
            if (span > CylinderMappingFrame.TwoPi + 1e-9)
            {
                failureReason = "Cylinder angular trim span must not exceed 2*pi.";
                return false;
            }

            if (isClosedCircumference && span < CylinderMappingFrame.TwoPi - 1e-6)
            {
                failureReason = "Closed circumference cylinder cannot have angular trim span less than 2*pi.";
                return false;
            }
        }

        if (!TryNormalize(planeXX, planeXY, planeXZ, out double pxx, out double pxy, out double pxz) ||
            !TryNormalize(planeYX, planeYY, planeYZ, out double pyx, out double pyy, out double pyz) ||
            !TryNormalize(planeZX, planeZY, planeZZ, out double pzx, out double pzy, out double pzz))
        {
            failureReason = "Placement plane axes must be finite and non-degenerate.";
            return false;
        }

        if (!TryProjectOrthogonalToAxis(pxx, pxy, pxz, zcx, zcy, zcz, out double xcx, out double xcy, out double xcz) &&
            !TryProjectOrthogonalToAxis(pyx, pyy, pyz, zcx, zcy, zcz, out xcx, out xcy, out xcz) &&
            !TryProjectOrthogonalToAxis(pzx, pzy, pzz, zcx, zcy, zcz, out xcx, out xcy, out xcz))
        {
            failureReason = "Placement plane axes are collinear with the cylinder axis.";
            return false;
        }

        double rawYcX = (zcy * xcz) - (zcz * xcy);
        double rawYcY = (zcz * xcx) - (zcx * xcz);
        double rawYcZ = (zcx * xcy) - (zcy * xcx);
        if (!TryNormalize(rawYcX, rawYcY, rawYcZ, out double ycx, out double ycy, out double ycz))
        {
            failureReason = "Failed to construct right-handed cylindrical basis.";
            return false;
        }

        double axialOriginZ = SpatialProjection.Dot(
            planeOriginX - centerX,
            planeOriginY - centerY,
            planeOriginZ - centerZ,
            zcx,
            zcy,
            zcz);
        if (!double.IsFinite(axialOriginZ))
        {
            failureReason = "Axial placement origin is non-finite.";
            return false;
        }

        frame = new CylinderMappingFrame(
            centerX,
            centerY,
            centerZ,
            zcx,
            zcy,
            zcz,
            xcx,
            xcy,
            xcz,
            ycx,
            ycy,
            ycz,
            radius,
            isClosedCircumference,
            axialOriginZ,
            sizeU,
            sizeV,
            rotationRadians,
            offsetU,
            offsetV,
            thetaMin,
            thetaMax,
            axialMinMm,
            axialMaxMm);
        return true;
    }

    private static bool TryProjectOrthogonalToAxis(
        double vx,
        double vy,
        double vz,
        double zcx,
        double zcy,
        double zcz,
        out double rx,
        out double ry,
        out double rz)
    {
        double parallel = SpatialProjection.Dot(vx, vy, vz, zcx, zcy, zcz);
        double px = vx - (parallel * zcx);
        double py = vy - (parallel * zcy);
        double pz = vz - (parallel * zcz);
        double len = Math.Sqrt((px * px) + (py * py) + (pz * pz));
        if (!double.IsFinite(len) || len <= ParallelAxisTolerance)
        {
            rx = 0.0;
            ry = 0.0;
            rz = 0.0;
            return false;
        }

        rx = px / len;
        ry = py / len;
        rz = pz / len;
        return true;
    }

    internal static bool TryValidatePair(double? min, double? max, string label, out string? failureReason)
    {
        failureReason = null;
        if (min.HasValue != max.HasValue)
        {
            failureReason = $"Both {label} min and max bounds must be provided together.";
            return false;
        }

        if (min.HasValue && max.HasValue)
        {
            if (!double.IsFinite(min.Value) || !double.IsFinite(max.Value) || max.Value <= min.Value)
            {
                failureReason = $"Cylinder {label} trim bounds must be finite with max > min.";
                return false;
            }
        }

        return true;
    }

    internal static bool TryNormalize(
        double x,
        double y,
        double z,
        out double ux,
        out double uy,
        out double uz)
    {
        ux = 0.0;
        uy = 0.0;
        uz = 0.0;
        if (!SpatialProjection.AllFinite(x, y, z))
        {
            return false;
        }

        double length = Math.Sqrt((x * x) + (y * y) + (z * z));
        if (!double.IsFinite(length) || length <= CylinderMappingFrame.AxisDegeneracyTolerance)
        {
            return false;
        }

        ux = x / length;
        uy = y / length;
        uz = z / length;
        return SpatialProjection.AllFinite(ux, uy, uz);
    }
}
