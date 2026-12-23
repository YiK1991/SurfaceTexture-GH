using System;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;

namespace SurfaceTexture.Grasshopper.Core;

internal enum CylinderSeamMode
{
    OpenTrimmed,
    Commensurate,
    NonCommensurate,
}

internal readonly record struct CylinderSeamAssessment(
    CylinderSeamMode Mode,
    double CircumferenceMm,
    double DeltaU,
    double DeltaV,
    double MismatchU,
    double MismatchV,
    double Tolerance)
{
    internal bool IsCommensurate => Mode == CylinderSeamMode.Commensurate;
}

internal readonly record struct CylinderUnrolledCoordinates(
    double Theta,
    double ArcLengthMm,
    double AxialMm,
    double U,
    double V,
    double TangentUX,
    double TangentUY,
    double TangentUZ,
    double TangentVX,
    double TangentVY,
    double TangentVZ);

internal readonly record struct CylinderIsometricMetric(
    double StretchA,
    double StretchB,
    double DotAB,
    double AnisotropyRatio,
    double ShearDegrees);

internal readonly record struct CylinderEvaluatedPoint(
    CylinderUnrolledCoordinates Coordinates,
    double Displacement,
    double DisplacedX,
    double DisplacedY,
    double DisplacedZ,
    double UnitNormalX,
    double UnitNormalY,
    double UnitNormalZ);

internal readonly record struct CylinderGridVertex(
    double Px,
    double Py,
    double Pz,
    double Nx,
    double Ny,
    double Nz,
    CylinderUnrolledCoordinates Coordinates);

/// <summary>
/// A seam-split cylindrical surface grid carrying duplicate seam vertices at <c>theta = -pi</c> and
/// <c>theta = +pi</c> with identical source positions/normals and unwrapped coordinates.
/// </summary>
internal sealed class CylinderMeshGrid
{
    internal CylinderMeshGrid(
        int uSegments,
        int vSegments,
        CylinderGridVertex[] vertices,
        (int A, int B, int C)[] triangles)
    {
        USegments = uSegments;
        VSegments = vSegments;
        Vertices = Array.AsReadOnly(vertices);
        Triangles = Array.AsReadOnly(triangles);
    }

    internal int USegments { get; }

    internal int VSegments { get; }

    internal int RowStride => USegments + 1;

    internal IReadOnlyList<CylinderGridVertex> Vertices { get; }

    internal IReadOnlyList<(int A, int B, int C)> Triangles { get; }

    internal CylinderGridVertex GetVertex(int uIndex, int vIndex) =>
        Vertices[(vIndex * RowStride) + uIndex];

    internal double MaxAbsDeltaTheta()
    {
        double maxDelta = 0.0;
        foreach ((int a, int b, int c) in Triangles)
        {
            double ta = Vertices[a].Coordinates.Theta;
            double tb = Vertices[b].Coordinates.Theta;
            double tc = Vertices[c].Coordinates.Theta;
            maxDelta = Math.Max(maxDelta, Math.Abs(ta - tb));
            maxDelta = Math.Max(maxDelta, Math.Abs(tb - tc));
            maxDelta = Math.Max(maxDelta, Math.Abs(tc - ta));
        }

        return maxDelta;
    }

    /// <summary>
    /// Unwraps a 3D cylindrical triangle's three vertices around one shared reference angle (either
    /// caller-supplied for a patch or derived from the triangle's radial centroid) so triangles crossing
    /// <c>+-pi</c> never suffer a <c>2*pi</c> wrap jump.
    /// </summary>
    internal static bool TryProjectTriangle(
        CylinderMappingFrame frame,
        double ax,
        double ay,
        double az,
        double bx,
        double by,
        double bz,
        double cx,
        double cy,
        double cz,
        out CylinderUnrolledCoordinates coordsA,
        out CylinderUnrolledCoordinates coordsB,
        out CylinderUnrolledCoordinates coordsC,
        double? patchReferenceTheta = null)
    {
        coordsA = default;
        coordsB = default;
        coordsC = default;

        if (!SpatialProjection.AllFinite(ax, ay, az) ||
            !SpatialProjection.AllFinite(bx, by, bz) ||
            !SpatialProjection.AllFinite(cx, cy, cz) ||
            (patchReferenceTheta.HasValue && !double.IsFinite(patchReferenceTheta.Value)))
        {
            return false;
        }

        double refTheta;
        double? effectivePatchReferenceTheta = patchReferenceTheta ?? frame.DefaultTrimmedReferenceTheta;
        if (effectivePatchReferenceTheta.HasValue)
        {
            refTheta = effectivePatchReferenceTheta.Value;
        }
        else
        {
            double mx = ((ax + bx + cx) / 3.0) - frame.CenterX;
            double my = ((ay + by + cy) / 3.0) - frame.CenterY;
            double mz = ((az + bz + cz) / 3.0) - frame.CenterZ;
            double localX = SpatialProjection.Dot(mx, my, mz, frame.XcX, frame.XcY, frame.XcZ);
            double localY = SpatialProjection.Dot(mx, my, mz, frame.YcX, frame.YcY, frame.YcZ);
            if (Math.Sqrt((localX * localX) + (localY * localY)) > CylinderMappingFrame.AxisDegeneracyTolerance)
            {
                refTheta = Math.Atan2(localY, localX);
            }
            else if (frame.TryProjectPoint(ax, ay, az, out CylinderUnrolledCoordinates fallbackA))
            {
                refTheta = fallbackA.Theta;
            }
            else
            {
                return false;
            }
        }

        return frame.TryProjectPoint(ax, ay, az, out coordsA, refTheta) &&
               frame.TryProjectPoint(bx, by, bz, out coordsB, refTheta) &&
               frame.TryProjectPoint(cx, cy, cz, out coordsC, refTheta);
    }

    /// <summary>
    /// Unwraps a triangle on the cylinder and evaluates continuous isometric coordinates and displacement
    /// at barycentric weights <c>(wA, wB, wC)</c>.
    /// </summary>
    internal static bool TrySampleTriangleBarycentric(
        CylinderMappingFrame frame,
        TextureField processedField,
        double ax,
        double ay,
        double az,
        double bx,
        double by,
        double bz,
        double cx,
        double cy,
        double cz,
        double wA,
        double wB,
        double wC,
        TextureNeutral neutral,
        double height,
        out CylinderUnrolledCoordinates coordinates,
        out double displacement,
        double? patchReferenceTheta = null)
    {
        coordinates = default;
        displacement = 0.0;
        if (!SpatialProjection.AllFinite(wA, wB, wC) ||
            !TryProjectTriangle(frame, 
                ax, ay, az,
                bx, by, bz,
                cx, cy, cz,
                out CylinderUnrolledCoordinates cA,
                out CylinderUnrolledCoordinates cB,
                out CylinderUnrolledCoordinates cC,
                patchReferenceTheta))
        {
            return false;
        }

        double theta = (wA * cA.Theta) + (wB * cB.Theta) + (wC * cC.Theta);
        double axialMm = (wA * cA.AxialMm) + (wB * cB.AxialMm) + (wC * cC.AxialMm);
        return frame.TryProjectThetaAxial(theta, axialMm, out coordinates) &&
               CylinderMappingFrame.TryEvaluateSample(processedField, coordinates.U, coordinates.V, neutral, height, out displacement);
    }

    /// <summary>
    /// Builds a seam-safe cylindrical triangle grid. When closed around <c>2*pi</c>, emits duplicate seam
    /// vertices at <c>theta = -pi</c> and <c>theta = +pi</c> with bit-identical source positions and
    /// normals and unwrapped <c>[-pi, +pi]</c> coordinates so no triangle ever wraps backward across the seam.
    /// </summary>
    internal static bool TryBuildSeamSplitGrid(
        CylinderMappingFrame frame,
        int uSegments,
        int vSegments,
        [NotNullWhen(true)] out CylinderMeshGrid? grid,
        out string? failureReason,
        double? axialStartMm = null,
        double? axialEndMm = null,
        double? thetaStart = null,
        double? thetaEnd = null,
        bool inwardNormal = false)
    {
        grid = null;
        failureReason = null;

        if (!TryResolveGridRange(frame, 
                axialStartMm, axialEndMm, frame.AxialMinMm, frame.AxialMaxMm, "axial",
                out double resolvedAxialStart, out double resolvedAxialEnd, out failureReason))
        {
            return false;
        }

        double resolvedThetaStart;
        double resolvedThetaEnd;
        if (thetaStart.HasValue || thetaEnd.HasValue || (frame.ThetaMin.HasValue && frame.ThetaMax.HasValue))
        {
            if (!TryResolveGridRange(frame, 
                    thetaStart, thetaEnd, frame.ThetaMin, frame.ThetaMax, "theta",
                    out resolvedThetaStart, out resolvedThetaEnd, out failureReason))
            {
                return false;
            }
        }
        else if (frame.IsClosedCircumference)
        {
            resolvedThetaStart = -Math.PI;
            resolvedThetaEnd = Math.PI;
        }
        else
        {
            failureReason = "Angular bounds are required to build a grid on an open trimmed cylinder.";
            return false;
        }

        double thetaSpan = resolvedThetaEnd - resolvedThetaStart;
        if (thetaSpan > CylinderMappingFrame.TwoPi + 1e-9)
        {
            failureReason = "Grid angular span must not exceed 2*pi.";
            return false;
        }

        bool isFullSeamSplit = frame.IsClosedCircumference && Math.Abs(thetaSpan - CylinderMappingFrame.TwoPi) <= 1e-9;
        int minUSegments = isFullSeamSplit ? 3 : 1;
        if (uSegments < minUSegments || vSegments < 1)
        {
            failureReason = $"Grid requires uSegments >= {minUSegments} and vSegments >= 1.";
            return false;
        }

        int stride = uSegments + 1;
        var vertices = new CylinderGridVertex[stride * (vSegments + 1)];
        double normalSign = inwardNormal ? -1.0 : 1.0;

        for (int u = 0; u <= uSegments; u++)
        {
            double uT = u / (double)uSegments;
            double theta = resolvedThetaStart + (thetaSpan * uT);
            if (isFullSeamSplit)
            {
                if (u == 0)
                {
                    theta = resolvedThetaStart;
                }
                else if (u == uSegments)
                {
                    theta = resolvedThetaStart + CylinderMappingFrame.TwoPi;
                }
            }

            double cosTheta;
            double sinTheta;
            if (isFullSeamSplit && (u == 0 || u == uSegments))
            {
                // Exact coincident seam position and normal for both seam edges (resolvedThetaStart and +2*pi).
                if (Math.Abs(resolvedThetaStart + Math.PI) <= 1e-12)
                {
                    cosTheta = -1.0;
                    sinTheta = 0.0;
                }
                else
                {
                    cosTheta = Math.Cos(resolvedThetaStart);
                    sinTheta = Math.Sin(resolvedThetaStart);
                }
            }
            else
            {
                cosTheta = Math.Cos(theta);
                sinTheta = Math.Sin(theta);
            }

            double radX = (cosTheta * frame.XcX) + (sinTheta * frame.YcX);
            double radY = (cosTheta * frame.XcY) + (sinTheta * frame.YcY);
            double radZ = (cosTheta * frame.XcZ) + (sinTheta * frame.YcZ);
            double nx = normalSign * radX;
            double ny = normalSign * radY;
            double nz = normalSign * radZ;

            for (int v = 0; v <= vSegments; v++)
            {
                double vT = v / (double)vSegments;
                double axialMm = resolvedAxialStart + ((resolvedAxialEnd - resolvedAxialStart) * vT);
                double worldAxial = axialMm + frame.AxialOriginZ;

                double px = frame.CenterX + (frame.Radius * radX) + (worldAxial * frame.AxisX);
                double py = frame.CenterY + (frame.Radius * radY) + (worldAxial * frame.AxisY);
                double pz = frame.CenterZ + (frame.Radius * radZ) + (worldAxial * frame.AxisZ);

                if (!frame.TryProjectThetaAxial(theta, axialMm, out CylinderUnrolledCoordinates coords))
                {
                    failureReason = "Failed to project cylinder grid vertex coordinates.";
                    return false;
                }

                vertices[(v * stride) + u] = new CylinderGridVertex(px, py, pz, nx, ny, nz, coords);
            }
        }

        var triangles = new (int A, int B, int C)[2 * uSegments * vSegments];
        int triIndex = 0;
        for (int v = 0; v < vSegments; v++)
        {
            for (int u = 0; u < uSegments; u++)
            {
                int i00 = (v * stride) + u;
                int i10 = i00 + 1;
                int i01 = i00 + stride;
                int i11 = i01 + 1;

                if (!inwardNormal)
                {
                    triangles[triIndex++] = (i00, i10, i11);
                    triangles[triIndex++] = (i00, i11, i01);
                }
                else
                {
                    triangles[triIndex++] = (i00, i11, i10);
                    triangles[triIndex++] = (i00, i01, i11);
                }
            }
        }

        grid = new CylinderMeshGrid(uSegments, vSegments, vertices, triangles);
        return true;
    }

    private static bool TryResolveGridRange(

        CylinderMappingFrame frame,
        double? overrideStart,
        double? overrideEnd,
        double? frameMin,
        double? frameMax,
        string label,
        out double start,
        out double end,
        out string? failureReason)
    {
        start = 0.0;
        end = 0.0;
        failureReason = null;

        if (overrideStart.HasValue || overrideEnd.HasValue)
        {
            if (!CylinderMappingFrameFactory.TryValidatePair(overrideStart, overrideEnd, label, out failureReason))
            {
                return false;
            }

            start = overrideStart!.Value;
            end = overrideEnd!.Value;
            return true;
        }

        if (frameMin.HasValue && frameMax.HasValue)
        {
            start = frameMin.Value;
            end = frameMax.Value;
            return true;
        }

        failureReason = $"Cylinder {label} bounds must be provided.";
        return false;
    }
}
