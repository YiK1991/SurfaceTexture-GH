using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>
/// Blended-plane sampling, tilted-triangle error assessment, and single-chart upper-bound evaluation
/// backing <see cref="PlanarMeshAccuracyAudit"/> and <see cref="TiltedPlanarMeshRefiner"/>.
/// </summary>
internal static class PlanarTriangleErrorBounds
{
    internal static bool TrySampleBlendedAtPoint(
        in SpatialProjectionPlacement placement,
        Vector3d unitNormal,
        SpatialProjectionField field,
        TextureNeutral neutral,
        double height,
        Point3d p,
        out SpatialProjectionCoordinates coords,
        out double displacement)
    {
        displacement = 0.0;
        return SpatialProjection.TryProject(
                   placement, p.X, p.Y, p.Z, unitNormal.X, unitNormal.Y, unitNormal.Z, out coords) &&
               field.TryDisplacement(coords, neutral, height, out displacement);
    }

    internal static bool TryAssessTiltedTriangleBlendedError(
        in SpatialProjectionPlacement placement,
        Vector3d unitNormal,
        SpatialProjectionField field,
        DemandFieldIndex? fieldIndex,
        TextureNeutral neutral,
        double height,
        double allowanceModelUnits,
        IReadOnlyList<(Point3d P0, Point2d SurfaceUv)> vertices,
        IReadOnlyList<(SpatialProjectionCoordinates Coords, double TotalDisp)> vertSamples,
        (int A, int B, int C) tri,
        bool computeBoundIfObservedPasses,
        out TiltedTriangleAssessment assessment)
    {
        assessment = default;
        DemandFieldIndex.ValidateForField(fieldIndex, field.ProcessedTexture, nameof(fieldIndex));
        Point3d pa = vertices[tri.A].P0;
        Point3d pb = vertices[tri.B].P0;
        Point3d pc = vertices[tri.C].P0;
        (SpatialProjectionCoordinates ca, double da) = vertSamples[tri.A];
        (SpatialProjectionCoordinates cb, double db) = vertSamples[tri.B];
        (SpatialProjectionCoordinates cc, double dc) = vertSamples[tri.C];

        Point3d mAB = 0.5 * (pa + pb);
        Point3d mBC = 0.5 * (pb + pc);
        Point3d mCA = 0.5 * (pc + pa);
        Point3d centroid = (pa + pb + pc) / 3.0;

        if (!TrySampleBlendedAtPoint(placement, unitNormal, field, neutral, height, mAB, out _, out double dAB) ||
            !TrySampleBlendedAtPoint(placement, unitNormal, field, neutral, height, mBC, out _, out double dBC) ||
            !TrySampleBlendedAtPoint(placement, unitNormal, field, neutral, height, mCA, out _, out double dCA) ||
            !TrySampleBlendedAtPoint(placement, unitNormal, field, neutral, height, centroid, out _, out double dCent))
        {
            return false;
        }

        double observedMm = Math.Max(
            Math.Max(Math.Abs(dAB - (0.5 * (da + db))), Math.Abs(dBC - (0.5 * (db + dc)))),
            Math.Max(Math.Abs(dCA - (0.5 * (dc + da))), Math.Abs(dCent - ((da + db + dc) / 3.0))));

        if (observedMm > allowanceModelUnits || !computeBoundIfObservedPasses)
        {
            assessment = new TiltedTriangleAssessment(
                Assessed: true,
                Certified: false,
                ObservedMm: observedMm,
                BoundMm: double.PositiveInfinity);
            return true;
        }

        double boundMm;
        if (Math.Abs(height) <= 1e-15)
        {
            boundMm = 0.0;
        }
        else if (fieldIndex is not null)
        {
            boundMm = ComputeBlendedTriangleUpperBoundMm(
                fieldIndex, height, allowanceModelUnits, ca, cb, cc);
        }
        else
        {
            TextureField tex = field.ProcessedTexture;
            tex.SampleRepeatRange(0.0, 1.0, 0.0, 1.0, out double gMin, out double gMax);
            if (gMax <= gMin)
            {
                boundMm = 0.0;
            }
            else
            {
                throw new ArgumentNullException(
                    nameof(fieldIndex),
                    "A non-null DemandFieldIndex is required to certify non-constant non-zero-height tilted triangles.");
            }
        }

        bool certified = double.IsFinite(boundMm) && boundMm <= allowanceModelUnits;
        assessment = new TiltedTriangleAssessment(
            Assessed: true,
            Certified: certified,
            ObservedMm: observedMm,
            BoundMm: boundMm);
        return true;
    }

    internal static bool TryEvaluateModifiedPlanarTriangle(
        in SpatialProjectionPlacement placement,
        Vector3d unitNormal,
        SpatialProjectionField field,
        DemandFieldIndex? fieldIndex,
        bool isConstantOrZeroHeight,
        TextureNeutral neutral,
        double height,
        double allowanceModelUnits,
        Point3d[] prePts,
        Point3d[] postPts,
        bool[] vertSampleOk,
        bool[]? vertMultiFace,
        SpatialProjectionCoordinates[] vertCoords,
        double[] vertDNom,
        int ia,
        int ib,
        int ic,
        double cornerAlterTol,
        out double observedMm,
        out double boundMm,
        out bool certified,
        out bool cornerShifted)
    {
        observedMm = 0.0;
        boundMm = double.PositiveInfinity;
        certified = false;
        cornerShifted = false;

        Point3d p0A = prePts[ia];
        Point3d p0B = prePts[ib];
        Point3d p0C = prePts[ic];
        SpatialProjectionPlacement localPlacement = placement;

        bool TryGetVertexSample(int vi, in Point3d p0, out SpatialProjectionCoordinates coords, out double dNom)
        {
            if (vertMultiFace is null || !vertMultiFace[vi])
            {
                if (!vertSampleOk[vi])
                {
                    coords = default;
                    dNom = 0.0;
                    return false;
                }

                coords = vertCoords[vi];
                dNom = vertDNom[vi];
                return true;
            }

            return TrySampleBlendedAtPoint(localPlacement, unitNormal, field, neutral, height, p0, out coords, out dNom);
        }

        if (!TryGetVertexSample(ia, p0A, out SpatialProjectionCoordinates cA, out double dA) ||
            !TryGetVertexSample(ib, p0B, out SpatialProjectionCoordinates cB, out double dB) ||
            !TryGetVertexSample(ic, p0C, out SpatialProjectionCoordinates cC, out double dC))
        {
            return false;
        }

        Point3d yA = postPts[ia];
        Point3d yB = postPts[ib];
        Point3d yC = postPts[ic];

        Point3d phiA = p0A + (dA * unitNormal);
        Point3d phiB = p0B + (dB * unitNormal);
        Point3d phiC = p0C + (dC * unitNormal);

        Vector3d errA = yA - phiA;
        Vector3d errB = yB - phiB;
        Vector3d errC = yC - phiC;

        static void Decompose(Vector3d err, Vector3d n, out Vector3d tan, out double normAbs, out double tanLen, out double vecErr)
        {
            double en = err * n;
            tan = err - (en * n);
            normAbs = Math.Abs(en);
            tanLen = tan.Length;
            vecErr = err.Length;
        }

        Decompose(errA, unitNormal, out _, out double normA, out double tanA, out double cornerErrA);
        Decompose(errB, unitNormal, out _, out double normB, out double tanB, out double cornerErrB);
        Decompose(errC, unitNormal, out _, out double normC, out double tanC, out double cornerErrC);

        double maxTan = Math.Max(tanA, Math.Max(tanB, tanC));
        double maxNorm = Math.Max(normA, Math.Max(normB, normC));
        double maxCorner = Math.Max(cornerErrA, Math.Max(cornerErrB, cornerErrC));
        cornerShifted = maxCorner > cornerAlterTol;

        Point3d mAB = 0.5 * (p0A + p0B);
        Point3d mBC = 0.5 * (p0B + p0C);
        Point3d mCA = 0.5 * (p0C + p0A);
        Point3d cent = (p0A + p0B + p0C) / 3.0;

        if (!TrySampleBlendedAtPoint(placement, unitNormal, field, neutral, height, mAB, out _, out double dAB) ||
            !TrySampleBlendedAtPoint(placement, unitNormal, field, neutral, height, mBC, out _, out double dBC) ||
            !TrySampleBlendedAtPoint(placement, unitNormal, field, neutral, height, mCA, out _, out double dCA) ||
            !TrySampleBlendedAtPoint(placement, unitNormal, field, neutral, height, cent, out _, out double dCent))
        {
            return false;
        }

        double scalarObs = Math.Max(
            Math.Max(Math.Abs(dAB - (0.5 * (dA + dB))), Math.Abs(dBC - (0.5 * (dB + dC)))),
            Math.Max(Math.Abs(dCA - (0.5 * (dC + dA))), Math.Abs(dCent - ((dA + dB + dC) / 3.0))));

        double eAB = (0.5 * (yA + yB)).DistanceTo(mAB + (dAB * unitNormal));
        double eBC = (0.5 * (yB + yC)).DistanceTo(mBC + (dBC * unitNormal));
        double eCA = (0.5 * (yC + yA)).DistanceTo(mCA + (dCA * unitNormal));
        double eCent = ((yA + yB + yC) / 3.0).DistanceTo(cent + (dCent * unitNormal));

        observedMm = Math.Max(maxCorner, Math.Max(Math.Max(eAB, eBC), Math.Max(eCA, eCent)));
        if (observedMm > allowanceModelUnits || scalarObs > allowanceModelUnits)
        {
            return true;
        }

        double scalarBound;
        if (isConstantOrZeroHeight)
        {
            scalarBound = 0.0;
        }
        else
        {
            ArgumentNullException.ThrowIfNull(fieldIndex);
            scalarBound = ComputeBlendedTriangleUpperBoundMm(fieldIndex, height, allowanceModelUnits, cA, cB, cC);
        }
        if (!double.IsFinite(scalarBound))
        {
            return true;
        }

        boundMm = Math.Sqrt((maxTan * maxTan) + ((scalarBound + maxNorm) * (scalarBound + maxNorm)));
        certified = double.IsFinite(boundMm) && boundMm <= allowanceModelUnits;
        return true;
    }

    private static double ComputeBlendedTriangleUpperBoundMm(
        DemandFieldIndex fieldIndex,
        double height,
        double allowanceModelUnits,
        in SpatialProjectionCoordinates ca,
        in SpatialProjectionCoordinates cb,
        in SpatialProjectionCoordinates cc)
    {
        TextureField tex = fieldIndex.Field;
        double totalBoundMm = 0.0;

        totalBoundMm += ComputeSingleChartTriangleBoundMm(
            fieldIndex, tex, ca.Wz * height, allowanceModelUnits,
            ca.Uxy, ca.Vxy, cb.Uxy, cb.Vxy, cc.Uxy, cc.Vxy);
        totalBoundMm += ComputeSingleChartTriangleBoundMm(
            fieldIndex, tex, ca.Wy * height, allowanceModelUnits,
            ca.Uxz, ca.Vxz, cb.Uxz, cb.Vxz, cc.Uxz, cc.Vxz);
        totalBoundMm += ComputeSingleChartTriangleBoundMm(
            fieldIndex, tex, ca.Wx * height, allowanceModelUnits,
            ca.Uyz, ca.Vyz, cb.Uyz, cb.Vyz, cc.Uyz, cc.Vyz);

        return totalBoundMm;
    }

    private static double ComputeSingleChartTriangleBoundMm(
        DemandFieldIndex fieldIndex,
        TextureField tex,
        double weightedHeight,
        double allowanceModelUnits,
        double u0,
        double v0,
        double u1,
        double v1,
        double u2,
        double v2)
    {
        double absH = Math.Abs(weightedHeight);
        if (absH <= 1e-15 || fieldIndex.GlobalAmplitude <= 0.0)
        {
            return 0.0;
        }

        double uMin = Math.Min(u0, Math.Min(u1, u2));
        double uMax = Math.Max(u0, Math.Max(u1, u2));
        double vMin = Math.Min(v0, Math.Min(v1, v2));
        double vMax = Math.Max(v0, Math.Max(v1, v2));

        tex.SampleRepeatRangeExact(uMin, uMax, vMin, vMax, out double minS, out double maxS, out _);
        double bestBoundMm = absH * Math.Max(0.0, maxS - minS);
        if (bestBoundMm <= 1e-12)
        {
            return bestBoundMm;
        }

        double epsU = 1e-11 * Math.Max(1.0, Math.Max(Math.Abs(uMin), Math.Abs(uMax)) * tex.Width);
        double epsV = 1e-11 * Math.Max(1.0, Math.Max(Math.Abs(vMin), Math.Abs(vMax)) * tex.Height);
        long haloIxLo = (long)Math.Floor((uMin * tex.Width) - 0.5 - epsU) - 1L;
        long haloIxHi = (long)Math.Floor((uMax * tex.Width) - 0.5 + epsU) + 2L;
        long haloIyLo = (long)Math.Floor((vMin * tex.Height) - 0.5 - epsV) - 1L;
        long haloIyHi = (long)Math.Floor((vMax * tex.Height) - 0.5 + epsV) + 2L;

        bool uniformU = fieldIndex.IsUniformAlongU(haloIxLo, haloIxHi, haloIyLo, haloIyHi);
        bool uniformV = fieldIndex.IsUniformAlongV(haloIxLo, haloIxHi, haloIyLo, haloIyHi);
        if (uniformU && uniformV)
        {
            return 0.0;
        }

        if (uniformU ^ uniformV)
        {
            // When S(u, v) depends on only one texture axis on the Catmull-Rom halo, S - L_T is affine along the
            // uniform axis, so its supremum over the 2D triangle is attained on its three boundary edges.
            bool variesAlongU = uniformV;
            double fixedCoord = variesAlongU ? vMin : uMin;
            double c0 = variesAlongU ? u0 : v0;
            double c1 = variesAlongU ? u1 : v1;
            double c2 = variesAlongU ? u2 : v2;
            if (DemandExact1DBound.TryComputeExact1DSegmentBoundMm(tex, variesAlongU, fixedCoord, c0, c1, absH, out double b01) &&
                DemandExact1DBound.TryComputeExact1DSegmentBoundMm(tex, variesAlongU, fixedCoord, c1, c2, absH, out double b12) &&
                DemandExact1DBound.TryComputeExact1DSegmentBoundMm(tex, variesAlongU, fixedCoord, c2, c0, absH, out double b20))
            {
                double exact1DBound = Math.Max(b01, Math.Max(b12, b20));
                if (exact1DBound < bestBoundMm)
                {
                    bestBoundMm = exact1DBound;
                }
            }
        }

        if (bestBoundMm > allowanceModelUnits &&
            PlanarTriangleCellRangeBound.TryComputeExactTriangleCellRangeBoundMm(tex, absH, u0, v0, u1, v1, u2, v2, out double triCellRangeBound) &&
            triCellRangeBound < bestBoundMm)
        {
            bestBoundMm = triCellRangeBound;
        }

        if (bestBoundMm <= 1e-12)
        {
            return bestBoundMm;
        }

        double effUMin = uniformU ? (Math.Floor((uMin * tex.Width) - 0.5) + 0.75) / tex.Width : uMin;
        double effUMax = uniformU ? effUMin : uMax;
        double effVMin = uniformV ? (Math.Floor((vMin * tex.Height) - 0.5) + 0.75) / tex.Height : vMin;
        double effVMax = uniformV ? effVMin : vMax;

        double spanU = effUMax - effUMin;
        double spanV = effVMax - effVMin;
        if (spanU <= 1.5 && spanV <= 1.5)
        {
            double safeUMax = spanU > 0.0 ? effUMax : effUMin + (1e-10 / tex.Width);
            double safeVMax = spanV > 0.0 ? effVMax : effVMin + (1e-10 / tex.Height);
            AffineHaloCertificate affine = TextureGeometryDemand.EvaluateAffineHaloCertificate(
                fieldIndex, effUMin, safeUMax, effVMin, safeVMax, weightedHeight, allowanceModelUnits);
            if (!affine.RejectedByRmsLowerBound && double.IsFinite(affine.BoundMm))
            {
                double maxCornerErr = 0.0;
                ReadOnlySpan<(double U, double V)> corners = stackalloc[] { (u0, v0), (u1, v1), (u2, v2) };
                for (int i = 0; i < corners.Length; i++)
                {
                    double s = tex.SampleRepeatSmooth(corners[i].U, corners[i].V);
                    double lin = affine.A0 + (affine.Au * (corners[i].U - affine.CenterU)) + (affine.Av * (corners[i].V - affine.CenterV));
                    double err = absH * Math.Abs(s - lin);
                    if (err > maxCornerErr) maxCornerErr = err;
                }

                double affineTriBound = affine.BoundMm + maxCornerErr;
                if (affineTriBound < bestBoundMm)
                {
                    bestBoundMm = affineTriBound;
                }
            }
        }

        if (bestBoundMm > 0.25 * allowanceModelUnits)
        {
            double xMin = (effUMin * tex.Width) - 0.5;
            double xMax = (effUMax * tex.Width) - 0.5;
            double yMin = (effVMin * tex.Height) - 0.5;
            double yMax = (effVMax * tex.Height) - 0.5;
            if ((xMax - xMin) <= 1.0 && (yMax - yMin) <= 1.0)
            {
                long ixLo = (long)Math.Floor(xMin);
                long ixHi = (long)Math.Floor(xMax);
                long iyLo = (long)Math.Floor(yMin);
                long iyHi = (long)Math.Floor(yMax);

                if (ixLo == ixHi && iyLo == iyHi)
                {
                    double xa = xMin;
                    double xb = xMax;
                    if (xb - xa < 1e-10)
                    {
                        if (xa + 1e-10 <= ixLo + 1.0) xb = xa + 1e-10;
                        else xa = xb - 1e-10;
                    }

                    double ya = yMin;
                    double yb = yMax;
                    if (yb - ya < 1e-10)
                    {
                        if (ya + 1e-10 <= iyLo + 1.0) yb = ya + 1e-10;
                        else ya = yb - 1e-10;
                    }

                    LocalPolynomialCertificate localCert = TextureGeometryDemand.EvaluateLocalPolynomialCertificate(
                        tex, (xa + 0.5) / tex.Width, (xb + 0.5) / tex.Width,
                        (ya + 0.5) / tex.Height, (yb + 0.5) / tex.Height, weightedHeight, allowanceModelUnits);
                    double localBound = 2.0 * localCert.BoundMm;
                    if (localBound < bestBoundMm) bestBoundMm = localBound;
                }
                else if (ixHi - ixLo <= 1 && iyHi - iyLo <= 1)
                {
                    double lipBound = PlanarTriangleCellRangeBound.ComputeSubTexelLipschitzBoundMm(
                        tex, absH, ixLo, ixHi, iyLo, iyHi, xMax - xMin, yMax - yMin);
                    if (lipBound < bestBoundMm) bestBoundMm = lipBound;
                }
            }
        }

        if (bestBoundMm > allowanceModelUnits &&
            CellBernsteinTriangleBound.TryEvaluateTriangleBoundMm(
                tex, absH, allowanceModelUnits, u0, v0, u1, v1, u2, v2, out double bernsteinBound) &&
            bernsteinBound < bestBoundMm)
        {
            bestBoundMm = bernsteinBound;
        }

        return bestBoundMm;
    }

}
