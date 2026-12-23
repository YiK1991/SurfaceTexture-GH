using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Indexed and direct halo-affine residual certificate evaluators.</summary>
internal static class DemandHaloCertificateEvaluator
{
    internal static AffineHaloCertificate EvaluateAffineHaloIndexed(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double errorAllowanceMm,
        TextureGeometryDemand.HaloScanScratch scratch,
        out bool hasNonlinearU,
        out bool hasNonlinearV)
    {
        int w = index.Width;
        int h = index.Height;
        DemandRegionAnalyzer.ResolveHaloIndices(w, h, uMin, uMax, vMin, vMax, out long ixLo, out long ixHi, out long iyLo, out long iyHi);

        long nxLong = ixHi - ixLo + 1L;
        long nyLong = iyHi - iyLo + 1L;
        if (nxLong <= 0 || nyLong <= 0 || nxLong > int.MaxValue || nyLong > int.MaxValue || nxLong * nyLong > 16_000_000L)
        {
            hasNonlinearU = true;
            hasNonlinearV = true;
            return new AffineHaloCertificate(false, double.PositiveInfinity, double.PositiveInfinity, 0.0, 0.0, 0.0, 0.5 * (uMin + uMax), 0.5 * (vMin + vMax), 0, ixLo, ixHi, iyLo, iyHi);
        }

        index.ComputeAffineOlsAndSseBounds(
            ixLo,
            ixHi,
            iyLo,
            iyHi,
            out double a0,
            out double au,
            out double av,
            out double cu,
            out double cv,
            out double sseLower,
            out double sseUpper);

        double count = (double)nxLong * nyLong;
        double absHeight = Math.Abs(height);
        double rms = Math.Sqrt(sseLower / count);
        double rmsBoundMm = TextureGeometryDemand.CatmullRomAffineFactor * absHeight * rms;

        if (rmsBoundMm > errorAllowanceMm)
        {
            // O(1) RMS lower-bound rejection: 0 halo texels scanned!
            // Determine axis uniformity in O(1) via prefix-difference tables so 1D features avoid wasted perpendicular splits.
            bool uniformU = index.IsUniformAlongU(ixLo, ixHi, iyLo, iyHi);
            bool uniformV = index.IsUniformAlongV(ixLo, ixHi, iyLo, iyHi);
            hasNonlinearU = !uniformU || uniformV;
            hasNonlinearV = !uniformV || uniformU;

            return new AffineHaloCertificate(
                Certified: false,
                BoundMm: rmsBoundMm,
                Residual: rms,
                A0: a0,
                Au: au,
                Av: av,
                CenterU: cu,
                CenterV: cv,
                HaloTexelsScanned: 0,
                IxLo: ixLo,
                IxHi: ixHi,
                IyLo: iyLo,
                IyHi: iyHi,
                RmsLowerBoundMm: rmsBoundMm,
                RejectedByRmsLowerBound: true);
        }

        // O(1) L-infinity <= Sqrt(SSE_upper) certification: 0 halo texels scanned!
        double lInfUpper = Math.Sqrt(sseUpper);
        double epsFp = 64e-15 * (1.0 + Math.Abs(a0) + (Math.Abs(au) * (uMax - uMin)) + (Math.Abs(av) * (vMax - vMin)));
        double lInfUpperBoundMm = TextureGeometryDemand.CatmullRomAffineFactor * absHeight * (lInfUpper + epsFp);
        if (lInfUpperBoundMm <= errorAllowanceMm)
        {
            hasNonlinearU = false;
            hasNonlinearV = false;
            return new AffineHaloCertificate(
                Certified: true,
                BoundMm: lInfUpperBoundMm,
                Residual: lInfUpper,
                A0: a0,
                Au: au,
                Av: av,
                CenterU: cu,
                CenterV: cv,
                HaloTexelsScanned: 0,
                IxLo: ixLo,
                IxHi: ixHi,
                IyLo: iyLo,
                IyHi: iyHi,
                RmsLowerBoundMm: rmsBoundMm,
                RejectedByRmsLowerBound: false);
        }

        return ScanHaloInfinityResidual(
            index.Field,
            uMin,
            uMax,
            vMin,
            vMax,
            height,
            errorAllowanceMm,
            (int)nxLong,
            (int)nyLong,
            ixLo,
            ixHi,
            iyLo,
            iyHi,
            a0,
            au,
            av,
            cu,
            cv,
            rmsBoundMm,
            scratch,
            out hasNonlinearU,
            out hasNonlinearV);
    }

    internal static AffineHaloCertificate EvaluateAffineHaloDirect(
        TextureField field,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double errorAllowanceMm,
        TextureGeometryDemand.HaloScanScratch scratch,
        out bool hasNonlinearU,
        out bool hasNonlinearV)
    {
        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;
        DemandRegionAnalyzer.ResolveHaloIndices(w, h, uMin, uMax, vMin, vMax, out long ixLo, out long ixHi, out long iyLo, out long iyHi);

        long nxLong = ixHi - ixLo + 1L;
        long nyLong = iyHi - iyLo + 1L;
        if (nxLong <= 0 || nyLong <= 0 || nxLong > int.MaxValue || nyLong > int.MaxValue || nxLong * nyLong > 16_000_000L)
        {
            hasNonlinearU = true;
            hasNonlinearV = true;
            return new AffineHaloCertificate(false, double.PositiveInfinity, double.PositiveInfinity, 0.0, 0.0, 0.0, 0.5 * (uMin + uMax), 0.5 * (vMin + vMax), 0, ixLo, ixHi, iyLo, iyHi);
        }

        int nx = (int)nxLong;
        int ny = (int)nyLong;
        scratch.EnsureCapacity(nx);
        int[] wrappedX = scratch.WrappedX;

        double cu = (ixLo + (0.5 * nx)) / w;
        double cv = (iyLo + (0.5 * ny)) / h;

        double sumT = 0.0;
        double sumSxT = 0.0;
        double sumSyT = 0.0;
        for (int dx = 0; dx < nx; dx++)
        {
            wrappedX[dx] = DemandRegionAnalyzer.WrapIndex(ixLo + dx, w);
        }

        for (int dy = 0; dy < ny; dy++)
        {
            int row = DemandRegionAnalyzer.WrapIndex(iyLo + dy, h) * w;
            double sy = (2.0 * dy) - (ny - 1L);
            for (int dx = 0; dx < nx; dx++)
            {
                double sx = (2.0 * dx) - (nx - 1L);
                double val = samples[row + wrappedX[dx]];
                sumT += val;
                sumSxT += sx * val;
                sumSyT += sy * val;
            }
        }

        double count = (double)nx * ny;
        double a0 = sumT / count;
        double sumSx2 = ny * ((double)nx * (((double)nx * nx) - 1.0) / 3.0);
        double sumSy2 = nx * ((double)ny * (((double)ny * ny) - 1.0) / 3.0);
        double au = sumSx2 > 0.0 ? (2.0 * w * sumSxT) / sumSx2 : 0.0;
        double av = sumSy2 > 0.0 ? (2.0 * h * sumSyT) / sumSy2 : 0.0;

        return ScanHaloInfinityResidual(
            field,
            uMin,
            uMax,
            vMin,
            vMax,
            height,
            errorAllowanceMm,
            nx,
            ny,
            ixLo,
            ixHi,
            iyLo,
            iyHi,
            a0,
            au,
            av,
            cu,
            cv,
            rmsLowerBoundMm: 0.0,
            scratch,
            out hasNonlinearU,
            out hasNonlinearV);
    }

    internal static AffineHaloCertificate ScanHaloInfinityResidual(
        TextureField field,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double errorAllowanceMm,
        int nx,
        int ny,
        long ixLo,
        long ixHi,
        long iyLo,
        long iyHi,
        double a0,
        double au,
        double av,
        double cu,
        double cv,
        double rmsLowerBoundMm,
        TextureGeometryDemand.HaloScanScratch scratch,
        out bool hasNonlinearU,
        out bool hasNonlinearV)
    {
        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;
        scratch.EnsureCapacity(nx);
        int[] wrappedX = scratch.WrappedX;
        double[] firstRowRes = scratch.FirstRowResiduals;

        for (int dx = 0; dx < nx; dx++)
        {
            wrappedX[dx] = DemandRegionAnalyzer.WrapIndex(ixLo + dx, w);
        }

        double maxResidual = 0.0;
        double maxVVariation = 0.0;
        double maxUVariation = 0.0;

        for (int dy = 0; dy < ny; dy++)
        {
            int row = DemandRegionAnalyzer.WrapIndex(iyLo + dy, h) * w;
            double vTerm = av * (((2.0 * dy) - (ny - 1L)) / (2.0 * h));
            double firstColRes = 0.0;

            for (int dx = 0; dx < nx; dx++)
            {
                double uTerm = au * (((2.0 * dx) - (nx - 1L)) / (2.0 * w));
                double approx = a0 + uTerm + vTerm;
                double res = samples[row + wrappedX[dx]] - approx;
                double absRes = Math.Abs(res);
                if (absRes > maxResidual)
                {
                    maxResidual = absRes;
                }

                if (dy == 0)
                {
                    firstRowRes[dx] = res;
                }
                else
                {
                    double dv = Math.Abs(res - firstRowRes[dx]);
                    if (dv > maxVVariation)
                    {
                        maxVVariation = dv;
                    }
                }

                if (dx == 0)
                {
                    firstColRes = res;
                }
                else
                {
                    double du = Math.Abs(res - firstColRes);
                    if (du > maxUVariation)
                    {
                        maxUVariation = du;
                    }
                }
            }
        }

        double epsFp = 64e-15 * (1.0 + Math.Abs(a0) + (Math.Abs(au) * (uMax - uMin)) + (Math.Abs(av) * (vMax - vMin)));
        double boundMm = TextureGeometryDemand.CatmullRomAffineFactor * Math.Abs(height) * (maxResidual + epsFp);
        bool certified = boundMm <= errorAllowanceMm;

        double axisThreshold = Math.Max(1e-13, 0.05 * errorAllowanceMm / (TextureGeometryDemand.CatmullRomAffineFactor * Math.Max(1e-12, Math.Abs(height))));
        hasNonlinearU = maxUVariation > axisThreshold;
        hasNonlinearV = maxVVariation > axisThreshold;

        return new AffineHaloCertificate(
            certified,
            boundMm,
            maxResidual,
            a0,
            au,
            av,
            cu,
            cv,
            nx * ny,
            ixLo,
            ixHi,
            iyLo,
            iyHi,
            rmsLowerBoundMm,
            RejectedByRmsLowerBound: false);
    }

    internal static bool TryResolveSinglePatchCell(
        TextureField field,
        DemandFieldIndex? index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        out long ix0,
        out long iy0,
        out double a0,
        out double a1,
        out double b0,
        out double b1)
    {
        int w = field.Width;
        int h = field.Height;
        double xMin = (uMin * w) - 0.5;
        double xMax = (uMax * w) - 0.5;
        double yMin = (vMin * h) - 0.5;
        double yMax = (vMax * h) - 0.5;

        bool singleU = (xMax - xMin) <= 1.0 + 1e-11;
        bool singleV = (yMax - yMin) <= 1.0 + 1e-11;

        if (singleU)
        {
            ix0 = (long)Math.Floor(0.5 * (xMin + xMax));
            double epsX = 1e-11 * Math.Max(1.0, Math.Abs(xMax));
            if (xMin < ix0 - epsX || xMax > ix0 + 1.0 + epsX)
            {
                singleU = false;
            }
        }
        else
        {
            ix0 = 0;
        }

        if (singleV)
        {
            iy0 = (long)Math.Floor(0.5 * (yMin + yMax));
            double epsY = 1e-11 * Math.Max(1.0, Math.Abs(yMax));
            if (yMin < iy0 - epsY || yMax > iy0 + 1.0 + epsY)
            {
                singleV = false;
            }
        }
        else
        {
            iy0 = 0;
        }

        if (singleU && singleV)
        {
            a0 = Math.Clamp(xMin - ix0, 0.0, 1.0);
            a1 = Math.Clamp(xMax - ix0, 0.0, 1.0);
            b0 = Math.Clamp(yMin - iy0, 0.0, 1.0);
            b1 = Math.Clamp(yMax - iy0, 0.0, 1.0);
            return a1 > a0 && b1 > b0;
        }

        // Exact 1D reduction: if one axis is strictly uniform across the entire unwrapped stencil halo,
        // the clamped Catmull-Rom polynomial is invariant along that axis regardless of span.
        if (index is not null && (singleU || singleV))
        {
            DemandRegionAnalyzer.ResolveHaloIndices(w, h, uMin, uMax, vMin, vMax, out long ixLo, out long ixHi, out long iyLo, out long iyHi);
            if (singleU && !singleV && index.IsUniformAlongV(ixLo, ixHi, iyLo, iyHi))
            {
                iy0 = DemandRegionAnalyzer.WrapIndex((long)Math.Floor(0.5 * (yMin + yMax)), h);
                a0 = Math.Clamp(xMin - ix0, 0.0, 1.0);
                a1 = Math.Clamp(xMax - ix0, 0.0, 1.0);
                b0 = 0.0;
                b1 = 1.0;
                return a1 > a0;
            }

            if (singleV && !singleU && index.IsUniformAlongU(ixLo, ixHi, iyLo, iyHi))
            {
                ix0 = DemandRegionAnalyzer.WrapIndex((long)Math.Floor(0.5 * (xMin + xMax)), w);
                a0 = 0.0;
                a1 = 1.0;
                b0 = Math.Clamp(yMin - iy0, 0.0, 1.0);
                b1 = Math.Clamp(yMax - iy0, 0.0, 1.0);
                return b1 > b0;
            }
        }

        a0 = 0.0;
        a1 = 0.0;
        b0 = 0.0;
        b1 = 0.0;
        return false;
    }
}
