using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Evaluates halo-affine bounds and sample residuals for structured triangles.</summary>
internal static class StructuredTriangleEvaluator
{
    internal static void EvaluateTriangle(
        DemandFieldIndex index,
        DataDependentTinMesh mesh,
        int triIdx,
        double absHeight,
        double globalBaseAllow,
        DemandConstructionOptions options,
        int[,]? cellComponentMap,
        long mapIx0,
        long mapIy0,
        TextureGeometryDemand.HaloScanScratch haloScratch,
        Span<(long Ix, long Iy)> cellScratch,
        ref StructuredTextureRegions.EvalStats stats)
    {
        mesh.GetTriangleCoords(triIdx, out Vec2 p0, out Vec2 p1, out Vec2 p2, out double s0, out double s1, out double s2, out double uMin, out double uMax, out double vMin, out double vMax);
        double localAllow = index.ComputeLocalEffectiveAllowance(uMin, uMax, vMin, vMax, absHeight, globalBaseAllow, options.RelativeFeatureAllowanceFraction);
        if (!double.IsFinite(s0) || !double.IsFinite(s1) || !double.IsFinite(s2) ||
            !double.IsFinite(absHeight) || absHeight < 0.0 || !double.IsFinite(localAllow) || localAllow < 0.0)
        {
            mesh.MarkUncertified(triIdx, observedMm: 0.0, unresolvedMm: Math.Max(1e-12, double.IsFinite(absHeight) && absHeight > 0.0 ? absHeight : 1.0));
            return;
        }

        int sampleEvals = stats.TextureSampleEvaluations;
        double cachedRawObsMm = double.NaN;
        bool hasRawObs = false;
        double GetRawObsMm()
        {
            if (!hasRawObs)
            {
                cachedRawObsMm = ComputeTriangleSampleResidual(index.Field, p0, p1, p2, s0, s1, s2, absHeight, ref sampleEvals);
                hasRawObs = true;
            }

            return cachedRawObsMm;
        }

        // Layer 1a: O(1) dilated AABB exact range check (never clamps raw obsMm).
        stats.PyramidQueries++;
        double epsU = (32.0 * CellBernsteinCertificate.DoubleUlp(Math.Max(1.0, Math.Max(Math.Abs(uMin), Math.Abs(uMax))))) + 1e-12;
        double epsV = (32.0 * CellBernsteinCertificate.DoubleUlp(Math.Max(1.0, Math.Max(Math.Abs(vMin), Math.Abs(vMax))))) + 1e-12;
        index.Field.SampleRepeatRangeExact(uMin - epsU, uMax + epsU, vMin - epsV, vMax + epsV, out double aabbMin, out double aabbMax, out _);
        if (double.IsFinite(aabbMin) && double.IsFinite(aabbMax))
        {
            double envLo = Math.Min(aabbMin, Math.Min(s0, Math.Min(s1, s2)));
            double envHi = Math.Max(aabbMax, Math.Max(s0, Math.Max(s1, s2)));
            double epsFp = 256e-15 * Math.Max(1.0, Math.Max(Math.Abs(envLo), Math.Abs(envHi)));
            double aabbRangeMm = absHeight * (Math.Max(0.0, envHi - envLo) + epsFp);
            if (double.IsFinite(aabbRangeMm) && aabbRangeMm <= localAllow)
            {
                double obsMm = GetRawObsMm();
                if (double.IsFinite(obsMm) && obsMm <= aabbRangeMm + 1e-12 && Math.Max(aabbRangeMm, obsMm) <= localAllow)
                {
                    stats.TextureSampleEvaluations = sampleEvals;
                    int compId = ResolveComponentId(p0, p1, p2, cellComponentMap, mapIx0, mapIy0);
                    mesh.MarkCertified(triIdx, TextureDemandKind.Constant, Math.Max(aabbRangeMm, obsMm), obsMm, compId);
                    return;
                }
            }
        }

        // Layer 1b: O(1) SAT AABB affine check (unclamped raw obsMm; fail closed if witness exceeds bound).
        if (uMax > uMin && vMax > vMin)
        {
            stats.AffineResidualChecks++;
            AffineHaloCertificate satAffine = TextureGeometryDemand.EvaluateAffineHaloCertificate(
                index, uMin, uMax, vMin, vMax, absHeight, localAllow, haloScratch);
            stats.TotalHaloTexelsScanned += satAffine.HaloTexelsScanned;
            if (satAffine.HaloTexelsScanned > stats.MaxTexelsScanned)
            {
                stats.MaxTexelsScanned = satAffine.HaloTexelsScanned;
            }

            if (satAffine.Certified && double.IsFinite(satAffine.BoundMm) && satAffine.BoundMm <= localAllow)
            {
                double obsMm = GetRawObsMm();
                if (double.IsFinite(obsMm) && obsMm <= satAffine.BoundMm + 1e-12 && Math.Max(satAffine.BoundMm, obsMm) <= localAllow)
                {
                    stats.TextureSampleEvaluations = sampleEvals;
                    mesh.MarkCertified(triIdx, TextureDemandKind.Affine, Math.Max(satAffine.BoundMm, obsMm), obsMm, componentId: -1);
                    return;
                }
            }
        }

        ReadOnlySpan<double> samples = index.Field.SamplesSpan;
        int w = index.Width, h = index.Height;
        int cellCount = StructuredTexelCellRange.EnumerateTriangleCells(p0, p1, p2, cellScratch, samples, w, h, out double triMinS, out double triMaxS);
        if (cellCount <= 0 || !double.IsFinite(triMinS) || !double.IsFinite(triMaxS))
        {
            double obsEmpty = GetRawObsMm();
            stats.TextureSampleEvaluations = sampleEvals;
            double safeObsEmpty = double.IsFinite(obsEmpty) ? Math.Max(0.0, obsEmpty) : 0.0;
            mesh.MarkUncertified(triIdx, observedMm: safeObsEmpty, unresolvedMm: Math.Max(1e-12, Math.Max(safeObsEmpty, absHeight > 0.0 ? absHeight : 1.0)));
            return;
        }

        double triEnvLo = Math.Min(triMinS, Math.Min(s0, Math.Min(s1, s2)));
        double triEnvHi = Math.Max(triMaxS, Math.Max(s0, Math.Max(s1, s2)));
        double triEpsFp = 256e-15 * Math.Max(1.0, Math.Max(Math.Abs(triEnvLo), Math.Abs(triEnvHi)));
        double triRangeMm = absHeight * (Math.Max(0.0, triEnvHi - triEnvLo) + triEpsFp);
        if (double.IsFinite(triRangeMm) && triRangeMm <= localAllow)
        {
            double obsMm = GetRawObsMm();
            if (double.IsFinite(obsMm) && obsMm <= triRangeMm + 1e-12 && Math.Max(triRangeMm, obsMm) <= localAllow)
            {
                stats.TextureSampleEvaluations = sampleEvals;
                int compId = ResolveComponentId(p0, p1, p2, cellComponentMap, mapIx0, mapIy0);
                mesh.MarkCertified(triIdx, TextureDemandKind.Constant, Math.Max(triRangeMm, obsMm), obsMm, compId);
                return;
            }
        }

        // Layer 2: Exact triangle-footprint 4x4 Catmull-Rom halo OLS Affine check (never clamps raw obsMm).
        if (cellCount <= 256)
        {
            stats.AffineResidualChecks++;
            if (TryEvaluateTriangleHaloAffine(index.Field, cellScratch, cellCount, absHeight, localAllow, ref stats, out double affineBoundMm) &&
                double.IsFinite(affineBoundMm) && affineBoundMm <= localAllow)
            {
                double obsMm = GetRawObsMm();
                if (double.IsFinite(obsMm) && obsMm <= affineBoundMm + 1e-12 && Math.Max(affineBoundMm, obsMm) <= localAllow)
                {
                    stats.TextureSampleEvaluations = sampleEvals;
                    mesh.MarkCertified(triIdx, TextureDemandKind.Affine, Math.Max(affineBoundMm, obsMm), obsMm, componentId: -1);
                    return;
                }
            }
        }

        // Layer 3: Exact cell-wise clamped Bernstein bound relative to triangle linear interpolant (never clamps raw obsMm).
        double polyBoundMm = double.PositiveInfinity;
        if (cellCount <= cellScratch.Length)
        {
            bool skipBernstein = false;
            if (cellCount > 64)
            {
                double preObs = GetRawObsMm();
                skipBernstein = !double.IsFinite(preObs) || preObs > localAllow;
            }

            if (!skipBernstein)
            {
                polyBoundMm = CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(
                    index.Field, p0, p1, p2, s0, s1, s2, cellScratch, cellCount, absHeight, localAllow);
                if (double.IsFinite(polyBoundMm) && polyBoundMm <= localAllow)
                {
                    double obsMm = GetRawObsMm();
                    if (double.IsFinite(obsMm) && obsMm <= polyBoundMm + 1e-12 && Math.Max(polyBoundMm, obsMm) <= localAllow)
                    {
                        stats.TextureSampleEvaluations = sampleEvals;
                        mesh.MarkCertified(triIdx, TextureDemandKind.LocalPolynomial, Math.Max(polyBoundMm, obsMm), obsMm, componentId: -1);
                        return;
                    }
                }
            }
        }

        double rawFinalObs = GetRawObsMm();
        stats.TextureSampleEvaluations = sampleEvals;
        double safeFinalObs = double.IsFinite(rawFinalObs) ? Math.Max(0.0, rawFinalObs) : 0.0;
        double candUnres = double.IsFinite(polyBoundMm) && double.IsFinite(triRangeMm)
            ? Math.Min(polyBoundMm, triRangeMm)
            : (double.IsFinite(triRangeMm) ? triRangeMm : (absHeight > 0.0 ? absHeight : 1.0));
        mesh.MarkUncertified(triIdx, observedMm: safeFinalObs, unresolvedMm: Math.Max(1e-12, Math.Max(safeFinalObs, candUnres)));
    }

    internal static int ResolveComponentId(
        Vec2 p0,
        Vec2 p1,
        Vec2 p2,
        int[,]? cellComponentMap,
        long mapIx0,
        long mapIy0)
    {
        if (cellComponentMap is null)
        {
            return -1;
        }

        double cx = (p0.X + p1.X + p2.X) / 3.0;
        double cy = (p0.Y + p1.Y + p2.Y) / 3.0;
        int gx = (int)Math.Floor(cx) - (int)mapIx0;
        int gy = (int)Math.Floor(cy) - (int)mapIy0;
        if (gx >= 0 && gx < cellComponentMap.GetLength(0) && gy >= 0 && gy < cellComponentMap.GetLength(1))
        {
            return cellComponentMap[gx, gy];
        }

        return -1;
    }



    internal static bool TryEvaluateTriangleHaloAffine(
        TextureField field,
        ReadOnlySpan<(long Ix, long Iy)> scratch,
        int cellCount,
        double absHeight,
        double localAllow,
        ref StructuredTextureRegions.EvalStats stats,
        out double boundMm)
    {
        boundMm = double.PositiveInfinity;
        if (cellCount <= 0)
        {
            return false;
        }

        // Collect unique halo texels across all 4x4 Catmull-Rom stencils of intersecting cells.
        long minIx = long.MaxValue;
        long maxIx = long.MinValue;
        long minIy = long.MaxValue;
        long maxIy = long.MinValue;
        for (int i = 0; i < cellCount; i++)
        {
            (long ix, long iy) = scratch[i];
            if (ix - 1L < minIx) minIx = ix - 1L;
            if (ix + 2L > maxIx) maxIx = ix + 2L;
            if (iy - 1L < minIy) minIy = iy - 1L;
            if (iy + 2L > maxIy) maxIy = iy + 2L;
        }

        long spanX = maxIx - minIx + 1L;
        long spanY = maxIy - minIy + 1L;
        if (spanX * spanY > 4096L)
        {
            return false;
        }

        int bw = (int)spanX;
        int bh = (int)spanY;
        Span<ulong> bits = bw * bh <= 4096 ? stackalloc ulong[((bw * bh) + 63) >> 6] : new ulong[((bw * bh) + 63) >> 6];
        bits.Clear();

        for (int i = 0; i < cellCount; i++)
        {
            (long ix, long iy) = scratch[i];
            for (int dy = -1; dy <= 2; dy++)
            {
                int rowOff = (int)(iy + dy - minIy) * bw;
                for (int dx = -1; dx <= 2; dx++)
                {
                    int bIdx = rowOff + (int)(ix + dx - minIx);
                    bits[bIdx >> 6] |= 1UL << (bIdx & 63);
                }
            }
        }

        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;

        double sumX = 0.0;
        double sumY = 0.0;
        double sumT = 0.0;
        int count = 0;

        for (int by = 0; by < bh; by++)
        {
            long iy = minIy + by;
            int wy = StructuredTextureRegions.WrapIndex(iy, h);
            int row = wy * w;
            int rowOff = by * bw;
            for (int bx = 0; bx < bw; bx++)
            {
                int bIdx = rowOff + bx;
                if ((bits[bIdx >> 6] & (1UL << (bIdx & 63))) == 0)
                {
                    continue;
                }

                long ix = minIx + bx;
                double val = samples[row + StructuredTextureRegions.WrapIndex(ix, w)];
                sumX += ix;
                sumY += iy;
                sumT += val;
                count++;
            }
        }

        if (count == 0)
        {
            return false;
        }

        if (count > stats.MaxTexelsScanned) stats.MaxTexelsScanned = count;
        stats.TotalHaloTexelsScanned += count;

        double cx = sumX / count;
        double cy = sumY / count;
        double a0 = sumT / count;

        double sxx = 0.0;
        double sxy = 0.0;
        double syy = 0.0;
        double sxt = 0.0;
        double syt = 0.0;
        for (int by = 0; by < bh; by++)
        {
            long iy = minIy + by;
            int row = StructuredTextureRegions.WrapIndex(iy, h) * w;
            int rowOff = by * bw;
            double dy = iy - cy;
            for (int bx = 0; bx < bw; bx++)
            {
                int bIdx = rowOff + bx;
                if ((bits[bIdx >> 6] & (1UL << (bIdx & 63))) == 0)
                {
                    continue;
                }

                long ix = minIx + bx;
                double dx = ix - cx;
                double dt = samples[row + StructuredTextureRegions.WrapIndex(ix, w)] - a0;
                sxx += dx * dx;
                sxy += dx * dy;
                syy += dy * dy;
                sxt += dx * dt;
                syt += dy * dt;
            }
        }

        double ax = 0.0;
        double ay = 0.0;
        double det = (sxx * syy) - (sxy * sxy);
        if (Math.Abs(det) > 1e-12 * Math.Max(1.0, sxx * syy))
        {
            ax = ((sxt * syy) - (syt * sxy)) / det;
            ay = ((sxx * syt) - (sxy * sxt)) / det;
        }
        else if (sxx > 1e-12)
        {
            ax = sxt / sxx;
        }
        else if (syy > 1e-12)
        {
            ay = syt / syy;
        }

        double maxResidual = 0.0;
        for (int by = 0; by < bh; by++)
        {
            long iy = minIy + by;
            int row = StructuredTextureRegions.WrapIndex(iy, h) * w;
            int rowOff = by * bw;
            double dy = iy - cy;
            for (int bx = 0; bx < bw; bx++)
            {
                int bIdx = rowOff + bx;
                if ((bits[bIdx >> 6] & (1UL << (bIdx & 63))) == 0)
                {
                    continue;
                }

                long ix = minIx + bx;
                double approx = a0 + (ax * (ix - cx)) + (ay * dy);
                double res = Math.Abs(samples[row + StructuredTextureRegions.WrapIndex(ix, w)] - approx);
                if (res > maxResidual)
                {
                    maxResidual = res;
                }
            }
        }

        double epsFp = 64e-15 * (1.0 + Math.Abs(a0) + (Math.Abs(ax) * spanX) + (Math.Abs(ay) * spanY));
        boundMm = StructuredTextureRegions.CatmullRomAffineFactor * absHeight * (maxResidual + epsFp);
        return boundMm <= localAllow;
    }

    internal static double ComputeTriangleSampleResidual(
        TextureField field,
        Vec2 p0,
        Vec2 p1,
        Vec2 p2,
        double s0,
        double s1,
        double s2,
        double absHeight,
        ref int sampleEvaluations)
    {
        int w = field.Width;
        int h = field.Height;

        double SampleAt(double l0, double l1, double l2)
        {
            double x = (l0 * p0.X) + (l1 * p1.X) + (l2 * p2.X);
            double y = (l0 * p0.Y) + (l1 * p1.Y) + (l2 * p2.Y);
            double s = field.SampleRepeatSmooth((x + 0.5) / w, (y + 0.5) / h);
            double sLin = (l0 * s0) + (l1 * s1) + (l2 * s2);
            return absHeight * Math.Abs(s - sLin);
        }

        double m01 = SampleAt(0.5, 0.5, 0.0);
        double m12 = SampleAt(0.0, 0.5, 0.5);
        double m20 = SampleAt(0.5, 0.0, 0.5);
        double mid = SampleAt(1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0);
        sampleEvaluations += 4;
        return Math.Max(Math.Max(m01, m12), Math.Max(m20, mid));
    }

    internal static void EnqueueIfSplittable(
        DataDependentTinMesh mesh,
        int triIdx,
        double minSubTexelSpan,
        PriorityQueue<int, (double Priority, int Tie)> queue,
        ref int nextGen)
    {
        if (!TinBoundaryEdgeRefiner.HasSplittableEdge(mesh, triIdx, minSubTexelSpan, out double texelArea))
        {
            return;
        }

        double unres = mesh.GetUnresolvedMm(triIdx);
        double priority = -(unres * Math.Sqrt(Math.Max(1e-12, texelArea)));
        queue.Enqueue(triIdx, (priority, nextGen++));
    }
}
